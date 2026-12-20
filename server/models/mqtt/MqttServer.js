import { randomUUID } from 'node:crypto';
import mqtt from 'mqtt';
import { devicesController } from '../../controllers/devices.js';
import { deviceHealthMonitor } from '../devices.js';
import { positionsController } from '../../controllers/positions.js';
import { categoryModel } from '../category.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { decodeMsg } from '../msgDecode.js';
import { rawTap } from '../inspect/rawTap.js';
import { telemetryWatchdog } from '../inspect/telemetryWatchdog.js';
import { logger } from '../../common/logger.js';
import { SUBSCRIPTIONS, commandTopic, parseTopic, requestTopic } from './mqttTopics.js';
import { splitNaN } from './mqttEnvelope.js';

// The drone's bridge has its own service timeout (5 s in the plan); this one is the GCS's
// last line of defence, so it must be longer or a slow-but-valid reply would be reported
// as a timeout. A call never stays pending past it.
const DEFAULT_TIMEOUT_MS = 8000;
// How long a published command stays valid for the drone (ts + ttl): an Arm or a Takeoff that waited in the broker
// for a drone that was away must never run when it comes back.
const DEFAULT_COMMAND_TTL_MS = 5000;
const DEVICE_CACHE_TTL_MS = 30000;
// A miss is cached briefly: a device created while its drone is already publishing must show up in
// seconds, not after the 30 s of a hit.
const DEVICE_MISS_TTL_MS = 3000;

// PX4 fills invalid fields with NaN and some JSON serializers emit it as a bare token,
// which JSON.parse rejects — dropping the whole message for one bad field. Retry with
// those tokens as null. Returns undefined when the payload is not JSON at all.
function parseJson(text) {
  try {
    return JSON.parse(text);
  } catch {
    try {
      return JSON.parse(text.replace(/-?\b(?:NaN|nan|Infinity|inf)\b/g, 'null'));
    } catch {
      return undefined;
    }
  }
}

/**
 * Third device transport: telemetry and ROS service calls over MQTT, mirror of
 * FlatbufferServer. Telemetry reuses decodeMsg (the drone publishes the same JSON
 * shape rosbridge does); service calls are request/response correlated by `id`.
 *
 * `connect` is injectable so tests run without a broker.
 */
export class MqttServer {
  constructor(url, { connect = mqtt.connect, timeoutMs = DEFAULT_TIMEOUT_MS, commandTtlMs = DEFAULT_COMMAND_TTL_MS, deps = {} } = {}) {
    this.timeoutMs = timeoutMs;
    this.commandTtlMs = commandTtlMs;
    this.devices = deps.devices ?? devicesController;
    this.positions = deps.positions ?? positionsController;
    this.categories = deps.categories ?? categoryModel;
    this.health = deps.health ?? deviceHealthMonitor;
    this.pending = new Map(); // id -> { resolve, timer, device, type }
    this.presence = new Map(); // device name -> 'online' | 'offline'
    this._devices = new Map(); // device name -> { promise, at, miss }

    this.client = connect(url, { clientId: 'muav-gcs', clean: true, reconnectPeriod: 2000 });
    this.client.on('connect', () => this._onConnect());
    // _onMessage is async: a failed device lookup must not become an unhandled rejection.
    this.client.on('message', (topic, payload) =>
      this._onMessage(topic, payload).catch((err) => logger.error(`MqttServer: handling ${topic}: ${err.message}`))
    );
    this.client.on('error', (err) => logger.error(`MqttServer error: ${err.message}`));
    this.client.on('close', () => this._failAllPending('broker connection closed'));
    logger.info(`MqttServer connecting to ${url}`);
  }

  // ── Public API ────────────────────────────────────────────────────────────

  /**
   * Calls a ROS service on the drone. Resolves with `{ state, msg }` once the drone really
   * answers (or the timeout / an error closes the call) — unlike robofleet, which reports
   * success as soon as the bytes are sent.
   */
  async sendCommand({ uav_id, type, attributes, block = 'services' }) {
    const device = await this.devices.getDevice(uav_id);
    if (!device) return { state: 'error', msg: `device ${uav_id} not found` };

    // Services are called and answered; publishers are sent and forgotten. Actions are not bridged.
    if (block !== 'services' && block !== 'publishers') {
      return { state: 'warning', msg: `${type} to ${device.name}: ${block} are not bridged over MQTT` };
    }
    const endpointDef = this.categories.getCategory(device.category)?.[block]?.[type];
    if (!endpointDef) {
      return { state: 'warning', msg: `${type} to ${device.name} dont have this ${block === 'services' ? 'service' : 'publisher'}` };
    }

    // The name becomes a topic segment: a wildcard or separator in it would publish elsewhere.
    if (/[+#/\s]/.test(device.name)) {
      return { state: 'error', msg: `device name "${device.name}" is not a valid MQTT topic segment` };
    }

    if (!this.client.connected) return { state: 'error', msg: 'MQTT broker not connected' };

    // `attributes` arrive already encoded for the message type (models/msgEncode.js, before the
    // gateway): MQTT carries the same JSON shape rosbridge does.
    if (block === 'publishers') return this._publishCommand(device, type, attributes ?? {});

    // A NaN of the request (JSON would turn it into null) travels as null plus its path in `nan`
    const { value: request, nan } = splitNaN(attributes ?? {});

    const id = randomUUID();
    // `ttlMs`: the drone answers `expired` to a request older than this instead of running it (a late
    // command_mission must not arm a drone); it is also what the GCS itself waits at most.
    const envelope = JSON.stringify({ id, ts: Date.now(), ttlMs: this.commandTtlMs, request, ...(nan.length > 0 ? { nan } : {}) });

    return new Promise((resolve) => {
      const timer = setTimeout(() => {
        this.pending.delete(id);
        resolve({ state: 'error', msg: `${type} to ${device.name}: timeout, no device response` });
      }, this.timeoutMs);
      this.pending.set(id, { resolve, timer, device: device.name, type });

      this.client.publish(requestTopic(device.name, type), envelope, { qos: 1, retain: false }, (err) => {
        if (err) this._settle(id, { state: 'error', msg: `Failed to publish ${type}: ${err.message}` });
      });
    });
  }

  /**
   * Publishes a ROS topic of the drone (a `publishers` entry: PX4's vehicle_command…). Nothing comes back for a
   * publish, so `success` means the broker took it, not that the drone acted: what the vehicle did with it is in
   * its own telemetry (vehicle_command_ack). A command can sit queued in the broker for a drone that is away, so
   * the envelope carries `ttlMs` and the drone drops one older than that (it needs a synchronized clock).
   */
  _publishCommand(device, key, message) {
    const { value, nan } = splitNaN(message);
    const envelope = JSON.stringify({
      id: randomUUID(),
      ts: Date.now(),
      ttlMs: this.commandTtlMs,
      message: value,
      ...(nan.length > 0 ? { nan } : {}),
    });

    return new Promise((resolve) => {
      // The publish callback of QoS 1 comes with the broker's ack; if the link dropped meanwhile it may never.
      const timer = setTimeout(() => resolve({ state: 'error', msg: `${key} to ${device.name}: the broker did not take it in time` }), this.timeoutMs);
      this.client.publish(commandTopic(device.name, key), envelope, { qos: 1, retain: false }, (err) => {
        clearTimeout(timer);
        resolve(
          err
            ? { state: 'error', msg: `Failed to publish ${key}: ${err.message}` }
            : { state: 'success', msg: `${key} sent to ${device.name} (published: a publish gets no answer from the drone)` }
        );
      });
    });
  }

  /** The broker connection, in the same words as the ROS state: 'connect' | 'disconnect'. */
  connectionState() {
    return this.client.connected ? 'connect' : 'disconnect';
  }

  getPresence(deviceName) {
    return this.presence.get(deviceName) ?? 'unknown';
  }

  disconnect() {
    this._failAllPending('server shutting down');
    this.client.end();
  }

  // ── Private ───────────────────────────────────────────────────────────────

  _onConnect() {
    logger.info('MqttServer connected to broker');
    // clean session: the broker forgot our subscriptions, so re-subscribe on every connect.
    this.client.subscribe(SUBSCRIPTIONS, { qos: 1 }, (err) => {
      if (err) logger.error(`MqttServer subscribe failed: ${err.message}`);
    });
  }

  async _onMessage(topic, payload) {
    const parsed = parseTopic(topic);
    if (!parsed) return;

    if (parsed.kind === 'status') {
      const state = payload.toString().trim();
      this.presence.set(parsed.device, state);
      logger.info(`MqttServer: ${parsed.device} is ${state}`);
      await this._applyPresence(parsed.device, state);
      return;
    }

    const body = parseJson(payload.toString());
    if (body === undefined) {
      logger.warn(`MqttServer: non-JSON payload on ${topic}`);
      return;
    }

    if (parsed.kind === 'response') return this._onResponse(parsed, body);
    return this._onTelemetry(parsed, body);
  }

  async _onTelemetry({ device: deviceName, slot }, msg) {
    const device = await this._getDevice(deviceName);
    if (!device) return;

    const cfg = this.categories.getCategory(device.category)?.subscribers?.[slot];
    // A slot of a capability the device lacks is dropped like an undeclared one.
    if (!cfg || !deviceModelsModel.allowsSlot(device, slot)) {
      logger.debug(`MqttServer: ${deviceName} has no subscriber slot "${slot}"`);
      return;
    }

    rawTap.publish({ deviceId: device.id, slot, transport: 'mqtt', raw: msg });
    telemetryWatchdog.record(device.id, slot);
    const decoded = decodeMsg({
      msg,
      deviceId: device.id,
      type: slot,
      msgType: cfg.messageType,
      params: cfg,
    });
    if (decoded) this.positions.updatePosition(decoded);
  }

  _onResponse({ device, name }, body) {
    const entry = this.pending.get(body?.id);
    if (!entry) {
      logger.debug(`MqttServer: response without pending call (id=${body?.id}) from ${device}/${name}`);
      return;
    }
    const label = `${entry.type} to ${entry.device}`;

    // envelope.success=false means the call itself failed (service unavailable, bridge
    // timeout, bad request). The service's own verdict lives inside `response`.
    if (body.success === false) {
      this._settle(body.id, { state: 'error', msg: `${label}: ${body.error || 'call failed'}` });
      return;
    }
    const r = body.response ?? {};
    const ok = Boolean(r.success || r.result);
    this._settle(body.id, { state: ok ? 'success' : 'error', msg: `${label} ${ok ? 'ok' : 'error'}` });
  }

  _settle(id, result) {
    const entry = this.pending.get(id);
    if (!entry) return;
    clearTimeout(entry.timer);
    this.pending.delete(id);
    entry.resolve(result);
  }

  _failAllPending(reason) {
    for (const id of [...this.pending.keys()]) {
      this._settle(id, { state: 'error', msg: reason });
    }
  }

  // Telemetry arrives at tens of Hz per drone: cache the name -> device lookup. The PROMISE is
  // cached, not its result: otherwise every message that arrives while the first query is in
  // flight starts another one (same as MavlinkServer). A miss is cached briefly, so an unknown
  // device warns once per window instead of once per message; a failed query is not cached.
  _getDevice(name) {
    const hit = this._devices.get(name);
    if (hit && Date.now() - hit.at < (hit.miss ? DEVICE_MISS_TTL_MS : DEVICE_CACHE_TTL_MS)) return hit.promise;
    const entry = { at: Date.now(), miss: false };
    entry.promise = this.devices.getByName(name).then(
      (device) => {
        if (!device) {
          entry.miss = true;
          logger.warn(`MqttServer: message from unknown device "${name}"`);
        }
        return device ?? null;
      },
      (err) => {
        this._devices.delete(name);
        throw err;
      }
    );
    this._devices.set(name, entry);
    return entry.promise;
  }

  // The broker publishes the drone's last will when its bridge dies: the device is OFFLINE now, not
  // DEVICE_TIMEOUT_MS after its last position. `online` only lifts that hold (see setPresence).
  async _applyPresence(deviceName, state) {
    if (state !== 'online' && state !== 'offline') return;
    const device = await this._getDevice(deviceName);
    if (device) await this.health.setPresence(device.id, state === 'online');
  }
}
