import { eventsController } from '../../controllers/events.js';
import { logger } from '../../common/logger.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { ARM_STATE, FLIGHT_MODE, FLIGHT_PHASE } from '../../config/status.js';
import { applyPatch, createDefaultPosition } from './positionReducers.js';

// Session-volatile flight and mission attributes that must NOT be resurrected from PositionHistory on startup:
// a powered-off device hydrated from yesterday's flight must keep its map position without looking IN_AIR / ARMED.
const VOLATILE_HYDRATE_KEYS = [
  'localOrigin',
  'armState',
  'flightMode',
  'flightModeRaw',
  'flightPhase',
  'flightPhaseRaw',
  'vtolState',
  'vtolStateRaw',
  'failsafe',
  'flightCheck',
  'controlSource',
  'controlSourceRaw',
  'controlAuthority',
  'missionExecState',
  'missionExecStateRaw',
  'missionExecWp',
  'missionExecSpeed',
  'missionEvents',
  'commandAcks',
  'wp_reached',
  'mission_state',
  'uav_state',
  'gps',
  'attitude',
  'radio',
  'obstacle_info',
  'obstacleAt',
  'batteryAt',
  'trajectory',
];

// Patch keys the server itself writes (mission reset, "set home"): a patch with nothing else is not telemetry.
const SERVER_PATCH_KEYS = ['deviceId', 'wp_reached', 'setHome'];

const positions = {};
const camera = {};

const DEVICE_INFO_TTL_MS = 15_000;
const deviceInfoCache = new Map(); // deviceId -> { device, expiresAt }
const warnedDuplicateSysId = new Set(); // `${deviceId}:${systemId}`

let _getDeviceInfo = null;
let _getMavlinkServer = null;
let _getMavlinkDevicesBySysId = null;

async function cachedDeviceInfo(deviceId) {
  if (!_getDeviceInfo || deviceId == null) return null;
  const now = Date.now();
  const cached = deviceInfoCache.get(deviceId);
  if (cached && cached.expiresAt > now) return cached.device;
  try {
    const device = await _getDeviceInfo(deviceId);
    deviceInfoCache.set(deviceId, { device: device ?? null, expiresAt: now + DEVICE_INFO_TTL_MS });
    return device ?? null;
  } catch (err) {
    logger.debug(`positionsModel: device lookup failed for id=${deviceId}: ${err.message}`);
    return null;
  }
}

async function checkDualProtocolCollision(device, systemId) {
  if (!device || (device.protocol ?? 'ros') === 'mavlink') return;
  const mavlinkServer = _getMavlinkServer?.();
  if (!mavlinkServer?.presenceOf(systemId)?.online) return;
  const key = `${device.id}:${systemId}`;
  if (warnedDuplicateSysId.has(key)) return;
  warnedDuplicateSysId.add(key);

  let mavlinkNames = '';
  if (_getMavlinkDevicesBySysId) {
    try {
      const mavDevices = (await _getMavlinkDevicesBySysId(systemId)) ?? [];
      if (mavDevices.length > 0) mavlinkNames = ` (${mavDevices.map((d) => d.name).join(', ')})`;
    } catch {
      // keep the warning without device names if the lookup fails
    }
  }
  const message = `${device.name} (${device.protocol ?? 'ros'}) reports MAVLink system_id ${systemId}, which is already online via MAVLink${mavlinkNames}: the same vehicle must not be registered under two protocols`;
  logger.warn(`positionsModel: ${message}`);
  eventsController.addEvent({
    type: 'warning',
    deviceId: device.id,
    attributes: { action: 'DuplicateProtocol', message },
  });
}

export class positionsModel {
  /**
   * Injects runtime providers (device metadata and MAVLink presence) so `positionsModel` stays
   * free of circular imports and database dependencies in unit tests.
   */
  static configure({ getDeviceInfo = null, getMavlinkServer = null, getMavlinkDevicesBySysId = null } = {}) {
    _getDeviceInfo = getDeviceInfo;
    _getMavlinkServer = getMavlinkServer;
    _getMavlinkDevicesBySysId = getMavlinkDevicesBySysId;
    deviceInfoCache.clear();
    warnedDuplicateSysId.clear();
  }

  static async getAll(query) {
    return positions;
  }

  // Synchronous on purpose: it only reads the in-memory cache. missionSignals and events.js call it
  // without `await`; while it was async they read a Promise, and the mission anomalies,
  // wp_reached and the event position never worked (test/test-mission-signals.js).
  static getByDeviceId(deviceId) {
    return positions[deviceId];
  }
  // Posiciones cacheadas de una lista de ids (para GET /positions?id=31&id=42).
  // Devuelve solo las que existen en caché, como array.
  static async getByDeviceIds(ids) {
    return ids.map((id) => positions[id]).filter((p) => p !== undefined);
  }
  static async getCamera() {
    return camera;
  }
  /**
   * Precarga la caché en RAM con filas del histórico (una por device), para que
   * el mapa no aparezca vacío al arrancar hasta que llegue telemetría nueva.
   * No pisa un device que ya tenga posición viva en caché.
   * @param {object[]} rows - filas planas de PositionHistory.
   * @returns {number} cantidad de devices hidratados.
   */
  static hydrate(rows) {
    let count = 0;
    for (const row of rows) {
      if (!row || row.deviceId === undefined || row.deviceId === null) continue;
      if (positions[row.deviceId] !== undefined) continue; // ya hay dato vivo
      // Session-volatile flight/mission states (and EKF localOrigin) belong to the previous session:
      // restore the last map position cleanly while resetting live vehicle state to UNKNOWN.
      const attributes = { ...(row.attributes || {}) };
      for (const key of VOLATILE_HYDRATE_KEYS) delete attributes[key];
      attributes.armState = ARM_STATE.UNKNOWN;
      attributes.flightMode = FLIGHT_MODE.UNKNOWN;
      attributes.flightPhase = FLIGHT_PHASE.UNKNOWN;
      attributes.wp_reached = null;
      attributes.obstacle_info = [null, null, null, null, null, null];
      attributes.obstacleAt = [null, null, null, null, null, null];
      positions[row.deviceId] = {
        receivedAt: null,
        deviceId: row.deviceId,
        latitude: row.latitude ?? undefined,
        longitude: row.longitude ?? undefined,
        altitude: row.altitude ?? undefined,
        course: row.course ?? 0.0,
        speed: row.speed ?? 0.0,
        accuracy: 0.0,
        deviceTime: row.deviceTime ?? row.fixTime ?? undefined,
        attributes,
      };
      count += 1;
    }
    logger.info(`positionsModel hydrated ${count} device(s) from history`);
    return count;
  }
  static updateCamera(payload) {
    camera[payload.deviceId] = payload;
  }
  static removePosition({ id }) {
    delete positions[id];
    deviceInfoCache.delete(id);
    for (const key of warnedDuplicateSysId) {
      if (key.startsWith(`${id}:`)) warnedDuplicateSysId.delete(key);
    }
    logger.debug(`Position removed for device id=${id}`);
  }
  static async updatePosition(payload, options = {}) {
    if (payload === null) {
      return null;
    }

    positions[payload.deviceId] ??= createDefaultPosition(payload.deviceId);
    const position = positions[payload.deviceId];

    const needsDeviceInfo =
      (Object.hasOwn(payload, 'batteryLevel') && options.lowBatteryPercent == null) || payload.systemId != null;
    const device = needsDeviceInfo ? await cachedDeviceInfo(payload.deviceId) : null;

    const lowBatteryPercent =
      options.lowBatteryPercent ?? (device?.deviceModel ? deviceModelsModel.lowBatteryOf(device.deviceModel) : null);

    const now = Date.now();
    if (Object.keys(payload).some((key) => !SERVER_PATCH_KEYS.includes(key))) position.receivedAt = now;

    for (const effect of applyPatch(position, payload, now, { lowBatteryPercent })) {
      // Who closes the task is the mission's business (missionSMModel), not the position cache's.
      if (effect.missionStopped) eventBus.emitSafe(EVENTS.DEVICE_MISSION_STOPPED, effect.missionStopped);
      // Which event a failsafe is depends on the mission (missionIncidents).
      else if (effect.failsafe) eventBus.emitSafe(EVENTS.DEVICE_FAILSAFE, effect.failsafe);
      else eventsController.addEvent(effect);
    }

    // `emit`, not `emitSafe`: with nobody listening it must not warn on every message.
    eventBus.emit(EVENTS.TELEMETRY_PATCH, payload);

    if (payload.systemId != null) {
      await checkDualProtocolCollision(device, payload.systemId);
    }

    return position;
  }
}
