import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { EventEmitter } from 'node:events';
import { MqttServer } from '../../models/mqtt/MqttServer.js';
import { parseTopic, requestTopic } from '../../models/mqtt/mqttTopics.js';

// MqttServer against a fake client: no broker. The fake records what is published and lets
// a test play the drone by feeding `message` events back in.

class FakeClient extends EventEmitter {
  connected = true;
  published = [];
  subscribed = [];
  publish(topic, payload, opts, cb) {
    this.published.push({ topic, payload: JSON.parse(payload), opts });
    cb?.();
  }
  subscribe(topics, opts, cb) {
    this.subscribed.push(topics);
    cb?.();
  }
  end() {}
}

const DEVICE = { id: 7, name: 'uav1', category: 'cat' };
const CATEGORY = {
  subscribers: { position: { name: '/gps', messageType: 'sensor_msgs/NavSatFix' } },
  services: { command_mission: { name: '/start', messageType: 'std_srvs/SetBool' } },
};

function setup({ timeoutMs = 50, category = CATEGORY, getByName } = {}) {
  const client = new FakeClient();
  const updates = [];
  const lookups = []; // device names asked to the registry
  const presenceCalls = []; // what reached the device health monitor
  const server = new MqttServer('mqtt://test', {
    connect: () => client,
    timeoutMs,
    deps: {
      devices: {
        getDevice: async () => DEVICE,
        getByName:
          getByName ??
          (async (n) => {
            lookups.push(n);
            return n === 'uav1' ? DEVICE : null;
          }),
      },
      positions: { updatePosition: (p) => updates.push(p) },
      categories: { getCategory: () => category },
      health: { setPresence: async (id, online) => presenceCalls.push({ id, online }) },
    },
  });
  const droneSays = (topic, body) =>
    client.emit('message', topic, Buffer.from(typeof body === 'string' ? body : JSON.stringify(body)));
  return { client, server, updates, droneSays, lookups, presenceCalls };
}

const call = (server) => server.sendCommand({ uav_id: 7, type: 'command_mission', attributes: { data: true } });
const tick = () => new Promise((r) => setImmediate(r));

describe('mqttTopics', () => {
  test('parses the three inbound shapes and rejects the rest', () => {
    assert.deepEqual(parseTopic('muav/uav1/pub/position'), { kind: 'pub', device: 'uav1', slot: 'position' });
    assert.deepEqual(parseTopic('muav/uav1/srv/command_mission/response'), {
      kind: 'response',
      device: 'uav1',
      name: 'command_mission',
    });
    assert.deepEqual(parseTopic('muav/uav1/status'), { kind: 'status', device: 'uav1' });
    assert.equal(parseTopic('muav/uav1/srv/command_mission/request'), null);
    assert.equal(parseTopic('other/uav1/status'), null);
  });

  test('builds the request topic', () => {
    assert.equal(requestTopic('uav1', 'command_mission'), 'muav/uav1/srv/command_mission/request');
  });
});

describe('MqttServer: connection', () => {
  test('subscribes on every connect (clean session)', () => {
    const { client } = setup();
    client.emit('connect');
    client.emit('connect');
    assert.equal(client.subscribed.length, 2);
    assert.ok(client.subscribed[0].includes('muav/+/pub/+'));
  });

  test('connectionState follows the broker connection, in the ROS state words', () => {
    const { client, server } = setup();
    assert.equal(server.connectionState(), 'connect');
    client.connected = false;
    assert.equal(server.connectionState(), 'disconnect');
  });

  test('presence is tracked from the retained status topic', async () => {
    const { server, droneSays } = setup();
    droneSays('muav/uav1/status', 'online');
    await tick();
    assert.equal(server.getPresence('uav1'), 'online');
    assert.equal(server.getPresence('ghost'), 'unknown');
  });

  // The broker publishes the drone's last will when its bridge dies: the device must go OFFLINE then,
  // not DEVICE_TIMEOUT_MS after its last position.
  test('the last will reaches the device health monitor; `online` lifts the hold', async () => {
    const { droneSays, presenceCalls } = setup();
    droneSays('muav/uav1/status', 'offline');
    await tick();
    droneSays('muav/uav1/status', 'online');
    await tick();
    assert.deepEqual(presenceCalls, [
      { id: 7, online: false },
      { id: 7, online: true },
    ]);
  });

  test('a status of a device the registry does not know, or a payload that is not a state, changes nothing', async () => {
    const { droneSays, presenceCalls, server } = setup();
    droneSays('muav/ghost/status', 'offline');
    droneSays('muav/uav1/status', 'rebooting');
    await tick();
    assert.deepEqual(presenceCalls, []);
    assert.equal(server.getPresence('uav1'), 'rebooting', 'the raw value is still remembered');
  });
});

describe('MqttServer: device lookup cache', () => {
  const position = { header: { seq: 3 }, latitude: 37.1, longitude: -5.9, altitude: 10 };

  // Seen as a cost: every message that arrived while the first query was in flight started another.
  test('messages that arrive while the first lookup is in flight share it', async () => {
    let calls = 0;
    let release;
    const gate = new Promise((r) => (release = r));
    const { droneSays, updates } = setup({
      getByName: async () => {
        calls++;
        await gate;
        return DEVICE;
      },
    });
    for (let i = 0; i < 5; i++) droneSays('muav/uav1/pub/position', position);
    await tick();
    release();
    await tick();
    await tick();
    assert.equal(calls, 1);
    assert.equal(updates.length, 5, 'every message still gets through');
  });

  test('an unknown device is looked up once per window, not once per message', async () => {
    const { droneSays, lookups } = setup();
    for (let i = 0; i < 4; i++) droneSays('muav/ghost/pub/position', position);
    await tick();
    await tick();
    assert.deepEqual(lookups, ['ghost']);
  });

  test('a failed lookup is not cached and does not crash: the next message asks again', async () => {
    let calls = 0;
    const { droneSays, updates } = setup({
      getByName: async () => {
        if (++calls === 1) throw new Error('db down');
        return DEVICE;
      },
    });
    droneSays('muav/uav1/pub/position', position);
    await tick();
    await tick();
    assert.equal(updates.length, 0);
    droneSays('muav/uav1/pub/position', position);
    await tick();
    await tick();
    assert.equal(calls, 2);
    assert.equal(updates.length, 1);
  });
});

describe('MqttServer: telemetry', () => {
  test('decodes a pub message into a position update', async () => {
    const { updates, droneSays } = setup();
    droneSays('muav/uav1/pub/position', { header: { seq: 3 }, latitude: 37.1, longitude: -5.9, altitude: 10 });
    await tick();
    assert.equal(updates.length, 1);
    assert.equal(updates[0].deviceId, 7);
    assert.equal(updates[0].latitude, 37.1);
  });

  test('NaN in a payload does not drop the message', async () => {
    const { updates, droneSays } = setup();
    droneSays('muav/uav1/pub/position', '{"header":{"seq":1},"latitude":37.1,"longitude":-5.9,"altitude":NaN}');
    await tick();
    assert.equal(updates.length, 1);
    assert.equal(updates[0].latitude, 37.1);
  });

  test('unknown device, unknown slot and garbage are ignored', async () => {
    const { updates, droneSays } = setup();
    droneSays('muav/ghost/pub/position', { latitude: 1 });
    droneSays('muav/uav1/pub/nothing', { latitude: 1 });
    droneSays('muav/uav1/pub/position', 'not json');
    await tick();
    assert.equal(updates.length, 0);
  });
});

describe('MqttServer: service calls', () => {
  test('publishes an enveloped request, QoS 1, not retained', async () => {
    const { client, server } = setup();
    const p = call(server);
    await tick();
    const [sent] = client.published;
    assert.equal(sent.topic, 'muav/uav1/srv/command_mission/request');
    assert.equal(sent.opts.qos, 1);
    assert.equal(sent.opts.retain, false);
    assert.deepEqual(sent.payload.request, { data: true });
    assert.equal(sent.payload.ttlMs, 5000, 'a service request expires too: a late command_mission must not arm a drone');
    assert.equal(typeof sent.payload.id, 'string');
    assert.equal(typeof sent.payload.ts, 'number');
    client.emit('message', 'muav/uav1/srv/command_mission/response', Buffer.from(JSON.stringify({ id: sent.payload.id, success: true, response: { success: true } })));
    assert.equal((await p).state, 'success');
  });

  test('the service verdict inside `response` decides success', async () => {
    const { client, server, droneSays } = setup();
    const p = call(server);
    await tick();
    droneSays('muav/uav1/srv/command_mission/response', {
      id: client.published[0].payload.id,
      success: true,
      response: { success: false },
    });
    assert.equal((await p).state, 'error');
  });

  test('envelope success=false reports the drone-side error', async () => {
    const { client, server, droneSays } = setup();
    const p = call(server);
    await tick();
    droneSays('muav/uav1/srv/command_mission/response', {
      id: client.published[0].payload.id,
      success: false,
      error: 'service not available',
    });
    const r = await p;
    assert.equal(r.state, 'error');
    assert.match(r.msg, /service not available/);
  });

  test('concurrent calls of the same type are correlated by id', async () => {
    const { client, server, droneSays } = setup();
    const a = call(server);
    const b = call(server);
    await tick();
    const [first, second] = client.published.map((m) => m.payload.id);
    droneSays('muav/uav1/srv/command_mission/response', { id: second, success: true, response: { success: false } });
    droneSays('muav/uav1/srv/command_mission/response', { id: first, success: true, response: { success: true } });
    assert.equal((await a).state, 'success');
    assert.equal((await b).state, 'error');
  });

  test('times out and clears the pending call', async () => {
    const { server } = setup({ timeoutMs: 20 });
    const r = await call(server);
    assert.equal(r.state, 'error');
    assert.match(r.msg, /timeout/);
    assert.equal(server.pending.size, 0);
  });

  test('a late response after the timeout is ignored', async () => {
    const { client, server, droneSays } = setup({ timeoutMs: 20 });
    await call(server);
    droneSays('muav/uav1/srv/command_mission/response', {
      id: client.published[0].payload.id,
      success: true,
      response: { success: true },
    });
    assert.equal(server.pending.size, 0);
  });

  test('a service the category does not declare is a warning and sends nothing', async () => {
    const { client, server } = setup({ category: { services: {} } });
    const r = await call(server);
    assert.equal(r.state, 'warning');
    assert.equal(client.published.length, 0);
  });

  test('fails fast when the broker is down', async () => {
    const { client, server } = setup();
    client.connected = false;
    const r = await call(server);
    assert.equal(r.state, 'error');
    assert.equal(client.published.length, 0);
  });

  test('losing the broker connection fails pending calls instead of waiting for the timeout', async () => {
    const { client, server } = setup({ timeoutMs: 5000 });
    const p = call(server);
    await tick();
    client.emit('close');
    const r = await p;
    assert.equal(r.state, 'error');
    assert.equal(server.pending.size, 0);
  });
});

const PUBLISHER_CATEGORY = {
  ...CATEGORY,
  publishers: { vehicle_command: { name: '/fmu/in/vehicle_command', messageType: 'px4_msgs/msg/VehicleCommand' } },
};
const GIMBAL = { param1: 10, param2: 20, param3: NaN, param4: NaN, param5: 4, command: 1000 };
const publish = (server, extra = {}) =>
  server.sendCommand({ uav_id: 7, type: 'vehicle_command', attributes: GIMBAL, block: 'publishers', ...extra });

describe('MqttServer: publishers (a topic the GCS publishes on the drone)', () => {
  test('publishes the enveloped message on cmd/<key>, QoS 1, not retained, and does not wait for an answer', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY });
    const r = await publish(server);
    assert.equal(r.state, 'success');
    const [sent] = client.published;
    assert.equal(sent.topic, 'muav/uav1/cmd/vehicle_command');
    assert.equal(sent.opts.qos, 1);
    assert.equal(sent.opts.retain, false);
    assert.equal(typeof sent.payload.id, 'string');
    assert.equal(typeof sent.payload.ts, 'number');
    assert.equal(sent.payload.ttlMs, 5000);
    assert.equal(sent.payload.request, undefined, 'a publish carries a `message`, not a `request`');
    assert.equal(server.pending.size, 0, 'nothing is left waiting for a response');
  });

  test('a NaN travels as null plus its JSON Pointer in `nan`, so the envelope stays standard JSON', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY });
    await publish(server);
    const { message, nan } = client.published[0].payload;
    assert.deepEqual(message, { param1: 10, param2: 20, param3: null, param4: null, param5: 4, command: 1000 });
    assert.deepEqual(nan, ['/param3', '/param4']);
  });

  test('no `nan` field when nothing was NaN', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY });
    await publish(server, { attributes: { param1: 1 } });
    assert.equal('nan' in client.published[0].payload, false);
  });

  test('the same NaN rule applies to a service request', async () => {
    const { client, server } = setup();
    const p = server.sendCommand({ uav_id: 7, type: 'command_mission', attributes: { data: NaN } });
    await tick();
    assert.deepEqual(client.published[0].payload.request, { data: null });
    assert.deepEqual(client.published[0].payload.nan, ['/data']);
    client.emit('message', 'muav/uav1/srv/command_mission/response', Buffer.from(JSON.stringify({ id: client.published[0].payload.id, success: true, response: {} })));
    await p;
  });

  test('the command lifetime is configurable', async () => {
    const client = new FakeClient();
    const server = new MqttServer('mqtt://test', {
      connect: () => client,
      commandTtlMs: 1500,
      deps: {
        devices: { getDevice: async () => DEVICE, getByName: async () => DEVICE },
        positions: { updatePosition() {} },
        categories: { getCategory: () => PUBLISHER_CATEGORY },
        health: { setPresence: async () => {} },
      },
    });
    await publish(server);
    assert.equal(client.published[0].payload.ttlMs, 1500);
  });

  test('a publisher the category does not declare is a warning and sends nothing', async () => {
    const { client, server } = setup({ category: CATEGORY });
    const r = await publish(server);
    assert.equal(r.state, 'warning');
    assert.match(r.msg, /publisher/);
    assert.equal(client.published.length, 0);
  });

  test('a key that is only a service is not published as a command, and the other way round', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY });
    assert.equal((await publish(server, { type: 'command_mission' })).state, 'warning');
    assert.equal((await server.sendCommand({ uav_id: 7, type: 'vehicle_command', attributes: {} })).state, 'warning');
    assert.equal(client.published.length, 0);
  });

  test('actions are still not bridged', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY });
    const r = await server.sendCommand({ uav_id: 7, type: 'go', attributes: {}, block: 'actions' });
    assert.equal(r.state, 'warning');
    assert.equal(client.published.length, 0);
  });

  test('fails fast when the broker is down, and reports a refused publish', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY });
    client.connected = false;
    assert.equal((await publish(server)).state, 'error');
    assert.equal(client.published.length, 0);

    client.connected = true;
    client.publish = (_topic, _payload, _opts, cb) => cb(new Error('refused'));
    const r = await publish(server);
    assert.equal(r.state, 'error');
    assert.match(r.msg, /refused/);
  });

  test('a broker that never acks is an error at the timeout, not a hang', async () => {
    const { client, server } = setup({ category: PUBLISHER_CATEGORY, timeoutMs: 20 });
    client.publish = () => {};
    const r = await publish(server);
    assert.equal(r.state, 'error');
    assert.match(r.msg, /did not take it in time/);
  });
});
