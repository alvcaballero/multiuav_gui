import { test, describe, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import { positionsModel } from '../../models/positions/positions.js';
import {
  applyPatch,
  COMMAND_ACKS_KEPT,
  createDefaultPosition,
  MISSION_EVENT_REPEAT_MS,
  MISSION_EVENTS_KEPT,
} from '../../models/positions/positionReducers.js';
import { ARM_STATE, FLIGHT_MODE, FLIGHT_PHASE, MISSION_EVENT, MISSION_STOP_REASON } from '../../config/status.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { eventsController } from '../../controllers/events.js';
import { positionsController } from '../../controllers/positions.js';
import { OBSTACLE_STALE_MS } from '../../config/config.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';

// What positionsModel.updatePosition does with each kind of telemetry patch. Born as
// characterization tests (to prove the reducer extraction changed nothing), then the known
// quirks were fixed and their assertions flipped.
//
// Open question, deliberately NOT pinned as correct: a boolean `threat` (std_msgs/Bool, declared
// by px4_mavros) never raises the alarm because `true == 2` is false. What
// `true` should mean is a hardware decision; see the threat tests below.
//
// Run through `pnpm test` (it sets DB=false DB_STORAGE=:memory:), never a bare `node --test`.

// Threat events would hit the DB; capture them instead.
const emitted = [];
eventsController.addEvent = (event) => {
  emitted.push(event);
};

// The position cache is module-global: one fresh deviceId per test keeps them independent.
let nextId = 9000;
const newId = () => nextId++;
const update = (deviceId, patch) => positionsModel.updatePosition({ deviceId, ...patch });

beforeEach(() => {
  emitted.length = 0;
});

describe('updatePosition: entry and defaults', () => {
  test('null payload is ignored', async () => {
    assert.equal(await positionsModel.updatePosition(null), null);
  });

  test('first payload creates the default state', async () => {
    const id = newId();
    const pos = await update(id, {});
    assert.deepEqual(pos, {
      deviceId: id,
      accuracy: 0,
      speed: 0,
      course: 0,
      receivedAt: null,
      attributes: {
        batteryLevel: null,
        gimbal: null,
        obstacle_info: [null, null, null, null, null, null],
        obstacleAt: [null, null, null, null, null, null],
        takeoff_height: 400,
        wp_reached: null,
        armState: 'UNKNOWN',
        flightMode: 'UNKNOWN',
        flightPhase: 'UNKNOWN',
        alarm: 'UNDEFINED',
      },
    });
  });

  test('returns the cached object, readable through getByDeviceId', async () => {
    const id = newId();
    const pos = await update(id, { speed: 3 });
    assert.equal(await positionsModel.getByDeviceId(id), pos);
  });

  test('a partial payload keeps every field it does not carry', async () => {
    const id = newId();
    await update(id, { latitude: 37.1, longitude: -5.9, deviceTime: 'T0', altitude: 12, course: 90, speed: 4 });
    const pos = await update(id, { batteryLevel: 55 });
    assert.equal(pos.latitude, 37.1);
    assert.equal(pos.longitude, -5.9);
    assert.equal(pos.altitude, 12);
    assert.equal(pos.course, 90);
    assert.equal(pos.speed, 4);
    assert.equal(pos.attributes.batteryLevel, 55);
  });
});

describe('updatePosition: top-level fields', () => {
  test('latitude carries longitude and deviceTime with it', async () => {
    const pos = await update(newId(), { latitude: 37.1, longitude: -5.9, deviceTime: 'T0' });
    assert.equal(pos.latitude, 37.1);
    assert.equal(pos.longitude, -5.9);
    assert.equal(pos.deviceTime, 'T0');
  });

  test('altitude, course and speed are written independently', async () => {
    const id = newId();
    assert.equal((await update(id, { altitude: 42.5 })).altitude, 42.5);
    assert.equal((await update(id, { course: -90 })).course, -90);
    assert.equal((await update(id, { speed: 7.3 })).speed, 7.3);
  });
});

describe('updatePosition: attributes', () => {
  test('batteryLevel is parsed and rounded to an integer', async () => {
    assert.equal((await update(newId(), { batteryLevel: '87.4' })).attributes.batteryLevel, 87);
    assert.equal((await update(newId(), { batteryLevel: 87.5 })).attributes.batteryLevel, 88);
  });

  test('batteryLevel is NOT scaled here: a 0-1 value rounds to 0 or 1 (scaling is the decoder\'s params.scale)', async () => {
    assert.equal((await update(newId(), { batteryLevel: 0.87 })).attributes.batteryLevel, 1);
    assert.equal((await update(newId(), { batteryLevel: 0.4 })).attributes.batteryLevel, 0);
  });

  test('battery_low fires once when the level drops below the limit, with the level in the message', async () => {
    const id = newId();
    await update(id, { batteryLevel: 50 });
    assert.equal(emitted.length, 0);
    await update(id, { batteryLevel: 19 });
    assert.equal(emitted.length, 1);
    assert.equal(emitted[0].type, 'battery_low');
    assert.equal(emitted[0].deviceId, id);
    assert.equal(emitted[0].attributes.batteryLevel, 19);
    await update(id, { batteryLevel: 18 });
    await update(id, { batteryLevel: 5 });
    assert.equal(emitted.length, 1, 'a level still below the limit does not repeat the event');
  });

  test('battery_low: exactly the limit is not low, and a first sample already below it fires', async () => {
    await update(newId(), { batteryLevel: 20 });
    assert.equal(emitted.length, 0);
    await update(newId(), { batteryLevel: 12 });
    assert.equal(emitted.length, 1);
  });

  test('battery_low re-arms only after climbing back past the margin', async () => {
    const id = newId();
    await update(id, { batteryLevel: 10 });
    await update(id, { batteryLevel: 24 }); // above the limit but inside the margin (20 + 5)
    await update(id, { batteryLevel: 15 });
    assert.equal(emitted.length, 1, 'hovering around the limit does not flood');
    await update(id, { batteryLevel: 25 });
    await update(id, { batteryLevel: 15 });
    assert.equal(emitted.length, 2);
  });

  test('battery_low ignores a patch without battery and a level that is not a number', async () => {
    const id = newId();
    await update(id, { altitude: 10 });
    await update(id, { batteryLevel: 'n/a' });
    assert.equal(emitted.length, 0);
  });

  test('gimbal becomes a [x, y, z] array rounded to 1 decimal', async () => {
    const pos = await update(newId(), { gimbal: { x: 1.26, y: -2.04, z: 0 } });
    assert.deepEqual(pos.attributes.gimbal, [1.3, -2, 0]);
  });

  test('a gimbal patch without yaw keeps the cached yaw', async () => {
    const id = newId();
    await update(id, { gimbal: { x: 0, y: 0, z: 75 } });
    const pos = await update(id, { gimbal: { x: -30, y: 1 } });
    assert.deepEqual(pos.attributes.gimbal, [-30, 1, 75]);
  });

  test('a first gimbal patch without yaw leaves the yaw unknown (null), not 0', async () => {
    const pos = await update(newId(), { gimbal: { x: -30, y: 1 } });
    assert.deepEqual(pos.attributes.gimbal, [-30, 1, null]);
  });

  test('a real battery of 0 is a reading: the cache starts at null, not at 0', async () => {
    const id = newId();
    assert.equal((await update(id, {})).attributes.batteryLevel, null);
    assert.equal((await update(id, { batteryLevel: 0 })).attributes.batteryLevel, 0);
  });

  test('obstacle_info becomes [down, front, right, back, left, up] rounded to 1 decimal', async () => {
    const pos = await update(newId(), {
      obstacle_info: { down: 1.04, front: 2.06, right: 3, back: 4.44, left: 5.57, up: 6 },
    });
    assert.deepEqual(pos.attributes.obstacle_info, [1, 2.1, 3, 4.4, 5.6, 6]);
  });

  test('obstacle_info with missing sides keeps the previous value of those sides', async () => {
    const id = newId();
    const first = await update(id, { obstacle_info: { down: 1.5 } });
    assert.deepEqual(first.attributes.obstacle_info, [1.5, null, null, null, null, null]);
    const second = await update(id, { obstacle_info: { front: 2.04, up: 7 } });
    assert.deepEqual(second.attributes.obstacle_info, [1.5, 2, null, null, null, 7]);
    assert.equal(second.attributes.obstacleAt[2], null);
    assert.ok(second.attributes.obstacleAt[1] >= second.attributes.obstacleAt[0]);
  });

  test('a side whose sensor is not working is no data, +inf is "nothing in range"', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, { deviceId: 1, obstacle_info: { down: 3, down_health: 1, front: 8 } }, 1000);
    applyPatch(pos, { deviceId: 1, obstacle_info: { down: 3, down_health: 0, front: Infinity, right: NaN } }, 2000);
    assert.deepEqual(pos.attributes.obstacle_info, [null, 100, null, null, null, null]);
    assert.deepEqual(pos.attributes.obstacleAt, [null, 2000, null, null, null, null]);
  });

  test('a reading expires into no data when other telemetry keeps arriving', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, { deviceId: 1, obstacle_info: { down: 3 } }, 1000);
    applyPatch(pos, { deviceId: 1, speed: 1 }, 1000 + OBSTACLE_STALE_MS);
    assert.equal(pos.attributes.obstacle_info[0], 3);
    applyPatch(pos, { deviceId: 1, speed: 1 }, 1001 + OBSTACLE_STALE_MS);
    assert.equal(pos.attributes.obstacle_info[0], null);
    assert.equal(pos.attributes.obstacleAt[0], null);
  });

  test('gps, attitude and radio keep the last reading whole, rounded and stamped with the server time', () => {
    const pos = createDefaultPosition(newId());
    applyPatch(pos, { gps: { fix: 'FIX_3D', satellites: 12, hdop: 0.789 } }, 1000);
    assert.deepEqual(pos.attributes.gps, { fix: 'FIX_3D', satellites: 12, hdop: 0.79, at: 1000 });
    applyPatch(pos, { gps: { fix: 'NO_FIX' } }, 2000);
    assert.deepEqual(pos.attributes.gps, { fix: 'NO_FIX', at: 2000 }, 'the old satellites are not kept');

    applyPatch(pos, { attitude: { roll: 1.234, pitch: -5.678 } }, 3000);
    applyPatch(pos, { attitude: { roll: NaN, pitch: 0 } }, 4000);
    assert.deepEqual(pos.attributes.attitude, { roll: 1.2, pitch: -5.7, at: 3000 });

    applyPatch(pos, { radio: { rssi: 180, noise: 60 } }, 5000);
    assert.deepEqual(pos.attributes.radio, { rssi: 180, noise: 60, at: 5000 });
  });

  test('a vehicle that reports none of them has no such keys', () => {
    const { attributes } = createDefaultPosition(newId());
    for (const key of ['gps', 'attitude', 'radio']) assert.equal(key in attributes, false, key);
  });

  test('localposition is rounded to 2 decimals and stamps deviceTime with now', async () => {
    const pos = await update(newId(), { localposition: { x: 1.234, y: -5.678, z: 0.004 } });
    assert.deepEqual(pos.attributes.localposition, [1.23, -5.68, 0]);
    assert.ok(Math.abs(Date.now() - Date.parse(pos.deviceTime)) < 2000);
  });

  test('setHome snapshots the current latitude/longitude/altitude', async () => {
    const id = newId();
    await update(id, { latitude: 1, longitude: 2, deviceTime: 'T0' });
    await update(id, { altitude: 3 });
    const pos = await update(id, { setHome: true });
    assert.deepEqual(pos.attributes.home, [1, 2, 3]);
  });

  test('localOrigin is followed as home: PX4 moves its origin when it restarts', async () => {
    const id = newId();
    await update(id, { localOrigin: [1, 2, 231.1] });
    const pos = await update(id, { localOrigin: [1, 2, 231.28] });
    assert.deepEqual(pos.attributes.home, [1, 2, 231.28]);
    assert.deepEqual(pos.attributes.localOrigin, [1, 2, 231.28]);
  });

  test('localOrigin replaces a home restored from the history or saved by hand', async () => {
    const id = newId();
    positionsModel.hydrate([{ deviceId: id, attributes: { home: [1, 2, 2], homeExplicit: true } }]);
    assert.deepEqual((await update(id, { localOrigin: [1, 2, 1.34] })).attributes.home, [1, 2, 1.34]);

    const saved = newId();
    await update(saved, { latitude: 1, longitude: 2, altitude: 3, deviceTime: 'T0' });
    await update(saved, { setHome: true });
    assert.deepEqual((await update(saved, { localOrigin: [7, 8, 9] })).attributes.home, [7, 8, 9]);
  });

  test('the home of the autopilot does not replace the local origin: they are different points', async () => {
    const id = newId();
    await update(id, { localOrigin: [7, 8, 9] });
    assert.deepEqual((await update(id, { home: [1, 2, 3] })).attributes.home, [7, 8, 9]);
  });

  test('a localOrigin of the history is dropped: it belongs to the previous session', async () => {
    const id = newId();
    positionsModel.hydrate([{ deviceId: id, attributes: { home: [1, 2, 3], localOrigin: [1, 2, 3] } }]);
    const pos = await update(id, { home: [4, 5, 6] });
    assert.equal(pos.attributes.localOrigin, undefined);
    assert.deepEqual(pos.attributes.home, [4, 5, 6]);
  });

  test('a vehicle_status patch writes arm state, mode, failsafe and flightCheck', async () => {
    const pos = await update(newId(), {
      armState: ARM_STATE.ARMED,
      flightMode: FLIGHT_MODE.MISSION,
      flightModeRaw: 3,
      failsafe: false,
      flightCheck: true,
    });
    assert.equal(pos.attributes.armState, ARM_STATE.ARMED);
    assert.equal(pos.attributes.flightMode, FLIGHT_MODE.MISSION);
    assert.equal(pos.attributes.flightModeRaw, 3);
    assert.equal(pos.attributes.failsafe, false);
    assert.equal(pos.attributes.flightCheck, true);
  });

  test('systemId is kept when a later vehicle_status does not carry it', async () => {
    const id = newId();
    await update(id, { armState: ARM_STATE.ARMED, flightMode: FLIGHT_MODE.MISSION, failsafe: false, flightCheck: true, systemId: 2 });
    const pos = await update(id, { armState: ARM_STATE.DISARMED, flightMode: FLIGHT_MODE.MISSION, failsafe: false, flightCheck: true });
    assert.equal(pos.attributes.systemId, 2);
  });

  test('a source that carries only some of the vehicle state leaves the rest alone', async () => {
    const id = newId();
    await update(id, { armState: ARM_STATE.ARMED, flightMode: FLIGHT_MODE.OFFBOARD, failsafe: true });
    const pos = await update(id, { armState: ARM_STATE.DISARMED, flightPhase: FLIGHT_PHASE.ON_GROUND });
    assert.equal(pos.attributes.armState, ARM_STATE.DISARMED);
    assert.equal(pos.attributes.flightPhase, FLIGHT_PHASE.ON_GROUND);
    assert.equal(pos.attributes.flightMode, FLIGHT_MODE.OFFBOARD);
    assert.equal(pos.attributes.failsafe, true);
  });

  test('commandAck carries resultCmdAck with it', async () => {
    const pos = await update(newId(), { commandAck: 'ARM', resultCmdAck: 'ACCEPTED' });
    assert.equal(pos.attributes.commandAck, 'ARM');
    assert.equal(pos.attributes.resultCmdAck, 'ACCEPTED');
  });
});

describe('command ACK queue (attributes.commandAcks)', () => {
  const T0 = 1_000_000;
  const ack = (raw, result = 'ACCEPTED') => ({ commandAck: 'ARM', commandAckRaw: raw, resultCmdAck: result });

  test('every ack is queued, newest first, with what the client needs to attribute it', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, ack(400, 'DENIED'), T0);
    applyPatch(pos, ack(21196), T0 + 10);
    const [last, first] = pos.attributes.commandAcks;
    assert.equal(last.commandRaw, 21196);
    assert.equal(last.result, 'ACCEPTED');
    assert.equal(first.commandRaw, 400);
    assert.equal(first.result, 'DENIED');
    assert.equal(last.at, new Date(T0 + 10).toISOString());
  });

  test('two identical acks are two entries, and the second one has a bigger seq', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, ack(400), T0);
    applyPatch(pos, ack(400), T0);
    const [second, first] = pos.attributes.commandAcks;
    assert.equal(pos.attributes.commandAcks.length, 2);
    assert.ok(second.seq > first.seq, 'same clock reading must still give a new seq');
  });

  test('seq keeps growing when the clock starts over (a restarted server)', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, ack(400), T0 + 1000);
    applyPatch(pos, ack(400), T0);
    const [second, first] = pos.attributes.commandAcks;
    assert.ok(second.seq > first.seq);
  });

  test('only the last COMMAND_ACKS_KEPT are kept, the oldest go first', () => {
    const pos = createDefaultPosition(1);
    for (let i = 0; i < COMMAND_ACKS_KEPT + 3; i++) applyPatch(pos, ack(i), T0 + i);
    assert.equal(pos.attributes.commandAcks.length, COMMAND_ACKS_KEPT);
    assert.equal(pos.attributes.commandAcks[0].commandRaw, COMMAND_ACKS_KEPT + 2);
  });

  test('the plain attributes still hold the last ack', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, ack(400, 'DENIED'), T0);
    applyPatch(pos, ack(21196), T0 + 1);
    assert.equal(pos.attributes.commandAckRaw, 21196);
    assert.equal(pos.attributes.resultCmdAck, 'ACCEPTED');
  });

  test('a patch without an ack leaves the queue alone', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, ack(400), T0);
    applyPatch(pos, { batteryLevel: 50 }, T0 + 1);
    assert.equal(pos.attributes.commandAcks.length, 1);
  });
});

describe('updatePosition: wp_reached and flight phase are independent', () => {
  test('wp_reached writes independently without legacy uav_state/mission_state', async () => {
    const pos = await update(newId(), { wp_reached: 3 });
    assert.equal(pos.attributes.wp_reached, 3);
    assert.equal(pos.attributes.mission_state, undefined);
    assert.equal(pos.attributes.uav_state, undefined);
  });

  test('wp_reached without flightPhase keeps the phase it already had', async () => {
    const id = newId();
    assert.equal((await update(id, { wp_reached: 0 })).attributes.flightPhase, FLIGHT_PHASE.UNKNOWN);

    await update(id, { flightPhase: FLIGHT_PHASE.IN_AIR });
    const pos = await update(id, { wp_reached: 4 });
    assert.equal(pos.attributes.flightPhase, FLIGHT_PHASE.IN_AIR);
    assert.equal(pos.attributes.wp_reached, 4);
  });

  test('flightPhase alone leaves wp_reached alone', async () => {
    const pos = await update(newId(), { flightPhase: FLIGHT_PHASE.IN_AIR, flightPhaseRaw: 2 });
    assert.equal(pos.attributes.flightPhase, FLIGHT_PHASE.IN_AIR);
    assert.equal(pos.attributes.flightPhaseRaw, 2);
    assert.equal(pos.attributes.wp_reached, null);
  });

  test('hydrate restores map position but resets volatile flight and mission states', () => {
    const id = newId();
    const count = positionsModel.hydrate([
      {
        deviceId: id,
        latitude: 37.2,
        longitude: -6.7,
        altitude: 42,
        course: 90,
        speed: 5,
        deviceTime: '2026-01-01T10:00:00.000Z',
        attributes: {
          batteryLevel: 72,
          home: [37.2, -6.7, 10],
          localOrigin: [37.2, -6.7, 10],
          armState: 'ARMED',
          flightPhase: 'IN_AIR',
          flightMode: 'RTL',
          vtolState: 'FW',
          failsafe: true,
          missionExecState: 'RUNNING',
          wp_reached: 4,
          mission_state: 'running',
          uav_state: 'ok',
          gps: { fix: 'FIX_3D', satellites: 14, at: 1 },
          attitude: { roll: 3, pitch: 2, at: 1 },
          radio: { rssi: 190, at: 1 },
        },
      },
    ]);
    assert.equal(count, 1);
    const pos = positionsModel.getByDeviceId(id);
    assert.equal(pos.latitude, 37.2);
    assert.equal(pos.attributes.batteryLevel, 72);
    assert.deepEqual(pos.attributes.home, [37.2, -6.7, 10]);
    assert.equal(pos.attributes.localOrigin, undefined);
    assert.equal(pos.attributes.armState, 'UNKNOWN');
    assert.equal(pos.attributes.flightPhase, 'UNKNOWN');
    assert.equal(pos.attributes.flightMode, 'UNKNOWN');
    assert.equal(pos.attributes.vtolState, undefined);
    assert.equal(pos.attributes.failsafe, undefined);
    assert.equal(pos.attributes.missionExecState, undefined);
    assert.equal(pos.attributes.wp_reached, null);
    assert.equal(pos.attributes.mission_state, undefined);
    assert.equal(pos.attributes.uav_state, undefined);
    for (const key of ['gps', 'attitude', 'radio']) assert.equal(pos.attributes[key], undefined, key);
  });
});

describe('updatePosition: sensors_humidity', () => {
  test('maps the six channels to their attribute names', async () => {
    const pos = await update(newId(), { sensors_humidity: [1, 2, 3, 4, 5, 6] });
    const a = pos.attributes;
    assert.deepEqual([a.MIC_1, a.MIC_2, a.MIC_3, a.Metano, a.Alcohol, a.CO], [1, 2, 3, 4, 5, 6]);
  });

  test('a shorter array only touches the channels it has', async () => {
    const id = newId();
    await update(id, { sensors_humidity: [1, 2, 3, 4, 5, 6] });
    const a = (await update(id, { sensors_humidity: [9] })).attributes;
    assert.deepEqual([a.MIC_1, a.MIC_2, a.CO], [9, 2, 6]);
  });

  test('a reading of 0 is a real value and replaces the previous one', async () => {
    const id = newId();
    await update(id, { sensors_humidity: [7, 8, 9, 1, 1, 1] });
    const a = (await update(id, { sensors_humidity: [0, 0, 0, 0, 0, 0] })).attributes;
    assert.deepEqual([a.MIC_1, a.MIC_2, a.MIC_3, a.Metano, a.Alcohol, a.CO], [0, 0, 0, 0, 0, 0]);
  });
});

describe('updatePosition: threat', () => {
  test('2 raises "threat" and emits one warning; repeating it emits nothing', async () => {
    const id = newId();
    const pos = await update(id, { threat: 2 });
    assert.equal(pos.attributes.alarm, 'threat');
    assert.equal(emitted.length, 1);
    assert.equal(emitted[0].type, 'warning');
    assert.equal(emitted[0].deviceId, id);
    assert.equal(emitted[0].attributes.action, 'Thread');
    assert.equal(emitted[0].attributes.message, 'Detected a threat');

    await update(id, { threat: 2 });
    assert.equal(emitted.length, 1);
  });

  test('3 moves to "confirm" and emits once; any other value clears to "None" silently', async () => {
    const id = newId();
    await update(id, { threat: 2 });
    const confirmed = await update(id, { threat: 3 });
    assert.equal(confirmed.attributes.alarm, 'confirm');
    assert.equal(emitted.length, 2);
    assert.equal(emitted[1].attributes.message, 'Confirmed a threat');

    await update(id, { threat: 3 });
    assert.equal(emitted.length, 2);

    const cleared = await update(id, { threat: 0 });
    assert.equal(cleared.attributes.alarm, 'None');
    assert.equal(emitted.length, 2);

    await update(id, { threat: 2 });
    assert.equal(emitted.length, 3);
  });

  test('OPEN: a boolean threat (std_msgs/Bool) is not 2 or 3, so it never raises the alarm', async () => {
    const pos = await update(newId(), { threat: true });
    assert.equal(pos.attributes.alarm, 'None');
    assert.equal(emitted.length, 0);
  });

  test('the event position is where the vehicle is (stored state), not what the threat message carries', async () => {
    const id = newId();
    await update(id, { latitude: 10, longitude: 20, altitude: 30, deviceTime: 'T0' });
    await update(id, { threat: 2 });
    assert.deepEqual(emitted[0].attributes.positions, { latitude: 10, longitude: 20, altitude: 30 });
  });

  test('the event carries the position when the payload itself has one', async () => {
    await update(newId(), { threat: 2, latitude: 1, longitude: 2, altitude: 3, deviceTime: 'T0' });
    assert.deepEqual(emitted[0].attributes.positions, { latitude: 1, longitude: 2, altitude: 3 });
  });
});

describe('positionReducers: pure module', () => {
  test('applyPatch returns the threat event instead of emitting it', () => {
    const pos = createDefaultPosition(1);
    const effects = applyPatch(pos, { deviceId: 1, threat: 2 });
    assert.equal(effects.length, 1);
    assert.equal(effects[0].attributes.message, 'Detected a threat');
    assert.equal(pos.attributes.alarm, 'threat');
    assert.equal(emitted.length, 0);
  });

  test('createDefaultPosition never shares its arrays between devices', () => {
    const a = createDefaultPosition(1);
    const b = createDefaultPosition(2);
    a.attributes.obstacle_info[0] = 99;
    assert.equal(b.attributes.gimbal, null, 'no sample yet: unknown, not a centred gimbal');
    assert.equal(b.attributes.obstacle_info[0], null);
  });

  test('failsafe is reported on its transitions only, and "not reported" is not false', () => {
    const pos = createDefaultPosition(1);
    const run = (patch) => applyPatch(pos, { deviceId: 1, ...patch });
    assert.deepEqual(run({ armState: ARM_STATE.ARMED }), []);
    assert.deepEqual(run({ failsafe: false }), []);
    assert.deepEqual(run({ failsafe: true }), [{ failsafe: { deviceId: 1, active: true } }]);
    assert.deepEqual(run({ failsafe: true }), []);
    assert.deepEqual(run({ failsafe: undefined }), []);
    assert.deepEqual(run({ failsafe: false }), [{ failsafe: { deviceId: 1, active: false } }]);
  });
});

describe('positions freshness', () => {
  const read = async (query) => {
    let body;
    await positionsController.getAll({ query }, { json: (b) => (body = b) });
    return body;
  };

  test('telemetry stamps receivedAt, a server-side patch does not', async () => {
    const id = newId();
    await update(id, { wp_reached: null });
    assert.equal(positionsModel.getByDeviceId(id).receivedAt, null);
    const before = Date.now();
    await update(id, { speed: 1 });
    assert.ok(positionsModel.getByDeviceId(id).receivedAt >= before);
  });

  test('GET /positions adds ageMs without touching the cache', async () => {
    const id = newId();
    await update(id, { batteryLevel: 50 });
    const [got] = await read({ deviceId: String(id) });
    assert.ok(got.ageMs >= 0 && got.ageMs < 1000);
    assert.ok(got.attributes.batteryAt > 0);
    assert.equal(positionsModel.getByDeviceId(id).ageMs, undefined);
  });

  test('a position restored from history has no age', async () => {
    const id = newId();
    positionsModel.hydrate([
      { deviceId: id, latitude: 1, longitude: 2, attributes: { obstacle_info: [100, 1, 1, 1, 1, 1], batteryAt: 5 } },
    ]);
    const [got] = await read({ deviceId: String(id) });
    assert.equal(got.receivedAt, null);
    assert.equal(got.ageMs, null);
    assert.equal(got.attributes.batteryAt, undefined);
    assert.deepEqual(got.attributes.obstacle_info, [null, null, null, null, null, null]);
  });
});

describe('positionReducers: mission events (DJI WaypointV2)', () => {
  const T0 = 1_000_000;
  const stop = (reason, stamp = 50) => ({ kind: MISSION_EVENT.STOPPED, raw: 3, stamp, reason, reasonRaw: 0 });
  const patch = (missionEvent) => ({ deviceId: 1, missionEvent });

  test('the repeat the wrapper sends is dropped: one timeline entry, one Event', () => {
    const pos = createDefaultPosition(1);
    const first = applyPatch(pos, patch({ kind: MISSION_EVENT.RESUMED, raw: 2, stamp: 7 }), T0);
    const again = applyPatch(pos, patch({ kind: MISSION_EVENT.RESUMED, raw: 2, stamp: 7 }), T0 + 100);
    assert.equal(first.length, 1);
    assert.equal(again.length, 0);
    assert.equal(pos.attributes.missionEvents.length, 1);
  });

  test('the same code and stamp past the window is a new event (a stamp left at 0)', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, patch({ kind: MISSION_EVENT.RESUMED, raw: 2, stamp: 0 }), T0);
    applyPatch(pos, patch({ kind: MISSION_EVENT.RESUMED, raw: 2, stamp: 0 }), T0 + MISSION_EVENT_REPEAT_MS + 1);
    assert.equal(pos.attributes.missionEvents.length, 2);
  });

  test('the timeline keeps the newest first, and only the last few', () => {
    const pos = createDefaultPosition(1);
    for (let i = 0; i < MISSION_EVENTS_KEPT + 3; i++) {
      applyPatch(pos, patch({ kind: MISSION_EVENT.WP_REACHED, raw: 16, stamp: i, wp: i }), T0 + i);
    }
    assert.equal(pos.attributes.missionEvents.length, MISSION_EVENTS_KEPT);
    assert.equal(pos.attributes.missionEvents[0].wp, MISSION_EVENTS_KEPT + 2);
  });

  test('a waypoint reached is in the timeline but raises no Event (the task progress shows it)', () => {
    const pos = createDefaultPosition(1);
    assert.deepEqual(applyPatch(pos, patch({ kind: MISSION_EVENT.WP_REACHED, raw: 16, stamp: 1, wp: 0 }), T0), []);
  });

  test('a stop before the end raises a warning AND the signal that closes the task', () => {
    const pos = createDefaultPosition(1);
    const effects = applyPatch(pos, patch(stop(MISSION_STOP_REASON.PREEMPTED)), T0);
    assert.equal(effects[0].type, 'warning');
    assert.match(effects[0].attributes.message, /preempted/);
    assert.deepEqual(effects[1], {
      missionStopped: { deviceId: 1, reason: MISSION_STOP_REASON.PREEMPTED, message: effects[0].attributes.message },
    });
  });

  test('a stop asked from outside is info, still closing the task', () => {
    const effects = applyPatch(createDefaultPosition(1), patch(stop(MISSION_STOP_REASON.USER)), T0);
    assert.equal(effects[0].type, 'info');
    assert.equal(effects[1].missionStopped.reason, MISSION_STOP_REASON.USER);
  });

  test('a stop that is the normal end says nothing: the finish has its own path', () => {
    assert.deepEqual(applyPatch(createDefaultPosition(1), patch(stop(MISSION_STOP_REASON.COMPLETED)), T0), []);
  });

  test('updatePosition sends the stop to the eventBus, not to the Event log', async () => {
    const id = newId();
    const stops = [];
    const onStop = (s) => stops.push(s);
    eventBus.on(EVENTS.DEVICE_MISSION_STOPPED, onStop);
    try {
      await update(id, { missionEvent: stop(MISSION_STOP_REASON.PREEMPTED, 99) });
    } finally {
      eventBus.off(EVENTS.DEVICE_MISSION_STOPPED, onStop);
    }
    assert.equal(stops.length, 1);
    assert.equal(stops[0].deviceId, id);
    assert.equal(emitted.length, 1); // the warning
    assert.equal(emitted[0].attributes.action, 'MissionEvent');
  });
});

describe('positionReducers: control authority and the mission the vehicle runs', () => {
  test('control_auth 0 is written: a false must not be skipped as "absent"', () => {
    const pos = createDefaultPosition(1);
    applyPatch(pos, { deviceId: 1, controlSource: 'ONBOARD', controlAuthority: true, controlSourceRaw: 4 });
    applyPatch(pos, { deviceId: 1, controlSource: 'PILOT', controlAuthority: false, controlSourceRaw: 0 });
    assert.equal(pos.attributes.controlSource, 'PILOT');
    assert.equal(pos.attributes.controlAuthority, false);
  });

  test('the mission state keys are kept', () => {
    const pos = createDefaultPosition(1);
    const state = { missionExecState: 'PAUSED', missionExecStateRaw: 4, missionExecWp: 3, missionExecSpeed: 2.5 };
    applyPatch(pos, { deviceId: 1, ...state });
    assert.equal(pos.attributes.missionExecState, 'PAUSED');
    assert.equal(pos.attributes.missionExecWp, 3);
  });
});

describe('positionReducers & positionsModel: per-model low_battery threshold', () => {
  test('applyPatch honours a custom lowBatteryPercent and re-arms with the reset margin', () => {
    const pos = createDefaultPosition(1);
    assert.equal(applyPatch(pos, { deviceId: 1, batteryLevel: 35 }, 1000, { lowBatteryPercent: 30 }).length, 0);
    const low = applyPatch(pos, { deviceId: 1, batteryLevel: 29 }, 2000, { lowBatteryPercent: 30 });
    assert.equal(low.length, 1);
    assert.equal(low[0].type, 'battery_low');
    // Still latched inside the 5% reset margin (30 + 5 = 35)
    assert.equal(applyPatch(pos, { deviceId: 1, batteryLevel: 34 }, 3000, { lowBatteryPercent: 30 }).length, 0);
    assert.equal(applyPatch(pos, { deviceId: 1, batteryLevel: 25 }, 4000, { lowBatteryPercent: 30 }).length, 0);
    // Climbs past margin → re-arms
    assert.equal(applyPatch(pos, { deviceId: 1, batteryLevel: 35 }, 5000, { lowBatteryPercent: 30 }).length, 0);
    assert.equal(applyPatch(pos, { deviceId: 1, batteryLevel: 25 }, 6000, { lowBatteryPercent: 30 }).length, 1);
  });

  test('updatePosition uses the device model low_battery when declared', async () => {
    const realLowBatteryOf = deviceModelsModel.lowBatteryOf;
    deviceModelsModel.lowBatteryOf = (model) => (model === 'x500' ? 35 : null);
    const id = newId();
    positionsModel.configure({
      getDeviceInfo: async (deviceId) => (deviceId === id ? { id, name: 'uav_x500', protocol: 'ros', deviceModel: 'x500' } : null),
    });
    try {
      await update(id, { batteryLevel: 36 });
      assert.equal(emitted.length, 0);
      await update(id, { batteryLevel: 34 });
      assert.equal(emitted.length, 1);
      assert.equal(emitted[0].type, 'battery_low');
      assert.equal(emitted[0].attributes.batteryLevel, 34);
    } finally {
      deviceModelsModel.lowBatteryOf = realLowBatteryOf;
      positionsModel.configure();
    }
  });
});

describe('positionsModel: runtime detection of ROS 2 + MAVLink duplicate system_id', () => {
  test('warns once when a ROS device reports a systemId that is online via MAVLink', async () => {
    const rosId = newId();
    const mavId = newId();
    const fakeMavlink = {
      presenceOf: (sysid) => (sysid === 7 ? { online: true } : { online: false }),
    };
    positionsModel.configure({
      getDeviceInfo: async (deviceId) => {
        if (deviceId === rosId) return { id: rosId, name: 'ros_uav', protocol: 'ros', deviceModel: 'x500' };
        if (deviceId === mavId) return { id: mavId, name: 'mav_uav', protocol: 'mavlink', deviceModel: 'x500' };
        return null;
      },
      getMavlinkServer: () => fakeMavlink,
      getMavlinkDevicesBySysId: async (sysid) => (sysid === 7 ? [{ id: mavId, name: 'mav_uav' }] : []),
    });
    try {
      await update(rosId, { systemId: 7 });
      assert.equal(emitted.length, 1);
      assert.equal(emitted[0].type, 'warning');
      assert.equal(emitted[0].deviceId, rosId);
      assert.equal(emitted[0].attributes.action, 'DuplicateProtocol');
      assert.match(emitted[0].attributes.message, /ros_uav.*system_id 7.*mav_uav/);

      // Subsequent VehicleStatus frames must not spam
      await update(rosId, { systemId: 7 });
      assert.equal(emitted.length, 1);

      // The MAVLink device itself reporting systemId 7 is normal, not a collision
      await update(mavId, { systemId: 7 });
      assert.equal(emitted.length, 1);

      // An offline MAVLink sysid does not warn
      const otherRosId = newId();
      await update(otherRosId, { systemId: 8 });
      assert.equal(emitted.length, 1);
    } finally {
      positionsModel.configure();
    }
  });
});
