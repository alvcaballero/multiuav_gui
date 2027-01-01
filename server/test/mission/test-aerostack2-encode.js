import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  MISSION_UPDATE,
  encodeAerostack2Mission,
  homeSteps,
  landSteps,
  planJson,
} from '../../models/mission/missionEncodeAerostack2.js';
import { AEROSTACK2_MISSION } from '../../models/mission/missionSymbols.js';
import { encodeMsg } from '../../models/msgEncode.js';
import { decodeMsg } from '../../models/msgDecode.js';
import { applyPatch, createDefaultPosition } from '../../models/positions/positionReducers.js';
import { categoryModel } from '../../models/category.js';
import { taskProblems } from '../../models/mission/missionValidator.js';
import { missionRelief } from '../../models/mission/missionRelief.js';
import { positionsModel } from '../../models/positions/positions.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';

// The plan of Aerostack2's mission interpreter and the telemetry of an Aerostack2 drone. The shapes are those of its
// code (as2_python_api, as2_msgs, as2_platform_pixhawk): nothing here has flown.

const onGround = (z = 0, over = {}) => ({
  pose: { x: 3, y: -2, z },
  phase: 'ON_GROUND',
  platformState: 0,
  ground: null,
  ...over,
});
const inAir = (over = {}) => ({
  pose: { x: 20, y: 5, z: 12 },
  phase: 'IN_AIR',
  platformState: 3,
  ground: { x: 3, y: -2, z: 0.1 },
  ...over,
});
const task = (params = {}, over = {}) => ({
  task_id: 'T1',
  device: 'drone0',
  params: { idle_vel: 5, ...params },
  wp: [{ pos: [37.41, -6.0, 10] }, { pos: [37.411, -6.0, 15], yaw: 90, speed: 3 }],
  ...over,
});
const behaviors = (steps) => steps.map((s) => s.behavior);

describe('encodeAerostack2Mission: heights', () => {
  test('waypoint heights are over the ground the drone stands on, takeoff climbs from it', () => {
    const { steps } = encodeAerostack2Mission(task(), onGround(0.12));
    assert.deepEqual(behaviors(steps), ['takeoff', 'go_to_gps', 'go_to_gps', 'land']);
    assert.equal(steps[0].args.height, 10, 'not 10.12: it adds the current z itself');
    assert.deepEqual([steps[1].args.alt, steps[2].args.alt], [10.12, 15.12]);
    assert.deepEqual(encodeAerostack2Mission(task(), onGround(-0.1)).steps[1].args.alt, 9.9);
  });

  test('ground higher or lower than the origin: the same heights over it, home included', () => {
    for (const z of [9, -9]) {
      const { steps } = encodeAerostack2Mission(task({ mode_landing: 1 }), onGround(z));
      assert.deepEqual([steps[0].args.height, steps[0].check.z], [10, 10 + z]);
      assert.deepEqual([steps[1].args.alt, steps[2].args.alt, steps[3].args.z], [10 + z, 15 + z, 15 + z]);
    }
  });

  test('without a recent pose nothing is guessed', () => {
    assert.throws(() => encodeAerostack2Mission(task(), onGround(0, { pose: null })), /No recent local position/);
  });

  test('heights over the sea are refused', () => {
    assert.throws(() => encodeAerostack2Mission(task({}, { altitude_ref: 'amsl' }), onGround()), /over the sea/);
  });

  test('already flying: no takeoff, and the ground is that of the last one', () => {
    const { steps, takesOff } = encodeAerostack2Mission(task(), inAir());
    assert.equal(takesOff, false);
    assert.deepEqual(behaviors(steps), ['go_to_gps', 'go_to_gps', 'land']);
    assert.equal(steps[0].args.alt, 10.1);
    assert.throws(() => encodeAerostack2Mission(task(), inAir({ ground: null })), /did not see this drone take off/);
  });

  test('a platform that cannot take off is refused with what to do', () => {
    assert.throws(() => encodeAerostack2Mission(task(), onGround(0, { platformState: 3 })), /Restart its platform node/);
    assert.throws(() => encodeAerostack2Mission(task(), onGround(0, { platformState: -1 })), /EMERGENCY.*autopilot/);
    assert.throws(() => encodeAerostack2Mission(task(), onGround(0, { phase: 'UNKNOWN' })), /not known to be/);
  });
});

describe('encodeAerostack2Mission: params', () => {
  const args = (params, i = 2) => encodeAerostack2Mission(task(params), onGround()).steps[i].args;

  test('speed: idle_vel, or that of the waypoint with mode_speed 1', () => {
    assert.equal(args({}).speed, 5);
    assert.equal(args({ mode_speed: 1 }).speed, 3);
    assert.equal(args({ mode_speed: 1 }, 1).speed, 5, 'a waypoint without its own flies at idle_vel');
  });

  test('yaw: kept unless the mission asks; the angle is counterclockwise from east, in radians', () => {
    assert.equal(args({}).yaw_mode, 0);
    assert.equal(args({ mode_yaw: 0 }).yaw_mode, 1);
    const custom = args({ mode_yaw: 3 }); // yaw 90 = east
    assert.equal(custom.yaw_mode, 2);
    assert.ok(Math.abs(custom.yaw_angle) < 1e-9);
    assert.equal(args({ mode_yaw: 3 }, 1).yaw_mode, 0, 'no yaw in that waypoint: kept');
    assert.throws(() => args({ mode_yaw: 4 }), /mode_yaw 4/);
  });

  test('return home goes to the last takeoff, not to the origin, and lands', () => {
    const { steps } = encodeAerostack2Mission(task({ mode_landing: 1 }), onGround(0.1));
    assert.deepEqual(behaviors(steps).slice(-2), ['go_to', 'land']);
    const { x, y, z } = steps.at(-2).args;
    assert.deepEqual([x, y, z], [3, -2, 15.1]);
    assert.ok(!behaviors(steps).includes('rtl'));
  });

  test('the other ends', () => {
    const end = (mode) => behaviors(encodeAerostack2Mission(task({ mode_landing: mode }), onGround()).steps);
    assert.deepEqual(end(0), ['takeoff', 'go_to_gps', 'go_to_gps']);
    assert.deepEqual(end(3), ['takeoff', 'go_to_gps', 'go_to_gps', 'go_to_gps']);
    assert.throws(() => end(4), /mode_landing 4/);
  });

  test('a waypoint action is refused, never dropped', () => {
    const wp = [{ pos: [37.41, -6, 10], action: { photo: true } }];
    assert.throws(() => encodeAerostack2Mission(task({}, { wp }), onGround()), /no action 'photo'/);
  });

  test('a first waypoint on the ground is refused, a low one climbs a little first', () => {
    const at = (h) => encodeAerostack2Mission(task({}, { wp: [{ pos: [37.41, -6, h] }] }), onGround());
    assert.throws(() => at(0), /at least/);
    assert.equal(at(1.2).steps[0].args.height, 1.5);
  });

  test('home and land orders', () => {
    assert.deepEqual(behaviors(landSteps()), ['land']);
    const low = homeSteps({ ...inAir({ pose: { x: 20, y: 5, z: 3 } }), height: 10 });
    assert.deepEqual(behaviors(low), ['go_to', 'go_to', 'land'], 'climbs where it is first');
    assert.deepEqual([low[0].args.x, low[0].args.z, low[1].args.x, low[1].args.z], [20, 10.1, 3, 10.1]);
    assert.deepEqual(behaviors(homeSteps({ ...inAir(), height: 10 })), ['go_to', 'land']);
  });
});

describe('the message', () => {
  test('floats travel as floats and the yaw mode as an int, or python refuses them', () => {
    const { steps } = encodeAerostack2Mission(task(), onGround());
    const json = planJson('drone0', steps);
    assert.match(json, /"height": 10\.0,/);
    assert.match(json, /"alt": 15\.0, "speed": 5\.0, "yaw_mode": 0\}/);
    const plan = JSON.parse(json);
    assert.equal(plan.target, 'drone0');
    assert.deepEqual(Object.keys(plan.plan[0]), ['behavior', 'method', 'args']);
    assert.equal(plan.plan[1].args.lat, 37.41);
  });

  test('a value that is not a number never leaves: it would kill the interpreter', () => {
    assert.throws(() => planJson('drone0', [{ behavior: 'land', args: { speed: NaN } }]), /land\.speed/);
  });

  test('MissionUpdate', () => {
    const order = { droneId: 'drone0', missionId: 7, action: MISSION_UPDATE.EXECUTE, steps: landSteps() };
    assert.deepEqual(encodeMsg(AEROSTACK2_MISSION, order), {
      drone_id: 'drone0',
      mission_id: 7,
      item_id: 0,
      action: 0,
      mission: '{"target": "drone0", "plan": [{"behavior": "land", "method": "__call__", "args": {"speed": 0.5}}]}',
    });
    assert.equal(encodeMsg(AEROSTACK2_MISSION, { droneId: 'd', missionId: 7, action: MISSION_UPDATE.STOP }).mission, '');
  });
});

describe('what its missions may carry', () => {
  const device = { name: 'drone0', category: 'aerostack2', deviceModel: 'x500', attributes: {} };

  test('the profile offers no action, keeps the yaw by default and only the modes it can fly', () => {
    const profile = categoryModel.missionProfile('aerostack2', deviceModelsModel.missionRestrictionOf(device));
    assert.deepEqual(profile.actions, {});
    assert.deepEqual(Object.keys(profile.waypointParams).sort(), ['speed', 'yaw']);
    assert.equal(profile.params.mode_yaw.default, 1);
    assert.deepEqual(profile.params.mode_landing.options.map((o) => o.value), [0, 1, 2, 3]);
    assert.deepEqual(profile.params.mode_trace.options.map((o) => o.value), [2]);
    // Only this family: the catalog's own default stays for the rest.
    assert.equal(categoryModel.missionProfile('px4_ros2').params.mode_yaw.default, 0);
  });

  test('the validator reports a photo instead of letting it be dropped', () => {
    const wp = [{ pos: [37.41, -6, 10], action: { photo: true } }];
    const errors = taskProblems(task({}, { wp }), device).filter((p) => p.level === 'error');
    assert.equal(errors.length, 1);
    assert.equal(errors[0].field, 'action.photo');
    assert.deepEqual(taskProblems(task(), device).filter((p) => p.level === 'error'), []);
  });
});

describe('telemetry', () => {
  const { subscribers } = categoryModel.getCategory('aerostack2');
  const decode = (type, msg) =>
    decodeMsg({ msg, deviceId: 1, type, msgType: subscribers[type].messageType, params: subscribers[type] });

  test('pose: ENU, heading clockwise from north', () => {
    const s = Math.SQRT1_2;
    const pose = (orientation) => ({ pose: { position: { x: 1, y: 2, z: 3 }, orientation } });
    const east = decode('local_position', pose({ x: 0, y: 0, z: 0, w: 1 }));
    assert.deepEqual(east.localposition, { x: 1, y: 2, z: 3 });
    assert.equal(east.course, 90);
    assert.equal(decode('local_position', pose({ x: 0, y: 0, z: s, w: s })).course, 0);
    // FLU: a positive rotation around y is nose down
    assert.ok(decode('local_position', pose({ x: 0, y: 0.1, z: 0, w: 0.995 })).attitude.pitch < 0);
  });

  test('platform state', () => {
    const info = (state, over = {}) =>
      decode('vehicle_status', { connected: true, armed: true, offboard: true, status: { state }, ...over });
    assert.deepEqual(
      [2, 3, 4, 1].map((s) => info(s).flightPhase),
      ['TAKEOFF', 'IN_AIR', 'LANDING', 'ON_GROUND']
    );
    assert.equal(info(3).flightMode, 'OFFBOARD');
    assert.equal(info(3).failsafe, false);
    const landedAlone = info(3, { armed: false, offboard: false });
    assert.deepEqual([landedAlone.armState, landedAlone.flightPhase, landedAlone.flightPhaseRaw], ['DISARMED', 'ON_GROUND', 3]);
    const emergency = info(-1);
    assert.deepEqual([emergency.failsafe, emergency.flightMode, emergency.flightPhase], [true, 'EMERGENCY', 'UNKNOWN']);
    assert.equal(info(3, { connected: false }), null, 'without its autopilot the rest is a default');
  });

  test('mission status', () => {
    const status = (data) => decode('mission_state', { data: typeof data === 'string' ? data : JSON.stringify(data) });
    const item = { behavior: 'go_to_gps', method: '__call__', args: {} };
    const running = status({ state: 1, pending_items: 2, done_items: 1, current_item: item, feedback_current: null });
    assert.equal(running.missionExecState, 'RUNNING');
    assert.deepEqual(running.planStatus, { state: 1, pending: 2, done: 1, current: 'go_to_gps' });
    assert.equal(status({ state: 2, pending_items: 2, done_items: 1, current_item: item }).missionExecState, 'PAUSED');
    assert.equal(status({ state: 0, pending_items: 0, done_items: 4, current_item: null }).missionExecState, 'IDLE');
    assert.equal(status('{"state": 1, '), null);
    assert.equal(status('null'), null);
  });

  test('battery is already a percentage', () => {
    assert.equal(decode('battery', { percentage: 87 }).batteryLevel, 87);
  });

  test('the altitude is kept with its datum, and no comparison over the sea uses it', async () => {
    const fix = { header: {}, latitude: 37.41, longitude: -6, altitude: 61.24, status: { status: 0 } };
    const patch = decode('position', fix);
    assert.equal(patch.altitudeDatum, 'ellipsoid');
    const position = createDefaultPosition(1);
    applyPatch(position, patch);
    assert.deepEqual([position.altitude, position.attributes.altitudeDatum], [61.2, 'ellipsoid']);

    const px4 = { ...position, receivedAt: Date.now(), attributes: { ...position.attributes, altitudeDatum: undefined } };
    const original = positionsModel.getByDeviceId;
    try {
      positionsModel.getByDeviceId = () => ({ ...position, receivedAt: Date.now() });
      assert.equal(missionRelief._failedVehicle({ deviceId: 1 }, { name: 'drone0' }).position.altitude, null);
      positionsModel.getByDeviceId = () => px4;
      assert.equal(missionRelief._failedVehicle({ deviceId: 1 }, { name: 'px4_1' }).position.altitude, 61.2);
    } finally {
      positionsModel.getByDeviceId = original;
    }
  });

  test('any other NavSatFix is untouched', () => {
    const msg = { header: {}, latitude: 1, longitude: 1, altitude: 5, status: { status: 0 } };
    const patch = decodeMsg({ msg, deviceId: 1, type: 'position', msgType: 'sensor_msgs/NavSatFix', params: {} });
    assert.ok(!('altitudeDatum' in patch));
  });
});
