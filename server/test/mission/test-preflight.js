import { test, describe, before, beforeEach, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { preflight, PreflightError, unverifiedOf } from '../../models/mission/preflight.js';
import { setTerrainProvider } from '../../models/terrain/terrainProvider.js';
import { normalizeMission } from '../../models/mission/taskGraph.js';
import { positionsModel } from '../../models/positions/positions.js';
import { offsetLatLon } from '../../common/geo.js';
import { PREFLIGHT_MAX_DISTANCE_M, BATTERY_MIN_TAKEOFF_PERCENT } from '../../config/config.js';
import { ARM_STATE, DEVICE_STATUS, MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

const positions = new Map(); // deviceId -> cached position
positionsModel.getByDeviceId = (id) => positions.get(id);

const HOME = { latitude: 37.4, longitude: -6 };
/** A position `meters` north of HOME. */
const at = (meters, attributes = {}) => ({ ...offsetLatLon(HOME.latitude, HOME.longitude, 0, meters), attributes });
const wp = (meters = 0) => {
  const { latitude, longitude } = at(meters);
  return [{ type: 'takeoff', pos: [latitude, longitude, 10] }];
};

let n = 0;
let planId;
let usv, uav;
const newDevice = async () => {
  const row = await sequelize.models.Device.create({ name: `uav_${++n}`, category: 'px4_ros2', camera: [] });
  positions.set(row.id, at(0));
  return { id: row.id, name: row.name, status: DEVICE_STATUS.ONLINE, deviceModel: 'x500' };
};
before(async () => {
  planId = (await sequelize.models.MissionPlan.create({ missionData: {} })).id;
});
beforeEach(async () => {
  positions.clear();
  [usv, uav] = [await newDevice(), await newDevice()];
});

const task = (task_id, device, depends_on = [], meters = 0) => {
  return { task_id, device: device.name, depends_on, params: {}, wp: wp(meters) };
};
const check = (tasks, options = {}) =>
  preflight({
    graph: normalizeMission({ tasks }),
    devices: new Map([usv, uav].map((d) => [d.name, d])),
    ...options,
  });
const codes = (problems) => problems.map((p) => [p.code, p.task, p.device, p.level]);
const mission = async (status, device) => {
  const { id } = await sequelize.models.Mission.create({ name: 'm', planId, status });
  await sequelize.models.MissionTask.create({ missionId: id, deviceId: device.id, taskKey: 'T1', status: T.LOADED });
  return id;
};

describe('preflight', () => {
  test('a fleet ready and in place has nothing to say', async () => {
    assert.deepEqual(await check([task('T1', usv), task('T2', uav, ['T1'])]), []);
  });

  test('every device of the graph is checked, not only the roots', async () => {
    uav.status = DEVICE_STATUS.OFFLINE;
    const ghost = { ...task('T3', usv, ['T2']), device: 'ghost' };
    const problems = await check([task('T1', usv), task('T2', uav, ['T1']), ghost]);
    assert.deepEqual(codes(problems), [
      ['offline', 'T2', uav.name, 'error'],
      ['unknown_device', 'T3', 'ghost', 'error'],
    ]);
  });

  test('a device flying or in a running mission is busy', async () => {
    positions.set(usv.id, at(0, { armState: ARM_STATE.ARMED }));
    const missionId = await mission(M.RUNNING, uav);
    const problems = await check([task('T1', usv), task('T2', uav)]);
    assert.deepEqual(codes(problems), [
      ['busy', 'T1', usv.name, 'error'],
      ['busy', 'T2', uav.name, 'error'],
    ]);
    assert.equal(problems[1].missionId, missionId);
    assert.equal(new PreflightError(problems).code, 'PREFLIGHT');
  });

  test('a loaded mission is its own refusal, which replaceLoaded accepts', async () => {
    const missionId = await mission(M.INIT, usv);
    const problems = await check([task('T1', usv)]);
    assert.deepEqual(codes(problems), [['loaded', 'T1', usv.name, 'error']]);
    assert.equal(problems[0].missionId, missionId);
    assert.equal(new PreflightError(problems).code, 'LOADED_MISSION');
    assert.deepEqual(await check([task('T1', usv)], { replaceLoaded: true }), []);
    assert.deepEqual(await check([task('T1', usv)], { ignoreMissionId: missionId }), []);
  });

  test('a device loaded AND in the air is refused even when replacing the loaded mission', async () => {
    await mission(M.INIT, usv);
    positions.set(usv.id, at(0, { armState: ARM_STATE.ARMED }));
    const found = async (options) => (await check([task('T1', usv)], options)).map((p) => p.code);
    assert.deepEqual(await found(), ['busy', 'loaded']);
    assert.deepEqual(await found({ replaceLoaded: true }), ['busy']);
  });

  test('low battery refuses the roots, unless the operator confirmed', async () => {
    const low = { batteryLevel: BATTERY_MIN_TAKEOFF_PERCENT - 1 };
    positions.set(usv.id, at(0, low));
    positions.set(uav.id, at(0, low));
    const tasks = [task('T1', usv), task('T2', uav, ['T1'])];
    assert.deepEqual(codes(await check(tasks)), [['battery', 'T1', usv.name, 'error']]);
    assert.deepEqual(await check(tasks, { allowLowBattery: true }), []);
  });

  test('far is measured to the first waypoint of the FIRST task of each device', async () => {
    const far = PREFLIGHT_MAX_DISTANCE_M + 20;
    // listed out of order: the graph, not the array, says which comes first
    assert.deepEqual(await check([task('T3', usv, ['T2'], far), task('T1', usv), task('T2', uav, ['T1'])]), []);
    const problems = await check([task('T1', usv), task('T2', uav, ['T1'], far)]);
    assert.deepEqual(codes(problems), [['far', 'T2', uav.name, 'error']]);
    assert.match(problems[0].message, new RegExp(`${far} m`));
    assert.deepEqual(await check([task('T1', usv, [], PREFLIGHT_MAX_DISTANCE_M - 5)]), []);
  });

  test('with no position the distance is a warning, not a pass nor a refusal', async () => {
    positions.delete(usv.id);
    positions.set(uav.id, { latitude: 0, longitude: 0, attributes: {} });
    assert.deepEqual(codes(await check([task('T1', usv), task('T2', uav)])), [
      ['position_unknown', 'T1', usv.name, 'warning'],
      ['position_unknown', 'T2', uav.name, 'warning'],
    ]);
  });
});

describe('preflight › the ground under the vehicle', () => {
  afterEach(() => setTerrainProvider(null));
  /** The vehicles stand at HOME and the first waypoint is 40 m north: `planned` is the ground there, `real` at HOME. */
  const slope = (planned, real, reason = null) => {
    const calls = [];
    const middle = at(20).latitude;
    setTerrainProvider({
      name: 'fake',
      elevations: async (points) => {
        calls.push(points);
        return { elevations: points.map((p) => (p.lat > middle ? planned : real)), reason };
      },
    });
    return calls;
  };

  test('lower or higher than the first waypoint: a warning with the metres, and it does not fly on its own', async () => {
    slope(108, 100);
    const problems = await check([task('T1', uav, [], 40)]);
    assert.deepEqual(codes(problems), [['ground_difference', 'T1', uav.name, 'warning']]);
    assert.match(problems[0].message, /8\.0 m lower than planned/);
    assert.deepEqual(unverifiedOf(problems), problems);
    slope(100, 108);
    assert.match((await check([task('T1', uav, [], 40)]))[0].message, /8\.0 m higher than planned/);
  });

  test('up to 2 m says nothing', async () => {
    slope(102, 100);
    assert.deepEqual(await check([task('T1', uav, [], 40)]), []);
  });

  test('in place, the ground is not even asked for', async () => {
    const calls = slope(108, 100);
    assert.deepEqual(await check([task('T1', uav)]), []);
    assert.equal(calls.length, 0);
  });

  test('heights over the sea do not depend on where it takes off', async () => {
    slope(108, 100);
    assert.deepEqual(await check([{ ...task('T1', uav, [], 40), altitude_ref: 'amsl' }]), []);
  });

  test('a vehicle that does not fly has no height to compare', async () => {
    slope(108, 100);
    uav.deviceModel = 'generic_usv';
    assert.deepEqual(await check([task('T1', uav, [], 40)]), []);
  });

  test('too far is already a refusal: its ground is not looked at', async () => {
    slope(108, 100);
    const problems = await check([task('T1', uav, [], PREFLIGHT_MAX_DISTANCE_M + 20)]);
    assert.deepEqual(problems.map((p) => p.code), ['far']);
  });

  test('no ground under the vehicle is NOT checked; no ground at the waypoint is the validator`s to say', async () => {
    slope(108, null, 'no data');
    const problems = await check([task('T1', uav, [], 40)]);
    assert.deepEqual(codes(problems), [['ground_unknown', 'T1', uav.name, 'warning']]);
    assert.deepEqual(unverifiedOf(problems), problems);
    slope(null, 100);
    assert.deepEqual(await check([task('T1', uav, [], 40)]), []);
  });
});
