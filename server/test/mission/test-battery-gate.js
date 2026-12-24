import { test, describe, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import { batteryProblems, missionProblems, PROBLEM_LEVEL } from '../../models/mission/missionValidator.js';
import { commandsModel } from '../../models/commands/commands.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { positionsModel } from '../../models/positions/positions.js';
import { eventsController } from '../../controllers/events.js';
import { commandsController } from '../../controllers/commands.js';
import { missionController } from '../../controllers/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { CommandType } from '../../config/commandTypes.js';
import { BATTERY_MIN_TAKEOFF_PERCENT } from '../../config/config.js';
import { FLIGHT_PHASE } from '../../config/status.js';

// The battery gate: a task may not take off with less than the minimum (device model `min_takeoff_battery`, else
// BATTERY_MIN_TAKEOFF_PERCENT). It is a LAUNCH rule: an ERROR when the task is loaded on the vehicle
// (commandsModel.sendToDevice), only a WARNING while planning (missionProblems). Devices are plain objects: no DB.

eventsController.addEvent = () => {}; // battery_low events would hit the DB

const device = { id: 920, name: 'x500_1', category: 'px4_mavlink', protocol: 'mavlink', deviceModel: 'x500', attributes: { systemId: 1 } };
const task = { task_id: 'T1', device: 'x500_1' };
const at = (batteryLevel, flightPhase) => ({ attributes: { batteryLevel, ...(flightPhase ? { flightPhase } : {}) } });
const MIN = BATTERY_MIN_TAKEOFF_PERCENT;

const realMinimumOf = deviceModelsModel.minTakeoffBatteryOf;
afterEach(() => {
  deviceModelsModel.minTakeoffBatteryOf = realMinimumOf;
});

describe('batteryProblems', () => {
  test('below the minimum is an ERROR that names the device, the level and the minimum', () => {
    const [problem] = batteryProblems(task, device, at(MIN - 1));
    assert.equal(problem.level, PROBLEM_LEVEL.ERROR);
    assert.equal(problem.field, 'battery');
    assert.match(problem.message, new RegExp(`x500_1 has ${MIN - 1}% battery, below the ${MIN}% minimum`));
  });

  test('exactly the minimum, or more, is fine', () => {
    assert.deepEqual(batteryProblems(task, device, at(MIN)), []);
    assert.deepEqual(batteryProblems(task, device, at(100)), []);
  });

  test('the minimum of the device model wins over the default', () => {
    deviceModelsModel.minTakeoffBatteryOf = (model) => (model === 'x500' ? 60 : null);
    assert.equal(batteryProblems(task, device, at(59)).length, 1);
    assert.deepEqual(batteryProblems(task, device, at(60)), []);
  });

  test("a task's min_battery (a later flight) raises the minimum, and the message says it is the task's", () => {
    const second = { ...task, min_battery: 80 };
    const [problem] = batteryProblems(second, device, at(79));
    assert.match(problem.message, /x500_1 has 79% battery, below the 80% this task needs/);
    assert.deepEqual(batteryProblems(second, device, at(80)), []);
    // below the model's minimum, the model's rule still holds
    assert.equal(batteryProblems({ ...task, min_battery: 5 }, device, at(MIN - 1)).length, 1);
  });

  test('no reading is not checked: it fails open, so a device without battery telemetry can still fly', () => {
    assert.deepEqual(batteryProblems(task, device, undefined), []);
    assert.deepEqual(batteryProblems(task, device, { attributes: {} }), []);
    assert.deepEqual(batteryProblems(task, device, at(null)), [], 'null is what the cache holds until the first sample');
    assert.deepEqual(batteryProblems(task, device, at(NaN)), [], 'not a number is no reading either');
  });

  test('a 0% reading is a reading: an empty battery does not take off', () => {
    const [problem] = batteryProblems(task, device, at(0));
    assert.equal(problem.level, PROBLEM_LEVEL.ERROR);
    assert.match(problem.message, /x500_1 has 0% battery/);
  });

  test('a vehicle already in the air is not taking off', () => {
    for (const phase of [FLIGHT_PHASE.TAKEOFF, FLIGHT_PHASE.IN_AIR, FLIGHT_PHASE.LANDING]) {
      assert.deepEqual(batteryProblems(task, device, at(5, phase)), [], phase);
    }
    assert.equal(batteryProblems(task, device, at(5, FLIGHT_PHASE.ON_GROUND)).length, 1);
  });
});

describe('planning is not launching', () => {
  const wp = () => ({ pos: [37.4, -6.0, 30] });
  const plan = { tasks: [{ task_id: 'T1', device: 'x500_1', depends_on: [], params: {}, wp: [wp(), wp()] }] };

  test('missionProblems reports a low battery as a WARNING: the mission is still ok', async () => {
    const { ok, problems } = await missionProblems(plan, async () => device, () => at(10));
    assert.equal(ok, true);
    assert.equal(problems.length, 1);
    assert.equal(problems[0].level, PROBLEM_LEVEL.WARNING);
    assert.match(problems[0].message, /10% battery/);
  });

  test('without a position nothing is said', async () => {
    assert.deepEqual(await missionProblems(plan, async () => device), { ok: true, problems: [] });
  });
});

describe('who can ask to take off anyway', () => {
  test('only the query of POST /missions/load: a flag in the body (the mission is the body) is not theirs', async () => {
    const calls = [];
    const { launchNewPlan, launchPlan } = missionModel;
    missionModel.launchNewPlan = missionModel.launchPlan = async (_plan, options) => {
      calls.push(options.allowLowBattery);
      return {};
    };
    const res = { json() {}, status() { return this; } };
    try {
      await missionController.loadMissionManual({ body: { tasks: [], allowLowBattery: true }, query: {} }, res);
      await missionController.loadMissionManual({ body: { mission: { tasks: [], allowLowBattery: true } }, query: {} }, res);
      await missionController.loadMissionManual({ body: { tasks: [] }, query: { allowLowBattery: 'yes' } }, res);
      await missionController.loadMissionManual({ body: { tasks: [] }, query: { allowLowBattery: 'true' } }, res);
      await missionController.loadMissionManual({ body: { planId: 1, allowLowBattery: true }, query: {} }, res);
      await missionController.loadMissionManual({ body: { planId: 1 }, query: { allowLowBattery: 'true' } }, res);
    } finally {
      Object.assign(missionModel, { launchNewPlan, launchPlan });
    }
    assert.deepEqual(calls, [false, false, false, true, false, true]);
  });

  test('the command endpoint hands the body over as the FIRST argument and nothing as the options', async () => {
    const seen = [];
    const real = commandsModel.sendCommand;
    commandsModel.sendCommand = async (...args) => {
      seen.push(args);
      return { state: 'info' };
    };
    try {
      const body = { deviceId: 1, type: CommandType.LOAD_MISSION, attributes: {}, allowLowBattery: true };
      await commandsController.sendCommand({ body }, { json() {} });
    } finally {
      commandsModel.sendCommand = real;
    }
    assert.equal(seen.length, 1);
    assert.equal(seen[0][1], undefined, 'no options come from HTTP: a flag in the body is just an unused key');
  });
});

describe('the launch: the task is loaded on the vehicle', () => {
  const endpoint = { block: 'services', key: 'configure_mission', msgType: 'mavlink/PX4_MISSION' };
  const route = [{ uav: 'x500_1', wp: [{ pos: [37.4, -6.0, 30] }, { pos: [37.4, -6.0, 30] }] }];

  test('a low battery refuses the load before anything is sent', async () => {
    await positionsModel.updatePosition({ deviceId: device.id, batteryLevel: MIN - 5 });
    const response = await commandsModel.sendToDevice(device, CommandType.LOAD_MISSION, endpoint, route);
    assert.equal(response.state, 'error');
    assert.match(response.msg, /^Mission refused: .*battery.*below the \d+% minimum to take off/);
  });

  test('the operator can take off anyway (allowLowBattery): the battery is no longer what refuses it', async () => {
    const response = await commandsModel.sendToDevice(device, CommandType.LOAD_MISSION, endpoint, route, { allowLowBattery: true });
    assert.doesNotMatch(response.msg ?? '', /battery/i);
  });

  test('a battery over the minimum is not what refuses it', async () => {
    await positionsModel.updatePosition({ deviceId: device.id, batteryLevel: 90 });
    const response = await commandsModel.sendToDevice(device, CommandType.LOAD_MISSION, endpoint, route);
    assert.doesNotMatch(response.msg ?? '', /battery/i);
  });
});
