import { test, describe, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import { batteryProblems, missionProblems, PROBLEM_LEVEL } from '../../models/mission/missionValidator.js';
import { routeMinutes, taskEnergyBudget } from '../../models/mission/flightBudget.js';
import { offsetLatLon } from '../../common/geo.js';
import { commandsModel } from '../../models/commands/commands.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { positionsModel } from '../../models/positions/positions.js';
import { eventsController } from '../../controllers/events.js';
import { commandsController } from '../../controllers/commands.js';
import { missionController } from '../../controllers/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionScheduler } from '../../models/mission/missionScheduler.js';
import { CommandType } from '../../config/commandTypes.js';
import { BATTERY_MIN_TAKEOFF_PERCENT } from '../../config/config.js';
import { FLIGHT_PHASE } from '../../config/status.js';

// The battery gate: a task may not take off with less than the minimum (device model `min_takeoff_battery`, else
// BATTERY_MIN_TAKEOFF_PERCENT). It is a LAUNCH rule: an ERROR when the task is loaded on the vehicle
// (commandsModel.sendToDevice), only a WARNING while planning (missionProblems). Devices are plain objects: no DB.

eventsController.addEvent = () => {}; // battery_low events would hit the DB

// flightTimeMin pinned: the route budgets below are worked out for 20 min, whatever the x500 model declares
const device = { id: 920, name: 'x500_1', category: 'px4_mavlink', protocol: 'mavlink', deviceModel: 'x500', attributes: { systemId: 1, flightTimeMin: 20 } };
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

  test("a task's wait_for.battery (or legacy min_battery) raises the minimum, and the message says it is the task's", () => {
    for (const extra of [{ wait_for: { battery: 80 } }, { min_battery: 80 }]) {
      const second = { ...task, ...extra };
      const [problem] = batteryProblems(second, device, at(79));
      assert.match(problem.message, /x500_1 has 79% battery, below the 80% this task needs/);
      assert.deepEqual(batteryProblems(second, device, at(80)), []);
    }
    // below the model's minimum, the model's rule still holds
    assert.equal(batteryProblems({ ...task, wait_for: { battery: 5 } }, device, at(MIN - 1)).length, 1);
  });

  test('route energy consumption + 20% reserve blocks when the current battery cannot finish the route', () => {
    // flight_time_min = 20 → 16 min usable at 100%, 8 min usable at 50%.
    // Leg of 3000 m at 5 m/s = 600 s = 10 min → needs ceil(10 / 16 * 100) = 63% battery.
    const start = [37.4, -6.0, 30];
    const far = offsetLatLon(start[0], start[1], 3000, 0);
    const longTask = {
      ...task,
      params: { idle_vel: 5, mode_landing: 2 },
      wp: [
        { pos: start },
        { pos: [far.latitude, far.longitude, 30] },
      ],
    };
    const [problem] = batteryProblems(longTask, device, at(50));
    assert.equal(problem.level, PROBLEM_LEVEL.ERROR);
    assert.equal(problem.field, 'battery');
    assert.match(problem.message, /x500_1 has 50% battery.*not enough for this route.*10 min.*needs 63% with 20% reserve/);
    assert.deepEqual(batteryProblems(longTask, device, at(63)), []);
  });

  test('return leg is included when mode_landing returns home (1) or to first waypoint (3), not auto-landing (2)', () => {
    // 2000 m one-way at 5 m/s = 400 s (~6.7 min). With return leg: 4000 m = ~13.3 min → needs 84%.
    const start = [37.4, -6.0, 30];
    const far = offsetLatLon(start[0], start[1], 2000, 0);
    const wps = [{ pos: start }, { pos: [far.latitude, far.longitude, 30] }];
    const landingThere = { ...task, params: { idle_vel: 5, mode_landing: 2 }, wp: wps };
    const returnHome = { ...task, params: { idle_vel: 5, mode_landing: 1 }, wp: wps };
    const returnFirst = { ...task, params: { idle_vel: 5, mode_landing: 3 }, wp: wps };

    assert.deepEqual(batteryProblems(landingThere, device, at(60)), []);
    for (const returning of [returnHome, returnFirst]) {
      const [problem] = batteryProblems(returning, device, at(60));
      assert.match(problem.message, /incl\. ~6\.7 min return/);
      assert.match(problem.message, /needs 84%/);
      assert.deepEqual(batteryProblems(returning, device, at(84)), []);
    }
  });

  test('a route exceeding full-battery endurance fails even at 100% battery and overrides a lower wait_for.battery', () => {
    // 5500 m at 5 m/s = 18.3 min > 16 min full-battery usable of x500 (20 min nominal, 20% reserve)
    const start = [37.4, -6.0, 30];
    const far = offsetLatLon(start[0], start[1], 5500, 0);
    const impossible = {
      ...task,
      wait_for: { battery: 70 },
      params: { idle_vel: 5, mode_landing: 2 },
      wp: [{ pos: start }, { pos: [far.latitude, far.longitude, 30] }],
    };
    const [problem] = batteryProblems(impossible, device, at(100));
    assert.match(problem.message, /exceeds full-battery endurance of ~16 min with 20% reserve/);
  });

  test('safety gate still blocks when route consumption exceeds a lower wait_for.battery', () => {
    // 3000 m at 5 m/s = 10 min → needs 63%; wait_for.battery is only 50%, drone has 55%.
    const start = [37.4, -6.0, 30];
    const far = offsetLatLon(start[0], start[1], 3000, 0);
    const shortWait = {
      ...task,
      wait_for: { battery: 50 },
      params: { idle_vel: 5, mode_landing: 2 },
      wp: [{ pos: start }, { pos: [far.latitude, far.longitude, 30] }],
    };
    const [problem] = batteryProblems(shortWait, device, at(55));
    assert.match(problem.message, /not enough for this route.*needs 63%/);
  });

  test('routeMinutes respects mode_speed waypoint speeds, dwell (stay + mode_trace), and skips non-geodetic routes', () => {
    const start = [37.4, -6.0, 30];
    const next = offsetLatLon(start[0], start[1], 300, 0);
    const wpSpeedTask = {
      params: { idle_vel: 10, mode_speed: 1, mode_trace: 2 },
      wp: [
        { pos: start, action: { stay: 30 } },
        { pos: [next.latitude, next.longitude, 30], speed: 5 }, // 300 / 5 = 60 s; + 30s stay + 2*3s stop dwell = 96 s = 1.6 min
      ],
    };
    const profile = { vehicle: deviceModelsModel.planningProfileOf(device) };
    const est = routeMinutes(wpSpeedTask, profile);
    assert.ok(Math.abs(est.totalMin - 1.6) < 0.05, `expected ~1.6 min, got ${est.totalMin}`);
    assert.equal(routeMinutes({ wp: [{ pos: start }] }, profile), null);
    assert.equal(taskEnergyBudget({ wp: [{ pos: [0, 0, 10] }, { pos: [200, 0, 10] }] }, profile, 80), null);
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
  test('only the query of load, launch and schedule confirm carries allowLowBattery: a flag in the body is ignored', async () => {
    const loadCalls = [];
    const launchCalls = [];
    const confirmCalls = [];
    const { loadPlan } = missionModel;
    const { launchNow, confirm } = missionScheduler;
    missionModel.loadPlan = async (_planId, options) => {
      loadCalls.push(options.allowLowBattery);
      return {};
    };
    missionScheduler.launchNow = async (_planId, options) => {
      launchCalls.push(options.allowLowBattery);
      return {};
    };
    missionScheduler.confirm = async (_id, options) => {
      confirmCalls.push({ allowLowBattery: options.allowLowBattery, replaceLoaded: options.replaceLoaded });
      return {};
    };
    const res = { json() {}, status() { return this; } };
    const load = (body, query) => missionController.loadMissionPlan({ params: { id: '1' }, body, query }, res);
    const launch = (body, query) =>
      missionController.launchMissionPlan({ params: { id: '1' }, body, query, is: () => 'application/json' }, res);
    const confirmReq = (body, query) => missionController.confirmSchedule({ params: { id: '1' }, body, query }, res);
    try {
      await load({ allowLowBattery: true }, {});
      await load({}, { allowLowBattery: 'yes' });
      await load({}, { allowLowBattery: 'true' });

      await launch({ allowLowBattery: true }, {});
      await launch({}, { allowLowBattery: 'true' });

      await confirmReq({ allowLowBattery: true, replaceLoaded: true }, {});
      await confirmReq({ replaceLoaded: true }, { allowLowBattery: 'true' });
    } finally {
      missionModel.loadPlan = loadPlan;
      missionScheduler.launchNow = launchNow;
      missionScheduler.confirm = confirm;
    }
    assert.deepEqual(loadCalls, [false, false, true]);
    assert.deepEqual(launchCalls, [false, true]);
    assert.deepEqual(confirmCalls, [
      { allowLowBattery: false, replaceLoaded: true },
      { allowLowBattery: true, replaceLoaded: true },
    ]);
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

describe('LoadMissionSM allowLowBattery scope', () => {
  test('state machine passes allowLowBattery only for root tasks when mission.allowLowBattery is true', async () => {
    const { createActor } = await import('xstate');
    const { deviceSM } = await import('../../models/mission/missionExecutionSM.js');
    const calls = [];
    const realSend = commandsController.sendCommandDevice;
    const realPlan = missionController.getPlanOfMission;
    const realTask = missionController.getTask;
    const realMission = missionController.getMissionById;
    const realEdit = missionController.editTask;

    const plan = {
      missionData: {
        tasks: [
          { task_id: 'T1', device: 'x500_1', depends_on: [], params: {}, wp: [{ pos: [37.4, -6.0, 30] }] },
          { task_id: 'T2', device: 'x500_1', depends_on: ['T1'], params: {}, wp: [{ pos: [37.4, -6.0, 30] }] },
        ],
      },
    };
    const tasks = {
      1: { id: 1, taskKey: 'T1', dependsOn: [] },
      2: { id: 2, taskKey: 'T2', dependsOn: ['T1'] },
    };
    missionController.getPlanOfMission = async () => plan;
    missionController.getTask = async (id) => tasks[id];
    missionController.getMissionById = async () => ({ id: 10, allowLowBattery: true });
    missionController.editTask = async () => {};
    commandsController.sendCommandDevice = async (cmd, opts) => {
      if (cmd.type === CommandType.LOAD_MISSION) calls.push({ task: cmd.attributes.tasks[0].task_id, opts });
      return { state: 'error', msg: 'stop here' };
    };

    try {
      for (const taskId of [1, 2]) {
        const actor = createActor(deviceSM);
        actor.start();
        actor.send({ type: 'ChangeId', value: { uavId: device.id, missionId: 10, taskId } });
        await new Promise((r) => setTimeout(r, 30));
        actor.stop();
      }
    } finally {
      commandsController.sendCommandDevice = realSend;
      missionController.getPlanOfMission = realPlan;
      missionController.getTask = realTask;
      missionController.getMissionById = realMission;
      missionController.editTask = realEdit;
    }

    assert.deepEqual(calls, [
      { task: 'T1', opts: { allowLowBattery: true } },
      { task: 'T2', opts: { allowLowBattery: false } },
    ]);
  });
});
