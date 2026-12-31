import { test, describe, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { missionIncidents } from '../../models/mission/missionIncidents.js';
import { eventsModel } from '../../models/events.js';
import { eventsController } from '../../controllers/events.js';
import { missionWpTracking } from '../../models/mission/missionWpTracking.js';
import { positionsModel } from '../../models/positions/positions.js';
import {
  ARM_STATE,
  CONTROL_STATE,
  FLIGHT_MODE,
  FLIGHT_PHASE,
  MISSION_EVENT,
  MISSION_EXEC_STATE,
  TASK_STATUS,
} from '../../config/status.js';

let now = 0;
let events = [];
const DEVICE = 42;

const flying = { armState: ARM_STATE.ARMED, flightMode: FLIGHT_MODE.MISSION, flightPhase: FLIGHT_PHASE.IN_AIR };
const grounded = { ...flying, armState: ARM_STATE.DISARMED, flightPhase: FLIGHT_PHASE.ON_GROUND };

beforeEach(() => {
  now = 1_000_000;
  events = [];
  missionIncidents.configure({
    emit: (e) => events.push(e),
    clock: () => now,
    raiseMs: 3000,
    clearMs: 5000,
    debounce: {},
    noProgressMs: 30000,
    progressMinM: 2,
    obstacleM: 3,
  });
});

const start = (ctx = {}) =>
  missionIncidents.start({ deviceId: DEVICE, missionId: 7, taskId: 1, taskKey: 't1', currentWp: 1, totalWp: 4, ...ctx });

const see = (anomalies = [], sample = {}) =>
  missionIncidents.observe(DEVICE, {
    anomalies,
    attributes: flying,
    altitude: 50,
    distanceM: 500,
    target: {},
    previous: {},
    acceptanceM: 2,
    ...sample,
  });

/** Feeds the same sample once a second for `seconds`, the vehicle getting closer when `speed` says so. */
const fly = (seconds, anomalies, sample = {}, speed = 0) => {
  for (let i = 0; i < seconds; i++) {
    now += 1000;
    see(anomalies, { ...sample, distanceM: (sample.distanceM ?? 500) - speed * i });
  }
};

const log = () => events.map((e) => `${e.attributes.code ?? e.type}:${e.attributes.state ?? ''}`);

describe('missionIncidents: transitions and debounce', () => {
  test('a condition is raised once after holding, and cleared once after being gone', () => {
    start();
    fly(3, ['DEVIATION'], {}, 5);
    assert.deepEqual(log(), []);
    fly(3, ['DEVIATION'], {}, 5);
    assert.deepEqual(log(), ['DEVIATION:raised']);
    fly(5, [], {}, 5);
    assert.deepEqual(log(), ['DEVIATION:raised']);
    fly(2, [], {}, 5);
    assert.deepEqual(log(), ['DEVIATION:raised', 'DEVIATION:cleared']);

    const [raised] = events;
    assert.equal(raised.type, 'mission_incident');
    assert.equal(raised.deviceId, DEVICE);
    assert.equal(raised.missionId, 7);
    assert.deepEqual(raised.attributes, {
      action: 'MissionIncident',
      code: 'DEVIATION',
      state: 'raised',
      severity: 'warning',
      taskId: 1,
      taskKey: 't1',
      currentWp: 1,
      totalWp: 4,
      message: 'The vehicle is moving away from the next waypoint',
    });
  });

  test('a blip shorter than the debounce is nothing', () => {
    start();
    see(['DEVIATION']);
    now += 2000;
    see([]);
    now += 10000;
    missionIncidents.tick();
    assert.deepEqual(log(), []);
  });

  test('the debounce of one code can be set apart', () => {
    missionIncidents.configure({ emit: (e) => events.push(e), clock: () => now, debounce: { DEVIATION: { raiseMs: 0 } } });
    start();
    see(['DEVIATION']);
    assert.deepEqual(log(), ['DEVIATION:raised']);
  });

  test('a clear completes without telemetry; an open incident stays open without it', () => {
    start();
    see(['FAILSAFE', 'DEVIATION'], { attributes: { ...flying, failsafe: true } });
    now += 60000;
    missionIncidents.tick();
    assert.deepEqual(log(), ['FAILSAFE:raised', 'DEVIATION:raised']);
    see(['FAILSAFE'], { attributes: { ...flying, failsafe: true } });
    now += 6000;
    missionIncidents.tick();
    assert.deepEqual(log().slice(2), ['DEVIATION:cleared']);
    assert.deepEqual(
      missionIncidents.listOpen(7).map((i) => [i.code, i.severity, i.taskKey]),
      [['FAILSAFE', 'critical', 't1']]
    );
    assert.deepEqual(missionIncidents.listOpen(8), []);
  });

  test('an attribute the vehicle does not report changes nothing', () => {
    start();
    fly(5, ['ON_GROUND'], { attributes: grounded }, 5);
    fly(10, [], { attributes: {} }, 5);
    assert.deepEqual(log(), ['ON_GROUND:raised']);
  });

  test('the end of the task closes what is open, saying it still held, and forgets the task', () => {
    start();
    see(['FAILSAFE']);
    missionIncidents.end(DEVICE);
    assert.deepEqual(log(), ['FAILSAFE:raised', 'FAILSAFE:cleared']);
    assert.equal(events[1].attributes.taskEnded, true);
    assert.equal(events[1].attributes.stillHolding, true);
    assert.deepEqual(missionIncidents.listOpen(), []);
  });

  test('another task on the same device closes the one before', () => {
    start();
    see(['FAILSAFE']);
    start({ taskId: 2, taskKey: 't2' });
    assert.deepEqual(log(), ['FAILSAFE:raised', 'FAILSAFE:cleared']);
  });
});

describe('missionIncidents: normal at takeoff and at the end', () => {
  test('disarmed on the ground before it ever flew is not an incident', () => {
    start({ currentWp: 0 });
    fly(10, ['DISARMED', 'ON_GROUND', 'RTH_SUSPECTED'], { attributes: grounded });
    assert.deepEqual(log(), []);
  });

  test('a first waypoint reached while still on the ground is not a flight', () => {
    start({ currentWp: 0 });
    missionIncidents.update(DEVICE, { currentWp: 1, totalWp: 5 });
    fly(5, ['DISARMED', 'ON_GROUND'], { attributes: grounded });
    assert.deepEqual(log(), []);
    see([]);
    fly(5, ['ON_GROUND'], { attributes: grounded });
    assert.deepEqual(log(), ['ON_GROUND:raised']);
  });

  test('the same after it flew is', () => {
    start({ currentWp: 0 });
    see([]);
    fly(5, ['ON_GROUND'], { attributes: grounded });
    assert.deepEqual(log(), ['ON_GROUND:raised']);
  });

  test('landing next to the last waypoint, or after it, is not an incident', () => {
    start({ currentWp: 3 });
    fly(5, ['RTH_SUSPECTED'], { distanceM: 6, attributes: { ...flying, flightMode: FLIGHT_MODE.LAND } });
    fly(5, ['RTH_SUSPECTED'], { attributes: { ...flying, flightMode: FLIGHT_MODE.RTL, wp_reached: 4 } });
    assert.deepEqual(log(), []);
    fly(5, ['RTH_SUSPECTED'], { attributes: { ...flying, flightMode: FLIGHT_MODE.RTL } });
    assert.deepEqual(log(), ['RTH_SUSPECTED:raised']);
  });
});

describe('missionIncidents: failsafe and link', () => {
  test('a failsafe without a task is one plain warning, on a task only the incident', () => {
    missionIncidents.failsafe({ deviceId: DEVICE, active: true });
    missionIncidents.failsafe({ deviceId: DEVICE, active: false });
    assert.deepEqual(events, [
      { type: 'warning', deviceId: DEVICE, attributes: { action: 'Failsafe', message: 'The vehicle reports a failsafe' } },
    ]);
    events = [];
    start();
    missionIncidents.failsafe({ deviceId: DEVICE, active: true });
    see(['FAILSAFE'], { attributes: { ...flying, failsafe: true } });
    assert.deepEqual(log(), ['FAILSAFE:raised']);
  });

  test('a failsafe already on when the task starts is raised', () => {
    missionIncidents.start({ deviceId: DEVICE, missionId: 7, taskId: 1, currentWp: 0, totalWp: 4 }, { failsafe: true });
    assert.deepEqual(log(), ['FAILSAFE:raised']);
  });

  test('link lost is raised at once and cleared after the link holds', () => {
    start();
    missionIncidents.setLink(DEVICE, true);
    now += 60000;
    missionIncidents.tick();
    missionIncidents.setLink(DEVICE, false);
    now += 5000;
    missionIncidents.tick();
    assert.deepEqual(log(), ['LINK_LOST:raised', 'LINK_LOST:cleared']);
  });
});

describe('missionIncidents: progress', () => {
  test('NO_PROGRESS after the window, cleared once the vehicle moves on', () => {
    start();
    fly(30, []);
    assert.deepEqual(log(), []);
    fly(2, []);
    assert.deepEqual(log(), ['NO_PROGRESS:raised']);
    fly(8, [], {}, 5);
    assert.deepEqual(log(), ['NO_PROGRESS:raised', 'NO_PROGRESS:cleared']);
  });

  test('climbing is progress', () => {
    start();
    for (let i = 0; i < 60; i++) {
      now += 1000;
      see([], { altitude: i });
    }
    assert.deepEqual(log(), []);
  });

  test('not while paused, by the vehicle or by the GCS', () => {
    start();
    fly(60, ['MISSION_PAUSED'], { attributes: { ...flying, missionExecState: MISSION_EXEC_STATE.PAUSED } });
    assert.deepEqual(log(), ['MISSION_PAUSED:raised']);
    events = [];
    start({ taskId: 2 });
    events = [];
    missionIncidents.setControl(DEVICE, CONTROL_STATE.PAUSED);
    fly(60, []);
    assert.deepEqual(log(), []);
    missionIncidents.setControl(DEVICE, null);
    fly(35, []);
    assert.deepEqual(log(), ['NO_PROGRESS:raised']);
  });

  test('an aborted vehicle that returns, lands and disarms raises nothing, but a failsafe still does', () => {
    start();
    see([]);
    missionIncidents.setControl(DEVICE, CONTROL_STATE.ABORTING);
    fly(60, ['RTH_SUSPECTED', 'DEVIATION']);
    fly(10, ['ON_GROUND', 'DISARMED'], { attributes: grounded });
    assert.deepEqual(log(), []);
    fly(1, ['FAILSAFE']);
    assert.deepEqual(log(), ['FAILSAFE:raised']);
  });

  test('a gap in the positions starts the window again, without clearing', () => {
    start();
    fly(20, []);
    now += 60000;
    fly(20, []);
    assert.deepEqual(log(), []);
    fly(15, []);
    now += 60000;
    fly(20, []);
    assert.deepEqual(log(), ['NO_PROGRESS:raised']);
  });

  test('the stay of the waypoint just reached, or of the one it is at, is not a stall', () => {
    start();
    see([]);
    missionIncidents.update(DEVICE, { currentWp: 2, totalWp: 4 });
    fly(80, [], { previous: { action: { stay: 60 } } });
    assert.deepEqual(log(), []);
    fly(15, [], { previous: { action: { stay: 60 } } });
    assert.deepEqual(log(), ['NO_PROGRESS:raised']);

    events = [];
    start({ taskId: 2 });
    events = [];
    fly(80, [], { distanceM: 3, target: { action: { stay: 60 } } });
    assert.deepEqual(log(), []);
  });

  test('a fresh close obstacle makes it OBSTACLE_BLOCKED, a stale one does not', () => {
    const attributes = () => ({ ...flying, obstacle_info: [null, 1.5, null, null, 40, null], obstacleAt: [null, now, null, null, now, null] });
    start();
    for (let i = 0; i < 32; i++) {
      now += 1000;
      see([], { attributes: attributes() });
    }
    assert.deepEqual(log(), ['OBSTACLE_BLOCKED:raised']);
    assert.deepEqual(events[0].attributes.sides, ['front']);
    assert.deepEqual(events[0].attributes.distances, { front: 1.5 });

    events = [];
    start({ taskId: 2 });
    events = [];
    const stale = { ...attributes() };
    fly(40, [], { attributes: stale });
    assert.deepEqual(log(), ['NO_PROGRESS:raised']);
  });

  test('the vehicle avoiding an obstacle counts only once progress has stopped', () => {
    start();
    const missionEvents = [{ kind: MISSION_EVENT.AVOIDING_OBSTACLE, at: new Date(now).toISOString() }];
    fly(10, [], { attributes: { ...flying, missionEvents } });
    assert.deepEqual(log(), []);
    fly(22, [], { attributes: { ...flying, missionEvents } });
    assert.deepEqual(log(), ['OBSTACLE_BLOCKED:raised']);
    assert.equal(events[0].attributes.vehicleAvoiding, true);
  });
});

describe('wired to the mission tracking', () => {
  test('a tracked task raises incidents, stamps the mission on device events and closes them when it ends', async () => {
    const { Device, MissionPlan, Mission } = sequelize.models;
    const device = await Device.create({ name: 'inc_wired', category: 'px4_mavlink', protocol: 'mavlink' });
    const missionData = {
      version: '4',
      tasks: [{ task_id: 'T1', device: 'inc_wired', depends_on: [], wp: [{ pos: [37, -6, 30] }, { pos: [37.01, -6, 30] }] }],
    };
    const { id: planId } = await MissionPlan.create({ missionData });
    const { id: missionId } = await Mission.create({ name: 'm', planId, status: 'running' });
    missionIncidents.configure({ emit: (e) => events.push(e) });
    await missionWpTracking.init();
    const task = { id: 900, taskKey: 'T1', missionId, deviceId: device.id, status: TASK_STATUS.RUNNING, currentWp: 0 };
    try {
      await missionWpTracking._onTaskUpdated(task);
      await positionsModel.updatePosition({ deviceId: device.id, ...flying, failsafe: true, latitude: 37.005, longitude: -6 });
      await missionWpTracking.checkProgress(device.id, { latitude: 37.005, longitude: -6 });
      assert.deepEqual(log(), ['FAILSAFE:raised']);
      assert.equal(events[0].missionId, missionId);

      await eventsModel.addEvent({ type: 'info', deviceId: device.id, attributes: { n: 'wired' } });
      const stored = await sequelize.models.Event.findOne({ where: { deviceId: device.id, type: 'info' } });
      assert.equal(stored.missionId, missionId);
    } finally {
      await missionWpTracking._onTaskUpdated({ ...task, status: TASK_STATUS.CANCELLED });
    }
    assert.deepEqual(log(), ['FAILSAFE:raised', 'FAILSAFE:cleared']);
  });
});

describe('events and missions', () => {
  test('a device event takes the mission the device flies, an explicit one wins; GET filters by it', async () => {
    const device = await sequelize.models.Device.create({ name: 'inc_dev', category: 'px4_mavlink', protocol: 'mavlink' });
    const { id: planId } = await sequelize.models.MissionPlan.create({ missionData: {} });
    const mission = () => sequelize.models.Mission.create({ name: 'm', planId, status: 'running' });
    const [flown, other] = [await mission(), await mission()];
    eventsModel.setMissionResolver((id) => (id === device.id ? flown.id : undefined));
    try {
      await eventsModel.addEvent({ type: 'info', deviceId: device.id, attributes: { n: 1 } });
      await eventsModel.addEvent({ type: 'info', deviceId: device.id, missionId: other.id, attributes: { n: 2 } });
    } finally {
      eventsModel.setMissionResolver(() => undefined);
    }

    const get = async (query) => {
      const headers = {};
      let body;
      await eventsController.getAll(
        { query },
        { set: (k, v) => (headers[k] = v), json: (b) => (body = b.map((e) => e.attributes.n)) }
      );
      return { headers, body };
    };
    assert.deepEqual(await get({ missionId: String(flown.id) }), { headers: { 'X-Total-Count': '1' }, body: [1] });
    assert.deepEqual((await get({ missionId: String(other.id) })).body, [2]);
  });
});
