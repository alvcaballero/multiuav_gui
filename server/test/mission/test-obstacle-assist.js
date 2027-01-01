import { test, describe, before, beforeEach, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { missionControl } from '../../models/mission/missionControl.js';
import { missionIncidents } from '../../models/mission/missionIncidents.js';
import { obstacleAssist } from '../../models/mission/obstacleAssist.js';
import { offsetLatLon } from '../../common/geo.js';
import { commandsModel } from '../../models/commands/commands.js';
import { commandsController } from '../../controllers/commands.js';
import { positionsModel } from '../../models/positions/positions.js';
import { CommandType as C } from '../../config/commandTypes.js';
import { MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

// Real task machines, telemetry path and missionControl; only the command layer and the catalog are faked.

const PX4 = [C.MOVE_RELATIVE, C.HOLD, C.RETURN_HOME];
const MAVLINK = [...PX4, C.PAUSE_MISSION, C.RESUME_MISSION];
const DJI = [C.PAUSE_MISSION, C.RESUME_MISSION, C.STOP_MISSION];

const offers = new Map();
const behaviour = new Map(); // deviceId -> { type: 'silent' | 'refuse' | (deviceId) => void }
let sent = [];

const tell = (deviceId, patch) => positionsModel.updatePosition({ deviceId, ...patch });
const pause = (ms) => new Promise((r) => setTimeout(r, ms));
const CLEAR = { front: 2, back: 100, left: 100, right: 100, up: 100, down: 100 };

commandsModel.getCommandTypes = async (id) => (offers.get(id) ?? []).map((type) => ({ type }));
commandsController.sendCommandDevice = async ({ deviceId, type, attributes }) => {
  sent.push({ deviceId, type, attributes });
  const how = behaviour.get(deviceId)?.[type];
  if (how === 'refuse') return { state: 'error', msg: 'denied' };
  if (how === 'silent') return { state: 'success' };
  setTimeout(async () => {
    if (how) return how(deviceId);
    if (type === C.HOLD || type === C.PAUSE_MISSION) await tell(deviceId, { flightMode: 'HOLD', speed: 0 });
    if (type === C.RESUME_MISSION) await tell(deviceId, { flightMode: 'MISSION' });
    if (type !== C.MOVE_RELATIVE) return;
    // Heading north: dy is east, dz up
    const at = positionsModel.getByDeviceId(deviceId);
    const moved = offsetLatLon(at.latitude, at.longitude, attributes.dy, attributes.dx);
    await tell(deviceId, { ...moved, altitude: at.altitude + attributes.dz, speed: 0, obstacle_info: CLEAR });
    await pause(30);
    await tell(deviceId, { ...moved, speed: 0 });
  }, 5);
  return { state: 'success' };
};

const devices = new Set();
const limits = {
  stepM: 5,
  climbM: 5,
  speedMs: 1,
  sensorMarginM: 3,
  sensorMaxAgeMs: 400,
  maxHeightM: 120,
  maxClimbM: 15,
  maxOffsetM: 15,
  separationM: 10,
  obstacleClearanceM: 3,
  maxAttempts: 2,
  stillMs: 20,
  proposalTtlMs: 2000,
  timeoutMs: 150,
  waitMs: 40,
  lidarWaitMs: 10,
};

let beat = null;
before(async () => {
  await pause(150); // mission.js fails the "interrupted" missions on import, without being awaited
  missionControl.init();
  missionControl.confirmTimeoutMs = 80;
  missionControl.pollMs = 5;
  obstacleAssist.init();
  obstacleAssist.pollMs = 5;
  obstacleAssist.catalogNear = async () => [];
});

let sensors;
beforeEach(() => {
  sent = [];
  sensors = new Map();
  obstacleAssist.limits = { ...limits };
  obstacleAssist.onAttemptsExhausted = null;
  missionIncidents.configure({ emit: () => {}, noProgressMs: 0 });
  for (const { taskId } of missionSMModel.actorsInFlight()) missionSMModel.DeleteActor(taskId);
  // Sensors and pose keep arriving, as from a real vehicle
  beat = setInterval(() => {
    for (const id of devices) {
      const reading = sensors.get(id);
      const at = positionsModel.getByDeviceId(id);
      if (reading === undefined) continue;
      tell(id, { speed: 0, course: 0, latitude: at.latitude, longitude: at.longitude, altitude: at.altitude, armState: 'ARMED', ...(reading && { obstacle_info: reading }) });
    }
  }, 20);
});
afterEach(() => {
  clearInterval(beat);
  devices.clear();
});

let n = 0;
/** A px4 multirotor stopped 30 m over home with something 2 m in front, its task blocked at waypoint 0. */
async function blocked(commands = PX4, how = {}, reading = CLEAR) {
  n += 1;
  const device = await sequelize.models.Device.create({ name: `obs_${n}`, category: 'px4_ros2', deviceModel: 'x500', camera: [] });
  const id = device.id;
  offers.set(id, commands);
  behaviour.set(id, how);
  const latitude = 37 + n * 0.01;
  const longitude = -6;
  await tell(id, {
    latitude,
    longitude,
    altitude: 130,
    course: 0,
    speed: 0,
    armState: 'ARMED',
    flightMode: 'MISSION',
    home: [latitude, longitude, 100],
    ...(reading && { obstacle_info: reading }),
  });
  devices.add(id);
  sensors.set(id, reading);

  const wp = [0.001, 0.002].map((d) => ({ type: 'takeoff', pos: [latitude + d, longitude, 30] }));
  const plan = await missionPlanModel.create({ tasks: [{ task_id: 'T1', device: device.name, depends_on: [], params: {}, wp }] });
  const mission = await missionModel.createMission({ name: 'obs', planId: plan.id, status: M.RUNNING });
  const task = await missionModel.createTask({ missionId: mission.id, deviceId: id, taskKey: 'T1', dependsOn: [], status: T.INIT, totalWp: 2 });
  missionSMModel.createActorMission(id, mission.id, task.id, { alreadyRunning: true });
  await missionModel.editTask({ id: task.id, status: T.COMMANDED });
  obstacleAssist._onEvent({
    deviceId: id,
    attributes: { action: 'MissionIncident', code: 'OBSTACLE_BLOCKED', state: 'raised', taskId: task.id, currentWp: 0 },
  });
  await pause(40);
  return { id, taskId: task.id, missionId: mission.id };
}

const pick = (context, type) => context.manoeuvres.find((m) => m.type === type);
const run = async (taskId, type, extra) => {
  const context = await obstacleAssist.context(taskId);
  return obstacleAssist.execute(taskId, { manoeuvreId: pick(context, type).id, ...extra });
};
const moves = () => sent.filter((s) => s.type === C.MOVE_RELATIVE);
const refusedWith = (code, reason) => (error) => error.code === code && (!reason || reason.test(error.message));

describe('context', () => {
  test('says what is around, the route left and what may be done', async () => {
    const { taskId } = await blocked();
    const context = await obstacleAssist.context(taskId);
    assert.equal(context.distances.front.distanceM, 2);
    assert.equal(context.holding.reason, null);
    assert.equal(context.nextWaypoint.index, 0);
    assert.equal(Math.round(context.nextWaypoint.bearingDeg), 0);
    assert.equal(context.nextWaypoint.altitudeDiffM, 0);
    assert.equal(context.remainingRoute.length, 2);
    assert.equal(context.lidar, null);
    assert.equal(context.trajectory, null);
    assert.equal(context.resumable, false);
    assert.equal(pick(context, 'sidestep_right').valid, true);
  });

  test('a vehicle that reports its local origin: its route has a height only when it takes off there', async () => {
    const { id, taskId } = await blocked();
    const other = await blocked();
    // The plan takes off at the first waypoint (blocked()), about 110 m north of where the vehicle is.
    const origin = (deviceId, [lat, lng]) => tell(deviceId, { localOrigin: [lat, lng, 100] });
    const takeoff = async (deviceId) => {
      const { latitude, longitude } = positionsModel.getByDeviceId(deviceId);
      return [latitude + 0.001, longitude];
    };
    const heightOfOther = async () => {
      const others = await obstacleAssist._others(id, { ...positionsModel.getByDeviceId(id) });
      return others.find((o) => o.name === `obs_${n}`).path.at(-1).z;
    };
    await origin(id, await takeoff(id));
    await origin(other.id, await takeoff(other.id));
    assert.equal((await obstacleAssist.context(taskId)).nextWaypoint.altitudeDiffM, 0);
    assert.equal(await heightOfOther(), 0);

    // Switched on somewhere else: the origin stayed there, and says nothing of the ground it takes off from
    await origin(id, [36, -6]);
    await origin(other.id, [36, -6]);
    assert.equal((await obstacleAssist.context(taskId)).nextWaypoint.altitudeDiffM, null);
    assert.equal(await heightOfOther(), null);
  });

  test('a silent sensor proposes no move', async () => {
    const { taskId } = await blocked(PX4, {}, null);
    const context = await obstacleAssist.context(taskId);
    assert.equal(context.distances.left.distanceM, null);
    assert.match(pick(context, 'sidestep_left').reason, /no data/);
    await assert.rejects(run(taskId, 'sidestep_left'), refusedWith('REFUSED'));
    assert.equal(moves().length, 0);
  });

  test('stale telemetry proposes no move', async () => {
    const { id, taskId } = await blocked();
    sensors.delete(id);
    await pause(450);
    const context = await obstacleAssist.context(taskId);
    assert.match(pick(context, 'climb').reason, /stale/);
  });

  test('a vehicle that cannot be moved is offered to wait or abort only', async () => {
    const { taskId } = await blocked(DJI);
    const context = await obstacleAssist.context(taskId);
    assert.deepEqual(context.manoeuvres.filter((m) => m.valid).map((m) => m.type), ['wait', 'abort']);
    assert.equal(context.resumable, true);
  });
});

describe('manoeuvre', () => {
  test('holds, moves one step and confirms it by telemetry; PX4 over ROS 2 cannot resume', async () => {
    const { id, taskId } = await blocked();
    const answer = await run(taskId, 'sidestep_right', { resume: true });
    assert.equal(answer.result, 'confirmed', answer.message);
    assert.deepEqual(sent.filter((s) => s.deviceId === id).map((s) => s.type), [C.HOLD, C.MOVE_RELATIVE]);
    assert.deepEqual(moves()[0].attributes, { dx: 0, dy: 5, dz: 0, speed: 1 });
    assert.equal(answer.resumable, false);
    assert.equal(answer.resumed, null);
    assert.match(answer.message, /relief/);
    assert.equal(answer.context.attempts.length, 1);
    assert.equal((await missionModel.getTask(taskId)).controlState, 'paused');
  });

  test('where the device can resume, `resume` goes through missionControl', async () => {
    const { id, taskId } = await blocked(MAVLINK);
    const answer = await run(taskId, 'climb', { resume: true });
    assert.equal(answer.result, 'confirmed', answer.message);
    assert.equal(answer.resumed.result, 'confirmed', answer.resumed.message);
    assert.deepEqual(sent.filter((s) => s.deviceId === id).map((s) => s.type), [C.PAUSE_MISSION, C.MOVE_RELATIVE, C.RESUME_MISSION]);
    assert.equal((await missionModel.getTask(taskId)).controlState, null);
  });

  test('an obstacle that moved between the proposal and the order refuses it', async () => {
    const { id, taskId } = await blocked();
    const context = await obstacleAssist.context(taskId);
    sensors.set(id, { ...CLEAR, right: 30 });
    await pause(40);
    const order = obstacleAssist.execute(taskId, { manoeuvreId: pick(context, 'sidestep_right').id });
    await assert.rejects(order, refusedWith('CHANGED', /got closer/));
    assert.equal(moves().length, 0);
  });

  test('an obstacle that appears while the order is being checked is seen before sending', async () => {
    const { id, taskId } = await blocked();
    const context = await obstacleAssist.context(taskId);
    obstacleAssist.catalogNear = async () => {
      sensors.set(id, { ...CLEAR, right: 6 });
      await tell(id, { obstacle_info: { ...CLEAR, right: 6 } });
      return [];
    };
    try {
      const order = obstacleAssist.execute(taskId, { manoeuvreId: pick(context, 'sidestep_right').id });
      await assert.rejects(order, refusedWith('CHANGED'));
      assert.equal(moves().length, 0);
    } finally {
      obstacleAssist.catalogNear = async () => [];
    }
  });

  test('a proposal expires, and an unknown one is refused', async () => {
    const { taskId } = await blocked();
    obstacleAssist.limits.proposalTtlMs = 10;
    const context = await obstacleAssist.context(taskId);
    await pause(30);
    await assert.rejects(obstacleAssist.execute(taskId, { manoeuvreId: pick(context, 'climb').id }), refusedWith('PROPOSAL_EXPIRED'));
    await assert.rejects(obstacleAssist.execute(taskId, { manoeuvreId: 'nope.climb' }), refusedWith('PROPOSAL_UNKNOWN'));
  });

  test('the sensor going silent during the move stops it with Hold', async () => {
    const { id, taskId } = await blocked(PX4, { [C.MOVE_RELATIVE]: (d) => sensors.set(d, { ...CLEAR, right: 1 }) });
    const answer = await run(taskId, 'sidestep_right');
    assert.equal(answer.result, 'stopped', answer.message);
    assert.equal(sent.filter((s) => s.deviceId === id).at(-1).type, C.HOLD);
  });

  test('not seen there in time is unconfirmed, and it is held', async () => {
    const { id, taskId } = await blocked(PX4, { [C.MOVE_RELATIVE]: 'silent' });
    const answer = await run(taskId, 'sidestep_left');
    assert.equal(answer.result, 'unconfirmed');
    assert.equal(sent.filter((s) => s.deviceId === id).at(-1).type, C.HOLD);
  });

  test('one at a time, and an operator abort cancels it and is sent after it', async () => {
    const { id, taskId } = await blocked(PX4, { [C.MOVE_RELATIVE]: 'silent', [C.RETURN_HOME]: 'silent' });
    obstacleAssist.limits.timeoutMs = 2000;
    const context = await obstacleAssist.context(taskId);
    const running = obstacleAssist.execute(taskId, { manoeuvreId: pick(context, 'sidestep_right').id });
    await assert.rejects(obstacleAssist.execute(taskId, { manoeuvreId: pick(context, 'climb').id }), refusedWith('BUSY'));
    while (!moves().length) await pause(5);
    const abort = missionControl.abortTask(taskId);
    const answer = await running;
    await abort;
    assert.equal(answer.result, 'cancelled', answer.message);
    const after = sent.filter((s) => s.deviceId === id).map((s) => s.type);
    assert.deepEqual(after, [C.HOLD, C.MOVE_RELATIVE, C.RETURN_HOME], 'nothing overrides the abort');
  });

  test('the attempts run out: reported once, the hook is told, only abort is left', async () => {
    const { taskId } = await blocked(PX4);
    const exhausted = [];
    obstacleAssist.onAttemptsExhausted = (x) => exhausted.push(x);
    await run(taskId, 'wait');
    const answer = await run(taskId, 'wait');
    assert.equal(answer.exhausted, true);
    assert.equal(exhausted.length, 1);
    assert.equal(exhausted[0].taskId, taskId);
    assert.deepEqual(answer.context.manoeuvres.filter((m) => m.valid).map((m) => m.type), ['abort']);
    await assert.rejects(run(taskId, 'wait'), refusedWith('EXHAUSTED'));
    assert.equal(exhausted.length, 1);
  });
});
