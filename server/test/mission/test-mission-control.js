import { test, describe, before, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Sequelize } from 'sequelize';
import sequelize from '../../common/sequelize.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { missionLanding, LANDED_SETTLE_MS } from '../../models/mission/missionLanding.js';
import { missionControl, CONTROL_RESULT as R } from '../../models/mission/missionControl.js';
import { taskDispatcher } from '../../models/mission/taskDispatcher.js';
import { commandsModel } from '../../models/commands/commands.js';
import { commandsController } from '../../controllers/commands.js';
import { positionsModel } from '../../models/positions/positions.js';
import { CommandType as C } from '../../config/commandTypes.js';
import { MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

// Real task machines, dispatcher and telemetry path. Only the command layer is faked: what each device offers, what
// it answers, and what its telemetry says afterwards.

const PX4 = [C.RETURN_HOME, C.HOLD, C.LAND];
const MAVLINK = [C.PAUSE_MISSION, C.RESUME_MISSION, C.STOP_MISSION, C.RETURN_HOME, C.HOLD];
const DJI = [C.PAUSE_MISSION, C.RESUME_MISSION, C.STOP_MISSION];

const offers = new Map(); // deviceId -> command types
const behaviour = new Map(); // deviceId -> { type: telemetry patch | 'silent' | 'refuse' }
let sent = []; // [deviceId, type, ms]

const OBEYS = {
  [C.PAUSE_MISSION]: { missionExecState: 'PAUSED' },
  [C.HOLD]: { flightMode: 'HOLD' },
  [C.RESUME_MISSION]: { flightMode: 'MISSION', missionExecState: 'RUNNING' },
  [C.RETURN_HOME]: { flightMode: 'RTL' },
  [C.STOP_MISSION]: { flightMode: 'HOLD' },
};

commandsModel.getCommandTypes = async (id) => (offers.get(id) ?? []).map((type) => ({ type }));
commandsController.sendCommandDevice = async ({ deviceId, type }) => {
  sent.push([deviceId, type, Date.now()]);
  const how = behaviour.get(deviceId)?.[type] ?? OBEYS[type];
  if (how === 'refuse') return { state: 'error', msg: 'denied' };
  if (how && how !== 'silent') setTimeout(() => tell(deviceId, how), 5);
  return { state: 'success' };
};

const tell = (deviceId, patch) => positionsModel.updatePosition({ deviceId, ...patch });
const pause = (ms) => new Promise((r) => setTimeout(r, ms));
const until = async (fn, ms = 2000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (await fn()) return true;
    await pause(5);
  }
  return false;
};
const row = (task) => missionModel.getTask(task.id);
const missionRow = (mission) => missionModel.getMissionValue(mission.id);
const types = (deviceId) => sent.filter((s) => s[0] === deviceId).map((s) => s[1]);
const busy = (deviceId) => missionSMModel.deviceHasActorInFlight(deviceId);

before(async () => {
  await pause(150); // mission.js fails the "interrupted" missions on import, without being awaited
  taskDispatcher.init();
  missionLanding.init();
  missionControl.init();
  missionControl.confirmTimeoutMs = 80;
  missionControl.stillMs = 20;
  missionControl.returnIntervalMs = 40;
  missionControl.pollMs = 5;
});
beforeEach(() => {
  sent = [];
  // Every task in the air counts for the separation check: none is left over from another test.
  for (const { taskId } of missionSMModel.actorsInFlight()) missionSMModel.DeleteActor(taskId);
});

let n = 0;
const newDevice = async (commands, how = {}) => {
  const device = await sequelize.models.Device.create({ name: `ctl_${++n}`, category: 'px4_ros2', camera: [] });
  offers.set(device.id, commands);
  behaviour.set(device.id, how);
  await tell(device.id, { armState: 'ARMED', flightMode: 'MISSION', latitude: 37 + n * 0.01, longitude: -6 });
  return device.id;
};

/** A RUNNING mission whose tasks fly, one per device; `waiting` tasks depend on the first one. */
async function flying(deviceIds, { waiting = [], routes = [] } = {}) {
  const all = [...deviceIds, ...waiting];
  // By default each one flies around where it is, far from the rest.
  const wp = (i) => {
    const { latitude: lat, longitude: lng } = positionsModel.getByDeviceId(all[i]);
    return routes[i] ?? [[lat, lng + 0.0005, 20], [lat, lng + 0.001, 20]];
  };
  const plan = await missionPlanModel.create({
    tasks: all.map((_, i) => ({
      task_id: `T${i + 1}`,
      device: `d${i}`,
      depends_on: i < deviceIds.length ? [] : ['T1'],
      params: {},
      wp: wp(i).map((pos) => ({ type: 'takeoff', pos })),
    })),
  });
  const mission = await missionModel.createMission({ name: 'ctl', planId: plan.id, status: M.RUNNING });
  const tasks = [];
  for (const [i, deviceId] of all.entries()) {
    const started = i < deviceIds.length;
    const task = await missionModel.createTask({
      missionId: mission.id,
      deviceId,
      taskKey: `T${i + 1}`,
      dependsOn: started ? [] : ['T1'],
      status: T.INIT,
      totalWp: 2,
    });
    if (started) {
      missionSMModel.createActorMission(deviceId, mission.id, task.id, { alreadyRunning: true });
      await missionModel.editTask({ id: task.id, status: T.COMMANDED });
    }
    tasks.push(task);
  }
  return { mission, tasks };
}

/** Down and disarmed for long enough, as missionLanding sees it. */
async function land(deviceId) {
  await tell(deviceId, { armState: 'DISARMED', flightPhase: 'ON_GROUND' });
  await missionLanding.check(deviceId, 1000);
  await missionLanding.check(deviceId, 1000 + LANDED_SETTLE_MS);
}

describe('pause', () => {
  test('is confirmed by telemetry, with the command each device offers, and says what cannot be resumed', async () => {
    const px4 = await newDevice(PX4);
    const mav = await newDevice(MAVLINK);
    const { mission, tasks } = await flying([px4, mav]);

    const answer = await missionControl.pauseMission(mission.id);

    assert.deepEqual(types(px4), [C.HOLD]);
    assert.deepEqual(types(mav), [C.PAUSE_MISSION]);
    assert.equal(answer.controlState, 'paused');
    assert.deepEqual(answer.results.map((r) => [r.result, r.resumable]), [[R.CONFIRMED, false], [R.CONFIRMED, true]]);
    assert.match((await row(tasks[0])).controlMessage, /cannot be resumed/);
    assert.equal((await row(tasks[1])).controlState, 'paused');
    assert.equal((await row(tasks[1])).status, T.COMMANDED, 'status is not touched');
  });

  test('an ACK without telemetry, or telemetry from before the order, is never "paused"', async () => {
    const silent = await newDevice(MAVLINK, { [C.PAUSE_MISSION]: 'silent' });
    const { mission, tasks } = await flying([silent]);
    await tell(silent, { flightMode: 'HOLD' }); // cached from before the order
    await pause(10);

    const answer = await missionControl.pauseMission(mission.id);

    assert.equal(answer.results[0].result, R.UNCONFIRMED);
    assert.equal(answer.controlState, 'pausing');
    assert.match(answer.controlMessage, /Not paused: ctl_\d+ \(unconfirmed\)/);
    assert.equal((await row(tasks[0])).controlState, 'pausing');

    await tell(silent, { missionExecState: 'PAUSED' }); // late
    assert.ok(await until(async () => (await missionRow(mission)).controlState === 'paused'));
    assert.equal((await row(tasks[0])).controlState, 'paused');
  });

  test('partial obedience: a refusal and a device with no command do not block the one that obeys', async () => {
    const good = await newDevice(MAVLINK);
    const refuses = await newDevice(MAVLINK, { [C.PAUSE_MISSION]: 'refuse' });
    const none = await newDevice([C.RETURN_HOME]);
    const { mission, tasks } = await flying([good, refuses, none]);

    const answer = await missionControl.pauseMission(mission.id);

    assert.deepEqual(answer.results.map((r) => r.result), [R.CONFIRMED, R.REFUSED, R.UNSUPPORTED]);
    assert.equal(answer.controlState, 'pausing');
    assert.equal((await row(tasks[0])).controlState, 'paused');
    assert.equal((await row(tasks[1])).controlState, 'pausing');
    assert.equal((await row(tasks[2])).controlState, null);
  });

  test('with no mode in the telemetry, only a sustained stop after the order confirms it', async () => {
    const device = await newDevice(MAVLINK, { [C.PAUSE_MISSION]: 'silent' });
    missionControl._telemetry.delete(device);
    const { tasks } = await flying([device]);
    const speeds = setInterval(() => tell(device, { speed: 0.1 }), 10);
    try {
      assert.equal((await missionControl.pauseTask(tasks[0].id)).result, R.CONFIRMED);
    } finally {
      clearInterval(speeds);
    }
  });

  test('nothing new takes off while paused, and a countdown does not survive it', async () => {
    const first = await newDevice(MAVLINK);
    const second = await newDevice(MAVLINK);
    const { mission, tasks } = await flying([first], { waiting: [second] });
    await missionModel.editTask({ id: tasks[1].id, waitState: 'countdown', takeoffAt: new Date(Date.now() - 1) });

    await missionControl.pauseMission(mission.id);
    await missionModel.editTask({ id: tasks[0].id, status: T.COMPLETED });
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), []);
    assert.equal(busy(second), false);
    assert.equal((await row(tasks[1])).waitState, 'device');
  });

  test('a device still being loaded is not commanded once paused', async () => {
    const first = await newDevice(MAVLINK);
    const device = await newDevice(MAVLINK);
    const { mission, tasks } = await flying([first], { waiting: [device] });
    await missionModel.editMission({ id: mission.id, controlState: 'pausing' });

    assert.equal(await missionModel.holdLaunch(tasks[1].id), true);
    assert.equal((await row(tasks[1])).status, T.INIT);
    assert.deepEqual(types(device), []);
  });

  test('warns, without pausing anyone else, when the others still fly past it', async () => {
    const one = await newDevice(MAVLINK);
    const other = await newDevice(MAVLINK);
    const here = positionsModel.getByDeviceId(one);
    const near = [[here.latitude, here.longitude - 0.001, 20], [here.latitude, here.longitude + 0.001, 20]];
    const { tasks } = await flying([one, other], { routes: [undefined, near] });

    const answer = await missionControl.pauseTask(tasks[0].id);

    assert.equal(answer.warnings.length, 1);
    assert.equal(answer.warnings[0].otherTaskId, tasks[1].id);
    assert.deepEqual(types(other), []);
    await assert.rejects(missionControl.resumeTask(tasks[0].id), { status: 409, code: 'RESUME_REFUSED' });
  });

  test('a pause and a resume given outside the GCS show, and leave nothing behind', async () => {
    const device = await newDevice(MAVLINK);
    const { tasks } = await flying([device]);

    await tell(device, { missionExecState: 'PAUSED' }); // the RC
    assert.ok(await until(async () => (await row(tasks[0])).controlState === 'paused'));
    await pause(5);
    await tell(device, { missionExecState: 'RUNNING', flightMode: 'MISSION' });
    assert.ok(await until(async () => (await row(tasks[0])).controlState === null));
  });

  test('a paused mission resumed from the RC is no longer "paused"', async () => {
    const device = await newDevice(MAVLINK);
    const { mission, tasks } = await flying([device]);
    await missionControl.pauseMission(mission.id);
    await pause(10);
    await tell(device, { missionExecState: 'RUNNING', flightMode: 'MISSION' });
    assert.ok(await until(async () => (await missionRow(mission)).controlState === 'pausing'));
    assert.equal((await row(tasks[0])).controlState, null);
  });
});

describe('resume', () => {
  test('clears the order once telemetry shows it flying, and lets the dispatcher go on', async () => {
    const first = await newDevice(MAVLINK);
    const second = await newDevice(MAVLINK);
    const { mission, tasks } = await flying([first], { waiting: [second] });
    await missionControl.pauseMission(mission.id);
    await missionModel.editTask({ id: tasks[1].id, status: T.INIT });

    const answer = await missionControl.resumeMission(mission.id);

    assert.equal(answer.results[0].result, R.CONFIRMED);
    assert.equal(answer.controlState, null);
    assert.equal((await row(tasks[0])).controlState, null);
    assert.ok(!sent.some((s) => s[0] === second && s[1] === C.RESUME_MISSION));
  });

  test('is refused with its reasons, with nothing sent', async () => {
    const device = await newDevice(MAVLINK);
    // Before the task flies: a `battery_low` during it makes the dispatcher close the task.
    await tell(device, { batteryLevel: 5 });
    const { mission } = await flying([device]);
    await missionControl.pauseMission(mission.id);
    sent = [];

    await assert.rejects(missionControl.resumeMission(mission.id), (err) => {
      assert.equal(err.status, 409);
      assert.match(err.message, /5% battery/);
      return true;
    });
    assert.deepEqual(sent, []);
    assert.equal((await missionRow(mission)).controlState, 'paused');
  });

  test('a device paused with Hold cannot be resumed from the GCS', async () => {
    const device = await newDevice(PX4);
    const { mission, tasks } = await flying([device]);
    await missionControl.pauseMission(mission.id);

    const answer = await missionControl.resumeMission(mission.id);

    assert.equal(answer.results[0].result, R.UNSUPPORTED);
    assert.equal(answer.controlState, 'resuming');
    assert.equal((await row(tasks[0])).controlState, 'paused');
  });

  test('wrong states and unknown ids are 409 and 404', async () => {
    const device = await newDevice(MAVLINK);
    const { tasks } = await flying([device]);
    await assert.rejects(missionControl.resumeTask(tasks[0].id), { status: 409 });
    await assert.rejects(missionControl.pauseTask(999999), { status: 404 });
    await assert.rejects(missionControl.abortMission(999999), { status: 404 });
    const loaded = await missionModel.createMission({ name: 'i', planId: (await missionPlanModel.create({
      tasks: [{ task_id: 'T1', device: 'x', depends_on: [], params: {}, wp: [{ type: 'takeoff', pos: [1, 1, 1] }] }],
    })).id, status: M.INIT });
    await assert.rejects(missionControl.abortMission(loaded.id), { status: 409, message: /\/cancel/ });
  });
});

describe('abort', () => {
  test('the task ends CANCELLED and the device is released only once landed and disarmed', async () => {
    const device = await newDevice(PX4);
    const next = await newDevice(PX4);
    const { mission, tasks } = await flying([device], { waiting: [next] });

    const answer = await missionControl.abortTask(tasks[0].id);
    assert.deepEqual([answer.result, answer.action], [R.CONFIRMED, 'return_home']);
    assert.equal(busy(device), true);

    // The way home crosses the last waypoint, and the vehicle says it "finished": neither completes it.
    await missionModel.editTask({ id: tasks[0].id, status: T.COMPLETED, currentWp: 2 });
    missionSMModel.deviceFinishedMission(device);
    assert.equal((await row(tasks[0])).status, T.COMMANDED);
    await missionLanding.check(device, 0);
    assert.equal(busy(device), true);

    await land(device);
    assert.ok(await until(() => !busy(device)));
    assert.equal((await row(tasks[0])).status, T.CANCELLED);
    assert.match((await row(tasks[0])).errorMessage, /Aborted by the operator/);
    assert.equal((await row(tasks[0])).controlState, null);
    assert.ok(await until(async () => (await row(tasks[1])).status === T.SKIPPED));
    assert.deepEqual(types(next), []);
    assert.ok(await until(async () => (await missionRow(mission)).status === M.ERROR));
  });

  test('a mission holds everybody first, then sends the returns apart, nearest to home first', async () => {
    const far = await newDevice(PX4);
    const near = await newDevice(PX4);
    const waiting = await newDevice(PX4);
    for (const [id, metersNorth] of [[far, 500], [near, 10]]) {
      const at = positionsModel.getByDeviceId(id);
      await tell(id, { home: [at.latitude + metersNorth / 111320, at.longitude, 0] });
    }
    const { mission, tasks } = await flying([far, near], { waiting: [waiting] });

    const answer = await missionControl.abortMission(mission.id);

    assert.deepEqual(sent.map((s) => s[1]), [C.HOLD, C.HOLD, C.RETURN_HOME, C.RETURN_HOME]);
    const [first, second] = sent.filter((s) => s[1] === C.RETURN_HOME);
    assert.deepEqual([first[0], second[0]], [near, far]);
    assert.ok(second[2] - first[2] >= 35, 'staggered');
    assert.equal(answer.controlState, 'aborting');
    assert.equal(answer.status, M.RUNNING, 'not closed while they are in the air');
    assert.equal((await row(tasks[2])).status, T.CANCELLED);
    assert.deepEqual(types(waiting), []);
    await assert.rejects(missionControl.pauseMission(mission.id), { status: 409 });

    await land(far);
    await land(near);
    assert.ok(await until(async () => (await missionRow(mission)).status === M.CANCELLED));
    assert.equal((await missionRow(mission)).controlState, null);
  });

  test('a device that cannot return is stopped and reported, and stays busy until it is down', async () => {
    const dji = await newDevice(DJI);
    const { mission, tasks } = await flying([dji]);

    const answer = await missionControl.abortMission(mission.id);
    assert.deepEqual([answer.results[0].result, answer.results[0].action], [R.CONFIRMED, 'stopped_no_return']);
    assert.match((await row(tasks[0])).controlMessage, /needs a person/);

    // DJI reports its own stop: it must not close the task while it hovers.
    missionSMModel.deviceStoppedMission({ deviceId: dji, reason: 'USER', message: 'stopped' });
    await pause(20);
    assert.equal(busy(dji), true);
    await land(dji);
    assert.ok(await until(() => !busy(dji)));
  });

  test('a mission pause or abort never tells a returning device to hold', async () => {
    const returning = await newDevice(PX4);
    const other = await newDevice(PX4);
    const { mission, tasks } = await flying([returning, other]);
    await missionControl.abortTask(tasks[0].id);
    sent = [];

    const paused = await missionControl.pauseMission(mission.id);
    assert.deepEqual(types(returning), []);
    assert.equal(paused.controlState, 'pausing');

    await missionControl.abortMission(mission.id);
    assert.deepEqual(types(returning), [C.RETURN_HOME]);
    assert.deepEqual(types(other), [C.HOLD, C.HOLD, C.RETURN_HOME]);
  });

  test('a refused return leaves the task flying its mission, and says so', async () => {
    const device = await newDevice([C.RETURN_HOME], { [C.RETURN_HOME]: 'refuse' });
    const { tasks } = await flying([device]);

    const answer = await missionControl.abortTask(tasks[0].id);

    assert.equal(answer.result, R.REFUSED);
    assert.equal(answer.controlState, null);
    assert.equal(missionSMModel.isTaskRunning(tasks[0].id), true);
    assert.match((await row(tasks[0])).controlMessage, /refused/);
  });

  test('an unconfirmed return stays aborting; a device with no command is unsupported', async () => {
    const silent = await newDevice(PX4, { [C.RETURN_HOME]: 'silent' });
    const none = await newDevice([]);
    const { mission, tasks } = await flying([silent, none]);

    const answer = await missionControl.abortMission(mission.id);

    const byDevice = new Map(answer.results.map((r) => [r.deviceId, r.result]));
    assert.equal(byDevice.get(silent), R.UNCONFIRMED);
    assert.equal(byDevice.get(none), R.UNSUPPORTED);
    assert.equal((await row(tasks[0])).controlState, 'aborting');
    assert.equal((await row(tasks[1])).controlState, null);
    assert.equal(busy(silent), true);
  });
});

describe('a landing in the middle of the route', () => {
  test('closes the task as ERROR; a vehicle not yet armed does not', async () => {
    const flew = await newDevice(PX4);
    const onGround = await newDevice(PX4);
    await tell(onGround, { armState: 'DISARMED' });
    const { tasks } = await flying([flew, onGround]);

    await missionLanding.check(flew, 0);
    await missionLanding.check(onGround, 0);
    await land(flew);
    await land(onGround);

    assert.ok(await until(() => !busy(flew)));
    assert.equal((await row(tasks[0])).status, T.ERROR);
    assert.match((await row(tasks[0])).errorMessage, /landed before finishing/);
    assert.equal(busy(onGround), true);
  });
});

describe('restart and upgrade', () => {
  test('an interrupted mission keeps no order', async () => {
    const device = await newDevice(MAVLINK);
    const { mission, tasks } = await flying([device]);
    await missionControl.pauseMission(mission.id);

    await missionModel.failInterruptedMissions();

    assert.equal((await missionRow(mission)).controlState, null);
    assert.equal((await row(tasks[0])).controlState, null);
  });

  test('an old database gets the new columns at startup', async () => {
    const dir = mkdtempSync(path.join(tmpdir(), 'gcs-control-'));
    const storage = path.join(dir, 'old.sqlite');
    try {
      const old = new Sequelize({ dialect: 'sqlite', storage, logging: false });
      await old.query('CREATE TABLE Mission (id INTEGER PRIMARY KEY, name TEXT, planId INTEGER, status TEXT)');
      await old.query('CREATE TABLE MissionTask (id INTEGER PRIMARY KEY, missionId INTEGER, taskKey TEXT)');
      await old.close();

      const code = "const { default: db } = await import('./common/sequelize.js'); await db.close();";
      const child = spawnSync(process.execPath, ['--input-type=module', '-e', code], {
        cwd: fileURLToPath(new URL('../..', import.meta.url)),
        env: { ...process.env, DB: 'false', DB_STORAGE: storage, LOG_FILES: 'false' },
        encoding: 'utf8',
        timeout: 30000,
      });
      assert.equal(child.status, 0, child.stderr);

      const upgraded = new Sequelize({ dialect: 'sqlite', storage, logging: false });
      for (const table of ['Mission', 'MissionTask']) {
        const columns = await upgraded.query(`PRAGMA table_info(${table})`, { type: upgraded.QueryTypes.SELECT });
        const names = columns.map((c) => c.name);
        assert.ok(names.includes('controlState') && names.includes('controlMessage'), table);
      }
      await upgraded.close();
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  });
});
