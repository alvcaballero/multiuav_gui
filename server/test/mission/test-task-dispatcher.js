import { test, describe, before, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { taskDispatcher } from '../../models/mission/taskDispatcher.js';
import { positionsModel } from '../../models/positions/positions.js';
import { MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

// Fake actor registry: dispatching a task = "a state machine now runs on its device".
const actors = new Map(); // taskId -> deviceId
missionSMModel.createActorMission = (deviceId, _missionId, taskId) => actors.set(taskId, deviceId);
missionSMModel.hasActor = (taskId) => actors.has(taskId);
missionSMModel.deviceHasActorInFlight = (deviceId) => [...actors.values()].includes(deviceId);
// What the real machine does for a task in the air: closes it as ERROR with the reason, then frees the device.
missionSMModel.holdDeviceTask = ({ deviceId, message }) => {
  const entry = [...actors].find(([, id]) => id === deviceId);
  if (!entry) return null;
  const [taskId] = entry;
  missionModel.editTask({ id: taskId, status: T.ERROR, errorMessage: message }).then(() => release(taskId));
  return taskId;
};
const release = (taskId) => {
  const deviceId = actors.get(taskId);
  actors.delete(taskId);
  eventBus.emitSafe(EVENTS.TASK_DEVICE_RELEASED, { deviceId, taskId });
};

// Close a dispatched task for good, so later tests' device releases don't re-dispatch it.
const finish = async (task) => {
  await missionModel.editTask({ id: task.id, status: T.COMPLETED });
  release(task.id);
};

const until = async (fn, ms = 3000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (await fn()) return true;
    await new Promise((r) => setTimeout(r, 10));
  }
  return false;
};
const status = async (task) => (await missionModel.getTask(task.id)).status;

let d = [];
let deviceSeq = 0;
before(() => {
  taskDispatcher.init();
  taskDispatcher.stableMs = 0;
  taskDispatcher.waitTickMs = 20;
});

beforeEach(async () => {
  actors.clear();
  const n = ++deviceSeq;
  d = [];
  for (const name of [`usv_${n}`, `uav_${n}`, `uav2_${n}`]) {
    d.push((await sequelize.models.Device.create({ name, category: 'px4_ros2', camera: [] })).id);
  }
});

// A mission always flies a plan; what this one says does not matter here, the tasks are created by hand.
async function newMission(status) {
  const plan = await missionPlanModel.create({
    tasks: [{ task_id: 'T1', device: 'any', depends_on: [], params: {}, wp: [{ type: 'takeoff', pos: [0, 0, 10] }] }],
  });
  return missionModel.createMission({ name: 'sched', planId: plan.id, trigger: 'manual', status });
}

async function graph(missionStatus, spec) {
  const mission = await newMission(missionStatus);
  const t = {};
  for (const [taskKey, deviceId, dependsOn = []] of spec) {
    t[taskKey] = await missionModel.createTask({ missionId: mission.id, deviceId, taskKey, dependsOn, status: T.INIT });
  }
  return { mission, t };
}

describe('taskDispatcher', () => {
  test('maritime chain USV -> UAV -> USV runs in dependency order', async () => {
    const [usv, uav] = d;
    const { mission, t } = await graph(M.RUNNING, [['T1', usv], ['T2', uav, ['T1']], ['T3', usv, ['T2']]]);

    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), ['T1']);

    await missionModel.editTask({ id: t.T1.id, status: T.COMPLETED });
    assert.ok(await until(() => actors.has(t.T2.id)), 'T2 dispatched once T1 reached its last waypoint');

    await missionModel.editTask({ id: t.T2.id, status: T.COMPLETED });
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), []);
    assert.ok(!actors.has(t.T3.id), 'T3 waits: T1 state machine still holds the USV');

    release(t.T1.id);
    release(t.T2.id);
    assert.ok(await until(() => actors.has(t.T3.id)), 'T3 dispatched when the USV is released');
    await finish(t.T3);
  });

  test('consecutive tasks on the same device wait for the device, not just the dependency', async () => {
    const [usv] = d;
    const { mission, t } = await graph(M.RUNNING, [['T1', usv], ['T2', usv, ['T1']]]);
    await taskDispatcher.dispatchReady(mission.id);

    await missionModel.editTask({ id: t.T1.id, status: T.COMPLETED });
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), []);

    release(t.T1.id);
    assert.ok(await until(() => actors.has(t.T2.id)));
    await finish(t.T2);
  });

  test('a second flight waits for its minBattery, then for the operator; no reading never holds a root', async () => {
    const [, uav] = d;
    const { mission, t } = await graph(M.RUNNING, [['T1', uav]]);
    const t2 = await missionModel.createTask({
      missionId: mission.id, deviceId: uav, taskKey: 'T2', dependsOn: ['T1'], minBattery: 80, status: T.INIT,
    });
    const report = async (batteryLevel) => {
      await positionsModel.updatePosition({ deviceId: uav, batteryLevel });
      eventBus.emitSafe(EVENTS.POSITION_UPDATED, [positionsModel.getByDeviceId(uav)]);
    };
    await taskDispatcher.dispatchReady(mission.id);
    await report(35); // T1 landed with what it had left
    await finish(t.T1);

    assert.ok(await until(async () => (await missionModel.getTask(t2.id)).errorMessage?.startsWith('Waiting for battery')));
    assert.ok(!actors.has(t2.id), 'not dispatched with 35% when it needs 80%');
    assert.equal(await status(t2), T.INIT);

    await report(97); // the battery was changed
    assert.ok(await until(async () => (await missionModel.getTask(t2.id)).waitState === 'ready'));
    assert.ok(!actors.has(t2.id), 'enough battery alone never makes it take off');
    await taskDispatcher.takeoff(t2.id);
    assert.ok(actors.has(t2.id), 'the operator sends it');
    const sent = await missionModel.getTask(t2.id);
    assert.equal(sent.errorMessage, '');
    assert.equal(sent.waitState, null);
    await finish(t2);

    // a device that never reported a battery is not held (same fail-open rule as the launch check)
    const silent = (await sequelize.models.Device.create({ name: 'uav_silent', category: 'px4_ros2', camera: [] })).id;
    const other = await newMission(M.RUNNING);
    const t3 = await missionModel.createTask({ missionId: other.id, deviceId: silent, taskKey: 'T1', minBattery: 80, status: T.INIT });
    assert.deepEqual(await taskDispatcher.dispatchReady(other.id), ['T1']);
    await finish(t3);
  });

  test('normal tasks without wait_for never queue silently; allowLowBattery skips wait only on roots', async () => {
    const [, uav] = d;
    await positionsModel.updatePosition({ deviceId: uav, batteryLevel: 15 });

    // Without minBattery (no opt-in wait_for), dispatcher dispatches right away so the safety gate fails it explicitly.
    const { mission: normal, t: nt } = await graph(M.RUNNING, [['T1', uav]]);
    assert.deepEqual(await taskDispatcher.dispatchReady(normal.id), ['T1']);
    await finish(nt.T1);

    // With mission.allowLowBattery, a root task with minBattery is NOT held, but a dependent task still waits.
    const plan = await missionPlanModel.create({
      tasks: [{ task_id: 'T1', device: 'any', depends_on: [], params: {}, wp: [{ type: 'takeoff', pos: [0, 0, 10] }] }],
    });
    const forced = await missionModel.createMission({
      name: 'forced', planId: plan.id, trigger: 'manual', status: M.RUNNING, allowLowBattery: true,
    });
    const root = await missionModel.createTask({
      missionId: forced.id, deviceId: uav, taskKey: 'T1', dependsOn: [], minBattery: 80, status: T.INIT,
    });
    const dep = await missionModel.createTask({
      missionId: forced.id, deviceId: uav, taskKey: 'T2', dependsOn: ['T1'], minBattery: 80, status: T.INIT,
    });
    assert.deepEqual(await taskDispatcher.dispatchReady(forced.id), ['T1']);
    await finish(root);
    assert.ok(await until(async () => (await missionModel.getTask(dep.id)).errorMessage?.startsWith('Waiting for battery')));
    assert.ok(!actors.has(dep.id), 'allowLowBattery never covers dependent tasks');
    await missionModel.editTask({ id: dep.id, status: T.SKIPPED });
  });

  describe('takeoff after a battery wait', () => {
    const report = async (deviceId, batteryLevel) => {
      await positionsModel.updatePosition({ deviceId, batteryLevel });
      eventBus.emitSafe(EVENTS.POSITION_UPDATED, [positionsModel.getByDeviceId(deviceId)]);
    };
    const row = (task) => missionModel.getTask(task.id);
    const reaches = (task, waitState) => until(async () => (await row(task)).waitState === waitState);
    // A dependent task whose dependency is done, on a device at `level` %.
    async function held(level, { autoTakeoff = false, deviceId = d[1] } = {}) {
      const { mission, t } = await graph(M.RUNNING, [['T1', d[0]]]);
      await report(deviceId, level);
      const task = await missionModel.createTask({
        missionId: mission.id, deviceId, taskKey: 'T2', dependsOn: ['T1'], minBattery: 80, autoTakeoff, status: T.INIT,
      });
      // After T2 exists: a mission whose tasks are all terminal closes itself.
      await missionModel.editTask({ id: t.T1.id, status: T.COMPLETED });
      await taskDispatcher.dispatchReady(mission.id);
      return { mission, task };
    }

    test('auto takeoff counts down and then goes', async () => {
      taskDispatcher.countdownMs = 150;
      const { task } = await held(90, { autoTakeoff: true });
      assert.ok(await reaches(task, 'countdown'));
      assert.ok((await row(task)).takeoffAt > new Date(0));
      assert.ok(!actors.has(task.id));
      assert.ok(await until(() => actors.has(task.id)), 'dispatched when the countdown ends');
      await finish(task);
    });

    test('pausing the countdown leaves it to the operator, also after another battery change', async () => {
      taskDispatcher.countdownMs = 150;
      const { task } = await held(90, { autoTakeoff: true });
      await taskDispatcher.pauseCountdown(task.id);
      await report(d[1], 20);
      assert.ok(await reaches(task, 'battery'));
      await report(d[1], 95);
      assert.ok(await reaches(task, 'ready'));
      await new Promise((r) => setTimeout(r, 250));
      assert.ok(!actors.has(task.id));
      await taskDispatcher.takeoff(task.id);
      assert.ok(actors.has(task.id));
      await finish(task);
    });

    test('a battery that drops during the countdown cuts it; a later one starts a new countdown', async () => {
      taskDispatcher.countdownMs = 60000;
      const { task } = await held(90, { autoTakeoff: true });
      await report(d[1], 40);
      assert.ok(await reaches(task, 'battery'));
      assert.equal((await row(task)).takeoffAt, null);
      await assert.rejects(taskDispatcher.takeoff(task.id), /not ready for takeoff/);
      await report(d[1], 95);
      assert.ok(await reaches(task, 'countdown'));
      await taskDispatcher.takeoff(task.id); // "Continue" does not wait for the countdown
      assert.ok(actors.has(task.id));
      await finish(task);
    });

    test('an offline device or one in the air is never sent', async () => {
      const { task } = await held(90);
      assert.equal((await row(task)).waitState, 'ready');
      await sequelize.models.Device.update({ status: 'offline' }, { where: { id: d[1] } });
      await assert.rejects(taskDispatcher.takeoff(task.id), /is offline/);
      await sequelize.models.Device.update({ status: 'online' }, { where: { id: d[1] } });
      await positionsModel.updatePosition({ deviceId: d[1], armState: 'ARMED' });
      await assert.rejects(taskDispatcher.takeoff(task.id), /armed or in the air/);
      await positionsModel.updatePosition({ deviceId: d[1], armState: 'DISARMED' });
      assert.ok(await reaches(task, 'ready'), 'offered again once the device is fit');
      await taskDispatcher.takeoff(task.id);
      await finish(task);
    });

    test('cancelling it skips what depends on it and takes no further action', async () => {
      const { mission, task } = await held(30);
      const next = await missionModel.createTask({
        missionId: mission.id, deviceId: d[2], taskKey: 'T3', dependsOn: ['T2'], status: T.INIT,
      });
      await taskDispatcher.cancelTask(task.id);
      assert.equal(await status(task), T.CANCELLED);
      assert.ok(await until(async () => (await status(next)) === T.SKIPPED));
      await assert.rejects(taskDispatcher.takeoff(task.id), /not waiting for a takeoff/);
      await assert.rejects(taskDispatcher.takeoff(999999), (err) => err.status === 404);
    });
  });

  test('nothing is dispatched until the mission is RUNNING', async () => {
    const [usv] = d;
    const { mission, t } = await graph(M.INIT, [['T1', usv]]);
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), []);
    await missionModel.editMission({ id: mission.id, status: M.RUNNING });
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), ['T1']);
    await missionModel.editTask({ id: t.T1.id, status: T.COMPLETED });
    release(t.T1.id);
  });

  test('a failed task skips its whole downstream; an independent branch still runs', async () => {
    const [usv, uav, uav2] = d;
    const { mission, t } = await graph(M.RUNNING, [
      ['T1', usv],
      ['T2', uav, ['T1']],
      ['T3', usv, ['T2']],
      ['T4', uav2],
    ]);
    assert.deepEqual((await taskDispatcher.dispatchReady(mission.id)).sort(), ['T1', 'T4']);

    await missionModel.editTask({ id: t.T1.id, status: T.ERROR });
    release(t.T1.id);
    assert.ok(await until(async () => (await status(t.T3)) === T.SKIPPED), 'skip is transitive');
    assert.equal(await status(t.T2), T.SKIPPED);
    assert.match((await missionModel.getTask(t.T2.id)).errorMessage, /T1/);
    assert.equal(await status(t.T4), T.INIT, 'independent branch untouched');

    await missionModel.editTask({ id: t.T4.id, status: T.COMPLETED });
    release(t.T4.id);
    assert.ok(await until(async () => (await missionModel.getMissionValue(mission.id)).status === M.COMPLETED_WITH_ERRORS));
  });

  test('a device that loses its link mid-mission keeps its task alive by default so BVLOS flights reconnect', async () => {
    const [usv, uav] = d;
    const { mission, t } = await graph(M.RUNNING, [
      ['T1', usv],
      ['T2', uav, ['T1']],
    ]);
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), ['T1']);

    eventBus.emitSafe(EVENTS.EVENT_CREATED, {
      type: 'connection_lost',
      deviceId: usv,
      attributes: { message: 'usv_1: connection lost' },
    });

    await new Promise((r) => setTimeout(r, 40));
    assert.ok(actors.has(t.T1.id), 'running actor stays alive awaiting reconnect');
    assert.equal(await status(t.T1), T.INIT);
    assert.equal((await missionModel.getTask(t.T2.id)).errorMessage, null);

    // Reconnecting and completing T1 dispatches T2 as normal
    eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'connection_restored', deviceId: usv });
    await finish(t.T1);
    assert.ok(await until(() => actors.has(t.T2.id)));
    await finish(t.T2);
  });

  test('with a linkLossTimeoutMs > 0, connection_restored cancels containment; expiring contains and blocks dependents', async () => {
    const prevTimeout = taskDispatcher.linkLossTimeoutMs;
    taskDispatcher.linkLossTimeoutMs = 40;
    try {
      const [usv, uav, uav2] = d;
      const { mission, t } = await graph(M.RUNNING, [
        ['T1', usv],
        ['T2', uav, ['T1']],
        ['T3', usv, ['T2']],
        ['T4', uav2],
      ]);
      assert.deepEqual((await taskDispatcher.dispatchReady(mission.id)).sort(), ['T1', 'T4']);

      // Brief dropout cancelled by connection_restored does not kill T1
      eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'connection_lost', deviceId: usv, attributes: { message: 'brief' } });
      await new Promise((r) => setTimeout(r, 15));
      eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'connection_restored', deviceId: usv });
      await new Promise((r) => setTimeout(r, 45));
      assert.ok(actors.has(t.T1.id), 'reconnected before grace period expired');

      // Sustained dropout past grace period contains T1 and blocks dependents
      eventBus.emitSafe(EVENTS.EVENT_CREATED, {
        type: 'connection_lost',
        deviceId: usv,
        attributes: { message: 'usv_1: connection lost' },
      });

      assert.ok(await until(async () => (await status(t.T1)) === T.ERROR));
      assert.match((await missionModel.getTask(t.T1.id)).errorMessage, /connection_lost/);
      assert.ok(await until(async () => /Blocked/.test((await missionModel.getTask(t.T2.id)).errorMessage ?? '')));
      assert.match((await missionModel.getTask(t.T2.id)).errorMessage, /T1/);
      assert.equal(await status(t.T2), T.INIT, 'blocked, not skipped: a person may still resume it');
      assert.equal(await status(t.T3), T.INIT, 'transitively');
      assert.ok(!actors.has(t.T2.id), 'a blocked task is not dispatched');
      assert.ok(actors.has(t.T4.id), 'the task of another device is untouched');
      assert.equal(await status(t.T4), T.INIT, 'and not closed');
      assert.equal((await missionModel.getMissionValue(mission.id)).status, M.RUNNING, 'the mission stays open');

      await missionModel.editTask({ id: t.T4.id, status: T.COMPLETED });
      release(t.T4.id);
      for (const key of ['T2', 'T3']) await missionModel.editTask({ id: t[key].id, status: T.SKIPPED });
    } finally {
      taskDispatcher.linkLossTimeoutMs = prevTimeout;
    }
  });

  test('battery_low closes the task in the air the same way', async () => {
    const [, uav] = d;
    const { mission, t } = await graph(M.RUNNING, [['T1', uav], ['T2', uav, ['T1']]]);
    await taskDispatcher.dispatchReady(mission.id);

    eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'battery_low', deviceId: uav, attributes: { message: 'Battery low: 12%' } });

    assert.ok(await until(async () => (await status(t.T1)) === T.ERROR));
    assert.ok(await until(() => !actors.has(t.T1.id)), 'held task releases its device');
    assert.match((await missionModel.getTask(t.T1.id)).errorMessage, /battery_low.*12%/);
    assert.equal(await status(t.T2), T.INIT);
    await missionModel.editTask({ id: t.T2.id, status: T.SKIPPED });
  });

  test('other events, and a device that flies no task, change nothing', async () => {
    const [, uav] = d;
    const { mission, t } = await graph(M.RUNNING, [['T1', uav]]);
    await taskDispatcher.dispatchReady(mission.id);

    eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'warning', deviceId: uav, attributes: { message: 'x' } });
    eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'connection_lost', deviceId: d[2], attributes: { message: 'idle' } });
    eventBus.emitSafe(EVENTS.EVENT_CREATED, { type: 'connection_lost', deviceId: null, attributes: {} });
    await new Promise((r) => setTimeout(r, 50));
    assert.ok(actors.has(t.T1.id));
    assert.equal(await status(t.T1), T.INIT);
    await finish(t.T1);
  });

  test('a join waits for every parent', async () => {
    const [usv, uav, uav2] = d;
    const { mission, t } = await graph(M.RUNNING, [['A', usv], ['B', uav, ['A']], ['C', uav2, ['A']], ['D', usv, ['B', 'C']]]);
    await taskDispatcher.dispatchReady(mission.id);
    await missionModel.editTask({ id: t.A.id, status: T.COMPLETED });
    release(t.A.id);
    assert.ok(await until(() => actors.has(t.B.id) && actors.has(t.C.id)));

    await missionModel.editTask({ id: t.B.id, status: T.COMPLETED });
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), []);
    await missionModel.editTask({ id: t.C.id, status: T.COMPLETED });
    assert.ok(await until(() => actors.has(t.D.id)));
    release(t.B.id);
    release(t.C.id);
    await finish(t.D);
  });

  test('concurrent dispatch requests never dispatch a task twice', async () => {
    const [usv] = d;
    const { mission, t } = await graph(M.RUNNING, [['T1', usv]]);
    const calls = [];
    const original = missionSMModel.createActorMission;
    missionSMModel.createActorMission = (...args) => {
      calls.push(args[2]);
      return original(...args);
    };
    const results = await Promise.all([1, 2, 3].map(() => taskDispatcher.dispatchReady(mission.id)));
    missionSMModel.createActorMission = original;
    assert.deepEqual(results.flat(), ['T1']);
    assert.deepEqual(calls, [t.T1.id]);
    await finish(t.T1);
  });

  test('a device busy in another mission (task without state machine) delays dispatch until it ends', async () => {
    const [usv] = d;
    const other = await graph(M.RUNNING, [['X', usv]]);
    await missionModel.editTask({ id: other.t.X.id, status: T.RUNNING }); // manual root: no actor

    const { mission, t } = await graph(M.RUNNING, [['T1', usv]]);
    assert.deepEqual(await taskDispatcher.dispatchReady(mission.id), []);

    await missionModel.editTask({ id: other.t.X.id, status: T.COMPLETED });
    assert.ok(await until(() => actors.has(t.T1.id)), 'freed device is picked up across missions');
    await finish(t.T1);
  });
});

describe('shouldDownloadFiles', () => {
  test('only the device last open task downloads', async () => {
    const [usv, uav] = d;
    const { t } = await graph(M.INIT, [['T1', usv], ['T2', uav, ['T1']], ['T3', usv, ['T2']]]);
    assert.equal(await missionModel.shouldDownloadFiles(t.T1.id), false);
    assert.equal(await missionModel.shouldDownloadFiles(t.T2.id), true);
    await missionModel.editTask({ id: t.T3.id, status: T.SKIPPED });
    assert.equal(await missionModel.shouldDownloadFiles(t.T1.id), true, 'T3 skipped: T1 is now the last');
  });

  // Its state machine would wait in UAVDownloadFiles for a downloadFilesGCS that never comes,
  // and the dispatcher would keep the device busy for good.
  test('a device whose category cannot download files finishes without downloading', async () => {
    // sjtu (ROS) declares no camera_file_download, like the mavlink categories.
    const noFiles = (await sequelize.models.Device.create({ name: 'no_files_1', category: 'sjtu', camera: [] })).id;
    const { t } = await graph(M.INIT, [['T1', noFiles]]);
    assert.equal(await missionModel.shouldDownloadFiles(t.T1.id), false);
  });
});
