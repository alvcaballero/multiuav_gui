import { test, describe, before, beforeEach } from 'node:test';
import assert from 'node:assert/strict';

// Read when the state machine is imported, hence the dynamic imports.
process.env.FILE_DOWNLOAD_TIMEOUT_MS = '150';

const { eventBus, EVENTS } = await import('../../common/eventBus.js');
const { missionModel } = await import('../../models/mission/mission.js');
const { missionSMModel } = await import('../../models/mission/missionSM.js');
const { missionLanding, LANDED_SETTLE_MS } = await import('../../models/mission/missionLanding.js');
const { missionController } = await import('../../controllers/mission.js');
const { commandsController } = await import('../../controllers/commands.js');
const { devicesController } = await import('../../controllers/devices.js');
const { positionsModel } = await import('../../models/positions/positions.js');
const { TASK_STATUS: T, ARM_STATE } = await import('../../config/status.js');

// After its last waypoint a device must always be released: left busy, the dispatcher never sends it another task
// until the server restarts. Real state machine; the DB, the telemetry and the device are stubbed.

let log = []; // what happened to the tasks: [what, taskId, reason?]
let download; // what the device answers to the download command
let wantsDownload;
const arm = new Map(); // deviceId → armState

missionController.updateMission = () => {};
missionController.shouldDownloadFiles = async () => wantsDownload;
missionController.finishTask = async (id) => log.push(['finish', id]);
missionController.endTask = async (id) => log.push(['end', id]);
missionController.updateTaskFiles = async (id) => log.push(['files', id]);
missionController.reportDownloadFailed = async (id, reason) => log.push(['failed', id, reason]);
missionController.getMissionById = async () => ({ initTime: new Date() });
commandsController.sendCommandDevice = async () => download;
devicesController.getDevice = async (id) => ({ id, name: `dev_${id}` });
devicesController.getByName = async (name) => ({ id: Number(name.split('_')[1]), name });
positionsModel.getByDeviceId = (id) => ({ attributes: { armState: arm.get(id) } });

const until = async (fn, ms = 2000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (fn()) return true;
    await new Promise((r) => setTimeout(r, 10));
  }
  return false;
};
const settle = () => new Promise((r) => setTimeout(r, 40));

let next = 81000;
const fly = async () => {
  const [deviceId, taskId] = [next++, next++];
  missionSMModel.createActorMission(deviceId, 1, taskId, { alreadyRunning: true });
  const status = async (value) => {
    eventBus.emitSafe(EVENTS.TASK_UPDATED, { id: taskId, deviceId, status: value });
    await settle();
  };
  await status(T.COMMANDED);
  return { deviceId, taskId, status };
};
const free = (deviceId) => !missionSMModel.deviceHasActorInFlight(deviceId);

before(() => missionLanding.init());
beforeEach(() => {
  log = [];
  wantsDownload = false;
  download = { state: 'success' };
});

describe('a vehicle that lands without saying it finished', () => {
  test('is released once it is disarmed for a while after the last waypoint', async () => {
    const { deviceId, taskId, status } = await fly();
    arm.set(deviceId, ARM_STATE.ARMED);
    assert.equal(await missionLanding.check(deviceId, 0), false);
    await status(T.COMPLETED);
    assert.equal(await missionLanding.check(deviceId, 1000), false, 'still in the air');

    arm.set(deviceId, ARM_STATE.DISARMED);
    assert.equal(await missionLanding.check(deviceId, 2000), false, 'its own signal goes first');
    assert.equal(await missionLanding.check(deviceId, 2000 + LANDED_SETTLE_MS), true);
    assert.ok(await until(() => free(deviceId)), 'the device was not released');
    assert.deepEqual(log, [['finish', taskId], ['end', taskId]]);
  });

  test('is not released before it takes off, though its waypoints count as reached on the ground', async () => {
    const { deviceId, status } = await fly();
    arm.set(deviceId, ARM_STATE.DISARMED);
    await status(T.COMPLETED);
    await missionLanding.check(deviceId, 0);
    assert.equal(await missionLanding.check(deviceId, 10 * LANDED_SETTLE_MS), false);
    assert.equal(free(deviceId), false);
  });

  // An RTL mid-route used to leave the task open and the device busy for ever.
  test('that disarms before its last waypoint closes the task as ERROR and frees the device', async () => {
    const edits = [];
    missionController.editTask = async (task) => edits.push(task);
    const { deviceId, taskId } = await fly();
    arm.set(deviceId, ARM_STATE.ARMED);
    await missionLanding.check(deviceId, 0);
    arm.set(deviceId, ARM_STATE.DISARMED);
    await missionLanding.check(deviceId, 1);
    assert.equal(free(deviceId), false, 'not before it has stayed down');
    assert.equal(await missionLanding.check(deviceId, 10 * LANDED_SETTLE_MS), true);
    assert.ok(await until(() => free(deviceId)));
    assert.equal(edits[0].id, taskId);
    assert.equal(edits[0].status, T.ERROR);
    assert.match(edits[0].errorMessage, /landed before finishing/);
    assert.deepEqual(log, [], 'a cut route downloads nothing');
  });

  test('changes nothing for one that did say it', async () => {
    const { deviceId, taskId, status } = await fly();
    arm.set(deviceId, ARM_STATE.ARMED);
    await missionLanding.check(deviceId, 0);
    await status(T.COMPLETED);
    await missionModel.deviceFinishMission({ name: `dev_${deviceId}` });
    assert.ok(await until(() => free(deviceId)));
    arm.set(deviceId, ARM_STATE.DISARMED);
    await missionLanding.check(deviceId, 1);
    assert.equal(await missionLanding.check(deviceId, 10 * LANDED_SETTLE_MS), false);
    assert.deepEqual(log, [['finish', taskId], ['end', taskId]], 'closed once');
  });
});

describe('the files of a task that flew', () => {
  const finishFlight = async () => {
    wantsDownload = true;
    const flight = await fly();
    missionSMModel.deviceFinishedMission(flight.deviceId);
    return flight;
  };

  test('a device that refuses the download is released, and it is told why', async () => {
    download = { state: 'error', msg: 'Action server not found' };
    const { deviceId, taskId } = await finishFlight();
    assert.ok(await until(() => free(deviceId)));
    assert.deepEqual(log, [['finish', taskId], ['failed', taskId, 'Action server not found'], ['end', taskId]]);
  });

  test('a download that aborts later releases it too', async () => {
    download = { state: 'goal_sent' };
    const { deviceId, taskId } = await finishFlight();
    await settle();
    assert.equal(free(deviceId), false, 'an accepted goal is not a failure');
    await missionModel.deviceSyncFilesFailed({ name: `dev_${deviceId}`, message: 'aborted' });
    assert.ok(await until(() => free(deviceId)));
    assert.deepEqual(log[1], ['failed', taskId, 'aborted']);
  });

  test('one that never answers is released at the time limit', async () => {
    const { deviceId, taskId } = await finishFlight();
    assert.ok(await until(() => free(deviceId)));
    assert.deepEqual(log[1], ['failed', taskId, 'no answer in 0.15 s']);
  });

  test('one that answers brings its files, with no failure', async () => {
    const { deviceId, taskId } = await finishFlight();
    await settle();
    missionSMModel.deviceSyncedFiles(deviceId);
    assert.ok(await until(() => free(deviceId)));
    assert.deepEqual(log, [['finish', taskId], ['files', taskId]]);
  });
});
