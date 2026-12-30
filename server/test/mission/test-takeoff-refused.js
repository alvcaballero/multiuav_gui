import { test, describe } from 'node:test';
import assert from 'node:assert/strict';

const { eventBus, EVENTS } = await import('../../common/eventBus.js');
const { missionSMModel } = await import('../../models/mission/missionSM.js');
const { missionController } = await import('../../controllers/mission.js');
const { commandsController } = await import('../../controllers/commands.js');
const { TASK_STATUS: T, TAKEOFF_WAIT } = await import('../../config/status.js');
const { CommandType } = await import('../../config/commandTypes.js');

// The vehicle accepts the mission and refuses to take off. Real state machine; the DB and the device are stubbed.

let task;
let edits;
missionController.updateMission = () => {};
missionController.getTask = async () => task;
missionController.editTask = async (edit) => edits.push(edit);
missionController.getMissionById = async () => ({ allowLowBattery: false });
missionController.getPlanOfMission = async () => ({
  missionData: {
    version: '4',
    tasks: [{ task_id: 'T1', device: 'dev_1', depends_on: [], params: {}, wp: [{ pos: [37, -6, 10] }] }],
  },
});
commandsController.sendCommandDevice = async ({ type }) =>
  type === CommandType.COMMAND_MISSION ? { state: 'error', msg: 'Arming denied: check GPS' } : { state: 'success' };

const until = async (fn, ms = 5000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (fn()) return true;
    await new Promise((r) => setTimeout(r, 10));
  }
  return false;
};

async function launch(taskId, minBattery) {
  task = { id: taskId, deviceId: taskId + 1, taskKey: 'T1', dependsOn: [], minBattery };
  edits = [];
  missionSMModel.createActorMission(task.deviceId, 1, taskId);
  assert.ok(await until(() => edits.some((e) => [T.ERROR, T.INIT].includes(e.status))));
  return edits.at(-1);
}

describe('a refused takeoff', () => {
  test('of a task with a battery wait goes back to the operator, with the reason and no retry', async () => {
    const released = [];
    eventBus.onSafe(EVENTS.TASK_DEVICE_RELEASED, (e) => released.push(e.taskId));
    const edit = await launch(82000, 80);
    assert.equal(edit.status, T.INIT);
    assert.equal(edit.waitState, TAKEOFF_WAIT.READY);
    assert.equal(edit.autoTakeoff, false);
    assert.equal(edit.errorMessage, 'Takeoff refused: Arming denied: check GPS');
    assert.ok(!missionSMModel.hasActor(82000), 'the device is free for the next "Continue"');
    assert.ok(await until(() => released.includes(82000)));
  });

  test('of any other task closes it as an error', async () => {
    const edit = await launch(82010, null);
    assert.equal(edit.status, T.ERROR);
    assert.match(edit.errorMessage, /Arming denied: check GPS/);
  });
});
