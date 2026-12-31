import { test, describe, before } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import sequelize from '../../common/sequelize.js';
import { createMissionRouter } from '../../routes/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { commandsModel } from '../../models/commands/commands.js';
import { CommandType as C } from '../../config/commandTypes.js';
import { MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

// Status codes and `code` of the decision, relief and obstacle routes. What they do is tested on the models
// (test-mission-failure.js, test-obstacle-assist.js).

commandsModel.getCommandTypes = async () => [{ type: C.HOLD }, { type: C.RETURN_HOME }];

let base;
let mission;
let running;
let failed;
let decision;

before(async () => {
  await new Promise((r) => setTimeout(r, 150)); // mission.js fails "interrupted" missions on import
  const app = express();
  app.use(express.json());
  app.use('/missions', createMissionRouter());
  const server = app.listen(0);
  server.unref();
  base = `http://127.0.0.1:${server.address().port}/missions`;

  const device = await sequelize.models.Device.create({ name: 'api_uav', category: 'px4_ros2', camera: [] });
  const wp = [{ type: 'takeoff', pos: [37, -6, 20] }];
  const plan = await missionPlanModel.create({
    tasks: [
      { task_id: 'T1', device: 'api_uav', depends_on: [], params: {}, wp },
      { task_id: 'T2', device: 'api_uav', depends_on: ['T1'], params: {}, wp },
    ],
  });
  mission = await missionModel.createMission({ name: 'api', planId: plan.id, status: M.RUNNING });
  const task = (taskKey, status) =>
    missionModel.createTask({ missionId: mission.id, deviceId: device.id, taskKey, dependsOn: [], status, totalWp: 1 });
  running = await task('T1', T.RUNNING);
  failed = await task('T2', T.ERROR);
  decision = await sequelize.models.MissionDecision.create({
    missionId: mission.id,
    taskId: failed.id,
    deviceId: device.id,
    policy: 'ask',
    createdAt: new Date(),
  });
});

async function call(method, path, body) {
  const response = await fetch(`${base}${path}`, {
    method,
    headers: { 'Content-Type': 'application/json' },
    ...(body && { body: JSON.stringify(body) }),
  });
  const text = await response.text();
  return {
    status: response.status,
    body: response.headers.get('content-type')?.includes('json') ? JSON.parse(text) : text,
  };
}
const get = (path) => call('GET', path);
const post = (path, body = {}) => call('POST', path, body);
const refused = async (answer, status, code) => {
  const { status: got, body } = await answer;
  assert.deepEqual([got, body.code], [status, code], JSON.stringify(body));
  assert.ok(body.error);
};

describe('decision routes', () => {
  test('GET /missions/decisions is the list, not a mission or a task', async () => {
    const all = await get('/decisions');
    assert.equal(all.status, 200);
    assert.ok(all.body.some((d) => d.id === decision.id));
    const none = await get(`/decisions?missionId=${mission.id}&status=resolved`);
    assert.deepEqual(none.body, []);
    assert.equal((await get(`/decisions/${decision.id}`)).body.taskId, failed.id);
  });

  test('400, 404 and 409', async () => {
    await refused(get('/decisions/999999'), 404, 'NOT_FOUND');
    await refused(post('/decisions/999999', { choice: 'continue' }), 404, 'NOT_FOUND');
    await refused(post(`/decisions/${decision.id}`, { choice: 'ask' }), 400, 'BAD_REQUEST');
    assert.equal((await get('/decisions/abc')).status, 404);

    const answered = await post(`/decisions/${decision.id}`, { choice: 'continue' });
    assert.equal(answered.status, 200);
    assert.equal(answered.body.decision.choice, 'continue');
    await refused(post(`/decisions/${decision.id}`, { choice: 'abort_all' }), 409, 'ALREADY_RESOLVED');
  });
});

describe('relief routes', () => {
  test('a task that does not exist, one that did not fail, a launch without a plan or with another one', async () => {
    await refused(post('/tasks/999999/relief/proposal'), 404, 'NOT_FOUND');
    await refused(post(`/tasks/${running.id}/relief/proposal`), 409, 'WRONG_STATE');
    await refused(post(`/tasks/${failed.id}/relief/launch`), 400, 'BAD_REQUEST');
    await refused(post('/tasks/999999/relief/launch', { planId: 1 }), 404, 'NOT_FOUND');
    await refused(post(`/tasks/${failed.id}/relief/launch`, { planId: 999999 }), 409, 'STALE_PROPOSAL');
  });
});

describe('obstacle routes', () => {
  test('a task that does not exist, a wrong body, an id that was never proposed', async () => {
    await refused(get('/tasks/999999/obstacle-context'), 404, 'NOT_FOUND');
    await refused(post(`/tasks/${running.id}/obstacle-manoeuvre`), 400, 'BAD_REQUEST');
    await refused(post(`/tasks/${running.id}/obstacle-manoeuvre`, { manoeuvreId: 'x.wait' }), 409, 'PROPOSAL_UNKNOWN');

    const context = await get(`/tasks/${running.id}/obstacle-context`);
    assert.equal(context.status, 200);
    assert.equal(context.body.blocked, null);
    assert.equal(context.body.distances.front.distanceM, null);
    const wait = context.body.manoeuvres.find((m) => m.type === 'wait');
    await refused(post(`/tasks/${running.id}/obstacle-manoeuvre`, { manoeuvreId: wait.id }), 409, 'REFUSED');
    // An id that ends in `.wait` must never run another manoeuvre: waiting needs no approval.
    const mixed = `${wait.id.split('.')[0]}.climb.wait`;
    await refused(post(`/tasks/${running.id}/obstacle-manoeuvre`, { manoeuvreId: mixed }), 409, 'PROPOSAL_UNKNOWN');
  });
});
