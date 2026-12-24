import { test, describe, before, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { requestPlanningModel } from '../../models/mission/requestPlanning.js';
import { requestNotices } from '../../models/mission/requestNotices.js';
import { ExtApp } from '../../models/ExtApp.js';
import { missionController } from '../../controllers/mission.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { taskDispatcher } from '../../models/mission/taskDispatcher.js';
import { commandsController } from '../../controllers/commands.js';
import { CommandType } from '../../config/commandTypes.js';
import { ExtAppController } from '../../controllers/ExtApp.js';
import { TaskGraphError } from '../../models/mission/taskGraph.js';
import { missionRequestModel } from '../../models/mission/missionRequest.js';
import { MISSION_STATUS as M, TASK_STATUS as T, REQUEST_STATUS } from '../../config/status.js';

// --- nothing leaves the process ---
const notices = []; // what the external system is told: [kind, its id]
for (const kind of ['Start', 'Result', 'Media'])
  ExtAppController[`missionReq${kind}`] = async (externalId) => notices.push([kind, externalId]);
let cmds = [];
const failFor = new Map(); // deviceId -> command type that fails
commandsController.sendCommandDevice = async ({ deviceId, type, attributes }) => {
  cmds.push({ deviceId, type, attributes });
  return failFor.get(deviceId) === type ? { state: 'error', msg: 'stub failure' } : { state: 'success', msg: 'stub' };
};

// Fake actor registry (see test-task-dispatcher.js).
const actors = new Map(); // taskId -> { deviceId, alreadyRunning }
missionSMModel.createActorMission = (deviceId, _m, taskId, opts = {}) => actors.set(taskId, { deviceId, ...opts });
missionSMModel.hasActor = (taskId) => actors.has(taskId);
missionSMModel.deviceHasActorInFlight = (deviceId) => [...actors.values()].some((a) => a.deviceId === deviceId);
const finish = async (taskId) => {
  await missionModel.editTask({ id: taskId, status: T.COMPLETED });
  const { deviceId } = actors.get(taskId);
  actors.delete(taskId);
  eventBus.emitSafe(EVENTS.TASK_DEVICE_RELEASED, { deviceId, taskId });
};

const until = async (fn, ms = 3000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    if (await fn()) return true;
    await new Promise((r) => setTimeout(r, 10));
  }
  return false;
};
const byKey = async (missionId) =>
  Object.fromEntries((await missionModel.getTasks({ missionId })).map((t) => [t.taskKey, t]));
const wp = (x) => [{ type: 'takeoff', pos: [x, 0, 10] }];

// Each test gets devices of its own, so no task of another test can hold them.
let n = 0;
let usv, uav, uav2;
const device = async (prefix) =>
  (await sequelize.models.Device.create({ name: `${prefix}_${++n}`, category: 'px4_ros2', camera: [] })).name;

before(() => taskDispatcher.init());
beforeEach(async () => {
  cmds = [];
  failFor.clear();
  [usv, uav, uav2] = [await device('usv'), await device('uav'), await device('uav')];
});

const maritime = () => ({
  name: 'maritime',
  tasks: [
    { task_id: 'T1', device: usv, action: 'NAVIGATE', depends_on: [], params: { max_vel: 3 }, wp: wp(1) },
    { task_id: 'T2', device: uav, action: 'TAKEOFF_AND_SURVEY', depends_on: ['T1'], params: {}, wp: [...wp(2), ...wp(3)] },
    { task_id: 'T3', device: usv, action: 'NAVIGATE', depends_on: ['T2'], params: {}, wp: wp(4) },
  ],
});
const deviceId = async (name) => (await sequelize.models.Device.findOne({ where: { name } })).id;

// Stores a mission and leaves it waiting for its command, without the preflight (test-mission-waiting.js has it).
const load = (missionData) => missionModel.launchNewPlan(missionData, { trigger: 'manual', awaitCommand: true });

describe('manual flow', () => {
  test('load creates every task but loads only the roots, each with its one-task mission', async () => {
    const { missionId, results } = await load(maritime());
    const t = await byKey(missionId);

    assert.deepEqual(results.map((r) => [r.taskKey, r.state]), [['T1', 'success']]);
    assert.equal(t.T1.status, T.LOADED);
    assert.equal(t.T2.status, T.INIT);
    assert.equal(t.T3.status, T.INIT);
    assert.deepEqual(t.T3.dependsOn, ['T2']);
    assert.equal(t.T2.action, 'TAKEOFF_AND_SURVEY');
    assert.equal(t.T2.totalWp, 2);

    const loads = cmds.filter((c) => c.type === CommandType.LOAD_MISSION);
    assert.equal(loads.length, 1);
    assert.deepEqual(loads[0].attributes.tasks.map((x) => [x.task_id, x.depends_on]), [['T1', []]]);
    assert.equal((await missionModel.getMissionValue(missionId)).status, M.INIT);
  });

  test('command starts the roots with an attached state machine, then the dispatcher runs the rest', async () => {
    const { missionId } = await load(maritime());
    const { results } = await missionModel.commandMissionManual(missionId);
    const t = await byKey(missionId);

    assert.deepEqual(results.map((r) => [r.taskKey, r.state]), [['T1', 'success']]);
    assert.equal(t.T1.status, T.COMMANDED);
    assert.deepEqual(actors.get(t.T1.id), { deviceId: await deviceId(usv), alreadyRunning: true });
    assert.equal((await missionModel.getMissionValue(missionId)).status, M.RUNNING);
    assert.ok(!actors.has(t.T2.id), 'T2 waits for T1');

    await finish(t.T1.id);
    assert.ok(await until(() => actors.has(t.T2.id)), 'dispatcher dispatches T2 after T1');
    assert.equal(actors.get(t.T2.id).alreadyRunning, undefined, 'dependents run the full load+command machine');
    await finish(t.T2.id);
    assert.ok(await until(() => actors.has(t.T3.id)));
    await finish(t.T3.id);
    assert.ok(await until(async () => (await missionModel.getMissionValue(missionId)).status === M.COMPLETED));
  });

  test('a task is stamped with its real start the first time it is commanded, not with the graph creation', async () => {
    const { missionId } = await load(maritime());
    const created = (await byKey(missionId)).T2.initTime.getTime();
    await new Promise((r) => setTimeout(r, 15));

    // not commanded yet: untouched by other updates
    await missionModel.editTask({ id: (await byKey(missionId)).T2.id, currentWp: 1 });
    assert.equal((await byKey(missionId)).T2.initTime.getTime(), created);

    const id = (await byKey(missionId)).T2.id;
    await missionModel.editTask({ id, status: T.COMMANDED });
    const started = (await byKey(missionId)).T2.initTime.getTime();
    assert.ok(started > created, 'restamped when commanded');

    // later updates (and the same status again) keep it; an explicit one wins
    await new Promise((r) => setTimeout(r, 15));
    await missionModel.editTask({ id, status: T.COMMANDED });
    await missionModel.editTask({ id, status: T.RUNNING });
    assert.equal((await byKey(missionId)).T2.initTime.getTime(), started);
    const explicit = new Date('2026-01-01T00:00:00Z');
    await missionModel.editTask({ id, initTime: explicit });
    assert.equal((await byKey(missionId)).T2.initTime.getTime(), explicit.getTime());
  });

  test('a repeated command does not touch a running mission', async () => {
    const { missionId } = await load(maritime());
    await missionModel.commandMissionManual(missionId);
    await assert.rejects(missionModel.commandMissionManual(missionId), { status: 409, code: 'NOT_WAITING' });
    assert.equal((await missionModel.getMissionValue(missionId)).status, M.RUNNING);
    assert.equal(cmds.filter((c) => c.type === CommandType.COMMAND_MISSION).length, 1);
  });

  test('a root that fails to load goes to ERROR and skips its whole downstream', async () => {
    failFor.set(await deviceId(usv), CommandType.LOAD_MISSION);
    const { missionId, results } = await load(maritime());
    assert.equal(results[0].state, 'error');
    const t = await byKey(missionId);
    assert.equal(t.T1.status, T.ERROR);
    assert.ok(await until(async () => (await byKey(missionId)).T3.status === T.SKIPPED));
    assert.equal((await byKey(missionId)).T2.status, T.SKIPPED);
    assert.equal((await missionModel.getMissionValue(missionId)).status, M.ERROR);
  });

  test('a root that fails to command goes to ERROR; an independent root still runs', async () => {
    const mission = maritime();
    mission.tasks.push({ task_id: 'T4', device: uav2, depends_on: [], params: {}, wp: wp(9) });
    failFor.set(await deviceId(usv), CommandType.COMMAND_MISSION);
    const { missionId } = await load(mission);
    await missionModel.commandMissionManual(missionId);
    assert.ok(await until(async () => (await byKey(missionId)).T3.status === T.SKIPPED));
    const t = await byKey(missionId);
    assert.equal(t.T1.status, T.ERROR);
    assert.equal(t.T4.status, T.COMMANDED);
    assert.equal((await missionModel.getMissionValue(missionId)).status, M.RUNNING);
  });

  test('legacy route[] still loads, one independent task per route', async () => {
    const { missionId, results } = await load({
      route: [
        { uav: usv, id: 0, attributes: { max_vel: 7 }, wp: wp(1) },
        { uav: uav, id: 0, attributes: {}, wp: wp(2) },
      ],
    });
    assert.deepEqual(results.map((r) => r.taskKey), ['T1', 'T2']);
    const t = await byKey(missionId);
    assert.equal(t.T1.status, T.LOADED);
    assert.equal(t.T2.status, T.LOADED);
    const plan = await missionPlanModel.get((await missionModel.getMissionValue(missionId)).planId);
    assert.equal(plan.missionData.version, '3', 'stored as received, tagged v3 for the client');
    assert.equal(cmds.find((c) => c.type === CommandType.LOAD_MISSION).attributes.tasks[0].params.max_vel, 7);
  });

  test('load answers with the validator warnings that did not stop it, located like /missions/check', async () => {
    const clean = await load(maritime());
    assert.deepEqual(clean.warnings, [], 'a mission with nothing to say carries an empty list, not a missing one');

    const { missionId, warnings } = await load({
      name: 'one ghost',
      tasks: [
        { task_id: 'T1', device: 'no_such_drone', depends_on: [], params: {}, wp: wp(1) },
        { task_id: 'T2', device: uav2, depends_on: [], params: {}, wp: wp(2) },
      ],
    });
    assert.ok(missionId, 'a warning does not refuse the load');
    assert.equal(warnings.length, 1);
    assert.equal(warnings[0].level, 'warning');
    assert.equal(warnings[0].task, 'T1');
    assert.equal(warnings[0].field, 'device');
    assert.match(warnings[0].message, /does not exist/);
  });

  test('an invalid graph is rejected with a 400 before anything is persisted', async () => {
    const plansBefore = (await missionPlanModel.getAll()).length;
    const bad = maritime();
    bad.tasks[0].depends_on = ['T3'];
    await assert.rejects(load(bad), (err) => err instanceof TaskGraphError && err.status === 400);
    assert.equal((await missionPlanModel.getAll()).length, plansBefore);
  });
});

describe('launching a stored plan (launchPlan)', () => {
  const counts = async () => [(await missionPlanModel.getAll()).length, await sequelize.models.Mission.count()];
  const post = async (id, body = {}, query = {}) => {
    const answer = { code: 200 };
    const res = { status: (code) => ((answer.code = code), res), json: (json) => ((answer.json = json), res) };
    await missionController.loadMissionPlan({ params: { id: String(id) }, body, query }, res);
    return answer;
  };

  test('flying it twice gives two missions of ONE plan, each with its own tasks', async () => {
    const { id: planId } = await missionPlanModel.create(maritime());
    const [plans, missions] = await counts();
    const first = await missionModel.launchPlan(planId);
    await missionModel.commandMissionManual(first.missionId);
    const second = await missionModel.launchPlan(planId);

    assert.deepEqual(await counts(), [plans, missions + 2]);
    assert.deepEqual([first.planId, second.planId], [planId, planId]);
    assert.notEqual(first.missionId, second.missionId);
    assert.equal(Object.keys(await byKey(second.missionId)).length, 3);
    assert.equal((await missionModel.getMissionValue(first.missionId)).status, M.RUNNING, 'the one flying is not touched');
  });

  test('by default nothing takes off: it is loaded and waits for the command', async () => {
    const { id: planId } = await missionPlanModel.create(maritime());
    const { missionId } = await missionModel.launchPlan(planId);
    assert.equal((await missionModel.getMissionValue(missionId)).status, M.INIT);
    assert.deepEqual([...new Set(cmds.map((c) => c.type))], [CommandType.LOAD_MISSION]);
    assert.ok(!actors.has((await byKey(missionId)).T1.id));
  });

  test('awaitCommand: false starts it on its own, through the dispatcher', async () => {
    const { id: planId } = await missionPlanModel.create(maritime());
    const { missionId, results } = await missionModel.launchPlan(planId, { trigger: 'automatic', awaitCommand: false });
    const mission = await missionModel.getMissionValue(missionId);
    assert.deepEqual([mission.status, mission.trigger, results], [M.RUNNING, 'automatic', []]);
    assert.ok(actors.has((await byKey(missionId)).T1.id));
  });

  test('a stored plan is checked again when it is launched, and one that cannot fly creates nothing', async () => {
    const { id: planId } = await missionPlanModel.create(maritime());
    await sequelize.models.Device.destroy({ where: { name: [usv, uav] } });
    const before = await counts();
    await assert.rejects(missionModel.launchPlan(planId), (err) => err.status === 400 && /dispositivo conocido/.test(err.message));
    await assert.rejects(missionModel.launchPlan(999999), (err) => err.status === 404);
    assert.deepEqual(await counts(), before);
  });

  test('POST /missions/plans/:id/load flies a stored plan, and stores none', async () => {
    const { id: planId } = await missionPlanModel.create(maritime());
    const [plans] = await counts();
    const { code, json } = await post(planId);
    assert.equal(code, 200);
    assert.equal(json.planId, planId);
    assert.equal(json.results[0].state, 'success');
    assert.equal((await missionModel.getMissionValue(json.missionId)).trigger, 'manual');

    assert.equal((await post('x')).code, 404);
    assert.equal((await post(999999)).code, 404);
    // The body is never a mission: what is loaded is the plan of the URL.
    const again = await post(planId, { replaceLoaded: true, ...maritime() });
    assert.equal(again.json.planId, planId);
    assert.equal((await counts())[0], plans, 'no plan was stored by any of them');
  });

  test('a plan shown to the clients says which stored plan it is, and only the server can say it', async () => {
    const shown = [];
    const stop = eventBus.onSafe(EVENTS.MISSION_PLAN_SHOWN, (plan) => shown.push(plan.planId));
    const { id } = await missionPlanModel.create(maritime());
    const res = { json: () => {} };
    await missionController.showMissionPlan({ params: { id } }, res);
    await missionController.showMission({ body: { ...maritime(), planId: id } }, res);
    assert.ok(await until(() => shown.length === 2));
    assert.deepEqual(shown, [id, null]);
    if (typeof stop === 'function') stop();
  });
});

describe('automatic flow (requestPlanningModel.onPlan)', () => {
  const requested = async () =>
    (await missionRequestModel.create({ name: 'auto', externalId: 1000 + ++n, objective: 1 })).id;
  const missionCount = () => sequelize.models.Mission.count();

  test('runs the mission and dispatches only the roots through the dispatcher', async () => {
    const requestId = await requested();
    const { missionId } = await requestPlanningModel.onPlan(requestId, maritime());
    const m = await missionModel.getMissionValue(missionId);
    assert.equal(m.status, M.RUNNING);
    assert.equal(m.name, 'auto');
    assert.equal((await missionModel.getPlanOfMission(missionId)).requestId, requestId, 'mission → plan → request');
    assert.equal((await missionRequestModel.get(requestId)).status, REQUEST_STATUS.PLANNED);
    const t = await byKey(missionId);
    assert.deepEqual(Object.keys(t).sort(), ['T1', 'T2', 'T3']);
    assert.ok(actors.has(t.T1.id));
    assert.ok(!actors.has(t.T2.id) && !actors.has(t.T3.id));
    await finish(t.T1.id);
    assert.ok(await until(() => actors.has(t.T2.id)));
  });

  test('legacy planner route[] runs every route at once (no dependencies)', async () => {
    const { missionId } = await requestPlanningModel.onPlan(await requested(), {
      route: [
        { uav: usv, id: 0, attributes: {}, wp: wp(1) },
        { uav: uav, id: 1, attributes: {}, wp: wp(2) },
      ],
    });
    const t = await byKey(missionId);
    assert.ok(actors.has(t.T1.id) && actors.has(t.T2.id));
  });

  test('a task on an unknown device fails and skips its dependents; the rest runs', async () => {
    const mission = maritime();
    mission.tasks[1].device = 'ghost_uav';
    mission.tasks.push({ task_id: 'T4', device: uav2, depends_on: [], params: {}, wp: wp(9) });
    const { missionId } = await requestPlanningModel.onPlan(await requested(), mission);
    assert.ok(await until(async () => (await byKey(missionId)).T3.status === T.SKIPPED));
    const t = await byKey(missionId);
    assert.equal(t.T2.status, T.ERROR);
    assert.match(t.T2.errorMessage, /ghost_uav/);
    assert.equal(t.T2.deviceId, null);
    assert.ok(actors.has(t.T1.id) && actors.has(t.T4.id));
  });

  test('a request with no plan that can be flown fails with its reason, and leaves neither a plan nor a mission', async () => {
    const unordered = maritime();
    unordered.tasks[2].device = usv;
    unordered.tasks[2].depends_on = [];
    const ghosts = { tasks: [{ task_id: 'T1', device: 'ghost_uav', depends_on: [], params: {}, wp: wp(1) }] };
    for (const [plan, opts, reason] of [
      [unordered, undefined, /not ordered/],
      [ghosts, undefined, /dispositivo conocido/],
      [{ tasks: [] }, undefined, /no devolvió tareas/],
      [null, { timedOut: true }, /no respondió/],
      [null, { errorMessage: 'Planner failed: infeasibility' }, /infeasibility/],
    ]) {
      const requestId = await requested();
      const [plans, missions] = [(await missionPlanModel.getAll()).length, await missionCount()];
      assert.equal(await requestPlanningModel.onPlan(requestId, plan, opts), false);
      const request = await missionRequestModel.get(requestId);
      assert.equal(request.status, REQUEST_STATUS.ERROR);
      assert.match(request.errorMessage, reason);
      assert.equal((await missionPlanModel.getAll()).length, plans);
      assert.equal(await missionCount(), missions);
      const told = await sequelize.models.Event.findAll({ where: { type: 'error' } });
      assert.ok(told.some((e) => e.attributes.message.startsWith(`Mission request ${requestId}:`)), 'the operator is told');
    }
  });

  test('a failure once the mission exists is the mission’s, not the request’s', async () => {
    const requestId = await requested();
    const real = missionModel._createTasks;
    missionModel._createTasks = async () => {
      throw new Error('disk on fire');
    };
    try {
      assert.equal(await requestPlanningModel.onPlan(requestId, maritime()), false);
    } finally {
      missionModel._createTasks = real;
    }
    const plan = (await missionPlanModel.getAll()).find((p) => p.requestId === requestId);
    const mission = await sequelize.models.Mission.findOne({ where: { planId: plan.id } });
    assert.equal(mission.status, M.ERROR);
    assert.match(mission.errorMessage, /disk on fire/);
    assert.equal((await missionRequestModel.get(requestId)).status, REQUEST_STATUS.PLANNED);
  });

  test('a request is a duplicate while it is planned or flown, and a new attempt once that ended', async () => {
    const requestId = await requested();
    const { externalId } = await missionRequestModel.get(requestId);
    assert.equal((await missionRequestModel.findAlive(externalId)).id, requestId, 'being planned');
    const { missionId } = await requestPlanningModel.onPlan(requestId, maritime());
    assert.equal((await missionRequestModel.findAlive(externalId)).id, requestId, 'being flown');
    await missionModel.editMission({ id: missionId, status: M.ERROR });
    assert.equal(await missionRequestModel.findAlive(externalId), null, 'its mission ended');

    const failed = await requested();
    await missionRequestModel.fail(failed, 'x');
    assert.equal(await missionRequestModel.findAlive((await missionRequestModel.get(failed)).externalId), null);
    assert.equal(await missionRequestModel.findAlive(null), null, 'no external id is never a duplicate');
  });

  test('a request being planned at a restart fails', async () => {
    const requestId = await requested();
    await requestPlanningModel.onPlan(requestId, maritime());

    const waiting = await requested();
    await missionRequestModel.failInterrupted();
    assert.equal((await missionRequestModel.get(waiting)).status, REQUEST_STATUS.ERROR);
    assert.equal((await missionRequestModel.get(requestId)).status, REQUEST_STATUS.PLANNED, 'one already planned is left alone');
  });
});

describe('what the external system is told (requestNotices)', () => {
  // Two independent tasks, so that both can end at once.
  const pair = () => ({
    tasks: [
      { task_id: 'T1', device: uav, depends_on: [], params: {}, wp: wp(1) },
      { task_id: 'T2', device: uav2, depends_on: [], params: {}, wp: wp(2) },
    ],
  });
  const flown = async (requestedBy) => {
    const { id, externalId } = await missionRequestModel.create({ externalId: 5000 + ++n, requestedBy, objective: 1 });
    const { missionId } = await requestPlanningModel.onPlan(id, pair());
    return { externalId, missionId, tasks: Object.values(await byKey(missionId)) };
  };
  const told = async () => {
    await requestNotices._send(null, 'flush', () => {}); // whatever was queued before is out
    return notices.splice(0);
  };
  beforeEach(told);

  test('start, ONE result when the whole mission ends, and its media, in that order and by its own id', async () => {
    const { externalId, tasks } = await flown();
    await finish(tasks[0].id);
    await missionModel.finishTask(tasks[0].id);
    assert.deepEqual(await told(), [['Start', externalId]], 'one task of two is not the mission');
    await finish(tasks[1].id);
    for (const { id } of tasks) await missionModel.finishTask(id); // the state machine closes what tracking already did
    for (const { id } of tasks) await missionModel.endTask(id);
    assert.deepEqual(await told(), [
      ['Result', externalId],
      ['Media', externalId],
    ]);
  });

  test('two tasks ending at the same time close the mission once', async () => {
    const { externalId, tasks } = await flown();
    await Promise.all(tasks.map((task) => finish(task.id)));
    assert.deepEqual(await told(), [
      ['Start', externalId],
      ['Result', externalId],
    ]);
  });

  test('nothing is told about a mission it did not ask for: the operator’s, an agent’s, or its plan flown again by hand', async () => {
    for (const who of ['operator', 'agent']) {
      const { tasks } = await flown(who);
      for (const task of tasks) await finish(task.id);
      for (const task of tasks) await missionModel.endTask(task.id);
    }
    assert.deepEqual(await told(), []);

    const { missionId, tasks } = await flown('external');
    for (const task of tasks) await finish(task.id);
    await told();
    const { planId } = await missionModel.getMissionValue(missionId);
    const again = await missionModel.launchPlan(planId);
    await missionModel.commandMissionManual(again.missionId);
    for (const task of Object.values(await byKey(again.missionId))) await finish(task.id);
    assert.equal((await missionModel.getMissionValue(again.missionId)).status, M.COMPLETED);
    assert.deepEqual(await told(), []);
  });

  test('an external system that is down does not stop the mission nor the next notices', async () => {
    const real = ExtAppController.missionReqStart;
    ExtAppController.missionReqStart = async () => {
      throw new Error('ECONNREFUSED');
    };
    try {
      const { externalId, missionId, tasks } = await flown();
      for (const task of tasks) await finish(task.id);
      assert.equal((await missionModel.getMissionValue(missionId)).status, M.COMPLETED);
      assert.deepEqual(await told(), [['Result', externalId]]);
    } finally {
      ExtAppController.missionReqStart = real;
    }
  });

  test('the start of a tasks[] plan has one route per task with a known device', async () => {
    const plan = pair();
    plan.tasks.push({ task_id: 'T3', device: 'ghost_uav', depends_on: [], params: {}, wp: wp(3) });
    const routes = await ExtApp.startRoutes(plan);
    const known = [await deviceId(uav), await deviceId(uav2)];
    assert.deepEqual(
      routes.map((route) => [route.deviceId, route.wp.length]),
      known.map((id) => [id, 1])
    );
    const legacy = await ExtApp.startRoutes({ route: [{ uav, attributes: {}, wp: wp(1) }] });
    assert.equal(legacy.length, 1);
  });
});

describe('mission plans (POST /missions/plans)', () => {
  test('a tasks[] plan is stored as received with its dependencies, tagged v4', async () => {
    const { id } = await missionPlanModel.create(maritime(), { source: 'agent' });
    const { missionData } = await missionPlanModel.get(id);
    assert.equal(missionData.version, '4');
    assert.deepEqual(missionData.tasks.map((t) => t.depends_on), [[], ['T1'], ['T2']]);
  });

  test('an invalid graph is rejected with a 400 and nothing is stored', async () => {
    const plansBefore = (await missionPlanModel.getAll()).length;
    const bad = maritime();
    bad.tasks[1].depends_on = ['T9'];
    await assert.rejects(missionPlanModel.create(bad), (err) => err instanceof TaskGraphError && err.status === 400);
    assert.equal((await missionPlanModel.getAll()).length, plansBefore);
  });
});
