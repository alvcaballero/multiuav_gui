import { test, describe, before, after, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import sequelize from '../../common/sequelize.js';
import { createMissionRouter } from '../../routes/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { missionRequestModel } from '../../models/mission/missionRequest.js';
import { missionScheduleModel, scheduleSettings } from '../../models/mission/missionSchedule.js';
import { missionScheduler } from '../../models/mission/missionScheduler.js';
import { requestPlanningModel } from '../../models/mission/requestPlanning.js';
import { requestNotices } from '../../models/mission/requestNotices.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { positionsModel } from '../../models/positions/positions.js';
import { plannersRegistry } from '../../models/planners/plannersRegistry.js';
import { BUILTIN_MANIFEST } from '../../models/planners/builtin/nearestNeighbor.js';
import { setTerrainProvider } from '../../models/terrain/terrainProvider.js';
import { commandsController } from '../../controllers/commands.js';
import { eventsController } from '../../controllers/events.js';
import { ExtAppController } from '../../controllers/ExtApp.js';
import { DEVICE_STATUS, MISSION_STATUS as M, TASK_STATUS as T, SCHEDULE_STATUS as S } from '../../config/status.js';

// Takeoffs still to come: scheduled flights, approvals and launch over HTTP. The clock is injected (`tick(now)`); only the
// planner, the link to the vehicle, the state machines, the ground and ExtApp are fake.

const notices = [];
for (const kind of ['Start', 'Result', 'Media'])
  ExtAppController[`missionReq${kind}`] = async (externalId) => notices.push([kind, externalId]);
commandsController.sendCommandDevice = async () => ({ state: 'success', msg: 'stub' });
const flights = []; // one per task sent to fly
let inFlight = [];
missionSMModel.createActorMission = (deviceId, missionId, taskId) => flights.push({ deviceId, missionId, taskId });
missionSMModel.actorsInFlight = () => inFlight;
const positions = new Map();
positionsModel.getByDeviceId = (id) => positions.get(id);
const events = [];
eventsController.addEvent = async (event) => events.push(event);
let groundKnown = true;
setTerrainProvider({
  name: 'test',
  elevations: async (points) => ({
    elevations: points.map(() => (groundKnown ? 0 : null)),
    reason: groundKnown ? null : 'no data',
  }),
});

const HOME = [37.4, -6];
const here = () => ({ latitude: HOME[0], longitude: HOME[1], attributes: {} });
const wp = [
  { type: 'takeoff', pos: [...HOME, 10] },
  { type: 'waypoint', pos: [HOME[0] + 0.0001, HOME[1], 10] },
];
const tasksFor = (name) => [{ task_id: 'T1', device: name, depends_on: [], params: {}, wp }];

let plannerAnswer; // () => the planner's poll
let plannerWarnings = []; // what it answers to the request
let asked = []; // what the planner was sent
let server, base;
before(async () => {
  plannersRegistry.readConfig = () => ({
    planners: [
      {
        id: 'fake',
        url: 'http://fake.test',
        protocol: 'smart-flies',
        default: true,
        timeoutS: 60,
        manifest: BUILTIN_MANIFEST,
      },
    ],
  });
  plannersRegistry.createAdapter = () => ({
    check: async () => ({ ok: true }),
    submit: async (request) => {
      asked.push(request);
      return { warnings: plannerWarnings };
    },
    poll: async () => plannerAnswer(),
  });
  await plannersRegistry.init();
  plannersRegistry.stop();

  const app = express();
  app.use(express.json());
  app.use('/api/missions', createMissionRouter());
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}/api/missions`;
});
after(() => server.close());

let n = 0;
let uav, planId;
const newDevice = async () => {
  const row = await sequelize.models.Device.create({
    name: `drone_${++n}`,
    category: 'px4_ros2',
    deviceModel: 'x500',
    status: DEVICE_STATUS.ONLINE,
    camera: [],
  });
  positions.set(row.id, here());
  return row;
};
const planned = (name) => ({ status: 'done', plan: { tasks: tasksFor(name) } });
beforeEach(async () => {
  await sequelize.models.MissionSchedule.destroy({ where: {} });
  positions.clear();
  uav = await newDevice();
  planId = (await missionPlanModel.create({ tasks: tasksFor(uav.name) })).id;
  plannerAnswer = () => planned(uav.name);
  plannerWarnings = [];
  asked = [];
  events.length = 0;
  flights.length = 0;
  inFlight = [];
  notices.length = 0;
  groundKnown = true;
  scheduleSettings.allowAutomatic = true;
});

const call = async (method, path, body) => {
  const res = await fetch(`${base}${path}`, {
    method,
    headers: { 'Content-Type': 'application/json' },
    ...(body !== undefined && { body: JSON.stringify(body) }),
  });
  return { status: res.status, body: await res.json().catch(() => null) };
};
const post = (path, body = {}) => call('POST', path, body);
const until = async (fn, ms = 3000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    const value = await fn();
    if (value) return value;
    await new Promise((r) => setTimeout(r, 10));
  }
  return null;
};

const HOUR = 3600 * 1000;
let T0; // the date of the last schedule
const at = (seconds) => new Date(T0.getTime() + seconds * 1000);
const schedule = async (body = {}, plan = planId) => {
  T0 = new Date(Date.now() + HOUR);
  const res = await post(`/plans/${plan}/launch`, { scheduledAt: T0.toISOString(), ...body });
  assert.equal(res.status, 201, JSON.stringify(res.body));
  return res.body.scheduleId;
};
const row = (id) => missionScheduleModel.get(id);
const statusOf = async (id) => (await row(id)).status;
const missionCount = () => sequelize.models.Mission.count();
const tick = (seconds) => missionScheduler.tick(at(seconds));

// A stored request and its plan, as the planner's answer leaves them.
const requested = async (externalId = null) => {
  const request = await missionRequestModel.create({
    externalId,
    name: 'req',
    objective: 4,
    planner: 'fake',
    locations: [{ name: 'g', items: [{ latitude: HOME[0], longitude: HOME[1] }] }],
    assignments: [{ devices: { id: uav.id }, base: { id: 1, latitude: HOME[0], longitude: HOME[1] } }],
  });
  const plan = await missionPlanModel.create({ tasks: tasksFor(uav.name) }, { requestId: request.id });
  return { requestId: request.id, planId: plan.id };
};
const askWithDate = (scheduledAt, extra = {}) =>
  post('/requests', {
    id: 7000 + ++n,
    name: 'later',
    objetivo: 4,
    locations: [{ name: 'g', items: [{ latitude: HOME[0], longitude: HOME[1] }] }],
    assignments: [{ device: { id: uav.id }, base: { id: 1, latitude: HOME[0], longitude: HOME[1] } }],
    scheduledAt,
    ...extra,
  });

describe('scheduled flights', () => {
  test('nothing flies without a confirmation: it is missed', async () => {
    const id = await schedule();
    await tick(-600);
    assert.equal(await statusOf(id), S.SCHEDULED);
    await tick(-200);
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);
    await tick(1);
    await tick(250);
    assert.equal(flights.length, 0);
    await tick(301);
    const missed = await row(id);
    assert.equal(missed.status, S.MISSED);
    assert.match(missed.errorMessage, /confirmed it/);
    assert.equal((await post(`/schedules/${id}/confirm`)).status, 409);
    assert.equal(flights.length, 0);
  });

  test('confirmed early it waits for its time, and two ticks at once launch it once', async () => {
    const id = await schedule();
    assert.equal((await post(`/schedules/${id}/confirm`, { planId })).body.status, S.CONFIRMED);
    const missions = await missionCount();
    await tick(-200);
    await tick(-1);
    assert.equal(await missionCount(), missions);
    await Promise.all([tick(1), tick(1)]);
    await tick(10);
    assert.equal(await missionCount(), missions + 1);
    assert.equal(flights.length, 1);
    const launched = await row(id);
    assert.equal(launched.status, S.LAUNCHED);
    const mission = await missionModel.getMissionValue(launched.missionId);
    assert.deepEqual([mission.status, mission.trigger], [M.RUNNING, 'scheduled']);
  });

  test('confirmed late: inside the tolerance it flies, outside it does not', async () => {
    const inside = await schedule();
    await tick(10);
    await missionScheduler.confirm(inside, { now: at(100) });
    await tick(110);
    assert.equal(await statusOf(inside), S.LAUNCHED);

    positions.set((await newDevice()).id, here());
    const outside = await schedule();
    await tick(10);
    await assert.rejects(missionScheduler.confirm(outside, { now: at(301) }), (err) => err.status === 409);
    assert.equal(await statusOf(outside), S.MISSED);
    assert.equal(flights.length, 1);
  });

  test('autoLaunch flies on its own only with the setting on and everything checked', async () => {
    const auto = await schedule({ autoLaunch: true });
    await tick(-200);
    assert.equal(await statusOf(auto), S.CONFIRMED);
    await tick(1);
    assert.equal(await statusOf(auto), S.LAUNCHED);
    assert.equal(flights.length, 1);
  });

  test('autoLaunch waits for a person when something cannot be verified, at the notice or at the takeoff', async () => {
    groundKnown = false;
    const early = await schedule({ autoLaunch: true });
    await tick(-200);
    assert.equal(await statusOf(early), S.AWAITING_CONFIRMATION);
    assert.match((await row(early)).reason, /terrain was NOT checked/);
    await tick(1);
    assert.equal(flights.length, 0);

    groundKnown = true;
    const late = await schedule({ autoLaunch: true });
    await tick(-200);
    positions.delete(uav.id);
    await tick(1);
    assert.equal(await statusOf(late), S.AWAITING_CONFIRMATION);
    assert.equal(flights.length, 0);
    // A person who has seen it may.
    await missionScheduler.confirm(late, { now: at(20) });
    await tick(30);
    assert.equal(await statusOf(late), S.LAUNCHED);
  });

  test('with the setting off autoLaunch is refused, and one already stored does not fly on its own', async () => {
    const id = await schedule({ autoLaunch: true });
    await tick(-200);
    scheduleSettings.allowAutomatic = false;
    await tick(1);
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);
    assert.equal(flights.length, 0);
    const refused = await post(`/plans/${planId}/launch`, {
      scheduledAt: new Date(Date.now() + HOUR).toISOString(),
      autoLaunch: true,
    });
    assert.deepEqual([refused.status, refused.body.code], [400, 'INVALID_SCHEDULE']);
  });

  test('a device offline, far or busy is tried again, then missed', async () => {
    const trouble = {
      offline: () => uav.update({ status: DEVICE_STATUS.OFFLINE }),
      far: () => positions.set(uav.id, { ...here(), latitude: HOME[0] + 0.01 }),
      busy: () => (inFlight = [{ taskId: 999999, missionId: 999999, deviceId: uav.id }]),
    };
    for (const [code, make] of Object.entries(trouble)) {
      const id = await schedule({ autoLaunch: true });
      await tick(-200);
      await make();
      await tick(1);
      await tick(100);
      const waiting = await row(id);
      assert.equal(waiting.status, S.CONFIRMED, code);
      const codes = waiting.problems.map((p) => p.code);
      assert.ok(codes.includes(code), code);
      assert.equal(flights.length, 0, code);
      await tick(301);
      assert.equal(await statusOf(id), S.MISSED, code);
      await uav.update({ status: DEVICE_STATUS.ONLINE });
      positions.set(uav.id, here());
      inFlight = [];
    }
    const id = await schedule({ autoLaunch: true });
    await tick(-200);
    await uav.update({ status: DEVICE_STATUS.OFFLINE });
    await tick(1);
    await uav.update({ status: DEVICE_STATUS.ONLINE });
    await tick(20);
    assert.equal(await statusOf(id), S.LAUNCHED);
  });

  test('confirmed, but the device has said nothing yet (a restart): it waits for it, then flies or is missed', async () => {
    const [heard, silent] = [await schedule(), await schedule()];
    for (const id of [heard, silent]) await missionScheduler.confirm(id, { now: at(-100) });
    positions.clear();
    await tick(1);
    assert.deepEqual([await statusOf(heard), await statusOf(silent)], [S.CONFIRMED, S.CONFIRMED]);
    assert.equal(flights.length, 0);

    await missionScheduler.cancel(silent, { now: at(2) });
    positions.set(uav.id, here());
    await tick(10);
    assert.equal(await statusOf(heard), S.LAUNCHED);

    const never = await schedule({}, (await missionPlanModel.create({ tasks: tasksFor((await newDevice()).name) })).id);
    await missionScheduler.confirm(never, { now: at(-100) });
    positions.clear();
    await tick(1);
    await tick(301);
    const missed = await row(never);
    assert.equal(missed.status, S.MISSED);
    assert.match(missed.errorMessage, /position/);
    assert.equal(flights.length, 1);
  });

  test('a cancel racing with the launch: one of them wins, never both', async () => {
    for (const cancelFirst of [true, false]) {
      uav = await newDevice();
      planId = (await missionPlanModel.create({ tasks: tasksFor(uav.name) })).id;
      flights.length = 0;
      const id = await schedule({ autoLaunch: true });
      await tick(-200);
      const jobs = [() => missionScheduler.cancel(id), () => tick(1)];
      if (!cancelFirst) jobs.reverse();
      await Promise.allSettled(jobs.map((job) => job()));
      const status = await statusOf(id);
      assert.equal(flights.length, status === S.LAUNCHED ? 1 : 0, status);
      assert.ok([S.LAUNCHED, S.CANCELLED].includes(status), status);
    }
  });

  test('an edit drops the confirmation, and a yes is to one plan', async () => {
    const id = await schedule();
    await post(`/schedules/${id}/confirm`);
    const other = (await missionPlanModel.create({ tasks: tasksFor(uav.name) })).id;
    const edited = await call('PATCH', `/schedules/${id}`, { planId: other });
    assert.deepEqual([edited.status, edited.body.status, edited.body.confirmedAt], [200, S.SCHEDULED, null]);
    const stale = await post(`/schedules/${id}/confirm`, { planId });
    assert.deepEqual([stale.status, stale.body.code], [409, 'PLAN_CHANGED']);
    await tick(1);
    assert.equal(flights.length, 0);

    for (const scheduledAt of [null, '', '2020-01-01T10:00:00Z', '2030-01-01T10:00:00']) {
      const bad = await call('PATCH', `/schedules/${id}`, { scheduledAt });
      assert.deepEqual([bad.status, bad.body.code], [400, 'INVALID_SCHEDULE'], String(scheduledAt));
    }
    assert.equal((await call('PATCH', '/schedules/999999', {})).status, 404);
  });

  test('after a restart: launching and planning rows fail, the rest goes on; old alive missions are closed', async () => {
    const ids = {};
    for (const status of [S.PLANNING, S.LAUNCHING, S.SCHEDULED, S.AWAITING_CONFIRMATION, S.CONFIRMED]) {
      ids[status] = await schedule();
      await missionScheduleModel.update(ids[status], { status });
    }
    const old = await missionModel.createMission({
      name: 'old',
      planId,
      status: M.RUNNING,
      uav: [uav.id],
      initTime: new Date(Date.now() - 72 * HOUR),
    });
    await sequelize.models.Mission.update({ initTime: new Date(Date.now() - 72 * HOUR) }, { where: { id: old.id } });
    await missionModel.failInterruptedMissions();
    assert.equal(await statusOf(ids[S.PLANNING]), S.ERROR);
    assert.equal(await statusOf(ids[S.LAUNCHING]), S.ERROR);
    for (const status of [S.SCHEDULED, S.AWAITING_CONFIRMATION, S.CONFIRMED]) {
      assert.equal(await statusOf(ids[status]), status);
    }
    assert.equal((await missionModel.getMissionValue(old.id)).status, M.ERROR);
    assert.equal(flights.length, 0);
  });
});

describe('replan', () => {
  test('starts before the notice by the planner timeout, and the NEW plan is what gets confirmed', async () => {
    const request = await requested();
    const id = await schedule({ replan: true }, request.planId);
    await post(`/schedules/${id}/confirm`);
    await tick(-370);
    assert.equal(await statusOf(id), S.CONFIRMED);
    await tick(-350);
    const replanned = await until(async () => {
      const current = await row(id);
      return current.planId !== request.planId && current;
    });
    assert.ok(replanned);
    assert.deepEqual([replanned.status, replanned.confirmedAt], [S.SCHEDULED, null]);
    await tick(1);
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);
    assert.equal(flights.length, 0);
    assert.equal(asked.length, 1);
  });

  test('what the planner warned about is on the row at once, and stays after an edit and the notice', async () => {
    const message = 'the flight does not fit the battery';
    const said = (current) => (current.problems ?? []).map((p) => [p.code, p.level, p.message]);
    const told = () => events.filter((e) => e.attributes.action === 'PlannerWarnings').length;
    const expected = [['planner', 'warning', message]];
    plannerWarnings = [message];

    // the first plan of a request with a date
    const asking = await askWithDate(new Date(Date.now() + HOUR).toISOString());
    const first = await until(async () => {
      const current = await row(asking.body.scheduleId);
      return current.status === S.SCHEDULED && current;
    });
    assert.deepEqual(said(first), expected);
    assert.equal(told(), 1);

    // a replan
    const request = await requested();
    const id = await schedule({ replan: true }, request.planId);
    assert.deepEqual(said(await row(id)), []);
    await missionScheduler.cancel(first.id);
    await tick(-350);
    const replanned = await until(async () => {
      const current = await row(id);
      return current.planId !== request.planId && current;
    });
    assert.deepEqual(said(replanned), expected);
    assert.deepEqual((await missionPlanModel.get(replanned.planId)).warnings, [message]);
    assert.equal(told(), 2);

    await call('PATCH', `/schedules/${id}`, { name: 'renamed' });
    assert.deepEqual(said(await row(id)), expected);
    await tick(1);
    assert.deepEqual(said(await row(id)), expected);
  });

  test('failed, the previous plan flies only with a yes, even with autoLaunch and after an edit', async () => {
    plannerAnswer = () => ({ status: 'failed', error: 'infeasibility' });
    const request = await requested();
    const id = await schedule({ replan: true, autoLaunch: true }, request.planId);
    await tick(-350);
    assert.ok(await until(async () => (await statusOf(id)) === S.AWAITING_CONFIRMATION));
    assert.match((await row(id)).reason, /PREVIOUS/);
    await tick(1);
    await post(`/schedules/${id}/confirm`);
    await call('PATCH', `/schedules/${id}`, { name: 'renamed' });
    await tick(2);
    await tick(20);
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);
    assert.equal(flights.length, 0);
    await missionScheduler.confirm(id, { now: at(30) });
    await tick(40);
    assert.equal(await statusOf(id), S.LAUNCHED);
    assert.equal((await row(id)).planId, request.planId);
  });

  test('a plan that arrives after the row was cancelled or missed is ignored', async () => {
    for (const end of [S.CANCELLED, S.MISSED]) {
      let resolve;
      const answer = new Promise((done) => (resolve = done));
      plannerAnswer = () => answer;
      const request = await requested();
      const id = await schedule({ replan: true }, request.planId);
      const plans = (await missionPlanModel.getAll()).length;
      await tick(-350);
      assert.equal(await statusOf(id), S.PLANNING);
      if (end === S.CANCELLED) await post(`/schedules/${id}/cancel`);
      else await tick(301);
      resolve(planned(uav.name));
      await new Promise((r) => setTimeout(r, 100));
      const current = await row(id);
      assert.deepEqual([current.status, current.planId], [end, request.planId]);
      assert.equal((await missionPlanModel.getAll()).length, plans);
    }
    assert.equal(flights.length, 0);
  });
});

describe('a mission request with a date', () => {
  test('a bad date never flies: nothing is asked of the planner', async () => {
    const missions = await missionCount();
    for (const scheduledAt of [null, '', 'mañana', '2030-02-30T10:00:00Z', '2020-01-01T10:00:00Z', 1893456000000]) {
      const res = await askWithDate(scheduledAt);
      assert.deepEqual([res.status, res.body.code], [400, 'INVALID_SCHEDULE'], String(scheduledAt));
    }
    assert.equal((await askWithDate(undefined, { autoLaunch: true })).status, 400, 'options with no date');
    assert.equal(asked.length, 0);
    assert.equal(await missionCount(), missions);
  });

  test('is planned with an offline device, stored and not launched; ExtApp hears start only at takeoff', async () => {
    await uav.update({ status: DEVICE_STATUS.OFFLINE });
    const missions = await missionCount();
    T0 = new Date(Date.now() + HOUR);
    const { status, body } = await askWithDate(T0.toISOString(), { id: 8123, autoLaunch: true });
    assert.equal(status, 200, JSON.stringify(body));
    const id = body.scheduleId;
    assert.ok(await until(async () => (await statusOf(id)) === S.SCHEDULED));
    assert.ok((await row(id)).planId);
    assert.equal(await missionCount(), missions);
    assert.equal((await missionRequestModel.findAlive(8123))?.id, body.requestId, 'a re-send is a duplicate');
    const again = await askWithDate(T0.toISOString(), { id: 8123 });
    assert.deepEqual(again.body, body);

    await uav.update({ status: DEVICE_STATUS.ONLINE });
    await tick(-200);
    await requestNotices._send(null, 'flush', () => {});
    assert.deepEqual(notices, []);
    await tick(1);
    await requestNotices._send(null, 'flush', () => {});
    assert.equal(await statusOf(id), S.LAUNCHED);
    assert.deepEqual(notices, [['Start', 8123]]);
  });
});

describe('a plan that waits for approval', () => {
  const approval = async () => {
    scheduleSettings.allowAutomatic = false;
    const request = await missionRequestModel.create({ externalId: 9000 + ++n, objective: 4 });
    const outcome = await requestPlanningModel.onPlan(request.id, { tasks: tasksFor(uav.name) });
    assert.equal(outcome.missionId, undefined);
    return outcome.scheduleId;
  };

  test('takes off when it is confirmed, unless the preflight refuses', async () => {
    const id = await approval();
    assert.deepEqual([await statusOf(id), (await row(id)).scheduledAt], [S.AWAITING_CONFIRMATION, null]);
    await missionScheduler.tick(new Date());
    assert.equal(flights.length, 0);

    await uav.update({ status: DEVICE_STATUS.OFFLINE });
    const refused = await post(`/schedules/${id}/confirm`);
    assert.deepEqual([refused.status, refused.body.code], [409, 'PREFLIGHT']);
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);
    await uav.update({ status: DEVICE_STATUS.ONLINE });

    const both = await Promise.all([post(`/schedules/${id}/confirm`), post(`/schedules/${id}/confirm`)]);
    assert.deepEqual(both.map((r) => r.status).sort(), [200, 409]);
    assert.equal(await statusOf(id), S.LAUNCHED);
    assert.equal(flights.length, 1);
  });

  test('is warned about, can be extended, and expires', async () => {
    const id = await approval();
    const { expiresAt } = await row(id);
    const extended = await missionScheduler.extend(id, { now: new Date(Date.now() + 60000) });
    assert.ok(extended.expiresAt > expiresAt);
    await missionScheduler.tick(new Date(extended.expiresAt.getTime() - 60000));
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);
    await missionScheduler.tick(new Date(extended.expiresAt.getTime() + 1));
    assert.equal(await statusOf(id), S.MISSED);
    assert.equal((await post(`/schedules/${id}/confirm`)).status, 409);
    assert.equal(flights.length, 0);
  });

  test('is dropped when its plan is launched by hand', async () => {
    const id = await approval();
    const launched = await post(`/plans/${(await row(id)).planId}/launch`);
    assert.equal(launched.status, 200);
    assert.equal(await statusOf(id), S.CANCELLED);
  });

  test('confirm supports replaceLoaded and ?allowLowBattery=true overrides for approvals', async () => {
    const id = await approval();
    const loaded = (await post(`/plans/${planId}/load`)).body.missionId;
    positions.set(uav.id, { ...here(), attributes: { batteryLevel: 15 } });

    const refused = await post(`/schedules/${id}/confirm`, { planId: (await row(id)).planId });
    assert.equal(refused.status, 409);
    const errorCodes = (body) => body.problems.filter((p) => p.level === 'error').map((p) => p.code).sort();
    assert.deepEqual(errorCodes(refused.body), ['battery', 'loaded']);
    assert.equal(await statusOf(id), S.AWAITING_CONFIRMATION);

    // Body allowLowBattery is ignored; query ?allowLowBattery=true + body replaceLoaded succeeds.
    const stillRefused = await post(`/schedules/${id}/confirm`, {
      planId: (await row(id)).planId,
      replaceLoaded: true,
      allowLowBattery: true,
    });
    assert.equal(stillRefused.status, 409);
    assert.deepEqual(errorCodes(stillRefused.body), ['battery']);

    const confirmed = await post(`/schedules/${id}/confirm?allowLowBattery=true`, {
      planId: (await row(id)).planId,
      replaceLoaded: true,
    });
    assert.equal(confirmed.status, 200, JSON.stringify(confirmed.body));
    assert.equal(confirmed.body.status, S.LAUNCHED);
    assert.equal((await missionModel.getMissionValue(loaded)).status, M.CANCELLED);
    assert.equal((await missionModel.getMissionValue(confirmed.body.missionId)).allowLowBattery, true);
    assert.equal(flights.length, 1);
  });
});

describe('launch now', () => {
  test('takes off, asking before replacing a loaded mission or overriding low battery', async () => {
    const loaded = (await post(`/plans/${planId}/load`)).body.missionId;
    const refused = await post(`/plans/${planId}/launch`);
    assert.deepEqual([refused.status, refused.body.code], [409, 'LOADED_MISSION']);
    assert.equal(flights.length, 0);
    const launched = await post(`/plans/${planId}/launch`, { replaceLoaded: true });
    assert.equal(launched.status, 200);
    assert.equal((await missionModel.getMissionValue(loaded)).status, M.CANCELLED);
    assert.equal(flights.length, 1);
    assert.equal((await post('/plans/999999/launch')).status, 404);

    // Low battery on launch now: refused without query override, succeeds with ?allowLowBattery=true.
    await missionModel.editMission({ id: launched.body.missionId, status: M.COMPLETED });
    positions.set(uav.id, { ...here(), attributes: { batteryLevel: 15 } });
    const lowRefused = await post(`/plans/${planId}/launch`);
    const lowErrors = lowRefused.body.problems.filter((p) => p.level === 'error').map((p) => p.code);
    assert.deepEqual([lowRefused.status, lowErrors], [409, ['battery']]);
    const forced = await post(`/plans/${planId}/launch?allowLowBattery=true`);
    assert.equal(forced.status, 200, JSON.stringify(forced.body));
    assert.equal((await missionModel.getMissionValue(forced.body.missionId)).allowLowBattery, true);
  });

  test('not with scheduling options and no date, nor with a body that is not JSON', async () => {
    assert.equal((await post(`/plans/${planId}/launch`, { toleranceS: 60 })).status, 400);
    const res = await fetch(`${base}/plans/${planId}/launch`, {
      method: 'POST',
      headers: { 'Content-Type': 'text/plain' },
      body: JSON.stringify({ scheduledAt: new Date(Date.now() + HOUR).toISOString() }),
    });
    assert.equal(res.status, 400);
    assert.equal(flights.length, 0);
  });
});

describe('cancelling a running mission', () => {
  const blocked = async () => {
    const tasks = [...tasksFor(uav.name), { task_id: 'T2', device: uav.name, depends_on: ['T1'], params: {}, wp }];
    const plan = (await missionPlanModel.create({ tasks })).id;
    const { missionId } = (await post(`/plans/${plan}/launch`)).body;
    const [first] = await missionModel.getTasks({ missionId });
    return { missionId, first };
  };

  test('with something in flight it is refused; with only tasks that wait, they are skipped', async () => {
    const { missionId, first } = await blocked();
    inFlight = [{ taskId: first.id, missionId, deviceId: uav.id }];
    assert.equal((await post(`/${missionId}/cancel`)).status, 409);

    inFlight = [];
    await missionModel.editTask({ id: first.id, status: T.ERROR });
    // As after a device event (no dispatcher here): the dependent stays in init and the mission running.
    const res = await post(`/${missionId}/cancel`);
    assert.equal(res.status, 200, JSON.stringify(res.body));
    assert.equal(res.body.status, M.CANCELLED);
    const statuses = (await missionModel.getTasks({ missionId })).map((t) => t.status);
    assert.deepEqual(statuses, [T.ERROR, T.SKIPPED]);
  });
});
