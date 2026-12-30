import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  cancelMission,
  commandMission,
  confirmSchedule,
  launchPlanNow,
  loadPlanOnDevices,
  overridablePreflightOf,
  patchSchedule,
  requestScheduledMission,
  schedulePlan,
  withPreflightOverrides,
} from '../../../client/src/common/util/missionApi.js';

// The "Load plan" sequence against a fake server: what is stored, what is loaded, and what is asked first.

const route = [{ task_id: 'T1', uav: 'uav_1', attributes: {}, wp: [{ pos: [37.4, -6.0, 20] }] }];
const newPlan = { name: 'towers', route, savedPlan: null };

const loaded = { missionId: 3, planId: 11, results: [], warnings: [] };

// Answers in order; keeps what was asked.
const fakeFetch = (...answers) => {
  const calls = [];
  const fetchFn = async (url, options) => {
    calls.push({ url, body: options.body === undefined ? undefined : JSON.parse(options.body) });
    const [status, body] = answers.shift();
    return { ok: status < 300, status, text: async () => JSON.stringify(body) };
  };
  return { calls, fetchFn };
};

const refusal = (code, problems) => [409, { error: 'no', code, problems }];

const run = (fetchFn, over = {}) => {
  const stored = [];
  const asked = [];
  const promise = loadPlanOnDevices({
    mission: newPlan,
    onStored: (id) => stored.push(id),
    confirmReplace: async (problems) => {
      asked.push(problems);
      return true;
    },
    fetchFn,
    ...over,
  });
  return { promise, stored, asked };
};

describe('client missionApi: loadPlanOnDevices', () => {
  test('a new plan is stored, then loaded by its id', async () => {
    const { calls, fetchFn } = fakeFetch([201, { id: 11 }], [200, loaded]);
    const { promise, stored } = run(fetchFn);
    assert.deepEqual(await promise, loaded);
    assert.deepEqual(stored, [11]);
    assert.equal(calls[0].url, '/api/missions/plans');
    assert.equal(calls[0].body.name, 'towers');
    assert.equal(calls[0].body.missionData.tasks[0].device, 'uav_1');
    assert.equal(calls[1].url, '/api/missions/plans/11/load');
    assert.deepEqual(calls[1].body, {});
  });

  test('a stored plan nobody edited is not stored again; the battery confirmation goes in the query', async () => {
    const { calls, fetchFn } = fakeFetch([200, loaded]);
    const { promise, stored } = run(fetchFn, {
      mission: { ...newPlan, savedPlan: { id: 11, route } },
      allowLowBattery: true,
    });
    await promise;
    assert.deepEqual(stored, []);
    assert.equal(calls.length, 1);
    assert.equal(calls[0].url, '/api/missions/plans/11/load?allowLowBattery=true');
  });

  test('LOADED_MISSION: asks, and repeats with replaceLoaded without storing twice', async () => {
    const problems = [{ code: 'loaded', device: 'uav_1', missionId: 2, message: 'x' }];
    const { calls, fetchFn } = fakeFetch([201, { id: 11 }], refusal('LOADED_MISSION', problems), [200, loaded]);
    const { promise, stored, asked } = run(fetchFn);
    assert.deepEqual(await promise, loaded);
    assert.deepEqual(asked, [problems]);
    assert.deepEqual(stored, [11]);
    assert.equal(calls.filter((c) => c.url === '/api/missions/plans').length, 1);
    assert.deepEqual(calls[2].body, { replaceLoaded: true });
  });

  test('"no" to cancelling the loaded mission loads nothing', async () => {
    const { calls, fetchFn } = fakeFetch([201, { id: 11 }], refusal('LOADED_MISSION', []));
    const { promise } = run(fetchFn, { confirmReplace: async () => false });
    assert.equal(await promise, null);
    assert.equal(calls.length, 2);
  });

  test('PREFLIGHT throws with its problems and asks nothing; the plan stays stored', async () => {
    const problems = [{ code: 'offline', message: 'uav_1 sin conexión' }];
    const { fetchFn } = fakeFetch([201, { id: 11 }], refusal('PREFLIGHT', problems));
    const { promise, stored, asked } = run(fetchFn);
    await assert.rejects(promise, (error) => {
      assert.equal(error.code, 'PREFLIGHT');
      assert.deepEqual(error.problems, problems);
      return true;
    });
    assert.deepEqual(stored, [11]);
    assert.deepEqual(asked, []);
  });

  test('a plan that cannot be stored is not loaded', async () => {
    const { calls, fetchFn } = fakeFetch([400, { error: 'grafo inválido' }]);
    const { promise, stored } = run(fetchFn);
    await assert.rejects(promise, /grafo inválido/);
    assert.deepEqual(stored, []);
    assert.equal(calls.length, 1);
  });
});

// For the server the presence of `scheduledAt` is what tells "later" from "now".
describe('client missionApi: launch and schedules', () => {
  const ok = [200, { ok: true }];

  test('launch now sends no date; scheduling without one sends NOTHING', async () => {
    const { calls, fetchFn } = fakeFetch(ok);
    await launchPlanNow(11, fetchFn);
    assert.deepEqual(calls, [{ url: '/api/missions/plans/11/launch', body: {} }]);
    for (const body of [{}, { scheduledAt: undefined }, { scheduledAt: '' }, { scheduledAt: null }, undefined]) {
      await assert.rejects(schedulePlan(11, body, fetchFn), /nothing was sent/);
      await assert.rejects(requestScheduledMission(body, fetchFn), /nothing was sent/);
    }
    assert.equal(calls.length, 1);
  });

  test('a date goes as it is; a schedule is patched and confirmed by id', async () => {
    const { calls, fetchFn } = fakeFetch(ok, ok, ok, ok);
    const when = { scheduledAt: '2027-01-20T09:00:00+01:00', toleranceS: 300, autoLaunch: false };
    await schedulePlan(11, when, fetchFn);
    await requestScheduledMission({ ...when, requestedBy: 'operator' }, fetchFn);
    await patchSchedule(4, when, fetchFn);
    await confirmSchedule(4, 11, fetchFn);
    assert.deepEqual(
      calls.map((c) => c.url),
      [
        '/api/missions/plans/11/launch',
        '/api/missions/requests',
        '/api/missions/schedules/4',
        '/api/missions/schedules/4/confirm',
      ]
    );
    assert.deepEqual(calls[0].body, when);
    assert.deepEqual(calls[3].body, { planId: 11 }, 'the confirmation names the plan it is for');
  });

  test('launchPlanNow and confirmSchedule pass replaceLoaded in body and allowLowBattery in query', async () => {
    const { calls, fetchFn } = fakeFetch(ok, ok);
    await launchPlanNow(11, { replaceLoaded: true, allowLowBattery: true }, fetchFn);
    await confirmSchedule(4, 11, { replaceLoaded: true, allowLowBattery: true }, fetchFn);
    assert.deepEqual(calls, [
      { url: '/api/missions/plans/11/launch?allowLowBattery=true', body: { replaceLoaded: true } },
      { url: '/api/missions/schedules/4/confirm?allowLowBattery=true', body: { planId: 11, replaceLoaded: true } },
    ]);
  });

  test('withPreflightOverrides asks and retries when only loaded/battery block; rethrows other errors', async () => {
    const both = [
      { level: 'error', code: 'loaded', device: 'uav_1', missionId: 2, message: 'loaded' },
      { level: 'error', code: 'battery', device: 'uav_1', task: 'T1', message: 'low' },
      { level: 'warning', code: 'position_unknown', device: 'uav_1', message: 'warn' },
    ];
    assert.deepEqual(overridablePreflightOf(both), { loaded: [both[0]], battery: [both[1]] });
    assert.equal(overridablePreflightOf([...both, { level: 'error', code: 'offline', message: 'off' }]), null);

    const { calls, fetchFn } = fakeFetch(refusal('PREFLIGHT', both), [200, loaded]);
    const asked = [];
    const res = await withPreflightOverrides((opts) => launchPlanNow(11, opts, fetchFn), {
      confirmReplace: async () => {
        asked.push('replace');
        return true;
      },
      confirmLowBattery: async () => {
        asked.push('battery');
        return true;
      },
    });
    assert.deepEqual(res, loaded);
    assert.deepEqual(asked, ['replace', 'battery']);
    assert.equal(calls[1].url, '/api/missions/plans/11/launch?allowLowBattery=true');
    assert.deepEqual(calls[1].body, { replaceLoaded: true });

    // Declining either dialog cancels without retrying
    const declined = fakeFetch(refusal('PREFLIGHT', both));
    const cancelled = await withPreflightOverrides((opts) => launchPlanNow(11, opts, declined.fetchFn), {
      confirmReplace: async () => true,
      confirmLowBattery: async () => false,
    });
    assert.equal(cancelled, null);
    assert.equal(declined.calls.length, 1);

    // Non-overridable error rethrows without prompting
    const blocked = fakeFetch(refusal('PREFLIGHT', [{ level: 'error', code: 'offline', message: 'offline' }]));
    await assert.rejects(
      withPreflightOverrides((opts) => launchPlanNow(11, opts, blocked.fetchFn), {
        confirmReplace: async () => assert.fail('must not ask'),
        confirmLowBattery: async () => assert.fail('must not ask'),
      }),
      (err) => err.code === 'PREFLIGHT',
    );
  });
});

describe('client missionApi: calls on a mission', () => {
  test('command and cancel go by the mission id', async () => {
    const { calls, fetchFn } = fakeFetch([200, { missionId: 3, results: [] }], [409, { error: 'ya vuela', code: 'NOT_WAITING' }]);
    await commandMission(3, fetchFn);
    await assert.rejects(cancelMission(3, fetchFn), /ya vuela/);
    assert.deepEqual(
      calls.map((c) => c.url),
      ['/api/missions/3/command', '/api/missions/3/cancel'],
    );
  });
});
