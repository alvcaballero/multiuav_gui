import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  applyIncidentEvent,
  busyElsewhere,
  canAskRelief,
  coverageText,
  incidentText,
  isAirborne,
  localExpiry,
  manoeuvreText,
  mergeDecisions,
  missionActions,
  needsConfirmation,
  openIncidents,
  readingText,
  resultStyle,
  resultText,
  seedIncidents,
  taskActions,
  upsertDecision,
} from '../../../client/src/common/util/supervisionRules.js';
import { controlOrder } from '../../../client/src/common/util/missionApi.js';

const task = (over = {}) => ({ id: 1, deviceId: 10, status: 'running', controlState: null, ...over });
const mission = (over = {}, tasks = [task()]) => ({
  id: 5,
  status: 'running',
  controlState: null,
  tasks: Object.fromEntries(tasks.map((t) => [t.id, t])),
  ...over,
});
const none = { pause: false, resume: false, abort: false };

describe('task orders', () => {
  test('a flying task can be paused and aborted, not resumed', () => {
    assert.deepEqual(taskActions(task(), mission()), { pause: true, resume: false, abort: true });
  });

  test('paused offers resume; an unconfirmed pause can also be ordered again', () => {
    assert.deepEqual(taskActions(task({ controlState: 'paused' }), mission()), {
      pause: false,
      resume: true,
      abort: true,
    });
    assert.deepEqual(taskActions(task({ controlState: 'pausing' }), mission()), {
      pause: true,
      resume: true,
      abort: true,
    });
  });

  test('while aborting only abort is left', () => {
    const only = { ...none, abort: true };
    assert.deepEqual(taskActions(task({ controlState: 'aborting' }), mission()), only);
    assert.deepEqual(taskActions(task(), mission({ controlState: 'aborting' })), only);
  });

  test('a mission not commanded has its Cancel instead', () => {
    assert.deepEqual(taskActions(task({ status: 'loaded' }), mission({ status: 'init' })), none);
  });

  test('a task held before takeoff by a pause can be released', () => {
    const held = task({ status: 'init', controlState: 'paused' });
    assert.deepEqual(taskActions(held, mission()), { ...none, resume: true });
    assert.deepEqual(taskActions(task({ status: 'init' }), mission()), none);
  });

  test('a closed task keeps abort only with its own vehicle in the air', () => {
    const closed = task({ status: 'error' });
    const over = mission({ status: 'finish_errors' }, [closed]);
    assert.equal(taskActions(closed, over, { airborne: true }).abort, true);
    assert.equal(taskActions(closed, over, { airborne: false }).abort, false);
    assert.equal(taskActions(closed, over, { airborne: true, busy: true }).abort, false);
    assert.equal(taskActions(task({ status: 'skipped' }), over, { airborne: true }).abort, false);
  });

  test('airborne and busy', () => {
    assert.equal(isAirborne({ armState: 'ARMED' }), true);
    assert.equal(isAirborne({ flightPhase: 'IN_AIR' }), true);
    assert.equal(isAirborne({ armState: 'UNKNOWN', flightPhase: 'UNKNOWN' }), false);
    assert.equal(isAirborne(undefined), false);
    const items = { 5: mission({}, [task(), task({ id: 2, status: 'error' })]) };
    assert.equal(busyElsewhere(items, 10, 2), true);
    assert.equal(busyElsewhere(items, 10, 1), false);
  });
});

describe('mission orders', () => {
  const two = [task({ controlState: 'paused' }), task({ id: 2, deviceId: 11, controlState: 'paused' })];

  test('a paused mission offers resume and abort', () => {
    const actions = missionActions(mission({ controlState: 'paused' }, two));
    assert.deepEqual([actions.pause, actions.resume, actions.abort], [false, true, true]);
    assert.equal(actions.resumes.length, 2);
  });

  test('a closed mission keeps abort only with something in the air', () => {
    const over = mission({ status: 'finish' });
    assert.equal(missionActions(over).abort, false);
    assert.equal(missionActions(over, { airborneDeviceIds: [10] }).abort, true);
    assert.equal(missionActions(mission({ status: 'init' })).abort, false);
  });

  test('what asks first', () => {
    assert.equal(needsConfirmation('pause', 'mission', two), false);
    assert.equal(needsConfirmation('abort', 'task'), true);
    assert.equal(needsConfirmation('resume', 'task', two), false);
    assert.equal(needsConfirmation('resume', 'mission', two), true);
    assert.equal(needsConfirmation('resume', 'mission', [two[0]]), false);
  });

  test('relief is offered for a failed or aborted task', () => {
    assert.equal(canAskRelief(task({ status: 'error' }), mission()), true);
    assert.equal(canAskRelief(task({ status: 'cancelled' }), mission()), true);
    assert.equal(canAskRelief(task(), mission()), false);
    assert.equal(canAskRelief(task({ status: 'cancelled' }), mission({ status: 'init' })), false);
  });

  test('the order goes to the task or the mission route', async () => {
    const urls = [];
    const fetchFn = async (url) => {
      urls.push(url);
      return { ok: true, text: async () => '{}' };
    };
    await controlOrder('task', 3, 'abort', fetchFn);
    await controlOrder('mission', 4, 'pause', fetchFn);
    assert.deepEqual(urls, ['/api/missions/tasks/3/abort', '/api/missions/4/pause']);
  });
});

describe('order results', () => {
  test('only confirmed reads as success', () => {
    assert.equal(resultStyle('confirmed').severity, 'success');
    for (const result of ['unconfirmed', 'refused', 'unsupported', undefined, 'other']) {
      assert.notEqual(resultStyle(result).severity, 'success', String(result));
    }
    assert.match(resultText({ result: 'unconfirmed', message: 'no telemetry' }), /^NOT confirmed/);
  });

  test('says what cannot be resumed', () => {
    assert.match(resultText({ result: 'confirmed', resumable: false }), /cannot be resumed/);
  });
});

describe('incidents', () => {
  const event = (state, over = {}) => ({
    missionId: 5,
    attributes: {
      action: 'MissionIncident',
      code: 'OBSTACLE_BLOCKED',
      state,
      severity: 'warning',
      taskId: 1,
      message: 'Stopped by an obstacle',
      ...over,
    },
  });

  test('raised opens, cleared closes, other events are ignored', () => {
    let map = applyIncidentEvent({}, event('raised'), 100);
    assert.equal(openIncidents(map, { taskId: 1 }).length, 1);
    assert.equal(applyIncidentEvent(map, { attributes: { action: 'Failsafe' } }, 101), map);
    map = applyIncidentEvent(map, event('cleared'), 110);
    assert.equal(openIncidents(map, { taskId: 1 }).length, 0);
  });

  test('a seed replaces older news and keeps newer', () => {
    const cleared = applyIncidentEvent({}, event('cleared'), 200);
    const open = [{ taskId: 1, code: 'OBSTACLE_BLOCKED', severity: 'warning' }];
    assert.equal(openIncidents(seedIncidents(cleared, 5, open, 150, 210), { missionId: 5 }).length, 0);
    const old = applyIncidentEvent({}, event('raised'), 100);
    assert.equal(openIncidents(seedIncidents(old, 5, [], 150, 210), { missionId: 5 }).length, 0);
    const seeded = openIncidents(seedIncidents({}, 5, open, 150, 210), { missionId: 5 });
    assert.equal(incidentText(seeded[0]), 'Warning: Stopped by an obstacle');
  });

  test('the critical ones come first', () => {
    let map = applyIncidentEvent({}, event('raised'), 1);
    map = applyIncidentEvent(map, event('raised', { code: 'FAILSAFE', severity: 'critical' }), 2);
    assert.equal(openIncidents(map, { taskId: 1 })[0].code, 'FAILSAFE');
  });
});

describe('failure decisions', () => {
  const row = (over = {}) => ({ id: 1, taskId: 3, status: 'pending', ...over });

  test('a resolved one does not turn pending again', () => {
    const resolved = upsertDecision({}, row({ status: 'resolved' }), 1);
    assert.equal(upsertDecision(resolved, row(), 2)[1].status, 'resolved');
  });

  test('a reload drops the ones resolved while away and keeps the ones that came meanwhile', () => {
    let map = upsertDecision({}, row(), 100);
    map = upsertDecision(map, row({ id: 2, taskId: 4 }), 300);
    const merged = mergeDecisions(map, [row({ id: 3, taskId: 5 })], 200, 400);
    assert.deepEqual(Object.keys(merged), ['2', '3']);
  });
});

describe('obstacle readings and coverage', () => {
  test('no data is not free', () => {
    assert.equal(readingText({ distanceM: null, ageMs: null }), 'no data');
    assert.equal(readingText({ distanceM: 100, ageMs: 500 }), 'nothing in range (0.5 s ago)');
    assert.equal(readingText({ distanceM: 2.34, ageMs: 1200 }), '2.3 m (1.2 s ago)');
  });

  test('the proposal expires on the browser clock', () => {
    const context = { at: '2027-01-01T00:00:00.000Z', expiresAt: '2027-01-01T00:00:30.000Z' };
    assert.equal(localExpiry(context, 1000), new Date(31000).toISOString());
  });

  test('manoeuvre names carry the distance', () => {
    assert.equal(
      manoeuvreText({ type: 'sidestep_left', moveRelative: { dx: 0, dy: -3, dz: 0 } }),
      'Step to the left 3 m'
    );
    assert.equal(manoeuvreText({ type: 'wait', moveRelative: null }), 'Wait');
  });

  test('coverage keeps each state apart', () => {
    const line = coverageText({ waypoints: { captured: 1, visited: 2, pending: 3, unknown: 4 } });
    assert.match(line, /1 captured · 2 visited, no capture proof · 3 pending · 4 unknown/);
    assert.equal(coverageText(null), null);
  });
});
