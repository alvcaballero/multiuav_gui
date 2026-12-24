import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import { EDITED_PLAN, OTHER_PLAN } from '../../../client/src/common/util/commandRule.js';
import {
  confirmBlock,
  confirmSnapshot,
  groupSchedules,
  localFields,
  planVehicles,
  scheduleActions,
  scheduleBody,
  scheduleStatusText,
  screenPlanBlock,
  zonedDateTime,
} from '../../../client/src/common/util/scheduleRules.js';

// The agenda as the client reads it, in a zone with DST (Node reads TZ again when it is set).
process.env.TZ = 'Europe/Madrid';

const now = Date.parse('2027-01-15T10:00:00Z');
const row = (over = {}) => ({
  id: 1,
  name: 'towers',
  planId: 7,
  requestId: null,
  scheduledAt: '2027-01-16T09:00:00+01:00',
  toleranceS: 300,
  autoLaunch: false,
  status: 'scheduled',
  expiresAt: null,
  createdAt: '2027-01-15T08:00:00Z',
  ...over,
});
const route = [{ task_id: 'T1' }];
const stored = { savedPlan: { id: 7, route }, route };

describe('client scheduleRules: the date the operator types', () => {
  const at = Date.parse('2026-01-01T00:00:00Z');

  test('carries the offset of that day, summer and winter', () => {
    assert.equal(zonedDateTime('2027-01-20', '09:30', at).iso, '2027-01-20T09:30:00+01:00');
    assert.equal(zonedDateTime('2027-07-20', '09:30', at).iso, '2027-07-20T09:30:00+02:00');
  });

  test('refuses the hour the clocks skip', () => {
    assert.match(zonedDateTime('2027-03-28', '02:30', at).error, /does not exist/);
    assert.equal(zonedDateTime('2027-03-28', '03:00', at).iso, '2027-03-28T03:00:00+02:00');
    assert.equal(zonedDateTime('2027-03-28', '01:59', at).iso, '2027-03-28T01:59:00+01:00');
  });

  test('takes the first of an hour that happens twice, and says so', () => {
    const twice = zonedDateTime('2027-10-31', '02:30', at);
    assert.equal(twice.iso, '2027-10-31T02:30:00+02:00');
    assert.equal(twice.repeated, true);
    assert.equal(zonedDateTime('2027-10-31', '03:30', at).repeated, false);
  });

  test('refuses the past, an empty field and an impossible date', () => {
    assert.match(zonedDateTime('2027-01-15', '10:00', now).error, /past/);
    assert.match(zonedDateTime('2027-01-15', '11:00', now).error, /past/); // 11:00 in Madrid IS now
    assert.equal(zonedDateTime('2027-01-15', '11:01', now).error, undefined);
    assert.match(zonedDateTime('', '10:00', now).error, /Enter/);
    assert.match(zonedDateTime('2027-01-20', '', now).error, /Enter/);
    assert.match(zonedDateTime('2027-02-31', '10:00', now).error, /does not exist/);
  });

  test('round trips with the input fields', () => {
    assert.deepEqual(localFields('2027-07-20T07:30:00Z'), { date: '2027-07-20', time: '09:30' });
  });

  test('the body is in seconds; replan only when it was offered', () => {
    const form = { date: '2027-01-20', time: '09:00', toleranceMin: '5', autoLaunch: false };
    assert.deepEqual(scheduleBody(form, now).body, {
      scheduledAt: '2027-01-20T09:00:00+01:00',
      toleranceS: 300,
      autoLaunch: false,
    });
    assert.equal(scheduleBody({ ...form, replan: true }, now).body.replan, true);
    for (const toleranceMin of ['', '0', '-1', '1.5']) {
      assert.match(scheduleBody({ ...form, toleranceMin }, now).error, /tolerance/);
    }
    assert.equal(scheduleBody({ ...form, date: '2026-01-20' }, now).body, undefined);
  });
});

describe('client scheduleRules: what a row allows', () => {
  const allowed = (over) =>
    Object.entries(scheduleActions(row(over), now))
      .filter(([, yes]) => yes)
      .map(([name]) => name);

  test('by status', () => {
    assert.deepEqual(allowed(), ['confirm', 'edit', 'cancel']);
    assert.deepEqual(allowed({ status: 'awaiting_confirmation' }), ['confirm', 'edit', 'cancel']);
    assert.deepEqual(allowed({ status: 'confirmed' }), ['edit', 'cancel']);
    assert.deepEqual(allowed({ status: 'planning', planId: null }), ['cancel']);
    for (const status of ['launching', 'launched', 'missed', 'cancelled', 'error']) {
      assert.deepEqual(allowed({ status }), []);
    }
  });

  test('replan only with a request; an approval is extended, not edited', () => {
    assert.ok(allowed({ requestId: 4 }).includes('replan'));
    const approval = { scheduledAt: null, status: 'awaiting_confirmation', expiresAt: '2027-01-15T10:10:00Z' };
    assert.deepEqual(allowed(approval), ['confirm', 'cancel', 'extend']);
    assert.ok(!allowed({ ...approval, expiresAt: '2027-01-15T09:00:00Z' }).includes('confirm'));
  });

  test('a status the client does not know is shown as it came', () => {
    assert.equal(scheduleStatusText('missed'), 'Missed');
    assert.equal(scheduleStatusText('paused'), 'paused');
  });
});

describe('client scheduleRules: confirmBlock', () => {
  const expected = confirmSnapshot(row());
  const block = (over = {}, editor = stored) => confirmBlock({ row: row(over), editor, expected, now });

  test('only with its plan on screen, not edited', () => {
    assert.equal(block(), null);
    assert.equal(block({}, { savedPlan: null, route }), OTHER_PLAN);
    assert.equal(block({}, { ...stored, route: [...route] }), EDITED_PLAN);
  });

  test('not a row that changed while the card was open', () => {
    assert.match(block({ planId: 8 }), /changed/);
    assert.match(block({ scheduledAt: '2027-01-15T12:00:00Z' }), /changed/);
    assert.match(block({ autoLaunch: true }), /changed/);
  });

  test('not a row that is gone or cannot be confirmed', () => {
    assert.match(confirmBlock({ row: undefined, editor: stored }), /no longer/);
    assert.match(block({ status: 'launched' }), /cannot/);
  });
});

describe('client scheduleRules: the plan on screen', () => {
  test('launch needs a plan, and the one that was confirmed', () => {
    assert.match(screenPlanBlock({ route: [] }), /No plan/);
    assert.equal(screenPlanBlock({ route }, route), null);
    assert.match(screenPlanBlock({ route: [...route] }, route), /changed/);
  });

  test('its vehicles, from a task graph or legacy routes', () => {
    assert.deepEqual(planVehicles({ tasks: [{ device: 'a' }, { device: 'a' }, { device: 'b' }] }), ['a', 'b']);
    assert.deepEqual(planVehicles({ route: [{ uav: 'c' }] }), ['c']);
    assert.deepEqual(planVehicles(undefined), []);
  });
});

describe('client scheduleRules: groupSchedules', () => {
  test('open approvals first, the rest by LOCAL day in time order', () => {
    const rows = [
      row({ id: 1, scheduledAt: '2027-01-17T09:00:00+01:00' }),
      row({ id: 2, scheduledAt: '2027-01-15T23:30:00Z' }), // already the 16th in Madrid
      row({ id: 3, scheduledAt: null, status: 'awaiting_confirmation', expiresAt: '2027-01-15T12:00:00Z' }),
      row({ id: 4, scheduledAt: null, status: 'awaiting_confirmation', expiresAt: '2027-01-15T11:00:00Z' }),
      row({ id: 5, scheduledAt: null, status: 'missed' }),
      row({ id: 6, scheduledAt: '2027-01-16T08:00:00+01:00' }),
    ];
    const { approvals, days } = groupSchedules(rows);
    assert.deepEqual(
      approvals.map((r) => r.id),
      [4, 3]
    );
    assert.deepEqual(
      days.map((d) => [d.day, d.rows.map((r) => r.id)]),
      [
        ['2027-01-15', [5]],
        ['2027-01-16', [2, 6]],
        ['2027-01-17', [1]],
      ]
    );
  });
});
