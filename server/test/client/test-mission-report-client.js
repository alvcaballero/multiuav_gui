import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  formatElapsed,
  measuresOf,
  taskEvents,
  taskFlew,
  taskWindow,
} from '../../../client/src/pages/reports/missionDetailReport/reportFormat.js';

const mission = { initTime: '2026-12-30T16:59:05.369Z', endTime: '2026-12-30T17:02:58.176Z' };

test('the time between two dates, as text', () => {
  const from = '2026-12-30T16:00:00Z';
  assert.equal(formatElapsed(from, '2026-12-30T16:00:42Z'), '42 s');
  assert.equal(formatElapsed(from, '2026-12-30T16:03:20Z'), '3 min 20 s');
  assert.equal(formatElapsed(from, '2026-12-30T17:04:00Z'), '1 h 4 min');
  assert.equal(formatElapsed(from, null), null);
  assert.equal(formatElapsed(from, '2026-12-30T15:00:00Z'), null);
});

test('a result without measures measures nothing', () => {
  assert.deepEqual(measuresOf({}), []);
  assert.deepEqual(measuresOf(null), []);
  assert.deepEqual(measuresOf({ measures: [{ name: 'CO', value: 3 }] }), [{ name: 'CO', value: 3 }]);
});

test('a task the server closed without an end lasts until the end of its mission, not until now', () => {
  const task = { initTime: mission.initTime, endTime: null };
  assert.equal(taskWindow(task, mission).end, Date.parse(mission.endTime));
  const now = Date.now();
  const started = { initTime: new Date(now - 7200_000).toISOString(), endTime: null };
  const running = taskWindow(started, { status: 'running', endTime: null }).end;
  assert.ok(Math.abs(running - now) < 1000);
});

test('a mission that is over without a date is an hour long, not everything flown since', () => {
  const start = Date.now() - 86_400_000;
  const task = { initTime: new Date(start).toISOString(), endTime: null };
  assert.equal(taskWindow(task, { status: 'error', endTime: null }).end, start + 3600_000);
});

test('an event of a flight is not listed again in a task that never flew', () => {
  const tasks = [
    { deviceId: 1, status: 'end', initTime: '2026-12-30T16:59:17Z', endTime: '2026-12-30T17:00:12Z' },
    { deviceId: 1, status: 'cancelled', initTime: '2026-12-30T16:59:05.391Z', endTime: null },
  ];
  const events = [
    { id: 'waiting', deviceId: 1, eventTime: '2026-12-30T17:01:00Z' },
    { id: 'other drone', deviceId: 2, eventTime: '2026-12-30T17:00:00Z' },
    { id: 'flight', deviceId: 1, eventTime: '2026-12-30T17:00:00Z' },
    { id: 'loaded', deviceId: 1, eventTime: '2026-12-30T16:59:06Z' },
  ];
  const ids = (task) => taskEvents(events, task, tasks, mission).map((event) => event.id);
  assert.deepEqual(ids(tasks[0]), ['flight']);
  assert.deepEqual(ids(tasks[1]), ['loaded', 'waiting']);
});

test('a task stopped before its command did not fly', () => {
  const created = '2026-12-30T16:59:05.391Z';
  const commanded = '2026-12-30T16:59:17.082Z';
  assert.equal(taskFlew({ status: 'cancelled', initTime: created, endTime: null }, mission), false);
  assert.equal(taskFlew({ status: 'skipped', initTime: created, endTime: null }, mission), false);
  assert.equal(taskFlew({ status: 'error', initTime: commanded, endTime: null }, mission), true);
  assert.equal(taskFlew({ status: 'end', initTime: commanded, endTime: mission.endTime }, mission), true);
});
