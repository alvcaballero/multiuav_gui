import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  canReplaceEditor,
  commandBlock,
  EDITED_PLAN,
  expiryOf,
  hasUnsavedWork,
  OTHER_PLAN,
  planBlock,
} from '../../../client/src/common/util/commandRule.js';

// The "plan on screen" rule: what stands between a button and a vehicle flying a route nobody is looking at. The
// client has no test runner, so it lives in a pure module and is checked here.

const route = [{ task_id: 'T1' }];
const stored = { savedPlan: { id: 7, route }, route };
const edited = { savedPlan: { id: 7, route }, route: [...route] };
const fromFile = { savedPlan: null, route };
const empty = { savedPlan: null, route: [] };

const mission = { id: 3, planId: 7, status: 'init', tasks: { 1: { status: 'loaded' } }, expiresAt: null };

describe('client commandRule: planBlock', () => {
  test('only the stored plan on screen, not edited, passes', () => {
    assert.equal(planBlock(7, stored), null);
    assert.equal(planBlock(8, stored), OTHER_PLAN);
    assert.equal(planBlock(7, edited), EDITED_PLAN);
    assert.equal(planBlock(8, edited), OTHER_PLAN);
    assert.equal(planBlock(7, fromFile), OTHER_PLAN);
    assert.equal(planBlock(7, empty), OTHER_PLAN);
  });

  test('a mission without a plan id never passes, not even over an unsaved plan', () => {
    assert.equal(planBlock(null, fromFile), OTHER_PLAN);
    assert.equal(planBlock(undefined, empty), OTHER_PLAN);
  });
});

describe('client commandRule: commandBlock', () => {
  const block = (over = {}, args = {}) =>
    commandBlock({ mission: { ...mission, ...over }, editor: stored, ...args });

  test('a waiting mission with its plan on screen can be commanded', () => {
    assert.equal(block(), null);
    assert.equal(block({}, { expectedMissionId: 3 }), null);
  });

  test('not without a selection, another status, or nothing loaded', () => {
    assert.match(commandBlock({ mission: undefined, editor: stored }), /No mission selected/);
    assert.match(block({ status: 'running' }), /not waiting/);
    assert.match(block({ tasks: {} }), /No task/);
    assert.match(block({ tasks: { 1: { status: 'init' } } }), /No task/);
  });

  test('not once it expired', () => {
    const expiresAt = '2026-01-01T10:00:00.000Z';
    const at = Date.parse(expiresAt);
    assert.equal(block({ expiresAt }, { now: at - 1 }), null);
    assert.match(block({ expiresAt }, { now: at }), /expired/);
  });

  test('not when the plan on screen is another, or was edited', () => {
    assert.equal(block({ planId: 9 }), OTHER_PLAN);
    assert.equal(commandBlock({ mission, editor: edited }), EDITED_PLAN);
  });

  test('not a mission other than the one the confirmation was opened for', () => {
    assert.match(block({}, { expectedMissionId: 4 }), /changed/);
    assert.match(block({}, { expectedMissionId: null }), /changed/);
  });
});

describe('client commandRule: what may replace the editor', () => {
  test('there is something to lose only in a plan that is stored nowhere', () => {
    assert.equal(hasUnsavedWork(empty), false);
    assert.equal(hasUnsavedWork(stored), false);
    assert.equal(hasUnsavedWork(edited), true);
    assert.equal(hasUnsavedWork(fromFile), true);
  });

  test('a pushed plan replaces an empty editor or a stored plan', () => {
    for (const editor of [empty, stored]) {
      assert.equal(canReplaceEditor({ editor, items: {}, selectedMissionId: null }), true);
    }
    assert.equal(canReplaceEditor({ editor: edited, items: {}, selectedMissionId: null }), false);
  });

  test('not while the selected mission waits for its command, or has not arrived yet', () => {
    const items = { 3: mission, 4: { ...mission, id: 4, status: 'running' } };
    assert.equal(canReplaceEditor({ editor: stored, items, selectedMissionId: 3 }), false);
    assert.equal(canReplaceEditor({ editor: stored, items, selectedMissionId: 5 }), false);
    assert.equal(canReplaceEditor({ editor: stored, items, selectedMissionId: 4 }), true);
  });
});

describe('client commandRule: expiryOf', () => {
  const now = Date.parse('2026-01-01T10:00:00.000Z');
  const inMs = (ms) => new Date(now + ms).toISOString();

  test('a mission that never expires has nothing to say', () => {
    assert.equal(expiryOf(null, now), null);
  });

  test('"Extend" shows in the last 5 minutes', () => {
    assert.equal(expiryOf(inMs(5 * 60000 + 1), now).canExtend, false);
    assert.equal(expiryOf(inMs(5 * 60000), now).canExtend, true);
    assert.deepEqual(
      { ...expiryOf(inMs(90000), now), at: 0 },
      { at: 0, minutesLeft: 2, expired: false, canExtend: true },
    );
    assert.equal(expiryOf(inMs(0), now).expired, true);
  });
});
