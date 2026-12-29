import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { problemWhere, loadWarningsToShow, groupProblems } from '../../../client/src/common/util/missionProblems.js';
import { formatProblem, batteryProblems } from '../../models/mission/missionValidator.js';

// What the operator is told after a load. The client has no test runner, so the rule lives in a pure module and is
// checked here against the REAL problems the server's validator produces.

describe('problemWhere', () => {
  it('says the same as the server does, with the waypoint counted from 1', () => {
    const problem = { task: 'T1', wp: 2, field: 'action.gimbal', message: 'not offered' };
    assert.equal(problemWhere(problem), 'T1 · wp 3 · action.gimbal');
    assert.equal(formatProblem(problem), `${problemWhere(problem)}: not offered`);
  });

  it('leaves out what the problem does not locate', () => {
    assert.equal(problemWhere({ task: 'T2', wp: null, field: 'device' }), 'T2 · device');
    assert.equal(problemWhere({ task: null, wp: null, field: null }), '');
  });
});

describe('loadWarningsToShow', () => {
  const tasks = [
    { task_id: 'T1', depends_on: [] },
    { task_id: 'T2', depends_on: ['T1'] },
  ];
  const low = (taskId) =>
    batteryProblems({ task_id: taskId }, { id: 1, name: `uav_${taskId}`, deviceModel: 'x500' }, { attributes: { batteryLevel: 5 } })[0];
  const other = { level: 'warning', task: 'T1', wp: null, field: 'device', message: 'device does not exist' };

  it('shows what is not about the battery', () => {
    assert.deepEqual(loadWarningsToShow([other], tasks), [other]);
  });

  it('does not repeat the low battery of a root task: the operator was asked and said take off', () => {
    assert.deepEqual(loadWarningsToShow([low('T1'), other], tasks), [other]);
  });

  it('keeps the low battery of a task that depends on another: it is checked again when it is loaded', () => {
    const later = low('T2');
    assert.deepEqual(loadWarningsToShow([later], tasks), [later]);
  });

  it('is an empty list for nothing, or for an older server that sent no `warnings`', () => {
    assert.deepEqual(loadWarningsToShow([], tasks), []);
    assert.deepEqual(loadWarningsToShow(undefined, tasks), []);
  });
});

describe('groupProblems', () => {
  it('indexes problems by task and by task:wp (0-based), ignoring plan-level ones', () => {
    const p1 = { level: 'error', task: 'T1', wp: 0, message: 'bad alt' };
    const p2 = { level: 'warning', task: 'T1', wp: null, message: 'low battery' };
    const p3 = { level: 'error', task: null, wp: null, message: 'cycle' };
    const { byTask, byWp } = groupProblems([p1, p2, p3]);
    assert.deepEqual(byTask, { T1: [p1, p2] });
    assert.deepEqual(byWp, { 'T1:0': [p1] });
  });

  it('handles empty or undefined input', () => {
    assert.deepEqual(groupProblems(undefined), { byTask: {}, byWp: {} });
  });
});
