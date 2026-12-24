import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { lowBatteryOfRoots, BATTERY_FIELD } from '../../../client/src/common/util/lowBattery.js';
import { batteryProblems } from '../../models/mission/missionValidator.js';

// What the operator is asked before a load. The client has no test runner, so the rule lives in a pure module and
// is checked here against the REAL problem the server's validator produces (`batteryProblems`).

const roots = [
  { task_id: 'T1', device: 'uav_1', depends_on: [] },
  { task_id: 'T2', device: 'uav_2', depends_on: ['T1'] },
  { task_id: 'T3', device: 'uav_3' }, // no depends_on key at all: a root too
];
const device = (name) => ({ id: 1, name, deviceModel: 'x500' });
const lowFor = (taskId, name) => batteryProblems({ task_id: taskId }, device(name), { attributes: { batteryLevel: 5 } })[0];

describe('lowBatteryOfRoots', () => {
  it('uses the field the server really reports', () => {
    assert.equal(lowFor('T1', 'uav_1').field, BATTERY_FIELD);
  });

  it('keeps the battery problems of the root tasks', () => {
    const found = lowBatteryOfRoots([lowFor('T1', 'uav_1'), lowFor('T3', 'uav_3')], roots);
    assert.deepEqual(found.map((p) => p.task), ['T1', 'T3']);
  });

  it('ignores a task that depends on another: the dispatcher loads it later and checks it again', () => {
    assert.deepEqual(lowBatteryOfRoots([lowFor('T2', 'uav_2')], roots), []);
  });

  it('ignores problems that are not about the battery', () => {
    const other = { level: 'warning', task: 'T1', field: 'pos', message: 'x' };
    assert.deepEqual(lowBatteryOfRoots([other], roots), []);
  });

  it('answers [] for no problems at all, whatever shape arrives', () => {
    assert.deepEqual(lowBatteryOfRoots([], roots), []);
    assert.deepEqual(lowBatteryOfRoots(undefined, roots), []);
  });
});
