import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import { RuteConvert, routesToTasks, savedPlanIdOf } from '../../../client/src/common/util/missionConvert.js';
import { ALTITUDE_REF } from '../../models/mission/taskGraph.js';

describe('client missionConvert: the stored plan the editor shows', () => {
  test('it is that plan while its route is the one it was loaded with, and none after any change', () => {
    const route = [{ task_id: 'T1' }];
    assert.equal(savedPlanIdOf({ savedPlan: { id: 7, route }, route }), 7);
    assert.equal(savedPlanIdOf({ savedPlan: { id: 7, route }, route: [...route] }), null);
    assert.equal(savedPlanIdOf({ savedPlan: null, route }), null);
  });
});

// The mission editor (client) loads a plan with RuteConvert and sends it back with routesToTasks.
// A task's altitude_ref has to survive that trip: absent means relative (the editor's height over
// the takeoff point), so losing an `amsl` flies that plan its home altitude too high.
describe('client missionConvert: altitude_ref round trip', () => {
  const wp = [{ pos: [47.39797, 8.54616, 520] }];

  test('a v4 plan keeps its altitude_ref through the editor', () => {
    const task = { task_id: 'T1', device: 'vtol_px4', depends_on: [], params: {}, altitude_ref: ALTITUDE_REF.AMSL, wp };
    const plan = { version: '4', tasks: [task] };
    const [out] = routesToTasks(RuteConvert(plan));
    assert.equal(out.altitude_ref, ALTITUDE_REF.AMSL);
  });

  test('a v3 plan too', () => {
    const plan = { version: '3', route: [{ uav: 'vtol_px4', attributes: {}, altitude_ref: ALTITUDE_REF.AMSL, wp }] };
    const [task] = routesToTasks(RuteConvert(plan));
    assert.equal(task.altitude_ref, ALTITUDE_REF.AMSL);
  });

  test('an editor mission without it stays without it (relative, the default)', () => {
    const plan = { version: '3', route: [{ uav: 'vtol_px4', attributes: {}, wp }] };
    const [task] = routesToTasks(RuteConvert(plan));
    assert.ok(!('altitude_ref' in task));
  });

  test('preserves mode_speed, mode_goto_first, type, notes and omits null wp.speed', () => {
    const plan = {
      version: '4',
      tasks: [
        {
          task_id: 'T1',
          device: 'm300_1',
          depends_on: [],
          params: { idle_vel: 5, max_vel: 12, mode_speed: 1, mode_goto_first: 1 },
          wp: [
            { pos: [37.4, -6.0, 20], speed: null, mode_turn: 1, type: 'transit', notes: 'Approach turbine A1' },
            { pos: [37.401, -6.0, 20], speed: 8, type: 'inspection', notes: '' },
          ],
        },
      ],
    };
    const [out] = routesToTasks(RuteConvert(plan));
    assert.equal(out.params.mode_speed, 1);
    assert.equal(out.params.mode_goto_first, 1);
    assert.ok(!('speed' in out.wp[0]));
    assert.equal(out.wp[0].mode_turn, 1);
    assert.equal(out.wp[0].type, 'transit');
    assert.equal(out.wp[0].notes, 'Approach turbine A1');
    assert.equal(out.wp[1].speed, 8);
    assert.equal(out.wp[1].type, 'inspection');
    assert.ok(!('notes' in out.wp[1]));
  });

  test('a v4 plan keeps wait_for.battery and normalizes legacy min_battery through the editor', () => {
    const plan = {
      version: '4',
      tasks: [
        { task_id: 'T1', device: 'uav_1', depends_on: [], params: {}, wp },
        { task_id: 'T2', device: 'uav_1', depends_on: ['T1'], wait_for: { battery: 80 }, params: {}, wp },
        { task_id: 'T3', device: 'uav_1', depends_on: ['T2'], min_battery: 75, params: {}, wp },
      ],
    };
    const [first, second, third] = routesToTasks(RuteConvert(plan));
    assert.ok(!('wait_for' in first));
    assert.ok(!('min_battery' in first));
    assert.deepEqual(second.wait_for, { battery: 80 });
    assert.ok(!('min_battery' in second));
    assert.deepEqual(third.wait_for, { battery: 75 });
    assert.ok(!('min_battery' in third));
  });
});

describe('client missionConvert: waypoint identity round trip', () => {
  test('target_id and tag survive the editor, and stay absent when there are none', () => {
    const wp = [{ pos: [47, 8, 30], target_id: 'A3', tag: 'tower/base' }, { pos: [47, 8, 40] }];
    const plan = { version: '4', tasks: [{ task_id: 'T1', device: 'u', depends_on: [], params: {}, wp }] };
    const [out] = routesToTasks(RuteConvert(plan));
    assert.deepEqual([out.wp[0].target_id, out.wp[0].tag], ['A3', 'tower/base']);
    assert.ok(!('target_id' in out.wp[1]) && !('tag' in out.wp[1]));
  });
});
