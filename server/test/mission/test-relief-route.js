import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { reliefRoute } from '../../models/mission/reliefRoute.js';

const HOME = [37, -6];
const BASE = [37, -5.99];
const at = (north, height = 30) => [37 + north * 0.001, -6, height];
const inspect = (north, extra = {}) => ({ type: 'inspection', target_id: `e${north}`, pos: at(north), ...extra });
const task = (wp, params = {}) => ({ task_id: 'T1', params, wp: [{ type: 'takeoff', pos: at(0, 20) }, ...wp] });
const cut = (t, todo, extra) => reliefRoute({ task: t, todo, home: HOME, base: BASE, ...extra });

describe('reliefRoute', () => {
  test('takes off over its base, crosses high, and keeps what is left untouched', () => {
    const t = task([inspect(1), inspect(2, { action: { photo: 0 }, speed: 3 }), inspect(3)]);
    const { wp, source } = cut(t, [2, 3]);
    assert.deepEqual(source, [null, null, 2, 3]);
    assert.deepEqual(wp[0], { type: 'takeoff', pos: [...BASE, 30] });
    assert.deepEqual(wp[1], { type: 'transit', pos: [at(2)[0], -6, 30] });
    assert.deepEqual(wp[2], t.wp[2]);
  });

  test('corrects relative heights by the ground between the two takeoff points', () => {
    const { wp } = cut(task([inspect(1)]), [1], { heightOffset: 12 });
    assert.equal(wp.at(-1).pos[2], 42);
    assert.equal(wp[0].pos[2], 42);
  });

  test('reopens a recording one waypoint before the cut, and carries the gimbal', () => {
    const t = task([
      inspect(1, { action: { video_start: 1, gimbal: -45 } }),
      inspect(2),
      inspect(3, { action: { video_stop: 1 } }),
    ]);
    const { wp, source } = cut(t, [3]);
    assert.deepEqual(source, [null, null, null, 3]);
    const leadIn = wp[2];
    assert.deepEqual(leadIn.pos, at(2));
    assert.deepEqual(leadIn.action, { video_start: 1, gimbal: -45 });
    assert.equal(leadIn.target_id, undefined);
    assert.deepEqual(wp[3].action, { video_stop: 1 });
  });

  test('passes again over what is done between two pending ones, without capturing it', () => {
    const t = task([inspect(1), inspect(2, { action: { photo: 0 } }), inspect(3)]);
    const { wp, source } = cut(t, [1, 3]);
    assert.deepEqual(source, [null, null, 1, null, 3]);
    assert.deepEqual(wp[3], { type: 'transit', pos: at(2), action: {} });
  });

  test('a route that ends back over the original base ends over the relief base', () => {
    const t = task([inspect(1), { type: 'landing', pos: at(0, 5) }]);
    const { wp } = cut(t, [1, 2]);
    assert.deepEqual(wp.at(-1), { type: 'landing', pos: [...BASE, 5] });
    assert.deepEqual(wp.at(-2).pos, [...BASE, 30]);
  });

  test('nothing but the takeoff left is nothing to fly', () => {
    assert.equal(cut(task([inspect(1)]), [0]), null);
  });
});
