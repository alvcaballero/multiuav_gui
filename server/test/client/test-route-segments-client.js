import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { splitRouteSegments } from '../../../client/src/common/util/routeSegments.js';

describe('splitRouteSegments', () => {
  it('returns empty for fewer than 2 points', () => {
    assert.deepEqual(splitRouteSegments([], []), []);
    assert.deepEqual(splitRouteSegments([[0, 0, 0]], [{ type: 'takeoff' }]), []);
  });

  it('keeps an untyped route as a single solid run', () => {
    const pts = [
      [0, 0, 10],
      [10, 0, 10],
      [20, 0, 10],
    ];
    assert.deepEqual(splitRouteSegments(pts, [{}, {}, {}]), [{ dashed: false, points: pts }]);
  });

  it('splits legs arriving at transit waypoints as dashed and coalesces consecutive same-style legs', () => {
    const pts = [
      [0, 0, 10],
      [10, 0, 10],
      [20, 0, 10],
      [30, 0, 10],
      [40, 0, 10],
    ];
    const wps = [
      { type: 'takeoff' },
      { type: 'transit' },
      { type: 'transit' },
      { type: 'inspection' },
      { type: 'transit' },
    ];
    assert.deepEqual(splitRouteSegments(pts, wps), [
      { dashed: true, points: [pts[0], pts[1], pts[2]] },
      { dashed: false, points: [pts[2], pts[3]] },
      { dashed: true, points: [pts[3], pts[4]] },
    ]);
  });
});
