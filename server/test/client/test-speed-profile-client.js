import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  buildSpeedProfile,
  computeSpeedTransform,
  effectiveWpSpeed,
  estimateRouteFlightTime,
  legSpeedOf,
  routeMaxSpeed,
  speedColor,
  speedViolation,
  usesWpSpeed,
  SPEED_MODE,
} from '../../../client/src/common/util/speedProfile.js';
import { SPEED_MODE as SERVER_SPEED_MODE } from '../../models/mission/missionSymbols.js';

test('the client SPEED_MODE mirrors the server one (missionSymbols.js)', () => {
  assert.deepEqual(SPEED_MODE, SERVER_SPEED_MODE);
});

const makeRoute = (overrides = {}) => ({
  id: 0,
  task_id: 'T1',
  name: 'Survey 1',
  uav: 'uav_1',
  attributes: { idle_vel: 5, max_vel: 12 },
  wp: [
    { pos: [37.4, -6.0, 20] },
    { pos: [37.401, -6.0, 20], speed: 3 },
    { pos: [37.402, -6.0, 20], speed: 10 },
    { pos: [37.403, -6.0, 20] },
  ],
  ...overrides,
});

describe('client speedProfile: helpers and violations', () => {
  test('effectiveWpSpeed falls back to idleVel when wp.speed is absent or empty', () => {
    assert.equal(effectiveWpSpeed({ pos: [0, 0, 10] }, 6), 6);
    assert.equal(effectiveWpSpeed({ pos: [0, 0, 10], speed: '' }, 6), 6);
    assert.equal(effectiveWpSpeed({ pos: [0, 0, 10], speed: 4.5 }, 6), 4.5);
  });

  test('routeMaxSpeed takes the tightest cap between route max_vel and catalog/model max', () => {
    assert.equal(routeMaxSpeed({ attributes: { max_vel: 10 } }, 15), 10);
    assert.equal(routeMaxSpeed({ attributes: { max_vel: 18 } }, 15), 15);
    assert.equal(routeMaxSpeed({ attributes: {} }, 12), 12);
    assert.equal(routeMaxSpeed({ attributes: {} }, null), 15);
  });

  test('speedViolation flags <= 0, NaN, and > maxLimit', () => {
    assert.match(speedViolation(0, 12), /greater than 0/);
    assert.match(speedViolation(-2, 12), /greater than 0/);
    assert.match(speedViolation(14, 12), /exceeds max speed/);
    assert.equal(speedViolation(5, 12), null);
    assert.equal(speedViolation(12, 12), null);
  });

  test('wp.speed counts only with mode_speed 1: absent or anything else (the old 2 included) flies at idle_vel', () => {
    const wp = { pos: [0, 0, 10], speed: 3 };
    for (const attributes of [{ idle_vel: 5 }, { idle_vel: 5, mode_speed: 0 }, { idle_vel: 5, mode_speed: 2 }]) {
      assert.equal(usesWpSpeed({ attributes }), false);
      assert.equal(legSpeedOf({ attributes }, wp), 5);
    }
    assert.equal(legSpeedOf({ attributes: { idle_vel: 5, mode_speed: 1 } }, wp), 3);

    const off = buildSpeedProfile([makeRoute()]);
    assert.equal(off.hasVariableSpeed, false);
    assert.deepEqual(off.routes[0].data.map((d) => d.speed), [5, 5, 5, 5]);
  });

  test('estimateRouteFlightTime uses per-waypoint speeds instead of flat idle_vel', () => {
    const slowRoute = makeRoute({
      attributes: { idle_vel: 5, mode_speed: 1 },
      wp: [
        { pos: [37.4, -6.0, 0] },
        { pos: [37.401, -6.0, 0], speed: 2 },
      ],
    });
    const fastRoute = makeRoute({
      attributes: { idle_vel: 5, mode_speed: 1 },
      wp: [
        { pos: [37.4, -6.0, 0] },
        { pos: [37.401, -6.0, 0], speed: 10 },
      ],
    });
    const tSlow = estimateRouteFlightTime(slowRoute);
    const tFast = estimateRouteFlightTime(fastRoute);
    assert.ok(tSlow > tFast * 4.5, `expected slow (${tSlow}) >> fast (${tFast})`);
  });
});

describe('client speedProfile: buildSpeedProfile & speedColor', () => {
  test('builds distance-indexed speed steps and flags invalid speeds (0 and > max_vel)', () => {
    const route = makeRoute({
      attributes: { idle_vel: 5, max_vel: 10, mode_speed: 1 },
      wp: [
        { pos: [37.4, -6.0, 20] },
        { pos: [37.401, -6.0, 20], speed: 0 },
        { pos: [37.402, -6.0, 20], speed: 14 },
        { pos: [37.403, -6.0, 20], speed: 8 },
      ],
    });
    const profile = buildSpeedProfile([route]);
    assert.equal(profile.routes.length, 1);
    assert.equal(profile.hasVariableSpeed, true);
    assert.equal(profile.invalidPoints.length, 2);
    assert.equal(profile.invalidPoints[0].wp, 1);
    assert.match(profile.invalidPoints[0].reason, /greater than 0/);
    assert.equal(profile.invalidPoints[1].wp, 2);
    assert.match(profile.invalidPoints[1].reason, /exceeds max speed/);
    assert.equal(profile.routes[0].data[3].speed, 8);
    assert.equal(profile.routes[0].data[3].invalid, null);
  });

  test('speedColor returns red for invalid speeds and gradient colors otherwise', () => {
    assert.equal(speedColor(0, 2, 10, 12), '#d32f2f');
    assert.equal(speedColor(15, 2, 10, 12), '#d32f2f');
    assert.equal(speedColor(2, 2, 10, 12), '#2196f3');
    assert.equal(speedColor(10, 2, 10, 12), '#ff9800');
  });
});

describe('client speedProfile: computeSpeedTransform', () => {
  test('rejects speed <= 0 and speed > max_vel', () => {
    const routes = [makeRoute()];
    assert.match(computeSpeedTransform(routes, { operation: 'setAll', value: 0 }).error, /greater than 0/);
    assert.match(computeSpeedTransform(routes, { operation: 'setAll', value: -3 }).error, /greater than 0/);
    assert.match(computeSpeedTransform(routes, { operation: 'setAll', value: 15 }).error, /exceeds max speed/);
    assert.match(computeSpeedTransform(routes, { operation: 'setIdleVel', value: 13 }).error, /exceeds max speed/);
  });

  test('setRange updates only waypoints inside [fromWp, toWp]', () => {
    const routes = [makeRoute()];
    const res = computeSpeedTransform(routes, {
      operation: 'setRange',
      value: 4,
      routeIndex: 0,
      fromWp: 1,
      toWp: 2,
    });
    assert.equal(res.error, null);
    assert.deepEqual(
      res.wpUpdates.map((u) => [u.wpIndex, u.speed]),
      [
        [1, 4],
        [2, 4],
      ],
    );
  });

  test('skips per-WP operations for robots that do not support per-waypoint speed', () => {
    const routes = [makeRoute()];
    const meta = { T1: { supportsWpSpeed: false, minSpeed: 0.5, maxSpeed: 10 } };
    const res = computeSpeedTransform(routes, {
      operation: 'setAll',
      value: 6,
      routeMetaByTask: meta,
    });
    assert.equal(res.error, null);
    assert.equal(res.skippedUnsupported, 1);
    assert.equal(res.wpUpdates.length, 0);

    // Cruising speed (idle_vel) is still allowed for unsupported robots
    const idleRes = computeSpeedTransform(routes, {
      operation: 'setIdleVel',
      value: 7,
      routeMetaByTask: meta,
    });
    assert.equal(idleRes.error, null);
    assert.deepEqual(idleRes.routeUpdates, [{ routeIndex: 0, attributes: { idle_vel: 7 } }]);
  });

  test('scale multiplies speeds and clamps to [minSpeed, max_vel]', () => {
    const routes = [makeRoute({ attributes: { idle_vel: 5, max_vel: 12 } })];
    const res = computeSpeedTransform(routes, { operation: 'scale', value: 1.5 });
    assert.equal(res.error, null);
    assert.equal(res.clampedCount, 1); // wp[2] 10 * 1.5 = 15 → clamped to 12
    assert.deepEqual(res.routeUpdates, [{ routeIndex: 0, attributes: { idle_vel: 7.5 } }]);
    assert.deepEqual(res.wpUpdates, [
      { routeIndex: 0, wpIndex: 1, speed: 4.5 },
      { routeIndex: 0, wpIndex: 2, speed: 12 },
    ]);
  });

  test('clampMin fixes 0 m/s waypoints and clampMax caps overspeed waypoints', () => {
    const routes = [
      makeRoute({
        attributes: { idle_vel: 5, max_vel: 12 },
        wp: [
          { pos: [37.4, -6.0, 20], speed: 0 },
          { pos: [37.401, -6.0, 20], speed: 15 },
        ],
      }),
    ];
    const minRes = computeSpeedTransform(routes, { operation: 'clampMin', value: 1 });
    assert.deepEqual(minRes.wpUpdates, [{ routeIndex: 0, wpIndex: 0, speed: 1 }]);

    const maxRes = computeSpeedTransform(routes, { operation: 'clampMax', value: 10 });
    assert.deepEqual(maxRes.wpUpdates, [{ routeIndex: 0, wpIndex: 1, speed: 10 }]);
  });

  test('setting waypoint speeds sets mode_speed 1 even when the route has none; never on an unsupported one', () => {
    const res = computeSpeedTransform([makeRoute()], { operation: 'setAll', value: 6 });
    assert.deepEqual(res.routeUpdates, [{ routeIndex: 0, attributes: { mode_speed: 1 } }]);
    const cleared = computeSpeedTransform([makeRoute()], { operation: 'clearWpSpeeds' });
    assert.deepEqual(cleared.routeUpdates, [{ routeIndex: 0, attributes: { mode_speed: 0 } }]);
    const unsupported = computeSpeedTransform([makeRoute()], {
      operation: 'clearWpSpeeds',
      routeMetaByTask: { T1: { supportsWpSpeed: false } },
    });
    assert.deepEqual(unsupported.routeUpdates, []);
  });

  test('clearWpSpeeds removes all wp.speed overrides and resets mode_speed to 0 if present', () => {
    const routes = [makeRoute({ attributes: { idle_vel: 5, max_vel: 12, mode_speed: 1 } })];
    const res = computeSpeedTransform(routes, { operation: 'clearWpSpeeds' });
    assert.equal(res.error, null);
    assert.deepEqual(res.wpUpdates, [
      { routeIndex: 0, wpIndex: 1, speed: null },
      { routeIndex: 0, wpIndex: 2, speed: null },
    ]);
    assert.deepEqual(res.routeUpdates, [{ routeIndex: 0, attributes: { mode_speed: 0 } }]);
  });

  test('setByType updates only waypoints matching wp.type and enforces max_vel', () => {
    const routes = [
      makeRoute({
        attributes: { idle_vel: 5, max_vel: 12, mode_speed: 0 },
        wp: [
          { pos: [37.4, -6.0, 20], type: 'takeoff' },
          { pos: [37.401, -6.0, 20], type: 'transit' },
          { pos: [37.402, -6.0, 20], type: 'inspection' },
          { pos: [37.403, -6.0, 20], type: 'transit' },
        ],
      }),
    ];
    const res = computeSpeedTransform(routes, {
      operation: 'setByType',
      wpType: 'transit',
      value: 10,
    });
    assert.equal(res.error, null);
    assert.deepEqual(res.wpUpdates, [
      { routeIndex: 0, wpIndex: 1, speed: 10 },
      { routeIndex: 0, wpIndex: 3, speed: 10 },
    ]);
    assert.deepEqual(res.routeUpdates, [{ routeIndex: 0, attributes: { mode_speed: 1 } }]);

    const tooFast = computeSpeedTransform(routes, {
      operation: 'setByType',
      wpType: 'transit',
      value: 15,
    });
    assert.match(tooFast.error, /exceeds max speed/);
  });

  test('setByLegDistance sets speed on long legs (> threshold) even between two inspection points', () => {
    const routes = [
      makeRoute({
        attributes: { idle_vel: 5, max_vel: 12, mode_speed: 0 },
        wp: [
          { pos: [37.4, -6.0, 20], type: 'inspection' },
          { pos: [37.40005, -6.0, 20], type: 'inspection' }, // ~5.5 m (short)
          { pos: [37.401, -6.0, 20], type: 'inspection' }, // ~105 m (long jump to next object)
          { pos: [37.40105, -6.0, 20], type: 'inspection' }, // ~5.5 m (short)
        ],
      }),
    ];
    const longRes = computeSpeedTransform(routes, {
      operation: 'setByLegDistance',
      distanceOp: 'gt',
      thresholdM: 30,
      value: 10,
    });
    assert.equal(longRes.error, null);
    assert.deepEqual(longRes.wpUpdates, [{ routeIndex: 0, wpIndex: 2, speed: 10 }]);
    assert.deepEqual(longRes.routeUpdates, [{ routeIndex: 0, attributes: { mode_speed: 1 } }]);

    const shortRes = computeSpeedTransform(routes, {
      operation: 'setByLegDistance',
      distanceOp: 'lte',
      thresholdM: 30,
      value: 3,
    });
    assert.equal(shortRes.error, null);
    assert.deepEqual(shortRes.wpUpdates, [
      { routeIndex: 0, wpIndex: 1, speed: 3 },
      { routeIndex: 0, wpIndex: 3, speed: 3 },
    ]);
  });

  test('estimateRouteFlightTime with isSurface ignores altitude climb/descent and uses 2D legs', () => {
    const route = makeRoute({
      attributes: { idle_vel: 2 },
      wp: [
        { pos: [37.4, -6.0, 20] },
        { pos: [37.4009, -6.0, 40] }, // ~100 m north
      ],
    });
    const aerialTime = estimateRouteFlightTime(route);
    const surfaceTime = estimateRouteFlightTime(route, { isSurface: true });
    // Aerial adds (20 + 40) / 2 = 30s vertical takeoff/landing plus 3D hypotenuse; surface is pure 2D (~50s).
    assert.ok(aerialTime - surfaceTime > 30, `expected aerial (${aerialTime}) >> surface (${surfaceTime})`);
    assert.ok(surfaceTime > 45 && surfaceTime < 55, `surface time ~50s, got ${surfaceTime}`);
  });
});
