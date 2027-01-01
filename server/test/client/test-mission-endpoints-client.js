import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  collectRouteTelemetry,
  computeRouteEndpoints,
} from '../../../client/src/common/util/missionEndpoints.js';

describe('client missionEndpoints: collectRouteTelemetry', () => {
  test('extracts quantized position and home only for assigned UAVs', () => {
    const routes = [{ task_id: 'T1', uav: 'uav_1', wp: [{ pos: [37.4, -6.0, 20] }] }];
    const devices = {
      1: { id: 1, name: 'uav_1' },
      2: { id: 2, name: 'uav_other' },
    };
    const positions = {
      1: {
        latitude: 37.4001234,
        longitude: -6.0005678,
        altitude: 112.3,
        attributes: { home: [37.400001, -6.000001, 100.0] },
      },
      2: { latitude: 38.0, longitude: -5.0, altitude: 50 },
    };
    const tel = collectRouteTelemetry(routes, devices, positions);
    assert.deepEqual(Object.keys(tel), ['uav_1']);
    assert.equal(tel.uav_1.lat, 37.40012);
    assert.equal(tel.uav_1.lon, -6.00057);
    assert.equal(tel.uav_1.alt, 12.5);
    assert.deepEqual(tel.uav_1.home, [37.4, -6.0]);
  });
});

describe('client missionEndpoints: computeRouteEndpoints', () => {
  const telemetry = {
    uav_1: { lat: 37.399, lon: -6.001, alt: 0, home: [37.398, -6.002] },
  };

  test('approach from drone position and RTH to home when mode_landing=1', () => {
    const routes = [
      {
        task_id: 'T1',
        uav: 'uav_1',
        attributes: { mode_landing: 1, mode_goto_first: 0 },
        wp: [
          { pos: [37.4, -6.0, 20] },
          { pos: [37.401, -6.0, 25] },
        ],
      },
    ];
    const [ep] = computeRouteEndpoints(routes, telemetry);
    assert.equal(ep.approach.mode, 'safely');
    assert.equal(ep.approach.fromPrevTask, false);
    assert.deepEqual(ep.approach.from, [37.399, -6.001, 0]);
    assert.deepEqual(ep.approach.to, [37.4, -6.0, 20]);
    assert.equal(ep.finish.kind, 'rth');
    assert.deepEqual(ep.finish.from, [37.401, -6.0, 25]);
    assert.deepEqual(ep.finish.to, [37.398, -6.002]);
  });

  test('RTH falls back to drone position when home is absent; mode_goto_first=1 is direct', () => {
    const routes = [
      {
        task_id: 'T1',
        uav: 'uav_1',
        attributes: { mode_landing: 1, mode_goto_first: 1 },
        wp: [
          { pos: [37.4, -6.0, 20] },
          { pos: [37.401, -6.0, 25] },
        ],
      },
    ];
    const [ep] = computeRouteEndpoints(routes, {
      uav_1: { lat: 37.399, lon: -6.001, alt: 5, home: null },
    });
    assert.equal(ep.approach.mode, 'direct');
    assert.equal(ep.finish.kind, 'rth');
    assert.deepEqual(ep.finish.to, [37.399, -6.001]);
  });

  test('mode_landing=3 returns to WP 0 without needing telemetry; mode_landing=2 returns land', () => {
    const routes = [
      {
        task_id: 'T1',
        uav: 'uav_untracked',
        attributes: { mode_landing: 3 },
        wp: [
          { pos: [37.4, -6.0, 20] },
          { pos: [37.401, -6.0, 25] },
        ],
      },
      {
        task_id: 'T2',
        uav: 'uav_untracked',
        attributes: { mode_landing: 2 },
        wp: [{ pos: [37.402, -6.0, 30] }],
      },
    ];
    const [ep1, ep2] = computeRouteEndpoints(routes, {});
    assert.equal(ep1.approach, null);
    assert.equal(ep1.finish.kind, 'return_first');
    assert.deepEqual(ep1.finish.to, [37.4, -6.0, 20]);
    assert.equal(ep2.finish.kind, 'land');
  });

  test('chained task on the same UAV approaches from previous task last WP', () => {
    const routes = [
      {
        task_id: 'T1',
        uav: 'uav_1',
        depends_on: [],
        attributes: { mode_landing: 0 },
        wp: [
          { pos: [37.4, -6.0, 20] },
          { pos: [37.401, -6.0, 25] },
        ],
      },
      {
        task_id: 'T2',
        uav: 'uav_1',
        depends_on: ['T1'],
        attributes: { mode_landing: 1 },
        wp: [{ pos: [37.402, -6.0, 30] }],
      },
    ];
    const [, ep2] = computeRouteEndpoints(routes, telemetry);
    assert.equal(ep2.approach.fromPrevTask, true);
    assert.equal(ep2.approach.prevRouteIndex, 0);
    assert.deepEqual(ep2.approach.from, [37.401, -6.0, 25]);
  });
});
