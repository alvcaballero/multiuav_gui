import { describe, it, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import {
  altitudesOf,
  deriveRoute,
  hasMetaChanged,
  lowClearanceCount,
  lowClearancePoints,
  profileItem,
  retargetProfile,
  routeMetaKey,
} from '../../client/src/common/util/elevationProfile.js';
import { mapModel } from '../models/map.js';
import { terrainProblems } from '../models/mission/missionSafety.js';
import { setTerrainProvider } from '../models/terrain/terrainProvider.js';

// The elevation profile marks in red what the mission validator would refuse (flight height - ground under the
// minimum clearance). The client has no runner, so the rule lives in a pure module and is checked here against the
// REAL server answer (models/map.js calcElevation) and the validator's own check (missionSafety.js terrainProblems).

afterEach(() => setTerrainProvider(null));

// ~222 m north: 8 samples between the waypoints, a ridge in the middle of the leg
const ROUTE = [
  [37.4, -6.0, 30],
  [37.402, -6.0, 30],
];
const RIDGE = (lat) => (lat > 37.4008 && lat < 37.4012 ? 150 : 100); // 100 m ground, a ridge 50 m over the flight
const provider = (groundAt) => ({
  name: 'fake',
  async elevations(points) {
    return { elevations: points.map((p) => groundAt(p.lat)), reason: null };
  },
});

// What MissionElevation.jsx does with the answer
const profileOf = async (routes, meta = []) => {
  const result = await mapModel.calcElevation(routes, meta);
  return result.elevation.map((data, i) =>
    profileItem(
      { name: `R${i}`, color: '#000', data, summary: result.routes[i], minClearance: result.minClearance, metaKey: String(i) },
      routes[i].map((wp) => wp[2]),
    ),
  );
};

describe('the profile marks what the validator refuses', () => {
  it('flags the samples over the ridge, and the validator gives an ERROR on that same leg', async () => {
    setTerrainProvider(provider(RIDGE));
    const profile = await profileOf([ROUTE]);
    assert.ok(lowClearanceCount(profile) > 0);
    const low = profile[0].data.filter((p) => p.low !== null);
    assert.ok(low.every((p) => p.clearance < 5));
    // 130 m (100 + 30) over a 150 m ridge: 20 m INSIDE the terrain
    assert.ok(low.some((p) => p.clearance === -20), JSON.stringify(low.map((p) => p.clearance)));

    const task = { task_id: 'T1', device: 'uav_1', depends_on: [], wp: ROUTE.map((pos) => ({ pos })) };
    const problems = await terrainProblems([task], { provider: provider(RIDGE), isAerial: () => true });
    assert.ok(problems.some((p) => p.level === 'error'));
  });

  it('flags nothing, and the validator is quiet too, when the flight clears the ground', async () => {
    setTerrainProvider(provider(() => 100));
    const profile = await profileOf([ROUTE]);
    assert.equal(lowClearanceCount(profile), 0);
    const task = { task_id: 'T1', device: 'uav_1', depends_on: [], wp: ROUTE.map((pos) => ({ pos })) };
    assert.deepEqual(await terrainProblems([task], { provider: provider(() => 100), isAerial: () => true }), []);
  });

  it('ground that is not known is not flagged: no clearance to judge', async () => {
    setTerrainProvider(provider(() => null));
    const profile = await profileOf([ROUTE]);
    assert.equal(lowClearanceCount(profile), 0);
    assert.ok(profile[0].data.every((p) => p.clearance === null));
  });
});

describe('the operator is told where each low point is', () => {
  it('names the route, the waypoint or the pair it lies between, and how far along, tightest first', async () => {
    setTerrainProvider(provider(RIDGE));
    const profile = await profileOf([ROUTE]);
    const points = lowClearancePoints(profile);
    assert.equal(points.length, lowClearanceCount(profile));
    assert.ok(points.every((p, i) => i === 0 || points[i - 1].clearance <= p.clearance));
    const [tightest] = points;
    assert.equal(tightest.route, 'R0');
    assert.equal(tightest.where, 'wp 1→2'); // the ridge is in the middle of the only leg, counted from 1
    assert.match(tightest.text, /^R0 · wp 1→2 · a \d+(\.\d)? m: 20\.0 m dentro del terreno$/);
  });

  it('a low waypoint is named by its own number', async () => {
    setTerrainProvider(provider(() => 100));
    const profile = await profileOf([[[37.4, -6.0, 3], [37.402, -6.0, 30]]]);
    const points = lowClearancePoints(profile);
    assert.ok(points.some((p) => p.where === 'wp 1'), JSON.stringify(points.map((p) => p.where)));
    assert.match(points.find((p) => p.where === 'wp 1').text, /3\.0 m sobre el terreno$/);
  });

  it('is empty when nothing is under the minimum', async () => {
    setTerrainProvider(provider(() => 100));
    assert.deepEqual(lowClearancePoints(await profileOf([ROUTE])), []);
  });
});

describe('a height that changes is redone without asking the ground again', () => {
  it('raising the waypoints over the ridge clears the marks', async () => {
    setTerrainProvider(provider(RIDGE));
    const profile = await profileOf([ROUTE]);
    assert.ok(lowClearanceCount(profile) > 0);
    const higher = retargetProfile(profile, [[80, 80]]); // 100 + 80 = 180 over a 150 m ridge
    assert.equal(lowClearanceCount(higher), 0);
    const waypoint = higher[0].data.find((p) => p.wp === 0);
    assert.equal(waypoint.uav, 80);
    assert.equal(waypoint.uavheight, '180.0');
  });

  it('interpolates between the waypoints: climbing only the second one lifts the samples in between by their share', async () => {
    setTerrainProvider(provider(() => 100));
    const profile = await profileOf([ROUTE]);
    const [updated] = retargetProfile(profile, [[30, 70]]);
    const between = updated.data.filter((p) => p.wp === undefined);
    assert.ok(between.length > 0);
    for (const p of between) assert.ok(Math.abs(p.h - (30 + 40 * p.f)) < 1e-9);
  });

  it('returns null when no height moved, so the store is not touched', async () => {
    setTerrainProvider(provider(RIDGE));
    const profile = await profileOf([ROUTE]);
    assert.equal(retargetProfile(profile, [[30, 30]]), null);
  });

  it('an amsl route is compared as is, without adding the takeoff ground', async () => {
    setTerrainProvider(provider(() => 100));
    const profile = await profileOf([[[37.4, -6.0, 104], [37.402, -6.0, 104]]], [{ altitude_ref: 'amsl' }]);
    assert.equal(profile[0].data.find((p) => p.wp === 0).flight, 104);
    assert.equal(lowClearanceCount(profile), profile[0].data.length); // 4 m over the ground: every sample is under 5
  });

  it('without the takeoff ground a relative route has no flight height to judge', () => {
    const item = { altitudeRef: 'relative', homeElevation: null, minClearance: 5, data: [{ wp: 0, h: 30, terrain_elevation: 100, lat: 1, lng: 1 }] };
    const [p] = deriveRoute(item, [30]);
    assert.equal(p.flight, null);
    assert.equal(p.clearance, null);
    assert.equal(p.uavheight, null);
  });
});

describe('when the profile has to be asked again', () => {
  const route = (extra = {}) => ({ task_id: 'T1', depends_on: [], uav: 'uav_1', altitude_ref: undefined, wp: [{ pos: [1, 2, 3] }], ...extra });

  it('a change of device, dependencies or height reference moves the takeoff ground', () => {
    const profile = [{ metaKey: routeMetaKey(route()) }];
    assert.equal(hasMetaChanged(profile, [routeMetaKey(route())]), false);
    assert.equal(hasMetaChanged(profile, [routeMetaKey(route({ uav: 'uav_2' }))]), true);
    assert.equal(hasMetaChanged(profile, [routeMetaKey(route({ depends_on: ['T0'] }))]), true);
    assert.equal(hasMetaChanged(profile, [routeMetaKey(route({ altitude_ref: 'amsl' }))]), true);
  });

  it('a route added or removed does too', () => {
    assert.equal(hasMetaChanged([], [routeMetaKey(route())]), true);
  });

  it('reads the heights of the editor route', () => {
    assert.deepEqual(altitudesOf({ wp: [{ pos: [1, 2, 30] }, { pos: [1, 2, 40] }] }), [30, 40]);
  });
});
