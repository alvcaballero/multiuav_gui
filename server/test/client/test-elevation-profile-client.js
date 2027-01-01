import { describe, it, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import {
  MAX_ALTITUDE_AGL_M,
  altitudesOf,
  buildElevationYAxis,
  computeAltitudeTransform,
  deriveRoute,
  hasMetaChanged,
  highAltitudeCount,
  highAltitudePoints,
  inRange,
  lowClearanceCount,
  lowClearancePoints,
  plotProfile,
  profileItem,
  retargetProfile,
  routeMeta,
  routeMetaKey,
  takeoffPlaces,
  terrainGaps,
  unknownGroundRanges,
  zoomRange,
} from '../../../client/src/common/util/elevationProfile.js';
import { mapModel } from '../../models/map.js';
import { takeoffsOf, terrainProblems } from '../../models/mission/missionSafety.js';
import { setTerrainProvider } from '../../models/terrain/terrainProvider.js';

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

  // The chart, the 3D view and the validator each find the takeoff on their own: they must agree.
  describe('a second task of the same vehicle, listed first', () => {
    // T1 goes from 100 m ground up to a plateau at 150 m; T2 flies over that plateau, 20 m over its takeoff
    const plateau = (lat) => (lat > 37.4015 ? 150 : 100);
    const T1 = [[37.4, -6.0, 80], [37.402, -6.0, 80]];
    const T2 = [[37.404, -6.0, 20], [37.406, -6.0, 20]];
    const all = async (mode_landing) => {
      const routes = [
        { task_id: 'T2', depends_on: ['T1'], uav: 'uav_1', attributes: { mode_landing: 2 }, wp: T2.map((pos) => ({ pos })) },
        { task_id: 'T1', depends_on: [], uav: 'uav_1', attributes: { mode_landing }, wp: T1.map((pos) => ({ pos })) },
      ];
      const tasks = routes.map(({ uav, attributes, ...task }) => ({ ...task, device: uav, params: attributes }));
      const places = takeoffPlaces(routes);
      const takeoffs = takeoffsOf(tasks);
      routes.forEach(({ task_id }, i) => {
        assert.deepEqual(takeoffs.get(task_id), { lat: places[i][0], lng: places[i][1] });
      });

      setTerrainProvider(provider(plateau));
      const profile = await profileOf(routes.map((rt) => rt.wp.map((wp) => wp.pos)), routes.map(routeMeta));
      const problems = await terrainProblems(tasks, { provider: provider(plateau), isAerial: () => true });
      return {
        from: places[0].slice(0, 2),
        clearance: Math.min(...profile[0].data.map((p) => p.clearance)),
        refused: [...new Set(problems.map((p) => p.task))],
      };
    };

    for (const [name, mode] of [['lands', 2], ['hovers', 0], ['does not say', undefined]]) {
      it(`takes off where the first one ended when it ${name}`, async () => {
        assert.deepEqual(await all(mode), { from: [37.402, -6.0], clearance: 20, refused: [] });
      });
    }

    it('takes off from the first takeoff when the first one returns home, or to its first waypoint', async () => {
      // 100 + 20 - 150: inside the plateau
      for (const mode of [1, 3]) {
        assert.deepEqual(await all(mode), { from: [37.4, -6.0], clearance: -30, refused: ['T2'] });
      }
    });
  });

  it('a graph that is not valid yet (mid-edit) falls back to the order of the list', () => {
    const [a, b] = [[1, 1, 5], [2, 2, 5]];
    const cycle = [
      { task_id: 'A', depends_on: ['B'], uav: 'uav_1', wp: [{ pos: a }] },
      { task_id: 'B', depends_on: ['A'], uav: 'uav_1', wp: [{ pos: b }] },
    ];
    assert.deepEqual(takeoffPlaces(cycle), [a, a]);
    assert.deepEqual(takeoffPlaces([{ wp: [{ pos: a }] }, { wp: [{ pos: b }] }]), [a, b]); // no vehicle: its own
    assert.deepEqual(takeoffPlaces([{ uav: 'uav_1', wp: [] }]), [null]);
  });
});

describe('the route is drawn even where the ground is not known', () => {
  const NORTH = ROUTE.map(([lat, lng, h]) => [lat + 0.1, lng, h]);
  const onlySouth = (lat) => (lat < 37.45 ? 500 : null);

  it('with every ground known, the heights drawn are over the sea', async () => {
    setTerrainProvider(provider(RIDGE));
    const { overTakeoff, routes } = plotProfile(await profileOf([ROUTE]));
    assert.equal(overTakeoff, false);
    assert.deepEqual(routes[0].data.filter((p) => p.wp !== undefined).map((p) => p.plotFlight), [130, 130]);
    assert.ok(routes[0].data.every((p) => p.plotGround === p.terrain_elevation && p.plotLow === p.low));
    assert.deepEqual(unknownGroundRanges(routes), []);
  });

  it('with no ground at all, over the takeoff point, and nothing made up as ground', async () => {
    setTerrainProvider(provider(() => null));
    const profile = await profileOf([ROUTE]);
    const { overTakeoff, routes, notDrawn } = plotProfile(profile);
    assert.equal(overTakeoff, true);
    assert.ok(routes[0].data.every((p) => p.plotLine === 30 && p.plotGround === null && p.plotLow === null));
    assert.deepEqual(notDrawn, []);
    const [range, ...others] = unknownGroundRanges(routes);
    assert.deepEqual(others, []);
    assert.equal(range[0], 0);
    assert.equal(range[1], profile[0].data.at(-1).length);
    assert.deepEqual(terrainGaps(profile), { unknown: 10, total: 10, takeoffs: ['R0'] });
  });

  it('one takeoff not known puts all of them over their takeoff: 500 m and 30 m never share an axis', async () => {
    setTerrainProvider(provider(onlySouth));
    const profile = await profileOf([ROUTE, NORTH]);
    const { overTakeoff, routes } = plotProfile(profile);
    assert.equal(overTakeoff, true);
    for (const { data } of routes) assert.ok(data.every((p) => p.plotLine === 30));
    assert.ok(routes[0].data.every((p) => p.plotGround === 0));
    assert.ok(routes[1].data.every((p) => p.plotGround === null));
    // on its own, the known one is over the sea again
    assert.equal(plotProfile([profile[0]]).routes[0].data[0].plotLine, 530);
  });

  it('a hole in the middle of the ground is one range, up to the samples that have it', async () => {
    setTerrainProvider(provider((lat) => (RIDGE(lat) === 150 ? null : 100)));
    const profile = await profileOf([ROUTE]);
    const { overTakeoff, routes } = plotProfile(profile);
    assert.equal(overTakeoff, false);
    const ranges = unknownGroundRanges(routes);
    assert.equal(ranges.length, 1);
    const [[from, to]] = ranges;
    const hole = routes[0].data.filter((p) => p.plotGround === null);
    assert.ok(hole.length > 0 && hole.every((p) => p.length > from && p.length < to));
    assert.deepEqual(terrainGaps(profile), { unknown: hole.length, total: 10, takeoffs: [] });
  });

  it('heights over the sea with no takeoff ground have no place on that axis, and it is said', async () => {
    setTerrainProvider(provider(() => null));
    const profile = await profileOf([ROUTE, NORTH], [{}, { altitude_ref: 'amsl' }]);
    assert.deepEqual(plotProfile(profile).notDrawn, ['R1']);
    const alone = plotProfile([profile[1]]);
    assert.equal(alone.overTakeoff, false);
    assert.equal(alone.routes[0].data[0].plotLine, 30);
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
    assert.match(tightest.text, /^R0 · wp 1→2 · at \d+(\.\d)? m: 20\.0 m inside the terrain$/);
  });

  it('a low waypoint is named by its own number', async () => {
    setTerrainProvider(provider(() => 100));
    const profile = await profileOf([[[37.4, -6.0, 3], [37.402, -6.0, 30]]]);
    const points = lowClearancePoints(profile);
    assert.ok(points.some((p) => p.where === 'wp 1'), JSON.stringify(points.map((p) => p.where)));
    assert.match(points.find((p) => p.where === 'wp 1').text, /3\.0 m above the terrain$/);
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

describe('zoom on the distance axis', () => {
  it('a drag in either direction is the same window', () => {
    assert.deepEqual(zoomRange(100, 400), [100, 400]);
    assert.deepEqual(zoomRange(400, 100), [100, 400]);
  });

  it('a click, or a drag narrower than one sample (25 m), is not a zoom', () => {
    assert.equal(zoomRange(100, 100), null);
    assert.equal(zoomRange(100, 120), null);
    assert.equal(zoomRange(100, 125)?.[1], 125); // exactly one sample is enough
  });

  it('what is not a distance is not a zoom', () => {
    assert.equal(zoomRange(NaN, 100), null);
    assert.equal(zoomRange(undefined, 100), null);
    assert.equal(zoomRange(null, 100), null); // null is not 0 m
  });

  it('keeps the samples inside the window, the edges included, and everything without one', async () => {
    setTerrainProvider(provider(() => 100));
    const { data } = (await profileOf([ROUTE]))[0];
    assert.equal(inRange(data, null).length, data.length);
    const window = inRange(data, [50, 150]);
    assert.ok(window.length > 0 && window.length < data.length);
    assert.ok(window.every((p) => p.length >= 50 && p.length <= 150));
    assert.equal(inRange(data, [0, data.at(-1).length]).length, data.length);
  });

  it('the vertical scale of a window can be fitted on its own ground', async () => {
    setTerrainProvider(provider(RIDGE));
    const { data } = (await profileOf([ROUTE]))[0];
    const ridge = data.filter((p) => p.terrain_elevation === 150);
    const [from, to] = [ridge[0].length - 30, ridge.at(-1).length + 30];
    const ground = inRange(data, [from, to]).map((p) => p.terrain_elevation);
    assert.ok(Math.min(...ground) >= 100 && Math.max(...ground) === 150);
    // the window around the ridge excludes the far flat ground that would flatten it in the full range
    assert.ok(inRange(data, [from, to]).length < data.length);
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
    assert.equal(hasMetaChanged(profile, [routeMetaKey(route({ attributes: { mode_landing: 1 } }))]), true);
  });

  it('a route added or removed does too', () => {
    assert.equal(hasMetaChanged([], [routeMetaKey(route())]), true);
  });

  it('reads the heights of the editor route', () => {
    assert.deepEqual(altitudesOf({ wp: [{ pos: [1, 2, 30] }, { pos: [1, 2, 40] }] }), [30, 40]);
  });
});

describe('high altitude (> 120 m AGL) flagging', () => {
  it('flags samples strictly above 120 m over the ground, highest first, and not at exactly 120 m', async () => {
    setTerrainProvider(provider(() => 100));
    const atLimit = await profileOf([[[37.4, -6.0, MAX_ALTITUDE_AGL_M], [37.402, -6.0, MAX_ALTITUDE_AGL_M]]]);
    assert.equal(highAltitudeCount(atLimit), 0);
    assert.deepEqual(highAltitudePoints(atLimit), []);

    const overLimit = await profileOf([[[37.4, -6.0, 125], [37.402, -6.0, 140]]]);
    assert.equal(highAltitudeCount(overLimit), overLimit[0].data.length);
    const points = highAltitudePoints(overLimit);
    assert.equal(points.length, highAltitudeCount(overLimit));
    assert.ok(points.every((p, i) => i === 0 || points[i - 1].clearance >= p.clearance));
    assert.equal(points[0].where, 'wp 2');
    assert.equal(points[0].clearance, 140);
    assert.match(points[0].text, /^R0 · wp 2 · at \d+(\.\d)? m: 140\.0 m above the terrain$/);
  });

  it('flags a valley drop where the flight exceeds 120 m AGL even if waypoints are <= 120 m', async () => {
    const valley = (lat) => (lat > 37.4008 && lat < 37.4012 ? 50 : 100); // 50 m drop in the middle
    setTerrainProvider(provider(valley));
    // 100 m home + 100 m relative = 200 m flight: 100 m AGL at WPs, 150 m AGL over the valley
    const profile = await profileOf([[[37.4, -6.0, 100], [37.402, -6.0, 100]]]);
    const points = highAltitudePoints(profile);
    assert.ok(points.length > 0);
    assert.ok(points.every((p) => p.where === 'wp 1→2' && p.clearance === 150));
  });

  it('does not flag when terrain elevation is unknown, and updates on retargetProfile', async () => {
    setTerrainProvider(provider(() => null));
    const unknown = await profileOf([[[37.4, -6.0, 200], [37.402, -6.0, 200]]]);
    assert.equal(highAltitudeCount(unknown), 0);

    setTerrainProvider(provider(() => 100));
    const low = await profileOf([ROUTE]);
    assert.equal(highAltitudeCount(low), 0);
    const raised = retargetProfile(low, [[130, 130]]);
    assert.equal(highAltitudeCount(raised), raised[0].data.length);
    const lowered = retargetProfile(raised, [[120, 120]]);
    assert.equal(highAltitudeCount(lowered), 0);
  });
});

describe('batch altitude transforms (computeAltitudeTransform)', () => {
  const makeRoutes = (coordsList) =>
    coordsList.map((coords, i) => ({
      id: i,
      wp: coords.map((pos) => ({ pos: [...pos] })),
    }));

  it('clamps min/max, sets fixed altitude, and applies ΔZ offset on stored altitudes', () => {
    const routes = makeRoutes([
      [
        [37.4, -6.0, 5],
        [37.401, -6.0, 40],
        [37.402, -6.0, 150],
      ],
    ]);

    const minRes = computeAltitudeTransform(routes, [], { operation: 'min', value: 20 });
    assert.deepEqual(minRes.updates, [{ routeIndex: 0, wpIndex: 0, altitude: 20 }]);

    const maxRes = computeAltitudeTransform(routes, [], { operation: 'max', value: 100 });
    assert.deepEqual(maxRes.updates, [{ routeIndex: 0, wpIndex: 2, altitude: 100 }]);

    const setRes = computeAltitudeTransform(routes, [], { operation: 'set', value: 40 });
    assert.deepEqual(setRes.updates, [
      { routeIndex: 0, wpIndex: 0, altitude: 40 },
      { routeIndex: 0, wpIndex: 2, altitude: 40 },
    ]);

    const offRes = computeAltitudeTransform(routes, [], { operation: 'offset', value: -5 });
    assert.deepEqual(offRes.updates, [
      { routeIndex: 0, wpIndex: 0, altitude: 0 },
      { routeIndex: 0, wpIndex: 1, altitude: 35 },
      { routeIndex: 0, wpIndex: 2, altitude: 145 },
    ]);
  });

  it('clamps min/max AGL and sets constant AGL (terrain follow) using ground elevation', async () => {
    // Home at lat 37.4 has ground 100 m; lat 37.401 has hill 130 m; lat 37.402 has valley 50 m
    const groundAt = (lat) => (lat > 37.4015 ? 50 : lat > 37.4005 ? 130 : 100);
    setTerrainProvider(provider(groundAt));
    const coords = [
      [37.4, -6.0, 30], // flight 130, ground 100 -> 30 m AGL
      [37.401, -6.0, 35], // flight 135, ground 130 -> 5 m AGL
      [37.402, -6.0, 90], // flight 190, ground 50  -> 140 m AGL
    ];
    const profile = await profileOf([coords]);
    const routes = makeRoutes([coords]);

    // Raise WPs under 20 m AGL: only wp 1 (5 m AGL) should rise by +15 -> stored altitude 50
    const minAgl = computeAltitudeTransform(routes, profile, { operation: 'minAgl', value: 20 });
    assert.deepEqual(minAgl.updates, [{ routeIndex: 0, wpIndex: 1, altitude: 50 }]);

    // Lower WPs above 120 m AGL: only wp 2 (140 m AGL) should drop by -20 -> stored altitude 70
    const maxAgl = computeAltitudeTransform(routes, profile, { operation: 'maxAgl', value: 120 });
    assert.deepEqual(maxAgl.updates, [{ routeIndex: 0, wpIndex: 2, altitude: 70 }]);

    // Terrain follow at 30 m AGL: wp 0 already 30 m AGL (no change), wp 1 -> 60, wp 2 -> -20
    const setAgl = computeAltitudeTransform(routes, profile, { operation: 'setAgl', value: 30 });
    assert.deepEqual(setAgl.updates, [
      { routeIndex: 0, wpIndex: 1, altitude: 60 },
      { routeIndex: 0, wpIndex: 2, altitude: -20 },
    ]);
  });

  it('skips waypoints without terrain data and respects routeIndex filter', async () => {
    setTerrainProvider(provider(() => null));
    const coords = [
      [37.4, -6.0, 30],
      [37.402, -6.0, 30],
    ];
    const profile = await profileOf([coords, coords]);
    const routes = makeRoutes([coords, coords]);

    const aglRes = computeAltitudeTransform(routes, profile, { operation: 'minAgl', value: 50, routeIndex: 1 });
    assert.equal(aglRes.affectedCount, 0);
    assert.equal(aglRes.skippedNoTerrain, 2);
    assert.equal(aglRes.totalWaypoints, 2);
  });

  it('inserts intermediate waypoints to clear a hill between distant waypoints', async () => {
    // 222 m leg with a 150 m ridge in the middle (home ground = 100 m, WPs at 30 m relative -> 130 m flight)
    setTerrainProvider(provider(RIDGE));
    const profile = await profileOf([ROUTE]);
    const routes = makeRoutes([ROUTE]);

    const res = computeAltitudeTransform(routes, profile, {
      operation: 'insertTerrainWps',
      value: 15,
    });
    assert.ok(res.insertedCount >= 1, `expected inserted WPs, got ${res.insertedCount}`);
    assert.equal(res.routeWaypoints.length, 1);

    // Re-evaluating the new route over the same ridge should have 0 low clearance samples!
    const newCoords = res.routeWaypoints[0].wp.map((w) => w.pos);
    const updatedProfile = await profileOf([newCoords]);
    assert.equal(lowClearanceCount(updatedProfile), 0);
  });

  it('enforces max climb/descent slope on cliffs during terrain follow (fixed-wing safe)', async () => {
    // Cliff drop: wp0 at 0 m (ground 200 m), wp1 at ~111 m (ground 100 m -> 100 m drop in 111 m!)
    const cliff = (lat) => (lat < 37.4005 ? 200 : 100);
    setTerrainProvider(provider(cliff));
    const coords = [
      [37.4, -6.0, 20], // flight 220 m (20 m AGL)
      [37.401, -6.0, 20], // ~111 m north, ground 100 m
    ];
    const profile = await profileOf([coords]);
    const routes = makeRoutes([coords]);

    // Without slope limit: wp1 drops to 100 + 20 - 200 = -80 m relative (100 m drop in 111 m ≈ 42°)
    const unlimited = computeAltitudeTransform(routes, profile, {
      operation: 'setAgl',
      value: 20,
    });
    assert.equal(unlimited.updates[0].altitude, -80);

    // With 15° max slope: over ~111.3 m, max drop is ~29.8 m -> wp1 stays around -9.8 m relative (never dives 100 m!)
    const limited = computeAltitudeTransform(routes, profile, {
      operation: 'setAgl',
      value: 20,
      maxSlopeDeg: 15,
    });
    const wp1Alt = limited.updates.find((u) => u.wpIndex === 1).altitude;
    assert.ok(wp1Alt > -15 && wp1Alt < -5, `expected gentle slope altitude near -9.8 m, got ${wp1Alt}`);
  });
});

describe('Y-axis ticks anchored at WP 0 ground elevation', () => {
  it('places a grid tick exactly at anchorGround with tight padding around the data', () => {
    const { domain, ticks } = buildElevationYAxis(168, 237, 69, 190);
    assert.ok(Array.isArray(ticks) && ticks.length >= 4);
    assert.ok(ticks.includes(190), `expected ticks ${JSON.stringify(ticks)} to include 190`);
    // Tight domain (~8% padding) instead of expanding out to an extra grid step
    assert.ok(domain[0] > 160 && domain[0] < 168);
    assert.ok(domain[1] > 237 && domain[1] < 245);
    assert.ok(ticks.every((t) => t >= domain[0] && t <= domain[1]));
    // Differences from anchorGround should all be clean multiples of the same step (20 m here)
    const step = ticks[1] - ticks[0];
    assert.equal(step, 20);
    assert.ok(ticks.every((t) => Math.abs((t - 190) % step) < 1e-9));
  });

  it('falls back to unanchored domain when anchorGround is null', () => {
    const { domain, ticks } = buildElevationYAxis(100, 150, 50, null);
    assert.equal(ticks, undefined);
    assert.deepEqual(domain, [96, 154]);
  });
});

describe('surface vehicles (USV / UGV) in elevation profile', () => {
  it('anchors waypoints to terrain elevation without flagging low clearance or high AGL', () => {
    const item = profileItem(
      {
        name: 'T1',
        color: '#2196f3',
        data: [
          { rt: 0, wp: 0, length: 0, terrain_elevation: 120, h: 0 },
          { rt: 0, seg: 0, f: 0.5, length: 50, terrain_elevation: 165, h: 0 },
          { rt: 0, wp: 1, length: 100, terrain_elevation: 210, h: 0 },
        ],
        summary: { altitudeRef: 'relative', homeElevation: 120 },
        minClearance: 5,
        metaKey: 'k1',
        isSurface: true,
      },
      [0, 0],
    );
    assert.deepEqual(lowClearancePoints([item]), []);
    assert.deepEqual(highAltitudePoints([item]), []);
    assert.deepEqual(
      item.data.map((p) => p.flight),
      [120, 165, 210],
    );
    assert.equal(item.data[0].uavheight, '120.0');
    assert.equal(item.data[2].uavheight, '210.0');
    assert.equal(item.data[0].surface, true);
  });

  it('falls back to 0 m (sea level) when DEM has no terrain data over open water (USV)', () => {
    const item = profileItem(
      {
        name: 'T1',
        color: '#f44336',
        data: [
          { rt: 0, wp: 0, length: 0, terrain_elevation: null, h: 0 },
          { rt: 0, wp: 1, length: 500, terrain_elevation: null, h: 0 },
        ],
        summary: { altitudeRef: 'relative', homeElevation: null },
        minClearance: 5,
        metaKey: 'k2',
        isSurface: true,
      },
      [0, 0],
    );
    assert.deepEqual(lowClearancePoints([item]), []);
    assert.deepEqual(highAltitudePoints([item]), []);
    assert.deepEqual(
      item.data.map((p) => p.flight),
      [0, 0],
    );
    assert.equal(item.data[0].uavheight, '0.0');
    assert.equal(item.data[1].uavheight, '0.0');
  });
});
