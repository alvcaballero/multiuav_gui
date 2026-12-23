import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  separationProblems,
  terrainProblems,
  terrainClearanceOf,
  DEFAULT_TERRAIN_CLEARANCE_M,
} from '../../models/mission/missionSafety.js';
import { missionProblems, PROBLEM_LEVEL } from '../../models/mission/missionValidator.js';
import { createTerrainProvider, PROVIDERS } from '../../models/terrain/terrainProvider.js';
import { createOpentopodataProvider } from '../../models/terrain/providers/opentopodata.js';

// What the whole mission does in the air, before it flies: separation between UAVs and clearance over the
// terrain (models/mission/missionSafety.js). Positions are geodetic [lat, lng, height]; no network, no DB.

// Flat ground at 100 m with a 220 m wide ridge at 140 m between lat 37.4030 and 37.4050.
const RIDGE = (lat) => (lat >= 37.403 && lat <= 37.405 ? 140 : 100);
const providerOf = (elevationAt, { reason = null } = {}) => {
  const calls = [];
  return {
    name: 'fake',
    calls,
    async elevations(points) {
      calls.push(points);
      return { elevations: points.map((p) => elevationAt(p.lat, p.lng)), reason };
    },
  };
};

// One UAV flying north over the ridge, `h` m over its takeoff point.
const northbound = (h, extra = {}) => ({
  task_id: 'T1',
  device: 'uav_1',
  depends_on: [],
  wp: [{ pos: [37.4, -6.0, h] }, { pos: [37.408, -6.0, h] }],
  ...extra,
});
const aerial = () => true;
const terrainOf = (tasks, provider, options = {}) => terrainProblems(tasks, { provider, isAerial: aerial, ...options });
const errors = (problems) => problems.filter((p) => p.level === PROBLEM_LEVEL.ERROR);
const warnings = (problems) => problems.filter((p) => p.level === PROBLEM_LEVEL.WARNING);

describe('terrain clearance', () => {
  test('flat ground, 30 m up: nothing to say', async () => {
    assert.deepEqual(await terrainOf([northbound(30)], providerOf(() => 100)), []);
  });

  test('a ridge on the leg that is higher than the UAV is an ERROR located on that leg', async () => {
    const problems = await terrainOf([northbound(30)], providerOf(RIDGE));
    assert.equal(problems.length, 1);
    const [p] = problems;
    assert.equal(p.level, PROBLEM_LEVEL.ERROR);
    assert.equal(p.field, 'terrain');
    assert.equal(p.task, 'T1');
    assert.equal(p.device, 'uav_1');
    assert.equal(p.wp, 0, 'the leg wp 1 → wp 2');
    assert.match(p.message, /10\.0 m INSIDE the terrain/); // 100 (home) + 30 − 140
  });

  test('a UAV that clears the ridge by more than the minimum is fine, and one that does not is not', async () => {
    assert.deepEqual(await terrainOf([northbound(80)], providerOf(RIDGE)), []); // 40 m over the ridge
    assert.equal(errors(await terrainOf([northbound(80)], providerOf(RIDGE), { minClearance: 50 })).length, 1);
    const [p] = await terrainOf([northbound(42)], providerOf(RIDGE)); // 2 m over: under the default 5
    assert.match(p.message, /2\.0 m over the terrain/);
    assert.match(p.message, /minimum clearance of 5 m/);
  });

  test('relative heights are over the takeoff point: a high takeoff lifts the whole route', async () => {
    // takeoff on a 400 m plateau, flying 30 m over it: over a 140 m ridge that is 290 m of clearance
    const plateau = (lat) => (lat < 37.4001 ? 400 : RIDGE(lat));
    assert.deepEqual(await terrainOf([northbound(30)], providerOf(plateau)), []);
  });

  test('an amsl task is compared with the ground as is', async () => {
    const amsl = (h) => northbound(h, { altitude_ref: 'amsl' });
    assert.deepEqual(await terrainOf([amsl(200)], providerOf(RIDGE)), []);
    assert.equal(errors(await terrainOf([amsl(139)], providerOf(RIDGE))).length, 1);
  });

  test('only aerial tasks are checked', async () => {
    const provider = providerOf(RIDGE);
    const boat = { ...northbound(0), device: 'usv_1' };
    const problems = await terrainProblems([boat], { provider, isAerial: (t) => t.device !== 'usv_1' });
    assert.deepEqual(problems, []);
    assert.equal(provider.calls.length, 0, 'the provider is not even asked');
  });

  test('no elevation data is a WARNING that says it was NOT checked, never a pass', async () => {
    const none = createTerrainProvider('none');
    const problems = await terrainOf([northbound(30)], none);
    assert.equal(errors(problems).length, 0);
    assert.equal(problems.length, 1);
    assert.equal(problems[0].level, PROBLEM_LEVEL.WARNING);
    assert.match(problems[0].message, /terrain was NOT checked: .*disabled/);
  });

  test('part of the points without data: the rest are checked and the warning says how many', async () => {
    const patchy = (lat) => (lat > 37.406 ? null : RIDGE(lat));
    const problems = await terrainOf([northbound(30)], providerOf(patchy, { reason: 'opentopodata has no data' }));
    assert.equal(errors(problems).length, 1, 'the ridge is still found');
    const [warning] = warnings(problems);
    assert.match(warning.message, /NOT checked: opentopodata has no data \(\d+ of \d+ points have no elevation/);
  });

  test('a provider that throws is a warning too', async () => {
    const broken = {
      name: 'broken',
      async elevations() {
        throw new Error('boom');
      },
    };
    const problems = await terrainOf([northbound(30)], broken);
    assert.deepEqual(
      problems.map((p) => [p.level, p.field]),
      [[PROBLEM_LEVEL.WARNING, 'terrain']]
    );
    assert.match(problems[0].message, /boom/);
  });

  test('one request per mission, however long the route', async () => {
    const provider = providerOf(() => 100);
    const far = northbound(30, { wp: [{ pos: [37.0, -6.0, 30] }, { pos: [37.2, -6.0, 30] }] }); // ~22 km
    await terrainOf([far], provider);
    assert.equal(provider.calls.length, 1);
    assert.ok(provider.calls[0].length <= 310, `${provider.calls[0].length} points`);
  });

  test('only the worst legs are listed, then a count', async () => {
    const wps = Array.from({ length: 9 }, (_, i) => ({ pos: [37.4 + i * 0.0001, -6.0 + i * 0.0001, 1] }));
    const problems = await terrainOf([northbound(1, { wp: wps })], providerOf(() => 100), { minClearance: 5 });
    // flat ground, 1 m over the takeoff: all 8 legs are under 5 m
    assert.equal(errors(problems).length, 6);
    assert.match(problems.at(-1).message, /and 3 more legs/);
  });
});

describe('min_terrain_clearance of the mission', () => {
  test('defaults to 5 m', () => {
    assert.equal(DEFAULT_TERRAIN_CLEARANCE_M, 5);
    assert.deepEqual(terrainClearanceOf({}), { clearance: 5, problems: [] });
  });
  test('the mission can set it, 0 included', () => {
    assert.equal(terrainClearanceOf({ min_terrain_clearance: 12 }).clearance, 12);
    assert.equal(terrainClearanceOf({ min_terrain_clearance: 0 }).clearance, 0);
  });
  test('a bad value is an ERROR, not a silent default', () => {
    for (const bad of [-1, 'ten', Number.NaN, {}]) {
      const { problems } = terrainClearanceOf({ min_terrain_clearance: bad });
      assert.equal(problems.length, 1, JSON.stringify(bad));
      assert.equal(problems[0].level, PROBLEM_LEVEL.ERROR);
      assert.equal(problems[0].field, 'min_terrain_clearance');
    }
  });
});

describe('separation between UAVs, as a mission problem', () => {
  // two UAVs crossing over (37.4, -6.0) at 30 m, ~50 m from it each: they get there together
  const cross = (secondDependsOn = []) => [
    { task_id: 'T1', device: 'uav_1', depends_on: [], wp: [{ pos: [37.4, -6.000566, 30] }, { pos: [37.4, -5.999434, 30] }] },
    { task_id: 'T2', device: 'uav_2', depends_on: secondDependsOn, wp: [{ pos: [37.399551, -6.0, 30] }, { pos: [37.400449, -6.0, 30] }] },
  ];

  test('a simultaneous crossing is an ERROR on the first task, naming the other', () => {
    const problems = separationProblems(cross());
    assert.equal(problems.length, 1);
    const [p] = problems;
    assert.equal(p.level, PROBLEM_LEVEL.ERROR);
    assert.equal(p.field, 'separation');
    assert.equal(p.task, 'T1');
    assert.equal(p.device, 'uav_1');
    assert.match(p.message, /too close to T2 \(uav_2\)/);
  });

  test('the same crossing, one after the other (depends_on), is nothing', () => {
    assert.deepEqual(separationProblems(cross(['T1'])), []);
  });

  test('a single UAV has nobody to separate from', () => {
    const [t1, t2] = cross();
    assert.deepEqual(separationProblems([t1, { ...t2, device: 'uav_1', depends_on: ['T1'] }]), []);
  });

  test('positions that are not geodetic are a warning, not a silent pass', () => {
    const local = cross().map((t) => ({ ...t, wp: t.wp.map((w, i) => ({ pos: [i * 100, 0, 30] })) }));
    const [p] = separationProblems(local);
    assert.equal(p.level, PROBLEM_LEVEL.WARNING);
    assert.match(p.message, /NOT checked/);
  });
});

describe('missionProblems runs both checks', () => {
  const DEVICES = {
    x500_1: { id: 901, name: 'x500_1', category: 'px4_mavlink', protocol: 'mavlink', deviceModel: 'x500', attributes: { systemId: 1 } },
    x500_2: { id: 902, name: 'x500_2', category: 'px4_mavlink', protocol: 'mavlink', deviceModel: 'x500', attributes: { systemId: 2 } },
  };
  const findDevice = async (name) => DEVICES[name] ?? null;
  const only = (problems, field) => problems.filter((p) => p.field === field);
  const mission = (tasks, extra = {}) => ({ tasks, ...extra });
  const north = (h, device = 'x500_1', id = 'T1') => ({ task_id: id, device, depends_on: [], wp: [{ pos: [37.4, -6.0, h] }, { pos: [37.408, -6.0, h] }] });

  test('a ridge in the way blocks the mission (ok: false)', async () => {
    const { ok, problems } = await missionProblems(mission([north(30)]), findDevice, undefined, { terrain: providerOf(RIDGE) });
    assert.equal(ok, false);
    assert.equal(only(errors(problems), 'terrain').length, 1);
  });

  test('the mission sets its own clearance: 40 m over the ridge passes the default, not 50', async () => {
    const terrain = providerOf(RIDGE);
    const fine = await missionProblems(mission([north(80)]), findDevice, undefined, { terrain });
    assert.equal(only(errors(fine.problems), 'terrain').length, 0);
    const strict = await missionProblems(mission([north(80)], { min_terrain_clearance: 50 }), findDevice, undefined, { terrain });
    assert.equal(strict.ok, false);
  });

  test('without elevation the mission still loads, with the warning', async () => {
    const { ok, problems } = await missionProblems(mission([north(30)]), findDevice, undefined, { terrain: createTerrainProvider('none') });
    assert.equal(ok, true);
    assert.match(only(warnings(problems), 'terrain')[0].message, /NOT checked/);
  });

  test('no terrain provider given: the terrain is not even looked at', async () => {
    const { problems } = await missionProblems(mission([north(30)]), findDevice);
    assert.equal(only(problems, 'terrain').length, 0);
  });

  test('two UAVs crossing at the same time block the mission, in sequence they do not', async () => {
    const t1 = { task_id: 'T1', device: 'x500_1', depends_on: [], wp: [{ pos: [37.4, -6.000566, 30] }, { pos: [37.4, -5.999434, 30] }] };
    const t2 = (dep) => ({ task_id: 'T2', device: 'x500_2', depends_on: dep, wp: [{ pos: [37.399551, -6.0, 30] }, { pos: [37.400449, -6.0, 30] }] });
    const together = await missionProblems(mission([t1, t2([])]), findDevice);
    assert.equal(together.ok, false);
    assert.equal(only(errors(together.problems), 'separation').length, 1);
    const apart = await missionProblems(mission([t1, t2(['T1'])]), findDevice);
    assert.equal(only(apart.problems, 'separation').length, 0);
  });
});

describe('the terrain provider factory', () => {
  test('knows opentopodata and none, and says what else it knows when the name is wrong', () => {
    assert.deepEqual(Object.keys(PROVIDERS).sort(), ['none', 'opentopodata']);
    assert.equal(createTerrainProvider('none').name, 'none');
    assert.equal(createTerrainProvider('opentopodata').name, 'opentopodata');
    assert.throws(() => createTerrainProvider('geotiff'), /Unknown terrain provider 'geotiff'. Known: opentopodata, none/);
  });

  test('none answers null for every point, with its reason: never 0', async () => {
    const { elevations, reason } = await createTerrainProvider('none').elevations([{ lat: 1, lng: 2 }, { lat: 3, lng: 4 }]);
    assert.deepEqual(elevations, [null, null]);
    assert.match(reason, /disabled/);
  });
});

describe('the opentopodata provider', () => {
  const points = (n) => Array.from({ length: n }, (_, i) => ({ lat: 37 + i / 1000, lng: -6 }));
  const answering = (handler) => {
    const urls = [];
    const fetchImpl = async (url) => {
      urls.push(url);
      return { status: 200, json: async () => handler(new URL(url).searchParams.get('locations').split('|')) };
    };
    return { urls, fetchImpl };
  };

  test('asks "lat,lng|lat,lng" and keeps the order', async () => {
    const { urls, fetchImpl } = answering((locs) => ({ results: locs.map((l, i) => ({ elevation: 100 + i })) }));
    const provider = createOpentopodataProvider({ fetchImpl, intervalMs: 0 });
    const { elevations, reason } = await provider.elevations(points(3));
    assert.deepEqual(elevations, [100, 101, 102]);
    assert.equal(reason, null);
    assert.match(urls[0], /locations=37,-6\|37\.001,-6\|37\.002,-6/);
  });

  test('splits a big batch in requests of at most 99 points', async () => {
    const { urls, fetchImpl } = answering((locs) => ({ results: locs.map(() => ({ elevation: 1 })) }));
    const { elevations } = await createOpentopodataProvider({ fetchImpl, intervalMs: 0 }).elevations(points(250));
    assert.equal(urls.length, 3);
    assert.equal(elevations.length, 250);
    assert.ok(elevations.every((e) => e === 1));
  });

  test('a point without data stays null (not 0) and the reason says so', async () => {
    const { fetchImpl } = answering((locs) => ({ results: locs.map((_, i) => ({ elevation: i === 1 ? null : 5 })) }));
    const { elevations, reason } = await createOpentopodataProvider({ fetchImpl, intervalMs: 0 }).elevations(points(3));
    assert.deepEqual(elevations, [5, null, 5]);
    assert.match(reason, /no data for 1 of 3 points/);
  });

  test('an error answer or an unreachable API gives null for the whole chunk, with the reason', async () => {
    const refused = createOpentopodataProvider({ fetchImpl: answering(() => ({ error: 'Invalid location' })).fetchImpl, intervalMs: 0 });
    const a = await refused.elevations(points(2));
    assert.deepEqual(a.elevations, [null, null]);
    assert.match(a.reason, /Invalid location/);

    const down = createOpentopodataProvider({
      fetchImpl: async () => {
        throw new Error('ECONNREFUSED');
      },
      intervalMs: 0,
    });
    const b = await down.elevations(points(2));
    assert.deepEqual(b.elevations, [null, null]);
    assert.match(b.reason, /unreachable \(ECONNREFUSED\)/);
  });
});
