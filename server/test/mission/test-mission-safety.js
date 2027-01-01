import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  separationProblems,
  terrainProblems,
  terrainClearanceOf,
  DEFAULT_TERRAIN_CLEARANCE_M,
} from '../../models/mission/missionSafety.js';
import { missionProblems, missionTerrainProblems, PROBLEM_LEVEL } from '../../models/mission/missionValidator.js';
import { unverifiedOf } from '../../models/mission/preflight.js';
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

  test('a simultaneous crossing is an ERROR on the first task, naming the other', async () => {
    const problems = await separationProblems(cross());
    assert.equal(problems.length, 1);
    const [p] = problems;
    assert.equal(p.level, PROBLEM_LEVEL.ERROR);
    assert.equal(p.field, 'separation');
    assert.equal(p.task, 'T1');
    assert.equal(p.device, 'uav_1');
    assert.match(p.message, /too close to T2 \(uav_2\)/);
  });

  test('the same crossing, one after the other (depends_on), is nothing', async () => {
    assert.deepEqual(await separationProblems(cross(['T1'])), []);
  });

  test('a single UAV has nobody to separate from', async () => {
    const [t1, t2] = cross();
    assert.deepEqual(await separationProblems([t1, { ...t2, device: 'uav_1', depends_on: ['T1'] }]), []);
  });

  test('positions that are not geodetic are a warning, not a silent pass', async () => {
    const local = cross().map((t) => ({ ...t, wp: t.wp.map((w, i) => ({ pos: [i * 100, 0, 30] })) }));
    const [p] = await separationProblems(local);
    assert.equal(p.level, PROBLEM_LEVEL.WARNING);
    assert.match(p.message, /NOT checked/);
  });

  describe('counting the height of each takeoff', () => {
    /** The same crossing, uav_1 at `h1` and uav_2 at `h2` over their takeoffs. */
    const crossAt = (h1, h2, extra = {}) =>
      cross().map((t, i) => ({ ...t, ...extra, wp: t.wp.map(({ pos }) => ({ pos: [pos[0], pos[1], i === 0 ? h1 : h2] })) }));
    // uav_1 takes off to the west, uav_2 to the south; `rise` = how much higher the ground of uav_2 is.
    const stepped = (rise) => providerOf((lat) => (lat < 37.3997 ? 100 + rise : 100));

    test('60 m and 30 m over takeoffs 30 m apart in height are the SAME height: an ERROR', async () => {
      assert.deepEqual(await separationProblems(crossAt(60, 30)), [], 'what the check used to say');
      const problems = await separationProblems(crossAt(60, 30), { terrain: stepped(30) });
      assert.deepEqual(problems.map((p) => [p.level, p.field, p.task]), [[PROBLEM_LEVEL.ERROR, 'separation', 'T1']]);
    });

    test('the same number over takeoffs 30 m apart in height is not a conflict', async () => {
      assert.deepEqual(await separationProblems(crossAt(30, 30), { terrain: stepped(30) }), []);
      assert.equal((await separationProblems(crossAt(30, 30), { terrain: stepped(0) })).length, 1);
    });

    test('a later task counts the ground where the one before ended, not the first takeoff', async () => {
      const [t1, t2] = crossAt(60, 30);
      // Before crossing, uav_2 flies from ground at 100 m to ground at 130 m, and lands there: its 30 m are uav_1's 60 m
      const before = { task_id: 'T0', device: 'uav_2', depends_on: [], wp: [{ pos: [37.42, -6, 30] }, { pos: [37.38, -6, 30] }] };
      const mission = (mode_landing) => [{ ...t1, depends_on: ['T0'] }, { ...t2, depends_on: ['T0'] }, { ...before, params: { mode_landing } }];
      const separation = (mode) => separationProblems(mission(mode), { terrain: stepped(30) });
      assert.deepEqual(errors(await separation(2)).map((p) => p.task), ['T1']);
      assert.deepEqual(await separation(1), [], 'it went back to its first takeoff');
    });

    test('a height over the sea is compared as is with a relative one', async () => {
      const [t1, t2] = crossAt(160, 30);
      const mixed = [{ ...t1, altitude_ref: 'amsl' }, t2];
      assert.equal(errors(await separationProblems(mixed, { terrain: stepped(30) })).length, 1);
      assert.deepEqual(await separationProblems(mixed, { terrain: stepped(0) }), []);
    });

    test('an unknown ground is a warning, never a pass, and what is known is still checked', async () => {
      const blind = providerOf((lat) => (lat < 37.3997 ? null : 100), { reason: 'no data' });
      const [p, ...rest] = await separationProblems(crossAt(60, 30), { terrain: blind });
      assert.deepEqual(rest, []);
      assert.equal(p.level, PROBLEM_LEVEL.WARNING);
      assert.match(p.message, /was NOT checked in height between uav_1, uav_2.*no data/);
      assert.deepEqual(unverifiedOf([p]), [p], 'so the mission does not take off on its own');

      const same = await separationProblems(crossAt(30, 30), { terrain: blind });
      assert.deepEqual(same.map((q) => q.level).sort(), [PROBLEM_LEVEL.ERROR, PROBLEM_LEVEL.WARNING]);
    });

    test('a provider that throws is that warning too', async () => {
      const broken = { name: 'broken', elevations: async () => Promise.reject(new Error('boom')) };
      const [p] = await separationProblems(crossAt(60, 30), { terrain: broken });
      assert.match(p.message, /NOT checked in height.*boom/);
    });

    test('the ground is only asked for when it can matter', async () => {
      const provider = stepped(30);
      const [t1, t2] = crossAt(60, 30);
      const away = { ...t2, wp: t2.wp.map(({ pos }) => ({ pos: [pos[0], pos[1] + 0.01, pos[2]] })) };
      assert.deepEqual(await separationProblems([t1, away], { terrain: provider }), [], 'routes that never come close');
      const home = t1.wp[0].pos;
      const together = [t1, { ...t2, wp: [{ pos: [home[0], home[1], 30] }, ...t2.wp] }];
      await separationProblems(together, { terrain: provider });
      assert.equal(provider.calls.length, 0, 'nor when both take off from the same place');
    });

    test('three drones: only the pair with no ground is left unchecked', async () => {
      const [t1, t2] = crossAt(60, 30);
      // uav_3 flies next to uav_1 from a place with no elevation data.
      const t3 = { ...t1, task_id: 'T3', device: 'uav_3', wp: [{ pos: [37.41, -6, 60] }, ...t1.wp] };
      const provider = providerOf((lat) => (lat > 37.405 ? null : lat < 37.3997 ? 130 : 100));
      const problems = await separationProblems([t1, t2, t3], { terrain: provider });
      assert.ok(errors(problems).some((p) => p.task === 'T1' && /T2/.test(p.message)));
      assert.match(warnings(problems)[0].message, /uav_3/);
    });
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

  test('px4_ros2 is judged like px4_mavlink: a second task is over the ground where the first one ended', async () => {
    // T1 climbs from 100 m ground to a plateau at 150 m and lands there; T2 flies over it, 20 m over its takeoff
    const plateau = providerOf((lat) => (lat > 37.4015 ? 150 : 100));
    const tasks = (mode_landing) => [
      { task_id: 'T1', device: 'x500', depends_on: [], params: { mode_landing }, wp: [{ pos: [37.4, -6, 80] }, { pos: [37.402, -6, 80] }] },
      { task_id: 'T2', device: 'x500', depends_on: ['T1'], wp: [{ pos: [37.404, -6, 20] }, { pos: [37.406, -6, 20] }] },
    ];
    const terrainOver = async (category, mode_landing) => {
      const find = async (name) => ({ ...DEVICES.x500_1, name, category, protocol: category === 'px4_ros2' ? 'ros' : 'mavlink' });
      const { problems } = await missionProblems(mission(tasks(mode_landing)), find, undefined, { terrain: plateau });
      const alone = await missionTerrainProblems(mission(tasks(mode_landing)), find, { terrain: plateau });
      assert.deepEqual(only(problems, 'terrain'), alone);
      return alone.map((p) => [p.level, p.task]);
    };
    for (const category of ['px4_mavlink', 'px4_ros2']) {
      assert.deepEqual(await terrainOver(category, 2), [], category);
      assert.deepEqual(await terrainOver(category, 1), [[PROBLEM_LEVEL.ERROR, 'T2']], `${category}: back at its first takeoff`);
    }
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

  test('two callers at once are paced too: the limit is the server`s, not one batch`s', async () => {
    const at = [];
    const { fetchImpl } = answering((locs) => ({ results: locs.map(() => ({ elevation: 1 })) }));
    const provider = createOpentopodataProvider({
      fetchImpl: (url) => {
        at.push(performance.now());
        return fetchImpl(url);
      },
      intervalMs: 40,
    });
    const [a, b, c] = points(3); // different places: the same one would come from memory
    await Promise.all([provider.elevations([a]), provider.elevations([b])]);
    await provider.elevations([c]);
    assert.equal(at.length, 3);
    for (const i of [1, 2]) assert.ok(at[i] - at[i - 1] >= 30, `${at[i] - at[i - 1]} ms`);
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

  test('a place already answered is not asked again, "no data" included; a repeated one is asked once', async () => {
    const { urls, fetchImpl } = answering((locs) => ({ results: locs.map((_, i) => ({ elevation: i === 1 ? null : 5 })) }));
    const provider = createOpentopodataProvider({ fetchImpl, intervalMs: 0 });
    const [a, b, c] = points(3);
    assert.deepEqual((await provider.elevations([a, b, a])).elevations, [5, null, 5]);
    assert.match(urls[0], /locations=37,-6\|37\.001,-6$/);

    const again = await provider.elevations([b, a]);
    assert.deepEqual(again.elevations, [null, 5]);
    assert.match(again.reason, /no data for 1 of 2 points/);
    assert.equal(urls.length, 1);

    await provider.elevations([a, b, c]);
    assert.match(urls[1], /locations=37\.002,-6$/);
  });

  test('the same route asked twice at once is one request: the second one finds the answer on its turn', async () => {
    const { urls, fetchImpl } = answering((locs) => ({ results: locs.map(() => ({ elevation: 7 })) }));
    const provider = createOpentopodataProvider({ fetchImpl, intervalMs: 40 });
    const answers = await Promise.all([provider.elevations(points(3)), provider.elevations(points(3))]);
    assert.equal(urls.length, 1);
    for (const { elevations, reason } of answers) {
      assert.deepEqual(elevations, [7, 7, 7]);
      assert.equal(reason, null);
    }
  });

  test('a failure is not kept: the next call asks again', async () => {
    let up = false;
    const provider = createOpentopodataProvider({
      fetchImpl: async () => {
        if (!up) throw new Error('ECONNREFUSED');
        return { status: 200, json: async () => ({ results: [{ elevation: 9 }] }) };
      },
      intervalMs: 0,
    });
    assert.deepEqual((await provider.elevations(points(1))).elevations, [null]);
    up = true;
    assert.deepEqual((await provider.elevations(points(1))).elevations, [9]);
  });

  test('an API that never answers is given up on, without trying the rest of the batch', async () => {
    let calls = 0;
    const provider = createOpentopodataProvider({
      fetchImpl: (_url, { signal }) => {
        calls += 1;
        return new Promise((_, reject) => {
          const alive = setTimeout(() => {}, 5000); // the timer of AbortSignal.timeout does not keep the process alive
          signal.addEventListener('abort', () => {
            clearTimeout(alive);
            reject(signal.reason);
          });
        });
      },
      intervalMs: 0,
      timeoutMs: 20,
    });
    const { elevations, reason } = await provider.elevations(points(250));
    assert.ok(elevations.every((e) => e === null));
    assert.match(reason, /unreachable \(no answer in 0\.02 s\)/);
    assert.equal(calls, 1);
  });

  describe('the sea', () => {
    // What the API answers (2026-12-31): eudem25m has no sea, and mapzen gives the depth of the bottom.
    const bottom = (elevation) => answering((locs) => ({ results: locs.map(() => ({ dataset: 'mapzen', elevation })) }));
    const at = async (point, elevation, url) => {
      const { fetchImpl } = bottom(elevation);
      return (await createOpentopodataProvider({ fetchImpl, intervalMs: 0, url }).elevations([point])).elevations[0];
    };
    const ATLANTIC = { lat: 36.5, lng: -7.5 };

    test('is at 0 m, never at the depth of its bottom', async () => {
      assert.equal(await at(ATLANTIC, -664), 0);
    });

    test('land the first dataset does not have keeps its height', async () => {
      assert.equal(await at({ lat: -33.45, lng: -70.6 }, 596), 596);
    });

    test('below 0 where it may be land under the sea level is unknown, not 0', async () => {
      assert.equal(await at({ lat: 31.5, lng: 35.48 }, -430), null); // Dead Sea
      assert.equal(await at(ATLANTIC, -664, 'http://localhost:5000/v1/mapzen'), null); // no eudem25m to say it is not land
    });

    test('land below the sea level that eudem25m does have is left as it is', async () => {
      const { fetchImpl } = answering((locs) => ({ results: locs.map(() => ({ dataset: 'eudem25m', elevation: -4.2 })) }));
      const { elevations } = await createOpentopodataProvider({ fetchImpl, intervalMs: 0 }).elevations([{ lat: 52.3, lng: 4.75 }]);
      assert.deepEqual(elevations, [-4.2]);
    });
  });

  test('asks the server it is given, and does not pace one that is not the public API', async () => {
    const { urls, fetchImpl } = answering((locs) => ({ results: locs.map(() => ({ elevation: 1 })) }));
    const provider = createOpentopodataProvider({ fetchImpl, url: 'http://localhost:5000/v1/eudem25m,mapzen' });
    const start = performance.now();
    await provider.elevations(points(250));
    assert.equal(urls.length, 3);
    assert.ok(urls.every((u) => u.startsWith('http://localhost:5000/v1/eudem25m,mapzen?locations=')));
    assert.ok(performance.now() - start < 1000);
  });
});
