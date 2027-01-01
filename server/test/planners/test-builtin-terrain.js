import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { planNearestNeighbor } from '../../models/planners/builtin/nearestNeighbor.js';
import { planOverTerrain } from '../../models/planners/builtin/terrainFollow.js';
import { missionProblems } from '../../models/mission/missionValidator.js';

// The heights of the builtin planner over the real ground. The ground here is a function of the meters east of the base.

const LAT = 37;
const LON = -6;
const M_PER_DEG = 111195;
const COS = Math.cos((LAT * Math.PI) / 180);
const at = (east) => ({ latitude: LAT, longitude: LON + east / (M_PER_DEG * COS) });
const eastOf = (lng) => (lng - LON) * M_PER_DEG * COS;

const HEIGHT = 30;
const SEA_LEVEL = 100; // the ground at the base: a relative height that forgets to subtract it stands out
const provider = (ground, reason = null) => ({
  elevations: async (points) => ({ elevations: points.map(({ lng }) => ground(eastOf(lng))), reason }),
});
const flat = () => SEA_LEVEL;
const slope = (grade) => (x) => SEA_LEVEL + x * grade;
/** A hill of `top` meters, 100 m wide each way, its summit `x0` meters east. */
const hill = (x0, top) => (x) => SEA_LEVEL + Math.max(0, top * (1 - Math.abs(x - x0) / 100));

const request = ({ targets = [100, 250, 400], line = false, device = {}, ...rest } = {}) => ({
  id: 1,
  name: 'm',
  case: 4,
  targetType: line ? 'path' : 'object',
  locations: line
    ? [{ name: 'line', items: targets.map(at) }]
    : targets.map((x) => ({ name: `t${x}`, items: [at(x)] })),
  devices: [{ id: 'uav_1', settings: { base: [LAT, LON, 1], security_height: HEIGHT }, ...device }],
  ...rest,
});

const heights = (task) => task.wp.map((w) => w.pos[2]);
const added = (task) => task.wp.filter((w) => w.notes === 'follow the terrain');
const near = (actual, expected, margin, message) =>
  assert.ok(Math.abs(actual - expected) <= margin, `${message ?? ''} ${actual} is not ${expected} ± ${margin}`);

/** The clearance over the ground every 5 m of the route, from the climb on. */
function clearances(task, ground) {
  const takeoff = ground(eastOf(task.wp[0].pos[1]));
  const route = task.wp.slice(1);
  return route.slice(1).flatMap((b, i) => {
    const a = route[i];
    const [xa, xb] = [eastOf(a.pos[1]), eastOf(b.pos[1])];
    const steps = Math.max(1, Math.ceil(Math.abs(xb - xa) / 5));
    return Array.from({ length: steps + 1 }, (_, s) => {
      const f = s / steps;
      return takeoff + a.pos[2] + (b.pos[2] - a.pos[2]) * f - ground(xa + (xb - xa) * f);
    });
  });
}

const validate = (tasks, ground) =>
  missionProblems(
    { tasks },
    async (name) => ({ id: 1, name, category: 'px4_ros2', deviceModel: 'x500', attributes: {} }),
    undefined,
    { terrain: provider(ground) }
  );

describe('the builtin follows the terrain', () => {
  test('over flat ground it is the plan of always', async () => {
    const plan = await planOverTerrain(request(), provider(flat));
    assert.deepEqual(plan, planNearestNeighbor(request()));
    assert.deepEqual(plan.warnings, []);
  });

  for (const grade of [0.1, -0.1]) {
    test(`on a ${grade * 100} % slope every target is flown at the height asked over ITS ground`, async () => {
      const { tasks } = await planOverTerrain(request(), provider(slope(grade)));
      const [task] = tasks;
      const [takeoff, climb] = task.wp;
      assert.deepEqual([takeoff.pos[2], climb.pos[2]], [5, HEIGHT], 'over the ground it leaves from');
      for (const target of task.wp.filter((w) => w.target_id))
        near(target.pos[2], HEIGHT + eastOf(target.pos[1]) * grade, 0.1);
      assert.equal(task.wp.at(-1).pos[2], HEIGHT, 'back over the base');
      assert.deepEqual(added(task), [], 'an even slope needs no more waypoints');
    });
  }

  test('the plan of a slope that used to be refused passes the validator', async () => {
    const ground = slope(0.1);
    const errorsOf = async (tasks) => (await validate(tasks, ground)).problems.filter((p) => p.level === 'error');
    assert.notDeepEqual(await errorsOf(planNearestNeighbor(request()).tasks), [], 'the heights over flat ground hit it');
    const { tasks } = await planOverTerrain(request(), provider(ground));
    assert.deepEqual(await errorsOf(tasks), []);
  });

  test('a hill between two waypoints is flown over, also on the way back', async () => {
    const ground = hill(300, 60);
    const { tasks } = await planOverTerrain(request({ targets: [600] }), provider(ground));
    const [task] = tasks;
    const target = task.wp.findIndex((w) => w.target_id);
    const extra = task.wp.map((w, i) => (w.notes === 'follow the terrain' ? i : -1)).filter((i) => i >= 0);
    assert.ok(extra.some((i) => i < target) && extra.some((i) => i > target), 'both ways');
    // The tolerance (5 m) plus what a pointed summit may rise between two samples: half of 25 m at 60 %.
    const lowest = Math.min(...clearances(task, ground));
    assert.ok(lowest >= HEIGHT - 5 - 7.5, `${lowest}`);
    for (const wp of added(task)) {
      assert.equal(wp.type, 'waypoint');
      assert.equal(wp.action, undefined, 'no photo there');
      assert.equal(wp.target_id, undefined, 'nor a target of the coverage');
    }
    assert.deepEqual((await validate(tasks, ground)).problems.filter((p) => p.level === 'error'), []);
  });

  test('a valley is followed along a line, and flown over on the way to a target', async () => {
    const valley = hill(300, -40);
    const alongLine = (await planOverTerrain(request({ targets: [100, 500], line: true }), provider(valley))).tasks[0];
    const line = alongLine.wp.map((w, i) => (w.target_id ? i : -1)).filter((i) => i >= 0);
    const inside = alongLine.wp.slice(line[0] + 1, line[1]);
    assert.ok(inside.length > 0 && Math.min(...inside.map((w) => w.pos[2])) < 0, 'down with the ground');

    const transit = (await planOverTerrain(request({ targets: [600] }), provider(valley))).tasks[0];
    assert.deepEqual(added(transit), []);
  });

  test('an added waypoint keeps the speed of its leg', async () => {
    const missionProfile = { params: {}, actions: {}, waypointParams: { speed: { type: 'number', min: 1, max: 20 } } };
    const settings = { base: [LAT, LON, 1], security_height: HEIGHT, inspection_speed: 7 };
    const { tasks } = await planOverTerrain(
      request({ targets: [100, 500], line: true, device: { settings, missionProfile } }),
      provider(hill(300, 60))
    );
    const last = tasks[0].wp.findLastIndex((w) => w.target_id);
    const onTheLine = tasks[0].wp.slice(3, last);
    assert.ok(onTheLine.length > 0);
    for (const wp of onTheLine) assert.equal(wp.speed, 7);
  });

  test('it takes off where the drone stands, measures from that ground and goes back to the base', async () => {
    const ground = slope(0.1);
    const { tasks } = await planOverTerrain(request({ targets: [200], device: { start: at(40) } }), provider(ground));
    const [takeoff, climb, target] = tasks[0].wp;
    for (const wp of [takeoff, climb]) near(eastOf(wp.pos[1]), 40, 0.01);
    near(target.pos[2], HEIGHT + 16, 0.1, '160 m further up the slope');
    const back = tasks[0].wp.at(-1);
    near(eastOf(back.pos[1]), 0, 0.01);
    near(back.pos[2], HEIGHT - 4, 0.1);
  });

  test('two drones are each measured from their own takeoff', async () => {
    const devices = [0, 1000].map((x, i) => ({
      id: `uav_${i}`,
      settings: { base: [LAT, at(x).longitude, i], security_height: HEIGHT },
    }));
    const { tasks } = await planOverTerrain(request({ targets: [100, 900], devices }), provider(slope(0.1)));
    assert.equal(tasks.length, 2);
    for (const task of tasks) assert.equal(task.wp[1].pos[2], HEIGHT);
  });

  test('heights some vehicles refuse are said', async () => {
    const warningsOf = async (grade) => (await planOverTerrain(request(), provider(slope(grade)))).warnings.join('|');
    assert.match(await warningsOf(-0.1), /uav_1: to follow the ground it flies from -10 to 30 m over its takeoff/);
    assert.match(await warningsOf(0.3), /from 5 to 150 m over its takeoff/);
    assert.equal(await warningsOf(0.1), '');
  });

  test('the battery is counted with the heights it will fly', async () => {
    // 825 m at 10 m/s is 1.38 min, and 1.75 min with the reserve kept is 1.4: it fits only over flat ground.
    const device = { vehicle: { speeds: { mission: 10 }, battery: { flight_time_min: 1.75 } } };
    const warningsOf = async (ground) =>
      (await planOverTerrain(request({ device }), provider(ground))).warnings.filter((w) => /battery/.test(w));
    assert.deepEqual(await warningsOf(flat), []);
    assert.equal((await warningsOf(hill(200, 100))).length, 1);
  });
});

describe('the builtin without terrain', () => {
  const flatPlan = planNearestNeighbor(request()).tasks;

  test('no data: the plan over flat ground, and it says so with the reason', async () => {
    const plan = await planOverTerrain(request(), provider(() => null, 'no internet'));
    assert.deepEqual(plan.tasks, flatPlan);
    assert.equal(plan.warnings.length, 1);
    assert.match(plan.warnings[0], /terrain was NOT taken into account \(no internet\)/);
  });

  test('a provider that fails or never answers does not hold the plan', async () => {
    const broken = { elevations: async () => Promise.reject(new Error('boom')) };
    assert.match((await planOverTerrain(request(), broken)).warnings[0], /NOT taken into account \(boom\)/);
    const silent = { elevations: () => new Promise(() => {}) };
    const plan = await planOverTerrain(request(), silent, { timeoutMs: 20 });
    assert.deepEqual(plan.tasks, flatPlan);
    assert.match(plan.warnings[0], /did not answer in time/);
  });

  test('a target with no elevation: its drone flies as over flat ground, never with a made-up 0', async () => {
    const ground = (x) => (Math.abs(x - 250) < 1 ? null : slope(0.1)(x));
    const plan = await planOverTerrain(request(), provider(ground));
    assert.deepEqual(heights(plan.tasks[0]), heights(flatPlan[0]));
    assert.match(plan.warnings.join('|'), /uav_1: terrain was NOT taken into account, some of its waypoints/);
  });

  test('a gap between two waypoints is said, and the rest follows the ground', async () => {
    const ground = (x) => (x > 120 && x < 230 ? null : slope(0.1)(x));
    const { tasks, warnings } = await planOverTerrain(request(), provider(ground));
    near(tasks[0].wp.find((w) => w.notes === 't400').pos[2], HEIGHT + 40, 0.1);
    assert.match(warnings.join('|'), /point\(s\) between its waypoints have no elevation: terrain NOT checked there/);
  });
});
