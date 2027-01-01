import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { readDataFile } from '../../common/utils.js';
import {
  planNearestNeighbor,
  BuiltinPlanError,
  BUILTIN_MANIFEST,
  MAX_TARGETS,
} from '../../models/planners/builtin/nearestNeighbor.js';
import { improveOrder, tourLength } from '../../models/planners/builtin/twoOpt.js';
import { createBuiltinAdapter } from '../../models/planners/adapters/builtin.js';
import { createPlanRunner } from '../../models/planners/planRunner.js';
import { parsePlannersConfig, PlannersRegistry } from '../../models/planners/plannersRegistry.js';
import {
  manifestProblems,
  leanMissionProfile,
  plannerMismatch,
  deviceMismatch,
} from '../../models/planners/plannerSupport.js';
import { requirementsOf } from '../../models/planningRequirements.js';
import { missionProblems } from '../../models/mission/missionValidator.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { categoryModel } from '../../models/category.js';
import { VEHICLE_TYPE } from '../../config/status.js';

// The planner inside the GCS (docs/decisions/planner-api.md › Fases 4): nearest neighbour, vegetation and overfly.

// A line of targets going east, from the base. 0.001° of longitude at this latitude is ~89 m.
const BASE = [37.0, -6.0, 'base'];
const at = (east, north = 0) => ({ latitude: 37.0 + north * 0.001, longitude: -6.0 + east * 0.001 });
const group = (name, ...items) => ({ name, items });
const drone = (id, extra = {}) => ({
  id,
  settings: {
    base: BASE,
    inspection_speed: 7,
    navigation_speed: 15,
    security_height: 30,
    vertical_offset: 25,
    landing_mode: 2,
    ...extra.settings,
  },
  ...extra,
});
const request = (overrides = {}) => ({
  id: 1,
  name: 'm',
  case: 4,
  locations: [],
  devices: [drone('uav_1')],
  ...overrides,
});
const NOT_TARGETS = ['takeoff', 'climb to the working height', 'return to base'];
const visited = (task) => task.wp.filter((w) => !NOT_TARGETS.includes(w.notes)).map((w) => w.notes);
// The last target: the route ends over the base, after it.
const lastTarget = (task) => task.wp.filter((w) => !NOT_TARGETS.includes(w.notes)).at(-1);

describe('planNearestNeighbor', () => {
  test('one drone visits the targets nearest first, not in the order they came', () => {
    const { tasks } = planNearestNeighbor(
      request({ locations: [group('far', at(9)), group('near', at(1)), group('middle', at(4))] })
    );
    assert.equal(tasks.length, 1);
    assert.deepEqual(visited(tasks[0]), ['near', 'middle', 'far']);
  });

  test('every target is visited exactly once and the load is split between the drones', () => {
    const locations = [1, 2, 3, 4, 5, 6].map((n) => group(`t${n}`, at(n)));
    const { tasks } = planNearestNeighbor(request({ locations, devices: [drone('a'), drone('b')] }));
    const all = tasks.flatMap(visited).sort();
    assert.deepEqual(all, ['t1', 't2', 't3', 't4', 't5', 't6']);
    assert.equal(tasks.length, 2);
    for (const task of tasks) assert.ok(visited(task).length >= 2, 'both drones work');
  });

  test('a drone with no target gets no task', () => {
    const { tasks } = planNearestNeighbor(
      request({ locations: [group('only', at(2))], devices: [drone('a'), drone('b')] })
    );
    assert.equal(tasks.length, 1);
  });

  test('a path of vertices is not split: it goes in by the nearer end and out by the other', () => {
    const line = group('line', at(2), at(3), at(4));
    const east = group('east', at(10));
    // From the base the line is nearer by its first vertex...
    let { tasks } = planNearestNeighbor(request({ locations: [east, line] }));
    const lons = (task) => task.wp.filter((w) => w.notes === 'line').map((w) => w.pos[1]);
    const [two, three, four] = [2, 3, 4].map((n) => at(n).longitude);
    assert.deepEqual(lons(tasks[0]), [two, three, four]);
    // ...and with the base on the far side it is flown backwards.
    ({ tasks } = planNearestNeighbor(
      request({ locations: [line], devices: [drone('a', { settings: { base: [37.0, at(6).longitude, 'b'] } })] })
    ));
    assert.deepEqual(lons(tasks[0]), [four, three, two]);
  });

  test('the task starts with a takeoff at the base, climbs, and flies at the case height', () => {
    const { tasks } = planNearestNeighbor(request({ locations: [group('t', at(2))] }));
    const [takeoff, climb, target] = tasks[0].wp;
    assert.deepEqual(takeoff, { type: 'takeoff', pos: [37.0, -6.0, 5], notes: 'takeoff' });
    assert.deepEqual(climb.pos, [37.0, -6.0, 30]);
    assert.equal(target.pos[2], 30, 'overfly: security_height');
    assert.equal(tasks[0].action, 'OVERFLY');
    assert.deepEqual(tasks[0].depends_on, []);
  });

  test('the route ends over the base, at the working height, with no action: it comes down where it took off', () => {
    for (const [mission, height] of [
      [{ locations: [group('a', at(2)), group('b', at(5))] }, 30],
      [{ case: 1, locations: [group('p', at(2))] }, 25],
    ]) {
      const { tasks } = planNearestNeighbor(request(mission));
      const [takeoff] = tasks[0].wp;
      const back = tasks[0].wp.at(-1);
      assert.equal(back.notes, 'return to base');
      assert.deepEqual(back.pos, [takeoff.pos[0], takeoff.pos[1], height]);
      assert.equal(back.action, undefined, 'no photo or gimbal on the way back');
      assert.notEqual(lastTarget(tasks[0]), back);
    }
  });

  test('vegetation flies at vertical_offset and shoots down at every point, with what the profile offers', () => {
    const profile = {
      params: { mode_landing: { type: 'select', default: 0, options: [0, 1, 2] } },
      actions: { gimbal: { type: 'number', min: -90, max: 30 }, photo: {} },
      waypointParams: {},
    };
    const { tasks } = planNearestNeighbor(
      request({ case: 1, locations: [group('p', at(2))], devices: [drone('a', { missionProfile: profile })] })
    );
    const target = lastTarget(tasks[0]);
    assert.equal(target.pos[2], 25);
    assert.deepEqual(target.action, { gimbal: -90, photo: true });
    assert.equal(tasks[0].action, 'INSPECT');
  });

  test('only the keys of the profile go out, and a value it does not offer becomes its default', () => {
    const warnings = [];
    const profile = {
      params: {
        mode_yaw: { type: 'select', default: 3, options: [3, 5] },
        idle_vel: { type: 'number', min: 1, max: 10 },
      },
      actions: {},
      waypointParams: {},
    };
    const result = planNearestNeighbor(
      request({ locations: [group('t', at(2))], devices: [drone('a', { missionProfile: profile })] })
    );
    warnings.push(...result.warnings);
    const [task] = result.tasks;
    assert.deepEqual(
      task.params,
      { mode_yaw: 3, idle_vel: 10 },
      'no mode_landing / max_vel: the profile has no such key'
    );
    assert.equal(lastTarget(task).speed, undefined, 'no wp speed: the profile has none');
    assert.ok(
      warnings.some((w) => /mode_yaw 0 is not offered, sent 3/.test(w)),
      warnings.join('|')
    );
    assert.ok(
      warnings.some((w) => /idle_vel 15 is out of range, sent 10/.test(w)),
      warnings.join('|')
    );
  });

  test('writing waypoint speeds sets mode_speed 1, only when the profile has it', () => {
    const speed = { type: 'number', min: 1, max: 20 };
    const modeSpeed = { type: 'select', default: 0, options: [0, 1] };
    const plan = (missionProfile, extra = {}) =>
      planNearestNeighbor(
        request({ locations: [group('t', at(2))], devices: [drone('a', { missionProfile, ...extra })] })
      ).tasks[0];

    const withBoth = plan({ params: { mode_speed: modeSpeed }, waypointParams: { speed } });
    assert.equal(withBoth.params.mode_speed, 1);
    assert.equal(lastTarget(withBoth).speed, 7);

    const noSwitch = plan({ params: {}, waypointParams: { speed } });
    assert.equal('mode_speed' in noSwitch.params, false);

    const noSpeed = plan({ params: { mode_speed: modeSpeed }, waypointParams: {} });
    assert.equal('mode_speed' in noSpeed.params, false);
  });

  test('a device with no profile gets no params, no actions and no speed', () => {
    const { tasks } = planNearestNeighbor(request({ case: 1, locations: [group('p', at(2))] }));
    assert.deepEqual(tasks[0].params, {});
    assert.equal(lastTarget(tasks[0]).action, undefined);
    assert.equal(lastTarget(tasks[0]).speed, undefined);
  });

  test('a device with no base is skipped with a warning, one with a base still plans', () => {
    const { tasks, warnings } = planNearestNeighbor(
      request({ locations: [group('t', at(2))], devices: [drone('lost', { settings: { base: [] } }), drone('ok')] })
    );
    assert.deepEqual(
      tasks.map((t) => t.device),
      ['ok']
    );
    assert.match(warnings.join('|'), /device lost has no base position/);
  });

  test('a target without a position is ignored and said', () => {
    const { tasks, warnings } = planNearestNeighbor(
      request({ locations: [group('ok', at(2), { latitude: 'x' }), group('bad', {})] })
    );
    assert.deepEqual(visited(tasks[0]), ['ok']);
    assert.match(warnings.join('|'), /2 target\(s\) without a valid latitude\/longitude/);
  });

  test('a request it cannot plan is refused with the reason', () => {
    const refused = (req, message) =>
      assert.throws(
        () => planNearestNeighbor(req),
        (e) => e instanceof BuiltinPlanError && message.test(e.message)
      );
    refused(request({ case: 0, locations: [group('t', at(1))] }), /does not plan case 0/);
    refused(request({ locations: [] }), /no target with a valid position/);
    refused(request({ locations: [group('t', at(1))], devices: [] }), /no device with a base/);
    const many = Array.from({ length: MAX_TARGETS + 1 }, (_, n) => group(`t${n}`, at(n % 50, Math.floor(n / 50))));
    refused(request({ locations: many }), /too many targets/);
  });

  test('the biggest request it takes is planned at once', () => {
    const many = Array.from({ length: MAX_TARGETS }, (_, n) => group(`t${n}`, at(n % 50, Math.floor(n / 50))));
    const started = Date.now();
    const { tasks } = planNearestNeighbor(request({ locations: many, devices: [drone('a'), drone('b'), drone('c')] }));
    assert.equal(tasks.flatMap(visited).length, MAX_TARGETS);
    assert.ok(Date.now() - started < 2000, 'a greedy pass, not a solver');
  });
});

// The same scattered blocks every run (a linear congruential generator).
function scattered(seed, count, sizeOf = () => 1) {
  let state = seed;
  const random = () => {
    state = (state * 1103515245 + 12345) % 2147483648;
    return state / 2147483648;
  };
  return Array.from({ length: count }, (_, id) => {
    const [x, y] = [random() * 2000, random() * 2000];
    return { id, points: Array.from({ length: sizeOf(id) }, (_, i) => ({ x: x + i * 90 * random(), y: y + i * 40 })) };
  });
}

describe('2-opt on the visiting order', () => {
  const home = { x: 0, y: 0 };

  test('it uncrosses a tour that crosses itself', () => {
    const [a, b, c, d] = [
      [100, 0],
      [100, 100],
      [0, 100],
      [50, 200],
    ].map(([x, y]) => ({ points: [{ x, y }] }));
    const better = improveOrder(home, [b, a, d, c]);
    assert.deepEqual(better, [a, b, d, c]);
  });

  test('never longer than what it was given, with every block whole (reversed at most) and visited once', () => {
    for (let seed = 1; seed <= 25; seed += 1) {
      const blocks = scattered(seed, 40, (id) => (id % 3) + 1);
      const better = improveOrder(home, blocks);
      assert.ok(tourLength(home, better) <= tourLength(home, blocks) + 1e-6);
      assert.ok(tourLength(home, better) < tourLength(home, blocks) * 0.8, 'a random order has a lot to gain');
      assert.deepEqual(
        better.map((b) => b.id).sort((p, q) => p - q),
        blocks.map((b) => b.id)
      );
      for (const { id, points } of better) {
        const original = blocks[id].points;
        const same = JSON.stringify(points) === JSON.stringify(original);
        assert.ok(same || JSON.stringify(points) === JSON.stringify([...original].reverse()));
      }
    }
  });

  test('the plan uses it: shorter than nearest first, for the way out and back', () => {
    // Nearest first goes 1, -2, 4, -8: it crosses the base every time. Out one side, back by the other is shorter.
    const { tasks } = planNearestNeighbor(
      request({ locations: [group('e1', at(1)), group('w2', at(-1.5)), group('e4', at(4)), group('w8', at(-8))] })
    );
    const lons = tasks[0].wp.map((w) => w.pos[1]);
    const flown = lons.slice(1).reduce((sum, lon, i) => sum + Math.abs(lon - lons[i]), 0);
    assert.ok(Math.abs(flown - 0.024) < 1e-9, `${flown}: twice the way to each end`);
  });
});

describe('the endurance warning', () => {
  // 0.1° of latitude is 11.1 km: 22.2 km there and back at the model's 10 m/s, 37 min.
  const far = [group('far', { latitude: 37.1, longitude: -6 })];
  const warningsOf = (battery, settings = {}, locations = far) =>
    planNearestNeighbor(
      request({
        locations,
        devices: [drone('uav_1', { settings, vehicle: { speeds: { mission: 10 }, ...(battery && { battery }) } })],
      })
    ).warnings;

  // `drone` replaces the settings with the extra ones: give them whole.
  const settings = (extra = {}) => ({ base: BASE, security_height: 30, landing_mode: 2, ...extra });

  test('a flight that fits says nothing', () => {
    assert.deepEqual(warningsOf({ flight_time_min: 55 }, settings()), []);
    assert.deepEqual(warningsOf(null, settings(), [group('near', at(3))]), [], 'nor does the assumed time');
  });

  test('one that does not fit is planned with a warning, not refused', () => {
    const [warning, ...rest] = warningsOf({ flight_time_min: 30 }, settings());
    assert.deepEqual(rest, []);
    assert.match(warning, /^uav_1: the flight takes about 38 min and its battery gives 24 \(30 min when full/);
    assert.doesNotMatch(warning, /ASSUMPTION/);
  });

  test('the battery of now counts: battery_level is a fraction', () => {
    assert.deepEqual(warningsOf({ flight_time_min: 55 }, settings({ battery_level: 1 })), []);
    assert.match(warningsOf({ flight_time_min: 55 }, settings({ battery_level: 0.5 }))[0], /gives 22 .*now at 50 %/);
  });

  test('a model with no flight time is held to the default, and the warning says it is an assumption', () => {
    const [warning] = warningsOf(null, settings());
    assert.match(warning, /gives 32 \(40 min when full.*Those 40 min are an ASSUMPTION/);
  });
});

describe('overflight of lines and areas', () => {
  const M = 111195;
  const LAT = 37;
  const cos = Math.cos((LAT * Math.PI) / 180);
  /** A vertex at meters east / north of the base. */
  const m = (x, y) => ({ latitude: LAT + y / M, longitude: -6 + x / (M * cos) });
  const meters = (wp) => [Math.round((wp.pos[1] + 6) * M * cos), Math.round((wp.pos[0] - LAT) * M)];
  const area = (locations, passSpacing = 20, devices = undefined) =>
    planNearestNeighbor(
      request({
        targetType: 'area',
        locations,
        devices: devices ?? [drone('uav_1', { settings: { base: BASE, pass_spacing: passSpacing } })],
      })
    );
  const pointsOf = (task) => task.wp.filter((w) => !NOT_TARGETS.includes(w.notes)).map(meters);

  test('a line is flown along its vertices, not split between two drones', () => {
    const { tasks } = planNearestNeighbor(
      request({
        targetType: 'path',
        locations: [group('road', m(100, 0), m(200, 50), m(300, 0))],
        devices: [drone('a'), drone('b')],
      })
    );
    assert.equal(tasks.length, 1);
    assert.deepEqual(pointsOf(tasks[0]), [
      [100, 0],
      [200, 50],
      [300, 0],
    ]);
  });

  test('a rectangle is swept along its long side, boustrophedon, from the corner nearest to the base', () => {
    const { tasks, warnings } = area([group('field', m(100, 100), m(300, 100), m(300, 160), m(100, 160))]);
    assert.deepEqual(pointsOf(tasks[0]), [
      [100, 110],
      [300, 110],
      [300, 130],
      [100, 130],
      [100, 150],
      [300, 150],
    ]);
    assert.deepEqual(warnings, []);
    assert.equal(tasks[0].action, 'OVERFLY');
  });

  test('the ring may be written closed (first vertex repeated) or not: same sweep', () => {
    const ring = [m(100, 100), m(300, 100), m(300, 160), m(100, 160)];
    assert.deepEqual(area([group('f', ...ring, ring[0])]).tasks[0].wp, area([group('f', ...ring)]).tasks[0].wp);
  });

  test('the passes are never further apart than the spacing', () => {
    const { tasks } = area([group('f', m(0, 100), m(400, 100), m(400, 190), m(0, 190))], 20);
    const rows = [...new Set(pointsOf(tasks[0]).map(([, y]) => y))].sort((p, q) => p - q);
    assert.deepEqual(rows, [109, 127, 145, 163, 181], '90 m in 5 passes of 18 m');
  });

  test('a turned rectangle is swept along its own sides', () => {
    // 200 x 40 m at 30 degrees: 2 passes, not the many a north-south or east-west sweep would take.
    const at30 = (x, y) => m(100 + x * 0.866 - y * 0.5, 100 + x * 0.5 + y * 0.866);
    const { tasks } = area([group('f', at30(0, 0), at30(200, 0), at30(200, 40), at30(0, 40))]);
    assert.equal(pointsOf(tasks[0]).length, 4);
  });

  // A U opening north: a base 40 m thick and two arms 40 m wide and 160 m apart.
  const U = [
    [0, 100],
    [240, 100],
    [240, 300],
    [200, 300],
    [200, 140],
    [40, 140],
    [40, 300],
    [0, 300],
  ];

  test('a concave area is swept in pieces: every pass stays inside, a hop that leaves it is warned about', () => {
    const { tasks, warnings } = area([group('U', ...U.map(([x, y]) => m(x, y)))]);
    const points = pointsOf(tasks[0]);
    const inside = ([x, y]) => x >= 0 && x <= 240 && y >= 100 && y <= 300 && !(x > 40 && x < 200 && y > 140);
    for (let i = 0; i < points.length; i += 2) {
      const [a, b] = [points[i], points[i + 1]];
      for (const t of [0.05, 0.25, 0.5, 0.75, 0.95]) {
        const p = a.map((v, axis) => v + t * (b[axis] - v));
        assert.ok(inside(p), `pass ${a} → ${b} leaves the area at ${p}`);
      }
    }
    assert.ok(points.some(([x, y]) => x < 40 && y > 200) && points.some(([x, y]) => x > 200 && y > 200), 'both arms');
    // Whichever arm it does last, going from the end of one to the other crosses the gap or not: when it does, it says so.
    const crossesGap = points
      .slice(1)
      .some((b, i) => [0.1, 0.3, 0.5, 0.7, 0.9].some((t) => !inside(points[i].map((v, k) => v + t * (b[k] - v)))));
    assert.equal(
      warnings.some((w) => /area 'U': \d+ hop\(s\) between passes fly outside/.test(w)),
      crossesGap
    );
  });

  test('from the tip of an arm to the gap next to it: the hop is warned about', () => {
    // An E on its back: one pass per arm and per gap, and the drone is at the tip of an arm when it turns to a gap.
    const arms = [
      [0, 100],
      [200, 100],
      [200, 300],
      [160, 300],
      [160, 140],
      [120, 140],
      [120, 300],
      [80, 300],
      [80, 140],
      [40, 140],
      [40, 300],
      [0, 300],
    ];
    const { warnings } = area([group('arms', ...arms.map(([x, y]) => m(x, y)))], 40);
    assert.match(warnings.join('|'), /hop\(s\) between passes fly outside its outline/);
  });

  test('a corner no pass comes near is said', () => {
    const { warnings } = area(
      [group('spike', m(0, 100), m(100, 100), m(100, 110), m(60, 110), m(50, 300), m(40, 110), m(0, 110))],
      60
    );
    assert.match(warnings.join('|'), /corner\(s\) are more than 60 m from any pass/);
  });

  test('an area is swept by one drone, two areas are shared out', () => {
    const square = (x) => [m(x, 100), m(x + 100, 100), m(x + 100, 200), m(x, 200)];
    const devices = ['a', 'b'].map((id) => drone(id, { settings: { base: BASE, pass_spacing: 20 } }));
    assert.equal(area([group('one', ...square(0))], 20, devices).tasks.length, 1);
    const { tasks } = area([group('one', ...square(0)), group('two', ...square(-300))], 20, devices);
    assert.deepEqual(
      tasks.map((t) => new Set(visited(t)).size),
      [1, 1]
    );
  });

  test('drones that ask for different spacings get the smallest, with a warning', () => {
    const devices = [20, 50].map((spacing, i) => drone(`d${i}`, { settings: { base: BASE, pass_spacing: spacing } }));
    const { tasks, warnings } = area([group('f', m(0, 100), m(200, 100), m(200, 160), m(0, 160))], 0, devices);
    assert.equal(pointsOf(tasks[0]).length, 6);
    assert.match(warnings.join('|'), /different spacings between passes: 20 m/);
  });

  test('what cannot be swept is refused with the reason', () => {
    const refused = (locations, spacing, message) =>
      assert.throws(
        () => area(locations, spacing),
        (e) => e instanceof BuiltinPlanError && message.test(e.message)
      );
    const square = [m(0, 0), m(1000, 0), m(1000, 1000), m(0, 1000)];
    refused([group('big', ...square)], 2, /area 'big': passes every 2 m need more points than the 500 left/);
    refused([group('a', ...square), group('b', ...square)], 5, /area 'b': .* need more points than the 100 left/);
    refused([group('f', ...square)], 0, /spacing between passes must be more than 0/);
    refused([group('f', m(0, 0), m(10, 0))], 20, /at least 3 different vertices, it has 2/);
    refused([group('f', m(0, 0), m(100, 0), m(200, 0))], 20, /in a line/);
    refused([group('bow', m(0, 0), m(100, 100), m(100, 0), m(0, 100))], 20, /crosses itself/);
  });

  test('the mission type of an area gives its spacing and its type to the planner', () => {
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const [line, swept] = [5, 6].map((id) => missionTypes.find((t) => t.id === id));
    assert.deepEqual([line.type, line.case, line.data.settings.pass_spacing], ['path', 4, undefined]);
    assert.deepEqual([swept.type, swept.case, swept.data.settings.pass_spacing.default], ['area', 4, 20]);
  });

  test('a comb that is all pieces, at the limit of points, is still planned at once', () => {
    // 120 teeth: every pass is cut in 120 pieces if it goes across them.
    const teeth = Array.from({ length: 120 }, (_, i) => [
      [i * 20, 1000],
      [i * 20 + 10, 1000],
      [i * 20 + 10, 200],
      [i * 20 + 20, 200],
    ]).flat();
    const comb = [[0, 100], ...teeth, [2400, 100]].map(([x, y]) => m(x, y));
    const started = Date.now();
    const { tasks } = area([group('comb', ...comb)], 10);
    assert.ok(pointsOf(tasks[0]).length <= MAX_TARGETS);
    assert.ok(Date.now() - started < 2000);
  });
});

// What it emits has to survive the GCS's own validator, for the profile each real interface gives.
describe('what the builtin emits is accepted by missionValidator', () => {
  const devices = {
    px4_ros2: { id: 1, name: 'x500_ros2', category: 'px4_ros2', deviceModel: 'x500', attributes: {} },
    px4_mavlink: {
      id: 2,
      name: 'x500_mavlink',
      category: 'px4_mavlink',
      protocol: 'mavlink',
      deviceModel: 'x500',
      attributes: { systemId: 1 },
    },
    dji_M300: { id: 3, name: 'm300_osdk', category: 'dji_M300', deviceModel: 'dji_M300', attributes: {} },
    dji_M300_PSDK: { id: 4, name: 'm300_psdk', category: 'dji_M300_PSDK', deviceModel: 'dji_M300', attributes: {} },
    dji_M210_noetic: { id: 5, name: 'm210', category: 'dji_M210_noetic', deviceModel: 'dji_M210', attributes: {} },
  };
  for (const [category, device] of Object.entries(devices)) {
    for (const kase of [1, 4]) {
      test(`${category}, case ${kase}`, async () => {
        const missionProfile = leanMissionProfile(
          categoryModel.missionProfile(device.category, deviceModelsModel.missionRestrictionOf(device))
        );
        const { tasks } = planNearestNeighbor(
          request({
            case: kase,
            locations: [group('a', at(3)), group('b', at(1))],
            devices: [{ ...drone(device.name), missionProfile }],
          })
        );
        const { problems } = await missionProblems({ tasks }, async (name) => (name === device.name ? device : null));
        const errors = problems.filter((p) => p.level === 'error');
        assert.deepEqual(errors, []);
      });
    }
  }
});

describe('the builtin as a planner', () => {
  const adapter = () => createBuiltinAdapter();

  test('check is always ok, submit plans, poll gives the plan once', async () => {
    const builtin = adapter();
    assert.deepEqual(await builtin.check(), { ok: true });
    const { warnings } = await builtin.submit(request({ locations: [group('t', at(2))] }));
    assert.equal(warnings.length, 1);
    assert.match(warnings[0], /terrain was NOT taken into account/, 'the tests run with no terrain provider');
    const first = await builtin.poll(1);
    assert.equal(first.status, 'done');
    assert.equal(first.plan.tasks.length, 1);
    assert.equal((await builtin.poll(1)).status, 'failed', 'it was handed over: nothing is kept');
  });

  test('a request it cannot plan is a refusal of submit', async () => {
    await assert.rejects(adapter().submit(request({ locations: [] })), BuiltinPlanError);
  });

  test('the runner gets the plan at once, not after a whole polling period', async () => {
    const runner = createPlanRunner({ pollMs: 60000, log: { info() {}, warn() {}, error() {}, debug() {} } });
    const planner = { id: 'builtin', adapter: adapter(), timeoutS: 120 };
    const plan = await new Promise((resolve) =>
      runner.start({
        id: 5,
        planner,
        missionRequest: request({ id: 5, locations: [group('t', at(2))] }),
        onResult: resolve,
      })
    );
    assert.equal(plan.tasks[0].device, 'uav_1');
    assert.equal(runner.has(5), false);
  });

  test('the runner hands over what the planner warned about, with the plan', async () => {
    const runner = createPlanRunner({ pollMs: 60000, log: { info() {}, warn() {}, error() {}, debug() {} } });
    const planner = { id: 'builtin', adapter: adapter(), timeoutS: 120 };
    const missionRequest = request({ id: 7, locations: [group('t', at(2), { latitude: 'x' })] });
    const [plan, opts] = await new Promise((resolve) =>
      runner.start({ id: 7, planner, missionRequest, onResult: (...args) => resolve(args) })
    );
    assert.equal(plan.tasks.length, 1);
    assert.match(opts.warnings.join('|'), /1 target\(s\) without a valid/);
  });

  test('the runner reports a refusal as the mission error', async () => {
    const runner = createPlanRunner({ pollMs: 60000, log: { info() {}, warn() {}, error() {}, debug() {} } });
    const planner = { id: 'builtin', adapter: adapter(), timeoutS: 120 };
    const [plan, opts] = await new Promise((resolve) =>
      runner.start({ id: 6, planner, missionRequest: request({ id: 6 }), onResult: (...args) => resolve(args) })
    );
    assert.equal(plan, null);
    assert.match(opts.errorMessage, /builtin.*no target with a valid position/);
  });
});

describe('the builtin in planners.yaml', () => {
  const { planners, problems } = parsePlannersConfig(readDataFile('../config/planning/planners.yaml'));
  const entry = planners.find((p) => p.id === 'builtin');

  test('the shipped file registers it with no url and no manifest', () => {
    assert.deepEqual(problems, []);
    assert.equal(entry.protocol, 'builtin');
    assert.equal(entry.url, undefined);
    assert.equal(entry.manifest, undefined);
    assert.equal(entry.default, false, 'Smart-Flies stays the default');
  });

  test('the file cannot give it a url or a manifest, and the others still need their url', () => {
    const parse = (planner) => parsePlannersConfig({ planners: [planner] }).problems.join('|');
    assert.match(parse({ id: 'b', protocol: 'builtin', url: 'http://x' }), /runs inside the GCS: it has no url/);
    assert.match(parse({ id: 'b', protocol: 'builtin', manifest: { cases: [{ case: 1 }] } }), /fixed in code/);
    assert.match(parse({ id: 's', protocol: 'smart-flies', manifest: { cases: [{ case: 0 }] } }), /needs the url/);
  });

  test('its manifest names things that exist', () => {
    assert.deepEqual(
      manifestProblems(BUILTIN_MANIFEST, {
        vehicleTypes: Object.values(VEHICLE_TYPE),
        capabilityNames: Object.keys(deviceModelsModel.getCapabilities()),
      }),
      []
    );
  });

  test('it plans vegetation and overfly and nothing else of config.yaml', () => {
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const plans = missionTypes.filter((m) => plannerMismatch(BUILTIN_MANIFEST, m) === null).map((m) => m.name);
    assert.deepEqual(plans, ['Vegetation inspection', 'Overflight', 'Line overflight', 'Area overflight']);
  });

  test('overfly is planned by the builtin and by no other planner of the file', () => {
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const smart = planners.find((p) => p.id === 'smart-flies');
    for (const id of [4, 5, 6]) {
      const overfly = missionTypes.find((m) => m.id === id);
      assert.notEqual(plannerMismatch(smart.manifest, overfly), null);
      assert.equal(plannerMismatch(BUILTIN_MANIFEST, overfly), null);
    }
  });

  test('a camera-less vehicle is a candidate for overfly but not for vegetation', () => {
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const planner = { id: 'builtin', manifest: BUILTIN_MANIFEST };
    const bare = deviceModelsModel.planningProfileOf({ deviceModel: 'x500', category: 'px4_ros2', attributes: {} });
    const camera = deviceModelsModel.planningProfileOf({
      deviceModel: 'x500',
      category: 'px4_ros2',
      attributes: { capabilities: { camera: true } },
    });
    const mismatch = (vehicle, id) => {
      const missionType = missionTypes.find((m) => m.id === id);
      return deviceMismatch({ vehicle, missionRequirements: requirementsOf(missionType.data), planner, missionType });
    };
    assert.equal(mismatch(bare, 4), null);
    assert.notEqual(mismatch(bare, 3), null);
    assert.equal(mismatch(camera, 3), null);
  });
});

describe('PlannersRegistry with the shipped file', () => {
  test('a mission type only the builtin plans goes to it, and a tower never does', async () => {
    const { planners } = parsePlannersConfig(readDataFile('../config/planning/planners.yaml'));
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const up = {
      async check() {
        return { ok: true };
      },
    };
    const registry = new PlannersRegistry({ readConfig: () => ({ planners }), createAdapter: () => up });
    await registry.init();
    registry.stop();
    const typeOf = (id) => missionTypes.find((m) => m.id === id);
    assert.equal(registry.select(undefined, typeOf(0)).id, 'smart-flies');
    assert.equal(registry.select(undefined, typeOf(1)).id, 'smart-flies');
    assert.equal(registry.select(undefined, typeOf(3)).id, 'builtin', 'vegetation: Smart-Flies takes only objects');
    assert.equal(registry.select(undefined, typeOf(4)).id, 'builtin');
    const listed = registry.list().find((p) => p.id === 'builtin');
    assert.equal(listed.enabled, true);
    assert.deepEqual(listed.manifest, BUILTIN_MANIFEST);
  });

  test('with Smart-Flies down the builtin still plans, and a tower is refused', async () => {
    const { planners } = parsePlannersConfig(readDataFile('../config/planning/planners.yaml'));
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const adapters = {
      'smart-flies': {
        async check() {
          return { ok: false, reason: 'unreachable: ECONNREFUSED' };
        },
      },
      builtin: {
        async check() {
          return { ok: true };
        },
      },
    };
    const registry = new PlannersRegistry({ readConfig: () => ({ planners }), createAdapter: (p) => adapters[p.id] });
    await registry.init();
    registry.stop();
    assert.equal(
      registry.select(
        undefined,
        missionTypes.find((m) => m.id === 3)
      ).id,
      'builtin'
    );
    assert.throws(
      () =>
        registry.select(
          undefined,
          missionTypes.find((m) => m.id === 1)
        ),
      /No available planner plans 'Tower inspection'/
    );
  });
});

describe('planNearestNeighbor: target_id', () => {
  const ids = (task) => task.wp.map((w) => w.target_id);

  test('every target waypoint names its target, by its own id or its place in the request', () => {
    const locations = [group('far', at(9)), group('near', { ...at(1), target_id: 42 }, at(2))];
    const [task] = planNearestNeighbor(request({ locations })).tasks;
    // takeoff, climb and return inspect nothing
    assert.deepEqual(ids(task), [undefined, undefined, '42', 'g2-p2', 'g1-p1', undefined]);
  });

  test('every pass over an area names the area', () => {
    const area = group('field', at(1, 0), at(3, 0), at(3, 1), at(1, 1));
    const [task] = planNearestNeighbor(request({ targetType: 'area', locations: [area] })).tasks;
    const targets = task.wp.filter((w) => !NOT_TARGETS.includes(w.notes));
    assert.ok(targets.length > 0 && targets.every((w) => w.target_id === 'g1'));
  });
});
