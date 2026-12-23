import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { readDataFile } from '../../common/utils.js';
import {
  planNearestNeighbor,
  BuiltinPlanError,
  BUILTIN_MANIFEST,
  MAX_TARGETS,
} from '../../models/planners/builtin/nearestNeighbor.js';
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
    assert.deepEqual(warnings, []);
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
    assert.deepEqual(plans, ['Vegetation inspection', 'Overflight']);
  });

  test('overfly is planned by the builtin and by no other planner of the file', () => {
    const { missionTypes } = readDataFile('../config/planning/config.yaml');
    const overfly = missionTypes.find((m) => m.id === 4);
    const smart = planners.find((p) => p.id === 'smart-flies');
    assert.notEqual(plannerMismatch(smart.manifest, overfly), null);
    assert.equal(plannerMismatch(BUILTIN_MANIFEST, overfly), null);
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
      /Ningún planificador disponible planifica 'Tower inspection'/
    );
  });
});
