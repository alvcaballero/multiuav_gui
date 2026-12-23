import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { readDataFile } from '../../common/utils.js';
import {
  plannerMismatch,
  plannerRequirements,
  deviceMismatch,
  manifestProblems,
  leanMissionProfile,
} from '../../models/planners/plannerSupport.js';
import { parsePlannersConfig } from '../../models/planners/plannersRegistry.js';
import { requirementsOf } from '../../models/planningRequirements.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { categoryModel } from '../../models/category.js';
import { VEHICLE_TYPE } from '../../config/status.js';

// What a planner can plan against what a mission type asks, and what a device's mission may carry
// (docs/decisions/planner-api.md › Fases 2).

const catalogs = {
  vehicleTypes: Object.values(VEHICLE_TYPE),
  capabilityNames: Object.keys(deviceModelsModel.getCapabilities()),
};
const profile = (deviceModel, category, capabilities) =>
  deviceModelsModel.planningProfileOf({ deviceModel, category, attributes: capabilities ? { capabilities } : {} });

describe('plannerMismatch: does the planner plan this mission type', () => {
  const manifest = { cases: [{ case: 0 }, { case: 1, targetTypes: ['object'] }, { case: 4, targetTypes: ['any'] }] };

  test('a listed case with no targetTypes takes every type', () => {
    assert.equal(plannerMismatch(manifest, { case: 0, type: 'path-object' }), null);
    assert.equal(plannerMismatch(manifest, { case: 0, type: 'whatever' }), null);
  });

  test('a case that is not listed is not planned', () => {
    assert.equal(plannerMismatch(manifest, { case: 2, type: 'object' }), 'it does not plan case 2');
  });

  test('one case, two mission types: the target type tells them apart', () => {
    assert.equal(plannerMismatch(manifest, { case: 1, type: 'object' }), null);
    assert.equal(plannerMismatch(manifest, { case: 1, type: 'point' }), "it does not take 'point' targets for case 1");
  });

  test("'any' takes every target type", () => {
    for (const type of ['point', 'object', 'path-object', 'area']) {
      assert.equal(plannerMismatch(manifest, { case: 4, type }), null);
    }
  });

  test('a planner with no manifest declares no limits', () => {
    assert.equal(plannerMismatch(undefined, { case: 9, type: 'x' }), null);
  });
});

describe('plannerRequirements: what every device must be for this planner on this case', () => {
  const manifest = {
    requirements: { vehicleTypes: ['multirotor', 'vtol'], capabilities: ['autonomous_mission'] },
    cases: [{ case: 0 }, { case: 1, vehicleTypes: ['multirotor'], capabilities: ['camera', 'autonomous_mission'] }],
  };

  test('the manifest requirements when the case adds nothing', () => {
    assert.deepEqual(plannerRequirements(manifest, { case: 0 }), {
      vehicleTypes: ['multirotor', 'vtol'],
      capabilities: ['autonomous_mission'],
    });
  });

  test('a case narrows the vehicle types and adds capabilities, without repeating one', () => {
    assert.deepEqual(plannerRequirements(manifest, { case: 1 }), {
      vehicleTypes: ['multirotor'],
      capabilities: ['autonomous_mission', 'camera'],
    });
  });

  test('no manifest, no requirement', () => {
    assert.deepEqual(plannerRequirements(undefined, { case: 0 }), { vehicleTypes: [], capabilities: [] });
  });
});

describe('deviceMismatch: a device must meet the mission type AND the planner', () => {
  const missionRequirements = { vehicleTypes: ['multirotor'], capabilities: ['camera'] };
  const missionType = { case: 1, type: 'object' };
  const planner = {
    id: 'smart-flies',
    manifest: { requirements: { vehicleTypes: ['multirotor'], capabilities: ['gimbal'] }, cases: [{ case: 1 }] },
  };
  const mismatch = (vehicle) => deviceMismatch({ vehicle, missionRequirements, planner, missionType });

  test('a device that has what both ask goes', () => {
    assert.equal(mismatch(profile('dji_M300', 'dji_M300')), null);
  });

  test('what the mission type asks is said first, in its own words', () => {
    assert.equal(mismatch(profile('x500', 'px4_ros2')), 'it lacks camera');
    assert.equal(
      mismatch(profile('standard_vtol', 'px4_mavlink', { camera: true })),
      'it is a vtol, this mission type needs multirotor'
    );
  });

  test('what only the planner asks names the planner', () => {
    // the camera is the mission type's, the gimbal the planner's: an x500 with a camera and no gimbal is refused by it
    assert.equal(
      mismatch(profile('x500', 'px4_ros2', { camera: true })),
      'it lacks gimbal, which planner smart-flies needs'
    );
  });

  test('the planner can refuse a vehicle type the mission type accepts', () => {
    const vtolPlanner = {
      id: 'p',
      manifest: { requirements: { vehicleTypes: ['vtol'], capabilities: [] }, cases: [{ case: 1 }] },
    };
    const result = deviceMismatch({
      vehicle: profile('dji_M300', 'dji_M300'),
      missionRequirements,
      planner: vtolPlanner,
      missionType,
    });
    assert.equal(result, 'it is a multirotor, planner p needs vtol');
  });

  test('an unknown category is gated by nothing (same rule as the rest of the gating)', () => {
    assert.equal(mismatch(profile('dji_M300', 'no_such_interface')), null);
  });
});

describe('manifestProblems', () => {
  const problems = (manifest) => manifestProblems(manifest, catalogs);

  test('a manifest that names things that exist has none', () => {
    assert.deepEqual(
      problems({
        requirements: { vehicleTypes: ['multirotor', 'vtol'], capabilities: ['camera', 'gimbal'] },
        cases: [{ case: 1, vehicleTypes: ['multirotor'], capabilities: ['lidar_3d'] }],
      }),
      []
    );
    assert.deepEqual(problems(undefined), []);
  });

  test('an unknown vehicle type or capability would leave the planner with no device', () => {
    const found = problems({
      requirements: { vehicleTypes: ['hovercraft'], capabilities: ['flying_toaster'] },
      cases: [{ case: 2, capabilities: ['laser_eyes'] }],
    });
    assert.deepEqual(found, [
      "requirements: unknown vehicle type 'hovercraft'",
      "requirements: unknown capability 'flying_toaster'",
      "case 2: unknown capability 'laser_eyes'",
    ]);
  });

  test('a case can only narrow the vehicle types, never widen them', () => {
    const found = problems({
      requirements: { vehicleTypes: ['multirotor'], capabilities: [] },
      cases: [{ case: 3, vehicleTypes: ['multirotor', 'vtol'] }],
    });
    assert.deepEqual(found, [
      "case 3: vehicle type 'vtol' is outside the planner's requirements (a case can only narrow)",
    ]);
  });
});

describe('the shipped planners.yaml against the real catalogs and mission types', () => {
  const { planners } = parsePlannersConfig(readDataFile('../config/planning/planners.yaml'));
  const smartFlies = planners.find((p) => p.id === 'smart-flies');
  const config = readDataFile('../config/planning/config.yaml');
  const missionType = (id) => config.missionTypes.find((m) => m.id === id);

  test('names only vehicle types and capabilities that exist', () => {
    assert.deepEqual(manifestProblems(smartFlies.manifest, catalogs), []);
  });

  test('Smart-Flies plans the line, tower and lidar inspections, not the vegetation one that shares the tower case', () => {
    for (const id of [0, 1, 2]) assert.equal(plannerMismatch(smartFlies.manifest, missionType(id)), null, `type ${id}`);
    assert.equal(missionType(3).case, missionType(1).case, 'the vegetation type shares the case of the tower one');
    assert.match(plannerMismatch(smartFlies.manifest, missionType(3)), /does not take 'point' targets for case 1/);
  });

  test('Smart-Flies takes an M300, and not an x500 with a camera but no gimbal', () => {
    const tower = missionType(1);
    const check = (vehicle) =>
      deviceMismatch({
        vehicle,
        missionRequirements: requirementsOf(tower.data),
        planner: smartFlies,
        missionType: tower,
      });
    assert.equal(check(profile('dji_M300', 'dji_M300')), null);
    assert.match(check(profile('x500', 'px4_ros2', { camera: true })), /lacks gimbal, which planner smart-flies needs/);
  });
});

describe("leanMissionProfile: what a planner is told a device's mission can carry", () => {
  test('no profile, nothing to send', () => {
    assert.equal(leanMissionProfile(undefined), undefined);
  });

  test('every interface gives keys with a type and a range, and none of the labels the UI uses', () => {
    const noLabels = (def) => !['Name', 'name', 'label', 'description', 'id', 'key'].some((k) => k in def);
    for (const category of categoryModel.getAll()) {
      const lean = leanMissionProfile(categoryModel.missionProfile(category));
      if (!lean) continue;
      for (const kind of ['params', 'actions', 'waypointParams']) {
        for (const [key, def] of Object.entries(lean[kind])) {
          assert.ok(noLabels(def), `${category} ${kind}.${key} carries UI labels: ${JSON.stringify(def)}`);
          if (def.options)
            assert.ok(
              def.options.every((v) => typeof v === 'number'),
              `${category} ${kind}.${key} options`
            );
        }
      }
    }
  });

  test('an action carries the range of its value, a flag action carries none', () => {
    const lean = leanMissionProfile(categoryModel.missionProfile('dji_M300'));
    assert.deepEqual(lean.actions.yaw, { type: 'number', unit: 'deg', min: -180, max: 180, step: 1, default: 0 });
    assert.deepEqual(lean.actions.photo, {});
  });

  test('the profile follows the vehicle: no gimbal action for an x500 that has no gimbal', () => {
    const x500 = {
      id: 901,
      name: 'x500_1',
      category: 'px4_mavlink',
      protocol: 'mavlink',
      deviceModel: 'x500',
      attributes: { systemId: 1 },
    };
    const ofInterface = leanMissionProfile(categoryModel.missionProfile('px4_mavlink'));
    const ofDevice = leanMissionProfile(
      categoryModel.missionProfile('px4_mavlink', deviceModelsModel.missionRestrictionOf(x500))
    );
    assert.ok('gimbal' in ofInterface.actions, 'the interface encodes it');
    assert.equal('gimbal' in ofDevice.actions, false, 'the x500 cannot carry it');
  });
});

// What Smart-Flies writes into every route (modules/yaml.py route_attributes / print_Route) and into every waypoint.
// The contract has two halves, and the validator refuses a mission that breaks either:
//   - only the KEYS of the device's profile are written (an unknown key is an error);
//   - a select VALUE the profile does not offer is replaced by the profile's default (UAV.fit_Option in Smart-Flies:
//     `default` if it is an option, else the first option). Numbers are never changed.
// This mirrors fit_Option to check, against every real interface, that the value that actually goes out is accepted.
describe('what Smart-Flies emits is accepted by every interface that takes its keys', () => {
  const ROUTE_PARAMS = { mode_yaw: 2, mode_landing: 2, mode_gimbal: 0, idle_vel: 7, max_vel: 15 };
  const WAYPOINT_PARAMS = { speed: 15 };
  const ACTIONS = { gimbal: -90, yaw: 1.5 };
  const accepts = (def, value) => {
    if (def.options) return def.options.includes(value);
    return (def.min == null || value >= def.min) && (def.max == null || value <= def.max);
  };
  const fitted = (def, value) => {
    if (!def.options || def.options.includes(value)) return value;
    return def.options.includes(def.default) ? def.default : def.options[0];
  };

  for (const category of categoryModel.getAll()) {
    const lean = leanMissionProfile(categoryModel.missionProfile(category));
    if (!lean) continue;
    test(category, () => {
      const emitted = [
        ...Object.entries(ROUTE_PARAMS).map(([key, value]) => ['params', key, value]),
        ...Object.entries(WAYPOINT_PARAMS).map(([key, value]) => ['waypointParams', key, value]),
        ...Object.entries(ACTIONS).map(([key, value]) => ['actions', key, value]),
      ];
      for (const [kind, key, value] of emitted) {
        const def = lean[kind][key];
        if (!def) continue; // not in the profile: the planner leaves it out
        const sent = fitted(def, value);
        assert.ok(accepts(def, sent), `${category}: ${kind}.${key}=${sent} is not accepted by ${JSON.stringify(def)}`);
      }
    });
  }

  // These two were found by sending Smart-Flies' output through missionValidator for each interface. Keep them:
  // they are why the planner needs the profile at all (`TODO.md`: same keys for every drone).
  test('MAVLink leaves out mode_gimbal and max_vel, and does not offer the RC yaw mode Smart-Flies always asked for', () => {
    for (const category of ['px4_mavlink', 'ardupilot_mavlink']) {
      const { params } = leanMissionProfile(categoryModel.missionProfile(category));
      assert.equal('mode_gimbal' in params, false, `${category} mode_gimbal`);
      assert.equal('max_vel' in params, false, `${category} max_vel`);
      assert.equal(params.mode_yaw.options.includes(ROUTE_PARAMS.mode_yaw), false, `${category} offers RC yaw`);
    }
  });
});
