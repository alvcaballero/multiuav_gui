import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {
  resolveDefinitionModel,
  resolveInstanceJoints,
  DefinitionResolveError,
} from '../../models/markers/definitionResolver.js';

// The git-tracked definition files, passed as `content` so the test exercises the
// real stored definitions without looking their (autoincrement) type id up in a DB.
const readDefinition = (key) =>
  fs.readFileSync(new URL(`../../config/element-types/${key}/definition.yaml`, import.meta.url), 'utf8');
const WIND_TURBINE_YAML = readDefinition('wind-turbine');
const GOLIATH_CRANE_YAML = readDefinition('goliath-crane');

describe('resolveDefinitionModel — windTurbine (real stored file)', () => {
  test('resolves without error, one entry per link', () => {
    const model = resolveDefinitionModel('windTurbine', WIND_TURBINE_YAML);
    assert.ok(model);
    assert.equal(model.format, 'insem/0.2');
    const names = model.links.map((l) => l.name).sort();
    assert.deepEqual(names, ['blade_A', 'blade_B', 'blade_C', 'hub', 'nacelle', 'tower']);
  });

  test('tower is a cylinder with numeric, non-NaN dimensions', () => {
    const model = resolveDefinitionModel('windTurbine', WIND_TURBINE_YAML);
    const tower = model.links.find((l) => l.name === 'tower');
    assert.equal(tower.parent, 'world');
    assert.equal(tower.joint.type, 'fixed');
    const [shell] = tower.geometry;
    assert.equal(shell.type, 'cylinder');
    assert.ok(Number.isFinite(shell.radiusBottom) && shell.radiusBottom > 0);
    assert.ok(Number.isFinite(shell.radiusTop) && shell.radiusTop > 0);
    assert.ok(Number.isFinite(shell.length) && shell.length > 0);
  });

  test('nacelle is revolute around Z with angle derived from nacelle_heading_deg=90', () => {
    const model = resolveDefinitionModel('windTurbine', WIND_TURBINE_YAML);
    const nacelle = model.links.find((l) => l.name === 'nacelle');
    assert.equal(nacelle.parent, 'tower');
    assert.equal(nacelle.joint.type, 'revolute');
    assert.deepEqual(nacelle.joint.axis, [0, 0, 1]);
    // value = "90 - nacelle_heading_deg + azim_front" = 90 - 90 + 0 = 0 deg (no instance: azim_front 0)
    assert.ok(Math.abs(nacelle.joint.angleRad) < 1e-9);
  });

  test('blade_A/B/C each resolve a swept_box into N box segments', () => {
    const model = resolveDefinitionModel('windTurbine', WIND_TURBINE_YAML);
    for (const name of ['blade_A', 'blade_B', 'blade_C']) {
      const blade = model.links.find((l) => l.name === name);
      assert.equal(blade.parent, 'hub');
      const [body] = blade.geometry;
      assert.equal(body.type, 'swept_box');
      assert.equal(body.segments.length, 24); // `segments: 24` in the real file
      for (const seg of body.segments) {
        assert.equal(seg.size.length, 3);
        assert.ok(seg.size.every((v) => Number.isFinite(v) && v > 0));
      }
    }
  });
});

describe('resolveDefinitionModel — content override (unsaved preview)', () => {
  const MINIMAL_YAML = [
    'format: insem/0.2',
    'parameters: { h: 10.0 }',
    'state: { yaw: 30 }',
    'links:',
    '  - name: pole',
    '    parent: world',
    '    joint: { type: fixed }',
    '    geometry: [{ type: cylinder, radius: 0.5, length: h }]',
  ].join('\n');

  test('resolves inline content directly, ignoring the stored file', () => {
    const model = resolveDefinitionModel('windTurbine', MINIMAL_YAML);
    assert.equal(model.links.length, 1);
    assert.equal(model.links[0].name, 'pole');
    assert.equal(model.links[0].geometry[0].length, 10);
  });

  test('a variable used but never defined gives a typed error with the right link', () => {
    const bad = MINIMAL_YAML.replace('radius: 0.5', 'radius: unknown_var');
    assert.throws(
      () => resolveDefinitionModel('windTurbine', bad),
      (err) => {
        assert.ok(err instanceof DefinitionResolveError);
        assert.equal(err.link, 'pole');
        assert.match(err.message, /Undefined variable "unknown_var"/);
        return true;
      }
    );
  });

  test('link resolution does not depend on declaration order', () => {
    const reordered = [
      'format: insem/0.2',
      'parameters: { h: 10.0 }',
      'state: { yaw: 30 }',
      'links:',
      '  - name: child',
      '    parent: pole',
      '    joint: { type: fixed }',
      '    geometry: [{ type: sphere, radius: 1 }]',
      '  - name: pole',
      '    parent: world',
      '    joint: { type: fixed }',
      '    geometry: [{ type: cylinder, radius: 0.5, length: h }]',
    ].join('\n');
    const model = resolveDefinitionModel('windTurbine', reordered);
    assert.equal(model.links.length, 2);
    const child = model.links.find((l) => l.name === 'child');
    assert.equal(child.parent, 'pole');
    assert.equal(child.geometry[0].radius, 1);
  });

  test('state overrides are applied before derived values and link resolution', () => {
    const previewable = [
      'format: insem/0.2',
      'state: { yaw: 30 }',
      'derived: { doubled_yaw: "yaw * 2" }',
      'links:',
      '  - name: arm',
      '    parent: world',
      '    joint: { type: revolute, axis: [0, 0, 1], value: yaw }',
      '    geometry: [{ type: box, size: [1, 1, doubled_yaw] }]',
    ].join('\n');

    const model = resolveDefinitionModel('windTurbine', previewable, { yaw: 45 });
    const arm = model.links[0];
    assert.ok(Math.abs(arm.joint.angleRad - Math.PI / 4) < 1e-9);
    assert.deepEqual(arm.geometry[0].size, [1, 1, 90]);
  });

  test('rejects unknown and non-numeric state overrides', () => {
    assert.throws(
      () => resolveDefinitionModel('windTurbine', MINIMAL_YAML, { missing: 10 }),
      /Unknown state override "missing"/
    );
    assert.throws(
      () => resolveDefinitionModel('windTurbine', MINIMAL_YAML, { yaw: 'east' }),
      /State override "yaw" must be a finite number/
    );
  });
});

describe('resolveDefinitionModel — prismatic joint (synthetic, mirrors goliathCrane)', () => {
  const PRISMATIC_YAML = [
    'format: insem/0.2',
    'state: { gantry_position_m: { value: -20, unit: " m" } }',
    'links:',
    '  - name: gantry',
    '    parent: world',
    '    joint: { type: prismatic, axis: [0, 1, 0], value: gantry_position_m }',
    '    geometry: [{ type: box, size: [1, 1, 1] }]',
  ].join('\n');

  test('resolves a prismatic joint into axis + distance from state', () => {
    const model = resolveDefinitionModel('windTurbine', PRISMATIC_YAML);
    const gantry = model.links.find((l) => l.name === 'gantry');
    assert.equal(gantry.joint.type, 'prismatic');
    assert.deepEqual(gantry.joint.axis, [0, 1, 0]);
    assert.equal(gantry.joint.distance, -20);
  });
});

describe('resolveDefinitionModel — goliathCrane (real stored file, beam/capsule)', () => {
  test('resolves every link, including ones built entirely from beam/capsule', () => {
    const model = resolveDefinitionModel('goliathCrane', GOLIATH_CRANE_YAML);
    assert.ok(model);
    const names = model.links.map((l) => l.name).sort();
    assert.ok(names.includes('end_ties'));
    assert.ok(names.includes('rigid_leg'));
    assert.ok(names.includes('upper_hoist'));
    assert.ok(names.includes('lower_hoist'));
  });

  test('end_ties beams resolve position/quaternion/length/size as finite numbers', () => {
    const model = resolveDefinitionModel('goliathCrane', GOLIATH_CRANE_YAML);
    const endTies = model.links.find((l) => l.name === 'end_ties');
    for (const beam of endTies.geometry) {
      assert.equal(beam.type, 'beam');
      assert.equal(beam.position.length, 3);
      assert.ok(beam.position.every(Number.isFinite));
      assert.equal(beam.quaternion.length, 4);
      assert.ok(beam.quaternion.every(Number.isFinite));
      const [qx, qy, qz, qw] = beam.quaternion;
      assert.ok(Math.abs(Math.hypot(qx, qy, qz, qw) - 1) < 1e-9); // must stay a unit quaternion
      assert.ok(Number.isFinite(beam.length) && beam.length > 0);
      assert.deepEqual(beam.size, [3.0, 2.5]); // [depth, width] from `width: 2.5, depth: 3.0`
    }
  });

  test('a beam with no explicit depth falls back to width (square section)', () => {
    // rigid_leg's columns only set `width`, matching insem.py's
    // `g.get("depth", g["width"])` default.
    const model = resolveDefinitionModel('goliathCrane', GOLIATH_CRANE_YAML);
    const rigidLeg = model.links.find((l) => l.name === 'rigid_leg');
    const col = rigidLeg.geometry.find((g) => g.id === 'col_N');
    assert.deepEqual(col.size, [3.2, 3.2]); // rigid_section = 3.2
  });

  test('upper_hoist/lower_hoist ropes resolve as capsules with the configured radius', () => {
    const model = resolveDefinitionModel('goliathCrane', GOLIATH_CRANE_YAML);
    for (const linkName of ['upper_hoist', 'lower_hoist']) {
      const hoist = model.links.find((l) => l.name === linkName);
      const ropes = hoist.geometry.find((g) => g.id === 'ropes');
      assert.equal(ropes.type, 'capsule');
      assert.equal(ropes.radius, 0.8); // rope_radius
      assert.ok(Number.isFinite(ropes.length) && ropes.length > 0);
      assert.deepEqual(ropes.position, [0, 0, 0]); // a = [0, 0, 0]
      const [qx, qy, qz, qw] = ropes.quaternion;
      assert.ok(Math.abs(Math.hypot(qx, qy, qz, qw) - 1) < 1e-9);
    }
  });
});

describe('resolveDefinitionModel — missing type', () => {
  test('returns null when the type has no stored definition and no content given', () => {
    const model = resolveDefinitionModel('no_such_type_at_all');
    assert.equal(model, null);
  });
});

// What the 3D scene poses each item's GLB with (client scene3d/models/applyJoints.js).
describe('resolveInstanceJoints — an item state as joint angles (windTurbine)', () => {
  const deg = (rad) => (rad * 180) / Math.PI;
  const byName = (joints) => Object.fromEntries(joints.map((j) => [j.name, j.joint]));
  const content = WIND_TURBINE_YAML;

  test('only the moving links, with the same joint shape as resolveDefinitionModel', () => {
    const joints = resolveInstanceJoints('windTurbine', {}, { content });
    assert.deepEqual(joints.map((j) => j.name).sort(), ['blade_A', 'blade_B', 'blade_C', 'hub', 'nacelle']);
    const model = resolveDefinitionModel('windTurbine', WIND_TURBINE_YAML);
    for (const { name, joint } of joints) {
      assert.deepEqual(joint, model.links.find((l) => l.name === name).joint);
    }
  });

  test('the state of the item moves the joints (heading 240 → 90 - 240 = -150°)', () => {
    const joints = byName(
      resolveInstanceJoints(
        'windTurbine',
        { nacelle_heading_deg: 240, rotor_azimuth_deg: 180, blade_pitch_deg: 90 },
        { content }
      )
    );
    assert.ok(Math.abs(deg(joints.nacelle.angleRad) - -150) < 1e-9);
    assert.deepEqual(joints.nacelle.axis, [0, 0, 1]);
    assert.ok(Math.abs(deg(joints.hub.angleRad) - 180) < 1e-9);
    for (const blade of ['blade_A', 'blade_B', 'blade_C']) {
      assert.ok(Math.abs(deg(joints[blade].angleRad) - 90) < 1e-9);
    }
  });

  test('what is not numeric state is ignored, never refused: the rest keeps the YAML default', () => {
    const joints = byName(
      resolveInstanceJoints(
        'windTurbine',
        // unknown key, string for a numeric state, the string state of the YAML, a NaN
        { color: 3, nacelle_heading_deg: '240', operational_status: 'running', rotor_azimuth_deg: NaN },
        { content }
      )
    );
    assert.ok(Math.abs(joints.nacelle.angleRad) < 1e-9); // YAML default heading 90 → 0
    assert.ok(Math.abs(joints.hub.angleRad) < 1e-9); // YAML default azimuth 0
    assert.ok(Math.abs(deg(joints.blade_A.angleRad) - 2) < 1e-9); // YAML default pitch 2
  });

  test('an item without attributes gets the YAML defaults', () => {
    assert.deepEqual(
      resolveInstanceJoints('windTurbine', null, { content }),
      resolveInstanceJoints('windTurbine', {}, { content })
    );
  });

  test('a type with no stored definition → null (drawn as it is)', () => {
    assert.equal(resolveInstanceJoints('no_such_type_at_all', { a: 1 }), null);
  });

  // The tower is rotated by azimFront (compass, clockwise = -azimFront about +z), the
  // nacelle on top of it: compass heading of the rotor = azimFront - (joint - 90).
  const rotorCompass = (joints, azimFront) => (((azimFront - (deg(joints.nacelle.angleRad) - 90)) % 360) + 360) % 360;

  test('nacelle_heading_deg is ABSOLUTE: the rotor faces it whatever the azimFront', () => {
    for (const azimFront of [0, 30, 135, 290]) {
      const joints = byName(resolveInstanceJoints('windTurbine', { nacelle_heading_deg: 240 }, { azimFront, content }));
      assert.ok(Math.abs(rotorCompass(joints, azimFront) - 240) < 1e-9, `azimFront ${azimFront}`);
    }
  });

  test('only the nacelle reads azimFront: rotor azimuth and pitch stay relative to their link', () => {
    const state = { nacelle_heading_deg: 240, rotor_azimuth_deg: 180, blade_pitch_deg: 90 };
    const at0 = byName(resolveInstanceJoints('windTurbine', state, { azimFront: 0, content }));
    const at30 = byName(resolveInstanceJoints('windTurbine', state, { azimFront: 30, content }));
    assert.ok(Math.abs(deg(at30.nacelle.angleRad - at0.nacelle.angleRad) - 30) < 1e-9);
    for (const name of ['hub', 'blade_A', 'blade_B', 'blade_C']) {
      assert.deepEqual(at30[name], at0[name], name);
    }
  });

  test('a null azimFront (column not set) counts as 0', () => {
    assert.deepEqual(
      resolveInstanceJoints('windTurbine', {}, { azimFront: null, content }),
      resolveInstanceJoints('windTurbine', {}, { azimFront: 0, content })
    );
  });

  test('the editor preview has no instance: azim_front is 0 there', () => {
    const nacelle = resolveDefinitionModel('windTurbine', content, { nacelle_heading_deg: 240 }).links.find(
      (l) => l.name === 'nacelle'
    );
    assert.ok(Math.abs(deg(nacelle.joint.angleRad) - -150) < 1e-9);
  });

  test('a definition cannot declare azim_front itself: it is reserved', () => {
    const own = content.replace('hub_height: 80.0', 'hub_height: 80.0\n  azim_front: 12');
    assert.notEqual(own, content);
    assert.throws(() => resolveInstanceJoints('windTurbine', {}, { content: own }), DefinitionResolveError);
    assert.throws(() => resolveDefinitionModel('windTurbine', own), /reserved/);
  });
});
