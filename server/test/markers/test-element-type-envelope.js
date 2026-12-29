// The simple geometry of a built-in type (type.yaml) is what a planner keeps clear
// of when the element is NOT the one being inspected, so it must contain the whole
// definition.yaml model in every state. Both are written by hand: this test is what
// stops them from drifting apart (the offshore turbine had r=28 for an r=82 rotor).
//
// Convention (the planner's lib/world.py): circle and rectangle are centred on the
// element's position, from the ground up to `height`; a rectangle's `width` is
// along X and `length` along Y with azimFront = 0. rpy is Rz·Ry·Rx (lib/model.py).
import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { parse } from 'yaml';
import { resolveDefinitionModel } from '../../models/markers/definitionResolver.js';
import { BUILTIN_ELEMENT_TYPES_DIR } from '../../models/markers/elementTypeStore.js';

const TOLERANCE_M = 0.01;
const ANGLE_STEP_DEG = 15;

// ─── Rigid transforms: {R: 3×3, t: [x, y, z]} ────────────────────────────────
const apply = (T, p) => T.R.map((row, i) => row[0] * p[0] + row[1] * p[1] + row[2] * p[2] + T.t[i]);
const compose = (A, B) => ({
  R: A.R.map((row) => [0, 1, 2].map((j) => row[0] * B.R[0][j] + row[1] * B.R[1][j] + row[2] * B.R[2][j])),
  t: apply(A, B.t),
});
const IDENTITY = {
  R: [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ],
  t: [0, 0, 0],
};

function axisAngle(axis, angle) {
  const n = Math.hypot(...axis);
  const [x, y, z] = axis.map((v) => v / n);
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const C = 1 - c;
  return [
    [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
    [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
    [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
  ];
}

function quaternionMatrix([x, y, z, w]) {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

function rpy([roll, pitch, yaw]) {
  const at = (axis, angle) => ({ R: axisAngle(axis, angle), t: [0, 0, 0] });
  return compose(compose(at([0, 0, 1], yaw), at([0, 1, 0], pitch)), at([1, 0, 0], roll)).R;
}

// ─── Primitives as "blobs": a world point plus how far the solid reaches from it
// horizontally (radial) and along X, Y and Z (reach). ─────────────────────────
const corners = (T, size, centre = [0, 0, 0]) =>
  [-1, 1].flatMap((sx) =>
    [-1, 1].flatMap((sy) =>
      [-1, 1].map((sz) => ({
        p: apply(
          T,
          [sx, sy, sz].map((s, i) => centre[i] + (s * size[i]) / 2)
        ),
        radial: 0,
        reach: [0, 0, 0],
      }))
    )
  );

const ball = (p, r) => ({ p, radial: r, reach: [r, r, r] });

function blobs(T, g) {
  const local = {
    R: g.quaternion ? quaternionMatrix(g.quaternion) : rpy(g.rotationEuler),
    t: g.position,
  };
  const M = compose(T, local);
  switch (g.type) {
    case 'box':
      return corners(M, g.size);
    case 'swept_box':
      return g.segments.flatMap((s) => corners(M, s.size, s.position));
    case 'beam':
      return corners(M, [...g.size, g.length], [0, 0, g.length / 2]);
    case 'sphere':
      return [ball(M.t, g.radius)];
    case 'capsule':
      return [ball(M.t, g.radius), ball(apply(M, [0, 0, g.length]), g.radius)];
    case 'cylinder': {
      // A disc of radius r normal to the axis reaches r·sqrt(1 - axis_k²) along k.
      const axis = [0, 1, 2].map((k) => M.R[k][2]);
      return [
        [M.t, g.radiusBottom],
        [apply(M, [0, 0, g.length]), g.radiusTop],
      ].map(([p, r]) => ({ p, radial: r, reach: axis.map((a) => r * Math.sqrt(Math.max(0, 1 - a * a))) }));
    }
    default:
      throw new Error(`Primitive without an envelope: ${g.type}`);
  }
}

function worldBlobs(model) {
  const byName = new Map(model.links.map((l) => [l.name, l]));
  const poses = new Map();
  const poseOf = (name) => {
    if (name === 'world') return IDENTITY;
    if (!poses.has(name)) {
      const { parent, origin, joint } = byName.get(name);
      let T = compose(poseOf(parent), { R: rpy(origin.rotationEuler), t: origin.position });
      if (joint.type === 'revolute') T = compose(T, { R: axisAngle(joint.axis, joint.angleRad), t: [0, 0, 0] });
      if (joint.type === 'prismatic') {
        T = compose(T, { R: IDENTITY.R, t: joint.axis.map((v) => v * joint.distance) });
      }
      poses.set(name, T);
    }
    return poses.get(name);
  };
  return model.links.flatMap((l) => l.geometry.flatMap((g) => blobs(poseOf(l.name), g)));
}

// ─── States to sweep: every combination of what each numeric state can take ──
function samples(key, entry) {
  const isEntry = entry !== null && typeof entry === 'object';
  const value = isEntry ? entry.value : entry;
  if (typeof value !== 'number') return null;
  const limits = isEntry ? entry.limits : undefined;
  // An angle without limits still turns all the way (a nacelle yaws anywhere).
  if (/_(heading|azimuth)_deg$/.test(key)) {
    return Array.from({ length: 360 / ANGLE_STEP_DEG }, (_, i) => i * ANGLE_STEP_DEG);
  }
  if (/_pitch_deg$/.test(key)) return [...new Set([value, 0, 90])];
  // Translations are linear: the two ends are enough.
  return limits ?? [value];
}

function stateCombinations(state) {
  return Object.entries(state ?? {}).reduce(
    (combos, [key, entry]) => {
      const values = samples(key, entry);
      return values ? combos.flatMap((c) => values.map((v) => ({ ...c, [key]: v }))) : combos;
    },
    [{}]
  );
}

/** What the model needs, over every swept state, to fit in each simple shape. */
function envelopeOf(source) {
  const state = parse(source, { merge: true }).state;
  const need = { radius: 0, width: 0, length: 0, height: 0 };
  for (const overrides of stateCombinations(state)) {
    for (const { p, radial, reach } of worldBlobs(resolveDefinitionModel(null, source, overrides))) {
      need.radius = Math.max(need.radius, Math.hypot(p[0], p[1]) + radial);
      need.width = Math.max(need.width, 2 * (Math.abs(p[0]) + reach[0]));
      need.length = Math.max(need.length, 2 * (Math.abs(p[1]) + reach[1]));
      need.height = Math.max(need.height, p[2] + reach[2]);
    }
  }
  return need;
}

const builtins = fs
  .readdirSync(BUILTIN_ELEMENT_TYPES_DIR)
  .filter((key) => fs.existsSync(path.join(BUILTIN_ELEMENT_TYPES_DIR, key, 'definition.yaml')));

describe('built-in element types: the simple geometry contains the definition', () => {
  test('there are definitions to check', () => assert.ok(builtins.length > 0));

  for (const key of builtins) {
    test(key, () => {
      const read = (file) => fs.readFileSync(path.join(BUILTIN_ELEMENT_TYPES_DIR, key, file), 'utf8');
      const { geometry_type: shape, dimensions } = parse(read('type.yaml')).attributes.geometry;
      const need = envelopeOf(read('definition.yaml'));
      const checked = shape === 'circle' ? ['radius', 'height'] : ['width', 'length', 'height'];

      const short = checked.filter((name) => dimensions[name] + TOLERANCE_M < need[name]);
      assert.deepEqual(
        short,
        [],
        `${key}: type.yaml is smaller than the model. ` +
          checked.map((n) => `${n} ${dimensions[n]} (needs ${need[n].toFixed(2)})`).join(', ')
      );
    });
  }
});
