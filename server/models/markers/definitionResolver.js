// Resolves a type's stored .yaml semantic/parametric model (wtsem-type/0.2's
// `state_defaults`, or insem/0.2's `state`/`links`) into a plain JSON tree
// the client can map directly to React Three Fiber `<group>`/`<mesh>`
// elements — no expressions, no YAML, left for the client to parse.
//
// Deliberately does NOT compose origin-rotation and joint-rotation into a
// single matrix and decompose it back to one Euler triple server-side (that
// needs general matrix→Euler decomposition, which has real edge cases at
// gimbal lock). Instead each link carries its `origin` (position +
// rotationEuler, straight from `xyz`/`rpy_deg` — no decomposition needed,
// it's already an Euler triple) and its `joint` (axis + angle for revolute,
// axis + distance for prismatic) SEPARATELY. The client nests two groups per
// link and lets Three.js's own Quaternion/axis-angle machinery do the
// arbitrary-axis composition — exactly what it's already good at.
//
// Verified against /home/grvc/work/px4/wtsem/insem/insem.py (reference only,
// not modified): `ev()` (namespace/expression eval), `_kinematics()` (joint
// composition — this resolver computes only the LOCAL per-link transform,
// skipping the `done[parent] @` world-accumulation step, since a link's own
// origin/joint never depends on another link's resolved transform — only on
// the shared `parameters`/`state`/`derived` namespace), `build_prim`
// (primitive shapes), `Table` (swept_box chord/thickness interpolation).

import { parse } from 'yaml';
import fs from 'fs';
import { elementTypesModel } from './elementTypes.js';
import { evaluateExpression } from './safeExpr.js';

export class DefinitionResolveError extends Error {
  constructor(message, { link = null, expression = null } = {}) {
    super(message);
    this.name = 'DefinitionResolveError';
    this.link = link;
    this.expression = expression;
  }
}

function evalScalar(x, ns) {
  if (x === undefined || x === null) return undefined;
  if (isLinearForm(x)) return linearValue(x, ns);
  if (typeof x === 'number') return x;
  if (typeof x === 'boolean') return x ? 1 : 0;
  if (typeof x === 'string') {
    try {
      return evaluateExpression(x, ns);
    } catch (err) {
      throw new DefinitionResolveError(err.message, { expression: x });
    }
  }
  throw new DefinitionResolveError(`Expected a number or expression, got ${JSON.stringify(x)}`, {
    expression: String(x),
  });
}

function evalArray(arr, ns, fallback) {
  const source = arr ?? fallback;
  if (!Array.isArray(source)) {
    throw new DefinitionResolveError(`Expected an array, got ${JSON.stringify(source)}`);
  }
  return source.map((v) => evalScalar(v, ns));
}

// `origin`/`pose` blocks share the same shape: `{xyz: [...], rpy_deg: [...]}`.
// rpy_deg (roll, pitch, yaw, degrees) maps directly to Three.js's default
// Euler order 'XYZ' in radians — verified against insem.py's `rpy_matrix`
// (`Rz(yaw) @ Ry(pitch) @ Rx(roll)`), the same composition Three.js's
// default XYZ Euler order builds.
function evalPose(pose, ns) {
  const position = evalArray(pose?.xyz, ns, [0, 0, 0]);
  const rpyDeg = evalArray(pose?.rpy_deg, ns, [0, 0, 0]);
  const rotationEuler = rpyDeg.map((deg) => (deg * Math.PI) / 180);
  return { position, rotationEuler };
}

function vecSub(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function vecLength(v) {
  return Math.hypot(v[0], v[1], v[2]);
}

function unitVec(v) {
  const len = vecLength(v) || 1;
  return [v[0] / len, v[1] / len, v[2] / len];
}

function dot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

// A `capsule`/`beam` primitive runs from point `a` to point `b` (its own
// local Z axis), not a fixed `pose` — this builds the rotation that aligns
// canonical +Z with that direction, with `up` fixing the twist around it
// (defaults matching insem.py's `frame_from_axis`: world +Z, or +X if the
// segment is nearly vertical). Verified 1:1 against insem.py lines 112-119.
function frameFromAxis(a, b, up) {
  const z = unitVec(vecSub(b, a));
  const upVec = up ?? (Math.abs(z[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]);
  const x = unitVec(
    vecSub(
      upVec,
      z.map((v) => v * dot(upVec, z))
    )
  );
  const y = cross(z, x);
  // Rotation matrix with columns [x, y, z] — m[row][col].
  return [
    [x[0], y[0], z[0]],
    [x[1], y[1], z[1]],
    [x[2], y[2], z[2]],
  ];
}

// Standard (Shepperd) rotation-matrix -> quaternion conversion — numerically
// stable across all rotations, unlike a matrix -> Euler decomposition (no
// gimbal-lock edge case to worry about). Returns [x, y, z, w].
function matrixToQuaternion(m) {
  const [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]] = m;
  const trace = m00 + m11 + m22;
  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1);
    return [(m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s, 0.25 / s];
  }
  if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
    return [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s];
  }
  if (m11 > m22) {
    const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
    return [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s];
  }
  const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
  return [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s];
}

function linterp(f, xs, ys) {
  if (f <= xs[0]) return ys[0];
  if (f >= xs[xs.length - 1]) return ys[ys.length - 1];
  for (let i = 0; i < xs.length - 1; i++) {
    if (f >= xs[i] && f <= xs[i + 1]) {
      const t = (f - xs[i]) / (xs[i + 1] - xs[i]);
      return ys[i] + t * (ys[i + 1] - ys[i]);
    }
  }
  return ys[ys.length - 1];
}

// A `width`/`depth` spec on a swept_box is one of: `{table: "name"}`
// (reference into the top-level `tables:` block), `{stations, values}`
// (inline table), or a plain scalar/expression (constant across the span).
function buildTable(spec, ns, resolvedTables) {
  if (spec && typeof spec === 'object' && !Array.isArray(spec) && 'table' in spec) {
    const named = resolvedTables[spec.table];
    if (!named) throw new DefinitionResolveError(`Unknown table "${spec.table}"`);
    return (f) => linterp(f, named.stations, named.values);
  }
  if (spec && typeof spec === 'object' && !Array.isArray(spec) && ('stations' in spec || 'values' in spec)) {
    const stations = evalArray(spec.stations, ns);
    const values = evalArray(spec.values, ns);
    return (f) => linterp(f, stations, values);
  }
  const constant = evalScalar(spec, ns);
  return () => constant;
}

function resolveTables(doc, ns) {
  const out = {};
  for (const [key, spec] of Object.entries(doc.tables || {})) {
    out[key] = { stations: evalArray(spec.stations, ns), values: evalArray(spec.values, ns) };
  }
  return out;
}

// `state_defaults` (wtsem-type/0.2, flat {key: scalar}) or `state`
// (insem/0.2, {key: scalar} OR {key: {value, unit?, limits?, ...}} — mixed
// within the same file). Only NUMERIC entries join the arithmetic namespace
// — a string like `operational_status: parked` can't be used in an
// expression, same as insem.py's `ns` construction (line 341).
function applyStateOverrides(state, ns, overrides) {
  if (overrides === undefined) return;
  if (!overrides || typeof overrides !== 'object' || Array.isArray(overrides)) {
    throw new DefinitionResolveError('State overrides must be an object');
  }

  for (const [key, value] of Object.entries(overrides)) {
    if (!Object.hasOwn(state, key)) {
      throw new DefinitionResolveError(`Unknown state override "${key}"`, { link: `state.${key}` });
    }
    const entry = state[key];
    const originalValue =
      entry && typeof entry === 'object' && !Array.isArray(entry) && 'value' in entry ? entry.value : entry;
    if (typeof originalValue !== 'number' || typeof value !== 'number' || !Number.isFinite(value)) {
      throw new DefinitionResolveError(`State override "${key}" must be a finite number`, {
        link: `state.${key}`,
      });
    }
    ns[key] = value;
  }
}

// The instance's own azimFront (compass, clockwise), the one variable a
// definition can read that is not its own: the tower is already rotated by it,
// so an ABSOLUTE heading (the wind turbine's `nacelle_heading_deg`) has to
// subtract it — `90 - nacelle_heading_deg + azim_front`. eve's Model (lib/model.py)
// exposes it under the same name. 0 where there is no instance (the editor preview,
// which draws the model unrotated).
const AZIM_FRONT = 'azim_front';

// ─── Linear state form (insem 0.3; docs/insem/schema-plan.md › 8) ────────────
// The state of an instance (and its azimFront) enters a definition ONLY through
// `{state: <name>, scale?: <expr>, offset?: <expr>, azim_front?: <bool>}` =
// `offset + scale·state (+ azim_front)`, never inside an expression string. So the
// GCS evaluates a definition ONCE per type (evaluateDefinition: scale/offset to
// numbers, the form kept) and each reader resolves the form with the instance's
// state, without an expression parser (the planner, lib/model.py). A plain object
// with `state` is recognised by its structure, like a table (`table`/`stations`).
const LINEAR_KEYS = new Set(['state', 'scale', 'offset', AZIM_FRONT]);
// The numeric state keys of the definition, kept in the namespace under a symbol:
// evaluateExpression only reads own STRING keys, so an expression cannot reach it.
const STATE_KEYS = Symbol('stateKeys');

export function isLinearForm(x) {
  return x !== null && typeof x === 'object' && !Array.isArray(x) && Object.hasOwn(x, 'state');
}

const stateDefault = (entry) =>
  entry && typeof entry === 'object' && !Array.isArray(entry) && 'value' in entry ? entry.value : entry;

function numericStateKeys(state) {
  return new Set(Object.keys(state).filter((key) => typeof stateDefault(state[key]) === 'number'));
}

// The shape of a linear form, the same for both modes: unknown keys, a `state`
// that is not a declared numeric state, or a non-boolean `azim_front` are refused.
function checkLinearForm(form, ns) {
  const unknown = Object.keys(form).filter((key) => !LINEAR_KEYS.has(key));
  if (unknown.length) {
    throw new DefinitionResolveError(
      `Linear state form with unknown keys ${JSON.stringify(unknown)} (allowed: state, scale, offset, azim_front)`
    );
  }
  if (typeof form.state !== 'string' || !ns[STATE_KEYS]?.has(form.state)) {
    throw new DefinitionResolveError(`Linear state form: "${form.state}" is not a numeric state declared in \`state\``);
  }
  if (form[AZIM_FRONT] !== undefined && typeof form[AZIM_FRONT] !== 'boolean') {
    throw new DefinitionResolveError(`Linear state form: "${AZIM_FRONT}" must be true or false`);
  }
}

// The value of a linear form for ONE instance: `ns` carries its state and azimFront.
function linearValue(form, ns) {
  checkLinearForm(form, ns);
  const scale = form.scale === undefined ? 1 : evalScalar(form.scale, ns);
  const offset = form.offset === undefined ? 0 : evalScalar(form.offset, ns);
  return offset + scale * ns[form.state] + (form[AZIM_FRONT] ? ns[AZIM_FRONT] : 0);
}

function buildNamespace(doc, overrides, azimFront = 0) {
  const state = doc.state || doc.state_defaults || {};
  checkReserved(doc, state);
  const ns = { [STATE_KEYS]: numericStateKeys(state) };
  for (const [key, value] of Object.entries(doc.parameters || {})) {
    if (isLinearForm(value)) {
      throw new DefinitionResolveError('A parameter cannot depend on the state', { link: `parameters.${key}` });
    }
    ns[key] = evalScalar(value, ns);
  }
  for (const [key, entry] of Object.entries(state)) {
    const value = stateDefault(entry);
    if (typeof value === 'number') ns[key] = value;
  }
  applyStateOverrides(state, ns, overrides);
  ns[AZIM_FRONT] = Number.isFinite(azimFront) ? azimFront : 0;
  for (const [key, expr] of Object.entries(doc.derived || {})) {
    try {
      if (isLinearForm(expr)) {
        throw new DefinitionResolveError('A derived value cannot depend on the state');
      }
      ns[key] = evalScalar(expr, ns);
    } catch (err) {
      if (err instanceof DefinitionResolveError) {
        err.link = err.link ?? `derived.${key}`;
      }
      throw err;
    }
  }
  return ns;
}

function checkReserved(doc, state) {
  for (const block of [doc.parameters, state, doc.derived]) {
    if (block && Object.hasOwn(block, AZIM_FRONT)) {
      throw new DefinitionResolveError(`"${AZIM_FRONT}" is reserved: it is the instance's azimFront`, {
        link: AZIM_FRONT,
      });
    }
  }
}

// `capsule`/`beam` don't have a `pose` at all — they run from point `a` to
// point `b`, so their position/orientation comes from `frameFromAxis`
// instead of `evalPose`. Mirrors insem.py's `build_prim` (`T = H(frame_from_axis(a, b, g.get("up")), a)`).
function resolveAxisPrimitive(g, ns) {
  const a = evalArray(g.a, ns);
  const b = evalArray(g.b, ns);
  const up = g.up ? evalArray(g.up, ns) : undefined;
  const quaternion = matrixToQuaternion(frameFromAxis(a, b, up));
  const length = vecLength(vecSub(b, a));
  return { position: a, quaternion, length };
}

function resolveGeometryItem(g, index, ns, resolvedTables) {
  const id = g.id ?? `p${index}`;
  switch (g.type) {
    case 'box': {
      const { position, rotationEuler } = evalPose(g.pose, ns);
      return { id, type: 'box', size: evalArray(g.size, ns), position, rotationEuler };
    }
    case 'sphere': {
      const { position, rotationEuler } = evalPose(g.pose, ns);
      return { id, type: 'sphere', radius: evalScalar(g.radius, ns), position, rotationEuler };
    }
    case 'cylinder': {
      const { position, rotationEuler } = evalPose(g.pose, ns);
      const radiusBottom = evalScalar(g.radius_bottom ?? g.radius, ns);
      const radiusTop = evalScalar(g.radius_top ?? g.radius, ns);
      return {
        id,
        type: 'cylinder',
        radiusBottom,
        radiusTop,
        length: evalScalar(g.length, ns),
        position,
        rotationEuler,
      };
    }
    case 'swept_box': {
      const { position, rotationEuler } = evalPose(g.pose, ns);
      const length = evalScalar(g.length, ns);
      const segmentCount = Math.max(1, Math.round(evalScalar(g.segments ?? 20, ns)));
      const widthTable = buildTable(g.width, ns, resolvedTables);
      const depthTable = buildTable(g.depth, ns, resolvedTables);
      const segments = [];
      for (let i = 0; i < segmentCount; i++) {
        const z0 = (length * i) / segmentCount;
        const z1 = (length * (i + 1)) / segmentCount;
        const w = Math.max(widthTable(z0 / length), widthTable(z1 / length));
        const d = Math.max(depthTable(z0 / length), depthTable(z1 / length));
        segments.push({ position: [0, 0, (z0 + z1) / 2], size: [d, w, z1 - z0] });
      }
      return { id, type: 'swept_box', position, rotationEuler, segments };
    }
    case 'capsule': {
      const { position, quaternion, length } = resolveAxisPrimitive(g, ns);
      return { id, type: 'capsule', radius: evalScalar(g.radius, ns), length, position, quaternion };
    }
    case 'beam': {
      const { position, quaternion, length } = resolveAxisPrimitive(g, ns);
      const width = evalScalar(g.width, ns);
      const depth = evalScalar(g.depth ?? g.width, ns);
      return { id, type: 'beam', size: [depth, width], length, position, quaternion };
    }
    default:
      throw new DefinitionResolveError(`Unsupported primitive type "${g.type}"`);
  }
}

function resolveJoint(joint, ns) {
  const type = joint?.type ?? 'fixed';
  if (type === 'fixed') return { type: 'fixed' };
  if (type === 'revolute') {
    const axis = evalArray(joint.axis, ns, [0, 0, 1]);
    const angleDeg = evalScalar(joint.value, ns) ?? 0;
    return { type: 'revolute', axis, angleRad: (angleDeg * Math.PI) / 180 };
  }
  if (type === 'prismatic') {
    const axis = evalArray(joint.axis, ns, [1, 0, 0]);
    const norm = Math.hypot(...axis) || 1;
    const distance = evalScalar(joint.value, ns) ?? 0;
    return { type: 'prismatic', axis: axis.map((v) => v / norm), distance };
  }
  throw new DefinitionResolveError(`Unsupported joint type "${type}"`);
}

function resolveLink(link, ns, resolvedTables) {
  try {
    const origin = evalPose(link.joint?.origin, ns);
    const joint = resolveJoint(link.joint, ns);
    const rawGeometry = Array.isArray(link.geometry) ? link.geometry : link.geometry ? [link.geometry] : [];
    const geometry = rawGeometry.map((g, i) => resolveGeometryItem(g, i, ns, resolvedTables));
    return { name: link.name, parent: link.parent || 'world', origin, joint, geometry };
  } catch (err) {
    if (err instanceof DefinitionResolveError) {
      err.link = err.link ?? link.name;
      throw err;
    }
    throw new DefinitionResolveError(err.message, { link: link.name });
  }
}

function parseDefinition(source) {
  try {
    // `merge: true` — the wind turbine's blade_A/B/C links share their
    // geometry/semantic/inspection via a YAML merge key (`<<: *blade_template`,
    // see windTurbine's definition.yaml). Without this option the `yaml`
    // package leaves `<<` as a literal key instead of expanding it, so
    // `link.geometry` silently comes back undefined for every merged link.
    return parse(source, { merge: true });
  } catch (err) {
    throw new DefinitionResolveError(`Invalid YAML: ${err.message}`);
  }
}

/**
 * Resolves a type's definition file into a plain link tree, evaluating every
 * expression against `parameters`+`state`+`derived`. `content`, when given,
 * is evaluated directly (e.g. an unsaved edit in the client's YAML editor) —
 * otherwise the type's stored file on disk is read. Throws
 * DefinitionResolveError with `{link, expression, message}` on the first
 * evaluation failure — never a partial/best-effort result.
 */
export function resolveDefinitionModel(id, content, overrides) {
  let source = content;
  if (source === undefined) {
    const filePath = elementTypesModel.getAssetPath(id, 'definition');
    if (!filePath) return null;
    source = fs.readFileSync(filePath, 'utf8');
  }

  const doc = parseDefinition(source);
  const ns = buildNamespace(doc, overrides);
  const resolvedTables = resolveTables(doc, ns);
  const links = (doc.links || []).map((link) => resolveLink(link, ns, resolvedTables));

  return { format: doc.format ?? null, links };
}

// ─── One evaluation per type: the planner's input ────────────────────────────
// docs/insem/schema-plan.md › 8. Same document, with every `expr` key turned into a
// number: only those keys are evaluated (names, vocabulary and text are left as they
// are, so a text key can never break it: D7). The state never enters an expression
// here: the namespace is parameters + derived only, and a linear form is kept with
// numeric scale/offset for the planner to resolve per instance. So the result is the
// same for every instance of the type. Unknown keys inside a link are passed through
// untouched (rejecting them is the 0.3 schema's job, phase 4); unknown top-level keys
// are dropped, since today they only hold YAML anchors.
//
// `format` says which stage a document is: the source is `insem/<version>`, the
// evaluated one `insem-evaluated/<version>` (same version). "Evaluated" means it holds
// no expression: only numbers and linear forms, so it is read with no interpreter. It
// says nothing about any instance: the state is still to be applied.

const SOURCE_FORMAT = /^insem\/(\S+)$/;
export const EVALUATED_PREFIX = 'insem-evaluated/';
export const isEvaluatedFormat = (format) => typeof format === 'string' && format.startsWith(EVALUATED_PREFIX);

const TOP_LEVEL_KEYS = [
  'format',
  'asset',
  'parameters',
  'state',
  'state_defaults',
  'derived',
  'tables',
  'overview',
  'links',
];
const OFFSET_KEYWORDS = new Set(['half_width', 'half_depth', 'radius']);
const SCALAR_GEOMETRY_KEYS = ['radius', 'radius_bottom', 'radius_top', 'length', 'segments'];
const VECTOR_GEOMETRY_KEYS = ['size', 'a', 'b', 'up'];

const isPlainObject = (x) => x !== null && typeof x === 'object' && !Array.isArray(x);
const isTableSpec = (x) => isPlainObject(x) && ('table' in x || 'stations' in x || 'values' in x);

// The state names (and azim_front) an expression mentions, for a useful error.
function stateNamesIn(expr, ns) {
  const names = expr.match(/[A-Za-z_][A-Za-z0-9_]*/g) || [];
  return [...new Set(names.filter((name) => ns[STATE_KEYS].has(name) || name === AZIM_FRONT))];
}

function constScalar(x, ns, where) {
  if (typeof x === 'number') return x;
  if (typeof x === 'string') {
    try {
      return evaluateExpression(x, ns);
    } catch (err) {
      const used = stateNamesIn(x, ns);
      const message = used.length
        ? `Uses the state (${used.join(', ')}) inside an expression: the state only enters through the linear form {state, scale, offset, azim_front}`
        : err.message;
      throw new DefinitionResolveError(message, { link: where, expression: x });
    }
  }
  throw new DefinitionResolveError(`Expected a number or expression, got ${JSON.stringify(x)}`, {
    link: where,
    expression: String(x),
  });
}

// An `expr` key: a number, an expression of constants, or a linear form, kept with
// numeric scale/offset (defaults written out, so the reader needs none).
function constSlot(x, ns, where) {
  if (!isLinearForm(x)) return constScalar(x, ns, where);
  try {
    checkLinearForm(x, ns);
  } catch (err) {
    err.link = where;
    throw err;
  }
  const form = {
    state: x.state,
    scale: x.scale === undefined ? 1 : constScalar(x.scale, ns, `${where}.scale`),
    offset: x.offset === undefined ? 0 : constScalar(x.offset, ns, `${where}.offset`),
  };
  if (x[AZIM_FRONT]) form[AZIM_FRONT] = true;
  return form;
}

// A list of `expr` keys, nested lists included (`views`, `axis`).
function constArray(arr, ns, where) {
  if (!Array.isArray(arr)) {
    throw new DefinitionResolveError(`Expected a list, got ${JSON.stringify(arr)}`, { link: where });
  }
  return arr.map((v, i) =>
    Array.isArray(v) ? constArray(v, ns, `${where}[${i}]`) : constSlot(v, ns, `${where}[${i}]`)
  );
}

// Copies `src`, replacing the given keys (when present) by fn(value, path).
function withEvaluated(src, where, fields) {
  const out = { ...src };
  for (const [key, fn] of Object.entries(fields)) {
    if (Object.hasOwn(src, key)) out[key] = fn(src[key], `${where}.${key}`);
  }
  return out;
}

function constPose(pose, ns, where) {
  if (!isPlainObject(pose)) throw new DefinitionResolveError('Expected {xyz, rpy_deg}', { link: where });
  const arr = (v, p) => constArray(v, ns, p);
  return withEvaluated(pose, where, { xyz: arr, rpy_deg: arr });
}

// `width`/`depth` of a primitive, `offset` given as a table: a named table, an inline
// table or a scalar/linear form.
function constTableOrSlot(spec, ns, tables, where) {
  if (isPlainObject(spec) && 'table' in spec) {
    if (!Object.hasOwn(tables, spec.table)) {
      throw new DefinitionResolveError(`Unknown table "${spec.table}"`, { link: where });
    }
    return { ...spec };
  }
  if (isTableSpec(spec)) {
    const arr = (v, p) => constArray(v, ns, p);
    return withEvaluated(spec, where, { stations: arr, values: arr });
  }
  return constSlot(spec, ns, where);
}

function constGeometry(g, ns, tables, where) {
  if (!isPlainObject(g)) throw new DefinitionResolveError('A primitive must be a mapping', { link: where });
  const fields = { pose: (v, p) => constPose(v, ns, p) };
  for (const key of SCALAR_GEOMETRY_KEYS) fields[key] = (v, p) => constSlot(v, ns, p);
  for (const key of VECTOR_GEOMETRY_KEYS) fields[key] = (v, p) => constArray(v, ns, p);
  fields.width = (v, p) => constTableOrSlot(v, ns, tables, p);
  fields.depth = (v, p) => constTableOrSlot(v, ns, tables, p);
  return withEvaluated(g, where, fields);
}

// `at`/`at_m`: a fraction (or metres) or a [from, to] range.
const constPointOrRange = (ns) => (v, p) => (Array.isArray(v) ? constArray(v, ns, p) : constSlot(v, ns, p));

function constSurface(s, ns, tables, where) {
  const arr = (v, p) => constArray(v, ns, p);
  return withEvaluated(s, where, {
    axis: arr,
    position: arr,
    views: arr,
    // `±x/±y/±z` (frame of the primitive) stays; a vector (frame of the link) is evaluated.
    direction: (v, p) => (Array.isArray(v) ? constArray(v, ns, p) : v),
    // A keyword stays; a table, a number, an expression or a linear form is evaluated.
    offset: (v, p) => (typeof v === 'string' && OFFSET_KEYWORDS.has(v) ? v : constTableOrSlot(v, ns, tables, p)),
  });
}

function constFeature(f, ns, where) {
  const arr = (v, p) => constArray(v, ns, p);
  const slot = (v, p) => constSlot(v, ns, p);
  return withEvaluated(f, where, {
    at: constPointOrRange(ns),
    at_m: constPointOrRange(ns),
    azimuth_deg: slot,
    offset: slot,
    position: arr,
    views: arr,
  });
}

function constList(list, where, fn) {
  if (!Array.isArray(list)) throw new DefinitionResolveError('Expected a list', { link: where });
  return list.map((item, i) => {
    const path = `${where}[${item?.id ?? i}]`;
    if (!isPlainObject(item)) throw new DefinitionResolveError('Expected a mapping', { link: path });
    return fn(item, path);
  });
}

function constInspection(insp, ns, tables, where) {
  if (!isPlainObject(insp)) throw new DefinitionResolveError('`inspection` must be a mapping', { link: where });
  return withEvaluated(insp, where, {
    recommended: (r, p) => withEvaluated(r, p, { gsd_mm: (v, q) => constSlot(v, ns, q) }),
    zones: (zones, p) =>
      Object.fromEntries(
        Object.entries(zones).map(([name, z]) => [
          name,
          withEvaluated(z, `${p}.${name}`, { range: (v, q) => constArray(v, ns, q) }),
        ])
      ),
    surfaces: (list, p) => constList(list, p, (s, q) => constSurface(s, ns, tables, q)),
    features: (list, p) => constList(list, p, (f, q) => constFeature(f, ns, q)),
  });
}

function constLink(link, ns, tables, index) {
  if (!isPlainObject(link)) throw new DefinitionResolveError(`links[${index}] must be a mapping`);
  const where = `links[${link.name ?? index}]`;
  const out = withEvaluated(link, where, {
    joint: (j, p) =>
      withEvaluated(j, p, {
        origin: (v, q) => constPose(v, ns, q),
        axis: (v, q) => constArray(v, ns, q),
        value: (v, q) => constSlot(v, ns, q),
      }),
    inspection: (v, p) => constInspection(v, ns, tables, p),
  });
  if (Object.hasOwn(link, 'geometry')) {
    // A bare mapping is a list of one, as both readers already treat it.
    const raw = Array.isArray(link.geometry) ? link.geometry : link.geometry ? [link.geometry] : [];
    out.geometry = raw.map((g, i) => constGeometry(g, ns, tables, `${where}.geometry[${g?.id ?? i}]`));
  }
  return out;
}

// D8: names unique, every parent a link (or world), no cycles. The planner resolved
// this late ("Padres no resueltos"); the 3D resolver never looked.
function checkTree(links) {
  const names = new Set();
  for (const link of links) {
    if (typeof link.name !== 'string' || !link.name) {
      throw new DefinitionResolveError('Every link needs a `name`');
    }
    if (names.has(link.name)) {
      throw new DefinitionResolveError(`Duplicate link name "${link.name}"`, { link: link.name });
    }
    names.add(link.name);
  }
  const parentOf = new Map(links.map((l) => [l.name, l.parent ?? 'world']));
  for (const [name, parent] of parentOf) {
    if (parent !== 'world' && !names.has(parent)) {
      throw new DefinitionResolveError(`Unknown parent "${parent}"`, { link: name });
    }
  }
  for (const start of parentOf.keys()) {
    const seen = new Set([start]);
    for (let p = parentOf.get(start); p !== 'world'; p = parentOf.get(p)) {
      if (seen.has(p)) throw new DefinitionResolveError(`Cycle in the link tree through "${p}"`, { link: start });
      seen.add(p);
    }
  }
}

/**
 * Evaluates a definition ONCE for its type: the same document with every `expr` key
 * as a number and the YAML anchors expanded, without any instance state. A linear
 * state form stays (numeric `scale`/`offset`) for the reader to resolve per instance.
 * Throws DefinitionResolveError `{message, link (the path), expression}` on an
 * expression that does not evaluate, one that uses the state, a malformed linear
 * form, an unknown table, or a broken link tree.
 * @param {string} source - the definition YAML
 * @returns {Object} the evaluated document (plain JSON)
 */
export function evaluateDefinition(source) {
  const doc = parseDefinition(source);
  if (!isPlainObject(doc)) throw new DefinitionResolveError('A definition must be a mapping');
  if (isEvaluatedFormat(doc.format)) {
    throw new DefinitionResolveError(
      `Already evaluated (format ${doc.format}): a stored definition is the source, not an evaluated document`,
      { link: 'format' }
    );
  }
  const version = typeof doc.format === 'string' ? doc.format.match(SOURCE_FORMAT)?.[1] : undefined;
  if (!version) {
    throw new DefinitionResolveError(`\`format\` must be insem/<version>, got ${JSON.stringify(doc.format ?? null)}`, {
      link: 'format',
    });
  }
  if (!Array.isArray(doc.links)) throw new DefinitionResolveError('`links` must be a list');

  const state = doc.state || doc.state_defaults || {};
  checkReserved(doc, state);
  const ns = { [STATE_KEYS]: numericStateKeys(state) };
  const constants = (block, name) => {
    const out = {};
    for (const [key, value] of Object.entries(block || {})) {
      const where = `${name}.${key}`;
      if (isLinearForm(value)) {
        throw new DefinitionResolveError(`A ${name} value cannot depend on the state`, { link: where });
      }
      out[key] = ns[key] = constScalar(value, ns, where);
    }
    return out;
  };

  const out = {};
  for (const key of TOP_LEVEL_KEYS) if (Object.hasOwn(doc, key)) out[key] = doc[key];
  out.format = `${EVALUATED_PREFIX}${version}`;
  if (doc.parameters) out.parameters = constants(doc.parameters, 'parameters');
  if (doc.derived) out.derived = constants(doc.derived, 'derived');
  const tables = {};
  for (const [key, spec] of Object.entries(doc.tables || {})) {
    const arr = (v, p) => constArray(v, ns, p);
    tables[key] = withEvaluated(spec, `tables.${key}`, { stations: arr, values: arr });
  }
  if (doc.tables) out.tables = tables;
  if (doc.overview) {
    out.overview = withEvaluated(doc.overview, 'overview', {
      front: (f, p) => withEvaluated(f, p, { axis: (v, q) => constArray(v, ns, q) }),
    });
  }
  out.links = doc.links.map((link, i) => constLink(link, ns, tables, i));
  checkTree(out.links);
  return out;
}

// ─── Per-instance joints (the 3D scene) ──────────────────────────────────────
// The scene poses each ElementItem's GLB from its own state (see the client's
// scene3d/models/applyJoints.js). Only the joints are resolved, not the
// geometry: the GLB already is the geometry.

// Parsed stored definitions, re-read when the file changes on disk (an edit
// from the YAML editor), so listing N items of one type parses it once.
const storedDocs = new Map(); // filePath → { mtimeMs, doc }

function loadStoredDefinition(id) {
  const filePath = elementTypesModel.getAssetPath(id, 'definition');
  if (!filePath) return null;
  const { mtimeMs } = fs.statSync(filePath);
  const cached = storedDocs.get(filePath);
  if (cached?.mtimeMs === mtimeMs) return cached.doc;
  const doc = parseDefinition(fs.readFileSync(filePath, 'utf8'));
  storedDocs.set(filePath, { mtimeMs, doc });
  return doc;
}

// An item's `attributes` mix the YAML state with other per-item parameters,
// and a state may be non-numeric (`operational_status: parked`). Only the
// declared NUMERIC state can move a joint; anything else is ignored instead of
// refused (the strict check of applyStateOverrides is for the editor preview,
// where an unknown key is the author's typo). Same as eve's Model, which
// leaves keys outside `state` aside (`ignored_state`).
function numericStateOf(doc, attributes) {
  const state = doc.state || doc.state_defaults || {};
  const overrides = {};
  for (const [key, value] of Object.entries(attributes || {})) {
    if (!Object.hasOwn(state, key)) continue;
    if (typeof stateDefault(state[key]) !== 'number') continue;
    if (typeof value === 'number' && Number.isFinite(value)) overrides[key] = value;
  }
  return overrides;
}

/**
 * The moving joints of one instance of a type, evaluated with that instance's
 * state and azimFront: `[{ name, joint }]`, the same `joint` shape as
 * resolveDefinitionModel's links. `[]` when the definition has no moving joint,
 * `null` when the type has no definition. `content`, when given, is evaluated
 * instead of the stored file (tests). Throws DefinitionResolveError like
 * resolveDefinitionModel.
 * @param {number|string} id - ElementType id
 * @param {Object|null} attributes - the ElementItem's attributes (its state)
 * @param {{azimFront?: number|null, content?: string}} [options] - the item's azimFront
 *   (`azim_front` in the expressions; null → 0) and a definition YAML to use instead of the stored one
 * @returns {Array<{name: string, joint: Object}>|null}
 */
export function resolveInstanceJoints(id, attributes, { azimFront, content } = {}) {
  const doc = content === undefined ? loadStoredDefinition(id) : parseDefinition(content);
  if (!doc) return null;
  const ns = buildNamespace(doc, numericStateOf(doc, attributes), azimFront ?? 0);
  return (doc.links || [])
    .filter((link) => (link.joint?.type ?? 'fixed') !== 'fixed')
    .map((link) => {
      try {
        return { name: link.name, joint: resolveJoint(link.joint, ns) };
      } catch (err) {
        if (err instanceof DefinitionResolveError) {
          err.link = err.link ?? link.name;
          throw err;
        }
        throw new DefinitionResolveError(err.message, { link: link.name });
      }
    });
}
