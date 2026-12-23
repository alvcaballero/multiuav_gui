// evaluateDefinition: a definition evaluated ONCE per type (docs/insem/schema-plan.md › 8),
// and the linear state form `{state, scale, offset, azim_front}` in the per-instance readers.
import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {
  evaluateDefinition,
  isEvaluatedFormat,
  resolveDefinitionModel,
  resolveInstanceJoints,
  DefinitionResolveError,
} from '../../models/markers/definitionResolver.js';

// A small definition that touches every kind of key: constants, a table, anchors hung
// from top-level keys, text that looks like arithmetic, an unknown key with text, and
// the state through linear forms (a joint and a capsule end).
const BASE = `
format: insem/0.2
asset: {id: T-1, name: "Torre de prueba"}
parameters:
  height: 40
  base_d: 4.0
state:
  heading_deg: {value: 90, unit: '°'}
  hook_m: {value: 20, limits: [5, 35]}
  status: parked
derived:
  r: "base_d/2"
  top_z: "height - 1"
tables:
  chord: {stations: [0, "0.5", 1], values: ["r", 1.5, 0.5]}
templates:
  shell: &shell
    class: tower
old_holder: &old {class: unused}
links:
  - <<: *shell
    name: tower
    semantic: {description: "Torre a-b (no es una resta)", material: acero}
    geometry:
      - {id: body, type: cylinder, radius: "r", length: "height"}
    inspection:
      recommended: {gsd_mm: 2}
      zones: {top: {range: ["0.8", 1], description: Parte alta}}
      surfaces:
        - {id: shell, pattern: orbit, prim: body, offset: radius, description: Fuste}
        - {id: band, pattern: sweep, prim: body, direction: "+x", offset: "r + 0.1"}
        - {id: rail, pattern: sweep, axis: [[0, 0, 0], [0, 0, "height"]], direction: [0, 0, 1], offset: {table: chord}}
      features:
        - {id: flange, class: flange, on_surface: [shell], at: [0.4, "0.5"], label: "soldadura norte"}
        - {id: light, class: aviation_light, position: [0, 0, "top_z"], views: [[0, 0, 1]], offset: 1}
  - name: head
    parent: tower
    joint: {type: revolute, origin: {xyz: [0, 0, "height"]}, axis: [0, 0, 1],
            value: {state: heading_deg, scale: -1, offset: 90, azim_front: true}}
    geometry:
      - {id: box, type: box, size: [4, 2, "r"]}
  - name: hook
    parent: head
    geometry:
      - {id: rope, type: capsule, a: [0, 0, 0], b: [0, 0, {state: hook_m, offset: "1 - top_z"}], radius: 0.2}
`;

const link = (doc, name) => doc.links.find((l) => l.name === name);

// Swaps one exact piece of BASE, failing loudly if the piece is not there.
function variant(from, to) {
  assert.ok(BASE.includes(from), `fixture does not contain ${from}`);
  return BASE.replace(from, to);
}

function throwsAt(source, message, where) {
  assert.throws(
    () => evaluateDefinition(source),
    (err) => {
      assert.ok(err instanceof DefinitionResolveError, err.message);
      assert.match(err.message, message);
      if (where) assert.equal(err.link, where);
      return true;
    }
  );
}

describe('evaluateDefinition — one evaluation per type', () => {
  const doc = evaluateDefinition(BASE);

  test('parameters, derived and tables become numbers', () => {
    assert.deepEqual(doc.parameters, { height: 40, base_d: 4 });
    assert.deepEqual(doc.derived, { r: 2, top_z: 39 });
    assert.deepEqual(doc.tables.chord, { stations: [0, 0.5, 1], values: [2, 1.5, 0.5] });
  });

  test('every expr key of a link is a number; names, vocabulary and text are untouched', () => {
    const tower = link(doc, 'tower');
    assert.deepEqual(tower.geometry[0], { id: 'body', type: 'cylinder', radius: 2, length: 40 });
    assert.deepEqual(tower.semantic, { description: 'Torre a-b (no es una resta)', material: 'acero' });
    const { recommended, zones, surfaces, features } = tower.inspection;
    assert.deepEqual(recommended, { gsd_mm: 2 });
    assert.deepEqual(zones.top, { range: [0.8, 1], description: 'Parte alta' });
    assert.equal(surfaces[0].offset, 'radius'); // keyword, not a variable
    assert.equal(surfaces[0].prim, 'body');
    assert.equal(surfaces[1].direction, '+x'); // axis of the primitive
    assert.ok(Math.abs(surfaces[1].offset - 2.1) < 1e-12);
    assert.deepEqual(surfaces[2].axis, [
      [0, 0, 0],
      [0, 0, 40],
    ]);
    assert.deepEqual(surfaces[2].direction, [0, 0, 1]); // vector in the link frame
    assert.deepEqual(surfaces[2].offset, { table: 'chord' });
    assert.deepEqual(features[0].at, [0.4, 0.5]);
    assert.deepEqual(features[0].on_surface, ['shell']);
    assert.deepEqual(features[1].position, [0, 0, 39]);
    assert.deepEqual(features[1].views, [[0, 0, 1]]);
  });

  test('a key nobody knows keeps its text (D7: the planner tried to evaluate it)', () => {
    assert.equal(link(doc, 'tower').inspection.features[0].label, 'soldadura norte');
  });

  test('anchors are expanded and the top-level keys that only held them are dropped', () => {
    assert.equal(link(doc, 'tower').class, 'tower');
    assert.ok(!('<<' in link(doc, 'tower')));
    assert.ok(!('templates' in doc));
    assert.ok(!('old_holder' in doc));
    assert.equal(doc.format, 'insem-evaluated/0.2'); // same version, marked as holding no expression
    assert.deepEqual(doc.asset, { id: 'T-1', name: 'Torre de prueba' });
  });

  test('the state block goes as written: the planner reads defaults, units and limits from it', () => {
    assert.deepEqual(doc.state, {
      heading_deg: { value: 90, unit: '°' },
      hook_m: { value: 20, limits: [5, 35] },
      status: 'parked',
    });
  });

  test('a linear form is kept, with scale/offset as numbers and the defaults written out', () => {
    assert.deepEqual(link(doc, 'head').joint.value, { state: 'heading_deg', scale: -1, offset: 90, azim_front: true });
    assert.deepEqual(link(doc, 'head').joint.origin, { xyz: [0, 0, 40] });
    assert.deepEqual(link(doc, 'hook').geometry[0].b, [0, 0, { state: 'hook_m', scale: 1, offset: -38 }]);
  });

  test('the result is plain JSON (what the endpoint sends)', () => {
    assert.deepEqual(JSON.parse(JSON.stringify(doc)), doc);
  });
});

describe('evaluateDefinition — what it refuses', () => {
  test('an expression that uses the state, naming the state and the path', () => {
    throwsAt(
      variant('length: "height"', 'length: "height + hook_m"'),
      /Uses the state \(hook_m\).*linear form/,
      'links[tower].geometry[body].length'
    );
  });

  test('azim_front inside an expression (it is state of the instance too)', () => {
    throwsAt(
      variant(
        'value: {state: heading_deg, scale: -1, offset: 90, azim_front: true}',
        "value: '90 - heading_deg + azim_front'"
      ),
      /Uses the state \(heading_deg, azim_front\)/,
      'links[head].joint.value'
    );
  });

  test('a derived value that depends on the state, as an expression or as a linear form', () => {
    throwsAt(variant('top_z: "height - 1"', 'top_z: "height - hook_m"'), /Uses the state \(hook_m\)/, 'derived.top_z');
    throwsAt(variant('top_z: "height - 1"', 'top_z: {state: hook_m}'), /cannot depend on the state/, 'derived.top_z');
  });

  test('a malformed linear form', () => {
    const bad = (form) => variant('{state: hook_m, offset: "1 - top_z"}', form);
    throwsAt(bad('{state: hook_m, gain: 2}'), /unknown keys \["gain"\]/, 'links[hook].geometry[rope].b[2]');
    throwsAt(bad('{state: nope}'), /"nope" is not a numeric state/);
    throwsAt(bad('{state: status}'), /"status" is not a numeric state/); // declared, but a string
    throwsAt(bad('{state: hook_m, azim_front: "yes"}'), /must be true or false/);
    throwsAt(bad('{state: hook_m, offset: "1 - hook_m"}'), /Uses the state/); // scale/offset are constants
  });

  test('a source that does not say insem/<version> (D6: the planner refused it, the GCS did not look)', () => {
    throwsAt(variant('format: insem/0.2', 'format: wtsem-type/0.2'), /must be insem\/<version>.*wtsem-type/, 'format');
    throwsAt(variant('format: insem/0.2\n', ''), /must be insem\/<version>, got null/, 'format');
  });

  test('a document already evaluated: the stored definition is the source', () => {
    const evaluated = JSON.stringify(evaluateDefinition(BASE));
    throwsAt(evaluated, /Already evaluated \(format insem-evaluated\/0\.2\)/, 'format');
    assert.equal(isEvaluatedFormat('insem-evaluated/0.2'), true);
    assert.equal(isEvaluatedFormat('insem/0.2'), false);
  });

  test('an unknown table', () => {
    throwsAt(variant('offset: {table: chord}', 'offset: {table: thickness}'), /Unknown table "thickness"/);
  });

  test('a broken link tree (D8): unknown parent, cycle, duplicate name', () => {
    throwsAt(variant('parent: head', 'parent: nowhere'), /Unknown parent "nowhere"/, 'hook');
    const cycle = variant('    name: tower\n', '    name: tower\n    parent: hook\n');
    throwsAt(cycle, /Cycle in the link tree/);
    throwsAt(variant('  - name: hook', '  - name: head'), /Duplicate link name "head"/);
  });
});

describe('the linear form in the per-instance readers (3D scene, editor preview)', () => {
  const deg = (rad) => (rad * 180) / Math.PI;
  const asExpression = variant(
    'value: {state: heading_deg, scale: -1, offset: 90, azim_front: true}',
    "value: '90 - heading_deg + azim_front'"
  );

  test('resolveInstanceJoints gives the same angle as the expression it replaces', () => {
    for (const azimFront of [0, 30, 135]) {
      for (const heading of [0, 90, 240]) {
        const [linear] = resolveInstanceJoints('t', { heading_deg: heading }, { azimFront, content: BASE });
        const [expression] = resolveInstanceJoints('t', { heading_deg: heading }, { azimFront, content: asExpression });
        assert.ok(Math.abs(deg(linear.joint.angleRad) - (90 - heading + azimFront)) < 1e-9);
        assert.deepEqual(linear, expression);
      }
    }
  });

  test('the editor preview resolves a linear form in the geometry with the state override', () => {
    const hook = resolveDefinitionModel('t', BASE, { hook_m: 30 }).links.find((l) => l.name === 'hook');
    // b[2] = -38 + 30 = -8 → rope of length 8 from a = [0, 0, 0]
    assert.ok(Math.abs(hook.geometry[0].length - 8) < 1e-12);
  });

  test('a malformed linear form is refused there too', () => {
    const bad = variant('{state: hook_m, offset: "1 - top_z"}', '{state: nope}');
    assert.throws(() => resolveDefinitionModel('t', bad), /"nope" is not a numeric state/);
  });
});

describe('upload refuses an evaluated document', () => {
  test('400 before touching the disk or the database', async () => {
    const { elementTypesController } = await import('../../controllers/markers/elementTypes.js');
    const reply = {};
    const res = {
      status(code) {
        reply.status = code;
        return this;
      },
      json(body) {
        reply.body = body;
        return this;
      },
    };
    const file = { buffer: Buffer.from(JSON.stringify(evaluateDefinition(BASE))) };
    await elementTypesController.uploadDefinition({ file, params: { id: '999999' } }, res);
    assert.equal(reply.status, 400);
    assert.match(reply.body.error, /evaluated document \(format insem-evaluated\/0\.2\)/);
  });
});

describe('POST /definitions/evaluate: the same evaluation, nothing stored', () => {
  async function call(body) {
    const { elementTypesController } = await import('../../controllers/markers/elementTypes.js');
    const reply = {};
    const res = {
      status(code) {
        reply.status = code;
        return this;
      },
      json(body) {
        reply.body = body;
        reply.status ??= 200;
        return this;
      },
    };
    await elementTypesController.evaluateDefinitionContent({ body }, res);
    return reply;
  }

  test('200 with exactly what evaluateDefinition gives', async () => {
    const reply = await call({ content: BASE });
    assert.equal(reply.status, 200);
    assert.deepEqual(reply.body, evaluateDefinition(BASE));
  });

  test('422 naming the path and the expression when it does not evaluate', async () => {
    const reply = await call({ content: BASE.replace('top_z: "height - 1"', 'top_z: "height - hook_m"') });
    assert.equal(reply.status, 422);
    assert.match(reply.body.error, /hook_m/);
    assert.ok(reply.body.link);
  });

  test('422 on YAML that does not parse', async () => {
    const reply = await call({ content: 'links: [a, b' });
    assert.equal(reply.status, 422);
    assert.match(reply.body.error, /Invalid YAML/);
  });

  test('400 without content', async () => {
    for (const body of [undefined, {}, { content: '' }, { content: 42 }]) {
      const reply = await call(body);
      assert.equal(reply.status, 400, JSON.stringify(body));
      assert.match(reply.body.error, /content/);
    }
  });
});

// The factory definitions (migrated to the linear form in phase 1 step 3): every one of them
// evaluates per type, so the endpoint never answers 422 for a built-in type.
describe('factory definitions evaluate per type', () => {
  const root = new URL('../../config/element-types/', import.meta.url);
  const factory = fs
    .readdirSync(root, { withFileTypes: true })
    .filter((d) => d.isDirectory())
    .map((d) => ['definition.yaml', 'definition.yml'].map((f) => new URL(`${d.name}/${f}`, root)).find(fs.existsSync))
    .filter(Boolean);
  const read = (key) => fs.readFileSync(new URL(`${key}/definition.yaml`, root), 'utf8');

  test('every stored definition evaluates', () => {
    assert.ok(factory.length >= 3, `found ${factory.length}`);
    for (const url of factory) {
      assert.doesNotThrow(() => evaluateDefinition(fs.readFileSync(url, 'utf8')), url.pathname);
    }
  });

  test('wind-turbine: the tower of the traced example (77.564 m) and the nacelle as a linear form', () => {
    const doc = evaluateDefinition(read('wind-turbine'));
    const shell = link(doc, 'tower').geometry[0];
    assert.ok(Math.abs(shell.length - 77.564) < 5e-4, `tower length ${shell.length}`);
    assert.deepEqual(link(doc, 'nacelle').joint.value, {
      state: 'nacelle_heading_deg',
      scale: -1,
      offset: 90,
      azim_front: true,
    });
  });

  test('goliath-crane: the rope follows the hook height, with its offset already a number', () => {
    const text = read('goliath-crane');
    const rope = link(evaluateDefinition(text), 'upper_hoist').geometry[0];
    const offset = rope.b[2].offset;
    assert.deepEqual(rope.b[2], { state: 'upper_hook_height_m', scale: 1, offset });
    const length = (hook) =>
      resolveDefinitionModel('goliath-crane', text, { upper_hook_height_m: hook }).links.find(
        (l) => l.name === 'upper_hoist'
      ).geometry[0].length;
    // one more metre of hook height = one metre less of rope (it hangs from the trolley)
    assert.ok(Math.abs(length(40) - length(41) - 1) < 1e-9, `${length(40)} vs ${length(41)}`);
    assert.ok(Math.abs(length(40) - Math.abs(40 + offset)) < 1e-9);
  });
});
