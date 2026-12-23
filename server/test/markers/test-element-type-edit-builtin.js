import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { Sequelize } from 'sequelize';
import { ElementType, ElementTypeSchema } from '../../schemas/database/elementType.model.js';
import { createElementTypesModel, elementTypesModel, ElementTypeError } from '../../models/markers/elementTypes.js';
import { writeTypeYaml } from '../../models/markers/elementTypeStore.js';
import { seedBuiltinElementTypes } from '../../models/markers/elementTypeSeed.js';
import { requireEditableType } from '../../controllers/markers/elementTypes.js';

// ELEMENT_TYPES_EDIT_BUILTIN: whether the factory element types (a folder tracked by git) can be edited from the UI.
// Editing one rewrites that folder, which a developer wants and a deployment must not allow
// (docs/decisions/element-type-catalog.md, point 6).

const silentLogger = { info() {}, warn() {}, error() {} };
const serverDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');

async function createEnv({ editBuiltin }) {
  const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'et-edit-builtin-'));
  const builtinDir = path.join(tmpDir, 'config');
  const userDir = path.join(tmpDir, 'data');
  fs.mkdirSync(builtinDir, { recursive: true });
  fs.mkdirSync(userDir, { recursive: true });
  const db = new Sequelize({ dialect: 'sqlite', storage: ':memory:', logging: false });
  ElementType.init(ElementTypeSchema, ElementType.config(db));
  await db.sync();

  writeTypeYaml('power-tower', { name: 'Power-Tower', description: 'Factory', color: 'blue' }, { builtinDir });
  await seedBuiltinElementTypes(db, silentLogger, { builtinDir, userDir });
  const model = createElementTypesModel({ db, builtinDir, userDir, editBuiltin });
  const builtin = await db.models.ElementType.findOne({ where: { key: 'power-tower' } });
  const yamlOf = () => fs.readFileSync(path.join(builtinDir, 'power-tower', 'type.yaml'), 'utf8');
  const cleanup = async () => {
    await db.close();
    fs.rmSync(tmpDir, { recursive: true, force: true });
  };
  return { model, builtin, yamlOf, builtinDir, cleanup };
}

const forbidden = (error) =>
  error instanceof ElementTypeError && error.status === 403 && error.code === 'BUILTIN_EDIT_FORBIDDEN';

describe('editing a factory type, switched off', () => {
  test('update is refused and the tracked type.yaml is left as it was', async () => {
    const { model, builtin, yamlOf, cleanup } = await createEnv({ editBuiltin: false });
    try {
      const before = yamlOf();
      await assert.rejects(() => model.update(builtin.id, { description: 'changed', color: 'red' }), forbidden);
      assert.equal(yamlOf(), before, 'nothing was written into the git-tracked folder');
      const stored = await model.getById(builtin.id);
      assert.equal(stored.description, 'Factory', 'nor in the database');
    } finally {
      await cleanup();
    }
  });

  test('an upload is refused before it can write: the asset folder is not even created', async () => {
    const { model, builtin, builtinDir, cleanup } = await createEnv({ editBuiltin: false });
    try {
      await assert.rejects(() => model.ensureAssetDir(builtin.id), forbidden);
      await assert.rejects(() => model.assertEditableById(builtin.id), forbidden);
      assert.deepEqual(fs.readdirSync(path.join(builtinDir, 'power-tower')), ['type.yaml']);
    } finally {
      await cleanup();
    }
  });

  test('the user types stay editable, and duplicating a factory type is the way to change one', async () => {
    const { model, builtin, cleanup } = await createEnv({ editBuiltin: false });
    try {
      const copy = await model.duplicate(builtin.id, { name: 'My-Tower' });
      assert.equal(copy.isCustom, true);
      const edited = await model.update(copy.id, { description: 'mine' });
      assert.equal(edited.description, 'mine');
      const dir = await model.ensureAssetDir(copy.id);
      assert.ok(dir, 'the copy has a folder of its own to upload into');
      assert.equal((await model.assertEditableById(copy.id)).id, copy.id);
    } finally {
      await cleanup();
    }
  });

  test('a type that does not exist is not "forbidden": it is the handler that answers 404', async () => {
    const { model, cleanup } = await createEnv({ editBuiltin: false });
    try {
      assert.equal(await model.assertEditableById(99999), null);
      assert.equal(await model.update(99999, { description: 'x' }), null);
    } finally {
      await cleanup();
    }
  });

  test('the list says which types can be edited, so the UI does not offer what would be refused', async () => {
    const { model, builtin, cleanup } = await createEnv({ editBuiltin: false });
    try {
      const mine = await model.duplicate(builtin.id, { name: 'My-Tower' });
      const byKey = Object.fromEntries((await model.getAll()).map((t) => [t.key, t.editable]));
      assert.equal(byKey['power-tower'], false);
      assert.equal(byKey[mine.key], true);
    } finally {
      await cleanup();
    }
  });
});

describe('editing a factory type, switched on (development)', () => {
  test('writes type.yaml as before and the list marks everything editable', async () => {
    const { model, builtin, yamlOf, cleanup } = await createEnv({ editBuiltin: true });
    try {
      await model.update(builtin.id, { description: 'edited' });
      assert.match(yamlOf(), /edited/);
      assert.equal((await model.getAll())[0].editable, true);
    } finally {
      await cleanup();
    }
  });
});

describe('the upload routes ask before multer writes', () => {
  const run = async (t, error) => {
    t.mock.method(elementTypesModel, 'assertEditableById', async () => {
      if (error) throw error;
      return null;
    });
    const sent = {};
    const res = {
      status(code) {
        sent.status = code;
        return this;
      },
      json(body) {
        sent.body = body;
        return this;
      },
    };
    let nextCalls = 0;
    await requireEditableType({ params: { id: '1' } }, res, () => nextCalls++);
    return { sent, nextCalls };
  };

  test('lets the request through when the type can be edited', async (t) => {
    const { sent, nextCalls } = await run(t, null);
    assert.equal(nextCalls, 1);
    assert.deepEqual(sent, {});
  });

  test('answers 403 with the reason and never reaches multer when it cannot', async (t) => {
    const refusal = new ElementTypeError('Built-in element type "X" cannot be edited here', {
      code: 'BUILTIN_EDIT_FORBIDDEN',
      status: 403,
    });
    const { sent, nextCalls } = await run(t, refusal);
    assert.equal(nextCalls, 0);
    assert.equal(sent.status, 403);
    assert.equal(sent.body.code, 'BUILTIN_EDIT_FORBIDDEN');
  });
});

describe('the default of the switch (config.js)', () => {
  // config.js reads the environment when it is imported: one child process per case.
  const resolve = (env) =>
    execFileSync(
      process.execPath,
      [
        '--input-type=module',
        '-e',
        "import('./config/config.js').then((m) => { console.log('RESULT:' + m.ElementTypesEditBuiltin); process.exit(0); })",
      ],
      { cwd: serverDir, env: { ...process.env, DB: 'false', LOG_FILES: 'false', ...env }, encoding: 'utf8' }
    )
      .split('\n')
      .find((line) => line.startsWith('RESULT:'))
      .slice('RESULT:'.length);

  test('on in development, off in production', () => {
    assert.equal(resolve({ NODE_ENV: 'development', ELEMENT_TYPES_EDIT_BUILTIN: '' }), 'true');
    assert.equal(resolve({ NODE_ENV: 'production', ELEMENT_TYPES_EDIT_BUILTIN: '' }), 'false');
  });

  test('the variable decides either way', () => {
    assert.equal(resolve({ NODE_ENV: 'production', ELEMENT_TYPES_EDIT_BUILTIN: 'true' }), 'true');
    assert.equal(resolve({ NODE_ENV: 'development', ELEMENT_TYPES_EDIT_BUILTIN: 'false' }), 'false');
  });
});
