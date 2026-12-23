import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { Sequelize } from 'sequelize';
import { ElementType, ElementTypeSchema } from '../../schemas/database/elementType.model.js';
import { createElementTypesModel, ElementTypeError } from '../../models/markers/elementTypes.js';
import {
  BUILTIN_ELEMENT_TYPES_DIR,
  readBuiltinTypes,
  slugify,
  uniqueKey,
  getAssetPath,
  writeTypeYaml,
} from '../../models/markers/elementTypeStore.js';
import { seedBuiltinElementTypes } from '../../models/markers/elementTypeSeed.js';
import { migrateElementTypeCatalog } from '../../common/migrations/elementTypeCatalog.js';

const silentLogger = { info() {}, warn() {}, error() {} };

// `editBuiltin` is explicit (not the environment's default) so these tests do not depend on NODE_ENV.
async function createTestEnv({ editBuiltin = true } = {}) {
  const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'et-catalog-'));
  const builtinDir = path.join(tmpDir, 'config');
  const userDir = path.join(tmpDir, 'data');
  fs.mkdirSync(builtinDir, { recursive: true });
  fs.mkdirSync(userDir, { recursive: true });

  const db = new Sequelize({ dialect: 'sqlite', storage: ':memory:', logging: false });
  ElementType.init(ElementTypeSchema, ElementType.config(db));
  await db.sync();

  const model = createElementTypesModel({ db, builtinDir, userDir, editBuiltin });
  const cleanup = async () => {
    await db.close();
    fs.rmSync(tmpDir, { recursive: true, force: true });
  };
  return { db, model, builtinDir, userDir, cleanup };
}

describe('elementTypeStore: key generation and built-in precedence', () => {
  test('uniqueKey returns base slug when free, then appends -2, -3 on collision', () => {
    assert.equal(slugify('Wind Turbine'), 'wind-turbine');
    assert.equal(uniqueKey('Wind Turbine', []), 'wind-turbine');
    assert.equal(uniqueKey('Wind Turbine', ['wind-turbine']), 'wind-turbine-2');
    assert.equal(uniqueKey('Wind Turbine', ['wind-turbine', 'wind-turbine-2']), 'wind-turbine-3');
  });

  test('readBuiltinTypes flags key present in both config/ and data/, built-in wins for assets', () => {
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'et-prec-'));
    try {
      const builtinDir = path.join(tmpDir, 'config');
      const userDir = path.join(tmpDir, 'data');
      writeTypeYaml('wind-turbine', { name: 'Wind-Turbine', color: 'red' }, { builtinDir });
      fs.writeFileSync(path.join(builtinDir, 'wind-turbine', 'icon.svg'), '<svg>builtin</svg>');
      fs.mkdirSync(path.join(userDir, 'wind-turbine'), { recursive: true });
      fs.writeFileSync(path.join(userDir, 'wind-turbine', 'icon.svg'), '<svg>user</svg>');

      const { types, problems } = readBuiltinTypes({ builtinDir, userDir });
      assert.ok('wind-turbine' in types);
      assert.equal(problems.length, 1);
      assert.match(problems[0].message, /built-in wins/);

      const assetPath = getAssetPath('wind-turbine', 'icon', { builtinDir, userDir });
      assert.equal(assetPath, path.join(builtinDir, 'wind-turbine', 'icon.svg'));
    } finally {
      fs.rmSync(tmpDir, { recursive: true, force: true });
    }
  });
});

describe('elementTypesModel: uniqueness, key suffixes, delete guard, duplicate', () => {
  test('rejects duplicate normalized name on create and update (409)', async () => {
    const { model, cleanup } = await createTestEnv();
    try {
      const a = await model.create({ name: 'Solar Panel' });
      assert.equal(a.name, 'Solar-Panel');
      assert.equal(a.key, 'solar-panel');
      assert.equal(a.isCustom, true);

      await assert.rejects(
        () => model.create({ name: '  Solar   Panel  ' }),
        (err) => err instanceof ElementTypeError && err.status === 409 && err.code === 'DUPLICATE_NAME'
      );

      const b = await model.create({ name: 'Tower' });
      await assert.rejects(
        () => model.update(b.id, { name: 'Solar Panel' }),
        (err) => err instanceof ElementTypeError && err.status === 409
      );
    } finally {
      await cleanup();
    }
  });

  test('generates suffixed key when slug is already taken on disk or in DB', async () => {
    const { model, builtinDir, cleanup } = await createTestEnv();
    try {
      // Reserve folder 'wind-turbine' in config/
      writeTypeYaml('wind-turbine', { name: 'Original-Turbine' }, { builtinDir });

      const first = await model.create({ name: 'Wind Turbine' });
      assert.equal(first.key, 'wind-turbine-2');

      // Renaming keeps the immutable key; a new type with the old name gets -3
      await model.update(first.id, { name: 'Renamed-Turbine' });
      const fetched = await model.getById(first.id);
      assert.equal(fetched.key, 'wind-turbine-2');

      const second = await model.create({ name: 'Wind Turbine' });
      assert.equal(second.key, 'wind-turbine-3');
    } finally {
      await cleanup();
    }
  });

  test('deleting a built-in type fails with 409; deleting a user type removes row and assets', async () => {
    const { db, model, builtinDir, userDir, cleanup } = await createTestEnv();
    try {
      writeTypeYaml('power-tower', { name: 'Power-Tower', color: 'blue' }, { builtinDir });
      await seedBuiltinElementTypes(db, silentLogger, { builtinDir, userDir });

      const builtin = await db.models.ElementType.findOne({ where: { key: 'power-tower' } });
      await assert.rejects(
        () => model.delete(builtin.id),
        (err) => err instanceof ElementTypeError && err.status === 409 && err.code === 'BUILTIN_DELETE_FORBIDDEN'
      );

      const userType = await model.create({ name: 'Custom Tower' });
      const dir = await model.ensureAssetDir(userType.id);
      fs.writeFileSync(path.join(dir, 'icon.svg'), '<svg/>');
      assert.ok(fs.existsSync(dir));

      const deleted = await model.delete(userType.id);
      assert.equal(deleted, 1);
      assert.equal(fs.existsSync(dir), false);
    } finally {
      await cleanup();
    }
  });

  test('duplicate copies row and assets to a new user type with new key and name (no type.yaml)', async () => {
    const { db, model, builtinDir, userDir, cleanup } = await createTestEnv();
    try {
      writeTypeYaml(
        'wind-turbine',
        {
          name: 'Wind-Turbine',
          description: 'Turbine',
          color: 'red',
          attributes: { geometry: { geometry_type: 'circle', dimensions: { radius: 28, height: 108 } } },
        },
        { builtinDir }
      );
      fs.writeFileSync(path.join(builtinDir, 'wind-turbine', 'icon.svg'), '<svg>wt</svg>');
      fs.writeFileSync(path.join(builtinDir, 'wind-turbine', 'definition.yaml'), 'format: insem/0.2\nlinks: []\n');

      await seedBuiltinElementTypes(db, silentLogger, { builtinDir, userDir });
      const src = await db.models.ElementType.findOne({ where: { key: 'wind-turbine' } });

      const copy = await model.duplicate(src.id, { name: 'Wind Turbine Variant' });
      assert.equal(copy.isCustom, true);
      assert.equal(copy.name, 'Wind-Turbine-Variant');
      assert.equal(copy.key, 'wind-turbine-variant');
      assert.equal(copy.description, 'Turbine');
      assert.equal(copy.color, 'red');
      assert.deepEqual(copy.attributes, src.attributes);
      assert.equal(copy.icon, `/api/markers/types/${copy.id}/icon`);
      assert.equal(copy.model3d, null);
      assert.equal(copy.definitionYaml, `/api/markers/types/${copy.id}/definition`);

      const destDir = path.join(userDir, copy.key);
      assert.equal(fs.readFileSync(path.join(destDir, 'icon.svg'), 'utf8'), '<svg>wt</svg>');
      assert.equal(fs.existsSync(path.join(destDir, 'definition.yaml')), true);
      assert.equal(fs.existsSync(path.join(destDir, 'type.yaml')), false);

      // Duplicating with an already-taken name is rejected with 409
      await assert.rejects(
        () => model.duplicate(src.id, { name: 'Wind-Turbine-Variant' }),
        (err) => err instanceof ElementTypeError && err.status === 409
      );
    } finally {
      await cleanup();
    }
  });
});

describe('seedBuiltinElementTypes', () => {
  test('inserts missing built-in types on startup and NEVER overwrites user edits', async () => {
    const { db, model, builtinDir, userDir, cleanup } = await createTestEnv();
    try {
      writeTypeYaml('solar-panel', { name: 'Solar-Panel', description: 'Factory', color: 'green' }, { builtinDir });
      fs.writeFileSync(path.join(builtinDir, 'solar-panel', 'icon.svg'), '<svg/>');

      const first = await seedBuiltinElementTypes(db, silentLogger, { builtinDir, userDir });
      assert.deepEqual(first.inserted, ['solar-panel']);

      const row = await db.models.ElementType.findOne({ where: { key: 'solar-panel' } });
      assert.equal(row.isCustom, false);
      assert.equal(row.icon, `/api/markers/types/${row.id}/icon`);
      assert.equal(row.model3d, null);

      // Simulate user renaming the built-in type in DB; next startup must NOT revert it
      await db.models.ElementType.update({ name: 'My-Solar' }, { where: { id: row.id } });
      const second = await seedBuiltinElementTypes(db, silentLogger, { builtinDir, userDir });
      assert.deepEqual(second.inserted, []);

      const afterRestart = await model.getById(row.id);
      assert.equal(afterRestart.name, 'My-Solar');
    } finally {
      await cleanup();
    }
  });

  test('all real versioned built-in types in config/element-types/ seed cleanly into a fresh DB', async () => {
    const db = new Sequelize({ dialect: 'sqlite', storage: ':memory:', logging: false });
    ElementType.init(ElementTypeSchema, ElementType.config(db));
    await db.sync();
    const tmpUserDir = fs.mkdtempSync(path.join(os.tmpdir(), 'et-empty-user-'));
    try {
      const { inserted, problems } = await seedBuiltinElementTypes(db, silentLogger, {
        builtinDir: BUILTIN_ELEMENT_TYPES_DIR,
        userDir: tmpUserDir,
      });
      assert.deepEqual(problems, []);
      assert.deepEqual(inserted.sort(), [
        'goliath-crane',
        'offshore-wind-turbine',
        'power-tower',
        'solar-panel',
        'wind-turbine',
      ]);
    } finally {
      await db.close();
      fs.rmSync(tmpUserDir, { recursive: true, force: true });
    }
  });
});

describe('migrateElementTypeCatalog (idempotent)', () => {
  test('adds key column, moves legacy <id>-<slug> folders, writes type.yaml; second run is a no-op', async () => {
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'et-mig-'));
    const builtinDir = path.join(tmpDir, 'config');
    const userDir = path.join(tmpDir, 'data');
    fs.mkdirSync(builtinDir, { recursive: true });
    fs.mkdirSync(path.join(userDir, '5-goliath-crane'), { recursive: true });
    fs.writeFileSync(path.join(userDir, '5-goliath-crane', 'definition.yaml'), 'format: insem/0.2\n');
    fs.mkdirSync(path.join(userDir, '1-bridge-crane'), { recursive: true });
    fs.writeFileSync(path.join(userDir, '1-bridge-crane', 'icon.svg'), '<svg/>');

    const db = new Sequelize({ dialect: 'sqlite', storage: ':memory:', logging: false });
    try {
      await db.query(
        'CREATE TABLE `ElementTypes` (`id` INTEGER PRIMARY KEY, `name` TEXT NOT NULL, `description` TEXT, `icon` TEXT, `model3d` TEXT, `definitionYaml` TEXT, `color` TEXT, `isCustom` INTEGER DEFAULT 0, `attributes` JSON)'
      );
      await db.query(
        `INSERT INTO \`ElementTypes\` (id, name, description, color, isCustom) VALUES
         (1, 'Bridge-Crane', 'User crane', 'orange', 1),
         (5, 'Goliath-Crane', 'Factory crane', 'purple', 0)`
      );

      const logs = [];
      const spy = { ...silentLogger, info: (msg) => logs.push(msg) };

      await migrateElementTypeCatalog(db, spy, { builtinDir, userDir });
      const logsAfterFirst = logs.length;
      assert.ok(logsAfterFirst >= 1);

      const [rows] = await db.query('SELECT id, key, name, isCustom FROM `ElementTypes` ORDER BY id');
      assert.deepEqual(rows, [
        { id: 1, key: 'bridge-crane', name: 'Bridge-Crane', isCustom: 1 },
        { id: 5, key: 'goliath-crane', name: 'Goliath-Crane', isCustom: 0 },
      ]);

      assert.equal(fs.existsSync(path.join(userDir, 'bridge-crane', 'icon.svg')), true);
      assert.equal(fs.existsSync(path.join(userDir, '1-bridge-crane')), false);
      assert.equal(fs.existsSync(path.join(builtinDir, 'goliath-crane', 'definition.yaml')), true);
      assert.equal(fs.existsSync(path.join(builtinDir, 'goliath-crane', 'type.yaml')), true);
      assert.equal(fs.existsSync(path.join(userDir, '5-goliath-crane')), false);

      // Second run must be a complete no-op
      await migrateElementTypeCatalog(db, spy, { builtinDir, userDir });
      assert.equal(logs.length, logsAfterFirst);
    } finally {
      await db.close();
      fs.rmSync(tmpDir, { recursive: true, force: true });
    }
  });
});
