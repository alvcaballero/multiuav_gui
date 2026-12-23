import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { Sequelize } from 'sequelize';
import { migrateElementTypeNames } from '../../common/migrations/elementTypeNames.js';
import { normalizeTypeName, validateElementType, validatePartialElementType } from '../../schemas/zod/markers.js';

const logger = { info() {}, warn() {}, error() {} };
const memory = () => new Sequelize({ dialect: 'sqlite', storage: ':memory:', logging: false });

describe('normalizeTypeName', () => {
  test('trims both ends and turns every inner run of whitespace into one hyphen', () => {
    assert.equal(normalizeTypeName('offshore-wind-turbine '), 'offshore-wind-turbine');
    assert.equal(normalizeTypeName('  Wind   Turbine\t'), 'Wind-Turbine');
    assert.equal(normalizeTypeName('Jacket 1'), 'Jacket-1');
  });

  test('keeps case and a name that is already canonical', () => {
    assert.equal(normalizeTypeName('Power-Tower'), 'Power-Tower');
  });
});

describe('ElementType name on save', () => {
  test('create stores the normalized name', () => {
    const result = validateElementType({ name: ' Wind Turbine ' });
    assert.ok(result.success);
    assert.equal(result.data.name, 'Wind-Turbine');
  });

  test('a partial update normalizes a name it carries and leaves it out when absent', () => {
    assert.equal(validatePartialElementType({ name: 'Solar  Panel' }).data.name, 'Solar-Panel');
    assert.equal('name' in validatePartialElementType({ color: 'red' }).data, false);
  });

  test('a name of only whitespace is refused', () => {
    assert.equal(validateElementType({ name: '   ' }).success, false);
  });
});

describe('ElementTypes.name migration', () => {
  test('normalizes the stored names; a second run changes nothing', async () => {
    const db = memory();
    await db.query('CREATE TABLE `ElementTypes` (`id` INTEGER PRIMARY KEY, `name` TEXT)');
    await db.query(
      "INSERT INTO `ElementTypes` (id, name) VALUES (1, 'Wind Turbine'), (2, 'offshore-wind-turbine '), (3, 'Power-Tower')"
    );

    const infos = [];
    const spy = { ...logger, info: (msg) => infos.push(msg) };
    await migrateElementTypeNames(db, spy);
    await migrateElementTypeNames(db, spy);

    const [rows] = await db.query('SELECT id, name FROM `ElementTypes` ORDER BY id');
    assert.deepEqual(
      rows.map((r) => r.name),
      ['Wind-Turbine', 'offshore-wind-turbine', 'Power-Tower']
    );
    assert.equal(infos.length, 1, 'only the first run renames something');
    await db.close();
  });

  test('a database with no ElementTypes table yet is left alone', async () => {
    const db = memory();
    await migrateElementTypeNames(db, logger);
    assert.deepEqual(await db.getQueryInterface().showAllTables(), []);
    await db.close();
  });
});
