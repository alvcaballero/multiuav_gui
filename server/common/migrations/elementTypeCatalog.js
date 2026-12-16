// ElementTypes catalog migration (idempotent, runs before sequelize.sync()):
// 1. Adds `key` column, backfills every existing row (built-in rows with their config/ key,
//    others with slugify(name) + suffix on collision), and adds UNIQUE indexes on `key` and `name`.
// 2. Moves legacy `data/element-types/<id>-<slug>/` folders to `<key>/` (in `config/` for built-in,
//    in `data/` for user types), outside the DB transaction (filesystem has no rollback).
// 3. Writes `type.yaml` for each built-in type whose folder doesn't have one yet.
import fs from 'node:fs';
import path from 'node:path';
import { normalizeTypeName } from '../../schemas/zod/markers.js';
import {
  BUILTIN_ELEMENT_TYPES_DIR,
  USER_ELEMENT_TYPES_DIR,
  TYPE_FILE,
  listDirKeys,
  slugify,
  uniqueKey,
  writeTypeYaml,
} from '../../models/markers/elementTypeStore.js';

function parseAttributes(raw) {
  if (raw == null) return null;
  if (typeof raw === 'object') return raw;
  try {
    return JSON.parse(raw);
  } catch {
    return null;
  }
}

function findLegacyFolder(userDir, id, currentKey) {
  if (!fs.existsSync(userDir)) return null;
  const boundary = new RegExp(`^${id}(-.*)?$`);
  const entries = fs.readdirSync(userDir, { withFileTypes: true }).filter((e) => e.isDirectory());
  const match = entries.find((e) => boundary.test(e.name) && e.name !== currentKey);
  return match ? match.name : null;
}

export async function migrateElementTypeCatalog(
  sequelize,
  logger,
  { builtinDir = BUILTIN_ELEMENT_TYPES_DIR, userDir = USER_ELEMENT_TYPES_DIR } = {}
) {
  const qi = sequelize.getQueryInterface();
  const q = (name) => qi.quoteIdentifier(name);
  const tables = (await qi.showAllTables()).map((t) => (typeof t === 'string' ? t : t.tableName));
  if (!tables.includes('ElementTypes')) return;

  const columns = await qi.describeTable('ElementTypes');
  const builtinKeys = listDirKeys(builtinDir);
  let migratedColumn = false;

  if (!columns.key) {
    await sequelize.query(`ALTER TABLE ${q('ElementTypes')} ADD COLUMN ${q('key')} TEXT`);

    const [rows] = await sequelize.query(
      `SELECT ${q('id')}, ${q('name')}, ${q('isCustom')} FROM ${q('ElementTypes')} ORDER BY ${q('id')}`
    );

    const usedKeys = new Set();
    const usedNames = new Set();

    // Reserve built-in keys matched by existing non-custom rows first so a user row
    // with a similar name can't steal a built-in key.
    const assignments = new Map();
    for (const row of rows) {
      const slug = slugify(row.name);
      if (!row.isCustom && builtinKeys.has(slug) && !usedKeys.has(slug)) {
        assignments.set(row.id, slug);
        usedKeys.add(slug);
      }
    }

    for (const row of rows) {
      let key = assignments.get(row.id);
      if (!key) {
        // Avoid colliding with any built-in folder key on disk too.
        const taken = new Set([...usedKeys, ...builtinKeys]);
        key = uniqueKey(slugify(row.name), taken);
        usedKeys.add(key);
      }

      // Ensure normalized name uniqueness before creating the UNIQUE index.
      let name = normalizeTypeName(row.name) || key;
      if (usedNames.has(name)) {
        let n = 2;
        while (usedNames.has(`${name}-${n}`)) n += 1;
        name = `${name}-${n}`;
      }
      usedNames.add(name);

      await sequelize.query(
        `UPDATE ${q('ElementTypes')} SET ${q('key')} = :key, ${q('name')} = :name WHERE ${q('id')} = :id`,
        { replacements: { id: row.id, key, name } }
      );
    }
    migratedColumn = true;
    logger.info(`Migrated ElementTypes: added key column for ${rows.length} row(s)`);
  }

  // Ensure UNIQUE indexes on key and name exist (idempotent).
  await sequelize.query(
    `CREATE UNIQUE INDEX IF NOT EXISTS ${q('ElementTypes_key_unique')} ON ${q('ElementTypes')} (${q('key')})`
  );
  await sequelize.query(
    `CREATE UNIQUE INDEX IF NOT EXISTS ${q('ElementTypes_name_unique')} ON ${q('ElementTypes')} (${q('name')})`
  );

  // Filesystem migration (outside DB transaction — filesystem has no rollback):
  // move any remaining legacy `data/element-types/<id>-<slug>/` folders to `<key>/`,
  // and write missing `type.yaml` for built-in types.
  const [allRows] = await sequelize.query(
    `SELECT ${q('id')}, ${q('key')}, ${q('name')}, ${q('description')}, ${q('color')}, ${q('isCustom')}, ${q('attributes')} FROM ${q('ElementTypes')} ORDER BY ${q('id')}`
  );

  const moved = [];
  const wroteYaml = [];

  for (const row of allRows) {
    if (!row.key) continue;
    const isCustom = Boolean(row.isCustom);
    const targetDir = path.join(isCustom ? userDir : builtinDir, row.key);
    const legacyName = findLegacyFolder(userDir, row.id, isCustom ? row.key : null);

    if (legacyName && !fs.existsSync(targetDir)) {
      fs.mkdirSync(path.dirname(targetDir), { recursive: true });
      fs.renameSync(path.join(userDir, legacyName), targetDir);
      moved.push(`${legacyName} -> ${isCustom ? 'data' : 'config'}/${row.key}`);
    }

    if (!isCustom && fs.existsSync(targetDir)) {
      const typeYamlPath = path.join(targetDir, TYPE_FILE);
      if (!fs.existsSync(typeYamlPath)) {
        writeTypeYaml(
          row.key,
          {
            name: row.name,
            description: row.description,
            color: row.color,
            attributes: parseAttributes(row.attributes),
          },
          { builtinDir }
        );
        wroteYaml.push(row.key);
      }
    }
  }

  if (moved.length) logger.info(`Moved ${moved.length} element type asset folder(s): ${moved.join(', ')}`);
  if (wroteYaml.length) logger.info(`Wrote ${TYPE_FILE} for ${wroteYaml.length} built-in element type(s): ${wroteYaml.join(', ')}`);
  if (migratedColumn && !moved.length && !wroteYaml.length) {
    // Already logged column migration above.
  }
}
