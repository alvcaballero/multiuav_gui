// ElementTypes.name -> normalizeTypeName(name): no leading/trailing whitespace, inner whitespace as
// one hyphen ('Wind Turbine' -> 'Wind-Turbine', 'offshore-wind-turbine ' -> 'offshore-wind-turbine').
// Every save is normalized already (schemas/zod/markers.js); this fixes the rows stored before.
// The asset folder (`<id>-<slug>`) is not touched: slugify gives the same slug for both forms.
// Runs at startup like the other migrations. Idempotent: no row changes the second time.
import { normalizeTypeName } from '../../schemas/zod/markers.js';

export async function migrateElementTypeNames(sequelize, logger) {
  const qi = sequelize.getQueryInterface();
  const q = (name) => qi.quoteIdentifier(name);
  const tables = (await qi.showAllTables()).map((t) => (typeof t === 'string' ? t : t.tableName));
  if (!tables.includes('ElementTypes')) return;

  const [rows] = await sequelize.query(`SELECT ${q('id')}, ${q('name')} FROM ${q('ElementTypes')}`);
  const renamed = [];
  for (const { id, name } of rows) {
    const normalized = normalizeTypeName(name);
    if (normalized === name || !normalized) continue;
    await sequelize.query(`UPDATE ${q('ElementTypes')} SET ${q('name')} = :name WHERE ${q('id')} = :id`, {
      replacements: { id, name: normalized },
    });
    renamed.push(`${JSON.stringify(name)} -> ${JSON.stringify(normalized)}`);
  }
  if (renamed.length) logger.info(`Normalized ${renamed.length} element type name(s): ${renamed.join(', ')}`);
}
