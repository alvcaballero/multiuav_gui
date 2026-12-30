// Geofence.area VARCHAR(255) -> TEXT in the databases that enforce the length (postgres, mysql): sync() never
// alters an existing column. SQLite ignores it, and changeColumn would rebuild the table for nothing.
// Runs AFTER sequelize.sync(), and is idempotent.
import { DataTypes } from 'sequelize';

export async function migrateGeofenceArea(sequelize, logger) {
  if (sequelize.getDialect() === 'sqlite') return;

  const qi = sequelize.getQueryInterface();
  const columns = await qi.describeTable('Geofence');
  if (!/char/i.test(columns.area?.type ?? '')) return;

  await qi.changeColumn('Geofence', 'area', { type: DataTypes.TEXT });
  logger.info('Migrated Geofence.area to TEXT');
}
