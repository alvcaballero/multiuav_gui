import { Sequelize, Op } from 'sequelize';

import { useExternalDb, dbType, dbName, dbHost, dbPort, dbUser, dbPassword, dbStorage } from '../config/config.js';
import { setupModels } from '../schemas/database/index.js';
import { logger } from './logger.js';
import { migrateMissionTaskGraph } from './migrations/missionTaskGraph.js';
import { migrateMissionModel } from './migrations/missionModel.js';
import { migrateMissionCoverage } from './migrations/missionCoverage.js';
import { migrateDeviceAttributes } from './migrations/deviceAttributes.js';
import { migrateDeviceCameraHost } from './migrations/deviceCameraHost.js';
import { migrateDeviceSlowRelay } from './migrations/deviceSlowRelay.js';
import { migrateElementTypeNames } from './migrations/elementTypeNames.js';
import { migrateElementTypeCatalog } from './migrations/elementTypeCatalog.js';
import { migrateGeofenceArea } from './migrations/geofenceArea.js';
import { seedBuiltinElementTypes } from '../models/markers/elementTypeSeed.js';


logger.info('useExternalDb is ' + useExternalDb);

let sequelizeConfig = {
  dialect: 'sqlite',
  storage: dbStorage,
  logging: false,
  pool: { max: 1, idle: Infinity, maxUses: Infinity },
};

if (useExternalDb) {
  if (dbType === 'postgres') {
    sequelizeConfig = {
      dialect: 'postgres',
      database: dbName,
      user: dbUser,
      password: dbPassword,
      host: dbHost,
      port: dbPort,
      logging: false,
      dialectOptions: { useUTC: true, timezone: 'UTC' },
    };
  }
  if (dbType === 'mysql') {
    sequelizeConfig = {
      dialect: 'mysql',
      database: dbName,
      user: dbUser,
      password: dbPassword,
      host: dbHost,
      port: dbPort,
      logging: false,
      timezone: '+00:00',
    };
  }
}

const sequelize = new Sequelize(sequelizeConfig);

try {
  await sequelize.authenticate();
  logger.info('DB Connection successfully.');
} catch (error) {
  logger.error('Unable to connect to the database: ', error);
}

setupModels(sequelize);

try {
  await migrateMissionTaskGraph(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: mission task graph schema', error.message);
}

try {
  await migrateDeviceAttributes(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: device attributes', error.message);
}

try {
  await migrateDeviceCameraHost(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: device camera host', error.message);
}

try {
  await migrateDeviceSlowRelay(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: device slow relay', error.message);
}

try {
  await migrateElementTypeNames(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: element type names', error.message);
}

try {
  await migrateElementTypeCatalog(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: element type catalog', error.message);
}

try {
  await migrateMissionCoverage(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: mission coverage columns', error.message);
}

try {
  await sequelize.sync({ force: false });
  logger.info('DB  models were synchronized successfully.');
} catch (error) {
  logger.error('DB Unable to create tables : ', error);
}

// Additive column migrations — safe to run on every startup.
// Add new ALTER TABLE statements here when adding columns to existing tables.
const migrations = [
  `ALTER TABLE ChatMessage ADD COLUMN hidden INTEGER NOT NULL DEFAULT 0`,
  `ALTER TABLE Devices ADD COLUMN deletedAt DATETIME DEFAULT NULL`,
  // mission-db-schema refactor
  `ALTER TABLE Mission ADD COLUMN planId INTEGER DEFAULT NULL`,
  `ALTER TABLE Mission ADD COLUMN trigger TEXT DEFAULT 'automatic'`,
  `ALTER TABLE MissionPlan ADD COLUMN name TEXT DEFAULT NULL`,
  `ALTER TABLE MissionPlan ADD COLUMN source TEXT NOT NULL DEFAULT 'manual'`,
  `ALTER TABLE Mission ADD COLUMN errorMessage TEXT DEFAULT NULL`,
  // the request a plan answers (common/migrations/missionModel.js)
  `ALTER TABLE MissionPlan ADD COLUMN requestId INTEGER DEFAULT NULL REFERENCES MissionRequest (id)`,
  // who asked (REQUESTED_BY): null in the requests from before it was kept
  `ALTER TABLE MissionRequest ADD COLUMN requestedBy TEXT DEFAULT NULL`,
  // route-level error tracking: mirror Mission.errorMessage on each route so a
  // per-UAV failure (load failed, SFTP download empty/unreachable) is persisted.
  `ALTER TABLE MissionTask ADD COLUMN errorMessage TEXT DEFAULT NULL`,
  // takeoff held after a battery wait (models/mission/taskDispatcher.js)
  `ALTER TABLE MissionTask ADD COLUMN autoTakeoff INTEGER NOT NULL DEFAULT 0`,
  `ALTER TABLE MissionTask ADD COLUMN waitState TEXT DEFAULT NULL`,
  `ALTER TABLE MissionTask ADD COLUMN takeoffAt DATETIME DEFAULT NULL`,
  // file-level error tracking: a File that failed to download stays in FAIL with
  // no human-readable reason. Persist why (connection lost, download failed, ...).
  `ALTER TABLE File ADD COLUMN errorMessage TEXT DEFAULT NULL`,
  // position history: device-reported timestamp alongside the server-side fixTime
  // (may be missing/inconsistent per payload; kept for later reconciliation).
  `ALTER TABLE PositionHistory ADD COLUMN deviceTime DATETIME DEFAULT NULL`,
  // element type default attributes (geometry defaults inherited by ElementItems).
  `ALTER TABLE ElementTypes ADD COLUMN attributes JSON DEFAULT NULL`,
  // catalog data model: geometry (dimensions) stays type-only; per-instance
  // universal state (position/orientation/report caption) gets its own
  // columns instead of living inside the shared `attributes` geometry blob.
  `ALTER TABLE ElementItems ADD COLUMN altitude FLOAT DEFAULT NULL`,
  `ALTER TABLE ElementItems ADD COLUMN azimFront FLOAT DEFAULT NULL`,
  `ALTER TABLE Bases ADD COLUMN altitude FLOAT DEFAULT NULL`,
  `ALTER TABLE Bases ADD COLUMN azimFront FLOAT DEFAULT NULL`,
  `ALTER TABLE Bases ADD COLUMN attributes JSON DEFAULT NULL`,
  // Per-type semantic/parametric model file (e.g. a wtsem-format .type.yaml),
  // stored the same way as icon/model3d — a URL pointing at the asset on
  // disk, not the content itself.
  `ALTER TABLE ElementTypes ADD COLUMN definitionYaml TEXT DEFAULT NULL`,
  // What the device IS (config/devices/device_models/), next to its category (how it is talked to).
  // A device left null by this migration gets its category's default at boot (DevicesModel.addAllUAV).
  `ALTER TABLE Devices ADD COLUMN deviceModel TEXT DEFAULT NULL`,
  // catec and fuvex were one stack with two names (external_telemetry); catec's threat detection is a
  // capability of its device model now. Idempotent: no row matches the second time.
  `UPDATE Devices SET category = 'external_telemetry' WHERE category IN ('catec', 'fuvex')`,
  // chat run record: latency per LLM request, which prompt ran it, and which LLM run made a plan.
  `ALTER TABLE ChatUsage ADD COLUMN latencyMs INTEGER DEFAULT NULL`,
  `ALTER TABLE ChatUsage ADD COLUMN promptHash TEXT DEFAULT NULL`,
  `ALTER TABLE MissionPlan ADD COLUMN provenance JSON DEFAULT NULL`,
  // what the planner warned about (models/mission/missionPlan.js, plannerProblems)
  `ALTER TABLE MissionPlan ADD COLUMN warnings JSON DEFAULT NULL`,
  // a loaded mission waiting for its command (models/mission/missionScheduler.js, preflight.js)
  `ALTER TABLE Mission ADD COLUMN expiresAt DATETIME DEFAULT NULL`,
  `ALTER TABLE Mission ADD COLUMN allowLowBattery BOOLEAN NOT NULL DEFAULT false`,
  // pause / resume / abort (models/mission/missionControl.js)
  `ALTER TABLE MissionTask ADD COLUMN controlState TEXT DEFAULT NULL`,
  `ALTER TABLE MissionTask ADD COLUMN controlMessage TEXT DEFAULT NULL`,
  `ALTER TABLE Mission ADD COLUMN controlState TEXT DEFAULT NULL`,
  `ALTER TABLE Mission ADD COLUMN controlMessage TEXT DEFAULT NULL`,
];

for (const sql of migrations) {
  try {
    await sequelize.query(sql);
  } catch (e) {
    // "duplicate column name" means the column already exists — skip silently
    if (!e.message?.includes('duplicate column')) {
      logger.error(`Migration failed: ${sql}`, e.message);
    }
  }
}

// SQLite has no ALTER TABLE ... ALTER COLUMN / ALTER CONSTRAINT, so column-type
// and FK-reference fixes below rebuild the table (create the corrected shape,
// copy data across, drop the old table, rename). Each is guarded on the stale
// on-disk DDL so it only runs once.
if (sequelize.getDialect() === 'sqlite') {
  // `event.positionId` was declared INTEGER but the app has always stored a
  // [lat, lon, altitude] array in it. SQLite's INTEGER affinity silently stored
  // that as an unparseable comma-joined string (e.g. ",,"), which DataTypes.JSON
  // can't read back. Any existing row whose value isn't valid JSON is reset to
  // NULL since the original coordinates were never recoverable.
  try {
    const [[table]] = await sequelize.query(`SELECT sql FROM sqlite_master WHERE type='table' AND name='event'`);
    if (table?.sql && /`positionId`\s+INTEGER/i.test(table.sql)) {
      await sequelize.transaction(async (t) => {
        await sequelize.query(
          `CREATE TABLE \`event_new\` (
             \`id\` INTEGER PRIMARY KEY AUTOINCREMENT,
             \`type\` VARCHAR(255) NOT NULL,
             \`eventTime\` DATETIME NOT NULL,
             \`deviceId\` INTEGER REFERENCES \`Devices\` (\`id\`),
             \`positionId\` JSON,
             \`missionId\` INTEGER REFERENCES \`Mission\` (\`id\`),
             \`attributes\` JSON
           )`,
          { transaction: t }
        );
        await sequelize.query(
          `INSERT INTO \`event_new\` (id, type, eventTime, deviceId, positionId, missionId, attributes)
           SELECT id, type, eventTime, deviceId,
                  CASE WHEN json_valid(positionId) THEN positionId ELSE NULL END,
                  missionId, attributes
           FROM \`event\``,
          { transaction: t }
        );
        await sequelize.query('DROP TABLE `event`', { transaction: t });
        await sequelize.query('ALTER TABLE `event_new` RENAME TO `event`', { transaction: t });
      });
      logger.info('Migrated event.positionId column from INTEGER to JSON');
    }
  } catch (e) {
    logger.error('Migration failed: event.positionId column type change', e.message);
  }

  // `File.taskId` (formerly routeId)'s FK was left pointing at the legacy `Route`
  // table, which is now empty/orphaned — so every insert with a non-null taskId
  // permanently fails its FK check and addFile()'s try/catch silently swallows it
  // (files download from the UAV via SFTP but are never recorded in the DB).
  // Runs after migrateMissionTaskGraph, so the column is already named taskId here.
  try {
    const [[table]] = await sequelize.query(`SELECT sql FROM sqlite_master WHERE type='table' AND name='File'`);
    if (table?.sql && /REFERENCES\s+`Route`\s*\(/i.test(table.sql)) {
      await sequelize.transaction(async (t) => {
        await sequelize.query(
          `CREATE TABLE \`File_new\` (
             \`id\` INTEGER PRIMARY KEY AUTOINCREMENT,
             \`name\` VARCHAR(255) NOT NULL,
             \`taskId\` INTEGER REFERENCES \`MissionTask\` (\`id\`),
             \`missionId\` INTEGER REFERENCES \`Mission\` (\`id\`),
             \`deviceId\` INTEGER REFERENCES \`Devices\` (\`id\`),
             \`status\` INTEGER NOT NULL DEFAULT 0,
             \`type\` VARCHAR(255),
             \`path\` VARCHAR(255),
             \`path2\` VARCHAR(255),
             \`source\` JSON,
             \`date\` DATETIME NOT NULL,
             \`attributes\` JSON,
             errorMessage TEXT DEFAULT NULL
           )`,
          { transaction: t }
        );
        await sequelize.query(
          `INSERT INTO \`File_new\` (id, name, taskId, missionId, deviceId, status, type, path, path2, source, date, attributes, errorMessage)
           SELECT id, name, taskId, missionId, deviceId, status, type, path, path2, source, date, attributes, errorMessage
           FROM \`File\``,
          { transaction: t }
        );
        await sequelize.query('DROP TABLE `File`', { transaction: t });
        await sequelize.query('ALTER TABLE `File_new` RENAME TO `File`', { transaction: t });
      });
      logger.info('Migrated File.taskId foreign key from legacy Route table to MissionTask');
    }
  } catch (e) {
    logger.error('Migration failed: File.taskId FK reference change', e.message);
  }

  // `Bases.id` was a client-generated STRING (`base_N`), not guaranteed unique
  // across independently-created bases (the client fell back to
  // `base_${arrayIndex}` for a base with no id yet, so two different bases
  // could collide on the same id and silently overwrite each other via
  // upsert). Rebuild `Bases` with a real INTEGER AUTOINCREMENT primary key
  // assigned by the server. `Assignments.baseId` (the only other table with a
  // real reference to Bases) is cleared as part of this migration rather than
  // remapped — existing assignments are not considered valuable data to
  // preserve, and re-assigning a device to a base is a one-click action in
  // the UI.
  try {
    const [[table]] = await sequelize.query(`SELECT sql FROM sqlite_master WHERE type='table' AND name='Bases'`);
    if (table?.sql && /`id`\s+VARCHAR/i.test(table.sql)) {
      await sequelize.transaction(async (t) => {
        // Assignments.baseId REFERENCES Bases(id) — SQLite enforces that FK
        // even mid-DROP, so rebuilding Bases while Assignments still points
        // at it fails with SQLITE_CONSTRAINT. `foreign_keys` itself is a
        // no-op once a transaction has started (and this driver re-enables
        // it on every BEGIN regardless), but `defer_foreign_keys` IS
        // settable mid-transaction and postpones the check to COMMIT — by
        // then both Bases and Assignments have been rebuilt below, so the
        // constraint holds again and the commit succeeds.
        await sequelize.query('PRAGMA defer_foreign_keys = ON', { transaction: t });

        const oldBases = await sequelize.query(`SELECT id, typeId, name, latitude, longitude, corners FROM \`Bases\``, {
          transaction: t,
          type: sequelize.QueryTypes.SELECT,
        });

        // Preserve the existing `base_N` ordering as the new integer id when
        // possible; anything that doesn't match the pattern gets a fresh id
        // continuing after the highest one seen, so every row still gets a
        // unique id with no exceptions.
        const idMap = new Map(); // oldId (string) -> newId (number)
        let nextFreeId = 1;
        for (const base of oldBases) {
          const match = /^base_(\d+)$/.exec(base.id);
          if (match) {
            const candidate = Number(match[1]) + 1; // avoid 0 out of caution
            idMap.set(base.id, candidate);
            nextFreeId = Math.max(nextFreeId, candidate + 1);
          }
        }
        for (const base of oldBases) {
          if (!idMap.has(base.id)) {
            idMap.set(base.id, nextFreeId++);
          }
        }

        await sequelize.query(
          `CREATE TABLE \`Bases_new\` (
             \`id\` INTEGER PRIMARY KEY AUTOINCREMENT,
             \`typeId\` VARCHAR(255) REFERENCES \`ElementTypes\` (\`id\`),
             \`name\` VARCHAR(255),
             \`latitude\` FLOAT,
             \`longitude\` FLOAT,
             \`corners\` JSON
           )`,
          { transaction: t }
        );
        for (const base of oldBases) {
          await sequelize.query(
            `INSERT INTO \`Bases_new\` (id, typeId, name, latitude, longitude, corners)
             VALUES (:id, :typeId, :name, :latitude, :longitude, :corners)`,
            {
              transaction: t,
              replacements: {
                id: idMap.get(base.id),
                typeId: base.typeId ?? null,
                name: base.name ?? null,
                latitude: base.latitude,
                longitude: base.longitude,
                corners: base.corners ?? null,
              },
            }
          );
        }
        await sequelize.query('DROP TABLE `Bases`', { transaction: t });
        await sequelize.query('ALTER TABLE `Bases_new` RENAME TO `Bases`', { transaction: t });

        // Assignments.baseId can't be meaningfully remapped without knowing
        // which new base a client actually wants (its old string id carries
        // no relation to the new integer ids beyond this migration's own
        // renumbering). Rebuilt empty with the corrected column type —
        // existing rows are intentionally not preserved (confirmed
        // acceptable: this data isn't considered valuable).
        const [oldCount] = await sequelize.query(`SELECT COUNT(*) as count FROM \`Assignments\``, {
          transaction: t,
          type: sequelize.QueryTypes.SELECT,
        });
        await sequelize.query(
          `CREATE TABLE \`Assignments_new\` (
             \`id\` INTEGER PRIMARY KEY AUTOINCREMENT,
             \`baseId\` INTEGER NOT NULL REFERENCES \`Bases\` (\`id\`),
             \`deviceId\` INTEGER NOT NULL REFERENCES \`Devices\` (\`id\`),
             \`settings\` JSON DEFAULT '{}'
           )`,
          { transaction: t }
        );
        await sequelize.query('DROP TABLE `Assignments`', { transaction: t });
        await sequelize.query('ALTER TABLE `Assignments_new` RENAME TO `Assignments`', { transaction: t });

        logger.info(
          `Migrated Bases (${oldBases.length} rows) id column from VARCHAR to INTEGER AUTOINCREMENT; ` +
            `rebuilt Assignments with the corrected column type (${oldCount.count} pre-existing rows dropped)`
        );
      });
    }
  } catch (e) {
    logger.error('Migration failed: Bases.id column type change (VARCHAR -> INTEGER autoincrement)', e.message);
  }
}

try {
  await migrateMissionModel(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: mission request/plan/mission split', error.message);
}

try {
  await migrateGeofenceArea(sequelize, logger);
} catch (error) {
  logger.error('Migration failed: geofence area column', error.message);
}

try {
  await seedBuiltinElementTypes(sequelize, logger);
} catch (e) {
  logger.error('Seed failed: built-in element types', e.message);
}

export default sequelize;
export { Op };
