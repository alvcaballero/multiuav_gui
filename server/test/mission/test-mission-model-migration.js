import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { Sequelize } from 'sequelize';
import { setupModels } from '../../schemas/database/index.js';
import { migrateMissionModel, objectiveOf } from '../../common/migrations/missionModel.js';
import { migrateMissionCoverage } from '../../common/migrations/missionCoverage.js';

const logger = { info() {}, warn() {}, error() {} };
const all = (db, sql) => db.query(sql, { type: db.QueryTypes.SELECT });

const plan = (x) => ({ tasks: [{ task_id: 'T1', device: 'uav_1', wp: [{ pos: [x, 0, 10] }] }], version: '4' });
const request = {
  id: 118,
  name: 'automatic',
  case: 1,
  meteo: [],
  locations: [{ name: 'Tower', items: [{ latitude: 37, longitude: -6 }] }],
  devices: [{ id: 'uav_1', settings: { tower_height: 12, base: [37, -6, 1] } }],
};

/** Today's tables with the old columns of Mission on top, as sync() leaves an old database. */
async function oldDatabase(missions) {
  const db = new Sequelize({
    dialect: 'sqlite',
    storage: ':memory:',
    logging: false,
    pool: { max: 1, idle: Infinity, maxUses: Infinity },
  });
  // Instances of their own: setupModels initialises shared classes, so this file never opens two databases at once.
  setupModels(db);
  await db.sync();
  await db.query('DROP TABLE `Mission`');
  await db.query(
    'CREATE TABLE `Mission` (`id` INTEGER PRIMARY KEY AUTOINCREMENT, `name` VARCHAR(255) NOT NULL, `planId` INTEGER REFERENCES `MissionPlan` (`id`), `trigger` VARCHAR(255), `uav` JSON, `status` VARCHAR(255) NOT NULL, `initTime` DATETIME NOT NULL, `endTime` DATETIME, "request" JSON, `results` JSON, `mission` JSON, `errorMessage` VARCHAR(255), `expiresAt` DATETIME, `allowLowBattery` BOOLEAN NOT NULL DEFAULT false, `controlState` TEXT, `controlMessage` TEXT, externalId INTEGER DEFAULT NULL)'
  );
  // As the server does before sync(): the columns added later to Mission.
  await migrateMissionCoverage(db, logger);
  for (const m of missions) {
    if (m.saved) await db.models.MissionPlan.create({ id: m.planId, missionData: m.saved, source: m.trigger });
    await db.query(
      'INSERT INTO `Mission` (id, name, planId, trigger, uav, status, initTime, request, results, mission, errorMessage, externalId) VALUES (:id, :name, :planId, :trigger, \'[1]\', :status, :initTime, :request, \'[]\', :mission, :errorMessage, :externalId)',
      {
        replacements: {
          name: `m${m.id}`,
          planId: null,
          status: 'finish',
          initTime: '2026-07-10 15:23:10.922 +00:00',
          errorMessage: null,
          externalId: null,
          ...m,
          request: JSON.stringify(m.request ?? {}),
          mission: JSON.stringify(m.mission ?? {}),
        },
      }
    );
  }
  return db;
}

describe('Mission row -> MissionRequest / MissionPlan / Mission', () => {
  test('every part goes to its place and nothing that flew is lost; a second run changes nothing', async () => {
    const db = await oldDatabase([
      { id: 5000, trigger: 'automatic', externalId: 118, request, planId: 10, saved: plan(1), mission: plan(1) },
      { id: 5001, trigger: 'manual', planId: 11, saved: plan(2), mission: { ...plan(2), version: undefined } },
    ]);
    await db.query("INSERT INTO `MissionTask` (id, missionId, taskKey, dependsOn, action, status, initTime) VALUES (7, 5000, 'T1', '[]', 'ROUTE', 'end', '2026-07-10')");
    await db.query("INSERT INTO `File` (name, taskId, missionId, status, date) VALUES ('photo.jpg', 7, 5000, 0, '2026-07-10')");

    await migrateMissionModel(db, logger);
    await migrateMissionModel(db, logger);

    const { Mission, MissionPlan, MissionRequest } = db.models;
    assert.deepEqual((await Mission.findAll()).map((m) => [m.id, m.planId, m.status]), [[5000, 10, 'finish'], [5001, 11, 'finish']]);
    const columns = Object.keys(await db.getQueryInterface().describeTable('Mission'));
    for (const gone of ['request', 'mission', 'externalId']) assert.ok(!columns.includes(gone), gone);

    const requests = await MissionRequest.findAll();
    assert.equal(requests.length, 1, 'a mission loaded by hand was not requested by anybody');
    const [saved] = requests;
    assert.equal(saved.externalId, 118);
    assert.equal(saved.objective, '1');
    assert.equal(saved.planner, 'smart-flies');
    assert.equal(saved.status, 'planned');
    assert.deepEqual(saved.locations, request.locations);
    assert.deepEqual(saved.devices, request.devices);
    assert.equal(saved.createdAt.toISOString(), '2026-07-10T15:23:10.922Z');
    assert.deepEqual((await MissionPlan.findAll()).map((p) => [p.id, p.requestId]), [[10, saved.id], [11, null]]);

    assert.deepEqual(await all(db, 'SELECT taskId, missionId FROM `File`'), [{ taskId: 7, missionId: 5000 }]);
    assert.deepEqual(await all(db, 'PRAGMA foreign_key_check'), []);
    await db.close();
  });

  test('a mission that never had a plan is left as the request it was, with its reason', async () => {
    const db = await oldDatabase([
      { id: 1, trigger: 'automatic', status: 'cancelled', errorMessage: 'no devices', request: { ...request, devices: [] } },
      { id: 2, trigger: 'automatic', status: 'error', errorMessage: 'timeout', externalId: 9, request: { ...request, planner: 'builtin' } },
    ]);
    await migrateMissionModel(db, logger);
    assert.equal(await db.models.Mission.count(), 0);
    const rows = (await db.models.MissionRequest.findAll()).map((r) => [r.externalId, r.status, r.errorMessage, r.objective, r.planner]);
    assert.deepEqual(rows, [
      [1, 'refused', 'no devices', null, 'smart-flies'],
      [9, 'error', 'timeout', '1', 'builtin'],
    ]);
    await db.close();
  });

  test('a mission whose plan was not saved, or is not the one it flew, gets a plan from its own copy', async () => {
    const db = await oldDatabase([
      { id: 1, trigger: 'manual', mission: plan(1) },
      { id: 2, trigger: 'manual', planId: 10, saved: plan(2), mission: plan(3) },
    ]);
    await migrateMissionModel(db, logger);
    for (const [id, x] of [[1, 1], [2, 3]]) {
      const mission = await db.models.Mission.findByPk(id);
      const flown = await db.models.MissionPlan.findByPk(mission.planId);
      assert.equal(flown.missionData.tasks[0].wp[0].pos[0], x);
    }
    assert.deepEqual((await db.models.MissionPlan.findByPk(10)).missionData, plan(2), 'the saved plan is not touched');
    await db.close();
  });

  test('a database with no Mission table yet is left alone', async () => {
    const db = new Sequelize({ dialect: 'sqlite', storage: ':memory:', logging: false });
    await migrateMissionModel(db, logger);
    assert.deepEqual(await db.getQueryInterface().showAllTables(), []);
    await db.close();
  });

  test('objectiveOf: the case is the mission type, except vegetation, planned as a tower', () => {
    const of = (planCase, settings) => objectiveOf({ case: planCase, devices: settings ? [{ settings }] : [] });
    assert.equal(of(4, { takeoff_height: 5 }), '4');
    assert.equal(of(0, {}), '0');
    assert.equal(of(1, { tower_height: 5 }), '1');
    assert.equal(of(1, { takeoff_height: 5 }), '3');
    assert.equal(of(1, null), null, 'nothing to tell them apart');
    assert.equal(objectiveOf(null), null);
  });
});
