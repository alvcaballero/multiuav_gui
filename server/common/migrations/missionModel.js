import { isDeepStrictEqual } from 'node:util';
import { REQUEST_STATUS } from '../../config/status.js';

// A mission used to be three things in one row: what was asked (`request`, `externalId`), how to do it (`mission`, a
// copy of the plan) and its execution. They are now MissionRequest → MissionPlan → Mission. This moves each part of the
// old rows to its place, fills in what was never written down, and drops the old columns.
//
// Runs once: only while `Mission` still has one of those columns. AFTER sequelize.sync() and the additive columns, which
// create MissionRequest and MissionPlan.requestId. All or nothing: it is one transaction.
const OLD_COLUMNS = ['request', 'mission', 'externalId'];

// Until planners.yaml (2026-12-10) there was only one planner, and since then the request says which one.
const ONLY_PLANNER_BEFORE = 'smart-flies';

const parse = (value) => {
  if (typeof value !== 'string') return value ?? null;
  try {
    return JSON.parse(value);
  } catch {
    return null;
  }
};
const isPlan = (mission) => (mission?.tasks?.length ?? 0) > 0 || (mission?.route?.length ?? 0) > 0;
const samePlan = (a, b) => isDeepStrictEqual({ ...a, version: null }, { ...b, version: null });

/**
 * The mission type (its id) of an old request, which only kept the `case` it was planned with. The two are the same
 * number except in vegetation (id 3), planned as case 1 like the towers (id 1): it is the only one of them that has a
 * `takeoff_height`. With no device in the request there are no settings to tell them apart: null, unknown.
 */
export function objectiveOf(request) {
  if (request?.case == null) return null;
  if (request.case !== 1) return String(request.case);
  const settings = request.devices?.[0]?.settings;
  if (!settings) return null;
  return 'takeoff_height' in settings ? '3' : '1';
}

export async function migrateMissionModel(sequelize, logger) {
  const qi = sequelize.getQueryInterface();
  const q = (name) => qi.quoteIdentifier(name);
  const tables = (await qi.showAllTables()).map((t) => (typeof t === 'string' ? t : t.tableName));
  if (!tables.includes('Mission')) return;
  const stale = Object.keys(await qi.describeTable('Mission')).filter((column) => OLD_COLUMNS.includes(column));
  if (stale.length === 0) return;

  const { MissionRequest, MissionPlan } = sequelize.models;
  const done = { missions: 0, requests: 0, plans: 0, withoutPlan: 0 };
  await sequelize.transaction(async (transaction) => {
    const run = (sql, replacements = {}) => sequelize.query(sql, { transaction, replacements });
    const rows = await sequelize.query(`SELECT * FROM ${q('Mission')} ORDER BY ${q('initTime')}, ${q('id')}`, {
      transaction,
      type: sequelize.QueryTypes.SELECT,
    });

    for (const row of rows) {
      const createdAt = new Date(row.initTime);
      const flown = parse(row.mission);
      const asked = parse(row.request);

      // The copy is what was sent to the devices: with no plan saved, or a different one, it becomes the plan.
      let plan = row.planId != null ? await MissionPlan.findByPk(row.planId, { transaction }) : null;
      if (isPlan(flown) && !(plan && samePlan(flown, plan.missionData))) {
        plan = await MissionPlan.create({ missionData: flown, source: row.trigger ?? 'automatic', createdAt }, { transaction });
        done.plans += 1;
      }

      if (row.trigger !== 'manual') {
        const request = await MissionRequest.create(
          {
            // Before the column existed, the external id WAS the primary key.
            externalId: row.externalId ?? row.id,
            name: row.name,
            objective: objectiveOf(asked),
            locations: asked?.locations ?? [],
            planner: asked?.planner ?? ONLY_PLANNER_BEFORE,
            devices: asked?.devices ?? null,
            status: plan
              ? REQUEST_STATUS.PLANNED
              : row.status === 'cancelled'
                ? REQUEST_STATUS.REFUSED
                : REQUEST_STATUS.ERROR,
            errorMessage: plan ? null : row.errorMessage,
            createdAt,
          },
          { transaction }
        );
        done.requests += 1;
        if (plan) await plan.update({ requestId: request.id }, { transaction });
      }

      const id = { id: row.id };
      if (plan) {
        if (plan.id !== row.planId) {
          await run(`UPDATE ${q('Mission')} SET ${q('planId')} = :planId WHERE ${q('id')} = :id`, { ...id, planId: plan.id });
        }
        done.missions += 1;
        continue;
      }
      // It never had a plan, so it never was a mission: what is left of it is its request, just saved.
      for (const [table, column] of [
        ['File', 'missionId'],
        ['event', 'missionId'],
      ]) {
        await run(`UPDATE ${q(table)} SET ${q(column)} = NULL WHERE ${q(column)} = :id`, id);
      }
      await run(
        `UPDATE ${q('File')} SET ${q('taskId')} = NULL
         WHERE ${q('taskId')} IN (SELECT ${q('id')} FROM ${q('MissionTask')} WHERE ${q('missionId')} = :id)`,
        id
      );
      await run(`DELETE FROM ${q('MissionTask')} WHERE ${q('missionId')} = :id`, id);
      await run(`DELETE FROM ${q('Mission')} WHERE ${q('id')} = :id`, id);
      done.withoutPlan += 1;
    }

    // The native statement: Sequelize's removeColumn rebuilds the table in SQLite and can drop its REFERENCES.
    for (const column of stale) await run(`ALTER TABLE ${q('Mission')} DROP COLUMN ${q(column)}`);
  });
  logger.info(
    `Migrated Mission to request/plan/mission: ${done.missions} missions kept, ${done.requests} requests, ` +
      `${done.plans} plans recovered from a mission, ${done.withoutPlan} missions with no plan left as a request`
  );
}
