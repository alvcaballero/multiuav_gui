import sequelize, { Op } from '../../common/sequelize.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { allowLaunchAutomaticMission, MISSION_WAIT_TTL_MS } from '../../config/config.js';
import { SCHEDULE_STATUS as S, SCHEDULE_OPEN_STATUS } from '../../config/status.js';

// The rows of MissionSchedule and their transitions. What moves them by the clock or by the operator is
// missionScheduler.js; this file launches nothing, so mission.js and missionRequest.js may use it.

/** `ALLOW_LAUNCH_AUTOMATIC_MISSION`, read here by everybody (an object so that a test can turn it off). */
export const scheduleSettings = { allowAutomatic: allowLaunchAutomaticMission };

/** Until when an approval waits; null = for ever (MISSION_WAIT_TTL_MS=0). */
export const approvalDeadline = (now = new Date()) =>
  MISSION_WAIT_TTL_MS > 0 ? new Date(now.getTime() + MISSION_WAIT_TTL_MS) : null;

/** A refusal of the schedules API: `status` and `code` are what the client gets. */
export class ScheduleError extends Error {
  constructor(status, code, message) {
    super(message);
    this.name = 'ScheduleError';
    this.status = status;
    this.code = code;
  }
}

const invalid = (message) => new ScheduleError(400, 'INVALID_SCHEDULE', message);

// A date WITH its zone: without one, the server would read it in ITS time zone, hours away from what was meant.
const ISO_WITH_ZONE = /^(\d{4})-(\d{2})-(\d{2})T\d{2}:\d{2}(:\d{2}(\.\d+)?)?(Z|[+-]\d{2}:?\d{2})$/;

function parseDate(value, now) {
  const match = typeof value === 'string' ? ISO_WITH_ZONE.exec(value) : null;
  const date = match ? new Date(value) : null;
  // `Date` rolls 30 February over into March instead of refusing it.
  const day = match && new Date(Date.UTC(match[1], match[2] - 1, match[3])).getUTCDate();
  if (!date || Number.isNaN(date.getTime()) || day !== Number(match[3])) {
    const got = JSON.stringify(value);
    throw invalid(`'scheduledAt' debe ser una fecha ISO 8601 con zona horaria (Z o desplazamiento): ${got}`);
  }
  if (date <= now) throw invalid(`'scheduledAt' debe ser una fecha futura: ${value}`);
  return date;
}

/**
 * The scheduling keys of a body. It is the PRESENCE of `scheduledAt` that tells "later" from "now": a bad value is
 * refused, never read as "now".
 * @param {object} body
 * @param {object} [options]
 * @param {Date} [options.now]
 * @param {boolean} [options.patch] changing a row: every key on its own
 * @returns {object|null} the values sent; null when nothing is to be scheduled (never for a patch)
 * @throws {ScheduleError} 400
 */
export function parseSchedule(body = {}, { now = new Date(), patch = false } = {}) {
  const has = (key) => Object.hasOwn(body, key);
  const values = {};
  if (has('scheduledAt')) values.scheduledAt = parseDate(body.scheduledAt, now);
  else if (!patch && (has('toleranceS') || body.autoLaunch === true || body.replan === true)) {
    throw invalid("Falta 'scheduledAt': no se lanza ahora algo que pide opciones de programación");
  } else if (!patch) return null;

  if (has('toleranceS')) {
    if (!Number.isInteger(body.toleranceS) || body.toleranceS <= 0) {
      throw invalid("'toleranceS' debe ser un número entero de segundos mayor que 0");
    }
    values.toleranceS = body.toleranceS;
  }
  for (const key of ['autoLaunch', 'replan']) {
    if (!has(key)) continue;
    if (typeof body[key] !== 'boolean') throw invalid(`'${key}' debe ser true o false`);
    values[key] = body[key];
  }
  if (values.autoLaunch && !scheduleSettings.allowAutomatic) {
    throw invalid("El lanzamiento automático está desactivado en el servidor: 'autoLaunch' no está permitido");
  }
  return values;
}

export class missionScheduleModel {
  static async create(values) {
    const row = await sequelize.models.MissionSchedule.create(values);
    this._emit(row);
    return row;
  }

  static async get(id) {
    return await sequelize.models.MissionSchedule.findByPk(id);
  }

  /** The newest row of a request. */
  static async ofRequest(requestId) {
    return await sequelize.models.MissionSchedule.findOne({ where: { requestId }, order: [['id', 'DESC']] });
  }

  /** Whether the request still has a takeoff to come (or happening): a re-send of it is a duplicate. */
  static async isPending(requestId) {
    const status = [...SCHEDULE_OPEN_STATUS, S.LAUNCHING];
    return (await sequelize.models.MissionSchedule.count({ where: { requestId, status } })) > 0;
  }

  static async getOpen() {
    return await sequelize.models.MissionSchedule.findAll({
      where: { status: SCHEDULE_OPEN_STATUS },
      order: [['id', 'ASC']],
    });
  }

  /**
   * Without filters: every row not finished, plus those of the last 24 h. A row is placed in time by its date, or by
   * its creation when it has none (an approval).
   * @param {{ from?: string, to?: string, status?: string }} [filters]
   */
  static async list({ from, to, status } = {}, now = new Date()) {
    const rows = await sequelize.models.MissionSchedule.findAll({
      ...(status && { where: { status } }),
      order: [['id', 'DESC']],
    });
    const time = (row) => (row.scheduledAt ?? row.createdAt).getTime();
    if (from || to || status) {
      return rows.filter((row) => (!from || time(row) >= Date.parse(from)) && (!to || time(row) <= Date.parse(to)));
    }
    const dayAgo = now.getTime() - 24 * 60 * 60 * 1000;
    const alive = [...SCHEDULE_OPEN_STATUS, S.LAUNCHING];
    return rows.filter((row) => alive.includes(row.status) || time(row) >= dayAgo);
  }

  /**
   * Writes on a row only if it still is what `where` says: the conditional update is what keeps a row from being taken
   * twice.
   * @returns {Promise<object|null>} the row as it is now, or null when nothing changed
   */
  static async update(id, values, where = {}) {
    const [changed] = await sequelize.models.MissionSchedule.update(values, { where: { id, ...where } });
    if (!changed) return null;
    const row = await this.get(id);
    this._emit(row);
    return row;
  }

  /** The first plan of a dated request. False when its row no longer waits for it (cancelled, missed, edited). */
  static async planArrived(requestId, values) {
    const row = await this.ofRequest(requestId);
    if (!row) return false;
    return !!(await this.update(
      row.id,
      { ...values, status: S.SCHEDULED },
      { status: S.PLANNING, planId: { [Op.is]: null } }
    ));
  }

  /** The planner gave no plan for a dated request. */
  static async planFailed(requestId, errorMessage) {
    const row = await this.ofRequest(requestId);
    if (!row) return;
    await this.update(row.id, { status: S.ERROR, errorMessage }, { status: S.PLANNING, planId: { [Op.is]: null } });
  }

  /** A plan that takes off by another way no longer waits for approval: confirming it later would fly it twice. */
  static async closeApprovals(planId) {
    const rows = await sequelize.models.MissionSchedule.findAll({
      where: { planId, scheduledAt: { [Op.is]: null }, status: SCHEDULE_OPEN_STATUS },
    });
    for (const row of rows) {
      await this.update(
        row.id,
        { status: S.CANCELLED, errorMessage: 'El plan se cargó o lanzó a mano' },
        { status: SCHEDULE_OPEN_STATUS }
      );
    }
  }

  /**
   * At startup. A row left `launching` or `planning` belongs to a process that is gone: nobody knows whether it took
   * off, and it is never launched again by itself. The rest goes on with the clock.
   */
  static async failInterrupted() {
    const rows = await sequelize.models.MissionSchedule.findAll({ where: { status: [S.LAUNCHING, S.PLANNING] } });
    for (const row of rows) {
      const errorMessage =
        row.status === S.LAUNCHING
          ? 'El servidor se reinició durante el lanzamiento: comprobar si el vehículo despegó'
          : 'El servidor se reinició mientras se planificaba';
      await this.update(row.id, { status: S.ERROR, errorMessage }, { status: row.status });
    }
  }

  static _emit(row) {
    eventBus.emitSafe(EVENTS.MISSION_SCHEDULE_UPDATED, row.get({ plain: true }));
  }
}
