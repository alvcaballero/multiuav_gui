import { SCHEDULE_TICK_MS, SCHEDULE_NOTICE_MS } from '../../config/config.js';
import { eventsController } from '../../controllers/events.js';
import { missionLogger as logger } from '../../common/logger.js';
import { SCHEDULE_STATUS as S, SCHEDULE_OPEN_STATUS, SCHEDULE_TRIGGER } from '../../config/status.js';
import { missionModel, oneAtATime, PlanNotFoundError } from './mission.js';
import { missionPlanModel, plannerProblems } from './missionPlan.js';
import {
  missionScheduleModel,
  scheduleSettings,
  approvalDeadline,
  parseSchedule,
  ScheduleError,
} from './missionSchedule.js';
import { requestPlanningModel, announcePlannerWarnings, announceTakeoff } from './requestPlanning.js';
import { PreflightError, unverifiedOf } from './preflight.js';
import { PROBLEM_LEVEL } from './missionValidator.js';

// What happens by the clock and what the operator does with a takeoff still to come:
//  - a loaded mission nobody commands is cancelled, so it does not hold its devices forever (nor get commanded hours
//    later, over a fleet that is somewhere else);
//  - the MissionSchedule rows: notice, confirmation, launch, missed, approval expiry, replan.
// Everything that reads a row and then changes it runs inside `oneAtATime`, with the loads and launches: a cancel
// cannot fall in the middle of a launch, nor a device be taken between its preflight and its takeoff.

const WARNING_BEFORE_MS = 5 * 60 * 1000;
const CANCEL_REASON = 'Cancelled by the operator';

// id -> the deadline (ms) already warned about: an extended one is warned again before the new one.
const _warned = new Map(); // loaded missions
const _warnedApprovals = new Map();
// schedule id -> the replan whose plan is still wanted. A newer replan, an edit, a cancel or a missed date drop it.
const _replans = new Map();
let _lastReplan = 0;
let _timer = null;
let _ticking = false;

const tell = (missionId, message, type = 'warning') =>
  eventsController.addEvent({ type, deviceId: null, missionId, attributes: { action: 'Mission', message } });
const label = (row) => `'${row.name}' (schedule ${row.id})`;
const errorsOf = (problems) => problems.filter((p) => p.level === PROBLEM_LEVEL.ERROR);
const lastMoment = (row) => row.scheduledAt.getTime() + row.toleranceS * 1000;
const wrongState = (row) =>
  new ScheduleError(409, 'WRONG_STATE', `Schedule ${row.id} does not allow that action (status: ${row.status})`);

/** `checkPlan`, with a plan that cannot fly any more told as problems instead of thrown. */
async function inspect(planId) {
  try {
    return await missionModel.checkPlan(planId);
  } catch (err) {
    return {
      problems: err.problems ?? [{ level: PROBLEM_LEVEL.ERROR, code: 'invalid_plan', message: err.message }],
      failed: true,
    };
  }
}

/** Why `autoLaunch` does not apply to this row: it must be a person. Null = it may go by itself. */
function needsPerson(row, problems) {
  if (row.replanFailed) return row.reason ?? 'Replanning failed: confirming flies the PREVIOUS plan';
  if (!row.autoLaunch) return 'Waiting for the operator to confirm';
  if (!scheduleSettings.allowAutomatic) return 'Automatic launch is disabled';
  const unverified = unverifiedOf(problems);
  if (unverified.length) return `Not verified: ${unverified.map((p) => p.message).join('; ')}`;
  return null;
}

export class missionScheduler {
  /** Call once at server startup (server.js). */
  static start() {
    if (_timer) return;
    _timer = setInterval(() => {
      this.tick().catch((err) => logger.error(`missionScheduler: ${err.message}`, err.stack));
    }, SCHEDULE_TICK_MS).unref();
  }

  static stop() {
    clearInterval(_timer);
    _timer = null;
  }

  /** @param {Date} [now] */
  static async tick(now = new Date()) {
    if (_ticking) return; // a load in progress holds an expiry back: do not pile up
    _ticking = true;
    // `now` as time goes by: a row may have waited its turn behind a slow launch.
    const started = Date.now();
    const clock = () => new Date(now.getTime() + (Date.now() - started));
    try {
      await this._expireMissions(now);
      for (const { id } of await missionScheduleModel.getOpen()) {
        try {
          await oneAtATime(() => this._advance(id, clock()));
        } catch (err) {
          logger.error(`missionScheduler: schedule ${id}: ${err.message}`, err.stack);
        }
      }
    } finally {
      _ticking = false;
    }
  }

  static async _expireMissions(now) {
    for (const { id, name, expiresAt } of await missionModel.getExpiringMissions()) {
      const left = expiresAt.getTime() - now.getTime();
      if (left <= 0) {
        if (await missionModel.expireMission(id, now)) {
          _warned.delete(id);
          await tell(id, `Mission ${name} (${id}) was cancelled: nobody commanded it in time`);
        }
      } else if (left <= WARNING_BEFORE_MS && _warned.get(id) !== expiresAt.getTime()) {
        _warned.set(id, expiresAt.getTime());
        const minutes = Math.ceil(left / 60000);
        await tell(id, `Mission ${name} (${id}) will be cancelled in ${minutes} min if it is not commanded`);
      }
    }
  }

  // ─── The clock, one row (inside oneAtATime) ──────────────────────────────

  static async _advance(id, now) {
    const row = await missionScheduleModel.get(id);
    if (!row || !SCHEDULE_OPEN_STATUS.includes(row.status)) return;
    if (!row.scheduledAt) return this._advanceApproval(row, now);
    if (now.getTime() > lastMoment(row)) return this._miss(row);
    if (row.status === S.PLANNING) return;

    const at = row.scheduledAt.getTime();
    if (row.replan && !row.replannedAt) {
      const lead = SCHEDULE_NOTICE_MS + (await requestPlanningModel.planningTimeoutMs(row.requestId));
      if (now.getTime() >= at - lead) return this._startReplan(row, now);
    }
    if (row.status === S.SCHEDULED && now.getTime() >= at - SCHEDULE_NOTICE_MS) return this._notice(row);
    if (row.status === S.CONFIRMED && now.getTime() >= at) return this._fly(row);
  }

  static async _advanceApproval(row, now) {
    if (!row.expiresAt) return;
    const left = row.expiresAt.getTime() - now.getTime();
    if (left <= 0) return this._miss(row);
    if (left <= WARNING_BEFORE_MS && _warnedApprovals.get(row.id) !== row.expiresAt.getTime()) {
      _warnedApprovals.set(row.id, row.expiresAt.getTime());
      await tell(null, `Plan ${label(row)} expires in ${Math.ceil(left / 60000)} min if nobody approves it`);
    }
  }

  static async _miss(row) {
    _replans.delete(row.id);
    let why = 'nobody approved it in time';
    if (row.scheduledAt) {
      const errors = (row.problems ?? [])
        .filter((p) => p.level === PROBLEM_LEVEL.ERROR || p.code === 'position_unknown')
        .map((p) => p.message);
      if (row.status === S.PLANNING) why = 'the plan did not arrive in time';
      else if (row.status !== S.CONFIRMED) why = 'nobody confirmed it in time';
      else why = errors.length ? errors.join('; ') : 'it could not be launched in time';
    }
    await missionScheduleModel.update(row.id, { status: S.MISSED, errorMessage: why }, { status: row.status });
    await tell(null, `${label(row)} was not launched: ${why}`);
  }

  // The hour is near: ask the operator, or confirm it by itself when `autoLaunch` may.
  static async _notice(row) {
    const { problems } = await inspect(row.planId);
    const reason = needsPerson(row, problems);
    const status = reason ? S.AWAITING_CONFIRMATION : S.CONFIRMED;
    await missionScheduleModel.update(row.id, { status, reason, problems }, { status: row.status });
    const errors = errorsOf(problems).map((p) => p.message);
    const trouble = errors.length ? `. It could not take off right now: ${errors.join('; ')}` : '';
    const what = reason ? `is waiting for confirmation. ${reason}` : 'will take off on its own';
    await tell(
      null,
      `${label(row)}, ${row.scheduledAt.toISOString()}: ${what}${trouble}`,
      reason || trouble ? 'warning' : 'info'
    );
  }

  // A confirmed row whose hour has come. A preflight error is tried again on the next tick, until it is too late.
  static async _fly(row) {
    const checked = await inspect(row.planId);
    // Confirmed ahead of time, nobody is looking now: a device that has said nothing (the server has just started) may
    // be anywhere, even in the air. It is waited for, like an error.
    const ahead = row.confirmedAt != null && row.confirmedAt < row.scheduledAt;
    const silent = ahead && checked.problems.some((p) => p.code === 'position_unknown');
    if (checked.failed || silent || errorsOf(checked.problems).length) {
      if (JSON.stringify(row.problems) !== JSON.stringify(checked.problems)) {
        await missionScheduleModel.update(row.id, { problems: checked.problems }, { status: row.status });
      }
      return;
    }
    // Not confirmed by a person (`confirmedAt`): everything `autoLaunch` asks has to hold NOW.
    const reason = row.confirmedAt ? null : needsPerson(row, checked.problems);
    if (reason) {
      const values = { status: S.AWAITING_CONFIRMATION, reason, problems: checked.problems };
      await missionScheduleModel.update(row.id, values, { status: row.status });
      await tell(null, `${label(row)} will not take off on its own: ${reason}`);
      return;
    }
    await this._takeOff(row, checked);
  }

  /** IT TAKES OFF. The row is taken (`launching`) before anything is created: it is launched once. */
  static async _takeOff(row, checked, { replaceLoaded = false, allowLowBattery = false } = {}) {
    const values = { status: S.LAUNCHING, problems: checked.problems, reason: null };
    if (!(await missionScheduleModel.update(row.id, values, { status: row.status }))) return;
    let launched;
    try {
      launched = await missionModel.launchChecked(checked, {
        trigger: row.trigger,
        name: row.name,
        replaceLoaded,
        allowLowBattery,
      });
    } catch (err) {
      const failed = { status: S.ERROR, errorMessage: err.message, missionId: err.missionId ?? null };
      await missionScheduleModel.update(row.id, failed, { status: S.LAUNCHING });
      await tell(err.missionId ?? null, `${label(row)} failed to launch: ${err.message}`, 'error');
      throw err;
    }
    const { missionId } = launched;
    await missionScheduleModel.update(row.id, { status: S.LAUNCHED, missionId }, { status: S.LAUNCHING });
    if (row.trigger === SCHEDULE_TRIGGER.AUTOMATIC) announceTakeoff(missionId, checked.plan.missionData);
    else await tell(missionId, `${label(row)} launched as mission ${missionId}`, 'info');
  }

  // ─── Replan (the planning itself runs outside the queue) ─────────────────

  static async _startReplan(row, now) {
    const lead = SCHEDULE_NOTICE_MS + (await requestPlanningModel.planningTimeoutMs(row.requestId));
    // Asked for long before its time, the scheduled one still comes.
    const due = row.scheduledAt && now.getTime() >= row.scheduledAt.getTime() - lead;
    const updated = await missionScheduleModel.update(
      row.id,
      { status: S.PLANNING, confirmedAt: null, reason: null, ...(due && { replannedAt: now }) },
      { status: row.status }
    );
    if (!updated) return row;
    const token = ++_lastReplan;
    _replans.set(row.id, token);
    this._replan(updated, token).catch((err) =>
      logger.error(`replan of schedule ${row.id}: ${err.message}`, err.stack)
    );
    return updated;
  }

  static async _replan({ id, requestId }, token) {
    let missionData;
    let warnings;
    let failure = null;
    try {
      ({ plan: missionData, warnings } = await requestPlanningModel.replan(requestId));
      await missionPlanModel.assertFlyable(missionData);
    } catch (err) {
      failure = err.message;
    }
    await oneAtATime(async () => {
      if (_replans.get(id) !== token) return;
      _replans.delete(id);
      const row = await missionScheduleModel.get(id);
      if (row?.status !== S.PLANNING) return;

      if (failure) {
        const reason = `Could not replan (${failure}). Confirming flies the PREVIOUS plan`;
        const values = { status: S.AWAITING_CONFIRMATION, replanFailed: true, reason };
        await missionScheduleModel.update(id, values, { status: S.PLANNING });
        await tell(null, `${label(row)}: ${reason}`);
        return;
      }
      const plan = await missionPlanModel.create(missionData, { source: 'automatic', requestId, warnings });
      const planId = plan.id;
      // With a date it goes through the notice again: what gets confirmed is this plan.
      const values = row.scheduledAt
        ? { status: S.SCHEDULED, reason: null }
        : { status: S.AWAITING_CONFIRMATION, reason: 'Plan replanned' };
      await missionScheduleModel.update(
        id,
        { ...values, planId, replanFailed: false, problems: plannerProblems(plan) },
        { status: S.PLANNING }
      );
      await missionPlanModel.broadcast(missionData, { planId, name: row.name });
      announcePlannerWarnings(plan, row.name);
    });
  }

  // ─── What the operator does ──────────────────────────────────────────────

  /** IT TAKES OFF NOW: a stored plan, after its preflight. */
  static launchNow(planId, { name, replaceLoaded = false, allowLowBattery = false } = {}) {
    return oneAtATime(async () => {
      const checked = await missionModel.checkPlan(planId, { replaceLoaded, allowLowBattery });
      return await missionModel.launchChecked(checked, { trigger: 'manual', name, replaceLoaded, allowLowBattery });
    });
  }

  /**
   * A stored plan for a date: nothing is launched.
   * @param {object} values what parseSchedule gave (with `scheduledAt`)
   */
  static schedulePlan(planId, values, { name } = {}) {
    return oneAtATime(async () => {
      const plan = await missionPlanModel.get(planId);
      if (!plan) throw new PlanNotFoundError(planId);
      await missionPlanModel.assertFlyable(plan.missionData);
      if (values.replan && plan.requestId == null) {
        const message = `Plan ${planId} does not come from a request: it cannot be replanned`;
        throw new ScheduleError(400, 'INVALID_SCHEDULE', message);
      }
      return await missionScheduleModel.create({
        ...values,
        name: name || plan.name || `plan_${planId}`,
        planId: plan.id,
        requestId: plan.requestId,
        problems: plannerProblems(plan),
        trigger: SCHEDULE_TRIGGER.SCHEDULED,
        status: S.SCHEDULED,
      });
    });
  }

  static async _get(id) {
    const row = await missionScheduleModel.get(id);
    if (!row) throw new ScheduleError(404, 'NOT_FOUND', `Schedule ${id} does not exist`);
    return row;
  }

  /** The row, only while it can still be changed. One past its time is closed here: the clock ticks late. */
  static async _getOpen(id, now) {
    const row = await this._get(id);
    if (!SCHEDULE_OPEN_STATUS.includes(row.status)) throw wrongState(row);
    const end = row.scheduledAt ? lastMoment(row) : row.expiresAt?.getTime();
    if (end != null && now.getTime() > end) {
      await this._miss(row);
      throw new ScheduleError(409, 'WRONG_STATE', `Schedule ${id} has expired`);
    }
    return row;
  }

  /**
   * The operator's yes, to ONE plan. With a date it never moves the takeoff forward: the clock launches it. An
   * approval (no date) takes off now, if the preflight lets it.
   * @param {number} id
   * @param {{ planId?: number, replaceLoaded?: boolean, allowLowBattery?: boolean, now?: Date }} [options]
   *   `planId`: the plan the operator was looking at; `replaceLoaded` / `allowLowBattery`: operator overrides
   *   for an approval that takes off now (ignored for a future scheduled takeoff)
   * @returns {Promise<object>} the row
   * @throws {ScheduleError|PreflightError} a refused preflight leaves the row waiting
   */
  static confirm(id, { planId, replaceLoaded = false, allowLowBattery = false, now = new Date() } = {}) {
    return oneAtATime(async () => {
      const row = await this._get(id);
      if (planId != null && Number(planId) !== row.planId) {
        throw new ScheduleError(409, 'PLAN_CHANGED', `Schedule ${id} no longer has plan ${planId}: review it`);
      }
      await this._getOpen(id, now);
      if (![S.SCHEDULED, S.AWAITING_CONFIRMATION].includes(row.status) || row.planId == null) throw wrongState(row);

      if (row.scheduledAt) {
        const values = { status: S.CONFIRMED, confirmedAt: now, reason: null };
        return await missionScheduleModel.update(id, values, { status: row.status });
      }
      const checked = await missionModel.checkPlan(row.planId, { replaceLoaded, allowLowBattery });
      if (errorsOf(checked.problems).length) {
        await missionScheduleModel.update(id, { problems: checked.problems }, { status: row.status });
        throw new PreflightError(checked.problems);
      }
      await missionScheduleModel.update(id, { confirmedAt: now }, { status: row.status });
      await this._takeOff(row, checked, { replaceLoaded, allowLowBattery });
      return await missionScheduleModel.get(id);
    });
  }

  static cancel(id, { now = new Date() } = {}) {
    return oneAtATime(async () => {
      const row = await this._getOpen(id, now);
      _replans.delete(row.id);
      const values = { status: S.CANCELLED, errorMessage: CANCEL_REASON };
      return await missionScheduleModel.update(row.id, values, { status: row.status });
    });
  }

  /** A new whole wait for an approval. */
  static extend(id, { now = new Date() } = {}) {
    return oneAtATime(async () => {
      const row = await this._getOpen(id, now);
      if (row.scheduledAt || !row.expiresAt) throw wrongState(row);
      return await missionScheduleModel.update(row.id, { expiresAt: approvalDeadline(now) }, { status: row.status });
    });
  }

  static replan(id, { now = new Date() } = {}) {
    return oneAtATime(async () => {
      const row = await this._getOpen(id, now);
      if (row.status === S.PLANNING || row.planId == null) throw wrongState(row);
      if (row.requestId == null) {
        throw new ScheduleError(409, 'NO_REQUEST', `Schedule ${id} does not come from a request`);
      }
      return await this._startReplan(row, now);
    });
  }

  /**
   * Changes a row, which drops its confirmation.
   * @param {object} body `{ name?, scheduledAt?, toleranceS?, autoLaunch?, replan?, planId? }`
   */
  static patch(id, body, { now = new Date() } = {}) {
    return oneAtATime(async () => {
      const values = parseSchedule(body, { now, patch: true });
      const row = await this._getOpen(id, now);
      if (Object.hasOwn(body, 'name')) {
        if (typeof body.name !== 'string' || !body.name.trim()) {
          throw new ScheduleError(400, 'INVALID_SCHEDULE', "'name' must be a string");
        }
        values.name = body.name.trim();
      }
      let plan = null;
      if (Object.hasOwn(body, 'planId')) {
        plan = Number.isInteger(body.planId) ? await missionPlanModel.get(body.planId) : null;
        if (!plan) throw new PlanNotFoundError(body.planId);
        await missionPlanModel.assertFlyable(plan.missionData);
      }
      const newPlan = plan != null && plan.id !== row.planId;
      const planRequest = newPlan ? plan.requestId : row.requestId;
      if (values.replan && planRequest == null) {
        throw new ScheduleError(400, 'INVALID_SCHEDULE', 'The plan does not come from a request: it cannot be replanned');
      }
      const newDate = values.scheduledAt != null && values.scheduledAt.getTime() !== row.scheduledAt?.getTime();
      const planId = plan?.id ?? row.planId;
      const scheduledAt = values.scheduledAt ?? row.scheduledAt;
      // A first plan still on its way is waited for; a replan on its way is dropped, and done again in its time.
      const dropped = _replans.delete(row.id);
      let status = scheduledAt ? S.SCHEDULED : S.AWAITING_CONFIRMATION;
      if (planId == null) status = S.PLANNING;
      // Only a new plan or a new date forget that the replan failed: otherwise it still takes a person.
      const forget = newPlan || newDate;
      // What the last preflight said is old; what the planner said of the plan it keeps is not.
      const problems = plannerProblems(plan ?? (planId != null ? await missionPlanModel.get(planId) : null));

      return await missionScheduleModel.update(
        row.id,
        {
          ...values,
          status,
          planId,
          ...(newPlan && plan.requestId != null && { requestId: plan.requestId }),
          ...(newPlan && plan.requestId == null && { replan: false }),
          ...(forget && { replanFailed: false, reason: null }),
          ...(!forget && !row.replanFailed && { reason: null }),
          ...((newDate || dropped) && { replannedAt: null }),
          ...(scheduledAt && { expiresAt: null }),
          confirmedAt: null,
          problems,
        },
        { status: row.status }
      );
    });
  }
}
