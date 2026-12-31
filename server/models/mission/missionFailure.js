// What a mission does when one of its tasks fails in flight: its `on_failure` (ON_FAILURE), which a task may override.
//
// One MissionDecision row per failed task. Nothing here overrides a safety order (missionControl.sendHome), and
// nothing here makes a vehicle take off: `reassign` only prepares a proposal that waits for a person (missionRelief).
// A pending decision does not keep the mission open: every answer still works on a closed one.
import sequelize from '../../common/sequelize.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import { FAILURE_ASK_TIMEOUT_MS } from '../../config/config.js';
import { MISSION_STATUS, CONTROL_STATE, ON_FAILURE, DEFAULT_ON_FAILURE } from '../../config/status.js';
import { eventsController } from '../../controllers/events.js';
import { missionModel } from './mission.js';
import { missionControl } from './missionControl.js';
import { missionRelief } from './missionRelief.js';
import { normalizeMission } from './taskGraph.js';

export const DECISION_STATUS = Object.freeze({ PENDING: 'pending', RESOLVED: 'resolved' });
export const RESOLVED_BY = Object.freeze({
  OPERATOR: 'operator',
  TIMEOUT: 'timeout',
  POLICY: 'policy',
  RESTART: 'restart',
});
export const DECISION_CHOICES = Object.freeze([ON_FAILURE.CONTINUE, ON_FAILURE.ABORT_ALL, ON_FAILURE.REASSIGN]);

export class MissionDecisionError extends Error {
  constructor(message, status = 409, code = 'WRONG_STATE') {
    super(message);
    this.name = 'MissionDecisionError';
    this.status = status;
    this.code = code;
  }
}

const table = () => sequelize.models.MissionDecision;
const plain = (row) => row.get({ plain: true });

export class missionFailure {
  static askTimeoutMs = FAILURE_ASK_TIMEOUT_MS;
  static _timers = new Map(); // decisionId -> timeout of an `ask`

  static _publish(row) {
    eventBus.emitSafe(EVENTS.MISSION_DECISION, plain(row));
  }

  static async getByTask(taskId) {
    return await table().findOne({ where: { taskId } });
  }

  /** @returns {Promise<object[]>} newest first */
  static async list({ missionId, status } = {}) {
    const where = {};
    if (missionId != null) where.missionId = missionId;
    if (status != null) where.status = status;
    return await table().findAll({ where, order: [['id', 'DESC']] });
  }

  static async get(id) {
    const row = await table().findByPk(id);
    if (!row) throw new MissionDecisionError(`Decision ${id} does not exist`, 404, 'NOT_FOUND');
    return row;
  }

  static async _policyOf(task) {
    try {
      const plan = await missionModel.getPlanOfMission(task.missionId);
      const mission = normalizeMission(plan?.missionData);
      const def = mission.tasks.find((t) => t.task_id === task.taskKey);
      return def?.on_failure ?? mission.on_failure ?? DEFAULT_ON_FAILURE;
    } catch (err) {
      logger.warn(`on_failure of task ${task.id}: its plan cannot be read: ${err.message}`);
      return DEFAULT_ON_FAILURE;
    }
  }

  /**
   * A task just closed as ERROR (missionModel.editTask, before anything is told about it). Never call anything from
   * here that waits for the dispatcher's queue.
   * @param {object} task the MissionTask row
   * @param {{ wasAborting: boolean }} before what the operator had ordered on it
   */
  static async onTaskFailed(task, { wasAborting }) {
    if (wasAborting || task.deviceId == null) return;
    const mission = await missionModel.getMissionValue(task.missionId);
    // Not running: loaded and never commanded, interrupted by a restart, or already closed.
    if (mission?.status !== MISSION_STATUS.RUNNING || mission.controlState === CONTROL_STATE.ABORTING) return;
    if (await this.getByTask(task.id)) return;

    const policy = await this._policyOf(task);
    const waits = policy === ON_FAILURE.ASK || policy === ON_FAILURE.REASSIGN;
    const now = new Date();
    const row = await table().create({
      missionId: task.missionId,
      taskId: task.id,
      deviceId: task.deviceId,
      policy,
      reason: task.errorMessage ?? null,
      createdAt: now,
      expiresAt: policy === ON_FAILURE.ASK ? new Date(now.getTime() + this.askTimeoutMs) : null,
      ...(!waits && { status: DECISION_STATUS.RESOLVED, choice: policy, resolvedBy: RESOLVED_BY.POLICY, resolvedAt: now }),
    });
    this._publish(row);
    logger.info(`Task ${task.id} of mission ${task.missionId} failed: on_failure=${policy}`);

    if (policy === ON_FAILURE.CONTINUE) return;
    this._tell(row, task);
    if (policy === ON_FAILURE.ASK) {
      const timer = setTimeout(() => {
        this._resolve(row.id, ON_FAILURE.CONTINUE, RESOLVED_BY.TIMEOUT).catch((err) =>
          logger.error(`Decision ${row.id} timeout: ${err.message}`)
        );
      }, this.askTimeoutMs);
      this._timers.set(row.id, timer.unref());
    } else if (policy === ON_FAILURE.ABORT_ALL) {
      // Said before the task's ERROR is published, so the dispatcher launches nothing in between.
      await missionModel.editMission({ id: task.missionId, controlState: CONTROL_STATE.ABORTING });
      setImmediate(() => {
        missionControl
          .abortMission(task.missionId)
          .catch((err) => logger.warn(`on_failure abort of mission ${task.missionId}: ${err.message}`));
      });
    } else {
      setImmediate(() => {
        missionRelief
          .propose(task.id)
          .catch((err) => logger.warn(`on_failure relief proposal of task ${task.id}: ${err.message}`));
      });
    }
  }

  /**
   * A vehicle stopped by an obstacle that no manoeuvre solved (obstacleAssist). It hovers and its task is still open:
   * only `abort_all` acts. For the other policies a person decides; once that task is aborted it can be relieved.
   */
  static async onBlocked({ taskId, missionId }) {
    const task = await missionModel.getTask(taskId);
    if (!task || (await this._policyOf(task)) !== ON_FAILURE.ABORT_ALL) return;
    logger.warn(`Task ${taskId} of mission ${missionId} is blocked: on_failure=abort_all`);
    await missionControl.abortMission(missionId);
  }

  static _tell(row, task) {
    const what = {
      [ON_FAILURE.ASK]: `choose continue, abort_all or reassign (continue in ${Math.round(this.askTimeoutMs / 1000)} s)`,
      [ON_FAILURE.ABORT_ALL]: 'aborting the whole mission',
      [ON_FAILURE.REASSIGN]: 'a relief is being prepared and waits for your approval',
    }[row.policy];
    eventsController.addEvent({
      type: 'warning',
      deviceId: task.deviceId,
      missionId: task.missionId,
      attributes: {
        action: 'MissionFailure',
        decisionId: row.id,
        taskId: task.id,
        taskKey: task.taskKey,
        policy: row.policy,
        status: row.status,
        message: `Task ${task.taskKey} failed: ${what}`,
      },
    });
  }

  /** The one way out of `pending`: the first one wins. @returns {Promise<boolean>} */
  static async _resolve(id, choice, resolvedBy) {
    const [changed] = await table().update(
      { status: DECISION_STATUS.RESOLVED, choice, resolvedBy, resolvedAt: new Date() },
      { where: { id, status: DECISION_STATUS.PENDING } }
    );
    if (!changed) return false;
    clearTimeout(this._timers.get(id));
    this._timers.delete(id);
    this._publish(await table().findByPk(id));
    return true;
  }

  /**
   * The operator's answer. `reassign` only prepares the proposal: launching it is another call.
   * @returns {Promise<{ decision: object, abort?: ?object, proposal?: ?object, error?: string }>}
   */
  static async answer(id, choice) {
    if (!DECISION_CHOICES.includes(choice)) {
      throw new MissionDecisionError(`choice must be one of ${DECISION_CHOICES.join(', ')}`, 400, 'BAD_REQUEST');
    }
    const row = await this.get(id);
    if (!(await this._resolve(row.id, choice, RESOLVED_BY.OPERATOR))) {
      throw new MissionDecisionError(`Decision ${row.id} is already resolved`, 409, 'ALREADY_RESOLVED');
    }
    const extra = {};
    if (choice === ON_FAILURE.ABORT_ALL) {
      // A mission already closed with nothing in the air has nothing to abort: the answer still stands.
      try {
        extra.abort = await missionControl.abortMission(row.missionId);
      } catch (err) {
        if (err.status !== 409) throw err;
        Object.assign(extra, { abort: null, error: err.message });
      }
    } else if (choice === ON_FAILURE.REASSIGN) {
      try {
        extra.proposal = await missionRelief.propose(row.taskId);
      } catch (err) {
        if (!err.status) throw err;
        Object.assign(extra, { proposal: null, error: err.message });
      }
    }
    return { decision: plain(await this.get(row.id)), ...extra };
  }

  /** The operator aborted or cancelled the mission: nothing is left to ask. */
  static async closePending(missionId, choice) {
    for (const row of await this.list({ missionId, status: DECISION_STATUS.PENDING })) {
      await this._resolve(row.id, choice, RESOLVED_BY.OPERATOR);
    }
  }

  /** At startup: no question survives a restart, its mission is over. A stored proposal stays launchable by a person. */
  static async failInterrupted() {
    await table().update(
      {
        status: DECISION_STATUS.RESOLVED,
        choice: ON_FAILURE.CONTINUE,
        resolvedBy: RESOLVED_BY.RESTART,
        resolvedAt: new Date(),
      },
      { where: { status: DECISION_STATUS.PENDING } }
    );
  }
}
