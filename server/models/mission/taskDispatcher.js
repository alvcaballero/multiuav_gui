import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import {
  MISSION_STATUS,
  TASK_STATUS,
  TASK_ACTIVE_STATUS,
  TASK_TERMINAL_STATUS,
  TASK_FAILED_STATUS,
} from '../../config/status.js';
import { MISSION_LINK_LOSS_TIMEOUT_MS } from '../../config/config.js';
import { missionModel } from './mission.js';
import { missionSMModel } from './missionSM.js';
import { readyTasks, descendants } from './taskGraph.js';
import { positionsModel } from '../positions/positions.js';

// A dependency is satisfied once the task reached its last waypoint.
const DEPENDENCY_DONE = [TASK_STATUS.COMPLETED, TASK_STATUS.END];

// Per-mission job queue. Every read-decide-dispatch runs alone for its mission, so
// two events arriving together (two parents completing at once) can't both see the
// child as pending and dispatch it twice.
const _queues = new Map();

// Events about a DEVICE (not a task) that immediately contain the task it flies.
// `connection_lost` is handled separately: long-range / BVLOS missions routinely lose radio link
// temporarily and reconnect when re-entering range, so running tasks stay alive unless
// `MISSION_LINK_LOSS_TIMEOUT_MS > 0` expires without `connection_restored`.
const IMMEDIATE_CONTAIN_EVENTS = ['battery_low'];

// Pending link-loss containment timers keyed by deviceId (only used when linkLossTimeoutMs > 0).
const _linkLossTimers = new Map();

// Tasks the dispatcher itself closed because of such an event. Their dependents are BLOCKED (left in `init`
// with the reason) instead of skipped: a person may still decide what to do with the mission. In memory on
// purpose: a restart fails every alive mission anyway (failInterruptedMissions).
const _contained = new Set();

// Devices with a ready task held for its `minBattery` (a second flight, waiting for the battery change):
// deviceId -> missions to look at again when that device reports. In memory, like `_contained`.
const _batteryWaits = new Map();
const BATTERY_WAIT_PREFIX = 'Esperando batería';

const toGraph = (tasks) => tasks.map((t) => ({ task_id: t.taskKey, depends_on: t.dependsOn ?? [], device: t.deviceId }));

export class taskDispatcher {
  static linkLossTimeoutMs = MISSION_LINK_LOSS_TIMEOUT_MS;

  /** Call once at server startup (see server.js). */
  static init() {
    eventBus.onSafe(EVENTS.TASK_UPDATED, (task) => this._onTaskUpdated(task));
    eventBus.onSafe(EVENTS.TASK_DEVICE_RELEASED, ({ deviceId }) => this._onDeviceReleased(deviceId));
    eventBus.onSafe(EVENTS.EVENT_CREATED, (event) => this._onDeviceEvent(event));
    eventBus.onSafe(EVENTS.POSITION_UPDATED, (positions) => this._onPositions(positions));
  }

  static _clearLinkLossTimer(deviceId) {
    const timer = _linkLossTimers.get(deviceId);
    if (timer) {
      clearTimeout(timer);
      _linkLossTimers.delete(deviceId);
    }
  }

  static _containDeviceTask(deviceId, event) {
    const reason = event.attributes?.message ?? event.type;
    const message = `Tarea detenida por ${event.type}: ${reason}`;
    const taskId = missionSMModel.holdDeviceTask({ deviceId, message });
    // Marked right after `holdDeviceTask` and before any await: the task's ERROR (TASK_UPDATED) comes later.
    if (taskId != null) {
      _contained.add(taskId);
      logger.warn(`Dispatcher: ${message} (task id=${taskId}, device ${deviceId})`);
    }
  }

  // A device with a task held for its battery reported again (a new battery, or charging): look again.
  static async _onPositions(positions) {
    for (const position of positions ?? []) {
      const missionIds = _batteryWaits.get(position?.deviceId);
      if (!missionIds) continue;
      _batteryWaits.delete(position.deviceId); // re-added by _dispatch while still short
      await Promise.all([...missionIds].map((id) => this.dispatchReady(id)));
    }
  }

  /**
   * The battery a ready task still lacks, or null when it may go: no `minBattery`, or the device has at least that
   * much. No reading is not a reason to hold (same fail-open rule as the launch check, `batteryProblems`).
   */
  static _batteryShort(task) {
    if (task.minBattery == null) return null;
    const reading = positionsModel.getByDeviceId(task.deviceId)?.attributes?.batteryLevel;
    const level = reading == null ? NaN : Number(reading);
    if (!Number.isFinite(level) || level >= task.minBattery) return null;
    return { level, needed: task.minBattery };
  }

  /**
   * Contain and tell, never re-plan:
   * - `battery_low`: closes the task in flight as ERROR immediately and blocks its dependents.
   * - `connection_lost`: keeps the running task alive by default (`linkLossTimeoutMs === 0`) so
   *   long-range missions reconnect seamlessly on `connection_restored`; when `linkLossTimeoutMs > 0`,
   *   contains after that grace period unless `connection_restored` cancels the timer first.
   */
  static _onDeviceEvent(event) {
    if (event?.deviceId == null) return;
    if (IMMEDIATE_CONTAIN_EVENTS.includes(event.type)) {
      this._containDeviceTask(event.deviceId, event);
      return;
    }
    if (event.type === 'connection_restored') {
      this._clearLinkLossTimer(event.deviceId);
      return;
    }
    if (event.type === 'connection_lost') {
      this._clearLinkLossTimer(event.deviceId);
      if (!(this.linkLossTimeoutMs > 0)) {
        if (missionSMModel.deviceHasActorInFlight(event.deviceId)) {
          logger.info(`Dispatcher: link lost for device ${event.deviceId} mid-mission; keeping task alive for reconnect`);
        }
        return;
      }
      const timer = setTimeout(() => {
        _linkLossTimers.delete(event.deviceId);
        this._containDeviceTask(event.deviceId, event);
      }, this.linkLossTimeoutMs).unref();
      _linkLossTimers.set(event.deviceId, timer);
    }
  }

  /**
   * Dispatches every task of a RUNNING mission whose dependencies are done and whose
   * device is free. Safe to call any number of times. Resolves to the dispatched taskKeys.
   */
  static dispatchReady(missionId) {
    return this._serialize(missionId, () => this._dispatch(missionId));
  }

  static async _onTaskUpdated(task) {
    if (!TASK_TERMINAL_STATUS.includes(task.status) || task.taskKey == null) return;
    if (TASK_FAILED_STATUS.includes(task.status)) {
      const contained = _contained.delete(task.id);
      await this._serialize(task.missionId, () =>
        contained ? this._blockDependents(task) : this._skipDependents(task.missionId, task.taskKey)
      );
    }
    await this.dispatchReady(task.missionId);
    // A task run without a state machine (manual-flow roots) frees its device here:
    // no TASK_DEVICE_RELEASED will come for it.
    if (task.deviceId != null && !missionSMModel.deviceHasActorInFlight(task.deviceId)) {
      await this._onDeviceReleased(task.deviceId);
    }
  }

  // A device freed by one mission may be what another task (of any mission) waits for.
  static async _onDeviceReleased(deviceId) {
    this._clearLinkLossTimer(deviceId);
    const waiting = await missionModel.getTasks({ deviceId, status: TASK_STATUS.INIT });
    const missionIds = [...new Set(waiting.map((t) => t.missionId))];
    await Promise.all(missionIds.map((id) => this.dispatchReady(id)));
  }

  static async _dispatch(missionId) {
    const mission = await missionModel.getMissionValue(missionId);
    // The gate: manual missions only start flowing once commanded (RUNNING).
    if (mission?.status !== MISSION_STATUS.RUNNING) return [];

    const tasks = await missionModel.getTasks({ missionId });
    const byKey = new Map(tasks.map((t) => [t.taskKey, t]));
    const pending = new Set(
      tasks.filter((t) => t.status === TASK_STATUS.INIT && !missionSMModel.hasActor(t.id)).map((t) => t.taskKey)
    );
    const done = new Set(tasks.filter((t) => DEPENDENCY_DONE.includes(t.status)).map((t) => t.taskKey));

    const dispatched = [];
    for (const node of readyTasks(toGraph(tasks), { pending, done })) {
      const task = byKey.get(node.task_id);
      if (await this._deviceBusy(task.deviceId, task.id)) {
        logger.debug(`Dispatcher: task ${task.taskKey} of mission ${missionId} ready, waiting for device ${task.deviceId}`);
        continue;
      }
      // Opt-in battery wait (`wait_for.battery` / legacy `min_battery` stored in `MissionTask.minBattery`):
      // only tasks that explicitly declare it hold in "Esperando batería" (e.g. a later flight after a battery
      // swap). Normal tasks (`minBattery == null`) never wait silently — they dispatch and fail explicitly at
      // the safety gate if battery is insufficient. An operator's `allowLowBattery` override skips this wait
      // on root tasks only (dependent tasks are always checked when their turn arrives).
      const isRoot = !Array.isArray(task.dependsOn) || task.dependsOn.length === 0;
      const short = mission.allowLowBattery && isRoot ? null : this._batteryShort(task);
      if (short) {
        if (!_batteryWaits.has(task.deviceId)) _batteryWaits.set(task.deviceId, new Set());
        _batteryWaits.get(task.deviceId).add(missionId);
        const message = `${BATTERY_WAIT_PREFIX}: necesita ${short.needed}% para despegar (cambiar la batería)`;
        if (task.errorMessage !== message) await missionModel.editTask({ id: task.id, errorMessage: message });
        logger.debug(`Dispatcher: task ${task.taskKey} of mission ${missionId} waits for battery (${short.level}% < ${short.needed}%)`);
        continue;
      }
      if (task.errorMessage?.startsWith(BATTERY_WAIT_PREFIX)) await missionModel.editTask({ id: task.id, errorMessage: '' });
      missionSMModel.createActorMission(task.deviceId, missionId, task.id);
      dispatched.push(task.taskKey);
      logger.info(`Dispatcher: dispatched task ${task.taskKey} (id=${task.id}) of mission ${missionId}`);
    }
    return dispatched;
  }

  // Reaching the last waypoint satisfies dependents but doesn't free the device: it
  // may still run its end-of-mission action (RTL/land) until its state machine ends.
  static async _deviceBusy(deviceId, taskId) {
    if (missionSMModel.deviceHasActorInFlight(deviceId)) return true;
    const active = await missionModel.getTasks({ deviceId, status: TASK_ACTIVE_STATUS });
    return active.some((t) => t.id !== taskId);
  }

  static async _skipDependents(missionId, taskKey) {
    const tasks = await missionModel.getTasks({ missionId });
    const downstream = new Set(descendants(toGraph(tasks), taskKey));
    for (const task of tasks) {
      if (!downstream.has(task.taskKey) || task.status !== TASK_STATUS.INIT) continue;
      await missionModel.editTask({
        id: task.id,
        status: TASK_STATUS.SKIPPED,
        errorMessage: `No se ejecutó: la tarea ${taskKey} de la que depende no se completó`,
      });
    }
  }

  // Same set `_skipDependents` would skip, but they stay in `init`: a task whose dependency is not done is never
  // dispatched, so nothing more is needed to hold them. The reason is written on each one. Cancelling the mission
  // (or a restart) still closes them as skipped.
  static async _blockDependents({ missionId, taskKey, errorMessage }) {
    const tasks = await missionModel.getTasks({ missionId });
    const downstream = new Set(descendants(toGraph(tasks), taskKey));
    for (const task of tasks) {
      if (!downstream.has(task.taskKey) || task.status !== TASK_STATUS.INIT) continue;
      await missionModel.editTask({
        id: task.id,
        errorMessage: `Bloqueada: la tarea ${taskKey} de la que depende se detuvo (${errorMessage ?? 'sin motivo'})`,
      });
    }
  }

  /** Runs `job` with nothing being dispatched for that mission: for whoever closes it under the dispatcher's feet. */
  static exclusive(missionId, job) {
    return this._serialize(missionId, job);
  }

  static _serialize(missionId, job) {
    const previous = _queues.get(missionId) ?? Promise.resolve();
    const run = previous.then(job);
    const settled = run.catch((err) => logger.error(`Dispatcher: mission ${missionId} job failed: ${err.message}`));
    _queues.set(missionId, settled);
    settled.then(() => {
      if (_queues.get(missionId) === settled) _queues.delete(missionId);
    });
    return run;
  }
}
