import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import {
  MISSION_STATUS,
  TASK_STATUS,
  TASK_ACTIVE_STATUS,
  TASK_TERMINAL_STATUS,
  TASK_FAILED_STATUS,
  TAKEOFF_WAIT,
  DEVICE_STATUS,
} from '../../config/status.js';
import { MISSION_LINK_LOSS_TIMEOUT_MS, TAKEOFF_COUNTDOWN_MS, TAKEOFF_STABLE_MS } from '../../config/config.js';
import sequelize from '../../common/sequelize.js';
import { eventsController } from '../../controllers/events.js';
import { missionModel } from './mission.js';
import { missionSMModel } from './missionSM.js';
import { missionControl } from './missionControl.js';
import { readyTasks, descendants } from './taskGraph.js';
import { positionsModel } from '../positions/positions.js';
import { categoryModel } from '../category.js';
import { flightHoldReason } from '../vehicleStates.js';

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

// Ready tasks held before takeoff for their `minBattery` (a second flight, after the battery change):
// taskId -> { missionId, deviceId, stableSince }. What the operator sees (waitState, takeoffAt) is in the row; this
// only says whom to look at again. In memory, like `_contained`: a restart fails every alive mission anyway.
const _waits = new Map();
let _waitTimer = null;

/** A takeoff action refused: the task is not in a state for it, or the device is not fit to fly. */
export class TakeoffError extends Error {
  constructor(message, status = 409) {
    super(message);
    this.name = 'TakeoffError';
    this.status = status;
    this.code = status === 404 ? 'NOT_FOUND' : 'TAKEOFF_REFUSED';
  }
}

const toGraph = (tasks) => tasks.map((t) => ({ task_id: t.taskKey, depends_on: t.dependsOn ?? [], device: t.deviceId }));

export class taskDispatcher {
  static linkLossTimeoutMs = MISSION_LINK_LOSS_TIMEOUT_MS;
  static countdownMs = TAKEOFF_COUNTDOWN_MS;
  static stableMs = TAKEOFF_STABLE_MS;
  static waitTickMs = 500;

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
    const message = `Task stopped by ${event.type}: ${reason}`;
    const hovering = missionControl.isHovering(deviceId); // before the task closes and forgets it was paused
    const taskId = missionSMModel.holdDeviceTask({ deviceId, message });
    // Marked right after `holdDeviceTask` and before any await: the task's ERROR (TASK_UPDATED) comes later.
    if (taskId != null) {
      _contained.add(taskId);
      logger.warn(`Dispatcher: ${message} (task id=${taskId}, device ${deviceId})`);
      // A flying one goes on with its route; a hovering one would stay up until empty. Without a link nothing helps.
      if (hovering && event.type === 'battery_low' && missionSMModel.isHolding(taskId)) {
        missionControl.sendHome(taskId).catch((err) => logger.error(`Dispatcher: return of task ${taskId}: ${err.message}`));
      }
    }
  }

  // A device with a held task reported again (a new battery, or charging): look again without waiting for the tick.
  static async _onPositions(positions) {
    if (_waits.size === 0) return;
    const reported = new Set((positions ?? []).map((p) => p?.deviceId));
    await this._lookAgain((wait) => reported.has(wait.deviceId));
  }

  static async _lookAgain(matches = () => true) {
    const missionIds = new Set([..._waits.values()].filter(matches).map((wait) => wait.missionId));
    await Promise.all([...missionIds].map((id) => this.dispatchReady(id)));
  }

  // Runs only while something is held: the countdown, the stability time and a device that went silent have no event.
  static _watchWaits() {
    if (_waits.size === 0) {
      clearInterval(_waitTimer);
      _waitTimer = null;
    } else {
      _waitTimer ??= setInterval(() => {
        this._lookAgain().catch((err) => logger.error(`Dispatcher: takeoff tick: ${err.message}`));
      }, this.waitTickMs).unref();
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

  /** Why the device of a held task may not take off now, or null when it may. */
  static async _takeoffProblem(task) {
    const device = await sequelize.models.Device.findByPk(task.deviceId);
    const name = device?.name ?? `device ${task.deviceId}`;
    const notReady = (why) => ({ waitState: TAKEOFF_WAIT.DEVICE, message: `Waiting for the device: ${name} ${why}` });
    if (!device || device.status === DEVICE_STATUS.OFFLINE) return notReady('is offline');
    const attributes = positionsModel.getByDeviceId(task.deviceId)?.attributes;
    const flying = flightHoldReason(attributes);
    if (flying) return notReady(`is armed or in the air (${flying})`);
    const short = this._batteryShort(task);
    if (short) {
      const message = `Waiting for battery: needs ${short.needed}% to take off (change the battery)`;
      return { waitState: TAKEOFF_WAIT.BATTERY, message };
    }
    // Only an interface that reports a home can be asked to have one (DJI does not).
    const reportsHome = Boolean(categoryModel.getCategory(device.category)?.subscribers?.home_position);
    if (reportsHome && !attributes?.home) return notReady('has not received its home position yet');
    return null;
  }

  /** Writes the wait of a task, only when something changed, and tells the operator when it matters. */
  static async _setWait(task, { waitState, takeoffAt = null, errorMessage = '' }) {
    const before = task.waitState;
    const sameTime = (task.takeoffAt?.getTime() ?? null) === (takeoffAt?.getTime() ?? null);
    if (before === waitState && sameTime && (task.errorMessage ?? '') === errorMessage) return;
    const signals = takeoffAt ? { takeoffInMs: takeoffAt.getTime() - Date.now() } : {};
    await missionModel.editTask({ id: task.id, waitState, takeoffAt, errorMessage }, signals);
    Object.assign(task, { waitState, takeoffAt, errorMessage });

    if (before === waitState) return;
    let message = null;
    if (waitState === TAKEOFF_WAIT.READY) message = 'is ready for takeoff: confirm it';
    else if (waitState === TAKEOFF_WAIT.COUNTDOWN) {
      message = `takes off in ${Math.round(this.countdownMs / 1000)} s unless paused or cancelled`;
    } else if (before == null && waitState != null) message = `is waiting. ${errorMessage}`;
    if (!message) return;
    eventsController.addEvent({
      type: 'warning',
      deviceId: task.deviceId,
      missionId: task.missionId,
      attributes: { action: 'Takeoff', message: `Task ${task.taskKey} ${message}` },
    });
  }

  /**
   * One step of a held task. True when its countdown has reached zero and it must be dispatched now; otherwise it
   * takes off only through `takeoff` (the operator's "Continue").
   */
  static async _holdForTakeoff(task) {
    const wait = _waits.get(task.id) ?? { missionId: task.missionId, deviceId: task.deviceId, stableSince: null };
    _waits.set(task.id, wait);

    const problem = await this._takeoffProblem(task);
    if (problem) {
      wait.stableSince = null;
      await this._setWait(task, { waitState: problem.waitState, errorMessage: problem.message });
      return false;
    }
    if (task.waitState === TAKEOFF_WAIT.READY) return false;
    if (task.waitState === TAKEOFF_WAIT.COUNTDOWN) return Date.now() >= task.takeoffAt.getTime();

    wait.stableSince ??= Date.now();
    if (Date.now() - wait.stableSince < this.stableMs) {
      const errorMessage = 'Checking the device before takeoff';
      await this._setWait(task, { waitState: TAKEOFF_WAIT.DEVICE, errorMessage });
      return false;
    }
    if (task.autoTakeoff) {
      const takeoffAt = new Date(Date.now() + this.countdownMs);
      await this._setWait(task, { waitState: TAKEOFF_WAIT.COUNTDOWN, takeoffAt });
    } else await this._setWait(task, { waitState: TAKEOFF_WAIT.READY });
    return false;
  }

  /** Sends a task to its device: its state machine loads and commands it. */
  static async _launchTask(task) {
    _waits.delete(task.id);
    if (task.waitState != null) await this._setWait(task, { waitState: null });
    else if (task.errorMessage) await missionModel.editTask({ id: task.id, errorMessage: '' });
    missionSMModel.createActorMission(task.deviceId, task.missionId, task.id);
    logger.info(`Dispatcher: dispatched task ${task.taskKey} (id=${task.id}) of mission ${task.missionId}`);
  }

  /** The operator's "Continue": takes off now, without waiting for the countdown. */
  static takeoff(taskId) {
    return this._operate(taskId, async (task) => {
      if (![TAKEOFF_WAIT.READY, TAKEOFF_WAIT.COUNTDOWN].includes(task.waitState)) {
        throw new TakeoffError(`Task ${task.taskKey} is not ready for takeoff. ${task.errorMessage ?? ''}`.trim());
      }
      if (await this._deviceBusy(task.deviceId, task.id)) {
        throw new TakeoffError(`Task ${task.taskKey} cannot take off: its device is busy`);
      }
      const mission = await missionModel.getMissionValue(task.missionId);
      if (mission.controlState || task.controlState) {
        throw new TakeoffError(`Task ${task.taskKey} cannot take off: it is paused or being aborted`);
      }
      const problem = await this._takeoffProblem(task);
      if (problem) throw new TakeoffError(problem.message);
      await this._launchTask(task);
    });
  }

  // A paused or aborting mission: no countdown survives it, and a held task is checked again afterwards.
  static async _suspendWaits(missionId) {
    for (const task of await missionModel.getTasks({ missionId, status: TASK_STATUS.INIT })) {
      const wait = _waits.get(task.id);
      if (wait) wait.stableSince = null;
      if (task.waitState !== TAKEOFF_WAIT.COUNTDOWN) continue;
      const errorMessage = 'Held: the mission is paused';
      await this._setWait(task, { waitState: TAKEOFF_WAIT.DEVICE, errorMessage });
    }
  }

  /** Stops the countdown and leaves the takeoff to the operator, also after the next battery change. */
  static pauseCountdown(taskId) {
    return this._operate(taskId, async (task) => {
      if (task.waitState !== TAKEOFF_WAIT.COUNTDOWN) {
        throw new TakeoffError(`Task ${task.taskKey} has no countdown to pause`);
      }
      await missionModel.editTask({ id: task.id, autoTakeoff: false, waitState: TAKEOFF_WAIT.READY, takeoffAt: null });
    });
  }

  /** The task will not fly, nor what depends on it. */
  static cancelTask(taskId) {
    return this._operate(taskId, async (task) => {
      _waits.delete(task.id);
      const errorMessage = 'Cancelled by the operator';
      await missionModel.editTask({ id: task.id, status: TASK_STATUS.CANCELLED, errorMessage });
    });
  }

  // An operator action on a held task, in the mission's queue: never in the middle of a dispatch or of a countdown.
  static async _operate(taskId, action) {
    const found = await missionModel.getTask(taskId);
    if (!found) throw new TakeoffError(`Task ${taskId} does not exist`, 404);
    return this._serialize(found.missionId, async () => {
      const task = await missionModel.getTask(taskId);
      const mission = await missionModel.getMissionValue(task.missionId);
      if (mission?.status !== MISSION_STATUS.RUNNING || task.status !== TASK_STATUS.INIT || task.waitState == null) {
        throw new TakeoffError(`Task ${task.taskKey} is not waiting for a takeoff`);
      }
      await action(task);
      this._watchWaits();
      return missionModel.getTask(taskId);
    });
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
    if (mission?.status !== MISSION_STATUS.RUNNING) {
      for (const [taskId, wait] of _waits) if (wait.missionId === mission?.id) _waits.delete(taskId);
      this._watchWaits();
      return [];
    }

    // Paused, resuming or aborting (missionControl): nothing new takes off.
    if (mission.controlState) {
      await this._suspendWaits(missionId);
      return [];
    }

    const tasks = await missionModel.getTasks({ missionId });
    for (const task of tasks) if (task.status !== TASK_STATUS.INIT) _waits.delete(task.id);
    const byKey = new Map(tasks.map((t) => [t.taskKey, t]));
    const pending = new Set(
      tasks.filter((t) => t.status === TASK_STATUS.INIT && !missionSMModel.hasActor(t.id)).map((t) => t.taskKey)
    );
    const done = new Set(tasks.filter((t) => DEPENDENCY_DONE.includes(t.status)).map((t) => t.taskKey));

    const dispatched = [];
    for (const node of readyTasks(toGraph(tasks), { pending, done })) {
      const task = byKey.get(node.task_id);
      if (task.controlState) continue;
      if (await this._deviceBusy(task.deviceId, task.id)) {
        logger.debug(`Dispatcher: task ${task.taskKey} of mission ${missionId} ready, waiting for device ${task.deviceId}`);
        // A held task loses its offer or its countdown: it is checked again once the device is free.
        if (task.waitState != null) {
          const errorMessage = 'Waiting for the device: it is busy with another task';
          const wait = _waits.get(task.id);
          if (wait) wait.stableSince = null;
          await this._setWait(task, { waitState: TAKEOFF_WAIT.DEVICE, errorMessage });
        }
        continue;
      }
      // Opt-in battery wait (`wait_for.battery` / legacy `min_battery`, in `MissionTask.minBattery`): a later flight,
      // after a battery swap. Someone may be next to the drone then, so it never takes off the moment the battery is
      // enough: it waits for "Continue" or, with `autoTakeoff`, counts down. A root task is different: the launch was
      // the operator's yes, so it is held only if it had to wait, and `allowLowBattery` skips even that. Tasks without
      // `minBattery` dispatch at once and fail explicitly at the safety gate if the battery is insufficient.
      const isRoot = !Array.isArray(task.dependsOn) || task.dependsOn.length === 0;
      // A root already in a wait state (e.g. its arming was refused) stays held whatever `allowLowBattery` says:
      // otherwise it would be sent again at once, and again.
      const held =
        task.minBattery != null &&
        !(isRoot && task.waitState == null && (mission.allowLowBattery || !this._batteryShort(task)));
      if (held && !(await this._holdForTakeoff(task))) continue;
      await this._launchTask(task);
      dispatched.push(task.taskKey);
    }
    this._watchWaits();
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
        errorMessage: `Not executed: task ${taskKey}, which it depends on, did not complete`,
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
        errorMessage: `Blocked: task ${taskKey}, which it depends on, stopped (${errorMessage ?? 'no reason given'})`,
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
