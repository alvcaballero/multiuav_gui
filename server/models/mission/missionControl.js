// Pause, resume and abort of a task or a whole mission.
//
// What the operator ORDERED is `controlState` (CONTROL_STATE), apart from the task/mission `status`. A vehicle is said
// to have obeyed only when telemetry RECEIVED AFTER the order shows it: an ACK is not enough, and a cached value
// from before the order says nothing. What is not seen in time is `unconfirmed`, never `paused`.

import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import {
  MISSION_STATUS,
  TASK_STATUS,
  TASK_TERMINAL_STATUS,
  CONTROL_STATE,
  DEVICE_STATUS,
  ARM_STATE,
  FLIGHT_MODE,
  FLIGHT_PHASE,
  MISSION_EXEC_STATE,
  VEHICLE_TYPE,
  ON_FAILURE,
} from '../../config/status.js';
import {
  CONTROL_CONFIRM_TIMEOUT_MS,
  CONTROL_STILL_MS,
  ABORT_RETURN_INTERVAL_MS,
  BATTERY_LOW_PERCENT,
  TELEMETRY_SLOT_TIMEOUT_MS,
} from '../../config/config.js';
import { CommandType } from '../../config/commandTypes.js';
import { haversineMeters } from '../../common/geo.js';
import { commandsController } from '../../controllers/commands.js';
import { devicesController } from '../../controllers/devices.js';
import { eventsController } from '../../controllers/events.js';
import { commandsModel } from '../commands/commands.js';
import { positionsModel } from '../positions/positions.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { closestPointsBetweenSegments } from '../collision/geometry.js';
import { INTER_ROUTE_DEFAULTS } from '../collision/collisionDetector.js';
import { missionModel } from './mission.js';
import { missionSMModel } from './missionSM.js';
import { taskDispatcher } from './taskDispatcher.js';
import { normalizeMission } from './taskGraph.js';
import { missionFailure } from './missionFailure.js';
import { takeoffsOf } from './missionSafety.js';

export class MissionControlError extends Error {
  constructor(message, status = 409, code = 'WRONG_STATE', errors) {
    super(message);
    this.name = 'MissionControlError';
    this.status = status;
    this.code = code;
    this.errors = errors;
  }
}

export const CONTROL_RESULT = Object.freeze({
  CONFIRMED: 'confirmed',
  UNCONFIRMED: 'unconfirmed',
  REFUSED: 'refused',
  UNSUPPORTED: 'unsupported',
});

const { CONFIRMED, UNCONFIRMED, REFUSED, UNSUPPORTED } = CONTROL_RESULT;
const { PAUSING, PAUSED, RESUMING, ABORTING } = CONTROL_STATE;

const ABORT_REASON = 'Aborted by the operator';
const CLOSED = [TASK_STATUS.END, TASK_STATUS.CANCELLED, TASK_STATUS.ERROR, TASK_STATUS.SKIPPED];
const COMMANDED = [TASK_STATUS.COMMANDED, TASK_STATUS.RUNNING];
// States of a task machine before its vehicle was told to fly, and while it flies.
const LAUNCHING = ['Initial state', 'LoadMission', 'Commadmission'];
const AIRBORNE = ['RunningMission', 'return2home'];
const RUNNING_EXEC = [MISSION_EXEC_STATE.RUNNING, MISSION_EXEC_STATE.RESUMING, MISSION_EXEC_STATE.STARTING];
const TELEMETRY_KEYS = ['flightMode', 'missionExecState', 'flightPhase', 'armState'];
const EARTH_M_PER_DEG = 111320;

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

export class missionControl {
  static confirmTimeoutMs = CONTROL_CONFIRM_TIMEOUT_MS;
  static stillMs = CONTROL_STILL_MS;
  static stillSpeed = 0.5; // m/s
  static returnIntervalMs = ABORT_RETURN_INTERVAL_MS;
  static pollMs = 100;

  static _seq = 0; // orders telemetry against orders: "newer than" without comparing clocks
  static _telemetry = new Map(); // deviceId -> { at, keys: { key: {seq, at} }, stillSince, movingSince }
  static _state = new Map(); // taskId -> { state, mark, deviceId, missionId }
  static _orders = new Map(); // taskId -> { token, kind, promise } of the order in progress
  static _missionOrders = new Map(); // missionId -> token
  static _reconciling = new Set(); // deviceId

  static orderListeners = new Set(); // (task, kind, origin): told of every order, before anything is sent
  static busyDevices = new Map(); // deviceId -> promise of a command in flight that an order must not overtake

  /** Call once at server startup (server.js). */
  static init() {
    eventBus.onSafe(EVENTS.TELEMETRY_PATCH, (patch) => this._onTelemetry(patch));
    eventBus.onSafe(EVENTS.TASK_UPDATED, (task) => this._onTaskUpdated(task));
  }

  // ─── Telemetry ──────────────────────────────────────────────────────────────

  static _onTelemetry(patch) {
    if (patch?.deviceId == null) return undefined;
    const now = Date.now();
    const seq = ++this._seq;
    let seen = this._telemetry.get(patch.deviceId);
    if (!seen) this._telemetry.set(patch.deviceId, (seen = { keys: {}, stillSince: null, movingSince: null }));
    seen.at = now;
    for (const key of TELEMETRY_KEYS) {
      if (patch[key] != null && patch[key] !== 'UNKNOWN') seen.keys[key] = { seq, at: now };
    }
    const speed = patch.speed == null ? NaN : Number(patch.speed);
    if (Number.isFinite(speed)) {
      seen.keys.speed = { seq, at: now };
      seen.stillSince = speed < this.stillSpeed ? (seen.stillSince ?? now) : null;
      seen.movingSince = speed > 2 * this.stillSpeed ? (seen.movingSince ?? now) : null;
    }
    return this._reconcile(patch.deviceId, seq);
  }

  /** The value of an attribute, only if the device reported it after `mark`. */
  static _fresh(deviceId, key, mark) {
    if (!(this._telemetry.get(deviceId)?.keys[key]?.seq > mark)) return undefined;
    return positionsModel.getByDeviceId(deviceId)?.attributes?.[key];
  }

  static _reportsMode(deviceId) {
    const keys = this._telemetry.get(deviceId)?.keys ?? {};
    return Boolean(keys.flightMode || keys.missionExecState);
  }

  // `since`: near-zero (or clearly non-zero) speed for `stillMs`, counted only from the order on.
  static _sustained(deviceId, run, { mark, at }) {
    const seen = this._telemetry.get(deviceId);
    const speed = seen?.keys.speed;
    if (!(speed?.seq > mark) || seen[run] == null) return false;
    return speed.at - Math.max(seen[run], at) >= this.stillMs;
  }

  static _isPaused(deviceId, since) {
    if (this._fresh(deviceId, 'missionExecState', since.mark) === MISSION_EXEC_STATE.PAUSED) return true;
    if (this._fresh(deviceId, 'flightMode', since.mark) === FLIGHT_MODE.HOLD) return true;
    return !this._reportsMode(deviceId) && this._sustained(deviceId, 'stillSince', since);
  }

  // After StopMission the vehicle may not say "paused": no mission running and not moving counts too.
  static _isStopped(deviceId, since) {
    if (this._isPaused(deviceId, since)) return true;
    const exec = this._fresh(deviceId, 'missionExecState', since.mark);
    const ended = exec === MISSION_EXEC_STATE.IDLE || exec === MISSION_EXEC_STATE.EXITING;
    return ended && this._sustained(deviceId, 'stillSince', since);
  }

  static _isReturning(deviceId, { mark }) {
    const mode = this._fresh(deviceId, 'flightMode', mark);
    const phase = this._fresh(deviceId, 'flightPhase', mark);
    return (
      mode === FLIGHT_MODE.RTL ||
      mode === FLIGHT_MODE.LAND ||
      phase === FLIGHT_PHASE.LANDING ||
      phase === FLIGHT_PHASE.ON_GROUND ||
      this._fresh(deviceId, 'armState', mark) === ARM_STATE.DISARMED
    );
  }

  /** Flying its mission again (or still). */
  static _isFlying(deviceId, since) {
    const attributes = positionsModel.getByDeviceId(deviceId)?.attributes ?? {};
    if (attributes.flightMode === FLIGHT_MODE.HOLD) return false;
    if (attributes.missionExecState === MISSION_EXEC_STATE.PAUSED) return false;
    const reportsExec = Boolean(this._telemetry.get(deviceId)?.keys.missionExecState);
    if (RUNNING_EXEC.includes(this._fresh(deviceId, 'missionExecState', since.mark))) return true;
    const mode = this._fresh(deviceId, 'flightMode', since.mark);
    if (mode === FLIGHT_MODE.MISSION || (mode === FLIGHT_MODE.OFFBOARD && !reportsExec)) return true;
    return !this._reportsMode(deviceId) && this._sustained(deviceId, 'movingSince', since);
  }

  // What the vehicle does outside the GCS (RC, late obedience) must show in `controlState`.
  static async _reconcile(deviceId, seq) {
    // Telemetry comes at many Hz: one pass at a time per device, the next message looks again.
    if (this._reconciling.has(deviceId)) return;
    this._reconciling.add(deviceId);
    try {
      await this._reconcileHeld(deviceId);
      await this._noteOutsidePause(deviceId, seq);
    } finally {
      this._reconciling.delete(deviceId);
    }
  }

  static async _reconcileHeld(deviceId) {
    for (const [taskId, held] of this._state) {
      if (held.deviceId !== deviceId || this._orders.has(taskId)) continue;
      const since = { mark: held.mark, at: held.at };
      if (held.state === PAUSED && this._isFlying(deviceId, since)) {
        await this._set(taskId, null, 'Resumed outside the GCS');
      } else if (held.state === RESUMING && this._isFlying(deviceId, since)) {
        await this._set(taskId, null);
      } else if (held.state === PAUSING && this._isPaused(deviceId, since)) {
        await this._set(taskId, PAUSED);
      } else continue;
      await this._refreshMission(held.missionId);
    }
  }

  // A pause the GCS did not order, said explicitly by the vehicle in this message.
  static async _noteOutsidePause(deviceId, seq) {
    const patchSaysPaused =
      this._telemetry.get(deviceId)?.keys.missionExecState?.seq === seq &&
      positionsModel.getByDeviceId(deviceId)?.attributes?.missionExecState === MISSION_EXEC_STATE.PAUSED;
    if (!patchSaysPaused) return;
    const actor = missionSMModel
      .actorsInFlight()
      .find((a) => a.deviceId === deviceId && missionSMModel.isTaskRunning(a.taskId));
    if (!actor || this._state.has(actor.taskId) || this._orders.has(actor.taskId)) return;
    await this._set(actor.taskId, PAUSED, 'Paused outside the GCS');
  }

  static async _onTaskUpdated({ id, missionId, status }) {
    if (!TASK_TERMINAL_STATUS.includes(status)) return;
    if (CLOSED.includes(status)) this._state.delete(id);
    if (!this._missionOrders.has(missionId)) await this._refreshMission(missionId);
  }

  // ─── State ──────────────────────────────────────────────────────────────────

  /** The one writer of a task's controlState. */
  static async _set(taskId, state, message = '') {
    const task = await missionModel.getTask(taskId);
    if (!task || CLOSED.includes(task.status)) return;
    if (state) {
      const mark = this._seq;
      this._state.set(taskId, { state, mark, at: Date.now(), deviceId: task.deviceId, missionId: task.missionId });
    } else this._state.delete(taskId);
    await missionModel.editTask({ id: taskId, controlState: state, controlMessage: message });
  }

  static _actorState(taskId) {
    return missionSMModel.stateOf(taskId);
  }

  /** The device of this task is in the air, or being told to take off. */
  static _inFlight(task, mission) {
    const state = this._actorState(task.id);
    if (state) return LAUNCHING.includes(state) || AIRBORNE.includes(state);
    if (COMMANDED.includes(task.status)) return true;
    return task.status === TASK_STATUS.LOADED && mission?.status === MISSION_STATUS.RUNNING;
  }

  static _launching(task) {
    const state = this._actorState(task.id);
    return state ? LAUNCHING.includes(state) : task.status === TASK_STATUS.LOADED;
  }

  static async _name(deviceId) {
    return (await devicesController.getDevice(deviceId))?.name ?? `device ${deviceId}`;
  }

  /** `controlState` of the mission from what its tasks show, so it never says more than them. */
  static async _refreshMission(missionId) {
    const mission = await missionModel.getMissionValue(missionId);
    const state = mission?.controlState;
    if (!state || state === ABORTING || this._missionOrders.has(missionId)) return;
    const flying = (await missionModel.getTasks({ missionId })).filter((t) => this._inFlight(t, mission));
    if (state === RESUMING) {
      if (flying.some((t) => [PAUSING, PAUSED, RESUMING].includes(t.controlState))) return;
      await missionModel.editMission({ id: missionId, controlState: null, controlMessage: '' });
      await taskDispatcher.dispatchReady(missionId);
      return;
    }
    const moving = flying.filter((t) => t.controlState !== PAUSED);
    const next = moving.length === 0 ? PAUSED : PAUSING;
    const names = await Promise.all(moving.map((t) => this._name(t.deviceId)));
    const controlMessage = names.length ? `Not paused: ${names.join(', ')}` : '';
    if (next === state && controlMessage === (mission.controlMessage ?? '')) return;
    await missionModel.editMission({ id: missionId, controlState: next, controlMessage });
  }

  // ─── One device ─────────────────────────────────────────────────────────────

  /** The command this device really offers for `kind`, or null. */
  static async _command(deviceId, kind) {
    const offered = new Set((await commandsModel.getCommandTypes(deviceId)).map((c) => c.type));
    const wanted = {
      pause: [CommandType.PAUSE_MISSION, CommandType.HOLD],
      resume: [CommandType.RESUME_MISSION],
      abort: [CommandType.RETURN_HOME, CommandType.STOP_MISSION],
    }[kind];
    return wanted.find((type) => offered.has(type)) ?? null;
  }

  /** Which orders the GCS can give this device. `abort` says whether it goes home or only stops. */
  static async supports(deviceId) {
    const [pause, resume, abort] = await Promise.all(
      ['pause', 'resume', 'abort'].map((kind) => this._command(deviceId, kind))
    );
    const how = abort === CommandType.RETURN_HOME ? 'return_home' : 'stop_only';
    return { pause: Boolean(pause), resume: Boolean(resume), abort: abort ? how : false };
  }

  /** The device's answer, `null` when it gave none in time. */
  static async _send(deviceId, type) {
    await this.busyDevices.get(deviceId);
    let timer;
    const timeout = new Promise((resolve) => {
      timer = setTimeout(() => resolve(null), this.confirmTimeoutMs);
    });
    const sent = Promise.resolve()
      .then(() => commandsController.sendCommandDevice({ deviceId, type }))
      .catch((err) => ({ state: 'error', msg: err.message }));
    try {
      return await Promise.race([sent, timeout]);
    } finally {
      clearTimeout(timer);
    }
  }

  /** Waits until `check` is true, the task closes, or the time runs out. */
  static async _wait(taskId, check, timeoutMs) {
    const end = Date.now() + timeoutMs;
    for (;;) {
      const task = await missionModel.getTask(taskId);
      if (check(task)) return true;
      if (Date.now() >= end) return false;
      await delay(Math.min(this.pollMs, timeoutMs));
    }
  }

  /**
   * Sends one order to the device of a task and waits for telemetry to show it. A newer order on the same task
   * supersedes it: the old one stops writing.
   * @returns {Promise<{ taskId, deviceId, result, message, action?, resumable? }>}
   */
  static _order(task, kind, { restore, origin } = {}) {
    for (const listener of this.orderListeners) listener(task, kind, origin);
    const token = Symbol(kind);
    const order = { token, kind };
    this._orders.set(task.id, order);
    order.promise = this._run(task, kind, token, restore).finally(() => {
      if (this._orders.get(task.id)?.token === token) this._orders.delete(task.id);
    });
    return order.promise;
  }

  static async _run(found, kind, token, restore) {
    const taskId = found.id;
    const deviceId = found.deviceId;
    const name = await this._name(deviceId);
    const current = () => this._orders.get(taskId)?.token === token;
    const answer = (result, message, extra = {}) => ({ taskId, deviceId, result, message, ...extra });
    const report = async (result, message, extra) => {
      if (result !== CONFIRMED) {
        eventsController.addEvent({
          type: 'warning',
          deviceId,
          missionId: found.missionId,
          attributes: { action: 'MissionControl', message: `${name}: ${kind} ${result}. ${message}` },
        });
      }
      return answer(result, message, extra);
    };
    // Already closed (battery_low, link lost) but in the air: only a return means anything, and nothing to write.
    if (missionSMModel.isHolding(taskId)) {
      if (kind !== 'abort') return answer(UNCONFIRMED, `The task already ended (${found.status})`);
      return this._returnClosed(found, { answer, report, current });
    }
    const inProgress = { pause: PAUSING, resume: RESUMING, abort: ABORTING }[kind];
    const before = (await missionModel.getTask(taskId))?.controlState ?? null;

    await this._set(taskId, inProgress);
    // A task being loaded or commanded: missionModel.holdLaunch stops it, or it takes off and gets the order.
    if (this._launching(found)) {
      await this._wait(taskId, (t) => !this._launching(t), this.confirmTimeoutMs);
    }
    const task = await missionModel.getTask(taskId);
    if (!current()) return answer(UNCONFIRMED, 'Superseded by a newer order');
    const notLaunched = !this._actorState(taskId) && task.status === TASK_STATUS.INIT;
    if (notLaunched || task.status === TASK_STATUS.CANCELLED) {
      if (notLaunched) await this._set(taskId, kind === 'pause' ? PAUSED : null, 'Held before takeoff');
      return answer(CONFIRMED, 'It was not launched', kind === 'abort' ? { action: 'not_launched' } : {});
    }
    if (this._launching(task)) {
      return report(UNCONFIRMED, 'Still being launched: if it takes off anyway, order it again');
    }
    if (CLOSED.includes(task.status)) return report(UNCONFIRMED, `The task already ended (${task.status})`);

    const type = await this._command(deviceId, kind);
    const extra = {};
    if (kind === 'abort') {
      extra.action = type === CommandType.RETURN_HOME ? 'return_home' : type ? 'stopped_no_return' : null;
    }
    if (kind === 'pause') extra.resumable = Boolean(await this._command(deviceId, 'resume'));
    if (!type) {
      const message = `This device has no command to ${kind} from the GCS`;
      await this._set(taskId, kind === 'pause' ? null : before, message);
      return report(UNSUPPORTED, message, extra);
    }

    // From here the vehicle's own stop or finish signals must not close an aborted task: it waits for the landing.
    const wasReturning = this._actorState(taskId) === 'return2home';
    const completed = task.status === TASK_STATUS.COMPLETED;
    if (kind === 'abort' && !completed) missionSMModel.abortTask(taskId);

    const since = { mark: this._seq, at: Date.now() };
    const response = await this._send(deviceId, type);
    if (!current()) return answer(UNCONFIRMED, 'Superseded by a newer order', extra);
    if (response && response.state !== 'success') {
      const message = `The device refused it: ${response.msg ?? 'no reason given'}`;
      if (kind === 'abort') {
        if (!wasReturning) missionSMModel.abortFailed(taskId);
        // Still `aborting` when an earlier abort did reach it; otherwise what it was told before.
        const previous = restore ?? (before === ABORTING ? null : before);
        await this._set(taskId, wasReturning ? ABORTING : previous, message);
        // A refused resume leaves it as it was; a refused pause stays pending.
      } else await this._set(taskId, kind === 'resume' ? before : inProgress, message);
      return report(REFUSED, message, extra);
    }

    const obeys = {
      pause: () => this._isPaused(deviceId, since),
      resume: () => this._isFlying(deviceId, since),
      abort: () =>
        type === CommandType.RETURN_HOME ? this._isReturning(deviceId, since) : this._isStopped(deviceId, since),
    }[kind];
    const gone = (t) => kind === 'abort' && CLOSED.includes(t.status);
    // `confirmed`: the command itself waited to see it in the telemetry (Aerostack2, whose mode never says it returns).
    const seen = await this._wait(
      taskId,
      (t) => !current() || gone(t) || response?.confirmed || obeys(),
      response ? this.confirmTimeoutMs : 0
    );
    if (!current()) return answer(UNCONFIRMED, 'Superseded by a newer order', extra);

    if (!seen) {
      const message = response
        ? `Telemetry did not show it within ${this.confirmTimeoutMs / 1000} s`
        : 'The device did not answer and telemetry does not show it';
      await this._set(taskId, inProgress, message);
      return report(UNCONFIRMED, message, extra);
    }

    let message = '';
    if (kind === 'pause') {
      if (!extra.resumable) message = 'Paused, but this device cannot be resumed from the GCS';
      await this._set(taskId, PAUSED, message);
    } else if (kind === 'resume') {
      await this._set(taskId, null);
    } else {
      message =
        extra.action === 'return_home'
          ? 'Returning home'
          : 'Stopped and hovering, it does not return on its own: it needs a person';
      await this._set(taskId, ABORTING, message);
      // A ground or surface vehicle never "lands": once stopped there is nothing else to wait for.
      if (extra.action === 'stopped_no_return' && !(await this._canLand(deviceId))) {
        missionSMModel.abortLanded(taskId, `${ABORT_REASON}: stopped`);
        message = 'Stopped';
      }
    }
    return answer(CONFIRMED, message, extra);
  }

  static async _canLand(deviceId) {
    const device = await devicesController.getDevice(deviceId);
    const type = deviceModelsModel.platformOf(device?.deviceModel)?.vehicleType;
    return type !== VEHICLE_TYPE.USV && type !== VEHICLE_TYPE.UGV;
  }

  // ─── Separation ─────────────────────────────────────────────────────────────

  static async _route(task) {
    const plan = await missionModel.getPlanOfMission(task.missionId);
    if (!plan?.missionData) return [];
    const def = normalizeMission(plan.missionData).tasks.find((t) => t.task_id === task.taskKey);
    return (def?.wp ?? []).slice(task.currentWp ?? 0).map((w) => w.pos);
  }

  /**
   * Conservative and horizontal only: where `still` is now, against what `moving` has left to fly (from where it is).
   * @returns {Promise<?{ deviceId, otherTaskId, distanceM, message }>}
   */
  static async _tooClose(still, moving) {
    const here = positionsModel.getByDeviceId(still.deviceId);
    const there = positionsModel.getByDeviceId(moving.deviceId);
    if (here?.latitude == null) return null;
    const cos = Math.cos((here.latitude * Math.PI) / 180);
    const local = (lat, lng) => ({
      x: (lng - here.longitude) * EARTH_M_PER_DEG * cos,
      y: (lat - here.latitude) * EARTH_M_PER_DEG,
      z: 0,
    });
    const path = (await this._route(moving)).map(([lat, lng]) => local(lat, lng));
    if (there?.latitude != null) path.unshift(local(there.latitude, there.longitude));
    if (path.length === 0) return null;
    if (path.length === 1) path.push(path[0]);

    const origin = { x: 0, y: 0, z: 0 };
    let distance = Infinity;
    for (let i = 0; i < path.length - 1; i += 1) {
      const leg = { start: path[i], end: path[i + 1] };
      distance = Math.min(distance, closestPointsBetweenSegments({ start: origin, end: origin }, leg).distance);
    }
    if (!(distance <= INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD)) return null;
    const [a, b] = await Promise.all([this._name(still.deviceId), this._name(moving.deviceId)]);
    return {
      deviceId: still.deviceId,
      otherTaskId: moving.id,
      distanceM: Math.round(distance * 10) / 10,
      message: `The remaining route of ${b} passes ${distance.toFixed(1)} m from ${a} (horizontal)`,
    };
  }

  /** Every task of a running mission in the air, other than `excluded`. */
  static async _othersFlying(excluded) {
    const found = [];
    for (const actor of missionSMModel.actorsInFlight()) {
      const airborne = AIRBORNE.includes(this._actorState(actor.taskId)) || missionSMModel.isHolding(actor.taskId);
      if (excluded.has(actor.taskId) || !airborne) continue;
      const task = await missionModel.getTask(actor.taskId);
      if (task) found.push(task);
    }
    return found;
  }

  /**
   * What each vehicle in the air has left to fly, from where it is (its home when it is returning).
   * @returns {Promise<{ deviceId: number, name: string, relative: boolean, takeoff: { lat: number, lng: number }|null,
   *   path: number[][] }[]>} `path`: `[lat, lng, height]`, a `relative` height being over the ground at `takeoff`
   */
  static async flyingRoutes() {
    const routes = [];
    for (const task of await this._othersFlying(new Set())) {
      const position = positionsModel.getByDeviceId(task.deviceId);
      const attributes = position?.attributes ?? {};
      const plan = await missionModel.getPlanOfMission(task.missionId);
      const planned = plan?.missionData ? normalizeMission(plan.missionData).tasks : [];
      const def = planned.find((t) => t.task_id === task.taskKey);
      const left = await this._route(task);
      const height = left[0]?.[2] ?? 0;
      const here = position?.latitude != null ? [[position.latitude, position.longitude, height]] : [];
      const returning = [FLIGHT_MODE.RTL, FLIGHT_MODE.LAND].includes(attributes.flightMode);
      const home = attributes.home ? [[attributes.home[0], attributes.home[1], height]] : [];
      routes.push({
        deviceId: task.deviceId,
        name: await this._name(task.deviceId),
        relative: (def?.altitude_ref ?? 'relative') === 'relative',
        takeoff: takeoffsOf(planned).get(task.taskKey) ?? null,
        path: [...here, ...(returning ? home : left)],
      });
    }
    return routes;
  }

  // ─── A drone the GCS gave up on ─────────────────────────────────────────────

  /** Paused, or stopped and hovering: nothing but an order will bring it down. */
  static isHovering(deviceId) {
    const ordered = [...this._state.values()].some(
      (held) => held.deviceId === deviceId && [PAUSING, PAUSED, RESUMING].includes(held.state)
    );
    const attributes = positionsModel.getByDeviceId(deviceId)?.attributes ?? {};
    return (
      ordered ||
      attributes.flightMode === FLIGHT_MODE.HOLD ||
      [MISSION_EXEC_STATE.PAUSED, MISSION_EXEC_STATE.IDLE].includes(attributes.missionExecState)
    );
  }

  /** Orders home the drone of a task already closed but still in the air (its machine holds it until it is down). */
  static async sendHome(taskId) {
    const task = await missionModel.getTask(taskId);
    if (!task || !missionSMModel.isHolding(taskId)) return null;
    const result = await this._order(task, 'abort');
    if (result.result === CONFIRMED) {
      eventsController.addEvent({
        type: 'warning',
        deviceId: task.deviceId,
        missionId: task.missionId,
        attributes: { action: 'MissionControl', message: `${await this._name(task.deviceId)}: ordered home` },
      });
    }
    return result;
  }

  static async _returnClosed(task, { answer, report, current }) {
    const type = await this._command(task.deviceId, 'abort');
    if (type !== CommandType.RETURN_HOME) {
      return report(UNSUPPORTED, 'This device has no command to return from the GCS: it needs a person', { action: null });
    }
    const extra = { action: 'return_home' };
    const since = { mark: this._seq, at: Date.now() };
    const response = await this._send(task.deviceId, type);
    if (response && response.state !== 'success') {
      return report(REFUSED, `The device refused it: ${response.msg ?? 'no reason given'}`, extra);
    }
    const seen = await this._wait(
      task.id,
      () =>
        !current() || response?.confirmed || !missionSMModel.isHolding(task.id) || this._isReturning(task.deviceId, since),
      response ? this.confirmTimeoutMs : 0
    );
    if (!current()) return answer(UNCONFIRMED, 'Superseded by a newer order', extra);
    if (!seen) return report(UNCONFIRMED, 'Telemetry did not show it returning', extra);
    return answer(CONFIRMED, 'Returning home', extra);
  }

  static async _separationOfPaused(task) {
    const warnings = [];
    for (const other of await this._othersFlying(new Set([task.id]))) {
      if (other.controlState) continue;
      const warning = await this._tooClose(task, other);
      if (warning) warnings.push(warning);
    }
    return warnings;
  }

  /** Why these tasks may not be resumed now. `resuming` are not checked against each other: they stopped together. */
  static async _resumeProblems(tasks, resuming) {
    const problems = [];
    for (const task of tasks) {
      const device = await devicesController.getDevice(task.deviceId);
      const name = device?.name ?? `device ${task.deviceId}`;
      if (!device || device.status === DEVICE_STATUS.OFFLINE) problems.push(`${name} is offline`);
      const at = this._telemetry.get(task.deviceId)?.at;
      if (at == null || Date.now() - at > TELEMETRY_SLOT_TIMEOUT_MS) problems.push(`${name} has no recent telemetry`);
      const attributes = positionsModel.getByDeviceId(task.deviceId)?.attributes;
      if (attributes?.armState === ARM_STATE.DISARMED) problems.push(`${name} is disarmed`);
      const low = deviceModelsModel.lowBatteryOf(device?.deviceModel) ?? BATTERY_LOW_PERCENT;
      const battery = attributes?.batteryLevel == null ? NaN : Number(attributes.batteryLevel);
      if (battery < low) problems.push(`${name} has ${battery}% battery, below ${low}%`);
      for (const other of await this._othersFlying(resuming)) {
        // A stopped one is a point on this one's route; a flying one has a route that may cross this position.
        const warning = other.controlState ? await this._tooClose(other, task) : await this._tooClose(task, other);
        if (warning) problems.push(warning.message);
      }
    }
    return problems;
  }

  // ─── Task endpoints ─────────────────────────────────────────────────────────

  static async _task(taskId) {
    const task = await missionModel.getTask(taskId);
    if (!task) throw new MissionControlError(`Task ${taskId} does not exist`, 404, 'NOT_FOUND');
    return { task, mission: await missionModel.getMissionValue(task.missionId) };
  }

  static _refuseAborting(task, mission) {
    if (task.controlState === ABORTING || mission?.controlState === ABORTING) {
      throw new MissionControlError(`Task ${task.taskKey} is being aborted`);
    }
  }

  static _requireInFlight(task, mission) {
    if (!this._inFlight(task, mission)) {
      throw new MissionControlError(`Task ${task.taskKey} is not in flight (status: ${task.status})`);
    }
  }

  static async _taskAnswer(result, warnings = []) {
    const task = await missionModel.getTask(result.taskId);
    if (!this._missionOrders.has(task.missionId)) await this._refreshMission(task.missionId);
    return { ...result, missionId: task.missionId, controlState: task.controlState ?? null, warnings };
  }

  static async pauseTask(taskId, { origin } = {}) {
    const { task, mission } = await this._task(taskId);
    this._requireInFlight(task, mission);
    this._refuseAborting(task, mission);
    const result = await this._order(task, 'pause', { origin });
    const warnings = result.result === UNSUPPORTED ? [] : await this._separationOfPaused(task);
    return this._taskAnswer(result, warnings);
  }

  static async resumeTask(taskId, { origin } = {}) {
    const { task, mission } = await this._task(taskId);
    this._refuseAborting(task, mission);
    if (![PAUSING, PAUSED, RESUMING].includes(task.controlState)) {
      throw new MissionControlError(`Task ${task.taskKey} is not paused`);
    }
    // Held before its takeoff: nothing to tell the vehicle, the dispatcher launches it.
    if (task.status === TASK_STATUS.INIT && !this._actorState(task.id)) {
      await this._set(task.id, null);
      await taskDispatcher.dispatchReady(task.missionId);
      const message = 'It was held before takeoff: released';
      return this._taskAnswer({ taskId: task.id, deviceId: task.deviceId, result: CONFIRMED, message });
    }
    this._requireInFlight(task, mission);
    if (await this._command(task.deviceId, 'resume')) {
      const problems = await this._resumeProblems([task], new Set([task.id]));
      if (problems.length) {
        throw new MissionControlError(`Not resumed: ${problems.join('; ')}`, 409, 'RESUME_REFUSED', problems);
      }
    }
    return this._taskAnswer(await this._order(task, 'resume', { origin }));
  }

  static async abortTask(taskId) {
    const { task, mission } = await this._task(taskId);
    if (!missionSMModel.isHolding(task.id)) this._requireInFlight(task, mission);
    return this._taskAnswer(await this._order(task, 'abort'));
  }

  // ─── Mission endpoints ──────────────────────────────────────────────────────

  static async _mission(missionId) {
    const mission = await missionModel.getMissionValue(missionId);
    if (!mission) throw new MissionControlError(`Mission ${missionId} not found`, 404, 'NOT_FOUND');
    if (mission.status === MISSION_STATUS.INIT) {
      const message = `Mission ${missionId} has not started: use /missions/${missionId}/cancel`;
      throw new MissionControlError(message, 409, 'NOT_STARTED');
    }
    return mission;
  }

  static async _flyingTasks(mission) {
    return (await missionModel.getTasks({ missionId: mission.id })).filter((t) => this._inFlight(t, mission));
  }

  // What an abort brings home: also the ones already closed that are still in the air.
  static async _abortable(mission) {
    const tasks = await missionModel.getTasks({ missionId: mission.id });
    return tasks.filter((t) => this._inFlight(t, mission) || missionSMModel.isHolding(t.id));
  }

  static _requireRunning(mission) {
    if (mission.status !== MISSION_STATUS.RUNNING) {
      throw new MissionControlError(`Mission ${mission.id} is not running (status: ${mission.status})`);
    }
    if (mission.controlState === ABORTING) throw new MissionControlError(`Mission ${mission.id} is being aborted`);
  }

  static async _missionAnswer(missionId, results, warnings = []) {
    const mission = await missionModel.getMissionValue(missionId);
    return {
      missionId,
      status: mission.status,
      controlState: mission.controlState ?? null,
      controlMessage: mission.controlMessage ?? '',
      results,
      warnings,
    };
  }

  /** One failure never blocks the others. */
  static async _orderAll(tasks, kind, options) {
    const settled = await Promise.allSettled(tasks.map((task) => this._order(task, kind, options)));
    return settled.map((s, i) => {
      if (s.status === 'fulfilled') return s.value;
      logger.error(`${kind} of task ${tasks[i].id}: ${s.reason?.stack}`);
      return { taskId: tasks[i].id, deviceId: tasks[i].deviceId, result: UNCONFIRMED, message: s.reason?.message };
    });
  }

  static async _summary(results, verb) {
    const failed = results.filter((r) => r.result !== CONFIRMED);
    const names = await Promise.all(failed.map(async (r) => `${await this._name(r.deviceId)} (${r.result})`));
    return names.length ? `${verb}: ${names.join(', ')}` : '';
  }

  // Sets the mission's controlState and returns a function that tells whether no newer mission order came.
  static async _startMissionOrder(missionId, controlState) {
    const token = Symbol(controlState);
    this._missionOrders.set(missionId, token);
    await missionModel.editMission({ id: missionId, controlState, controlMessage: '' });
    // Also waits for a dispatch already running, and takes back the countdowns.
    await taskDispatcher.dispatchReady(missionId);
    return {
      current: () => this._missionOrders.get(missionId) === token,
      end: () => this._missionOrders.get(missionId) === token && this._missionOrders.delete(missionId),
    };
  }

  static async pauseMission(missionId) {
    const mission = await this._mission(missionId);
    this._requireRunning(mission);
    const order = await this._startMissionOrder(missionId, PAUSING);
    try {
      const flying = await this._flyingTasks(mission);
      // One already returning (aborted on its own) is not told to hold: that would stop it on its way home.
      const results = await this._orderAll(flying.filter((t) => t.controlState !== ABORTING), 'pause');
      for (const { id: taskId, deviceId } of flying.filter((t) => t.controlState === ABORTING)) {
        results.push({ taskId, deviceId, result: UNCONFIRMED, message: 'Not paused: it is being aborted' });
      }
      if (order.current()) {
        const controlState = results.every((r) => r.result === CONFIRMED) ? PAUSED : PAUSING;
        const controlMessage = await this._summary(results, 'Not paused');
        await missionModel.editMission({ id: missionId, controlState, controlMessage });
      }
      return await this._missionAnswer(missionId, results);
    } finally {
      order.end();
    }
  }

  static async resumeMission(missionId) {
    const mission = await this._mission(missionId);
    this._requireRunning(mission);
    const all = await missionModel.getTasks({ missionId });
    const paused = all.filter((t) => [PAUSING, PAUSED, RESUMING].includes(t.controlState));
    if (!mission.controlState && paused.length === 0) {
      throw new MissionControlError(`Mission ${missionId} is not paused`);
    }
    const flying = paused.filter((t) => this._inFlight(t, mission));
    const resumable = [];
    for (const task of flying) if (await this._command(task.deviceId, 'resume')) resumable.push(task);
    const problems = await this._resumeProblems(resumable, new Set(flying.map((t) => t.id)));
    if (problems.length) {
      throw new MissionControlError(`Not resumed: ${problems.join('; ')}`, 409, 'RESUME_REFUSED', problems);
    }
    const order = await this._startMissionOrder(missionId, RESUMING);
    try {
      for (const task of paused) if (!flying.includes(task)) await this._set(task.id, null);
      const results = await this._orderAll(flying, 'resume');
      if (order.current()) {
        const done = results.every((r) => r.result === CONFIRMED);
        const controlMessage = await this._summary(results, 'Not resumed');
        await missionModel.editMission({ id: missionId, controlState: done ? null : RESUMING, controlMessage });
        order.end();
        if (done) await taskDispatcher.dispatchReady(missionId);
      }
      return await this._missionAnswer(missionId, results);
    } finally {
      order.end();
    }
  }

  static async abortMission(missionId) {
    const mission = await this._mission(missionId);
    const running = mission.status === MISSION_STATUS.RUNNING;
    // A closed mission can still have vehicles in the air (returning after their last waypoint).
    if (!running && (await this._abortable(mission)).length === 0) {
      throw new MissionControlError(`Mission ${missionId} is not running (status: ${mission.status})`);
    }
    await missionFailure.closePending(mission.id, ON_FAILURE.ABORT_ALL);
    const order = running ? await this._startMissionOrder(missionId, ABORTING) : null;
    try {
      if (running) await this._cancelNotStarted(missionId);
      const results = await this._returnAll(await this._abortable(mission));
      if (running && order.current()) {
        const controlMessage = await this._summary(results, 'Not confirmed');
        const current = await missionModel.getMissionValue(missionId);
        if (current.status === MISSION_STATUS.RUNNING) {
          await missionModel.editMission({ id: missionId, controlState: ABORTING, controlMessage });
          await missionModel._checkMissionComplete(missionId);
        }
      }
      return await this._missionAnswer(missionId, results);
    } finally {
      order?.end();
    }
  }

  static _cancelNotStarted(missionId) {
    return taskDispatcher.exclusive(missionId, async () => {
      for (const task of await missionModel.getTasks({ missionId, status: TASK_STATUS.INIT })) {
        if (this._actorState(task.id)) continue;
        await missionModel.editTask({ id: task.id, status: TASK_STATUS.CANCELLED, errorMessage: ABORT_REASON });
      }
    });
  }

  /**
   * Holds everybody that can be held, so nobody keeps flying its route while waiting its turn, then sends the returns
   * one every `returnIntervalMs`: the ones that could not be held first, then the nearest to home.
   */
  static async _returnAll(tasks) {
    const immediate = [];
    const returning = [];
    for (const task of tasks) {
      // Already on its way: the return is sent again at once, with no Hold in between.
      // One already given up on (battery, link) is not held either: it goes first.
      const now =
        this._launching(task) || this._actorState(task.id) === 'return2home' || missionSMModel.isHolding(task.id);
      const command = now ? null : await this._command(task.deviceId, 'abort').catch(() => null);
      (command === CommandType.RETURN_HOME ? returning : immediate).push(task);
    }
    const others = this._orderAll(immediate, 'abort');

    const queue = await Promise.all(
      returning.map(async (task) => {
        let held = false;
        try {
          await this._set(task.id, ABORTING, 'Waiting for its turn to return');
          const pause = await this._command(task.deviceId, 'pause');
          held = Boolean(pause) && (await this._send(task.deviceId, pause))?.state === 'success';
        } catch (err) {
          logger.error(`Holding task ${task.id} before its return: ${err.message}`);
        }
        const position = positionsModel.getByDeviceId(task.deviceId);
        const home = position?.attributes?.home;
        const distance =
          home && position.latitude != null
            ? haversineMeters(position.latitude, position.longitude, home[0], home[1])
            : Infinity;
        return { task, held, distance };
      })
    );
    queue.sort((a, b) => Number(a.held) - Number(b.held) || a.distance - b.distance);

    const sent = [];
    for (const [i, { task, held }] of queue.entries()) {
      if (i > 0) await delay(this.returnIntervalMs);
      // Ordered on its own meanwhile (the operator did not want to wait): that order stands.
      const other = this._orders.get(task.id);
      const restore = held ? PAUSING : undefined; // refused: it was still told to hold
      sent.push(
        other?.kind === 'abort' ? other.promise : this._orderAll([task], 'abort', { restore }).then(([r]) => r)
      );
    }
    return [...(await others), ...(await Promise.all(sent))];
  }
}
