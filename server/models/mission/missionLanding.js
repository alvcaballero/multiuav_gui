import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import { ARM_STATE, TASK_STATUS } from '../../config/status.js';
import { positionsModel } from '../positions/positions.js';
import { devicesController } from '../../controllers/devices.js';
import { missionModel } from './mission.js';
import { missionSMModel, isAirborne } from './missionSM.js';

// The end of a task as the GCS sees it: the vehicle, which flew, disarmed. After its last waypoint it completed; before
// it (an RTL or a landing mid-route) it is an ERROR, or CANCELLED when the operator aborted it. Some vehicles
// say it themselves (`/GCS/GCSCommand`, MAVLink's own detection), but the PX4 offboard node never does, and a call can
// be lost: without this the task waits in RunningMission and its device stays busy for the dispatcher until a restart.

/** How long the vehicle stays disarmed before the GCS closes its task: its own signal goes first. One that arrived
 * after ours could close the NEXT task of the device. */
export const LANDED_SETTLE_MS = 5000;

const FLYING = [TASK_STATUS.COMMANDED, TASK_STATUS.RUNNING];

// deviceId → { taskId, flew, lastWp, disarmedAt }: the task each device flies.
const _watched = new Map();

export class missionLanding {
  /** Call once at server startup (server.js). */
  static init() {
    eventBus.onSafe(EVENTS.TASK_UPDATED, (task) => this._onTaskUpdated(task));
    eventBus.onSafe(EVENTS.POSITION_RECEIVED, ({ deviceId }) => this.check(deviceId));
  }

  static _onTaskUpdated({ id, deviceId, status }) {
    const watched = _watched.get(deviceId);
    // Closed as ERROR but still in the air: watched until it is down, to free the device.
    if (status === TASK_STATUS.ERROR && missionSMModel.isHolding(id)) {
      _watched.set(deviceId, { taskId: id, holding: true, disarmedAt: null });
    } else if (FLYING.includes(status)) {
      if (watched?.taskId !== id) _watched.set(deviceId, { taskId: id, flew: false, lastWp: false, disarmedAt: null });
    } else if (watched?.taskId === id) {
      if (status === TASK_STATUS.COMPLETED) watched.lastWp = true;
      else _watched.delete(deviceId);
    }
  }

  /**
   * On every position of a device; only a map lookup when it flies no task.
   * @returns {Promise<boolean>} true when it closed the task
   */
  static async check(deviceId, now = Date.now()) {
    const watched = _watched.get(deviceId);
    if (!watched) return false;

    const attributes = positionsModel.getByDeviceId(deviceId)?.attributes;
    const armState = attributes?.armState;
    if (watched.holding) {
      if (isAirborne(attributes)) {
        watched.disarmedAt = null;
        return false;
      }
      watched.disarmedAt ??= now;
      // Containing: the task is still being written, the next position looks again.
      if (now - watched.disarmedAt < LANDED_SETTLE_MS || missionSMModel.stateOf(watched.taskId) === 'Containing') {
        return false;
      }
      _watched.delete(deviceId);
      missionSMModel.releaseHeld(watched.taskId);
      return true;
    }
    if (armState === ARM_STATE.ARMED) {
      watched.flew = true;
      watched.disarmedAt = null;
      return false;
    }
    // `flew`: a waypoint counts as reached whatever the height, so a task whose waypoints are all over the base has
    // its last one "reached" before the vehicle even arms. Aborted before it armed, disarmed is all there is to wait.
    const aborted = missionSMModel.stateOf(watched.taskId) === 'return2home';
    if (armState !== ARM_STATE.DISARMED || !(watched.flew || aborted)) return false;
    watched.disarmedAt ??= now;
    if (now - watched.disarmedAt < LANDED_SETTLE_MS) return false;

    _watched.delete(deviceId);
    if (aborted) {
      missionSMModel.abortLanded(watched.taskId, 'Aborted by the operator');
      return true;
    }
    // No plan format has a landing in the middle of a route: down and disarmed before the end, it will not fly on.
    if (!watched.lastWp) {
      const message = 'The vehicle landed before finishing its route';
      return missionSMModel.holdDeviceTask({ deviceId, message }) === watched.taskId;
    }
    if (!missionSMModel.isTaskRunning(watched.taskId)) return false; // the vehicle said it first
    const device = await devicesController.getDevice(deviceId);
    if (!device) return false;
    logger.info(`Device ${device.name} landed after the last waypoint of task ${watched.taskId}: closing it`);
    return missionModel.deviceFinishMission({ name: device.name, id: deviceId });
  }
}
