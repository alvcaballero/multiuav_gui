import { deviceSM } from './missionExecutionSM.js';
import { createActor } from 'xstate';
import { missionController } from '../../controllers/mission.js';
import { missionLogger as logger } from '../../common/logger.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { MISSION_STOP_REASON, ARM_STATE } from '../../config/status.js';
import { positionsModel } from '../positions/positions.js';
import { flightHoldReason } from '../vehicleStates.js';

const listSM = {}; // state-machine actors keyed by taskId (a device can run several tasks per mission)

export const isAirborne = (attributes) => attributes?.armState !== ARM_STATE.DISARMED && flightHoldReason(attributes) !== null;

export class missionSMModel {
  /**
   * @param {{ alreadyRunning?: boolean }} opts - true for a task that was loaded and
   *   commanded outside the machine (manual flow): it starts in RunningMission.
   */
  static createActorMission(uavId, missionId, taskId, { alreadyRunning = false } = {}) {
    let released = false;
    listSM[taskId] = createActor(deviceSM).start();
    listSM[taskId].subscribe((state) => {
      logger.debug(`State machine task=${taskId} state=${state.value} context=${JSON.stringify(state.context)}`);
      missionController.updateMission({
        device: state.context.uavId,
        mission: state.context.missionId,
        state: state.value,
      });
      // END lingers a few seconds before the actor is deleted; the device is free from here.
      if (state.value === 'END' && !released) {
        released = true;
        positionsModel.updatePosition({ deviceId: uavId, wp_reached: null }).catch(() => {});
        eventBus.emitSafe(EVENTS.TASK_DEVICE_RELEASED, { deviceId: uavId, missionId, taskId });
      }
    });
    listSM[taskId].send({ type: alreadyRunning ? 'AttachRunning' : 'ChangeId', value: { uavId, missionId, taskId } });
    return true;
  }

  static hasActor(taskId) {
    return listSM.hasOwnProperty(taskId);
  }

  /** The task was commanded and nothing has said yet that its mission ended. */
  static isTaskRunning(taskId) {
    return listSM[taskId]?.getSnapshot().value === 'RunningMission';
  }

  /** @returns {{ taskId: number, missionId: number, deviceId: number }[]} the tasks whose machine has not ended */
  static actorsInFlight() {
    return Object.entries(listSM).flatMap(([taskId, actor]) => {
      const { value, context } = actor.getSnapshot();
      return value === 'END' ? [] : [{ taskId: Number(taskId), missionId: context.missionId, deviceId: context.uavId }];
    });
  }

  /** The state of the task's machine, null when it has none or it ended. */
  static stateOf(taskId) {
    const value = listSM[taskId]?.getSnapshot().value;
    return value && value !== 'END' ? value : null;
  }

  // The operator's abort (missionControl): the machine waits for the landing, whatever the vehicle says meanwhile.
  static abortTask(taskId) {
    listSM[taskId]?.send({ type: 'cancelMission' });
  }

  /** The vehicle refused the abort: it goes on with its mission. */
  static abortFailed(taskId) {
    listSM[taskId]?.send({ type: 'abortFailed' });
  }

  /** An aborted task is down (or stopped, if it cannot land): it closes CANCELLED and the device is released. */
  static abortLanded(taskId, message) {
    listSM[taskId]?.send({ type: 'landing', value: { cancelled: true, message } });
  }

  static deviceHasActorInFlight(deviceId) {
    return Object.values(listSM).some((actor) => {
      const snapshot = actor.getSnapshot();
      return snapshot.context.uavId === deviceId && snapshot.value !== 'END';
    });
  }

  // ROS end-of-mission signals carry only the device. Resolve them through the actors,
  // not the DB: by the time the signal arrives wpTracking may already have marked the
  // task COMPLETED. At most one actor per device can be in a given in-flight state.
  static _taskIdForDevice(deviceId, stateValue) {
    const entry = Object.entries(listSM).find(([, actor]) => {
      const snapshot = actor.getSnapshot();
      return snapshot.context.uavId === deviceId && snapshot.value === stateValue;
    });
    return entry ? Number(entry[0]) : null;
  }

  static deviceFinishedMission(deviceId) {
    const taskId = this._taskIdForDevice(deviceId, 'RunningMission');
    if (taskId == null) {
      logger.warn(`No running task state machine for device id=${deviceId}`);
      return false;
    }
    listSM[taskId].send({ type: 'downloadFilesUAV' });
    return true;
  }

  /** Wires the vehicle's own end-of-mission signals. Call once at server startup (server.js). */
  static init() {
    eventBus.onSafe(EVENTS.DEVICE_MISSION_STOPPED, (stop) => this.deviceStoppedMission(stop));
  }

  /**
   * The vehicle ended its mission before the last waypoint (DJI WaypointV2 stop event): the task
   * closes instead of waiting in RunningMission for a finish that never comes.
   * @param {{deviceId: number, reason: string, message: string}} stop - reason: MISSION_STOP_REASON
   */
  static deviceStoppedMission({ deviceId, reason, message }) {
    const taskId = this._taskIdForDevice(deviceId, 'RunningMission');
    if (taskId == null) {
      logger.warn(`Device id=${deviceId} stopped its mission (${reason}) with no running task`);
      return false;
    }
    listSM[taskId].send({
      type: 'deviceStopped',
      value: { cancelled: reason === MISSION_STOP_REASON.USER, message },
    });
    return true;
  }

  /**
   * The GCS gives up on the task its device is flying (the link dropped, the battery is low): the task
   * closes as ERROR with `message`. The device is released only once it is down: still armed or in the air (as last
   * heard) it stays busy, and missionLanding releases it. Ordering it home is the caller's business.
   * @returns {number|null} the task that was closed, null when the device flies none
   */
  static holdDeviceTask({ deviceId, message }) {
    const taskId = this._taskIdForDevice(deviceId, 'RunningMission');
    if (taskId == null) return null;
    const type = isAirborne(positionsModel.getByDeviceId(deviceId)?.attributes) ? 'contain' : 'deviceStopped';
    listSM[taskId].send({ type, value: { cancelled: false, message } });
    return taskId;
  }

  /** The task is closed but its device is still in the air: it is not free and not gone. */
  static isHolding(taskId) {
    return ['Containing', 'Contained'].includes(listSM[taskId]?.getSnapshot().value);
  }

  /** It is down: the device is free. */
  static releaseHeld(taskId) {
    listSM[taskId]?.send({ type: 'released' });
  }

  static deviceSyncedFiles(deviceId) {
    const taskId = this._taskIdForDevice(deviceId, 'UAVDownloadFiles');
    if (taskId == null) {
      logger.warn(`No task downloading files for device id=${deviceId}`);
      return false;
    }
    listSM[taskId].send({ type: 'downloadFilesGCS' });
    return true;
  }

  /** The device could not bring its files: its task closes without them. */
  static deviceSyncFailed(deviceId, message) {
    const taskId = this._taskIdForDevice(deviceId, 'UAVDownloadFiles');
    if (taskId == null) {
      logger.warn(`No task downloading files for device id=${deviceId} (failed: ${message})`);
      return false;
    }
    listSM[taskId].send({ type: 'downloadFailed', message });
    return true;
  }

  static DeleteActor(taskId) {
    if (listSM.hasOwnProperty(taskId)) {
      listSM[taskId].stop();
      delete listSM[taskId];
      logger.info(`State machine deleted for task id=${taskId}`);
    } else {
      logger.warn(`No state machine for task id=${taskId}`);
    }
  }
}
