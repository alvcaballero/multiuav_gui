import sequelize, { Op } from '../../common/sequelize.js';
import { positionsModel } from '../positions/positions.js';
import { flightHoldReason } from '../vehicleStates.js';
import { missionSMModel } from './missionSM.js';
import {
  DEVICE_STATUS,
  MISSION_STATUS,
  MISSION_ALIVE_STATUS,
  TASK_STATUS,
  TASK_ACTIVE_STATUS,
} from '../../config/status.js';

// Whether a device can be given a new mission: the ONE answer for the planner request, the preflight and GET
// /api/devices. It reads the mission tables directly, not mission.js, which uses it (through the preflight).

const OPEN_TASK = [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS];
const PAST_LAST_WAYPOINT = [TASK_STATUS.COMPLETED, TASK_STATUS.END];

/**
 * Everything that holds each device, not only the first reason: the preflight needs to know that a device with a loaded
 * mission is ALSO flying. One set of queries for the whole list.
 * @param {object[]} devices ({ id, name, status })
 * @param {object} [options]
 * @param {number} [options.ignoreMissionId] the mission being commanded: it does not make its own devices busy
 * @returns {Promise<Map<number, { offline: boolean, returning: ?number, mission: ?number, loaded: ?number,
 *   flying: ?string }>>} by device id; `returning`, `mission` and `loaded` are the id of the mission that holds it
 */
export async function deviceHolds(devices, { ignoreMissionId } = {}) {
  const holds = new Map(
    devices.map((device) => [
      device.id,
      {
        offline: device.status === DEVICE_STATUS.OFFLINE,
        returning: null,
        mission: null,
        loaded: null,
        flying: flightHoldReason(positionsModel.getByDeviceId(device.id)?.attributes),
      },
    ])
  );
  const ignored = (missionId) => ignoreMissionId != null && missionId === Number(ignoreMissionId);

  const open = await sequelize.models.MissionTask.findAll({
    where: { deviceId: { [Op.in]: [...holds.keys()] }, status: { [Op.in]: OPEN_TASK } },
  });
  const missions = await sequelize.models.Mission.findAll({
    where: { id: { [Op.in]: [...new Set(open.map((t) => t.missionId))] }, status: { [Op.in]: MISSION_ALIVE_STATUS } },
  });
  const statusOf = new Map(missions.map((m) => [m.id, m.status]));
  for (const { deviceId, missionId } of open) {
    if (ignored(missionId)) continue;
    if (statusOf.get(missionId) === MISSION_STATUS.RUNNING) holds.get(deviceId).mission ??= missionId;
    if (statusOf.get(missionId) === MISSION_STATUS.INIT) holds.get(deviceId).loaded ??= missionId;
  }

  // A state machine still going: the device is landing, returning or handing over its files, even when its mission
  // is already closed.
  const actors = missionSMModel.actorsInFlight().filter((a) => holds.has(a.deviceId) && !ignored(a.missionId));
  if (actors.length > 0) {
    const tasks = await sequelize.models.MissionTask.findAll({
      where: { id: { [Op.in]: actors.map((a) => a.taskId) } },
    });
    const taskStatus = new Map(tasks.map((t) => [t.id, t.status]));
    for (const { taskId, missionId, deviceId } of actors) {
      const key = PAST_LAST_WAYPOINT.includes(taskStatus.get(taskId)) ? 'returning' : 'mission';
      holds.get(deviceId)[key] ??= missionId;
    }
  }
  return holds;
}

function availability(device, hold) {
  const busy = (reason, message, missionId = null) => ({ free: false, reason, missionId, message });
  if (hold.offline) return busy('offline', `${device.name} está offline`);
  if (hold.returning != null) {
    return busy('returning', `${device.name} está terminando la misión ${hold.returning}`, hold.returning);
  }
  if (hold.mission != null) return busy('mission', `${device.name} está en la misión ${hold.mission}`, hold.mission);
  if (hold.loaded != null) {
    return busy('loaded', `${device.name} tiene cargada la misión ${hold.loaded}, pendiente de comando`, hold.loaded);
  }
  if (hold.flying) return busy('flying', `${device.name} está armado o en el aire (${hold.flying})`);
  return { free: true, reason: null, missionId: null, message: null };
}

/**
 * @typedef {{ free: boolean, reason: null|'offline'|'flying'|'returning'|'mission'|'loaded', missionId: ?number,
 *   message: ?string }} Availability
 * @param {object[]} devices
 * @param {{ ignoreMissionId?: number }} [options]
 * @returns {Promise<Map<number, Availability>>} by device id
 */
export async function availabilityOfAll(devices, options) {
  const holds = await deviceHolds(devices, options);
  return new Map(devices.map((device) => [device.id, availability(device, holds.get(device.id))]));
}

/** @returns {Promise<Availability>} */
export async function availabilityOf(device, options) {
  return (await availabilityOfAll([device], options)).get(device.id);
}
