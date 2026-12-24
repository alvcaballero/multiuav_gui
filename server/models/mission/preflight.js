import { PREFLIGHT_MAX_DISTANCE_M } from '../../config/config.js';
import { haversineMeters } from '../../common/geo.js';
import { positionsModel } from '../positions/positions.js';
import { deviceHolds } from './deviceAvailability.js';
import { batteryProblems, PROBLEM_LEVEL } from './missionValidator.js';
import { descendants } from './taskGraph.js';

// What the fleet of NOW says about a plan about to be loaded or commanded. The plan itself (graph, what each vehicle
// can carry, separation, terrain) is missionValidator's business.

/** The preflight refused. `code` is LOADED_MISSION when the only thing in the way is a loaded mission to replace. */
export class PreflightError extends Error {
  constructor(problems) {
    const errors = problems.filter((p) => p.level === PROBLEM_LEVEL.ERROR);
    super(errors.map((p) => p.message).join('; '));
    this.name = 'PreflightError';
    this.status = 409;
    this.code = errors.every((p) => p.code === 'loaded') ? 'LOADED_MISSION' : 'PREFLIGHT';
    this.problems = problems;
  }
}

/**
 * What could NOT be checked (the terrain, the separation, the distance to the start): not an error, but nothing
 * takes off on its own over it.
 */
export const unverifiedOf = (problems) =>
  problems.filter((p) => p.code === 'position_unknown' || p.message.includes('was NOT checked'));

/** The first task a device flies: the one no other task of the same device comes before (the graph orders them). */
function firstTaskOfDevice(tasks, own) {
  const later = new Set(own.flatMap((task) => descendants(tasks, task.task_id)));
  return own.find((task) => !later.has(task.task_id));
}

/** Metres from the device to the first waypoint of the task, or null when either place is unknown. */
function distanceToStart(task, position) {
  const [lat, lon] = task.wp?.[0]?.pos ?? [];
  const { latitude, longitude } = position ?? {};
  if (![lat, lon, latitude, longitude].every(Number.isFinite)) return null;
  if (latitude === 0 && longitude === 0) return null; // no fix
  return haversineMeters(latitude, longitude, lat, lon);
}

/**
 * @param {object} args
 * @param {{ tasks: object[] }} args.graph a normalized mission (normalizeMission)
 * @param {Map<string, object>} args.devices by name, the ones the graph names that exist
 * @param {number} [args.ignoreMissionId] the mission being commanded: it does not make its own devices busy
 * @param {boolean} [args.allowLowBattery] the operator's "take off anyway"
 * @param {boolean} [args.replaceLoaded] the operator accepted to replace the loaded mission of these devices
 * @returns {Promise<{ level: 'error'|'warning', code: string, task: ?string, device: string, message: string,
 *   missionId?: number }[]>}
 */
export async function preflight({ graph, devices, ignoreMissionId, allowLowBattery = false, replaceLoaded = false }) {
  const problems = [];
  const add = (code, task, device, message, extra = {}) =>
    problems.push({ level: PROBLEM_LEVEL.ERROR, code, task, device, message, ...extra });
  const holds = await deviceHolds([...devices.values()], { ignoreMissionId });

  for (const name of new Set(graph.tasks.map((t) => t.device))) {
    const own = graph.tasks.filter((t) => t.device === name);
    const first = firstTaskOfDevice(graph.tasks, own);
    const task = first.task_id;
    const device = devices.get(name);
    if (!device) {
      add('unknown_device', task, name, `El dispositivo '${name}' no existe`);
      continue;
    }
    const hold = holds.get(device.id);
    if (hold.offline) add('offline', task, name, `${name} está offline`);

    const missionId = hold.returning ?? hold.mission;
    if (missionId != null) {
      const doing = hold.returning != null ? 'está terminando' : 'está en';
      add('busy', task, name, `${name} ${doing} la misión ${missionId}`, { missionId });
    } else if (hold.flying && !hold.offline) {
      // Said even when it also has a loaded mission: replacing that one does not put it on the ground.
      add('busy', task, name, `${name} está armado o en el aire (${hold.flying})`);
    }
    if (hold.loaded != null && !replaceLoaded) {
      add('loaded', task, name, `${name} tiene cargada la misión ${hold.loaded}, pendiente de comando`, {
        missionId: hold.loaded,
      });
    }

    const position = positionsModel.getByDeviceId(device.id);
    if (!allowLowBattery) {
      for (const root of own.filter((t) => t.depends_on.length === 0)) {
        for (const { message } of batteryProblems(root, device, position)) add('battery', root.task_id, name, message);
      }
    }

    if (PREFLIGHT_MAX_DISTANCE_M === 0) continue;
    const distance = distanceToStart(first, position);
    if (distance === null) {
      const message = `No se conoce la posición de ${name}: no se comprobó la distancia al primer waypoint`;
      problems.push({ level: PROBLEM_LEVEL.WARNING, code: 'position_unknown', task, device: name, message });
    } else if (distance > PREFLIGHT_MAX_DISTANCE_M) {
      add(
        'far',
        task,
        name,
        `${name} está a ${Math.round(distance)} m del primer waypoint (máximo ${PREFLIGHT_MAX_DISTANCE_M} m)`
      );
    }
  }
  return problems;
}
