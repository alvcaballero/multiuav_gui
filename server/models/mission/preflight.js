import { PREFLIGHT_MAX_DISTANCE_M } from '../../config/config.js';
import { haversineMeters } from '../../common/geo.js';
import { positionsModel } from '../positions/positions.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { terrainProvider } from '../terrain/terrainProvider.js';
import { deviceHolds } from './deviceAvailability.js';
import { groundsOf, isAerialVehicleType, sameTakeoff } from './missionSafety.js';
import { batteryProblems, PLANNER_PROBLEM, PROBLEM_LEVEL } from './missionValidator.js';
import { ALTITUDE_REF, descendants } from './taskGraph.js';

// What the fleet of NOW says about a plan about to be loaded or commanded. The plan itself (graph, what each vehicle
// can carry, separation, terrain) is missionValidator's business.

/**
 * The plan's heights are over the ground of the first waypoint, and the vehicle's are over where it takes off: with
 * more meters than this between both grounds it is said. A starting point, not a measured value: the elevation map has
 * errors of its own.
 */
const MAX_GROUND_DIFFERENCE_M = 2;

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
 * What could NOT be checked (the terrain, the separation, the distance to the start), or was checked for other heights
 * than the ones it will fly (`ground_difference`): not an error, but nothing takes off on its own over it. What a
 * planner says is not the GCS's check: its wording decides nothing.
 */
export const unverifiedOf = (problems) =>
  problems.filter(
    (p) =>
      p.code === 'position_unknown' ||
      p.code === 'ground_difference' ||
      (p.code !== PLANNER_PROBLEM && p.message.includes('was NOT checked'))
  );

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
 * The vehicles that stand higher or lower than the first waypoint they were planned from: all their heights over the
 * takeoff move by that much, and the terrain and separation checks did not see it. Both grounds come from the
 * elevation map, never from the GPS.
 * @param {{ task: string, device: string, start: object, here: object }[]} places `start` / `here`: `{ lat, lng }`
 */
async function groundDifferences(places) {
  const apart = places.filter(({ start, here }) => !sameTakeoff(start, here));
  if (apart.length === 0) return [];
  const { grounds, reason } = await groundsOf(
    new Map(apart.flatMap(({ start, here }) => [start, here].map((place) => [place, place]))),
    terrainProvider()
  );
  return apart.flatMap(({ task, device, start, here }) => {
    const [planned, real] = [grounds.get(start), grounds.get(here)];
    if (planned === null) return []; // the validator already says that the terrain was not checked
    const found = (code, message) => [{ level: PROBLEM_LEVEL.WARNING, code, task, device, message }];
    if (real === null) {
      const why = reason ? `: ${reason}` : '';
      return found('ground_unknown', `The ground under ${device} is unknown, its height was NOT checked${why}`);
    }
    const metres = Math.abs(real - planned);
    if (metres <= MAX_GROUND_DIFFERENCE_M) return [];
    const side = real < planned ? 'lower' : 'higher';
    return found(
      'ground_difference',
      `${device} is on ground ${metres.toFixed(1)} m ${side} than its first waypoint: it will fly about ` +
        `${metres.toFixed(1)} m ${side} than planned`
    );
  });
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
  const places = []; // where each vehicle that flies relative heights was planned from, and where it is

  for (const name of new Set(graph.tasks.map((t) => t.device))) {
    const own = graph.tasks.filter((t) => t.device === name);
    const first = firstTaskOfDevice(graph.tasks, own);
    const task = first.task_id;
    const device = devices.get(name);
    if (!device) {
      add('unknown_device', task, name, `Device '${name}' does not exist`);
      continue;
    }
    const hold = holds.get(device.id);
    if (hold.offline) add('offline', task, name, `${name} is offline`);

    const missionId = hold.returning ?? hold.mission;
    if (missionId != null) {
      const doing = hold.returning != null ? 'is finishing' : 'is on';
      add('busy', task, name, `${name} ${doing} mission ${missionId}`, { missionId });
    } else if (hold.flying && !hold.offline) {
      // Said even when it also has a loaded mission: replacing that one does not put it on the ground.
      add('busy', task, name, `${name} is armed or in the air (${hold.flying})`);
    }
    if (hold.loaded != null && !replaceLoaded) {
      add('loaded', task, name, `${name} has mission ${hold.loaded} loaded, waiting for its command`, {
        missionId: hold.loaded,
      });
    }

    const position = positionsModel.getByDeviceId(device.id);
    if (!allowLowBattery) {
      for (const root of own.filter((t) => t.depends_on.length === 0)) {
        for (const { message } of batteryProblems(root, device, position)) add('battery', root.task_id, name, message);
      }
    }

    const distance = distanceToStart(first, position);
    const tooFar = PREFLIGHT_MAX_DISTANCE_M > 0 && distance > PREFLIGHT_MAX_DISTANCE_M;
    const flies = isAerialVehicleType(deviceModelsModel.get(device.deviceModel)?.vehicleType);
    if (flies && distance !== null && !tooFar && own.some((t) => t.altitude_ref !== ALTITUDE_REF.AMSL)) {
      const [lat, lng] = first.wp[0].pos;
      places.push({ task, device: name, start: { lat, lng }, here: { lat: position.latitude, lng: position.longitude } });
    }

    if (PREFLIGHT_MAX_DISTANCE_M === 0) continue;
    if (distance === null) {
      const message = `The position of ${name} is unknown: the distance to the first waypoint was NOT checked`;
      problems.push({ level: PROBLEM_LEVEL.WARNING, code: 'position_unknown', task, device: name, message });
    } else if (tooFar) {
      add(
        'far',
        task,
        name,
        `${name} is ${Math.round(distance)} m from the first waypoint (maximum ${PREFLIGHT_MAX_DISTANCE_M} m)`
      );
    }
  }
  problems.push(...(await groundDifferences(places)));
  return problems;
}
