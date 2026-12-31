// ─── What of a mission was really done ───────────────────────────────────────────
//
// Computed on read, never persisted: photos are downloaded after landing, so the answer improves later.
// Reaching a waypoint (index < currentWp) only makes it `visited`. One that asks for a capture is `captured` only
// with a downloaded photo that can be no other waypoint's; when in doubt it stays `visited`, so a relief flies it
// again instead of leaving an inspection hole nobody notices.
//
// The only evidence there is today: the File rows of images, with the position and time read from their EXIF
// (models/ProcessFile.js). A device without file download has none.
import sequelize from '../../common/sequelize.js';
import { haversineMeters } from '../../common/geo.js';
import { WP_ACCEPTANCE_RADIUS_M } from '../../config/config.js';
import { TASK_STATUS } from '../../config/status.js';
import { CommandType } from '../../config/commandTypes.js';
import { commandsModel } from '../commands/commands.js';
import { devicesController } from '../../controllers/devices.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { FILE_STATUS } from '../files.js';
import { missionModel, MissionNotFoundError } from './mission.js';
import { missionPlanModel } from './missionPlan.js';
import { normalizeMission } from './taskGraph.js';
import { missionLogger as logger } from '../../common/logger.js';

export const WP_STATE = Object.freeze({
  CAPTURED: 'captured',
  VISITED: 'visited',
  PENDING: 'pending',
  UNKNOWN: 'unknown',
});
export const TARGET_STATE = Object.freeze({ DONE: 'done', PARTIAL: 'partial', PENDING: 'pending', UNKNOWN: 'unknown' });
export const EVIDENCE = Object.freeze({ POSITION: 'position', TIME: 'time' });

/** How far from "reached" (plus the waypoint's `stay`) a photo may be taken and still be told apart by time. */
export const CAPTURE_TIME_TOLERANCE_MS = 5000;
// Clock difference accepted between the camera and the server when a photo is checked against the flight.
const FLIGHT_WINDOW_SLACK_MS = 60000;

// The device said it flew to the end: a waypoint the GCS did not see reached is not "to do", it is not known.
const FLOWN_TO_THE_END = [TASK_STATUS.COMPLETED, TASK_STATUS.END];
// How much a waypoint state proves, to merge what a relief flew.
const RANK = { [WP_STATE.UNKNOWN]: 0, [WP_STATE.PENDING]: 0, [WP_STATE.VISITED]: 1, [WP_STATE.CAPTURED]: 2 };
const IMAGE_NAME = /\.(jpe?g|tiff?|png)$/i;

/**
 * Which waypoints ask for a capture: a `photo`, or any waypoint of a video recording (`video_start` to `video_stop`,
 * both included; without a stop, to the end). Also every `inspection` waypoint, even with no
 * capture action: some planners leave it out, and passing by is not an inspection.
 * @param {object[]} waypoints
 * @returns {boolean[]}
 */
export function captureRequired(waypoints) {
  let recording = false;
  return waypoints.map((wp) => {
    const action = wp?.action ?? {};
    if (action.video_start != null) recording = true;
    const required =
      wp?.type === 'inspection' || recording || action.photo != null || action.video_stop != null;
    if (action.video_stop != null) recording = false;
    return required;
  });
}

const timeOf = (value) => {
  const ms = value == null ? NaN : new Date(value).getTime();
  return Number.isFinite(ms) ? ms : null;
};

const positionOf = (pos) => (Array.isArray(pos) ? pos : [pos?.lat, pos?.lon]);

/**
 * The photos that can be evidence of a flight. A file of another flight at the same place must never count: it has to
 * come from the folder of the mission (`specific` download) or say it was taken during it.
 * @param {object[]} files File rows
 * @param {{ since?: Date|string, until?: Date|string }} flight
 * @returns {{ lat: number|null, lon: number|null, takenAt: number|null }[]}
 */
export function photosOf(files, { since, until } = {}) {
  const from = timeOf(since);
  const to = timeOf(until) ?? Date.now();
  return files
    .filter((file) => file.status === FILE_STATUS.COMPLETED && IMAGE_NAME.test(file.name ?? ''))
    .map((file) => {
      const { latitude, longitude, capturedAt } = file.attributes ?? {};
      const located = Number.isFinite(latitude) && Number.isFinite(longitude);
      return {
        lat: located ? latitude : null,
        lon: located ? longitude : null,
        takenAt: timeOf(capturedAt),
        ownFolder: file.source?.type === 'specific',
      };
    })
    .filter(
      ({ takenAt, ownFolder }) =>
        ownFolder ||
        (takenAt != null &&
          from != null &&
          takenAt >= from - FLIGHT_WINDOW_SLACK_MS &&
          takenAt <= to + FLIGHT_WINDOW_SLACK_MS)
    );
}

/**
 * Gives each photo to the ONE capture waypoint it can be of, or to none.
 *   - by position: only one capture waypoint (reached or not) within `radiusM`. Altitude is not compared, so
 *     waypoints stacked one over another are ambiguous;
 *   - by time: among several of them (or a photo without position), only one was reached when it was taken. A visited
 *     waypoint without a time (skipped by a jump) keeps it ambiguous.
 * @param {{ required: boolean, visited: boolean, pos: any, reachedAt: any, stay: number }[]} points
 * @returns {Map<number, string>} index in `points` → EVIDENCE
 */
function matchCaptures(points, photos, radiusM) {
  const evidence = new Map();
  const capture = points.map((point, index) => ({ ...point, index })).filter((point) => point.required);

  const byTime = (candidates, takenAt) => {
    if (takenAt == null) return null;
    const visited = candidates.filter((point) => point.visited);
    if (visited.some((point) => timeOf(point.reachedAt) == null)) return null;
    const inTime = visited.filter((point) => {
      const reached = timeOf(point.reachedAt);
      return (
        takenAt >= reached - CAPTURE_TIME_TOLERANCE_MS &&
        takenAt <= reached + point.stay * 1000 + CAPTURE_TIME_TOLERANCE_MS
      );
    });
    return inTime.length === 1 ? inTime[0] : null;
  };

  for (const photo of photos) {
    let candidates = capture;
    if (photo.lat != null) {
      candidates = capture.filter((point) => {
        const [lat, lon] = positionOf(point.pos);
        return haversineMeters(photo.lat, photo.lon, lat, lon) <= radiusM;
      });
    }
    const alone = photo.lat != null && candidates.length === 1;
    const match = alone ? candidates[0] : byTime(candidates, photo.takenAt);
    if (match?.visited && evidence.get(match.index) !== EVIDENCE.POSITION) {
      evidence.set(match.index, alone ? EVIDENCE.POSITION : EVIDENCE.TIME);
    }
  }
  return evidence;
}

/**
 * The state of every waypoint of the tasks ONE device flew in ONE mission. They go together because their files are
 * downloaded once, by the last of them.
 * @param {{ task: object, waypoints: object[] }[]} flights `task`: the MissionTask row (status, currentWp, wpReachedAt)
 * @param {{ photos?: object[], radiusM?: number }} [evidence] photos as photosOf gives them
 * @returns {object[][]} per flight, `{ index, state, evidence, captureRequired, target_id? }`
 */
export function waypointStates(flights, { photos = [], radiusM = WP_ACCEPTANCE_RADIUS_M } = {}) {
  const points = flights.flatMap(({ task, waypoints }) => {
    const required = captureRequired(waypoints);
    const reached = Number.isInteger(task.currentWp) ? task.currentWp : null;
    return waypoints.map((wp, index) => ({
      pos: wp.pos,
      required: required[index],
      visited: reached != null && index < reached,
      reachedAt: task.wpReachedAt?.[index] ?? null,
      stay: Number(wp.action?.stay) || 0,
      unknown: reached == null || (index >= reached && FLOWN_TO_THE_END.includes(task.status)),
      index,
      target_id: wp.target_id,
    }));
  });
  const matches = matchCaptures(points, photos, radiusM);

  const states = points.map((point, i) => {
    let state = point.unknown ? WP_STATE.UNKNOWN : WP_STATE.PENDING;
    if (point.visited) state = matches.has(i) ? WP_STATE.CAPTURED : WP_STATE.VISITED;
    return {
      index: point.index,
      state,
      evidence: matches.get(i) ?? null,
      captureRequired: point.required,
      ...(point.target_id != null && { target_id: String(point.target_id) }),
    };
  });
  let from = 0;
  return flights.map(({ waypoints }) => states.slice(from, (from += waypoints.length)));
}

const isDone = (wp) => wp.state === WP_STATE.CAPTURED || (wp.state === WP_STATE.VISITED && !wp.captureRequired);

/** What is left of waypoint states: `pending` to fly (unknown ones too), `unproven` flown without proof of capture. */
export function residualOf(states) {
  return {
    pending: states
      .filter((wp) => wp.state === WP_STATE.PENDING || wp.state === WP_STATE.UNKNOWN)
      .map((wp) => wp.index),
    unproven: states.filter((wp) => wp.state === WP_STATE.VISITED && wp.captureRequired).map((wp) => wp.index),
  };
}

/**
 * The waypoint indexes a task still has to do. `unproven` is apart, so the caller decides whether to fly them again.
 * @returns {{ pending: number[], unproven: number[] }}
 */
export function pendingOf(task, waypoints, evidence) {
  return residualOf(waypointStates([{ task, waypoints }], evidence)[0]);
}

/**
 * The aggregate of each target over the waypoints that name it. done: all of them; pending: none flown; partial: some
 * done; unknown: none proven done, but not all to fly either.
 * @param {{ taskKey: string, waypoints: object[] }[]} tasks with waypoint states
 */
export function targetsOf(tasks) {
  const targets = new Map();
  for (const { taskKey, waypoints } of tasks) {
    for (const wp of waypoints) {
      if (wp.target_id == null) continue;
      if (!targets.has(wp.target_id)) targets.set(wp.target_id, []);
      targets.get(wp.target_id).push({ taskKey, ...wp });
    }
  }
  return [...targets].map(([target_id, waypoints]) => {
    const done = waypoints.filter(isDone).length;
    let state = TARGET_STATE.UNKNOWN;
    if (done === waypoints.length) state = TARGET_STATE.DONE;
    else if (done > 0) state = TARGET_STATE.PARTIAL;
    else if (waypoints.every((wp) => wp.state === WP_STATE.PENDING)) state = TARGET_STATE.PENDING;
    return {
      target_id,
      state,
      done,
      total: waypoints.length,
      waypoints: waypoints.map(({ taskKey, index }) => ({ taskKey, index })),
    };
  });
}

// ─── The DB reader ─────────────────────────────────────────────────────────────

async function planTasksOf(mission) {
  const plan = await missionPlanModel.get(mission.planId);
  try {
    return normalizeMission(plan?.missionData).tasks;
  } catch (err) {
    logger.warn(`coverage of mission ${mission.id}: its plan ${mission.planId} cannot be read: ${err.message}`);
    return [];
  }
}

async function deviceCoverage(mission, deviceId, rows, planTasks) {
  const flights = rows.map((task) => ({
    task,
    waypoints:
      planTasks.find((t) => t.task_id === task.taskKey)?.wp ??
      // No plan to read: as many waypoints as the task had, of which nothing is known.
      Array.from({ length: task.totalWp ?? 0 }, () => ({})),
  }));
  const readable = rows.every((task) => planTasks.some((t) => t.task_id === task.taskKey));

  const device = deviceId == null ? null : await devicesController.getDevice(deviceId);
  const commands = device ? await commandsModel.getCommandTypes(deviceId) : [];
  const evidenceChannel = commands.some((c) => c.type === CommandType.CAMERA_FILE_DOWNLOAD) ? 'files' : null;

  const files =
    deviceId == null ? [] : await sequelize.models.File.findAll({ where: { missionId: mission.id, deviceId } });
  const ends = rows.map((task) => task.endTime).filter(Boolean);
  const until = ends.length === rows.length ? new Date(Math.max(...ends.map((end) => new Date(end).getTime()))) : null;
  const states = readable
    ? waypointStates(flights, {
        photos: photosOf(files, { since: mission.initTime, until }),
        radiusM: deviceModelsModel.wpAcceptanceRadiusOf(device?.deviceModel) ?? WP_ACCEPTANCE_RADIUS_M,
      })
    : flights.map(({ waypoints }) =>
        waypoints.map((_, index) => ({ index, state: WP_STATE.UNKNOWN, evidence: null, captureRequired: false }))
      );

  return rows.map((task, i) => ({
    taskId: task.id,
    taskKey: task.taskKey,
    deviceId: task.deviceId,
    status: task.status,
    currentWp: task.currentWp,
    totalWp: task.totalWp,
    evidenceChannel,
    waypoints: states[i],
    ...residualOf(states[i]),
    targets: targetsOf([{ taskKey: task.taskKey, waypoints: states[i] }]),
  }));
}

export class missionCoverageModel {
  /** @throws {MissionNotFoundError} */
  static async ofMission(missionId) {
    const mission = await missionModel.getMissionValue(missionId);
    if (!mission) throw new MissionNotFoundError(missionId);
    const planTasks = await planTasksOf(mission);
    const rows = await missionModel.getTasks({ missionId: mission.id });

    const byDevice = new Map();
    for (const row of rows) byDevice.set(row.deviceId, [...(byDevice.get(row.deviceId) ?? []), row]);
    const tasks = [];
    for (const [deviceId, deviceRows] of byDevice) {
      tasks.push(...(await deviceCoverage(mission, deviceId, deviceRows, planTasks)));
    }
    tasks.sort((a, b) => a.taskId - b.taskId);
    const reliefMissionIds = await this._addReliefs(mission.id, tasks);

    return {
      missionId: mission.id,
      parentMissionId: mission.parentMissionId ?? null,
      relation: mission.relation ?? null,
      reliefMissionIds,
      tasks,
      targets: targetsOf(tasks),
    };
  }

  // What the reliefs of a mission (and theirs) flew of its tasks, by the map their plan carries (`relief.tasks`:
  // per task, the original index of each waypoint). A waypoint keeps the best state, with `reliefMissionId`.
  static async _addReliefs(missionId, tasks) {
    const reliefs = await sequelize.models.Mission.findAll({
      where: { parentMissionId: missionId, relation: 'relief' },
      order: [['id', 'ASC']],
    });
    for (const relief of reliefs) {
      const map = (await missionPlanModel.get(relief.planId))?.missionData?.relief?.tasks ?? {};
      for (const flown of (await this.ofMission(relief.id)).tasks) {
        const task = tasks.find((t) => t.taskKey === flown.taskKey);
        if (!task) continue;
        flown.waypoints.forEach((wp, i) => {
          const own = task.waypoints[map[flown.taskKey]?.[i] ?? -1];
          if (!own || RANK[wp.state] <= RANK[own.state]) return;
          Object.assign(own, { state: wp.state, evidence: wp.evidence, reliefMissionId: relief.id });
        });
        Object.assign(task, residualOf(task.waypoints));
        task.targets = targetsOf([{ taskKey: task.taskKey, waypoints: task.waypoints }]);
      }
    }
    return reliefs.map((relief) => relief.id);
  }

  /** One task, as in the coverage of its mission. Null when it does not exist. */
  static async ofTask(taskId) {
    const task = await missionModel.getTask(taskId);
    if (!task) return null;
    const { tasks } = await this.ofMission(task.missionId);
    return tasks.find((t) => t.taskId === task.id);
  }
}
