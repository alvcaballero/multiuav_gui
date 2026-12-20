// ─── Mission safety: what the whole mission does in the air, before it flies ──
//
// missionValidator checks each task against its own device. These two checks look at the mission as a
// whole and are part of the same validation (the same `{ level, task, device, wp, field, message }`
// problems, so `/missions/load`, `initMission` and `/missions/check` all get them):
//
//  - separation between UAVs: the 4D (space + estimated time, following `depends_on`) check of
//    collision/collisionDetector.js. A conflict is an ERROR: the mission is not loaded.
//  - clearance over the terrain: every waypoint and every leg of an aerial task against the ground from
//    the terrain provider (models/terrain). Under the minimum clearance is an ERROR. Where the ground is
//    unknown (no internet, outside the dataset, the provider is `none`) it is a WARNING that says the
//    terrain was NOT checked, never a pass.
//
// The positions here are geodetic `[lat, lng, height]` (what the validator receives), not local XYZ.
import { findInterRouteCollisions } from '../collision/collisionDetector.js';
import { topologicalOrder, ALTITUDE_REF } from './taskGraph.js';
import { VEHICLE_TYPE } from '../../config/status.js';
import { logger } from '../../common/logger.js';

// The same strings as missionValidator's PROBLEM_LEVEL, which imports this file and so cannot be imported here.
const ERROR = 'error';
const WARNING = 'warning';

/** Minimum height over the ground, in meters, when the mission does not say (`min_terrain_clearance`). */
export const DEFAULT_TERRAIN_CLEARANCE_M = 5;
const TERRAIN_SAMPLE_SPACING_M = 25; // the resolution of the DEM: finer says nothing more
const TERRAIN_MAX_SAMPLES = 300; // one mission = a few requests to the provider, not hundreds
const MAX_TERRAIN_LEGS_REPORTED = 5; // per task: the worst ones, then a count

/**
 * Distance between terrain samples for flights of `totalLength` meters in all: every 25 m, widening so the mission
 * stays under ~300 samples. The map's elevation profile (models/map.js) uses it too, so the chart draws the ground
 * the validator judges.
 */
export const terrainSampleSpacing = (totalLength) => Math.max(TERRAIN_SAMPLE_SPACING_M, totalLength / TERRAIN_MAX_SAMPLES);

const EARTH_M_PER_DEG = 111320;
const AERIAL_VEHICLE_TYPES = new Set([
  VEHICLE_TYPE.MULTIROTOR,
  VEHICLE_TYPE.FIXED_WING,
  VEHICLE_TYPE.VTOL,
  VEHICLE_TYPE.FLAPPING_WING,
]);
export const isAerialVehicleType = (vehicleType) => AERIAL_VEHICLE_TYPES.has(vehicleType);

const problem = (level, task, fields) => ({ level, task: task?.task_id ?? null, device: task?.device ?? null, ...fields });

const isGeodetic = (pos) =>
  Array.isArray(pos) && pos.length >= 3 && pos.every(Number.isFinite) && Math.abs(pos[0]) <= 90 && Math.abs(pos[1]) <= 180;
const allGeodetic = (tasks) => tasks.every((t) => (t.wp ?? []).every((w) => isGeodetic(w?.pos)));

const metersBetween = (a, b) => {
  const east = (b[1] - a[1]) * EARTH_M_PER_DEG * Math.cos((a[0] * Math.PI) / 180);
  const north = (b[0] - a[0]) * EARTH_M_PER_DEG;
  return Math.hypot(east, north);
};

/**
 * The mission's minimum clearance over the terrain, in meters (`min_terrain_clearance`, default 5).
 * @returns {{ clearance: number, problems: object[] }}
 */
export function terrainClearanceOf(missionData) {
  const raw = missionData?.min_terrain_clearance;
  if (raw === undefined || raw === null) return { clearance: DEFAULT_TERRAIN_CLEARANCE_M, problems: [] };
  const value = typeof raw === 'number' ? raw : Number.NaN;
  if (Number.isFinite(value) && value >= 0) return { clearance: value, problems: [] };
  const message = `min_terrain_clearance must be a number of meters, 0 or more (got ${JSON.stringify(raw)})`;
  return {
    clearance: DEFAULT_TERRAIN_CLEARANCE_M,
    problems: [problem(ERROR, null, { wp: null, field: 'min_terrain_clearance', message })],
  };
}

// ─── Separation between UAVs ─────────────────────────────────────────────────

/**
 * UAV-to-UAV separation of a whole mission, one ERROR per pair of tasks in conflict (the tightest of
 * its leg pairs, plus how many there were: two drones on one turbine are dozens of pairs).
 * @param {object[]} tasks normalized tasks (geodetic positions)
 * @returns {object[]} problems
 */
export function separationProblems(tasks) {
  if (tasks.length < 2 || new Set(tasks.map((t) => t.device)).size < 2) return [];
  if (!allGeodetic(tasks)) {
    const message = 'UAV separation was NOT checked: the waypoint positions are not geodetic [lat, lng, height]';
    return [problem(WARNING, null, { wp: null, field: 'separation', message })];
  }

  const first = tasks.flatMap((t) => t.wp ?? []).find((w) => isGeodetic(w?.pos));
  if (!first) return [];
  const [lat0, lng0] = first.pos;
  const local = tasks.map((task) => ({
    ...task,
    wp: (task.wp ?? []).map((w) => ({
      ...w,
      pos: [(w.pos[1] - lng0) * EARTH_M_PER_DEG * Math.cos((lat0 * Math.PI) / 180), (w.pos[0] - lat0) * EARTH_M_PER_DEG, w.pos[2]],
    })),
  }));

  const pairs = new Map();
  for (const c of findInterRouteCollisions(local)) {
    const key = `${c.routeA.id}|${c.routeB.id}`;
    const pair = pairs.get(key);
    if (pair) pair.count += 1;
    else pairs.set(key, { tightest: c, count: 1 }); // findInterRouteCollisions sorts by timeDiff
  }

  const side = (s) => (s.hold ? `stopped at wp ${s.segmentIndex + 1}` : `on leg ${s.segmentIndex + 1}→${s.segmentIndex + 2}`);
  return [...pairs.values()].map(({ tightest: c, count }) => {
    const task = tasks.find((t) => t.task_id === c.routeA.id);
    const message =
      `too close to ${c.routeB.id} (${c.routeB.uav}): ${c.distance.toFixed(1)} m apart, ` +
      `${c.routeA.id} ${side(c.routeA)} at t≈${c.timeA.toFixed(0)} s and ${c.routeB.id} ${side(c.routeB)} at ` +
      `t≈${c.timeB.toFixed(0)} s (Δt ${c.timeDiff.toFixed(0)} s)` +
      (count > 1 ? `; ${count} conflicting leg pairs in all` : '');
    return problem(ERROR, task, { wp: c.routeA.segmentIndex, field: 'separation', message });
  });
}

// ─── Clearance over the terrain ──────────────────────────────────────────────

/**
 * Every waypoint and, between them, a point every `spacing` meters, with the height each has.
 * `h` is what the task says: over the takeoff point (relative) or over the sea (amsl).
 */
function samplesOf(task, taskIndex, spacing) {
  const wp = task.wp ?? [];
  const samples = [];
  for (let k = 0; k < wp.length; k += 1) {
    const [lat, lng, h] = wp[k].pos;
    // the last waypoint belongs to the last leg (the one that arrives there)
    samples.push({ taskIndex, leg: Math.min(k, Math.max(0, wp.length - 2)), lat, lng, h });
    if (k === wp.length - 1) break;
    const next = wp[k + 1].pos;
    const between = Math.floor(metersBetween(wp[k].pos, next) / spacing);
    for (let j = 1; j <= between; j += 1) {
      const f = j / (between + 1);
      samples.push({
        taskIndex,
        leg: k,
        lat: lat + (next[0] - lat) * f,
        lng: lng + (next[1] - lng) * f,
        h: h + (next[2] - h) * f,
      });
    }
  }
  return samples;
}

/**
 * Clearance over the terrain of every aerial task.
 * @param {object[]} tasks normalized tasks (geodetic positions)
 * @param {object} options
 * @param {import('../terrain/terrainProvider.js').TerrainProvider} options.provider
 * @param {number} [options.minClearance] meters; default DEFAULT_TERRAIN_CLEARANCE_M
 * @param {(task: object) => boolean} options.isAerial whether the task's device flies
 * @returns {Promise<object[]>} problems
 */
export async function terrainProblems(tasks, { provider, minClearance = DEFAULT_TERRAIN_CLEARANCE_M, isAerial }) {
  const aerial = tasks.map((task, index) => ({ task, index })).filter(({ task }) => isAerial(task) && (task.wp ?? []).length > 0);
  if (aerial.length === 0) return [];
  const notChecked = (why) => [problem(WARNING, null, { wp: null, field: 'terrain', message: `terrain was NOT checked: ${why}` })];
  if (!allGeodetic(aerial.map((a) => a.task))) return notChecked('the waypoint positions are not geodetic [lat, lng, height]');

  // Relative heights are over the takeoff point: the ground of the device's first waypoint, in graph order.
  const byId = new Map(tasks.map((t) => [t.task_id, t]));
  const aerialIds = new Set(aerial.map((a) => a.task.task_id));
  const homes = new Map(); // device → { lat, lng }
  for (const id of topologicalOrder(tasks)) {
    const task = byId.get(id);
    if (aerialIds.has(id) && !homes.has(task.device)) homes.set(task.device, { lat: task.wp[0].pos[0], lng: task.wp[0].pos[1] });
  }

  const totalLength = aerial.reduce(
    (sum, { task }) => sum + task.wp.slice(1).reduce((s, w, i) => s + metersBetween(task.wp[i].pos, w.pos), 0),
    0
  );
  const spacing = terrainSampleSpacing(totalLength);
  const samples = aerial.flatMap(({ task, index }) => samplesOf(task, index, spacing));

  const homeList = [...homes.entries()];
  let answer;
  try {
    answer = await provider.elevations([...homeList.map(([, h]) => h), ...samples.map((s) => ({ lat: s.lat, lng: s.lng }))]);
  } catch (error) {
    logger.error(`[MissionSafety] terrain provider ${provider?.name} failed: ${error.message}`);
    return notChecked(`the terrain provider failed (${error.message})`);
  }
  const homeElevation = new Map(homeList.map(([device], i) => [device, answer.elevations[i]]));
  const ground = answer.elevations.slice(homeList.length);

  const worst = new Map(); // `${taskIndex}:${leg}` → the sample with the least clearance
  let unknown = 0;
  samples.forEach((s, i) => {
    const task = tasks[s.taskIndex];
    const relative = (task.altitude_ref ?? ALTITUDE_REF.RELATIVE) === ALTITUDE_REF.RELATIVE;
    const home = homeElevation.get(task.device);
    if (ground[i] === null || ground[i] === undefined || (relative && (home === null || home === undefined))) {
      unknown += 1;
      return;
    }
    const clearance = (relative ? home + s.h : s.h) - ground[i];
    const key = `${s.taskIndex}:${s.leg}`;
    if (!worst.has(key) || clearance < worst.get(key).clearance) worst.set(key, { ...s, clearance });
  });

  const problems = [];
  if (unknown > 0) {
    const why = answer.reason ?? `no elevation for ${unknown} of ${samples.length} points`;
    const scope = unknown === samples.length ? '' : ` (${unknown} of ${samples.length} points have no elevation, the rest were checked)`;
    problems.push(...notChecked(`${why}${scope}`));
  }

  const low = [...worst.values()].filter((s) => s.clearance < minClearance);
  for (const taskIndex of new Set(low.map((s) => s.taskIndex))) {
    const task = tasks[taskIndex];
    const legs = low.filter((s) => s.taskIndex === taskIndex).sort((a, b) => a.clearance - b.clearance);
    for (const s of legs.slice(0, MAX_TERRAIN_LEGS_REPORTED)) {
      const height = s.clearance < 0 ? `${(-s.clearance).toFixed(1)} m INSIDE the terrain` : `${s.clearance.toFixed(1)} m over the terrain`;
      const message = `flies ${height} near (${s.lat.toFixed(5)}, ${s.lng.toFixed(5)}), under the minimum clearance of ${minClearance} m`;
      problems.push(problem(ERROR, task, { wp: s.leg, field: 'terrain', message }));
    }
    if (legs.length > MAX_TERRAIN_LEGS_REPORTED) {
      const message = `and ${legs.length - MAX_TERRAIN_LEGS_REPORTED} more legs under the minimum clearance of ${minClearance} m`;
      problems.push(problem(ERROR, task, { wp: null, field: 'terrain', message }));
    }
  }
  return problems;
}
