// ─── Mission safety: what the whole mission does in the air, before it flies ──
//
// missionValidator checks each task against its own device. These two checks look at the mission as a
// whole and are part of the same validation (the same `{ level, task, device, wp, field, message }`
// problems, so every launch of a plan and `/missions/check` get them):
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

/** Horizontal meters between two `[lat, lng, ...]`, over a local plane. */
export const metersBetween = (a, b) => {
  const east = (b[1] - a[1]) * EARTH_M_PER_DEG * Math.cos((a[0] * Math.PI) / 180);
  const north = (b[0] - a[0]) * EARTH_M_PER_DEG;
  return Math.hypot(east, north);
};

/**
 * Where the ground is looked at along a leg: a point every `spacing` meters, both ends left out. The ONE place that
 * decides it, so the validator, the map's elevation profile and the builtin planner look at the same ground.
 * @param {number[]} a `[lat, lng, ...]`
 * @param {number[]} b `[lat, lng, ...]`
 * @param {number} spacing see `terrainSampleSpacing`
 * @returns {{ f: number, lat: number, lng: number }[]} `f`: how far along the leg, 0 to 1
 */
export function pointsBetween(a, b, spacing) {
  const count = Math.floor(metersBetween(a, b) / spacing);
  return Array.from({ length: count }, (_, i) => {
    const f = (i + 1) / (count + 1);
    return { f, lat: a[0] + (b[0] - a[0]) * f, lng: a[1] + (b[1] - a[1]) * f };
  });
}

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

// ─── The ground each device takes off from ───────────────────────────────────

const isRelative = (task) => (task.altitude_ref ?? ALTITUDE_REF.RELATIVE) === ALTITUDE_REF.RELATIVE;

/** Takeoffs closer than this are on the same ground: their relative heights compare as they are. */
const SAME_TAKEOFF_M = 5;
export const sameTakeoff = (a, b) => metersBetween([a.lat, a.lng], [b.lat, b.lng]) <= SAME_TAKEOFF_M;

// mission_schema.yaml `mode_landing`; any other (land, hover, none) ends at the last waypoint
const GO_HOME = 1;
const GO_TO_FIRST_WAYPOINT = 3;
const placeOf = ({ pos }) => ({ lat: pos[0], lng: pos[1] });

/**
 * Where the vehicle is on the ground once the task ends. One that hovers at the end is taken to come down right there:
 * who brings it down, and where, is not in the plan.
 * @param {object} task
 * @param {{ lat: number, lng: number }} takeoff where it took off for this task
 */
export function landingOf(task, takeoff) {
  const mode = Number(task.params?.mode_landing);
  if (mode === GO_HOME) return takeoff;
  return placeOf(mode === GO_TO_FIRST_WAYPOINT ? task.wp[0] : task.wp.at(-1));
}

/**
 * The place whose ground the relative heights of each task are over: where its vehicle takes off for it. That is the
 * first waypoint for its first task and, for the next ones, where the one before left it (the dispatcher waits for the
 * vehicle to land in between). The client repeats this in `takeoffPlaces` (elevationProfile.js).
 * @template {object} T
 * @param {T[]} tasks in the order they fly
 * @returns {Map<T, { lat: number, lng: number }>} by task; without the ones that have no waypoints
 */
export function takeoffsInOrder(tasks) {
  const takeoffs = new Map();
  const next = new Map(); // device → where its next task takes off
  for (const task of tasks) {
    if (!(task.wp?.length > 0)) continue;
    const takeoff = next.get(task.device) ?? placeOf(task.wp[0]);
    takeoffs.set(task, takeoff);
    next.set(task.device, landingOf(task, takeoff));
  }
  return takeoffs;
}

/**
 * `takeoffsInOrder` for a valid graph, in its order.
 * @param {object[]} tasks normalized tasks (geodetic positions)
 * @returns {Map<string, { lat: number, lng: number }>} by task_id
 */
export function takeoffsOf(tasks) {
  const byId = new Map(tasks.map((t) => [t.task_id, t]));
  const inOrder = topologicalOrder(tasks).map((id) => byId.get(id));
  return new Map([...takeoffsInOrder(inOrder)].map(([task, place]) => [task.task_id, place]));
}

/**
 * The ground (m over the sea) at each of some places, null where it is not known. It never rejects.
 * @template K
 * @param {Map<K, { lat: number, lng: number }>} places
 * @param {import('../terrain/terrainProvider.js').TerrainProvider} provider
 * @returns {Promise<{ grounds: Map<K, number|null>, reason: string|null }>}
 */
export async function groundsOf(places, provider) {
  const keys = [...places.keys()];
  try {
    const { elevations, reason } = await provider.elevations([...places.values()]);
    return { grounds: new Map(keys.map((key, i) => [key, elevations[i] ?? null])), reason };
  } catch (error) {
    logger.error(`[MissionSafety] terrain provider ${provider?.name} failed: ${error.message}`);
    return { grounds: new Map(keys.map((key) => [key, null])), reason: `the terrain provider failed (${error.message})` };
  }
}

// ─── Separation between UAVs ─────────────────────────────────────────────────

/**
 * UAV-to-UAV separation of a whole mission, one ERROR per pair of tasks in conflict (the tightest of
 * its leg pairs, plus how many there were: two drones on one turbine are dozens of pairs).
 *
 * Heights are compared over the sea: a relative one is over its own takeoff, and two drones may take off from
 * different grounds. The provider is only asked when two routes come close seen from above and did not take off from
 * the same place. A ground it does not know is a WARNING "separation was NOT checked in height", and that pair is
 * compared as if both took off at the same height.
 * @param {object[]} tasks normalized tasks (geodetic positions)
 * @param {object} [options]
 * @param {import('../terrain/terrainProvider.js').TerrainProvider} [options.terrain] without it, every takeoff is taken
 *   to be at the same height, and nothing is said
 * @returns {Promise<object[]>} problems
 */
export async function separationProblems(tasks, { terrain } = {}) {
  if (tasks.length < 2 || new Set(tasks.map((t) => t.device)).size < 2) return [];
  if (!allGeodetic(tasks)) {
    const message = 'UAV separation was NOT checked: the waypoint positions are not geodetic [lat, lng, height]';
    return [problem(WARNING, null, { wp: null, field: 'separation', message })];
  }

  const first = tasks.flatMap((t) => t.wp ?? []).find((w) => isGeodetic(w?.pos));
  if (!first) return [];
  const [lat0, lng0] = first.pos;
  const cosLat = Math.cos((lat0 * Math.PI) / 180);
  /** The tasks over a local plane, each waypoint at the height `heightOf` gives it. */
  const project = (heightOf) =>
    tasks.map((task) => ({
      ...task,
      wp: (task.wp ?? []).map((w) => ({
        ...w,
        pos: [(w.pos[1] - lng0) * EARTH_M_PER_DEG * cosLat, (w.pos[0] - lat0) * EARTH_M_PER_DEG, heightOf(task, w.pos[2])],
      })),
    }));
  const asWritten = () => findInterRouteCollisions(project((_task, h) => h));

  const { conflicts, problems } = terrain
    ? await conflictsOverTheSea(tasks, { terrain, project, asWritten })
    : { conflicts: asWritten(), problems: [] };

  const pairs = new Map();
  for (const c of conflicts) {
    const key = `${c.routeA.id}|${c.routeB.id}`;
    const pair = pairs.get(key);
    if (pair) pair.count += 1;
    else pairs.set(key, { tightest: c, count: 1 }); // findInterRouteCollisions sorts by timeDiff
  }

  const side = (s) => (s.hold ? `stopped at wp ${s.segmentIndex + 1}` : `on leg ${s.segmentIndex + 1}→${s.segmentIndex + 2}`);
  const tooClose = [...pairs.values()].map(({ tightest: c, count }) => {
    const task = tasks.find((t) => t.task_id === c.routeA.id);
    const message =
      `too close to ${c.routeB.id} (${c.routeB.uav}): ${c.distance.toFixed(1)} m apart, ` +
      `${c.routeA.id} ${side(c.routeA)} at t≈${c.timeA.toFixed(0)} s and ${c.routeB.id} ${side(c.routeB)} at ` +
      `t≈${c.timeB.toFixed(0)} s (Δt ${c.timeDiff.toFixed(0)} s)` +
      (count > 1 ? `; ${count} conflicting leg pairs in all` : '');
    return problem(ERROR, task, { wp: c.routeA.segmentIndex, field: 'separation', message });
  });
  return [...tooClose, ...problems];
}

/** The conflicts of `separationProblems` with every height over the sea, and a warning for what has no ground. */
async function conflictsOverTheSea(tasks, { terrain, project, asWritten }) {
  // Whenever they pass: with the heights corrected the times change a little, the places do not.
  const crossings = findInterRouteCollisions(project(() => 0), { timeWindow: Infinity });
  if (crossings.length === 0) return { conflicts: [], problems: [] };

  const byId = new Map(tasks.map((t) => [t.task_id, t]));
  const takeoffs = takeoffsOf(tasks);
  const pairOf = (c) => [byId.get(c.routeA.id), byId.get(c.routeB.id)];
  const sameGround = ([a, b]) =>
    isRelative(a) === isRelative(b) && (!isRelative(a) || sameTakeoff(takeoffs.get(a.task_id), takeoffs.get(b.task_id)));
  const apart = crossings.map(pairOf).filter((pair) => !sameGround(pair));
  if (apart.length === 0) return { conflicts: asWritten(), problems: [] };

  const wanted = new Set(apart.flat().filter(isRelative).map((task) => task.task_id));
  const { grounds, reason } = await groundsOf(new Map([...takeoffs].filter(([id]) => wanted.has(id))), terrain);
  const groundOf = (task) => (isRelative(task) ? (grounds.get(task.task_id) ?? null) : 0);
  const known = (pair) => pair.every((task) => groundOf(task) !== null);

  const overTheSea = findInterRouteCollisions(project((task, h) => h + (groundOf(task) ?? 0)));
  const conflicts = [
    ...overTheSea.filter((c) => known(pairOf(c))),
    ...asWritten().filter((c) => !known(pairOf(c))),
  ].sort((a, b) => a.timeDiff - b.timeDiff);

  const unknown = [...new Set(apart.filter((pair) => !known(pair)).flat().map((task) => task.device))];
  if (unknown.length === 0) return { conflicts, problems: [] };
  const message =
    `UAV separation was NOT checked in height between ${unknown.join(', ')}, whose routes cross seen from above: ` +
    `the ground at a takeoff is unknown (${reason ?? 'no elevation there'}). Compared as if all took off at the same height`;
  return { conflicts, problems: [problem(WARNING, null, { wp: null, field: 'separation', message })] };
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
    for (const { f, ...place } of pointsBetween(wp[k].pos, next, spacing)) {
      samples.push({ taskIndex, leg: k, ...place, h: h + (next[2] - h) * f });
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

  const takeoffs = takeoffsOf(tasks);
  const keyOf = ({ lat, lng }) => `${lat},${lng}`;
  const homes = new Map(aerial.map(({ task }) => takeoffs.get(task.task_id)).map((place) => [keyOf(place), place]));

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
  const homeElevation = new Map(homeList.map(([key], i) => [key, answer.elevations[i]]));
  const ground = answer.elevations.slice(homeList.length);

  const worst = new Map(); // `${taskIndex}:${leg}` → the sample with the least clearance
  let unknown = 0;
  samples.forEach((s, i) => {
    const task = tasks[s.taskIndex];
    const relative = isRelative(task);
    const home = homeElevation.get(keyOf(takeoffs.get(task.task_id)));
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
