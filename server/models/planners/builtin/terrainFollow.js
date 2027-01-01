// The heights of a builtin plan over the real ground. The operator asks for a height over the GROUND of each target; a
// mission carries heights over the TAKEOFF point (taskGraph ALTITUDE_REF.RELATIVE), so each waypoint gets
//   height asked + ground there - ground at the takeoff
// and, where the ground between two waypoints rises (or, over the targets of one block, falls) more than the straight
// leg allows for, a waypoint is added.
//
// The ground is the DEM's: no trees, no buildings. Where it is not known the heights stay as over flat ground and a
// warning says so: never a made-up 0.

import { metersBetween, pointsBetween, terrainSampleSpacing } from '../../mission/missionSafety.js';
import { finishPlan, routeTargets } from './nearestNeighbor.js';

/** The provider's requests have no time limit of their own, and nothing else would end a plan waiting for one. */
const TERRAIN_TIMEOUT_MS = 30000;
const TERRAIN_NOTE = 'follow the terrain';
// How far a leg may be from the height asked before a waypoint is added: a fifth of that height, within these meters.
const TOLERANCE_FRACTION = 0.2;
const MIN_TOLERANCE_M = 1;
const MAX_TOLERANCE_M = 5;
// Relative heights some vehicles refuse (MUAV_px4_offboard: under its origin, or 120 m over it).
const LOWEST_USUAL_M = 0;
const HIGHEST_USUAL_M = 120;

const round1 = (value) => Math.round(value * 10) / 10;
const lerp = (a, b, f) => a + (b - a) * f;
const keyOf = (lat, lng) => `${lat.toFixed(6)},${lng.toFixed(6)}`;

/**
 * The points a leg needs to keep to the ground: the one furthest from its height, then the same on each side of it.
 * `from` / `to` / `points`: `{ f, h }`, where along the leg and the height wanted there.
 */
function pointsToAdd(from, to, points, { tolerance, descend }) {
  let worst = -1;
  let worstError = tolerance;
  points.forEach((point, i) => {
    const flown = lerp(from.h, to.h, (point.f - from.f) / (to.f - from.f));
    const low = point.h - flown;
    const error = low > 0 || descend ? Math.abs(low) : 0;
    if (error > worstError) [worst, worstError] = [i, error];
  });
  if (worst < 0) return [];
  const split = points[worst];
  const options = { tolerance, descend };
  return [
    ...pointsToAdd(from, split, points.slice(0, worst), options),
    split,
    ...pointsToAdd(split, to, points.slice(worst + 1), options),
  ];
}

/**
 * One drone's task over the ground.
 * @param {{ task: object, height: number, blockOf: (number|null)[] }} route what `routeTargets` gives
 * @param {(lat: number, lng: number) => number|null} groundAt meters over the sea, null = not known
 * @param {number} spacing meters between the points looked at along a leg
 * @returns {{ task: object, warnings: string[] }}
 */
export function followTerrain({ task, height, blockOf }, groundAt, spacing) {
  const grounds = task.wp.map(({ pos }) => groundAt(pos[0], pos[1]));
  if (grounds.some((ground) => ground === null)) {
    const warning = `${task.device}: terrain was NOT taken into account, some of its waypoints have no elevation: the heights are over the takeoff point`;
    return { task, warnings: [warning] };
  }

  const heightOver = (ground) => height + ground - grounds[0];
  const tolerance = Math.min(MAX_TOLERANCE_M, Math.max(MIN_TOLERANCE_M, height * TOLERANCE_FRACTION));
  const wp = [];
  let unknown = 0;
  task.wp.forEach((point, k) => {
    // The takeoff point keeps its height: it is already over its own ground.
    const placed = k === 0 ? point : { ...point, pos: [point.pos[0], point.pos[1], round1(heightOver(grounds[k]))] };
    if (k > 1) {
      const previous = task.wp[k - 1];
      const known = [];
      for (const between of pointsBetween(previous.pos, point.pos, spacing)) {
        const ground = groundAt(between.lat, between.lng);
        if (ground === null) unknown += 1;
        else known.push({ ...between, h: heightOver(ground) });
      }
      const added = pointsToAdd({ f: 0, h: heightOver(grounds[k - 1]) }, { f: 1, h: heightOver(grounds[k]) }, known, {
        tolerance,
        // Going down with the ground matters over the targets; on the way to them it only spends battery.
        descend: blockOf[k] !== null && blockOf[k] === blockOf[k - 1],
      });
      for (const { lat, lng, h } of added) {
        wp.push({
          type: 'waypoint',
          pos: [lat, lng, round1(h)],
          // The speed of a leg is the one of the waypoint it arrives at.
          ...(point.speed != null ? { speed: point.speed } : {}),
          notes: TERRAIN_NOTE,
        });
      }
    }
    wp.push(placed);
  });

  const warnings = [];
  if (unknown > 0)
    warnings.push(`${task.device}: ${unknown} point(s) between its waypoints have no elevation: terrain NOT checked there`);
  const heights = wp.map((w) => w.pos[2]);
  const [lowest, highest] = [Math.min(...heights), Math.max(...heights)];
  if (lowest < LOWEST_USUAL_M || highest > HIGHEST_USUAL_M)
    warnings.push(
      `${task.device}: to follow the ground it flies from ${lowest} to ${highest} m over its takeoff point: check that the vehicle accepts it`
    );
  return { task: { ...task, wp }, warnings };
}

/** What `provider` knows of `points`, or why it knows nothing. It never rejects nor takes longer than `timeoutMs`. */
async function elevationsOf(points, provider, timeoutMs) {
  let timer;
  const tooLate = new Promise((_, reject) => {
    timer = setTimeout(() => reject(new Error('the terrain provider did not answer in time')), timeoutMs);
  });
  try {
    return await Promise.race([provider.elevations(points), tooLate]);
  } catch (error) {
    return { elevations: points.map(() => null), reason: error.message };
  } finally {
    clearTimeout(timer);
  }
}

/**
 * `planNearestNeighbor` with its heights over the ground.
 * @param {object} request see `routeTargets`
 * @param {import('../../terrain/terrainProvider.js').TerrainProvider} provider
 * @param {{ timeoutMs?: number }} [options]
 * @returns {Promise<{ tasks: object[], warnings: string[] }>}
 */
export async function planOverTerrain(request, provider, { timeoutMs = TERRAIN_TIMEOUT_MS } = {}) {
  const { routes, warnings } = routeTargets(request);

  const legs = routes.flatMap(({ task }) => task.wp.slice(1).map((point, i) => [task.wp[i].pos, point.pos]));
  const spacing = terrainSampleSpacing(legs.reduce((sum, [a, b]) => sum + metersBetween(a, b), 0));
  const points = new Map();
  const ask = (lat, lng) => points.set(keyOf(lat, lng), { lat, lng });
  for (const { task } of routes) for (const { pos } of task.wp) ask(pos[0], pos[1]);
  for (const [a, b] of legs) for (const { lat, lng } of pointsBetween(a, b, spacing)) ask(lat, lng);

  const { elevations, reason } = await elevationsOf([...points.values()], provider, timeoutMs);
  if (!elevations.some(Number.isFinite)) {
    const why = reason ?? 'there is no elevation data here';
    warnings.push(`terrain was NOT taken into account (${why}): the heights are over the takeoff point, as if the ground were flat`);
    return finishPlan({ routes, warnings });
  }

  const ground = new Map([...points.keys()].map((key, i) => [key, elevations[i]]));
  const groundAt = (lat, lng) => {
    const elevation = ground.get(keyOf(lat, lng));
    return Number.isFinite(elevation) ? elevation : null;
  };
  const followed = routes.map((route) => {
    const result = followTerrain(route, groundAt, spacing);
    warnings.push(...result.warnings);
    return { ...route, task: result.task };
  });
  return finishPlan({ routes: followed, warnings });
}
