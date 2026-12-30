// A drone's flight budget, the same simple energy model the planner_sandbox plans with
// (gcs_eevee_assistant: agents/assistant/agent/subagents/planner_sandbox/sandbox/workspace/lib/energy.py;
// llm_planner_gcs: docs/insem/temas-abiertos.md › T18, T19). KEEP THE CONSTANTS IN STEP WITH THAT FILE: the GCS
// refuses a drone with this model before the planner budgets its flights with that one.
//
//   available minutes = flight_time_min × battery / 100 × (1 − RESERVE)
//
// Pure. A device is what convert/geodetic-to-xyz builds: `{ vehicle: planningProfileOf(device), batteryLevel }`.
import { haversineMeters } from '../../common/geo.js';
import { usesWaypointSpeed } from './missionSymbols.js';

export const DEFAULT_FLIGHT_TIME_MIN = 40;
export const RESERVE = 0.2;
export const DEFAULT_SPEED = 5; // m/s, for a model that declares no mission speed
export const HOVER_S = 2; // seconds per inspection waypoint when not in a stop flight path mode (energy.py)
export const STOP_DWELL_S = 3; // seconds per waypoint in "+stop" mode_trace 1/2 (collisionDetector.js INSPECTION_DWELL)

const STOP_MODE_TRACES = new Set([1, 2]);
// mission_schema.yaml mode_landing: 1 GO_HOME, 3 GO_TO_FIRST_WAYPOINT — the vehicle flies back to wp[0].
const RETURN_LANDING_MODES = new Set([1, 3]);

const positive = (value) => {
  const n = Number(value);
  return Number.isFinite(n) && n > 0 ? n : null;
};

const isGeodeticPos = (pos) =>
  Array.isArray(pos) &&
  pos.length >= 3 &&
  pos.every(Number.isFinite) &&
  Math.abs(pos[0]) <= 90 &&
  Math.abs(pos[1]) <= 180;

const legDistance3D = (a, b) => Math.hypot(haversineMeters(a[0], a[1], b[0], b[1]), b[2] - a[2]);

/** Nominal minutes on a full battery (`battery.flight_time_min` of its model), the default when it declares none. */
export function flightTimeMin(device) {
  const value = device?.vehicle?.battery?.flight_time_min;
  return typeof value === 'number' && value > 0 ? value : DEFAULT_FLIGHT_TIME_MIN;
}

/** The battery (%) the drone reports now; 100 with no reading (fail-open, like `batteryProblems`). */
export function batteryNow(device) {
  const level = device?.batteryLevel;
  return typeof level === 'number' && Number.isFinite(level) ? Math.min(Math.max(level, 0), 100) : 100;
}

/**
 * The speed (m/s) the drone flies to its targets and back: the model's `navigation` (transit), else its `mission`,
 * else the default. Not the inspection speed: the reach check is the trip there and back, which is transit.
 */
export function transitSpeed(device) {
  const speeds = device?.vehicle?.speeds ?? {};
  for (const value of [speeds.navigation, speeds.mission]) if (typeof value === 'number' && value > 0) return value;
  return DEFAULT_SPEED;
}

/** Default cruising speed (m/s) when a route declares neither `idle_vel` nor `max_vel`. */
function missionSpeed(device) {
  const speeds = device?.vehicle?.speeds ?? {};
  for (const value of [speeds.mission, speeds.navigation]) if (typeof value === 'number' && value > 0) return value;
  return DEFAULT_SPEED;
}

/** Minutes one flight may last taking off with `battery` %. */
export function availableMin(device, battery = batteryNow(device)) {
  return ((flightTimeMin(device) * battery) / 100) * (1 - RESERVE);
}

/** Battery % (whole percent, rounded up) a flight of `minutes` needs to take off with `RESERVE` kept. */
export function batteryNeeded(device, minutes) {
  if (!(minutes > 0)) return 0;
  return Math.ceil((minutes / availableMin(device, 100)) * 100 - 1e-9);
}

/**
 * Estimated duration (minutes) of a geodetic task as the GCS flies it:
 *   - each leg `wp[i-1] -> wp[i]` in 3D at `wp[i].speed` (when `mode_speed` is WAYPOINT), else `idle_vel`,
 *     then `max_vel`, then the model's mission/navigation speed (fallback `DEFAULT_SPEED`);
 *   - waypoint dwell: explicit `action.stay` always, plus `STOP_DWELL_S` in stop modes (`mode_trace` 1/2) or
 *     `HOVER_S` at `inspection` waypoints otherwise;
 *   - return leg `wp[last] -> wp[0]` when `mode_landing` returns home (1) or to the first waypoint (3).
 * Returns null when the task has fewer than 2 waypoints or non-geodetic positions.
 * @returns {{ routeMin: number, returnMin: number, totalMin: number } | null}
 */
export function routeMinutes(task, device) {
  const wps = Object.values(task?.wp ?? {});
  if (wps.length < 2 || !wps.every((w) => isGeodeticPos(w?.pos))) return null;

  const params = task?.params ?? task?.attributes ?? {};
  const useWpSpeed = usesWaypointSpeed(params);
  const stopMode = STOP_MODE_TRACES.has(Number(params.mode_trace));
  const fallbackSpeed = positive(params.idle_vel) ?? positive(params.max_vel) ?? missionSpeed(device);

  let flightSec = 0;
  for (let i = 1; i < wps.length; i += 1) {
    const speed = (useWpSpeed ? positive(wps[i].speed) : null) ?? fallbackSpeed;
    flightSec += legDistance3D(wps[i - 1].pos, wps[i].pos) / speed;
  }

  let dwellSec = 0;
  for (const wp of wps) {
    dwellSec += positive(wp?.action?.stay) ?? 0;
    if (stopMode) dwellSec += STOP_DWELL_S;
    else if (wp?.type === 'inspection') dwellSec += HOVER_S;
  }

  let returnSec = 0;
  if (RETURN_LANDING_MODES.has(Number(params.mode_landing))) {
    const returnDist = legDistance3D(wps.at(-1).pos, wps[0].pos);
    if (returnDist > 0) {
      const returnSpeed = positive(params.idle_vel) ?? positive(params.max_vel) ?? transitSpeed(device);
      returnSec = returnDist / returnSpeed;
    }
  }

  const routeMin = (flightSec + dwellSec) / 60;
  const returnMin = returnSec / 60;
  return { routeMin, returnMin, totalMin: routeMin + returnMin };
}

/**
 * Energy budget of one task against `battery` % (with `RESERVE` kept). Null when `routeMinutes` cannot estimate it.
 * @returns {{ routeMin: number, returnMin: number, totalMin: number, availableMin: number, fullMin: number,
 *   neededPercent: number, fits: boolean, fitsFullBattery: boolean } | null}
 */
export function taskEnergyBudget(task, device, battery = batteryNow(device)) {
  const duration = routeMinutes(task, device);
  if (!duration) return null;
  const available = availableMin(device, battery);
  const full = availableMin(device, 100);
  return {
    ...duration,
    availableMin: available,
    fullMin: full,
    neededPercent: batteryNeeded(device, duration.totalMin),
    fits: duration.totalMin <= available,
    fitsFullBattery: duration.totalMin <= full,
  };
}

/**
 * Whether the drone can reach a point `distanceM` away and come back on the battery it has NOW (T19): an optimistic
 * bound, with no inspection time and no detour. Failing it means it certainly cannot do the mission; passing it does
 * not mean it can (the planner's endurance check sees the rest).
 * @returns {{ reachable: boolean, roundTripMin: number, availableMin: number, fullMin: number, battery: number, speed: number }}
 */
export function reach(device, distanceM) {
  const speed = transitSpeed(device);
  const battery = batteryNow(device);
  const roundTripMin = (2 * distanceM) / speed / 60;
  const available = availableMin(device, battery);
  return {
    reachable: roundTripMin <= available,
    roundTripMin,
    availableMin: available,
    fullMin: availableMin(device, 100),
    battery,
    speed,
  };
}
