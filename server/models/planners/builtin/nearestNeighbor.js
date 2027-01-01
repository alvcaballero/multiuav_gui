// The planner that lives inside the GCS (docs/decisions/planner-api.md › Fases 4): a greedy nearest-neighbour, no solver.
// Pure: `planNearestNeighbor(request) → { tasks, warnings }`, tested with data, its heights as over flat ground. What
// the server runs is `planOverTerrain` (terrainFollow.js): the same two steps (`routeTargets`, `finishPlan`) with the
// heights put over the real ground in between. The adapter (adapters/builtin.js) gives it the face of an HTTP planner.
//
// It plans the mission types whose targets reduce to a list of points: vegetation (one camera shot over each point)
// and overfly (pass at a safe height over targets, along lines, or sweeping areas with parallel passes: areaSweep.js).
// Each drone's visiting order is improved with 2-opt (twoOpt.js) and its flight time is checked against its battery,
// only to warn: it does not share the work out by energy. It does NOT avoid collisions, between drones or with
// obstacles: for that there are the registered planners (Smart-Flies, mip_planner).

import { flightTimeMin, RESERVE, taskEnergyBudget } from '../../mission/flightBudget.js';
import { SPEED_MODE } from '../../mission/missionSymbols.js';
import { targetIdOf } from '../../mission/taskGraph.js';
import { sweepArea } from './areaSweep.js';
import { gap, improveOrder } from './twoOpt.js';

/** What the builtin plans: the mission `case`s, and what every device must be. Fixed here, not in planners.yaml. */
export const BUILTIN_MANIFEST = Object.freeze({
  cases: [
    { case: 1, targetTypes: ['point'], capabilities: ['camera'] }, // vegetation
    { case: 4, targetTypes: ['any'] }, // overfly
  ],
  requirements: { vehicleTypes: ['multirotor', 'vtol'], capabilities: ['autonomous_mission'] },
});

/**
 * Above this the request is refused: it is planned inside the server process, and O(n²) on a bigger list would hold it.
 * It counts the points flown over: those of a swept area are the ends of its passes, not the corners of its outline.
 */
export const MAX_TARGETS = 500;

// What each case does. `heightKey`: the mission setting that holds the height over the ground the targets are flown at.
// `camera`: look down and shoot at every point.
const CASES = {
  1: { action: 'INSPECT', wpType: 'inspection', heightKey: 'vertical_offset', camera: true },
  4: { action: 'OVERFLY', wpType: 'waypoint', heightKey: 'security_height', camera: false },
};

const DEFAULT_HEIGHT_M = 30;
const DEFAULT_TAKEOFF_M = 5;
const DEFAULT_PASS_SPACING_M = 20;
const RETURN_NOTE = 'return to base';
const GIMBAL_DOWN_DEG = -90;
const METERS_PER_DEGREE = 111195;

export class BuiltinPlanError extends Error {
  constructor(message) {
    super(message);
    this.name = 'BuiltinPlanError';
  }
}

const finite = (value) => value != null && value !== '' && Number.isFinite(Number(value));

/**
 * A value as the device's profile accepts it: a select value it does not offer becomes the profile default (else
 * its first option), a number is held inside its range. `note` says what changed, for a warning.
 */
function fit(def, value) {
  if (Array.isArray(def.options)) {
    if (def.options.includes(value)) return { value };
    const fallback = def.options.includes(def.default) ? def.default : def.options[0];
    return { value: fallback, note: `${value} is not offered, sent ${fallback}` };
  }
  if (typeof value === 'number') {
    const clamped = Math.min(def.max ?? Infinity, Math.max(def.min ?? -Infinity, value));
    if (clamped !== value) return { value: clamped, note: `${value} is out of range, sent ${clamped}` };
  }
  return { value };
}

/**
 * The targets of the request as blocks: every group of `locations` is one block, visited whole and in order. Each
 * target keeps the `target_id` the request gives it, else one from its place in `locations`: `g2-p3` (third point of
 * the second group), or `g2` for a whole area.
 */
function blocksOf(locations, warnings, isArea) {
  const blocks = [];
  let dropped = 0;
  for (const [g, group] of (locations ?? []).entries()) {
    const points = [];
    for (const [i, item] of (group?.items ?? []).entries()) {
      if (finite(item?.latitude) && finite(item?.longitude)) {
        const targetId = targetIdOf(item.target_id) ?? `g${g + 1}-p${i + 1}`;
        points.push({ lat: Number(item.latitude), lon: Number(item.longitude), targetId });
      } else {
        dropped += 1;
      }
    }
    const targetId = isArea ? (targetIdOf(group?.target_id) ?? `g${g + 1}`) : null;
    if (points.length > 0) blocks.push({ name: group.name ?? 'target', points, targetId });
  }
  if (dropped > 0) warnings.push(`${dropped} target(s) without a valid latitude/longitude were ignored`);
  return blocks;
}

const baseOf = (device) => {
  const [lat, lon] = device.settings?.base ?? [];
  return finite(lat) && finite(lon) ? { lat: Number(lat), lon: Number(lon) } : null;
};

/** Where the drone takes off: where it stands now when the request says so (`start`), else its base. */
const startOf = (device, base) => {
  const { latitude, longitude } = device.start ?? {};
  return finite(latitude) && finite(longitude) ? { lat: Number(latitude), lon: Number(longitude) } : base;
};

/** One spacing for the whole mission, though it is a setting of each drone: the smallest, so nothing is left uncovered. */
function passSpacingOf(drones, warnings) {
  const spacings = drones.map(({ device }) => {
    const value = device.settings.pass_spacing ?? DEFAULT_PASS_SPACING_M;
    if (!finite(value) || Number(value) <= 0)
      throw new BuiltinPlanError(`${device.id}: the spacing between passes must be more than 0 m, it is '${value}'`);
    return Number(value);
  });
  const spacing = Math.min(...spacings);
  if (Math.max(...spacings) > spacing)
    warnings.push(`the drones ask for different spacings between passes: ${spacing} m, the smallest, is used`);
  return spacing;
}

/**
 * The outline of each area becomes its sweep: ONE block, so one drone sweeps it (two in the same area would fly passes
 * next to each other, and nothing here keeps drones apart).
 */
function sweepBlocks(blocks, { spacing, from, toGeo, warnings }) {
  let left = MAX_TARGETS;
  return blocks.map((block) => {
    const sweep = sweepArea(block.points, { spacing, maxPoints: left, from });
    if (sweep.error) throw new BuiltinPlanError(`area '${block.name}': ${sweep.error}`);
    left -= sweep.points.length;
    if (sweep.outside > 0)
      warnings.push(`area '${block.name}': ${sweep.outside} hop(s) between passes fly outside its outline`);
    if (sweep.uncovered > 0)
      warnings.push(
        `area '${block.name}': ${sweep.uncovered} corner(s) are more than ${spacing} m from any pass: use a smaller spacing`
      );
    return { ...block, points: sweep.points.map((point) => ({ ...toGeo(point), targetId: block.targetId })) };
  });
}

/** Why the flight does not fit the battery the drone has, or null (flightBudget.js: the GCS's one energy model). */
function enduranceWarning(task, device) {
  // `battery_level` is a fraction here (buildPlannerRequest): what the drone reports, else the mission setting.
  const level = device.settings?.battery_level;
  const battery = finite(level) ? Math.min(Math.max(Number(level), 0), 1) * 100 : 100;
  const budget = taskEnergyBudget(task, device, battery);
  if (!budget || budget.fits) return null;
  const assumed = !(device.vehicle?.battery?.flight_time_min > 0);
  return (
    `${device.id}: the flight takes about ${Math.ceil(budget.totalMin)} min and its battery gives ` +
    `${Math.floor(budget.availableMin)} (${flightTimeMin(device)} min when full, now at ${Math.round(battery)} %, ` +
    `keeping ${RESERVE * 100} %)` +
    (assumed
      ? `. Those ${flightTimeMin(device)} min are an ASSUMPTION: its model does not declare flight_time_min`
      : '')
  );
}

/** The whole plan as over flat ground. Same request and errors as `routeTargets`. */
export const planNearestNeighbor = (request) => finishPlan(routeTargets(request));

/** The plan of some routes: their tasks, and a warning for each flight that does not fit its battery. */
export function finishPlan({ routes, warnings }) {
  const tooLong = routes.map(({ task, device }) => enduranceWarning(task, device)).filter(Boolean);
  return { tasks: routes.map(({ task }) => task), warnings: [...warnings, ...tooLong] };
}

/**
 * Who visits what, and in which order.
 * @param {object} request what buildPlannerRequest builds: `{ id, name, case, targetType, locations, devices }`.
 *   `targetType` (the `type` of the mission type) says what a group of `locations` is: with `area`, the outline of a
 *   polygon to sweep; with any other, points to fly over in order (a line is its vertices)
 * @returns {{ routes: { task: object, device: object, height: number, blockOf: (number|null)[] }[], warnings: string[] }}
 *   one route per drone that works. `height`: the one asked for. `blockOf`: for each waypoint, the block it belongs to
 *   (null: takeoff, climb and return)
 * @throws {BuiltinPlanError} the request cannot be planned (unknown case, too many targets, nothing to do it with)
 */
export function routeTargets(request) {
  const mode = CASES[request.case];
  if (!mode) throw new BuiltinPlanError(`the builtin planner does not plan case ${request.case}`);
  const warnings = [];

  let blocks = blocksOf(request.locations, warnings, request.targetType === 'area');
  const targets = blocks.reduce((sum, block) => sum + block.points.length, 0);
  if (targets === 0) throw new BuiltinPlanError('there is no target with a valid position to plan');
  if (targets > MAX_TARGETS)
    throw new BuiltinPlanError(`too many targets (${targets}); the builtin planner takes ${MAX_TARGETS} at most`);

  const drones = [];
  for (const device of request.devices ?? []) {
    const base = baseOf(device);
    if (base) drones.push({ device, base, start: startOf(device, base), blocks: [], distance: 0 });
    else warnings.push(`device ${device.id} has no base position, skipped`);
  }
  if (drones.length === 0) throw new BuiltinPlanError('there is no device with a base to plan with');

  // Meters over a plane tangent at the first base: enough to order targets, no geodesy needed.
  const origin = drones[0].base;
  const cosLat = Math.cos((origin.lat * Math.PI) / 180);
  const withXY = (p) => ({
    ...p,
    x: (p.lon - origin.lon) * cosLat * METERS_PER_DEGREE,
    y: (p.lat - origin.lat) * METERS_PER_DEGREE,
  });
  const toGeo = ({ x, y }) => ({
    x,
    y,
    lat: origin.lat + y / METERS_PER_DEGREE,
    lon: origin.lon + x / (cosLat * METERS_PER_DEGREE),
  });
  const length = (points) => points.slice(1).reduce((sum, p, i) => sum + gap(points[i], p), 0);

  blocks = blocks.map((block) => ({ ...block, points: block.points.map(withXY) }));
  for (const drone of drones) {
    drone.base = withXY(drone.base);
    drone.at = drone.base;
  }
  if (request.targetType === 'area') {
    const spacing = passSpacingOf(drones, warnings);
    blocks = sweepBlocks(blocks, { spacing, from: drones[0].base, toGeo, warnings });
  }

  const pending = [...blocks];
  while (pending.length > 0) {
    // The drone that has flown the least takes the next one: it balances the load.
    const drone = drones.reduce((least, d) => (d.distance < least.distance ? d : least));
    let best = null;
    pending.forEach((block, index) => {
      const first = gap(drone.at, block.points[0]);
      const last = gap(drone.at, block.points.at(-1));
      const reversed = last < first;
      const toEntry = reversed ? last : first;
      if (!best || toEntry < best.toEntry) best = { index, reversed, toEntry };
    });
    const [block] = pending.splice(best.index, 1);
    // A block (the vertices of a line, the sweep of an area) is not split: it goes in through its nearer end and out through the other.
    const points = best.reversed ? [...block.points].reverse() : block.points;
    drone.blocks.push({ ...block, points });
    drone.distance += best.toEntry + length(points);
    drone.at = points.at(-1);
  }

  const working = drones.filter((drone) => drone.blocks.length > 0);
  const routes = working.map((drone, i) => {
    drone.blocks = improveOrder(drone.base, drone.blocks);
    return routeOf({ drone, mode, request, warnings, number: i + 1 });
  });
  return { routes, warnings };
}

/** The route of one drone: take off, climb, visit its blocks, go back over the base and finish as `landing_mode` says. */
function routeOf({ drone, mode, request, warnings, number }) {
  const { device, base, start } = drone;
  const settings = device.settings ?? {};
  const profile = device.missionProfile;
  const noted = new Set();
  const choose = (where, def, value) => {
    const { value: fitted, note } = fit(def, value);
    if (note && !noted.has(`${where}${note}`)) {
      noted.add(`${where}${note}`);
      warnings.push(`${device.id}: ${where} ${note}`);
    }
    return fitted;
  };

  // Only keys of the device's profile go out (missionValidator refuses the rest). No profile: none.
  const wanted = {
    mode_yaw: 0, // the heading follows the route
    mode_landing: settings.landing_mode ?? 2,
    idle_vel: settings.navigation_speed,
    max_vel: settings.navigation_speed,
  };
  const params = {};
  for (const [key, value] of Object.entries(wanted)) {
    const def = profile?.params?.[key];
    if (def && value != null) params[key] = choose(`params.${key}`, def, value);
  }
  const speedDef = profile?.waypointParams?.speed;
  const speed =
    finite(settings.inspection_speed) && speedDef
      ? choose('wp speed', speedDef, Number(settings.inspection_speed))
      : null;
  // Waypoint speeds only count with mode_speed 1 (WAYPOINT).
  const speedModeDef = profile?.params?.mode_speed;
  if (speed != null && speedModeDef) params.mode_speed = choose('params.mode_speed', speedModeDef, SPEED_MODE.WAYPOINT);

  const height = finite(settings[mode.heightKey]) ? Number(settings[mode.heightKey]) : DEFAULT_HEIGHT_M;
  const takeoff = finite(settings.takeoff_height) ? Number(settings.takeoff_height) : DEFAULT_TAKEOFF_M;
  const actionsOf = () => {
    const actions = {};
    if (mode.camera && profile?.actions?.gimbal) {
      actions.gimbal = choose('action.gimbal', profile.actions.gimbal, GIMBAL_DOWN_DEG);
    }
    if (mode.camera && profile?.actions?.photo) actions.photo = true;
    return actions;
  };

  const wp = [
    { type: 'takeoff', pos: [start.lat, start.lon, takeoff], notes: 'takeoff' },
    { type: 'waypoint', pos: [start.lat, start.lon, height], notes: 'climb to the working height' },
  ];
  const blockOf = [null, null];
  for (const [b, block] of drone.blocks.entries()) {
    for (const point of block.points) {
      blockOf.push(b);
      const action = actionsOf();
      wp.push({
        type: mode.wpType,
        pos: [point.lat, point.lon, height],
        ...(speed != null ? { speed } : {}),
        notes: block.name,
        target_id: point.targetId,
        ...(Object.keys(action).length > 0 ? { action } : {}),
      });
    }
  }

  // The route ends over the base: what the drone does there is `mode_landing` (landing, by default), so it comes
  // down on its base instead of wherever the last target was.
  wp.push({ type: 'waypoint', pos: [base.lat, base.lon, height], notes: RETURN_NOTE });
  blockOf.push(null);

  const task = {
    task_id: `T${number}`,
    name: `${request.name ?? 'automatic'} · ${device.id}`,
    device: device.id,
    action: mode.action,
    depends_on: [],
    params,
    wp,
  };
  return { task, device, height, blockOf };
}
