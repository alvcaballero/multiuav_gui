// The manoeuvres the GCS proposes to a vehicle stopped by an obstacle, and the checks of each. Pure: the state is
// gathered by obstacleAssist.js. Frames as in obstacleGeometry.js. There is no manoeuvre backwards nor down.
import { relativeTarget } from '../commands/vehicleCommand.js';
import { toLocal, horizontal, distanceToPath } from './obstacleGeometry.js';

export const MANOEUVRE = Object.freeze({
  WAIT: 'wait',
  CLIMB: 'climb',
  SIDESTEP_LEFT: 'sidestep_left',
  SIDESTEP_RIGHT: 'sidestep_right',
  SKIP_WAYPOINT: 'skip_waypoint',
  ABORT: 'abort',
});

/** The ones that move the vehicle: the side whose sensor must see the way, and the body step. */
export const MOVES = Object.freeze({
  [MANOEUVRE.CLIMB]: { side: 'up', step: (l) => ({ dx: 0, dy: 0, dz: l.climbM }) },
  [MANOEUVRE.SIDESTEP_LEFT]: { side: 'left', step: (l) => ({ dx: 0, dy: -l.stepM, dz: 0 }) },
  [MANOEUVRE.SIDESTEP_RIGHT]: { side: 'right', step: (l) => ({ dx: 0, dy: l.stepM, dz: 0 }) },
});

// GPS noise: smaller differences are not "getting closer"
const NOISE_M = 0.5;

const round = (v) => Math.round(v * 10) / 10;

/** Where a move would end: the same computation the command encoder does. */
export function targetOf(vehicle, step) {
  const { latitude, longitude, altitude } = relativeTarget({ ...vehicle, course: vehicle.heading }, step);
  return { latitude, longitude, altitude };
}

const pass = (name, detail) => ({ name, ok: true, detail });
const fail = (name, detail) => ({ name, ok: false, detail });
/** Could not be checked: a warning, not a refusal. */
const unknown = (name, detail) => ({ name, ok: null, detail });

function sensorChecks({ sensors, lidar }, side, stepM, limits) {
  const reading = sensors[side];
  if (reading?.distanceM == null) return [fail('sensor', `no data from the ${side} sensor`)];
  if (reading.ageMs > limits.sensorMaxAgeMs) {
    return [fail('sensor', `the ${side} sensor reading is ${reading.ageMs} ms old (limit ${limits.sensorMaxAgeMs})`)];
  }
  const needed = stepM + limits.sensorMarginM;
  const checks = [pass('sensor', `${side}: ${reading.distanceM} m, ${reading.ageMs} ms ago`)];
  // The lidar only ever refuses: it never makes a silent sensor good.
  const seen = [reading.distanceM, lidar?.[side]].filter((d) => d != null);
  const free = Math.min(...seen);
  checks.push(
    free > needed
      ? pass('free_distance', `${free} m free, ${needed} m needed`)
      : fail('free_distance', `${free} m free on the ${side} side, ${needed} m needed`)
  );
  return checks;
}

function boundChecks({ vehicle, block }, target, type, limits) {
  const checks = [];
  if (type === MANOEUVRE.CLIMB) {
    const home = vehicle.homeAltitude;
    if (home == null) checks.push(fail('height', 'no home altitude: the height cannot be bounded'));
    else if (target.altitude - home > limits.maxHeightM) {
      checks.push(fail('height', `would be ${round(target.altitude - home)} m over home (limit ${limits.maxHeightM})`));
    } else checks.push(pass('height', `${round(target.altitude - home)} m over home`));
  }
  if (block?.start) {
    const climbed = target.altitude - block.start.altitude;
    const offset = horizontal(toLocal(block.start, target));
    if (climbed > limits.maxClimbM) {
      checks.push(fail('offset', `${round(climbed)} m above where it was blocked (limit ${limits.maxClimbM})`));
    } else if (offset > limits.maxOffsetM) {
      checks.push(fail('offset', `${round(offset)} m from where it was blocked (limit ${limits.maxOffsetM})`));
    } else checks.push(pass('offset', `${round(offset)} m aside, ${round(climbed)} m up from the block`));
  }
  return checks;
}

// `catalog`: [{ name, latitude, longitude, radiusM, heightM }], vertical cylinders standing on the ground. The height
// over the ground is taken as height over home.
function catalogCheck({ vehicle, catalog }, target, limits) {
  if (catalog == null) return unknown('catalog', 'the obstacle catalog could not be read');
  const height = vehicle.homeAltitude == null ? null : vehicle.altitude - vehicle.homeAltitude;
  const warnings = [];
  for (const o of catalog) {
    const center = { ...toLocal(vehicle, o), z: 0 };
    const reach = o.radiusM + limits.obstacleClearanceM;
    const now = horizontal(center);
    const end = { ...toLocal(vehicle, target), z: 0 };
    const closest = distanceToPath({ x: 0, y: 0, z: 0 }, end, [center]);
    if (closest >= reach) continue;
    if (height != null && o.heightM != null && height > o.heightM + limits.obstacleClearanceM) continue;
    if (closest < now - NOISE_M) {
      return fail('catalog', `passes ${round(closest)} m from the axis of ${o.name} (needs ${round(reach)})`);
    }
    warnings.push(`inside the footprint of ${o.name}: only the onboard sensors protect there`);
  }
  return warnings.length ? unknown('catalog', warnings.join('; ')) : pass('catalog', 'clear of catalog obstacles');
}

// `others`: [{ name, path: [{ x, y, z|null }] }] local to this vehicle; z null = height unknown, compared flat.
function separationCheck({ vehicle, others }, target, limits) {
  const end = { ...toLocal(vehicle, target), z: target.altitude - vehicle.altitude };
  const start = { x: 0, y: 0, z: 0 };
  const flat = (p) => ({ x: p.x, y: p.y, z: 0 });
  let warning = null;
  for (const { name, path } of others) {
    if (!path.length) continue;
    const known = path.every((p) => p.z != null);
    const [a, b, line] = known ? [start, end, path] : [flat(start), flat(end), path.map(flat)];
    const distance = distanceToPath(a, b, line);
    if (distance >= limits.separationM) continue;
    const now = distanceToPath(a, a, line);
    const message = `${round(distance)} m from ${name} or its remaining route (limit ${limits.separationM} m)`;
    if (distance < now - NOISE_M) return fail('separation', message);
    warning = `${message}; the move does not get closer`;
  }
  return warning ? unknown('separation', warning) : pass('separation', 'clear of other vehicles and their routes');
}

// `terrain`: clearance over the ground along the move, per manoeuvre type ({ clearanceM } | { reason })
function terrainCheck({ terrain, minTerrainClearanceM }, type) {
  if (type === MANOEUVRE.CLIMB) return pass('terrain', 'it only climbs');
  const known = terrain?.[type];
  if (known?.clearanceM == null) {
    return unknown('terrain', `terrain was NOT checked: ${known?.reason ?? 'no elevation data'}`);
  }
  return known.clearanceM < minTerrainClearanceM
    ? fail('terrain', `${round(known.clearanceM)} m over the terrain (minimum ${minTerrainClearanceM})`)
    : pass('terrain', `${round(known.clearanceM)} m over the terrain`);
}

function build(type, checks, extra = {}) {
  const refused = checks.filter((c) => c.ok === false);
  return {
    type,
    valid: refused.length === 0,
    reason: refused.length ? refused.map((c) => c.detail).join('; ') : null,
    target: null,
    moveRelative: null,
    checks,
    warnings: checks.filter((c) => c.ok === null).map((c) => c.detail),
    ...extra,
  };
}

const problemsAs = (name, problem) => (problem ? [fail(name, problem)] : []);

/**
 * @param {object} state
 *  - `flightProblem`: why the task cannot be manoeuvred at all (not in flight, aborting) or null
 *  - `blockProblem`: why it is not blocked, or null
 *  - `moveProblem`: why this vehicle may not be moved now (not a multirotor, not holding, stale telemetry...) or null
 *  - `vehicle`: { latitude, longitude, altitude AMSL, heading, homeAltitude|null }
 *  - `sensors` { side: { distanceM, ageMs } }, `lidar` sectors|null, `catalog`, `others`, `terrain`, `block`
 *  - `attemptsLeft`, `abortCommand`, `resumable`, `minTerrainClearanceM`
 * @returns {object[]} every manoeuvre, the refused ones with their reason
 */
export function evaluateManoeuvres(state, limits) {
  const common = [
    ...problemsAs('flight', state.flightProblem),
    ...problemsAs('blocked', state.blockProblem),
    ...(state.attemptsLeft > 0 ? [] : [fail('attempts', 'no attempts left for this block')]),
  ];

  const moving = Object.entries(MOVES).map(([type, { side, step }]) => {
    const moveRelative = step(limits);
    const checks = [...common, ...problemsAs('holding', state.moveProblem)];
    // Without a pose there is no target to check
    if (state.moveProblem) return build(type, checks);
    const target = targetOf(state.vehicle, moveRelative);
    const stepM = Math.abs(moveRelative.dy || moveRelative.dz);
    checks.push(
      ...sensorChecks(state, side, stepM, limits),
      ...boundChecks(state, target, type, limits),
      catalogCheck(state, target, limits),
      terrainCheck(state, type),
      separationCheck(state, target, limits)
    );
    const built = build(type, checks, { target, moveRelative, side, stepM, speedMs: limits.speedMs });
    built.warnings.push('the autopilot flies this move: an avoidance that lives in the mission program does not');
    if (!state.resumable) built.warnings.push('this device cannot resume its mission afterwards');
    return built;
  });

  return [
    build(MANOEUVRE.WAIT, [...common]),
    ...moving,
    build(MANOEUVRE.SKIP_WAYPOINT, [
      fail('command', 'no interface has a command to change the current waypoint of the vehicle'),
    ]),
    build(MANOEUVRE.ABORT, [
      ...problemsAs('flight', state.flightProblem),
      ...(state.abortCommand ? [] : [fail('command', 'this device has no command to abort from the GCS')]),
    ]),
  ];
}
