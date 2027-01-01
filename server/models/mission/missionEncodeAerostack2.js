import { AEROSTACK2_SYMBOLS, usesWaypointSpeed } from './missionSymbols.js';
import { haversineMeters } from '../../common/geo.js';
import { ALTITUDE_REF } from './taskGraph.js';
import { FLIGHT_PHASE } from '../../config/status.js';
import { AS2_PLATFORM_STATE } from '../vehicleStates.js';

// ─── task → plan of Aerostack2's mission interpreter (as2_msgs/msg/MissionUpdate) ─────────────
//
// The plan is JSON: `{ target, plan: [{ behavior, method, args }] }`, each behaviour a python module of as2_python_api
// called with `args`. Pure: the caller (aerostack2Link.js) gives where the drone is.
//
// HEIGHTS. A mission's are over the ground of each takeoff; Aerostack2's `z` (go_to, and go_to_gps' `alt`) is over the
// origin of its `earth` frame, which stays where it was in later takeoffs. So the ground where the drone stands NOW, in
// that frame, is added to every waypoint. `takeoff` is the exception: it climbs its `height` from where the drone is.
//
// GROUND AWAY FROM THE ORIGIN'S HEIGHT needs our fix in Aerostack2's `takeoff_plugin_position`: the original ends the
// takeoff when |height - z| < takeoff_threshold, with z over the origin and not over the ground. Without it, standing
// lower the takeoff never ends, and standing higher it ends before it gets there (aerostack2Link fails the task then).

const MIN_TAKEOFF_M = 1.5;
const MIN_FIRST_HEIGHT_M = 1;
const TAKEOFF_SPEED = 1;
const LAND_SPEED = 0.5; // m/s, Aerostack2's own default
const DEFAULT_SPEED = 2; // idle_vel of mission_schema.yaml

/** `action` of MissionUpdate. NEXT_ITEM and the ones the interpreter does not implement are left out; so is START: with
 * an id it does not know it starts the previous mission. */
export const MISSION_UPDATE = Object.freeze({ EXECUTE: 0, LOAD: 1, PAUSE: 3, RESUME: 4, STOP: 5 });

const YAW = AEROSTACK2_SYMBOLS.mode_yaw;
// mission_schema.yaml `mode_yaw` / `mode_landing` values
const YAW_OPTION = Object.freeze({ AUTO: 0, FIXED: 1, WAYPOINT: 3 });
const LANDING = Object.freeze({ NONE: 0, HOME: 1, LAND: 2, FIRST_WAYPOINT: 3 });

const m = (value) => Number(value.toFixed(3));

// What each step must look like when it is done (`check`), so a behaviour Aerostack2 skipped is not taken as flown.
const takeoffStep = (height, ground) => ({
  behavior: 'takeoff',
  args: { height: m(height), speed: TAKEOFF_SPEED },
  check: { kind: 'takeoff', z: ground.z + height, height },
});
const landStep = () => ({ behavior: 'land', args: { speed: LAND_SPEED }, check: { kind: 'land' } });
const goToStep = ({ x, y, z }, speed) => ({
  behavior: 'go_to',
  args: { x: m(x), y: m(y), z: m(z), speed, yaw_mode: YAW.HEADING_MODE_FIXED },
  check: { kind: 'point', x, y, z },
});

/** YawMode and its angle (rad, counterclockwise from east) of the leg arriving at a waypoint. */
function yawOf(mode, wp) {
  if (mode === YAW_OPTION.AUTO) return { yaw_mode: YAW.HEADING_MODE_AUTO };
  if (mode === YAW_OPTION.WAYPOINT && wp.yaw != null) {
    const rad = ((90 - Number(wp.yaw)) * Math.PI) / 180;
    return { yaw_mode: YAW.HEADING_MODE_WAYPOINT_CUSTOM, yaw_angle: Math.atan2(Math.sin(rad), Math.cos(rad)) };
  }
  if (mode === YAW_OPTION.FIXED || mode === YAW_OPTION.WAYPOINT) return { yaw_mode: YAW.HEADING_MODE_FIXED };
  throw new Error(`Aerostack2 has no yaw mode for mode_yaw ${mode}`);
}

/**
 * Where a mission starts: on the ground (it takes off) or already flying.
 * @param {object} state
 * @param {{x:number,y:number,z:number}|null} state.pose - in Aerostack2's `earth` frame; null when it is not fresh
 * @param {string} state.phase - FLIGHT_PHASE
 * @param {number} state.platformState - AS2_PLATFORM_STATE
 * @param {{x:number,y:number,z:number}|null} state.ground - where it last took off
 * @returns {{ takesOff: boolean, ground: {x:number,y:number,z:number} }}
 * @throws {Error} with the reason it cannot start
 */
export function startOf({ pose, phase, platformState, ground }) {
  if (platformState === AS2_PLATFORM_STATE.EMERGENCY) {
    throw new Error(
      'Aerostack2 is in EMERGENCY and takes no orders, not even to land: take the drone over through the autopilot, ' +
        'then restart its platform node'
    );
  }
  if (!pose) {
    throw new Error('No recent local position (self_localization/pose): the heights of the mission cannot be converted');
  }
  if (phase === FLIGHT_PHASE.IN_AIR) {
    if (!ground) throw new Error('The GCS did not see this drone take off, so it does not know its ground: land it first');
    return { takesOff: false, ground };
  }
  if (phase !== FLIGHT_PHASE.ON_GROUND) throw new Error(`The drone is not known to be on the ground nor flying (${phase})`);
  if (platformState !== AS2_PLATFORM_STATE.DISARMED && platformState !== AS2_PLATFORM_STATE.LANDED) {
    throw new Error(
      `The drone is on the ground but Aerostack2 believes it is not (state ${platformState}): it would refuse to take off. ` +
        'Restart its platform node'
    );
  }
  return { takesOff: true, ground: pose };
}

/**
 * @param {object} task - one task of the graph (taskGraph.js), geodetic waypoints
 * @param {object} state - see `startOf`; plus `fix` ({ lat, lon } | null), only to time the first leg
 * @returns {{ steps: object[], ground: object, takesOff: boolean, height: number }} `height`: the first one, over the ground
 */
export function encodeAerostack2Mission(task, state) {
  const wps = Object.values(task.wp ?? {});
  if (wps.length === 0) throw new Error('The mission has no waypoints');
  if ((task.altitude_ref ?? ALTITUDE_REF.RELATIVE) !== ALTITUDE_REF.RELATIVE) {
    throw new Error('Aerostack2 cannot fly heights over the sea: its altitude is over the ellipsoid and the GCS has no geoid');
  }
  const heights = wps.map((wp, i) => {
    if (![0, 1, 2].every((k) => wp.pos?.[k] != null && Number.isFinite(Number(wp.pos[k])))) {
      throw new Error(`Waypoint ${i} has no valid position`);
    }
    const [action] = Object.keys(wp.action ?? {});
    if (action) throw new Error(`Waypoint ${i}: Aerostack2 has no action '${action}'`);
    return Number(wp.pos[2]);
  });
  if (heights[0] < MIN_FIRST_HEIGHT_M) {
    throw new Error(`The first waypoint is ${heights[0]} m over the takeoff: at least ${MIN_FIRST_HEIGHT_M} m is needed`);
  }

  const { takesOff, ground } = startOf(state);
  const { params = {} } = task;
  const speed = Number(params.idle_vel ?? DEFAULT_SPEED);
  const yawMode = Number(params.mode_yaw ?? YAW_OPTION.FIXED);
  const goTo = (i, legSpeed) => ({
    behavior: 'go_to_gps',
    args: {
      lat: Number(wps[i].pos[0]),
      lon: Number(wps[i].pos[1]),
      alt: m(ground.z + heights[i]),
      speed: legSpeed,
      ...yawOf(yawMode, wps[i]),
    },
    check: { kind: 'waypoint', lat: Number(wps[i].pos[0]), lon: Number(wps[i].pos[1]), z: ground.z + heights[i] },
  });

  const steps = takesOff ? [takeoffStep(Math.max(heights[0], MIN_TAKEOFF_M), ground)] : [];
  wps.forEach((wp, i) => {
    const step = goTo(i, Number((usesWaypointSpeed(params) ? wp.speed : null) ?? speed));
    // Seconds the leg takes; the first one, from where the drone is.
    const from = i === 0 ? state.fix : steps.at(-1).check;
    const legS = from ? haversineMeters(from.lat, from.lon, step.check.lat, step.check.lon) / step.args.speed : 0;
    steps.push({ ...step, check: { ...step.check, wp: i, legS } });
  });

  const landing = Number(params.mode_landing ?? LANDING.LAND);
  if (landing === LANDING.HOME) {
    // The last takeoff, not Aerostack2's own `rtl`, which goes to the origin of its map.
    steps.push(goToStep({ ...ground, z: ground.z + Math.max(heights[0], heights.at(-1)) }, speed), landStep());
  } else if (landing === LANDING.LAND) steps.push(landStep());
  else if (landing === LANDING.FIRST_WAYPOINT) steps.push(goTo(0, speed));
  else if (landing !== LANDING.NONE) throw new Error(`Aerostack2 has no end of mission for mode_landing ${landing}`);

  return { steps, ground, takesOff, height: Math.max(heights[0], MIN_TAKEOFF_M) };
}

/** Lands where it is. */
export const landSteps = () => [landStep()];

/** Climbs to `height` over its last takeoff if it flies lower, goes over it and lands. */
export function homeSteps({ pose, ground, height = MIN_TAKEOFF_M }, speed = DEFAULT_SPEED) {
  const z = Math.max(pose.z, ground.z + height);
  const climb = z - pose.z > 0.5 ? [goToStep({ ...pose, z }, speed)] : [];
  return [...climb, goToStep({ ...ground, z }, speed), landStep()];
}

// Its python hands the numbers to ROS messages, which refuse an int in a float field: `5` must travel as `5.0`. The
// yaw mode is the other way round (uint8).
const INTEGER_ARGS = new Set(['yaw_mode']);
const literal = (key, value) =>
  Number.isInteger(value) && !INTEGER_ARGS.has(key) ? value.toFixed(1) : JSON.stringify(value);

/** The plan as the interpreter reads it. Refuses what would raise in its callback: that kills the node. */
export function planJson(target, steps) {
  const items = steps.map(({ behavior, args }) => {
    const entries = Object.entries(args).map(([key, value]) => {
      if (!Number.isFinite(value)) throw new Error(`Aerostack2 plan: ${behavior}.${key} is not a number`);
      return `${JSON.stringify(key)}: ${literal(key, value)}`;
    });
    return `{"behavior": ${JSON.stringify(behavior)}, "method": "__call__", "args": {${entries.join(', ')}}}`;
  });
  return `{"target": ${JSON.stringify(target)}, "plan": [${items.join(', ')}]}`;
}

/**
 * Order of aerostack2Link → as2_msgs/msg/MissionUpdate.
 * @param {{ droneId: string, missionId: number, action: number, steps?: object[] }} order
 */
export function toMissionUpdate({ droneId, missionId, action, steps }) {
  return {
    drone_id: droneId,
    mission_id: missionId,
    item_id: 0,
    action,
    mission: steps ? planJson(droneId, steps) : '',
  };
}
