// --- Device status ---
export const DEVICE_STATUS = Object.freeze({
  ONLINE: 'online',
  OFFLINE: 'offline',
});

// --- Mission request / Mission / Task status ---
// A request ends when it has a plan or when it is known that it will not have one: what happens to the flight is the
// mission's status.
export const REQUEST_STATUS = Object.freeze({
  PLANNING: 'planning', // sent to the planner, waiting for its plan
  PLANNED: 'planned', // it has a plan
  REFUSED: 'refused', // never reached a planner: unknown type, no planner, no device available
  ERROR: 'error', // the planner failed, did not answer, or gave a plan that cannot be flown
});

// Who asked for a mission (`requestedBy` of a request). Everyone sends an id of their own, so the id does not tell.
export const REQUESTED_BY = Object.freeze({
  EXTERNAL: 'external', // another system (ExtApp), which is told how its mission goes. It does not say so: the default
  OPERATOR: 'operator', // the planning page
  AGENT: 'agent', // an LLM agent, through the MCP
});

// A takeoff still to happen: a plan with a date, or one waiting for a person (MissionSchedule).
export const SCHEDULE_STATUS = Object.freeze({
  PLANNING: 'planning', // its plan (the first one, or a new one) is being computed
  SCHEDULED: 'scheduled', // waiting for the notice before its date
  AWAITING_CONFIRMATION: 'awaiting_confirmation',
  CONFIRMED: 'confirmed', // by a person, or by `autoLaunch` (then `confirmedAt` is null)
  LAUNCHING: 'launching',
  LAUNCHED: 'launched',
  MISSED: 'missed',
  CANCELLED: 'cancelled',
  ERROR: 'error',
});

// What can still be edited or cancelled. `launching` is alive too, but nobody can stop it any more.
export const SCHEDULE_OPEN_STATUS = Object.freeze([
  SCHEDULE_STATUS.PLANNING,
  SCHEDULE_STATUS.SCHEDULED,
  SCHEDULE_STATUS.AWAITING_CONFIRMATION,
  SCHEDULE_STATUS.CONFIRMED,
]);

// `automatic`: it comes from a mission request (ExtApp is told how it goes); `scheduled`: a person scheduled a plan.
export const SCHEDULE_TRIGGER = Object.freeze({ SCHEDULED: 'scheduled', AUTOMATIC: 'automatic' });

export const MISSION_STATUS = Object.freeze({
  INIT: 'init',
  RUNNING: 'running',
  COMPLETED: 'finish', // UAV finished but files not yet downloaded
  COMPLETED_WITH_ERRORS: 'finish_errors', // active routes finished, but some route errored (never flew)
  END: 'done', // UAV finished and files downloaded
  CANCELLED: 'cancelled',
  ERROR: 'error',
});

export const TASK_STATUS = Object.freeze({
  INIT: 'init', // created, waiting for its dependencies
  LOADED: 'loaded',
  COMMANDED: 'commanded',
  RUNNING: 'running',
  COMPLETED: 'complete', // device reached the last waypoint (satisfies dependents)
  END: 'end', // UAV finished and files downloaded
  CANCELLED: 'cancelled',
  ERROR: 'error',
  SKIPPED: 'skipped', // never ran: an upstream dependency failed or was cancelled
});

// What the operator ORDERED on a task or mission (models/mission/missionControl.js), apart from `status`.
// null = no order. `paused` only once telemetry showed it; an order not obeyed stays in its -ing state.
export const CONTROL_STATE = Object.freeze({
  PAUSING: 'pausing',
  PAUSED: 'paused',
  RESUMING: 'resuming',
  ABORTING: 'aborting',
});

// `on_failure` of a mission, which a task may override: what to do when a task that flew fails (missionFailure.js).
export const ON_FAILURE = Object.freeze({
  CONTINUE: 'continue',
  ABORT_ALL: 'abort_all',
  ASK: 'ask',
  REASSIGN: 'reassign',
});
export const DEFAULT_ON_FAILURE = ON_FAILURE.ASK;

// Missions that are still "alive" (not in a terminal state). A re-sent external
// request whose mission is in one of these is a duplicate; anything else (cancelled/error/
// finished) is terminal and a re-send is treated as a fresh attempt.
export const MISSION_ALIVE_STATUS = Object.freeze([MISSION_STATUS.INIT, MISSION_STATUS.RUNNING]);

// A task holding its device: loaded on it or flying. The task graph guarantees at
// most one per device, which is what lets a device-only ROS signal resolve its task.
// Why an `init` task with a battery wait has not taken off yet (MissionTask.waitState). Mirrored by the client in
// common/util/styles/missionStatus.js.
export const TAKEOFF_WAIT = Object.freeze({
  BATTERY: 'battery', // below the level it waits for
  DEVICE: 'device', // offline, busy, armed, no home, or still being checked
  READY: 'ready', // only the operator's "Continue" sends it
  COUNTDOWN: 'countdown', // takes off at `takeoffAt` unless paused or cancelled
});

export const TASK_ACTIVE_STATUS =Object.freeze([TASK_STATUS.LOADED, TASK_STATUS.COMMANDED, TASK_STATUS.RUNNING]);

// A task that will never change again on its own; the mission is over once every
// task is in one of these.
export const TASK_TERMINAL_STATUS = Object.freeze([
  TASK_STATUS.COMPLETED,
  TASK_STATUS.END,
  TASK_STATUS.CANCELLED,
  TASK_STATUS.ERROR,
  TASK_STATUS.SKIPPED,
]);

// Terminal tasks that never flew to completion: they make a finished mission "with errors".
export const TASK_FAILED_STATUS = Object.freeze([TASK_STATUS.CANCELLED, TASK_STATUS.ERROR, TASK_STATUS.SKIPPED]);

// --- What a device is and what talks to it (docs/decisions/vehicle-platforms.md) ---
// How a vehicle moves: what its missions can contain. An interface lists the ones it can serve
// (`vehicleTypes`); a device model will declare the one it is.
export const VEHICLE_TYPE = Object.freeze({
  MULTIROTOR: 'multirotor',
  FIXED_WING: 'fixed_wing',
  VTOL: 'vtol',
  FLAPPING_WING: 'flapping_wing', // ornithopter: flies forward like a fixed wing, cannot hover
  USV: 'usv', // surface vessel
  UGV: 'ugv', // ground vehicle
});

// The software that runs the vehicle. An interface lists the ones it drives correctly
// (`firmwares`): one for a firmware-specific bridge (DJI OSDK, uXRCE-DDS, a MAVLink dialect), several
// for one that only translates (mavros is MAVLink in ROS: PX4 and ArduPilot alike). Which one a
// vehicle actually runs is a fact of its device model / the device (F2), not of the interface.
export const FIRMWARE = Object.freeze({
  DJI: 'dji',
  PX4: 'px4',
  ARDUPILOT: 'ardupilot',
  NAV2: 'nav2', // ROS 2 navigation stack of a ground robot: no autopilot
  CUSTOM: 'custom', // its own controller, no known family (sjtu_drone: a Gazebo plugin with its PIDs)
});

// Who the GCS talks to (`control`). Informative only: what a companion enables is already derived
// from the endpoints, so nothing may branch on it.
export const INTERFACE_CONTROL = Object.freeze({
  AUTOPILOT: 'autopilot', // straight to the flight controller (MAVLink, uXRCE-DDS)
  COMPANION: 'companion', // a program on board in between (DJI OSDK/PSDK node, mavros, a bridge)
});

// --- Canonical vehicle state ---
// The GCS vocabulary: every decoder translates its message's own codes into these, so no
// consumer ever compares against a firmware's label. Three independent axes; UNKNOWN means
// "the source says nothing", OTHER means "it says something the GCS does not tell apart".
// The firmware's raw code travels next to the canonical value for debugging.
export const ARM_STATE = Object.freeze({
  ARMED: 'ARMED',
  DISARMED: 'DISARMED',
  UNKNOWN: 'UNKNOWN',
});

// Where the vehicle is, regardless of who flies it.
export const FLIGHT_PHASE = Object.freeze({
  ON_GROUND: 'ON_GROUND',
  TAKEOFF: 'TAKEOFF',
  IN_AIR: 'IN_AIR',
  LANDING: 'LANDING',
  UNKNOWN: 'UNKNOWN',
});

// How a VTOL is flying: on its lift rotors (MC) or on its wing (FW), or switching. A fourth axis,
// only a VTOL has it: a decoder writes it only when the vehicle reports one, never for a multirotor.
export const VTOL_STATE = Object.freeze({
  MC: 'MC',
  FW: 'FW',
  TRANSITION_TO_FW: 'TRANSITION_TO_FW',
  TRANSITION_TO_MC: 'TRANSITION_TO_MC',
  UNKNOWN: 'UNKNOWN',
});

// How good the satellite fix is (`attributes.gps.fix`), worst to best. A decoder leaves it out when the
// message says nothing about it (DJI's NavSatFix never fills `status`): absent, not UNKNOWN.
export const GPS_FIX = Object.freeze({
  NO_GPS: 'NO_GPS', // no receiver connected
  NO_FIX: 'NO_FIX', // no position (a time-only fix included)
  DEAD_RECKONING: 'DEAD_RECKONING', // a position extrapolated without satellites
  FIX_2D: 'FIX_2D',
  FIX: 'FIX', // there is a fix, the message does not say 2D or 3D (NavSatFix)
  FIX_3D: 'FIX_3D',
  DGPS: 'DGPS', // differential / satellite-based corrections (SBAS)
  GBAS: 'GBAS', // ground-based corrections, kind not told (NavSatFix)
  RTK_FLOAT: 'RTK_FLOAT',
  RTK_FIXED: 'RTK_FIXED',
  PPP: 'PPP',
  STATIC: 'STATIC', // a base station
  UNKNOWN: 'UNKNOWN', // a code the GCS does not know
});

// How the vehicle is being flown. Deliberately coarser than any firmware's mode list.
export const FLIGHT_MODE = Object.freeze({
  MANUAL: 'MANUAL', // pilot commands the attitude/rates directly
  ASSISTED: 'ASSISTED', // pilot flies, the autopilot stabilises (altitude/position hold)
  HOLD: 'HOLD',
  MISSION: 'MISSION',
  TAKEOFF: 'TAKEOFF',
  LAND: 'LAND',
  RTL: 'RTL',
  AUTO_OTHER: 'AUTO_OTHER', // autonomous behaviour the GCS does not tell apart (orbit, follow…)
  OFFBOARD: 'OFFBOARD', // an external computer (companion/GCS) sends the setpoints
  EMERGENCY: 'EMERGENCY', // flight termination
  OTHER: 'OTHER',
  UNKNOWN: 'UNKNOWN',
});

// Who is in control, derived from the mode: one value stored, nothing to keep consistent.
export const CONTROL_LEVEL = Object.freeze({
  MANUAL: 'MANUAL',
  ASSISTED: 'ASSISTED',
  AUTO: 'AUTO', // the autopilot's own logic
  EXTERNAL: 'EXTERNAL', // an external computer
  UNKNOWN: 'UNKNOWN',
});

const MODE_CONTROL = Object.freeze({
  [FLIGHT_MODE.MANUAL]: CONTROL_LEVEL.MANUAL,
  [FLIGHT_MODE.ASSISTED]: CONTROL_LEVEL.ASSISTED,
  [FLIGHT_MODE.HOLD]: CONTROL_LEVEL.AUTO,
  [FLIGHT_MODE.MISSION]: CONTROL_LEVEL.AUTO,
  [FLIGHT_MODE.TAKEOFF]: CONTROL_LEVEL.AUTO,
  [FLIGHT_MODE.LAND]: CONTROL_LEVEL.AUTO,
  [FLIGHT_MODE.RTL]: CONTROL_LEVEL.AUTO,
  [FLIGHT_MODE.AUTO_OTHER]: CONTROL_LEVEL.AUTO,
  [FLIGHT_MODE.OFFBOARD]: CONTROL_LEVEL.EXTERNAL,
  [FLIGHT_MODE.EMERGENCY]: CONTROL_LEVEL.UNKNOWN, // terminated: nobody is flying it
  [FLIGHT_MODE.OTHER]: CONTROL_LEVEL.UNKNOWN,
  [FLIGHT_MODE.UNKNOWN]: CONTROL_LEVEL.UNKNOWN,
});

export const controlLevelOf = (mode) => MODE_CONTROL[mode] ?? CONTROL_LEVEL.UNKNOWN;

// What the vehicle answered to a command (an ack), in the GCS vocabulary like the axes above.
export const COMMAND_RESULT = Object.freeze({
  ACCEPTED: 'ACCEPTED', // accepted and executed
  REJECTED: 'REJECTED', // temporarily: retrying later may work
  DENIED: 'DENIED', // permanently
  UNSUPPORTED: 'UNSUPPORTED',
  FAILED: 'FAILED', // accepted, executed, and it failed
  IN_PROGRESS: 'IN_PROGRESS', // not an answer yet: more acks follow
  CANCELLED: 'CANCELLED',
  UNKNOWN: 'UNKNOWN',
});

// Who holds the vehicle's control authority, as the vehicle itself reports it (DJI control_mode).
// Not derived from the mode: during a paused DJI mission the mode says little, the authority is the fact.
export const CONTROL_SOURCE = Object.freeze({
  PILOT: 'PILOT', // the remote controller
  MOBILE_APP: 'MOBILE_APP', // an app on the RC's phone/tablet (DJI MSDK)
  ONBOARD: 'ONBOARD', // the onboard computer the GCS talks to (DJI PSDK/OSDK)
  UNKNOWN: 'UNKNOWN',
});

// Where the mission the vehicle runs ON ITS OWN is (DJI WaypointV2 state push). Not the GCS task status:
// a task is the GCS's view, this is what the autopilot says about the mission it holds.
export const MISSION_EXEC_STATE = Object.freeze({
  IDLE: 'IDLE', // no mission running
  PREPARED: 'PREPARED', // uploaded, not started
  STARTING: 'STARTING', // heading to the first waypoint
  RUNNING: 'RUNNING',
  PAUSED: 'PAUSED',
  RESUMING: 'RESUMING', // leaving the pause
  EXITING: 'EXITING',
  UNKNOWN: 'UNKNOWN',
});

// What happened to the mission the vehicle runs (DJI WaypointV2 event push).
export const MISSION_EVENT = Object.freeze({
  INTERRUPTED: 'INTERRUPTED', // paused by something other than the GCS (the RC)
  RESUMED: 'RESUMED',
  STOPPED: 'STOPPED', // ended before its last waypoint, or by a stop: see MISSION_STOP_REASON
  WP_REACHED: 'WP_REACHED',
  FINISHED: 'FINISHED',
  AVOIDING_OBSTACLE: 'AVOIDING_OBSTACLE',
  OTHER: 'OTHER',
});

// Why the vehicle stopped its mission (MISSION_EVENT.STOPPED).
export const MISSION_STOP_REASON = Object.freeze({
  COMPLETED: 'COMPLETED',
  USER: 'USER', // a stop asked from outside (the GCS, an app)
  MOTORS_STARTING: 'MOTORS_STARTING', // the route was asked while the motors were starting on the ground
  TAKEOFF_TIMEOUT: 'TAKEOFF_TIMEOUT',
  TAKEOFF_ALTITUDE: 'TAKEOFF_ALTITUDE', // the auto takeoff did not reach its height
  TAKEOFF_ABNORMAL: 'TAKEOFF_ABNORMAL',
  PREEMPTED: 'PREEMPTED', // a task of higher priority took over: joystick control from the onboard computer
  PATH_PLANNING: 'PATH_PLANNING', // the route could not be planned
  UNKNOWN: 'UNKNOWN',
});

/** True when something other than the pilot's sticks is flying: the autopilot or an external computer. */
export const isAutonomous = (mode) => {
  const level = controlLevelOf(mode);
  return level === CONTROL_LEVEL.AUTO || level === CONTROL_LEVEL.EXTERNAL;
};

// --- PX4 command maps ---
const vehicleCommands = {
  0: 'CUSTOM_0 (Test command)',
  1: 'CUSTOM_1 (Test command)',
  2: 'CUSTOM_2 (Test command)',
  16: 'NAV_WAYPOINT (Navigate to MISSION)',
  17: 'NAV_LOITER_UNLIM (Loiter unlimited)',
  18: 'NAV_LOITER_TURNS (Loiter for X turns)',
  19: 'NAV_LOITER_TIME (Loiter for time)',
  20: 'NAV_RETURN_TO_LAUNCH (RTL)',
  21: 'NAV_LAND (Land at location)',
  22: 'NAV_TAKEOFF (Takeoff)',
  23: 'NAV_PRECLAND (Precision Land)',
  34: 'DO_ORBIT',
  35: 'DO_FIGUREEIGHT',
  80: 'NAV_ROI (Region of Interest)',
  81: 'NAV_PATHPLANNING',
  84: 'NAV_VTOL_TAKEOFF',
  85: 'NAV_VTOL_LAND',
  176: 'DO_SET_MODE',
  177: 'DO_JUMP',
  178: 'DO_CHANGE_SPEED',
  179: 'DO_SET_HOME',
  180: 'DO_SET_PARAMETER',
  181: 'DO_SET_RELAY',
  182: 'DO_REPEAT_RELAY',
  184: 'DO_REPEAT_SERVO',
  185: 'DO_FLIGHTTERMINATION',
  186: 'DO_CHANGE_ALTITUDE',
  187: 'DO_SET_ACTUATOR',
  189: 'DO_LAND_START',
  191: 'DO_GO_AROUND',
  192: 'DO_REPOSITION',
  193: 'DO_PAUSE_CONTINUE',
  200: 'DO_CONTROL_VIDEO',
  201: 'DO_SET_ROI',
  203: 'DO_DIGICAM_CONTROL',
  205: 'DO_MOUNT_CONTROL',
  206: 'DO_SET_CAM_TRIGG_DIST',
  207: 'DO_FENCE_ENABLE',
  208: 'DO_PARACHUTE',
  209: 'DO_MOTOR_TEST',
  210: 'DO_INVERTED_FLIGHT',
  211: 'DO_GRIPPER',
  214: 'DO_SET_CAM_TRIGG_INTERVAL',
  220: 'DO_MOUNT_CONTROL_QUAT',
  240: 'DO_LAST',
  241: 'PREFLIGHT_CALIBRATION',
  242: 'PREFLIGHT_SET_SENSOR_OFFSETS',
  243: 'PREFLIGHT_UAVCAN',
  245: 'PREFLIGHT_STORAGE',
  246: 'PREFLIGHT_REBOOT_SHUTDOWN',
  260: 'OBLIQUE_SURVEY',
  262: 'DO_SET_STANDARD_MODE',
  283: 'GIMBAL_DEVICE_INFORMATION',
  300: 'MISSION_START',
  310: 'ACTUATOR_TEST',
  311: 'CONFIGURE_ACTUATOR',
  400: 'COMPONENT_ARM_DISARM',
  401: 'RUN_PREARM_CHECKS',
  420: 'INJECT_FAILURE',
  500: 'START_RX_PAIR',
  512: 'REQUEST_MESSAGE',
  521: 'REQUEST_CAMERA_INFORMATION',
  530: 'SET_CAMERA_MODE',
  531: 'SET_CAMERA_ZOOM',
  532: 'SET_CAMERA_FOCUS',
  1000: 'DO_GIMBAL_MANAGER_PITCHYAW',
  1001: 'DO_GIMBAL_MANAGER_CONFIGURE',
  2000: 'IMAGE_START_CAPTURE',
  2003: 'DO_TRIGGER_CONTROL',
  2500: 'VIDEO_START_CAPTURE',
  2501: 'VIDEO_STOP_CAPTURE',
  2510: 'LOGGING_START',
  2511: 'LOGGING_STOP',
  2600: 'CONTROL_HIGH_LATENCY',
  3000: 'DO_VTOL_TRANSITION',
  3001: 'ARM_AUTHORIZATION_REQUEST',
  30001: 'PAYLOAD_PREPARE_DEPLOY',
  30002: 'PAYLOAD_CONTROL_DEPLOY',
  42006: 'FIXED_MAG_CAL_YAW',
  42600: 'DO_WINCH',
  43003: 'EXTERNAL_POSITION_ESTIMATE',
  43004: 'EXTERNAL_WIND_ESTIMATE',
};

// Función para obtener comando por ID
export function getVehicleCommand(cmd) {
  return vehicleCommands[cmd] || 'Unknown command';
}
