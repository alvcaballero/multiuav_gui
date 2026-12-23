import { categoryModel } from '../category.js';
import { missionLogger as logger } from '../../common/logger.js';
import { CONFIG_SYMBOLS, usesWaypointSpeed } from './missionSymbols.js';

// ─── ConfigMission symbol → firmware number translation ───────────────────────
//
// CONFIG_SYMBOLS (in mission/missionSymbols.js) maps each CANONICAL SYMBOL (the `key`
// in mission_schema.yaml) to the aerialcore_common/ConfigMission firmware number.
// A symbol absent from that table means this firmware doesn't support the mode.

// symbol → ConfigMission firmware number. Throws if asked for a symbol this family
// doesn't map (should never happen: the catalog is filtered to supported options).
export function toConfigValue(group, symbol) {
  const n = CONFIG_SYMBOLS[group]?.[symbol];
  if (n === undefined) throw new RangeError(`missionEncodeConfig: unmapped symbol ${group}.${symbol}`);
  return n;
}

// Resolves a route attribute (wire number) to its ConfigMission firmware number
// via the catalog symbol: number → symbol (catalog) → number (ConfigMission table).
function configParamFromValue(group, value) {
  const symbol = categoryModel.symbolForValue(group, value);
  if (symbol == null) throw new RangeError(`missionEncodeConfig: no symbol for ${group}=${value}`);
  return toConfigValue(group, symbol);
}

// Defaults come from the mission_schema YAML, resolved per robot category (SSOT).
// task.params overrides any default the user explicitly set.
function extractRouteAttributes(routeAttributes, uavType, vehicleType = null) {
  const restrict = vehicleType ? { vehicleType, allows: () => true } : null;
  const defaults = categoryModel.getAttributesDefaults(uavType, restrict);
  return { ...defaults, ...routeAttributes };
}

// ConfigMission transmits domain values UNCHANGED (no unit transform — this is the
// family's contract). The action gate uses `payload` (number action) vs flag.
function buildWaypointActions(wpAction, categoryActions) {
  const action_array = Array(10).fill(0);
  const param_array = Array(10).fill(0);
  Object.keys(wpAction).forEach((action_val, index) => {
    const found = categoryActions.find((el) => el.name === action_val);
    if (!found) {
      // The category's profile doesn't support this action — surface it instead
      // of silently dropping (e.g. focus/zoom on a non-PSDK robot).
      logger.warn(`missionEncodeConfig: action '${action_val}' not supported by this category, skipping`);
      return;
    }
    action_array[index] = Number(found.id);
    param_array[index] = found.payload != null ? Number(wpAction[action_val]) : 0;
  });
  return { action_array, param_array };
}

function transformWaypoints(waypoints, idle_vel, useWpSpeed, categoryActions) {
  const wp_command = [];
  const yaw_pos = [];
  const speed_pos = [];
  const gimbal_pos = [];
  const action_matrix = [];
  const param_matrix = [];

  for (const item of Object.values(waypoints)) {
    logger.debug(`wp action: ${JSON.stringify(item.action ?? 'no action')}`);

    const pos = {
      latitude: item.pos[0],
      longitude: item.pos[1],
      altitude: item.pos[2],
    };
    // Planners emit explicit nulls for unset fields: check the value, not the key.
    const yaw = item.yaw ?? 0;
    const speed = (useWpSpeed ? item.speed : null) ?? idle_vel;
    const gimbal = item.gimbal ?? 0;

    let action_array = Array(10).fill(0);
    let param_array = Array(10).fill(0);
    if (item.action != null) {
      ({ action_array, param_array } = buildWaypointActions(item.action, categoryActions));
    }

    wp_command.push(pos);
    yaw_pos.push(yaw);
    speed_pos.push(speed);
    gimbal_pos.push(gimbal);
    action_matrix.push(action_array);
    param_matrix.push(param_array);
  }

  return { wp_command, yaw_pos, speed_pos, gimbal_pos, action_matrix, param_matrix };
}

// ─── Public API ───────────────────────────────────────────────────────────────

// Decodes a raw task (see taskGraph.js) into the internal normalized mission format.
// task.uav_type must be present so categoryModel can resolve action IDs.
export function decodeMissionTask(task) {
  const { idle_vel, max_vel, mode_yaw, mode_gimbal, mode_trace, mode_landing, mode_speed } = extractRouteAttributes(
    task.params ?? {},
    task.uav_type,
    task.vehicle_type
  );

  // categoryModel.getActions is synchronous — reads from in-memory YAML
  const categoryActions = categoryModel.getActions({ type: task.uav_type });

  const { wp_command, yaw_pos, speed_pos, gimbal_pos, action_matrix, param_matrix } = transformWaypoints(
    task.wp,
    idle_vel,
    usesWaypointSpeed({ mode_speed }), // wp.speed only counts in mode_speed 1 (WAYPOINT)
    categoryActions
  );

  return {
    waypoint: wp_command,
    maxVel: max_vel,
    idleVel: idle_vel,
    yaw: yaw_pos,
    speed: speed_pos,
    gimbalPitch: gimbal_pos,
    // Modes resolved wire number → catalog symbol → ConfigMission firmware number.
    // Omitted when the profile does not expose that param (e.g. surface profile omits mode_yaw / mode_trace).
    yawMode: mode_yaw != null ? configParamFromValue('mode_yaw', mode_yaw) : undefined,
    traceMode: mode_trace != null ? configParamFromValue('mode_trace', mode_trace) : undefined,
    finishAction: mode_landing != null ? configParamFromValue('mode_landing', mode_landing) : undefined,
    // mode_gimbal has its own scheme (GIMBAL_MODE_*); passed raw until mapped.
    gimbalPitchMode: mode_gimbal,
    commandList: action_matrix,
    commandParameter: param_matrix,
  };
}

// Drops keys whose value is undefined, so a param the profile doesn't expose
// (e.g. max_vel / mode_gimbal on the v1 profile) is OMITTED from the message
// instead of sent as `undefined`.
function omitUndefined(obj) {
  return Object.fromEntries(Object.entries(obj).filter(([, v]) => v !== undefined));
}

// task → aerialcore_common/ConfigMission (ROS1; also multiuav_interfaces/ConfigMission).
export function MissionToRos(task) {
  const {
    waypoint,
    yaw,
    speed,
    gimbalPitch,
    commandList,
    commandParameter,
    maxVel,
    idleVel,
    yawMode,
    traceMode,
    gimbalPitchMode,
    finishAction,
  } = decodeMissionTask(task);

  return omitUndefined({
    type: 'waypoint',
    waypoint,
    radius: 0,
    maxVel,
    idleVel,
    yaw: { data: yaw },
    speed: { data: speed },
    gimbalPitch: { data: gimbalPitch },
    yawMode,
    traceMode,
    gimbalPitchMode,
    finishAction,
    commandList: { data: commandList.flat() },
    commandParameter: { data: commandParameter.flat() },
  });
}

// task → muav_gcs_interfaces/srv/LoadMission (ROS2). Same ConfigMission family
// (missionSymbols maps this serviceType to CONFIG_SYMBOLS), snake_case fields in `request`.
export function MissionToRos2(task) {
  const msg = MissionToRos(task);
  return {
    request: omitUndefined({
      type: 'waypoint',
      waypoint: msg.waypoint,
      radius: msg.radius,
      vel_max: msg.maxVel,
      vel_idle: msg.idleVel,
      yaw: msg.yaw,
      gimbal_pitch: msg.gimbalPitch,
      speed: msg.speed,
      yaw_mode: msg.yawMode,
      trace_mode: msg.traceMode,
      gimbal_pitch_mode: msg.gimbalPitchMode,
      finish_action: msg.finishAction,
      command_list: msg.commandList,
      command_parameter: msg.commandParameter,
    }),
  };
}
