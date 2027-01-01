import { getDatetime, round } from '../common/utils.js';
import { getVehicleCommand, MISSION_EVENT, MISSION_EXEC_STATE } from '../config/status.js';
import {
  px4ArmState,
  px4FlightMode,
  px4FlightPhase,
  px4CommandResult,
  djiFlightStatus,
  djiFlightMode,
  djiControlMode,
  djiWaypointV2State,
  djiWaypointV2Event,
  djiWaypointV2StopReason,
  mavlinkArmState,
  mavlinkFlightMode,
  mavlinkVtolState,
  mavlinkGpsFix,
  px4GpsFix,
  djiGpsFix,
  navSatFix,
  aerostack2Platform,
  aerostack2MissionExecState,
} from './vehicleStates.js';
import { PlannedTrajectorySchema, TRAJECTORY_MAX_POINTS } from '../schemas/zod/positions.js';

// ROS message -> internal telemetry patch (`TelemetryPatch`, models/positions/positionReducers.js).
//
// A decoder is picked by (slot, messageType): the slot is the key under `subscribers` in
// devices_msg.yaml and the messageType is what that entry declares. What differs between
// CATEGORIES (a scale, a unit, an offset) is NOT code: it is a param on the category's own
// subscriber entry, and arrives here as `params`. Never branch on the category name.
//
//   battery.scale        multiplier that turns `percentage` into percent (default 1)
//   gimbal.unit          'rad' converts the angles to degrees (default: already degrees)
//   imu.heading_offset   degrees added to the yaw to get the course (default 90)
//   attribute            name under `position.attributes` where that source keeps its own last fix (default: the slot)
//   altitude_datum       what the altitude is measured from when it is not the sea (`ellipsoid`)
//   priority, fresh_ms  a slot that carries lat/lon next to another one (DJI position / position_rtk):
//                        the higher priority wins while it is fresher than `fresh_ms` (see positionReducers.js)

const toDeg = (rad) => (rad * 180) / Math.PI;
const norm3 = ({ x, y, z }) => Math.sqrt(x * x + y * y + z * z);

const ANY = '*';
const decoders = new Map(); // `${slot}|${messageType}` -> ({ msg, deviceId, params }) => patch | null
const keyOf = (slot, msgType) => `${slot}|${msgType}`;

function register(slot, msgTypes, decode) {
  for (const msgType of [msgTypes].flat()) {
    const key = keyOf(slot, msgType);
    if (decoders.has(key)) throw new Error(`msgDecode: duplicate decoder for ${key}`);
    decoders.set(key, decode);
  }
}

// Declared in devices_msg.yaml on purpose, but nothing consumes it: say so instead of
// leaving a hole that looks like a typo.
const ignore = (slot, msgTypes) => register(slot, msgTypes, () => null);

/**
 * slot → the concrete msgTypes it decodes (an explicit `ignore` included). A wildcard slot
 * (registered with ANY) accepts any type, so it contributes no concrete type here.
 * @returns {Map<string, string[]>}
 */
export function decodableMsgTypes() {
  const out = new Map();
  for (const key of decoders.keys()) {
    const [slot, msgType] = key.split('|');
    if (msgType === ANY) continue;
    (out.get(slot) ?? out.set(slot, []).get(slot)).push(msgType);
  }
  return out;
}

/** True when (slot, msgType) has a decoder, an explicit `ignore` included. */
export function hasDecoder(slot, msgType) {
  return decoders.has(keyOf(slot, msgType)) || decoders.has(keyOf(slot, ANY));
}

/**
 * @param {object} ctx
 * @param {object} ctx.msg - ROS message as rosbridge delivers it
 * @param {number|string} ctx.deviceId
 * @param {string} ctx.type - subscriber slot (`position`, `battery`, ...)
 * @param {string} ctx.msgType - messageType declared by the category for that slot
 * @param {object} [ctx.params] - the category's subscriber entry (scale, unit, heading_offset, ...)
 * @returns {object|null} a TelemetryPatch, or null when there is nothing to apply
 */
export function decodeMsg({ msg, deviceId, type, msgType, params = {} }) {
  const decode = decoders.get(keyOf(type, msgType)) ?? decoders.get(keyOf(type, ANY));
  const patch = decode ? decode({ msg, deviceId, params }) : null;
  // The entry opts in to source arbitration; the patch carries which slot it came from.
  if (patch && patch.latitude !== undefined && (params.priority != null || params.fresh_ms != null)) {
    patch.positionSource = type;
    patch.positionPriority = Number(params.priority ?? 0);
    if (params.fresh_ms != null) patch.positionFreshMs = Number(params.fresh_ms);
    if (params.attribute != null) patch.positionAttribute = params.attribute;
  }
  return patch;
}

// ─── GPS quality and attitude: one shape for every source ─────────────────────

const positive = (value) => (Number.isFinite(value) && value > 0 ? value : undefined);
const defined = (obj) => Object.fromEntries(Object.entries(obj).filter(([, value]) => value != null));

// `gps` patch: { fix, fixRaw, satellites, hdop, hAcc, vAcc }, metres. A key the message does not carry is
// absent. An HDOP or an accuracy of 0 is a field nobody filled (neither can be 0), 0 satellites is a reading.
const gpsQuality = ({ fix, fixRaw, satellites, hdop, hAcc, vAcc }) =>
  defined({ fix, fixRaw, satellites, hdop: positive(hdop), hAcc: positive(hAcc), vAcc: positive(vAcc) });

const COVARIANCE_UNKNOWN = 0;

// NavSatFix has no satellites nor HDOP: the fix, and the accuracy when it gives a covariance (m², ENU, row-major).
// `status` 0 is both STATUS_FIX and the default of a field nobody wrote (the DJI nodes publish it with no GPS
// at all), so without a covariance it proves nothing and is left out.
function gpsOfNavSatFix(msg) {
  const status = msg.status?.status;
  const hasCovariance = (msg.position_covariance_type ?? COVARIANCE_UNKNOWN) !== COVARIANCE_UNKNOWN;
  const fix = status === 0 && !hasCovariance ? null : navSatFix(status);
  const cov = hasCovariance ? (msg.position_covariance ?? []) : [];
  const gps = gpsQuality({
    fix,
    fixRaw: fix ? status : undefined,
    hAcc: Math.sqrt((cov[0] + cov[4]) / 2),
    vAcc: Math.sqrt(cov[8]),
  });
  return Object.keys(gps).length > 0 ? { gps } : {};
}

// Roll right-side-down and pitch nose-up positive, degrees, whatever the frame of the source.
// q: FRD body → NED (PX4). ROS (REP-103) is FLU body → ENU: same roll, opposite pitch.
function rollPitch({ w, x, y, z }, { flu = false } = {}) {
  const roll = toDeg(Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)));
  const pitch = toDeg(Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))));
  return { roll, pitch: flu ? -pitch : pitch };
}

// A sensor_msgs/Imu with no orientation says so with -1 in its covariance; an all-zero quaternion is not a rotation.
const hasOrientation = (msg) => {
  const { w, x, y, z } = msg.orientation;
  return msg.orientation_covariance?.[0] !== -1 && w * w + x * x + y * y + z * z > 0;
};

// ─── position ──────────────────────────────────────────────────────────────────

register('position', 'sensor_msgs/NavSatFix', ({ msg, deviceId, params }) => ({
  id: msg.header.seq,
  deviceId,
  latitude: msg.latitude,
  longitude: msg.longitude,
  altitude: round(msg.altitude, 1),
  ...(params.altitude_datum ? { altitudeDatum: params.altitude_datum } : {}),
  deviceTime: getDatetime(), // "2023-03-09T22:12:44.000+00:00",
  ...gpsOfNavSatFix(msg),
}));

// Second satellite source of the same device (DJI RTK); arbitrated against `position` by priority.
register('position_rtk', 'sensor_msgs/NavSatFix', ({ msg, deviceId }) => ({
  id: msg.header.seq,
  deviceId,
  latitude: msg.latitude,
  longitude: msg.longitude,
  altitude: round(msg.altitude, 1),
  deviceTime: getDatetime(),
}));

register('position', 'nav_msgs/msg/Odometry', ({ msg, deviceId }) => ({
  deviceId,
  localposition: { x: msg.pose.pose.position.x, y: msg.pose.pose.position.y, z: msg.pose.pose.position.z },
}));

// Centimeters, like the home below: the client shows the difference of both, and each rounding adds its error to it.
register('position_global', 'px4_msgs/msg/VehicleGlobalPosition', ({ msg, deviceId }) => ({
  id: 0,
  deviceId,
  latitude: msg.lat,
  longitude: msg.lon,
  altitude: round(msg.alt, 2),
  deviceTime: getDatetime(),
}));

register('local_position', 'psdk_interfaces/msg/PositionFused', ({ msg, deviceId }) => ({
  id: 0,
  deviceId,
  localposition: { x: msg.position.x, y: msg.position.y, z: msg.position.z },
}));

register('local_position', 'geometry_msgs/PointStamped', ({ msg, deviceId }) => ({
  id: 0,
  deviceId,
  localposition: { x: msg.point.x, y: msg.point.y, z: msg.point.z },
}));

// ROS (REP-103): ENU position, FLU body.
register('local_position', 'geometry_msgs/PoseStamped', ({ msg, deviceId }) => {
  const { position, orientation: q } = msg.pose;
  const yaw = toDeg(Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)));
  return {
    deviceId,
    localposition: { x: position.x, y: position.y, z: position.z },
    course: round(wrap180(90 - yaw), 1),
    attitude: rollPitch(q, { flu: true }),
  };
});

register('local_position', 'px4_msgs/msg/VehicleLocalPosition', ({ msg, deviceId }) => {
  const patch = {
    id: 0,
    deviceId,
    // PX4 gives NED (x north, y east, z DOWN); localposition is ENU. `0 -` so that a z of 0 is not -0.
    localposition: { x: msg.y, y: msg.x, z: 0 - msg.z },
    course: msg.heading * 57.2958, // radians to degrees
    speed: round(norm3({ x: msg.vx, y: msg.vy, z: msg.vz }), 1),
    deviceTime: getDatetime(),
  };
  if (
    msg.xy_global &&
    msg.z_global &&
    Number.isFinite(msg.ref_lat) &&
    Number.isFinite(msg.ref_lon) &&
    Number.isFinite(msg.ref_alt)
  ) {
    patch.localOrigin =[msg.ref_lat, msg.ref_lon, round(msg.ref_alt, 2)];
  }
  return patch;
});

register('home_position', 'px4_msgs/msg/HomePosition', ({ msg, deviceId }) => {
  if (!msg.valid_hpos || !msg.valid_alt) return null;
  return {
    deviceId,
    home: [msg.lat, msg.lon, round(msg.alt, 2)],
  };
});

// ─── gps quality ───────────────────────────────────────────────────────────────

const gpsOfPx4 = (gnss) =>
  gpsQuality({
    fix: px4GpsFix(gnss.fix_type),
    fixRaw: gnss.fix_type,
    satellites: gnss.satellites_used,
    hdop: gnss.hdop,
    hAcc: gnss.eph,
    vAcc: gnss.epv,
  });

// PX4 1.18: the selected receiver's sensor_gnss sample travels inside vehicle_gnss.
register('gps', 'px4_msgs/msg/VehicleGnss', ({ msg, deviceId }) => ({ deviceId, gps: gpsOfPx4(msg.receiver) }));
// Older PX4 (/fmu/out/vehicle_gps_position): the same fields, flat. No interface of the repo uses it.
register('gps', 'px4_msgs/msg/SensorGps', ({ msg, deviceId }) => ({ deviceId, gps: gpsOfPx4(msg) }));

// HDOP in hundredths, accuracies in mm (GPSDetails.msg, dji_fc_subscription.h).
register('gps', 'psdk_interfaces/msg/GPSDetails', ({ msg, deviceId }) => ({
  deviceId,
  gps: gpsQuality({
    fix: djiGpsFix(msg.fix_state),
    fixRaw: msg.fix_state,
    satellites: msg.num_total_satellites_used,
    hdop: msg.horizontal_dop / 100,
    hAcc: msg.horizontal_accuracy / 1000,
    vAcc: msg.vertical_accuracy / 1000,
  }),
}));

// ─── px4 status ────────────────────────────────────────────────────────────────

register('vehicle_status', 'px4_msgs/msg/VehicleStatus', ({ msg, deviceId }) => ({
  deviceId,
  armState: px4ArmState(msg.arming_state),
  flightMode: px4FlightMode(msg.nav_state),
  flightModeRaw: msg.nav_state,
  failsafe: msg.failsafe,
  flightCheck: msg.pre_flight_checks_pass,
  systemId: msg.system_id, // MAV_SYS_ID: the target_system of every VehicleCommand to it
}));

// Aerostack2's platform node. Without its autopilot (`connected`) the rest is a default, not a reading.
register('vehicle_status', 'as2_msgs/msg/PlatformInfo', ({ msg, deviceId }) => {
  if (!msg.connected) return null;
  return { deviceId, ...aerostack2Platform({ armed: msg.armed, offboard: msg.offboard, state: msg.status?.state }) };
});

register('vehicle_command_ack', 'px4_msgs/msg/VehicleCommandAck', ({ msg, deviceId }) => ({
  deviceId,
  commandAck: getVehicleCommand(msg.command),
  commandAckRaw: msg.command,
  resultCmdAck: px4CommandResult(msg.result),
  resultCmdAckRaw: msg.result,
}));

// ─── heading ───────────────────────────────────────────────────────────────────

register('imu', 'sensor_msgs/Imu', ({ msg, deviceId, params }) => {
  // https://stackoverflow.com/questions/5782658/extracting-yaw-from-a-quaternion
  const q = msg.orientation;
  const yaw = Math.atan2(2.0 * (q.z * q.w + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * -1;
  return {
    deviceId,
    course: Math.round((params.heading_offset ?? 90) + yaw * 57.295),
    ...(hasOrientation(msg) ? { attitude: rollPitch(q, { flu: true }) } : {}),
  };
});

register('heading', ['std_msgs/Float64', 'std_msgs/Float32'], ({ msg, deviceId }) => ({ deviceId, course: msg.data }));

register('attitude', 'geometry_msgs/msg/QuaternionStamped', ({ msg, deviceId }) => {
  const q = msg.quaternion;
  const yawRad = Math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  // 0 is north and 90 is east, normalised to [-180, 180] like ROS does.
  let yaw = 90 - toDeg(yawRad);
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;
  return { deviceId, course: round(yaw, 1), attitude: rollPitch(q, { flu: true }) };
});

// No course: VehicleLocalPosition already gives the heading.
register('attitude', 'px4_msgs/msg/VehicleAttitude', ({ msg, deviceId }) => {
  const [w, x, y, z] = msg.q;
  return { deviceId, attitude: rollPitch({ w, x, y, z }) };
});

// ─── speed ─────────────────────────────────────────────────────────────────────

register('speed', ['geometry_msgs/Vector3Stamped', 'geometry_msgs/msg/Vector3Stamped'], ({ msg, deviceId }) => ({
  deviceId,
  speed: round(norm3(msg.vector), 1),
}));

register('speed', 'geometry_msgs/TwistStamped', ({ msg, deviceId }) => ({
  deviceId,
  speed: round(norm3(msg.twist.linear), 1),
}));

register('mission_state', 'dji_osdk_ros/WaypointV2MissionStatePush', ({ msg, deviceId }) => ({
  deviceId,
  speed: round(msg.velocity * 0.01, 1),
}));

// A new mission is about to fly: the previous one's wp_reached is still cached, and with it the new task
// would jump ahead (missionSignals). Same reset MavlinkServer does on every load.
const MISSION_STARTING = new Set([MISSION_EXEC_STATE.PREPARED, MISSION_EXEC_STATE.STARTING]);

// DJI PSDK WaypointV2. `velocity` is the mission's own speed (0.01 m/s), not the ground speed the
// velocity slot already gives, so it does not overwrite `speed`.
register('mission_state', 'psdk_interfaces/msg/WaypointV2MissionStatePush', ({ msg, deviceId }) => {
  const missionExecState = djiWaypointV2State(msg.state);
  return {
    deviceId,
    missionExecState,
    missionExecStateRaw: msg.state,
    missionExecWp: msg.cur_waypoint_index,
    missionExecSpeed: round(msg.velocity * 0.01, 1),
    ...(MISSION_STARTING.has(missionExecState) ? { wp_reached: 0 } : {}),
  };
});

// Aerostack2's mission interpreter: a JSON with where it is in its plan. `planStatus` is for aerostack2Link.js, which
// knows what was ordered: here an empty interpreter and one that finished look the same.
register('mission_state', 'std_msgs/String', ({ msg, deviceId }) => {
  let status;
  try {
    status = JSON.parse(msg.data);
  } catch {
    return null;
  }
  if (!Number.isInteger(status?.pending_items) || !Number.isInteger(status.done_items)) return null;
  const { state, pending_items: pending, done_items: done, current_item: item } = status;
  const current = item?.behavior ?? null;
  return {
    deviceId,
    missionExecState: aerostack2MissionExecState({ state, current }),
    missionExecStateRaw: state,
    planStatus: { state, pending, done, current },
  };
});

// DJI PSDK WaypointV2. Only the fields of the event's own kind are filled; the rest arrive as 0. The
// wrapper delivers each event twice: the reducer drops the repeat by (raw, stamp).
register('mission_event', 'psdk_interfaces/msg/WaypointV2MissionEventPush', ({ msg, deviceId }) => {
  const kind = djiWaypointV2Event(msg.event);
  if (kind === MISSION_EVENT.OTHER) return null;
  const missionEvent = { kind, raw: msg.event, stamp: msg.f_c_timestamp };
  if (kind === MISSION_EVENT.STOPPED) {
    missionEvent.reason = djiWaypointV2StopReason(msg.finish_reason);
    missionEvent.reasonRaw = msg.finish_reason;
  }
  if (kind === MISSION_EVENT.INTERRUPTED) missionEvent.reasonRaw = msg.interrupt_reason; // 0 = the RC
  if (kind === MISSION_EVENT.WP_REACHED) missionEvent.wp = msg.waypoint_index;
  if (kind === MISSION_EVENT.FINISHED) missionEvent.allDone = msg.finished_all_exec_num === 1;
  return {
    deviceId,
    missionEvent,
    // wp_reached counts reached waypoints (missionSignals jumps the task to it). ⚠ ASSUMED: waypoint_index is
    // 0-based, as the waypoints of the mission MissionToPsdkV2 uploads (one per task wp).
    ...(kind === MISSION_EVENT.WP_REACHED ? { wp_reached: msg.waypoint_index + 1 } : {}),
  };
});

// ─── battery ───────────────────────────────────────────────────────────────────

register('battery', 'px4_msgs/msg/BatteryStatus', ({ msg, deviceId }) => ({
  deviceId,
  batteryLevel: msg.remaining * 100,
}));

// Every other battery message is sensor_msgs/BatteryState-shaped (`percentage`), whatever
// its package is called; whether that is 0-1 or 0-100 is the category's `scale`.
register('battery', ANY, ({ msg, deviceId, params }) => ({
  deviceId,
  batteryLevel: msg.percentage * (params.scale ?? 1),
}));

// ─── gimbal and obstacles ──────────────────────────────────────────────────────

register(
  'gimbal',
  ['geometry_msgs/Vector3Stamped', 'geometry_msgs/msg/Vector3Stamped'],
  ({ msg, deviceId, params }) => {
    const v = msg.vector;
    const rad = params.unit === 'rad';
    // No mapping declared: the message already is (pitch, roll, yaw) in x, y, z.
    if (!params.axes && !params.yaw_frame) {
      return { deviceId, gimbal: rad ? { x: toDeg(v.x), y: toDeg(v.y), z: toDeg(v.z) } : v };
    }
    // The interface says where each angle lives (`axes`: 'x', '-y'…) and, for the yaw, the frame it is in. Output:
    // {x: pitch up-positive, y: roll, z: yaw clockwise from north}, what every other gimbal reports.
    // psdk_ros2 (telemetry.cpp gimbal_angles_callback): x = roll, y = -pitch (FLU), z = yaw from east (ENU).
    const axis = (spec, fallback) => {
      const [, minus, key] = /^(-?)([xyz])$/.exec(spec ?? fallback);
      const deg = rad ? toDeg(v[key]) : v[key];
      return (minus ? -deg : deg) + 0; // + 0: a -0 would not equal 0 anywhere it is compared
    };
    const yaw = axis(params.axes?.yaw, 'z');
    return {
      deviceId,
      gimbal: {
        x: axis(params.axes?.pitch, 'x'),
        y: axis(params.axes?.roll, 'y'),
        z: params.yaw_frame === 'enu' ? wrap180(90 - yaw) : yaw,
      },
    };
  }
);

// PX4: q = [w, x, y, z] in FRD/NED, so its ZYX Euler angles are pitch up-positive and yaw
// clockwise from north, as the other gimbals report them. Roll and pitch are always earth frame.
// Yaw is earth frame only with YAW_LOCK / YAW_IN_EARTH_FRAME; otherwise it is relative to the
// vehicle and delta_yaw (rad, the vehicle heading) makes it absolute. With neither the absolute
// yaw is unknown and left out, so the cached one stays.
const GIMBAL_DEVICE_FLAGS_YAW_LOCK = 16;
const GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME = 64;
const wrap180 = (deg) => ((((deg + 180) % 360) + 360) % 360) - 180;

// The same attitude arrives as px4_msgs (uORB, over ROS 2) and as MAVLink GIMBAL_DEVICE_ATTITUDE_STATUS;
// only the field holding the flags is named differently.
function gimbalFromAttitudeStatus(q, flags, deltaYaw) {
  const [w, x, y, z] = q;
  const roll = toDeg(Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)));
  const pitch = toDeg(Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))));
  const yaw = toDeg(Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)));
  const earthYaw = flags & (GIMBAL_DEVICE_FLAGS_YAW_LOCK | GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME);
  let absoluteYaw;
  if (earthYaw) absoluteYaw = wrap180(yaw);
  else if (Number.isFinite(deltaYaw)) absoluteYaw = wrap180(yaw + toDeg(deltaYaw));
  return { x: pitch, y: roll, z: absoluteYaw };
}

register('gimbal', 'px4_msgs/msg/GimbalDeviceAttitudeStatus', ({ msg, deviceId }) => ({
  deviceId,
  gimbal: gimbalFromAttitudeStatus(msg.q, msg.device_flags, msg.delta_yaw),
}));

register(
  'obstacle_info',
  ['dji_osdk_ros/ObstacleInfo', 'psdk_interfaces/msg/RelativeObstacleInfo'],
  ({ msg, deviceId }) => ({ deviceId, obstacle_info: msg })
);

// The trajectory computed on board: points kept in the message's own frame (ROS: ENU), thinned to a budget.
register('planned_trajectory', ['nav_msgs/Path', 'nav_msgs/msg/Path'], ({ msg, deviceId }) => {
  const poses = msg.poses ?? [];
  const every = Math.ceil(poses.length / TRAJECTORY_MAX_POINTS) || 1;
  const points = poses
    .filter((_, i) => i % every === 0 || i === poses.length - 1)
    .map(({ pose }) => [pose?.position?.x, pose?.position?.y, pose?.position?.z]);
  const parsed = PlannedTrajectorySchema.safeParse({ frame: msg.header?.frame_id ?? '', points });
  return parsed.success ? { deviceId, trajectory: parsed.data } : null;
});

register('obstacle_info', 'sensor_msgs/Range', ({ msg, deviceId }) => ({
  deviceId,
  obstacle_info: { down: msg.range },
}));

register('obstacle_info', 'muav_gcs_interfaces/msg/ObstacleInfo', ({ msg, deviceId }) => {
  // `detected: false` is a reading ("nothing in range", distance +inf, which rosbridge sends as null)
  const side = ({ detected, distance }) => (detected === false ? Infinity : distance);
  const obstacle_info = {
    front: side(msg.front),
    back: side(msg.back),
    left: side(msg.left),
    right: side(msg.right),
    up: side(msg.up),
    down: side(msg.down),
  };
  return { deviceId, obstacle_info };
});
// ─── camera, flight status, state machine ──────────────────────────────────────

register('camera', ['sensor_msgs/CompressedImage', 'sensor_msgs/msg/CompressedImage'], ({ msg, deviceId }) => ({
  // rosbridge serializes uint8[] fields as base64 — decode once here so the rest
  // of the pipeline (cache, HTTP snapshot, WS broadcast) deals in real bytes.
  deviceId,
  camera: Buffer.from(msg.data, 'base64'),
}));

register('flight_status', 'std_msgs/UInt8', ({ msg, deviceId }) => ({
  deviceId,
  ...djiFlightStatus(msg.data),
  flightPhaseRaw: msg.data,
}));

// Same message type as flight_status, a different thing: the flight mode, not the phase.
register('display_mode', 'std_msgs/UInt8', ({ msg, deviceId }) => ({
  deviceId,
  flightMode: djiFlightMode(msg.data),
  flightModeRaw: msg.data,
}));

// DJI PSDK: the same codes as the OSDK ones above, in their own messages.
register('flight_status', 'psdk_interfaces/msg/FlightStatus', ({ msg, deviceId }) => ({
  deviceId,
  ...djiFlightStatus(msg.flight_status),
  flightPhaseRaw: msg.flight_status,
}));

register('display_mode', 'psdk_interfaces/msg/DisplayMode', ({ msg, deviceId }) => ({
  deviceId,
  flightMode: djiFlightMode(msg.display_mode),
  flightModeRaw: msg.display_mode,
}));

register('control_mode', 'psdk_interfaces/msg/ControlMode', ({ msg, deviceId }) => ({
  deviceId,
  ...djiControlMode(msg.device_mode, msg.control_auth),
  controlSourceRaw: msg.device_mode,
}));

// ─── MAVLink (PX4 and ArduPilot) ───────────────────────────────────────────────
// A MAVLink message arrives as models/mavlink/mavlinkMessages.js `toPlain` builds it: the spec
// field names (lat, relative_alt, custom_mode) and the integers as on the wire (1e7 degrees, mm,
// cm/s, centidegrees). The category names it `mavlink/<MESSAGE_NAME>`. What differs between PX4
// and ArduPilot travels in the message (HEARTBEAT.autopilot), never in the category name.

const mav = (name) => `mavlink/${name}`;
const MAV_STATE_CRITICAL = 5;
const MAV_STATE_EMERGENCY = 6;
const MAV_HDG_UNKNOWN = 65535;
const MAV_BATTERY_UNKNOWN = -1;

register('vehicle_status', mav('HEARTBEAT'), ({ msg, deviceId }) => ({
  deviceId,
  armState: mavlinkArmState(msg.base_mode),
  flightMode: mavlinkFlightMode({ autopilot: msg.autopilot, type: msg.type, customMode: msg.custom_mode }),
  flightModeRaw: msg.custom_mode,
  failsafe: msg.system_status === MAV_STATE_CRITICAL || msg.system_status === MAV_STATE_EMERGENCY,
}));

register('position_global', mav('GLOBAL_POSITION_INT'), ({ msg, deviceId }) => {
  // No fix yet: ArduPilot sends 0/0 until the GPS converges, which would draw the vehicle in the
  // Gulf of Guinea. Say nothing instead.
  if (msg.lat === 0 && msg.lon === 0) return null;
  return {
    id: 0,
    deviceId,
    latitude: msg.lat / 1e7,
    longitude: msg.lon / 1e7,
    altitude: round(msg.alt / 1000, 1), // AMSL
    ...(msg.hdg === MAV_HDG_UNKNOWN ? {} : { course: msg.hdg / 100 }),
    speed: round(norm3({ x: msg.vx, y: msg.vy, z: msg.vz }) / 100, 1),
    deviceTime: getDatetime(),
  };
});

const MAV_UINT16_UNKNOWN = 65535;
const MAV_UINT8_UNKNOWN = 255;
const known = (value, unknown) => (value === unknown ? undefined : value);

// eph / epv are HDOP / VDOP in hundredths, NOT metres: the accuracy is h_acc / v_acc (mm), which a MAVLink 1
// sender does not have (they read 0).
register('gps', mav('GPS_RAW_INT'), ({ msg, deviceId }) => ({
  deviceId,
  gps: gpsQuality({
    fix: mavlinkGpsFix(msg.fix_type),
    fixRaw: msg.fix_type,
    satellites: known(msg.satellites_visible, MAV_UINT8_UNKNOWN),
    hdop: known(msg.eph, MAV_UINT16_UNKNOWN) / 100,
    hAcc: msg.h_acc / 1000,
    vAcc: msg.v_acc / 1000,
  }),
}));

register('attitude', mav('ATTITUDE'), ({ msg, deviceId }) => ({
  deviceId,
  attitude: { roll: toDeg(msg.roll), pitch: toDeg(msg.pitch) },
}));

// Injected by the telemetry radio, not sent by the autopilot (MavlinkServer finds whose it is). `rssi` / `noise` are
// the radio on the GCS's side, `rem*` the one on board. Device-dependent units (about 2 per dB on a SiK): kept as
// they come, never called dBm.
register('radio_status', mav('RADIO_STATUS'), ({ msg, deviceId }) => ({
  deviceId,
  radio: defined({
    rssi: known(msg.rssi, MAV_UINT8_UNKNOWN),
    noise: known(msg.noise, MAV_UINT8_UNKNOWN),
    remoteRssi: known(msg.remrssi, MAV_UINT8_UNKNOWN),
    remoteNoise: known(msg.remnoise, MAV_UINT8_UNKNOWN),
    txBuffer: msg.txbuf,
    rxErrors: msg.rxerrors,
    corrected: msg.fixed,
  }),
}));

// MAV_LANDED_STATE: the very enum PX4's landed_state uses, for both firmwares. vtol_state only for
// a VTOL: any other vehicle sends UNDEFINED, and gets no vtolState at all.
register('flight_status', mav('EXTENDED_SYS_STATE'), ({ msg, deviceId }) => {
  const vtolState = mavlinkVtolState(msg.vtol_state);
  return {
    deviceId,
    flightPhase: px4FlightPhase(msg.landed_state),
    flightPhaseRaw: msg.landed_state,
    ...(vtolState ? { vtolState, vtolStateRaw: msg.vtol_state } : {}),
  };
});

// Only the first battery: a second pack would overwrite the level with its own.
register('battery', mav('BATTERY_STATUS'), ({ msg, deviceId }) =>
  msg.id !== 0 || msg.battery_remaining === MAV_BATTERY_UNKNOWN ? null : { deviceId, batteryLevel: msg.battery_remaining }
);

register('battery', mav('SYS_STATUS'), ({ msg, deviceId }) =>
  msg.battery_remaining === MAV_BATTERY_UNKNOWN ? null : { deviceId, batteryLevel: msg.battery_remaining }
);

// MAV_RESULT: the enum PX4's VehicleCommandAck uses.
register('vehicle_command_ack', mav('COMMAND_ACK'), ({ msg, deviceId }) => ({
  deviceId,
  commandAck: getVehicleCommand(msg.command),
  commandAckRaw: msg.command,
  resultCmdAck: px4CommandResult(msg.result),
  resultCmdAckRaw: msg.result,
}));

register('gimbal', mav('GIMBAL_DEVICE_ATTITUDE_STATUS'), ({ msg, deviceId }) => ({
  deviceId,
  gimbal: gimbalFromAttitudeStatus(msg.q, msg.flags, msg.delta_yaw),
}));

register('home_position', mav('HOME_POSITION'), ({ msg, deviceId }) => ({
  deviceId,
  home: [msg.latitude / 1e7, msg.longitude / 1e7, round(msg.altitude / 1000, 1)],
}));

// ─── slots whose payload does not depend on the message type ───────────────────

register('humidity', ANY, ({ msg, deviceId }) => ({ deviceId, sensors_humidity: msg.data }));
register('threat', ANY, ({ msg, deviceId }) => ({ deviceId, threat: msg.data }));

// ─── declared in devices_msg.yaml, nothing consumes them ───────────────────────

ignore('height_above_takeoff', ['std_msgs/Float32', 'mavros_msgs/Altitude']);
ignore('vo_position', 'dji_osdk_ros/VOPosition');
// On demand, not decoded here: models/lidar reads the cloud for a viewer.
ignore('lidar_3d_points', ['sensor_msgs/PointCloud2', 'sensor_msgs/msg/PointCloud2']);
ignore('flight_status', 'sensor_msgs/JointState');
