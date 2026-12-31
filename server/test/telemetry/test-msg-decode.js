import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { decodeMsg } from '../../models/msgDecode.js';
import { getVehicleCommand } from '../../config/status.js';
import { altitudeAlert } from '../../../client/src/common/util/deviceHealth.js';
import { ALTITUDE_REFERENCE, heightOf } from '../../../client/src/common/util/homeGeometry.js';

// What decodeMsg does for each (slot, messageType), one case per decoder. Born as
// characterization tests to prove the if-chain -> registry refactor changed nothing; the
// quirks they exposed (sonar type typo, per-category battery scale) have since been fixed.
//
// `type` is the subscriber slot of devices_msg.yaml. What differs per CATEGORY arrives as
// `params` (the category's own subscriber entry): `scale`, `unit`, `heading_offset`.
// The decoder never sees a category name.

const dec = (o) => decodeMsg({ deviceId: 7, ...o });
const near = (a, b, eps = 1e-9) => assert.ok(Math.abs(a - b) < eps, `${a} is not within ${eps} of ${b}`);

// 90° yaw rotation about z, and identity.
const IDENTITY = { w: 1, x: 0, y: 0, z: 0 };
const YAW_90 = { w: Math.SQRT1_2, x: 0, y: 0, z: Math.SQRT1_2 };

describe('decodeMsg: position family', () => {
  test('position / NavSatFix', () => {
    const r = dec({
      type: 'position',
      msgType: 'sensor_msgs/NavSatFix',
      msg: { header: { seq: 5 }, latitude: 37.1, longitude: -5.9, altitude: 12.34 },
    });
    assert.equal(r.id, 5);
    assert.equal(r.deviceId, 7);
    assert.equal(r.latitude, 37.1);
    assert.equal(r.longitude, -5.9);
    assert.equal(r.altitude, 12.3);
    assert.equal(typeof r.deviceTime, 'string');
  });

  test('position / Odometry gives a local position only', () => {
    const r = dec({
      type: 'position',
      msgType: 'nav_msgs/msg/Odometry',
      msg: { pose: { pose: { position: { x: 1, y: 2, z: 3 } } } },
    });
    assert.deepEqual(r, { deviceId: 7, localposition: { x: 1, y: 2, z: 3 } });
  });

  test('position_global / px4 VehicleGlobalPosition', () => {
    const r = dec({ type: 'position_global', msgType: 'px4_msgs/msg/VehicleGlobalPosition', msg: { lat: 1, lon: 2, alt: 99.964 } });
    assert.equal(r.id, 0);
    assert.equal(r.latitude, 1);
    assert.equal(r.longitude, 2);
    assert.equal(r.altitude, 99.96);
    assert.equal(typeof r.deviceTime, 'string');
  });

  test('local_position / psdk PositionFused', () => {
    const r = dec({ type: 'local_position', msgType: 'psdk_interfaces/msg/PositionFused', msg: { position: { x: 1, y: 2, z: 3 } } });
    assert.deepEqual(r, { id: 0, deviceId: 7, localposition: { x: 1, y: 2, z: 3 } });
  });

  test('local_position / PointStamped', () => {
    const r = dec({ type: 'local_position', msgType: 'geometry_msgs/PointStamped', msg: { point: { x: 4, y: 5, z: 6 } } });
    assert.deepEqual(r, { id: 0, deviceId: 7, localposition: { x: 4, y: 5, z: 6 } });
  });

  test('local_position / px4 VehicleLocalPosition adds speed and course', () => {
    const r = dec({
      type: 'local_position',
      msgType: 'px4_msgs/msg/VehicleLocalPosition',
      msg: { x: 1, y: 2, z: 3, vx: 3, vy: 4, vz: 0, heading: 1 },
    });
    assert.deepEqual(r.localposition, { x: 2, y: 1, z: -3 });
    assert.equal(r.speed, 5);
    assert.equal(r.course, 57.2958);
    assert.equal(typeof r.deviceTime, 'string');
    assert.equal(r.localOrigin, undefined);
  });

  test('local_position / px4 VehicleLocalPosition is NED: 130 m up, with no home, raises the height alert', () => {
    const { localposition } = dec({
      type: 'local_position',
      msgType: 'px4_msgs/msg/VehicleLocalPosition',
      msg: { x: 10, y: 20, z: -130, vx: 0, vy: 0, vz: 0, heading: 0 },
    });
    assert.deepEqual(localposition, { x: 20, y: 10, z: 130 });
    const position = { attributes: { localposition: [localposition.x, localposition.y, localposition.z] } };
    assert.deepEqual(heightOf(position), { value: 130, reference: ALTITUDE_REFERENCE.LOCAL });
    assert.ok(altitudeAlert(position));
  });

  test('local_position / px4 VehicleLocalPosition gives the origin of the EKF', () => {
    const r = dec({
      type: 'local_position',
      msgType: 'px4_msgs/msg/VehicleLocalPosition',
      msg: { x: 1, y: 2, z: 3, xy_global: true, z_global: true, ref_lat: 41.7, ref_lon: -8.8, ref_alt: 231.284 },
    });
    assert.deepEqual(r.localOrigin,[41.7, -8.8, 231.28]);
  });
});

describe('decodeMsg: px4 status', () => {
  test('vehicle_status', () => {
    const r = dec({
      type: 'vehicle_status',
      msgType: 'px4_msgs/msg/VehicleStatus',
      msg: { arming_state: 2, nav_state: 4, failsafe: false, pre_flight_checks_pass: true, system_id: 2 },
    });
    assert.deepEqual(r, {
      deviceId: 7,
      armState: 'ARMED',
      flightMode: 'HOLD',
      flightModeRaw: 4,
      failsafe: false,
      flightCheck: true,
      systemId: 2,
    });
  });

  test('vehicle_command_ack', () => {
    const r = dec({ type: 'vehicle_command_ack', msgType: 'px4_msgs/msg/VehicleCommandAck', msg: { command: 400, result: 0 } });
    assert.deepEqual(r, {
      deviceId: 7,
      commandAck: getVehicleCommand(400),
      commandAckRaw: 400,
      resultCmdAck: 'ACCEPTED',
      resultCmdAckRaw: 0,
    });
  });
});

describe('decodeMsg: heading (imu / heading / attitude)', () => {
  test('imu generic: identity quaternion is course 90', () => {
    const r = dec({ type: 'imu', msgType: 'sensor_msgs/Imu', msg: { orientation: IDENTITY } });
    assert.equal(r.deviceId, 7);
    assert.equal(r.course, 90);
  });

  test('imu generic: 90° yaw is course 0', () => {
    const r = dec({ type: 'imu', msgType: 'sensor_msgs/Imu', msg: { orientation: YAW_90 } });
    assert.equal(r.course, 0);
  });

  test('imu with params.heading_offset (sjtu: -90) shifts the course by that offset', () => {
    const params = { heading_offset: -90 };
    const r = dec({ type: 'imu', msgType: 'sensor_msgs/Imu', msg: { orientation: IDENTITY }, params });
    assert.equal(r.course, -90);

    const yawed = dec({ type: 'imu', msgType: 'sensor_msgs/Imu', msg: { orientation: YAW_90 }, params });
    assert.equal(yawed.course, -180);
  });

  test('heading / Float64 and Float32 pass data through as course', () => {
    assert.deepEqual(dec({ type: 'heading', msgType: 'std_msgs/Float64', msg: { data: 123.4 } }), { deviceId: 7, course: 123.4 });
    assert.deepEqual(dec({ type: 'heading', msgType: 'std_msgs/Float32', msg: { data: 5 } }), { deviceId: 7, course: 5 });
  });

  test('attitude / QuaternionStamped: 0 is north, 90 is east, wrapped to [-180, 180]', () => {
    const att = (q) => dec({ type: 'attitude', msgType: 'geometry_msgs/msg/QuaternionStamped', msg: { quaternion: q } });
    assert.equal(att(IDENTITY).course, 90);
    const deg45 = { w: Math.cos(Math.PI / 8), x: 0, y: 0, z: Math.sin(Math.PI / 8) };
    assert.equal(att(deg45).course, 45);
    const minus135 = { w: Math.cos((-3 * Math.PI) / 8), x: 0, y: 0, z: Math.sin((-3 * Math.PI) / 8) };
    assert.equal(att(minus135).course, -135);
  });
});

describe('decodeMsg: roll and pitch (right side down and nose up are positive in every source)', () => {
  const deg = (d) => (d * Math.PI) / 360; // half angle, in radians
  const about = (axis, d) => ({ ...IDENTITY, w: Math.cos(deg(d)), [axis]: Math.sin(deg(d)) });
  const psdk = (q) => dec({ type: 'attitude', msgType: 'geometry_msgs/msg/QuaternionStamped', msg: { quaternion: q } }).attitude;
  const imu = (q, extra) => dec({ type: 'imu', msgType: 'sensor_msgs/Imu', msg: { orientation: q, ...extra } }).attitude;
  const px4 = ({ w, x, y, z }) => dec({ type: 'attitude', msgType: 'px4_msgs/msg/VehicleAttitude', msg: { q: [w, x, y, z] } });

  test('px4 VehicleAttitude (FRD body, NED): both angles as they are, and no course', () => {
    near(px4(about('x', 10)).attitude.roll, 10);
    near(px4(about('y', 20)).attitude.pitch, 20);
    assert.equal('course' in px4(IDENTITY), false);
  });

  test('ROS (FLU body): a rotation about +y is nose DOWN', () => {
    for (const read of [psdk, imu]) {
      near(read(about('x', 10)).roll, 10);
      near(read(about('y', 20)).pitch, -20);
    }
  });

  test('the heading does not leak into roll or pitch', () => {
    near(imu(YAW_90).roll, 0);
    near(imu(YAW_90).pitch, 0);
  });

  test('an Imu that gives no orientation gives no attitude', () => {
    assert.equal(imu(IDENTITY, { orientation_covariance: [-1, 0, 0, 0, 0, 0, 0, 0, 0] }), undefined);
    assert.equal(imu({ w: 0, x: 0, y: 0, z: 0 }), undefined);
  });
});

describe('decodeMsg: GPS quality', () => {
  const navSat = (extra) =>
    dec({ type: 'position', msgType: 'sensor_msgs/NavSatFix', msg: { header: {}, latitude: 37, longitude: -6, altitude: 10, ...extra } }).gps;

  test('NavSatFix: fix and accuracy when the covariance is filled; no satellites nor HDOP', () => {
    const cov = [4, 0, 0, 0, 4, 0, 0, 0, 9];
    assert.deepEqual(navSat({ status: { status: 0 }, position_covariance: cov, position_covariance_type: 2 }), {
      fix: 'FIX',
      fixRaw: 0,
      hAcc: 2,
      vAcc: 3,
    });
    assert.equal(navSat({ status: { status: 2 }, position_covariance: cov, position_covariance_type: 2 }).fix, 'GBAS');
  });

  test('NavSatFix nobody filled (the DJI nodes): status 0 is a default, not a fix', () => {
    const zeros = Array(9).fill(0);
    assert.equal(navSat({ status: { status: 0 }, position_covariance: zeros, position_covariance_type: 0 }), undefined);
    assert.equal(navSat({}), undefined);
  });

  test('NavSatFix: -1 is said on purpose, with or without covariance', () => {
    assert.deepEqual(navSat({ status: { status: -1 } }), { fix: 'NO_FIX', fixRaw: -1 });
  });

  const receiver = { fix_type: 6, satellites_used: 17, hdop: 0.7, eph: 0.02, epv: 0.03 };
  const expected = { fix: 'RTK_FIXED', fixRaw: 6, satellites: 17, hdop: 0.7, hAcc: 0.02, vAcc: 0.03 };

  test('px4 VehicleGnss (inside `receiver`) and SensorGps (flat) say the same', () => {
    assert.deepEqual(dec({ type: 'gps', msgType: 'px4_msgs/msg/VehicleGnss', msg: { receiver } }), { deviceId: 7, gps: expected });
    assert.deepEqual(dec({ type: 'gps', msgType: 'px4_msgs/msg/SensorGps', msg: receiver }), { deviceId: 7, gps: expected });
  });

  test('0 satellites is a reading; an HDOP or accuracy of 0 or NaN (null in JSON) is not', () => {
    const msg = { receiver: { fix_type: 0, satellites_used: 0, hdop: 0, eph: null, epv: NaN } };
    assert.deepEqual(dec({ type: 'gps', msgType: 'px4_msgs/msg/VehicleGnss', msg }).gps, { fix: 'NO_FIX', fixRaw: 0, satellites: 0 });
  });

  test('psdk GPSDetails: HDOP in hundredths, accuracies in mm', () => {
    const msg = { fix_state: 3, num_total_satellites_used: 21, horizontal_dop: 65, horizontal_accuracy: 850, vertical_accuracy: 1200 };
    const { gps } = dec({ type: 'gps', msgType: 'psdk_interfaces/msg/GPSDetails', msg });
    assert.deepEqual(gps, { fix: 'FIX_3D', fixRaw: 3, satellites: 21, hdop: 0.65, hAcc: 0.85, vAcc: 1.2 });
  });
});

describe('decodeMsg: speed', () => {
  test('speed / Vector3Stamped, ROS1 and ROS2 names, is the rounded norm', () => {
    for (const msgType of ['geometry_msgs/Vector3Stamped', 'geometry_msgs/msg/Vector3Stamped']) {
      assert.deepEqual(dec({ type: 'speed', msgType, msg: { vector: { x: 3, y: 4, z: 0 } } }), { deviceId: 7, speed: 5 });
      assert.equal(dec({ type: 'speed', msgType, msg: { vector: { x: 1, y: 1, z: 1 } } }).speed, 1.7);
    }
  });

  test('speed / TwistStamped uses twist.linear', () => {
    const r = dec({ type: 'speed', msgType: 'geometry_msgs/TwistStamped', msg: { twist: { linear: { x: 0, y: 3, z: 4 } } } });
    assert.deepEqual(r, { deviceId: 7, speed: 5 });
  });

  test('mission_state / WaypointV2MissionStatePush reports velocity (cm/s) as speed', () => {
    const r = dec({ type: 'mission_state', msgType: 'dji_osdk_ros/WaypointV2MissionStatePush', msg: { velocity: 250 } });
    assert.deepEqual(r, { deviceId: 7, speed: 2.5 });
  });
});

describe('decodeMsg: DJI PSDK mission and control authority', () => {
  const PUSH = 'psdk_interfaces/msg/WaypointV2MissionStatePush';
  const EVENT = 'psdk_interfaces/msg/WaypointV2MissionEventPush';
  // Every field of the event push: the wrapper fills only the event's own, the rest arrive as 0.
  const event = (fields) => ({
    event: 0,
    f_c_timestamp: 1234,
    interrupt_reason: 0,
    recover_process: 0,
    finish_reason: 0,
    waypoint_index: 0,
    current_mission_exec_num: 0,
    finished_all_exec_num: 0,
    ...fields,
  });

  test('mission_state: the canonical state, the waypoint and the mission speed; the ground speed is not touched', () => {
    const r = dec({ type: 'mission_state', msgType: PUSH, msg: { state: 4, cur_waypoint_index: 3, velocity: 250 } });
    assert.deepEqual(r, {
      deviceId: 7,
      missionExecState: 'PAUSED',
      missionExecStateRaw: 4,
      missionExecWp: 3,
      missionExecSpeed: 2.5,
    });
  });

  test('mission_state: a mission about to fly resets the previous wp_reached', () => {
    for (const state of [1, 2]) {
      const r = dec({ type: 'mission_state', msgType: PUSH, msg: { state, cur_waypoint_index: 0, velocity: 0 } });
      assert.equal(r.wp_reached, 0, `state ${state}`);
      assert.equal(r.uav_state, undefined);
      assert.equal(r.mission_state, undefined);
    }
    assert.equal(dec({ type: 'mission_state', msgType: PUSH, msg: { state: 3, velocity: 0 } }).wp_reached, undefined);
  });

  test('mission_event: a stop carries its reason', () => {
    const r = dec({ type: 'mission_event', msgType: EVENT, msg: event({ event: 0x03, finish_reason: 0x24 }) });
    assert.deepEqual(r, {
      deviceId: 7,
      missionEvent: { kind: 'STOPPED', raw: 3, stamp: 1234, reason: 'PREEMPTED', reasonRaw: 36 },
    });
  });

  test('mission_event: a waypoint reached counts reached waypoints for the task (index + 1)', () => {
    const r = dec({ type: 'mission_event', msgType: EVENT, msg: event({ event: 0x10, waypoint_index: 2 }) });
    assert.deepEqual(r.missionEvent, { kind: 'WP_REACHED', raw: 16, stamp: 1234, wp: 2 });
    assert.equal(r.wp_reached, 3);
  });

  test('mission_event: the action switch (0x30) is dropped', () => {
    assert.equal(dec({ type: 'mission_event', msgType: EVENT, msg: event({ event: 0x30 }) }), null);
  });

  test('control_mode: who holds the authority, with the raw device_mode', () => {
    const msg = { control_mode: 0, device_mode: 4, control_auth: 1 };
    const r = dec({ type: 'control_mode', msgType: 'psdk_interfaces/msg/ControlMode', msg });
    assert.deepEqual(r, { deviceId: 7, controlSource: 'ONBOARD', controlAuthority: true, controlSourceRaw: 4 });
  });

  test('flight_status / display_mode: the PSDK messages give the same canonical state as the OSDK UInt8', () => {
    const status = dec({ type: 'flight_status', msgType: 'psdk_interfaces/msg/FlightStatus', msg: { flight_status: 2 } });
    assert.deepEqual(status, { deviceId: 7, armState: 'ARMED', flightPhase: 'IN_AIR', flightPhaseRaw: 2 });
    const mode = dec({ type: 'display_mode', msgType: 'psdk_interfaces/msg/DisplayMode', msg: { display_mode: 17 } });
    assert.deepEqual(mode, { deviceId: 7, flightMode: 'OFFBOARD', flightModeRaw: 17 });
  });
});

describe('decodeMsg: battery (the category only contributes params.scale)', () => {
  const bat = (msgType, msg, params) => dec({ type: 'battery', msgType, msg, params });

  test('percentage is multiplied by params.scale', () => {
    const r = bat('aerialcore_common/BatteryState', { percentage: 0.876 }, { scale: 100 });
    near(r.batteryLevel, 87.6);
    assert.equal(r.deviceId, 7);
    assert.deepEqual(bat('sensor_msgs/msg/BatteryState', { percentage: 0.5 }, { scale: 100 }), { deviceId: 7, batteryLevel: 50 });
  });

  test('without params.scale the percentage is left untouched', () => {
    assert.deepEqual(bat('sensor_msgs/BatteryState', { percentage: 0.87 }), { deviceId: 7, batteryLevel: 0.87 });
    assert.deepEqual(bat('multiuav_interfaces/BatteryState', { percentage: 64 }, {}), { deviceId: 7, batteryLevel: 64 });
  });

  test('px4_msgs BatteryStatus: remaining * 100, whatever the params', () => {
    assert.deepEqual(bat('px4_msgs/msg/BatteryStatus', { remaining: 0.5 }), { deviceId: 7, batteryLevel: 50 });
    assert.deepEqual(bat('px4_msgs/msg/BatteryStatus', { remaining: 0.5 }, { scale: 100 }), { deviceId: 7, batteryLevel: 50 });
  });
});

describe('decodeMsg: gimbal and obstacles', () => {
  describe('gimbal / px4_msgs GimbalDeviceAttitudeStatus', () => {
    const rad = (deg) => (deg * Math.PI) / 180;
    // Rotation of `deg` about one axis of FRD, as q = [w, x, y, z].
    const about = (axis, deg) => {
      const q = [Math.cos(rad(deg) / 2), 0, 0, 0];
      q[{ x: 1, y: 2, z: 3 }[axis]] = Math.sin(rad(deg) / 2);
      return q;
    };
    const px4 = (msg) => dec({ type: 'gimbal', msgType: 'px4_msgs/msg/GimbalDeviceAttitudeStatus', msg });
    const EARTH = 64;
    const YAW_LOCK = 16;

    test('pitch is positive up and roll comes through, in degrees', () => {
      near(px4({ q: about('y', -30), device_flags: EARTH }).gimbal.x, -30);
      near(px4({ q: about('x', 5), device_flags: EARTH }).gimbal.y, 5);
    });

    test('an earth-frame yaw (YAW_IN_EARTH_FRAME or YAW_LOCK) is already absolute', () => {
      near(px4({ q: about('z', 90), device_flags: EARTH }).gimbal.z, 90);
      near(px4({ q: about('z', -120), device_flags: YAW_LOCK }).gimbal.z, -120);
    });

    test('a vehicle-frame yaw is made absolute with delta_yaw, wrapped to [-180, 180)', () => {
      near(px4({ q: about('z', 10), device_flags: 0, delta_yaw: rad(90) }).gimbal.z, 100);
      near(px4({ q: about('z', 30), device_flags: 0, delta_yaw: rad(170) }).gimbal.z, -160);
    });

    test('a vehicle-frame yaw without delta_yaw (NaN arrives as null) leaves the yaw out', () => {
      const r = px4({ q: about('y', -45), device_flags: 0, delta_yaw: null });
      near(r.gimbal.x, -45);
      assert.equal(r.gimbal.z, undefined);
    });
  });

  test('gimbal / Vector3Stamped (ROS1) passes the vector through', () => {
    const vector = { x: 1, y: 2, z: 3 };
    const r = dec({ type: 'gimbal', msgType: 'geometry_msgs/Vector3Stamped', msg: { vector } });
    assert.deepEqual(r, { deviceId: 7, gimbal: vector });
  });

  test('gimbal with params.unit "rad" (psdk) converts radians to degrees', () => {
    const r = dec({
      type: 'gimbal',
      msgType: 'geometry_msgs/msg/Vector3Stamped',
      msg: { vector: { x: Math.PI, y: 0, z: -Math.PI / 2 } },
      params: { unit: 'rad' },
    });
    near(r.gimbal.x, 180);
    near(r.gimbal.y, 0);
    near(r.gimbal.z, -90);
  });

  test('gimbal with axes + yaw_frame reads psdk_ros2 (x = roll, y = -pitch FLU, z = yaw from east)', () => {
    const params = { unit: 'rad', axes: { pitch: '-y', roll: 'x', yaw: 'z' }, yaw_frame: 'enu' };
    const rad = (deg) => (deg * Math.PI) / 180;
    // DJI says pitch -30 (down), roll 5, yaw 0 (north): the wrapper publishes (5, +30, 90) in degrees
    const r = dec({
      type: 'gimbal',
      msgType: 'geometry_msgs/msg/Vector3Stamped',
      msg: { vector: { x: rad(5), y: rad(30), z: rad(90) } },
      params,
    });
    near(r.gimbal.x, -30); // pitch
    near(r.gimbal.y, 5); // roll
    near(r.gimbal.z, 0); // yaw, clockwise from north
    // yaw east (DJI 90) arrives as 0 from east; west (DJI -90) as 180 → -180..180 wrapped
    const yawOf = (zDeg) =>
      dec({ type: 'gimbal', msgType: 'geometry_msgs/msg/Vector3Stamped', msg: { vector: { x: 0, y: 0, z: rad(zDeg) } }, params }).gimbal.z;
    near(yawOf(0), 90);
    near(Math.abs(yawOf(180)), 90);
    assert.ok(Math.abs(Math.abs(yawOf(-90)) - 180) < 1e-6, 'south is ±180');
    // a negated 0 is a 0, not -0 (deepStrictEqual tells them apart)
    const flat = dec({ type: 'gimbal', msgType: 'geometry_msgs/msg/Vector3Stamped', msg: { vector: { x: 0, y: 0, z: 0 } }, params: { axes: { pitch: '-y' } } });
    assert.ok(Object.is(flat.gimbal.x, 0));
  });

  test('gimbal / ROS2 Vector3Stamped without a unit is passed through', () => {
    const vector = { x: 1, y: 2, z: 3 };
    const r = dec({ type: 'gimbal', msgType: 'geometry_msgs/msg/Vector3Stamped', msg: { vector } });
    assert.deepEqual(r, { deviceId: 7, gimbal: vector });
  });

  test('obstacle_info / dji and psdk messages are passed through raw', () => {
    for (const msgType of ['dji_osdk_ros/ObstacleInfo', 'psdk_interfaces/msg/RelativeObstacleInfo']) {
      const msg = { down: 1, front: 2 };
      assert.equal(dec({ type: 'obstacle_info', msgType, msg }).obstacle_info, msg);
    }
  });

  test('obstacle_info / muav_gcs_interfaces: a side that detects nothing is +inf, sent as null by rosbridge', () => {
    const clear = { detected: false, distance: null };
    const msg = { front: { detected: true, distance: 2 }, back: clear, left: clear, right: clear, up: clear, down: clear };
    const got = dec({ type: 'obstacle_info', msgType: 'muav_gcs_interfaces/msg/ObstacleInfo', msg }).obstacle_info;
    assert.equal(got.front, 2);
    assert.equal(got.back, Infinity);
  });

  test('obstacle_info / sensor_msgs/Range is a downward reading, and the old typo no longer matches', () => {
    assert.deepEqual(dec({ type: 'obstacle_info', msgType: 'sensor_msgs/Range', msg: { range: 1.5 } }), {
      deviceId: 7,
      obstacle_info: { down: 1.5 },
    });
    assert.equal(dec({ type: 'obstacle_info', msgType: 'sensor_msg/Range', msg: { range: 1.5 } }), null);
  });
});

describe('decodeMsg: camera, flight status, state machine', () => {
  test('camera / CompressedImage, ROS1 and ROS2 names, decodes base64 into a Buffer', () => {
    for (const msgType of ['sensor_msgs/CompressedImage', 'sensor_msgs/msg/CompressedImage']) {
      const r = dec({ type: 'camera', msgType, msg: { data: 'AQID' } });
      assert.ok(Buffer.isBuffer(r.camera));
      assert.deepEqual([...r.camera], [1, 2, 3]);
      assert.equal(r.deviceId, 7);
    }
  });

  test('flight_status / UInt8 is DJI: one code gives the arm state and the phase', () => {
    assert.deepEqual(dec({ type: 'flight_status', msgType: 'std_msgs/UInt8', msg: { data: 2 } }), {
      deviceId: 7,
      armState: 'ARMED',
      flightPhase: 'IN_AIR',
      flightPhaseRaw: 2,
    });
    assert.deepEqual(dec({ type: 'flight_status', msgType: 'std_msgs/UInt8', msg: { data: 0 } }), {
      deviceId: 7,
      armState: 'DISARMED',
      flightPhase: 'ON_GROUND',
      flightPhaseRaw: 0,
    });
  });

  test('display_mode / UInt8 is the DJI flight mode, not the phase', () => {
    assert.deepEqual(dec({ type: 'display_mode', msgType: 'std_msgs/UInt8', msg: { data: 6 } }), {
      deviceId: 7,
      flightMode: 'ASSISTED',
      flightModeRaw: 6,
    });
    assert.deepEqual(dec({ type: 'display_mode', msgType: 'std_msgs/UInt8', msg: { data: 15 } }), {
      deviceId: 7,
      flightMode: 'RTL',
      flightModeRaw: 15,
    });
  });

  test('legacy state_machine / muav_state_machine decoders are removed', () => {
    assert.equal(dec({ type: 'state_machine', msgType: 'std_msgs/String', msg: { data: 'HOVER' } }), null);
    assert.equal(
      dec({ type: 'state_machine', msgType: 'muav_state_machine/UAVState', msg: { airframe_type: 'px4', landed_state: 3 } }),
      null
    );
  });
});

describe('decodeMsg: slots that ignore the message type', () => {
  test('humidity and threat pass data through whatever the msgType is', () => {
    assert.deepEqual(dec({ type: 'humidity', msgType: 'std_msgs/Int32MultiArray', msg: { data: [1, 2] } }), {
      deviceId: 7,
      sensors_humidity: [1, 2],
    });
    assert.deepEqual(dec({ type: 'threat', msgType: 'std_msgs/Bool', msg: { data: true } }), { deviceId: 7, threat: true });
    assert.deepEqual(dec({ type: 'threat', msgType: undefined, msg: { data: 2 } }), { deviceId: 7, threat: 2 });
  });
});

describe('decodeMsg: unknown combinations', () => {
  test('returns null for declared-but-undecoded slots and for wrong message types', () => {
    assert.equal(dec({ type: 'height_above_takeoff', msgType: 'std_msgs/Float32', msg: { data: 1 } }), null);
    assert.equal(dec({ type: 'vo_position', msgType: 'dji_osdk_ros/VOPosition', msg: {} }), null);
    assert.equal(dec({ type: 'flight_status', msgType: 'sensor_msgs/JointState', msg: {} }), null);
    assert.equal(dec({ type: 'position', msgType: 'px4_msgs/msg/VehicleGlobalPosition', msg: {} }), null);
    assert.equal(dec({ type: 'nope', msgType: 'nope', msg: {} }), null);
  });
});
