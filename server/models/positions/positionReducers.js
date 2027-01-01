import { round } from '../../common/utils.js';
import { ARM_STATE, FLIGHT_MODE, FLIGHT_PHASE, MISSION_EVENT, MISSION_STOP_REASON } from '../../config/status.js';
import { BATTERY_LOW_PERCENT, BATTERY_LOW_RESET_MARGIN, OBSTACLE_STALE_MS } from '../../config/config.js';

// Pure merge rules for one telemetry patch into one cached position. No controller
// imports, so it runs in a test without opening the database: side effects (events, and
// `{ missionStopped }` signals) are RETURNED by `applyPatch`, and `positionsModel` is the one
// that executes them.

/**
 * A telemetry patch: what `positionsModel.updatePosition` accepts. It is a contract
 * shared by every producer (`msgDecode.js`, `FlatbufferServer.js`, `commands.js`) and a
 * patch carries only the keys of ONE message, so absent keys mean "unchanged".
 * Groups travel together: a key that triggers a reducer is listed first.
 *
 * @typedef {object} TelemetryPatch
 * @property {number|string} deviceId
 * @property {number} [latitude] - with `longitude` and `deviceTime`
 * @property {number} [longitude]
 * @property {string} [deviceTime]
 * @property {number} [altitude] - over the sea, unless `altitudeDatum` says otherwise
 * @property {string} [altitudeDatum] - 'ellipsoid': tens of meters from the height over the sea. Differences of two
 *   altitudes of the SAME vehicle (over its home) are right; against another vehicle or the terrain they are not
 * @property {string} [positionSource] - slot that produced lat/lon; set by `decodeMsg` only when the entry declares `priority`/`fresh_ms`
 * @property {number} [positionPriority] - higher wins (default 0)
 * @property {string} [positionAttribute] - key of `attributes` that keeps the last fix of this source (default: the slot)
 * @property {number} [positionFreshMs] - how long a patch of this source blocks lower priorities (default POSITION_FRESH_MS)
 * @property {number} [course] - degrees, 0 = north
 * @property {number} [speed] - m/s
 * @property {number|string} [batteryLevel] - percent; rounded on write
 * @property {{x:number,y:number,z?:number}} [gimbal] - pitch, roll, yaw (deg, absolute); no z keeps the cached yaw
 * @property {{down?:number,front?:number,right?:number,back?:number,left?:number,up?:number}} [obstacle_info]
 *   - meters; `<side>_health: 0` (DJI) marks that side's sensor as not working. Cached as null = no data, with the
 *   time of each reading in `attributes.obstacleAt` (same order)
 * @property {{fix?:string, fixRaw?:number, satellites?:number, hdop?:number, hAcc?:number, vAcc?:number}} [gps] - GPS_FIX
 *   and accuracies in m; a key the source does not give is absent
 * @property {{roll:number, pitch:number}} [attitude] - deg; right side down and nose up are positive
 * @property {{rssi?:number, noise?:number, remoteRssi?:number, remoteNoise?:number, txBuffer?:number, rxErrors?:number, corrected?:number}} [radio]
 *   - telemetry radio (MAVLink RADIO_STATUS), device-dependent units; `remote*` is the one on board
 *   (`gps`, `attitude` and `radio` are cached whole with `at`, server ms of the message)
 * @property {boolean} [setHome] - snapshot the current lat/lon/alt as home
 * @property {number[]} [home] - [lat, lon, alt] the vehicle reports as its home (MAVLink/ROS2 HOME_POSITION)
 * @property {number[]} [localOrigin] - [lat, lon, alt] origin of the vehicle's local frame (PX4 VehicleLocalPosition ref_*): the
 *   EKF's, not the PX4 home, which only says where it returns and does not move this. Takes the place of `home`
 * @property {{x:number,y:number,z:number}} [localposition] - local ENU, meters
 * @property {string} [armState] - ARM_STATE (config/status.js), already in the GCS vocabulary
 * @property {string} [flightMode] - FLIGHT_MODE, how it is being flown
 * @property {number|string} [flightModeRaw] - the firmware's own mode code, for debugging
 * @property {string} [flightPhase] - FLIGHT_PHASE, where it is
 * @property {number|string} [flightPhaseRaw] - the firmware's own phase code, for debugging
 * @property {string} [vtolState] - VTOL_STATE, only for a VTOL (MC / FW / transitioning)
 * @property {number} [vtolStateRaw] - the firmware's own VTOL state code, for debugging
 * @property {boolean} [failsafe]
 * @property {boolean} [flightCheck]
 * @property {number} [systemId] - PX4 MAV_SYS_ID (vehicleCommand.js targets it)
 * @property {string} [commandAck] - with `resultCmdAck`; the command's name, informational
 * @property {number} [commandAckRaw] - the firmware's own command id
 * @property {string} [resultCmdAck] - COMMAND_RESULT (config/status.js)
 * @property {number} [resultCmdAckRaw] - the firmware's own result code
 *   (the reducer also queues every ack in `attributes.commandAcks`, newest first: `{ seq, command, commandRaw, result, resultRaw, at }`)
 * @property {string} [controlSource] - CONTROL_SOURCE, who holds the control authority
 * @property {boolean} [controlAuthority] - that source holds it (DJI control_auth)
 * @property {number} [controlSourceRaw] - the firmware's own code (DJI device_mode)
 * @property {string} [missionExecState] - MISSION_EXEC_STATE, the mission the vehicle runs on its own
 * @property {number} [missionExecStateRaw] - the firmware's own state code
 * @property {number} [missionExecWp] - the waypoint it is flying to, as the vehicle counts them
 * @property {number} [missionExecSpeed] - m/s, the mission's own speed
 * @property {{state:number, pending:number, done:number, current:string|null}} [planStatus] - Aerostack2's mission
 *   interpreter; not cached, read off the patch by aerostack2Link.js
 * @property {{kind:string, raw:number, stamp:number, reason?:string, reasonRaw?:number, wp?:number, allDone?:boolean}} [missionEvent]
 *   - MISSION_EVENT; a repeat of the last ones (same raw + stamp) is dropped
 * @property {number|null} [wp_reached] - reached waypoint count reported by the autopilot/protocol
 * @property {ArrayLike<number>} [sensors_humidity] - six channels, see HUMIDITY_CHANNELS
 * @property {number|boolean} [threat] - 2 = threat, 3 = confirmed, anything else clears
 */

// Order of the cached `obstacle_info` and `obstacleAt` arrays.
export const OBSTACLE_SIDES = ['down', 'front', 'right', 'back', 'left', 'up'];
// Cached for "the sensor works and sees nothing" (+inf, REP 117): the UI reads it as out of range.
export const OBSTACLE_CLEAR_M = 100;

/** @returns {number|null} meters; null when the reading says nothing about the distance */
function obstacleDistance(value, health) {
  if (health === 0) return null;
  if (value === Infinity) return OBSTACLE_CLEAR_M;
  return Number.isFinite(value) ? round(value, 1) : null;
}

/** Turns readings older than OBSTACLE_STALE_MS back into "no data". Writes new arrays into `attributes`. */
export function expireObstacles(attributes, now = Date.now()) {
  const at = attributes.obstacleAt;
  if (!at?.some((t) => t != null && now - t > OBSTACLE_STALE_MS)) return attributes;
  const stale = at.map((t) => t != null && now - t > OBSTACLE_STALE_MS);
  attributes.obstacle_info = attributes.obstacle_info.map((d, i) => (stale[i] ? null : d));
  attributes.obstacleAt = at.map((t, i) => (stale[i] ? null : t));
  return attributes;
}

const HUMIDITY_CHANNELS =['MIC_1', 'MIC_2', 'MIC_3', 'Metano', 'Alcohol', 'CO'];

const alarmFor = (threat) => (threat == 2 ? 'threat' : threat == 3 ? 'confirm' : 'None');
const THREAT_MESSAGE = { threat: 'Detected a threat', confirm: 'Confirmed a threat' };

export function createDefaultPosition(deviceId) {
  return {
    deviceId,
    accuracy: 0.0,
    speed: 0.0,
    course: 0.0,
    // server ms of the last telemetry received from the device, null = nothing received in this session
    receivedAt: null,
    attributes: {
      // percent. null until the first sample: 0 could not be told from a battery that really is empty
      // (batteryProblems in missionValidator.js needs to know)
      batteryLevel: null,
      // [pitch, roll, yaw] in degrees. null until the first sample: [0, 0, 0] could not be told from a gimbal that
      // really is centred (gimbalRequest in commandRegistry.js needs to know). The yaw alone is null while no source
      // has reported it.
      gimbal: null,
      // null until a side is reported: "no data" must not read as "free"
      obstacle_info: [null, null, null, null, null, null],
      obstacleAt: [null, null, null, null, null, null],
      takeoff_height: 400,
      wp_reached: null,
      armState: ARM_STATE.UNKNOWN,
      flightMode: FLIGHT_MODE.UNKNOWN,
      flightPhase: FLIGHT_PHASE.UNKNOWN,
      alarm: 'UNDEFINED',
    },
  };
}

const has = (p, key) => Object.hasOwn(p, key);

// ─── position source arbitration ───────────────────────────────────────────────
// A category may subscribe SEVERAL slots that carry lat/lon (DJI: `position` GNSS and
// `position_rtk`). Each entry declares `priority` (higher wins, default 0) and `fresh_ms`
// in devices_msg.yaml; `decodeMsg` stamps them on the patch. A lat/lon patch is dropped
// while another source of HIGHER priority delivered one within ITS `fresh_ms`: when that
// source goes quiet the lower one takes over again, and when it comes back it wins at
// once. Patches with no `positionSource` (every other category) are never arbitrated.
// Every source also keeps its OWN last fix in `attributes[<entry.attribute ?? slot>]`
// (`{ latitude, longitude, altitude, at, fix }`, `at` = server ms of its last message), winner or not,
// so the client can show both. `fix: 'nofix'` = the receiver sent 0,0 (no latitude/longitude then).
export const POSITION_FRESH_MS = 3000;

const sourcesSeen = new WeakMap(); // position -> Map(slot -> { priority, freshMs, at })

const isNullIsland = (p) => p.latitude === 0 && p.longitude === 0;

/**
 * Decides whether the lat/lon of `patch` is applied. When it is not, the position keys of the
 * patch (latitude, longitude, deviceTime and the altitude of the same message) are DELETED
 * from it: the caller then sees a patch with no position (the controller does not announce it).
 */
function gatePosition(position, patch, now) {
  if (!has(patch, 'latitude')) return;
  const drop = () => {
    for (const key of ['latitude', 'longitude', 'altitude', 'altitudeDatum', 'deviceTime']) delete patch[key];
  };
  const slot = patch.positionSource;
  const key = patch.positionAttribute ?? slot;

  // 0,0 is what a NavSatFix carries before the receiver has a fix: not a position, not a sign of life.
  if (isNullIsland(patch)) {
    if (slot !== undefined) position.attributes[key] = { at: now, fix: 'nofix' };
    return drop();
  }
  if (slot === undefined) return;
  position.attributes[key] = {
    latitude: patch.latitude,
    longitude: patch.longitude,
    altitude: patch.altitude,
    at: now,
    fix: 'ok',
  };

  const priority = patch.positionPriority ?? 0;
  const seen = sourcesSeen.get(position) ?? sourcesSeen.set(position, new Map()).get(position);
  seen.set(slot, { priority, freshMs: patch.positionFreshMs ?? POSITION_FRESH_MS, at: now });

  for (const [other, s] of seen) {
    if (other !== slot && s.priority > priority && now - s.at <= s.freshMs) return drop();
  }

  // Attribute only, no Event: near towers the RTK fix comes and goes, and an Event is a DB row plus a
  // snackbar per switch. The hysteresis that would calm the switching itself is open in TODO.md.
  position.attributes.positionSource = slot;
}

const VEHICLE_STATE_KEYS = [
  'armState',
  'flightMode',
  'flightModeRaw',
  'flightPhase',
  'flightPhaseRaw',
  'vtolState',
  'vtolStateRaw',
  'failsafe',
  'flightCheck',
  'systemId',
  'controlSource',
  'controlSourceRaw',
  'controlAuthority',
];

const MISSION_EXEC_KEYS = ['missionExecState', 'missionExecStateRaw', 'missionExecWp', 'missionExecSpeed'];

// ─── mission events ────────────────────────────────────────────────────────────
// The DJI wrapper delivers every event twice (same code and flight-controller stamp). A repeat within
// MISSION_EVENT_REPEAT_MS is dropped; the window, not the stamp alone, so a stamp the wrapper leaves at 0
// does not swallow two real events seconds apart.
export const MISSION_EVENT_REPEAT_MS = 2000;
// How many the device page shows, newest first, in `attributes.missionEvents`.
export const MISSION_EVENTS_KEPT = 8;
// How many command ACKs `attributes.commandAcks` queues, newest first: what can arrive between two broadcasts
// (WS_POSITIONS_INTERVAL_MS) with room to spare.
export const COMMAND_ACKS_KEPT = 8;

const missionEventsSeen = new WeakMap(); // position -> Map(`${raw}|${stamp}` -> ms)

function isRepeat(position, { raw, stamp }, now) {
  const seen = missionEventsSeen.get(position) ?? missionEventsSeen.set(position, new Map()).get(position);
  for (const [key, at] of seen) if (now - at > MISSION_EVENT_REPEAT_MS) seen.delete(key);
  const key = `${raw}|${stamp}`;
  if (seen.has(key)) return true;
  seen.set(key, now);
  return false;
}

const STOP_REASON_TEXT = {
  [MISSION_STOP_REASON.USER]: 'stopped from outside',
  [MISSION_STOP_REASON.MOTORS_STARTING]: 'route asked while the motors were starting',
  [MISSION_STOP_REASON.TAKEOFF_TIMEOUT]: 'auto takeoff timed out',
  [MISSION_STOP_REASON.TAKEOFF_ALTITUDE]: 'auto takeoff did not reach its height',
  [MISSION_STOP_REASON.TAKEOFF_ABNORMAL]: 'auto takeoff failed',
  [MISSION_STOP_REASON.PREEMPTED]: 'preempted by a task of higher priority (joystick control)',
  [MISSION_STOP_REASON.PATH_PLANNING]: 'the route could not be planned',
};

export const stopReasonText = (reason, raw) => STOP_REASON_TEXT[reason] ?? `unknown reason (${raw})`;

// The Event (DB row + snackbar) an operator must see; WP_REACHED and FINISHED have their own paths
// (task progress, the finish service), a COMPLETED stop is the normal end.
function missionEventLog(event) {
  switch (event.kind) {
    case MISSION_EVENT.INTERRUPTED:
      return {
        type: 'warning',
        message:
          event.reasonRaw === 0 ? 'Mission paused by the remote controller' : `Mission interrupted (${event.reasonRaw})`,
      };
    case MISSION_EVENT.RESUMED:
      return { type: 'info', message: 'Mission resumed' };
    case MISSION_EVENT.AVOIDING_OBSTACLE:
      return { type: 'warning', message: 'Mission avoiding an obstacle' };
    case MISSION_EVENT.STOPPED:
      if (event.reason === MISSION_STOP_REASON.COMPLETED) return null;
      return {
        type: event.reason === MISSION_STOP_REASON.USER ? 'info' : 'warning',
        message: `Mission stopped: ${stopReasonText(event.reason, event.reasonRaw)}`,
      };
    default:
      return null;
  }
}

const batteryLowLatched = new WeakSet(); // positions whose battery_low already fired and has not recovered

// Order matters where one reducer reads what an earlier one wrote (`setHome` reads
// latitude/longitude/altitude). `apply(position, patch, effects, now)` mutates `position`
// and may push events (or a `{ missionStopped }` signal) to `effects`.
export const REDUCERS = [
  {
    when: (p) => has(p, 'latitude'),
    apply: (pos, p) => {
      pos.latitude = p.latitude;
      pos.longitude = p.longitude;
      pos.deviceTime = p.deviceTime;
    },
  },
  { when: (p) => has(p, 'altitude'), apply: (pos, p) => (pos.altitude = p.altitude) },
  { when: (p) => has(p, 'altitudeDatum'), apply: (pos, p) => (pos.attributes.altitudeDatum = p.altitudeDatum) },
  { when: (p) => has(p, 'course'), apply: (pos, p) => (pos.course = p.course) },
  { when: (p) => has(p, 'speed'), apply: (pos, p) => (pos.speed = p.speed) },
  {
    when: (p) => has(p, 'batteryLevel'),
    apply: (pos, p, effects, now, options) => {
      const level = Math.round(Number.parseFloat(p.batteryLevel));
      pos.attributes.batteryLevel = level;
      if (!Number.isFinite(level)) return;
      pos.attributes.batteryAt = now;
      const limit = Number.isFinite(options?.lowBatteryPercent) ? options.lowBatteryPercent : BATTERY_LOW_PERCENT;
      // Latched per position (not in `attributes`: it is not telemetry): fires on the way down, re-arms with margin.
      if (level >= limit + BATTERY_LOW_RESET_MARGIN) batteryLowLatched.delete(pos);
      else if (level < limit && !batteryLowLatched.has(pos)) {
        batteryLowLatched.add(pos);
        effects.push({
          type: 'battery_low',
          deviceId: p.deviceId,
          attributes: { action: 'BatteryLow', message: `Battery low: ${level}%`, batteryLevel: level },
        });
      }
    },
  },
  {
    when: (p) => has(p, 'gimbal'),
    apply: (pos, p) => {
      // A source that reports no yaw (only pitch/roll) leaves the yaw UNKNOWN (null), never 0: a 0 would be taken by
      // gimbalRequest as the real yaw of a gimbal pointing north. The cached one is kept when there is one.
      const yaw = p.gimbal.z == null ? pos.attributes.gimbal?.[2] ?? null : round(p.gimbal.z, 1);
      pos.attributes.gimbal = [round(p.gimbal.x, 1), round(p.gimbal.y, 1), yaw];
    },
  },
  {
    when: (p) => has(p, 'obstacle_info'),
    // A sensor may report only some sides (a downward sonar gives just `down`): the
    // others keep their last value (until it expires) instead of turning into NaN.
    apply: (pos, p, _effects, now) => {
      const o = p.obstacle_info;
      const next = [...pos.attributes.obstacle_info];
      const at = [...(pos.attributes.obstacleAt ?? [null, null, null, null, null, null])];
      OBSTACLE_SIDES.forEach((side, i) => {
        const health = o?.[`${side}_health`];
        if (o?.[side] == null && health !== 0) return;
        next[i] = obstacleDistance(o[side], health);
        at[i] = next[i] == null ? null : now;
      });
      pos.attributes.obstacle_info = next;
      pos.attributes.obstacleAt = at;
    },
  },
  // Only the last reading of each, replaced whole (a key the new message leaves out is no longer known), with `at` so the
  // client can tell a frozen one. The rate of the source does not matter: the batcher sends the cache at 2 Hz.
  {
    when: (p) => has(p, 'gps'),
    apply: (pos, p, _effects, now) => {
      const gps = { ...p.gps, at: now };
      for (const key of ['hdop', 'hAcc', 'vAcc']) if (gps[key] != null) gps[key] = round(gps[key], 2);
      pos.attributes.gps = gps;
    },
  },
  {
    when: (p) => has(p, 'attitude'),
    apply: (pos, p, _effects, now) => {
      const { roll, pitch } = p.attitude;
      if (!Number.isFinite(roll) || !Number.isFinite(pitch)) return;
      pos.attributes.attitude = { roll: round(roll, 1), pitch: round(pitch, 1), at: now };
    },
  },
  {
    when: (p) => has(p, 'trajectory'),
    apply: (pos, p, _effects, now) => (pos.attributes.trajectory = { ...p.trajectory, at: now }),
  },
  {
    when: (p) => has(p, 'radio'),
    apply: (pos, p, _effects, now) => (pos.attributes.radio = { ...p.radio, at: now }),
  },
  {
    when: (p) => has(p, 'setHome'),
    apply: (pos) => (pos.attributes.home = [pos.latitude, pos.longitude, pos.altitude]),
  },
  {
    when: (p) => has(p, 'home'),
    apply: (pos, p) => {
      if (!pos.attributes.localOrigin) pos.attributes.home = [...p.home];
    },
  },
  {
    // `attributes.home` is what the client measures heights from and where the vehicle goes back to. For one that
    // reports the origin of its local frame it is that origin: its node returns there, and one saved by hand or
    // restored from the history is of another session. It does NOT move with a later takeoff, so it is not the zero of
    // the mission's heights (those are over each takeoff: missionSafety.takeoffsInOrder).
    when: (p) => has(p, 'localOrigin'),
    apply: (pos, p) => {
      pos.attributes.localOrigin = [...p.localOrigin];
      pos.attributes.home = [...p.localOrigin];
    },
  },
  {
    when: (p) => has(p, 'localposition'),
    apply: (pos, p) => {
      pos.attributes.localposition = [round(p.localposition.x, 2), round(p.localposition.y, 2), round(p.localposition.z, 2)];
      pos.deviceTime = new Date().toISOString();
    },
  },
  {
    // Each source carries a different subset (PX4 vehicle_status all of them, DJI flight_status
    // arm + phase), so only the keys present are written, and a null never wipes what is cached.
    when: (p) => VEHICLE_STATE_KEYS.some((key) => has(p, key)),
    apply: (pos, p, effects) => {
      const before = pos.attributes.failsafe;
      for (const key of VEHICLE_STATE_KEYS) if (p[key] != null) pos.attributes[key] = p[key];
      // Only the transitions: "not reported" (undefined) is not a false, so it neither raises nor clears.
      const now = pos.attributes.failsafe;
      if (now === true && before !== true) effects.push({ failsafe: { deviceId: p.deviceId, active: true } });
      else if (now === false && before === true) effects.push({ failsafe: { deviceId: p.deviceId, active: false } });
    },
  },
  {
    when: (p) => MISSION_EXEC_KEYS.some((key) => has(p, key)),
    apply: (pos, p) => {
      for (const key of MISSION_EXEC_KEYS) if (p[key] != null) pos.attributes[key] = p[key];
    },
  },
  {
    // A stop that is not the normal end leaves the GCS task flying forever unless somebody closes it:
    // `missionStopped` is that signal (positionsModel → EVENTS.DEVICE_MISSION_STOPPED → missionSM).
    when: (p) => has(p, 'missionEvent'),
    apply: (pos, p, effects, now) => {
      const event = p.missionEvent;
      if (isRepeat(pos, event, now)) return;
      const entry = { ...event, at: new Date(now).toISOString() };
      pos.attributes.missionEvents = [entry, ...(pos.attributes.missionEvents ?? [])].slice(0, MISSION_EVENTS_KEPT);
      const log = missionEventLog(event);
      if (log) {
        effects.push({
          type: log.type,
          deviceId: p.deviceId,
          attributes: { action: 'MissionEvent', message: log.message },
        });
      }
      if (event.kind === MISSION_EVENT.STOPPED && event.reason !== MISSION_STOP_REASON.COMPLETED) {
        effects.push({ missionStopped: { deviceId: p.deviceId, reason: event.reason, message: log.message } });
      }
    },
  },
  {
    when: (p) => has(p, 'commandAck'),
    apply: (pos, p, effects, now) => {
      // The last one stays as plain attributes (the raw inspector, the history sampler)...
      pos.attributes.commandAck = p.commandAck;
      pos.attributes.commandAckRaw = p.commandAckRaw;
      pos.attributes.resultCmdAck = p.resultCmdAck;
      pos.attributes.resultCmdAckRaw = p.resultCmdAckRaw;
      // ...but an ACK is an event, not a state: two in one broadcast tick (the batcher sends the newest position
      // only) or two identical ones in a row must both reach the client, so they are queued, newest first.
      // `seq` grows with every ack and with the clock, so it keeps growing across a server restart.
      const acks = pos.attributes.commandAcks ?? [];
      const seq = Math.max(now, (acks[0]?.seq ?? 0) + 1);
      const entry = {
        seq,
        command: p.commandAck,
        commandRaw: p.commandAckRaw,
        result: p.resultCmdAck,
        resultRaw: p.resultCmdAckRaw,
        at: new Date(now).toISOString(),
      };
      pos.attributes.commandAcks = [entry, ...acks].slice(0, COMMAND_ACKS_KEPT);
    },
  },
  {
    when: (p) => has(p, 'wp_reached'),
    apply: (pos, p) => {
      pos.attributes.wp_reached = p.wp_reached;
    },
  },
  {
    when: (p) => has(p, 'sensors_humidity'),
    apply: (pos, p) => {
      // 0 is a valid reading; only a channel the message does not carry is skipped.
      HUMIDITY_CHANNELS.forEach((channel, i) => {
        if (p.sensors_humidity[i] != null) pos.attributes[channel] = p.sensors_humidity[i];
      });
    },
  },
  {
    when: (p) => has(p, 'threat'),
    apply: (pos, p, effects) => {
      const next = alarmFor(p.threat);
      if (next !== 'None' && pos.attributes.alarm !== next) {
        effects.push({
          type: 'warning',
          deviceId: p.deviceId,
          attributes: {
            action: 'Thread',
            message: THREAT_MESSAGE[next],
            // Where the vehicle IS, not what this message carries: a threat message has no
            // position of its own. Earlier reducers already applied the patch's, if any.
            positions: { latitude: pos.latitude, longitude: pos.longitude, altitude: pos.altitude },
          },
        });
      }
      pos.attributes.alarm = next;
    },
  },
];

/**
 * Merges `patch` into `position` (in place) and returns the events to emit. A lat/lon patch
 * that loses the source arbitration (or is 0,0) has its position keys removed from `patch`.
 * @param {object} position
 * @param {TelemetryPatch} patch
 * @param {number} [now] - ms; injected so a test can move the clock
 * @param {{ lowBatteryPercent?: number|null }} [options]
 * @returns {object[]} events for `eventsController.addEvent`, `{ missionStopped: {deviceId, reason, message} }`
 *   for a vehicle that stopped its mission before the end, and `{ failsafe: {deviceId, active} }`
 */
export function applyPatch(position, patch, now = Date.now(), options = {}) {
  const effects = [];
  gatePosition(position, patch, now);
  for (const reducer of REDUCERS) {
    if (reducer.when(patch)) reducer.apply(position, patch, effects, now, options);
  }
  expireObstacles(position.attributes, now);
  return effects;
}
