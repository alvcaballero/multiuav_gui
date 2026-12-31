// What the operator may order, and how incidents, failure decisions, order results, obstacle readings and coverage
// read on screen. Pure, so server/test can run it (the client has no test runner): imports carry their `.js`.

import { ARM_STATE, FLIGHT_PHASE } from './vehicleState.js';

// ─── What was ordered (`controlState`) and what the vehicles did ─────────────

const CONTROL_TEXT = {
  pausing: 'Pause ordered, NOT confirmed',
  paused: 'Paused',
  resuming: 'Resume ordered, NOT confirmed',
  aborting: 'Aborting',
};

export const controlText = (controlState) =>
  controlState ? (CONTROL_TEXT[controlState] ?? controlState) : null;

const PAUSE_STATES = ['pausing', 'paused', 'resuming'];

const RESULT = {
  confirmed: { label: 'Confirmed', severity: 'success' },
  unconfirmed: { label: 'NOT confirmed', severity: 'warning' },
  refused: { label: 'Refused', severity: 'error' },
  unsupported: { label: 'Not supported', severity: 'error' },
};

/** Anything not known to be `confirmed` is shown as not done. */
export const resultStyle = (result) => RESULT[result] ?? RESULT.unconfirmed;

const ABORT_ACTION = {
  return_home: 'returns home',
  stopped_no_return: 'stopped and hovering, it does NOT return',
  not_launched: 'was not launched',
};

export const resultText = (result) =>
  [
    resultStyle(result.result).label,
    result.message,
    ABORT_ACTION[result.action] && !result.message ? ABORT_ACTION[result.action] : null,
    result.resumable === false ? 'cannot be resumed from the GCS' : null,
  ]
    .filter(Boolean)
    .join(' · ');

// ─── Which buttons ───────────────────────────────────────────────────────────

const AIR_PHASES = [FLIGHT_PHASE.TAKEOFF, FLIGHT_PHASE.IN_AIR, FLIGHT_PHASE.LANDING];

export const isAirborne = (attributes) =>
  attributes?.armState === ARM_STATE.ARMED || AIR_PHASES.includes(attributes?.flightPhase);

const IN_FLIGHT = ['loaded', 'commanded', 'running'];
// Closed (or past its last waypoint) with the vehicle maybe still up.
const MAY_STILL_FLY = ['error', 'complete'];
const ACTIVE = ['loaded', 'commanded', 'running'];

/** The device flies, or is about to fly, another task: what it does in the air is not the closed one's. */
export const busyElsewhere = (missions, deviceId, taskId) =>
  Object.values(missions).some(
    (mission) =>
      mission.status === 'running' &&
      Object.values(mission.tasks).some(
        (t) => t.id !== taskId && t.deviceId === deviceId && ACTIVE.includes(t.status),
      ),
  );

const NO_ACTIONS = { pause: false, resume: false, abort: false };

/**
 * The orders offered on a task. The server has the last word. A mission still `init` has its Cancel instead. A closed
 * task keeps Abort while its vehicle is in the air: the client cannot know whether the server still holds it, so the
 * server may refuse.
 */
export const taskActions = (task, mission, { airborne = false, busy = false } = {}) => {
  if (!mission || mission.status === 'init') return NO_ACTIONS;
  const paused = PAUSE_STATES.includes(task.controlState);
  // Held before its takeoff: resume releases it.
  if (task.status === 'init')
    return { ...NO_ACTIONS, resume: paused && mission.status === 'running' };
  const flying = mission.status === 'running' && IN_FLIGHT.includes(task.status);
  if (flying) {
    const aborting = task.controlState === 'aborting' || mission.controlState === 'aborting';
    if (aborting) return { ...NO_ACTIONS, abort: true };
    return { pause: task.controlState !== 'paused', resume: paused, abort: true };
  }
  const stillUp = MAY_STILL_FLY.includes(task.status) && airborne && !busy;
  return { ...NO_ACTIONS, abort: stillUp };
};

/**
 * The orders offered on a whole mission. `resumes` are the tasks a mission resume restarts.
 * @param {{ airborneDeviceIds?: number[] }} seen devices of this mission in the air and on no other mission
 */
export const missionActions = (mission, { airborneDeviceIds = [] } = {}) => {
  if (mission.status === 'init') return { ...NO_ACTIONS, resumes: [] };
  const tasks = Object.values(mission.tasks);
  if (mission.status !== 'running') {
    return { ...NO_ACTIONS, abort: airborneDeviceIds.length > 0, resumes: [] };
  }
  const resumes = tasks.filter((t) => PAUSE_STATES.includes(t.controlState));
  if (mission.controlState === 'aborting') return { ...NO_ACTIONS, abort: true, resumes: [] };
  return {
    pause: mission.controlState !== 'paused',
    resume: PAUSE_STATES.includes(mission.controlState) || resumes.length > 0,
    abort: true,
    resumes,
  };
};

export const canAskRelief = (task, mission) =>
  Boolean(mission) && mission.status !== 'init' && ['error', 'cancelled'].includes(task.status);

/** One click, unless it brings vehicles down or starts several of them again. */
export const needsConfirmation = (order, scope, resumes = []) =>
  order === 'abort' || (order === 'resume' && scope === 'mission' && resumes.length > 1);

// ─── Incidents ───────────────────────────────────────────────────────────────

const INCIDENT_TEXT = {
  FAILSAFE: 'The vehicle reports a failsafe',
  RTH_SUSPECTED: 'Returning or landing before the end of its route',
  ON_GROUND: 'On the ground before the end of its route',
  DISARMED: 'Disarmed before the end of its route',
  LINK_LOST: 'Link with the vehicle lost',
  NO_PROGRESS: 'No progress towards the next waypoint',
  OBSTACLE_BLOCKED: 'Stopped by an obstacle',
  DEVIATION: 'Moving away from the next waypoint',
  MISSION_PAUSED: 'The mission is paused in the vehicle',
  TELEMETRY_GAP: 'Telemetry may have been missed',
};

const SEVERITY_ORDER = { critical: 0, warning: 1, info: 2 };
const incidentKey = (taskId, code) => `${taskId}:${code}`;

/** The incidents map after one `mission_incident` Event. A cleared one is kept, closed: a late seed must not reopen it. */
export const applyIncidentEvent = (incidents, event, now) => {
  const { action, code, state, severity, taskId, message } = event?.attributes ?? {};
  if (action !== 'MissionIncident' || taskId == null) return incidents;
  return {
    ...incidents,
    [incidentKey(taskId, code)]: {
      code,
      severity,
      taskId,
      missionId: event.missionId,
      message: state === 'raised' ? message : null,
      open: state === 'raised',
      updatedAt: now,
    },
  };
};

/**
 * The incidents map after reading `openIncidents` of one mission. What an Event said after the request left wins.
 * @param {number} requestedAt when the request was sent, same clock as `updatedAt`
 */
export const seedIncidents = (incidents, missionId, openIncidents, requestedAt, now) => {
  const next = Object.fromEntries(
    Object.entries(incidents).filter(
      ([, i]) => i.missionId !== missionId || i.updatedAt >= requestedAt,
    ),
  );
  for (const incident of openIncidents) {
    const key = incidentKey(incident.taskId, incident.code);
    if (next[key]) continue;
    next[key] = {
      code: incident.code,
      severity: incident.severity,
      taskId: incident.taskId,
      missionId,
      message: null,
      open: true,
      updatedAt: now,
    };
  }
  return next;
};

/** Open incidents of a task or a mission, the worst first. */
export const openIncidents = (incidents, { taskId, missionId }) =>
  Object.values(incidents)
    .filter((i) => i.open && (taskId != null ? i.taskId === taskId : i.missionId === missionId))
    .sort((a, b) => (SEVERITY_ORDER[a.severity] ?? 3) - (SEVERITY_ORDER[b.severity] ?? 3));

const SEVERITY_TEXT = { critical: 'Critical', warning: 'Warning', info: 'Info' };

export const incidentText = (incident) =>
  `${SEVERITY_TEXT[incident.severity] ?? 'Warning'}: ${incident.message ?? INCIDENT_TEXT[incident.code] ?? incident.code}`;

// ─── Failure decisions ───────────────────────────────────────────────────────

/** A decision row arriving. A resolved one never turns pending again (an answer that left before the socket's news). */
export const upsertDecision = (decisions, row, now) => {
  const current = decisions[row.id];
  if (current?.status === 'resolved' && row.status === 'pending' && current.taskId === row.taskId) {
    return decisions;
  }
  return { ...decisions, [row.id]: { ...row, updatedAt: now } };
};

/** After reading the pending ones: what was pending before the request and is not in the answer was resolved. */
export const mergeDecisions = (decisions, pending, requestedAt, now) => {
  const listed = new Set(pending.map((row) => row.id));
  const kept = Object.fromEntries(
    Object.entries(decisions).filter(
      ([, d]) => d.status !== 'pending' || listed.has(d.id) || d.updatedAt >= requestedAt,
    ),
  );
  return pending.reduce((all, row) => upsertDecision(all, row, now), kept);
};

export const pendingDecisions = (decisions) =>
  Object.values(decisions)
    .filter((d) => d.status === 'pending')
    .sort((a, b) => a.id - b.id);

// ─── Obstacle context ────────────────────────────────────────────────────────

const NOTHING_IN_RANGE_M = 100;

/** `null` is no data, which is not the same as free. */
export const readingText = ({ distanceM, ageMs } = {}) => {
  if (distanceM == null) return 'no data';
  const distance =
    distanceM >= NOTHING_IN_RANGE_M ? 'nothing in range' : `${distanceM.toFixed(1)} m`;
  return ageMs == null
    ? `${distance} (age unknown)`
    : `${distance} (${(ageMs / 1000).toFixed(1)} s ago)`;
};

/** The proposal's end on this browser's clock: both dates of the answer are the server's. */
export const localExpiry = (context, now) =>
  new Date(now + (Date.parse(context.expiresAt) - Date.parse(context.at))).toISOString();

const MANOEUVRE_TEXT = {
  wait: 'Wait',
  climb: 'Climb',
  sidestep_left: 'Step to the left',
  sidestep_right: 'Step to the right',
  skip_waypoint: 'Skip the waypoint',
  abort: 'Abort this robot',
};

export const manoeuvreText = ({ type, moveRelative }) => {
  const metres = moveRelative ? Math.abs(moveRelative.dy || moveRelative.dz) : null;
  return `${MANOEUVRE_TEXT[type] ?? type}${metres ? ` ${metres} m` : ''}`;
};

// ─── Coverage ────────────────────────────────────────────────────────────────

/** `coverage.waypoints` of the mission status. Only `captured` is proof: the rest is never summed as done. */
export const coverageText = (coverage) => {
  const w = coverage?.waypoints;
  if (!w) return null;
  return `Coverage (waypoints): ${w.captured} captured · ${w.visited} visited, no capture proof · ${w.pending} pending · ${w.unknown} unknown`;
};
