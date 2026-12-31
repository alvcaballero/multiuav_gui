/**
 * Mission incidents: what goes wrong with a task in flight, stored as `mission_incident` Events for the operator and
 * the agent. Only transitions (raised / cleared), each debounced both ways. In memory, one entry per device flying a
 * task (missionWpTracking starts, feeds and ends it), no DB work per telemetry sample.
 *
 * A condition is true, false or unknown. Unknown (the vehicle does not report it, no telemetry) changes nothing:
 * no data never clears an incident.
 */

import { eventsController } from '../../controllers/events.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import { OBSTACLE_SIDES } from '../positions/positionReducers.js';
import {
  INCIDENT_RAISE_MS,
  INCIDENT_CLEAR_MS,
  INCIDENT_DEBOUNCE,
  INCIDENT_NO_PROGRESS_MS,
  INCIDENT_PROGRESS_MIN_M,
  INCIDENT_OBSTACLE_M,
  OBSTACLE_STALE_MS,
} from '../../config/config.js';
import { CONTROL_STATE, FLIGHT_PHASE, MISSION_EVENT, MISSION_EXEC_STATE } from '../../config/status.js';

const CODES = {
  FAILSAFE: { severity: 'critical', text: 'The vehicle reports a failsafe', raiseMs: 0 },
  RTH_SUSPECTED: { severity: 'critical', text: 'The vehicle is returning or landing before the end of its route' },
  ON_GROUND: { severity: 'critical', text: 'The vehicle is on the ground before the end of its route' },
  DISARMED: { severity: 'critical', text: 'The vehicle disarmed before the end of its route' },
  // Already debounced by the heartbeat timeout, or by its own time window
  LINK_LOST: { severity: 'warning', text: 'Link with the vehicle lost', raiseMs: 0 },
  NO_PROGRESS: { severity: 'warning', text: 'No progress towards the next waypoint', raiseMs: 0 },
  OBSTACLE_BLOCKED: { severity: 'warning', text: 'Stopped by an obstacle', raiseMs: 0 },
  DEVIATION: { severity: 'warning', text: 'The vehicle is moving away from the next waypoint' },
  MISSION_PAUSED: { severity: 'info', text: 'The mission is paused in the vehicle' },
  TELEMETRY_GAP: { severity: 'info', text: 'Behind the expected waypoint: telemetry may have been missed' },
};

const TICK_MS = 500;
// How close to the last waypoint a landing or a return is the normal end of the route
const END_RADIUS_M = 10;
// After a gap in the position feed this long, the progress window starts again
const SAMPLE_GAP_MS = 10000;
// How long after the vehicle says it is avoiding an obstacle a stall is blamed on it (on top of the stall window)
const AVOIDING_MARGIN_MS = 15000;

function parseDebounce(json) {
  if (!json) return {};
  try {
    return JSON.parse(json);
  } catch (err) {
    logger.warn(`missionIncidents: INCIDENT_DEBOUNCE is not valid JSON, ignored: ${err.message}`);
    return {};
  }
}

const DEFAULTS = Object.freeze({
  emit: (event) => eventsController.addEvent(event),
  clock: () => Date.now(),
  raiseMs: INCIDENT_RAISE_MS,
  clearMs: INCIDENT_CLEAR_MS,
  debounce: parseDebounce(INCIDENT_DEBOUNCE),
  noProgressMs: INCIDENT_NO_PROGRESS_MS,
  progressMinM: INCIDENT_PROGRESS_MIN_M,
  obstacleM: INCIDENT_OBSTACLE_M,
});

let config = { ...DEFAULTS };
const tasks = new Map(); // deviceId -> entry
let timer = null;

const raiseMs = (code) => config.debounce[code]?.raiseMs ?? CODES[code].raiseMs ?? config.raiseMs;
const clearMs = (code) => config.debounce[code]?.clearMs ?? config.clearMs;

function emitIncident(entry, code, state, condition, more = {}) {
  const { deviceId, missionId, taskId, taskKey, currentWp, totalWp } = entry.ctx;
  const { severity, text } = CODES[code];
  const message = state === 'raised' ? text : `Cleared: ${text}`;
  config.emit({
    type: 'mission_incident',
    eventTime: new Date(config.clock()),
    deviceId,
    missionId,
    attributes: {
      action: 'MissionIncident',
      code,
      state,
      severity,
      taskId,
      taskKey,
      currentWp,
      totalWp,
      message,
      ...condition.extra,
      ...more,
    },
  });
}

/** Applies the transition a condition has held long enough for. */
function evaluate(entry, code, now) {
  const c = entry.conditions.get(code);
  const held = now - c.since;
  if (!c.open && c.value && held >= raiseMs(code)) {
    c.open = true;
    c.raisedAt = now;
    emitIncident(entry, code, 'raised', c);
  } else if (c.open && !c.value && held >= clearMs(code)) {
    c.open = false;
    emitIncident(entry, code, 'cleared', c);
  }
}

function set(entry, code, value, now, extra) {
  let c = entry.conditions.get(code);
  if (!c) {
    if (!value) return;
    c = { value: false, open: false, since: now };
    entry.conditions.set(code, c);
  }
  if (c.value !== value) {
    c.value = value;
    c.since = now;
  }
  if (value && extra) c.extra = extra;
  evaluate(entry, code, now);
}

const known = (value) => value != null && value !== 'UNKNOWN';

const staySeconds = (wp) => Number(wp?.action?.stay) || 0;

/** Sides with a fresh distance under the limit. `down` on or near the ground is the ground, not an obstacle. */
function blockedSides(attributes, now) {
  const landed = [FLIGHT_PHASE.ON_GROUND, FLIGHT_PHASE.LANDING].includes(attributes.flightPhase);
  return OBSTACLE_SIDES.filter((side, i) => {
    const distance = attributes.obstacle_info?.[i];
    const at = attributes.obstacleAt?.[i];
    if (distance == null || at == null || now - at > OBSTACLE_STALE_MS) return false;
    return distance < config.obstacleM && !(landed && side === 'down');
  });
}

const isAvoiding = (attributes, now) =>
  Boolean(
    attributes.missionEvents?.some(
      (e) =>
        e.kind === MISSION_EVENT.AVOIDING_OBSTACLE && now - Date.parse(e.at) <= config.noProgressMs + AVOIDING_MARGIN_MS
    )
  );

/** NO_PROGRESS / OBSTACLE_BLOCKED from the distance to the target waypoint. */
function checkProgress(entry, sample, paused, now) {
  if (!config.noProgressMs) return;
  if (paused) {
    entry.progress = null;
    set(entry, 'NO_PROGRESS', false, now);
    set(entry, 'OBSTACLE_BLOCKED', false, now);
    return;
  }

  const { distanceM, altitude, target, previous, acceptanceM, attributes } = sample;
  const { currentWp } = entry.ctx;
  let p = entry.progress;
  let advanced = false;
  if (!p || p.wp !== currentWp || now - p.seenAt > SAMPLE_GAP_MS) {
    advanced = p != null && currentWp > p.wp;
    // The plan keeps the vehicle at the waypoint it has just reached
    const graceUntil = advanced ? now + staySeconds(previous) * 1000 : (p?.graceUntil ?? 0);
    p = entry.progress = { wp: currentWp, best: distanceM, altitude, movedAt: now, graceUntil };
  }
  p.seenAt = now;

  let moved = advanced;
  if (distanceM < p.best - config.progressMinM) {
    p.best = distanceM;
    moved = true;
  }
  // Climbing or descending is progress too: a takeoff does not get closer on the map
  if (Number.isFinite(altitude)) {
    if (!Number.isFinite(p.altitude)) p.altitude = altitude;
    else if (Math.abs(altitude - p.altitude) > config.progressMinM) {
      p.altitude = altitude;
      moved = true;
    }
  }
  if (moved) {
    p.movedAt = now;
    set(entry, 'NO_PROGRESS', false, now);
    set(entry, 'OBSTACLE_BLOCKED', false, now);
    return;
  }

  const atTarget = distanceM <= Math.max(acceptanceM * 3, END_RADIUS_M);
  const limit = config.noProgressMs + (atTarget ? staySeconds(target) * 1000 : 0);
  if (now - Math.max(p.movedAt, p.graceUntil) < limit) return; // not known yet

  const sides = blockedSides(attributes, now);
  const avoiding = isAvoiding(attributes, now);
  const blocked = sides.length > 0 || avoiding;
  set(entry, 'OBSTACLE_BLOCKED', blocked, now, {
    sides,
    distances: Object.fromEntries(sides.map((s) => [s, attributes.obstacle_info[OBSTACLE_SIDES.indexOf(s)]])),
    vehicleAvoiding: avoiding,
  });
  set(entry, 'NO_PROGRESS', !blocked, now);
}

export class missionIncidents {
  static init() {
    eventBus.onSafe(EVENTS.DEVICE_FAILSAFE, (signal) => this.failsafe(signal));
    timer ??= setInterval(() => this.tick(), TICK_MS);
    timer.unref();
  }

  /** For tests: replaces the clock, the event sink and the settings, and forgets every task. */
  static configure(overrides = {}) {
    config = { ...DEFAULTS, ...overrides };
    tasks.clear();
  }

  /**
   * A task starts being tracked on a device; the one the device had before is closed.
   * @param {{deviceId:number, missionId:number, taskId:number, taskKey:string, currentWp:number, totalWp:number}} ctx
   * @param {object} [attributes] the cached position attributes, so a failsafe already on is raised now
   */
  static start(ctx, attributes) {
    if (tasks.get(ctx.deviceId)?.ctx.taskId === ctx.taskId) return this.update(ctx.deviceId, ctx);
    this.end(ctx.deviceId);
    // Tracking that starts past the first waypoint (a server restart) is of a vehicle already flying
    const entry = { ctx: { ...ctx }, conditions: new Map(), flew: ctx.currentWp > 0, progress: null };
    tasks.set(ctx.deviceId, entry);
    if (attributes?.failsafe === true) set(entry, 'FAILSAFE', true, config.clock());
  }

  static update(deviceId, { currentWp, totalWp }) {
    const entry = tasks.get(deviceId);
    if (!entry) return;
    entry.ctx.currentWp = currentWp;
    entry.ctx.totalWp = totalWp;
  }

  /** The task ended: its open incidents are closed, saying whether the condition still held. */
  static end(deviceId) {
    const entry = tasks.get(deviceId);
    if (!entry) return;
    tasks.delete(deviceId);
    for (const [code, c] of entry.conditions) {
      if (!c.open) continue;
      emitIncident(entry, code, 'cleared', c, {
        taskEnded: true,
        stillHolding: c.value,
        message: `Closed, the task ended: ${CODES[code].text}`,
      });
    }
  }

  /** What the GCS ordered (CONTROL_STATE or null): standing still, or going home, because it was told to is normal. */
  static setControl(deviceId, controlState) {
    const entry = tasks.get(deviceId);
    if (!entry) return;
    entry.paused = controlState === CONTROL_STATE.PAUSING || controlState === CONTROL_STATE.PAUSED;
    entry.aborting = controlState === CONTROL_STATE.ABORTING;
  }

  static setLink(deviceId, lost) {
    const entry = tasks.get(deviceId);
    if (!entry) return;
    entry.progress = null;
    set(entry, 'LINK_LOST', lost, config.clock());
  }

  /** Telemetry's failsafe flag changed: an incident on a task, else (only when it starts) a plain warning. */
  static failsafe({ deviceId, active }) {
    const entry = tasks.get(deviceId);
    if (entry) return set(entry, 'FAILSAFE', active, config.clock());
    if (!active) return;
    config.emit({
      type: 'warning',
      deviceId,
      attributes: { action: 'Failsafe', message: 'The vehicle reports a failsafe' },
    });
  }

  /**
   * One position sample of a tracked device.
   * @param {number} deviceId
   * @param {object} sample - `anomalies` (missionSignals), the cached position `attributes`, `distanceM` to the
   *   `target` waypoint, the `previous` one, `altitude` and `acceptanceM`
   */
  static observe(deviceId, sample) {
    const entry = tasks.get(deviceId);
    if (!entry) return;
    const now = config.clock();
    const { anomalies, attributes, distanceM } = sample;
    const { currentWp, totalWp } = entry.ctx;
    const seen = new Set(anomalies);

    // A first waypoint on the takeoff point counts as reached on the ground: the waypoint only tells for a vehicle that
    // does not report its phase.
    if (known(attributes.flightPhase) ? attributes.flightPhase === FLIGHT_PHASE.IN_AIR : currentWp > 0) entry.flew = true;
    // Before the first takeoff, at the end of the route and once aborted, being disarmed, landed or landing is normal
    const normal =
      !entry.flew ||
      entry.aborting ||
      currentWp >= totalWp ||
      attributes.wp_reached >= totalWp ||
      (currentWp === totalWp - 1 && distanceM <= END_RADIUS_M);
    const flight = (code, reported) => {
      if (!known(reported)) return;
      set(entry, code, seen.has(code) && (!normal || Boolean(entry.conditions.get(code)?.open)), now);
    };
    flight('RTH_SUSPECTED', attributes.flightMode);
    flight('ON_GROUND', attributes.flightPhase);
    flight('DISARMED', attributes.armState);

    if (seen.has('FAILSAFE')) set(entry, 'FAILSAFE', true, now);
    else if (attributes.failsafe === false || known(attributes.flightMode)) set(entry, 'FAILSAFE', false, now);

    // An aborted vehicle no longer flies its route: neither its progress nor its direction mean anything
    const paused = entry.paused || entry.aborting || attributes.missionExecState === MISSION_EXEC_STATE.PAUSED;
    if (known(attributes.missionExecState)) set(entry, 'MISSION_PAUSED', seen.has('MISSION_PAUSED'), now);
    set(entry, 'DEVIATION', seen.has('DEVIATION') && !entry.aborting, now);
    set(entry, 'TELEMETRY_GAP', seen.has('TELEMETRY_GAP') && entry.flew && !paused, now);
    set(entry, 'LINK_LOST', false, now);

    checkProgress(entry, sample, paused, now);
  }

  /** Completes the debounces that are due, with or without telemetry. */
  static tick() {
    const now = config.clock();
    for (const entry of tasks.values()) {
      for (const code of entry.conditions.keys()) evaluate(entry, code, now);
    }
  }

  /** @returns {object[]} the incidents open now, of one mission or of all */
  static listOpen(missionId) {
    const open = [];
    for (const { ctx, conditions } of tasks.values()) {
      if (missionId != null && ctx.missionId !== Number(missionId)) continue;
      for (const [code, c] of conditions) {
        if (!c.open) continue;
        const { severity, text } = CODES[code];
        open.push({ code, severity, message: text, ...ctx, since: new Date(c.raisedAt), ...c.extra });
      }
    }
    return open;
  }
}
