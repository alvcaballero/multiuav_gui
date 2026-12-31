// ─── One compact picture of a mission, for an agent ──────────────────────────────
//
// It goes into an LLM context: short, and no missing value reads as a good one. `null` = no data, and every value from
// telemetry comes with its age.
import { missionModel, MissionNotFoundError } from './mission.js';
import { missionControl } from './missionControl.js';
import { missionCoverageModel } from './missionCoverage.js';
import { missionIncidents } from './missionIncidents.js';
import { missionFailure } from './missionFailure.js';
import { normalizeMission } from './taskGraph.js';
import { positionsModel } from '../positions/positions.js';
import { OBSTACLE_SIDES } from '../positions/positionReducers.js';
import { eventsModel } from '../events.js';
import { devicesController } from '../../controllers/devices.js';
import { haversineMeters } from '../../common/geo.js';
import { missionLogger as logger } from '../../common/logger.js';
import { OBSTACLE_STALE_MS, TELEMETRY_SLOT_TIMEOUT_MS } from '../../config/config.js';
import { TASK_ACTIVE_STATUS, TASK_TERMINAL_STATUS } from '../../config/status.js';

const RECENT_EVENTS = 10;
const MESSAGE_MAX = 160;

const ageOf = (at, now) => (at == null ? null : Math.max(0, now - new Date(at).getTime()));
const ageSeconds = (at, now) => (at == null ? null : Math.round(ageOf(at, now) / 1000));
const known = (value) => (value == null || value === 'UNKNOWN' ? null : value);
const clip = (text) => (text && text.length > MESSAGE_MAX ? `${text.slice(0, MESSAGE_MAX)}…` : text);
/** Without the keys that say nothing (never used for telemetry, where `null` has to show). */
const compact = (object) =>
  Object.fromEntries(
    Object.entries(object).filter(([, v]) => v != null && v !== '' && !(Array.isArray(v) && !v.length))
  );

async function waypointsByTask(missionId) {
  try {
    const plan = await missionModel.getPlanOfMission(missionId);
    return new Map(normalizeMission(plan?.missionData).tasks.map((t) => [t.task_id, t.wp ?? []]));
  } catch (err) {
    logger.warn(`status of mission ${missionId}: its plan cannot be read: ${err.message}`);
    return new Map();
  }
}

/** Horizontal metres from the last known position (as old as `telemetryAgeMs`) to the waypoint it flies to. */
function distanceToNextWp(position, waypoint) {
  if (position?.receivedAt == null || position.latitude == null || !waypoint?.pos) return null;
  const [lat, lon] = Array.isArray(waypoint.pos) ? waypoint.pos : [waypoint.pos.lat, waypoint.pos.lon];
  return Math.round(haversineMeters(position.latitude, position.longitude, lat, lon));
}

async function deviceStatus(deviceId, task, waypoints, now) {
  const device = await devicesController.getDevice(deviceId);
  const position = positionsModel.getByDeviceId(deviceId);
  const attributes = position?.attributes ?? {};
  // Nothing received since the server started: what is cached is from an earlier session.
  const heard = position?.receivedAt != null;
  const telemetryAgeMs = heard ? ageOf(position.receivedAt, now) : null;
  const value = (v) => (heard ? known(v) : null);
  const percent = attributes.batteryAt == null ? NaN : Number(attributes.batteryLevel);
  const obstaclesM = Object.fromEntries(
    OBSTACLE_SIDES.map((side, i) => {
      const at = attributes.obstacleAt?.[i];
      const fresh = heard && at != null && now - at <= OBSTACLE_STALE_MS;
      return [side, fresh ? (attributes.obstacle_info?.[i] ?? null) : null];
    })
  );
  return {
    deviceId,
    name: device?.name ?? null,
    link: device?.status ?? null,
    telemetryAgeMs,
    stale: telemetryAgeMs == null || telemetryAgeMs > TELEMETRY_SLOT_TIMEOUT_MS,
    battery: Number.isFinite(percent)
      ? { percent, ageMs: ageOf(attributes.batteryAt, now) }
      : { percent: null, ageMs: null },
    armState: value(attributes.armState),
    flightMode: value(attributes.flightMode),
    flightPhase: value(attributes.flightPhase),
    failsafe: heard ? (attributes.failsafe ?? null) : null,
    distanceToNextWpM: task ? distanceToNextWp(position, waypoints.get(task.taskKey)?.[task.currentWp ?? 0]) : null,
    obstaclesM,
    supports: await missionControl.supports(deviceId),
  };
}

const countBy = (items, keys) =>
  Object.fromEntries(keys.map((key) => [key, items.filter((item) => item.state === key).length]));

async function coverageCounts(missionId) {
  try {
    const { tasks, targets } = await missionCoverageModel.ofMission(missionId);
    return {
      waypoints: countBy(
        tasks.flatMap((t) => t.waypoints),
        ['captured', 'visited', 'pending', 'unknown']
      ),
      targets: countBy(targets, ['done', 'partial', 'pending', 'unknown']),
    };
  } catch (err) {
    logger.warn(`status of mission ${missionId}: no coverage: ${err.message}`);
    return null;
  }
}

async function recentEvents(missionId, now) {
  const events = await eventsModel.get({ missionId, limit: RECENT_EVENTS });
  return events.map((event) => {
    const { code, state, severity, message } = event.attributes ?? {};
    return compact({
      ageS: ageSeconds(event.eventTime, now),
      type: event.type,
      deviceId: event.deviceId,
      code,
      state,
      severity,
      message: clip(message),
    });
  });
}

export class missionStatusModel {
  /** @throws {MissionNotFoundError} */
  static async ofMission(missionId) {
    const mission = await missionModel.getMissionValue(missionId);
    if (!mission) throw new MissionNotFoundError(missionId);
    const now = Date.now();
    const rows = await missionModel.getTasks({ missionId: mission.id });
    const waypoints = await waypointsByTask(mission.id);

    // The task each device is on: the one it holds, else its next one, else its last.
    const current = new Map();
    for (const row of rows) {
      const held = current.get(row.deviceId);
      if (row.deviceId == null || (held && TASK_ACTIVE_STATUS.includes(held.status))) continue;
      if (!held || TASK_ACTIVE_STATUS.includes(row.status) || TASK_TERMINAL_STATUS.includes(held.status)) {
        current.set(row.deviceId, row);
      }
    }
    const devices = [];
    for (const [deviceId, task] of current) devices.push(await deviceStatus(deviceId, task, waypoints, now));

    return {
      time: new Date(now).toISOString(),
      mission: compact({
        id: mission.id,
        name: mission.name,
        status: mission.status,
        controlState: mission.controlState,
        controlMessage: clip(mission.controlMessage),
        error: clip(mission.errorMessage),
        ageS: ageSeconds(mission.initTime, now),
        tasksClosed: `${rows.filter((t) => TASK_TERMINAL_STATUS.includes(t.status)).length}/${rows.length}`,
      }),
      tasks: rows.map((task) =>
        compact({
          taskId: task.id,
          taskKey: task.taskKey,
          deviceId: task.deviceId,
          status: task.status,
          controlState: task.controlState,
          controlMessage: clip(task.controlMessage),
          wp: `${task.currentWp ?? 0}/${task.totalWp ?? 0}`,
          waitingFor: task.waitState,
          dependsOn: task.dependsOn,
          error: clip(task.errorMessage),
        })
      ),
      devices,
      // In memory: a server restart forgets them (the events below stay).
      openIncidents: missionIncidents.listOpen(mission.id).map((i) =>
        compact({
          code: i.code,
          severity: i.severity,
          deviceId: i.deviceId,
          taskId: i.taskId,
          ageS: ageSeconds(i.since, now),
          sides: i.sides,
          distances: i.distances,
        })
      ),
      // Failed tasks: what `on_failure` asks or did, and the relief proposed or launched.
      decisions: (await missionFailure.list({ missionId: mission.id })).map((d) =>
        compact({
          decisionId: d.id,
          taskId: d.taskId,
          deviceId: d.deviceId,
          policy: d.policy,
          status: d.status,
          choice: d.choice,
          resolvedBy: d.resolvedBy,
          expiresInS: d.status === 'pending' && d.expiresAt ? Math.round((new Date(d.expiresAt) - now) / 1000) : null,
          reason: clip(d.reason),
          proposedPlanId: d.proposal?.planId,
          reliefMissionId: d.reliefMissionId,
        })
      ),
      recentEvents: await recentEvents(mission.id, now),
      coverage: await coverageCounts(mission.id),
    };
  }
}
