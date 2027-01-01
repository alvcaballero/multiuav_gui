// Obstacle assistance: a vehicle with its own avoidance stopped in front of something and its task does not advance.
// An agent or the operator looks at the sensors and CHOOSES a manoeuvre the GCS computed and checked
// (obstacleManoeuvres.js); nobody pilots. A choice is bound to a proposal that expires, is checked again with the
// present telemetry, moves one step and is confirmed by telemetry received after the order. An operator order always
// wins. Nothing here touches the onboard avoidance. Attempts are in memory: a restart forgets them.

import { randomUUID } from 'node:crypto';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import {
  ARM_STATE,
  CONTROL_STATE,
  DEVICE_STATUS,
  FLIGHT_MODE,
  FLIGHT_PHASE,
  TASK_TERMINAL_STATUS,
  VEHICLE_TYPE,
} from '../../config/status.js';
import { MANOEUVRE_LIMITS, TELEMETRY_SLOT_TIMEOUT_MS } from '../../config/config.js';
import { CommandType } from '../../config/commandTypes.js';
import { commandsController } from '../../controllers/commands.js';
import { devicesController } from '../../controllers/devices.js';
import { eventsController } from '../../controllers/events.js';
import { commandsModel } from '../commands/commands.js';
import { positionsModel } from '../positions/positions.js';
import { OBSTACLE_SIDES } from '../positions/positionReducers.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { elementItemsModel } from '../markers/elementItems.js';
import { elementGroupsModel } from '../markers/elementGroups.js';
import { elementTypesModel } from '../markers/elementTypes.js';
import { lidarStream } from '../lidar/lidarStream.js';
import { terrainProvider } from '../terrain/terrainProvider.js';
import { missionModel } from './mission.js';
import { missionSMModel } from './missionSM.js';
import { missionControl, MissionControlError, CONTROL_RESULT } from './missionControl.js';
import { missionIncidents } from './missionIncidents.js';
import { DEFAULT_TERRAIN_CLEARANCE_M, sameTakeoff, takeoffsOf } from './missionSafety.js';
import { normalizeMission, ALTITUDE_REF } from './taskGraph.js';
import { courseTo, lidarSectors, toLocal, horizontal, wrap180 } from './obstacleGeometry.js';
import { evaluateManoeuvres, targetOf, MANOEUVRE, MOVES } from './obstacleManoeuvres.js';

export const MANOEUVRE_RESULT = Object.freeze({
  CONFIRMED: 'confirmed', // telemetry showed it
  UNCONFIRMED: 'unconfirmed',
  REFUSED: 'refused', // the device refused, or could not be held first
  CANCELLED: 'cancelled', // an operator order, or somebody else took the vehicle
  STOPPED: 'stopped', // the GCS stopped it: the sensor went silent or the obstacle got close
});
const { CONFIRMED, UNCONFIRMED, REFUSED, CANCELLED, STOPPED } = MANOEUVRE_RESULT;

// What changing between the proposal and the order refuses it
const DRIFT_M = 1;
const HEADING_DRIFT_DEG = 10;
const OBSTACLE_CHANGE_M = 1;
// How close to the target counts as there
const REACHED_M = 1.5;
// Without a flight phase (PX4 over ROS 2 reports none), "in the air" is this high over home
const AIRBORNE_MIN_M = 2;
const CATALOG_RADIUS_M = 200;
const TERRAIN_WAIT_MS = 3000;
// The longest an operator order waits for a move being sent
const ORDER_HOLDBACK_MS = 3000;
const TRAJECTORY_STALE_MS = 10000;
const EARTH_M_PER_DEG = 111320;

const HOLDING_MODES = [FLIGHT_MODE.HOLD, FLIGHT_MODE.MISSION, FLIGHT_MODE.OFFBOARD];
const TAKEN_OVER_MODES = [
  FLIGHT_MODE.RTL,
  FLIGHT_MODE.LAND,
  FLIGHT_MODE.MANUAL,
  FLIGHT_MODE.ASSISTED,
  FLIGHT_MODE.EMERGENCY,
];
const TRACKED_KEYS = ['latitude', 'altitude', 'course', 'speed', 'armState', 'flightMode'];

const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/** The promise's value, or `fallback` after `ms` or on failure. */
async function within(promise, ms, fallback) {
  let timer;
  const timeout = new Promise((resolve) => {
    timer = setTimeout(() => resolve(fallback), ms);
  });
  try {
    return await Promise.race([promise, timeout]);
  } catch (err) {
    logger.warn(`obstacleAssist: ${err.message}`);
    return fallback;
  } finally {
    clearTimeout(timer);
  }
}

/** Catalog elements around a point, as vertical cylinders. */
async function catalogNear({ latitude, longitude }, radiusM) {
  const dLat = radiusM / EARTH_M_PER_DEG;
  const dLng = dLat / Math.cos((latitude * Math.PI) / 180);
  const items = await elementItemsModel.getAllInBounds({
    minLat: latitude - dLat,
    maxLat: latitude + dLat,
    minLng: longitude - dLng,
    maxLng: longitude + dLng,
  });
  return Promise.all(
    items.map(async (item) => {
      const group = await elementGroupsModel.getById(item.groupId);
      const type = group && (await elementTypesModel.getById(group.typeId));
      const geometry = type?.attributes?.geometry;
      const size = geometry?.dimensions ?? {};
      const radiusM =
        geometry?.geometry_type === 'rectangle' ? Math.hypot(size.width ?? 0, size.length ?? 0) / 2 : (size.radius ?? 0);
      return {
        id: item.id,
        name: item.name,
        type: type?.name ?? null,
        latitude: item.latitude,
        longitude: item.longitude,
        radiusM,
        heightM: size.height ?? null,
      };
    })
  );
}

export class obstacleAssist {
  static limits = MANOEUVRE_LIMITS;
  static pollMs = 100;
  static catalogNear = catalogNear;
  // A block no manoeuvre solved: the mission's failure policy (missionFailure.onBlocked, set in server.js).
  static onAttemptsExhausted = null; // ({ taskId, missionId, deviceId, attempts }) => void

  static _seq = 0;
  static _telemetry = new Map(); // deviceId -> { keys: { key: {seq, at} }, stillSince }
  static _blocks = new Map(); // taskId -> { wp, since, start, attempts, reported, pausedByUs }
  static _proposals = new Map(); // proposalId -> { taskId, deviceId, wp, orders, vehicle, sensors, manoeuvres, expiresAt }
  static _orders = new Map(); // deviceId -> how many operator orders were given
  static _jobs = new Map(); // deviceId -> { taskId, cancelled } of the manoeuvre running
  static _listening = false;

  /** Call once at server startup (server.js). */
  static init() {
    if (this._listening) return;
    this._listening = true;
    eventBus.onSafe(EVENTS.TELEMETRY_PATCH, (patch) => this._onTelemetry(patch));
    eventBus.onSafe(EVENTS.EVENT_CREATED, (event) => this._onEvent(event));
    missionControl.orderListeners.add((task, kind, origin) => this._onOrder(task, kind, origin));
  }

  static _onTelemetry(patch) {
    if (patch?.deviceId == null) return;
    const now = Date.now();
    const seq = ++this._seq;
    let seen = this._telemetry.get(patch.deviceId);
    if (!seen) this._telemetry.set(patch.deviceId, (seen = { keys: {}, stillSince: null }));
    for (const key of TRACKED_KEYS) {
      if (patch[key] != null && patch[key] !== 'UNKNOWN') seen.keys[key] = { seq, at: now };
    }
    const speed = patch.speed == null ? NaN : Number(patch.speed);
    if (Number.isFinite(speed)) {
      seen.stillSince = speed < missionControl.stillSpeed ? (seen.stillSince ?? now) : null;
    }
  }

  static _onEvent(event) {
    const { action, code, state, taskId, currentWp } = event?.attributes ?? {};
    if (action !== 'MissionIncident' || code !== 'OBSTACLE_BLOCKED' || state !== 'raised') return;
    if (this._blocks.get(taskId)?.wp === currentWp) return;
    this._blocks.set(taskId, this._newBlock(currentWp, positionsModel.getByDeviceId(event.deviceId)));
  }

  static _onOrder(task, kind, origin) {
    const job = this._jobs.get(task.deviceId);
    if (job && origin === job) return; // the pause and the resume of the manoeuvre itself
    this._orders.set(task.deviceId, (this._orders.get(task.deviceId) ?? 0) + 1);
    if (job) job.cancelled = `an order to ${kind} was given`;
  }

  static _newBlock(wp, position) {
    const { latitude, longitude, altitude } = position ?? {};
    const start = latitude == null || altitude == null ? null : { latitude, longitude, altitude };
    return { wp, since: new Date(), start, attempts: [], reported: false, pausedByUs: false };
  }

  static _blockOf(task, position, incident) {
    let block = this._blocks.get(task.id);
    // It reached the waypoint, ended, or flew away on its own: that block is over.
    const left =
      block?.start && position?.latitude != null
        ? horizontal(toLocal(block.start, position)) > this.limits.maxOffsetM + this.limits.stepM
        : false;
    if (block && (block.wp !== task.currentWp || TASK_TERMINAL_STATUS.includes(task.status) || left)) {
      this._blocks.delete(task.id);
      block = undefined;
    }
    if (!block && incident) {
      block = this._newBlock(task.currentWp, position);
      this._blocks.set(task.id, block);
    }
    return block ?? null;
  }

  // ─── State ──────────────────────────────────────────────────────────────────

  static _age(deviceId, key, now) {
    const at = this._telemetry.get(deviceId)?.keys[key]?.at;
    return at == null ? null : now - at;
  }

  /** Why the vehicle may not be moved now, or null. */
  static _moveProblem({ task, mission, device, position, offered, incidents, now }) {
    const attributes = position?.attributes ?? {};
    const fresh = (key, max = this.limits.sensorMaxAgeMs) => {
      const age = this._age(task.deviceId, key, now);
      return age != null && age <= max;
    };
    if (!offered.has(CommandType.MOVE_RELATIVE)) return 'this device has no relative move command';
    if (deviceModelsModel.platformOf(device?.deviceModel)?.vehicleType !== VEHICLE_TYPE.MULTIROTOR) {
      return 'only a multirotor can be moved';
    }
    if (!device || device.status === DEVICE_STATUS.OFFLINE) return 'the device is offline';
    if (mission?.controlState) return `the mission is ${mission.controlState} by the operator`;
    if (task.controlState && task.controlState !== CONTROL_STATE.PAUSED) {
      return `the task is ${task.controlState}`;
    }
    const bad = incidents.find((i) => i.code === 'FAILSAFE' || i.code === 'LINK_LOST');
    if (bad || attributes.failsafe === true) return bad?.message ?? 'the vehicle reports a failsafe';
    if (!fresh('latitude') || !fresh('altitude') || !fresh('course')) return 'the position or heading telemetry is stale';
    if (!fresh('speed')) return 'the speed telemetry is stale';
    const stillSince = this._telemetry.get(task.deviceId)?.stillSince;
    if (stillSince == null || now - stillSince < this.limits.stillMs) return 'the vehicle is not stopped and holding';
    if (!fresh('armState', TELEMETRY_SLOT_TIMEOUT_MS) || attributes.armState !== ARM_STATE.ARMED) {
      return 'the vehicle is not known to be armed';
    }
    if (!fresh('flightMode', TELEMETRY_SLOT_TIMEOUT_MS) || !HOLDING_MODES.includes(attributes.flightMode)) {
      return `the flight mode (${attributes.flightMode}) is not one the GCS may move it from`;
    }
    const phase = attributes.flightPhase ?? FLIGHT_PHASE.UNKNOWN;
    const home = attributes.home?.[2];
    const high = home != null && position.altitude - home >= AIRBORNE_MIN_M;
    if (phase !== FLIGHT_PHASE.IN_AIR && !(phase === FLIGHT_PHASE.UNKNOWN && high)) {
      return 'the vehicle is not known to be in the air';
    }
    return null;
  }

  /** The task as its plan says it, with the place it takes off from (`takeoff`). */
  static async _definition(task) {
    const plan = await missionModel.getPlanOfMission(task.missionId);
    if (!plan?.missionData) return null;
    const { tasks } = normalizeMission(plan.missionData);
    const def = tasks.find((t) => t.task_id === task.taskKey);
    return def ? { ...def, takeoff: takeoffsOf(tasks).get(def.task_id) ?? null } : null;
  }

  /**
   * How high over the sea (as the vehicle reports it) the relative heights of its task are measured from, null when it
   * is not known. It is the home, which the vehicle sets where it takes off; but one that reports a `localOrigin` has
   * that origin as its home, and it stays where it was when the task takes off from somewhere else.
   */
  static _takeoffAltitude(def, attributes) {
    const [lat, lng] = attributes?.localOrigin ?? [];
    if (lat != null && !(def.takeoff && sameTakeoff(def.takeoff, { lat, lng }))) return null;
    if (attributes?.altitudeDatum) return null; // over the ellipsoid, not over the sea
    return attributes?.home?.[2] ?? null;
  }

  /** The other vehicles heard this session: where they are and what they have left to fly, local to `vehicle`. */
  static async _others(deviceId, vehicle) {
    const paths = new Map();
    const local = (lat, lng, altitude) => ({
      ...toLocal(vehicle, { latitude: lat, longitude: lng }),
      z: altitude == null ? null : altitude - vehicle.altitude,
    });
    for (const position of Object.values(await positionsModel.getAll())) {
      if (Number(position.deviceId) === deviceId || position.receivedAt == null || position.latitude == null) continue;
      const altitude = position.attributes?.altitudeDatum ? null : position.altitude;
      paths.set(Number(position.deviceId), [local(position.latitude, position.longitude, altitude)]);
    }
    for (const actor of missionSMModel.actorsInFlight()) {
      if (actor.deviceId === deviceId) continue;
      const task = await missionModel.getTask(actor.taskId);
      const def = task && (await this._definition(task));
      if (!def) continue;
      const zero = this._takeoffAltitude(def, positionsModel.getByDeviceId(task.deviceId)?.attributes);
      const amsl = def.altitude_ref === ALTITUDE_REF.AMSL;
      const route = (def.wp ?? []).slice(task.currentWp ?? 0).map(({ pos: [lat, lng, h] }) => {
        const altitude = amsl ? h : zero == null || h == null ? null : zero + h;
        return local(lat, lng, altitude);
      });
      paths.set(task.deviceId, [...(paths.get(task.deviceId) ?? []), ...route]);
    }
    return Promise.all(
      [...paths].map(async ([id, path]) => ({ name: await missionControl._name(id), path }))
    );
  }

  /** Clearance over the terrain of each sidestep: at its middle and at its end. */
  static async _terrain(vehicle, home) {
    const sides = [MANOEUVRE.SIDESTEP_LEFT, MANOEUVRE.SIDESTEP_RIGHT];
    const targets = sides.map((type) => targetOf(vehicle, MOVES[type].step(this.limits)));
    const points = targets.flatMap((t) => [
      { lat: (vehicle.latitude + t.latitude) / 2, lng: (vehicle.longitude + t.longitude) / 2 },
      { lat: t.latitude, lng: t.longitude },
    ]);
    if (home) points.push({ lat: home[0], lng: home[1] });
    const answer = await within(
      Promise.resolve().then(() => terrainProvider().elevations(points)),
      TERRAIN_WAIT_MS,
      { elevations: [], reason: 'the terrain provider did not answer' }
    );
    return Object.fromEntries(
      sides.map((type, i) => {
        const ground = [answer.elevations[2 * i], answer.elevations[2 * i + 1]];
        const homeGround = home ? answer.elevations[4] : null;
        if (ground.some((g) => g == null) || (home && homeGround == null)) {
          return [type, { reason: answer.reason ?? 'no elevation data' }];
        }
        // With a home, heights are over its ground (GPS and terrain datums differ); else the altitude as reported.
        const altitude = home ? homeGround + (vehicle.altitude - home[2]) : vehicle.altitude;
        return [type, { clearanceM: altitude - Math.max(...ground) }];
      })
    );
  }

  static async _gather(taskId) {
    const task = await missionModel.getTask(taskId);
    if (!task) throw new MissionControlError(`Task ${taskId} does not exist`, 404, 'NOT_FOUND');
    const mission = await missionModel.getMissionValue(task.missionId);
    const device = await devicesController.getDevice(task.deviceId);
    const offered = new Set((await commandsModel.getCommandTypes(task.deviceId)).map((c) => c.type));
    const def = await this._definition(task);
    const lidar = await lidarStream.snapshot(task.deviceId, this.limits.lidarWaitMs);
    const incidents = missionIncidents.listOpen(task.missionId).filter((i) => i.taskId === task.id);
    const incident = incidents.find((i) => i.code === 'OBSTACLE_BLOCKED') ?? null;
    const abortCommand = await missionControl._command(task.deviceId, 'abort');
    const resumable = Boolean(await missionControl._command(task.deviceId, 'resume'));

    // Everything read from telemetry, at one instant and without awaiting: repeated just before an order is sent.
    const read = () => {
      const now = Date.now();
      const position = positionsModel.getByDeviceId(task.deviceId);
      const attributes = position?.attributes ?? {};
      const sensors = Object.fromEntries(
        OBSTACLE_SIDES.map((side, i) => {
          const at = attributes.obstacleAt?.[i];
          const distanceM = at == null ? null : (attributes.obstacle_info?.[i] ?? null);
          return [side, { distanceM, ageMs: at == null ? null : now - at }];
        })
      );
      const vehicle =
        position?.latitude == null || position.altitude == null
          ? null
          : {
              latitude: position.latitude,
              longitude: position.longitude,
              altitude: position.altitude,
              heading: position.course,
              homeAltitude: attributes.home?.[2] ?? null,
            };
      const moveProblem =
        this._moveProblem({ task, mission, device, position, offered, incidents, now }) ??
        (vehicle ? null : 'the position of the vehicle is not known');
      return { now, position, sensors, vehicle, moveProblem };
    };
    const { now, position, sensors, vehicle, moveProblem } = read();
    const home = vehicle?.homeAltitude == null ? null : position.attributes.home;

    const block = this._blockOf(task, position, incident);
    const flying = missionControl._inFlight(task, mission) && !missionControl._launching(task);
    const aborting = task.controlState === CONTROL_STATE.ABORTING || mission?.controlState === CONTROL_STATE.ABORTING;
    const flightProblem = !flying ? 'the task is not in flight' : aborting ? 'the task is being aborted' : null;

    const state = {
      flightProblem,
      blockProblem: block ? null : 'no obstacle is blocking this task at its current waypoint',
      moveProblem,
      vehicle,
      sensors,
      lidar: lidar ? lidarSectors(lidar) : null,
      catalog: vehicle ? await within(Promise.resolve().then(() => this.catalogNear(vehicle, CATALOG_RADIUS_M)), TERRAIN_WAIT_MS, null) : null,
      others: vehicle ? await this._others(task.deviceId, vehicle) : [],
      terrain: vehicle && !moveProblem ? await this._terrain(vehicle, home) : null,
      block,
      attemptsLeft: Math.max(0, this.limits.maxAttempts - (block?.attempts.length ?? 0)),
      abortCommand,
      resumable,
      minTerrainClearanceM: DEFAULT_TERRAIN_CLEARANCE_M,
    };
    const reread = () => {
      const { sensors, vehicle, moveProblem } = read();
      return { ...state, sensors, vehicle, moveProblem };
    };
    return { task, mission, device, def, position, incident, state, reread, now };
  }

  // ─── Context ────────────────────────────────────────────────────────────────

  static async context(taskId) {
    const { task, device, def, position, incident, state, now } = await this._gather(taskId);
    const attributes = position?.attributes ?? {};
    const { vehicle, block } = state;
    const heading = vehicle?.heading ?? null;

    let previous = vehicle;
    const remainingRoute = (def?.wp ?? []).slice(task.currentWp ?? 0).map(({ pos }, i) => {
      const point = { latitude: pos[0], longitude: pos[1] };
      const leg = previous ? courseTo(previous, point, heading) : null;
      previous = point;
      return { index: (task.currentWp ?? 0) + i, ...point, altitude: pos[2] ?? null, ...leg };
    });
    const next = remainingRoute[0] ?? null;
    const relative = def?.altitude_ref !== ALTITUDE_REF.AMSL;
    const targetAltitude =
      next?.altitude == null ? null : relative ? (this._takeoffAltitude(def, attributes) ?? NaN) + next.altitude : next.altitude;

    const proposalId = randomUUID().slice(0, 8);
    const expiresAt = now + this.limits.proposalTtlMs;
    const manoeuvres = evaluateManoeuvres(state, this.limits).map((m) => ({ id: `${proposalId}.${m.type}`, ...m }));
    for (const [id, p] of this._proposals) if (now - p.expiresAt > 60000) this._proposals.delete(id);
    this._proposals.set(proposalId, {
      taskId: task.id,
      deviceId: task.deviceId,
      wp: task.currentWp,
      orders: this._orders.get(task.deviceId) ?? 0,
      vehicle,
      sensors: state.sensors,
      manoeuvres,
      expiresAt,
    });

    const trajectory = attributes.trajectory;
    return {
      taskId: task.id,
      missionId: task.missionId,
      deviceId: task.deviceId,
      device: device?.name ?? null,
      at: new Date(now).toISOString(),
      controlState: task.controlState ?? null,
      blocked: block
        ? { waypoint: block.wp, since: block.since.toISOString(), sides: incident?.sides ?? null, incidentOpen: Boolean(incident) }
        : null,
      distances: state.sensors,
      heading,
      position: vehicle && {
        latitude: vehicle.latitude,
        longitude: vehicle.longitude,
        altitude: vehicle.altitude,
        heightAboveHomeM: vehicle.homeAltitude == null ? null : vehicle.altitude - vehicle.homeAltitude,
        ageMs: this._age(task.deviceId, 'latitude', now),
      },
      speed: position?.speed ?? null,
      flightMode: attributes.flightMode ?? null,
      flightPhase: attributes.flightPhase ?? null,
      holding: { ok: !state.moveProblem, reason: state.moveProblem },
      nextWaypoint: next && {
        ...next,
        altitudeDiffM: Number.isFinite(targetAltitude) && vehicle ? targetAltitude - vehicle.altitude : null,
      },
      remainingRoute,
      catalogObstacles: state.catalog?.map((o) => ({
        id: o.id,
        name: o.name,
        type: o.type,
        radiusM: o.radiusM,
        heightM: o.heightM,
        ...(vehicle && courseTo(vehicle, o, heading)),
      })) ?? null,
      lidar: state.lidar && { nearestM: state.lidar },
      camera: device?.camera?.length
        ? { available: true, url: `/api/devices/${task.deviceId}/snapshot` }
        : { available: false, url: null },
      trajectory: trajectory && now - trajectory.at <= TRAJECTORY_STALE_MS ? trajectory : null,
      attempts: block?.attempts ?? [],
      attemptsLeft: state.attemptsLeft,
      exhausted: state.attemptsLeft === 0,
      busy: this._jobs.has(task.deviceId),
      resumable: state.resumable,
      manoeuvres,
      expiresAt: new Date(expiresAt).toISOString(),
    };
  }

  // ─── Execution ──────────────────────────────────────────────────────────────

  /** Why the proposed manoeuvre may no longer run as proposed, or null. */
  static _changes(proposal, proposed, gathered) {
    const { task, state } = gathered;
    if (task.currentWp !== proposal.wp) return 'the vehicle advanced to another waypoint';
    if ((this._orders.get(task.deviceId) ?? 0) !== proposal.orders) return 'an order was given since the proposal';
    const current = evaluateManoeuvres(state, this.limits).find((m) => m.type === proposed.type);
    if (!current.valid) return current.reason;
    if (!MOVES[proposed.type]) return null;
    const was = proposal.vehicle;
    const is = state.vehicle;
    if (horizontal(toLocal(was, is)) > DRIFT_M || Math.abs(was.altitude - is.altitude) > DRIFT_M) {
      return 'the vehicle moved since the proposal';
    }
    if (Math.abs(wrap180(was.heading - is.heading)) > HEADING_DRIFT_DEG) return 'the heading changed since the proposal';
    const { side } = MOVES[proposed.type];
    if (proposal.sensors[side].distanceM - state.sensors[side].distanceM > OBSTACLE_CHANGE_M) {
      return `the obstacle on the ${side} side got closer since the proposal`;
    }
    return null;
  }

  static async _revalidate(proposal, proposed) {
    const gathered = await this._gather(proposal.taskId);
    const changed = this._changes(proposal, proposed, gathered);
    if (changed) throw new MissionControlError(`Not executed: ${changed}`, 409, 'CHANGED', [changed]);
    return gathered;
  }

  /**
   * @param {number} taskId
   * @param {{ manoeuvreId: string, resume?: boolean }} body - `resume` also orders the mission resume afterwards
   */
  static async execute(taskId, { manoeuvreId, resume = false } = {}) {
    if (typeof manoeuvreId !== 'string' || typeof resume !== 'boolean') {
      throw new MissionControlError('Body: { manoeuvreId: string, resume?: boolean }', 400, 'BAD_REQUEST');
    }
    const proposal = this._proposals.get(manoeuvreId.split('.')[0]);
    // The whole id: the MCP tools tell a wait (no approval) from a move by it.
    const proposed = proposal?.taskId === taskId ? proposal.manoeuvres.find((m) => m.id === manoeuvreId) : null;
    if (!proposed) {
      throw new MissionControlError('Unknown manoeuvre: ask for the context again', 409, 'PROPOSAL_UNKNOWN');
    }
    const { type } = proposed;
    if (Date.now() > proposal.expiresAt) {
      throw new MissionControlError('The proposal expired: ask for the context again', 409, 'PROPOSAL_EXPIRED');
    }
    if (!proposed.valid) {
      const code = proposed.checks.some((c) => c.name === 'attempts' && c.ok === false) ? 'EXHAUSTED' : 'REFUSED';
      throw new MissionControlError(`Refused: ${proposed.reason}`, 409, code, [proposed.reason]);
    }
    const { deviceId } = proposal;
    // Abort is an operator order like any other: it does not wait for a manoeuvre, it cancels it.
    if (type === MANOEUVRE.ABORT) {
      const answer = await missionControl.abortTask(taskId);
      return { taskId, deviceId, manoeuvre: proposed, result: answer.result, message: answer.message, abort: answer };
    }
    if (this._jobs.has(deviceId)) {
      throw new MissionControlError('A manoeuvre is already running on this device', 409, 'BUSY');
    }
    const job = { taskId, deviceId, cancelled: null };
    this._jobs.set(deviceId, job);
    let outcome;
    try {
      const run = type === MANOEUVRE.WAIT ? this._wait : this._move;
      outcome = await run.call(this, job, proposal, proposed, resume);
    } finally {
      this._jobs.delete(deviceId);
      for (const [id, p] of this._proposals) if (p.deviceId === deviceId) this._proposals.delete(id);
    }
    const context = await this.context(taskId);
    return {
      taskId,
      deviceId,
      manoeuvre: proposed,
      resumed: null,
      ...outcome,
      resumable: context.resumable,
      attemptsLeft: context.attemptsLeft,
      exhausted: context.exhausted,
      context,
    };
  }

  /** Why the running manoeuvre must be left to whoever took over, or null. */
  static async _takenOver(job, mark) {
    if (job.cancelled) return job.cancelled;
    const task = await missionModel.getTask(job.taskId);
    if (!task || TASK_TERMINAL_STATUS.includes(task.status)) return 'the task ended';
    if (task.controlState === CONTROL_STATE.ABORTING) return 'the task is being aborted';
    if ((await missionModel.getMissionValue(task.missionId))?.controlState) return 'the mission was ordered to stop';
    const mode = positionsModel.getByDeviceId(job.deviceId)?.attributes?.flightMode;
    if (this._telemetry.get(job.deviceId)?.keys.flightMode?.seq > mark && TAKEN_OVER_MODES.includes(mode)) {
      return `the vehicle switched to ${mode}`;
    }
    return job.cancelled;
  }

  static _attempt(block, proposed) {
    const attempt = { n: block.attempts.length + 1, type: proposed.type, at: new Date().toISOString(), result: null };
    block.attempts.push(attempt);
    return attempt;
  }

  static async _wait(job, proposal, proposed) {
    const { task, state } = await this._revalidate(proposal, proposed);
    const attempt = this._attempt(state.block, proposed);
    const mark = this._seq;
    const end = Date.now() + this.limits.waitMs;
    for (;;) {
      const reason = await this._takenOver(job, mark);
      if (reason) return this._finish(task, state.block, attempt, CANCELLED, `Cancelled: ${reason}`);
      const progressed = (await missionModel.getTask(job.taskId)).currentWp > proposal.wp;
      if (progressed || Date.now() >= end) {
        const message = progressed ? 'The vehicle went on by itself' : 'Waited, it is still at the same waypoint';
        return this._finish(task, state.block, attempt, CONFIRMED, message, progressed);
      }
      await delay(Math.min(this.pollMs, this.limits.waitMs));
    }
  }

  static async _move(job, proposal, proposed, resume) {
    let gathered = await this._revalidate(proposal, proposed);
    // Held first: the task says it is stopped on purpose, and only a paused task can be resumed afterwards.
    if (gathered.task.controlState !== CONTROL_STATE.PAUSED) {
      const block = gathered.state.block;
      const paused = await missionControl.pauseTask(job.taskId, { origin: job });
      if (job.cancelled) return { result: CANCELLED, message: `Cancelled: ${job.cancelled}` };
      if (paused.result !== CONTROL_RESULT.CONFIRMED) {
        return { result: REFUSED, message: `Not moved, the vehicle could not be held first: ${paused.message}` };
      }
      block.pausedByUs = true;
      gathered = await this._revalidate(proposal, proposed);
    }
    const { task } = gathered;
    const { deviceId } = job;
    if (job.cancelled) return { result: CANCELLED, message: `Cancelled: ${job.cancelled}` };
    // The terrain and the catalog take a while: the sensors and the pose are looked at again, then it is sent at once.
    const state = gathered.reread();
    const late = this._changes(proposal, proposed, { task, state });
    if (late) throw new MissionControlError(`Not executed: ${late}`, 409, 'CHANGED', [late]);

    const target = targetOf(state.vehicle, proposed.moveRelative);
    const attempt = this._attempt(state.block, proposed);
    const done = (result, message) => ({ ...this._finish(task, state.block, attempt, result, message), target });
    const mark = this._seq;
    const sentAt = Date.now();
    const sent = within(
      commandsController.sendCommandDevice({
        deviceId,
        type: CommandType.MOVE_RELATIVE,
        attributes: { ...proposed.moveRelative, speed: this.limits.speedMs },
      }),
      this.limits.timeoutMs,
      null
    );
    // An operator order given now is sent after this move, so that it is the one that stands. It never waits long.
    missionControl.busyDevices.set(deviceId, within(sent, ORDER_HOLDBACK_MS, null));
    const response = await sent;
    missionControl.busyDevices.delete(deviceId);
    if (response && response.state !== 'success') {
      return done(REFUSED, `The device refused it: ${response.msg ?? 'no reason given'}`);
    }

    const { side } = proposed;
    const sideIndex = OBSTACLE_SIDES.indexOf(side);
    const settleMs = Math.min(this.limits.stillMs, 1000);
    for (;;) {
      const reason = await this._takenOver(job, mark);
      if (reason) return done(CANCELLED, `Cancelled: ${reason}`);

      const now = Date.now();
      const position = positionsModel.getByDeviceId(deviceId);
      const at = position.attributes.obstacleAt?.[sideIndex];
      const free = position.attributes.obstacle_info?.[sideIndex];
      const silent = at == null || free == null || now - at > this.limits.sensorMaxAgeMs;
      if (silent || free < this.limits.sensorMarginM) {
        await this._hold(deviceId);
        return done(STOPPED, silent ? `Stopped: the ${side} sensor went silent` : `Stopped: ${free} m on the ${side}`);
      }

      const seen = this._telemetry.get(deviceId);
      const there =
        seen.keys.latitude?.seq > mark &&
        seen.keys.speed?.seq > mark &&
        seen.stillSince != null &&
        seen.keys.speed.at - Math.max(seen.stillSince, sentAt) >= settleMs &&
        horizontal(toLocal(target, position)) <= REACHED_M &&
        Math.abs(position.altitude - target.altitude) <= REACHED_M;
      if (there) break;
      if (now - sentAt >= this.limits.timeoutMs) {
        await this._hold(deviceId);
        return done(UNCONFIRMED, `Telemetry did not show it there within ${this.limits.timeoutMs / 1000} s: held`);
      }
      await delay(Math.min(this.pollMs, this.limits.timeoutMs));
    }

    const outcome = done(CONFIRMED, 'Moved');
    if (!state.resumable) {
      outcome.message = 'Moved. This device cannot resume its mission: abort the task, then a relief can fly the rest';
    } else if (resume) {
      outcome.resumed = await this._resume(job, state.block);
    }
    return outcome;
  }

  static async _resume(job, block) {
    // A pause somebody else ordered is not undone by a manoeuvre.
    if (!block.pausedByUs) return { result: REFUSED, message: 'It was paused before the manoeuvre: resume it yourself' };
    if (job.cancelled) return { result: REFUSED, message: `Not resumed: ${job.cancelled}` };
    try {
      const { result, message } = await missionControl.resumeTask(job.taskId, { origin: job });
      if (result === CONTROL_RESULT.CONFIRMED) block.pausedByUs = false;
      return { result, message };
    } catch (error) {
      if (!(error instanceof MissionControlError)) throw error;
      return { result: REFUSED, message: error.message, errors: error.errors };
    }
  }

  static async _hold(deviceId) {
    const response = await within(
      commandsController.sendCommandDevice({ deviceId, type: CommandType.HOLD }),
      this.limits.timeoutMs,
      null
    );
    if (response?.state !== 'success') logger.error(`obstacleAssist: device ${deviceId} did not accept Hold`);
  }

  static _finish(task, block, attempt, result, message, progressed = false) {
    attempt.result = result;
    attempt.message = message;
    const { id: taskId, missionId, deviceId, currentWp } = task;
    const report = (type, attributes) =>
      eventsController.addEvent({
        type,
        deviceId,
        missionId,
        attributes: { action: 'ObstacleAssist', taskId, currentWp, ...attributes },
      });
    report(result === CONFIRMED ? 'info' : 'warning', {
      code: 'MANOEUVRE',
      manoeuvre: attempt.type,
      result,
      message: `${attempt.type} ${result}. ${message}`,
    });
    if (!progressed && !block.reported && block.attempts.length >= this.limits.maxAttempts) {
      block.reported = true;
      const text = `No attempts left after ${block.attempts.length} manoeuvres: a person or the failure policy decides`;
      report('warning', { code: 'ATTEMPTS_EXHAUSTED', message: text });
      this.onAttemptsExhausted?.({ taskId, missionId, deviceId, attempts: block.attempts });
    }
    return { result, message };
  }
}
