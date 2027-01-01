// Relief (`reassign`): a NEW plan with what a failed task left, flown by a free device as a mission of its own
// (`parentMissionId`, relation 'relief'). Two steps, both a person's: `propose` stores the plan and says what it found,
// `launch` flies exactly that plan after looking at everything again. Nothing here launches on its own.
import { missionLogger as logger } from '../../common/logger.js';
import { haversineMeters } from '../../common/geo.js';
import { DEVICE_TIMEOUT_MS } from '../../config/config.js';
import { TASK_STATUS, DEVICE_STATUS, ARM_STATE, FLIGHT_PHASE, ON_FAILURE } from '../../config/status.js';
import sequelize from '../../common/sequelize.js';
import { devicesController } from '../../controllers/devices.js';
import { positionsModel } from '../positions/positions.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { closestPointsBetweenSegments } from '../collision/geometry.js';
import { INTER_ROUTE_DEFAULTS } from '../collision/collisionDetector.js';
import { terrainProvider } from '../terrain/terrainProvider.js';
import { missionModel, oneAtATime } from './mission.js';
import { missionPlanModel } from './missionPlan.js';
import { missionControl } from './missionControl.js';
import { missionSMModel } from './missionSM.js';
import { missionCoverageModel } from './missionCoverage.js';
import { missionFailure, DECISION_STATUS, RESOLVED_BY, MissionDecisionError } from './missionFailure.js';
import { preflight } from './preflight.js';
import { deviceHolds } from './deviceAvailability.js';
import { PROBLEM_LEVEL } from './missionValidator.js';
import { groundsOf, isAerialVehicleType, landingOf, sameTakeoff, takeoffsOf } from './missionSafety.js';
import { normalizeMission, descendants, topologicalOrder, ALTITUDE_REF } from './taskGraph.js';
import { reliefRoute } from './reliefRoute.js';

export const RELIEF_RELATION = 'relief';

const RELIEVABLE = [TASK_STATUS.ERROR, TASK_STATUS.CANCELLED];
const NOT_FLOWN = [TASK_STATUS.INIT, TASK_STATUS.SKIPPED];
const DONE = [TASK_STATUS.COMPLETED, TASK_STATUS.END];
const OPEN = [TASK_STATUS.INIT, TASK_STATUS.LOADED, TASK_STATUS.COMMANDED, TASK_STATUS.RUNNING];
const EARTH_M_PER_DEG = 111320;
const SEPARATION_M = INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD;

const refuse = (message, code, status = 409, problems) =>
  Object.assign(new MissionDecisionError(message, status, code), { problems });

const problem = (level, code, device, message, task = null) => ({ level, code, task, device, message });
const error = (...args) => problem(PROBLEM_LEVEL.ERROR, ...args);
const warning = (...args) => problem(PROBLEM_LEVEL.WARNING, ...args);
const isError = (p) => p.level === PROBLEM_LEVEL.ERROR;

const fixOf = (position) => {
  const { latitude: lat, longitude: lng } = position ?? {};
  return Number.isFinite(lat) && Number.isFinite(lng) && !(lat === 0 && lng === 0) ? [lat, lng] : null;
};

/**
 * Metres between two `[lat, lng, height]` polylines. `flat` ignores the heights (not comparable); `rise`: how much
 * higher the zero of the heights of `b` is.
 */
function pathDistance(a, b, { flat = false, rise = 0 } = {}) {
  const [lat0, lng0] = a[0];
  const cos = Math.cos((lat0 * Math.PI) / 180);
  const legs = (path) => {
    const zero = path === b ? rise : 0;
    const points = path.map(([lat, lng, h]) => ({
      x: (lng - lng0) * EARTH_M_PER_DEG * cos,
      y: (lat - lat0) * EARTH_M_PER_DEG,
      z: flat ? 0 : (h ?? 0) + zero,
    }));
    if (points.length === 1) points.push(points[0]);
    return points.slice(1).map((end, i) => ({ start: points[i], end }));
  };
  let best = Infinity;
  for (const one of legs(a)) {
    for (const other of legs(b)) best = Math.min(best, closestPointsBetweenSegments(one, other).distance);
  }
  return best;
}

/** What a task of the relief flies, from the ground it takes off from. */
const flownPath = (task) => [[task.wp[0].pos[0], task.wp[0].pos[1], 0], ...task.wp.map((wp) => wp.pos)];
const isRelative = (task) => (task.altitude_ref ?? ALTITUDE_REF.RELATIVE) === ALTITUDE_REF.RELATIVE;

export class missionRelief {
  static positionMaxAgeMs = DEVICE_TIMEOUT_MS;

  /** Everything about the failed task that does not depend on who relieves it. */
  static async _context(taskId) {
    const task = await missionModel.getTask(taskId);
    if (!task) throw refuse(`Task ${taskId} does not exist`, 'NOT_FOUND', 404);
    if (!RELIEVABLE.includes(task.status)) {
      throw refuse(`Task ${task.taskKey} did not fail (status: ${task.status})`, 'WRONG_STATE');
    }
    const decision = await missionFailure.getByTask(task.id);
    if (decision?.reliefMissionId) {
      throw refuse(`Task ${task.taskKey} already has a relief: mission ${decision.reliefMissionId}`, 'ALREADY_RELIEVED');
    }
    const mission = await missionModel.getMissionValue(task.missionId);
    const graph = normalizeMission((await missionModel.getPlanOfMission(mission.id))?.missionData);
    const def = graph.tasks.find((t) => t.task_id === task.taskKey);
    if (!def) throw refuse(`Task ${task.taskKey} is not in the plan of mission ${mission.id}`, 'WRONG_STATE');
    const rows = await missionModel.getTasks({ missionId: mission.id });

    const failedId = topologicalOrder(graph.tasks).find((id) => graph.tasks.find((t) => t.task_id === id).device === def.device);
    const home = graph.tasks.find((t) => t.task_id === failedId).wp[0].pos;

    return { task, decision, mission, graph, def, rows, home, ...this._dependents(graph, def, rows) };
  }

  /**
   * The dependents that move with the relief: not flown, and waiting for nothing outside it that is not done. One that
   * also waits for a task still open holds the launch; one that also waits for another failure stays where it is.
   */
  static _dependents(graph, def, rows) {
    const byKey = new Map(rows.map((row) => [row.taskKey, row]));
    const downstream = new Set(descendants(graph.tasks, def.task_id));
    const moved = graph.tasks.filter((t) => downstream.has(t.task_id) && NOT_FLOWN.includes(byKey.get(t.task_id)?.status));
    const keys = new Set([def.task_id, ...moved.map((t) => t.task_id)]);
    const issues = [];

    let changed = true;
    while (changed) {
      changed = false;
      for (const t of moved) {
        if (!keys.has(t.task_id)) continue;
        const outside = t.depends_on.filter((dep) => !keys.has(dep) && !DONE.includes(byKey.get(dep)?.status));
        const dead = outside.find((dep) => {
          const row = byKey.get(dep);
          return !OPEN.includes(row?.status) || row.errorMessage?.startsWith('Blocked:');
        });
        if (!dead) continue;
        keys.delete(t.task_id);
        changed = true;
        const message = `${t.task_id} stays in the parent: it also needs ${dead}, which will not complete`;
        issues.push(warning('dependency_lost', t.device, message, t.task_id));
      }
    }
    for (const t of moved.filter((m) => keys.has(m.task_id))) {
      const open = t.depends_on.filter((dep) => !keys.has(dep) && !DONE.includes(byKey.get(dep)?.status));
      if (open.length) {
        const message = `${t.task_id} also waits for ${open.join(', ')}, not finished: launch the relief when it is`;
        issues.push(error('dependency_open', t.device, message, t.task_id));
      }
    }
    return { dependents: moved.filter((t) => keys.has(t.task_id)), issues };
  }

  static _failedVehicle(task, device) {
    const position = positionsModel.getByDeviceId(task.deviceId);
    const fix = fixOf(position);
    const ageMs = position?.receivedAt ? Date.now() - position.receivedAt : null;
    const known = Boolean(
      fix && ageMs != null && ageMs <= this.positionMaxAgeMs && device && device.status !== DEVICE_STATUS.OFFLINE
    );
    const attributes = position?.attributes;
    // Compared with routes over the sea: a height over the ellipsoid counts as not known.
    const altitude = attributes?.altitudeDatum ? null : (position?.altitude ?? null);
    const down = attributes?.armState === ARM_STATE.DISARMED || attributes?.flightPhase === FLIGHT_PHASE.ON_GROUND;
    return {
      deviceId: task.deviceId,
      name: device?.name ?? null,
      position: fix && { latitude: fix[0], longitude: fix[1], altitude },
      ageMs,
      known,
      inAir: known ? !down : null,
    };
  }

  /** Why a device cannot take part in a relief, or null. `moved`: the parent tasks the relief takes away. */
  static _busy(device, hold, context, moved) {
    if (hold.offline) return `${device.name} is offline`;
    const other = hold.returning ?? hold.mission ?? hold.loaded;
    if (other != null) return `${device.name} is busy with mission ${other}`;
    const inParent =
      missionSMModel.actorsInFlight().some((a) => a.deviceId === device.id && a.missionId === context.mission.id) ||
      context.rows.some((row) => row.deviceId === device.id && OPEN.includes(row.status) && !moved.has(row.id));
    if (inParent) return `${device.name} is busy with mission ${context.mission.id}`;
    if (hold.flying) return `${device.name} is armed or in the air (${hold.flying})`;
    return null;
  }

  /** Metres the ground at `from` is over the ground at `to`, null when one is not known. */
  static async _groundOffset(from, to) {
    const { grounds } = await groundsOf(new Map([from, to].map((place, i) => [i, place])), terrainProvider());
    return grounds.get(0) === null || grounds.get(1) === null ? null : grounds.get(0) - grounds.get(1);
  }

  /** The relief's mission data for one device, and what of it could not be checked. */
  static async _plan(context, device, todo) {
    const { mission, graph, def, dependents, home, task } = context;
    const base = fixOf(positionsModel.getByDeviceId(device.id));
    const problems = [];
    // Each task's heights go from the takeoff the plan had for it to the one the relief has: where it is now, and then
    // where its own task before left it.
    const planned = takeoffsOf(graph.tasks);
    let takeoff = { lat: base[0], lng: base[1] };
    const route = async (of, indexes) => {
      const from = planned.get(of.task_id);
      const offset = await this._groundOffset(from, takeoff);
      if (offset === null && isRelative(of) && !sameTakeoff(from, takeoff) && problems.length === 0) {
        const message = 'The ground height difference between the two takeoff points is unknown: heights were NOT corrected';
        problems.push(warning('terrain_offset', device.name, message));
      }
      const cut = reliefRoute({ task: of, todo: indexes, home, base, heightOffset: offset ?? 0 });
      if (cut) takeoff =landingOf({ ...of, wp: cut.wp }, takeoff);
      return cut;
    };

    const tasks = [];
    const source = {};
    const failed = await route(def, todo);
    if (failed) {
      const { wait_for: _wait, min_battery: _min, ...rest } = def;
      tasks.push({ ...rest, device: device.name, depends_on: [], wp: failed.wp });
      source[def.task_id] = failed.source;
    }
    const order = topologicalOrder(graph.tasks);
    const inOrder = [...dependents].sort((a, b) => order.indexOf(a.task_id) - order.indexOf(b.task_id));
    for (const dependent of inOrder) {
      const all = dependent.wp.map((_, i) => i);
      // The failed device's later tasks go to the relief too, over its own place.
      const moves = dependent.device === def.device;
      const own = moves ? await route(dependent, all) : { wp: dependent.wp, source: all };
      if (!own) continue;
      tasks.push({ ...dependent, device: moves ? device.name : dependent.device, wp: own.wp });
      source[dependent.task_id] = own.source;
    }
    const included = new Set(tasks.map((t) => t.task_id));
    const { tasks: _tasks, relief: _previous, ...rest } = graph;
    const data = {
      ...rest,
      name: `${mission.name} relief`,
      tasks: tasks.map((t) => ({ ...t, depends_on: t.depends_on.filter((dep) => included.has(dep)) })),
      relief: { missionId: mission.id, taskId: task.id, tasks: source },
    };
    return { data, problems };
  }

  /**
   * Everything about flying this relief plan NOW: validation, availability, preflight (battery of its roots included)
   * and separation from what is still in the air and from where the failed vehicle is.
   */
  static async _check(context, data, failedVehicle) {
    const flight = await missionPlanModel.assertFlyable(data);
    const problems = [...flight.warnings];
    const moved = new Set(context.rows.filter((r) => data.relief.tasks[r.taskKey]).map((r) => r.id));
    const devices = [...flight.devices.values()];
    const holds = await deviceHolds(devices, { ignoreMissionId: context.mission.id });
    for (const device of devices) {
      const why = this._busy(device, holds.get(device.id), context, moved);
      if (why) problems.push(error('busy', device.name, why));
    }
    for (const found of await preflight({ ...flight, ignoreMissionId: context.mission.id })) {
      if (!['busy', 'loaded', 'offline'].includes(found.code)) problems.push(found);
    }
    for (const device of devices) {
      const reading = positionsModel.getByDeviceId(device.id)?.attributes?.batteryLevel;
      if (reading == null) {
        problems.push(warning('battery_unknown', device.name, `The battery of ${device.name} is unknown: NOT checked`));
      }
    }
    problems.push(...(await this._separation(flight.graph.tasks, failedVehicle, flight.devices)));
    return { flight, problems };
  }

  static async _separation(tasks, failedVehicle, devices) {
    const problems = [];
    const takeoffs = takeoffsOf(tasks);
    const flying = await missionControl.flyingRoutes();
    const near = tasks.flatMap((task) =>
      flying
        .filter((other) => other.deviceId !== devices.get(task.device)?.id && other.path.length)
        .filter((other) => pathDistance(flownPath(task), other.path, { flat: true }) <= SEPARATION_M)
        .map((other) => ({ task, other, from: takeoffs.get(task.task_id) }))
    );
    // Relative heights are over each one's own takeoff: comparable once the ground of both is known.
    const comparable = near.filter(({ task, other }) => isRelative(task) && other.relative && other.takeoff);
    const places = new Map(
      comparable
        .filter(({ other, from }) => !sameTakeoff(from, other.takeoff))
        .flatMap(({ other, from }) => [from, other.takeoff].map((place) => [`${place.lat},${place.lng}`, place]))
    );
    const { grounds } = places.size > 0 ? await groundsOf(places, terrainProvider()) : { grounds: new Map() };
    const groundAt = ({ lat, lng }) => grounds.get(`${lat},${lng}`) ?? null;

    for (const found of near) {
      const { task, other, from } = found;
      let rise = null; // null: the heights cannot be compared, only the horizontal distance counts
      if (comparable.includes(found)) {
        const [mine, its] = [groundAt(from), groundAt(other.takeoff)];
        if (sameTakeoff(from, other.takeoff)) rise = 0;
        else if (mine !== null && its !== null) rise = its - mine;
      }
      const distance = pathDistance(flownPath(task), other.path, rise === null ? { flat: true } : { rise });
      if (distance > SEPARATION_M) continue;
      const how = rise === null ? ' (horizontal: their heights cannot be compared)' : '';
      const message = `${task.task_id} passes ${distance.toFixed(1)} m${how} from what ${other.name} has left to fly`;
      problems.push(error('separation', task.device, message, task.task_id));
    }

    for (const task of tasks) {
      const id = devices.get(task.device)?.id;
      const { position, known, inAir, deviceId, name } = failedVehicle;
      if (!position || deviceId === id) continue;
      const there = [[position.latitude, position.longitude, 0]];
      // Down: only where the relief touches the ground matters. In the air (or not known): all of its route.
      const distance =
        inAir === false
          ? Math.min(...[task.wp[0], task.wp.at(-1)].map((wp) => pathDistance([wp.pos], there, { flat: true })))
          : pathDistance(flownPath(task), there, { flat: true });
      if (distance > SEPARATION_M) continue;
      const message = `${task.task_id} passes ${distance.toFixed(1)} m (horizontal) from where ${name} ${known ? 'is' : 'was last seen'}`;
      problems.push((known ? error : warning)('failed_vehicle', task.device, message, task.task_id));
    }
    return problems;
  }

  static async _evaluate(context, device, hold, todo, failedVehicle) {
    const out = { device, eligible: false, reason: null, problems: [], data: null, distance: Infinity };
    const no = (reason) => Object.assign(out, { reason });
    const moved = new Set(context.rows.filter((r) => context.dependents.some((t) => t.task_id === r.taskKey)).map((r) => r.id));
    const busy = this._busy(device, hold, context, moved);
    if (busy) return no(busy);

    const failed = await devicesController.getDevice(context.task.deviceId);
    const aerial = (d) => isAerialVehicleType(deviceModelsModel.platformOf(d?.deviceModel)?.vehicleType);
    if (failed && aerial(failed) !== aerial(device)) return no(`${device.name} is not the same kind of vehicle`);

    const base = fixOf(positionsModel.getByDeviceId(device.id));
    if (!base) return no(`The position of ${device.name} is unknown`);

    try {
      const { data, problems } = await this._plan(context, device, todo);
      if (data.tasks.length === 0) return no('Nothing to fly');
      const checked = await this._check(context, data, failedVehicle);
      out.data = data;
      out.problems = [...problems, ...checked.problems];
    } catch (err) {
      if (!err.status) throw err;
      return no(err.message);
    }
    const [lat, lng] = out.data.tasks[0].wp[1]?.pos ?? out.data.tasks[0].wp[0].pos;
    out.distance = haversineMeters(base[0], base[1], lat, lng);
    out.reason = out.problems.filter(isError).map((p) => p.message).join('; ') || null;
    out.eligible = out.reason === null;
    return out;
  }

  /**
   * Stores a relief plan and says what it found. Launches nothing.
   * @param {number} taskId the failed task
   * @param {{ deviceId?: number, includeUnproven?: boolean }} [options] without a device: the nearest eligible one, never the one that failed
   */
  static async propose(taskId, { deviceId, includeUnproven = false } = {}) {
    const context = await this._context(taskId);
    const { task, mission, def, dependents, issues } = context;
    const coverage = await missionCoverageModel.ofTask(task.id);
    const todo = [...coverage.pending, ...(includeUnproven ? coverage.unproven : [])].sort((a, b) => a - b);
    const ownTakeoffOnly = todo.every((i) => i === 0 && def.wp[0].type === 'takeoff' && def.wp[0].target_id == null);
    if (ownTakeoffOnly && dependents.length === 0) {
      const unproven = coverage.unproven.length ? ` (${coverage.unproven.length} captures are unproven: includeUnproven)` : '';
      throw refuse(`Task ${task.taskKey} left nothing to fly${unproven}`, 'NOTHING_LEFT');
    }

    const failedDevice = await devicesController.getDevice(task.deviceId);
    const failedVehicle = this._failedVehicle(task, failedDevice);
    const devices = Object.values(await devicesController.getAllDevices());
    if (deviceId != null && !devices.some((d) => d.id === Number(deviceId))) {
      throw refuse(`Device ${deviceId} does not exist`, 'NOT_FOUND', 404);
    }
    const holds = await deviceHolds(devices, { ignoreMissionId: mission.id });
    const evaluated = [];
    for (const device of devices) {
      evaluated.push(await this._evaluate(context, device, holds.get(device.id), todo, failedVehicle));
    }
    const chosen =
      deviceId != null
        ? evaluated.find((c) => c.device.id === Number(deviceId))
        : // Never the one that failed: only a person may say it is fit to fly again.
          evaluated
            .filter((c) => c.eligible && c.device.id !== task.deviceId)
            .sort((a, b) => a.distance - b.distance)[0];

    const problems = [...issues, ...(chosen?.problems ?? [])];
    if (chosen?.device.id === task.deviceId) {
      const message = `${chosen.device.name} is the vehicle that failed (${task.errorMessage ?? 'no reason given'}): check it first`;
      problems.push(warning('same_vehicle', chosen.device.name, message));
    }
    if (chosen && !chosen.data) problems.push(error('device', chosen.device.name, chosen.reason));
    const needsConfirmation = !failedVehicle.known && chosen?.device.id !== task.deviceId;
    if (needsConfirmation) {
      const age = failedVehicle.ageMs == null ? 'never seen' : `last seen ${Math.round(failedVehicle.ageMs / 1000)} s ago`;
      const message = `Where ${failedVehicle.name} is, is unknown (${age}): launching needs confirmFailedUnknown`;
      problems.push(warning('failed_position_unknown', failedVehicle.name, message));
    }
    const movedRows = context.rows.filter((r) => dependents.some((t) => t.task_id === r.taskKey));

    const plan = chosen?.data
      ? await missionPlanModel.create(chosen.data, { name: chosen.data.name, source: RELIEF_RELATION })
      : null;
    const decision = await this._store(context, {
      planId: plan?.id ?? null,
      deviceId: chosen?.device.id ?? null,
      includeUnproven,
      movedTaskIds: movedRows.map((r) => r.id),
    });

    return {
      decisionId: decision.id,
      missionId: mission.id,
      taskId: task.id,
      taskKey: task.taskKey,
      planId: plan?.id ?? null,
      device: chosen ? { id: chosen.device.id, name: chosen.device.name } : null,
      plan: plan?.missionData ?? null,
      waypoints: { pending: coverage.pending, unproven: coverage.unproven, includeUnproven },
      movedTasks: movedRows.map((r) => ({ taskId: r.id, taskKey: r.taskKey, deviceId: r.deviceId })),
      failedVehicle,
      problems,
      canLaunch: Boolean(plan) && !problems.some(isError),
      needsConfirmation,
      candidates: evaluated.map(({ device, eligible, reason }) => ({ deviceId: device.id, name: device.name, eligible, reason })),
    };
  }

  static async _store(context, proposal) {
    const { task, decision } = context;
    let row = decision ?? (await missionFailure.getByTask(task.id));
    if (!row) {
      row = await sequelize.models.MissionDecision.create({
        missionId: task.missionId,
        taskId: task.id,
        deviceId: task.deviceId,
        reason: task.errorMessage ?? null,
        status: DECISION_STATUS.RESOLVED,
        choice: ON_FAILURE.REASSIGN,
        resolvedBy: RESOLVED_BY.OPERATOR,
        resolvedAt: new Date(),
      });
    }
    await row.update({ proposal });
    missionFailure._publish(row);
    return row;
  }

  /**
   * IT TAKES OFF: flies exactly the plan of the last proposal, after checking it all again.
   * @param {number} taskId
   * @param {{ planId: number, confirmFailedUnknown?: boolean }} approval
   */
  static launch(taskId, { planId, confirmFailedUnknown = false } = {}) {
    return oneAtATime(async () => {
      if (!Number.isInteger(planId)) throw refuse('planId (of the proposal) is required', 'BAD_REQUEST', 400);
      const context = await this._context(taskId);
      const { task, mission, decision, dependents, issues, rows } = context;
      if (decision?.proposal?.planId !== planId) {
        throw refuse(`Plan ${planId} is not the current proposal of task ${task.taskKey}`, 'STALE_PROPOSAL');
      }
      if (mission.controlState) {
        throw refuse(`Mission ${mission.id} is ${mission.controlState}`, 'MISSION_HELD');
      }
      const movedRows = rows.filter((r) => dependents.some((t) => t.task_id === r.taskKey));
      const ids = movedRows.map((r) => r.id).join();
      if (ids !== decision.proposal.movedTaskIds.join()) {
        throw refuse('The tasks waiting for this one changed: ask for a new proposal', 'STALE_PROPOSAL');
      }

      const plan = await missionPlanModel.get(planId);
      const failedDevice = await devicesController.getDevice(task.deviceId);
      const failedVehicle = this._failedVehicle(task, failedDevice);
      const { flight, problems } = await this._check(context, plan.missionData, failedVehicle);
      const all = [...issues, ...problems];
      if (all.some(isError)) {
        const why = all.filter(isError).map((p) => p.message).join('; ');
        throw refuse(`Relief not launched: ${why}`, 'RELIEF_REFUSED', 409, all);
      }
      if (!failedVehicle.known && decision.proposal.deviceId !== task.deviceId && confirmFailedUnknown !== true) {
        const message = `Where ${failedVehicle.name} is, is unknown: send confirmFailedUnknown to launch anyway`;
        throw refuse(message, 'FAILED_POSITION_UNKNOWN');
      }

      const launched = await missionModel.launchChecked(
        { plan, flight, problems: all },
        { trigger: 'manual', name: plan.name, parentMissionId: mission.id, relation: RELIEF_RELATION }
      );
      await decision.update({ reliefMissionId: launched.missionId });
      if (!(await missionFailure._resolve(decision.id, ON_FAILURE.REASSIGN, RESOLVED_BY.OPERATOR))) {
        missionFailure._publish(decision);
      }
      await this._closeMoved(context, movedRows, launched.missionId);
      logger.info(`Task ${task.id} of mission ${mission.id} relieved by mission ${launched.missionId}`);
      return { ...launched, parentMissionId: mission.id, movedTasks: movedRows.map((r) => r.taskKey) };
    });
  }

  // So the parent can never fly them again. Leaves first: closing a task skips what depends on it.
  static async _closeMoved({ graph }, movedRows, reliefMissionId) {
    const order = topologicalOrder(graph.tasks).reverse();
    for (const row of [...movedRows].sort((a, b) => order.indexOf(a.taskKey) - order.indexOf(b.taskKey))) {
      await missionModel.editTask({
        id: row.id,
        status: TASK_STATUS.SKIPPED,
        errorMessage: `Moved to relief mission ${reliefMissionId}`,
      });
    }
  }
}
