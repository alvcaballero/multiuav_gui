import { devicesController } from '../../controllers/devices.js';
import { positionsController } from '../../controllers/positions.js';
import { planningController } from '../../controllers/planning.js';
import { eventsController } from '../../controllers/events.js';
import { missionLogger as logger } from '../../common/logger.js';
import { DEVICE_STATUS, REQUEST_STATUS, SCHEDULE_STATUS, SCHEDULE_TRIGGER } from '../../config/status.js';
import { PREFLIGHT_MAX_DISTANCE_M, SCHEDULE_NOTICE_MS } from '../../config/config.js';
import { haversineMeters } from '../../common/geo.js';
import { missionScheduleModel, scheduleSettings, approvalDeadline } from './missionSchedule.js';
import { unverifiedOf } from './preflight.js';
import { availabilityOfAll } from './deviceAvailability.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { requirementsOf } from '../planningRequirements.js';
import { deviceMismatch, leanMissionProfile } from '../planners/plannerSupport.js';
import { categoryModel } from '../category.js';
import { missionModel, oneAtATime } from './mission.js';
import { missionPlanModel, plannerProblems, withFormatVersion } from './missionPlan.js';
import { missionRequestModel } from './missionRequest.js';
import { requestNotices } from './requestNotices.js';
import { formatProblem, PROBLEM_LEVEL } from './missionValidator.js';

/**
 * Where a device takes off from if it leaves now: where it stands. Null (the planner uses the base) when its position is
 * not known or it is not at its base: a plan from there would hide what the preflight refuses (`far`, same distance).
 */
function startOf(position, base) {
  const { latitude, longitude } = position ?? {};
  if (!base || !Number.isFinite(latitude) || !Number.isFinite(longitude)) return null;
  if (latitude === 0 && longitude === 0) return null; // no fix
  const away = haversineMeters(latitude, longitude, Number(base.latitude), Number(base.longitude));
  if (PREFLIGHT_MAX_DISTANCE_M > 0 && !(away <= PREFLIGHT_MAX_DISTANCE_M)) return null;
  return { latitude, longitude };
}

// Why request() refused a request the caller can fix, besides the PLANNER_ERROR codes of the planners registry.
export const REQUEST_ERROR = Object.freeze({
  UNKNOWN_MISSION_TYPE: 'UNKNOWN_MISSION_TYPE',
  // Only for preview(), which answers with an error and stores nothing:
  NO_BASES: 'NO_BASES', // no base assigned to a device
  NO_DEVICES: 'NO_DEVICES', // no device can fly this mission with this planner (offline, busy, unable)
  PLANNING_FAILED: 'PLANNING_FAILED', // the planner refused the request, failed, or gave nothing usable
  PLANNING_TIMEOUT: 'PLANNING_TIMEOUT', // the planner did not answer in its `timeoutS`
});

/** A request preview() refuses; `code` is a REQUEST_ERROR or a PLANNER_ERROR (see controllers/mission.js). */
export class MissionRequestError extends Error {
  constructor(code, message) {
    super(message);
    this.name = 'MissionRequestError';
    this.code = code;
  }
}

// The id a planning is sent to the planner under, NEVER used twice, not even after a restart or with a new database.
// It is not a primary key on purpose: Smart-Flies keeps every plan on disk by this id and answers with it at once,
// so an id used again would give back (and fly) the old plan before the new one is computed.
let lastPlanningJobId = 0;
const nextPlanningJobId = () => {
  lastPlanningJobId = Math.max(lastPlanningJobId + 1, Date.now());
  return lastPlanningJobId;
};

// externalId -> the promise of the request being taken (see request).
const requestsComingIn = new Map();

/** What is said when a request's mission takes off, and only then: the operator's event and ExtApp's `start`. */
export function announceTakeoff(missionId, missionData) {
  requestNotices.start(missionId, missionData);
  eventsController.addEvent({
    type: 'info',
    deviceId: null,
    attributes: { action: 'initMission', message: `Init mission ${missionId}` },
  });
}

const WARNINGS_TOLD = 3;

/** The operator's event for a plan that came with warnings of its planner (nothing without any). The plan keeps all. */
export function announcePlannerWarnings(plan, name) {
  const warnings = plan.warnings ?? [];
  if (warnings.length === 0) return;
  const more = warnings.length > WARNINGS_TOLD ? `; and ${warnings.length - WARNINGS_TOLD} more (see the plan)` : '';
  eventsController.addEvent({
    type: 'warning',
    deviceId: null,
    attributes: {
      action: 'PlannerWarnings',
      planId: plan.id,
      message: `The planner warned about plan ${plan.id} '${name}': ${warnings.slice(0, WARNINGS_TOLD).join('; ')}${more}`,
    },
  });
}

/** The planner's answer as a promise (planRunner never rejects and calls `onResult` once). */
const planWith = (id, planner, missionRequest) =>
  new Promise((resolve) => {
    planningController.startPlanning({
      id,
      planner,
      missionRequest,
      onResult: (plan, opts) => resolve({ plan, opts: opts ?? {} }),
    });
  });

const hasTasks = (plan) => (plan?.tasks?.length ?? 0) > 0 || (plan?.route?.length ?? 0) > 0;

/**
 * The road of a mission request: to a planner, and from its plan to a mission. The rows are missionRequest.js; flying
 * the plan is missionModel's (mission.js), which knows nothing of requests being planned.
 */
export class requestPlanningModel {
  // Stores what was asked (MissionRequest) and sends it to a planner. The mission is created only when its plan
  // arrives (onPlan): a request that gets no plan leaves no mission behind.
  // `id` is the one whoever asks gave it, kept as `externalId`; ours autoincrements. `requestedBy`: REQUESTED_BY, the
  // external system when it is not said.
  // Returns `{ status: 'OK' | 'ERROR', requestId }`.
  // `planner` (optional) is the id of the planner that must plan it (planners.yaml); without it, the default one.
  // A refusal that the caller can fix (unknown mission type, planner unknown / down / not planning this type) comes
  // back as `{ status: 'ERROR', error: { code, message } }`: the controller answers it with an HTTP error.
  // `assignments` (optional, see buildPlannerRequest): the device ↔ base pairs to plan with instead of the saved ones.
  // `schedule` (optional, what parseSchedule gave): the plan is for that date. A MissionSchedule row exists from the
  // answer on (`scheduleId`), and nothing is launched when the plan arrives.
  static async request({ id: rawExternalId, ...asked }) {
    // Normalize the external id to a number at the boundary. The column is INTEGER but
    // SQLite is loosely typed: if the external system posts the id as a string ("118"),
    // an un-coerced value would be stored/queried as text and dedup (missionRequestModel.findAlive)
    // would silently miss a later numeric re-send. Coerce once here so every downstream
    // use (dedup, persistence, ExtApp addressing) sees the same numeric value. Treat
    // null/undefined/'' (Number('') is 0, not NaN) as "no external id".
    const externalId =
      rawExternalId != null && rawExternalId !== '' && !Number.isNaN(Number(rawExternalId))
        ? Number(rawExternalId)
        : null;
    if (externalId == null) return this._take({ externalId, ...asked });

    // The same request twice at once (a double click): the second gets the answer of the first, whose row does not
    // exist yet, so findAlive could not tell.
    if (!requestsComingIn.has(externalId)) {
      const taking = this._take({ externalId, ...asked }).finally(() => requestsComingIn.delete(externalId));
      requestsComingIn.set(externalId, taking);
    }
    return requestsComingIn.get(externalId);
  }

  static async _take({
    externalId,
    requestedBy,
    name,
    objetivo,
    locations,
    meteo,
    planner: plannerId,
    assignments,
    schedule = null,
  }) {
    // Idempotency: the external system may re-send the same request (same externalId).
    // Only dedup against one still being planned or flown: a re-send of it must not
    // spawn a second planning. But a re-send AFTER it ended (refused/failed — e.g. the
    // first attempt refused because every UAV was busy) is a legitimate new attempt
    // and must be allowed to re-plan, so we do NOT short-circuit on those.
    const existing = await missionRequestModel.findAlive(externalId);
    if (existing) {
      logger.warn(`mission request: externalId=${externalId} already active as request ${existing.id}, ignoring re-send`);
      const row = schedule && (await missionScheduleModel.ofRequest(existing.id));
      return { status: 'OK', requestId: existing.id, ...(schedule && { scheduleId: row?.id ?? null }) };
    }

    const asked = { externalId, requestedBy, name, objective: objetivo, locations, assignments };
    const refused = (errorMessage, extra = {}) =>
      missionRequestModel.create({ ...asked, ...extra, status: REQUEST_STATUS.REFUSED, errorMessage });
    // Which planner plans it, decided first: with none available there is nothing to build a request for.
    const refuse = async (code, errorMessage) => {
      const { id: requestId } = await refused(errorMessage);
      return { status: 'ERROR', requestId, error: { code, message: errorMessage } };
    };
    const missionType = planningController.getMissionType(objetivo);
    if (!missionType) return refuse(REQUEST_ERROR.UNKNOWN_MISSION_TYPE, `Unknown mission type: '${objetivo}'`);
    let planner;
    try {
      planner = planningController.selectPlanner(plannerId, missionType);
    } catch (err) {
      return refuse(err.code, err.message);
    }

    const jobId = nextPlanningJobId();
    const missionRequest = await this.buildPlannerRequest({
      id: jobId,
      name,
      locations,
      meteo,
      missionType,
      planner,
      assignments,
      later: schedule != null,
    });
    if (missionRequest == null) {
      const { id: requestId } = await refused('No device is assigned to a base', { planner: planner.id });
      return { status: 'ERROR', requestId };
    }

    if (missionRequest.devices.length == 0) {
      const { id: requestId } = await refused('No devices are available to fly this mission', {
        planner: planner.id,
        devices: [],
      });
      return { status: 'ERROR', requestId };
    }

    const request = await missionRequestModel.create({
      ...asked,
      planner: planner.id,
      devices: missionRequest.devices,
    });
    logger.info(`mission request ${request.id} goes to planner ${planner.id} as job ${jobId}`);

    // Before the planner is asked: its answer looks for this row to know that the plan is not to be flown now.
    const row =
      schedule &&
      (await missionScheduleModel.create({
        ...schedule,
        name: name || `request_${request.id}`,
        requestId: request.id,
        trigger: SCHEDULE_TRIGGER.AUTOMATIC,
        status: SCHEDULE_STATUS.PLANNING,
      }));

    // Detached: the plan arrives later (or never) and onPlan owns what happens then.
    planningController.startPlanning({
      id: jobId,
      planner,
      missionRequest,
      onResult: (plan, opts) => this.onPlan(request.id, plan, opts),
    });

    eventsController.addEvent({
      type: 'info',
      deviceId: null,
      attributes: { action: 'MissionRequest', message: 'Received a mission request and sent it to the planner.' },
    });

    return { status: 'OK', requestId: request.id, ...(row && { scheduleId: row.id }) };
  }

  /** How long the planner of a request may take: a replan has to start that much before the notice. */
  static async planningTimeoutMs(requestId) {
    try {
      const request = await missionRequestModel.get(requestId);
      const missionType = planningController.getMissionType(request.objective);
      return planningController.selectPlanner(request.planner, missionType).timeoutS * 1000;
    } catch (err) {
      logger.warn(`planner of request ${requestId}: ${err.message}`);
      return 0;
    }
  }

  /**
   * Plans a stored request again, for a takeoff still to come: nothing is stored or launched here.
   * @returns {Promise<{ plan: object, warnings: string[] }>} the plan and what the planner warned about
   * @throws {Error} with the reason there is none
   */
  static async replan(requestId) {
    const request = await missionRequestModel.get(requestId);
    const missionType = request && planningController.getMissionType(request.objective);
    if (!missionType) throw new Error(`Request ${requestId} cannot be planned again`);
    const planner = planningController.selectPlanner(request.planner, missionType);
    const jobId = nextPlanningJobId();
    const missionRequest = await this.buildPlannerRequest({
      id: jobId,
      name: request.name,
      locations: request.locations,
      meteo: [],
      missionType,
      planner,
      assignments: request.assignments ?? undefined,
      later: true,
    });
    if (!missionRequest?.devices.length) throw new Error('No assigned device can fly the mission');
    const { plan, opts } = await planWith(jobId, planner, missionRequest);
    if (!hasTasks(plan)) {
      const none = opts.timedOut ? 'The planner did not answer' : 'The planner returned no valid tasks';
      throw new Error(opts.errorMessage ?? none);
    }
    return { plan, warnings: opts.warnings ?? [] };
  }

  /**
   * Plans a mission request and gives the plan back, WITHOUT storing anything or sending anything to a device:
   * for the operator to look at it (and then send it by the manual flow). It takes the same road as
   * `request` (planner choice, candidate devices, `missionProfile`), so what is shown is what would be
   * planned. It waits for the planner (up to its `timeoutS`) and answers with `{ planner, plan, problems }`:
   * `problems` are what missionValidator says about the plan (`level` error | warning) and what the planner itself
   * warned about, the plan is returned either way so a refused one can still be seen.
   * @throws {MissionRequestError|import('../planners/plannersRegistry.js').PlannerError}
   */
  static async preview({ name, objetivo, locations, planner: plannerId, assignments }) {
    const missionType = planningController.getMissionType(objetivo);
    if (!missionType) {
      throw new MissionRequestError(REQUEST_ERROR.UNKNOWN_MISSION_TYPE, `Unknown mission type: '${objetivo}'`);
    }
    const planner = planningController.selectPlanner(plannerId, missionType);
    const previewId = nextPlanningJobId();

    const missionRequest = await this.buildPlannerRequest({
      id: previewId,
      name,
      locations,
      meteo: [],
      missionType,
      planner,
      assignments,
    });
    if (missionRequest == null) {
      throw new MissionRequestError(REQUEST_ERROR.NO_BASES, 'No device is assigned to a base');
    }
    if (missionRequest.devices.length === 0) {
      throw new MissionRequestError(
        REQUEST_ERROR.NO_DEVICES,
        `No assigned device can fly this mission with planner ${planner.id} (offline, busy or missing what it requires)`
      );
    }

    const { plan, opts } = await planWith(previewId, planner, missionRequest);
    if (!hasTasks(plan)) {
      if (opts.timedOut) {
        throw new MissionRequestError(
          REQUEST_ERROR.PLANNING_TIMEOUT,
          `Planner ${planner.id} did not answer within ${planner.timeoutS} s`
        );
      }
      throw new MissionRequestError(
        REQUEST_ERROR.PLANNING_FAILED,
        opts.errorMessage ?? `Planner ${planner.id} returned no valid tasks for this mission`
      );
    }

    const { problems } = await missionPlanModel.check(plan);
    return {
      planner: planner.id,
      plan: withFormatVersion(plan),
      problems: [
        ...problems.map((problem) => ({ level: problem.level, message: formatProblem(problem) })),
        ...(opts.warnings ?? []).map((message) => ({ level: PROBLEM_LEVEL.WARNING, message })),
      ],
    };
  }

  /**
   * The planner's answer to a request. A plan that can be flown is stored and shown; anything else fails the REQUEST
   * and creates no mission. `opts.timedOut` tells apart "planner ran out of time" from "planner replied but the plan
   * was unusable", so the persisted errorMessage reflects the real cause.
   * The plan of a request WITH a date is left in its schedule row. Without one it takes off on its own only if nothing
   * asks for a person (see `_takeOffOrAsk`).
   * It never rejects: the planner calls it detached and has no business handling mission errors.
   * @param {number} requestId
   * @param {object|null} missionData - planner result, or null when the wait timed out
   * @param {{ timedOut?: boolean, errorMessage?: string, warnings?: string[] }} [opts] why there is no plan, when the
   *   planner said; `warnings`: what it warned about the plan it gave (kept with the plan, and told to the operator)
   * @returns {Promise<{ missionId?: number, scheduleId?: number, status: 'OK' }|false>}
   */
  static async onPlan(requestId, missionData, { timedOut = false, errorMessage: reason = null, warnings = [] } = {}) {
    logger.debug(`plan for mission request ${requestId}: ${JSON.stringify(missionData)}`);
    let missionId = null;
    const fail = async (errorMessage) => {
      await missionRequestModel.fail(requestId, errorMessage);
      await oneAtATime(() => missionScheduleModel.planFailed(requestId, errorMessage));
    };
    try {
      if (!hasTasks(missionData)) {
        await fail(
          reason ??
            (timedOut
              ? 'The planner did not answer in time'
              : 'The planner returned no valid tasks for this mission')
        );
        return false;
      }

      const request = await missionRequestModel.get(requestId);
      const dated = await missionScheduleModel.ofRequest(requestId);
      // Cancelled, missed, or given another plan while the planner worked: this answer is no longer wanted.
      if (dated && dated.status !== SCHEDULE_STATUS.PLANNING) {
        await missionRequestModel.markPlanned(requestId);
        return false;
      }
      await missionPlanModel.assertFlyable(missionData);
      const plan = await missionPlanModel.create(missionData, { source: 'automatic', requestId, warnings });
      const planId = plan.id;
      // Shown as soon as it is ready, whatever happens to it next. So is what the planner warned about.
      await missionPlanModel.broadcast(missionData, { planId, name: request?.name });
      announcePlannerWarnings(plan, request?.name || `request_${requestId}`);

      if (dated) {
        // Planned when it was already time to replan: it is as fresh as a replan would be.
        const replanAt = dated.replan
          ? dated.scheduledAt.getTime() - SCHEDULE_NOTICE_MS - (await this.planningTimeoutMs(requestId))
          : Infinity;
        const replannedAt = Date.now() >= replanAt ? new Date() : null;
        const arrived = { planId, replannedAt, problems: plannerProblems(plan) };
        await oneAtATime(() => missionScheduleModel.planArrived(requestId, arrived));
        await missionRequestModel.markPlanned(requestId);
        return { scheduleId: dated.id, status: 'OK' };
      }

      const outcome = await oneAtATime(() => this._takeOffOrAsk(request, planId));
      // After the mission or the row exists, not before: in between, a re-send would find nothing alive.
      await missionRequestModel.markPlanned(requestId);
      missionId = outcome.missionId ?? null;
      if (missionId != null) {
        logger.info(`mission request ${requestId}: plan ${planId}, mission ${missionId}`);
        announceTakeoff(missionId, missionData);
        return { missionId, status: 'OK' };
      }
      eventsController.addEvent({
        type: 'warning',
        deviceId: null,
        attributes: {
          action: 'Mission',
          message: `Mission request ${requestId}: the plan is waiting for approval. ${outcome.reason}`,
        },
      });
      return { scheduleId: outcome.scheduleId, status: 'OK' };
    } catch (err) {
      logger.error(`mission request ${requestId}: ${err.message}`, err.stack);
      // From the moment there is a mission, what goes wrong is told by the mission: the request did get its plan.
      if ((missionId ?? err.missionId) != null) await missionRequestModel.markPlanned(requestId);
      else await fail(`Failed to start the mission: ${err.message}`);
      return false;
    }
  }

  /**
   * Takes off only if the setting allows it, the preflight has no error and nothing was left unverified; else an
   * approval row waits for a person. The caller holds `oneAtATime`.
   * @returns {Promise<{ missionId: number }|{ scheduleId: number, reason: string }>}
   */
  static async _takeOffOrAsk(request, planId) {
    const checked = await missionModel.checkPlan(planId);
    const errors = checked.problems.filter((p) => p.level === PROBLEM_LEVEL.ERROR);
    const unverified = unverifiedOf(checked.problems);
    let reason = null;
    if (!scheduleSettings.allowAutomatic) reason = 'Automatic launch is disabled';
    else if (errors.length) reason = `Cannot take off: ${errors.map((p) => p.message).join('; ')}`;
    else if (unverified.length) reason = `Not verified: ${unverified.map((p) => p.message).join('; ')}`;

    if (!reason) {
      return await missionModel.launchChecked(checked, {
        trigger: SCHEDULE_TRIGGER.AUTOMATIC,
        name: request?.name ?? undefined,
      });
    }
    const row = await missionScheduleModel.create({
      name: request?.name || `request_${request?.id}`,
      planId,
      requestId: request?.id,
      trigger: SCHEDULE_TRIGGER.AUTOMATIC,
      status: SCHEDULE_STATUS.AWAITING_CONFIRMATION,
      reason,
      problems: checked.problems,
      expiresAt: approvalDeadline(),
    });
    return { scheduleId: row.id, reason };
  }

  /**
   * The request the planner gets: the devices that can fly this mission type WITH this planner (both must agree:
   * what the mission type needs of a device and what the planner needs of it) and, for each, what it is and which
   * mission keys it can carry. Null when no device has a base.
   * @param {object} args
   * @param {object} args.missionType the entry of config/planning/config.yaml (`planningController.getMissionType`)
   * @param {{ id: string, manifest?: object }} args.planner the planner it goes to (`planningController.selectPlanner`)
   * @param {object[]} [args.assignments] the device ↔ base pairs to plan with, `{ devices: { id }, base: { id,
   *   latitude, longitude }, settings }` (what `getBasesSettings` returns). Without them, the ones saved.
   */
  static async buildPlannerRequest({ id, name, locations, meteo, missionType, planner, assignments, later = false }) {
    let missionRequest = {};
    missionRequest.id = id;
    missionRequest.name = name ? name : 'automatic';
    missionRequest.locations = locations;
    missionRequest.case = missionType.case;
    // What a group of `locations` is: one `case` covers types with different targets (an `area` is an outline).
    missionRequest.targetType = missionType.type;
    missionRequest.meteo = meteo;

    let devices = await devicesController.getAllDevices();
    // get settings of the requested objective
    let param = missionType.data;
    const requirements = requirementsOf(param);
    let auxconfig = {};
    Object.keys(param['settings']).forEach((key1) => {
      auxconfig[key1] = param['settings'][key1].default;
    });
    logger.debug(`param devices: ${JSON.stringify(param['devices'])}`);

    let baseSettings = assignments ?? (await planningController.getBasesSettings());
    if (!baseSettings || baseSettings.length === 0) {
      logger.warn('no base assignments found');
      return null;
    }
    const availability = await availabilityOfAll(Object.values(devices));
    let devicesSettings = [];
    for (const setting of baseSettings) {
      logger.debug(`bases setting: ${JSON.stringify(setting)}`);
      let config = { settings: {} };
      let myDevice = Object.values(devices).find((device) => device.id == setting.devices.id);
      // The settings of this assignment (the operator's) over the defaults of the mission type; only keys the
      // mission type knows, so a stale key saved with the assignment never reaches the planner.
      const own = setting.settings && typeof setting.settings === 'object' ? setting.settings : {};
      for (const value of Object.keys(auxconfig)) {
        value !== 'base' ? (config.settings[value] = own[value] ?? auxconfig[value]) : null;
      }
      // filter devices are online. Planning for later, how they are now says nothing: the preflight looks then.
      if (myDevice == null || (!later && myDevice.status === DEVICE_STATUS.OFFLINE)) {
        logger.info(`device ${myDevice?.name ?? 'unknown'} is not online, skipped`);
        continue;
      }
      // verify the device can fly this mission type with this planner (its vehicle type and capabilities)
      const vehicle = deviceModelsModel.planningProfileOf(myDevice);
      const mismatch = deviceMismatch({ vehicle, missionRequirements: requirements, planner, missionType });
      if (mismatch) {
        logger.info(`device ${myDevice.name} cannot fly this mission with planner ${planner.id}: ${mismatch}, skipped`);
        continue;
      }
      // filter devices are free (not in a mission, nor with one loaded, nor in the air)
      const { free, message } = availability.get(myDevice.id);
      if (!free && !later) {
        logger.info(`device ${myDevice.name} is busy: ${message}, skipped`);
        continue;
      }

      config.id = myDevice.name;
      config.category = myDevice.category;
      // What the device is and its model's numbers: the planner plans with these over its own
      // (docs/decisions/vehicle-platforms.md › F6). `category` stays for a planner that does not
      // read it yet.
      // Not the obstacle sensors: Smart-Flies is a high-level planner, it does not avoid obstacles.
      const { obstacle_sensor: _obstacleSensor, ...vehicleForPlanner } = vehicle;
      config.vehicle = vehicleForPlanner;
      // What its mission may carry (its interface ∩ its vehicle): a plan with any other key is refused by
      // missionValidator, so the planner writes only these. Absent when the interface has no profile.
      const missionProfile = leanMissionProfile(
        categoryModel.missionProfile(myDevice.category, deviceModelsModel.missionRestrictionOf(myDevice))
      );
      if (missionProfile) config.missionProfile = missionProfile;
      // A speed above what this device may fly (a mission type default, a saved base, an external request) would
      // only give a plan missionValidator refuses.
      const maxSpeed = missionProfile?.waypointParams?.speed?.max ?? vehicle.speeds?.max;
      for (const [key, value] of Object.entries(config.settings)) {
        if (key.endsWith('_speed') && value > maxSpeed) {
          logger.warn(`device ${myDevice.name}: ${key} ${value} m/s limited to its maximum, ${maxSpeed} m/s`);
          config.settings[key] = maxSpeed;
        }
      }
      // The external planner expects exactly [latitude, longitude, id] (see
      // server/test/api/json/missionRequest*.json) — build it explicitly
      // instead of Object.values(), whose order/length depends on the shape
      // of `setting.base` (a Sequelize Base instance has more fields now).
      config.settings.base = setting.base ? [setting.base.latitude, setting.base.longitude, setting.base.id] : [];
      config.settings.landing_mode = 2;
      let uavData = await positionsController.getByDeviceId(myDevice.id);
      logger.debug(`uavData: ${JSON.stringify(uavData)}`);
      if (!later && uavData?.attributes?.batteryLevel) {
        if (!Number.isNaN(Number.parseFloat(uavData.attributes.batteryLevel))) {
          logger.debug(`device ${myDevice.name} battery ${uavData.attributes.batteryLevel}`);
          config.settings.battery_level = uavData.attributes.batteryLevel / 100;
        }
      }
      const start = later ? null : startOf(uavData, setting.base);
      if (start) config.start = start;
      devicesSettings.push(config);
    }
    missionRequest.devices = devicesSettings.filter((item) => item != null);
    logger.info(
      `MissionRequest ${missionRequest.id} ${missionRequest.name} ${missionRequest.case} devices: ${missionRequest.devices.map((item) => item.id).flat()}`
    );
    logger.debug(`missionRequest devices: ${JSON.stringify(missionRequest.devices)}`);
    logger.debug(`missionRequest locations: ${JSON.stringify(missionRequest.locations)}`);
    return missionRequest;
  }
}
