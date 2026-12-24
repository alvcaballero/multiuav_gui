import { devicesController } from '../../controllers/devices.js';
import { positionsController } from '../../controllers/positions.js';
import { planningController } from '../../controllers/planning.js';
import { eventsController } from '../../controllers/events.js';
import { missionLogger as logger } from '../../common/logger.js';
import { DEVICE_STATUS, REQUEST_STATUS, TASK_STATUS, TASK_ACTIVE_STATUS } from '../../config/status.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { requirementsOf } from '../planningRequirements.js';
import { deviceMismatch, leanMissionProfile } from '../planners/plannerSupport.js';
import { categoryModel } from '../category.js';
import { missionModel } from './mission.js';
import { missionPlanModel, withFormatVersion } from './missionPlan.js';
import { missionRequestModel } from './missionRequest.js';
import { requestNotices } from './requestNotices.js';
import { formatProblem } from './missionValidator.js';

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

  static async _take({ externalId, requestedBy, name, objetivo, locations, meteo, planner: plannerId, assignments }) {
    // Idempotency: the external system may re-send the same request (same externalId).
    // Only dedup against one still being planned or flown: a re-send of it must not
    // spawn a second planning. But a re-send AFTER it ended (refused/failed — e.g. the
    // first attempt refused because every UAV was busy) is a legitimate new attempt
    // and must be allowed to re-plan, so we do NOT short-circuit on those.
    const existing = await missionRequestModel.findAlive(externalId);
    if (existing) {
      logger.warn(`mission request: externalId=${externalId} already active as request ${existing.id}, ignoring re-send`);
      return { status: 'OK', requestId: existing.id };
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
    if (!missionType) return refuse(REQUEST_ERROR.UNKNOWN_MISSION_TYPE, `Tipo de misión desconocido: '${objetivo}'`);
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
    });
    if (missionRequest == null) {
      const { id: requestId } = await refused('No hay ningún dispositivo asignado a una base', { planner: planner.id });
      return { status: 'ERROR', requestId };
    }

    if (missionRequest.devices.length == 0) {
      const { id: requestId } = await refused('No hay dispositivos disponibles para ejecutar esta misión', {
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

    return { status: 'OK', requestId: request.id };
  }

  /**
   * Plans a mission request and gives the plan back, WITHOUT storing anything or sending anything to a device:
   * for the operator to look at it (and then send it by the manual flow). It takes the same road as
   * `request` (planner choice, candidate devices, `missionProfile`), so what is shown is what would be
   * planned. It waits for the planner (up to its `timeoutS`) and answers with `{ planner, plan, problems }`:
   * `problems` are what missionValidator says about the plan (`level` error | warning), the plan is returned
   * either way so a refused one can still be seen.
   * @throws {MissionRequestError|import('../planners/plannersRegistry.js').PlannerError}
   */
  static async preview({ name, objetivo, locations, planner: plannerId, assignments }) {
    const missionType = planningController.getMissionType(objetivo);
    if (!missionType) {
      throw new MissionRequestError(REQUEST_ERROR.UNKNOWN_MISSION_TYPE, `Tipo de misión desconocido: '${objetivo}'`);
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
      throw new MissionRequestError(REQUEST_ERROR.NO_BASES, 'No hay ningún dispositivo asignado a una base');
    }
    if (missionRequest.devices.length === 0) {
      throw new MissionRequestError(
        REQUEST_ERROR.NO_DEVICES,
        `Ningún dispositivo asignado puede volar esta misión con el planificador ${planner.id} (offline, ocupado o sin lo que pide)`
      );
    }

    const { plan, opts } = await new Promise((resolve) => {
      planningController.startPlanning({
        id: previewId,
        planner,
        missionRequest,
        onResult: (result, resultOpts) => resolve({ plan: result, opts: resultOpts ?? {} }),
      });
    });
    const hasPlan = (plan?.tasks?.length ?? 0) > 0 || (plan?.route?.length ?? 0) > 0;
    if (!hasPlan) {
      if (opts.timedOut) {
        throw new MissionRequestError(
          REQUEST_ERROR.PLANNING_TIMEOUT,
          `El planificador ${planner.id} no respondió en ${planner.timeoutS} s`
        );
      }
      throw new MissionRequestError(
        REQUEST_ERROR.PLANNING_FAILED,
        opts.errorMessage ?? `El planificador ${planner.id} no devolvió tareas válidas para esta misión`
      );
    }

    const { problems } = await missionPlanModel.check(plan);
    return {
      planner: planner.id,
      plan: withFormatVersion(plan),
      problems: problems.map((problem) => ({ level: problem.level, message: formatProblem(problem) })),
    };
  }

  /**
   * The planner's answer to a request. A plan that can be flown is stored and its mission launched; anything else
   * fails the REQUEST and creates no mission. `opts.timedOut` tells apart "planner ran out of time" from "planner
   * replied but the plan was unusable", so the persisted errorMessage reflects the real cause.
   * It never rejects: the planner calls it detached and has no business handling mission errors.
   * @param {number} requestId
   * @param {object|null} missionData - planner result, or null when the wait timed out
   * @param {{ timedOut?: boolean, errorMessage?: string }} [opts] why there is no plan, when the planner said
   * @returns {Promise<{ missionId: number, status: 'OK' }|false>}
   */
  static async onPlan(requestId, missionData, { timedOut = false, errorMessage: reason = null } = {}) {
    logger.debug(`plan for mission request ${requestId}: ${JSON.stringify(missionData)}`);
    let missionId = null;
    try {
      const hasPlan = (missionData?.route?.length ?? 0) > 0 || (missionData?.tasks?.length ?? 0) > 0;
      if (!hasPlan) {
        const errorMessage =
          reason ??
          (timedOut
            ? 'El planificador no respondió en el tiempo esperado'
            : 'El planificador no devolvió tareas válidas para esta misión');
        await missionRequestModel.fail(requestId, errorMessage);
        return false;
      }

      const request = await missionRequestModel.get(requestId);
      const launched = await missionModel.launchNewPlan(missionData, {
        source: 'automatic',
        requestId,
        trigger: 'automatic',
        name: request?.name ?? undefined,
        awaitCommand: false,
      });
      missionId = launched.missionId;
      const { planId } = launched;
      // After the mission exists, not before: in between, a re-send would find neither a planning nor a mission alive.
      await missionRequestModel.markPlanned(requestId);
      logger.info(`mission request ${requestId}: plan ${planId}, mission ${missionId}`);

      requestNotices.start(missionId, missionData);
      eventsController.addEvent({
        type: 'info',
        deviceId: null,
        attributes: { action: 'initMission', message: `Init mission ${missionId}` },
      });
      await missionPlanModel.broadcast(missionData, { planId, name: request?.name });
      return { missionId, status: 'OK' };
    } catch (err) {
      logger.error(`mission request ${requestId}: ${err.message}`, err.stack);
      // From the moment there is a mission, what goes wrong is told by the mission: the request did get its plan.
      if ((missionId ?? err.missionId) != null) await missionRequestModel.markPlanned(requestId);
      else await missionRequestModel.fail(requestId, `Fallo al inicializar la misión: ${err.message}`);
      return false;
    }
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
  static async buildPlannerRequest({ id, name, locations, meteo, missionType, planner, assignments }) {
    let missionRequest = {};
    missionRequest.id = id;
    missionRequest.name = name ? name : 'automatic';
    missionRequest.locations = locations;
    missionRequest.case = missionType.case;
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
      // filter devices are online
      if (myDevice == null || myDevice.status === DEVICE_STATUS.OFFLINE) {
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
      // filter devices are free
      // INIT counts as busy: the device is already committed to a task of a live mission.
      const busyTasks = await missionModel.getTasks({
        deviceId: myDevice.id,
        status: [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS],
      });
      if (busyTasks.length > 0) {
        logger.info(`device ${myDevice.name} is busy`);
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
      // The external planner expects exactly [latitude, longitude, id] (see
      // server/test/api/json/missionRequest*.json) — build it explicitly
      // instead of Object.values(), whose order/length depends on the shape
      // of `setting.base` (a Sequelize Base instance has more fields now).
      config.settings.base = setting.base ? [setting.base.latitude, setting.base.longitude, setting.base.id] : [];
      config.settings.landing_mode = 2;
      let uavData = await positionsController.getByDeviceId(myDevice.id);
      logger.debug(`uavData: ${JSON.stringify(uavData)}`);
      if (uavData && uavData?.attributes?.batteryLevel) {
        if (!Number.isNaN(Number.parseFloat(uavData.attributes.batteryLevel))) {
          logger.debug(`device ${myDevice.name} battery ${uavData.attributes.batteryLevel}`);
          config.settings.battery_level = uavData.attributes.batteryLevel / 100;
        }
      }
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
