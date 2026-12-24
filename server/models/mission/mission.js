import { devicesController } from '../../controllers/devices.js';
import { missionSMModel } from './missionSM.js';
import { filesController } from '../../controllers/files.js';
import { eventsController } from '../../controllers/events.js';
import { commandsController } from '../../controllers/commands.js';
import { sleep, withRetry } from '../../common/utils.js';
import sequelize from '../../common/sequelize.js';
import { Op } from 'sequelize';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import {
  MISSION_STATUS,
  TASK_STATUS,
  MISSION_ALIVE_STATUS,
  TASK_ACTIVE_STATUS,
  TASK_TERMINAL_STATUS,
  TASK_FAILED_STATUS,
} from '../../config/status.js';
import { missionRequestModel } from './missionRequest.js';
import { missionPlanModel } from './missionPlan.js';
import { requestNotices } from './requestNotices.js';
import { missionForTask } from './taskGraph.js';
import { taskDispatcher } from './taskDispatcher.js';
import { CommandType } from '../../config/commandTypes.js';
import { commandsModel } from '../commands/commands.js';

/** The plan to launch does not exist. */
export class PlanNotFoundError extends Error {
  constructor(planId) {
    super(`MissionPlan ${planId} not found`);
    this.name = 'PlanNotFoundError';
    this.status = 404;
  }
}

/** A launch that failed AFTER creating its mission: that mission (`missionId`) already says why. */
export class MissionLaunchError extends Error {
  constructor(missionId, cause) {
    super(cause.message, { cause });
    this.name = 'MissionLaunchError';
    this.missionId = missionId;
  }
}

/**
 * @typedef Mission
 * One execution of a plan. What was asked is MissionRequest (missionRequest.js) and how to do it, MissionPlan.
 * @property {integer} id
 * @property {integer} planId - the MissionPlan it flies
 * @property {string} status - see MISSION_STATUS in config/status.js
 * @property {string} initTime
 * @property {string} endTime
 * @property {Array<number>} uav
 * @property {Array<object>} results
 */

export class missionModel {
  static async getMissionValue(id, all = false) {
    if (id) {
      return await sequelize.models.Mission.findOne({ where: { id: id } });
    }
    if (all) {
      return await sequelize.models.Mission.findAll();
    }
    const since = new Date(Date.now() - 24 * 60 * 60 * 1000);
    return await sequelize.models.Mission.findAll({
      where: {
        status: { [Op.in]: MISSION_ALIVE_STATUS },
        initTime: { [Op.gte]: since },
      },
    });
  }

  static async getTask(id) {
    return await sequelize.models.MissionTask.findByPk(id);
  }

  // Every filter is optional and they combine (AND). A device can hold several tasks
  // in one mission, so (missionId, deviceId) is a list, never a single task.
  static async getTasks({ id, missionId, deviceId, status } = {}) {
    const where = {};
    if (id != null) where.id = id;
    if (missionId != null) where.missionId = missionId;
    if (deviceId != null) where.deviceId = deviceId;
    if (status != null) where.status = Array.isArray(status) ? { [Op.in]: status } : status;
    return await sequelize.models.MissionTask.findAll({ where, order: [['id', 'ASC']] });
  }

  static async getActiveTaskForDevice(deviceId) {
    return await sequelize.models.MissionTask.findOne({
      where: { deviceId, status: { [Op.in]: TASK_ACTIVE_STATUS } },
      order: [['id', 'DESC']],
    });
  }

  // Tasks in flight (COMMANDED/RUNNING). Used once at server startup to bootstrap
  // missionWpTracking's in-memory registry, so tasks already flying when the process
  // restarts are picked up without waiting for their next DB write.
  static async getTrackableTasks() {
    return await this.getTasks({ status: [TASK_STATUS.COMMANDED, TASK_STATUS.RUNNING] });
  }

  // Single emission point for Mission/MissionTask row changes — called from
  // create*/edit* right after persisting, so every write path (manual, automatic,
  // state-machine-driven) notifies clients uniformly and payload shape can't drift.
  static _emitMissionUpdated(mission) {
    eventBus.emitSafe(EVENTS.MISSION_UPDATED, mission.get({ plain: true }));
  }

  // `signals` (anomalies/wpEstimate/confidence) are transient wpTracking diagnostics —
  // never persisted, just merged into the outbound payload when provided.
  static _emitTaskUpdated(task, signals = {}) {
    eventBus.emitSafe(EVENTS.TASK_UPDATED, { ...task.get({ plain: true }), ...signals });
  }

  // Same shape as _emitTaskUpdated, but for callers (missionWpTracking's in-memory
  // registry) that already hold a plain cached task object instead of a Sequelize
  // instance — lets the "signals only, nothing persisted" path emit without any DB
  // round-trip.
  static emitTaskSignals(task, signals = {}) {
    eventBus.emitSafe(EVENTS.TASK_UPDATED, { ...task, ...signals });
  }

  static async createMission({
    name,
    planId,
    trigger = 'automatic',
    uav = [],
    status = MISSION_STATUS.INIT,
    initTime = new Date(),
    endTime = null,
    results = [],
    errorMessage = null,
  }) {
    if (name == null) name = `automatic_${initTime.getTime()}`;

    let myMission;
    try {
      myMission = await sequelize.models.Mission.create({
        name,
        planId,
        trigger,
        uav,
        status,
        initTime,
        endTime,
        results,
        errorMessage,
      });
    } catch (err) {
      logger.error(`createMission: could not persist mission '${name}' (planId=${planId}): ${err.message}`);
      throw err;
    }
    this._emitMissionUpdated(myMission);
    return myMission;
  }

  static async createTask(payload) {
    const task = await sequelize.models.MissionTask.create({ ...payload });
    this._emitTaskUpdated(task);
    return task;
  }

  static async editMission({ id, uav, status, initTime, endTime, results, errorMessage }) {
    let myMission = await sequelize.models.Mission.findOne({ where: { id: id } });
    if (!myMission) {
      return null;
    }
    if (status) myMission.status = status;
    if (uav) myMission.uav = uav;
    if (initTime) myMission.initTime = initTime;
    if (endTime) myMission.endTime = endTime;
    if (results) myMission.results = results;
    if (errorMessage != null) myMission.errorMessage = errorMessage;
    await myMission.save();
    this._emitMissionUpdated(myMission);
    return myMission;
  }

  static async editTask({ id, status, initTime, endTime, result, currentWp, totalWp, errorMessage }, signals = {}) {
    const task = await this.getTask(id);
    if (!task) {
      return null;
    }
    // Every task is created together with the graph, so `initTime` would be the creation of the mission, not the
    // start of the task: the reports (events, flown track) of two tasks of one device would overlap. It is
    // restamped the first time the task is commanded, when it really starts.
    const startsNow = status === TASK_STATUS.COMMANDED && task.status !== TASK_STATUS.COMMANDED && !initTime;
    if (status) task.status = status;
    if (initTime) task.initTime = initTime;
    else if (startsNow) task.initTime = new Date();
    if (endTime) task.endTime = endTime;
    if (result) task.result = result;
    if (currentWp !== undefined) task.currentWp = currentWp;
    if (totalWp !== undefined) task.totalWp = totalWp;
    if (errorMessage != null) task.errorMessage = errorMessage;
    await task.save();
    this._emitTaskUpdated(task, signals);

    if (TASK_TERMINAL_STATUS.includes(status)) await this._checkMissionComplete(task.missionId);
    return task;
  }

  // The mission is over once every task is terminal. Only an alive mission is closed
  // here: one already CANCELLED/ERROR by its own flow keeps that status and message.
  static async _checkMissionComplete(missionId) {
    const mission = await this.getMissionValue(missionId);
    if (!mission || !MISSION_ALIVE_STATUS.includes(mission.status)) return;

    const tasks = await this.getTasks({ missionId });
    if (tasks.length === 0 || !tasks.every((t) => TASK_TERMINAL_STATUS.includes(t.status))) return;

    const failed = tasks.filter((t) => TASK_FAILED_STATUS.includes(t.status));
    const noneFlown = failed.length === tasks.length;
    let status = MISSION_STATUS.COMPLETED;
    if (noneFlown) status = MISSION_STATUS.ERROR;
    else if (failed.length > 0) status = MISSION_STATUS.COMPLETED_WITH_ERRORS;

    // Two tasks ending together both get here: only the one whose update finds the mission still alive closes it.
    const [closed] = await sequelize.models.Mission.update(
      { status, endTime: new Date(), ...(noneFlown && { errorMessage: 'Ninguna tarea de la misión se completó' }) },
      { where: { id: missionId, status: { [Op.in]: MISSION_ALIVE_STATUS } } }
    );
    if (!closed) return;
    this._emitMissionUpdated(await this.getMissionValue(missionId));
    logger.info(`Mission ${missionId} finished status=${status} (failedTasks=${failed.length})`);
    if (!noneFlown) requestNotices.result(missionId);
  }

  /**
   * Launches a stored plan: the ONE way a plan becomes a mission, whoever asks for it. Each call is a new mission of
   * the same plan, checked again now: the fleet may have changed since the plan was saved.
   * @param {number} planId
   * @param {object} [options]
   * @param {string} [options.trigger] who asked for it ('manual' | 'automatic'), kept with the mission
   * @param {string} [options.name] name of the mission
   * @param {boolean} [options.awaitCommand] true (the default: nothing takes off unless told to): the root tasks are
   *   loaded on their vehicles and the mission waits in INIT for commandMissionManual. False: it starts on its own,
   *   through the dispatcher.
   * @param {boolean} [options.allowLowBattery] the operator's explicit "take off anyway", only for the roots loaded
   *   by THIS call. The tasks the dispatcher loads (dependents, and a mission that starts on its own) are always
   *   checked.
   * @returns {Promise<{ missionId: number, planId: number, results: object[], warnings: object[] }>} `results`: one
   *   per root loaded (empty when it starts on its own); `warnings`: what the validator found and did not refuse
   * @throws {PlanNotFoundError} and what missionPlanModel.assertFlyable throws, with nothing created;
   *   {MissionLaunchError} once there is a mission
   */
  static async launchPlan(planId, options) {
    const plan = await missionPlanModel.get(planId);
    if (!plan) throw new PlanNotFoundError(planId);
    return await this._launch(plan, await missionPlanModel.assertFlyable(plan.missionData), options);
  }

  /** launchPlan for a plan not stored yet: stores it first, but only if it can fly. */
  static async launchNewPlan(missionData, { source = 'manual', requestId = null, ...options } = {}) {
    const flight = await missionPlanModel.assertFlyable(missionData);
    const plan = await missionPlanModel.create(missionData, { source, requestId });
    return await this._launch(plan, flight, options);
  }

  static async _launch(
    plan,
    { graph, devices, warnings },
    { trigger = 'manual', name = `${trigger}_${plan.id}`, awaitCommand = true, allowLowBattery = false } = {}
  ) {
    const uav = [...devices.values()].map((d) => d.id);
    // Idempotency: a drone can't have two not-yet-commanded missions at once.
    // Cancel any INIT mission that overlaps with this load's devices before
    // creating the new one, so double-clicks / repeated loads don't pile up
    // orphaned Mission/Task rows or re-send configure_mission redundantly.
    if (awaitCommand) await this._cancelStaleInitMissions(uav);

    const { id: missionId } = await this.createMission({
      name,
      planId: plan.id,
      trigger,
      uav,
      status: awaitCommand ? MISSION_STATUS.INIT : MISSION_STATUS.RUNNING,
    });
    try {
      const created = await this._createTasks(missionId, graph.tasks, devices);
      let results = [];
      if (awaitCommand) results = await this._loadRoots(missionId, graph, devices, created, { allowLowBattery });
      else await taskDispatcher.dispatchReady(missionId);
      logger.info(
        `launched plan ${plan.id} as mission ${missionId} (${trigger}, ${awaitCommand ? 'awaiting command' : 'running'}) devices=[${uav.join(',')}] warnings=${warnings.length}`
      );
      return { missionId, planId: plan.id, results, warnings };
    } catch (err) {
      logger.error(`launch of plan ${plan.id} failed in mission ${missionId}: ${err.message}`, err.stack);
      const errorMessage = `Fallo al inicializar la misión: ${err.message}`;
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage });
      throw new MissionLaunchError(missionId, err);
    }
  }

  /**
   * Loads only the ROOT tasks (no depends_on) on their vehicles, each with its one-task mission. Dependents stay
   * INIT: the dispatcher loads them once the mission runs. A root that fails to load (after one retry) goes to
   * ERROR, which skips its dependents. Returns one result per root.
   */
  static async _loadRoots(missionId, graph, devices, created, { allowLowBattery }) {
    const results = [];
    for (const task of graph.tasks.filter((t) => t.depends_on.length === 0)) {
      const device = devices.get(task.device);
      if (!device) {
        results.push({ deviceId: null, name: task.device, taskKey: task.task_id, state: 'warning', msg: `device ${task.device} not found` });
        continue;
      }
      let response;
      try {
        response = await withRetry(() =>
          commandsController.sendCommandDevice(
            {
              deviceId: device.id,
              type: CommandType.LOAD_MISSION,
              attributes: missionForTask(graph, task.task_id),
            },
            { allowLowBattery }
          )
        );
      } catch (err) {
        response = { state: 'error', msg: err instanceof Error ? err.message : String(err) };
      }
      const ok = response.state !== 'error';
      await this.editTask({
        id: created.get(task.task_id).id,
        status: ok ? TASK_STATUS.LOADED : TASK_STATUS.ERROR,
        errorMessage: ok ? null : `Fallo al cargar la tarea en el dispositivo: ${response.msg ?? 'error desconocido'}`,
      });
      results.push({ deviceId: device.id, name: device.name, taskKey: task.task_id, state: response.state, msg: response.msg });
    }

    // If no root loaded (e.g. the only drone failed), the mission is unusable → ERROR.
    // Otherwise it stays INIT and command will start the roots that did load.
    const anyLoaded = results.some((r) => r.state !== 'error' && r.deviceId != null);
    if (!anyLoaded) {
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage: 'Ninguna tarea se pudo cargar' });
    }
    return results;
  }

  // Every task is created (INIT) before any is marked failed: marking one ERROR makes
  // the dispatcher skip its dependents, which therefore must already exist. A task whose
  // device doesn't exist is still created, then failed, so its dependents get skipped
  // instead of waiting forever. Returns task rows by task_id.
  static async _createTasks(missionId, tasks, devices) {
    const created = new Map();
    for (const t of tasks) {
      const row = await this.createTask({
        missionId,
        deviceId: devices.get(t.device)?.id ?? null,
        taskKey: t.task_id,
        dependsOn: t.depends_on,
        action: t.action,
        minBattery: t.min_battery ?? null,
        status: TASK_STATUS.INIT,
        initTime: new Date(),
        result: {},
        currentWp: 0,
        totalWp: t.wp.length,
      });
      created.set(t.task_id, row);
    }
    for (const t of tasks) {
      if (devices.has(t.device)) continue;
      await this.editTask({
        id: created.get(t.task_id).id,
        status: TASK_STATUS.ERROR,
        errorMessage: `El dispositivo '${t.device}' no existe`,
      });
    }
    return created;
  }

  static async deviceFinishSyncFiles({ name, id: _id }) {
    let mydevice = await devicesController.getByName(name);
    if (mydevice == null) {
      logger.warn(`mydevice name ${name} not found`);
      return false;
    }

    logger.debug(`deviceFinishSyncFiles: ${JSON.stringify(mydevice)}`);
    logger.info(`mydevice finish download files ${mydevice.id}`);

    eventsController.addEvent({
      type: 'info',
      deviceId: mydevice.id,
      attributes: { action: 'SyncFiles', message: `Finish sync files from device${mydevice.name}` },
    });
    missionSMModel.deviceSyncedFiles(mydevice.id);
    return true;
  }

  static async deviceSyncFilesFailed({ name, message }) {
    const device = await devicesController.getByName(name);
    if (device == null) {
      logger.warn(`deviceSyncFilesFailed: device ${name} not found`);
      return false;
    }
    return missionSMModel.deviceSyncFailed(device.id, message);
  }

  /** Tells the operator that a task that flew well ends without its files. */
  static async reportDownloadFailed(taskId, reason) {
    const task = await this.getTask(taskId);
    if (!task) return;
    logger.warn(`Files of task ${taskId} (device ${task.deviceId}) not downloaded: ${reason}`);
    eventsController.addEvent({
      type: 'warning',
      deviceId: task.deviceId,
      missionId: task.missionId,
      attributes: { action: 'SyncFiles', message: `The files of task ${task.taskKey} were not downloaded: ${reason}` },
    });
  }

  static async deviceFinishMission({ name, id: _id }) {
    logger.debug(`deviceFinishMission name: ${name}`);
    let mydevice = await devicesController.getByName(name);
    if (mydevice == null) {
      logger.warn(`mydevice name ${name} not found`);
      return false;
    }
    logger.info(`mydevice in finish mission ${mydevice.id}`);
    eventsController.addEvent({
      type: 'info',
      deviceId: mydevice.id,
      attributes: { action: 'FinishMission', message: `Route complete successfully ${mydevice.name}` },
    });
    missionSMModel.deviceFinishedMission(mydevice.id);
    return true;
  }

  // Files are downloaded once per device, by its last task in the mission. Same-device
  // tasks are ordered by the graph, so any other open task of this device runs later.
  static async shouldDownloadFiles(taskId) {
    const task = await this.getTask(taskId);
    // A device that cannot download (its category offers no CameraFileDownload: MAVLink, sjtu…)
    // would wait in UAVDownloadFiles forever for a downloadFilesGCS that never comes, and the
    // dispatcher would keep the device busy: it finishes without downloading instead.
    const commands = await commandsModel.getCommandTypes(task.deviceId);
    if (!commands.some((c) => c.type === CommandType.CAMERA_FILE_DOWNLOAD)) return false;
    const deviceTasks = await this.getTasks({ missionId: task.missionId, deviceId: task.deviceId });
    return !deviceTasks.some((t) => t.id !== task.id && !TASK_TERMINAL_STATUS.includes(t.status));
  }

  static async finishTask(taskId) {
    const task = await this.editTask({ id: taskId, status: TASK_STATUS.COMPLETED, endTime: new Date() });
    if (!task) {
      logger.warn(`finishTask: task ${taskId} not found`);
      return false;
    }

    eventsController.addEvent({
      type: 'info',
      deviceId: task.deviceId,
      attributes: { action: 'MissionComplete', message: `Task ${task.taskKey} complete for UAV ${task.deviceId}` },
    });
    return true;
  }

  static async updateTaskFiles(taskId) {
    const task = await this.getTask(taskId);
    const mission = task && (await this.getMissionValue(task.missionId));
    if (!task || !mission) {
      logger.warn(`updateTaskFiles: task ${taskId} or its mission not found in DB, skipping file download`);
      return false;
    }
    await filesController.updateFiles(task.deviceId, task.missionId, task.id, mission.initTime);
    await sleep(5000);
    return true;
  }

  static async endTask(taskId) {
    logger.info(`===== endTask ${taskId} =====`);
    const task = await this.getTask(taskId);
    if (!task) {
      logger.warn(`endTask: task ${taskId} not found`);
      return false;
    }
    const { missionId, deviceId: uavId } = task;
    const listfiles = await filesController.getFilesInfo({ taskId });
    logger.debug(`endTask listfiles: ${JSON.stringify(listfiles)}`);
    const maxByMeasureName = {};
    let attributes = {};
    for (const file of listfiles) {
      if (file.attributes && file.attributes.hasOwnProperty('measures') && file.attributes.measures.length > 0) {
        for (const measure of file.attributes.measures) {
          if (measure.name && measure.value) {
            const isNewMax =
              !maxByMeasureName.hasOwnProperty(measure.name) ||
              Number(maxByMeasureName[measure.name]) < Number(measure.value);
            if (isNewMax) {
              maxByMeasureName[measure.name] = measure.value;
              attributes = file.attributes;
            }
          }
        }
      }
    }
    logger.debug(`endTask attributes: ${JSON.stringify(attributes)}`);
    eventsController.addEvent({
      type: 'info',
      deviceId: uavId,
      attributes: { action: 'MissionEnd', message: `Task ${task.taskKey} ended for UAV ${uavId}` },
    });
    await this.editTask({ id: taskId, status: TASK_STATUS.END, result: attributes, endTime: new Date() });

    if (attributes.hasOwnProperty('measures') && attributes.measures.length > 0) {
      const myMission = await this.getMissionValue(missionId);
      const existingResults = Array.isArray(myMission?.results) ? myMission.results : [];
      await this.editMission({ id: missionId, results: [...existingResults, attributes] });
    }

    const tasks = await this.getTasks({ missionId });
    const flown = tasks.filter((t) => !TASK_FAILED_STATUS.includes(t.status));
    if (flown.length > 0 && flown.every((t) => t.status === TASK_STATUS.END)) {
      await this.notifyFinishProcessfiles(missionId);
    }
    return true;
  }

  static async notifyFinishProcessfiles(missionId) {
    logger.info('===== notifyFinishProcessfiles whole mission =====');
    const files = (await filesController.getFilesInfo({ missionId })).map((file) => `${file.path}${file.name}`);
    const tasks = await this.getTasks({ missionId });
    const data = tasks.filter((t) => t.result).map((t) => ({ deviceId: t.deviceId, result: t.result }));
    eventsController.addEvent({
      type: 'info',
      deviceId: null,
      attributes: { action: 'Mission', message: `Finish process files for mission ${missionId}` },
    });
    requestNotices.media(missionId, { files, data });
    return true;
  }

  static async updateMission({ device, mission, state }) {
    logger.debug(`updateMission device: ${device} mission: ${mission} state: ${state}`);
    // await sequelize.models.Route.update(
    //   { status: state },
    //   {
    //     where: {
    //       missionId: mission,
    //       deviceId: device,
    //     },
    //   }
    // );
    return true;
  }
  static async failInterruptedMissions() {
    await missionRequestModel.failInterrupted();
    const aliveMissions = await this.getMissionValue();
    for (const mission of aliveMissions) {
      // Mission first: once it is no longer alive, closing its tasks below can't
      // trigger _checkMissionComplete into overwriting this status/message.
      await this.editMission({
        id: mission.id,
        status: MISSION_STATUS.ERROR,
        errorMessage: 'Misión interrumpida: el servidor se reinició mientras estaba activa',
      });
      const openTasks = await this.getTasks({ missionId: mission.id, status: [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS] });
      for (const task of openTasks) {
        const neverStarted = task.status === TASK_STATUS.INIT;
        await this.editTask({
          id: task.id,
          status: neverStarted ? TASK_STATUS.SKIPPED : TASK_STATUS.ERROR,
          errorMessage: neverStarted
            ? 'Tarea no iniciada: el servidor se reinició antes de que se ejecutara'
            : 'Tarea interrumpida: el servidor se reinició mientras estaba activa',
        });
      }
    }
  }

  /**
   * Starts a mission launched with `awaitCommand`. Its tasks already exist. Commands each
   * LOADED root and promotes it to COMMANDED (so missionWpTracking picks it up), with
   * a state machine attached in RunningMission so it downloads files and frees its
   * device like any dispatched task. A root that can't be commanded goes to ERROR
   * (skipping its dependents). The mission then runs and the dispatcher takes over
   * the dependents. Returns { missionId, results } (one result per loaded root).
   * @param {number} missionId
   */
  static async commandMissionManual(missionId) {
    logger.info(`===== commandMissionManual mission=${missionId} =====`);
    // A repeated command (double click) must not touch a mission already running.
    const mission = await this.getMissionValue(missionId);
    if (mission?.status !== MISSION_STATUS.INIT) {
      return { missionId, results: [], state: 'warning', msg: `mission ${missionId} is not awaiting command (status=${mission?.status})` };
    }
    const loaded = await this.getTasks({ missionId, status: TASK_STATUS.LOADED });
    if (loaded.length === 0) {
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage: 'Ninguna tarea cargada para comandar' });
      return { missionId, results: [], state: 'warning', msg: `mission ${missionId} has no loaded tasks` };
    }

    const results = [];
    for (const task of loaded) {
      let response;
      try {
        response = await withRetry(() =>
          commandsController.sendCommandDevice({ deviceId: task.deviceId, type: CommandType.COMMAND_MISSION })
        );
      } catch (err) {
        response = { state: 'error', msg: err instanceof Error ? err.message : String(err) };
      }
      if (response.state !== 'error') {
        await this.editTask({ id: task.id, status: TASK_STATUS.COMMANDED });
        missionSMModel.createActorMission(task.deviceId, missionId, task.id, { alreadyRunning: true });
      } else {
        await this.editTask({
          id: task.id,
          status: TASK_STATUS.ERROR,
          errorMessage: `Fallo al comandar la tarea en el dispositivo: ${response.msg ?? 'error desconocido'}`,
        });
      }
      results.push({ deviceId: task.deviceId, taskKey: task.taskKey, state: response.state, msg: response.msg });
    }

    const anyCommanded = results.some((r) => r.state !== 'error');
    if (anyCommanded) {
      await this.editMission({ id: missionId, status: MISSION_STATUS.RUNNING });
      await taskDispatcher.dispatchReady(missionId);
    } else {
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage: 'Ninguna tarea se pudo comandar' });
    }

    logger.info(`commandMissionManual finished mission=${missionId} anyCommanded=${anyCommanded}`);
    return { missionId, results };
  }

  /**
   * Cancels any Mission still in INIT (loaded but not yet commanded) that shares
   * at least one device with `deviceIds`. Called before creating a new manual
   * Mission so a repeated/duplicate load doesn't leave the old one orphaned in
   * INIT forever — the new load supersedes it.
   * @param {number[]} deviceIds
   */
  static async _cancelStaleInitMissions(deviceIds) {
    if (deviceIds.length === 0) return;

    const staleMissions = await sequelize.models.Mission.findAll({
      where: { status: MISSION_STATUS.INIT },
    });
    for (const stale of staleMissions) {
      const overlaps = (stale.uav ?? []).some((id) => deviceIds.includes(id));
      if (!overlaps) continue;

      await this.editMission({ id: stale.id, status: MISSION_STATUS.CANCELLED });
      // Per-task edit (not a bulk update) so each row goes through editTask() and
      // emits its update — stale-task volume is low, consistency wins. Terminal tasks
      // (e.g. ERROR on load) keep their status: overwriting it would erase why they failed.
      const openTasks = await this.getTasks({ missionId: stale.id, status: [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS] });
      for (const task of openTasks) {
        await this.editTask({ id: task.id, status: TASK_STATUS.CANCELLED });
      }
      logger.info(`_cancelStaleInitMissions: cancelled stale mission=${stale.id} (device overlap with new load)`);
    }
  }

  /** The plan a mission flies. */
  static async getPlanOfMission(missionId) {
    const mission = await this.getMissionValue(missionId);
    return mission && (await missionPlanModel.get(mission.planId));
  }
}

missionModel.failInterruptedMissions();
