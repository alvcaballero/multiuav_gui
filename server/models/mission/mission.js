import { devicesController } from '../../controllers/devices.js';
import { missionSMModel } from './missionSM.js';
import { filesController } from '../../controllers/files.js';
import { eventsController } from '../../controllers/events.js';
import { commandsController } from '../../controllers/commands.js';
import { sleep } from '../../common/utils.js';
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
  CONTROL_STATE,
  ON_FAILURE,
} from '../../config/status.js';
import { missionRequestModel } from './missionRequest.js';
import { missionFailure } from './missionFailure.js';
import { missionScheduleModel } from './missionSchedule.js';
import { missionPlanModel, plannerProblems } from './missionPlan.js';
import { requestNotices } from './requestNotices.js';
import { missionForTask, normalizeMission, descendants, waitForBatteryOf, autoTakeoffOf } from './taskGraph.js';
import { preflight, PreflightError } from './preflight.js';
import { PROBLEM_LEVEL } from './missionValidator.js';
import { MISSION_WAIT_TTL_MS } from '../../config/config.js';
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

/** The mission does not exist. */
export class MissionNotFoundError extends Error {
  constructor(missionId) {
    super(`Mission ${missionId} not found`);
    this.name = 'MissionNotFoundError';
    this.status = 404;
  }
}

/** Only a mission waiting for its command (init) can be commanded, cancelled or extended. */
export class MissionNotWaitingError extends Error {
  constructor(message) {
    super(message);
    this.name = 'MissionNotWaitingError';
    this.status = 409;
    this.code = 'NOT_WAITING';
  }
}

const EXPIRED_REASON = 'Cancelled: the time to command it ran out';
const expiryFromNow = () => (MISSION_WAIT_TTL_MS > 0 ? new Date(Date.now() + MISSION_WAIT_TTL_MS) : null);

// Loading, commanding, launching, cancelling, expiring and whatever changes a schedule run one at a time: two loads
// would both pass the preflight, and a cancel in the middle of a load or a command would leave tasks on a cancelled
// mission. Single-process, like the dispatcher. NEVER call it from inside a job: it would wait for itself.
let waitingQueue = Promise.resolve();
export const oneAtATime = (job) => {
  const run = waitingQueue.then(job);
  waitingQueue = run.catch(() => {});
  return run;
};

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
    allowLowBattery = false,
    parentMissionId = null,
    relation = null,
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
        allowLowBattery,
        parentMissionId,
        relation,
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

  static async editMission({ id, uav, status, initTime, endTime, results, errorMessage, controlState, controlMessage }) {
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
    if (controlState !== undefined) myMission.controlState = controlState;
    if (controlMessage !== undefined) myMission.controlMessage = controlMessage;
    await myMission.save();
    this._emitMissionUpdated(myMission);
    return myMission;
  }

  static async editTask(
    {
      id,
      status,
      initTime,
      endTime,
      result,
      currentWp,
      totalWp,
      wpReachedAt,
      errorMessage,
      waitState,
      takeoffAt,
      autoTakeoff,
      controlState,
      controlMessage,
    },
    signals = {}
  ) {
    const task = await this.getTask(id);
    if (!task) {
      return null;
    }
    const failsNow =
      status === TASK_STATUS.ERROR &&
      ![TASK_STATUS.ERROR, TASK_STATUS.END, TASK_STATUS.CANCELLED, TASK_STATUS.SKIPPED].includes(task.status);
    const wasAborting = task.controlState === CONTROL_STATE.ABORTING;
    // An aborted task makes no more progress: a return path over its last waypoint must not complete it (that would
    // launch its dependents). It closes when it lands.
    if (task.controlState === CONTROL_STATE.ABORTING && [TASK_STATUS.RUNNING, TASK_STATUS.COMPLETED].includes(status)) {
      [status, currentWp, wpReachedAt, endTime] = [undefined, undefined, undefined, undefined];
    }
    // A task that will not fly again holds no order.
    if (TASK_TERMINAL_STATUS.includes(status) && status !== TASK_STATUS.COMPLETED) {
      [controlState, controlMessage] = [null, null];
    }
    if (controlState !== undefined) task.controlState = controlState;
    if (controlMessage !== undefined) task.controlMessage = controlMessage;
    // Every task is created together with the graph, so `initTime` would be the creation of the mission, not the
    // start of the task: the reports (events, flown track) of two tasks of one device would overlap. It is
    // restamped the first time the task is commanded, when it really starts.
    const startsNow = status === TASK_STATUS.COMMANDED && task.status !== TASK_STATUS.COMMANDED && !initTime;
    if (status) task.status = status;
    // Only an `init` task waits for a takeoff.
    if (status && status !== TASK_STATUS.INIT) Object.assign(task, { waitState: null, takeoffAt: null });
    if (waitState !== undefined) task.waitState = waitState;
    if (takeoffAt !== undefined) task.takeoffAt = takeoffAt;
    if (autoTakeoff !== undefined) task.autoTakeoff = autoTakeoff;
    if (initTime) task.initTime = initTime;
    else if (startsNow) task.initTime = new Date();
    if (endTime) task.endTime = endTime;
    if (result) task.result = result;
    if (currentWp !== undefined) task.currentWp = currentWp;
    if (totalWp !== undefined) task.totalWp = totalWp;
    if (wpReachedAt !== undefined) task.wpReachedAt = wpReachedAt;
    if (errorMessage != null) task.errorMessage = errorMessage;
    await task.save();
    // `on_failure`, before anyone hears of the failure: an abort must be on the mission before the dispatcher looks.
    if (failsNow) {
      await missionFailure
        .onTaskFailed(task, { wasAborting })
        .catch((err) => logger.error(`on_failure of task ${id}: ${err.stack}`));
    }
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
    const aborted = mission.controlState === CONTROL_STATE.ABORTING;
    let status = MISSION_STATUS.COMPLETED;
    let errorMessage = null;
    if (aborted) [status, errorMessage] = [MISSION_STATUS.CANCELLED, 'Aborted by the operator'];
    else if (noneFlown) [status, errorMessage] = [MISSION_STATUS.ERROR, 'No task of the mission was completed'];
    else if (failed.length > 0) status = MISSION_STATUS.COMPLETED_WITH_ERRORS;

    // Two tasks ending together both get here: only the one whose update finds the mission still alive closes it.
    const [closed] = await sequelize.models.Mission.update(
      { status, endTime: new Date(), controlState: null, controlMessage: null, ...(errorMessage && { errorMessage }) },
      { where: { id: missionId, status: { [Op.in]: MISSION_ALIVE_STATUS } } }
    );
    if (!closed) return;
    this._emitMissionUpdated(await this.getMissionValue(missionId));
    logger.info(`Mission ${missionId} finished status=${status} (failedTasks=${failed.length})`);
    if (!noneFlown) requestNotices.result(missionId);
  }

  /**
   * The operator's load: a stored plan that passes the preflight is loaded on its vehicles and waits for the command.
   * @param {number} planId
   * @param {object} [options]
   * @param {boolean} [options.replaceLoaded] cancel the loaded mission these devices have, instead of refusing
   * @param {boolean} [options.allowLowBattery] the operator's "take off anyway", kept with the mission for the command
   * @returns {Promise<{ missionId: number, planId: number, results: object[], warnings: object[] }>}
   * @throws {PlanNotFoundError|PreflightError} and what missionPlanModel.assertFlyable throws, with nothing created;
   *   {MissionLaunchError} once there is a mission
   */
  static loadPlan(planId, { replaceLoaded = false, allowLowBattery = false } = {}) {
    return oneAtATime(async () => {
      const plan = await missionPlanModel.get(planId);
      if (!plan) throw new PlanNotFoundError(planId);
      const flight = await missionPlanModel.assertFlyable(plan.missionData);
      const problems = await preflight({ ...flight, replaceLoaded, allowLowBattery });
      if (problems.some((p) => p.level === PROBLEM_LEVEL.ERROR)) throw new PreflightError(problems);
      return await this._launch(
        plan,
        { ...flight, warnings: [...plannerProblems(plan), ...flight.warnings, ...problems] },
        { trigger: 'manual', awaitCommand: true, allowLowBattery }
      );
    });
  }

  /**
   * What the plan and the fleet say about taking off now, without doing it.
   * @returns {Promise<{ plan: object, flight: object, problems: object[] }>} `problems`: what its planner warned
   *   about, the validator's warnings and the preflight's errors and warnings
   * @throws {PlanNotFoundError} and what missionPlanModel.assertFlyable throws
   */
  static async checkPlan(planId, { replaceLoaded = false, allowLowBattery = false } = {}) {
    const plan = await missionPlanModel.get(planId);
    if (!plan) throw new PlanNotFoundError(planId);
    const flight = await missionPlanModel.assertFlyable(plan.missionData);
    const now = await preflight({ ...flight, replaceLoaded, allowLowBattery });
    const problems = [...plannerProblems(plan), ...flight.warnings, ...now];
    return { plan, flight, problems };
  }

  /**
   * IT TAKES OFF: launches what `checkPlan` looked at, unless the preflight refused it. Both must run inside the same
   * `oneAtATime` job, so that nothing takes a device in between.
   * @param {object} checked what checkPlan answered
   * @param {{ trigger: string, name?: string, replaceLoaded?: boolean, allowLowBattery?: boolean }} options
   * @returns {Promise<{ missionId: number, planId: number, warnings: object[] }>}
   * @throws {PreflightError} with nothing created; {MissionLaunchError}
   */
  static async launchChecked(
    { plan, flight, problems },
    { trigger, name, replaceLoaded = false, allowLowBattery = false, parentMissionId, relation }
  ) {
    if (problems.some((p) => p.level === PROBLEM_LEVEL.ERROR)) throw new PreflightError(problems);
    const { missionId, planId, warnings } = await this._launch(
      plan,
      { ...flight, warnings: problems },
      { trigger, name, awaitCommand: false, replaceLoaded, allowLowBattery, parentMissionId, relation }
    );
    return { missionId, planId, warnings };
  }

  /**
   * The ONE way a plan becomes a mission, reached only through `loadPlan` and `checkPlan` + `launchChecked`, which run
   * the preflight first. Each call is a new mission of the same plan.
   * @param {object} plan the stored plan
   * @param {{ graph: object, devices: Map<string, object>, warnings: object[] }} flight what assertFlyable gave now
   *   (the fleet may have changed since the plan was saved), with the preflight's warnings
   * @param {object} [options]
   * @param {string} [options.trigger] who asked for it ('manual' | 'automatic' | 'scheduled'), kept with the mission
   * @param {string} [options.name] name of the mission
   * @param {boolean} [options.awaitCommand] true (the default: nothing takes off unless told to): the root tasks are
   *   loaded on their vehicles and the mission waits in INIT (until `expiresAt`) for commandMissionManual. False: it
   *   starts on its own, through the dispatcher.
   * @param {boolean} [options.allowLowBattery] the operator's explicit "take off anyway", only for the roots loaded
   *   by THIS call. The tasks the dispatcher loads (dependents, and a mission that starts on its own) are always
   *   checked.
   * @param {boolean} [options.replaceLoaded] cancel the loaded mission of these devices (a load always does)
   * @param {number} [options.parentMissionId] the mission this one continues, with `relation` ('relief')
   * @returns {Promise<{ missionId: number, planId: number, results: object[], warnings: object[] }>} `results`: one
   *   per root loaded (empty when it starts on its own); `warnings`: the ones that did not stop it
   * @throws {MissionLaunchError} once there is a mission
   */
  static async _launch(
    plan,
    { graph, devices, warnings },
    {
      trigger = 'manual',
      name = `${trigger}_${plan.id}`,
      awaitCommand = true,
      allowLowBattery = false,
      replaceLoaded = false,
      parentMissionId = null,
      relation = null,
    } = {}
  ) {
    const uav = [...devices.values()].map((d) => d.id);
    // A drone can't have two not-yet-commanded missions at once. loadPlan and launchChecked only get here over a
    // loaded mission when the operator accepted to replace it.
    if (awaitCommand || replaceLoaded) await this._cancelStaleInitMissions(uav);
    await missionScheduleModel.closeApprovals(plan.id);

    const { id: missionId } = await this.createMission({
      name,
      planId: plan.id,
      trigger,
      uav,
      status: awaitCommand ? MISSION_STATUS.INIT : MISSION_STATUS.RUNNING,
      allowLowBattery,
      parentMissionId,
      relation,
    });
    try {
      const created = await this._createTasks(missionId, graph.tasks, devices);
      let results = [];
      if (awaitCommand) {
        results = await this._loadRoots(missionId, graph, devices, created, { allowLowBattery });
        // From now, not from before the load: the wait is for the operator.
        await this._updateWaiting(missionId, { expiresAt: expiryFromNow() });
      } else await taskDispatcher.dispatchReady(missionId);
      logger.info(
        `launched plan ${plan.id} as mission ${missionId} (${trigger}, ${awaitCommand ? 'awaiting command' : 'running'}) devices=[${uav.join(',')}] warnings=${warnings.length}`
      );
      return { missionId, planId: plan.id, results, warnings };
    } catch (err) {
      logger.error(`launch of plan ${plan.id} failed in mission ${missionId}: ${err.message}`, err.stack);
      const errorMessage = `Failed to start the mission: ${err.message}`;
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage });
      throw new MissionLaunchError(missionId, err);
    }
  }

  /**
   * Loads only the ROOT tasks (no depends_on) on their vehicles, each with its one-task mission. Dependents stay
   * INIT: the dispatcher loads them once the mission runs. A root that fails to load goes to ERROR, which skips its
   * dependents. Returns one result per root.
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
        response = await commandsController.sendCommandDevice(
          {
            deviceId: device.id,
            type: CommandType.LOAD_MISSION,
            attributes: missionForTask(graph, task.task_id),
          },
          { allowLowBattery }
        );
      } catch (err) {
        response = { state: 'error', msg: err instanceof Error ? err.message : String(err) };
      }
      const ok = response.state !== 'error';
      await this.editTask({
        id: created.get(task.task_id).id,
        status: ok ? TASK_STATUS.LOADED : TASK_STATUS.ERROR,
        errorMessage: ok ? null : `Failed to load the task on the device: ${response.msg ?? 'unknown error'}`,
      });
      results.push({ deviceId: device.id, name: device.name, taskKey: task.task_id, state: response.state, msg: response.msg });
    }

    // If no root loaded (e.g. the only drone failed), the mission is unusable → ERROR.
    // Otherwise it stays INIT and command will start the roots that did load.
    const anyLoaded = results.some((r) => r.state !== 'error' && r.deviceId != null);
    if (!anyLoaded) {
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage: 'No task could be loaded' });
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
        minBattery: waitForBatteryOf(t),
        autoTakeoff: autoTakeoffOf(t),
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
        errorMessage: `Device '${t.device}' does not exist`,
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
    await missionScheduleModel.failInterrupted();
    // Every alive one, however old: getMissionValue() only answers the last 24 h.
    const aliveMissions = await sequelize.models.Mission.findAll({
      where: { status: { [Op.in]: MISSION_ALIVE_STATUS } },
    });
    for (const mission of aliveMissions) {
      // Mission first: once it is no longer alive, closing its tasks below can't
      // trigger _checkMissionComplete into overwriting this status/message.
      await this.editMission({
        id: mission.id,
        status: MISSION_STATUS.ERROR,
        errorMessage: 'Mission interrupted: the server restarted while it was active',
      });
      const openTasks = await this.getTasks({ missionId: mission.id, status: [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS] });
      for (const task of openTasks) {
        const neverStarted = task.status === TASK_STATUS.INIT;
        await this.editTask({
          id: task.id,
          status: neverStarted ? TASK_STATUS.SKIPPED : TASK_STATUS.ERROR,
          errorMessage: neverStarted
            ? 'Task not started: the server restarted before it ran'
            : 'Task interrupted: the server restarted while it was active',
        });
      }
    }
    // No order survives a restart: nothing is confirming it any more. Also on completed tasks and closed missions.
    for (const model of [sequelize.models.Mission, sequelize.models.MissionTask]) {
      await model.update({ controlState: null, controlMessage: null }, { where: { controlState: { [Op.ne]: null } } });
    }
    await missionFailure.failInterrupted();
  }

  /**
   * The last gate before a vehicle is told to take off: true when a pause or abort holds the task, which is then
   * cancelled (abort) or goes back to `init` for the dispatcher to launch on resume.
   */
  static async holdLaunch(taskId) {
    const task = await this.getTask(taskId);
    const mission = task && (await this.getMissionValue(task.missionId));
    const orders = [mission?.controlState, task?.controlState].filter(Boolean);
    if (orders.length === 0) return false;
    if (missionSMModel.hasActor(taskId)) missionSMModel.DeleteActor(taskId);
    if (orders.includes(CONTROL_STATE.ABORTING)) {
      const errorMessage = 'Aborted by the operator before it took off';
      await this.editTask({ id: taskId, status: TASK_STATUS.CANCELLED, errorMessage });
    } else {
      await this.editTask({ id: taskId, status: TASK_STATUS.INIT, errorMessage: 'Held: paused before takeoff' });
    }
    eventBus.emitSafe(EVENTS.TASK_DEVICE_RELEASED, { deviceId: task.deviceId, missionId: task.missionId, taskId });
    return true;
  }

  /**
   * Writes on a mission only while it still waits for its command: the conditional update is what keeps a mission
   * from being both cancelled and commanded.
   * @returns {Promise<boolean>} false when it was not waiting any more
   */
  static async _updateWaiting(missionId, values, where = {}) {
    const [changed] = await sequelize.models.Mission.update(values, {
      where: { id: missionId, status: MISSION_STATUS.INIT, ...where },
    });
    if (changed) this._emitMissionUpdated(await this.getMissionValue(missionId));
    return changed > 0;
  }

  /** Cancels a waiting mission and its open tasks, which frees its devices. False when it was not waiting. */
  static async _closeWaiting(missionId, reason, where) {
    const closed = await this._updateWaiting(
      missionId,
      { status: MISSION_STATUS.CANCELLED, errorMessage: reason, endTime: new Date(), expiresAt: null },
      where
    );
    if (!closed) return false;
    // Per-task edit (not a bulk update) so each row goes through editTask() and emits its update. Terminal tasks
    // (e.g. ERROR on load) keep their status: overwriting it would erase why they failed. Dependents (init) go
    // first, so the dispatcher has nothing left to skip when the roots are cancelled.
    const openTasks = await this.getTasks({ missionId, status: [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS] });
    openTasks.sort((a, b) => Number(b.status === TASK_STATUS.INIT) - Number(a.status === TASK_STATUS.INIT));
    for (const task of openTasks) {
      await this.editTask({ id: task.id, status: TASK_STATUS.CANCELLED, errorMessage: reason });
    }
    logger.info(`mission ${missionId} cancelled while waiting for its command: ${reason}`);
    return true;
  }

  /** The mission, only if it waits for its command. One past its deadline is closed here: the clock ticks late. */
  static async _getWaiting(missionId) {
    const mission = await this.getMissionValue(missionId);
    if (!mission) throw new MissionNotFoundError(missionId);
    if (mission.status !== MISSION_STATUS.INIT) {
      throw new MissionNotWaitingError(`Mission ${missionId} is not waiting for a command (status: ${mission.status})`);
    }
    if (mission.expiresAt && mission.expiresAt <= new Date()) {
      await this._closeWaiting(mission.id, EXPIRED_REASON);
      throw new MissionNotWaitingError(`Mission ${missionId} expired while waiting for its command`);
    }
    return mission;
  }

  /**
   * Cancels a RUNNING mission that has nothing in flight but still has tasks to run (blocked by a device event, or
   * waiting): they are skipped, which frees its devices. Nothing is dispatched while it is being closed.
   */
  static _cancelIdle(missionId) {
    return taskDispatcher.exclusive(missionId, async () => {
      const tasks = await this.getTasks({ missionId });
      const waiting = tasks.filter((t) => t.status === TASK_STATUS.INIT);
      const inFlight =
        tasks.some((t) => TASK_ACTIVE_STATUS.includes(t.status)) ||
        missionSMModel.actorsInFlight().some((a) => a.missionId === missionId);
      if (inFlight || waiting.length === 0) {
        throw new MissionNotWaitingError(`Mission ${missionId} has tasks in flight: it cannot be cancelled`);
      }
      // Mission first: once it is not alive, closing its tasks cannot close it as something else.
      const [closed] = await sequelize.models.Mission.update(
        { status: MISSION_STATUS.CANCELLED, errorMessage: 'Cancelled by the operator', endTime: new Date() },
        { where: { id: missionId, status: MISSION_STATUS.RUNNING } }
      );
      if (!closed) throw new MissionNotWaitingError(`Mission ${missionId} is no longer running`);
      for (const task of waiting) {
        await this.editTask({ id: task.id, status: TASK_STATUS.SKIPPED, errorMessage: 'Cancelled by the operator' });
      }
      await missionFailure.closePending(missionId, ON_FAILURE.CONTINUE);
      const mission = await this.getMissionValue(missionId);
      this._emitMissionUpdated(mission);
      return mission;
    });
  }

  /** @returns {Promise<object>} the mission, cancelled */
  static cancelMission(missionId) {
    return oneAtATime(async () => {
      const mission = await this.getMissionValue(missionId);
      if (mission?.status === MISSION_STATUS.RUNNING) return await this._cancelIdle(mission.id);
      await this._getWaiting(missionId);
      if (!(await this._closeWaiting(missionId, 'Cancelled by the operator'))) {
        throw new MissionNotWaitingError(`Mission ${missionId} is no longer waiting for a command`);
      }
      return await this.getMissionValue(missionId);
    });
  }

  /** Gives a waiting mission a whole new wait. @returns {Promise<object>} the mission */
  static extendMission(missionId) {
    return oneAtATime(async () => {
      await this._getWaiting(missionId);
      if (!(await this._updateWaiting(missionId, { expiresAt: expiryFromNow() }))) {
        throw new MissionNotWaitingError(`Mission ${missionId} is no longer waiting for a command`);
      }
      return await this.getMissionValue(missionId);
    });
  }

  /** Cancels a waiting mission whose deadline is past at `now` (missionScheduler). False when there was nothing to do. */
  static expireMission(missionId, now) {
    return oneAtATime(() => this._closeWaiting(missionId, EXPIRED_REASON, { expiresAt: { [Op.lte]: now } }));
  }

  /** The loaded missions that have a deadline. */
  static async getExpiringMissions() {
    return await sequelize.models.Mission.findAll({
      where: { status: MISSION_STATUS.INIT, expiresAt: { [Op.ne]: null } },
    });
  }

  /**
   * The preflight of a loaded mission, over what will still fly: a root that failed to load, and what depends on it,
   * does not hold the rest back.
   */
  static async _preflightWaiting(mission) {
    const plan = await missionPlanModel.get(mission.planId);
    const graph = normalizeMission(plan.missionData);
    const rows = await this.getTasks({ missionId: mission.id });
    const dead = new Set(rows.filter((t) => TASK_TERMINAL_STATUS.includes(t.status)).map((t) => t.taskKey));
    for (const key of [...dead]) descendants(graph.tasks, key).forEach((k) => dead.add(k));
    const tasks = graph.tasks.filter((t) => !dead.has(t.task_id));

    // By the id the task was loaded on: a device removed and created again with its name is not that device.
    const devices = new Map();
    for (const task of tasks) {
      const device = await devicesController.getByName(task.device);
      const loadedOn = rows.find((row) => row.taskKey === task.task_id)?.deviceId;
      if (device && device.id === loadedOn) devices.set(task.device, device);
    }
    const problems = await preflight({
      graph: { tasks },
      devices,
      ignoreMissionId: mission.id,
      allowLowBattery: mission.allowLowBattery,
    });
    if (problems.some((p) => p.level === PROBLEM_LEVEL.ERROR)) throw new PreflightError(problems);
    // The answer to a command carries no warnings, and the vehicle may have been moved since the load said them.
    for (const { device, message } of problems.filter((p) => p.code === 'ground_difference')) {
      eventsController.addEvent({
        type: 'warning',
        deviceId: devices.get(device).id,
        missionId: mission.id,
        attributes: { action: 'Preflight', message },
      });
    }
  }

  /**
   * Starts a mission launched with `awaitCommand`. Its tasks already exist. Commands each
   * LOADED root and promotes it to COMMANDED (so missionWpTracking picks it up), with
   * a state machine attached in RunningMission so it downloads files and frees its
   * device like any dispatched task. A root that can't be commanded goes to ERROR
   * (skipping its dependents). The mission then runs and the dispatcher takes over
   * the dependents. Returns { missionId, results } (one result per loaded root).
   * The preflight runs again first: the fleet may have changed while it waited.
   * @param {number} missionId
   * @throws {MissionNotFoundError|MissionNotWaitingError|PreflightError} with nothing sent; a refused preflight
   *   leaves the mission waiting
   */
  static commandMissionManual(missionId) {
    return oneAtATime(() => this._command(missionId));
  }

  static async _command(missionId) {
    logger.info(`===== commandMissionManual mission=${missionId} =====`);
    // A repeated command (double click) must not touch a mission already running.
    const mission = await this._getWaiting(missionId);
    await this._preflightWaiting(mission);
    // Taken before anything is sent: from here it cannot be cancelled nor commanded again.
    if (!(await this._updateWaiting(missionId, { status: MISSION_STATUS.RUNNING, expiresAt: null }))) {
      throw new MissionNotWaitingError(`Mission ${missionId} is no longer waiting for a command`);
    }
    const loaded = await this.getTasks({ missionId, status: TASK_STATUS.LOADED });
    if (loaded.length === 0) {
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage: 'No loaded task to command' });
      return { missionId, results: [], state: 'warning', msg: `mission ${missionId} has no loaded tasks` };
    }

    const results = [];
    for (const task of loaded) {
      // A pause or abort that arrived while the others were being commanded.
      if (await this.holdLaunch(task.id)) {
        results.push({ deviceId: task.deviceId, taskKey: task.taskKey, state: 'held', msg: 'paused or aborted' });
        continue;
      }
      let response;
      try {
        response = await commandsController.sendCommandDevice({
          deviceId: task.deviceId,
          type: CommandType.COMMAND_MISSION,
        });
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
          errorMessage: `Failed to command the task on the device: ${response.msg ?? 'unknown error'}`,
        });
      }
      results.push({ deviceId: task.deviceId, taskKey: task.taskKey, state: response.state, msg: response.msg });
    }

    const anyCommanded = results.some((r) => r.state !== 'error');
    if (anyCommanded) {
      await taskDispatcher.dispatchReady(missionId);
    } else {
      await this.editMission({ id: missionId, status: MISSION_STATUS.ERROR, errorMessage: 'No task could be commanded' });
    }

    logger.info(`commandMissionManual finished mission=${missionId} anyCommanded=${anyCommanded}`);
    return { missionId, results };
  }

  /**
   * Cancels any Mission still in INIT (loaded but not yet commanded) that holds one of `deviceIds`, i.e. has an open
   * task on it: the new load supersedes it. A mission whose task on that device already failed does not hold it.
   * @param {number[]} deviceIds
   */
  static async _cancelStaleInitMissions(deviceIds) {
    if (deviceIds.length === 0) return;

    const staleMissions = await sequelize.models.Mission.findAll({
      where: { status: MISSION_STATUS.INIT },
    });
    for (const stale of staleMissions) {
      const open = await this.getTasks({ missionId: stale.id, status: [TASK_STATUS.INIT, ...TASK_ACTIVE_STATUS] });
      if (!open.some((task) => deviceIds.includes(task.deviceId))) continue;
      await this._closeWaiting(stale.id, 'Replaced by a new load on its devices');
    }
  }

  /** The plan a mission flies. */
  static async getPlanOfMission(missionId) {
    const mission = await this.getMissionValue(missionId);
    return mission && (await missionPlanModel.get(mission.planId));
  }
}

missionModel.failInterruptedMissions();
