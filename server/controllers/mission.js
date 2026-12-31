import { missionModel } from '../models/mission/mission.js';
import { missionCoverageModel } from '../models/mission/missionCoverage.js';
import { taskDispatcher } from '../models/mission/taskDispatcher.js';
import { missionControl } from '../models/mission/missionControl.js';
import { missionStatusModel } from '../models/mission/missionStatus.js';
import { missionRecords, assessmentSchema } from '../models/mission/missionRecords.js';
import { obstacleAssist } from '../models/mission/obstacleAssist.js';
import { missionFailure } from '../models/mission/missionFailure.js';
import { missionRelief } from '../models/mission/missionRelief.js';
import { missionPlanModel } from '../models/mission/missionPlan.js';
import { missionRequestModel } from '../models/mission/missionRequest.js';
import { missionScheduler } from '../models/mission/missionScheduler.js';
import { missionScheduleModel, parseSchedule } from '../models/mission/missionSchedule.js';
import { requestPlanningModel, REQUEST_ERROR } from '../models/mission/requestPlanning.js';
import { PLANNER_ERROR } from '../models/planners/plannersRegistry.js';
import {
  validateMissionCollission,
  missionLegs,
  resolveCollisions as resolveCollisionsAlgo,
  formatMissionReport,
  validateInspectionCoverage,
  formatInspectionReport,
} from '../models/collision/index.js';
import { resolveInspectionTargets } from '../models/markers/inspectionTargets.js';
import { devicesController } from './devices.js';
import { missionLogger as logger } from '../common/logger.js';
import { REQUESTED_BY } from '../config/status.js';
import { missionTerrainProblems, aerialDevices, formatProblem, PROBLEM_LEVEL } from '../models/mission/missionValidator.js';
import { convertMissionXYZToLatLong, convertMissionBriefingToXYZ } from '../models/mission/coordinateConverter.js';
import { terrainProvider } from '../models/terrain/terrainProvider.js';

/**
 * Terrain clearance of a mission in XYZ (what /validate receives): converts it to geodetic and runs the
 * validator's rule. `{ checked, problems }`; a provider that cannot answer is a WARNING, never a pass.
 */
async function checkTerrainOfXYZ(mission) {
  if (!mission.global_origin) {
    const message = 'terrain was NOT checked: the mission has no global_origin to place its waypoints on the map';
    return { checked: false, problems: [{ level: PROBLEM_LEVEL.WARNING, task: null, device: null, wp: null, field: 'terrain', message }] };
  }
  const problems = await missionTerrainProblems(
    convertMissionXYZToLatLong(mission),
    (name) => devicesController.getByName(name),
    { terrain: terrainProvider() }
  );
  return { checked: !problems.some((p) => p.message.startsWith('terrain was NOT checked')), problems };
}

// How a refusal of requestMission that the caller can fix is answered. The planner being unreachable is the
// server's problem (503), not the request's.
// A function, not a constant: models/mission/ and this file import each other (the state machine calls the
// controller), so REQUEST_ERROR may not exist yet when this module is evaluated.
const requestErrorStatus = (code) =>
  ({
    [REQUEST_ERROR.UNKNOWN_MISSION_TYPE]: 400,
    [PLANNER_ERROR.UNKNOWN]: 400,
    [PLANNER_ERROR.UNSUPPORTED]: 422,
    [PLANNER_ERROR.DISABLED]: 503,
    [PLANNER_ERROR.NO_PLANNER]: 503,
    [REQUEST_ERROR.NO_BASES]: 422,
    [REQUEST_ERROR.NO_DEVICES]: 422,
    [REQUEST_ERROR.PLANNING_FAILED]: 502,
    [REQUEST_ERROR.PLANNING_TIMEOUT]: 504,
  })[code] ?? 500;

// The `assignments` of a request body (`[{ device: { id }, base: { id, latitude, longitude }, settings }]`: the
// device ↔ base pairs of the planning page, saved or not) in the shape buildPlannerRequest reads
// (`getBasesSettings`: `devices`, not `device`). undefined = the saved ones.
const assignmentsOf = (assignments) =>
  assignments?.map(({ device, base, settings }) => ({ devices: device, base, settings }));

// The mission of a body: itself ({ tasks: [...] } or legacy { route: [...] }), or wrapped as { mission: {...} }.
const missionOf = (body) => (body?.tasks || body?.route ? body : (body?.mission ?? {}));

/**
 * Runs an action on the plan or mission of the URL and answers it. A refusal carries its own `status`, and some a
 * `code` and the `problems` (PreflightError, the validation errors).
 */
async function answer(res, what, rawId, action) {
  const id = Number(rawId);
  if (!Number.isInteger(id) || id <= 0) return res.status(404).json({ error: `Unknown id '${rawId}'` });
  try {
    res.json(await action(id));
  } catch (error) {
    logger.error(`Error in ${what}: ${error.message}`);
    res.status(error.status || 500).json({
      error: error.message || `Failed: ${what}`,
      code: error.code,
      errors: error.errors,
      problems: error.problems,
    });
  }
}

/** `answer` for a pause / resume / abort, leaving the order recorded (models/mission/missionRecords.js). */
function ordered(req, res, order, scope, action) {
  return answer(res, `${order} ${scope}`, req.params.id, async (id) => {
    const record = { order, scope, id, requestedBy: req.body?.requestedBy };
    try {
      const result = await action(id);
      await missionRecords.addOrder({ ...record, answer: result });
      return result;
    } catch (error) {
      await missionRecords.addOrder({ ...record, error });
      throw error;
    }
  });
}

/**
 * Build a single unambiguous reason string for the OVERALL verdict, combining
 * collision and inspection-coverage results so the caller doesn't have to
 * infer it from separate per-section status lines.
 */
function buildOverallReason(result, inspection, unknownTargetIds) {
  const reasons = [];
  if (result.totalCollisions > 0) {
    reasons.push(`${result.totalCollisions} collision(s) with obstacles`);
  }
  if (result.interRouteCollisions?.length > 0) {
    reasons.push(`${result.interRouteCollisions.length} inter-UAV conflict(s)`);
  }
  if (inspection?.missing.length > 0) {
    reasons.push(`${inspection.missing.length} target(s) not covered`);
  }
  if (unknownTargetIds.length > 0) {
    reasons.push(`${unknownTargetIds.length} unknown target id(s)`);
  }
  if (reasons.length > 0) {
    return reasons.join('; ');
  }
  return inspection ? 'no collisions, all targets inspected' : 'no collisions';
}

class missionController {
  static getMission = async (req, res) => {
    const response = await missionModel.getMissionValue(req.query.id, req.query.all === 'true');
    res.json(response);
  };

  static showMission = async (req, res) => {
    try {
      const response = await missionPlanModel.broadcast(req.body);
      res.json(response);
    } catch (err) {
      logger.error(`showMission: ${err.message}`);
      res.status(500).json({ error: err.message });
    }
  };

  static getTasks = async (req, res) => {
    const { id, missionId, deviceId, status } = req.query;
    res.json(await missionModel.getTasks({ id, missionId, deviceId, status }));
  };
  // Plans a mission request and returns the plan, with no mission created and nothing sent to a device (the
  // operator looks at it first). Body: the one of `requestMission` plus `assignments` (optional, `[{ device: { id },
  // base: { id, latitude, longitude }, settings }]`: the pairs of the planning page, saved or not; without them, the
  // saved ones). Waits for the planner. 200 { planner, plan, problems }; a refusal is `{ error, code }`.
  static previewMission = async (req, res) => {
    const { objetivo, name, planner, assignments } = req.body ?? {};
    const locations = req.body?.locations ?? req.body?.loc;
    if (planner != null && (typeof planner !== 'string' || planner === '')) {
      return res
        .status(400)
        .json({ error: "'planner' must be the id of a planner (a string)", code: 'INVALID_PLANNER' });
    }
    if (!Array.isArray(locations)) {
      return res.status(400).json({ error: "'locations' must be a list", code: 'INVALID_LOCATIONS' });
    }
    if (assignments != null && !Array.isArray(assignments)) {
      return res.status(400).json({ error: "'assignments' must be a list", code: 'INVALID_ASSIGNMENTS' });
    }
    try {
      const result = await requestPlanningModel.preview({
        name,
        objetivo,
        locations,
        planner,
        assignments: assignmentsOf(assignments),
      });
      res.json(result);
    } catch (error) {
      if (error.code) {
        return res.status(requestErrorStatus(error.code)).json({ error: error.message, code: error.code });
      }
      logger.error(`Error in previewMission: ${error.message}`);
      res.status(500).json({ error: error.message || 'Failed to plan the mission.' });
    }
  };
  static requestMission = async (req, res) => {
    logger.info(`requestMission: ${JSON.stringify(req.body)}`);
    let id = req.body.id || req.body.mission_id;
    let name = req.body.name;
    let objetivo = req.body.objetivo;
    // Optional: the id of the planner that must plan it (GET /api/planners). Without it, the default one.
    const planner = req.body.planner;
    if (planner != null && (typeof planner !== 'string' || planner === '')) {
      return res
        .status(400)
        .json({ error: "'planner' must be the id of a planner (a string)", code: 'INVALID_PLANNER' });
    }
    // Optional: the device ↔ base pairs to plan with (the page's, saved or not). Without them, the saved ones.
    const assignments = req.body.assignments;
    if (assignments != null && !Array.isArray(assignments)) {
      return res.status(400).json({ error: "'assignments' must be a list", code: 'INVALID_ASSIGNMENTS' });
    }
    // Who asks (REQUESTED_BY). Without it, the external system: it is told how its mission goes.
    const requestedBy = req.body.requestedBy ?? REQUESTED_BY.EXTERNAL;
    if (!Object.values(REQUESTED_BY).includes(requestedBy)) {
      return res.status(400).json({
        error: `'requestedBy' must be one of: ${Object.values(REQUESTED_BY).join(', ')}`,
        code: 'INVALID_REQUESTED_BY',
      });
    }
    let locations = req.body.locations || req.body.loc;
    let meteo = []; // req.body.meteo;
    for (let i = 0; i < locations.length; i++) {
      locations[i].hasOwnProperty('items') ? null : (locations[i].items = []);
      locations[i].hasOwnProperty('geo_points') ? (locations[i].items = locations[i].geo_points) : null;
      locations[i].hasOwnProperty('geopoints') ? (locations[i].items = locations[i].geopoints) : null;

      for (let j = 0; j < locations[i].items.length; j++) {
        locations[i].items[j].hasOwnProperty('lat')
          ? (locations[i].items[j].latitude = locations[i].items[j].lat)
          : null;
        locations[i].items[j].hasOwnProperty('lon')
          ? (locations[i].items[j].longitude = locations[i].items[j].lon)
          : null;
      }
    }
    // `scheduledAt` (+ `toleranceS`, `autoLaunch`, `replan`): plan it now, fly it then. Checked before anything is
    // asked: a bad date refuses the request, it never flies now.
    let schedule;
    try {
      schedule = parseSchedule(req.body);
    } catch (error) {
      return res.status(error.status).json({ error: error.message, code: error.code });
    }
    logger.debug(`requestMission id=${id}`);
    const result = await requestPlanningModel.request({
      id,
      requestedBy,
      name,
      objetivo,
      locations,
      meteo,
      planner,
      assignments: assignmentsOf(assignments),
      schedule,
    });
    if (result?.error) {
      return res
        .status(requestErrorStatus(result.error.code))
        .json({ error: result.error.message, code: result.error.code });
    }
    // The external system only knows this answer: its refusals are in the request's row, as always.
    if (!schedule && requestedBy !== REQUESTED_BY.OPERATOR) return res.status(200).json('all ok');
    // Refused without a code (no base, no device): nothing was asked and whoever asked must not think so.
    if (result.status === 'ERROR') {
      const request = await missionRequestModel.get(result.requestId);
      return res.status(422).json({ error: request.errorMessage, code: REQUEST_ERROR.NO_DEVICES });
    }
    res.status(200).json({ requestId: result.requestId, scheduleId: result.scheduleId });
  };

  static getMissionRequests = async (req, res) => {
    res.json(await missionRequestModel.getAll());
  };

  static getMissionRequestById = async (req, res) => {
    const response = await missionRequestModel.get(req.params.id);
    if (!response) return res.status(404).json({ error: 'MissionRequest not found' });
    res.json(response);
  };

  static showMissionXYZ = async (req, res) => {
    try {
      const response = await missionPlanModel.broadcastXYZ(req.body);
      res.json(response);
    } catch (error) {
      logger.error(`Error in showMissionXYZ: ${error.message}`);
      res.status(500).json({ error: error.message || 'Failed to show mission XYZ.' });
    }
  };

  // `POST /missions/plans/:id/launch`: IT TAKES OFF ({ missionId, planId, warnings }), unless the body has
  // `scheduledAt`: then 201 { scheduleId, schedule } and nothing is launched. Body: `{ scheduledAt?, toleranceS?,
  // autoLaunch?, replan?, name?, replaceLoaded? }`.
  static launchMissionPlan = async (req, res) => {
    // A body of another type is not parsed: its `scheduledAt` would be missed and the plan would take off now.
    if (req.is('application/json') === false) {
      return res.status(400).json({ error: 'El cuerpo debe ser application/json', code: 'INVALID_SCHEDULE' });
    }
    const body = req.body ?? {};
    await answer(res, 'launchMissionPlan', req.params.id, async (planId) => {
      const schedule = parseSchedule(body);
      const name = typeof body.name === 'string' && body.name.trim() ? body.name.trim() : undefined;
      if (!schedule) {
        // `?allowLowBattery=true`: the operator's confirmation in the UI, query only (never from the JSON body).
        return missionScheduler.launchNow(planId, {
          name,
          replaceLoaded: body.replaceLoaded === true,
          allowLowBattery: req.query?.allowLowBattery === 'true',
        });
      }
      const row = await missionScheduler.schedulePlan(planId, schedule, { name });
      res.status(201);
      return { scheduleId: row.id, schedule: row };
    });
  };

  // ─── Takeoffs still to come (MissionSchedule) ────────────────────────────

  static getSchedules = async (req, res) => {
    res.json(await missionScheduleModel.list(req.query));
  };

  static getScheduleById = (req, res) => answer(res, 'getScheduleById', req.params.id, (id) => missionScheduler._get(id));

  static patchSchedule = (req, res) =>
    answer(res, 'patchSchedule', req.params.id, (id) => missionScheduler.patch(id, req.body ?? {}));

  // `confirm` takes optional `{ planId, replaceLoaded }` in body and `?allowLowBattery=true` in query (operator only).
  static confirmSchedule = (req, res) =>
    answer(res, 'confirmSchedule', req.params.id, (id) =>
      missionScheduler.confirm(id, {
        planId: req.body?.planId,
        replaceLoaded: req.body?.replaceLoaded === true,
        allowLowBattery: req.query?.allowLowBattery === 'true',
      })
    );

  static cancelSchedule = (req, res) => answer(res, 'cancelSchedule', req.params.id, (id) => missionScheduler.cancel(id));

  static replanSchedule = (req, res) => answer(res, 'replanSchedule', req.params.id, (id) => missionScheduler.replan(id));

  static extendSchedule = (req, res) => answer(res, 'extendSchedule', req.params.id, (id) => missionScheduler.extend(id));

  // Manual flow — load a stored plan (`POST /missions/plans/:id/load`). Body: `{ replaceLoaded? }`.
  // Returns { missionId, planId, results, warnings } (`warnings`: what the validator and the preflight found that did
  // not stop the load).
  static loadMissionPlan = async (req, res) => {
    // `?allowLowBattery=true`: the operator's confirmation in the UI, never something a planner or the LLM writes.
    const options = {
      allowLowBattery: req.query?.allowLowBattery === 'true',
      replaceLoaded: req.body?.replaceLoaded === true,
    };
    await answer(res, 'loadMissionPlan', req.params.id, (planId) => missionModel.loadPlan(planId, options));
  };

  // Validate without loading (the mission editor's Validate button). Body: a mission (see missionOf).
  // Returns { ok, problems: [{ level, task, device, wp, field, message }] }: 200 even when not ok,
  // the problems ARE the answer.
  static checkMission = async (req, res) => {
    try {
      res.json(await missionPlanModel.check(missionOf(req.body)));
    } catch (error) {
      logger.error(`Error in checkMission: ${error.message}`);
      res.status(500).json({ error: error.message || 'Failed to check mission.' });
    }
  };

  // A loaded mission: command it (IT TAKES OFF; { missionId, results }), cancel it or give it a new wait (both answer
  // the mission). Only while it waits for its command: else 409 { error, code: 'NOT_WAITING' }.
  static commandMission = (req, res) =>
    answer(res, 'commandMission', req.params.id, (id) => missionModel.commandMissionManual(id));

  static takeoffTask = (req, res) =>
    answer(res, 'takeoffTask', req.params.id, (id) => taskDispatcher.takeoff(id));

  static pauseTaskCountdown = (req, res) =>
    answer(res, 'pauseTaskCountdown', req.params.id, (id) => taskDispatcher.pauseCountdown(id));

  static cancelTask = (req, res) => answer(res, 'cancelTask', req.params.id, (id) => taskDispatcher.cancelTask(id));

  // Pause, resume and abort (models/mission/missionControl.js): one device or the whole mission.
  static pauseTask = (req, res) => ordered(req, res, 'pause', 'task', (id) => missionControl.pauseTask(id));
  static resumeTask = (req, res) => ordered(req, res, 'resume', 'task', (id) => missionControl.resumeTask(id));
  static abortTask = (req, res) => ordered(req, res, 'abort', 'task', (id) => missionControl.abortTask(id));
  static pauseMission = (req, res) => ordered(req, res, 'pause', 'mission', (id) => missionControl.pauseMission(id));
  static resumeMission = (req, res) => ordered(req, res, 'resume', 'mission', (id) => missionControl.resumeMission(id));
  static abortMission = (req, res) => ordered(req, res, 'abort', 'mission', (id) => missionControl.abortMission(id));

  static getMissionStatus = (req, res) =>
    answer(res, 'getMissionStatus', req.params.id, (id) => missionStatusModel.ofMission(id));

  static addAssessment = (req, res) => {
    const parsed = assessmentSchema.safeParse(req.body);
    if (!parsed.success) {
      const problems = parsed.error.issues.map((i) => `${i.path.join('.')}: ${i.message}`);
      return res.status(400).json({ error: `Invalid assessment: ${problems.join('; ')}`, code: 'INVALID_ASSESSMENT' });
    }
    return answer(res, 'addAssessment', req.params.id, (id) => missionRecords.addAssessment(id, parsed.data));
  };

  // A vehicle stopped by an obstacle (models/mission/obstacleAssist.js).
  static getObstacleContext = (req, res) =>
    answer(res, 'getObstacleContext', req.params.id, (id) => obstacleAssist.context(id));
  static obstacleManoeuvre = (req, res) =>
    answer(res, 'obstacleManoeuvre', req.params.id, (id) => obstacleAssist.execute(id, req.body));

  static cancelMission = (req, res) =>
    answer(res, 'cancelMission', req.params.id, (id) => missionModel.cancelMission(id));

  static extendMission = (req, res) =>
    answer(res, 'extendMission', req.params.id, (id) => missionModel.extendMission(id));

  static getMissionCoverage = (req, res) =>
    answer(res, 'getMissionCoverage', req.params.id, (id) => missionCoverageModel.ofMission(id));

  // Failed tasks (models/mission/missionFailure.js) and their relief (missionRelief.js).
  static getDecisions = async (req, res) => {
    const { missionId, status } = req.query;
    try {
      res.json(await missionFailure.list({ missionId, status }));
    } catch (error) {
      logger.error(`getDecisions: ${error.message}`);
      res.status(500).json({ error: error.message });
    }
  };

  static getDecision = (req, res) => answer(res, 'getDecision', req.params.id, (id) => missionFailure.get(id));

  static answerDecision = (req, res) =>
    answer(res, 'answerDecision', req.params.id, (id) => missionFailure.answer(id, req.body?.choice));

  static proposeRelief = (req, res) =>
    answer(res, 'proposeRelief', req.params.id, (id) =>
      missionRelief.propose(id, {
        deviceId: req.body?.deviceId ?? undefined,
        includeUnproven: req.body?.includeUnproven === true,
      })
    );

  // IT TAKES OFF.
  static launchRelief = (req, res) =>
    answer(res, 'launchRelief', req.params.id, (id) =>
      missionRelief.launch(id, {
        planId: req.body?.planId,
        confirmFailedUnknown: req.body?.confirmFailedUnknown === true,
      })
    );

  static holdLaunch = (taskId) => {
    return missionModel.holdLaunch(taskId);
  };
  static editMission = (payload) => {
    return missionModel.editMission(payload);
  };
  static shouldDownloadFiles = (taskId) => {
    return missionModel.shouldDownloadFiles(taskId);
  };
  static getTask = (taskId) => {
    return missionModel.getTask(taskId);
  };
  static editTask = (payload) => {
    return missionModel.editTask(payload);
  };
  static finishTask = (taskId) => {
    return missionModel.finishTask(taskId);
  };
  static deviceFinishMission = ({ name, id }) => {
    return missionModel.deviceFinishMission({ name, id });
  };
  static deviceFinishSyncFiles = ({ name, id }) => {
    return missionModel.deviceFinishSyncFiles({ name, id });
  };
  static deviceSyncFilesFailed = ({ name, message }) => {
    return missionModel.deviceSyncFilesFailed({ name, message });
  };
  static reportDownloadFailed = (taskId, reason) => {
    return missionModel.reportDownloadFailed(taskId, reason);
  };
  static endTask = (taskId) => {
    return missionModel.endTask(taskId);
  };
  static getMissionById = async (missionId) => {
    return await missionModel.getMissionValue(missionId);
  };
  static getPlanOfMission = async (missionId) => {
    return await missionModel.getPlanOfMission(missionId);
  };
  static updateTaskFiles = (taskId) => {
    return missionModel.updateTaskFiles(taskId);
  };
  static updateMission = ({ device, mission, state }) => {
    missionModel.updateMission({ device, mission, state });
    return true;
  };

  static convertGeodeticToXYZ = async (req, res) => {
    const missionBriefing = req.body;
    if (!missionBriefing.selected_devices || !missionBriefing.targets) {
      return res.status(400).json({ error: 'selected_devices and targets are required.' });
    }
    try {
      const missionDataXYZ = await convertMissionBriefingToXYZ(missionBriefing);
      res.json(missionDataXYZ);
    } catch (error) {
      logger.error(`Error in convertGeodeticToXYZ: ${error.message}`);
      res.status(error.status || 500).json({ error: error.message });
    }
  };

  static convertXYZToGeodetic = async (req, res) => {
    const missionDataXYZ = req.body;
    if (!Array.isArray(missionDataXYZ.tasks) && !Array.isArray(missionDataXYZ.route)) {
      return res.status(400).json({ error: 'tasks (or legacy route) is required.' });
    }
    try {
      const missionGeodetic = convertMissionXYZToLatLong(missionDataXYZ);
      res.json(missionGeodetic);
    } catch (error) {
      logger.error(`Error in convertXYZToGeodetic: ${error.message}`);
      res.status(500).json({ error: error.message });
    }
  };

  static createMissionPlan = async (req, res) => {
    const { missionData, name, source } = req.body;
    if (!missionData) {
      return res.status(400).json({ error: 'missionData is required.' });
    }
    try {
      const saved = await missionPlanModel.create(missionData, { name, source });
      res.status(201).json({ id: saved.id, name: saved.name, createdAt: saved.createdAt });
    } catch (error) {
      logger.error(`Error in createMissionPlan: ${error.message}`);
      // TaskGraphError carries status 400 and every validation error.
      res.status(error.status || 500).json({ error: error.message, errors: error.errors });
    }
  };

  static getMissionPlans = async (req, res) => {
    const response = await missionPlanModel.getAll();
    res.json(response);
  };

  static getMissionPlanById = async (req, res) => {
    const response = await missionPlanModel.get(req.params.id);
    if (!response) return res.status(404).json({ error: 'MissionPlan not found' });
    res.json(response);
  };

  static showMissionPlan = async (req, res) => {
    const plan = await missionPlanModel.get(req.params.id);
    if (!plan) return res.status(404).json({ error: 'MissionPlan not found' });
    await missionPlanModel.broadcast(plan.missionData, { planId: plan.id });
    res.json({ ok: true });
  };

  /**
   * Validate mission for collisions without modifying it. Optionally also
   * validates inspection coverage: pass target_ids (catalog ElementItem ids,
   * NOT positions) and every waypoint gets checked against the target's real
   * position/type resolved server-side from the SQL catalog - the LLM never
   * gets to supply the position that's being checked against.
   * POST /missions/validate
   * Body: { mission: MissionObject, collision_objects: ObstacleArray, target_ids?: (number|string)[] }
   */
  static validateCollisions = async (req, res) => {
    try {
      const { mission, collision_objects, target_ids } = req.body;

      if (!mission) {
        return res.status(400).json({ error: 'Mission data is required' });
      }

      if (!collision_objects || !Array.isArray(collision_objects)) {
        return res.status(400).json({ error: 'collision_objects array is required' });
      }

      // An invalid task graph (cycle, unknown dependency...) throws a TaskGraphError: the catch answers 400
      for (const leg of missionLegs(mission) ?? []) {
        const name = leg.device ?? leg.uav;
        const device = await devicesController.getByName(name);
        if (!device) {
          return res.status(400).json({ error: `UAV '${name}' does not exist. Please try again.` });
        }
      }

      const result = validateMissionCollission(mission, collision_objects);

      let inspection = null;
      let unknownTargetIds = [];
      if (target_ids && Array.isArray(target_ids) && target_ids.length > 0) {
        if (!mission.global_origin) {
          return res.status(400).json({ error: 'mission.global_origin is required to validate target_ids' });
        }

        const { targets, notFound } = await resolveInspectionTargets(target_ids, mission.global_origin);
        inspection = validateInspectionCoverage(mission, targets, collision_objects);
        unknownTargetIds = notFound;
        if (notFound.length > 0) {
          inspection.valid = false;
        }
      }

      // Clearance over the ground, the same rule the load applies. It needs the mission in geodetic
      // coordinates, so it needs global_origin: without it the answer says the terrain was NOT checked.
      const terrain = await checkTerrainOfXYZ(mission);
      const terrainErrors = terrain.problems.filter((p) => p.level === PROBLEM_LEVEL.ERROR);

      const overallValid = result.valid && (inspection?.valid ?? true) && terrainErrors.length === 0;
      const overallReason = [
        buildOverallReason(result, inspection, unknownTargetIds),
        terrainErrors.length > 0 ? `${terrainErrors.length} terrain clearance error(s)` : null,
      ]
        .filter(Boolean)
        .join('; ');

      let report =
        `OVERALL: ${overallValid ? '✅ VALID' : '❌ INVALID'} — ${overallReason}\n\n` + formatMissionReport(result);
      if (terrain.problems.length > 0) {
        report += '\n\n#### [TERRAIN]\n' + terrain.problems.map((p) => `  * ${p.level.toUpperCase()}: ${formatProblem(p)}`).join('\n');
      }
      if (inspection) {
        report += '\n\n' + formatInspectionReport(inspection);
      }
      if (unknownTargetIds.length > 0) {
        report += `\n\n#### [UNKNOWN TARGET IDS]\n  * These ids don't exist in the catalog: ${unknownTargetIds.join(', ')}`;
      }

      res.json({
        valid: overallValid,
        totalCollisions: result.totalCollisions,
        totalWarnings: result.totalWarnings,
        routes: result.routes,
        interRouteCollisions: result.interRouteCollisions,
        inspection,
        terrain,
        report,
      });
    } catch (error) {
      logger.error(`Error validating collisions: ${error.message}`);
      res.status(error.status || 500).json({ error: error.message || 'Failed to validate collisions', errors: error.errors });
    }
  };

  /**
   * Validate and automatically resolve collisions with detours
   * POST /missions/resolve
   * Body: { mission: MissionObject, collision_objects: ObstacleArray }
   */
  static resolveCollisions = async (req, res) => {
    try {
      const { mission, collision_objects } = req.body;

      if (!mission) {
        return res.status(400).json({ error: 'Mission data is required' });
      }

      if (!collision_objects || !Array.isArray(collision_objects)) {
        return res.status(400).json({ error: 'collision_objects array is required' });
      }

      // First validate
      const validation = validateMissionCollission(mission, collision_objects);

      if (validation.valid) {
        return res.json({
          modified: false,
          message: 'Mission is already collision-free',
          mission,
          validation,
        });
      }

      // Resolve collisions: a detour over an obstacle only for the devices that fly
      const items = mission.tasks ?? mission.route ?? [];
      const isAerial = await aerialDevices(
        items.map((item) => item.device ?? item.uav),
        (name) => devicesController.getByName(name)
      );
      const result = resolveCollisionsAlgo(mission, collision_objects, { isAerial });

      // Validate the corrected mission
      const finalValidation = validateMissionCollission(result.mission, collision_objects);

      res.json({
        modified: true,
        detoursApplied: result.totalDetoursApplied,
        mission: result.mission,
        report: result.report,
        validation: finalValidation,
      });
    } catch (error) {
      logger.error(`Error resolving collisions: ${error.message}`);
      res.status(error.status || 500).json({ error: error.message || 'Failed to resolve collisions', errors: error.errors });
    }
  };
}

export { missionController };
