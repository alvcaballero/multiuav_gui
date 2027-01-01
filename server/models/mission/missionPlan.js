import sequelize from '../../common/sequelize.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { missionLogger as logger } from '../../common/logger.js';
import { devicesController } from '../../controllers/devices.js';
import { positionsController } from '../../controllers/positions.js';
import { terrainProvider } from '../terrain/terrainProvider.js';
import { convertMissionXYZToLatLong } from './coordinateConverter.js';
import { normalizeMission, withTargetIds, TaskGraphError, TASK_GRAPH_VERSION } from './taskGraph.js';
import { assertMissionValid, missionProblems, PLANNER_PROBLEM, PROBLEM_LEVEL } from './missionValidator.js';

// Plans are stored as received, tagged with their format: consumers (client RuteConvert)
// parse route[] as '3' and tasks[] as '4'.
export const withFormatVersion = (missionData) => ({
  ...missionData,
  version: missionData.tasks ? TASK_GRAPH_VERSION : '3',
});

// What the validator needs to know of the fleet and the ground: the devices by name, their cached position (battery,
// flight phase) and the terrain.
const validatorArgs = () => [
  (name) => devicesController.getByName(name),
  (device) => positionsController.getByDeviceId(device.id),
  { terrain: terrainProvider() },
];

/** What the planner of a stored plan warned about, in the shape of the validator's problems. */
export const plannerProblems = (plan) =>
  (plan?.warnings ?? []).map((message) => ({
    level: PROBLEM_LEVEL.WARNING,
    code: PLANNER_PROBLEM,
    task: null,
    device: null,
    wp: null,
    field: null,
    message,
  }));

/**
 * The stored plans (schemas/database/missionPlan.model.js): how to do it, as a task graph. A plan is never edited:
 * one that changes is another plan, so every mission keeps pointing at exactly what it flew.
 * Flying one is `missionModel.loadPlan`, or `checkPlan` + `launchChecked` (mission.js).
 */
export class missionPlanModel {
  /**
   * Every stored plan is a valid task graph (tasks[] or legacy route[]): validated here
   * so a plan saved straight over HTTP can't fail only later, when it is executed.
   * Throws TaskGraphError (status 400) on an invalid graph.
   * `warnings`: what the planner warned about (string[]), kept with the plan for whoever flies it.
   */
  static async create(missionData, { name = null, source = 'manual', requestId = null, warnings = [] } = {}) {
    normalizeMission(missionData);
    return await sequelize.models.MissionPlan.create({
      missionData: withFormatVersion(withTargetIds(missionData)),
      name,
      source,
      requestId,
      warnings: warnings.length > 0 ? warnings : null,
    });
  }

  static async get(id) {
    return await sequelize.models.MissionPlan.findByPk(id);
  }

  static async getAll() {
    return await sequelize.models.MissionPlan.findAll({ order: [['createdAt', 'DESC']] });
  }

  /**
   * Every problem of a mission against its devices, without storing or loading anything: what the mission
   * editor's Validate button shows. `{ ok, problems: [{ level, task, device, wp, field, message }] }`.
   */
  static async check(missionData) {
    return missionProblems(missionData, ...validatorArgs());
  }

  /**
   * What a launch needs of a plan, or the reason it cannot fly (thrown, status 400, with every problem): an invalid
   * graph, a task asking its device for what it cannot do, or no task with a known device. ONE unknown device only
   * fails its own task, so it comes back as a warning.
   * @returns {Promise<{ graph: object, devices: Map<string, object>, warnings: object[] }>} devices by name
   */
  static async assertFlyable(missionData) {
    const graph = normalizeMission(missionData);
    const problems = await assertMissionValid(missionData, ...validatorArgs());

    const devices = new Map();
    for (const name of new Set(graph.tasks.map((t) => t.device))) {
      const device = await devicesController.getByName(name);
      if (device) devices.set(name, device);
      else logger.warn(`Task device '${name}' not found in DB`);
    }
    if (devices.size === 0) throw new TaskGraphError(['No task of the plan belongs to a known device']);

    return { graph, devices, warnings: problems.filter((problem) => problem.level === PROBLEM_LEVEL.WARNING) };
  }

  /**
   * Shows a plan in the editor of every client. `planId` is only for a plan that IS stored as such: the editor flies
   * that row as long as nobody edits it. A `planId` inside the data (an LLM or a planner writes it) is dropped.
   */
  static async broadcast(missionData, { planId = null, name = missionData?.name } = {}) {
    const hasPlan = (missionData?.route?.length ?? 0) > 0 || (missionData?.tasks?.length ?? 0) > 0;
    if (!hasPlan) {
      return { success: false };
    }
    eventBus.emitSafe(EVENTS.MISSION_PLAN_SHOWN, { ...missionData, name: name || 'name', planId });
    return { success: true };
  }

  static async broadcastXYZ(missionDataXYZ) {
    logger.debug(`broadcastXYZ: ${JSON.stringify(missionDataXYZ)}`);
    return await this.broadcast(convertMissionXYZToLatLong({ ...missionDataXYZ, version: '3' }));
  }
}
