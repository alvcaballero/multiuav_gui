import { planningModel } from '../models/planning.js';
import { plannersRegistry } from '../models/planners/plannersRegistry.js';
import { planRunner } from '../models/planners/planRunner.js';

export class planningController {
  static async getTypes(req, res) {
    const response = await planningModel.getTypes();
    res.json(response);
  }
  static async getParam(req, res) {
    const response = await planningModel.getParam(req.params.type);
    res.json(response);
  }
  static async getMissionTypes(req, res) {
    const response = await planningModel.getMissionTypes();
    res.json(response);
  }
  static async getDefault(req, res) {
    let response = await planningModel.getDefault();
    res.json(response);
  }
  static async getDefaultPlanning() {
    return await planningModel.getDefault();
  }

  static async setDefault(req, res) {
    try {
      let response = await planningModel.setDefault(req.body);
      res.json(response);
    } catch (error) {
      res.status(500).json({ error: error.message });
    }
  }

  static async getConfigBases() {
    return await planningModel.getBases();
  }
  static async getBasesSettings() {
    return await planningModel.getBasesSettings();
  }
  static getMissionType(id) {
    return planningModel.getMissionType(id);
  }
  /** The planner a mission request goes to, among the ones that plan `missionType` (throws PlannerError). */
  static selectPlanner(requestedId, missionType) {
    return plannersRegistry.select(requestedId, missionType);
  }
  /** Sends the request to `planner` and waits for its plan; `onResult(plan | null, opts)` is called once. */
  static startPlanning(job) {
    return planRunner.start(job);
  }
}
