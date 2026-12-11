import { plannersRegistry } from '../models/planners/plannersRegistry.js';
import { plannerMismatch } from '../models/planners/plannerSupport.js';
import { planningController } from './planning.js';

export class plannersController {
  // The planners of config/planning/planners.yaml with their state, to pick one for a mission request
  // (`planner` of POST /api/missions/requests and /preview): id, label, url, protocol, default, timeoutS, manifest,
  // enabled and, when it is not, why. Never the headers the GCS sends them.
  //
  // ?missionType=<id> adds to each one `supports` (it is up AND plans that mission type) and, when it does not,
  // `unsupportedReason`: the picker greys it out and says why, without knowing the manifest rules.
  static getAll(req, res) {
    const planners = plannersRegistry.list();
    if (req.query.missionType == null) return res.json(planners);

    const missionType = planningController.getMissionType(req.query.missionType);
    if (!missionType) {
      return res
        .status(400)
        .json({ error: `Unknown mission type '${req.query.missionType}'`, code: 'UNKNOWN_MISSION_TYPE' });
    }
    res.json(
      planners.map((planner) => {
        const reason = planner.enabled ? plannerMismatch(planner.manifest, missionType) : planner.reason;
        return { ...planner, supports: reason == null, unsupportedReason: reason ?? null };
      })
    );
  }
}
