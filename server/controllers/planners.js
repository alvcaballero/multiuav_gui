import { plannersRegistry } from '../models/planners/plannersRegistry.js';

export class plannersController {
  // The planners of config/planning/planners.yaml with their state, to pick one for a mission request
  // (`planner` of POST /api/missions/requests): id, label, url, protocol, default, timeoutS, manifest, enabled and,
  // when it is not, why. Never the headers the GCS sends them.
  static getAll(req, res) {
    res.json(plannersRegistry.list());
  }
}
