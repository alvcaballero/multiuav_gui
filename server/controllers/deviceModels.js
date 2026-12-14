import { deviceModelsModel } from '../models/deviceModels/deviceModels.js';

export class deviceModelsController {
  // ?category=dji_M300 → only the models a device of that category can be, its default first.
  static getAll(req, res) {
    res.json(deviceModelsModel.list({ category: req.query.category }));
  }

  // The capability catalog (config/devices/capabilities.yaml): key → { label, description, commands, slots }.
  static getCapabilities(req, res) {
    res.json(deviceModelsModel.getCapabilities());
  }

  // The 3D model a model keeps in its folder (model.glb, or model.private.glb: not in git). The path comes
  // from the catalog read at boot, never from the request, so the key cannot reach outside the folders.
  static serveModel3d(req, res) {
    const file = deviceModelsModel.assetPathOf(req.params.model);
    if (!file) return res.status(404).json({ error: `device model '${req.params.model}' has no 3D model` });
    res.sendFile(file);
  }

  static get(req, res) {
    const model = deviceModelsModel.get(req.params.model);
    if (!model) return res.status(404).json({ error: `unknown device model '${req.params.model}'` });
    res.json({ name: req.params.model, ...model });
  }
}
