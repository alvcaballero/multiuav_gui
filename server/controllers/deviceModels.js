import { DeviceModelError, deviceModelsModel } from '../models/deviceModels/deviceModels.js';

function respondWrite(res, write, successStatus = 200) {
  try {
    const result = write();
    return res.status(successStatus).json(result ?? { ok: true });
  } catch (err) {
    if (!(err instanceof DeviceModelError)) throw err;
    return res.status(err.status).json({ error: err.message, errors: err.errors });
  }
}

function extractUpload(req) {
  const yamlFile = req.files?.yamlFile?.[0];
  const glbFile = req.files?.glb?.[0];
  const yamlText = yamlFile ? yamlFile.buffer.toString('utf8') : req.body?.yaml;
  const glbBuffer = glbFile ? glbFile.buffer : null;
  return { yamlText, glbBuffer };
}

export class deviceModelsController {
  // ?category=dji_M300 → only the models a device of that category can be, its default first.
  static getAll(req, res) {
    res.json(deviceModelsModel.list({ category: req.query.category }));
  }

  // The capability catalog (config/devices/capabilities.yaml): key → { label, description, commands, slots }.
  static getCapabilities(req, res) {
    res.json(deviceModelsModel.getCapabilities());
  }

  // Re-reads built-in + user device models from disk without restarting the server.
  static reload(_req, res) {
    res.json(deviceModelsModel.reload());
  }

  // The 3D model a model keeps in its folder (model.glb, or model.private.glb: not in git). The path comes
  // from the catalog read on boot/reload, never from the request, so the key cannot reach outside the folders.
  static serveModel3d(req, res) {
    const file = deviceModelsModel.assetPathOf(req.params.model);
    if (!file) return res.status(404).json({ error: `device model '${req.params.model}' has no 3D model` });
    res.sendFile(file);
  }

  static getRaw(req, res) {
    const raw = deviceModelsModel.getRaw(req.params.model);
    if (!raw) return res.status(404).json({ error: `unknown device model '${req.params.model}'` });
    res.json({ name: req.params.model, ...raw });
  }

  static create(req, res) {
    const key = String(req.body?.key ?? '').trim();
    const { yamlText, glbBuffer } = extractUpload(req);
    return respondWrite(
      res,
      () => deviceModelsModel.saveUserModel(key, { yamlText, glbBuffer, overwrite: false }),
      201
    );
  }

  static update(req, res) {
    const key = req.params.model;
    const { yamlText, glbBuffer } = extractUpload(req);
    return respondWrite(res, () => deviceModelsModel.saveUserModel(key, { yamlText, glbBuffer, overwrite: true }));
  }

  static remove(req, res) {
    return respondWrite(res, () => {
      deviceModelsModel.deleteUserModel(req.params.model);
      return { deleted: req.params.model };
    });
  }

  static get(req, res) {
    const model = deviceModelsModel.get(req.params.model);
    if (!model) return res.status(404).json({ error: `unknown device model '${req.params.model}'` });
    res.json({
      name: req.params.model,
      isCustom: deviceModelsModel.isCustom(req.params.model),
      hasModel3d: Boolean(deviceModelsModel.assetPathOf(req.params.model)),
      ...model,
    });
  }
}
