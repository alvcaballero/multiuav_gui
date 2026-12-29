import { Router } from 'express';
import multer from 'multer';

import { deviceModelsController } from '../controllers/deviceModels.js';

const upload = multer({
  storage: multer.memoryStorage(),
  limits: { fileSize: 50 * 1024 * 1024 },
});

const uploadFields = upload.fields([
  { name: 'yamlFile', maxCount: 1 },
  { name: 'glb', maxCount: 1 },
]);

export const deviceModelsRouter = Router();

deviceModelsRouter.get('/', deviceModelsController.getAll);
// Before /:model, or 'capabilities' / 'reload' would be read as a model name.
deviceModelsRouter.get('/capabilities', deviceModelsController.getCapabilities);
deviceModelsRouter.post('/reload', deviceModelsController.reload);
deviceModelsRouter.post('/', uploadFields, deviceModelsController.create);
deviceModelsRouter.get('/:model/raw', deviceModelsController.getRaw);
deviceModelsRouter.get('/:model/model', deviceModelsController.serveModel3d);
deviceModelsRouter.put('/:model', uploadFields, deviceModelsController.update);
deviceModelsRouter.delete('/:model', deviceModelsController.remove);
deviceModelsRouter.get('/:model', deviceModelsController.get);
