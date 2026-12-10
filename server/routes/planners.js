import { Router } from 'express';

import { plannersController } from '../controllers/planners.js';

export const plannersRouter = Router();

plannersRouter.get('/', plannersController.getAll);
