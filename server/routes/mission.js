import { Router } from 'express';

import { missionController } from '../controllers/mission.js';
export const createMissionRouter = () => {
  const missionRouter = Router();

  missionRouter.get('/', missionController.getMission);
  missionRouter.post('/', missionController.createMission);
  missionRouter.get('/tasks', missionController.getTasks);
  // What was asked, with the reason of the ones that got no mission.
  missionRouter.get('/requests', missionController.getMissionRequests);
  missionRouter.get('/requests/:id', missionController.getMissionRequestById);
  missionRouter.post('/requests', missionController.requestMission);
  // The same request, planned and returned: no mission, nothing sent to a device.
  missionRouter.post('/preview', missionController.previewMission);
  // Deprecated alias: the external ExtApp still posts here. Remove once it uses /requests.
  missionRouter.post('/sendTask', missionController.requestMission);
  missionRouter.post('/showXYZ', missionController.showMissionXYZ);

  // Manual mission execution: load creates Plan+Mission+Tasks and loads the root
  // tasks on their devices; command starts the loaded tasks and the mission.
  missionRouter.post('/load', missionController.loadMissionManual);
  missionRouter.post('/check', missionController.checkMission);
  missionRouter.post('/command', missionController.commandMissionManual);

  // Coordinate conversion endpoints
  missionRouter.post('/convert/geodetic-to-xyz', missionController.convertGeodeticToXYZ);
  missionRouter.post('/convert/xyz-to-geodetic', missionController.convertXYZToGeodetic);

  // Mission plan persistence endpoints
  missionRouter.get('/plans', missionController.getMissionPlans);
  missionRouter.post('/plans', missionController.createMissionPlan);
  missionRouter.get('/plans/:id', missionController.getMissionPlanById);
  missionRouter.get('/plans/show/:id', missionController.showMissionPlan);

  // Collision detection endpoints
  missionRouter.post('/validate', missionController.validateCollisions);
  missionRouter.post('/resolve', missionController.resolveCollisions);

  return missionRouter;
};
