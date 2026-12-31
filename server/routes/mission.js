import { Router } from 'express';

import { missionController } from '../controllers/mission.js';
export const createMissionRouter = () => {
  const missionRouter = Router();

  missionRouter.get('/', missionController.getMission);
  missionRouter.get('/tasks', missionController.getTasks);
  // A task held before takeoff after a battery wait. Operator only: there is no MCP tool for these.
  missionRouter.post('/tasks/:id/takeoff', missionController.takeoffTask);
  missionRouter.post('/tasks/:id/pause-countdown', missionController.pauseTaskCountdown);
  missionRouter.post('/tasks/:id/cancel', missionController.cancelTask);
  // A device in flight, one or all of a mission. A mission not commanded yet is cancelled instead (/:id/cancel).
  missionRouter.post('/tasks/:id/pause', missionController.pauseTask);
  missionRouter.post('/tasks/:id/resume', missionController.resumeTask);
  missionRouter.post('/tasks/:id/abort', missionController.abortTask);
  missionRouter.get('/tasks/:id/obstacle-context', missionController.getObstacleContext);
  missionRouter.post('/tasks/:id/obstacle-manoeuvre', missionController.obstacleManoeuvre);
  missionRouter.post('/:id/pause', missionController.pauseMission);
  missionRouter.post('/:id/resume', missionController.resumeMission);
  missionRouter.post('/:id/abort', missionController.abortMission);
  // A failed task: the question its `on_failure` left, and its relief (proposal first, then launch). The operator, or an
  // agent through the MCP tools: answering and launching need the operator's approval there.
  missionRouter.get('/decisions', missionController.getDecisions);
  missionRouter.get('/decisions/:id', missionController.getDecision);
  missionRouter.post('/decisions/:id', missionController.answerDecision);
  missionRouter.post('/tasks/:id/relief/proposal', missionController.proposeRelief);
  missionRouter.post('/tasks/:id/relief/launch', missionController.launchRelief);
  // What was asked, with the reason of the ones that got no mission.
  missionRouter.get('/requests', missionController.getMissionRequests);
  missionRouter.get('/requests/:id', missionController.getMissionRequestById);
  missionRouter.post('/requests', missionController.requestMission);
  // The same request, planned and returned: no mission, nothing sent to a device.
  missionRouter.post('/preview', missionController.previewMission);
  // Deprecated alias: the external ExtApp still posts here. Remove once it uses /requests.
  missionRouter.post('/sendTask', missionController.requestMission);
  // Draw a plan in the editor of every client: nothing is stored, loaded or flown.
  missionRouter.post('/show', missionController.showMission);
  missionRouter.post('/showXYZ', missionController.showMissionXYZ);

  // Manual mission execution: load creates Mission+Tasks of a stored plan and loads the root tasks on their devices;
  // command starts the loaded tasks and the mission. Until then it can be cancelled, and expires unless extended.
  missionRouter.post('/plans/:id/load', missionController.loadMissionPlan);
  missionRouter.post('/check', missionController.checkMission);
  missionRouter.post('/:id/command', missionController.commandMission);
  missionRouter.post('/:id/cancel', missionController.cancelMission);
  missionRouter.post('/:id/extend', missionController.extendMission);

  // IT TAKES OFF NOW, or with `scheduledAt` it is put in the schedule. Schedules also hold the requests' plans that
  // wait for a person's approval.
  missionRouter.post('/plans/:id/launch', missionController.launchMissionPlan);
  missionRouter.get('/schedules', missionController.getSchedules);
  missionRouter.get('/schedules/:id', missionController.getScheduleById);
  missionRouter.patch('/schedules/:id', missionController.patchSchedule);
  missionRouter.post('/schedules/:id/confirm', missionController.confirmSchedule);
  missionRouter.post('/schedules/:id/cancel', missionController.cancelSchedule);
  missionRouter.post('/schedules/:id/replan', missionController.replanSchedule);
  missionRouter.post('/schedules/:id/extend', missionController.extendSchedule);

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

  // Last: `/:id` must not take the place of the fixed paths above.
  missionRouter.get('/:id/coverage', missionController.getMissionCoverage);
  // For an agent: the whole mission in one short answer, and what it recommends.
  missionRouter.get('/:id/status', missionController.getMissionStatus);
  missionRouter.post('/:id/assessments', missionController.addAssessment);

  return missionRouter;
};
