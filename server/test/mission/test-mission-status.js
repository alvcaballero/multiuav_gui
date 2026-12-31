import { test, describe, before } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import sequelize from '../../common/sequelize.js';
import { createMissionRouter } from '../../routes/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { positionsModel } from '../../models/positions/positions.js';
import { eventsModel } from '../../models/events.js';
import { commandsModel } from '../../models/commands/commands.js';
import { CommandType as C } from '../../config/commandTypes.js';
import { MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

commandsModel.getCommandTypes = async () => [{ type: C.HOLD }, { type: C.RETURN_HOME }];

let base;
let mission;
let silent;
let heard;

before(async () => {
  await new Promise((r) => setTimeout(r, 150)); // mission.js fails "interrupted" missions on import
  const app = express();
  app.use(express.json());
  app.use('/missions', createMissionRouter());
  const server = app.listen(0);
  server.unref();
  base = `http://127.0.0.1:${server.address().port}/missions`;

  const device = (name) => sequelize.models.Device.create({ name, category: 'px4_ros2', camera: [] });
  heard = (await device('st_heard')).id;
  silent = (await device('st_silent')).id;
  const wp = [
    { type: 'takeoff', pos: [37, -6, 20] },
    { type: 'inspection', pos: [37.001, -6, 20], target_id: 'a' },
  ];
  const plan = await missionPlanModel.create({
    tasks: [
      { task_id: 'T1', device: 'st_heard', depends_on: [], params: {}, wp },
      { task_id: 'T2', device: 'st_silent', depends_on: [], params: {}, wp },
    ],
  });
  mission = await missionModel.createMission({ name: 'st', planId: plan.id, status: M.RUNNING });
  for (const [taskKey, deviceId] of [
    ['T1', heard],
    ['T2', silent],
  ]) {
    await missionModel.createTask({
      missionId: mission.id,
      deviceId,
      taskKey,
      dependsOn: [],
      status: T.RUNNING,
      currentWp: 1,
      totalWp: 2,
    });
  }
  await positionsModel.updatePosition({
    deviceId: heard,
    latitude: 37,
    longitude: -6,
    armState: 'ARMED',
    batteryLevel: 80,
    obstacle_info: { front: 12 },
  });
});

const post = (path, body) =>
  fetch(`${base}${path}`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body ?? {}),
  });

describe('GET /missions/:id/status', () => {
  test('gives data with its age, and null where there is none', async () => {
    const status = await (await fetch(`${base}/${mission.id}/status`)).json();
    const [a, b] = [heard, silent].map((id) => status.devices.find((d) => d.deviceId === id));

    assert.equal(a.battery.percent, 80);
    assert.ok(a.battery.ageMs >= 0 && a.telemetryAgeMs >= 0);
    assert.equal(a.stale, false);
    assert.equal(a.distanceToNextWpM, 111);
    assert.equal(a.obstaclesM.front, 12);
    assert.equal(a.obstaclesM.back, null);
    assert.equal(a.flightMode, null);
    assert.deepEqual(a.supports, { pause: true, resume: false, abort: 'return_home' });

    assert.deepEqual(b.battery, { percent: null, ageMs: null });
    assert.equal(b.telemetryAgeMs, null);
    assert.equal(b.stale, true);
    assert.equal(b.failsafe, null);
    assert.equal(b.distanceToNextWpM, null);
    assert.ok(Object.values(b.obstaclesM).every((v) => v === null));

    assert.equal(status.tasks[0].wp, '1/2');
    assert.equal(status.coverage.waypoints.pending, 2);
    assert.equal(status.coverage.targets.pending, 1);
    assert.deepEqual(status.openIncidents, []);
  });

  test('an unknown mission is a 404', async () => {
    assert.equal((await fetch(`${base}/99999/status`)).status, 404);
  });
});

describe('records to compare the monitor with the operator', () => {
  test('a recommendation is an Event of the mission', async () => {
    const body = { severity: 'warning', recommendedAction: 'pause_task', deviceId: heard, reason: 'link lost' };
    assert.equal((await post(`/${mission.id}/assessments`, body)).status, 200);
    const [event] = await eventsModel.get({ missionId: mission.id, type: 'agent_assessment' });
    assert.equal(event.attributes.recommendedAction, 'pause_task');
    assert.equal(event.attributes.reason, 'link lost');

    assert.equal((await post(`/${mission.id}/assessments`, { ...body, recommendedAction: 'kill' })).status, 400);
    assert.equal((await post('/99999/assessments', body)).status, 404);
  });

  test('an order is recorded with who asked and its outcome, also when refused', async () => {
    const res = await post(`/${mission.id}/resume`, { requestedBy: 'agent' });
    assert.equal(res.status, 409);
    const [event] = await eventsModel.get({ missionId: mission.id, type: 'mission_order' });
    assert.equal(event.attributes.order, 'resume_mission');
    assert.equal(event.attributes.requestedBy, 'agent');
    assert.match(event.attributes.outcome, /refused: .*not paused/);
  });
});
