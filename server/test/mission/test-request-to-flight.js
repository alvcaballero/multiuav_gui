import { test, describe, before, after, mock } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import sequelize from '../../common/sequelize.js';
import { createMissionRouter } from '../../routes/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { plannersRegistry } from '../../models/planners/plannersRegistry.js';
import { BUILTIN_MANIFEST } from '../../models/planners/builtin/nearestNeighbor.js';
import { taskDispatcher } from '../../models/mission/taskDispatcher.js';
import { commandsController } from '../../controllers/commands.js';
import { devicesController } from '../../controllers/devices.js';
import { ExtAppController } from '../../controllers/ExtApp.js';
import { positionsModel } from '../../models/positions/positions.js';
import { setTerrainProvider } from '../../models/terrain/terrainProvider.js';
import { CommandType } from '../../config/commandTypes.js';
import { DEVICE_STATUS, MISSION_STATUS, REQUEST_STATUS } from '../../config/status.js';

// The whole road over HTTP with the REAL state machine: request → planner → plan → mission → the task on the device.
// Only the planner's answer and the link to the vehicle are fake.

const until = async (fn, ms = 5000) => {
  const end = Date.now() + ms;
  while (Date.now() < end) {
    const value = await fn();
    if (value) return value;
    await new Promise((r) => setTimeout(r, 20));
  }
  return null;
};

const wp = [
  { type: 'takeoff', pos: [37.4, -6, 10] },
  { type: 'waypoint', pos: [37.401, -6, 10] },
];
let server;
let base;
let loads;
let answer; // what the planner says to its poll
before(async () => {
  taskDispatcher.init();
  const row = await sequelize.models.Device.create({
    name: 'uav_e2e',
    category: 'px4_ros2',
    deviceModel: 'x500',
    camera: [],
  });
  // The plan takes off on its own only when everything could be checked: known ground, and the device at its start.
  setTerrainProvider({
    name: 'flat',
    elevations: async (points) => ({ elevations: points.map(() => 0), reason: null }),
  });
  mock.method(positionsModel, 'getByDeviceId', () => ({ latitude: 37.4, longitude: -6, attributes: {} }));
  mock.method(devicesController, 'getAllDevices', async () => [
    { ...row.get({ plain: true }), attributes: {}, status: DEVICE_STATUS.ONLINE },
  ]);
  for (const k of ['missionReqStart', 'missionReqResult', 'missionReqMedia']) mock.method(ExtAppController, k, async () => {});
  loads = [];
  mock.method(commandsController, 'sendCommandDevice', async (command) => {
    if (command.type === CommandType.LOAD_MISSION) loads.push(command);
    return { state: 'success', msg: 'stub' };
  });
  plannersRegistry.readConfig = () => ({
    planners: [
      { id: 'fake', url: 'http://fake.test', protocol: 'smart-flies', default: true, timeoutS: 60, manifest: BUILTIN_MANIFEST },
    ],
  });
  plannersRegistry.createAdapter = () => ({
    check: async () => ({ ok: true }),
    submit: async () => ({ warnings: [] }),
    poll: async () => answer,
  });
  await plannersRegistry.init();
  plannersRegistry.stop();

  const app = express();
  app.use(express.json());
  app.use('/api/missions', createMissionRouter());
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}/api/missions`;
});
after(() => {
  server.close();
  mock.restoreAll();
  // The state machine of the flight that was started is still waiting for telemetry.
  setImmediate(() => process.exit());
});

const ask = (id) =>
  fetch(`${base}/requests`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      id,
      name: 'e2e',
      objetivo: 4,
      locations: [{ name: 'g', items: [{ latitude: 37.4, longitude: -6 }] }],
      assignments: [{ device: { id: 1 }, base: { id: 1, latitude: 37.4, longitude: -6 } }],
    }),
  });
const stored = async (externalId) =>
  (await (await fetch(`${base}/requests`)).json()).find((request) => request.externalId === externalId);

describe('a mission request, from HTTP to the device', () => {
  test('a planner that fails leaves the request with its reason and no mission', async () => {
    answer = { status: 'failed', error: 'infeasibility' };
    assert.equal((await ask(900)).status, 200);
    const request = await until(async () => {
      const row = await stored(900);
      return row?.status === REQUEST_STATUS.ERROR && row;
    });
    assert.match(request.errorMessage, /infeasibility/);
    assert.equal(request.planner, 'fake');
    assert.equal(await sequelize.models.Mission.count(), 0);
    assert.equal((await fetch(`${base}/requests/999999`)).status, 404);
  });

  test('a plan becomes a mission, and the device is loaded with the task of the stored plan', async () => {
    answer = { status: 'done', plan: { tasks: [{ task_id: 'T1', device: 'uav_e2e', depends_on: [], params: {}, wp }] } };
    assert.equal((await ask(901)).status, 200);
    const load = await until(() => loads[0]);
    assert.ok(load, 'the task reached the device');
    assert.deepEqual(load.attributes.tasks.map((t) => [t.task_id, t.wp.length]), [['T1', 2]]);

    const request = await (await fetch(`${base}/requests/${(await stored(901)).id}`)).json();
    assert.equal(request.status, REQUEST_STATUS.PLANNED);
    assert.equal(request.objective, '4');
    assert.equal(request.devices[0].id, 'uav_e2e');
    const [plan] = await missionPlanModel.getAll();
    assert.equal(plan.requestId, request.id);
    const mission = await sequelize.models.Mission.findOne({ where: { planId: plan.id } });
    assert.equal(mission.status, MISSION_STATUS.RUNNING);

    assert.equal((await ask(901)).status, 200);
    assert.equal(await sequelize.models.Mission.count(), 1, 'sent again while it flies: ignored');
  });
});
