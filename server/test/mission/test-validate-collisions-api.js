import { test, describe, before, after, afterEach, mock } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import { missionController } from '../../controllers/mission.js';
import { devicesController } from '../../controllers/devices.js';
import { setTerrainProvider } from '../../models/terrain/terrainProvider.js';

// POST /missions/validate returns the UAV-to-UAV conflicts as structured data, not only inside `report`:
// the planner_sandbox gate of gcs_eevee_assistant calls it with collision_objects: [] and builds its own report.

let server;
let base;
before(async () => {
  const app = express();
  app.use(express.json());
  app.post('/api/missions/validate', missionController.validateCollisions);
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}`;
});
after(() => server.close());
afterEach(() => mock.restoreAll());

const task = (task_id, device, wp, depends_on = []) => ({
  task_id,
  device,
  action: 'NAVIGATE',
  depends_on,
  params: { idle_vel: 5 },
  wp,
});
// two UAVs that cross over (0, 0, 10) at 10 s each; A stops there when `stay` is given
const legA = (stay) => [
  { type: 'takeoff', pos: [-50, 0, 10] },
  { type: 'inspection', pos: [50, 0, 10], ...(stay ? { action: { stay } } : {}) },
];
const legB = () => [
  { type: 'takeoff', pos: [0, -50, 10] },
  { type: 'inspection', pos: [0, 50, 10] },
];

const validate = (body) =>
  fetch(`${base}/api/missions/validate`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });

describe('POST /missions/validate › interRouteCollisions', () => {
  test('returns the conflicts between UAVs as an array, with empty collision_objects', async () => {
    mock.method(devicesController, 'getByName', async () => ({ name: 'x' }));
    const response = await validate({
      mission: { tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB())] },
      collision_objects: [],
    });
    assert.equal(response.status, 200);
    const body = await response.json();
    assert.equal(body.valid, false);
    assert.equal(body.totalCollisions, 0, 'no obstacle: only the separation between UAVs fails');
    assert.equal(body.interRouteCollisions.length, 1);
    const [c] = body.interRouteCollisions;
    assert.deepEqual([c.routeA.id, c.routeB.id], ['T1', 'T2']);
    assert.deepEqual([c.routeA.uav, c.routeB.uav], ['uav_1', 'uav_2']);
    assert.equal(c.routeA.segmentIndex, 0);
    assert.ok(Math.abs(c.timeA - 10) < 1e-6 && Math.abs(c.timeB - 10) < 1e-6);
    assert.equal(c.timeDiff, 0);
    assert.deepEqual(c.point, { x: 0, y: 0, z: 10 });
  });

  test('is an empty array (not missing) when there is no conflict', async () => {
    mock.method(devicesController, 'getByName', async () => ({ name: 'x' }));
    const response = await validate({
      mission: { tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB(), ['T1'])] },
      collision_objects: [],
    });
    const body = await response.json();
    assert.equal(body.valid, true);
    assert.deepEqual(body.interRouteCollisions, []);
  });

  test('a conflict with a stopped UAV carries hold: true and the waypoint index', async () => {
    mock.method(devicesController, 'getByName', async () => ({ name: 'x' }));
    const stopped = [
      { type: 'takeoff', pos: [-50, 0, 10] },
      { type: 'inspection', pos: [0, 0, 10], action: { stay: 30 } },
      { type: 'transit', pos: [50, 0, 10] },
    ];
    const passer = [
      { type: 'takeoff', pos: [0, -125, 10] },
      { type: 'transit', pos: [0, 125, 10] },
    ];
    const response = await validate({
      mission: { tasks: [task('T1', 'uav_1', stopped), task('T2', 'uav_2', passer)] },
      collision_objects: [],
    });
    const [c] = (await response.json()).interRouteCollisions;
    assert.equal(c.routeA.hold, true);
    assert.equal(c.routeA.segmentIndex, 1);
    assert.equal(c.routeB.hold, undefined);
  });

  test('a legacy route[] mission returns them too', async () => {
    mock.method(devicesController, 'getByName', async () => ({ name: 'x' }));
    const route = (id, uav, wp) => ({ id, name: `r${id}`, uav, attributes: { idle_vel: 5 }, wp });
    const response = await validate({
      mission: { route: [route(1, 'uav_1', legA()), route(2, 'uav_2', legB())] },
      collision_objects: [],
    });
    const body = await response.json();
    assert.equal(body.interRouteCollisions.length, 1);
    assert.equal(body.interRouteCollisions[0].routeA.id, 1);
  });

  test('an invalid task graph is a 400 with its errors', async () => {
    mock.method(devicesController, 'getByName', async () => ({ name: 'x' }));
    const response = await validate({
      mission: { tasks: [task('T1', 'uav_1', legA(), ['T9'])] },
      collision_objects: [],
    });
    assert.equal(response.status, 400);
    const body = await response.json();
    assert.ok(body.errors.some((e) => e.includes("unknown task 'T9'")), JSON.stringify(body));
  });
});

// The terrain clearance, the same rule the load applies (needs global_origin to place the XYZ on the map)
describe('POST /missions/validate › terrain', () => {
  const ORIGIN = { lat: 37.4, lng: -6.0, alt: 0 };
  // a ridge: the ground is flat at 100 m, except 140 m north of the takeoff point
  const ground = (height) => ({
    name: 'fake',
    async elevations(points) {
      return { elevations: points.map(() => height), reason: null };
    },
  });
  const flight = (z) => [
    { type: 'takeoff', pos: [0, 0, z] },
    { type: 'inspection', pos: [0, 200, z] },
  ];
  const aerialDevice = async () => ({ name: 'uav_1', deviceModel: 'generic_multirotor' });

  afterEach(() => setTerrainProvider(null));

  test('a flight under the minimum clearance makes the mission invalid, with the problem structured', async () => {
    mock.method(devicesController, 'getByName', aerialDevice);
    // relative heights: the takeoff ground is added (100) to a 2 m flight, the ground ahead is 130 m
    let calls = 0;
    setTerrainProvider({
      name: 'fake',
      async elevations(points) {
        calls += 1;
        return { elevations: points.map((p, i) => (i === 0 ? 100 : 130)), reason: null };
      },
    });
    const response = await validate({
      mission: { global_origin: ORIGIN, tasks: [task('T1', 'uav_1', flight(2))] },
      collision_objects: [],
    });
    const body = await response.json();
    assert.equal(calls, 1);
    assert.equal(body.valid, false);
    assert.equal(body.terrain.checked, true);
    const errors = body.terrain.problems.filter((p) => p.level === 'error');
    assert.ok(errors.length > 0, JSON.stringify(body.terrain));
    assert.equal(errors[0].field, 'terrain');
    assert.match(body.report, /\[TERRAIN\]/);
  });

  test('a flight with room over the ground stays valid', async () => {
    mock.method(devicesController, 'getByName', aerialDevice);
    setTerrainProvider(ground(100));
    const response = await validate({
      mission: { global_origin: ORIGIN, tasks: [task('T1', 'uav_1', flight(30))] },
      collision_objects: [],
    });
    const body = await response.json();
    assert.equal(body.valid, true);
    assert.deepEqual(body.terrain, { checked: true, problems: [] });
  });

  test('without global_origin the terrain is NOT checked, said as a warning, and the mission is not refused for it', async () => {
    mock.method(devicesController, 'getByName', aerialDevice);
    const response = await validate({
      mission: { tasks: [task('T1', 'uav_1', flight(2))] },
      collision_objects: [],
    });
    const body = await response.json();
    assert.equal(body.valid, true);
    assert.equal(body.terrain.checked, false);
    assert.match(body.terrain.problems[0].message, /terrain was NOT checked/);
  });

  test('a provider with no data is a warning, never a pass', async () => {
    mock.method(devicesController, 'getByName', aerialDevice);
    setTerrainProvider({
      name: 'fake',
      async elevations(points) {
        return { elevations: points.map(() => null), reason: 'no internet' };
      },
    });
    const response = await validate({
      mission: { global_origin: ORIGIN, tasks: [task('T1', 'uav_1', flight(2))] },
      collision_objects: [],
    });
    const body = await response.json();
    assert.equal(body.valid, true);
    assert.equal(body.terrain.checked, false);
    assert.match(body.terrain.problems[0].message, /no internet/);
  });
});
