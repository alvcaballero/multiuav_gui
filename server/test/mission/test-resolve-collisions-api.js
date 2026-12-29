import { test, describe, before, after, afterEach, mock } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import { missionController } from '../../controllers/mission.js';
import { devicesController } from '../../controllers/devices.js';

// POST /missions/resolve only detours OVER an obstacle for the devices that fly (vehicle type of their model).

let server;
let base;
before(async () => {
  const app = express();
  app.use(express.json());
  app.post('/api/missions/resolve', missionController.resolveCollisions);
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}`;
});
after(() => server.close());
afterEach(() => mock.restoreAll());

// a low obstacle dead ahead: the shortest way for a UAV is over it
const obstacle = {
  obstacle_name: 'shed',
  geometry_type: 'circle',
  position: { x: 50, y: 0, z: 0 },
  dimensions: { radius: 5 },
  height: 15,
};
const wp = () => [
  { type: 'takeoff', pos: [0, 0, 10] },
  { type: 'inspection', pos: [100, 0, 10] },
];

async function resolve(mission, deviceModel) {
  mock.method(devicesController, 'getByName', async (name) => (deviceModel ? { name, deviceModel } : null));
  const response = await fetch(`${base}/api/missions/resolve`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ mission, collision_objects: [obstacle] }),
  });
  assert.equal(response.status, 200);
  const body = await response.json();
  assert.equal(body.detoursApplied, 1, JSON.stringify(body.report));
  return body.mission;
}

const tasks = () => ({ tasks: [{ task_id: 'T1', device: 'v_1', depends_on: [], wp: wp() }] });
const assertArrayPos = (points) => {
  for (const p of points) {
    assert.ok(Array.isArray(p.pos) && p.pos.length === 3, `expected [x, y, z], got ${JSON.stringify(p.pos)}`);
  }
};
const climbs = (points) => points.some((p) => p.pos[2] > 10);
const leavesTheLine = (points) => points.some((p) => p.pos[1] !== 0);

describe('POST /missions/resolve › detour by vehicle type', () => {
  test('a multirotor goes over the obstacle', async () => {
    const mission = await resolve(tasks(), 'generic_multirotor');
    assertArrayPos(mission.tasks[0].wp);
    assert.ok(climbs(mission.tasks[0].wp), JSON.stringify(mission.tasks[0].wp));
  });

  for (const model of ['generic_usv', 'generic_ugv', null]) {
    test(`${model ?? 'an unknown device'} goes around it, never over`, async () => {
      const mission = await resolve(tasks(), model);
      assertArrayPos(mission.tasks[0].wp);
      assert.equal(climbs(mission.tasks[0].wp), false, JSON.stringify(mission.tasks[0].wp));
      assert.ok(leavesTheLine(mission.tasks[0].wp));
    });
  }

  test('a legacy route[] is judged by its uav', async () => {
    const mission = await resolve({ route: [{ id: 1, uav: 'v_1', wp: wp() }] }, 'generic_usv');
    assertArrayPos(mission.route[0].wp);
    assert.equal(climbs(mission.route[0].wp), false, JSON.stringify(mission.route[0].wp));
  });
});
