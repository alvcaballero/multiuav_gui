import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { validateMissionCollission, findInterRouteCollisions } from '../models/collision/index.js';
import { TaskGraphError } from '../models/mission/taskGraph.js';

// Two UAVs whose legs cross over (0, 0, 10). At 5 m/s each one covers the 50 m to the crossing in 10 s.
const SPEED = 5;
const legA = (action) => [
  { type: 'takeoff', pos: [-50, 0, 10], ...(action ? { action } : {}) },
  { type: 'inspection', pos: [50, 0, 10] },
];
const legB = () => [
  { type: 'takeoff', pos: [0, -50, 10] },
  { type: 'inspection', pos: [0, 50, 10] },
];
const task = (task_id, device, wp, depends_on = []) => ({
  task_id,
  device,
  action: 'NAVIGATE',
  depends_on,
  params: { idle_vel: SPEED },
  wp,
});
const route = (id, uav, wp) => ({ id, name: `r${id}`, uav, attributes: { idle_vel: SPEED }, wp });

describe('4D UAV-UAV collision check over tasks[]', () => {
  test('simultaneous crossing in tasks[] is a conflict', () => {
    const mission = { tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB())] };
    const result = validateMissionCollission(mission, []);
    assert.equal(result.valid, false);
    assert.equal(result.interRouteCollisions.length, 1);
    const [c] = result.interRouteCollisions;
    assert.deepEqual([c.routeA.uav, c.routeB.uav], ['uav_1', 'uav_2']);
    assert.deepEqual([c.routeA.id, c.routeB.id], ['T1', 'T2']);
    assert.ok(Math.abs(c.timeA - 10) < 1e-6 && Math.abs(c.timeB - 10) < 1e-6);
  });

  test('the same crossing with T2 depends_on T1 is no conflict', () => {
    const mission = { tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB(), ['T1'])] };
    const result = validateMissionCollission(mission, []);
    assert.equal(result.valid, true);
    assert.equal(result.interRouteCollisions.length, 0);
  });

  test('a task starts when the LATEST of its dependencies ends', () => {
    // T3 depends on T1 (20 s) and T2 (20 s); T2 itself starts at 20 s -> T3 starts at 40 s.
    const t1 = task('T1', 'uav_1', legA());
    const t2 = task('T2', 'uav_2', legB(), ['T1']);
    const t3 = task('T3', 'uav_3', legA(), ['T1', 'T2']);
    const conflicts = findInterRouteCollisions([t1, t2, t3]);
    // T3 crosses T2's path at t=50 (40 + 10) and T2 is there at t=30: 20 s apart, no conflict.
    assert.equal(conflicts.length, 0);
  });

  test('legacy route[] still detects the crossing', () => {
    const mission = { route: [route(1, 'uav_1', legA()), route(2, 'uav_2', legB())] };
    const result = validateMissionCollission(mission, []);
    assert.equal(result.valid, false);
    assert.equal(result.interRouteCollisions.length, 1);
    assert.equal(result.interRouteCollisions[0].routeA.id, 1);
    assert.equal(result.interRouteCollisions[0].routeA.uav, 'uav_1');
  });

  test('tasks[] and route[] of the same flight give the same conflict', () => {
    const fromTasks = validateMissionCollission({ tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB())] }, []);
    const fromRoutes = validateMissionCollission({ route: [route(1, 'uav_1', legA()), route(2, 'uav_2', legB())] }, []);
    assert.equal(fromTasks.interRouteCollisions[0].timeDiff, fromRoutes.interRouteCollisions[0].timeDiff);
  });

  test('time stopped at a waypoint moves the times', () => {
    // 3 s for the photo (INSPECTION_DWELL) on UAV 1's first waypoint
    const photo = [task('T1', 'uav_1', legA({ photo: true })), task('T2', 'uav_2', legB())];
    const [withPhoto] = findInterRouteCollisions(photo);
    assert.ok(Math.abs(withPhoto.timeA - 13) < 1e-6, `timeA ${withPhoto.timeA}`);
    assert.ok(Math.abs(withPhoto.timeB - 10) < 1e-6);

    // gimbal 0 is a real angle, still counts
    const [withGimbal] = findInterRouteCollisions([task('T1', 'uav_1', legA({ gimbal: 0 })), task('T2', 'uav_2', legB())]);
    assert.ok(Math.abs(withGimbal.timeA - 13) < 1e-6);

    // explicit stay + photo add up: 20 + 3
    // (23 s apart: widen the window so the pair is still reported and its times can be read)
    const [withBoth] = findInterRouteCollisions([task('T1', 'uav_1', legA({ stay: 20, photo: true })), task('T2', 'uav_2', legB())], {
      timeWindow: 100,
    });
    assert.ok(Math.abs(withBoth.timeA - 33) < 1e-6);
  });

  test('a long enough stop takes the conflict away', () => {
    const mission = { tasks: [task('T1', 'uav_1', legA({ stay: 30 })), task('T2', 'uav_2', legB())] };
    assert.equal(validateMissionCollission(mission, []).valid, true);
  });

  test('dwell also delays the tasks that depend on the stopped one', () => {
    // T1 crosses at 30 + 10 = 40 s and ends at 30 + 20 = 50 s; T2 starts then and crosses at 60 s.
    const t1 = task('T1', 'uav_1', legA({ stay: 30 }));
    const t2 = task('T2', 'uav_2', legB(), ['T1']);
    assert.equal(findInterRouteCollisions([t1, t2]).length, 0);
    const [c] = findInterRouteCollisions([t1, t2], { timeWindow: 100 });
    assert.ok(Math.abs(c.timeA - 40) < 1e-6, `timeA ${c.timeA}`);
    assert.ok(Math.abs(c.timeB - 60) < 1e-6, `timeB ${c.timeB}`);
  });

  test('an invalid graph is a TaskGraphError, not a silent pass', () => {
    const mission = { tasks: [task('T1', 'uav_1', legA(), ['T9'])] };
    assert.throws(() => validateMissionCollission(mission, []), TaskGraphError);
  });

  test('a dependency chain delays every descendant, not only the direct child', () => {
    // T1 (legA) ends at 20 s, T2 (legB) starts at 20 and ends at 40, T3 starts at 40 (depends only on T2).
    // T3 flies the diagonal (-50,-50)->(50,50): it reaches the centre after 70.7 / 5 = 14.14 s of its own flight.
    const diagonal = [
      { type: 'takeoff', pos: [-50, -50, 10] },
      { type: 'inspection', pos: [50, 50, 10] },
    ];
    const tasks = [
      task('T1', 'uav_1', legA()),
      task('T2', 'uav_2', legB(), ['T1']),
      task('T3', 'uav_3', diagonal, ['T2']),
    ];
    const conflicts = findInterRouteCollisions(tasks, { timeWindow: 100 });
    const t1t3 = conflicts.find((c) => c.routeA.id === 'T1' && c.routeB.id === 'T3');
    const t2t3 = conflicts.find((c) => c.routeA.id === 'T2' && c.routeB.id === 'T3');
    assert.ok(Math.abs(t1t3.timeB - (40 + 14.142135)) < 1e-3, `T3 vs T1 timeB ${t1t3.timeB}`);
    assert.ok(Math.abs(t2t3.timeA - 30) < 1e-6, `T2 crosses at 30, got ${t2t3.timeA}`);
    // and at the default window the three of them, sequential, never conflict
    assert.equal(findInterRouteCollisions(tasks).length, 0);
  });

  test('a branch without dependencies stays concurrent with the chain', () => {
    // T3 has no depends_on: it flies from t=0 and meets T1 (both cross at ~10-14 s) -> conflict
    const diagonal = [
      { type: 'takeoff', pos: [-50, -50, 10] },
      { type: 'inspection', pos: [50, 50, 10] },
    ];
    const tasks = [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB(), ['T1']), task('T3', 'uav_3', diagonal)];
    const conflicts = findInterRouteCollisions(tasks);
    assert.ok(conflicts.some((c) => c.routeA.id === 'T1' && c.routeB.id === 'T3'));
    assert.ok(!conflicts.some((c) => c.routeA.id === 'T1' && c.routeB.id === 'T2'));
  });

  test('array order does not matter: the graph does', () => {
    const forward = [task('T1', 'uav_1', legA()), task('T2', 'uav_2', legB(), ['T1'])];
    const reversed = [task('T2', 'uav_2', legB(), ['T1']), task('T1', 'uav_1', legA())];
    assert.equal(validateMissionCollission({ tasks: reversed }, []).valid, true);
    assert.equal(validateMissionCollission({ tasks: forward }, []).valid, true);
  });

  test('two tasks of the SAME device in sequence are never a conflict with each other', () => {
    const mission = { tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_1', legB(), ['T1'])] };
    assert.equal(validateMissionCollission(mission, []).valid, true);
  });

  test('tasks[] are also checked against obstacles', () => {
    // A cylinder on the crossing point: T1 flies through it at z=10, T2 flies at z=60, above its 40 m height
    const tower = {
      obstacle_id: 'tower_1',
      obstacle_name: 'Tower 1',
      geometry_type: 'circle',
      position: { x: 0, y: 0, z: 0 },
      dimensions: { radius: 5 },
      safety_margin: 2,
      height: 40,
      yaw: 0,
    };
    const high = [
      { type: 'takeoff', pos: [0, -50, 60] },
      { type: 'inspection', pos: [0, 50, 60] },
    ];
    const mission = {
      tasks: [task('T1', 'uav_1', legA()), task('T2', 'uav_2', high, ['T1'])],
    };
    const result = validateMissionCollission(mission, [tower]);
    assert.equal(result.valid, false);
    assert.equal(result.interRouteCollisions.length, 0); // sequential: only the obstacle fails
    assert.equal(result.routes.length, 2);
    const [r1, r2] = result.routes;
    assert.equal(r1.routeId, 'T1');
    assert.equal(r1.valid, false);
    assert.ok(r1.collisions.length > 0);
    assert.equal(r1.collisions[0].obstacleName, 'Tower 1');
    assert.equal(r2.routeId, 'T2');
    assert.equal(r2.valid, true);
  });
});
