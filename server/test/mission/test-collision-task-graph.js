import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { validateMissionCollission, findInterRouteCollisions } from '../../models/collision/index.js';
import { TaskGraphError } from '../../models/mission/taskGraph.js';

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
const task = (task_id, device, wp, depends_on = [], params = {}) => ({
  task_id,
  device,
  action: 'NAVIGATE',
  depends_on,
  params: { idle_vel: SPEED, ...params },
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

  describe('time stopped at a waypoint follows mode_trace', () => {
    const timeAOf = (a, b, options) => findInterRouteCollisions([a, b], options)[0]?.timeA;
    const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-6, `got ${actual}, expected ${expected}`);

    for (const mode_trace of [1, 2]) {
      test(`mode_trace ${mode_trace}: INSPECTION_DWELL (3 s) at the waypoints, takeoff included`, () => {
        const [c] = findInterRouteCollisions([task('T1', 'uav_1', legA(), [], { mode_trace }), task('T2', 'uav_2', legB())]);
        near(c.timeA, 13); // 3 s at the takeoff waypoint, then 10 s of flight to the crossing
        near(c.timeB, 10); // the other task (no mode_trace) does not stop
      });
    }

    test('mode_trace 1 delays the dependents by the dwell of EVERY waypoint', () => {
      // T1 has 2 waypoints: it ends at 3 + 20 + 3 = 26 s, so T2 crosses at 26 + 10 = 36 s
      const t1 = task('T1', 'uav_1', legA(), [], { mode_trace: 1 });
      const [c] = findInterRouteCollisions([t1, task('T2', 'uav_2', legB(), ['T1'])], { timeWindow: 100 });
      near(c.timeB, 36);
    });

    for (const mode_trace of [0, 3, undefined]) {
      test(`mode_trace ${mode_trace}: no dwell, not even with a photo, a gimbal or wp.gimbal`, () => {
        const wps = [
          { type: 'takeoff', pos: [-50, 0, 10], gimbal: -45, action: { photo: true, gimbal: 0 } },
          { type: 'inspection', pos: [50, 0, 10], gimbal: -45 },
        ];
        near(timeAOf(task('T1', 'uav_1', wps, [], { mode_trace }), task('T2', 'uav_2', legB())), 10);
      });
    }

    test('action.stay always adds up, with or without a stop mode', () => {
      // widen the window: the pair is far apart in time and its times must still be readable
      const opts = { timeWindow: 100 };
      near(timeAOf(task('T1', 'uav_1', legA({ stay: 20 }), [], { mode_trace: 0 }), task('T2', 'uav_2', legB()), opts), 30);
      near(timeAOf(task('T1', 'uav_1', legA({ stay: 20 }), [], { mode_trace: 1 }), task('T2', 'uav_2', legB()), opts), 33);
    });

    test('legacy route[] attributes.mode_trace is read too', () => {
      const r1 = { ...route(1, 'uav_1', legA()), attributes: { idle_vel: SPEED, mode_trace: 2 } };
      const [c] = findInterRouteCollisions([r1, route(2, 'uav_2', legB())]);
      near(c.timeA, 13);
    });
  });

  describe('a UAV stopped at a crossing (the whole interval counts, not only arriving/leaving)', () => {
    // A reaches (0,0,10) at 10 s, stays `stay` s and leaves; B flies the (0,-x)->(0,x) line and passes (0,0) at x/5 s.
    const stoppedA = (stay) => [
      { type: 'takeoff', pos: [-50, 0, 10] },
      { type: 'inspection', pos: [0, 0, 10], action: { stay } },
      { type: 'transit', pos: [50, 0, 10] },
    ];
    const passerB = (crossAt) => [
      { type: 'takeoff', pos: [0, -SPEED * crossAt, 10] },
      { type: 'transit', pos: [0, SPEED * crossAt, 10] },
    ];

    test('B crosses while A is stopped there (A: 10-40 s, B: 25 s) -> one conflict', () => {
      const conflicts = findInterRouteCollisions([task('T1', 'uav_1', stoppedA(30)), task('T2', 'uav_2', passerB(25))]);
      assert.equal(conflicts.length, 1);
      const [c] = conflicts;
      assert.equal(c.routeA.hold, true);
      assert.equal(c.routeA.segmentIndex, 1); // the waypoint where it is stopped
      assert.equal(c.routeB.hold, undefined);
      assert.equal(c.timeDiff, 0); // B is inside A's interval
      assert.ok(Math.abs(c.timeB - 25) < 1e-6);
      assert.deepEqual(c.point, { x: 0, y: 0, z: 10 });
    });

    test('same flight, A does not stop: arriving at 10 and passing at 25 are 15 s apart -> no conflict', () => {
      const conflicts = findInterRouteCollisions([task('T1', 'uav_1', stoppedA(0)), task('T2', 'uav_2', passerB(25))]);
      assert.equal(conflicts.length, 0);
    });

    test('B passes just after A leaves (A: 10-40 s) inside the window, and out of it', () => {
      const after = (t) => findInterRouteCollisions([task('T1', 'uav_1', stoppedA(30)), task('T2', 'uav_2', passerB(t))]);
      const [near] = after(45); // 5 s after A left
      assert.ok(Math.abs(near.timeDiff - 5) < 1e-6, `timeDiff ${near.timeDiff}`);
      assert.equal(after(60).length, 0); // 20 s after
    });

    test('works when the stopped UAV is the second task (T2) too', () => {
      const [c] = findInterRouteCollisions([task('T1', 'uav_1', passerB(25)), task('T2', 'uav_2', stoppedA(30))]);
      assert.equal(c.routeB.hold, true);
      assert.equal(c.routeA.hold, undefined);
      assert.equal(c.timeDiff, 0);
    });

    test('both stopped at the same place at overlapping times -> one conflict, not several', () => {
      // B arrives 3 m away from A's stop at 25 s and stays 5 s: its intervals overlap A's 10-40 s
      const stoppedB = [
        { type: 'takeoff', pos: [3, -125, 10] },
        { type: 'inspection', pos: [3, 0, 10], action: { stay: 5 } },
        { type: 'transit', pos: [3, 50, 10] },
      ];
      const conflicts = findInterRouteCollisions([task('T1', 'uav_1', stoppedA(30)), task('T2', 'uav_2', stoppedB)]);
      assert.equal(conflicts.length, 1);
      assert.equal(conflicts[0].timeDiff, 0);
    });

    test('two stops far apart in space never conflict, however much they overlap in time', () => {
      const far = [
        { type: 'takeoff', pos: [0, 500, 10] },
        { type: 'inspection', pos: [0, 600, 10], action: { stay: 60 } },
      ];
      assert.equal(findInterRouteCollisions([task('T1', 'uav_1', stoppedA(30)), task('T2', 'uav_2', far)]).length, 0);
    });

    test('the stop respects the task graph: T2 depends on T1, so it cannot cross while T1 is stopped', () => {
      // T2 starts when T1 ends (50 s: 10 + 30 stay + 10): it crosses at 50 + 25 = 75 s, 35 s after T1 left
      const tasks = [task('T1', 'uav_1', stoppedA(30)), task('T2', 'uav_2', passerB(25), ['T1'])];
      assert.equal(findInterRouteCollisions(tasks).length, 0);
    });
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

  describe('with mode_speed 1 each leg is timed with the speed of the waypoint it arrives at', () => {
    const speedTask = (task_id, device, wp, depends_on = []) => task(task_id, device, wp, depends_on, { mode_speed: 1 });
    const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-6, `got ${actual}, expected ${expected}`);
    // Legs of 50, 120 and 50 m at 5 (idle_vel), 12 (wp.speed) and 5 (idle_vel again) -> arrive 0, 10, 20, 30 s
    const legs = () => [
      { type: 'takeoff', pos: [0, 0, 10], speed: 1 }, // no leg arrives at the first waypoint
      { type: 'transit', pos: [50, 0, 10] },
      { type: 'transit', pos: [170, 0, 10], speed: 12 },
      { type: 'transit', pos: [220, 0, 10] },
    ];
    // Crosses the line of `legs` at x, in the middle of its own 50 m leg
    const probe = (x) => [
      { type: 'takeoff', pos: [x, -25, 10] },
      { type: 'transit', pos: [x, 25, 10] },
    ];

    test('5 / 12 / 5 m/s: the time at the middle of each leg, no carry-over', () => {
      for (const [x, expected] of [[25, 5], [110, 15], [195, 25]]) {
        const [c] = findInterRouteCollisions([speedTask('T1', 'uav_1', legs()), speedTask('T2', 'uav_2', probe(x))], { timeWindow: 100 });
        near(c.timeA, expected);
      }
    });

    test('a dependent task starts when the last leg ends (30 s)', () => {
      const tasks = [speedTask('T1', 'uav_1', legs()), speedTask('T2', 'uav_2', probe(195), ['T1'])];
      const [c] = findInterRouteCollisions(tasks, { timeWindow: 100 });
      near(c.timeB, 35);
    });

    // A flies 240 m and crosses (0,0) at 10 s at 12 m/s, or at 24 s at idle_vel
    const long = (speed) => [
      { type: 'takeoff', pos: [-120, 0, 10] },
      { type: 'transit', pos: [120, 0, 10], ...(speed ? { speed } : {}) },
    ];
    // B crosses (0,0) at half of `half` / 5 s
    const crossing = (half) => [
      { type: 'takeoff', pos: [0, -half, 10] },
      { type: 'transit', pos: [0, half, 10] },
    ];
    const conflictsOf = (speed, half) =>
      findInterRouteCollisions([speedTask('T1', 'uav_1', long(speed)), speedTask('T2', 'uav_2', crossing(half))]);

    test('a conflict that exists only because a leg is faster than idle_vel', () => {
      assert.equal(conflictsOf(undefined, 25).length, 0); // 24 s against 5 s
      assert.equal(conflictsOf(12, 25).length, 1); // 10 s against 5 s
    });

    test('a conflict that goes away because a leg is faster than idle_vel', () => {
      assert.equal(conflictsOf(undefined, 125).length, 1); // 24 s against 25 s
      assert.equal(conflictsOf(12, 125).length, 0); // 10 s against 25 s
    });

    test('legacy route[] carries wp.speed too', () => {
      const fast = { ...route(1, 'uav_1', long(12)), attributes: { idle_vel: SPEED, mode_speed: 1 } };
      const mission = { route: [fast, route(2, 'uav_2', crossing(25))] };
      const [c] = validateMissionCollission(mission, []).interRouteCollisions;
      near(c.timeA, 10);
    });

    test('a speed that is not above 0 falls back to idle_vel', () => {
      const [c] = findInterRouteCollisions([speedTask('T1', 'uav_1', long(-3)), speedTask('T2', 'uav_2', crossing(125))]);
      near(c.timeA, 24);
    });

    test('without mode_speed 1 (absent, 0 or the old 2) wp.speed does not count: the whole route is at idle_vel', () => {
      for (const params of [{}, { mode_speed: 0 }, { mode_speed: 2 }]) {
        const [c] = findInterRouteCollisions([
          task('T1', 'uav_1', long(12), [], params),
          task('T2', 'uav_2', crossing(125)),
        ]);
        near(c.timeA, 24);
      }
    });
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
