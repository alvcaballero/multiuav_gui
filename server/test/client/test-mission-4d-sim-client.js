import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  buildMission4DSchedule,
  globalTimeOfWaypoint,
  sampleMission4DAtTime,
} from '../../../client/src/common/util/mission4dSim.js';

describe('client mission4dSim: task graph scheduling & inter-UAV collision detection', () => {
  test('detects head-on 4D crossing between two concurrent UAVs (<10 m danger)', () => {
    // uav_1 flies North from South (-50m -> +50m) at 10 m/s, alt 30m -> crosses (0,0,30) at t = 5s
    // uav_2 flies East from West (-50m -> +50m) at 10 m/s, alt 33m -> crosses (0,0,33) at t = 5s (3m vertical sep!)
    const dLat = 50 / 111320;
    const dLon = 50 / (111320 * Math.cos((37.4 * Math.PI) / 180));
    const routes = [
      {
        id: 0,
        task_id: 'T1',
        uav: 'uav_1',
        depends_on: [],
        attributes: { idle_vel: 10, mode_trace: 0 },
        wp: [{ pos: [37.4 - dLat, -6.0, 30] }, { pos: [37.4 + dLat, -6.0, 30] }],
      },
      {
        id: 1,
        task_id: 'T2',
        uav: 'uav_2',
        depends_on: [],
        attributes: { idle_vel: 10, mode_trace: 0 },
        wp: [{ pos: [37.4, -6.0 - dLon, 33] }, { pos: [37.4, -6.0 + dLon, 33] }],
      },
    ];

    const schedule = buildMission4DSchedule(routes);
    assert.equal(schedule.lanes.length, 2);
    assert.equal(schedule.hasConcurrentDrones, true);
    assert.equal(schedule.dangerCount, 1);
    assert.ok(Math.abs(schedule.overallMinDist - 3) < 0.5);
    assert.ok(Math.abs(schedule.encounters[0].peakTime - 5) < 0.3);

    const snapAt5 = sampleMission4DAtTime(schedule, 5);
    assert.equal(snapAt5.activeDrones.length, 2);
    assert.equal(snapAt5.proximityLinks.length, 1);
    assert.equal(snapAt5.proximityLinks[0].level, 'danger');
    assert.ok(Math.abs(snapAt5.proximityLinks[0].distance - 3) < 0.5);
  });

  test('depends_on sequences T2 after T1 so crossing paths no longer collide in 4D', () => {
    const dLat = 50 / 111320;
    const dLon = 50 / (111320 * Math.cos((37.4 * Math.PI) / 180));
    const routes = [
      {
        id: 0,
        task_id: 'T1',
        uav: 'uav_1',
        depends_on: [],
        attributes: { idle_vel: 10, mode_trace: 2 }, // mode_trace=2 adds 3s dwell per WP (2 WPs = 6s dwell + 10s flight = 16s)
        wp: [{ pos: [37.4 - dLat, -6.0, 30] }, { pos: [37.4 + dLat, -6.0, 30] }],
      },
      {
        id: 1,
        task_id: 'T2',
        uav: 'uav_2',
        depends_on: ['T1'],
        attributes: { idle_vel: 10, mode_trace: 0 },
        wp: [{ pos: [37.4, -6.0 - dLon, 30] }, { pos: [37.4, -6.0 + dLon, 30] }],
      },
    ];

    const schedule = buildMission4DSchedule(routes);
    // T1: 3s dwell at WP0 + 10s flight + 3s dwell at WP1 = 16s -> T2 starts at 16s
    assert.ok(Math.abs(schedule.tasks[0].endTime - 16) < 0.2);
    assert.ok(Math.abs(schedule.tasks[1].startTime - 16) < 0.2);
    assert.equal(schedule.dangerCount, 0);
    assert.ok(Math.abs(globalTimeOfWaypoint(schedule, 1, 1) - 26) < 0.2);
  });
});
