import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import { INTER_ROUTE_DEFAULTS } from '../../models/collision/collisionDetector.js';
import { serverModel } from '../../models/server.js';
import {
  SERVER_FALLBACK_SPEED_MPS,
  SERVER_INSPECTION_DWELL_S,
  SPATIAL_CAUTION_M,
  SPATIAL_DANGER_M,
  buildMission4DSchedule,
  globalTimeOfWaypoint,
  resolveMissionSimParams,
  sampleMission4DAtTime,
} from '../../../client/src/common/util/mission4dSim.js';

describe('client mission4dSim: task graph scheduling & inter-UAV collision detection', () => {
  test('fallback defaults match server INTER_ROUTE_DEFAULTS and GET /api/server missionSim', () => {
    const serverSim = serverModel.Serverconfig().missionSim;
    assert.equal(SPATIAL_DANGER_M, INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD);
    assert.equal(SPATIAL_CAUTION_M, INTER_ROUTE_DEFAULTS.CAUTION_THRESHOLD);
    assert.equal(SERVER_FALLBACK_SPEED_MPS, INTER_ROUTE_DEFAULTS.FALLBACK_SPEED);
    assert.equal(SERVER_INSPECTION_DWELL_S, INTER_ROUTE_DEFAULTS.INSPECTION_DWELL);

    assert.deepEqual(resolveMissionSimParams(serverSim), {
      dangerM: INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD,
      cautionM: INTER_ROUTE_DEFAULTS.CAUTION_THRESHOLD,
      fallbackSpeedMps: INTER_ROUTE_DEFAULTS.FALLBACK_SPEED,
      inspectionDwellS: INTER_ROUTE_DEFAULTS.INSPECTION_DWELL,
    });
  });

  test('honours server-supplied simParams for thresholds, fallback speed, and inspection dwell', () => {
    const dLat = 50 / 111320;
    const dLon = 50 / (111320 * Math.cos((37.4 * Math.PI) / 180));
    const routes = [
      {
        id: 0,
        task_id: 'T1',
        uav: 'uav_1',
        depends_on: [],
        attributes: { mode_trace: 2 }, // uses fallback speed + inspectionDwellS
        wp: [{ pos: [37.4 - dLat, -6.0, 30] }, { pos: [37.4 + dLat, -6.0, 30] }],
      },
      {
        id: 1,
        task_id: 'T2',
        uav: 'uav_2',
        depends_on: [],
        attributes: { mode_trace: 2 },
        wp: [{ pos: [37.4, -6.0 - dLon, 44] }, { pos: [37.4, -6.0 + dLon, 44] }],
      },
    ];

    const customParams = {
      spatialDangerM: 18,
      spatialCautionM: 30,
      fallbackSpeedMps: 10,
      inspectionDwellS: 5,
    };
    const schedule = buildMission4DSchedule(routes, null, null, { simParams: customParams });
    assert.equal(schedule.thresholds.dangerM, 18);
    assert.equal(schedule.thresholds.cautionM, 30);
    // 5s dwell at WP0 + 100m / 10m/s (10s) + 5s dwell at WP1 = 20s
    assert.ok(Math.abs(schedule.tasks[0].duration - 20) < 0.2);
    // 14m vertical separation is < 18m custom danger threshold -> danger conflict
    assert.equal(schedule.dangerCount, 1);
    const snapAtMid = sampleMission4DAtTime(schedule, 10);
    assert.equal(snapAtMid.proximityLinks[0].level, 'danger');
  });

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

  test('elevProfile aligns relative and AMSL routes against terrain takeoff heights in 2D/dock', () => {
    const dLat = 50 / 111320;
    const dLon = 50 / (111320 * Math.cos((37.4 * Math.PI) / 180));

    // Case A: Both routes fly at 30 m relative, but T2 takes off 40 m higher up a slope -> 40 m vertical sep (clear).
    const slopedRoutes = [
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
        wp: [{ pos: [37.4, -6.0 - dLon, 30] }, { pos: [37.4, -6.0 + dLon, 30] }],
      },
    ];
    const slopedProfile = [
      { altitudeRef: 'relative', homeElevation: 500, data: [{ wp: 0, terrain_elevation: 500 }, { wp: 1, terrain_elevation: 505 }] },
      { altitudeRef: 'relative', homeElevation: 540, data: [{ wp: 0, terrain_elevation: 540 }, { wp: 1, terrain_elevation: 540 }] },
    ];
    const flatSchedule = buildMission4DSchedule(slopedRoutes);
    assert.equal(flatSchedule.dangerCount, 1);

    const terrainSchedule = buildMission4DSchedule(slopedRoutes, null, null, {
      elevProfile: slopedProfile,
    });
    assert.equal(terrainSchedule.dangerCount, 0);
    assert.equal(terrainSchedule.cautionCount, 0);
    assert.ok(Math.abs(terrainSchedule.overallMinDist - 40) < 0.5);

    // Case B: T1 at 40 m relative from 500 m (540 m AMSL) vs T2 at 540 m AMSL -> exact crossing collision.
    const mixedRoutes = [
      { ...slopedRoutes[0], wp: [{ pos: [37.4 - dLat, -6.0, 40] }, { pos: [37.4 + dLat, -6.0, 40] }] },
      { ...slopedRoutes[1], altitude_ref: 'amsl', wp: [{ pos: [37.4, -6.0 - dLon, 540] }, { pos: [37.4, -6.0 + dLon, 540] }] },
    ];
    const mixedProfile = [
      { altitudeRef: 'relative', homeElevation: 500, data: [] },
      { altitudeRef: 'amsl', homeElevation: null, data: [] },
    ];
    const mixedSchedule = buildMission4DSchedule(mixedRoutes, null, null, {
      elevProfile: mixedProfile,
    });
    assert.equal(mixedSchedule.dangerCount, 1);
    assert.ok(mixedSchedule.overallMinDist < 0.5);

    // Case C: Incomplete profile (one relative route missing homeElevation) falls back cleanly to flat.
    const partialProfile = [
      { altitudeRef: 'relative', homeElevation: 500, data: [] },
      { altitudeRef: 'relative', homeElevation: null, data: [] },
    ];
    const partialSchedule = buildMission4DSchedule(slopedRoutes, null, null, {
      elevProfile: partialProfile,
    });
    assert.equal(partialSchedule.dangerCount, 1);
  });

  test('cameraByRoute propagates device model camera optics into scheduled poses and flight samples', () => {
    const routes = [
      {
        id: 0,
        task_id: 'T1',
        uav: 'uav_1',
        depends_on: [],
        attributes: { idle_vel: 10, mode_trace: 0 },
        wp: [
          { pos: [37.4, -6.0, 20] },
          { pos: [37.401, -6.0, 20] },
        ],
      },
    ];
    const cam = { hfov_deg: 60, aspect: 1.5, focal_mm: 35 };
    const schedule = buildMission4DSchedule(routes, null, null, { cameraByRoute: [cam] });
    const pose0 = schedule.tasks[0].poses[0];
    assert.equal(pose0.cameraAspect, 1.5);
    assert.equal(pose0.cameraHfovDeg, 60);

    const midSnap = sampleMission4DAtTime(schedule, 3);
    assert.equal(midSnap.activeDrones[0].pose.cameraAspect, 1.5);
    assert.equal(midSnap.activeDrones[0].pose.cameraHfovDeg, 60);
    assert.ok(Math.abs(midSnap.activeDrones[0].pose.vfovDeg - pose0.vfovDeg) < 0.01);
  });
});
