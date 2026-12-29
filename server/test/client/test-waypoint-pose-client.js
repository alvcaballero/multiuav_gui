import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  DEFAULT_CAMERA_ASPECT,
  DEFAULT_CAMERA_HFOV_DEG,
  DEFAULT_FOCAL_MM,
  bearingBetweenPos,
  buildRouteTimeline,
  computeAimAnglesFromPoints,
  computeCameraVfovDeg,
  resolveCameraSpec,
  resolveRouteWaypointPoses,
  sampleRouteTimeline,
} from '../../../client/src/common/util/waypointPose.js';

describe('client waypointPose: bearingBetweenPos', () => {
  test('computes cardinal bearings (0=N, 90=E, -90=W, -180=S) and null for coincident points', () => {
    assert.ok(Math.abs(bearingBetweenPos([37.4, -6.0], [37.401, -6.0]) - 0) < 0.5);
    assert.ok(Math.abs(bearingBetweenPos([37.4, -6.0], [37.4, -5.998]) - 90) < 0.5);
    assert.ok(Math.abs(bearingBetweenPos([37.4, -6.0], [37.4, -6.002]) - -90) < 0.5);
    assert.equal(bearingBetweenPos([37.4, -6.0, 10], [37.4, -6.0, 25]), null);
  });
});

describe('client waypointPose: resolveRouteWaypointPoses', () => {
  test('mode_yaw=0 (Auto) derives leg heading while honouring explicit action.yaw', () => {
    const route = {
      attributes: { mode_yaw: 0, mode_gimbal: 0, idle_vel: 5 },
      wp: [
        { pos: [37.4, -6.0, 10], gimbal: -20 },
        { pos: [37.4, -5.998, 10], action: { yaw: 180, photo: 1 } },
        { pos: [37.401, -5.998, 10] },
      ],
    };
    const poses = resolveRouteWaypointPoses(route);
    assert.equal(poses[0].yawSource, 'auto');
    assert.ok(Math.abs(poses[0].yaw - 90) < 0.5);
    assert.equal(poses[0].gimbalPitch, -20);

    assert.equal(poses[1].yawSource, 'action');
    assert.equal(poses[1].yaw, -180);
    assert.equal(poses[1].hasPhoto, true);
    assert.equal(poses[1].gimbalPitch, -20);
    assert.equal(poses[1].gimbalSource, 'inherited');

    assert.equal(poses[2].yawSource, 'auto');
    assert.ok(Math.abs(poses[2].yaw - 0) < 0.5);
  });

  test('mode_yaw=3 (Waypoint custom) and mode_gimbal=1 interpolate/inherit across waypoints', () => {
    const route = {
      attributes: { mode_yaw: 3, mode_gimbal: 1, idle_vel: 4 },
      wp: [
        { pos: [37.4, -6.0, 10], yaw: -45, gimbal: -10, action: { video_start: 1 } },
        { pos: [37.401, -6.0, 15] },
        {
          pos: [37.402, -6.0, 20],
          yaw: 30,
          gimbal: -50,
          action: { video_stop: 1, zoom_camera: 48 },
        },
      ],
    };
    const poses = resolveRouteWaypointPoses(route);
    assert.equal(poses[0].yaw, -45);
    assert.equal(poses[0].gimbalPitch, -10);
    assert.equal(poses[0].isRecording, true);

    assert.equal(poses[1].yaw, -45);
    assert.equal(poses[1].yawSource, 'inherited');
    assert.equal(poses[1].gimbalPitch, -30);
    assert.equal(poses[1].gimbalSource, 'interpolated');
    assert.equal(poses[1].isRecording, true);

    assert.equal(poses[2].yaw, 30);
    assert.equal(poses[2].gimbalPitch, -50);
    assert.equal(poses[2].isRecording, false);
    assert.equal(poses[2].videoAction, 'stop');
    assert.ok(poses[2].vfovDeg < computeCameraVfovDeg(24));
  });
});

describe('client waypointPose: timeline simulation & 3D aim trigonometry', () => {
  test('buildRouteTimeline & sampleRouteTimeline interpolate position, wrap-around yaw, gimbal, and dwell', () => {
    const route = {
      attributes: { mode_yaw: 3, mode_gimbal: 1, idle_vel: 5 },
      wp: [
        { pos: [37.4, -6.0, 10], yaw: 170, gimbal: 0, action: { stay: 2 } },
        { pos: [37.401, -6.0, 20], yaw: -170, gimbal: -40, action: { photo: 1 } },
      ],
    };
    const scenePts = [
      { x: 0, y: 10, z: 0, groundY: 0, rawAlt: 10 },
      { x: 0, y: 10, z: -50, groundY: 0, rawAlt: 10 },
    ];
    const tl = buildRouteTimeline(route, scenePts);
    // 2s stay at WP 0 + 50m / 5m/s (10s) + 0.9s photo dwell at WP 1 = 12.9s
    assert.ok(Math.abs(tl.totalDuration - 12.9) < 0.01);

    // At t = 1s: still dwelling at WP 0
    const sDwell = sampleRouteTimeline(tl, 1.0);
    assert.equal(sDwell.isDwelling, true);
    assert.equal(sDwell.z, 0);
    assert.equal(sDwell.pose.yaw, 170);

    // At t = 7s (halfway across the 10s leg: alpha = 0.5): z = -25, gimbal = -20, yaw crosses 180 (-180)
    const sMid = sampleRouteTimeline(tl, 7.0);
    assert.equal(sMid.isDwelling, false);
    assert.ok(Math.abs(sMid.z - -25) < 0.01);
    assert.ok(Math.abs(sMid.pose.gimbalPitch - -20) < 0.01);
    assert.equal(Math.abs(sMid.pose.yaw), 180);

    // At t = 12.2s (just arrived at WP 1 with photo): shutterFlash is true
    const sPhoto = sampleRouteTimeline(tl, 12.2);
    assert.equal(sPhoto.isDwelling, true);
    assert.equal(sPhoto.shutterFlash, true);
  });

  test('computeAimAnglesFromPoints computes yaw and clamped gimbal pitch in scene ENU axes', () => {
    // Camera at [0, 30, 0]; target 20m East (+X), 20m below (y = 10), same North (z = 0)
    // -> Yaw = +90° (East), Pitch = -45°
    const eastDown = computeAimAnglesFromPoints([0, 30, 0], [20, 10, 0]);
    assert.equal(eastDown.yawDeg, 90);
    assert.equal(eastDown.gimbalPitchDeg, -45);

    // Target directly below (nadir): keeps fallback yaw, pitch = -90°
    const nadir = computeAimAnglesFromPoints([10, 50, -20], [10, 0, -20], -35);
    assert.equal(nadir.yawDeg, -35);
    assert.equal(nadir.gimbalPitchDeg, -90);

    // Target steep upward (+60°) clamps to catalog ceiling +35°
    const steepUp = computeAimAnglesFromPoints([0, 10, 0], [0, 10 + 17.32, -10]);
    assert.equal(steepUp.yawDeg, 0);
    assert.equal(steepUp.gimbalPitchDeg, 35);
  });

  test('resolveCameraSpec and computeCameraVfovDeg honour device model camera optics', () => {
    assert.deepEqual(resolveCameraSpec(null), {
      hfovDeg: DEFAULT_CAMERA_HFOV_DEG,
      aspect: DEFAULT_CAMERA_ASPECT,
      focalMm: DEFAULT_FOCAL_MM,
    });

    const narrowCam = { hfov_deg: 54, aspect: 1.5, focal_mm: 35 };
    assert.deepEqual(resolveCameraSpec(narrowCam), {
      hfovDeg: 54,
      aspect: 1.5,
      focalMm: 35,
    });

    const baseVfov = computeCameraVfovDeg(null, narrowCam);
    const sameBaseVfov = computeCameraVfovDeg(35, narrowCam);
    const zoomedVfov = computeCameraVfovDeg(70, narrowCam);
    assert.ok(Math.abs(baseVfov - sameBaseVfov) < 1e-6);
    assert.ok(zoomedVfov < baseVfov);
    assert.ok(baseVfov < computeCameraVfovDeg(null));

    const route = {
      attributes: { mode_yaw: 0, mode_gimbal: 0, idle_vel: 5 },
      wp: [{ pos: [37.4, -6.0, 10] }],
    };
    const [pose] = resolveRouteWaypointPoses(route, narrowCam);
    assert.equal(pose.cameraAspect, 1.5);
    assert.equal(pose.cameraHfovDeg, 54);
    assert.ok(Math.abs(pose.vfovDeg - baseVfov) < 1e-6);
  });
});
