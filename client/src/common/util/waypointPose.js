// Pure helpers for resolving each waypoint's effective aircraft heading (yaw),
// gimbal pitch, camera FOV/zoom, active payload actions, continuous route playback
// timeline interpolation, and 3D aim-at-point trigonometry.
// Zero React/Redux/Three imports so it can be unit-tested from server/test/client/.

import { legSpeedOf, routeIdleSpeed } from './speedProfile.js';

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;
const METERS_PER_DEG_LAT = 111320;

// Default inspection camera: 72° horizontal FOV, 4:3 sensor (~24 mm 35mm-equiv focal length).
export const DEFAULT_CAMERA_ASPECT = 4 / 3;
export const DEFAULT_CAMERA_HFOV_DEG = 72;
export const DEFAULT_FOCAL_MM = 24;

// Gimbal pitch catalog bounds (mission_schema.yaml: [-120, 35] deg).
export const GIMBAL_MIN_PITCH_DEG = -120;
export const GIMBAL_MAX_PITCH_DEG = 35;

const PHOTO_DWELL_S = 0.9;
const SHUTTER_FLASH_WINDOW_S = 0.55;

const toFiniteNumber = (v) => {
  if (v === null || v === undefined || v === '') return null;
  const n = Number(v);
  return Number.isFinite(n) ? n : null;
};

/** Normalizes an angle in degrees to [-180, 180). */
export const normalizeAngleDeg = (deg) => {
  const r = ((deg % 360) + 360) % 360;
  return r >= 180 ? r - 360 : r;
};

/**
 * Signed angular delta `toDeg - fromDeg` in degrees, respecting `turnMode`:
 * - 0 (default / auto): shortest arc in [-180, 180)
 * - 1 (CW): clockwise positive in [0, 360)
 * - 2 (CCW): counter-clockwise negative in (-360, 0]
 */
export const angleDeltaDeg = (fromDeg, toDeg, turnMode = 0) => {
  const shortest = normalizeAngleDeg(toDeg - fromDeg);
  if (turnMode === 1 && shortest < 0) return shortest + 360;
  if (turnMode === 2 && shortest > 0) return shortest - 360;
  return shortest;
};

/**
 * Computes compass bearing in degrees [-180, 180) (0 = North, +90 = East, -90 = West)
 * between two [lat, lon, alt?] positions using local equirectangular projection.
 * Returns `null` when both points are horizontally coincident (< 0.15 m).
 */
export const bearingBetweenPos = (fromPos, toPos) => {
  if (!Array.isArray(fromPos) || !Array.isArray(toPos)) return null;
  const lat1 = Number(fromPos[0]);
  const lon1 = Number(fromPos[1]);
  const lat2 = Number(toPos[0]);
  const lon2 = Number(toPos[1]);
  if (
    !Number.isFinite(lat1) ||
    !Number.isFinite(lon1) ||
    !Number.isFinite(lat2) ||
    !Number.isFinite(lon2)
  ) {
    return null;
  }
  const midLatRad = (lat1 + lat2) * 0.5 * DEG_TO_RAD;
  const dNorth = (lat2 - lat1) * METERS_PER_DEG_LAT;
  const dEast = (lon2 - lon1) * METERS_PER_DEG_LAT * Math.cos(midLatRad);
  if (Math.hypot(dEast, dNorth) < 0.15) return null;
  return normalizeAngleDeg(Math.atan2(dEast, dNorth) * RAD_TO_DEG);
};

/**
 * Resolves a device model's optional `camera` block (`{ hfov_deg, aspect, focal_mm }`)
 * into validated numeric optics, falling back to the default inspection camera.
 */
export const resolveCameraSpec = (cameraSpec = null) => {
  const hfovDeg = toFiniteNumber(cameraSpec?.hfov_deg ?? cameraSpec?.hfovDeg);
  const aspect = toFiniteNumber(cameraSpec?.aspect);
  const focalMm = toFiniteNumber(cameraSpec?.focal_mm ?? cameraSpec?.focalMm);
  return {
    hfovDeg: hfovDeg != null && hfovDeg > 5 && hfovDeg < 175 ? hfovDeg : DEFAULT_CAMERA_HFOV_DEG,
    aspect: aspect != null && aspect > 0.2 && aspect < 5 ? aspect : DEFAULT_CAMERA_ASPECT,
    focalMm: focalMm != null && focalMm > 1 ? focalMm : DEFAULT_FOCAL_MM,
  };
};

/**
 * Converts horizontal FOV (or 35mm-equiv focal length in mm) into Three.js vertical FOV (degrees).
 * `cameraSpecOrAspect` may be a device model `camera` block (`{ hfov_deg, aspect, focal_mm }`)
 * or a numeric aspect ratio (legacy shorthand).
 */
export const computeCameraVfovDeg = (zoomMm = null, cameraSpecOrAspect = null) => {
  const spec =
    typeof cameraSpecOrAspect === 'number'
      ? resolveCameraSpec({ aspect: cameraSpecOrAspect })
      : resolveCameraSpec(cameraSpecOrAspect);
  const focal = toFiniteNumber(zoomMm);
  const baseTanHalfHfov = Math.tan(spec.hfovDeg * 0.5 * DEG_TO_RAD);
  const tanHalfHfov =
    focal != null && focal > 1 ? (spec.focalMm / focal) * baseTanHalfHfov : baseTanHalfHfov;
  const tanHalfVfov = tanHalfHfov / spec.aspect;
  return Math.min(110, Math.max(10, 2 * Math.atan(tanHalfVfov) * RAD_TO_DEG));
};

const explicitWpYaw = (wp) => {
  const actYaw = toFiniteNumber(wp?.action?.yaw);
  if (actYaw !== null) return { value: normalizeAngleDeg(actYaw), source: 'action' };
  const paramYaw = toFiniteNumber(wp?.yaw);
  if (paramYaw !== null) return { value: normalizeAngleDeg(paramYaw), source: 'waypoint' };
  return null;
};

const explicitWpGimbal = (wp) => {
  const actGimbal = toFiniteNumber(wp?.action?.gimbal);
  if (actGimbal !== null) return { value: actGimbal, source: 'action' };
  const paramGimbal = toFiniteNumber(wp?.gimbal);
  if (paramGimbal !== null) return { value: paramGimbal, source: 'waypoint' };
  return null;
};

const autoLegYawAt = (wps, index) => {
  for (let next = index + 1; next < wps.length; next += 1) {
    const b = bearingBetweenPos(wps[index]?.pos, wps[next]?.pos);
    if (b !== null) return b;
  }
  for (let prev = index - 1; prev >= 0; prev -= 1) {
    const b = bearingBetweenPos(wps[prev]?.pos, wps[index]?.pos);
    if (b !== null) return b;
  }
  return 0;
};

/**
 * Resolves the effective simulated state of every waypoint in `route`:
 * - `yaw` (deg, 0=North CW+) & `yawSource` ('action' | 'waypoint' | 'fixed' | 'inherited' | 'auto')
 * - `hasExplicitYaw`: true if the waypoint itself defines `wp.yaw` or `wp.action.yaw`
 * - `gimbalPitch` (deg, 0=horizon, -90=nadir) & `gimbalSource` ('action' | 'waypoint' | 'interpolated' | 'inherited' | 'default')
 * - `hasExplicitGimbal`: true if the waypoint itself defines `wp.gimbal` or `wp.action.gimbal`
 * - `vfovDeg`, `zoomMm`
 * - `speed` (m/s), `hasPhoto`, `videoAction`, `isRecording`, `staySeconds`, `type`, `notes`
 */
export const resolveRouteWaypointPoses = (route, cameraSpec = null) => {
  const wps = route?.wp ?? [];
  if (wps.length === 0) return [];

  const cam = resolveCameraSpec(cameraSpec);
  const attrs = route?.attributes ?? {};
  const modeYaw = toFiniteNumber(attrs.mode_yaw);
  const modeGimbal = toFiniteNumber(attrs.mode_gimbal) ?? 1;
  const idleVel = routeIdleSpeed(route);

  const gimbalAnchors = wps.map((wp) => explicitWpGimbal(wp));

  const firstExplicitYaw = explicitWpYaw(wps[0]);
  const fixedHeading = firstExplicitYaw ? firstExplicitYaw.value : autoLegYawAt(wps, 0);

  let lastYaw = fixedHeading;
  let lastGimbal = 0;
  let hasSeenGimbal = false;
  let currentZoomMm = null;
  let recording = false;

  return wps.map((wp, idx) => {
    const action = wp?.action ?? {};

    // 1. Resolve Yaw
    const expYaw = explicitWpYaw(wp);
    let yaw;
    let yawSource;

    if (expYaw?.source === 'action') {
      yaw = expYaw.value;
      yawSource = 'action';
    } else if (modeYaw === 1) {
      yaw = fixedHeading;
      yawSource = 'fixed';
    } else if (modeYaw === 3) {
      if (expYaw) {
        yaw = expYaw.value;
        yawSource = expYaw.source;
      } else if (idx > 0) {
        yaw = lastYaw;
        yawSource = 'inherited';
      } else {
        yaw = autoLegYawAt(wps, idx);
        yawSource = 'auto';
      }
    } else if (modeYaw === null && expYaw) {
      yaw = expYaw.value;
      yawSource = expYaw.source;
    } else {
      yaw = autoLegYawAt(wps, idx);
      yawSource = 'auto';
    }
    lastYaw = yaw;

    // 2. Resolve Gimbal Pitch
    const expGimbal = gimbalAnchors[idx];
    let gimbalPitch = 0;
    let gimbalSource = 'default';

    if (expGimbal) {
      gimbalPitch = expGimbal.value;
      gimbalSource = expGimbal.source;
      lastGimbal = gimbalPitch;
      hasSeenGimbal = true;
    } else if (modeGimbal === 1) {
      let prevIdx = -1;
      for (let p = idx - 1; p >= 0; p -= 1) {
        if (gimbalAnchors[p]) {
          prevIdx = p;
          break;
        }
      }
      let nextIdx = -1;
      for (let n = idx + 1; n < wps.length; n += 1) {
        if (gimbalAnchors[n]) {
          nextIdx = n;
          break;
        }
      }
      if (prevIdx >= 0 && nextIdx >= 0) {
        const t = (idx - prevIdx) / (nextIdx - prevIdx);
        const g0 = gimbalAnchors[prevIdx].value;
        const g1 = gimbalAnchors[nextIdx].value;
        gimbalPitch = g0 + (g1 - g0) * t;
        gimbalSource = 'interpolated';
      } else if (prevIdx >= 0) {
        gimbalPitch = gimbalAnchors[prevIdx].value;
        gimbalSource = 'inherited';
      } else if (nextIdx >= 0) {
        gimbalPitch = 0;
        gimbalSource = 'default';
      }
    } else if (hasSeenGimbal) {
      gimbalPitch = lastGimbal;
      gimbalSource = 'inherited';
    }

    // 3. Resolve camera zoom & actions
    const wpZoom = toFiniteNumber(action.zoom_camera);
    if (wpZoom !== null && wpZoom > 0) {
      currentZoomMm = wpZoom;
    }

    const hasPhoto = Object.prototype.hasOwnProperty.call(action, 'photo');
    let videoAction = null;
    if (Object.prototype.hasOwnProperty.call(action, 'video_start')) {
      videoAction = 'start';
      recording = true;
    }
    if (Object.prototype.hasOwnProperty.call(action, 'video_stop')) {
      videoAction = 'stop';
      recording = false;
    }
    const staySeconds = toFiniteNumber(action.stay);
    const speed = idx === 0 ? idleVel : legSpeedOf(route, wp, idleVel);
    const turnMode = toFiniteNumber(wp?.mode_turn) ?? 0;

    return {
      yaw,
      yawSource,
      hasExplicitYaw: expYaw !== null,
      gimbalPitch,
      gimbalSource,
      hasExplicitGimbal: expGimbal !== null,
      turnMode,
      zoomMm: currentZoomMm,
      vfovDeg: computeCameraVfovDeg(currentZoomMm, cam),
      cameraAspect: cam.aspect,
      cameraHfovDeg: cam.hfovDeg,
      speed,
      hasPhoto,
      videoAction,
      isRecording: recording,
      staySeconds,
      type: wp?.type ?? null,
      notes: wp?.notes ?? null,
    };
  });
};

const fallbackScenePointsFromGeo = (wps) => {
  if (wps.length === 0) return [];
  const lat0 = Number(wps[0]?.pos?.[0] ?? 0);
  const lon0 = Number(wps[0]?.pos?.[1] ?? 0);
  const cosLat = Math.cos(lat0 * DEG_TO_RAD);
  return wps.map((wp) => {
    const lat = Number(wp?.pos?.[0] ?? 0);
    const lon = Number(wp?.pos?.[1] ?? 0);
    const alt = Number(wp?.pos?.[2] ?? 0);
    const xEast = (lon - lon0) * METERS_PER_DEG_LAT * cosLat;
    const zSouth = -(lat - lat0) * METERS_PER_DEG_LAT;
    return { x: xEast, y: alt, z: zSouth, groundY: 0, rawAlt: alt };
  });
};

/**
 * Builds a continuous time-indexed simulation schedule for a route.
 * `sceneWaypoints` (optional): array of `{ x, y, z, groundY, rawAlt }` from R3FMission.
 */
export const buildRouteTimeline = (route, sceneWaypoints = null, cameraSpec = null) => {
  const wps = route?.wp ?? [];
  if (wps.length === 0) return null;

  const poses = resolveRouteWaypointPoses(route, cameraSpec);
  const points =
    Array.isArray(sceneWaypoints) && sceneWaypoints.length === wps.length
      ? sceneWaypoints
      : fallbackScenePointsFromGeo(wps);

  const attrs = route?.attributes ?? {};
  const modeYaw = toFiniteNumber(attrs.mode_yaw);
  const modeGimbal = toFiniteNumber(attrs.mode_gimbal) ?? 1;

  const wpTimes = [];
  const legBearings = [];
  let cursor = 0;

  for (let i = 0; i < wps.length; i += 1) {
    const pose = poses[i];
    const arriveTime = cursor;
    const stayS = pose.staySeconds != null && pose.staySeconds > 0 ? pose.staySeconds : 0;
    const photoS = pose.hasPhoto && stayS === 0 ? PHOTO_DWELL_S : 0;
    const dwellS = stayS + photoS;
    const departTime = arriveTime + dwellS;
    wpTimes.push({ arriveTime, departTime, dwellS });
    cursor = departTime;

    if (i < wps.length - 1) {
      const a = points[i];
      const b = points[i + 1];
      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const dz = b.z - a.z;
      const distM = Math.hypot(dx, dy, dz);
      const horizM = Math.hypot(dx, dz);
      legBearings.push(
        horizM > 0.15 ? normalizeAngleDeg(Math.atan2(dx, -dz) * RAD_TO_DEG) : pose.yaw,
      );
      const legSpeed = Math.max(0.4, Number(poses[i + 1].speed || pose.speed || 3));
      cursor += distM / legSpeed;
    }
  }

  // Ensure single-waypoint routes still have a non-zero scrubbable window.
  const totalDuration = Math.max(cursor, 1);

  return {
    poses,
    points,
    wpTimes,
    legBearings,
    modeYaw,
    modeGimbal,
    totalDuration,
    wpCount: wps.length,
  };
};

/**
 * Samples the aircraft 3D position, heading, gimbal pitch, FOV, and active actions
 * at arbitrary `timeS` seconds along a `timeline` produced by `buildRouteTimeline`.
 */
export const sampleRouteTimeline = (timeline, timeS) => {
  if (!timeline || timeline.wpCount === 0) return null;
  const { poses, points, wpTimes, legBearings, modeYaw, modeGimbal, totalDuration, wpCount } =
    timeline;
  const t = Math.max(0, Math.min(Number(timeS) || 0, totalDuration));

  // Single-waypoint route or past final arrival
  const lastIdx = wpCount - 1;
  if (wpCount === 1 || t >= wpTimes[lastIdx].arriveTime) {
    const p = points[lastIdx];
    const pose = poses[lastIdx];
    const sinceArrive = t - wpTimes[lastIdx].arriveTime;
    return {
      time: t,
      x: p.x,
      y: p.y,
      z: p.z,
      groundY: p.groundY ?? 0,
      rawAlt: p.rawAlt ?? p.y,
      nearestWpIndex: lastIdx,
      legFromIndex: lastIdx,
      legToIndex: lastIdx,
      legProgress: 1,
      isDwelling: true,
      shutterFlash: pose.hasPhoto && sinceArrive >= 0 && sinceArrive <= SHUTTER_FLASH_WINDOW_S,
      pose,
    };
  }

  // Locate current dwell or transit leg
  let segIdx = 0;
  for (let i = 0; i < lastIdx; i += 1) {
    if (t < wpTimes[i + 1].arriveTime) {
      segIdx = i;
      break;
    }
  }

  const slot = wpTimes[segIdx];
  const nextSlot = wpTimes[segIdx + 1];
  const p0 = points[segIdx];
  const p1 = points[segIdx + 1];
  const pose0 = poses[segIdx];
  const pose1 = poses[segIdx + 1];

  // Dwelling at waypoint `segIdx`
  if (t <= slot.departTime || nextSlot.arriveTime <= slot.departTime) {
    const sinceArrive = t - slot.arriveTime;
    return {
      time: t,
      x: p0.x,
      y: p0.y,
      z: p0.z,
      groundY: p0.groundY ?? 0,
      rawAlt: p0.rawAlt ?? p0.y,
      nearestWpIndex: segIdx,
      legFromIndex: segIdx,
      legToIndex: segIdx,
      legProgress: 0,
      isDwelling: true,
      shutterFlash: pose0.hasPhoto && sinceArrive >= 0 && sinceArrive <= SHUTTER_FLASH_WINDOW_S,
      pose: pose0,
    };
  }

  // Flying leg `segIdx -> segIdx + 1`
  const alpha = (t - slot.departTime) / (nextSlot.arriveTime - slot.departTime);
  const x = p0.x + (p1.x - p0.x) * alpha;
  const y = p0.y + (p1.y - p0.y) * alpha;
  const z = p0.z + (p1.z - p0.z) * alpha;
  const groundY = (p0.groundY ?? 0) + ((p1.groundY ?? 0) - (p0.groundY ?? 0)) * alpha;
  const rawAlt = (p0.rawAlt ?? p0.y) + ((p1.rawAlt ?? p1.y) - (p0.rawAlt ?? p0.y)) * alpha;

  // Interpolate aircraft heading according to mode_yaw
  let yaw;
  let yawSource;
  if (modeYaw === 1) {
    yaw = pose0.yaw;
    yawSource = 'fixed';
  } else if (
    modeYaw === 3 ||
    (modeYaw === null && (pose0.hasExplicitYaw || pose1.hasExplicitYaw))
  ) {
    const delta = angleDeltaDeg(pose0.yaw, pose1.yaw, pose1.turnMode);
    yaw = normalizeAngleDeg(pose0.yaw + delta * alpha);
    yawSource = 'interpolated';
  } else {
    // Auto heading: fly facing along the current leg
    const legYaw = legBearings[segIdx] ?? pose0.yaw;
    if (alpha < 0.15 && pose0.yawSource === 'action') {
      const turnAlpha = alpha / 0.15;
      yaw = normalizeAngleDeg(pose0.yaw + angleDeltaDeg(pose0.yaw, legYaw) * turnAlpha);
    } else {
      yaw = legYaw;
    }
    yawSource = 'auto';
  }

  // Interpolate gimbal pitch according to mode_gimbal
  const gimbalPitch =
    modeGimbal === 1
      ? pose0.gimbalPitch + (pose1.gimbalPitch - pose0.gimbalPitch) * alpha
      : pose0.gimbalPitch;
  const gimbalSource = modeGimbal === 1 ? 'interpolated' : pose0.gimbalSource;

  const nearestWpIndex = alpha < 0.5 ? segIdx : segIdx + 1;

  return {
    time: t,
    x,
    y,
    z,
    groundY,
    rawAlt,
    nearestWpIndex,
    legFromIndex: segIdx,
    legToIndex: segIdx + 1,
    legProgress: alpha,
    isDwelling: false,
    shutterFlash: false,
    pose: {
      ...pose0,
      yaw,
      yawSource,
      gimbalPitch,
      gimbalSource,
      speed: pose1.speed,
      hasPhoto: false,
      videoAction: null,
      staySeconds: null,
      type: pose1.type ?? pose0.type,
    },
  };
};

/**
 * Computes required aircraft yaw (deg, [-180, 180)) and gimbal pitch (deg, clamped to [-120, 35])
 * so a camera at `camScenePos` ([x, y, z], x=East, y=Up, z=-North) points directly at `targetScenePos`.
 * Returns `null` if points are < 0.2 m apart.
 */
export const computeAimAnglesFromPoints = (camScenePos, targetScenePos, fallbackYawDeg = 0) => {
  if (!Array.isArray(camScenePos) || !Array.isArray(targetScenePos)) return null;
  const dEast = Number(targetScenePos[0]) - Number(camScenePos[0]);
  const dy = Number(targetScenePos[1]) - Number(camScenePos[1]);
  const dNorth = -(Number(targetScenePos[2]) - Number(camScenePos[2]));
  const horizDist = Math.hypot(dEast, dNorth);
  const dist3d = Math.hypot(horizDist, dy);
  if (!Number.isFinite(dist3d) || dist3d < 0.2) return null;

  const rawYaw =
    horizDist > 0.08 ? normalizeAngleDeg(Math.atan2(dEast, dNorth) * RAD_TO_DEG) : fallbackYawDeg;
  const yawDeg = normalizeAngleDeg(Math.round(rawYaw));

  const rawPitch = Math.atan2(dy, horizDist) * RAD_TO_DEG;
  const gimbalPitchDeg = Math.max(
    GIMBAL_MIN_PITCH_DEG,
    Math.min(GIMBAL_MAX_PITCH_DEG, Math.round(rawPitch)),
  );

  return {
    yawDeg,
    gimbalPitchDeg,
    distance: dist3d,
  };
};
