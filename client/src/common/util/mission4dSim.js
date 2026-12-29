// Pure 4D multi-UAV mission schedule, task-graph (`depends_on`) timing,
// continuous fleet sampling, and inter-UAV 3D proximity / conflict detector.
// Aligned with server/models/collision/collisionDetector.js timing rules.
// Zero React/Redux/Three/MapLibre imports so it can be unit-tested from server/test/client/.

import { routeColor, routeColorKey } from './styles/routeColors.js';
import { usesWpSpeed } from './speedProfile.js';
import {
  angleDeltaDeg,
  computeCameraVfovDeg,
  normalizeAngleDeg,
  resolveCameraSpec,
  resolveRouteWaypointPoses,
} from './waypointPose.js';

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;
const METERS_PER_DEG_LAT = 111320;

// Fallback defaults mirroring server `INTER_ROUTE_DEFAULTS` (server/models/collision/collisionDetector.js).
// At runtime the client feeds the live values from `GET /api/server` (`session.server.missionSim`).
export const SPATIAL_DANGER_M = 10; // < 10 m: hard separation conflict (red)
export const SPATIAL_CAUTION_M = 25; // 10..25 m: proximity caution (amber)
export const SERVER_FALLBACK_SPEED_MPS = 5;
export const SERVER_INSPECTION_DWELL_S = 3;

const STOP_MODE_TRACES = new Set([1, 2]);
const SHUTTER_FLASH_WINDOW_S = 0.6;

/**
 * Resolves 4D simulation thresholds & timing defaults from server config (`session.server.missionSim`),
 * falling back to the built-in defaults when running offline or in isolated tests.
 */
export const resolveMissionSimParams = (simParams = null) => {
  const pos = (v, fallback) => {
    const n = Number(v);
    return Number.isFinite(n) && n > 0 ? n : fallback;
  };
  const nonNeg = (v, fallback) => {
    const n = Number(v);
    return Number.isFinite(n) && n >= 0 ? n : fallback;
  };
  const dangerM = pos(simParams?.spatialDangerM ?? simParams?.dangerM, SPATIAL_DANGER_M);
  const rawCaution = pos(simParams?.spatialCautionM ?? simParams?.cautionM, SPATIAL_CAUTION_M);
  return {
    dangerM,
    cautionM: Math.max(dangerM, rawCaution),
    fallbackSpeedMps: pos(simParams?.fallbackSpeedMps, SERVER_FALLBACK_SPEED_MPS),
    inspectionDwellS: nonNeg(simParams?.inspectionDwellS, SERVER_INSPECTION_DWELL_S),
  };
};

const firstPositiveSpeed = (...values) => {
  for (const v of values) {
    const n = Number(v);
    if (Number.isFinite(n) && n > 0) return n;
  }
  return SERVER_FALLBACK_SPEED_MPS;
};

/**
 * Exact server dwell formula (`collisionDetector.js` › `waypointDwell`):
 * explicit `action.stay` + `inspectionDwellS` (`INSPECTION_DWELL`) at every waypoint when `mode_trace` is 1 or 2.
 */
export const computeServerWaypointDwell = (
  wp,
  attributes,
  inspectionDwellS = SERVER_INSPECTION_DWELL_S,
) => {
  const stay = Number(wp?.action?.stay);
  let dwell = Number.isFinite(stay) && stay > 0 ? stay : 0;
  if (STOP_MODE_TRACES.has(Number(attributes?.mode_trace))) {
    dwell += inspectionDwellS;
  }
  return dwell;
};

/**
 * Cycle-safe topological sort of routes by `task_id` and `depends_on`.
 * Falls back gracefully without throwing if the operator is mid-edit with a temporary cycle.
 */
const safeTopologicalStartTimes = (routes, durations) => {
  const n = routes.length;
  const starts = new Array(n).fill(0);
  if (n === 0) return starts;

  const byTaskId = new Map();
  routes.forEach((rt, i) => {
    if (typeof rt?.task_id === 'string' && rt.task_id) {
      byTaskId.set(rt.task_id, i);
    }
  });
  if (byTaskId.size === 0) return starts;

  // Memoized DFS with active-stack cycle guard (`state`: 0=unvisited, 1=visiting, 2=done)
  const state = new Array(n).fill(0);
  const endTimes = new Array(n).fill(0);

  const resolveEnd = (idx) => {
    if (state[idx] === 2) return endTimes[idx];
    if (state[idx] === 1) return 0; // break temporary cycle during interactive editing
    state[idx] = 1;
    const deps = Array.isArray(routes[idx]?.depends_on) ? routes[idx].depends_on : [];
    let maxDepEnd = 0;
    for (const depId of deps) {
      const depIdx = byTaskId.get(depId);
      if (depIdx !== undefined && depIdx !== idx) {
        const depEnd = resolveEnd(depIdx);
        if (depEnd > maxDepEnd) maxDepEnd = depEnd;
      }
    }
    starts[idx] = maxDepEnd;
    endTimes[idx] = maxDepEnd + durations[idx];
    state[idx] = 2;
    return endTimes[idx];
  };

  for (let i = 0; i < n; i += 1) {
    resolveEnd(i);
  }
  return starts;
};

/**
 * Projects geodetic waypoints `[lat, lon, alt]` into a common local metric frame `(x=East, y=Up, z=-North)`
 * relative to `refOrigin` (`{ lat, lng }`) when 3D scene points are not supplied (e.g. 2D view or unit tests).
 * When `elevProfile` (`state.mission.elevation.profile`) is available for every non-empty route, vertical
 * coordinates `y` and `groundY` are resolved in a shared AMSL-aligned frame (relative to the first route's
 * takeoff ground) so 2D/dock proximity distances match terrain-sloped routes just like the 3D DEM view.
 */
const buildFallbackMetricPoints = (routes, refOrigin = null, elevProfile = null) => {
  let originLat = refOrigin?.lat;
  let originLng = refOrigin?.lng;
  if (!Number.isFinite(originLat) || !Number.isFinite(originLng)) {
    const firstWp = routes.flatMap((r) => r?.wp ?? []).find((w) => Array.isArray(w?.pos));
    originLat = Number(firstWp?.pos?.[0] ?? 0);
    originLng = Number(firstWp?.pos?.[1] ?? 0);
  }
  const cosLat = Math.cos(originLat * DEG_TO_RAD);

  // Only apply AMSL terrain alignment when every non-empty route has a resolved vertical baseline;
  // never mix AMSL heights on one route with flat relative heights on another.
  const canUseElevProfile =
    Array.isArray(elevProfile) &&
    elevProfile.length === routes.length &&
    routes.every((rt, idx) => {
      if ((rt?.wp?.length ?? 0) === 0) return true;
      const item = elevProfile[idx];
      if (!item) return false;
      if (item.isSurface) return true;
      if (rt?.altitude_ref === 'amsl' || item.altitudeRef === 'amsl') return true;
      return (
        item.homeElevation !== null &&
        item.homeElevation !== undefined &&
        Number.isFinite(Number(item.homeElevation))
      );
    });

  let refElevAmsl = 0;
  if (canUseElevProfile) {
    const firstHome = elevProfile.find(
      (item) =>
        item &&
        item.homeElevation !== null &&
        item.homeElevation !== undefined &&
        Number.isFinite(Number(item.homeElevation)),
    );
    if (firstHome) refElevAmsl = Number(firstHome.homeElevation);
  }

  return routes.map((rt, rIdx) => {
    const item = canUseElevProfile ? elevProfile[rIdx] : null;
    const wpSamples = item
      ? new Map((item.data ?? []).filter((p) => p.wp !== undefined).map((p) => [p.wp, p]))
      : null;

    return (rt?.wp ?? []).map((wp, wIdx) => {
      const lat = Number(wp?.pos?.[0] ?? originLat);
      const lon = Number(wp?.pos?.[1] ?? originLng);
      const rawAlt = Number(wp?.pos?.[2] ?? 0);
      const x = (lon - originLng) * METERS_PER_DEG_LAT * cosLat;
      const z = -(lat - originLat) * METERS_PER_DEG_LAT;

      if (!item) {
        return { x, y: rawAlt, z, groundY: 0, rawAlt, lat, lon };
      }

      const pt = wpSamples?.get(wIdx);
      const terrainVal =
        pt?.terrain_elevation !== null && pt?.terrain_elevation !== undefined
          ? Number(pt.terrain_elevation)
          : null;
      const hasTerrain = terrainVal !== null && Number.isFinite(terrainVal);

      if (item.isSurface) {
        const elev = hasTerrain ? terrainVal : 0;
        const y = elev - refElevAmsl;
        return { x, y, z, groundY: y, rawAlt, lat, lon };
      }

      const isAmsl = rt?.altitude_ref === 'amsl' || item.altitudeRef === 'amsl';
      const homeElev = Number(item.homeElevation);
      const flightAmsl = isAmsl ? rawAlt : homeElev + rawAlt;
      const groundAmsl = hasTerrain ? terrainVal : isAmsl ? refElevAmsl : homeElev;
      return {
        x,
        y: flightAmsl - refElevAmsl,
        z,
        groundY: groundAmsl - refElevAmsl,
        rawAlt,
        lat,
        lon,
      };
    });
  });
};

/**
 * Builds the scheduled timing & spatial data for a single route starting at `startTime`.
 */
const buildScheduledTask = (
  route,
  routeIndex,
  metricPts,
  startTime,
  thresholds,
  cameraSpec = null,
) => {
  const wps = route?.wp ?? [];
  const attrs = route?.attributes ?? {};
  const cam = resolveCameraSpec(cameraSpec);
  const poses = resolveRouteWaypointPoses(route, cam);
  const useWpSpd = usesWpSpeed(route);
  const modeYaw =
    attrs.mode_yaw !== undefined && attrs.mode_yaw !== null && attrs.mode_yaw !== ''
      ? Number(attrs.mode_yaw)
      : null;
  const modeGimbal =
    attrs.mode_gimbal !== undefined && attrs.mode_gimbal !== null && attrs.mode_gimbal !== ''
      ? Number(attrs.mode_gimbal)
      : 1;

  const arrive = [];
  const depart = [];
  const legBearings = [];

  for (let i = 0; i < wps.length; i += 1) {
    if (i === 0) {
      arrive.push(0);
    } else {
      const a = metricPts[i - 1];
      const b = metricPts[i];
      const dist3d = Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z);
      const ownSpeed = useWpSpd ? wps[i]?.speed : undefined;
      const speed = firstPositiveSpeed(
        ownSpeed,
        attrs.idle_vel,
        attrs.max_vel,
        thresholds.fallbackSpeedMps,
      );
      arrive.push(depart[i - 1] + dist3d / speed);
    }
    depart.push(arrive[i] + computeServerWaypointDwell(wps[i], attrs, thresholds.inspectionDwellS));

    if (i < wps.length - 1) {
      const a = metricPts[i];
      const b = metricPts[i + 1];
      const dx = b.x - a.x;
      const dz = b.z - a.z;
      legBearings.push(
        Math.hypot(dx, dz) > 0.15
          ? normalizeAngleDeg(Math.atan2(dx, -dz) * RAD_TO_DEG)
          : (poses[i]?.yaw ?? 0),
      );
    }
  }

  const ownDuration = depart.length > 0 ? depart[depart.length - 1] : 0;
  const taskId = route?.task_id || `T${routeIndex + 1}`;
  const uav = typeof route?.uav === 'string' ? route.uav.trim() : '';
  const laneKey = uav ? `uav:${uav}` : `task:${taskId}`;
  const laneLabel = uav || `${taskId} (unassigned)`;
  const color = routeColor(routeColorKey(route, routeIndex));

  return {
    routeIndex,
    taskId,
    name: route?.name || '',
    action: route?.action || '',
    uav,
    laneKey,
    laneLabel,
    dependsOn: Array.isArray(route?.depends_on) ? route.depends_on : [],
    color,
    startTime,
    endTime: startTime + ownDuration,
    duration: ownDuration,
    wpCount: wps.length,
    modeYaw,
    modeGimbal,
    cameraSpec: cam,
    poses,
    points: metricPts,
    arrive,
    depart,
    legBearings,
  };
};

/**
 * Samples one scheduled task at global mission timestamp `globalTimeS`.
 * Returns `null` if the task has no waypoints or is not active at `globalTimeS`
 * (unless `clampToBounds` is true).
 */
export const sampleScheduledTaskAt = (task, globalTimeS, clampToBounds = false) => {
  if (!task || task.wpCount === 0) return null;
  if (
    !clampToBounds &&
    (globalTimeS < task.startTime - 1e-6 || globalTimeS > task.endTime + 1e-6)
  ) {
    return null;
  }

  const localT = Math.max(0, Math.min(globalTimeS - task.startTime, task.duration));
  const lastIdx = task.wpCount - 1;
  const { points, poses, arrive, depart, legBearings, modeYaw, modeGimbal } = task;

  if (task.wpCount === 1 || localT >= arrive[lastIdx]) {
    const p = points[lastIdx];
    const pose = poses[lastIdx];
    const sinceArrive = localT - arrive[lastIdx];
    return {
      routeIndex: task.routeIndex,
      taskId: task.taskId,
      routeName: task.name,
      uav: task.uav,
      laneKey: task.laneKey,
      laneLabel: task.laneLabel,
      color: task.color,
      x: p.x,
      y: p.y,
      z: p.z,
      groundY: p.groundY ?? 0,
      rawAlt: p.rawAlt ?? p.y,
      lat: p.lat,
      lon: p.lon,
      nearestWpIndex: lastIdx,
      legFromIndex: lastIdx,
      legToIndex: lastIdx,
      legProgress: 1,
      isDwelling: true,
      shutterFlash: pose.hasPhoto && sinceArrive >= -0.05 && sinceArrive <= SHUTTER_FLASH_WINDOW_S,
      pose,
    };
  }

  let segIdx = 0;
  for (let i = 0; i < lastIdx; i += 1) {
    if (localT < arrive[i + 1]) {
      segIdx = i;
      break;
    }
  }

  const p0 = points[segIdx];
  const p1 = points[segIdx + 1];
  const pose0 = poses[segIdx];
  const pose1 = poses[segIdx + 1];

  // Dwelling at `segIdx`
  if (localT <= depart[segIdx] || arrive[segIdx + 1] <= depart[segIdx]) {
    const sinceArrive = localT - arrive[segIdx];
    return {
      routeIndex: task.routeIndex,
      taskId: task.taskId,
      routeName: task.name,
      uav: task.uav,
      laneKey: task.laneKey,
      laneLabel: task.laneLabel,
      color: task.color,
      x: p0.x,
      y: p0.y,
      z: p0.z,
      groundY: p0.groundY ?? 0,
      rawAlt: p0.rawAlt ?? p0.y,
      lat: p0.lat,
      lon: p0.lon,
      nearestWpIndex: segIdx,
      legFromIndex: segIdx,
      legToIndex: segIdx,
      legProgress: 0,
      isDwelling: true,
      shutterFlash: pose0.hasPhoto && sinceArrive >= -0.05 && sinceArrive <= SHUTTER_FLASH_WINDOW_S,
      pose: pose0,
    };
  }

  // Flying leg `segIdx -> segIdx + 1`
  const alpha = (localT - depart[segIdx]) / (arrive[segIdx + 1] - depart[segIdx]);
  const x = p0.x + (p1.x - p0.x) * alpha;
  const y = p0.y + (p1.y - p0.y) * alpha;
  const z = p0.z + (p1.z - p0.z) * alpha;
  const groundY = (p0.groundY ?? 0) + ((p1.groundY ?? 0) - (p0.groundY ?? 0)) * alpha;
  const rawAlt = (p0.rawAlt ?? p0.y) + ((p1.rawAlt ?? p1.y) - (p0.rawAlt ?? p0.y)) * alpha;
  const lat = p0.lat + (p1.lat - p0.lat) * alpha;
  const lon = p0.lon + (p1.lon - p0.lon) * alpha;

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
    const legYaw = legBearings[segIdx] ?? pose0.yaw;
    if (alpha < 0.15 && pose0.yawSource === 'action') {
      yaw = normalizeAngleDeg(pose0.yaw + angleDeltaDeg(pose0.yaw, legYaw) * (alpha / 0.15));
    } else {
      yaw = legYaw;
    }
    yawSource = 'auto';
  }

  const gimbalPitch =
    modeGimbal === 1
      ? pose0.gimbalPitch + (pose1.gimbalPitch - pose0.gimbalPitch) * alpha
      : pose0.gimbalPitch;
  const gimbalSource = modeGimbal === 1 ? 'interpolated' : pose0.gimbalSource;
  const nearestWpIndex = alpha < 0.5 ? segIdx : segIdx + 1;
  const nearArrivalPhoto =
    pose1.hasPhoto && arrive[segIdx + 1] - localT >= 0 && arrive[segIdx + 1] - localT <= 0.15;

  return {
    routeIndex: task.routeIndex,
    taskId: task.taskId,
    routeName: task.name,
    uav: task.uav,
    laneKey: task.laneKey,
    laneLabel: task.laneLabel,
    color: task.color,
    x,
    y,
    z,
    groundY,
    rawAlt,
    lat,
    lon,
    nearestWpIndex,
    legFromIndex: segIdx,
    legToIndex: segIdx + 1,
    legProgress: alpha,
    isDwelling: false,
    shutterFlash: nearArrivalPhoto,
    pose: {
      ...pose0,
      yaw,
      yawSource,
      gimbalPitch,
      gimbalSource,
      vfovDeg: computeCameraVfovDeg(pose0.zoomMm, task.cameraSpec),
      cameraAspect: task.cameraSpec?.aspect ?? pose0.cameraAspect,
      cameraHfovDeg: task.cameraSpec?.hfovDeg ?? pose0.cameraHfovDeg,
      speed: pose1.speed,
      hasPhoto: false,
      videoAction: null,
      staySeconds: null,
      type: pose1.type ?? pose0.type,
    },
  };
};

/**
 * Evaluates all active vehicles and inter-vehicle proximity links at `globalTimeS`.
 */
export const sampleMission4DAtTime = (schedule, globalTimeS) => {
  if (!schedule || schedule.tasks.length === 0) {
    return { time: 0, activeDrones: [], proximityLinks: [], minDistance: null };
  }
  const t = Math.max(0, Math.min(Number(globalTimeS) || 0, schedule.totalDuration));

  // If multiple tasks share a lane at boundary `t === endTime === nextStartTime`, keep the latest starting one
  const byLane = new Map();
  for (const task of schedule.tasks) {
    const sample = sampleScheduledTaskAt(task, t, false);
    if (!sample) continue;
    const prev = byLane.get(task.laneKey);
    if (!prev || task.startTime >= prev.taskStartTime) {
      byLane.set(task.laneKey, { ...sample, taskStartTime: task.startTime });
    }
  }

  const thresholds = schedule.thresholds ?? resolveMissionSimParams();
  const activeDrones = [...byLane.values()];
  const proximityLinks = [];
  let minDistance = null;
  let minPair = null;

  for (let i = 0; i < activeDrones.length; i += 1) {
    const a = activeDrones[i];
    for (let j = i + 1; j < activeDrones.length; j += 1) {
      const b = activeDrones[j];
      if (a.laneKey === b.laneKey) continue;

      const dx = b.x - a.x;
      const dy = b.y - a.y;
      const dz = b.z - a.z;
      const horizDist = Math.hypot(dx, dz);
      const vertDist = Math.abs(dy);
      const distance = Math.hypot(horizDist, vertDist);

      if (minDistance === null || distance < minDistance) {
        minDistance = distance;
        minPair = { a, b, horizDist, vertDist };
      }

      if (distance <= thresholds.cautionM) {
        const level = distance < thresholds.dangerM ? 'danger' : 'caution';
        proximityLinks.push({
          key: `${a.taskId}-${b.taskId}`,
          level,
          distance,
          horizDist,
          vertDist,
          taskA: a.taskId,
          taskB: b.taskId,
          labelA: a.uav || a.taskId,
          labelB: b.uav || b.taskId,
          routeIndexA: a.routeIndex,
          routeIndexB: b.routeIndex,
          fromScene: [a.x, a.y, a.z],
          toScene: [b.x, b.y, b.z],
          midScene: [(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5],
          fromLatLon: [a.lon, a.lat],
          toLatLon: [b.lon, b.lat],
          midLatLon: [(a.lat + b.lat) * 0.5, (a.lon + b.lon) * 0.5],
        });
      }
    }
  }

  return {
    time: t,
    activeDrones,
    proximityLinks,
    minDistance,
    minPair,
  };
};

/**
 * Builds the complete 4D mission schedule, vehicle Gantt lanes, minimum separation curve,
 * and closest-approach conflict markers across all routes in `routes`.
 *
 * @param {object[]} routes - `state.mission.route`
 * @param {Array<Array<{x:number,y:number,z:number,groundY?:number,rawAlt?:number}>>|null} scenePointsByRoute
 * @param {{lat:number,lng:number}|null} refOrigin
 * @param {{ simParams?: object|null, elevProfile?: object[]|null, cameraByRoute?: Array<object|null>|null }} [options]
 */
export const buildMission4DSchedule = (
  routes,
  scenePointsByRoute = null,
  refOrigin = null,
  options = {},
) => {
  const thresholds = resolveMissionSimParams(options?.simParams);
  const elevProfile = options?.elevProfile ?? null;
  const cameraByRoute = options?.cameraByRoute ?? null;
  const validEntries = [];
  const fallbackPts = buildFallbackMetricPoints(routes ?? [], refOrigin, elevProfile);

  (routes ?? []).forEach((rt, idx) => {
    const wps = rt?.wp ?? [];
    if (wps.length === 0) return;
    const supplied = scenePointsByRoute?.[idx];
    const pts =
      Array.isArray(supplied) && supplied.length === wps.length
        ? supplied.map((p, wIdx) => ({
            ...p,
            lat: Number(wps[wIdx]?.pos?.[0] ?? 0),
            lon: Number(wps[wIdx]?.pos?.[1] ?? 0),
          }))
        : fallbackPts[idx];
    validEntries.push({
      route: rt,
      routeIndex: idx,
      pts,
      cameraSpec: cameraByRoute?.[idx] ?? null,
    });
  });

  if (validEntries.length === 0) {
    return {
      tasks: [],
      lanes: [],
      totalDuration: 0,
      hasConcurrentDrones: false,
      separationSeries: [],
      encounters: [],
      overallMinDist: null,
      dangerCount: 0,
      cautionCount: 0,
      thresholds,
    };
  }

  // First pass: individual task durations (from 0)
  const draftTasks = validEntries.map(({ route, routeIndex, pts, cameraSpec }) =>
    buildScheduledTask(route, routeIndex, pts, 0, thresholds, cameraSpec),
  );
  const startTimes = safeTopologicalStartTimes(
    validEntries.map((e) => e.route),
    draftTasks.map((t) => t.duration),
  );

  // Apply topological start offsets
  const tasks = draftTasks.map((t, i) => ({
    ...t,
    startTime: startTimes[i],
    endTime: startTimes[i] + t.duration,
  }));

  const totalDuration = Math.max(1, ...tasks.map((t) => t.endTime));

  // Group tasks into vehicle Gantt lanes
  const lanesMap = new Map();
  for (const task of tasks) {
    let lane = lanesMap.get(task.laneKey);
    if (!lane) {
      lane = {
        laneKey: task.laneKey,
        label: task.laneLabel,
        uav: task.uav,
        color: task.color,
        tasks: [],
      };
      lanesMap.set(task.laneKey, lane);
    }
    lane.tasks.push(task);
  }
  const lanes = [...lanesMap.values()];

  const schedule = {
    tasks,
    lanes,
    totalDuration,
    hasConcurrentDrones: false,
    separationSeries: [],
    encounters: [],
    overallMinDist: null,
    dangerCount: 0,
    cautionCount: 0,
    thresholds,
  };

  if (lanes.length < 2) return schedule;

  // Collect regular sample instants + exact waypoint arrival/departure timestamps
  // + exact analytical closest-approach instants t* between concurrent linear segments
  // so high-speed crossings are never stepped over on long missions.
  const dt = Math.min(2.0, Math.max(0.4, totalDuration / 240));
  const stampSet = new Set([0, totalDuration]);
  for (let t = 0; t < totalDuration; t += dt) {
    stampSet.add(Math.round(t * 100) / 100);
  }

  // Extract piecewise-linear motion intervals [t0, t1] (both holds and flight legs) per task
  const piecesByTask = tasks.map((task) => {
    const pieces = [];
    for (let k = 0; k < task.wpCount; k += 1) {
      const tArr = task.startTime + task.arrive[k];
      const tDep = task.startTime + task.depart[k];
      stampSet.add(Math.round(tArr * 100) / 100);
      stampSet.add(Math.round(tDep * 100) / 100);
      const p = task.points[k];
      if (tDep > tArr + 1e-4) {
        pieces.push({ t0: tArr, t1: tDep, p0: p, vx: 0, vy: 0, vz: 0 });
      }
      if (k < task.wpCount - 1) {
        const tNext = task.startTime + task.arrive[k + 1];
        const dur = tNext - tDep;
        if (dur > 1e-4) {
          const pn = task.points[k + 1];
          pieces.push({
            t0: tDep,
            t1: tNext,
            p0: p,
            vx: (pn.x - p.x) / dur,
            vy: (pn.y - p.y) / dur,
            vz: (pn.z - p.z) / dur,
          });
        }
      }
    }
    return pieces;
  });

  for (let i = 0; i < tasks.length; i += 1) {
    for (let j = i + 1; j < tasks.length; j += 1) {
      if (tasks[i].laneKey === tasks[j].laneKey) continue;
      if (tasks[i].endTime < tasks[j].startTime || tasks[j].endTime < tasks[i].startTime) continue;
      for (const a of piecesByTask[i]) {
        for (const b of piecesByTask[j]) {
          const lo = Math.max(a.t0, b.t0);
          const hi = Math.min(a.t1, b.t1);
          if (hi <= lo) continue;
          const ax = a.p0.x + a.vx * (lo - a.t0);
          const ay = a.p0.y + a.vy * (lo - a.t0);
          const az = a.p0.z + a.vz * (lo - a.t0);
          const bx = b.p0.x + b.vx * (lo - b.t0);
          const by = b.p0.y + b.vy * (lo - b.t0);
          const bz = b.p0.z + b.vz * (lo - b.t0);
          const dx = ax - bx;
          const dy = ay - by;
          const dz = az - bz;
          const dvx = a.vx - b.vx;
          const dvy = a.vy - b.vy;
          const dvz = a.vz - b.vz;
          const dvSq = dvx * dvx + dvy * dvy + dvz * dvz;
          if (dvSq > 1e-6) {
            const uStar = Math.max(0, Math.min(hi - lo, -(dx * dvx + dy * dvy + dz * dvz) / dvSq));
            stampSet.add(Math.round((lo + uStar) * 100) / 100);
          }
        }
      }
    }
  }

  const timestamps = [...stampSet]
    .filter((t) => t >= 0 && t <= totalDuration)
    .sort((a, b) => a - b);

  const series = [];
  let overallMinDist = null;
  let hasConcurrent = false;

  // Track continuous close-encounter windows per pair `laneKeyA|laneKeyB`
  const openWindows = new Map();
  const rawEncounters = [];

  for (const t of timestamps) {
    const snap = sampleMission4DAtTime(schedule, t);
    if (snap.activeDrones.length >= 2) hasConcurrent = true;

    if (snap.minDistance !== null) {
      if (overallMinDist === null || snap.minDistance < overallMinDist) {
        overallMinDist = snap.minDistance;
      }
      const pair = snap.minPair;
      series.push({
        t,
        minDist: Math.round(snap.minDistance * 10) / 10,
        pairLabel: `${pair.a.uav || pair.a.taskId} ↔ ${pair.b.uav || pair.b.taskId}`,
        horizDist: Math.round(pair.horizDist * 10) / 10,
        vertDist: Math.round(pair.vertDist * 10) / 10,
      });
    } else {
      series.push({ t, minDist: null, pairLabel: null });
    }

    // Update open proximity encounter windows for every pair within SPATIAL_CAUTION_M
    const activePairKeys = new Set();
    for (const link of snap.proximityLinks) {
      const pairKey =
        link.labelA < link.labelB
          ? `${link.labelA}|${link.labelB}`
          : `${link.labelB}|${link.labelA}`;
      activePairKeys.add(pairKey);

      const existing = openWindows.get(pairKey);
      if (!existing) {
        openWindows.set(pairKey, {
          pairKey,
          startTime: t,
          endTime: t,
          peakTime: t,
          minDist: link.distance,
          horizDist: link.horizDist,
          vertDist: link.vertDist,
          level: link.level,
          labelA: link.labelA,
          labelB: link.labelB,
          taskA: link.taskA,
          taskB: link.taskB,
          routeIndexA: link.routeIndexA,
          routeIndexB: link.routeIndexB,
          midScene: link.midScene,
          midLatLon: link.midLatLon,
        });
      } else {
        existing.endTime = t;
        if (link.distance < existing.minDist) {
          existing.minDist = link.distance;
          existing.horizDist = link.horizDist;
          existing.vertDist = link.vertDist;
          existing.peakTime = t;
          existing.level = link.level;
          existing.taskA = link.taskA;
          existing.taskB = link.taskB;
          existing.routeIndexA = link.routeIndexA;
          existing.routeIndexB = link.routeIndexB;
          existing.midScene = link.midScene;
          existing.midLatLon = link.midLatLon;
        }
      }
    }

    for (const [pairKey, win] of openWindows.entries()) {
      if (!activePairKeys.has(pairKey)) {
        rawEncounters.push(win);
        openWindows.delete(pairKey);
      }
    }
  }

  for (const win of openWindows.values()) {
    rawEncounters.push(win);
  }

  rawEncounters.sort((a, b) => a.minDist - b.minDist || a.peakTime - b.peakTime);

  const encounters = rawEncounters.map((enc, idx) => ({
    ...enc,
    id: `enc-${idx}-${enc.pairKey}`,
  }));

  schedule.hasConcurrentDrones = hasConcurrent;
  schedule.separationSeries = series;
  schedule.encounters = encounters;
  schedule.overallMinDist = overallMinDist;
  schedule.dangerCount = encounters.filter((e) => e.level === 'danger').length;
  schedule.cautionCount = encounters.filter((e) => e.level === 'caution').length;

  return schedule;
};

/**
 * Global mission timestamp when `routeIndex` arrives at `wpIndex`.
 */
export const globalTimeOfWaypoint = (schedule, routeIndex, wpIndex) => {
  const task = schedule?.tasks?.find((t) => t.routeIndex === routeIndex);
  if (!task) return 0;
  const clampedIdx = Math.max(0, Math.min(wpIndex, task.arrive.length - 1));
  return task.startTime + (task.arrive[clampedIdx] ?? 0);
};
