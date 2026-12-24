// Pure speed-profile & batch speed-transform helpers for the mission editor.
// Zero React/Redux imports so it can be unit-tested directly from server/test/client/.

export const DEFAULT_MIN_SPEED = 0.5;
export const DEFAULT_MAX_SPEED = 15;
export const DEFAULT_IDLE_SPEED = 3;

export const WAYPOINT_TYPES = [
  { value: 'takeoff', label: 'Takeoff', short: 'takeoff', color: 'success' },
  { value: 'transit', label: 'Transit', short: 'transit', color: 'default' },
  { value: 'inspection', label: 'Inspection', short: 'insp.', color: 'info' },
  { value: 'landing', label: 'Landing', short: 'landing', color: 'warning' },
];

const EARTH_RADIUS_M = 6371000;

const haversine2D = (lat1, lon1, lat2, lon2) => {
  const toRad = (deg) => (deg * Math.PI) / 180;
  const dLat = toRad(lat2 - lat1);
  const dLon = toRad(lon2 - lon1);
  const a =
    Math.sin(dLat / 2) ** 2 +
    Math.cos(toRad(lat1)) * Math.cos(toRad(lat2)) * Math.sin(dLon / 2) ** 2;
  return EARTH_RADIUS_M * 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
};

const haversine3D = (p1, p2) => {
  const horiz = haversine2D(p1[0], p1[1], p2[0], p2[1]);
  const dz = (p2[2] ?? 0) - (p1[2] ?? 0);
  return Math.hypot(horiz, dz);
};

/** Round speed to 2 decimal places so floating-point noise never leaks into inputs/JSON. */
export const roundSpeed = (v) => Math.round(v * 100) / 100;

/** Effective cruising speed of a route (falls back to DEFAULT_IDLE_SPEED when unset). */
export const routeIdleSpeed = (route) => {
  const raw = route?.attributes?.idle_vel;
  if (raw == null || raw === '') return DEFAULT_IDLE_SPEED;
  const n = Number(raw);
  return Number.isFinite(n) ? n : DEFAULT_IDLE_SPEED;
};

/**
 * Upper speed limit for a route's legs: the minimum of the route's `max_vel` (if set)
 * and the catalog/model ceiling (`catalogMax`, if provided).
 */
export const routeMaxSpeed = (route, catalogMax = null) => {
  const candidates = [];
  const rawMax = route?.attributes?.max_vel;
  if (rawMax != null && rawMax !== '') {
    const n = Number(rawMax);
    if (Number.isFinite(n) && n > 0) candidates.push(n);
  }
  if (catalogMax != null && Number.isFinite(Number(catalogMax)) && Number(catalogMax) > 0) {
    candidates.push(Number(catalogMax));
  }
  return candidates.length > 0 ? Math.min(...candidates) : DEFAULT_MAX_SPEED;
};

/** Effective speed (m/s) for a waypoint: explicit `wp.speed` if set, otherwise route's `idle_vel`. */
export const effectiveWpSpeed = (wp, idleVel) => {
  if (wp?.speed != null && wp.speed !== '') {
    const n = Number(wp.speed);
    if (Number.isFinite(n)) return n;
  }
  return idleVel;
};

/**
 * `mode_speed` values, mirror of the server's `SPEED_MODE` (missionSymbols.js): 0 IDLE (also when absent, the whole
 * route at `idle_vel`), 1 WAYPOINT (each `wp.speed`).
 */
export const SPEED_MODE = Object.freeze({ IDLE: 0, WAYPOINT: 1 });

/** True when the route flies each waypoint speed: `mode_speed` 1 (WAYPOINT). Absent is 0 (IDLE). */
export const usesWpSpeed = (route) => Number(route?.attributes?.mode_speed) === SPEED_MODE.WAYPOINT;

/** Speed (m/s) a route flies the leg arriving at `wp`: `wp.speed` only counts when the route uses it. */
export const legSpeedOf = (route, wp, idleVel = routeIdleSpeed(route)) =>
  usesWpSpeed(route) ? effectiveWpSpeed(wp, idleVel) : idleVel;

/**
 * Checks whether a speed value is invalid: non-finite, <= 0, or above `maxLimit`.
 * Returns a short reason string, or null when valid.
 */
export const speedViolation = (speed, maxLimit = null) => {
  const n = Number(speed);
  if (!Number.isFinite(n)) return 'not a number';
  if (n <= 0) return 'must be greater than 0 m/s';
  if (maxLimit != null && Number.isFinite(maxLimit) && n > maxLimit) {
    return `exceeds max speed (${maxLimit} m/s)`;
  }
  return null;
};

/**
 * Estimates travel time (seconds) of a route taking per-waypoint speeds into account.
 * For aerial vehicles, includes vertical takeoff/landing segments at `idleVel` and 3D leg
 * distance (matching MissionStats 3D distance). For surface vehicles (USV/UGV), uses 2D
 * horizontal distance with no climb/descent.
 */
export const estimateRouteFlightTime = (route, { isSurface = false } = {}) => {
  const wps = route?.wp ?? [];
  if (wps.length < 2) return 0;
  const idleVel = routeIdleSpeed(route);
  const safeSpeed = (v) => (Number.isFinite(v) && v > 0 ? v : DEFAULT_IDLE_SPEED);

  let totalTime = 0;
  if (!isSurface) {
    // Takeoff climb at WP 0 and landing descent at last WP
    const alt0 = Math.abs(Number(wps[0]?.pos?.[2]) || 0);
    const altLast = Math.abs(Number(wps[wps.length - 1]?.pos?.[2]) || 0);
    totalTime += (alt0 + altLast) / safeSpeed(idleVel);
  }

  for (let i = 1; i < wps.length; i += 1) {
    const legDist = isSurface
      ? haversine2D(wps[i - 1].pos[0], wps[i - 1].pos[1], wps[i].pos[0], wps[i].pos[1])
      : haversine3D(wps[i - 1].pos, wps[i].pos);
    const legSpeed = safeSpeed(legSpeedOf(route, wps[i], idleVel));
    totalTime += legDist / legSpeed;
  }
  return totalTime;
};

/**
 * Builds the speed profile along distance for each route (for MissionSpeedProfile chart).
 * `wp[i].speed` is the speed flown on the leg arriving at `wp[i]` (i.e. leg `wp[i-1] -> wp[i]`).
 *
 * @param {object[]} routes
 * @param {object} [routeMetaByTask] optional map `task_id -> { maxSpeed?, supportsWpSpeed? }`
 * @returns {{ routes: object[], invalidPoints: object[], minSpeed: number|null, maxSpeed: number|null, hasVariableSpeed: boolean }}
 */
export const buildSpeedProfile = (routes, routeMetaByTask = {}) => {
  const profileRoutes = [];
  const invalidPoints = [];
  let globalMin = null;
  let globalMax = null;
  let hasVariableSpeed = false;

  (routes ?? []).forEach((route, rtIdx) => {
    const wps = route?.wp ?? [];
    const meta = routeMetaByTask[route?.task_id] ?? {};
    const idleVel = routeIdleSpeed(route);
    const rawMaxVel =
      route?.attributes?.max_vel != null && Number.isFinite(Number(route.attributes.max_vel))
        ? Number(route.attributes.max_vel)
        : null;
    const maxLimit = routeMaxSpeed(route, meta.maxSpeed ?? null);
    const routeName = route?.name || route?.task_id || `Route ${rtIdx + 1}`;

    const data = [];
    let cumDist = 0;
    const legSpeeds = [];

    for (let i = 0; i < wps.length; i += 1) {
      const wp = wps[i];
      let legDist = 0;
      if (i > 0) {
        legDist = haversine2D(wps[i - 1].pos[0], wps[i - 1].pos[1], wp.pos[0], wp.pos[1]);
        cumDist += legDist;
      }
      const isOverride = usesWpSpeed(route) && wp?.speed != null && wp.speed !== '';
      const speed = legSpeedOf(route, wp, idleVel);
      const reason = speedViolation(speed, maxLimit);
      const isInvalid = reason !== null;

      if (Number.isFinite(speed)) {
        legSpeeds.push(speed);
        globalMin = globalMin === null ? speed : Math.min(globalMin, speed);
        globalMax = globalMax === null ? speed : Math.max(globalMax, speed);
      }
      if (isOverride && speed !== idleVel) {
        hasVariableSpeed = true;
      }

      const legTime = legDist > 0 && Number.isFinite(speed) && speed > 0 ? legDist / speed : 0;

      data.push({
        rt: rtIdx,
        wp: i,
        length: Math.round(cumDist),
        legDist: Math.round(legDist),
        legTime,
        speed: Number.isFinite(speed) ? speed : 0,
        invalid: isInvalid ? (Number.isFinite(speed) ? speed : 0) : null,
        invalidReason: reason,
        isOverride,
        idleVel,
        maxLimit,
      });

      if (isInvalid) {
        invalidPoints.push({
          routeIndex: rtIdx,
          route: routeName,
          wp: i,
          length: Math.round(cumDist),
          speed,
          reason,
          text: `${routeName} · WP ${i}: ${speed} m/s (${reason})`,
        });
      }
    }

    // Also flag idle_vel itself if invalid
    const idleReason = speedViolation(idleVel, maxLimit);
    if (idleReason && wps.length === 0) {
      invalidPoints.push({
        routeIndex: rtIdx,
        route: routeName,
        wp: null,
        length: 0,
        speed: idleVel,
        reason: idleReason,
        text: `${routeName} · idle_vel: ${idleVel} m/s (${idleReason})`,
      });
    }

    profileRoutes.push({
      routeIndex: rtIdx,
      taskId: route?.task_id,
      name: routeName,
      idleVel,
      maxVel: rawMaxVel,
      maxLimit,
      supportsWpSpeed: meta.supportsWpSpeed !== false,
      minSpeed: legSpeeds.length > 0 ? Math.min(...legSpeeds) : null,
      maxSpeed: legSpeeds.length > 0 ? Math.max(...legSpeeds) : null,
      data,
    });
  });

  return {
    routes: profileRoutes,
    invalidPoints,
    minSpeed: globalMin,
    maxSpeed: globalMax,
    hasVariableSpeed,
  };
};

// ─── Speed color scale for 2D map overlay ────────────────────────────────────
// Blue (slow) → Teal/Green (medium) → Amber/Orange (fast); Red for invalid (<= 0 or > maxLimit).
const SPEED_STOPS = [
  [0.0, [33, 150, 243]], // blue
  [0.35, [0, 188, 212]], // cyan
  [0.65, [76, 175, 80]], // green
  [1.0, [255, 152, 0]], // amber/orange
];

const toHex = (n) => Math.round(n).toString(16).padStart(2, '0');

export const speedColor = (speed, minSpeed, maxSpeed, maxLimit = null) => {
  if (speedViolation(speed, maxLimit) !== null) return '#d32f2f';
  const span = maxSpeed - minSpeed;
  const t = span > 0.05 ? Math.max(0, Math.min(1, (speed - minSpeed) / span)) : 0.5;
  for (let i = 1; i < SPEED_STOPS.length; i += 1) {
    const [t1, c1] = SPEED_STOPS[i - 1];
    const [t2, c2] = SPEED_STOPS[i];
    if (t <= t2) {
      const f = (t - t1) / (t2 - t1 || 1);
      const r = c1[0] + (c2[0] - c1[0]) * f;
      const g = c1[1] + (c2[1] - c1[1]) * f;
      const b = c1[2] + (c2[2] - c1[2]) * f;
      return `#${toHex(r)}${toHex(g)}${toHex(b)}`;
    }
  }
  return '#ff9800';
};

// ─── Batch speed transform (MissionTransformDialog Speed tab) ────────────────

/**
 * Computes batch speed updates without mutating `routes`.
 *
 * Operations:
 *   - `setIdleVel`: sets route `attributes.idle_vel` (clamped/validated > 0 and <= maxLimit)
 *   - `setAll`: sets `wp.speed` on all waypoints of the selected route(s)
 *   - `setRange`: sets `wp.speed` on waypoints `[fromWp, toWp]` (inclusive, 0-based)
 *   - `scale`: multiplies effective speeds by `factor` (clamped to `[minSpeed, maxLimit]`)
 *   - `clampMax`: lowers any `wp.speed` (and `idle_vel`) above `value`
 *   - `clampMin`: raises any `wp.speed` (and `idle_vel`) below `value`
 *   - `clearWpSpeeds`: removes all per-waypoint `speed` overrides
 *
 * @param {object[]} routes
 * @param {object} options
 * @param {string} options.operation
 * @param {number} [options.value]
 * @param {number} [options.routeIndex=-1] -1 = all routes
 * @param {number} [options.fromWp=0]
 * @param {number} [options.toWp]
 * @param {object} [options.routeMetaByTask={}] map `task_id -> { supportsWpSpeed, minSpeed, maxSpeed }`
 * @returns {{
 *   routeUpdates: { routeIndex: number, attributes: object }[],
 *   wpUpdates: { routeIndex: number, wpIndex: number, speed: number|null }[],
 *   affectedCount: number,
 *   skippedUnsupported: number,
 *   clampedCount: number,
 *   error: string|null,
 * }}
 */
export const computeSpeedTransform = (routes, options) => {
  const {
    operation,
    value,
    routeIndex = -1,
    fromWp = 0,
    toWp = Infinity,
    wpType = '',
    distanceOp = 'gt',
    thresholdM = 30,
    routeMetaByTask = {},
  } = options ?? {};

  const empty = (error = null) => ({
    routeUpdates: [],
    wpUpdates: [],
    affectedCount: 0,
    skippedUnsupported: 0,
    clampedCount: 0,
    error,
  });

  if (!Array.isArray(routes) || routes.length === 0) return empty();

  const needsValue = operation !== 'clearWpSpeeds';
  const numVal = Number(value);
  if (needsValue && (!Number.isFinite(numVal) || numVal <= 0)) {
    return empty('Speed must be greater than 0.');
  }

  const indices =
    routeIndex >= 0 && routeIndex < routes.length ? [routeIndex] : routes.map((_, idx) => idx);

  const routeUpdates = [];
  const wpUpdates = [];
  let skippedUnsupported = 0;
  let clampedCount = 0;

  for (const rIdx of indices) {
    const route = routes[rIdx];
    const wps = route?.wp ?? [];
    const meta = routeMetaByTask[route?.task_id] ?? {};
    const supportsWpSpeed = meta.supportsWpSpeed !== false;
    const minLimit =
      meta.minSpeed != null && Number.isFinite(meta.minSpeed) && meta.minSpeed > 0
        ? meta.minSpeed
        : DEFAULT_MIN_SPEED;
    const maxLimit = routeMaxSpeed(route, meta.maxSpeed ?? null);
    const idleVel = routeIdleSpeed(route);

    if (operation === 'setIdleVel') {
      if (numVal > maxLimit) {
        return empty(
          `Speed ${numVal} m/s exceeds max speed (${maxLimit} m/s) for ${route.name || route.task_id || `Route ${rIdx + 1}`}.`,
        );
      }
      if (numVal < minLimit) {
        return empty(`Speed must be at least ${minLimit} m/s.`);
      }
      const nextIdle = roundSpeed(numVal);
      if (route?.attributes?.idle_vel !== nextIdle) {
        routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: nextIdle } });
      }
      continue;
    }

    if (operation === 'clearWpSpeeds') {
      wps.forEach((wp, wpIdx) => {
        if (wp?.speed != null) {
          wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: null });
        }
      });
      // A route without per-WP speed support gets no mode_speed it did not have: the server would refuse it.
      const current = route?.attributes?.mode_speed;
      if ((supportsWpSpeed || current != null) && current !== SPEED_MODE.IDLE) {
        routeUpdates.push({ routeIndex: rIdx, attributes: { mode_speed: SPEED_MODE.IDLE } });
      }
      continue;
    }

    if (!supportsWpSpeed) {
      // Robots that do not support per-waypoint speed cannot receive wp.speed overrides.
      // For clampMax / clampMin / scale, we can still adjust idle_vel safely.
      if (
        operation === 'setAll' ||
        operation === 'setRange' ||
        operation === 'setByType' ||
        operation === 'setByLegDistance'
      ) {
        skippedUnsupported += 1;
        continue;
      }
      if (operation === 'clampMax' && idleVel > numVal) {
        const nextIdle = roundSpeed(Math.max(minLimit, Math.min(numVal, maxLimit)));
        routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: nextIdle } });
      } else if (operation === 'clampMin' && idleVel < numVal) {
        const nextIdle = roundSpeed(Math.min(maxLimit, Math.max(numVal, minLimit)));
        routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: nextIdle } });
      } else if (operation === 'scale') {
        const raw = idleVel * numVal;
        const clamped = roundSpeed(Math.max(minLimit, Math.min(maxLimit, raw)));
        if (clamped !== roundSpeed(raw)) clampedCount += 1;
        if (clamped !== idleVel) {
          routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: clamped } });
        }
      }
      continue;
    }

    if (
      operation === 'setAll' ||
      operation === 'setRange' ||
      operation === 'setByType' ||
      operation === 'setByLegDistance'
    ) {
      if (numVal > maxLimit) {
        return empty(
          `Speed ${numVal} m/s exceeds max speed (${maxLimit} m/s) for ${route.name || route.task_id || `Route ${rIdx + 1}`}.`,
        );
      }
      if (numVal < minLimit) {
        return empty(`Speed must be at least ${minLimit} m/s.`);
      }
      const target = roundSpeed(numVal);
      if (operation === 'setByType') {
        let matched = false;
        for (let wpIdx = 0; wpIdx < wps.length; wpIdx += 1) {
          if (wps[wpIdx]?.type === wpType) {
            matched = true;
            if (wps[wpIdx]?.speed !== target) {
              wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: target });
            }
          }
        }
        if (matched && route?.attributes?.mode_speed !== SPEED_MODE.WAYPOINT) {
          routeUpdates.push({ routeIndex: rIdx, attributes: { mode_speed: SPEED_MODE.WAYPOINT } });
        }
        continue;
      }
      if (operation === 'setByLegDistance') {
        const thresh = Number(thresholdM);
        if (!Number.isFinite(thresh) || thresh < 0) {
          return empty('Distance threshold must be 0 or greater.');
        }
        let matched = false;
        for (let wpIdx = 1; wpIdx < wps.length; wpIdx += 1) {
          const dist = haversine3D(wps[wpIdx - 1].pos, wps[wpIdx].pos);
          const hit = distanceOp === 'lte' ? dist <= thresh : dist > thresh;
          if (hit) {
            matched = true;
            if (wps[wpIdx]?.speed !== target) {
              wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: target });
            }
          }
        }
        if (matched && route?.attributes?.mode_speed !== SPEED_MODE.WAYPOINT) {
          routeUpdates.push({ routeIndex: rIdx, attributes: { mode_speed: SPEED_MODE.WAYPOINT } });
        }
        continue;
      }
      const start = operation === 'setRange' ? Math.max(0, Math.floor(fromWp)) : 0;
      const end =
        operation === 'setRange' ? Math.min(wps.length - 1, Math.floor(toWp)) : wps.length - 1;
      for (let wpIdx = start; wpIdx <= end; wpIdx += 1) {
        if (wps[wpIdx]?.speed !== target) {
          wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: target });
        }
      }
      if (start <= end && route?.attributes?.mode_speed !== SPEED_MODE.WAYPOINT) {
        routeUpdates.push({ routeIndex: rIdx, attributes: { mode_speed: SPEED_MODE.WAYPOINT } });
      }
      continue;
    }

    if (operation === 'scale') {
      const nextIdleRaw = idleVel * numVal;
      const nextIdle = roundSpeed(Math.max(minLimit, Math.min(maxLimit, nextIdleRaw)));
      if (nextIdle !== roundSpeed(nextIdleRaw)) clampedCount += 1;
      if (nextIdle !== idleVel) {
        routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: nextIdle } });
      }
      wps.forEach((wp, wpIdx) => {
        if (wp?.speed == null) return;
        const raw = Number(wp.speed) * numVal;
        const clamped = roundSpeed(Math.max(minLimit, Math.min(maxLimit, raw)));
        if (clamped !== roundSpeed(raw)) clampedCount += 1;
        if (clamped !== wp.speed) {
          wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: clamped });
        }
      });
      continue;
    }

    if (operation === 'clampMax') {
      const cap = Math.min(numVal, maxLimit);
      if (cap < minLimit) {
        return empty(`Max speed ceiling must be at least ${minLimit} m/s.`);
      }
      if (idleVel > cap) {
        routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: roundSpeed(cap) } });
      }
      wps.forEach((wp, wpIdx) => {
        if (wp?.speed != null && Number(wp.speed) > cap) {
          wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: roundSpeed(cap) });
        }
      });
      continue;
    }

    if (operation === 'clampMin') {
      if (numVal > maxLimit) {
        return empty(
          `Min speed floor ${numVal} m/s exceeds max speed (${maxLimit} m/s) for ${route.name || route.task_id || `Route ${rIdx + 1}`}.`,
        );
      }
      const floor = Math.max(numVal, minLimit);
      if (idleVel < floor) {
        routeUpdates.push({ routeIndex: rIdx, attributes: { idle_vel: roundSpeed(floor) } });
      }
      wps.forEach((wp, wpIdx) => {
        if (wp?.speed != null && Number(wp.speed) < floor) {
          wpUpdates.push({ routeIndex: rIdx, wpIndex: wpIdx, speed: roundSpeed(floor) });
        }
      });
    }
  }

  return {
    routeUpdates,
    wpUpdates,
    affectedCount: routeUpdates.length + wpUpdates.length,
    skippedUnsupported,
    clampedCount,
    error: null,
  };
};
