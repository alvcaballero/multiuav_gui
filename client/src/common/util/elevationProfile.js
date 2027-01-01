// The elevation profile of the mission editor (POST /api/map/elevation, MissionElevation.jsx), made of what the
// server measured once: the ground of every sample (`terrain_elevation`, null where it does not know), the height the
// route asks at it (`h`, interpolated between waypoints) and, per route, the ground of its takeoff point and what its
// heights mean. From those, the absolute flight height and the clearance over the ground are derived here, so a
// waypoint height that changes is redone with no new terrain request. The clearance rule is the mission
// validator's (server/models/mission/missionSafety.js): flight height - ground, under the minimum is a problem.
// Pure, so it is tested from server/test (the client has no runner): test-elevation-profile-client.js.

const AMSL = 'amsl';

/** Maximum height over the ground (AGL), in meters, above which samples are flagged as high altitude. */
export const MAX_ALTITUDE_AGL_M = 120;

// What makes the ground of a route's takeoff point (and so its absolute heights) differ: when it changes the profile
// has to be asked again even if no waypoint moved.
export const routeMetaKey = (route, isSurface = false) =>
  JSON.stringify([
    route.task_id ?? null,
    route.depends_on ?? [],
    route.uav ?? null,
    route.altitude_ref ?? null,
    route.attributes?.mode_landing ?? null,
    Boolean(isSurface),
  ]);

// What the server needs per route to place its takeoff point and read its heights
export const routeMeta = (route) => ({
  task_id: route.task_id,
  depends_on: route.depends_on,
  device: route.uav,
  altitude_ref: route.altitude_ref,
  mode_landing: route.attributes?.mode_landing,
});

// The routes in the order of the task graph; the order of the list while the graph is not a valid one (mid-edit)
const graphOrder = (routes) => {
  const listed = routes.map((_, i) => i);
  const ids = routes.map((rt) => rt.task_id);
  if (new Set(ids).size !== ids.length || ids.some((id) => typeof id !== 'string')) return listed;
  const done = new Set();
  const order = [];
  while (order.length < routes.length) {
    const ready = listed.filter(
      (i) => !done.has(ids[i]) && (routes[i].depends_on ?? []).every((id) => done.has(id)),
    );
    if (ready.length === 0) return listed;
    ready.forEach((i) => done.add(ids[i]));
    order.push(...ready);
  }
  return order;
};

// Where the vehicle ends the task: `mode_landing` 1 goes back to its takeoff, 3 to the first waypoint
const landingOf = ({ wp, attributes }, takeoff) => {
  const mode = Number(attributes?.mode_landing);
  if (mode === 1) return takeoff;
  return (mode === 3 ? wp[0] : wp[wp.length - 1]).pos;
};

/**
 * For each route, the place whose ground its relative heights are over: its first waypoint or, when its vehicle flew
 * another task before, where that one left it. The server's rule (`takeoffsInOrder`, missionSafety.js), and never
 * where the vehicle is now: a plan always gives the same heights.
 * @param {{ task_id?: string, depends_on?: string[], uav?: string, attributes?: object, wp: object[] }[]} routes
 * @returns {(number[]|null)[]} `[lat, lng, …]`, null for a route with no waypoints
 */
export const takeoffPlaces = (routes) => {
  const places = routes.map((rt) => rt.wp?.[0]?.pos ?? null);
  const next = new Map(); // vehicle → where its next task takes off
  for (const i of graphOrder(routes)) {
    const { uav } = routes[i];
    if (!uav || places[i] === null) continue;
    places[i] = next.get(uav) ?? places[i];
    next.set(uav, landingOf(routes[i], places[i]));
  }
  return places;
};

// The route's heights, one per waypoint, from the editor's route (`wp[].pos[2]`)
export const altitudesOf = (route) => route.wp.map((wp) => wp.pos[2]);

const heightAt = (point, altitudes) => {
  if (point.wp !== undefined) return altitudes[point.wp] ?? point.h;
  const from = altitudes[point.seg];
  const to = altitudes[point.seg + 1];
  return Number.isFinite(from) && Number.isFinite(to) ? from + (to - from) * point.f : point.h;
};

/**
 * One route of the profile with its derived fields, for the heights `altitudes` (what the editor holds now).
 * @param {{ data: object[], altitudeRef: string, homeElevation: number|null, minClearance: number, maxAltitude?: number }} item
 * @param {number[]} altitudes
 * @returns {object[]} the points, with `h`, `flight` (absolute, null without the takeoff ground), `clearance` (null
 *   where the ground or the flight height is not known), `low` (the flight height where the clearance is under the
 *   minimum, else null: the series the chart draws in red) and `high` (the flight height where the clearance is above
 *   the maximum AGL altitude, else null: the series the chart draws in amber). A waypoint also gets `uav` and
 *   `uavheight`.
 */
export const deriveRoute = (item, altitudes) => {
  const maxAltitude = item.maxAltitude ?? MAX_ALTITUDE_AGL_M;
  return item.data.map((point) => {
    const h = heightAt(point, altitudes);
    if (item.isSurface) {
      // Surface vehicles (USV / UGV) travel on the terrain/water surface: anchor waypoints to
      // terrain_elevation when available (hills/slopes for UGV), falling back to 0 m (sea level /
      // flat surface) where the DEM has no data (open water for USV) so the route line and
      // waypoints are always visible on the chart without aerial clearance warnings.
      const elevation = point.terrain_elevation !== null ? Number(point.terrain_elevation) : 0;
      const derived = {
        ...point,
        h,
        flight: elevation,
        clearance: null,
        low: null,
        high: null,
        surface: true,
      };
      if (point.wp !== undefined) {
        derived.uav = h;
        derived.uavheight = elevation.toFixed(1);
      }
      return derived;
    }
    const flight =
      item.altitudeRef === AMSL ? h : item.homeElevation === null ? null : h + item.homeElevation;
    const clearance =
      flight === null || point.terrain_elevation === null ? null : flight - point.terrain_elevation;
    const derived = {
      ...point,
      h,
      flight,
      clearance,
      low: clearance !== null && clearance < item.minClearance ? flight : null,
      high: clearance !== null && clearance > maxAltitude ? flight : null,
    };
    if (point.wp !== undefined) {
      derived.uav = h;
      derived.uavheight = flight === null ? null : flight.toFixed(1);
    }
    return derived;
  });
};

// A route of the profile as the chart keeps it: what the server measured plus what is derived from it
export const profileItem = (
  {
    name,
    color,
    data,
    summary,
    minClearance,
    maxAltitude = MAX_ALTITUDE_AGL_M,
    metaKey,
    isSurface = false,
  },
  altitudes,
) => {
  const item = {
    name,
    color,
    data,
    altitudeRef: summary.altitudeRef,
    homeElevation: summary.homeElevation,
    minClearance,
    maxAltitude,
    metaKey,
    isSurface,
  };
  return { ...item, data: deriveRoute(item, altitudes) };
};

/**
 * The profile again for the heights the editor holds now, or null when nothing changed (the point is to not
 * touch the store for nothing).
 * @param {object[]} profile items of `profileItem`
 * @param {number[][]} altitudes one list per route
 */
export const retargetProfile = (profile, altitudes) => {
  let changed = false;
  const updated = profile.map((item, i) => {
    const heights = altitudes[i];
    if (!heights) return item;
    const stored = item.data.filter((p) => p.wp !== undefined).map((p) => p.h);
    if (stored.length === heights.length && stored.every((h, j) => h === heights[j])) return item;
    changed = true;
    return { ...item, data: deriveRoute(item, heights) };
  });
  return changed ? updated : null;
};

// True when the profile no longer says what the routes are: another count, or a route whose device, dependencies or
// height reference changed (they move the takeoff ground the heights are measured from).
export const hasMetaChanged = (profile, metaKeys) =>
  profile.length !== metaKeys.length || profile.some((item, i) => item.metaKey !== metaKeys[i]);

// ─── Ground that is not known ────────────────────────────────────────────────

const lacksTakeoffGround = (item) =>
  !item.isSurface && item.altitudeRef !== AMSL && item.homeElevation === null;

/**
 * The routes with the heights the chart draws: `plotGround`, `plotLine` (the flight at every sample), `plotFlight`
 * (only at the waypoints), `plotLow` and `plotHigh`, null where there is nothing to draw. They are over the sea,
 * unless the takeoff ground of one of these routes is not known: its heights cannot be put over the sea, so ALL of
 * them go over their own takeoff point (`overTakeoff`), which is what the plan says and needs no ground. A made-up
 * ground is never drawn. The measured fields (`terrain_elevation`, `clearance`...) are left as they are.
 * @param {object[]} items of `profileItem`
 * @returns {{ overTakeoff: boolean, routes: object[], notDrawn: string[] }} `notDrawn`: the routes with no place on
 *   that axis (heights over the sea from a takeoff whose ground is not known)
 */
export const plotProfile = (items) => {
  const overTakeoff = items.some(lacksTakeoffGround);
  const routes = items.map((item) => {
    const base = overTakeoff ? item.homeElevation : 0;
    const place = (height) =>
      height === null || height === undefined || base === null ? null : height - base;
    const lineAt = (point) => {
      if (lacksTakeoffGround(item)) return point.h;
      // a surface vehicle is drawn on its ground; with none, on the axis' zero
      if (item.isSurface && (base === null || point.terrain_elevation === null)) return 0;
      return place(point.flight);
    };
    const data = item.data.map((point) => {
      const line = lineAt(point);
      return {
        ...point,
        plotGround: place(point.terrain_elevation),
        plotLine: line,
        plotFlight: point.wp !== undefined ? line : null,
        plotLow: place(point.low),
        plotHigh: place(point.high),
      };
    });
    return { ...item, data };
  });
  const notDrawn = routes
    .filter(({ data }) => data.length > 0 && data.every((p) => p.plotLine === null))
    .map(({ name }) => name);
  return { overTakeoff, routes, notDrawn };
};

/**
 * The stretches of the distance axis where some route has no ground drawn, joined where they overlap: each goes from
 * the last sample with ground to the next one.
 * @param {object[]} routes of `plotProfile`
 * @returns {[number, number][]}
 */
export const unknownGroundRanges = (routes) => {
  const ranges = routes.flatMap(({ data }) => {
    const found = [];
    let from = null;
    data.forEach((point, i) => {
      if (point.plotGround === null) {
        from ??= data[i - 1]?.length ?? point.length;
      } else if (from !== null) {
        found.push([from, point.length]);
        from = null;
      }
    });
    if (from !== null) found.push([from, data[data.length - 1].length]);
    return found;
  });
  const joined = [];
  for (const [from, to] of ranges.filter(([a, b]) => b > a).sort((a, b) => a[0] - b[0])) {
    const last = joined[joined.length - 1];
    if (last && from <= last[1]) last[1] = Math.max(last[1], to);
    else joined.push([from, to]);
  }
  return joined;
};

/**
 * What of the profile could not be measured, so its clearance was not checked.
 * @returns {{ unknown: number, total: number, takeoffs: string[] }} samples with no ground, all of them, and the
 *   routes whose takeoff ground is not known
 */
export const terrainGaps = (profile) => {
  const points = profile.flatMap((item) => item.data);
  return {
    unknown: points.filter((p) => p.terrain_elevation === null).length,
    total: points.length,
    takeoffs: profile.filter(lacksTakeoffGround).map((item) => item.name),
  };
};

/**
 * The samples under their minimum clearance, the tightest first, each one said where it is: the route, the waypoint
 * (or the two it lies between, counted from 1 like the validator's messages) and how far along the route.
 * @returns {{ route: string, where: string, length: number, clearance: number, text: string }[]}
 */
export const lowClearancePoints = (profile) =>
  profile
    .flatMap((item) =>
      item.data
        .filter((p) => p.low !== null && p.low !== undefined)
        .map((p) => {
          const where = p.wp !== undefined ? `wp ${p.wp + 1}` : `wp ${p.seg + 1}→${p.seg + 2}`;
          const height =
            p.clearance < 0
              ? `${(-p.clearance).toFixed(1)} m inside the terrain`
              : `${p.clearance.toFixed(1)} m above the terrain`;
          return {
            route: item.name,
            where,
            length: p.length,
            clearance: p.clearance,
            text: `${item.name} · ${where} · at ${p.length} m: ${height}`,
          };
        }),
    )
    .sort((a, b) => a.clearance - b.clearance);

/**
 * The samples above the maximum AGL altitude, the highest first, each one said where it is: the route, the waypoint
 * (or the two it lies between, counted from 1) and how far along the route.
 * @returns {{ route: string, where: string, length: number, clearance: number, text: string }[]}
 */
export const highAltitudePoints = (profile) =>
  profile
    .flatMap((item) =>
      item.data
        .filter((p) => p.high !== null && p.high !== undefined)
        .map((p) => {
          const where = p.wp !== undefined ? `wp ${p.wp + 1}` : `wp ${p.seg + 1}→${p.seg + 2}`;
          const height = `${p.clearance.toFixed(1)} m above the terrain`;
          return {
            route: item.name,
            where,
            length: p.length,
            clearance: p.clearance,
            text: `${item.name} · ${where} · at ${p.length} m: ${height}`,
          };
        }),
    )
    .sort((a, b) => b.clearance - a.clearance);

// ─── Zoom on the distance axis ───────────────────────────────────────────────

// Narrower than this (m) a drag is a click, not a zoom: 25 m is the sample spacing, nothing finer is drawn
export const MIN_ZOOM_SPAN_M = 25;

/**
 * The window a drag from `from` to `to` (distances along the route, either order) asks for, or null when it is too
 * narrow to be a zoom (a click) or not a number.
 * @returns {[number, number]|null}
 */
export const zoomRange = (from, to) => {
  if (!Number.isFinite(from) || !Number.isFinite(to)) return null;
  const left = Math.min(from, to);
  const right = Math.max(from, to);
  return right - left < MIN_ZOOM_SPAN_M ? null : [left, right];
};

/** The samples inside the window (all of them without one): what the vertical scale must fit. */
export const inRange = (points, range) =>
  range ? points.filter((p) => p.length >= range[0] && p.length <= range[1]) : points;

const NICE_Y_STEPS = [1, 2, 5, 10, 20, 25, 50, 100, 200, 250, 500, 1000];

/**
 * Computes Y-axis domain (tight around the data with small padding) and evenly spaced ticks
 * anchored at `anchorGround` (when finite), so a horizontal grid line aligns with the WP 0
 * ground elevation and a secondary relative Y-axis shows clean multiples of `step` around `0 m`.
 * @returns {{ domain: [number, number], ticks: number[] | undefined }}
 */
export const buildElevationYAxis = (minValue, maxValue, range, anchorGround) => {
  const pad = Math.max((range || 10) * 0.08, 2);
  const rawMin = minValue - pad;
  const rawMax = maxValue + pad;

  if (!Number.isFinite(anchorGround)) {
    return { domain: [rawMin, rawMax], ticks: undefined };
  }

  const span = Math.max(rawMax - rawMin, 1);
  const step = NICE_Y_STEPS.find((s) => span / s <= 6) ?? Math.ceil(span / 5);
  const kMin = Math.ceil((rawMin - anchorGround) / step);
  const kMax = Math.floor((rawMax - anchorGround) / step);
  const ticks = [];
  for (let k = kMin; k <= kMax; k += 1) {
    ticks.push(Math.round((anchorGround + k * step) * 100) / 100);
  }
  return { domain: [rawMin, rawMax], ticks };
};

// How many samples fly under their minimum clearance, in all the routes of the profile
export const lowClearanceCount = (profile) =>
  profile.reduce(
    (sum, item) => sum + item.data.filter((p) => p.low !== null && p.low !== undefined).length,
    0,
  );

// How many samples fly above the maximum AGL altitude, in all the routes of the profile
export const highAltitudeCount = (profile) =>
  profile.reduce(
    (sum, item) => sum + item.data.filter((p) => p.high !== null && p.high !== undefined).length,
    0,
  );

// ─── Batch altitude transforms (MissionTransformDialog) ──────────────────────

const roundAltitude = (value) => Math.round(value * 10) / 10;
const TERRAIN_INSERT_TOLERANCE_M = 0.5;

export const isAglAltitudeOp = (operation) =>
  operation === 'minAgl' ||
  operation === 'maxAgl' ||
  operation === 'setAgl' ||
  operation === 'insertTerrainWps';

export const supportsSlopeLimit = (operation) =>
  operation === 'setAgl' || operation === 'minAgl' || operation === 'insertTerrainWps';

/**
 * Enforces a maximum climb/descent angle (in degrees) across an ordered list of
 * `{ length, flight }` nodes by raising nodes that would otherwise require a steeper
 * climb or descent (never lowers any node, so terrain clearance is always preserved).
 */
const applySlopeLimit = (nodes, maxSlopeDeg) => {
  if (!Number.isFinite(maxSlopeDeg) || maxSlopeDeg <= 0 || maxSlopeDeg >= 90) return;
  const maxSlope = Math.tan((maxSlopeDeg * Math.PI) / 180);

  // Forward pass: limit descent rate (e.g. dropping off a cliff)
  for (let i = 1; i < nodes.length; i += 1) {
    const prev = nodes[i - 1];
    const curr = nodes[i];
    if (prev.flight === null || curr.flight === null) continue;
    if (!Number.isFinite(prev.length) || !Number.isFinite(curr.length)) continue;
    const dist = Math.max(0, curr.length - prev.length);
    const minFlight = prev.flight - dist * maxSlope;
    if (curr.flight < minFlight) curr.flight = minFlight;
  }

  // Backward pass: limit climb rate (e.g. approaching a cliff)
  for (let i = nodes.length - 2; i >= 0; i -= 1) {
    const curr = nodes[i];
    const next = nodes[i + 1];
    if (curr.flight === null || next.flight === null) continue;
    if (!Number.isFinite(curr.length) || !Number.isFinite(next.length)) continue;
    const dist = Math.max(0, next.length - curr.length);
    const minFlight = next.flight - dist * maxSlope;
    if (curr.flight < minFlight) curr.flight = minFlight;
  }
};

/**
 * Recursively inserts the minimal intermediate waypoints from `samples` so the straight-line
 * flight between `left` and `right` stays at least `minAgl` meters above every terrain sample.
 */
const collectTerrainInsertions = (left, right, samples, minAgl) => {
  if (samples.length === 0) return [];
  const span = right.length - left.length;
  if (span <= 0) return [];

  let worstIdx = -1;
  let worstDeficit = TERRAIN_INSERT_TOLERANCE_M;

  for (let i = 0; i < samples.length; i += 1) {
    const sample = samples[i];
    if (sample.terrain_elevation === null || sample.terrain_elevation === undefined) continue;
    const t = (sample.length - left.length) / span;
    const lineFlight = left.flight + (right.flight - left.flight) * t;
    const requiredFlight = sample.terrain_elevation + minAgl;
    const deficit = requiredFlight - lineFlight;
    if (deficit > worstDeficit) {
      worstDeficit = deficit;
      worstIdx = i;
    }
  }

  if (worstIdx === -1) return [];

  const chosen = samples[worstIdx];
  const inserted = {
    isNew: true,
    lat: chosen.lat,
    lng: chosen.lng,
    length: chosen.length,
    flight: chosen.terrain_elevation + minAgl,
  };

  const leftInserted = collectTerrainInsertions(left, inserted, samples.slice(0, worstIdx), minAgl);
  const rightInserted = collectTerrainInsertions(
    inserted,
    right,
    samples.slice(worstIdx + 1),
    minAgl,
  );
  return [...leftInserted, inserted, ...rightInserted];
};

/**
 * Computes waypoint altitude updates (and optional intermediate waypoint insertions) for batch
 * altitude transforms without mutating state.
 * Operations:
 * - 'min': raise WPs with altitude < value to value
 * - 'max': lower WPs with altitude > value to value
 * - 'set': set all WPs to value
 * - 'offset': shift all WPs by +value
 * - 'minAgl': raise WPs whose AGL clearance < value so clearance becomes value (optional maxSlopeDeg)
 * - 'maxAgl': lower WPs whose AGL clearance > value so clearance becomes value
 * - 'setAgl': set all WPs to constant AGL clearance = value (terrain follow, optional maxSlopeDeg)
 * - 'insertTerrainWps': ensure WPs and intermediate legs clear the terrain by at least `value` m AGL,
 *   inserting minimal intermediate waypoints where hills/terrain protrude (optional maxSlopeDeg)
 *
 * @param {object[]} routes state.mission.route
 * @param {object[]} elevProfile state.mission.elevation.profile
 * @param {{ operation: string, value: number, routeIndex?: number, maxSlopeDeg?: number|null }} options
 */
export const computeAltitudeTransform = (
  routes,
  elevProfile,
  { operation, value, routeIndex = -1, maxSlopeDeg = null },
) => {
  const updates = [];
  const routeWaypoints = [];
  let insertedCount = 0;
  let modifiedCount = 0;
  let skippedNoTerrain = 0;
  let totalWaypoints = 0;

  if (!Array.isArray(routes) || !Number.isFinite(value)) {
    return {
      updates,
      routeWaypoints,
      insertedCount: 0,
      modifiedCount: 0,
      affectedCount: 0,
      skippedNoTerrain: 0,
      totalWaypoints: 0,
    };
  }

  const targetIndices =
    routeIndex >= 0 && routeIndex < routes.length ? [routeIndex] : routes.map((_, idx) => idx);

  const needsAgl = isAglAltitudeOp(operation);
  const useSlope = supportsSlopeLimit(operation) && Number.isFinite(maxSlopeDeg) && maxSlopeDeg > 0;

  for (const rIdx of targetIndices) {
    const route = routes[rIdx];
    const wps = route?.wp ?? [];
    totalWaypoints += wps.length;

    const profileItemForRoute = elevProfile?.[rIdx];
    const isAmsl = profileItemForRoute?.altitudeRef === AMSL;
    const homeElev = profileItemForRoute?.homeElevation;
    const profileData = profileItemForRoute?.data ?? [];

    if (operation === 'insertTerrainWps') {
      const wpPoints = new Map(profileData.filter((p) => p.wp !== undefined).map((p) => [p.wp, p]));

      const existingNodes = wps.map((wp, wpIdx) => {
        const currentAlt = Number(wp?.pos?.[2]);
        const point = wpPoints.get(wpIdx);
        const terrain = point?.terrain_elevation;
        const baseFlight = !Number.isFinite(currentAlt)
          ? null
          : isAmsl
            ? currentAlt
            : homeElev !== null && homeElev !== undefined
              ? currentAlt + homeElev
              : null;
        const hasTerrain = baseFlight !== null && terrain !== null && terrain !== undefined;
        if (!hasTerrain) skippedNoTerrain += 1;
        const flight = hasTerrain ? Math.max(baseFlight, terrain + value) : baseFlight;
        return {
          isNew: false,
          wpIdx,
          wp,
          currentAlt,
          length: point?.length ?? null,
          flight,
          hasTerrain,
        };
      });

      const expanded = [];
      for (let k = 0; k < existingNodes.length; k += 1) {
        const curr = existingNodes[k];
        expanded.push(curr);
        if (k === existingNodes.length - 1) break;
        const next = existingNodes[k + 1];
        if (
          curr.flight !== null &&
          next.flight !== null &&
          Number.isFinite(curr.length) &&
          Number.isFinite(next.length)
        ) {
          const segSamples = profileData.filter(
            (p) => p.seg === k && p.wp === undefined && p.terrain_elevation !== null,
          );
          const inserted = collectTerrainInsertions(curr, next, segSamples, value);
          expanded.push(...inserted);
        }
      }

      if (useSlope) {
        applySlopeLimit(expanded, maxSlopeDeg);
      }

      let routeInserted = 0;
      let routeModified = 0;
      const newWps = expanded.map((node) => {
        if (node.isNew) {
          routeInserted += 1;
          const storedAlt = roundAltitude(isAmsl ? node.flight : node.flight - homeElev);
          return { pos: [node.lat, node.lng, storedAlt], action: {} };
        }
        if (node.flight === null || !Number.isFinite(node.currentAlt)) return node.wp;
        const nextAlt = roundAltitude(isAmsl ? node.flight : node.flight - homeElev);
        if (Math.abs(nextAlt - node.currentAlt) > 1e-6) {
          routeModified += 1;
          return { ...node.wp, pos: [node.wp.pos[0], node.wp.pos[1], nextAlt] };
        }
        return node.wp;
      });

      if (routeInserted > 0 || routeModified > 0) {
        insertedCount += routeInserted;
        modifiedCount += routeModified;
        routeWaypoints.push({ routeIndex: rIdx, wp: newWps });
      }
      continue;
    }

    const wpPoints = needsAgl
      ? new Map(profileData.filter((p) => p.wp !== undefined).map((p) => [p.wp, p]))
      : null;

    const nodes = [];
    for (let wpIdx = 0; wpIdx < wps.length; wpIdx += 1) {
      const currentAlt = Number(wps[wpIdx]?.pos?.[2]);
      if (!Number.isFinite(currentAlt)) continue;

      if (!needsAgl) {
        let nextAlt = currentAlt;
        if (operation === 'min') {
          if (currentAlt < value) nextAlt = value;
        } else if (operation === 'max') {
          if (currentAlt > value) nextAlt = value;
        } else if (operation === 'set') {
          nextAlt = value;
        } else if (operation === 'offset') {
          nextAlt = roundAltitude(currentAlt + value);
        }

        if (Math.abs(nextAlt - currentAlt) > 1e-6) {
          updates.push({ routeIndex: rIdx, wpIndex: wpIdx, altitude: nextAlt });
          modifiedCount += 1;
        }
        continue;
      }

      const point = wpPoints?.get(wpIdx);
      const terrain = point?.terrain_elevation;
      const flight = isAmsl
        ? currentAlt
        : homeElev !== null && homeElev !== undefined
          ? currentAlt + homeElev
          : null;
      const clearance =
        flight !== null && terrain !== null && terrain !== undefined ? flight - terrain : null;

      if (clearance === null) {
        skippedNoTerrain += 1;
        nodes.push({ wpIdx, currentAlt, length: point?.length ?? null, flight: null });
        continue;
      }

      let targetFlight = flight;
      if (operation === 'minAgl') {
        if (clearance < value) targetFlight = terrain + value;
      } else if (operation === 'maxAgl') {
        if (clearance > value) targetFlight = terrain + value;
      } else if (operation === 'setAgl') {
        targetFlight = terrain + value;
      }

      nodes.push({ wpIdx, currentAlt, length: point?.length ?? null, flight: targetFlight });
    }

    if (needsAgl) {
      if (useSlope) {
        applySlopeLimit(nodes, maxSlopeDeg);
      }
      for (const node of nodes) {
        if (node.flight === null) continue;
        const nextAlt = roundAltitude(isAmsl ? node.flight : node.flight - homeElev);
        if (Math.abs(nextAlt - node.currentAlt) > 1e-6) {
          updates.push({ routeIndex: rIdx, wpIndex: node.wpIdx, altitude: nextAlt });
          modifiedCount += 1;
        }
      }
    }
  }

  return {
    updates,
    routeWaypoints,
    insertedCount,
    modifiedCount,
    affectedCount: insertedCount + modifiedCount,
    skippedNoTerrain,
    totalWaypoints,
  };
};
