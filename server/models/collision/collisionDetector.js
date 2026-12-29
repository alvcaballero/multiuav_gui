/**
 * Collision Detection for UAV Mission Routes
 * Detects collisions between flight paths and obstacles
 */

import { logger } from '../../common/logger.js';
import { normalizeMission, routeToTask, topologicalOrder } from '../mission/taskGraph.js';
import { usesWaypointSpeed } from '../mission/missionSymbols.js';
import {
  segmentIntersectsAABB,
  pointInAABB,
  pointInCylinder,
  pointInOBB,
  segmentIntersectsCylinder,
  segmentIntersectsOBB,
  obstacleAABB,
  obstacleCenter,
  obstacleCylinder,
  obstacleOBB,
  distance3D,
  closestPointsBetweenSegments,
  penetrationDepthOBB,
  penetrationDepthCylinder,
  interpolateSegment,
} from './geometry.js';

/**
 * @typedef {import('./geometry.js').Point3D} Point3D
 * @typedef {import('./geometry.js').AABB} AABB
 * @typedef {import('./geometry.js').Segment} Segment
 * @typedef {import('./geometry.js').Obstacle} Obstacle
 */

/**
 * @typedef {Object} Waypoint
 * @property {string} type - 'inspection' | 'transit' | 'takeoff' | 'landing'
 * @property {Point3D|number[]} pos - Position (object or [x, y, z] array)
 * @property {number} [yaw] - Heading in degrees
 * @property {number} [speed] - Speed in m/s
 * @property {string} [target_id] - Catalog `obstacle_id` of the target being inspected - a
 *           numeric-looking ID, not a display name; resolve it against `collision_objects`
 *           (see `obstacleNameById` in {@link validateRoute}) before showing it to a human/LLM
 * @property {string} [notes] - Additional notes
 */

/**
 * @typedef {Object} CollisionResult
 * @property {boolean} hasCollision - Whether collision was detected
 * @property {string} obstacleName - Name of obstacle
 * @property {string} obstacleType - Type of obstacle
 * @property {string} zoneType - 'exclusion' | 'caution'
 * @property {number} segmentIndex - Index of colliding segment (start waypoint index)
 * @property {string} label - Human-readable identity of the colliding waypoint(s): the
 *           `target_id`/`type` of the single waypoint, or `"A -> B"` for a segment between
 *           different groups, or `"intra-group A"` when both endpoints belong to the same
 *           group - lets the caller tell a transit-leg collision from a chord crossing the
 *           group's own object without re-deriving it from segmentIndex
 * @property {Point3D} collisionPoint - Approximate collision point
 * @property {{xy: number, z: number}} penetrationDepth - How far into the zone, split into
 *           horizontal (xy, distance to the nearest side wall) and vertical (z, distance to
 *           the nearest floor/ceiling) so the shortest way out is clear (meters)
 * @property {Obstacle} obstacle - Full obstacle data
 */

/**
 * @typedef {Object} RouteValidationResult
 * @property {boolean} valid - Whether route is collision-free
 * @property {CollisionResult[]} collisions - List of detected collisions
 * @property {CollisionResult[]} warnings - List of caution zone entries
 * @property {Object} summary - Summary statistics
 */

/**
 * @typedef {Object} InterRouteCollision
 * @property {{id: number, name: string, uav: string, segmentIndex: number, hold?: boolean}} routeA - `hold`: this UAV is stopped at waypoint `segmentIndex`
 * @property {{id: number, name: string, uav: string, segmentIndex: number, hold?: boolean}} routeB
 * @property {Point3D} point - Point of closest approach between the two segments (the waypoint, for a hold)
 * @property {number} distance - Spatial distance at closest approach (meters)
 * @property {number} timeA - Estimated time routeA's UAV reaches the point (seconds from mission start)
 * @property {number} timeB - Estimated time routeB's UAV reaches the point (seconds from mission start)
 * @property {number} timeDiff - |timeA - timeB| (seconds)
 */

// Safety margins (meters), applied on top of each obstacle's own safety_margin
const SAFETY_MARGINS = {
  EXCLUSION: 2.0, // safety_margin already includes the required clearance
  CAUTION_EXTRA: 5.0, // Extra margin beyond safety_margin that triggers a warning instead of a hard collision
  WAYPOINT: 2.0, // Margin for waypoint position checks
};

// Defaults for UAV-to-UAV route crossing checks (independent from obstacle margins above)
export const INTER_ROUTE_DEFAULTS = {
  SPATIAL_THRESHOLD: 10, // meters - routes closer than this at closest approach are "the same point"
  CAUTION_THRESHOLD: 25, // meters - proximity caution band shown by the 4D simulator (amber)
  TIME_WINDOW: 10, // seconds - both UAVs reaching that point within this window is a collision risk
  FALLBACK_SPEED: 5, // m/s - used when a route has neither idle_vel nor max_vel set
  // seconds - time a UAV is assumed to hold at EVERY waypoint of a task flown with mode_trace 1 or 2
  // (the "+stop" modes: brake, orient, shoot). Added to any explicit `action.stay`. A guess, not a
  // measurement: it exists so a 100+ view inspection does not drift tens of minutes from the estimated times.
  INSPECTION_DWELL: 3,
};

/**
 * Normalize waypoint position to Point3D object
 * @param {Point3D|number[]} pos
 * @returns {Point3D}
 */
function normalizePosition(pos) {
  if (Array.isArray(pos)) {
    return { x: pos[0], y: pos[1], z: pos[2] };
  }
  return pos;
}

/**
 * Margin to expand an obstacle's real geometry by for the CAUTION zone: its
 * own safety_margin plus an extra buffer. The exclusion (hard collision) zone
 * uses the real geometry alone - safety_margin is purely a caution/warning
 * buffer, not part of what counts as a collision.
 * @param {Obstacle} obstacle
 * @param {number} extra - Additional margin on top of safety_margin (meters)
 * @returns {number}
 */
function cautionMargin(obstacle, extra) {
  return Math.max(obstacle.safety_margin, extra);
}

/**
 * Identity label for a single waypoint: the display name of the inspection
 * target it belongs to (resolved from `target_id`, a catalog ID, via
 * `obstacleNameById`), or its type (transit/takeoff/landing) when it has no
 * target. Falls back to the raw `target_id` if it has no matching obstacle -
 * that itself signals a Step 1 gap (every target must get a collision_object).
 * @param {Waypoint} waypoint
 * @param {Map<string,string>} obstacleNameById - `obstacle_id -> obstacle_name`, from {@link validateRoute}
 * @returns {string}
 */
function waypointLabel(waypoint, obstacleNameById) {
  if (waypoint.target_id != null) {
    return obstacleNameById.get(String(waypoint.target_id)) ?? waypoint.target_id;
  }
  return waypoint.type ?? 'unknown';
}

/**
 * Identity label for a segment between two waypoints - see the `label` field
 * of {@link CollisionResult} for what each shape means.
 * @param {Waypoint} wp1
 * @param {Waypoint} wp2
 * @param {Map<string,string>} obstacleNameById
 * @returns {string}
 */
function segmentLabel(wp1, wp2, obstacleNameById) {
  const from = waypointLabel(wp1, obstacleNameById);
  const to = waypointLabel(wp2, obstacleNameById);
  return from === to ? `intra-group ${from}` : `${from} -> ${to}`;
}

/**
 * Check if a single waypoint collides with an obstacle
 * @param {Waypoint} waypoint
 * @param {Obstacle} obstacle
 * @param {Map<string,string>} obstacleNameById
 * @returns {CollisionResult|null}
 */
function checkWaypointCollision(waypoint, obstacle, obstacleNameById) {
  const pos = normalizePosition(waypoint.pos);

  // First check AABB (fast rejection), expanded to the full caution margin so
  // we don't reject points that would only trigger a caution warning.
  const maxCautionMargin = cautionMargin(obstacle, SAFETY_MARGINS.WAYPOINT + SAFETY_MARGINS.CAUTION_EXTRA);
  if (!pointInAABB(pos, obstacleAABB(obstacle, maxCautionMargin))) {
    return null;
  }

  if (obstacle.geometry_type === 'rectangle') {
    const obb = obstacleOBB(obstacle, SAFETY_MARGINS.WAYPOINT);
    if (pointInOBB(pos, obb)) {
      return {
        hasCollision: true,
        obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
        obstacleType: obstacle.geometry_type,
        zoneType: 'exclusion',
        segmentIndex: -1, // Single point, no segment
        label: waypointLabel(waypoint, obstacleNameById),
        collisionPoint: pos,
        penetrationDepth: penetrationDepthOBB(pos, obb),
        obstacle,
      };
    }
    const cautionObb = obstacleOBB(
      obstacle,
      cautionMargin(obstacle, SAFETY_MARGINS.WAYPOINT + SAFETY_MARGINS.CAUTION_EXTRA)
    );
    if (pointInOBB(pos, cautionObb)) {
      return {
        hasCollision: false, // Caution is warning, not collision
        obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
        obstacleType: obstacle.geometry_type,
        zoneType: 'caution',
        segmentIndex: -1,
        label: waypointLabel(waypoint, obstacleNameById),
        collisionPoint: pos,
        penetrationDepth: penetrationDepthOBB(pos, cautionObb),
        obstacle,
      };
    }
    return null;
  }

  const exclusionCylinder = obstacleCylinder(obstacle, SAFETY_MARGINS.WAYPOINT);
  if (pointInCylinder(pos, exclusionCylinder)) {
    return {
      hasCollision: true,
      obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
      obstacleType: obstacle.geometry_type,
      zoneType: 'exclusion',
      segmentIndex: -1, // Single point, no segment
      label: waypointLabel(waypoint, obstacleNameById),
      collisionPoint: pos,
      penetrationDepth: penetrationDepthCylinder(pos, exclusionCylinder),
      obstacle,
    };
  }

  const cautionCylinder = obstacleCylinder(
    obstacle,
    cautionMargin(obstacle, SAFETY_MARGINS.WAYPOINT + SAFETY_MARGINS.CAUTION_EXTRA)
  );
  if (pointInCylinder(pos, cautionCylinder)) {
    return {
      hasCollision: false, // Caution is warning, not collision
      obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
      obstacleType: obstacle.geometry_type,
      zoneType: 'caution',
      segmentIndex: -1,
      label: waypointLabel(waypoint, obstacleNameById),
      collisionPoint: pos,
      penetrationDepth: penetrationDepthCylinder(pos, cautionCylinder),
      obstacle,
    };
  }

  return null;
}

/**
 * Check if a segment between two waypoints collides with an obstacle
 * @param {Waypoint} wp1 - Start waypoint
 * @param {Waypoint} wp2 - End waypoint
 * @param {number} segmentIndex - Index of segment in route
 * @param {Obstacle} obstacle
 * @param {Map<string,string>} obstacleNameById
 * @returns {{collision: CollisionResult|null, warning: CollisionResult|null}}
 */
function checkSegmentCollision(wp1, wp2, segmentIndex, obstacle, obstacleNameById) {
  const start = normalizePosition(wp1.pos);
  const end = normalizePosition(wp2.pos);
  const segment = { start, end };

  let collision = null;
  let warning = null;

  // Quick AABB rejection test, expanded to the full caution margin so we
  // don't reject segments that would only trigger a caution warning.
  const aabbResult = segmentIntersectsAABB(
    segment,
    obstacleAABB(obstacle, cautionMargin(obstacle, SAFETY_MARGINS.CAUTION_EXTRA))
  );
  if (!aabbResult.intersects) {
    return { collision: null, warning: null };
  }

  if (obstacle.geometry_type === 'rectangle') {
    const obb = obstacleOBB(obstacle, SAFETY_MARGINS.EXCLUSION);
    const exclusionResult = segmentIntersectsOBB(segment, obb);

    if (exclusionResult.intersects) {
      // Deepest point along the segment's in-box span, used to measure how far
      // the route actually cuts into the box rather than reporting a constant.
      const deepestT = (exclusionResult.tMin + exclusionResult.tMax) / 2;
      const deepestPoint = interpolateSegment(segment, deepestT);
      collision = {
        hasCollision: true,
        obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
        obstacleType: obstacle.geometry_type,
        zoneType: 'exclusion',
        segmentIndex,
        label: segmentLabel(wp1, wp2, obstacleNameById),
        collisionPoint: deepestPoint,
        penetrationDepth: penetrationDepthOBB(deepestPoint, obb),
        segmentStart: start,
        segmentEnd: end,
        obstacle,
      };
    } else {
      const cautionObb = obstacleOBB(
        obstacle,
        cautionMargin(obstacle, SAFETY_MARGINS.EXCLUSION + SAFETY_MARGINS.CAUTION_EXTRA)
      );
      const cautionResult = segmentIntersectsOBB(segment, cautionObb);
      if (cautionResult.intersects) {
        const deepestT = (cautionResult.tMin + cautionResult.tMax) / 2;
        const deepestPoint = interpolateSegment(segment, deepestT);
        warning = {
          hasCollision: false,
          obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
          obstacleType: obstacle.geometry_type,
          zoneType: 'caution',
          segmentIndex,
          label: segmentLabel(wp1, wp2, obstacleNameById),
          collisionPoint: deepestPoint,
          penetrationDepth: penetrationDepthOBB(deepestPoint, cautionObb),
          obstacle,
        };
      }
    }

    return { collision, warning };
  }

  const exclusionCylinder = obstacleCylinder(obstacle, SAFETY_MARGINS.EXCLUSION);
  const exclusionResult = segmentIntersectsCylinder(segment, exclusionCylinder);

  if (exclusionResult.intersects) {
    collision = {
      hasCollision: true,
      obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
      obstacleType: obstacle.geometry_type,
      zoneType: 'exclusion',
      segmentIndex,
      label: segmentLabel(wp1, wp2, obstacleNameById),
      collisionPoint: exclusionResult.closestPoint,
      penetrationDepth: penetrationDepthCylinder(exclusionResult.closestPoint, exclusionCylinder),
      segmentStart: start,
      segmentEnd: end,
      obstacle,
    };
  } else {
    const cautionCylinder = obstacleCylinder(
      obstacle,
      cautionMargin(obstacle, SAFETY_MARGINS.EXCLUSION + SAFETY_MARGINS.CAUTION_EXTRA)
    );
    const cautionResult = segmentIntersectsCylinder(segment, cautionCylinder);

    if (cautionResult.intersects) {
      warning = {
        hasCollision: false,
        obstacleName: obstacle.obstacle_name ?? obstacle.obstacle_id,
        obstacleType: obstacle.geometry_type,
        zoneType: 'caution',
        segmentIndex,
        label: segmentLabel(wp1, wp2, obstacleNameById),
        collisionPoint: cautionResult.closestPoint,
        penetrationDepth: penetrationDepthCylinder(cautionResult.closestPoint, cautionCylinder),
        obstacle,
      };
    }
  }

  return { collision, warning };
}

/**
 * Compute the total 3D distance along a route's waypoints.
 * Pure — independent of obstacles, does not participate in collision detection.
 * @param {Waypoint[]} waypoints - Array of waypoints
 * @returns {number} Total distance in meters
 */
export function computeRouteDistance(waypoints) {
  if (!waypoints || waypoints.length === 0) return 0;

  let totalDistance = 0;
  for (let i = 0; i < waypoints.length - 1; i++) {
    const p1 = normalizePosition(waypoints[i].pos);
    const p2 = normalizePosition(waypoints[i + 1].pos);
    totalDistance += distance3D(p1, p2);
  }
  return totalDistance;
}

/**
 * Validate a complete route against all obstacles
 * @param {Waypoint[]} waypoints - Array of waypoints
 * @param {Obstacle[]} obstacles - Array of obstacles
 * @returns {RouteValidationResult}
 */
export function validateRoute(waypoints, obstacles) {
  const collisions = [];
  const warnings = [];

  if (!waypoints || waypoints.length === 0) {
    return {
      valid: true,
      collisions: [],
      warnings: [],
      summary: { totalWaypoints: 0, totalSegments: 0, collisionCount: 0, warningCount: 0 },
    };
  }

  if (!obstacles || obstacles.length === 0) {
    return {
      valid: true,
      collisions: [],
      warnings: [],
      summary: {
        totalWaypoints: waypoints.length,
        totalSegments: waypoints.length - 1,
        collisionCount: 0,
        warningCount: 0,
      },
    };
  }

  // target_id on a waypoint is a catalog obstacle_id (e.g. "23"), not a display
  // name - resolve it once here against the obstacle list (which includes an
  // entry per inspection target, per Step 1) instead of showing the raw ID.
  const obstacleNameById = new Map(obstacles.map((o) => [String(o.obstacle_id), o.obstacle_name ?? o.obstacle_id]));

  // Check each waypoint
  for (let i = 0; i < waypoints.length; i++) {
    const wp = waypoints[i];

    for (const obstacle of obstacles) {
      const result = checkWaypointCollision(wp, obstacle, obstacleNameById);
      if (result) {
        result.segmentIndex = i;
        if (result.zoneType === 'exclusion') {
          collisions.push(result);
        } else {
          warnings.push(result);
        }
      }
    }
  }

  // Check each segment between consecutive waypoints
  for (let i = 0; i < waypoints.length - 1; i++) {
    const wp1 = waypoints[i];
    const wp2 = waypoints[i + 1];

    for (const obstacle of obstacles) {
      const { collision, warning } = checkSegmentCollision(wp1, wp2, i, obstacle, obstacleNameById);

      if (collision) {
        collisions.push(collision);
      }
      if (warning) {
        warnings.push(warning);
      }
    }
  }

  // Sort by segment index
  collisions.sort((a, b) => a.segmentIndex - b.segmentIndex);
  warnings.sort((a, b) => a.segmentIndex - b.segmentIndex);

  return {
    valid: collisions.length === 0,
    collisions,
    warnings,
    summary: {
      totalWaypoints: waypoints.length,
      totalSegments: waypoints.length - 1,
      collisionCount: collisions.length,
      warningCount: warnings.length,
    },
  };
}

// params.mode_trace (FLIGHT_PATH_MODE_*): 0 Curve, 1 Curve+stop, 2 Straight+stop, 3 Coordinate turn.
// The "+stop" modes make the UAV brake at every waypoint; the others fly through.
const STOP_MODE_TRACES = new Set([1, 2]);

/**
 * Seconds a UAV is assumed to stay at a waypoint: its explicit `action.stay` (always) plus
 * INSPECTION_DWELL at EVERY waypoint (takeoff and landing included) when the task flies in a
 * stop mode (`mode_trace` 1 or 2). In mode_trace 0/3, or with none, a photo or gimbal action
 * adds nothing: the flight mode decides whether the UAV stops.
 * @param {Object} wp
 * @param {Object} [flight] - The task's params (or a legacy route's attributes)
 * @returns {number}
 */
function waypointDwell(wp, flight) {
  const stay = Number(wp?.action?.stay);
  let dwell = stay > 0 ? stay : 0;
  if (STOP_MODE_TRACES.has(Number(flight?.mode_trace))) dwell += INTER_ROUTE_DEFAULTS.INSPECTION_DWELL;
  return dwell;
}

/** The first of `values` that is a finite speed above 0. */
function firstSpeed(...values) {
  return values.map(Number).find((v) => Number.isFinite(v) && v > 0);
}

/**
 * Estimate when the UAV reaches and leaves each waypoint (seconds from route start).
 * With mode_speed 1 (WAYPOINT) the leg wp[i-1] -> wp[i] is flown at wp[i].speed (the speed of the leg ARRIVING
 * there); a waypoint without one, or any other mode_speed (absent included), flies it at the route's
 * idle_vel (then max_vel, then a fixed default).
 * A waypoint speed does not carry over to later legs. Waypoints add their dwell time
 * (see waypointDwell) between arriving and leaving.
 * @param {Object} route - Route (uav, attributes) or task (device, params) with wp[]
 * @returns {{arrive: number[], depart: number[]}} arrive[0] = 0; depart[i] = arrive[i] + dwell of wp i
 */
function computeRouteTimings(route) {
  const wp = route.wp || [];
  const flight = route.params ?? route.attributes;
  const useWpSpeed = usesWaypointSpeed(flight);

  const arrive = [];
  const depart = [];
  for (let i = 0; i < wp.length; i++) {
    if (i === 0) {
      arrive.push(0);
    } else {
      const a = normalizePosition(wp[i - 1].pos);
      const b = normalizePosition(wp[i].pos);
      const own = useWpSpeed ? wp[i].speed : undefined;
      const speed = firstSpeed(own, flight?.idle_vel, flight?.max_vel, INTER_ROUTE_DEFAULTS.FALLBACK_SPEED);
      arrive.push(depart[i - 1] + distance3D(a, b) / speed);
    }
    depart.push(arrive[i] + waypointDwell(wp[i], flight));
  }
  return { arrive, depart };
}

/**
 * Absolute start time of each item. A task starts when the last of its `depends_on` ends
 * (topological order); items with no task_id/depends_on (legacy route[]) all start at 0.
 * @param {Object[]} items
 * @param {{depart: number[]}[]} timings - computeRouteTimings of each item
 * @returns {number[]}
 */
function computeStartTimes(items, timings) {
  const starts = items.map(() => 0);
  const hasGraph = items.every((it) => typeof it.task_id === 'string' && Array.isArray(it.depends_on));
  if (!hasGraph) return starts;

  const index = new Map(items.map((it, i) => [it.task_id, i]));
  const end = items.map(() => 0);
  for (const id of topologicalOrder(items)) {
    const i = index.get(id);
    starts[i] = Math.max(0, ...items[i].depends_on.map((dep) => end[index.get(dep)] ?? 0));
    end[i] = starts[i] + (timings[i].depart.at(-1) ?? 0);
  }
  return starts;
}

/**
 * The waypoints where the UAV stays still, with the absolute time interval it does.
 * @param {{arrive: number[], depart: number[]}} timing
 * @param {Object} route
 * @param {number} start - Absolute start time of the route
 * @returns {{wp: number, pos: Point3D, t0: number, t1: number}[]}
 */
function holdsOf(timing, route, start) {
  const holds = [];
  for (let k = 0; k < timing.arrive.length; k++) {
    if (timing.depart[k] > timing.arrive[k]) {
      holds.push({
        wp: k,
        pos: normalizePosition(route.wp[k].pos),
        t0: start + timing.arrive[k],
        t1: start + timing.depart[k],
      });
    }
  }
  return holds;
}

/**
 * The closest pair of instants of two time intervals, one in each. They coincide when the intervals
 * overlap (the UAVs are in the same place at the same time).
 * @returns {[number, number]}
 */
function closestTimes(a0, a1, b0, b1) {
  const lo = Math.max(a0, b0);
  if (lo <= Math.min(a1, b1)) return [lo, lo];
  return a1 < b0 ? [a1, b0] : [a0, b1];
}

/**
 * Find UAV-to-UAV collision risks between routes: pairs of segments (from
 * different UAVs) that pass close to each other in space AND whose estimated
 * arrival times at that point are close together. This is the GCS's 4D
 * (x, y, z, time) separation / deconfliction check between drones.
 * Times follow the task graph: a task (task_id + depends_on) starts when the last of its
 * dependencies ends, and each waypoint adds its dwell (`action.stay` + INSPECTION_DWELL
 * everywhere when `mode_trace` is 1 or 2). Plain routes (no task_id) all start at t=0.
 * A UAV that stops at a waypoint (dwell) is a still piece with a time interval [arrive, depart]:
 * it conflicts with another UAV's leg or stop within the same spatial threshold when the time
 * intervals are within the time window (reported with `hold: true`, `segmentIndex` = the waypoint).
 * Limit (TODO.md › Colisiones respetando el grafo de tareas): between two MOVING legs the time is
 * compared only at each segment pair's closest approach.
 * @param {Object[]} routes - Tasks (mission.tasks: device, params) or legacy routes (mission.route: uav, attributes)
 * @param {Object} [options]
 * @param {number} [options.spatialThreshold] - Meters; default INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD
 * @param {number} [options.timeWindow] - Seconds; default INTER_ROUTE_DEFAULTS.TIME_WINDOW
 * @returns {InterRouteCollision[]} Sorted by timeDiff ascending (most dangerous first)
 */
export function findInterRouteCollisions(routes, options = {}) {
  const spatialThreshold = options.spatialThreshold ?? INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD;
  const timeWindow = options.timeWindow ?? INTER_ROUTE_DEFAULTS.TIME_WINDOW;
  const conflicts = [];

  if (!Array.isArray(routes) || routes.length < 2) {
    return conflicts;
  }

  const timings = routes.map(computeRouteTimings);
  const starts = computeStartTimes(routes, timings);
  const label = (r, segmentIndex) => ({
    id: r.id ?? r.task_id,
    name: r.name,
    uav: r.device ?? r.uav,
    segmentIndex,
  });

  for (let i = 0; i < routes.length; i++) {
    const routeA = routes[i];
    const wpA = routeA.wp || [];
    if (wpA.length < 2) continue;

    for (let j = i + 1; j < routes.length; j++) {
      const routeB = routes[j];
      const wpB = routeB.wp || [];
      if (wpB.length < 2) continue;
      const deviceA = routeA.device ?? routeA.uav;
      const deviceB = routeB.device ?? routeB.uav;
      if (deviceA && deviceB && deviceA === deviceB) continue; // same UAV can't collide with itself
      const pairStart = conflicts.length;

      for (let a = 0; a < wpA.length - 1; a++) {
        const segA = { start: normalizePosition(wpA[a].pos), end: normalizePosition(wpA[a + 1].pos) };

        for (let b = 0; b < wpB.length - 1; b++) {
          const segB = { start: normalizePosition(wpB[b].pos), end: normalizePosition(wpB[b + 1].pos) };

          const closest = closestPointsBetweenSegments(segA, segB);
          if (closest.distance > spatialThreshold) continue;

          // Flight happens between leaving waypoint a and arriving at a+1 (the dwell is before the leg)
          const flightA = timings[i].arrive[a + 1] - timings[i].depart[a];
          const flightB = timings[j].arrive[b + 1] - timings[j].depart[b];
          const timeA = starts[i] + timings[i].depart[a] + closest.tA * flightA;
          const timeB = starts[j] + timings[j].depart[b] + closest.tB * flightB;
          const timeDiff = Math.abs(timeA - timeB);

          if (timeDiff <= timeWindow) {
            conflicts.push({
              routeA: label(routeA, a),
              routeB: label(routeB, b),
              point: closest.pointA,
              distance: closest.distance,
              timeA,
              timeB,
              timeDiff,
            });
          }
        }
      }

      // A UAV that STOPS (dwell) sits at one point for a whole interval; the leg check above only sees the
      // instant it arrives or leaves. Compare each hold with the other UAV's legs and holds. A place where this
      // pair already has a conflict (a leg crossing or another hold) is not reported twice.
      const holdsA = holdsOf(timings[i], routeA, starts[i]);
      const holdsB = holdsOf(timings[j], routeB, starts[j]);

      const pushHold = (holdIsA, hold, otherRoute, otherSegment, otherIsHold, otherT0, otherT1, distance) => {
        const [tHold, tOther] = closestTimes(hold.t0, hold.t1, otherT0, otherT1);
        const timeDiff = Math.abs(tHold - tOther);
        if (timeDiff > timeWindow) return;
        if (conflicts.slice(pairStart).some((c) => distance3D(c.point, hold.pos) <= spatialThreshold)) return;
        const mine = { ...label(holdIsA ? routeA : routeB, hold.wp), hold: true };
        const theirs = { ...label(otherRoute, otherSegment), ...(otherIsHold ? { hold: true } : {}) };
        conflicts.push({
          routeA: holdIsA ? mine : theirs,
          routeB: holdIsA ? theirs : mine,
          point: hold.pos,
          distance,
          timeA: holdIsA ? tHold : tOther,
          timeB: holdIsA ? tOther : tHold,
          timeDiff,
        });
      };

      // holds of one UAV against the legs of the other
      for (const [holds, holdIsA, otherRoute, otherWp, otherTimings, otherStart] of [
        [holdsA, true, routeB, wpB, timings[j], starts[j]],
        [holdsB, false, routeA, wpA, timings[i], starts[i]],
      ]) {
        for (const hold of holds) {
          for (let k = 0; k < otherWp.length - 1; k++) {
            const seg = { start: normalizePosition(otherWp[k].pos), end: normalizePosition(otherWp[k + 1].pos) };
            const closest = closestPointsBetweenSegments({ start: hold.pos, end: hold.pos }, seg);
            if (closest.distance > spatialThreshold) continue;
            const flight = otherTimings.arrive[k + 1] - otherTimings.depart[k];
            const tLeg = otherStart + otherTimings.depart[k] + closest.tB * flight;
            pushHold(holdIsA, hold, otherRoute, k, false, tLeg, tLeg, closest.distance);
          }
        }
      }

      // a hold against a hold
      for (const hA of holdsA) {
        for (const hB of holdsB) {
          const distance = distance3D(hA.pos, hB.pos);
          if (distance > spatialThreshold) continue;
          pushHold(true, hA, routeB, hB.wp, true, hB.t0, hB.t1, distance);
        }
      }
    }
  }

  return conflicts.sort((x, y) => x.timeDiff - y.timeDiff);
}

/**
 * The flown legs of a mission, whatever its format. `tasks[]` (v4) goes through normalizeMission
 * (validated, depends_on kept); a legacy `route[]` is only mapped with routeToTask, with no
 * validation, so it keeps the permissive behaviour it always had (all legs start at t=0).
 * @param {Object} mission
 * @returns {Object[]|null} tasks (device, params, depends_on), or null when there is nothing to check
 * @throws {TaskGraphError} when tasks[] is not a valid graph
 */
export function missionLegs(mission) {
  if (Array.isArray(mission?.tasks)) return normalizeMission(mission).tasks;
  if (Array.isArray(mission?.route)) {
    return mission.route.map((route, i) => ({ ...routeToTask(route, i), id: route.id }));
  }
  return null;
}

/**
 * Validate a complete mission (multiple routes) against obstacles, and check
 * routes against each other for UAV-to-UAV collision risk (see
 * findInterRouteCollisions).
 * @param {Object} mission - Mission with tasks[] (v4) or legacy route[]
 * @param {Object[]} [mission.tasks] - Task graph (device, params, depends_on, wp)
 * @param {Object[]} [mission.route] - Legacy route objects (every route starts at t=0)
 * @param {Obstacle[]} obstacles - Array of obstacles
 * @param {Object} [options]
 * @param {Object} [options.interRoute] - Forwarded to findInterRouteCollisions
 * @returns {Object} Validation results per route, plus interRouteCollisions
 */
export function validateMissionCollission(mission, obstacles, options = {}) {
  const results = {
    valid: true,
    routes: [],
    totalCollisions: 0,
    totalWarnings: 0,
    totalDistance: 0,
    interRouteCollisions: [],
  };

  const legs = missionLegs(mission);
  if (!legs) {
    logger.warn('[CollisionDetector] Mission has no routes');
    return results;
  }

  for (const route of legs) {
    const routeResult = validateRoute(route.wp || [], obstacles || []);
    const distance = computeRouteDistance(route.wp || []);

    results.routes.push({
      routeId: route.id ?? route.task_id,
      routeName: route.name,
      uav: route.device ?? route.uav,
      distance,
      ...routeResult,
    });

    if (!routeResult.valid) {
      results.valid = false;
    }

    results.totalCollisions += routeResult.collisions.length;
    results.totalWarnings += routeResult.warnings.length;
    results.totalDistance += distance;
  }

  results.interRouteCollisions = findInterRouteCollisions(legs, options.interRoute);
  if (results.interRouteCollisions.length > 0) {
    results.valid = false;
  }

  logger.info(
    `[CollisionDetector] Mission validation: valid=${results.valid}, ` +
      `collisions=${results.totalCollisions}, warnings=${results.totalWarnings}, ` +
      `interRouteCollisions=${results.interRouteCollisions.length}, ` +
      `totalDistance=${results.totalDistance.toFixed(1)}m`
  );

  return results;
}

/**
 * Find all obstacles that a specific segment collides with
 * @param {Point3D} start - Segment start
 * @param {Point3D} end - Segment end
 * @param {Obstacle[]} obstacles
 * @returns {Obstacle[]} Colliding obstacles
 */
export function findCollidingObstacles(start, end, obstacles) {
  const segment = { start, end };
  const colliding = [];

  for (const obstacle of obstacles) {
    // Quick AABB check
    const aabbResult = segmentIntersectsAABB(segment, obstacleAABB(obstacle, SAFETY_MARGINS.EXCLUSION));
    if (!aabbResult.intersects) continue;

    const intersects =
      obstacle.geometry_type === 'rectangle'
        ? segmentIntersectsOBB(segment, obstacleOBB(obstacle, SAFETY_MARGINS.EXCLUSION)).intersects
        : segmentIntersectsCylinder(segment, obstacleCylinder(obstacle, SAFETY_MARGINS.EXCLUSION)).intersects;

    if (intersects) {
      colliding.push(obstacle);
    }
  }

  return colliding;
}

/**
 * Horizontal distance from a segment's start to an obstacle's center - the
 * rank key for the obstacles blocking one segment. The planner bypasses the
 * closest one and defers the rest, so the ORDER is what this drives; printing
 * it as `d=` alongside `from=` and `center=` also lets the reader check the
 * ranking against the numbers on the same rows.
 *
 * Measured in XY, not 3D: obstacles rise from the ground, so folding in the
 * altitude gap would rank a nearby obstacle behind a distant one purely
 * because the route happens to fly high over it.
 * @param {Point3D} start - Segment start
 * @param {Obstacle} obstacle
 * @returns {number} Distance in meters
 */
function distanceFromStart(start, obstacle) {
  const c = obstacleCenter(obstacle);
  return Math.hypot(c.x - start.x, c.y - start.y);
}

/**
 * `1` -> `1st`, `2` -> `2nd`, ... - the rank prefix that tells the planner
 * which obstacle on a blocked segment it must bypass first.
 * @param {number} n - 1-based rank
 * @returns {string}
 */
function ordinal(n) {
  if (n === 1) return '1st';
  if (n === 2) return '2nd';
  if (n === 3) return '3rd';
  return `${n}th`;
}

/**
 * Format one blocking obstacle as a line under its segment.
 *
 * Reports the obstacle's own geometry (center, real size, height) rather than
 * only the collision point: the planner needs the CENTER to generate bypass
 * candidates at a radius around it, and without it here it has to look the
 * obstacle back up in its own input - a step where it has been observed to
 * invent coordinates. `r`/`w x l` is the real footprint the exclusion test
 * actually uses (safety_margin is caution-only, see {@link cautionMargin}),
 * so `depth_xy` is measured against it and the two numbers stay comparable.
 * `h` is the raw obstacle height, NOT the cylinder's (which folds in the
 * margin) - the planner adds its own clearance on top for a vertical hop.
 * @param {CollisionResult} c
 * @param {number} rank - 1-based position along the segment
 * @returns {string}
 */
function formatObstacleEntry(c, rank) {
  const o = c.obstacle ?? {};
  const center = obstacleCenter(o);
  const size =
    o.geometry_type === 'rectangle'
      ? `${o.dimensions?.width ?? 0}x${o.dimensions?.length ?? 0} yaw=${o.yaw ?? 0}`
      : `r=${o.dimensions?.radius ?? 0}`;
  const d = c.segmentStart ? `d=${distanceFromStart(c.segmentStart, o).toFixed(1)}m` : '';

  // Filtered join, not interpolation: a waypoint hit has no `d`, and an empty
  // slot left inline shows up as a run of spaces in the middle of the row.
  return [
    `   ${rank ? ordinal(rank) : '*'}`,
    c.obstacleName,
    o.geometry_type ?? 'circle',
    `center=(${center.x.toFixed(1)}, ${center.y.toFixed(1)})`,
    size,
    `h=${o.height ?? 0}`,
    d,
    `depth_xy=${c.penetrationDepth.xy.toFixed(1)}m depth_z=${c.penetrationDepth.z.toFixed(1)}m`,
  ]
    .filter(Boolean)
    .join('  ');
}

/**
 * Format a route's distance line for the ROUTE DISTANCES section
 * @param {Object} routeResult
 * @returns {string}
 */
function formatRouteDistanceEntry(routeResult) {
  const name = routeResult.routeName || routeResult.uav || `Route ${routeResult.routeId}`;
  return `[ROUTE: ${name}] Distance: ${routeResult.distance.toFixed(1)} m`;
}

/**
 * Format a route's blocked segments.
 *
 * Grouped by segment, with the obstacles ranked in the order the route meets
 * them, because one segment cutting through three obstacles is ONE problem,
 * not three: the planner bypasses the first and lets the rest come back as
 * their own findings. Listed flat, it reads as three independent findings and
 * invites a single waypoint placed to clear all of them at once - which only
 * exists outside the formation, i.e. a perimeter detour.
 * @param {Object} routeResult
 * @returns {string}
 */
function formatRouteCollisionEntry(routeResult) {
  const name = routeResult.routeName || routeResult.uav || `Route ${routeResult.routeId}`;
  if (routeResult.collisions.length === 0) return `[ROUTE: ${name}] clear`;

  const blocks = [];
  const bySegment = new Map();
  const waypointHits = [];

  for (const c of routeResult.collisions) {
    // A waypoint collision has no segment endpoints - a point has no direction
    // along which to be "first", so it cannot join the per-segment ranking.
    if (!c.segmentStart || !c.segmentEnd) {
      waypointHits.push(c);
      continue;
    }
    if (!bySegment.has(c.segmentIndex)) bySegment.set(c.segmentIndex, []);
    bySegment.get(c.segmentIndex).push(c);
  }

  for (const [segmentIndex, hits] of [...bySegment].sort((a, b) => a[0] - b[0])) {
    hits.sort((a, b) => distanceFromStart(a.segmentStart, a.obstacle) - distanceFromStart(b.segmentStart, b.obstacle));
    const { segmentStart: s, segmentEnd: e, label } = hits[0];
    blocks.push(
      [
        `[ROUTE: ${name}] seg ${segmentIndex}  ${label ?? ''}`,
        `   from=(${s.x.toFixed(1)}, ${s.y.toFixed(1)}, ${s.z.toFixed(1)})  ` +
          `to=(${e.x.toFixed(1)}, ${e.y.toFixed(1)}, ${e.z.toFixed(1)})`,
        ...hits.map((c, i) => formatObstacleEntry(c, i + 1)),
      ].join('\n')
    );
  }

  for (const c of waypointHits) {
    blocks.push([`[ROUTE: ${name}] waypoint ${c.segmentIndex}  ${c.label ?? ''}`, formatObstacleEntry(c, null)].join('\n'));
  }

  return blocks.join('\n\n');
}

/**
 * Format a single inter-route (UAV-to-UAV) collision alert
 * @param {InterRouteCollision} c
 * @returns {string}
 */
function formatInterRouteEntry(c) {
  const point = `point=(${c.point.x.toFixed(1)}, ${c.point.y.toFixed(1)}, ${c.point.z.toFixed(1)})`;
  const uavA = c.routeA.uav || c.routeA.name || `route ${c.routeA.id}`;
  const uavB = c.routeB.uav || c.routeB.name || `route ${c.routeB.id}`;
  return (
    `  * ALERT: ${uavA} [seg ${c.routeA.segmentIndex}] and ${uavB} [seg ${c.routeB.segmentIndex}] ` +
    `cross paths at ${point} (distance=${c.distance.toFixed(1)}m) - ` +
    `${uavA}@${c.timeA.toFixed(1)}s vs ${uavB}@${c.timeB.toFixed(1)}s (Δt=${c.timeDiff.toFixed(1)}s) - ` +
    `possible collision, possible fixes: generate a detour for one of the UAVs near this point for avoide collision`
  );
}

/**
 * Format full mission validation report
 * @param {Object} missionResult - Result from validateMissionCollission()
 * @returns {string}
 */
export function formatMissionReport(missionResult) {
  const lines = [];
  const blocked = missionResult.routes.filter((r) => r.collisions.length > 0);
  // Count real segments only: a waypoint collision carries the WAYPOINT index
  // in `segmentIndex` (overwritten in validateRoute), so counting it here
  // would inflate the segment tally with indices that name no segment.
  const blockedSegments = new Set(
    blocked.flatMap((r) =>
      r.collisions
        .filter((c) => c.segmentStart && c.segmentEnd)
        .map((c) => `${r.routeName || r.uav || r.routeId}#${c.segmentIndex}`)
    )
  ).size;

  lines.push('--- ROUTE DISTANCES ---');
  lines.push(`Total Distance: ${missionResult.totalDistance.toFixed(1)} m`);
  for (const route of missionResult.routes) {
    lines.push(formatRouteDistanceEntry(route));
  }

  lines.push('');
  lines.push('--- COLLISION OBJECT SEGMENTS ---');
  // Warnings ride along as a subordinate clause on the collision count rather
  // than getting a section of their own. They are caution-zone proximity, not
  // a safety failure, so they must not read as peer findings - but a heading
  // like "NOT ACTIONABLE" reads as a REGION marker, and everything below it
  // (inter-UAV conflicts, inspection coverage) is very much actionable.
  const warned = missionResult.totalWarnings
    ? ` ${missionResult.totalWarnings} caution-zone warning(s) not listed: proximity only, never a collision - no action.`
    : '';
  if (missionResult.totalCollisions === 0) {
    lines.push(`None.${warned}`);
  } else {
    lines.push(`${missionResult.totalCollisions} collision(s) on ${blockedSegments} segment(s).${warned}`);
    lines.push('');
    lines.push(blocked.map(formatRouteCollisionEntry).join('\n\n'));
  }

  lines.push('');
  lines.push('--- INTER-UAV CONFLICTS ---');
  lines.push(`Total: ${missionResult.interRouteCollisions?.length ?? 0}`);
  if (missionResult.interRouteCollisions?.length > 0) {
    for (const c of missionResult.interRouteCollisions) {
      lines.push(formatInterRouteEntry(c));
    }
  }

  return lines.join('\n');
}
