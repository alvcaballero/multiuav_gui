// Pure geometry of the obstacle assistance.
//
// Frames: the LOCAL frame is ENU in meters around the vehicle (x east, y north, z up). BODY is the vehicle's
// front / right / up (the order of the `obstacle_info` sides). Heading and bearings are degrees clockwise, 0 = north.
// A lidar cloud is in its sensor frame (x forward, y LEFT, z up), taken as aligned with the body.
import { closestPointsBetweenSegments } from '../collision/geometry.js';

const EARTH_M_PER_DEG = 111320;
const RAD = Math.PI / 180;

export const norm360 = (deg) => ((deg % 360) + 360) % 360;
/** Smallest signed angle, in [-180, 180). */
export const wrap180 = (deg) => norm360(deg + 180) - 180;

/** `point` as local ENU meters from `origin` ({ latitude, longitude }). */
export function toLocal(origin, point) {
  return {
    x: (point.longitude - origin.longitude) * EARTH_M_PER_DEG * Math.cos(origin.latitude * RAD),
    y: (point.latitude - origin.latitude) * EARTH_M_PER_DEG,
  };
}

export const horizontal = (v) => Math.hypot(v.x, v.y);
export const bearingOf = (v) => norm360(Math.atan2(v.x, v.y) / RAD);

/** Distance and bearing from `from` to `to`, and the bearing relative to `heading` (negative = left). */
export function courseTo(from, to, heading) {
  const v = toLocal(from, to);
  const bearingDeg = bearingOf(v);
  return {
    distanceM: horizontal(v),
    bearingDeg,
    relativeBearingDeg: Number.isFinite(heading) ? wrap180(bearingDeg - heading) : null,
  };
}

/** Closest distance from the segment a→b to a polyline (a single point is allowed). */
export function distanceToPath(a, b, path) {
  let best = Infinity;
  for (let i = 0; i < Math.max(path.length - 1, 1); i += 1) {
    const other = { start: path[i], end: path[i + 1] ?? path[i] };
    best = Math.min(best, closestPointsBetweenSegments({ start: a, end: b }, other).distance);
  }
  return best;
}

/** Points closer than this to the sensor are the airframe itself. */
export const LIDAR_MIN_RANGE_M = 0.5;

/**
 * Nearest return per body side of a cloud `{ count, xyz }`; a point belongs to the axis it is mostly along.
 * null = no point there, which is NOT the same as free.
 */
export function lidarSectors(cloud, minRange = LIDAR_MIN_RANGE_M) {
  const sectors = { down: null, front: null, right: null, back: null, left: null, up: null };
  for (let i = 0; i < cloud.count; i += 1) {
    const [x, y, z] = [cloud.xyz[i * 3], cloud.xyz[i * 3 + 1], cloud.xyz[i * 3 + 2]];
    const distance = Math.hypot(x, y, z);
    if (distance < minRange) continue;
    const [ax, ay, az] = [Math.abs(x), Math.abs(y), Math.abs(z)];
    let side;
    if (az >= ax && az >= ay) side = z > 0 ? 'up' : 'down';
    else if (ax >= ay) side = x > 0 ? 'front' : 'back';
    else side = y > 0 ? 'left' : 'right';
    if (sectors[side] === null || distance < sectors[side]) sectors[side] = Math.round(distance * 10) / 10;
  }
  return sectors;
}
