// Splits a route's 3D/2D point sequence into consecutive solid and dashed runs according to each
// target waypoint's `type` — matching 2D `routesToLineFeatures` (transit dashed, everything else
// solid; untyped routes stay a single solid run). Pure module, tested from server/test/client/.

/**
 * @template T
 * @param {T[]} points - coordinate array aligned 1:1 with `waypoints`
 * @param {Array<{ type?: string|null }>} waypoints - original route waypoints
 * @returns {Array<{ dashed: boolean, points: T[] }>}
 */
export function splitRouteSegments(points, waypoints = []) {
  if (!Array.isArray(points) || points.length < 2) return [];

  const typed = waypoints.some((wp) => wp?.type != null);
  if (!typed) {
    return [{ dashed: false, points }];
  }

  const runs = [];
  for (let i = 1; i < points.length; i += 1) {
    const dashed = waypoints[i]?.type === 'transit';
    const last = runs[runs.length - 1];
    if (last && last.dashed === dashed) {
      last.points.push(points[i]);
    } else {
      runs.push({ dashed, points: [points[i - 1], points[i]] });
    }
  }
  return runs;
}
