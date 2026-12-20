// The elevation profile of the mission editor (POST /api/map/elevation, MissionElevation.jsx), made of what the
// server measured once: the ground of every sample (`terrain_elevation`, null where it does not know), the height the
// route asks at it (`h`, interpolated between waypoints) and, per route, the ground of its takeoff point and what its
// heights mean. From those, the absolute flight height and the clearance over the ground are derived here, so a
// waypoint height that changes is redone with no new terrain request. The clearance rule is the mission
// validator's (server/models/mission/missionSafety.js): flight height - ground, under the minimum is a problem.
// Pure, so it is tested from server/test (the client has no runner): test-elevation-profile-client.js.

const AMSL = 'amsl';

// What makes the ground of a route's takeoff point (and so its absolute heights) differ: when it changes the profile
// has to be asked again even if no waypoint moved.
export const routeMetaKey = ({ task_id, depends_on, uav, altitude_ref }) =>
  JSON.stringify([task_id ?? null, depends_on ?? [], uav ?? null, altitude_ref ?? null]);

// What the server needs per route to place its takeoff point and read its heights
export const routeMeta = ({ task_id, depends_on, uav, altitude_ref }) => ({
  task_id,
  depends_on,
  device: uav,
  altitude_ref,
});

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
 * @param {{ data: object[], altitudeRef: string, homeElevation: number|null, minClearance: number }} item
 * @param {number[]} altitudes
 * @returns {object[]} the points, with `h`, `flight` (absolute, null without the takeoff ground), `clearance` (null
 *   where the ground or the flight height is not known) and `low` (the flight height where the clearance is under the
 *   minimum, else null: the series the chart draws in red). A waypoint also gets `uav` and `uavheight`.
 */
export const deriveRoute = (item, altitudes) =>
  item.data.map((point) => {
    const h = heightAt(point, altitudes);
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
    };
    if (point.wp !== undefined) {
      derived.uav = h;
      derived.uavheight = flight === null ? null : flight.toFixed(1);
    }
    return derived;
  });

// A route of the profile as the chart keeps it: what the server measured plus what is derived from it
export const profileItem = ({ name, color, data, summary, minClearance, metaKey }, altitudes) => {
  const item = {
    name,
    color,
    data,
    altitudeRef: summary.altitudeRef,
    homeElevation: summary.homeElevation,
    minClearance,
    metaKey,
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
              ? `${(-p.clearance).toFixed(1)} m dentro del terreno`
              : `${p.clearance.toFixed(1)} m sobre el terreno`;
          return {
            route: item.name,
            where,
            length: p.length,
            clearance: p.clearance,
            text: `${item.name} · ${where} · a ${p.length} m: ${height}`,
          };
        }),
    )
    .sort((a, b) => a.clearance - b.clearance);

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

// How many samples fly under their minimum clearance, in all the routes of the profile
export const lowClearanceCount = (profile) =>
  profile.reduce(
    (sum, item) => sum + item.data.filter((p) => p.low !== null && p.low !== undefined).length,
    0,
  );
