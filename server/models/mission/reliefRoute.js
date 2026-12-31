// The route a relief flies: what a failed task left, cut from its route. Pure.
//
// It takes off over the relief's own place, crosses at the highest height of the original route, goes down to the first
// waypoint still to do and flies the ORIGINAL geometry from there to the end (never a straight line between two
// waypoints that were not consecutive: around a structure that line may go through it).
import { haversineMeters } from '../../common/geo.js';
import { captureRequired } from './missionCoverage.js';
import { ALTITUDE_REF } from './taskGraph.js';

/** A waypoint this close (horizontal) to the original takeoff point is that place, not part of the work. */
export const HOME_RADIUS_M = 10;
const MODE_WAYPOINT_CUSTOM_YAW = 3;
// Waypoint actions whose effect stays on until another one changes it.
const STICKY_ACTIONS = ['gimbal', 'zoom_camera', 'focus_camara'];
const TO_WING = 0; // vtol_transition

const distance = (a, b) => haversineMeters(a[0], a[1], b[0], b[1]);
const isWork = (wp) => wp.target_id != null || wp.action?.photo != null || wp.type === 'inspection';

/** Whether a recording is on when the vehicle leaves for waypoint `start`. */
function recordingAt(waypoints, start) {
  let video = null;
  for (const wp of waypoints.slice(0, start)) {
    if (wp.action?.video_start != null) video = { value: wp.action.video_start };
    if (wp.action?.video_stop != null) video = null;
  }
  return video;
}

/** Passed again only to keep the path: nothing to capture, nothing to be credited for. */
function passThrough(wp) {
  const { target_id: _target, action, ...rest } = wp;
  const { photo: _photo, stay: _stay, ...kept } = action ?? {};
  return { ...rest, type: rest.type === 'inspection' ? 'transit' : rest.type, action: kept };
}

/** What was switched on before the cut and the first waypoint flown does not say again. */
function carryState(waypoints, start, first) {
  const action = { ...first.action };
  let gimbalWp;
  let gimbalAction;
  for (const wp of waypoints.slice(0, start + 1)) {
    if (wp.action?.gimbal != null) [gimbalAction, gimbalWp] = [wp.action.gimbal, undefined];
    else if (wp.gimbal != null) [gimbalWp, gimbalAction] = [wp.gimbal, undefined];
  }
  for (const name of STICKY_ACTIONS.filter((n) => n !== 'gimbal')) {
    const last = waypoints.slice(0, start).findLast((wp) => wp.action?.[name] != null);
    if (last && action[name] == null) action[name] = last.action[name];
  }
  const out = { ...first, action };
  if (first.gimbal == null && first.action?.gimbal == null) {
    if (gimbalAction != null) action.gimbal = gimbalAction;
    else if (gimbalWp != null) out.gimbal = gimbalWp;
  }
  return out;
}

/**
 * @param {object} args
 * @param {object} args.task the plan's task (normalized, geodetic)
 * @param {number[]} args.todo waypoint indexes still to do
 * @param {number[]} args.home `[lat, lng]` of the original takeoff point
 * @param {number[]} args.base `[lat, lng]` of the relief now
 * @param {number} [args.heightOffset] m to add to relative heights: ground of the original takeoff minus the relief's
 * @returns {?{ wp: object[], source: (number|null)[] }} `source[i]`: the original index waypoint i stands for, null when
 *   it is only transit. Null when there is nothing to do.
 */
export function reliefRoute({ task, todo, home, base, heightOffset = 0 }) {
  if (todo.length === 0) return null;
  const relative = (task.altitude_ref ?? ALTITUDE_REF.RELATIVE) === ALTITUDE_REF.RELATIVE;
  const offset = relative ? heightOffset : 0;
  const original = task.wp.map((wp) => ({ ...wp, pos: [wp.pos[0], wp.pos[1], wp.pos[2] + offset] }));

  const first = original[0];
  const ownTakeoff = first.type === 'takeoff' && !isWork(first);
  const left = [...new Set(todo)].filter((i) => !(i === 0 && ownTakeoff)).sort((a, b) => a - b);
  if (left.length === 0) return null;

  let start = left[0];
  const video = recordingAt(original, start);
  // The leg into the first waypoint left is part of the recording: start it one waypoint earlier.
  const leadIn = video && start > (ownTakeoff ? 1 : 0);
  if (leadIn) start -= 1;

  const credited = new Set(left);
  const required = captureRequired(original);
  let body = original.slice(start).map((wp, k) => {
    const index = start + k;
    const flown = credited.has(index) || !required[index] ? wp : passThrough(wp);
    return { wp: flown, source: credited.has(index) ? index : null };
  });
  if (video) {
    const { video_stop: stop, ...action } = body[0].wp.action ?? {};
    body[0].wp = { ...body[0].wp, action: { ...action, ...(!leadIn && stop != null && { video_stop: stop }), video_start: video.value } };
  }
  body[0].wp = carryState(original, start, body[0].wp);

  // The end of the route over the original base becomes the end over the relief's base.
  let tail = body.length;
  while (tail > 1 && !isWork(body[tail - 1].wp) && distance(body[tail - 1].wp.pos, home) <= HOME_RADIUS_M) tail -= 1;
  const landing = tail < body.length ? body.at(-1).wp : null;
  body = body.slice(0, tail);

  const transitHeight = Math.max(...original.map((wp) => wp.pos[2]));
  const yaw = Number(task.params?.mode_yaw) === MODE_WAYPOINT_CUSTOM_YAW ? body[0].wp.yaw : undefined;
  const transit = (pos) => ({ type: 'transit', pos, ...(yaw != null && { yaw }) });
  const wing = original.slice(0, start).findLast((wp) => wp.action?.vtol_transition != null);
  const takeoff = {
    type: 'takeoff',
    pos: [base[0], base[1], transitHeight],
    ...(wing && Number(wing.action.vtol_transition) === TO_WING && { action: { vtol_transition: TO_WING } }),
  };
  const [lat, lng] = body[0].wp.pos;
  const route = [{ wp: takeoff, source: null }, { wp: transit([lat, lng, transitHeight]), source: null }, ...body];
  if (landing) {
    const last = body.at(-1).wp.pos;
    route.push({ wp: transit([last[0], last[1], transitHeight]), source: null });
    route.push({ wp: transit([base[0], base[1], transitHeight]), source: null });
    route.push({ wp: { ...landing, pos: [base[0], base[1], landing.pos[2]] }, source: null });
  }
  return { wp: route.map((r) => r.wp), source: route.map((r) => r.source) };
}
