import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import {
  legSpeedOf,
  routeIdleSpeed,
  routeMaxSpeed,
  speedColor,
  usesWpSpeed,
} from '../../common/util/speedProfile';
import { computeRouteEndpoints } from '../../common/util/missionEndpoints';

const createFeature = (myroute, point) => {
  let myYaw = null;
  let mySpeed = 0;
  if (
    myroute[point.routeid].wp[point.id].hasOwnProperty('action') &&
    myroute[point.routeid].wp[point.id].action?.hasOwnProperty('yaw')
  ) {
    myYaw = myroute[point.routeid].wp[point.id].action.yaw;
  } else if (myroute[point.routeid].wp[point.id].hasOwnProperty('yaw')) {
    myYaw = myroute[point.routeid].wp[point.id].yaw;
  }
  if (
    usesWpSpeed(myroute[point.routeid]) &&
    myroute[point.routeid].wp[point.id].hasOwnProperty('speed')
  ) {
    mySpeed = myroute[point.routeid].wp[point.id].speed;
  } else if (
    myroute[point.routeid].attributes &&
    myroute[point.routeid].attributes.hasOwnProperty('idle_vel')
  ) {
    mySpeed = myroute[point.routeid].attributes.idle_vel;
  }

  // null/undefined stays null (waypoint has no heading -> drawn as a plain point);
  // any real number, including 0 (north), gets an oriented arrow icon.
  myYaw = myYaw != null && Number.isFinite(Number(myYaw)) ? Number(myYaw) : null;
  mySpeed = Number(mySpeed) ? Number(mySpeed) : 0;
  const myCategory = myYaw == null ? 'background' : 'backgroundDirection';
  return {
    id: point.id,
    route_id: point.routeid,
    name: myroute[point.routeid].name,
    uav: myroute[point.routeid].uav,
    latitude: myroute[point.routeid].wp[point.id].pos[0],
    longitude: myroute[point.routeid].wp[point.id].pos[1],
    altitude: myroute[point.routeid].wp[point.id].pos[2],
    yaw: myroute[point.routeid].wp[point.id].yaw,
    speed: mySpeed,
    type: myroute[point.routeid].wp[point.id].type,
    notes: myroute[point.routeid].wp[point.id].notes,
    gimbal: myroute[point.routeid].wp[point.id].gimbal,
    actions: myroute[point.routeid].wp[point.id].action,
    attributes: myroute[point.routeid].attributes,
    category: myCategory,
    rotation: myYaw ?? 0,
    // The route's own key, not point.routeid: that is its position in a possibly
    // filtered list, and the waypoints would take another route's color.
    color: routeColorKey(myroute[point.routeid], point.routeid),
  };
};

/**
 * Escapes a value for interpolation into popup markup.
 *
 * Popup content is NOT trusted: waypoint names, action keys and mission attributes
 * travel with the mission, and missions in this system are produced by the LLM
 * planner from tool output and operator text. The result is handed to
 * `maplibregl.Popup().setHTML()`, whose sanitizer has a known bypass in the version
 * pinned here — so escaping happens at the source instead of relying on it.
 *
 * @param {*} value
 * @returns {string} HTML-safe text
 */
const escapeHtml = (value) =>
  String(value ?? '').replace(
    /[&<>"']/g,
    (char) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[char],
  );

/** Renders `key: value unit` rows, escaping BOTH sides — the keys are data too. */
const renderRows = (entries) =>
  Object.keys(entries || {})
    .map((key) => {
      const unit = key === 'idle_vel' || key === 'max_vel' ? 'm/s' : '';
      return `<div style="display:inline"><span>${escapeHtml(key)}: </span><span>${escapeHtml(
        entries[key],
      )} ${unit} </span></div>`;
    })
    .join('');

const textPopUp = ({ properties, attributes, actions }) => {
  // Coordinates land inside an href, where escaping alone would not stop an
  // attribute break-out, so they are forced to finite numbers or dropped.
  const lat = Number(properties.latitude);
  const lon = Number(properties.longitude);
  const mapsQuery = Number.isFinite(lat) && Number.isFinite(lon) ? `${lat},${lon}` : '';

  let html = `<div style="color: #FF7A59;text-align: center" ><b>UAV: ${escapeHtml(properties.uav)}</b>
    <span><a href="https://www.google.com/maps?q=${mapsQuery}" target="_blank">
    Point_${escapeHtml(properties.id)}</a></span></div>
        <div><span>Route: ${escapeHtml(properties.name)}</span></div>
        <div style="display:inline"><span> Height: </span><span>${properties.altitude.toFixed(1)}m </span></div>`;
  html = properties.hasOwnProperty('speed')
    ? `${html} <div style="display:inline"><span>Speed: </span><span>${escapeHtml(properties.speed)} m/s </span></div>`
    : html;
  html = properties.type
    ? `${html} <div style="display:inline"><span>Type: </span><span>${escapeHtml(properties.type)} </span></div>`
    : html;
  html = properties.notes
    ? `${html} <div><span>Notes: </span><span>${escapeHtml(properties.notes)}</span></div>`
    : html;
  html = properties.hasOwnProperty('yaw')
    ? `${html} <div style="display:inline"><span>Yaw: </span><span>${escapeHtml(properties.yaw)}° </span></div>`
    : html;
  html = properties.hasOwnProperty('gimbal')
    ? `${html} <div style="display:inline"><span>Gimbal: </span><span>${escapeHtml(properties.gimbal)}° </span></div>`
    : html;

  // `attributes` is null for a route that carries none (see MapMissions.WaypointDetail),
  // which used to throw inside Object.keys and take the whole popup down.
  const htmlAction = `<div><b> Waypoint actions: </b></div>${actions ? renderRows(actions) : ''}`;
  const htmlAttributes = `<div><b> Attributes_mission: </b></div>${renderRows(attributes)}`;

  return html + htmlAction + htmlAttributes;
};

function routesToFeature(item) {
  const waypointPos = item.wp.map((it) => [it.pos[1], it.pos[0]]);

  return {
    id: item.id,
    type: 'Feature',
    geometry: {
      type: 'LineString',
      coordinates: waypointPos,
    },
    properties: {
      name: item.uav, //name,
      color: routeColor(item.id),
    },
  };
}

/**
 * The route as map line features, styled by the type of the waypoint each segment flies TO
 * (same meaning as the waypoint's `speed`): `transit` is dashed, anything else is solid.
 *
 * - `kind: 'title'`: the whole route, only to place its name.
 * - `kind: 'segment'`: a run of consecutive segments of the same style (`dashed`).
 *
 * A route with no `type` in any waypoint (old missions, other planners) is ONE solid
 * segment, exactly the line drawn before.
 */
function routesToLineFeatures(item) {
  const coordinates = item.wp.map((it) => [it.pos[1], it.pos[0]]);
  const color = routeColor(item.id);
  const title = {
    id: item.id,
    type: 'Feature',
    geometry: { type: 'LineString', coordinates },
    properties: { kind: 'title', name: item.uav, color },
  };

  const typed = item.wp.some((it) => it.type != null);
  if (!typed || coordinates.length < 2) {
    return [
      title,
      {
        type: 'Feature',
        geometry: { type: 'LineString', coordinates },
        properties: { kind: 'segment', dashed: false, color },
      },
    ];
  }

  const runs = [];
  for (let i = 1; i < coordinates.length; i += 1) {
    const dashed = item.wp[i].type === 'transit';
    const last = runs[runs.length - 1];
    if (last && last.dashed === dashed) {
      last.coordinates.push(coordinates[i]);
    } else {
      runs.push({ dashed, coordinates: [coordinates[i - 1], coordinates[i]] });
    }
  }
  return [
    title,
    ...runs.map((run) => ({
      type: 'Feature',
      geometry: { type: 'LineString', coordinates: run.coordinates },
      properties: { kind: 'segment', dashed: run.dashed, color },
    })),
  ];
}

function routeTowaypoints(myroute) {
  const waypoint = [];
  myroute.forEach((rt, indexRt) => {
    rt.wp.forEach((wp, indexWp) => {
      waypoint.push({
        longitude: wp.pos[1],
        latitude: wp.pos[0],
        id: indexWp,
        routeid: indexRt,
      });
    });
  });
  return waypoint;
}

function cleanRoute(myroute) {
  const myRoutes = structuredClone(myroute);
  for (let i = 0; i < myroute.length; i += 1) {
    if (!myroute[i].hasOwnProperty('id')) {
      myRoutes[i].id = i;
    }
  }
  return myRoutes;
}

/**
 * Builds per-leg line features colored by effective leg speed (`wp[i].speed ?? idle_vel`)
 * plus midpoint label points whenever a route starts or changes speed.
 */
function routesToSpeedFeatures(routes, routeSpeedMeta = {}) {
  const allSpeeds = [];
  for (const route of routes ?? []) {
    const idleVel = routeIdleSpeed(route);
    const wps = route.wp ?? [];
    for (let i = 1; i < wps.length; i += 1) {
      const s = legSpeedOf(route, wps[i], idleVel);
      if (Number.isFinite(s)) allSpeeds.push(s);
    }
  }
  const minSpeed = allSpeeds.length > 0 ? Math.min(...allSpeeds) : 0;
  const maxSpeed = allSpeeds.length > 0 ? Math.max(...allSpeeds) : 10;

  const features = [];
  for (const route of routes ?? []) {
    const wps = route.wp ?? [];
    if (wps.length < 2) continue;
    const idleVel = routeIdleSpeed(route);
    const maxLimit = routeMaxSpeed(route, routeSpeedMeta[route.task_id]?.maxSpeed ?? null);
    let prevSpeed = null;

    for (let i = 1; i < wps.length; i += 1) {
      const from = [wps[i - 1].pos[1], wps[i - 1].pos[0]];
      const to = [wps[i].pos[1], wps[i].pos[0]];
      const speed = legSpeedOf(route, wps[i], idleVel);
      const color = speedColor(speed, minSpeed, maxSpeed, maxLimit);
      features.push({
        type: 'Feature',
        geometry: { type: 'LineString', coordinates: [from, to] },
        properties: {
          kind: 'segment',
          color,
          width: 4,
          speed,
          name: route.uav || route.name || '',
        },
      });
      if (prevSpeed === null || speed !== prevSpeed) {
        features.push({
          type: 'Feature',
          geometry: {
            type: 'Point',
            coordinates: [(from[0] + to[0]) / 2, (from[1] + to[1]) / 2],
          },
          properties: {
            kind: 'speed-label',
            color,
            label: `${speed} m/s`,
          },
        });
        prevSpeed = speed;
      }
    }
  }
  return features;
}

/**
 * Builds dashed GeoJSON line features for estimated autopilot approach (Drone → WP 0)
 * and finish paths (Return to home / Return to point 0).
 */
function routesToEndpointFeatures(routes, telemetryByUav = {}) {
  const endpoints = computeRouteEndpoints(routes, telemetryByUav);
  const features = [];

  for (const ep of endpoints) {
    const route = routes[ep.routeIndex];
    const color = routeColor(routeColorKey(route, ep.routeIndex));

    if (ep.approach) {
      const { from, to } = ep.approach;
      if (Math.abs(from[0] - to[0]) > 1e-6 || Math.abs(from[1] - to[1]) > 1e-6) {
        features.push({
          type: 'Feature',
          geometry: {
            type: 'LineString',
            coordinates: [
              [from[1], from[0]],
              [to[1], to[0]],
            ],
          },
          properties: { kind: 'endpoint', role: 'approach', color },
        });
      }
    }

    if (ep.finish && (ep.finish.kind === 'rth' || ep.finish.kind === 'return_first')) {
      const { from, to } = ep.finish;
      if (Math.abs(from[0] - to[0]) > 1e-6 || Math.abs(from[1] - to[1]) > 1e-6) {
        features.push({
          type: 'Feature',
          geometry: {
            type: 'LineString',
            coordinates: [
              [from[1], from[0]],
              [to[1], to[0]],
            ],
          },
          properties: { kind: 'endpoint', role: ep.finish.kind, color },
        });
      }
    }
  }
  return features;
}

export {
  createFeature,
  textPopUp,
  routesToFeature,
  routesToLineFeatures,
  routesToSpeedFeatures,
  routesToEndpointFeatures,
  routeTowaypoints,
  cleanRoute,
};
