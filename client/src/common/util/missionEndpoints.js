// Pure helpers for computing estimated autopilot approach (Drone → WP 0) and
// finish (Return to home / Return to WP 0 / Auto landing) paths for 2D and 3D maps.
// Zero React/Redux imports so it can be unit-tested directly from server/test/client/.

const roundCoord = (v) => Math.round(Number(v) * 1e5) / 1e5; // ~1 m precision
const roundAlt = (v) => Math.round(Number(v) * 2) / 2; // 0.5 m precision

const isValidLatLon = (lat, lon) =>
  Number.isFinite(Number(lat)) &&
  Number.isFinite(Number(lon)) &&
  (Number(lat) !== 0 || Number(lon) !== 0);

/**
 * Extracts quantized telemetry (current position + home) ONLY for the UAVs referenced
 * by `routes`, suitable for a primitive `JSON.stringify` Redux selector so stationary
 * drones do not trigger 2 Hz re-renders.
 */
export const collectRouteTelemetry = (routes, devices, positions) => {
  const uavNames = new Set();
  for (const rt of routes ?? []) {
    if (rt?.uav) uavNames.add(rt.uav);
  }
  if (uavNames.size === 0) return {};

  const devByName = new Map();
  for (const dev of Object.values(devices ?? {})) {
    if (dev?.name && uavNames.has(dev.name)) devByName.set(dev.name, dev);
  }

  const out = {};
  for (const name of uavNames) {
    const dev = devByName.get(name);
    const pos = dev ? positions?.[dev.id] : null;
    if (!pos) continue;

    const hasPos = isValidLatLon(pos.latitude, pos.longitude);
    const homeRaw = pos.attributes?.home;
    const hasHome = Array.isArray(homeRaw) && isValidLatLon(homeRaw[0], homeRaw[1]);

    if (!hasPos && !hasHome) continue;

    // Relative height above home when available, else 0 (ground)
    let relAlt = 0;
    if (Number.isFinite(Number(pos.altitude))) {
      if (hasHome && Number.isFinite(Number(homeRaw[2]))) {
        relAlt = Math.max(0, Number(pos.altitude) - Number(homeRaw[2]));
      } else {
        relAlt = Math.max(0, Number(pos.altitude));
      }
    }

    out[name] = {
      lat: hasPos ? roundCoord(pos.latitude) : null,
      lon: hasPos ? roundCoord(pos.longitude) : null,
      alt: roundAlt(relAlt),
      home: hasHome ? [roundCoord(homeRaw[0]), roundCoord(homeRaw[1])] : null,
    };
  }
  return out;
};

/**
 * Computes estimated approach and finish segments for each route in `routes`.
 *
 * @param {object[]} routes
 * @param {Record<string, { lat: number|null, lon: number|null, alt: number, home: [number, number]|null }>} telemetryByUav
 * @returns {Array<{
 *   routeIndex: number,
 *   approach: { from: [number, number, number], to: [number, number, number], mode: 'safely'|'direct', fromPrevTask: boolean,
 *     prevRouteIndex?: number } | null,
 *   finish:
 *     | { kind: 'rth', from: [number, number, number], to: [number, number] }
 *     | { kind: 'return_first', from: [number, number, number], to: [number, number, number] }
 *     | { kind: 'land', from: [number, number, number] }
 *     | null,
 * }>}
 */
export const computeRouteEndpoints = (routes, telemetryByUav = {}) => {
  const byTaskId = new Map();
  for (const rt of routes ?? []) {
    if (rt?.task_id) byTaskId.set(rt.task_id, rt);
  }

  return (routes ?? []).map((rt, routeIndex) => {
    const wps = rt?.wp ?? [];
    if (wps.length === 0) return { routeIndex, approach: null, finish: null };

    const firstWp = wps[0];
    const lastWp = wps[wps.length - 1];
    const telemetry = rt.uav ? telemetryByUav[rt.uav] : null;

    // 1. Approach (Drone → WP 0, or previous task's last WP of the same UAV → WP 0)
    let approach = null;
    const gotoMode = Number(rt.attributes?.mode_goto_first) === 1 ? 'direct' : 'safely';

    let prevSameUavWp = null;
    let prevRouteIndex = -1;
    if (rt.uav && Array.isArray(rt.depends_on)) {
      for (const depId of rt.depends_on) {
        const parent = byTaskId.get(depId);
        if (parent?.uav === rt.uav && parent.wp?.length > 0) {
          prevSameUavWp = parent.wp[parent.wp.length - 1].pos;
          prevRouteIndex = routes.indexOf(parent);
          break;
        }
      }
    }

    if (prevSameUavWp && isValidLatLon(prevSameUavWp[0], prevSameUavWp[1])) {
      approach = {
        from: [prevSameUavWp[0], prevSameUavWp[1], Number(prevSameUavWp[2] ?? 0)],
        to: [firstWp.pos[0], firstWp.pos[1], Number(firstWp.pos[2] ?? 0)],
        mode: gotoMode,
        fromPrevTask: true,
        prevRouteIndex,
      };
    } else if (telemetry && isValidLatLon(telemetry.lat, telemetry.lon)) {
      approach = {
        from: [telemetry.lat, telemetry.lon, Number(telemetry.alt ?? 0)],
        to: [firstWp.pos[0], firstWp.pos[1], Number(firstWp.pos[2] ?? 0)],
        mode: gotoMode,
        fromPrevTask: false,
      };
    }

    // 2. Finish action (mode_landing: 1=RTH, 2=Auto land, 3=Return to WP 0, 5=Visual land)
    let finish = null;
    const modeLanding =
      rt.attributes?.mode_landing != null ? Number(rt.attributes.mode_landing) : null;

    if (modeLanding === 1) {
      const homeTarget =
        telemetry?.home ??
        (telemetry && isValidLatLon(telemetry.lat, telemetry.lon)
          ? [telemetry.lat, telemetry.lon]
          : null);
      if (homeTarget) {
        finish = {
          kind: 'rth',
          from: [lastWp.pos[0], lastWp.pos[1], Number(lastWp.pos[2] ?? 0)],
          to: [homeTarget[0], homeTarget[1]],
        };
      }
    } else if (modeLanding === 3 && wps.length >= 2) {
      finish = {
        kind: 'return_first',
        from: [lastWp.pos[0], lastWp.pos[1], Number(lastWp.pos[2] ?? 0)],
        to: [firstWp.pos[0], firstWp.pos[1], Number(firstWp.pos[2] ?? 0)],
      };
    } else if (modeLanding === 2 || modeLanding === 5) {
      finish = {
        kind: 'land',
        from: [lastWp.pos[0], lastWp.pos[1], Number(lastWp.pos[2] ?? 0)],
      };
    }

    return { routeIndex, approach, finish };
  });
};
