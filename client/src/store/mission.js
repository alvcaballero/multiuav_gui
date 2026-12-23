import { createSlice, createAsyncThunk } from '@reduxjs/toolkit';
import { RuteConvert, nextTaskId } from '../common/util/missionConvert';
import { hasPerWpSpeed } from '../common/util/speedProfile';

export const applyUavTypeDefaults = createAsyncThunk(
  'mission/applyUavTypeDefaults',
  async ({ routeIndex, uavType, deviceId, uav }) => {
    // With its device, the allowed route attributes, waypoint params & defaults of what THAT
    // vehicle can carry (components/mission/missionDefaults.js missionCatalogUrl: same URL,
    // not imported so the store stays free of components/).
    const query = deviceId != null ? `?deviceId=${deviceId}` : '';
    const [attrRes, wpRes] = await Promise.all([
      fetch(`/api/category/attributeslist/${uavType}${query}`),
      fetch(`/api/category/waypointparams/${uavType}${query}`),
    ]);
    if (!attrRes.ok) throw new Error('Failed to fetch attribute defaults');
    const attrDefs = await attrRes.json();
    const wpParamDefs = wpRes.ok ? await wpRes.json() : [];
    const allowedKeys = attrDefs.map((attr) => attr.id);
    const allowedWpKeys = wpParamDefs.map((p) => p.id);
    const defaults = attrDefs.reduce((acc, attr) => {
      if (attr.default !== undefined) acc[attr.id] = attr.default;
      return acc;
    }, {});
    const speedDef = wpParamDefs.find((p) => p.id === 'speed') ?? null;
    const idleDef = attrDefs.find((a) => a.id === 'idle_vel') ?? null;
    const maxDef = attrDefs.find((a) => a.id === 'max_vel') ?? null;
    const speedMeta = {
      supportsWpSpeed: Boolean(speedDef),
      minSpeed: speedDef?.min ?? idleDef?.min ?? 0.5,
      maxSpeed: maxDef?.max ?? speedDef?.max ?? idleDef?.max ?? 15,
    };
    return { routeIndex, uav, allowedKeys, allowedWpKeys, defaults, speedMeta };
  },
);

const { reducer: missionReducerBase, actions } = createSlice({
  name: 'mission',
  initialState: {
    name: 'Mission no loaded',
    description: '',
    home: null,
    route: [],
    attributes: {},
    selectpoint: { id: -1 },
    groupRouteMode: false,
    // 2D map drag mode: 'locked' (click selects only) | 'waypoint' (drag single WP) | 'route' (drag whole route)
    mapDragMode: 'locked',
    // 2D map speed color overlay toggle
    mapSpeedOverlay: false,
    // Per-route UI toggle for per-waypoint speed editing, keyed by route.task_id
    perWpSpeedByTask: {},
    // Per-route speed capability metadata from catalog/device model, keyed by route.task_id
    routeSpeedMeta: {},
    // Elevation profile cache
    elevation: {
      profile: [], // Array of {name, data, color} for each route
    },
  },
  reducers: {
    // Existing actions
    updateWpPos(state, action) {
      const { route_id, wp_id, lat, lng } = action.payload;
      if (route_id >= 0 && state.route[route_id]?.wp[wp_id]) {
        state.route[route_id].wp[wp_id].pos[0] = lat;
        state.route[route_id].wp[wp_id].pos[1] = lng;
      }
    },
    selectpoint(state, action) {
      state.selectpoint = action.payload;
    },
    reloadMission(state, action) {
      state.route = action.payload;
    },
    reloadName(state, action) {
      state.name = action.payload.name;
      state.description = action.payload.description;
    },
    updateMission(state, action) {
      state.name = action.payload.name;
      state.description = action.payload.description || '';

      state.route = RuteConvert(action.payload);
      state.perWpSpeedByTask = {};
      state.routeSpeedMeta = {};
      for (const route of state.route) {
        if (route.task_id && (hasPerWpSpeed(route) || route.attributes?.mode_speed === 2)) {
          state.perWpSpeedByTask[route.task_id] = true;
        }
      }

      if (state.route.length > 0) {
        state.home = state.route[0].wp[0].pos;
      }
    },
    clearMission(state) {
      state.name = 'Mission no loaded';
      state.description = '';
      state.route = [];
      state.attributes = {};
      state.selectpoint = { id: -1 };
      state.perWpSpeedByTask = {};
      state.routeSpeedMeta = {};
      // Clear elevation cache
      state.elevation.profile = [];
    },

    // New granular actions
    updateName(state, action) {
      state.name = action.payload;
    },
    updateDescription(state, action) {
      state.description = action.payload;
    },
    setGroupRouteMode(state, action) {
      state.groupRouteMode = Boolean(action.payload);
      state.mapDragMode = state.groupRouteMode ? 'route' : 'waypoint';
    },
    setMapDragMode(state, action) {
      const mode = action.payload;
      if (mode === 'locked' || mode === 'waypoint' || mode === 'route') {
        state.mapDragMode = mode;
        state.groupRouteMode = mode === 'route';
      }
    },
    setMapSpeedOverlay(state, action) {
      state.mapSpeedOverlay = Boolean(action.payload);
    },
    setPerWpSpeedEnabled(state, action) {
      const { routeIndex, enabled } = action.payload;
      const route = state.route[routeIndex];
      if (!route?.task_id) return;
      state.perWpSpeedByTask[route.task_id] = Boolean(enabled);
      if (!enabled) {
        route.wp.forEach((wp) => {
          delete wp.speed;
        });
        if (route.attributes && 'mode_speed' in route.attributes) {
          route.attributes.mode_speed = 0;
        }
      } else if (route.attributes && 'mode_speed' in route.attributes) {
        route.attributes.mode_speed = 2;
      }
    },
    applySpeedUpdates(state, action) {
      const { routeUpdates = [], wpUpdates = [] } = action.payload ?? {};
      routeUpdates.forEach(({ routeIndex, attributes }) => {
        const route = state.route[routeIndex];
        if (!route) return;
        if (!route.attributes) route.attributes = {};
        Object.assign(route.attributes, attributes);
      });
      const touchedRoutes = new Set();
      wpUpdates.forEach(({ routeIndex, wpIndex, speed }) => {
        const wp = state.route[routeIndex]?.wp[wpIndex];
        if (!wp) return;
        touchedRoutes.add(routeIndex);
        if (speed == null) {
          delete wp.speed;
        } else {
          wp.speed = speed;
        }
      });
      touchedRoutes.forEach((routeIndex) => {
        const route = state.route[routeIndex];
        if (route?.task_id) {
          state.perWpSpeedByTask[route.task_id] = hasPerWpSpeed(route);
        }
      });
    },
    createNewMission(state, action) {
      state.name = action.payload?.name || 'new Mission';
      state.description = action.payload?.description || '';
      state.route = [];
      state.selectpoint = { id: -1 };
    },
    addRoute(state) {
      const newId = state.route.length > 0 ? state.route[state.route.length - 1].id + 1 : 0;
      state.route.push({
        name: '',
        uav: '',
        id: newId,
        task_id: nextTaskId(state.route),
        depends_on: [],
        // Defaults se traen del server (SSOT) vía applyUavTypeDefaults una vez
        // que se asigna un UAV y se conoce su categoría.
        attributes: {},
        wp: [],
      });
    },
    deleteRoute(state, action) {
      const routeIndex = action.payload;
      if (routeIndex >= 0 && routeIndex < state.route.length) {
        const [removed] = state.route.splice(routeIndex, 1);
        // Nothing may keep depending on a task that no longer exists: the server
        // would reject the whole plan and the dangling id isn't visible to fix.
        for (const route of state.route) {
          if (route.depends_on)
            route.depends_on = route.depends_on.filter((id) => id !== removed.task_id);
        }
      }
    },
    duplicateRoute(state, action) {
      const routeIndex = action.payload;
      if (routeIndex >= 0 && routeIndex < state.route.length) {
        const newId = Math.max(-1, ...state.route.map((r) => r.id ?? -1)) + 1;
        const routeCopy = JSON.parse(JSON.stringify(state.route[routeIndex]));
        routeCopy.id = newId;
        routeCopy.task_id = nextTaskId(state.route);
        state.route.splice(routeIndex + 1, 0, routeCopy);
      }
    },
    updateRoute(state, action) {
      const { index, field, value } = action.payload;
      if (state.route[index]) {
        state.route[index][field] = value;
      }
    },
    updateRouteAttribute(state, action) {
      const { index, attribute, value } = action.payload;
      if (state.route[index]?.attributes) {
        state.route[index].attributes[attribute] = value;
      }
    },
    addWaypoint(state, action) {
      const { routeIndex, waypoint, insertAt } = action.payload;
      if (state.route[routeIndex]) {
        const newWp = waypoint || {
          pos: [0, 0, 10],
          action: {},
        };
        if (
          insertAt !== undefined &&
          insertAt >= 0 &&
          insertAt <= state.route[routeIndex].wp.length
        ) {
          state.route[routeIndex].wp.splice(insertAt, 0, newWp);
        } else {
          state.route[routeIndex].wp.push(newWp);
        }
      }
    },
    deleteWaypoint(state, action) {
      const { routeIndex, wpIndex } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]) {
        state.route[routeIndex].wp.splice(wpIndex, 1);
      }
    },
    updateWaypoint(state, action) {
      const { routeIndex, wpIndex, field, value } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]) {
        if (value === undefined) {
          delete state.route[routeIndex].wp[wpIndex][field];
        } else {
          state.route[routeIndex].wp[wpIndex][field] = value;
        }
      }
    },
    updateWaypointPos(state, action) {
      const { routeIndex, wpIndex, pos } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]) {
        state.route[routeIndex].wp[wpIndex].pos = pos;
      }
    },
    // Move waypoint with optional group mode (moves entire route)
    moveWaypoint(state, action) {
      const { route_id, wp_id, lat, lng, groupMode } = action.payload;
      if (route_id < 0 || !state.route[route_id]?.wp[wp_id]) return;

      if (groupMode) {
        // Move entire route by the same delta
        const currentWp = state.route[route_id].wp[wp_id];
        const dif_lat = lat - currentWp.pos[0];
        const dif_lng = lng - currentWp.pos[1];
        state.route[route_id].wp.forEach((wp) => {
          wp.pos[0] += dif_lat;
          wp.pos[1] += dif_lng;
        });
      } else {
        // Move only the selected waypoint
        state.route[route_id].wp[wp_id].pos[0] = lat;
        state.route[route_id].wp[wp_id].pos[1] = lng;
      }
    },
    // Update single position index (lat/lng/alt)
    updateWaypointPosIndex(state, action) {
      const { routeIndex, wpIndex, posIndex, value } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]?.pos) {
        state.route[routeIndex].wp[wpIndex].pos[posIndex] = value;
      }
    },
    // Update waypoint action value
    updateWaypointAction(state, action) {
      const { routeIndex, wpIndex, actionKey, value } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]) {
        if (!state.route[routeIndex].wp[wpIndex].action) {
          state.route[routeIndex].wp[wpIndex].action = {};
        }
        state.route[routeIndex].wp[wpIndex].action[actionKey] = value;
      }
    },
    // Add new action to waypoint
    addWaypointAction(state, action) {
      const { routeIndex, wpIndex, actionKey, value } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]) {
        if (!state.route[routeIndex].wp[wpIndex].action) {
          state.route[routeIndex].wp[wpIndex].action = {};
        }
        state.route[routeIndex].wp[wpIndex].action[actionKey] = value;
      }
    },
    // Remove action from waypoint
    removeWaypointAction(state, action) {
      const { routeIndex, wpIndex, actionKey } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]?.action) {
        delete state.route[routeIndex].wp[wpIndex].action[actionKey];
      }
    },
    // Copy waypoint (duplicate after current position)
    copyWaypoint(state, action) {
      const { routeIndex, wpIndex } = action.payload;
      if (state.route[routeIndex]?.wp[wpIndex]) {
        const wpCopy = JSON.parse(JSON.stringify(state.route[routeIndex].wp[wpIndex]));
        state.route[routeIndex].wp.splice(wpIndex + 1, 0, wpCopy);
      }
    },
    // Move waypoint order (up/down in list)
    moveWaypointOrder(state, action) {
      const { routeIndex, wpIndex, direction } = action.payload;
      const wpArray = state.route[routeIndex]?.wp;
      if (!wpArray || wpIndex < 0 || wpIndex >= wpArray.length) return;

      const newIndex = wpIndex + direction;
      if (newIndex < 0) {
        // Move to end
        const [wp] = wpArray.splice(wpIndex, 1);
        wpArray.push(wp);
      } else if (newIndex >= wpArray.length) {
        // Move to beginning
        const [wp] = wpArray.splice(wpIndex, 1);
        wpArray.unshift(wp);
      } else {
        // Swap positions
        const [wp] = wpArray.splice(wpIndex, 1);
        wpArray.splice(newIndex, 0, wp);
      }
    },

    // Elevation profile actions
    setElevationProfile(state, action) {
      state.elevation.profile = action.payload;
    },
    updateElevationProfile(state, action) {
      // For updating specific route elevation data (e.g., when altitude changes)
      const { routeIndex, data } = action.payload;
      if (state.elevation.profile[routeIndex]) {
        state.elevation.profile[routeIndex].data = data;
      }
    },
    clearElevation(state) {
      state.elevation.profile = [];
    },

    // Rotate all waypoints around a center point (lat/lng in degrees)
    // Uses local-metric projection: 1° lat ≈ 111320 m, 1° lng ≈ 111320 * cos(lat) m
    rotateMission(state, action) {
      const { angleDeg, routeIndex } = action.payload; // routeIndex = -1 → all routes
      const angleRad = (angleDeg * Math.PI) / 180;

      // Collect all waypoints to compute centroid
      const routes = routeIndex >= 0 ? [state.route[routeIndex]] : state.route;

      let sumLat = 0,
        sumLng = 0,
        count = 0;
      routes.forEach((route) => {
        route.wp.forEach((wp) => {
          sumLat += wp.pos[0];
          sumLng += wp.pos[1];
          count++;
        });
      });
      if (count === 0) return;

      const cLat = sumLat / count;
      const cLng = sumLng / count;
      const cosLat = Math.cos((cLat * Math.PI) / 180);
      const mPerDegLat = 111320;
      const mPerDegLng = 111320 * cosLat;

      const cosA = Math.cos(angleRad);
      const sinA = Math.sin(angleRad);

      // Yaw is NED/aeronautic convention: 0=North, clockwise positive.
      // Position rotates CCW for positive angleDeg (math convention).
      // To keep both consistent, negate angleDeg when rotating yaw.
      // Normalize result to [-180, 180).
      const rotateYaw = (yawDeg) => {
        const r = (((yawDeg - angleDeg) % 360) + 360) % 360;
        return r >= 180 ? r - 360 : r;
      };

      routes.forEach((route) => {
        route.wp.forEach((wp) => {
          // Project to local meters relative to centroid
          const dx = (wp.pos[1] - cLng) * mPerDegLng;
          const dy = (wp.pos[0] - cLat) * mPerDegLat;
          // Rotate position
          const rx = dx * cosA - dy * sinA;
          const ry = dx * sinA + dy * cosA;
          // Back to lat/lng
          wp.pos[0] = cLat + ry / mPerDegLat;
          wp.pos[1] = cLng + rx / mPerDegLng;
          // Rotate yaw: direct field
          if (wp.yaw != null) wp.yaw = rotateYaw(wp.yaw);
          // Rotate yaw: inside action object
          if (wp.action?.yaw != null) wp.action.yaw = rotateYaw(wp.action.yaw);
        });
      });
    },

    // Translate all waypoints by delta lat/lng
    translateMission(state, action) {
      const { deltaLat, deltaLng, routeIndex } = action.payload;
      const routes = routeIndex >= 0 ? [state.route[routeIndex]] : state.route;

      routes.forEach((route) => {
        route.wp.forEach((wp) => {
          wp.pos[0] += deltaLat;
          wp.pos[1] += deltaLng;
        });
      });
    },

    // Batch-update waypoint altitudes (used by MissionTransformDialog altitude transforms)
    applyAltitudeUpdates(state, action) {
      const updates = action.payload;
      if (!Array.isArray(updates)) return;
      updates.forEach(({ routeIndex, wpIndex, altitude }) => {
        if (state.route[routeIndex]?.wp[wpIndex]?.pos && Number.isFinite(altitude)) {
          state.route[routeIndex].wp[wpIndex].pos[2] = altitude;
        }
      });
    },

    // Batch-replace route waypoint lists (used when inserting terrain-clearance waypoints)
    applyRouteWaypoints(state, action) {
      const routeUpdates = action.payload;
      if (!Array.isArray(routeUpdates)) return;
      routeUpdates.forEach(({ routeIndex, wp }) => {
        if (state.route[routeIndex] && Array.isArray(wp)) {
          state.route[routeIndex].wp = wp;
        }
      });
    },
  },
  extraReducers: (builder) => {
    builder.addCase(applyUavTypeDefaults.fulfilled, (state, action) => {
      const { routeIndex, uav, allowedKeys, allowedWpKeys, defaults, speedMeta } = action.payload;
      const route = state.route[routeIndex];
      if (!route) return;
      // Ignore stale responses if the user switched UAVs while the request was in flight.
      if (uav !== undefined && route.uav !== uav) return;

      if (route.task_id && speedMeta) {
        state.routeSpeedMeta[route.task_id] = speedMeta;
      }

      // Strip unsupported waypoint params (e.g. wp.speed when switching to a v1 robot that
      // does not support per-waypoint speed), so hidden fields never cause a 400 on load.
      if (Array.isArray(allowedWpKeys)) {
        const allowedWp = new Set(allowedWpKeys);
        const CATALOG_WP_KEYS = ['speed', 'gimbal', 'mode_turn'];
        for (const wp of route.wp ?? []) {
          for (const key of CATALOG_WP_KEYS) {
            if (key in wp && !allowedWp.has(key)) {
              delete wp[key];
            }
          }
        }
        if (route.task_id && !allowedWp.has('speed')) {
          state.perWpSpeedByTask[route.task_id] = false;
        }
      }

      const current = route.attributes || {};
      const currentKeys = Object.keys(current);
      if (currentKeys.length === 0) {
        route.attributes = { ...defaults };
        return;
      }

      // Keep valid attributes on loaded/reassigned routes, but strip any attribute that this
      // device cannot carry (e.g. mode_gimbal on a UAV without gimbal) — otherwise it stays
      // hidden from RouteOptions and the server rejects the mission on load.
      const allowed = new Set(allowedKeys);
      if (currentKeys.some((key) => !allowed.has(key))) {
        const filtered = {};
        for (const key of currentKeys) {
          if (allowed.has(key)) filtered[key] = current[key];
        }
        route.attributes = filtered;
      }
    });
  },
});

export { actions as missionActions };
export { missionReducerBase as missionReducer };
