import { Fragment, memo, useCallback, useEffect, useMemo } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import { useThree } from '@react-three/fiber';
import * as THREE from 'three';

import { missionActions, sessionActions } from '../../store';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { Line } from '@react-three/drei';
import { collectRouteTelemetry, computeRouteEndpoints } from '../../common/util/missionEndpoints';
import { splitRouteSegments } from '../../common/util/routeSegments';
import { resolveRouteWaypointPoses } from '../../common/util/waypointPose';

import NumberedSphere from '../primitives/NumberedSphere';
import R3FWaypointGhost, { focusCameraOnScenePoint } from './R3FWaypointGhost';
import { MISSION_OVERLAY_NAME } from './ghostSimState';
import { LatLon2XYZ, LatLon2XYZObj } from '../core/conversion';
import {
  deviceSceneAltitude,
  getTerrainOriginElevAmsl,
  useTerrainHeight,
} from '../core/terrainHeight';

const HIDE_RADIUS = 3; // meters: hide waypoint sphere when a device is within this distance
const HIDE_RADIUS_SQ = HIDE_RADIUS * HIDE_RADIUS;

function routesTowaypoints(routesXYZ, originalRoutes, getTerrainHeight) {
  const waypoints = [];
  routesXYZ.forEach((rt, indexRt) => {
    const origRoute = originalRoutes[indexRt];
    if (!origRoute) return;
    const poses = resolveRouteWaypointPoses(origRoute);
    const color = routeColor(routeColorKey(origRoute, indexRt));
    const wpCount = rt.length;

    rt.forEach((wp, indexWp) => {
      const origPos = origRoute.wp?.[indexWp]?.pos;
      const groundY = origPos ? getTerrainHeight(origPos[0], origPos[1]) : 0;
      const pose = poses[indexWp];
      const feature = {
        id: indexWp,
        route_id: indexRt,
        name: origRoute.name,
        yaw: pose?.yaw ?? null,
        yawSource: pose?.yawSource ?? 'auto',
        hasExplicitYaw: Boolean(pose?.hasExplicitYaw),
        gimbal_pitch: pose?.gimbalPitch ?? null,
        gimbalSource: pose?.gimbalSource ?? 'default',
        hasExplicitGimbal: Boolean(pose?.hasExplicitGimbal),
        hasPhoto: Boolean(pose?.hasPhoto),
        isRecording: Boolean(pose?.isRecording),
        type: pose?.type ?? null,
        color,
      };
      waypoints.push({
        routeIndex: indexRt,
        wpIndex: indexWp,
        wpCount,
        taskId: origRoute.task_id ?? null,
        routeName: origRoute.name ?? '',
        uav: origRoute.uav ?? '',
        rawAlt: Number(origPos?.[2] ?? 0),
        color,
        x: wp[0],
        y: wp[2],
        z: -wp[1],
        position: [wp[0], wp[2], -wp[1]],
        groundY,
        pose,
        properties: feature,
      });
    });
  });
  return waypoints;
}

function routesToLineRuns(routesXYZ, routes) {
  return routesXYZ.flatMap((rt, routeIndex) => {
    const points = rt.map((point) => [point[0], point[2], -point[1]]);
    const color = routeColor(routeColorKey(routes[routeIndex], routeIndex));
    return splitRouteSegments(points, routes[routeIndex]?.wp).map((run, runIndex) => ({
      key: `route-${routeIndex}-seg-${runIndex}-${run.dashed ? 'dash' : 'solid'}`,
      points: run.points,
      dashed: run.dashed,
      color,
    }));
  });
}

// Resolves the 3D scene Y baseline for each route so waypoints match both the terrain DEM
// and the elevation profile:
// - AMSL routes: y = wp.alt - originElevAmsl (or wp.alt on flat maps)
// - Relative routes with an assigned vehicle that has telemetry: terrain height at vehicle home
//   (or current GPS position), matching `deviceSceneAltitude`
// - Relative routes without an assigned vehicle: terrain height at WP 0 of the takeoff route
function resolveRouteBaseY(routes, devices, positions, getTerrainHeight, originElevAmsl) {
  const devicesByName = new Map();
  Object.values(devices || {}).forEach((dev) => {
    if (dev?.name) devicesByName.set(dev.name, dev);
  });

  // First route per UAV acts as its takeoff route when the vehicle has no live telemetry
  const firstRouteByUav = new Map();
  routes.forEach((rt, idx) => {
    if (rt?.uav && !firstRouteByUav.has(rt.uav) && rt.wp?.length > 0) {
      firstRouteByUav.set(rt.uav, idx);
    }
  });

  return routes.map((rt, idx) => {
    if (rt?.altitude_ref === 'amsl') {
      return originElevAmsl !== null ? -originElevAmsl : 0;
    }

    if (rt?.uav) {
      const dev = devicesByName.get(rt.uav);
      const pos = dev ? positions?.[dev.id] : null;
      const home = pos?.attributes?.home;
      if (Array.isArray(home) && Number.isFinite(home[0]) && Number.isFinite(home[1])) {
        return getTerrainHeight(home[0], home[1]);
      }
      if (Number.isFinite(pos?.latitude) && Number.isFinite(pos?.longitude)) {
        return getTerrainHeight(pos.latitude, pos.longitude);
      }
    }

    const homeIdx = rt?.uav && firstRouteByUav.has(rt.uav) ? firstRouteByUav.get(rt.uav) : idx;
    const wp0 = routes[homeIdx]?.wp?.[0]?.pos ?? rt?.wp?.[0]?.pos;
    return wp0 ? getTerrainHeight(wp0[0], wp0[1]) : 0;
  });
}

function routesToXYZ(origin, routes, routeBaseY) {
  return routes.map((rt, idx) => {
    const baseY = routeBaseY[idx] ?? 0;
    const position = rt.wp.map((wp) => ({
      lng: wp.pos[1],
      lat: wp.pos[0],
      alt: baseY + Number(wp.pos[2] ?? 0),
    }));
    return LatLon2XYZ(origin, position);
  });
}

const EMPTY_ROUTES = [];

// Isolated from R3FMission so live telemetry only re-checks waypoint label proximity
// and never rebuilds route lines or drop-line BufferGeometries.
const MissionWaypoints = memo(
  ({ routeWP, origin3d, getTerrainHeight, selectedRouteId, selectedWpId, onSelectWp, live }) => {
    const hiddenKey = useSelector((state) => {
      if (!live || routeWP.length === 0) return '';
      const positionList = Object.values(state.session.positions);
      if (positionList.length === 0) return '';
      const pos = positionList.map((item) => {
        const lng = item.hasOwnProperty('longitude') ? item.longitude : origin3d.lng;
        const lat = item.hasOwnProperty('latitude') ? item.latitude : origin3d.lat;
        return {
          ...item,
          lng,
          lat,
          alt: deviceSceneAltitude(item, lat, lng, getTerrainHeight),
        };
      });
      const devicePositionsXYZ = LatLon2XYZObj(origin3d, pos, 1000);
      if (devicePositionsXYZ.length === 0) return '';

      const hidden = [];
      for (let i = 0; i < routeWP.length; i++) {
        const wp = routeWP[i];
        for (let j = 0; j < devicePositionsXYZ.length; j++) {
          const devPos = devicePositionsXYZ[j].pos;
          const dx = devPos[0] - wp.x;
          const dy = devPos[2] - wp.y;
          const dz = -devPos[1] - wp.z;
          if (dx * dx + dy * dy + dz * dz < HIDE_RADIUS_SQ) {
            hidden.push(i);
            break;
          }
        }
      }
      return hidden.length > 0 ? hidden.join(',') : '';
    });

    const hiddenSet = useMemo(
      () => (hiddenKey ? new Set(hiddenKey.split(',').map(Number)) : null),
      [hiddenKey],
    );

    return routeWP.map((wp, index) => {
      const clearance = wp.y - wp.groundY;
      const isSubmerged = clearance < -0.2;
      const isSelected = wp.routeIndex === selectedRouteId && wp.wpIndex === selectedWpId;
      return (
        <Fragment key={`wp-${wp.routeIndex}-${wp.wpIndex}`}>
          <NumberedSphere
            position={wp.position}
            properties={wp.properties}
            hideLabel={hiddenSet ? hiddenSet.has(index) : false}
            isSelected={isSelected}
            onSelect={onSelectWp}
          />
          {Math.abs(clearance) > 0.2 && (
            <mesh
              position={[wp.x, wp.groundY + 0.1, wp.z]}
              rotation={[-Math.PI / 2, 0, 0]}
              renderOrder={2}
            >
              <ringGeometry args={[0.25, 0.45, 16]} />
              <meshBasicMaterial
                color={isSubmerged ? '#00e5c8' : isSelected ? '#ffffff' : '#ffffff'}
                transparent
                opacity={isSelected ? 0.85 : isSubmerged ? 0.75 : 0.5}
                side={THREE.DoubleSide}
                depthWrite={false}
              />
            </mesh>
          )}
        </Fragment>
      );
    });
  },
);

// `positions` ({ [deviceId]: position }): what the routes' ground level and their approach lines are measured from.
// The live ones unless given. With them the plan is one already flown (a report): it is only drawn, so nothing of it
// depends on live telemetry and its waypoints do not select those of the plan in the editor.
const R3FMission = ({ routes = EMPTY_ROUTES, showGhost = true, positions }) => {
  const live = positions === undefined;
  const dispatch = useDispatch();
  const { invalidate } = useThree();
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const sceneRange = useSelector((state) => state.session.scene3d.range);
  const selectedRouteId = useSelector((state) =>
    live && state.mission.selectpoint?.id >= 0 ? state.mission.selectpoint.route_id : -1,
  );
  const selectedWpId = useSelector((state) =>
    live && state.mission.selectpoint?.id >= 0 ? state.mission.selectpoint.id : -1,
  );
  const getTerrainHeight = useTerrainHeight();

  const handleSelectWp = useCallback(
    (props) => {
      dispatch(
        missionActions.selectpoint({
          id: props.id,
          route_id: props.route_id,
          ts: Date.now(),
        }),
      );
    },
    [dispatch],
  );

  // Primitive selector: R3FMission only re-renders when a route's resolved base altitude
  // actually changes, not on every live telemetry tick.
  const routeBaseYKey = useSelector((state) => {
    if (routes.length === 0) return '';
    const originElevAmsl = getTerrainOriginElevAmsl();
    const baseY = resolveRouteBaseY(
      routes,
      state.devices.items,
      positions ?? state.session.positions,
      getTerrainHeight,
      originElevAmsl,
    );
    return baseY.map((v) => v.toFixed(2)).join(',');
  });

  // Primitive selector: quantized telemetry for assigned UAVs (approach & RTH dashed paths).
  const routeTelemetryJson = useSelector((state) => {
    if (routes.length === 0) return '{}';
    return JSON.stringify(
      collectRouteTelemetry(routes, state.devices.items, positions ?? state.session.positions),
    );
  });
  const routeTelemetry = useMemo(() => JSON.parse(routeTelemetryJson), [routeTelemetryJson]);

  const routesXYZ = useMemo(() => {
    if (routes.length === 0) return [];
    const baseY = routeBaseYKey ? routeBaseYKey.split(',').map(Number) : [];
    return routesToXYZ(origin3d, routes, baseY);
  }, [routes, origin3d, routeBaseYKey]);

  const endpointLines = useMemo(() => {
    if (routes.length === 0 || routesXYZ.length === 0) return [];
    const baseY = routeBaseYKey ? routeBaseYKey.split(',').map(Number) : [];
    const endpoints = computeRouteEndpoints(routes, routeTelemetry);
    const toScene = (pt) => [pt[0], pt[2], -pt[1]];
    const geoToScene = (lat, lon, alt) =>
      toScene(LatLon2XYZ(origin3d, [{ lat, lng: lon, alt }])[0]);
    const lines = [];

    for (const ep of endpoints) {
      const rtXYZ = routesXYZ[ep.routeIndex];
      if (!rtXYZ || rtXYZ.length === 0) continue;
      const color = routeColor(routeColorKey(routes[ep.routeIndex], ep.routeIndex));
      const firstPt = toScene(rtXYZ[0]);
      const lastPt = toScene(rtXYZ[rtXYZ.length - 1]);

      if (ep.approach) {
        const { from, mode, fromPrevTask } = ep.approach;
        const fromAlt = fromPrevTask
          ? (baseY[ep.routeIndex] ?? 0) + from[2]
          : getTerrainHeight(from[0], from[1]) + from[2];
        const startPt = geoToScene(from[0], from[1], fromAlt);
        const horizDist = Math.hypot(firstPt[0] - startPt[0], firstPt[2] - startPt[2]);
        const vertDist = Math.abs(firstPt[1] - startPt[1]);

        if (horizDist > 0.3 || vertDist > 0.3) {
          const pts =
            mode === 'safely' && horizDist > 0.5 && firstPt[1] > startPt[1] + 0.5
              ? [startPt, [startPt[0], firstPt[1], startPt[2]], firstPt]
              : [startPt, firstPt];
          lines.push({ key: `approach-${ep.routeIndex}`, points: pts, color });
        }
      }

      if (ep.finish) {
        if (ep.finish.kind === 'rth') {
          const [homeLat, homeLon] = ep.finish.to;
          const homeGroundY = getTerrainHeight(homeLat, homeLon);
          const homePt = geoToScene(homeLat, homeLon, homeGroundY);
          const horizDist = Math.hypot(homePt[0] - lastPt[0], homePt[2] - lastPt[2]);
          const cruiseY = Math.max(lastPt[1], homePt[1]);
          const pts =
            horizDist > 0.5 ? [lastPt, [homePt[0], cruiseY, homePt[2]], homePt] : [lastPt, homePt];
          lines.push({ key: `rth-${ep.routeIndex}`, points: pts, color });
        } else if (ep.finish.kind === 'return_first') {
          lines.push({ key: `return-first-${ep.routeIndex}`, points: [lastPt, firstPt], color });
        } else if (ep.finish.kind === 'land') {
          const groundY = getTerrainHeight(ep.finish.from[0], ep.finish.from[1]);
          if (lastPt[1] > groundY + 0.3) {
            lines.push({
              key: `land-${ep.routeIndex}`,
              points: [lastPt, [lastPt[0], groundY, lastPt[2]]],
              color,
            });
          }
        }
      }
    }
    return lines;
  }, [routes, routesXYZ, routeBaseYKey, routeTelemetry, origin3d, getTerrainHeight]);

  const routeWP = useMemo(() => {
    return routesXYZ.length > 0 ? routesTowaypoints(routesXYZ, routes, getTerrainHeight) : [];
  }, [routesXYZ, routes, getTerrainHeight]);

  const selectedWp = useMemo(() => {
    if (selectedRouteId < 0 || selectedWpId < 0) return null;
    return (
      routeWP.find((w) => w.routeIndex === selectedRouteId && w.wpIndex === selectedWpId) ?? null
    );
  }, [routeWP, selectedRouteId, selectedWpId]);

  useEffect(() => {
    invalidate();
  }, [routeWP, selectedWp, showGhost, invalidate]);

  // Frame a waypoint in 3D when requested from the mission sidebar (`MyLocationIcon`).
  useEffect(() => {
    const handleFocusWp = (event) => {
      const { routeIndex, wpIndex } = event.detail ?? {};
      const wp = routeWP.find((w) => w.routeIndex === routeIndex && w.wpIndex === wpIndex);
      if (!wp) return;
      const origPos = routes[routeIndex]?.wp?.[wpIndex]?.pos;
      const maxRange = Math.max(sceneRange || 1000, 1000) * 0.85;
      if (origPos && Math.hypot(wp.x, wp.z) > maxRange) {
        dispatch(
          sessionActions.updateScene3dOrigin({
            lat: origPos[0],
            lng: origPos[1],
            alt: origin3d?.alt ?? 0,
          }),
        );
        focusCameraOnScenePoint(0, wp.y, 0, wp.pose?.yaw ?? null);
      } else {
        focusCameraOnScenePoint(wp.x, wp.y, wp.z, wp.pose?.yaw ?? null);
      }
    };
    window.addEventListener('camera-focus-waypoint', handleFocusWp);
    return () => window.removeEventListener('camera-focus-waypoint', handleFocusWp);
  }, [routeWP, routes, sceneRange, origin3d?.alt, dispatch]);

  const routeLineRuns = useMemo(() => {
    return routesXYZ.length > 0 ? routesToLineRuns(routesXYZ, routes) : [];
  }, [routesXYZ, routes]);

  // Batched vertical drop lines from every elevated or submerged waypoint to ground (1 draw call).
  const { aboveDropGeo, belowDropGeo } = useMemo(() => {
    const buildGeo = (list) => {
      if (list.length === 0) return null;
      const positions = new Float32Array(list.length * 6);
      list.forEach((wp, i) => {
        const idx = i * 6;
        positions[idx] = wp.x;
        positions[idx + 1] = wp.y;
        positions[idx + 2] = wp.z;
        positions[idx + 3] = wp.x;
        positions[idx + 4] = wp.groundY + 0.08;
        positions[idx + 5] = wp.z;
      });
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      return geo;
    };
    return {
      aboveDropGeo: buildGeo(routeWP.filter((wp) => wp.y - wp.groundY > 0.2)),
      belowDropGeo: buildGeo(routeWP.filter((wp) => wp.y - wp.groundY < -0.2)),
    };
  }, [routeWP]);

  useEffect(() => {
    return () => {
      aboveDropGeo?.dispose();
      belowDropGeo?.dispose();
    };
  }, [aboveDropGeo, belowDropGeo]);

  return (
    <group name={MISSION_OVERLAY_NAME}>
      {aboveDropGeo && (
        <lineSegments geometry={aboveDropGeo} renderOrder={2}>
          <lineBasicMaterial color="#ffffff" transparent opacity={0.45} depthWrite={false} />
        </lineSegments>
      )}
      {belowDropGeo && (
        <lineSegments geometry={belowDropGeo} renderOrder={2}>
          <lineBasicMaterial color="#00e5c8" transparent opacity={0.7} depthWrite={false} />
        </lineSegments>
      )}

      {/* Waypoints */}
      <MissionWaypoints
        routeWP={routeWP}
        origin3d={origin3d}
        getTerrainHeight={getTerrainHeight}
        selectedRouteId={selectedRouteId}
        selectedWpId={selectedWpId}
        onSelectWp={live ? handleSelectWp : undefined}
        live={live}
      />

      {/* Simulated Ghost Drone + Playback + Gimbal POV + Target Raycast */}
      {live && showGhost && (
        <R3FWaypointGhost
          routes={routes}
          routeWP={routeWP}
          selectedRouteId={selectedRouteId}
          selectedWpId={selectedWpId}
        />
      )}

      {routeLineRuns.map((run) => (
        <Line
          key={run.key}
          points={run.points}
          color={run.color}
          linewidth={run.dashed ? 2.5 : 3}
          dashed={run.dashed}
          dashSize={run.dashed ? 2 : undefined}
          gapSize={run.dashed ? 1.5 : undefined}
          linecap={'round'}
          linejoin={'round'}
        />
      ))}
      {endpointLines.map((seg) => (
        <Line
          key={seg.key}
          points={seg.points}
          color={seg.color}
          linewidth={2}
          dashed
          dashSize={2}
          gapSize={2}
          transparent
          opacity={0.6}
        />
      ))}
    </group>
  );
};
export default R3FMission;
