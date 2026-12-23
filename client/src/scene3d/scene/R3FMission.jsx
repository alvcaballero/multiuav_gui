import { Fragment, useEffect, useMemo } from 'react';
import { useSelector } from 'react-redux';
import * as THREE from 'three';

import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { Line } from '@react-three/drei';

import NumberedSphere from '../primitives/NumberedSphere';
import { LatLon2XYZ, LatLon2XYZObj } from '../core/conversion';
import {
  deviceSceneAltitude,
  getTerrainOriginElevAmsl,
  useTerrainHeight,
} from '../core/terrainHeight';

const HIDE_RADIUS = 3; // meters: hide waypoint sphere when a device is within this distance

function createFeature(myroute, point) {
  let myYaw = null;
  let gimbal_pitch = null;
  if (
    myroute[point.routeid].wp[point.id].hasOwnProperty('action') &&
    myroute[point.routeid].wp[point.id].action?.hasOwnProperty('yaw')
  ) {
    myYaw = myroute[point.routeid].wp[point.id].action.yaw;
  } else if (myroute[point.routeid].wp[point.id].hasOwnProperty('yaw')) {
    myYaw = myroute[point.routeid].wp[point.id].yaw;
  }

  if (
    myroute[point.routeid].wp[point.id].hasOwnProperty('action') &&
    myroute[point.routeid].wp[point.id].action?.hasOwnProperty('gimbal')
  ) {
    gimbal_pitch = myroute[point.routeid].wp[point.id].action.gimbal;
  } else if (myroute[point.routeid].wp[point.id].hasOwnProperty('gimbal')) {
    gimbal_pitch = myroute[point.routeid].wp[point.id].gimbal;
  }

  return {
    id: point.id,
    route_id: point.routeid,
    name: myroute[point.routeid].name,
    yaw: myYaw,
    gimbal_pitch: gimbal_pitch,
    color: routeColor(routeColorKey(myroute[point.routeid], point.routeid)),
  };
}

function routesTowaypoints(myroute, originalRoutes, getTerrainHeight) {
  const waypoint = [];
  myroute.forEach((rt, indexRt) => {
    rt.forEach((wp, indexWp) => {
      const feature = createFeature(originalRoutes, { id: indexWp, routeid: indexRt });
      const origPos = originalRoutes[indexRt]?.wp?.[indexWp]?.pos;
      const groundY = origPos ? getTerrainHeight(origPos[0], origPos[1]) : 0;
      waypoint.push({
        x: wp[0],
        y: wp[2],
        z: -wp[1],
        groundY,
        properties: feature,
      });
    });
  });
  return waypoint;
}

function routesToLines(routes) {
  return routes.flatMap((rt) => {
    const line = rt.map((point) => [point[0], point[2], -point[1]]);
    return line.length >= 2 ? [line] : [];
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

const R3FMission = ({ routes = EMPTY_ROUTES }) => {
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const positions = useSelector((state) => state.session.positions);
  const devices = useSelector((state) => state.devices.items);
  const getTerrainHeight = useTerrainHeight();

  const devicePositionsXYZ = useMemo(() => {
    const pos = Object.values(positions).map((item) => {
      const lng = item.hasOwnProperty('longitude') ? item.longitude : origin3d.lng;
      const lat = item.hasOwnProperty('latitude') ? item.latitude : origin3d.lat;
      return {
        ...item,
        lng,
        lat,
        alt: deviceSceneAltitude(item, lat, lng, getTerrainHeight),
      };
    });
    return LatLon2XYZObj(origin3d, pos, 1000);
  }, [positions, origin3d, getTerrainHeight]);

  const routesXYZ = useMemo(() => {
    if (routes.length === 0) return [];
    const originElevAmsl = getTerrainOriginElevAmsl();
    const baseY = resolveRouteBaseY(routes, devices, positions, getTerrainHeight, originElevAmsl);
    return routesToXYZ(origin3d, routes, baseY);
  }, [routes, origin3d, devices, positions, getTerrainHeight]);

  const routeWP = useMemo(() => {
    return routesXYZ.length > 0 ? routesTowaypoints(routesXYZ, routes, getTerrainHeight) : [];
  }, [routesXYZ, routes, getTerrainHeight]);

  const routeLines = useMemo(() => {
    return routesXYZ.length > 0 ? routesToLines(routesXYZ) : [];
  }, [routesXYZ]);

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
    <Fragment>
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
      {/* Waypoints*/}
      {routeWP.map((wp, index) => {
        const hideLabel = devicePositionsXYZ.some((dev) => {
          const dx = dev.pos[0] - wp.x;
          const dy = dev.pos[1] - wp.y;
          const dz = dev.pos[2] - wp.z;
          return Math.sqrt(dx * dx + dy * dy + dz * dz) < HIDE_RADIUS;
        });
        const clearance = wp.y - wp.groundY;
        const isSubmerged = clearance < -0.2;
        return (
          <Fragment key={'wp' + index}>
            <NumberedSphere
              position={[wp.x, wp.y, wp.z]}
              properties={wp.properties}
              hideLabel={hideLabel}
            />
            {Math.abs(clearance) > 0.2 && (
              <mesh
                position={[wp.x, wp.groundY + 0.1, wp.z]}
                rotation={[-Math.PI / 2, 0, 0]}
                renderOrder={2}
              >
                <ringGeometry args={[0.25, 0.45, 16]} />
                <meshBasicMaterial
                  color={isSubmerged ? '#00e5c8' : '#ffffff'}
                  transparent
                  opacity={isSubmerged ? 0.75 : 0.5}
                  side={THREE.DoubleSide}
                  depthWrite={false}
                />
              </mesh>
            )}
          </Fragment>
        );
      })}

      {routeLines.map((line, index) => (
        <Fragment key={'line' + index}>
          <Line
            points={line}
            color={routeColor(routeColorKey(routes[index], index))}
            linewidth={3}
            linecap={'round'}
            linejoin={'round'}
          />
        </Fragment>
      ))}
    </Fragment>
  );
};
export default R3FMission;
