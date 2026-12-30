import { useEffect, useMemo } from 'react';
import { useSelector } from 'react-redux';
import { useTheme } from '@mui/material/styles';
import { Line } from '@react-three/drei';
import * as THREE from 'three';

import { geofenceToFeature } from '../../map/core/mapUtil';
import { LatLon2XYZ } from '../core/conversion';
import { useTerrainHeight } from '../core/terrainHeight';

const MIN_HEIGHT = 120; // m
const ABOVE_PLAN = 20; // m over the highest waypoint of the plan
const STEP = 20; // m between wall vertices, so a long side follows the terrain
const BASE_OPACITY = 0.4;

// the walls are a picture: they must not swallow the clicks of the picker, the inspector or the device selection
const noRaycast = () => null;

/** `[[lng, lat], …]` of a geofence → ground points in scene coordinates (X east, Y up, Z south). */
const groundLine = (coordinates, origin, getTerrainHeight) => {
  const corners = LatLon2XYZ(
    origin,
    coordinates.map(([lng, lat]) => ({ lng, lat, alt: 0 })),
  );
  const points = [];
  for (let i = 0; i < coordinates.length - 1; i += 1) {
    const [x0, y0] = corners[i];
    const [x1, y1] = corners[i + 1];
    const steps = Math.max(1, Math.ceil(Math.hypot(x1 - x0, y1 - y0) / STEP));
    // the closing point of a side is the first one of the next
    const last = i === coordinates.length - 2 ? steps : steps - 1;
    for (let j = 0; j <= last; j += 1) {
      const f = j / steps;
      const lng = coordinates[i][0] + (coordinates[i + 1][0] - coordinates[i][0]) * f;
      const lat = coordinates[i][1] + (coordinates[i + 1][1] - coordinates[i][1]) * f;
      points.push([x0 + (x1 - x0) * f, getTerrainHeight(lat, lng), -(y0 + (y1 - y0) * f)]);
    }
  }
  return points;
};

/** A vertical strip over `points`, opaque at the ground and gone at the top: the zone has no ceiling. */
const wallGeometry = (points, height, color) => {
  const { r, g, b } = new THREE.Color(color);
  const positions = [];
  const colors = [];
  const indices = [];
  points.forEach(([x, y, z], i) => {
    positions.push(x, y, z, x, y + height, z);
    colors.push(r, g, b, BASE_OPACITY, r, g, b, 0);
    if (i === 0) return;
    const low = (i - 1) * 2;
    indices.push(low, low + 2, low + 1, low + 1, low + 2, low + 3);
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 4));
  geometry.setIndex(indices);
  return geometry;
};

const Wall = ({ points, height, color }) => {
  const geometry = useMemo(() => wallGeometry(points, height, color), [points, height, color]);
  useEffect(() => () => geometry.dispose(), [geometry]);

  return (
    <>
      <mesh geometry={geometry} raycast={noRaycast}>
        <meshBasicMaterial
          vertexColors
          transparent
          depthWrite={false}
          side={THREE.DoubleSide}
          toneMapped={false}
        />
      </mesh>
      <Line points={points} color={color} lineWidth={2} raycast={noRaycast} />
    </>
  );
};

/** The geofences not hidden on the map, as walls standing on the ground. */
const R3FGeofences = ({ routes }) => {
  const theme = useTheme();
  const geofences = useSelector((state) => state.geofences.items);
  const origin = useSelector((state) => state.session.scene3d.origin);
  const getTerrainHeight = useTerrainHeight();

  const walls = useMemo(
    () =>
      Object.values(geofences)
        .filter((geofence) => !geofence.attributes?.hide)
        .map((geofence) => {
          const { geometry, properties } = geofenceToFeature(theme, geofence);
          const coordinates =
            geometry.type === 'Polygon' ? geometry.coordinates[0] : geometry.coordinates;
          return {
            id: geofence.id,
            color: properties.color,
            points: groundLine(coordinates, origin, getTerrainHeight),
          };
        }),
    [geofences, origin, getTerrainHeight, theme],
  );

  // only how tall they are drawn: heights over sea level would not compare with these
  const height = Math.max(
    MIN_HEIGHT,
    ...routes
      .filter((route) => route.altitude_ref !== 'amsl')
      .flatMap((route) => (route.wp ?? []).map((wp) => Number(wp.pos?.[2] ?? 0) + ABOVE_PLAN)),
  );

  return walls.map((wall) => (
    <Wall key={wall.id} points={wall.points} height={height} color={wall.color} />
  ));
};

export default R3FGeofences;
