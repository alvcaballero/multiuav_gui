import { useEffect, useMemo, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import * as THREE from 'three';
import { useFrame, useThree } from '@react-three/fiber';
import * as maplibregl from 'maplibre-gl';
import { calculateDistanceMercatorToMeters, XYZ2LatLon } from './conversion';
import { radialFogCenter } from './radialFog';

const DEFAULT_ZOOM = 17;
const GRID = 7; // 7x7 tiles centered on origin (~5.3 km at lat 37°)
const MAX_CACHED_TEXTURES = 200;
const defaultTileUrl = (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`;

const TEXTURE_LOADER = new THREE.TextureLoader();
TEXTURE_LOADER.setCrossOrigin('anonymous');
const TEXTURE_CACHE = new Map();

const cacheTexture = (url, texture) => {
  if (TEXTURE_CACHE.size >= MAX_CACHED_TEXTURES) {
    const oldestKey = TEXTURE_CACHE.keys().next().value;
    TEXTURE_CACHE.get(oldestKey)?.dispose();
    TEXTURE_CACHE.delete(oldestKey);
  }
  TEXTURE_CACHE.set(url, texture);
};

// Converts lat/lng to OSM tile coordinates at given zoom
const lngLatToTile = (lng, lat, zoom) => {
  const n = Math.pow(2, zoom);
  const x = Math.floor(((lng + 180) / 360) * n);
  const latRad = (lat * Math.PI) / 180;
  const y = Math.floor(((1 - Math.log(Math.tan(latRad) + 1 / Math.cos(latRad)) / Math.PI) / 2) * n);
  return { x, y };
};

// Returns the lat/lng of the NW corner of a tile
const tileToLngLat = (tx, ty, zoom) => {
  const n = Math.pow(2, zoom);
  const lng = (tx / n) * 360 - 180;
  const latRad = Math.atan(Math.sinh(Math.PI * (1 - (2 * ty) / n)));
  const lat = (latRad * 180) / Math.PI;
  return { lng, lat };
};

// Computes the center lat/lng of a tile
const tileCenterLngLat = (tx, ty, zoom) => {
  const nw = tileToLngLat(tx, ty, zoom);
  const se = tileToLngLat(tx + 1, ty + 1, zoom);
  return {
    lng: (nw.lng + se.lng) / 2,
    lat: (nw.lat + se.lat) / 2,
  };
};

// Computes width/height in meters of a tile
const tileSizeMeters = (tx, ty, zoom) => {
  const nw = tileToLngLat(tx, ty, zoom);
  const se = tileToLngLat(tx + 1, ty + 1, zoom);

  const origin = maplibregl.MercatorCoordinate.fromLngLat({ lng: nw.lng, lat: nw.lat }, 0);
  const east = maplibregl.MercatorCoordinate.fromLngLat({ lng: se.lng, lat: nw.lat }, 0);
  const south = maplibregl.MercatorCoordinate.fromLngLat({ lng: nw.lng, lat: se.lat }, 0);

  const dE = calculateDistanceMercatorToMeters(origin, east);
  const dS = calculateDistanceMercatorToMeters(origin, south);

  return { width: Math.abs(dE.x), height: Math.abs(dS.y) };
};

// Computes XZ offset of a tile center relative to scene origin (in meters)
const tileOffsetFromOrigin = (tx, ty, zoom, sceneOrigin) => {
  const center = tileCenterLngLat(tx, ty, zoom);
  const originMerc = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: sceneOrigin.lng, lat: sceneOrigin.lat },
    0,
  );
  const centerMerc = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: center.lng, lat: center.lat },
    0,
  );
  const d = calculateDistanceMercatorToMeters(originMerc, centerMerc);
  return { x: d.x, z: -d.y }; // R3F: X=east, Z=-north
};

// Single tile mesh — loads asynchronously with per-tile error isolation so one failed
// tile (network drop or OSM rate limit) never unmounts the rest of the ground.
const TileMesh = ({ url, offsetX, offsetZ, width, height }) => {
  const { invalidate } = useThree();
  const [texture, setTexture] = useState(() => TEXTURE_CACHE.get(url) ?? null);
  const [failed, setFailed] = useState(false);

  useEffect(() => {
    const cached = TEXTURE_CACHE.get(url);
    if (cached) {
      setTexture(cached);
      setFailed(false);
      invalidate();
      return undefined;
    }

    let cancelled = false;
    setTexture(null);
    setFailed(false);

    const load = () => {
      TEXTURE_LOADER.load(
        url,
        (tex) => {
          tex.colorSpace = THREE.SRGBColorSpace;
          cacheTexture(url, tex);
          if (!cancelled) {
            setTexture(tex);
            setFailed(false);
            invalidate();
          }
        },
        undefined,
        () => {
          if (!cancelled) {
            setFailed(true);
            invalidate();
          }
        },
      );
    };

    load();
    const handleOnline = () => {
      if (!TEXTURE_CACHE.has(url)) load();
    };
    window.addEventListener('online', handleOnline);

    return () => {
      cancelled = true;
      window.removeEventListener('online', handleOnline);
    };
  }, [url, invalidate]);

  return (
    <mesh rotation={[-Math.PI / 2, 0, 0]} position={[offsetX, 0.0, offsetZ]} receiveShadow>
      <planeGeometry args={[width, height]} />
      <meshStandardMaterial
        key={texture ? 'loaded' : 'fallback'}
        map={texture}
        color={texture ? '#ffffff' : failed ? '#d6d0c6' : '#e4e0d8'}
        roughness={0.9}
        metalness={0.0}
      />
    </mesh>
  );
};

const MapTileGround = ({ tileUrl = defaultTileUrl, zoom = DEFAULT_ZOOM, controlsRef }) => {
  const origin = useSelector((state) => state.session.scene3d.origin);
  const { camera, invalidate } = useThree();

  const originTile = useMemo(
    () => (origin ? lngLatToTile(origin.lng, origin.lat, zoom) : null),
    [origin, zoom],
  );

  // Dynamically follows the orbit target (or camera) as it moves past the origin so drones never
  // fly off the edge of the static 7x7 tile patch.
  const [centerTile, setCenterTile] = useState(originTile);
  const centerTileRef = useRef(centerTile);

  useEffect(() => {
    centerTileRef.current = originTile;
    setCenterTile(originTile);
  }, [originTile]);

  useEffect(
    () => () => {
      radialFogCenter.x = 0;
      radialFogCenter.z = 0;
    },
    [],
  );

  useFrame(() => {
    if (!origin) return;
    const target = controlsRef?.current?.target ?? camera.position;
    radialFogCenter.x = target.x;
    radialFogCenter.z = target.z;

    const { lat, lng } = XYZ2LatLon(origin, target.x, target.z);
    const next = lngLatToTile(lng, lat, zoom);
    const prev = centerTileRef.current;
    if (!prev || next.x !== prev.x || next.y !== prev.y) {
      centerTileRef.current = next;
      setCenterTile(next);
      invalidate();
    }
  });

  const activeCenter = centerTile ?? originTile;

  const tiles = useMemo(() => {
    if (!origin || !activeCenter) return [];
    const half = Math.floor(GRID / 2);
    const result = [];

    for (let dy = -half; dy <= half; dy++) {
      for (let dx = -half; dx <= half; dx++) {
        const tx = activeCenter.x + dx;
        const ty = activeCenter.y + dy;
        const url = tileUrl(zoom, tx, ty);
        const offset = tileOffsetFromOrigin(tx, ty, zoom, origin);
        const size = tileSizeMeters(tx, ty, zoom);
        result.push({ url, offset, size, key: url });
      }
    }
    return result;
  }, [origin, activeCenter, tileUrl, zoom]);

  return (
    <>
      {tiles.map(({ url, offset, size, key }) => (
        <TileMesh
          key={key}
          url={url}
          offsetX={offset.x}
          offsetZ={offset.z}
          width={size.width}
          height={size.height}
        />
      ))}
    </>
  );
};

export default MapTileGround;
