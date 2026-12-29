import { useEffect, useMemo, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import * as THREE from 'three';
import { useFrame, useThree } from '@react-three/fiber';
import * as maplibregl from 'maplibre-gl';
import { calculateDistanceMercatorToMeters, XYZ2LatLon } from './conversion';
import { radialFogCenter } from './radialFog';
import { activeTerrainGroupRef, setActiveTerrainSampler } from './terrainHeight';

const DEFAULT_ZOOM = 16;
const DEM_ZOOM = 14;
const GRID = 7; // 7x7 tiles at z16 (~3.4 km at lat 37°)
const SEGMENTS = 32; // vertices per tile edge (33x33 grid)
const DEM_SIZE = 256;
const MAX_CACHED_TEXTURES = 200;
const MAX_CACHED_DEM = 64;
const REF_ELEV_RESET_DISTANCE_M = 10000; // keep vertical reference stable during floating-origin shifts

const approxDistanceMeters = (a, b) => {
  const cosLat = Math.cos(((a.lat + b.lat) * 0.5 * Math.PI) / 180);
  return Math.hypot(a.lat - b.lat, (a.lng - b.lng) * cosLat) * 111320;
};

const defaultTextureUrl = (z, x, y) =>
  `https://mt${(x + y) & 3}.google.com/vt/lyrs=s&hl=en&x=${x}&y=${y}&z=${z}&s=Ga`;
const terrariumUrl = (z, x, y) =>
  `https://s3.amazonaws.com/elevation-tiles-prod/terrarium/${z}/${x}/${y}.png`;

const TEXTURE_LOADER = new THREE.TextureLoader();
TEXTURE_LOADER.setCrossOrigin('anonymous');
const TEXTURE_CACHE = new Map();
const DEM_CACHE = new Map(); // key "z/x/y" -> Float32Array(256 * 256)
const DEM_INFLIGHT = new Map(); // key "z/x/y" -> Promise<Float32Array | null>

const cacheTexture = (url, texture) => {
  if (TEXTURE_CACHE.size >= MAX_CACHED_TEXTURES) {
    const oldestKey = TEXTURE_CACHE.keys().next().value;
    TEXTURE_CACHE.get(oldestKey)?.dispose();
    TEXTURE_CACHE.delete(oldestKey);
  }
  TEXTURE_CACHE.set(url, texture);
};

const cacheDem = (key, data) => {
  if (DEM_CACHE.size >= MAX_CACHED_DEM) {
    const oldestKey = DEM_CACHE.keys().next().value;
    DEM_CACHE.delete(oldestKey);
  }
  DEM_CACHE.set(key, data);
};

const lngLatToTileFloat = (lng, lat, zoom) => {
  const n = Math.pow(2, zoom);
  const x = ((lng + 180) / 360) * n;
  const latRad = (lat * Math.PI) / 180;
  const y = ((1 - Math.log(Math.tan(latRad) + 1 / Math.cos(latRad)) / Math.PI) / 2) * n;
  return { x, y };
};

const tileToLngLat = (tx, ty, zoom) => {
  const n = Math.pow(2, zoom);
  const lng = (tx / n) * 360 - 180;
  const latRad = Math.atan(Math.sinh(Math.PI * (1 - (2 * ty) / n)));
  const lat = (latRad * 180) / Math.PI;
  return { lng, lat };
};

const tileCenterLngLat = (tx, ty, zoom) => {
  const nw = tileToLngLat(tx, ty, zoom);
  const se = tileToLngLat(tx + 1, ty + 1, zoom);
  return {
    lng: (nw.lng + se.lng) / 2,
    lat: (nw.lat + se.lat) / 2,
  };
};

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

// Loads and decodes a single AWS Terrarium PNG tile into meters (Float32Array 256x256).
const loadDemTile = (z, x, y) => {
  const key = `${z}/${x}/${y}`;
  if (DEM_CACHE.has(key)) return Promise.resolve(DEM_CACHE.get(key));
  if (DEM_INFLIGHT.has(key)) return DEM_INFLIGHT.get(key);

  const promise = new Promise((resolve) => {
    const img = new Image();
    img.crossOrigin = 'anonymous';
    img.onload = () => {
      try {
        const canvas = document.createElement('canvas');
        canvas.width = DEM_SIZE;
        canvas.height = DEM_SIZE;
        const ctx = canvas.getContext('2d', { willReadFrequently: true });
        ctx.drawImage(img, 0, 0, DEM_SIZE, DEM_SIZE);
        const { data } = ctx.getImageData(0, 0, DEM_SIZE, DEM_SIZE);
        const elevations = new Float32Array(DEM_SIZE * DEM_SIZE);
        for (let i = 0; i < elevations.length; i++) {
          const r = data[i * 4];
          const g = data[i * 4 + 1];
          const b = data[i * 4 + 2];
          // Terrarium encoding: meters = (R * 256 + G + B / 256) - 32768
          elevations[i] = r * 256 + g + b / 256 - 32768;
        }
        cacheDem(key, elevations);
        resolve(elevations);
      } catch {
        resolve(null);
      }
    };
    img.onerror = () => resolve(null);
    img.src = terrariumUrl(z, x, y);
  }).finally(() => {
    DEM_INFLIGHT.delete(key);
  });

  DEM_INFLIGHT.set(key, promise);
  return promise;
};

// Bilinearly samples elevation (meters) at global fractional tile coords (gx, gy) at DEM_ZOOM.
const sampleDemGlobal = (gx, gy, demTiles) => {
  const tx = Math.floor(gx);
  const ty = Math.floor(gy);
  const data = demTiles.get(`${DEM_ZOOM}/${tx}/${ty}`);
  if (!data) return null;

  const fx = Math.min(DEM_SIZE - 1, Math.max(0, (gx - tx) * (DEM_SIZE - 1)));
  const fy = Math.min(DEM_SIZE - 1, Math.max(0, (gy - ty) * (DEM_SIZE - 1)));
  const x0 = Math.floor(fx);
  const y0 = Math.floor(fy);
  const x1 = Math.min(DEM_SIZE - 1, x0 + 1);
  const y1 = Math.min(DEM_SIZE - 1, y0 + 1);
  const sx = fx - x0;
  const sy = fy - y0;

  const e00 = data[y0 * DEM_SIZE + x0];
  const e10 = data[y0 * DEM_SIZE + x1];
  const e01 = data[y1 * DEM_SIZE + x0];
  const e11 = data[y1 * DEM_SIZE + x1];

  const top = e00 + (e10 - e00) * sx;
  const bot = e01 + (e11 - e01) * sx;
  return top + (bot - top) * sy;
};

const TerrainTileMesh = ({
  url,
  tx,
  ty,
  zoom,
  offsetX,
  offsetZ,
  width,
  height,
  demTiles,
  originElev,
}) => {
  const { invalidate } = useThree();
  const [texture, setTexture] = useState(() => TEXTURE_CACHE.get(url) ?? null);
  const [failed, setFailed] = useState(false);

  const geometry = useMemo(() => {
    const geo = new THREE.PlaneGeometry(width, height, SEGMENTS, SEGMENTS);
    if (demTiles && originElev != null) {
      const pos = geo.attributes.position;
      const scale = Math.pow(2, DEM_ZOOM - zoom);
      // PlaneGeometry vertices iterate row-by-row from north (+height/2) to south (-height/2),
      // west (-width/2) to east (+width/2). After rotation [-PI/2, 0, 0], local +Z is world +Y.
      for (let iy = 0; iy <= SEGMENTS; iy++) {
        const gy = (ty + iy / SEGMENTS) * scale;
        for (let ix = 0; ix <= SEGMENTS; ix++) {
          const gx = (tx + ix / SEGMENTS) * scale;
          const elev = sampleDemGlobal(gx, gy, demTiles);
          if (elev != null) {
            const idx = iy * (SEGMENTS + 1) + ix;
            pos.setZ(idx, elev - originElev);
          }
        }
      }
      pos.needsUpdate = true;
      geo.computeVertexNormals();
    }
    return geo;
  }, [width, height, tx, ty, zoom, demTiles, originElev]);

  useEffect(() => {
    invalidate();
    return () => geometry.dispose();
  }, [geometry, invalidate]);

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
    <mesh
      geometry={geometry}
      rotation={[-Math.PI / 2, 0, 0]}
      position={[offsetX, 0.0, offsetZ]}
      receiveShadow
    >
      <meshStandardMaterial
        key={texture ? 'loaded' : 'fallback'}
        map={texture}
        color={texture ? '#ffffff' : failed ? '#d6d0c6' : '#e4e0d8'}
        roughness={0.95}
        metalness={0.0}
      />
    </mesh>
  );
};

const MapTerrainGround = ({ tileUrl = defaultTextureUrl, zoom = DEFAULT_ZOOM, controlsRef }) => {
  const origin = useSelector((state) => state.session.scene3d.origin);
  const { camera, invalidate } = useThree();
  const [demState, setDemState] = useState({ tiles: null, originElev: null });
  const groupRef = useRef(null);
  // Vertical reference anchor: stays fixed across floating-origin horizontal shifts (<10 km)
  // so missions, markers and camera never jump in Y; resets only when jumping to a new region.
  const refAnchorRef = useRef(null); // { lat, lng, elev }

  const originTile = useMemo(() => {
    if (!origin) return null;
    const f = lngLatToTileFloat(origin.lng, origin.lat, zoom);
    return { x: Math.floor(f.x), y: Math.floor(f.y) };
  }, [origin, zoom]);

  const [centerTile, setCenterTile] = useState(originTile);
  const centerTileRef = useRef(centerTile);

  useEffect(() => {
    centerTileRef.current = originTile;
    setCenterTile(originTile);
  }, [originTile]);

  useEffect(() => {
    const group = groupRef.current;
    activeTerrainGroupRef.current = group;
    return () => {
      if (activeTerrainGroupRef.current === group) {
        activeTerrainGroupRef.current = null;
      }
      radialFogCenter.x = 0;
      radialFogCenter.z = 0;
    };
  }, []);

  useFrame(() => {
    if (!origin) return;
    const target = controlsRef?.current?.target ?? camera.position;
    radialFogCenter.x = target.x;
    radialFogCenter.z = target.z;

    const { lat, lng } = XYZ2LatLon(origin, target.x, target.z);
    const f = lngLatToTileFloat(lng, lat, zoom);
    const next = { x: Math.floor(f.x), y: Math.floor(f.y) };
    const prev = centerTileRef.current;
    if (!prev || next.x !== prev.x || next.y !== prev.y) {
      centerTileRef.current = next;
      setCenterTile(next);
      invalidate();
    }
  });

  const activeCenter = centerTile ?? originTile;

  const { tiles, demCoords } = useMemo(() => {
    if (!origin || !activeCenter) return { tiles: [], demCoords: [] };
    const cx = activeCenter.x;
    const cy = activeCenter.y;
    const half = Math.floor(GRID / 2);
    const scale = Math.pow(2, DEM_ZOOM - zoom);

    const tileList = [];
    const demSet = new Map();

    for (let dy = -half; dy <= half; dy++) {
      for (let dx = -half; dx <= half; dx++) {
        const tx = cx + dx;
        const ty = cy + dy;
        const url = tileUrl(zoom, tx, ty);
        const offset = tileOffsetFromOrigin(tx, ty, zoom, origin);
        const size = tileSizeMeters(tx, ty, zoom);
        tileList.push({ url, tx, ty, offset, size, key: url });

        // Register all DEM tiles overlapping this raster tile (corners cover both edges)
        const x0 = Math.floor(tx * scale);
        const y0 = Math.floor(ty * scale);
        const x1 = Math.floor((tx + 1) * scale);
        const y1 = Math.floor((ty + 1) * scale);
        for (let dty = y0; dty <= y1; dty++) {
          for (let dtx = x0; dtx <= x1; dtx++) {
            demSet.set(`${DEM_ZOOM}/${dtx}/${dty}`, { x: dtx, y: dty });
          }
        }
      }
    }

    return { tiles: tileList, demCoords: Array.from(demSet.values()) };
  }, [origin, activeCenter, tileUrl, zoom]);

  useEffect(() => {
    if (!origin || demCoords.length === 0) return undefined;
    let cancelled = false;

    const loadAll = async () => {
      const results = await Promise.all(
        demCoords.map(async ({ x, y }) => ({
          key: `${DEM_ZOOM}/${x}/${y}`,
          data: await loadDemTile(DEM_ZOOM, x, y),
        })),
      );
      if (cancelled) return;

      const map = new Map();
      for (const { key, data } of results) {
        if (data) map.set(key, data);
      }

      const anchor = refAnchorRef.current;
      const shouldResetAnchor =
        !anchor || approxDistanceMeters(anchor, origin) > REF_ELEV_RESET_DISTANCE_M;

      let refElev = anchor?.elev ?? null;
      if (shouldResetAnchor) {
        const originDem = lngLatToTileFloat(origin.lng, origin.lat, DEM_ZOOM);
        const sampled = sampleDemGlobal(originDem.x, originDem.y, map);
        if (sampled != null) {
          refAnchorRef.current = { lat: origin.lat, lng: origin.lng, elev: sampled };
          refElev = sampled;
        }
      }

      setDemState({ tiles: map, originElev: refElev });
      invalidate();
    };

    loadAll();
    const handleOnline = () => loadAll();
    window.addEventListener('online', handleOnline);

    return () => {
      cancelled = true;
      window.removeEventListener('online', handleOnline);
    };
  }, [origin, demCoords, invalidate]);

  // Publish terrain height sampler for markers, drop lines and other scene elements.
  useEffect(() => {
    if (!demState.tiles || demState.originElev == null) {
      setActiveTerrainSampler(null, null);
      return undefined;
    }
    const { tiles: demMap, originElev } = demState;
    const sampleAmsl = (lat, lng) => {
      if (lat == null || lng == null) return null;
      const f = lngLatToTileFloat(lng, lat, DEM_ZOOM);
      return sampleDemGlobal(f.x, f.y, demMap);
    };
    setActiveTerrainSampler(
      (lat, lng) => {
        const elev = sampleAmsl(lat, lng);
        return elev != null ? elev - originElev : 0;
      },
      sampleAmsl,
      originElev,
    );
    return () => setActiveTerrainSampler(null, null, null);
  }, [demState]);

  return (
    <group ref={groupRef} name="terrain-ground">
      {tiles.map(({ url, tx, ty, offset, size, key }) => (
        <TerrainTileMesh
          key={key}
          url={url}
          tx={tx}
          ty={ty}
          zoom={zoom}
          offsetX={offset.x}
          offsetZ={offset.z}
          width={size.width}
          height={size.height}
          demTiles={demState.tiles}
          originElev={demState.originElev}
        />
      ))}
    </group>
  );
};

export default MapTerrainGround;
