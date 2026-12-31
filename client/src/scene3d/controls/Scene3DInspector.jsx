import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import { useThree } from '@react-three/fiber';
import * as THREE from 'three';
import CloseIcon from '@mui/icons-material/Close';
import Scene3DControl from './registry/Scene3DControl';
import { controlSurfaceStyle } from './controlStyles';
import { activeGeoPlayRef } from '../core/geoPlayRef';
import { activeTerrainGroupRef, getTerrainElevationAmsl } from '../core/terrainHeight';
import { XYZ2LatLon } from '../core/conversion';

const LAYER_LABELS = {
  building: 'Building',
  transportation: 'Road',
  water: 'Water',
  waterway: 'Waterway',
  landuse: 'Land use',
  landcover: 'Land cover',
};

const formatCoord = (value, pos, neg) =>
  value == null ? null : `${Math.abs(value).toFixed(5)}° ${value >= 0 ? pos : neg}`;

/**
 * Inside-Canvas companion for the 3D inspector:
 * - Raycasts ThreeGeoPlay vector map features on click (ignoring orbit drags & 3D element clicks).
 * - Renders a clean dismissible pin at the currently inspected 3D point.
 */
export const Scene3DMapPicker = () => {
  const { camera, gl, invalidate } = useThree();
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const originRef = useRef(origin3d);
  useLayoutEffect(() => {
    originRef.current = origin3d;
  });
  const [pinPos, setPinPos] = useState(null);
  const lastElementPickRef = useRef(0);

  useEffect(() => {
    const handleInspect = (event) => {
      const detail = event.detail;
      if (detail?.kind === 'element') {
        lastElementPickRef.current = performance.now();
      }
      setPinPos(detail?.point ? [detail.point.x, detail.point.y, detail.point.z] : null);
      invalidate();
    };
    window.addEventListener('scene3d-inspect', handleInspect);
    return () => window.removeEventListener('scene3d-inspect', handleInspect);
  }, [invalidate]);

  useEffect(() => {
    const canvas = gl.domElement;
    const raycaster = new THREE.Raycaster();
    const pointer = new THREE.Vector2();
    let down = null;
    let pendingTimer = null;

    const handlePointerDown = (event) => {
      if (event.button !== 2) return;
      down = { x: event.clientX, y: event.clientY };
    };

    const handlePointerUp = (event) => {
      if (event.button !== 2 || !down) return;
      const moved = Math.hypot(event.clientX - down.x, event.clientY - down.y);
      down = null;
      if (moved > 4) return;

      // R3F's onContextMenu on placed 3D elements fires on right-click;
      // defer a tick so an element right-click takes priority over the map behind it.
      const clickX = event.clientX;
      const clickY = event.clientY;
      clearTimeout(pendingTimer);
      pendingTimer = setTimeout(() => {
        if (performance.now() - lastElementPickRef.current < 80) return;

        const geo = activeGeoPlayRef.current;
        const terrainGroup = activeTerrainGroupRef.current;
        if (!geo && !terrainGroup) return;

        const rect = canvas.getBoundingClientRect();
        pointer.set(
          ((clickX - rect.left) / rect.width) * 2 - 1,
          -((clickY - rect.top) / rect.height) * 2 + 1,
        );
        raycaster.setFromCamera(pointer, camera);

        if (geo) {
          const hit = geo.pickFeature(raycaster);
          if (!hit) {
            window.dispatchEvent(new CustomEvent('scene3d-inspect', { detail: null }));
            return;
          }

          const pt = hit.intersection.point;
          const { lat, lon } = geo.worldToLatLon(pt.x, pt.z);
          const rawHeight = Number(hit.properties?.render_height ?? hit.properties?.height);
          window.dispatchEvent(
            new CustomEvent('scene3d-inspect', {
              detail: {
                kind: 'map',
                layer: LAYER_LABELS[hit.layer] ?? hit.layer,
                type: hit.type ? String(hit.type).replace(/_/g, ' ') : null,
                name: hit.properties?.name || null,
                height: Number.isFinite(rawHeight) && rawHeight > 0 ? rawHeight : null,
                lat,
                lng: lon,
                point: { x: pt.x, y: pt.y, z: pt.z },
              },
            }),
          );
          return;
        }

        if (terrainGroup && originRef.current) {
          const hits = raycaster.intersectObject(terrainGroup, true);
          if (hits.length === 0) {
            window.dispatchEvent(new CustomEvent('scene3d-inspect', { detail: null }));
            return;
          }
          const pt = hits[0].point;
          const { lat, lng } = XYZ2LatLon(originRef.current, pt.x, pt.z);
          const amsl = getTerrainElevationAmsl(lat, lng);
          window.dispatchEvent(
            new CustomEvent('scene3d-inspect', {
              detail: {
                kind: 'terrain',
                layer: 'Terrain',
                amsl: Number.isFinite(amsl) ? amsl : null,
                height: pt.y,
                lat,
                lng,
                point: { x: pt.x, y: pt.y, z: pt.z },
              },
            }),
          );
        }
      }, 0);
    };

    canvas.addEventListener('pointerdown', handlePointerDown);
    canvas.addEventListener('pointerup', handlePointerUp);
    return () => {
      clearTimeout(pendingTimer);
      canvas.removeEventListener('pointerdown', handlePointerDown);
      canvas.removeEventListener('pointerup', handlePointerUp);
    };
  }, [camera, gl]);

  if (!pinPos) return null;

  return (
    <group position={pinPos}>
      <mesh position={[0, 1.2, 0]} castShadow>
        <cylinderGeometry args={[0.06, 0.06, 2.4, 8]} />
        <meshStandardMaterial color="#e0432f" />
      </mesh>
      <mesh position={[0, 2.5, 0]} castShadow>
        <sphereGeometry args={[0.45, 16, 12]} />
        <meshStandardMaterial color="#e0432f" emissive="#e0432f" emissiveIntensity={0.25} />
      </mesh>
    </group>
  );
};

/**
 * Bottom-left HTML readout card showing the inspected 3D element or map feature.
 */
export const Scene3DInspectReadout = () => {
  const [info, setInfo] = useState(null);

  useEffect(() => {
    const handler = (event) => setInfo(event.detail ?? null);
    window.addEventListener('scene3d-inspect', handler);
    return () => window.removeEventListener('scene3d-inspect', handler);
  }, []);

  if (!info) return null;

  const isElement = info.kind === 'element';
  const isTerrain = info.kind === 'terrain';
  const headline = isElement
    ? `${info.typeName}${info.title ? ` · #${info.title}` : ''}`
    : isTerrain
      ? 'Terrain'
      : `${info.layer}${info.name ? ` · ${info.name}` : info.type && info.type !== 'building' ? ` · ${info.type}` : ''}`;

  const metrics = [];
  if (isElement && Number.isFinite(info.agl)) {
    metrics.push(`agl ${info.agl.toFixed(1)} m`);
  } else if (isElement && Number.isFinite(info.height)) {
    metrics.push(`z ${info.height.toFixed(1)} m`);
  } else if (isTerrain) {
    if (Number.isFinite(info.amsl)) metrics.push(`${Math.round(info.amsl)} m AMSL`);
    if (Number.isFinite(info.height)) {
      metrics.push(`rel ${info.height >= 0 ? '+' : ''}${info.height.toFixed(1)} m`);
    }
  } else if (!isElement && Number.isFinite(info.height)) {
    metrics.push(`${Math.round(info.height)} m`);
  }
  if (isElement && Number.isFinite(info.heading)) {
    metrics.push(`hdg ${Math.round(info.heading)}°`);
  }
  const latStr = formatCoord(info.lat, 'N', 'S');
  const lngStr = formatCoord(info.lng, 'E', 'W');
  if (latStr && lngStr) {
    metrics.push(`${latStr}, ${lngStr}`);
  }

  return (
    <Scene3DControl corner="bottom-left">
      <div
        style={{
          ...controlSurfaceStyle,
          pointerEvents: 'auto',
          padding: '6px 10px',
          display: 'flex',
          alignItems: 'center',
          gap: 10,
          maxWidth: 340,
          color: '#222',
          fontSize: 12,
          lineHeight: 1.35,
        }}
      >
        <div style={{ minWidth: 0 }}>
          <div
            style={{
              fontWeight: 600,
              whiteSpace: 'nowrap',
              overflow: 'hidden',
              textOverflow: 'ellipsis',
            }}
          >
            {headline}
          </div>
          {metrics.length > 0 && (
            <div style={{ color: '#555', fontSize: 11 }}>{metrics.join(' · ')}</div>
          )}
        </div>
        <button
          type="button"
          title="Close"
          onClick={() => window.dispatchEvent(new CustomEvent('scene3d-inspect', { detail: null }))}
          style={{
            border: 0,
            background: 'transparent',
            cursor: 'pointer',
            padding: 2,
            display: 'flex',
            color: '#666',
          }}
        >
          <CloseIcon style={{ fontSize: 15 }} />
        </button>
      </div>
    </Scene3DControl>
  );
};
