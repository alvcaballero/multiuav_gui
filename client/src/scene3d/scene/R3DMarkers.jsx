import { useCallback, useEffect, useMemo, useState } from 'react';
import { useThree } from '@react-three/fiber';
import { useModelLoader } from '../models/ModelLoader.jsx';
import { applyJoints } from '../models/applyJoints.js';
import GeometryWireframe, { FALLBACK_GEOMETRY } from '../models/GeometryWireframe.jsx';
import { useSelector } from 'react-redux';
import { LatLon2XYZ } from '../core/conversion';
import { useTerrainHeight } from '../core/terrainHeight';
import { useMarkerTypes } from '../../common/util/useMarkerTypes';
import { aimModeActiveRef } from './ghostSimState';

const headingToRotationY = (heading = 0) => -(heading * Math.PI) / 180;

const Marker = ({ item, onPick, onInspect, showBoundingBox }) => {
  // react-doctor/no-event-handler false positive: useModelLoader's internal effect
  // does an async GLTF fetch with a module-level cache, not something a click/submit
  // handler could trigger directly — see ModelLoader.jsx's useModelLoader.
  const { model } = useModelLoader(item.type);
  const { invalidate } = useThree();
  const { types: markerTypes } = useMarkerTypes();

  // Bases aren't ElementItems (item.type is the literal string 'base', not a
  // real catalog id), so there's no ElementType to resolve geometry from.
  const typeGeometry = markerTypes.find((t) => t.id === item.type)?.attributes?.geometry;
  const geometry = item.type !== 'base' ? typeGeometry || FALLBACK_GEOMETRY : null;
  const heading = item.azimFront ?? 0;

  // Clone is created inside useMemo so React owns the lifecycle — safe with Strict Mode.
  // Position/rotation are set here too (not in a separate effect): `clone` is a plain
  // JS object available immediately during render, not a ref that only exists post-commit,
  // so there's no need to wait an extra render to place it correctly.
  const clone = useMemo(() => {
    if (!model) return null;
    const c = model.scene.clone();
    c.traverse((child) => {
      if (child.isMesh) {
        child.castShadow = true;
        child.receiveShadow = true;
        // Let the PBR material pick up the scene environment map.
        if (child.material) {
          const mats = Array.isArray(child.material) ? child.material : [child.material];
          mats.forEach((m) => {
            if (m.isMeshStandardMaterial) {
              m.envMapIntensity = 1.2;
              m.needsUpdate = true;
            }
          });
        }
      }
    });
    return c;
  }, [model]);

  if (clone) {
    clone.position.set(...item.pos);
    clone.rotation.set(0, headingToRotationY(heading), 0);
    clone.userData = {
      ...clone.userData,
      raycastKind: item.type === 'base' ? 'base' : 'element',
      elementType: item.type,
      elementTypeName:
        item.type === 'base'
          ? 'Base'
          : markerTypes.find((t) => t.id === item.type)?.name || item.type,
      elementTitle: item.name || String(item.title ?? ''),
    };
    // The item's state as joint angles, resolved by the server from the type's
    // definition (planning getDefault): the GLB takes the pose the planner uses.
    applyJoints(clone, item.joints);
  }

  // Dispose the clone when it's replaced or the marker unmounts.
  useEffect(() => {
    return () => {
      if (clone) {
        clone.traverse((child) => {
          if (child.isMesh) {
            child.geometry.dispose();
            if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose());
            else child.material.dispose();
          }
        });
      }
    };
  }, [clone]);

  // Tell R3F to draw a frame whenever the model, position, heading or joints change.
  useEffect(() => {
    if (clone) invalidate();
  }, [clone, item.pos, heading, item.joints, invalidate]);

  if (!clone) return null;

  // Left-click: drops a red PickedSphere at the 3D impact point.
  const handleClick = onPick
    ? (event) => {
        event.stopPropagation();
        onPick(event.point, item, event);
      }
    : undefined;

  // Right-click: quick inspection on the 3D element (ignores right-drag camera pans).
  const handleContextMenu = onInspect
    ? (event) => {
        event.nativeEvent?.preventDefault?.();
        if (event.delta > 4) return;
        event.stopPropagation();
        onInspect(event.point, item, event);
      }
    : undefined;

  return (
    <>
      <primitive
        object={clone}
        onClick={handleClick}
        onContextMenu={handleContextMenu}
        onPointerOver={onPick ? () => (document.body.style.cursor = 'pointer') : undefined}
        onPointerOut={onPick ? () => (document.body.style.cursor = 'auto') : undefined}
      />
      {showBoundingBox && geometry && (
        <GeometryWireframe position={item.pos} geometry={geometry} azimFront={heading} />
      )}
    </>
  );
};

function list2Points(mylist) {
  const waypoints = [];
  if (mylist?.elements) {
    mylist.elements.forEach((conjunto, index_cj) => {
      conjunto.items.forEach((items, item_index) => {
        waypoints.push({ ...items, type: conjunto.type, title: `${index_cj}-${item_index}` });
      });
    });
  }
  if (mylist?.bases) {
    mylist.bases.forEach((items, item_index) => {
      waypoints.push({ ...items, type: 'base', title: item_index });
    });
  }
  return waypoints;
}

// Esfera roja que nace en el punto clickeado. Primitiva propia, sin dependencias.
const PickedSphere = ({ position }) => (
  <mesh position={position}>
    <sphereGeometry args={[0.3, 16, 16]} />
    <meshStandardMaterial color="#ff2d2d" emissive="#ff2d2d" emissiveIntensity={0.4} />
  </mesh>
);

const R3DMarkers = ({ elements, showBoundingBoxes = true }) => {
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const range = useSelector((state) => state.session.scene3d.range);
  const { invalidate } = useThree();
  const { types: markerTypes } = useMarkerTypes();
  const getTerrainHeight = useTerrainHeight();

  // Puntos creados por click izquierdo sobre los markers (excluye los de type 'base').
  const [pickedPoints, setPickedPoints] = useState([]);

  const handlePick = useCallback(
    (point, item, event) => {
      if (aimModeActiveRef.current) return;
      console.log('[3D pick] punto de impacto (mundo ENU):', {
        x: point.x,
        y: point.y,
        z: point.z,
      });
      console.log('[3D pick] item de dominio al que pertenece:', item);
      console.log('[3D pick] datos del raycaster:', {
        distancia: event.distance,
        normalCara: event.face?.normal,
        uv: event.uv,
        meshTocado: event.object?.name || '(sin nombre)',
        modeloTipo: item.type,
        modeloTitulo: item.title,
      });

      setPickedPoints((prev) => [
        ...prev,
        {
          pos: [point.x, point.y, point.z],
          owner: item,
          distance: event.distance,
        },
      ]);
      invalidate();
    },
    [invalidate],
  );

  const handleInspect = useCallback(
    (point, item) => {
      const typeInfo = markerTypes.find((t) => t.id === item.type);
      const typeName = item.type === 'base' ? 'Base' : typeInfo?.name || typeInfo?.id || item.type;

      window.dispatchEvent(
        new CustomEvent('scene3d-inspect', {
          detail: {
            kind: 'element',
            title: String(item.title ?? ''),
            type: item.type,
            typeName,
            lat: item.latitude,
            lng: item.longitude,
            height: point.y,
            agl: item.pos?.[1] ? point.y - item.pos[1] : null,
            heading: item.azimFront,
            point: { x: point.x, y: point.y, z: point.z },
          },
        }),
      );
      invalidate();
    },
    [markerTypes, invalidate],
  );

  const markers = useMemo(() => {
    const listelemnts = list2Points(elements);
    const pos = listelemnts.map(({ latitude, longitude }) => ({
      lng: longitude,
      lat: latitude,
      alt: getTerrainHeight(latitude, longitude),
    }));
    const posxyz = LatLon2XYZ(origin3d, pos);
    const elementxyz = listelemnts.map((element, index) => ({
      ...element,
      pos: [posxyz[index][0], posxyz[index][2], -posxyz[index][1]],
    }));
    // Spawn beyond CAMERA_FAR (2000 m) + recenter threshold (500 m) so objects always
    // mount behind the fog and emerge smoothly instead of popping in visibly.
    const spawnRange = Math.max(range, 2600);
    return elementxyz.filter(
      (item) =>
        item.pos[0] > -spawnRange &&
        item.pos[0] < spawnRange &&
        item.pos[2] > -spawnRange &&
        item.pos[2] < spawnRange,
    );
  }, [origin3d, elements, range, getTerrainHeight]);

  useEffect(() => {
    invalidate();
  }, [markers, invalidate]);

  return (
    <group name="scene3d-markers">
      {markers.map((item) => (
        <Marker
          key={`${item.type}-${item.title}`}
          item={item}
          onPick={item.type === 'base' ? undefined : handlePick}
          onInspect={handleInspect}
          showBoundingBox={showBoundingBoxes}
        />
      ))}
      {pickedPoints.map((pick, index) => (
        <PickedSphere key={`picked-${index}`} position={pick.pos} />
      ))}
    </group>
  );
};

export default R3DMarkers;
