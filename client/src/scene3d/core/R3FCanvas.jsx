import { Canvas } from '@react-three/fiber';
import { Environment } from '@react-three/drei';
import React, { Suspense, useRef } from 'react';
import * as THREE from 'three';

import CameraControls from './CameraControls';
import OrientationGizmo from '../controls/OrientationGizmo';
import { groundTexture, waterTexture } from './textures';
import MapTileGround from './MapTileGround';
import MapTerrainGround from './MapTerrainGround';
import MapVectorGround from './MapVectorGround';
import SunLighting from './SunLighting';
import useGroundStyles from './useGroundStyles';
import { installRadialFog } from './radialFog';

// Patch Three.js fog shaders once before any material compiles so fog is radial around the tile center.
installRadialFog();

// Crear textura del suelo
groundTexture.repeat.set(100, 100);

// GROUND_SIZE must match scene3d.range in the Redux store (default 1000m)
const GROUND_SIZE = 1000;
// WATER_SIZE covers the visual horizon beyond the ground patch
const WATER_SIZE = GROUND_SIZE * 8;
// Camera far plane and fog end should match to avoid visible cutoff
const CAMERA_FAR = 2000;
const FOG_NEAR = 600;
const FOG_FAR = CAMERA_FAR;

// Área de tierra interior + agua exterior (fallback offline)
const Ground = ({ underwaterView }) => (
  <>
    <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.1, 0]} receiveShadow>
      <planeGeometry args={[GROUND_SIZE, GROUND_SIZE]} />
      <meshStandardMaterial map={groundTexture} roughness={0.8} metalness={0.2} />
    </mesh>
    <Water underwaterView={underwaterView} />
  </>
);

// Agua exterior con agujero donde está la tierra
const Water = ({ underwaterView }) => {
  const geometry = React.useMemo(() => {
    const half = WATER_SIZE / 2;
    const halfG = GROUND_SIZE / 2;

    const shape = new THREE.Shape();
    shape.moveTo(-half, -half);
    shape.lineTo(half, -half);
    shape.lineTo(half, half);
    shape.lineTo(-half, half);
    shape.lineTo(-half, -half);

    // agujero cuadrado donde va la tierra
    const hole = new THREE.Path();
    hole.moveTo(-halfG, -halfG);
    hole.lineTo(-halfG, halfG);
    hole.lineTo(halfG, halfG);
    hole.lineTo(halfG, -halfG);
    hole.lineTo(-halfG, -halfG);
    shape.holes.push(hole);

    const geo = new THREE.ShapeGeometry(shape);
    // ShapeGeometry está en XY, la rotamos a XZ después
    // UV repeat manual para que la textura no se estire
    const uvAttribute = geo.attributes.uv;
    const posAttribute = geo.attributes.position;
    for (let i = 0; i < uvAttribute.count; i++) {
      uvAttribute.setXY(i, posAttribute.getX(i) / 16, posAttribute.getY(i) / 16);
    }
    uvAttribute.needsUpdate = true;
    return geo;
  }, []);

  return (
    <mesh
      geometry={geometry}
      rotation={[-Math.PI / 2, 0, 0]}
      position={[0, -0.15, 0]}
      receiveShadow
    >
      <meshStandardMaterial
        key={underwaterView ? 'underwater' : 'opaque'}
        map={waterTexture}
        roughness={0.2}
        metalness={0.1}
        color="#4aafd5"
        transparent={underwaterView}
        opacity={underwaterView ? 0.5 : 1}
        side={underwaterView ? THREE.DoubleSide : THREE.FrontSide}
      />
    </mesh>
  );
};

const renderGround = (style, buildingsVisible, underwaterView, controlsRef) => {
  if (!style || style.type === 'offline') {
    return <Ground underwaterView={underwaterView} />;
  }
  if (style.type === 'vector') {
    return (
      <MapVectorGround
        tileUrl={style.tileUrl}
        zoomLevel={style.zoomLevel}
        buildingsVisible={buildingsVisible}
        underwaterView={underwaterView}
        controlsRef={controlsRef}
      />
    );
  }
  if (style.type === 'raster') {
    return <MapTileGround tileUrl={style.tileUrl} zoom={style.zoom} controlsRef={controlsRef} />;
  }
  if (style.type === 'terrain') {
    return <MapTerrainGround tileUrl={style.tileUrl} zoom={style.zoom} controlsRef={controlsRef} />;
  }
  return <Ground underwaterView={underwaterView} />;
};

// Used only when R3FCanvas is mounted outside Scene3DLayerProvider (e.g. MissionPage3D).
const AutoGround = ({ buildingsVisible, underwaterView, controlsRef }) => {
  const styles = useGroundStyles();
  const fallbackStyle =
    styles.find((s) => s.id === 'martin' && s.available) ||
    styles.find((s) => s.id === 'openFreeMap' && s.available) ||
    styles.find((s) => s.id === 'osm' && s.available) ||
    styles.find((s) => s.id === 'offline');

  return renderGround(fallbackStyle, buildingsVisible, underwaterView, controlsRef);
};

// Seabed & depth reference grid at y = -20 m: because land writes depth in MapVectorGround's
// cutout occluder, this seabed is naturally visible ONLY through the translucent water window.
const UnderwaterSeabed = () => (
  <>
    <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -20.1, 0]}>
      <planeGeometry args={[8000, 8000]} />
      <meshBasicMaterial color="#0d354d" />
    </mesh>
    <gridHelper args={[2000, 40, '#1e6b8a', '#13465e']} position={[0, -20, 0]} />
  </>
);

const R3FCanvas = ({
  groundStyle,
  buildingsVisible = true,
  realTimeSun = true,
  shadowsEnabled = true,
  underwaterView = false,
  followName,
  children,
}) => {
  const controlsRef = useRef();

  return (
    <Canvas
      shadows
      gl={{
        antialias: true,
        stencil: true,
        toneMapping: THREE.ACESFilmicToneMapping,
        toneMappingExposure: 0.9,
      }}
      frameloop="demand"
      camera={{ position: [100, 100, 100], fov: 35, near: 2, far: CAMERA_FAR }}
    >
      {/* background=false: generates the PBR env cubemap for metallic/roughness materials
          without replacing the Sky or adding per-frame rendering cost */}
      <Environment files={`/textures/venice_sunset_1k.hdr`} background={false} />
      <fog attach="fog" args={['#cce0f0', FOG_NEAR, FOG_FAR]} />
      <SunLighting
        controlsRef={controlsRef}
        realTimeSun={realTimeSun}
        shadowsEnabled={shadowsEnabled}
      />
      {/* <Perf /> */}
      <CameraControls
        controlsRef={controlsRef}
        underwaterView={underwaterView}
        followName={followName}
      />
      <OrientationGizmo controlsRef={controlsRef} />
      <axesHelper args={[5]} />
      {groundStyle?.type !== 'terrain' && <gridHelper />}
      {underwaterView && groundStyle?.type !== 'terrain' && <UnderwaterSeabed />}

      <Suspense fallback={null}>
        {groundStyle ? (
          renderGround(groundStyle, buildingsVisible, underwaterView, controlsRef)
        ) : (
          <AutoGround
            buildingsVisible={buildingsVisible}
            underwaterView={underwaterView}
            controlsRef={controlsRef}
          />
        )}
      </Suspense>
      <Suspense fallback={null}>{children}</Suspense>
    </Canvas>
  );
};

export default R3FCanvas;
