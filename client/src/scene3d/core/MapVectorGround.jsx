import { useEffect, useLayoutEffect, useRef } from 'react';
import { useSelector } from 'react-redux';
import { useFrame, useThree } from '@react-three/fiber';
import * as THREE from 'three';
import { ThreeGeoPlay, TileLayout, ViewMode } from 'lm-three-geo-play';
import { radialFogCenter } from './radialFog';
import { activeGeoPlayRef } from './geoPlayRef';

const DEFAULT_ZOOM = 14;
const DEFAULT_RENDER_DISTANCE = 2.5;
const FOG_START_FRACTION = 0.6;
const DEFAULT_FOG_NEAR = 600;
const DEFAULT_FOG_FAR = 2000;
const RADIUS_EASE_S = 0.5;

const MapVectorGround = ({
  tileUrl,
  zoomLevel = DEFAULT_ZOOM,
  renderDistance = DEFAULT_RENDER_DISTANCE,
  buildingsVisible = true,
  underwaterView = false,
  controlsRef,
}) => {
  const { scene, camera, gl, invalidate } = useThree();
  const originLng = useSelector((state) => state.session.scene3d.origin?.lng);
  const originLat = useSelector((state) => state.session.scene3d.origin?.lat);
  const hasOrigin = originLat != null && originLng != null;

  const geoRef = useRef(null);
  const focusRef = useRef(null);
  const fogRadiusRef = useRef(DEFAULT_FOG_FAR);
  const waterMaterialsRef = useRef(null);

  const originRef = useRef({ lat: originLat, lon: originLng });
  const buildingsVisibleRef = useRef(buildingsVisible);
  const underwaterViewRef = useRef(underwaterView);

  useLayoutEffect(() => {
    originRef.current = { lat: originLat, lon: originLng };
    buildingsVisibleRef.current = buildingsVisible;
    underwaterViewRef.current = underwaterView;
  });

  useEffect(() => {
    if (!tileUrl || !hasOrigin) return undefined;

    const focus = new THREE.Object3D();
    const initialTarget = controlsRef?.current?.target ?? camera.position;
    focus.position.set(initialTarget.x, 0, initialTarget.z);
    focus.updateMatrixWorld();
    focusRef.current = focus;

    const map = new ThreeGeoPlay(scene, camera, gl, {
      tileUrl,
      originLatLon: originRef.current,
      zoomLevel,
      unitsPerMeter: 1,
      renderDistance,
      tileLayout: TileLayout.CIRCULAR,
      viewMode: ViewMode.FOLLOW_TARGET,
      followUpdateInterval: 200,
      occludeBelowGround: true,
    });

    // Follow the orbit target (which also tracks the followed drone when mapFollow is active).
    map.setFollowTarget(focus);

    // Daytime lit buildings with baked ambient occlusion and real-time shadows on the flat map.
    const buildingMaterial = new THREE.MeshLambertMaterial({
      color: 0xf1ebe0,
      vertexColors: true,
    });
    const waterMaskMaterial = new THREE.MeshBasicMaterial({
      colorWrite: false,
      depthWrite: false,
      side: THREE.DoubleSide,
      // Stamp bit 0x04 on water pixels (drawn at renderOrder -2000, before backgroundLayer -1000)
      // so land & land-depth planes skip water pixels and open a real translucent sea window.
      stencilWrite: true,
      stencilRef: 0x04,
      stencilFunc: THREE.AlwaysStencilFunc,
      stencilWriteMask: 0x04,
      stencilZPass: THREE.ReplaceStencilOp,
    });
    const style = map.getMapStyle();
    const defaultWaterEntries = [
      ...Object.values(style.waterLayer.types),
      ...Object.values(style.waterwayLayer.types),
    ].map((type) => ({ type, material: type.material, renderingOrder: type.renderingOrder }));
    const defaultBackgroundMat = style.backgroundLayer.material;
    const cutoutBackgroundMat = defaultBackgroundMat.clone();
    cutoutBackgroundMat.stencilWrite = true;
    cutoutBackgroundMat.stencilWriteMask = 0x00;
    cutoutBackgroundMat.stencilFunc = THREE.NotEqualStencilFunc;
    cutoutBackgroundMat.stencilRef = 0x04;
    cutoutBackgroundMat.stencilFuncMask = 0x04;

    const applyWaterCutout = (enabled) => {
      map.getMapConfig().occludeBelowGround = !enabled;
      if (enabled) {
        for (const { type } of defaultWaterEntries) {
          type.renderingOrder = -2000;
          type.material = waterMaskMaterial;
        }
        style.backgroundLayer.material = cutoutBackgroundMat;
      } else {
        for (const { type, material, renderingOrder } of defaultWaterEntries) {
          type.renderingOrder = renderingOrder;
          type.material = material;
        }
        style.backgroundLayer.material = defaultBackgroundMat;
      }
    };

    waterMaterialsRef.current = {
      waterMaskMaterial,
      cutoutBackgroundMat,
      applyWaterCutout,
    };

    style.buildingLayer.material = buildingMaterial;
    style.buildingLayer.roofColor = 0xf6ebe2;
    style.buildingLayer.isVisible = buildingsVisibleRef.current;
    style.shadowLayer.material.opacity = 0.32;
    style.transportationLayer.setOutlineWidthAll(0.01);
    applyWaterCutout(underwaterViewRef.current);

    const requestRender = () => invalidate();
    const handleSourceError = ({ error }) => {
      console.warn('[MapVectorGround] tile source error:', error?.message ?? error);
      invalidate();
    };
    const handleOnline = () => {
      map.retryDownloads();
      invalidate();
    };

    map.addEventListener('sourceload', requestRender);
    map.addEventListener('sourceerror', handleSourceError);
    map.addEventListener('tileload', requestRender);
    map.addEventListener('tileunload', requestRender);
    window.addEventListener('online', handleOnline);

    map.start();
    geoRef.current = map;
    activeGeoPlayRef.current = map;
    fogRadiusRef.current = DEFAULT_FOG_NEAR;
    invalidate();

    return () => {
      window.removeEventListener('online', handleOnline);
      map.removeEventListener('sourceload', requestRender);
      map.removeEventListener('sourceerror', handleSourceError);
      map.removeEventListener('tileload', requestRender);
      map.removeEventListener('tileunload', requestRender);
      map.destroy();
      buildingMaterial.dispose();
      waterMaskMaterial.dispose();
      cutoutBackgroundMat.dispose();
      waterMaterialsRef.current = null;
      geoRef.current = null;
      if (activeGeoPlayRef.current === map) activeGeoPlayRef.current = null;
      focusRef.current = null;
      radialFogCenter.x = 0;
      radialFogCenter.z = 0;
      if (scene.fog) {
        scene.fog.near = DEFAULT_FOG_NEAR;
        scene.fog.far = DEFAULT_FOG_FAR;
      }
      invalidate();
    };
  }, [scene, camera, gl, tileUrl, zoomLevel, renderDistance, hasOrigin, controlsRef, invalidate]);

  useEffect(() => {
    const map = geoRef.current;
    if (!map || !hasOrigin) return;
    map.moveMapOriginToLatLon(originLat, originLng);
    invalidate();
  }, [originLat, originLng, hasOrigin, invalidate]);

  useEffect(() => {
    const map = geoRef.current;
    if (!map) return;
    map.getMapStyle().buildingLayer.isVisible = buildingsVisible;
    invalidate();
  }, [buildingsVisible, invalidate]);

  useEffect(() => {
    const mats = waterMaterialsRef.current;
    if (!mats) return;
    mats.applyWaterCutout(underwaterView);
    invalidate();
  }, [underwaterView, invalidate]);

  useFrame((_, delta) => {
    const map = geoRef.current;
    const focus = focusRef.current;
    if (!map || !focus) return;

    const target = controlsRef?.current?.target ?? camera.position;
    focus.position.set(target.x, 0, target.z);
    focus.updateMatrixWorld();

    map.onFrameUpdate();

    // Update radial fog center and ease radius to match the loaded circular tile coverage.
    radialFogCenter.x = focus.position.x;
    radialFogCenter.z = focus.position.z;

    const stats = map.getTileStats();
    const config = map.getMapConfig();
    const size = config.tileWorldSize || 1;
    const full = (config.renderDistance + 0.5) * size;
    const settled = Math.max(0, stats.total - stats.loading);
    const covered = Math.sqrt(settled / Math.PI) * size;
    const desiredRadius = Math.min(DEFAULT_FOG_FAR, Math.max(size * 0.5, Math.min(full, covered)));

    const dt = Math.min(delta, 0.1);
    const prevRadius = fogRadiusRef.current;
    const nextRadius =
      prevRadius + (desiredRadius - prevRadius) * (1 - Math.exp(-dt / RADIUS_EASE_S));
    fogRadiusRef.current = nextRadius;

    if (scene.fog) {
      if (camera.position.y < 0) {
        scene.fog.near = 15;
        scene.fog.far = 220;
      } else {
        scene.fog.near = nextRadius * FOG_START_FRACTION;
        scene.fog.far = nextRadius;
      }
    }

    if (stats.loading > 0 || stats.rebuilding > 0 || Math.abs(desiredRadius - nextRadius) > 1) {
      invalidate();
    }
  });

  return underwaterView ? (
    <>
      {/* Land-only depth occluder: writes depth at y = -0.02 only where stencil !== 0x04 (land),
          so solid land hides everything below it while water pixels stay an open window. */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.02, 0]} renderOrder={-500}>
        <planeGeometry args={[16000, 16000]} />
        <meshBasicMaterial
          colorWrite={false}
          depthWrite
          side={THREE.FrontSide}
          stencilWrite
          stencilWriteMask={0x00}
          stencilFunc={THREE.NotEqualStencilFunc}
          stencilRef={0x04}
          stencilFuncMask={0x04}
        />
      </mesh>
      {/* Real translucent blue sea surface drawn only inside the water stencil cutout (0x04). */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.01, 0]} renderOrder={1}>
        <planeGeometry args={[16000, 16000]} />
        <meshBasicMaterial
          color="#1674b8"
          transparent
          opacity={0.48}
          depthWrite={false}
          side={THREE.DoubleSide}
          stencilWrite
          stencilWriteMask={0x00}
          stencilFunc={THREE.EqualStencilFunc}
          stencilRef={0x04}
          stencilFuncMask={0x04}
        />
      </mesh>
    </>
  ) : null;
};

export default MapVectorGround;
