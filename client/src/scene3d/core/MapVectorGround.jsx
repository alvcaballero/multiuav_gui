import { useEffect, useRef } from 'react';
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
  controlsRef,
}) => {
  const { scene, camera, gl, invalidate } = useThree();
  const originLng = useSelector((state) => state.session.scene3d.origin?.lng);
  const originLat = useSelector((state) => state.session.scene3d.origin?.lat);
  const hasOrigin = originLat != null && originLng != null;

  const geoRef = useRef(null);
  const focusRef = useRef(null);
  const fogRadiusRef = useRef(DEFAULT_FOG_FAR);

  const originRef = useRef({ lat: originLat, lon: originLng });
  originRef.current = { lat: originLat, lon: originLng };

  const buildingsVisibleRef = useRef(buildingsVisible);
  buildingsVisibleRef.current = buildingsVisible;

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
    });

    // Follow the orbit target (which also tracks the followed drone when mapFollow is active).
    map.setFollowTarget(focus);

    // Daytime lit buildings with baked ambient occlusion and real-time shadows on the flat map.
    const buildingMaterial = new THREE.MeshLambertMaterial({
      color: 0xf1ebe0,
      vertexColors: true,
    });
    const style = map.getMapStyle();
    style.buildingLayer.material = buildingMaterial;
    style.buildingLayer.roofColor = 0xf6ebe2;
    style.buildingLayer.isVisible = buildingsVisibleRef.current;
    style.shadowLayer.material.opacity = 0.32;
    style.transportationLayer.setOutlineWidthAll(0.01);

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
      scene.fog.near = nextRadius * FOG_START_FRACTION;
      scene.fog.far = nextRadius;
    }

    if (stats.loading > 0 || stats.rebuilding > 0 || Math.abs(desiredRadius - nextRadius) > 1) {
      invalidate();
    }
  });

  return null;
};

export default MapVectorGround;
