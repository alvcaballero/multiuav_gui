import { useEffect, useRef } from 'react';
import { useSelector } from 'react-redux';
import { useFrame, useThree } from '@react-three/fiber';
import { ThreeGeoPlay, TileLayout, ViewMode } from 'lm-three-geo-play';

const DEFAULT_ZOOM = 14;
const DEFAULT_RENDER_DISTANCE = 2.5;

const MapVectorGround = ({
  tileUrl,
  zoomLevel = DEFAULT_ZOOM,
  renderDistance = DEFAULT_RENDER_DISTANCE,
  buildingsVisible = true,
}) => {
  const { scene, camera, gl, invalidate } = useThree();
  const originLng = useSelector((state) => state.session.scene3d.origin?.lng);
  const originLat = useSelector((state) => state.session.scene3d.origin?.lat);
  const hasOrigin = originLat != null && originLng != null;

  const geoRef = useRef(null);
  const originRef = useRef({ lat: originLat, lon: originLng });
  originRef.current = { lat: originLat, lon: originLng };

  const buildingsVisibleRef = useRef(buildingsVisible);
  buildingsVisibleRef.current = buildingsVisible;

  useEffect(() => {
    if (!tileUrl || !hasOrigin) return undefined;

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

    const style = map.getMapStyle();
    style.buildingLayer.isVisible = buildingsVisibleRef.current;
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
    invalidate();

    return () => {
      window.removeEventListener('online', handleOnline);
      map.removeEventListener('sourceload', requestRender);
      map.removeEventListener('sourceerror', handleSourceError);
      map.removeEventListener('tileload', requestRender);
      map.removeEventListener('tileunload', requestRender);
      map.destroy();
      geoRef.current = null;
      invalidate();
    };
  }, [scene, camera, gl, tileUrl, zoomLevel, renderDistance, hasOrigin, invalidate]);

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

  useFrame(() => {
    const map = geoRef.current;
    if (!map) return;
    map.onFrameUpdate();
    const stats = map.getTileStats();
    if (stats.loading > 0 || stats.rebuilding > 0) {
      invalidate();
    }
  });

  return null;
};

export default MapVectorGround;
