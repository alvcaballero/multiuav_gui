import { useMemo } from 'react';
import useMartinStatus from './useMartinStatus';
import useOnlineStatus from './useOnlineStatus';

// 3D base ground definitions — mirrors 2D map/core/useMapStyles.js.
// Vector styles are rendered via lm-three-geo-play (ThreeGeoPlay);
// raster styles are rendered via MapTileGround; offline renders the procedural Ground.
export default function useGroundStyles() {
  const martinAvailable = useMartinStatus();
  const online = useOnlineStatus();
  const hostname = window.location.hostname;

  return useMemo(
    () => [
      {
        id: 'martin',
        title: 'Martin (3D)',
        type: 'vector',
        tileUrl: `http://${hostname}:8080/tiles`,
        zoomLevel: 14,
        available: martinAvailable,
      },
      {
        id: 'openFreeMap',
        title: 'OpenFreeMap (3D)',
        type: 'vector',
        tileUrl: 'https://tiles.openfreemap.org/planet',
        zoomLevel: 14,
        available: online,
      },
      {
        id: 'versaTiles',
        title: 'VersaTiles (3D)',
        type: 'vector',
        tileUrl: 'https://tiles.versatiles.org/tiles/osm/tiles.json',
        zoomLevel: 14,
        available: online,
      },
      {
        id: 'carto',
        title: 'Carto Positron (3D)',
        type: 'vector',
        tileUrl: 'https://basemaps.cartocdn.com/gl/positron-gl-style/style.json',
        zoomLevel: 14,
        available: online,
      },
      {
        id: 'osm',
        title: 'OpenStreetMap',
        type: 'raster',
        tileUrl: (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`,
        zoom: 17,
        available: online,
      },
      {
        id: 'googleSatellite',
        title: 'Google Satellite',
        type: 'raster',
        tileUrl: (z, x, y) =>
          `https://mt${(x + y) & 3}.google.com/vt/lyrs=s&hl=en&x=${x}&y=${y}&z=${z}&s=Ga`,
        zoom: 17,
        available: online,
      },
      {
        id: 'googleHybrid',
        title: 'Google Hybrid',
        type: 'raster',
        tileUrl: (z, x, y) =>
          `https://mt${(x + y) & 3}.google.com/vt/lyrs=y&hl=en&x=${x}&y=${y}&z=${z}&s=Ga`,
        zoom: 17,
        available: online,
      },
      {
        id: 'googleSatelliteTerrain',
        title: 'Satellite + Terrain (Beta)',
        type: 'terrain',
        tileUrl: (z, x, y) =>
          `https://mt${(x + y) & 3}.google.com/vt/lyrs=s&hl=en&x=${x}&y=${y}&z=${z}&s=Ga`,
        zoom: 16,
        available: online,
      },
      {
        id: 'googleHybridTerrain',
        title: 'Hybrid + Terrain (Beta)',
        type: 'terrain',
        tileUrl: (z, x, y) =>
          `https://mt${(x + y) & 3}.google.com/vt/lyrs=y&hl=en&x=${x}&y=${y}&z=${z}&s=Ga`,
        zoom: 16,
        available: online,
      },
      {
        id: 'osmTerrain',
        title: 'OSM + Terrain (Beta)',
        type: 'terrain',
        tileUrl: (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`,
        zoom: 16,
        available: online,
      },
      {
        id: 'offline',
        title: 'Offline Ground',
        type: 'offline',
        available: true,
      },
    ],
    [hostname, martinAvailable, online],
  );
}
