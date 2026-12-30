// direction on line
// https://stackoverflow.com/questions/53257291/how-to-make-a-custom-line-layer-in-mapbox-gl
// example 2
// https://maplibre.org/maplibre-gl-js/docs/examples/cluster-html/
import { useId, useEffect, useMemo } from 'react';
import { useSelector } from 'react-redux';
import * as maplibregl from 'maplibre-gl';

import { map } from '../core/mapInstance';
import { findFonts } from '../core/mapUtil';
import { collectRouteTelemetry } from '../../common/util/missionEndpoints';
import {
  createFeature,
  textPopUp,
  routesToEndpointFeatures,
  routesToLineFeatures,
  routeTowaypoints,
  cleanRoute,
} from '../transform/missionFeatures';
const onMouseEnter = () => (map.getCanvas().style.cursor = 'pointer');
const onMouseLeave = () => (map.getCanvas().style.cursor = '');

const EMPTY_ROUTES = [];

/**
 * Reads a nested object out of a GeoJSON feature's properties.
 *
 * MapLibre v5 flattened nested property objects to JSON strings, so this code used to
 * JSON.parse them back. v6 encodes them with a `__$json__:` prefix and decodes them
 * itself, handing back a real object — parsing that again throws. Accepting both shapes
 * keeps the popup working across the upgrade and against any source that still sends
 * strings.
 *
 * @param {*} value - Raw property value
 * @returns {object|null}
 */
const asObject = (value) => {
  if (value === null || value === undefined) return null;
  if (typeof value !== 'string') return value;
  try {
    return JSON.parse(value);
  } catch {
    return null;
  }
};

// `positions` ({ [deviceId]: position }): what the approach and return lines start from. The live positions unless
// given: a report draws a flight that already happened and must not start its lines at where the drones are now.
export const MapMissions = ({
  filteredDeviceId = -1,
  routes = EMPTY_ROUTES,
  layerTitle,
  positions,
}) => {
  const id = useId();
  const routePoints = `${id}-points`;
  const clusters = `${id}-points-clusters`;
  //const routes = useSelector((state) => state.mission.route);
  const filteredDeviceName = useSelector((state) =>
    filteredDeviceId >= 0 ? state.devices.items[filteredDeviceId]?.name : null,
  );
  const routeTelemetryJson = useSelector((state) =>
    JSON.stringify(
      collectRouteTelemetry(routes, state.devices.items, positions ?? state.session.positions),
    ),
  );
  const routeTelemetry = useMemo(() => JSON.parse(routeTelemetryJson), [routeTelemetryJson]);

  const mapCluster = true;
  const iconScale = 0.6;

  const WaypointDetail = (e) => {
    const properties = structuredClone(e.features[0].properties);
    const attributes = asObject(properties.attributes);
    const actions = asObject(properties.actions);
    const html = textPopUp({ properties, attributes, actions });

    new maplibregl.Popup().setLngLat(e.lngLat).setHTML(html).addTo(map);
  };

  useEffect(() => {
    map.addSource(routePoints, {
      type: 'geojson',
      data: {
        type: 'FeatureCollection',
        features: [],
      },
      cluster: mapCluster,
      clusterMaxZoom: 10,
      clusterRadius: 50,
    });

    map.addSource(id, {
      type: 'geojson',
      data: {
        type: 'FeatureCollection',
        features: [],
      },
    });
    const metadata = layerTitle ? { 'traccar:title': layerTitle } : undefined;
    // Segments are styled by the type of the waypoint they fly to: transit dashed, the rest solid.
    map.addLayer({
      source: id,
      id: 'mission-line',
      type: 'line',
      filter: ['all', ['==', ['get', 'kind'], 'segment'], ['!=', ['get', 'dashed'], true]],
      paint: {
        'line-color': ['get', 'color'],
        'line-width': 2,
      },
      metadata,
    });
    map.addLayer({
      source: id,
      id: 'mission-line-transit',
      type: 'line',
      filter: ['all', ['==', ['get', 'kind'], 'segment'], ['==', ['get', 'dashed'], true]],
      paint: {
        'line-color': ['get', 'color'],
        'line-width': 2,
        'line-dasharray': [2, 2],
      },
      metadata,
    });
    map.addLayer({
      source: id,
      id: 'mission-line-endpoints',
      type: 'line',
      filter: ['==', ['get', 'kind'], 'endpoint'],
      paint: {
        'line-color': ['get', 'color'],
        'line-width': 1.75,
        'line-opacity': 0.6,
        'line-dasharray': [1.5, 3],
      },
      metadata,
    });
    map.addLayer({
      source: id,
      id: 'mission-title',
      type: 'symbol',
      filter: ['==', ['get', 'kind'], 'title'],
      layout: {
        'text-field': '{name}',
        'text-font': findFonts(map),
        'text-size': 12,
      },
      paint: {
        'text-halo-color': 'white',
        'text-halo-width': 1,
      },
      metadata,
    });
    map.addLayer({
      id: 'mission-points',
      type: 'symbol',
      source: routePoints,
      filter: ['!has', 'point_count'],
      layout: {
        'icon-image': '{category}-{color}',
        'icon-size': iconScale,
        'icon-allow-overlap': false,
        'text-allow-overlap': false,
        'text-field': '{id}',
        'text-font': findFonts(map),
        'text-size': 14,
        'icon-rotate': ['get', 'rotation'],
        'icon-rotation-alignment': 'map',
      },
      paint: {
        'text-color': 'white',
      },
      metadata,
    });

    map.addLayer({
      id: clusters,
      type: 'symbol',
      source: routePoints,
      filter: ['has', 'point_count'],
      layout: {
        'icon-image': 'background',
        'icon-size': iconScale,
        'text-field': 'M',
        'text-font': findFonts(map),
        'text-size': 14,
      },
      metadata,
    });
    map.on('click', 'mission-points', WaypointDetail);
    map.on('mouseenter', 'mission-points', onMouseEnter);
    map.on('mouseleave', 'mission-points', onMouseLeave);

    return () => {
      map.off('click', 'mission-points', WaypointDetail);
      map.off('mouseenter', 'mission-points', onMouseEnter);
      map.off('mouseleave', 'mission-points', onMouseLeave);
      if (map.getLayer('mission-line')) {
        map.removeLayer('mission-line');
      }
      if (map.getLayer('mission-line-transit')) {
        map.removeLayer('mission-line-transit');
      }
      if (map.getLayer('mission-line-endpoints')) {
        map.removeLayer('mission-line-endpoints');
      }
      if (map.getLayer('mission-title')) {
        map.removeLayer('mission-title');
      }
      if (map.getLayer('mission-points')) {
        map.removeLayer('mission-points');
      }
      if (map.getLayer('mission-direction')) {
        map.removeLayer('mission-direction');
      }
      if (map.getLayer(clusters)) {
        map.removeLayer(clusters);
      }
      if (map.getSource(id)) {
        map.removeSource(id);
      }
      if (map.getSource(routePoints)) {
        map.removeSource(routePoints);
      }
    };
  }, [id, routePoints, clusters, mapCluster, layerTitle]);

  useEffect(() => {
    if (!routes) {
      return;
    }
    const myRoutes = cleanRoute(routes);
    const routerFiltered = myRoutes.filter(
      (route) => filteredDeviceId < 0 || route.uav === filteredDeviceName,
    );
    const waypointPosition = routeTowaypoints(routerFiltered);

    map.getSource(routePoints).setData({
      type: 'FeatureCollection',
      features: waypointPosition.map((position) => ({
        type: 'Feature',
        geometry: {
          type: 'Point',
          coordinates: [position.longitude, position.latitude],
        },
        properties: createFeature(routerFiltered, position),
      })),
    });

    map.getSource(id).setData({
      type: 'FeatureCollection',
      features: [
        ...routerFiltered.flatMap((route) => routesToLineFeatures(route)),
        ...routesToEndpointFeatures(routerFiltered, routeTelemetry),
      ],
    });
  }, [routes, filteredDeviceName, filteredDeviceId, routeTelemetry, id, routePoints]);

  useEffect(() => {
    console.log('render');
  }, []);

  return null;
};
