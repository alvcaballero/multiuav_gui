// direction on line
// https://stackoverflow.com/questions/53257291/how-to-make-a-custom-line-layer-in-mapbox-gl
// example 2
// https://maplibre.org/maplibre-gl-js/docs/examples/cluster-html/
//https://docs.maptiler.com/sdk-js/examples/elevation-profile/
import { useId, useState, useEffect, useMemo, useRef, useCallback } from 'react';
import { useSelector, useDispatch } from 'react-redux';
import { map } from '../core/mapInstance';
import { findFonts } from '../core/mapUtil';
import { missionActions } from '../../store';
import { collectRouteTelemetry } from '../../common/util/missionEndpoints';
import {
  createFeature,
  routesToEndpointFeatures,
  routesToLineFeatures,
  routesToSpeedFeatures,
  routeTowaypoints,
} from '../transform/missionFeatures';

class keepValue {
  constructor() {
    this.routes = [];
    this.selecwp = { id: -1 };
  }

  initroute(routes) {
    this.routes = structuredClone(routes);
  }

  getroute() {
    return this.routes;
  }

  setroute(routes) {
    this.routes = routes;
  }

  getSelectwp() {
    return this.selecwp;
  }

  setSelecwp(value) {
    this.selecwp = value;
  }
}

export const MapMissionsCreate = () => {
  const id = useId();
  const routePoints = `${id}-points`;
  const clusters = `${id}-points-clusters`;
  const routes = useSelector((state) => state.mission.route);
  const mapDragMode = useSelector((state) => state.mission.mapDragMode);
  const mapSpeedOverlay = useSelector((state) => state.mission.mapSpeedOverlay);
  const routeSpeedMeta = useSelector((state) => state.mission.routeSpeedMeta);
  const routeTelemetryJson = useSelector((state) =>
    JSON.stringify(
      collectRouteTelemetry(state.mission.route, state.devices.items, state.session.positions),
    ),
  );
  const routeTelemetry = useMemo(() => JSON.parse(routeTelemetryJson), [routeTelemetryJson]);
  const mapCluster = true;
  const iconScale = 0.6;
  const dispatch = useDispatch();
  const [testkeepValue] = useState(() => new keepValue());

  // Use refs to always have the latest values in MapLibre event handlers
  const mapDragModeRef = useRef(mapDragMode);
  useEffect(() => {
    mapDragModeRef.current = mapDragMode;
  }, [mapDragMode]);

  const mapSpeedOverlayRef = useRef(mapSpeedOverlay);
  const routeSpeedMetaRef = useRef(routeSpeedMeta);
  const routeTelemetryRef = useRef(routeTelemetry);
  useEffect(() => {
    mapSpeedOverlayRef.current = mapSpeedOverlay;
    routeSpeedMetaRef.current = routeSpeedMeta;
    routeTelemetryRef.current = routeTelemetry;
  }, [mapSpeedOverlay, routeSpeedMeta, routeTelemetry]);

  let canvas = map.getCanvasContainer();

  const onMouseEnter = useCallback(() => {
    map.getCanvas().style.cursor = mapDragModeRef.current === 'locked' ? 'pointer' : 'move';
  }, []);
  const onMouseLeave = useCallback(() => (map.getCanvas().style.cursor = ''), []);

  const onMove = useCallback(
    (e) => {
      // Set a UI indicator for dragging.
      canvas.style.cursor = 'grabbing';
      let auxroute = testkeepValue.getroute();

      let auxselectpoint = testkeepValue.getSelectwp();
      if (auxselectpoint.id >= 0) {
        const targetRoute = auxroute[auxselectpoint.route_id];
        const targetWp = targetRoute?.wp?.[auxselectpoint.id];
        if (targetWp) {
          if (mapDragModeRef.current === 'route') {
            const dLat = e.lngLat.lat - targetWp.pos[0];
            const dLng = e.lngLat.lng - targetWp.pos[1];
            targetRoute.wp.forEach((wp) => {
              wp.pos[0] += dLat;
              wp.pos[1] += dLng;
            });
          } else {
            targetWp.pos[0] = e.lngLat.lat;
            targetWp.pos[1] = e.lngLat.lng;
          }
        }
      }

      let waypointPosition = routeTowaypoints(auxroute);
      map.getSource(routePoints).setData({
        type: 'FeatureCollection',
        features: waypointPosition.map((position) => ({
          type: 'Feature',
          geometry: {
            type: 'Point',
            coordinates: [position.longitude, position.latitude],
          },
          properties: createFeature(auxroute, position),
        })),
      });

      map.getSource(id).setData({
        type: 'FeatureCollection',
        features: [
          ...(mapSpeedOverlayRef.current
            ? routesToSpeedFeatures(auxroute, routeSpeedMetaRef.current)
            : auxroute.flatMap((route) => routesToLineFeatures(route))),
          ...routesToEndpointFeatures(auxroute, routeTelemetryRef.current),
        ],
      });
    },
    [canvas, testkeepValue, routePoints, id],
  );

  const onUp = useCallback(
    (e) => {
      canvas.style.cursor = '';
      const auxselectpoint = testkeepValue.getSelectwp();

      // Dispatch directly to Redux with groupMode derived from mapDragModeRef
      dispatch(
        missionActions.moveWaypoint({
          wp_id: auxselectpoint.id,
          route_id: auxselectpoint.route_id,
          lng: e.lngLat.lng,
          lat: e.lngLat.lat,
          groupMode: mapDragModeRef.current === 'route',
        }),
      );

      testkeepValue.setSelecwp({ id: -1 });
      // Unbind mouse/touch events
      map.off('mousemove', onMove);
      map.off('touchmove', onMove);
    },
    [canvas, testkeepValue, dispatch, onMove],
  );

  const onMouseDown = useCallback(
    (e) => {
      // Always select/expand the clicked waypoint in the sidebar
      dispatch(missionActions.selectpoint(e.features[0].properties));

      // Only start dragging when map drag mode is unlocked ('waypoint' or 'route')
      if (mapDragModeRef.current === 'locked') return;

      e.preventDefault();
      testkeepValue.setSelecwp(e.features[0].properties);

      canvas.style.cursor = 'grab';
      map.on('mousemove', onMove);
      map.once('mouseup', onUp);
    },
    [testkeepValue, dispatch, canvas, onMove, onUp],
  );
  const onMouseTouchStart = useCallback(
    (e) => {
      if (e.points.length !== 1 || mapDragModeRef.current === 'locked') return;

      // Prevent the default map drag behavior.
      e.preventDefault();
      testkeepValue.setSelecwp(e.features[0].properties);

      map.on('touchmove', onMove);
      map.once('touchend', onUp);
    },
    [testkeepValue, onMove, onUp],
  );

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
    map.addLayer({
      source: id,
      id: 'mission-line',
      type: 'line',
      filter: ['all', ['==', ['get', 'kind'], 'segment'], ['!=', ['get', 'dashed'], true]],
      paint: {
        'line-color': ['get', 'color'],
        'line-width': ['coalesce', ['get', 'width'], 2],
      },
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
    });
    map.addLayer({
      source: id,
      id: 'mission-speed-labels',
      type: 'symbol',
      filter: ['==', ['get', 'kind'], 'speed-label'],
      layout: {
        'text-field': ['get', 'label'],
        'text-font': findFonts(map),
        'text-size': 11,
        'text-allow-overlap': false,
      },
      paint: {
        'text-color': ['get', 'color'],
        'text-halo-color': 'white',
        'text-halo-width': 2,
      },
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
    });
    map.addLayer({
      id: 'mission-points',
      type: 'symbol',
      source: routePoints,
      filter: ['!has', 'point_count'],
      layout: {
        'icon-image': '{category}-{color}',
        'icon-size': iconScale,
        'icon-allow-overlap': true,
        'text-allow-overlap': true,
        'text-field': '{id}',
        'text-font': findFonts(map),
        'text-size': 14,
        'icon-rotate': ['get', 'rotation'],
        'icon-rotation-alignment': 'map',
      },
      paint: {
        'text-color': 'white',
      },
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
    });
    map.on('mouseenter', 'mission-points', onMouseEnter);
    map.on('mouseleave', 'mission-points', onMouseLeave);
    map.on('mousedown', 'mission-points', onMouseDown);
    map.on('touchstart', 'mission-points', onMouseTouchStart);

    //https://stackoverflow.com/questions/72010274/stopping-map-on-listener-in-mapbox-gl-js
    //https://stackoverflow.com/questions/63036623/how-to-disable-an-event-listener-in-mapbox
    //map.off("click", "mission-points");
    return () => {
      map.off('mouseenter', 'mission-points', onMouseEnter);
      map.off('mouseleave', 'mission-points', onMouseLeave);
      map.off('mousedown', 'mission-points', onMouseDown);
      map.off('touchstart', 'mission-points', onMouseTouchStart);
      if (map.getLayer('mission-line')) {
        map.removeLayer('mission-line');
      }
      if (map.getLayer('mission-line-transit')) {
        map.removeLayer('mission-line-transit');
      }
      if (map.getLayer('mission-line-endpoints')) {
        map.removeLayer('mission-line-endpoints');
      }
      if (map.getLayer('mission-speed-labels')) {
        map.removeLayer('mission-speed-labels');
      }
      if (map.getLayer('mission-title')) {
        map.removeLayer('mission-title');
      }
      if (map.getLayer('mission-points')) {
        map.removeLayer('mission-points');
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
  }, [
    clusters,
    id,
    mapCluster,
    onMouseDown,
    onMouseTouchStart,
    onMouseEnter,
    onMouseLeave,
    routePoints,
  ]);

  useEffect(() => {
    testkeepValue.initroute(routes);
    let waypointPosition = routeTowaypoints(routes);

    map.getSource(routePoints).setData({
      type: 'FeatureCollection',
      features: waypointPosition.map((position) => ({
        type: 'Feature',
        geometry: {
          type: 'Point',
          coordinates: [position.longitude, position.latitude],
        },
        properties: createFeature(routes, position),
      })),
    });

    map.getSource(id).setData({
      type: 'FeatureCollection',
      features: [
        ...(mapSpeedOverlay
          ? routesToSpeedFeatures(routes, routeSpeedMeta)
          : routes.flatMap((route) => routesToLineFeatures(route))),
        ...routesToEndpointFeatures(routes, routeTelemetry),
      ],
    });
  }, [routes, mapSpeedOverlay, routeSpeedMeta, routeTelemetry, testkeepValue, routePoints, id]);

  return null;
};
