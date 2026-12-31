import { useEffect, useId, useLayoutEffect, useMemo, useRef } from 'react';
import { useSelector } from 'react-redux';
import { map } from '../core/mapInstance';
import { findFonts } from '../core/mapUtil';
import { HAZARD } from '../../common/theme/palette';
import { buildMission4DSchedule, sampleMission4DAtTime } from '../../common/util/mission4dSim';
import {
  getMissionSimState,
  subscribeMissionSimFrame,
  useMissionSimScenePoints,
} from '../../common/util/missionSimStore';

const EMPTY = { type: 'FeatureCollection', features: [] };

/**
 * The 4D simulation on the 2D map: one dot per airborne drone at the shared clock's instant, and a line
 * with its distance between two that are close (amber under caution, red under danger, from server config).
 * Shares the 3D DEM geometry when a 3D view is mounted, or falls back to the server elevation profile.
 * Fed straight from the clock on every frame: nothing goes through React state.
 */
export const MapMissionSim = () => {
  const id = useId();
  const dronesSource = `${id}-sim-drones`;
  const linksSource = `${id}-sim-links`;
  const routes = useSelector((state) => state.mission.route);
  const elevProfile = useSelector((state) => state.mission.elevation.profile);
  const origin = useSelector((state) => state.session.scene3d.origin);
  const simParams = useSelector((state) => state.session.server?.missionSim);
  const scene3d = useMissionSimScenePoints();
  const activeScenePoints = scene3d.routes === routes ? scene3d.points : null;
  const schedule = useMemo(
    () => buildMission4DSchedule(routes, activeScenePoints, origin, { simParams, elevProfile }),
    // the origin only matters as the local frame of the fallback projection
    // eslint-disable-next-line @eslint-react/exhaustive-deps
    [routes, activeScenePoints, simParams, elevProfile],
  );
  const scheduleRef = useRef(schedule);
  useLayoutEffect(() => {
    scheduleRef.current = schedule;
  });
  const drawRef = useRef(null);

  useEffect(() => {
    map.addSource(dronesSource, { type: 'geojson', data: EMPTY });
    map.addSource(linksSource, { type: 'geojson', data: EMPTY });
    map.addLayer({
      id: `${id}-sim-links`,
      type: 'line',
      source: linksSource,
      metadata: { 'traccar:title': 'Simulation' },
      paint: {
        'line-color': ['get', 'color'],
        'line-width': 3,
        'line-dasharray': [2, 1.5],
      },
    });
    map.addLayer({
      id: `${id}-sim-link-labels`,
      type: 'symbol',
      source: linksSource,
      metadata: { 'traccar:title': 'Simulation' },
      layout: {
        'text-field': ['get', 'label'],
        'text-font': findFonts(map),
        'text-size': 12,
        'text-allow-overlap': true,
      },
      paint: { 'text-color': ['get', 'color'], 'text-halo-color': 'white', 'text-halo-width': 2 },
    });
    map.addLayer({
      id: `${id}-sim-drones`,
      type: 'circle',
      source: dronesSource,
      metadata: { 'traccar:title': 'Simulation' },
      paint: {
        'circle-radius': 7,
        'circle-color': ['get', 'color'],
        'circle-stroke-color': ['get', 'ring'],
        'circle-stroke-width': 3,
      },
    });
    map.addLayer({
      id: `${id}-sim-drone-labels`,
      type: 'symbol',
      source: dronesSource,
      metadata: { 'traccar:title': 'Simulation' },
      layout: {
        'text-field': ['get', 'label'],
        'text-font': findFonts(map),
        'text-size': 11,
        'text-offset': [0, 1.4],
        'text-allow-overlap': true,
      },
      paint: { 'text-color': '#111111', 'text-halo-color': 'white', 'text-halo-width': 2 },
    });

    const draw = () => {
      const sim = getMissionSimState();
      const droneSrc = map.getSource(dronesSource);
      const linkSrc = map.getSource(linksSource);
      if (!droneSrc || !linkSrc) return;
      if (!sim.active) {
        droneSrc.setData(EMPTY);
        linkSrc.setData(EMPTY);
        return;
      }
      const snap = sampleMission4DAtTime(scheduleRef.current, sim.time);
      const inDanger = new Set();
      snap.proximityLinks.forEach((l) => {
        if (l.level === 'danger') {
          inDanger.add(l.routeIndexA);
          inDanger.add(l.routeIndexB);
        }
      });
      droneSrc.setData({
        type: 'FeatureCollection',
        features: snap.activeDrones.map((d) => ({
          type: 'Feature',
          geometry: { type: 'Point', coordinates: [d.lon, d.lat] },
          properties: {
            color: d.color,
            ring: inDanger.has(d.routeIndex) ? HAZARD.danger : '#ffffff',
            label: d.uav || d.taskId,
          },
        })),
      });
      linkSrc.setData({
        type: 'FeatureCollection',
        features: snap.proximityLinks.map((l) => {
          const color = l.level === 'danger' ? HAZARD.danger : HAZARD.caution;
          return {
            type: 'Feature',
            geometry: { type: 'LineString', coordinates: [l.fromLatLon, l.toLatLon] },
            properties: { color, label: `${l.distance.toFixed(1)} m` },
          };
        }),
      });
    };

    drawRef.current = draw;
    draw();
    const unsubscribe = subscribeMissionSimFrame(draw);
    return () => {
      drawRef.current = null;
      unsubscribe();
      [
        `${id}-sim-drone-labels`,
        `${id}-sim-drones`,
        `${id}-sim-link-labels`,
        `${id}-sim-links`,
      ].forEach((layer) => {
        if (map.getLayer(layer)) map.removeLayer(layer);
      });
      [dronesSource, linksSource].forEach((src) => {
        if (map.getSource(src)) map.removeSource(src);
      });
    };
  }, [id, dronesSource, linksSource]);

  useEffect(() => {
    drawRef.current?.();
  }, [schedule]);

  return null;
};

export default MapMissionSim;
