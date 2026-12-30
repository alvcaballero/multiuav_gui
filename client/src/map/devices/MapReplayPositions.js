import { useEffect, useId, useRef } from 'react';
import { useSelector } from 'react-redux';
import { map } from '../core/mapInstance';
import { findFonts } from '../core/mapUtil';
import { deviceIconKey } from '../core/preloadImages';
import { positionAt, TRACK_STATE } from '../../common/util/playback';

const EMPTY = { type: 'FeatureCollection', features: [] };

/**
 * The drones of a playback at the clock's instant. Not MapPositions: that one is the live fleet (its clusters, and
 * the badge of the plan in the editor). Painted straight from the clock on every frame, without React state.
 * A drone in a recording gap is drawn faded at its last known position, and its name says so.
 *
 * @param {object} props
 * @param {Array<{ deviceId: number, name: string, color: string, samples: object[] }>} props.tracks
 * @param {object} props.clock - createPlaybackClock()
 * @param {number|null} props.followId - the drone the map stays centered on
 */
const MapReplayPositions = ({ tracks, clock, followId = null }) => {
  const id = useId();
  const devices = useSelector((state) => state.devices.items);
  const paintRef = useRef(null);

  useEffect(() => {
    map.addSource(id, { type: 'geojson', data: EMPTY });
    const opacity = ['case', ['get', 'stale'], 0.4, 1];
    map.addLayer({
      id: `${id}-halo`,
      type: 'circle',
      source: id,
      paint: {
        'circle-radius': 19,
        'circle-color': ['get', 'color'],
        'circle-opacity': ['case', ['get', 'stale'], 0.15, 0.35],
        'circle-stroke-color': ['get', 'color'],
        'circle-stroke-width': 2,
        'circle-stroke-opacity': opacity,
      },
    });
    map.addLayer({
      id: `${id}-icon`,
      type: 'symbol',
      source: id,
      layout: {
        'icon-image': '{category}-neutral',
        'icon-allow-overlap': true,
        'text-field': '{label}',
        'text-allow-overlap': true,
        'text-anchor': 'bottom',
        'text-offset': [0, -2],
        'text-font': findFonts(map),
        'text-size': 12,
      },
      paint: { 'icon-opacity': opacity, 'text-halo-color': 'white', 'text-halo-width': 1 },
    });
    map.addLayer({
      id: `${id}-direction`,
      type: 'symbol',
      source: id,
      filter: ['!', ['get', 'stale']],
      layout: {
        'icon-image': 'direction',
        'icon-allow-overlap': true,
        'icon-rotate': ['get', 'rotation'],
        'icon-rotation-alignment': 'map',
      },
    });
    return () => {
      ['direction', 'icon', 'halo'].forEach((layer) => {
        if (map.getLayer(`${id}-${layer}`)) map.removeLayer(`${id}-${layer}`);
      });
      if (map.getSource(id)) map.removeSource(id);
    };
  }, [id]);

  useEffect(() => {
    paintRef.current = ({ time }) => {
      const features = tracks.flatMap((track) => {
        const { state, position } = positionAt(track.samples, time);
        if (!position) return [];
        const stale = state === TRACK_STATE.GAP;
        const coordinates = [position.longitude, position.latitude];
        if (track.deviceId === followId) map.jumpTo({ center: coordinates });
        return [
          {
            type: 'Feature',
            geometry: { type: 'Point', coordinates },
            properties: {
              category: deviceIconKey(devices[track.deviceId]),
              label: stale ? `${track.name} (no data)` : track.name,
              color: track.color,
              rotation: position.course,
              stale,
            },
          },
        ];
      });
      map.getSource(id)?.setData({ type: 'FeatureCollection', features });
    };
    paintRef.current(clock.getState());
  }, [tracks, devices, followId, clock, id]);

  useEffect(() => clock.onFrame((state) => paintRef.current?.(state)), [clock]);

  return null;
};

export default MapReplayPositions;
