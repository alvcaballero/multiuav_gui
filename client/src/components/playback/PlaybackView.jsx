import { Suspense, lazy, useEffect, useMemo } from 'react';
import { Box, CircularProgress, Paper, ToggleButton, ToggleButtonGroup } from '@mui/material';

import { map } from '../../map/core/mapInstance';
import MapView from '../../map/core/MapView';
import { MapMissions } from '../../map/mission/MapMissions';
import MapFlightPath from '../../map/mission/MapFlightPath';
import MapMarkers from '../../map/environment/MapMarkers';
import MapReplayPositions from '../../map/devices/MapReplayPositions';
import { trackSegments } from '../../common/util/playback';
import usePersistedState from '../../common/util/usePersistedState';

const PlaybackScene3D = lazy(() => import('./PlaybackScene3D'));

/** Frames the plan and what was flown, when they arrive and when the 2D map comes back. */
const MapFitFlight = ({ lines, routes }) => {
  useEffect(() => {
    const coordinates = [
      ...(routes ?? []).flatMap((route) => route.wp ?? []).map((wp) => [wp.pos[1], wp.pos[0]]),
      ...lines.flatMap((line) => line.points),
    ];
    if (coordinates.length === 0) return;
    // A loop, not Math.min(...all): a long recording has more points than a call takes arguments.
    let [west, south, east, north] = [Infinity, Infinity, -Infinity, -Infinity];
    coordinates.forEach(([lng, lat]) => {
      west = Math.min(west, lng);
      east = Math.max(east, lng);
      south = Math.min(south, lat);
      north = Math.max(north, lat);
    });
    map.fitBounds(
      [
        [west, south],
        [east, north],
      ],
      { padding: 60, animate: false, maxZoom: 18 },
    );
  }, [lines, routes]);
  return null;
};

/**
 * A recorded flight, in 2D or 3D, at the instant of `clock`. Nothing live is drawn: the drones are those of `tracks`,
 * and what depends on where a drone is (the plan's approach lines, its ground level) uses `positions`.
 *
 * @param {object} props
 * @param {Array<{ deviceId: number, name: string, color: string, samples: object[] }>} props.tracks - one per drone
 * @param {Array<{ color: string, samples: object[] }>} props.paths - what is drawn as flown
 * @param {object} props.clock - usePlaybackClock()
 * @param {number|null} [props.followId] - the drone the view follows
 * @param {object[]} [props.routes] - the plan it flew, as editor routes
 * @param {{ bases: object[], elements: object[] }} [props.markers]
 * @param {Record<string, object>} [props.positions] - each drone's first recorded position
 */
const PlaybackView = ({ tracks, paths, clock, followId = null, routes, markers, positions }) => {
  const [view, setView] = usePersistedState('playbackView', '2d');

  const lines = useMemo(
    () =>
      paths.flatMap((path) =>
        trackSegments(path.samples)
          .filter((segment) => segment.length > 1)
          .map((segment) => ({
            color: path.color,
            points: segment.map((sample) => [sample.longitude, sample.latitude]),
          })),
      ),
    [paths],
  );

  return (
    <Box sx={{ position: 'relative', width: '100%', height: '100%', display: 'flex' }}>
      {view === '3d' ? (
        <Suspense
          fallback={
            <Box sx={{ flex: 1, display: 'grid', placeItems: 'center' }}>
              <CircularProgress />
            </Box>
          }
        >
          <PlaybackScene3D
            tracks={tracks}
            paths={paths}
            clock={clock}
            followId={followId}
            routes={routes}
            markers={markers}
            positions={positions}
          />
        </Suspense>
      ) : (
        <MapView>
          {routes && <MapMissions routes={routes} positions={positions ?? {}} />}
          <MapFlightPath tracks={lines} />
          {markers && <MapMarkers markers={markers} />}
          <MapReplayPositions tracks={tracks} clock={clock} followId={followId} />
          <MapFitFlight lines={lines} routes={routes} />
        </MapView>
      )}
      <Paper elevation={2} sx={{ position: 'absolute', top: 10, left: 10, zIndex: 2 }}>
        <ToggleButtonGroup
          exclusive
          size="small"
          value={view}
          onChange={(_, next) => next && setView(next)}
          aria-label="Map view"
        >
          <ToggleButton value="2d" sx={{ py: 0.25, px: 1.5 }}>
            2D
          </ToggleButton>
          <ToggleButton value="3d" sx={{ py: 0.25, px: 1.5 }}>
            3D
          </ToggleButton>
        </ToggleButtonGroup>
      </Paper>
    </Box>
  );
};

export default PlaybackView;
