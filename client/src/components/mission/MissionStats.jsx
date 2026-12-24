import { memo, useMemo } from 'react';
import { useSelector } from 'react-redux';
import {
  Box,
  Chip,
  Paper,
  Typography,
  Table,
  TableBody,
  TableCell,
  TableContainer,
  TableHead,
  TableRow,
  Tooltip,
} from '@mui/material';
import RouteIcon from '@mui/icons-material/Route';
import AccessTimeIcon from '@mui/icons-material/AccessTime';
import StraightenIcon from '@mui/icons-material/Straighten';
import PlaceIcon from '@mui/icons-material/Place';
import HeightIcon from '@mui/icons-material/Height';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import {
  estimateRouteFlightTime,
  legSpeedOf,
  routeIdleSpeed,
} from '../../common/util/speedProfile';
import { isSurfaceVehicleType } from '../devices/deviceIdentity';

const radiansToLength = (radians, units) => {
  const factor = {
    kilometers: 6371,
    miles: 3958.8,
    meters: 6371000,
    feet: 20903520,
    degrees: 57.2958,
    radians: 1,
  }[units || 'meters'];
  return radians * factor;
};

const haversineDistance2D = (lat1, lon1, lat2, lon2) => {
  const toRad = (deg) => (deg * Math.PI) / 180;

  const dLat = toRad(lat2 - lat1);
  const dLon = toRad(lon2 - lon1);
  const lat1Rad = toRad(lat1);
  const lat2Rad = toRad(lat2);

  const a =
    Math.pow(Math.sin(dLat / 2), 2) +
    Math.pow(Math.sin(dLon / 2), 2) * Math.cos(lat1Rad) * Math.cos(lat2Rad);

  return radiansToLength(2 * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a)), 'meters');
};

const haversineDistance3D = (lat1, lon1, alt1, lat2, lon2, alt2) => {
  const horizontalDistance = haversineDistance2D(lat1, lon1, lat2, lon2);
  const verticalDistance = alt2 - alt1;
  return Math.sqrt(horizontalDistance * horizontalDistance + verticalDistance * verticalDistance);
};

const calculateRouteDistance = (waypoints, include3D = false) => {
  if (!waypoints || waypoints.length < 2) return 0;

  let totalDistance = 0;
  for (let i = 1; i < waypoints.length; i++) {
    const [lat1, lon1, alt1] = waypoints[i - 1].pos;
    const [lat2, lon2, alt2] = waypoints[i].pos;
    if (include3D) {
      if (i === 1) totalDistance += alt1;
      if (i === waypoints.length - 1) totalDistance += alt2;
      totalDistance += haversineDistance3D(lat1, lon1, alt1, lat2, lon2, alt2);
    } else {
      totalDistance += haversineDistance2D(lat1, lon1, lat2, lon2);
    }
  }
  return totalDistance;
};

export const formatTime = (seconds) => {
  if (seconds < 60) {
    return `${Math.round(seconds)}s`;
  }
  const hrs = Math.floor(seconds / 3600);
  const mins = Math.floor((seconds % 3600) / 60);
  const secs = Math.round(seconds % 60);

  if (hrs > 0) {
    return `${hrs}h ${mins}m ${secs}s`;
  }
  return `${mins}m ${secs}s`;
};

export const formatDistance = (meters) => {
  if (meters >= 1000) {
    return `${(meters / 1000).toFixed(2)} km`;
  }
  return `${Math.round(meters)} m`;
};

const formatAltitudeRange = (minAlt, maxAlt) => {
  if (minAlt === null || maxAlt === null) return '—';
  const min = Math.round(minAlt);
  const max = Math.round(maxAlt);
  return min === max ? `${min} m` : `${min}–${max} m`;
};

export const computeMissionStats = (missionRoutes, surfaceByRoute = null) => {
  if (!missionRoutes || missionRoutes.length === 0) {
    return null;
  }

  const routeStats = missionRoutes.map((route, index) => {
    const isSurface = Boolean(surfaceByRoute?.[index]);
    const distance2D = calculateRouteDistance(route.wp, false);
    const distance3D = isSurface ? distance2D : calculateRouteDistance(route.wp, true);
    const waypoints = route.wp?.length || 0;
    const maxVel = route.attributes?.max_vel ?? null;
    const idleVel = routeIdleSpeed(route);
    const time = estimateRouteFlightTime(route, { isSurface });
    const legSpeeds = (route.wp ?? [])
      .map((wp) => legSpeedOf(route, wp, idleVel))
      .filter((s) => Number.isFinite(s));
    const minSpeed = legSpeeds.length > 0 ? Math.min(...legSpeeds) : idleVel;
    const maxSpeed = legSpeeds.length > 0 ? Math.max(...legSpeeds) : idleVel;

    const alts = isSurface
      ? []
      : (route.wp ?? []).map((wp) => Number(wp.pos?.[2])).filter((alt) => Number.isFinite(alt));
    const minAlt = alts.length > 0 ? Math.min(...alts) : null;
    const maxAlt = alts.length > 0 ? Math.max(...alts) : null;

    return {
      id: route.id ?? index,
      color: routeColor(routeColorKey(route, index)),
      taskId: route.task_id,
      name: route.name || route.task_id || `Route ${index}`,
      uav: route.uav || '',
      isSurface,
      distance2D,
      distance3D,
      waypoints,
      time,
      maxVel,
      idleVel,
      minSpeed,
      maxSpeed,
      minAlt,
      maxAlt,
    };
  });

  const totalStats = routeStats.reduce(
    (acc, route) => ({
      totalDistance2D: acc.totalDistance2D + route.distance2D,
      totalDistance3D: acc.totalDistance3D + route.distance3D,
      totalWaypoints: acc.totalWaypoints + route.waypoints,
      totalTime: Math.max(acc.totalTime, route.time),
      minAlt:
        route.minAlt === null
          ? acc.minAlt
          : acc.minAlt === null
            ? route.minAlt
            : Math.min(acc.minAlt, route.minAlt),
      maxAlt:
        route.maxAlt === null
          ? acc.maxAlt
          : acc.maxAlt === null
            ? route.maxAlt
            : Math.max(acc.maxAlt, route.maxAlt),
    }),
    {
      totalDistance2D: 0,
      totalDistance3D: 0,
      totalWaypoints: 0,
      totalTime: 0,
      minAlt: null,
      maxAlt: null,
    },
  );

  return {
    totalRoutes: missionRoutes.length,
    allSurface: routeStats.length > 0 && routeStats.every((r) => r.isSurface),
    ...totalStats,
    routeStats,
  };
};

const KpiCard = ({ icon, label, value, tooltip }) => {
  const card = (
    <Box
      sx={{
        display: 'flex',
        alignItems: 'center',
        gap: 1.25,
        px: 1.5,
        py: 0.75,
        borderRadius: 1.5,
        border: 1,
        borderColor: 'divider',
        bgcolor: 'action.hover',
        minWidth: 0,
      }}
    >
      <Box
        sx={{
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'center',
          width: 30,
          height: 30,
          borderRadius: 1,
          bgcolor: 'background.paper',
          border: 1,
          borderColor: 'divider',
          color: 'primary.main',
          flexShrink: 0,
        }}
      >
        {icon}
      </Box>
      <Box sx={{ minWidth: 0 }}>
        <Typography
          variant="caption"
          color="text.secondary"
          noWrap
          sx={{ display: 'block', lineHeight: 1.2 }}
        >
          {label}
        </Typography>
        <Typography
          variant="subtitle2"
          noWrap
          sx={{
            fontWeight: 700,
            fontSize: '0.95rem',
            lineHeight: 1.3,
            fontVariantNumeric: 'tabular-nums',
          }}
        >
          {value}
        </Typography>
      </Box>
    </Box>
  );

  return tooltip ? (
    <Tooltip title={tooltip} arrow>
      {card}
    </Tooltip>
  ) : (
    card
  );
};

// Doesn't read `positions` - memoized so MissionPage's 500ms position-tick
// re-render doesn't force a full stats recompute pass on every tick.
const MissionStats = memo(() => {
  const missionRoutes = useSelector((state) => state.mission.route);
  const surfaceFlagsJson = useSelector((state) => {
    const devices = Object.values(state.devices.items || {});
    return JSON.stringify(
      state.mission.route.map((rt) => {
        const dev = devices.find((d) => d?.name === rt?.uav);
        return isSurfaceVehicleType(dev?.platform?.vehicleType);
      }),
    );
  });
  const surfaceFlags = useMemo(() => JSON.parse(surfaceFlagsJson), [surfaceFlagsJson]);

  const stats = useMemo(
    () => computeMissionStats(missionRoutes, surfaceFlags),
    [missionRoutes, surfaceFlags],
  );

  if (!stats) {
    return (
      <Box
        sx={{
          height: '100%',
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'center',
          color: 'text.disabled',
          p: 2,
        }}
      >
        <Typography variant="body2" color="text.secondary">
          No routes defined. Add waypoints to see statistics.
        </Typography>
      </Box>
    );
  }

  return (
    <Box
      sx={{
        height: '100%',
        display: 'flex',
        flexDirection: 'column',
        p: 1.5,
        gap: 1.25,
        overflow: 'hidden',
      }}
    >
      {/* Compact KPI Strip */}
      <Box
        sx={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(135px, 1fr))',
          gap: 1,
          flexShrink: 0,
        }}
      >
        <KpiCard icon={<RouteIcon fontSize="small" />} label="Routes" value={stats.totalRoutes} />
        <KpiCard
          icon={<PlaceIcon fontSize="small" />}
          label="Waypoints"
          value={stats.totalWaypoints}
        />
        <KpiCard
          icon={<StraightenIcon fontSize="small" />}
          label={stats.allSurface ? 'Distance' : 'Distance 2D'}
          value={formatDistance(stats.totalDistance2D)}
        />
        {!stats.allSurface && (
          <KpiCard
            icon={<StraightenIcon fontSize="small" color="secondary" />}
            label="Distance 3D"
            value={formatDistance(stats.totalDistance3D)}
            tooltip="Includes takeoff, landing, and altitude changes"
          />
        )}
        {!stats.allSurface && (
          <KpiCard
            icon={<HeightIcon fontSize="small" />}
            label="Altitude"
            value={formatAltitudeRange(stats.minAlt, stats.maxAlt)}
          />
        )}
        <KpiCard
          icon={<AccessTimeIcon fontSize="small" />}
          label="Est. Time"
          value={formatTime(stats.totalTime)}
          tooltip={`Max route duration: ${Math.round(stats.totalTime)} s`}
        />
      </Box>

      {/* Routes Detail Table */}
      <TableContainer
        component={Paper}
        variant="outlined"
        sx={{
          flex: 1,
          minHeight: 0,
          overflow: 'auto',
        }}
      >
        <Table size="small" stickyHeader>
          <TableHead>
            <TableRow
              sx={{
                '& th': {
                  fontWeight: 600,
                  fontSize: '0.75rem',
                  color: 'text.secondary',
                  py: 0.75,
                  whiteSpace: 'nowrap',
                },
              }}
            >
              <TableCell>Route</TableCell>
              <TableCell>Device</TableCell>
              <TableCell align="right">WPs</TableCell>
              <TableCell align="right">{stats.allSurface ? 'Dist' : 'Dist 2D'}</TableCell>
              {!stats.allSurface && <TableCell align="right">Dist 3D</TableCell>}
              {!stats.allSurface && <TableCell align="right">Alt</TableCell>}
              <TableCell align="right">Time</TableCell>
              <TableCell align="right">Vel (m/s)</TableCell>
            </TableRow>
          </TableHead>
          <TableBody
            sx={{
              '& td': {
                fontSize: '0.8rem',
                py: 0.65,
                fontVariantNumeric: 'tabular-nums',
                whiteSpace: 'nowrap',
              },
            }}
          >
            {stats.routeStats.map((route) => (
              <TableRow key={route.id} hover>
                <TableCell>
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                    <Box
                      sx={{
                        width: 9,
                        height: 9,
                        borderRadius: '50%',
                        bgcolor: route.color,
                        flexShrink: 0,
                      }}
                    />
                    <Typography variant="body2" sx={{ fontWeight: 500, fontSize: '0.8rem' }}>
                      {route.name}
                    </Typography>
                  </Box>
                </TableCell>
                <TableCell>
                  {route.uav ? (
                    <Chip
                      size="small"
                      variant="outlined"
                      label={route.uav}
                      sx={{ height: 20, fontSize: '0.72rem' }}
                    />
                  ) : (
                    <Typography variant="caption" color="text.disabled">
                      unassigned
                    </Typography>
                  )}
                </TableCell>
                <TableCell align="right">{route.waypoints}</TableCell>
                <TableCell align="right">{formatDistance(route.distance2D)}</TableCell>
                {!stats.allSurface && (
                  <TableCell align="right">
                    {route.isSurface ? '—' : formatDistance(route.distance3D)}
                  </TableCell>
                )}
                {!stats.allSurface && (
                  <TableCell align="right">
                    {formatAltitudeRange(route.minAlt, route.maxAlt)}
                  </TableCell>
                )}
                <TableCell align="right">{formatTime(route.time)}</TableCell>
                <TableCell align="right">
                  <Tooltip
                    title={
                      route.maxVel != null
                        ? `Cruise: ${route.idleVel} m/s · Max limit: ${route.maxVel} m/s`
                        : `Cruise: ${route.idleVel} m/s`
                    }
                    arrow
                  >
                    <span>
                      {route.minSpeed === route.maxSpeed
                        ? `${route.minSpeed}`
                        : `${route.minSpeed}–${route.maxSpeed}`}
                    </span>
                  </Tooltip>
                </TableCell>
              </TableRow>
            ))}
          </TableBody>
        </Table>
      </TableContainer>
    </Box>
  );
});

export default MissionStats;
