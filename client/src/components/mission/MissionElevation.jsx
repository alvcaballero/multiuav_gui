import { Fragment, memo, useState, useMemo } from 'react';
import { useSelector, useDispatch } from 'react-redux';
import {
  Area,
  CartesianGrid,
  ComposedChart,
  Line,
  ReferenceArea,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import {
  Button,
  Chip,
  FormControl,
  InputLabel,
  Popover,
  Select,
  Box,
  MenuItem,
  CircularProgress,
  Tooltip as MuiTooltip,
  Typography,
  useTheme,
} from '@mui/material';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { makeStyles } from 'tss-react/mui';
import { missionActions } from '../../store';
import { useAsyncTask } from '../../reactHelper';
import {
  altitudesOf,
  hasMetaChanged,
  inRange,
  lowClearancePoints,
  profileItem,
  retargetProfile,
  routeMeta,
  routeMetaKey,
  zoomRange,
} from '../../common/util/elevationProfile';

const MAX_LOW_POPOVER = 30;

const formatAxisDistance = (meters) => {
  if (!Number.isFinite(meters)) return '';
  if (Math.abs(meters) >= 1000) {
    const km = meters / 1000;
    return `${Number.isInteger(km) ? km : km.toFixed(1)} km`;
  }
  return `${Math.round(meters)} m`;
};

// The distance (m) under the cursor, from the chart's mouse event; null outside the plot
const distanceAt = (event) => {
  if (event?.activeLabel === undefined || event.activeLabel === null) return null;
  const distance = Number(event.activeLabel);
  return Number.isFinite(distance) ? distance : null;
};

// A sample under the minimum clearance: a big red dot ringed in dark red, so it shows over the route's own dots
// (white-ringed) and over the ground fill. Colours come from the theme.
const lowDot =
  (theme) =>
  ({ cx, cy, key }) =>
    Number.isFinite(cx) && Number.isFinite(cy) ? (
      <circle
        key={key}
        cx={cx}
        cy={cy}
        r={6}
        fill={theme.palette.error.main}
        stroke={theme.palette.error.dark}
        strokeWidth={3}
      />
    ) : (
      <g key={key} />
    );

const useStyles = makeStyles()((theme) => ({
  chart: {
    position: 'relative',
    flexGrow: 1,
    overflow: 'hidden',
  },
  chartOverlay: {
    position: 'absolute',
    inset: 0,
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    pointerEvents: 'none',
    color: theme.palette.text.disabled,
  },
  content: {
    height: '100%',
    flexGrow: 1,
    alignItems: 'stretch',
    display: 'flex',
    flexDirection: 'column',
    overflowY: 'auto',
  },
  tooltipContainer: {
    background: theme.palette.background.paper,
    padding: '6px 10px',
    border: `1px solid ${theme.palette.divider}`,
    borderRadius: '6px',
    boxShadow: theme.shadows[3],
    fontSize: '12px',
    lineHeight: 1.45,
  },
  tooltipLabel: {
    marginBottom: '4px',
    fontWeight: 600,
    color: theme.palette.text.secondary,
  },
  tooltipRoute: {
    marginTop: '4px',
  },
  tooltipMetrics: {
    display: 'flex',
    gap: '10px',
    color: theme.palette.text.primary,
  },
}));

const buildTooltipItems = (payload, routeByRt) => {
  const seen = new Set();
  const list = [];
  payload.forEach((entry) => {
    const rt = entry.payload?.rt;
    if (seen.has(rt)) return;
    seen.add(rt);
    const meta = routeByRt[rt];
    list.push({
      ...entry.payload,
      color: meta?.color ?? entry.color,
      routeName: meta?.name ?? `Ruta ${rt}`,
    });
  });
  return list;
};

const CustomTooltip = ({ active, payload, label, routeByRt }) => {
  const { classes } = useStyles();
  const theme = useTheme();
  if (!active || !payload?.length) return null;

  const list = buildTooltipItems(payload, routeByRt);

  return (
    <div className={classes.tooltipContainer}>
      <div className={classes.tooltipLabel}>{formatAxisDistance(Number(label))}</div>
      {list.map((item) => {
        const terrain =
          item.terrain_elevation === null || item.terrain_elevation === undefined
            ? 'sin datos'
            : `${Math.round(item.terrain_elevation)} m`;
        const uavAlt =
          item.uavheight != null
            ? `${Math.round(Number(item.uavheight))} m`
            : Number.isFinite(item.flight)
              ? `${Math.round(item.flight)} m`
              : null;
        const hasClearance = item.clearance !== null && item.clearance !== undefined;
        const isLow = item.low !== null && item.low !== undefined;

        return (
          <div key={`tooltip-${item.rt}`} className={classes.tooltipRoute}>
            <div style={{ color: item.color, fontWeight: 600 }}>
              {item.routeName}
              {item.wp !== undefined ? ` · WP ${item.wp}` : ''}
            </div>
            <div className={classes.tooltipMetrics}>
              <span>{`Terreno: ${terrain}`}</span>
              {uavAlt && <span>{`UAV: ${uavAlt}`}</span>}
              {hasClearance && (
                <span
                  style={{
                    color: isLow ? theme.palette.error.main : theme.palette.success.main,
                    fontWeight: 600,
                  }}
                >
                  {`Margen: ${item.clearance.toFixed(1)} m`}
                </span>
              )}
            </div>
          </div>
        );
      })}
    </div>
  );
};

const getWpListFromRoute = (auxroute) =>
  auxroute.map((route) => route.wp.map((wp) => [wp.pos[0], wp.pos[1], wp.pos[2]]));

const getCoordinatesFromProfile = (profile) =>
  profile.map((route) =>
    route.data
      .filter((point) => point.wp !== undefined)
      .map((point) => [point.lat, point.lng, point.uav]),
  );

const hasGeometryChanged = (currentWaypoints, profileCoordinates) => {
  if (currentWaypoints.length !== profileCoordinates.length) return true;

  return currentWaypoints.some((currentRoute, i) => {
    const prevRoute = profileCoordinates[i] || [];
    if (currentRoute.length !== prevRoute.length) return true;

    return currentRoute.some((wp, j) => wp[0] !== prevRoute[j]?.[0] || wp[1] !== prevRoute[j]?.[1]);
  });
};

// Doesn't read `positions` - memoized so MissionPage's 500ms position-tick
// re-render doesn't re-run the elevation-profile effect/recharts diff on every tick.
const MissionElevation = memo(({ active = true }) => {
  const { classes } = useStyles();
  const theme = useTheme();
  const dispatch = useDispatch();
  const [selectRT, setSelectRT] = useState(-1);
  const [loading, setLoading] = useState(false);
  // what the server could not measure (no internet, outside the DEM): null when everything was
  const [warning, setWarning] = useState(null);
  // Zoom on the distance axis: `zoom` is the window shown ([from, to] in m, null = all of it), `drag` the selection
  // being made with the mouse
  const [zoom, setZoom] = useState(null);
  const [drag, setDrag] = useState(null);
  const [alertsAnchorEl, setAlertsAnchorEl] = useState(null);

  const missionRoute = useSelector((state) => state.mission.route);
  const elevProfile = useSelector((state) => state.mission.elevation.profile);

  const missionGeometry = useMemo(() => getWpListFromRoute(missionRoute), [missionRoute]);
  // what moves the takeoff ground of a route besides its waypoints (device, dependencies, height reference)
  const metaKeys = useMemo(() => missionRoute.map(routeMetaKey), [missionRoute]);
  const metaSignature = metaKeys.join('|');
  const lowPoints = useMemo(() => lowClearancePoints(elevProfile), [elevProfile]);

  const routeByRt = useMemo(
    () =>
      Object.fromEntries(
        elevProfile.map((item, idx) => [
          item.data[0]?.rt ?? idx,
          { name: item.name, color: item.color },
        ]),
      ),
    [elevProfile],
  );

  const selectedItems = useMemo(
    () => (selectRT === -1 ? elevProfile : elevProfile[selectRT] ? [elevProfile[selectRT]] : []),
    [selectRT, elevProfile],
  );

  const chartData = useMemo(() => selectedItems.flatMap((item) => item.data), [selectedItems]);

  const { minValue, maxValue, range } = useMemo(() => {
    // the vertical scale fits what is in the window, or the zoomed ground would stay squashed in the full range
    const visible = inRange(chartData, zoom);
    // ground the server does not know is null: it must not pull the scale down to 0 m
    const terrainElevations = visible
      .filter((p) => p.terrain_elevation !== null)
      .map((p) => Number(p.terrain_elevation));
    // the flight height of every sample (not only the waypoints): a window between two waypoints still has a flight
    const uavHeights = visible.map((p) =>
      Number.isFinite(p.flight) ? p.flight : p.uavheight ? Number(p.uavheight) : 0,
    );

    const min = terrainElevations.length > 0 ? Math.min(...terrainElevations) : 0;
    const max = uavHeights.length > 0 ? Math.max(...uavHeights) : 0;
    const span = max - min || 10;

    return { minValue: min, maxValue: max, range: span };
  }, [chartData, zoom]);

  // Drag over the chart to zoom the distance axis. Leaving the plot cancels the selection.
  const startDrag = (event) => {
    const at = distanceAt(event);
    if (at !== null) setDrag({ from: at, to: at });
  };
  const moveDrag = (event) => {
    const at = distanceAt(event);
    if (drag && at !== null) setDrag({ ...drag, to: at });
  };
  const endDrag = () => {
    if (!drag) return;
    const selected = zoomRange(drag.from, drag.to);
    if (selected) setZoom(selected);
    setDrag(null);
  };

  useAsyncTask(
    async ({ signal }) => {
      if (missionRoute.length === 0) return;

      const currentWaypoints = missionGeometry;
      const profileCoordinates =
        elevProfile.length > 0 ? getCoordinatesFromProfile(elevProfile) : [];

      const hasLastRouteWaypoints = currentWaypoints[currentWaypoints.length - 1]?.length > 0;
      if (!hasLastRouteWaypoints) return;

      if (
        !hasGeometryChanged(currentWaypoints, profileCoordinates) &&
        !hasMetaChanged(elevProfile, metaKeys)
      ) {
        // only heights moved: the ground is the same, so the clearance is redone here without asking again
        const updatedProfile = retargetProfile(elevProfile, missionRoute.map(altitudesOf));
        if (updatedProfile) {
          dispatch(missionActions.setElevationProfile(updatedProfile));
        }
        return;
      }

      setLoading(true);
      try {
        const response = await fetch('/api/map/elevation', {
          method: 'POST',
          headers: { Accept: 'application/json', 'Content-Type': 'application/json' },
          body: JSON.stringify({
            routes: currentWaypoints,
            routeMeta: missionRoute.map(routeMeta),
          }),
          signal,
        });

        if (!response.ok) throw new Error(`HTTP ${response.status}`);

        const result = await response.json();
        if (result.status && result.elevation) {
          // a server that predates the clearance (no `routes`) cannot be drawn: say so instead of crashing
          if (!Array.isArray(result.routes)) {
            throw new Error(
              'The server is older than this client (no route summaries): restart it',
            );
          }
          const elevationData = result.elevation.map((route, idx) =>
            profileItem(
              {
                name: missionRoute[idx]?.task_id ?? `RT${idx}`,
                data: route,
                color: routeColor(routeColorKey(missionRoute[idx], idx)),
                summary: result.routes[idx],
                minClearance: result.minClearance,
                metaKey: metaKeys[idx],
              },
              altitudesOf(missionRoute[idx]),
            ),
          );
          setSelectRT(-1);
          setZoom(null); // new distances: the old window means nothing
          setWarning(result.warning ?? null);
          dispatch(missionActions.setElevationProfile(elevationData));
        }
      } finally {
        setLoading(false);
      }
    },
    [missionGeometry, metaSignature],
  );

  return (
    <div className={classes.content}>
      <Box
        sx={{
          display: 'flex',
          flexWrap: 'nowrap',
          alignItems: 'center',
          gap: 1.5,
          px: 1.5,
          py: 0.75,
          minHeight: 44,
          overflowX: 'auto',
        }}
      >
        <FormControl size="small" sx={{ minWidth: 130, flexShrink: 0 }}>
          <InputLabel id="elevation-route-select-label">Ruta</InputLabel>
          <Select
            labelId="elevation-route-select-label"
            id="elevation-route-select"
            value={selectRT}
            label="Ruta"
            onChange={(e) => {
              setSelectRT(e.target.value);
              setZoom(null); // another route, another distances
            }}
          >
            <MenuItem value={-1}>Todas las rutas</MenuItem>
            {elevProfile.map((item, index) => (
              <MenuItem key={`route-${index}`} value={index}>
                {item.name}
              </MenuItem>
            ))}
          </Select>
        </FormControl>

        {loading && <CircularProgress size={18} sx={{ flexShrink: 0 }} />}

        {lowPoints.length > 0 && (
          <>
            <MuiTooltip title="Clic para ver el detalle de puntos bajo margen">
              <Chip
                size="small"
                color="error"
                icon={<WarningAmberIcon />}
                label={`${lowPoints.length} bajo margen`}
                onClick={(e) => setAlertsAnchorEl(e.currentTarget)}
                sx={{ flexShrink: 0, cursor: 'pointer' }}
              />
            </MuiTooltip>
            <Popover
              open={Boolean(alertsAnchorEl)}
              anchorEl={alertsAnchorEl}
              onClose={() => setAlertsAnchorEl(null)}
              anchorOrigin={{ vertical: 'bottom', horizontal: 'left' }}
              transformOrigin={{ vertical: 'top', horizontal: 'left' }}
            >
              <Box sx={{ p: 1.5, maxWidth: 360, maxHeight: 240, overflowY: 'auto' }}>
                <Typography
                  variant="caption"
                  color="error"
                  sx={{ fontWeight: 600, display: 'block', mb: 0.5 }}
                >
                  {`${lowPoints.length} puntos bajo el margen mínimo (más ajustado primero)`}
                </Typography>
                {lowPoints.slice(0, MAX_LOW_POPOVER).map((point) => (
                  <Typography
                    key={`${point.route}-${point.where}-${point.length}`}
                    variant="caption"
                    sx={{ display: 'block', lineHeight: 1.5 }}
                  >
                    {`· ${point.text}`}
                  </Typography>
                ))}
                {lowPoints.length > MAX_LOW_POPOVER && (
                  <Typography
                    variant="caption"
                    color="text.secondary"
                    sx={{ display: 'block', mt: 0.5 }}
                  >
                    {`… y ${lowPoints.length - MAX_LOW_POPOVER} más`}
                  </Typography>
                )}
              </Box>
            </Popover>
          </>
        )}

        {warning && (
          <MuiTooltip title={`Terreno incompleto: ${warning}`}>
            <Chip
              size="small"
              color="warning"
              variant="outlined"
              label="Terreno incompleto"
              sx={{ flexShrink: 0 }}
            />
          </MuiTooltip>
        )}

        {zoom ? (
          <Button
            size="small"
            variant="outlined"
            onClick={() => setZoom(null)}
            sx={{ ml: 'auto', flexShrink: 0, whiteSpace: 'nowrap' }}
          >
            {`Reset zoom (${formatAxisDistance(zoom[0])}–${formatAxisDistance(zoom[1])})`}
          </Button>
        ) : (
          chartData.length > 0 && (
            <Typography
              variant="caption"
              color="text.disabled"
              noWrap
              sx={{ ml: 'auto', flexShrink: 0 }}
            >
              Arrastrá sobre el gráfico para ampliar
            </Typography>
          )
        )}
      </Box>

      {active && (
        <div className={classes.chart}>
          <ResponsiveContainer>
            <ComposedChart
              data={chartData}
              margin={{ top: 8, right: 24, left: 4, bottom: 8 }}
              style={{ userSelect: 'none', cursor: 'crosshair' }}
              onMouseDown={startDrag}
              onMouseMove={moveDrag}
              onMouseUp={endDrag}
              onMouseLeave={() => setDrag(null)}
            >
              {/* allowDataOverflow: with a window, what is outside is clipped instead of stretching the axis */}
              <XAxis
                dataKey="length"
                type="number"
                domain={zoom ?? ['dataMin', 'dataMax']}
                allowDataOverflow
                tickFormatter={formatAxisDistance}
                tick={{ fontSize: 12 }}
              />
              <YAxis
                type="number"
                width={56}
                tickFormatter={(value) => `${Math.round(value)} m`}
                domain={[minValue - range / 5, maxValue + range / 5]}
                tick={{ fontSize: 12 }}
              />
              <CartesianGrid strokeDasharray="3 3" />
              <Tooltip content={<CustomTooltip routeByRt={routeByRt} />} />
              {selectedItems.map((item, idx) => (
                <Fragment key={`route-${idx}`}>
                  <Area
                    type="monotone"
                    dataKey="terrain_elevation"
                    data={item.data}
                    name={item.name}
                    legendType="none"
                    stroke={item.color}
                    strokeOpacity={0.4}
                    strokeWidth={1}
                    fill={item.color}
                    fillOpacity={0.18}
                    baseValue="dataMin"
                    activeDot={{ r: 3, fill: item.color }}
                  />
                  <Line
                    connectNulls
                    dataKey="uavheight"
                    data={item.data}
                    name={item.name}
                    stroke={item.color}
                    strokeWidth={2.5}
                    dot={{
                      r: 4,
                      fill: item.color,
                      stroke: theme.palette.background.paper,
                      strokeWidth: 1.5,
                    }}
                    activeDot={{
                      r: 6,
                      fill: item.color,
                      stroke: theme.palette.background.paper,
                      strokeWidth: 2,
                    }}
                  />
                  {/* Where the flight is under the minimum clearance over the ground: what the validator refuses.
                      After the route's own line so a waypoint's dot never hides it. */}
                  <Line
                    dataKey="low"
                    data={item.data}
                    name={`${item.name}-low`}
                    legendType="none"
                    stroke={theme.palette.error.main}
                    strokeWidth={5}
                    dot={lowDot(theme)}
                    activeDot={false}
                    isAnimationActive={false}
                  />
                </Fragment>
              ))}
              {drag && (
                <ReferenceArea
                  x1={drag.from}
                  x2={drag.to}
                  fill={theme.palette.primary.main}
                  fillOpacity={0.15}
                  stroke={theme.palette.primary.main}
                  strokeOpacity={0.4}
                />
              )}
            </ComposedChart>
          </ResponsiveContainer>
          {selectedItems.length > 0 && (
            <Box
              sx={{
                position: 'absolute',
                top: 12,
                right: 32,
                display: 'flex',
                flexWrap: 'wrap',
                alignItems: 'center',
                gap: 1.25,
                px: 1,
                py: 0.25,
                borderRadius: 1,
                border: 1,
                borderColor: 'divider',
                backgroundColor: 'background.paper',
                opacity: 0.88,
                pointerEvents: 'none',
              }}
            >
              {selectedItems.map((item, idx) => (
                <Box
                  key={`legend-${item.name}-${idx}`}
                  sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}
                >
                  <Box
                    sx={{
                      width: 14,
                      height: 3,
                      borderRadius: 1,
                      backgroundColor: item.color,
                    }}
                  />
                  <Typography variant="caption" sx={{ fontWeight: 500, lineHeight: 1.2 }}>
                    {item.name}
                  </Typography>
                </Box>
              ))}
            </Box>
          )}
          {chartData.length === 0 && (
            <div className={classes.chartOverlay}>Sin datos de elevación</div>
          )}
        </div>
      )}
    </div>
  );
});

export default MissionElevation;
