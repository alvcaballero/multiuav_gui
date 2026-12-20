import { Fragment, memo, useState, useMemo } from 'react';
import { useSelector, useDispatch } from 'react-redux';
import {
  Area,
  CartesianGrid,
  ComposedChart,
  Line,
  Legend,
  ReferenceArea,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import {
  Button,
  FormControl,
  InputLabel,
  Select,
  Box,
  MenuItem,
  CircularProgress,
  Tooltip as MuiTooltip,
  useTheme,
} from '@mui/material';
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

const MAX_LOW_LISTED = 3; // the tightest ones, in the header; the rest are one hover away
const MAX_LOW_TOOLTIP = 20; // what that hover lists, then a count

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
    padding: '8px',
    border: `1px solid ${theme.palette.divider}`,
    borderRadius: '4px',
    boxShadow: theme.shadows[2],
  },
  tooltipLabel: {
    marginBottom: '6px',
    fontWeight: 500,
  },
  tooltipRoute: {
    fontSize: '14px',
    marginTop: '4px',
  },
}));

// The server leaves a ground it does not know as null (never 0): say so instead of drawing sea level.
const terrainText = (item) => {
  const terrain = item.terrain_elevation === null ? 'sin datos' : `${item.terrain_elevation} m`;
  const margin =
    item.clearance === null || item.clearance === undefined
      ? ''
      : ` - Margen: ${item.clearance.toFixed(1)} m`;
  return item.uavheight
    ? `Terreno: ${terrain} - UAV: ${item.uavheight} m${margin}`
    : `Terreno: ${terrain}${margin}`;
};

const buildTooltipItems = (payload) => {
  const list = [{ ...payload[0].payload, color: payload[0].color }];
  payload.forEach((item) => {
    if (!list.some((existing) => item.payload.rt === existing.rt)) {
      list.push({ ...item.payload, color: item.color });
    }
  });
  return list;
};

const CustomTooltip = ({ active, payload, label }) => {
  const { classes } = useStyles();
  if (!active || !payload?.length) return null;

  const list = buildTooltipItems(payload);

  return (
    <div className={classes.tooltipContainer}>
      <div className={classes.tooltipLabel}>{`Distancia: ${label} m`}</div>
      {list.map((item) => (
        <Fragment key={`tooltip-${item.rt}`}>
          <div className={classes.tooltipRoute} style={{ color: item.color }}>
            {`Ruta ${item.rt} - WP ${item.wp}`}
          </div>
          <div className={classes.tooltipRoute} style={{ color: item.color }}>
            {terrainText(item)}
          </div>
        </Fragment>
      ))}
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

  const missionRoute = useSelector((state) => state.mission.route);
  const elevProfile = useSelector((state) => state.mission.elevation.profile);

  const missionGeometry = useMemo(() => getWpListFromRoute(missionRoute), [missionRoute]);
  // what moves the takeoff ground of a route besides its waypoints (device, dependencies, height reference)
  const metaKeys = useMemo(() => missionRoute.map(routeMetaKey), [missionRoute]);
  const metaSignature = metaKeys.join('|');
  const lowPoints = useMemo(() => lowClearancePoints(elevProfile), [elevProfile]);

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
      <Box sx={{ display: 'flex', flexWrap: 'wrap', margin: '10px', alignItems: 'center' }}>
        <span style={{ marginInline: '20px' }}>Elevation Profile</span>
        <FormControl size="small">
          <InputLabel id="elevation-route-select-label">Route</InputLabel>
          <Select
            labelId="elevation-route-select-label"
            id="elevation-route-select"
            value={selectRT}
            label="Route"
            onChange={(e) => {
              setSelectRT(e.target.value);
              setZoom(null); // another route, another distances
            }}
          >
            <MenuItem value={-1}>All Routes</MenuItem>
            {elevProfile.map((_, index) => (
              <MenuItem key={`route-${index}`} value={index}>
                Route {index}
              </MenuItem>
            ))}
          </Select>
        </FormControl>
        {loading && <CircularProgress size={20} sx={{ ml: 2 }} />}
        {zoom ? (
          <Button size="small" onClick={() => setZoom(null)} sx={{ ml: 2 }}>
            {`Reset zoom (${Math.round(zoom[0])}–${Math.round(zoom[1])} m)`}
          </Button>
        ) : (
          chartData.length > 0 && (
            <Box component="span" sx={{ ml: 2, color: 'text.disabled', fontSize: 13 }}>
              Arrastrá sobre el gráfico para ampliar
            </Box>
          )
        )}
        {warning && (
          <Box component="span" sx={{ ml: 2, color: 'warning.main', fontSize: 13 }}>
            {`Terreno incompleto: ${warning}`}
          </Box>
        )}
        {lowPoints.length > 0 && (
          <Box sx={{ ml: 'auto', mr: '30px', color: 'error.main', fontSize: 12, lineHeight: 1.4 }}>
            <div>{`${lowPoints.length} puntos bajo el margen mínimo (el más ajustado primero):`}</div>
            {lowPoints.slice(0, MAX_LOW_LISTED).map((point) => (
              <div key={`${point.route}-${point.where}-${point.length}`}>{`· ${point.text}`}</div>
            ))}
            {lowPoints.length > MAX_LOW_LISTED && (
              <MuiTooltip
                placement="bottom-end"
                title={
                  <Box sx={{ fontSize: 12 }}>
                    {lowPoints.slice(0, MAX_LOW_TOOLTIP).map((point) => (
                      <div key={`${point.route}-${point.where}-${point.length}`}>{point.text}</div>
                    ))}
                    {lowPoints.length > MAX_LOW_TOOLTIP && (
                      <div>{`… y ${lowPoints.length - MAX_LOW_TOOLTIP} más`}</div>
                    )}
                  </Box>
                }
              >
                <div style={{ cursor: 'help', textDecoration: 'underline dotted' }}>
                  {`· y ${lowPoints.length - MAX_LOW_LISTED} más (ver todos)`}
                </div>
              </MuiTooltip>
            )}
          </Box>
        )}
      </Box>

      {active && (
        <div className={classes.chart}>
          <ResponsiveContainer>
            <ComposedChart
              data={chartData}
              margin={{ top: 10, right: 40, left: 0, bottom: 10 }}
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
              />
              <YAxis
                type="number"
                tickFormatter={(value) => value.toFixed(2)}
                domain={[minValue - range / 5, maxValue + range / 5]}
              />
              <CartesianGrid strokeDasharray="3 3" />
              <Tooltip content={<CustomTooltip />} />
              <Legend />
              {selectedItems.map((item, idx) => (
                <Fragment key={`route-${idx}`}>
                  <Area
                    type="monotone"
                    dataKey="terrain_elevation"
                    data={item.data}
                    name={item.name}
                    stroke={item.color}
                    strokeOpacity={0.4}
                    strokeWidth={1}
                    fill={item.color}
                    fillOpacity={0.18}
                    baseValue="dataMin"
                    activeDot={{ r: 4 }}
                  />
                  <Line
                    connectNulls
                    dataKey="uavheight"
                    data={item.data}
                    name={`${item.name}-v`}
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
          {chartData.length === 0 && (
            <div className={classes.chartOverlay}>Sin datos de elevación</div>
          )}
        </div>
      )}
    </div>
  );
});

export default MissionElevation;
