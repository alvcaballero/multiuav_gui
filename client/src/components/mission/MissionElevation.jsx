import { Fragment, memo, useState, useMemo } from 'react';
import { useSelector, useDispatch } from 'react-redux';
import {
  Area,
  CartesianGrid,
  ComposedChart,
  Line,
  Legend,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import {
  FormControl,
  InputLabel,
  Select,
  Box,
  MenuItem,
  CircularProgress,
  useTheme,
} from '@mui/material';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { makeStyles } from 'tss-react/mui';
import { missionActions } from '../../store';
import { useAsyncTask } from '../../reactHelper';
import {
  altitudesOf,
  hasMetaChanged,
  lowClearancePoints,
  profileItem,
  retargetProfile,
  routeMeta,
  routeMetaKey,
} from '../../common/util/elevationProfile';

const MAX_LOW_LISTED = 5; // the tightest ones; the rest are a count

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
        r={8}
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
    // ground the server does not know is null: it must not pull the scale down to 0 m
    const terrainElevations = chartData
      .filter((p) => p.terrain_elevation !== null)
      .map((p) => Number(p.terrain_elevation));
    const uavHeights = chartData.map((p) => (p.uavheight ? Number(p.uavheight) : 0));

    const min = terrainElevations.length > 0 ? Math.min(...terrainElevations) : 0;
    const max = uavHeights.length > 0 ? Math.max(...uavHeights) : 0;
    const span = max - min || 10;

    return { minValue: min, maxValue: max, range: span };
  }, [chartData]);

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
      <Box sx={{ display: 'flex', margin: '10px', alignItems: 'center' }}>
        <span style={{ marginInline: '20px' }}>Elevation Profile</span>
        <FormControl size="small">
          <InputLabel id="elevation-route-select-label">Route</InputLabel>
          <Select
            labelId="elevation-route-select-label"
            id="elevation-route-select"
            value={selectRT}
            label="Route"
            onChange={(e) => setSelectRT(e.target.value)}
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
        {warning && (
          <Box component="span" sx={{ ml: 2, color: 'warning.main', fontSize: 13 }}>
            {`Terreno incompleto: ${warning}`}
          </Box>
        )}
      </Box>
      {lowPoints.length > 0 && (
        <Box sx={{ mx: '30px', mb: 1, color: 'error.main', fontSize: 13 }}>
          <div>{`${lowPoints.length} puntos bajo el margen mínimo sobre el terreno (el más ajustado primero):`}</div>
          {lowPoints.slice(0, MAX_LOW_LISTED).map((point) => (
            <div key={`${point.route}-${point.where}-${point.length}`}>{`· ${point.text}`}</div>
          ))}
          {lowPoints.length > MAX_LOW_LISTED && (
            <div>{`· y ${lowPoints.length - MAX_LOW_LISTED} más`}</div>
          )}
        </Box>
      )}

      {active && (
        <div className={classes.chart}>
          <ResponsiveContainer>
            <ComposedChart data={chartData} margin={{ top: 10, right: 40, left: 0, bottom: 10 }}>
              <XAxis dataKey="length" type="number" domain={['dataMin', 'dataMax']} />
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
