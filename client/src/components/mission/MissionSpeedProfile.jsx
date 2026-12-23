import { Fragment, memo, useMemo, useState } from 'react';
import { useSelector } from 'react-redux';
import {
  CartesianGrid,
  ComposedChart,
  Line,
  ReferenceArea,
  ReferenceLine,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts';
import {
  Box,
  Button,
  Chip,
  FormControl,
  InputLabel,
  MenuItem,
  Popover,
  Select,
  Tooltip as MuiTooltip,
  Typography,
  useTheme,
} from '@mui/material';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';
import { makeStyles } from 'tss-react/mui';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { buildSpeedProfile } from '../../common/util/speedProfile';
import { inRange, zoomRange } from '../../common/util/elevationProfile';
import { formatTime } from './MissionStats';

const MAX_ALERT_POPOVER = 30;

const formatAxisDistance = (meters) => {
  if (!Number.isFinite(meters)) return '';
  if (Math.abs(meters) >= 1000) {
    const km = meters / 1000;
    return `${Number.isInteger(km) ? km : km.toFixed(1)} km`;
  }
  return `${Math.round(meters)} m`;
};

const distanceAt = (event) => {
  if (event?.activeLabel === undefined || event.activeLabel === null) return null;
  const distance = Number(event.activeLabel);
  return Number.isFinite(distance) ? distance : null;
};

const invalidDot =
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
  content: {
    height: '100%',
    flexGrow: 1,
    alignItems: 'stretch',
    display: 'flex',
    flexDirection: 'column',
    overflowY: 'auto',
  },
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
    flexWrap: 'wrap',
    color: theme.palette.text.primary,
  },
}));

const SpeedTooltip = ({ active, payload, label, routeByRt }) => {
  const { classes } = useStyles();
  const theme = useTheme();
  if (!active || !payload?.length) return null;

  const seen = new Set();
  const items = [];
  payload.forEach((entry) => {
    const rt = entry.payload?.rt;
    if (seen.has(rt)) return;
    seen.add(rt);
    const meta = routeByRt[rt];
    items.push({
      ...entry.payload,
      color: meta?.color ?? entry.color,
      routeName: meta?.name ?? `Route ${rt + 1}`,
    });
  });

  return (
    <div className={classes.tooltipContainer}>
      <div className={classes.tooltipLabel}>{formatAxisDistance(Number(label))}</div>
      {items.map((item) => (
        <div key={`speed-tip-${item.rt}`} className={classes.tooltipRoute}>
          <div style={{ color: item.color, fontWeight: 600 }}>
            {item.routeName}
            {item.wp !== undefined ? ` · WP ${item.wp}` : ''}
          </div>
          <div className={classes.tooltipMetrics}>
            <span
              style={{
                fontWeight: 600,
                color: item.invalidReason ? theme.palette.error.main : undefined,
              }}
            >
              {`${item.speed} m/s`}
              {item.isOverride ? ' (WP)' : ' (cruise)'}
            </span>
            {item.legDist > 0 && <span>{`Leg: ${item.legDist} m`}</span>}
            {item.legTime > 0 && <span>{`~${formatTime(item.legTime)}`}</span>}
          </div>
          {item.invalidReason && (
            <div style={{ color: theme.palette.error.main, fontWeight: 600 }}>
              {`⚠ ${item.invalidReason}`}
            </div>
          )}
        </div>
      ))}
    </div>
  );
};

// Doesn't read `positions` — memoized so 500ms position ticks don't re-render the chart.
const MissionSpeedProfile = memo(({ active = true }) => {
  const { classes } = useStyles();
  const theme = useTheme();
  const [selectRT, setSelectRT] = useState(-1);
  const [zoom, setZoom] = useState(null);
  const [drag, setDrag] = useState(null);
  const [alertsAnchorEl, setAlertsAnchorEl] = useState(null);

  const missionRoutes = useSelector((state) => state.mission.route);
  const routeSpeedMeta = useSelector((state) => state.mission.routeSpeedMeta);

  const profile = useMemo(
    () => buildSpeedProfile(missionRoutes, routeSpeedMeta),
    [missionRoutes, routeSpeedMeta],
  );

  const coloredRoutes = useMemo(
    () =>
      profile.routes.map((r, idx) => ({
        ...r,
        color: routeColor(routeColorKey(missionRoutes[idx], idx)),
      })),
    [profile.routes, missionRoutes],
  );

  const routeByRt = useMemo(
    () =>
      Object.fromEntries(
        coloredRoutes.map((r) => [r.routeIndex, { name: r.name, color: r.color }]),
      ),
    [coloredRoutes],
  );

  const effectiveSelectRT = selectRT >= coloredRoutes.length ? -1 : selectRT;

  const selectedItems = useMemo(
    () =>
      effectiveSelectRT === -1
        ? coloredRoutes
        : coloredRoutes[effectiveSelectRT]
          ? [coloredRoutes[effectiveSelectRT]]
          : [],
    [effectiveSelectRT, coloredRoutes],
  );

  const chartData = useMemo(() => selectedItems.flatMap((item) => item.data), [selectedItems]);

  const yMax = useMemo(() => {
    const visible = inRange(chartData, zoom);
    const speeds = visible.map((p) => p.speed).filter(Number.isFinite);
    const singleRoute = selectedItems.length === 1 ? selectedItems[0] : null;
    const candidates = [...speeds];
    if (singleRoute?.maxVel != null) candidates.push(singleRoute.maxVel);
    if (singleRoute?.idleVel != null) candidates.push(singleRoute.idleVel);
    const peak = candidates.length > 0 ? Math.max(...candidates) : 10;
    return Math.ceil((peak + Math.max(1, peak * 0.15)) * 2) / 2;
  }, [chartData, zoom, selectedItems]);

  const singleRoute = selectedItems.length === 1 ? selectedItems[0] : null;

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
          <InputLabel id="speed-route-select-label">Route</InputLabel>
          <Select
            labelId="speed-route-select-label"
            id="speed-route-select"
            value={effectiveSelectRT}
            label="Route"
            onChange={(e) => {
              setSelectRT(e.target.value);
              setZoom(null);
            }}
          >
            <MenuItem value={-1}>All routes</MenuItem>
            {coloredRoutes.map((item) => (
              <MenuItem key={`speed-route-${item.routeIndex}`} value={item.routeIndex}>
                {item.name}
              </MenuItem>
            ))}
          </Select>
        </FormControl>

        {singleRoute && (
          <Chip
            size="small"
            variant="outlined"
            label={
              singleRoute.maxVel != null
                ? `Cruise: ${singleRoute.idleVel} m/s · Max: ${singleRoute.maxVel} m/s`
                : `Cruise: ${singleRoute.idleVel} m/s`
            }
            sx={{ flexShrink: 0, fontSize: '0.75rem' }}
          />
        )}

        {singleRoute && !singleRoute.supportsWpSpeed && (
          <Chip
            size="small"
            variant="outlined"
            color="default"
            label="Uniform speed only"
            sx={{ flexShrink: 0, fontSize: '0.75rem' }}
          />
        )}

        {profile.invalidPoints.length > 0 && (
          <>
            <MuiTooltip title="Click to view invalid speed details">
              <Chip
                size="small"
                color="error"
                icon={<WarningAmberIcon />}
                label={`${profile.invalidPoints.length} invalid speed`}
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
                  {`${profile.invalidPoints.length} speed violation(s)`}
                </Typography>
                {profile.invalidPoints.slice(0, MAX_ALERT_POPOVER).map((point, i) => (
                  <Typography
                    key={`${point.route}-${point.wp}-${i}`}
                    variant="caption"
                    sx={{ display: 'block', lineHeight: 1.5 }}
                  >
                    {`· ${point.text}`}
                  </Typography>
                ))}
              </Box>
            </Popover>
          </>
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
              Drag over chart to zoom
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
                domain={[0, yMax]}
                allowDataOverflow
                tickFormatter={(value) => `${value} m/s`}
                tick={{ fontSize: 12 }}
              />
              <CartesianGrid strokeDasharray="3 3" />
              {singleRoute && (
                <ReferenceLine
                  y={singleRoute.idleVel}
                  stroke={theme.palette.text.secondary}
                  strokeDasharray="4 4"
                  strokeOpacity={0.65}
                  label={{
                    value: `idle ${singleRoute.idleVel}`,
                    position: 'insideTopRight',
                    fontSize: 10,
                    fill: theme.palette.text.secondary,
                  }}
                />
              )}
              {singleRoute?.maxVel != null && (
                <ReferenceLine
                  y={singleRoute.maxVel}
                  stroke={theme.palette.error.main}
                  strokeDasharray="6 3"
                  strokeOpacity={0.75}
                  label={{
                    value: `max ${singleRoute.maxVel}`,
                    position: 'insideTopRight',
                    fontSize: 10,
                    fill: theme.palette.error.main,
                  }}
                />
              )}
              <Tooltip content={<SpeedTooltip routeByRt={routeByRt} />} />
              {selectedItems.map((item) => (
                <Fragment key={`speed-series-${item.routeIndex}`}>
                  {/* stepBefore: wp[i].speed governs the leg arriving at wp[i] (wp[i-1] → wp[i]) */}
                  <Line
                    type="stepBefore"
                    dataKey="speed"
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
                    isAnimationActive={false}
                  />
                  <Line
                    dataKey="invalid"
                    data={item.data}
                    name={`${item.name}-invalid`}
                    legendType="none"
                    stroke="transparent"
                    dot={invalidDot(theme)}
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
              {selectedItems.map((item) => (
                <Box
                  key={`speed-legend-${item.routeIndex}`}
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
          {chartData.length === 0 && <div className={classes.chartOverlay}>No speed data</div>}
        </div>
      )}
    </div>
  );
});

export default MissionSpeedProfile;
