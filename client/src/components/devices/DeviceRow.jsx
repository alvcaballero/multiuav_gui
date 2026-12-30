import React, { useMemo } from 'react';
import { useDispatch, useSelector, shallowEqual } from 'react-redux';
import { Avatar, Badge, ListItemButton, Tooltip, Typography } from '@mui/material';
import BatteryFullIcon from '@mui/icons-material/BatteryFull';
import BatteryChargingFullIcon from '@mui/icons-material/BatteryChargingFull';
import Battery80Icon from '@mui/icons-material/Battery80';
import BatteryCharging80Icon from '@mui/icons-material/BatteryCharging80';
import Battery60Icon from '@mui/icons-material/Battery60';
import BatteryCharging60Icon from '@mui/icons-material/BatteryCharging60';
import Battery30Icon from '@mui/icons-material/Battery30';
import BatteryCharging30Icon from '@mui/icons-material/BatteryCharging30';
import Battery20Icon from '@mui/icons-material/Battery20';
import BatteryCharging20Icon from '@mui/icons-material/BatteryCharging20';
import ErrorIcon from '@mui/icons-material/Error';
import GpsOffIcon from '@mui/icons-material/GpsOff';
import HeightIcon from '@mui/icons-material/Height';
import HomeIcon from '@mui/icons-material/Home';
import ReportProblemIcon from '@mui/icons-material/ReportProblem';
import SensorsOffIcon from '@mui/icons-material/SensorsOff';
import SignalWifiBadIcon from '@mui/icons-material/SignalWifiBad';
import SpeedIcon from '@mui/icons-material/Speed';
import WifiOffIcon from '@mui/icons-material/WifiOff';
import dayjs from 'dayjs';
import relativeTime from 'dayjs/plugin/relativeTime';
import { devicesActions } from '../../store';
import { formatBoolean, formatPercentage, getStatusColor } from '../../common/util/formatter';
import { reconcileDeviceState } from '../../common/util/deviceState';
import { effectiveTaskStyle } from '../../common/util/styles/missionStatus';
import FlightStateMarks from './FlightStateMarks';
import { selectDeviceMission } from '../../pages/device/useDeviceCapabilities';
import {
  ALTITUDE_REFERENCE,
  formatDistance,
  heightOf,
  homeVector,
} from '../../common/util/homeGeometry';
import {
  batteryIconStep,
  batteryVisualSeverity,
  deviceHealthStatus,
  deviceWarningBadges,
} from '../../common/util/deviceHealth';
import { deviceIconKey, mapIcons } from '../../map/core/preloadImages';
import EngineIcon from '../../resources/images/data/engine.svg';
import { makeStyles } from 'tss-react/mui';

dayjs.extend(relativeTime);

const useStyles = makeStyles()((theme) => ({
  rowButton: {
    height: '100%',
    minHeight: 58,
    padding: theme.spacing(0.875, 1.25),
    alignItems: 'flex-start',
    gap: theme.spacing(1.25),
  },
  icon: {
    width: 24,
    height: 24,
    objectFit: 'contain',
    filter: 'brightness(0) invert(1)',
  },
  healthBadge: {
    marginTop: 4,
    '& .MuiBadge-badge': {
      width: 14,
      height: 14,
      borderRadius: '50%',
      border: `2px solid ${theme.palette.background.paper}`,
    },
  },
  content: {
    flex: 1,
    minWidth: 0,
    display: 'flex',
    flexDirection: 'column',
    gap: 2,
  },
  line: {
    display: 'flex',
    alignItems: 'center',
    gap: 4,
    minWidth: 0,
  },
  headerIcons: {
    display: 'flex',
    alignItems: 'center',
    gap: 4,
    marginLeft: 'auto',
    flexShrink: 0,
  },
  rtkTag: {
    fontSize: '0.625rem',
    fontWeight: 700,
    lineHeight: 1,
    padding: '1px 3px',
    borderRadius: 3,
    border: '1px solid currentColor',
  },
  telemetryLine: {
    gap: theme.spacing(1.25),
    fontVariantNumeric: 'tabular-nums',
  },
  metric: {
    display: 'inline-flex',
    alignItems: 'baseline',
    gap: 2,
    whiteSpace: 'nowrap',
  },
  metricUnit: {
    fontSize: '0.64rem',
    color: theme.palette.text.secondary,
  },
}));

const normalizeZero = (value) => (Math.abs(value) < 0.05 ? 0 : value);

// What the height is measured from decides what it is called: over home or over the takeoff point is
// height above ground (what the pilot reads), over the sea says AMSL so a bare number is never misread.
const ALTITUDE_META = {
  [ALTITUDE_REFERENCE.HOME]: { suffix: 'm', title: 'Height over home' },
  [ALTITUDE_REFERENCE.LOCAL]: { suffix: 'm', title: 'Height over the takeoff point' },
  [ALTITUDE_REFERENCE.AMSL]: { suffix: 'm AMSL', title: 'Altitude above sea level (no home set)' },
};

const RTK_SLOT = 'position_rtk';
const rtkTitle = (inUse, rtk) => {
  if (inUse) return 'RTK: in use';
  if (rtk?.fix === 'nofix') return 'RTK: no fix, using GNSS';
  return 'RTK: not in use, using GNSS';
};

const BADGE_ICON_BY_ID = {
  failsafe: ReportProblemIcon,
  alarm: ErrorIcon,
  link_lost: WifiOffIcon,
  radio: SignalWifiBadIcon,
  gps: GpsOffIcon,
  telemetry: SensorsOffIcon,
};

const BATTERY_ICONS = {
  full: { normal: BatteryFullIcon, charging: BatteryChargingFullIcon },
  80: { normal: Battery80Icon, charging: BatteryCharging80Icon },
  60: { normal: Battery60Icon, charging: BatteryCharging60Icon },
  30: { normal: Battery30Icon, charging: BatteryCharging30Icon },
  20: { normal: Battery20Icon, charging: BatteryCharging20Icon },
};

const PositionIgnition = React.memo(({ ignition }) => (
  <Tooltip title={`Ignition: ${formatBoolean(ignition)}`}>
    <Typography
      component="span"
      color={ignition ? 'success' : 'neutral'}
      sx={{ display: 'inline-flex' }}
    >
      <EngineIcon width={15} height={15} />
    </Typography>
  </Tooltip>
));

const PositionRtk = React.memo(({ inUse, rtk, classes }) => (
  <Tooltip title={rtkTitle(inUse, rtk)}>
    <Typography component="span" color={inUse ? 'success' : 'neutral'} className={classes.rtkTag}>
      RTK
    </Typography>
  </Tooltip>
));

const PositionBattery = React.memo(({ batteryLevel, charge }) => {
  const step = batteryIconStep(batteryLevel) ?? '20';
  const severity = batteryVisualSeverity(batteryLevel) ?? 'error';
  const Icon = charge ? BATTERY_ICONS[step].charging : BATTERY_ICONS[step].normal;

  return (
    <Tooltip title={`Battery: ${formatPercentage(batteryLevel)}`}>
      <Icon color={severity} sx={{ fontSize: 19 }} />
    </Tooltip>
  );
});

const WarningBadge = React.memo(({ badge }) => {
  const Icon = BADGE_ICON_BY_ID[badge.id];
  if (!Icon) return null;
  return (
    <Tooltip title={badge.title}>
      <Icon color={badge.severity} sx={{ fontSize: 16 }} />
    </Tooltip>
  );
});

const TelemetryStrip = React.memo(({ speed, height, toHome, stale, classes, cx }) => {
  const prefix = stale ? 'Last known · ' : '';
  const hasSpeed = speed != null && Number.isFinite(Number(speed));
  const distParts = toHome
    ? toHome.distance < 1000
      ? { value: String(Math.round(toHome.distance)), unit: 'm' }
      : { value: (toHome.distance / 1000).toFixed(1), unit: 'km' }
    : null;

  if (!hasSpeed && !height && !distParts) return null;

  const iconSx = { fontSize: 13, color: 'text.secondary', alignSelf: 'center', mr: 0.25 };

  return (
    <div className={cx(classes.line, classes.telemetryLine)}>
      {hasSpeed && (
        <Tooltip title={`${prefix}Ground speed: ${normalizeZero(Number(speed)).toFixed(1)} m/s`}>
          <Typography
            component="span"
            variant="caption"
            className={classes.metric}
            sx={{ lineHeight: 1.2 }}
          >
            <SpeedIcon sx={iconSx} />
            {normalizeZero(Number(speed)).toFixed(1)}
            <span className={classes.metricUnit}>m/s</span>
          </Typography>
        </Tooltip>
      )}
      {height && (
        <Tooltip
          title={`${prefix}${ALTITUDE_META[height.reference].title}: ${normalizeZero(height.value).toFixed(1)} m`}
        >
          <Typography
            component="span"
            variant="caption"
            className={classes.metric}
            sx={{ lineHeight: 1.2 }}
          >
            <HeightIcon sx={iconSx} />
            {normalizeZero(height.value).toFixed(1)}
            <span className={classes.metricUnit}>{ALTITUDE_META[height.reference].suffix}</span>
          </Typography>
        </Tooltip>
      )}
      {distParts && (
        <Tooltip
          title={`${prefix}Distance to home: ${formatDistance(toHome.distance)}, bearing ${Math.round(toHome.bearing)}°`}
        >
          <Typography
            component="span"
            variant="caption"
            className={classes.metric}
            sx={{ lineHeight: 1.2 }}
          >
            <HomeIcon sx={iconSx} />
            {distParts.value}
            <span className={classes.metricUnit}>{distParts.unit}</span>
          </Typography>
        </Tooltip>
      )}
    </div>
  );
});

// The GCS task of the device (status and waypoints), or the mission the vehicle runs on its own.
const MissionChip = ({ summary }) => {
  if (!summary) return null;
  if (summary.source !== 'gcs') {
    return (
      <Typography
        component="span"
        variant="caption"
        color="warning"
        sx={{ fontWeight: 600, flexShrink: 0, lineHeight: 1.25 }}
      >
        {`Onboard · ${summary.vehicleExecLabel}`}
      </Typography>
    );
  }
  const { task, paused, linkLost } = summary;
  const chipStyle = effectiveTaskStyle(task, { paused, linkLost });
  // A task still to take off (`init`) has flown nothing: its "0/2" would only widen the chip.
  const wpText =
    task.totalWp > 0 && task.status !== 'init'
      ? ` ${Math.min(task.currentWp ?? 0, task.totalWp)}/${task.totalWp}`
      : '';
  return (
    <Typography
      component="span"
      sx={{
        px: 0.55,
        py: 0.05,
        borderRadius: 0.75,
        fontSize: '0.625rem',
        fontWeight: 600,
        flexShrink: 0,
        ...chipStyle.sx,
      }}
    >
      {`${chipStyle.label}${wpText}`}
    </Typography>
  );
};

const DeviceRow = ({ devices, index, style }) => {
  const { classes, cx } = useStyles();
  const dispatch = useDispatch();

  const item = devices[index];
  const isSelected = useSelector((state) => state.devices.selectedId === item.id);
  const position = useSelector((state) => state.session.positions[item.id]);
  const missionSelector = useMemo(() => selectDeviceMission(item.id), [item.id]);
  const missionInfo = useSelector(missionSelector, shallowEqual);

  const height = useMemo(() => heightOf(position), [position]);
  const toHome = useMemo(() => homeVector(position, position?.attributes?.home), [position]);
  const health = useMemo(() => deviceHealthStatus(item, position), [item, position]);
  const reconciled = useMemo(
    () => reconcileDeviceState(item, position, missionInfo),
    [item, position, missionInfo],
  );
  const warningBadges = useMemo(
    () => deviceWarningBadges(item, position, reconciled),
    [item, position, reconciled],
  );

  const showTelemetry = reconciled.online || reconciled.linkLostInMission;

  const statusRow = useMemo(() => {
    const lastSeen = reconciled.lastUpdate ? dayjs(reconciled.lastUpdate).fromNow() : 'offline';

    // The dot on the avatar already says "online": the word is written only when there is nothing else to show.
    const presenceLabel = reconciled.failsafe
      ? reconciled.primaryStatus.text
      : reconciled.online
        ? reconciled.compactSummary
          ? null
          : 'online'
        : reconciled.linkLostInMission
          ? `Signal lost · ${lastSeen}`
          : lastSeen;

    const presenceColor = reconciled.failsafe
      ? 'error'
      : reconciled.linkLostInMission
        ? 'warning'
        : getStatusColor(item.status);

    const summary = reconciled.online
      ? reconciled.compactSummary
      : reconciled.lastKnownSummary
        ? `Last: ${reconciled.lastKnownSummary}`
        : null;

    return (
      <div className={classes.line}>
        {presenceLabel && (
          <Typography
            component="span"
            variant="caption"
            color={presenceColor}
            sx={{ flexShrink: 0, lineHeight: 1.25 }}
          >
            {presenceLabel}
          </Typography>
        )}
        {summary && (
          <Tooltip title={summary}>
            <Typography
              component="span"
              variant="caption"
              color="textSecondary"
              noWrap
              sx={{ lineHeight: 1.25 }}
            >
              {presenceLabel ? `· ${summary}` : summary}
            </Typography>
          </Tooltip>
        )}
      </div>
    );
  }, [reconciled, classes, item.status]);

  return (
    <div style={style}>
      <ListItemButton
        key={item.id}
        className={classes.rowButton}
        selected={isSelected}
        onClick={() => dispatch(devicesActions.selectId(item.id))}
        disabled={item.disabled}
      >
        <Tooltip title={health.reasons.length > 0 ? health.reasons.join(' · ') : 'Status OK'}>
          <Badge
            variant="dot"
            overlap="circular"
            anchorOrigin={{ vertical: 'bottom', horizontal: 'right' }}
            color={health.level}
            className={classes.healthBadge}
          >
            <Avatar>
              <img className={classes.icon} src={mapIcons[deviceIconKey(item)]} alt="" />
            </Avatar>
          </Badge>
        </Tooltip>

        <div className={classes.content}>
          {/* Line 1: Name + mission (mode mark, chip) + alert/status icons + battery */}
          <div className={classes.line}>
            <Tooltip title={item.name}>
              <Typography component="span" variant="body1" noWrap sx={{ lineHeight: 1.25 }}>
                {item.name}
              </Typography>
            </Tooltip>
            <FlightStateMarks
              executingGcsMission={reconciled.executingGcsMission}
              vtolMark={reconciled.vtolMark}
            />
            <MissionChip summary={reconciled.missionSummary} />
            <div className={classes.headerIcons}>
              {warningBadges.map((badge) => (
                <WarningBadge key={badge.id} badge={badge} />
              ))}
              {reconciled.online && item.capabilities?.includes('rtk') && (
                <PositionRtk
                  inUse={position?.attributes?.positionSource === RTK_SLOT}
                  rtk={position?.attributes?.[RTK_SLOT]}
                  classes={classes}
                />
              )}
              {reconciled.online && position?.attributes?.ignition !== undefined && (
                <PositionIgnition ignition={position.attributes.ignition} />
              )}
              {position?.attributes?.batteryLevel != null && (
                <PositionBattery
                  batteryLevel={position.attributes.batteryLevel}
                  charge={position.attributes.charge}
                />
              )}
            </div>
          </div>

          {/* Line 2: Presence + mission chip + vehicle summary */}
          {statusRow}

          {/* Line 3: Compact telemetry (live when online, last known during BVLOS link loss) */}
          {showTelemetry && position && (
            <TelemetryStrip
              speed={position.speed}
              height={height}
              toHome={toHome}
              stale={reconciled.linkLostInMission}
              classes={classes}
              cx={cx}
            />
          )}
        </div>
      </ListItemButton>
    </div>
  );
};

export default DeviceRow;
