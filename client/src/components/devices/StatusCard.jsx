import React, { useState, useCallback, useMemo } from 'react';
import { useDispatch, useSelector, shallowEqual } from 'react-redux';
import { useNavigate } from 'react-router-dom';
import {
  Box,
  Card,
  CardContent,
  Typography,
  CardActions,
  IconButton,
  Link,
  Menu,
  MenuItem,
  Button,
  Chip,
  Tooltip,
} from '@mui/material';
import { alpha } from '@mui/material/styles';
import { makeStyles } from 'tss-react/mui';
import CloseIcon from '@mui/icons-material/Close';
import ReplayIcon from '@mui/icons-material/Replay';
import PublishIcon from '@mui/icons-material/Publish';
import OpenInNewIcon from '@mui/icons-material/OpenInNew';
import DeleteIcon from '@mui/icons-material/Delete';
import MoreVertIcon from '@mui/icons-material/MoreVert';
import PendingIcon from '@mui/icons-material/Pending';
import GpsFixedIcon from '@mui/icons-material/GpsFixed';
import GpsNotFixedIcon from '@mui/icons-material/GpsNotFixed';
import SensorsOffIcon from '@mui/icons-material/SensorsOff';
import WifiIcon from '@mui/icons-material/Wifi';
import NetworkPingIcon from '@mui/icons-material/NetworkPing';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';
import dayjs from 'dayjs';
import relativeTime from 'dayjs/plugin/relativeTime';

import PositionValue from '../../common/components/PositionValue';
import RemoveDialog from '../../common/components/RemoveDialog';

import { devicesActions } from '../../store';
import CommandCard from '../commands/CommandCard';
import { CommandType } from '../../common/util/commandTypes';
import { getStatusColor } from '../../common/util/formatter';
import { flightHoldReason } from '../../common/util/vehicleState';
import { batteryVisualSeverity } from '../../common/util/deviceHealth';
import { freshReading, reconcileDeviceState } from '../../common/util/deviceState';
import { effectiveTaskStyle, TASK_ANOMALY_LABEL } from '../../common/util/styles/missionStatus';
import { selectDeviceMission } from '../../pages/device/useDeviceCapabilities';
import FlightStateMarks from './FlightStateMarks';

dayjs.extend(relativeTime);

const ATTRIBUTE_LABELS = {
  speed: 'Speed',
  course: 'Course',
  batteryLevel: 'Battery',
  gimbal: 'Gimbal',
  localposition: 'Local pos.',
};

const QUICK_STAT_KEYS = ['speed', 'course', 'batteryLevel'];

const useStyles = makeStyles()((theme, { desktopPadding }) => ({
  card: {
    pointerEvents: 'auto',
    width: 332,
    maxWidth: 'calc(100vw - 24px)',
    borderRadius: 12,
    border: `1px solid ${theme.palette.divider}`,
    boxShadow: '0 8px 24px rgba(15, 23, 42, 0.14), 0 2px 6px rgba(15, 23, 42, 0.08)',
    overflow: 'hidden',
  },
  header: {
    display: 'flex',
    justifyContent: 'space-between',
    alignItems: 'center',
    gap: theme.spacing(1),
    padding: theme.spacing(1, 1, 1, 1.75),
    backgroundColor: theme.palette.background.default,
    borderBottom: `1px solid ${theme.palette.divider}`,
  },
  headerTitleGroup: {
    display: 'flex',
    alignItems: 'center',
    gap: theme.spacing(1),
    minWidth: 0,
  },
  statusDot: {
    width: 8,
    height: 8,
    borderRadius: '50%',
    flexShrink: 0,
  },
  headerText: {
    minWidth: 0,
  },
  deviceName: {
    fontWeight: 600,
    lineHeight: 1.25,
  },
  vehicleSubtitle: {
    display: 'block',
    fontSize: '0.7rem',
    lineHeight: 1.2,
    color: theme.palette.text.secondary,
  },
  headerActions: {
    display: 'flex',
    alignItems: 'center',
    gap: theme.spacing(0.25),
    flexShrink: 0,
  },
  followActive: {
    color: theme.palette.primary.main,
    backgroundColor: alpha(theme.palette.primary.main, 0.1),
    '&:hover': {
      backgroundColor: alpha(theme.palette.primary.main, 0.18),
    },
  },
  chipsRow: {
    display: 'flex',
    flexWrap: 'wrap',
    gap: theme.spacing(0.75),
    padding: theme.spacing(1.25, 1.75, 0),
  },
  chip: {
    height: 24,
    fontSize: '0.72rem',
    maxWidth: '100%',
    '& .MuiChip-icon': {
      fontSize: 15,
    },
  },
  content: {
    padding: theme.spacing(1.25, 1.75),
    '&:last-child': {
      paddingBottom: theme.spacing(1.25),
    },
  },
  statsGrid: {
    display: 'grid',
    gap: theme.spacing(1),
    marginBottom: theme.spacing(1.25),
  },
  statTile: {
    backgroundColor: theme.palette.background.default,
    border: `1px solid ${theme.palette.divider}`,
    borderRadius: 8,
    padding: theme.spacing(0.75, 1),
    minWidth: 0,
  },
  statLabel: {
    display: 'block',
    fontSize: '0.65rem',
    fontWeight: 600,
    letterSpacing: '0.04em',
    textTransform: 'uppercase',
    color: theme.palette.text.secondary,
    lineHeight: 1.2,
    marginBottom: 2,
  },
  statValue: {
    fontSize: '0.85rem',
    fontWeight: 600,
    fontVariantNumeric: 'tabular-nums',
    lineHeight: 1.3,
    whiteSpace: 'nowrap',
    overflow: 'hidden',
    textOverflow: 'ellipsis',
  },
  rowsList: {
    display: 'flex',
    flexDirection: 'column',
  },
  row: {
    display: 'flex',
    justifyContent: 'space-between',
    alignItems: 'baseline',
    gap: theme.spacing(1.5),
    padding: theme.spacing(0.6, 0),
    borderBottom: `1px solid ${alpha(theme.palette.divider, 0.6)}`,
    '&:last-child': {
      borderBottom: 'none',
      paddingBottom: 0,
    },
    '&:first-of-type': {
      paddingTop: 0,
    },
  },
  rowLabel: {
    fontSize: '0.78rem',
    color: theme.palette.text.secondary,
    whiteSpace: 'nowrap',
    flexShrink: 0,
  },
  rowValue: {
    fontSize: '0.78rem',
    fontWeight: 500,
    fontFamily: 'ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace',
    fontVariantNumeric: 'tabular-nums',
    color: theme.palette.text.primary,
    textAlign: 'right',
    wordBreak: 'break-word',
  },
  positionLink: {
    fontSize: '0.76rem',
    fontWeight: 500,
    fontFamily: 'ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace',
    fontVariantNumeric: 'tabular-nums',
    whiteSpace: 'nowrap',
  },
  alarmRow: {
    marginTop: theme.spacing(1),
    padding: theme.spacing(1),
    borderRadius: 8,
    backgroundColor: alpha(theme.palette.error.main, 0.08),
    border: `1px solid ${alpha(theme.palette.error.main, 0.25)}`,
    display: 'flex',
    flexDirection: 'column',
    gap: theme.spacing(0.75),
  },
  alarmActions: {
    display: 'flex',
    gap: theme.spacing(1),
  },
  actions: {
    justifyContent: 'space-between',
    padding: theme.spacing(0.5, 1),
    borderTop: `1px solid ${theme.palette.divider}`,
    backgroundColor: theme.palette.background.default,
  },
  root: {
    pointerEvents: 'none',
    position: 'fixed',
    zIndex: 5,
    left: '50%',
    [theme.breakpoints.up('md')]: {
      left: `calc(50% + ${desktopPadding} / 2)`,
      bottom: theme.spacing(3),
    },
    [theme.breakpoints.down('md')]: {
      left: '50%',
      bottom: `calc(${theme.spacing(3)} + ${theme.dimensions.bottomBarHeight}px)`,
    },
    transform: 'translateX(-50%)',
  },
}));

const StatusRow = ({ name, content, classes }) => (
  <div className={classes.row}>
    <Typography component="span" className={classes.rowLabel}>
      {name}
    </Typography>
    <Typography component="span" className={classes.rowValue}>
      {content}
    </Typography>
  </div>
);

const batteryColor = (level) => {
  const severity = batteryVisualSeverity(level);
  return severity ? `${severity}.main` : 'text.primary';
};

// Every action says what it is. The span lets a disabled button keep its tooltip.
const LabeledAction = ({ title, children }) => (
  <Tooltip title={title}>
    <span>{children}</span>
  </Tooltip>
);

const MemoCardActions = React.memo(
  ({
    classes,
    onOpenMenu,
    onSyncFiles,
    onOpenCommand,
    onEdit,
    onOpenMore,
    disableActions,
    nullposition,
  }) => (
    <CardActions disableSpacing className={classes.actions}>
      <LabeledAction title="Open in maps">
        <IconButton size="small" color="secondary" onClick={onOpenMenu} disabled={nullposition}>
          <PendingIcon fontSize="small" />
        </IconButton>
      </LabeledAction>
      <LabeledAction title="Sync files">
        <IconButton size="small" onClick={onSyncFiles}>
          <ReplayIcon fontSize="small" />
        </IconButton>
      </LabeledAction>
      <LabeledAction title="Send command">
        <IconButton size="small" onClick={onOpenCommand} disabled={disableActions}>
          <PublishIcon fontSize="small" />
        </IconButton>
      </LabeledAction>
      <LabeledAction title="Device page">
        <IconButton size="small" onClick={onEdit}>
          <OpenInNewIcon fontSize="small" />
        </IconButton>
      </LabeledAction>
      <LabeledAction title="More">
        <IconButton size="small" onClick={onOpenMore}>
          <MoreVertIcon fontSize="small" />
        </IconButton>
      </LabeledAction>
    </CardActions>
  ),
);

const MemoCardHeader = React.memo(
  ({
    classes,
    deviceName,
    statusColor,
    vehicleSubtitle,
    executingGcsMission,
    vtolMark,
    onClose,
    changeMapFollow,
    mapFollow,
  }) => {
    return (
      <div className={classes.header}>
        <div className={classes.headerTitleGroup}>
          <Box className={classes.statusDot} sx={{ bgcolor: `${statusColor}.main` }} />
          <div className={classes.headerText}>
            <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5, minWidth: 0 }}>
              <Typography variant="subtitle2" noWrap className={classes.deviceName}>
                {deviceName}
              </Typography>
              <FlightStateMarks executingGcsMission={executingGcsMission} vtolMark={vtolMark} />
            </Box>
            {vehicleSubtitle && (
              <Typography variant="caption" noWrap className={classes.vehicleSubtitle}>
                {vehicleSubtitle}
              </Typography>
            )}
          </div>
        </div>
        <div className={classes.headerActions}>
          <Tooltip title={mapFollow ? 'Following on map' : 'Follow on map'}>
            <IconButton
              size="small"
              onClick={changeMapFollow}
              className={mapFollow ? classes.followActive : undefined}
            >
              {mapFollow ? <GpsFixedIcon fontSize="small" /> : <GpsNotFixedIcon fontSize="small" />}
            </IconButton>
          </Tooltip>
          <Tooltip title="Close">
            <IconButton size="small" onClick={onClose} onTouchStart={onClose}>
              <CloseIcon fontSize="small" />
            </IconButton>
          </Tooltip>
        </div>
      </div>
    );
  },
);

// Slots of the category that stopped (`stale`) or never started (`missing`) arriving,
// as the server's telemetry watchdog reports them in `device.telemetry`.
const TELEMETRY_HEALTH_TEXT = { stale: 'stopped', missing: 'never arrived' };

const TelemetryChip = ({ telemetry, className }) => {
  const slots = Object.keys(telemetry ?? {});
  if (slots.length === 0) return null;
  return (
    <Tooltip
      title={slots
        .map((slot) => `${slot}: ${TELEMETRY_HEALTH_TEXT[telemetry[slot]] ?? telemetry[slot]}`)
        .join(' · ')}
    >
      <Chip
        icon={<SensorsOffIcon />}
        color="warning"
        size="small"
        variant="outlined"
        label={`No data: ${slots.join(', ')}`}
        className={className}
      />
    </Tooltip>
  );
};

// Radio link to the GCS's access point, as the server's radioLinkMonitor reports it in `device.link` (null when
// the device has no radio set: no chip). `level` is the server's LINK_LEVEL; colours by meaning (STATUS).
const LINK_STYLE = {
  good: { color: 'success', text: 'Good' },
  fair: { color: 'warning', text: 'Fair' },
  poor: { color: 'error', text: 'Poor' },
  lost: { color: 'error', text: 'Lost' },
  unknown: { color: 'default', text: 'Unknown' },
};

const dbm = (value) => (Number.isFinite(value) ? `${value} dBm` : '–');
const mbps = (value) => (Number.isFinite(value) ? `${value} Mbps` : '–');

const raw = (value) => (Number.isFinite(value) ? value : '–');

// Without an access point, the telemetry radio's own report (MAVLink RADIO_STATUS). Its units depend on the
// radio, so it gets no level nor colour: a "good" here would be invented.
const RadioStatusChip = ({ radio, className }) => {
  const tooltip = [
    `Telemetry radio, in its own units: noise ${raw(radio.noise)}`,
    `on board RSSI ${raw(radio.remoteRssi)} / noise ${raw(radio.remoteNoise)}`,
    `free tx buffer ${raw(radio.txBuffer)}%`,
    `rx errors ${raw(radio.rxErrors)}`,
  ].join(' · ');
  return (
    <Tooltip title={tooltip}>
      <Chip
        icon={<WifiIcon />}
        size="small"
        variant="outlined"
        label={`Radio RSSI ${raw(radio.rssi)}`}
        className={className}
      />
    </Tooltip>
  );
};

const LinkChip = ({ link, radio, className }) => {
  if (!link) return radio ? <RadioStatusChip radio={radio} className={className} /> : null;
  const style = LINK_STYLE[link.level] ?? LINK_STYLE.unknown;
  const measured = Number.isFinite(link.snr);
  const stale = link.level === 'lost' || link.level === 'unknown';
  const tooltip = !measured
    ? link.level === 'lost'
      ? "Not in the access point's station table"
      : 'The access point does not answer'
    : [
        `Signal ${dbm(link.signal)} · noise ${dbm(link.noise)}`,
        `Rate tx ${mbps(link.txRate)} / rx ${mbps(link.rxRate)}`,
        `Capacity tx ${mbps(link.txCapacity)} / rx ${mbps(link.rxCapacity)}`,
        stale ? `Last reading ${Math.round((link.ageMs ?? 0) / 1000)} s ago` : null,
      ]
        .filter(Boolean)
        .join(' · ');
  return (
    <Tooltip title={tooltip}>
      <Chip
        icon={<WifiIcon />}
        color={style.color}
        size="small"
        variant="outlined"
        label={
          measured && !stale ? `Radio ${style.text} · SNR ${link.snr} dB` : `Radio ${style.text}`
        }
        className={className}
      />
    </Tooltip>
  );
};

// Ping to the onboard computer, as the server's hostPingMonitor reports it in `device.latency` (null without a
// `companionIp`: no chip). Same levels and colours as the radio chip.
const LatencyChip = ({ latency, className }) => {
  if (!latency) return null;
  const style = LINK_STYLE[latency.level] ?? LINK_STYLE.unknown;
  const answered = Number.isFinite(latency.avgMs) && latency.level !== 'lost';
  const ms = (value) => (Number.isFinite(value) ? `${value} ms` : '–');
  const tooltip = answered
    ? `Last ${ms(latency.rttMs)} · avg ${ms(latency.avgMs)} · jitter ${ms(latency.jitterMs)} · loss ${latency.lossPct}% over the last ${latency.samples} pings`
    : 'The onboard computer does not answer ping';
  return (
    <Tooltip title={tooltip}>
      <Chip
        icon={<NetworkPingIcon />}
        color={style.color}
        size="small"
        variant="outlined"
        label={
          answered
            ? `Computer ${ms(latency.avgMs)} · ${latency.lossPct}% loss`
            : `Computer ${style.text}`
        }
        className={className}
      />
    </Tooltip>
  );
};

const serverCommand = async (deviceId, command, attributes) => {
  console.log('send command uavud: ' + deviceId + command);
  try {
    const response = await fetch('/api/commands/send', {
      method: 'POST',
      body: JSON.stringify({ deviceId, type: command, attributes }),
      headers: {
        'Content-Type': 'application/json',
      },
    });
    if (response.ok) {
      const myResponse = await response.json();
      console.log(myResponse);
    } else {
      console.log('Error1:' + response);
      throw Error(await response.text());
    }
  } catch (error) {
    console.log('Error2:' + error);
  }
};

const StatusCard = ({ deviceId, position, onClose, desktopPadding = 0, is3d = false }) => {
  const { classes } = useStyles({ desktopPadding });
  const navigate = useNavigate();
  const dispatch = useDispatch();

  const device = useSelector((state) => state.devices.items[deviceId]);
  const mapFollowstats = useSelector((state) => state.devices.follow);
  const missionSelector = useMemo(() => selectDeviceMission(deviceId), [deviceId]);
  const missionInfo = useSelector(missionSelector, shallowEqual);

  const positionItems =
    'speed,course,batteryLevel,gimbal,localposition,MIC_1,MIC_2,MIC_3,Metano,Alcohol,CO';

  const [anchorEl, setAnchorEl] = useState(null);
  const [moreAnchor, setMoreAnchor] = useState(null);
  const [removing, setRemoving] = useState(false);
  const [openSendCommand, setOpenSendCommand] = useState(false);
  const nullPosition = !position;
  const disableActions = false;
  const mapFollow = mapFollowstats;
  const deviceName = device.name;

  const handleOpenMenu = (e) => setAnchorEl(e.currentTarget);
  const handleSyncFiles = useCallback(
    () => serverCommand(deviceId, CommandType.SYNC_FILES),
    [deviceId],
  );
  const handleOpenMore = (e) => setMoreAnchor(e.currentTarget);
  const handleRemoving = () => {
    setMoreAnchor(null);
    setRemoving(true);
  };
  // The server refuses it too (409); here the action is disabled instead of offered to fail. An OFFLINE
  // device sends nothing, so its last state is stale and does not block (same rule as the server).
  const holdReason = device?.status === 'offline' ? null : flightHoldReason(position?.attributes);
  const changeMapFollow = useCallback(
    () => dispatch(devicesActions.updateFollow(!mapFollow)),
    [mapFollow, dispatch],
  );

  const openCommand = () => setOpenSendCommand(true);
  const navigateToDevice = useCallback(() => {
    if (is3d) {
      navigate(`/device3d/${deviceId}`);
    } else {
      navigate(`/device/${deviceId}`);
    }
  }, [deviceId, navigate, is3d]);

  const handleRemove = async (removed) => {
    if (removed) {
      const response = await fetch('/api/devices');
      if (response.ok) {
        let myresponse = await response.json();
        dispatch(devicesActions.refresh(Object.values(myresponse)));
        onClose();
      } else {
        throw Error(await response.text());
      }
    }
    setRemoving(false);
  };

  const hasField = (key) =>
    Boolean(
      position &&
      (Object.prototype.hasOwnProperty.call(position, key) ||
        Object.prototype.hasOwnProperty.call(position.attributes ?? {}, key)),
    );

  const allKeys = positionItems.split(',').filter(hasField);
  const quickStatKeys = QUICK_STAT_KEYS.filter((key) => allKeys.includes(key));
  const detailKeys = allKeys.filter((key) => !QUICK_STAT_KEYS.includes(key));

  const reconciled = useMemo(
    () => reconcileDeviceState(device, position, missionInfo),
    [device, position, missionInfo],
  );

  const radio = reconciled.online ? freshReading(position, 'radio') : null;
  const hasChips =
    reconciled.failsafe ||
    Boolean(radio) ||
    Boolean(reconciled.missionSummary) ||
    Object.keys(device?.telemetry ?? {}).length > 0 ||
    Boolean(device?.link) ||
    Boolean(device?.latency);

  const lastSeen = reconciled.lastUpdate ? dayjs(reconciled.lastUpdate).fromNow() : null;
  const vehicleSubtitle = reconciled.online
    ? reconciled.compactSummary
    : reconciled.linkLostInMission
      ? [
          lastSeen ? `Signal lost · ${lastSeen}` : 'Signal lost',
          reconciled.lastKnownSummary ? `Last: ${reconciled.lastKnownSummary}` : null,
        ]
          .filter(Boolean)
          .join(' · ')
      : lastSeen
        ? `Offline · ${lastSeen}`
        : 'Offline';

  const headerStatusColor = reconciled.failsafe
    ? 'error'
    : reconciled.linkLostInMission
      ? 'warning'
      : getStatusColor(device?.status);

  const missionChip = (() => {
    const m = reconciled.missionSummary;
    if (!m) return null;
    if (m.source === 'gcs') {
      const style = effectiveTaskStyle(m.task, { paused: m.paused, linkLost: m.linkLost });
      const wp =
        m.task.totalWp > 0
          ? ` · WP ${Math.min(m.task.currentWp ?? 0, m.task.totalWp)}/${m.task.totalWp}`
          : '';
      const anomalyText = (m.task.anomalies ?? [])
        .map((a) => TASK_ANOMALY_LABEL[a] ?? a)
        .join(' · ');
      const tooltip = [
        m.mission?.name || (m.mission?.id != null ? `Mission #${m.mission.id}` : 'Mission'),
        m.discrepancy,
        anomalyText,
      ]
        .filter(Boolean)
        .join(' · ');
      return (
        <Tooltip title={tooltip}>
          <Chip
            size="small"
            label={`Mission: ${style.label}${wp}`}
            className={classes.chip}
            sx={style.sx}
          />
        </Tooltip>
      );
    }
    return (
      <Tooltip title="Vehicle is executing an onboard mission not managed by the GCS">
        <Chip
          icon={<WarningAmberIcon />}
          color="warning"
          size="small"
          variant="outlined"
          label={`Onboard: ${m.vehicleExecLabel}`}
          className={classes.chip}
        />
      </Tooltip>
    );
  })();

  return (
    <>
      <div className={classes.root}>
        {device && (
          <Card elevation={0} className={classes.card}>
            <MemoCardHeader
              classes={classes}
              deviceName={deviceName}
              statusColor={headerStatusColor}
              vehicleSubtitle={vehicleSubtitle}
              executingGcsMission={reconciled.executingGcsMission}
              vtolMark={reconciled.vtolMark}
              onClose={onClose}
              changeMapFollow={changeMapFollow}
              mapFollow={mapFollow}
            />
            {hasChips && (
              <div className={classes.chipsRow}>
                {reconciled.failsafe && (
                  <Chip
                    icon={<WarningAmberIcon />}
                    color="error"
                    size="small"
                    label={reconciled.primaryStatus.text}
                    className={classes.chip}
                  />
                )}
                {missionChip}
                <TelemetryChip telemetry={device.telemetry} className={classes.chip} />
                <LinkChip link={device.link} radio={radio} className={classes.chip} />
                <LatencyChip latency={device.latency} className={classes.chip} />
              </div>
            )}
            {position && (
              <CardContent className={classes.content}>
                {quickStatKeys.length > 0 && (
                  <div
                    className={classes.statsGrid}
                    style={{
                      gridTemplateColumns: `repeat(${quickStatKeys.length}, minmax(0, 1fr))`,
                    }}
                  >
                    {quickStatKeys.map((key) => {
                      const isProp = Object.prototype.hasOwnProperty.call(position, key);
                      return (
                        <div key={key} className={classes.statTile}>
                          <Typography component="span" className={classes.statLabel}>
                            {ATTRIBUTE_LABELS[key] ?? key}
                          </Typography>
                          <Typography
                            component="div"
                            className={classes.statValue}
                            sx={
                              key === 'batteryLevel'
                                ? { color: batteryColor(position.attributes?.batteryLevel) }
                                : undefined
                            }
                          >
                            <PositionValue
                              position={position}
                              property={isProp ? key : null}
                              attribute={isProp ? null : key}
                            />
                          </Typography>
                        </div>
                      );
                    })}
                  </div>
                )}

                <div className={classes.rowsList}>
                  {Object.prototype.hasOwnProperty.call(position, 'latitude') && (
                    <StatusRow
                      key="latitude"
                      name="Position"
                      classes={classes}
                      content={
                        <Link
                          href={`https://www.google.com/maps?q=${position.latitude},${position.longitude}`}
                          target="_blank"
                          rel="noopener noreferrer"
                          underline="hover"
                          className={classes.positionLink}
                        >
                          {position.latitude.toFixed(6)}, {position.longitude.toFixed(6)}
                          {Number.isFinite(position.altitude)
                            ? ` · ${position.altitude.toFixed(1)} m`
                            : ''}
                        </Link>
                      }
                    />
                  )}

                  {detailKeys.map((key) => {
                    const isProp = Object.prototype.hasOwnProperty.call(position, key);
                    return (
                      <StatusRow
                        key={key}
                        name={ATTRIBUTE_LABELS[key] ?? key}
                        classes={classes}
                        content={
                          <PositionValue
                            position={position}
                            property={isProp ? key : null}
                            attribute={isProp ? null : key}
                          />
                        }
                      />
                    );
                  })}
                </div>

                {/* The threat buttons are the device's threat_detection capability (its model, see
                    server config/devices/capabilities.yaml), never the name of its category. */}
                {Object.prototype.hasOwnProperty.call(position.attributes ?? {}, 'alarm') &&
                  device.capabilities?.includes('threat_detection') && (
                    <div className={classes.alarmRow}>
                      <Typography variant="caption" color="error" fontWeight={600}>
                        Alarm: {position.attributes.alarm}
                      </Typography>
                      <div className={classes.alarmActions}>
                        <Button
                          variant="contained"
                          size="small"
                          color="primary"
                          fullWidth
                          onClick={() => serverCommand(device.id, CommandType.THREAT_CONFIRMATION)}
                        >
                          Validate
                        </Button>
                        <Button
                          variant="contained"
                          size="small"
                          color="secondary"
                          fullWidth
                          onClick={() => serverCommand(device.id, CommandType.THREAT_DEFUSE)}
                        >
                          Dismiss
                        </Button>
                      </div>
                    </div>
                  )}
              </CardContent>
            )}
            <MemoCardActions
              classes={classes}
              onOpenMenu={handleOpenMenu}
              onSyncFiles={handleSyncFiles}
              onOpenCommand={openCommand}
              onEdit={navigateToDevice}
              onOpenMore={handleOpenMore}
              disableActions={disableActions}
              nullposition={nullPosition}
            />
          </Card>
        )}
      </div>
      {position && anchorEl && (
        <Menu anchorEl={anchorEl} open={Boolean(anchorEl)} onClose={() => setAnchorEl(null)}>
          <MenuItem onClick={navigateToDevice}>
            <Typography color="secondary">Detalle Dispositivo</Typography>
          </MenuItem>
          <MenuItem
            component="a"
            target="_blank"
            href={`https://www.google.com/maps/search/?api=1&query=${position.latitude}%2C${position.longitude}`}
          >
            Google Maps
          </MenuItem>
          <MenuItem
            component="a"
            target="_blank"
            href={`http://maps.apple.com/?ll=${position.latitude},${position.longitude}`}
          >
            Apple Maps
          </MenuItem>
          <MenuItem
            component="a"
            target="_blank"
            href={`https://www.google.com/maps/@?api=1&map_action=pano&viewpoint=${position.latitude}%2C${position.longitude}&heading=${position.course}`}
          >
            Street View
          </MenuItem>
        </Menu>
      )}
      <Menu anchorEl={moreAnchor} open={Boolean(moreAnchor)} onClose={() => setMoreAnchor(null)}>
        <MenuItem onClick={handleRemoving} disabled={Boolean(holdReason)}>
          <DeleteIcon fontSize="small" color={holdReason ? 'disabled' : 'error'} sx={{ mr: 1 }} />
          <Typography color={holdReason ? 'textDisabled' : 'error'}>
            {holdReason ? `Remove device (${holdReason}: land and disarm first)` : 'Remove device'}
          </Typography>
        </MenuItem>
      </Menu>
      {openSendCommand && <CommandCard id={deviceId} onClose={() => setOpenSendCommand(false)} />}

      <RemoveDialog
        open={removing}
        endpoint="devices"
        itemId={deviceId}
        onResult={(removed) => handleRemove(removed)}
      />
    </>
  );
};

export default StatusCard;
