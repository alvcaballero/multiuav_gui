import { Button, Typography } from '@mui/material';
import { makeStyles } from 'tss-react/mui';
import ArrowBackIcon from '@mui/icons-material/ArrowBack';
import dayjs from 'dayjs';
import {
  CONTROL_SOURCE,
  armLabel,
  controlLabel,
  modeLabel,
  phaseLabel,
  vtolLabel,
} from '../../common/util/vehicleState';
import { reconcileDeviceState } from '../../common/util/deviceState';
import { effectiveTaskStyle } from '../../common/util/styles/missionStatus';
import { blink } from './animations';
import { batteryVisualSeverity } from '../../common/util/deviceHealth';

const useStyles = makeStyles()((theme) => ({
  root: {
    height: 62,
    display: 'flex',
    alignItems: 'center',
    gap: theme.spacing(2),
    padding: theme.spacing(0, 2.5),
    borderBottom: `1px solid ${theme.palette.divider}`,
    whiteSpace: 'nowrap',
    overflow: 'hidden',
    fontVariantNumeric: 'tabular-nums',
  },
  divider: {
    width: 1,
    height: 28,
    background: theme.palette.divider,
    flex: 'none',
  },
  name: {
    display: 'flex',
    alignItems: 'baseline',
    gap: theme.spacing(1),
    flex: 'none',
  },
  pill: {
    display: 'flex',
    alignItems: 'center',
    gap: theme.spacing(1),
    padding: '4px 10px',
    border: '1px solid',
    flex: 'none',
  },
  dot: {
    width: 7,
    height: 7,
    borderRadius: '50%',
  },
  dotPulse: {
    animation: `${blink} 1.6s infinite`,
  },
  status: {
    fontWeight: 600,
    fontSize: 13,
    letterSpacing: '0.06em',
    textTransform: 'uppercase',
  },
  stats: {
    display: 'flex',
    gap: theme.spacing(2.25),
    flex: 'none',
  },
  statLabel: {
    fontSize: 10,
    letterSpacing: '0.1em',
    textTransform: 'uppercase',
    color: theme.palette.text.secondary,
  },
  statValue: {
    fontSize: 13.5,
    fontWeight: 500,
  },
  spacer: {
    flex: 1,
  },
  tags: {
    display: 'flex',
    gap: theme.spacing(0.75),
    flex: 'none',
  },
  tag: {
    fontSize: 11,
    padding: '2px 8px',
    border: '1px solid',
  },
}));

const batteryColor = (level) => {
  const severity = batteryVisualSeverity(level);
  return severity === 'error' || severity === 'warning' ? severity : null;
};

const DeviceHeader = ({
  device,
  position,
  capabilities,
  missionInfo,
  paused,
  onBack,
  onSendCommand,
  onOpenMessages,
}) => {
  const { classes, theme } = useStyles();
  const attributes = position?.attributes ?? {};
  const reconciled = reconcileDeviceState(device, position, missionInfo);
  const status = reconciled.primaryStatus;
  const statusColor = theme.palette[status.color]?.main ?? theme.palette.text.disabled;
  const staleDim = reconciled.linkLostInMission ? theme.palette.text.secondary : undefined;
  const showLastKnown = reconciled.online || reconciled.linkLostInMission;
  const battery = attributes.batteryLevel;
  const battColor = reconciled.online && battery != null ? batteryColor(battery) : null;
  const control = reconciled.online ? controlLabel(attributes.controlSource) : null;
  // Only the onboard computer holding the authority executes what the GCS sends.
  const gcsHasControl =
    attributes.controlSource === CONTROL_SOURCE.ONBOARD && attributes.controlAuthority === true;

  const stats = [
    {
      label: 'Battery',
      value: battery != null ? `${battery}%` : '—',
      color: battColor
        ? theme.palette[battColor].main
        : !reconciled.online
          ? theme.palette.text.secondary
          : undefined,
    },
    {
      label: reconciled.linkLostInMission ? 'Armed (last)' : 'Armed',
      value: showLastKnown ? (armLabel(attributes.armState) ?? '—') : '—',
      color: staleDim,
    },
    {
      label: reconciled.linkLostInMission ? 'Phase (last)' : 'Phase',
      value: showLastKnown ? (phaseLabel(attributes.flightPhase) ?? '—') : '—',
      color: staleDim,
    },
    // Only a VTOL reports it (MC / FW / transitioning): no stat at all for any other vehicle.
    ...(showLastKnown && vtolLabel(attributes.vtolState)
      ? [{ label: 'VTOL', value: vtolLabel(attributes.vtolState), color: staleDim }]
      : []),
    // Only a vehicle that reports who holds the control authority (DJI control_mode) while online.
    ...(control
      ? [
          {
            label: 'Control',
            value: attributes.controlAuthority ? control : `${control} · no authority`,
            color: gcsHasControl ? theme.palette.success.main : theme.palette.warning.main,
          },
        ]
      : []),
    {
      label: 'Last update',
      value: reconciled.lastUpdate ? dayjs(reconciled.lastUpdate).format('HH:mm:ss') : '—',
    },
  ];

  const tags = [
    ['Camera', capabilities.camera],
    ['Gimbal', capabilities.gimbal],
    ['Collision', capabilities.obstacle],
    ['Control', capabilities.control],
  ];

  const missionTagStyle = (() => {
    const m = reconciled.missionSummary;
    if (!m) return null;
    if (m.source === 'gcs') {
      const style = effectiveTaskStyle(m.task, {
        paused: paused ?? m.paused,
        linkLost: m.linkLost,
      });
      return {
        label: `Mission · ${style.label}`,
        style: {
          background: style.sx.backgroundColor,
          borderColor: style.color,
          color: style.textColor,
        },
      };
    }
    return {
      label: `Onboard · ${m.vehicleExecLabel}`,
      style: {
        borderColor: theme.palette.warning.main,
        color: theme.palette.warning.main,
      },
    };
  })();

  return (
    <header className={classes.root}>
      <Button size="small" color="inherit" startIcon={<ArrowBackIcon />} onClick={onBack}>
        Fleet
      </Button>
      <div className={classes.divider} />
      <div className={classes.name}>
        <Typography variant="h6" component="h1">
          {device?.name ?? 'Unknown device'}
        </Typography>
        <Typography variant="caption" color="textSecondary">
          {[device?.category, device?.protocol].filter(Boolean).join(' · ')}
        </Typography>
      </div>
      <div className={classes.pill} style={{ borderColor: statusColor }}>
        <span
          className={status.pulse ? `${classes.dot} ${classes.dotPulse}` : classes.dot}
          style={{ background: statusColor }}
        />
        <span className={classes.status} style={{ color: statusColor }}>
          {status.text}
        </span>
        {reconciled.online && modeLabel(attributes.flightMode) && (
          <Typography variant="caption" color="textSecondary">
            {modeLabel(attributes.flightMode)}
          </Typography>
        )}
      </div>
      <div className={classes.stats}>
        {stats.map(({ label, value, color }) => (
          <div key={label}>
            <div className={classes.statLabel}>{label}</div>
            <div className={classes.statValue} style={{ color }}>
              {value}
            </div>
          </div>
        ))}
      </div>
      <div className={classes.spacer} />
      <div className={classes.tags}>
        {tags.map(([label, on]) => (
          <span
            key={label}
            className={classes.tag}
            style={
              on
                ? {
                    background: theme.palette.primary.main,
                    borderColor: theme.palette.primary.main,
                    color: theme.palette.primary.contrastText,
                  }
                : { borderColor: theme.palette.divider, color: theme.palette.text.disabled }
            }
          >
            {label}
          </span>
        ))}
        {missionTagStyle ? (
          <span className={classes.tag} style={missionTagStyle.style}>
            {missionTagStyle.label}
          </span>
        ) : (
          <span
            className={classes.tag}
            style={{ borderColor: theme.palette.divider, color: theme.palette.text.disabled }}
          >
            Mission
          </span>
        )}
      </div>
      <Button variant="outlined" onClick={onOpenMessages}>
        Messages
      </Button>
      <Button variant="contained" onClick={onSendCommand}>
        Send command
      </Button>
    </header>
  );
};

export default DeviceHeader;
