import { Paper, Typography } from '@mui/material';
import { makeStyles } from 'tss-react/mui';
import dayjs from 'dayjs';
import {
  armLabel,
  isAbnormalStop,
  missionEventLabel,
  modeLabel,
  phaseLabel,
  vtolLabel,
} from '../../common/util/vehicleState';
import { reconcileDeviceState } from '../../common/util/deviceState';
import { effectiveTaskStyle } from '../../common/util/styles/missionStatus';
import { homeVector } from '../../common/util/homeGeometry';
import { batteryVisualSeverity } from '../../common/util/deviceHealth';

const useStyles = makeStyles()((theme) => ({
  root: {
    padding: theme.spacing(1.5, 1.75),
    display: 'flex',
    flexDirection: 'column',
    gap: theme.spacing(1),
    fontVariantNumeric: 'tabular-nums',
  },
  header: {
    display: 'flex',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  grid: {
    display: 'grid',
    gridTemplateColumns: 'repeat(auto-fill, minmax(128px, 1fr))',
    borderTop: `1px solid ${theme.palette.divider}`,
    borderLeft: `1px solid ${theme.palette.divider}`,
  },
  cell: {
    padding: theme.spacing(0.75, 1),
    borderRight: `1px solid ${theme.palette.divider}`,
    borderBottom: `1px solid ${theme.palette.divider}`,
  },
  label: {
    fontSize: 10,
    letterSpacing: '0.1em',
    textTransform: 'uppercase',
    color: theme.palette.text.secondary,
  },
  value: {
    fontSize: 23,
    fontWeight: 600,
    lineHeight: 1.15,
    whiteSpace: 'nowrap',
    overflow: 'hidden',
    textOverflow: 'ellipsis',
  },
  unit: {
    fontSize: 11.5,
    fontWeight: 400,
    marginLeft: 3,
    color: theme.palette.text.secondary,
  },
  sub: {
    fontSize: 11,
    color: theme.palette.text.secondary,
    whiteSpace: 'nowrap',
    overflow: 'hidden',
    textOverflow: 'ellipsis',
  },
  events: {
    display: 'grid',
    gridTemplateColumns: 'max-content minmax(0, 1fr)',
    columnGap: theme.spacing(1),
    rowGap: 2,
    fontSize: 12,
  },
  eventRow: {
    display: 'contents',
  },
  eventTime: {
    color: theme.palette.text.secondary,
  },
  eventText: {
    whiteSpace: 'nowrap',
    overflow: 'hidden',
    textOverflow: 'ellipsis',
  },
}));

// The newest of `attributes.missionEvents` shown under the grid (the server keeps a few more).
const EVENTS_SHOWN = 4;

const fixed = (value, digits = 1) =>
  value == null || Number.isNaN(Number(value)) ? '—' : Number(value).toFixed(digits);

const batteryColor = (theme, level) => {
  const severity = batteryVisualSeverity(level);
  if (severity === 'error') return theme.palette.error.main;
  if (severity === 'warning') return theme.palette.warning.main;
  return undefined;
};

// Only what the GCS actually receives: cells for data the device doesn't publish show "—".
const TelemetryGrid = ({ device, position, missionInfo, paused }) => {
  const { classes, theme } = useStyles();
  const a = position?.attributes ?? {};
  const reconciled = reconcileDeviceState(device, position, missionInfo);
  const home = a.home;
  const relAltitude = home && position?.altitude != null ? position.altitude - home[2] : null;
  const toHome = homeVector(position, home);
  const gimbal = Array.isArray(a.gimbal) ? a.gimbal : null;
  const missionEvents = (a.missionEvents ?? []).slice(0, EVENTS_SHOWN);

  const flightCell = (() => {
    if (reconciled.online) {
      const phase = phaseLabel(a.flightPhase);
      const arm = armLabel(a.armState);
      const mode = modeLabel(a.flightMode);
      const vtol = vtolLabel(a.vtolState);
      return {
        label: 'Flight',
        value: reconciled.failsafe ? reconciled.primaryStatus.text : (phase ?? arm ?? '—'),
        color: reconciled.failsafe ? theme.palette.error.main : undefined,
        sub: [
          reconciled.failsafe ? phase : null,
          phase || reconciled.failsafe ? arm : null,
          mode,
          vtol,
        ]
          .filter(Boolean)
          .join(' · '),
      };
    }
    if (reconciled.linkLostInMission) {
      return {
        label: 'Flight',
        value: 'Signal lost',
        color: theme.palette.warning.main,
        sub: reconciled.lastKnownSummary
          ? `Last: ${reconciled.lastKnownSummary}`
          : 'Waiting reconnect',
      };
    }
    return {
      label: 'Flight',
      value: 'Offline',
      color: theme.palette.error.main,
      sub: '',
    };
  })();

  const missionCell = (() => {
    const m = reconciled.missionSummary;
    if (m?.source === 'gcs') {
      const style = effectiveTaskStyle(m.task, {
        paused: paused ?? m.paused,
        linkLost: m.linkLost,
      });
      const wpSub =
        m.task.totalWp > 0
          ? `WP ${Math.min(m.task.currentWp ?? 0, m.task.totalWp)}/${m.task.totalWp}`
          : null;
      const vehicleSub = m.discrepancy
        ? m.discrepancy
        : m.vehicleExecLabel
          ? `vehicle: ${m.vehicleExecLabel}`
          : null;
      return {
        label: 'Mission',
        value: style.label,
        color: style.color,
        sub: [wpSub, vehicleSub].filter(Boolean).join(' · '),
      };
    }
    if (m?.source === 'onboard') {
      return {
        label: 'Mission',
        value: m.vehicleExecLabel,
        color: theme.palette.warning.main,
        sub: [
          'Onboard',
          a.missionExecWp != null ? `wp ${a.missionExecWp}` : null,
          a.missionExecSpeed != null ? `${fixed(a.missionExecSpeed)} m/s` : null,
        ]
          .filter(Boolean)
          .join(' · '),
      };
    }
    return { label: 'Mission', value: '—', sub: '' };
  })();

  const cells = [
    {
      label: 'Altitude',
      value: fixed(relAltitude ?? position?.altitude),
      unit: 'm',
      sub: relAltitude != null ? `AMSL ${fixed(position.altitude, 0)} m` : 'AMSL (no home set)',
    },
    { label: 'Ground speed', value: fixed(position?.speed), unit: 'm/s', sub: '' },
    {
      label: 'Heading',
      value: position?.course != null ? String(Math.round(position.course)).padStart(3, '0') : '—',
      unit: '°',
      sub: '',
    },
    {
      label: 'Battery',
      value: fixed(a.batteryLevel, 0),
      unit: '%',
      sub: '',
      color:
        reconciled.online && a.batteryLevel != null
          ? batteryColor(theme, a.batteryLevel)
          : undefined,
    },
    {
      label: 'To home',
      value: toHome ? fixed(toHome.distance, 0) : '—',
      unit: 'm',
      sub: toHome ? `bearing ${Math.round(toHome.bearing)}°` : 'no home set',
    },
    {
      label: 'Gimbal',
      value: gimbal ? fixed(gimbal[0], 0) : '—',
      unit: '°',
      sub: gimbal ? `pitch · yaw ${fixed(gimbal[2], 0)}°` : '',
    },
    flightCell,
    missionCell,
  ];

  return (
    <Paper variant="outlined" square className={classes.root}>
      <div className={classes.header}>
        <Typography variant="overline" color="primary" sx={{ lineHeight: 1.2 }}>
          Telemetry
        </Typography>
        <Typography variant="caption" color="textSecondary">
          {reconciled.lastUpdate ? dayjs(reconciled.lastUpdate).format('HH:mm:ss') : '—'}
        </Typography>
      </div>
      <div className={classes.grid}>
        {cells.map(({ label, value, unit, sub, color }) => (
          <div key={label} className={classes.cell}>
            <div className={classes.label}>{label}</div>
            <div className={classes.value} style={{ color }}>
              {value}
              {unit && value !== '—' && <span className={classes.unit}>{unit}</span>}
            </div>
            <div className={classes.sub}>{sub || ' '}</div>
          </div>
        ))}
      </div>
      {missionEvents.length > 0 && (
        <div className={classes.events}>
          {missionEvents.map((event) => (
            <div key={`${event.raw}-${event.stamp}-${event.at}`} className={classes.eventRow}>
              <span className={classes.eventTime}>{dayjs(event.at).format('HH:mm:ss')}</span>
              <span
                className={classes.eventText}
                style={
                  isAbnormalStop(event)
                    ? { color: theme.palette.error.main, fontWeight: 600 }
                    : undefined
                }
              >
                {missionEventLabel(event)}
              </span>
            </div>
          ))}
        </div>
      )}
    </Paper>
  );
};

export default TelemetryGrid;
