import React, { useMemo } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  IconButton,
  Tooltip,
  Avatar,
  ListItemAvatar,
  ListItemText,
  ListItemButton,
  Typography,
} from '@mui/material';
import BatteryFullIcon from '@mui/icons-material/BatteryFull';
import BatteryChargingFullIcon from '@mui/icons-material/BatteryChargingFull';
import Battery60Icon from '@mui/icons-material/Battery60';
import BatteryCharging60Icon from '@mui/icons-material/BatteryCharging60';
import Battery20Icon from '@mui/icons-material/Battery20';
import BatteryCharging20Icon from '@mui/icons-material/BatteryCharging20';
import ErrorIcon from '@mui/icons-material/Error';
import dayjs from 'dayjs';
import relativeTime from 'dayjs/plugin/relativeTime';
import { devicesActions } from '../../store';
import {
  formatAlarm,
  formatBoolean,
  formatPercentage,
  getStatusColor,
} from '../../common/util/formatter';
import { armLabel, phaseLabel, vtolLabel } from '../../common/util/vehicleState';
import {
  ALTITUDE_REFERENCE,
  formatDistance,
  heightOf,
  homeVector,
} from '../../common/util/homeGeometry';
import { batterySeverity, deviceHealthStatus } from '../../common/util/deviceHealth';
import { deviceIconKey, mapIcons } from '../../map/core/preloadImages';
import EngineIcon from '../../resources/images/data/engine.svg';
import { makeStyles } from 'tss-react/mui';

dayjs.extend(relativeTime);

const useStyles = makeStyles()((theme) => ({
  icon: {
    width: '25px',
    height: '25px',
    filter: 'brightness(0) invert(1)',
  },
  batteryText: {
    fontSize: '0.75rem',
    fontWeight: 'normal',
    lineHeight: '0.875rem',
  },
  success: {
    color: theme.palette.success.main,
  },
  warning: {
    color: theme.palette.warning.main,
  },
  error: {
    color: theme.palette.error.main,
  },
  neutral: {
    color: theme.palette.neutral.main,
  },
}));

const PositionAlarm = React.memo(({ alarm, classes }) =>
  alarm === 'threat' ? (
    <Tooltip title={`Alarm: ${formatAlarm(alarm)}`}>
      <IconButton size="small">
        <ErrorIcon fontSize="small" className={classes.error} />
      </IconButton>
    </Tooltip>
  ) : null,
);

const PositionIgnition = React.memo(({ ignition, classes }) => (
  <Tooltip title={`Ignition: ${formatBoolean(ignition)}`}>
    <IconButton size="small">
      <EngineIcon width={20} height={20} className={ignition ? classes.success : classes.neutral} />
    </IconButton>
  </Tooltip>
));

const PositionSpeed = React.memo(({ speed }) => (
  <Tooltip title={`Speed: ${speed}`}>
    <IconButton size="small">
      <div style={{ fontSize: '0.9rem' }}>V {speed}m/s</div>
    </IconButton>
  </Tooltip>
));

// What the height is measured from decides what it is called: over home or over the takeoff point is "H" (what the
// pilot reads), over the sea says AMSL, because a bare number there is the one that gets misread.
const ALTITUDE_TEXT = {
  [ALTITUDE_REFERENCE.HOME]: { prefix: 'H', title: 'Height over home' },
  [ALTITUDE_REFERENCE.LOCAL]: { prefix: 'H', title: 'Height over the takeoff point' },
  [ALTITUDE_REFERENCE.AMSL]: { prefix: 'AMSL', title: 'Altitude above sea level (no home set)' },
};

const PositionAltitude = React.memo(({ height }) => {
  const { prefix, title } = ALTITUDE_TEXT[height.reference];
  return (
    <Tooltip title={`${title}: ${height.value.toFixed(1)} m`}>
      <IconButton size="small">
        <div style={{ fontSize: '0.9rem' }}>
          {prefix} {height.value.toFixed(1)}m
        </div>
      </IconButton>
    </Tooltip>
  );
});

const PositionHomeDistance = React.memo(({ toHome }) => (
  <Tooltip
    title={`Distance to home: ${Math.round(toHome.distance)} m, bearing ${Math.round(toHome.bearing)}°`}
  >
    <IconButton size="small">
      <div style={{ fontSize: '0.9rem' }}>D {formatDistance(toHome.distance)}</div>
    </IconButton>
  </Tooltip>
));

// Only for a device with the `rtk` capability. Green while the RTK fix is the position in use (it wins
// the source arbitration, server positionReducers.js gatePosition), grey while it flies on GNSS.
const RTK_SLOT = 'position_rtk';
const rtkTitle = (inUse, rtk) => {
  if (inUse) return 'RTK: in use';
  if (rtk?.fix === 'nofix') return 'RTK: no fix, using GNSS';
  return 'RTK: not in use, using GNSS';
};

const PositionRtk = React.memo(({ inUse, rtk, classes }) => (
  <Tooltip title={rtkTitle(inUse, rtk)}>
    <IconButton size="small">
      <div
        style={{ fontSize: '0.75rem', fontWeight: 'bold' }}
        className={inUse ? classes.success : classes.neutral}
      >
        RTK
      </div>
    </IconButton>
  </Tooltip>
));

const PositionBattery = React.memo(({ batteryLevel, charge, classes }) => {
  const getBatteryIcon = (level, isCharging) => {
    const severity = batterySeverity(level);
    if (severity === 'success') {
      return isCharging ? (
        <BatteryChargingFullIcon fontSize="small" className={classes.success} />
      ) : (
        <BatteryFullIcon fontSize="small" className={classes.success} />
      );
    }
    if (severity === 'warning') {
      return isCharging ? (
        <BatteryCharging60Icon fontSize="small" className={classes.warning} />
      ) : (
        <Battery60Icon fontSize="small" className={classes.warning} />
      );
    }
    return isCharging ? (
      <BatteryCharging20Icon fontSize="small" className={classes.error} />
    ) : (
      <Battery20Icon fontSize="small" className={classes.error} />
    );
  };

  return (
    <Tooltip title={`Battery: ${formatPercentage(batteryLevel)}`}>
      <IconButton size="small">{getBatteryIcon(batteryLevel, charge)}</IconButton>
    </Tooltip>
  );
});

const DeviceRow = ({ devices, index, style }) => {
  const { classes } = useStyles();
  const dispatch = useDispatch();

  const item = devices[index];
  const position = useSelector((state) => state.session.positions[item.id]);

  const devicePrimary = item['name'];

  const status = item.status === 'online' ? item.status : dayjs(item.lastUpdate).fromNow();

  const armState = position?.attributes?.armState;
  const flightPhase = position?.attributes?.flightPhase;
  const vtolState = position?.attributes?.vtolState;
  const height = useMemo(() => heightOf(position), [position]);
  const toHome = useMemo(() => homeVector(position, position?.attributes?.home), [position]);
  const health = useMemo(() => deviceHealthStatus(item, position), [item, position]);

  const secondaryText = useMemo(() => {
    const vehicleState = [armLabel(armState), phaseLabel(flightPhase), vtolLabel(vtolState)]
      .filter(Boolean)
      .join(' · ');
    const uavStatus = vehicleState ? (
      <Typography component="span" variant="body2" sx={{ display: 'block', fontSize: 10 }}>
        {vehicleState}
      </Typography>
    ) : null;

    return (
      <>
        {uavStatus}
        <Typography
          component="span"
          style={{ fontSize: 12 }}
          className={classes[getStatusColor(item.status)]}
        >
          {status}
        </Typography>
      </>
    );
  }, [armState, flightPhase, vtolState, classes, item.status, status]);

  return (
    <div style={style}>
      <ListItemButton
        key={item.id}
        onClick={() => dispatch(devicesActions.selectId(item.id))}
        disabled={item.disabled}
      >
        <ListItemAvatar>
          <Tooltip title={health.reasons.length > 0 ? health.reasons.join(' · ') : 'Status OK'}>
            <div style={{ position: 'relative', display: 'inline-flex' }}>
              <Avatar>
                <img className={classes.icon} src={mapIcons[deviceIconKey(item)]} alt="" />
              </Avatar>
              <span
                style={{
                  position: 'absolute',
                  right: 0,
                  bottom: 0,
                  width: 10,
                  height: 10,
                  borderRadius: '50%',
                  border: '2px solid currentColor',
                  backgroundColor: 'currentColor',
                }}
                className={classes[health.level]}
              />
            </div>
          </Tooltip>
        </ListItemAvatar>
        <ListItemText
          primary={devicePrimary}
          secondary={secondaryText}
          slotProps={{
            primary: { noWrap: true },
            secondary: { noWrap: true },
          }}
        />
        {position && (
          <div style={{ display: 'flex', flexDirection: 'column', alignItems: 'flex-end' }}>
            {/* Top row: Speed and Altitude */}
            <div style={{ display: 'flex', gap: '8px' }}>
              {position?.speed !== undefined && <PositionSpeed speed={position.speed} />}
              {height && <PositionAltitude height={height} />}
              {toHome && <PositionHomeDistance toHome={toHome} />}
            </div>
            {/* Bottom row: Alarm, Ignition, Battery */}
            <div style={{ display: 'flex', gap: '8px', marginTop: '4px' }}>
              {position.attributes?.alarm && (
                <PositionAlarm alarm={position.attributes.alarm} classes={classes} />
              )}
              {item.capabilities?.includes('rtk') && (
                <PositionRtk
                  inUse={position.attributes?.positionSource === RTK_SLOT}
                  rtk={position.attributes?.[RTK_SLOT]}
                  classes={classes}
                />
              )}
              {position.attributes?.ignition !== undefined && (
                <PositionIgnition ignition={position.attributes.ignition} classes={classes} />
              )}
              {position.attributes?.batteryLevel != null && (
                <PositionBattery
                  batteryLevel={position.attributes.batteryLevel}
                  charge={position.attributes.charge}
                  classes={classes}
                />
              )}
            </div>
          </div>
        )}
      </ListItemButton>
    </div>
  );
};

export default DeviceRow;
