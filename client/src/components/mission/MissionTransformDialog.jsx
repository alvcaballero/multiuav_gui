import { useEffect, useMemo, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  Dialog,
  DialogTitle,
  DialogContent,
  DialogActions,
  Button,
  ToggleButton,
  ToggleButtonGroup,
  TextField,
  Typography,
  Box,
  MenuItem,
  Select,
  FormControl,
  InputLabel,
} from '@mui/material';
import RotateRightIcon from '@mui/icons-material/RotateRight';
import OpenWithIcon from '@mui/icons-material/OpenWith';
import HeightIcon from '@mui/icons-material/Height';
import SpeedIcon from '@mui/icons-material/Speed';
import { missionActions } from '../../store';
import { metersOffsetToDeltaLatLng } from '../../common/util/missionGeo';
import {
  computeAltitudeTransform,
  MAX_ALTITUDE_AGL_M,
  supportsSlopeLimit,
} from '../../common/util/elevationProfile';
import {
  computeSpeedTransform,
  routeMaxSpeed,
  WAYPOINT_TYPES,
} from '../../common/util/speedProfile';
import { isSurfaceVehicleType } from '../devices/deviceIdentity';

const SPEED_OPERATIONS = [
  {
    value: 'setIdleVel',
    label: 'Set cruising speed (idle_vel)',
    inputLabel: 'Cruising speed (m/s)',
    placeholder: 'e.g. 5',
    description: 'Sets the route default cruising speed (supported by all robots).',
  },
  {
    value: 'setByType',
    label: 'Set speed by WP type (transit / inspection)',
    inputLabel: 'Target speed (m/s)',
    placeholder: 'e.g. 10 for transit, 3 for inspection',
    description: 'Sets per-waypoint speed on all waypoints with the chosen type.',
  },
  {
    value: 'setByLegDistance',
    label: 'Set speed by leg distance (long / short legs)',
    inputLabel: 'Target speed (m/s)',
    placeholder: 'e.g. 10 for long transit legs, 3 for short legs',
    description:
      'Sets per-waypoint speed on legs longer or shorter than a distance threshold (works even between two inspection points on different objects).',
  },
  {
    value: 'setRange',
    label: 'Set speed for WP range (legs)',
    inputLabel: 'Target speed (m/s)',
    placeholder: 'e.g. 3',
    description: 'Sets per-waypoint speed on a slice of waypoints (inclusive, 0-based index).',
  },
  {
    value: 'setAll',
    label: 'Set fixed speed (all WPs)',
    inputLabel: 'Target speed (m/s)',
    placeholder: 'e.g. 6',
    description: 'Sets every waypoint in the selected route(s) to this exact speed.',
  },
  {
    value: 'scale',
    label: 'Scale speeds (× factor)',
    inputLabel: 'Multiplier (e.g. 0.8 or 1.2)',
    placeholder: 'e.g. 0.8',
    description:
      'Multiplies cruising and per-waypoint speeds by a factor, clamped to [min, max speed].',
  },
  {
    value: 'clampMax',
    label: 'Max speed ceiling (clamp down)',
    inputLabel: 'Max speed (m/s)',
    placeholder: 'e.g. 8',
    description: 'Lowers cruising and waypoint speeds that exceed this ceiling.',
  },
  {
    value: 'clampMin',
    label: 'Min speed floor (clamp up)',
    inputLabel: 'Min speed (m/s)',
    placeholder: 'e.g. 1.5',
    description: 'Raises cruising and waypoint speeds below this minimum (prevents 0 m/s legs).',
  },
  {
    value: 'clearWpSpeeds',
    label: 'Clear per-WP speeds (use cruising)',
    inputLabel: null,
    placeholder: '',
    description: 'Removes all per-waypoint speed overrides so routes fly uniformly at idle_vel.',
  },
];

const ALTITUDE_OPERATIONS = [
  {
    value: 'min',
    label: 'Min altitude (clamp floor)',
    inputLabel: 'Min altitude (m)',
    placeholder: 'e.g. 15',
    description: 'Raises waypoints whose stored altitude is below this value.',
  },
  {
    value: 'max',
    label: 'Max altitude (clamp ceiling)',
    inputLabel: 'Max altitude (m)',
    placeholder: 'e.g. 100',
    description: 'Lowers waypoints whose stored altitude is above this value.',
  },
  {
    value: 'minAgl',
    label: 'Min altitude AGL (ground clearance)',
    inputLabel: 'Min height above ground (m)',
    placeholder: 'e.g. 10',
    description:
      'Raises waypoints whose height above ground (AGL) is below this value using the terrain profile.',
  },
  {
    value: 'maxAgl',
    label: `Max altitude AGL (e.g. ${MAX_ALTITUDE_AGL_M} m limit)`,
    inputLabel: 'Max height above ground (m)',
    placeholder: `e.g. ${MAX_ALTITUDE_AGL_M}`,
    description:
      'Lowers waypoints whose height above ground (AGL) exceeds this value using the terrain profile.',
  },
  {
    value: 'set',
    label: 'Set fixed altitude (all WPs)',
    inputLabel: 'Target altitude (m)',
    placeholder: 'e.g. 30',
    description: 'Sets every waypoint in the selected route(s) to this exact altitude.',
  },
  {
    value: 'setAgl',
    label: 'Terrain follow — fixed AGL (all WPs)',
    inputLabel: 'Height above ground (m)',
    placeholder: 'e.g. 30',
    description:
      'Sets every waypoint to a constant height above ground level (AGL). Optionally limits climb/descent slope for fixed-wing aircraft.',
  },
  {
    value: 'insertTerrainWps',
    label: 'Clear terrain — insert intermediate WPs',
    inputLabel: 'Min height above ground (m)',
    placeholder: 'e.g. 15',
    description:
      'Inserts minimal intermediate waypoints along long legs where terrain rises into the flight path, keeping clearance above the ground.',
  },
  {
    value: 'offset',
    label: 'Offset altitude (ΔZ)',
    inputLabel: 'Altitude offset ΔZ (m)',
    placeholder: 'e.g. 10 or -5',
    description:
      'Shifts all waypoints up or down by ΔZ metres while preserving the vertical profile.',
  },
];

const MissionTransformDialog = ({ open, onClose }) => {
  const dispatch = useDispatch();
  const routes = useSelector((state) => state.mission.route);
  const devices = useSelector((state) => state.devices.items);
  const elevProfile = useSelector((state) => state.mission.elevation.profile);
  const routeSpeedMeta = useSelector((state) => state.mission.routeSpeedMeta);
  const origin = useSelector((state) => state.session.scene3d.origin);

  const [mode, setMode] = useState('rotate'); // 'rotate' | 'translate' | 'altitude' | 'speed'
  const [translateUnit, setTranslateUnit] = useState('meters'); // 'meters' | 'degrees'
  const [routeIndex, setRouteIndex] = useState(-1);

  const allSelectedSurface = useMemo(() => {
    const targetRoutes = routeIndex >= 0 && routes[routeIndex] ? [routes[routeIndex]] : routes;
    if (targetRoutes.length === 0) return false;
    const deviceList = Object.values(devices ?? {});
    return targetRoutes.every((r) => {
      const dev = deviceList.find((d) => d.name === r.uav);
      return isSurfaceVehicleType(dev?.platform?.vehicleType);
    });
  }, [routes, routeIndex, devices]);

  useEffect(() => {
    if (allSelectedSurface && mode === 'altitude') setMode('rotate');
  }, [allSelectedSurface, mode]);

  // Rotate state
  const [angleDeg, setAngleDeg] = useState('');

  // Translate state (metres or degrees)
  const [dx, setDx] = useState('');
  const [dy, setDy] = useState('');
  const [deltaLat, setDeltaLat] = useState('');
  const [deltaLng, setDeltaLng] = useState('');

  // Altitude state
  const [altitudeOp, setAltitudeOp] = useState('minAgl');
  const [altitudeVal, setAltitudeVal] = useState('');
  const [maxSlopeVal, setMaxSlopeVal] = useState('');

  // Speed state
  const [speedOp, setSpeedOp] = useState('setByType');
  const [speedVal, setSpeedVal] = useState('');
  const [speedWpType, setSpeedWpType] = useState('transit');
  const [distanceOp, setDistanceOp] = useState('gt');
  const [thresholdMVal, setThresholdMVal] = useState('30');
  const [fromWpVal, setFromWpVal] = useState('0');
  const [toWpVal, setToWpVal] = useState('');

  const selectedSpeedOp =
    SPEED_OPERATIONS.find((op) => op.value === speedOp) ?? SPEED_OPERATIONS[0];
  const speedNeedsValue = selectedSpeedOp.inputLabel !== null;
  const parsedSpeedVal = parseFloat(speedVal);

  const activeMaxSpeedHint = useMemo(() => {
    const targetRoutes = routeIndex >= 0 && routes[routeIndex] ? [routes[routeIndex]] : routes;
    if (targetRoutes.length === 0) return null;
    const limits = targetRoutes.map((r) =>
      routeMaxSpeed(r, routeSpeedMeta[r.task_id]?.maxSpeed ?? null),
    );
    return Math.min(...limits);
  }, [routes, routeIndex, routeSpeedMeta]);

  const speedPreview = useMemo(() => {
    if (mode !== 'speed') return null;
    if (speedNeedsValue && (speedVal === '' || !Number.isFinite(parsedSpeedVal))) return null;
    const parsedFrom = fromWpVal === '' ? 0 : parseInt(fromWpVal, 10);
    const parsedTo = toWpVal === '' ? Infinity : parseInt(toWpVal, 10);
    if (speedOp === 'setRange' && (Number.isNaN(parsedFrom) || Number.isNaN(parsedTo))) {
      return null;
    }
    const parsedThresh = parseFloat(thresholdMVal);
    if (speedOp === 'setByLegDistance' && (!Number.isFinite(parsedThresh) || parsedThresh < 0)) {
      return null;
    }
    return computeSpeedTransform(routes, {
      operation: speedOp,
      value: parsedSpeedVal,
      routeIndex,
      fromWp: parsedFrom,
      toWp: parsedTo,
      wpType: speedWpType,
      distanceOp,
      thresholdM: parsedThresh,
      routeMetaByTask: routeSpeedMeta,
    });
  }, [
    mode,
    speedNeedsValue,
    speedVal,
    parsedSpeedVal,
    speedOp,
    fromWpVal,
    toWpVal,
    speedWpType,
    distanceOp,
    thresholdMVal,
    routes,
    routeIndex,
    routeSpeedMeta,
  ]);

  const selectedAltOp =
    ALTITUDE_OPERATIONS.find((op) => op.value === altitudeOp) ?? ALTITUDE_OPERATIONS[0];
  const showSlopeInput = supportsSlopeLimit(altitudeOp);

  const parsedAltitude = parseFloat(altitudeVal);
  const parsedMaxSlope = maxSlopeVal === '' ? null : parseFloat(maxSlopeVal);
  const isSlopeInvalid =
    showSlopeInput &&
    maxSlopeVal !== '' &&
    (!Number.isFinite(parsedMaxSlope) || parsedMaxSlope <= 0 || parsedMaxSlope >= 90);

  const altitudePreview = useMemo(() => {
    if (
      mode !== 'altitude' ||
      altitudeVal === '' ||
      !Number.isFinite(parsedAltitude) ||
      isSlopeInvalid
    ) {
      return null;
    }
    return computeAltitudeTransform(routes, elevProfile, {
      operation: altitudeOp,
      value: parsedAltitude,
      routeIndex,
      maxSlopeDeg: showSlopeInput ? parsedMaxSlope : null,
    });
  }, [
    mode,
    altitudeVal,
    parsedAltitude,
    isSlopeInvalid,
    routes,
    elevProfile,
    altitudeOp,
    routeIndex,
    showSlopeInput,
    parsedMaxSlope,
  ]);

  const handleClose = () => {
    setAngleDeg('');
    setDx('');
    setDy('');
    setDeltaLat('');
    setDeltaLng('');
    setAltitudeVal('');
    setMaxSlopeVal('');
    setSpeedVal('');
    setFromWpVal('0');
    setToWpVal('');
    onClose();
  };

  const handleApply = () => {
    if (mode === 'rotate') {
      const angle = parseFloat(angleDeg);
      if (isNaN(angle)) return;
      dispatch(missionActions.rotateMission({ angleDeg: angle, routeIndex }));
    } else if (mode === 'altitude') {
      if (!altitudePreview || altitudePreview.affectedCount === 0) return;
      if (altitudePreview.routeWaypoints.length > 0) {
        dispatch(missionActions.applyRouteWaypoints(altitudePreview.routeWaypoints));
      } else {
        dispatch(missionActions.applyAltitudeUpdates(altitudePreview.updates));
      }
    } else if (mode === 'speed') {
      if (!speedPreview || speedPreview.error || speedPreview.affectedCount === 0) return;
      dispatch(missionActions.applySpeedUpdates(speedPreview));
    } else if (translateUnit === 'meters') {
      const east = parseFloat(dx);
      const north = parseFloat(dy);
      if (isNaN(east) || isNaN(north)) return;
      const { deltaLat: dLat, deltaLng: dLng } = metersOffsetToDeltaLatLng(origin, east, north);
      dispatch(missionActions.translateMission({ deltaLat: dLat, deltaLng: dLng, routeIndex }));
    } else {
      const dLat = parseFloat(deltaLat);
      const dLng = parseFloat(deltaLng);
      if (isNaN(dLat) || isNaN(dLng)) return;
      dispatch(missionActions.translateMission({ deltaLat: dLat, deltaLng: dLng, routeIndex }));
    }
    handleClose();
  };

  const isApplyDisabled = () => {
    if (mode === 'rotate') return angleDeg === '' || isNaN(parseFloat(angleDeg));
    if (mode === 'altitude') {
      return !altitudePreview || altitudePreview.affectedCount === 0;
    }
    if (mode === 'speed') {
      return !speedPreview || Boolean(speedPreview.error) || speedPreview.affectedCount === 0;
    }
    if (translateUnit === 'meters') {
      return dx === '' || dy === '' || isNaN(parseFloat(dx)) || isNaN(parseFloat(dy));
    }
    return (
      deltaLat === '' ||
      deltaLng === '' ||
      isNaN(parseFloat(deltaLat)) ||
      isNaN(parseFloat(deltaLng))
    );
  };

  return (
    <Dialog open={open} onClose={handleClose} maxWidth="sm" fullWidth>
      <DialogTitle>Transform Mission</DialogTitle>
      <DialogContent>
        <Box sx={{ display: 'flex', flexDirection: 'column', gap: 2, mt: 1 }}>
          {/* Mode selector */}
          <ToggleButtonGroup
            value={mode}
            exclusive
            onChange={(_, val) => val && setMode(val)}
            fullWidth
            size="small"
          >
            <ToggleButton value="rotate">
              <RotateRightIcon sx={{ mr: 0.5 }} fontSize="small" />
              Rotate
            </ToggleButton>
            <ToggleButton value="translate">
              <OpenWithIcon sx={{ mr: 0.5 }} fontSize="small" />
              Translate
            </ToggleButton>
            <ToggleButton value="altitude" disabled={allSelectedSurface}>
              <HeightIcon sx={{ mr: 0.5 }} fontSize="small" />
              Altitude
            </ToggleButton>
            <ToggleButton value="speed">
              <SpeedIcon sx={{ mr: 0.5 }} fontSize="small" />
              Speed
            </ToggleButton>
          </ToggleButtonGroup>

          {/* Route selector */}
          <FormControl size="small" fullWidth>
            <InputLabel>Route</InputLabel>
            <Select
              value={routeIndex}
              label="Route"
              onChange={(e) => setRouteIndex(e.target.value)}
            >
              <MenuItem value={-1}>All routes</MenuItem>
              {routes.map((route, i) => (
                <MenuItem key={route.id} value={i}>
                  {route.name || `Route ${i + 1}`}
                </MenuItem>
              ))}
            </Select>
          </FormControl>

          {/* Rotate inputs */}
          {mode === 'rotate' && (
            <>
              <Typography variant="caption" color="text.secondary">
                Rotation around the centroid of the selected routes. Positive = counter-clockwise.
              </Typography>
              <TextField
                label="Angle (degrees)"
                type="number"
                size="small"
                value={angleDeg}
                onChange={(e) => setAngleDeg(e.target.value)}
                slotProps={{ htmlInput: { step: 1 } }}
                fullWidth
              />
            </>
          )}

          {/* Translate inputs */}
          {mode === 'translate' && (
            <>
              <ToggleButtonGroup
                value={translateUnit}
                exclusive
                onChange={(_, val) => val && setTranslateUnit(val)}
                fullWidth
                size="small"
              >
                <ToggleButton value="meters">Metres (ΔX / ΔY)</ToggleButton>
                <ToggleButton value="degrees">Degrees (ΔLat / ΔLng)</ToggleButton>
              </ToggleButtonGroup>

              {translateUnit === 'meters' ? (
                <>
                  <Typography variant="caption" color="text.secondary">
                    Offset in metres relative to the active origin. X = East, Y = North.
                  </Typography>
                  <TextField
                    label="ΔX East (m)"
                    type="number"
                    size="small"
                    value={dx}
                    onChange={(e) => setDx(e.target.value)}
                    slotProps={{ htmlInput: { step: 1 } }}
                    fullWidth
                  />
                  <TextField
                    label="ΔY North (m)"
                    type="number"
                    size="small"
                    value={dy}
                    onChange={(e) => setDy(e.target.value)}
                    slotProps={{ htmlInput: { step: 1 } }}
                    fullWidth
                  />
                </>
              ) : (
                <>
                  <Typography variant="caption" color="text.secondary">
                    Offset in decimal degrees. Use negative values to go South/West.
                  </Typography>
                  <TextField
                    label="ΔLat (degrees)"
                    type="number"
                    size="small"
                    value={deltaLat}
                    onChange={(e) => setDeltaLat(e.target.value)}
                    slotProps={{ htmlInput: { step: 0.0001 } }}
                    fullWidth
                  />
                  <TextField
                    label="ΔLng (degrees)"
                    type="number"
                    size="small"
                    value={deltaLng}
                    onChange={(e) => setDeltaLng(e.target.value)}
                    slotProps={{ htmlInput: { step: 0.0001 } }}
                    fullWidth
                  />
                </>
              )}
            </>
          )}

          {/* Altitude inputs */}
          {mode === 'altitude' && (
            <>
              <FormControl size="small" fullWidth>
                <InputLabel>Operation</InputLabel>
                <Select
                  value={altitudeOp}
                  label="Operation"
                  onChange={(e) => setAltitudeOp(e.target.value)}
                >
                  {ALTITUDE_OPERATIONS.map((op) => (
                    <MenuItem key={op.value} value={op.value}>
                      {op.label}
                    </MenuItem>
                  ))}
                </Select>
              </FormControl>

              <Typography variant="caption" color="text.secondary">
                {selectedAltOp.description}
              </Typography>

              <TextField
                label={selectedAltOp.inputLabel}
                placeholder={selectedAltOp.placeholder}
                type="number"
                size="small"
                value={altitudeVal}
                onChange={(e) => setAltitudeVal(e.target.value)}
                slotProps={{ htmlInput: { step: 1 } }}
                fullWidth
              />

              {showSlopeInput && (
                <TextField
                  label="Max climb / descent slope (°) — optional"
                  placeholder="e.g. 15 (empty = no limit)"
                  type="number"
                  size="small"
                  value={maxSlopeVal}
                  onChange={(e) => setMaxSlopeVal(e.target.value)}
                  error={isSlopeInvalid}
                  helperText={
                    isSlopeInvalid
                      ? 'Enter an angle strictly between 0° and 90°.'
                      : 'Prevents steep dives or climbs over cliffs (essential for fixed-wing UAVs).'
                  }
                  slotProps={{ htmlInput: { step: 1, min: 1, max: 89 } }}
                  fullWidth
                />
              )}

              {altitudePreview && (
                <Box sx={{ display: 'flex', flexDirection: 'column', gap: 0.5 }}>
                  <Typography
                    variant="caption"
                    color={altitudePreview.affectedCount > 0 ? 'primary' : 'text.secondary'}
                    sx={{ fontWeight: 500 }}
                  >
                    {altitudePreview.insertedCount > 0
                      ? `${altitudePreview.insertedCount} new waypoint(s) will be inserted${
                          altitudePreview.modifiedCount > 0
                            ? ` and ${altitudePreview.modifiedCount} existing waypoint(s) adjusted`
                            : ''
                        }.`
                      : altitudePreview.modifiedCount > 0
                        ? `${altitudePreview.modifiedCount} of ${altitudePreview.totalWaypoints} waypoints will be updated.`
                        : `No waypoints need changes (${altitudePreview.totalWaypoints} checked).`}
                  </Typography>
                  {altitudePreview.skippedNoTerrain > 0 && (
                    <Typography variant="caption" color="warning.main">
                      {`Terrain data unavailable for ${altitudePreview.skippedNoTerrain} waypoint(s) — they will be skipped.`}
                    </Typography>
                  )}
                </Box>
              )}
            </>
          )}

          {/* Speed inputs */}
          {mode === 'speed' && (
            <>
              <FormControl size="small" fullWidth>
                <InputLabel>Operation</InputLabel>
                <Select
                  value={speedOp}
                  label="Operation"
                  onChange={(e) => setSpeedOp(e.target.value)}
                >
                  {SPEED_OPERATIONS.map((op) => (
                    <MenuItem key={op.value} value={op.value}>
                      {op.label}
                    </MenuItem>
                  ))}
                </Select>
              </FormControl>

              <Typography variant="caption" color="text.secondary">
                {selectedSpeedOp.description}
                {activeMaxSpeedHint != null && speedOp !== 'clearWpSpeeds' && speedOp !== 'scale'
                  ? ` Max allowed: ${activeMaxSpeedHint} m/s.`
                  : ''}
              </Typography>

              {speedNeedsValue && (
                <TextField
                  label={selectedSpeedOp.inputLabel}
                  placeholder={selectedSpeedOp.placeholder}
                  type="number"
                  size="small"
                  value={speedVal}
                  onChange={(e) => setSpeedVal(e.target.value)}
                  error={Boolean(speedPreview?.error)}
                  helperText={speedPreview?.error || undefined}
                  slotProps={{
                    htmlInput: {
                      step: speedOp === 'scale' ? 0.1 : 0.5,
                      min: speedOp === 'scale' ? 0.1 : 0.5,
                      max: speedOp === 'scale' ? undefined : (activeMaxSpeedHint ?? undefined),
                    },
                  }}
                  fullWidth
                />
              )}

              {speedOp === 'setByType' && (
                <FormControl size="small" fullWidth>
                  <InputLabel>Waypoint type</InputLabel>
                  <Select
                    value={speedWpType}
                    label="Waypoint type"
                    onChange={(e) => setSpeedWpType(e.target.value)}
                  >
                    {WAYPOINT_TYPES.map((t) => (
                      <MenuItem key={t.value} value={t.value}>
                        {t.label}
                      </MenuItem>
                    ))}
                  </Select>
                </FormControl>
              )}

              {speedOp === 'setByLegDistance' && (
                <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 1 }}>
                  <FormControl size="small" fullWidth>
                    <InputLabel>Condition</InputLabel>
                    <Select
                      value={distanceOp}
                      label="Condition"
                      onChange={(e) => setDistanceOp(e.target.value)}
                    >
                      <MenuItem value="gt">Longer than (&gt;)</MenuItem>
                      <MenuItem value="lte">Shorter or equal (≤)</MenuItem>
                    </Select>
                  </FormControl>
                  <TextField
                    label="Threshold (m)"
                    type="number"
                    size="small"
                    value={thresholdMVal}
                    onChange={(e) => setThresholdMVal(e.target.value)}
                    slotProps={{ htmlInput: { min: 0, step: 5 } }}
                  />
                </Box>
              )}

              {speedOp === 'setRange' && (
                <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 1 }}>
                  <TextField
                    label="From WP (0-based)"
                    type="number"
                    size="small"
                    value={fromWpVal}
                    onChange={(e) => setFromWpVal(e.target.value)}
                    slotProps={{ htmlInput: { min: 0, step: 1 } }}
                  />
                  <TextField
                    label="To WP (empty = last)"
                    type="number"
                    size="small"
                    value={toWpVal}
                    onChange={(e) => setToWpVal(e.target.value)}
                    slotProps={{ htmlInput: { min: 0, step: 1 } }}
                  />
                </Box>
              )}

              {speedPreview && !speedPreview.error && (
                <Box sx={{ display: 'flex', flexDirection: 'column', gap: 0.5 }}>
                  <Typography
                    variant="caption"
                    color={speedPreview.affectedCount > 0 ? 'primary' : 'text.secondary'}
                    sx={{ fontWeight: 500 }}
                  >
                    {speedPreview.affectedCount > 0
                      ? [
                          speedPreview.routeUpdates.length > 0
                            ? `${speedPreview.routeUpdates.length} route(s)`
                            : null,
                          speedPreview.wpUpdates.length > 0
                            ? `${speedPreview.wpUpdates.length} waypoint(s)`
                            : null,
                        ]
                          .filter(Boolean)
                          .join(' and ') + ' will be updated.'
                      : 'No speed changes needed.'}
                  </Typography>
                  {speedPreview.clampedCount > 0 && (
                    <Typography variant="caption" color="info.main">
                      {`${speedPreview.clampedCount} value(s) clamped to [min, max speed].`}
                    </Typography>
                  )}
                  {speedPreview.skippedUnsupported > 0 && (
                    <Typography variant="caption" color="warning.main">
                      {`${speedPreview.skippedUnsupported} route(s) skipped: their robot/interface does not support per-waypoint speed.`}
                    </Typography>
                  )}
                </Box>
              )}
            </>
          )}
        </Box>
      </DialogContent>
      <DialogActions>
        <Button onClick={handleClose}>Cancel</Button>
        <Button onClick={handleApply} variant="contained" disabled={isApplyDisabled()}>
          Apply
        </Button>
      </DialogActions>
    </Dialog>
  );
};

export default MissionTransformDialog;
