import React, { Fragment, useMemo, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  Chip,
  Divider,
  Box,
  Button,
  IconButton,
  InputAdornment,
  TextField,
  Tooltip,
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Typography,
  Stack,
  Menu,
  MenuItem,
  ListItemIcon,
  ListItemText,
} from '@mui/material';
import AddCircleIcon from '@mui/icons-material/AddCircle';
import { makeStyles } from 'tss-react/mui';

import { map } from '../../map/core/mapInstance';
import ExpandMore from '@mui/icons-material/ExpandMore';
import SelectField from '../../common/components/SelectField';
import DeleteIcon from '@mui/icons-material/Delete';
import ErrorOutlineIcon from '@mui/icons-material/ErrorOutlineOutlined';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import ArrowUpwardIcon from '@mui/icons-material/ArrowUpward';
import ArrowDownwardIcon from '@mui/icons-material/ArrowDownward';
import AddIcon from '@mui/icons-material/Add';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import MoreVertIcon from '@mui/icons-material/MoreVert';
import NotesIcon from '@mui/icons-material/NotesOutlined';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';
import useWaypoint from './useWaypoint';
import { missionActions } from '../../store';
import { missionCatalogUrl } from './missionDefaults';
import { latLonToXyz, xyzToLatLon } from '../../common/util/missionGeo';
import { speedViolation, usesWpSpeed, WAYPOINT_TYPES } from '../../common/util/speedProfile';

const useStyles = makeStyles()((theme) => ({
  list: {
    maxHeight: '100%',
    overflow: 'auto',
  },
  icon: {
    width: '25px',
    height: '25px',
    filter: 'brightness(0) invert(1)',
  },
  details: {
    display: 'flex',
    flexDirection: 'column',
    gap: theme.spacing(1.25),
    padding: theme.spacing(1.25),
  },
  positionGrid: {
    display: 'grid',
    gridTemplateColumns: '1fr 1fr 0.75fr',
    gap: theme.spacing(1),
  },
  positionGrid2D: {
    display: 'grid',
    gridTemplateColumns: '1fr 1fr',
    gap: theme.spacing(1),
  },
  paramsGrid: {
    display: 'grid',
    gridTemplateColumns: '1fr 1fr',
    gap: theme.spacing(1),
  },
  attributeName: {
    display: 'inline-block',
    width: '40%',
    textAlign: 'left',
    verticalAlign: 'middle',
  },
  attributeValue: {
    display: 'inline-block',
    width: '58%',
  },
  actionValue: {
    display: 'inline-block',
    width: '40%',
  },
}));

// Renders a waypoint action's value input driven by its catalog payload metadata
// (type/unit/min/max/step/options). Number inputs clamp to [min,max] on blur so the value
// committed to the mission is always firmware-valid; a select commits the option's numeric
// value (vtol_transition). Falls back to a plain field when no payload metadata is available
// (boolean flag actions or metadata pending).
const ActionValueField = ({ payload, value, onCommit, disabled = false }) => {
  const [draft, setDraft] = useState(value ?? payload?.default ?? 0);

  React.useEffect(() => {
    setDraft(value ?? payload?.default ?? 0);
  }, [value, payload]);

  if (payload?.type === 'select') {
    return (
      <TextField
        select
        size="small"
        variant="outlined"
        disabled={disabled}
        sx={{ flexGrow: 1 }}
        value={value ?? payload.default ?? ''}
        onChange={(e) => onCommit(Number(e.target.value))}
        slotProps={{ select: { native: true } }}
      >
        {(payload.options ?? []).map((opt) => (
          <option key={opt.value} value={opt.value}>
            {opt.name}
          </option>
        ))}
      </TextField>
    );
  }

  if (!payload || payload.type !== 'number') {
    return (
      <TextField
        size="small"
        variant="outlined"
        disabled={disabled}
        sx={{ flexGrow: 1 }}
        value={draft}
        onChange={(e) => setDraft(e.target.value)}
        onBlur={() => onCommit(draft)}
      />
    );
  }

  const { min, max, step, unit } = payload;
  const clamp = (n) => {
    let v = Number(n);
    if (Number.isNaN(v)) v = payload.default ?? 0;
    if (min != null && v < min) v = min;
    if (max != null && v > max) v = max;
    return v;
  };

  return (
    <TextField
      size="small"
      type="number"
      variant="outlined"
      disabled={disabled}
      sx={{ flexGrow: 1 }}
      value={draft}
      slotProps={{
        htmlInput: { min, max, step },
        input: unit ? { endAdornment: unit } : undefined,
      }}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={() => onCommit(clamp(draft))}
    />
  );
};

// Renders a per-waypoint param (speed, yaw, gimbal, mode_turn...) from its catalog def
// (type/min/max/step/unit/options). Number → clamped numeric field; select → dropdown.
// For optional fields (`speed`, `yaw`), leaving the input blank clears the value (speed inherits
// route idle_vel; yaw becomes null = no heading), and `speed` is guarded against <= 0 and > maxVel.
const WaypointParamField = ({
  def,
  value,
  maxVel = null,
  idleVel = null,
  onCommit,
  disabled = false,
}) => {
  const isSpeed = def.id === 'speed';
  const isOptional = isSpeed || def.id === 'yaw';
  const [draft, setDraft] = useState(isOptional ? (value ?? '') : (value ?? def.default ?? 0));

  React.useEffect(() => {
    setDraft(isOptional ? (value ?? '') : (value ?? def.default ?? 0));
  }, [value, def, isOptional]);

  if (def.type === 'select') {
    return (
      <TextField
        select
        fullWidth
        size="small"
        label={def.name}
        variant="outlined"
        disabled={disabled}
        value={value ?? def.default ?? ''}
        onChange={(e) => onCommit(Number(e.target.value))}
        slotProps={{ select: { native: true } }}
      >
        {(def.options ?? []).map((opt) => (
          <option key={opt.value} value={opt.value}>
            {opt.name}
          </option>
        ))}
      </TextField>
    );
  }

  const effectiveMin = isSpeed ? Math.max(def.min ?? 0.5, 0.1) : def.min;
  const effectiveMax =
    isSpeed && maxVel != null && def.max != null
      ? Math.min(def.max, maxVel)
      : isSpeed && maxVel != null
        ? maxVel
        : def.max;

  const clamp = (n) => {
    let v = Number(n);
    if (Number.isNaN(v)) v = def.default ?? effectiveMin ?? 0;
    if (effectiveMin != null && v < effectiveMin) v = effectiveMin;
    if (effectiveMax != null && v > effectiveMax) v = effectiveMax;
    return v;
  };

  const speedErr = isSpeed && draft !== '' ? speedViolation(draft, effectiveMax) : null;
  // Strip trailing "(unit)" from label when the unit is already shown in the endAdornment.
  const fieldLabel =
    def.unit && def.name?.endsWith(`(${def.unit})`)
      ? def.name.slice(0, -`(${def.unit})`.length).trim()
      : def.name;

  return (
    <TextField
      required={!isOptional}
      fullWidth
      size="small"
      label={fieldLabel}
      placeholder={isSpeed && idleVel != null ? `${idleVel} (cruise)` : undefined}
      type="number"
      variant="outlined"
      disabled={disabled}
      value={draft}
      error={Boolean(speedErr)}
      helperText={speedErr || undefined}
      slotProps={{
        htmlInput: { min: effectiveMin, max: effectiveMax, step: def.step },
        inputLabel: isOptional ? { shrink: true } : undefined,
        input: def.unit
          ? { endAdornment: <InputAdornment position="end">{def.unit}</InputAdornment> }
          : undefined,
      }}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={() => {
        if (isOptional && (draft === '' || draft === null)) {
          const cleared = isSpeed ? undefined : null;
          if (value !== cleared) onCommit(cleared);
          return;
        }
        const clamped = clamp(draft);
        setDraft(clamped);
        onCommit(clamped);
      }}
    />
  );
};

// Evaluates catalog `enabledWhen` (e.g. yaw only when mode_yaw === 3, speed only when mode_speed === 1).
// An absent route param is its catalog default (0 for both), which enables nothing.
const isWpParamVisible = (def, routeAttributes) => {
  if (def.enabledWhen) {
    const { param, values } = def.enabledWhen;
    const current = routeAttributes?.[param];
    if (Array.isArray(values) && (current == null || !values.includes(Number(current)))) {
      return false;
    }
  }
  return true;
};

const WaypointRouteList = ({
  routeIndex,
  indexWp,
  waypoint,
  routeAttributes,
  idleVel,
  maxVel = null,
  uavType,
  deviceId,
  expanded,
  setExpanded,
  onAddWaypoint,
  NoEdit = false,
  coordMode = 'latlon',
  isSurface = false,
  wpProblems = [],
}) => {
  const { classes } = useStyles();
  const dispatch = useDispatch();
  const origin = useSelector((state) => state.session.scene3d.origin);
  const { updateField, updatePos, updateAction, removeAction, addAction, copy, remove, move } =
    useWaypoint(routeIndex, indexWp, uavType, deviceId);
  const actionsUrl = missionCatalogUrl('actions', uavType, deviceId);

  const [newactionmenu, setNewactionmenu] = useState(true);
  const [newactionid, setNewactionid] = useState(0);
  const [posInput, setPosInput] = useState({ lat: '', lon: '', alt: '' });
  const [xyzInput, setXyzInput] = useState({ x: '', y: '', z: '' });
  const [notesDraft, setNotesDraft] = useState(waypoint.notes ?? '');
  const [menuAnchorEl, setMenuAnchorEl] = useState(null);
  const [typeMenuAnchorEl, setTypeMenuAnchorEl] = useState(null);
  // Action metadata (payload type/range/unit) keyed by action name, from the catalog
  const [actionDefs, setActionDefs] = useState({});
  // Per-waypoint param defs (speed, gimbal, mode_turn...) from the catalog profile
  const [wpParams, setWpParams] = useState([]);

  const wpKey = `r${routeIndex}-wp${indexWp}`;
  const isOpen = expanded === wpKey;

  const wpLat = waypoint.pos?.[0] ?? 0;
  const wpLon = waypoint.pos?.[1] ?? 0;
  const wpAlt = waypoint.pos?.[2] ?? 0;

  const xyz = useMemo(
    () => (coordMode === 'xyz' ? latLonToXyz(origin, wpLat, wpLon, wpAlt) : null),
    [coordMode, origin, wpLat, wpLon, wpAlt],
  );

  // Fetch the rich action catalog + per-waypoint params once open: for the route's device when it
  // has one (what that vehicle can carry), else for its category.
  React.useEffect(() => {
    if (!isOpen || !uavType) return;
    const controller = new AbortController();
    fetch(actionsUrl, { signal: controller.signal })
      .then((r) => (r.ok ? r.json() : []))
      .then((defs) => {
        setActionDefs(Object.fromEntries(defs.map((d) => [d.name, d])));
      })
      .catch(() => {});
    fetch(missionCatalogUrl('waypointparams', uavType, deviceId), { signal: controller.signal })
      .then((r) => (r.ok ? r.json() : []))
      .then((defs) => {
        setWpParams(defs);
      })
      .catch(() => {});
    return () => {
      controller.abort();
    };
  }, [isOpen, uavType, deviceId, actionsUrl]);

  // Keep posInput / xyzInput / notesDraft in sync when waypoint or origin updates externally
  React.useEffect(() => {
    if (!isOpen) return;
    setPosInput({
      lat: wpLat,
      lon: wpLon,
      alt: wpAlt,
    });
    if (xyz) {
      setXyzInput({ x: xyz.x, y: xyz.y, z: xyz.z });
    }
    setNotesDraft(waypoint.notes ?? '');
  }, [wpLat, wpLon, wpAlt, xyz, waypoint.notes, isOpen]);

  const handleChange_wp = (_, isExpanded) => {
    // closing the WP keeps the parent route open
    setExpanded(isExpanded ? wpKey : `r${routeIndex}`);
    if (!NoEdit) {
      dispatch(
        missionActions.selectpoint(isExpanded ? { id: indexWp, route_id: routeIndex } : { id: -1 }),
      );
    }
  };

  const handlePositionCommit = () => {
    updatePos([+posInput.lat, +posInput.lon, isSurface ? 0 : +posInput.alt]);
  };

  const handleXyzCommit = () => {
    const x = Number(xyzInput.x);
    const y = Number(xyzInput.y);
    const z = isSurface ? 0 : Number(xyzInput.z);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    const geo = xyzToLatLon(origin, x, y, z);
    updatePos([geo.lat, geo.lng, isSurface ? 0 : geo.alt]);
  };

  const handleMenuAction = (action) => {
    setMenuAnchorEl(null);
    action();
  };

  const wpHasError = wpProblems.some((p) => p.level === 'error');
  const wpProblemSummary = wpProblems.map((p) => p.message).join(' · ');

  return (
    <Accordion
      expanded={isOpen}
      onChange={handleChange_wp}
      sx={
        wpProblems.length > 0
          ? {
              borderLeft: 3,
              borderLeftColor: wpHasError ? 'error.main' : 'warning.main',
            }
          : undefined
      }
    >
      <AccordionSummary
        expandIcon={<ExpandMore fontSize="small" />}
        component="div"
        sx={{ minHeight: 38, '&.Mui-expanded': { minHeight: 38 } }}
      >
        <Typography variant="body2" sx={{ flexShrink: 0 }}>
          {`WP ${indexWp}`}
        </Typography>
        {wpProblems.length > 0 && (
          <Tooltip title={wpProblemSummary}>
            {wpHasError ? (
              <ErrorOutlineIcon
                sx={{ ml: 0.5, fontSize: 16, color: 'error.main', flexShrink: 0 }}
              />
            ) : (
              <WarningAmberIcon
                sx={{ ml: 0.5, fontSize: 16, color: 'warning.main', flexShrink: 0 }}
              />
            )}
          </Tooltip>
        )}
        {waypoint.type && (
          <Tooltip
            title={`Type: ${WAYPOINT_TYPES.find((t) => t.value === waypoint.type)?.label ?? waypoint.type}`}
          >
            <Chip
              size="small"
              color={WAYPOINT_TYPES.find((t) => t.value === waypoint.type)?.color ?? 'default'}
              variant="outlined"
              label={WAYPOINT_TYPES.find((t) => t.value === waypoint.type)?.short ?? waypoint.type}
              sx={{
                ml: 0.75,
                height: 20,
                fontSize: '0.68rem',
              }}
            />
          </Tooltip>
        )}
        {!isSurface && !xyz && Number.isFinite(Number(wpAlt)) && (
          <Chip
            size="small"
            variant="outlined"
            label={`${Number(Number(wpAlt).toFixed(1))} m`}
            sx={{
              ml: 0.75,
              height: 20,
              fontFamily: 'monospace',
              fontSize: '0.7rem',
            }}
          />
        )}
        {waypoint.speed != null && usesWpSpeed({ attributes: routeAttributes }) && (
          <Chip
            size="small"
            color={speedViolation(waypoint.speed, maxVel) ? 'error' : 'primary'}
            variant={speedViolation(waypoint.speed, maxVel) ? 'filled' : 'outlined'}
            label={`${waypoint.speed} m/s`}
            sx={{
              ml: 0.75,
              height: 20,
              fontFamily: 'monospace',
              fontSize: '0.7rem',
            }}
          />
        )}
        {waypoint.notes && (
          <Tooltip title={waypoint.notes}>
            <NotesIcon sx={{ ml: 0.75, fontSize: 16, color: 'text.secondary', flexShrink: 0 }} />
          </Tooltip>
        )}
        {xyz && (
          <Chip
            size="small"
            variant="outlined"
            label={`${xyz.x}, ${xyz.y}, ${xyz.z} m`}
            sx={{
              ml: 1,
              height: 20,
              fontFamily: 'monospace',
              fontSize: '0.7rem',
              maxWidth: 185,
            }}
          />
        )}
        <Tooltip title="Center on waypoint">
          <IconButton
            size="small"
            sx={{ p: 0.5, flexShrink: 0, marginLeft: 'auto' }}
            onClick={(e) => {
              e.stopPropagation();
              if (!NoEdit) {
                dispatch(
                  missionActions.selectpoint({
                    id: indexWp,
                    route_id: routeIndex,
                    ts: Date.now(),
                  }),
                );
              }
              if (map?.getContainer()?.isConnected) {
                map.flyTo({
                  center: [waypoint.pos[1], waypoint.pos[0]],
                  zoom: Math.max(map.getZoom(), 16),
                });
              }
              window.dispatchEvent(
                new CustomEvent('camera-focus-waypoint', {
                  detail: { routeIndex, wpIndex: indexWp },
                }),
              );
            }}
          >
            <MyLocationIcon fontSize="small" />
          </IconButton>
        </Tooltip>
        {!NoEdit && (
          <>
            <IconButton
              size="small"
              sx={{ p: 0.5, flexShrink: 0 }}
              onClick={(e) => {
                e.stopPropagation();
                setMenuAnchorEl(e.currentTarget);
              }}
            >
              <MoreVertIcon fontSize="small" />
            </IconButton>
            {/* The menu is portaled, but React still bubbles its clicks to AccordionSummary */}
            <Menu
              open={!!menuAnchorEl}
              anchorEl={menuAnchorEl}
              onClose={() => setMenuAnchorEl(null)}
              onClick={(e) => e.stopPropagation()}
            >
              <MenuItem
                dense
                onClick={() => handleMenuAction(() => onAddWaypoint(routeIndex, indexWp))}
              >
                <ListItemIcon>
                  <AddIcon fontSize="small" />
                </ListItemIcon>
                <ListItemText>Add new waypoint</ListItemText>
              </MenuItem>
              <MenuItem dense onClick={() => handleMenuAction(copy)}>
                <ListItemIcon>
                  <ContentCopyIcon fontSize="small" />
                </ListItemIcon>
                <ListItemText>Duplicate</ListItemText>
              </MenuItem>
              <Divider />
              <MenuItem dense onClick={() => handleMenuAction(() => move(-1))}>
                <ListItemIcon>
                  <ArrowUpwardIcon fontSize="small" />
                </ListItemIcon>
                <ListItemText>Move up</ListItemText>
              </MenuItem>
              <MenuItem dense onClick={() => handleMenuAction(() => move(1))}>
                <ListItemIcon>
                  <ArrowDownwardIcon fontSize="small" />
                </ListItemIcon>
                <ListItemText>Move down</ListItemText>
              </MenuItem>
              <Divider />
              <MenuItem dense onClick={() => handleMenuAction(remove)}>
                <ListItemIcon>
                  <DeleteIcon fontSize="small" color="error" />
                </ListItemIcon>
                <ListItemText slotProps={{ primary: { color: 'error' } }}>
                  Delete waypoint
                </ListItemText>
              </MenuItem>
            </Menu>
          </>
        )}
      </AccordionSummary>
      <AccordionDetails className={classes.details}>
        {isOpen && (
          <>
            <Stack direction="row" spacing={1} sx={{ alignItems: 'center' }}>
              {waypoint.type ? (
                <Chip
                  size="small"
                  color={WAYPOINT_TYPES.find((t) => t.value === waypoint.type)?.color ?? 'default'}
                  variant="outlined"
                  label={
                    WAYPOINT_TYPES.find((t) => t.value === waypoint.type)?.label ?? waypoint.type
                  }
                  onClick={NoEdit ? undefined : (e) => setTypeMenuAnchorEl(e.currentTarget)}
                  onDelete={NoEdit ? undefined : () => updateField('type', undefined)}
                  sx={{ height: 24, fontSize: '0.75rem', flexShrink: 0 }}
                />
              ) : (
                <Stack direction="row" spacing={0.25} sx={{ alignItems: 'center', flexShrink: 0 }}>
                  <Typography variant="caption" color="text.secondary">
                    Type
                  </Typography>
                  {!NoEdit && (
                    <IconButton
                      size="small"
                      sx={{ p: 0.25 }}
                      onClick={(e) => setTypeMenuAnchorEl(e.currentTarget)}
                      title="Set waypoint type"
                    >
                      <AddCircleIcon sx={{ fontSize: 18 }} />
                    </IconButton>
                  )}
                </Stack>
              )}
              <Menu
                open={Boolean(typeMenuAnchorEl)}
                anchorEl={typeMenuAnchorEl}
                onClose={() => setTypeMenuAnchorEl(null)}
              >
                {(isSurface
                  ? WAYPOINT_TYPES.filter((t) => t.value !== 'takeoff' && t.value !== 'landing')
                  : WAYPOINT_TYPES
                ).map((t) => (
                  <MenuItem
                    key={t.value}
                    dense
                    selected={waypoint.type === t.value}
                    onClick={() => {
                      setTypeMenuAnchorEl(null);
                      updateField('type', t.value);
                    }}
                  >
                    {t.label}
                  </MenuItem>
                ))}
                {waypoint.type && (
                  <>
                    <Divider />
                    <MenuItem
                      dense
                      onClick={() => {
                        setTypeMenuAnchorEl(null);
                        updateField('type', undefined);
                      }}
                    >
                      Clear type
                    </MenuItem>
                  </>
                )}
              </Menu>
              <TextField
                fullWidth
                size="small"
                variant="standard"
                placeholder="Add note…"
                disabled={NoEdit}
                value={notesDraft}
                onChange={(e) => setNotesDraft(e.target.value)}
                onBlur={() => {
                  const trimmed = notesDraft.trim();
                  const next = trimmed || undefined;
                  if (next !== waypoint.notes) updateField('notes', next);
                }}
                onKeyDown={(e) => {
                  if (e.key === 'Enter') e.currentTarget.blur();
                }}
                slotProps={{
                  htmlInput: { style: { fontSize: '0.8rem', paddingBlock: 2 } },
                }}
              />
            </Stack>
            <Box>
              <Typography variant="caption" color="text.secondary" sx={{ display: 'block', mb: 1 }}>
                {coordMode === 'xyz'
                  ? `Local position (m) · lat ${wpLat.toFixed(6)}, lon ${wpLon.toFixed(6)}`
                  : 'Position'}
              </Typography>
              {coordMode === 'xyz' ? (
                <Box className={isSurface ? classes.positionGrid2D : classes.positionGrid}>
                  <TextField
                    required
                    fullWidth
                    size="small"
                    disabled={NoEdit}
                    label="X (E) m"
                    type="number"
                    variant="outlined"
                    slotProps={{ htmlInput: { step: 0.5 } }}
                    value={xyzInput.x}
                    onChange={(e) => setXyzInput((p) => ({ ...p, x: e.target.value }))}
                    onBlur={handleXyzCommit}
                    onKeyDown={(e) => e.key === 'Enter' && handleXyzCommit()}
                  />
                  <TextField
                    required
                    fullWidth
                    size="small"
                    disabled={NoEdit}
                    label="Y (N) m"
                    type="number"
                    variant="outlined"
                    slotProps={{ htmlInput: { step: 0.5 } }}
                    value={xyzInput.y}
                    onChange={(e) => setXyzInput((p) => ({ ...p, y: e.target.value }))}
                    onBlur={handleXyzCommit}
                    onKeyDown={(e) => e.key === 'Enter' && handleXyzCommit()}
                  />
                  {!isSurface && (
                    <TextField
                      required
                      fullWidth
                      size="small"
                      disabled={NoEdit}
                      label="Z (Alt) m"
                      type="number"
                      variant="outlined"
                      slotProps={{ htmlInput: { step: 0.5 } }}
                      value={xyzInput.z}
                      onChange={(e) => setXyzInput((p) => ({ ...p, z: e.target.value }))}
                      onBlur={handleXyzCommit}
                      onKeyDown={(e) => e.key === 'Enter' && handleXyzCommit()}
                    />
                  )}
                </Box>
              ) : (
                <Box className={isSurface ? classes.positionGrid2D : classes.positionGrid}>
                  <TextField
                    required
                    fullWidth
                    size="small"
                    disabled={NoEdit}
                    label="Latitude"
                    type="number"
                    variant="outlined"
                    slotProps={{ htmlInput: { step: 0.0001 } }}
                    value={posInput.lat}
                    onChange={(e) => setPosInput((p) => ({ ...p, lat: e.target.value }))}
                    onBlur={handlePositionCommit}
                    onKeyDown={(e) => e.key === 'Enter' && handlePositionCommit()}
                  />
                  <TextField
                    required
                    fullWidth
                    size="small"
                    disabled={NoEdit}
                    label="Longitude"
                    type="number"
                    variant="outlined"
                    slotProps={{ htmlInput: { step: 0.0001 } }}
                    value={posInput.lon}
                    onChange={(e) => setPosInput((p) => ({ ...p, lon: e.target.value }))}
                    onBlur={handlePositionCommit}
                    onKeyDown={(e) => e.key === 'Enter' && handlePositionCommit()}
                  />
                  {!isSurface && (
                    <TextField
                      required
                      fullWidth
                      size="small"
                      disabled={NoEdit}
                      label="Altitude"
                      type="number"
                      variant="outlined"
                      slotProps={{
                        input: { endAdornment: <InputAdornment position="end">m</InputAdornment> },
                      }}
                      value={posInput.alt}
                      onChange={(e) => setPosInput((p) => ({ ...p, alt: e.target.value }))}
                      onBlur={handlePositionCommit}
                      onKeyDown={(e) => e.key === 'Enter' && handlePositionCommit()}
                    />
                  )}
                </Box>
              )}
            </Box>
            {wpParams.some((p) => isWpParamVisible(p, routeAttributes)) && (
              <Box className={classes.paramsGrid}>
                {/* Per-waypoint params (yaw, speed, gimbal, mode_turn...) from the catalog,
                    hidden when their catalog `enabledWhen` does not apply. */}
                {wpParams
                  .filter((p) => isWpParamVisible(p, routeAttributes))
                  .map((p) => (
                    <WaypointParamField
                      key={p.id}
                      def={p}
                      value={waypoint[p.id]}
                      idleVel={idleVel}
                      maxVel={maxVel}
                      onCommit={(v) => updateField(p.id, v)}
                      disabled={NoEdit}
                    />
                  ))}
              </Box>
            )}
            <Box>
              <Stack direction="row" spacing={0.5} sx={{ alignItems: 'center', mb: 0.5 }}>
                <Typography variant="caption" color="text.secondary">
                  Actions
                </Typography>
                {!NoEdit && (
                  <IconButton
                    size="small"
                    onClick={() => setNewactionmenu((v) => !v)}
                    title="Add action"
                  >
                    <AddCircleIcon fontSize="small" />
                  </IconButton>
                )}
              </Stack>
              {!NoEdit && !newactionmenu && (
                <Stack direction="row" spacing={1} sx={{ alignItems: 'center', mb: 1 }}>
                  <Box sx={{ flexGrow: 1, minWidth: 0 }}>
                    <SelectField
                      key={actionsUrl}
                      label="Action"
                      fullWidth
                      size="small"
                      emptyValue={null}
                      value={newactionid}
                      onChange={(e) => setNewactionid(e.target.value)}
                      endpoint={actionsUrl}
                      keyGetter={(it) => it.id}
                      titleGetter={(it) => it.description}
                    />
                  </Box>
                  <Button
                    size="small"
                    variant="contained"
                    onClick={() => addAction(newactionid, () => setNewactionmenu(true))}
                  >
                    Add
                  </Button>
                  <Button size="small" onClick={() => setNewactionmenu(true)}>
                    Cancel
                  </Button>
                </Stack>
              )}
              {waypoint.action &&
                Object.keys(waypoint.action).map((action_key, index_ac) => (
                  <Fragment key={'fragment-action-' + index_ac}>
                    <Stack direction="row" spacing={1} sx={{ alignItems: 'center', py: 0.5 }}>
                      <Typography variant="body2" sx={{ width: '40%', flexShrink: 0 }}>
                        {action_key}
                      </Typography>
                      <ActionValueField
                        payload={actionDefs[action_key]?.payload}
                        value={waypoint.action[action_key]}
                        onCommit={(v) => updateAction(action_key, v)}
                        disabled={NoEdit}
                      />
                      {!NoEdit && (
                        <IconButton size="small" onClick={() => removeAction(action_key)}>
                          <DeleteIcon fontSize="small" />
                        </IconButton>
                      )}
                    </Stack>
                    <Divider />
                  </Fragment>
                ))}
            </Box>
          </>
        )}
      </AccordionDetails>
    </Accordion>
  );
};

export default WaypointRouteList;
