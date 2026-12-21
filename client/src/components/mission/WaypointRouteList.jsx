import React, { Fragment, useMemo, useState } from 'react';
import { useSelector } from 'react-redux';
import {
  Chip,
  Divider,
  Box,
  Button,
  IconButton,
  TextField,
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
import MyLocationIcon from '@mui/icons-material/MyLocation';
import ArrowUpwardIcon from '@mui/icons-material/ArrowUpward';
import ArrowDownwardIcon from '@mui/icons-material/ArrowDownward';
import AddIcon from '@mui/icons-material/Add';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import MoreVertIcon from '@mui/icons-material/MoreVert';
import useWaypoint from './useWaypoint';
import { missionCatalogUrl } from './missionDefaults';
import { latLonToXyz, xyzToLatLon } from '../../common/util/missionGeo';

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

// Renders a per-waypoint param (speed, gimbal, mode_turn...) from its catalog def
// (type/min/max/step/unit/options). Number → clamped numeric field; select → dropdown.
// Which params appear is driven entirely by the category profile's waypoint_params.
const WaypointParamField = ({ def, value, onCommit, disabled = false }) => {
  const initial = value ?? def.default ?? 0;
  const [draft, setDraft] = useState(initial);

  React.useEffect(() => {
    setDraft(value ?? def.default ?? 0);
  }, [value, def]);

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

  const clamp = (n) => {
    let v = Number(n);
    if (Number.isNaN(v)) v = def.default ?? 0;
    if (def.min != null && v < def.min) v = def.min;
    if (def.max != null && v > def.max) v = def.max;
    return v;
  };

  return (
    <TextField
      required
      fullWidth
      size="small"
      label={def.name}
      type="number"
      variant="outlined"
      disabled={disabled}
      value={draft}
      slotProps={{
        htmlInput: { min: def.min, max: def.max, step: def.step },
        input: def.unit ? { endAdornment: def.unit } : undefined,
      }}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={() => onCommit(clamp(draft))}
    />
  );
};

// Controlled yaw field: empty draft commits `null` (no heading), never a stray 0.
// Resyncs on external changes (e.g. map drag) via the value effect below.
const YawField = ({ value, onCommit, disabled = false }) => {
  const [draft, setDraft] = useState(value ?? '');

  React.useEffect(() => {
    setDraft(value ?? '');
  }, [value]);

  return (
    <TextField
      fullWidth
      size="small"
      disabled={disabled}
      label="Yaw"
      type="number"
      variant="outlined"
      value={draft}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={() => onCommit(draft === '' ? null : Number(draft))}
    />
  );
};

const WaypointRouteList = ({
  routeIndex,
  indexWp,
  waypoint,
  idleVel,
  uavType,
  deviceId,
  expanded,
  setExpanded,
  onAddWaypoint,
  NoEdit = false,
  coordMode = 'latlon',
}) => {
  const { classes } = useStyles();
  const origin = useSelector((state) => state.session.scene3d.origin);
  const { updateField, updatePos, updateAction, removeAction, addAction, copy, remove, move } =
    useWaypoint(routeIndex, indexWp, uavType, deviceId);
  const actionsUrl = missionCatalogUrl('actions', uavType, deviceId);

  const [newactionmenu, setNewactionmenu] = useState(true);
  const [newactionid, setNewactionid] = useState(0);
  const [posInput, setPosInput] = useState({ lat: '', lon: '', alt: '' });
  const [xyzInput, setXyzInput] = useState({ x: '', y: '', z: '' });
  const [menuAnchorEl, setMenuAnchorEl] = useState(null);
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

  // Keep posInput / xyzInput in sync when waypoint or origin updates externally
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
  }, [wpLat, wpLon, wpAlt, xyz, isOpen]);

  const handleChange_wp = (_, isExpanded) => {
    // closing the WP keeps the parent route open
    setExpanded(isExpanded ? wpKey : `r${routeIndex}`);
  };

  const handlePositionCommit = () => {
    updatePos([+posInput.lat, +posInput.lon, +posInput.alt]);
  };

  const handleXyzCommit = () => {
    const x = Number(xyzInput.x);
    const y = Number(xyzInput.y);
    const z = Number(xyzInput.z);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    const geo = xyzToLatLon(origin, x, y, z);
    updatePos([geo.lat, geo.lng, geo.alt]);
  };

  const handleMenuAction = (action) => {
    setMenuAnchorEl(null);
    action();
  };

  return (
    <Accordion
      variant="outlined"
      disableGutters
      expanded={isOpen}
      onChange={handleChange_wp}
      sx={{ '&::before': { display: 'none' } }}
    >
      <AccordionSummary
        expandIcon={<ExpandMore fontSize="small" />}
        component="div"
        sx={{
          minHeight: 38,
          px: 1.25,
          '& .MuiAccordionSummary-content': { my: 0.5, alignItems: 'center' },
        }}
      >
        <Typography variant="body2" sx={{ fontWeight: 500, flexShrink: 0 }}>
          {`WP ${indexWp}`}
        </Typography>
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
        <IconButton
          size="small"
          sx={{ p: 0.5, flexShrink: 0, marginLeft: 'auto' }}
          onClick={(e) => {
            e.stopPropagation();
            if (map?.getContainer()?.isConnected) {
              map.flyTo({
                center: [waypoint.pos[1], waypoint.pos[0]],
                zoom: Math.max(map.getZoom(), 16),
              });
            }
          }}
        >
          <MyLocationIcon fontSize="small" />
        </IconButton>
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
            <Box>
              <Typography variant="caption" color="text.secondary" sx={{ display: 'block', mb: 1 }}>
                {coordMode === 'xyz'
                  ? `Local position (m) · lat ${wpLat.toFixed(6)}, lon ${wpLon.toFixed(6)}`
                  : 'Position'}
              </Typography>
              {coordMode === 'xyz' ? (
                <Box className={classes.positionGrid}>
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
                </Box>
              ) : (
                <Box className={classes.positionGrid}>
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
                  <TextField
                    required
                    fullWidth
                    size="small"
                    disabled={NoEdit}
                    label="Altitude"
                    type="number"
                    variant="outlined"
                    value={posInput.alt}
                    onChange={(e) => setPosInput((p) => ({ ...p, alt: e.target.value }))}
                    onBlur={handlePositionCommit}
                    onKeyDown={(e) => e.key === 'Enter' && handlePositionCommit()}
                  />
                </Box>
              )}
            </Box>
            <Box className={classes.paramsGrid}>
              {/* Yaw is intrinsic to every aerial robot — always shown, but optional:
                  empty means "no heading set", distinct from an explicit 0 (north). */}
              <YawField
                disabled={NoEdit}
                value={waypoint.yaw}
                onCommit={(v) => updateField('yaw', v)}
              />
              {/* Speed / Gimbal / Turn (etc.) come from the catalog per-waypoint params. */}
              {wpParams.map((p) => (
                <WaypointParamField
                  key={p.id}
                  // speed inherits the route's idle_vel as its shown default
                  def={p.id === 'speed' && idleVel != null ? { ...p, default: idleVel } : p}
                  value={waypoint[p.id]}
                  onCommit={(v) => updateField(p.id, v)}
                  disabled={NoEdit}
                />
              ))}
            </Box>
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
