import { Fragment, useEffect, useState } from 'react';
import { useDispatch, useSelector, useStore, shallowEqual } from 'react-redux';
import { makeStyles } from 'tss-react/mui';

import {
  Autocomplete,
  Box,
  Button,
  Checkbox,
  Chip,
  FormControlLabel,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Divider,
  Typography,
  Menu,
  MenuItem,
  ListItemIcon,
  ListItemText,
} from '@mui/material';

import ExpandMore from '@mui/icons-material/ExpandMore';
import BatteryChargingFullIcon from '@mui/icons-material/BatteryChargingFull';
import SelectField from '../../common/components/SelectField';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import DeleteIcon from '@mui/icons-material/Delete';
import ErrorOutlineIcon from '@mui/icons-material/ErrorOutlineOutlined';
import HelpOutlineIcon from '@mui/icons-material/HelpOutlineOutlined';
import MoreVertIcon from '@mui/icons-material/MoreVert';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { map } from '../../map/core/mapInstance';
import WaypointRouteList from './WaypointRouteList';
import { missionActions } from '../../store';
import { applyUavTypeDefaults } from '../../store/mission';
import { useAsyncTask } from '../../reactHelper';
import { TASK_ACTION_SUGGESTIONS, missionCatalogUrl } from './missionDefaults';
import { routeMaxSpeed, speedViolation } from '../../common/util/speedProfile';
import {
  DEFAULT_BATTERY_PRESETS,
  batteryChipOf,
  batteryPercentOfChip,
  chipsFromRoute,
  commitTypedWait,
  formatBatteryChip,
  isBatteryChip,
  parseBatteryInput,
  routeWaitSummary,
  splitWaitChips,
  waitForBatteryOfRoute,
} from '../../common/util/taskWaitChips';
import { isSurfaceVehicleType } from '../devices/deviceIdentity';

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
    padding: theme.spacing(1.5),
  },
  routeGrid: {
    display: 'grid',
    gridTemplateColumns: '1fr 1fr',
    gap: theme.spacing(1.25),
  },
  attribute: {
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

const AttributeField = ({
  attrDef,
  value,
  uavType,
  deviceId,
  maxOverride = null,
  onChange,
  disabled = false,
}) => {
  const { classes } = useStyles();
  const [draft, setDraft] = useState(value ?? attrDef.default ?? 0);

  useEffect(() => {
    setDraft(value ?? attrDef.default ?? 0);
  }, [value, attrDef.default]);

  if (attrDef.type === 'number') {
    const effectiveMax =
      maxOverride != null && attrDef.max != null
        ? Math.min(attrDef.max, maxOverride)
        : (maxOverride ?? attrDef.max);
    const effectiveMin =
      attrDef.id === 'idle_vel' || attrDef.id === 'max_vel'
        ? Math.max(attrDef.min ?? 0.5, 0.1)
        : attrDef.min;

    // Clamp to the catalog [min,max] on blur so the committed value is firmware-valid.
    const clamp = (raw) => {
      let v = Number(raw);
      if (Number.isNaN(v)) v = attrDef.default ?? effectiveMin ?? 0;
      if (effectiveMin != null && v < effectiveMin) v = effectiveMin;
      if (effectiveMax != null && v > effectiveMax) v = effectiveMax;
      return v;
    };

    const isSpeedAttr = attrDef.id === 'idle_vel' || attrDef.id === 'max_vel';
    const currentError = isSpeedAttr ? speedViolation(draft, effectiveMax) : null;

    return (
      <TextField
        fullWidth
        size="small"
        disabled={disabled}
        type="number"
        className={classes.attributeValue}
        value={draft}
        error={Boolean(currentError)}
        helperText={currentError || undefined}
        slotProps={{
          htmlInput: { min: effectiveMin, max: effectiveMax, step: attrDef.step },
          input: attrDef.unit ? { endAdornment: attrDef.unit } : undefined,
        }}
        onChange={(e) => setDraft(e.target.value)}
        onBlur={(e) => {
          const clamped = clamp(e.target.value);
          setDraft(clamped);
          onChange(clamped);
        }}
      />
    );
  }

  const endpoint = missionCatalogUrl('atributesparam', uavType, deviceId, attrDef.id);
  return (
    <div className={classes.attributeValue}>
      {/* key: SelectField keeps its old list until a new endpoint answers (the device changed) */}
      <SelectField
        key={endpoint}
        emptyValue={null}
        fullWidth={true}
        size="small"
        disabled={disabled}
        value={value ?? attrDef.default ?? 0}
        onChange={(e) => onChange(e.target.value)}
        endpoint={endpoint}
        keyGetter={(it) => it.id}
        titleGetter={(it) => it.name}
      />
    </div>
  );
};

// Task-graph fields + route metadata in a compact 2-column grid:
// Row 1: Route Name + Action, Row 2: Device Name + Interface, Row 3: Depends on (tasks + optional battery wait).
// Graph rules (cycles, two unordered tasks on one device) are validated by the server on
// load; here the UI only offers the OTHER routes, so a task can't depend on itself.
const RouteFields = ({ route, taskOptions, deviceNames, onChange, disabled }) => {
  const { classes } = useStyles();
  const others = taskOptions.filter((o) => o.id !== route.task_id);
  const allowedIds = others.map((o) => o.id);
  const currentBattery = waitForBatteryOfRoute(route);
  const batteryOptions = DEFAULT_BATTERY_PRESETS.filter((p) => p !== currentBattery).map(
    batteryChipOf,
  );
  const chipOptions = [...allowedIds, ...batteryOptions];
  const chipValues = chipsFromRoute(route);

  const labelOf = (token) => {
    const bat = batteryPercentOfChip(token);
    if (bat != null) return formatBatteryChip(bat);
    return others.find((o) => o.id === token)?.label ?? token;
  };

  // Text in the "Depends on" field is held here so it can be applied or dropped, never left looking applied.
  const [typedWait, setTypedWait] = useState('');
  const [typedRejected, setTypedRejected] = useState(false);

  const applyWaitChips = (values) => {
    const { depends_on, wait_for } = splitWaitChips(values, allowedIds);
    onChange('depends_on', depends_on);
    const auto = wait_for && route.wait_for?.auto_takeoff;
    onChange('wait_for', auto ? { ...wait_for, auto_takeoff: true } : wait_for);
  };

  const commitTyped = (text) => {
    const { values, rejected } = commitTypedWait(text, chipValues, allowedIds);
    if (values) applyWaitChips(values);
    setTypedRejected(rejected);
    setTypedWait('');
  };

  const handleWaitChange = (_, nextValues, reason) => {
    // Enter on free text: the last value is the raw string
    if (reason === 'createOption') {
      commitTyped(nextValues.at(-1));
      return;
    }
    applyWaitChips(nextValues);
    setTypedRejected(false);
    setTypedWait('');
  };

  // MUI also reports 'reset' on re-renders: only what the operator does changes the text
  const handleTypedWait = (_, value, reason) => {
    if (reason !== 'input' && reason !== 'clear') return;
    setTypedWait(value);
    setTypedRejected(false);
  };

  return (
    <Box className={classes.routeGrid}>
      <TextField
        required
        fullWidth
        size="small"
        variant="outlined"
        disabled={disabled}
        label="Task name"
        value={route.name || ''}
        onChange={(e) => onChange('name', e.target.value)}
      />
      <Autocomplete
        freeSolo
        size="small"
        disabled={disabled}
        options={TASK_ACTION_SUGGESTIONS}
        inputValue={route.action ?? ''}
        onInputChange={(_, value) => onChange('action', value)}
        renderInput={(params) => (
          <TextField {...params} label="Action" variant="outlined" size="small" />
        )}
      />
      <Autocomplete
        freeSolo
        size="small"
        disabled={disabled}
        options={deviceNames}
        inputValue={route.uav ?? ''}
        onInputChange={(_, value) => onChange('uav', value)}
        renderInput={(params) => (
          <TextField
            {...params}
            required
            label="Device Name"
            variant="outlined"
            size="small"
            placeholder="Select or type device"
          />
        )}
      />
      <SelectField
        emptyValue={null}
        fullWidth
        size="small"
        disabled={disabled}
        value={route.uav_type || ''}
        onChange={(e) => onChange('uav_type', e.target.value)}
        endpoint="/api/category"
        keyGetter={(it) => it}
        titleGetter={(it) => it}
        label="Interface"
      />
      <Autocomplete
        multiple
        freeSolo
        size="small"
        disabled={disabled}
        options={chipOptions}
        value={chipValues}
        getOptionLabel={labelOf}
        filterOptions={(options, { inputValue }) => {
          const query = inputValue.trim().toLowerCase();
          const filtered = query
            ? options.filter((opt) => labelOf(opt).toLowerCase().includes(query))
            : options;
          const typedBattery = parseBatteryInput(inputValue);
          if (typedBattery != null) {
            const custom = batteryChipOf(typedBattery);
            if (!filtered.includes(custom) && !chipValues.includes(custom)) {
              return [custom, ...filtered];
            }
          }
          return filtered;
        }}
        renderValue={(values, getItemProps) =>
          values.map((option, i) => {
            const { key, ...chipProps } = getItemProps({ index: i });
            const batteryChip = isBatteryChip(option);
            return (
              <Chip
                key={key}
                size="small"
                label={labelOf(option)}
                icon={batteryChip ? <BatteryChargingFullIcon /> : undefined}
                color={batteryChip ? 'warning' : 'default'}
                variant={batteryChip ? 'outlined' : 'filled'}
                {...chipProps}
              />
            );
          })
        }
        onChange={handleWaitChange}
        inputValue={typedWait}
        onInputChange={handleTypedWait}
        sx={{ gridColumn: '1 / -1' }}
        renderInput={(params) => (
          <TextField
            {...params}
            label="Depends on"
            variant="outlined"
            size="small"
            placeholder="Tasks or battery % (e.g. 80%)"
            onBlur={() => commitTyped(typedWait)}
            error={typedRejected}
            helperText={typedRejected ? 'Pick a task or type a battery % from 0 to 100' : undefined}
          />
        )}
      />
      {currentBattery != null && (
        <FormControlLabel
          sx={{ gridColumn: '1 / -1' }}
          disabled={disabled}
          control={
            <Checkbox
              size="small"
              checked={Boolean(route.wait_for?.auto_takeoff)}
              onChange={(e) =>
                onChange('wait_for', {
                  battery: currentBattery,
                  ...(e.target.checked ? { auto_takeoff: true } : {}),
                })
              }
            />
          }
          label={
            <Typography variant="caption">
              Auto takeoff: after the battery wait, take off on a 60 s countdown
            </Typography>
          }
        />
      )}
    </Box>
  );
};

const AttributeTooltipContent = ({ attrDef, value, maxOverride }) => {
  const effectiveValue = value ?? attrDef.default;
  const selectedOpt =
    attrDef.type === 'select' && Array.isArray(attrDef.options)
      ? attrDef.options.find((o) => Number(o.value) === Number(effectiveValue))
      : null;

  const effectiveMax =
    maxOverride != null && attrDef.max != null
      ? Math.min(attrDef.max, maxOverride)
      : (maxOverride ?? attrDef.max);

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', gap: 0.5, maxWidth: 260 }}>
      {attrDef.description && <Typography variant="caption">{attrDef.description}</Typography>}
      {selectedOpt && (
        <Typography variant="caption" sx={{ opacity: 0.92 }}>
          <strong>{`Selected (${selectedOpt.name}): `}</strong>
          {selectedOpt.description || selectedOpt.name}
        </Typography>
      )}
      {attrDef.type === 'number' && (attrDef.min != null || effectiveMax != null) && (
        <Typography variant="caption" sx={{ opacity: 0.85 }}>
          {`Range: ${attrDef.min ?? '—'}–${effectiveMax ?? '—'}${attrDef.unit ? ` ${attrDef.unit}` : ''}`}
        </Typography>
      )}
    </Box>
  );
};

const RouteOptions = ({ index, route, uavType, deviceId, NoEdit = false }) => {
  const { classes } = useStyles();
  const dispatch = useDispatch();
  const [expand, setExpand] = useState(false);
  const [attrDefs, setAttrDefs] = useState([]);

  useAsyncTask(async () => {
    const response = await fetch(missionCatalogUrl('attributeslist', uavType, deviceId));
    if (response.ok) setAttrDefs(await response.json());
  }, [uavType, deviceId]);

  const handleAttributeChange = (attrId, value) => {
    dispatch(missionActions.updateRouteAttribute({ index, attribute: attrId, value }));
  };

  const routeMaxVel =
    route.attributes?.max_vel != null && Number.isFinite(Number(route.attributes.max_vel))
      ? Number(route.attributes.max_vel)
      : null;

  return (
    <Accordion
      variant="outlined"
      disableGutters
      expanded={expand}
      onChange={() => setExpand(!expand)}
    >
      <AccordionSummary
        expandIcon={<ExpandMore fontSize="small" />}
        sx={{ minHeight: 36, px: 1.25, '& .MuiAccordionSummary-content': { my: 0.75 } }}
      >
        <Typography variant="body2" sx={{ fontWeight: 500 }}>
          Route Attributes
        </Typography>
      </AccordionSummary>
      <AccordionDetails className={classes.details}>
        {route.attributes &&
          attrDefs.map((attrDef) => {
            const currentVal = route.attributes[attrDef.id];
            const maxOverride = attrDef.id === 'idle_vel' ? routeMaxVel : null;
            return (
              <Box
                key={attrDef.id}
                sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}
              >
                <Tooltip
                  arrow
                  placement="top-start"
                  title={
                    <AttributeTooltipContent
                      attrDef={attrDef}
                      value={currentVal}
                      maxOverride={maxOverride}
                    />
                  }
                >
                  <Box
                    className={classes.attribute}
                    sx={{
                      display: 'inline-flex',
                      alignItems: 'center',
                      gap: 0.5,
                      cursor: 'help',
                    }}
                  >
                    <Typography variant="body2" component="span">
                      {attrDef.name}
                    </Typography>
                    <HelpOutlineIcon sx={{ fontSize: 14, color: 'text.disabled', flexShrink: 0 }} />
                  </Box>
                </Tooltip>
                <AttributeField
                  attrDef={attrDef}
                  value={currentVal}
                  uavType={uavType}
                  deviceId={deviceId}
                  maxOverride={maxOverride}
                  onChange={(value) => handleAttributeChange(attrDef.id, value)}
                  disabled={NoEdit}
                />
              </Box>
            );
          })}
      </AccordionDetails>
    </Accordion>
  );
};

const RouteRoutesList = ({
  index,
  route,
  taskOptions = [],
  expanded,
  setExpanded,
  NoEdit = false,
  coordMode = 'latlon',
  taskProblems = [],
  problemsByWp = {},
}) => {
  const { classes } = useStyles();
  const dispatch = useDispatch();
  // Only re-render on id/name/category changes for the matched device - not on
  // every `lastUpdate` telemetry tick, which rewrites the whole `devices.items`
  // map reference every WS_STATE_INTERVAL_MS regardless of these fields.
  const matchedDevice = useSelector((state) => {
    const found = Object.values(state.devices.items).find((device) => device.name === route.uav);
    return found
      ? {
          id: found.id,
          name: found.name,
          category: found.category,
          vehicleType: found.platform?.vehicleType ?? null,
        }
      : null;
  }, shallowEqual);
  const deviceNames = useSelector(
    (state) =>
      Object.values(state.devices.items)
        .map((d) => d.name)
        .filter(Boolean)
        .sort(),
    shallowEqual,
  );
  // Whether the device has a gimbal: a recorded waypoint only carries a gimbal action then, or the
  // server would refuse the mission (capabilities.yaml gimbal → mission).
  const hasGimbal = useSelector((state) =>
    Boolean(
      Object.values(state.devices.items)
        .find((device) => device.name === route.uav)
        ?.capabilities?.includes('gimbal'),
    ),
  );
  // positions is only read inside handleRecordWp, a click handler — read it
  // imperatively from the store there instead of subscribing via useSelector,
  // so the 2s WS position broadcast doesn't re-render this whole accordion tree.
  const store = useStore();
  const [menuAnchorEl, setMenuAnchorEl] = useState(null);
  const idleVel = useSelector((state) => state.mission.route[index]?.attributes?.idle_vel);
  const speedMeta = useSelector((state) => state.mission.routeSpeedMeta[route.task_id]);
  const maxVel = routeMaxSpeed(route, speedMeta?.maxSpeed ?? null);
  const routeUAV = matchedDevice ? matchedDevice.id : null;
  const matchedCategory = matchedDevice?.category;
  const matchedName = matchedDevice?.name;
  const isSurface = isSurfaceVehicleType(matchedDevice?.vehicleType);
  const effectiveUavType = matchedCategory || route.uav_type;

  useEffect(() => {
    if (NoEdit || !matchedCategory || route.uav_type === matchedCategory) return;
    dispatch(missionActions.updateRoute({ index, field: 'uav_type', value: matchedCategory }));
  }, [NoEdit, matchedCategory, index, route.uav_type, dispatch]);

  useEffect(() => {
    if (NoEdit || !effectiveUavType) return;
    // Sync against the matched device's allowed route attributes and waypoint params: populates
    // defaults for a new route, and strips unsupported attributes / wp params (e.g. wp.speed on
    // a v1 UAV) when a mission is loaded or reassigned between devices.
    dispatch(
      applyUavTypeDefaults({
        routeIndex: index,
        uavType: effectiveUavType,
        deviceId: routeUAV,
        uav: matchedName,
      }),
    );
  }, [NoEdit, effectiveUavType, routeUAV, matchedName, index, dispatch]);

  const handleAddWaypoint = (index_route, index_wp) => {
    const origin = store.getState().session.scene3d.origin;
    const useMapCenter = map?.getContainer()?.isConnected;
    const center = useMapCenter ? map.getCenter() : origin;
    const mywp = { pos: [center.lat, center.lng, isSurface ? 0 : 5], action: {} };
    dispatch(
      missionActions.addWaypoint({ routeIndex: index_route, waypoint: mywp, insertAt: index_wp }),
    );
  };

  const handleRecordWp = (index_route) => {
    const positions = store.getState().session.positions;
    if (positions[routeUAV]) {
      let altitude = 0;
      if (!isSurface) {
        altitude = positions[routeUAV].altitude;
        if (positions[routeUAV].attributes?.home) {
          altitude = altitude - positions[routeUAV].attributes.home[2];
        }
      }

      const mywp = {
        pos: [positions[routeUAV].latitude, positions[routeUAV].longitude, altitude],
        action: hasGimbal ? { yaw: 0, gimbal: 0 } : { yaw: 0 },
      };

      if (positions[routeUAV].course !== undefined) {
        mywp.action.yaw =
          +Number(positions[routeUAV].course).toFixed(2) <= 180
            ? +Number(positions[routeUAV].course).toFixed(2)
            : -360 + +Number(positions[routeUAV].course).toFixed(2);
      }
      if (hasGimbal && positions[routeUAV].attributes?.gimbal) {
        mywp.action.gimbal = Number(positions[routeUAV].attributes.gimbal[0]);
      }

      dispatch(missionActions.addWaypoint({ routeIndex: index_route, waypoint: mywp }));
    }
  };

  const handleRemoveRoute = (index_route) => {
    dispatch(missionActions.deleteRoute(index_route));
  };

  const handleDuplicateRoute = (index_route) => {
    dispatch(missionActions.duplicateRoute(index_route));
  };

  const handleMenuAction = (action) => {
    setMenuAnchorEl(null);
    action();
  };

  const handleRouteFieldChange = (field, value) => {
    dispatch(missionActions.updateRoute({ index, field, value }));
  };

  const routeKey = `r${index}`;
  const isRouteOpen = expanded?.startsWith(routeKey);

  const handleChange_route = (_, isExpanded) => {
    setExpanded(isExpanded ? routeKey : null);
    if (!NoEdit) {
      dispatch(missionActions.selectpoint({ id: -1 }));
    }
  };

  const routeSubtitle = [route.name, route.uav].filter(Boolean).join(' · ');
  const waitSummary = routeWaitSummary(route);
  const wpCount = route.wp?.length ?? 0;
  const color = routeColor(routeColorKey(route, index));
  const taskHasError = taskProblems.some((p) => p.level === 'error');
  const taskProblemSummary = taskProblems.map((p) => p.message).join(' · ');

  return (
    <Accordion expanded={!!isRouteOpen} onChange={handleChange_route}>
      <AccordionSummary expandIcon={<ExpandMore fontSize="small" />} component="div">
        <Box
          sx={{
            width: 8,
            height: 8,
            borderRadius: '50%',
            backgroundColor: color,
            flexShrink: 0,
          }}
        />
        <Typography
          variant="body2"
          sx={{
            flexShrink: 0,
            whiteSpace: 'nowrap',
            color,
          }}
        >
          {(route.task_id ?? `Task ${index}`) + (route.action ? ` · ${route.action}` : '')}
        </Typography>
        <Typography variant="caption" noWrap sx={{ color: 'text.secondary', minWidth: 0, flex: 1 }}>
          {routeSubtitle}
          {waitSummary && ` ← ${waitSummary}`}
        </Typography>
        {taskProblems.length > 0 && (
          <Tooltip title={taskProblemSummary}>
            {taskHasError ? (
              <ErrorOutlineIcon sx={{ fontSize: 16, color: 'error.main', flexShrink: 0 }} />
            ) : (
              <WarningAmberIcon sx={{ fontSize: 16, color: 'warning.main', flexShrink: 0 }} />
            )}
          </Tooltip>
        )}
        <Chip
          size="small"
          variant="outlined"
          label={`${wpCount} WP${wpCount === 1 ? '' : 's'}`}
          sx={{ height: 20, fontSize: '0.7rem', flexShrink: 0 }}
        />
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
              <MenuItem dense onClick={() => handleMenuAction(() => handleDuplicateRoute(index))}>
                <ListItemIcon>
                  <ContentCopyIcon fontSize="small" />
                </ListItemIcon>
                <ListItemText>Duplicate task</ListItemText>
              </MenuItem>
              <Divider />
              <MenuItem dense onClick={() => handleMenuAction(() => handleRemoveRoute(index))}>
                <ListItemIcon>
                  <DeleteIcon fontSize="small" color="error" />
                </ListItemIcon>
                <ListItemText slotProps={{ primary: { color: 'error' } }}>Delete task</ListItemText>
              </MenuItem>
            </Menu>
          </>
        )}
      </AccordionSummary>
      <AccordionDetails className={classes.details}>
        {isRouteOpen && (
          <Fragment>
            <RouteFields
              route={route}
              taskOptions={taskOptions}
              deviceNames={deviceNames}
              onChange={handleRouteFieldChange}
              disabled={NoEdit}
            />

            <RouteOptions
              index={index}
              route={route}
              uavType={route.uav_type}
              deviceId={routeUAV}
              NoEdit={NoEdit}
            />

            <Typography variant="subtitle2" color="text.secondary" sx={{ pt: 0.5 }}>
              {`Waypoints (${wpCount})`}
            </Typography>
            <Stack spacing={0.75}>
              {route.wp.map((waypoint, index_wp) => (
                <WaypointRouteList
                  key={`wp-${index}-${index_wp}`}
                  indexWp={index_wp}
                  routeIndex={index}
                  waypoint={waypoint}
                  routeAttributes={route.attributes}
                  idleVel={idleVel}
                  maxVel={maxVel}
                  uavType={route.uav_type}
                  deviceId={routeUAV}
                  expanded={expanded}
                  setExpanded={setExpanded}
                  onAddWaypoint={handleAddWaypoint}
                  NoEdit={NoEdit}
                  coordMode={coordMode}
                  isSurface={isSurface}
                  wpProblems={problemsByWp[`${route.task_id}:${index_wp}`]}
                />
              ))}
            </Stack>

            {!NoEdit && (
              <Stack direction="row" spacing={1} sx={{ pt: 0.5 }}>
                <Button
                  variant="contained"
                  size="small"
                  sx={{ flex: 2 }}
                  onClick={() => handleAddWaypoint(index, -1)}
                >
                  Add Waypoint
                </Button>
                <Button
                  variant="contained"
                  color="secondary"
                  size="small"
                  disabled={routeUAV == null}
                  sx={{ flex: 1 }}
                  onClick={() => handleRecordWp(index)}
                >
                  Record
                </Button>
              </Stack>
            )}
          </Fragment>
        )}
      </AccordionDetails>
    </Accordion>
  );
};

export default RouteRoutesList;
