import { Fragment, useEffect, useState } from 'react';
import { useDispatch, useSelector, useStore, shallowEqual } from 'react-redux';
import { makeStyles } from 'tss-react/mui';

import {
  Autocomplete,
  Box,
  Button,
  IconButton,
  TextField,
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
import SelectField from '../../common/components/SelectField';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import DeleteIcon from '@mui/icons-material/Delete';
import MoreVertIcon from '@mui/icons-material/MoreVert';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { map } from '../../map/core/mapInstance';
import WaypointRouteList from './WaypointRouteList';
import { missionActions } from '../../store';
import { applyUavTypeDefaults } from '../../store/mission';
import { useAsyncTask } from '../../reactHelper';
import { TASK_ACTION_SUGGESTIONS, missionCatalogUrl } from './missionDefaults';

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
    gap: theme.spacing(2),
    paddingBottom: theme.spacing(3),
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

const AttributeField = ({ attrDef, value, uavType, deviceId, onChange, disabled = false }) => {
  const { classes } = useStyles();

  if (attrDef.type === 'number') {
    // Clamp to the catalog [min,max] on blur so the committed value is firmware-valid.
    const clamp = (raw) => {
      let v = Number(raw);
      if (Number.isNaN(v)) v = attrDef.default ?? 0;
      if (attrDef.min != null && v < attrDef.min) v = attrDef.min;
      if (attrDef.max != null && v > attrDef.max) v = attrDef.max;
      return v;
    };
    return (
      <TextField
        fullWidth
        disabled={disabled}
        type="number"
        className={classes.attributeValue}
        defaultValue={value ?? attrDef.default ?? 0}
        slotProps={{
          htmlInput: { min: attrDef.min, max: attrDef.max, step: attrDef.step },
          input: attrDef.unit ? { endAdornment: attrDef.unit } : undefined,
        }}
        onBlur={(e) => onChange(clamp(e.target.value))}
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

// Task-graph fields: the route is a task of the mission (see server taskGraph.js).
// Graph rules (cycles, two unordered tasks on one UAV) are validated by the server on
// load; here the UI only offers the OTHER routes, so a task can't depend on itself.
const TaskFields = ({ route, taskOptions, onChange, disabled }) => {
  const others = taskOptions.filter((o) => o.id !== route.task_id);
  const labelOf = (id) => others.find((o) => o.id === id)?.label ?? id;

  return (
    <Fragment>
      <TextField disabled label="Task ID" variant="standard" value={route.task_id ?? ''} />
      <Autocomplete
        freeSolo
        disabled={disabled}
        options={TASK_ACTION_SUGGESTIONS}
        inputValue={route.action ?? ''}
        onInputChange={(_, value) => onChange('action', value)}
        renderInput={(params) => <TextField {...params} label="Action" variant="standard" />}
      />
      <Autocomplete
        multiple
        disabled={disabled}
        options={others.map((o) => o.id)}
        value={route.depends_on ?? []}
        getOptionLabel={labelOf}
        onChange={(_, value) => onChange('depends_on', value)}
        renderInput={(params) => (
          <TextField
            {...params}
            label="Depends on"
            variant="standard"
            helperText="Starts once these tasks reach their last waypoint"
          />
        )}
      />
    </Fragment>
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

  return (
    <Accordion expanded={expand} onChange={() => setExpand(!expand)}>
      <AccordionSummary expandIcon={<ExpandMore />}>
        <Typography sx={{ width: '53%', flexShrink: 0 }}>Route Attributes</Typography>
      </AccordionSummary>
      <AccordionDetails className={classes.details}>
        {route.attributes &&
          attrDefs.map((attrDef) => (
            <div key={attrDef.id}>
              <Typography variant="subtitle1" className={classes.attribute}>
                {attrDef.name}
              </Typography>
              <AttributeField
                attrDef={attrDef}
                value={route.attributes[attrDef.id]}
                uavType={uavType}
                deviceId={deviceId}
                onChange={(value) => handleAttributeChange(attrDef.id, value)}
                disabled={NoEdit}
              />
            </div>
          ))}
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
}) => {
  const { classes } = useStyles();
  const dispatch = useDispatch();
  // Only re-render on id/name/category changes for the matched device - not on
  // every `lastUpdate` telemetry tick, which rewrites the whole `devices.items`
  // map reference every WS_STATE_INTERVAL_MS regardless of these fields.
  const matchedDevice = useSelector((state) => {
    const found = Object.values(state.devices.items).find((device) => device.name === route.uav);
    return found ? { id: found.id, name: found.name, category: found.category } : null;
  }, shallowEqual);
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
  const routeUAV = matchedDevice ? matchedDevice.id : null;
  const matchedCategory = matchedDevice?.category;

  useEffect(() => {
    if (NoEdit) return;
    if (!matchedCategory || route.uav_type === matchedCategory) return;
    dispatch(missionActions.updateRoute({ index, field: 'uav_type', value: matchedCategory }));
    // uav_type is derived, never persisted, so it's always unset right after a route
    // loads (LLM push, saved plan, file import). Only a genuinely new route (no
    // attributes yet) needs server defaults fetched - a loaded route already has
    // real attribute values that must not be treated as "nothing assigned yet".
    const hasAttributes = Object.keys(route.attributes || {}).length > 0;
    if (!hasAttributes) {
      dispatch(
        applyUavTypeDefaults({ routeIndex: index, uavType: matchedCategory, deviceId: routeUAV }),
      );
    }
  }, [NoEdit, matchedCategory, routeUAV, index, route.uav_type, route.attributes, dispatch]);

  const handleAddWaypoint = (index_route, index_wp) => {
    let center = map.getCenter();
    const mywp = { pos: [center.lat, center.lng, 5], action: {} };
    dispatch(
      missionActions.addWaypoint({ routeIndex: index_route, waypoint: mywp, insertAt: index_wp }),
    );
  };

  const handleRecordWp = (index_route) => {
    const positions = store.getState().session.positions;
    if (positions[routeUAV]) {
      let altitude = positions[routeUAV].altitude;
      if (positions[routeUAV].attributes?.home) {
        altitude = altitude - positions[routeUAV].attributes.home[2];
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
  };

  return (
    <Accordion expanded={!!isRouteOpen} onChange={handleChange_route}>
      <AccordionSummary expandIcon={<ExpandMore />} component="div">
        <Typography
          sx={{
            minWidth: '33%',
            mr: 1,
            flexShrink: 0,
            whiteSpace: 'nowrap',
            color: routeColor(routeColorKey(route, index)),
          }}
        >
          {(route.task_id ?? 'Rute ' + index) + (route.action ? ' · ' + route.action : '')}
        </Typography>
        <Typography sx={{ color: 'text.secondary' }}>
          {route.name + '- ' + route.uav}
          {route.depends_on?.length > 0 && ` ← ${route.depends_on.join(', ')}`}
        </Typography>
        {!NoEdit && (
          <>
            <IconButton
              sx={{ py: 0, pr: 2, flexShrink: 0, marginLeft: 'auto' }}
              onClick={(e) => {
                e.stopPropagation();
                setMenuAnchorEl(e.currentTarget);
              }}
            >
              <MoreVertIcon />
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
                <ListItemText>Duplicate route</ListItemText>
              </MenuItem>
              <Divider />
              <MenuItem dense onClick={() => handleMenuAction(() => handleRemoveRoute(index))}>
                <ListItemIcon>
                  <DeleteIcon fontSize="small" color="error" />
                </ListItemIcon>
                <ListItemText slotProps={{ primary: { color: 'error' } }}>
                  Delete route
                </ListItemText>
              </MenuItem>
            </Menu>
          </>
        )}
      </AccordionSummary>
      <AccordionDetails className={classes.details}>
        {isRouteOpen && (
          <Fragment>
            <TextField
              required
              disabled={NoEdit}
              label="Route Name"
              variant="standard"
              value={route.name || ''}
              onChange={(e) => handleRouteFieldChange('name', e.target.value)}
            />

            <TextField
              required
              disabled={NoEdit}
              label="UAV id"
              variant="standard"
              value={route.uav || 'uav_'}
              onChange={(e) => handleRouteFieldChange('uav', e.target.value)}
            />

            <SelectField
              emptyValue={null}
              disabled={NoEdit}
              value={route.uav_type || ''}
              onChange={(e) => handleRouteFieldChange('uav_type', e.target.value)}
              endpoint="/api/category"
              keyGetter={(it) => it}
              titleGetter={(it) => it}
              label={'Type UAV mission'}
              style={{ display: 'inline', width: '200px' }}
            />

            <TaskFields
              route={route}
              taskOptions={taskOptions}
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

            <Typography variant="subtitle1">Waypoints</Typography>
            {route.wp.map((waypoint, index_wp) => (
              <WaypointRouteList
                key={`wp-${index}-${index_wp}`}
                indexWp={index_wp}
                routeIndex={index}
                waypoint={waypoint}
                idleVel={idleVel}
                uavType={route.uav_type}
                deviceId={routeUAV}
                expanded={expanded}
                setExpanded={setExpanded}
                onAddWaypoint={handleAddWaypoint}
                NoEdit={NoEdit}
              />
            ))}

            {!NoEdit && (
              <Box sx={{ textAlign: 'center' }}>
                <Button
                  variant="contained"
                  size="large"
                  sx={{ width: '60%', flexShrink: 0 }}
                  style={{ marginTop: '15px' }}
                  onClick={() => handleAddWaypoint(index, -1)}
                >
                  Add Waypoint
                </Button>
                <Button
                  variant="contained"
                  color="secondary"
                  size="large"
                  disabled={routeUAV == null}
                  sx={{ width: '30%', flexShrink: 0 }}
                  style={{ marginTop: '15px' }}
                  onClick={() => handleRecordWp(index)}
                >
                  Record
                </Button>
              </Box>
            )}
          </Fragment>
        )}
      </AccordionDetails>
    </Accordion>
  );
};

export default RouteRoutesList;
