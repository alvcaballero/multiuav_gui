import { Fragment, useEffect, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';

import { Box, Button, Stack, TextField } from '@mui/material';

import { missionActions } from '../../store';
import RouteRoutesList from './RouteRouteList';
import MissionValidation from './MissionValidation';

const RoutesList = ({ mission: missionProp, setScrool, NoEdit = false, coordMode = 'latlon' }) => {
  const dispatch = useDispatch();

  // Read from Redux (live editor) unless a mission is supplied via props (e.g. read-only reports)
  const reduxMission = useSelector((state) => state.mission);
  const mission = missionProp ?? reduxMission;
  const selectwp = useSelector((state) => state.mission.selectpoint);

  const [expanded, setExpanded] = useState(null);

  const hasMission = mission.route.length > 0;
  // What each route can depend on: the other routes, by their task id.
  const taskOptions = mission.route.map((r) => ({
    id: r.task_id,
    label: `${r.task_id} · ${r.name || 'unnamed'} · ${r.uav || 'no UAV'}`,
  }));

  useEffect(() => {
    if (selectwp.id >= 0) {
      setExpanded(`r${selectwp.route_id}-wp${selectwp.id}`);
      setScrool(500 + selectwp.route_id * 50 + selectwp.id * 50);
    }
  }, [selectwp, setScrool]);

  const handleCreateNewMission = () => {
    dispatch(missionActions.createNewMission({ name: 'new Mission' }));
    dispatch(missionActions.addRoute());
  };

  const handleAddNewRoute = () => {
    dispatch(missionActions.addRoute());
  };

  const handleNameChange = (event) => {
    dispatch(missionActions.updateName(event.target.value));
  };

  const handleDescriptionChange = (event) => {
    dispatch(missionActions.updateDescription(event.target.value));
  };

  return (
    <Fragment>
      {!hasMission ? (
        !NoEdit && (
          <Box sx={{ p: 1.5 }}>
            <Button variant="contained" fullWidth onClick={handleCreateNewMission}>
              Create New Mission
            </Button>
          </Box>
        )
      ) : (
        <Stack spacing={1.25} sx={{ p: 1.5 }}>
          <TextField
            required
            fullWidth
            size="small"
            variant="outlined"
            disabled={NoEdit}
            label="Mission Name"
            value={mission.name || ''}
            onChange={handleNameChange}
          />
          <TextField
            required
            fullWidth
            size="small"
            variant="outlined"
            disabled={NoEdit}
            label="Mission Description"
            value={mission.description || ''}
            onChange={handleDescriptionChange}
          />
          {mission.route.map((item_route, index) => (
            <RouteRoutesList
              key={'fragment-route-' + item_route.id}
              index={index}
              route={item_route}
              taskOptions={taskOptions}
              expanded={expanded}
              setExpanded={setExpanded}
              NoEdit={NoEdit}
              coordMode={coordMode}
            />
          ))}
          {!NoEdit && (
            <Stack spacing={1} sx={{ pt: 0.5 }}>
              <Button variant="contained" fullWidth onClick={handleAddNewRoute}>
                Add new Route
              </Button>
              <MissionValidation
                mission={mission}
                onSelect={(routeIndex, wp) =>
                  setExpanded(wp != null ? `r${routeIndex}-wp${wp}` : `r${routeIndex}`)
                }
              />
            </Stack>
          )}
        </Stack>
      )}
    </Fragment>
  );
};

export default RoutesList;
