import React from 'react';
import { useSelector, useDispatch } from 'react-redux';
import { Box, Chip, Collapse, List, ListItemButton, ListItemText, Typography } from '@mui/material';
import { activeMissionsActions } from '../../store';
import { missionStyle } from '../../common/util/styles/missionStatus';
import { useShowMissionPlan } from './useShowMissionPlan';
import TaskTrackingRow from './TaskTrackingRow';
import WaitingMission from './WaitingMission';
import { MissionOrders } from './OrderControls';
import { MissionSupervision } from './TaskSupervision';

// One mission row, extracted (like TaskTrackingRow) so it only re-renders
// when its own mission/selection data changes, not on every telemetry tick
// that touches a sibling mission in the list.
const MissionTrackingRow = React.memo(({ mission, isSelected, devicesMap, onSelect }) => {
  const tasks = Object.values(mission.tasks);

  return (
    <Box>
      <ListItemButton selected={isSelected} onClick={() => onSelect(mission)} sx={{ py: 0.75 }}>
        <ListItemText
          primary={
            <Typography variant="body2" noWrap fontWeight={isSelected ? 600 : 400}>
              {mission.name}
            </Typography>
          }
          secondary={
            <Typography variant="caption" color="text.secondary">
              {new Date(mission.initTime).toLocaleTimeString()}
            </Typography>
          }
        />
        <Chip
          label={missionStyle(mission.status).label}
          size="small"
          sx={{
            ml: 1,
            ...missionStyle(mission.status).sx,
          }}
        />
      </ListItemButton>

      {mission.status === 'init' && <WaitingMission mission={mission} />}
      <MissionOrders mission={mission} />
      <MissionSupervision mission={mission} expanded={isSelected} />
      {mission.errorMessage && (
        <Typography variant="caption" color="error" sx={{ px: 2, pb: 0.5, display: 'block' }}>
          {mission.errorMessage}
        </Typography>
      )}

      <Collapse in={isSelected} unmountOnExit>
        <Box sx={{ bgcolor: 'action.hover', pb: 0.5 }}>
          {tasks.length === 0 ? (
            <Typography
              variant="caption"
              sx={{ px: 2, py: 0.5, display: 'block' }}
              color="text.secondary"
            >
              No tasks yet
            </Typography>
          ) : (
            tasks.map((t) => <TaskTrackingRow key={t.id} task={t} devicesMap={devicesMap} />)
          )}
        </Box>
      </Collapse>
    </Box>
  );
});

const MissionTrackingPanel = () => {
  const dispatch = useDispatch();
  const { items, selectedMissionId } = useSelector((state) => state.activeMissions);
  const devicesMap = useSelector((state) => state.devices.items);
  const { showMissionPlan, discardDialog } = useShowMissionPlan();

  const missions = Object.values(items);

  const handleSelect = (mission) => {
    // Already selected: just collapse, don't reload
    if (selectedMissionId === mission.id) dispatch(activeMissionsActions.selectMission(null));
    else showMissionPlan(mission);
  };

  if (missions.length === 0) {
    return (
      <Box sx={{ px: 2, py: 1 }}>
        <Typography variant="caption" color="text.secondary">
          No active missions
        </Typography>
      </Box>
    );
  }

  return (
    <List dense disablePadding>
      {missions.map((mission) => (
        <MissionTrackingRow
          key={mission.id}
          mission={mission}
          isSelected={selectedMissionId === mission.id}
          devicesMap={devicesMap}
          onSelect={handleSelect}
        />
      ))}
      {discardDialog}
    </List>
  );
};

export default MissionTrackingPanel;
