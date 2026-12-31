import { useEffect } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import { Box, Button, Typography } from '@mui/material';
import ErrorOutlineIcon from '@mui/icons-material/ErrorOutlined';

import {
  canAskRelief,
  coverageText,
  incidentText,
  openIncidents,
} from '../../common/util/supervisionRules';
import { supervisionActions } from '../../store';
import { deviceName, TaskOrders } from './OrderControls';
import { loadMissionStatus } from './supervisionRequests';

const IncidentLine = ({ incident, who }) => (
  <Typography
    variant="caption"
    color={incident.severity === 'critical' ? 'error' : 'warning.main'}
    sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}
  >
    <ErrorOutlineIcon sx={{ fontSize: 14 }} />
    {who ? `${who} · ${incidentText(incident)}` : incidentText(incident)}
  </Typography>
);

/** Under a task row: what is open on it and what can be done. */
export const TaskSupervision = ({ task }) => {
  const dispatch = useDispatch();
  const mission = useSelector((state) => state.activeMissions.items[task.missionId]);
  const incidents = useSelector((state) => state.supervision.incidents);
  const open = openIncidents(incidents, { taskId: task.id });
  const who = useSelector((state) => deviceName(state.devices.items, task.deviceId));
  const openDialog = (type) => () =>
    dispatch(supervisionActions.openDialog({ type, taskId: task.id }));

  return (
    <Box>
      {open.map((incident) => (
        <IncidentLine key={incident.code} incident={incident} />
      ))}
      {open.some((i) => i.code === 'OBSTACLE_BLOCKED') && (
        <Button size="small" variant="outlined" color="warning" onClick={openDialog('obstacle')}>
          {`Obstacle options for ${who}`}
        </Button>
      )}
      <TaskOrders task={task} />
      {canAskRelief(task, mission) && (
        <Button size="small" variant="outlined" onClick={openDialog('relief')}>
          {`Relieve ${who}`}
        </Button>
      )}
    </Box>
  );
};

/**
 * Under a mission row: its incidents and coverage. Reads the mission status while it is on screen, again when a task
 * moves on (coverage is computed on read; the incidents themselves arrive as Events).
 */
export const MissionSupervision = ({ mission, expanded = false }) => {
  const dispatch = useDispatch();
  const incidents = useSelector((state) => state.supervision.incidents);
  const coverage = useSelector((state) => state.supervision.coverage[mission.id]);
  const devices = useSelector((state) => state.devices.items);
  const progress = Object.values(mission.tasks)
    .map((t) => `${t.id}:${t.status}:${t.currentWp}`)
    .join();

  useEffect(() => {
    if (mission.status !== 'init') loadMissionStatus(mission.id, dispatch);
  }, [dispatch, mission.id, mission.status, progress]);

  // Expanded, each task row shows its own.
  const open = expanded ? [] : openIncidents(incidents, { missionId: mission.id });
  const line = coverageText(coverage);

  return (
    <Box sx={{ px: 2, pb: 0.5 }}>
      {open.map((incident) => (
        <IncidentLine
          key={`${incident.taskId}:${incident.code}`}
          incident={incident}
          who={deviceName(devices, mission.tasks[incident.taskId]?.deviceId)}
        />
      ))}
      {line && (
        <Typography variant="caption" color="text.secondary" sx={{ display: 'block' }}>
          {line}
        </Typography>
      )}
    </Box>
  );
};
