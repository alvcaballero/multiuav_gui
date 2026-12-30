import { useSelector } from 'react-redux';
import { Box, Paper, Typography } from '@mui/material';

import { isTaskHeld } from '../../common/util/styles/missionStatus';
import TakeoffControls from './TakeoffControls';

const OFFERED = ['ready', 'countdown'];

// Floating over every page: the takeoffs that wait for the operator, or are about to happen on their own.
const TakeoffPanel = () => {
  const missions = useSelector((state) => state.activeMissions.items);
  const devices = useSelector((state) => state.devices.items);
  const tasks = Object.values(missions)
    .filter((mission) => mission.status === 'running')
    .flatMap((mission) => Object.values(mission.tasks))
    .filter((task) => isTaskHeld(task) && OFFERED.includes(task.waitState));

  if (tasks.length === 0) return null;

  return (
    <Box
      role="region"
      aria-label="Pending takeoffs"
      sx={(theme) => ({
        position: 'fixed',
        top: theme.spacing(8),
        left: '50%',
        transform: 'translateX(-50%)',
        zIndex: theme.zIndex.snackbar,
        width: `min(400px, calc(100vw - ${theme.spacing(2)}))`,
        maxHeight: '60vh',
        overflowY: 'auto',
        display: 'flex',
        flexDirection: 'column',
        gap: 1,
      })}
    >
      {tasks.map((task) => (
        <Paper
          key={task.id}
          elevation={8}
          sx={{ p: 1.5, borderLeft: 4, borderColor: 'warning.main' }}
        >
          <Typography variant="subtitle2">
            {`${devices[task.deviceId]?.name ?? `UAV ${task.deviceId}`} · task ${task.taskKey}`}
          </Typography>
          <TakeoffControls task={task} />
        </Paper>
      ))}
    </Box>
  );
};

export default TakeoffPanel;
