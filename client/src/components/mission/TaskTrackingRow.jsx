import { useSelector } from 'react-redux';
import { Box, Chip, LinearProgress, Tooltip, Typography } from '@mui/material';
import WarningAmberIcon from '@mui/icons-material/WarningAmber';
import {
  effectiveTaskStyle,
  isTaskBlocked,
  isTaskHeld,
  TASK_ANOMALY_LABEL,
} from '../../common/util/styles/missionStatus';
import { useSecondsLeft } from '../../common/util/useSecondsLeft';
import TakeoffControls from './TakeoffControls';
import { TaskSupervision } from './TaskSupervision';

const DONE = ['complete', 'end'];

// Tasks converted from a legacy route carry this generic action: not worth showing.
const LEGACY_ACTION = 'ROUTE';

// Live tracking row for one task: key, device, WP progress, anomalies and status chip.
// Shared by MissionTrackingPanel (active missions list) and MissionDetailPopover.
// `task` comes from state.activeMissions[missionId].tasks (WebSocket-fed).
const TaskTrackingRow = ({ task, devicesMap }) => {
  const device = Object.values(devicesMap).find((d) => d.id === task.deviceId);
  const deviceName = device?.name ?? (task.deviceId != null ? `UAV ${task.deviceId}` : 'no device');
  const title = task.taskKey ? `${task.taskKey} · ${deviceName}` : deviceName;
  const pct = task.totalWp > 0 ? Math.round((task.currentWp / task.totalWp) * 100) : 0;
  const isLinkLost = device?.status === 'offline' && ['commanded', 'running'].includes(task.status);
  const anomalies = [
    ...(isLinkLost && !task.anomalies?.includes('LINK_LOST') ? ['LINK_LOST'] : []),
    ...(task.anomalies ?? []),
  ];
  const hasAnomaly = anomalies.length > 0;
  const anomalyText = anomalies.map((a) => TASK_ANOMALY_LABEL[a] ?? a).join(' · ');
  const showEstimate =
    task.wpEstimate !== null && task.wpEstimate !== undefined && task.wpEstimate !== task.currentWp;
  const isBlocked = isTaskBlocked(task);
  const isHeld = isTaskHeld(task);
  const siblings = useSelector((state) => state.activeMissions.items[task.missionId]?.tasks);
  // Only the dependencies still to be done.
  const waitingFor =
    task.status === 'init' && !isBlocked
      ? (task.dependsOn ?? []).filter(
          (key) =>
            !Object.values(siblings ?? {}).some(
              (t) => t.taskKey === key && DONE.includes(t.status),
            ),
        )
      : [];
  const style = effectiveTaskStyle(task, {
    linkLost: isLinkLost,
    paused: task.controlState === 'paused',
  });
  const secondsLeft = useSecondsLeft(
    isHeld && task.waitState === 'countdown' ? task.takeoffAt : null,
  );

  return (
    <Box sx={{ px: 2, py: 0.5 }}>
      <Box
        sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', mb: 0.25 }}
      >
        <Box sx={{ display: 'flex', alignItems: 'center', flex: 1, minWidth: 0 }}>
          {hasAnomaly && (
            <Tooltip title={anomalyText} placement="top" arrow>
              <WarningAmberIcon
                sx={{ fontSize: 14, color: 'warning.main', mr: 0.5, flexShrink: 0 }}
              />
            </Tooltip>
          )}
          <Typography variant="caption" noWrap>
            {title}
          </Typography>
          {task.action && task.action !== LEGACY_ACTION && (
            <Typography variant="caption" color="text.secondary" noWrap sx={{ ml: 0.5 }}>
              {task.action}
            </Typography>
          )}
        </Box>
        <Box sx={{ display: 'flex', alignItems: 'center', flexShrink: 0, ml: 1 }}>
          <Typography variant="caption" color="text.secondary" sx={{ whiteSpace: 'nowrap' }}>
            {task.currentWp}/{task.totalWp} WP
          </Typography>
          {showEstimate && (
            <Tooltip title={`Time estimate: WP ${task.wpEstimate}`} placement="top" arrow>
              <Typography
                variant="caption"
                color="warning.main"
                sx={{ ml: 0.5, whiteSpace: 'nowrap' }}
              >
                (~{task.wpEstimate})
              </Typography>
            </Tooltip>
          )}
          <Chip
            label={secondsLeft != null ? `Takeoff in ${secondsLeft} s` : style.label}
            size="small"
            sx={{
              ml: 1,
              height: 18,
              fontSize: '0.6rem',
              ...style.sx,
            }}
          />
        </Box>
      </Box>
      {waitingFor.length > 0 && (
        <Typography variant="caption" color="text.secondary" sx={{ display: 'block' }}>
          waits for {waitingFor.join(', ')}
        </Typography>
      )}
      {isHeld && <TakeoffControls task={task} />}
      {!isHeld && task.errorMessage && (
        <Tooltip title={task.errorMessage} placement="top" arrow>
          <Typography
            variant="caption"
            noWrap
            color={task.status === 'error' ? 'error' : 'warning.main'}
            sx={{ display: 'block' }}
          >
            {task.errorMessage}
          </Typography>
        </Tooltip>
      )}
      <LinearProgress
        variant="determinate"
        value={pct}
        color={
          task.status === 'complete'
            ? 'success'
            : hasAnomaly || isBlocked || isHeld
              ? 'warning'
              : 'primary'
        }
        sx={{ height: 4, borderRadius: 2 }}
      />
      <TaskSupervision task={task} />
    </Box>
  );
};

export default TaskTrackingRow;
