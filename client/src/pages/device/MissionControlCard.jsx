import { Button, LinearProgress, Paper, Typography } from '@mui/material';
import { makeStyles } from 'tss-react/mui';
import dayjs from 'dayjs';
import {
  effectiveTaskStyle,
  isTaskHeld,
  TASK_ANOMALY_LABEL,
} from '../../common/util/styles/missionStatus';
import TakeoffControls from '../../components/mission/TakeoffControls';

const useStyles = makeStyles()((theme) => ({
  root: {
    padding: theme.spacing(1.5, 1.75),
    display: 'flex',
    flexDirection: 'column',
    gap: theme.spacing(1.25),
    fontVariantNumeric: 'tabular-nums',
  },
  row: {
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'space-between',
    gap: theme.spacing(1),
  },
  tag: {
    fontSize: 11,
    fontWeight: 600,
    padding: '2px 8px',
    borderRadius: 4,
  },
  progress: {
    height: 6,
    '& .MuiLinearProgress-bar': { transition: 'transform .8s' },
  },
  buttons: {
    display: 'grid',
    gridTemplateColumns: 'repeat(3, minmax(0, 1fr))',
    gap: theme.spacing(1),
  },
}));

const MissionControlCard = ({ mission, task, paused, linkLost = false, actions }) => {
  const { classes } = useStyles();
  const isLinkLost = linkLost || Boolean(task.anomalies?.includes('LINK_LOST'));
  const style = effectiveTaskStyle(task, { paused, linkLost: isLinkLost });
  const total = task.totalWp ?? 0;
  const current = Math.min(task.currentWp ?? 0, total);
  const percent = total ? Math.round((current / total) * 100) : 0;
  const active = (task.status === 'running' || paused) && !isLinkLost;
  const anomalyMessages = [
    ...(isLinkLost && !task.anomalies?.includes('LINK_LOST') ? ['LINK_LOST'] : []),
    ...(task.anomalies ?? []),
  ].map((code) => TASK_ANOMALY_LABEL[code] ?? code);

  return (
    <Paper variant="outlined" square className={classes.root}>
      <div className={classes.row}>
        <Typography variant="overline" color="primary" sx={{ lineHeight: 1.2 }}>
          Mission
        </Typography>
        <span className={classes.tag} style={style.sx}>
          {style.label}
        </span>
      </div>
      <div>
        <Typography variant="h6" sx={{ lineHeight: 1.2 }}>
          {mission.name || `Mission ${mission.id}`}
        </Typography>
        <Typography variant="caption" color="textSecondary">
          {[
            `#${mission.id}`,
            `task ${task.taskKey ?? task.id}${task.action ? ` · ${task.action}` : ''}`,
            mission.initTime && `started ${dayjs(mission.initTime).format('HH:mm')}`,
          ]
            .filter(Boolean)
            .join(' · ')}
        </Typography>
      </div>
      {anomalyMessages.length > 0 && (
        <Typography variant="caption" color="warning.main">
          {anomalyMessages.join(' · ')}
        </Typography>
      )}
      {isTaskHeld(task) && <TakeoffControls task={task} />}
      <div>
        <div className={classes.row}>
          <Typography variant="body2">
            {total ? `WP ${current} / ${total}` : 'No waypoint data'}
          </Typography>
          <Typography variant="body2" color="textSecondary">{`${percent}%`}</Typography>
        </div>
        <LinearProgress
          variant="determinate"
          value={percent}
          color={anomalyMessages.length > 0 ? 'warning' : 'primary'}
          className={classes.progress}
        />
      </div>
      <div className={classes.buttons}>
        <Button
          variant="outlined"
          disabled={!active || !(paused ? actions.resume : actions.pause)}
          onClick={paused ? actions.resume : actions.pause}
        >
          {paused ? 'Resume' : 'Pause'}
        </Button>
        <Button
          variant="outlined"
          color="inherit"
          disabled={!active || !actions.stop}
          onClick={actions.stop}
        >
          Stop
        </Button>
        <Button
          variant="contained"
          color="error"
          disabled={!active || !actions.abort}
          onClick={actions.abort}
        >
          Abort
        </Button>
      </div>
    </Paper>
  );
};

export default MissionControlCard;
