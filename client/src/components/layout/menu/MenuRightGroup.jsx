import { memo } from 'react';
import { Badge, Box, Button, IconButton, Tooltip } from '@mui/material';

import FileUploadIcon from '@mui/icons-material/FileUpload';
import SendIcon from '@mui/icons-material/Send';
import PauseIcon from '@mui/icons-material/Pause';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import StopIcon from '@mui/icons-material/Stop';
import RouteIcon from '@mui/icons-material/Route';
import ModeEditIcon from '@mui/icons-material/ModeEdit';
import MapIcon from '@mui/icons-material/Map';
import ViewInArIcon from '@mui/icons-material/ViewInAr';
import AssignmentIcon from '@mui/icons-material/Assignment';
import NotificationsIcon from '@mui/icons-material/Notifications';
import ScheduleIcon from '@mui/icons-material/Schedule';
import RocketLaunchIcon from '@mui/icons-material/RocketLaunch';
import EventIcon from '@mui/icons-material/Event';

const MenuRightGroup = ({
  classes,
  is3D,
  hasMission,
  loadingMission,
  canPause,
  canResume,
  canAbort,
  unseenErrorsCount,
  unseenMissionsCount,
  waitingCount,
  onLoadMission,
  commandBlocked,
  onShowPlan,
  onRequestFly,
  screenBlocked,
  onRequestLaunch,
  onSchedule,
  onNavigateSchedules,
  onPauseMission,
  onResumeMission,
  onAbortMission,
  onNavigatePlanning,
  onNavigateMission,
  onToggleView,
  onOpenActiveMissions,
  onOpenEvents,
}) => (
  <div className={classes.rightGroup}>
    <Tooltip title="Load plan to UAVs" placement="bottom">
      <span>
        <Button
          className={classes.loadBtn}
          startIcon={<FileUploadIcon sx={{ fontSize: 14 }} />}
          onClick={onLoadMission}
          disabled={!hasMission || loadingMission}
          variant="outlined"
        >
          {loadingMission ? 'Loading…' : 'Load'}
        </Button>
      </span>
    </Tooltip>

    <Tooltip title={commandBlocked ?? 'Command mission — Fly!'} placement="bottom">
      <span>
        <Button
          className={classes.flyBtn}
          startIcon={<SendIcon sx={{ fontSize: 13 }} />}
          onClick={onRequestFly}
          disabled={commandBlocked != null}
        >
          Fly!
        </Button>
      </span>
    </Tooltip>

    {onShowPlan && (
      <Tooltip title={`${commandBlocked}. Show the loaded mission's plan`} placement="bottom">
        <Button className={classes.toggleBtn} onClick={onShowPlan}>
          Show plan
        </Button>
      </Tooltip>
    )}

    <div className={classes.vDivider} />

    <Tooltip title="Pause every robot of the selected mission" placement="bottom">
      <span>
        <IconButton
          aria-label="Pause mission"
          className={classes.pauseBtn}
          size="small"
          onClick={onPauseMission}
          disabled={!canPause}
        >
          <PauseIcon sx={{ fontSize: 17 }} />
        </IconButton>
      </span>
    </Tooltip>

    <Tooltip title="Resume every robot of the selected mission" placement="bottom">
      <span>
        <IconButton
          aria-label="Resume mission"
          className={classes.resumeBtn}
          size="small"
          onClick={onResumeMission}
          disabled={!canResume}
        >
          <PlayArrowIcon sx={{ fontSize: 17 }} />
        </IconButton>
      </span>
    </Tooltip>

    <Tooltip title="Abort the selected mission (asks first)" placement="bottom">
      <span>
        <IconButton
          aria-label="Abort mission"
          className={classes.stopBtn}
          size="small"
          onClick={onAbortMission}
          disabled={!canAbort}
        >
          <StopIcon sx={{ fontSize: 17 }} />
        </IconButton>
      </span>
    </Tooltip>

    <div className={classes.vDivider} />

    {/* Apart from Load and Fly!: Launch does both at once, on the plan on screen */}
    <Tooltip title={screenBlocked ?? 'Schedule a takeoff of this plan'} placement="bottom">
      <span>
        <IconButton
          aria-label="Schedule takeoff"
          className={classes.iconBtn}
          size="small"
          onClick={onSchedule}
          disabled={screenBlocked != null}
        >
          <ScheduleIcon sx={{ fontSize: 17 }} />
        </IconButton>
      </span>
    </Tooltip>

    <Tooltip title={screenBlocked ?? 'Launch: load AND take off now'} placement="bottom">
      <span>
        <Button
          variant="outlined"
          color="warning"
          sx={{ height: 24, fontSize: 11, fontWeight: 600, textTransform: 'none', px: 1 }}
          startIcon={<RocketLaunchIcon sx={{ fontSize: 13 }} />}
          onClick={onRequestLaunch}
          disabled={screenBlocked != null}
        >
          Launch
        </Button>
      </span>
    </Tooltip>

    <div className={classes.vDivider} />

    <Tooltip title="Schedules" placement="bottom">
      <IconButton
        aria-label="Schedules"
        className={classes.iconBtn}
        size="small"
        onClick={onNavigateSchedules}
      >
        <EventIcon sx={{ fontSize: 17 }} />
      </IconButton>
    </Tooltip>

    <Tooltip title="Planning" placement="bottom">
      <IconButton className={classes.iconBtn} size="small" onClick={onNavigatePlanning}>
        <RouteIcon sx={{ fontSize: 17 }} />
      </IconButton>
    </Tooltip>

    <Tooltip title="Edit plan" placement="bottom">
      <IconButton className={classes.iconBtn} size="small" onClick={onNavigateMission}>
        <ModeEditIcon sx={{ fontSize: 17 }} />
      </IconButton>
    </Tooltip>

    <Tooltip title={is3D ? 'Switch to 2D map' : 'Switch to 3D view'} placement="bottom">
      <Button
        className={classes.toggleBtn}
        startIcon={
          is3D ? <MapIcon sx={{ fontSize: 13 }} /> : <ViewInArIcon sx={{ fontSize: 13 }} />
        }
        onClick={onToggleView}
      >
        {is3D ? '2D' : '3D'}
      </Button>
    </Tooltip>

    <div className={classes.vDivider} />

    <Tooltip
      title={
        waitingCount
          ? `${waitingCount} waiting for your confirmation`
          : unseenMissionsCount
            ? `${unseenMissionsCount} new mission(s)`
            : 'Active missions'
      }
      placement="bottom"
    >
      <IconButton
        className={classes.iconBtn}
        size="small"
        onClick={onOpenActiveMissions}
        sx={{ position: 'relative' }}
      >
        <Badge
          badgeContent={waitingCount}
          color="warning"
          sx={{ '& .MuiBadge-badge': { height: 13, minWidth: 13, fontSize: 9, px: '3px' } }}
        >
          <AssignmentIcon sx={{ fontSize: 17 }} />
        </Badge>
        {waitingCount === 0 && unseenMissionsCount > 0 && (
          <Box
            sx={{
              position: 'absolute',
              top: 3,
              right: 3,
              width: 7,
              height: 7,
              borderRadius: '50%',
              backgroundColor: 'toolbar.badge',
              // Cut out of the icon by a ring of the bar's own colour.
              border: '1.5px solid',
              borderColor: 'toolbar.bottom',
            }}
          />
        )}
      </IconButton>
    </Tooltip>

    <Tooltip
      title={unseenErrorsCount ? `${unseenErrorsCount} new error(s)` : 'Events log'}
      placement="bottom"
    >
      <IconButton
        className={classes.iconBtn}
        size="small"
        onClick={onOpenEvents}
        sx={{ position: 'relative' }}
      >
        <NotificationsIcon sx={{ fontSize: 17 }} />
        {unseenErrorsCount > 0 && (
          <Box
            sx={{
              position: 'absolute',
              top: 3,
              right: 3,
              width: 7,
              height: 7,
              borderRadius: '50%',
              backgroundColor: 'toolbar.badge',
              // Cut out of the icon by a ring of the bar's own colour.
              border: '1.5px solid',
              borderColor: 'toolbar.bottom',
            }}
          />
        )}
      </IconButton>
    </Tooltip>
  </div>
);

export default memo(MenuRightGroup);
