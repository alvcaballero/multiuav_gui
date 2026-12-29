import { memo, useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import { Box, Chip, IconButton, Paper, Tooltip, Typography } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import KeyboardArrowUpIcon from '@mui/icons-material/KeyboardArrowUp';
import KeyboardArrowDownIcon from '@mui/icons-material/KeyboardArrowDown';
import TerrainIcon from '@mui/icons-material/Terrain';
import BarChartIcon from '@mui/icons-material/BarChart';
import SpeedIcon from '@mui/icons-material/Speed';
import TimelineIcon from '@mui/icons-material/Timeline';
import MissionTimeline4D, { TimelineBarControls, useMission4DSchedule } from './MissionTimeline4D';
import { HAZARD } from '../../common/theme/palette';
import MissionElevation from './MissionElevation';
import MissionSpeedProfile from './MissionSpeedProfile';
import MissionStats, { computeMissionStats, formatDistance, formatTime } from './MissionStats';
import { DOCK_BAR_HEIGHT } from './missionDefaults';
import {
  MAX_ALTITUDE_AGL_M,
  highAltitudePoints,
  lowClearancePoints,
} from '../../common/util/elevationProfile';
import { buildSpeedProfile } from '../../common/util/speedProfile';
import { isSurfaceVehicleType } from '../devices/deviceIdentity';

const MIN_DOCK_HEIGHT = 180;
const COLLAPSE_THRESHOLD = 100;

// Doesn't read `positions` - memoized so MissionPage's 500ms position-tick
// re-render doesn't recompute stats/low-clearance summaries on every tick.
const MissionBottomDock = memo(
  ({ open, height, leftOffset = 460, onOpenChange, onHeightChange }) => {
    const theme = useTheme();
    const [activeTab, setActiveTab] = useState('elevation');
    const [dragging, setDragging] = useState(false);
    const dragCleanupRef = useRef(null);

    const missionRoutes = useSelector((state) => state.mission.route);
    const elevProfile = useSelector((state) => state.mission.elevation.profile);
    const routeSpeedMeta = useSelector((state) => state.mission.routeSpeedMeta);
    const surfaceFlagsJson = useSelector((state) => {
      const devices = Object.values(state.devices.items || {});
      return JSON.stringify(
        state.mission.route.map((rt) => {
          const dev = devices.find((d) => d?.name === rt?.uav);
          return isSurfaceVehicleType(dev?.platform?.vehicleType);
        }),
      );
    });
    const surfaceFlags = useMemo(() => JSON.parse(surfaceFlagsJson), [surfaceFlagsJson]);

    const schedule4d = useMission4DSchedule();
    const lowCount = useMemo(() => lowClearancePoints(elevProfile).length, [elevProfile]);
    const highCount = useMemo(() => highAltitudePoints(elevProfile).length, [elevProfile]);
    const stats = useMemo(
      () => computeMissionStats(missionRoutes, surfaceFlags),
      [missionRoutes, surfaceFlags],
    );
    const speedProfile = useMemo(
      () => buildSpeedProfile(missionRoutes, routeSpeedMeta),
      [missionRoutes, routeSpeedMeta],
    );
    const speedSummary = useMemo(() => {
      if (speedProfile.minSpeed === null || speedProfile.maxSpeed === null) return null;
      return speedProfile.minSpeed === speedProfile.maxSpeed
        ? `${speedProfile.minSpeed} m/s`
        : `${speedProfile.minSpeed}–${speedProfile.maxSpeed} m/s`;
    }, [speedProfile]);

    const statsSummary = useMemo(() => {
      if (!stats) return null;
      const tasksLabel = `${stats.totalRoutes} ${stats.totalRoutes === 1 ? 'task' : 'tasks'}`;
      return `${tasksLabel} · ${formatDistance(stats.totalDistance2D)} · ${formatTime(stats.totalTime)}`;
    }, [stats]);

    useEffect(
      () => () => {
        dragCleanupRef.current?.();
      },
      [],
    );

    const handleTabClick = (tab) => {
      if (open && activeTab === tab) {
        onOpenChange(false);
        return;
      }
      setActiveTab(tab);
      if (!open) {
        onOpenChange(true);
      }
    };

    const handleResizeMouseDown = useCallback(
      (e) => {
        e.preventDefault();
        const startY = e.clientY;
        const startHeight = open ? height : DOCK_BAR_HEIGHT;
        const navbarPx = parseInt(theme.dimensions.navbarHeight, 10) || 88;
        const maxHeight = Math.max(MIN_DOCK_HEIGHT, window.innerHeight - navbarPx - 120);

        setDragging(true);
        document.body.style.userSelect = 'none';
        document.body.style.cursor = 'ns-resize';

        const handleMouseMove = (moveEvent) => {
          const nextHeight = startHeight + (startY - moveEvent.clientY);
          if (nextHeight < COLLAPSE_THRESHOLD) {
            onOpenChange(false);
            return;
          }
          onOpenChange(true);
          onHeightChange(Math.min(maxHeight, Math.max(MIN_DOCK_HEIGHT, Math.round(nextHeight))));
        };

        const cleanup = () => {
          window.removeEventListener('mousemove', handleMouseMove);
          window.removeEventListener('mouseup', cleanup);
          document.body.style.userSelect = '';
          document.body.style.cursor = '';
          dragCleanupRef.current = null;
          setDragging(false);
        };

        dragCleanupRef.current = cleanup;
        window.addEventListener('mousemove', handleMouseMove);
        window.addEventListener('mouseup', cleanup);
      },
      [open, height, onOpenChange, onHeightChange, theme.dimensions.navbarHeight],
    );

    const currentHeight = open ? height : DOCK_BAR_HEIGHT;

    return (
      <Box
        sx={{
          position: 'fixed',
          right: 0,
          bottom: 0,
          width: `calc(100% - ${leftOffset}px)`,
          height: `${currentHeight}px`,
          zIndex: 3,
          display: 'flex',
          flexDirection: 'column',
          transition: dragging ? 'none' : 'width 0.2s ease',
        }}
      >
        {/* Top resize handle */}
        <Box
          onMouseDown={handleResizeMouseDown}
          title="Drag to resize"
          sx={{
            position: 'absolute',
            top: -3,
            left: 0,
            right: 0,
            height: 6,
            cursor: 'ns-resize',
            zIndex: 2,
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'center',
            '&:hover > div': {
              backgroundColor: 'primary.main',
              opacity: 0.7,
            },
          }}
        >
          <Box
            sx={{
              width: 36,
              height: 3,
              borderRadius: 2,
              backgroundColor: dragging ? 'primary.main' : 'divider',
              transition: 'background-color 0.15s',
            }}
          />
        </Box>

        <Paper
          square
          elevation={4}
          sx={{
            height: '100%',
            display: 'flex',
            flexDirection: 'column',
            borderTop: 1,
            borderColor: dragging ? 'primary.main' : 'divider',
          }}
        >
          {/* 36px dock summary bar */}
          <Box
            sx={{
              height: DOCK_BAR_HEIGHT,
              minHeight: DOCK_BAR_HEIGHT,
              px: 1.5,
              display: 'flex',
              alignItems: 'center',
              gap: 1,
              borderBottom: open ? 1 : 0,
              borderColor: 'divider',
              userSelect: 'none',
            }}
          >
            <Box
              role="button"
              tabIndex={0}
              onClick={() => handleTabClick('elevation')}
              onKeyDown={(e) => {
                if (e.key === 'Enter' || e.key === ' ') {
                  e.preventDefault();
                  handleTabClick('elevation');
                }
              }}
              sx={{
                height: '100%',
                px: 1,
                display: 'flex',
                alignItems: 'center',
                gap: 0.75,
                cursor: 'pointer',
                borderBottom: 2,
                borderColor: open && activeTab === 'elevation' ? 'primary.main' : 'transparent',
                color: open && activeTab === 'elevation' ? 'primary.main' : 'text.primary',
                '&:hover': { backgroundColor: 'action.hover' },
              }}
            >
              <TerrainIcon fontSize="small" />
              <Typography
                variant="body2"
                sx={{ fontWeight: open && activeTab === 'elevation' ? 600 : 500 }}
              >
                Elevation
              </Typography>
              {lowCount > 0 && (
                <Chip
                  size="small"
                  color="error"
                  label={`⚠ ${lowCount} low clearance`}
                  sx={{ height: 22, fontSize: '0.75rem', cursor: 'pointer' }}
                />
              )}
              {highCount > 0 && (
                <Chip
                  size="small"
                  color="warning"
                  label={`⚠ ${highCount} > ${MAX_ALTITUDE_AGL_M} m AGL`}
                  sx={{ height: 22, fontSize: '0.75rem', cursor: 'pointer' }}
                />
              )}
            </Box>

            <Box
              role="button"
              tabIndex={0}
              onClick={() => handleTabClick('speed')}
              onKeyDown={(e) => {
                if (e.key === 'Enter' || e.key === ' ') {
                  e.preventDefault();
                  handleTabClick('speed');
                }
              }}
              sx={{
                height: '100%',
                px: 1,
                display: 'flex',
                alignItems: 'center',
                gap: 0.75,
                cursor: 'pointer',
                borderBottom: 2,
                borderColor: open && activeTab === 'speed' ? 'primary.main' : 'transparent',
                color: open && activeTab === 'speed' ? 'primary.main' : 'text.primary',
                '&:hover': { backgroundColor: 'action.hover' },
              }}
            >
              <SpeedIcon fontSize="small" />
              <Typography
                variant="body2"
                sx={{ fontWeight: open && activeTab === 'speed' ? 600 : 500 }}
              >
                Speed
              </Typography>
              {speedProfile.invalidPoints.length > 0 ? (
                <Chip
                  size="small"
                  color="error"
                  label={`⚠ ${speedProfile.invalidPoints.length} invalid`}
                  sx={{ height: 22, fontSize: '0.75rem', cursor: 'pointer' }}
                />
              ) : (
                speedSummary && (
                  <Chip
                    size="small"
                    variant="outlined"
                    label={speedSummary}
                    sx={{ height: 22, fontSize: '0.75rem', cursor: 'pointer' }}
                  />
                )
              )}
            </Box>

            <Box
              role="button"
              tabIndex={0}
              onClick={() => handleTabClick('stats')}
              onKeyDown={(e) => {
                if (e.key === 'Enter' || e.key === ' ') {
                  e.preventDefault();
                  handleTabClick('stats');
                }
              }}
              sx={{
                height: '100%',
                px: 1,
                display: 'flex',
                alignItems: 'center',
                gap: 0.75,
                cursor: 'pointer',
                borderBottom: 2,
                borderColor: open && activeTab === 'stats' ? 'primary.main' : 'transparent',
                color: open && activeTab === 'stats' ? 'primary.main' : 'text.primary',
                '&:hover': { backgroundColor: 'action.hover' },
              }}
            >
              <BarChartIcon fontSize="small" />
              <Typography
                variant="body2"
                sx={{ fontWeight: open && activeTab === 'stats' ? 600 : 500 }}
              >
                Statistics
              </Typography>
              {statsSummary && (
                <Chip
                  size="small"
                  variant="outlined"
                  label={statsSummary}
                  sx={{ height: 22, fontSize: '0.75rem', cursor: 'pointer' }}
                />
              )}
            </Box>

            <Box
              role="button"
              tabIndex={0}
              onClick={() => handleTabClick('timeline')}
              onKeyDown={(e) => {
                if (e.key === 'Enter' || e.key === ' ') {
                  e.preventDefault();
                  handleTabClick('timeline');
                }
              }}
              sx={{
                height: '100%',
                px: 1,
                display: 'flex',
                alignItems: 'center',
                gap: 0.75,
                cursor: 'pointer',
                borderBottom: 2,
                borderColor: open && activeTab === 'timeline' ? 'primary.main' : 'transparent',
                color: open && activeTab === 'timeline' ? 'primary.main' : 'text.primary',
                '&:hover': { backgroundColor: 'action.hover' },
              }}
            >
              <TimelineIcon fontSize="small" />
              <Typography
                variant="body2"
                sx={{ fontWeight: open && activeTab === 'timeline' ? 600 : 500 }}
              >
                Timeline 4D
              </Typography>
              {schedule4d.dangerCount > 0 ? (
                <Chip
                  size="small"
                  label={`⚠ ${schedule4d.dangerCount} conflict${schedule4d.dangerCount === 1 ? '' : 's'}`}
                  sx={{ height: 22, fontSize: '0.75rem', color: '#fff', bgcolor: HAZARD.danger }}
                />
              ) : schedule4d.cautionCount > 0 ? (
                <Chip
                  size="small"
                  label={`min ${schedule4d.overallMinDist?.toFixed(0)} m`}
                  sx={{ height: 22, fontSize: '0.75rem', bgcolor: HAZARD.caution }}
                />
              ) : (
                schedule4d.hasConcurrentDrones && (
                  <Chip
                    size="small"
                    variant="outlined"
                    label={`clear · min ${schedule4d.overallMinDist?.toFixed(0)} m`}
                    sx={{ height: 22, fontSize: '0.75rem', borderColor: HAZARD.clear }}
                  />
                )
              )}
              <TimelineBarControls schedule={schedule4d} />
            </Box>

            <Tooltip title={open ? 'Collapse panel' : 'Expand panel'}>
              <IconButton
                size="small"
                onClick={() => onOpenChange(!open)}
                sx={{ ml: 'auto' }}
                aria-label={open ? 'Collapse panel' : 'Expand panel'}
              >
                {open ? (
                  <KeyboardArrowDownIcon fontSize="small" />
                ) : (
                  <KeyboardArrowUpIcon fontSize="small" />
                )}
              </IconButton>
            </Tooltip>
          </Box>

          {/* Keep both children mounted so elevation profile stays up to date for the collapsed badge */}
          <Box
            sx={{
              flex: 1,
              overflow: 'hidden',
              display: open ? 'flex' : 'none',
              flexDirection: 'column',
            }}
          >
            <Box
              sx={{
                flex: 1,
                overflow: 'hidden',
                display: activeTab === 'stats' ? 'flex' : 'none',
                flexDirection: 'column',
              }}
            >
              <MissionStats />
            </Box>
            <Box
              sx={{
                flex: 1,
                overflow: 'hidden',
                display: activeTab === 'speed' ? 'flex' : 'none',
                flexDirection: 'column',
              }}
            >
              <MissionSpeedProfile active={open && activeTab === 'speed'} />
            </Box>
            <Box
              sx={{
                flex: 1,
                overflow: 'hidden',
                display: activeTab === 'timeline' ? 'flex' : 'none',
                flexDirection: 'column',
              }}
            >
              <MissionTimeline4D />
            </Box>
            <Box
              sx={{
                flex: 1,
                overflow: 'hidden',
                display: activeTab === 'elevation' ? 'flex' : 'none',
                flexDirection: 'column',
              }}
            >
              <MissionElevation active={open && activeTab === 'elevation'} />
            </Box>
          </Box>
        </Paper>
      </Box>
    );
  },
);

export default MissionBottomDock;
