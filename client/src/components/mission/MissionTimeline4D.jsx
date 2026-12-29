import { memo, useCallback, useEffect, useMemo, useRef } from 'react';
import { useDispatch, useSelector, useStore } from 'react-redux';
import { Box, Chip, IconButton, MenuItem, Select, Tooltip, Typography } from '@mui/material';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import PauseIcon from '@mui/icons-material/Pause';
import StopIcon from '@mui/icons-material/Stop';
import CenterFocusStrongIcon from '@mui/icons-material/CenterFocusStrong';

import { missionActions } from '../../store';
import { map } from '../../map/core/mapInstance';
import { LatLon2XYZ } from '../../scene3d/core/conversion';
import { HAZARD } from '../../common/theme/palette';
import { buildMission4DSchedule } from '../../common/util/mission4dSim';
import {
  seekMissionSim,
  setMissionSimDuration,
  setMissionSimFocusRoute,
  setMissionSimFollow,
  setMissionSimSpeed,
  stopMissionSim,
  togglePlayMissionSim,
  useMissionSimScenePoints,
  useMissionSimState,
} from '../../common/util/missionSimStore';

const LABEL_W = 120;
const SPEEDS = [1, 2, 5, 10];

export const formatSimTime = (sec) => {
  const s = Math.max(0, Number(sec) || 0);
  const m = Math.floor(s / 60);
  const rem = s - m * 60;
  return `${m}:${rem.toFixed(1).padStart(4, '0')}`;
};

/**
 * Schedule of the plan on screen, for the dock's badges and the 4D tab.
 * When a 3D view is mounted it shares the exact 3D DEM points published by R3FWaypointGhost;
 * in 2D-only mode it aligns vertical heights against `state.mission.elevation.profile` (server DEM).
 */
export const useMission4DSchedule = () => {
  const routes = useSelector((state) => state.mission.route);
  const elevProfile = useSelector((state) => state.mission.elevation.profile);
  const origin = useSelector((state) => state.session.scene3d.origin);
  const simParams = useSelector((state) => state.session.server?.missionSim);
  const scene3d = useMissionSimScenePoints();
  const activeScenePoints = scene3d.routes === routes ? scene3d.points : null;
  return useMemo(
    () => buildMission4DSchedule(routes, activeScenePoints, origin, { simParams, elevProfile }),
    // the origin only matters as the local frame of the fallback projection
    // eslint-disable-next-line @eslint-react/exhaustive-deps
    [routes, activeScenePoints, simParams, elevProfile],
  );
};

/** Compact play control + conflict chip for the collapsed dock bar. */
export const TimelineBarControls = memo(({ schedule }) => {
  const sim = useMissionSimState();
  const ready = schedule.tasks.length > 0;
  return (
    <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
      <Tooltip title={sim.isPlaying ? 'Pause 4D simulation' : 'Play 4D simulation'}>
        <span>
          <IconButton
            size="small"
            disabled={!ready}
            onClick={(e) => {
              e.stopPropagation();
              setMissionSimDuration(schedule.totalDuration);
              togglePlayMissionSim(0);
            }}
          >
            {sim.isPlaying ? <PauseIcon fontSize="small" /> : <PlayArrowIcon fontSize="small" />}
          </IconButton>
        </span>
      </Tooltip>
      {sim.active && (
        <Typography variant="caption" sx={{ fontFamily: 'monospace' }}>
          {formatSimTime(sim.time)}
        </Typography>
      )}
    </Box>
  );
});

const levelColor = (level) => (level === 'danger' ? HAZARD.danger : HAZARD.caution);

const MissionTimeline4D = memo(() => {
  const dispatch = useDispatch();
  const store = useStore();
  const schedule = useMission4DSchedule();
  const sim = useMissionSimState();
  const scene3d = useMissionSimScenePoints();
  const routes = useSelector((state) => state.mission.route);
  const trackRef = useRef(null);
  const selectedPoint = useSelector((state) => state.mission.selectpoint);
  const draggingRef = useRef(false);

  const total = Math.max(schedule.totalDuration, 1);
  const dangerM = schedule.thresholds.dangerM;
  const cautionM = schedule.thresholds.cautionM;

  useEffect(() => {
    setMissionSimDuration(schedule.tasks.length > 0 ? schedule.totalDuration : 0);
  }, [schedule.totalDuration, schedule.tasks.length]);

  const seekFromEvent = useCallback(
    (e) => {
      const el = trackRef.current;
      if (!el) return;
      const rect = el.getBoundingClientRect();
      const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
      seekMissionSim(frac * total, { activate: true, pause: true });
    },
    [total],
  );

  const onPointerDown = (e) => {
    draggingRef.current = true;
    e.currentTarget.setPointerCapture(e.pointerId);
    seekFromEvent(e);
  };
  const onPointerMove = (e) => {
    if (draggingRef.current) seekFromEvent(e);
  };
  const onPointerUp = (e) => {
    draggingRef.current = false;
    e.currentTarget.releasePointerCapture?.(e.pointerId);
  };

  const jumpToEncounter = (enc) => {
    seekMissionSim(enc.peakTime, {
      activate: true,
      pause: true,
      focusedRouteIndex: enc.routeIndexA,
    });
    dispatch(missionActions.selectpoint({ id: -1 }));
    if (Array.isArray(enc.midLatLon)) {
      const [lat, lng] = enc.midLatLon;
      if (map?.getContainer()?.isConnected) {
        map.easeTo({ center: [lng, lat], zoom: Math.max(map.getZoom(), 16) });
      }
      if (scene3d.routes === routes && Array.isArray(enc.midScene)) {
        window.dispatchEvent(
          new CustomEvent('camera-focus-point', {
            detail: { x: enc.midScene[0], y: enc.midScene[1], z: enc.midScene[2], yawDeg: null },
          }),
        );
      } else {
        const origin = store.getState().session.scene3d.origin;
        const alt = enc.midScene?.[1] ?? 0;
        const [x, north] = LatLon2XYZ(origin, { lat, lng, alt });
        window.dispatchEvent(
          new CustomEvent('camera-focus-point', {
            detail: { x, y: alt, z: -north, yawDeg: null },
          }),
        );
      }
    }
  };

  // Separation curve: minimum 3D distance between any two active drones, clipped to 0..curveMax m.
  const curveMax = Math.max(60, Math.ceil((cautionM * 2.4) / 10) * 10);
  const curve = useMemo(() => {
    const pts = [];
    let segment = [];
    for (const s of schedule.separationSeries) {
      if (s.minDist == null) {
        if (segment.length > 0) pts.push(segment);
        segment = [];
        continue;
      }
      const x = (s.t / total) * 1000;
      const y = 100 - (Math.min(s.minDist, curveMax) / curveMax) * 100;
      segment.push(`${x.toFixed(1)},${y.toFixed(1)}`);
    }
    if (segment.length > 0) pts.push(segment);
    return pts;
  }, [schedule.separationSeries, total, curveMax]);

  if (schedule.tasks.length === 0) {
    return (
      <Box sx={{ p: 2, color: 'text.secondary' }}>
        <Typography variant="body2">Add a task with waypoints to simulate the plan.</Typography>
      </Box>
    );
  }

  const playheadPct = `${Math.min(100, (sim.time / total) * 100)}%`;
  const yFor = (m) => `${100 - (m / curveMax) * 100}%`;
  const driverOptions = schedule.tasks.map((t) => ({
    routeIndex: t.routeIndex,
    label: `${t.uav || t.taskId} (${t.taskId})`,
  }));

  return (
    <Box sx={{ flex: 1, minHeight: 0, display: 'flex', flexDirection: 'column', gap: 0.75, p: 1 }}>
      {/* Transport */}
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap' }}>
        <IconButton
          size="small"
          onClick={() => {
            setMissionSimDuration(schedule.totalDuration);
            togglePlayMissionSim(0);
          }}
        >
          {sim.isPlaying ? <PauseIcon /> : <PlayArrowIcon />}
        </IconButton>
        <IconButton size="small" onClick={stopMissionSim}>
          <StopIcon />
        </IconButton>
        <Typography variant="body2" sx={{ fontFamily: 'monospace', minWidth: 110 }}>
          {`${formatSimTime(sim.time)} / ${formatSimTime(schedule.totalDuration)}`}
        </Typography>
        <Select
          size="small"
          value={sim.speedMult}
          onChange={(e) => setMissionSimSpeed(e.target.value)}
          sx={{ fontSize: '0.8rem', '& .MuiSelect-select': { py: 0.25 } }}
        >
          {SPEEDS.map((s) => (
            <MenuItem key={s} value={s}>{`${s}x`}</MenuItem>
          ))}
        </Select>
        <Typography variant="caption" color="text.secondary">
          Camera / follow
        </Typography>
        <Select
          size="small"
          value={
            driverOptions.some((o) => o.routeIndex === sim.focusedRouteIndex)
              ? sim.focusedRouteIndex
              : driverOptions[0].routeIndex
          }
          onChange={(e) => setMissionSimFocusRoute(Number(e.target.value))}
          sx={{ fontSize: '0.8rem', '& .MuiSelect-select': { py: 0.25 } }}
        >
          {driverOptions.map((o) => (
            <MenuItem key={o.routeIndex} value={o.routeIndex}>
              {o.label}
            </MenuItem>
          ))}
        </Select>
        <Tooltip title="3D camera follows the selected drone">
          <Chip
            size="small"
            clickable
            icon={<CenterFocusStrongIcon />}
            label="Follow"
            color={sim.followGhost ? 'primary' : 'default'}
            variant={sim.followGhost ? 'filled' : 'outlined'}
            onClick={() => setMissionSimFollow(!sim.followGhost)}
          />
        </Tooltip>
        {/* The conflict list: each chip jumps to the closest approach of that pair */}
        <Box sx={{ display: 'flex', gap: 0.5, flexWrap: 'wrap', ml: 'auto' }}>
          {schedule.lanes.length < 2 && (
            <Typography variant="caption" color="text.secondary">
              One vehicle: nothing to cross
            </Typography>
          )}
          {schedule.lanes.length >= 2 && schedule.encounters.length === 0 && (
            <Chip
              size="small"
              variant="outlined"
              label={
                schedule.hasConcurrentDrones
                  ? `Clear · min ${schedule.overallMinDist?.toFixed(0)} m`
                  : 'Never airborne together'
              }
              sx={{ borderColor: HAZARD.clear, height: 22 }}
            />
          )}
          {schedule.encounters.slice(0, 8).map((enc) => (
            <Tooltip
              key={enc.id}
              title={`${formatSimTime(enc.startTime)}–${formatSimTime(enc.endTime)} · ${enc.minDist.toFixed(1)} m (dZ ${enc.vertDist.toFixed(1)} m)`}
            >
              <Chip
                size="small"
                clickable
                onClick={() => jumpToEncounter(enc)}
                label={`${formatSimTime(enc.peakTime)} · ${enc.labelA} ↔ ${enc.labelB} · ${enc.minDist.toFixed(1)} m`}
                sx={{
                  height: 22,
                  fontSize: '0.72rem',
                  color: '#fff',
                  backgroundColor: levelColor(enc.level),
                  '&:hover': { backgroundColor: levelColor(enc.level), opacity: 0.85 },
                }}
              />
            </Tooltip>
          ))}
        </Box>
      </Box>

      {/* Gantt lanes + separation curve share one time axis and one scrub area */}
      <Box sx={{ flex: 1, minHeight: 0, display: 'flex', overflowY: 'auto' }}>
        <Box sx={{ width: LABEL_W, flexShrink: 0, pr: 1 }}>
          {schedule.lanes.map((lane) => (
            <Box
              key={lane.laneKey}
              sx={{ height: 36, display: 'flex', alignItems: 'center', gap: 0.5 }}
            >
              <Box sx={{ width: 8, height: 8, borderRadius: '50%', bgcolor: lane.color }} />
              <Typography variant="caption" noWrap>
                {lane.label}
              </Typography>
            </Box>
          ))}
          <Box sx={{ height: 70, display: 'flex', alignItems: 'center' }}>
            <Typography variant="caption" color="text.secondary">
              Min separation
            </Typography>
          </Box>
        </Box>

        <Box
          ref={trackRef}
          onPointerDown={onPointerDown}
          onPointerMove={onPointerMove}
          onPointerUp={onPointerUp}
          sx={{ position: 'relative', flex: 1, cursor: 'ew-resize', touchAction: 'none' }}
        >
          {schedule.lanes.map((lane) => (
            <Box
              key={lane.laneKey}
              sx={{
                position: 'relative',
                height: 36,
                borderBottom: 1,
                borderColor: 'divider',
              }}
            >
              {lane.tasks.flatMap((t) =>
                t.arrive.map((arr, wpIdx) => {
                  const pose = t.poses[wpIdx];
                  const isSel =
                    selectedPoint?.id === wpIdx && selectedPoint?.route_id === t.routeIndex;
                  const media = pose?.hasPhoto || pose?.videoAction === 'start';
                  const size = isSel ? 11 : 8;
                  return (
                    <Tooltip
                      key={`${t.taskId}-${wpIdx}`}
                      title={`${t.taskId} · WP ${wpIdx} · ${formatSimTime(t.startTime + arr)}${
                        pose?.hasPhoto ? ' · photo' : ''
                      }${pose?.videoAction === 'start' ? ' · start video' : ''}${
                        pose?.videoAction === 'stop' ? ' · stop video' : ''
                      }${pose?.staySeconds ? ` · stay ${pose.staySeconds}s` : ''}`}
                    >
                      <Box
                        onPointerDown={(e) => e.stopPropagation()}
                        onClick={(e) => {
                          e.stopPropagation();
                          seekMissionSim(t.startTime + arr, {
                            activate: true,
                            pause: true,
                            focusedRouteIndex: t.routeIndex,
                          });
                          dispatch(
                            missionActions.selectpoint({
                              id: wpIdx,
                              route_id: t.routeIndex,
                              ts: Date.now(),
                            }),
                          );
                        }}
                        sx={{
                          position: 'absolute',
                          top: 24,
                          left: `${((t.startTime + arr) / total) * 100}%`,
                          width: size,
                          height: size,
                          ml: `${-size / 2}px`,
                          mt: isSel ? '-1.5px' : 0,
                          bgcolor: t.color,
                          border: isSel ? '2px solid #fff' : '1px solid rgba(0,0,0,0.5)',
                          outline: isSel ? `2px solid ${t.color}` : 'none',
                          borderRadius: media ? 0.25 : '50%',
                          transform: media ? 'rotate(45deg)' : 'none',
                          cursor: 'pointer',
                          zIndex: 1,
                          boxSizing: 'border-box',
                        }}
                      />
                    </Tooltip>
                  );
                }),
              )}
              {lane.tasks.map((t) => (
                <Tooltip
                  key={t.taskId}
                  title={`${t.taskId}${t.action ? ` · ${t.action}` : ''} · ${formatSimTime(t.startTime)}–${formatSimTime(t.endTime)}${t.dependsOn.length ? ` · after ${t.dependsOn.join(', ')}` : ''}`}
                >
                  <Box
                    sx={{
                      position: 'absolute',
                      top: 3,
                      height: 18,
                      left: `${(t.startTime / total) * 100}%`,
                      width: `${Math.max(0.4, (t.duration / total) * 100)}%`,
                      bgcolor: t.color,
                      opacity: 0.85,
                      borderRadius: 0.5,
                      px: 0.5,
                      overflow: 'hidden',
                      display: 'flex',
                      alignItems: 'center',
                    }}
                  >
                    <Typography
                      variant="caption"
                      noWrap
                      sx={{ color: '#fff', fontSize: '0.68rem', textShadow: '0 0 2px #000' }}
                    >
                      {t.taskId}
                    </Typography>
                  </Box>
                </Tooltip>
              ))}
            </Box>
          ))}

          <Box sx={{ position: 'relative', height: 70, mt: 0.25 }}>
            <svg
              viewBox="0 0 1000 100"
              preserveAspectRatio="none"
              width="100%"
              height="100%"
              style={{ display: 'block' }}
            >
              {curve.map((seg, i) => (
                <polyline
                  key={i}
                  points={seg.join(' ')}
                  fill="none"
                  stroke="currentColor"
                  strokeWidth="1.6"
                  vectorEffect="non-scaling-stroke"
                  opacity="0.8"
                />
              ))}
            </svg>
            <Box
              sx={{
                position: 'absolute',
                left: 0,
                right: 0,
                top: yFor(dangerM),
                borderTop: `1px dashed ${HAZARD.danger}`,
              }}
            />
            <Box
              sx={{
                position: 'absolute',
                left: 0,
                right: 0,
                top: yFor(cautionM),
                borderTop: `1px dashed ${HAZARD.caution}`,
              }}
            />
            {schedule.encounters.map((enc) => (
              <Box
                key={enc.id}
                sx={{
                  position: 'absolute',
                  top: 0,
                  bottom: 0,
                  left: `${(enc.startTime / total) * 100}%`,
                  width: `${Math.max(0.3, ((enc.endTime - enc.startTime) / total) * 100)}%`,
                  bgcolor: levelColor(enc.level),
                  opacity: 0.18,
                  pointerEvents: 'none',
                }}
              />
            ))}
            <Typography
              variant="caption"
              sx={{
                position: 'absolute',
                right: 2,
                top: yFor(dangerM),
                fontSize: '0.62rem',
                color: HAZARD.danger,
              }}
            >{`${dangerM} m`}</Typography>
            <Typography
              variant="caption"
              sx={{
                position: 'absolute',
                right: 2,
                top: yFor(cautionM),
                fontSize: '0.62rem',
                color: HAZARD.caution,
              }}
            >{`${cautionM} m`}</Typography>
          </Box>

          {/* playhead */}
          <Box
            sx={{
              position: 'absolute',
              top: 0,
              bottom: 0,
              left: playheadPct,
              width: 2,
              ml: '-1px',
              bgcolor: 'primary.main',
              pointerEvents: 'none',
            }}
          />
        </Box>
      </Box>
    </Box>
  );
});

export default MissionTimeline4D;
