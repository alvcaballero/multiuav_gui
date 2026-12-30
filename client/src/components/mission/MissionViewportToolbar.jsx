import { memo, useCallback, useEffect, useMemo, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  Box,
  Button,
  Divider,
  List,
  ListItemButton,
  ListItemIcon,
  ListItemText,
  Paper,
  Popover,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import MapIcon from '@mui/icons-material/Map';
import ViewInArIcon from '@mui/icons-material/ViewInAr';
import VerticalSplitIcon from '@mui/icons-material/VerticalSplit';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import CenterFocusStrongIcon from '@mui/icons-material/CenterFocusStrong';
import KeyboardArrowDownIcon from '@mui/icons-material/KeyboardArrowDown';
import LockIcon from '@mui/icons-material/Lock';
import OpenWithIcon from '@mui/icons-material/OpenWith';
import PolylineIcon from '@mui/icons-material/Polyline';
import SpeedIcon from '@mui/icons-material/Speed';
import { missionActions, sessionActions } from '../../store';
import { getMissionCentroid } from '../../common/util/missionGeo';

const MissionViewportToolbar = memo(
  ({
    viewMode,
    onViewModeChange,
    showDragControls = true,
    markerMoveEnabled,
    onMarkerMoveChange,
  }) => {
    const dispatch = useDispatch();
    const origin = useSelector((state) => state.session.scene3d.origin);
    const range = useSelector((state) => state.session.scene3d.range);
    const bases = useSelector((state) => state.session.markers.bases);
    const routes = useSelector((state) => state.mission.route);
    const mapDragMode = useSelector((state) => state.mission.mapDragMode);
    const mapSpeedOverlay = useSelector((state) => state.mission.mapSpeedOverlay);

    const [originAnchorEl, setOriginAnchorEl] = useState(null);
    const [latLocal, setLatLocal] = useState(String(origin.lat));
    const [lngLocal, setLngLocal] = useState(String(origin.lng));
    const [altLocal, setAltLocal] = useState(String(origin.alt ?? 0));
    const [rangeLocal, setRangeLocal] = useState(String(range));

    useEffect(() => {
      setLatLocal(String(origin.lat));
      setLngLocal(String(origin.lng));
      setAltLocal(String(origin.alt ?? 0));
    }, [origin.lat, origin.lng, origin.alt]);

    useEffect(() => {
      setRangeLocal(String(range));
    }, [range]);

    const activeBase = useMemo(
      () =>
        bases.find(
          (base) =>
            Math.abs(origin.lat - base.latitude) < 1e-6 &&
            Math.abs(origin.lng - base.longitude) < 1e-6,
        ),
      [bases, origin.lat, origin.lng],
    );

    const originLabel = activeBase
      ? activeBase.name || 'Base'
      : `${origin.lat.toFixed(4)}, ${origin.lng.toFixed(4)}`;

    const missionCentroid = useMemo(() => getMissionCentroid(routes), [routes]);

    const applyOrigin = useCallback(
      (lat, lng, alt) => {
        const nextLat = Number(lat);
        const nextLng = Number(lng);
        const nextAlt = Number(alt);
        if (!Number.isFinite(nextLat) || !Number.isFinite(nextLng)) return;
        dispatch(
          sessionActions.updateScene3dOrigin({
            lat: nextLat,
            lng: nextLng,
            alt: Number.isFinite(nextAlt) ? nextAlt : 0,
          }),
        );
      },
      [dispatch],
    );

    const commitOrigin = useCallback(
      () => applyOrigin(latLocal, lngLocal, altLocal),
      [applyOrigin, latLocal, lngLocal, altLocal],
    );

    const commitRange = useCallback(() => {
      const next = Number(rangeLocal);
      if (Number.isFinite(next) && next >= 100) {
        dispatch(sessionActions.updateScene3dRange(next));
      } else {
        setRangeLocal(String(range));
      }
    }, [dispatch, rangeLocal, range]);

    const handleOriginKeyDown = (e) => {
      if (e.key === 'Enter') commitOrigin();
    };

    const handleSelectBase = (base) => {
      applyOrigin(base.latitude, base.longitude, origin.alt ?? 0);
    };

    const handleCenterOnMission = () => {
      if (!missionCentroid) return;
      applyOrigin(missionCentroid.lat, missionCentroid.lng, 0);
    };

    return (
      <Box
        sx={{
          position: 'absolute',
          top: 12,
          left: '50%',
          transform: 'translateX(-50%)',
          zIndex: 4,
          display: 'flex',
          alignItems: 'center',
          gap: 1,
          pointerEvents: 'none',
        }}
      >
        <Paper
          elevation={3}
          sx={{
            display: 'flex',
            alignItems: 'center',
            borderRadius: 1.5,
            overflow: 'hidden',
            border: 1,
            borderColor: 'divider',
            pointerEvents: 'auto',
          }}
        >
          <ToggleButtonGroup
            value={viewMode}
            exclusive
            size="small"
            onChange={(_, next) => next && onViewModeChange(next)}
            aria-label="Viewport mode"
            sx={{
              '& .MuiToggleButton-root': {
                border: 0,
                px: 1.25,
                py: 0.5,
                textTransform: 'none',
                fontSize: '0.8rem',
                fontWeight: 500,
                gap: 0.5,
              },
            }}
          >
            <ToggleButton value="2d" aria-label="2D map view">
              <MapIcon sx={{ fontSize: 16 }} />
              2D
            </ToggleButton>
            <ToggleButton value="3d" aria-label="3D scene view">
              <ViewInArIcon sx={{ fontSize: 16 }} />
              3D
            </ToggleButton>
            <ToggleButton value="split" aria-label="Split 2D and 3D view">
              <VerticalSplitIcon sx={{ fontSize: 16 }} />
              Split
            </ToggleButton>
          </ToggleButtonGroup>
        </Paper>

        {showDragControls && (viewMode === '2d' || viewMode === 'split') && (
          <Paper
            elevation={3}
            sx={{
              display: 'flex',
              alignItems: 'center',
              borderRadius: 1.5,
              overflow: 'hidden',
              border: 1,
              borderColor: mapDragMode === 'locked' ? 'divider' : 'primary.main',
              pointerEvents: 'auto',
            }}
          >
            <ToggleButtonGroup
              value={mapDragMode}
              exclusive
              size="small"
              onChange={(_, next) => next && dispatch(missionActions.setMapDragMode(next))}
              aria-label="Map waypoint drag mode"
              sx={{
                '& .MuiToggleButton-root': {
                  border: 0,
                  px: 1.1,
                  py: 0.5,
                  textTransform: 'none',
                  fontSize: '0.8rem',
                  fontWeight: 500,
                  gap: 0.5,
                  whiteSpace: 'nowrap',
                },
              }}
            >
              <ToggleButton value="locked" aria-label="Lock waypoints on map">
                <Tooltip title="Locked: click waypoints to select without moving them">
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
                    <LockIcon sx={{ fontSize: 15 }} />
                    Lock
                  </Box>
                </Tooltip>
              </ToggleButton>
              <ToggleButton value="waypoint" aria-label="Drag individual waypoints">
                <Tooltip title="Drag individual waypoints on the 2D map">
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
                    <OpenWithIcon sx={{ fontSize: 15 }} />
                    Move WP
                  </Box>
                </Tooltip>
              </ToggleButton>
              <ToggleButton value="route" aria-label="Drag entire task">
                <Tooltip title="Drag any waypoint to move its entire task together">
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
                    <PolylineIcon sx={{ fontSize: 15 }} />
                    Move Task
                  </Box>
                </Tooltip>
              </ToggleButton>
            </ToggleButtonGroup>
          </Paper>
        )}

        {showDragControls && (viewMode === '2d' || viewMode === 'split') && (
          <Paper
            elevation={3}
            sx={{
              display: 'flex',
              alignItems: 'center',
              borderRadius: 1.5,
              overflow: 'hidden',
              border: 1,
              borderColor: mapSpeedOverlay ? 'primary.main' : 'divider',
              pointerEvents: 'auto',
            }}
          >
            <Tooltip title="Color the legs by speed on 2D map (blue=slow, green=medium, orange=fast, red=invalid)">
              <ToggleButton
                value="speed"
                selected={mapSpeedOverlay}
                size="small"
                onChange={() => dispatch(missionActions.setMapSpeedOverlay(!mapSpeedOverlay))}
                aria-label="Color legs by speed"
                sx={{
                  border: 0,
                  px: 1.1,
                  py: 0.5,
                  textTransform: 'none',
                  fontSize: '0.8rem',
                  fontWeight: 500,
                  gap: 0.5,
                  whiteSpace: 'nowrap',
                }}
              >
                <SpeedIcon sx={{ fontSize: 15 }} />
                Speed
              </ToggleButton>
            </Tooltip>
          </Paper>
        )}

        {onMarkerMoveChange && (viewMode === '2d' || viewMode === 'split') && (
          <Paper
            elevation={3}
            sx={{
              display: 'flex',
              alignItems: 'center',
              borderRadius: 1.5,
              overflow: 'hidden',
              border: 1,
              borderColor: markerMoveEnabled ? 'primary.main' : 'divider',
              pointerEvents: 'auto',
            }}
          >
            <ToggleButtonGroup
              value={markerMoveEnabled ? 'move' : 'locked'}
              exclusive
              size="small"
              onChange={(_, next) => next && onMarkerMoveChange(next === 'move')}
              aria-label="Map marker drag mode"
              sx={{
                '& .MuiToggleButton-root': {
                  border: 0,
                  px: 1.1,
                  py: 0.5,
                  textTransform: 'none',
                  fontSize: '0.8rem',
                  fontWeight: 500,
                  gap: 0.5,
                  whiteSpace: 'nowrap',
                },
              }}
            >
              <ToggleButton value="locked" aria-label="Lock markers on map">
                <Tooltip title="Locked: click markers without moving them">
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
                    <LockIcon sx={{ fontSize: 15 }} />
                    Lock
                  </Box>
                </Tooltip>
              </ToggleButton>
              <ToggleButton value="move" aria-label="Move markers on map">
                <Tooltip title="Drag bases and targets on the 2D map">
                  <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.5 }}>
                    <OpenWithIcon sx={{ fontSize: 15 }} />
                    Move Markers
                  </Box>
                </Tooltip>
              </ToggleButton>
            </ToggleButtonGroup>
          </Paper>
        )}

        <Paper
          elevation={3}
          sx={{
            borderRadius: 1.5,
            border: 1,
            borderColor: 'divider',
            pointerEvents: 'auto',
          }}
        >
          <Tooltip title="Reference origin (0, 0, 0) for 3D scene and XYZ coordinates">
            <Button
              size="small"
              color="inherit"
              onClick={(e) => setOriginAnchorEl(e.currentTarget)}
              startIcon={<MyLocationIcon sx={{ fontSize: 16 }} color="primary" />}
              endIcon={<KeyboardArrowDownIcon sx={{ fontSize: 16 }} />}
              sx={{
                px: 1.25,
                py: 0.5,
                textTransform: 'none',
                fontSize: '0.8rem',
                fontWeight: 500,
                whiteSpace: 'nowrap',
              }}
            >
              <Box component="span" sx={{ color: 'text.secondary', mr: 0.5 }}>
                Origin:
              </Box>
              {originLabel}
            </Button>
          </Tooltip>
        </Paper>

        <Popover
          open={Boolean(originAnchorEl)}
          anchorEl={originAnchorEl}
          onClose={() => setOriginAnchorEl(null)}
          anchorOrigin={{ vertical: 'bottom', horizontal: 'center' }}
          transformOrigin={{ vertical: 'top', horizontal: 'center' }}
        >
          <Box sx={{ p: 2, width: 320, display: 'flex', flexDirection: 'column', gap: 1.5 }}>
            <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between' }}>
              <Typography variant="subtitle2">Reference Origin (0, 0, 0)</Typography>
              {missionCentroid && (
                <Button
                  size="small"
                  startIcon={<CenterFocusStrongIcon fontSize="small" />}
                  onClick={handleCenterOnMission}
                  sx={{ textTransform: 'none', py: 0.25 }}
                >
                  Mission
                </Button>
              )}
            </Box>

            <Typography variant="caption" color="text.secondary" sx={{ mt: -0.75 }}>
              Local XYZ coordinates (East, North, Up in metres) and 3D scene are relative to this
              point.
            </Typography>

            <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 1 }}>
              <TextField
                label="Latitude"
                type="number"
                size="small"
                value={latLocal}
                onChange={(e) => setLatLocal(e.target.value)}
                onBlur={commitOrigin}
                onKeyDown={handleOriginKeyDown}
                slotProps={{ htmlInput: { step: 0.0001 } }}
              />
              <TextField
                label="Longitude"
                type="number"
                size="small"
                value={lngLocal}
                onChange={(e) => setLngLocal(e.target.value)}
                onBlur={commitOrigin}
                onKeyDown={handleOriginKeyDown}
                slotProps={{ htmlInput: { step: 0.0001 } }}
              />
              <TextField
                label="Altitude (m)"
                type="number"
                size="small"
                value={altLocal}
                onChange={(e) => setAltLocal(e.target.value)}
                onBlur={commitOrigin}
                onKeyDown={handleOriginKeyDown}
                slotProps={{ htmlInput: { step: 1 } }}
              />
              <TextField
                label="3D Range (m)"
                type="number"
                size="small"
                value={rangeLocal}
                onChange={(e) => setRangeLocal(e.target.value)}
                onBlur={commitRange}
                onKeyDown={(e) => e.key === 'Enter' && commitRange()}
                slotProps={{ htmlInput: { step: 100, min: 100 } }}
              />
            </Box>

            {bases.length > 0 && (
              <>
                <Divider />
                <Typography variant="caption" color="text.secondary" sx={{ fontWeight: 600 }}>
                  Set from base
                </Typography>
                <List
                  dense
                  disablePadding
                  sx={{
                    maxHeight: 180,
                    overflowY: 'auto',
                    border: 1,
                    borderColor: 'divider',
                    borderRadius: 1,
                  }}
                >
                  {bases.map((base, idx) => {
                    const isActive =
                      Math.abs(origin.lat - base.latitude) < 1e-6 &&
                      Math.abs(origin.lng - base.longitude) < 1e-6;
                    return (
                      <ListItemButton
                        key={base.id ?? base.tempId ?? idx}
                        selected={isActive}
                        onClick={() => handleSelectBase(base)}
                        divider={idx < bases.length - 1}
                        sx={{ py: 0.5 }}
                      >
                        <ListItemIcon sx={{ minWidth: 28 }}>
                          <MyLocationIcon
                            fontSize="small"
                            color={isActive ? 'primary' : 'action'}
                          />
                        </ListItemIcon>
                        <ListItemText
                          primary={base.name || `Base ${idx}`}
                          secondary={`${base.latitude?.toFixed(5)}, ${base.longitude?.toFixed(5)}`}
                          slotProps={{
                            primary: { variant: 'body2', noWrap: true },
                            secondary: {
                              variant: 'caption',
                              sx: { fontFamily: 'monospace', fontSize: '0.7rem' },
                            },
                          }}
                        />
                      </ListItemButton>
                    );
                  })}
                </List>
              </>
            )}
          </Box>
        </Popover>
      </Box>
    );
  },
);

export default MissionViewportToolbar;
