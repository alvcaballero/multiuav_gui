import { memo, useRef, useCallback, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import RoutesList from './RoutesList';
import {
  Box,
  Divider,
  Typography,
  IconButton,
  Toolbar,
  Switch,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
} from '@mui/material';
import { makeStyles } from 'tss-react/mui';

import { useNavigate } from 'react-router-dom';
import ArrowBackIcon from '@mui/icons-material/ArrowBack';
import UploadFileIcon from '@mui/icons-material/UploadFile';
import SaveAltIcon from '@mui/icons-material/SaveAlt';
import DeleteIcon from '@mui/icons-material/Delete';
import Handyman from '@mui/icons-material/Handyman';
import { missionActions } from '../../store';
import { useMissionFile } from '../../common/util/useMissionFile';
import MissionTransformDialog from './MissionTransformDialog';

const useStyles = makeStyles()((theme) => ({
  root: {
    display: 'flex',
    flexDirection: 'column',
    height: '100%',
    overflow: 'hidden',
  },
  toolbar: {
    display: 'flex',
    alignItems: 'center',
    gap: theme.spacing(0.25),
    minHeight: 44,
    paddingInline: theme.spacing(1),
    borderBottom: `2px solid ${theme.palette.panel.headerBorder}`,
    flexShrink: 0,
  },
  list: {
    flex: 1,
    overflowY: 'auto',
    overflowX: 'hidden',
  },
  title: {
    flexGrow: 1,
    fontWeight: 600,
    minWidth: 0,
  },
  fileInput: {
    display: 'none',
  },
}));

// Doesn't read `positions` - memoized so MissionPage's 500ms position-tick
// re-render doesn't cascade into the whole route/waypoint editing tree below it.
const MissionPanel = memo(({ SetOpenSave, coordMode = 'latlon', onCoordModeChange }) => {
  const { classes } = useStyles();
  const navigate = useNavigate();
  const scroolRef = useRef(null);
  const dispatch = useDispatch();
  const handleMissionFile = useMissionFile();
  const [transformOpen, setTransformOpen] = useState(false);
  const [internalCoordMode, setInternalCoordMode] = useState(coordMode);

  const activeCoordMode = onCoordModeChange ? coordMode : internalCoordMode;
  const handleCoordMode = (_, next) => {
    if (!next) return;
    if (onCoordModeChange) {
      onCoordModeChange(next);
    } else {
      setInternalCoordMode(next);
    }
  };

  // Read group route mode from Redux
  const groupRouteMode = useSelector((state) => state.mission.groupRouteMode);

  const toggleGroupRouteMode = () => {
    dispatch(missionActions.setGroupRouteMode(!groupRouteMode));
  };

  const setScrool = useCallback((value) => {
    if (scroolRef.current?.scroll) {
      setTimeout(() => {
        scroolRef.current.scroll(0, value);
      }, 1000);
    }
  }, []);

  const readFile = (e) => handleMissionFile(e.target.files[0]);

  const handleDeleteMission = () => {
    dispatch(missionActions.clearMission());
  };

  const handleSaveMission = () => {
    SetOpenSave(true);
  };

  return (
    <Box className={classes.root}>
      <Toolbar variant="dense" disableGutters className={classes.toolbar}>
        <Tooltip title="Back">
          <IconButton size="small" onClick={() => navigate(-1)}>
            <ArrowBackIcon fontSize="small" />
          </IconButton>
        </Tooltip>
        <Tooltip title="Coordinate format: geographic (Lat/Lon) or local metres (XYZ) relative to origin">
          <ToggleButtonGroup
            value={activeCoordMode}
            exclusive
            size="small"
            onChange={handleCoordMode}
            aria-label="Coordinate format"
            sx={{
              mr: 'auto',
              '& .MuiToggleButton-root': {
                px: 1,
                py: 0.25,
                fontSize: '0.72rem',
                textTransform: 'none',
                lineHeight: 1.4,
              },
            }}
          >
            <ToggleButton value="latlon">Lat/Lon</ToggleButton>
            <ToggleButton value="xyz">XYZ (m)</ToggleButton>
          </ToggleButtonGroup>
        </Tooltip>

        <Tooltip title="Move entire route (Group Route)">
          <Box sx={{ display: 'flex', alignItems: 'center' }}>
            <Typography variant="caption" color="text.secondary" noWrap>
              Group
            </Typography>
            <Switch
              size="small"
              checked={groupRouteMode}
              onChange={toggleGroupRouteMode}
              name="groupRouteMode"
              slotProps={{ input: { 'aria-label': 'group route mode' } }}
            />
          </Box>
        </Tooltip>
        <Divider orientation="vertical" flexItem sx={{ my: 1, mx: 0.25 }} />
        <Tooltip title="Transform mission">
          <IconButton size="small" onClick={() => setTransformOpen(true)}>
            <Handyman fontSize="small" />
          </IconButton>
        </Tooltip>
        <Tooltip title="Save mission">
          <IconButton size="small" onClick={handleSaveMission}>
            <SaveAltIcon fontSize="small" />
          </IconButton>
        </Tooltip>
        <Tooltip title="Clear mission">
          <IconButton size="small" onClick={handleDeleteMission}>
            <DeleteIcon fontSize="small" />
          </IconButton>
        </Tooltip>
        <label htmlFor="upload-gpx">
          <input
            accept=".yaml, .plan, .waypoint, .kml"
            id="upload-gpx"
            type="file"
            className={classes.fileInput}
            onChange={readFile}
          />
          <Tooltip title="Import mission">
            <IconButton size="small" component="span">
              <UploadFileIcon fontSize="small" />
            </IconButton>
          </Tooltip>
        </label>
      </Toolbar>
      <div ref={scroolRef} className={classes.list}>
        <RoutesList setScrool={setScrool} coordMode={activeCoordMode} />
      </div>
      <MissionTransformDialog open={transformOpen} onClose={() => setTransformOpen(false)} />
    </Box>
  );
});

export default MissionPanel;
