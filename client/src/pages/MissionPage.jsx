import { useState } from 'react';
import { useSelector } from 'react-redux';
import { IconButton, Paper, Tooltip } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import ChevronLeftIcon from '@mui/icons-material/ChevronLeft';
import ChevronRightIcon from '@mui/icons-material/ChevronRight';
import { makeStyles } from 'tss-react/mui';

import MapView from '../map/core/MapView';
import Navbar from '../components/layout/Navbar';
import { Menu } from '../components/layout/Menu';
import { MapMissionsCreate } from '../map/draw/MapMissionsCreate';
import MapPositions from '../map/devices/MapPositions';
import MapMarkers from '../map/environment/MapMarkers';

import MissionPanel from '../components/mission/MissionPanel';
import MissionBottomDock from '../components/mission/MissionBottomDock';
import { DEFAULT_DOCK_HEIGHT, DOCK_BAR_HEIGHT } from '../components/mission/missionDefaults';
import SaveFile from '../common/components/SaveFile';
import MapScale from '../map/controls/MapScale';
import MapDefaultCamera from '../map/controls/MapDefaultCamera';
import MapMissionHome from '../map/mission/MapMissionHome';

const SIDEBAR_WIDTH = 460;

const useStyles = makeStyles()((theme) => ({
  root: {
    margin: '0',
    height: '100vh',
    overflow: 'hidden',
  },
  sidebarStyle: {
    display: 'flex',
    flexDirection: 'column',
    position: 'fixed',
    left: 0,
    top: theme.dimensions.navbarHeight,
    height: `calc(100vh - ${theme.dimensions.navbarHeight})`,
    width: `${SIDEBAR_WIDTH}px`,
    margin: '0px',
    zIndex: 3,
    transition: 'transform 0.2s ease',
  },
}));

const MissionPage = () => {
  const { classes } = useStyles();
  const theme = useTheme();
  const [Opensave, setOpensave] = useState(false);
  const [sidebarOpen, setSidebarOpen] = useState(true);
  const [dockOpen, setDockOpen] = useState(false);
  const [dockHeight, setDockHeight] = useState(DEFAULT_DOCK_HEIGHT);

  const positions = useSelector((state) => state.session.positions);
  const sessionmarkers = useSelector((state) => state.session.markers);

  const filteredPositions = Object.values(positions);
  const markers = sessionmarkers;
  const currentSidebarWidth = sidebarOpen ? SIDEBAR_WIDTH : 0;
  const currentDockHeight = dockOpen ? dockHeight : DOCK_BAR_HEIGHT;

  return (
    <div className={classes.root}>
      <Navbar />
      <Menu />
      <div
        style={{
          float: 'right',
          width: `calc(100% - ${currentSidebarWidth}px)`,
          height: `calc(100vh - ${theme.dimensions.navbarHeight} - ${currentDockHeight}px)`,
          right: '0px',
          margin: 'auto',
        }}
      >
        <MapView>
          <MapMarkers markers={markers} />
          <MapDefaultCamera />
          <MapMissionHome />
          <MapMissionsCreate />
          <MapPositions
            positions={filteredPositions}
            onClick={null}
            selectedPosition={null}
            showStatus
          />
        </MapView>
        <MapScale />
      </div>

      <div
        className={classes.sidebarStyle}
        style={{
          transform: sidebarOpen ? 'translateX(0)' : `translateX(-${SIDEBAR_WIDTH}px)`,
        }}
      >
        <Paper
          square
          elevation={2}
          sx={{
            height: '100%',
            display: 'flex',
            flexDirection: 'column',
            borderRight: 1,
            borderColor: 'divider',
            overflow: 'hidden',
          }}
        >
          <MissionPanel SetOpenSave={setOpensave} />
        </Paper>
      </div>

      <Tooltip title={sidebarOpen ? 'Hide mission panel' : 'Show mission panel'} placement="right">
        <Paper
          elevation={3}
          sx={{
            position: 'fixed',
            left: `${currentSidebarWidth}px`,
            top: `calc(${theme.dimensions.navbarHeight} + 12px)`,
            zIndex: 4,
            borderRadius: '0 6px 6px 0',
            border: 1,
            borderLeft: 0,
            borderColor: 'divider',
            transition: 'left 0.2s ease',
          }}
        >
          <IconButton
            size="small"
            onClick={() => setSidebarOpen((open) => !open)}
            aria-label={sidebarOpen ? 'Hide mission panel' : 'Show mission panel'}
            sx={{ px: 0.5, py: 1, borderRadius: '0 6px 6px 0' }}
          >
            {sidebarOpen ? (
              <ChevronLeftIcon fontSize="small" />
            ) : (
              <ChevronRightIcon fontSize="small" />
            )}
          </IconButton>
        </Paper>
      </Tooltip>

      <MissionBottomDock
        open={dockOpen}
        height={dockHeight}
        leftOffset={currentSidebarWidth}
        onOpenChange={setDockOpen}
        onHeightChange={setDockHeight}
      />
      {Opensave && <SaveFile SetOpenSave={setOpensave} />}
    </div>
  );
};

export default MissionPage;
