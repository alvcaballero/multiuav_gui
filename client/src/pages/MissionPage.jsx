import { useEffect, useState } from 'react';
import { useSelector } from 'react-redux';
import { useSearchParams } from 'react-router-dom';
import { Box, IconButton, Paper, Tab, Tabs, Tooltip } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import ChevronLeftIcon from '@mui/icons-material/ChevronLeft';
import ChevronRightIcon from '@mui/icons-material/ChevronRight';
import RouteIcon from '@mui/icons-material/Route';
import PlaceIcon from '@mui/icons-material/Place';
import { makeStyles } from 'tss-react/mui';

import MapView from '../map/core/MapView';
import Navbar from '../components/layout/Navbar';
import { Menu } from '../components/layout/Menu';
import { MapMissionsCreate } from '../map/draw/MapMissionsCreate';
import MapPositions from '../map/devices/MapPositions';
import MapMarkers from '../map/environment/MapMarkers';
import MapGeofence from '../map/environment/MapGeofence';

import Scene3DCanvas from '../scene3d/Scene3DCanvas';
import MissionPanel from '../components/mission/MissionPanel';
import SceneMarkersPanel from '../components/mission/SceneMarkersPanel';
import MissionViewportToolbar from '../components/mission/MissionViewportToolbar';
import MissionBottomDock from '../components/mission/MissionBottomDock';
import { DEFAULT_DOCK_HEIGHT, DOCK_BAR_HEIGHT } from '../components/mission/missionDefaults';
import SaveFile from '../common/components/SaveFile';
import MapScale from '../map/controls/MapScale';
import MapDefaultCamera from '../map/controls/MapDefaultCamera';
import MapMissionHome from '../map/mission/MapMissionHome';
import { MapMissionSim } from '../map/mission/MapMissionSim';

const SIDEBAR_WIDTH = 460;
const VALID_VIEWS = new Set(['2d', '3d', 'split']);
const VALID_TABS = new Set(['mission', 'scene']);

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
  const [searchParams] = useSearchParams();

  const initialView = VALID_VIEWS.has(searchParams.get('view')) ? searchParams.get('view') : '2d';
  const initialTab = VALID_TABS.has(searchParams.get('tab')) ? searchParams.get('tab') : 'mission';

  const [Opensave, setOpensave] = useState(false);
  const [sidebarOpen, setSidebarOpen] = useState(true);
  const [sidebarTab, setSidebarTab] = useState(initialTab);
  const [viewMode, setViewMode] = useState(initialView);
  const [coordMode, setCoordMode] = useState(initialView === '3d' ? 'xyz' : 'latlon');
  const [dockOpen, setDockOpen] = useState(false);
  const [dockHeight, setDockHeight] = useState(DEFAULT_DOCK_HEIGHT);

  // Sync if user navigates via Navbar shortcuts (e.g. /mission?view=3d&tab=scene)
  useEffect(() => {
    const qView = searchParams.get('view');
    const qTab = searchParams.get('tab');
    if (VALID_VIEWS.has(qView)) setViewMode(qView);
    if (VALID_TABS.has(qTab)) setSidebarTab(qTab);
  }, [searchParams]);

  const positions = useSelector((state) => state.session.positions);
  const sessionmarkers = useSelector((state) => state.session.markers);

  const filteredPositions = Object.values(positions);
  const markers = sessionmarkers;
  const currentSidebarWidth = sidebarOpen ? SIDEBAR_WIDTH : 0;
  const currentDockHeight = dockOpen ? dockHeight : DOCK_BAR_HEIGHT;

  const mapViewport = (
    <Box sx={{ position: 'relative', flex: 1, minWidth: 0, height: '100%' }}>
      <MapView>
        <MapMarkers markers={markers} />
        <MapGeofence />
        <MapDefaultCamera />
        <MapMissionHome />
        <MapMissionsCreate />
        <MapMissionSim />
        <MapPositions
          positions={filteredPositions}
          onClick={null}
          selectedPosition={null}
          showStatus
          layerTitle="Devices"
        />
      </MapView>
      <MapScale />
    </Box>
  );

  const scene3dViewport = (
    <Box sx={{ position: 'relative', flex: 1, minWidth: 0, height: '100%' }}>
      <Scene3DCanvas style={{ width: '100%', height: '100%' }} />
    </Box>
  );

  return (
    <div className={classes.root}>
      <Navbar />
      <Menu />

      {/* Main viewport (2D / 3D / Split) */}
      <Box
        sx={{
          position: 'relative',
          marginLeft: `${currentSidebarWidth}px`,
          width: `calc(100% - ${currentSidebarWidth}px)`,
          height: `calc(100vh - ${theme.dimensions.navbarHeight} - ${currentDockHeight}px)`,
          display: 'flex',
          transition: 'width 0.2s ease, margin-left 0.2s ease',
          overflow: 'hidden',
        }}
      >
        <MissionViewportToolbar viewMode={viewMode} onViewModeChange={setViewMode} />

        {viewMode === '2d' && mapViewport}
        {viewMode === '3d' && scene3dViewport}
        {viewMode === 'split' && (
          <>
            {mapViewport}
            <Box sx={{ width: '1px', bgcolor: 'divider', flexShrink: 0 }} />
            {scene3dViewport}
          </>
        )}
      </Box>

      {/* Collapsible left sidebar */}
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
          <Tabs
            value={sidebarTab}
            onChange={(_, next) => setSidebarTab(next)}
            variant="fullWidth"
            sx={{
              minHeight: 38,
              borderBottom: 1,
              borderColor: 'divider',
              flexShrink: 0,
              '& .MuiTab-root': {
                minHeight: 38,
                py: 0,
                textTransform: 'none',
                fontSize: '0.82rem',
                fontWeight: 600,
              },
            }}
          >
            <Tab
              value="mission"
              label="Plan"
              icon={<RouteIcon sx={{ fontSize: 16 }} />}
              iconPosition="start"
            />
            <Tab
              value="scene"
              label="Scene & Markers"
              icon={<PlaceIcon sx={{ fontSize: 16 }} />}
              iconPosition="start"
            />
          </Tabs>

          <Box
            sx={{
              flex: 1,
              minHeight: 0,
              overflow: 'hidden',
              display: 'flex',
              flexDirection: 'column',
            }}
          >
            {sidebarTab === 'mission' ? (
              <MissionPanel
                SetOpenSave={setOpensave}
                coordMode={coordMode}
                onCoordModeChange={setCoordMode}
              />
            ) : (
              <SceneMarkersPanel />
            )}
          </Box>
        </Paper>
      </div>

      <Tooltip title={sidebarOpen ? 'Hide side panel' : 'Show side panel'} placement="right">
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
            aria-label={sidebarOpen ? 'Hide side panel' : 'Show side panel'}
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
