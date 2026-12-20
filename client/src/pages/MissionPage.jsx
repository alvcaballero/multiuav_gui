import { useState } from 'react';
import { useSelector } from 'react-redux';
import { Paper } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import { makeStyles } from 'tss-react/mui';

import MapView from '../map/core/MapView';
import Navbar from '../components/layout/Navbar';
import { Menu } from '../components/layout/Menu';
import { MapMissionsCreate } from '../map/draw/MapMissionsCreate';
import MapPositions from '../map/devices/MapPositions';
import MapMarkers from '../map/environment/MapMarkers';

import MissionPanel from '../components/mission/MissionPanel';
import MissionBottomDock, {
  DEFAULT_DOCK_HEIGHT,
  DOCK_BAR_HEIGHT,
} from '../components/mission/MissionBottomDock';
import SaveFile from '../common/components/SaveFile';
import MapScale from '../map/controls/MapScale';
import MapDefaultCamera from '../map/controls/MapDefaultCamera';
import MapMissionHome from '../map/mission/MapMissionHome';

const useStyles = makeStyles()((theme) => ({
  root: {
    margin: '0',
    height: '100vh',
  },
  sidebarStyle: {
    display: 'flex',
    flexDirection: 'column',
    position: 'fixed',
    left: 0,
    top: theme.dimensions.navbarHeight,
    height: 'calc(100% - 95px)',
    width: '560px',
    margin: '0px',
    zIndex: 3,
  },
  middleStyle: {
    flex: 1,
    display: 'grid',
  },
}));

const MissionPage = () => {
  const { classes } = useStyles();
  const theme = useTheme();
  const [Opensave, setOpensave] = useState(false);
  const [dockOpen, setDockOpen] = useState(false);
  const [dockHeight, setDockHeight] = useState(DEFAULT_DOCK_HEIGHT);

  const positions = useSelector((state) => state.session.positions);
  const sessionmarkers = useSelector((state) => state.session.markers);

  const filteredPositions = Object.values(positions);
  const markers = sessionmarkers;
  const currentDockHeight = dockOpen ? dockHeight : DOCK_BAR_HEIGHT;

  return (
    <div className={classes.root}>
      <Navbar />
      <Menu />
      <div
        style={{
          float: 'right',
          width: 'calc(100% - 560px)',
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

      <div className={classes.sidebarStyle}>
        <div className={classes.middleStyle}>
          <Paper square>
            <MissionPanel SetOpenSave={setOpensave} />
          </Paper>
        </div>
      </div>
      <MissionBottomDock
        open={dockOpen}
        height={dockHeight}
        onOpenChange={setDockOpen}
        onHeightChange={setDockHeight}
      />
      {Opensave && <SaveFile SetOpenSave={setOpensave} />}
    </div>
  );
};

export default MissionPage;
