import { useSelector } from 'react-redux';

import R3FCanvas from './core/R3FCanvas';
import R3FMission from './scene/R3FMission';
import { Scene3DWaypointReadout } from './scene/R3FWaypointGhost';
import R3DMarkers from './scene/R3DMarkers';
import R3FDevices from './scene/R3FDevices';
import R3FGeofences from './scene/R3FGeofences';
import SelectDevice3D from './scene/SelectDevice3D';
import SceneScreenshot from './scene/SceneScreenshot';
import DownloadYamlButton from './controls/DownloadYamlButton';
import ScreenshotButton from './controls/ScreenshotButton';
import Scene3DNavigationControl from './controls/Scene3DNavigationControl';
import Scene3DLayerSwitcher from './controls/Scene3DLayerSwitcher';
import { Scene3DInspectReadout, Scene3DMapPicker } from './controls/Scene3DInspector';
import { Scene3DControlProvider } from './controls/registry/Scene3DControlProvider';
import { Scene3DLayerProvider, useScene3DLayerContext } from './layers/Scene3DLayerProvider';
import useSceneLayer from './layers/useSceneLayer';

// Registers each scene group as a togglable layer (Scene3DLayerSwitcher lists
// them automatically) — must run inside <Scene3DLayerProvider>.
// `children` are extra scene objects a page adds inside the canvas (e.g. DevicePage's ghost target).
const Scene3DSceneContent = ({
  routes,
  sessionMarkers,
  filteredPositions,
  recorded,
  followName,
  children,
}) => {
  const live = !recorded;
  const { activeGroundStyle } = useScene3DLayerContext();
  // 'Devices' is the 2D map's title for the same layer (MissionPage's MapPositions)
  const missionVisible = useSceneLayer('Mission');
  const ghostVisible = useSceneLayer('Waypoint ghost');
  const markersVisible = useSceneLayer('Elements');
  const devicesVisible = useSceneLayer('Devices');
  const trailsVisible = useSceneLayer('Live trails');
  const boundingBoxesVisible = useSceneLayer('Bounding boxes');
  const buildingsVisible = useSceneLayer('3D Buildings');
  const shadowsEnabled = useSceneLayer('Shadows');
  const realTimeSun = useSceneLayer('Real-time sun');
  const underwaterView = useSceneLayer('Underwater view');
  const geofencesVisible = useSceneLayer('Geofences');

  return (
    <>
      <R3FCanvas
        groundStyle={activeGroundStyle}
        buildingsVisible={buildingsVisible}
        shadowsEnabled={shadowsEnabled}
        realTimeSun={realTimeSun}
        underwaterView={underwaterView}
        followName={live ? undefined : followName}
      >
        {missionVisible && (
          <R3FMission routes={routes} showGhost={ghostVisible} positions={recorded?.positions} />
        )}
        {markersVisible && (
          <R3DMarkers elements={sessionMarkers} showBoundingBoxes={boundingBoxesVisible} />
        )}
        {live && devicesVisible && (
          <R3FDevices showTrails={trailsVisible} filteredPositions={filteredPositions} />
        )}
        {live && <SelectDevice3D />}
        {live && geofencesVisible && <R3FGeofences routes={routes} />}
        <Scene3DMapPicker />
        <SceneScreenshot />
        {children}
      </R3FCanvas>
      <Scene3DNavigationControl />
      {live && <DownloadYamlButton />}
      <ScreenshotButton />
      <Scene3DLayerSwitcher />
      <Scene3DWaypointReadout />
      <Scene3DInspectReadout />
    </>
  );
};

/**
 * The live world: the fleet, the plan in the editor and the elements. With `recorded` it is a flight that already
 * happened instead: `{ routes, markers, positions, followName }`, its own plan, markers and starting positions
 * ({ [deviceId]: position }). Then no live device, selection nor editor state enters the scene, and the page draws
 * its drones in `children`.
 */
const Scene3DCanvas = ({ className, style, filteredPositions, recorded, children }) => {
  const editorRoutes = useSelector((state) => state.mission.route);
  const liveMarkers = useSelector((state) => state.session.markers);
  const routes = recorded ? recorded.routes : editorRoutes;
  const sessionMarkers = recorded?.markers ?? liveMarkers;

  return (
    <div
      className={className}
      style={{
        display: 'flex',
        flexDirection: 'column',
        flex: 1,
        minHeight: 0,
        ...style,
      }}
    >
      <Scene3DControlProvider>
        <Scene3DLayerProvider>
          <Scene3DSceneContent
            routes={routes}
            sessionMarkers={sessionMarkers}
            filteredPositions={filteredPositions}
            recorded={recorded}
            followName={recorded?.followName ?? null}
          >
            {children}
          </Scene3DSceneContent>
        </Scene3DLayerProvider>
      </Scene3DControlProvider>
    </div>
  );
};

export default Scene3DCanvas;
