import { useState, useEffect, useCallback, useRef } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import YAML from 'yaml';

import { Box, IconButton, Paper, Tab, Tabs, Tooltip } from '@mui/material';
import { useTheme } from '@mui/material/styles';
import ChevronLeftIcon from '@mui/icons-material/ChevronLeft';
import ChevronRightIcon from '@mui/icons-material/ChevronRight';
import { makeStyles } from 'tss-react/mui';

import { useNavigate } from 'react-router-dom';
import { sessionActions } from '../store';

import MapView from '../map/core/MapView';
import { map } from '../map/core/mapInstance';
import Navbar from '../components/layout/Navbar';
import { Menu } from '../components/layout/Menu';
import { MapMissions } from '../map/mission/MapMissions';
import MapPositions from '../map/devices/MapPositions';
import MapMarkersCreate from '../map/draw/MapMarkersCreate';
import MapGeofence from '../map/environment/MapGeofence';
import MapScale from '../map/controls/MapScale';
import MapDefaultCamera from '../map/controls/MapDefaultCamera';
import MapMissionHome from '../map/mission/MapMissionHome';
import Scene3DCanvas from '../scene3d/Scene3DCanvas';
import { useAsyncTask } from '../reactHelper';
import { nextShapeNumber, shapeName } from '../common/util/planningService';

import MissionViewportToolbar from '../components/mission/MissionViewportToolbar';
import MissionBottomDock from '../components/mission/MissionBottomDock';
import { DEFAULT_DOCK_HEIGHT, DOCK_BAR_HEIGHT } from '../components/mission/missionDefaults';
import PlanningToolbar from '../components/planning/PlanningToolbar';
import ElementsTab from '../components/planning/ElementsTab';
import PlanningTab from '../components/planning/PlanningTab';
import SettingsTab from '../components/planning/SettingsTab';
import ScheduleDialog from '../components/schedule/ScheduleDialog';
import SwipeConfirm from '../common/components/SwipeConfirm';
import { usePlanningActions } from './planning/usePlanningActions';
import { usePlanningReduxHandlers } from './planning/usePlanningReduxHandlers';

const SIDEBAR_WIDTH = 460;

const TABS = {
  ELEMENTS: '1',
  PLANNING: '2',
  SETTINGS: '3',
};

const useStyles = makeStyles()((theme) => ({
  root: {
    height: '100vh',
    margin: '0',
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

const PlanningPage = () => {
  const { classes } = useStyles();
  const theme = useTheme();
  const navigate = useNavigate();
  const dispatch = useDispatch();

  const [sidebarOpen, setSidebarOpen] = useState(true);
  const [viewMode, setViewMode] = useState('2d');
  const [dockOpen, setDockOpen] = useState(false);
  const [dockHeight, setDockHeight] = useState(DEFAULT_DOCK_HEIGHT);

  const [showTitles, setShowTitles] = useState(true);
  const [showLines, setShowLines] = useState(false);
  const [moveMarkers, setMoveMarkers] = useState(false);
  // The planner chosen to plan it ('' = automatic: the server picks the default one that plans the objective)
  const [plannerId, setPlannerId] = useState('');
  // Objectives drawn vertex by vertex (lines, areas): the number of the one the next click adds to
  const [shapeNumber, setShapeNumber] = useState(1);

  const markers = useSelector((state) => state.session.markers);
  const positions = useSelector((state) => state.session.positions);
  const missionRequest = useSelector((state) => state.session.planning);
  const routeMission = useSelector((state) => state.mission.route);

  const filteredPositions = Object.values(positions);

  const missionRequestRef = useRef(missionRequest);
  useEffect(() => {
    missionRequestRef.current = missionRequest;
  }, [missionRequest]);

  const [auxobjetive, setAuxobjetive] = useState(-1);
  const [tabValue, setTabValue] = useState(TABS.PLANNING);
  const [notification, setNotification] = useState('');

  const {
    previewPlan,
    sendRequest,
    readyToPlan,
    scheduleRequest,
    busy,
    SavePlanning,
    setDefaultPlanning,
  } = usePlanningActions({
    missionRequest,
    markers,
    plannerId,
    setNotification,
    dispatch,
  });
  const [scheduling, setScheduling] = useState(false);
  const [confirmSend, setConfirmSend] = useState(false);

  const {
    setMarkersBase,
    setMarkersElements,
    SetMapMarkers,
    setLocations,
    addLocations,
    setBaseSettings,
    updateObjetive,
  } = usePlanningReduxHandlers({
    dispatch,
    markers,
    missionRequest,
    missionRequestRef,
    shapeNumber,
  });

  // --- Handlers de UI ---

  const readFile = useCallback(
    (e) => {
      const file = e.target.files[0];
      if (!file) return;
      const fileReader = new FileReader();
      fileReader.readAsText(file);
      fileReader.onload = () => {
        let nextRequest = YAML.parse(fileReader.result);
        dispatch(
          sessionActions.updateMarker({
            ...markers,
            bases: nextRequest.markersbase || markers.bases,
            elements: nextRequest.elements || markers.elements,
          }),
        );
        delete nextRequest.markersbase;
        delete nextRequest.elements;
        dispatch(sessionActions.updatePlanning(nextRequest));
      };
    },
    [dispatch, markers],
  );

  const goToBase = useCallback(
    (baseId) => {
      const base = markers.bases.find((b) => b.id === baseId);
      if (base && map?.getContainer()?.isConnected) {
        map.flyTo({ center: [base.longitude, base.latitude], zoom: Math.max(map.getZoom(), 16) });
      }
    },
    [markers.bases],
  );

  const TabHandleChange = useCallback((_event, newTabValue) => {
    setTabValue(newTabValue);
    setShowTitles([TABS.ELEMENTS, TABS.PLANNING, TABS.SETTINGS].includes(newTabValue));
    setShowLines(newTabValue === TABS.ELEMENTS);
    if (newTabValue === TABS.PLANNING) {
      setMoveMarkers(false);
    }
  }, []);

  const handleNavigateBack = useCallback(() => navigate(-1), [navigate]);

  const handleSavePlanning = useCallback(
    () =>
      SavePlanning({ ...missionRequest, markersbase: markers.bases, elements: markers.elements }),
    [SavePlanning, missionRequest, markers.bases, markers.elements],
  );

  const handleSaveGlobalMarkers = useCallback(async () => {
    const response = await setDefaultPlanning({
      ...missionRequest,
      markersbase: markers.bases,
      elements: markers.elements,
    });
    if (response) {
      dispatch(
        sessionActions.updateMarker({
          ...markers,
          bases: response.markersbase,
          elements: response.elements,
        }),
      );
    }
  }, [setDefaultPlanning, missionRequest, markers, dispatch]);

  const handleUpdatePlanningId = useCallback(
    (event) =>
      dispatch(sessionActions.updatePlanning({ ...missionRequest, id: event.target.value })),
    [dispatch, missionRequest],
  );

  const handleUpdatePlanningName = useCallback(
    (event) =>
      dispatch(sessionActions.updatePlanning({ ...missionRequest, name: event.target.value })),
    [dispatch, missionRequest],
  );

  const handleUpdateObjective = useCallback(
    (e, items) => {
      updateObjetive(items[e.target.value]);
      // Which planners can plan it depends on the objective: the choice does not carry over.
      setPlannerId('');
      setShapeNumber(1);
    },
    [updateObjetive],
  );

  const handleGetItems = useCallback(
    (it) => dispatch(sessionActions.updatePlanningObjective(it)),
    [dispatch],
  );

  const handleDeleteMission = useCallback(() => {
    // future implementation
  }, []);

  // --- Effects ---

  useAsyncTask(async () => {
    const objetivoId = missionRequest?.objetivo?.id;
    if (objetivoId === undefined || objetivoId === null) return;
    const schemaAlreadyLoaded = Object.keys(missionRequest?.settingsSchema || {}).length > 0;
    if (auxobjetive === objetivoId && schemaAlreadyLoaded) return;

    setAuxobjetive(objetivoId);
    const response = await fetch(`/api/planning/missionparam/${objetivoId}`);
    if (!response.ok) throw new Error(await response.text());

    const paramsResponse = await response.json();
    if (!paramsResponse.hasOwnProperty('settings')) return;

    const defaultConfig = Object.fromEntries(
      Object.entries(paramsResponse.settings).map(([k, v]) => [k, v.default]),
    );

    const nextRequest = structuredClone(missionRequest);
    nextRequest.settingsSchema = paramsResponse;
    nextRequest.defaultSettings = defaultConfig;
    if (!nextRequest.assignments) nextRequest.assignments = [];
    nextRequest.assignments = nextRequest.assignments.map((a) => ({
      ...a,
      settings: { ...defaultConfig, ...a.settings },
    }));
    dispatch(sessionActions.updatePlanning(nextRequest));
    // missionRequest/dispatch intentionally excluded: this must only re-run when the
    // objetivo (mission type) changes, not on every missionRequest field mutation this
    // same effect causes via updatePlanning — auxobjetive guards re-entrancy
  }, [missionRequest.objetivo, auxobjetive]); // eslint-disable-line @eslint-react/exhaustive-deps

  const isInPlanningTab = tabValue === TABS.PLANNING;
  const effectiveMoveMarkers = !isInPlanningTab && moveMarkers;
  // What a click on the map gives: an element, an empty point (vegetation), or either as a vertex (lines, areas)
  const SelectMarkers = isInPlanningTab && missionRequest.objetivo.id !== 3;
  const CreateMarkers =
    isInPlanningTab &&
    (missionRequest.objetivo.id === 3 || shapeName(missionRequest.objetivo.type) !== undefined);

  const currentSidebarWidth = sidebarOpen ? SIDEBAR_WIDTH : 0;
  const currentDockHeight = dockOpen ? dockHeight : DOCK_BAR_HEIGHT;

  const mapViewport = (
    <Box sx={{ position: 'relative', flex: 1, minWidth: 0, height: '100%' }}>
      <MapView>
        <MapGeofence />
        <MapMissions routes={routeMission} layerTitle="Mission" />
        <MapMarkersCreate
          markers={markers}
          selectMarkers={missionRequest.loc}
          showTitles={showTitles}
          showLines={showLines}
          moveMarkers={effectiveMoveMarkers}
          setMarkers={SetMapMarkers}
          SelectItems={SelectMarkers}
          CreateItems={CreateMarkers}
          setLocations={addLocations}
        />
        <MapPositions
          positions={filteredPositions}
          onClick={null}
          selectedPosition={null}
          showStatus
          layerTitle="Devices"
        />
        <MapDefaultCamera />
        <MapMissionHome />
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
        <MissionViewportToolbar
          viewMode={viewMode}
          onViewModeChange={setViewMode}
          showDragControls={false}
          markerMoveEnabled={effectiveMoveMarkers}
          onMarkerMoveChange={isInPlanningTab ? undefined : setMoveMarkers}
        />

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
          <PlanningToolbar
            onBack={handleNavigateBack}
            onSave={handleSavePlanning}
            onDelete={handleDeleteMission}
            onReadFile={readFile}
          />
          <Tabs
            value={tabValue}
            onChange={TabHandleChange}
            variant="fullWidth"
            aria-label="Planning tabs"
            sx={{
              minHeight: 38,
              borderBottom: 1,
              borderColor: 'divider',
              flexShrink: 0,
              '& .MuiTab-root': {
                minHeight: 38,
                py: 0,
                textTransform: 'none',
                fontSize: '0.8rem',
                fontWeight: 600,
              },
            }}
          >
            <Tab label="Targets" value={TABS.ELEMENTS} />
            <Tab label="Planning" value={TABS.PLANNING} />
            <Tab label="Bases & Assignments" value={TABS.SETTINGS} />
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
            {tabValue === TABS.ELEMENTS && (
              <ElementsTab
                markers={markers}
                setMarkersElements={setMarkersElements}
                onSaveGlobalMarkers={handleSaveGlobalMarkers}
              />
            )}
            {tabValue === TABS.PLANNING && (
              <PlanningTab
                missionRequest={missionRequest}
                markers={markers}
                onUpdateId={handleUpdatePlanningId}
                onUpdateName={handleUpdatePlanningName}
                onUpdateObjective={handleUpdateObjective}
                onGetItems={handleGetItems}
                setLocations={setLocations}
                onAddLocation={addLocations}
                plannerId={plannerId}
                onSelectPlanner={setPlannerId}
                shapeNumber={shapeNumber}
                onNewShape={() => setShapeNumber(nextShapeNumber(missionRequest.loc))}
              />
            )}
            {tabValue === TABS.SETTINGS && (
              <SettingsTab
                missionRequest={missionRequest}
                markers={markers}
                notification={notification}
                onSetBaseSettings={setBaseSettings}
                setMarkersBase={setMarkersBase}
                onGoToBase={goToBase}
                busy={busy}
                onPreview={previewPlan}
                onSchedule={() => {
                  setNotification('');
                  if (readyToPlan()) setScheduling(true);
                }}
                onSend={() => {
                  setNotification('');
                  if (readyToPlan()) setConfirmSend(true);
                }}
                onSaveGlobalMarkers={handleSaveGlobalMarkers}
              />
            )}
          </Box>
        </Paper>
      </div>

      <Tooltip
        title={sidebarOpen ? 'Hide planning panel' : 'Show planning panel'}
        placement="right"
      >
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
            aria-label={sidebarOpen ? 'Hide planning panel' : 'Show planning panel'}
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

      <ScheduleDialog
        open={scheduling}
        title="Schedule a mission"
        description="It is planned now and waits in Schedules until its takeoff."
        canReplan
        onSubmit={scheduleRequest}
        onClose={() => setScheduling(false)}
      />

      <SwipeConfirm
        enable={confirmSend}
        title="Plan and fly"
        description="It is planned now and the vehicles TAKE OFF as soon as the plan arrives, without showing it first"
        text="Slide to Send"
        textUnlocked="Sending"
        onClose={() => setConfirmSend(false)}
        onSucces={() => {
          setConfirmSend(false);
          sendRequest();
        }}
      />

      <MissionBottomDock
        open={dockOpen}
        height={dockHeight}
        leftOffset={currentSidebarWidth}
        onOpenChange={setDockOpen}
        onHeightChange={setDockHeight}
      />
    </div>
  );
};

export default PlanningPage;
