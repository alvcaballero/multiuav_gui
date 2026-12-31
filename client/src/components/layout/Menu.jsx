import { memo, useCallback, useState } from 'react';
import { useNavigate, useLocation } from 'react-router-dom';
import { useSelector, useDispatch, useStore } from 'react-redux';
import { makeStyles } from 'tss-react/mui';

import { map } from '../../map/core/mapInstance';
import { usePreference } from '../../common/util/preferences';
import { useMissionFile } from '../../common/util/useMissionFile';
import { missionActions as supervisionOrders } from '../../common/util/supervisionRules';
import { requestOrder } from '../mission/supervisionRequests';
import { missionActions, sessionActions, getCommandBlock, schedulesActions } from '../../store';
import { isWaitingForPerson, screenPlanBlock } from '../../common/util/scheduleRules';
import LaunchConfirm from '../schedule/LaunchConfirm';
import { isPlanBlock } from '../../common/util/commandRule';
import CommandConfirm from '../mission/CommandConfirm';
import { useShowMissionPlan } from '../mission/useShowMissionPlan';
import { getMissionCentroid } from '../../common/util/missionGeo';
import { missionWpProgress } from '../../common/util/deviceHealth';
import SwipeConfirm from '../../common/components/SwipeConfirm';
import { NO_PLAN_NAME } from '../../store/mission';
import { useLoadMission } from '../mission/useLoadMission';
import MissionDetailPopover from './menu/MissionDetailPopover';
import ActiveMissionsPopover from './menu/ActiveMissionsPopover';
import EventsPopover from './menu/EventsPopover';
import MenuLeftGroup from './menu/MenuLeftGroup';
import MenuCenterStatus from './menu/MenuCenterStatus';
import MenuRightGroup from './menu/MenuRightGroup';

const useStyles = makeStyles()((theme) => ({
  toolbar: {
    height: '36px',
    background: `linear-gradient(180deg, ${theme.palette.toolbar.top} 0%, ${theme.palette.toolbar.bottom} 100%)`,
    borderBottom: `1px solid ${theme.palette.toolbar.border}`,
    boxShadow: theme.palette.toolbar.shadow,
    display: 'flex',
    alignItems: 'center',
    flexShrink: 0,
    userSelect: 'none',
  },
  leftGroup: {
    display: 'flex',
    alignItems: 'center',
    gap: '1px',
    paddingLeft: '6px',
    flex: '1 1 0',
    minWidth: 0,
  },
  rightGroup: {
    display: 'flex',
    alignItems: 'center',
    gap: '2px',
    paddingRight: '8px',
    flex: '1 1 0',
    minWidth: 0,
    justifyContent: 'flex-end',
  },
  center: {
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    flexShrink: 0,
    padding: '0 8px',
  },
  vDivider: {
    width: '1px',
    height: '18px',
    backgroundColor: theme.palette.toolbar.separator,
    margin: '0 5px',
    flexShrink: 0,
  },
  iconBtn: {
    color: theme.palette.grey[600],
    padding: '4px',
    borderRadius: '5px',
    '&:hover': {
      backgroundColor: theme.palette.toolbar.hover,
      color: theme.palette.grey[900],
    },
    '&.Mui-disabled': { color: theme.palette.grey[400] },
  },
  stopBtn: {
    color: theme.palette.missionControl.stop,
    padding: '4px',
    borderRadius: '5px',
    '&:hover': { backgroundColor: theme.palette.missionControl.stopHover },
    '&.Mui-disabled': { color: theme.palette.grey[400] },
  },
  pauseBtn: {
    color: theme.palette.missionControl.pause,
    padding: '4px',
    borderRadius: '5px',
    '&:hover': { backgroundColor: theme.palette.missionControl.pauseHover },
    '&.Mui-disabled': { color: theme.palette.grey[400] },
  },
  resumeBtn: {
    color: theme.palette.missionControl.resume,
    padding: '4px',
    borderRadius: '5px',
    '&:hover': { backgroundColor: theme.palette.missionControl.resumeHover },
    '&.Mui-disabled': { color: theme.palette.grey[400] },
  },
  rosChip: {
    height: '20px',
    fontSize: '10px',
    fontWeight: 600,
    letterSpacing: '0.3px',
    cursor: 'default',
    flexShrink: 0,
  },
  loadBtn: {
    height: '24px',
    fontSize: '11px',
    fontWeight: 600,
    textTransform: 'none',
    borderRadius: '5px',
    paddingLeft: '8px',
    paddingRight: '8px',
    color: theme.palette.grey[700],
    border: `1px solid ${theme.palette.grey[400]}`,
    '&:hover': {
      backgroundColor: theme.palette.grey[200],
      border: `1px solid ${theme.palette.grey[500]}`,
    },
    '&.Mui-disabled': {
      color: theme.palette.grey[400],
      border: `1px solid ${theme.palette.grey[300]}`,
    },
  },
  flyBtn: {
    height: '24px',
    fontSize: '11px',
    fontWeight: 600,
    textTransform: 'none',
    borderRadius: '5px',
    paddingLeft: '8px',
    paddingRight: '8px',
    background: `linear-gradient(135deg, ${theme.palette.missionControl.fly} 0%, ${theme.palette.missionControl.flyEnd} 100%)`,
    color: theme.palette.common.white,
    border: 'none',
    '&:hover': {
      background: `linear-gradient(135deg, ${theme.palette.missionControl.flyHover} 0%, ${theme.palette.missionControl.fly} 100%)`,
    },
    '&.Mui-disabled': { background: theme.palette.grey[300], color: theme.palette.grey[500] },
  },
  toggleBtn: {
    height: '24px',
    fontSize: '11px',
    fontWeight: 600,
    textTransform: 'none',
    borderRadius: '5px',
    paddingLeft: '7px',
    paddingRight: '7px',
    color: theme.palette.grey[700],
    border: `1px solid ${theme.palette.grey[400]}`,
    '&:hover': {
      backgroundColor: theme.palette.grey[200],
      border: `1px solid ${theme.palette.grey[500]}`,
    },
  },
}));

const MenuComponent = () => {
  const { classes } = useStyles();
  const navigate = useNavigate();
  const dispatch = useDispatch();
  const store = useStore();
  const location = useLocation();
  const is3D = location.pathname === '/3Dview';

  const handleMissionFile = useMissionFile();

  const missionName = useSelector((state) => state.mission.name);
  const missionHome = useSelector((state) => state.mission.home);
  const socketState = useSelector((state) => state.session.socket);
  const activeMissions = useSelector((state) => state.activeMissions.items);
  const selectedMissionId = useSelector((state) => state.activeMissions.selectedMissionId);
  const events = useSelector((state) => state.events.items);

  const defaultLatitude = usePreference('latitude');
  const defaultLongitude = usePreference('longitude');
  const defaultZoom = usePreference('zoom', 10);

  const commandBlocked = useSelector((state) => getCommandBlock(state));
  const screenBlocked = useSelector((state) => screenPlanBlock(state.mission));
  const waitingCount = useSelector(
    (state) => Object.values(state.schedules.items).filter(isWaitingForPerson).length,
  );
  const [confirmLaunch, setConfirmLaunch] = useState(false);
  const { showMissionPlan, discardDialog } = useShowMissionPlan();
  // `loading` guards against a double click firing the load twice (duplicate Mission/Plan/Route rows server-side and
  // configureMission re-sent to the same drones); the hook also asks about a low battery first.
  const {
    loadMission: handleLoadMission,
    loading: loadingMission,
    lowBatteryDialog,
  } = useLoadMission();
  // The selected mission only, through the server: never a raw command to the whole fleet.
  const orderSelected = useCallback(
    (order) => {
      const { items, selectedMissionId: id } = store.getState().activeMissions;
      if (!items[id]) return;
      const { resumes } = supervisionOrders(items[id]);
      requestOrder({ scope: 'mission', id, order, resumes }, dispatch);
    },
    [store, dispatch],
  );
  const handleAbortMission = useCallback(() => orderSelected('abort'), [orderSelected]);
  const handlePauseMission = useCallback(() => orderSelected('pause'), [orderSelected]);
  const handleResumeMission = useCallback(() => orderSelected('resume'), [orderSelected]);

  const hasMission = Boolean(missionName && missionName !== NO_PLAN_NAME);

  // Status shown reflects the selected mission; fall back to any running one so
  // the controls stay meaningful when nothing is explicitly selected.
  const selectedMission = selectedMissionId != null ? activeMissions[selectedMissionId] : null;
  const currentStatus = selectedMission?.status ?? null;
  const orders = selectedMission ? supervisionOrders(selectedMission) : null;
  const wpProgress = missionWpProgress(selectedMission);

  const [eventsLastSeen, setEventsLastSeen] = useState(() => Date.now());
  const unseenErrors = events.filter(
    (e) => e.type === 'error' && new Date(e.eventTime).getTime() > eventsLastSeen,
  );

  const [missionsLastSeen, setMissionsLastSeen] = useState(() => Date.now());
  const unseenMissions = Object.values(activeMissions).filter(
    (m) => m.initTime && new Date(m.initTime).getTime() > missionsLastSeen,
  );

  const readFile = useCallback((e) => handleMissionFile(e.target.files[0]), [handleMissionFile]);

  const goHome = useCallback(() => {
    if (is3D || !map) return;
    map.easeTo({
      center: [defaultLongitude, defaultLatitude],
      zoom: Math.max(map.getZoom(), defaultZoom),
      offset: [0, -1 / 2],
    });
  }, [is3D, defaultLongitude, defaultLatitude, defaultZoom]);

  const goToMission = useCallback(() => {
    if (is3D || !map || !missionHome) return;
    map.easeTo({
      center: [missionHome[1], missionHome[0]],
      zoom: Math.max(map.getZoom(), defaultZoom),
      offset: [0, -1 / 2],
    });
  }, [is3D, missionHome, defaultZoom]);

  // Centra el origen 3D en el centroide de la misión actual antes de abrir la vista 3D,
  // igual que hace el Pegman al soltarse sobre un punto del mapa 2D.
  const goto3DView = useCallback(() => {
    const centroid = getMissionCentroid(store.getState().mission.route);
    if (centroid) {
      dispatch(sessionActions.updateScene3dOrigin(centroid));
    }
    navigate('/3Dview');
  }, [store, dispatch, navigate]);

  const [missionsAnchor, setMissionsAnchor] = useState(null);
  const [eventsAnchor, setEventsAnchor] = useState(null);
  const [missionDetailAnchor, setMissionDetailAnchor] = useState(null);
  const [confirmFly, setConfirmFly] = useState(false);
  const [confirmClear, setConfirmClear] = useState(false);

  const openEvents = useCallback((e) => {
    setEventsAnchor(e.currentTarget);
    setEventsLastSeen(Date.now());
  }, []);

  const openClearConfirm = useCallback(() => setConfirmClear(true), []);
  const openMissionDetail = useCallback((e) => setMissionDetailAnchor(e.currentTarget), []);
  const openFlyConfirm = useCallback(() => setConfirmFly(true), []);
  const navigateToPlanning = useCallback(() => navigate('/planning'), [navigate]);
  const navigateToMission = useCallback(() => navigate('/mission'), [navigate]);
  const toggleView = useCallback(
    () => (is3D ? navigate('/') : goto3DView()),
    [is3D, navigate, goto3DView],
  );
  const openActiveMissions = useCallback((e) => {
    setMissionsAnchor(e.currentTarget);
    setMissionsLastSeen(Date.now());
  }, []);

  return (
    <header className={classes.toolbar}>
      <MenuLeftGroup
        classes={classes}
        socketState={socketState}
        is3D={is3D}
        hasMission={hasMission}
        onGoHome={goHome}
        onOpenFile={readFile}
        onClearMission={openClearConfirm}
      />

      <MenuCenterStatus
        classes={classes}
        hasMission={hasMission}
        is3D={is3D}
        missionName={missionName}
        currentStatus={currentStatus}
        wpProgress={wpProgress}
        onGoToMission={goToMission}
        onOpenMissionDetail={openMissionDetail}
      />

      <MenuRightGroup
        classes={classes}
        is3D={is3D}
        hasMission={hasMission}
        loadingMission={loadingMission}
        canPause={Boolean(orders?.pause)}
        canResume={Boolean(orders?.resume)}
        canAbort={Boolean(orders?.abort)}
        unseenErrorsCount={unseenErrors.length}
        unseenMissionsCount={unseenMissions.length}
        waitingCount={waitingCount}
        onLoadMission={handleLoadMission}
        commandBlocked={commandBlocked}
        onShowPlan={
          selectedMission && isPlanBlock(commandBlocked)
            ? () => showMissionPlan(selectedMission)
            : null
        }
        onRequestFly={openFlyConfirm}
        screenBlocked={screenBlocked}
        onRequestLaunch={() => setConfirmLaunch(true)}
        onSchedule={() => dispatch(schedulesActions.openPlanDialog())}
        onNavigateSchedules={() => navigate('/schedules')}
        onPauseMission={handlePauseMission}
        onResumeMission={handleResumeMission}
        onAbortMission={handleAbortMission}
        onNavigatePlanning={navigateToPlanning}
        onNavigateMission={navigateToMission}
        onToggleView={toggleView}
        onOpenActiveMissions={openActiveMissions}
        onOpenEvents={openEvents}
      />

      {/* ── Popovers ── */}
      <MissionDetailPopover
        anchor={missionDetailAnchor}
        onClose={() => setMissionDetailAnchor(null)}
        onClear={openClearConfirm}
      />
      {/* Reviewing a schedule closes the popover: the plan and its confirmation go over the map */}
      <ActiveMissionsPopover anchor={missionsAnchor} onClose={() => setMissionsAnchor(null)} />
      <EventsPopover anchor={eventsAnchor} onClose={() => setEventsAnchor(null)} />

      {/* ── Confirmaciones ── */}
      {lowBatteryDialog}
      <CommandConfirm open={confirmFly} onClose={() => setConfirmFly(false)} />
      <LaunchConfirm open={confirmLaunch} onClose={() => setConfirmLaunch(false)} />
      {discardDialog}
      <SwipeConfirm
        enable={confirmClear}
        title="Clear plan"
        description="Remove the plan from the editor. Missions already loaded are not touched"
        text="Slide to Clear Plan"
        textUnlocked="Cleared"
        onClose={() => setConfirmClear(false)}
        onSucces={() => {
          setConfirmClear(false);
          dispatch(missionActions.clearMission());
        }}
      />
    </header>
  );
};

export const Menu = memo(MenuComponent);
