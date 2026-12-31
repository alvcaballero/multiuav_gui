import { useState, useRef, useCallback } from 'react';
import { useDispatch, connect } from 'react-redux';
import { useAsyncTask } from './reactHelper';
import alarm from './resources/alarm.mp3';
import {
  store,
  devicesActions,
  missionActions,
  sessionActions,
  chatActions,
  activeMissionsActions,
  errorsActions,
  schedulesActions,
  supervisionActions,
} from './store';
import { loadDecisions, loadMissionStatus } from './components/mission/supervisionRequests';
import { getSchedules } from './common/util/missionApi';
import { eventsActions } from './store/events';
import { loadMissionPlanToEditor, showServerPlan } from './common/util/missionPlanLoader';
import { canReplaceEditor, hasUnsavedWork } from './common/util/commandRule';
import { savedPlanIdOf } from './common/util/missionConvert';
import IncomingPlanNotice from './components/mission/IncomingPlanNotice';
import { SnackbarProvider, enqueueSnackbar } from 'notistack';
import { eventSeverity } from './common/util/styles/eventStyle';
import { reconnectDelay } from './common/util/reconnectDelay';

const logoutCode = 4000;

const SocketController = () => {
  const dispatch = useDispatch();

  const socketRef = useRef();
  const reconnectRef = useRef(false);
  const retryRef = useRef({ timer: null, attempt: 0, stopped: false });
  const [socketState, setSocketState] = useState(true);

  // What may have changed while there was no socket. Missions only on a reconnection (the mount has just read them):
  // the store is replaced, and neither the selection nor the editor is touched.
  const refresh = useCallback(
    async (reconnection) => {
      try {
        dispatch(schedulesActions.setSchedules(await getSchedules()));
      } catch (error) {
        dispatch(errorsActions.push(`Could not read schedules: ${error.message}`));
      }
      loadDecisions(dispatch);
      // Open incidents of what is flying: the Events only say the changes from now on.
      const readRunning = () => {
        for (const mission of Object.values(store.getState().activeMissions.items)) {
          if (mission.status === 'running') loadMissionStatus(mission.id, dispatch);
        }
      };
      if (!reconnection) {
        readRunning();
        return;
      }
      try {
        const [missionsRes, tasksRes] = await Promise.all([
          fetch('/api/missions'),
          fetch('/api/missions/tasks'),
        ]);
        if (!missionsRes.ok || !tasksRes.ok) throw new Error('refused');
        const missions = await missionsRes.json();
        const tasks = await tasksRes.json();
        dispatch(activeMissionsActions.setMissions([missions].flat().filter(Boolean)));
        dispatch(activeMissionsActions.setTasks(tasks));
        readRunning();
      } catch {
        dispatch(errorsActions.push('Could not refresh the missions after reconnecting'));
      }
    },
    [dispatch],
  );

  const handleEvents = useCallback(
    (events) => {
      dispatch(eventsActions.add(events));
      dispatch(supervisionActions.incidentEvents({ events, now: Date.now() }));
      if (events.some((e) => eventSeverity(e.type) === 'error')) {
        new Audio(alarm).play();
      }
      events.forEach((event) => {
        const message = event.attributes.message || 'unknow error';
        const who =
          event.type === 'mission_incident' && store.getState().devices.items[event.deviceId]?.name;
        enqueueSnackbar(who ? `${who}: ${message}` : message, {
          variant: eventSeverity(event.type),
          autoHideDuration: 3000,
          persist: false,
        });
      });
    },
    [dispatch],
  );

  const connectSocket = () => {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const socket = new WebSocket(`${protocol}//${window.location.host}/api/socket`);
    console.log(`${protocol}//${window.location.host}/api/socket`);
    //const socket = new WebSocket(`${protocol}//${window.location.host}`);
    // Camera frames arrive as binary WS messages (see SocketCameraCanvas); this
    // JSON handler ignores them via the type guard below, but binaryType still
    // needs to be arraybuffer so those listeners get an ArrayBuffer, not a Blob.
    socket.binaryType = 'arraybuffer';
    socketRef.current = socket;
    window.websocket = socket; // Store socket reference globally for sendChatMessage
    console.log('funcion web socket');

    socket.onopen = () => {
      retryRef.current.attempt = 0;
      dispatch(sessionActions.updateSocket(true));
      console.log('funcion web socket open');
      refresh(reconnectRef.current);
      reconnectRef.current = true;
    };

    socket.onclose = async (event) => {
      console.log('funcion web socket close');
      dispatch(sessionActions.updateSocket(false));
      const retry = retryRef.current;
      if (event.code !== logoutCode && !retry.stopped) {
        // Scheduled before the requests below: with the link down they can take long to fail.
        retry.timer = setTimeout(connectSocket, reconnectDelay(retry.attempt));
        retry.attempt += 1;
        try {
          const devicesResponse = await fetch('/api/devices');
          if (devicesResponse.ok) {
            dispatch(devicesActions.update(await devicesResponse.json()));
          }
          const positionsResponse = await fetch('/api/positions');
          if (positionsResponse.ok) {
            dispatch(sessionActions.updatePositions(await positionsResponse.json()));
          }
          if (devicesResponse.status === 401 || positionsResponse.status === 401) {
            //navigate('/login');
          }
        } catch {
          // ignore errors
        }
      }
    };

    socket.onmessage = (event) => {
      // Binary frames (camera) are handled by their own listeners; not JSON.
      if (typeof event.data !== 'string') return;
      const data = JSON.parse(event.data);
      if (data.devices) {
        dispatch(devicesActions.update(data.devices));
      }
      if (data.positions) {
        dispatch(sessionActions.updatePositions(data.positions));
      }
      if (data.server) {
        const isRosConnected = data.server.rosState === 'connect';
        dispatch(sessionActions.updateServerROS(isRosConnected));
        // Sent only when MQTT is enabled on the server: no field, no chip.
        const { mqttState } = data.server;
        dispatch(
          sessionActions.updateServerMQTT(mqttState == null ? null : mqttState === 'connect'),
        );
      }
      if (data.events) {
        handleEvents(data.events);
      }
      if (data.markers) {
        dispatch(sessionActions.updateMarker(data.markers));
      }
      if (data.planning) {
        dispatch(sessionActions.updatePlanning(data.planning));
      }
      if (data.chat) {
        dispatch(chatActions.addMessage(data.chat));
      }
      if (data.chatCreated) {
        dispatch(chatActions.setActiveChat(data.chatCreated.chatId));
      }
      if (data.chatToolApproval) {
        const { chatId, kind, requests, resolutions, failures } = data.chatToolApproval;
        if (kind === 'requested') {
          dispatch(chatActions.addPendingApprovals({ chatId, requests }));
        } else if (kind === 'resolved') {
          dispatch(chatActions.resolveApprovals({ chatId, resolutions }));
        } else if (kind === 'failed') {
          dispatch(chatActions.setApprovalFailures({ failures }));
        }
      }
      if (data.chatActivity) {
        dispatch(chatActions.setChatActivity(data.chatActivity));
      }
      if (data.chatBusy) {
        dispatch(chatActions.setChatBusy(data.chatBusy));
      }
      if (data.missionPlan) {
        const { mission, activeMissions } = store.getState();
        const { planId } = data.missionPlan;
        // Already on screen and not edited: nothing to change, and the selection stays.
        if (planId == null || savedPlanIdOf(mission) !== planId) {
          if (canReplaceEditor({ editor: mission, ...activeMissions })) {
            showServerPlan(data.missionPlan, dispatch);
          } else {
            dispatch(missionActions.planReceived(data.missionPlan));
          }
        }
      }
      if (data.missionDecision) {
        dispatch(supervisionActions.upsertDecision({ row: data.missionDecision, now: Date.now() }));
      }
      if (data.scheduleUpdated) {
        dispatch(schedulesActions.upsertSchedule(data.scheduleUpdated));
      }
      if (data.missionUpdated) {
        dispatch(activeMissionsActions.upsertMission(data.missionUpdated));
      }
      if (data.taskUpdated) {
        const { missionId } = data.taskUpdated;
        const known = store.getState().activeMissions.items[missionId];
        if (!known) {
          // Task arrived before initial fetch or before its missionUpdated — fetch it now
          Promise.all([
            fetch(`/api/missions?id=${missionId}`).then((r) => (r.ok ? r.json() : null)),
            fetch(`/api/missions/tasks?missionId=${missionId}`).then((r) =>
              r.ok ? r.json() : null,
            ),
          ]).then(([mission, tasks]) => {
            if (mission)
              dispatch(
                activeMissionsActions.upsertMission(Array.isArray(mission) ? mission[0] : mission),
              );
            if (tasks) dispatch(activeMissionsActions.setTasks(tasks));
          });
        }
        dispatch(activeMissionsActions.upsertTask(data.taskUpdated));
      }
    };
  };

  useAsyncTask(async () => {
    if (socketState) {
      setSocketState(false);

      const [devicesRes, missionsRes, tasksRes] = await Promise.all([
        fetch('/api/devices'),
        fetch('/api/missions'),
        fetch('/api/missions/tasks'),
      ]);

      if (devicesRes.ok) {
        dispatch(devicesActions.refresh(await devicesRes.json()));
      } else {
        throw Error(await devicesRes.text());
      }
      if (missionsRes.ok) {
        const missions = await missionsRes.json();
        const missionList = Array.isArray(missions) ? missions : [missions].filter(Boolean);
        dispatch(activeMissionsActions.setMissions(missionList));

        // Pre-select the most recent active mission so the tracking panel opens
        // showing something useful right away, instead of nothing selected — and
        // load its plan into the editor/map, same as clicking it manually would.
        // This runs on mount only (a reconnect just reopens the socket), but a mount can happen again with work
        // in the editor: then nothing is selected nor loaded.
        const state = store.getState();
        const free = canReplaceEditor({ editor: state.mission, ...state.activeMissions });
        if (missionList.length > 0 && free) {
          const mostRecent = missionList.reduce((latest, m) =>
            new Date(m.initTime) > new Date(latest.initTime) ? m : latest,
          );
          dispatch(activeMissionsActions.selectMission(mostRecent.id));
          loadMissionPlanToEditor(mostRecent.id, dispatch, () => {
            // The plan arrives later: the operator may have started working or picked another mission.
            const now = store.getState();
            return (
              !hasUnsavedWork(now.mission) && now.activeMissions.selectedMissionId === mostRecent.id
            );
          });
        }
      }
      if (tasksRes.ok) {
        dispatch(activeMissionsActions.setTasks(await tasksRes.json()));
      }

      retryRef.current.stopped = false;
      connectSocket();
      return () => {
        // A closed socket has no close event left to stop a pending retry.
        retryRef.current.stopped = true;
        clearTimeout(retryRef.current.timer);
        const socket = socketRef.current;
        if (socket) {
          socket.close(logoutCode);
        }
      };
    }
    return null;
    // connectSocket/socketState intentionally excluded: this must run once on
    // mount only; dispatch is injected internally by useAsyncTask, see reactHelper.js
  }, []); // eslint-disable-line @eslint-react/exhaustive-deps

  return (
    <>
      <SnackbarProvider
        preventDuplicate
        maxSnack={6}
        autoHideDuration={5000}
        anchorOrigin={{
          vertical: 'bottom',
          horizontal: 'right',
        }}
      />
      <IncomingPlanNotice />
    </>
  );
};

export default connect()(SocketController);
