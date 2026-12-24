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
} from './store';
import { eventsActions } from './store/events';
import { loadMissionPlanToEditor } from './common/util/missionPlanLoader';
import { SnackbarProvider, enqueueSnackbar } from 'notistack';
import { eventSeverity } from './common/util/styles/eventStyle';

const logoutCode = 4000;

const SocketController = () => {
  const dispatch = useDispatch();

  const socketRef = useRef();
  const [socketState, setSocketState] = useState(true);

  const handleEvents = useCallback(
    (events) => {
      dispatch(eventsActions.add(events));
      if (events.some((e) => eventSeverity(e.type) === 'error')) {
        new Audio(alarm).play();
      }
      events.forEach((event) => {
        enqueueSnackbar(event.attributes.message ? event.attributes.message : 'unknow error', {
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
      dispatch(sessionActions.updateSocket(true));
      console.log('funcion web socket open');
    };

    socket.onclose = async (event) => {
      console.log('funcion web socket close');
      dispatch(sessionActions.updateSocket(false));
      if (event.code !== logoutCode) {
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
        setTimeout(() => connectSocket(), 60000);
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
        const { planId, ...plan } = data.missionPlan;
        dispatch(missionActions.updateMission(plan));
        // The server says it only for a plan it has stored.
        if (planId != null) dispatch(missionActions.planSaved({ planId }));
        // Server pushed a mission into the editor — drop any active selection.
        dispatch(activeMissionsActions.selectMission(null));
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
        if (missionList.length > 0) {
          const mostRecent = missionList.reduce((latest, m) =>
            new Date(m.initTime) > new Date(latest.initTime) ? m : latest,
          );
          dispatch(activeMissionsActions.selectMission(mostRecent.id));
          loadMissionPlanToEditor(mostRecent.id, dispatch);
        }
      }
      if (tasksRes.ok) {
        dispatch(activeMissionsActions.setTasks(await tasksRes.json()));
      }

      connectSocket();
      return () => {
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
    </>
  );
};

export default connect()(SocketController);
