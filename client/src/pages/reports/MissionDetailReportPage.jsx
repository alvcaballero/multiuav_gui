import { useMemo, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import { Link, useNavigate, useParams } from 'react-router-dom';
import {
  Alert,
  AppBar,
  Box,
  Button,
  Container,
  IconButton,
  LinearProgress,
  Stack,
  Toolbar,
  Typography,
} from '@mui/material';
import ArrowBackIcon from '@mui/icons-material/ArrowBack';
import HistoryIcon from '@mui/icons-material/History';

import { useAsyncTask } from '../../reactHelper';
import fetchOrThrow from '../../common/util/fetchOrThrow';
import { RuteConvert } from '../../common/util/missionConvert';
import { fetchRecordings, replayLink, tracksRange } from '../../common/util/playback';
import { routeColor, routeColorKey } from '../../common/util/styles/routeColors';
import { usePlaybackClock } from '../../common/util/usePlaybackClock';
import { useDeviceNames } from '../../components/playback/useDeviceNames';
import ImageFull from './missionDetailReport/ImageFull';
import MissionSummarySection from './missionDetailReport/MissionSummarySection';
import MissionTasksSection from './missionDetailReport/MissionTasksSection';
import MissionMapPanel from './missionDetailReport/MissionMapPanel';
import { taskFlew, taskWindow } from './missionDetailReport/reportFormat';

const EMPTY = [];

const fetchJson = async (url, signal) => (await fetchOrThrow(url, { signal })).json();

// Planned path: legacy plans carry route[], task-graph plans tasks[]. Both as editor routes, with the uav's name.
const planRoutes = (plan) => {
  if (Array.isArray(plan?.tasks) || Array.isArray(plan?.route)) {
    return RuteConvert(Array.isArray(plan.tasks) ? plan : { ...plan, version: '3' });
  }
  return EMPTY;
};

/** The whole time the mission took, from its tasks; null without any. */
const missionWindow = (mission, tasks) => {
  if (!tasks?.length) return null;
  const windows = tasks.map((task) => taskWindow(task, mission));
  return {
    from: Math.min(...windows.map(({ start }) => start)),
    to: Math.max(...windows.map(({ end }) => end)),
  };
};

const missionDevices = (tasks) => [
  ...new Set((tasks ?? []).map((task) => task.deviceId).filter((id) => id != null)),
];

const MissionReport = ({ id }) => {
  const mapRef = useRef(null);
  const devices = useSelector((state) => state.devices.items);
  // Missions are historical: they can reference devices that no longer exist in the store.
  const deviceName = (deviceId) => devices[deviceId]?.name ?? `#${deviceId}`;

  // undefined while it loads, null when there is no such mission.
  const [mission, setMission] = useState(undefined);
  // What it flew (its plan), and what was asked: null for a mission loaded by hand.
  const [plan, setPlan] = useState(null);
  const [plannerWarnings, setPlannerWarnings] = useState(EMPTY);
  const [request, setRequest] = useState(null);
  const [tasks, setTasks] = useState(null);
  const [files, setFiles] = useState(null);
  const [selectFile, setSelectFile] = useState(null);
  const [events, setEvents] = useState(null);
  const [recordings, setRecordings] = useState(EMPTY);
  // The dates of the recording, for the replay page.
  const [flight, setFlight] = useState(null);
  const [tabValue, setTabValue] = useState('plan');

  // Each part on its own: a plan or a file list that fails does not take the rest of the report with it.
  useAsyncTask(
    async ({ signal }) => {
      const loaded = await fetchJson(`/api/missions?id=${id}`, signal);
      setMission(loaded);
      if (!loaded) return;
      const loadedTasks = await fetchJson(`/api/missions/tasks?missionId=${id}`, signal);
      setTasks(loadedTasks);
      const range = missionWindow(loaded, loadedTasks);
      if (!range) return;
      setFlight(range);
      setRecordings(
        await fetchRecordings({ deviceIds: missionDevices(loadedTasks), ...range, signal }),
      );
    },
    [id],
  );

  useAsyncTask(
    async ({ signal }) => {
      if (mission?.planId == null) return;
      const { missionData, requestId, warnings } = await fetchJson(
        `/api/missions/plans/${mission.planId}`,
        signal,
      );
      setPlan(missionData);
      setPlannerWarnings(warnings ?? EMPTY);
      if (requestId != null) {
        setRequest(await fetchJson(`/api/missions/requests/${requestId}`, signal));
      }
    },
    [mission?.planId],
  );

  useAsyncTask(
    async ({ signal }) => setFiles(await fetchJson(`/api/files/get?missionId=${id}`, signal)),
    [id],
  );

  // Events carry no taskId of their own, only deviceId + eventTime, so every event of the mission's time is fetched
  // once here and MissionTasksSection narrows it down per task.
  useAsyncTask(
    async ({ signal }) => {
      if (!flight) return;
      const params = new URLSearchParams({
        from: new Date(flight.from).toISOString(),
        to: new Date(flight.to).toISOString(),
      });
      setEvents(await fetchJson(`/api/events?${params}`, signal));
    },
    [flight],
  );

  const routes = useMemo(() => planRoutes(plan), [plan]);

  const markers = useMemo(
    () => ({
      bases: Object.values(request?.devices ?? {})
        .filter((device) => device?.settings?.base)
        .map((device) => ({
          id: device.id,
          latitude: device.settings.base[0],
          longitude: device.settings.base[1],
        })),
      elements: (request?.locations ?? []).map((item) => ({ ...item, type: 'locPoint' })),
    }),
    [request],
  );

  // Drawn in its planned route's color. A legacy route[] has no task_id: RuteConvert names its routes T1..Tn in
  // order, like the server named its tasks.
  const taskColors = useMemo(
    () =>
      new Map(
        (tasks ?? []).map((task) => {
          const index = routes.findIndex((route) => route.task_id === task.taskKey);
          return [task.id, routeColor(index < 0 ? null : routeColorKey(routes[index], index))];
        }),
      ),
    [tasks, routes],
  );

  // One track per drone, for the whole mission: what moves in the playback, also between its tasks.
  const names = useDeviceNames(recordings.map((recording) => recording.deviceId));
  const tracks = useMemo(
    () =>
      recordings.map((recording, index) => ({
        ...recording,
        name: names[index],
        color: taskColors.get(tasks?.find((task) => task.deviceId === recording.deviceId)?.id),
      })),
    [recordings, names, tasks, taskColors],
  );

  // What was flown, one line per task in the color of its route. A drone whose tasks never got to fly but that did
  // move is still drawn, in its own color.
  const paths = useMemo(
    () =>
      tracks.flatMap((track) => {
        const flown = (tasks ?? [])
          .filter((task) => task.deviceId === track.deviceId && taskFlew(task, mission))
          .map((task) => {
            const { start, end } = taskWindow(task, mission);
            return {
              color: taskColors.get(task.id),
              samples: track.samples.filter(({ time }) => time >= start && time <= end),
            };
          });
        return flown.length > 0 ? flown : [track];
      }),
    [tracks, tasks, mission, taskColors],
  );

  const startPositions = useMemo(
    () =>
      Object.fromEntries(
        tracks
          .filter((track) => track.samples.length > 0)
          .map((track) => [track.deviceId, track.samples[0]]),
      ),
    [tracks],
  );

  const range = useMemo(() => tracksRange(tracks), [tracks]);
  const clock = usePlaybackClock(range, tracks);

  const showTime = (time) => {
    clock.pause();
    clock.seek(time);
    setTabValue('playback');
    mapRef.current?.scrollIntoView({ behavior: 'smooth', block: 'start' });
  };

  if (mission === undefined) return <LinearProgress />;
  if (mission === null) {
    return (
      <Alert severity="warning" sx={{ m: 3 }}>
        {`There is no mission ${id}.`}
      </Alert>
    );
  }

  return (
    <Box sx={{ overflow: 'auto', py: 2 }}>
      <Container maxWidth="xl">
        <Stack spacing={2}>
          <MissionSummarySection
            mission={mission}
            plannerWarnings={plannerWarnings}
            tasks={tasks}
            deviceName={deviceName}
          />
          <Box ref={mapRef}>
            <Box sx={{ display: 'flex', alignItems: 'center', mb: 1 }}>
              <Typography variant="h6" sx={{ flex: 1 }}>
                Mission map
              </Typography>
              <Button
                component={Link}
                to={flight ? replayLink({ deviceIds: missionDevices(tasks), ...flight }) : '#'}
                disabled={!flight || missionDevices(tasks).length === 0}
                startIcon={<HistoryIcon />}
              >
                Open in Replay
              </Button>
            </Box>
            <MissionMapPanel
              plan={plan}
              request={request}
              routes={routes}
              markers={markers}
              tracks={tracks}
              paths={paths}
              startPositions={startPositions}
              clock={clock}
              tabValue={tabValue}
              onTabChange={(_, value) => setTabValue(value)}
            />
          </Box>
          {tasks && (
            <MissionTasksSection
              mission={mission}
              tasks={tasks}
              files={files}
              events={events}
              deviceName={deviceName}
              onSelectFile={setSelectFile}
              onShowTime={range ? showTime : undefined}
            />
          )}
        </Stack>
      </Container>
      <ImageFull file={selectFile} closecard={() => setSelectFile(null)} />
    </Box>
  );
};

const MissionDetailReportPage = () => {
  const navigate = useNavigate();
  const { id } = useParams();

  return (
    <Box sx={{ height: 1, display: 'flex', flexDirection: 'column' }}>
      <AppBar position="sticky" color="inherit">
        <Toolbar>
          <IconButton
            color="inherit"
            edge="start"
            title="Back"
            sx={{ mr: 2 }}
            onClick={() => navigate(-1)}
          >
            <ArrowBackIcon />
          </IconButton>
          <Typography variant="h6" component="div" noWrap>
            {`Mission report · ${id}`}
          </Typography>
        </Toolbar>
      </AppBar>
      <MissionReport key={id} id={id} />
    </Box>
  );
};

export default MissionDetailReportPage;
