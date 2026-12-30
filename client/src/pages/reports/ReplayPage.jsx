import { useMemo, useState } from 'react';
import { useSelector } from 'react-redux';
import { useLocation, useNavigate } from 'react-router-dom';
import {
  Alert,
  Autocomplete,
  Box,
  Button,
  Chip,
  LinearProgress,
  TextField,
  Typography,
} from '@mui/material';
import HistoryIcon from '@mui/icons-material/History';
import dayjs from 'dayjs';

import { useAsyncTask } from '../../reactHelper';
import PageLayout from '../../common/components/PageLayout';
import {
  fetchRecordings,
  parseReplayQuery,
  replayLink,
  tracksRange,
} from '../../common/util/playback';
import { usePlaybackClock } from '../../common/util/usePlaybackClock';
import { routeColor } from '../../common/util/styles/routeColors';
import PlaybackControls from '../../components/playback/PlaybackControls';
import PlaybackDrones from '../../components/playback/PlaybackDrones';
import PlaybackView from '../../components/playback/PlaybackView';
import { useDeviceNames } from '../../components/playback/useDeviceNames';
import ReportsMenu from './components/ReportsMenu';

// What an <input type="datetime-local"> holds: local time, no zone.
const toInput = (date) => dayjs(date).format('YYYY-MM-DDTHH:mm:ss');

const QUICK_RANGES = [
  { label: 'Last hour', range: () => [dayjs().subtract(1, 'hour'), dayjs()] },
  { label: 'Today', range: () => [dayjs().startOf('day'), dayjs()] },
  {
    label: 'Yesterday',
    range: () => [
      dayjs().subtract(1, 'day').startOf('day'),
      dayjs().subtract(1, 'day').endOf('day'),
    ],
  },
];

const EMPTY = [];

const ReplayForm = ({ query, loading }) => {
  const navigate = useNavigate();
  const devices = useSelector((state) => state.devices.items);
  const [deviceIds, setDeviceIds] = useState(query?.deviceIds ?? EMPTY);
  const [from, setFrom] = useState(() => toInput(query?.from ?? dayjs().subtract(1, 'hour')));
  const [to, setTo] = useState(() => toInput(query?.to ?? dayjs()));

  const validRange = Date.parse(from) < Date.parse(to);

  return (
    <Box
      component="form"
      onSubmit={(event) => {
        event.preventDefault();
        // The URL is the state: it can be shared, and Back goes to the previous replay.
        navigate(replayLink({ deviceIds, from, to }));
      }}
      sx={{ display: 'flex', flexWrap: 'wrap', alignItems: 'center', gap: 1.5, p: 2 }}
    >
      <Autocomplete
        multiple
        size="small"
        limitTags={3}
        options={Object.values(devices).map((device) => device.id)}
        getOptionLabel={(id) => devices[id]?.name ?? `#${id}`}
        value={deviceIds}
        onChange={(_, value) => setDeviceIds(value)}
        renderInput={(params) => <TextField {...params} label="Drones" />}
        sx={{ flex: '1 1 260px', maxWidth: 480 }}
      />
      <TextField
        type="datetime-local"
        size="small"
        label="From"
        value={from}
        onChange={(event) => setFrom(event.target.value)}
        slotProps={{ htmlInput: { step: 1 }, inputLabel: { shrink: true } }}
      />
      <TextField
        type="datetime-local"
        size="small"
        label="To"
        value={to}
        error={!validRange}
        onChange={(event) => setTo(event.target.value)}
        slotProps={{ htmlInput: { step: 1 }, inputLabel: { shrink: true } }}
      />
      <Button
        type="submit"
        variant="contained"
        disabled={deviceIds.length === 0 || !validRange || loading}
      >
        Load
      </Button>
      <Box sx={{ display: 'flex', gap: 0.5, flexWrap: 'wrap' }}>
        {QUICK_RANGES.map(({ label, range }) => (
          <Chip
            key={label}
            label={label}
            size="small"
            variant="outlined"
            onClick={() => {
              const [start, end] = range();
              setFrom(toInput(start));
              setTo(toInput(end));
            }}
          />
        ))}
      </Box>
    </Box>
  );
};

const Player = ({ recordings }) => {
  const names = useDeviceNames(recordings.map((recording) => recording.deviceId));
  const [followId, setFollowId] = useState(null);
  const markers = useSelector((state) => state.session.markers);

  const tracks = useMemo(
    () =>
      recordings.map((recording, index) => ({
        ...recording,
        name: names[index],
        color: routeColor(index),
      })),
    [recordings, names],
  );
  // From the first recorded position to the last one, not the dates asked for: a whole day may hold one short flight.
  const range = useMemo(() => tracksRange(tracks), [tracks]);
  const clock = usePlaybackClock(range, tracks);

  if (!range) {
    return (
      <Alert severity="info" sx={{ m: 2 }}>
        Nothing was recorded for these drones in these dates. The server keeps the most recent
        positions only, so an old flight may already be gone.
      </Alert>
    );
  }

  return (
    <Box sx={{ flex: 1, minHeight: 420, display: 'flex', flexDirection: 'column' }}>
      <Box
        sx={{
          flex: 1,
          minHeight: 0,
          display: 'flex',
          flexDirection: { xs: 'column', md: 'row' },
        }}
      >
        <Box sx={{ flex: 1, minWidth: 0, minHeight: 260 }}>
          <PlaybackView
            tracks={tracks}
            paths={tracks}
            clock={clock}
            followId={followId}
            markers={markers}
          />
        </Box>
        <Box
          sx={{
            width: { xs: 'auto', md: 300 },
            maxHeight: { xs: 220, md: 'none' },
            overflowY: 'auto',
            p: 1,
          }}
        >
          <PlaybackDrones
            tracks={tracks}
            clock={clock}
            followId={followId}
            onFollow={setFollowId}
          />
        </Box>
      </Box>
      <Box sx={{ borderTop: 1, borderColor: 'divider' }}>
        <PlaybackControls clock={clock} tracks={tracks} />
      </Box>
    </Box>
  );
};

const Replay = ({ query }) => {
  const [recordings, setRecordings] = useState(null);
  const [loading, setLoading] = useState(query !== null);

  // One mount per navigation (the `key` below), so there is nothing to clear here.
  useAsyncTask(async ({ signal }) => {
    if (!query) return;
    try {
      setRecordings(await fetchRecordings({ ...query, signal }));
    } finally {
      if (!signal.aborted) setLoading(false);
    }
  }, []);

  return (
    <>
      <ReplayForm query={query} loading={loading} />
      {loading ? <LinearProgress /> : <Box sx={{ borderTop: 1, borderColor: 'divider' }} />}
      {recordings && <Player recordings={recordings} />}
      {!query && (
        <Box
          sx={{
            flex: 1,
            display: 'flex',
            flexDirection: 'column',
            alignItems: 'center',
            justifyContent: 'center',
            gap: 1,
            p: 6,
            color: 'text.secondary',
          }}
        >
          <HistoryIcon fontSize="large" />
          <Typography variant="body2">
            Pick one or more drones and the dates to replay what they flew.
          </Typography>
        </Box>
      )}
    </>
  );
};

/** What some drones did between two dates, with or without a mission: `?deviceId=1,2&from=<ISO>&to=<ISO>`. */
const ReplayPage = () => {
  // Not keyed by the URL: "Load" with the same dates asks again, and today's recording keeps growing.
  const { key, search } = useLocation();
  return (
    <PageLayout menu={<ReportsMenu />} breadcrumbs={['Reports', 'Replay']}>
      <Replay key={key} query={parseReplayQuery(new URLSearchParams(search))} />
    </PageLayout>
  );
};

export default ReplayPage;
