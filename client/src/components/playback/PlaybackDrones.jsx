import { Alert, Box, IconButton, Paper, Stack, Typography } from '@mui/material';
import CenterFocusStrongIcon from '@mui/icons-material/CenterFocusStrong';

import { formatTime } from '../../common/util/formatter';
import { ALTITUDE_REFERENCE, heightOf } from '../../common/util/homeGeometry';
import { positionAt, TRACK_STATE } from '../../common/util/playback';
import { usePlaybackState } from '../../common/util/usePlaybackClock';
import { modeLabel, phaseLabel } from '../../common/util/vehicleState';

const HEIGHT_LABEL = {
  [ALTITUDE_REFERENCE.HOME]: 'Height over home',
  [ALTITUDE_REFERENCE.LOCAL]: 'Height over takeoff',
  [ALTITUDE_REFERENCE.AMSL]: 'Height AMSL',
};

const Reading = ({ label, value }) => (
  <Box sx={{ minWidth: 0 }}>
    <Typography variant="caption" color="text.secondary" noWrap sx={{ display: 'block' }}>
      {label}
    </Typography>
    <Typography variant="body2" sx={{ fontVariantNumeric: 'tabular-nums' }}>
      {value ?? '—'}
    </Typography>
  </Box>
);

const statusText = (track, state, position) => {
  if (track.samples.length === 0) return 'No recording in these dates';
  if (state === TRACK_STATE.BEFORE) {
    return `Recording starts at ${formatTime(track.samples[0].time, 'time')}`;
  }
  if (state === TRACK_STATE.GAP) {
    return `No data: last seen at ${formatTime(position.time, 'time')}`;
  }
  return null;
};

const DroneReadings = ({ track, time, followed, onFollow }) => {
  const { state, position } = positionAt(track.samples, time);
  const status = statusText(track, state, position);
  const height = heightOf(position);
  const battery = position?.attributes.batteryLevel;

  return (
    <Paper variant="outlined" sx={{ p: 1 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
        <Box
          sx={{ width: 10, height: 10, borderRadius: '50%', flexShrink: 0 }}
          style={{ backgroundColor: track.color }}
        />
        <Typography variant="subtitle2" noWrap sx={{ flex: 1 }}>
          {track.name}
        </Typography>
        <IconButton
          size="small"
          color={followed ? 'primary' : 'default'}
          aria-pressed={followed}
          title={followed ? 'Stop following' : 'Follow on the map'}
          disabled={!position}
          onClick={() => onFollow(followed ? null : track.deviceId)}
        >
          <CenterFocusStrongIcon fontSize="small" />
        </IconButton>
      </Box>
      {status ? (
        <Typography variant="body2" color="text.secondary">
          {status}
        </Typography>
      ) : (
        <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1fr', columnGap: 1, rowGap: 0.5 }}>
          <Reading
            label={HEIGHT_LABEL[height?.reference] ?? 'Height'}
            value={height && `${height.value.toFixed(1)} m`}
          />
          <Reading
            label="Speed"
            value={position.speed == null ? null : `${position.speed.toFixed(1)} m/s`}
          />
          <Reading
            label="Battery"
            value={battery == null ? null : `${Math.round(Number(battery))}%`}
          />
          <Reading
            label="Mode"
            value={
              [
                modeLabel(position.attributes.flightMode),
                phaseLabel(position.attributes.flightPhase),
              ]
                .filter(Boolean)
                .join(' · ') || null
            }
          />
        </Box>
      )}
    </Paper>
  );
};

/** What each drone was doing at the clock's instant, and what the server could not give. */
const PlaybackDrones = ({ tracks, clock, followId, onFollow }) => {
  const { time } = usePlaybackState(clock);
  const truncated = tracks.filter((track) => track.truncated);
  return (
    <Stack spacing={1}>
      {truncated.length > 0 && (
        <Alert severity="warning">
          {`Too many positions for one request: ${truncated
            .map(
              (track) =>
                `${track.name} is only loaded up to ${formatTime(track.samples.at(-1)?.time, 'seconds')}`,
            )
            .join('; ')}. Pick a shorter range to see the rest.`}
        </Alert>
      )}
      {tracks.map((track) => (
        <DroneReadings
          key={track.deviceId}
          track={track}
          time={time}
          followed={track.deviceId === followId}
          onFollow={onFollow}
        />
      ))}
    </Stack>
  );
};

export default PlaybackDrones;
