import { useMemo } from 'react';
import { Box, IconButton, MenuItem, Select, Slider, Tooltip, Typography } from '@mui/material';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import PauseIcon from '@mui/icons-material/Pause';
import Replay10Icon from '@mui/icons-material/Replay10';
import Forward10Icon from '@mui/icons-material/Forward10';
import SkipPreviousIcon from '@mui/icons-material/SkipPrevious';

import { formatTime } from '../../common/util/formatter';
import { recordedSpans } from '../../common/util/playback';
import { PLAYBACK_SPEEDS } from '../../common/util/playbackClock';
import { usePlaybackState } from '../../common/util/usePlaybackClock';

const STEP_MS = 10_000;

/** One thin bar per drone under the slider: coloured where there is recording, empty where nobody knows. */
const RecordedBars = ({ tracks, start, end }) => {
  const bars = useMemo(
    () => tracks.map((track) => ({ ...track, spans: recordedSpans(track.samples) })),
    [tracks],
  );
  const percent = (time) => ((time - start) / Math.max(end - start, 1)) * 100;
  return bars.map((track) => (
    <Tooltip key={track.deviceId} title={`${track.name}: recorded stretches`} placement="left">
      <Box
        sx={{ position: 'relative', height: 4, mt: 0.5, borderRadius: 1, bgcolor: 'action.hover' }}
      >
        {track.spans.map(([from, to]) => (
          <Box
            key={from}
            sx={{
              position: 'absolute',
              left: `${percent(from)}%`,
              width: `${percent(to) - percent(from)}%`,
              minWidth: '2px',
              height: 1,
              borderRadius: 1,
            }}
            style={{ backgroundColor: track.color }}
          />
        ))}
      </Box>
    </Tooltip>
  ));
};

/** Play, speed and the one slider of a playback, over the recorded stretches of each drone. */
const PlaybackControls = ({ clock, tracks }) => {
  const { time, start, end, playing, speed } = usePlaybackState(clock);
  const ready = end > start;

  return (
    <Box
      sx={{
        display: 'flex',
        alignItems: 'center',
        columnGap: 2,
        rowGap: 0.5,
        flexWrap: 'wrap',
        px: 2,
        py: 1,
      }}
    >
      <Box sx={{ display: 'flex', alignItems: 'center' }}>
        <IconButton
          size="small"
          title="Back to the start"
          disabled={!ready}
          onClick={() => clock.seek(start)}
        >
          <SkipPreviousIcon />
        </IconButton>
        <IconButton
          size="small"
          title="Back 10 s"
          disabled={!ready}
          onClick={() => clock.seek(time - STEP_MS)}
        >
          <Replay10Icon />
        </IconButton>
        <IconButton
          color="primary"
          title={playing ? 'Pause' : 'Play'}
          disabled={!ready}
          onClick={clock.toggle}
        >
          {playing ? <PauseIcon /> : <PlayArrowIcon />}
        </IconButton>
        <IconButton
          size="small"
          title="Forward 10 s"
          disabled={!ready}
          onClick={() => clock.seek(time + STEP_MS)}
        >
          <Forward10Icon />
        </IconButton>
        <Select
          size="small"
          variant="standard"
          disableUnderline
          value={speed}
          disabled={!ready}
          onChange={(event) => clock.setSpeed(Number(event.target.value))}
          slotProps={{ input: { 'aria-label': 'Playback speed' } }}
          sx={{ ml: 1 }}
        >
          {PLAYBACK_SPEEDS.map((option) => (
            <MenuItem key={option} value={option}>
              {`${option}×`}
            </MenuItem>
          ))}
        </Select>
      </Box>
      <Typography
        variant="body2"
        sx={{ fontVariantNumeric: 'tabular-nums', minWidth: '11.5em', whiteSpace: 'nowrap' }}
      >
        {ready ? formatTime(time, 'seconds') : 'Nothing to play'}
      </Typography>
      <Box sx={{ flex: '1 1 260px', minWidth: 0 }}>
        <Slider
          size="small"
          min={start}
          max={ready ? end : start + 1}
          step={100}
          value={time}
          disabled={!ready}
          onChange={(_, value) => clock.seek(value)}
          valueLabelDisplay="auto"
          valueLabelFormat={(value) => formatTime(value, 'time')}
          getAriaLabel={() => 'Playback time'}
          getAriaValueText={(value) => formatTime(value, 'seconds')}
          sx={{ display: 'block', py: 1 }}
        />
        {ready && <RecordedBars tracks={tracks} start={start} end={end} />}
      </Box>
    </Box>
  );
};

export default PlaybackControls;
