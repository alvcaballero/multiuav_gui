import { useEffect, useState, useSyncExternalStore } from 'react';
import { createPlaybackClock } from './playbackClock';
import { nextRecordedTime } from './playback';

/** The clock of a page, over `range` ({ start, end } | null). While it plays it jumps over what nobody recorded. */
export const usePlaybackClock = (range, tracks) => {
  const [clock] = useState(() => createPlaybackClock());
  const start = range?.start ?? 0;
  const end = range?.end ?? 0;

  useEffect(() => {
    clock.setRange({ start, end });
  }, [clock, start, end]);

  useEffect(() => {
    clock.setSkip((time) => nextRecordedTime(tracks, time));
  }, [clock, tracks]);

  useEffect(() => () => clock.pause(), [clock]);

  return clock;
};

/** `{ time, start, end, playing, speed }`, throttled while it plays: what draws every frame uses `clock.onFrame`. */
export const usePlaybackState = (clock) =>
  useSyncExternalStore(clock.subscribe, clock.getState, clock.getState);
