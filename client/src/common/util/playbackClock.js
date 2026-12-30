// The ONE clock of a playback: every drone, the 2D map, the 3D scene and the slider read the same instant from it.
// No React here (the hook is in usePlaybackClock.js). What draws listens to every frame and paints on its own, without
// a render; the interface listens to `subscribe`, throttled. Tested from server/test/client/test-playback-client.js.
//
// It is not missionSimStore: that one is the simulation of the plan in the editor, in seconds from its start, and one
// for the whole app. This one runs in real dates and each page makes its own.

export const PLAYBACK_SPEEDS = [1, 2, 5, 10, 30, 60];

const UI_THROTTLE_MS = 80;
const MAX_FRAME_MS = 250; // a hidden tab gets no frames: do not jump all that time when it comes back

const clamp = (value, min, max) => Math.min(Math.max(value, min), max);

/**
 * @param {object} [timers] - the browser's, injected by the tests
 */
export const createPlaybackClock = ({
  now = () => performance.now(),
  requestFrame = (callback) => requestAnimationFrame(callback),
  cancelFrame = (id) => cancelAnimationFrame(id),
} = {}) => {
  let state = { time: 0, start: 0, end: 0, playing: false, speed: 1 };
  let frameId = null;
  let lastFrame = 0;
  let lastUi = 0;
  let skip = null;
  const frameListeners = new Set();
  const uiListeners = new Set();

  const emit = () => {
    lastUi = now();
    frameListeners.forEach((listener) => listener(state));
    uiListeners.forEach((listener) => listener());
  };

  const stopFrames = () => {
    if (frameId !== null) cancelFrame(frameId);
    frameId = null;
  };

  const tick = () => {
    const current = now();
    const elapsed = clamp(current - lastFrame, 0, MAX_FRAME_MS);
    lastFrame = current;
    let time = state.time + elapsed * state.speed;
    time = Math.min(skip?.(time) ?? time, state.end);
    const playing = time < state.end;
    state = { ...state, time, playing };
    frameId = playing ? requestFrame(tick) : null;
    if (!playing || current - lastUi >= UI_THROTTLE_MS) emit();
    else frameListeners.forEach((listener) => listener(state));
  };

  const pause = () => {
    stopFrames();
    if (!state.playing) return;
    state = { ...state, playing: false };
    emit();
  };

  const play = () => {
    if (state.playing || state.end <= state.start) return;
    // Play at the end starts again, like any player.
    state = { ...state, playing: true, time: state.time >= state.end ? state.start : state.time };
    lastFrame = now();
    frameId = requestFrame(tick);
    emit();
  };

  return {
    getState: () => state,
    /** Every frame, outside React. @returns {() => void} unsubscribe */
    onFrame: (listener) => {
      frameListeners.add(listener);
      return () => frameListeners.delete(listener);
    },
    /** Throttled, for useSyncExternalStore. */
    subscribe: (listener) => {
      uiListeners.add(listener);
      return () => uiListeners.delete(listener);
    },
    play,
    pause,
    toggle: () => (state.playing ? pause() : play()),
    seek: (time) => {
      state = { ...state, time: clamp(time, state.start, state.end) };
      emit();
    },
    setSpeed: (speed) => {
      state = { ...state, speed };
      emit();
    },
    /** A new recording: stopped, at its start. */
    setRange: ({ start, end }) => {
      stopFrames();
      state = { ...state, start, end, time: start, playing: false };
      emit();
    },
    /** While it plays, `(time) => later time | null`: jumps the stretches where nothing was recorded. */
    setSkip: (skipFn) => {
      skip = skipFn;
    },
  };
};
