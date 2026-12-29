import { useSyncExternalStore } from 'react';

const UI_THROTTLE_MS = 80; // ~12.5 Hz React UI updates during 60 FPS playback

let state = {
  active: false,
  isPlaying: false,
  time: 0,
  totalDuration: 0,
  speedMult: 1,
  focusedRouteIndex: 0,
  followGhost: false,
};

// Frame listeners fire at 60 Hz (Three.js, MapLibre, imperative DOM playheads).
const frameListeners = new Set();
// React UI listeners fire on discrete state changes + throttled during continuous playback.
const uiListeners = new Set();
// Terrain-resolved 3D scene points published by R3FWaypointGhost while a 3D view is mounted,
// so MissionTimeline4D and MapMissionSim share the exact same 3D DEM geometry when available.
let scene3dPoints = { routes: null, points: null };
const scene3dPointsListeners = new Set();

let rafId = null;
let lastFrameMs = 0;
let lastUiEmitMs = 0;

const emitFrame = () => {
  frameListeners.forEach((fn) => fn(state));
};

const emitUi = () => {
  lastUiEmitMs = typeof performance !== 'undefined' ? performance.now() : 0;
  uiListeners.forEach((fn) => fn());
};

const broadcastFollowEvent = (enabled) => {
  if (typeof window !== 'undefined') {
    window.dispatchEvent(new CustomEvent('camera-follow-ghost', { detail: { enabled } }));
  }
};

const stopRaf = () => {
  if (rafId !== null && typeof cancelAnimationFrame === 'function') {
    cancelAnimationFrame(rafId);
  }
  rafId = null;
};

const tick = (nowMs) => {
  if (!state.isPlaying) {
    rafId = null;
    return;
  }
  const dt = lastFrameMs > 0 ? Math.min((nowMs - lastFrameMs) / 1000, 0.1) : 0;
  lastFrameMs = nowMs;

  const maxT = Math.max(0, state.totalDuration);
  const nextT = state.time + dt * state.speedMult;

  if (nextT >= maxT) {
    state = {
      ...state,
      time: maxT,
      isPlaying: false,
    };
    stopRaf();
    emitFrame();
    emitUi();
    return;
  }

  state = {
    ...state,
    time: nextT,
  };
  emitFrame();

  if (nowMs - lastUiEmitMs >= UI_THROTTLE_MS) {
    emitUi();
  }
  rafId = requestAnimationFrame(tick);
};

const startRaf = () => {
  if (rafId !== null || typeof requestAnimationFrame !== 'function') return;
  lastFrameMs = performance.now();
  rafId = requestAnimationFrame(tick);
};

export const getMissionSimState = () => state;

export const subscribeMissionSimFrame = (listener) => {
  frameListeners.add(listener);
  return () => frameListeners.delete(listener);
};

const subscribeUi = (listener) => {
  uiListeners.add(listener);
  return () => uiListeners.delete(listener);
};

export const useMissionSimState = () =>
  useSyncExternalStore(subscribeUi, getMissionSimState, getMissionSimState);

const getScene3dPoints = () => scene3dPoints;
const subscribeScene3dPoints = (listener) => {
  scene3dPointsListeners.add(listener);
  return () => scene3dPointsListeners.delete(listener);
};

export const useMissionSimScenePoints = () =>
  useSyncExternalStore(subscribeScene3dPoints, getScene3dPoints, getScene3dPoints);

export const setMissionSimScenePoints = (routes, points) => {
  if (scene3dPoints.routes === routes && scene3dPoints.points === points) return;
  scene3dPoints = { routes, points };
  scene3dPointsListeners.forEach((fn) => fn());
};

export const clearMissionSimScenePoints = () => {
  if (scene3dPoints.routes === null && scene3dPoints.points === null) return;
  scene3dPoints = { routes: null, points: null };
  scene3dPointsListeners.forEach((fn) => fn());
};

export const setMissionSimDuration = (totalDuration) => {
  const nextDur = Math.max(0, Number(totalDuration) || 0);
  if (nextDur === 0) {
    if (state.active || state.isPlaying || state.totalDuration !== 0) {
      stopRaf();
      if (state.followGhost) broadcastFollowEvent(false);
      state = {
        ...state,
        active: false,
        isPlaying: false,
        time: 0,
        totalDuration: 0,
        followGhost: false,
      };
      emitFrame();
      emitUi();
    }
    return;
  }
  if (Math.abs(state.totalDuration - nextDur) < 1e-4) return;
  const clampedTime = Math.min(state.time, nextDur);
  state = {
    ...state,
    totalDuration: nextDur,
    time: clampedTime,
  };
  emitFrame();
  emitUi();
};

export const playMissionSim = (defaultFocusedRouteIndex = 0) => {
  if (state.totalDuration <= 0) return;
  const restart = state.time >= state.totalDuration - 0.05;
  state = {
    ...state,
    active: true,
    isPlaying: true,
    time: restart ? 0 : state.time,
    focusedRouteIndex:
      state.focusedRouteIndex >= 0 ? state.focusedRouteIndex : defaultFocusedRouteIndex,
  };
  emitFrame();
  emitUi();
  startRaf();
};

export const pauseMissionSim = () => {
  if (!state.isPlaying) return;
  stopRaf();
  state = {
    ...state,
    isPlaying: false,
  };
  emitFrame();
  emitUi();
};

export const togglePlayMissionSim = (defaultFocusedRouteIndex = 0) => {
  if (state.isPlaying) {
    pauseMissionSim();
  } else {
    playMissionSim(defaultFocusedRouteIndex);
  }
};

export const stopMissionSim = () => {
  stopRaf();
  if (state.followGhost) broadcastFollowEvent(false);
  state = {
    ...state,
    active: false,
    isPlaying: false,
    time: 0,
    followGhost: false,
  };
  emitFrame();
  emitUi();
};

export const seekMissionSim = (
  timeS,
  { activate = true, pause = false, focusedRouteIndex } = {},
) => {
  if (pause && state.isPlaying) {
    stopRaf();
  }
  const maxT = Math.max(0, state.totalDuration);
  const nextT = Math.max(0, Math.min(Number(timeS) || 0, maxT));
  state = {
    ...state,
    active: activate ? true : state.active,
    isPlaying: pause ? false : state.isPlaying,
    time: nextT,
    focusedRouteIndex:
      focusedRouteIndex !== undefined ? focusedRouteIndex : state.focusedRouteIndex,
  };
  emitFrame();
  emitUi();
};

export const setMissionSimSpeed = (speedMult) => {
  const s = Number(speedMult);
  if (!Number.isFinite(s) || s <= 0 || s === state.speedMult) return;
  state = {
    ...state,
    speedMult: s,
  };
  emitUi();
};

export const setMissionSimFocusRoute = (routeIndex) => {
  const next = Number(routeIndex);
  if (next === state.focusedRouteIndex) return;
  state = {
    ...state,
    focusedRouteIndex: next,
  };
  emitFrame();
  emitUi();
};

export const setMissionSimFollow = (enabled) => {
  const next = Boolean(enabled);
  if (next === state.followGhost) return;
  state = {
    ...state,
    followGhost: next,
  };
  broadcastFollowEvent(next);
  emitFrame();
  emitUi();
};
