import { useSyncExternalStore } from 'react';

const ZERO_HEIGHT = () => 0;

let activeSampler = ZERO_HEIGHT;
const listeners = new Set();

const subscribe = (listener) => {
  listeners.add(listener);
  return () => listeners.delete(listener);
};

const getSnapshot = () => activeSampler;

// Called by MapTerrainGround when DEM tiles load (or with null on unmount).
export function setActiveTerrainSampler(sampler) {
  const next = typeof sampler === 'function' ? sampler : ZERO_HEIGHT;
  if (next === activeSampler) return;
  activeSampler = next;
  listeners.forEach((listener) => listener());
}

// Non-reactive lookup for imperative code (returns 0 on flat base maps).
export function getTerrainHeightAtLatLng(lat, lng) {
  return activeSampler(lat, lng) ?? 0;
}

export function isTerrainActive() {
  return activeSampler !== ZERO_HEIGHT;
}

// Reactive hook: returns a `(lat, lng) => number` function (meters relative to scene origin)
// whose reference updates whenever terrain DEM loads or switches to/from a flat base map.
export function useTerrainHeight() {
  return useSyncExternalStore(subscribe, getSnapshot, getSnapshot);
}
