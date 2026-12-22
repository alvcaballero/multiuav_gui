import { useSyncExternalStore } from 'react';

const ZERO_HEIGHT = () => 0;

let activeSampler = ZERO_HEIGHT;
let activeAmslSampler = null;
const listeners = new Set();

// Shared ref to the mounted Terrain group so Scene3DMapPicker can raycast it directly.
export const activeTerrainGroupRef = { current: null };

const subscribe = (listener) => {
  listeners.add(listener);
  return () => listeners.delete(listener);
};

const getSnapshot = () => activeSampler;

// Called by MapTerrainGround when DEM tiles load (or with null on unmount).
export function setActiveTerrainSampler(sampler, amslSampler = null) {
  const next = typeof sampler === 'function' ? sampler : ZERO_HEIGHT;
  activeAmslSampler = typeof amslSampler === 'function' ? amslSampler : null;
  if (next === activeSampler) return;
  activeSampler = next;
  listeners.forEach((listener) => listener());
}

// Non-reactive lookup for imperative code (returns 0 on flat base maps).
export function getTerrainHeightAtLatLng(lat, lng) {
  return activeSampler(lat, lng) ?? 0;
}

// Elevation in meters above sea level (AMSL), or null when no DEM terrain is active.
export function getTerrainElevationAmsl(lat, lng) {
  return activeAmslSampler ? activeAmslSampler(lat, lng) : null;
}

export function isTerrainActive() {
  return activeSampler !== ZERO_HEIGHT;
}

// Reactive hook: returns a `(lat, lng) => number` function (meters relative to scene origin)
// whose reference updates whenever terrain DEM loads or switches to/from a flat base map.
export function useTerrainHeight() {
  return useSyncExternalStore(subscribe, getSnapshot, getSnapshot);
}
