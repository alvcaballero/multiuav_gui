import { useSyncExternalStore } from 'react';

const ZERO_HEIGHT = () => 0;

let activeSampler = ZERO_HEIGHT;
let activeAmslSampler = null;
let activeOriginElevAmsl = null;
const listeners = new Set();

// Shared ref to the mounted Terrain group so Scene3DMapPicker can raycast it directly.
export const activeTerrainGroupRef = { current: null };

const subscribe = (listener) => {
  listeners.add(listener);
  return () => listeners.delete(listener);
};

const getSnapshot = () => activeSampler;

// Called by MapTerrainGround when DEM tiles load (or with null on unmount).
export function setActiveTerrainSampler(sampler, amslSampler = null, originElevAmsl = null) {
  const next = typeof sampler === 'function' ? sampler : ZERO_HEIGHT;
  activeAmslSampler = typeof amslSampler === 'function' ? amslSampler : null;
  activeOriginElevAmsl = Number.isFinite(originElevAmsl) ? originElevAmsl : null;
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

// Reference AMSL elevation corresponding to world y = 0, or null on flat base maps.
export function getTerrainOriginElevAmsl() {
  return activeOriginElevAmsl;
}

// Scene Y altitude (meters) for a device position, consistent across flat maps and 3D DEM terrain.
export function deviceSceneAltitude(position, lat, lng, sampleHeight = getTerrainHeightAtLatLng) {
  const originElevAmsl = activeOriginElevAmsl;
  let alt;
  if (position?.attributes?.home) {
    const [homeLat, homeLng, homeAlt] = position.attributes.home;
    alt = sampleHeight(homeLat, homeLng) + ((position.altitude ?? homeAlt) - homeAlt);
  } else if (originElevAmsl != null && Number.isFinite(position?.altitude)) {
    alt = position.altitude - originElevAmsl;
  } else {
    alt = position?.altitude ?? 0;
  }
  if (originElevAmsl != null && lat != null && lng != null) {
    const groundY = sampleHeight(lat, lng);
    if (alt < groundY) alt = groundY;
  }
  return alt;
}

export function isTerrainActive() {
  return activeSampler !== ZERO_HEIGHT;
}

// Reactive hook: returns a `(lat, lng) => number` function (meters relative to scene origin)
// whose reference updates whenever terrain DEM loads or switches to/from a flat base map.
export function useTerrainHeight() {
  return useSyncExternalStore(subscribe, getSnapshot, getSnapshot);
}
