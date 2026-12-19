// The 3D scene's origin (where the local frame is centred) survives a reload: it is kept in localStorage.
// Pure on purpose (the storage is a parameter): the client has no test runner, so this is tested from
// server/test/test-scene3d-origin-client.js.

export const DEFAULT_SCENE3D_ORIGIN = Object.freeze({ lat: 37.410381, lng: -6.002094, alt: 400 });

const STORAGE_KEY = 'scene3dOrigin';

const isCoordinate = (value, limit) => Number.isFinite(value) && Math.abs(value) <= limit;

/** `{ lat, lng, alt }` of anything shaped like an origin, or null when it is not one (a missing alt is the default's). */
export const normalizeScene3dOrigin = (origin) => {
  if (!origin || !isCoordinate(origin.lat, 90) || !isCoordinate(origin.lng, 180)) return null;
  return {
    lat: origin.lat,
    lng: origin.lng,
    alt: Number.isFinite(origin.alt) ? origin.alt : DEFAULT_SCENE3D_ORIGIN.alt,
  };
};

const storageOf = () => {
  try {
    return globalThis.localStorage ?? null;
  } catch {
    return null; // access to localStorage itself can throw (blocked cookies, private mode)
  }
};

/** The stored origin, else the default. Never throws: a corrupt or blocked storage is the default. */
export const loadScene3dOrigin = (storage = storageOf()) => {
  try {
    const stored = normalizeScene3dOrigin(JSON.parse(storage?.getItem(STORAGE_KEY)));
    if (stored) return stored;
  } catch {
    // unreadable: fall through to the default
  }
  return { ...DEFAULT_SCENE3D_ORIGIN };
};

/** Keeps the origin for the next load. An invalid origin is not written; a full or blocked storage is ignored. */
export const saveScene3dOrigin = (origin, storage = storageOf()) => {
  const valid = normalizeScene3dOrigin(origin);
  if (!valid) return;
  try {
    storage?.setItem(STORAGE_KEY, JSON.stringify(valid));
  } catch {
    // quota or blocked storage: the origin just does not survive the reload
  }
};
