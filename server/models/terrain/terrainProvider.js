// ─── Terrain elevation: where the ground is ──────────────────────────────────
//
// One interface, several sources. Today only `opentopodata` (the public API, or your own at TERRAIN_URL) and `none`
// exist; local tiles or a GeoTIFF are one more entry in PROVIDERS and nothing else changes: whoever needs
// the ground (the map profile, the mission validator) asks `terrainProvider()` and never knows the source.
//
//   provider.elevations([{ lat, lng }, ...]) → { elevations: (number|null)[], reason: string|null }
//
// `elevations[i]` is the height in meters over sea level of `points[i]`, or null when the source has no
// data there. A source that fails, or has no data, NEVER answers 0 in place of null: a made-up ground is
// what makes a terrain check pass without having checked anything. `reason` says why some are null.
import { NoElevation, TerrainProvider, TerrainUrl } from '../../config/config.js';
import { createOpentopodataProvider } from './providers/opentopodata.js';
import { createNoneProvider } from './providers/none.js';

/**
 * @typedef {Object} TerrainProvider
 * @property {string} name
 * @property {(points: {lat: number, lng: number}[]) => Promise<{elevations: (number|null)[], reason: string|null}>} elevations
 */

export const PROVIDERS = Object.freeze({
  opentopodata: createOpentopodataProvider,
  none: createNoneProvider,
});

/**
 * @param {string} name a key of PROVIDERS
 * @param {object} [options] passed to the provider's factory
 * @returns {TerrainProvider}
 */
export function createTerrainProvider(name, options) {
  const factory = PROVIDERS[name];
  if (!factory) throw new Error(`Unknown terrain provider '${name}'. Known: ${Object.keys(PROVIDERS).join(', ')}`);
  return factory(options);
}

let current = null;

/** The provider this server uses: `TERRAIN_PROVIDER`, or `none` when NO_ELEVATION=true. */
export function terrainProvider() {
  current ??= createTerrainProvider(NoElevation ? 'none' : TerrainProvider, { url: TerrainUrl });
  return current;
}

/** For tests: replace the provider (null goes back to the configured one). */
export function setTerrainProvider(provider) {
  current = provider;
}
