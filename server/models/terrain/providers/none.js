/**
 * No terrain data at all: every elevation is unknown (null) and says why. Used when elevation is switched off
 * (NO_ELEVATION=true, offline installs) so callers get "unknown" instead of a made-up 0.
 * @param {object} [options]
 * @param {string} [options.reason]
 * @returns {import('../terrainProvider.js').TerrainProvider}
 */
export function createNoneProvider({ reason = 'terrain elevation is disabled (NO_ELEVATION=true or TERRAIN_PROVIDER=none)' } = {}) {
  return {
    name: 'none',
    async elevations(points) {
      return { elevations: points.map(() => null), reason };
    },
  };
}
