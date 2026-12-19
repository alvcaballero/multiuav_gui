import { logger } from '../../../common/logger.js';

// The public API: https://www.opentopodata.org/. Limits of its free tier: 100 locations per request and one
// request per second, so a big batch is split and paced. eudem25m covers Europe only, at 25 m: a tower or a
// tree is not in it, and outside Europe every point comes back null.
const DEFAULT_URL = 'https://api.opentopodata.org/v1/eudem25m';
const MAX_LOCATIONS_PER_REQUEST = 99;
const MIN_INTERVAL_MS = 1100;

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/**
 * @param {object} [options]
 * @param {string} [options.url] dataset endpoint (a self-hosted opentopodata works the same)
 * @param {number} [options.intervalMs] pause between two requests of one batch
 * @param {typeof fetch} [options.fetchImpl] for tests
 * @returns {import('../terrainProvider.js').TerrainProvider}
 */
export function createOpentopodataProvider({ url = DEFAULT_URL, intervalMs = MIN_INTERVAL_MS, fetchImpl = fetch } = {}) {
  return {
    name: 'opentopodata',

    async elevations(points) {
      const elevations = points.map(() => null);
      const reasons = new Set();

      for (let from = 0; from < points.length; from += MAX_LOCATIONS_PER_REQUEST) {
        if (from > 0) await sleep(intervalMs);
        const chunk = points.slice(from, from + MAX_LOCATIONS_PER_REQUEST);
        const locations = chunk.map((p) => `${p.lat},${p.lng}`).join('|');
        try {
          const response = await fetchImpl(`${url}?locations=${locations}`);
          const data = await response.json();
          if (!Array.isArray(data.results) || data.results.length !== chunk.length) {
            reasons.add(data.error ?? `opentopodata answered HTTP ${response.status} without results`);
            continue;
          }
          data.results.forEach((result, i) => {
            const elevation = result?.elevation;
            elevations[from + i] = typeof elevation === 'number' && Number.isFinite(elevation) ? elevation : null;
          });
        } catch (error) {
          logger.error(`Elevation API fetch error: ${error.message}`);
          reasons.add(`opentopodata is unreachable (${error.message})`);
        }
      }

      const missing = elevations.filter((e) => e === null).length;
      if (missing > 0 && reasons.size === 0) reasons.add(`opentopodata has no data for ${missing} of ${points.length} points`);
      return { elevations, reason: reasons.size > 0 ? [...reasons].join('; ') : null };
    },
  };
}
