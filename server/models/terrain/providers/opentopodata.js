import { logger } from '../../../common/logger.js';

// The public API: https://www.opentopodata.org/. Limits of its free tier: 100 locations per request, one request per
// second and 1000 per day, so a big batch is split and paced, and what it answered is kept in memory.
// Two datasets, tried in order for each point: eudem25m (Europe, 25 m: a tower or a tree is not in it) and mapzen (the
// whole world) for what the first does not have, which in Europe is mostly the sea.
const PUBLIC_API = 'https://api.opentopodata.org/';
const DEFAULT_URL = `${PUBLIC_API}v1/eudem25m,mapzen`;
const MAX_LOCATIONS_PER_REQUEST = 99;
const MIN_INTERVAL_MS = 1100;
const REQUEST_TIMEOUT_MS = 10000;
const MAX_CACHED_POINTS = 100000;

/** Datasets whose sea is the depth of its bottom, not its surface. */
const WITH_SEA_BOTTOM = new Set(['mapzen', 'gebco2020', 'etopo1', 'emod2018']);
/**
 * Where a point eudem25m does not have, and is below 0 in the next dataset, is taken as sea: from the Azores to the
 * Black Sea. It leaves out the land below the sea level around it (Dead Sea, Qattara, Algerian chotts, Caspian).
 */
const isEuropeanSea = ({ lat, lng }) => lat >= 34.7 && lat <= 72 && lng >= -32 && lng <= 42;

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
const keyOf = ({ lat, lng }) => `${Number(lat).toFixed(6)},${Number(lng).toFixed(6)}`;

/**
 * The height of the surface a result gives, or null. A sea bottom is never a ground: over a sea 600 m deep a drone at
 * 1 m would have 601 m to spare. It is the surface (0) where it is known to be sea, and unknown anywhere else.
 */
function surfaceOf(result, point, afterEudem) {
  const elevation = result?.elevation;
  if (typeof elevation !== 'number' || !Number.isFinite(elevation)) return null;
  if (elevation >= 0 || !WITH_SEA_BOTTOM.has(result.dataset)) return elevation;
  return afterEudem && isEuropeanSea(point) ? 0 : null;
}

/**
 * @param {object} [options]
 * @param {string} [options.url] endpoint with its dataset(s): `TERRAIN_URL`, e.g. a self-hosted opentopodata
 * @param {number} [options.intervalMs] least time between two requests, of one batch or of different callers. Default:
 *   the limit of the public API, none for another server
 * @param {number} [options.timeoutMs] the longest one request may take
 * @param {typeof fetch} [options.fetchImpl] for tests
 * @returns {import('../terrainProvider.js').TerrainProvider}
 */
export function createOpentopodataProvider({
  url = DEFAULT_URL,
  intervalMs = url.startsWith(PUBLIC_API) ? MIN_INTERVAL_MS : 0,
  timeoutMs = REQUEST_TIMEOUT_MS,
  fetchImpl = fetch,
} = {}) {
  const afterEudem = url.includes('/eudem25m,');

  // The ground does not move: what was answered (a "no data" too) is not asked again. A failure is never kept.
  const cache = new Map();
  const remember = (key, elevation) => {
    if (cache.size >= MAX_CACHED_POINTS) cache.delete(cache.keys().next().value); // the oldest
    cache.set(key, elevation);
  };

  // The limit is the server's, not one batch's: a plan is validated right after the planner asked for its terrain.
  let queue = Promise.resolve();
  let lastAt = -Infinity;
  /** Waits for a turn, unless while waiting another caller got everything `stillNeeded` was after. */
  const myTurn = (stillNeeded) => {
    queue = queue.then(async () => {
      if (!stillNeeded()) return;
      const wait = lastAt + intervalMs - Date.now();
      if (wait > 0) await sleep(wait);
      if (stillNeeded()) lastAt = Date.now();
    });
    return queue;
  };

  return {
    name: 'opentopodata',

    async elevations(points) {
      const reasons = new Set();
      const known = new Map(); // this batch's own answers: the cache may drop them meanwhile
      let pending = new Map(points.map((point) => [keyOf(point), point]));
      const takeCached = () => {
        for (const key of [...pending.keys()]) {
          if (!cache.has(key)) continue;
          known.set(key, cache.get(key));
          pending.delete(key);
        }
        return pending.size > 0;
      };

      while (takeCached()) {
        await myTurn(takeCached);
        if (pending.size === 0) break;
        const chunk = [...pending].slice(0, MAX_LOCATIONS_PER_REQUEST);
        for (const [key] of chunk) pending.delete(key);
        const locations = chunk.map(([, p]) => `${p.lat},${p.lng}`).join('|');
        try {
          const response = await fetchImpl(`${url}?locations=${locations}`, { signal: AbortSignal.timeout(timeoutMs) });
          const data = await response.json();
          if (!Array.isArray(data.results) || data.results.length !== chunk.length) {
            reasons.add(data.error ?? `opentopodata answered HTTP ${response.status} without results`);
            continue;
          }
          chunk.forEach(([key, point], i) => {
            const elevation = surfaceOf(data.results[i], point, afterEudem);
            known.set(key, elevation);
            remember(key, elevation);
          });
        } catch (error) {
          const why = error.name === 'TimeoutError' ? `no answer in ${timeoutMs / 1000} s` : error.message;
          logger.error(`Elevation API fetch error: ${why}`);
          reasons.add(`opentopodata is unreachable (${why})`);
          takeCached();
          break; // the rest of the batch would wait as long to fail the same way
        }
      }

      const elevations = points.map((point) => known.get(keyOf(point)) ?? null);
      const missing = elevations.filter((e) => e === null).length;
      if (missing > 0 && reasons.size === 0) reasons.add(`opentopodata has no data for ${missing} of ${points.length} points`);
      return { elevations, reason: reasons.size > 0 ? [...reasons].join('; ') : null };
    },
  };
}
