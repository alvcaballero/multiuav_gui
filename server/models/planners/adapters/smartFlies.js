// Adapter for Smart-Flies-MUAVPlanner (Flask): POST /mission_request starts the plan in a thread,
// GET /get_plan?IDs=<id> returns what it wrote to disk, GET /status says whether it is up.
//
// Every planner adapter has the same three calls, so the GCS does not care which protocol sits behind:
//   check()          → { ok, reason? }                      is it up
//   submit(request)  → { warnings: string[] }               throws if the planner refuses the request
//   poll(id)         → { status: 'running' | 'done' | 'failed', plan?, warnings?, error? }   never throws
// (docs/decisions/planner-api.md)

const CHECK_TIMEOUT_MS = 3000;

// It warns twice: about the vehicles when it takes the request, and about everything, those included, in the plan's
// file, where it writes " as '. Both are given the same quotes, so planRunner sees a repeated one as the same.
const warningsOf = (body) =>
  Array.isArray(body?.warnings) ? body.warnings.map((warning) => String(warning).replaceAll('"', "'")) : [];

/**
 * @param {{ url: string, headers?: Record<string,string>, fetchFn?: typeof fetch, logger?: object }} options
 */
export function createSmartFliesAdapter({ url, headers = {}, fetchFn = fetch, logger = console }) {
  const base = url.replace(/\/+$/, '');

  return {
    async check() {
      try {
        const response = await fetchFn(`${base}/status`, { headers, signal: AbortSignal.timeout(CHECK_TIMEOUT_MS) });
        return response.ok ? { ok: true } : { ok: false, reason: `HTTP ${response.status} from /status` };
      } catch (err) {
        return { ok: false, reason: `unreachable: ${err.cause?.code ?? err.message}` };
      }
    },

    async submit(missionRequest) {
      const response = await fetchFn(`${base}/mission_request`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', ...headers },
        body: JSON.stringify(missionRequest),
      });
      if (!response.ok) throw new Error(await response.text());
      const body = await response.json();
      logger.debug(`Smart-Flies accepted mission ${missionRequest.id}: ${JSON.stringify(body)}`);
      return { warnings: warningsOf(body) };
    },

    async poll(id) {
      let data;
      try {
        const response = await fetchFn(`${base}/get_plan?IDs=${encodeURIComponent(id)}`, { headers });
        if (!response.ok) {
          // A transient error is one failed attempt, not the end of the plan: the runner's timeout decides.
          logger.error(`error fetching plan for mission ${id}: HTTP ${response.status}`);
          return { status: 'running' };
        }
        data = await response.json();
      } catch (err) {
        logger.error(`error fetching plan for mission ${id}: ${err.message}`);
        return { status: 'running' };
      }
      // The planner keys its results by the STRING form of the id (json[str(id)] in api.py).
      const result = data?.results?.[String(id)];
      if (result && typeof result === 'object' && Object.hasOwn(result, 'route')) {
        return { status: 'done', plan: result, warnings: warningsOf(result) };
      }
      // On a failure the planner writes `{ "<id>": "Planner failed: ..." }` as that mission's file.
      const failure = typeof result === 'string' ? result : result?.[String(id)];
      if (typeof failure === 'string') return { status: 'failed', error: failure };
      return { status: 'running' };
    },
  };
}
