import { missionLogger as logger } from '../../common/logger.js';

// Asks a planner for a plan and waits for it. The planner owns NO mission-editing logic: whatever the
// outcome, `onResult` is called ONCE with the plan, or with null and why, and the caller
// (requestPlanningModel.onPlan) decides what comes of it. The `id` of a job is not the id of any row: see
// nextPlanningJobId in models/mission/requestPlanning.js. Polling cadence is the runner's; how long to wait is the planner's `timeoutS`.

const POLL_MS = 10000;

/**
 * @param {{ pollMs?: number, log?: object }} [options] injectable for tests
 */
export function createPlanRunner({ pollMs = POLL_MS, log = logger } = {}) {
  /** @type {Map<number|string, { planner: object, ticks: number, maxTicks: number, timer: any, polling: boolean, onResult: Function, warnings: string[] }>} */
  const jobs = new Map();

  function finish(id, plan, opts) {
    const job = jobs.get(id);
    if (!job) return;
    clearInterval(job.timer);
    jobs.delete(id);
    // onResult is requestPlanningModel.onPlan, designed never to reject; this only keeps a bug of a caller from becoming an
    // unhandled rejection of a detached timer.
    Promise.resolve(job.onResult(plan, opts)).catch((err) =>
      log.error(`plan result of ${id} was not handled: ${err.message}`)
    );
  }

  async function tick(id) {
    const job = jobs.get(id);
    // A tick still waiting for the planner makes the next one skip: two answers for one mission is not a thing.
    if (!job || job.polling) return;
    job.polling = true;
    let outcome;
    try {
      outcome = await job.planner.adapter.poll(id);
    } catch (err) {
      // The contract says poll never throws; if it does, it is one failed attempt, like a planner that is slow.
      log.error(`poll(${id}) failed this tick: ${err.message}`);
      outcome = { status: 'running' };
    }
    job.polling = false;
    // The mission may have been resolved (cancelled) while we waited.
    if (!jobs.has(id)) return;

    if (outcome.status === 'done') {
      log.info(`got plan from ${job.planner.id} for mission ${id}`);
      // A planner may warn when it takes the request, with the plan, or both times about the same.
      const warnings = [...new Set([...job.warnings, ...(outcome.warnings ?? [])])];
      const late = warnings.slice(new Set(job.warnings).size);
      if (late.length > 0) log.warn(`planner ${job.planner.id} warnings with the plan of ${id}: ${late.join('; ')}`);
      return finish(id, outcome.plan, warnings.length > 0 ? { warnings } : undefined);
    }
    if (outcome.status === 'failed') {
      log.warn(`planner ${job.planner.id} failed mission ${id}: ${outcome.error}`);
      return finish(id, null, {
        errorMessage: `Planner ${job.planner.id} could not plan the mission: ${outcome.error}`,
      });
    }
    job.ticks += 1;
    if (job.ticks >= job.maxTicks) {
      log.warn(`timeout (${job.planner.timeoutS}s) waiting for plan of mission ${id} from ${job.planner.id}`);
      finish(id, null, { timedOut: true });
    }
  }

  return {
    /**
     * Sends the request and starts polling. Never rejects: a planner that refuses the request goes to `onResult`.
     * `opts` of `onResult`: `{ timedOut }` or `{ errorMessage }` with no plan, `{ warnings }` with a plan the planner
     * warned about.
     * @param {{ id: number, planner: object, missionRequest: object, onResult: (plan: object|null, opts?: object) => any }} job
     */
    async start({ id, planner, missionRequest, onResult }) {
      let warnings;
      try {
        ({ warnings } = await planner.adapter.submit(missionRequest));
        if (warnings.length > 0) log.warn(`planner ${planner.id} warnings for mission ${id}: ${warnings.join('; ')}`);
      } catch (err) {
        log.error(`planner ${planner.id} rejected mission ${id}: ${err.message}`);
        await Promise.resolve(
          onResult(null, { errorMessage: `Planner ${planner.id} rejected the request: ${err.message}` })
        ).catch((e) => log.error(`plan result of ${id} was not handled: ${e.message}`));
        return;
      }
      const maxTicks = Math.max(1, Math.ceil((planner.timeoutS * 1000) / pollMs));
      const timer = setInterval(() => {
        log.debug(`polling ${planner.id} for mission ${id}`);
        tick(id);
      }, pollMs);
      jobs.set(id, { planner, ticks: 0, maxTicks, timer, polling: false, onResult, warnings });
      // An answer that is already there (the builtin plans while it is submitted) does not wait a whole period.
      setImmediate(() => tick(id));
    },

    /** Stops waiting for a mission's plan, without calling `onResult`. */
    cancel(id) {
      const job = jobs.get(id);
      if (!job) return;
      clearInterval(job.timer);
      jobs.delete(id);
    },

    has: (id) => jobs.has(id),
    tick,
  };
}

export const planRunner = createPlanRunner();
