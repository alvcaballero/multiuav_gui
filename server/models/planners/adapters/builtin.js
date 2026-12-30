import { planNearestNeighbor } from '../builtin/nearestNeighbor.js';

// The planner inside the GCS, with the same three calls as every adapter (see smartFlies.js), so nothing outside
// `planners/` knows it is not an HTTP one. It plans in `submit` (at most MAX_TARGETS points, and every
// step is bounded: a fraction of a second at worst) and keeps the answer until the runner asks for it.
//   check()  always ok: there is nothing to reach
//   submit() throws BuiltinPlanError when the request cannot be planned (the runner reports it as a refusal)
//   poll()   gives the plan once and forgets it

/**
 * @param {{ plan?: typeof planNearestNeighbor }} [options] injectable for tests
 */
export function createBuiltinAdapter({ plan = planNearestNeighbor } = {}) {
  const results = new Map();

  return {
    async check() {
      return { ok: true };
    },

    async submit(missionRequest) {
      const { tasks, warnings } = plan(missionRequest);
      results.set(String(missionRequest.id), { name: missionRequest.name, tasks });
      return { warnings };
    },

    async poll(id) {
      const result = results.get(String(id));
      if (!result) return { status: 'failed', error: `no plan was made for mission ${id}` };
      results.delete(String(id));
      return { status: 'done', plan: result };
    },
  };
}
