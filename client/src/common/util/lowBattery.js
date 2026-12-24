// Taking off with a low battery: what the operator is asked before a load (server/CLAUDE.md › BATTERY_MIN_TAKEOFF_PERCENT).
// The server refuses to load a task on a vehicle whose battery is under its minimum and, while planning
// (POST /missions/check), reports it as a WARNING on `field: 'battery'`. The client asks BEFORE loading: a load the
// server refuses has already created its Mission, plan and tasks, and trying again would leave a dead copy behind.
// Pure, so the server's tests can run it (the client has no test runner).

export const BATTERY_FIELD = 'battery';

/**
 * The battery problems of a check that matter NOW: the ones of the root tasks (no `depends_on`), which are the ones
 * this load puts on a vehicle. The others are loaded later by the dispatcher and checked again with the battery of
 * that moment, so asking about them here would be asking for something the answer does not cover.
 * @param {{ task: string|null, field: string }[]} problems `problems` of POST /missions/check
 * @param {{ task_id: string, depends_on?: string[] }[]} tasks the tasks that were checked (`routesToTasks`)
 * @returns {object[]}
 */
export function lowBatteryOfRoots(problems, tasks) {
  const roots = new Set(tasks.filter((t) => !t.depends_on?.length).map((t) => t.task_id));
  return (problems ?? []).filter((p) => p.field === BATTERY_FIELD && roots.has(p.task));
}
