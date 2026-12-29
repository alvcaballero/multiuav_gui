// How the problems of the server's mission validator (`models/mission/missionValidator.js`) are told to the operator.
// Shared by the Validate button and by the notice that follows a load. The rules are the server's: nothing is decided
// here. Pure, so server/test can run it (the client has no test runner).

import { lowBatteryOfRoots } from './lowBattery.js';

/**
 * Where a problem is, as the server locates it: `T1 · wp 3 · action.gimbal` (`wp` is 0-based on the wire and 1-based
 * on screen, like server `formatProblem`).
 * @param {{ task?: string|null, wp?: number|null, field?: string|null }} problem
 */
export const problemWhere = ({ task, wp, field }) =>
  [task, wp != null ? `wp ${wp + 1}` : null, field].filter(Boolean).join(' · ');

/**
 * The warnings a load answered with that are worth telling AFTER it: all of them except the low-battery ones of the
 * root tasks, which the operator was asked about (and answered) before the load started (`useLoadMission`). The
 * battery warnings of the other tasks stay: the dispatcher checks them again, with the battery of that moment.
 * @param {object[]|undefined} warnings `warnings` of POST /missions/plans/:id/load (absent from an older server)
 * @param {{ task_id: string, depends_on?: string[] }[]} tasks the tasks that were loaded (`routesToTasks`)
 * @returns {object[]}
 */
export function loadWarningsToShow(warnings, tasks) {
  const answered = new Set(lowBatteryOfRoots(warnings, tasks));
  return (warnings ?? []).filter((warning) => !answered.has(warning));
}

/**
 * Groups validator problems by task id (`byTask`) and by `${task}:${wp}` (`byWp`, 0-based wp index)
 * so the mission editor can mark each task and waypoint directly.
 * @param {object[]|undefined} problems
 * @returns {{ byTask: Record<string, object[]>, byWp: Record<string, object[]> }}
 */
export function groupProblems(problems) {
  const byTask = {};
  const byWp = {};
  for (const problem of problems ?? []) {
    if (!problem?.task) continue;
    (byTask[problem.task] ??= []).push(problem);
    if (problem.wp != null) {
      const key = `${problem.task}:${problem.wp}`;
      (byWp[key] ??= []).push(problem);
    }
  }
  return { byTask, byWp };
}
