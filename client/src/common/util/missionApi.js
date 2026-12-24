// The calls that act on missions: load, command, cancel, extend. Apart from `fetchs.js`, and with `fetch` injectable,
// so server/test can run the load sequence (the client has no test runner): imports carry their `.js`.

import { routesToTasks, savedPlanIdOf } from './missionConvert.js';

/** A request the server refused: `code` and the preflight's `problems` when it sent them. */
export class MissionRefusal extends Error {
  constructor(message, { code = null, problems = [] } = {}) {
    super(message);
    this.code = code;
    this.problems = problems;
  }
}

// A refusal comes back as `{ error, code?, problems? }`: show its message, not raw JSON.
const post = async (fetchFn, url, body) => {
  const response = await fetchFn(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    ...(body !== undefined && { body: JSON.stringify(body) }),
  });
  const text = await response.text();
  let data = null;
  try {
    data = JSON.parse(text);
  } catch {
    // not JSON: the text is the message
  }
  if (!response.ok) {
    throw new MissionRefusal(data?.error ?? (text || `HTTP ${response.status}`), {
      code: data?.code,
      problems: data?.problems,
    });
  }
  if (data?.state === 'error') throw new MissionRefusal(data.msg);
  return data;
};

/**
 * "Load plan": stores the editor's plan if it is new or edited, then loads the stored plan on its devices (creating a
 * Mission that waits for its command).
 * @param {object} args
 * @param {object} args.mission `state.mission` as it was when the operator asked
 * @param {boolean} [args.allowLowBattery] the operator confirmed taking off under the battery minimum (QUERY only)
 * @param {(planId: number) => void} args.onStored called as soon as a plan is stored, so that trying again (after any
 *   failure) does not store it twice
 * @param {(problems: object[]) => Promise<boolean>} args.confirmReplace asks whether to cancel the missions those
 *   devices already have loaded
 * @param {typeof fetch} [args.fetchFn]
 * @returns {Promise<{ missionId: number, planId: number, results: object[], warnings: object[] }|null>} null when the
 *   operator said no
 */
export const loadPlanOnDevices = async ({
  mission,
  allowLowBattery = false,
  onStored,
  confirmReplace,
  fetchFn = fetch,
}) => {
  let planId = savedPlanIdOf(mission);
  if (planId == null) {
    const { name, route } = mission;
    const stored = await post(fetchFn, '/api/missions/plans', {
      missionData: { name, tasks: routesToTasks(route) },
      name,
    });
    planId = stored.id;
    onStored(planId);
  }

  const url = `/api/missions/plans/${planId}/load${allowLowBattery ? '?allowLowBattery=true' : ''}`;
  try {
    return await post(fetchFn, url, {});
  } catch (error) {
    if (error.code !== 'LOADED_MISSION') throw error;
    if (!(await confirmReplace(error.problems))) return null;
    return post(fetchFn, url, { replaceLoaded: true });
  }
};

// Command an already-loaded mission by its id: the server commands each LOADED root task and the dispatcher runs
// the rest.
export const commandMission = (missionId, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/${missionId}/command`);

// Both only for a mission still waiting for its command; they answer the mission.
export const cancelMission = (missionId, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/${missionId}/cancel`);

export const extendMission = (missionId, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/${missionId}/extend`);
