// The calls that act on missions and schedules: load, command, launch, schedule and what follows. Apart from
// `fetchs.js`, and with `fetch` injectable, so server/test can run them (the client has no test runner): imports
// carry their `.js`.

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
const send = async (fetchFn, url, { method = 'POST', body } = {}) => {
  const response = await fetchFn(url, {
    method,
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

const post = (fetchFn, url, body) => send(fetchFn, url, { body });
const withLowBatteryQuery = (url, allowLowBattery) =>
  allowLowBattery ? `${url}?allowLowBattery=true` : url;

/**
 * When every ERROR in a preflight refusal is something the operator may explicitly override (`loaded` to cancel a
 * waiting mission, `battery` to take off anyway), returns `{ loaded, battery }`; otherwise null (another error such
 * as `offline`, `busy`, or `far` blocks takeoff regardless).
 */
export const overridablePreflightOf = (problems) => {
  const errors = (problems ?? []).filter((p) => p && p.level !== 'warning');
  if (errors.length === 0) return null;
  if (!errors.every((p) => p.code === 'loaded' || p.code === 'battery')) return null;
  return {
    loaded: errors.filter((p) => p.code === 'loaded'),
    battery: errors.filter((p) => p.code === 'battery'),
  };
};

/**
 * Runs a launch or schedule-confirm action; if the server refuses ONLY due to a loaded mission and/or low battery,
 * asks the operator via `confirmReplace` / `confirmLowBattery` and retries once with the confirmed flags. Returns
 * null when the operator declines, or rethrows the refusal when a non-overridable error blocks it.
 */
export const withPreflightOverrides = async (action, { confirmReplace, confirmLowBattery }) => {
  try {
    return await action({ replaceLoaded: false, allowLowBattery: false });
  } catch (error) {
    const overridable =
      error instanceof MissionRefusal ? overridablePreflightOf(error.problems) : null;
    if (!overridable) throw error;
    let replaceLoaded = false;
    let allowLowBattery = false;
    if (overridable.loaded.length > 0) {
      if (!confirmReplace || !(await confirmReplace(overridable.loaded))) return null;
      replaceLoaded = true;
    }
    if (overridable.battery.length > 0) {
      if (!confirmLowBattery || !(await confirmLowBattery(overridable.battery))) return null;
      allowLowBattery = true;
    }
    return await action({ replaceLoaded, allowLowBattery });
  }
};

/**
 * The id of the stored plan that is the editor's: its own if it is stored and not edited, else it is stored now.
 * @param {object} mission `state.mission` as it was when the operator asked
 * @param {(planId: number) => void} onStored called as soon as it is stored, so that trying again (after any failure)
 *   does not store it twice
 * @param {typeof fetch} [fetchFn]
 * @returns {Promise<number>}
 */
export const ensureStoredPlan = async (mission, onStored, fetchFn = fetch) => {
  const planId = savedPlanIdOf(mission);
  if (planId != null) return planId;
  const { name, route } = mission;
  const stored = await post(fetchFn, '/api/missions/plans', {
    missionData: { name, tasks: routesToTasks(route) },
    name,
  });
  onStored(stored.id);
  return stored.id;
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
  const planId = await ensureStoredPlan(mission, onStored, fetchFn);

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

// A task held before takeoff: `action` is 'takeoff', 'pause-countdown' or 'cancel'.
export const takeoffAction = (taskId, action, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/tasks/${taskId}/${action}`);

// Supervision. No timeout on any of them: a mission abort answers when every vehicle was told, which takes minutes.
// `scope` is 'task' or 'mission'; `order` is 'pause', 'resume' or 'abort'.
export const controlOrder = (scope, id, order, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/${scope === 'task' ? 'tasks/' : ''}${id}/${order}`);

const get = (fetchFn, url) => send(fetchFn, url, { method: 'GET' });

export const getPendingDecisions = (fetchFn = fetch) =>
  get(fetchFn, '/api/missions/decisions?status=pending');

export const answerDecision = (id, choice, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/decisions/${id}`, { choice });

export const proposeRelief = (taskId, body, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/tasks/${taskId}/relief/proposal`, body);

/** IT TAKES OFF. `body`: `{ planId, confirmFailedUnknown }`. */
export const launchRelief = (taskId, body, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/tasks/${taskId}/relief/launch`, body);

export const getMissionStatus = (missionId, fetchFn = fetch) =>
  get(fetchFn, `/api/missions/${missionId}/status`);

export const getObstacleContext = (taskId, fetchFn = fetch) =>
  get(fetchFn, `/api/missions/tasks/${taskId}/obstacle-context`);

export const runManoeuvre = (taskId, body, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/tasks/${taskId}/obstacle-manoeuvre`, body);

// For the server the PRESENCE of `scheduledAt` is what tells "later" from "now", and JSON drops an undefined: a
// scheduling call with no date must never leave.
const requireDate = (body) => {
  if (typeof body?.scheduledAt !== 'string' || !body.scheduledAt) {
    throw new Error('No date to schedule: nothing was sent');
  }
  return body;
};

/** Loads the stored plan AND takes off now. */
export const launchPlanNow = (planId, optionsOrFetch, maybeFetch) => {
  const isFetch = typeof optionsOrFetch === 'function';
  const { replaceLoaded = false, allowLowBattery = false } = isFetch ? {} : (optionsOrFetch ?? {});
  const fetchFn = isFetch ? optionsOrFetch : (maybeFetch ?? fetch);
  return post(
    fetchFn,
    withLowBatteryQuery(`/api/missions/plans/${planId}/launch`, allowLowBattery),
    replaceLoaded ? { replaceLoaded: true } : {},
  );
};

/** `body`: `{ scheduledAt, toleranceS, autoLaunch }` (`scheduleBody`). Answers `{ scheduleId, schedule }`. */
export const schedulePlan = async (planId, body, fetchFn = fetch) =>
  post(fetchFn, `/api/missions/plans/${planId}/launch`, requireDate(body));

/**
 * A mission request to be flown NOW: `{ requestId }`. The server plans it and takes off on its own when the plan
 * arrives, unless something asks for a person (then it waits in Schedules).
 */
export const requestMissionNow = async (body, fetchFn = fetch) =>
  post(fetchFn, '/api/missions/requests', body);

/** A mission request with a date:`{ requestId, scheduleId }`. */
export const requestScheduledMission = async (body, fetchFn = fetch) =>
  post(fetchFn, '/api/missions/requests', requireDate(body));

export const getSchedules = (fetchFn = fetch) =>
  send(fetchFn, '/api/missions/schedules', { method: 'GET' });

// These answer the schedule.
export const patchSchedule = (id, body, fetchFn = fetch) =>
  send(fetchFn, `/api/missions/schedules/${id}`, { method: 'PATCH', body });

const onSchedule =
  (action) =>
  (id, fetchFn = fetch) =>
    post(fetchFn, `/api/missions/schedules/${id}/${action}`);

// `planId`: the plan the operator looked at. The server refuses (`PLAN_CHANGED`) if the row has another one by then.
export const confirmSchedule = (id, planId, optionsOrFetch, maybeFetch) => {
  const isFetch = typeof optionsOrFetch === 'function';
  const { replaceLoaded = false, allowLowBattery = false } = isFetch ? {} : (optionsOrFetch ?? {});
  const fetchFn = isFetch ? optionsOrFetch : (maybeFetch ?? fetch);
  return post(
    fetchFn,
    withLowBatteryQuery(`/api/missions/schedules/${id}/confirm`, allowLowBattery),
    { planId, ...(replaceLoaded ? { replaceLoaded: true } : {}) },
  );
};
export const cancelSchedule = onSchedule('cancel');
export const replanSchedule = onSchedule('replan');
export const extendSchedule = onSchedule('extend');
