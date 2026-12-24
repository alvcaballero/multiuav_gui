// The "plan on screen" rule: nothing that sends a vehicle (today Command; later Launch, Schedule and Confirm) acts
// on a plan the operator is not looking at. Here too: when the editor holds something that must not be overwritten.
// Pure, so server/test can run it (the client has no test runner): imports carry their `.js`.

import { savedPlanIdOf } from './missionConvert.js';

export const OTHER_PLAN = 'You are viewing another plan';
export const EDITED_PLAN = 'The plan was edited: load it again';

// How long before a waiting mission expires its "Extend" button shows.
export const EXTEND_WINDOW_MS = 5 * 60 * 1000;

/**
 * Why the stored plan `planId` is not what the editor shows, or null if it is. The one check for every action that
 * flies a stored plan (`mission.planId` today, `schedule.planId` later).
 * @param {number|null|undefined} planId
 * @param {{ savedPlan: {id: number, route: object[]}|null, route: object[] }} editor `state.mission`
 * @returns {string|null}
 */
export const planBlock = (planId, editor) => {
  if (planId != null && savedPlanIdOf(editor) === planId) return null;
  return planId != null && editor.savedPlan?.id === planId ? EDITED_PLAN : OTHER_PLAN;
};

/**
 * Why `mission` cannot be commanded now, or null if it can.
 * @param {object} args
 * @param {object|null|undefined} args.mission the selected mission (`state.activeMissions.items[...]`)
 * @param {object} args.editor `state.mission`
 * @param {number} [args.expectedMissionId] the mission the confirmation was opened for: a selection that changed
 *   while the operator was swiping is not the one confirmed
 * @param {number} [args.now]
 * @returns {string|null}
 */
export const commandBlock = ({ mission, editor, expectedMissionId, now = Date.now() }) => {
  if (expectedMissionId !== undefined && mission?.id !== expectedMissionId) {
    return 'The selected mission changed: check it and command again';
  }
  if (!mission) return 'No mission selected: load a plan or pick one in Active Missions';
  if (mission.status !== 'init') return 'The selected mission is not waiting for a command';
  if (!Object.values(mission.tasks ?? {}).some((t) => t.status === 'loaded')) {
    return 'No task of this mission is loaded on a vehicle';
  }
  if (mission.expiresAt && new Date(mission.expiresAt).getTime() <= now) {
    return 'The mission expired: load the plan again';
  }
  return planBlock(mission.planId, editor);
};

/** Whether showing the mission's own plan would lift this block. */
export const isPlanBlock = (reason) => reason === OTHER_PLAN || reason === EDITED_PLAN;

/** A plan on screen that exists nowhere else: replacing it loses it. */
export const hasUnsavedWork = (editor) => editor.route.length > 0 && savedPlanIdOf(editor) == null;

/**
 * Whether a plan the operator did not ask for may replace the editor: not over unsaved work, and not while the
 * selected mission waits for its Command (the plan on screen is what is about to be commanded). A selected mission
 * not received yet (just loaded) counts as waiting.
 * @param {{ editor: object, items: object, selectedMissionId: number|null }} args
 */
export const canReplaceEditor = ({ editor, items, selectedMissionId }) => {
  if (hasUnsavedWork(editor)) return false;
  if (selectedMissionId == null) return true;
  const selected = items[selectedMissionId];
  return selected != null && selected.status !== 'init';
};

/**
 * When a waiting mission expires, as the tracking panel shows it. `expiresAt` null: it never does.
 * @param {string|null|undefined} expiresAt
 * @param {number} now
 * @returns {{ at: number, minutesLeft: number, expired: boolean, canExtend: boolean }|null}
 */
export const expiryOf = (expiresAt, now) => {
  if (!expiresAt) return null;
  const at = new Date(expiresAt).getTime();
  const left = at - now;
  return {
    at,
    minutesLeft: Math.max(0, Math.ceil(left / 60000)),
    expired: left <= 0,
    canExtend: left <= EXTEND_WINDOW_MS,
  };
};
