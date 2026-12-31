// The supervision calls and where their answers go. Not components: the buttons that start one may be gone (a popover
// closed) by the time it answers, so everything lands in the store.

import {
  controlOrder,
  getMissionStatus,
  getPendingDecisions,
  MissionRefusal,
} from '../../common/util/missionApi';
import { needsConfirmation, resultStyle } from '../../common/util/supervisionRules';
import { errorsActions, supervisionActions } from '../../store';

let lastRequest = 0;
const CONFIRMED_SHOWN_MS = 10000;

const NO_ANSWER = 'No answer from the server: the order may still be running. Check the vehicle.';

/** Sends a pause / resume / abort and records what each vehicle did. Resolves to the answer, or null. */
export const sendOrder = async ({ scope, id, order }, dispatch) => {
  const requestId = ++lastRequest;
  const key = `${scope}:${id}`;
  dispatch(supervisionActions.orderStarted({ key, order, requestId }));
  try {
    const answer = await controlOrder(scope, id, order);
    // A mission order answers per task: each row shows its own.
    for (const result of answer.results ?? []) {
      const taskKey = `task:${result.taskId}`;
      dispatch(supervisionActions.taskResult({ key: taskKey, order, requestId, result }));
    }
    dispatch(
      supervisionActions.orderFinished({
        key,
        requestId,
        ...(scope === 'task' ? { result: answer } : { results: answer.results }),
        warnings: answer.warnings,
      }),
    );
    const results = answer.results ?? [answer];
    const failed = results.filter((r) => resultStyle(r.result).severity !== 'success');
    if (failed.length) {
      dispatch(
        errorsActions.push(
          `${order} NOT done: ${failed.map((r) => `${resultStyle(r.result).label} (${r.message})`).join('; ')}`,
        ),
      );
    } else if (!answer.warnings?.length) {
      setTimeout(() => dispatch(supervisionActions.expireOrder(requestId)), CONFIRMED_SHOWN_MS);
    }
    return answer;
  } catch (error) {
    const message = error instanceof MissionRefusal ? error.message : NO_ANSWER;
    dispatch(supervisionActions.orderFinished({ key, requestId, error: message }));
    dispatch(errorsActions.push(`${order}: ${message}`));
    return null;
  }
};

/** One click, or the confirmation first (`SupervisionHost`). */
export const requestOrder = ({ scope, id, order, resumes }, dispatch) => {
  if (needsConfirmation(order, scope, resumes)) {
    dispatch(supervisionActions.openDialog({ type: 'confirm', scope, id, order }));
  } else sendOrder({ scope, id, order }, dispatch);
};

/** Open incidents, coverage and what each device can be ordered. A mission without it keeps what it had. */
export const loadMissionStatus = async (missionId, dispatch) => {
  const requestedAt = Date.now();
  try {
    const status = await getMissionStatus(missionId);
    dispatch(supervisionActions.missionStatus({ status, requestedAt, now: Date.now() }));
  } catch (error) {
    console.warn(`Status of mission ${missionId} not read: ${error.message}`);
  }
};

export const loadDecisions = async (dispatch) => {
  const requestedAt = Date.now();
  try {
    const rows = await getPendingDecisions();
    dispatch(supervisionActions.setPendingDecisions({ rows, requestedAt, now: Date.now() }));
  } catch (error) {
    dispatch(errorsActions.push(`Could not read pending failure decisions: ${error.message}`));
  }
};
