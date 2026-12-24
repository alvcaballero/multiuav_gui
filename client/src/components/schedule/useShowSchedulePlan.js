import { useDispatch, useStore } from 'react-redux';

import { loadPlanToEditor } from '../../common/util/missionPlanLoader';
import { savedPlanIdOf } from '../../common/util/missionConvert';
import { errorsActions } from '../../store';
import { useDiscardConfirm } from '../mission/useDiscardConfirm';

// Puts a stored plan on screen (of a schedule, or one picked in the report), asking first if that would throw unsaved
// work away.
//
// Returns `showPlan(planId)` (resolves whether it is on screen now) and `discardDialog`, to be rendered.
export function useShowSchedulePlan() {
  const dispatch = useDispatch();
  const store = useStore();
  const { confirmDiscard, discardDialog } = useDiscardConfirm();

  const showPlan = async (planId) => {
    if (savedPlanIdOf(store.getState().mission) === planId) return true;
    if (!(await confirmDiscard())) return false;
    if (await loadPlanToEditor(planId, dispatch)) return true;
    dispatch(errorsActions.push('Could not show that plan'));
    return false;
  };

  return { showPlan, discardDialog };
}
