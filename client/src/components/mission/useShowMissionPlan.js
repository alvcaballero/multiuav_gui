import { useDispatch, useStore } from 'react-redux';

import { savedPlanIdOf } from '../../common/util/missionConvert';
import { loadMissionPlanToEditor } from '../../common/util/missionPlanLoader';
import { activeMissionsActions, errorsActions } from '../../store';
import { useDiscardConfirm } from './useDiscardConfirm';

// Selects a mission and puts its plan on screen, asking first if that would throw unsaved work away. Whether the
// plan is already there is told by its id (and not edited), never by name: two missions may be called the same.
//
// Returns `showMissionPlan(mission)` and `discardDialog`, an element the caller must render.
export function useShowMissionPlan() {
  const dispatch = useDispatch();
  const store = useStore();
  const { confirmDiscard, discardDialog } = useDiscardConfirm();

  const showMissionPlan = async ({ id, planId }) => {
    const onScreen = planId != null && savedPlanIdOf(store.getState().mission) === planId;
    // "No" leaves both the plan and the selection as they were.
    if (!onScreen && planId != null && !(await confirmDiscard())) return;
    dispatch(activeMissionsActions.selectMission(id));
    if (!onScreen && !(await loadMissionPlanToEditor(id, dispatch))) {
      dispatch(errorsActions.push('Could not show the plan of this mission'));
    }
  };

  return { showMissionPlan, discardDialog };
}
