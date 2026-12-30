import { useRef, useState } from 'react';
import { useDispatch, useStore } from 'react-redux';

import { lowBatteryProblems } from '../../common/util/fetchs';
import { loadPlanOnDevices } from '../../common/util/missionApi';
import { routesToTasks } from '../../common/util/missionConvert';
import { loadWarningsToShow } from '../../common/util/missionProblems';
import { useCatchCallback } from '../../reactHelper';
import { activeMissionsActions, missionActions } from '../../store';
import ProblemsDialog from './ProblemsDialog';
import WarningsDialog from './WarningsDialog';
import { usePreflightOverrides } from './usePreflightOverrides';

// What "Load plan" does in every place that offers it: store the plan being edited if it is new or edited, load it,
// and select the mission the server created, so it is the one the Command button flies. Before that, if a vehicle
// that is about to take off is under the server's battery minimum, the operator is asked: the server refuses such a
// load unless told otherwise (`?allowLowBattery=true`). It also asks before cancelling the missions those vehicles
// already have loaded.
//
// Returns `loadMission`, `loading` (a load is going on, or waiting for an answer: the guard against a double click,
// which would create two Missions) and `lowBatteryDialog`, an element the caller must render.
export function useLoadMission() {
  const dispatch = useDispatch();
  const store = useStore();
  const busyRef = useRef(false);
  const [loading, setLoading] = useState(false);
  const [warnings, setWarnings] = useState([]); // what the server found and did not refuse, told after the load
  const [refused, setRefused] = useState([]); // the preflight's problems of a refused load
  const { confirmLowBattery, confirmReplace, overrideDialogs } = usePreflightOverrides({
    replaceConfirmLabel: 'Cancel it and load',
  });

  const loadMission = useCatchCallback(async () => {
    if (busyRef.current) return undefined;
    busyRef.current = true;
    setLoading(true);
    try {
      const mission = store.getState().mission;
      const lowBattery = await lowBatteryProblems(mission);
      // "No" loads nothing at all.
      if (lowBattery.length > 0 && !(await confirmLowBattery(lowBattery))) return undefined;
      const res = await loadPlanOnDevices({
        mission,
        allowLowBattery: lowBattery.length > 0,
        // Loading it again without editing it loads this same plan. Not if another plan took the editor meanwhile:
        // that one keeps its own.
        onStored: (planId) => {
          if (store.getState().mission.route === mission.route) {
            dispatch(missionActions.planSaved({ planId, route: mission.route }));
          }
        },
        confirmReplace,
      });
      if (res == null) return undefined;
      if (res.missionId != null) dispatch(activeMissionsActions.selectMission(res.missionId));
      // The low battery of the roots was answered before the load: it is not told again.
      setWarnings(loadWarningsToShow(res.warnings, routesToTasks(mission.route)));
      return res;
    } catch (error) {
      if (!error.problems?.length) throw error;
      setRefused(error.problems);
      return undefined;
    } finally {
      busyRef.current = false;
      setLoading(false);
    }
  }, [store, dispatch, confirmLowBattery, confirmReplace]);

  // One element for the caller to render: every dialog of a load lives here.
  const dialogs = (
    <>
      {overrideDialogs}
      <WarningsDialog
        title="Plan loaded, with warnings"
        warnings={warnings}
        onClose={() => setWarnings([])}
      />
      <ProblemsDialog title="Plan not loaded" problems={refused} onClose={() => setRefused([])} />
    </>
  );

  return { loadMission, loading, lowBatteryDialog: dialogs };
}
