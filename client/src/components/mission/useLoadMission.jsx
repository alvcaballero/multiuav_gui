import { useRef, useState } from 'react';
import { useDispatch, useStore } from 'react-redux';
import {
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
} from '@mui/material';

import { commandLoadMission, lowBatteryProblems } from '../../common/util/fetchs';
import { routesToTasks } from '../../common/util/missionConvert';
import { loadWarningsToShow, problemWhere } from '../../common/util/missionProblems';
import { useCatchCallback } from '../../reactHelper';
import { activeMissionsActions, missionActions } from '../../store';

// What "Load mission" does in every place that offers it: load the mission being edited and select the one the
// server created, so it is the one the Command button flies. Before that, if a vehicle that is about to take off is
// under the server's battery minimum, the operator is asked: the server refuses such a load unless told otherwise
// (`?allowLowBattery=true`), and a refused load has already created a Mission that would stay behind.
//
// Returns `loadMission`, `loading` (a load is going on, or waiting for the answer: the guard against a double click,
// which would create two Missions) and `lowBatteryDialog`, an element the caller must render.
export function useLoadMission() {
  const dispatch = useDispatch();
  const store = useStore();
  const busyRef = useRef(false);
  const [loading, setLoading] = useState(false);
  const [asking, setAsking] = useState(null); // { problems, answer(boolean) } while the dialog is open
  const [warnings, setWarnings] = useState([]); // what the server found and did not refuse, told after the load

  const confirmTakeOff = (problems) =>
    new Promise((resolve) => {
      setAsking({
        problems,
        answer: (takeOff) => {
          setAsking(null);
          resolve(takeOff);
        },
      });
    });

  const loadMission = useCatchCallback(async () => {
    if (busyRef.current) return undefined;
    busyRef.current = true;
    setLoading(true);
    try {
      const mission = store.getState().mission;
      const lowBattery = await lowBatteryProblems(mission);
      // "No" loads nothing at all.
      if (lowBattery.length > 0 && !(await confirmTakeOff(lowBattery))) return undefined;
      const res = await commandLoadMission(mission, { allowLowBattery: lowBattery.length > 0 });
      if (res?.missionId != null) dispatch(activeMissionsActions.selectMission(res.missionId));
      // Loading it again without editing it flies this same plan.
      if (res?.planId != null)
        dispatch(missionActions.planSaved({ planId: res.planId, route: mission.route }));
      // The low battery of the roots was answered before the load: it is not told again.
      setWarnings(loadWarningsToShow(res?.warnings, routesToTasks(mission.route)));
      return res;
    } finally {
      busyRef.current = false;
      setLoading(false);
    }
  }, [store, dispatch]);

  const lowBatteryDialog = (
    <Dialog open={asking != null} onClose={() => asking?.answer(false)} maxWidth="sm" fullWidth>
      <DialogTitle>Low battery</DialogTitle>
      <DialogContent>
        <DialogContentText component="div">
          {(asking?.problems ?? []).map((problem) => (
            <div key={`${problem.task}-${problem.device}`}>{problem.message}</div>
          ))}
          <p>Take off anyway? This only covers the vehicles loaded now.</p>
        </DialogContentText>
      </DialogContent>
      <DialogActions>
        <Button autoFocus onClick={() => asking?.answer(false)}>
          Cancel
        </Button>
        <Button color="warning" variant="contained" onClick={() => asking?.answer(true)}>
          Take off anyway
        </Button>
      </DialogActions>
    </Dialog>
  );

  const warningsDialog = (
    <Dialog open={warnings.length > 0} onClose={() => setWarnings([])} maxWidth="sm" fullWidth>
      <DialogTitle>Mission loaded, with warnings</DialogTitle>
      <DialogContent>
        <DialogContentText component="div">
          {warnings.map((warning, i) => (
            <div key={`${problemWhere(warning)}-${i}`}>
              <strong>{problemWhere(warning) || 'mission'}</strong>: {warning.message}
            </div>
          ))}
        </DialogContentText>
      </DialogContent>
      <DialogActions>
        <Button autoFocus onClick={() => setWarnings([])}>
          OK
        </Button>
      </DialogActions>
    </Dialog>
  );

  // One element for the caller to render: both dialogs of a load live here.
  const dialogs = (
    <>
      {lowBatteryDialog}
      {warningsDialog}
    </>
  );

  return { loadMission, loading, lowBatteryDialog: dialogs };
}
