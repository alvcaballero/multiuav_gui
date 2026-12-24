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

import { lowBatteryProblems } from '../../common/util/fetchs';
import { loadPlanOnDevices } from '../../common/util/missionApi';
import { routesToTasks } from '../../common/util/missionConvert';
import { loadWarningsToShow, problemWhere } from '../../common/util/missionProblems';
import { useCatchCallback } from '../../reactHelper';
import { activeMissionsActions, missionActions } from '../../store';
import ProblemsDialog from './ProblemsDialog';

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
  const [asking, setAsking] = useState(null); // { problems, answer(boolean) } while the dialog is open
  const [warnings, setWarnings] = useState([]); // what the server found and did not refuse, told after the load
  const [replacing, setReplacing] = useState(null); // like `asking`, for the missions this load would cancel
  const [refused, setRefused] = useState([]); // the preflight's problems of a refused load

  const confirmReplace = (problems) =>
    new Promise((resolve) => {
      setReplacing({
        problems: problems.filter((p) => p.code === 'loaded'),
        answer: (replace) => {
          setReplacing(null);
          resolve(replace);
        },
      });
    });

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
      <DialogTitle>Plan loaded, with warnings</DialogTitle>
      <DialogContent>
        <DialogContentText component="div">
          {warnings.map((warning, i) => (
            <div key={`${problemWhere(warning)}-${i}`}>
              <strong>{problemWhere(warning) || 'plan'}</strong>: {warning.message}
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

  // A problem names its device, but the mission only by id: add the name the operator knows it by.
  const missionName = (id) => store.getState().activeMissions.items[id]?.name ?? 'mission';

  const replaceDialog = (
    <Dialog
      open={replacing != null}
      onClose={() => replacing?.answer(false)}
      maxWidth="sm"
      fullWidth
    >
      <DialogTitle>Cancel the loaded mission?</DialogTitle>
      <DialogContent>
        <DialogContentText component="div">
          {(replacing?.problems ?? []).map((problem) => (
            <div key={`${problem.task}-${problem.device}-${problem.missionId}`}>
              <strong>{problem.device}</strong>: {missionName(problem.missionId)} (#
              {problem.missionId}) will be cancelled.
            </div>
          ))}
        </DialogContentText>
      </DialogContent>
      <DialogActions>
        <Button autoFocus onClick={() => replacing?.answer(false)}>
          Keep it
        </Button>
        <Button color="warning" variant="contained" onClick={() => replacing?.answer(true)}>
          Cancel it and load
        </Button>
      </DialogActions>
    </Dialog>
  );

  // One element for the caller to render: every dialog of a load lives here.
  const dialogs = (
    <>
      {lowBatteryDialog}
      {replaceDialog}
      {warningsDialog}
      <ProblemsDialog title="Plan not loaded" problems={refused} onClose={() => setRefused([])} />
    </>
  );

  return { loadMission, loading, lowBatteryDialog: dialogs };
}
