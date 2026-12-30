import { useCallback, useState } from 'react';
import { useStore } from 'react-redux';
import {
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
} from '@mui/material';

// Shared confirmation dialogs for the two operator-overridable preflight refusals:
//   - `loaded`: cancel another loaded (waiting) mission on those devices (`replaceLoaded`)
//   - `battery`: take off anyway below the safety threshold (`?allowLowBattery=true`, root tasks only)
// Used by Load (`useLoadMission`), Launch now (`LaunchConfirm`), and Schedule confirm (`ScheduleConfirm`).
export function usePreflightOverrides({ replaceConfirmLabel = 'Cancel it and continue' } = {}) {
  const store = useStore();
  const [askingBattery, setAskingBattery] = useState(null);
  const [askingReplace, setAskingReplace] = useState(null);

  const confirmLowBattery = useCallback(
    (problems) =>
      new Promise((resolve) => {
        setAskingBattery({
          problems,
          answer: (takeOff) => {
            setAskingBattery(null);
            resolve(takeOff);
          },
        });
      }),
    [],
  );

  const confirmReplace = useCallback(
    (problems) =>
      new Promise((resolve) => {
        setAskingReplace({
          problems: problems.filter((p) => p.code === 'loaded'),
          answer: (replace) => {
            setAskingReplace(null);
            resolve(replace);
          },
        });
      }),
    [],
  );

  const missionName = (id) => store.getState().activeMissions.items[id]?.name ?? 'mission';

  const overrideDialogs = (
    <>
      <Dialog
        open={askingBattery != null}
        onClose={() => askingBattery?.answer(false)}
        maxWidth="sm"
        fullWidth
      >
        <DialogTitle>Low battery</DialogTitle>
        <DialogContent>
          <DialogContentText component="div">
            {(askingBattery?.problems ?? []).map((problem) => (
              <div key={`${problem.task}-${problem.device}`}>{problem.message}</div>
            ))}
            <p>Take off anyway? This only covers the root tasks loaded now.</p>
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button autoFocus onClick={() => askingBattery?.answer(false)}>
            Cancel
          </Button>
          <Button color="warning" variant="contained" onClick={() => askingBattery?.answer(true)}>
            Take off anyway
          </Button>
        </DialogActions>
      </Dialog>

      <Dialog
        open={askingReplace != null}
        onClose={() => askingReplace?.answer(false)}
        maxWidth="sm"
        fullWidth
      >
        <DialogTitle>Cancel the loaded mission?</DialogTitle>
        <DialogContent>
          <DialogContentText component="div">
            {(askingReplace?.problems ?? []).map((problem) => (
              <div key={`${problem.task}-${problem.device}-${problem.missionId}`}>
                <strong>{problem.device}</strong>: {missionName(problem.missionId)} (#
                {problem.missionId}) will be cancelled.
              </div>
            ))}
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button autoFocus onClick={() => askingReplace?.answer(false)}>
            Keep it
          </Button>
          <Button color="warning" variant="contained" onClick={() => askingReplace?.answer(true)}>
            {replaceConfirmLabel}
          </Button>
        </DialogActions>
      </Dialog>
    </>
  );

  return { confirmLowBattery, confirmReplace, overrideDialogs };
}
