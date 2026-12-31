import { useDispatch, useSelector } from 'react-redux';
import {
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
} from '@mui/material';

import { answerDecision } from '../../common/util/missionApi';
import { missionActions } from '../../common/util/supervisionRules';
import { errorsActions, supervisionActions } from '../../store';
import { deviceName } from './OrderControls';
import { sendOrder } from './supervisionRequests';

const unique = (tasks, devices) =>
  [...new Set(tasks.map((t) => deviceName(devices, t.deviceId)))].join(', ');

const FLYING = ['loaded', 'commanded', 'running'];

/** The orders that ask first: every abort, and a mission resume that restarts several vehicles. */
const ConfirmOrderDialog = ({ dialog, onClose }) => {
  const dispatch = useDispatch();
  const { scope, id, order, decisionId } = dialog;
  const devices = useSelector((state) => state.devices.items);
  const supports = useSelector((state) => state.supervision.supports);
  const missions = useSelector((state) => state.activeMissions.items);
  const mission =
    scope === 'mission' ? missions[id] : Object.values(missions).find((m) => m.tasks[id]);
  const tasks = Object.values(mission?.tasks ?? {});
  const aimed =
    scope === 'task'
      ? tasks.filter((t) => t.id === id)
      : order === 'resume'
        ? missionActions(mission ?? { status: 'init' }).resumes
        : tasks.filter((t) => FLYING.includes(t.status));

  const names = unique(aimed, devices);
  const stopOnly = unique(
    aimed.filter((t) => supports[t.deviceId]?.abort === 'stop_only'),
    devices,
  );

  const confirm = async () => {
    onClose();
    // A decision of a mission already closed: the mission order would be refused and leave it pending.
    if (decisionId && mission && mission.status !== 'running') {
      try {
        const answer = await answerDecision(decisionId, 'abort_all');
        dispatch(supervisionActions.upsertDecision({ row: answer.decision, now: Date.now() }));
        if (answer.error) dispatch(errorsActions.push(`Abort all: ${answer.error}`));
      } catch (error) {
        dispatch(errorsActions.push(`Abort all: ${error.message}`));
      }
      return;
    }
    sendOrder({ scope, id, order }, dispatch);
  };

  const abort = order === 'abort';
  const who = scope === 'mission' ? `all robots of ${mission?.name ?? `mission ${id}`}` : names;

  return (
    <Dialog open onClose={onClose} aria-labelledby="confirm-order-title">
      <DialogTitle id="confirm-order-title">
        {abort ? `Abort ${who}?` : `Resume ${who}?`}
      </DialogTitle>
      <DialogContent>
        {abort ? (
          <>
            <DialogContentText>
              {scope === 'mission'
                ? `Every vehicle in flight${names ? ` (${names})` : ''} is brought home and nothing else is launched.`
                : 'It returns home, or stops where it is if it cannot return.'}
            </DialogContentText>
            {stopOnly && (
              <DialogContentText color="error">
                {`${stopOnly}: stops and hovers, does NOT return on its own.`}
              </DialogContentText>
            )}
          </>
        ) : (
          <DialogContentText>{`${aimed.length} vehicles start flying again: ${names}.`}</DialogContentText>
        )}
      </DialogContent>
      <DialogActions>
        <Button color="inherit" onClick={onClose}>
          Back
        </Button>
        <Button variant="contained" color={abort ? 'error' : 'primary'} onClick={confirm}>
          {abort ? `Abort ${scope === 'mission' ? 'all' : names}` : 'Resume all'}
        </Button>
      </DialogActions>
    </Dialog>
  );
};

export default ConfirmOrderDialog;
