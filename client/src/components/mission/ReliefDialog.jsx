import { useEffect, useRef, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  Alert,
  Button,
  Checkbox,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  FormControlLabel,
  MenuItem,
  TextField,
  Typography,
} from '@mui/material';
import { enqueueSnackbar } from 'notistack';

import { answerDecision, launchRelief, proposeRelief } from '../../common/util/missionApi';
import { errorsActions, supervisionActions } from '../../store';

const where = ({ name, position, ageMs, known, inAir }) => {
  if (!position) return `${name}: position never received`;
  const age = ageMs == null ? 'age unknown' : `${Math.round(ageMs / 1000)} s ago`;
  const state = inAir == null ? 'not known if in the air' : inAir ? 'IN THE AIR' : 'on the ground';
  return `${name}: ${position.latitude.toFixed(6)}, ${position.longitude.toFixed(6)} (${known ? '' : 'last seen, '}${age}), ${state}`;
};

/**
 * Relief of a failed task, in two steps: the proposal the server computed, then the launch behind its own
 * confirmation. With `decisionId` the first proposal answers that pending decision with "reassign".
 */
const ReliefDialog = ({ taskId, decisionId, deviceId: preferred, onClose }) => {
  const dispatch = useDispatch();
  const [proposal, setProposal] = useState(null);
  const [problem, setProblem] = useState(null);
  const [problems, setProblems] = useState([]);
  const [busy, setBusy] = useState(false);
  const [includeUnproven, setIncludeUnproven] = useState(false);
  const [confirming, setConfirming] = useState(false);
  const [confirmUnknown, setConfirmUnknown] = useState(false);
  const requestRef = useRef(0);
  const task = useSelector((state) =>
    Object.values(state.activeMissions.items)
      .flatMap((m) => Object.values(m.tasks))
      .find((t) => t.id === taskId),
  );

  const ask = async ({ deviceId, unproven = includeUnproven, answer, notice = null } = {}) => {
    const mine = ++requestRef.current;
    setBusy(true);
    setConfirming(false);
    setConfirmUnknown(false);
    setProblem(notice);
    setProblems([]);
    const body = { ...(deviceId != null && { deviceId }), includeUnproven: unproven };
    try {
      let next;
      let note = notice;
      if (answer) {
        try {
          const answered = await answerDecision(answer, 'reassign');
          dispatch(supervisionActions.upsertDecision({ row: answered.decision, now: Date.now() }));
          if (answered.error) throw new Error(answered.error);
          next = answered.proposal;
        } catch (error) {
          if (error.code !== 'ALREADY_RESOLVED') throw error;
          note = 'The decision was already resolved. This proposal does not change that.';
          next = await proposeRelief(taskId, body);
        }
      } else next = await proposeRelief(taskId, body);
      if (mine !== requestRef.current) return;
      setProposal(next);
      setProblem(note);
    } catch (error) {
      if (mine !== requestRef.current) return;
      setProposal(null);
      setProblem(error.message);
    }
    setBusy(false);
  };

  // Once per dialog: the host remounts it for another task.
  const askedRef = useRef(false);
  useEffect(() => {
    if (askedRef.current) return;
    askedRef.current = true;
    ask({ answer: decisionId, deviceId: preferred });
  });

  const launch = async () => {
    setBusy(true);
    setProblem(null);
    try {
      const launched = await launchRelief(taskId, {
        planId: proposal.planId,
        confirmFailedUnknown: confirmUnknown,
      });
      enqueueSnackbar(`Relief launched: mission ${launched.missionId}`, { variant: 'success' });
      onClose();
    } catch (error) {
      // The dialog may be closed by now: the refusal is said anyway.
      dispatch(errorsActions.push(`Relief: ${error.message}`));
      if (error.code === 'STALE_PROPOSAL') {
        await ask({
          deviceId: proposal.device?.id,
          notice: `${error.message}. This is a new proposal: check it again.`,
        });
        return;
      }
      setProblem(error.message);
      setProblems(error.problems ?? []);
      setConfirming(false);
      setBusy(false);
    }
  };

  const shown = problems.length ? problems : (proposal?.problems ?? []);
  const launchable = proposal?.canLaunch && !busy;

  return (
    <Dialog open onClose={onClose} fullWidth maxWidth="sm" aria-labelledby="relief-title">
      <DialogTitle id="relief-title">
        {`Relief of task ${proposal?.taskKey ?? task?.taskKey ?? taskId}`}
      </DialogTitle>
      <DialogContent sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
        {problem && <Alert severity="warning">{problem}</Alert>}
        {busy && <CircularProgress size={24} aria-label="Working" sx={{ alignSelf: 'center' }} />}
        {!proposal && !busy && (
          <Button onClick={() => ask()} sx={{ alignSelf: 'flex-start' }}>
            Ask again
          </Button>
        )}
        {proposal && (
          <>
            <TextField
              select
              size="small"
              label="Relief vehicle"
              value={proposal.device?.id ?? ''}
              disabled={busy}
              onChange={(e) => ask({ deviceId: e.target.value })}
              helperText={proposal.device ? '' : 'No vehicle can fly it now'}
              sx={{ mt: 1 }}
            >
              {proposal.candidates.map((c) => (
                <MenuItem
                  key={c.deviceId}
                  value={c.deviceId}
                  sx={{ whiteSpace: 'normal', display: 'block' }}
                >
                  <Typography variant="body2">{c.name}</Typography>
                  <Typography variant="caption" color="text.secondary">
                    {c.eligible ? 'available' : `cannot: ${c.reason}`}
                  </Typography>
                </MenuItem>
              ))}
            </TextField>
            <Typography variant="body2">
              {`Waypoints left to fly: ${proposal.waypoints.pending.length}. Visited without capture proof: ${proposal.waypoints.unproven.length}.`}
            </Typography>
            {proposal.waypoints.unproven.length > 0 && (
              <FormControlLabel
                control={
                  <Checkbox
                    checked={includeUnproven}
                    disabled={busy}
                    onChange={(e) => {
                      setIncludeUnproven(e.target.checked);
                      ask({ deviceId: proposal.device?.id, unproven: e.target.checked });
                    }}
                  />
                }
                label="Fly the unproven ones again"
              />
            )}
            <Typography variant="body2">
              {proposal.movedTasks.length
                ? `Tasks moved to the relief: ${proposal.movedTasks.map((t) => t.taskKey).join(', ')}`
                : 'No other task moves to the relief.'}
            </Typography>
            <Typography variant="body2">{`Failed vehicle, ${where(proposal.failedVehicle)}`}</Typography>
            {shown.map((p) => (
              <Alert
                key={`${p.code}-${p.task}-${p.message}`}
                severity={p.level === 'warning' ? 'warning' : 'error'}
              >
                {p.message}
              </Alert>
            ))}
            {!proposal.device &&
              proposal.candidates.map((c) => (
                <Typography key={c.deviceId} variant="caption" color="error">
                  {`${c.name}: ${c.reason}`}
                </Typography>
              ))}
          </>
        )}
        {confirming && (
          <Alert severity="error" variant="outlined">
            <strong>{`${proposal.device?.name} WILL TAKE OFF as soon as you confirm.`}</strong>
            {proposal.needsConfirmation && (
              <FormControlLabel
                control={
                  <Checkbox
                    checked={confirmUnknown}
                    onChange={(e) => setConfirmUnknown(e.target.checked)}
                  />
                }
                label={`I accept that where ${proposal.failedVehicle.name} is, is unknown`}
              />
            )}
          </Alert>
        )}
      </DialogContent>
      <DialogActions>
        {confirming ? (
          <>
            <Button color="inherit" disabled={busy} onClick={() => setConfirming(false)}>
              Back
            </Button>
            <Button
              variant="contained"
              color="error"
              disabled={!launchable || (proposal.needsConfirmation && !confirmUnknown)}
              // It takes the place of "Launch relief…": the second click of a double click must not take off.
              onClick={(e) => e.detail < 2 && launch()}
            >
              {`Take off ${proposal.device?.name}`}
            </Button>
          </>
        ) : (
          <>
            <Button color="inherit" onClick={onClose}>
              Close
            </Button>
            <Button variant="contained" disabled={!launchable} onClick={() => setConfirming(true)}>
              Launch relief…
            </Button>
          </>
        )}
      </DialogActions>
    </Dialog>
  );
};

export default ReliefDialog;
