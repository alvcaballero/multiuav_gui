import { useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Checkbox,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  FormControlLabel,
  Typography,
} from '@mui/material';
import { useDispatch } from 'react-redux';

import { getObstacleContext, MissionRefusal, runManoeuvre } from '../../common/util/missionApi';
import { localExpiry, manoeuvreText, readingText } from '../../common/util/supervisionRules';
import { useSecondsLeft } from '../../common/util/useSecondsLeft';
import { errorsActions } from '../../store';

const SIDES = ['front', 'left', 'right', 'up', 'down', 'back'];
const REFRESH_MS = 15000;
const MOVES = ['climb', 'sidestep_left', 'sidestep_right'];

const OUTCOME = {
  confirmed: { label: 'Confirmed', severity: 'success' },
  unconfirmed: { label: 'NOT confirmed', severity: 'warning' },
  refused: { label: 'Refused', severity: 'error' },
  cancelled: { label: 'Cancelled', severity: 'warning' },
  stopped: { label: 'Stopped by the GCS', severity: 'warning' },
  unsupported: { label: 'Not supported', severity: 'error' },
};
const outcomeOf = (result) => OUTCOME[result] ?? OUTCOME.unconfirmed;

/**
 * A vehicle stopped by an obstacle: what its sensors say and the manoeuvres the server computed. The proposal expires,
 * so it is read again, except while the operator is confirming one (the confirmation is for what was on screen).
 */
const ObstacleDialog = ({ taskId, onClose }) => {
  const dispatch = useDispatch();
  const [context, setContext] = useState(null);
  const [deadline, setDeadline] = useState(null);
  const [problem, setProblem] = useState(null);
  const [outcome, setOutcome] = useState(null);
  const [chosen, setChosen] = useState(null);
  const [resume, setResume] = useState(false);
  const [running, setRunning] = useState(false);
  const requestRef = useRef(0);
  const secondsLeft = useSecondsLeft(deadline);
  const expired = secondsLeft === 0;

  const show = (next) => {
    setContext(next);
    setDeadline(localExpiry(next, Date.now()));
  };

  const refresh = async () => {
    const mine = ++requestRef.current;
    setChosen(null);
    try {
      const next = await getObstacleContext(taskId);
      if (mine !== requestRef.current) return;
      show(next);
      setProblem(null);
    } catch (error) {
      if (mine !== requestRef.current) return;
      setContext(null);
      setProblem(error.message);
    }
  };

  const askedRef = useRef(false);
  useEffect(() => {
    if (askedRef.current) return;
    askedRef.current = true;
    refresh();
  });

  // The distances on screen must not grow old: read again, but never under a confirmation.
  useEffect(() => {
    if (chosen || running) return undefined;
    if (expired) refresh();
    const timer = setInterval(refresh, REFRESH_MS);
    return () => clearInterval(timer);
    // `refresh` is remade on every render.
  }, [expired, chosen, running]); // eslint-disable-line @eslint-react/exhaustive-deps

  const choose = (id) => {
    requestRef.current += 1; // an answer on its way must not replace what is being confirmed
    setResume(false);
    setChosen(id);
  };

  const execute = async (manoeuvre, andResume) => {
    setRunning(true);
    setChosen(null);
    setOutcome(null);
    setProblem(null);
    let failure = null;
    try {
      const answer = await runManoeuvre(taskId, { manoeuvreId: manoeuvre.id, resume: andResume });
      setOutcome({ ...answer, name: manoeuvreText(manoeuvre) });
      if (outcomeOf(answer.result).severity !== 'success') {
        dispatch(
          errorsActions.push(`Manoeuvre ${outcomeOf(answer.result).label}: ${answer.message}`),
        );
      }
    } catch (error) {
      failure =
        error instanceof MissionRefusal
          ? error.message
          : 'No answer from the server: the manoeuvre may still be running. Check the vehicle.';
      dispatch(errorsActions.push(`Manoeuvre: ${failure}`));
    }
    await refresh();
    if (failure) setProblem(failure);
    setRunning(false);
  };

  const manoeuvre = context?.manoeuvres.find((m) => m.id === chosen);
  const moves = manoeuvre && MOVES.includes(manoeuvre.type);

  return (
    <Dialog open onClose={onClose} fullWidth maxWidth="sm" aria-labelledby="obstacle-title">
      <DialogTitle id="obstacle-title">
        {`Obstacle options${context?.device ? `: ${context.device}` : ''}`}
      </DialogTitle>
      <DialogContent sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
        {outcome && (
          <Alert severity={outcomeOf(outcome.result).severity}>
            {`${outcome.name}: ${outcomeOf(outcome.result).label}. ${outcome.message ?? ''}`}
            {outcome.resumed && (
              <div>{`Resume: ${outcomeOf(outcome.resumed.result).label}. ${outcome.resumed.message ?? ''}`}</div>
            )}
          </Alert>
        )}
        {problem && <Alert severity="error">{problem}</Alert>}
        {running && (
          <Typography role="status" color="warning.main">
            Manoeuvre sent, waiting for the vehicle…
          </Typography>
        )}
        {!context && !problem && <CircularProgress size={24} aria-label="Reading the sensors" />}
        {context && (
          <>
            {!context.blocked && <Alert severity="info">No obstacle block on this waypoint.</Alert>}
            <Box component="dl" sx={{ display: 'grid', gridTemplateColumns: 'auto 1fr', m: 0 }}>
              {SIDES.map((side) => (
                <Box key={side} sx={{ display: 'contents' }}>
                  <Typography component="dt" variant="body2" sx={{ pr: 2 }}>
                    {side}
                  </Typography>
                  <Typography
                    component="dd"
                    variant="body2"
                    color={context.distances[side].distanceM == null ? 'warning.main' : undefined}
                    sx={{ m: 0 }}
                  >
                    {readingText(context.distances[side])}
                  </Typography>
                </Box>
              ))}
            </Box>
            <Typography variant="body2">
              {`Attempts left: ${context.attemptsLeft}. ${context.resumable ? 'The mission can be resumed afterwards.' : 'This vehicle CANNOT resume its mission afterwards.'}`}
              {context.busy ? ' A manoeuvre is running.' : ''}
            </Typography>
            {context.manoeuvres.map((m) => (
              <Box key={m.id}>
                <Button
                  size="small"
                  variant="outlined"
                  color={m.type === 'abort' ? 'error' : 'primary'}
                  disabled={!m.valid || running || expired}
                  // Waiting moves nothing: no confirmation.
                  onClick={() => {
                    if (m.type === 'wait') execute(m, false);
                    else choose(m.id);
                  }}
                >
                  {manoeuvreText(m)}
                </Button>
                <Typography variant="caption" color="text.secondary" sx={{ display: 'block' }}>
                  {m.valid ? ['Valid', ...m.warnings].join(' · ') : `Not possible: ${m.reason}`}
                </Typography>
              </Box>
            ))}
          </>
        )}
        {manoeuvre && (
          <Alert severity="warning" variant="outlined">
            <strong>{`${manoeuvreText(manoeuvre)}: ${context.device} will ${moves ? 'move' : 'be aborted'}.`}</strong>
            {moves && context.resumable && (
              <FormControlLabel
                control={
                  <Checkbox checked={resume} onChange={(e) => setResume(e.target.checked)} />
                }
                label="Resume the mission afterwards"
              />
            )}
            <Box sx={{ display: 'flex', gap: 1, mt: 1 }}>
              <Button size="small" color="inherit" onClick={() => setChosen(null)}>
                Back
              </Button>
              <Button
                size="small"
                variant="contained"
                color={moves ? 'warning' : 'error'}
                disabled={expired}
                onClick={() => execute(manoeuvre, moves && resume)}
              >
                {moves ? 'Move now' : 'Abort now'}
              </Button>
            </Box>
          </Alert>
        )}
      </DialogContent>
      <DialogActions>
        {secondsLeft != null && (
          <Typography variant="caption" color="text.secondary" sx={{ mr: 'auto', pl: 1 }}>
            {expired ? 'Proposal expired' : `Proposal valid for ${secondsLeft} s`}
          </Typography>
        )}
        <Button disabled={running} onClick={refresh}>
          Refresh
        </Button>
        <Button color="inherit" onClick={onClose}>
          Close
        </Button>
      </DialogActions>
    </Dialog>
  );
};

export default ObstacleDialog;
