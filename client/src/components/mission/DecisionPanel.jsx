import { useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import { Box, Button, Paper, Typography } from '@mui/material';

import { answerDecision } from '../../common/util/missionApi';
import { pendingDecisions } from '../../common/util/supervisionRules';
import { useSecondsLeft } from '../../common/util/useSecondsLeft';
import { errorsActions, supervisionActions } from '../../store';
import { deviceName } from './OrderControls';

const DecisionCard = ({ decision }) => {
  const dispatch = useDispatch();
  const mission = useSelector((state) => state.activeMissions.items[decision.missionId]);
  const name = useSelector((state) => deviceName(state.devices.items, decision.deviceId));
  const secondsLeft = useSecondsLeft(decision.expiresAt);
  const [sending, setSending] = useState(false);
  const taskKey = mission?.tasks[decision.taskId]?.taskKey ?? decision.taskId;
  // `on_failure: reassign`: the server already prepared a relief.
  const prepared = decision.policy === 'reassign';

  const carryOn = async () => {
    setSending(true);
    try {
      const answer = await answerDecision(decision.id, 'continue');
      dispatch(supervisionActions.upsertDecision({ row: answer.decision, now: Date.now() }));
    } catch (error) {
      dispatch(errorsActions.push(error.message));
    }
    setSending(false);
  };

  const abortAll = () =>
    dispatch(
      supervisionActions.openDialog({
        type: 'confirm',
        scope: 'mission',
        id: decision.missionId,
        order: 'abort',
        decisionId: decision.id,
      }),
    );

  const relieve = () =>
    dispatch(
      supervisionActions.openDialog({
        type: 'relief',
        taskId: decision.taskId,
        // A prepared one is only looked at again: the question stays until it is launched or dismissed.
        ...(prepared
          ? { deviceId: decision.proposal?.deviceId ?? undefined }
          : { decisionId: decision.id }),
      }),
    );

  return (
    <Paper elevation={8} sx={{ p: 1.5, borderLeft: 4, borderColor: 'error.main' }}>
      <Typography variant="subtitle2">
        {`${name} · task ${taskKey} FAILED · ${mission?.name ?? `mission ${decision.missionId}`}`}
      </Typography>
      <Typography variant="body2">{decision.reason ?? 'No reason given'}</Typography>
      <Typography variant="caption" color="warning.main" sx={{ display: 'block', mb: 0.5 }}>
        {secondsLeft == null
          ? 'A relief is prepared and waits for you.'
          : secondsLeft > 0
            ? `"Continue" applies in ${secondsLeft} s`
            : 'Time is up: applying "Continue"…'}
      </Typography>
      <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 1 }}>
        <Button size="small" variant="outlined" disabled={sending} onClick={carryOn}>
          Continue
        </Button>
        <Button size="small" variant="contained" color="error" onClick={abortAll}>
          Abort all
        </Button>
        <Button size="small" variant="outlined" onClick={relieve}>
          {prepared ? 'Review relief' : 'Send a relief'}
        </Button>
      </Box>
    </Paper>
  );
};

/**
 * Floating over every page, never modal, and under the popovers and dialogs: it covers no abort button they show. It
 * can be folded away without answering.
 */
const DecisionPanel = () => {
  const decisions = useSelector((state) => state.supervision.decisions);
  const [folded, setFolded] = useState(false);
  const pending = pendingDecisions(decisions);

  if (pending.length === 0) return null;

  return (
    <Box
      role="region"
      aria-label="Failed tasks waiting for a decision"
      sx={(theme) => ({
        position: 'fixed',
        bottom: theme.spacing(2),
        left: '50%',
        transform: 'translateX(-50%)',
        zIndex: theme.zIndex.appBar,
        width: `min(420px, calc(100vw - ${theme.spacing(2)}))`,
        maxHeight: '45vh',
        overflowY: 'auto',
        display: 'flex',
        flexDirection: 'column',
        gap: 1,
      })}
    >
      <Button
        size="small"
        variant="contained"
        color="warning"
        aria-expanded={!folded}
        onClick={() => setFolded(!folded)}
        sx={{ alignSelf: 'center' }}
      >
        {`${pending.length} failed task${pending.length > 1 ? 's' : ''} · ${folded ? 'show' : 'hide'}`}
      </Button>
      {!folded && pending.map((decision) => <DecisionCard key={decision.id} decision={decision} />)}
    </Box>
  );
};

export default DecisionPanel;
