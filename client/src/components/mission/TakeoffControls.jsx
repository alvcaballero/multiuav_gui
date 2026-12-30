import { useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import { Box, Button, Typography } from '@mui/material';

import { takeoffAction } from '../../common/util/missionApi';
import { useSecondsLeft } from '../../common/util/useSecondsLeft';
import { errorsActions } from '../../store';

/**
 * What the operator sees and can do with a task held before takeoff (battery wait): the same block in the floating
 * panel, the task row and the drone card. The server owns the state and the countdown.
 */
const TakeoffControls = ({ task }) => {
  const dispatch = useDispatch();
  const battery = useSelector(
    (state) => state.session.positions[task.deviceId]?.attributes?.batteryLevel,
  );
  const [confirmingCancel, setConfirmingCancel] = useState(false);
  const [sending, setSending] = useState(false);
  const countingDown = task.waitState === 'countdown';
  const secondsLeft = useSecondsLeft(countingDown ? task.takeoffAt : null);
  const canContinue = countingDown || task.waitState === 'ready';

  const act = async (action) => {
    setSending(true);
    try {
      await takeoffAction(task.id, action);
    } catch (error) {
      dispatch(errorsActions.push(error.message));
    } finally {
      setSending(false);
      setConfirmingCancel(false);
    }
  };

  let headline = task.errorMessage;
  if (countingDown) headline = `Takeoff in ${secondsLeft} s`;
  else if (task.waitState === 'ready') headline = task.errorMessage || 'Ready for takeoff';

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', gap: 0.5 }}>
      <Typography variant={countingDown ? 'h6' : 'body2'} color="warning.main">
        {headline}
      </Typography>
      <Typography variant="caption" color="text.secondary">
        {`Battery ${battery != null ? `${Math.round(battery)} %` : 'unknown'} / needs ${task.minBattery} %`}
      </Typography>
      <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 1, alignItems: 'center' }}>
        {confirmingCancel ? (
          <>
            <Typography variant="caption">Cancel this task and the ones after it?</Typography>
            <Button
              size="small"
              variant="contained"
              color="error"
              disabled={sending}
              onClick={() => act('cancel')}
            >
              Yes, cancel
            </Button>
            <Button size="small" color="inherit" onClick={() => setConfirmingCancel(false)}>
              Keep
            </Button>
          </>
        ) : (
          <>
            {canContinue && (
              <Button
                size="small"
                variant="contained"
                disabled={sending}
                onClick={() => act('takeoff')}
              >
                Continue
              </Button>
            )}
            {countingDown && (
              <Button
                size="small"
                variant="outlined"
                disabled={sending}
                onClick={() => act('pause-countdown')}
              >
                Pause countdown
              </Button>
            )}
            <Button size="small" color="error" onClick={() => setConfirmingCancel(true)}>
              Cancel task
            </Button>
          </>
        )}
      </Box>
    </Box>
  );
};

export default TakeoffControls;
