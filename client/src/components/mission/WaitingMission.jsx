import { useEffect, useState } from 'react';
import { useDispatch } from 'react-redux';
import {
  Box,
  Button,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
  Typography,
} from '@mui/material';

import { expiryOf } from '../../common/util/commandRule';
import { cancelMission, extendMission } from '../../common/util/missionApi';
import { useCatch } from '../../reactHelper';
import { activeMissionsActions } from '../../store';

// Re-renders every `ms`, for what changes with the clock alone.
const useNow = (ms) => {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), ms);
    return () => clearInterval(timer);
  }, [ms]);
  return now;
};

const describe = (expiry) => {
  if (!expiry) return 'Waiting for its command';
  if (expiry.expired) return 'Expired';
  const time = new Date(expiry.at).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
  return `Waiting for its command · expires ${time} (${expiry.minutesLeft} min)`;
};

// What a mission waiting for its command offers in the tracking panel: when it expires, cancel it (frees its
// vehicles) and, in the last minutes, give it more time.
const WaitingMission = ({ mission }) => {
  const dispatch = useDispatch();
  const now = useNow(10000);
  const [confirming, setConfirming] = useState(false);
  const expiry = expiryOf(mission.expiresAt, now);

  const run = useCatch(async (action) => {
    dispatch(activeMissionsActions.upsertMission(await action(mission.id)));
  });

  return (
    <Box sx={{ px: 2, pb: 0.5, display: 'flex', alignItems: 'center', gap: 1 }}>
      <Typography
        variant="caption"
        color={expiry?.canExtend ? 'warning.main' : 'text.secondary'}
        sx={{ flex: 1 }}
      >
        {describe(expiry)}
      </Typography>
      {expiry?.canExtend && !expiry.expired && (
        <Button size="small" onClick={() => run(extendMission)}>
          Extend
        </Button>
      )}
      <Button size="small" color="error" onClick={() => setConfirming(true)}>
        Cancel
      </Button>

      <Dialog open={confirming} onClose={() => setConfirming(false)} maxWidth="xs" fullWidth>
        <DialogTitle>Cancel mission?</DialogTitle>
        <DialogContent>
          <DialogContentText>
            {mission.name} will not be commanded and its vehicles are released.
          </DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button autoFocus onClick={() => setConfirming(false)}>
            Keep it
          </Button>
          <Button
            color="error"
            variant="contained"
            onClick={() => {
              setConfirming(false);
              run(cancelMission);
            }}
          >
            Cancel mission
          </Button>
        </DialogActions>
      </Dialog>
    </Box>
  );
};

export default WaitingMission;
