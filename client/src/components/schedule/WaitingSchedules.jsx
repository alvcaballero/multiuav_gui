import { useSelector } from 'react-redux';
import { Box, Button, Divider, Typography } from '@mui/material';

import { isApproval, isWaitingForPerson } from '../../common/util/scheduleRules';
import { useReviewSchedule } from './useReviewSchedule';

// What waits for a person, on top of the active missions: its review shows the plan and asks to confirm it.
const WaitingSchedules = ({ onReview }) => {
  const items = useSelector((state) => state.schedules.items);
  const review = useReviewSchedule();
  const waiting = Object.values(items).filter(isWaitingForPerson);

  if (waiting.length === 0) return null;

  return (
    <>
      {waiting.map((row) => (
        <Box key={row.id} sx={{ px: 2, py: 0.75, display: 'flex', alignItems: 'center', gap: 1 }}>
          <Box sx={{ flex: 1, minWidth: 0 }}>
            <Typography variant="body2" noWrap>
              {row.name}
            </Typography>
            <Typography variant="caption" color="warning.main" sx={{ display: 'block' }}>
              {isApproval(row)
                ? 'Waiting for your approval'
                : `Takeoff ${new Date(row.scheduledAt).toLocaleString()}`}
              {row.reason && `: ${row.reason}`}
            </Typography>
          </Box>
          <Button
            size="small"
            variant="outlined"
            onClick={() => {
              review(row.id);
              onReview();
            }}
          >
            Review
          </Button>
        </Box>
      ))}
      <Divider />
    </>
  );
};

export default WaitingSchedules;
