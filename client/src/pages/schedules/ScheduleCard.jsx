import { Box, Button, Chip, Paper, Typography } from '@mui/material';

import { expiryOf } from '../../common/util/commandRule';
import {
  isApproval,
  isWaitingForPerson,
  scheduleActions,
  scheduleStatusText,
} from '../../common/util/scheduleRules';

const hour = (value) =>
  new Date(value).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });

const statusColor = (status) => {
  if (status === 'awaiting_confirmation') return 'warning';
  if (status === 'confirmed' || status === 'launched') return 'success';
  if (status === 'missed' || status === 'error') return 'error';
  return 'default';
};

const headline = (row) => (isApproval(row) ? row.name : `${hour(row.scheduledAt)} · ${row.name}`);

// One row of the schedule list: what it is, why it waits, and what may be done with it.
const ScheduleCard = ({
  row,
  vehicles,
  now,
  onView,
  onConfirm,
  onEdit,
  onReplan,
  onExtend,
  onCancel,
}) => {
  const actions = scheduleActions(row, now);
  const expiry = isApproval(row) && isWaitingForPerson(row) ? expiryOf(row.expiresAt, now) : null;
  const problems = Array.isArray(row.problems) ? row.problems : [];
  const flying = row.planId == null ? 'Being planned' : (vehicles?.join(', ') ?? '…');

  return (
    <Paper variant="outlined" sx={{ p: 1.5, mb: 1 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
        <Typography variant="subtitle2" sx={{ flex: 1 }}>
          {headline(row)}
        </Typography>
        <Chip size="small" color={statusColor(row.status)} label={scheduleStatusText(row.status)} />
      </Box>
      <Typography variant="caption" color="text.secondary" sx={{ display: 'block' }}>
        {flying}
        {!isApproval(row) && ` · tolerance ${Math.round(row.toleranceS / 60)} min`}
        {row.autoLaunch && ' · takes off on its own'}
        {row.replan && ' · planned again before flying'}
        {expiry &&
          (expiry.expired
            ? ' · expired'
            : ` · expires ${hour(expiry.at)} (${expiry.minutesLeft} min)`)}
      </Typography>
      {row.reason && (
        <Typography variant="body2" color="warning.main">
          {row.reason}
        </Typography>
      )}
      {row.errorMessage && (
        <Typography variant="body2" color="error">
          {row.errorMessage}
        </Typography>
      )}
      {problems.map((problem, i) => (
        <Typography
          key={`${problem.code}-${problem.device}-${i}`}
          variant="caption"
          color={problem.level === 'error' ? 'error' : 'text.secondary'}
          sx={{ display: 'block' }}
        >
          {problem.message}
        </Typography>
      ))}
      <Box sx={{ display: 'flex', gap: 1, justifyContent: 'flex-end', mt: 0.5, flexWrap: 'wrap' }}>
        {row.planId != null && (
          <Button size="small" onClick={() => onView(row)}>
            View plan
          </Button>
        )}
        {actions.edit && (
          <Button size="small" onClick={() => onEdit(row)}>
            Edit
          </Button>
        )}
        {actions.replan && (
          <Button size="small" onClick={() => onReplan(row)}>
            Replan
          </Button>
        )}
        {actions.extend && (
          <Button size="small" onClick={() => onExtend(row)}>
            Extend
          </Button>
        )}
        {actions.cancel && (
          <Button size="small" color="error" onClick={() => onCancel(row)}>
            Cancel
          </Button>
        )}
        {actions.confirm && (
          <Button size="small" variant="contained" onClick={() => onConfirm(row)}>
            Confirm
          </Button>
        )}
      </Box>
    </Paper>
  );
};

export default ScheduleCard;
