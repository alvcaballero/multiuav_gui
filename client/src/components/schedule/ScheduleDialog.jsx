import { useState } from 'react';
import {
  Alert,
  Button,
  Checkbox,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
  FormControlLabel,
  Stack,
  TextField,
} from '@mui/material';

import {
  DEFAULT_TOLERANCE_MIN,
  localFields,
  scheduleBody,
  utcOffset,
  zonedDateTime,
} from '../../common/util/scheduleRules';

const initialFields = (row) => ({
  ...(row?.scheduledAt ? localFields(row.scheduledAt) : { date: '', time: '' }),
  toleranceMin: row?.toleranceS != null ? row.toleranceS / 60 : DEFAULT_TOLERANCE_MIN,
  autoLaunch: Boolean(row?.autoLaunch),
  replan: Boolean(row?.replan),
});

// Mounted while the dialog is open: its fields start from `row` each time.
const ScheduleForm = ({ title, description, row, canReplan, onSubmit, onClose }) => {
  const [fields, setFields] = useState(() => initialFields(row));
  const [error, setError] = useState('');
  const [sending, setSending] = useState(false);
  const set = (key) => (event) => {
    setError('');
    setFields({
      ...fields,
      [key]: event.target.type === 'checkbox' ? event.target.checked : event.target.value,
    });
  };

  const when = zonedDateTime(fields.date, fields.time);
  const zone = Intl.DateTimeFormat().resolvedOptions().timeZone;

  const submit = async () => {
    const { date, time, toleranceMin, autoLaunch, replan } = fields;
    const result = scheduleBody({
      date,
      time,
      toleranceMin,
      autoLaunch,
      ...(canReplan && { replan }),
    });
    if (result.error) {
      setError(result.error);
      return;
    }
    setSending(true);
    try {
      await onSubmit(result.body);
      onClose();
    } catch (refusal) {
      setError(refusal.message);
      setSending(false);
    }
  };

  return (
    <Dialog open onClose={onClose} maxWidth="xs" fullWidth>
      <DialogTitle>{title}</DialogTitle>
      <DialogContent>
        <Stack spacing={1.5}>
          {description && <DialogContentText>{description}</DialogContentText>}
          <Stack direction="row" spacing={1} sx={{ pt: 1 }}>
            <TextField
              label="Date"
              type="date"
              size="small"
              fullWidth
              value={fields.date}
              onChange={set('date')}
              slotProps={{ inputLabel: { shrink: true } }}
            />
            <TextField
              label="Time"
              type="time"
              size="small"
              fullWidth
              value={fields.time}
              onChange={set('time')}
              slotProps={{ inputLabel: { shrink: true } }}
            />
          </Stack>
          <DialogContentText variant="caption">
            Local time, {zone}
            {!when.error && ` (UTC${utcOffset(when.at)})`}
            {!when.error && when.repeated && '. That hour happens twice: the first one is used'}
          </DialogContentText>
          <TextField
            label="Tolerance (minutes)"
            type="number"
            size="small"
            value={fields.toleranceMin}
            onChange={set('toleranceMin')}
            helperText="How late it may still take off before it counts as missed"
          />
          <FormControlLabel
            control={<Checkbox checked={fields.autoLaunch} onChange={set('autoLaunch')} />}
            label="Take off on its own (nobody confirms it)"
          />
          {canReplan && (
            <FormControlLabel
              control={<Checkbox checked={fields.replan} onChange={set('replan')} />}
              label="Plan again before flying"
            />
          )}
          {error && <Alert severity="error">{error}</Alert>}
        </Stack>
      </DialogContent>
      <DialogActions>
        <Button onClick={onClose}>Cancel</Button>
        <Button variant="contained" disabled={sending} onClick={submit}>
          Schedule
        </Button>
      </DialogActions>
    </Dialog>
  );
};

/**
 * When to take off. `onSubmit` gets the body of the call (ISO date with its zone) and throws what the server refuses,
 * which is shown here. A past or impossible date never reaches it.
 */
const ScheduleDialog = ({ open, ...props }) => (open ? <ScheduleForm {...props} /> : null);

export default ScheduleDialog;
