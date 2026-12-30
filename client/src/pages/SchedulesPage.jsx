import { useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import { useNavigate } from 'react-router-dom';
import {
  AppBar,
  Button,
  Container,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
  IconButton,
  Toolbar,
  Typography,
} from '@mui/material';
import ArrowBackIcon from '@mui/icons-material/ArrowBack';

import {
  cancelSchedule,
  extendSchedule,
  patchSchedule,
  replanSchedule,
} from '../common/util/missionApi';
import { groupSchedules } from '../common/util/scheduleRules';
import { useNow } from '../common/util/useNow';
import ScheduleDialog from '../components/schedule/ScheduleDialog';
import { useReviewSchedule } from '../components/schedule/useReviewSchedule';
import { useShowSchedulePlan } from '../components/schedule/useShowSchedulePlan';
import { useCatch } from '../reactHelper';
import { schedulesActions } from '../store';
import ScheduleCard from './schedules/ScheduleCard';
import { usePlanVehicles } from './schedules/usePlanVehicles';

// `2027-03-28` as a LOCAL date (`new Date(string)` would read it as UTC).
const dayTitle = (day) => {
  const [year, month, date] = day.split('-').map(Number);
  return new Date(year, month - 1, date).toLocaleDateString([], {
    weekday: 'long',
    day: 'numeric',
    month: 'long',
    year: 'numeric',
  });
};

const SchedulesPage = () => {
  const navigate = useNavigate();
  const dispatch = useDispatch();
  const now = useNow();
  const items = useSelector((state) => state.schedules.items);
  const rows = Object.values(items);
  const { approvals, days } = groupSchedules(rows);
  const vehicles = usePlanVehicles([...new Set(rows.map((row) => row.planId).filter(Boolean))]);

  const [editing, setEditing] = useState(null);
  const [cancelling, setCancelling] = useState(null);
  const review = useReviewSchedule();
  const { showPlan, discardDialog } = useShowSchedulePlan();

  const upsert = (row) => dispatch(schedulesActions.upsertSchedule(row));
  const run = useCatch(async (action, row) => upsert(await action(row.id)));
  const view = async (row) => {
    if (await showPlan(row.planId)) navigate('/');
  };

  const card = (row) => (
    <ScheduleCard
      key={row.id}
      row={row}
      vehicles={vehicles[row.planId]}
      now={now}
      onView={view}
      onConfirm={() => review(row.id)}
      onEdit={setEditing}
      onReplan={() => run(replanSchedule, row)}
      onExtend={() => run(extendSchedule, row)}
      onCancel={setCancelling}
    />
  );

  return (
    <div style={{ height: '100%', display: 'flex', flexDirection: 'column' }}>
      <AppBar position="sticky" color="inherit">
        <Toolbar>
          <IconButton color="inherit" edge="start" sx={{ mr: 2 }} onClick={() => navigate('/')}>
            <ArrowBackIcon />
          </IconButton>
          <Typography variant="h6">Schedules</Typography>
        </Toolbar>
      </AppBar>
      <div style={{ overflow: 'auto' }}>
        <Container maxWidth="md" sx={{ py: 2 }}>
          {rows.length === 0 && <Typography color="text.secondary">Nothing scheduled</Typography>}
          {approvals.length > 0 && (
            <>
              <Typography variant="h6" sx={{ mb: 1 }}>
                Waiting for approval
              </Typography>
              {approvals.map(card)}
            </>
          )}
          {days.map(({ day, rows: dayRows }) => (
            <div key={day}>
              <Typography variant="h6" sx={{ mt: 2, mb: 1 }}>
                {dayTitle(day)}
              </Typography>
              {dayRows.map(card)}
            </div>
          ))}
        </Container>
      </div>

      <ScheduleDialog
        open={editing != null}
        title="Edit schedule"
        description={editing && `"${editing.name}". Changing it drops its confirmation.`}
        row={editing}
        canReplan={editing?.requestId != null}
        onSubmit={async (body) => upsert(await patchSchedule(editing.id, body))}
        onClose={() => setEditing(null)}
      />
      <Dialog open={cancelling != null} onClose={() => setCancelling(null)} maxWidth="xs" fullWidth>
        <DialogTitle>Cancel this flight?</DialogTitle>
        <DialogContent>
          <DialogContentText>{cancelling?.name} will not take off.</DialogContentText>
        </DialogContent>
        <DialogActions>
          <Button autoFocus onClick={() => setCancelling(null)}>
            Keep it
          </Button>
          <Button
            color="error"
            variant="contained"
            onClick={() => {
              setCancelling(null);
              run(cancelSchedule, cancelling);
            }}
          >
            Cancel flight
          </Button>
        </DialogActions>
      </Dialog>
      {discardDialog}
    </div>
  );
};

export default SchedulesPage;
