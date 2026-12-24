import { useState } from 'react';
import { useDispatch, useStore } from 'react-redux';
import { enqueueSnackbar } from 'notistack';

import { ensureStoredPlan, schedulePlan } from '../../common/util/missionApi';
import { screenPlanBlock } from '../../common/util/scheduleRules';
import { missionActions, schedulesActions } from '../../store';
import ScheduleDialog from './ScheduleDialog';

// Schedules the plan that was on screen when the dialog opened, storing it first if it is new or edited.
const PlanForm = ({ onClose }) => {
  const dispatch = useDispatch();
  const store = useStore();
  const [mission] = useState(() => store.getState().mission);

  const assertOnScreen = () => {
    const reason = screenPlanBlock(store.getState().mission, mission.route);
    if (reason) throw new Error(reason);
  };

  const submit = async (body) => {
    assertOnScreen();
    const planId = await ensureStoredPlan(mission, (id) => {
      if (store.getState().mission.route === mission.route) {
        dispatch(missionActions.planSaved({ planId: id, route: mission.route }));
      }
    });
    assertOnScreen();
    const { schedule } = await schedulePlan(planId, body);
    if (schedule) dispatch(schedulesActions.upsertSchedule(schedule));
    enqueueSnackbar('Scheduled: see it in the Agenda', { variant: 'success' });
  };

  return (
    <ScheduleDialog
      open
      title="Schedule takeoff"
      description={`Plan "${mission.name}"`}
      onSubmit={submit}
      onClose={onClose}
    />
  );
};

const SchedulePlanDialog = ({ open, onClose }) => (open ? <PlanForm onClose={onClose} /> : null);

export default SchedulePlanDialog;
