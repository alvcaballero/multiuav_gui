import { useEffect, useRef, useState } from 'react';
import { useDispatch, useSelector, useStore } from 'react-redux';
import { Button } from '@mui/material';

import SwipeConfirm from '../../common/components/SwipeConfirm';
import { isPlanBlock } from '../../common/util/commandRule';
import { confirmSchedule } from '../../common/util/missionApi';
import { confirmBlock, confirmSnapshot, isApproval } from '../../common/util/scheduleRules';
import { useNow } from '../../common/util/useNow';
import { errorsActions, schedulesActions } from '../../store';
import ProblemsDialog from '../mission/ProblemsDialog';
import { useShowSchedulePlan } from './useShowSchedulePlan';

const describe = (row, now) => {
  if (!row) return '';
  if (isApproval(row)) return `"${row.name}": confirming it takes off NOW`;
  const at = new Date(row.scheduledAt);
  return at.getTime() <= now
    ? `"${row.name}": its hour has come, confirming it takes off NOW`
    : `"${row.name}" will take off at ${at.toLocaleString()}`;
};

// Mounted while the card is open. It shows the schedule's plan first (the operator confirms what is on screen), and
// confirms the row as it was when it opened.
const ScheduleSwipe = ({ id, onClose, onRefused }) => {
  const dispatch = useDispatch();
  const store = useStore();
  const now = useNow();
  const row = useSelector((state) => state.schedules.items[id]);
  const [expected] = useState(() => confirmSnapshot(store.getState().schedules.items[id]));
  const blocked = useSelector((state) =>
    confirmBlock({ row: state.schedules.items[id], editor: state.mission, expected, now }),
  );
  const { showPlan, discardDialog } = useShowSchedulePlan();
  const shownRef = useRef(false);

  useEffect(() => {
    if (shownRef.current) return;
    shownRef.current = true;
    if (expected.planId != null) showPlan(expected.planId);
  }, [expected, showPlan]);

  const confirm = async () => {
    const state = store.getState();
    const reason = confirmBlock({
      row: state.schedules.items[id],
      editor: state.mission,
      expected,
    });
    onClose();
    if (reason) {
      dispatch(errorsActions.push(reason));
      return;
    }
    try {
      dispatch(schedulesActions.upsertSchedule(await confirmSchedule(id, expected.planId)));
    } catch (error) {
      if (error.problems?.length) onRefused(error.problems);
      else dispatch(errorsActions.push(error.message));
    }
  };

  return (
    <>
      <SwipeConfirm
        enable
        title="Confirm takeoff"
        description={describe(row, now)}
        text="Slide to Confirm"
        textUnlocked="Confirmed"
        onClose={onClose}
        onSucces={confirm}
        blocked={blocked}
        blockedAction={
          isPlanBlock(blocked) ? (
            <Button size="small" variant="outlined" onClick={() => showPlan(row.planId)}>
              Show its plan
            </Button>
          ) : null
        }
      />
      {discardDialog}
    </>
  );
};

const ScheduleConfirm = ({ id, onClose }) => {
  const [refused, setRefused] = useState([]);

  return (
    <>
      {id != null && <ScheduleSwipe key={id} id={id} onClose={onClose} onRefused={setRefused} />}
      <ProblemsDialog title="Not confirmed" problems={refused} onClose={() => setRefused([])} />
    </>
  );
};

export default ScheduleConfirm;
