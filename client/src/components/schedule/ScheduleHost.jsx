import { useDispatch, useSelector } from 'react-redux';

import { schedulesActions } from '../../store';
import ScheduleConfirm from './ScheduleConfirm';
import SchedulePlanDialog from './SchedulePlanDialog';

// The schedule confirmation and the "Schedule" dialog of the plan on screen, rendered once for the whole app: they are
// asked for from popovers and pages that close (or leave) while the operator looks at the map.
const ScheduleHost = () => {
  const dispatch = useDispatch();
  const confirmId = useSelector((state) => state.schedules.confirmId);
  const planDialogOpen = useSelector((state) => state.schedules.planDialogOpen);

  return (
    <>
      <ScheduleConfirm id={confirmId} onClose={() => dispatch(schedulesActions.closeConfirm())} />
      <SchedulePlanDialog
        open={planDialogOpen}
        onClose={() => dispatch(schedulesActions.closePlanDialog())}
      />
    </>
  );
};

export default ScheduleHost;
