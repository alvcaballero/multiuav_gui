import { useDispatch, useSelector } from 'react-redux';

import { supervisionActions } from '../../store';
import ConfirmOrderDialog from './ConfirmOrderDialog';
import DecisionPanel from './DecisionPanel';
import ObstacleDialog from './ObstacleDialog';
import ReliefDialog from './ReliefDialog';

// The failure decisions and the supervision dialogs, once for the whole app: they are asked for from popovers that close.
const SupervisionHost = () => {
  const dispatch = useDispatch();
  const dialog = useSelector((state) => state.supervision.dialog);
  const onClose = () => dispatch(supervisionActions.closeDialog());

  return (
    <>
      <DecisionPanel />
      {dialog?.type === 'confirm' && <ConfirmOrderDialog dialog={dialog} onClose={onClose} />}
      {dialog?.type === 'relief' && (
        <ReliefDialog
          key={dialog.taskId}
          taskId={dialog.taskId}
          decisionId={dialog.decisionId}
          deviceId={dialog.deviceId}
          onClose={onClose}
        />
      )}
      {dialog?.type === 'obstacle' && (
        <ObstacleDialog key={dialog.taskId} taskId={dialog.taskId} onClose={onClose} />
      )}
    </>
  );
};

export default SupervisionHost;
