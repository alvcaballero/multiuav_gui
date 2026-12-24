import { useDispatch, useSelector } from 'react-redux';
import { Alert, Button, IconButton, Snackbar } from '@mui/material';
import CloseIcon from '@mui/icons-material/Close';

import { showServerPlan } from '../../common/util/missionPlanLoader';
import { missionActions } from '../../store';
import { useDiscardConfirm } from './useDiscardConfirm';

// A plan the server pushed that could not replace the editor: it waits here until the operator views or closes it.
const IncomingPlanNotice = () => {
  const dispatch = useDispatch();
  const incoming = useSelector((state) => state.mission.incomingPlan);
  const { confirmDiscard, discardDialog } = useDiscardConfirm();

  const view = async () => {
    if (await confirmDiscard()) showServerPlan(incoming, dispatch, { fly: true });
  };

  return (
    <>
      <Snackbar open={incoming != null} anchorOrigin={{ vertical: 'top', horizontal: 'center' }}>
        <Alert
          severity="info"
          variant="filled"
          action={
            <>
              <Button color="inherit" size="small" onClick={view}>
                View plan
              </Button>
              <IconButton
                aria-label="Dismiss"
                color="inherit"
                size="small"
                onClick={() => dispatch(missionActions.dismissIncomingPlan())}
              >
                <CloseIcon fontSize="small" />
              </IconButton>
            </>
          }
        >
          New plan received: {incoming?.name}
        </Alert>
      </Snackbar>
      {discardDialog}
    </>
  );
};

export default IncomingPlanNotice;
