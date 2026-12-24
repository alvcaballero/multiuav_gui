import { useState } from 'react';
import { useDispatch, useSelector, useStore } from 'react-redux';
import { Button } from '@mui/material';

import SwipeConfirm from '../../common/components/SwipeConfirm';
import { isPlanBlock } from '../../common/util/commandRule';
import { commandMission } from '../../common/util/missionApi';
import { errorsActions, getCommandBlock } from '../../store';
import { useShowMissionPlan } from './useShowMissionPlan';
import ProblemsDialog from './ProblemsDialog';

// Mounted while the card is open: it commands the mission that was selected when it opened, and no other.
const CommandSwipe = ({ onClose, onRefused }) => {
  const dispatch = useDispatch();
  const store = useStore();
  const [missionId] = useState(() => store.getState().activeMissions.selectedMissionId);
  const blocked = useSelector((state) => getCommandBlock(state, missionId));
  const mission = useSelector((state) => state.activeMissions.items[missionId]);
  const { showMissionPlan, discardDialog } = useShowMissionPlan();

  const command = async () => {
    // Asked again now: what is on screen may have changed while the operator was swiping.
    const reason = getCommandBlock(store.getState(), missionId);
    onClose();
    if (reason) {
      dispatch(errorsActions.push(reason));
      return;
    }
    try {
      await commandMission(missionId);
    } catch (error) {
      if (error.problems?.length) onRefused(error.problems);
      else dispatch(errorsActions.push(error.message));
    }
  };

  return (
    <>
      <SwipeConfirm
        enable
        onClose={onClose}
        onSucces={command}
        blocked={blocked}
        blockedAction={
          mission && isPlanBlock(blocked) ? (
            <Button size="small" variant="outlined" onClick={() => showMissionPlan(mission)}>
              Show its plan
            </Button>
          ) : null
        }
      />
      {discardDialog}
    </>
  );
};

// The one confirmation that commands a mission (Menu, MainPage, MainPage3D): the rule is applied here.
const CommandConfirm = ({ open, onClose }) => {
  const [refused, setRefused] = useState([]);

  return (
    <>
      {open && <CommandSwipe onClose={onClose} onRefused={setRefused} />}
      <ProblemsDialog
        title="Mission not commanded"
        problems={refused}
        onClose={() => setRefused([])}
      />
    </>
  );
};

export default CommandConfirm;
