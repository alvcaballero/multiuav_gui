import { useState } from 'react';
import { useDispatch, useSelector, useStore } from 'react-redux';

import SwipeConfirm from '../../common/components/SwipeConfirm';
import {
  ensureStoredPlan,
  launchPlanNow,
  withPreflightOverrides,
} from '../../common/util/missionApi';
import { routesToTasks } from '../../common/util/missionConvert';
import { loadWarningsToShow } from '../../common/util/missionProblems';
import { screenPlanBlock } from '../../common/util/scheduleRules';
import { activeMissionsActions, errorsActions, missionActions } from '../../store';
import ProblemsDialog from '../mission/ProblemsDialog';
import WarningsDialog from '../mission/WarningsDialog';
import { usePreflightOverrides } from '../mission/usePreflightOverrides';

// Mounted while the card is open: it launches the plan that was on screen when it opened, and no other.
const LaunchSwipe = ({ onClose, onRefused, onWarnings, confirmReplace, confirmLowBattery }) => {
  const dispatch = useDispatch();
  const store = useStore();
  const [mission] = useState(() => store.getState().mission);
  const blocked = useSelector((state) => screenPlanBlock(state.mission, mission.route));

  // Told (and nothing sent) if the screen no longer shows what was confirmed.
  const stillOnScreen = () => {
    const reason = screenPlanBlock(store.getState().mission, mission.route);
    if (reason) dispatch(errorsActions.push(reason));
    return !reason;
  };

  const launch = async () => {
    onClose();
    if (!stillOnScreen()) return;
    try {
      const planId = await ensureStoredPlan(mission, (id) => {
        if (store.getState().mission.route === mission.route) {
          dispatch(missionActions.planSaved({ planId: id, route: mission.route }));
        }
      });
      // Storing takes a moment: asked again right before the vehicles are told to fly.
      if (!stillOnScreen()) return;
      let overrodeBattery = false;
      const res = await withPreflightOverrides(
        (options) => {
          overrodeBattery = Boolean(options.allowLowBattery);
          return launchPlanNow(planId, options);
        },
        { confirmReplace, confirmLowBattery },
      );
      if (res == null) return;
      dispatch(activeMissionsActions.selectMission(res.missionId));
      const warnings = overrodeBattery
        ? loadWarningsToShow(res.warnings, routesToTasks(mission.route))
        : (res.warnings ?? []);
      onWarnings(warnings);
    } catch (error) {
      if (error.problems?.length) onRefused(error.problems);
      else dispatch(errorsActions.push(error.message));
    }
  };

  return (
    <SwipeConfirm
      enable
      title="Launch now"
      description={`"${mission.name}" is loaded on its vehicles AND they take off now`}
      text="Slide to Launch"
      textUnlocked="Launching"
      onClose={onClose}
      onSucces={launch}
      blocked={blocked}
    />
  );
};

const LaunchConfirm = ({ open, onClose }) => {
  const [refused, setRefused] = useState([]);
  const [warnings, setWarnings] = useState([]);
  const { confirmLowBattery, confirmReplace, overrideDialogs } = usePreflightOverrides({
    replaceConfirmLabel: 'Cancel it and launch',
  });

  return (
    <>
      {open && (
        <LaunchSwipe
          onClose={onClose}
          onRefused={setRefused}
          onWarnings={setWarnings}
          confirmReplace={confirmReplace}
          confirmLowBattery={confirmLowBattery}
        />
      )}
      {overrideDialogs}
      <ProblemsDialog title="Plan not launched" problems={refused} onClose={() => setRefused([])} />
      <WarningsDialog
        title="Plan launched, with warnings"
        warnings={warnings}
        onClose={() => setWarnings([])}
      />
    </>
  );
};

export default LaunchConfirm;
