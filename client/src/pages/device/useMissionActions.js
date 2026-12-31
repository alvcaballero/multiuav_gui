import { useDispatch } from 'react-redux';
import { sendOrder } from '../../components/mission/supervisionRequests';
import { CommandType } from '../../common/util/commandTypes';
import { taskActions } from '../../common/util/supervisionRules';
import { MISSION_EXEC_STATE } from '../../common/util/vehicleState';

/**
 * What the device page does with the device's open mission task besides the orders of `TaskOrders` (pause, resume and
 * abort go through the server, which confirms them by telemetry): the raw Stop command and the pause on taking
 * control. `paused` is what the vehicle reports about its own mission, else what the server confirmed.
 */
export const useMissionActions = ({ missionInfo, vehicleMissionState, capabilities, send }) => {
  const dispatch = useDispatch();
  const task = missionInfo?.task;
  const paused =
    task != null &&
    (vehicleMissionState != null
      ? vehicleMissionState === MISSION_EXEC_STATE.PAUSED
      : task.controlState === 'paused');

  const stop = capabilities.has(CommandType.STOP_MISSION)
    ? () => send(CommandType.STOP_MISSION)
    : null;

  // Taking manual control pauses a running mission first. Resolves to the result, or null when nothing was ordered.
  const pauseForControl = async () => {
    const canPause = task && !paused && taskActions(task, missionInfo.mission).pause;
    if (!canPause) return null;
    const answer = await sendOrder({ scope: 'task', id: task.id, order: 'pause' }, dispatch);
    return answer?.result ?? 'unconfirmed';
  };

  return { actions: { stop }, paused, pauseForControl };
};
