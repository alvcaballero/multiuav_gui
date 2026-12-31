import { shallowEqual, useDispatch, useSelector } from 'react-redux';
import { Alert, Box, Button, Typography } from '@mui/material';

import {
  busyElsewhere,
  controlText,
  isAirborne,
  missionActions,
  resultStyle,
  resultText,
  taskActions,
} from '../../common/util/supervisionRules';
import { supervisionActions } from '../../store';
import { requestOrder } from './supervisionRequests';

const ORDER = { pause: 'Pause', resume: 'Resume', abort: 'Abort' };
const RANK = { success: 0, warning: 1, error: 2 };

export const deviceName = (devices, deviceId) =>
  devices[deviceId]?.name ?? (deviceId != null ? `UAV ${deviceId}` : 'no device');

/** What the last order given here got: per vehicle, and never green unless the telemetry showed it. */
const OrderOutcome = ({ orderKey }) => {
  const dispatch = useDispatch();
  const entry = useSelector((state) => state.supervision.orders[orderKey]);
  const devices = useSelector((state) => state.devices.items);
  if (!entry) return null;

  const title = ORDER[entry.order];
  if (entry.pending) {
    return (
      <Typography role="status" variant="caption" color="warning.main" sx={{ display: 'block' }}>
        {title} sent, waiting for the vehicle
        {entry.order === 'abort' ? ' (can take minutes)' : ''}…
      </Typography>
    );
  }

  const results = entry.results ?? (entry.result ? [entry.result] : []);
  const warnings = entry.warnings ?? [];
  const severity = entry.error
    ? 'error'
    : [...results.map((r) => resultStyle(r.result).severity), warnings.length ? 'warning' : null]
        .filter(Boolean)
        .reduce((worst, s) => (RANK[s] > RANK[worst] ? s : worst), 'success');

  return (
    <Alert
      severity={severity}
      onClose={() => dispatch(supervisionActions.dismissOrder(orderKey))}
      sx={{ py: 0, my: 0.5, fontSize: '0.75rem' }}
    >
      {entry.error && <div>{`${title}: ${entry.error}`}</div>}
      {!entry.error && results.length === 0 && <div>{`${title}: no vehicle to order`}</div>}
      {results.map((r) => (
        <div key={r.taskId}>{`${title} ${deviceName(devices, r.deviceId)}: ${resultText(r)}`}</div>
      ))}
      {warnings.map((w) => (
        <div key={`${w.deviceId}-${w.otherTaskId}`}>{`Warning: ${w.message}`}</div>
      ))}
    </Alert>
  );
};

const Buttons = ({ scope, id, actions, who, orderKey, resumes }) => {
  const dispatch = useDispatch();
  const entry = useSelector((state) => state.supervision.orders[orderKey]);
  const pending = entry?.pending ? entry.order : null;
  const click = (order) => () => requestOrder({ scope, id, order, resumes }, dispatch);

  if (!actions.pause && !actions.resume && !actions.abort) return null;

  return (
    <Box
      role="group"
      aria-label={`Orders for ${who}`}
      sx={{ display: 'flex', flexWrap: 'wrap', gap: 1, my: 0.5 }}
    >
      {actions.pause && (
        <Button
          size="small"
          variant="outlined"
          disabled={Boolean(pending)}
          onClick={click('pause')}
        >
          {`Pause ${who}`}
        </Button>
      )}
      {actions.resume && (
        <Button
          size="small"
          variant="outlined"
          disabled={Boolean(pending)}
          onClick={click('resume')}
        >
          {`Resume ${who}`}
        </Button>
      )}
      {actions.abort && (
        <Button
          size="small"
          variant="contained"
          color="error"
          disabled={pending === 'abort'}
          onClick={click('abort')}
        >
          {`Abort ${who}`}
        </Button>
      )}
    </Box>
  );
};

const ControlState = ({ controlState, controlMessage }) => {
  const text = [controlText(controlState), controlMessage].filter(Boolean).join(' · ');
  if (!text) return null;
  return (
    <Typography variant="caption" color="warning.main" sx={{ display: 'block' }}>
      {text}
    </Typography>
  );
};

export const TaskOrders = ({ task }) => {
  const mission = useSelector((state) => state.activeMissions.items[task.missionId]);
  const name = useSelector((state) => deviceName(state.devices.items, task.deviceId));
  const airborne = useSelector((state) =>
    isAirborne(state.session.positions[task.deviceId]?.attributes),
  );
  const busy = useSelector((state) =>
    busyElsewhere(state.activeMissions.items, task.deviceId, task.id),
  );
  const supports = useSelector((state) => state.supervision.supports[task.deviceId]);
  const actions = taskActions(task, mission, { airborne, busy });
  const key = `task:${task.id}`;

  return (
    <>
      <ControlState controlState={task.controlState} controlMessage={task.controlMessage} />
      <Buttons scope="task" id={task.id} actions={actions} who={name} orderKey={key} />
      {actions.pause && supports && !supports.resume && (
        <Typography variant="caption" color="text.secondary" sx={{ display: 'block' }}>
          {name} cannot be resumed from the GCS after a pause
        </Typography>
      )}
      <OrderOutcome orderKey={key} />
    </>
  );
};

export const MissionOrders = ({ mission }) => {
  const airborneDeviceIds = useSelector((state) => {
    const { items } = state.activeMissions;
    return Object.values(mission.tasks)
      .filter(
        (t) =>
          isAirborne(state.session.positions[t.deviceId]?.attributes) &&
          !busyElsewhere(items, t.deviceId, t.id),
      )
      .map((t) => t.deviceId);
  }, shallowEqual);
  const actions = missionActions(mission, { airborneDeviceIds });
  const key = `mission:${mission.id}`;

  return (
    <Box sx={{ px: 2 }}>
      <ControlState controlState={mission.controlState} controlMessage={mission.controlMessage} />
      <Buttons
        scope="mission"
        id={mission.id}
        actions={actions}
        who="all"
        orderKey={key}
        resumes={actions.resumes}
      />
      <OrderOutcome orderKey={key} />
    </Box>
  );
};
