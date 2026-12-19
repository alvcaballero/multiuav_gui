import { useEffect, useRef, useState } from 'react';
import { useCatch } from '../../reactHelper';
import { COMMAND_RESULT, resultLabel } from '../../common/util/vehicleState';

// An ack that is not a verdict yet (IN_PROGRESS) is information, not a warning; every other
// result that is not an acceptance is one.
const ACK_SEVERITY = {
  [COMMAND_RESULT.ACCEPTED]: 'success',
  [COMMAND_RESULT.IN_PROGRESS]: 'info',
};

/**
 * Sends commands to one device: logs them in the raw stream, shows "<label> — sent" and, for
 * the devices whose firmware acknowledges commands (PX4, MAVLink), "<label> — accepted" (or the
 * rejection) when the ACK arrives. The server says which firmware command ids a send will
 * acknowledge (`commandIds`, in the order sent) and only an ACK of one of them is attributed to
 * the command: any other ack (a mission's, the pilot's, another operator's) is not ours.
 * `send` resolves true when the server accepted the command, false otherwise.
 * `labelOf(type)` names a command in the toasts (useDeviceCapabilities' `label`).
 */
export const useDeviceCommands = (deviceId, position, log, labelOf) => {
  const [toast, setToast] = useState(null);
  // The acks still expected of the last command sent from here: { label, ids } (ids in sent order).
  const pendingRef = useRef(null);

  const notify = (message, severity = 'info') => setToast({ message, severity, key: Date.now() });

  const send = useCatch(async (type, attributes = {}, label = labelOf(type)) => {
    log('command', `→ ${type} ${JSON.stringify(attributes)}`);
    const response = await fetch('/api/commands/send', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ deviceId: parseInt(deviceId, 10), type, attributes }),
    });
    if (!response.ok) {
      throw Error(await response.text());
    }
    const result = await response.json();
    if (result?.state === 'error' || result?.state === 'warning') {
      notify(`${label} — ${result.msg}`, 'error');
      return false;
    }
    const ids = result?.commandIds ?? [];
    pendingRef.current = ids.length > 0 ? { label, ids } : null;
    notify(`${label} — sent`);
    return true;
  });

  const ack = position?.attributes?.commandAck;
  const ackRaw = position?.attributes?.commandAckRaw;
  const ackResult = position?.attributes?.resultCmdAck;
  useEffect(() => {
    // Only the ack of a command sent from here: the cached one from before, or the ack of anything else, is not ours.
    const pending = pendingRef.current;
    const at = pending ? pending.ids.indexOf(ackRaw) : -1;
    if (!ack || at < 0) return;
    // The position keeps only the LAST ack and arrives in batches: seeing a later id means the earlier ones are past.
    const remaining = pending.ids.slice(at + 1);
    pendingRef.current = remaining.length > 0 ? { ...pending, ids: remaining } : null;
    // An acceptance that is not the last of a sequence (Gimbal: CONFIGURE, then PITCHYAW) says nothing yet.
    if (ackResult === COMMAND_RESULT.ACCEPTED && remaining.length > 0) return;
    setToast({
      message: `${pending.label} — ${resultLabel(ackResult) ?? 'unknown result'}`,
      severity: ACK_SEVERITY[ackResult] ?? 'warning',
      key: Date.now(),
    });
  }, [ack, ackRaw, ackResult]);

  return { send, toast, closeToast: () => setToast(null), notify };
};
