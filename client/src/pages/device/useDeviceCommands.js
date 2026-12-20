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
 * rejection) when the ACK arrives (every ack is queued by the server, so a repeated one is shown again). The server says which firmware command ids a send will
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

  // The server queues every ack of the device (`commandAcks`, newest first, each with a growing `seq`): an ack is an
  // event, so two identical ones in a row, or two inside one broadcast, are both seen. `seenSeqRef` is the last one handled.
  const acks = position?.attributes?.commandAcks;
  const seenSeqRef = useRef(0);
  useEffect(() => {
    if (!acks?.length) return;
    const fresh = acks.filter((entry) => entry.seq > seenSeqRef.current).reverse(); // oldest first
    if (fresh.length === 0) return;
    seenSeqRef.current = acks[0].seq;
    for (const entry of fresh) {
      // Only the ack of a command sent from here: one from before the send, or of anything else, is not ours.
      const pending = pendingRef.current;
      const at = pending ? pending.ids.indexOf(entry.commandRaw) : -1;
      if (at < 0) continue;
      // Seeing a later id means the earlier ones are past.
      const remaining = pending.ids.slice(at + 1);
      pendingRef.current = remaining.length > 0 ? { ...pending, ids: remaining } : null;
      // An acceptance that is not the last of a sequence (Gimbal: CONFIGURE, then PITCHYAW) says nothing yet.
      if (entry.result === COMMAND_RESULT.ACCEPTED && remaining.length > 0) continue;
      setToast({
        message: `${pending.label} — ${resultLabel(entry.result) ?? 'unknown result'}`,
        severity: ACK_SEVERITY[entry.result] ?? 'warning',
        key: Date.now(),
      });
    }
  }, [acks]);

  return { send, toast, closeToast: () => setToast(null), notify };
};
