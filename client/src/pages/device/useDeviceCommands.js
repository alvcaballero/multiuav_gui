import { useCallback, useEffect, useLayoutEffect, useRef, useState } from 'react';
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
  const [queue, setQueue] = useState([]);
  // Monotonic key so two toasts enqueued in the same millisecond never share a Snackbar key.
  const toastKeyRef = useRef(0);
  // The acks still expected of the last command sent from here: { label, ids } (ids in sent order).
  const pendingRef = useRef(null);
  const acks = position?.attributes?.commandAcks;
  const acksRef = useRef(acks);
  useLayoutEffect(() => {
    acksRef.current = acks;
  });
  // Highest ack seq already seen on this device; initialised on mount so old acks are not replayed.
  const seenSeqRef = useRef(acks?.[0]?.seq ?? 0);
  // Highest ack seq already consumed by a pending command, so early acks caught on `send` resolve
  // are never processed a second time by the effect.
  const consumedSeqRef = useRef(seenSeqRef.current);

  const enqueueToast = useCallback(
    (message, severity = 'info', { isSent = false, replaceSent = false } = {}) => {
      const entry = { message, severity, isSent, key: ++toastKeyRef.current };
      setQueue((prev) => {
        // Replace a transient "<label> — sent" toast immediately when its ACK arrives, while keeping
        // multiple real verdicts queued so a batch of ACKs is shown in order instead of overwritten.
        if (replaceSent && prev.length > 0 && prev[0].isSent) {
          return [entry, ...prev.slice(1)];
        }
        return [...prev, entry];
      });
    },
    [],
  );

  const notify = useCallback(
    (message, severity = 'info') => enqueueToast(message, severity),
    [enqueueToast],
  );

  const consumeAcks = useCallback(
    (entries) => {
      let emitted = false;
      for (const entry of entries) {
        if (entry.seq <= consumedSeqRef.current) continue;
        const pending = pendingRef.current;
        const at = pending ? pending.ids.indexOf(entry.commandRaw) : -1;
        if (at < 0) continue;
        consumedSeqRef.current = entry.seq;
        // IN_PROGRESS is an interim update for the same command id: keep it pending until a final verdict.
        const remaining =
          entry.result === COMMAND_RESULT.IN_PROGRESS
            ? pending.ids.slice(at)
            : pending.ids.slice(at + 1);
        pendingRef.current = remaining.length > 0 ? { ...pending, ids: remaining } : null;
        // An acceptance that is not the last of a sequence (Gimbal: CONFIGURE, then PITCHYAW) says nothing yet.
        if (entry.result === COMMAND_RESULT.ACCEPTED && remaining.length > 0) continue;
        enqueueToast(
          `${pending.label} — ${resultLabel(entry.result) ?? 'unknown result'}`,
          ACK_SEVERITY[entry.result] ?? 'warning',
          { replaceSent: true },
        );
        emitted = true;
      }
      return emitted;
    },
    [enqueueToast],
  );

  const send = useCatch(async (type, attributes = {}, label = labelOf(type)) => {
    log('command', `→ ${type} ${JSON.stringify(attributes)}`);
    // Snapshot the latest seen seq BEFORE sending so an ACK arriving over WS while the HTTP
    // response is still in flight is still caught once `commandIds` comes back.
    const seqBeforeSend = Math.max(seenSeqRef.current, acksRef.current?.[0]?.seq ?? 0);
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
    const earlyAcks =
      ids.length > 0
        ? (acksRef.current ?? []).filter((entry) => entry.seq > seqBeforeSend).reverse()
        : [];
    const resolvedEarly = earlyAcks.length > 0 && consumeAcks(earlyAcks);
    if (!resolvedEarly) enqueueToast(`${label} — sent`, 'info', { isSent: true });
    return true;
  });

  // The server queues every ack of the device (`commandAcks`, newest first, each with a growing `seq`): an ack is an
  // event, so two identical ones in a row, or two inside one broadcast, are both seen. `seenSeqRef` is the last one handled.
  useEffect(() => {
    if (!acks?.length) return;
    const fresh = acks.filter((entry) => entry.seq > seenSeqRef.current).reverse(); // oldest first
    if (fresh.length === 0) return;
    seenSeqRef.current = acks[0].seq;
    consumeAcks(fresh);
  }, [acks, consumeAcks]);

  return {
    send,
    toast: queue[0] ?? null,
    closeToast: () => setQueue((prev) => prev.slice(1)),
    notify,
  };
};
