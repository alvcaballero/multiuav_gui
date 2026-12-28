import { EveHttpError, EveSessionExpiredError, EveStreamVersionError } from './eveClient.js';
import {
  activityOf,
  initialTurnState,
  isReadComplete,
  NOISE_EVENTS,
  reduceEvent,
  toAuditOutcome,
  TURN_PHASE,
} from './eveEvents.js';
import { chatLogger } from '../../../common/logger.js';

// The cursor and turn state are saved on every event that changes something, and at least this
// often while only noise (text deltas) goes by, so a restart never re-reads more than this.
const SAVE_EVERY = 100;
const RECONNECT_BACKOFF_MS = [1000, 2000, 5000, 10000, 30000];
const TURN_END = new Set([TURN_PHASE.COMPLETED, TURN_PHASE.FAILED, TURN_PHASE.CANCELLED]);

/** The part of the turn state worth keeping across a restart. */
export const serializeTurn = (state) => ({
  phase: state.phase,
  lastMessage: state.lastMessage,
  replies: state.replies,
  pending: state.pending,
  tasks: state.tasks,
  calls: state.calls,
  hiddenCalls: state.hiddenCalls,
  approvalCalls: state.approvalCalls,
  modelRun: state.modelRun,
  error: state.error,
});

/** Where a read starts: line 0, nothing of it handled. */
export const START_CURSOR = Object.freeze({ line: 0, index: 0 });

/**
 * The stored cursor, or the start. Anything that is not a `{line, index}` (the event count eve 0.x
 * readers stored as `eveStreamIndex`) means nothing in a v27 stream.
 */
export const restoreCursor = (cursor) =>
  cursor && Number.isSafeInteger(cursor.line) && Number.isSafeInteger(cursor.index)
    ? { line: cursor.line, index: cursor.index }
    : { ...START_CURSOR };

/** True when the fact at `at` is before `cursor`, i.e. it was handled already. */
const isBehind = (at, cursor) => at.line < cursor.line || (at.line === cursor.line && at.index < cursor.index);

/** The text a person sent, from `delivery.consumed.parts`. */
const textOfParts = (parts) =>
  (parts ?? [])
    .filter((part) => part?.kind === 'text' && typeof part.text === 'string')
    .map((part) => part.text)
    .join('\n');

/**
 * The state to start a read from. A finished turn starts over, so the next one starts clean. A
 * turn parked on a human is running again, because the only reason to read it again is that
 * something was sent to it.
 */
const restoreTurn = (turn) => {
  if (!turn || TURN_END.has(turn.phase)) return initialTurnState();
  const restored = { ...initialTurnState(), ...turn, settled: false };
  if (restored.phase === TURN_PHASE.AWAITING_INPUT) restored.phase = TURN_PHASE.RUNNING;
  return restored;
};

const asText = (output) => (typeof output === 'string' ? output : JSON.stringify(output ?? null));

/** Worth reconnecting for: the network or a 5xx. A 4xx or an expired session will not fix itself. */
const isTransient = (error) => {
  if (error instanceof EveSessionExpiredError) return false;
  if (error instanceof EveHttpError)
    return error.status >= 500 || error.status === 429 || error.code === 'session_not_ready';
  return true;
};

const failureMessage = (error) => {
  if (error instanceof EveSessionExpiredError)
    return 'The history of this eve session is no longer available (retention expired).';
  if (error instanceof EveStreamVersionError) return error.message;
  return `Lost the connection to the eve agent: ${error.message}`;
};

/**
 * Reads an eve session's stream in the BACKGROUND, one reader per chat, and turns what happens
 * there into what the chat already knows how to show: persisted items, the busy flag and the
 * approval requests the operator answers.
 *
 * It runs in the background because a turn can wait on a human for hours: nothing may hold a
 * request open for that. The reader stops when the turn parks on a person (`awaiting_input`) or
 * the session settles; whoever sends something next calls `ensure` again, which resumes from the
 * stored cursor.
 *
 * Delivery is at-least-once. The cursor is saved AFTER an event's effects ran, so a crash in
 * between replays that one event; the audit is idempotent (unique index) and so is the usage (its
 * place in the stream is its id), the persisted items are not, and that window is a few
 * milliseconds wide.
 *
 * @param {object} deps - everything with a side effect, injected so the relay is testable offline
 * @param {object} deps.client - `eveClient`
 * @param {{load: Function, save: Function}} deps.store - per-chat agent, sessionId, cursor, turn
 * @param {{add: Function}} deps.items - persists a chat item and returns it
 * @param {object} deps.emit - the outbound side: assistantMessage, assistantError, busy, activity,
 *   approvalRequested, approvalResolved
 * @param {{recordSafe: Function}} deps.audit
 * @param {(entry: object) => Promise<*>} [deps.recordUsage] - stores the tokens of one model run; must not throw
 * @param {(ms: number) => Promise<void>} [deps.sleep]
 */
export class EveRelay {
  constructor({
    client,
    store,
    items,
    emit,
    audit,
    recordUsage = async () => {},
    onChildSession = async () => {},
    sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms)),
  }) {
    this.client = client;
    this.store = store;
    this.items = items;
    this.emit = emit;
    this.audit = audit;
    this.recordUsage = recordUsage;
    this.onChildSession = onChildSession;
    this.sleep = sleep;
    /** @type {Map<string, {controller: AbortController, again: boolean, promise: Promise<void>}>} */
    this.running = new Map();
  }

  isRunning(chatId) {
    return this.running.has(chatId);
  }

  /**
   * Makes sure a reader is running for the chat. Safe to call whenever something was sent to the
   * session: if one is already reading it will pick the new events up, and if it is about to stop
   * it reads once more.
   * @returns {Promise<void>} settles when the reader stops (tests await it; callers need not)
   */
  ensure(chatId) {
    const existing = this.running.get(chatId);
    if (existing) {
      existing.again = true;
      return existing.promise;
    }
    const entry = { controller: new AbortController(), again: false, promise: null };
    this.running.set(chatId, entry);
    entry.promise = this._loop(chatId, entry);
    return entry.promise;
  }

  stop(chatId) {
    this.running.get(chatId)?.controller.abort();
  }

  stopAll() {
    for (const chatId of this.running.keys()) this.stop(chatId);
  }

  async _loop(chatId, entry) {
    try {
      do {
        entry.again = false;
        await this._read(chatId, entry);
      } while (entry.again && !entry.controller.signal.aborted);
    } catch (error) {
      chatLogger.error(`EveRelay: reader for chat ${chatId} crashed:`, error);
    } finally {
      // Same tick as the `again` check above, no await in between: a `ensure` can never land in a
      // gap where the entry is still registered but nobody is going to read.
      this.running.delete(chatId);
    }
  }

  async _read(chatId, entry) {
    const { signal } = entry.controller;
    const {
      agent,
      agentName = agent,
      sessionId,
      cursor: storedCursor,
      turn,
      parentChatId,
    } = await this.store.load(chatId);
    if (!sessionId) throw new Error(`chat ${chatId} has no eve session to read`);

    let state = restoreTurn(turn);
    let cursor = restoreCursor(storedCursor);
    let sinceSave = 0;
    let attempt = 0;
    let published = null;

    // A child's approvals are relayed to its parent (eve's `interaction.opened` with `origin`), and
    // the parent's card is the one the operator answers: parking here would leave the child's
    // reader stopped with nobody to wake it, so a child reads on until its turn ends.
    const isDone = (current) => (parentChatId ? current.settled : isReadComplete(current));

    const save = async () => {
      await this.store.save(chatId, { cursor, turn: serializeTurn(state) });
      sinceSave = 0;
    };

    // Busy and the activity label follow the state. Nothing is published while the turn has not
    // started: the caller already said "busy" when it sent the message, and flipping it off and on
    // again on the events that precede the turn would flicker the input.
    const publish = () => {
      if (state.phase === TURN_PHASE.IDLE) return;
      const busy = state.phase === TURN_PHASE.RUNNING;
      const activity = activityOf(state);
      const key = `${busy}|${activity.phase}|${activity.label}`;
      if (key === published) return;
      published = key;
      this.emit.busy(chatId, busy);
      this.emit.activity(chatId, activity);
    };

    try {
      while (!isDone(state) && !signal.aborted) {
        let progressed = false;
        let failure = null;

        try {
          const stream = this.client.streamEvents(agent, sessionId, { startIndex: cursor.line, signal });
          for await (const { event, at, next } of stream) {
            // The read starts at the cursor's LINE: the facts of that line before its index were
            // handled by an earlier read (it stopped mid-commit).
            if (at && isBehind(at, cursor)) continue;
            progressed = true;
            cursor = next;
            sinceSave++;

            if (!event || NOISE_EVENTS.has(event.type)) {
              if (sinceSave >= SAVE_EVERY) await save();
              continue;
            }

            // Only a child's brief comes from eve; what the GCS sent is stored already. Stored once
            // (idempotent), so the parent's later messages to the child do not overwrite it.
            if (parentChatId && event.type === 'delivery.consumed') {
              const text = textOfParts(event.data?.parts);
              if (text) await this.items.initialUserMessage?.(chatId, text);
            }
            const result = reduceEvent(state, event);
            state = result.state;
            for (const effect of result.effects) {
              await this._apply(chatId, effect, { parentChatId, agentName, sessionId });
            }
            publish();

            const changed = result.effects.length > 0 || event.type === 'content.completed';
            if (changed || sinceSave >= SAVE_EVERY || isDone(state)) await save();
            if (isDone(state)) break;
          }
        } catch (error) {
          if (signal.aborted) break;
          failure = error;
        }

        if (signal.aborted || isDone(state)) break;

        // The stream ended or broke before the turn did (eve restarted, the network dropped).
        if (failure && !isTransient(failure)) {
          state = await this._fail(chatId, state, failure, cursor);
          break;
        }
        attempt = progressed ? 1 : attempt + 1;
        if (attempt > RECONNECT_BACKOFF_MS.length) {
          state = await this._fail(chatId, state, failure ?? new Error('the stream keeps closing'), cursor);
          break;
        }
        chatLogger.warn(`EveRelay: stream of chat ${chatId} closed mid-turn, reconnecting (attempt ${attempt})`);
        await this.sleep(RECONNECT_BACKOFF_MS[attempt - 1]);
      }
    } finally {
      if (sinceSave > 0 && state.phase !== TURN_PHASE.IDLE) {
        await save().catch((error) =>
          chatLogger.error(`EveRelay: could not save the cursor of chat ${chatId}:`, error)
        );
      }
      // A parked turn is not busy (the operator can still talk, and answer), a stopped reader is not either.
      if (state.phase !== TURN_PHASE.IDLE) {
        this.emit.busy(chatId, false);
        this.emit.activity(chatId, activityOf(state));
      }
    }
  }

  /** The reader cannot continue: close the turn the way a failed one closes, and say why. */
  async _fail(chatId, state, error, cursor) {
    chatLogger.error(`EveRelay: giving up on chat ${chatId}: ${error.message}`);
    const { state: failed, effects } = reduceEvent(state, {
      type: 'turn.settled',
      data: { outcome: 'failed', error: { message: failureMessage(error) } },
    });
    for (const effect of effects) await this._apply(chatId, effect);
    await this.store.save(chatId, { cursor, turn: serializeTurn(failed) });
    return failed;
  }

  async _apply(chatId, effect, { parentChatId = null, agentName = null, sessionId = null } = {}) {
    switch (effect.kind) {
      case 'usage':
        await this.recordUsage({
          chatId,
          turnId: effect.turnId,
          usage: effect.usage,
          // eve gives a model run no global id: its place in the stream is one, and a replay repeats it.
          responseId: `${sessionId}:${effect.position}`,
          provider: 'eve',
          model: effect.model,
          agent: agentName,
          latencyMs: effect.latencyMs,
          once: true,
        });
        break;

      case 'child_session':
        await this.onChildSession(chatId, effect);
        break;

      case 'tool_call': {
        const item = await this.items.add(chatId, {
          type: 'function_call',
          name: effect.name,
          arguments: JSON.stringify(effect.input ?? {}),
          call_id: effect.callId,
        });
        this.emit.assistantMessage(item);
        break;
      }

      case 'tool_result': {
        const item = await this.items.add(chatId, {
          type: 'function_call_output',
          name: effect.name,
          call_id: effect.callId,
          output: asText(effect.output),
          ...(effect.isError ? { status: 'error' } : {}),
        });
        this.emit.assistantMessage(item);

        // A gated call: record what became of it. `rejected` means it never ran.
        if (effect.requestId) {
          await this.audit.recordSafe({
            engine: 'eve',
            chatId,
            requestId: effect.requestId,
            callId: effect.callId,
            toolName: effect.name,
            kind: 'executed',
            source: 'eve',
            text: effect.status,
          });
        }
        break;
      }

      case 'input_requested': {
        // The parent relays a child's request and owns its card and its audit (see `isDone`).
        if (parentChatId) break;
        for (const request of effect.requests) {
          if (request.kind !== 'tool-approval') continue;
          await this.audit.recordSafe({
            engine: 'eve',
            chatId,
            requestId: request.requestId,
            callId: request.action?.callId ?? null,
            toolName: request.toolName,
            kind: 'requested',
            source: 'eve',
            input: request.action?.input ?? null,
            eveEventId: effect.eveEventId,
          });
        }
        this.emit.approvalRequested(
          chatId,
          effect.requests.map((request) => ({ ...request, chatId }))
        );
        break;
      }

      case 'input_resolved': {
        if (parentChatId) break;
        // A derived resolution already speaks the audit's language; one from eve is translated.
        const outcomeOf = (resolution) =>
          effect.derived ? resolution.outcome : toAuditOutcome(resolution.outcome, resolution.response);
        for (const resolution of effect.resolutions) {
          const outcome = outcomeOf(resolution);
          if (resolution.request?.kind !== 'tool-approval' || !outcome) continue;
          await this.audit.recordSafe({
            engine: 'eve',
            chatId,
            requestId: resolution.requestId,
            callId: resolution.request.action?.callId ?? null,
            toolName: resolution.request.toolName,
            kind: 'decided',
            // `derived` = the turn ended with the request still open: nobody decided, the GCS closed it.
            source: effect.derived ? 'system' : 'eve',
            outcome,
            text: resolution.response?.text ?? null,
            eveEventId: effect.eveEventId ?? null,
          });
        }
        this.emit.approvalResolved(
          chatId,
          effect.resolutions.map((resolution) => ({
            requestId: resolution.requestId,
            outcome: outcomeOf(resolution) ?? resolution.outcome,
            responderPrincipalId: null,
          }))
        );
        break;
      }

      case 'turn_end': {
        if (effect.phase === TURN_PHASE.COMPLETED && effect.finalText) {
          const item = await this.items.add(chatId, { role: 'assistant', type: 'text', content: effect.finalText });
          this.emit.assistantMessage(item);
        } else if (effect.phase === TURN_PHASE.FAILED) {
          this.emit.assistantError(chatId, effect.error ?? 'The eve agent failed this turn');
        }
        break;
      }

      // 'phase' and 'task' only move the activity label, which `publish` derives from the state.
      default:
        break;
    }
  }
}
