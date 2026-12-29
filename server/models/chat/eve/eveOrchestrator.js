import { eveClient, explainEveError } from './eveClient.js';
import { EveRelay } from './eveRelay.js';
import { ChatHistoryManager } from '../chatHistoryManager.js';
import { InputAudit } from '../inputAudit.js';
import {
  emitAssistantError,
  emitAssistantMessage,
  emitChatActivity,
  emitChatBusy,
  emitToolApprovalFailed,
  emitToolApprovalRequested,
  emitToolApprovalResolved,
} from '../chatEvents.js';
import { EveDefaultAgent } from '../../../config/config.js';
import { chatLogger } from '../../../common/logger.js';
import { APPROVE_OPTION_ID, activityOf, statusOfPhase, TURN_PHASE } from './eveEvents.js';
import { createHash } from 'node:crypto';

/**
 * Where the relay keeps what it must not lose across a restart, in the chat's metadata:
 * `sessionId` (eve's id, the same slot the legacy provider session uses: a chat runs one engine),
 * `eveAgent` (which eve agent), `eveCursor` (`{line, index}`: the next fact of the stream to handle)
 * and `eveTurn` (the state of the open turn, including the approvals still waiting for an answer).
 * A chat from eve 0.x keeps an `eveStreamIndex` (an event count) that nothing reads any more.
 */
const store = {
  async load(chatId) {
    const metadata = await ChatHistoryManager.getChatMetadata(chatId);
    return {
      agent: metadata.eveAgent ?? EveDefaultAgent,
      // A child runs on its parent's endpoint (`eveAgent`) but is another agent
      agentName: metadata.eveAgentName ?? metadata.eveAgent ?? EveDefaultAgent,
      sessionId: metadata.sessionId ?? null,
      cursor: metadata.eveCursor ?? null,
      turn: metadata.eveTurn ?? null,
      parentChatId: metadata.parentChatId ?? null,
    };
  },
  async save(chatId, { cursor, turn }) {
    await ChatHistoryManager.updateChat(chatId, { metadata: { eveCursor: cursor, eveTurn: turn } });
  },
};

export const eveRelay = new EveRelay({
  client: eveClient,
  store,
  items: {
    add: (chatId, message) => ChatHistoryManager.addMessage(chatId, 'assistant', message),
    initialUserMessage: (chatId, text) => ChatHistoryManager.saveEveChildBrief(chatId, text),
  },
  onChildSession: (chatId, child) => EveOrchestrator.attachChildSession(chatId, child),
  emit: {
    assistantMessage: emitAssistantMessage,
    assistantError: emitAssistantError,
    busy: emitChatBusy,
    activity: emitChatActivity,
    approvalRequested: emitToolApprovalRequested,
    approvalResolved: emitToolApprovalResolved,
  },
  audit: InputAudit,
  recordUsage: (entry) => ChatHistoryManager.recordUsage(entry),
});

/**
 * What the orchestrator talks to. An object, not imports used inline, so a test can swap the
 * network and the audit and check the one rule that matters: no audit row, no answer to eve.
 */
export const deps = { client: eveClient, store, relay: eveRelay, audit: InputAudit };

/** The decision could not be written to the audit, so it was NOT sent to eve. */
export class AuditUnavailableError extends Error {
  constructor(cause) {
    super('Could not record the decision, so nothing was sent to the agent. Try again.');
    this.name = 'AuditUnavailableError';
    this.cause = cause;
  }
}

/** A failure of a call to eve, in words the operator can act on (see `explainEveError`). */
const explain = (error, agent) => {
  let base;
  try {
    base = deps.client.baseOf?.(agent);
  } catch {
    // an agent that is not configured: the error being explained already says so
  }
  return explainEveError(error, agent, base);
};

/** Requests answered but not yet confirmed by eve, so a double click cannot send the answer twice. */
const answered = new Map();
const sending = new Map();

/**
 * Bridges chats whose `metadata.engine === 'eve'` to an eve agent (`gcs_eevee_assistant`), running
 * alongside `MessageOrchestrator` — the legacy tool-loop orchestrator is untouched, this is a
 * parallel path selected per chat.
 *
 * It does NOT wait for the answer. A turn can wait on a human for hours, so `processMessage` only
 * sends the message and makes sure the `EveRelay` is reading; what comes back reaches the client
 * through the same events the legacy path uses (assistant messages, busy, approvals).
 */
export class EveOrchestrator {
  /** Attach to Eve's existing session. Never create or send a second delegation. */
  static async attachChildSession(parentChatId, { sessionId, name, callId, taskId }) {
    const parent = await ChatHistoryManager.getChatMetadata(parentChatId);
    const digest = createHash('sha256')
      .update(JSON.stringify([parentChatId, sessionId]))
      .digest('hex');
    const chat = await ChatHistoryManager.getOrCreateChat(`chat_eve_${digest}`, {
      name: name ?? 'Subagent',
      engine: 'eve',
      parentChatId,
      eveAgent: parent.eveAgent ?? EveDefaultAgent,
      eveAgentName: name ?? 'Subagent',
      sessionId,
      eveCursor: null,
      eveTurn: null,
      parentCallId: callId,
      parentTaskId: taskId,
    });
    // Do not wait for the child turn: the parent must keep consuming its own stream.
    if (chat.status === 'active') await this.resumeChat(chat.id);
    return chat;
  }

  /** Read-only access also recovers children whose reader had not started before a restart. */
  static async resumeChat(chatId) {
    const metadata = await ChatHistoryManager.getChatMetadata(chatId);
    if (metadata.engine !== 'eve' || !metadata.sessionId || deps.relay.isRunning(chatId)) return;
    if (!metadata.eveTurn || metadata.eveTurn.phase === TURN_PHASE.RUNNING) this._startReader(chatId);
  }

  static async listChildSessions(parentChatId) {
    const chats = await ChatHistoryManager.getAllChats({ limit: 1000 });
    const children = chats.filter(
      (chat) => chat.metadata?.engine === 'eve' && chat.metadata.parentChatId === parentChatId
    );
    for (const chat of children) await this.resumeChat(chat.id);
    return children.map((chat) => {
      const status = statusOfPhase(chat.metadata.eveTurn?.phase);
      return {
        chatId: chat.id,
        parentChatId,
        agentType: chat.metadata.eveAgentName ?? 'Subagent',
        createdAt: chat.createdAt,
        // The subagent listing has no word for a cancelled one: it is over
        status: status === 'cancelled' ? 'done' : status,
      };
    });
  }

  /**
   * How the chat's last turn is going, or how it ended: what a program that is not listening to the
   * WebSocket polls (the mission evaluator). `error` is why it failed; the chat history does not have it.
   *
   * The stored turn lags behind a message just sent (it still says how the PREVIOUS turn ended until the
   * reader sees the new one start), so a chat with a message on its way or a reader at work is `running`
   * whatever is stored. A child's reader does not stop when it parks (see `EveRelay._read`), so for a
   * child a stored `waiting` is current.
   *
   * @param {string} chatId
   * @returns {Promise<{status: 'idle'|'running'|'waiting'|'done'|'error'|'cancelled', error: ?string, agent: string, sessionId: ?string}>}
   *   `idle` = nothing was ever sent. `sessionId` is eve's (it names the planner's sandbox dump)
   */
  static async getTurnStatus(chatId) {
    await this.resumeChat(chatId);
    const { agentName, sessionId, turn, parentChatId } = await deps.store.load(chatId);
    const stored = sessionId ? statusOfPhase(turn?.phase) : 'idle';
    const working = sending.has(chatId) || deps.relay.isRunning(chatId);
    const status = working && !(parentChatId && stored === 'waiting') ? 'running' : stored;
    let activity = { phase: 'idle', label: null };
    if (status === 'running') {
      const fromTurn = turn ? activityOf(turn) : activity;
      activity = fromTurn.phase === 'idle' ? { phase: 'running', label: null } : fromTurn;
    } else if (status === 'waiting') {
      activity = { phase: 'awaiting_input', label: null };
    }
    return {
      status,
      activity,
      error: status === 'error' ? (turn?.error ?? null) : null,
      agent: agentName,
      sessionId,
    };
  }

  /**
   * @param {string} chatId
   * @param {string} message
   * @returns {Promise<{chatId: string, accepted: true}>}
   */
  static async processMessage(chatId, message) {
    // A Stop click during session creation must wait for the session identity
    // and accepted message, then cancel that turn instead of silently doing nothing.
    const previous = sending.get(chatId);
    const operation = (async () => {
      if (previous) await previous;
      return this._sendMessage(chatId, message);
    })();
    sending.set(chatId, operation);
    try {
      return await operation;
    } finally {
      if (sending.get(chatId) === operation) sending.delete(chatId);
    }
  }

  static async _sendMessage(chatId, message) {
    emitChatBusy(chatId, true);

    let agent = null;
    try {
      const userItem = await ChatHistoryManager.addMessage(chatId, 'user', {
        role: 'user',
        type: 'text',
        content: message,
      });
      emitAssistantMessage(userItem); // no-op for 'user' (BROADCAST_SENDERS filters it), kept for symmetry

      const stored = await deps.store.load(chatId);
      agent = stored.agent;
      const { sessionId } = stored;
      if (!sessionId) {
        const created = await deps.client.createSession(agent, message);
        await ChatHistoryManager.setSessionId(chatId, created.sessionId);
        await ChatHistoryManager.updateChat(chatId, {
          metadata: { eveCursor: null, eveTurn: null, eveAgent: agent },
        });
        chatLogger.info(`EveOrchestrator: created eve session ${created.sessionId} (${agent}) for chat ${chatId}`);
      } else {
        await deps.client.sendMessage(agent, sessionId, message);
      }

      this._startReader(chatId);
      return { chatId, accepted: true };
    } catch (error) {
      chatLogger.error(`EveOrchestrator: error sending a message for chat ${chatId}:`, error);
      emitAssistantError(chatId, explain(error, agent));
      emitChatBusy(chatId, false);
      throw error;
    }
  }

  /**
   * Answers the approvals a chat is parked on. ONLY a structured answer decides: free text sent to
   * a session with an approval open WITHDRAWS it (eve outcome `withdrawn`, audit `ignored`), it
   * never approves.
   *
   * The decision is written to the audit BEFORE it is sent, and if that write fails nothing is
   * sent: no record, no flight. The approval stays open, so the operator can try again.
   *
   * eve confirms with `interaction.settled`, which the relay turns into the `resolved` event the
   * client listens to; this method does not emit it, so the card goes away when eve says it took
   * the answer.
   *
   * @param {string} chatId
   * @param {Array<{requestId: string, optionId: string, text?: string}>} responses
   * @returns {Promise<{sent: string[], stale: Array<{requestId: string, reason: string}>}>}
   */
  static async respondToInput(chatId, responses) {
    const { agent, sessionId, turn } = await deps.store.load(chatId);
    const open = new Map((turn?.pending ?? []).map((request) => [request.requestId, request]));
    const inFlight = answered.get(chatId) ?? new Set();

    const valid = [];
    const stale = [];
    for (const { requestId, optionId, text } of responses ?? []) {
      const request = open.get(requestId);
      const trimmedText = typeof text === 'string' ? text.trim() : '';
      // Flight tool approvals NEVER accept bare freeform text: they always require an explicit optionId.
      const allowsFreeform =
        Boolean(request) &&
        request.kind !== 'tool-approval' &&
        (Boolean(request.allowFreeform) || request.options.length === 0);
      const validOption = optionId !== undefined && Boolean(request?.options.some((option) => option.id === optionId));
      const validFreeform = optionId === undefined && allowsFreeform && trimmedText.length > 0;

      if (!request) stale.push({ requestId, reason: 'stale' });
      else if (inFlight.has(requestId)) stale.push({ requestId, reason: 'already_answered' });
      else if (!validOption && !validFreeform) stale.push({ requestId, reason: 'invalid_option' });
      else {
        valid.push({
          request,
          response: {
            requestId,
            ...(optionId !== undefined ? { optionId } : {}),
            ...(trimmedText ? { text: trimmedText } : {}),
          },
        });
      }
    }
    if (valid.length === 0) return { sent: [], stale };

    try {
      for (const { request, response } of valid) {
        if (request.kind !== 'tool-approval') continue;
        // eve gives every approval the same two options: `approve` and `deny`. Anything but
        // `approve` is not an approval.
        await deps.audit.record({
          engine: 'eve',
          chatId,
          requestId: request.requestId,
          callId: request.action?.callId ?? null,
          toolName: request.toolName,
          kind: 'decided',
          source: 'operator',
          outcome: response.optionId === APPROVE_OPTION_ID ? 'approved' : 'denied',
          text: response.text ?? null,
        });
      }
    } catch (error) {
      chatLogger.error(`EveOrchestrator: audit write failed for chat ${chatId}, decision NOT sent:`, error);
      const unavailable = new AuditUnavailableError(error);
      emitToolApprovalFailed(
        chatId,
        valid.map(({ response }) => ({ requestId: response.requestId, message: unavailable.message }))
      );
      throw unavailable;
    }

    const ids = valid.map(({ response }) => response.requestId);
    ids.forEach((id) => inFlight.add(id));
    answered.set(chatId, inFlight);

    try {
      await deps.client.sendAnswers(
        agent,
        sessionId,
        valid.map(({ response }) => response)
      );
    } catch (error) {
      ids.forEach((id) => inFlight.delete(id));
      // The audit says the operator decided, but eve never heard it: leave a row that says so.
      for (const { request } of valid) {
        if (request.kind !== 'tool-approval') continue;
        await deps.audit.recordSafe({
          engine: 'eve',
          chatId,
          requestId: request.requestId,
          callId: request.action?.callId ?? null,
          toolName: request.toolName,
          kind: 'decided',
          source: 'system',
          outcome: 'invalid',
          text: `the decision was not delivered to eve: ${error.message}`,
        });
      }
      emitToolApprovalFailed(
        chatId,
        ids.map((requestId) => ({
          requestId,
          message: `The decision could not be delivered: ${explain(error, agent)}`,
        }))
      );
      throw error;
    }

    this._startReader(chatId);
    return { sent: ids, stale };
  }

  /** Asks eve to stop the open turn. Asynchronous: the end shows up in the stream as `turn.settled {outcome:"cancelled"}`. */
  static async cancel(chatId) {
    await sending.get(chatId);
    const { agent, sessionId } = await deps.store.load(chatId);
    if (!sessionId) return { cancelled: false };
    await deps.client.cancelSession(agent, sessionId);
    this._startReader(chatId);
    return { cancelled: true };
  }

  /** Approvals the chat is waiting on, as the client renders them (it survives a reload). */
  static async getPendingApprovals(chatId) {
    const { turn } = await deps.store.load(chatId);
    return (turn?.pending ?? []).map((request) => ({ ...request, chatId }));
  }

  /**
   * Boot: a turn that was running when the process died is still running in eve. Pick its reader
   * back up from the stored cursor. A turn parked on an approval needs nothing: it resumes when
   * the answer is sent.
   */
  static async resumeOpenTurns() {
    const chats = await ChatHistoryManager.getAllChats({ status: 'active', limit: 1000 });
    const open = chats.filter(
      (chat) =>
        chat.metadata?.engine === 'eve' &&
        chat.metadata.sessionId &&
        (chat.metadata.eveTurn?.phase === TURN_PHASE.RUNNING || (chat.metadata.parentChatId && !chat.metadata.eveTurn))
    );
    for (const chat of open) {
      chatLogger.info(`EveOrchestrator: resuming the open turn of chat ${chat.id}`);
      this._startReader(chat.id);
    }
    return open.length;
  }

  static _startReader(chatId) {
    deps.relay
      .ensure(chatId)
      .catch((error) => chatLogger.error(`EveOrchestrator: reader of chat ${chatId} failed:`, error))
      .finally(() => {
        if (!deps.relay.isRunning(chatId)) answered.delete(chatId);
      });
  }
}
