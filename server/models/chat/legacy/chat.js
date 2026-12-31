import { randomUUID } from 'node:crypto';
import { MCPclient, MCP_STATE } from './mcpClient.js';
import { selectTools, normalizeAllowedTools } from './allowedTools.js';
import { promptHashOf, classifyToolError, toolResultError } from './runRecord.js';
import { LLMFactory } from './handlers/llmFactory.js';
import { chatLogger } from '../../../common/logger.js';
import { ChatTurnDeadlineMs, EveDefaultAgent, LLM, MCPenable, TOOL_APPROVAL_ENFORCE } from '../../../config/config.js';
import {
  requiresApproval,
  assertApprovedInputMatches,
  freezeToolCall,
  ToolApprovalRequiredError,
} from './toolApproval.js';
import { TurnContext } from './turnContext.js';
import { ChatHistoryManager } from '../chatHistoryManager.js';
import { contextOf } from '../contextWindow.js';
import {
  emitAssistantError,
  emitAssistantNotice,
  emitAssistantMessage,
  emitChatBusy,
  emitToolApprovalRequested,
  emitToolApprovalResolved,
} from '../chatEvents.js';
import { ToolApprovalStore, toInputRequest } from './toolApprovalStore.js';
import { InputAudit } from '../inputAudit.js';
import { DEFAULT_AGENT, resolveAgent } from '../agents/index.js';
import { getContextParams, removeSubAgent } from './subAgentRegistry.js';
import { forceFinishItem, RETRY_AFTER_TOOL_ERROR_MESSAGE } from './handlers/baseLLMhandler.js';

/**
 * Which agent answers a chat: the eve agent, or the profile (agents/*.md) of a legacy chat. The
 * header of the chat shows it.
 */
const agentOf = (metadata = {}) =>
  metadata.engine === 'eve'
    ? (metadata.eveAgentName ?? metadata.eveAgent ?? EveDefaultAgent)
    : (metadata.agentProfile ?? DEFAULT_AGENT);

/** The model that will answer a chat. Null for an eve one: eve says it with each request (see `/usage`). */
const modelOf = (metadata = {}) =>
  metadata.engine === 'eve' ? null : MessageOrchestrator.getLLMModel(agentOf(metadata));

/** Chats that get a preview line in the list: the history view shows the recent ones. */
const PREVIEW_CHATS = 60;
const PREVIEW_MAX_CHARS = 120;

/**
 * One line of what a chat is about, for the history list: the latest user/assistant text, so
 * tool calls, reasoning and the orchestrator's own nudges are skipped.
 * @param {Array<{message: object}>} items - messages, any order
 */
export const previewOf = (items) => {
  for (const { message } of [...items].reverse()) {
    if (message?.role !== 'user' && message?.role !== 'assistant') continue;
    if (message.type && message.type !== 'text' && message.type !== 'message') continue;
    const content = message.content;
    const text =
      typeof content === 'string'
        ? content
        : Array.isArray(content)
          ? content.find((block) => typeof block?.text === 'string')?.text
          : null;
    const line = text?.replace(/\s+/g, ' ').trim();
    if (line) return line.length > PREVIEW_MAX_CHARS ? `${line.slice(0, PREVIEW_MAX_CHARS - 1)}…` : line;
  }
  return null;
};

let mcpClient = null;
let llmHandler = null;

// Injectable collaborators, shared with the turn-cancellation tests.
export const legacyDeps = {
  get llmHandler() {
    return llmHandler;
  },
  set llmHandler(value) {
    llmHandler = value;
  },
  get mcpClient() {
    return mcpClient;
  },
  set mcpClient(value) {
    mcpClient = value;
  },
};

// Every line of one turn carries its chat and turn ids (the console shows them short, the log file whole),
// so the requests and tool calls of a single answer can be pulled out of an interleaved log.
const turnLogger = (chatId, turnId) => (turnId ? chatLogger.child({ chatId, turnId }) : chatLogger.child({ chatId }));

const maxIterations = 25; // Prevenir loops infinitos
const maxIterations_planner = 18; // Prevenir loops infinitos

// The agent's own `maxIterations` (frontmatter) wins; otherwise it depends on the capability.
const maxIterationsFor = (agent) =>
  agent?.maxIterations ?? (agent?.capability === 'high' ? maxIterations_planner : maxIterations);

// Per-chatId mutex: ensures only one processMessage runs at a time per chat.
// Concurrent requests for the same chatId queue behind the active one.
const chatLocks = new Map();
const activeTurns = new Map();

const cancelledToolResult = (call) => ({
  type: 'function_call_output',
  call_id: call.call_id,
  name: call.name,
  status: 'cancelled',
  output: JSON.stringify({ code: 'chat_cancelled', error: 'Processing stopped by the operator.' }),
});

// A handler whose `initialize()` fails (provider down at boot, bad network) is created again with
// this backoff instead of leaving the chat dead until a restart.
const LLM_RETRY_DELAYS_MS = [5_000, 15_000, 30_000, 60_000];

export class MessageOrchestrator {
  static initializeLLMProvider(provider, apiKey, options = {}, attempt = 0) {
    if (LLM && !llmHandler) {
      const { model = '', ...handlerOptions } = options;
      const handler = LLMFactory.createHandler(provider, apiKey, model || undefined, handlerOptions);
      llmHandler = handler;
      handler
        .initialize()
        .then(() => {
          chatLogger.info('LLM Handler initialized successfully.');
        })
        .catch((error) => {
          chatLogger.error('Error initializing LLM Handler:', error);
          if (llmHandler === handler) llmHandler = null;
          const delay = LLM_RETRY_DELAYS_MS[Math.min(attempt, LLM_RETRY_DELAYS_MS.length - 1)];
          chatLogger.warn(`LLM Handler will be created again in ${delay / 1000}s (attempt ${attempt + 1})`);
          setTimeout(() => this.initializeLLMProvider(provider, apiKey, options, attempt + 1), delay).unref();
        });
      chatLogger.info('LLM Provider initialized:', { provider });
    }
    if (MCPenable && !mcpClient) {
      mcpClient = new MCPclient();
      mcpClient
        .connectWithRetry()
        .then((connected) => {
          if (connected) chatLogger.info('MCP Client connected successfully.');
          else chatLogger.error('MCP Client could not connect; the chat runs without tools until it recovers');
        })
        .catch((error) => {
          chatLogger.error('Error connecting MCP Client:', error);
        });
    } else if (!MCPenable) {
      chatLogger.info('MCP is disabled, using only LLM provider.');
    }
  }

  /**
   * Verifica si el orquestador está listo para procesar mensajes
   * @returns {boolean}
   */

  static isReady() {
    return llmHandler !== null && llmHandler !== undefined && llmHandler.initialized === true;
  }

  /**
   * What is up, for the 503 and the header: the LLM (`ready` | `starting` | `failed`) and the tool
   * server (`disabled` | `ready` | `degraded` | `failed`). A chat with the LLM up and the tools down
   * still answers (without tools, and says so); one without the LLM cannot.
   */
  static status() {
    const llm = !LLM ? 'disabled' : this.isReady() ? 'ready' : llmHandler ? 'starting' : 'failed';
    const mcp = !MCPenable ? 'disabled' : mcpClient ? mcpClient.state : MCP_STATE.DEGRADED;
    return { llm, mcp };
  }

  /**
   * The model the legacy engine runs a profile on. The handler decides it by the profile's `capability`; its own
   * `model` (`LLM_MODEL`, or the provider's default) is only for a provider that has no model per capability.
   * @param {string} [profileName]
   * @returns {?string} null while no handler exists
   */
  static getLLMModel(profileName = DEFAULT_AGENT) {
    return llmHandler?.resolveModelConfig?.(resolveAgent(profileName))?.model ?? llmHandler?.model ?? null;
  }

  /**
   * Emits EventBus event for assistant messages (WebSocket broadcast to clients)
   * @param {object} chatItem - The chat item to potentially emit
   */
  static emitAssistantMessage(chatItem) {
    emitAssistantMessage(chatItem);
  }

  /**
   * Normalizes whatever a caller passes as the turn input into the canonical
   * `{kind, ...}` shape. Plain strings and multipart arrays are user messages,
   * which keeps every existing `processMessage(chatId, "text")` call working.
   *
   * @param {string|Array|object} input
   * @returns {{kind: string}} Canonical turn input
   */
  static _normalizeInput(input) {
    if (typeof input === 'string' || Array.isArray(input)) {
      return { kind: 'user', content: input };
    }
    if (input && typeof input === 'object' && input.kind) return input;
    throw new Error('processMessage: input must be a string, a content array, or a {kind} object');
  }

  /**
   * Procesa un turno con mutex por chatId.
   * Concurrent requests for the same chatId queue sequentially.
   *
   * The lock is held for the WHOLE turn, tool loop included. The turn itself is
   * fire-and-forget past the first LLM response (the caller gets that response
   * while the loop keeps streaming over the EventBus), so the lock cannot be
   * released in this function's `finally` — that would free the chat while the
   * loop is still writing to it. `_runTurn` releases it when the recursion ends.
   *
   * @param {string} chatId - ID de la conversación
   * @param {string|Array|object} input - User message, or a `{kind, ...}` turn input
   * @param {Object} options - Opciones adicionales
   * @param {Array<string>} options.allowedTools - Lista de herramientas permitidas (null = todas)
   * @returns {Promise<Object>} Respuesta final
   */
  static async processMessage(chatId, input, options = {}) {
    const turnInput = this._normalizeInput(input);

    const unlock = await this._acquireChatLock(chatId);
    const { signal, release } = this._registerTurn(chatId, unlock);

    try {
      return await this._startTurn(chatId, turnInput, { ...options, signal }, release);
    } catch (error) {
      release();
      throw error;
    }
  }

  static _registerTurn(chatId, unlock, deadlineMs = ChatTurnDeadlineMs) {
    const controller = new AbortController();
    let finish;
    const done = new Promise((resolve) => {
      finish = resolve;
    });
    const turn = { controller, done };
    activeTurns.set(chatId, turn);

    // A provider or a tool that never answers would hold the chat's lock for ever. The deadline is a
    // cancellation with a reason: the same signal that Stop uses reaches every request and tool, and the
    // existing cleanup closes the open tool calls and drops the session. A turn parked on an approval
    // has already released (and cleared this), so waiting for a person never trips it.
    let timer = null;
    if (deadlineMs > 0) {
      timer = setTimeout(() => {
        chatLogger.error(`[${chatId}] Turn exceeded its deadline (${deadlineMs / 1000}s): aborting it`);
        emitAssistantError(chatId, `The turn took longer than ${Math.round(deadlineMs / 60000) || 1} min and was stopped.`);
        controller.abort(new Error('turn deadline exceeded'));
      }, deadlineMs);
      timer.unref();
    }

    return {
      signal: controller.signal,
      release: () => {
        clearTimeout(timer);
        if (activeTurns.get(chatId) === turn) activeTurns.delete(chatId);
        unlock();
        finish();
      },
    };
  }

  /** Stop the current turn without releasing its mutex until cleanup finishes. */
  static async cancel(chatId) {
    const active = activeTurns.get(chatId);
    if (active) {
      active.controller.abort();
      await active.done;
      if (active.cancelError) throw active.cancelError;
      return { cancelled: true };
    }

    const release = await this._acquireChatLock(chatId);
    try {
      return { cancelled: await this._finishCancellation(chatId) };
    } finally {
      release();
    }
  }

  static async _finishCancellation(chatId, { active = false } = {}) {
    try {
      return await this._cleanupCancelledTurn(chatId, { active });
    } catch (error) {
      const turn = activeTurns.get(chatId);
      if (turn) turn.cancelError = error;
      throw error;
    }
  }

  static async _cleanupCancelledTurn(chatId, { active }) {
    const pending = await ToolApprovalStore.listPending(chatId);
    await ToolApprovalStore.cancelPending(chatId);
    for (const row of pending) {
      await InputAudit.recordSafe({
        engine: 'legacy',
        chatId,
        requestId: row.requestId,
        callId: row.callId,
        toolName: row.toolName,
        kind: 'decided',
        source: 'operator',
        outcome: 'cancelled',
      });
    }
    emitToolApprovalResolved(
      chatId,
      pending.map((row) => ({ requestId: row.requestId, outcome: 'cancelled' }))
    );

    // A provider rejects history with unanswered tool calls. Close only the calls
    // still missing results; completed tools keep their actual persisted result.
    const history = await ChatHistoryManager.loadHistory(chatId, { limit: null, all: true });
    const open = new Map();
    for (const { message } of history) {
      if (message.type === 'function_call' || message.type === 'tool_call') open.set(message.call_id, message);
      if (message.type === 'function_call_output') open.delete(message.call_id);
    }
    if (!active && !pending.length && !open.size) return false;
    if (open.size) await ToolApprovalStore.cancelUnexecuted(chatId, [...open.keys()]);
    for (const call of open.values()) {
      const item = await ChatHistoryManager.addMessage(chatId, 'assistant', cancelledToolResult(call));
      this.emitAssistantMessage(item);
    }
    // An interrupted provider conversation may contain output we never received.
    await ChatHistoryManager.clearSession(chatId);
    return true;
  }

  /**
   * Takes the per-chat mutex, queueing behind whoever holds it.
   * @returns {Promise<Function>} `release`, which the caller MUST eventually call
   */
  static async _acquireChatLock(chatId) {
    const prev = chatLocks.get(chatId) || Promise.resolve();
    let resolve;
    const lock = new Promise((r) => {
      resolve = r;
    });
    chatLocks.set(chatId, lock);

    // Idempotent: the resume path has both a `finally(release)` deep in the
    // recursion and its own error handler, and neither can know about the other.
    let released = false;
    const release = () => {
      if (released) return;
      released = true;
      resolve();
      // Clean up if no one else is queued behind us
      if (chatLocks.get(chatId) === lock) {
        chatLocks.delete(chatId);
      }
      emitChatBusy(chatId, false);
    };

    await prev;
    emitChatBusy(chatId, true);

    return release;
  }

  /**
   * Internal: runs the first turn (called under chatId mutex).
   *
   * Orchestration only: ask for context, run the turn, hand the caller the first
   * response. If the model asked for tools, `_runTurn` recursed into the loop
   * before returning here, and `release` has already fired.
   */
  static async _startTurn(chatId, turnInput, options = {}, release = () => {}) {
    // Groups every LLM request triggered by this input (initial call + tool loop
    // iterations) so the real cost of one turn is a single GROUP BY away.
    const turnId = randomUUID();
    this._logIncomingMessage(chatId, turnInput);

    // A subagent answer is appended to a conversation the provider's session
    // never saw, so the session is dropped to force the full-history path.
    if (turnInput.kind === 'subagent_result') {
      await ChatHistoryManager.clearSession(chatId);
    }

    const { signal } = options;
    let ctx;
    try {
      signal?.throwIfAborted();
      ctx = await TurnContext.build(chatId, {
        allowedTools: options.allowedTools ?? null,
        getTools: (allowed) => this.getToolsForProvider(allowed),
        llmHandler,
        signal,
      });

      signal?.throwIfAborted();
      this._warnIfNoToolServer(chatId, ctx);
      const result = await this._runTurn(chatId, turnInput, ctx, {
        turnId,
        phase: 'initial',
        iteration: 0,
        release,
        signal,
      });

      chatLogger.info('✓ Procesamiento completado para chat:', chatId);
      return llmHandler.normalizeResponse(result.raw);
    } catch (error) {
      if (signal?.aborted) {
        try {
          await this._finishCancellation(chatId, { active: true });
        } finally {
          release();
        }
        return { chatId, cancelled: true };
      }
      chatLogger.error('Error procesando mensaje:', error);

      // Let the handler handle session-related errors
      if (ctx) await llmHandler.handleSessionError(chatId, error, ctx.persistence);
      emitAssistantError(chatId, error.userMessage || `Error: ${error.message}`);

      throw error;
    }
  }

  /**
   * A turn that should have tools but the tool server is down would answer as if it had none, and
   * the operator would think the model is simply being unhelpful. Says so, and starts bringing the
   * server back in the background for the next turn.
   */
  static _warnIfNoToolServer(chatId, ctx) {
    if (!MCPenable || !mcpClient || mcpClient.isReady()) return;
    if (normalizeAllowedTools(ctx.allowedTools).mode === 'none') return;
    chatLogger.warn(`[${chatId}] Turn runs without tools: MCP server is ${mcpClient.state}`);
    emitAssistantNotice(
      chatId,
      'The tool server (MCP) is not connected: this answer cannot read the fleet or send commands. Reconnecting in the background.'
    );
    mcpClient.recover();
  }

  /**
   * One turn: persist the input, call the LLM, persist the output — then, if the
   * model asked for tools, run them and recurse with their results.
   *
   * This single function replaces the old `_processMessage` / `continueAfterTools`
   * pair, which were the same three steps with different inputs. What varies is
   * ONLY how the input reaches the provider, and that lives in `_applyInput`.
   *
   * The recursion carries `iteration` as a parameter rather than tracking it per
   * chat: the cap protects ONE turn from running away, and a turn already has an
   * identity (`turnId`). A fresh user message is a fresh turn, so it starts at 0
   * with nothing to reset.
   *
   * @param {string} chatId
   * @param {object} turnInput - `{kind, ...}` canonical input
   * @param {TurnContext} ctx
   * @param {object} meta - `{turnId, phase, iteration, release}`
   * @returns {Promise<{output: Array, responseId: string, raw: object}>}
   */
  static async _runTurn(chatId, turnInput, ctx, meta) {
    const { turnId, phase, iteration, release, signal } = meta;
    if (turnInput.kind !== 'tool_output') signal?.throwIfAborted();

    // Read fresh HERE — before `_applyInput` persists this turn's own input below —
    // so it never contains what this turn is about to write. That write travels
    // separately via providerInput; reading it back from a later DB read would
    // send it to the provider twice. (With a live session the provider keeps the
    // conversation itself, so most handlers ignore this in the happy path — it
    // only matters as their session-error fallback.)
    //
    // ALL of it: the default page is the OLDEST 100 messages, which past that hid from the model everything
    // that had just happened. The newest 100 would not do either: they can start at a tool result whose call
    // was left out, and providers reject that.
    const history = await ChatHistoryManager.loadHistory(chatId, { limit: null });

    const providerInput = await this._applyInput(chatId, turnInput);
    signal?.throwIfAborted();

    // forceFinish rides inside providerInput.items instead of a separate flag —
    // each handler picks the 'directive' item out and inserts it wherever its
    // API requires. Only a tool_output turn ever sets forceFinish (see
    // _continueWithTools), so providerInput is always the 'tool_output' shape here.
    if (turnInput.forceFinish && providerInput?.type === 'tool_output') {
      providerInput.items = [...providerInput.items, forceFinishItem()];
    }

    const startedAt = performance.now();
    const result = await llmHandler.processMessage(providerInput, ctx.tools, history, {
      sessionId: ctx.sessionId,
      instructions: ctx.systemInstructions,
      agent: ctx.agent,
      signal,
    });
    const latencyMs = performance.now() - startedAt;
    signal?.throwIfAborted();

    const { output, responseId } = await this._persistTurnResult(chatId, result, ctx, {
      turnId,
      phase,
      iteration,
      signal,
      latencyMs,
    });

    const hasToolCalls = output.some((res) => res.type === 'function_call' || res.type === 'tool_call');
    if (hasToolCalls) {
      // Fire-and-forget from here on: the caller gets the first response while the
      // loop keeps going and streams over the EventBus. The lock stays held until
      // the recursion bottoms out, so a queued message cannot interleave with it.
      const continuation = this._continueWithTools(chatId, output, ctx, { turnId, iteration, signal });
      if (phase === 'initial')
        continuation.finally(release).catch((error) => chatLogger.error('Tool cleanup failed:', error));
      else {
        await continuation;
        release();
      }
      return { output, responseId, raw: result };
    }

    // A provider can fail to emit a well-formed tool call (e.g. Gemini's
    // MALFORMED_FUNCTION_CALL) yet still flag the turn as recoverable. There is
    // no call_id to answer, so this can't join the tool loop above — instead it
    // re-enters the same way a subagent result does: a synthetic message that
    // gives the model another turn to retry on its own, without waiting on the user.
    const isRetryable = output.some((res) => res.retryable);
    const maxIter = maxIterationsFor(ctx.agent);
    if (isRetryable && iteration + 1 < maxIter) {
      const continuation = this._continueAsRetry(chatId, ctx, { turnId, iteration, signal });
      if (phase === 'initial')
        continuation.finally(release).catch((error) => chatLogger.error('Retry cleanup failed:', error));
      else {
        await continuation;
        release();
      }
      return { output, responseId, raw: result };
    }

    release();
    return { output, responseId, raw: result };
  }

  /**
   * Re-enters the turn after a provider-side recoverable failure (no tool call
   * to answer). Mirrors `_continueWithTools`'s recursion shape but goes through
   * `_applyInput`'s `system_message` path since there is no tool result to feed
   * and this isn't a subagent's doing either.
   */
  static async _continueAsRetry(chatId, ctx, { turnId, iteration, signal }) {
    const next = iteration + 1;
    chatLogger.debug(`[ToolLoop: ${chatId}] Iteration ${next} - Retrying after recoverable provider error...`);

    try {
      await this._runTurn(chatId, { kind: 'system_message', content: RETRY_AFTER_TOOL_ERROR_MESSAGE }, ctx, {
        turnId,
        phase: 'tool_loop',
        iteration: next,
        release: () => {},
        signal,
      });
    } catch (error) {
      if (signal?.aborted) {
        await this._finishCancellation(chatId, { active: true });
        return;
      }
      chatLogger.error(`[ToolLoop: ${chatId}] Error retrying after provider error:`, error);
      emitAssistantError(chatId, `Error retrying tool call: ${error.message}`);
    }
  }

  /**
   * Executes the tool calls in `output` and recurses with their results.
   * Split out of `_runTurn` so the fire-and-forget boundary is explicit: this is
   * the part that outlives the caller's turn.
   */
  static async _continueWithTools(chatId, output, ctx, { turnId, iteration, signal }) {
    const maxIter = maxIterationsFor(ctx.agent);
    const next = iteration + 1;
    const isLastIteration = next >= maxIter;

    if (isLastIteration) {
      chatLogger.warn(`[ToolLoop: ${chatId}] Maximum iterations reached - forcing final response`);
    }
    chatLogger.debug(`[ToolLoop: ${chatId}] Iteration ${next} - Processing tools...`);

    try {
      // A gated call parks the WHOLE batch: running the read-only calls now and
      // the flight call minutes later would hand the operator a decision based on
      // telemetry that no longer holds.
      signal?.throwIfAborted();
      const parked = await this._parkForApproval(chatId, output, ctx, { turnId, iteration: next, signal });
      signal?.throwIfAborted();
      if (parked) return;

      const results = await this.executeToolCalls(output, chatId, { signal, turnId });

      await this._runTurn(
        chatId,
        { kind: 'tool_output', results, forceFinish: isLastIteration },
        ctx,
        // The last iteration must not recurse again: `release` is a no-op here
        // because THIS call's `.finally(release)` already owns it.
        { turnId, phase: 'tool_loop', iteration: next, release: () => {}, signal }
      );
    } catch (error) {
      if (signal?.aborted) {
        await this._finishCancellation(chatId, { active: true });
        return;
      }
      chatLogger.error(`[ToolLoop: ${chatId}] Error in tool calls loop:`, error);
      emitAssistantError(chatId, `Error processing tool results: ${error.message}`);
    }
  }

  /**
   * Freezes every gated call in the batch and parks the turn.
   *
   * Returns true when the turn parked. The chat lock is released by the caller's
   * `.finally(release)` as usual, so the operator can still talk to the chat —
   * and, more to the point, still answer.
   */
  static async _parkForApproval(chatId, output, ctx, { turnId, iteration, signal }) {
    if (!TOOL_APPROVAL_ENFORCE) return false;

    const toolCalls = output.filter((r) => r.type === 'function_call' || r.type === 'tool_call');
    const contextParams = getContextParams(chatId);
    const hasContext = Object.keys(contextParams).length > 0;

    const gated = toolCalls.filter((call) => requiresApproval(call.name));
    if (gated.length === 0) return false;

    const resumeContext = { allowedTools: ctx.allowedTools ?? null, agent: ctx.agent?.name ?? null, toolCalls };

    const requests = [];
    for (const call of gated) {
      signal?.throwIfAborted();
      const args = JSON.parse(call.arguments);
      const frozen = freezeToolCall({
        callId: call.call_id,
        toolName: call.name,
        input: hasContext ? { ...args, ...contextParams } : args,
      });
      const row = await ToolApprovalStore.createPending({ chatId, turnId, iteration, frozen, resumeContext });
      await InputAudit.recordSafe({
        engine: 'legacy',
        chatId,
        requestId: row.requestId,
        callId: row.callId,
        toolName: row.toolName,
        kind: 'requested',
        source: 'system',
        input: row.input,
        inputHash: row.inputHash,
      });
      requests.push(toInputRequest(row));
    }

    emitToolApprovalRequested(chatId, requests);
    chatLogger.warn(`[ToolApproval] Turn ${turnId} parked on ${requests.length} pending approval(s)`);
    return true;
  }

  /**
   * Persists a turn's input and returns what the provider needs for it.
   *
   * Every kind writes its own input to history exactly once — that symmetry is
   * what removed the old `skipPersist` flag, which existed only because the
   * subagent path wrote its message somewhere else first.
   *
   * @returns {Promise<?{type: 'message', content: *}|{type: 'tool_output', items: Array}>} What
   *   `llmHandler.processMessage` receives as its first argument. `null` means "nothing new to
   *   send — continue purely from the persisted history".
   */
  static async _applyInput(chatId, turnInput) {
    switch (turnInput.kind) {
      case 'user':
        await ChatHistoryManager.addMessage(chatId, 'user', { role: 'user', content: turnInput.content });
        // The history _runTurn read is from BEFORE this message was persisted
        // above, so it serves as full context on the no-session fallback path.
        return { type: 'message', content: turnInput.content };

      case 'subagent_result': {
        const chatItem = await ChatHistoryManager.addMessage(chatId, 'subagent', turnInput.message);
        this.emitAssistantMessage(chatItem);
        // Sent as its own turn item (like tool_output), not replayed from
        // history: the parent's tool pair closed long ago, so there is no
        // pending call for it to answer — it's a fresh user-role message.
        return { type: 'subagent_result', message: turnInput.message };
      }

      case 'system_message': {
        // Orchestrator-authored nudge, not from a user or a subagent — e.g. a
        // provider failed to emit a parseable tool call and this re-enters the
        // turn on its own. Persisted with its own `type` so the client can hide
        // it from the transcript (see ChatMessages.jsx), same idea as
        // subagent_result never showing as a user bubble; sent to the provider
        // as a plain 'message' (every handler already speaks that type), with
        // the directive marker carrying the "system talking" meaning the
        // transport role cannot.
        const chatItem = await ChatHistoryManager.addMessage(chatId, 'system', {
          type: 'system_directive',
          role: 'system',
          content: turnInput.content,
        });
        this.emitAssistantMessage(chatItem);
        return { type: 'message', content: turnInput.content };
      }

      case 'tool_output': {
        for (const res of turnInput.results) {
          const chatItem = await ChatHistoryManager.addMessage(chatId, 'assistant', res);
          this.emitAssistantMessage(chatItem);
        }
        return { type: 'tool_output', items: turnInput.results };
      }

      default:
        throw new Error(`_applyInput: unknown turn input kind "${turnInput.kind}"`);
    }
  }

  /**
   * Logs the incoming turn input, collapsing multipart content to a summary
   * so a base64 image never lands in the logs.
   */
  static _logIncomingMessage(chatId, turnInput) {
    const { kind, content } = turnInput;
    let preview;

    if (kind !== 'user') {
      preview = `[${kind}]`;
    } else if (Array.isArray(content)) {
      preview = `[${content.length} blocks: ${content.map((b) => b.type).join(', ')}]`;
    } else {
      preview = `"${String(content).substring(0, 40)}${String(content).length > 40 ? '...' : ''}"`;
    }

    chatLogger.info(`📨 Chat: ${chatId} | Mensaje: ${preview}`);
  }

  /**
   * Records usage, reconciles session state and persists every output part.
   *
   * Deciding what happens NEXT (tool loop or not) belongs to `_runTurn`; this
   * one only writes down what came back.
   *
   * @returns {Promise<{output: Array, responseId: string}>}
   */
  static async _persistTurnResult(chatId, result, ctx, { turnId, phase, iteration, signal, latencyMs = null }) {
    const { output, responseId, model, sessionCleared, usage } = result;
    const log = turnLogger(chatId, turnId);
    log.info(
      `✓ Parsed ${output.length} output parts from LLM response` +
        (latencyMs == null ? '' : ` (${Math.round(latencyMs)} ms, ${phase} #${iteration})`)
    );

    await ChatHistoryManager.recordUsage({
      chatId,
      turnId,
      usage,
      responseId,
      provider: llmHandler.getProviderName(),
      model,
      agent: ctx.agent.name,
      phase,
      iteration,
      promptHash: promptHashOf(ctx.systemInstructions),
      latencyMs,
    });

    // Let the handler recover from session errors (e.g., recreate expired conversation)
    if (sessionCleared) {
      await llmHandler.handleSessionError(chatId, result, ctx.persistence);
    }
    // Store metadata for this chat
    else if (responseId) {
      await ChatHistoryManager.updateChatMetadata(chatId, {
        responseId,
        provider: llmHandler.getProviderName(),
        model,
      });
    }

    for (const res of output) {
      signal?.throwIfAborted();
      const chatItem = await ChatHistoryManager.addMessage(chatId, 'assistant', res, responseId);
      this.emitAssistantMessage(chatItem);
    }

    return { output, responseId };
  }

  /**
   * Ejecuta todas las llamadas a herramientas solicitadas por el LLM
   *
   * @param {Array} toolCalls
   * @param {string} chatId
   * @param {object} [options]
   * @param {Map<string, object>} [options.approvals] - Frozen approvals by call_id
   * @param {string} [options.turnId] - ties the log lines and the `ChatToolRun` rows to their turn
   */
  static async executeToolCalls(toolCalls, chatId, { approvals = null, signal, turnId = null } = {}) {
    const log = turnLogger(chatId, turnId);
    const results = [];
    const contextParams = getContextParams(chatId);
    const hasContext = Object.keys(contextParams).length > 0;

    for (const toolCall of toolCalls) {
      if (toolCall.type == 'function_call' || toolCall.type == 'tool_call') {
        if (signal?.aborted) {
          results.push(cancelledToolResult(toolCall));
          continue;
        }
        const approval = approvals?.get(toolCall.call_id) ?? null;

        // An approved call replays the input the operator actually saw. Resolving
        // it again here would re-derive a value nobody authorised.
        const call =
          approval?.status === 'approved' ? { ...toolCall, arguments: JSON.stringify(approval.input) } : toolCall;

        // Handlers turn any throw from the executor into a generic error result,
        // so the denial is captured here instead: a refused call never ran, and
        // must not be reported as a tool that failed.
        let denial = null;

        const result = await llmHandler.handleToolCall(call, async (name, args) => {
          // How it ended and how long it took: one `ChatToolRun` row per call, whatever the outcome
          // (a refused or cancelled call is a row too: the count of refusals is a number worth having).
          const startedAt = performance.now();
          const run = { status: 'ok', errorType: null, errorMessage: null };
          try {
            signal?.throwIfAborted();
            // Fixed context params win over whatever the LLM passes, so it can't
            // override a subagent's injected context even if it hallucinates the same key.
            const input = approval ? args : hasContext ? { ...args, ...contextParams } : args;

            denial = await this._denyUnapprovedToolCall({ callId: toolCall.call_id, name, input, approval });
            if (denial) throw new Error(denial.message);

            signal?.throwIfAborted();
            // A tool that moves an aircraft is not retried after a reconnect: the link may have died
            // AFTER the server ran it, and the approval covers one execution.
            const output = await mcpClient.executeTool(name, input, { signal, retry: !requiresApproval(name) });
            const toolError = toolResultError(output);
            if (toolError) Object.assign(run, { status: 'error', errorType: 'tool', errorMessage: toolError });
            return output;
          } catch (error) {
            const refused = denial || error instanceof ToolApprovalRequiredError;
            const errorType = refused ? 'denied' : classifyToolError(error, signal);
            const status = refused ? 'denied' : errorType === 'cancelled' ? 'cancelled' : 'error';
            Object.assign(run, { status, errorType, errorMessage: error.message });
            throw error;
          } finally {
            const durationMs = performance.now() - startedAt;
            const line = `tool ${name} ${run.status} in ${Math.round(durationMs)} ms`;
            if (run.status === 'ok') log.info(line);
            else log.warn(`${line}${run.errorType ? ` (${run.errorType})` : ''}`);
            await ChatHistoryManager.recordToolRun({
              chatId,
              turnId,
              callId: toolCall.call_id,
              toolName: name,
              durationMs,
              ...run,
            });
          }
        });

        // A refused call never ran. The result item goes to the provider verbatim (and is
        // replayed from history), so it may only carry fields the protocol knows: the
        // refusal travels inside `output`, which is also what the model reads.
        results.push(
          signal?.aborted
            ? cancelledToolResult(toolCall)
            : denial
              ? { ...result, output: JSON.stringify({ code: denial.code, error: denial.message }) }
              : result
        );
      }
    }

    return results;
  }

  /**
   * The approval gate. Returns a denial descriptor, or null to let the call run.
   *
   * `input` must be the exact value about to reach the tool, because that is what
   * the operator had to have approved.
   */
  static async _denyUnapprovedToolCall({ callId, name, input, approval }) {
    if (!TOOL_APPROVAL_ENFORCE || !requiresApproval(name)) return null;

    try {
      if (!approval) throw new ToolApprovalRequiredError({ callId, toolName: name });

      if (approval.status === 'denied') {
        return {
          code: 'tool_approval_denied',
          message: `"${name}" was denied by the operator${approval.denyReason ? `: ${approval.denyReason}` : ''}`,
        };
      }

      if (approval.status !== 'approved') throw new ToolApprovalRequiredError({ callId, toolName: name });

      assertApprovedInputMatches(approval, input);

      // Claimed once and only once: a retried response or an overlapping resume
      // must not fly the mission twice.
      if (!(await ToolApprovalStore.claimExecution(approval.requestId))) {
        return { code: 'tool_approval_already_executed', message: `"${name}" already ran for call ${callId}` };
      }

      // Written when the right to run was claimed, not when the tool returned: the claim is the
      // point of no return. Best-effort, there is nothing left to stop.
      await InputAudit.recordSafe({
        engine: 'legacy',
        chatId: approval.chatId,
        requestId: approval.requestId,
        callId,
        toolName: name,
        kind: 'executed',
        source: 'system',
      });

      return null;
    } catch (error) {
      chatLogger.error(`[ToolApproval] Refused ${name} (call ${callId}): ${error.message}`);
      return { code: error.code, message: error.message };
    }
  }

  /**
   * Ages out approvals nobody answered, then unblocks the turns they parked.
   *
   * Resuming matters as much as expiring: a parked turn has a `function_call` in
   * history with no result, and providers reject a conversation where a tool call
   * is left unanswered. The resumed turn produces a rejected result for each
   * expired call, which both keeps history well-formed and tells the model — in
   * the only vocabulary it has — that nothing was authorised.
   */
  static async sweepExpiredApprovals() {
    const expired = await ToolApprovalStore.listExpiredUnswept();
    if (expired.length === 0) return 0;

    await ToolApprovalStore.expireStale();

    for (const row of expired) {
      await InputAudit.recordSafe({
        engine: 'legacy',
        chatId: row.chatId,
        requestId: row.requestId,
        callId: row.callId,
        toolName: row.toolName,
        kind: 'decided',
        source: 'system',
        outcome: 'expired',
      });
    }

    for (const { chatId, turnId } of ToolApprovalStore.distinctTurns(expired)) {
      chatLogger.warn(`[ToolApproval] Turn ${turnId} resumed with expired approvals — nothing was authorised`);
      await this._resumeParkedTurn(chatId, turnId);
    }

    return expired.length;
  }

  /**
   * Pending approvals for a chat, as InputRequest shapes.
   *
   * There is no client-side store behind this: the requests live in the DB, so a
   * reload re-reads them and a parked approval is still there, still answerable.
   */
  static async getPendingApprovals(chatId) {
    const rows = await ToolApprovalStore.listPending(chatId);
    return rows.map(toInputRequest);
  }

  /**
   * Answers one or more pending approvals and, once none are left pending for
   * that turn, resumes it.
   *
   * ONLY a structured answer decides. Free text never approves anything: with
   * several requests open there is no way to know which one "yes, go ahead"
   * refers to, and guessing wrong arms an aircraft.
   *
   * @param {string} chatId
   * @param {Array<{requestId: string, optionId: string, text?: string}>} responses
   * @param {object} [options]
   * @param {string} [options.responderPrincipalId] - WHO is answering
   * @returns {Promise<{resolutions: Array, stale: Array}>}
   */
  static async respondToApproval(chatId, responses, { responderPrincipalId = null } = {}) {
    const resolutions = [];
    const stale = [];

    for (const { requestId, optionId, text } of responses ?? []) {
      if (optionId !== 'approve' && optionId !== 'deny') {
        stale.push({ requestId, reason: 'invalid_option' });
        continue;
      }

      const row = await ToolApprovalStore.resolve(requestId, {
        outcome: optionId === 'approve' ? 'approved' : 'denied',
        responderPrincipalId,
        denyReason: optionId === 'deny' ? (text ?? null) : null,
      });

      // Null means it was already answered, cancelled or aged out. A stale answer
      // NEVER re-opens the decision — the model has to ask again.
      if (!row) {
        stale.push({ requestId, reason: 'stale' });
        continue;
      }

      await InputAudit.recordSafe({
        engine: 'legacy',
        chatId,
        requestId,
        callId: row.callId,
        toolName: row.toolName,
        kind: 'decided',
        source: 'operator',
        outcome: row.status,
        responderPrincipalId,
        text: row.denyReason,
      });

      resolutions.push({
        requestId,
        callId: row.callId,
        toolName: row.toolName,
        outcome: row.status,
        responderPrincipalId,
        turnId: row.turnId,
      });
    }

    emitToolApprovalResolved(chatId, resolutions);

    for (const turnId of new Set(resolutions.map((r) => r.turnId))) {
      await this._resumeParkedTurn(chatId, turnId);
    }

    return { resolutions, stale };
  }

  /**
   * Resumes a turn once every approval it parked on has an answer.
   *
   * The model is NOT re-consulted: the approved calls run the frozen input, their
   * results are appended, and only then does the loop continue. A model asked
   * twice can answer twice, and the second answer was never approved.
   */
  static async _resumeParkedTurn(chatId, turnId) {
    if ((await ToolApprovalStore.listPendingForTurn(chatId, turnId)).length > 0) return;

    const decided = await ToolApprovalStore.listForTurn(chatId, turnId);
    if (decided.length === 0 || decided.some((row) => row.status === 'cancelled')) return;

    const resumeContext = decided.find((row) => row.resumeContext)?.resumeContext;
    if (!resumeContext?.toolCalls) {
      chatLogger.error(`[ToolApproval] Cannot resume turn ${turnId}: no resumeContext persisted`);
      return;
    }

    const unlock = await this._acquireChatLock(chatId);
    const { signal, release } = this._registerTurn(chatId, unlock);

    try {
      // A Stop request may have won the lock while this resume was queued.
      const current = await ToolApprovalStore.listForTurn(chatId, turnId);
      if (current.some((row) => row.status === 'cancelled')) {
        release();
        return;
      }
      const ctx = await TurnContext.build(chatId, {
        allowedTools: resumeContext.allowedTools ?? null,
        getTools: (allowed) => this.getToolsForProvider(allowed),
        llmHandler,
        signal,
      });

      const approvals = new Map(current.map((row) => [row.callId, row]));
      const results = await this.executeToolCalls(resumeContext.toolCalls, chatId, { approvals, signal, turnId });

      chatLogger.info(`[ToolApproval] Resuming turn ${turnId} on chat ${chatId}`);

      await this._runTurn(chatId, { kind: 'tool_output', results }, ctx, {
        turnId,
        phase: 'tool_loop',
        iteration: decided[0].iteration,
        release,
        signal,
      });
    } catch (error) {
      if (signal.aborted) {
        try {
          await this._finishCancellation(chatId, { active: true });
        } finally {
          release();
        }
        return;
      }
      release();
      chatLogger.error(`[ToolApproval] Error resuming turn ${turnId}:`, error);
      emitAssistantError(chatId, `Error resuming after approval: ${error.message}`);
    }
  }

  /**
   * Obtiene las herramientas en el formato correcto para el proveedor actual
   * Filtra las herramientas basándose en allowedTools si se especifica
   * @param {{mode: string, tools?: string[]}|Array<string>|null} allowedTools - ver `allowedTools.js`
   *   (el formato guardado: nada = todas, [] = ninguna, lista = esas)
   * @returns {Array} Lista de herramientas (filtradas si corresponde)
   */
  static getToolsForProvider(allowedTools = null) {
    if (!mcpClient || !mcpClient.isReady()) {
      chatLogger.debug('No MCP tools available');
      return [];
    }

    const available = mcpClient.getTools();

    if (!available || available.length === 0) {
      chatLogger.debug('No MCP tools available');
      return [];
    }

    const { tools, unknown } = selectTools(available, allowedTools);
    if (unknown.length > 0) {
      chatLogger.warn(`allowedTools names a tool the MCP server does not offer: ${unknown.join(', ')}`);
    }
    chatLogger.debug(`Tools for the turn: ${tools.map((t) => t.name).join(', ')} (from ${available.length} total)`);
    return tools;
  }

  /**
   * Obtiene una página del historial de conversación para un chat específico,
   * la más reciente por defecto o la anterior a `before` (paginación por cursor).
   * @param {string} chatId - ID del chat
   * @param {object} options
   * @param {number} options.limit - Tamaño de página (default 100)
   * @param {string|null} options.before - Cursor ISO timestamp; trae mensajes estrictamente anteriores
   * @returns {Promise<{messages: Array, hasMore: boolean}>}
   */
  static async getHistory(chatId, { limit = 100, before = null } = {}) {
    try {
      // Fetch one extra row to know whether older messages remain, then drop it.
      const rows = await ChatHistoryManager.loadHistory(chatId, {
        all: true,
        limit: limit + 1,
        before,
        order: 'DESC',
      });
      const hasMore = rows.length > limit;
      return { messages: hasMore ? rows.slice(1) : rows, hasMore };
    } catch (error) {
      chatLogger.error('Error loading history from DB:', error);
      return { messages: [], hasMore: false };
    }
  }

  /**
   * Token usage of a chat: per-LLM-call detail, per-turn breakdown and totals.
   * One turn = one user message, which can span many LLM requests
   * (the initial call plus every tool loop iteration).
   * `subagents` is what its subagents spent, NOT included in `totals`; `context` how full its context is.
   * @param {string} chatId
   * @returns {Promise<{totals: object, turns: Array, requests: Array, tools: Array, subagents: object, context: ?object}>}
   */
  static async getUsage(chatId) {
    const [usage, subagents] = await Promise.all([
      ChatHistoryManager.getUsageForChat(chatId),
      ChatHistoryManager.getSubagentUsage(chatId),
    ]);
    return { ...usage, subagents, context: contextOf(usage.requests) };
  }

  /**
   * Lista todos los chats disponibles
   */
  static async listChats() {
    try {
      const dbChats = await ChatHistoryManager.getAllChats();
      const chats = [];

      // A subagent is a chat of its own that points at its parent: the parent's count comes from
      // the same list, not from asking the registry (which a restart empties).
      const subagentCounts = new Map();
      for (const { metadata } of dbChats) {
        const parent = metadata?.parentChatId;
        if (parent) subagentCounts.set(parent, (subagentCounts.get(parent) ?? 0) + 1);
      }

      const messageCounts = await ChatHistoryManager.getMessageCounts(dbChats.map((chat) => chat.id));

      // `dbChats` is newest-first, so the first PREVIEW_CHATS top-level chats are the recent ones.
      let previewsLeft = PREVIEW_CHATS;
      for (const dbChat of dbChats) {
        const parentChatId = dbChat.metadata?.parentChatId ?? null;
        const messageCount = messageCounts.get(dbChat.id) ?? 0;
        let preview = null;
        if (!parentChatId && previewsLeft > 0) {
          previewsLeft -= 1;
          preview = previewOf(await ChatHistoryManager.loadHistory(dbChat.id, { limit: 12, order: 'DESC' }));
        }
        chats.push({
          id: dbChat.id,
          name: dbChat.name,
          messageCount,
          lastUpdated: dbChat.updatedAt,
          createdAt: dbChat.createdAt,
          source: 'database',
          engine: dbChat.metadata?.engine === 'eve' ? 'eve' : 'legacy',
          agent: agentOf(dbChat.metadata),
          model: modelOf(dbChat.metadata),
          parentChatId,
          subagentCount: subagentCounts.get(dbChat.id) ?? 0,
          preview,
        });
      }

      // Sort by createdAt descending (newest first)
      return chats.sort((a, b) => {
        const dateA = new Date(a.createdAt);
        const dateB = new Date(b.createdAt);
        return dateB - dateA;
      });
    } catch (error) {
      chatLogger.error('Error listing DB chats:', error);
      return [];
    }
  }

  /**
   * Elimina un chat completamente
   * @param {string} chatId - ID del chat a eliminar
   * @param {boolean} hardDelete - Si true, elimina permanentemente de la BD
   */
  static async deleteChat(chatId, hardDelete = false) {
    try {
      await ChatHistoryManager.deleteChat(chatId, hardDelete);
    } catch (error) {
      chatLogger.error('Error deleting chat from DB:', error);
    }
    removeSubAgent(chatId);
    chatLogger.info(`Chat deleted: ${chatId}`);
  }

  /**
   * Renombra un chat
   * @param {string} chatId - ID del chat
   * @param {string} name - Nuevo nombre
   */
  static async renameChat(chatId, name) {
    try {
      await ChatHistoryManager.updateChat(chatId, { name });
      return true;
    } catch (error) {
      chatLogger.error('Error renaming chat:', error);
      return false;
    }
  }

  /**
   * Fork a conversation up to (and including) a specific message timestamp.
   * @param {string} sourceChatId - Source chat ID
   * @param {string} upToTimestamp - ISO timestamp of the last message to include
   * @param {string} name - Optional name for the new chat
   * @returns {Promise<Object>} New chat with id, name, createdAt
   */
  static async forkChat(sourceChatId, upToTimestamp, name = null) {
    try {
      const chat = await ChatHistoryManager.forkChat(sourceChatId, upToTimestamp, name);
      chatLogger.info(`Chat forked: ${sourceChatId} → ${chat.id}`);
      return {
        id: chat.id,
        name: chat.name,
        createdAt: chat.createdAt,
      };
    } catch (error) {
      chatLogger.error('Error forking chat:', error);
      throw error;
    }
  }

  /**
   * Crea un nuevo chat y devuelve su ID
   * @param {string} name - Nombre opcional del chat
   * @param {Object} metadata - Metadata opcional inicial del chat
   * @returns {Promise<Object>} Chat creado con id, name, createdAt
   */
  static async createChat(name = null, metadata = {}) {
    try {
      const chat = await ChatHistoryManager.createChat(name, metadata);
      chatLogger.info(`Chat created: ${chat.id}`);
      return {
        id: chat.id,
        name: chat.name,
        createdAt: chat.createdAt,
        engine: metadata.engine === 'eve' ? 'eve' : 'legacy',
        agent: agentOf(metadata),
        model: modelOf(metadata),
      };
    } catch (error) {
      chatLogger.error('Error creating chat:', error);
      throw error;
    }
  }

  static async testMcpTool(toolName, toolArgs = {}) {
    if (!mcpClient || !mcpClient.isReady()) {
      throw new Error('MCP client not connected or not ready');
    }

    const availableTools = mcpClient.getTools().map((t) => t.name);
    if (!availableTools.includes(toolName)) {
      throw new Error(`Tool "${toolName}" not found. Available: ${availableTools.join(', ')}`);
    }

    chatLogger.info(`[testMcpTool] Executing tool: ${toolName}`);
    const result = await mcpClient.executeTool(toolName, toolArgs);
    chatLogger.info(`[testMcpTool] Tool "${toolName}" executed successfully`);
    return result;
  }
}
