import { chatLogger } from '../../../common/logger.js';
import { ChatHistoryManager } from '../chatHistoryManager.js';
import { setAgentForChat, resolveAgent } from '../agents/index.js';
import { MessageOrchestrator } from './chat.js';
import { buildSystemPrompt } from './turnContext.js';
import { emitAssistantError } from '../chatEvents.js';
import {
  registerSubAgent,
  getSubAgent,
  updateSubAgentStatus,
  listSubAgentsForParent,
  expireStaleSubAgents,
} from './subAgentRegistry.js';
import { SUBAGENT_TTL_MS } from '../../../config/config.js';

/**
 * Resolves subagent info by chatId: in-memory registry first (fast path, the
 * common case since the registry is populated for the lifetime of the run),
 * falling back to the chat's persisted metadata when the registry doesn't
 * have it (e.g. server restarted since the subagent was created).
 * @param {string} chatId - Subagent's own chat id
 * @returns {Promise<Object>} { chatId, parentChatId, agentType, parentToolName, contextParams }
 */
async function getSubAgentInfo(chatId) {
  const registered = getSubAgent(chatId);
  if (registered) {
    const { parentChatId, agentType, parentToolName, contextParams } = registered;
    return { chatId, parentChatId, agentType, parentToolName, contextParams: contextParams || {} };
  }

  const chatExists = await ChatHistoryManager.chatExists(chatId);
  if (!chatExists) {
    const err = new Error(`Chat not found: ${chatId}, possibly wrong chatId try again with correct chatId`);
    err.statusCode = 404;
    throw err;
  }

  const chatMetadata = await ChatHistoryManager.getChatMetadata(chatId);
  return {
    chatId,
    parentChatId: chatMetadata.parentChatId,
    agentType: chatMetadata.agentType,
    parentToolName: chatMetadata.parentToolName,
    contextParams: chatMetadata.contextParams || {},
  };
}

export class SubAgentManager {
  /**
   * Creates a subagent chat for background processing.
   *
   * @param {string} parentChatId - ID of the parent chat that initiated this request
   * @param {string} agentType  - Agent type to assign (e.g. 'planner')
   * @param {string} userMessage - First message to send to the subagent
   * @param {string} parentToolName - Name of the tool call in the parent chat this subagent answers to
   * @param {string} contextInstructions - Optional free-text extra context injected into the system prompt
   * @param {Object} contextParams - Optional fixed structured context, injected into the subagent's tool call args
   */
  static async createSubAgent({
    parentChatId,
    agentType,
    userMessage,
    contextInstructions = '',
    contextParams = {},
    parentToolName,
  }) {
    if (!userMessage) throw new Error('userMessage is required');
    if (!parentChatId) throw new Error('parentChatId is required');
    if (!agentType) throw new Error('agentType is required');
    if (!parentToolName) throw new Error('parentToolName is required');

    const subAgentChat = await MessageOrchestrator.createChat(`${agentType.toUpperCase()}-${parentChatId}`, {
      parentChatId,
      parentToolName,
      contextParams,
    });
    const subAgentChatId = subAgentChat.id;
    chatLogger.info(`[createSubAgent] parentChat=${parentChatId} subAgent=${subAgentChatId} type=${agentType}`);

    await setAgentForChat(subAgentChatId, agentType);

    registerSubAgent({
      chatId: subAgentChatId,
      parentChatId,
      agentType,
      parentToolName,
      firstMessage: userMessage,
      contextParams,
    });

    const agentDef = resolveAgent(agentType);
    const systemPromptContent = buildSystemPrompt({
      systemPrompt: agentDef.systemPrompt,
      contextLines: [`session_chat_id: ${subAgentChatId}`],
      // contextInstructions is free-form text the caller already formatted
      extraContext: contextInstructions,
      trailer: 'Mandatory: Maintain all the session context data accurately and unchanged the session.',
    });

    await ChatHistoryManager.addMessage(subAgentChatId, 'system', { role: 'system', content: systemPromptContent });

    MessageOrchestrator.processMessage(subAgentChatId, userMessage).catch((error) => {
      chatLogger.error(`[createSubAgent] Background processing failed for ${subAgentChatId}:`, error);
      updateSubAgentStatus(subAgentChatId, 'error', { error: error.message });
      emitAssistantError(parentChatId, `Error en subagente ${agentType}: ${error.message}`);
    });

    return { secondaryChatId: subAgentChatId, msg: `Subagent ${agentType} started.` };
  }

  /**
   * Injects the result of a subagent into the parent chat and resumes it.
   *
   * A subagent answers minutes after the parent's tool pair already closed, so the
   * result is APPENDED as a new `subagent_result` message rather than back-patched
   * into the original function_call_output. Appending keeps the history immutable
   * (no hiding, no re-inserting, no rewriting the past) and makes N subagents in
   * flight work for free — each one is just one more append.
   *
   * @param {string} chatId         - subAgent chat ID
   * @param {string} toolName       - MCP tool name this result answers to (ignored if the registry resolves one)
   * @param {string} status         - 'valid' | 'error' | 'incomplete'
   * @param {string} description    - Human-readable summary
   * @param {Object} payload        - Data to embed in the result output
   */
  static async injectSubAgentResponse({ chatId, toolName, status, description, payload = {}, fromSweep = false }) {
    // The parent was already told this subagent failed (sweepExpired): a result that arrives now would answer a
    // question the parent has moved past, and resume its turn a second time.
    if (!fromSweep && getSubAgent(chatId)?.status === 'expired') {
      chatLogger.warn(`[injectSubAgentResponse] ignored: subagent ${chatId} had expired`);
      return { ok: false, msg: 'Subagent had expired: its parent was already told it failed. Result ignored.' };
    }
    const { parentChatId, agentType, parentToolName } = await getSubAgentInfo(chatId);
    if (parentToolName) toolName = parentToolName;

    chatLogger.info(`[injectSubAgentResponse] chat=${chatId} tool=${toolName} status=${status}`);

    // Same convention as function_call_output: `output` is a JSON STRING, never an
    // object. Everything the subagent controls (description, payload) lives inside
    // that JSON, so it can never forge the envelope fields the handlers render.
    const subagentResult = {
      type: 'subagent_result',
      from: 'subagent',
      subAgentChatId: chatId ?? null,
      agentName: agentType ?? null,
      name: toolName,
      output: JSON.stringify({ status, description, ...payload }),
    };
    // output: { "content": [{ "type": "text", "text": "..." }] }

    updateSubAgentStatus(chatId, 'done');

    // The plan this run saved remembers which agent and prompt made it (see MissionPlan.provenance).
    if (payload?.missionPlanId != null) await ChatHistoryManager.stampPlanProvenance(payload.missionPlanId, chatId);

    // Goes through the public entry point on purpose: this arrives asynchronously
    // from outside (MCP over HTTP), so it must take the parent chat's lock and
    // queue behind whatever turn is running instead of writing over it.
    // Persisting the message, resuming the LLM and running any follow-up tools
    // are all `processMessage`'s job — nothing to duplicate here.
    MessageOrchestrator.processMessage(parentChatId, { kind: 'subagent_result', message: subagentResult }).catch(
      (err) => {
        chatLogger.error(`[injectSubAgentResponse] resume failed for chat ${parentChatId}:`, err);
        emitAssistantError(parentChatId, `Error al procesar resultado del subagente: ${err.message}`);
      }
    );

    return { ok: true, msg: 'Subagent response injected. Parent chat processing resumed.' };
  }

  /**
   * Lists the runtime state of every subagent created by a given parent chat.
   * @param {string} parentChatId
   * @returns {Array<Object>}
   */
  /**
   * Gives up the subagents that outlived `SUBAGENT_TTL_MS` without a result: each parent is told, as an error
   * result, so its turn does not wait forever and the LLM can decide what to do. The subagent's own loop is stopped
   * too, the way Stop stops any chat (`MessageOrchestrator.cancel`: its turn lives in `activeTurns` under its own
   * chatId), so it neither keeps spending tokens nor calls tools for a parent that moved on; a result it sends anyway
   * is ignored (`injectSubAgentResponse`).
   * @param {number} [ttlMs]
   * @returns {Promise<number>} how many were given up
   */
  static async sweepExpired(ttlMs = SUBAGENT_TTL_MS) {
    const expired = expireStaleSubAgents(ttlMs);
    for (const record of expired) {
      chatLogger.warn(`[subAgentSweeper] ${record.chatId} (${record.agentType}) gave no result: ${record.error}`);
      try {
        await this.injectSubAgentResponse({
          chatId: record.chatId,
          toolName: record.parentToolName,
          status: 'error',
          description: `Subagent ${record.agentType} gave no result (${record.error}). Its work was abandoned.`,
          fromSweep: true,
        });
      } catch (error) {
        chatLogger.error(`[subAgentSweeper] could not tell parent ${record.parentChatId}:`, error);
      }
      // injectSubAgentResponse marks it done: it is `expired`, which is what the guard above looks for
      updateSubAgentStatus(record.chatId, 'expired', { error: record.error });
      // NOT awaited: cancel waits for the turn to wind down, and a provider that ignores the abort would hold the
      // sweep (and with it every other expired subagent) for as long as it hangs.
      MessageOrchestrator.cancel(record.chatId).catch((error) =>
        chatLogger.error(`[subAgentSweeper] could not stop ${record.chatId}:`, error)
      );
    }
    return expired.length;
  }

  static listSubAgents(parentChatId) {
    return listSubAgentsForParent(parentChatId);
  }
}
