import { MessageOrchestrator } from '../models/chat/chat.js';
import { EveOrchestrator } from '../models/chat/eveOrchestrator.js';
import { ChatHistoryManager } from '../models/chat/chatHistoryManager.js';
import { SubAgentManager } from '../models/chat/subAgentManager.js';
import { agents, setAgentForChat, describeUserAgents } from '../models/chat/agents/index.js';
import { logger } from '../common/logger.js';
import { EveAgents, EveDefaultAgent, EveEnable } from '../config/config.js';

export class chatController {
  static initializeLLMProvider(provider, apiKey, options = {}) {
    MessageOrchestrator.initializeLLMProvider(provider, apiKey, options);
  }

  /**
   * Which orchestrator a chat runs on. Defaults to 'legacy' (MessageOrchestrator)
   * unless the chat's metadata explicitly opted into 'eve' at creation
   * (see `createChat`). A chat with no row yet (new chatId) is 'legacy'.
   * @param {string} chatId
   * @returns {Promise<'legacy'|'eve'>}
   */
  static async _resolveEngine(chatId) {
    if (!chatId) return 'legacy';
    const metadata = await ChatHistoryManager.getChatMetadata(chatId);
    return metadata.engine === 'eve' ? 'eve' : 'legacy';
  }

  static async sendMessage(req, res) {
    const { message, chatId } = req.body;
    const effectiveChatId = chatId || 'default_http'; // Default for HTTP requests

    if (!message) {
      return res.status(400).json({ error: 'Message is required.' });
    }

    const engine = await chatController._resolveEngine(effectiveChatId);
    if (engine === 'eve') {
      try {
        const result = await EveOrchestrator.processMessage(effectiveChatId, message);
        return res.json(result);
      } catch (error) {
        logger.error('Error in chatController.sendMessage (eve):', error);
        return res.status(500).json({ error: error.message || 'Failed to get eve response.' });
      }
    }

    if (!MessageOrchestrator.isReady()) {
      // 503, not 500: nothing broke in this request, the service is not up (yet): a client may retry.
      logger.error('LLM Provider not initialized.');
      return res.status(503).json({ error: 'AI service not ready.', status: MessageOrchestrator.status() });
    }

    try {
      const aiResponse = await MessageOrchestrator.processMessage(effectiveChatId, message);
      res.json({ ...aiResponse });
    } catch (error) {
      logger.error('Error in chatController.sendMessage:', error);
      res.status(500).json({ error: error.message || 'Failed to get AI response.' });
    }
  }

  static async processMessage(data) {
    logger.debug('Processing message with data:', data);
    const { chatId, message } = data;

    let effectiveChatId = chatId;

    // If no chatId provided, create a new chat on the server
    if (!chatId) {
      const newChat = await MessageOrchestrator.createChat();
      effectiveChatId = newChat.id;
      logger.info(`Created new chat for message: ${effectiveChatId}`);
    }

    const engine = await chatController._resolveEngine(effectiveChatId);
    if (engine === 'eve') {
      const result = await EveOrchestrator.processMessage(effectiveChatId, message);
      return { ...result, chatId: effectiveChatId };
    }

    // Process message and return result with chatId
    const result = await MessageOrchestrator.processMessage(effectiveChatId, message);
    return { ...result, chatId: effectiveChatId };
  }

  /**
   * Answers pending tool approvals. Called from the WS inbound router.
   *
   * `responderPrincipalId` is recorded, not trusted: authorising WHO may approve
   * belongs to auth middleware, which this codebase does not have on the socket
   * yet — until it does, treat the value as an audit hint, not a permission.
   */
  static async respondToApproval({ chatId, responses, responderPrincipalId = null }) {
    // eve owns the approval of its chats: the answer goes to eve, not to ChatToolApproval. The
    // operator is not recorded there (the GCS has no users), `responderPrincipalId` is a hint.
    if ((await chatController._resolveEngine(chatId)) === 'eve') {
      return EveOrchestrator.respondToInput(chatId, responses);
    }
    return MessageOrchestrator.respondToApproval(chatId, responses, { responderPrincipalId });
  }

  static async getPendingApprovals(req, res) {
    const { chatId } = req.params;
    try {
      const engine = await chatController._resolveEngine(chatId);
      const requests =
        engine === 'eve'
          ? await EveOrchestrator.getPendingApprovals(chatId)
          : await MessageOrchestrator.getPendingApprovals(chatId);
      res.json({ requests });
    } catch (error) {
      logger.error('Error in chatController.getPendingApprovals:', error);
      res.status(500).json({ error: error.message || 'Failed to load pending approvals.' });
    }
  }

  static async cancelMessage(req, res) {
    const { chatId } = req.params;
    try {
      const engine = await chatController._resolveEngine(chatId);
      const result = await (engine === 'eve' ? EveOrchestrator : MessageOrchestrator).cancel(chatId);
      // Eve confirms termination over the durable stream; the HTTP response only
      // acknowledges that its cancellation request was accepted.
      return res.json({ chatId, ...result });
    } catch (error) {
      logger.error('Error cancelling chat processing:', error);
      return res.status(500).json({ error: error.message || 'Failed to stop processing.' });
    }
  }

  static async getChatHistory(req, res) {
    const { chatId } = req.params;
    const { limit, before } = req.query;

    try {
      await EveOrchestrator.resumeChat(chatId);
      const { messages: history, hasMore } = await MessageOrchestrator.getHistory(chatId, {
        limit: limit ? parseInt(limit, 10) : undefined,
        before: before || null,
      });

      // Transform history to client format, excluding system messages
      const messages = history
        .filter((msg) => msg.message?.role !== 'system' && msg.from !== 'system')
        .map((msg) => ({
          from: msg.from,
          message: msg.message,
          timestamp: msg.timestamp || new Date().toISOString(),
        }));

      res.json({ chatId, messages, count: messages.length, hasMore });
    } catch (error) {
      logger.error('Error getting chat history:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static listAgents(_req, res) {
    res.json(describeUserAgents());
  }

  static async listChats(_req, res) {
    try {
      const chats = await MessageOrchestrator.listChats();
      res.json({ chats });
    } catch (error) {
      logger.error('Error listing chats:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static async createChat(req, res) {
    const { name, agentProfile, engine, agent } = req.body;

    if (engine && engine !== 'eve') {
      return res.status(400).json({ error: `Invalid engine '${engine}'. Only 'eve' is a valid opt-in.` });
    }
    if (engine === 'eve' && !EveEnable) {
      return res.status(400).json({ error: 'The eve engine is disabled (set EVE_ENABLE=true to allow it).' });
    }
    // Which eve agent talks. Only the ones configured: eve cannot list them, the registry is ours.
    const eveAgent = agent ?? EveDefaultAgent;
    if (engine === 'eve' && !EveAgents[eveAgent]) {
      return res.status(400).json({
        error: `Unknown eve agent '${eveAgent}'. Configured: ${Object.keys(EveAgents).join(', ')}.`,
      });
    }

    try {
      const chat = await MessageOrchestrator.createChat(name, engine === 'eve' ? { engine: 'eve', eveAgent } : {});
      if (agentProfile) {
        if (engine === 'eve') {
          logger.warn(`Ignoring agentProfile '${agentProfile}' for eve chat ${chat.id}: eve has no agent profiles.`);
        } else {
          logger.info(`Setting agent profile '${agentProfile}' for chat ${chat.id}`);
          if (!Object.keys(agents).includes(agentProfile)) {
            return res.status(400).json({ error: `Invalid agentProfile '${agentProfile}'.` });
          }
          await setAgentForChat(chat.id, agentProfile);
        }
      }
      res.status(201).json(chat);
    } catch (error) {
      logger.error('Error creating chat:', error);
      res.status(500).json({ error: error.message });
    }
  }

  /**
   * GET /api/chat/chats/:chatId/usage
   * Token usage at three levels: `requests` (one entry per LLM call — the raw
   * numbers), `turns` (one per user message) and `totals` (whole chat).
   * Query: ?detail=totals | turns | full (default). Use a narrower detail on
   * long chats, where `requests` can be hundreds of entries.
   */
  static async getChatUsage(req, res) {
    const { chatId } = req.params;
    const { detail = 'full' } = req.query;

    try {
      const { totals, turns, requests } = await MessageOrchestrator.getUsage(chatId);
      res.json({
        chatId,
        totals,
        turnCount: turns.length,
        requestCount: requests.length,
        ...(detail === 'totals' ? {} : { turns }),
        ...(detail === 'full' ? { requests } : {}),
      });
    } catch (error) {
      logger.error('Error getting chat usage:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static async deleteChat(req, res) {
    const { chatId } = req.params;
    const { hard } = req.query;

    try {
      await MessageOrchestrator.deleteChat(chatId, hard === 'true');
      res.json({ success: true, chatId });
    } catch (error) {
      logger.error('Error deleting chat:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static async renameChat(req, res) {
    const { chatId } = req.params;
    const { name } = req.body;

    if (!name) {
      return res.status(400).json({ error: 'Name is required.' });
    }

    try {
      const success = await MessageOrchestrator.renameChat(chatId, name);
      if (success) {
        res.json({ success: true, chatId, name });
      } else {
        res.status(400).json({ error: 'Could not rename chat. Database may be disabled.' });
      }
    } catch (error) {
      logger.error('Error renaming chat:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static async forkChat(req, res) {
    const { chatId } = req.params;
    const { messageTimestamp, name } = req.body;

    if (!messageTimestamp) {
      return res.status(400).json({ error: 'messageTimestamp is required.' });
    }

    try {
      const newChat = await MessageOrchestrator.forkChat(chatId, messageTimestamp, name);
      res.status(201).json(newChat);
    } catch (error) {
      logger.error('Error forking chat:', error);
      res.status(500).json({ error: error.message });
    }
  }
  static async createSubAgent(req, res) {
    const { parentChatId, agentType, userMessage, contextInstructions, contextParams, parentToolName } = req.body;
    if (!parentChatId || !agentType || !userMessage || !parentToolName) {
      return res.status(400).json({ error: 'parentChatId, agentType, userMessage and parentToolName are required.' });
    }
    try {
      const result = await SubAgentManager.createSubAgent({
        parentChatId,
        agentType,
        userMessage,
        contextInstructions,
        contextParams,
        parentToolName,
      });
      res.status(201).json(result);
    } catch (error) {
      logger.error('Error in chatController.createSubAgent:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static async injectSubAgentResponse(req, res) {
    const { toolName, status, description, payload } = req.body;
    const { chatId } = req.params;
    if (!chatId) {
      return res.status(400).json({ error: 'chatId is required.' });
    }
    try {
      const result = await SubAgentManager.injectSubAgentResponse({
        chatId,
        toolName,
        status,
        description,
        payload,
      });
      res.json(result);
    } catch (error) {
      logger.error('Error in chatController.injectSubAgentResponse:', error);
      res.status(error.statusCode || 500).json({ error: error.message });
    }
  }

  static async getSubAgentsStatus(req, res) {
    const { parentChatId } = req.params;
    try {
      const subagents = [
        ...SubAgentManager.listSubAgents(parentChatId),
        ...(await EveOrchestrator.listChildSessions(parentChatId)),
      ];
      res.json({ subagents });
    } catch (error) {
      logger.error('Error in chatController.getSubAgentsStatus:', error);
      res.status(500).json({ error: error.message });
    }
  }

  static async testMcpTool(req, res) {
    const { toolName, toolArgs } = req.body;

    if (!toolName) {
      return res.status(400).json({ error: 'toolName is required.' });
    }

    try {
      const result = await MessageOrchestrator.testMcpTool(toolName, toolArgs ?? {});
      res.json({ toolName, toolArgs: toolArgs ?? {}, result });
    } catch (error) {
      logger.error('Error in chatController.testMcpTool:', error);
      res.status(500).json({ error: error.message });
    }
  }
}
