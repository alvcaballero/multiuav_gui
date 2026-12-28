import { MessageOrchestrator } from '../models/chat/legacy/chat.js';
import { EveOrchestrator } from '../models/chat/eve/eveOrchestrator.js';
import { chatEngines } from '../models/chat/chatEngines.js';
import { SubAgentManager } from '../models/chat/legacy/subAgentManager.js';
import { setAgentForChat } from '../models/chat/agents/index.js';
import { chatAgents, ChatAgentError } from '../models/chat/chatAgentRegistry.js';
import { logger } from '../common/logger.js';

export class chatController {
  static initializeLLMProvider(provider, apiKey, options = {}) {
    MessageOrchestrator.initializeLLMProvider(provider, apiKey, options);
  }

  // Which engine runs a chat is `chatEngines.engineOf(chatId)` (models/chat/chatEngines.js): the handlers below ask
  // it and talk to the engine through its port, none of them knows which one it got.

  static async sendMessage(req, res) {
    const { message, chatId } = req.body;
    const effectiveChatId = chatId || 'default_http'; // Default for HTTP requests

    if (!message) {
      return res.status(400).json({ error: 'Message is required.' });
    }

    let engine;
    try {
      engine = await chatEngines.engineOf(effectiveChatId);
      if (!engine.isReady()) {
        // 503, not 500: nothing broke in this request, the service is not up (yet): a client may retry.
        logger.error(`The ${engine.name} engine is not ready.`);
        return res.status(503).json({ error: 'AI service not ready.', status: engine.status() });
      }
      const aiResponse = await engine.processMessage(effectiveChatId, message);
      return res.json({ ...aiResponse });
    } catch (error) {
      logger.error(`Error in chatController.sendMessage (${engine?.name}):`, error);
      return res.status(500).json({ error: error.message || 'Failed to get a response.' });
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

    const engine = await chatEngines.engineOf(effectiveChatId);
    const result = await engine.processMessage(effectiveChatId, message);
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
    // Where the answer goes is the engine's business: legacy resolves its own ChatToolApproval, eve owns the
    // approval of its chats and records no operator (the GCS has no users).
    const engine = await chatEngines.engineOf(chatId);
    return engine.respondToInput(chatId, responses, { responderPrincipalId });
  }

  static async getPendingApprovals(req, res) {
    const { chatId } = req.params;
    try {
      const engine = await chatEngines.engineOf(chatId);
      res.json({ requests: await engine.getPendingApprovals(chatId) });
    } catch (error) {
      logger.error('Error in chatController.getPendingApprovals:', error);
      res.status(500).json({ error: error.message || 'Failed to load pending approvals.' });
    }
  }

  static async cancelMessage(req, res) {
    const { chatId } = req.params;
    try {
      const engine = await chatEngines.engineOf(chatId);
      const result = await engine.cancel(chatId);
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
    const catalog = chatAgents.describe();
    // The registry is only config; which model a legacy profile runs on is known by the handler of the provider.
    const agents = catalog.agents.map((agent) => ({
      ...agent,
      model: agent.engine === 'legacy' ? MessageOrchestrator.getLLMModel(agent.name) : null,
    }));
    res.json({ ...catalog, agents });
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

    // The registry decides which engine runs the agent that was asked for, and refuses what does not exist
    // (an unknown agent, an engine that is off): see chatAgentRegistry.choose for the rules.
    let choice;
    try {
      choice = chatAgents.choose({ engine, agent, agentProfile });
    } catch (error) {
      if (error instanceof ChatAgentError) return res.status(error.status).json({ error: error.message });
      throw error;
    }

    try {
      const chat = await MessageOrchestrator.createChat(
        name,
        choice.engine === 'eve' ? { engine: 'eve', eveAgent: choice.name } : {}
      );
      if (choice.engine === 'eve') {
        if (agentProfile) {
          logger.warn(`Ignoring agentProfile '${agentProfile}' for eve chat ${chat.id}: eve has no agent profiles.`);
        }
      } else if (choice.name) {
        logger.info(`Setting agent profile '${choice.name}' for chat ${chat.id}`);
        await setAgentForChat(chat.id, choice.name);
        // createChat answered before the profile was stored
        chat.agent = choice.name;
        chat.model = MessageOrchestrator.getLLMModel(choice.name);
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
   * `subagents` is what its subagents spent, which `totals` does NOT include;
   * `context` is what its last request sent and the most its model takes
   * (`limit`, null when unknown); null when there was no request yet;
   * `tools` is one entry per tool call (duration, status, kind of error).
   * Query: ?detail=totals | turns | full (default, the only one with `requests`
   * and `tools`). Use a narrower detail on long chats, where those can be
   * hundreds of entries.
   */
  static async getChatUsage(req, res) {
    const { chatId } = req.params;
    const { detail = 'full' } = req.query;

    try {
      const { totals, turns, requests, tools, subagents, context } = await MessageOrchestrator.getUsage(chatId);
      res.json({
        chatId,
        totals,
        subagents,
        context,
        turnCount: turns.length,
        requestCount: requests.length,
        ...(detail === 'totals' ? {} : { turns }),
        ...(detail === 'full' ? { requests, tools } : {}),
      });
    } catch (error) {
      logger.error('Error getting chat usage:', error);
      res.status(500).json({ error: error.message });
    }
  }

  /**
   * GET /api/chat/chats/:chatId/status
   * How the last turn of an eve chat is going or how it ended (`EveOrchestrator.getTurnStatus`). 501 for a
   * chat whose engine does not report it (legacy: its end shows up in the history).
   */
  static async getChatStatus(req, res) {
    const { chatId } = req.params;
    try {
      const engine = await chatEngines.engineOf(chatId);
      if (!engine.getTurnStatus) {
        return res.status(501).json({ error: `The ${engine.name} engine does not report the status of a turn.` });
      }
      return res.json({ chatId, engine: engine.name, ...(await engine.getTurnStatus(chatId)) });
    } catch (error) {
      logger.error('Error getting chat status:', error);
      return res.status(500).json({ error: error.message });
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
