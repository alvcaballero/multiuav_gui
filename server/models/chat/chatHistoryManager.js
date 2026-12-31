import sequelize from '../../common/sequelize.js';
import { Op } from 'sequelize';
import { chatLogger } from '../../common/logger.js';
import { projectMessage } from './messageProjection.js';

const TOOL_ITEM_TYPES = new Set(['function_call', 'tool_call', 'function_call_output']);

/** A tool call or its result: the items a provider needs to find in pairs when it replays the history. */
export const isToolItem = (message) => TOOL_ITEM_TYPES.has(message?.type);

export class ChatHistoryManager {
  /** The delegated brief exists only in Eve. One reader per chat and a stable marker make replay safe. */
  static async saveEveChildBrief(chatId, content) {
    if (typeof content !== 'string') return;
    const messageData = { role: 'user', type: 'text', content };
    const where = { chatId, responseId: 'eve-child-brief' };
    if (await sequelize.models.ChatMessage.findOne({ where })) return;
    // A single relay owns this chat. Avoid findOrCreate's SQLite transaction while the parent writes.
    await sequelize.models.ChatMessage.create({
      chatId,
      responseId: 'eve-child-brief',
      from: 'user',
      role: 'user',
      type: 'text',
      content,
      messageData,
      timestamp: new Date(),
    });
  }

  /**
   * Records the token usage of ONE LLM request.
   *
   * Never throws: token accounting must not be able to break a conversation.
   * Failures are logged and swallowed (addMessage does the same for text, not for tool items).
   *
   * @param {object} entry
   * @param {string} entry.chatId
   * @param {string} entry.turnId - Groups every request of one user turn
   * @param {object|null} entry.usage - Canonical usage from handler.normalizeUsage()
   * @param {string} [entry.responseId]
   * @param {string} [entry.provider]
   * @param {string} [entry.model]
   * @param {string} [entry.agent]
   * @param {string} [entry.phase] - 'initial' | 'tool_loop'
   * @param {number} [entry.iteration]
   * @param {string} [entry.promptHash] - which system prompt ran it (see `promptHashOf`)
   * @param {number} [entry.latencyMs] - wall time of the provider request
   * @param {boolean} [entry.once] - skip it when the chat already has a row with this `responseId`: for a source
   *   that can replay (the eve relay). Not a unique index: the caller must be the chat's only writer
   */
  static async recordUsage({
    chatId,
    turnId,
    usage,
    responseId = null,
    provider = null,
    model = null,
    agent = null,
    phase = null,
    iteration = 0,
    promptHash = null,
    latencyMs = null,
    once = false,
  }) {
    // A provider that reports no usage still has a latency worth keeping.
    if (!usage && latencyMs == null) return null;
    try {
      if (once && responseId) {
        const existing = await sequelize.models.ChatUsage.findOne({ where: { chatId, responseId } });
        if (existing) return existing;
      }
      const row = await sequelize.models.ChatUsage.create({
        chatId,
        turnId,
        responseId,
        provider,
        model,
        agent,
        phase,
        iteration,
        promptHash,
        latencyMs: latencyMs == null ? null : Math.round(latencyMs),
        inputTokens: usage?.input,
        cachedTokens: usage?.cached,
        outputTokens: usage?.output,
        reasoningTokens: usage?.reasoning,
        totalTokens: usage?.total,
        raw: usage?.raw ?? null,
        timestamp: new Date(),
      });
      chatLogger.debug(
        `[usage] chat=${chatId} turn=${turnId} it=${iteration} ${phase} | ` +
          `in=${usage?.input} (cached=${usage?.cached}) out=${usage?.output} (reasoning=${usage?.reasoning}) ` +
          `total=${usage?.total} latency=${latencyMs ?? '-'}ms`
      );
      return row;
    } catch (error) {
      chatLogger.error('Error recording token usage:', error);
      return null;
    }
  }

  /**
   * Records how ONE tool call ended. Never throws, like `recordUsage`: measuring must not break a turn.
   * @param {object} entry - `ChatToolRun` columns
   */
  static async recordToolRun({
    chatId,
    turnId = null,
    callId = null,
    toolName,
    status,
    durationMs = null,
    errorType = null,
    errorMessage = null,
  }) {
    try {
      return await sequelize.models.ChatToolRun.create({
        chatId,
        turnId,
        callId,
        toolName,
        status,
        durationMs: durationMs == null ? null : Math.round(durationMs),
        errorType,
        errorMessage: errorMessage ? String(errorMessage).slice(0, 2000) : null,
        timestamp: new Date(),
      });
    } catch (error) {
      chatLogger.error('Error recording tool run:', error);
      return null;
    }
  }

  /**
   * Marks a plan with the LLM run that made it (`MissionPlan.provenance`), so runs can be compared
   * across prompt changes: a Mission reaches it through `planId`. Never throws.
   * @param {number} planId
   * @param {string} chatId - the chat whose tool call saved the plan
   * @returns {Promise<?object>} what was stamped, null when there is nothing to say
   */
  static async stampPlanProvenance(planId, chatId) {
    try {
      const info = await this.getLatestRunInfo(chatId);
      if (!info || !Number.isInteger(Number(planId))) return null;
      const [updated] = await sequelize.models.MissionPlan.update({ provenance: info }, { where: { id: Number(planId) } });
      return updated ? info : null;
    } catch (error) {
      chatLogger.error('Error stamping plan provenance:', error);
      return null;
    }
  }

  /**
   * What the LLM run that is producing a plan used: the newest request of a chat. Called when the plan
   * is saved, so it is the request whose tool call made it.
   * @returns {Promise<?{chatId: string, turnId: string, agent: ?string, promptHash: ?string}>}
   */
  static async getLatestRunInfo(chatId) {
    try {
      const row = await sequelize.models.ChatUsage.findOne({
        where: { chatId },
        order: [['id', 'DESC']],
        raw: true,
      });
      if (!row) return null;
      return { chatId, turnId: row.turnId, agent: row.agent, promptHash: row.promptHash };
    } catch (error) {
      chatLogger.error('Error reading the latest run info:', error);
      return null;
    }
  }

  /**
   * Token usage for a chat at three levels of detail:
   *  - requests: ONE ENTRY PER LLM CALL. This is the raw truth, everything else
   *    is derived from it. Watch `input` climb across a turn — that is the
   *    conversation context being re-sent on every tool loop iteration.
   *  - turns: one entry per user message (a turn spans up to 25 requests).
   *  - totals: the whole chat.
   * @param {string} chatId
   *  - tools: ONE ENTRY PER TOOL CALL (duration, status, kind of error), to tell a slow tool from a
   *    slow provider. `latencyMs` of the requests is the provider's wall time only.
   * @returns {Promise<{totals: object, turns: Array, requests: Array, tools: Array}>}
   */
  static async getUsageForChat(chatId) {
    const empty = { input: 0, cached: 0, output: 0, reasoning: 0, total: 0, requests: 0, latencyMs: 0 };
    try {
      const rows = await sequelize.models.ChatUsage.findAll({
        where: { chatId },
        order: [['timestamp', 'ASC']],
        raw: true,
      });
      const toolRows = await sequelize.models.ChatToolRun.findAll({
        where: { chatId },
        order: [['timestamp', 'ASC']],
        raw: true,
      });

      const totals = { ...empty };
      const byTurn = new Map();
      const requests = [];

      for (const r of rows) {
        const add = (acc) => {
          acc.input += r.inputTokens || 0;
          acc.cached += r.cachedTokens || 0;
          acc.output += r.outputTokens || 0;
          acc.reasoning += r.reasoningTokens || 0;
          acc.total += r.totalTokens || 0;
          acc.requests += 1;
          acc.latencyMs += r.latencyMs || 0;
        };
        add(totals);
        if (!byTurn.has(r.turnId)) {
          byTurn.set(r.turnId, {
            turnId: r.turnId,
            model: r.model,
            agent: r.agent,
            promptHash: r.promptHash,
            startedAt: r.timestamp,
            ...empty,
          });
        }
        add(byTurn.get(r.turnId));

        requests.push({
          turnId: r.turnId,
          phase: r.phase,
          iteration: r.iteration,
          provider: r.provider,
          model: r.model,
          agent: r.agent,
          promptHash: r.promptHash,
          responseId: r.responseId,
          input: r.inputTokens || 0,
          cached: r.cachedTokens || 0,
          output: r.outputTokens || 0,
          reasoning: r.reasoningTokens || 0,
          total: r.totalTokens || 0,
          latencyMs: r.latencyMs,
          timestamp: r.timestamp,
        });
      }

      const tools = toolRows.map((t) => ({
        turnId: t.turnId,
        callId: t.callId,
        name: t.toolName,
        status: t.status,
        durationMs: t.durationMs,
        errorType: t.errorType,
        errorMessage: t.errorMessage,
        timestamp: t.timestamp,
      }));

      return { totals, turns: [...byTurn.values()], requests, tools };
    } catch (error) {
      chatLogger.error('Error reading token usage:', error);
      return { totals: { ...empty }, turns: [], requests: [], tools: [] };
    }
  }

  /**
   * What the subagents of a chat spent, at any depth, added up. A subagent is a chat of its own, so none of this is
   * in `getUsageForChat(chatId)`. A soft-deleted subagent still counts: its tokens were spent.
   * @param {string} chatId
   * @returns {Promise<{chats: number, input: number, cached: number, output: number, reasoning: number, total: number, requests: number}>}
   *   `chats`: how many subagents there are, those with no recorded usage included
   */
  static async getSubagentUsage(chatId) {
    const usage = { chats: 0, input: 0, cached: 0, output: 0, reasoning: 0, total: 0, requests: 0 };
    try {
      // Not `raw`: sqlite would hand `metadata` over as unparsed text.
      const chats = await sequelize.models.Chat.findAll({ attributes: ['id', 'metadata'] });
      const childrenOf = new Map();
      for (const { id, metadata } of chats) {
        const parent = metadata?.parentChatId;
        if (parent) childrenOf.set(parent, [...(childrenOf.get(parent) ?? []), id]);
      }

      // A Set is walked in insertion order, additions included: this visits the whole tree, each chat once.
      const family = new Set([chatId]);
      for (const id of family) (childrenOf.get(id) ?? []).forEach((child) => family.add(child));
      family.delete(chatId);
      if (family.size === 0) return usage;

      const rows = await sequelize.models.ChatUsage.findAll({
        attributes: ['inputTokens', 'cachedTokens', 'outputTokens', 'reasoningTokens', 'totalTokens'],
        where: { chatId: [...family] },
        raw: true,
      });
      usage.chats = family.size;
      for (const r of rows) {
        usage.input += r.inputTokens || 0;
        usage.cached += r.cachedTokens || 0;
        usage.output += r.outputTokens || 0;
        usage.reasoning += r.reasoningTokens || 0;
        usage.total += r.totalTokens || 0;
        usage.requests += 1;
      }
      return usage;
    } catch (error) {
      chatLogger.error('Error reading the token usage of the subagents:', error);
      return usage;
    }
  }

  /**
   * Creates a chat item and persists to database
   * @param {string} chatId - Chat identifier
   * @param {string} from - Message sender ('user', 'assistant', 'system')
   * @param {object} message - Message content object
   * @param {string} responseId - Optional OpenAI response ID for assistant messages
   * @returns {Promise<object>} The created chat item
   */
  static async addMessage(chatId, from, message, responseId = null) {
    const chatItem = {
      chatId,
      from,
      timestamp: new Date().toISOString(),
      message,
      responseId,
    };

    try {
      await this.saveMessage(chatId, chatItem);
    } catch (error) {
      chatLogger.error('Error persisting message:', error);
      // A tool call or its result that is shown but not stored leaves the history with a call that
      // has no answer (or an answer with no call) after a restart, and providers reject that. For
      // those the turn fails; plain text is only lost from the transcript, the turn can go on.
      if (isToolItem(message)) throw error;
    }

    return chatItem;
  }

  /**
   * Get or create a chat conversation
   * @param {string} chatId - Chat identifier
   * @param {object} metadata - Optional metadata
   * @returns {Promise<object>} Chat record
   */
  static async getOrCreateChat(chatId, metadata = {}) {
    // No implicit transaction: independent parent/child readers share SQLite's connection.
    // The primary key still resolves concurrent creation through findCreateFind's unique retry.
    const [chat, created] = await sequelize.models.Chat.findCreateFind({
      where: { id: chatId },
      defaults: {
        id: chatId,
        name: metadata.name || null,
        metadata: metadata,
        status: 'active',
        createdAt: new Date(),
        updatedAt: new Date(),
      },
    });

    if (created) {
      chatLogger.info(`Created new chat: ${chatId}`);
    }

    return chat;
  }

  /**
   * Create a new chat with server-generated UUID
   * @param {string} name - Optional chat name
   * @param {Object} metadata - Optional initial metadata
   * @returns {Promise<object>} Created chat record
   */
  static async createChat(name = null, metadata = {}) {
    const chatId = `chat_${Date.now()}_${Math.random().toString(36).substring(2, 9)}`;
    const now = new Date();

    const chat = await sequelize.models.Chat.create({
      id: chatId,
      name: name,
      metadata,
      status: 'active',
      createdAt: now,
      updatedAt: now,
    });

    chatLogger.info(`Created new chat with server ID: ${chatId}`);
    return chat;
  }

  /**
   * Get all chats with optional filters
   * @param {object} options - Filter options
   * @returns {Promise<Array>} List of chats
   */
  static async getAllChats({ status = 'active', limit = 400 } = {}) {
    const where = {};
    if (status) where.status = status;

    return await sequelize.models.Chat.findAll({
      where,
      order: [['updatedAt', 'DESC']],
      limit,
      attributes: ['id', 'name', 'status', 'createdAt', 'updatedAt', 'metadata'],
    });
  }

  /**
   * Update chat metadata
   * @param {string} chatId - Chat identifier
   * @param {object} updates - Fields to update
   * @returns {Promise<object|null>} Updated chat or null
   */
  static async updateChat(chatId, updates) {
    const chat = await sequelize.models.Chat.findByPk(chatId);
    if (!chat) return null;

    if (updates.name !== undefined) chat.name = updates.name;
    if (updates.status) chat.status = updates.status;
    if (updates.metadata) chat.metadata = { ...chat.metadata, ...updates.metadata };
    chat.updatedAt = new Date();

    await chat.save();
    return chat;
  }

  /**
   * Delete a chat
   * @param {string} chatId - Chat identifier
   * @param {boolean} hardDelete - If true, permanently delete; otherwise soft delete
   */
  static async deleteChat(chatId, hardDelete = false) {
    if (hardDelete) {
      await sequelize.models.ChatMessage.destroy({ where: { chatId } });
      await sequelize.models.ChatUsage.destroy({ where: { chatId } });
      await sequelize.models.ChatToolRun.destroy({ where: { chatId } });
      // No FK from the approvals: left behind they would keep a pending row the sweeper resumes into
      // a chat that no longer exists. `ChatInputAudit` stays on purpose: it is the record of who
      // decided what, and it outlives the conversation.
      await sequelize.models.ChatToolApproval.destroy({ where: { chatId } });
      await sequelize.models.Chat.destroy({ where: { id: chatId } });
    } else {
      await this.updateChat(chatId, { status: 'deleted' });
    }
    chatLogger.info(`Chat deleted: ${chatId}, hard: ${hardDelete}`);
  }

  /**
   * Save a single message to the database
   * @param {string} chatId - Chat identifier
   * @param {object} messageItem - Message object with from, timestamp, message
   * @returns {Promise<object>} Saved message record
   */
  static async saveMessage(chatId, messageItem) {
    try {
      await this.getOrCreateChat(chatId);

      const { from, timestamp, message } = messageItem;

      // role/type/content are DERIVED from messageData — never authored here.
      const { role, type, content } = projectMessage(message);

      const dbMessage = await sequelize.models.ChatMessage.create({
        chatId,
        role: role,
        from: from,
        type: type,
        content: content,
        messageData: message,
        status: message.status || 'completed',
        timestamp: timestamp ? new Date(timestamp) : new Date(),
        responseId: messageItem.responseId || null,
      });

      await sequelize.models.Chat.update({ updatedAt: new Date() }, { where: { id: chatId } });

      return dbMessage;
    } catch (error) {
      chatLogger.error('Error saving message:', error);
      throw error;
    }
  }

  /**
   * Load conversation history from database
   * @param {string} chatId - Chat identifier
   * @param {object} options - Pagination options
   * @param {number} options.limit - Max rows to return
   * @param {number} options.offset - Rows to skip (ignored when `before` is set)
   * @param {boolean} options.all - Include hidden messages (true) or only visible ones (false)
   * @param {string|null} options.before - ISO timestamp cursor; only messages strictly older than this are returned
   * @param {'ASC'|'DESC'} options.order - DB sort order. Result is always returned chronologically ascending regardless.
   * @returns {Promise<Array>} Array of messages in internal format, oldest first
   */
  static async loadHistory(chatId, { limit = 100, offset = 0, all = false, before = null, order = 'ASC' } = {}) {
    const where = { chatId };
    if (!all) where.hidden = false;
    if (before) where.timestamp = { [Op.lt]: new Date(before) };

    const messages = await sequelize.models.ChatMessage.findAll({
      where,
      order: [['timestamp', order]],
      limit,
      offset,
    });

    // DB may be queried newest-first (for "most recent N" / "N before cursor"
    // pagination) but callers always get chronological order back.
    const ordered = order === 'DESC' ? messages.slice().reverse() : messages;

    return ordered.map((msg) => ({
      chatId: msg.chatId,
      from: msg.from,
      timestamp: msg.timestamp.toISOString(),
      message: msg.messageData || { role: msg.role, content: msg.content },
    }));
  }

  /**
   * Message count of several chats in one query: the history list asks for hundreds at once.
   * @param {string[]} chatIds
   * @returns {Promise<Map<string, number>>} A chat without messages is not in the map
   */
  static async getMessageCounts(chatIds) {
    const rows = await sequelize.models.ChatMessage.count({ where: { chatId: chatIds }, group: ['chatId'] });
    return new Map(rows.map(({ chatId, count }) => [chatId, count]));
  }

  /**
   * Returns a persistence adapter for LLM session management.
   * Decouples handlers from ChatHistoryManager's concrete implementation.
   * @returns {Object} Adapter with { getSessionId, setSessionId, clearSession }
   */
  static getSessionPersistence() {
    return {
      getSessionId: (chatId) => this.getSessionId(chatId),
      setSessionId: (chatId, sessionId) => this.setSessionId(chatId, sessionId),
      clearSession: (chatId) => this.clearSession(chatId),
    };
  }

  /**
   * Get the provider session ID for a chat (e.g., OpenAI conversation ID)
   * @param {string} chatId - Chat identifier (internal app ID)
   * @returns {Promise<string|null>} Provider session ID or null
   */
  static async getSessionId(chatId) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      return chat?.metadata?.sessionId || null;
    } catch (error) {
      chatLogger.error('Error getting session ID:', error);
      return null;
    }
  }

  /**
   * Get the full metadata object for a chat.
   * @param {string} chatId - Chat identifier
   * @returns {Promise<object>} Metadata object (empty object if not found)
   */
  static async getChatMetadata(chatId) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      return chat?.metadata || {};
    } catch (error) {
      chatLogger.error('Error getting chat metadata:', error);
      return {};
    }
  }

  /**
   * Set the provider session ID for a chat
   * @param {string} chatId - Chat identifier (internal app ID)
   * @param {string} sessionId - Provider session ID
   */
  static async setSessionId(chatId, sessionId) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      if (chat) {
        const metadata = { ...(chat.metadata || {}), sessionId, sessionCreatedAt: new Date().toISOString() };
        chat.metadata = metadata;
        chat.changed('metadata', true);
        chat.updatedAt = new Date();
        await chat.save();
        chatLogger.info(`Set session ID for chat ${chatId}: ${sessionId.substring(0, 20)}...`);
      } else {
        chatLogger.warn(`Chat ${chatId} not found when setting sessionId`);
      }
    } catch (error) {
      chatLogger.error('Error setting session ID:', error);
      throw error;
    }
  }

  /**
   * Update the chat's metadata including response ID, provider and model
   * @param {string} chatId - Chat identifier
   * @param {object} updates - Object with responseId, provider, model
   */
  static async updateChatMetadata(chatId, { responseId, provider, model }) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      if (chat) {
        const metadata = { ...(chat.metadata || {}) };

        if (responseId !== undefined) {
          metadata.lastResponseId = responseId;
          metadata.lastResponseAt = new Date().toISOString();
        }

        if (provider !== undefined) metadata.provider = provider;
        if (model !== undefined) metadata.model = model;

        chat.metadata = metadata;
        chat.changed('metadata', true);
        chat.updatedAt = new Date();
        await chat.save();

        const logRespId = responseId ? responseId.substring(0, 20) + '...' : 'null';
        chatLogger.debug(
          `Updated chat ${chatId} metadata: responseId=${logRespId}, provider=${provider}, model=${model}`
        );
      }
    } catch (error) {
      chatLogger.error('Error updating chat metadata:', error);
    }
  }

  /**
   * Clear the provider session (forces creation of new session on next message)
   * @param {string} chatId - Chat identifier
   */
  static async clearSession(chatId) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      if (chat) {
        const metadata = { ...(chat.metadata || {}), sessionId: null, lastResponseId: null };
        chat.metadata = metadata;
        chat.changed('metadata', true);
        await chat.save();
        chatLogger.info(`Session cleared for chat ${chatId}`);
      }
    } catch (error) {
      chatLogger.error('Error clearing session:', error);
    }
  }

  /**
   * Set the allowed tools for a chat (persists in metadata for consistency)
   * @param {string} chatId - Chat identifier
   * @param {Array<string>|null} allowedTools - List of allowed tool names (null = all tools allowed)
   */
  static async setAllowedTools(chatId, allowedTools) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      if (chat) {
        const metadata = { ...(chat.metadata || {}), allowedTools };
        chat.metadata = metadata;
        chat.changed('metadata', true);
        chat.updatedAt = new Date();
        await chat.save();
        chatLogger.info(`Set allowedTools for chat ${chatId}: ${allowedTools ? allowedTools.join(', ') : 'all'}`);
      } else {
        chatLogger.warn(`Chat ${chatId} not found when setting allowedTools`);
      }
    } catch (error) {
      chatLogger.error('Error setting allowedTools:', error);
      throw error;
    }
  }

  /**
   * Get the allowed tools for a chat from metadata
   * @param {string} chatId - Chat identifier
   * @returns {Promise<Array<string>|null>} List of allowed tool names or null (all allowed)
   */
  static async getAllowedTools(chatId) {
    try {
      const chat = await sequelize.models.Chat.findByPk(chatId);
      return chat?.metadata?.allowedTools;
    } catch (error) {
      chatLogger.error('Error getting allowedTools:', error);
      return undefined;
    }
  }

  /**
   * Fork a conversation up to (and including) a specific message timestamp.
   * Creates a new chat and copies all messages up to that point.
   * @param {string} sourceChatId - Source chat identifier
   * @param {string} upToTimestamp - ISO timestamp of the last message to include
   * @param {string} name - Optional name for the new chat
   * @returns {Promise<object>} New chat record
   */
  static async forkChat(sourceChatId, upToTimestamp, name = null) {
    const newChatId = `chat_${Date.now()}_${Math.random().toString(36).substring(2, 9)}`;
    const now = new Date();

    const sourceChat = await sequelize.models.Chat.findByPk(sourceChatId);
    const sourceMetadata = sourceChat?.metadata || {};

    // Create the new chat
    const newChat = await sequelize.models.Chat.create({
      id: newChatId,
      name: name || null,
      metadata: {
        ...sourceMetadata,
        sessionId: null,
        lastResponseId: null,
        forkedFrom: sourceChatId,
        forkedAt: now.toISOString(),
      },
      status: 'active',
      createdAt: now,
      updatedAt: now,
    });

    // Load messages from source up to and including the target timestamp
    const cutoff = new Date(upToTimestamp);
    const messages = await sequelize.models.ChatMessage.findAll({
      where: {
        chatId: sourceChatId,
      },
      order: [['timestamp', 'ASC']],
    });

    const messagesToCopy = messages.filter((m) => new Date(m.timestamp) <= cutoff);

    if (messagesToCopy.length > 0) {
      const copies = messagesToCopy.map((m) => ({
        chatId: newChatId,
        role: m.role,
        from: m.from,
        type: m.type,
        content: m.content,
        messageData: m.messageData,
        status: m.status,
        timestamp: m.timestamp,
        responseId: null, // no heredar session IDs del proveedor LLM
      }));

      await sequelize.models.ChatMessage.bulkCreate(copies);
      await sequelize.models.Chat.update({ updatedAt: now }, { where: { id: newChatId } });
    }

    chatLogger.info(`Forked chat ${sourceChatId} → ${newChatId} (${messagesToCopy.length} messages copied)`);
    return newChat;
  }

  /**
   * Check whether a chat record exists (and is active) in the database.
   * @param {string} chatId - Chat identifier
   * @returns {Promise<boolean>}
   */
  static async chatExists(chatId) {
    try {
      const chat = await sequelize.models.Chat.findOne({
        where: { id: chatId, status: 'active' },
        attributes: ['id'],
      });
      return chat !== null;
    } catch (error) {
      chatLogger.error('Error checking chat existence:', error);
      return false;
    }
  }

  /**
   * Replace the last tool_result message for a specific tool name in a chat.
   * Used to inject the real mission plan result in place of the placeholder
   * returned by the MCP tool handler.
   * @param {string} chatId - Chat identifier
   * @param {string} toolName - Name of the tool whose last result will be replaced
   * @param {object} newMessageData - New messageData object to store
   * @param {string} newContent - New summarized content (≤500 chars)
   * @returns {Promise<boolean>} true if a message was found and updated
   */
  /**
   * @deprecated UNUSED since subagent results moved to append-only delivery.
   * Kept for reference only; do not call it for new async-result flows.
   *
   * Subagent answers now arrive as `subagent_result` messages appended to the
   * history (see SubAgentManager.injectSubAgentResponse), which removes the need
   * to rewrite the past at all. This method anchored on `toolName` via findLast
   * and hid EVERY message after the match, so two subagents in flight would
   * clobber each other's results — the append path has no such failure mode.
   *
   * Hides the last tool_result for a given tool name AND its paired function_call,
   * then re-inserts both at the end of the history with the corrected output.
   * Hidden messages remain in DB for the UI but are excluded from LLM history.
   *
   * Moving both messages to the end ensures the LLM sees a coherent
   * function_call → function_call_output pair regardless of how many messages
   * were interleaved between the original call and the async result.
   *
   * @param {string} chatId      - Chat identifier
   * @param {string} toolName    - Tool name to search (e.g. 'request_mission_plan')
   * @param {string} newOutput   - New value for messageData.output (JSON string)
   * @param {string} newContent  - Summarized content (≤500 chars) for the DB content column
   * @returns {Promise<boolean>} true if the original tool_result was found and hidden
   */
  static async hideAndReplaceToolResult(chatId, toolName, newOutput, newContent) {
    // Load all tool_result rows for this chat and filter in JS to avoid
    // SQLite JSON-column LIKE quirks (key order, spacing, dialect differences).
    const candidates = await sequelize.models.ChatMessage.findAll({
      where: { chatId, type: 'tool_result' },
      order: [['timestamp', 'DESC']],
    });

    const originalToolResult = candidates.find((m) => {
      const data = m.messageData;
      if (!data) return false;
      if (typeof data === 'object') return data.name === toolName;
      if (typeof data === 'string') {
        try {
          return JSON.parse(data).name === toolName;
        } catch {
          return false;
        }
      }
      return false;
    });

    if (!originalToolResult) {
      chatLogger.warn(`[hideAndReplaceToolResult] No tool_result found for tool "${toolName}" in chat ${chatId}`);
      return false;
    }

    // hidden all messages after the original tool_result to prevent the LLM confused
    await sequelize.models.ChatMessage.update(
      { hidden: true },
      {
        where: {
          chatId,
          timestamp: {
            [Op.gt]: originalToolResult.timestamp,
          },
        },
      }
    );
    chatLogger.info(
      `[hideAndReplaceToolResult] Hidden ${candidates.length - 1} messages after original tool_result for "${toolName}" in chat ${chatId}`
    );

    // Extract call_id from the placeholder tool_result to find its paired function_call
    const originalData =
      typeof originalToolResult.messageData === 'object'
        ? originalToolResult.messageData
        : JSON.parse(originalToolResult.messageData);
    const callId = originalData.call_id;

    // ── Hide the originalToolResult tool_result placeholder ────────────────────────────
    originalToolResult.hidden = true;
    originalToolResult.changed('hidden', true);
    await originalToolResult.save();
    chatLogger.info(
      `[hideAndReplaceToolResult] Hidden original tool_result for "${toolName}" in chat ${chatId} (id: ${originalToolResult.id})`
    );

    // ── Find and hide the paired function_call (tool_call) ───────────────────
    // It may have other messages between it and the tool_result (e.g. text
    // responses from the LLM before it dispatched the tool). We hide it so the
    // LLM does not see a dangling call without a result, then re-insert a copy
    // at the end paired with the new tool_result.
    let originalToolCall = null;
    if (callId) {
      const toolCallCandidates = await sequelize.models.ChatMessage.findAll({
        where: { chatId, type: 'tool_call' },
        order: [['timestamp', 'DESC']],
      });

      originalToolCall = toolCallCandidates.find((m) => {
        const data =
          typeof m.messageData === 'object'
            ? m.messageData
            : (() => {
                try {
                  return JSON.parse(m.messageData);
                } catch {
                  return null;
                }
              })();
        return data && (data.call_id === callId || data.id === callId);
      });

      if (originalToolCall) {
        originalToolCall.hidden = true;
        originalToolCall.changed('hidden', true);
        await originalToolCall.save();
        chatLogger.info(
          `[hideAndReplaceToolResult] Hidden original tool_call for "${toolName}" in chat ${chatId} (id: ${originalToolCall.id})`
        );
      } else {
        chatLogger.warn(
          `[hideAndReplaceToolResult] No tool_call found with call_id "${callId}" for tool "${toolName}" in chat ${chatId}`
        );
      }
    }

    const now = new Date();

    // ── Re-insert the function_call at the end (1 ms before the result) ──────
    if (originalToolCall) {
      const toolCallData =
        typeof originalToolCall.messageData === 'object'
          ? originalToolCall.messageData
          : JSON.parse(originalToolCall.messageData);

      await sequelize.models.ChatMessage.create({
        chatId,
        role: originalToolCall.role,
        from: originalToolCall.from,
        type: originalToolCall.type,
        content: originalToolCall.content,
        messageData: toolCallData,
        status: 'completed',
        timestamp: new Date(now.getTime() - 1),
        responseId: originalToolCall.responseId,
        hidden: false,
      });
      chatLogger.info(`[hideAndReplaceToolResult] Re-inserted tool_call for "${toolName}" at end of chat ${chatId}`);
    }

    // ── Insert the new tool_result with the real output ───────────────────────
    const newMessageData = { ...originalData, output: newOutput };

    await sequelize.models.ChatMessage.create({
      chatId,
      role: originalToolResult.role,
      from: originalToolResult.from,
      type: originalToolResult.type,
      content: typeof newContent === 'string' ? newContent.slice(0, 500) : newContent,
      messageData: newMessageData,
      status: 'completed',
      timestamp: now,
      responseId: originalToolResult.responseId,
      hidden: false,
    });

    await sequelize.models.Chat.update({ updatedAt: new Date() }, { where: { id: chatId } });
    chatLogger.info(`[hideAndReplaceToolResult] Inserted replacement tool_result for "${toolName}" in chat ${chatId}`);
    return true;
  }
}
