// https://medium.com/google-cloud/model-context-protocol-mcp-with-google-gemini-llm-a-deep-dive-full-code-ea16e3fac9a3

import { Client } from '@modelcontextprotocol/sdk/client/index.js';
import { StdioClientTransport } from '@modelcontextprotocol/sdk/client/stdio.js';
import { StreamableHTTPClientTransport } from '@modelcontextprotocol/sdk/client/streamableHttp.js';
import { SSEClientTransport } from '@modelcontextprotocol/sdk/client/sse.js';
import { logger, chatLogger } from '../../../common/logger.js';

import { MCPconfig, MCPToolTimeoutMs } from '../../../config/config.js';

/** What the chat can say about its tool server: `ready` has tools, `degraded` is trying to come back, `failed` gave up. */
export const MCP_STATE = Object.freeze({ READY: 'ready', DEGRADED: 'degraded', FAILED: 'failed' });

const CONNECTION_CODES = new Set(['ECONNREFUSED', 'ECONNRESET', 'EPIPE']);
const CONNECTION_MESSAGES = [
  'ECONNREFUSED',
  'ECONNRESET',
  'EPIPE',
  'Connection closed',
  'socket hang up',
  'No valid session ID',
];

/**
 * Did the CALL fail because the link to the tool server is gone? Deliberately narrow: a tool that
 * answers "session not found" about a chat session, or the SDK's own request timeout (-32001), is
 * an answer, not a dead link, and a retry would run the tool twice.
 */
export function isConnectionError(error) {
  if (CONNECTION_CODES.has(error?.code) || CONNECTION_CODES.has(error?.cause?.code)) return true;
  const message = String(error?.message ?? '');
  return CONNECTION_MESSAGES.some((fragment) => message.includes(fragment));
}

class MCPclient {
  constructor() {
    this.transport = null;
    this.tools = [];
    this.isConnected = false;
    this.client = null;
    this.reconnectAttempts = 0;
    this.maxReconnectAttempts = 5;
    this.reconnectDelay = 2000; // 2 seconds initial
    this.isReconnecting = false;
  }

  async connectStdio() {
    this.transport = new StdioClientTransport({
      command: 'npx',
      args: ['-y', 'tsx', '/home/grvc/work/px4/llm_planner_gcs/mcp_server/src/index.ts', 'stdio'],
    });
  }
  async connectHttp() {
    logger.info('Connecting via HTTP to', MCPconfig.url);
    this.transport = new StreamableHTTPClientTransport(new URL(MCPconfig.url));
  }
  async connectSSE() {
    this.transport = new SSEClientTransport(new URL(MCPconfig.url));
  }

  async connect() {
    logger.info('Connecting to MCP server using', MCPconfig, 'transport...');

    try {
      // Clean up previous client if exists
      if (this.client) {
        try {
          await this.client.close();
        } catch {
          // Ignore errors when closing
        }
      }

      switch (MCPconfig.transport) {
        case 'stdio':
          await this.connectStdio();
          break;
        case 'http':
          await this.connectHttp();
          break;
        case 'sse':
          await this.connectSSE();
          break;
        default:
          throw new Error(`Unknown transport: ${MCPconfig.transport}`);
      }

      if (this.transport == null) {
        throw new Error('Transport not initialized');
      }

      this.client = new Client(
        {
          name: 'muav-mcp-client',
          version: '1.0.0',
        },
        {
          capabilities: {
            tools: {},
          },
        }
      );

      await this.client.connect(this.transport);

      this.isConnected = true;
      this.reconnectAttempts = 0; // Reset attempts on successful connection
      await this.loadTools();

      chatLogger.info('✓ Connected to MCP server');
      chatLogger.info(`✓ ${this.tools.length} tools loaded`);

      return true;
    } catch (error) {
      chatLogger.error('Error connecting to MCP server:', error);
      this.isConnected = false;
      throw error;
    }
  }

  async loadTools() {
    if (!this.client) {
      throw new Error('MCP client not initialized');
    }
    try {
      const response = await this.client.listTools();
      this.tools = response.tools || [];
    } catch (error) {
      chatLogger.error('Error loading MCP tools:', error);
      this.tools = [];
    }
  }

  getTools() {
    return this.tools;
  }

  /**
   * Gets tools in OpenAI compatible format
   * @returns {Array} Array of tools in OpenAI format
   */
  getToolsForOpenAI() {
    return this.tools.map((tool) => ({
      type: 'function',
      function: {
        name: tool.name,
        description: tool.description || '',
        parameters: tool.inputSchema || {
          type: 'object',
          properties: {},
        },
      },
    }));
  }
  /**
   * Gets tools in Gemini compatible format
   * @returns {Array} Array of tools in Gemini format
   */
  getToolsForGemini() {
    return this.tools.map((tool) => ({
      type: 'function',
      function: {
        name: tool.name,
        description: tool.description || '',
        parameters: tool.inputSchema || {
          type: 'object',
          properties: {},
        },
      },
    }));
  }

  /**
   * Gets tools in Anthropic compatible format
   * @returns {Array} Array of tools in Anthropic format
   */
  getToolsForAnthropic() {
    return this.tools.map((tool) => ({
      name: tool.name,
      description: tool.description || '',
      input_schema: tool.inputSchema || {
        type: 'object',
        properties: {},
      },
    }));
  }

  async listPrompts() {
    return await this.client.listPrompts();
  }

  async listResources() {
    return await this.client.listResources();
  }

  /**
   * Attempts to reconnect to MCP server with exponential backoff
   */
  async reconnect() {
    if (this.isReconnecting) {
      chatLogger.info('⏳ Reconnection attempt already in progress...');
      return;
    }

    if (this.reconnectAttempts >= this.maxReconnectAttempts) {
      chatLogger.error('❌ Maximum reconnection attempts reached');
      return false;
    }

    this.isReconnecting = true;
    this.reconnectAttempts++;

    const delay = this.reconnectDelay * Math.pow(2, this.reconnectAttempts - 1);

    chatLogger.info(`🔄 Reconnection attempt ${this.reconnectAttempts}/${this.maxReconnectAttempts} in ${delay}ms...`);

    await new Promise((resolve) => setTimeout(resolve, delay));

    try {
      await this.connect();
      chatLogger.info('✓ Successfully reconnected to MCP server');
      this.isReconnecting = false;
      return true;
    } catch (error) {
      chatLogger.error(`❌ Reconnection attempt ${this.reconnectAttempts} failed:`, error.message);
      this.isReconnecting = false;

      // Try to reconnect recursively if max not reached
      if (this.reconnectAttempts < this.maxReconnectAttempts) {
        return await this.reconnect();
      }

      return false;
    }
  }

  /**
   * Closes the connection to the MCP server
   */
  async disconnect() {
    if (this.client) {
      await this.client.close();
      this.isConnected = false;
      chatLogger.info('✓ Disconnected from MCP server');
    }
  }

  /**
   * Executes a tool from the MCP server
   * @param {string} toolName - Tool name
   * @param {Object} args - Arguments for the tool
   * @returns {Promise<any>} Execution result
   */
  async executeTool(toolName, args = {}, { signal, attempt = 0, retry = true } = {}) {
    signal?.throwIfAborted();
    if (!this.client || !this.isConnected) {
      chatLogger.warn('⚠️  MCP client not connected, attempting to reconnect...');
      const reconnected = await this.reconnect();
      if (!reconnected) {
        throw new Error('MCP client not connected and could not reconnect');
      }
    }

    const tool = this.tools.find((t) => t.name === toolName);
    if (!tool) throw new Error(`Tool not found: ${toolName}`);

    try {
      signal?.throwIfAborted();
      chatLogger.info(`→ Executing MCP tool: ${toolName}`);
      //chatLogger.debug(`  Arguments:`, args);

      const result = await this.client.callTool(
        {
          name: toolName,
          arguments: args,
        },
        undefined,
        { signal, timeout: MCPToolTimeoutMs }
      );

      chatLogger.info(`✓ Tool executed: ${toolName}`);
      return result;
    } catch (error) {
      signal?.throwIfAborted();
      chatLogger.error(`Error executing tool ${toolName}:`, error);

      if (isConnectionError(error)) {
        chatLogger.warn('⚠️  MCP server disconnection detected, attempting to reconnect...');
        this.isConnected = false;

        // ONE retry per call. `connect()` resets the reconnect counter on success, so the counter
        // alone never stops a server that accepts the connection and drops the call. `retry: false`
        // is for tools that move an aircraft: the connection may have died AFTER the server ran it.
        const reconnected = await this.reconnect();
        if (reconnected && retry && attempt < 1) {
          chatLogger.info('🔄 Retrying tool execution after reconnection...');
          return await this.executeTool(toolName, args, { signal, attempt: attempt + 1, retry });
        }
      }

      throw error;
    }
  }

  /**
   * Checks if the client is connected
   * @returns {boolean}
   */
  isReady() {
    return this.isConnected && this.tools.length > 0;
  }

  /** `ready` | `degraded` (down, still retrying) | `failed` (retries spent, until `recover()`). */
  get state() {
    if (this.isReady()) return MCP_STATE.READY;
    if (this.isReconnecting || this.reconnectAttempts < this.maxReconnectAttempts) return MCP_STATE.DEGRADED;
    return MCP_STATE.FAILED;
  }

  /**
   * First connection at boot: a server that is not up yet is retried with the usual backoff instead
   * of being logged once and forgotten (the chat then ran without tools until a restart).
   */
  async connectWithRetry() {
    try {
      return await this.connect();
    } catch (error) {
      chatLogger.warn(`MCP server not reachable (${error.message}); retrying in the background`);
      return this.reconnect();
    }
  }

  /**
   * Called when a turn starts and the tools are not there: gives a `failed` client a new round of
   * attempts, in the background (the turn does not wait for it).
   */
  recover() {
    if (this.isReady() || this.isReconnecting) return;
    if (this.state === MCP_STATE.FAILED) this.resetReconnectAttempts();
    this.reconnect().catch((error) => chatLogger.error('MCP recovery failed:', error.message));
  }

  async getPrompt(name, args) {
    const prompt = await this.client.getPrompt({ name, arguments: args });
    if (!prompt) throw new Error(`Prompt not found: ${name}`);
    return prompt;
  }

  async readResource(uri) {
    const resource = await this.client.readResource({ uri });
    if (!resource) throw new Error(`Resource not found: ${uri}`);
    return resource;
  }

  /**
   * Checks connection health by attempting to list tools
   * @returns {Promise<boolean>} true if connection is active
   */
  async checkConnection() {
    if (!this.client || !this.isConnected) {
      return false;
    }

    try {
      await this.client.listTools();
      return true;
    } catch (error) {
      chatLogger.warn('⚠️  Connection check failed:', error.message);
      this.isConnected = false;
      return false;
    }
  }

  /**
   * Resets the reconnection attempts counter
   * Useful when you want to force new attempts after reaching the maximum
   */
  resetReconnectAttempts() {
    this.reconnectAttempts = 0;
    chatLogger.info('🔄 Reconnection attempts counter reset');
  }

  formatTools() {}
}
export { MCPclient };
