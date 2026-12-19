import Anthropic from '@anthropic-ai/sdk';
import {
  BaseLLMHandler,
  makeUsage,
  renderSubagentResult,
  splitToolImage,
  firstKeptImageIndex,
  OLD_IMAGE_PLACEHOLDER,
} from './baseLLMhandler.js';
import { SystemPrompts } from '../../agents/index.js';
import { chatLogger } from '../../../../common/logger.js';
import { LLMRequestTimeoutMs } from '../../../../config/config.js';

// Models: claude-opus-4-6, claude-haiku-4-5-20251001, claude-sonnet-4-5-20250929, etc.
class AnthropicHandler extends BaseLLMHandler {
  static CAPABILITY_MAP = {
    low: { model: 'claude-haiku-4-5-20251001' },
    medium: { model: 'claude-sonnet-4-6' },
    high: { model: 'claude-sonnet-4-6', maxTokens: 8192 },
  };

  constructor(apiKey, model = 'claude-haiku-4-5-20251001', systemPrompt = SystemPrompts.main) {
    super(apiKey, model, systemPrompt);
    if (!apiKey) {
      throw new Error('Anthropic API Key is required for AnthropicHandler.');
    }
  }

  async initialize() {
    this.client = new Anthropic({ apiKey: this.apiKey, timeout: LLMRequestTimeoutMs });
    this.initialized = true;
    chatLogger.info(`✓ Anthropic client initialized (model: ${this.model})`);
  }

  /**
   * Converts MCP tools to Anthropic's tool format.
   * Anthropic uses input_schema (JSON Schema) directly.
   */
  convertToolsForMCP(tools) {
    return tools.map((tool) => ({
      name: tool.name,
      description: tool.description,
      input_schema: tool.inputSchema,
    }));
  }

  /**
   * Converts conversation history to Anthropic messages format.
   * Anthropic requires alternating user/assistant messages.
   * System messages are handled via the 'system' parameter.
   */
  convertHistory(conversationHistory) {
    const messages = [];
    // Photos before this index stay as text only: see MAX_HISTORY_IMAGES.
    const firstKeptImageIdx = firstKeptImageIndex(conversationHistory);

    for (const [i, msg] of conversationHistory.entries()) {
      const item = msg.message || msg;
      const role = item.role;
      const type = item.type;

      // Skip system messages — handled via system parameter
      if (role === 'system') continue;

      // Map tool role to user with tool_result content
      if (role === 'tool') continue;

      // Normalized function_call from DB → Anthropic tool_use block (assistant role)
      if (type === 'function_call') {
        let input = {};
        try {
          input = typeof item.arguments === 'string' ? JSON.parse(item.arguments) : item.arguments || {};
        } catch {
          /* keep empty */
        }
        messages.push({
          role: 'assistant',
          content: [
            {
              type: 'tool_use',
              id: item.call_id,
              name: item.name,
              input,
            },
          ],
        });
        continue;
      }

      // Async subagent result → plain user message (no tool pair to close)
      if (type === 'subagent_result') {
        messages.push({ role: 'user', content: renderSubagentResult(item) });
        continue;
      }

      // Normalized function_call_output from DB → Anthropic tool_result block (user role)
      if (type === 'function_call_output') {
        messages.push({
          role: 'user',
          content: [this.convertToolOutput(item, { keepImage: i >= firstKeptImageIdx })],
        });
        continue;
      }

      // Text content (normalized or legacy)
      const content = item.content;
      const anthropicRole = role === 'assistant' ? 'assistant' : 'user';

      if (typeof content === 'string') {
        messages.push({ role: anthropicRole, content });
      } else if (Array.isArray(content)) {
        messages.push({ role: anthropicRole, content });
      }
    }

    return messages;
  }

  /**
   * Converts the new turn input (user message, or tool results + directive)
   * into Anthropic messages to append after the history.
   * Anthropic requires tool_result blocks and any accompanying text to share
   * ONE user message, so the directive rides along as a text block instead of
   * its own entry.
   */
  convertInputMessage(turnInput) {
    if (!turnInput) return [];

    if (turnInput.type === 'message') {
      return [{ role: 'user', content: turnInput.content }];
    }

    if (turnInput.type === 'subagent_result') {
      // Async subagent result → plain user message (no tool pair to close)
      return [{ role: 'user', content: renderSubagentResult(turnInput.message) }];
    }

    const toolOutputs = turnInput.type === 'tool_output' ? turnInput.items.filter((i) => i.type !== 'directive') : null;
    if (!toolOutputs || toolOutputs.length === 0) return [];

    const toolResultContent = toolOutputs.map((output) => this.convertToolOutput(output));

    const directive = turnInput.items.find((i) => i.type === 'directive');
    if (directive) {
      toolResultContent.push({ type: 'text', text: directive.content });
    }

    return [{ role: 'user', content: toolResultContent }];
  }

  /**
   * Converts a single tool execution result to Anthropic's tool_result block.
   * A photo (`image_data`) goes as an `image` block next to the text, never as base64
   * inside the text; with `keepImage: false` (an old photo of the history) it is dropped.
   */
  convertToolOutput(output, { keepImage = true } = {}) {
    const image = splitToolImage(output.output, keepImage ? undefined : OLD_IMAGE_PLACEHOLDER);
    if (!image) {
      return { type: 'tool_result', tool_use_id: output.call_id, content: output.output || '' };
    }
    const content = [{ type: 'text', text: image.text }];
    if (keepImage) {
      content.push({ type: 'image', source: { type: 'base64', media_type: image.mimeType, data: image.imageData } });
    }
    return { type: 'tool_result', tool_use_id: output.call_id, content };
  }

  /**
   * Parses Anthropic response into the normalized output array format
   * that the orchestrator expects (matching OpenAI's output structure).
   */
  _parseAnthropicResponse(response) {
    const output = [];

    for (const block of response.content) {
      if (block.type === 'tool_use') {
        chatLogger.info(`✓ Tool call request: ${block.name}`);
        output.push({
          type: 'function_call',
          name: block.name,
          arguments: JSON.stringify(block.input || {}),
          call_id: block.id,
        });
      } else if (block.type === 'text') {
        chatLogger.info(`✓ Response: ${block.text.substring(0, 30)}...`);
        output.push({
          type: 'text',
          content: block.text,
          role: 'assistant',
        });
      }
    }

    return output;
  }

  /**
   * Processes a message following the same interface as OpenAIHandler.
   * Returns { output: Array, responseId: string|null, model: string, status: string }
   */
  async processMessage(turnInput = null, tools = [], conversationHistory = [], options = {}) {
    if (!this.client) {
      throw new Error('Anthropic client not initialized');
    }

    const { instructions = null, allowedTools = null, agent = null } = options;

    const profile = this.resolveModelConfig(agent);
    const modelId = profile.model || this.model;
    const maxTokens = profile.maxTokens || 4096;

    // Build params
    const params = {
      model: modelId,
      max_tokens: maxTokens,
    };

    // System prompt (Anthropic uses a top-level 'system' param, not in messages)
    const systemText = instructions || this.systemPrompt;
    if (systemText) {
      params.system = systemText;
    }

    // Add tools if available
    if (tools.length > 0 && (!allowedTools || allowedTools.length > 0)) {
      params.tools = this.convertToolsForMCP(tools);
    }

    // Build messages: history + new turn input (tool results, directive, or user message)
    const messages = this.convertHistory(conversationHistory);
    messages.push(...this.convertInputMessage(turnInput));
    params.messages = messages;

    // Ensure we have at least one message
    if (!params.messages || params.messages.length === 0) {
      params.messages = [{ role: 'user', content: 'Continue.' }];
    }

    try {
      chatLogger.info(`→ Sending message to Anthropic (model: ${modelId})...`);

      const response = await this.client.messages.create(params, { signal: options.signal });

      // Check stop reason
      if (response.stop_reason === 'end_turn' || response.stop_reason === 'tool_use') {
        chatLogger.info(`Anthropic response stop_reason: ${response.stop_reason}`);
      } else if (response.stop_reason === 'max_tokens') {
        chatLogger.warn(`Anthropic response truncated (max_tokens reached)`);
      }

      const output = this._parseAnthropicResponse(response);

      return {
        output,
        responseId: response.id || null,
        model: response.model || modelId,
        status: 'completed',
        usage: this.normalizeUsage(response.usage),
      };
    } catch (error) {
      chatLogger.error('Error in Anthropic:', error);
      throw error;
    }
  }

  /**
   * Handles a tool call from Anthropic, matching the format
   * that processMessage expects as toolOutputs.
   */
  async handleToolCall(toolCall, toolExecutor) {
    chatLogger.info('Handling tool call:', JSON.stringify(toolCall, null, 2).substring(0, 30) + '...');
    try {
      const functionName = toolCall.name;
      const functionArgs = JSON.parse(toolCall.arguments);

      const result = await toolExecutor(functionName, functionArgs);
      chatLogger.info(`✓ Tool ${functionName} response:`, JSON.stringify(result, null, 2).substring(0, 30) + '...');

      return {
        type: 'function_call_output',
        call_id: toolCall.call_id,
        name: functionName,
        output: JSON.stringify(result),
      };
    } catch (error) {
      chatLogger.error('Error handling tool call:', error);
      return {
        type: 'function_call_output',
        call_id: toolCall.call_id,
        name: toolCall.name,
        output: JSON.stringify({ error: error.message }),
      };
    }
  }

  /**
   * Anthropic: usage = { input_tokens, output_tokens,
   * cache_read_input_tokens, cache_creation_input_tokens }.
   * Unlike OpenAI, cache tokens are reported ADDITIVELY — they are NOT part of
   * input_tokens — so the prompt total is input + cache_read + cache_creation.
   * There is no total_tokens field, we compute it.
   */
  normalizeUsage(rawUsage) {
    if (!rawUsage) return null;
    const n = (v) => (Number.isFinite(Number(v)) ? Number(v) : 0);
    const cacheRead = n(rawUsage.cache_read_input_tokens);
    const cacheWrite = n(rawUsage.cache_creation_input_tokens);
    const input = n(rawUsage.input_tokens) + cacheRead + cacheWrite;
    const output = n(rawUsage.output_tokens);
    return makeUsage({
      input,
      output,
      cached: cacheRead,
      total: input + output,
      raw: rawUsage,
    });
  }

  normalizeResponse(response) {
    const output = Array.isArray(response) ? response : response.output;

    return {
      provider: 'anthropic',
      content: output,
      model: response.model || this.model,
      responseId: response.responseId || null,
      usage: response.usage || null,
      raw: response,
    };
  }

  getProviderName() {
    return 'anthropic';
  }
}

export { AnthropicHandler };
