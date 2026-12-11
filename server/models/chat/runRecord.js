import { createHash } from 'node:crypto';
import { isConnectionError } from './mcpClient.js';

/**
 * Which system prompt a request ran with: the first 12 hex of its sha256. Hashes the text the chat
 * actually SENT (the one stored in the conversation, which wins over a later edit of the .md), so
 * two runs of the same agent name over different prompts do not look alike. Null when there is none.
 * @param {?string} systemInstructions
 * @returns {?string}
 */
export function promptHashOf(systemInstructions) {
  if (!systemInstructions) return null;
  return createHash('sha256').update(systemInstructions).digest('hex').slice(0, 12);
}

/**
 * What kind of failure a tool call was, for counting them: `cancelled` (Stop / deadline), `timeout`
 * (the SDK's -32001), `connection` (the link to the tool server), else `tool`.
 */
export function classifyToolError(error, signal = null) {
  if (signal?.aborted || error?.name === 'AbortError') return 'cancelled';
  if (error?.code === -32001 || /timed out/i.test(String(error?.message ?? ''))) return 'timeout';
  if (isConnectionError(error)) return 'connection';
  return 'tool';
}

/** Text of an MCP tool result that came back flagged `isError`. */
export const toolResultError = (result) => {
  if (!result?.isError) return null;
  const text = Array.isArray(result.content) ? result.content.find((c) => typeof c?.text === 'string')?.text : null;
  return text ?? 'tool reported an error';
};
