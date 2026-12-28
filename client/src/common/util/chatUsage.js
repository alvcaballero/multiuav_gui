// What a chat spent in tokens, as `GET /api/chat/chats/:chatId/usage` reports it. `input` always includes `cached`,
// whatever the provider. Pure on purpose (but for the fetch): the client has no test runner, so this is tested from
// server/test/client/test-chat-usage-client.js.

const compact = new Intl.NumberFormat('en', { notation: 'compact', maximumSignificantDigits: 3 });

/** 950 → "950", 5685 → "5.69K", 2679902 → "2.68M". */
export const formatTokens = (count) => compact.format(count ?? 0);

/** The share of the input that was read from the provider's cache, 0–100. */
export const cachedPercent = ({ input, cached }) =>
  input > 0 ? Math.round((cached / input) * 100) : 0;

/** From here on the context is shown as a warning. */
const CONTEXT_WARNING_PERCENT = 80;

/** How full the context is; `percent` is null when the limit of the model is not known. */
const summarizeContext = (context) => {
  if (!context) return null;
  const { tokens, limit } = context;
  const percent = limit ? Math.round((tokens / limit) * 100) : null;
  const warning = percent !== null && percent >= CONTEXT_WARNING_PERCENT;
  return { tokens, limit, percent, warning };
};

/**
 * The model of an eve chat, as the agent label shows it: 'openai/gpt-5.1' → 'eve · openai · gpt-5.1'.
 * eve says which model runs only when it runs, so a chat with no request yet is just 'eve'. Only the first slash
 * separates: the name of a local model may have its own.
 * @param {?string} model - `provider/model`
 */
export const eveModelLabel = (model) =>
  ['eve', model?.replace('/', ' · ')].filter(Boolean).join(' · ');

/**
 * What the usage chip and its popover show.
 * @param {{totals: object, subagents?: object, turns?: Array<object>} | null} usage - the endpoint's answer
 * @returns {?object} null when nothing was recorded (a new chat, or one from before usage was stored).
 *   `total` and `requests` include the subagents; `input`, `output`, `context` and `turns` are the chat's own.
 */
export const summarizeUsage = (usage) => {
  if (!usage) return null;
  const { totals, subagents, turns = [] } = usage;
  const total = totals.total + (subagents?.total ?? 0);
  if (total === 0) return null;

  return {
    total,
    requests: totals.requests + (subagents?.requests ?? 0),
    input: totals.input,
    cachedPercent: cachedPercent(totals),
    output: totals.output,
    reasoning: totals.reasoning,
    subagents: subagents?.total > 0 ? { total: subagents.total, chats: subagents.chats } : null,
    context: summarizeContext(usage.context),
    model: usage.context?.model ?? null, // the one that answered last
    // Numbered in the order they ran, shown newest first.
    turns: turns.map((turn, index) => ({ ...turn, number: index + 1 })).reverse(),
  };
};

export const fetchChatUsage = async (chatId) => {
  const response = await fetch(`/api/chat/chats/${encodeURIComponent(chatId)}/usage?detail=turns`);
  if (!response.ok) throw new Error(`Failed to load the token usage (${response.status})`);
  return response.json();
};
