// How full the context of a chat is. No provider says the size of a model's window in its answers, so it is a table.
//
// The limit is what a request may SEND, which is what `inputTokens` measures. OpenAI documents the whole window and
// takes the output out of it (GPT-5: 400K = 272K of input + 128K of output), so its rows are window minus output.
// A model that is not here has no limit to show: an unknown one is better than a made up one. That is always the case
// of a local server (Ollama, llama.cpp), whose window is whatever it was started with.
//
// Checked 2026-12-28: openai.com/index/introducing-gpt-5-for-developers, platform.claude.com/docs/en/models/overview,
// ai-gateway.vercel.sh/v1/models (Gemini, and the windows of GPT-5.1 and later).

const INPUT_LIMITS = [
  [/^gpt-5(\.[1-3])?(-|$)/, 272_000],
  [/^gpt-5\.4-(mini|nano)(-|$)/, 272_000],
  [/^gpt-5\.5(-|$)/, 872_000],
  [/^gpt-(5\.[46]|6|6\.[1-3])(-|$)/, 922_000],
  [/^gemini-2\.5-(pro|flash|flash-lite)(-\d+|-preview.*)?$/, 1_000_000],
  [/^gemini-3-(flash|pro)(-preview.*)?$/, 1_000_000],
  [/^gemini-3\.\d+-(pro|flash|flash-lite)(-preview.*)?$/, 1_000_000],
  [/^claude-(opus|sonnet|haiku)-4[-.]5(-|$)/, 200_000],
  [/^claude-(opus|sonnet)-4[-.][6-8](-|$)/, 1_000_000],
  [/^claude-(fable|mythos|opus|sonnet|haiku)-5([-.]|$)/, 1_000_000],
];

/**
 * @param {?string} model - as the provider names it, or `provider/model` as eve does
 * @returns {?number} the most input tokens one request may have, null when it is not known
 */
export function inputLimitOf(model) {
  const name = String(model ?? '')
    .split('/')
    .pop();
  return INPUT_LIMITS.find(([pattern]) => pattern.test(name))?.[1] ?? null;
}

/**
 * What the chat's last model request sent: every request sends the whole conversation, so that is how much context it
 * takes, unlike the totals, which add the same context once per request.
 * @param {Array<{model: ?string, input: number}>} requests - oldest first. One with no model is not a request of the
 *   conversation (eve: a context summary)
 * @returns {?{tokens: number, limit: ?number, model: string}} null when there was no request yet
 */
export function contextOf(requests) {
  const last = requests.findLast((request) => request.model && request.input > 0);
  return last ? { tokens: last.input, limit: inputLimitOf(last.model), model: last.model } : null;
}
