/**
 * Helpers for the card that asks the operator to decide (`ApprovalCard`).
 *
 * Two engines produce the requests it shows and they do not speak the same dialect: the legacy one
 * parks a tool call and times it out (`expiresAt`, `inputHash`, options `approve` / `deny`), eve
 * sends its own `options` (`approve` / `cancel`) and has neither expiry nor hash. The card renders
 * the request it is given and does not know which engine it came from; what differs is handled here.
 */

const LEGACY_OPTIONS = [
  { id: 'approve', label: 'Approve & execute' },
  { id: 'deny', label: 'Deny' },
];

/** A request that arms an aircraft is shown in red; a session limit or a question is not an alarm. */
export const isFlightApproval = (request) =>
  (request.kind ?? 'tool-approval') === 'tool-approval' && Boolean(request.action);

/**
 * Whether the operator may reply with freeform text (`{ requestId, text }`, no `optionId`).
 * Never true for a flight tool approval: those only accept explicit buttons (or "Do this instead…",
 * which still sends the rejection optionId).
 */
export const allowsFreeform = (request) =>
  Boolean(request) &&
  !isFlightApproval(request) &&
  (Boolean(request.allowFreeform) ||
    (request.kind === 'question' &&
      Array.isArray(request.options) &&
      request.options.length === 0));

/** What the operator can answer with. A request from before `options` existed gets the legacy pair. */
export const optionsOf = (request) => {
  if (Array.isArray(request?.options)) {
    if (request.options.length > 0) return request.options;
    if (allowsFreeform(request)) return [];
  }
  return LEGACY_OPTIONS;
};

/**
 * The first option is the affirmative one in every request the servers send (approve / continue);
 * the rest are ways to say no. For a pure freeform question with no options, `affirmative` is null.
 */
export const splitOptions = (request) => {
  const [affirmative = null, ...negatives] = optionsOf(request);
  return { affirmative, negatives };
};

/** eve names MCP tools `<server>__<tool>`; the operator reads the tool. */
export const displayToolName = (name) => (name ? name.split('__').pop() : null);

export const requestTitle = (request) =>
  displayToolName(request.toolName ?? request.action?.toolName) ??
  request.prompt ??
  'Waiting for your input';

/** Only requests that expire carry `expiresAt` (legacy). eve's wait for as long as the session lives. */
export const isTimed = (request) => Boolean(request.expiresAt);

export const secondsLeft = (expiresAt, now = Date.now()) =>
  Math.max(0, Math.floor((new Date(expiresAt).getTime() - now) / 1000));

export const formatCountdown = (seconds) =>
  `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, '0')}`;

/**
 * What the transcript says happened to a request, from what the server reports and what the operator
 * pressed. The server wins when the request never took (expired / invalid); otherwise the operator's
 * own answer, which is the only place a "do this instead" or freeform reply shows.
 * @returns {'approved' | 'rejected' | 'redirected' | 'answered' | 'expired' | 'invalid'}
 */
export const resolvedOutcome = (serverOutcome, answer) => {
  if (serverOutcome === 'expired' || serverOutcome === 'invalid') return serverOutcome;
  if (answer) {
    if (answer.optionId == null && answer.text) return 'answered';
    if (answer.optionId === 'approve') return 'approved';
    if (answer.optionId === 'deny' || answer.optionId === 'cancel') {
      return answer.text ? 'redirected' : 'rejected';
    }
    return answer.text ? 'redirected' : 'answered';
  }
  return serverOutcome === 'approved' ? 'approved' : 'rejected';
};

/** One line for the status under the messages while a turn is open. */
export const activityText = (activity) => {
  if (!activity) return null;
  if (activity.phase === 'planning')
    return `Working on ${displayToolName(activity.label) ?? 'a task'}…`;
  if (activity.phase === 'running') return 'Thinking…';
  return null;
};
