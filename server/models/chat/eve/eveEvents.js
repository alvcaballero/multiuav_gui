/**
 * Pure state machine over an eve session's event stream. No I/O: `reduceEvent(state, event)`
 * returns the next state plus the effects the caller must perform (persist an item, tell the
 * client, write the audit). `EveRelay` owns everything with side effects.
 *
 * eve's stream is a durable log of facts, not a request/response: a turn is a SPAN of facts, and it
 * can pause in the middle for a human. A turn ends on `turn.settled` (its `outcome` says how);
 * `turn.paused` parks it on the interactions it names (approvals, questions). Sub-work (a subagent,
 * a long tool) is a `task.*` inside a running turn, never a pause.
 *
 * Shapes are eve 1.21's session stream v27 (`eve/dist/src/protocol/session-events/families/*.d.ts`).
 * A reader sees each fact with `meta.position {line, index}`: there are no event ids any more.
 */

export const TURN_PHASE = Object.freeze({
  IDLE: 'idle', // no turn open: facts seen now belong to a turn that already ended
  RUNNING: 'running',
  AWAITING_INPUT: 'awaiting_input', // parked on a human; the reader stops here
  COMPLETED: 'completed',
  FAILED: 'failed',
  CANCELLED: 'cancelled',
});

const TURN_END_PHASES = new Set([TURN_PHASE.COMPLETED, TURN_PHASE.FAILED, TURN_PHASE.CANCELLED]);

/** `turn.settled.outcome` → the phase it leaves the turn in. */
const TURN_OUTCOME_PHASE = {
  completed: TURN_PHASE.COMPLETED,
  failed: TURN_PHASE.FAILED,
  cancelled: TURN_PHASE.CANCELLED,
};

/**
 * Progress records: previews of a value a later fact completes (text and tool-input deltas, partial
 * tool output). Only make the stream long; never change what the operator sees as a message.
 */
export const NOISE_EVENTS = new Set(['content.delta', 'call.input', 'call.progress']);

/** The option ids eve gives every approval (`APPROVE_OPTION_ID` / `DENY_OPTION_ID`). */
export const APPROVE_OPTION_ID = 'approve';
export const DENY_OPTION_ID = 'deny';

/**
 * @typedef {object} EveTurnState
 * @property {string} phase - one of TURN_PHASE
 * @property {?{text: string, phase: string}} lastMessage - the last text part of the turn, the
 *   fallback answer when the turn names no reply part
 * @property {Record<string, string>} replies - partId → text of the turn's `phase:"reply"` text parts
 * @property {Array<object>} pending - open interactions, normalised (see normalizeInteraction)
 * @property {Record<string, string>} tasks - active tasks, taskId → name
 * @property {Record<string, {name: string, input: *}>} calls - visible calls not settled yet
 * @property {string[]} hiddenCalls - callIds of calls the operator does not need to see (skill loads)
 * @property {Record<string, string>} approvalCalls - callId → interactionId of the calls that asked a human
 * @property {?{runId: string, modelId: string, startedAt: ?string}} modelRun - the model run in progress: what
 *   `usage.recorded` does not say about the tokens it reports
 * @property {?string} error - why the turn failed, null while it runs or when it ended well
 * @property {boolean} settled - the turn (or the session) ended: nothing more to read until something is sent
 */

/** @returns {EveTurnState} */
export const initialTurnState = (overrides = {}) => ({
  phase: TURN_PHASE.IDLE,
  lastMessage: null,
  replies: {},
  pending: [],
  tasks: {},
  calls: {},
  hiddenCalls: [],
  approvalCalls: {},
  modelRun: null,
  error: null,
  settled: false,
  ...overrides,
});

/** Where a fact sits in the stream, as the id the audit keeps (`line:index`). */
export const positionId = (event) => {
  const position = event.meta?.position;
  return position ? `${position.line}:${position.index}` : null;
};

/** What the operator can answer with, as the UI renders it. */
const normalizeOptions = (options) =>
  (options ?? []).map(({ id, label, description, style }) => ({ id, label: label ?? id, description, style }));

/**
 * eve's `interaction.opened` → the InputRequest the client already renders for the legacy engine
 * (`toolApprovalStore.toInputRequest`). `requestId` is eve's `interactionId`: the GCS speaks of
 * requests, `eveClient` translates on the way back. No `expiresAt` and no `inputHash` (eve has
 * neither). An approval of a call becomes `tool-approval`; the tool and its input come from the
 * call this session asked for, or from `origin.call` when the request is relayed from a child.
 *
 * @param {object} data - the `interaction.opened` payload
 * @param {Record<string, {name: string, input: *}>} [calls] - the calls this turn has seen
 */
export const normalizeInteraction = (data, calls = {}) => {
  const request = data.request ?? {};
  const relayed = data.origin?.call ?? null;
  const callId = relayed?.callId ?? data.subject?.callId ?? null;
  const known = data.subject?.callId ? calls[data.subject.callId] : null;
  const toolName = relayed?.name ?? known?.name ?? null;
  const action =
    callId && toolName
      ? { kind: 'tool-call', callId, toolName, input: (relayed ? relayed.input : known?.input) ?? null }
      : null;

  return {
    requestId: data.interactionId,
    kind: request.kind === 'approval' && action ? 'tool-approval' : (request.kind ?? 'question'),
    source: 'eve',
    title: request.title ?? null,
    prompt: request.prompt ?? null,
    display: request.display ?? null,
    allowFreeform: Boolean(request.allowFreeform),
    options: normalizeOptions(request.options),
    toolName: action?.toolName ?? null,
    action,
    taskId: data.subject?.taskId ?? null,
    origin: data.origin ? { sessionId: data.origin.sessionId, interactionId: data.origin.interactionId } : null,
  };
};

/**
 * eve's `interaction.settled` → the audit vocabulary (`AUDIT_OUTCOMES`), which is also what the
 * client is told. `accepted` is not "approved" on its own: an approval is accepted with whichever
 * option was picked, so the option decides. `withdrawn` is free text sent while it was open
 * (`superseded-by-message`): it approves nothing.
 */
export const toAuditOutcome = (outcome, response = null) => {
  switch (outcome) {
    case 'accepted':
      return response?.optionId === DENY_OPTION_ID ? 'denied' : 'approved';
    case 'declined':
      return 'denied';
    case 'withdrawn':
      return 'ignored';
    case 'interrupted':
    case 'abandoned':
      return 'cancelled';
    case 'expired':
      return 'expired';
    case 'invalid':
    case 'failed':
      return 'invalid';
    default:
      return null;
  }
};

const withPhase = (state, phase, effects) => {
  if (state.phase === phase) return { state, effects };
  return { state: { ...state, phase }, effects: [...effects, { kind: 'phase', phase }] };
};

/** The text that answers the turn: the parts `turn.settled` names, else its reply text, else its last text. */
const finalTextOf = (state, replyIds) => {
  const named = (replyIds ?? []).map((id) => state.replies[id]).filter((text) => typeof text === 'string');
  if (named.length > 0) return named.join('\n\n');
  const replies = Object.values(state.replies);
  if (replies.length > 0) return replies.join('\n\n');
  return state.lastMessage?.text ?? '';
};

const endTurn = (state, phase, extra = {}) => {
  const effects = [];

  // Whatever is still open when the turn ends is over: cancelled or failed turns drop their
  // interactions, and the card must not outlive them.
  if (state.pending.length > 0) {
    effects.push({
      kind: 'input_resolved',
      derived: true,
      resolutions: state.pending.map((request) => ({
        request,
        requestId: request.requestId,
        outcome: 'cancelled',
        response: null,
      })),
    });
  }

  effects.push({
    kind: 'turn_end',
    phase,
    finalText: phase === TURN_PHASE.COMPLETED ? finalTextOf(state, extra.reply) : '',
    error: extra.error ?? null,
  });

  return {
    state: {
      ...state,
      phase,
      pending: [],
      tasks: {},
      calls: {},
      modelRun: null,
      error: extra.error ?? null,
      settled: true,
    },
    effects: [{ kind: 'phase', phase }, ...effects],
  };
};

const startTurn = (state) =>
  withPhase({ ...state, lastMessage: null, replies: {}, error: null, settled: false }, TURN_PHASE.RUNNING, []);

const textOf = (value) => (typeof value === 'string' ? value : null);

/** Milliseconds between two commit times, null when either is missing. */
const elapsedMs = (from, to) => {
  const ms = Date.parse(to) - Date.parse(from);
  return Number.isFinite(ms) && ms >= 0 ? ms : null;
};

/**
 * eve's `Usage` → the canonical usage of `ChatHistoryManager.recordUsage`. `inputTokens` already
 * includes the cache reads and writes (seen in captures: 15895 = 15625 read + 267 written + 3), so
 * `cached` is a subset of `input`. eve reports no reasoning tokens. `raw` keeps the rest
 * (`cacheWriteTokens`, `costUsd` when the provider gives one).
 */
const normalizeUsage = (usage) => {
  const input = usage.inputTokens ?? 0;
  const output = usage.outputTokens ?? 0;
  return { input, cached: usage.cacheReadTokens ?? 0, output, reasoning: 0, total: input + output, raw: usage };
};

/**
 * eve's own tool search (`eve__search`, "Search tools for …"): the agent looking up its own tool
 * catalog, like a skill load. Captured from eve 1.21 before every first MCP call of a turn.
 */
const HIDDEN_TOOLS = new Set(['eve__search']);

/** Skill loads, tool lookups and the model managing its own tasks are the agent's housekeeping. */
const isHiddenCapability = (capability) =>
  !capability ||
  capability.hidden === true ||
  capability.kind === 'skill' ||
  capability.kind === 'control' ||
  HIDDEN_TOOLS.has(capability.name);

/**
 * Applies one fact.
 * @param {EveTurnState} state
 * @param {{type: string, data?: object, meta?: {position?: {line: number, index: number}}}} event
 * @returns {{state: EveTurnState, effects: Array<object>}}
 */
export function reduceEvent(state, event) {
  const data = event.data ?? {};

  switch (event.type) {
    case 'child.opened': {
      if (typeof data.sessionId !== 'string' || !data.sessionId) return { state, effects: [] };
      return {
        state,
        effects: [
          {
            kind: 'child_session',
            sessionId: data.sessionId,
            name: data.name,
            callId: data.owner?.callId ?? null,
            taskId: data.owner?.taskId ?? null,
          },
        ],
      };
    }

    case 'turn.started':
      // A new turn: forget the last one's text, or a turn that says nothing would repeat it.
      return startTurn(state);

    case 'delivery.consumed':
      // A message taken in. Mid-turn (steering) it changes nothing; otherwise `turn.started` comes
      // in the same commit, but a reader resuming between them must not look idle.
      if (state.phase === TURN_PHASE.RUNNING || state.phase === TURN_PHASE.AWAITING_INPUT) {
        return { state, effects: [] };
      }
      return startTurn(state);

    case 'delivery.settled': {
      // A message that never started a turn (refused, failed, ignored) would leave the chat busy
      // forever: nothing else is coming for it. One that joined a turn ends with that turn.
      if (data.turnId || state.phase !== TURN_PHASE.IDLE) return { state, effects: [] };
      if (!['refused', 'failed', 'ignored'].includes(data.outcome)) return { state, effects: [] };
      return endTurn(state, TURN_PHASE.FAILED, {
        error: `The eve agent did not take the message (${data.outcome}${data.reason ? `: ${data.reason}` : ''})`,
      });
    }

    case 'content.completed': {
      const text = textOf(data.value);
      if (data.kind !== 'text' || text === null) return { state, effects: [] };
      const lastMessage = { text, phase: data.phase ?? 'narration' };
      const replies = data.phase === 'reply' ? { ...state.replies, [data.partId]: text } : state.replies;
      return { state: { ...state, lastMessage, replies }, effects: [] };
    }

    case 'call.requested': {
      if (isHiddenCapability(data.capability)) {
        return { state: { ...state, hiddenCalls: [...state.hiddenCalls, data.callId] }, effects: [] };
      }
      const input = data.input ?? data.inputRef?.preview ?? {};
      const name = data.capability.name ?? 'tool';
      return {
        state: { ...state, calls: { ...state.calls, [data.callId]: { name, input } } },
        effects: [
          { kind: 'tool_call', callId: data.callId, name, input, isSubagent: data.capability.kind === 'agent' },
        ],
      };
    }

    case 'call.settled': {
      if (state.hiddenCalls.includes(data.callId)) return { state, effects: [] };
      const { [data.callId]: call, ...calls } = state.calls;
      // `outcome` is eve's verdict: `rejected` means it never ran (a person or a policy said no).
      const status = data.outcome ?? 'completed';
      return {
        state: { ...state, calls },
        effects: [
          {
            kind: 'tool_result',
            callId: data.callId,
            requestId: state.approvalCalls[data.callId] ?? null,
            name: call?.name ?? null,
            output: data.output ?? data.outputRef?.preview ?? data.error?.message ?? data.reason ?? null,
            status,
            isError: status !== 'completed',
          },
        ],
      };
    }

    case 'model.started': {
      // Repeats once per attempt: the clock starts at the first, retries are time the operator waited.
      const startedAt = state.modelRun?.runId === data.runId ? state.modelRun.startedAt : (event.meta?.at ?? null);
      return { state: { ...state, modelRun: { runId: data.runId, modelId: data.modelId, startedAt } }, effects: [] };
    }

    case 'usage.recorded': {
      if (!data.usage) return { state, effects: [] };
      // What a subagent spent, repeated on its parent: the child chat already has those tokens as its own.
      if (data.owner?.callId || data.kind === 'delegated-late') return { state, effects: [] };
      const run = state.modelRun && state.modelRun.runId === data.owner?.runId ? state.modelRun : null;
      return {
        state,
        effects: [
          {
            kind: 'usage',
            // Usage outside a turn (a context summary, cache warming) still costs: it is kept apart.
            turnId: event.scope?.turnId ?? 'no_turn',
            position: positionId(event),
            model: run?.modelId ?? null,
            latencyMs: run ? elapsedMs(run.startedAt, event.meta?.at) : null,
            usage: normalizeUsage(data.usage),
          },
        ],
      };
    }

    case 'task.started': {
      const name = data.name ?? data.taskId ?? 'task';
      return {
        state: { ...state, tasks: { ...state.tasks, [data.taskId]: name } },
        effects: [
          { kind: 'task', status: 'started', taskId: data.taskId, callId: data.startedBy?.callId ?? null, name },
        ],
      };
    }

    case 'task.ended': {
      const { [data.taskId]: name, ...tasks } = state.tasks;
      return {
        state: { ...state, tasks },
        effects: [
          {
            kind: 'task',
            status: data.outcome ?? 'completed',
            taskId: data.taskId,
            name: name ?? data.taskId ?? 'task',
            error: data.error?.message ?? null,
          },
        ],
      };
    }

    case 'interaction.opened': {
      if (state.pending.some((request) => request.requestId === data.interactionId)) {
        return { state, effects: [] };
      }
      const request = normalizeInteraction(data, state.calls);
      // callId → interactionId, so the result of the call can be tied back to the decision on it.
      const approvalCalls = request.action?.callId
        ? { ...state.approvalCalls, [request.action.callId]: request.requestId }
        : state.approvalCalls;
      return {
        state: { ...state, pending: [...state.pending, request], approvalCalls },
        effects: [{ kind: 'input_requested', requests: [request], eveEventId: positionId(event) }],
      };
    }

    case 'interaction.settled': {
      const request = state.pending.find((open) => open.requestId === data.interactionId) ?? null;
      const resolution = {
        request,
        requestId: data.interactionId,
        outcome: data.outcome,
        response: data.response ?? null,
      };
      const next = { ...state, pending: state.pending.filter((open) => open.requestId !== data.interactionId) };
      const effects = [{ kind: 'input_resolved', resolutions: [resolution], eveEventId: positionId(event) }];
      // The turn was parked on this answer: with nothing left open it is running again.
      if (next.phase === TURN_PHASE.AWAITING_INPUT && next.pending.length === 0) {
        return withPhase(next, TURN_PHASE.RUNNING, effects);
      }
      return { state: next, effects };
    }

    case 'turn.paused':
      // Only park when something really is open: a pause whose interactions this reader already saw
      // settle (it resumed past them) must not stop it.
      if (state.pending.length > 0) return withPhase(state, TURN_PHASE.AWAITING_INPUT, []);
      return { state, effects: [] };

    case 'turn.settled': {
      const phase = TURN_OUTCOME_PHASE[data.outcome] ?? TURN_PHASE.FAILED;
      return endTurn(state, phase, {
        reply: data.reply,
        error: phase === TURN_PHASE.FAILED ? (data.error?.message ?? 'The eve agent failed this turn') : null,
      });
    }

    case 'session.ended': {
      if (TURN_END_PHASES.has(state.phase) || state.phase === TURN_PHASE.IDLE) {
        return { state: { ...state, settled: true }, effects: [] };
      }
      // The session ended with a turn still open: no `turn.settled` is coming for it.
      return data.outcome === 'failed'
        ? endTurn(state, TURN_PHASE.FAILED, { error: data.error?.message ?? 'The eve session failed' })
        : endTurn(state, TURN_PHASE.COMPLETED);
    }

    default:
      return { state, effects: [] };
  }
}

/**
 * What the operator should see while a turn is open. `planning` is a running turn that is waiting
 * on a task (a plan can take minutes: without it the UI is a spinner with no explanation).
 * @param {EveTurnState} state
 * @returns {{phase: 'idle'|'running'|'planning'|'awaiting_input', label: ?string}}
 */
export function activityOf(state) {
  if (state.phase === TURN_PHASE.AWAITING_INPUT) return { phase: 'awaiting_input', label: null };
  if (state.phase !== TURN_PHASE.RUNNING) return { phase: 'idle', label: null };
  const tasks = Object.values(state.tasks ?? {});
  if (tasks.length > 0) return { phase: 'planning', label: tasks[0] };
  return { phase: 'running', label: null };
}

/**
 * The phase of a stored turn, in the words the API uses for a chat's work. No phase yet (or `idle`)
 * is a session whose turn has not started: something was sent, so it is running.
 * @param {?string} phase - one of TURN_PHASE
 * @returns {'running'|'waiting'|'done'|'error'|'cancelled'}
 */
export const statusOfPhase = (phase) => {
  switch (phase) {
    case TURN_PHASE.AWAITING_INPUT:
      return 'waiting';
    case TURN_PHASE.COMPLETED:
      return 'done';
    case TURN_PHASE.FAILED:
      return 'error';
    case TURN_PHASE.CANCELLED:
      return 'cancelled';
    default:
      return 'running';
  }
};

/** True when the reader has nothing more to do until something is sent to the session. */
export const isReadComplete = (state) => state.phase === TURN_PHASE.AWAITING_INPUT || state.settled;
