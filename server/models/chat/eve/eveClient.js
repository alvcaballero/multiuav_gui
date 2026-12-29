import { EveAgents, EveDefaultAgent } from '../../../config/config.js';
import { chatLogger } from '../../../common/logger.js';

/**
 * Thin HTTP client for an eve agent (`gcs_eevee_assistant`), over its `<base>/v1/session` API.
 * Kept separate from `mcpClient.js`: that one is this process acting as an MCP tool CLIENT for the
 * legacy orchestrator; eve is a whole different orchestrator this process talks to as an HTTP peer.
 *
 * A "base" is the agent's mount point up to, not including, `/v1` — `http://host:2000/eve` for
 * `eve dev`, `http://host:3300/eve/assistant` for `dev:all`. eve cannot list its agents, so the
 * registry is `config.EveAgents`. Never build a URL from an event's `streamPath`: eve fills it with
 * its agent-local route (`/eve/v1/...`), which is a 404 under `dev:all`.
 */

/** A non-2xx answer from eve. `code` is eve's own error code when the body carries one. */
export class EveHttpError extends Error {
  constructor(message, { status, code = null, body = '' } = {}) {
    super(message);
    this.name = 'EveHttpError';
    this.status = status;
    this.code = code;
    this.body = body;
  }
}

/** The session's history is gone: eve's World deleted it after its retention period (410). */
export class EveSessionExpiredError extends EveHttpError {
  constructor(details) {
    super('eve session history is no longer available (retention expired)', details);
    this.name = 'EveSessionExpiredError';
  }
}

/**
 * What to tell the operator when a call to eve fails. A network error reads "fetch failed", which
 * says nothing; what they can act on is that nobody is listening (eve is not running) or that the
 * agent refuses the GCS. `base` is only used for the host: the URL itself can carry credentials.
 * @param {Error} error
 * @param {string} agent
 * @param {string} [base] - the agent's configured base URL
 */
export const explainEveError = (error, agent, base) => {
  let where = '';
  try {
    if (base) where = ` at ${new URL(base).host}`;
  } catch {
    // a malformed base: say nothing about where rather than fail while explaining a failure
  }

  if (error instanceof EveHttpError) {
    if (error.status === 401 || error.status === 403) {
      return `The eve agent "${agent}"${where} rejected the GCS credentials (${error.status}).`;
    }
    return error.message;
  }
  if (
    /fetch failed|ECONNREFUSED|ENOTFOUND|EHOSTUNREACH|timeout|aborted/i.test(`${error?.message} ${error?.cause?.code}`)
  ) {
    return `The eve agent "${agent}"${where} is not reachable. Is it running?`;
  }
  return error?.message || 'Error talking to the eve agent';
};

/** The session stream format this bridge reads (`x-eve-stream-version`, eve 1.x). */
export const EVE_STREAM_VERSION = '27';

/**
 * The agent answers a stream this bridge cannot read: another stream version, or a session an
 * earlier eve started (its lines are v26 events). Retrying cannot fix it, so it is a 409.
 */
export class EveStreamVersionError extends EveHttpError {
  constructor(message, details = {}) {
    super(message, { status: 409, code: 'session_version_unsupported', ...details });
    this.name = 'EveStreamVersionError';
  }
}

/**
 * Turns the records of a v27 stream into the items the relay consumes. Pure, so the relay's tests
 * can feed it the same lines a server sends.
 *
 * A stream is LINES. A commit `{at, facts: [...]}` holds every fact of one transition; a stored
 * progress line `{progress}` holds one preview. Each of them is one position: `startIndex` counts
 * lines, not facts. Transport records (`{$eve: ...}`) are not lines: a `position` marker moves the
 * cursor past lines that hold nothing for this reader, `stream.ended` / `stream.lease-ended` close
 * the read, and live progress and heartbeats are dropped.
 *
 * Every item carries `next`, the cursor to resume from once it is handled: `{line, index}` of the
 * next fact to process. Saving that, not a count, is what lets a reader stop in the middle of a
 * commit and resume without handling its first facts twice.
 *
 * @param {number} startIndex - the line the read starts at
 */
export const createLineReader = (startIndex = 0) => {
  let line = startIndex;
  return {
    /** @returns {{items: Array<{event: ?object, at: ?{line: number, index: number}, next: {line: number, index: number}}>, done: boolean}} */
    read(record) {
      if (record && typeof record === 'object' && typeof record.$eve === 'string') {
        if (record.$eve === 'position' && Number.isSafeInteger(record.next) && record.next > line) {
          line = record.next;
          return { items: [{ event: null, at: null, next: { line, index: 0 } }], done: false };
        }
        return { items: [], done: record.$eve === 'stream.ended' || record.$eve === 'stream.lease-ended' };
      }

      const at = line;
      line += 1;
      if (record && Array.isArray(record.facts)) {
        const facts = record.facts.filter((fact) => fact && typeof fact === 'object');
        if (facts.length === 0) return { items: [{ event: null, at: null, next: { line, index: 0 } }], done: false };
        return {
          items: facts.map((fact, index) => ({
            event: { ...fact, meta: { position: { line: at, index }, at: record.at } },
            at: { line: at, index },
            next: index === facts.length - 1 ? { line, index: 0 } : { line: at, index: index + 1 },
          })),
          done: false,
        };
      }
      if (record && typeof record.progress === 'object' && record.progress !== null) {
        return {
          items: [
            {
              event: { ...record.progress, meta: { position: { line: at, index: 0 } } },
              at: { line: at, index: 0 },
              next: { line, index: 0 },
            },
          ],
          done: false,
        };
      }
      // A v26 line is a bare event (`{type, data}`): a session an earlier eve started.
      if (record && typeof record.type === 'string') {
        throw new EveStreamVersionError('This eve session was started by an earlier eve version. Start a new chat.');
      }
      chatLogger.warn('eveClient: skipping a stream line that is neither a commit nor a progress record', {
        line: at,
      });
      return { items: [{ event: null, at: null, next: { line, index: 0 } }], done: false };
    },
  };
};

/**
 * The chat panel sends a message with images as Responses-API blocks (`input_text` /
 * `input_image`), which eve refuses: it takes `text` and `file` parts. Strings pass untouched.
 * @param {string|Array<object>} message
 */
export const toEveMessage = (message) => {
  if (!Array.isArray(message)) return message;
  return message.map((block) => {
    if (block?.type === 'input_text') return { type: 'text', text: block.text };
    if (block?.type === 'input_image') {
      const mediaType = /^data:([^;,]+)/.exec(block.image_url)?.[1] ?? 'image/jpeg';
      return { type: 'file', mediaType, data: block.image_url };
    }
    return block;
  });
};

const parseErrorCode = (body) => {
  try {
    const parsed = JSON.parse(body);
    return parsed?.code ?? parsed?.error?.code ?? null;
  } catch {
    return null;
  }
};

// `session_not_ready` means the session exists but is not accepting input yet; eve's own TS client
// retries it for ~20s. Same budget here.
const NOT_READY_BACKOFF_MS = [250, 500, 1000, 2000, 4000, 8000];

const defaultSleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/**
 * @param {object} [deps] - injected for tests
 * @param {typeof fetch} [deps.fetch]
 * @param {(ms: number) => Promise<void>} [deps.sleep]
 * @param {Record<string, string>} [deps.agents] - name → base URL
 * @param {string} [deps.defaultAgent]
 */
export function createEveClient({
  fetch: fetchImpl = globalThis.fetch,
  sleep = defaultSleep,
  agents = EveAgents,
  defaultAgent = EveDefaultAgent,
} = {}) {
  const baseOf = (agent) => {
    const base = agents[agent ?? defaultAgent];
    if (!base) throw new Error(`Unknown eve agent '${agent}'. Configured: ${Object.keys(agents).join(', ') || 'none'}`);
    return base;
  };

  const urlOf = (agent, path) => `${baseOf(agent)}/v1${path}`;

  const toError = async (what, res) => {
    const body = await res.text();
    const details = { status: res.status, code: parseErrorCode(body), body };
    if (res.status === 410) return new EveSessionExpiredError(details);
    return new EveHttpError(`eve ${what} failed: ${res.status} ${body}`, details);
  };

  // POST/GET that retries `session_not_ready` and nothing else: any other 4xx/5xx is the caller's.
  const request = async (agent, path, what, { method = 'GET', body } = {}) => {
    for (let attempt = 0; ; attempt++) {
      const res = await fetchImpl(urlOf(agent, path), {
        method,
        headers: body === undefined ? undefined : { 'Content-Type': 'application/json' },
        body: body === undefined ? undefined : JSON.stringify(body),
      });
      if (res.ok) return res.status === 204 ? null : res.json();

      const error = await toError(what, res);
      if (error.code === 'session_not_ready' && attempt < NOT_READY_BACKOFF_MS.length) {
        await sleep(NOT_READY_BACKOFF_MS[attempt]);
        continue;
      }
      throw error;
    }
  };

  return {
    baseOf,
    urlOf,

    /** Creates a session and sends its first message in one call. */
    async createSession(agent, message) {
      const body = await request(agent, '/session', 'session create', {
        method: 'POST',
        body: { message: toEveMessage(message) },
      });
      return { sessionId: body.sessionId, status: body.status };
    },

    /** A follow-up message. While a tool approval is open, free text CANCELS it (eve outcome `ignored`). */
    sendMessage: (agent, sessionId, message) =>
      request(agent, `/session/${sessionId}`, 'send message', {
        method: 'POST',
        body: { message: toEveMessage(message) },
      }),

    /**
     * Answers open interactions. eve accepts `message` OR `answers`, never both, and refuses (400)
     * any body field it does not know. The GCS calls them requests: `requestId` is eve's
     * `interactionId`, translated here and nowhere else.
     * @param {Array<{requestId: string, optionId: string, text?: string}>} responses
     */
    sendAnswers: (agent, sessionId, responses) =>
      request(agent, `/session/${sessionId}`, 'answer', {
        method: 'POST',
        body: {
          answers: responses.map(({ requestId, optionId, text }) => ({
            interactionId: requestId,
            ...(optionId !== undefined ? { optionId } : {}),
            ...(text ? { text } : {}),
          })),
        },
      }),

    /** Asynchronous: the answer is 202 and the end shows up in the stream as `turn.settled {outcome:"cancelled"}`. */
    cancelSession: (agent, sessionId, turnId) =>
      request(agent, `/session/${sessionId}/cancel`, 'cancel', {
        method: 'POST',
        body: turnId ? { turnId } : {},
      }),

    // `/info` is served only to operator credentials since eve 1.0 (403 `info_forbidden`).
    getHealth: (agent) => request(agent, '/health', 'health'),

    /**
     * Streams a session as NDJSON and yields one item per fact (see `createLineReader`):
     * `{event, at, next}`, or `{event: null, next}` when only the cursor moved.
     *
     * The stream is durable: without `startIndex` it replays from line 0 on every GET. Callers that
     * keep a cursor MUST pass the LINE to resume from (`next.line`) and skip the facts of that line
     * before `next.index` — see `EveRelay`. `session_not_ready` is retried like the POSTs; a `410`
     * becomes `EveSessionExpiredError`; a stream of another version, `EveStreamVersionError`.
     *
     * @param {string} agent
     * @param {string} sessionId
     * @param {{startIndex?: number, signal?: AbortSignal}} [options]
     * @returns {AsyncGenerator<{event: ?object, at: ?{line: number, index: number}, next: {line: number, index: number}}>}
     */
    async *streamEvents(agent, sessionId, { startIndex = 0, signal } = {}) {
      const url = new URL(urlOf(agent, `/session/${sessionId}/stream`));
      if (startIndex > 0) url.searchParams.set('startIndex', String(startIndex));

      let res;
      for (let attempt = 0; ; attempt++) {
        res = await fetchImpl(url, { signal });
        if (res.ok) break;
        const error = await toError('stream open', res);
        if (error.code === 'session_not_ready' && attempt < NOT_READY_BACKOFF_MS.length) {
          await sleep(NOT_READY_BACKOFF_MS[attempt]);
          continue;
        }
        throw error;
      }

      const version = res.headers?.get?.('x-eve-stream-version');
      if (version && version !== EVE_STREAM_VERSION) {
        await res.body?.cancel?.().catch(() => {});
        throw new EveStreamVersionError(
          `The eve agent serves session stream v${version}; this GCS reads v${EVE_STREAM_VERSION}.`
        );
      }

      const reader = res.body.getReader();
      const decoder = new TextDecoder();
      const lines = createLineReader(startIndex);
      let buffer = '';

      try {
        while (true) {
          const { done, value } = await reader.read();
          if (done) break;
          buffer += decoder.decode(value, { stream: true });

          let newlineIndex;
          while ((newlineIndex = buffer.indexOf('\n')) >= 0) {
            const text = buffer.slice(0, newlineIndex).trim();
            buffer = buffer.slice(newlineIndex + 1);
            if (!text) continue;
            let record;
            try {
              record = JSON.parse(text);
            } catch (error) {
              // Still a line of the stream: it takes a position, or the cursor drifts.
              chatLogger.error('eveClient: failed to parse NDJSON line', { line: text, error: error.message });
              record = undefined;
            }
            const { items, done: ended } = lines.read(record);
            yield* items;
            if (ended) return;
          }
        }
      } finally {
        // A consumer that breaks out of the loop leaves the HTTP stream open; cancel it, not just unlock.
        await reader.cancel().catch(() => {});
        reader.releaseLock();
      }
    },
  };
}

export const eveClient = createEveClient();
