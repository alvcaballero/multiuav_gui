import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import {
  createEveClient,
  EveHttpError,
  EveSessionExpiredError,
  EveStreamVersionError,
  explainEveError,
} from '../../models/chat/eve/eveClient.js';
import { normalizeEveBase } from '../../config/config.js';

const AGENTS = { assistant: 'http://gcs:3300/eve/assistant', solo: 'http://gcs:2000/eve' };

const json = (body, status = 200) =>
  new Response(JSON.stringify(body), { status, headers: { 'Content-Type': 'application/json' } });

/** A fetch that answers from a queue (a function answers a fresh response each time) and remembers what it was asked. */
const makeFetch = (...responses) => {
  const calls = [];
  const fetch = async (url, init = {}) => {
    calls.push({ url: String(url), method: init.method ?? 'GET', body: init.body ? JSON.parse(init.body) : undefined });
    const next = responses.length > 1 ? responses.shift() : responses[0];
    return typeof next === 'function' ? next() : next.clone();
  };
  return { fetch, calls };
};

const ndjson = (chunks) =>
  new Response(
    new ReadableStream({
      start(controller) {
        for (const chunk of chunks) controller.enqueue(new TextEncoder().encode(chunk));
        controller.close();
      },
    }),
    { status: 200, headers: { 'Content-Type': 'application/x-ndjson' } }
  );

describe('eve base URL', () => {
  it('keeps a base that already names the mount point', () => {
    assert.equal(normalizeEveBase('http://h:3300/eve/assistant'), 'http://h:3300/eve/assistant');
    assert.equal(normalizeEveBase('http://h:2000/eve/'), 'http://h:2000/eve');
  });

  it('adds /eve to the old EVE_URL shape (host only), which used to get /eve/v1 appended by the client', () => {
    assert.equal(normalizeEveBase('http://127.0.0.1:2000'), 'http://127.0.0.1:2000/eve');
    assert.equal(normalizeEveBase('http://127.0.0.1:2000/'), 'http://127.0.0.1:2000/eve');
  });

  it('does not mistake a host called eve for the mount point', () => {
    assert.equal(normalizeEveBase('http://eve:2000'), 'http://eve:2000/eve');
  });
});

describe('eveClient — requests', () => {
  it('turns the chat panel image blocks into eve parts, on the first message and on follow-ups', async () => {
    const { fetch, calls } = makeFetch(() => json({ sessionId: 'wrun_1', status: 'accepted' }, 202));
    const client = createEveClient({ fetch, agents: AGENTS, defaultAgent: 'assistant' });
    const message = [
      { type: 'input_text', text: 'more detail per floor' },
      { type: 'input_image', image_url: 'data:image/png;base64,AAAA' },
    ];
    const expected = [
      { type: 'text', text: 'more detail per floor' },
      { type: 'file', mediaType: 'image/png', data: 'data:image/png;base64,AAAA' },
    ];

    await client.createSession('assistant', message);
    await client.sendMessage('assistant', 'wrun_1', message);

    assert.deepEqual(
      calls.map((call) => call.body.message),
      [expected, expected]
    );
  });

  it('builds every URL from the agent base plus /v1, for both dev modes', async () => {
    const { fetch, calls } = makeFetch(() => json({ sessionId: 'wrun_1', status: 'accepted' }, 202));
    const client = createEveClient({ fetch, agents: AGENTS, defaultAgent: 'assistant' });

    await client.createSession('assistant', 'hola');
    await client.createSession('solo', 'hola');

    assert.equal(calls[0].url, 'http://gcs:3300/eve/assistant/v1/session');
    assert.equal(calls[1].url, 'http://gcs:2000/eve/v1/session');
    assert.deepEqual(calls[0].body, { message: 'hola' });
  });

  it('refuses an agent that is not configured instead of guessing a URL', async () => {
    const client = createEveClient({ fetch: makeFetch(json({})).fetch, agents: AGENTS, defaultAgent: 'assistant' });
    await assert.rejects(() => client.sendMessage('ghost', 's', 'x'), /Unknown eve agent 'ghost'/);
  });

  it('answers with `answers` keyed by interactionId and nothing else (eve 1.x refuses unknown fields)', async () => {
    const { fetch, calls } = makeFetch(() => json({ ok: true }, 202));
    const client = createEveClient({ fetch, agents: AGENTS });

    await client.sendAnswers('assistant', 'wrun_1', [
      { requestId: 'int_1', optionId: 'deny', text: 'no' },
      { requestId: 'int_2', optionId: 'approve' },
    ]);

    assert.equal(calls[0].url, 'http://gcs:3300/eve/assistant/v1/session/wrun_1');
    assert.deepEqual(calls[0].body, {
      answers: [
        { interactionId: 'int_1', optionId: 'deny', text: 'no' },
        { interactionId: 'int_2', optionId: 'approve' },
      ],
    });
  });

  it('cancels with an optional turnId', async () => {
    const { fetch, calls } = makeFetch(() => json({ ok: true, status: 'accepted' }, 202));
    const client = createEveClient({ fetch, agents: AGENTS });

    await client.cancelSession('assistant', 'wrun_1');
    await client.cancelSession('assistant', 'wrun_1', 'turn_3');

    assert.equal(calls[0].url, 'http://gcs:3300/eve/assistant/v1/session/wrun_1/cancel');
    assert.deepEqual(calls[0].body, {});
    assert.deepEqual(calls[1].body, { turnId: 'turn_3' });
  });

  it('retries session_not_ready with backoff and then succeeds', async () => {
    const notReady = () => json({ code: 'session_not_ready' }, 409);
    const { fetch, calls } = makeFetch(notReady, notReady, () => json({ ok: true }, 202));
    const sleeps = [];
    const client = createEveClient({ fetch, agents: AGENTS, sleep: async (ms) => sleeps.push(ms) });

    await client.sendMessage('assistant', 'wrun_1', 'hola');

    assert.equal(calls.length, 3);
    assert.deepEqual(sleeps, [250, 500]);
  });

  it('does not retry other conflicts: session_stranded is for the caller to deal with', async () => {
    const { fetch, calls } = makeFetch(() => json({ code: 'session_stranded' }, 409));
    const client = createEveClient({ fetch, agents: AGENTS, sleep: async () => {} });

    await assert.rejects(
      () => client.sendMessage('assistant', 'wrun_1', 'hola'),
      (error) => error instanceof EveHttpError && error.status === 409 && error.code === 'session_stranded'
    );
    assert.equal(calls.length, 1);
  });
});

describe('eveClient — the stream', () => {
  const collect = async (generator) => {
    const events = [];
    for await (const event of generator) events.push(event);
    return events;
  };

  it('asks for the stream from the cursor line', async () => {
    const { fetch, calls } = makeFetch(() => ndjson(['']));
    const client = createEveClient({ fetch, agents: AGENTS });

    await collect(client.streamEvents('assistant', 'wrun_1', { startIndex: 17 }));
    await collect(client.streamEvents('assistant', 'wrun_1'));

    assert.equal(calls[0].url, 'http://gcs:3300/eve/assistant/v1/session/wrun_1/stream?startIndex=17');
    assert.equal(calls[1].url, 'http://gcs:3300/eve/assistant/v1/session/wrun_1/stream');
  });

  it('yields one item per fact, located by line and index, across chunk boundaries', async () => {
    const { fetch } = makeFetch(() =>
      ndjson([
        '{"$eve":"heartbeat"}\n{"at":"t","facts":[{"type":"a"},{"ty',
        'pe":"b"}]}\n{"progress":{"type":"content.delta"}}\nnot json\n',
        '{"at":"t","facts":[{"type":"c"}]}\n',
      ])
    );
    const client = createEveClient({ fetch, agents: AGENTS });

    const items = await collect(client.streamEvents('assistant', 'wrun_1', { startIndex: 10 }));

    assert.deepEqual(
      items.map(({ event, at, next }) => [event?.type ?? null, at, next]),
      [
        ['a', { line: 10, index: 0 }, { line: 10, index: 1 }],
        ['b', { line: 10, index: 1 }, { line: 11, index: 0 }],
        ['content.delta', { line: 11, index: 0 }, { line: 12, index: 0 }],
        // A line that is not JSON still takes its position, or every cursor after it drifts.
        [null, null, { line: 13, index: 0 }],
        ['c', { line: 13, index: 0 }, { line: 14, index: 0 }],
      ]
    );
    assert.deepEqual(items[0].event.meta.position, { line: 10, index: 0 });
  });

  it('moves the cursor on a position marker and stops at the end of the lease', async () => {
    const { fetch } = makeFetch(() =>
      ndjson(['{"$eve":"position","next":30}\n{"$eve":"stream.lease-ended"}\n{"at":"t","facts":[{"type":"x"}]}\n'])
    );
    const client = createEveClient({ fetch, agents: AGENTS });

    const items = await collect(client.streamEvents('assistant', 'wrun_1', { startIndex: 5 }));

    assert.deepEqual(items, [{ event: null, at: null, next: { line: 30, index: 0 } }]);
  });

  it('refuses a session an earlier eve started: its lines are bare v26 events', async () => {
    const { fetch } = makeFetch(() => ndjson(['{"type":"turn.completed","data":{},"meta":{"id":"e1"}}\n']));
    const client = createEveClient({ fetch, agents: AGENTS });

    await assert.rejects(
      () => collect(client.streamEvents('assistant', 'wrun_1')),
      (error) => error instanceof EveStreamVersionError && error.status === 409
    );
  });

  it('refuses a stream of another version before reading it', async () => {
    const { fetch } = makeFetch(() => new Response('{}\n', { status: 200, headers: { 'x-eve-stream-version': '28' } }));
    const client = createEveClient({ fetch, agents: AGENTS });

    await assert.rejects(
      () => collect(client.streamEvents('assistant', 'wrun_1')),
      (error) => error instanceof EveStreamVersionError && /v28/.test(error.message)
    );
  });

  it('turns a 410 into "the history is gone" so the relay can stop retrying', async () => {
    const { fetch } = makeFetch(() => json({ code: 'session_expired' }, 410));
    const client = createEveClient({ fetch, agents: AGENTS });

    await assert.rejects(
      () => collect(client.streamEvents('assistant', 'wrun_1', { startIndex: 0 })),
      (error) => error instanceof EveSessionExpiredError && error.status === 410
    );
  });
});

describe('explainEveError — what the operator reads when eve cannot be reached', () => {
  const base = 'http://user:secret@gcs:3300/eve/assistant';

  it('says eve is not running, with the host, instead of "fetch failed"', () => {
    const error = new TypeError('fetch failed', { cause: { code: 'ECONNREFUSED' } });

    const text = explainEveError(error, 'assistant', base);

    assert.equal(text, 'The eve agent "assistant" at gcs:3300 is not reachable. Is it running?');
    assert.ok(!text.includes('secret'), 'only the host, never the credentials in the URL');
  });

  it('says the agent refuses the GCS when it answers 401 or 403', () => {
    const error = new EveHttpError('eve send message failed: 401', { status: 401 });

    assert.match(explainEveError(error, 'assistant', base), /rejected the GCS credentials \(401\)/);
  });

  it('keeps the message of any other answer from eve, and survives a missing or broken base', () => {
    assert.equal(
      explainEveError(new EveHttpError('eve stream open failed: 500 boom', { status: 500 }), 'a', base),
      'eve stream open failed: 500 boom'
    );
    assert.equal(explainEveError(new Error('boom'), 'a', 'not a url'), 'boom');
    assert.equal(
      explainEveError(new TypeError('fetch failed'), 'a'),
      'The eve agent "a" is not reachable. Is it running?'
    );
  });
});
