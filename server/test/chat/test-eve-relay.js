import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { EveRelay, restoreCursor } from '../../models/chat/eve/eveRelay.js';
import { EveSessionExpiredError, EveStreamVersionError } from '../../models/chat/eve/eveClient.js';
import { TURN_PHASE } from '../../models/chat/eve/eveEvents.js';
import { commit, eveLine, fact, fakeStream, lineCount, loadEveRecords } from '../helpers/eveStream.js';

const CHAT = 'chat_test';

/**
 * A relay wired to fakes. `script.records` is what the "server" has (wire records); each read
 * starts at its `startIndex` LINE, like a durable eve stream (see `fakeStream`).
 */
const makeRelay = ({ records = [], hang = false, cutAt = [], throwOnOpen = null, saved = {} } = {}) => {
  const script = { records, hang, cutAt: [...cutAt], throwOnOpen };
  const calls = { opens: [], sleeps: [] };
  const out = {
    items: [],
    errors: [],
    busy: [],
    activity: [],
    requested: [],
    resolved: [],
    audit: [],
    briefs: [],
    usage: [],
  };
  const stored = { agent: 'assistant', sessionId: 'session_1', cursor: null, turn: null, ...saved };

  const relay = new EveRelay({
    client: { streamEvents: fakeStream(script, calls.opens) },
    store: {
      load: async () => ({ ...stored }),
      save: async (_chatId, { cursor, turn }) => {
        stored.cursor = cursor;
        stored.turn = turn;
      },
    },
    items: {
      add: async (chatId, message) => {
        const item = { chatId, from: 'assistant', message };
        out.items.push(item);
        return item;
      },
      initialUserMessage: async (chatId, text) => out.briefs.push(text),
    },
    emit: {
      assistantMessage: () => {},
      assistantError: (chatId, text) => out.errors.push(text),
      busy: (chatId, busy) => out.busy.push(busy),
      activity: (chatId, activity) => out.activity.push(activity),
      approvalRequested: (chatId, requests) => out.requested.push(...requests),
      approvalResolved: (chatId, resolutions) => out.resolved.push(...resolutions),
    },
    audit: { recordSafe: async (row) => out.audit.push(row) },
    recordUsage: async (entry) => out.usage.push(entry),
    sleep: async (ms) => calls.sleeps.push(ms),
  });

  return { relay, script, stored, out, calls };
};

const withTimeout = (promise, ms = 2000) =>
  Promise.race([
    promise,
    new Promise((_, reject) => setTimeout(() => reject(new Error(`timed out after ${ms}ms`)), ms).unref()),
  ]);

const messages = (out) => out.items.map((item) => item.message);

describe('EveRelay — a turn with an MCP call (real capture, eve 1.21)', () => {
  it('persists the visible call, its result and the reply, and ends not busy', async () => {
    const records = loadEveRecords('turn-tools');
    const { relay, out, stored } = makeRelay({ records });

    await withTimeout(relay.ensure(CHAT));

    assert.deepEqual(
      messages(out).map((m) => m.type),
      ['function_call', 'function_call_output', 'text']
    );
    assert.equal(messages(out)[0].name, 'multiuav-gcs__get_devices');
    assert.equal(typeof messages(out)[0].arguments, 'string', 'legacy items carry the arguments as a JSON string');
    assert.match(messages(out)[2].content, /dispositivos/);
    assert.equal(out.busy.at(-1), false);
    assert.equal(stored.turn.phase, TURN_PHASE.COMPLETED);
    // The capture ends with one commit holding turn.settled AND delivery.settled: the reader stops
    // at the first, so the cursor points at the second, not past the line.
    assert.deepEqual(stored.cursor, { line: lineCount(records) - 1, index: 1 });
  });
});

describe('EveRelay — tokens and the reason of a failure', () => {
  it('records every model run of a real capture, with its model and an id that a replay repeats', async () => {
    const records = loadEveRecords('turn-tools');
    const spent = records.flatMap((r) => r.facts ?? []).filter((f) => f.type === 'usage.recorded');
    assert.ok(spent.length > 0, 'the capture must carry usage for this to mean anything');

    const first = makeRelay({ records });
    await withTimeout(first.relay.ensure(CHAT));
    const replay = makeRelay({ records });
    await withTimeout(replay.relay.ensure(CHAT));

    const { usage } = first.out;
    assert.deepEqual(
      usage.map((u) => u.usage.raw),
      spent.map((f) => f.data.usage)
    );
    assert.equal(usage[0].usage.total, spent[0].data.usage.inputTokens + spent[0].data.usage.outputTokens);
    assert.ok(usage.every((u) => u.model && u.agent === 'assistant' && u.provider === 'eve' && u.once));
    assert.ok(usage.every((u) => u.latencyMs >= 0 && u.latencyMs !== null));
    assert.equal(new Set(usage.map((u) => u.responseId)).size, usage.length, 'one id per run');
    assert.deepEqual(
      replay.out.usage.map((u) => u.responseId),
      usage.map((u) => u.responseId)
    );
  });

  it('keeps the usage of something that is not the model run in progress, without guessing its model', async () => {
    const records = [
      eveLine('turn.started', { turnId: 't' }),
      eveLine('model.started', { runId: 'r1', modelId: 'm', attempt: 0 }),
      eveLine('usage.recorded', {
        kind: 'model',
        owner: { changeId: 'c1' },
        usage: { inputTokens: 5, outputTokens: 2 },
      }),
      eveLine('turn.settled', { turnId: 't', outcome: 'completed' }),
    ];
    const { relay, out } = makeRelay({ records });
    await withTimeout(relay.ensure(CHAT));
    assert.equal(out.usage.length, 1);
    assert.equal(out.usage[0].model, null);
    assert.equal(out.usage[0].latencyMs, null);
    assert.equal(out.usage[0].turnId, 'no_turn');
    assert.equal(out.usage[0].usage.total, 7);
  });

  it('leaves out what a subagent spent: its own chat has it, and counting it here would count it twice', async () => {
    const usage = { inputTokens: 900, outputTokens: 90 };
    const records = [
      eveLine('turn.started', { turnId: 't' }),
      eveLine('model.started', { runId: 'r1', modelId: 'm', attempt: 0 }),
      eveLine('usage.recorded', { kind: 'model', owner: { runId: 'r1' }, usage: { inputTokens: 5, outputTokens: 2 } }),
      eveLine('usage.recorded', { kind: 'delegated', owner: { callId: 'c1' }, usage }),
      eveLine('usage.recorded', { kind: 'delegated-late', usage }),
      eveLine('turn.settled', { turnId: 't', outcome: 'completed' }),
    ];
    const { relay, out } = makeRelay({ records });
    await withTimeout(relay.ensure(CHAT));
    assert.deepEqual(
      out.usage.map((u) => u.usage.total),
      [7]
    );
  });

  it('stores why a turn failed and forgets it when the next one starts', async () => {
    const failed = [
      eveLine('turn.started', { turnId: 't' }),
      eveLine('turn.settled', { turnId: 't', outcome: 'failed', error: { message: 'model overloaded' } }),
    ];
    const { relay, script, stored } = makeRelay({ records: failed });
    await withTimeout(relay.ensure(CHAT));
    assert.equal(stored.turn.phase, TURN_PHASE.FAILED);
    assert.equal(stored.turn.error, 'model overloaded');

    script.records = [
      ...failed,
      eveLine('turn.started', { turnId: 't2' }),
      eveLine('turn.settled', { turnId: 't2', outcome: 'completed' }),
    ];
    await withTimeout(relay.ensure(CHAT));
    assert.equal(stored.turn.phase, TURN_PHASE.COMPLETED);
    assert.equal(stored.turn.error, null);
  });
});

describe('EveRelay — the cursor', () => {
  it('reads the next turn from the stored LINE and does not replay the previous one', async () => {
    const turnOne = loadEveRecords('turn-tools');
    const turnTwo = loadEveRecords('turn-followup');
    const { relay, script, out, calls } = makeRelay({ records: turnOne });

    await withTimeout(relay.ensure(CHAT));
    const afterOne = out.items.length;

    // Live, the first read's `stream.lease-ended` belongs to that read, not to the stream.
    script.records = [...turnOne.filter((record) => !record.$eve), ...turnTwo];
    await withTimeout(relay.ensure(CHAT));

    assert.deepEqual(calls.opens, [0, lineCount(turnOne) - 1], 'it resumes at the line it stopped in');
    const added = messages(out).slice(afterOne);
    assert.equal(added.length, 1);
    assert.equal(added[0].type, 'text');
    assert.notEqual(added[0].content, messages(out)[afterOne - 1].content);
  });

  it('resumes in the middle of a commit without handling its first facts twice', async () => {
    // One commit: a call, the approval on it and the pause. The reader parks after the pause; the
    // next read starts at the same LINE and must skip what it already handled.
    const records = [
      eveLine('turn.started', { turnId: 't' }),
      commit(
        fact('call.requested', { callId: 'c1', owner: {}, capability: { kind: 'tool', name: 't' }, input: {} }),
        fact('interaction.opened', {
          interactionId: 'i1',
          subject: { callId: 'c1' },
          request: { kind: 'approval', prompt: 'ok?', options: [{ id: 'approve' }, { id: 'deny' }] },
        }),
        fact('turn.paused', { turnId: 't', awaiting: [{ interactionId: 'i1' }] }),
        fact('model.settled', { runId: 'r', outcome: 'completed' })
      ),
    ];
    const { relay, script, out, stored, calls } = makeRelay({ records, hang: true });
    await withTimeout(relay.ensure(CHAT), 1000);
    assert.deepEqual(stored.cursor, { line: 1, index: 3 });

    script.records = [
      ...records,
      commit(
        fact('interaction.settled', { interactionId: 'i1', outcome: 'accepted', response: { optionId: 'approve' } }),
        fact('call.settled', { callId: 'c1', outcome: 'completed', output: 'ok' })
      ),
      eveLine('turn.settled', { turnId: 't', outcome: 'completed' }),
    ];
    script.hang = false;
    await withTimeout(relay.ensure(CHAT));

    assert.deepEqual(calls.opens, [0, 1]);
    assert.equal(messages(out).filter((m) => m.type === 'function_call').length, 1, 'the call is not persisted twice');
    assert.equal(out.requested.length, 1, 'the card is not shown twice');
    assert.deepEqual(out.resolved, [{ requestId: 'i1', outcome: 'approved', responderPrincipalId: null }]);
  });

  it('moves the cursor on a position marker, with nothing to handle', async () => {
    const records = [eveLine('turn.started', { turnId: 't' }), { $eve: 'position', next: 40 }];
    const { relay, stored, calls } = makeRelay({ records, cutAt: [Infinity] });
    // The stream ends before the turn: the relay reconnects from the marker's line.
    await withTimeout(relay.ensure(CHAT)).catch(() => {});
    assert.equal(calls.opens[1], 40);
    assert.deepEqual(stored.cursor, { line: 40, index: 0 });
  });

  it('reconnects when the stream closes mid-turn and continues where it stopped', async () => {
    const records = [
      eveLine('turn.started', { turnId: 't' }),
      eveLine('call.requested', { callId: 'c1', owner: {}, capability: { kind: 'tool', name: 't' }, input: {} }),
      eveLine('content.completed', { partId: 'p', kind: 'text', phase: 'reply', value: 'listo' }),
      eveLine('turn.settled', { turnId: 't', outcome: 'completed', reply: ['p'] }),
    ];
    const { relay, out, calls } = makeRelay({ records, cutAt: [2] });

    await withTimeout(relay.ensure(CHAT));

    assert.deepEqual(calls.opens, [0, 2]);
    assert.deepEqual(calls.sleeps, [1000], 'a stream that made progress waits only the first backoff step');
    assert.deepEqual(
      messages(out).map((m) => m.type),
      ['function_call', 'text']
    );
  });

  it('starts over from line 0 for a cursor that is not {line, index} (an eve 0.x event count)', () => {
    assert.deepEqual(restoreCursor(57), { line: 0, index: 0 });
    assert.deepEqual(restoreCursor(null), { line: 0, index: 0 });
    assert.deepEqual(restoreCursor({ line: 3, index: 1 }), { line: 3, index: 1 });
  });
});

describe('EveRelay — a tool approval', () => {
  const pending = loadEveRecords('approval-pending.synthetic');
  const denied = loadEveRecords('approval-denied.tail.synthetic');

  it('does NOT hang on a stream that stays open while a person decides', async () => {
    const { relay, out, stored } = makeRelay({ records: pending, hang: true });

    await withTimeout(relay.ensure(CHAT), 1000);

    assert.equal(out.requested.length, 1);
    assert.equal(out.requested[0].requestId, 'int_SYN1');
    assert.equal(out.requested[0].chatId, CHAT, 'the client files the request under its chat');
    assert.equal(out.busy.at(-1), false, 'a parked turn must not keep the chat busy');
    assert.equal(out.activity.at(-1).phase, 'awaiting_input');
    assert.equal(stored.turn.phase, TURN_PHASE.AWAITING_INPUT);
    assert.equal(stored.turn.pending.length, 1, 'the open approval survives a restart in the stored state');
  });

  it('audits the request with the exact input the operator was shown', async () => {
    const { relay, out } = makeRelay({ records: pending, hang: true });
    await withTimeout(relay.ensure(CHAT), 1000);

    const row = out.audit.find((r) => r.kind === 'requested');
    assert.equal(row.engine, 'eve');
    assert.equal(row.requestId, 'int_SYN1');
    assert.deepEqual(row.input, { deviceId: 2 });
    assert.equal(row.toolName, 'multiuav-gcs__start_mission');
    assert.match(row.eveEventId, /^\d+:\d+$/, 'the fact is located by its stream position');
  });

  it('resumes after the answer and records the decision, the result and the reply', async () => {
    const first = makeRelay({ records: pending, hang: true });
    await withTimeout(first.relay.ensure(CHAT), 1000);

    first.script.records = [...pending, ...denied];
    first.script.hang = false;
    await withTimeout(first.relay.ensure(CHAT), 1000);

    assert.equal(first.calls.opens.length, 2);
    assert.deepEqual(
      messages(first.out).map((m) => m.type),
      ['function_call', 'function_call_output', 'text']
    );
    assert.equal(messages(first.out)[2].content, 'No inicié la misión: la rechazaste.');

    const decided = first.out.audit.find((r) => r.kind === 'decided');
    assert.deepEqual(
      { source: decided.source, outcome: decided.outcome, text: decided.text },
      { source: 'eve', outcome: 'denied', text: 'No ejecutar' }
    );
    const executed = first.out.audit.find((r) => r.kind === 'executed');
    assert.equal(executed.requestId, 'int_SYN1', 'the result is audited against the decision on it');
    assert.equal(executed.text, 'rejected');

    assert.deepEqual(first.out.resolved, [{ requestId: 'int_SYN1', outcome: 'denied', responderPrincipalId: null }]);
    assert.equal(first.stored.turn.phase, TURN_PHASE.COMPLETED);
    assert.deepEqual(first.stored.turn.pending, []);
  });
});

describe('EveRelay — a child session', () => {
  it('stores the brief, shows no card for a relayed approval and keeps reading past it', async () => {
    const records = [
      eveLine('turn.started', { turnId: 't' }),
      eveLine('delivery.consumed', { deliveryId: 'd', turnId: 't', parts: [{ kind: 'text', text: 'brief' }] }),
      eveLine('call.requested', { callId: 'c1', owner: {}, capability: { kind: 'tool', name: 'load' }, input: {} }),
      commit(
        fact('interaction.opened', {
          interactionId: 'i_child',
          subject: { callId: 'c1' },
          request: { kind: 'approval', prompt: 'ok?', options: [{ id: 'approve' }, { id: 'deny' }] },
        }),
        fact('turn.paused', { turnId: 't', awaiting: [{ interactionId: 'i_child' }] })
      ),
      eveLine('interaction.settled', {
        interactionId: 'i_child',
        outcome: 'accepted',
        response: { optionId: 'approve' },
      }),
      eveLine('call.settled', { callId: 'c1', outcome: 'completed', output: 'loaded' }),
      eveLine('turn.settled', { turnId: 't', outcome: 'completed' }),
    ];
    const { relay, out, stored, calls } = makeRelay({ records, saved: { parentChatId: 'chat_parent' } });

    await withTimeout(relay.ensure(CHAT));

    assert.deepEqual(out.briefs, ['brief']);
    assert.deepEqual(out.requested, [], 'the parent relays it: its card is the one the operator answers');
    assert.deepEqual(
      out.audit.filter((r) => r.kind !== 'executed'),
      []
    );
    assert.equal(calls.opens.length, 1, 'one read: it did not stop at the pause');
    assert.equal(stored.turn.phase, TURN_PHASE.COMPLETED);
  });
});

describe('EveRelay — when it cannot continue', () => {
  it('gives up with a visible error when the session history expired, without retrying', async () => {
    const { relay, out, calls, stored } = makeRelay({ throwOnOpen: new EveSessionExpiredError({ status: 410 }) });

    await withTimeout(relay.ensure(CHAT));

    assert.equal(calls.opens.length, 1);
    assert.match(out.errors[0], /no longer available/);
    assert.equal(stored.turn.phase, TURN_PHASE.FAILED);
  });

  it('gives up at once on a session an earlier eve started (it cannot be read)', async () => {
    const { relay, out, calls } = makeRelay({
      throwOnOpen: new EveStreamVersionError('This eve session was started by an earlier eve version.'),
    });

    await withTimeout(relay.ensure(CHAT));

    assert.equal(calls.opens.length, 1);
    assert.match(out.errors[0], /earlier eve version/);
  });

  it('gives up after the reconnect budget when eve stays unreachable', async () => {
    const { relay, out, calls } = makeRelay({ throwOnOpen: new TypeError('fetch failed') });

    await withTimeout(relay.ensure(CHAT));

    assert.equal(calls.opens.length, 6, 'the first try plus five reconnects');
    assert.deepEqual(calls.sleeps, [1000, 2000, 5000, 10000, 30000]);
    assert.match(out.errors[0], /Lost the connection/);
  });

  it('two ensure() calls share one reader', async () => {
    const { relay, calls } = makeRelay({ records: loadEveRecords('turn-tools') });
    const a = relay.ensure(CHAT);
    const b = relay.ensure(CHAT);
    assert.equal(a, b);
    await withTimeout(a);
    assert.equal(relay.isRunning(CHAT), false);
    assert.ok(calls.opens.length >= 1);
  });
});
