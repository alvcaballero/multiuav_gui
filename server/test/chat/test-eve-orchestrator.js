import { describe, it, beforeEach, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import { AuditUnavailableError, deps, EveOrchestrator } from '../../models/chat/eve/eveOrchestrator.js';
import { normalizeInteraction } from '../../models/chat/eve/eveEvents.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';

const CHAT = 'chat_orch';

// What eve 1.21 opens for a gated tool call (`interaction.opened`), as the reducer normalises it.
const request = normalizeInteraction(
  {
    interactionId: 'aitxt-1',
    subject: { callId: 'call-1' },
    request: {
      kind: 'approval',
      prompt: 'Approve Multiuav gcs: Start mission?',
      options: [
        { id: 'approve', label: 'Approve' },
        { id: 'deny', label: 'Deny' },
      ],
    },
  },
  { 'call-1': { name: 'multiuav-gcs__start_mission', input: { deviceId: 2 } } }
);

/** Swaps the orchestrator's collaborators for spies that keep one ordered log of what happened. */
const original = { ...deps };
let log;
let failAudit;
let failPost;
let running;

beforeEach(() => {
  log = [];
  failAudit = false;
  failPost = false;
  // The orchestrator forgets an answered request when the reader stops; a test that needs the
  // reader "still running" turns this on itself and stops it again.
  running = false;
  deps.store = {
    load: async () => ({ agent: 'assistant', sessionId: 'wrun_1', cursor: null, turn: { pending: [request] } }),
  };
  deps.audit = {
    record: async (row) => {
      if (failAudit) throw new Error('database is locked');
      log.push(['audit.record', row.kind, row.source, row.outcome]);
      return true;
    },
    recordSafe: async (row) => {
      log.push(['audit.recordSafe', row.kind, row.source, row.outcome]);
      return true;
    },
  };
  deps.client = {
    sendAnswers: async (agent, sessionId, responses) => {
      if (failPost) throw new Error('eve is down');
      log.push(['post', sessionId, responses]);
    },
  };
  deps.relay = { ensure: async () => log.push(['relay.ensure']), isRunning: () => running };
});

afterEach(() => Object.assign(deps, original));

describe('EveOrchestrator.respondToInput', () => {
  it('writes the decision to the audit BEFORE sending it to eve, and sends exactly what was answered', async () => {
    const result = await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]);

    assert.deepEqual(result, { sent: ['aitxt-1'], stale: [] });
    assert.deepEqual(
      log.map((entry) => entry[0]),
      ['audit.record', 'post', 'relay.ensure']
    );
    assert.deepEqual(log[0], ['audit.record', 'decided', 'operator', 'approved']);
    assert.deepEqual(log[1][2], [{ requestId: 'aitxt-1', optionId: 'approve' }]);
  });

  it('records `deny` as a denial and passes the reason on', async () => {
    await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'deny', text: 'viento' }]);

    assert.deepEqual(log[0], ['audit.record', 'decided', 'operator', 'denied']);
    assert.deepEqual(log[1][2], [{ requestId: 'aitxt-1', optionId: 'deny', text: 'viento' }]);
  });

  it('FAILS CLOSED: if the decision cannot be audited, nothing is sent to eve and the operator is told', async () => {
    failAudit = true;
    const told = [];
    const listener = (event) => told.push(event);
    eventBus.on(EVENTS.CHAT_TOOL_APPROVAL_FAILED, listener);

    try {
      await assert.rejects(
        () => EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]),
        AuditUnavailableError
      );
    } finally {
      eventBus.off(EVENTS.CHAT_TOOL_APPROVAL_FAILED, listener);
    }

    assert.deepEqual(log, [], 'no POST, no reader: the approval stays open and the operator can try again');
    assert.equal(told.length, 1);
    assert.equal(told[0].chatId, CHAT);
    assert.equal(told[0].failures[0].requestId, 'aitxt-1', 'the card of THIS request must show the error and stay');
    assert.match(told[0].failures[0].message, /nothing was sent/);
  });

  it('can be retried after the audit failure, because the request was not marked as answered', async () => {
    failAudit = true;
    await assert.rejects(() => EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]));

    failAudit = false;
    const result = await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]);

    assert.deepEqual(result.sent, ['aitxt-1']);
  });

  it('leaves a row saying the decision was not delivered when eve cannot be reached', async () => {
    failPost = true;

    await assert.rejects(
      () => EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]),
      /eve is down/
    );

    assert.deepEqual(
      log.map((entry) => entry.slice(0, 4)),
      [
        ['audit.record', 'decided', 'operator', 'approved'],
        ['audit.recordSafe', 'decided', 'system', 'invalid'],
      ]
    );
    assert.ok(!log.some((entry) => entry[0] === 'relay.ensure'));
  });

  it('refuses an answer to a request it does not have open, and an option the request never offered', async () => {
    const result = await EveOrchestrator.respondToInput(CHAT, [
      { requestId: 'nope', optionId: 'approve' },
      { requestId: 'aitxt-1', optionId: 'approve-everything' },
    ]);

    assert.deepEqual(result.sent, []);
    assert.deepEqual(
      result.stale.map((s) => s.reason),
      ['stale', 'invalid_option']
    );
    assert.deepEqual(log, []);
  });

  it('does not send the same answer twice while eve has not confirmed the first (double click)', async () => {
    running = true; // the reader is still waiting for eve to confirm
    await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]);
    const second = await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'aitxt-1', optionId: 'approve' }]);

    assert.deepEqual(second.stale, [{ requestId: 'aitxt-1', reason: 'already_answered' }]);
    assert.equal(log.filter((entry) => entry[0] === 'post').length, 1);

    // The reader stops: the orchestrator forgets the answered request, so it cannot leak into other tests.
    running = false;
    EveOrchestrator._startReader(CHAT);
    await new Promise((resolve) => setImmediate(resolve));
  });

  it('does not audit an answer that is not about a tool (a usage budget has no flight in it)', async () => {
    const limit = normalizeInteraction({
      interactionId: 'lim-1',
      subject: { turnId: 'turn_0' },
      request: {
        kind: 'budget',
        prompt: 'This session has hit its usage limit.',
        options: [
          { id: 'approve', label: 'Approve' },
          { id: 'deny', label: 'Stop' },
        ],
      },
    });
    deps.store = { load: async () => ({ agent: 'assistant', sessionId: 'wrun_1', turn: { pending: [limit] } }) };

    await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'lim-1', optionId: 'approve' }]);

    assert.deepEqual(
      log.map((entry) => entry[0]),
      ['post', 'relay.ensure']
    );
  });

  it('accepts freeform text answers for open questions without optionId, and never for tool approvals', async () => {
    const question = normalizeInteraction({
      interactionId: 'q-1',
      subject: { turnId: 'turn_0' },
      request: {
        kind: 'question',
        prompt: 'What altitude should we inspect at?',
        allowFreeform: true,
        options: [],
      },
    });
    deps.store = { load: async () => ({ agent: 'assistant', sessionId: 'wrun_1', turn: { pending: [question] } }) };

    // Blank freeform text is rejected
    const blank = await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'q-1', text: '   ' }]);
    assert.deepEqual(blank.stale, [{ requestId: 'q-1', reason: 'invalid_option' }]);
    assert.deepEqual(log, []);

    // Non-empty freeform text is delivered with no optionId and no flight audit
    const ok = await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'q-1', text: '  40 m AGL  ' }]);
    assert.deepEqual(ok.sent, ['q-1']);
    assert.deepEqual(log, [['post', 'wrun_1', [{ requestId: 'q-1', text: '40 m AGL' }]], ['relay.ensure']]);
  });

  it('refuses bare freeform text on a tool-approval even if allowFreeform is set', async () => {
    const approval = normalizeInteraction(
      {
        interactionId: 'a-1',
        subject: { callId: 'call-1' },
        request: {
          kind: 'approval',
          prompt: 'Approve start_mission?',
          allowFreeform: true,
          options: [
            { id: 'approve', label: 'Approve' },
            { id: 'deny', label: 'Deny' },
          ],
        },
      },
      { 'call-1': { name: 'multiuav-gcs__start_mission', input: { deviceId: 1 } } }
    );
    deps.store = { load: async () => ({ agent: 'assistant', sessionId: 'wrun_1', turn: { pending: [approval] } }) };

    const result = await EveOrchestrator.respondToInput(CHAT, [{ requestId: 'a-1', text: 'yes go ahead' }]);
    assert.deepEqual(result.sent, []);
    assert.deepEqual(result.stale, [{ requestId: 'a-1', reason: 'invalid_option' }]);
    assert.deepEqual(log, []);
  });
});

describe('EveOrchestrator.getPendingApprovals', () => {
  it('serves the approvals still open from the stored turn, so a reload does not lose them', async () => {
    const pending = await EveOrchestrator.getPendingApprovals(CHAT);

    assert.equal(pending.length, 1);
    assert.equal(pending[0].requestId, 'aitxt-1');
    assert.equal(pending[0].chatId, CHAT);
    assert.deepEqual(
      pending[0].options.map((o) => o.id),
      ['approve', 'deny']
    );
  });

  it('is empty when the chat has no turn', async () => {
    deps.store = { load: async () => ({ agent: 'assistant', sessionId: 'wrun_1', turn: null }) };
    assert.deepEqual(await EveOrchestrator.getPendingApprovals(CHAT), []);
  });
});

describe('EveOrchestrator.getTurnStatus', () => {
  const statusWith = async (t, stored) => {
    t.mock.method(EveOrchestrator, 'resumeChat', async () => {});
    deps.store = {
      load: async () => ({ agentName: 'planner_sandbox', sessionId: 'session_1', turn: null, ...stored }),
    };
    return EveOrchestrator.getTurnStatus(CHAT);
  };

  it('says how the last turn ended, with the reason, activity, and session', async (t) => {
    assert.deepEqual(await statusWith(t, { turn: { phase: 'failed', error: 'model overloaded' } }), {
      status: 'error',
      activity: { phase: 'idle', label: null },
      error: 'model overloaded',
      agent: 'planner_sandbox',
      sessionId: 'session_1',
    });
    for (const [phase, status] of [
      ['completed', 'done'],
      ['cancelled', 'cancelled'],
      ['awaiting_input', 'waiting'],
      ['running', 'running'],
    ]) {
      assert.equal((await statusWith(t, { turn: { phase } })).status, status);
    }
  });

  it('reports running/planning activity so the client can rehydrate it after a reload', async (t) => {
    const planning = await statusWith(t, {
      turn: { phase: 'running', tasks: { t1: 'planner_sandbox' } },
    });
    assert.equal(planning.status, 'running');
    assert.deepEqual(planning.activity, { phase: 'planning', label: 'planner_sandbox' });

    const waiting = await statusWith(t, { turn: { phase: 'awaiting_input' } });
    assert.deepEqual(waiting.activity, { phase: 'awaiting_input', label: null });
  });

  it('is idle when nothing was ever sent', async (t) => {
    assert.equal((await statusWith(t, { sessionId: null })).status, 'idle');
  });

  it('is running while a reader works, though the stored turn is still the previous one', async (t) => {
    running = true;
    const status = await statusWith(t, { turn: { phase: 'failed', error: 'the previous turn' } });
    assert.equal(status.status, 'running');
    assert.equal(status.error, null);
  });

  it('a child parked on a person is waiting, though its reader never stops', async (t) => {
    running = true;
    assert.equal((await statusWith(t, { parentChatId: 'p', turn: { phase: 'awaiting_input' } })).status, 'waiting');
  });
});
