import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import {
  activityOf,
  initialTurnState,
  isReadComplete,
  normalizeInteraction,
  reduceEvent,
  toAuditOutcome,
  TURN_PHASE,
} from '../../models/chat/eve/eveEvents.js';
import { fact, loadEveFixture } from '../helpers/eveStream.js';

/** Runs events through the reducer; returns the last state and every effect, in order. */
const run = (events, state = initialTurnState()) => {
  const effects = [];
  const phases = [];
  for (const event of events) {
    const result = reduceEvent(state, event);
    state = result.state;
    effects.push(...result.effects);
    phases.push(state.phase);
  }
  return { state, effects, phases };
};

const kinds = (effects) => effects.map((effect) => effect.kind);
const turnEnd = (effects) => effects.find((effect) => effect.kind === 'turn_end');

describe('eve reducer — a turn with an MCP call (real capture, eve 1.21)', () => {
  const events = loadEveFixture('turn-tools');
  const { state, effects } = run(events);

  it('ends the turn on turn.settled and is done reading', () => {
    assert.equal(state.phase, TURN_PHASE.COMPLETED);
    assert.equal(state.settled, true);
    assert.equal(isReadComplete(state), true);
  });

  it('answers with the reply part turn.settled names, never with the narration', () => {
    const texts = events.filter((e) => e.type === 'content.completed');
    const narration = texts.find((e) => e.data.phase === 'narration').data.value;
    const reply = texts.find((e) => e.data.phase === 'reply').data.value;
    assert.equal(turnEnd(effects).finalText, reply);
    assert.notEqual(turnEnd(effects).finalText, narration);
  });

  it('shows the MCP call and hides eve__search, the agent looking up its own tools', () => {
    const calls = effects.filter((e) => e.kind === 'tool_call');
    assert.deepEqual(
      calls.map((c) => c.name),
      ['multiuav-gcs__get_devices']
    );
    assert.equal(calls[0].isSubagent, false);
    const results = effects.filter((e) => e.kind === 'tool_result');
    assert.equal(results.length, 1, 'the hidden call has no result either');
    assert.equal(results[0].name, 'multiuav-gcs__get_devices', 'the result is named after its call');
    assert.equal(results[0].isError, false);
    assert.match(results[0].output, /device/);
  });

  it('ignores the progress records (deltas)', () => {
    const noise = events.filter((e) => ['content.delta', 'call.input'].includes(e.type));
    assert.ok(noise.length > 0, 'the capture must carry deltas for this to mean anything');
    assert.deepEqual(run(noise, initialTurnState({ phase: TURN_PHASE.RUNNING })).effects, []);
  });
});

describe('eve reducer — the next turn of the same session (real capture)', () => {
  const first = run(loadEveFixture('turn-tools'));
  const { state, effects } = run(loadEveFixture('turn-followup'), first.state);

  it('starts clean and answers with its own reply, not the previous one', () => {
    assert.equal(state.phase, TURN_PHASE.COMPLETED);
    const end = turnEnd(effects);
    assert.ok(end.finalText);
    assert.notEqual(end.finalText, turnEnd(first.effects).finalText);
  });
});

describe('eve reducer — a subagent (synthetic, v27 shapes)', () => {
  const events = loadEveFixture('subagent.synthetic');
  const { state, effects } = run(events);

  it('discovers the child session from child.opened', () => {
    assert.deepEqual(
      effects.find((e) => e.kind === 'child_session'),
      { kind: 'child_session', sessionId: 'session_CHILD', name: 'planner_sandbox', callId: 'call_PLAN', taskId: null }
    );
  });

  it('projects the subagent call by its capability name', () => {
    const call = effects.find((e) => e.kind === 'tool_call');
    assert.equal(call.name, 'planner_sandbox');
    assert.equal(call.isSubagent, true);
  });

  it('turns the task into start/end effects and the planning label', () => {
    assert.deepEqual(
      effects.filter((e) => e.kind === 'task').map((t) => t.status),
      ['started', 'completed']
    );
    const during = run(events.slice(0, events.findIndex((e) => e.type === 'task.started') + 1));
    assert.deepEqual(activityOf(during.state), { phase: 'planning', label: 'planner_sandbox' });
    assert.deepEqual(activityOf(state), { phase: 'idle', label: null });
  });

  it('answers with the reply, after the task', () => {
    assert.equal(turnEnd(effects).finalText, 'Listo: el plan 42 está persistido en la GCS.');
  });

  it('ignores a child.opened without a session', () => {
    assert.deepEqual(run([fact('child.opened', { name: 'x' })]).effects, []);
  });
});

describe('eve reducer — a tool approval (synthetic, v27 shapes)', () => {
  const pending = loadEveFixture('approval-pending.synthetic');
  const denied = loadEveFixture('approval-denied.tail.synthetic');
  const steered = loadEveFixture('approval-steered.tail.synthetic');

  it('PARKS on turn.paused while the approval is open', () => {
    const { state, effects } = run(pending);
    assert.equal(state.phase, TURN_PHASE.AWAITING_INPUT);
    assert.equal(isReadComplete(state), true, 'the reader must stop here, not hang');
    assert.ok(!kinds(effects).includes('turn_end'));
    assert.equal(state.pending.length, 1);
  });

  it('shows the approval with eve options and the exact input of the call it gates', () => {
    const { effects } = run(pending);
    const [request] = effects.find((e) => e.kind === 'input_requested').requests;
    assert.equal(request.requestId, 'int_SYN1', 'requestId is eve interactionId');
    assert.equal(request.kind, 'tool-approval');
    assert.equal(request.source, 'eve');
    assert.deepEqual(
      request.options.map((o) => o.id),
      ['approve', 'deny']
    );
    assert.equal(request.toolName, 'multiuav-gcs__start_mission');
    assert.deepEqual(request.action, {
      kind: 'tool-call',
      callId: 'call_SYN1',
      toolName: 'multiuav-gcs__start_mission',
      input: { deviceId: 2 },
    });
    assert.equal(request.expiresAt, undefined);
  });

  it('resumes after a denial, ties the rejected call to it and finishes the turn', () => {
    const { state, effects, phases } = run(denied, run(pending).state);

    assert.ok(phases.includes(TURN_PHASE.RUNNING), 'settling the last open interaction unparks the turn');
    const { resolutions } = effects.find((e) => e.kind === 'input_resolved');
    assert.equal(resolutions[0].outcome, 'declined');
    assert.equal(toAuditOutcome(resolutions[0].outcome, resolutions[0].response), 'denied');
    assert.equal(resolutions[0].response.text, 'No ejecutar');
    assert.equal(resolutions[0].request.kind, 'tool-approval');

    const result = effects.find((e) => e.kind === 'tool_result');
    assert.equal(result.status, 'rejected');
    assert.equal(result.isError, true);
    assert.equal(result.requestId, 'int_SYN1', 'the result is tied back to the decision on it');
    assert.equal(result.name, 'multiuav-gcs__start_mission');

    assert.equal(state.phase, TURN_PHASE.COMPLETED);
    assert.deepEqual(state.pending, []);
    assert.equal(turnEnd(effects).finalText, 'No inicié la misión: la rechazaste.');
  });

  it('reads free text sent during an approval as a withdrawal, which approves nothing', () => {
    const { state, effects } = run(steered, run(pending).state);
    const { resolutions } = effects.find((e) => e.kind === 'input_resolved');
    assert.equal(resolutions[0].outcome, 'withdrawn');
    assert.equal(toAuditOutcome('withdrawn'), 'ignored');
    assert.equal(state.phase, TURN_PHASE.RUNNING, 'the turn goes on with the new message');
  });

  it('maps every settled outcome to the audit vocabulary', () => {
    assert.equal(toAuditOutcome('accepted', { optionId: 'approve' }), 'approved');
    assert.equal(toAuditOutcome('accepted', { optionId: 'deny' }), 'denied');
    assert.equal(toAuditOutcome('declined'), 'denied');
    assert.equal(toAuditOutcome('interrupted'), 'cancelled');
    assert.equal(toAuditOutcome('abandoned'), 'cancelled');
    assert.equal(toAuditOutcome('expired'), 'expired');
    assert.equal(toAuditOutcome('invalid'), 'invalid');
    assert.equal(toAuditOutcome('something-new'), null);
  });

  it('does not park on a turn.paused when nothing is open (it resumed past the answer)', () => {
    const { state } = run([fact('turn.started', { turnId: 't' }), fact('turn.paused', { awaiting: [] })]);
    assert.equal(state.phase, TURN_PHASE.RUNNING);
  });

  it('closes the open approvals when the turn is cancelled, so no card outlives it', () => {
    const { effects, state } = run(
      [fact('turn.settled', { turnId: 'turn_0', outcome: 'cancelled' })],
      run(pending).state
    );
    const resolved = effects.find((e) => e.kind === 'input_resolved');
    assert.equal(resolved.derived, true);
    assert.equal(resolved.resolutions[0].requestId, 'int_SYN1');
    assert.equal(resolved.resolutions[0].outcome, 'cancelled');
    assert.equal(state.phase, TURN_PHASE.CANCELLED);
    assert.deepEqual(state.pending, []);
  });

  it('does not duplicate an interaction it sees twice', () => {
    const opened = pending.find((e) => e.type === 'interaction.opened');
    const { state, effects } = run([opened, opened]);
    assert.equal(state.pending.length, 1);
    assert.equal(effects.length, 1);
  });
});

describe('eve reducer — relayed and non-tool interactions', () => {
  it('takes the tool and input of a request relayed from a child from its origin', () => {
    const request = normalizeInteraction({
      interactionId: 'int_parent',
      subject: { callId: 'call_PLAN' },
      origin: {
        sessionId: 'session_CHILD',
        interactionId: 'int_child',
        call: { callId: 'call_child', name: 'multiuav-gcs__load_mission_to_uav', input: { planId: 42 } },
      },
      request: { kind: 'approval', prompt: 'Approve?', options: [{ id: 'approve' }, { id: 'deny' }] },
    });
    assert.equal(request.kind, 'tool-approval');
    assert.equal(request.toolName, 'multiuav-gcs__load_mission_to_uav');
    assert.deepEqual(request.action.input, { planId: 42 });
    assert.deepEqual(request.origin, { sessionId: 'session_CHILD', interactionId: 'int_child' });
  });

  it('a budget request is not a tool approval and still gets its options', () => {
    const request = normalizeInteraction({
      interactionId: 'lim-1',
      subject: { turnId: 'turn_0' },
      request: {
        kind: 'budget',
        prompt: 'Usage limit',
        options: [{ id: 'approve', label: 'Approve' }, { id: 'deny' }],
      },
    });
    assert.equal(request.kind, 'budget');
    assert.equal(request.action, null);
    assert.deepEqual(
      request.options.map((o) => o.label),
      ['Approve', 'deny']
    );
  });
});

describe('eve reducer — edges', () => {
  it('fails the turn on turn.settled {outcome:"failed"} and carries the reason', () => {
    const { state, effects } = run([
      fact('turn.started', { turnId: 't' }),
      fact('turn.settled', { turnId: 't', outcome: 'failed', error: { code: 'model_error', message: 'boom' } }),
    ]);
    assert.equal(state.phase, TURN_PHASE.FAILED);
    assert.equal(turnEnd(effects).error, 'boom');
    assert.equal(turnEnd(effects).finalText, '');
  });

  it('falls back to the last text when the turn names no reply part', () => {
    const { effects } = run([
      fact('turn.started', { turnId: 't' }),
      fact('content.completed', { partId: 'p', kind: 'text', phase: 'narration', value: 'hola' }),
      fact('turn.settled', { turnId: 't', outcome: 'completed' }),
    ]);
    assert.equal(turnEnd(effects).finalText, 'hola');
  });

  it('starts each turn clean, so a silent turn does not repeat the last answer', () => {
    const first = run([
      fact('turn.started', { turnId: 't0' }),
      fact('content.completed', { partId: 'p', kind: 'text', phase: 'reply', value: 'viejo' }),
      fact('turn.settled', { turnId: 't0', outcome: 'completed', reply: ['p'] }),
    ]);
    const second = run(
      [fact('turn.started', { turnId: 't1' }), fact('turn.settled', { turnId: 't1', outcome: 'completed' })],
      first.state
    );
    assert.equal(turnEnd(second.effects).finalText, '');
  });

  it('ends the wait when eve refuses a message that never started a turn', () => {
    const { state, effects } = run([fact('delivery.settled', { deliveryId: 'd', outcome: 'refused', reason: 'busy' })]);
    assert.equal(state.phase, TURN_PHASE.FAILED);
    assert.match(turnEnd(effects).error, /refused: busy/);
  });

  it('ignores the settlement of a delivery that joined a turn', () => {
    const { state } = run([fact('delivery.settled', { deliveryId: 'd', outcome: 'handled', turnId: 't' })]);
    assert.equal(state.phase, TURN_PHASE.IDLE);
  });

  it('ends an open turn when the session ends under it', () => {
    const { state, effects } = run([
      fact('turn.started', { turnId: 't' }),
      fact('session.ended', { outcome: 'failed', error: { code: 'x', message: 'gone' } }),
    ]);
    assert.equal(state.phase, TURN_PHASE.FAILED);
    assert.equal(turnEnd(effects).error, 'gone');
    assert.equal(isReadComplete(state), true);
  });

  it('hides skill loads and control calls', () => {
    const { effects } = run([
      fact('call.requested', { callId: 'c1', owner: {}, capability: { kind: 'skill', name: 'mission-planning' } }),
      fact('call.settled', { callId: 'c1', outcome: 'completed', output: 'skill text' }),
      fact('call.requested', { callId: 'c2', owner: {}, capability: { kind: 'control', name: 'wait' } }),
    ]);
    assert.deepEqual(effects, []);
  });
});
