import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { toInputRequest } from '../../models/chat/legacy/toolApprovalStore.js';
import { normalizeInteraction } from '../../models/chat/eve/eveEvents.js';
import {
  activityText,
  allowsFreeform,
  displayToolName,
  formatCountdown,
  isFlightApproval,
  isTimed,
  optionsOf,
  requestTitle,
  resolvedOutcome,
  secondsLeft,
  splitOptions,
} from '../../../client/src/common/util/inputRequest.js';

// The card renders a request without knowing which engine produced it. The client has no test
// runner, so the logic that decides what the card shows lives in a pure module and is checked
// here against the REAL output of both servers (`toInputRequest` and `normalizeInteraction`).

const legacyRow = {
  requestId: 'req-legacy',
  chatId: 'chat-1',
  callId: 'call-1',
  toolName: 'start_mission',
  input: { uav: 3, altitude: 40 },
  inputHash: 'sha256:' + 'a'.repeat(64),
  status: 'pending',
  expiresAt: new Date(Date.now() + 120_000),
};

// What eve 1.21 opens for a gated call (`interaction.opened`), with the call it gates.
const eveRequest = normalizeInteraction(
  {
    interactionId: 'int-1',
    subject: { callId: 'call-1' },
    request: {
      kind: 'approval',
      prompt: 'Approve Multiuav gcs: Start mission?',
      options: [
        { id: 'approve', label: 'Approve', style: 'primary' },
        { id: 'deny', label: 'Deny', style: 'danger' },
      ],
    },
  },
  { 'call-1': { name: 'multiuav-gcs__start_mission', input: { deviceId: 2 } } }
);

describe('what the approval card shows, for both engines', () => {
  it('a legacy request keeps its expiry and carries the options the card needs', () => {
    const request = toInputRequest(legacyRow);

    assert.equal(isTimed(request), true);
    assert.deepEqual(splitOptions(request).affirmative, { id: 'approve', label: 'Approve & execute' });
    assert.deepEqual(
      splitOptions(request).negatives.map((o) => o.id),
      ['deny']
    );
    assert.equal(isFlightApproval(request), true);
    assert.equal(requestTitle(request), 'start_mission');
  });

  it('an eve request has no expiry and answers with the options eve sent', () => {
    assert.equal(isTimed(eveRequest), false);
    assert.equal(isFlightApproval(eveRequest), true);
    assert.equal(splitOptions(eveRequest).affirmative.id, 'approve');
    assert.deepEqual(
      splitOptions(eveRequest).negatives.map((o) => o.id),
      ['deny']
    );
  });

  it('names an eve tool by the tool, not by the MCP server prefix', () => {
    assert.equal(displayToolName('multiuav-gcs__start_mission'), 'start_mission');
    assert.equal(requestTitle(eveRequest), 'start_mission');
    assert.equal(displayToolName('start_mission'), 'start_mission');
    assert.equal(displayToolName(null), null);
  });

  it('shows a usage budget as a question, not as an aircraft alarm, with its own prompt', () => {
    const limit = normalizeInteraction({
      interactionId: 'lim',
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

    assert.equal(isFlightApproval(limit), false);
    assert.equal(requestTitle(limit), 'This session has hit its usage limit.');
    assert.equal(splitOptions(limit).affirmative.id, 'approve');
  });

  it('falls back to the legacy pair for a request that predates `options`', () => {
    assert.deepEqual(
      optionsOf({ requestId: 'old' }).map((o) => o.id),
      ['approve', 'deny']
    );
  });

  it('counts down only what expires, and never shows a negative time', () => {
    const now = 1_000_000;
    assert.equal(secondsLeft(new Date(now + 65_000), now), 65);
    assert.equal(secondsLeft(new Date(now - 5_000), now), 0);
    assert.equal(formatCountdown(65), '1:05');
    assert.equal(formatCountdown(0), '0:00');
  });

  it('says what a turn is doing, and says nothing when it is idle or waiting for the operator', () => {
    assert.equal(activityText({ phase: 'running', label: null }), 'Thinking…');
    assert.equal(
      activityText({ phase: 'planning', label: 'request_mission_plan' }),
      'Working on request_mission_plan…'
    );
    assert.equal(activityText({ phase: 'planning', label: 'planner_sandbox' }), 'Working on planner_sandbox…');
    assert.equal(activityText({ phase: 'awaiting_input', label: null }), null);
    assert.equal(activityText(null), null);
  });
});

describe('resolvedOutcome: what the transcript says happened to a request', () => {
  it('reads the operator\'s own answer', () => {
    assert.equal(resolvedOutcome('approved', { optionId: 'approve', text: null }), 'approved');
    assert.equal(resolvedOutcome('denied', { optionId: 'deny', text: null }), 'rejected');
    assert.equal(resolvedOutcome('cancelled', { optionId: 'cancel', text: null }), 'rejected');
  });

  it('calls a rejection with an instruction a redirect', () => {
    assert.equal(
      resolvedOutcome('denied', { optionId: 'deny', text: 'start from WP3' }),
      'redirected',
    );
  });

  it('lets the server override when the request never took', () => {
    assert.equal(resolvedOutcome('expired', { optionId: 'approve', text: null }), 'expired');
    assert.equal(resolvedOutcome('invalid', { optionId: 'approve', text: null }), 'invalid');
  });

  it('falls back on the server outcome when there was no answer from this client', () => {
    assert.equal(resolvedOutcome('approved', undefined), 'approved');
    assert.equal(resolvedOutcome('denied', undefined), 'rejected');
    assert.equal(resolvedOutcome('expired', undefined), 'expired');
    assert.equal(resolvedOutcome(undefined, undefined), 'rejected');
  });

  it('supports freeform questions with empty options without falling back to Approve/Deny', () => {
    const openQuestion = normalizeInteraction({
      interactionId: 'q-1',
      subject: { turnId: 'turn_0' },
      request: {
        kind: 'question',
        prompt: 'Which turbine should we inspect first?',
        allowFreeform: true,
        options: [],
      },
    });

    assert.equal(isFlightApproval(openQuestion), false);
    assert.equal(allowsFreeform(openQuestion), true);
    assert.deepEqual(optionsOf(openQuestion), []);
    assert.deepEqual(splitOptions(openQuestion), { affirmative: null, negatives: [] });
    assert.equal(allowsFreeform(eveRequest), false);
  });

  it('never reports an approval nobody gave', () => {
    // An unknown outcome and no answer must not read as approved: fail toward "not sent".
    assert.equal(resolvedOutcome('answered', undefined), 'rejected');
  });

  it('marks a freeform question reply as answered', () => {
    assert.equal(resolvedOutcome('approved', { optionId: undefined, text: 'Turbine B3' }), 'answered');
  });
});
