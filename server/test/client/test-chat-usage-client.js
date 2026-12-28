import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  cachedPercent,
  eveModelLabel,
  formatTokens,
  summarizeUsage,
} from '../../../client/src/common/util/chatUsage.js';

const totals = { input: 1000, cached: 900, output: 50, reasoning: 0, total: 1050, requests: 3 };

describe('token usage of a chat, as the panel shows it', () => {
  test('counts are compact, with three significant digits', () => {
    assert.equal(formatTokens(950), '950');
    assert.equal(formatTokens(5685), '5.69K');
    assert.equal(formatTokens(2679902), '2.68M');
    assert.equal(formatTokens(undefined), '0');
  });

  test('the cached share does not divide by zero', () => {
    assert.equal(cachedPercent(totals), 90);
    assert.equal(cachedPercent({ input: 0, cached: 0 }), 0);
  });

  test('the total includes the subagents; input and output are the chat alone', () => {
    const summary = summarizeUsage({ totals, subagents: { total: 500, chats: 2, requests: 4 }, turns: [] });
    assert.equal(summary.total, 1550);
    assert.equal(summary.requests, 7);
    assert.equal(summary.input, 1000);
    assert.deepEqual(summary.subagents, { total: 500, chats: 2 });
  });

  test('turns are numbered as they ran and listed newest first', () => {
    const { turns } = summarizeUsage({ totals, turns: [{ turnId: 'a' }, { turnId: 'b' }] });
    assert.deepEqual(
      turns.map(({ turnId, number }) => [turnId, number]),
      [
        ['b', 2],
        ['a', 1],
      ]
    );
  });

  test('the context warns from 80% of the limit, and has no percent when the limit is not known', () => {
    const contextFor = (context) => summarizeUsage({ totals, context }).context;
    assert.deepEqual(contextFor({ tokens: 263_787, limit: 272_000 }), {
      tokens: 263_787,
      limit: 272_000,
      percent: 97,
      warning: true,
    });
    assert.equal(contextFor({ tokens: 79, limit: 100 }).warning, false);
    assert.equal(contextFor({ tokens: 80, limit: 100 }).warning, true);
    assert.deepEqual(contextFor({ tokens: 6000, limit: null }), {
      tokens: 6000,
      limit: null,
      percent: null,
      warning: false,
    });
    assert.equal(contextFor(undefined), null);
  });

  test('an eve chat is labelled with the provider and model of its last request', () => {
    const { model } = summarizeUsage({ totals, context: { tokens: 10, limit: null, model: 'openai/gpt-5.1' } });
    assert.equal(eveModelLabel(model), 'eve · openai · gpt-5.1');
    assert.equal(eveModelLabel('llamacpp/unsloth/qwen'), 'eve · llamacpp · unsloth/qwen');
    assert.equal(eveModelLabel(summarizeUsage({ totals }).model), 'eve');
    assert.equal(eveModelLabel(undefined), 'eve');
  });

  test('nothing to show: not loaded, or a chat with no recorded usage', () => {
    assert.equal(summarizeUsage(null), null);
    assert.equal(summarizeUsage({ totals: { ...totals, total: 0 }, subagents: { total: 0, chats: 1 } }), null);
    assert.equal(summarizeUsage({ totals, subagents: { total: 0, chats: 1 } }).subagents, null);
  });
});
