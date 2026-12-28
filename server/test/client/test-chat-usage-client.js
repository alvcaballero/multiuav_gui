import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { cachedPercent, formatTokens, summarizeUsage } from '../../../client/src/common/util/chatUsage.js';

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

  test('nothing to show: not loaded, or a chat with no recorded usage', () => {
    assert.equal(summarizeUsage(null), null);
    assert.equal(summarizeUsage({ totals: { ...totals, total: 0 }, subagents: { total: 0, chats: 1 } }), null);
    assert.equal(summarizeUsage({ totals, subagents: { total: 0, chats: 1 } }).subagents, null);
  });
});
