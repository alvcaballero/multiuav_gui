import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { contextOf, inputLimitOf } from '../../models/chat/contextWindow.js';

describe('inputLimitOf', () => {
  it('knows the models in use, as each provider (and eve) names them', () => {
    const known = {
      'gpt-5-mini-2025-08-07': 272_000,
      'gpt-5.1': 272_000,
      'openai/gpt-5.1': 272_000,
      'gpt-5.4': 922_000,
      'gpt-5.4-mini': 272_000,
      'openai/gpt-6.1-terra': 922_000,
      'gemini-2.5-flash': 1_000_000,
      'gemini-3-flash-preview': 1_000_000,
      'gemini-3.1-pro-preview': 1_000_000,
      'claude-haiku-4-5-20251001': 200_000,
      'claude-sonnet-4-6': 1_000_000,
      'anthropic/claude-opus-5.6': 1_000_000,
    };
    for (const [model, limit] of Object.entries(known)) assert.equal(inputLimitOf(model), limit, model);
  });

  it('does not guess the others', () => {
    for (const model of ['bartowski/Qwen2.5-7B-Instruct-GGUF:Q4_K_M', 'gpt-7', 'gemini-2.5-flash-image', '', null]) {
      assert.equal(inputLimitOf(model), null, String(model));
    }
  });
});

describe('contextOf', () => {
  it('is what the last request of the conversation sent, not the sum', () => {
    const requests = [
      { model: 'gpt-5.1', input: 1000 },
      { model: 'gpt-5.1', input: 3000 },
      { model: null, input: 9000 }, // eve: the run that writes a context summary
      { model: 'gpt-5.1', input: 0 }, // a request whose usage the provider did not report
    ];
    assert.deepEqual(contextOf(requests), { tokens: 3000, limit: 272_000, model: 'gpt-5.1' });
  });

  it('is null before the first request', () => {
    assert.equal(contextOf([]), null);
  });
});
