import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { createChatBody, resolveDraftAgent, sameAgent } from '../../../client/src/common/util/chatAgents.js';

// The client has no test runner: the pure part of the agent picker of the chat panel is tested from here.
const catalog = {
  default: 'default',
  defaultEngine: 'legacy',
  agents: [
    { name: 'default', engine: 'legacy', suggestions: [] },
    { name: 'agv', engine: 'legacy', suggestions: [] },
    { name: 'monitor', engine: 'eve', suggestions: [] },
    { name: 'default', engine: 'eve', suggestions: [] }, // same name in the other engine
  ],
};

describe('which agent a new chat starts with', () => {
  test('the one the server preselects, when nothing was picked', () => {
    assert.deepEqual(resolveDraftAgent(catalog, null), catalog.agents[0]);
  });

  test('the preselected one is told by engine too: CHAT_DEFAULT_AGENT may be the eve namesake', () => {
    const eveDefault = { ...catalog, defaultEngine: 'eve' };
    assert.deepEqual(resolveDraftAgent(eveDefault, null), catalog.agents[3]);
  });

  test('the pick wins, with its own engine', () => {
    assert.deepEqual(resolveDraftAgent(catalog, { name: 'monitor', engine: 'eve' }), catalog.agents[2]);
    assert.deepEqual(resolveDraftAgent(catalog, { name: 'default', engine: 'eve' }), catalog.agents[3]);
  });

  test('a pick that is no longer in the list (the server changed) falls back to the default', () => {
    assert.deepEqual(resolveDraftAgent(catalog, { name: 'gone', engine: 'eve' }), catalog.agents[0]);
  });

  test('a default that is not in the list falls back to the first agent', () => {
    assert.deepEqual(resolveDraftAgent({ ...catalog, default: 'nope' }, null), catalog.agents[0]);
  });

  test('without a list (not loaded yet, or empty) there is no agent', () => {
    assert.equal(resolveDraftAgent(null, null), null);
    assert.equal(resolveDraftAgent({ agents: [] }, { name: 'a', engine: 'legacy' }), null);
  });

  test('an older server that sends no defaultEngine is a legacy default', () => {
    const { defaultEngine, ...older } = catalog;
    assert.equal(defaultEngine, 'legacy');
    assert.deepEqual(resolveDraftAgent(older, null), catalog.agents[0]);
  });
});

describe('the request that creates the chat', () => {
  test('a legacy agent is a bare name: the engine is the server\'s business', () => {
    assert.deepEqual(createChatBody({ name: 'agv', engine: 'legacy' }), { agent: 'agv' });
  });

  test('an eve agent opts in to the engine explicitly, so a namesake legacy agent never wins', () => {
    assert.deepEqual(createChatBody({ name: 'default', engine: 'eve' }), {
      engine: 'eve',
      agent: 'default',
      name: 'Eve chat',
    });
  });

  test('no agent yet: an empty body, a legacy chat on the default profile', () => {
    assert.deepEqual(createChatBody(null), {});
  });
});

test('two agents are the same only with the same engine and name', () => {
  assert.equal(sameAgent({ name: 'a', engine: 'eve' }, { name: 'a', engine: 'eve' }), true);
  assert.equal(sameAgent({ name: 'a', engine: 'eve' }, { name: 'a', engine: 'legacy' }), false);
  assert.equal(sameAgent(null, { name: 'a', engine: 'eve' }), false);
});
