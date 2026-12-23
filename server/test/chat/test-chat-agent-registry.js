import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { createChatAgentRegistry, ChatAgentError } from '../../models/chat/chatAgentRegistry.js';

// The registry of the agents a person can start a chat with (legacy profiles + eve agents), built here with its own
// agents and config so nothing depends on the environment of the test.
const profiles = {
  default: { description: 'General', suggestions: ['What is flying?'] },
  defaultFast: { description: 'Fast', suggestions: [] },
  agv: { description: 'Ground vehicles', suggestions: ['Move the rover'] },
};
const everyProfile = { ...profiles, planner: {}, 'verification-mission': {} };
const eveAgents = { assistant: 'http://localhost:2000/eve', monitor: 'http://localhost:2001/eve' };

const make = (overrides = {}) => {
  const warnings = [];
  const registry = createChatAgentRegistry({
    profiles,
    everyProfile,
    eveAgents,
    eveEnabled: true,
    eveDefault: 'assistant',
    legacyDefault: 'default',
    configuredDefault: '',
    log: { warn: (message) => warnings.push(message) },
    ...overrides,
  });
  return { registry, warnings };
};

const refusal = (fn, pattern) =>
  assert.throws(fn, (error) => {
    assert.ok(error instanceof ChatAgentError, `a ChatAgentError, got ${error}`);
    assert.equal(error.status, 400);
    assert.match(error.message, pattern);
    return true;
  });

describe('the list of agents', () => {
  test('the legacy agents first, in order, then the eve ones, each with its engine', () => {
    const { registry } = make();
    assert.deepEqual(
      registry.list().map(({ name, engine }) => `${engine}:${name}`),
      ['legacy:default', 'legacy:defaultFast', 'legacy:agv', 'eve:assistant', 'eve:monitor']
    );
  });

  test('a legacy agent carries its description and starter prompts; an eve one has none to show', () => {
    const { registry } = make();
    const [first] = registry.list();
    assert.deepEqual([first.description, first.suggestions], ['General', ['What is flying?']]);
    const monitor = registry.list().find((agent) => agent.name === 'monitor');
    assert.deepEqual([monitor.description, monitor.suggestions], ['', []]);
  });

  test('with eve off only the legacy agents are listed', () => {
    const { registry } = make({ eveEnabled: false });
    assert.deepEqual(
      registry.list().map((agent) => agent.engine),
      ['legacy', 'legacy', 'legacy']
    );
  });
});

describe('the default agent', () => {
  test('is the legacy default profile when nothing is configured', () => {
    const { registry } = make();
    assert.deepEqual(registry.describe(), { default: 'default', defaultEngine: 'legacy', agents: registry.list() });
  });

  test('CHAT_DEFAULT_AGENT may name an eve agent', () => {
    const { registry } = make({ configuredDefault: 'monitor' });
    assert.deepEqual(registry.defaultAgent(), { name: 'monitor', engine: 'eve' });
    assert.equal(registry.describe().defaultEngine, 'eve');
  });

  test('a name that matches no agent falls back to the first one and says so, once', () => {
    const { registry, warnings } = make({ configuredDefault: 'nope' });
    assert.deepEqual(registry.defaultAgent(), { name: 'default', engine: 'legacy' });
    registry.describe();
    registry.describe();
    assert.equal(warnings.length, 1);
    assert.match(warnings[0], /CHAT_DEFAULT_AGENT='nope' matches no agent/);
  });

  test('an eve agent configured while eve is off is not a match', () => {
    const { registry, warnings } = make({ eveEnabled: false, configuredDefault: 'monitor' });
    assert.deepEqual(registry.defaultAgent(), { name: 'default', engine: 'legacy' });
    assert.equal(warnings.length, 1);
  });

  test('with no agent at all there is no default', () => {
    const { registry } = make({ profiles: {}, eveEnabled: false });
    assert.equal(registry.defaultAgent(), null);
    assert.deepEqual(registry.describe(), { default: 'default', defaultEngine: 'legacy', agents: [] });
  });
});

describe('choosing the agent of a new chat', () => {
  test('nothing asked is a legacy chat on the default profile, never CHAT_DEFAULT_AGENT', () => {
    const { registry } = make({ configuredDefault: 'monitor' });
    assert.deepEqual(registry.choose({}), { engine: 'legacy', name: null });
    assert.deepEqual(registry.choose(), { engine: 'legacy', name: null });
  });

  test('a bare agent name runs on the engine the list says', () => {
    const { registry } = make();
    assert.deepEqual(registry.choose({ agent: 'agv' }), { engine: 'legacy', name: 'agv' });
    assert.deepEqual(registry.choose({ agent: 'monitor' }), { engine: 'eve', name: 'monitor' });
  });

  test('an unknown agent is refused and the available ones are listed', () => {
    const { registry } = make();
    refusal(() => registry.choose({ agent: 'nope' }), /Unknown agent 'nope'\. Available: default, defaultFast, agv, assistant, monitor/);
  });

  test('engine eve with no agent is the eve default, never a legacy chat', () => {
    const { registry } = make({ eveDefault: 'monitor', configuredDefault: 'agv' });
    assert.deepEqual(registry.choose({ engine: 'eve' }), { engine: 'eve', name: 'monitor' });
  });

  test('engine eve with a name that eve is not configured for is refused', () => {
    const { registry } = make();
    refusal(() => registry.choose({ engine: 'eve', agent: 'agv' }), /Unknown eve agent 'agv'\. Configured: assistant, monitor/);
  });

  test('engine eve while eve is off is refused, and any other engine is invalid', () => {
    refusal(() => make({ eveEnabled: false }).registry.choose({ engine: 'eve' }), /disabled/);
    refusal(() => make().registry.choose({ engine: 'legacy' }), /Invalid engine 'legacy'/);
  });

  test('agentProfile takes ANY legacy profile, also the ones a user is not offered', () => {
    const { registry } = make();
    assert.deepEqual(registry.choose({ agentProfile: 'planner' }), { engine: 'legacy', name: 'planner' });
    refusal(() => registry.choose({ agentProfile: 'nope' }), /Invalid agentProfile 'nope'/);
  });

  test('a name in both engines: bare is legacy, engine eve picks the other one', () => {
    const { registry, warnings } = make({ eveAgents: { default: 'http://localhost:2000/eve' } });
    assert.deepEqual(registry.collisions(), ['default']);
    assert.deepEqual(registry.choose({ agent: 'default' }), { engine: 'legacy', name: 'default' });
    assert.deepEqual(registry.choose({ engine: 'eve', agent: 'default' }), { engine: 'eve', name: 'default' });
    registry.describe();
    assert.match(warnings[0], /named in both engines \(default\)/);
  });
});
