import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { parseEveAgentsConfig } from '../../config/config.js';
import { createChatAgentRegistry } from '../../models/chat/chatAgentRegistry.js';

// EVE_AGENTS: the URL of each eve agent and, optionally, what the chat's agent picker says about it (eve has no
// endpoint that describes its agents).

describe('parseEveAgentsConfig', () => {
  it('keeps the old form: a name and its URL, with /eve added when the URL has none', () => {
    const { agents, info } = parseEveAgentsConfig(
      '{"assistant":"http://localhost:3300/eve/assistant","monitor":"http://h:2001"}'
    );
    assert.deepEqual(agents, {
      assistant: 'http://localhost:3300/eve/assistant',
      monitor: 'http://h:2001/eve',
    });
    assert.deepEqual(info.assistant, { description: '', suggestions: [] }, 'nothing declared, nothing invented');
  });

  it('takes the description and the suggestions declared next to the URL', () => {
    const { agents, info } = parseEveAgentsConfig({
      monitor: { url: 'http://h:2001/eve', description: '  Watches the fleet  ', suggestions: ['How is the fleet?'] },
    });
    assert.equal(agents.monitor, 'http://h:2001/eve', 'the eve client still gets a plain name → URL');
    assert.deepEqual(info.monitor, { description: 'Watches the fleet', suggestions: ['How is the fleet?'] });
  });

  it('mixes the two forms in one config', () => {
    const { agents, info } = parseEveAgentsConfig({
      assistant: 'http://h:2000',
      planner_sandbox: { url: 'http://h:2002', description: 'Plans in a sandbox' },
    });
    assert.deepEqual(Object.keys(agents), ['assistant', 'planner_sandbox']);
    assert.equal(info.assistant.description, '');
    assert.equal(info.planner_sandbox.description, 'Plans in a sandbox');
    assert.deepEqual(info.planner_sandbox.suggestions, []);
  });

  it('refuses an entry it cannot use, naming the agent', () => {
    assert.throws(() => parseEveAgentsConfig({ monitor: { description: 'no url' } }), /EVE_AGENTS\['monitor'\]/);
    assert.throws(() => parseEveAgentsConfig({ monitor: '' }), /EVE_AGENTS\['monitor'\]/);
    assert.throws(() => parseEveAgentsConfig({ monitor: null }), /EVE_AGENTS\['monitor'\]/);
    assert.throws(
      () => parseEveAgentsConfig({ monitor: { url: 'http://h', description: 3 } }),
      /description must be a string/
    );
    assert.throws(
      () => parseEveAgentsConfig({ monitor: { url: 'http://h', suggestions: ['ok', 2] } }),
      /suggestions must be a list of strings/
    );
  });
});

describe('the chat agent list, with described eve agents', () => {
  const registry = (extra = {}) =>
    createChatAgentRegistry({
      profiles: { default: { description: 'General', suggestions: ['hi'] } },
      everyProfile: { default: {} },
      eveAgents: { monitor: 'http://h:2001/eve', assistant: 'http://h:2000/eve' },
      eveInfo: { monitor: { description: 'Watches the fleet', suggestions: ['How is the fleet?'] } },
      eveEnabled: true,
      eveDefault: 'assistant',
      legacyDefault: 'default',
      configuredDefault: '',
      log: { warn() {} },
      ...extra,
    });

  it('shows what was declared, and nothing but the name for an agent that declared nothing', () => {
    const { agents } = registry().describe();
    const monitor = agents.find((agent) => agent.engine === 'eve' && agent.name === 'monitor');
    const assistant = agents.find((agent) => agent.engine === 'eve' && agent.name === 'assistant');
    assert.equal(monitor.description, 'Watches the fleet');
    assert.deepEqual(monitor.suggestions, ['How is the fleet?']);
    assert.equal(assistant.description, '');
    assert.deepEqual(assistant.suggestions, []);
  });

  it('does not change what the legacy agents show, nor the choice of engine', () => {
    const reg = registry();
    const [legacy] = reg.describe().agents;
    assert.equal(legacy.description, 'General');
    assert.deepEqual(reg.choose({ agent: 'monitor' }), { engine: 'eve', name: 'monitor' });
  });

  it('works with no description at all: an agent missing from the info is just its name', () => {
    const { agents } = registry({ eveInfo: {} }).describe();
    const monitor = agents.find((agent) => agent.name === 'monitor');
    assert.equal(monitor.description, '');
    assert.deepEqual(monitor.suggestions, []);
  });
});
