import { describe, it, before, after } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { chatController } from '../../controllers/chat.js';
import { MessageOrchestrator } from '../../models/chat/legacy/chat.js';
import { DEFAULT_AGENT } from '../../models/chat/agents/index.js';
import { EveEnable } from '../../config/config.js';

// POST /api/chat/chats and GET /api/chat/agents through the real controller and a real (in-memory) database: the
// agent a request names ends up as the profile of the stored chat, and what the panel lists is what it can create.
const reply = () => {
  const res = { statusCode: 200 };
  res.status = (code) => ((res.statusCode = code), res);
  res.json = (body) => ((res.body = body), res);
  return res;
};

describe('creating a chat by agent', () => {
  const created = [];

  before(async () => {
    await sequelize.models.Chat.sync();
    await sequelize.models.ChatMessage.sync();
  });

  after(async () => {
    await sequelize.models.Chat.destroy({ where: { id: created } });
  });

  const create = async (body) => {
    const res = reply();
    await chatController.createChat({ body }, res);
    if (res.body?.id) created.push(res.body.id);
    return res;
  };

  it('with no agent it is a legacy chat on the default profile, as it always was', async () => {
    const res = await create({});
    assert.equal(res.statusCode, 201);
    assert.equal(res.body.engine, 'legacy');
    assert.equal(res.body.agent, DEFAULT_AGENT);
  });

  it('a legacy agent by name is stored as the chat profile, and the list shows it', async () => {
    const res = await create({ agent: 'agv' });
    assert.equal(res.statusCode, 201);
    assert.equal(res.body.engine, 'legacy');
    assert.equal(res.body.agent, 'agv', 'the answer already says the profile that was stored');
    const listed = await MessageOrchestrator.listChats();
    assert.equal(listed.find((chat) => chat.id === res.body.id).agent, 'agv');
  });

  it('agentProfile (what the evaluator sends) still works, also for a profile a user is not offered', async () => {
    const res = await create({ agentProfile: 'planner' });
    assert.equal(res.statusCode, 201);
    assert.equal(res.body.agent, 'planner');
  });

  it('an agent that does not exist is a 400 that lists the ones that do, and nothing is created', async () => {
    const before = (await MessageOrchestrator.listChats()).length;
    const res = await create({ agent: 'nope' });
    assert.equal(res.statusCode, 400);
    assert.match(res.body.error, /Unknown agent 'nope'\. Available: default/);
    assert.equal((await MessageOrchestrator.listChats()).length, before);
  });

  it('eve is refused while it is off, and never turns into a legacy chat by itself', async () => {
    if (EveEnable) return; // the run has eve on: its refusals are covered by test-chat-agent-registry.js
    const res = await create({ engine: 'eve' });
    assert.equal(res.statusCode, 400);
    assert.match(res.body.error, /EVE_ENABLE/);
  });

  it('GET /agents answers the list with the default the panel preselects', () => {
    const res = reply();
    chatController.listAgents({}, res);
    assert.equal(res.body.default, DEFAULT_AGENT);
    assert.equal(res.body.defaultEngine, 'legacy');
    const names = res.body.agents.filter((agent) => agent.engine === 'legacy').map((agent) => agent.name);
    assert.deepEqual(names, ['default', 'defaultFast', 'agv']);
    assert.ok(res.body.agents.every((agent) => 'description' in agent && Array.isArray(agent.suggestions)));
  });
});
