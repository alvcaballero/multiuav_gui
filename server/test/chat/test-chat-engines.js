import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { createChatEngines, legacyEngine, eveEngine } from '../../models/chat/chatEngines.js';
import { MessageOrchestrator } from '../../models/chat/legacy/chat.js';
import { EveOrchestrator } from '../../models/chat/eve/eveOrchestrator.js';
import { ChatHistoryManager } from '../../models/chat/chatHistoryManager.js';
import { chatController } from '../../controllers/chat.js';

const reply = () => {
  const res = { statusCode: 200 };
  res.status = (code) => ((res.statusCode = code), res);
  res.json = (body) => ((res.body = body), res);
  return res;
};

describe('which engine runs a chat', () => {
  const engines = { legacy: { name: 'legacy' }, eve: { name: 'eve' } };
  const asking = (metadata) => createChatEngines({ engines, metadataOf: async () => metadata });

  it('the one its metadata opted into at creation', async () => {
    assert.equal(await asking({ engine: 'eve' }).engineOf('c'), engines.eve);
    assert.equal(await asking({ engine: 'legacy' }).engineOf('c'), engines.legacy);
  });

  it('legacy when it asked for none, has no row yet, or names an engine this server does not have', async () => {
    assert.equal(await asking({}).engineOf('c'), engines.legacy);
    assert.equal(await asking(null).engineOf('c'), engines.legacy);
    assert.equal(await asking({ engine: 'nope' }).engineOf('c'), engines.legacy);
    // a name that only exists on Object.prototype is not an engine
    assert.equal(await asking({ engine: 'toString' }).engineOf('c'), engines.legacy);
  });

  it('a chat with no id is legacy and the store is not even asked', async () => {
    const registry = createChatEngines({
      engines,
      metadataOf: async () => assert.fail('no chat, nothing to look up'),
    });
    assert.equal(await registry.engineOf(undefined), engines.legacy);
    assert.equal(await registry.engineOf(''), engines.legacy);
  });
});

describe('the adapters give both orchestrators one port', () => {
  it('legacy: an approval answer goes to respondToApproval, with the responder', async (t) => {
    const calls = [];
    t.mock.method(MessageOrchestrator, 'respondToApproval', async (...args) => (calls.push(args), 'legacy-ok'));
    const result = await legacyEngine.respondToInput('c1', [{ requestId: 'r' }], { responderPrincipalId: 'op' });
    assert.equal(result, 'legacy-ok');
    assert.deepEqual(calls, [['c1', [{ requestId: 'r' }], { responderPrincipalId: 'op' }]]);
  });

  it('eve: the same call goes to respondToInput, which records no operator', async (t) => {
    const calls = [];
    t.mock.method(EveOrchestrator, 'respondToInput', async (...args) => (calls.push(args), 'eve-ok'));
    const result = await eveEngine.respondToInput('c2', [{ requestId: 'r' }], { responderPrincipalId: 'op' });
    assert.equal(result, 'eve-ok');
    assert.deepEqual(calls, [['c2', [{ requestId: 'r' }]]]);
  });

  it('readiness: legacy is the LLM provider, eve is never "not ready" (its failures come with the message)', (t) => {
    t.mock.method(MessageOrchestrator, 'isReady', () => false);
    t.mock.method(MessageOrchestrator, 'status', () => ({ llm: 'down' }));
    assert.equal(legacyEngine.isReady(), false);
    assert.deepEqual(legacyEngine.status(), { llm: 'down' });
    assert.equal(eveEngine.isReady(), true);
  });
});

describe('every handler of the controller talks to the engine its chat runs on', () => {
  const storedEngine = (t, engine) => t.mock.method(ChatHistoryManager, 'getChatMetadata', async () => ({ engine }));

  for (const [engine, Orchestrator, Other] of [
    ['eve', EveOrchestrator, MessageOrchestrator],
    ['legacy', MessageOrchestrator, EveOrchestrator],
  ]) {
    describe(engine, () => {
      it('sends the message to it and to no other', async (t) => {
        storedEngine(t, engine);
        t.mock.method(MessageOrchestrator, 'isReady', () => true);
        const mine = t.mock.method(Orchestrator, 'processMessage', async () => ({ text: engine }));
        const theirs = t.mock.method(Other, 'processMessage', async () => assert.fail('wrong engine'));

        const res = reply();
        await chatController.sendMessage({ body: { message: 'hola', chatId: 'c' } }, res);
        assert.deepEqual(res.body, { text: engine });
        assert.equal(mine.mock.callCount(), 1);
        assert.equal(theirs.mock.callCount(), 0);

        const viaSocket = await chatController.processMessage({ chatId: 'c', message: 'hola' });
        assert.deepEqual(viaSocket, { text: engine, chatId: 'c' });
      });

      it('lists its pending approvals', async (t) => {
        storedEngine(t, engine);
        t.mock.method(Orchestrator, 'getPendingApprovals', async () => [{ requestId: engine }]);
        t.mock.method(Other, 'getPendingApprovals', async () => assert.fail('wrong engine'));
        const res = reply();
        await chatController.getPendingApprovals({ params: { chatId: 'c' } }, res);
        assert.deepEqual(res.body, { requests: [{ requestId: engine }] });
      });

      it('stops it', async (t) => {
        storedEngine(t, engine);
        t.mock.method(Orchestrator, 'cancel', async () => ({ cancelled: true }));
        t.mock.method(Other, 'cancel', async () => assert.fail('wrong engine'));
        const res = reply();
        await chatController.cancelMessage({ params: { chatId: 'c' } }, res);
        assert.deepEqual(res.body, { chatId: 'c', cancelled: true });
      });
    });
  }

  it('hands an approval answer to eve without the operator, and to legacy with it', async (t) => {
    const seen = [];
    t.mock.method(EveOrchestrator, 'respondToInput', async (...args) => (seen.push(['eve', ...args]), 'ok'));
    t.mock.method(MessageOrchestrator, 'respondToApproval', async (...args) => (seen.push(['legacy', ...args]), 'ok'));
    const answer = { chatId: 'c', responses: [{ requestId: 'r' }], responderPrincipalId: 'op' };

    storedEngine(t, 'eve');
    await chatController.respondToApproval(answer);
    storedEngine(t, 'legacy');
    await chatController.respondToApproval(answer);

    assert.deepEqual(seen, [
      ['eve', 'c', [{ requestId: 'r' }]],
      ['legacy', 'c', [{ requestId: 'r' }], { responderPrincipalId: 'op' }],
    ]);
  });

  it('a legacy engine that is not up is a 503 with its status; eve has no such state and goes through', async (t) => {
    t.mock.method(MessageOrchestrator, 'isReady', () => false);
    t.mock.method(MessageOrchestrator, 'status', () => ({ llm: 'down', mcp: 'ready' }));
    t.mock.method(EveOrchestrator, 'processMessage', async () => ({ text: 'eve answered' }));

    storedEngine(t, 'legacy');
    const down = reply();
    await chatController.sendMessage({ body: { message: 'hola', chatId: 'c' } }, down);
    assert.equal(down.statusCode, 503);
    assert.deepEqual(down.body, { error: 'AI service not ready.', status: { llm: 'down', mcp: 'ready' } });

    storedEngine(t, 'eve');
    const up = reply();
    await chatController.sendMessage({ body: { message: 'hola', chatId: 'c' } }, up);
    assert.equal(up.statusCode, 200);
    assert.deepEqual(up.body, { text: 'eve answered' });
  });

  it('an engine that throws is a 500 with its message, whichever engine it is', async (t) => {
    t.mock.method(MessageOrchestrator, 'isReady', () => true);
    t.mock.method(EveOrchestrator, 'processMessage', async () => {
      throw new Error('eve is unreachable');
    });
    storedEngine(t, 'eve');
    const res = reply();
    await chatController.sendMessage({ body: { message: 'hola', chatId: 'c' } }, res);
    assert.equal(res.statusCode, 500);
    assert.deepEqual(res.body, { error: 'eve is unreachable' });
  });
});
