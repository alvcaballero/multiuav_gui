import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { setTimeout as sleep } from 'node:timers/promises';
import { MessageOrchestrator, legacyDeps } from '../../models/chat/legacy/chat.js';
import { MCPclient } from '../../models/chat/legacy/mcpClient.js';
import { ChatHistoryManager, isToolItem } from '../../models/chat/chatHistoryManager.js';
import { TurnContext } from '../../models/chat/legacy/turnContext.js';
import { SubAgentManager } from '../../models/chat/legacy/subAgentManager.js';
import { registerSubAgent, removeSubAgent } from '../../models/chat/legacy/subAgentRegistry.js';
import { ToolApprovalStore } from '../../models/chat/legacy/toolApprovalStore.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';

// The turn loop of the legacy engine, end to end, with a fake LLM provider, a fake (or stubbed) MCP and a fake
// history: what the per-chat lock promises, and what a turn does when a tool, the link or the store fails.
// test-chat-cancel.js covers Stop, test-chat-resilience.js the pieces on their own (MCP client, deadline timer).

const deferred = () => {
  let resolve;
  const promise = new Promise((r) => {
    resolve = r;
  });
  return { promise, resolve };
};
const text = (content) => ({ type: 'text', role: 'assistant', content });
const tool = (id, name = 'read_status') => ({ type: 'function_call', call_id: id, name, arguments: '{}' });
const reply = (output) => ({ output, raw: {}, responseId: null });
const connectionError = () => Object.assign(new Error('read ECONNRESET'), { code: 'ECONNRESET' });

/** The turn's lock is held until its tool loop bottoms out: taking it is how a test waits for the loop. */
const settle = async (chatId) => (await MessageOrchestrator._acquireChatLock(chatId))();

/** Records what a chat emits while the test runs. */
function listen(t, event, chatId, pick) {
  const seen = [];
  const on = (item) => {
    if (item.chatId === chatId) seen.push(pick(item));
  };
  eventBus.on(event, on);
  t.after(() => eventBus.off(event, on));
  return seen;
}

function setup(t, { agent = { name: 'test' } } = {}) {
  const previous = { ...legacyDeps };
  t.after(() => Object.assign(legacyDeps, previous));
  const history = [];
  const toolRuns = [];
  const store = { failToolItems: false }; // the database refusing to store a tool call
  const handler = {
    processMessage: async () => reply([text('done')]),
    normalizeResponse: (result) => result,
    getProviderName: () => 'test',
    handleSessionError: async () => {},
    // What the real handlers do: a throw of the executor becomes an error RESULT the model can read.
    handleToolCall: async (call, execute) => {
      let output;
      try {
        output = await execute(call.name, JSON.parse(call.arguments || '{}'));
      } catch (error) {
        output = { error: error.message };
      }
      return { type: 'function_call_output', call_id: call.call_id, output: JSON.stringify(output) };
    },
  };
  Object.assign(legacyDeps, {
    llmHandler: handler,
    mcpClient: { executeTool: async () => ({ ok: true }), isReady: () => true },
  });
  t.mock.method(TurnContext, 'build', async () => ({ agent, tools: [] }));
  // Pages like the real one: the oldest 100 unless told otherwise.
  t.mock.method(ChatHistoryManager, 'loadHistory', async (_chatId, { limit = 100 } = {}) =>
    limit === null ? [...history] : history.slice(0, limit)
  );
  t.mock.method(ChatHistoryManager, 'addMessage', async (chatId, from, message) => {
    if (store.failToolItems && isToolItem(message)) throw new Error('database is locked');
    const item = { chatId, from, message };
    history.push(item);
    return item;
  });
  t.mock.method(ChatHistoryManager, 'recordUsage', async () => {});
  t.mock.method(ChatHistoryManager, 'recordToolRun', async (row) => {
    toolRuns.push(row);
  });
  t.mock.method(ChatHistoryManager, 'clearSession', async () => {});
  t.mock.method(ToolApprovalStore, 'listPending', async () => []);
  t.mock.method(ToolApprovalStore, 'cancelPending', async () => 0);
  t.mock.method(ToolApprovalStore, 'cancelUnexecuted', async () => 0);
  t.mock.method(MessageOrchestrator, '_parkForApproval', async () => false);
  return { handler, history, toolRuns, store };
}

describe('the history a turn sends', () => {
  it('is all of it, however long the chat is', async (t) => {
    const { handler, history } = setup(t);
    for (let i = 0; i < 150; i++) history.push({ from: 'user', message: text(`m${i}`) });
    let sent;
    handler.processMessage = async (_input, _tools, conversation) => {
      sent = conversation;
      return reply([text('done')]);
    };
    await MessageOrchestrator.processMessage('long-chat', 'and now?');
    assert.equal(sent.length, 150);
    assert.equal(sent.at(-1).message.content, 'm149');
  });
});

describe('the per-chat lock', () => {
  it('runs the turns of one chat one after the other, in the order they came', async (t) => {
    const { handler } = setup(t);
    const gate = deferred();
    const seen = [];
    handler.processMessage = async (input) => {
      seen.push(`start:${input.content}`);
      if (input.content === 'one') await gate.promise;
      seen.push(`end:${input.content}`);
      return reply([text(input.content)]);
    };
    const turns = ['one', 'two', 'three'].map((m) => MessageOrchestrator.processMessage('lock-same', m));
    await sleep(30);
    assert.deepEqual(seen, ['start:one'], 'the others wait behind the first');
    gate.resolve();
    await Promise.all(turns);
    assert.deepEqual(seen, ['start:one', 'end:one', 'start:two', 'end:two', 'start:three', 'end:three']);
  });

  it('does not make one chat wait for another', async (t) => {
    const { handler } = setup(t);
    const gate = deferred();
    handler.processMessage = async (input) => {
      if (input.content === 'slow') await gate.promise;
      return reply([text(input.content)]);
    };
    const slow = MessageOrchestrator.processMessage('lock-a', 'slow');
    const quick = await MessageOrchestrator.processMessage('lock-b', 'quick');
    assert.equal(quick.output[0].content, 'quick');
    gate.resolve();
    await slow;
  });

  it('is released by a turn that fails, so the next message is not stuck behind it', async (t) => {
    const { handler } = setup(t);
    const bubbles = listen(t, EVENTS.CHAT_ASSISTANT_MESSAGE, 'lock-fail', (item) => item.message);
    handler.processMessage = async (input) => {
      if (input.content === 'boom') throw new Error('provider down');
      return reply([text('fine')]);
    };
    await assert.rejects(MessageOrchestrator.processMessage('lock-fail', 'boom'), /provider down/);
    assert.match(bubbles[0].content, /provider down/, 'the operator is told, not left waiting');
    assert.equal(bubbles[0].status, 'error');
    const next = await Promise.race([MessageOrchestrator.processMessage('lock-fail', 'again'), sleep(500, 'stuck')]);
    assert.equal(next.output[0].content, 'fine');
  });

  it('says busy while a turn holds it and free when the next one is not queued behind', async (t) => {
    const { handler } = setup(t);
    const busy = listen(t, EVENTS.CHAT_BUSY, 'lock-busy', (event) => event.busy);
    const gate = deferred();
    handler.processMessage = async (input) => {
      if (input.content === 'one') await gate.promise;
      return reply([text(input.content)]);
    };
    const first = MessageOrchestrator.processMessage('lock-busy', 'one');
    const second = MessageOrchestrator.processMessage('lock-busy', 'two');
    await sleep(20);
    assert.deepEqual(busy, [true], 'only the one that runs is busy');
    gate.resolve();
    await Promise.all([first, second]);
    assert.deepEqual(busy, [true, false, true, false]);
  });

  it('release is idempotent, and a chat nobody waits on leaves no lock behind', async () => {
    const release = await MessageOrchestrator._acquireChatLock('lock-direct');
    let granted = false;
    const queued = MessageOrchestrator._acquireChatLock('lock-direct').then((r) => {
      granted = true;
      return r;
    });
    await sleep(20);
    assert.equal(granted, false);

    release();
    release(); // the resume path and its error handler can both call it
    const releaseQueued = await queued;
    assert.equal(granted, true);
    releaseQueued();

    const free = await Promise.race([MessageOrchestrator._acquireChatLock('lock-direct'), sleep(300, null)]);
    assert.ok(free, 'a new turn gets it at once');
    free();
  });

  it('holds it through the whole tool loop: a message sent meanwhile answers after the loop', async (t) => {
    const { handler } = setup(t);
    const toolGate = deferred();
    const requests = [];
    handler.processMessage = async (input) => {
      requests.push(input.type === 'tool_output' ? 'tool_output' : input.content);
      if (input.content === 'start') return reply([tool('c1')]);
      return reply([text('ok')]);
    };
    legacyDeps.mcpClient.executeTool = async () => {
      await toolGate.promise;
      return { ok: true };
    };
    const first = await MessageOrchestrator.processMessage('lock-loop', 'start'); // returns the first answer
    assert.equal(first.output[0].type, 'function_call');
    const second = MessageOrchestrator.processMessage('lock-loop', 'meanwhile');
    await sleep(40);
    assert.deepEqual(requests, ['start'], 'the loop has not finished: the second message waits');
    toolGate.resolve();
    await second;
    assert.deepEqual(requests, ['start', 'tool_output', 'meanwhile']);
  });
});

describe('a whole turn, with fakes', () => {
  it('runs the tool, gives the model its result and stores the call, the result and the answer', async (t) => {
    const { handler, history, toolRuns } = setup(t);
    const inputs = [];
    handler.processMessage = async (input) => {
      inputs.push(input);
      return reply(inputs.length === 1 ? [tool('c1')] : [text('all good')]);
    };
    const executed = [];
    legacyDeps.mcpClient.executeTool = async (name, args) => {
      executed.push([name, args]);
      return { ok: true };
    };
    await MessageOrchestrator.processMessage('turn-tool', 'how is it?');
    await settle('turn-tool');

    assert.deepEqual(executed, [['read_status', {}]]);
    assert.equal(inputs.length, 2);
    assert.equal(inputs[1].type, 'tool_output');
    assert.equal(inputs[1].items[0].call_id, 'c1');
    assert.deepEqual(
      history.map(({ from, message }) => `${from}:${message.type ?? message.role}`),
      ['user:user', 'assistant:function_call', 'assistant:function_call_output', 'assistant:text']
    );
    assert.equal(toolRuns.length, 1);
    assert.equal(toolRuns[0].status, 'ok');
    assert.equal(toolRuns[0].callId, 'c1');
  });

  it('a tool that fails reaches the model as an error result, and the loop goes on', async (t) => {
    const { handler, toolRuns } = setup(t);
    const inputs = [];
    handler.processMessage = async (input) => {
      inputs.push(input);
      return reply(inputs.length === 1 ? [tool('c1')] : [text('it failed, sorry')]);
    };
    legacyDeps.mcpClient.executeTool = async () => {
      throw new Error('drone not found');
    };
    await MessageOrchestrator.processMessage('turn-tool-error', 'status?');
    await settle('turn-tool-error');

    assert.equal(inputs.length, 2, 'the model was asked again');
    assert.match(inputs[1].items[0].output, /drone not found/);
    assert.equal(toolRuns[0].status, 'error');
    assert.equal(toolRuns[0].errorType, 'tool');
  });

  it('a dropped MCP link is reconnected and the call retried once, inside the turn', async (t) => {
    const { handler, toolRuns } = setup(t);
    const inputs = [];
    handler.processMessage = async (input) => {
      inputs.push(input);
      return reply(inputs.length === 1 ? [tool('c1')] : [text('done')]);
    };
    const mcp = new MCPclient();
    let calls = 0;
    let reconnects = 0;
    mcp.client = {
      callTool: async () => {
        calls += 1;
        if (calls === 1) throw connectionError();
        return { content: [{ type: 'text', text: 'ok' }] };
      },
    };
    mcp.isConnected = true;
    mcp.tools = [{ name: 'read_status' }];
    mcp.reconnect = async () => {
      reconnects += 1;
      mcp.isConnected = true;
      return true;
    };
    legacyDeps.mcpClient = mcp;

    await MessageOrchestrator.processMessage('turn-reconnect', 'status?');
    await settle('turn-reconnect');

    assert.equal(calls, 2, 'one retry');
    assert.equal(reconnects, 1);
    assert.equal(toolRuns[0].status, 'ok');
    assert.doesNotMatch(inputs[1].items[0].output, /ECONNRESET/);
  });

  it('a link that does not come back is an error result with its type, never a hang', async (t) => {
    const { handler, toolRuns } = setup(t);
    const inputs = [];
    handler.processMessage = async (input) => {
      inputs.push(input);
      return reply(inputs.length === 1 ? [tool('c1')] : [text('the tools are down')]);
    };
    const mcp = new MCPclient();
    mcp.client = {
      callTool: async () => {
        throw connectionError();
      },
    };
    mcp.isConnected = true;
    mcp.tools = [{ name: 'read_status' }];
    mcp.reconnect = async () => false;
    legacyDeps.mcpClient = mcp;

    await MessageOrchestrator.processMessage('turn-link-down', 'status?');
    const done = await Promise.race([settle('turn-link-down').then(() => 'free'), sleep(2000, 'stuck')]);

    assert.equal(done, 'free', 'the lock is released');
    assert.equal(inputs.length, 2, 'the model heard about it');
    assert.equal(toolRuns[0].status, 'error');
    assert.equal(toolRuns[0].errorType, 'connection');
  });

  it('a tool call that cannot be stored fails the turn before anything runs, and frees the chat', async (t) => {
    const { handler, store } = setup(t);
    store.failToolItems = true;
    const bubbles = listen(t, EVENTS.CHAT_ASSISTANT_MESSAGE, 'turn-store', (item) => item.message);
    handler.processMessage = async () => reply([tool('c1')]);
    let executed = 0;
    legacyDeps.mcpClient.executeTool = async () => {
      executed += 1;
      return { ok: true };
    };

    await assert.rejects(MessageOrchestrator.processMessage('turn-store', 'go'), /database is locked/);
    assert.equal(executed, 0, 'a call nobody recorded is not run');
    assert.equal(
      bubbles.some((b) => b.status === 'error'),
      true
    );

    store.failToolItems = false;
    handler.processMessage = async () => reply([text('back')]);
    const next = await Promise.race([MessageOrchestrator.processMessage('turn-store', 'again'), sleep(500, 'stuck')]);
    assert.equal(next.output[0].content, 'back');
  });

  it('stops the tool loop at the agent iteration cap and asks the model to finish', async (t) => {
    const { handler } = setup(t, { agent: { name: 'test', maxIterations: 3 } });
    const inputs = [];
    handler.processMessage = async (input) => {
      inputs.push(input);
      const forced = input.items?.some((item) => item.type === 'directive');
      return reply(forced ? [text('here is what I have')] : [tool(`c${inputs.length}`)]);
    };
    let executed = 0;
    legacyDeps.mcpClient.executeTool = async () => {
      executed += 1;
      return { ok: true };
    };
    await MessageOrchestrator.processMessage('turn-cap', 'keep going');
    await settle('turn-cap');

    assert.equal(executed, 3);
    assert.equal(inputs.length, 4, 'three tool rounds, then the forced answer');
    assert.equal(
      inputs.slice(0, 3).some((input) => input.items?.some((item) => item.type === 'directive')),
      false,
      'only the last request carries the directive'
    );
    assert.equal(inputs[3].items.at(-1).type, 'directive');
  });

  it('a provider that never answers is cut by the turn deadline, which frees the chat', async (t) => {
    const { handler } = setup(t);
    const register = MessageOrchestrator._registerTurn;
    t.mock.method(MessageOrchestrator, '_registerTurn', function (chatId, unlock) {
      return register.call(this, chatId, unlock, 40);
    });
    const bubbles = listen(t, EVENTS.CHAT_ASSISTANT_MESSAGE, 'turn-deadline', (item) => item.message);
    handler.processMessage = async (input, _tools, _history, { signal }) => {
      if (input.content !== 'hang') return reply([text('alive')]);
      await new Promise((_resolve, reject) =>
        signal.addEventListener('abort', () => reject(signal.reason), { once: true })
      );
    };

    const hung = await MessageOrchestrator.processMessage('turn-deadline', 'hang');
    assert.equal(hung.cancelled, true);
    assert.equal(
      bubbles.some((b) => b.status === 'error' && /was stopped/.test(b.content)),
      true,
      'the operator is told why'
    );
    const next = await Promise.race([
      MessageOrchestrator.processMessage('turn-deadline', 'again'),
      sleep(500, 'stuck'),
    ]);
    assert.equal(next.output[0].content, 'alive');
  });
});

describe('a subagent that outlives its ttl', () => {
  it('has its running turn stopped, its parent told, and does not hold the sweep', async (t) => {
    const { handler, history } = setup(t);
    const started = deferred();
    let subSignal = null;
    handler.processMessage = async (input, _tools, _history, { signal }) => {
      if (input.type === 'subagent_result') return reply([text('noted')]);
      subSignal = signal;
      started.resolve();
      // a subagent that never makes its final call: it only ends when it is told to stop
      await new Promise((_resolve, reject) =>
        signal.addEventListener('abort', () => reject(signal.reason), { once: true })
      );
    };
    registerSubAgent({
      chatId: 'ttl-hang',
      parentChatId: 'ttl-parent-live',
      agentType: 'planner',
      parentToolName: 'request_mission_plan',
      firstMessage: 'plan',
    });
    t.after(() => removeSubAgent('ttl-hang'));

    const running = MessageOrchestrator.processMessage('ttl-hang', 'plan');
    await started.promise;
    await sleep(5); // a ttl of 1 ms is "older than that" a few ms later
    assert.equal(await SubAgentManager.sweepExpired(1), 1);

    assert.equal((await running).cancelled, true, 'the subagent turn ended as a cancellation, not an error');
    assert.equal(subSignal.aborted, true, 'the provider request was aborted: it stops spending tokens');
    await settle('ttl-parent-live');
    const told = history.find((item) => item.chatId === 'ttl-parent-live' && item.from === 'subagent');
    assert.equal(JSON.parse(told.message.output).status, 'error', 'the parent heard it failed');
    const free = await Promise.race([settle('ttl-hang').then(() => 'free'), sleep(500, 'stuck')]);
    assert.equal(free, 'free', 'the subagent chat is not left locked');
  });
});
