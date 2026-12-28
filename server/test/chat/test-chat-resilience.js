import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { MCPclient, MCP_STATE, isConnectionError } from '../../models/chat/legacy/mcpClient.js';
import {
  normalizeAllowedTools,
  selectTools,
  describeAllowedTools,
  allTools,
  noTools,
  onlyTools,
} from '../../models/chat/legacy/allowedTools.js';
import { promptHashOf, classifyToolError, toolResultError } from '../../models/chat/legacy/runRecord.js';
import { ChatHistoryManager, isToolItem } from '../../models/chat/chatHistoryManager.js';
import { ToolApprovalStore } from '../../models/chat/legacy/toolApprovalStore.js';
import { InputAudit } from '../../models/chat/inputAudit.js';
import { freezeToolCall } from '../../models/chat/legacy/toolApproval.js';
import { MessageOrchestrator, legacyDeps } from '../../models/chat/legacy/chat.js';
import { SubAgentManager } from '../../models/chat/legacy/subAgentManager.js';
import { registerSubAgent, getSubAgent, removeSubAgent } from '../../models/chat/legacy/subAgentRegistry.js';
import { chatController } from '../../controllers/chat.js';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { MCPenable, TOOL_APPROVAL_ENFORCE } from '../../config/config.js';

const connectionError = () => Object.assign(new Error('read ECONNRESET'), { code: 'ECONNRESET' });

/** An MCPclient whose link is a stub: `callTool` runs `calls`, `reconnect` says `reconnects`. */
function stubClient({ callTool, reconnects = true } = {}) {
  const mcp = new MCPclient();
  mcp.client = { callTool: callTool ?? (async () => ({ ok: true })) };
  mcp.isConnected = true;
  mcp.tools = [{ name: 'read_status' }, { name: 'start_mission' }];
  let reconnectCalls = 0;
  mcp.reconnect = async () => {
    reconnectCalls++;
    mcp.isConnected = reconnects;
    return reconnects;
  };
  return { mcp, reconnectCalls: () => reconnectCalls };
}

describe('isConnectionError: a dead link, not any message that mentions a session', () => {
  it('knows the codes and the messages of a dropped connection', () => {
    assert.equal(isConnectionError(connectionError()), true);
    assert.equal(isConnectionError(new Error('socket hang up')), true);
    assert.equal(isConnectionError(new Error('MCP error -32000: Connection closed')), true);
    assert.equal(isConnectionError(new Error('Bad Request: No valid session ID provided')), true);
    assert.equal(
      isConnectionError(Object.assign(new Error('fetch failed'), { cause: { code: 'ECONNREFUSED' } })),
      true
    );
  });

  it('does not take a tool answer about "session" or the SDK timeout for a dead link', () => {
    assert.equal(isConnectionError(new Error('session not found for chat 42')), false);
    assert.equal(isConnectionError(new Error('MCP error -32001: Request timed out')), false);
    assert.equal(isConnectionError(new Error('mission 3 is not valid')), false);
    assert.equal(isConnectionError(undefined), false);
  });
});

describe('MCPclient.executeTool: one retry, never a loop', () => {
  it('reconnects and retries ONCE, then gives up with the original error', async () => {
    let calls = 0;
    const { mcp, reconnectCalls } = stubClient({
      callTool: async () => {
        calls++;
        throw connectionError();
      },
    });
    await assert.rejects(mcp.executeTool('read_status'), /ECONNRESET/);
    assert.equal(calls, 2, 'the call and its single retry');
    assert.equal(reconnectCalls(), 2, 'it reconnects after each failure, but only retries after the first');
  });

  it('a retry that works returns its result', async () => {
    let calls = 0;
    const { mcp } = stubClient({
      callTool: async () => {
        if (++calls === 1) throw connectionError();
        return { content: [{ type: 'text', text: 'ok' }] };
      },
    });
    assert.deepEqual(await mcp.executeTool('read_status'), { content: [{ type: 'text', text: 'ok' }] });
    assert.equal(calls, 2);
  });

  it('retry:false (a tool that moves an aircraft) never calls the server twice', async () => {
    let calls = 0;
    const { mcp } = stubClient({
      callTool: async () => {
        calls++;
        throw connectionError();
      },
    });
    await assert.rejects(mcp.executeTool('start_mission', {}, { retry: false }), /ECONNRESET/);
    assert.equal(calls, 1);
  });

  it('an error that is not the link is thrown at once, without reconnecting', async () => {
    const { mcp, reconnectCalls } = stubClient({
      callTool: async () => {
        throw new Error('session not found for chat 42');
      },
    });
    await assert.rejects(mcp.executeTool('read_status'), /session not found/);
    assert.equal(reconnectCalls(), 0);
  });
});

describe('MCPclient.state', () => {
  it('is ready with tools, degraded while it can still try, failed once the attempts are spent', () => {
    const { mcp } = stubClient();
    assert.equal(mcp.state, MCP_STATE.READY);

    mcp.isConnected = false;
    assert.equal(mcp.state, MCP_STATE.DEGRADED);

    mcp.reconnectAttempts = mcp.maxReconnectAttempts;
    assert.equal(mcp.state, MCP_STATE.FAILED);

    mcp.isReconnecting = true;
    assert.equal(mcp.state, MCP_STATE.DEGRADED, 'a round in progress is not a failure yet');
  });

  it('recover() gives a failed client a new round and starts it', async () => {
    const { mcp, reconnectCalls } = stubClient({ reconnects: false });
    mcp.isConnected = false;
    mcp.reconnectAttempts = mcp.maxReconnectAttempts;
    mcp.recover();
    assert.equal(mcp.reconnectAttempts, 0);
    assert.equal(reconnectCalls(), 1);
  });

  it('connectWithRetry falls back to the backoff when the first connection fails', async () => {
    const mcp = new MCPclient();
    mcp.connect = async () => {
      throw new Error('ECONNREFUSED');
    };
    let retried = false;
    mcp.reconnect = async () => {
      retried = true;
      return true;
    };
    assert.equal(await mcp.connectWithRetry(), true);
    assert.equal(retried, true);
  });
});

describe('MessageOrchestrator.status', () => {
  it('names what is up, for the 503 and the header', () => {
    const status = MessageOrchestrator.status();
    assert.ok(['disabled', 'ready', 'starting', 'failed'].includes(status.llm), status.llm);
    assert.ok(['disabled', 'ready', 'degraded', 'failed'].includes(status.mcp), status.mcp);
  });
});

describe('allowedTools: three states and a typo', () => {
  const offered = [{ name: 'a' }, { name: 'b' }];

  it('reads the stored shape and the typed one the same way', () => {
    assert.deepEqual(normalizeAllowedTools(null), allTools());
    assert.deepEqual(normalizeAllowedTools(undefined), allTools());
    assert.deepEqual(normalizeAllowedTools([]), noTools());
    assert.deepEqual(normalizeAllowedTools(['a']), onlyTools(['a']));
    assert.deepEqual(normalizeAllowedTools({ mode: 'all' }), allTools());
    assert.deepEqual(normalizeAllowedTools({ mode: 'none' }), noTools());
    assert.deepEqual(normalizeAllowedTools({ mode: 'restricted', tools: ['a'] }), onlyTools(['a']));
    assert.deepEqual(
      normalizeAllowedTools({ mode: 'restricted', tools: [] }),
      noTools(),
      'restricted to nothing is none'
    );
  });

  it('refuses a shape it does not know instead of guessing', () => {
    assert.throws(() => normalizeAllowedTools({ mode: 'some' }), TypeError);
    assert.throws(() => normalizeAllowedTools({ mode: 'restricted' }), TypeError);
    assert.throws(() => normalizeAllowedTools('a'), TypeError);
  });

  it('selects the tools of each mode', () => {
    assert.deepEqual(selectTools(offered, allTools()).tools, offered);
    assert.deepEqual(selectTools(offered, noTools()).tools, []);
    assert.deepEqual(selectTools(offered, ['b']).tools, [{ name: 'b' }]);
  });

  it('reports a name the server does not offer (a typo hid the tool in silence)', () => {
    const { tools, unknown } = selectTools(offered, ['a', 'start_misson']);
    assert.deepEqual(tools, [{ name: 'a' }]);
    assert.deepEqual(unknown, ['start_misson']);
  });

  it('describes each mode for the logs', () => {
    assert.equal(describeAllowedTools(null), 'all');
    assert.equal(describeAllowedTools([]), 'none');
    assert.equal(describeAllowedTools(['a', 'b']), 'a, b');
  });
});

describe('run record: prompt hash and tool outcome', () => {
  it('hashes the prompt to 12 hex, the same text to the same value', () => {
    const hash = promptHashOf('You are the planner.');
    assert.match(hash, /^[0-9a-f]{12}$/);
    assert.equal(promptHashOf('You are the planner.'), hash);
    assert.notEqual(promptHashOf('You are the planner!'), hash);
    assert.equal(promptHashOf(null), null);
    assert.equal(promptHashOf(''), null);
  });

  it('tells apart why a tool call failed', () => {
    const aborted = new AbortController();
    aborted.abort();
    assert.equal(classifyToolError(new Error('x'), aborted.signal), 'cancelled');
    assert.equal(
      classifyToolError(Object.assign(new Error('MCP error -32001: Request timed out'), { code: -32001 })),
      'timeout'
    );
    assert.equal(classifyToolError(connectionError()), 'connection');
    assert.equal(classifyToolError(new Error('mission 3 is not valid')), 'tool');
  });

  it('reads the text of a result the tool flagged as an error', () => {
    assert.equal(toolResultError({ content: [{ type: 'text', text: 'ok' }] }), null);
    assert.equal(
      toolResultError({ isError: true, content: [{ type: 'text', text: 'no such device' }] }),
      'no such device'
    );
    assert.equal(toolResultError({ isError: true }), 'tool reported an error');
  });
});

describe('addMessage: a tool item that is not stored fails the turn', () => {
  const failing = (t) =>
    t.mock.method(ChatHistoryManager, 'saveMessage', async () => {
      throw new Error('database is locked');
    });

  it('knows which items are tool items', () => {
    assert.equal(isToolItem({ type: 'function_call' }), true);
    assert.equal(isToolItem({ type: 'tool_call' }), true);
    assert.equal(isToolItem({ type: 'function_call_output' }), true);
    assert.equal(isToolItem({ type: 'text' }), false);
    assert.equal(isToolItem(undefined), false);
  });

  it('throws for a function_call and for its output', async (t) => {
    failing(t);
    await assert.rejects(
      ChatHistoryManager.addMessage('c1', 'assistant', {
        type: 'function_call',
        call_id: 'x',
        name: 'n',
        arguments: '{}',
      }),
      /database is locked/
    );
    await assert.rejects(
      ChatHistoryManager.addMessage('c1', 'assistant', { type: 'function_call_output', call_id: 'x', output: '{}' }),
      /database is locked/
    );
  });

  it('only logs for plain text: the turn goes on', async (t) => {
    failing(t);
    const item = await ChatHistoryManager.addMessage('c1', 'assistant', {
      type: 'text',
      role: 'assistant',
      content: 'hi',
    });
    assert.equal(item.message.content, 'hi');
  });
});

describe('deleting a chat', () => {
  it('takes its pending approvals and its tool runs with it, and leaves the input audit', async () => {
    const chatId = `delete-${Date.now()}`;
    const frozen = freezeToolCall({ callId: 'call-1', toolName: 'start_mission', input: { id: 1 } });
    await ToolApprovalStore.createPending({
      chatId,
      turnId: 't1',
      iteration: 1,
      frozen,
      resumeContext: { toolCalls: [] },
    });
    await InputAudit.recordSafe({
      engine: 'legacy',
      chatId,
      requestId: 'req-1',
      callId: 'call-1',
      toolName: 'start_mission',
      kind: 'requested',
      source: 'system',
    });
    await ChatHistoryManager.recordToolRun({
      chatId,
      turnId: 't1',
      toolName: 'start_mission',
      status: 'ok',
      durationMs: 12,
    });
    await ChatHistoryManager.getOrCreateChat(chatId);

    assert.equal((await ToolApprovalStore.listPending(chatId)).length, 1);
    await ChatHistoryManager.deleteChat(chatId, true);

    assert.equal((await ToolApprovalStore.listPending(chatId)).length, 0, 'no orphan approval is left to resume');
    assert.equal(await sequelize.models.ChatToolRun.count({ where: { chatId } }), 0);
    assert.equal(await sequelize.models.ChatInputAudit.count({ where: { chatId } }), 1, 'the audit outlives the chat');
  });

  it('a soft delete keeps everything', async () => {
    const chatId = `soft-${Date.now()}`;
    const frozen = freezeToolCall({ callId: 'call-2', toolName: 'start_mission', input: {} });
    await ToolApprovalStore.createPending({
      chatId,
      turnId: 't1',
      iteration: 1,
      frozen,
      resumeContext: { toolCalls: [] },
    });
    await ChatHistoryManager.getOrCreateChat(chatId);
    await ChatHistoryManager.deleteChat(chatId, false);
    assert.equal((await ToolApprovalStore.listPending(chatId)).length, 1);
  });
});

describe('run record in the database', () => {
  it('stores latency and prompt hash per request, and shows them in the usage report', async () => {
    const chatId = `usage-${Date.now()}`;
    await ChatHistoryManager.recordUsage({
      chatId,
      turnId: 'turn-1',
      usage: { input: 10, cached: 0, output: 5, reasoning: 0, total: 15 },
      agent: 'planner',
      phase: 'initial',
      iteration: 0,
      promptHash: 'abc123abc123',
      latencyMs: 1234.6,
    });
    await ChatHistoryManager.recordToolRun({
      chatId,
      turnId: 'turn-1',
      callId: 'c1',
      toolName: 'get_devices',
      status: 'error',
      durationMs: 80,
      errorType: 'connection',
      errorMessage: 'ECONNRESET',
    });

    const report = await ChatHistoryManager.getUsageForChat(chatId);
    assert.equal(report.requests[0].latencyMs, 1235);
    assert.equal(report.requests[0].promptHash, 'abc123abc123');
    assert.equal(report.turns[0].promptHash, 'abc123abc123');
    assert.equal(report.totals.latencyMs, 1235);
    assert.deepEqual(
      report.tools.map(({ name, status, durationMs, errorType }) => ({ name, status, durationMs, errorType })),
      [{ name: 'get_devices', status: 'error', durationMs: 80, errorType: 'connection' }]
    );
  });

  it('serves what the subagents spent apart from the totals of the chat, and the tools only in full detail', async () => {
    const { id: root } = await ChatHistoryManager.createChat('root', {});
    const spend = async (chatId, input, cached, output) =>
      ChatHistoryManager.recordUsage({
        chatId,
        turnId: `${chatId}-turn`,
        usage: { input, cached, output, reasoning: 0, total: input + output },
      });
    const child = await ChatHistoryManager.createChat('child', { parentChatId: root });
    const grandchild = await ChatHistoryManager.createChat('grandchild', { parentChatId: child.id });
    const stranger = await ChatHistoryManager.createChat('stranger', { parentChatId: 'another-chat' });
    await spend(root, 100, 50, 10);
    await spend(child.id, 200, 80, 20);
    await spend(grandchild.id, 300, 0, 30);
    await spend(stranger.id, 9999, 0, 9999);
    await ChatHistoryManager.recordToolRun({ chatId: root, turnId: 't', callId: 'c', toolName: 'x', status: 'ok' });

    const get = async (chatId, query = {}) => {
      const res = { json: (body) => ((res.body = body), res), status: (code) => ((res.code = code), res) };
      await chatController.getChatUsage({ params: { chatId }, query }, res);
      return res.body;
    };

    const full = await get(root);
    assert.equal(full.totals.total, 110);
    assert.deepEqual(full.subagents, {
      chats: 2,
      input: 500,
      cached: 80,
      output: 50,
      reasoning: 0,
      total: 550,
      requests: 2,
    });
    assert.equal(full.tools.length, 1);

    const turns = await get(root, { detail: 'turns' });
    assert.equal(turns.turns.length, 1);
    assert.equal(turns.subagents.total, 550);
    assert.ok(!('requests' in turns) && !('tools' in turns));

    assert.equal((await get(grandchild.id)).subagents.chats, 0);
  });

  it('keeps a latency even when the provider reported no usage', async () => {
    const chatId = `nousage-${Date.now()}`;
    const row = await ChatHistoryManager.recordUsage({ chatId, turnId: 't', usage: null, latencyMs: 50 });
    assert.ok(row);
    assert.equal(await ChatHistoryManager.recordUsage({ chatId, turnId: 't', usage: null }), null);
  });

  it('stamps the plan a run saved with the agent and prompt that made it', async () => {
    const chatId = `plan-${Date.now()}`;
    const plan = await sequelize.models.MissionPlan.create({ missionData: { version: '4', tasks: [] } });
    await ChatHistoryManager.recordUsage({
      chatId,
      turnId: 'turn-9',
      usage: { input: 1, cached: 0, output: 1, reasoning: 0, total: 2 },
      agent: 'planner',
      promptHash: 'feedfeedfeed',
    });

    const stamped = await ChatHistoryManager.stampPlanProvenance(plan.id, chatId);
    assert.deepEqual(stamped, { chatId, turnId: 'turn-9', agent: 'planner', promptHash: 'feedfeedfeed' });
    const stored = await sequelize.models.MissionPlan.findByPk(plan.id);
    assert.deepEqual(stored.provenance, stamped);

    assert.equal(await ChatHistoryManager.stampPlanProvenance(plan.id, 'a-chat-with-no-requests'), null);
    assert.equal(await ChatHistoryManager.stampPlanProvenance(999999, chatId), null, 'a plan that does not exist');
  });

  it('the subagent result carries the stamp to the plan it names', async (t) => {
    const stamp = t.mock.method(ChatHistoryManager, 'stampPlanProvenance', async () => null);
    t.mock.method(ChatHistoryManager, 'chatExists', async () => true);
    t.mock.method(MessageOrchestrator, 'processMessage', async () => ({}));
    t.mock.method(ChatHistoryManager, 'getChatMetadata', async () => ({ parentChatId: 'parent' }));
    await SubAgentManager.injectSubAgentResponse({
      chatId: 'sub-chat',
      toolName: 'request_mission_plan',
      status: 'ok',
      description: 'done',
      payload: { missionPlanId: 7 },
    });
    assert.equal(stamp.mock.callCount(), 1);
    assert.deepEqual(stamp.mock.calls[0].arguments, [7, 'sub-chat']);

    await SubAgentManager.injectSubAgentResponse({ chatId: 'sub-chat', toolName: 'x', status: 'ok', payload: {} });
    assert.equal(stamp.mock.callCount(), 1, 'a result with no plan stamps nothing');
  });
});

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

describe('subagent ttl', () => {
  it('tells the parent a silent subagent failed, once, and ignores its late result', async (t) => {
    const sent = t.mock.method(MessageOrchestrator, 'processMessage', async () => ({}));
    const stopped = t.mock.method(MessageOrchestrator, 'cancel', async () => ({ cancelled: true }));
    t.mock.method(ChatHistoryManager, 'chatExists', async () => true);
    t.mock.method(ChatHistoryManager, 'stampPlanProvenance', async () => null);
    registerSubAgent({ chatId: 'ttl-sub', parentChatId: 'ttl-parent', agentType: 'planner', parentToolName: 'request_mission_plan', firstMessage: 'plan' });
    try {
      assert.equal(await SubAgentManager.sweepExpired(60_000), 0, 'just started');
      assert.equal(sent.mock.callCount(), 0);

      // a ttl of 1 ms is "older than that" a few ms later
      await sleep(5);
      assert.equal(await SubAgentManager.sweepExpired(1), 1);
      assert.equal(sent.mock.callCount(), 1);
      const [parent, turn] = sent.mock.calls[0].arguments;
      assert.equal(parent, 'ttl-parent');
      assert.equal(turn.message.name, 'request_mission_plan');
      assert.equal(JSON.parse(turn.message.output).status, 'error');
      assert.equal(getSubAgent('ttl-sub').status, 'expired');
      assert.deepEqual(stopped.mock.calls[0].arguments, ['ttl-sub'], 'its own turn is stopped, not only abandoned');

      assert.equal(await SubAgentManager.sweepExpired(1), 0, 'not told twice');
      assert.equal(stopped.mock.callCount(), 1, 'nor stopped twice');
      const late = await SubAgentManager.injectSubAgentResponse({ chatId: 'ttl-sub', toolName: 'x', status: 'valid', payload: {} });
      assert.equal(late.ok, false);
      assert.equal(sent.mock.callCount(), 1, 'the late result does not resume the parent again');
    } finally {
      removeSubAgent('ttl-sub');
    }
  });
});

describe('turn deadline', () => {
  it('aborts a turn that outlives it, with the same signal Stop uses, and says so in the chat', async (t) => {
    const messages = [];
    const onMessage = (item) => {
      if (item.chatId === 'deadline-chat') messages.push(item.message);
    };
    eventBus.on(EVENTS.CHAT_ASSISTANT_MESSAGE, onMessage);
    t.after(() => eventBus.off(EVENTS.CHAT_ASSISTANT_MESSAGE, onMessage));

    let unlocked = 0;
    const { signal, release } = MessageOrchestrator._registerTurn('deadline-chat', () => unlocked++, 20);
    await sleep(80);
    assert.equal(signal.aborted, true);
    assert.match(signal.reason.message, /deadline/);
    assert.equal(messages[0].status, 'error');
    release();
    assert.equal(unlocked, 1, 'the lock is released by the same path as any other turn');
  });

  it('a turn that finishes (or parks on an approval) in time is never aborted', async () => {
    const { signal, release } = MessageOrchestrator._registerTurn('deadline-ok', () => {}, 30);
    release();
    await sleep(80);
    assert.equal(signal.aborted, false);
  });

  it('0 means no deadline', async () => {
    const { signal, release } = MessageOrchestrator._registerTurn('deadline-off', () => {}, 0);
    await sleep(40);
    assert.equal(signal.aborted, false);
    release();
  });
});

describe('a turn without the tool server', () => {
  const withMcp = (t, mcpClient) => {
    const previous = { ...legacyDeps };
    t.after(() => Object.assign(legacyDeps, previous));
    Object.assign(legacyDeps, { mcpClient });
  };
  const collect = (t, chatId) => {
    const notices = [];
    const onMessage = (item) => {
      if (item.chatId === chatId) notices.push(item.message);
    };
    eventBus.on(EVENTS.CHAT_ASSISTANT_MESSAGE, onMessage);
    t.after(() => eventBus.off(EVENTS.CHAT_ASSISTANT_MESSAGE, onMessage));
    return notices;
  };

  it('warns the operator and starts the recovery', { skip: !MCPenable }, (t) => {
    let recovered = 0;
    withMcp(t, { isReady: () => false, state: 'degraded', recover: () => recovered++ });
    const notices = collect(t, 'no-tools');
    MessageOrchestrator._warnIfNoToolServer('no-tools', { allowedTools: null });
    assert.equal(notices.length, 1);
    assert.equal(notices[0].status, 'warning');
    assert.equal(recovered, 1);
  });

  it('says nothing when the tools are up, or when the agent asks for none', { skip: !MCPenable }, (t) => {
    let recovered = 0;
    withMcp(t, { isReady: () => true, state: 'ready', recover: () => recovered++ });
    const notices = collect(t, 'tools-ok');
    MessageOrchestrator._warnIfNoToolServer('tools-ok', { allowedTools: null });
    withMcp(t, { isReady: () => false, state: 'failed', recover: () => recovered++ });
    MessageOrchestrator._warnIfNoToolServer('tools-ok', { allowedTools: [] });
    assert.deepEqual(notices, []);
    assert.equal(recovered, 0);
  });
});

describe('executeToolCalls records every call it dispatches', () => {
  const toolCall = (id, name = 'read_status') => ({ type: 'function_call', call_id: id, name, arguments: '{}' });

  function setup(t, executeTool) {
    const previous = { ...legacyDeps };
    t.after(() => Object.assign(legacyDeps, previous));
    Object.assign(legacyDeps, {
      llmHandler: {
        handleToolCall: async (call, execute) => {
          try {
            return {
              type: 'function_call_output',
              call_id: call.call_id,
              output: JSON.stringify(await execute(call.name, {})),
            };
          } catch (error) {
            return {
              type: 'function_call_output',
              call_id: call.call_id,
              output: JSON.stringify({ error: error.message }),
            };
          }
        },
      },
      mcpClient: { executeTool },
    });
  }

  const runsOf = (chatId) =>
    sequelize.models.ChatToolRun.findAll({ where: { chatId }, order: [['id', 'ASC']], raw: true });

  it('keeps the duration and the outcome of a call that worked, one the tool flagged and one that threw', async (t) => {
    setup(t, async (name) => {
      if (name === 'read_status') return { content: [{ type: 'text', text: 'ok' }] };
      if (name === 'get_devices') return { isError: true, content: [{ type: 'text', text: 'no such device' }] };
      throw connectionError();
    });
    const chatId = `runs-${Date.now()}`;
    await MessageOrchestrator.executeToolCalls(
      [toolCall('c1'), toolCall('c2', 'get_devices'), toolCall('c3', 'get_fleet_telemetry')],
      chatId,
      { turnId: 'turn-1' }
    );

    const runs = await runsOf(chatId);
    assert.deepEqual(
      runs.map(({ callId, toolName, status, errorType, turnId }) => ({ callId, toolName, status, errorType, turnId })),
      [
        { callId: 'c1', toolName: 'read_status', status: 'ok', errorType: null, turnId: 'turn-1' },
        { callId: 'c2', toolName: 'get_devices', status: 'error', errorType: 'tool', turnId: 'turn-1' },
        { callId: 'c3', toolName: 'get_fleet_telemetry', status: 'error', errorType: 'connection', turnId: 'turn-1' },
      ]
    );
    assert.ok(runs.every((run) => Number.isInteger(run.durationMs) && run.durationMs >= 0));
    assert.equal(runs[1].errorMessage, 'no such device');
  });

  it('a call the approval gate refuses is a "denied" row, and the tool never ran', async (t) => {
    let executed = 0;
    setup(t, async () => {
      executed++;
      return {};
    });
    const chatId = `denied-${Date.now()}`;
    // start_mission is in TOOL_APPROVAL_REQUIRED by default and there is no approval for it
    await MessageOrchestrator.executeToolCalls([toolCall('c1', 'start_mission')], chatId, { turnId: 'turn-2' });
    const [run] = await runsOf(chatId);
    if (TOOL_APPROVAL_ENFORCE) {
      assert.equal(executed, 0);
      assert.equal(run.status, 'denied');
      assert.equal(run.errorType, 'denied');
    } else {
      assert.equal(run.status, 'ok');
    }
  });
});
