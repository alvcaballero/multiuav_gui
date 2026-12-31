import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { MissionMonitor, chatIdOfMission } from '../../models/chat/missionMonitor.js';

const MISSION = 7;
const CHAT = chatIdOfMission(MISSION);

/** A monitor with a fake clock, eve and mission. */
function setup(overrides = {}) {
  const world = { now: 1_000_000, sent: [], metadata: {}, turn: 'done', pending: [], down: false, wp: '1/4' };
  const monitor = new MissionMonitor({
    agent: 'monitor',
    summaryMs: 120000,
    coalesceMs: 3000,
    maxTurns: 10,
    language: 'Spanish',
    backoffMs: 5000,
    clock: () => world.now,
    missionStatus: async () => ({
      mission: { status: 'running' },
      tasks: [{ taskId: 1, status: 'running', wp: world.wp }],
      devices: [],
      openIncidents: [],
    }),
    runningMissions: async () => [],
    health: async () => {
      if (world.down) throw new Error('fetch failed');
    },
    chats: {
      getChatMetadata: async () => world.metadata,
      getOrCreateChat: async (id, metadata) => {
        world.metadata = { ...metadata, ...world.metadata };
      },
      updateChat: async (id, { metadata }) => Object.assign(world.metadata, metadata),
    },
    engine: {
      getTurnStatus: async () => ({ status: world.turn }),
      getPendingApprovals: async () => world.pending,
      processMessage: async (chatId, message) => world.sent.push([chatId, message]),
    },
    ...overrides,
  });
  monitor.onMission({ id: MISSION, status: 'running' });
  const after = async (ms) => {
    world.now += ms;
    await monitor.tick();
  };
  const incident = (code, severity = 'critical', deviceId = 3, state = 'raised') =>
    monitor.onEvent({
      type: 'mission_incident',
      missionId: MISSION,
      deviceId,
      attributes: { code, state, severity, taskId: 1 },
    });
  return { world, monitor, after, incident };
}

describe('mission monitor', () => {
  test('a failed task and a block no manoeuvre solved wake it, other warnings do not', async () => {
    const { world, monitor, after } = setup();
    const event = (attributes) => monitor.onEvent({ type: 'warning', missionId: MISSION, deviceId: 3, attributes });
    event({ action: 'MissionControl', message: 'x' });
    event({ action: 'ObstacleAssist', code: 'MANOEUVRE', taskId: 1 });
    await after(4000);
    assert.equal(world.sent.length, 0);
    event({ action: 'MissionFailure', taskId: 1 });
    event({ action: 'ObstacleAssist', code: 'ATTEMPTS_EXHAUSTED', taskId: 1 });
    await after(4000);
    assert.match(world.sent[0][1], /critical TASK_FAILED, device 3, task 1[\s\S]*warning ATTEMPTS_EXHAUSTED/);
  });

  test('a burst of incidents is one message, info and cleared ones none', async () => {
    const { world, after, incident } = setup();
    incident('MISSION_PAUSED', 'info');
    incident('LINK_LOST', 'warning', 3, 'cleared');
    await after(4000);
    assert.equal(world.sent.length, 0);

    incident('FAILSAFE');
    incident('LINK_LOST', 'warning');
    await after(1000);
    assert.equal(world.sent.length, 0, 'still gathering the burst');
    await after(3000);
    assert.equal(world.sent.length, 1);
    const [chatId, message] = world.sent[0];
    assert.equal(chatId, CHAT);
    assert.match(message, /critical FAILSAFE, device 3, task 1/);
    assert.match(message, /warning LINK_LOST/);
    assert.match(message, /Spanish/);
    assert.equal(world.metadata.eveAgent, 'monitor');
  });

  test('a running turn or an open approval queues the incident, nothing is lost', async () => {
    const { world, after, incident } = setup();
    incident('FAILSAFE');
    await after(4000);
    assert.equal(world.sent.length, 1);

    world.turn = 'running';
    incident('LINK_LOST', 'warning');
    await after(4000);
    world.turn = 'waiting';
    await after(200000);
    world.turn = 'done';
    world.pending = [{ requestId: 'r1' }];
    await after(1000);
    assert.equal(world.sent.length, 1, 'free text would withdraw the approval');

    world.pending = [];
    await after(1000);
    assert.equal(world.sent.length, 2);
    assert.match(world.sent[1][1], /LINK_LOST/);
  });

  test('the summary is skipped when nothing changed', async () => {
    const { world, after } = setup();
    await after(120000);
    assert.equal(world.sent.length, 1);
    await after(120000);
    assert.equal(world.sent.length, 1);
    world.wp = '2/4';
    await after(120000);
    assert.equal(world.sent.length, 2);
    assert.match(world.sent[1][1], /Periodic summary/);
  });

  test('eve down backs off, writes nothing and costs no turn', async () => {
    const { world, after, incident } = setup();
    world.down = true;
    incident('FAILSAFE');
    await after(4000);
    await after(1000);
    assert.equal(world.sent.length, 0);
    assert.equal(world.metadata.monitorTurns, undefined);

    world.down = false;
    await after(5000);
    assert.equal(world.sent.length, 1);
    assert.match(world.sent[0][1], /FAILSAFE/);
  });

  test('one final message at the end of the mission', async () => {
    const { world, monitor, after } = setup();
    monitor.onMission({ id: MISSION, status: 'finish' });
    monitor.onMission({ id: MISSION, status: 'done' });
    await after(1000);
    await after(200000);
    assert.equal(world.sent.length, 1);
    assert.match(world.sent[0][1], /ended with status "finish"/);
  });

  test('the turns of a mission are bounded, one kept for the end', async () => {
    const { world, monitor, after, incident } = setup({ maxTurns: 4 });
    for (let i = 0; i < 5; i++) {
      world.wp = `${i}/9`;
      await after(120000);
    }
    assert.equal(world.sent.length, 2, 'summaries take half');
    for (let i = 0; i < 5; i++) {
      incident('FAILSAFE');
      await after(4000);
    }
    assert.equal(world.sent.length, 3);
    monitor.onMission({ id: MISSION, status: 'error' });
    await after(1000);
    assert.equal(world.sent.length, 4);
  });
});
