// ─── Waking the monitor agent ────────────────────────────────────────────────────
//
// One eve chat per running mission. The GCS writes in it: on a warning or critical incident (a burst is one message),
// a periodic summary and once at the end. eve's own schedules cannot do this (one minute at least, and an approval
// fails their session).
//
// Never while the chat has a turn running or waits for a person: free text sent to eve WITHDRAWS an open approval.
// Whatever is due waits for the next tick. Nothing here is awaited by the mission code, so eve being down only logs.
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { chatLogger as logger } from '../../common/logger.js';
import {
  MONITOR_AGENT,
  MONITOR_SUMMARY_MS,
  MONITOR_COALESCE_MS,
  MONITOR_MAX_TURNS,
  MONITOR_LANGUAGE,
} from '../../config/config.js';
import { MISSION_STATUS } from '../../config/status.js';
import { missionModel } from '../mission/mission.js';
import { missionStatusModel } from '../mission/missionStatus.js';
import { ChatHistoryManager } from './chatHistoryManager.js';
import { EveOrchestrator } from './eve/eveOrchestrator.js';
import { eveClient } from './eve/eveClient.js';

const TICK_MS = 1000;
const BACKOFF_MS = 5000;
const BACKOFF_MAX_MS = 300000;
const MAX_QUEUED = 20;
const WAKING = new Set(['critical', 'warning']);

export const chatIdOfMission = (missionId) => `chat_monitor_${missionId}`;

/** What has to change for a summary to be worth sending: no ages nor distances, battery in steps of 5%. */
function digestOf(status) {
  return JSON.stringify([
    status.mission.status,
    status.mission.controlState,
    status.tasks.map((t) => [t.taskId, t.status, t.controlState, t.wp]),
    status.devices.map((d) => [
      d.deviceId,
      d.link,
      d.stale,
      d.armState,
      d.flightMode,
      d.flightPhase,
      d.failsafe,
      d.battery.percent == null ? null : Math.floor(d.battery.percent / 5),
    ]),
    status.openIncidents.map((i) => [i.code, i.deviceId]),
    status.decisions?.map((d) => [d.decisionId, d.status, d.choice, d.proposedPlanId, d.reliefMissionId]),
  ]);
}

/** What an Event wakes the agent for: `{ code, severity, taskId }`, or null. */
function wakingOf({ type, attributes = {} }) {
  const { action, code, state, severity, taskId } = attributes;
  if (type === 'mission_incident') {
    return state === 'raised' && WAKING.has(severity) ? { code, severity, taskId } : null;
  }
  // missionFailure (a task failed) and obstacleAssist (no manoeuvre solved the block)
  if (action === 'MissionFailure') return { code: 'TASK_FAILED', severity: 'critical', taskId };
  if (action === 'ObstacleAssist' && code === 'ATTEMPTS_EXHAUSTED') return { code, severity: 'warning', taskId };
  return null;
}

const describe = (incident) =>
  `${incident.severity} ${incident.code}${incident.deviceId ? `, device ${incident.deviceId}` : ''}` +
  `${incident.taskId ? `, task ${incident.taskId}` : ''}`;

const defaults = () => ({
  agent: MONITOR_AGENT,
  summaryMs: MONITOR_SUMMARY_MS,
  coalesceMs: MONITOR_COALESCE_MS,
  maxTurns: MONITOR_MAX_TURNS,
  language: MONITOR_LANGUAGE,
  backoffMs: BACKOFF_MS,
  clock: () => Date.now(),
  missionStatus: (missionId) => missionStatusModel.ofMission(missionId),
  runningMissions: async () =>
    (await missionModel.getMissionValue(null, true)).filter((m) => m.status === MISSION_STATUS.RUNNING),
  health: (agent) => eveClient.getHealth(agent),
  chats: ChatHistoryManager,
  engine: EveOrchestrator,
});

export class MissionMonitor {
  constructor(overrides = {}) {
    this.deps = { ...defaults(), ...overrides };
    this.missions = new Map(); // missionId -> state
    this.listeners = [];
    this.timer = null;
  }

  async start({ tickMs = TICK_MS } = {}) {
    this._on(EVENTS.EVENT_CREATED, (event) => this.onEvent(event));
    this._on(EVENTS.MISSION_UPDATED, (mission) => this.onMission(mission));
    for (const mission of await this.deps.runningMissions()) this.onMission(mission);
    if (tickMs) {
      this.timer = setInterval(
        () => this.tick().catch((err) => logger.error(`missionMonitor: ${err.message}`)),
        tickMs
      );
      this.timer.unref();
    }
    logger.info(`missionMonitor: waking the eve agent '${this.deps.agent}' on running missions`);
  }

  stop() {
    clearInterval(this.timer);
    for (const [name, listener] of this.listeners) eventBus.off(name, listener);
    this.listeners = [];
    this.missions.clear();
  }

  _on(name, handler) {
    this.listeners.push([name, eventBus.onSafe(name, handler)]);
  }

  _state(missionId) {
    let state = this.missions.get(missionId);
    if (!state) {
      state = {
        incidents: new Map(), // `code:deviceId` -> incident, waiting to be told
        queuedAt: null,
        summaryAt: this.deps.clock(),
        digest: null,
        ended: null,
        busy: false,
        turns: null, // read from the chat on first use
        failures: 0,
        retryAt: 0,
        limitLogged: false,
      };
      this.missions.set(missionId, state);
    }
    return state;
  }

  onMission(mission) {
    const { id, status } = mission;
    if (status === MISSION_STATUS.RUNNING) return void this._state(id);
    const state = this.missions.get(id);
    if (state && status !== MISSION_STATUS.INIT) state.ended ??= status;
  }

  onEvent(event) {
    if (!event?.missionId) return;
    const { code, severity, taskId } = wakingOf(event) ?? {};
    if (!code) return;
    const state = this.missions.get(event.missionId);
    if (!state) return;
    const key = `${code}:${event.deviceId}`;
    if (state.incidents.size >= MAX_QUEUED && !state.incidents.has(key)) return;
    state.incidents.set(key, { code, severity, taskId, deviceId: event.deviceId });
    state.queuedAt ??= this.deps.clock();
  }

  async tick() {
    await Promise.all([...this.missions].map(([missionId, state]) => this._serve(missionId, state)));
  }

  async _serve(missionId, state) {
    const now = this.deps.clock();
    if (state.busy || now < state.retryAt) return;
    const incidentsDue = state.incidents.size > 0 && (state.ended || now - state.queuedAt >= this.deps.coalesceMs);
    const summaryDue = this.deps.summaryMs > 0 && !state.ended && now - state.summaryAt >= this.deps.summaryMs;
    if (!incidentsDue && !summaryDue && !state.ended) return;

    state.busy = true;
    try {
      await this._wake(missionId, state, { summaryOnly: !incidentsDue && !state.ended });
    } catch (err) {
      state.failures += 1;
      const wait = Math.min(this.deps.backoffMs * 2 ** (state.failures - 1), BACKOFF_MAX_MS);
      state.retryAt = this.deps.clock() + wait;
      logger.warn(`missionMonitor: mission ${missionId} not told, retrying in ${wait / 1000} s: ${err.message}`);
    } finally {
      state.busy = false;
    }
  }

  async _wake(missionId, state, { summaryOnly }) {
    const { chats, engine, agent } = this.deps;
    const chatId = chatIdOfMission(missionId);
    const metadata = await chats.getChatMetadata(chatId);
    state.turns ??= metadata.monitorTurns ?? 0;

    // The budget: summaries take at most half of it, incidents leave one turn for the end.
    const { maxTurns } = this.deps;
    const limit = state.ended ? maxTurns : summaryOnly ? Math.floor(maxTurns / 2) : maxTurns - 1;
    if (state.turns >= limit) {
      if (!state.limitLogged && !summaryOnly) {
        state.limitLogged = true;
        logger.warn(`missionMonitor: mission ${missionId} used its ${maxTurns} turns, no more messages`);
      }
      if (state.ended) return void this.missions.delete(missionId);
      if (summaryOnly) state.summaryAt = this.deps.clock();
      else this._clear(state);
      return;
    }

    if (metadata.engine === 'eve') {
      const { status } = await engine.getTurnStatus(chatId);
      if (status === 'running' || status === 'waiting') return; // it stays due
      if ((await engine.getPendingApprovals(chatId)).length > 0) return;
    }

    let digest = state.digest;
    let summary = null;
    try {
      summary = await this.deps.missionStatus(missionId);
      digest = digestOf(summary);
    } catch (err) {
      logger.warn(`missionMonitor: no status of mission ${missionId}: ${err.message}`);
    }
    if (summaryOnly && summary && digest === state.digest) {
      state.summaryAt = this.deps.clock();
      return;
    }

    // Asked first, so a dead eve does not fill the chat with messages nobody received.
    await this.deps.health(agent);
    await chats.getOrCreateChat(chatId, {
      name: `Monitor: mission ${missionId}`,
      engine: 'eve',
      eveAgent: agent,
      monitorMissionId: missionId,
    });

    const told = [...state.incidents.keys()];
    const ended = state.ended;
    const message = this._message(missionId, [...state.incidents.values()], ended);
    state.turns += 1;
    await chats.updateChat(chatId, { metadata: { monitorTurns: state.turns } });
    try {
      await engine.processMessage(chatId, message);
    } catch (error) {
      // A session eve no longer takes (expired, an older version): the next try opens a new one.
      if ([404, 409, 410].includes(error.status) && error.code !== 'session_not_ready') {
        await chats.updateChat(chatId, { metadata: { sessionId: null, eveCursor: null, eveTurn: null } });
      }
      throw error;
    }

    // What arrived while sending stays queued.
    for (const key of told) state.incidents.delete(key);
    state.queuedAt = state.incidents.size ? this.deps.clock() : null;
    state.summaryAt = this.deps.clock();
    state.digest = digest;
    state.failures = 0;
    if (ended) this.missions.delete(missionId);
  }

  _clear(state) {
    state.incidents.clear();
    state.queuedAt = null;
  }

  _message(missionId, incidents, ended) {
    const lines = [`[GCS monitor] Mission ${missionId}. Automatic message from the GCS, not from the operator.`];
    if (ended) lines.push(`The mission ended with status "${ended}". Give a short final report.`);
    else if (incidents.length) lines.push('New incidents:');
    else lines.push('Periodic summary.');
    lines.push(...incidents.map((incident) => `- ${describe(incident)}`));
    lines.push(`Check it with get_mission_status. Answer in ${this.deps.language}.`);
    return lines.join('\n');
  }
}
