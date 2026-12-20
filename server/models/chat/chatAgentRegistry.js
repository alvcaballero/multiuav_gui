import { agents as allProfiles, userAgents, DEFAULT_AGENT } from './agents/index.js';
import { ChatDefaultAgent, EveAgents, EveAgentInfo, EveDefaultAgent, EveEnable } from '../../config/config.js';
import { logger } from '../../common/logger.js';

/**
 * The agents a person can start a chat with, whatever engine runs them: the legacy profiles a user may pick
 * (`agents/index.js` `userAgents`) and the eve agents the GCS is configured for (`EVE_AGENTS`). One list, one default,
 * and ONE place that turns "I want this agent" into the engine that runs it, so the panel offers a single "new chat"
 * and the controller never has to guess an engine from two different fields.
 *
 * An agent is identified by `engine + name`: the two namespaces are separate (a legacy profile and an eve agent may
 * share a name). The API takes a bare `agent` name too: legacy wins on a collision, and `engine: 'eve'` says otherwise.
 */

/** A refusal the caller can fix: `status` is the HTTP code the controller answers with. */
export class ChatAgentError extends Error {
  constructor(message, status = 400) {
    super(message);
    this.name = 'ChatAgentError';
    this.status = status;
  }
}

/**
 * Pure factory: every dependency is a parameter, so a test builds a registry with its own agents. The instance the
 * server uses (`chatAgents`, below) is this one bound to the real config.
 * @param {object} [deps]
 * @param {Record<string, {description?: string, suggestions?: string[]}>} [deps.profiles] legacy agents a user may pick
 * @param {Record<string, unknown>} [deps.everyProfile] every legacy profile (the API still takes any via `agentProfile`)
 * @param {Record<string, string>} [deps.eveAgents] eve agent name → base URL
 * @param {Record<string, {description?: string, suggestions?: string[]}>} [deps.eveInfo] what `EVE_AGENTS` says about each
 * @param {boolean} [deps.eveEnabled]
 * @param {string} [deps.eveDefault] the eve agent used when only the engine is known
 * @param {string} [deps.legacyDefault] the legacy profile used when nothing is said
 * @param {string} [deps.configuredDefault] CHAT_DEFAULT_AGENT ('' = none)
 * @param {{ warn: (message: string) => void }} [deps.log]
 */
export function createChatAgentRegistry({
  profiles = userAgents,
  everyProfile = allProfiles,
  eveAgents = EveAgents,
  eveInfo = EveAgentInfo,
  eveEnabled = EveEnable,
  eveDefault = EveDefaultAgent,
  legacyDefault = DEFAULT_AGENT,
  configuredDefault = ChatDefaultAgent,
  log = logger,
} = {}) {
  const warned = new Set();
  const warnOnce = (message) => {
    if (warned.has(message)) return;
    warned.add(message);
    log.warn(message);
  };

  /**
   * Legacy agents first (in the order of `agents/index.js`), then the eve ones (in the order of `EVE_AGENTS`). A legacy
   * agent is named by its registry key (what a chat stores as `agentProfile`), not by the frontmatter `name`:
   * defaultFast.md declares `name: default`. The starter prompts live in each .md (`suggestions`), not in the UI.
   */
  const list = () => [
    ...Object.entries(profiles).map(([name, profile]) => ({
      name,
      engine: 'legacy',
      description: profile.description ?? '',
      suggestions: profile.suggestions ?? [],
    })),
    // eve cannot describe its agents (it has no endpoint that lists them): what is shown is what `EVE_AGENTS` declares
    // next to the URL, and nothing but the name when it declares nothing
    ...(eveEnabled
      ? Object.keys(eveAgents).map((name) => ({
          name,
          engine: 'eve',
          description: eveInfo[name]?.description ?? '',
          suggestions: eveInfo[name]?.suggestions ?? [],
        }))
      : []),
  ];

  /** Names that exist in both engines: an API call with a bare name cannot tell them apart. */
  const collisions = () => {
    if (!eveEnabled) return [];
    return Object.keys(profiles).filter((name) => Object.hasOwn(eveAgents, name));
  };

  /**
   * What a new chat starts with: CHAT_DEFAULT_AGENT, else the legacy default profile, else (neither exists) the first
   * agent. A configured name that matches nothing is a typo worth saying, not a silent switch.
   * @returns {{ name: string, engine: 'legacy'|'eve' } | null} null only when there is no agent at all
   */
  const defaultAgent = () => {
    const agents = list();
    const wanted = configuredDefault || legacyDefault;
    const found = agents.find((agent) => agent.name === wanted);
    if (found) return { name: found.name, engine: found.engine };
    if (configuredDefault) {
      warnOnce(
        `CHAT_DEFAULT_AGENT='${configuredDefault}' matches no agent (${agents.map((a) => a.name).join(', ') || 'none'}): ` +
          `a new chat starts with '${agents[0]?.name ?? 'nothing'}'`
      );
    }
    return agents[0] ? { name: agents[0].name, engine: agents[0].engine } : null;
  };

  /** What `GET /api/chat/agents` answers: the list, and the one the panel preselects. */
  const describe = () => {
    const taken = collisions();
    if (taken.length > 0) {
      warnOnce(`chat agents named in both engines (${taken.join(', ')}): a bare 'agent' means the legacy one; send engine: 'eve' for the other`);
    }
    const chosen = defaultAgent();
    // `default` stays the NAME (the shape the client already read); `defaultEngine` says which of the two it is
    return { default: chosen?.name ?? legacyDefault, defaultEngine: chosen?.engine ?? 'legacy', agents: list() };
  };

  /**
   * The engine and agent a create-chat request asks for. `name` is null for a legacy chat that names no profile (it
   * runs the default one, as every chat did before this).
   * - `engine: 'eve'` (+ optional `agent`, else the eve default): an eve chat.
   * - `agentProfile`: a legacy profile, ANY of them (the evaluator and the planner use the ones not offered to a user).
   * - `agent` alone: whichever engine the list says runs it.
   * - nothing: legacy, default profile. Never CHAT_DEFAULT_AGENT: a caller that names no agent keeps what it always got.
   * @param {{ engine?: string, agent?: string, agentProfile?: string }} request
   * @returns {{ engine: 'legacy'|'eve', name: string|null }}
   * @throws {ChatAgentError}
   */
  const choose = ({ engine, agent, agentProfile } = {}) => {
    if (engine != null && engine !== 'eve') {
      throw new ChatAgentError(`Invalid engine '${engine}'. Only 'eve' is a valid opt-in.`);
    }
    if (engine === 'eve') {
      if (!eveEnabled) throw new ChatAgentError('The eve engine is disabled (set EVE_ENABLE=true to allow it).');
      const name = agent ?? eveDefault;
      if (!Object.hasOwn(eveAgents, name)) {
        throw new ChatAgentError(`Unknown eve agent '${name}'. Configured: ${Object.keys(eveAgents).join(', ')}.`);
      }
      return { engine: 'eve', name };
    }
    if (agentProfile) {
      if (!Object.hasOwn(everyProfile, agentProfile)) throw new ChatAgentError(`Invalid agentProfile '${agentProfile}'.`);
      return { engine: 'legacy', name: agentProfile };
    }
    if (agent != null) {
      const found = list().find((candidate) => candidate.name === agent);
      if (!found) {
        throw new ChatAgentError(`Unknown agent '${agent}'. Available: ${list().map((a) => a.name).join(', ')}.`);
      }
      return { engine: found.engine, name: found.name };
    }
    return { engine: 'legacy', name: null };
  };

  return { list, describe, defaultAgent, choose, collisions };
}

/** The registry of this server: the real agents, the real config. */
export const chatAgents = createChatAgentRegistry();
