// The agents a chat can start with, as `GET /api/chat/agents` lists them: legacy profiles and eve agents in ONE list.
// An agent is told apart by engine + name (the two namespaces are separate). Pure on purpose: the client has no test
// runner, so this is tested from server/test/test-chat-agents-client.js.

export const sameAgent = (a, b) => Boolean(a && b && a.engine === b.engine && a.name === b.name);

/**
 * The agent a NEW chat starts with: the one the person picked while it still exists in the list, else the one the
 * server preselects (`catalog.default` + `catalog.defaultEngine`), else the first. Null while the list has not loaded
 * (the chat is then created with no agent: a legacy chat on the default profile, as before there was a choice).
 * @param {{ default?: string, defaultEngine?: string, agents?: Array<{ name: string, engine: string }> } | null} catalog
 * @param {{ name: string, engine: string } | null} pick
 */
export const resolveDraftAgent = (catalog, pick) => {
  const agents = catalog?.agents ?? [];
  const picked = pick ? agents.find((agent) => sameAgent(agent, pick)) : null;
  if (picked) return picked;
  const defaultEngine = catalog?.defaultEngine ?? 'legacy';
  const preselected = agents.find(
    (agent) => agent.name === catalog?.default && agent.engine === defaultEngine,
  );
  return preselected ?? agents[0] ?? null;
};

/** Body of `POST /api/chat/chats` for an agent. Eve is an explicit opt-in on the wire, a legacy agent is a bare name. */
export const createChatBody = (agent) => {
  if (!agent) return {};
  return agent.engine === 'eve'
    ? { engine: 'eve', agent: agent.name, name: 'Eve chat' }
    : { agent: agent.name };
};
