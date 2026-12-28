import { MessageOrchestrator } from './legacy/chat.js';
import { EveOrchestrator } from './eve/eveOrchestrator.js';
import { ChatHistoryManager } from './chatHistoryManager.js';

// The engines a chat can run on, behind ONE port, and the registry that says which one runs a chat.
//
// The port (what the controller may ask of an engine, whichever it is):
//   name                                       'legacy' | 'eve'
//   isReady() / status()                       can it take a message now (the 503 of POST /chat), and why not
//   processMessage(chatId, message)            send the operator's message
//   respondToInput(chatId, responses, ctx)     answer what the engine parked on a person (a tool approval)
//   getPendingApprovals(chatId)                what is still waiting for that answer
//   cancel(chatId)                             stop what it is doing
//   getTurnStatus(chatId)                      OPTIONAL, only eve: is the last turn running, or how did it end
//
// The orchestrators keep their own names for these (legacy `respondToApproval`, eve `respondToInput`) and stay
// untouched: the adapters below are the only place that knows both. Each call looks the method up on the class when
// it happens, never when this module loads: the orchestrators are stateful singletons and a test replaces their methods.

export const legacyEngine = {
  name: 'legacy',
  isReady: () => MessageOrchestrator.isReady(),
  status: () => MessageOrchestrator.status(),
  processMessage: (chatId, message) => MessageOrchestrator.processMessage(chatId, message),
  // `responderPrincipalId` is recorded, not trusted: the GCS has no users on the socket yet
  respondToInput: (chatId, responses, { responderPrincipalId = null } = {}) =>
    MessageOrchestrator.respondToApproval(chatId, responses, { responderPrincipalId }),
  getPendingApprovals: (chatId) => MessageOrchestrator.getPendingApprovals(chatId),
  cancel: (chatId) => MessageOrchestrator.cancel(chatId),
};

export const eveEngine = {
  name: 'eve',
  // eve is its own process: there is nothing of ours to be "not ready". A connection problem shows up when a
  // message is sent (`explainEveError`), as the operator's error in the chat
  isReady: () => true,
  status: () => null,
  processMessage: (chatId, message) => EveOrchestrator.processMessage(chatId, message),
  // eve owns the approval of its chats and the GCS records no operator there, so the context is not used
  respondToInput: (chatId, responses) => EveOrchestrator.respondToInput(chatId, responses),
  getPendingApprovals: (chatId) => EveOrchestrator.getPendingApprovals(chatId),
  cancel: (chatId) => EveOrchestrator.cancel(chatId),
  getTurnStatus: (chatId) => EveOrchestrator.getTurnStatus(chatId),
};

/**
 * @param {Object} deps
 * @param {Record<string, typeof legacyEngine>} deps.engines every engine by name
 * @param {(chatId: string) => Promise<{ engine?: string } | null | undefined>} deps.metadataOf the stored metadata of a chat
 * @param {string} [deps.fallback] the engine of a chat that did not ask for another
 */
export const createChatEngines = ({ engines, metadataOf, fallback = 'legacy' }) => ({
  /**
   * The engine a chat runs on: the one its metadata opted into at creation (`POST /chats`), else the fallback.
   * A chat with no row yet (a new id), or one that names an engine this server does not have, runs on the fallback.
   * @param {string} [chatId]
   */
  async engineOf(chatId) {
    if (!chatId) return engines[fallback];
    const asked = (await metadataOf(chatId))?.engine;
    return Object.hasOwn(engines, asked) ? engines[asked] : engines[fallback];
  },
});

export const chatEngines = createChatEngines({
  engines: { legacy: legacyEngine, eve: eveEngine },
  metadataOf: (chatId) => ChatHistoryManager.getChatMetadata(chatId),
});
