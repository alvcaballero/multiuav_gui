import { eventBus, EVENTS } from '../common/eventBus.js';
import { logger } from '../common/logger.js';

/**
 * Marca un payload como dirigido a UN cliente (por su id de conexión) en vez de
 * broadcast. Una clase y no un campo `to` suelto en el payload: un payload normal
 * nunca puede confundirse con un destino. Ver `toClient`.
 */
class Targeted {
  constructor(clientId, payload) {
    this.clientId = clientId;
    this.payload = payload;
  }
}

/** Úsalo en una transformación de OUTBOUND_MAP para enviar solo a ese cliente. */
const toClient = (clientId, payload) => new Targeted(clientId, payload);

/**
 * Mapa declarativo evento → payload de salida.
 *
 * Cada entrada es una transformación pura `(data) => payload` que el dispatcher
 * genérico (`forward`) envía por WebSocket. Agregar un broadcast nuevo es una
 * línea acá, no un método más. Si devuelve `toClient(clientId, payload)`, va solo
 * a ese cliente en lugar de a todos.
 *
 * El subscriber es 100% outbound: solo mapea eventos → mensajes WS. Los comandos
 * entrantes los maneja el WebsocketInboundRouter, no este archivo.
 */
const OUTBOUND_MAP = {
  // Misiones
  [EVENTS.MISSION_PLAN_SHOWN]: (mission) => ({
    missionPlan: { ...mission, name: mission.name || 'unnamed_mission' },
  }),
  [EVENTS.MISSION_UPDATED]: (data) => ({ missionUpdated: data }),
  [EVENTS.MISSION_SCHEDULE_UPDATED]: (data) => ({ scheduleUpdated: data }),
  [EVENTS.TASK_UPDATED]: (data) => ({ taskUpdated: data }),
  [EVENTS.MISSION_DECISION]: (data) => ({ missionDecision: data }),

  // Telemetría batcheada: positionBroadcastBatcher agrupa los devices que
  // cambiaron desde el último flush y emite esto cada WS_POSITIONS_INTERVAL_MS
  // (ver positionBroadcastBatcher.js). El snapshot completo al conectar va
  // aparte, por WelcomeMessage (no pasa por acá).
  [EVENTS.POSITION_UPDATED]: (positions) => (positions && Object.keys(positions).length ? { positions } : null),
  [EVENTS.DEVICE_UPDATED]: (devices) => ({ devices: Object.values(devices) }),
  [EVENTS.SERVER_UPDATED]: (serverState) => ({ server: serverState }),

  // Inspector raw: solo al cliente que lo pidió (ver models/inspect/rawTap.js)
  [EVENTS.RAW_MESSAGE]: ({ clientId, ...raw }) => toClient(clientId, { raw }),
  [EVENTS.RAW_STATUS]: ({ clientId, ...status }) => toClient(clientId, { rawStatus: status }),
  [EVENTS.LIDAR_STATUS]: ({ clientId, ...status }) => toClient(clientId, { lidarStatus: status }),

  // Sistema
  [EVENTS.EVENT_CREATED]: (event) => ({ events: [event] }),

  // Chat
  [EVENTS.CHAT_CREATED]: (data) => ({ chatCreated: data }),
  [EVENTS.CHAT_BUSY]: ({ chatId, busy }) => ({ chatBusy: { chatId, busy } }),
  [EVENTS.CHAT_ACTIVITY]: ({ chatId, phase, label }) => ({ chatActivity: { chatId, phase, label } }),
  [EVENTS.CHAT_ASSISTANT_MESSAGE]: ({ chatId, message }) => ({
    chat: {
      chatId,
      from: 'assistant',
      message,
      timestamp: new Date().toISOString(),
    },
  }),
  [EVENTS.CHAT_TOOL_APPROVAL_REQUESTED]: ({ chatId, requests }) => ({
    chatToolApproval: { chatId, kind: 'requested', requests },
  }),
  [EVENTS.CHAT_TOOL_APPROVAL_RESOLVED]: ({ chatId, resolutions }) => ({
    chatToolApproval: { chatId, kind: 'resolved', resolutions },
  }),
  [EVENTS.CHAT_TOOL_APPROVAL_FAILED]: ({ chatId, failures }) => ({
    chatToolApproval: { chatId, kind: 'failed', failures },
  }),
};

/**
 * Subscriber que escucha eventos del EventBus y los envía a través de WebSocket
 *
 * Este subscriber desacopla la lógica de negocio (models) del transporte (WebSocket).
 * Cualquier componente puede emitir eventos sin conocer cómo se transportan.
 */
export class WebSocketSubscriber {
  constructor(wsController) {
    if (!wsController) {
      throw new Error('WebSocketSubscriber requires a websocketController instance');
    }

    this.wsController = wsController;
    this.listeners = [];

    logger.info('WebSocketSubscriber initializing');
    this.setupSubscriptions();
  }

  /**
   * Configura todas las suscripciones a eventos: cada entrada del `OUTBOUND_MAP`
   * se registra como un broadcast declarativo. Sin handlers imperativos.
   */
  setupSubscriptions() {
    for (const [eventName, transform] of Object.entries(OUTBOUND_MAP)) {
      this.subscribe(eventName, (data) => this.forward(eventName, transform, data));
    }

    logger.info('WebSocketSubscriber subscriptions ready', {
      subscriptions: this.listeners.length,
    });
  }

  /**
   * Helper para suscribirse a eventos y mantener track
   */
  subscribe(eventName, handler) {
    const wrappedHandler = eventBus.onSafe(eventName, handler);
    this.listeners.push({ eventName, handler: wrappedHandler });
  }

  /**
   * Dispatcher genérico: aplica la transformación del mapa y envía el payload.
   * Si la transformación devuelve algo vacío, no envía nada.
   */
  forward(eventName, transform, data) {
    logger.debug('WebSocketSubscriber → outbound', { event: eventName });

    const payload = transform(data);
    if (payload == null) return;

    if (payload instanceof Targeted) {
      this.wsController.sendToClient(payload.clientId, payload.payload);
      return;
    }

    this.wsController.sendMessage(payload);
  }

  /**
   * Limpia todas las suscripciones
   */
  cleanup() {
    logger.info('WebSocketSubscriber cleanup', {
      listeners: this.listeners.length,
    });

    this.listeners.forEach(({ eventName, handler }) => {
      eventBus.removeListener(eventName, handler);
    });

    this.listeners = [];
  }
}
