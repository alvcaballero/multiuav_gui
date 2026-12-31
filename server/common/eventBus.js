import { EventEmitter } from 'events';
import { logger } from './logger.js';

/**
 * Sistema centralizado de eventos para desacoplar la comunicación entre componentes.
 *
 * Eventos disponibles:
 * - 'mission:created' - Nueva misión creada
 * - 'mission:updated' - Misión actualizada
 * - 'mission:init' - Misión inicializada
 * - 'event:created' - Nuevo evento del sistema
 * - 'position:updated' - Posición actualizada
 * - 'device:updated' - Dispositivo actualizado
 * - 'server:updated' - Estado del servidor actualizado
 * - 'chat:created' - Chat nuevo creado por el server (notificación al cliente)
 * - 'chat:assistant_message' - Nuevo mensaje de chat del asistente
 */
class EventBus extends EventEmitter {
  constructor() {
    super();
    // Incrementar límite de listeners (por defecto es 10)
    this.setMaxListeners(50);

    this.setupLogging();
  }

  setupLogging() {
    // Log de todos los eventos emitidos (útil para debugging)
    const originalEmit = this.emit.bind(this);
    this.emit = (eventName, ...args) => {
      // logger.debug('EventBus emit', {
      //   eventName,
      //   hasData: args.length > 0,
      //   listeners: this.listenerCount(eventName),
      // });
      return originalEmit(eventName, ...args);
    };
  }

  /**
   * Emite un evento de forma segura, capturando errores de los listeners
   * @param {string} eventName - Nombre del evento
   * @param {any} data - Datos del evento
   * @returns {boolean} - true si el evento fue emitido correctamente
   */
  emitSafe(eventName, data) {
    try {
      const hasListeners = this.listenerCount(eventName) > 0;

      if (!hasListeners) {
        logger.warn('EventBus: No listeners for event', { eventName });
      }

      this.emit(eventName, data);
      return true;
    } catch (error) {
      logger.error('EventBus emit error', {
        eventName,
        error: error.message,
        stack: error.stack,
      });
      return false;
    }
  }

  /**
   * Registra un listener con manejo automático de errores
   * @param {string} eventName - Nombre del evento
   * @param {Function} listener - Función callback
   */
  onSafe(eventName, listener) {
    const wrappedListener = async (...args) => {
      try {
        await listener(...args);
      } catch (error) {
        logger.error('EventBus listener error', {
          eventName,
          error: error.message,
          stack: error.stack,
        });
      }
    };

    this.on(eventName, wrappedListener);
    return wrappedListener; // Retornar para poder hacer removeListener después
  }

  /**
   * Obtiene estadísticas del EventBus
   */
  getStats() {
    const events = this.eventNames();
    const stats = {
      totalEvents: events.length,
      events: {},
    };

    events.forEach((eventName) => {
      stats.events[eventName] = {
        listeners: this.listenerCount(eventName),
      };
    });

    return stats;
  }

  /**
   * Limpia todos los listeners (útil para testing y shutdown)
   */
  cleanup() {
    logger.info('EventBus cleanup', this.getStats());
    this.removeAllListeners();
  }
}

// Singleton exportado
export const eventBus = new EventBus();

// Constantes de eventos para evitar typos
export const EVENTS = Object.freeze({
  // Misiones
  MISSION_PLAN_SHOWN: 'mission:plan:shown', // Raw plan pushed to the client editor (manual/chat create, automatic planner init)
  MISSION_UPDATED: 'mission:updated', // Mission DB row created/edited (status, endTime, etc.)
  MISSION_SCHEDULE_UPDATED: 'mission:schedule:updated', // MissionSchedule DB row created/changed
  MISSION_DECISION: 'mission:decision', // MissionDecision DB row created/changed (missionFailure)
  TASK_UPDATED: 'mission:task:updated', // MissionTask DB row created/edited (status, currentWp, etc.)
  TASK_DEVICE_RELEASED: 'mission:task:device_released', // Internal: a task's state machine ended, its device is free for the next task
  DEVICE_MISSION_STOPPED: 'mission:device_stopped', // Internal: the vehicle itself ended its mission before the last waypoint ({deviceId, reason, message})

  // Eventos del sistema
  DEVICE_FAILSAFE: 'device:failsafe', // Internal: telemetry's failsafe flag changed ({deviceId, active})
  EVENT_CREATED: 'event:created',
  GEOFENCES_CHANGED: 'geofences:changed', // Internal: a geofence was created, edited or deleted (geofenceMonitor)

  // Posiciones
  POSITION_UPDATED: 'position:updated', // Batched broadcast to clients: payload is the devices that changed since the last flush, sent every WS_POSITIONS_INTERVAL_MS
  POSITION_RECEIVED: 'position:received', // Raw per-message signal, internal only (mission tracking)
  CAMERA_RECEIVED: 'camera:received', // Raw per-message signal, internal only (camera stream subscriber)
  POSITION_HISTORY_WARNING: 'position:history:warning',
  TELEMETRY_PATCH: 'position:patch', // Internal: every telemetry patch, position or not (missionControl)

  // Dispositivos
  DEVICE_UPDATED: 'device:updated',

  // Servidor
  SERVER_UPDATED: 'server:updated',
  // Chat
  CHAT_CREATED: 'chat:created',
  CHAT_USER_MESSAGE: 'chat:user_message',
  CHAT_ASSISTANT_MESSAGE: 'chat:assistant_message',
  CHAT_BUSY: 'chat:busy',
  CHAT_ACTIVITY: 'chat:activity',
  CHAT_TOOL_APPROVAL_REQUESTED: 'chat:tool_approval_requested',
  CHAT_TOOL_APPROVAL_RESOLVED: 'chat:tool_approval_resolved',
  CHAT_TOOL_APPROVAL_FAILED: 'chat:tool_approval_failed',
  CHAT_TOOL_APPROVAL_RESPONSE: 'chat:tool_approval_response',
  // Inspector de mensajes raw (ver models/inspect/rawTap.js)
  RAW_SUBSCRIBE: 'raw:subscribe', // WS inbound: a client asks to see a device slot's raw messages
  RAW_UNSUBSCRIBE: 'raw:unsubscribe', // WS inbound: a client stops
  RAW_MESSAGE: 'raw:message', // Per-client: a raw message for ONE subscribed client (targeted outbound)
  RAW_STATUS: 'raw:status', // Per-client: the answer to a raw:subscribe (accepted, or why not)
  // Nube de puntos del lidar bajo demanda (ver models/lidar/lidarStream.js). Los frames van binarios
  // por el controller (sendBinaryToClient), no por el EventBus: solo el estado pasa por acá.
  LIDAR_SUBSCRIBE: 'lidar:subscribe', // WS inbound: a client asks for a device's point cloud ({deviceId, level})
  LIDAR_UNSUBSCRIBE: 'lidar:unsubscribe', // WS inbound: a client stops
  LIDAR_STATUS: 'lidar:status', // Per-client: the answer to a subscribe (accepted, or why not) / the stream ended
  // Sistema
  SYSTEM_ERROR: 'system:error',
  SYSTEM_SHUTDOWN: 'system:shutdown',
});
