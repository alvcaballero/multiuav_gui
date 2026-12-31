import { devicesController } from './devices.js';
import { rosController } from './ros.js';
import { positionsController } from './positions.js';
import { planningController } from './planning.js';
import { logger } from '../common/logger.js';
import { eventBus, EVENTS } from '../common/eventBus.js';
import { WS_STATE_INTERVAL_MS, MqttEnable } from '../config/config.js';
import { getMqttServer } from '../models/mqtt/index.js';

// What the connection chips of the UI show. `mqttState` only travels when MQTT is enabled: its
// absence tells the client not to draw the chip at all.
async function serverState() {
  const ros = await rosController.getServerStatus();
  const state = { rosState: ros.state };
  if (MqttEnable) state.mqttState = getMqttServer()?.connectionState() ?? 'disconnect';
  return state;
}
import { encodeCameraFrame } from '../subscribers/cameraStreamSubscriber.js';

let wsController = null;

export class websocketController {
  constructor(wsManager) {
    this.wsManager = wsManager;

    this.interval_server = setInterval(this.updateserver.bind(this), WS_STATE_INTERVAL_MS);
    // wellcome msg
    this.setupWelcomeMessage();
  }

  setupWelcomeMessage() {
    this.wsManager.onClientConnect = async (client) => {
      const msg = await this.WelcomeMessage();
      this.sendMessage(msg, client);

      // Camera frames push on arrival now (see CameraStreamSubscriber), not on
      // the polling interval — so a client connecting mid-session needs an
      // explicit unicast of whatever's cached, or it sees nothing until the
      // next ROS frame for that device.
      const camera = await positionsController.getCamera();
      Object.values(camera).forEach((payload) => {
        this.sendBinary(encodeCameraFrame(payload), client);
      });
    };
  }

  sendMessage(msg, client = null) {
    const serialized = typeof msg === 'string' ? msg : JSON.stringify(msg);
    if (client) {
      client.send(serialized);
    } else {
      this.wsManager.broadcast(serialized);
    }
  }

  /** Unicast por id de conexión. false si ese cliente ya no está conectado. */
  sendToClient(clientId, msg) {
    const serialized = typeof msg === 'string' ? msg : JSON.stringify(msg);
    return this.wsManager.sendTo(clientId, serialized);
  }

  // A frame the browser cannot keep up with is dropped, not queued: the socket's buffer would grow
  // by the whole stream (a lidar frame is up to ~200 KB) and the viewer would fall seconds behind.
  // The camera pushes ~10 MB/s down the same socket, so the lidar limit has to leave room for a few
  // of its frames or the lidar would starve behind them. The camera limit is the lower one for the
  // same reason.
  static MAX_BUFFERED_BYTES = 4_000_000;
  static MAX_CAMERA_BUFFERED_BYTES = 1_000_000;

  /** Unicast binario por id de conexión. false si el cliente no está o va atrasado (el frame se descarta). */
  sendBinaryToClient(clientId, buffer) {
    const socket = this.wsManager.getClient(clientId)?.client;
    if (!socket || socket.readyState !== 1) return false;
    if (socket.bufferedAmount > websocketController.MAX_BUFFERED_BYTES) return false;
    socket.send(buffer);
    return true;
  }

  isClientConnected(clientId) {
    return this.wsManager.getClient(clientId)?.client.readyState === 1;
  }

  sendBinary(buffer, client) {
    client.send(buffer);
  }

  /** A live camera frame to every client that is keeping up; the others skip this one. */
  broadcastCameraFrame(buffer) {
    for (const { client: socket } of this.wsManager.clients.values()) {
      if (socket.readyState !== 1) continue;
      if (socket.bufferedAmount > websocketController.MAX_CAMERA_BUFFERED_BYTES) continue;
      socket.send(buffer);
    }
  }

  /**
   * Snapshot periódico de estado (server + devices) — mismo pipeline por eventos.
   *
   * Positions ya NO pasa por acá: `positionBroadcastBatcher` agrupa los devices
   * que cambiaron (vía `positionsController.updatePosition`, llamado en cada
   * mensaje ROS/FlatBuffer) y emite POSITION_UPDATED con el lote cada
   * WS_POSITIONS_INTERVAL_MS (ver models/positions/positionBroadcastBatcher.js).
   * Camera tampoco: se empuja frame a frame por CameraStreamSubscriber apenas ROS
   * publica uno nuevo (ver positionsController.updateCamera).
   *
   * El scheduler ya NO toca el socket: emite eventos de dominio y el
   * WebSocketSubscriber es el único adaptador de salida (pipeline unificado).
   * El shaping del mensaje de salida vive en el subscriber (OUTBOUND_MAP).
   */
  async updateserver() {
    try {
      const devices = await devicesController.getAllDevices();

      eventBus.emitSafe(EVENTS.SERVER_UPDATED, await serverState());
      eventBus.emitSafe(EVENTS.DEVICE_UPDATED, devices);
    } catch (error) {
      logger.error('Error in updateserver', {
        error: error.message,
        stack: error.stack,
      });
    }
  }

  /**
   * Limpia los intervals y recursos del controller
   */
  destroy() {
    logger.info('websocketController cleanup');
    clearInterval(this.interval_server);
  }

  async WelcomeMessage() {
    const devices = await devicesController.getAllDevices();
    const positions = await positionsController.getLastPositions();
    const planning = await planningController.getDefaultPlanning();
    return {
      positions: positions,
      server: await serverState(),
      devices: Object.values(devices),
      markers: { bases: planning.markersbase, elements: planning.elements },
      planning: {
        id: planning.id,
        objetivo: planning.objetivo,
        loc: [],
        meteo: [],
        bases: planning.bases,
        settings: planning.settings,
        assignments: planning.assignments || [],
      },
    };
  }
}

export function initWebsocketController(wsManager) {
  wsController = new websocketController(wsManager);
  return wsController;
}

export function getWebsocketController() {
  return wsController;
}
