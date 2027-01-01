import {
  port,
  RosEnable,
  FbEnable,
  MqttEnable,
  MqttUrl,
  MavlinkEnable,
  MavlinkLinks,
  LLMProvider,
  LLM,
  LLMApiKeys,
  LLMBaseURLs,
  LLMModel,
  LLMCompatibleVision,
  EveEnable,
  EveAgents,
  MONITOR_ENABLE as MonitorEnable,
  MONITOR_AGENT,
} from './config/config.js';
import { MissionMonitor } from './models/chat/missionMonitor.js';

import express, { json } from 'express';
import { createServer } from 'http';
import { join } from 'path';
import { MISSION_STOP_REASON } from './config/status.js';
import { corsMiddleware } from './middlewares/cors.js';
import { setupLogger } from './middlewares/logger.js';
import { errorHandler } from './middlewares/errorHandler.js';
import { checkFile } from './common/utils.js';
import { chatController } from './controllers/chat.js'; // LLM provider initialization
import { logger, logHelpers } from './common/logger.js';
import { getErrorPageHTML } from './views/errorPage.js';

//ws - for client
import { WebsocketManager } from './WebsocketManager.js';
import { WebsocketInboundRouter } from './WebsocketInboundRouter.js';
import { rawTap } from './models/inspect/rawTap.js';
import { telemetryWatchdog } from './models/inspect/telemetryWatchdog.js';
import { radioLinkMonitor } from './models/radio/radioLinkMonitor.js';
import { hostPingMonitor } from './models/radio/hostPingMonitor.js';
import { geofenceMonitor } from './models/geofenceMonitor.js';
import { geofenceModel } from './models/geofence.js';
import { positionsController } from './controllers/positions.js';
import { DevicesModel, deviceHealthMonitor } from './models/devices.js';
import { eventsController } from './controllers/events.js';
import { initWebsocketController } from './controllers/websocket.js';
import { setupRoutes } from './routes/index.js';

// EventBus and Subscribers
import { WebSocketSubscriber } from './subscribers/websocketSubscriber.js';
import { CameraStreamSubscriber } from './subscribers/cameraStreamSubscriber.js';
import { eventBus, EVENTS } from './common/eventBus.js';
import { lidarStream, LIDAR_SLOT } from './models/lidar/lidarStream.js';
import { devicesController } from './controllers/devices.js';
import { deviceModelsModel } from './models/deviceModels/deviceModels.js';
import { categoryModel } from './models/category.js';
import { positionsModel, positionHistorySampler, positionBroadcastBatcher } from './models/positions/index.js';
import { approvalSweeper } from './models/chat/legacy/approvalSweeper.js';
import { subAgentSweeper } from './models/chat/legacy/subAgentSweeper.js';
import { EveOrchestrator, eveRelay } from './models/chat/eve/eveOrchestrator.js';
import { missionWpTracking } from './models/mission/missionWpTracking.js';
import { taskDispatcher } from './models/mission/taskDispatcher.js';
import { missionSMModel } from './models/mission/missionSM.js';
import { missionModel } from './models/mission/mission.js';
import { aerostack2Link } from './models/mission/aerostack2Link.js';
import { missionLanding } from './models/mission/missionLanding.js';
import { missionControl } from './models/mission/missionControl.js';
import { obstacleAssist } from './models/mission/obstacleAssist.js';
import { missionFailure } from './models/mission/missionFailure.js';
import { missionScheduler } from './models/mission/missionScheduler.js';
import { plannersRegistry } from './models/planners/plannersRegistry.js';

// comunications with devices
import { initFlatbufferServer } from './models/flatbuffer/index.js';
import { initMqttServer } from './models/mqtt/index.js';
import { initMavlinkServer, getMavlinkServer } from './models/mavlink/index.js';
import { rosModel } from './models/ros/ros.js'; // ros model

// comunication with devices
logger.info('Init MultiUAV GUI', {
  nodeEnv: process.env.NODE_ENV,
  port: port,
  rosEnabled: RosEnable,
  fbEnabled: FbEnable,
  llmEnabled: LLM,
});

// setting APP
const app = express();
app.set('port', port);
app.use(corsMiddleware());
setupLogger(app);
app.use(json());

let webAppPath = checkFile('../client/build');
if (webAppPath === null) {
  webAppPath = checkFile('../../client/build');
  if (webAppPath === null) {
    logger.error('No se encontró la carpeta build del cliente. Asegúrese de que el cliente esté compilado.');

    // Serve error page only for root path when webapp is not found (allows API routes to work)
    app.get('/', (req, res) => {
      res.status(503).send(
        getErrorPageHTML({
          port,
          nodeVersion: process.version,
          rosEnabled: RosEnable,
          fbEnabled: FbEnable,
          llmEnabled: LLM,
        })
      );
    });
  }
}

if (webAppPath !== null) {
  app.use(express.static(webAppPath));
}

setupRoutes(app);

// React Router owns browser routes such as /chat. In production, serve the SPA
// entry point for non-API GET requests so direct navigation works.
if (webAppPath !== null) {
  app.get('*', (req, res, next) => {
    if (req.path === '/api' || req.path.startsWith('/api/')) {
      return next();
    }

    return res.sendFile(join(webAppPath, 'index.html'), (error) => {
      if (error) next(error);
    });
  });
}

app.use(errorHandler);

const server = createServer(app);
const wsManager = new WebsocketManager(server, '/api/socket');
const websocketController = initWebsocketController(wsManager);

// Router de mensajes entrantes: el transporte delega el crudo, el router enruta por `type`
const wsInboundRouter = new WebsocketInboundRouter();
wsManager.onMessage((client, raw) => wsInboundRouter.handle(client, raw));
// Las suscripciones del inspector raw y los visores de lidar son efímeros: mueren con la conexión
wsManager.onClientClose = (clientId) => {
  rawTap.removeClient(clientId);
  lidarStream.removeClient(clientId);
};

// Nube de puntos del lidar bajo demanda: ROS, dispositivos y socket entran por acá (ver lidarStream.js)
lidarStream.start({
  getDevice: (id) => devicesController.getDevice(id),
  supports: (device) =>
    RosEnable &&
    (device.protocol ?? 'ros') === 'ros' &&
    Boolean(categoryModel.getCategory(device.category)?.subscribers?.[LIDAR_SLOT]?.on_demand) &&
    deviceModelsModel.allowsSlot(device, LIDAR_SLOT),
  open: (device, opts) => rosModel.subscribeOnDemand(device, LIDAR_SLOT, opts),
  close: (device) => rosModel.unsubscribeOnDemand(device, LIDAR_SLOT),
  isConnected: (clientId) => websocketController.isClientConnected(clientId),
  send: (clientId, buffer) => websocketController.sendBinaryToClient(clientId, buffer),
  emitStatus: (status) => eventBus.emitSafe(EVENTS.LIDAR_STATUS, status),
  publishRaw: (message) => rawTap.publish(message),
});

// Initialize EventBus subscribers
const wsSubscriber = new WebSocketSubscriber(websocketController);
const cameraSubscriber = new CameraStreamSubscriber(websocketController);
logger.info('EventBus system initialized', {
  subscribers: ['WebSocketSubscriber', 'CameraStreamSubscriber'],
});

// Muestreo del histórico de posiciones (SQLite es el default, arranca siempre).
// Primero precarga la caché en RAM con la última posición de cada device desde el
// histórico (para que el mapa no aparezca vacío), luego arranca el muestreo.
positionHistorySampler
  .preloadCache()
  .then(() => positionHistorySampler.start())
  .catch((err) => {
    logger.error(`Position history preload/start failed: ${err.message}`);
    positionHistorySampler.start();
  });

// Agrupa POSITION_UPDATED de varios devices en un solo broadcast por tick (ver
// positionBroadcastBatcher.js) — arranca siempre, no depende de la DB.
positionBroadcastBatcher.start();

// Device metadata + MAVLink presence for per-model `battery_low` and dual-protocol sysid collision warnings.
positionsModel.configure({
  getDeviceInfo: (id) => devicesController.getDevice(id),
  getMavlinkServer,
  getMavlinkDevicesBySysId: (sysid) => DevicesModel.getBySystemId(sysid),
});

// Avisa cuando a un device le falta un slot de telemetría de su categoría (ver telemetryWatchdog.js).
telemetryWatchdog.start({ getDevices: () => DevicesModel.getAll(), addEvent: (e) => eventsController.addEvent(e) });

// Calidad del enlace de radio de cada drone contra el AP Ubiquiti de la GCS, por SNMP (ver radioLinkMonitor.js).
// No hace nada mientras RADIO_AP_HOST esté vacío.
radioLinkMonitor.start({ getDevices: () => DevicesModel.getAll(), addEvent: (e) => eventsController.addEvent(e) });

// Ping a la computadora de a bordo de los devices con `companionIp` (ver hostPingMonitor.js).
hostPingMonitor.start({ getDevices: () => DevicesModel.getAll(), addEvent: (e) => eventsController.addEvent(e) });

// Alerts when a device enters or leaves a geofence (geofenceMonitor.js).
geofenceMonitor
  .start({
    getGeofences: () => geofenceModel.getAll(),
    getPosition: (id) => positionsController.getByDeviceId(id),
    getDevice: (id) => devicesController.getDevice(id),
    addEvent: (e) => eventsController.addEvent(e),
  })
  .catch((err) => logger.error(`geofenceMonitor start failed: ${err.message}`));

// Vence las aprobaciones de herramientas de vuelo que nadie contestó y desbloquea
// el turno que quedó esperándolas (ver approvalSweeper.js).
approvalSweeper.start();

// Da por perdidos los subagentes que nunca hicieron su llamada final y avisa al chat padre (ver subAgentSweeper.js).
subAgentSweeper.start();

// A turn of an eve chat that was running when this process died is still running in eve: pick its
// reader back up from the stored cursor (see EveRelay). A turn parked on an approval needs nothing.
if (EveEnable) {
  EveOrchestrator.resumeOpenTurns().catch((err) => logger.error(`Could not resume eve turns: ${err.message}`));
}

// The monitor agent: one eve chat per running mission (see models/chat/missionMonitor.js).
let missionMonitor = null;
if (MonitorEnable) {
  if (EveEnable && EveAgents[MONITOR_AGENT]) {
    missionMonitor = new MissionMonitor();
    missionMonitor.start().catch((err) => logger.error(`missionMonitor start failed: ${err.message}`));
  } else {
    logger.warn(`MONITOR_ENABLE needs EVE_ENABLE=true and '${MONITOR_AGENT}' in EVE_AGENTS: the monitor is off`);
  }
}

// Mission waypoint tracking: subscribes to TASK_UPDATED/POSITION_RECEIVED and
// rehydrates its in-memory tracking registry from routes already in flight (so a
// server restart mid-mission doesn't strand them untracked).
missionWpTracking.init().catch((err) => {
  logger.error(`missionWpTracking init failed: ${err.message}`);
});

// Task-graph dispatcher: dispatches a task once its dependencies completed and its
// device is free; skips the dependents of a task that failed.
taskDispatcher.init();

// A vehicle that ends its mission on its own before the last waypoint (DJI WaypointV2 stop) closes its task.
missionSMModel.init();

// A vehicle that landed and disarmed after its last waypoint has finished its task, whether it says so or not.
missionLanding.init();
// The plans Aerostack2 flies: read off its telemetry, they close, fail or advance the task of the device.
aerostack2Link.start({
  failMission: ({ deviceId, message }) => missionSMModel.holdDeviceTask({ deviceId, message }),
  finishMission: ({ deviceId, name }) =>
    missionModel
      .deviceFinishMission({ name, id: deviceId })
      .catch((err) => logger.error(`Could not close the mission of ${name}: ${err.message}`)),
  stoppedMission: ({ deviceId, message }) =>
    eventBus.emitSafe(EVENTS.DEVICE_MISSION_STOPPED, { deviceId, message, reason: MISSION_STOP_REASON.USER }),
  progress: ({ deviceId, wpReached }) =>
    positionsController
      .updatePosition({ deviceId, wp_reached: wpReached })
      .catch((err) => logger.error(`Could not store the waypoint of device ${deviceId}: ${err.message}`)),
  addEvent: (event) => eventsController.addEvent(event),
});
eventBus.onSafe(EVENTS.TELEMETRY_PATCH, (patch) => aerostack2Link.onPatch(patch));
// Pause / resume / abort: confirms each order by telemetry.
missionControl.init();
// Manoeuvres for a vehicle stopped by an obstacle.
obstacleAssist.init();
obstacleAssist.onAttemptsExhausted = (block) =>
  missionFailure.onBlocked(block).catch((err) => logger.error(`on_failure of a blocked task: ${err.message}`));

// What happens by the clock: a loaded mission nobody commands expires (see missionScheduler.js).
missionScheduler.start();

// Planners of config/planning/planners.yaml: checks each one and enables the ones that answer; the others are
// retried in the background (see plannersRegistry.js). A planner that is down does not stop the server.
plannersRegistry.init().catch((err) => {
  logger.error(`plannersRegistry init failed: ${err.message}`);
});

// connect to  devices
if (RosEnable) {
  rosModel.rosConnect();
} else {
  logger.warn('ROS deshabilitado en configuración');
}
if (FbEnable) {
  initFlatbufferServer(8082);
} else {
  logger.warn('FB communication disabled');
}
if (MqttEnable) {
  initMqttServer(MqttUrl);
} else {
  logger.warn('MQTT communication disabled');
}
if (MavlinkEnable) {
  try {
    const mavlink = initMavlinkServer(MavlinkLinks);
    // Sync MAVLink 5 s heartbeat presence directly into DeviceHealthMonitor (same role as MQTT LWT).
    const syncMavlinkPresence = async (vehicle, online) => {
      try {
        const matches = (await DevicesModel.getBySystemId(vehicle.sysid)) ?? [];
        if (matches.length !== 1) return;
        await deviceHealthMonitor.setPresence(matches[0].id, online);
      } catch (err) {
        logger.error(`MAVLink presence sync sysid ${vehicle.sysid}: ${err.message}`);
      }
    };
    mavlink.on('offline', (v) => syncMavlinkPresence(v, false));
    mavlink.on('online', (v) => syncMavlinkPresence(v, true));
  } catch (err) {
    // A bad MAVLINK_LINKS must not take the whole GCS down.
    logger.error(`MAVLink disabled: ${err.message}`);
  }
} else {
  logger.warn('MAVLink communication disabled');
}

// Initialize the LLM provider if enabled.
// Check if LLM is enabled and if the API key is provided.
logger.info('LLM Configuration', {
  LLM,
  LLMProvider,
});

if (LLM) {
  const provider = LLMProvider.toLowerCase();
  const apiKey = LLMApiKeys[provider === 'claude' ? 'anthropic' : provider];

  // The endpoint moved out of the API-key slot when Ollama went onto the OpenAI-compatible
  // transport. A URL left in the old var must fail loudly: ignoring it would quietly fall
  // back to the preset's localhost default and point the fleet's planner at the wrong host.
  if (/^https?:\/\//i.test(apiKey)) {
    const baseVar = `LLM_${provider.toUpperCase()}_BASE_URL`;
    const error = new Error(
      `LLM API key for provider "${provider}" looks like a URL. The endpoint is now configured ` +
        `separately: move it to ${baseVar} and leave the API key empty for local servers.`
    );
    logger.error('Error de configuración LLM', { error: error.message, type: 'configuration' });
    throw error;
  }

  if (!apiKey) {
    const envVar = `LLM_${(provider === 'claude' ? 'ANTHROPIC' : provider).toUpperCase()}_API_KEY`;
    const error = new Error(
      `LLM API Key is required for provider "${provider}". Please set ${envVar} in your environment variables.`
    );
    logger.error('Error de configuración LLM', {
      error: error.message,
      type: 'configuration',
    });
    throw error;
  }
  chatController.initializeLLMProvider(provider, apiKey, {
    model: LLMModel,
    baseURL: LLMBaseURLs[provider] || '',
    capabilities: { vision: LLMCompatibleVision },
  });
} else {
  logger.warn('LLM deshabilitado, no se inicializará ningún proveedor');
}

// Configurar manejo de errores globales
process.on('uncaughtException', (error) => {
  rosModel.GCSunServicesMission();
  logger.error('Excepción no capturada', {
    error: error.message,
    stack: error.stack,
    type: 'uncaughtException',
  });
  process.exit(1);
});

process.on('unhandledRejection', (reason, promise) => {
  logger.error('Promise rechazada no manejada', {
    reason: reason,
    reasonString: reason && reason.toString ? reason.toString() : String(reason),
    stack: reason && reason.stack ? reason.stack : undefined,
    promise: promise.toString(),
    type: 'unhandledRejection',
  });
});

// Graceful shutdown
process.on('SIGTERM', () => {
  logger.info('SIGTERM recibido, cerrando servidor gracefully');

  positionHistorySampler.stop();
  positionBroadcastBatcher.stop();
  telemetryWatchdog.stop();
  radioLinkMonitor.stop();
  hostPingMonitor.stop();
  approvalSweeper.stop();
  subAgentSweeper.stop();
  missionScheduler.stop();
  eveRelay.stopAll();
  wsSubscriber.cleanup();
  cameraSubscriber.cleanup();
  websocketController.destroy();
  eventBus.cleanup();

  server.close(() => {
    logger.info('Servidor cerrado correctamente');
    process.exit(0);
  });
});
process.on('SIGINT', () => {
  logger.info('SIGINT recibido, cerrando servidor gracefully');
  rosModel.GCSunServicesMission();

  positionHistorySampler.stop();
  positionBroadcastBatcher.stop();
  telemetryWatchdog.stop();
  radioLinkMonitor.stop();
  hostPingMonitor.stop();
  approvalSweeper.stop();
  subAgentSweeper.stop();
  missionScheduler.stop();
  eveRelay.stopAll();
  wsSubscriber.cleanup();
  cameraSubscriber.cleanup();
  websocketController.destroy();
  eventBus.cleanup();

  server.close(() => {
    logger.info('Servidor cerrado correctamente');
  });

  process.exit(0);
});
process.on('exit', (code) => {
  logger.info('Proceso finalizado  código', code);
});

// Start the server.
server.listen(app.get('port'), () => {
  logger.info('MultiUAV server ready', {
    port: app.get('port'),
    environment: process.env.NODE_ENV || 'development',
    timestamp: new Date().toISOString(),
    pid: process.pid,
    nodeVersion: process.version,
  });

  logHelpers.system.info('WS ready', {
    websocketEndpoint: '/api/socket',
    devicePort: FbEnable ? 8082 : null,
    rosEnabled: RosEnable,
    llmEnabled: LLM,
  });
});
