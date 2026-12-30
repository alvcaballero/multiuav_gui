import { devicesController } from '../../controllers/devices.js';
import { missionController } from '../../controllers/mission.js';
import { positionsController } from '../../controllers/positions.js';
import { categoryModel, subscribesCamera } from '../category.js';
import { deviceModelsModel } from '../deviceModels/deviceModels.js';
import { buildDeviceName, buildTelemetryName } from './rosNames.js';
import { ServiceKey } from '../../config/deviceMsgCatalog.js';
import { decodeMsg } from '../msgDecode.js';
import { rawTap } from '../inspect/rawTap.js';
import { telemetryWatchdog } from '../inspect/telemetryWatchdog.js';
import { lidarStream } from '../lidar/lidarStream.js';
import { logger, rosLogger, logHelpers } from '../../common/logger.js';
import {
  getRos,
  setRosState,
  serverStatus,
  rosConnect,
  disconectRos as _disconectRos,
  initAutoConnect,
  getRosVersionInfo as _getRosVersionInfo,
  setRosVersionInfo,
} from './rosConnection.js';
import {
  subscribeTopics as _subscribeTopics,
  unsubscribeKey as _unsubscribeKey,
  unsubscribeAll as _unsubscribeAll,
  subscribeOnce as _subscribeOnce,
} from './rosSubscriptions.js';
import {
  PubRosMsgOnce as _PubRosMsgOnce,
  startPeriodic as _startPeriodic,
  stopPeriodic as _stopPeriodic,
  stopAllPeriodic as _stopAllPeriodic,
} from './rosPublishers.js';
import {
  watchTopics as _watchTopics,
  unwatch as _unwatch,
  unwatchAll as _unwatchAll,
} from './rosDiscovery.js';
import { ROS_LAZY_SUBSCRIBE, ROS_DISCOVERY_INTERVAL_MS } from '../../config/config.js';
import * as rosServices from './rosServices.js';
import * as rosInspect from './rosInspect.js';
import * as actionRegistry from './rosAction.js';

// Resolve a message-config block for a device category from categoryModel (the
// single source of truth — no direct devices_msg.yaml read anywhere in the ROS
// layer). Every device-layer method below resolves its config through this one
// helper, so subscribers/publishers/services/actions all share one lookup path.
//   block — 'subscribers' | 'publishers' | 'services' | 'actions'
//   type  — with it, returns that single entry (services/actions); without it,
//           the whole block (subscribers/publishers).
function resolveCategoryConfig(category, block, type) {
  const cfg = categoryModel.getCategory(category)?.[block];
  return type ? cfg?.[type] : cfg;
}

// Every ROS name of a device: rosNames.js (buildDeviceName for all four blocks; buildTelemetryName for
// the subscribers, which also knows the slow relay).

// Registry key of an on-demand subscription: a device id would collide with the device's own.
const onDemandKey = (deviceId, slot) => `${slot}:${deviceId}`;

export class rosModel {
  static setrosState({ state, msg }) {
    setRosState({ state, msg });
  }

  static serverStatus() {
    return serverStatus();
  }

  static async connectAllUAV() {
    const devices = await devicesController.getAllDevices();
    for (let device of Object.values(devices)) {
      if (device.protocol == 'ros') {
        await rosModel.subscribeDevice({
          id: device.id,
          name: device.name,
          category: device.category,
          camera: device.camera,
          deviceModel: device.deviceModel,
          attributes: device.attributes,
        });
      }
    }
  }

  static disconectRos() {
    _disconectRos(null);
  }

  // Registers the connect/disconnect handlers, arms the auto-reconnect timer and
  // attempts the first connection. Called from startup only when ROS is enabled,
  // so importing this module never opens a socket or leaves a timer running.
  static async rosConnect() {
    initAutoConnect(
      async () => {
        await rosModel._resolveRosVersion();
        await rosModel.connectAllUAV();
        lidarStream.reopenAll();
        rosModel.GCSServicesMission();
      },
      () => {
        rosModel.unsubscribeDevice(-1);
        rosModel.GCSunServicesMission();
      }
    );
    rosConnect(null);
  }

  // Resolve a device's subscriber topics from the category config (categoryModel
  // is the single source of truth — no direct YAML read here), wire the business
  // effect (position vs camera) into each topic's onMessage, and hand the
  // fully-built topic list to the transport primitive. All category/camera
  // knowledge lives here — rosSubscriptions stays business-agnostic.
  // `deviceModel` + `attributes` decide its capabilities: a slot of a capability the device does not
  // have (rtk on a unit without the module, humidity on an x500) is not subscribed.
  static async subscribeDevice({ id, name, category, camera = [], deviceModel, attributes }) {
    logHelpers.ros.subscribe(id, name, { category });
    const device = { category, deviceModel, attributes };

    const subscribers = resolveCategoryConfig(category, 'subscribers');
    if (!subscribers) {
      logger.warn(`No subscribers config found for category ${category}`);
      return { state: 'error', msg: `No subscribers config for ${category}` };
    }

    // Only subscribe the camera topic when the device has a Websocket camera AND
    // the category config defines its message type — otherwise skip it.
    const hasWebsocketCamera = (camera ?? []).some((cam) => cam.type == 'Websocket');
    const shouldSubscribeCamera = subscribesCamera(subscribers, camera);
    if (hasWebsocketCamera && !shouldSubscribeCamera) {
      logger.warn(`No message type found for camera subscription for ${name}`);
    }

    // Position vs camera differ only in which controller effect they trigger.
    // The closure captures deviceId + the topic's own config entry (`params`: scale,
    // unit, ...) so the transport never sees them and the decoder never sees the category.
    const makeOnMessage = (effect, params) => (args) => {
      rawTap.publish({ deviceId: id, slot: args.slot, transport: 'ros', raw: args.msg });
      telemetryWatchdog.record(id, args.slot);
      const decoded = decodeMsg({
        msg: args.msg,
        deviceId: id,
        type: args.slot,
        msgType: args.messageType,
        params,
      });
      if (decoded) effect(decoded);
    };
    const toPosition = (d) => positionsController.updatePosition(d);
    const toCamera = (d) => positionsController.updateCamera(d);

    const topics = Object.entries(subscribers)
      .filter(([slot, cfg]) => {
        if (cfg.on_demand) return false; // a viewer opens it (subscribeOnDemand)
        if (slot == 'camera' && !shouldSubscribeCamera) {
          logger.debug(`Skipping camera subscription for ${name} as no websocket camera is present`);
          return false;
        }
        if (!deviceModelsModel.allowsSlot(device, slot)) {
          logger.debug(`Skipping ${slot} for ${name}: its device model lacks the capability`);
          return false;
        }
        return true;
      })
      .map(([slot, cfg]) => ({
        slot,
        name: buildTelemetryName(name, cfg, attributes),
        messageType: cfg['messageType'],
        throttleMs: cfg.rate_hz ? 1000 / cfg.rate_hz : undefined,
        onMessage: makeOnMessage(slot == 'camera' ? toCamera : toPosition, cfg),
      }));

    const activate = () => {
      const result = _subscribeTopics({ key: id, topics }, getRos(), serverStatus());
      rosModel.startHeartbeat({ id, name, category });
      return result;
    };

    if (!rosModel._lazySubscribe() || topics.length === 0) return activate();
    if (serverStatus().state != 'connect') return { state: 'error', msg: 'ROS no conectado' };

    // Neither the subscribers nor the heartbeat (a publisher is a topic of the graph too) exist until
    // one of the device's topics shows up in the graph; after that it is active for good.
    _unwatch(id);
    _watchTopics(
      { key: id, topics: topics.map((t) => t.name) },
      (topic) => {
        logger.info(`ROS device ${name} appeared (${topic}): subscribing`);
        activate();
      },
      getRos,
      ROS_DISCOVERY_INTERVAL_MS
    );
    return { state: 'pending', msg: `${name} waits for its topics` };
  }

  // TODO ROS1: the lazy mode only needs /rosapi/topics, which ROS1 has too, but it was never run
  // against a ROS1 master; until then ROS1 subscribes as before.
  static _lazySubscribe() {
    if (!ROS_LAZY_SUBSCRIBE) return false;
    if (_getRosVersionInfo().version < 2) {
      logger.debug('Lazy ROS subscription skipped: ROS1 (not verified yet)');
      return false;
    }
    return true;
  }

  // GCS heartbeat for categories that declare a `heartbeat:` block in devices_msg: the
  // block names the topic, its rate and the constant fields of the message. The timestamp
  // is the only field that changes, so it is stamped on every tick. It follows the
  // device's subscription lifecycle (same key), so it also stops on disconnect.
  static startHeartbeat({ id, name, category }) {
    const heartbeat = resolveCategoryConfig(category, 'heartbeat');
    if (!heartbeat) return null;
    return _startPeriodic(
      {
        key: id,
        name: buildDeviceName(name, heartbeat),
        messageType: heartbeat['messageType'],
        rateHz: heartbeat['rate_hz'],
        buildMessage: () => ({ ...heartbeat['message'], timestamp: Date.now() * 1000 }),
      },
      getRos(),
      serverStatus()
    );
  }

  static async unsubscribeDevice(id) {
    // id < 0 (e.g. -1 on disconnect) means "unsubscribe everything". The lidar viewers stay: they
    // are opened again on reconnect (rosConnect).
    if (id < 0) {
      _unwatchAll();
      _stopAllPeriodic();
      return _unsubscribeAll();
    }
    _unwatch(id);
    _stopPeriodic(id);
    lidarStream.deviceGone(id);
    return _unsubscribeKey(id);
  }

  // A slot the category marks `on_demand` (a point cloud: far too heavy to keep open for every
  // device), opened for a viewer instead of with the device. Same name, message type and capability
  // rules as subscribeDevice; the caller (models/lidar) owns who is watching and when to close.
  //   device — { id, name, category, deviceModel, attributes }
  static subscribeOnDemand(device, slot, { throttleMs, onMessage }) {
    const cfg = resolveCategoryConfig(device.category, 'subscribers')?.[slot];
    if (!cfg?.on_demand) return { state: 'error', msg: `${slot} is not an on-demand slot of ${device.category}` };
    return _subscribeTopics(
      {
        key: onDemandKey(device.id, slot),
        topics: [
          {
            slot,
            name: buildTelemetryName(device.name, cfg, device.attributes),
            messageType: cfg['messageType'],
            onMessage: ({ msg }) => onMessage(msg),
            throttleMs,
          },
        ],
      },
      getRos(),
      serverStatus()
    );
  }

  static unsubscribeOnDemand(device, slot) {
    return _unsubscribeKey(onDemandKey(device.id, slot));
  }

  // Ad-hoc subscription to an arbitrary topic, independent of any device.
  // Keyed by the topic name so it can be unsubscribed via unsubscribeTopic.
  static async subscribeTopic({ topic, messageType, onMessage }) {
    return _subscribeTopics(
      { key: topic, topics: [{ slot: 'main', name: topic, messageType, onMessage }] },
      getRos(),
      serverStatus()
    );
  }

  static async unsubscribeTopic(topic) {
    return _unsubscribeKey(topic);
  }

  static async callRosService({ service, messageType, message }) {
    return rosServices.callRosService({ service, messageType, message }, getRos());
  }

  static async callServiceDevice({ deviceId, type, request }) {
    const { name, category } = await devicesController.getDevice(deviceId);
    const serviceDef = resolveCategoryConfig(category, 'services', type);
    const service = serviceDef ? buildDeviceName(name, serviceDef) : undefined;
    return rosServices.callService({ name, type, service, serviceType: serviceDef?.messageType, request }, getRos());
  }

  // Device-layer publish: resolve the publisher from the category config here
  // (mirror of subscribeDevice / callService), then delegate the fully-resolved
  // topic + messageType to the pure PubRosMsgOnce primitive. rosPublishers owns no
  // devices_msg/category knowledge.
  static async publishTopicDevice({ deviceId, type, message }) {
    const { name, category } = await devicesController.getDevice(deviceId);

    const publisherDef = resolveCategoryConfig(category, 'publishers', type);
    if (!publisherDef) {
      return { state: 'warning', msg: `${type} to ${name} dont have this publisher` };
    }

    const messageType = publisherDef['messageType'];
    const topic = buildDeviceName(name, publisherDef);
    try {
      await _PubRosMsgOnce({ topic, messageType, message }, getRos());
      return { state: 'success', msg: `${type} to ${name} ok` };
    } catch (error) {
      const errMsg = error instanceof Error ? error.message : String(error);
      logger.error(`Error publishing topic: ${errMsg}`);
      return { state: 'error', msg: 'Failed to publish topic: ' + errMsg };
    }
  }

  static getTopics() {
    return rosInspect.getTopics(getRos());
  }

  static getServices() {
    return rosInspect.getServices(getRos());
  }

  static async getServicesType(service) {
    return rosInspect.getServicesType(service, getRos());
  }

  static async getServiceRequestDetails(type) {
    return rosInspect.getServiceRequestDetails(type, getRos());
  }

  static async getServiceResponseDetails(type) {
    return rosInspect.getServiceResponseDetails(type, getRos());
  }

  static getTopicType(topic) {
    return rosInspect.getTopicType(topic, getRos());
  }

  static getMessageDetails(message) {
    return rosInspect.getMessageDetails(message, getRos());
  }

  static async getRosVersion() {
    return rosInspect.getRosVersion(getRos());
  }

  static getRosVersionInfo() {
    return _getRosVersionInfo();
  }

  static async _resolveRosVersion() {
    try {
      const { version, distro } = await rosInspect.getRosVersion(getRos());
      setRosVersionInfo({ version: version ?? 1, distro: distro ?? null });
      logger.info(`ROS version resolved: ROS${version ?? 1}${distro ? ` (${distro})` : ''}`);
    } catch (error) {
      logger.warn(`Could not resolve ROS version, defaulting to ROS1: ${error.message}`);
      setRosVersionInfo({ version: 1, distro: null });
    }
  }

  static async getPublishers(topic) {
    return rosInspect.getPublishers(topic, getRos());
  }

  static async PubRosMsgOnce(params) {
    return _PubRosMsgOnce(params, getRos());
  }

  static async subscribeOnce({ topic, messageType, timeout = 2000 }) {
    return _subscribeOnce({ topic, messageType, timeout }, getRos());
  }

  static GCSServicesMission() {
    // Business callbacks live here in the facade — rosServices only owns the
    // ROSLIB advertise/registry lifecycle and never touches missionController.
    const gcs_services = [
      {
        name: 'ServiceFinishMission',
        serviceName: '/GCS/FinishMission',
        serviceType: 'aerialcore_common/finishMission',
        callback: function (request, response) {
          logger.debug(`Service finish mission callback: ${JSON.stringify(request)}`);
          if (request.hasOwnProperty('uav_id')) {
            missionController
              .deviceFinishMission({ name: request.uav_id })
              .catch((err) => logger.error(`deviceFinishMission failed: ${err.message}`));
          }
          Object.assign(response, { success: true, msg: 'Set successfully' });
          return true;
        },
      },
      {
        name: 'ServiceDownload',
        serviceName: '/GCS/FinishDownload',
        serviceType: 'aerialcore_common/finishGetFiles',
        callback: function (request, response) {
          logger.debug(`Service finish download files callback: ${JSON.stringify(request)}`);
          if (request.hasOwnProperty('uav_id')) {
            missionController
              .deviceFinishSyncFiles({ name: request.uav_id })
              .catch((err) => logger.error(`deviceFinishSyncFiles failed: ${err.message}`));
          }
          Object.assign(response, { success: true, msg: 'Set successfully' });
          return true;
        },
      },
      {
        name: 'GCSCommand',
        serviceName: '/GCS/GCSCommand',
        serviceType: 'muav_gcs_interfaces/srv/GCSCommand',
        callback: function (request, response) {
          logger.debug(`Service get mission callback: ${JSON.stringify(request)}`);
          if (request.hasOwnProperty('request') && request.request.hasOwnProperty('sender_ns')) {
            const command = Number(request.request.command);
            logger.debug(`GCSCommand received command "${command}" from ${request.request.sender_ns}`);
            if (command === 16) {
              missionController
                .deviceFinishMission({ name: request.request.sender_ns })
                .catch((err) => logger.error(`deviceFinishMission failed: ${err.message}`));
            } else if (command === 17) {
              missionController
                .deviceFinishSyncFiles({ name: request.request.sender_ns })
                .catch((err) => logger.error(`deviceFinishSyncFiles failed: ${err.message}`));
            } else {
              logger.debug(
                `GCSCommand unhandled command "${request.request.command}" from ${request.request.sender_ns}`
              );
            }
          }
          Object.assign(response, {
            reply: {
              timestamp: Date.now() * 1000, // o el que corresponda, microsegundos
              command: request.request.command,
              result: 0,
              result_param1: 0,
              result_param2: 0,
            },
          });
          return true;
        },
      },
    ];
    rosServices.GCSServicesMission(gcs_services, getRos());
  }

  static serviceServer({ serviceName, serviceType, callback }) {
    return rosServices.serviceServer({ serviceName, serviceType, callback }, getRos());
  }

  static GCSunServicesMission() {
    rosServices.GCSunServicesMission();
  }

  static async getActionServer() {
    return rosInspect.getActionServer(getRos());
  }

  static async getActionGoalmsg(actionServer) {
    return rosInspect.getActionGoalmsg(actionServer, getRos());
  }

  // Device-layer actions: resolve the action config from categoryModel by deviceId,
  // build the ROS action-server name here (single source of name-building), and
  // hand the fully-resolved name + type to the primitive.
  static async sendActionGoalDevice({ deviceId, type, ...rest }) {
    const { name, category } = await devicesController.getDevice(deviceId);
    const actionDef = resolveCategoryConfig(category, 'actions', type);
    if (!actionDef) throw new Error(`Action '${type}' not configured for device ${name}`);
    const actionServerName = buildDeviceName(name, actionDef);

    // CameraFileDownload finishing is a business event (mission state machine),
    // not a ROS concern — inject it here like GCSServicesMission does for services,
    // so actionRegistry/msgEncode stay unaware of missionController.
    const onComplete =
      type === ServiceKey.CAMERA_FILE_DOWNLOAD
        ? (result) => {
            rosLogger.debug(`sendActionGoal onComplete: ${JSON.stringify(result)}`);
            if (result.state !== 'success') {
              missionController
                .deviceSyncFilesFailed({ name, message: result.msg })
                .catch((err) => logger.error(`deviceSyncFilesFailed failed: ${err.message}`));
              return;
            }
            missionController
              .deviceFinishSyncFiles({ name })
              .catch((err) => logger.error(`deviceFinishSyncFiles failed: ${err.message}`));
          }
        : rest.onComplete;

    return actionRegistry.sendActionGoal(
      { actionServerName, actionType: actionDef.messageType, type, ...rest, onComplete },
      getRos()
    );
  }

  // The actionType a device declares for `type` (for callers that encode the goal themselves,
  // e.g. the HTTP device-layer route). Config resolution stays in the facade.
  static async actionTypeOf({ deviceId, type }) {
    const { category } = await devicesController.getDevice(deviceId);
    return resolveCategoryConfig(category, 'actions', type)?.messageType;
  }

  static async getActionStatusDevice({ deviceId, type }) {
    const { name, category } = await devicesController.getDevice(deviceId);
    // no type → every action of the device (prefix mode, no config lookup)
    if (!type) return actionRegistry.getActionStatus({ name });
    const actionDef = resolveCategoryConfig(category, 'actions', type);
    if (!actionDef) throw new Error(`Action '${type}' not configured for device ${name}`);
    return actionRegistry.getActionStatus({ actionServerName: buildDeviceName(name, actionDef) });
  }

  // Status for every action registered to a device, by name (no config lookup).
  static getActionStatusByName(name) {
    return actionRegistry.getActionStatus({ name });
  }

  static async cancelActionDevice({ deviceId, type }) {
    const { name, category } = await devicesController.getDevice(deviceId);
    const actionDef = resolveCategoryConfig(category, 'actions', type);
    if (!actionDef) throw new Error(`Action '${type}' not configured for device ${name}`);
    return actionRegistry.cancelAction({ actionServerName: buildDeviceName(name, actionDef) });
  }

  // Primitive-layer actions: caller supplies the fully-resolved ROS action name
  // and type (e.g. the MCP server, which already builds them).
  static async sendRosActionGoal(args) {
    return actionRegistry.sendRosActionGoal(args, getRos());
  }

  static getRosActionStatus(params) {
    return actionRegistry.getRosActionStatus(params);
  }

  static cancelRosAction(params) {
    return actionRegistry.cancelRosAction(params);
  }

  static async getActionServers() {
    return rosInspect.getActionServers(getRos());
  }

  static Getservicehost(nameService) {
    return rosInspect.Getservicehost(nameService, getRos());
  }

  static async getListMaster() {
    return rosInspect.getListMaster(getRos());
  }
}
