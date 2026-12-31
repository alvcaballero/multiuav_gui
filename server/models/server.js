import {
  LocalGlyphs,
  mapLatitude,
  mapLongitude,
  mapZoom,
  LLM,
  LLMProvider,
  LLMModel,
  EveEnable,
  EveDefaultAgent,
} from '../config/config.js';
import * as ServerSetting from '../config/config.js';
import { fileURLToPath } from 'node:url';
import { checkFile, readDataFile } from '../common/utils.js';
import { resolveInside } from '../common/paths.js';
import { MessageOrchestrator } from './chat/legacy/chat.js';
import { INTER_ROUTE_DEFAULTS } from './collision/collisionDetector.js';
import { logger } from '../common/logger.js';

const buildingImages = readDataFile('../data/elements.json');
const resourcesDir = fileURLToPath(new URL('../resources', import.meta.url));
export class serverModel {
  static DateTime() {
    const dateObject = new Date();
    let stringdate = dateObject.toJSON(); //dateObject.toJSON().slice(0, -1).replace('T',' ');
    logger.debug(`UAV synchronize time: ${stringdate}`);
    return { datetime: stringdate };
  }
  static Serverconfig() {
    return {
      id: 1,
      attributes: {
        speedUnit: 'kmh',
        speedLimit: 37.796976241900644,
        timezone: 'Spain/Madrid',
        distanceUnit: 'km',
        mapLiveRoutes: 'yes',
        'web.liveRouteLength': 100,
        glyphs: LocalGlyphs,
        customElements: buildingImages.hasOwnProperty('elements') ? buildingImages.elements : [],
      },
      rosState: false,
      registration: true,
      readonly: false,
      deviceReadonly: false,
      map: 'osm',
      bingKey: '',
      mapUrl: '',
      overlayUrl: null,
      latitude: mapLatitude,
      longitude: mapLongitude,
      zoom: mapZoom,
      twelveHourFormat: false,
      forceSettings: false,
      coordinateFormat: '',
      limitCommands: false,
      disableReports: false,
      fixedEmail: false,
      poiLayer: '',
      announcement: '',
      emailEnabled: true,
      geocoderEnabled: true,
      textEnabled: false,
      storageSpace: [1646120960, 12293705728],
      newServer: false,
      openIdEnabled: false,
      openIdForce: false,
      llmEnabled: LLM,
      llmProvider: LLMProvider,
      // The model of the default profile (each profile may run on another: `model` in /api/chat/agents and /chats).
      llmModel: MessageOrchestrator.getLLMModel() ?? (LLMModel || null),
      eveEnabled: EveEnable,
      eveDefaultAgent: EveDefaultAgent,
      missionSim: {
        spatialDangerM: INTER_ROUTE_DEFAULTS.SPATIAL_THRESHOLD,
        spatialCautionM: INTER_ROUTE_DEFAULTS.CAUTION_THRESHOLD,
        fallbackSpeedMps: INTER_ROUTE_DEFAULTS.FALLBACK_SPEED,
        inspectionDwellS: INTER_ROUTE_DEFAULTS.INSPECTION_DWELL,
        timeWindowS: INTER_ROUTE_DEFAULTS.TIME_WINDOW,
      },
    };
  }
  // The four device protocols, ALWAYS, each with whether this server runs it: every one needs its
  // own software on the robot and its own gateway here. The device form shows the disabled ones
  // greyed out, so an operator sees they exist but cannot create a device nothing would listen to.
  static Protocol() {
    return [
      { name: 'ros', enabled: ServerSetting.RosEnable },
      { name: 'mqtt', enabled: ServerSetting.MqttEnable },
      { name: 'robofleet', enabled: ServerSetting.FbEnable },
      { name: 'mavlink', enabled: ServerSetting.MavlinkEnable },
    ];
  }

  static checkFileRoute(path) {
    const file = resolveInside(resourcesDir, path.replaceAll('-', '/'));
    return file === null ? null : checkFile(file);
  }
}
