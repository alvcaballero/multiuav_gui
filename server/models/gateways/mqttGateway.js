import { getMqttServer } from '../mqtt/index.js';
import { logger } from '../../common/logger.js';

export function createMqttGateway({ getServer = getMqttServer } = {}) {
  return {
    protocol: 'mqtt',

    async sendCommand({ device, endpoint, message }) {
      logger.debug(`sending via mqtt device deviceId=${device.id}`);
      const server = getServer();
      if (!server) return { state: 'error', msg: 'MQTT disabled in server configuration' };
      // `block` tells a service call (answered) from a publish (fire-and-forget): they use different topics
      return server.sendCommand({ uav_id: device.id, type: endpoint.key, attributes: message, block: endpoint.block });
    },
  };
}
