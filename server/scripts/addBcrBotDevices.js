// One-off: registers the two RMF robots as devices (category agv, model bcr_bot). The name is the
// ROS namespace (/bcr_bot_1/odom, /bcr_bot_1/navigate_to_pose) AND the `robot` of the agv_* RMF
// tools, so it must match the simulation and Indra's destinations catalog. Idempotent: an existing
// device with the same name is left untouched.
//
// Usage: node server/scripts/addBcrBotDevices.js   (then restart the server: it subscribes at boot)
// On a running server, the same thing is `POST /api/devices {"name":"bcr_bot_1","category":"agv"}`
// (the model falls back to the interface's default, bcr_bot) or Settings → Devices.

import sequelize from '../common/sequelize.js';
import { logger } from '../common/logger.js';
import { validateDevice } from '../schemas/zod/devices.js';

const NAMES = ['bcr_bot_1', 'bcr_bot_2'];

async function main() {
  for (const name of NAMES) {
    const parsed = validateDevice({ name, category: 'agv', deviceModel: 'bcr_bot', protocol: 'ros' });
    if (!parsed.success) throw new Error(`${name}: ${parsed.error.message}`);
    const { category, deviceModel, protocol, status, attributes, camera, files } = parsed.data;

    const [device, created] = await sequelize.models.Device.findOrCreate({
      where: { name },
      defaults: { category, deviceModel, protocol, status, attributes: attributes ?? {}, camera, files },
    });
    logger.info(`${created ? 'Created' : 'Already exists'}: ${device.name} (id ${device.id}, ${device.category}/${device.deviceModel})`);
  }
  process.exit(0);
}

main().catch((error) => {
  logger.error(`addBcrBotDevices failed: ${error.message}`, { stack: error.stack });
  process.exit(1);
});
