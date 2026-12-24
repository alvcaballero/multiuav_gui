import { AGENDA_TICK_MS } from '../../config/config.js';
import { eventsController } from '../../controllers/events.js';
import { missionLogger as logger } from '../../common/logger.js';
import { missionModel } from './mission.js';

// What happens by the clock: a loaded mission nobody commands is cancelled, so it does not hold its devices forever
// (nor get commanded hours later, over a fleet that is somewhere else).

const WARNING_BEFORE_MS = 5 * 60 * 1000;

// missionId -> the deadline (ms) already warned about: an extended mission is warned again before the new one.
const _warned = new Map();
let _timer = null;
let _ticking = false;

const tell = (missionId, message) =>
  eventsController.addEvent({ type: 'warning', deviceId: null, missionId, attributes: { action: 'Mission', message } });

export class missionAgenda {
  /** Call once at server startup (server.js). */
  static start() {
    if (_timer) return;
    _timer = setInterval(() => {
      this.tick().catch((err) => logger.error(`missionAgenda: ${err.message}`, err.stack));
    }, AGENDA_TICK_MS).unref();
  }

  static stop() {
    clearInterval(_timer);
    _timer = null;
  }

  /** @param {Date} [now] */
  static async tick(now = new Date()) {
    if (_ticking) return; // a load in progress holds an expiry back: do not pile up
    _ticking = true;
    try {
      for (const { id, name, expiresAt } of await missionModel.getExpiringMissions()) {
        const left = expiresAt.getTime() - now.getTime();
        if (left <= 0) {
          if (await missionModel.expireMission(id, now)) {
            _warned.delete(id);
            await tell(id, `La misión ${name} (${id}) se canceló: nadie la comandó a tiempo`);
          }
        } else if (left <= WARNING_BEFORE_MS && _warned.get(id) !== expiresAt.getTime()) {
          _warned.set(id, expiresAt.getTime());
          const minutes = Math.ceil(left / 60000);
          await tell(id, `La misión ${name} (${id}) se cancelará en ${minutes} min si no se comanda`);
        }
      }
    } finally {
      _ticking = false;
    }
  }
}
