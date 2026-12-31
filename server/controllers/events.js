import { eventsModel } from '../models/events.js';
import { logger } from '../common/logger.js';

const DEFAULT_LIMIT = 1000;
const MAX_LIMIT = 5000;

const positiveInt = (value) => {
  const number = Number(value);
  return Number.isInteger(number) && number > 0 ? number : undefined;
};

export class eventsController {
  // `?limit=&offset=` pages the list; X-Total-Count says how many match. A closed range (`from` and `to`)
  // is returned whole unless a limit is asked for: the mission report needs every event of its flight.
  static async getAll(req, res) {
    const { missionId, deviceId, type, from, to } = req.query;
    logger.debug(`Getting events missionId=${missionId} deviceId=${deviceId} type=${type} from=${from} to=${to}`);
    const filters = { missionId, deviceId, type, from, to };
    const asked = positiveInt(req.query.limit) ?? (from && to ? undefined : DEFAULT_LIMIT);
    const limit = asked && Math.min(asked, MAX_LIMIT);
    const offset = positiveInt(req.query.offset);

    if (limit) res.set('X-Total-Count', String(await eventsModel.count(filters)));
    res.json(await eventsModel.get({ ...filters, limit, offset }));
  }

  static async getAllEvent() {
    return await eventsModel.get({});
  }

  static async addEvent(value) {
    const { type, eventTime, deviceId, missionId, positionId, attributes } = value;
    try {
      await eventsModel.addEvent({ type, eventTime, deviceId, missionId, positionId, attributes });
    } catch (err) {
      logger.warn(`addEvent failed: ${err.message}`);
    }
  }
}
