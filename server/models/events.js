import { positionsController } from '../controllers/positions.js';
import sequelize, { Op } from '../common/sequelize.js';
import { eventBus, EVENTS } from '../common/eventBus.js';
import { logger } from '../common/logger.js';

/**
 * @typedef Event
 * @property {integer} id
 * @property {string} type
 * @property {integer} deviceId
 * @property {Array<number>} positionId
 * @property {object} attributes
 * @property {string} eventTime - date-time, defaults to DB NOW() when omitted
 */

function eventsWhere({ missionId, deviceId, type, from, to }) {
  const where = {};
  if (deviceId) where.deviceId = deviceId;
  if (missionId) where.missionId = missionId;
  if (type) where.type = type;
  if (from || to) {
    where.eventTime = {};
    if (from) where.eventTime[Op.gte] = new Date(from);
    if (to) where.eventTime[Op.lte] = new Date(to);
  }
  return where;
}

// (deviceId) => the mission the device flies now; set by missionWpTracking, which cannot be imported from here
let missionOfDevice = () => undefined;

export class eventsModel {
  static setMissionResolver(resolver) {
    missionOfDevice = resolver;
  }

  /** Newest first. Without `limit` every match is returned. */
  static async get({ id, limit, offset, ...filters }) {
    if (id) {
      return await sequelize.models.Event.findByPk(id);
    }

    return await sequelize.models.Event.findAll({
      where: eventsWhere(filters),
      // `id` breaks ties, so two pages never share or skip an event of the same instant.
      order: [
        ['eventTime', 'DESC'],
        ['id', 'DESC'],
      ],
      limit,
      offset,
    });
  }

  static async count(filters) {
    return await sequelize.models.Event.count({ where: eventsWhere(filters) });
  }

  static async addEvent({ type = 'no', eventTime, deviceId, missionId, positionId: _positionId, attributes = {} }) {
    logger.debug(
      `addEvent: type=${type} eventTime=${eventTime} deviceId=${deviceId} missionId=${missionId} attributes=${JSON.stringify(attributes)}`
    );
    let device_id = deviceId || null;
    // Resolved before any await: the event that ends a task must still find its mission
    const flying = deviceId ? missionOfDevice(Number(deviceId)) : undefined;
    if (deviceId) {
      const deviceExists = await sequelize.models.Device.findByPk(deviceId);
      if (!deviceExists) {
        logger.warn(`addEvent: deviceId ${deviceId} not found in DB, skipping event insert`);
        device_id = null;
      }
    }

    let eventPosition2 = [0, 0, 0];
    if (device_id) {
      let eventPosition = positionsController.getByDeviceId(device_id);
      if (eventPosition) {
        eventPosition2 = [eventPosition.latitude, eventPosition.longitude, eventPosition.altitude];
      }
    }
    let myEvent = await sequelize.models.Event.create({
      type: type,
      eventTime: eventTime,
      deviceId: device_id,
      positionId: eventPosition2,
      missionId: missionId || (device_id && flying) || null,
      attributes: attributes,
    });

    // Emitir evento al EventBus para que los subscribers lo manejen
    eventBus.emitSafe(EVENTS.EVENT_CREATED, myEvent);
  }
}
