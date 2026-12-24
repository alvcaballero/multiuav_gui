import sequelize, { Op } from '../../common/sequelize.js';
import { missionLogger as logger } from '../../common/logger.js';
import { eventsController } from '../../controllers/events.js';
import { MISSION_ALIVE_STATUS, REQUEST_STATUS, REQUESTED_BY } from '../../config/status.js';
import { missionScheduleModel } from './missionSchedule.js';

/** The stored mission requests (schemas/database/missionRequest.model.js): what was asked, and whether it got a plan. */
export class missionRequestModel {
  static async create({
    externalId = null,
    requestedBy = REQUESTED_BY.EXTERNAL,
    name = null,
    objective,
    locations = [],
    assignments = null,
    planner = null,
    devices = null,
    status = REQUEST_STATUS.PLANNING,
    errorMessage = null,
  }) {
    const request = await sequelize.models.MissionRequest.create({
      externalId,
      requestedBy,
      name,
      objective: objective == null ? null : String(objective),
      locations,
      assignments,
      planner,
      devices,
      status,
      errorMessage,
    });
    if (errorMessage) this._announceFailure(request.id, errorMessage);
    return request;
  }

  static async get(id) {
    return await sequelize.models.MissionRequest.findByPk(id);
  }

  static async getAll() {
    return await sequelize.models.MissionRequest.findAll({ order: [['id', 'DESC']] });
  }

  /** The request a mission comes from, through its plan. Null for a mission nobody requested (loaded by hand). */
  static async ofMission(mission) {
    const plan = mission?.planId != null ? await sequelize.models.MissionPlan.findByPk(mission.planId) : null;
    return plan?.requestId != null ? await this.get(plan.requestId) : null;
  }

  /**
   * The request with this external id that is still being planned or flown, if any: a re-send of it is a duplicate.
   * One that failed, or whose mission ended, does not count: sending it again is a new attempt.
   */
  static async findAlive(externalId) {
    if (externalId == null) return null;
    const requests = await sequelize.models.MissionRequest.findAll({
      where: { externalId, status: { [Op.in]: [REQUEST_STATUS.PLANNING, REQUEST_STATUS.PLANNED] } },
      order: [['id', 'DESC']],
    });
    for (const request of requests) {
      if (request.status === REQUEST_STATUS.PLANNING) return request;
      // Its plan waits for its date or for a person.
      if (await missionScheduleModel.isPending(request.id)) return request;
      const plans = await sequelize.models.MissionPlan.findAll({ where: { requestId: request.id }, attributes: ['id'] });
      const flying = await sequelize.models.Mission.findOne({
        where: { planId: plans.map((plan) => plan.id), status: { [Op.in]: MISSION_ALIVE_STATUS } },
      });
      if (flying) return request;
    }
    return null;
  }

  static async markPlanned(id) {
    await sequelize.models.MissionRequest.update({ status: REQUEST_STATUS.PLANNED }, { where: { id } });
  }

  static async fail(id, errorMessage) {
    await sequelize.models.MissionRequest.update({ status: REQUEST_STATUS.ERROR, errorMessage }, { where: { id } });
    this._announceFailure(id, errorMessage);
  }

  /** At startup: whoever was waiting for those plans died with the previous process. */
  static async failInterrupted() {
    await sequelize.models.MissionRequest.update(
      {
        status: REQUEST_STATUS.ERROR,
        errorMessage: 'Solicitud interrumpida: el servidor se reinició mientras se planificaba',
      },
      { where: { status: REQUEST_STATUS.PLANNING } }
    );
  }

  // No mission is created for it, so without this event the operator would never know.
  static _announceFailure(id, errorMessage) {
    logger.warn(`mission request ${id} got no mission: ${errorMessage}`);
    eventsController.addEvent({
      type: 'error',
      deviceId: null,
      attributes: { action: 'MissionRequest', message: `Mission request ${id}: ${errorMessage}` },
    });
  }
}
