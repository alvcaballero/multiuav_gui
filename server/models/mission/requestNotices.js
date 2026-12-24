import sequelize from '../../common/sequelize.js';
import { missionLogger as logger } from '../../common/logger.js';
import { ExtAppController } from '../../controllers/ExtApp.js';
import { REQUESTED_BY } from '../../config/status.js';
import { missionRequestModel } from './missionRequest.js';

// One at a time and in order (start, result, media), so the external system never hears of the end of a mission
// before its start.
let sending = Promise.resolve();

/**
 * What the external system (ExtApp) is told about the mission of one of ITS requests, by the id it gave it: that it
 * started, that it ended (once) and its files. Nobody waits for these: an external system that is down or slow must not
 * hold a flight. A mission nobody external asked for is told to nobody.
 */
export class requestNotices {
  /** @param {object} missionData the plan it flies */
  static start(missionId, missionData) {
    return this._send(missionId, 'start', (externalId) => ExtAppController.missionReqStart(externalId, missionData));
  }

  /** Once per mission, when it closes with something flown. 0 is the only code the contract is known to have. */
  static result(missionId) {
    return this._send(missionId, 'result', (externalId) => ExtAppController.missionReqResult(externalId, 0));
  }

  static media(missionId, media) {
    return this._send(missionId, 'media', (externalId) => ExtAppController.missionReqMedia(externalId, media));
  }

  /**
   * The id to tell the external system about this mission, or null when it is not its business. Only the mission its
   * request launched counts ('automatic'): an operator flying that plan again is not what it asked for.
   */
  static async externalIdOf(missionId) {
    const mission = await sequelize.models.Mission.findByPk(missionId);
    if (mission?.trigger !== 'automatic') return null;
    const request = await missionRequestModel.ofMission(mission);
    return request?.requestedBy === REQUESTED_BY.EXTERNAL ? request.externalId : null;
  }

  static _send(missionId, what, send) {
    sending = sending
      .then(async () => {
        const externalId = await this.externalIdOf(missionId);
        if (externalId != null) await send(externalId);
      })
      .catch((err) =>
        logger.error(`mission ${missionId}: its '${what}' did not reach the external system: ${err.message}`)
      );
    return sending;
  }
}
