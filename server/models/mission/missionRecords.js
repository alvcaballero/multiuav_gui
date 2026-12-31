// What the monitor recommends and what was ordered, both as Events of the mission, so one can be compared with the
// other (GET /events?missionId=&type=agent_assessment | mission_order).
import { z } from 'zod';
import { eventsModel } from '../events.js';
import { missionModel, MissionNotFoundError } from './mission.js';
import { logger } from '../../common/logger.js';
import { REQUESTED_BY } from '../../config/status.js';

export const ASSESSMENT_EVENT = 'agent_assessment';
export const ORDER_EVENT = 'mission_order';

const id = z.number().int().positive();

export const assessmentSchema = z.object({
  severity: z.enum(['info', 'warning', 'critical']),
  recommendedAction: z.enum([
    'none',
    'ask_operator',
    'pause_task',
    'pause_mission',
    'resume_task',
    'resume_mission',
    'abort_task',
    'abort_mission',
  ]),
  taskId: id.optional(),
  deviceId: id.optional(),
  reason: z.string().min(1).max(500),
});

export class missionRecords {
  /**
   * @throws {MissionNotFoundError}
   * @returns {Promise<{recorded: true, missionId: number}>}
   */
  static async addAssessment(missionId, assessment) {
    if (!(await missionModel.getMissionValue(missionId))) throw new MissionNotFoundError(missionId);
    const { severity, recommendedAction, taskId, deviceId, reason } = assessment;
    await eventsModel.addEvent({
      type: ASSESSMENT_EVENT,
      eventTime: new Date(),
      missionId,
      deviceId,
      attributes: {
        action: 'AgentAssessment',
        severity,
        recommendedAction,
        taskId,
        message: `Monitor (${severity}): ${recommendedAction}. ${reason}`,
        reason,
      },
    });
    return { recorded: true, missionId };
  }

  /**
   * A pause, resume or abort that was asked, whatever came of it. Never fails the order.
   * @param {{order: string, scope: 'task'|'mission', id: number, requestedBy?: string, answer?: object, error?: Error}} data
   */
  static async addOrder({ order, scope, id: target, requestedBy, answer, error }) {
    try {
      const missionId =
        answer?.missionId ?? (scope === 'mission' ? target : (await missionModel.getTask(target))?.missionId);
      if (!missionId || !(await missionModel.getMissionValue(missionId))) return;
      const results = answer?.results ?? (answer ? [answer] : []);
      const outcome = error ? `refused: ${error.message}` : results.map((r) => r.result).join(', ');
      await eventsModel.addEvent({
        type: ORDER_EVENT,
        eventTime: new Date(),
        missionId,
        deviceId: scope === 'task' ? answer?.deviceId : undefined,
        attributes: {
          action: 'MissionOrder',
          order: `${order}_${scope}`,
          taskId: scope === 'task' ? target : undefined,
          requestedBy: requestedBy === REQUESTED_BY.AGENT ? REQUESTED_BY.AGENT : REQUESTED_BY.OPERATOR,
          outcome,
          message: `${order} ${scope}: ${outcome || 'nothing was in flight'}`,
        },
      });
    } catch (err) {
      logger.warn(`could not record the ${order} of ${scope} ${target}: ${err.message}`);
    }
  }
}
