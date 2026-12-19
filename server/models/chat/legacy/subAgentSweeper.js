import { SubAgentManager } from './subAgentManager.js';
import { chatLogger } from '../../../common/logger.js';
import { SUBAGENT_TTL_MS, SUBAGENT_SWEEP_INTERVAL_MS } from '../../../config/config.js';

/**
 * Gives up the subagents that never made their final call (see SubAgentManager.sweepExpired).
 *
 * The subagent registry lives in memory and nothing used to expire it: one that hung stayed `running` for good and
 * its parent chat waited for a result that was never coming. Same shape as approvalSweeper.
 */
class SubAgentSweeper {
  constructor() {
    this.timer = null;
    this.running = false;
  }

  async sweep() {
    // A tick that lands on a slow sweep is skipped: it would tell the same parent twice.
    if (this.running) return;
    this.running = true;
    try {
      await SubAgentManager.sweepExpired();
    } catch (error) {
      chatLogger.error('[subAgentSweeper] Sweep failed:', error);
    } finally {
      this.running = false;
    }
  }

  start() {
    if (this.timer || !(SUBAGENT_TTL_MS > 0)) return;
    this.timer = setInterval(() => this.sweep(), SUBAGENT_SWEEP_INTERVAL_MS);
    this.timer.unref?.();
    chatLogger.info(`[subAgentSweeper] started (ttl ${SUBAGENT_TTL_MS}ms, every ${SUBAGENT_SWEEP_INTERVAL_MS}ms)`);
  }

  stop() {
    if (!this.timer) return;
    clearInterval(this.timer);
    this.timer = null;
  }
}

export const subAgentSweeper = new SubAgentSweeper();
