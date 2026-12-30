// Single source of truth for device battery thresholds, traffic-light health status, and mission WP progress.
// Aligned with server config (`BATTERY_LOW_PERCENT = 20`, `BATTERY_MIN_TAKEOFF_PERCENT = 30`).
// Pure module — tested from `server/test/client/test-device-health-client.js`.

export const BATTERY_ERROR_PERCENT = 20;
export const BATTERY_WARNING_PERCENT = 30;

/**
 * Battery severity for UI colour/icon choices.
 * @param {number|null|undefined} level
 * @param {{ errorBelow?: number, warningBelow?: number }} [thresholds]
 * @returns {'error'|'warning'|'success'|null}
 */
export function batterySeverity(
  level,
  { errorBelow = BATTERY_ERROR_PERCENT, warningBelow = BATTERY_WARNING_PERCENT } = {},
) {
  if (level == null || level === '') return null;
  const numeric = Number(level);
  if (!Number.isFinite(numeric)) return null;
  if (numeric < errorBelow) return 'error';
  if (numeric < warningBelow) return 'warning';
  return 'success';
}

/**
 * Unified green/amber/red health semaphore for a device: combines online state, failsafe/emergency,
 * battery level, and `telemetryWatchdog` stale/missing slots (`device.telemetry`).
 * When offline, stale telemetry/battery readings are not mixed into the live semaphore.
 * @param {object|null|undefined} device
 * @param {object|null|undefined} position
 * @returns {{ level: 'error'|'warning'|'success', reasons: string[] }}
 */
export function deviceHealthStatus(device, position) {
  const reasons = [];
  let level = 'success';

  const raise = (next, reason) => {
    reasons.push(reason);
    if (next === 'error' || (next === 'warning' && level === 'success')) {
      level = next;
    }
  };

  if (device?.status === 'offline') {
    raise('error', 'Device offline');
    return { level, reasons };
  }

  const attributes = position?.attributes ?? {};
  if (attributes.failsafe === true) {
    raise('error', 'Failsafe active');
  }
  if (attributes.flightMode === 'EMERGENCY') {
    raise('error', 'Emergency mode');
  }

  const batteryLevel = attributes.batteryLevel;
  const batt = batterySeverity(batteryLevel);
  if (batt === 'error') {
    raise('error', `Battery low (${Math.round(Number(batteryLevel))}%)`);
  } else if (batt === 'warning') {
    raise('warning', `Battery warning (${Math.round(Number(batteryLevel))}%)`);
  }

  const telemetryProblems = Object.entries(device?.telemetry ?? {});
  if (telemetryProblems.length > 0) {
    const summary = telemetryProblems.map(([slot, health]) => `${slot}: ${health}`).join(', ');
    raise('warning', `Telemetry (${summary})`);
  }

  return { level, reasons };
}

/**
 * Aggregates waypoint progress (`WP current/total`) across all tasks of an active mission.
 * @param {object|null|undefined} mission - entry from `state.activeMissions.items`
 * @returns {{ current: number, total: number } | null}
 */
export function missionWpProgress(mission) {
  const tasks = Object.values(mission?.tasks ?? {});
  let current = 0;
  let total = 0;
  for (const task of tasks) {
    const taskTotal = Number(task?.totalWp ?? 0);
    if (!(taskTotal > 0)) continue;
    total += taskTotal;
    current += Math.min(taskTotal, Math.max(0, Number(task?.currentWp ?? 0)));
  }
  return total > 0 ? { current, total } : null;
}
