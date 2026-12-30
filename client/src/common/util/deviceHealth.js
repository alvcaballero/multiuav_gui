// Single source of truth for device battery thresholds, traffic-light health status, and mission WP progress.
// Operational health thresholds match server config (`BATTERY_LOW_PERCENT = 20`, `BATTERY_MIN_TAKEOFF_PERCENT = 30`).
// Visual battery indicator thresholds (`> 70` green, `30..70` yellow, `< 30` red) are kept separate so operators
// see remaining charge at a glance while marking anything below the takeoff floor (< 30%) in red.
// Pure module — tested from `server/test/client/test-device-health-client.js`.
import { ALTITUDE_REFERENCE, heightOf } from './homeGeometry.js';
import { MAX_ALTITUDE_AGL_M } from './elevationProfile.js';

export const BATTERY_ERROR_PERCENT = 20;
export const BATTERY_WARNING_PERCENT = 30;

export const BATTERY_VISUAL_LOW_PERCENT = 30;
export const BATTERY_VISUAL_HIGH_PERCENT = 70;

/**
 * Operational battery severity aligned with server rules (used by the device health semaphore).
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
 * Visual battery severity for UI colour choices on battery icons and values:
 * `> 70%` green (`success`), `30–70%` yellow (`warning`), `< 30%` red (`error`, below takeoff minimum / low battery).
 * @param {number|null|undefined} level
 * @returns {'error'|'warning'|'success'|null}
 */
export function batteryVisualSeverity(level) {
  if (level == null || level === '') return null;
  const numeric = Number(level);
  if (!Number.isFinite(numeric)) return null;
  if (numeric < BATTERY_VISUAL_LOW_PERCENT) return 'error';
  if (numeric <= BATTERY_VISUAL_HIGH_PERCENT) return 'warning';
  return 'success';
}

/**
 * Nearest visual charge bucket for selecting a battery icon (`Full / 80 / 60 / 30 / 20`).
 * @param {number|null|undefined} level
 * @returns {'full'|'80'|'60'|'30'|'20'|null}
 */
export function batteryIconStep(level) {
  if (level == null || level === '') return null;
  const numeric = Number(level);
  if (!Number.isFinite(numeric)) return null;
  if (numeric >= 90) return 'full';
  if (numeric >= 70) return '80';
  if (numeric >= 45) return '60';
  if (numeric >= 25) return '30';
  return '20';
}

/**
 * Warning text when a vehicle flies over the height limit, else null. Information only: it commands nothing.
 * Measured over home (or the takeoff point), which is NOT the ground under the vehicle: over a valley the real
 * height is larger. With only an AMSL altitude there is nothing to compare, so it says nothing.
 * @param {object|null|undefined} position
 * @param {number} [limit] - meters
 * @returns {string|null}
 */
export function altitudeAlert(position, limit = MAX_ALTITUDE_AGL_M) {
  const height = heightOf(position);
  if (!height || height.reference === ALTITUDE_REFERENCE.AMSL || !(height.value > limit)) {
    return null;
  }
  const over = height.reference === ALTITUDE_REFERENCE.HOME ? 'home' : 'takeoff';
  return `Altitude ${Math.round(height.value)} m over ${over} (limit ${limit} m)`;
}

/**
 * Unified green/amber/red health semaphore for a device: combines online state, failsafe/emergency,
 * battery level, height over the limit, and `telemetryWatchdog` stale/missing slots (`device.telemetry`).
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

  const tooHigh = altitudeAlert(position);
  if (tooHigh) raise('warning', tooHigh);

  const telemetryProblems = Object.entries(device?.telemetry ?? {});
  if (telemetryProblems.length > 0) {
    const summary = telemetryProblems.map(([slot, health]) => `${slot}: ${health}`).join(', ');
    raise('warning', `Telemetry (${summary})`);
  }

  return { level, reasons };
}

const GPS_TELEMETRY_SLOTS = new Set(['position', 'localposition']);

/**
 * Compact alert/warning badges for the device list row (failsafe, threat alarm, BVLOS link loss,
 * degraded radio link, GPS/position issues, and other stale/missing telemetry slots).
 * Idle offline devices without an active mission do not emit stale sensor warnings.
 * @param {object|null|undefined} device
 * @param {object|null|undefined} position
 * @param {object|null|undefined} reconciled - result of `reconcileDeviceState`
 * @returns {Array<{ id: 'failsafe'|'alarm'|'link_lost'|'radio'|'gps'|'telemetry', severity: 'error'|'warning', title: string }>}
 */
export function deviceWarningBadges(device, position, reconciled) {
  const badges = [];
  const attributes = position?.attributes ?? {};
  const online = Boolean(reconciled?.online);

  if (reconciled?.failsafe) {
    badges.push({
      id: 'failsafe',
      severity: 'error',
      title: attributes.flightMode === 'EMERGENCY' ? 'Emergency mode active' : 'Failsafe active',
    });
  }

  if (attributes.alarm === 'threat') {
    badges.push({ id: 'alarm', severity: 'error', title: 'Alarm: threat' });
  }

  if (reconciled?.linkLostInMission) {
    badges.push({
      id: 'link_lost',
      severity: 'warning',
      title: 'Signal lost during active mission (showing last known telemetry)',
    });
  }

  if (online) {
    const linkLevel = device?.link?.level;
    if (linkLevel === 'poor' || linkLevel === 'lost') {
      badges.push({
        id: 'radio',
        severity: 'error',
        title: `Radio link ${linkLevel}`,
      });
    }

    const telemetryEntries = Object.entries(device?.telemetry ?? {});
    const gpsIssues = telemetryEntries
      .filter(([slot]) => GPS_TELEMETRY_SLOTS.has(slot))
      .map(([slot, state]) => `${slot}: ${state}`);
    const zeroFix = position != null && position.latitude === 0 && position.longitude === 0;
    if (gpsIssues.length > 0 || zeroFix) {
      const detail = gpsIssues.length > 0 ? gpsIssues.join(', ') : 'no GPS fix';
      badges.push({ id: 'gps', severity: 'warning', title: `GPS / position (${detail})` });
    }

    const otherTelemetry = telemetryEntries
      .filter(([slot]) => !GPS_TELEMETRY_SLOTS.has(slot))
      .map(([slot, state]) => `${slot}: ${state}`);
    if (otherTelemetry.length > 0) {
      badges.push({
        id: 'telemetry',
        severity: 'warning',
        title: `Telemetry (${otherTelemetry.join(', ')})`,
      });
    }
  }

  return badges;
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
