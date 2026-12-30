import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  BATTERY_ERROR_PERCENT,
  BATTERY_WARNING_PERCENT,
  batterySeverity,
  deviceHealthStatus,
  missionWpProgress,
} from '../../../client/src/common/util/deviceHealth.js';

describe('batterySeverity', () => {
  test('uses unified thresholds (error < 20, warning < 30, success >= 30)', () => {
    assert.equal(BATTERY_ERROR_PERCENT, 20);
    assert.equal(BATTERY_WARNING_PERCENT, 30);
    assert.equal(batterySeverity(0), 'error');
    assert.equal(batterySeverity(19), 'error');
    assert.equal(batterySeverity(20), 'warning');
    assert.equal(batterySeverity(29), 'warning');
    assert.equal(batterySeverity(30), 'success');
    assert.equal(batterySeverity(95), 'success');
    assert.equal(batterySeverity(null), null);
    assert.equal(batterySeverity(undefined), null);
  });
});

describe('deviceHealthStatus', () => {
  test('green when online with healthy battery and clean telemetry', () => {
    const health = deviceHealthStatus({ status: 'online', telemetry: {} }, { attributes: { batteryLevel: 80 } });
    assert.equal(health.level, 'success');
    assert.deepEqual(health.reasons, []);
  });

  test('amber on warning battery or stale/missing telemetry slots', () => {
    const battWarn = deviceHealthStatus({ status: 'online', telemetry: {} }, { attributes: { batteryLevel: 25 } });
    assert.equal(battWarn.level, 'warning');
    assert.match(battWarn.reasons[0], /25%/);

    const slotWarn = deviceHealthStatus(
      { status: 'online', telemetry: { battery: 'stale', imu: 'missing' } },
      { attributes: { batteryLevel: 80 } }
    );
    assert.equal(slotWarn.level, 'warning');
    assert.match(slotWarn.reasons[0], /battery: stale/);
  });

  test('red on offline, failsafe, emergency, or low battery', () => {
    const low = deviceHealthStatus(
      { status: 'online', telemetry: { position: 'stale' } },
      { attributes: { batteryLevel: 12 } }
    );
    assert.equal(low.level, 'error');
    assert.equal(low.reasons.length, 2);

    const failsafe = deviceHealthStatus(
      { status: 'online', telemetry: {} },
      { attributes: { batteryLevel: 85, failsafe: true, flightMode: 'EMERGENCY' } }
    );
    assert.equal(failsafe.level, 'error');
    assert.deepEqual(failsafe.reasons, ['Failsafe active', 'Emergency mode']);

    const offline = deviceHealthStatus(
      { status: 'offline', telemetry: { position: 'stale' } },
      { attributes: { batteryLevel: 10, failsafe: true } }
    );
    assert.equal(offline.level, 'error');
    assert.deepEqual(offline.reasons, ['Device offline']);
  });
});

describe('missionWpProgress', () => {
  test('sums currentWp and totalWp across tasks, clamping each task to its total', () => {
    const progress = missionWpProgress({
      tasks: {
        1: { currentWp: 3, totalWp: 5 },
        2: { currentWp: 10, totalWp: 8 },
        3: { currentWp: 0, totalWp: 0 },
      },
    });
    assert.deepEqual(progress, { current: 11, total: 13 });
  });

  test('returns null when there are no waypoints', () => {
    assert.equal(missionWpProgress(null), null);
    assert.equal(missionWpProgress({ tasks: {} }), null);
  });
});
