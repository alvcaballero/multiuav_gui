import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  BATTERY_ERROR_PERCENT,
  BATTERY_WARNING_PERCENT,
  BATTERY_VISUAL_LOW_PERCENT,
  BATTERY_VISUAL_HIGH_PERCENT,
  batterySeverity,
  batteryVisualSeverity,
  batteryIconStep,
  altitudeAlert,
  deviceHealthStatus,
  deviceWarningBadges,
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

describe('batteryVisualSeverity', () => {
  test('maps > 70% green, 30–70% yellow, < 30% red', () => {
    assert.equal(BATTERY_VISUAL_LOW_PERCENT, 30);
    assert.equal(BATTERY_VISUAL_HIGH_PERCENT, 70);
    assert.equal(batteryVisualSeverity(0), 'error');
    assert.equal(batteryVisualSeverity(19), 'error');
    assert.equal(batteryVisualSeverity(20), 'error');
    assert.equal(batteryVisualSeverity(29), 'error');
    assert.equal(batteryVisualSeverity(30), 'warning');
    assert.equal(batteryVisualSeverity(50), 'warning');
    assert.equal(batteryVisualSeverity(70), 'warning');
    assert.equal(batteryVisualSeverity(71), 'success');
    assert.equal(batteryVisualSeverity(100), 'success');
    assert.equal(batteryVisualSeverity(null), null);
    assert.equal(batteryVisualSeverity(undefined), null);
  });
});

describe('batteryIconStep', () => {
  test('picks the closest charge icon step (full / 80 / 60 / 30 / 20)', () => {
    assert.equal(batteryIconStep(100), 'full');
    assert.equal(batteryIconStep(90), 'full');
    assert.equal(batteryIconStep(89), '80');
    assert.equal(batteryIconStep(70), '80');
    assert.equal(batteryIconStep(69), '60');
    assert.equal(batteryIconStep(45), '60');
    assert.equal(batteryIconStep(44), '30');
    assert.equal(batteryIconStep(25), '30');
    assert.equal(batteryIconStep(24), '20');
    assert.equal(batteryIconStep(0), '20');
    assert.equal(batteryIconStep(null), null);
  });
});

describe('altitudeAlert', () => {
  const overHome = (height) => ({ altitude: 500 + height, attributes: { home: [37, -6, 500] } });

  test('over home: only above 120 m', () => {
    assert.equal(altitudeAlert(overHome(120)), null);
    assert.equal(altitudeAlert(overHome(135)), 'Altitude 135 m over home (limit 120 m)');
  });

  test('without a home, the height of the local position', () => {
    assert.match(altitudeAlert({ altitude: 900, attributes: { localposition: [0, 0, 130] } }), /130 m over takeoff/);
  });

  test('only AMSL, or no altitude: nothing to compare, no alert', () => {
    assert.equal(altitudeAlert({ altitude: 900, attributes: {} }), null);
    assert.equal(altitudeAlert(null), null);
  });

  test('turns the semaphore amber, never red, and only online', () => {
    const position = { ...overHome(135), attributes: { ...overHome(135).attributes, batteryLevel: 80 } };
    const health = deviceHealthStatus({ status: 'online', telemetry: {} }, position);
    assert.equal(health.level, 'warning');
    assert.match(health.reasons[0], /135 m over home/);
    assert.deepEqual(deviceHealthStatus({ status: 'offline' }, position).reasons, ['Device offline']);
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

describe('deviceWarningBadges', () => {
  test('surfaces failsafe, alarm, radio, GPS, and other telemetry warnings when online', () => {
    const badges = deviceWarningBadges(
      {
        status: 'online',
        link: { level: 'poor' },
        telemetry: { position: 'stale', gimbal: 'missing' },
      },
      { latitude: 37.4, longitude: -6.0, attributes: { failsafe: true, alarm: 'threat' } },
      { online: true, failsafe: true, linkLostInMission: false }
    );
    assert.deepEqual(
      badges.map((b) => [b.id, b.severity]),
      [
        ['failsafe', 'error'],
        ['alarm', 'error'],
        ['radio', 'error'],
        ['gps', 'warning'],
        ['telemetry', 'warning'],
      ]
    );
  });

  test('flags zero-coordinate GPS fix while online', () => {
    const badges = deviceWarningBadges(
      { status: 'online', telemetry: {} },
      { latitude: 0, longitude: 0, attributes: {} },
      { online: true, failsafe: false, linkLostInMission: false }
    );
    assert.deepEqual(
      badges.map((b) => b.id),
      ['gps']
    );
    assert.match(badges[0].title, /no GPS fix/i);
  });

  test('surfaces link_lost badge during BVLOS active mission and stays quiet for idle offline devices', () => {
    const bvlos = deviceWarningBadges(
      { status: 'offline', telemetry: { position: 'stale' } },
      { latitude: 37.4, longitude: -6.0, attributes: {} },
      { online: false, failsafe: false, linkLostInMission: true }
    );
    assert.deepEqual(
      bvlos.map((b) => [b.id, b.severity]),
      [['link_lost', 'warning']]
    );

    const idleOffline = deviceWarningBadges(
      { status: 'offline', telemetry: { position: 'stale' }, link: { level: 'lost' } },
      { latitude: 0, longitude: 0, attributes: {} },
      { online: false, failsafe: false, linkLostInMission: false }
    );
    assert.deepEqual(idleOffline, []);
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
