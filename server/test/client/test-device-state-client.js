import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { freshReading, reconcileDeviceState } from '../../../client/src/common/util/deviceState.js';
import { ARM_STATE, FLIGHT_MODE, FLIGHT_PHASE, MISSION_EXEC_STATE } from '../../config/status.js';

describe('freshReading', () => {
  const T = Date.parse('2026-01-01T00:00:00Z');
  const position = (at, deviceTime) => ({ deviceTime, attributes: { radio: { rssi: 180, at } } });

  test('gives the reading while it follows the rest of the telemetry', () => {
    assert.equal(freshReading(position(T, new Date(T + 5000).toISOString()), 'radio').rssi, 180);
    assert.equal(freshReading(position(T), 'radio').rssi, 180, 'no position yet');
  });

  test('null when it stopped and the device kept talking, or never came', () => {
    assert.equal(freshReading(position(T, new Date(T + 20000).toISOString()), 'radio'), null);
    assert.equal(freshReading(position(T), 'gps'), null);
    assert.equal(freshReading(null, 'gps'), null);
  });
});

describe('reconcileDeviceState', () => {
  const flying = (vtolState, vehicleType) =>
    reconcileDeviceState(
      { id: 1, status: 'online', platform: { vehicleType } },
      {
        attributes: {
          armState: ARM_STATE.ARMED,
          flightPhase: FLIGHT_PHASE.IN_AIR,
          flightMode: FLIGHT_MODE.MISSION,
          vtolState,
        },
      }
    );

  test('the compact summary writes the flight mode and leaves out the VTOL state', () => {
    const state = flying('FW', 'vtol');
    assert.equal(state.compactSummary, 'Armed · In air · Mission');
    assert.equal(state.vtolMark, 'FW');
    assert.equal(state.vehicleSummary, 'Armed · In air · Mission · FW');
  });

  test('executing a mission comes from the GCS task, not from the flight mode', () => {
    const executing = (status, flightMode) =>
      reconcileDeviceState(
        { id: 1, status: 'online' },
        { attributes: { flightMode } },
        status ? { task: { status }, mission: {} } : null
      ).executingGcsMission;
    assert.equal(executing('running', FLIGHT_MODE.OFFBOARD), true);
    assert.equal(executing('commanded', FLIGHT_MODE.HOLD), true);
    assert.equal(executing('loaded', FLIGHT_MODE.MISSION), false);
    assert.equal(executing(null, FLIGHT_MODE.MISSION), false);
  });

  test('a plain MC is marked only on a VTOL; FW and transitions always', () => {
    assert.equal(flying('MC', 'multirotor').vtolMark, null);
    assert.equal(flying('MC', 'vtol').vtolMark, 'MC');
    assert.equal(flying('TRANSITION_TO_FW', undefined).vtolMark, 'TRANSITION_TO_FW');
    assert.equal(flying('UNKNOWN', 'vtol').vtolMark, null);
  });

  test('offline without active mission hides stale in-flight cache and reports Offline', () => {
    const state = reconcileDeviceState(
      { id: 1, status: 'offline', lastUpdate: '2026-12-30T10:00:00.000Z' },
      {
        deviceTime: '2026-12-30T09:55:00.000Z',
        attributes: {
          armState: ARM_STATE.ARMED,
          flightPhase: FLIGHT_PHASE.IN_AIR,
          flightMode: FLIGHT_MODE.RTL,
          vtolState: 'FW',
          missionExecState: MISSION_EXEC_STATE.RUNNING,
        },
      },
      null
    );
    assert.equal(state.online, false);
    assert.equal(state.linkLostInMission, false);
    assert.deepEqual(state.primaryStatus, { text: 'Offline', color: 'error', pulse: false });
    assert.equal(state.vehicleSummary, null);
    assert.equal(state.lastKnownSummary, null);
    assert.equal(state.missionSummary, null);
    assert.equal(state.lastUpdate, '2026-12-30T09:55:00.000Z');
  });

  test('offline WITH active mission (5 km BVLOS dropout) reports Signal lost, keeps mission and exposes lastKnownSummary', () => {
    const missionInfo = {
      mission: { id: 12, name: '5km corridor' },
      task: { id: 42, status: 'running', currentWp: 3, totalWp: 10, anomalies: ['LINK_LOST'] },
    };
    const state = reconcileDeviceState(
      { id: 1, status: 'offline', lastUpdate: '2026-12-30T10:02:00.000Z' },
      {
        deviceTime: '2026-12-30T10:02:00.000Z',
        attributes: {
          armState: ARM_STATE.ARMED,
          flightPhase: FLIGHT_PHASE.IN_AIR,
          flightMode: FLIGHT_MODE.MISSION,
        },
      },
      missionInfo
    );
    assert.equal(state.online, false);
    assert.equal(state.linkLostInMission, true);
    assert.deepEqual(state.primaryStatus, { text: 'Signal lost', color: 'warning', pulse: true });
    assert.equal(state.vehicleSummary, null);
    assert.equal(state.lastKnownSummary, 'Armed · In air · Mission');
    assert.equal(state.missionSummary?.source, 'gcs');
    assert.equal(state.missionSummary?.linkLost, true);
  });

  test('online failsafe and EMERGENCY outrank normal flight phases and RTL', () => {
    const fs = reconcileDeviceState(
      { id: 1, status: 'online' },
      { attributes: { armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.IN_AIR, flightMode: FLIGHT_MODE.RTL, failsafe: true } }
    );
    assert.equal(fs.failsafe, true);
    assert.deepEqual(fs.primaryStatus, { text: 'Failsafe', color: 'error', pulse: true });

    const em = reconcileDeviceState(
      { id: 1, status: 'online' },
      { attributes: { armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.IN_AIR, flightMode: FLIGHT_MODE.EMERGENCY } }
    );
    assert.equal(em.failsafe, true);
    assert.deepEqual(em.primaryStatus, { text: 'Emergency', color: 'error', pulse: true });
  });

  test('online flight status priority covers RTL, TAKEOFF, LANDING, IN_AIR, ARMED and Online', () => {
    const online = { id: 1, status: 'online' };
    assert.equal(reconcileDeviceState(online, { attributes: { flightMode: FLIGHT_MODE.RTL } }).primaryStatus.text, 'Returning');
    assert.equal(reconcileDeviceState(online, { attributes: { flightPhase: FLIGHT_PHASE.TAKEOFF, flightMode: FLIGHT_MODE.TAKEOFF } }).primaryStatus.text, 'Taking off');
    assert.equal(
      reconcileDeviceState(online, { attributes: { armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.TAKEOFF, flightMode: FLIGHT_MODE.TAKEOFF } }).vehicleSummary,
      'Armed · Taking off',
      'does not duplicate Taking off · Takeoff'
    );
    assert.equal(reconcileDeviceState(online, { attributes: { flightPhase: FLIGHT_PHASE.LANDING, flightMode: FLIGHT_MODE.LAND } }).primaryStatus.text, 'Landing');
    assert.equal(reconcileDeviceState(online, { attributes: { flightPhase: FLIGHT_PHASE.IN_AIR } }).primaryStatus.text, 'In flight');
    assert.equal(reconcileDeviceState(online, { attributes: { armState: ARM_STATE.ARMED } }).primaryStatus.text, 'Armed');
    assert.equal(reconcileDeviceState(online, { attributes: { armState: ARM_STATE.DISARMED, flightPhase: FLIGHT_PHASE.ON_GROUND } }).primaryStatus.text, 'Online');
  });

  test('reconciles GCS running task with vehicle PAUSED discrepancy and onboard-only missions', () => {
    const online = { id: 1, status: 'online' };
    const paused = reconcileDeviceState(
      online,
      { attributes: { missionExecState: MISSION_EXEC_STATE.PAUSED } },
      { mission: { id: 5 }, task: { id: 9, status: 'running', currentWp: 2, totalWp: 6 } }
    );
    assert.equal(paused.missionSummary?.source, 'gcs');
    assert.equal(paused.missionSummary?.paused, true);
    assert.equal(paused.missionSummary?.discrepancy, 'Paused on vehicle');

    const onboard = reconcileDeviceState(online, { attributes: { missionExecState: MISSION_EXEC_STATE.RUNNING } }, null);
    assert.equal(onboard.missionSummary?.source, 'onboard');
    assert.equal(onboard.missionSummary?.vehicleExecLabel, 'Running');

    const idle = reconcileDeviceState(online, { attributes: { missionExecState: MISSION_EXEC_STATE.IDLE } }, null);
    assert.equal(idle.missionSummary, null);
  });
});
