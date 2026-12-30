import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { positionsModel } from '../../models/positions/positions.js';
import { eventsModel } from '../../models/events.js';
import { signalFlightState, signalAutopilotFeedback, signalTimeEstimate } from '../../models/mission/missionSignals.js';
import { ARM_STATE, FLIGHT_MODE, FLIGHT_PHASE, MISSION_EXEC_STATE } from '../../config/status.js';

// These callers read the cached position WITHOUT awaiting it. While positionsModel.getByDeviceId
// was `async` they got a Promise: the anomalies, wp_reached and the event position never worked,
// on any protocol. Regression tests for that.

describe('missionSignals read the cached position', () => {
  test('signalFlightState reports disarmed, RTL and on-ground', async () => {
    const deviceId = 90001;
    await positionsModel.updatePosition({
      deviceId,
      armState: ARM_STATE.DISARMED,
      flightMode: FLIGHT_MODE.RTL,
      flightPhase: FLIGHT_PHASE.ON_GROUND,
    });
    const { anomaly } = signalFlightState(deviceId);
    assert.deepEqual(anomaly?.split(',').sort(), ['DISARMED', 'ON_GROUND', 'RTH_SUSPECTED']);
  });

  test('signalFlightState reports failsafe, emergency and vehicle-paused mission', async () => {
    const deviceId = 90003;
    await positionsModel.updatePosition({
      deviceId,
      armState: ARM_STATE.ARMED,
      flightMode: FLIGHT_MODE.MISSION,
      flightPhase: FLIGHT_PHASE.IN_AIR,
      failsafe: true,
      missionExecState: MISSION_EXEC_STATE.PAUSED,
    });
    const { anomaly } = signalFlightState(deviceId);
    assert.deepEqual(anomaly?.split(',').sort(), ['FAILSAFE', 'MISSION_PAUSED']);
  });

  test('signalAutopilotFeedback reads the waypoint the autopilot reached', async () => {
    const deviceId = 90002;
    await positionsModel.updatePosition({ deviceId, wp_reached: 3 });
    assert.deepEqual(signalAutopilotFeedback(deviceId, 5), { wpEstimate: 3, confidence: 'high', anomaly: null });
  });

  test('an unknown device has no signal', () => {
    assert.deepEqual(signalFlightState(99999), { wpEstimate: null, confidence: null, anomaly: null });
  });
});

describe('signalTimeEstimate', () => {
  // Three legs of ~1112 m each (0.01 degrees of latitude)
  const wp = (lat, speed) => ({ pos: [lat, 0, 30], ...(speed ? { speed } : {}) });
  const estimateAt = (seconds, waypoints, params) =>
    signalTimeEstimate(waypoints, params, new Date(Date.now() - seconds * 1000), 0, 3).wpEstimate;

  test('a route flies at idle_vel, not at its max_vel ceiling', () => {
    const route = [wp(0), wp(0.01), wp(0.02), wp(0.03)];
    assert.equal(estimateAt(150, route, { idle_vel: 5, max_vel: 15 }), 0); // first leg takes ~222 s
    assert.equal(estimateAt(150, route, { max_vel: 15 }), 2); // no idle_vel: max_vel, ~74 s a leg
  });

  test('a waypoint speed times the leg arriving there and does not carry over', () => {
    // ~111 s at 10 m/s, then ~222 s and ~222 s at idle_vel
    const route = [wp(0), wp(0.01, 10), wp(0.02), wp(0.03)];
    const params = { idle_vel: 5, mode_speed: 1 };
    assert.equal(estimateAt(130, route, params), 1);
    assert.equal(estimateAt(250, route, params), 1); // carried over, wp 2 would be reached at ~222 s
    assert.equal(estimateAt(350, route, params), 2);
  });

  test('without mode_speed 1 a waypoint speed does not count', () => {
    const route = [wp(0), wp(0.01, 10), wp(0.02), wp(0.03)];
    assert.equal(estimateAt(130, route, { idle_vel: 5 }), 0); // ~222 s a leg
    assert.equal(estimateAt(130, route, { idle_vel: 5, mode_speed: 0 }), 0);
  });
});

describe('events carry the device position', () => {
  test('addEvent stores where the device was', async () => {
    const device = await sequelize.models.Device.create({ name: 'evt_pos_dev', category: 'px4_mavlink', protocol: 'mavlink', attributes: { systemId: 77 } });
    await positionsModel.updatePosition({ deviceId: device.id, latitude: 43.47, longitude: -8.18, altitude: 100.2, deviceTime: new Date().toISOString() });
    await eventsModel.addEvent({ type: 'info', eventTime: new Date(), deviceId: device.id, attributes: { message: 'x' } });
    const event = await sequelize.models.Event.findOne({ where: { deviceId: device.id } });
    assert.deepEqual(event.positionId, [43.47, -8.18, 100.2]);
  });
});
