// The geofence alerts: which side of a shape a point is on, and one Event per crossing.
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { eventBus, EVENTS } from '../../common/eventBus.js';
import { geofenceMonitor } from '../../models/geofenceMonitor.js';
import { shapeOf } from '../../models/geofenceShape.js';

// about 1.1 km a side, latitude first
const SQUARE = 'POLYGON ((41.00 -8.00, 41.01 -8.00, 41.01 -7.99, 41.00 -7.99, 41.00 -8.00))';
const CIRCLE = 'CIRCLE (41.005 -7.995, 100)';
const METER = 1 / 111_000; // degrees of latitude

test('a shape tells meters to its border, negative inside', () => {
  const square = shapeOf(SQUARE);
  assert.ok(square(41.005, -7.995) < 0);
  assert.ok(Math.abs(square(41.01 + 20 * METER, -7.995) - 20) < 1);
  const circle = shapeOf(CIRCLE);
  assert.ok(Math.abs(circle(41.005, -7.995) + 100) < 1);
  assert.ok(circle(41.005 + 150 * METER, -7.995) > 45);
});

test('an area that encloses nothing is not watched', () => {
  for (const area of ['LINESTRING (41 -8, 42 -8)', 'CIRCLE (41 -8, 0)', 'POLYGON ((41 -8, 42 -8, 41 -8))', '', null]) {
    assert.equal(shapeOf(area), null, String(area));
  }
});

test('one alert per crossing, with a margin to go out', async () => {
  const events = [];
  let position;
  let geofences = [{ id: 1, name: 'Port', area: SQUARE }];
  await geofenceMonitor.start({
    getGeofences: async () => geofences,
    getPosition: () => position,
    getDevice: async () => ({ name: 'uav_1' }),
    addEvent: async (event) => events.push(event),
  });
  const at = async (latitude) => {
    position = { latitude, longitude: -7.995 };
    await geofenceMonitor.check(7);
  };

  await at(41.02); // first seen outside: nothing to tell
  await at(41.005);
  await at(41.006);
  await at(41.01 + 2 * METER); // out, within the margin
  assert.deepEqual(
    events.map((e) => [e.type, e.attributes.message]),
    [['error', 'uav_1 entered no-fly zone "Port"']]
  );

  await at(41.01 + 20 * METER);
  assert.equal(events.at(-1).type, 'info');
  assert.equal(events.at(-1).attributes.transition, 'exit');

  position = { latitude: 0, longitude: 0 };
  await geofenceMonitor.check(7);
  assert.equal(events.length, 2);

  // deleting the geofence the device is in is not leaving it
  await at(41.005);
  geofences = [];
  await geofenceMonitor.reload();
  await at(41.02);
  assert.equal(events.length, 3);
});

test('the positions on the bus and the changes of the list reach the monitor', async () => {
  // started by the test above: same instance, same subscriptions
  const events = [];
  geofenceMonitor._addEvent = async (event) => events.push(event);
  geofenceMonitor._getGeofences = async () => [{ id: 2, name: 'Dock', area: CIRCLE }];
  geofenceMonitor._getPosition = () => ({ latitude: 41.005, longitude: -7.995 });

  eventBus.emitSafe(EVENTS.GEOFENCES_CHANGED);
  await new Promise((resolve) => setImmediate(resolve));
  eventBus.emitSafe(EVENTS.POSITION_RECEIVED, { deviceId: 9 });
  await new Promise((resolve) => setImmediate(resolve));

  assert.equal(events.length, 1);
  assert.equal(events[0].attributes.geofenceId, 2);
});
