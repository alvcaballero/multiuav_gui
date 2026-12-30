import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  circleArea,
  isGeofenceComplete,
  parseCircle,
  polygonArea,
} from '../../../client/src/common/util/geofenceArea.js';

test('a circle survives the round trip', () => {
  const circle = { latitude: 37.41, longitude: -6.0, radius: 250 };
  assert.deepEqual(parseCircle(circleArea(circle)), circle);
  assert.equal(parseCircle('POLYGON ((1 2, 3 4, 5 6, 1 2))'), null);
});

test('a polygon is closed once, latitude first', () => {
  const open = [[1, 2], [3, 4], [5, 6]];
  const expected = 'POLYGON ((1 2, 3 4, 5 6, 1 2))';
  assert.equal(polygonArea(open), expected);
  assert.equal(polygonArea([...open, [1, 2]]), expected);
});

test('fewer than three points enclose nothing', () => {
  assert.equal(polygonArea([]), null);
  assert.equal(polygonArea([[1, 2], [3, 4], [1, 2]]), null);
  assert.equal(polygonArea([[1, 2], [3, 4], [NaN, 6]]), null);
});

test('a geofence needs a name, an area and a radius above zero', () => {
  const area = circleArea({ latitude: 1, longitude: 2, radius: 10 });
  assert.equal(isGeofenceComplete({ name: 'a', area }), true);
  assert.equal(isGeofenceComplete({ name: ' ', area }), false);
  assert.equal(isGeofenceComplete({ name: 'a', area: '' }), false);
  assert.equal(isGeofenceComplete({ name: 'a', area: circleArea({ latitude: 1, longitude: 2, radius: 0 }) }), false);
});
