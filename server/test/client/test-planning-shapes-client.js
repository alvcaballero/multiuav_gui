import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  asShapeVertex,
  manageLocationPoints,
  nextShapeNumber,
  shapeName,
  transformLocationsForAPI,
} from '../../../client/src/common/util/planningService.js';

// How the planning page builds `locations` for each mission type (`type` of config/planning/config.yaml).
const click = (latitude, longitude) => ({ latitude, longitude, groupId: 0, id: 0, type: 'point' });
const element = (latitude, longitude, groupId) => ({ latitude, longitude, groupId, id: 1, type: 'object' });
const add = (type, points) => points.reduce((loc, point) => manageLocationPoints(loc, point, type, 1), []);
const sizes = (loc) => loc.map((group) => group.items.length);

describe('locations of the planning page', () => {
  test('lines and areas: the clicks of one number are one group in order, whatever they were made on', () => {
    for (const type of ['path', 'area']) {
      const vertex = (number) => (point) => asShapeVertex(point, type, number);
      const loc = add(type, [
        ...[click(1, 1), element(2, 2, 3), click(3, 1)].map(vertex(1)),
        // Shares a vertex with the first one
        ...[click(1, 1), element(5, 5, 4)].map(vertex(2)),
      ]);
      assert.deepEqual(sizes(loc), [3, 2]);
      assert.deepEqual(transformLocationsForAPI(loc)[0], {
        name: `${shapeName(type)} 1`,
        items: [
          { latitude: 1, longitude: 1 },
          { latitude: 2, longitude: 2 },
          { latitude: 3, longitude: 1 },
        ],
      });
      assert.equal(nextShapeNumber(loc), 3);
    }
  });

  test('the same vertex twice in one shape is taken once', () => {
    const twice = [click(1, 1), click(1, 1)].map((point) => asShapeVertex(point, 'area', 1));
    assert.deepEqual(sizes(add('area', twice)), [1]);
  });

  test('a group picked from the list is a shape of its own and does not take a number', () => {
    const loc = add('area', [element(1, 1, 7), element(1, 2, 7), element(2, 2, 7)]);
    assert.deepEqual(sizes(loc), [3]);
    assert.equal(nextShapeNumber(loc), 1);
  });

  test('the other types are as they were: one group per target, or per line of elements', () => {
    for (const type of ['object', 'point']) {
      assert.equal(shapeName(type), undefined);
      assert.deepEqual(sizes(add(type, [click(1, 1), click(2, 2), click(1, 1)])), [1, 1]);
    }
    assert.deepEqual(sizes(add('path-object', [element(1, 1, 0), element(2, 2, 0), element(3, 3, 1)])), [2, 1]);
  });
});
