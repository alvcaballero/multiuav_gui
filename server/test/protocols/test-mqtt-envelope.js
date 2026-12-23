import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { splitNaN } from '../../models/mqtt/mqttEnvelope.js';
import { commandTopic } from '../../models/mqtt/mqttTopics.js';

// The envelope names the fields that were NaN (JSON has none): value null + a JSON Pointer (RFC 6901) in `nan`.

describe('splitNaN', () => {
  test('nulls the NaN and says where it was', () => {
    const { value, nan } = splitNaN({ a: 1, b: NaN, c: 'x', d: true, e: null });
    assert.deepEqual(value, { a: 1, b: null, c: 'x', d: true, e: null });
    assert.deepEqual(nan, ['/b']);
  });

  test('walks nested objects and arrays', () => {
    const { value, nan } = splitNaN({ pose: { x: NaN, y: 2 }, list: [1, NaN, { z: NaN }] });
    assert.deepEqual(value, { pose: { x: null, y: 2 }, list: [1, null, { z: null }] });
    assert.deepEqual(nan, ['/pose/x', '/list/1', '/list/2/z']);
  });

  test('escapes `~` and `/` in a key the way RFC 6901 does', () => {
    const { nan } = splitNaN({ 'a/b': NaN, 'c~d': NaN });
    assert.deepEqual(nan, ['/a~1b', '/c~0d']);
  });

  test('does not touch the input, and a message with no NaN comes back equal and with an empty list', () => {
    const input = { a: [1, 2], b: { c: 3 } };
    const { value, nan } = splitNaN(input);
    assert.deepEqual(value, input);
    assert.notEqual(value, input);
    assert.deepEqual(nan, []);
    assert.deepEqual(input, { a: [1, 2], b: { c: 3 } });
  });

  test('the result survives JSON.stringify as standard JSON (no NaN token)', () => {
    const { value } = splitNaN({ param3: NaN });
    assert.equal(JSON.stringify(value), '{"param3":null}');
  });

  test('a lone NaN is the root pointer, and an empty or NaN-free message has nothing to say', () => {
    assert.deepEqual(splitNaN(NaN), { value: null, nan: [''] });
    assert.deepEqual(splitNaN({}), { value: {}, nan: [] });
    assert.deepEqual(splitNaN({ a: 5 }), { value: { a: 5 }, nan: [] });
  });
});

describe('commandTopic', () => {
  test('is muav/<device>/cmd/<key>', () => {
    assert.equal(commandTopic('uav1', 'vehicle_command'), 'muav/uav1/cmd/vehicle_command');
  });
});
