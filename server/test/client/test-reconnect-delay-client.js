import { test } from 'node:test';
import assert from 'node:assert/strict';
import { reconnectDelay } from '../../../client/src/common/util/reconnectDelay.js';

test('the WebSocket retry starts quick, doubles and stops at 30 s', () => {
  assert.deepEqual([0, 1, 2, 3, 4, 5].map(reconnectDelay), [2000, 4000, 8000, 16000, 30000, 30000]);
  assert.equal(reconnectDelay(5000), 30000);
});
