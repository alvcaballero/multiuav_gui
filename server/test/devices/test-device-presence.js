import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { mayMarkOnline } from '../../models/devices.js';

// A transport that says a device is gone (MQTT's last will) must not be undone by the position it
// sent just before: that position is still "recent" for DEVICE_TIMEOUT_MS.
describe('mayMarkOnline', () => {
  const at = (ms) => ({ deviceTime: new Date(ms).toISOString() });

  test('no hold: any recent position marks it online', () => {
    assert.equal(mayMarkOnline(at(1000), undefined), true);
  });

  test('a position from before the last will does not bring it back', () => {
    assert.equal(mayMarkOnline(at(1000), 2000), false);
    assert.equal(mayMarkOnline(at(2000), 2000), false, 'the same instant is not newer');
  });

  test('a position after the last will does', () => {
    assert.equal(mayMarkOnline(at(2001), 2000), true);
  });
});
