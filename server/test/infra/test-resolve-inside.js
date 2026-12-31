import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { resolveInside } from '../../common/paths.js';

describe('resolveInside', () => {
  test('keeps a path under the root', () => {
    assert.equal(resolveInside('/srv/data', 'mission_1/uav/a.jpg'), '/srv/data/mission_1/uav/a.jpg');
    assert.equal(resolveInside('/srv/data', '..photo.jpg'), '/srv/data/..photo.jpg');
    assert.equal(resolveInside('/srv/data', '/etc/passwd'), '/srv/data/etc/passwd');
  });

  test('refuses a path that leaves the root', () => {
    for (const relative of ['..', '../x', '../../etc/passwd', 'a/../../data2/x']) {
      assert.equal(resolveInside('/srv/data', relative), null, relative);
    }
  });
});
