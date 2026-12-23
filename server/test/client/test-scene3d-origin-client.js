import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import {
  DEFAULT_SCENE3D_ORIGIN,
  loadScene3dOrigin,
  saveScene3dOrigin,
  normalizeScene3dOrigin,
} from '../../../client/src/store/scene3dOrigin.js';

// The client has no test runner: the pure part of the persisted 3D origin is tested from here, with a fake storage.
const fakeStorage = (initial = {}) => {
  const data = { ...initial };
  return {
    data,
    getItem: (key) => (key in data ? data[key] : null),
    setItem: (key, value) => {
      data[key] = value;
    },
  };
};

describe('persisted 3D origin', () => {
  test('nothing stored: the default', () => {
    assert.deepEqual(loadScene3dOrigin(fakeStorage()), DEFAULT_SCENE3D_ORIGIN);
    assert.deepEqual(loadScene3dOrigin(null), DEFAULT_SCENE3D_ORIGIN);
  });

  test('what was saved is what comes back', () => {
    const storage = fakeStorage();
    saveScene3dOrigin({ lat: 41.38, lng: 2.17, alt: 12 }, storage);
    assert.deepEqual(loadScene3dOrigin(storage), { lat: 41.38, lng: 2.17, alt: 12 });
  });

  test('an origin without altitude takes the default one', () => {
    assert.deepEqual(normalizeScene3dOrigin({ lat: 10, lng: 20 }), { lat: 10, lng: 20, alt: DEFAULT_SCENE3D_ORIGIN.alt });
  });

  test('a corrupt or out-of-range value is the default, never a throw', () => {
    for (const stored of ['not json', '{"lat": 91, "lng": 0}', '{"lat": "x", "lng": 0}', 'null', '[]']) {
      assert.deepEqual(loadScene3dOrigin(fakeStorage({ scene3dOrigin: stored })), DEFAULT_SCENE3D_ORIGIN, stored);
    }
  });

  test('an invalid origin is not written', () => {
    const storage = fakeStorage();
    saveScene3dOrigin({ lat: NaN, lng: 0, alt: 0 }, storage);
    saveScene3dOrigin(undefined, storage);
    assert.deepEqual(storage.data, {});
  });

  test('a blocked storage (it throws) is ignored on both sides', () => {
    const blocked = {
      getItem: () => {
        throw new Error('denied');
      },
      setItem: () => {
        throw new Error('quota');
      },
    };
    assert.deepEqual(loadScene3dOrigin(blocked), DEFAULT_SCENE3D_ORIGIN);
    assert.doesNotThrow(() => saveScene3dOrigin({ lat: 1, lng: 2, alt: 3 }, blocked));
  });
});
