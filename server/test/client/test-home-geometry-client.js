import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { ALTITUDE_REFERENCE, formatDistance, heightOf, homeVector } from '../../../client/src/common/util/homeGeometry.js';

// The height and the distance to home the list of devices and the telemetry grid show. The client has no runner, so
// the rule lives in a pure module and is checked here.

const at = (extra = {}) => ({ latitude: 37.4, longitude: -6.0, altitude: 130, attributes: {}, ...extra });

describe('heightOf', () => {
  it('is over home whenever the vehicle has one, whatever the protocol', () => {
    const position = at({ attributes: { home: [37.4, -6.0, 100] } });
    assert.deepEqual(heightOf(position), { value: 30, reference: ALTITUDE_REFERENCE.HOME });
  });

  it('home wins over the local position: a MAVLink vehicle has no localposition, a ROS one has both', () => {
    const position = at({ attributes: { home: [37.4, -6.0, 100], localposition: [0, 0, 28] } });
    assert.equal(heightOf(position).value, 30);
  });

  it('without home it takes the local position height (ROS), as the list always did', () => {
    const position = at({ attributes: { localposition: [1, 2, 12.5] } });
    assert.deepEqual(heightOf(position), { value: 12.5, reference: ALTITUDE_REFERENCE.LOCAL });
  });

  it('without either it is AMSL and says so', () => {
    assert.deepEqual(heightOf(at()), { value: 130, reference: ALTITUDE_REFERENCE.AMSL });
  });

  it('a home with no altitude is not a reference: it falls through', () => {
    const position = at({ attributes: { home: [37.4, -6.0] } });
    assert.equal(heightOf(position).reference, ALTITUDE_REFERENCE.AMSL);
  });

  it('is 0 m on the ground at home, not "no data"', () => {
    const position = at({ altitude: 100, attributes: { home: [37.4, -6.0, 100] } });
    assert.deepEqual(heightOf(position), { value: 0, reference: ALTITUDE_REFERENCE.HOME });
  });

  it('is null when nothing says an altitude', () => {
    assert.equal(heightOf(undefined), null);
    assert.equal(heightOf({ attributes: {} }), null);
    assert.equal(heightOf({ altitude: null, attributes: {} }), null);
  });
});

describe('homeVector', () => {
  it('gives distance and bearing to home', () => {
    // 0.001° of latitude north of the vehicle is ~111 m, due north
    const v = homeVector(at(), [37.401, -6.0, 100]);
    assert.ok(Math.abs(v.distance - 111.32) < 0.01);
    assert.ok(Math.abs(v.bearing - 0) < 1e-9);
  });

  it('is due east at 90°', () => {
    const v = homeVector(at(), [37.4, -5.999, 100]);
    assert.ok(Math.abs(v.bearing - 90) < 1e-6);
  });

  it('is null without home, without a fix, or with a 0,0 fix (a source that has none)', () => {
    assert.equal(homeVector(at(), undefined), null);
    assert.equal(homeVector(at(), [37.4]), null);
    assert.equal(homeVector({ attributes: {} }, [37.4, -6, 100]), null);
    assert.equal(homeVector(at({ latitude: 0, longitude: 0 }), [37.4, -6, 100]), null);
    assert.equal(homeVector(undefined, [37.4, -6, 100]), null);
  });
});

describe('formatDistance', () => {
  it('meters under a kilometer, then kilometers', () => {
    assert.equal(formatDistance(0), '0m');
    assert.equal(formatDistance(123.6), '124m');
    assert.equal(formatDistance(999.4), '999m');
    assert.equal(formatDistance(1500), '1.5km');
  });
});
