import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { missionKml, routesWithoutGround } from '../../../client/src/common/util/missionKml.js';

// The KML a plan is saved as (client SaveFile.jsx): absolute heights only where the takeoff ground is known.

const route = (extra = {}) => ({
  task_id: 'T1',
  uav: 'uav_1',
  name: 'tower',
  wp: [{ pos: [37.4, -6, 30] }, { pos: [37.5, -6.1, 40.5] }],
  ...extra,
});
const coordinatesOf = (kml) => [...kml.matchAll(/<coordinates>\n(.*)\n<\/coordinates>/g)].map((m) => m[1]);
const modesOf = (kml) => [...kml.matchAll(/<altitudeMode>(\w+)</g)].map((m) => m[1]);

describe('the plan as KML', () => {
  it('a relative height is over the ground of its takeoff', () => {
    const kml = missionKml([route()], [500], ['ff0000ff']);
    assert.deepEqual(coordinatesOf(kml), ['-6,37.4,530 -6.1,37.5,540.5']);
    assert.deepEqual(modesOf(kml), ['absolute']);
    assert.match(kml, /<color>ff0000ff<\/color>/);
  });

  it('a height over the sea is left as it is, known ground or not', () => {
    const amsl = route({ altitude_ref: 'amsl' });
    for (const home of [500, null]) {
      const kml = missionKml([amsl], [home], ['ff0000ff']);
      assert.deepEqual(coordinatesOf(kml), ['-6,37.4,30 -6.1,37.5,40.5']);
      assert.deepEqual(modesOf(kml), ['absolute']);
      assert.deepEqual(routesWithoutGround([amsl], [home]), []);
    }
  });

  it('with no takeoff ground it is not called absolute, and the route is named', () => {
    const routes = [route(), route({ task_id: 'T2' })];
    const kml = missionKml(routes, [0, null], ['a', 'b']);
    assert.deepEqual(modesOf(kml), ['absolute', 'relativeToGround']); // ground at 0 m (the sea) IS known
    assert.deepEqual(routesWithoutGround(routes, [0, null]), ['T2']);
  });

  it('a name cannot break the file, and an empty route is not a problem', () => {
    const kml = missionKml([route({ name: 'A & <B>', wp: [] })], [null], ['a']);
    assert.match(kml, /<name>uav_1-A &amp; &lt;B&gt;<\/name>/);
    assert.deepEqual(routesWithoutGround([route({ wp: [] })], [null]), []);
  });
});
