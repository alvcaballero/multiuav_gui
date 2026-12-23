import { test, describe, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import { mapModel } from '../../models/map.js';
import { setTerrainProvider } from '../../models/terrain/terrainProvider.js';

// The elevation profile the client draws (POST /map/elevation) measures the terrain like the mission validator
// (models/mission/missionSafety.js): the same sample spacing, the height over the takeoff point of the DEVICE, the
// altitude_ref respected, and ground that is not known stays null (never 0). Fake provider: no network.

// ~222 m north in 0.002° of latitude
const LEG = (lat, h) => [
  [lat, -6.0, h],
  [lat + 0.002, -6.0, h],
];

const fakeProvider = (groundAt, reason = null) => {
  const calls = [];
  return {
    name: 'fake',
    calls,
    async elevations(points) {
      calls.push(points);
      return { elevations: points.map((p) => groundAt(p.lat)), reason };
    },
  };
};

afterEach(() => setTerrainProvider(null));

describe('calcElevation › sampling', () => {
  test('a point every 25 m along a leg, like the validator (not every 200 m)', async () => {
    setTerrainProvider(fakeProvider(() => 100));
    const { elevation } = await mapModel.calcElevation([LEG(37.4, 30)]);
    const data = elevation[0];
    // 222 m: floor(222 / 25) = 8 intermediate points + the 2 waypoints
    assert.equal(data.length, 10);
    assert.equal(data.filter((p) => p.wp !== undefined).length, 2);
  });

  test('widens the spacing so a long mission stays under ~300 samples', async () => {
    const provider = fakeProvider(() => 100);
    setTerrainProvider(provider);
    const long = [
      [37.4, -6.0, 30],
      [37.4 + 0.5, -6.0, 30], // ~55 km
    ];
    await mapModel.calcElevation([long]);
    assert.ok(provider.calls[0].length <= 305, `asked for ${provider.calls[0].length} points`);
  });
});

describe('calcElevation › height', () => {
  test('relative height is over the ground of the takeoff point', async () => {
    setTerrainProvider(fakeProvider((lat) => (lat > 37.4 ? 150 : 100)));
    const { elevation } = await mapModel.calcElevation([LEG(37.4, 30)]);
    const waypoints = elevation[0].filter((p) => p.wp !== undefined);
    assert.equal(waypoints[0].uavheight, '130.0'); // 100 (home) + 30
    assert.equal(waypoints[1].uavheight, '130.0'); // the ground ahead is 150, the height still counts from home
    assert.equal(waypoints[1].terrain_elevation, 150);
  });

  test('amsl height is taken as it comes', async () => {
    setTerrainProvider(fakeProvider(() => 100));
    const { elevation } = await mapModel.calcElevation([LEG(37.4, 230)], [{ altitude_ref: 'amsl' }]);
    assert.equal(elevation[0].find((p) => p.wp === 0).uavheight, '230.0');
  });

  test('two tasks of one device share the home of the first one in the graph, not the array', async () => {
    // ground rises north: the second task starts 0.01° further north, on higher ground
    setTerrainProvider(fakeProvider((lat) => (lat < 37.405 ? 100 : 200)));
    const routes = [LEG(37.41, 30), LEG(37.4, 30)]; // array order: T2 first
    const meta = [
      { task_id: 'T2', depends_on: ['T1'], device: 'uav_1' },
      { task_id: 'T1', depends_on: [], device: 'uav_1' },
    ];
    const { elevation } = await mapModel.calcElevation(routes, meta);
    // T1 (the second route) goes first in the graph: its ground (100) is the home of both
    assert.equal(elevation[1].find((p) => p.wp === 0).uavheight, '130.0');
    assert.equal(elevation[0].find((p) => p.wp === 0).uavheight, '130.0');
  });

  test('without a device each route starts from its own point', async () => {
    setTerrainProvider(fakeProvider((lat) => (lat < 37.405 ? 100 : 200)));
    const { elevation } = await mapModel.calcElevation([LEG(37.4, 30), LEG(37.41, 30)]);
    assert.equal(elevation[0].find((p) => p.wp === 0).uavheight, '130.0');
    assert.equal(elevation[1].find((p) => p.wp === 0).uavheight, '230.0');
  });

  test('a cycle in depends_on falls back to the order of the array', async () => {
    setTerrainProvider(fakeProvider((lat) => (lat < 37.405 ? 100 : 200)));
    const meta = [
      { task_id: 'A', depends_on: ['B'], device: 'uav_1' },
      { task_id: 'B', depends_on: ['A'], device: 'uav_1' },
    ];
    const { elevation } = await mapModel.calcElevation([LEG(37.4, 30), LEG(37.41, 30)], meta);
    assert.equal(elevation[1].find((p) => p.wp === 0).uavheight, '130.0'); // home of the first route
  });

  test('an assigned device homePos overrides WP 0 as the relative takeoff ground', async () => {
    setTerrainProvider(fakeProvider((lat) => (lat < 37.405 ? 100 : 250)));
    // Route starts at lat 37.41 (ground 250 m), but the assigned vehicle is at homePos lat 37.4 (ground 100 m)
    const { elevation, routes } = await mapModel.calcElevation(
      [LEG(37.41, 30)],
      [{ task_id: 'T1', device: 'uav_1', homePos: [37.4, -6.0] }],
    );
    assert.equal(routes[0].homeElevation, 100);
    assert.equal(elevation[0].find((p) => p.wp === 0).uavheight, '130.0');
  });
});

describe('calcElevation › ground that is not known', () => {
  test('stays null with a warning, never 0 m', async () => {
    setTerrainProvider(fakeProvider(() => null, 'no internet'));
    const result = await mapModel.calcElevation([LEG(37.4, 30)]);
    assert.equal(result.status, true);
    assert.match(result.warning, /terrain data missing for 10 of 10 points: no internet/);
    for (const p of result.elevation[0]) assert.equal(p.terrain_elevation, null);
    assert.equal(result.elevation[0].find((p) => p.wp === 0).uavheight, null); // relative needs the home ground
  });

  test('a provider that throws is a warning too, not a 500', async () => {
    setTerrainProvider({
      name: 'broken',
      async elevations() {
        throw new Error('boom');
      },
    });
    const result = await mapModel.calcElevation([LEG(37.4, 30)]);
    assert.equal(result.status, true);
    assert.match(result.warning, /boom/);
  });

  test('no warning when everything is known', async () => {
    setTerrainProvider(fakeProvider(() => 100));
    assert.equal((await mapModel.calcElevation([LEG(37.4, 30)])).warning, null);
  });
});
