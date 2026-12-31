import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { evaluateManoeuvres, targetOf, MANOEUVRE as M } from '../../models/mission/obstacleManoeuvres.js';
import { courseTo, lidarSectors, toLocal } from '../../models/mission/obstacleGeometry.js';
import { decodeMsg } from '../../models/msgDecode.js';
import { applyPatch, createDefaultPosition } from '../../models/positions/positionReducers.js';
import { commandSchema, resolveCommand, validateAttributes } from '../../models/commands/commandSchema.js';

const LIMITS = {
  stepM: 5,
  climbM: 5,
  speedMs: 1,
  sensorMarginM: 3,
  sensorMaxAgeMs: 2000,
  maxHeightM: 120,
  maxClimbM: 15,
  maxOffsetM: 15,
  separationM: 10,
  obstacleClearanceM: 3,
};
// Heading 0 = north: right is east, left is west
const vehicle = { latitude: 37, longitude: -6, altitude: 130, heading: 0, homeAltitude: 100 };
const clear = { distanceM: 100, ageMs: 100 };
const state = (over = {}) => ({
  flightProblem: null,
  blockProblem: null,
  moveProblem: null,
  vehicle,
  sensors: { up: clear, left: clear, right: clear, front: { distanceM: 2, ageMs: 100 }, back: clear, down: clear },
  lidar: null,
  catalog: [],
  others: [],
  terrain: { sidestep_left: { clearanceM: 30 }, sidestep_right: { clearanceM: 30 } },
  block: { start: vehicle },
  attemptsLeft: 4,
  abortCommand: 'ReturnHome',
  resumable: true,
  minTerrainClearanceM: 5,
  ...over,
});
const of = (s, type) => evaluateManoeuvres(s, LIMITS).find((m) => m.type === type);
const east = (meters) => targetOf(vehicle, { dy: meters });

describe('proposed manoeuvres', () => {
  test('never backwards nor down; skip waypoint is always refused, with why', () => {
    const all = evaluateManoeuvres(state(), LIMITS);
    assert.deepEqual(all.map((m) => m.type), Object.values(M));
    for (const { moveRelative } of all.filter((m) => m.moveRelative)) {
      assert.ok(moveRelative.dx === 0 && moveRelative.dz >= 0);
    }
    assert.equal(of(state(), M.SKIP_WAYPOINT).valid, false);
    assert.match(of(state(), M.SKIP_WAYPOINT).reason, /waypoint/);
    assert.deepEqual(all.filter((m) => m.valid).map((m) => m.type), [M.WAIT, M.CLIMB, M.SIDESTEP_LEFT, M.SIDESTEP_RIGHT, M.ABORT]);
  });

  test('the target is the step in the body frame', () => {
    const local = toLocal(vehicle, of(state(), M.SIDESTEP_RIGHT).target);
    assert.ok(Math.abs(local.x - 5) < 0.01 && Math.abs(local.y) < 0.01);
    assert.equal(of(state(), M.CLIMB).target.altitude, 135);
  });

  test('a silent or old sensor refuses only that side', () => {
    const sensors = { ...state().sensors, left: { distanceM: null, ageMs: null }, up: { distanceM: 100, ageMs: 5000 } };
    assert.match(of(state({ sensors }), M.SIDESTEP_LEFT).reason, /no data from the left/);
    assert.match(of(state({ sensors }), M.CLIMB).reason, /5000 ms old/);
    assert.equal(of(state({ sensors }), M.SIDESTEP_RIGHT).valid, true);
  });

  test('dead end: no free distance anywhere leaves only wait and abort', () => {
    const near = { distanceM: 4, ageMs: 100 };
    const sensors = { up: near, left: near, right: near, front: near, back: clear, down: clear };
    const valid = evaluateManoeuvres(state({ sensors }), LIMITS).filter((m) => m.valid);
    assert.deepEqual(valid.map((m) => m.type), [M.WAIT, M.ABORT]);
  });

  test('the lidar can refuse a side, never open a silent one', () => {
    assert.equal(of(state({ lidar: { left: 6 } }), M.SIDESTEP_LEFT).valid, false);
    const sensors = { ...state().sensors, left: { distanceM: null, ageMs: null } };
    assert.equal(of(state({ sensors, lidar: { left: 80 } }), M.SIDESTEP_LEFT).valid, false);
  });

  test('not holding, not blocked and no attempts left refuse the moves', () => {
    assert.match(of(state({ moveProblem: 'not stopped' }), M.CLIMB).reason, /not stopped/);
    assert.equal(of(state({ moveProblem: 'not stopped' }), M.WAIT).valid, true);
    assert.equal(of(state({ blockProblem: 'no block' }), M.WAIT).valid, false);
    assert.equal(of(state({ attemptsLeft: 0 }), M.SIDESTEP_LEFT).valid, false);
    assert.equal(of(state({ attemptsLeft: 0 }), M.ABORT).valid, true);
  });

  test('height and distance from the block are bounded', () => {
    assert.match(of(state({ vehicle: { ...vehicle, homeAltitude: null } }), M.CLIMB).reason, /cannot be bounded/);
    assert.match(of(state({ vehicle: { ...vehicle, homeAltitude: 12 } }), M.CLIMB).reason, /over home/);
    const block = { start: { ...vehicle, ...east(-12), altitude: 118 } };
    assert.match(of(state({ block }), M.SIDESTEP_RIGHT).reason, /from where it was blocked/);
    assert.match(of(state({ block }), M.CLIMB).reason, /above where it was blocked/);
  });

  test('a catalog obstacle, another vehicle and low terrain refuse the side they are on', () => {
    const at = east(9);
    const catalog = [{ name: 'tower', latitude: at.latitude, longitude: at.longitude, radiusM: 2, heightM: 60 }];
    assert.match(of(state({ catalog }), M.SIDESTEP_RIGHT).reason, /tower/);
    assert.equal(of(state({ catalog }), M.SIDESTEP_LEFT).valid, true);
    const over = [{ ...catalog[0], heightM: 10 }];
    assert.equal(of(state({ catalog: over }), M.SIDESTEP_RIGHT).valid, true, 'flying over it');

    const others = [{ name: 'uav_2', path: [{ x: -12, y: -30, z: 0 }, { x: -12, y: 30, z: 0 }] }];
    assert.match(of(state({ others }), M.SIDESTEP_LEFT).reason, /uav_2/);
    assert.equal(of(state({ others }), M.SIDESTEP_RIGHT).valid, true);
    const above = [{ name: 'uav_3', path: [{ x: 0, y: 0, z: 12 }] }];
    assert.match(of(state({ others: above }), M.CLIMB).reason, /uav_3/);

    const terrain = { sidestep_left: { clearanceM: 3 }, sidestep_right: { reason: 'no data' } };
    assert.match(of(state({ terrain }), M.SIDESTEP_LEFT).reason, /over the terrain/);
    assert.equal(of(state({ terrain }), M.SIDESTEP_RIGHT).valid, true);
    assert.match(of(state({ terrain }), M.SIDESTEP_RIGHT).warnings.join(), /NOT checked/);
  });
});

test('bearings are clockwise from north, relative ones signed', () => {
  const to = courseTo(vehicle, east(-10), 0);
  assert.equal(Math.round(to.bearingDeg), 270);
  assert.equal(Math.round(to.relativeBearingDeg), -90);
});

test('lidar sectors: sensor y is left, the airframe is ignored, no return is null', () => {
  const xyz = new Float32Array([8, 0, 0, 0, 3, 0, 0, -6, 0, 0.1, 0, 0, 0, 0, 4]);
  assert.deepEqual(lidarSectors({ count: 5, xyz }), { down: null, front: 8, right: 6, back: null, left: 3, up: 4 });
});

test('a nav_msgs/Path is decoded, thinned and cached with its time', () => {
  const poses = Array.from({ length: 500 }, (_, i) => ({ pose: { position: { x: i, y: 0, z: 2 } } }));
  const msg = { header: { frame_id: 'map' }, poses };
  const patch = decodeMsg({ msg, deviceId: 1, type: 'planned_trajectory', msgType: 'nav_msgs/msg/Path' });
  assert.ok(patch.trajectory.points.length <= 101);
  assert.deepEqual(patch.trajectory.points.at(-1), [499, 0, 2]);
  const position = createDefaultPosition(1);
  applyPatch(position, patch, 1000);
  assert.equal(position.attributes.trajectory.at, 1000);
});

test('MoveRelative has limits, and normal use passes', () => {
  const command = resolveCommand(commandSchema, 'MoveRelative');
  assert.equal(validateAttributes(command, { dx: 10, dy: -5, dz: 2, dyaw: 270 }).ok, true);
  assert.equal(validateAttributes(command, { dx: 500 }).ok, false);
  assert.equal(validateAttributes(command, { dz: -100 }).ok, false);
  assert.equal(validateAttributes(command, {}).values.speed, undefined);
});
