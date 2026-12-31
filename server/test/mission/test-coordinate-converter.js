import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { devicesController } from '../../controllers/devices.js';
import { positionsController } from '../../controllers/positions.js';
import { elementItemsModel } from '../../models/markers/elementItems.js';
import { categoryModel } from '../../models/category.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { leanMissionProfile } from '../../models/planners/plannerSupport.js';
import {
  convertMissionBriefingToXYZ,
  convertMissionXYZToLatLong,
  devicesOutOfRange,
  outOfRangeMessage,
  devicesOutOfReach,
  outOfReachMessage,
} from '../../models/mission/coordinateConverter.js';

const origin = { lat: 37.4, lng: -6.0, alt: 0 };

describe('convertMissionXYZToLatLong', () => {
  test('converts the wp of a tasks[] mission and keeps every other field', () => {
    const task = {
      task_id: 'T2',
      device: 'uav_1',
      action: 'INSPECT',
      depends_on: ['T1'],
      params: { max_vel: 5, mode_gimbal: 1 },
      uav_type: 'px4',
      wp: [{ type: 'inspection', pos: [0, 0, 30], yaw: 90, gimbal: -45, speed: 3, target_id: 7, zone: 'tip' }],
    };
    const out = convertMissionXYZToLatLong({ version: '4', name: 'm', global_origin: origin, tasks: [task] });

    assert.equal(out.global_origin, undefined);
    const [converted] = out.tasks;
    assert.deepEqual(converted.wp[0].pos, [origin.lat, origin.lng, 30]);
    const { wp: _wp, ...taskFields } = converted;
    const { wp: _src, ...srcFields } = task;
    assert.deepEqual(taskFields, srcFields);
    const { pos: _pos, ...wpFields } = converted.wp[0];
    const { pos: _srcPos, ...srcWpFields } = task.wp[0];
    assert.deepEqual(wpFields, srcWpFields);
  });

  test('still converts legacy route[]', () => {
    const out = convertMissionXYZToLatLong({ global_origin: origin, route: [{ uav: 'uav_1', wp: [{ pos: [0, 0, 10] }] }] });
    assert.deepEqual(out.route[0].wp[0].pos, [origin.lat, origin.lng, 10]);
  });

  // calculateLocalOrigin gives alt 0, so z is the height over the takeoff point: relative, the
  // default. Marking it AMSL would send a 10 m plan to 10 m above SEA LEVEL over MAVLink.
  test('z stays the height over the takeoff point, relative: no altitude_ref mark', () => {
    const out = convertMissionXYZToLatLong({ global_origin: origin, route: [{ uav: 'uav_1', wp: [{ pos: [0, 0, 10] }] }] });
    assert.equal(out.route[0].wp[0].pos[2], 10);
    assert.ok(!('altitude_ref' in out.route[0]));
  });
});

describe('convertMissionBriefingToXYZ (convert/geodetic-to-xyz)', () => {
  test('each device carries the missionProfile the planners are sent', async (t) => {
    const device = { id: 7, name: 'm300_1', category: 'dji_M300_PSDK', deviceModel: 'dji_M300', attributes: {} };
    const item = { id: 1, groupId: 1, name: 'A1', latitude: origin.lat, longitude: origin.lng, altitude: 0 };
    t.mock.method(devicesController, 'getByName', async () => device);
    t.mock.method(positionsController, 'getByDeviceId', () => ({ latitude: origin.lat, longitude: origin.lng }));
    t.mock.method(elementItemsModel, 'getByIds', async () => [{ ...item, groupId: null }]);
    t.mock.method(elementItemsModel, 'getAllInBounds', async () => []);

    const { devices } = await convertMissionBriefingToXYZ({ selected_devices: [{ id: 7, name: 'm300_1' }], targets: [1] });
    const expected = leanMissionProfile(
      categoryModel.missionProfile(device.category, deviceModelsModel.missionRestrictionOf(device))
    );
    assert.deepEqual(devices[0].missionProfile, expected);
    assert.equal(devices[0].missionProfile.waypointParams.speed.max, 15);
  });
});

describe('devicesOutOfRange (the 10 km rule of convert/geodetic-to-xyz)', () => {
  const targets = [
    { name: 'A1', position: { x: 0, y: 0 } },
    { name: 'A3', position: { x: 2000, y: 0 } },
  ];
  const devices = [
    { id: 1, name: 'uav_near', location: { x: 500, y: 0 } },
    { id: 2, name: 'uav_far', location: { x: 14000, y: 0 } },
    { id: 3, name: 'uav_edge', location: { x: 12000, y: 0 } },
  ];

  test('names every far device with its distance to its NEAREST target, in the order given', () => {
    const far = devicesOutOfRange(devices, targets);
    assert.deepEqual(
      far.map(({ device, nearestTarget, nearestTargetDistanceM }) => [device.name, nearestTarget.name, nearestTargetDistanceM]),
      [['uav_far', 'A3', 12000]]
    );
    const message = outOfRangeMessage(far, devices.length);
    assert.match(message, /^1 of 3 devices are too far/);
    assert.match(message, /maximum allowed is 10 km/);
    assert.match(message, /- "uav_far" \(id=2\): 12\.00 km from its nearest target "A3"/);
    assert.doesNotMatch(message, /uav_near|uav_edge/);
  });

  test('exactly at the limit is in range', () => {
    assert.deepEqual(devicesOutOfRange(devices, targets, 12000).map(({ device }) => device.name), []);
  });
});

describe('devicesOutOfReach (T19: to the nearest target and back on the battery of now)', () => {
  const targets = [{ name: 'A3', position: { x: 0, y: 0 } }];
  // 40 min nominal (no flight_time_min), 5 m/s (no mission speed): 32 min at 100 %, i.e. 4800 m each way
  const at = (x, extra = {}) => ({ id: x, name: `uav_${x}`, location: { x, y: 0 }, ...extra });

  test('no model numbers and no reading: 40 min nominal, 5 m/s, 100 %', () => {
    assert.deepEqual(devicesOutOfReach([at(4800), at(4900)], targets).map(({ device }) => device.name), ['uav_4900']);
  });

  test('the battery it has NOW counts, and the message says a full one would do', () => {
    const [low] = devicesOutOfReach([at(3000, { batteryLevel: 50 })], targets); // 16 min, needs 20
    assert.equal(low.device.name, 'uav_3000');
    const message = outOfReachMessage([low], 2);
    assert.match(message, /^1 of 2 devices cannot reach the targets and come back on their current battery \(20% kept/);
    assert.match(message, /"uav_3000" \(id=3000\): 3\.00 km from "A3", the round trip alone takes ~20 min at 5 m\/s/);
    assert.match(message, /its battery \(50%\) gives ~16 min \(with a full battery it would have ~32 min: change it\)/);
  });

  test("the model's flight time and its TRANSIT speed (navigation) are used, not the inspection one", () => {
    const battery = { flight_time_min: 30 }; // 24 min
    const fast = at(9000, { vehicle: { battery, speeds: { navigation: 15, mission: 5 } } }); // needs 20 min
    const slow = at(9000, { vehicle: { battery, speeds: { navigation: 10, mission: 5 } } }); // needs 30
    const onlyMission = at(9000, { vehicle: { battery, speeds: { mission: 15 } } }); // no navigation: mission, 20
    assert.deepEqual(devicesOutOfReach([fast, slow, onlyMission], targets).map(({ device }) => device), [slow]);
    const [r] = devicesOutOfReach([slow], targets);
    assert.match(outOfReachMessage([r], 1), /at 10 m\/s/);
    assert.doesNotMatch(outOfReachMessage([r], 1), /full battery/); // already full: changing it does not help
  });
});

describe('convertMissionXYZToLatLong: waypoint identity', () => {
  test('target_id and tag come through', () => {
    const task = { task_id: 'T1', device: 'u', wp: [{ pos: [0, 0, 10], target_id: 'A3', tag: 'tower/base' }] };
    const [converted] = convertMissionXYZToLatLong({ global_origin: origin, tasks: [task] }).tasks;
    assert.deepEqual([converted.wp[0].target_id, converted.wp[0].tag], ['A3', 'tower/base']);
  });
});
