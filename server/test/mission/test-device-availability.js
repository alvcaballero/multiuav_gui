import { test, describe, before, beforeEach, mock } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import sequelize from '../../common/sequelize.js';
import { availabilityOf, availabilityOfAll } from '../../models/mission/deviceAvailability.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { requestPlanningModel } from '../../models/mission/requestPlanning.js';
import { positionsModel } from '../../models/positions/positions.js';
import { devicesController } from '../../controllers/devices.js';
import { planningController } from '../../controllers/planning.js';
import { createDevicesRouter } from '../../routes/devices.js';
import { BUILTIN_MANIFEST } from '../../models/planners/builtin/nearestNeighbor.js';
import { ARM_STATE, DEVICE_STATUS, FLIGHT_PHASE, MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

// Who can be given a new mission, and why not. State machines are faked: `actors` is what is still running.

let actors = [];
missionSMModel.actorsInFlight = () => actors;
const attributes = new Map(); // deviceId -> position attributes
const places = new Map(); // deviceId -> { latitude, longitude }
positionsModel.getByDeviceId = (id) =>
  attributes.has(id) || places.has(id) ? { ...places.get(id), attributes: attributes.get(id) ?? {} } : undefined;

let n = 0;
let device;
const newDevice = async () => {
  const row = await sequelize.models.Device.create({ name: `uav_${++n}`, category: 'px4_ros2', camera: [] });
  return { id: row.id, name: row.name, status: DEVICE_STATUS.ONLINE };
};
let planId;
/** A mission in `status` with one task of the device in `taskStatus`. */
const mission = async (status, taskStatus, deviceId = device.id) => {
  const { id: missionId } = await sequelize.models.Mission.create({ name: 'm', planId, status });
  const task = await sequelize.models.MissionTask.create({ missionId, deviceId, taskKey: 'T1', status: taskStatus });
  return { missionId, taskId: task.id };
};
const flying = () => attributes.set(device.id, { armState: ARM_STATE.ARMED });

before(async () => {
  planId = (await sequelize.models.MissionPlan.create({ missionData: {} })).id;
});
beforeEach(async () => {
  actors = [];
  attributes.clear();
  device = await newDevice();
});

const free = { free: true, reason: null, missionId: null, message: null };
const why = async (options) => {
  const { reason, missionId } = await availabilityOf(device, options);
  return [reason, missionId];
};

describe('device availability', () => {
  test('a device with nothing on it is free, also once its missions are over', async () => {
    assert.deepEqual(await availabilityOf(device), free);
    await mission(M.CANCELLED, T.LOADED);
    await mission(M.ERROR, T.INIT);
    await mission(M.RUNNING, T.COMPLETED);
    assert.deepEqual(await availabilityOf(device), free);
  });

  test('offline wins over everything', async () => {
    await mission(M.RUNNING, T.RUNNING);
    device.status = DEVICE_STATUS.OFFLINE;
    assert.deepEqual(await why(), ['offline', null]);
  });

  test('a loaded mission, dependents included, holds it', async () => {
    const { missionId } = await mission(M.INIT, T.INIT);
    assert.deepEqual(await why(), ['loaded', missionId]);
  });

  test('a running mission holds it over a loaded one', async () => {
    await mission(M.INIT, T.LOADED);
    const { missionId } = await mission(M.RUNNING, T.INIT);
    assert.deepEqual(await why(), ['mission', missionId]);
  });

  test('a machine past its last waypoint is returning; any other machine is a mission', async () => {
    const landing = await mission(M.COMPLETED, T.COMPLETED);
    actors = [{ ...landing, deviceId: device.id }];
    assert.deepEqual(await why(), ['returning', landing.missionId]);

    const stopping = await mission(M.ERROR, T.ERROR);
    actors = [{ ...stopping, deviceId: device.id }];
    assert.deepEqual(await why(), ['mission', stopping.missionId]);
  });

  test('armed or in the air with nothing of the GCS is flying', async () => {
    flying();
    assert.deepEqual(await why(), ['flying', null]);
    attributes.set(device.id, { flightPhase: FLIGHT_PHASE.IN_AIR });
    assert.deepEqual(await why(), ['flying', null]);
  });

  test('the mission being commanded does not make its own devices busy', async () => {
    const own = await mission(M.INIT, T.LOADED);
    actors = [{ ...own, deviceId: device.id }];
    assert.deepEqual(await availabilityOf(device, { ignoreMissionId: own.missionId }), free);
    flying();
    assert.deepEqual(await why({ ignoreMissionId: own.missionId }), ['flying', null]);
  });

  test('a list gives each device its own answer', async () => {
    const other = await newDevice();
    const { missionId } = await mission(M.INIT, T.LOADED, other.id);
    const answers = await availabilityOfAll([device, other]);
    assert.deepEqual(answers.get(device.id), free);
    assert.equal(answers.get(other.id).missionId, missionId);
    assert.match(answers.get(other.id).message, new RegExp(`${other.name} has mission ${missionId} loaded`));
  });

  test('GET /api/devices says it of each device', async () => {
    const { missionId } = await mission(M.INIT, T.LOADED);
    const app = express();
    app.use('/api/devices', createDevicesRouter());
    const server = app.listen(0, '127.0.0.1');
    await new Promise((resolve) => server.once('listening', resolve));
    try {
      const url = `http://127.0.0.1:${server.address().port}/api/devices?id=${device.id}`;
      const [answer] = await (await fetch(url)).json();
      assert.deepEqual(
        [answer.availability.free, answer.availability.reason, answer.availability.missionId],
        [false, 'loaded', missionId]
      );
    } finally {
      server.close();
    }
  });

  test('the planner is only given the free devices', async () => {
    const busy = await newDevice();
    const inAir = await newDevice();
    const x500 = { category: 'px4_ros2', deviceModel: 'x500', attributes: {} };
    const fleet = [device, busy, inAir].map((d) => ({ ...d, ...x500 }));
    mock.method(devicesController, 'getAllDevices', async () => fleet);
    await mission(M.INIT, T.LOADED, busy.id);
    attributes.set(inAir.id, { armState: ARM_STATE.ARMED });
    const request = await requestPlanningModel.buildPlannerRequest({
      id: 1,
      locations: [],
      meteo: [],
      missionType: planningController.getMissionType(4),
      planner: { id: 'fake', manifest: BUILTIN_MANIFEST },
      assignments: fleet.map((d) => ({ devices: { id: d.id }, base: { id: 1, latitude: 37.4, longitude: -6 } })),
    });
    const planned = request.devices.map((d) => d.id);
    assert.deepEqual(planned, [device.name]);
    mock.restoreAll();
  });

  test('the planner is told where a device takes off now, only when that is at its base', async () => {
    mock.method(devicesController, 'getAllDevices', async () => [
      { ...device, category: 'px4_ros2', deviceModel: 'x500', attributes: {} },
    ]);
    const startWith = async (place, later = false) => {
      if (place) places.set(device.id, place);
      else places.delete(device.id);
      const request = await requestPlanningModel.buildPlannerRequest({
        id: 1,
        locations: [],
        meteo: [],
        missionType: planningController.getMissionType(4),
        planner: { id: 'fake', manifest: BUILTIN_MANIFEST },
        assignments: [{ devices: { id: device.id }, base: { id: 1, latitude: 37.4, longitude: -6 } }],
        later,
      });
      return request.devices[0].start;
    };
    const near = { latitude: 37.4002, longitude: -6 }; // 22 m
    assert.deepEqual(await startWith(near), near);
    assert.equal(await startWith(near, true), undefined, 'a mission with a date leaves from the base');
    assert.equal(await startWith({ latitude: 37.41, longitude: -6 }), undefined, '1.1 km away: the preflight says it');
    assert.equal(await startWith({ latitude: 0, longitude: 0 }), undefined, 'no fix');
    assert.equal(await startWith(null), undefined);
    places.clear();
    mock.restoreAll();
  });

  test('a speed above what the device may fly goes to the planner limited to it', async () => {
    mock.method(devicesController, 'getAllDevices', async () => [
      {
        ...device,
        category: 'px4_ros2',
        deviceModel: 'x500',
        attributes: { capabilities: { gimbal: true, camera: true } },
      },
    ]);
    const request = await requestPlanningModel.buildPlannerRequest({
      id: 1,
      locations: [],
      meteo: [],
      missionType: planningController.getMissionType(1),
      planner: { id: 'fake', manifest: { cases: [{ case: 1 }], requirements: {} } },
      assignments: [
        {
          devices: { id: device.id },
          base: { id: 1, latitude: 37.4, longitude: -6 },
          settings: { inspection_speed: 7 },
        },
      ],
      later: true,
    });
    const { settings } = request.devices[0];
    assert.equal(settings.navigation_speed, 12, 'the default of the mission type is 15');
    assert.equal(settings.inspection_speed, 7);
    mock.restoreAll();
  });
});
