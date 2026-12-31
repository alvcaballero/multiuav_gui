import { test, describe, before, after } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import express from 'express';
import sharp from 'sharp';
import { Sequelize } from 'sequelize';
import sequelize from '../../common/sequelize.js';
import { setupModels } from '../../schemas/database/index.js';
import { migrateMissionCoverage } from '../../common/migrations/missionCoverage.js';
import { createMissionRouter } from '../../routes/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import {
  captureRequired,
  photosOf,
  waypointStates,
  pendingOf,
  targetsOf,
  missionCoverageModel,
} from '../../models/mission/missionCoverage.js';
import { reachedTimes } from '../../models/mission/missionWpTracking.js';
import { normalizeMission, missionForTask } from '../../models/mission/taskGraph.js';
import { encodeMsg } from '../../models/msgEncode.js';
import { encodeMavlinkMission } from '../../models/mission/missionEncodeMavlink.js';
import { MAVLINK_MISSION } from '../../models/mission/missionSymbols.js';
import { getMetadata } from '../../models/ProcessFile.js';
import { FILE_STATUS } from '../../models/files.js';
import { TASK_STATUS as T } from '../../config/status.js';

// ~11 m of latitude per step: far apart for the default acceptance radius.
const at = (n) => [37 + n * 0.0001, -6, 20];
const shot = (n, extra = {}) => ({ type: 'inspection', pos: at(n), action: { photo: true }, ...extra });
const fly = (n, extra = {}) => ({ type: 'waypoint', pos: at(n), ...extra });
const photo = (n, extra = {}) => ({ lat: at(n)[0], lon: at(n)[1], takenAt: null, ...extra });
const states = (task, waypoints, photos = []) => waypointStates([{ task, waypoints }], { photos, radiusM: 2 })[0];
const summary = (list) => list.map((w) => [w.state, w.evidence]);
const time = (s) => new Date(Date.UTC(2026, 0, 1, 10, 0, s)).toISOString();

describe('captureRequired', () => {
  test('a photo, and every waypoint of a recording', () => {
    const wps = [fly(0), shot(1), { action: { video_start: true } }, fly(3), { action: { video_stop: true } }, fly(5)];
    assert.deepEqual(captureRequired(wps), [false, true, true, true, true, false]);
  });

  test('an inspection waypoint without a capture action still needs proof', () => {
    assert.deepEqual(captureRequired([{ type: 'inspection', pos: at(0) }, { type: 'transit', pos: at(1) }]), [true, false]);
  });
});

describe('waypointStates', () => {
  const task = { status: T.RUNNING, currentWp: 2 };

  test('reached is visited; captured only with a photo', () => {
    const wps = [fly(0), shot(1), shot(2)];
    assert.deepEqual(summary(states(task, wps)), [
      ['visited', null],
      ['visited', null],
      ['pending', null],
    ]);
    assert.deepEqual(summary(states(task, wps, [photo(1), photo(2)])), [
      ['visited', null],
      ['captured', 'position'],
      ['pending', null],
    ]);
  });

  test('waypoints at the same place make a photo ambiguous, unless the time tells them apart', () => {
    const wps = [shot(1), shot(1)];
    const flown = { status: T.COMPLETED, currentWp: 2, wpReachedAt: [time(0), time(30)] };
    assert.deepEqual(summary(states(flown, wps, [photo(1)])), [
      ['visited', null],
      ['visited', null],
    ]);
    assert.deepEqual(summary(states(flown, wps, [photo(1, { takenAt: Date.parse(time(31)) })])), [
      ['visited', null],
      ['captured', 'time'],
    ]);
    // one of them was skipped by a jump: it could be its photo
    const skipped = { ...flown, wpReachedAt: [null, time(30)] };
    assert.deepEqual(summary(states(skipped, wps, [photo(1, { takenAt: Date.parse(time(31)) })])), [
      ['visited', null],
      ['visited', null],
    ]);
  });

  test('a photo without position is matched by time, only when one waypoint fits', () => {
    const wps = [shot(1), shot(2)];
    const flown = { status: T.END, currentWp: 2, wpReachedAt: [time(0), time(30)] };
    const late = { lat: null, lon: null, takenAt: Date.parse(time(32)) };
    assert.deepEqual(summary(states(flown, wps, [late])), [
      ['visited', null],
      ['captured', 'time'],
    ]);
    const far = { lat: null, lon: null, takenAt: Date.parse(time(15)) };
    assert.deepEqual(summary(states(flown, wps, [far])), [
      ['visited', null],
      ['visited', null],
    ]);
  });

  test('a photo far from every waypoint proves nothing', () => {
    assert.deepEqual(summary(states({ status: T.END, currentWp: 1 }, [shot(1)], [photo(5)])), [['visited', null]]);
  });

  test('flown to the end by the device but not seen reached is unknown; a failed task leaves them pending', () => {
    const wps = [fly(0), shot(1)];
    assert.deepEqual(
      states({ status: T.COMPLETED, currentWp: 1 }, wps).map((w) => w.state),
      ['visited', 'unknown']
    );
    assert.deepEqual(
      states({ status: T.ERROR, currentWp: 1 }, wps).map((w) => w.state),
      ['visited', 'pending']
    );
    assert.deepEqual(
      states({ status: T.ERROR, currentWp: null }, wps).map((w) => w.state),
      ['unknown', 'unknown']
    );
  });

  test('tasks of one device share their photos', () => {
    const flown = { status: T.END, currentWp: 1 };
    const [first, second] = waypointStates(
      [
        { task: flown, waypoints: [shot(1)] },
        { task: flown, waypoints: [shot(2)] },
      ],
      { photos: [photo(1), photo(2)], radiusM: 2 }
    );
    assert.equal(first[0].state, 'captured');
    assert.equal(second[0].state, 'captured');
  });

  test('pendingOf keeps the unproven apart', () => {
    const wps = [fly(0), shot(1), shot(2), fly(3)];
    assert.deepEqual(pendingOf({ status: T.ERROR, currentWp: 3 }, wps, { photos: [photo(2)] }), {
      pending: [3],
      unproven: [1],
    });
  });
});

describe('targetsOf', () => {
  const wp = (target_id, state, captureRequired = false, index = 0) => ({ target_id, state, captureRequired, index });

  test('done, partial, pending and unknown', () => {
    const targets = targetsOf([
      {
        taskKey: 'T1',
        waypoints: [wp('a', 'captured', true), wp('b', 'visited'), wp('c', 'pending'), wp('d', 'visited', true)],
      },
      {
        taskKey: 'T2',
        waypoints: [wp('a', 'visited'), wp('b', 'pending'), wp('c', 'pending'), wp(undefined, 'pending')],
      },
    ]);
    assert.deepEqual(
      targets.map((t) => [t.target_id, t.state, t.done, t.total]),
      [
        ['a', 'done', 2, 2],
        ['b', 'partial', 1, 2],
        ['c', 'pending', 0, 2],
        ['d', 'unknown', 0, 1],
      ]
    );
  });
});

describe('photosOf', () => {
  const row = (extra = {}) => ({
    name: 'a.JPG',
    status: FILE_STATUS.COMPLETED,
    source: { type: 'all' },
    attributes: { latitude: 37, longitude: -6, capturedAt: time(10) },
    ...extra,
  });
  const flight = { since: time(0), until: time(100) };

  test('only processed images of this flight', () => {
    assert.equal(photosOf([row()], flight).length, 1);
    assert.equal(photosOf([row({ status: FILE_STATUS.DOWNLOAD })], flight).length, 0);
    assert.equal(photosOf([row({ name: 'a.MP4' })], flight).length, 0);
    const undated = { latitude: 37, longitude: -6 };
    assert.equal(photosOf([row({ attributes: undated })], flight).length, 0, 'it could be of an older flight');
    assert.equal(photosOf([row({ attributes: undated, source: { type: 'specific' } })], flight).length, 1);
    assert.equal(photosOf([row({ attributes: { ...undated, capturedAt: '2020-01-01T00:00:00Z' } })], flight).length, 0);
  });
});

describe('getMetadata capturedAt', () => {
  const read = async (exif) => {
    const dir = await fs.mkdtemp(path.join(os.tmpdir(), 'exif-'));
    const file = path.join(dir, 'a.jpg');
    await sharp({ create: { width: 4, height: 4, channels: 3, background: '#000' } })
      .withExif(exif)
      .jpeg()
      .toFile(file);
    try {
      return await getMetadata(file);
    } finally {
      await fs.rm(dir, { recursive: true });
    }
  };

  test('the camera time counts only with its offset', async () => {
    const dated = { DateTimeOriginal: '2026:01:01 12:00:00' };
    const { capturedAt } = await read({ IFD2: { ...dated, OffsetTimeOriginal: '+02:00' } });
    assert.equal(capturedAt, '2026-01-01T10:00:00.000Z');
    assert.equal((await read({ IFD2: dated })).capturedAt, undefined);
  });
});

describe('reachedTimes', () => {
  test('a jump marks the waypoints it went over null', () => {
    const now = new Date(time(5));
    assert.deepEqual(reachedTimes(null, 0, 1, now), [time(5)]);
    assert.deepEqual(reachedTimes([time(1)], 1, 4, now), [time(1), null, null, time(5)]);
    assert.deepEqual(reachedTimes(undefined, 2, 3, now), [null, null, time(5)]);
  });
});

describe('target_id never reaches the vehicle', () => {
  const mission = (target) => ({
    tasks: [
      {
        task_id: 'T1',
        device: 'u',
        params: { mode_landing: 2, mode_yaw: 3, mode_trace: 2, mode_gimbal: 0, idle_vel: 5, max_vel: 10 },
        wp: [
          { type: 'takeoff', pos: at(0), ...target },
          { pos: at(1), action: { photo: true, gimbal: -90 }, yaw: 10, speed: 4, ...target },
        ],
      },
    ],
  });
  const taskOf = (target, uav_type) => {
    const [task] = missionForTask(normalizeMission(mission(target)), 'T1').tasks;
    return { ...task, uav_type };
  };
  const target = { target_id: 'tower-77', tag: 'blade/tip' };
  const byMsg = (msgType, uavType) => [msgType, (t) => encodeMsg(msgType, taskOf(t, uavType))];

  const encoders = [
    byMsg('aerialcore_common/ConfigMission', 'dji_M210_noetic'),
    byMsg('muav_gcs_interfaces/srv/LoadMission', 'px4_ros2'),
    byMsg('psdk_interfaces/srv/InitWaypointV2Setting', 'dji_M300_PSDK'),
    ['MAVLink PX4', (t) => encodeMavlinkMission(taskOf(t, 'px4_mavlink'), MAVLINK_MISSION.PX4)],
    ['MAVLink ArduPilot', (t) => encodeMavlinkMission(taskOf(t, 'ardupilot_mavlink'), MAVLINK_MISSION.ARDUPILOT)],
  ];
  for (const [name, encode] of encoders) {
    test(name, () => {
      assert.equal(taskOf(target, 'x').wp[1].target_id, 'tower-77');
      const plain = JSON.stringify(encode({}));
      assert.ok(plain.length > 2);
      assert.equal(JSON.stringify(encode(target)), plain);
    });
  }
});

describe('old database', () => {
  test('gets the new columns before sync, and keeps its rows', async () => {
    const db = new Sequelize({
      dialect: 'sqlite',
      storage: ':memory:',
      logging: false,
      pool: { max: 1, idle: Infinity, maxUses: Infinity },
    });
    await db.query('CREATE TABLE `Mission` (`id` INTEGER PRIMARY KEY, `name` VARCHAR(255))');
    await db.query('CREATE TABLE `MissionTask` (`id` INTEGER PRIMARY KEY, `missionId` INTEGER)');
    await db.query("INSERT INTO `Mission` VALUES (1, 'old')");
    const logger = { info() {} };
    await migrateMissionCoverage(db, logger);
    await migrateMissionCoverage(db, logger);
    const columns = await db.getQueryInterface().describeTable('Mission');
    assert.ok(columns.parentMissionId && columns.relation);
    assert.ok((await db.getQueryInterface().describeTable('MissionTask')).wpReachedAt);
    const [rows] = await db.query('SELECT * FROM `Mission`');
    assert.deepEqual(rows, [{ id: 1, name: 'old', parentMissionId: null, relation: null }]);
    await db.close();
    setupModels(sequelize); // the model classes are shared: back to the server's database
  });
});

describe('coverage of a mission', () => {
  let server;
  let base;
  before(async () => {
    const app = express();
    app.use('/api/missions', createMissionRouter());
    server = app.listen(0, '127.0.0.1');
    await new Promise((resolve) => server.once('listening', resolve));
    base = `http://127.0.0.1:${server.address().port}/api/missions`;
  });
  after(() => server.close());

  const scenario = async (category) => {
    const device = await sequelize.models.Device.create({ name: `cov_${category}`, category, camera: [] });
    const plan = await missionPlanModel.create({
      tasks: [
        {
          task_id: 'T1',
          device: device.name,
          wp: [fly(0), shot(1, { target_id: 12 }), shot(2, { target_id: 'b' })],
        },
      ],
    });
    assert.equal(plan.missionData.tasks[0].wp[1].target_id, '12', 'stored as a string');
    const mission = await missionModel.createMission({ planId: plan.id, uav: [device.id] });
    const task = await missionModel.createTask({
      missionId: mission.id,
      deviceId: device.id,
      taskKey: 'T1',
      status: T.END,
      currentWp: 2,
      totalWp: 3,
      wpReachedAt: [time(0), time(10)],
      initTime: new Date(time(0)),
    });
    await sequelize.models.File.create({
      name: 'a.jpg',
      missionId: mission.id,
      taskId: task.id,
      deviceId: device.id,
      status: FILE_STATUS.COMPLETED,
      source: { type: 'specific' },
      date: new Date(),
      attributes: { latitude: at(1)[0], longitude: at(1)[1] },
    });
    return { mission, task };
  };

  test('reads plan, tasks and files; GET /:id/coverage answers it', async () => {
    const { mission, task } = await scenario('px4_ros2');
    const link = { parentMissionId: mission.id, relation: 'relief' };
    const relief = await missionModel.createMission({ planId: mission.planId, ...link });

    const body = await (await fetch(`${base}/${mission.id}/coverage`)).json();
    assert.equal(body.missionId, mission.id);
    const [covered] = body.tasks;
    assert.equal(covered.evidenceChannel, 'files');
    assert.deepEqual(summary(covered.waypoints), [
      ['visited', null],
      ['captured', 'position'],
      ['unknown', null],
    ]);
    assert.deepEqual([covered.pending, covered.unproven], [[2], []]);
    assert.deepEqual(
      body.targets.map((t) => [t.target_id, t.state]),
      [
        ['12', 'done'],
        ['b', 'unknown'],
      ]
    );
    assert.deepEqual(await missionCoverageModel.ofTask(task.id), covered);

    const child = await (await fetch(`${base}?id=${relief.id}`)).json();
    assert.deepEqual([child.parentMissionId, child.relation], [mission.id, 'relief']);
  });

  test('a device without file download has no evidence channel', async () => {
    const { mission } = await scenario('px4_mavlink');
    const [covered] = (await missionCoverageModel.ofMission(mission.id)).tasks;
    assert.equal(covered.evidenceChannel, null);
  });

  test('unknown mission is 404, and the fixed GET paths are not shadowed', async () => {
    assert.equal((await fetch(`${base}/999999/coverage`)).status, 404);
    assert.ok(Array.isArray(await (await fetch(`${base}/plans`)).json()));
  });
});
