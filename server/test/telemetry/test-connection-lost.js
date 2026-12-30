import { test, describe, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import sequelize, { Op } from '../../common/sequelize.js';
import { deviceHealthMonitor } from '../../models/devices.js';
import { telemetryWatchdog } from '../../models/inspect/telemetryWatchdog.js';
import { positionsController } from '../../controllers/positions.js';
import { eventsController } from '../../controllers/events.js';
import { DEVICE_STATUS } from '../../config/status.js';

// `connection_lost`: raised ONCE when a device goes from ONLINE to OFFLINE, by its position timeout
// (`_checkDeviceOnline`) or by its transport's last will (`setPresence`). An already OFFLINE device is
// not news on every tick. The Device table is replaced by a fake: no database is opened.

const emitted = [];
eventsController.addEvent = (event) => {
  emitted.push(event);
};

let rows;
let updates;

// Just enough of the Sequelize model for what the monitor calls. `where.status` is `{ [Op.ne]: 'offline' }`
// in `_checkDeviceOnline`; the fake applies it, plus the id filter, on the rows it holds.
const fakeDevice = {
  async findAll({ where }) {
    // Copies, like Sequelize's instances: a later `update` must not change what was already read.
    if (where.id) {
      const ids = Array.isArray(where.id) ? where.id : (where.id[Op.in] ?? [where.id]);
      return rows.filter((r) => ids.includes(r.id) && where.deletedAt === null).map((r) => ({ ...r }));
    }
    return rows
      .filter((r) => r.status !== DEVICE_STATUS.OFFLINE && r.timedOut && where.deletedAt === null)
      .map((r) => ({ ...r }));
  },
  async findOne({ where }) {
    const row = rows.find((r) => r.id === where.id);
    return row ? { ...row } : null;
  },
  async update(values, { where }) {
    updates.push({ values, where });
    const ids = Array.isArray(where.id) ? where.id : [where.id];
    for (const row of rows) if (ids.includes(row.id)) Object.assign(row, values);
  },
};

beforeEach(() => {
  emitted.length = 0;
  updates = [];
  rows = [];
  sequelize.models.Device = fakeDevice;
});

describe('connection_lost', () => {
  test('a timed-out ONLINE device raises one event and goes OFFLINE', async () => {
    rows = [{ id: 1, name: 'uav_1', status: DEVICE_STATUS.ONLINE, timedOut: true }];
    await deviceHealthMonitor._checkDeviceOnline();
    assert.equal(emitted.length, 1);
    assert.equal(emitted[0].type, 'connection_lost');
    assert.equal(emitted[0].deviceId, 1);
    assert.match(emitted[0].attributes.message, /uav_1: connection lost/);
    assert.equal(rows[0].status, DEVICE_STATUS.OFFLINE);
  });

  test('the next tick says nothing: the device is already OFFLINE', async () => {
    rows = [{ id: 1, name: 'uav_1', status: DEVICE_STATUS.ONLINE, timedOut: true }];
    await deviceHealthMonitor._checkDeviceOnline();
    await deviceHealthMonitor._checkDeviceOnline();
    assert.equal(emitted.length, 1);
  });

  test('a device that was never ONLINE raises nothing', async () => {
    rows = [{ id: 2, name: 'uav_2', status: DEVICE_STATUS.OFFLINE, timedOut: true }];
    await deviceHealthMonitor._checkDeviceOnline();
    assert.equal(emitted.length, 0);
    assert.equal(updates.length, 0);
  });

  test('only the devices that timed out are touched', async () => {
    rows = [
      { id: 1, name: 'uav_1', status: DEVICE_STATUS.ONLINE, timedOut: true },
      { id: 2, name: 'uav_2', status: DEVICE_STATUS.ONLINE, timedOut: false },
    ];
    await deviceHealthMonitor._checkDeviceOnline();
    assert.deepEqual(emitted.map((e) => e.deviceId), [1]);
    assert.equal(rows[1].status, DEVICE_STATUS.ONLINE);
  });

  test('the last will of an ONLINE device raises the event; a repeat does not', async () => {
    rows = [{ id: 3, name: 'uav_3', status: DEVICE_STATUS.ONLINE }];
    await deviceHealthMonitor.setPresence(3, false);
    assert.equal(emitted.length, 1);
    assert.equal(emitted[0].deviceId, 3);
    await deviceHealthMonitor.setPresence(3, false);
    assert.equal(emitted.length, 1);
  });

  test('"online" lifts the hold and raises nothing', async () => {
    rows = [{ id: 4, name: 'uav_4', status: DEVICE_STATUS.OFFLINE }];
    await deviceHealthMonitor.setPresence(4, true);
    assert.equal(emitted.length, 0);
  });

  test('a device left ONLINE from before startup goes OFFLINE silently without connection_lost', async () => {
    const beforeStart = new Date(deviceHealthMonitor._startedAt - 60_000).toISOString();
    const afterStart = new Date(deviceHealthMonitor._startedAt + 1_000).toISOString();
    rows = [
      { id: 10, name: 'stale_uav', status: DEVICE_STATUS.ONLINE, lastUpdate: beforeStart, timedOut: true },
      { id: 11, name: 'live_uav', status: DEVICE_STATUS.ONLINE, lastUpdate: afterStart, timedOut: true },
    ];
    await deviceHealthMonitor._checkDeviceOnline();
    assert.equal(rows[0].status, DEVICE_STATUS.OFFLINE);
    assert.equal(rows[1].status, DEVICE_STATUS.OFFLINE);
    assert.deepEqual(
      emitted.map((e) => e.deviceId),
      [11]
    );
  });

  test('non-GPS telemetry activity marks a lost device ONLINE again and emits connection_restored', async () => {
    rows = [{ id: 25, name: 'uav_bvlos', status: DEVICE_STATUS.ONLINE, timedOut: true }];
    await deviceHealthMonitor.setPresence(25, false, Date.now() - 1000);
    assert.equal(rows[0].status, DEVICE_STATUS.OFFLINE);
    assert.equal(emitted.at(-1).type, 'connection_lost');

    const origPositions = positionsController.getLastPositions;
    const origTx = sequelize.transaction;
    positionsController.getLastPositions = async () => [];
    sequelize.transaction = async () => ({ commit: async () => {}, rollback: async () => {} });
    try {
      telemetryWatchdog.record(25, 'vehicle_status', Date.now());
      await deviceHealthMonitor._updateDeviceTime();
      assert.equal(rows[0].status, DEVICE_STATUS.ONLINE);
      assert.equal(emitted.at(-1).type, 'connection_restored');
      assert.equal(emitted.at(-1).deviceId, 25);
    } finally {
      positionsController.getLastPositions = origPositions;
      sequelize.transaction = origTx;
    }
  });
});
