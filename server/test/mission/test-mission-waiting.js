import { test, describe, before, after, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import sequelize from '../../common/sequelize.js';
import { createMissionRouter } from '../../routes/mission.js';
import { missionModel } from '../../models/mission/mission.js';
import { missionPlanModel } from '../../models/mission/missionPlan.js';
import { missionScheduler } from '../../models/mission/missionScheduler.js';
import { missionSMModel } from '../../models/mission/missionSM.js';
import { positionsModel } from '../../models/positions/positions.js';
import { commandsController } from '../../controllers/commands.js';
import { eventsController } from '../../controllers/events.js';
import { CommandType } from '../../config/commandTypes.js';
import { MISSION_WAIT_TTL_MS, BATTERY_MIN_TAKEOFF_PERCENT } from '../../config/config.js';
import { ARM_STATE, DEVICE_STATUS, MISSION_STATUS as M, TASK_STATUS as T } from '../../config/status.js';

// A loaded mission waiting for its command, over HTTP. Only the link to the vehicle and the state machines are fake.

let cmds = [];
commandsController.sendCommandDevice = async ({ deviceId, type }) => {
  cmds.push({ deviceId, type });
  return { state: 'success', msg: 'stub' };
};
missionSMModel.createActorMission = () => true;
const positions = new Map();
positionsModel.getByDeviceId = (id) => positions.get(id);
const events = [];
eventsController.addEvent = async (event) => events.push(event);

const HOME = [37.4, -6];
const here = (attributes = {}) => ({ latitude: HOME[0], longitude: HOME[1], attributes });
const wp = [{ type: 'takeoff', pos: [...HOME, 10] }];

let n = 0;
let uav, planId;
const newDevice = async () => {
  const row = await sequelize.models.Device.create({
    name: `uav_${++n}`,
    category: 'px4_ros2',
    status: DEVICE_STATUS.ONLINE,
    camera: [],
  });
  positions.set(row.id, here());
  return { id: row.id, name: row.name };
};
const planOf = async (...devices) => {
  const tasks = devices.map((d, i) => ({ task_id: `T${i + 1}`, device: d.name, depends_on: [], params: {}, wp }));
  return (await missionPlanModel.create({ tasks })).id;
};

let server, base;
before(async () => {
  const app = express();
  app.use(express.json());
  app.use('/api/missions', createMissionRouter());
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}/api/missions`;
});
after(() => server.close());
beforeEach(async () => {
  positions.clear();
  uav = await newDevice();
  planId = await planOf(uav);
  cmds = [];
  events.length = 0;
});

const post = async (path, body = {}) => {
  const res = await fetch(`${base}${path}`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  });
  return { status: res.status, body: await res.json().catch(() => null) };
};
const load = async (id = planId, query = '', body = {}) => post(`/plans/${id}/load${query}`, body);
const loaded = async () => (await load()).body.missionId;
const row = (id) => missionModel.getMissionValue(id);
const taskStatuses = async (missionId) => (await missionModel.getTasks({ missionId })).map((t) => t.status);
const commandsSent = () => cmds.filter((c) => c.type === CommandType.COMMAND_MISSION).length;

describe('a loaded mission', () => {
  test('waits with a deadline, and the command takes it off', async () => {
    const before = Date.now();
    const id = await loaded();
    const waiting = await row(id);
    assert.equal(waiting.status, M.INIT);
    assert.ok(waiting.expiresAt.getTime() >= before + MISSION_WAIT_TTL_MS);
    assert.equal(waiting.allowLowBattery, false);

    const { status, body } = await post(`/${id}/command`);
    assert.equal(status, 200);
    assert.equal(body.missionId, id);
    assert.equal(body.results[0].state, 'success');
    const flying = await row(id);
    assert.deepEqual([flying.status, flying.expiresAt], [M.RUNNING, null]);

    for (const action of ['command', 'cancel', 'extend']) {
      const again = await post(`/${id}/${action}`);
      assert.deepEqual([again.status, again.body.code], [409, 'NOT_WAITING'], action);
    }
    assert.equal(commandsSent(), 1);
    assert.equal((await row(id)).status, M.RUNNING);
  });

  test('an unknown mission or plan is a 404, and the old endpoints are gone', async () => {
    for (const path of ['/999999/command', '/999999/cancel', '/999999/extend', '/abc/cancel', '/plans/999999/load']) {
      assert.equal((await post(path)).status, 404, path);
    }
    assert.equal((await post('/load', { planId })).status, 404);
    assert.equal((await post('/command', { missionId: 1 })).status, 404);
  });

  test('cancelled, it frees its device and cannot be commanded', async () => {
    const id = await loaded();
    const { status, body } = await post(`/${id}/cancel`);
    assert.equal(status, 200);
    assert.deepEqual([body.id, body.status, body.expiresAt], [id, M.CANCELLED, null]);
    assert.deepEqual(await taskStatuses(id), [T.CANCELLED]);
    assert.equal((await post(`/${id}/command`)).body.code, 'NOT_WAITING');
    assert.equal(commandsSent(), 0);
    assert.equal((await load()).status, 200);
  });

  test('cancel and command at once: one of them wins, never both', async () => {
    const orders = [
      ['cancel', 'command'],
      ['command', 'cancel'],
    ];
    for (const order of orders) {
      cmds = [];
      const id = (await load(planId)).body.missionId;
      const answers = await Promise.all(order.map((action) => post(`/${id}/${action}`)));
      assert.deepEqual(answers.map((a) => a.status).sort(), [200, 409]);
      const flew = commandsSent() > 0;
      assert.equal((await row(id)).status, flew ? M.RUNNING : M.CANCELLED);
      await missionModel.editMission({ id, status: M.ERROR });
    }
  });

  test('extend gives it a whole new wait', async () => {
    const id = await loaded();
    await sequelize.models.Mission.update({ expiresAt: new Date(Date.now() + 1000) }, { where: { id } });
    const { status, body } = await post(`/${id}/extend`);
    assert.equal(status, 200);
    assert.ok(new Date(body.expiresAt).getTime() > Date.now() + MISSION_WAIT_TTL_MS - 5000);
  });

  test('the clock warns once five minutes before, and again after an extend', async () => {
    const id = await loaded();
    const deadline = (await row(id)).expiresAt.getTime();
    const mine = () => events.filter((e) => e.missionId === id);
    await missionScheduler.tick(new Date(deadline - 6 * 60000));
    assert.equal(mine().length, 0);
    await missionScheduler.tick(new Date(deadline - 4 * 60000));
    await missionScheduler.tick(new Date(deadline - 3 * 60000));
    assert.equal(mine().length, 1);
    assert.equal(mine()[0].type, 'warning');

    await post(`/${id}/extend`);
    await missionScheduler.tick(new Date((await row(id)).expiresAt.getTime() - 60000));
    assert.equal(mine().length, 2);
  });

  test('past its deadline the clock cancels it, and then it cannot be commanded', async () => {
    const id = await loaded();
    await missionScheduler.tick(new Date((await row(id)).expiresAt.getTime() + 1));
    const expired = await row(id);
    assert.equal(expired.status, M.CANCELLED);
    assert.match(expired.errorMessage, /ran out/);
    assert.deepEqual(await taskStatuses(id), [T.CANCELLED]);
    assert.equal(events.filter((e) => e.missionId === id && e.type === 'warning').length, 1);
    assert.equal((await post(`/${id}/command`)).status, 409);
    assert.equal(commandsSent(), 0);
  });

  test('a command after the deadline is refused even before the clock ticks', async () => {
    for (const action of ['command', 'extend']) {
      const id = (await load()).body.missionId;
      await sequelize.models.Mission.update({ expiresAt: new Date(Date.now() - 1) }, { where: { id } });
      const answer = await post(`/${id}/${action}`);
      assert.deepEqual([answer.status, answer.body.code], [409, 'NOT_WAITING'], action);
      assert.equal((await row(id)).status, M.CANCELLED);
    }
    assert.equal(commandsSent(), 0);
  });

  test('a device that took off, went offline or moved away since the load refuses the command; it stays waiting', async () => {
    const id = await loaded();
    const refusedWith = async (code) => {
      const { status, body } = await post(`/${id}/command`);
      assert.deepEqual([status, body.code, body.problems.map((p) => p.code)], [409, 'PREFLIGHT', [code]]);
      assert.equal((await row(id)).status, M.INIT);
    };
    positions.set(uav.id, here({ armState: ARM_STATE.ARMED }));
    await refusedWith('busy');
    positions.set(uav.id, { latitude: 37.41, longitude: -6, attributes: {} });
    await refusedWith('far');
    positions.set(uav.id, here());
    await sequelize.models.Device.update({ status: DEVICE_STATUS.OFFLINE }, { where: { id: uav.id } });
    await refusedWith('offline');
    assert.equal(commandsSent(), 0);

    await sequelize.models.Device.update({ status: DEVICE_STATUS.ONLINE }, { where: { id: uav.id } });
    assert.equal((await post(`/${id}/command`)).status, 200);
  });

  test('a root that failed to load does not hold back the command of the others', async () => {
    const other = await newDevice();
    const both = await planOf(uav, other);
    const send = commandsController.sendCommandDevice;
    commandsController.sendCommandDevice = async (command) =>
      command.deviceId === other.id ? { state: 'error', msg: 'stub' } : send(command);
    let id;
    try {
      id = (await load(both)).body.missionId;
    } finally {
      commandsController.sendCommandDevice = send;
    }
    await sequelize.models.Device.update({ status: DEVICE_STATUS.OFFLINE }, { where: { id: other.id } });
    assert.equal((await post(`/${id}/command`)).status, 200);
  });

  test('is replaced by another load only with replaceLoaded', async () => {
    const first = await loaded();
    const refused = await load();
    assert.deepEqual([refused.status, refused.body.code], [409, 'LOADED_MISSION']);
    assert.equal(refused.body.problems[0].missionId, first);
    assert.equal((await row(first)).status, M.INIT);

    const second = await load(planId, '', { replaceLoaded: true });
    assert.equal(second.status, 200);
    assert.equal((await row(first)).status, M.CANCELLED);
    assert.equal((await row(second.body.missionId)).status, M.INIT);
  });

  test('two loads at once leave one loaded mission', async () => {
    const answers = await Promise.all([load(), load()]);
    assert.deepEqual(answers.map((a) => a.status).sort(), [200, 409]);
  });

  test('a device flying is refused, with nothing created', async () => {
    positions.set(uav.id, here({ armState: ARM_STATE.ARMED }));
    const count = await sequelize.models.Mission.count();
    const { status, body } = await load(planId, '', { replaceLoaded: true });
    assert.deepEqual([status, body.code, body.problems[0].code], [409, 'PREFLIGHT', 'busy']);
    assert.equal(await sequelize.models.Mission.count(), count);
    assert.equal(cmds.length, 0);
  });

  test('a low battery confirmed at load is respected at command', async () => {
    positions.set(uav.id, here({ batteryLevel: BATTERY_MIN_TAKEOFF_PERCENT - 1 }));
    assert.equal((await load()).body.problems[0].code, 'battery');

    const { body } = await load(planId, '?allowLowBattery=true');
    assert.equal((await row(body.missionId)).allowLowBattery, true);
    assert.equal((await post(`/${body.missionId}/command`)).status, 200);
  });

  test('a battery that dropped after an unconfirmed load refuses the command', async () => {
    const id = await loaded();
    positions.set(uav.id, here({ batteryLevel: BATTERY_MIN_TAKEOFF_PERCENT - 1 }));
    const { status, body } = await post(`/${id}/command`);
    assert.deepEqual([status, body.problems[0].code], [409, 'battery']);
  });
});
