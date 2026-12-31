import { test, before } from 'node:test';
import assert from 'node:assert/strict';
import sequelize from '../../common/sequelize.js';
import { eventsController } from '../../controllers/events.js';

const { Event } = sequelize.models;
const TOTAL = 1005;
const at = (second) => new Date(Date.UTC(2026, 0, 1, 0, 0, second)).toISOString();

before(async () => {
  await Event.destroy({ where: {} });
  await Event.bulkCreate(
    Array.from({ length: TOTAL }, (_, i) => ({ type: 'info', eventTime: at(i), attributes: { i } }))
  );
});

const get = async (query) => {
  const answer = { headers: {}, body: null };
  const res = {
    set: (name, value) => (answer.headers[name] = value),
    json: (body) => (answer.body = body.map((event) => event.attributes.i)),
  };
  await eventsController.getAll({ query }, res);
  return answer;
};

test('without a range only the newest 1000 come back, with the total', async () => {
  const { headers, body } = await get({});
  assert.equal(body.length, 1000);
  assert.equal(body[0], TOTAL - 1);
  assert.equal(headers['X-Total-Count'], String(TOTAL));
});

test('limit and offset page the list, newest first', async () => {
  const { body } = await get({ limit: '3', offset: '3' });
  assert.deepEqual(body, [TOTAL - 4, TOTAL - 5, TOTAL - 6]);
});

test('a closed range is returned whole', async () => {
  const { headers, body } = await get({ from: at(0), to: at(TOTAL) });
  assert.equal(body.length, TOTAL);
  assert.equal(headers['X-Total-Count'], undefined);
});

test('a limit that is not a positive integer is ignored', async () => {
  for (const limit of ['-1', '0', 'abc', '2.5']) {
    assert.equal((await get({ limit })).body.length, 1000, limit);
  }
});

test('sync adds the indexes to a table that already exists without them', async () => {
  const queryInterface = sequelize.getQueryInterface();
  const names = async () => (await queryInterface.showIndex(Event.tableName)).map((index) => index.name);
  await queryInterface.removeIndex(Event.tableName, 'event_time');
  assert.equal((await names()).includes('event_time'), false);

  await sequelize.sync({ force: false });
  for (const name of ['event_time', 'event_device_time', 'event_mission_time']) {
    assert.ok((await names()).includes(name), name);
  }
});
