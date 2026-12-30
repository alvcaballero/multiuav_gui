// /api/geofences: the status codes and what an update may change.
// Runs with the in-memory database (pnpm test sets DB_STORAGE=:memory:).
import assert from 'node:assert/strict';
import { after, before, test } from 'node:test';
import sequelize from '../../common/sequelize.js';
import { geofenceController } from '../../controllers/geofence.js';

const call = async (handler, { id, body } = {}) => {
  const res = {
    statusCode: 200,
    status(code) {
      this.statusCode = code;
      return this;
    },
    json(payload) {
      this.body = payload;
      return this;
    },
  };
  await handler({ params: { id }, body }, res);
  return res;
};

const AREA = 'POLYGON ((37.1 -5.1, 37.2 -5.1, 37.2 -5.2, 37.1 -5.1))';

before(async () => {
  assert.equal(process.env.DB_STORAGE, ':memory:', 'refusing to run against the real database');
  await sequelize.models.Geofence.sync();
});

after(() => sequelize.close());

test('create needs a name and an area', async () => {
  assert.equal((await call(geofenceController.create, { body: { name: 'x' } })).statusCode, 400);
  assert.equal((await call(geofenceController.create, { body: { area: AREA } })).statusCode, 400);
  assert.equal((await call(geofenceController.create, { body: { name: 'x', area: AREA } })).statusCode, 201);
});

test('update clears the description and refuses an empty area', async () => {
  const { body } = await call(geofenceController.create, { body: { name: 'a', description: 'old', area: AREA } });

  const cleared = await call(geofenceController.update, { id: body.id, body: { description: '' } });
  assert.equal(cleared.body.description, '');
  assert.equal(cleared.body.area, AREA);

  assert.equal((await call(geofenceController.update, { id: body.id, body: { area: '' } })).statusCode, 400);
});

test('an unknown id is a 404 on update and delete', async () => {
  assert.equal((await call(geofenceController.update, { id: 9999, body: { name: 'b' } })).statusCode, 404);
  assert.equal((await call(geofenceController.delete, { id: 9999 })).statusCode, 404);
});
