import { test, describe, before, after, afterEach, mock } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import { plannersRouter } from '../routes/planners.js';
import { plannersRegistry, PLANNER_ERROR } from '../models/planners/plannersRegistry.js';
import { missionModel, REQUEST_ERROR } from '../models/mission/mission.js';
import { missionController } from '../controllers/mission.js';
import { planningController } from '../controllers/planning.js';
import { eventsController } from '../controllers/events.js';
import { MISSION_STATUS } from '../config/status.js';

// The planner of a mission request: `GET /api/planners`, `planner` in `POST /api/missions/requests`, and the id of
// the planner kept with the mission (docs/decisions/planner-api.md › Fases 3).

const manifest = (cases) => ({ cases });
const planner = (id, extra = {}) => ({
  id,
  url: `http://${id}.test`,
  protocol: 'smart-flies',
  manifest: manifest([{ case: 0 }, { case: 1, targetTypes: ['object'] }]),
  ...extra,
});
const adapter = (ok = true) => ({
  async check() {
    return ok ? { ok: true } : { ok: false, reason: 'unreachable: ECONNREFUSED' };
  },
});

// The registry the server uses, with fake planners instead of the file and the network.
async function registerPlanners(planners, adapters) {
  plannersRegistry.readConfig = () => ({ planners });
  plannersRegistry.createAdapter = (p) => adapters[p.id];
  await plannersRegistry.init();
  plannersRegistry.stop();
}

let server;
let base;
before(async () => {
  await registerPlanners(
    [
      planner('towers', { default: true, headers: { Authorization: 'secret' } }),
      planner('other', { manifest: manifest([{ case: 0 }]) }),
      planner('off'),
    ],
    { towers: adapter(), other: adapter(), off: adapter(false) }
  );
  const app = express();
  app.use(express.json());
  app.use('/api/planners', plannersRouter);
  app.post('/api/missions/requests', missionController.requestMission);
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}`;
});
after(() => server.close());
afterEach(() => mock.restoreAll());

const post = (body) =>
  fetch(`${base}/api/missions/requests`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ id: '7', objetivo: '1', locations: [], ...body }),
  });

describe('GET /api/planners', () => {
  test('lists every planner with its state and manifest, and never its headers or adapter', async () => {
    const response = await fetch(`${base}/api/planners`);
    assert.equal(response.status, 200);
    const planners = await response.json();
    assert.deepEqual(
      planners.map((p) => [p.id, p.enabled]),
      [
        ['towers', true],
        ['other', true],
        ['off', false],
      ]
    );
    const towers = planners.find((p) => p.id === 'towers');
    assert.equal(towers.default, true);
    assert.deepEqual(towers.manifest.cases[1], { case: 1, targetTypes: ['object'] });
    assert.equal(planners.find((p) => p.id === 'off').reason, 'unreachable: ECONNREFUSED');
    for (const p of planners) {
      for (const hidden of ['headers', 'adapter', 'invalid']) assert.equal(hidden in p, false, `${p.id}.${hidden}`);
    }
  });
});

describe('POST /api/missions/requests: the planner it names', () => {
  const requestMission = (result = { status: 'OK' }) => mock.method(missionModel, 'requestMission', async () => result);

  test('passes the named planner on, and none when it is not named', async () => {
    const spy = requestMission();
    assert.equal((await post({ planner: 'other' })).status, 200);
    assert.equal((await post({})).status, 200);
    assert.equal(spy.mock.calls[0].arguments[0].planner, 'other');
    assert.equal(spy.mock.calls[1].arguments[0].planner, undefined);
  });

  test('a planner that is not a non-empty string is a 400, before anything is created', async () => {
    const spy = requestMission();
    for (const planner of [5, '', {}, ['towers']]) {
      const response = await post({ planner });
      assert.equal(response.status, 400, JSON.stringify(planner));
      assert.equal((await response.json()).code, 'INVALID_PLANNER');
    }
    assert.equal(spy.mock.callCount(), 0);
  });

  test('a refusal the caller can fix is an HTTP error with its code', async () => {
    const expected = {
      [REQUEST_ERROR.UNKNOWN_MISSION_TYPE]: 400,
      [PLANNER_ERROR.UNKNOWN]: 400,
      [PLANNER_ERROR.UNSUPPORTED]: 422,
      [PLANNER_ERROR.DISABLED]: 503,
      [PLANNER_ERROR.NO_PLANNER]: 503,
    };
    for (const [code, status] of Object.entries(expected)) {
      requestMission({ status: 'ERROR', error: { code, message: `because ${code}` } });
      const response = await post({ planner: 'x' });
      assert.equal(response.status, status, code);
      assert.deepEqual(await response.json(), { error: `because ${code}`, code });
      mock.restoreAll();
    }
  });

  test('the refusals that already existed (no devices…) keep answering 200, as before', async () => {
    requestMission({ response: null, status: 'ERROR' });
    const response = await post({});
    assert.equal(response.status, 200);
    assert.equal(await response.json(), 'all ok');
  });
});

describe('missionModel.requestMission: choosing and recording the planner', () => {
  // No database: the rows it would create are recorded, and the planner is not really asked.
  const stub = () => {
    const created = [];
    mock.method(missionModel, 'createMission', async (row) => {
      created.push(row);
      return { id: 77, ...row };
    });
    mock.method(missionModel, 'getMissionByExternalId', async () => null);
    mock.method(eventsController, 'addEvent', () => {});
    const started = [];
    mock.method(planningController, 'startPlanning', (job) => started.push(job));
    const decoded = [];
    mock.method(missionModel, 'decodeMissionRequest', async (args) => {
      decoded.push(args);
      return { id: args.id, case: args.missionType.case, devices: [{ id: 'uav_1' }] };
    });
    return { created, started, decoded };
  };
  const request = (extra = {}) =>
    missionModel.requestMission({ id: 7, name: 'm', objetivo: '1', locations: [], ...extra });

  test('without a planner named, the default one plans it and its id is kept with the mission', async () => {
    const { created, started, decoded } = stub();
    const result = await request();
    assert.equal(result.status, 'OK');
    assert.equal(decoded[0].planner.id, 'towers');
    assert.equal(created[0].request.planner, 'towers');
    assert.equal(started[0].planner.id, 'towers');
    assert.equal('planner' in started[0].missionRequest, false, 'the planner is not told about itself');
  });

  test('the planner named plans it, even when it is not the default', async () => {
    const { created, started } = stub();
    assert.equal((await request({ planner: 'other', objetivo: '0' })).status, 'OK');
    assert.equal(created[0].request.planner, 'other');
    assert.equal(started[0].planner.id, 'other');
  });

  test('every refusal is a cancelled mission with the reason and a code, and nothing is sent to a planner', async () => {
    const cases = [
      [{ objetivo: '99' }, REQUEST_ERROR.UNKNOWN_MISSION_TYPE, /Tipo de misión desconocido: '99'/],
      [{ planner: 'ghost' }, PLANNER_ERROR.UNKNOWN, /'ghost' no está registrado/],
      [{ planner: 'off' }, PLANNER_ERROR.DISABLED, /'off' no está disponible: unreachable/],
      [{ planner: 'other', objetivo: '1' }, PLANNER_ERROR.UNSUPPORTED, /'other' no planifica 'inspeccion de torre'/],
      [
        { objetivo: '3' },
        PLANNER_ERROR.UNSUPPORTED,
        /Ningún planificador disponible planifica 'inspeccion de vegetacion'/,
      ],
    ];
    for (const [extra, code, message] of cases) {
      const { created, started } = stub();
      const result = await request(extra);
      assert.equal(result.status, 'ERROR', JSON.stringify(extra));
      assert.equal(result.error.code, code, JSON.stringify(extra));
      assert.match(result.error.message, message);
      assert.equal(created.length, 1);
      assert.equal(created[0].status, MISSION_STATUS.CANCELLED);
      assert.equal(created[0].errorMessage, result.error.message);
      assert.equal(started.length, 0);
      mock.restoreAll();
    }
  });
});
