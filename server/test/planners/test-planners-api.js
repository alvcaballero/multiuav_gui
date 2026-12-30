import { test, describe, before, after, afterEach, mock } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import { plannersRouter } from '../../routes/planners.js';
import { plannersRegistry, PLANNER_ERROR } from '../../models/planners/plannersRegistry.js';
import { missionModel } from '../../models/mission/mission.js';
import { requestPlanningModel, REQUEST_ERROR, MissionRequestError } from '../../models/mission/requestPlanning.js';
import { missionController } from '../../controllers/mission.js';
import { planningController } from '../../controllers/planning.js';
import { eventsController } from '../../controllers/events.js';
import { devicesController } from '../../controllers/devices.js';
import { positionsController } from '../../controllers/positions.js';
import { BUILTIN_MANIFEST } from '../../models/planners/builtin/nearestNeighbor.js';
import { missionRequestModel } from '../../models/mission/missionRequest.js';
import { REQUEST_STATUS, DEVICE_STATUS } from '../../config/status.js';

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
  app.post('/api/missions/preview', missionController.previewMission);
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
  const requestMission = (result = { status: 'OK' }) => mock.method(requestPlanningModel, 'request', async () => result);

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

  test('who asks is passed on, the external system when it is not said; an unknown one is a 400', async () => {
    const spy = requestMission();
    await post({});
    await post({ requestedBy: 'operator' });
    const asked = spy.mock.calls.map((call) => call.arguments[0].requestedBy);
    assert.deepEqual(asked, ['external', 'operator']);
    const response = await post({ requestedBy: 'nobody' });
    assert.equal(response.status, 400);
    assert.equal((await response.json()).code, 'INVALID_REQUESTED_BY');
    assert.equal(spy.mock.callCount(), 2);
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
    requestMission({ requestId: 1, status: 'ERROR' });
    const response = await post({});
    assert.equal(response.status, 200);
    assert.equal(await response.json(), 'all ok');
  });
});

describe('requestPlanningModel.request: choosing and recording the planner', () => {
  // No database: the rows it would create are recorded, and the planner is not really asked.
  const stub = () => {
    const created = []; // the requests
    mock.method(missionRequestModel, 'create', async (row) => {
      created.push(row);
      return { id: 77, ...row };
    });
    mock.method(missionRequestModel, 'findAlive', async () => null);
    mock.method(missionModel, 'createMission', async () => assert.fail('no mission before there is a plan'));
    mock.method(eventsController, 'addEvent', () => {});
    const started = [];
    mock.method(planningController, 'startPlanning', (job) => started.push(job));
    const decoded = [];
    mock.method(requestPlanningModel, 'buildPlannerRequest', async (args) => {
      decoded.push(args);
      return { id: args.id, case: args.missionType.case, devices: [{ id: 'uav_1' }] };
    });
    return { created, started, decoded };
  };
  const request = (extra = {}) =>
    requestPlanningModel.request({ id: 7, name: 'm', objetivo: '1', locations: [], ...extra });

  test('without a planner named, the default one plans it and its id is kept with the request', async () => {
    const { created, started, decoded } = stub();
    const result = await request();
    assert.deepEqual(result, { status: 'OK', requestId: 77 });
    assert.equal(decoded[0].planner.id, 'towers');
    assert.equal(created[0].planner, 'towers');
    assert.equal(created[0].externalId, 7);
    assert.equal(created[0].objective, '1');
    assert.deepEqual(created[0].devices, [{ id: 'uav_1' }]);
    assert.equal(started[0].planner.id, 'towers');
    assert.equal('planner' in started[0].missionRequest, false, 'the planner is not told about itself');
  });

  test('the planner named plans it, even when it is not the default', async () => {
    const { created, started } = stub();
    assert.equal((await request({ planner: 'other', objetivo: '0' })).status, 'OK');
    assert.equal(created[0].planner, 'other');
    assert.equal(started[0].planner.id, 'other');
  });

  // Smart-Flies keeps its plans on disk by the id it was sent: one used again answers with the old plan at once.
  test('every planning goes under an id never used before, that is no row id, a preview included', async () => {
    const { started } = stub();
    const before = Date.now();
    await request();
    await request();
    const ids = started.map((job) => job.id);
    assert.equal(new Set(ids).size, 2);
    assert.ok(ids.every((id) => id >= before), 'later than any id of a previous run');
    assert.equal(started[0].missionRequest.id, started[0].id, 'the planner gets the id it is polled by');
  });

  test('the same request twice at once is planned once', async () => {
    const { created, started } = stub();
    const results = await Promise.all([request(), request({ id: '7' })]);
    assert.deepEqual(results.map((r) => r.requestId), [77, 77]);
    assert.equal(created.length, 1);
    assert.equal(started.length, 1);
    await request();
    assert.equal(started.length, 2, 'later on it is findAlive that decides');
  });

  test('no base or no device available refuses the request, with the planner it would have gone to', async () => {
    for (const [answer, reason] of [
      [null, /assigned to a base/],
      [{ devices: [] }, /No devices are available/],
    ]) {
      const { created, started } = stub();
      requestPlanningModel.buildPlannerRequest.mock.mockImplementation(async () => answer);
      assert.deepEqual(await request(), { status: 'ERROR', requestId: 77 });
      assert.equal(created[0].status, REQUEST_STATUS.REFUSED);
      assert.equal(created[0].planner, 'towers');
      assert.match(created[0].errorMessage, reason);
      assert.equal(started.length, 0);
      mock.restoreAll();
    }
  });

  test('every refusal is a refused request with the reason and a code, and nothing is sent to a planner', async () => {
    const cases = [
      [{ objetivo: '99' }, REQUEST_ERROR.UNKNOWN_MISSION_TYPE, /Unknown mission type: '99'/],
      [{ planner: 'ghost' }, PLANNER_ERROR.UNKNOWN, /'ghost' is not registered/],
      [{ planner: 'off' }, PLANNER_ERROR.DISABLED, /'off' is not available: unreachable/],
      [{ planner: 'other', objetivo: '1' }, PLANNER_ERROR.UNSUPPORTED, /'other' does not plan 'Tower inspection'/],
      [
        { objetivo: '3' },
        PLANNER_ERROR.UNSUPPORTED,
        /No available planner plans 'Vegetation inspection'/,
      ],
    ];
    for (const [extra, code, message] of cases) {
      const { created, started } = stub();
      const result = await request(extra);
      assert.equal(result.status, 'ERROR', JSON.stringify(extra));
      assert.equal(result.error.code, code, JSON.stringify(extra));
      assert.match(result.error.message, message);
      assert.equal(created.length, 1);
      assert.equal(created[0].status, REQUEST_STATUS.REFUSED);
      assert.equal(created[0].errorMessage, result.error.message);
      assert.equal(started.length, 0);
      mock.restoreAll();
    }
  });
});

describe('GET /api/planners?missionType=: which ones can be picked for a mission type', () => {
  const list = async (missionType) => (await fetch(`${base}/api/planners?missionType=${missionType}`)).json();
  const byId = (planners) => Object.fromEntries(planners.map((p) => [p.id, p]));

  test('a planner that plans it is selectable, one that does not says why, one that is down says it is down', async () => {
    const tower = byId(await list(0));
    assert.deepEqual([tower.towers.supports, tower.other.supports, tower.off.supports], [true, true, false]);
    assert.equal(tower.towers.unsupportedReason, null);
    assert.equal(tower.off.unsupportedReason, 'unreachable: ECONNREFUSED');

    const vegetation = byId(await list(3));
    assert.equal(vegetation.towers.supports, false, 'case 1 but only object targets');
    assert.match(vegetation.towers.unsupportedReason, /does not take 'point' targets/);
    assert.match(vegetation.other.unsupportedReason, /does not plan case 1/);
  });

  test('an unknown mission type is a 400', async () => {
    const response = await fetch(`${base}/api/planners?missionType=99`);
    assert.equal(response.status, 400);
    assert.equal((await response.json()).code, 'UNKNOWN_MISSION_TYPE');
  });
});

describe('requestPlanningModel.preview: the plan, with no mission and nothing sent', () => {
  afterEach(() => mock.restoreAll());
  const plan = {
    tasks: [
      {
        task_id: 'T1',
        device: 'uav_1',
        action: 'OVERFLY',
        depends_on: [],
        params: {},
        wp: [{ type: 'takeoff', pos: [37, -6, 5] }],
      },
    ],
  };

  // No database and no real planner: `startPlanning` answers with `outcome`; the rows it must NOT create are watched.
  // `decoded: null` is what buildPlannerRequest gives when no base has a device. Mock a method ONCE per test:
  // restoring two stacked mocks of the same method leaves the first one in place.
  const stub = ({ outcome = [plan, undefined], devices = [{ id: 'uav_1' }], decoded = 'request' } = {}) => {
    const spies = {
      createMission: mock.method(missionModel, 'createMission', async () => ({ id: 1 })),
      decoded: [],
      started: [],
    };
    mock.method(requestPlanningModel, 'buildPlannerRequest', async (args) => {
      spies.decoded.push(args);
      return decoded === null ? null : { id: args.id, case: args.missionType.case, devices };
    });
    mock.method(planningController, 'startPlanning', (job) => {
      spies.started.push(job);
      job.onResult(...outcome);
    });
    mock.method(devicesController, 'getByName', async () => null);
    return spies;
  };
  const preview = (extra = {}) => requestPlanningModel.preview({ name: 'm', objetivo: '0', locations: [], ...extra });

  test('plans like a request and returns the plan with its format version, creating no mission', async () => {
    const spies = stub();
    const result = await preview();
    assert.equal(result.planner, 'towers');
    assert.equal(result.plan.version, '4');
    assert.equal(result.plan.tasks[0].task_id, 'T1');
    assert.ok(Array.isArray(result.problems));
    assert.equal(spies.createMission.mock.callCount(), 0, 'no mission row');
    assert.ok(spies.started[0].id >= 2_000_000_000, 'planned under an id that is no mission primary key');
    assert.equal(spies.started[0].id, spies.decoded[0].id);
  });

  test('every preview is planned under a different id', async () => {
    const spies = stub();
    await preview();
    await preview();
    assert.notEqual(spies.started[0].id, spies.started[1].id);
  });

  test('the problems are what missionValidator says, as { level, message }', async () => {
    stub();
    const { problems } = await preview();
    // `uav_1` is not a known device (getByName → null): a warning, not an error
    assert.deepEqual(
      problems.map((p) => p.level),
      ['warning'],
      JSON.stringify(problems)
    );
    assert.match(problems[0].message, /uav_1/);
  });

  test('what the planner warned about comes after them, as warnings', async () => {
    stub({ outcome: [plan, { warnings: ['uav_1: the flight does not fit'] }] });
    const { problems } = await preview();
    assert.deepEqual(problems.at(-1), { level: 'warning', message: 'uav_1: the flight does not fit' });
  });

  test('a plan the validator refuses still comes back, with its errors, so it can be seen', async () => {
    stub({ outcome: [{ tasks: [{ task_id: 'T1', device: 'uav_1', depends_on: [], wp: [] }] }, undefined] });
    const { plan: returned, problems } = await preview();
    assert.equal(returned.tasks.length, 1);
    assert.ok(problems.some((p) => p.level === 'error' && /wp must be a non-empty array/.test(p.message)));
  });

  test('the assignments of the page go to the planner request, the named planner plans it', async () => {
    const spies = stub();
    const assignments = [{ devices: { id: '3' }, base: { id: 1, latitude: 37, longitude: -6 }, settings: {} }];
    const result = await preview({ planner: 'other', assignments });
    assert.equal(result.planner, 'other');
    assert.deepEqual(spies.decoded[0].assignments, assignments);
  });

  test('every refusal throws its code and sends nothing to a planner', async () => {
    const cases = [
      [{ objetivo: '99' }, undefined, REQUEST_ERROR.UNKNOWN_MISSION_TYPE],
      [{ planner: 'ghost' }, undefined, PLANNER_ERROR.UNKNOWN],
      [{ planner: 'off' }, undefined, PLANNER_ERROR.DISABLED],
      [{ planner: 'other', objetivo: '1' }, undefined, PLANNER_ERROR.UNSUPPORTED],
      [{}, { devices: [] }, REQUEST_ERROR.NO_DEVICES],
    ];
    for (const [extra, stubOptions, code] of cases) {
      const spies = stub(stubOptions);
      await assert.rejects(preview(extra), (error) => error.code === code, code);
      assert.equal(spies.started.length, 0, 'nothing reached a planner');
      mock.restoreAll();
    }
  });

  test('no base assigned is NO_BASES', async () => {
    stub({ decoded: null });
    await assert.rejects(preview(), (error) => error.code === REQUEST_ERROR.NO_BASES);
  });

  test('a planner that refuses, fails or gives nothing is PLANNING_FAILED with its reason, a timeout is PLANNING_TIMEOUT', async () => {
    stub({ outcome: [null, { errorMessage: 'Planner towers rejected the request: boom' }] });
    await assert.rejects(preview(), (e) => e.code === REQUEST_ERROR.PLANNING_FAILED && /boom/.test(e.message));
    mock.restoreAll();

    stub({ outcome: [{ tasks: [] }, undefined] });
    await assert.rejects(preview(), (e) => e.code === REQUEST_ERROR.PLANNING_FAILED);
    mock.restoreAll();

    stub({ outcome: [null, { timedOut: true }] });
    await assert.rejects(preview(), (e) => e.code === REQUEST_ERROR.PLANNING_TIMEOUT);
  });
});

describe('POST /api/missions/preview', () => {
  afterEach(() => mock.restoreAll());
  const previewRequest = (body) =>
    fetch(`${base}/api/missions/preview`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ objetivo: '0', locations: [], ...body }),
    });

  test('returns what the model planned and passes the request on, assignments renamed for the planner request', async () => {
    const spy = mock.method(requestPlanningModel, 'preview', async () => ({
      planner: 'towers',
      plan: { tasks: [] },
      problems: [],
    }));
    const assignments = [{ device: { id: '3' }, base: { id: 1, latitude: 37, longitude: -6 }, settings: { a: 1 } }];
    const response = await previewRequest({ planner: 'towers', assignments, name: 'x' });
    assert.equal(response.status, 200);
    assert.deepEqual(await response.json(), { planner: 'towers', plan: { tasks: [] }, problems: [] });
    const [call] = spy.mock.calls[0].arguments;
    assert.equal(call.planner, 'towers');
    assert.equal(call.name, 'x');
    assert.deepEqual(call.assignments, [
      { devices: { id: '3' }, base: { id: 1, latitude: 37, longitude: -6 }, settings: { a: 1 } },
    ]);
  });

  test('a malformed request is a 400 before anything is planned', async () => {
    const spy = mock.method(requestPlanningModel, 'preview', async () => ({}));
    for (const [body, code] of [
      [{ planner: 5 }, 'INVALID_PLANNER'],
      [{ locations: 'x' }, 'INVALID_LOCATIONS'],
      [{ assignments: {} }, 'INVALID_ASSIGNMENTS'],
    ]) {
      const response = await previewRequest(body);
      assert.equal(response.status, 400, code);
      assert.equal((await response.json()).code, code);
    }
    assert.equal(spy.mock.callCount(), 0);
  });

  test('a refusal is an HTTP error with its code', async () => {
    const expected = {
      [REQUEST_ERROR.UNKNOWN_MISSION_TYPE]: 400,
      [PLANNER_ERROR.UNKNOWN]: 400,
      [PLANNER_ERROR.UNSUPPORTED]: 422,
      [PLANNER_ERROR.DISABLED]: 503,
      [REQUEST_ERROR.NO_BASES]: 422,
      [REQUEST_ERROR.NO_DEVICES]: 422,
      [REQUEST_ERROR.PLANNING_FAILED]: 502,
      [REQUEST_ERROR.PLANNING_TIMEOUT]: 504,
    };
    for (const [code, status] of Object.entries(expected)) {
      mock.method(requestPlanningModel, 'preview', async () => {
        throw new MissionRequestError(code, `because ${code}`);
      });
      const response = await previewRequest({});
      assert.equal(response.status, status, code);
      assert.deepEqual(await response.json(), { error: `because ${code}`, code });
      mock.restoreAll();
    }
  });

  test('an unexpected error is a 500, not a crash', async () => {
    mock.method(requestPlanningModel, 'preview', async () => {
      throw new Error('disk on fire');
    });
    const response = await previewRequest({});
    assert.equal(response.status, 500);
    assert.match((await response.json()).error, /disk on fire/);
  });
});

describe('buildPlannerRequest: the settings of an assignment', () => {
  afterEach(() => mock.restoreAll());
  const device = {
    id: 1,
    name: 'x500_1',
    category: 'px4_ros2',
    deviceModel: 'x500',
    attributes: {},
    status: DEVICE_STATUS.ONLINE,
  };
  const decode = (settings) => {
    mock.method(devicesController, 'getAllDevices', async () => [device]);
    mock.method(missionModel, 'getTasks', async () => []);
    mock.method(positionsController, 'getByDeviceId', async () => null);
    return requestPlanningModel.buildPlannerRequest({
      id: 1,
      name: 'm',
      locations: [],
      meteo: [],
      missionType: planningController.getMissionType(4),
      planner: { id: 'builtin', manifest: BUILTIN_MANIFEST },
      assignments: [{ devices: { id: '1' }, base: { id: 5, latitude: 37, longitude: -6 }, settings }],
    });
  };

  test('the operator’s values win over the defaults of the mission type, and a key it does not know never gets through', async () => {
    const request = await decode({ security_height: 55, stale_key: 9 });
    assert.equal(request.targetType, 'object', 'what its locations are: the type of the mission type');
    const [only] = request.devices;
    assert.equal(only.settings.security_height, 55);
    // The default of the mission type is 15, more than this device may fly.
    assert.equal(only.settings.navigation_speed, 12, 'the default for what the assignment does not set, limited');
    assert.equal('stale_key' in only.settings, false);
    assert.deepEqual(only.settings.base, [37, -6, 5]);
  });

  test('an assignment with no settings plans with the defaults', async () => {
    const [only] = (await decode(undefined)).devices;
    assert.equal(only.settings.security_height, 30);
  });
});
