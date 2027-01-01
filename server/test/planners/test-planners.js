import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { readDataFile } from '../../common/utils.js';
import {
  PlannersRegistry,
  parsePlannersConfig,
  PLANNER_ERROR,
  PlannerError,
} from '../../models/planners/plannersRegistry.js';
import { createSmartFliesAdapter } from '../../models/planners/adapters/smartFlies.js';
import { createPlanRunner } from '../../models/planners/planRunner.js';

// The planners the GCS can ask for a mission (docs/decisions/planner-api.md): the file that registers them, the
// registry that enables the ones that answer, the Smart-Flies adapter and the runner that waits for a plan.

const quiet = { debug() {}, info() {}, warn() {}, error() {} };
const manifest = { cases: [{ case: 0 }] };
const planner = (id, extra = {}) => ({ id, url: `http://${id}.test`, protocol: 'smart-flies', manifest, ...extra });
const reply = (body, { ok = true, status = 200 } = {}) => ({
  ok,
  status,
  json: async () => body,
  text: async () => String(body),
});

describe('planners.yaml', () => {
  test('the shipped file is valid and registers Smart-Flies as the default', () => {
    const { planners, problems } = parsePlannersConfig(readDataFile('../config/planning/planners.yaml'));
    assert.deepEqual(problems, []);
    const smartFlies = planners.find((p) => p.id === 'smart-flies');
    assert.ok(smartFlies, 'smart-flies is registered');
    assert.equal(smartFlies.default, true);
    assert.equal(smartFlies.timeoutS, 120);
  });

  test('an empty file has no planners and no problems', () => {
    assert.deepEqual(parsePlannersConfig({}), { planners: [], problems: [] });
    assert.deepEqual(parsePlannersConfig(undefined), { planners: [], problems: [] });
  });

  test('refuses what would silently never match', () => {
    const problemsOf = (planners) => parsePlannersConfig({ planners }).problems.join(' | ');
    assert.match(problemsOf([planner('a'), planner('a')]), /duplicate id 'a'/);
    assert.match(
      problemsOf([planner('a', { default: true }), planner('b', { default: true })]),
      /only one planner can be the default/
    );
    assert.match(problemsOf([planner('a', { protocol: 'carrier-pigeon' })]), /protocol/);
    assert.match(problemsOf([planner('a', { manifest: undefined })]), /declare its manifest/);
    assert.match(problemsOf([planner('a', { url: 'not a url' })]), /url/);
    assert.match(problemsOf([planner('a', { nmae: 'typo' })]), /nmae|Unrecognized/);
    assert.match(problemsOf([planner('has space')]), /id/);
  });

  test('an invalid file gives NO planners, not the valid ones', () => {
    const { planners, problems } = parsePlannersConfig({ planners: [planner('a'), planner('a')] });
    assert.deepEqual(planners, []);
    assert.equal(problems.length, 1);
  });
});

describe('PlannersRegistry', () => {
  // adapters by id: { ok } is what check() answers, and it can change between checks
  const registryOf = (raw, adapters, extra = {}) =>
    new PlannersRegistry({
      readConfig: () => raw,
      createAdapter: (p) => adapters[p.id],
      ...extra,
    });
  const adapter = (ok = true, reason = 'down') => ({
    ok,
    reason,
    async check() {
      return this.ok ? { ok: true } : { ok: false, reason: this.reason };
    },
  });

  test('enables the planners that answer and keeps the reason of the ones that do not', async () => {
    const up = adapter();
    const down = adapter(false, 'unreachable: ECONNREFUSED');
    const registry = registryOf({ planners: [planner('up'), planner('down')] }, { up, down });
    await registry.init();
    registry.stop();
    const byId = Object.fromEntries(registry.list().map((p) => [p.id, p]));
    assert.equal(byId.up.enabled, true);
    assert.equal(byId.down.enabled, false);
    assert.equal(byId.down.reason, 'unreachable: ECONNREFUSED');
  });

  test('list() hands out neither the adapter nor the headers', async () => {
    const registry = registryOf(
      { planners: [planner('a', { headers: { Authorization: 'secret' } })] },
      { a: adapter() }
    );
    await registry.init();
    registry.stop();
    const [entry] = registry.list();
    assert.equal(entry.adapter, undefined);
    assert.equal(entry.headers, undefined);
    assert.equal(entry.url, 'http://a.test');
  });

  test('a planner that was down is enabled by the next check, without a restart', async () => {
    const late = adapter(false);
    const registry = registryOf({ planners: [planner('late')] }, { late });
    await registry.init();
    registry.stop();
    assert.throws(
      () => registry.select(),
      (e) => e.code === PLANNER_ERROR.NO_PLANNER
    );
    late.ok = true;
    await registry.recheck();
    assert.equal(registry.select().id, 'late');
  });

  test('a check that throws disables the planner instead of crashing the boot', async () => {
    const broken = {
      async check() {
        throw new Error('boom');
      },
    };
    const registry = registryOf({ planners: [planner('broken')] }, { broken });
    await registry.init();
    registry.stop();
    assert.equal(registry.get('broken').enabled, false);
    assert.equal(registry.get('broken').reason, 'boom');
  });

  describe('select', () => {
    const three = async () => {
      const registry = registryOf(
        { planners: [planner('first'), planner('second', { default: true }), planner('off')] },
        { first: adapter(), second: adapter(), off: adapter(false, 'down') }
      );
      await registry.init();
      registry.stop();
      return registry;
    };

    test('the default one when the request names none', async () => {
      assert.equal((await three()).select().id, 'second');
    });

    test('the first enabled one when none is the default', async () => {
      const registry = registryOf(
        { planners: [planner('off'), planner('a'), planner('b')] },
        { off: adapter(false), a: adapter(), b: adapter() }
      );
      await registry.init();
      registry.stop();
      assert.equal(registry.select().id, 'a');
    });

    test('the default is skipped while it is down', async () => {
      const registry = registryOf(
        { planners: [planner('a'), planner('b', { default: true })] },
        { a: adapter(), b: adapter(false, 'down') }
      );
      await registry.init();
      registry.stop();
      assert.equal(registry.select().id, 'a');
    });

    test('the one the request names', async () => {
      assert.equal((await three()).select('first').id, 'first');
    });

    test('a named planner that is down is an error, never another planner', async () => {
      const registry = await three();
      assert.throws(
        () => registry.select('off'),
        (e) => e instanceof PlannerError && e.code === PLANNER_ERROR.DISABLED && /off.*down/.test(e.message)
      );
    });

    test('a named planner that does not exist is an error', async () => {
      assert.throws(
        () => registryOf({ planners: [] }, {}).select('ghost'),
        (e) => e.code === PLANNER_ERROR.UNKNOWN
      );
    });

    test('with none registered the error says so', async () => {
      const registry = registryOf({ planners: [] }, {});
      await registry.init();
      assert.throws(
        () => registry.select(),
        (e) => e.code === PLANNER_ERROR.NO_PLANNER && /none is registered/.test(e.message)
      );
    });

    test('with an invalid file the error carries the problem', async () => {
      const registry = registryOf({ planners: [planner('a'), planner('a')] }, { a: adapter() });
      await registry.init();
      assert.throws(
        () => registry.select(),
        (e) => e.code === PLANNER_ERROR.NO_PLANNER && /invalid.*duplicate id/.test(e.message)
      );
    });
  });
});

describe('PlannersRegistry: the mission type and the manifest', () => {
  const adapter = (ok = true) => ({
    checks: 0,
    async check() {
      this.checks += 1;
      return ok ? { ok: true } : { ok: false, reason: 'down' };
    },
  });
  const planning = (id, cases, extra = {}) => planner(id, { manifest: { cases }, ...extra });
  const registryOf = async (planners, adapters) => {
    const registry = new PlannersRegistry({ readConfig: () => ({ planners }), createAdapter: (p) => adapters[p.id] });
    await registry.init();
    registry.stop();
    return registry;
  };
  const tower = { id: 1, name: 'inspeccion de torre', case: 1, type: 'object' };
  const vegetation = { id: 3, name: 'inspeccion de vegetacion', case: 1, type: 'point' };
  const sweep = { id: 4, name: 'sobrevuelo', case: 4, type: 'path-object' };

  const twoPlanners = () =>
    registryOf(
      [
        planning('towers', [{ case: 1, targetTypes: ['object'] }], { default: true }),
        planning('simple', [
          { case: 1, targetTypes: ['point'] },
          { case: 4, targetTypes: ['any'] },
        ]),
      ],
      { towers: adapter(), simple: adapter() }
    );

  test('the default is used only when it plans the mission type, else the first that does', async () => {
    const registry = await twoPlanners();
    assert.equal(registry.select(undefined, tower).id, 'towers');
    assert.equal(registry.select(undefined, vegetation).id, 'simple', 'same case, other target type');
    assert.equal(registry.select(undefined, sweep).id, 'simple');
  });

  test('a mission type nobody plans names every enabled planner and why', async () => {
    const registry = await twoPlanners();
    const lidar = { id: 2, name: 'inspeccion de lidar', case: 2, type: 'path-object' };
    assert.throws(
      () => registry.select(undefined, lidar),
      (e) =>
        e.code === PLANNER_ERROR.UNSUPPORTED &&
        /inspeccion de lidar/.test(e.message) &&
        /towers: it does not plan case 2/.test(e.message) &&
        /simple: it does not plan case 2/.test(e.message)
    );
  });

  test('a planner that is down does not count as one that plans it', async () => {
    const registry = await registryOf([planning('towers', [{ case: 1 }]), planning('off', [{ case: 4 }])], {
      towers: adapter(),
      off: adapter(false),
    });
    assert.throws(
      () => registry.select(undefined, sweep),
      (e) => e.code === PLANNER_ERROR.UNSUPPORTED && /towers: it does not plan case 4/.test(e.message)
    );
  });

  test('a named planner that does not plan it is an error, not another planner', async () => {
    const registry = await twoPlanners();
    assert.equal(registry.select('simple', vegetation).id, 'simple');
    assert.throws(
      () => registry.select('towers', vegetation),
      (e) => e.code === PLANNER_ERROR.UNSUPPORTED && /towers.*inspeccion de vegetacion.*point/.test(e.message)
    );
  });

  test('without a mission type nothing is filtered (the old call)', async () => {
    assert.equal((await twoPlanners()).select().id, 'towers');
  });

  test('a manifest that names an unknown capability disables the planner and is never asked', async () => {
    const broken = adapter();
    const registry = await registryOf(
      [planner('broken', { manifest: { cases: [{ case: 0 }], requirements: { capabilities: ['flying_toaster'] } } })],
      { broken }
    );
    const [entry] = registry.list();
    assert.equal(entry.enabled, false);
    assert.match(entry.reason, /invalid manifest: requirements: unknown capability 'flying_toaster'/);
    await registry.recheck();
    assert.equal(broken.checks, 0, 'it is the file that is wrong, not the planner that is down');
    assert.throws(
      () => registry.select(),
      (e) => e.code === PLANNER_ERROR.NO_PLANNER && /invalid manifest/.test(e.message)
    );
  });

  test('a planner with a good manifest next to a broken one still works', async () => {
    const registry = await registryOf(
      [
        planner('broken', { manifest: { cases: [{ case: 0, vehicleTypes: ['hovercraft'] }] } }),
        planning('good', [{ case: 0 }]),
      ],
      { broken: adapter(), good: adapter() }
    );
    assert.equal(registry.select().id, 'good');
  });
});

describe('Smart-Flies adapter', () => {
  const make = (handler) => {
    const calls = [];
    const fetchFn = async (url, options = {}) => {
      calls.push({ url, options });
      return handler(url, options);
    };
    return { calls, adapter: createSmartFliesAdapter({ url: 'http://sf.test/', fetchFn, logger: quiet }) };
  };

  test('check: up when /status answers, with the reason when it does not', async () => {
    assert.deepEqual(await make(() => reply({ status: 'inactive' })).adapter.check(), { ok: true });
    const bad = await make(() => reply({}, { ok: false, status: 500 })).adapter.check();
    assert.equal(bad.ok, false);
    assert.match(bad.reason, /HTTP 500/);
    const refused = await make(() => {
      throw Object.assign(new Error('fetch failed'), { cause: { code: 'ECONNREFUSED' } });
    }).adapter.check();
    assert.match(refused.reason, /ECONNREFUSED/);
  });

  test('submit posts the request to /mission_request and returns the planner warnings', async () => {
    const { calls, adapter } = make(() =>
      reply({ output: 'JSON Received. Computing...', warnings: ['unknown model'] })
    );
    const result = await adapter.submit({ id: 7, devices: [] });
    assert.deepEqual(result, { warnings: ['unknown model'] });
    assert.equal(calls[0].url, 'http://sf.test/mission_request');
    assert.equal(calls[0].options.method, 'POST');
    assert.deepEqual(JSON.parse(calls[0].options.body), { id: 7, devices: [] });
  });

  test('submit without warnings gives an empty list, and a refusal throws with the planner text', async () => {
    assert.deepEqual(await make(() => reply({ output: 'ok' })).adapter.submit({ id: 1 }), { warnings: [] });
    await assert.rejects(make(() => reply('busy', { ok: false, status: 409 })).adapter.submit({ id: 1 }), /busy/);
  });

  test('headers go on every call', async () => {
    const calls = [];
    const adapter = createSmartFliesAdapter({
      url: 'http://sf.test',
      headers: { Authorization: 'token' },
      fetchFn: async (url, options) => {
        calls.push(options);
        return reply({ results: {} });
      },
      logger: quiet,
    });
    await adapter.poll(1);
    assert.equal(calls[0].headers.Authorization, 'token');
  });

  test('poll: the plan is done once it has a route, looked up by the STRING id', async () => {
    const { calls, adapter } = make(() => reply({ results: { 42: { route: [{ uav: 'u1', wp: [] }] } } }));
    const outcome = await adapter.poll(42);
    assert.equal(outcome.status, 'done');
    assert.deepEqual(outcome.plan, { route: [{ uav: 'u1', wp: [] }] });
    assert.equal(calls[0].url, 'http://sf.test/get_plan?IDs=42');
  });

  test('poll: still running while the planner has written nothing for that id', async () => {
    assert.deepEqual(await make(() => reply({ results: {} })).adapter.poll(42), { status: 'running' });
    assert.deepEqual(await make(() => reply({ results: { 41: { route: [] } } })).adapter.poll(42), {
      status: 'running',
    });
  });

  test('poll: a failure the planner wrote is a failed plan, not a timeout', async () => {
    // What Smart-Flies answers: the file it wrote is keyed by the id too.
    for (const written of [{ 42: 'Planner failed: infeasibility' }, 'Planner failed: infeasibility']) {
      const outcome = await make(() => reply({ results: { 42: written } })).adapter.poll(42);
      assert.deepEqual(outcome, { status: 'failed', error: 'Planner failed: infeasibility' });
    }
  });

  test('poll never throws: an HTTP error or a dead connection is one more attempt', async () => {
    assert.deepEqual(await make(() => reply({}, { ok: false, status: 502 })).adapter.poll(1), { status: 'running' });
    const dead = make(() => {
      throw new Error('ECONNRESET');
    });
    assert.deepEqual(await dead.adapter.poll(1), { status: 'running' });
  });
});

describe('plan runner', () => {
  const POLL_MS = 5;
  // an adapter whose poll() answers from a script, one answer per tick (the last one repeats)
  const scripted = (answers, submit = async () => ({ warnings: [] })) => {
    let tick = 0;
    return {
      polls: 0,
      submit,
      async poll() {
        this.polls += 1;
        const answer = answers[Math.min(tick++, answers.length - 1)];
        if (answer instanceof Error) throw answer;
        return answer;
      },
    };
  };
  const plannerOf = (adapter, timeoutS = 1) => ({ id: 'p', timeoutS, adapter });
  // Resolves with whatever onResult received
  const run = (runner, job) =>
    new Promise((resolve) => {
      runner.start({ id: 1, missionRequest: { id: 1 }, ...job, onResult: (plan, opts) => resolve({ plan, opts }) });
    });

  test('hands over the plan once, and stops polling', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = scripted([
      { status: 'running' },
      { status: 'done', plan: { route: [1] } },
      { status: 'done', plan: { route: [2] } },
    ]);
    const { plan, opts } = await run(runner, { planner: plannerOf(adapter) });
    assert.deepEqual(plan, { route: [1] });
    assert.equal(opts, undefined);
    assert.equal(runner.has(1), false);
    const polls = adapter.polls;
    await new Promise((r) => setTimeout(r, POLL_MS * 5));
    assert.equal(adapter.polls, polls, 'no poll after the plan');
  });

  test('Smart-Flies warns when it takes the request and with the plan: each warning is given once', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = createSmartFliesAdapter({
      url: 'http://sf.test',
      logger: quiet,
      fetchFn: async (url) => ({
        ok: true,
        status: 200,
        json: async () =>
          url.includes('/mission_request')
            ? { warnings: ['unknown model "x500"'] }
            : // the plan's file: the same one, with its quotes changed, and what it found while planning
              { results: { 1: { route: [1], warnings: ["unknown model 'x500'", 'uav_1: mode_yaw=2 not offered'] } } },
      }),
    });
    const { opts } = await run(runner, { planner: plannerOf(adapter) });
    assert.deepEqual(opts, { warnings: ["unknown model 'x500'", 'uav_1: mode_yaw=2 not offered'] });
  });

  test('a planner that never answers times out after its timeoutS', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = scripted([{ status: 'running' }]);
    const { plan, opts } = await run(runner, { planner: plannerOf(adapter, 0.02) }); // 20 ms / 5 ms = 4 ticks
    assert.equal(plan, null);
    assert.deepEqual(opts, { timedOut: true });
    assert.equal(adapter.polls, 4);
    assert.equal(runner.has(1), false);
  });

  test('a failed plan reports the planner reason at once', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = scripted([{ status: 'failed', error: 'Planner failed: infeasibility' }]);
    const { plan, opts } = await run(runner, { planner: plannerOf(adapter) });
    assert.equal(plan, null);
    assert.match(opts.errorMessage, /p could not plan.*infeasibility/);
    assert.equal(adapter.polls, 1);
  });

  test('a planner that refuses the request fails the mission without polling', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = scripted([{ status: 'running' }], async () => {
      throw new Error('Not a JSON');
    });
    const { plan, opts } = await run(runner, { planner: plannerOf(adapter) });
    assert.equal(plan, null);
    assert.match(opts.errorMessage, /rejected the request: Not a JSON/);
    assert.equal(runner.has(1), false);
    await new Promise((r) => setTimeout(r, POLL_MS * 3));
    assert.equal(adapter.polls, 0);
  });

  test('a poll that throws is one more attempt, not the end', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = scripted([new Error('socket hang up'), { status: 'done', plan: { route: [1] } }]);
    const { plan } = await run(runner, { planner: plannerOf(adapter) });
    assert.deepEqual(plan, { route: [1] });
  });

  test('a slow poll does not overlap with the next tick', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    let inFlight = 0;
    let maxInFlight = 0;
    let calls = 0;
    const adapter = {
      async submit() {
        return { warnings: [] };
      },
      async poll() {
        inFlight += 1;
        maxInFlight = Math.max(maxInFlight, inFlight);
        calls += 1;
        await new Promise((r) => setTimeout(r, POLL_MS * 4));
        inFlight -= 1;
        return calls >= 2 ? { status: 'done', plan: { route: [1] } } : { status: 'running' };
      },
    };
    await run(runner, { planner: plannerOf(adapter) });
    assert.equal(maxInFlight, 1);
  });

  test('cancel stops waiting and never calls onResult', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    let called = false;
    await runner.start({
      id: 1,
      planner: plannerOf(scripted([{ status: 'running' }])),
      missionRequest: { id: 1 },
      onResult: () => {
        called = true;
      },
    });
    assert.equal(runner.has(1), true);
    runner.cancel(1);
    await new Promise((r) => setTimeout(r, POLL_MS * 4));
    assert.equal(called, false);
    assert.equal(runner.has(1), false);
  });

  test('a plan that arrives after the mission was cancelled mid-poll is dropped', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    let called = false;
    const adapter = {
      async submit() {
        return { warnings: [] };
      },
      async poll() {
        await new Promise((r) => setTimeout(r, POLL_MS * 3));
        return { status: 'done', plan: { route: [1] } };
      },
    };
    await runner.start({
      id: 1,
      planner: plannerOf(adapter),
      missionRequest: { id: 1 },
      onResult: () => (called = true),
    });
    await new Promise((r) => setTimeout(r, POLL_MS * 2)); // a poll is in flight
    runner.cancel(1);
    await new Promise((r) => setTimeout(r, POLL_MS * 6));
    assert.equal(called, false);
  });

  test('a throwing onResult does not become an unhandled rejection', async () => {
    const runner = createPlanRunner({ pollMs: POLL_MS, log: quiet });
    const adapter = scripted([{ status: 'done', plan: { route: [1] } }]);
    let reached = false;
    await runner.start({
      id: 1,
      planner: plannerOf(adapter),
      missionRequest: { id: 1 },
      onResult: async () => {
        reached = true;
        throw new Error('bug in the caller');
      },
    });
    await new Promise((r) => setTimeout(r, POLL_MS * 6));
    assert.equal(reached, true);
    assert.equal(runner.has(1), false);
  });
});
