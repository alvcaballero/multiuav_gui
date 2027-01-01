import { test, describe, beforeEach } from 'node:test';
import assert from 'node:assert/strict';
import { Aerostack2Link, aerostack2Link } from '../../models/mission/aerostack2Link.js';
import { MISSION_UPDATE } from '../../models/mission/missionEncodeAerostack2.js';
import { commandsModel } from '../../models/commands/commands.js';
import { registerGateway } from '../../models/gateways/registry.js';
import { devicesController } from '../../controllers/devices.js';
import { positionsController } from '../../controllers/positions.js';
import { eventsController } from '../../controllers/events.js';
import { CommandType } from '../../config/commandTypes.js';

// The orders of an Aerostack2 mission and how its end is told, against a fake interpreter that behaves as the code of
// as2_python_api does. `step` is the only clock: every patch goes in with a time of its own.

const { EXECUTE, LOAD, PAUSE, RESUME, STOP } = MISSION_UPDATE;
const DEVICE = { id: 1, name: 'drone0' };
const TASK = {
  task_id: 'T1',
  device: 'drone0',
  params: { idle_vel: 5, mode_landing: 2 },
  wp: [{ pos: [37.41, -6.0, 10] }, { pos: [37.411, -6.0, 10] }],
}; // takeoff, go_to_gps, go_to_gps, land

let link;
let calls; // what the link told the rest of the GCS
let sent;
let offset; // ms added to the real clock, so what must last can be seen to

const now = () => Date.now() + offset;
const patch = (p) => link.onPatch({ deviceId: 1, ...p }, now());
const pose = (z, x = 0, y = 0) => patch({ localposition: { x, y, z } });
const gps = (latitude) => patch({ latitude, longitude: -6.0 });
const PHASES = { '-1': 'UNKNOWN', 0: 'ON_GROUND', 1: 'ON_GROUND', 2: 'TAKEOFF', 3: 'IN_AIR', 4: 'LANDING' };
const platform = (state, armed = state >= 2) =>
  patch({ flightPhaseRaw: state, flightPhase: PHASES[state], armState: armed ? 'ARMED' : 'DISARMED' });
const status = (pending, done, current = null, state = current ? 1 : 0) =>
  patch({ planStatus: { state, pending, done, current } });
const wait = (ms) => (offset += ms);
/** Time goes by with the drone still, reporting its position all along. */
const hold = (ms, z, latitude = 37.41) => {
  for (let t = 0; t < ms; t += 1000) {
    wait(1000);
    gps(latitude);
    pose(z);
  }
};

const send = async (order) => {
  sent.push(order);
  interpreter?.(order);
  return { state: 'success', msg: 'published' };
};
let interpreter = null; // what the fake one does with each message
const order = (name, extra = {}) => link.order({ device: DEVICE, order: name, send, ...extra });

/** Answers a load with its plan pending and an execute with the first item running. */
const obedient = ({ action, steps }) => {
  if (action === LOAD) status(steps.length, 0);
  if (action === EXECUTE) {
    platform(steps[0].behavior === 'takeoff' ? 2 : 3);
    status(steps.length - 1, 0, steps[0].behavior);
  }
};

beforeEach(() => {
  calls = { failed: [], finished: [], stopped: [], progress: [], events: [] };
  sent = [];
  offset = 0;
  interpreter = obedient;
  link = new Aerostack2Link();
  Object.assign(link, { loadTimeoutMs: 40, startTimeoutMs: 40, orderTimeoutMs: 40, pollMs: 5 });
  link.start({
    failMission: (e) => calls.failed.push(e.message),
    finishMission: (e) => calls.finished.push(e),
    stoppedMission: (e) => calls.stopped.push(e.message),
    progress: (e) => calls.progress.push(e.wpReached),
    addEvent: (e) => calls.events.push(`${e.type}: ${e.attributes.message}`),
  });
  link.stop(); // no timer: the tests call tick()
  status(0, 0); // the first one: the device speaks Aerostack2
  platform(0);
  pose(0.1);
  gps(37.41);
});

const loadAndStart = async (task = TASK) => {
  assert.equal((await order('load', { task })).state, 'success');
  const r = await order('start');
  assert.equal(r.state, 'success', r.msg);
};
const climbed = () => {
  pose(10.1);
  platform(3);
  status(2, 1, 'go_to_gps');
};
const flyToTheEnd = () => {
  climbed();
  status(1, 2, 'go_to_gps');
  gps(37.411);
  pose(10.1);
  status(0, 3, 'land');
  platform(4);
  pose(0.1);
  platform(1);
  platform(0);
  status(0, 4);
  wait(2500); // disarmed for good
  link.tick(now());
};

describe('a mission', () => {
  test('LOAD, then EXECUTE with the whole plan and the same id', async () => {
    await loadAndStart();
    assert.deepEqual(sent.map((s) => s.action), [LOAD, EXECUTE]);
    assert.equal(sent[0].missionId, sent[1].missionId);
    assert.deepEqual(sent[1].steps, sent[0].steps);
    assert.equal(sent[1].droneId, 'drone0');
  });

  test('flown whole: the waypoints advance and it ends as finished, once', async () => {
    await loadAndStart();
    flyToTheEnd();
    assert.deepEqual(calls.progress, [0, 1, 2]);
    assert.deepEqual(calls.finished, [{ deviceId: 1, name: 'drone0' }]);
    status(0, 4);
    assert.equal(calls.finished.length, 1);
    assert.deepEqual([calls.failed, calls.stopped, calls.events], [[], [], []]);
  });

  const landedNotDisarmed = async () => {
    await loadAndStart();
    climbed();
    status(1, 2, 'go_to_gps');
    gps(37.411);
    pose(10.1);
    status(0, 3, 'land');
    platform(4);
    pose(0.1);
    platform(0); // what it asks for...
    status(0, 4);
    wait(300);
    platform(0, true); // ...and what PX4 says
    wait(4000);
    platform(0, true);
    status(0, 4);
    assert.deepEqual([calls.finished, calls.failed], [[], []]);
  };

  test('landed, it ends when PX4 disarms and not when Aerostack2 asks for it', async () => {
    await landedNotDisarmed();
    platform(0);
    link.tick(now());
    assert.equal(calls.finished.length, 0);
    wait(2000);
    link.tick(now());
    assert.deepEqual([calls.finished.length, calls.failed], [1, []]);
  });

  test('landed and never disarmed is a failure', async () => {
    await landedNotDisarmed();
    for (let t = 0; t < 15000; t += 5000) {
      wait(5000);
      platform(0, true);
      status(0, 4);
    }
    assert.match(calls.failed[0], /does not disarm/);
  });

  test('a second one is encoded again from where the drone stands then, with an id of its own', async () => {
    await loadAndStart();
    flyToTheEnd();
    pose(-0.1, 30, 0);
    interpreter = (o) => {
      if (o.action === LOAD) {
        status(0, 4); // it keeps showing the plan before
        status(0, 4);
      } else obedient(o);
    };
    await loadAndStart({ ...TASK, params: { mode_landing: 1 } });
    assert.ok(sent[3].missionId > sent[1].missionId);
    assert.equal(sent[3].steps[1].args.alt, 9.9);
    const { x, z } = sent[3].steps.at(-2).args;
    assert.deepEqual([x, z], [30, 9.9], 'home is the last takeoff');
  });

  test('a load moved to other ground before the start is flown from the new one', async () => {
    await order('load', { task: TASK });
    pose(0);
    await order('start');
    assert.equal(sent[1].steps[1].args.alt, 10);
  });
});

describe('a mission that does not end well', () => {
  test('items refused by their behaviours: all "done" in a moment is a failure, not a finish', async () => {
    await loadAndStart();
    platform(0);
    status(0, 4);
    hold(4000, 0.1);
    status(0, 4);
    assert.deepEqual(calls.finished, []);
    assert.equal(calls.failed.length, 1);
    assert.match(calls.failed[0], /takeoff \(item 1 of 4\) without the drone doing it.*not armed/);
  });

  test('a waypoint skipped in the middle', async () => {
    await loadAndStart();
    climbed();
    status(0, 3, 'land'); // go_to 2 refused: the drone is still over the first
    hold(4000, 10.1);
    status(0, 3, 'land');
    assert.match(calls.failed[0], /item 3 of 4/);
    assert.deepEqual(calls.progress.at(-1), 1);
  });

  test('a photo between two items is not a failure', async () => {
    await loadAndStart();
    platform(3);
    status(2, 1, 'go_to_gps'); // says it climbed a moment before the pose does
    pose(10.1);
    wait(4000);
    pose(10.1);
    gps(37.41);
    status(2, 1, 'go_to_gps');
    assert.deepEqual(calls.failed, []);
  });

  test('stopped by somebody else', async () => {
    await loadAndStart();
    climbed();
    status(4, 0);
    wait(4000);
    pose(10.1);
    status(4, 0);
    assert.match(calls.failed[0], /stopped before .* not by the GCS/);
    assert.deepEqual(calls.finished, []);
  });

  test('another plan in its place', async () => {
    await loadAndStart();
    climbed();
    status(1, 0, 'go_to');
    wait(4000);
    pose(10.1);
    status(1, 0, 'go_to');
    assert.match(calls.failed[0], /another plan/);
  });

  test('EMERGENCY fails at once and says the way out; then no order is taken', async () => {
    await loadAndStart();
    platform(-1);
    assert.match(calls.failed[0], /EMERGENCY.*autopilot/);
    const r = await order('land');
    assert.equal(r.state, 'error');
    assert.match(r.msg, /not even to land.*autopilot/);
  });

  test('the interpreter goes silent while the drone still reports: lost, never finished', async () => {
    await loadAndStart();
    climbed();
    wait(16000);
    pose(10.1);
    assert.match(calls.failed[0], /stopped answering/);
    assert.deepEqual(calls.finished, []);
  });

  test('everything goes silent: that is the link, and the task is not touched', async () => {
    await loadAndStart();
    climbed();
    wait(60000);
    link.tick(now());
    assert.deepEqual(calls.failed, []);
  });

  test('a waypoint passed while there was no position counts, and says so', async () => {
    await loadAndStart();
    climbed();
    wait(5000);
    link.tick(now());
    wait(10000); // 111 m at 5 m/s
    status(0, 3, 'land');
    pose(9);
    assert.deepEqual(calls.failed, []);
    assert.match(calls.events[0], /warning.*reported no position/);
    assert.equal(calls.progress.at(-1), 2);
  });

  test('without a position and with no time to have flown there, it was refused: a failure', async () => {
    await loadAndStart({ ...TASK, params: { idle_vel: 5, mode_landing: 0 } });
    pose(10.1);
    platform(3);
    status(1, 1, 'go_to_gps');
    wait(4000);
    status(0, 3); // both refused: no localization
    hold(9000, 10.1);
    status(0, 3);
    assert.deepEqual(calls.finished, []);
    assert.match(calls.failed[0], /item 3 of 3/);
  });

  test('an item that never starts', async () => {
    await loadAndStart();
    climbed();
    status(1, 2, 'go_to_gps', 0);
    wait(11000);
    pose(10.1);
    gps(37.41);
    status(1, 2, 'go_to_gps', 0);
    await settled();
    assert.match(calls.failed[0], /does not start go_to_gps/);
  });
});

/** Until the GCS knows what came of the STOP it sent (orderTimeoutMs is 40 here). */
const settled = () => new Promise((resolve) => setTimeout(resolve, 80));

describe('a plan that fails in flight is stopped', () => {
  // Three waypoints: the second is refused and it goes on to the third.
  const LONG = { ...TASK, wp: [...TASK.wp, { pos: [37.412, -6.0, 10] }] };
  const skipSecond = async (latitude = 37.41) => {
    await loadAndStart(LONG);
    pose(10.1);
    platform(3);
    status(3, 1, 'go_to_gps');
    sent.length = 0;
    status(1, 3, 'go_to_gps');
    hold(4000, 10.1, latitude);
    platform(3);
  };

  test('once, with its id, and the task fails saying that it hovers; it can go home then', async () => {
    interpreter = (o) => (o.action === STOP ? status(5, 0) : obedient(o));
    await skipSecond();
    const { id } = link._links.get(1).executed;
    status(1, 3, 'go_to_gps');
    await settled();
    assert.deepEqual(sent.map((s) => [s.action, s.missionId]), [[STOP, id]]);
    assert.equal(calls.failed.length, 1);
    assert.match(calls.failed[0], /item 3 of 5.*stopped the plan: the drone hovers/);
    assert.deepEqual([calls.stopped, calls.finished], [[], []]);
    offset = 0;
    pose(10.1);
    platform(3);
    status(5, 0);
    assert.equal((await order('home')).state, 'success');
  });

  test('a stop nobody confirms is told', async () => {
    await skipSecond();
    interpreter = null;
    status(1, 3, 'go_to_gps');
    await settled();
    assert.match(calls.failed[0], /could not confirm that the plan stopped.*autopilot/);
  });

  test('never when it lands or is about to', async () => {
    await skipSecond(37.412); // over the last one
    status(1, 3, 'go_to_gps');
    await settled();
    assert.equal(calls.failed.length, 1);
    assert.deepEqual(sent, []);
  });

  test('never when the plan is not ours', async () => {
    await loadAndStart(LONG);
    climbed();
    sent.length = 0;
    status(1, 0, 'go_to');
    hold(4000, 10.1);
    platform(3);
    status(1, 0, 'go_to');
    await settled();
    assert.match(calls.failed[0], /another plan/);
    assert.deepEqual(sent, []);
  });
});

describe('what is not confirmed is a failure', () => {
  test('the load', async () => {
    interpreter = null;
    const r = await order('load', { task: TASK });
    assert.equal(r.state, 'error');
    assert.match(r.msg, /did not confirm the load/);
    assert.match((await order('start')).msg, /No mission loaded/);
  });

  test('the start, saying it did not arm; one that starts later is told', async () => {
    await order('load', { task: TASK });
    interpreter = null;
    const r = await order('start');
    assert.equal(r.state, 'error');
    assert.match(r.msg, /did not arm.*Offboard/);
    assert.equal(sent.filter((s) => s.action === EXECUTE).length, 1, 'never retried');
    platform(2);
    status(3, 0, 'takeoff');
    assert.match(calls.events[0], /error.*after the GCS gave it up/);
    assert.deepEqual(calls.finished, []);
  });

  test('a takeoff that runs without arming is not a start', async () => {
    await order('load', { task: TASK });
    interpreter = () => {
      platform(2, false);
      status(3, 0, 'takeoff');
    };
    const r = await order('start');
    assert.equal(r.state, 'error');
    assert.match(r.msg, /did not arm.*do NOT arm it by hand/);
    platform(2, true);
    assert.match(calls.events[0], /error.*after the GCS gave it up/);
  });

  test('armed only for a moment: the mission fails while the takeoff still "runs"', async () => {
    await loadAndStart();
    platform(2, false);
    status(3, 0, 'takeoff');
    hold(4000, 0.1);
    status(3, 0, 'takeoff');
    assert.match(calls.failed[0], /not armed.*Restart Aerostack2/);
  });

  test('a silent interpreter gets nothing', async () => {
    link = new Aerostack2Link();
    const r = await order('load', { task: TASK });
    assert.match(r.msg, /not answering/);
    assert.equal(sent.length, 0);
  });

  test('a refused encode sends nothing', async () => {
    const r = await order('load', { task: { ...TASK, altitude_ref: 'amsl' } });
    assert.match(r.msg, /over the sea/);
    assert.equal(sent.length, 0);
  });

  test('a load over a plan that runs is refused', async () => {
    await loadAndStart();
    assert.match((await order('load', { task: TASK })).msg, /still flying another plan/);
  });
});

describe('orders in flight', () => {
  const inFlight = async () => {
    await loadAndStart();
    climbed();
    sent.length = 0;
  };

  test('pause and resume, with the id of the mission', async () => {
    await inFlight();
    const id = link._links.get(1).executed.id;
    interpreter = () => status(2, 1, 'go_to_gps', 2);
    assert.equal((await order('pause')).confirmed, true);
    interpreter = () => status(2, 1, 'go_to_gps', 1);
    assert.equal((await order('resume')).state, 'success');
    assert.deepEqual(sent.map((s) => [s.action, s.missionId]), [
      [PAUSE, id],
      [RESUME, id],
    ]);
    interpreter = null;
    assert.match((await order('pause')).msg, /did not confirm the pause/);
  });

  test('stop, and a second mission after it', async () => {
    await inFlight();
    interpreter = () => status(4, 0);
    assert.equal((await order('stop')).state, 'success');
    assert.equal(sent[0].action, STOP);
    assert.deepEqual(calls.stopped, ['Mission stopped by the operator']);
    wait(4000);
    pose(10.1);
    status(4, 0);
    assert.deepEqual([calls.failed, calls.finished], [[], []]);

    offset = 0;
    pose(10.1, 40, 0);
    platform(3);
    status(4, 0);
    interpreter = (o) => {
      if (o.action === LOAD) {
        status(4, 0);
        status(4, 0);
      } else obedient(o);
    };
    await loadAndStart();
    assert.deepEqual(sent.at(-1).steps.map((s) => s.behavior), ['go_to_gps', 'go_to_gps', 'land'], 'it is already up');
    assert.equal(sent.at(-1).steps[0].args.alt, 10.1, 'over the ground it took off from');
  });

  test('nothing cuts a takeoff nor a landing: it would put Aerostack2 in EMERGENCY', async () => {
    await loadAndStart();
    sent.length = 0;
    for (const name of ['stop', 'land', 'home']) assert.match((await order(name)).msg, /EMERGENCY/, name);
    assert.match((await order('pause')).msg, /cannot pause a takeoff/);
    climbed();
    status(1, 2, 'go_to_gps');
    gps(37.411); // over the last one: the landing may start before the next status
    for (const name of ['stop', 'land', 'home']) assert.match((await order(name)).msg, /EMERGENCY/, name);
    assert.equal(sent.length, 0);
  });

  test('return home goes to the last takeoff and closes the mission as stopped', async () => {
    await inFlight();
    pose(10.1, 80, 5);
    interpreter = (o) => {
      status(2, 1, 'go_to_gps'); // already on its way: still the plan it replaces
      obedient(o);
    };
    const r = await order('home');
    assert.deepEqual([r.state, r.confirmed], ['success', true]);
    const [{ action, steps }] = sent;
    assert.equal(action, EXECUTE);
    assert.deepEqual(steps.map((s) => s.behavior), ['go_to', 'land']);
    assert.deepEqual([steps[0].args.x, steps[0].args.y, steps[0].args.z], [0, 0, 10.1]);
    assert.match(calls.stopped[0], /return home/);
    // It lands: that is not the end of a mission.
    pose(10.1);
    platform(1);
    status(0, 2);
    assert.deepEqual([calls.finished, calls.failed], [[], []]);
  });

  test('home needs to have seen the takeoff, landing does not', async () => {
    link._links.get(1).ground = null;
    platform(3);
    status(0, 0);
    assert.match((await order('home')).msg, /land it instead/);
    assert.equal((await order('land')).state, 'success');
  });

  test('an unconfirmed return leaves the mission watched', async () => {
    await inFlight();
    interpreter = null;
    assert.match((await order('home')).msg, /did not confirm/);
    assert.deepEqual(calls.stopped, []);
    status(1, 2, 'go_to_gps');
    gps(37.411);
    pose(10.1);
    status(0, 3, 'land');
    platform(1);
    status(0, 4);
    wait(2500);
    link.tick(now());
    assert.equal(calls.finished.length, 1);
  });

  test('without the id of the plan (the GCS restarted) stop is refused: an unknown one kills the interpreter', async () => {
    platform(3);
    status(1, 2, 'go_to_gps');
    assert.match((await order('stop')).msg, /not started by the GCS/);
    assert.equal(sent.length, 0);
  });

  test('one order at a time', async () => {
    interpreter = null;
    const first = order('load', { task: TASK });
    assert.match((await order('start')).msg, /not confirmed the last order/);
    await first;
  });
});

describe('through sendCommand', () => {
  test('the orders reach the gateway as MissionUpdate, on the topic of the interface', async () => {
    const out = [];
    registerGateway({
      protocol: 'test',
      sendCommand: async (call) => {
        out.push(call);
        aerostack2Link.onPatch({ deviceId: 9, planStatus: { state: 0, pending: 4, done: 0, current: null } });
        return { state: 'success', msg: 'published' };
      },
    });
    const originals = [devicesController.getDevice, positionsController.getByDeviceId, eventsController.addEvent];
    devicesController.getDevice = async () => ({
      id: 9,
      name: 'drone0',
      category: 'aerostack2',
      deviceModel: 'x500',
      protocol: 'test',
      attributes: {},
    });
    positionsController.getByDeviceId = () => ({ attributes: { batteryLevel: 90 } });
    eventsController.addEvent = async () => {};
    try {
      const load = () =>
        commandsModel.sendCommand({ deviceId: 9, type: CommandType.LOAD_MISSION, attributes: { version: '4', tasks: [TASK] } });
      const refused = await load();
      assert.equal(refused.state, 'error');
      assert.match(refused.msg, /not answering/);

      aerostack2Link.onPatch({ deviceId: 9, planStatus: { state: 0, pending: 0, done: 0, current: null } });
      aerostack2Link.onPatch({ deviceId: 9, flightPhaseRaw: 0, flightPhase: 'ON_GROUND', armState: 'DISARMED' });
      aerostack2Link.onPatch({ deviceId: 9, localposition: { x: 0, y: 0, z: 0 } });
      const r = await load();
      assert.equal(r.state, 'success', r.msg);
      assert.deepEqual(out[0].endpoint, {
        block: 'publishers',
        key: 'configure_mission',
        msgType: 'as2_msgs/msg/MissionUpdate',
      });
      assert.equal(out[0].message.drone_id, 'drone0');
      assert.equal(out[0].message.action, LOAD);
      assert.equal(JSON.parse(out[0].message.mission).plan.length, 4);
    } finally {
      [devicesController.getDevice, positionsController.getByDeviceId, eventsController.addEvent] = originals;
    }
  });
});
