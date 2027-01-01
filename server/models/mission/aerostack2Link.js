import { missionLogger as logger } from '../../common/logger.js';
import { haversineMeters } from '../../common/geo.js';
import { ARM_STATE, FLIGHT_PHASE } from '../../config/status.js';
import { AS2_PLATFORM_STATE } from '../vehicleStates.js';
import { MISSION_UPDATE, encodeAerostack2Mission, homeSteps, landSteps } from './missionEncodeAerostack2.js';

// The conversation with Aerostack2's mission interpreter, and the watch over the plan it flies.
//
// Its orders go out on a topic, so nothing answers them: what came of one is read off `mission_status` (JSON every 2 s:
// how many items are pending and done, which one is current) and off the pose. That status alone cannot be trusted:
//   - It carries no mission id: an order is refused while something else runs, so what runs afterwards is ours.
//   - It counts as done an item its behaviour REFUSED (as2_python_api swallows GoalRejected): a mission whose takeoff
//     failed "finishes" in two seconds. So every item is also checked against where the drone has been.
//   - A plan somebody stopped goes back to N pending: never read as finished.
// A confirmation that does not arrive is a failure. Nothing is retried: an EXECUTE sent twice starts over.
//
// Order of a mission: LOAD (proves the interpreter is there and takes the plan) and later EXECUTE with the WHOLE plan and
// the same id, encoded again from where the drone stands then. EXECUTE replaces whatever the interpreter had, so a
// second mission starts clean. It arms, asks for offboard and takes off with no checks of its own.
//
// Dependencies are injected (`start`, from server.js): commands.js imports this, and the missions import commands.js.

const { EXECUTE, LOAD, PAUSE, RESUME, STOP } = MISSION_UPDATE;
const STATE_RUNNING = 1;
const STATE_PAUSED = 2;
const POSE_FRESH_MS = 3000;
const PLATFORM_FRESH_MS = 5000;
// How long after the position is back the status may still bring items that ended without it
const BLIND_LAG_MS = 5000;

// How close counts as there. go_to ends at 0.2 m in the local frame; the GPS the waypoint is compared with is worse.
const WAYPOINT_M = 5;
const POINT_M = 2;
const HEIGHT_M = 2;

const TAKE_OVER = 'take the drone over through the autopilot if needed';
// A takeoff cannot be stopped (EMERGENCY), so a refused one waits for the motors for as long as Aerostack2 runs.
const STILL_TAKING_OFF =
  'Aerostack2 keeps trying to take off: do NOT arm it by hand, it would climb. Restart Aerostack2 before trying again';

export class Aerostack2Link {
  loadTimeoutMs = 15000; // loading the python modules of the plan takes a few seconds the first time
  startTimeoutMs = 20000; // arming and offboard go first
  orderTimeoutMs = 8000; // under CONTROL_CONFIRM_TIMEOUT_MS, which waits for the answer
  statusSilentMs = 15000;
  problemMs = 3000; // a status is a photo between two items: a problem must last
  waitingMs = 10000; // an item that is current and never starts
  // Aerostack2 says disarmed when it asks for it, and PX4 does it about 3 s later. The next task must find it done.
  disarmedMs = 2000;
  disarmingMs = 15000;
  pollMs = 100;

  _links = new Map(); // deviceId → link (see _link)
  _lastId = 0;
  _deps = {};

  /**
   * @param {object} deps
   * @param {(p: {deviceId, message}) => void} deps.failMission - the task the device flies ends as an error
   * @param {(p: {deviceId, name}) => void} deps.finishMission - ... as completed
   * @param {(p: {deviceId, message}) => void} deps.stoppedMission - ... stopped by an order of the operator
   * @param {(p: {deviceId, wpReached: number}) => void} deps.progress
   * @param {(event: object) => void} deps.addEvent
   */
  start(deps) {
    this._deps = deps;
    clearInterval(this._timer);
    this._timer = setInterval(() => this.tick(), 1000);
    this._timer.unref?.();
  }

  stop() {
    clearInterval(this._timer);
  }

  _link(deviceId) {
    const id = Number(deviceId);
    let link = this._links.get(id);
    if (!link) {
      link = {
        deviceId: id,
        name: null,
        pose: null, // { x, y, z, at }
        fix: null, // { lat, lon, at }
        phase: FLIGHT_PHASE.UNKNOWN,
        platformState: null,
        platformAt: 0,
        armState: ARM_STATE.UNKNOWN,
        disarmedAt: null, // since when it says so without a break
        ground: null, // where it last stood on the ground, in the frame of the pose
        status: null, // { state, pending, done, current, at, seq }
        loaded: null, // { id, task }
        run: null, // the plan being watched
        executed: null, // { id, height } of the last EXECUTE: the only id a pause, a resume or a stop can name
        busy: null, // the order being confirmed
      };
      this._links.set(id, link);
    }
    return link;
  }

  // ─── telemetry ──────────────────────────────────────────────────────────────

  /** Every telemetry patch of the server. A device is followed from its first mission status on. */
  onPatch(patch, now = Date.now()) {
    if (patch?.deviceId == null) return;
    if (!patch.planStatus && !this._links.has(Number(patch.deviceId))) return;
    const link = this._link(patch.deviceId);
    if (patch.flightPhaseRaw !== undefined) {
      link.phase = patch.flightPhase;
      link.platformState = patch.flightPhaseRaw;
      link.armState = patch.armState;
      link.platformAt = now;
      link.disarmedAt = link.armState === ARM_STATE.DISARMED ? (link.disarmedAt ?? now) : null;
    }
    if (patch.latitude !== undefined) link.fix = { lat: patch.latitude, lon: patch.longitude, at: now };
    if (patch.localposition) {
      const { x, y, z } = patch.localposition;
      link.pose = { x, y, z, at: now };
      // Not while a plan runs: the first centimeters of a takeoff are still "on the ground".
      if (link.phase === FLIGHT_PHASE.ON_GROUND && !link.run) link.ground = { x, y, z };
    }
    if (patch.planStatus) {
      link.status = { ...patch.planStatus, at: now, seq: (link.status?.seq ?? 0) + 1 };
    }
    this._follow(link, now);
  }

  tick(now = Date.now()) {
    for (const link of this._links.values()) this._follow(link, now);
  }

  // ─── watching the plan ──────────────────────────────────────────────────────

  _reached(link, check, now) {
    const { pose, fix } = link;
    if (check.kind === 'land') {
      return (
        link.phase === FLIGHT_PHASE.ON_GROUND && link.disarmedAt != null && now - link.disarmedAt >= this.disarmedMs
      );
    }
    if (!pose || now - pose.at > POSE_FRESH_MS) return false;
    const heightOk = Math.abs(pose.z - check.z) <= HEIGHT_M;
    switch (check.kind) {
      case 'takeoff':
        return pose.z >= check.z - Math.min(1, check.height / 2);
      case 'point':
        return heightOk && Math.hypot(pose.x - check.x, pose.y - check.y) <= POINT_M;
      case 'waypoint':
        if (!heightOk || !fix || now - fix.at > POSE_FRESH_MS) return false;
        return haversineMeters(fix.lat, fix.lon, check.lat, check.lon) <= WAYPOINT_M;
      default:
        return false;
    }
  }

  /** The interpreter shows `run`: something is current, and it is the item this plan has there. */
  _started(run, status) {
    return (
      status.seq > run.sinceSeq &&
      status.current != null &&
      status.pending + status.done + 1 === run.steps.length &&
      status.current === run.steps[status.done].behavior
    );
  }

  /**
   * Without a position for a while a waypoint may have been passed unseen. The count of the interpreter is taken for it
   * only if there was time to fly there: without a position it also refuses items, in no time. Never for a takeoff nor a
   * landing, which the platform tells too.
   */
  _acceptUnseen(link, now) {
    const { run, status } = link;
    const lastAt = Math.min(link.pose?.at ?? 0, link.fix?.at ?? 0);
    if (now - lastAt > POSE_FRESH_MS) run.blind = { from: Math.min(run.blind?.from ?? lastAt, lastAt), to: now };
    if (!run.blind) return;
    if (now - run.blind.to > BLIND_LAG_MS) {
      run.blind = null;
      return;
    }
    const unseen = run.steps.slice(run.next, status.done);
    if (unseen.length === 0 || !unseen.every(({ check }) => check.kind === 'waypoint' || check.kind === 'point')) return;
    const legsMs = 1000 * unseen.reduce((sum, { check }) => sum + (check.legS ?? 0), 0);
    if (now - run.blind.from < legsMs / 2) return;
    const first = run.next + 1;
    run.next = status.done;
    run.blind = null;
    this._event(link, 'warning', `${run.label}: items ${first} to ${run.next} ended while the drone reported no position`);
  }

  _follow(link, now) {
    const { run, status } = link;
    if (!run) return;
    // The land item waits for the ones before it, so standing on the ground before taking off never counts as landed.
    while (run.next < run.steps.length && this._reached(link, run.steps[run.next].check, now)) run.next += 1;

    if (!run.confirmed) {
      if (!status || !this._started(run, status)) return;
      // The interpreter goes on to the takeoff even when PX4 refused to arm.
      if (status.current === 'takeoff' && link.armState !== ARM_STATE.ARMED) return;
      run.confirmed = true;
      if (run.abandoned) {
        // The GCS already said it failed. Its id is good now: it can be stopped.
        link.run = null;
        link.executed = { id: run.id, height: run.height };
        this._event(link, 'error', `Aerostack2 started ${run.label} after the GCS gave it up: the drone may be flying it`);
        return;
      }
    }

    this._acceptUnseen(link, now);
    this._report(link);
    const total = run.steps.length;
    if (!status.current && status.pending === 0 && status.done === total && run.next === total) {
      link.run = null;
      logger.info(`Aerostack2 ${link.name}: ${run.label} finished`);
      if (run.kind === 'mission') this._deps.finishMission?.({ deviceId: link.deviceId, name: link.name });
      return;
    }

    const problem = this._problem(link, now);
    if (problem?.key !== run.problem?.key) run.problem = problem && { ...problem, since: now, seq: status.seq };
    if (!run.problem) return;
    const { since, seq, afterMs } = run.problem;
    // At once, or seen in another status too and for long enough.
    if (afterMs !== 0 && (status.seq <= seq || now - since < afterMs)) return;
    if (this._canStop(link, problem.key, now)) this._failAndStop(link, problem.message);
    else this._fail(link, problem.message);
  }

  /**
   * Whether a plan that failed can be stopped: ours for sure, and between the takeoff and the landing, which cannot be
   * cut (_refuseCutting). The status is up to 2 s old, so close to the last point before the landing counts as landing.
   */
  _canStop(link, key, now) {
    const { run, status } = link;
    if (key !== 'skipped' && key !== 'waiting') return false;
    if (link.busy || link.executed?.id !== run.id) return false;
    if (link.phase !== FLIGHT_PHASE.IN_AIR || now - link.platformAt > PLATFORM_FRESH_MS) return false;
    if (!status.current || status.current === 'takeoff' || status.current === 'land') return false;
    const landsNext = run.steps[status.done + 1]?.behavior === 'land';
    return !(landsNext && this._reached(link, run.steps[status.done].check, now));
  }

  /** The task fails once it is known whether the drone stopped: what the GCS orders next (home) must not cross this. */
  async _failAndStop(link, message) {
    const { run } = link;
    const { seq } = link.status;
    link.run = null;
    link.busy = 'stop';
    let stopped = null;
    try {
      await run.publish({ missionId: run.id, action: STOP });
      stopped = await this._until(link, (s) => s.seq > seq && !s.current, this.orderTimeoutMs);
    } catch (err) {
      logger.error(`Aerostack2 ${link.name}: the failed plan could not be stopped: ${err.message}`);
    } finally {
      link.busy = null;
    }
    link.run = run; // what _fail closes
    this._fail(
      link,
      stopped
        ? `${message}. The GCS stopped the plan: the drone hovers, send it home or land it`
        : `${message}. The GCS could not confirm that the plan stopped: ${TAKE_OVER}`
    );
  }

  /** What says that the plan will not end well, or null. */
  _problem(link, now) {
    const { run, status } = link;
    const total = run.steps.length;
    const nameOf = (i) => `${run.steps[i].behavior} (item ${i + 1} of ${total})`;
    const lasting = (key, message, afterMs = this.problemMs) => ({ key, message, afterMs });
    if (link.platformState === AS2_PLATFORM_STATE.EMERGENCY) {
      return lasting('emergency', `Aerostack2 went into EMERGENCY and takes no more orders: ${TAKE_OVER}`, 0);
    }
    if (now - status.at > this.statusSilentMs) {
      // With no pose either it is the link that is down, and that has its own incident.
      if (!link.pose || now - link.pose.at > POSE_FRESH_MS) return null;
      return lasting('silent', 'Aerostack2\'s mission interpreter stopped answering: whether the mission goes on is not known', 0);
    }
    if (status.pending + status.done + (status.current ? 1 : 0) !== total) {
      return lasting('other', 'Aerostack2 is running another plan, not the one the GCS sent');
    }
    if (status.done > run.next) {
      const skipped = run.steps[run.next].check.kind;
      if (skipped === 'land' && link.phase === FLIGHT_PHASE.ON_GROUND) {
        return lasting('disarming', 'The drone landed but it does not disarm', this.disarmingMs);
      }
      const unarmed = skipped === 'takeoff' && link.armState !== ARM_STATE.ARMED ? '. The drone is not armed' : '';
      return lasting('skipped', `Aerostack2 ended ${nameOf(run.next)} without the drone doing it${unarmed}`);
    }
    if (!status.current && status.pending > 0) {
      return lasting('stopped', `The plan was stopped before ${nameOf(status.done)}, and not by the GCS`);
    }
    if (status.current && status.state !== STATE_RUNNING && status.state !== STATE_PAUSED) {
      return lasting('waiting', `Aerostack2 does not start ${nameOf(status.done)}`, this.waitingMs);
    }
    // The platform says "armed" for a moment when it asks for it, before PX4 answers.
    if (status.current === 'takeoff' && link.armState !== ARM_STATE.ARMED) {
      return lasting('unarmed', `The drone is not armed. ${STILL_TAKING_OFF}`);
    }
    return null;
  }

  /** wp_reached: the waypoints both the interpreter ended and the drone was at. */
  _report(link) {
    const { run, status } = link;
    if (run.kind !== 'mission') return;
    const sure = Math.min(run.next, status.done);
    const wpReached = run.steps.slice(0, sure).reduce((n, { check }) => (check.wp == null ? n : check.wp + 1), 0);
    if (wpReached === run.wpReached) return;
    run.wpReached = wpReached;
    this._deps.progress?.({ deviceId: link.deviceId, wpReached });
  }

  _fail(link, message) {
    const { run } = link;
    link.run = null;
    run.failed = message;
    this._event(link, 'error', `${run.label}: ${message}`);
    if (run.kind === 'mission') this._deps.failMission?.({ deviceId: link.deviceId, message });
  }

  _event(link, type, message) {
    logger.warn(`Aerostack2 ${link.name}: ${message}`);
    this._deps.addEvent?.({ type, deviceId: link.deviceId, attributes: { action: 'Aerostack2Mission', message } });
  }

  // ─── orders ─────────────────────────────────────────────────────────────────

  /**
   * One order of the GCS (commandRegistry.js), confirmed by the telemetry before it answers.
   * @param {object} ctx
   * @param {{id: number, name: string}} ctx.device
   * @param {string} ctx.order - load | start | pause | resume | stop | land | home
   * @param {object} [ctx.task] - of `load`
   * @param {(order: object) => Promise<object>} ctx.send - sends a MissionUpdate (msgEncode.js toMissionUpdate)
   * @returns {Promise<{state: string, msg: string, confirmed?: boolean}>}
   */
  async order({ device, order, task, send }) {
    const link = this._link(device.id);
    link.name = device.name;
    const refuse = (msg) => ({ state: 'error', msg });
    if (link.busy) return refuse(`Aerostack2 has not confirmed the last order yet (${link.busy})`);
    const status = link.status;
    if (!status || Date.now() - status.at > this.statusSilentMs) {
      return refuse(
        "Aerostack2's mission interpreter is not answering (no mission_status): is its adapter running for this drone?"
      );
    }
    if (link.platformState === AS2_PLATFORM_STATE.EMERGENCY) {
      return refuse(`Aerostack2 is in EMERGENCY and takes no orders, not even to land: ${TAKE_OVER}`);
    }
    link.busy = order;
    try {
      const publish = (message) => this._publish(send, { droneId: device.name, ...message });
      switch (order) {
        case 'load':
          return await this._load(link, task, publish);
        case 'start':
          return await this._start(link, publish);
        case 'pause':
        case 'resume':
        case 'stop':
          return await this._control(link, order, publish);
        case 'land':
        case 'home':
          return await this._return(link, order, publish);
        default:
          return refuse(`Aerostack2 has no order '${order}'`);
      }
    } catch (err) {
      return refuse(err.message);
    } finally {
      link.busy = null;
    }
  }

  async _publish(send, message) {
    const response = await send(message);
    if (response?.state !== 'success') throw new Error(response?.msg ?? 'The order could not be sent');
  }

  /** The status once `check` holds, null when it does not in time. */
  async _until(link, check, timeoutMs) {
    const end = Date.now() + timeoutMs;
    for (;;) {
      if (check(link.status)) return link.status;
      if (Date.now() >= end) return null;
      await new Promise((resolve) => setTimeout(resolve, this.pollMs));
    }
  }

  /** The drone as the encoder needs it; what is not fresh is not known. */
  _stateOf(link, now = Date.now()) {
    const { pose, ground } = link;
    const platformKnown = now - link.platformAt <= PLATFORM_FRESH_MS;
    return {
      pose: pose && now - pose.at <= POSE_FRESH_MS ? { x: pose.x, y: pose.y, z: pose.z } : null,
      phase: platformKnown ? link.phase : FLIGHT_PHASE.UNKNOWN,
      platformState: link.platformState,
      ground,
      fix: link.fix,
    };
  }

  // int32, never repeated: from the clock, so it goes on after a restart.
  _nextId() {
    this._lastId = Math.max(this._lastId + 1, Math.floor(Date.now() / 1000));
    return this._lastId;
  }

  async _load(link, task, publish) {
    if (link.status.current) throw new Error('Aerostack2 is still flying another plan: stop it before loading this one');
    const { steps } = encodeAerostack2Mission(task, this._stateOf(link));
    const id = this._nextId();
    const { seq } = link.status;
    // With another plan in it the interpreter keeps showing that one: all it can prove is that it is still alive.
    const empty = link.status.pending + link.status.done === 0;
    link.loaded = null;
    link.run = null;
    await publish({ missionId: id, action: LOAD, steps });
    const seen = await this._until(
      link,
      (s) => (empty ? s.seq > seq && s.pending === steps.length && s.done === 0 : s.seq > seq + 1),
      this.loadTimeoutMs
    );
    if (!seen) throw new Error('Aerostack2 did not confirm the load: look at its mission interpreter');
    link.loaded = { id, task };
    this._deps.progress?.({ deviceId: link.deviceId, wpReached: 0 });
    return { state: 'success', msg: `Mission loaded in Aerostack2 (${steps.length} steps)` };
  }

  /** Sends a whole plan and waits to see it running. */
  async _execute(link, { id, steps, kind, label, height }, publish, timeoutMs) {
    const run = {
      id,
      steps,
      kind, // 'mission' has a task of the GCS behind it, 'order' (land, home) does not
      label,
      publish, // to stop it if it fails
      height, // of the first waypoint over the takeoff: how high it goes home at least
      next: 0, // first step not seen done
      wpReached: 0,
      confirmed: false,
      abandoned: false,
      blind: null, // { from, to }: the last time without a position
      failed: null,
      problem: null,
      sinceSeq: link.status.seq,
    };
    // A status that was already on its way when this went out still shows the plan it replaces.
    if (link.status.current) run.sinceSeq += 1;
    const before = { run: link.run, executed: link.executed };
    link.run = run;
    link.executed = { id, height };
    try {
      await publish({ missionId: id, action: EXECUTE, steps });
    } catch (err) {
      Object.assign(link, before);
      throw err;
    }
    if (await this._until(link, () => run.confirmed, timeoutMs)) {
      if (run.failed) throw new Error(run.failed);
      return true;
    }
    // Not known which of the two it flies: an id the interpreter never got would kill it, so the old one stays, and the
    // plan before is watched again (it fails if it was replaced after all).
    link.executed = before.executed;
    if (before.run) link.run = before.run;
    else run.abandoned = true;
    return false;
  }

  async _start(link, publish) {
    const { loaded } = link;
    if (!loaded) throw new Error('No mission loaded in this drone since the GCS started: load it again');
    if (link.status.current) throw new Error('Aerostack2 is already flying a plan');
    const plan = encodeAerostack2Mission(loaded.task, this._stateOf(link));
    link.ground = { ...plan.ground };
    const started = await this._execute(
      link,
      { id: loaded.id, steps: plan.steps, kind: 'mission', label: 'the mission', height: plan.height },
      publish,
      this.startTimeoutMs
    );
    if (started) return { state: 'success', msg: 'Mission running in Aerostack2', confirmed: true };
    if (plan.takesOff && link.armState !== ARM_STATE.ARMED) {
      if (link.status.current === 'takeoff') throw new Error(`The drone did not arm. ${STILL_TAKING_OFF}`);
      throw new Error(
        'The drone did not arm. PX4 refuses to while it is still in Offboard from the last flight: change its mode ' +
          'through the autopilot and try again'
      );
    }
    throw new Error(`Aerostack2 did not show the mission running. It may still start: watch the drone, ${TAKE_OVER}`);
  }

  /** Taking off and landing cannot be cut: Aerostack2 goes into EMERGENCY and never leaves it. */
  _refuseCutting(link, what) {
    const { current, state } = link.status;
    const next = link.run?.steps[link.run.next]?.behavior;
    if (link.phase === FLIGHT_PHASE.TAKEOFF || current === 'takeoff') {
      throw new Error(`Not possible to ${what} while it takes off: Aerostack2 would go into EMERGENCY. Wait for the climb to end`);
    }
    if (link.phase === FLIGHT_PHASE.LANDING || current === 'land' || (next === 'land' && state !== STATE_PAUSED)) {
      throw new Error(`Not possible to ${what}: it is landing, or about to, and cutting it puts Aerostack2 in EMERGENCY`);
    }
  }

  async _control(link, order, publish) {
    const { status, executed } = link;
    if (!status.current) throw new Error(`Aerostack2 is flying no plan to ${order}`);
    if (!executed) throw new Error(`This plan was not started by the GCS since it runs: it cannot ${order} it`);
    if (order === 'pause') {
      if (status.current === 'takeoff') throw new Error('Aerostack2 cannot pause a takeoff: wait for the climb to end');
      if (status.state === STATE_PAUSED) return { state: 'success', msg: 'Already paused', confirmed: true };
    }
    if (order === 'resume' && status.state !== STATE_PAUSED) throw new Error('Aerostack2 is not paused');
    const { run } = link;
    if (order === 'stop') this._refuseCutting(link, 'stop');

    const { seq } = status;
    await publish({ missionId: executed.id, action: { pause: PAUSE, resume: RESUME, stop: STOP }[order] });
    if (order === 'stop') link.run = null; // from here a plan that stops is what was asked
    const obeyed = {
      pause: (s) => s.current && s.state === STATE_PAUSED,
      resume: (s) => s.current && s.state === STATE_RUNNING,
      stop: (s) => !s.current,
    }[order];
    if (!(await this._until(link, (s) => s.seq > seq && obeyed(s), this.orderTimeoutMs))) {
      if (order === 'stop') link.run = run;
      throw new Error(`Aerostack2 did not confirm the ${order}: ${TAKE_OVER}`);
    }
    if (order === 'stop') this._stopped(link, run, 'Mission stopped by the operator');
    return { state: 'success', msg: `Aerostack2: ${order} confirmed`, confirmed: true };
  }

  _stopped(link, run, message) {
    if (run?.kind === 'mission') this._deps.stoppedMission?.({ deviceId: link.deviceId, message });
  }

  async _return(link, order, publish) {
    const what = order === 'home' ? 'return home' : 'land';
    const { pose, phase, ground } = this._stateOf(link);
    this._refuseCutting(link, what);
    if (phase !== FLIGHT_PHASE.IN_AIR) throw new Error(`The drone is not known to be flying (${phase}): nothing to ${what}`);
    if (order === 'home' && !pose) throw new Error('No recent local position: it cannot be sent home. Land it instead');
    if (order === 'home' && !ground) {
      throw new Error('The GCS did not see this drone take off, so it does not know where home is: land it instead');
    }
    const height = link.executed?.height;
    const steps = order === 'home' ? homeSteps({ pose, ground, height }) : landSteps();
    const { run } = link;
    const label = order === 'home' ? 'the return home' : 'the landing';
    const started = await this._execute(
      link,
      { id: this._nextId(), steps, kind: 'order', label, height },
      publish,
      this.orderTimeoutMs
    );
    if (!started) throw new Error(`Aerostack2 did not confirm ${label}: ${TAKE_OVER}`);
    this._stopped(link, run, `Mission cut by an order to ${what}`);
    return { state: 'success', msg: `Aerostack2: ${label} is under way`, confirmed: true };
  }
}

export const aerostack2Link = new Aerostack2Link();
