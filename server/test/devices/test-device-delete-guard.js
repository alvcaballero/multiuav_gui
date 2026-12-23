import { test, describe, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import { devicesController } from '../../controllers/devices.js';
import { DevicesModel } from '../../models/devices.js';
import { positionsModel } from '../../models/positions/positions.js';
import { flightHoldReason } from '../../models/vehicleStates.js';
import { ARM_STATE, FLIGHT_PHASE, DEVICE_STATUS } from '../../config/status.js';

// A device that is armed or off the ground is not removed (the GCS would stop watching it while it flies).
describe('flightHoldReason', () => {
  test('armed on the ground, or in any phase that is not the ground: held', () => {
    assert.equal(flightHoldReason({ armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.ON_GROUND }), 'armed');
    for (const flightPhase of [FLIGHT_PHASE.TAKEOFF, FLIGHT_PHASE.IN_AIR, FLIGHT_PHASE.LANDING]) {
      assert.match(flightHoldReason({ armState: ARM_STATE.DISARMED, flightPhase }), /in flight/);
    }
  });

  test('disarmed on the ground, UNKNOWN, or no telemetry at all: no claim', () => {
    assert.equal(flightHoldReason({ armState: ARM_STATE.DISARMED, flightPhase: FLIGHT_PHASE.ON_GROUND }), null);
    assert.equal(flightHoldReason({ armState: ARM_STATE.UNKNOWN, flightPhase: FLIGHT_PHASE.UNKNOWN }), null);
    assert.equal(flightHoldReason({}), null);
    assert.equal(flightHoldReason(undefined), null);
  });
});

describe('DELETE /devices/:id', () => {
  const real = { getById: DevicesModel.getById, remove: DevicesModel.delete, position: positionsModel.getByDeviceId };
  afterEach(() => {
    DevicesModel.getById = real.getById;
    DevicesModel.delete = real.remove;
    positionsModel.getByDeviceId = real.position;
  });

  function run({ status = DEVICE_STATUS.ONLINE, attributes }) {
    const removed = [];
    DevicesModel.getById = async () => ({ id: 7, name: 'x500_1', status });
    DevicesModel.delete = async ({ id }) => {
      removed.push(id);
      return { state: 'success' };
    };
    positionsModel.getByDeviceId = () => (attributes ? { attributes } : undefined);
    const res = {
      code: 200,
      body: null,
      status(c) {
        this.code = c;
        return this;
      },
      json(b) {
        this.body = b;
        return this;
      },
    };
    return devicesController.delete({ params: { id: '7' } }, res).then(() => ({ res, removed }));
  }

  test('online and in the air: 409, and nothing is removed', async () => {
    const { res, removed } = await run({ attributes: { armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.IN_AIR } });
    assert.equal(res.code, 409);
    assert.match(res.body.message, /x500_1 is armed/);
    assert.deepEqual(removed, []);
  });

  test('online, armed on the ground: also 409', async () => {
    const { res, removed } = await run({ attributes: { armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.ON_GROUND } });
    assert.equal(res.code, 409);
    assert.deepEqual(removed, []);
  });

  test('online, disarmed on the ground: removed', async () => {
    const { res, removed } = await run({ attributes: { armState: ARM_STATE.DISARMED, flightPhase: FLIGHT_PHASE.ON_GROUND } });
    assert.equal(res.code, 200);
    assert.deepEqual(removed, ['7']);
  });

  test('no telemetry yet: removed (nothing says it is flying)', async () => {
    const { res, removed } = await run({});
    assert.equal(res.code, 200);
    assert.deepEqual(removed, ['7']);
  });

  // An OFFLINE device sends nothing: its cached state is stale and must not make it impossible to remove.
  test('OFFLINE with a stale "in the air" in the cache: removed', async () => {
    const { res, removed } = await run({
      status: DEVICE_STATUS.OFFLINE,
      attributes: { armState: ARM_STATE.ARMED, flightPhase: FLIGHT_PHASE.IN_AIR },
    });
    assert.equal(res.code, 200);
    assert.deepEqual(removed, ['7']);
  });
});
