import { test } from 'node:test';
import assert from 'node:assert/strict';
import { sendToDevices } from '../../../client/src/common/util/sendToDevices.js';

const devices = { 1: { id: 1, name: 'uav_1' }, 2: { id: 2, name: 'uav_2' }, 3: { id: 3, name: 'uav_3' } };
const answer = (body, ok = true, status = 200) => ({
  ok,
  status,
  json: async () => body,
  text: async () => (typeof body === 'string' ? body : ''),
});

test('resolves when every device takes the command', async () => {
  const sent = [];
  await sendToDevices(devices, 'StopMission', async (url, { body }) => {
    sent.push(JSON.parse(body));
    return answer({ state: 'success' });
  });
  assert.deepEqual(
    sent.map((s) => s.deviceId),
    [1, 2, 3]
  );
});

test('names the devices that refused or could not be reached, after trying all of them', async () => {
  let calls = 0;
  const fetchImpl = async (url, { body }) => {
    calls += 1;
    const { deviceId } = JSON.parse(body);
    if (deviceId === 1) return answer({ state: 'error', msg: 'not connected' });
    if (deviceId === 2) return answer('', false, 500);
    return answer({ state: 'success' });
  };
  await assert.rejects(sendToDevices(devices, 'StopMission', fetchImpl), {
    message: 'StopMission failed. uav_1: not connected; uav_2: HTTP 500',
  });
  assert.equal(calls, 3);
});
