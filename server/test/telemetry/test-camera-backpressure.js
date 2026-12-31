import { test, after } from 'node:test';
import assert from 'node:assert/strict';
import { websocketController } from '../../controllers/websocket.js';

const fakeSocket = (bufferedAmount, readyState = 1) => ({
  bufferedAmount,
  readyState,
  sent: [],
  send(data) {
    this.sent.push(data);
  },
});

const sockets = {
  idle: fakeSocket(0),
  atLimit: fakeSocket(websocketController.MAX_CAMERA_BUFFERED_BYTES),
  behind: fakeSocket(websocketController.MAX_CAMERA_BUFFERED_BYTES + 1),
  closing: fakeSocket(0, 2),
};
const controller = new websocketController({
  clients: new Map(Object.entries(sockets).map(([id, client]) => [id, { id, client }])),
});
after(() => controller.destroy());

test('a camera frame is skipped only for the clients that are behind or not open', () => {
  const frame = Buffer.from('jpeg');
  controller.broadcastCameraFrame(frame);

  assert.deepEqual(sockets.idle.sent, [frame]);
  assert.deepEqual(sockets.atLimit.sent, [frame]);
  assert.deepEqual(sockets.behind.sent, []);
  assert.deepEqual(sockets.closing.sent, []);
});
