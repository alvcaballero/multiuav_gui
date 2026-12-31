import { test } from 'node:test';
import assert from 'node:assert/strict';
import express from 'express';
import { errorHandler } from '../../middlewares/errorHandler.js';

test('a rejected async handler answers 500 instead of hanging', async () => {
  const app = express();
  app.get('/boom', async () => {
    throw new Error('boom');
  });
  app.use(errorHandler);
  const server = app.listen(0);
  try {
    const response = await fetch(`http://127.0.0.1:${server.address().port}/boom`, {
      signal: AbortSignal.timeout(2000),
    });
    assert.equal(response.status, 500);
    assert.deepEqual(await response.json(), { error: 'boom' });
  } finally {
    server.close();
  }
});
