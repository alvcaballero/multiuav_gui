import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { VideoUtils } from '../../common/videoUtils.js';

// A shell script stands for ffmpeg, first in the PATH.
const bin = fs.mkdtempSync(path.join(os.tmpdir(), 'gcs-ffmpeg-'));
const originalPath = process.env.PATH;
const fakeFfmpeg = (body) => fs.writeFileSync(path.join(bin, 'ffmpeg'), `#!/bin/sh\n${body}\n`, { mode: 0o755 });

before(() => (process.env.PATH = `${bin}${path.delimiter}${originalPath}`));
after(() => {
  process.env.PATH = originalPath;
  fs.rmSync(bin, { recursive: true, force: true });
});

test('returns the frame, however much ffmpeg writes to stderr', async () => {
  fakeFfmpeg('head -c 1000000 /dev/zero >&2\nprintf frame');
  const frame = await VideoUtils.captureFrame('rtsp://cam', { timeoutMs: 5000 });
  assert.equal(frame.toString(), 'frame');
});

test('a camera that never answers gives null, not half a frame', async () => {
  fakeFfmpeg('printf half\nexec sleep 30');
  const started = Date.now();
  assert.equal(await VideoUtils.captureFrame('rtsp://cam', { timeoutMs: 300 }), null);
  assert.ok(Date.now() - started < 5000);
});
