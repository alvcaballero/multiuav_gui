import { test, after } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';

const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'gcs-thermal-'));
after(() => fs.rmSync(tmp, { recursive: true, force: true }));

// Read by config.js on import. `true` stands for the thermal script: it takes any argument.
process.env.PROCESS_THERMAL_IMG = 'true';
process.env.PROCESS_THERMAL_IMG_SRC = 'true';
const { ProcessThermalImage } = await import('../../models/ProcessFile.js');

test('a file name is never read as shell code', async () => {
  const marker = path.join(tmp, 'ran');
  const hostile = `$(touch ${marker})"; touch ${marker}; ".jpg`;
  assert.equal(await ProcessThermalImage(hostile, hostile), true);
  assert.equal(fs.existsSync(marker), false);
});
