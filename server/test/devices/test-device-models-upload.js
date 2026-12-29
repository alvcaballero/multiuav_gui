import { test, describe, before, after, afterEach } from 'node:test';
import assert from 'node:assert/strict';
import { existsSync, mkdtempSync, rmSync } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import express from 'express';
import { deviceModelsDir } from '../../config/config.js';
import { deviceModelsModel } from '../../models/deviceModels/deviceModels.js';
import { deviceModelsRouter } from '../../routes/deviceModels.js';

const VALID_YAML = `
vehicleType: multirotor
label: Custom Quad
firmware: [px4]
interfaces: [px4_ros2]
capabilities:
  camera: standard
speeds:
  max: 12
  navigation: 10
  mission: 4
`.trim();

// Minimal valid 12-byte GLB header ('glTF', version 2, length 12).
const FAKE_GLB = Buffer.from([0x67, 0x6c, 0x54, 0x46, 0x02, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00]);

let tmpUserDir;
let server;
let base;

before(async () => {
  tmpUserDir = mkdtempSync(path.join(os.tmpdir(), 'muav-device-models-'));
  deviceModelsModel._setDirsForTest(deviceModelsDir, tmpUserDir);

  const app = express();
  app.use(express.json());
  app.use('/api/device-models', deviceModelsRouter);
  server = app.listen(0, '127.0.0.1');
  await new Promise((resolve) => server.once('listening', resolve));
  base = `http://127.0.0.1:${server.address().port}`;
});

after(() => {
  server.close();
  deviceModelsModel._setDirsForTest();
  rmSync(tmpUserDir, { recursive: true, force: true });
});

afterEach(() => {
  for (const name of ['custom_quad', 'bad_quad']) {
    if (deviceModelsModel.isCustom(name)) deviceModelsModel.deleteUserModel(name);
  }
});

describe('device models upload and live reload API', () => {
  test('uploads model.yaml + model.glb via multipart, serves the GLB immediately, updates, and deletes without restart', async () => {
    const form = new FormData();
    form.set('key', 'custom_quad');
    form.set('yaml', VALID_YAML);
    form.set('glb', new Blob([FAKE_GLB], { type: 'model/gltf-binary' }), 'model.glb');

    const created = await fetch(`${base}/api/device-models`, { method: 'POST', body: form });
    assert.equal(created.status, 201);
    const body = await created.json();
    assert.equal(body.name, 'custom_quad');
    assert.equal(body.isCustom, true);
    assert.equal(body.hasModel3d, true);

    // Immediately visible in catalog and platformOf without server restart
    assert.equal(deviceModelsModel.get('custom_quad')?.label, 'Custom Quad');
    assert.equal(deviceModelsModel.platformOf('custom_quad')?.model3d, '/api/device-models/custom_quad/model');

    // Serves the uploaded GLB file
    const glbRes = await fetch(`${base}/api/device-models/custom_quad/model`);
    assert.equal(glbRes.status, 200);
    const glbBytes = Buffer.from(await glbRes.arrayBuffer());
    assert.deepEqual(glbBytes, FAKE_GLB);

    // Raw YAML endpoint returns the uploaded file
    const rawRes = await fetch(`${base}/api/device-models/custom_quad/raw`);
    assert.equal(rawRes.status, 200);
    const rawBody = await rawRes.json();
    assert.equal(rawBody.isCustom, true);
    assert.match(rawBody.yaml, /Custom Quad/);

    // Duplicate POST is refused (409)
    const dup = await fetch(`${base}/api/device-models`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ key: 'custom_quad', yaml: VALID_YAML }),
    });
    assert.equal(dup.status, 409);

    // PUT updates in place without wiping the existing GLB
    const updated = await fetch(`${base}/api/device-models/custom_quad`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ yaml: VALID_YAML.replace('Custom Quad', 'Custom Quad v2') }),
    });
    assert.equal(updated.status, 200);
    assert.equal(deviceModelsModel.get('custom_quad')?.label, 'Custom Quad v2');
    assert.ok(deviceModelsModel.assetPathOf('custom_quad'));

    // DELETE removes files and unloads from catalog
    const del = await fetch(`${base}/api/device-models/custom_quad`, { method: 'DELETE' });
    assert.equal(del.status, 200);
    assert.equal(deviceModelsModel.get('custom_quad'), undefined);
    assert.equal(existsSync(path.join(tmpUserDir, 'custom_quad')), false);
  });

  test('refuses invalid YAML, bad GLB magic bytes, and overwriting or deleting built-in models without touching disk', async () => {
    const badYaml = await fetch(`${base}/api/device-models`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ key: 'bad_quad', yaml: 'vehicleType: spaceship\ninterfaces: []\ncapabilities: {}' }),
    });
    assert.equal(badYaml.status, 400);
    assert.equal(existsSync(path.join(tmpUserDir, 'bad_quad')), false);

    const badGlbForm = new FormData();
    badGlbForm.set('key', 'bad_quad');
    badGlbForm.set('yaml', VALID_YAML);
    badGlbForm.set('glb', new Blob([Buffer.from('not a glb file!')]), 'fake.glb');
    const badGlb = await fetch(`${base}/api/device-models`, { method: 'POST', body: badGlbForm });
    assert.equal(badGlb.status, 400);
    assert.equal(existsSync(path.join(tmpUserDir, 'bad_quad')), false);

    const overwriteBuiltin = await fetch(`${base}/api/device-models/x500`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ yaml: VALID_YAML }),
    });
    assert.equal(overwriteBuiltin.status, 409);

    const deleteBuiltin = await fetch(`${base}/api/device-models/x500`, { method: 'DELETE' });
    assert.equal(deleteBuiltin.status, 403);
  });

  test('POST /reload re-reads the catalog from disk', async () => {
    const res = await fetch(`${base}/api/device-models/reload`, { method: 'POST' });
    assert.equal(res.status, 200);
    const body = await res.json();
    assert.ok(body.count > 0);
    assert.deepEqual(body.problems, []);
  });
});
