import { test, describe, after } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'fs';
import os from 'os';
import path from 'path';
import { resolveEffectiveParameterDefs } from '../../models/markers/elementTypes.js';
import { ensureAssetDir } from '../../models/markers/elementTypeStore.js';

const TMP_DIR = fs.mkdtempSync(path.join(os.tmpdir(), 'element-type-def-'));
const TEST_TYPE_KEY = 'test-definition-yaml-type';
const STORE_OPTS = { builtinDir: path.join(TMP_DIR, 'config'), userDir: path.join(TMP_DIR, 'data') };

after(() => {
  fs.rmSync(TMP_DIR, { recursive: true, force: true });
});

describe('resolveEffectiveParameterDefs', () => {
  test('returns the DB copy when present, ignoring any file', () => {
    const dbDefs = [{ key: 'operational_status', label: 'Status', dataType: 'enum', options: ['parked', 'running'] }];
    const result = resolveEffectiveParameterDefs(
      { key: TEST_TYPE_KEY, isCustom: true, attributes: { parameterDefs: dbDefs } },
      STORE_OPTS
    );
    assert.deepEqual(result, dbDefs);
  });

  test('returns undefined when there is no DB copy and no definition file', () => {
    const result = resolveEffectiveParameterDefs(
      { key: 'no-such-type-at-all', isCustom: true, attributes: null },
      STORE_OPTS
    );
    assert.equal(result, undefined);
  });

  test('derives parameterDefs from state_defaults in a stored definition.yaml when DB is empty', () => {
    const dir = ensureAssetDir(TEST_TYPE_KEY, true, STORE_OPTS);
    fs.writeFileSync(
      path.join(dir, 'definition.yaml'),
      ['format: wtsem-type/0.2', 'state_defaults:', '  nacelle_heading_deg: 240', '  operational_status: parked'].join(
        '\n'
      )
    );

    const result = resolveEffectiveParameterDefs({ key: TEST_TYPE_KEY, isCustom: true, attributes: null }, STORE_OPTS);
    assert.deepEqual(result, [
      { key: 'nacelle_heading_deg', label: 'Nacelle heading deg', dataType: 'number', default: 240 },
      { key: 'operational_status', label: 'Operational status', dataType: 'string', default: 'parked' },
    ]);
  });

  test('treats an empty parameterDefs array in the DB the same as null — falls back to the file', () => {
    // Relies on the good definition.yaml the previous test just wrote.
    const result = resolveEffectiveParameterDefs(
      { key: TEST_TYPE_KEY, isCustom: true, attributes: { parameterDefs: [] } },
      STORE_OPTS
    );
    assert.deepEqual(result, [
      { key: 'nacelle_heading_deg', label: 'Nacelle heading deg', dataType: 'number', default: 240 },
      { key: 'operational_status', label: 'Operational status', dataType: 'string', default: 'parked' },
    ]);
  });

  test('derives parameterDefs from insem/0.2 `state` — structured entries mixed with bare scalars', () => {
    const dir = ensureAssetDir(TEST_TYPE_KEY, true, STORE_OPTS);
    fs.writeFileSync(
      path.join(dir, 'definition.yaml'),
      [
        'format: insem/0.2',
        'state:',
        '  upper_trolley_x:',
        '    value: -20',
        '    unit: " m"',
        '    limits: [-52, 52]',
        '    description: Posición del carro superior',
        '  operational_status: parked',
      ].join('\n')
    );

    const result = resolveEffectiveParameterDefs({ key: TEST_TYPE_KEY, isCustom: true, attributes: null }, STORE_OPTS);
    assert.deepEqual(result, [
      {
        key: 'upper_trolley_x',
        label: 'Upper trolley x',
        dataType: 'number',
        default: -20,
        unit: 'm',
        description: 'Posición del carro superior',
        min: -52,
        max: 52,
      },
      { key: 'operational_status', label: 'Operational status', dataType: 'string', default: 'parked' },
    ]);
  });

  test('a malformed definition file yields undefined instead of throwing', () => {
    const dir = ensureAssetDir(TEST_TYPE_KEY, true, STORE_OPTS);
    fs.writeFileSync(path.join(dir, 'definition.yaml'), '::: not valid yaml :::\n\tbad indent');

    assert.doesNotThrow(() => {
      const result = resolveEffectiveParameterDefs(
        { key: TEST_TYPE_KEY, isCustom: true, attributes: null },
        STORE_OPTS
      );
      assert.equal(result, undefined);
    });
  });
});
