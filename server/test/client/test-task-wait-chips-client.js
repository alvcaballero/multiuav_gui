import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  batteryChipOf,
  chipsFromRoute,
  commitTypedWait,
  formatBatteryChip,
  parseBatteryInput,
  routeWaitSummary,
  splitWaitChips,
} from '../../../client/src/common/util/taskWaitChips.js';

describe('client taskWaitChips: unified Depends on (tasks + wait_for.battery)', () => {
  test('parseBatteryInput accepts numbers, percentages and prefixed labels in [0, 100]', () => {
    assert.equal(parseBatteryInput('80'), 80);
    assert.equal(parseBatteryInput('80%'), 80);
    assert.equal(parseBatteryInput('Battery >= 75%'), 75);
    assert.equal(parseBatteryInput('batería ≥ 60'), 60);
    assert.equal(parseBatteryInput('bat 92.5%'), 92.5);
    assert.equal(parseBatteryInput('0'), 0);
    assert.equal(parseBatteryInput('100'), 100);
    assert.equal(parseBatteryInput('105'), null);
    assert.equal(parseBatteryInput('-5'), null);
    assert.equal(parseBatteryInput('T1'), null);
    assert.equal(parseBatteryInput(''), null);
  });

  test('chipsFromRoute combines depends_on and wait_for.battery (or legacy min_battery)', () => {
    assert.deepEqual(chipsFromRoute({ depends_on: ['T1'] }), ['T1']);
    assert.deepEqual(chipsFromRoute({ depends_on: ['T1'], wait_for: { battery: 80 } }), ['T1', batteryChipOf(80)]);
    assert.deepEqual(chipsFromRoute({ depends_on: [], min_battery: 70 }), [batteryChipOf(70)]);
  });

  test('splitWaitChips separates task ids and keeps at most one battery chip (latest wins)', () => {
    const allowed = ['T1', 'T2'];
    assert.deepEqual(splitWaitChips(['T1', batteryChipOf(60), 'T2', batteryChipOf(85)], allowed), {
      depends_on: ['T1', 'T2'],
      wait_for: { battery: 85 },
    });
    assert.deepEqual(splitWaitChips(['T1', '75%'], allowed), {
      depends_on: ['T1'],
      wait_for: { battery: 75 },
    });
    assert.deepEqual(splitWaitChips(['T1', 'unknown', 'T1'], allowed), {
      depends_on: ['T1'],
      wait_for: undefined,
    });
  });

  test('commitTypedWait turns what was typed into a chip, or rejects it', () => {
    const chips = ['T1', batteryChipOf(65)];
    const allowed = ['T1', 'T2'];
    assert.deepEqual(commitTypedWait(' 70 ', chips, allowed), {
      values: [...chips, batteryChipOf(70)],
      rejected: false,
    });
    assert.deepEqual(commitTypedWait('T2', chips, allowed), { values: [...chips, 'T2'], rejected: false });
    assert.deepEqual(commitTypedWait('150', chips, allowed), { values: null, rejected: true });
    assert.deepEqual(commitTypedWait('hola', chips, allowed), { values: null, rejected: true });
    assert.deepEqual(commitTypedWait('  ', chips, allowed), { values: null, rejected: false });
  });

  test('routeWaitSummary formats collapsed task header with tasks and battery wait', () => {
    assert.equal(routeWaitSummary({ depends_on: [] }), '');
    assert.equal(routeWaitSummary({ depends_on: ['T1'] }), 'T1');
    assert.equal(routeWaitSummary({ depends_on: [], wait_for: { battery: 80 } }), formatBatteryChip(80));
    assert.equal(routeWaitSummary({ depends_on: ['T1', 'T2'], wait_for: { battery: 80 } }), 'T1, T2, Battery ≥ 80%');
  });
});
