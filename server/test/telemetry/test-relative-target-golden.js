import { test, describe } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { relativeTarget as serverTarget } from '../../models/commands/vehicleCommand.js';
import { relativeTarget as clientTarget } from '../../../client/src/pages/device/manualControl.js';

// The manual-control preview (client) and the move that is sent (server) do the same math in two places, because
// the client cannot import the server. Same fixtures through both: a change on one side only (the Earth radius was
// 6378137 on the client and 6371000 on the server) fails here instead of drawing a target that is not where it goes.
const { cases } = JSON.parse(readFileSync(new URL('../fixtures/golden/relative_target_golden.json', import.meta.url), 'utf8'));

const DEGREES_TOLERANCE = 1e-9; // ~0.1 mm on the ground
const near = (actual, expected, label) =>
  assert.ok(Math.abs(actual - expected) <= DEGREES_TOLERANCE, `${label}: ${actual} is not ${expected}`);
const wrap360 = (deg) => ((deg % 360) + 360) % 360;
// A heading and the same heading ±360° are the same heading
const nearHeading = (actual, expected, label) => {
  const diff = Math.abs(wrap360(actual) - wrap360(expected));
  assert.ok(Math.min(diff, 360 - diff) <= 1e-6, `${label}: ${actual}° is not ${expected}°`);
};

describe('relativeTarget: the same fixtures on both sides', () => {
  for (const { name, position, move, expected } of cases) {
    test(`server · ${name}`, () => {
      const t = serverTarget(position, { dx: move.fwd, dy: move.right, dz: move.up, dyaw: move.yaw });
      near(t.latitude, expected.latitude, 'latitude');
      near(t.longitude, expected.longitude, 'longitude');
      near(t.altitude, expected.altitude, 'altitude');
      nearHeading((t.yaw * 180) / Math.PI, expected.course, 'heading');
    });

    test(`client · ${name}`, () => {
      const t = clientTarget(position, move);
      near(t.latitude, expected.latitude, 'latitude');
      near(t.longitude, expected.longitude, 'longitude');
      near(t.altitude, expected.altitude, 'altitude');
      nearHeading(t.course, expected.course, 'heading');
    });
  }
});
