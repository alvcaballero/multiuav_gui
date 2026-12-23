import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { latLonToEnu } from '../../../client/src/scene3d/core/conversion.js';

// The x,y,z of the scene yaml exported for Gazebo. The client has no runner, so it is checked here. The expected values
// come from Gazebo's own GPS conversion (gz-math SphericalCoordinates, ENU).

const origin = { lat: 41.714024604826335, lng: -8.833193874381607 };
const nearby = { lat: 41.713880535917845, lng: -8.831487571582695 };
const turbine = { lat: 41.68469344544529, lng: -8.863255669256414 };

const assertEnu = (from, point, expected) => {
  const got = latLonToEnu(from, point);
  const error = Math.hypot(...got.map((value, i) => value - expected[i]));
  assert.ok(error < 0.01, `got ${got}; expected ${expected}`);
};

describe('latLonToEnu', () => {
  it('is zero at the origin', () => {
    assertEnu(origin, origin, [0, 0, 0]);
  });

  it('matches Gazebo next to the origin', () => {
    assertEnu(origin, nearby, [142, -16, -0.0016]);
  });

  it('matches Gazebo 4 km away, where Mercator meters are 8 m off', () => {
    assertEnu(origin, turbine, [-2502.9, -3257.3, -1.324]);
  });

  it('matches Gazebo at the edge of the exported area', () => {
    assertEnu(origin, { lat: 41.79505569293861, lng: -8.833193874381607 }, [0, 9000, -6.3642]);
  });

  it('takes altitudes: an object on the sea seen from the top of a mountain', () => {
    assertEnu({ ...origin, alt: 210.6 }, { ...turbine, alt: 0 }, [-2502.9, -3257.3, -211.924]);
  });

  it('puts below the origin what is far away at its same altitude: the Earth curves', () => {
    assertEnu({ ...origin, alt: 210.6 }, { ...turbine, alt: 210.6 }, [-2502.98, -3257.41, -1.324]);
  });

  it('is the difference of altitudes when it is close', () => {
    assertEnu({ ...origin, alt: 210.6 }, { ...nearby, alt: 230.8 }, [142.005, -16.0006, 20.1984]);
  });
});
