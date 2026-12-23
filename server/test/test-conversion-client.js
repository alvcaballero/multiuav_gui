import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { latLonToEnu } from '../../client/src/scene3d/core/conversion.js';

// The x,y of the scene yaml exported for Gazebo. The client has no runner, so it is checked here. The lat/lng below are where Gazebo's own GPS conversion (gz-math SphericalCoordinates, ENU)
// puts those x,y.

const origin = { lat: 41.714024604826335, lng: -8.833193874381607 };

const assertEnu = (point, [east, north]) => {
  const [x, y] = latLonToEnu(origin, point);
  assert.ok(Math.hypot(x - east, y - north) < 0.01, `got ${x}, ${y}; expected ${east}, ${north}`);
};

describe('latLonToEnu', () => {
  it('is zero at the origin', () => {
    assertEnu(origin, [0, 0]);
  });

  it('matches Gazebo next to the origin', () => {
    assertEnu({ lat: 41.713880535917845, lng: -8.831487571582695 }, [142, -16]);
  });

  it('matches Gazebo 4 km away, where Mercator meters are 8 m off', () => {
    assertEnu({ lat: 41.68469344544529, lng: -8.863255669256414 }, [-2502.9, -3257.3]);
  });

  it('matches Gazebo at the edge of the exported area', () => {
    assertEnu({ lat: 41.79505569293861, lng: -8.833193874381607 }, [0, 9000]);
  });
});
