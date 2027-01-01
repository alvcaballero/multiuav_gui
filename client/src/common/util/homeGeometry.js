// Where a vehicle is with respect to its home, from what the GCS already has of it: the position (`latitude`,
// `longitude`, `altitude` AMSL) and `attributes.home` = [lat, lon, alt AMSL]. One rule for the list of devices
// (DeviceRow) and the telemetry grid of the device page (TelemetryGrid), so both say the same height and distance.
// Pure, so it is tested from server/test (the client has no runner): test-home-geometry-client.js.

const toRad = (deg) => (deg * Math.PI) / 180;
const M_PER_DEG = 111320;

const hasHome = (home) => Array.isArray(home) && home.length >= 2 && home.every(Number.isFinite);
const hasFix = (position) =>
  Number.isFinite(position?.latitude) &&
  Number.isFinite(position?.longitude) &&
  !(position.latitude === 0 && position.longitude === 0);

/** Distance (m, equirectangular) and bearing (deg) from `position` to `home` [lat, lon]; null when either is unknown. */
export const homeVector = (position, home) => {
  if (!hasHome(home) || !hasFix(position)) return null;
  const dNorth = (home[0] - position.latitude) * M_PER_DEG;
  const dEast = (home[1] - position.longitude) * M_PER_DEG * Math.cos(toRad(position.latitude));
  const bearing = ((Math.atan2(dEast, dNorth) * 180) / Math.PI + 360) % 360;
  return { distance: Math.hypot(dNorth, dEast), bearing };
};

export const ALTITUDE_REFERENCE = Object.freeze({
  HOME: 'home', // over the home point: what the pilot cares about
  LOCAL: 'local', // over the takeoff point, as the vehicle's local position gives it (ROS)
  AMSL: 'amsl', // over the sea: all there is when the vehicle has no home
});

/**
 * The height to show for a vehicle and what it is measured from. Over home whenever it has one (any protocol),
 * else the local position's height (only ROS publishes it), else AMSL, said as such: a number with no reference
 * is the one that gets misread.
 * @returns {{ value: number, reference: string }|null} null without any altitude
 */
export const heightOf = (position) => {
  const attributes = position?.attributes ?? {};
  const home = attributes.home;
  if (Number.isFinite(position?.altitude) && Array.isArray(home) && Number.isFinite(home[2])) {
    return { value: position.altitude - home[2], reference: ALTITUDE_REFERENCE.HOME };
  }
  const local = attributes.localposition;
  if (Array.isArray(local) && Number.isFinite(local[2])) {
    return { value: local[2], reference: ALTITUDE_REFERENCE.LOCAL };
  }
  if (Number.isFinite(position?.altitude)) {
    return { value: position.altitude, reference: ALTITUDE_REFERENCE.AMSL };
  }
  return null;
};

/** What `position.altitude` is measured from: over the sea, unless the vehicle gives it over the ellipsoid. */
export const altitudeDatumLabel = (position) =>
  position?.attributes?.altitudeDatum === 'ellipsoid' ? 'ellipsoidal' : 'AMSL';

/** The distance to home as text: meters under a kilometer, then kilometers. */
export const formatDistance = (meters) =>
  meters < 1000 ? `${Math.round(meters)}m` : `${(meters / 1000).toFixed(1)}km`;
