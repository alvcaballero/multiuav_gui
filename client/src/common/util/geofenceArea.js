// The `area` of a geofence is WKT-like text with LATITUDE first: `POLYGON ((lat lon, …))`, traccar's
// `CIRCLE (lat lon, radius)` in meters, or a `LINESTRING` from an old record. No imports: tested from
// server/test/client/test-geofence-area-client.js.

export const DEFAULT_CIRCLE_RADIUS = 100;

export const isCircleArea = (area) => /^\s*CIRCLE/i.test(area ?? '');

export const isLineArea = (area) => /^\s*LINESTRING/i.test(area ?? '');

export const circleArea = ({ latitude, longitude, radius }) =>
  `CIRCLE (${latitude} ${longitude}, ${radius})`;

export const parseCircle = (area) => {
  if (!isCircleArea(area)) return null;
  const [latitude, longitude, radius] = area
    .replace(/CIRCLE|\(|\)|,/gi, ' ')
    .trim()
    .split(/\s+/)
    .map(Number);
  return { latitude, longitude, radius };
};

/** A closed polygon from `[[lat, lon], …]`, or null when the points cannot enclose an area. */
export const polygonArea = (points) => {
  const valid = points.filter((point) => point.every(Number.isFinite));
  const [first] = valid;
  const last = valid.at(-1);
  const closed = valid.length > 1 && first[0] === last[0] && first[1] === last[1];
  const ring = closed ? valid.slice(0, -1) : valid;
  if (ring.length < 3) return null;
  return `POLYGON ((${[...ring, first].map(([lat, lon]) => `${lat} ${lon}`).join(', ')}))`;
};

export const isGeofenceComplete = (geofence) => {
  if (!geofence?.name?.trim() || !geofence.area) return false;
  const circle = parseCircle(geofence.area);
  return circle ? circle.radius > 0 : true;
};
