// Point against a geofence `area` (LATITUDE first: `POLYGON ((lat lon, …))` or `CIRCLE (lat lon, radius_m)`).
// Pure. 2D: a geofence applies at any height.
// The resolver does not see some of turf's exports (they exist: the tests run them; models/map.js hits the same)
/* eslint-disable import-x/named */
import {
  booleanPointInPolygon,
  distance as distanceBetween,
  lineString,
  point as pointOf,
  pointToLineDistance,
  polygon as polygonOf,
} from '@turf/turf';
/* eslint-enable import-x/named */

const numbers = (text) =>
  text
    .split(/[\s,()]+/)
    .filter(Boolean)
    .map(Number);

/**
 * `(lat, lng) → meters to the border, negative inside`, or null for an area that encloses nothing
 * (an old LINESTRING, or text that cannot be read).
 */
export const shapeOf = (area) => {
  const [, kind, body] = /^\s*(POLYGON|CIRCLE)\s*(\(.*\))\s*$/i.exec(area ?? '') ?? [];
  if (!kind) return null;
  const values = numbers(body);
  if (!values.every(Number.isFinite)) return null;

  if (kind.toUpperCase() === 'CIRCLE') {
    const [lat, lng, radius] = values;
    if (!(radius > 0)) return null;
    return (pointLat, pointLng) => distanceBetween([lng, lat], [pointLng, pointLat], { units: 'meters' }) - radius;
  }

  const ring = [];
  for (let i = 0; i + 1 < values.length; i += 2) ring.push([values[i + 1], values[i]]);
  if (ring.length < 4) return null; // three corners and the closing one
  const polygon = polygonOf([ring]);
  const border = lineString(ring);
  return (lat, lng) => {
    const point = pointOf([lng, lat]);
    const meters = pointToLineDistance(point, border, { units: 'meters' });
    return booleanPointInPolygon(point, polygon) ? -meters : meters;
  };
};
