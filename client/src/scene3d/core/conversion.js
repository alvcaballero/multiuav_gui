import * as maplibregl from 'maplibre-gl';

const round = (number, decimals = 0) => {
  const factor = Math.pow(10, decimals);
  return Math.round(number * factor) / factor;
};

export const calculateDistanceMercatorToMeters = (from, to) => {
  const mercatorPerMeter = from.meterInMercatorCoordinateUnits();
  // mercator x: 0=west, 1=east
  const dEast = to.x - from.x;
  const dEastMeter = dEast / mercatorPerMeter;
  // mercator y: 0=north, 1=south
  const dNorth = from.y - to.y;
  const dNorthMeter = dNorth / mercatorPerMeter;
  return { x: dEastMeter, y: dNorthMeter };
};

export const LatLon2XYZ = (from, to) => {
  const origen = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: from.lng, lat: from.lat },
    from.alt,
  );
  if (Array.isArray(to)) {
    return to.map((wp) => {
      const destino = maplibregl.MercatorCoordinate.fromLngLat(
        { lng: wp.lng, lat: wp.lat },
        wp.alt,
      );
      const distance = calculateDistanceMercatorToMeters(origen, destino);
      return [distance.x, distance.y, wp.alt];
    });
  }

  const destino = maplibregl.MercatorCoordinate.fromLngLat({ lng: to.lng, lat: to.lat }, to.alt);
  const distance = calculateDistanceMercatorToMeters(origen, destino);

  return [distance.x, distance.y, to.alt];
};

export const LatLon2XYZObj = (origin, items, maxDistance = 1000) => {
  const origen = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: origin.lng, lat: origin.lat },
    origin.alt,
  );
  if (Array.isArray(items)) {
    const result = [];
    for (let i = 0; i < items.length; i++) {
      const item = items[i];
      const destino = maplibregl.MercatorCoordinate.fromLngLat(
        { lng: item.lng, lat: item.lat },
        item.alt,
      );
      const distance = calculateDistanceMercatorToMeters(origen, destino);
      if (
        distance.x > -maxDistance &&
        distance.x < maxDistance &&
        distance.y > -maxDistance &&
        distance.y < maxDistance
      ) {
        result.push({
          ...item,
          pos: [round(distance.x, 1), round(distance.y, 1), round(item.alt, 1)],
        });
      }
    }
    return result;
  }

  const destino = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: items.lng, lat: items.lat },
    items.alt,
  );
  const distance = calculateDistanceMercatorToMeters(origen, destino);

  return { ...items, pos: [distance.x, distance.y, items.alt] };
};

// Inverse of LatLon2XYZ for R3F scene coordinates (X = East, Z = South / -North).
export const XYZ2LatLon = (origin, xEast, zSouth) => {
  const originMerc = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: origin.lng, lat: origin.lat },
    origin.alt ?? 0,
  );
  const mercatorPerMeter = originMerc.meterInMercatorCoordinateUnits();
  const targetMerc = new maplibregl.MercatorCoordinate(
    originMerc.x + xEast * mercatorPerMeter,
    originMerc.y + zSouth * mercatorPerMeter,
    originMerc.z,
  );
  const { lat, lng } = targetMerc.toLngLat();
  return { lat, lng, alt: origin.alt ?? 400 };
};

// ─── WGS84 → local East-North meters, the frame of a Gazebo world ────────────
//
// LatLon2XYZ measures on the Mercator map, which is what the 3D view needs to line up with its map tiles. Gazebo
// places its GPS on the WGS84 ellipsoid, so exporting Mercator meters leaves an object ~8 m away from its own lat/lng
// at 4 km from the origin.

const WGS84_A = 6378137.0;
const WGS84_F = 1 / 298.257223563;
const WGS84_E2 = WGS84_F * (2 - WGS84_F);

const toRad = (deg) => (deg * Math.PI) / 180;

const toEcef = ({ lat, lng }) => {
  const phi = toRad(lat);
  const lambda = toRad(lng);
  const n = WGS84_A / Math.sqrt(1 - WGS84_E2 * Math.sin(phi) ** 2);
  return [
    n * Math.cos(phi) * Math.cos(lambda),
    n * Math.cos(phi) * Math.sin(lambda),
    n * (1 - WGS84_E2) * Math.sin(phi),
  ];
};

// Returns [east, north] in meters. Heights are left out: they shift the result by centimeters (3 cm per km from the
// origin at 200 m over the sea).
export const latLonToEnu = (origin, point) => {
  const [x0, y0, z0] = toEcef(origin);
  const [x, y, z] = toEcef(point);
  const [dx, dy, dz] = [x - x0, y - y0, z - z0];
  const phi = toRad(origin.lat);
  const lambda = toRad(origin.lng);
  const outward = Math.cos(lambda) * dx + Math.sin(lambda) * dy;
  return [
    -Math.sin(lambda) * dx + Math.cos(lambda) * dy,
    -Math.sin(phi) * outward + Math.cos(phi) * dz,
  ];
};
