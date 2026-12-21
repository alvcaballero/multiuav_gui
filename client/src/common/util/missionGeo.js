import * as maplibregl from 'maplibre-gl';

// Centroide (lat/lng/alt promedio) de todos los waypoints de todas las rutas de una misión.
// Usado para centrar el origen de la escena 3D en la zona de la misión actual.
export const getMissionCentroid = (route) => {
  let sumLat = 0;
  let sumLng = 0;
  let sumAlt = 0;
  let count = 0;

  route.forEach((rt) => {
    rt.wp.forEach((wp) => {
      sumLat += wp.pos[0];
      sumLng += wp.pos[1];
      sumAlt += wp.pos[2] || 0;
      count++;
    });
  });

  if (count === 0) return null;

  return { lat: sumLat / count, lng: sumLng / count, alt: sumAlt / count };
};

/** Local XYZ (East, North, Up in metres) relative to origin → { lat, lng, alt } */
export const xyzToLatLon = (origin, x, y, z = 0) => {
  const ref = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: origin.lng, lat: origin.lat },
    origin.alt ?? 0,
  );
  const mpu = ref.meterInMercatorCoordinateUnits();
  const mCoord = new maplibregl.MercatorCoordinate(ref.x + x * mpu, ref.y - y * mpu, ref.z);
  const lngLat = mCoord.toLngLat();
  return { lat: lngLat.lat, lng: lngLat.lng, alt: z };
};

/** { lat, lng, alt } → local XYZ (East, North, Up in metres) relative to origin */
export const latLonToXyz = (origin, lat, lng, alt = 0) => {
  const ref = maplibregl.MercatorCoordinate.fromLngLat(
    { lng: origin.lng, lat: origin.lat },
    origin.alt ?? 0,
  );
  const pt = maplibregl.MercatorCoordinate.fromLngLat({ lng, lat }, alt ?? 0);
  const mpu = ref.meterInMercatorCoordinateUnits();
  return {
    x: +((pt.x - ref.x) / mpu).toFixed(2),
    y: +((ref.y - pt.y) / mpu).toFixed(2),
    z: +(alt ?? 0),
  };
};

/** Convert a local metres offset (dx East, dy North) around origin into { deltaLat, deltaLng } */
export const metersOffsetToDeltaLatLng = (origin, dx, dy) => {
  const shifted = xyzToLatLon(origin, dx, dy, 0);
  return {
    deltaLat: shifted.lat - origin.lat,
    deltaLng: shifted.lng - origin.lng,
  };
};
