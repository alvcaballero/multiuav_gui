const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;

/**
 * Computes the solar azimuth and elevation for a given geographic coordinate and UTC date
 * using standard NOAA / Meeus low-precision solar equations (~0.01° accuracy).
 *
 * @param {number} lat - Latitude in degrees (-90..90)
 * @param {number} lon - Longitude in degrees (-180..180)
 * @param {Date} [date=new Date()]
 * @returns {{ azimuth: number, elevation: number }}
 *   azimuth in degrees clockwise from North (0=N, 90=E, 180=S, 270=W),
 *   elevation in degrees above the horizon (-90..90).
 */
export function getSunPosition(lat, lon, date = new Date()) {
  // Days since J2000.0 (2000-01-01 12:00:00 UTC)
  const jd = date.getTime() / 86400000 + 2440587.5;
  const n = jd - 2451545.0;

  // Mean longitude & mean anomaly (degrees)
  const L = (280.46 + 0.9856474 * n) % 360;
  const g = ((357.528 + 0.9856003 * n) % 360) * DEG2RAD;

  // Ecliptic longitude & obliquity (radians)
  const lambda = (L + 1.915 * Math.sin(g) + 0.02 * Math.sin(2 * g)) * DEG2RAD;
  const epsilon = (23.439 - 0.0000004 * n) * DEG2RAD;

  // Sun declination & right ascension
  const sinDec = Math.sin(epsilon) * Math.sin(lambda);
  const dec = Math.asin(sinDec);
  const ra = Math.atan2(Math.cos(epsilon) * Math.sin(lambda), Math.cos(lambda));

  // Greenwich Mean Sidereal Time (hours -> degrees) -> Local Hour Angle (radians)
  const gmst = (18.697374558 + 24.06570982441908 * n) % 24;
  const lst = (gmst * 15 + lon) * DEG2RAD;
  const ha = lst - ra;

  const latRad = lat * DEG2RAD;
  const sinEl = Math.sin(latRad) * sinDec + Math.cos(latRad) * Math.cos(dec) * Math.cos(ha);
  const elRad = Math.asin(Math.max(-1, Math.min(1, sinEl)));

  // Azimuth measured clockwise from North (0°=N, 90°=E, 180°=S, 270°=W)
  const cosEl = Math.cos(elRad);
  let azRad = 0;
  if (cosEl > 1e-6) {
    const sinAz = (-Math.cos(dec) * Math.sin(ha)) / cosEl;
    const cosAz = (sinDec - Math.sin(latRad) * sinEl) / (Math.cos(latRad) * cosEl);
    azRad = Math.atan2(sinAz, cosAz);
  }

  return {
    azimuth: (((azRad * RAD2DEG) % 360) + 360) % 360,
    elevation: elRad * RAD2DEG,
  };
}

/**
 * Converts solar (azimuth, elevation) in degrees to a unit direction vector
 * in scene3d coordinates (X = East, Y = Up, -Z = North).
 */
export function sunAnglesToDirection(azimuthDeg, elevationDeg) {
  const az = azimuthDeg * DEG2RAD;
  const el = elevationDeg * DEG2RAD;
  const cosEl = Math.cos(el);
  return {
    x: Math.sin(az) * cosEl,
    y: Math.sin(el),
    z: -Math.cos(az) * cosEl,
  };
}
