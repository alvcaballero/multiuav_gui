// The plan as KML (SaveFile.jsx). Pure, so it is tested from server/test (test-mission-kml-client.js).

const AMSL = 'amsl';

const escapeXml = (text) =>
  String(text ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;');

/** A route's heights can only be put over the sea with the ground of its takeoff, unless they already are. */
const lacksGround = (route, home) =>
  route.wp.length > 0 && route.altitude_ref !== AMSL && !Number.isFinite(home);

/** The names of the routes that go into the KML without their height over the sea. */
export const routesWithoutGround = (routes, homes) =>
  routes.flatMap((route, i) =>
    lacksGround(route, homes[i]) ? [route.task_id ?? route.name ?? `RT${i}`] : [],
  );

/**
 * @param {object[]} routes the editor's (`wp[].pos` = [lat, lng, height])
 * @param {(number|null)[]} homes per route, the ground of its takeoff in meters over the sea, null = not known. That
 *   route is written `relativeToGround`, with its heights as they are: never over a made-up 0
 * @param {string[]} colors per route, KML's aabbggrr
 * @returns {string}
 */
export const missionKml = (routes, homes, colors) => {
  const styles = routes.map(
    (_, i) => `<Style id="sn_ylw-pushpin1${i}">
<LineStyle>
<color>${colors[i]}</color>
<width>3</width>
</LineStyle>
</Style>
`,
  );
  const placemarks = routes.map((route, i) => {
    const overGround = lacksGround(route, homes[i]);
    const base = overGround || route.altitude_ref === AMSL ? 0 : homes[i];
    const coordinates = route.wp
      .map(({ pos }) => `${pos[1]},${pos[0]},${Number((Number(pos[2]) + base).toFixed(2))}`)
      .join(' ');
    const note = overGround
      ? '<description>The ground of the takeoff point is not known: heights are not over the sea</description>\n'
      : '';
    return `<Placemark>
<name>${escapeXml(`${route.uav}-${route.name}`)}</name>
${note}<styleUrl>#sn_ylw-pushpin1${i}</styleUrl>
<open>1</open>
<LineString>
<tessellate>1</tessellate>
<altitudeMode>${overGround ? 'relativeToGround' : 'absolute'}</altitudeMode>
<coordinates>
${coordinates}
</coordinates>
</LineString>
</Placemark>
`;
  });
  return `<?xml version="1.0" encoding="UTF-8"?>
<kml>
<Document>
${styles.join('')}${placemarks.join('')}</Document>
</kml>`;
};
