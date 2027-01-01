import { useCallback } from 'react';
import DownloadIcon from '@mui/icons-material/Download';
import { useDispatch, useSelector } from 'react-redux';
import { errorsActions } from '../../store';
import { latLonToEnu } from '../core/conversion';
import { getTerrainElevationAmsl } from '../core/terrainHeight';
import { useMarkerTypes } from '../../common/util/useMarkerTypes';
import Scene3DControl from './registry/Scene3DControl';
import ControlButton from './ControlButton';

// Default Gazebo model names for built-in ElementTypes (can be overridden via type.attributes.model).
const DEFAULT_GAZEBO_MODELS = {
  base: 'uav_base',
  'wind-turbine': 'wind_turbine80m_static',
};

const toCamelKey = (str) =>
  String(str ?? 'object')
    .trim()
    .replace(/[^a-zA-Z0-9]+(.)/g, (_, c) => c.toUpperCase())
    .replace(/^[A-Z]/, (c) => c.toLowerCase()) || 'object';

const toSnakeModel = (str) =>
  String(str ?? 'object')
    .trim()
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '_')
    .replace(/^_+|_+$/g, '') || 'object';

const fmtNum = (n) => Number(Number(n ?? 0).toFixed(1));
const fmtVec = (v) => `[${v.map((n) => Number(Number(n ?? 0).toFixed(4))).join(', ')}]`;
const fmtPose = (xyz, rpy) => `{xyz: [${xyz.map(fmtNum).join(', ')}], rpy: ${fmtVec(rpy)}}`;

// Resolves AMSL elevation (meters) for an array of { lat, lng } points:
// uses the loaded 3D DEM when available and falls back to /api/map/elevation for any missing points
// (e.g. when exporting from a flat map or for elements beyond the local 3D terrain tile grid).
async function resolveElevationsAmsl(points) {
  const results = points.map(({ lat, lng }) => {
    const val = getTerrainElevationAmsl(lat, lng);
    return Number.isFinite(val) ? val : null;
  });

  const missingIndices = [];
  const missingLocations = [];
  results.forEach((val, idx) => {
    if (val === null) {
      missingIndices.push(idx);
      missingLocations.push([points[idx].lat, points[idx].lng]);
    }
  });

  if (missingLocations.length > 0) {
    try {
      const qs = encodeURIComponent(JSON.stringify(missingLocations));
      const res = await fetch(`/api/map/elevation?locations=${qs}`);
      if (res.ok) {
        const data = await res.json();
        const serverResults = data?.results || [];
        missingIndices.forEach((origIdx, k) => {
          const elev = serverResults[k]?.elevation;
          if (Number.isFinite(elev)) results[origIdx] = elev;
        });
      }
    } catch {
      // Offline or server unavailable — leave missing entries as null
    }
  }

  return results;
}

const DownloadYamlButton = () => {
  const dispatch = useDispatch();
  const elements = useSelector((state) => state.session.markers);
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const devices = useSelector((state) => state.devices.items);
  const positions = useSelector((state) => state.session.positions);
  const { types: markerTypes } = useMarkerTypes();
  const perimeter = 10000; // meters

  const resolveTypeMeta = useCallback(
    (rawType) => {
      if (rawType === 'base') {
        return { keyPrefix: 'base', model: DEFAULT_GAZEBO_MODELS.base };
      }
      const typeInfo = markerTypes.find(
        (t) => t.id === rawType || String(t.id) === String(rawType) || t.name === rawType,
      );
      const label = typeInfo?.name || String(rawType ?? 'object');
      const slug = (typeInfo?.key || label).toLowerCase().replace(/[^a-z0-9]+/g, '-');
      const model =
        typeInfo?.attributes?.model || DEFAULT_GAZEBO_MODELS[slug] || toSnakeModel(label);
      return { keyPrefix: toCamelKey(label), model };
    },
    [markerTypes],
  );

  // Flatten elements and bases into a single list with resolved type/model metadata.
  const list2Points = useCallback(
    (mylist) => {
      const items = [];
      if (mylist?.elements) {
        mylist.elements.forEach((conjunto, index_cj) => {
          const meta = resolveTypeMeta(conjunto.type);
          conjunto.items.forEach((item, item_index) => {
            items.push({ ...item, ...meta, title: `${index_cj}-${item_index}` });
          });
        });
      }
      if (mylist?.bases) {
        const meta = resolveTypeMeta('base');
        mylist.bases.forEach((item, item_index) => {
          items.push({ ...item, ...meta, title: item_index });
        });
      }
      return items;
    },
    [resolveTypeMeta],
  );

  const handleDownload = async () => {
    if (!origin3d || !elements) return;

    const listelemnts = list2Points(elements);

    const filtered = listelemnts
      .map((element) => ({
        ...element,
        pos: latLonToEnu(origin3d, { lat: element.latitude, lng: element.longitude }),
      }))
      .filter(
        (item) =>
          item.pos[0] > -perimeter &&
          item.pos[0] < perimeter &&
          item.pos[1] > -perimeter &&
          item.pos[1] < perimeter,
      );

    // Collect active devices (drones) within perimeter before resolving elevations in one batch.
    const rawDevices = Object.values(positions || {})
      .filter((p) => Number.isFinite(p?.latitude) && Number.isFinite(p?.longitude))
      .map((p) => {
        const dev = devices?.[p.deviceId];
        return {
          deviceId: p.deviceId,
          ns: dev?.name || `uav_${p.deviceId}`,
          lat: p.latitude,
          lng: p.longitude,
          relAlt: p.attributes?.home ? p.altitude - p.attributes.home[2] : (p.altitude ?? 0),
          yaw: ((p.course ?? 0) * Math.PI) / 180,
        };
      });

    const filteredDevices = rawDevices
      .map((d) => ({ ...d, xy: latLonToEnu(origin3d, d) }))
      .filter(
        (d) =>
          d.xy[0] > -perimeter &&
          d.xy[0] < perimeter &&
          d.xy[1] > -perimeter &&
          d.xy[1] < perimeter,
      );

    // Resolve AMSL elevations for [origin, ...elements, ...devices].
    const allCoords = [
      { lat: origin3d.lat, lng: origin3d.lng },
      ...filtered.map((item) => ({ lat: item.latitude, lng: item.longitude })),
      ...filteredDevices.map((d) => ({ lat: d.lat, lng: d.lng })),
    ];
    const elevations = await resolveElevationsAmsl(allCoords);
    const originAmsl = elevations[0];
    const originAltOut = originAmsl ?? origin3d.alt ?? 0;
    const unknown = elevations.filter((elevation) => elevation === null).length;
    if (unknown > 0) {
      const flat = originAmsl === null ? 'the whole scene is' : 'those are';
      dispatch(
        errorsActions.push(
          `Scene YAML: no terrain elevation for ${unknown} of ${elevations.length} points, ${flat} saved as over flat ground`,
        ),
      );
    }

    // World position of something `above` meters over its ground. Without elevations the scene is flat.
    const toWorld = (point, [east, north], groundAmsl, above = 0) =>
      groundAmsl != null && originAmsl != null
        ? latLonToEnu({ ...origin3d, alt: originAmsl }, { ...point, alt: groundAmsl + above })
        : [east, north, above];

    const lines = [`origin: [${origin3d.lat}, ${origin3d.lng}, ${fmtNum(originAltOut)}]`];

    filtered.forEach((item, index) => {
      const key = `${item.keyPrefix}_${index}`;
      const point = { lat: item.latitude, lng: item.longitude };
      const xyz = toWorld(point, item.pos, elevations[1 + index]);
      const yaw = ((item.azimFront ?? 0) * Math.PI) / 180;
      lines.push(
        `${key}: {type: object, model: ${item.model}, pose: ${fmtPose(xyz, [0, 0, yaw])}}`,
      );
    });

    filteredDevices.forEach((d, i) => {
      const point = { lat: d.lat, lng: d.lng };
      const xyz = toWorld(point, d.xy, elevations[1 + filtered.length + i], d.relAlt);
      lines.push(
        `px4_${i + 1}: {type: drone, ns: ${d.ns}, id: ${i}, pose: ${fmtPose(xyz, [0, 0, d.yaw])}}`,
      );
    });

    const yamlString = `${lines.join('\n')}\n`;

    const blob = new Blob([yamlString], { type: 'text/yaml' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = 'scene_data.yaml';
    document.body.appendChild(link);
    link.click();
    document.body.removeChild(link);
    URL.revokeObjectURL(url);
  };

  return (
    <Scene3DControl corner="top-right">
      <ControlButton title="Download Scene YAML" onClick={handleDownload}>
        <DownloadIcon fontSize="small" />
      </ControlButton>
    </Scene3DControl>
  );
};

export default DownloadYamlButton;
