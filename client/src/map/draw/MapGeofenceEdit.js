import '@mapbox/mapbox-gl-draw/dist/mapbox-gl-draw.css';
import * as maplibregl from 'maplibre-gl';
import MapboxDraw from '@mapbox/mapbox-gl-draw';
import { useEffect, useState } from 'react';

import { useTheme } from '@mui/material/styles';
import { map } from '../core/mapInstance';
import { geofenceToFeature, geometryToArea } from '../core/mapUtil';
import { isCircleArea } from '../../common/util/geofenceArea';
import drawTheme from './theme';

// mapbox-gl-draw looks its DOM up by Mapbox's class names; these remap them onto
// MapLibre's. CANVAS matters most - draw resolves the drawing surface through it.
// Same set the official MapLibre v6 + draw example applies.
MapboxDraw.constants.classes.CANVAS = 'maplibregl-canvas';
MapboxDraw.constants.classes.ATTRIBUTION = 'maplibregl-ctrl-attrib';
MapboxDraw.constants.classes.CONTROL_BASE = 'maplibregl-ctrl';
MapboxDraw.constants.classes.CONTROL_PREFIX = 'maplibregl-ctrl-';
MapboxDraw.constants.classes.CONTROL_GROUP = 'maplibregl-ctrl-group';

/**
 * The shape being edited, and nothing else: it saves nothing, it reports what the operator does.
 * `drawing` is what the next clicks create ('polygon' | 'circle' | null). A circle is not drawn here
 * (draw has no circles): only its center is picked, MapGeofence paints it.
 * `focus` is `{ area }`, a new object each time the camera has to go to a shape.
 */
const MapGeofenceEdit = ({ area, drawing, focus, onArea, onCenter }) => {
  const theme = useTheme();

  // No controls: the buttons are in the side panel, with their names written
  const [draw] = useState(
    () =>
      new MapboxDraw({ displayControlsDefault: false, userProperties: true, styles: drawTheme }),
  );

  useEffect(() => {
    map.addControl(draw);
    return () => map.removeControl(draw);
  }, [draw]);

  useEffect(() => {
    const created = (event) => {
      const [feature] = event.features;
      // dropped here and loaded again from `area`, which opens it for vertex editing
      draw.delete(feature.id);
      onArea(geometryToArea(feature.geometry));
    };
    const updated = (event) => onArea(geometryToArea(event.features[0].geometry));

    map.on('draw.create', created);
    map.on('draw.update', updated);
    return () => {
      map.off('draw.create', created);
      map.off('draw.update', updated);
    };
  }, [draw, onArea]);

  useEffect(() => {
    const shape = area && !isCircleArea(area) ? area : null;

    const load = (force) => {
      if (shape) {
        const [current] = draw.getAll().features;
        // the change came from the map itself: reloading would drop the selection
        if (!force && current && geometryToArea(current.geometry) === shape) return;
      }
      draw.changeMode('simple_select');
      draw.deleteAll();
      if (shape) {
        const [featureId] = draw.add(geofenceToFeature(theme, { area: shape }));
        draw.changeMode('direct_select', { featureId });
      } else if (drawing === 'polygon' && !area) {
        draw.changeMode('draw_polygon');
      }
    };

    load(false);

    // Under maplibre-gl v6 the features draw pushes before the style has settled are
    // accepted by the source and never drawn. Re-applying once the map goes idle
    // re-sends them through a source that is ready to parse them.
    if (!shape || (map.loaded() && map.isStyleLoaded())) return undefined;
    const reload = () => load(true);
    map.once('idle', reload);
    return () => map.off('idle', reload);
  }, [draw, area, drawing, theme]);

  useEffect(() => {
    if (drawing !== 'circle') return undefined;
    const place = ({ lngLat }) => onCenter({ latitude: lngLat.lat, longitude: lngLat.lng });
    const canvas = map.getCanvas();
    canvas.style.cursor = 'crosshair';
    map.once('click', place);
    return () => {
      canvas.style.cursor = '';
      map.off('click', place);
    };
  }, [drawing, onCenter]);

  useEffect(() => {
    if (!focus?.area) return;
    const { geometry } = geofenceToFeature(theme, { area: focus.area });
    const points = geometry.type === 'Polygon' ? geometry.coordinates[0] : geometry.coordinates;
    const bounds = points.reduce(
      (result, point) => result.extend(point),
      new maplibregl.LngLatBounds(),
    );
    const canvas = map.getCanvas();
    map.fitBounds(bounds, { padding: Math.min(canvas.clientWidth, canvas.clientHeight) * 0.1 });
    // the theme only colours the feature: a theme change must not move the camera
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [focus]); // oxlint-disable-line react-doctor/exhaustive-deps

  return null;
};

export default MapGeofenceEdit;
