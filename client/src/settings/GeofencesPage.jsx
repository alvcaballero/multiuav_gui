import { useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  Box,
  Button,
  Divider,
  List,
  ListItemButton,
  ListItemText,
  Paper,
  Typography,
} from '@mui/material';
import PentagonIcon from '@mui/icons-material/PentagonOutlined';
import CircleIcon from '@mui/icons-material/CircleOutlined';
import UploadFileIcon from '@mui/icons-material/UploadFile';

import PageLayout from '../common/components/PageLayout';
import RemoveDialog from '../common/components/RemoveDialog';
import SettingsMenu from './components/SettingsMenu';
import GeofenceForm from './components/GeofenceForm';
import MapView from '../map/core/MapView';
import MapMarkers from '../map/environment/MapMarkers';
import MapGeofence from '../map/environment/MapGeofence';
import MapGeofenceEdit from '../map/draw/MapGeofenceEdit';
import MapCurrentLocation from '../map/controls/MapCurrentLocation';
import MapGeocoder from '../map/controls/MapGeocoder';
import MapScale from '../map/controls/MapScale';
import MapDefaultCamera from '../map/controls/MapDefaultCamera';
import { useAsyncTask, useCatch } from '../reactHelper';
import { errorsActions, geofencesActions } from '../store';
import {
  DEFAULT_CIRCLE_RADIUS,
  circleArea,
  parseCircle,
  polygonArea,
} from '../common/util/geofenceArea';

const newDraft = () => ({ name: '', description: '', area: '', attributes: { type: 'no-fly' } });

/** The first track segment of a GPX file as `[[lat, lon], …]`. */
const gpxPoints = (text) => {
  const segment = new DOMParser()
    .parseFromString(text, 'text/xml')
    .getElementsByTagName('trkseg')[0];
  return Array.from(segment?.getElementsByTagName('trkpt') ?? [], (point) => [
    Number(point.getAttribute('lat')),
    Number(point.getAttribute('lon')),
  ]);
};

const GeofencesPage = () => {
  const dispatch = useDispatch();
  const geofences = useSelector((state) => state.geofences.items);
  const markers = useSelector((state) => state.session.markers);

  // What is being created or edited. Nothing reaches the server before Save.
  const [draft, setDraft] = useState(null);
  const [drawing, setDrawing] = useState(null);
  const [focus, setFocus] = useState(null);
  const [removing, setRemoving] = useState(false);

  const refresh = async () => {
    const response = await fetch('/api/geofences');
    if (!response.ok) throw Error(await response.text());
    dispatch(geofencesActions.refresh(await response.json()));
  };
  useAsyncTask(refresh, [dispatch]);

  const close = () => {
    setDraft(null);
    setDrawing(null);
    setRemoving(false);
  };

  const startDrawing = (shape) => {
    setDraft(newDraft());
    setDrawing(shape);
  };

  const select = (geofence) => {
    setDraft(geofence);
    setDrawing(null);
    setFocus({ area: geofence.area });
  };

  const onArea = (area) => {
    setDraft((current) => current && { ...current, area });
    setDrawing(null);
  };

  const onCenter = (center) => {
    setDraft((current) => {
      if (!current) return current;
      const radius = parseCircle(current.area)?.radius || DEFAULT_CIRCLE_RADIUS;
      return { ...current, area: circleArea({ ...center, radius }) };
    });
    setDrawing(null);
  };

  const save = useCatch(async () => {
    const attributes = { type: 'no-fly', ...draft.attributes };
    const response = await fetch(draft.id ? `/api/geofences/${draft.id}` : '/api/geofences', {
      method: draft.id ? 'PUT' : 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ ...draft, name: draft.name.trim(), attributes }),
    });
    if (!response.ok) throw Error(await response.text());
    dispatch(geofencesActions.update([await response.json()]));
    close();
  });

  const remove = useCatch(async (removed) => {
    setRemoving(false);
    if (!removed) return;
    close();
    await refresh();
  });

  const importFile = useCatch(async (event) => {
    const [file] = event.target.files;
    // the same file must be selectable again
    event.target.value = '';
    if (!file) return;
    const area = polygonArea(gpxPoints(await file.text()));
    if (!area) {
      dispatch(errorsActions.push('The file has no track with at least 3 points'));
      return;
    }
    setDraft({ ...newDraft(), name: file.name.replace(/\.gpx$/i, ''), area });
    setDrawing(null);
    setFocus({ area });
  });

  const circle = parseCircle(draft?.area);
  const items = Object.values(geofences);

  return (
    <PageLayout menu={<SettingsMenu />} breadcrumbs={['Settings', 'Geofences']}>
      <Box
        sx={{
          display: 'flex',
          flexGrow: 1,
          minHeight: 0,
          flexDirection: { xs: 'column-reverse', md: 'row' },
        }}
      >
        <Paper
          square
          sx={{
            width: { md: 340 },
            height: { xs: '45%', md: 'auto' },
            display: 'flex',
            flexDirection: 'column',
          }}
        >
          {draft ? (
            <GeofenceForm
              draft={draft}
              drawing={drawing}
              onChange={setDraft}
              onRedraw={() => {
                setDraft({ ...draft, area: '' });
                setDrawing('polygon');
              }}
              onMoveCenter={() => setDrawing('circle')}
              onSave={save}
              onCancel={close}
              onDelete={() => setRemoving(true)}
            />
          ) : (
            <>
              <Box sx={{ p: 2, display: 'flex', flexDirection: 'column', gap: 1 }}>
                <Button
                  variant="contained"
                  startIcon={<PentagonIcon />}
                  onClick={() => startDrawing('polygon')}
                >
                  Draw polygon
                </Button>
                <Button
                  variant="contained"
                  startIcon={<CircleIcon />}
                  onClick={() => startDrawing('circle')}
                >
                  Draw circle
                </Button>
                <Button component="label" startIcon={<UploadFileIcon />}>
                  Import GPX
                  <input type="file" accept=".gpx" hidden onChange={importFile} />
                </Button>
              </Box>
              <Divider />
              {items.length ? (
                <List sx={{ overflowY: 'auto' }}>
                  {items.map((item) => (
                    <ListItemButton key={item.id} onClick={() => select(item)}>
                      <ListItemText primary={item.name} secondary={item.description} />
                    </ListItemButton>
                  ))}
                </List>
              ) : (
                <Typography sx={{ p: 2 }} color="text.secondary">
                  No geofences yet. Draw the first one.
                </Typography>
              )}
            </>
          )}
        </Paper>
        <Box sx={{ position: 'relative', flexGrow: 1, minHeight: 0 }}>
          <MapView>
            {/* towers and bases, so a zone is not drawn blind */}
            <MapMarkers markers={markers} />
            <MapGeofence excludeId={draft?.id} preview={circle?.radius > 0 ? draft : undefined} />
            <MapGeofenceEdit
              area={draft?.area}
              drawing={drawing}
              focus={focus}
              onArea={onArea}
              onCenter={onCenter}
            />
            <MapDefaultCamera />
          </MapView>
          <MapScale />
          <MapCurrentLocation />
          <MapGeocoder />
        </Box>
      </Box>
      <RemoveDialog open={removing} endpoint="geofences" itemId={draft?.id} onResult={remove} />
    </PageLayout>
  );
};

export default GeofencesPage;
