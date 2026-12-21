import { memo, useCallback, useEffect, useState } from 'react';
import { useDispatch, useSelector } from 'react-redux';
import {
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Box,
  Button,
  Chip,
  Divider,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import ExpandMoreIcon from '@mui/icons-material/ExpandMore';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import { sessionActions } from '../../store';
import { useCatch } from '../../reactHelper';
import { latLonToXyz, xyzToLatLon } from '../../common/util/missionGeo';

const XYZEditor = ({ xyz, onChange, showAlt = false }) => {
  const [local, setLocal] = useState({ x: xyz.x, y: xyz.y, z: xyz.z });

  useEffect(() => {
    setLocal({ x: xyz.x, y: xyz.y, z: xyz.z });
  }, [xyz.x, xyz.y, xyz.z]);

  const commit = useCallback(() => {
    const x = Number(local.x);
    const y = Number(local.y);
    const z = Number(local.z);
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    onChange({ x, y, z: Number.isFinite(z) ? z : 0 });
  }, [local, onChange]);

  const handleKeyDown = (e) => {
    if (e.key === 'Enter') commit();
  };

  return (
    <Box
      sx={{
        display: 'grid',
        gridTemplateColumns: showAlt ? 'repeat(3, minmax(0, 1fr))' : 'repeat(2, minmax(0, 1fr))',
        gap: 1,
      }}
    >
      <TextField
        label="X (E) m"
        type="number"
        size="small"
        variant="outlined"
        value={local.x}
        onChange={(e) => setLocal((p) => ({ ...p, x: e.target.value }))}
        onBlur={commit}
        onKeyDown={handleKeyDown}
        slotProps={{ htmlInput: { step: 0.5 } }}
      />
      <TextField
        label="Y (N) m"
        type="number"
        size="small"
        variant="outlined"
        value={local.y}
        onChange={(e) => setLocal((p) => ({ ...p, y: e.target.value }))}
        onBlur={commit}
        onKeyDown={handleKeyDown}
        slotProps={{ htmlInput: { step: 0.5 } }}
      />
      {showAlt && (
        <TextField
          label="Z (Alt) m"
          type="number"
          size="small"
          variant="outlined"
          value={local.z}
          onChange={(e) => setLocal((p) => ({ ...p, z: e.target.value }))}
          onBlur={commit}
          onKeyDown={handleKeyDown}
          slotProps={{ htmlInput: { step: 0.5 } }}
        />
      )}
    </Box>
  );
};

const AzimFrontEditor = ({ azimFront, onChange }) => {
  const [local, setLocal] = useState(azimFront);

  useEffect(() => setLocal(azimFront), [azimFront]);

  const commit = useCallback(() => {
    const num = Number(local);
    if (!Number.isFinite(num)) return;
    const clamped = ((num % 360) + 360) % 360;
    setLocal(clamped);
    onChange(clamped);
  }, [local, onChange]);

  return (
    <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
      <TextField
        label="Front azimuth (° from N)"
        type="number"
        size="small"
        variant="outlined"
        value={local}
        onChange={(e) => setLocal(e.target.value)}
        onBlur={commit}
        onKeyDown={(e) => e.key === 'Enter' && commit()}
        slotProps={{ htmlInput: { min: 0, max: 360, step: 5 } }}
        sx={{ width: 160 }}
      />
      <Typography variant="caption" color="text.secondary">
        0=N · 90=E · 180=S · 270=W
      </Typography>
    </Box>
  );
};

const SceneMarkersPanel = memo(() => {
  const dispatch = useDispatch();
  const origin = useSelector((state) => state.session.scene3d.origin);
  const markers = useSelector((state) => state.session.markers);
  const range = useSelector((state) => state.session.scene3d.range);

  const [expandedBase, setExpandedBase] = useState(false);
  const [expandedElem, setExpandedElem] = useState(false);
  const [saveStatus, setSaveStatus] = useState('idle');

  const inRange = useCallback(
    (lat, lng) => {
      const xyz = latLonToXyz(origin, lat, lng, 0);
      return Math.abs(xyz.x) < range && Math.abs(xyz.y) < range;
    },
    [origin, range],
  );

  const saveMarkers = useCatch(async () => {
    setSaveStatus('saving');
    const planning = { markersbase: markers.bases, elements: markers.elements };
    const response = await fetch('api/planning/setDefault', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(planning),
    });
    if (!response.ok) throw new Error(await response.text());
    setSaveStatus('ok');
    setTimeout(() => setSaveStatus('idle'), 2000);
  });

  const setOriginFromBase = useCallback(
    (base) => {
      dispatch(
        sessionActions.updateScene3dOrigin({
          lat: base.latitude,
          lng: base.longitude,
          alt: origin.alt ?? 0,
        }),
      );
    },
    [dispatch, origin.alt],
  );

  const updateBase = useCallback(
    (index, xyz) => {
      const { lat, lng } = xyzToLatLon(origin, xyz.x, xyz.y, xyz.z);
      const newBases = structuredClone(markers.bases);
      newBases[index].latitude = lat;
      newBases[index].longitude = lng;
      dispatch(sessionActions.updateMarker({ ...markers, bases: newBases }));
    },
    [dispatch, markers, origin],
  );

  const updateElement = useCallback(
    (groupIdx, itemIdx, xyz) => {
      const { lat, lng } = xyzToLatLon(origin, xyz.x, xyz.y, xyz.z);
      const newElements = structuredClone(markers.elements);
      newElements[groupIdx].items[itemIdx].latitude = lat;
      newElements[groupIdx].items[itemIdx].longitude = lng;
      dispatch(sessionActions.updateMarker({ ...markers, elements: newElements }));
    },
    [dispatch, markers, origin],
  );

  const updateElementAzimFront = useCallback(
    (groupIdx, itemIdx, azimFront) => {
      const newElements = structuredClone(markers.elements);
      newElements[groupIdx].items[itemIdx].azimFront = Math.min(360, Math.max(0, +azimFront));
      dispatch(sessionActions.updateMarker({ ...markers, elements: newElements }));
    },
    [dispatch, markers],
  );

  const visibleBases = markers.bases.filter((b) => inRange(b.latitude, b.longitude));
  const groupsWithVisible = markers.elements.flatMap((group) => {
    const visibleItems = (group.items ?? []).flatMap((item, iIdx) =>
      inRange(item.latitude, item.longitude) ? [{ item, iIdx }] : [],
    );
    return visibleItems.length > 0 ? [{ group, visibleItems }] : [];
  });
  const totalVisibleElements = groupsWithVisible.reduce(
    (acc, { visibleItems }) => acc + visibleItems.length,
    0,
  );
  const totalAllElements = markers.elements.reduce((acc, g) => acc + (g.items?.length ?? 0), 0);

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', height: '100%', overflow: 'hidden' }}>
      <Box sx={{ flex: 1, overflowY: 'auto', p: 1.5 }}>
        <Stack spacing={1}>
          <Typography variant="caption" color="text.secondary">
            Positions are relative to the active reference origin (within ±{range} m).
          </Typography>

          {/* Bases */}
          <Typography
            variant="subtitle2"
            sx={{ px: 1, py: 0.5, bgcolor: 'action.hover', borderRadius: 1 }}
          >
            Bases ({visibleBases.length} / {markers.bases.length} in range)
          </Typography>

          {visibleBases.length === 0 && (
            <Typography variant="caption" color="text.secondary" sx={{ px: 1 }}>
              No bases within range.
            </Typography>
          )}

          {visibleBases.map((base) => {
            const idx = markers.bases.indexOf(base);
            const xyz = latLonToXyz(origin, base.latitude, base.longitude, 0);
            const isOrigin =
              Math.abs(origin.lat - base.latitude) < 1e-6 &&
              Math.abs(origin.lng - base.longitude) < 1e-6;

            return (
              <Accordion
                key={base.id ?? base.tempId ?? idx}
                variant="outlined"
                disableGutters
                expanded={expandedBase === idx}
                onChange={(_, open) => setExpandedBase(open ? idx : false)}
                sx={{ '&::before': { display: 'none' } }}
              >
                <AccordionSummary
                  expandIcon={<ExpandMoreIcon fontSize="small" />}
                  component="div"
                  sx={{
                    minHeight: 40,
                    px: 1.25,
                    '& .MuiAccordionSummary-content': {
                      my: 0.5,
                      alignItems: 'center',
                      gap: 1,
                      minWidth: 0,
                    },
                  }}
                >
                  <Typography variant="body2" noWrap sx={{ flex: 1, fontWeight: 500 }}>
                    {base.name || `Base ${idx}`}
                  </Typography>
                  <Chip
                    label={`(${xyz.x}, ${xyz.y})`}
                    size="small"
                    variant="outlined"
                    sx={{ height: 20, fontFamily: 'monospace', fontSize: '0.7rem' }}
                  />
                  <Tooltip title={isOrigin ? 'Active origin' : 'Set as origin'}>
                    <IconButton
                      size="small"
                      color={isOrigin ? 'primary' : 'default'}
                      sx={{ p: 0.25 }}
                      onClick={(e) => {
                        e.stopPropagation();
                        setOriginFromBase(base);
                      }}
                    >
                      <MyLocationIcon fontSize="small" />
                    </IconButton>
                  </Tooltip>
                </AccordionSummary>
                <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
                  <Typography
                    variant="caption"
                    color="text.secondary"
                    sx={{ fontFamily: 'monospace' }}
                  >
                    lat {base.latitude?.toFixed(6)} · lon {base.longitude?.toFixed(6)}
                  </Typography>
                  <XYZEditor xyz={xyz} onChange={(newXyz) => updateBase(idx, newXyz)} />
                </AccordionDetails>
              </Accordion>
            );
          })}

          <Divider sx={{ my: 0.5 }} />

          {/* Elements */}
          <Typography
            variant="subtitle2"
            sx={{ px: 1, py: 0.5, bgcolor: 'action.hover', borderRadius: 1 }}
          >
            Elements ({totalVisibleElements} / {totalAllElements} in range)
          </Typography>

          {groupsWithVisible.length === 0 && (
            <Typography variant="caption" color="text.secondary" sx={{ px: 1 }}>
              No elements within range.
            </Typography>
          )}

          {groupsWithVisible.map(({ group, visibleItems }) => {
            const realGIdx = markers.elements.indexOf(group);
            return (
              <Accordion
                key={realGIdx}
                variant="outlined"
                disableGutters
                expanded={expandedElem === realGIdx}
                onChange={(_, open) => setExpandedElem(open ? realGIdx : false)}
                sx={{ '&::before': { display: 'none' } }}
              >
                <AccordionSummary
                  expandIcon={<ExpandMoreIcon fontSize="small" />}
                  sx={{
                    minHeight: 40,
                    px: 1.25,
                    '& .MuiAccordionSummary-content': { my: 0.5, alignItems: 'center', gap: 1 },
                  }}
                >
                  <Typography variant="body2" noWrap sx={{ flex: 1, fontWeight: 500 }}>
                    {group.name || `Group ${realGIdx}`}
                  </Typography>
                  <Typography variant="caption" color="text.secondary" noWrap>
                    {group.type} · {visibleItems.length}/{group.items?.length ?? 0}
                  </Typography>
                </AccordionSummary>
                <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
                  {visibleItems.map(({ item, iIdx }) => {
                    const xyz = latLonToXyz(origin, item.latitude, item.longitude, 0);
                    return (
                      <Box
                        key={item.id ?? item.tempId ?? iIdx}
                        sx={{
                          pl: 1.25,
                          borderLeft: 2,
                          borderColor: 'divider',
                          display: 'flex',
                          flexDirection: 'column',
                          gap: 1,
                        }}
                      >
                        <Typography variant="caption" color="text.secondary">
                          {item.name || `Item ${iIdx}`} ·{' '}
                          <Box component="span" sx={{ fontFamily: 'monospace' }}>
                            {item.latitude?.toFixed(5)}, {item.longitude?.toFixed(5)}
                          </Box>
                        </Typography>
                        <XYZEditor
                          xyz={xyz}
                          onChange={(newXyz) => updateElement(realGIdx, iIdx, newXyz)}
                        />
                        <AzimFrontEditor
                          azimFront={item.azimFront ?? 0}
                          onChange={(value) => updateElementAzimFront(realGIdx, iIdx, value)}
                        />
                      </Box>
                    );
                  })}
                </AccordionDetails>
              </Accordion>
            );
          })}
        </Stack>
      </Box>

      <Divider />
      <Box sx={{ p: 1.5 }}>
        <Button
          variant="contained"
          fullWidth
          size="small"
          disabled={saveStatus === 'saving'}
          color={saveStatus === 'ok' ? 'success' : 'primary'}
          onClick={saveMarkers}
        >
          {saveStatus === 'saving' && 'Saving…'}
          {saveStatus === 'ok' && 'Saved!'}
          {(saveStatus === 'idle' || saveStatus === 'error') && 'Save markers as default'}
        </Button>
      </Box>
    </Box>
  );
});

export default SceneMarkersPanel;
