import { Box, Button, Typography } from '@mui/material';
import BaseSettings from './BaseSettings';

const SettingsTab = ({
  missionRequest,
  markers,
  notification,
  busy,
  onSetBaseSettings,
  setMarkersBase,
  onGoToBase,
  onPreview,
  onSchedule,
  onSend,
  onSaveGlobalMarkers,
}) => {
  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', height: '100%', overflow: 'hidden' }}>
      <Box sx={{ flex: 1, minHeight: 0, overflowY: 'auto', p: 1.5 }}>
        <BaseSettings
          data={missionRequest.assignments || []}
          markers={markers}
          param={missionRequest.settingsSchema}
          defaultSettings={missionRequest.defaultSettings}
          setData={onSetBaseSettings}
          setMarkersBase={setMarkersBase}
          goToBase={onGoToBase}
        />
      </Box>

      <Box
        sx={{
          flexShrink: 0,
          display: 'flex',
          flexDirection: 'column',
          gap: 1,
          p: 1.5,
          borderTop: 1,
          borderColor: 'divider',
        }}
      >
        {notification && (
          <Typography
            variant="caption"
            color="text.secondary"
            sx={{ whiteSpace: 'pre-line', maxHeight: 96, overflowY: 'auto' }}
          >
            {notification}
          </Typography>
        )}
        <Box sx={{ display: 'flex', gap: 1 }}>
          <Button variant="contained" size="small" fullWidth disabled={busy} onClick={onPreview}>
            {busy ? 'Planning…' : 'Plan (preview)'}
          </Button>
          <Button variant="outlined" size="small" fullWidth disabled={busy} onClick={onSchedule}>
            Schedule
          </Button>
        </Box>
        <Button
          variant="contained"
          color="warning"
          size="small"
          fullWidth
          disabled={busy}
          onClick={onSend}
        >
          Plan and fly
        </Button>
        <Button variant="text" size="small" onClick={onSaveGlobalMarkers}>
          Save global bases and targets
        </Button>
      </Box>
    </Box>
  );
};

export default SettingsTab;
