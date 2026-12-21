import { useState } from 'react';
import { Box, Button, Typography } from '@mui/material';
import BaseSettings from './BaseSettings';
import SwipeConfirm from '../../common/components/SwipeConfirm';

const SettingsTab = ({
  missionRequest,
  markers,
  notification,
  busy,
  onSetBaseSettings,
  setMarkersBase,
  onGoToBase,
  onPreview,
  onPlanAndFly,
  onSaveGlobalMarkers,
}) => {
  // "Plan and fly" sends the devices: it asks first, like every other action that does
  const [confirmFly, setConfirmFly] = useState(false);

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
          <Button
            variant="outlined"
            color="warning"
            size="small"
            fullWidth
            disabled={busy}
            onClick={() => setConfirmFly(true)}
          >
            Plan and fly
          </Button>
        </Box>
        <Button variant="text" size="small" onClick={onSaveGlobalMarkers}>
          Save global bases and targets
        </Button>
      </Box>

      <SwipeConfirm
        enable={confirmFly}
        title="Confirm plan and fly"
        description="Plan the mission and send it to the devices"
        text="Slide to Plan and Fly"
        textUnlocked="Sent"
        onClose={() => setConfirmFly(false)}
        onSucces={() => {
          setConfirmFly(false);
          onPlanAndFly();
        }}
      />
    </Box>
  );
};

export default SettingsTab;
