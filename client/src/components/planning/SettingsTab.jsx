import { useState } from 'react';
import { Box, Button, Typography } from '@mui/material';
import { makeStyles } from 'tss-react/mui';
import BaseSettings from './BaseSettings';
import SwipeConfirm from '../../common/components/SwipeConfirm';

const useStyles = makeStyles()((theme) => ({
  root: {
    display: 'flex',
    flexDirection: 'column',
    maxHeight: 'calc(100vh - 240px)',
  },
  // Only the bases scroll: with many of them the buttons stay where they are.
  list: {
    flex: 1,
    minHeight: 0,
    overflowY: 'auto',
    paddingRight: '8px',
    paddingBottom: theme.spacing(2),
  },
  footer: {
    flexShrink: 0,
    display: 'flex',
    flexDirection: 'column',
    gap: theme.spacing(1),
    paddingTop: theme.spacing(1.5),
    borderTop: `1px solid ${theme.palette.divider}`,
  },
  buttons: {
    display: 'flex',
    gap: theme.spacing(1),
  },
  notification: {
    whiteSpace: 'pre-line',
    maxHeight: '96px',
    overflowY: 'auto',
  },
}));

const SettingsTab = ({
  missionRequest,
  markers,
  notification,
  busy,
  onSetBaseSettings,
  onGoToBase,
  onPreview,
  onPlanAndFly,
  onSaveGlobalMarkers,
}) => {
  const { classes } = useStyles();
  // "Plan and fly" sends the devices: it asks first, like every other action that does
  const [confirmFly, setConfirmFly] = useState(false);

  return (
    <div className={classes.root}>
      <div className={classes.list}>
        <BaseSettings
          data={missionRequest.assignments || []}
          markers={markers}
          param={missionRequest.settingsSchema}
          defaultSettings={missionRequest.defaultSettings}
          setData={onSetBaseSettings}
          goToBase={onGoToBase}
        />
      </div>

      <Box className={classes.footer}>
        {notification && (
          <Typography variant="body2" className={classes.notification}>
            {notification}
          </Typography>
        )}
        <div className={classes.buttons}>
          <Button variant="contained" fullWidth disabled={busy} onClick={onPreview}>
            {busy ? 'Planning…' : 'Plan (preview)'}
          </Button>
          <Button
            variant="outlined"
            color="warning"
            fullWidth
            disabled={busy}
            onClick={() => setConfirmFly(true)}
          >
            Plan and fly
          </Button>
        </div>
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
    </div>
  );
};

export default SettingsTab;
