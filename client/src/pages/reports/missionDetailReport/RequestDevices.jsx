import { Box, Paper, Typography } from '@mui/material';

// 'inspection_speed' → 'Inspection speed'
const labelOf = (key) => {
  const text = key.replaceAll('_', ' ');
  return text.charAt(0).toUpperCase() + text.slice(1);
};

const valueOf = (value) => (Array.isArray(value) ? value.join(', ') : String(value));

/** The devices a request offered to the planner, with the settings they were sent with. Read only: it already happened. */
const RequestDevices = ({ devices }) => {
  if (!devices?.length) {
    return (
      <Typography variant="body2" color="text.secondary">
        No devices were sent with this request.
      </Typography>
    );
  }
  return devices.map((device) => (
    <Paper key={device.id} variant="outlined" sx={{ p: 1.5 }}>
      <Typography variant="subtitle2">{device.id}</Typography>
      <Typography variant="caption" color="text.secondary">
        {device.vehicle?.label ?? device.category}
      </Typography>
      <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1fr', columnGap: 1, mt: 1 }}>
        {Object.entries(device.settings ?? {}).map(([key, value]) => (
          <Box key={key} sx={{ display: 'contents' }}>
            <Typography variant="body2" color="text.secondary">
              {labelOf(key)}
            </Typography>
            <Typography variant="body2">{valueOf(value)}</Typography>
          </Box>
        ))}
      </Box>
    </Paper>
  ));
};

export default RequestDevices;
