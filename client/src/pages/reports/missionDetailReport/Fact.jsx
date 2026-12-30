import { Box, Typography } from '@mui/material';

/** A labelled value of the report; a dash when there is none. */
const Fact = ({ label, children }) => (
  <Box sx={{ minWidth: 0 }}>
    <Typography variant="caption" color="text.secondary" component="div">
      {label}
    </Typography>
    <Typography variant="body2" component="div" sx={{ overflowWrap: 'anywhere' }}>
      {children || '—'}
    </Typography>
  </Box>
);

export default Fact;
