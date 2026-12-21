import { Box, Button } from '@mui/material';
import ElementList from './ElementList';

const ElementsTab = ({ markers, setMarkersElements, onSaveGlobalMarkers }) => (
  <Box sx={{ display: 'flex', flexDirection: 'column', height: '100%', overflow: 'hidden' }}>
    <Box sx={{ flex: 1, minHeight: 0, overflowY: 'auto', p: 1.5 }}>
      <ElementList markers={markers.elements} setMarkers={setMarkersElements} />
    </Box>

    <Box
      sx={{
        flexShrink: 0,
        p: 1.5,
        borderTop: 1,
        borderColor: 'divider',
      }}
    >
      <Button variant="contained" size="small" fullWidth onClick={onSaveGlobalMarkers}>
        Save global bases and targets
      </Button>
    </Box>
  </Box>
);

export default ElementsTab;
