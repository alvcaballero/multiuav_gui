import {
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Box,
  Button,
  Chip,
  Stack,
  Typography,
} from '@mui/material';
import ExpandMore from '@mui/icons-material/ExpandMore';
import BaseList from './BaseList';
import ElementList from './ElementList';

const ElementsTab = ({ markers, setMarkersBase, setMarkersElements, onSaveGlobalMarkers }) => {
  const baseCount = markers.bases?.length ?? 0;
  const elementCount = (markers.elements ?? []).reduce(
    (acc, group) => acc + (group.items?.length ?? 0),
    0,
  );

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', height: '100%', overflow: 'hidden' }}>
      <Box sx={{ flex: 1, minHeight: 0, overflowY: 'auto', p: 1.5 }}>
        <Stack spacing={1.25}>
          <Accordion variant="outlined" disableGutters sx={{ '&::before': { display: 'none' } }}>
            <AccordionSummary
              expandIcon={<ExpandMore fontSize="small" />}
              sx={{
                minHeight: 42,
                px: 1.25,
                '& .MuiAccordionSummary-content': { my: 0.75, alignItems: 'center', gap: 1 },
              }}
            >
              <Typography variant="body2" sx={{ fontWeight: 600, flex: 1 }}>
                Bases
              </Typography>
              <Chip
                size="small"
                variant="outlined"
                label={baseCount}
                sx={{ height: 20, fontSize: '0.7rem' }}
              />
            </AccordionSummary>
            <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
              <BaseList markers={markers.bases} setMarkers={setMarkersBase} />
            </AccordionDetails>
          </Accordion>

          <Accordion variant="outlined" disableGutters sx={{ '&::before': { display: 'none' } }}>
            <AccordionSummary
              expandIcon={<ExpandMore fontSize="small" />}
              sx={{
                minHeight: 42,
                px: 1.25,
                '& .MuiAccordionSummary-content': { my: 0.75, alignItems: 'center', gap: 1 },
              }}
            >
              <Typography variant="body2" sx={{ fontWeight: 600, flex: 1 }}>
                Interest Elements
              </Typography>
              <Chip
                size="small"
                variant="outlined"
                label={elementCount}
                sx={{ height: 20, fontSize: '0.7rem' }}
              />
            </AccordionSummary>
            <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
              <ElementList markers={markers.elements} setMarkers={setMarkersElements} />
            </AccordionDetails>
          </Accordion>
        </Stack>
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
};

export default ElementsTab;
