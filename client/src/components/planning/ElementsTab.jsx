import React from 'react';
import {
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Box,
  Button,
  Divider,
  Typography,
} from '@mui/material';
import ExpandMore from '@mui/icons-material/ExpandMore';
import { makeStyles } from 'tss-react/mui';
import BaseList from './BaseList';
import ElementList from './ElementList';

const useStyles = makeStyles()((theme) => ({
  details: {
    display: 'flex',
    flexDirection: 'column',
    gap: theme.spacing(2),
    paddingBottom: theme.spacing(3),
  },
  root: {
    display: 'flex',
    flexDirection: 'column',
    maxHeight: 'calc(100vh - 240px)',
  },
  // Only the lists scroll: with many bases the button stays where it is.
  list: {
    flex: 1,
    minHeight: 0,
    overflowY: 'auto',
    paddingRight: '8px',
  },
  footer: {
    flexShrink: 0,
    paddingTop: theme.spacing(1.5),
    borderTop: `1px solid ${theme.palette.divider}`,
  },
}));

const ElementsTab = ({ markers, setMarkersBase, setMarkersElements, onSaveGlobalMarkers }) => {
  const { classes } = useStyles();

  return (
    <div className={classes.root}>
      <div className={classes.list}>
        <Accordion>
          <AccordionSummary expandIcon={<ExpandMore />}>
            <Typography>Base elements</Typography>
          </AccordionSummary>
          <AccordionDetails className={classes.details}>
            <BaseList markers={markers.bases} setMarkers={setMarkersBase} />
          </AccordionDetails>
        </Accordion>
        <Divider />
        <Accordion>
          <AccordionSummary expandIcon={<ExpandMore />}>
            <Typography>Interest Elements</Typography>
          </AccordionSummary>
          <AccordionDetails className={classes.details}>
            <ElementList markers={markers.elements} setMarkers={setMarkersElements} />
          </AccordionDetails>
        </Accordion>
      </div>
      <Box className={classes.footer} sx={{ textAlign: 'center' }}>
        <Button variant="contained" fullWidth onClick={onSaveGlobalMarkers}>
          Save global bases and targets
        </Button>
      </Box>
    </div>
  );
};

export default ElementsTab;
