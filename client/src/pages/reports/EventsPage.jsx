import { useState } from 'react';
import { useSelector } from 'react-redux';
import { useAsyncTask } from '../../reactHelper';

import {
  Typography,
  Table,
  TableContainer,
  TableHead,
  TableRow,
  TableCell,
  TableBody,
  TablePagination,
  TextField,
  Chip,
  Box,
} from '@mui/material';
import { makeStyles } from 'tss-react/mui';

import EventBusyIcon from '@mui/icons-material/EventBusy';
import { formatTime } from '../../common/util/formatter';
import { eventColor, eventTextColor } from '../../common/util/styles/eventStyle';
import PageLayout from '../../common/components/PageLayout';
import TableShimmer from '../../common/components/TableShimmer';
import ReportsMenu from './components/ReportsMenu';

const useStyles = makeStyles()((theme) => ({
  header: {
    position: 'sticky',
    top: 0,
    zIndex: 1,
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'flex-end',
    padding: theme.spacing(2),
    backgroundColor: theme.palette.background.paper,
    borderBottom: `1px solid ${theme.palette.divider}`,
  },
  empty: {
    display: 'flex',
    flexDirection: 'column',
    alignItems: 'center',
    gap: theme.spacing(1),
    padding: theme.spacing(6),
    color: theme.palette.text.secondary,
  },
}));

const today = () => new Date().toISOString().slice(0, 10);

const PAGE_SIZE = 100;

const EventsPage = () => {
  const { classes } = useStyles();

  const [date, setDate] = useState(() => today());
  const [page, setPage] = useState(0);
  const [total, setTotal] = useState(0);
  const [items, setItems] = useState(null);
  const devices = useSelector((state) => state.devices.items);

  useAsyncTask(
    async ({ signal }) => {
      setItems(null);
      const params = new URLSearchParams({
        from: `${date}T00:00:00`,
        to: `${date}T23:59:59`,
        limit: PAGE_SIZE,
        offset: page * PAGE_SIZE,
      });
      // The signal keeps a slow page from landing over the one asked for later.
      const response = await fetch(`/api/events?${params}`, { signal });
      if (response.ok) {
        setTotal(Number(response.headers.get('X-Total-Count')));
        setItems(await response.json());
      } else {
        throw Error(await response.text());
      }
    },
    [date, page],
  );

  return (
    <PageLayout menu={<ReportsMenu />} breadcrumbs={['Reports', 'Events']}>
      <div className={classes.header}>
        <TextField
          type="date"
          size="small"
          label="Date"
          variant="outlined"
          value={date}
          onChange={(e) => {
            setDate(e.target.value);
            setPage(0);
          }}
          slotProps={{ htmlInput: { max: today() }, inputLabel: { shrink: true } }}
        />
      </div>
      <TableContainer>
        <Table size="small">
          <TableHead>
            <TableRow>
              <TableCell>UAV</TableCell>
              <TableCell>Type</TableCell>
              <TableCell>Action</TableCell>
              <TableCell>Time</TableCell>
              <TableCell>Message</TableCell>
            </TableRow>
          </TableHead>
          <TableBody>
            {items ? (
              items.map((event) => (
                <TableRow key={event.id} hover>
                  <TableCell>
                    {event.deviceId ? (devices[event.deviceId]?.name ?? event.deviceId) : 'GCS'}
                  </TableCell>
                  <TableCell>
                    <Chip
                      label={event.type}
                      size="small"
                      sx={{
                        backgroundColor: eventColor(event.type),
                        color: eventTextColor(event.type),
                      }}
                    />
                  </TableCell>
                  <TableCell>{event.attributes?.action ?? '—'}</TableCell>
                  <TableCell>{formatTime(event.eventTime, 'minutes')}</TableCell>
                  <TableCell>{event.attributes?.message}</TableCell>
                </TableRow>
              ))
            ) : (
              <TableShimmer columns={5} />
            )}
          </TableBody>
        </Table>
      </TableContainer>
      {total > PAGE_SIZE && (
        <TablePagination
          component="div"
          count={total}
          page={page}
          rowsPerPage={PAGE_SIZE}
          rowsPerPageOptions={[PAGE_SIZE]}
          onPageChange={(_, next) => setPage(next)}
        />
      )}
      {items && items.length === 0 && (
        <Box className={classes.empty}>
          <EventBusyIcon fontSize="large" />
          <Typography variant="body2">No events for this date</Typography>
        </Box>
      )}
    </PageLayout>
  );
};

export default EventsPage;
