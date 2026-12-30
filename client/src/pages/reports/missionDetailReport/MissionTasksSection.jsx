import {
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Alert,
  Box,
  Chip,
  IconButton,
  ImageList,
  ImageListItem,
  ImageListItemBar,
  Table,
  TableBody,
  TableCell,
  TableContainer,
  TableHead,
  TableRow,
  Typography,
} from '@mui/material';
import ExpandMoreIcon from '@mui/icons-material/ExpandMore';
import PlayCircleOutlineIcon from '@mui/icons-material/PlayCircleOutlined';
import SlowMotionVideoIcon from '@mui/icons-material/SlowMotionVideo';

import Fact from './Fact';
import { isImageFile, isVideoFile } from './fileKind';
import { formatElapsed, measuresOf, taskEvents } from './reportFormat';
import { formatTime } from '../../../common/util/formatter';
import { eventColor, eventTextColor } from '../../../common/util/styles/eventStyle';
import { taskStyle } from '../../../common/util/styles/missionStatus';

const Heading = ({ children }) => (
  <Typography variant="subtitle1" sx={{ mt: 2, mb: 0.5, fontWeight: 'bold' }}>
    {children}
  </Typography>
);

const TaskEvents = ({ items, onShowTime }) => (
  <TableContainer>
    <Table size="small">
      <TableHead>
        <TableRow>
          <TableCell>Type</TableCell>
          <TableCell>Action</TableCell>
          <TableCell>Time</TableCell>
          <TableCell>Message</TableCell>
          {onShowTime && <TableCell padding="checkbox" />}
        </TableRow>
      </TableHead>
      <TableBody>
        {items.map((event) => (
          <TableRow key={event.id} hover>
            <TableCell>
              <Chip
                label={event.type}
                size="small"
                sx={{ backgroundColor: eventColor(event.type), color: eventTextColor(event.type) }}
              />
            </TableCell>
            <TableCell>{event.attributes?.action ?? '—'}</TableCell>
            <TableCell>{formatTime(event.eventTime, 'seconds')}</TableCell>
            <TableCell>{event.attributes?.message}</TableCell>
            {onShowTime && (
              <TableCell padding="checkbox">
                <IconButton
                  size="small"
                  title="See this moment in the playback"
                  onClick={() => onShowTime(new Date(event.eventTime).getTime())}
                >
                  <SlowMotionVideoIcon fontSize="small" />
                </IconButton>
              </TableCell>
            )}
          </TableRow>
        ))}
      </TableBody>
    </Table>
  </TableContainer>
);

const fileButtonStyle = {
  display: 'block',
  width: '100%',
  height: '100%',
  padding: 0,
  border: 'none',
  background: 'none',
  cursor: 'pointer',
};

// Grid of clickable thumbnails. Videos have no <img> to show, so they render a
// play icon over a dark tile; both kinds open in the big viewer via onSelectFile.
const FileGrid = ({ items, onSelectFile }) => (
  <ImageList
    sx={{
      maxHeight: 500,
      gridTemplateColumns: 'repeat(auto-fill, minmax(220px, 1fr)) !important',
    }}
    rowHeight={164}
  >
    {items.map((item) => (
      <ImageListItem key={item.id}>
        <button type="button" onClick={() => onSelectFile(item)} style={fileButtonStyle}>
          {isVideoFile(item.name) ? (
            <Box
              sx={{
                height: 1,
                display: 'grid',
                placeItems: 'center',
                bgcolor: 'grey.900',
                color: 'grey.300',
              }}
            >
              <PlayCircleOutlineIcon fontSize="large" />
            </Box>
          ) : (
            <img
              src={`/api/files/download/${item.path}${item.name}`}
              alt={item.name}
              loading="lazy"
              style={{ width: '100%', height: '100%', objectFit: 'cover' }}
            />
          )}
          <ImageListItemBar
            title={item.name}
            sx={{ '.MuiImageListItemBar-title': { fontSize: 11 } }}
          />
        </button>
      </ImageListItem>
    ))}
  </ImageList>
);

const TaskReport = ({ task, files, events, deviceName, onSelectFile, onShowTime }) => {
  const images = files.filter((item) => isImageFile(item.name));
  const videos = files.filter((item) => isVideoFile(item.name));
  const status = taskStyle(task.status);
  const measures = measuresOf(task.result);
  const counts = [
    [events.length, 'events'],
    [images.length, 'images'],
    [videos.length, 'videos'],
  ].filter(([count]) => count > 0);

  return (
    <Accordion defaultExpanded disableGutters>
      <AccordionSummary expandIcon={<ExpandMoreIcon />}>
        <Box
          sx={{
            display: 'flex',
            alignItems: 'center',
            columnGap: 1.5,
            rowGap: 0.5,
            flexWrap: 'wrap',
            width: 1,
            pr: 1,
          }}
        >
          <Typography variant="h6">
            {task.action ? `${task.taskKey} · ${task.action}` : task.taskKey}
          </Typography>
          <Chip label={status.label} size="small" sx={status.sx} />
          <Typography>{task.deviceId == null ? '—' : deviceName(task.deviceId)}</Typography>
          <Typography variant="body2" color="text.secondary" sx={{ ml: 'auto' }}>
            {counts.map(([count, name]) => `${count} ${name}`).join(' · ')}
          </Typography>
        </Box>
      </AccordionSummary>
      <AccordionDetails>
        {task.errorMessage && (
          <Alert severity={task.status === 'error' ? 'error' : 'warning'} sx={{ mb: 2 }}>
            {task.errorMessage}
          </Alert>
        )}
        <Box
          sx={{
            display: 'grid',
            gap: 1.5,
            gridTemplateColumns: 'repeat(auto-fill, minmax(170px, 1fr))',
          }}
        >
          <Fact label="Start">{formatTime(task.initTime, 'seconds')}</Fact>
          <Fact label="End">{formatTime(task.endTime, 'seconds')}</Fact>
          <Fact label="Duration">{formatElapsed(task.initTime, task.endTime)}</Fact>
          <Fact label="Waypoints">
            {task.totalWp > 0 && `${task.currentWp ?? 0} of ${task.totalWp}`}
          </Fact>
          <Fact label="Depends on">{(task.dependsOn ?? []).join(', ')}</Fact>
          <Fact label="Task id">{task.id}</Fact>
          <Fact label="Result">
            {measures.length > 0 &&
              measures.map(({ name, value }, index) => (
                // A measure has no id, and the list never changes: it is a report.
                <div key={`${name}-${index}`}>{`${name}: ${value}`}</div>
              ))}
          </Fact>
        </Box>

        {events.length > 0 && (
          <>
            <Heading>{`Events (${events.length})`}</Heading>
            <TaskEvents items={events} onShowTime={onShowTime} />
          </>
        )}
        {images.length > 0 && (
          <>
            <Heading>{`Images (${images.length})`}</Heading>
            <FileGrid items={images} onSelectFile={onSelectFile} />
          </>
        )}
        {videos.length > 0 && (
          <>
            <Heading>{`Videos (${videos.length})`}</Heading>
            <FileGrid items={videos} onSelectFile={onSelectFile} />
          </>
        )}
      </AccordionDetails>
    </Accordion>
  );
};

/** One block per task. `onShowTime(ms)` moves the playback to an event; absent when there is nothing to play. */
const MissionTasksSection = ({
  mission,
  tasks,
  files,
  events,
  deviceName,
  onSelectFile,
  onShowTime,
}) => (
  <Box>
    <Typography variant="h6" gutterBottom>
      Tasks
    </Typography>
    {tasks.map((task) => (
      <TaskReport
        key={task.id}
        task={task}
        files={(files ?? []).filter((item) => item && item.taskId == task.id)}
        events={taskEvents(events ?? [], task, tasks, mission)}
        deviceName={deviceName}
        onSelectFile={onSelectFile}
        onShowTime={onShowTime}
      />
    ))}
  </Box>
);

export default MissionTasksSection;
