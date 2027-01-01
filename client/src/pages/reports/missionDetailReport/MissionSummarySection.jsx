import { Alert, AlertTitle, Box, Chip, Paper, Typography } from '@mui/material';

import { formatTime } from '../../../common/util/formatter';
import { missionStyle } from '../../../common/util/styles/missionStatus';
import Fact from './Fact';
import { endIsUnknown, formatElapsed, measuresOf } from './reportFormat';

const DONE_STATUS = new Set(['complete', 'end']);

/** The mission at a glance: how it ended, what its planner warned about, when, who flew it and what it measured. */
const MissionSummarySection = ({ mission, plannerWarnings, tasks, deviceName }) => {
  const status = missionStyle(mission.status);
  const measures = (mission.results ?? []).flatMap(measuresOf);
  const deviceIds = mission.uav ?? [];

  return (
    <Paper sx={{ p: 2 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.5, mb: 2, flexWrap: 'wrap' }}>
        <Typography variant="h5">{mission.name || `Mission ${mission.id}`}</Typography>
        <Chip label={status.label} sx={status.sx} />
      </Box>
      {mission.errorMessage && (
        <Alert severity="error" sx={{ mb: 2 }}>
          {mission.errorMessage}
        </Alert>
      )}
      {plannerWarnings?.length > 0 && (
        <Alert severity="warning" sx={{ mb: 2 }}>
          <AlertTitle>The planner warned about this plan</AlertTitle>
          {plannerWarnings.map((message, index) => (
            <div key={`${message}-${index}`}>{message}</div>
          ))}
        </Alert>
      )}
      {endIsUnknown(mission) && (
        <Alert severity="info" sx={{ mb: 2 }}>
          The end of this mission was not recorded: a task without an end shows the hour after its
          start.
        </Alert>
      )}
      <Box
        sx={{
          display: 'grid',
          gap: 2,
          gridTemplateColumns: 'repeat(auto-fill, minmax(180px, 1fr))',
        }}
      >
        <Fact label="Start">{formatTime(mission.initTime, 'seconds')}</Fact>
        <Fact label="End">{formatTime(mission.endTime, 'seconds')}</Fact>
        <Fact label="Duration">{formatElapsed(mission.initTime, mission.endTime)}</Fact>
        <Fact label="Drones">{deviceIds.map(deviceName).join(', ')}</Fact>
        <Fact label="Tasks done">
          {tasks &&
            `${tasks.filter((task) => DONE_STATUS.has(task.status)).length} of ${tasks.length}`}
        </Fact>
        <Fact label="Mission id">{mission.id}</Fact>
        <Fact label="Results">
          {measures.length > 0 &&
            measures.map(({ name, value }, index) => (
              // A measure has no id, and the list never changes: it is a report.
              <div key={`${name}-${index}`}>{`${name}: ${value}`}</div>
            ))}
        </Fact>
      </Box>
    </Paper>
  );
};

export default MissionSummarySection;
