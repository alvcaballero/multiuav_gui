import { useMemo, useState } from 'react';
import {
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Box,
  Paper,
  Tab,
  TextField,
  Typography,
} from '@mui/material';
import { TabContext, TabList, TabPanel } from '@mui/lab';
import ExpandMore from '@mui/icons-material/ExpandMore';

import RoutesList from '../../../components/mission/RoutesList';
import PlaybackControls from '../../../components/playback/PlaybackControls';
import PlaybackDrones from '../../../components/playback/PlaybackDrones';
import PlaybackView from '../../../components/playback/PlaybackView';
import SelectList from '../../../common/components/SelectList';
import { useAsyncTask } from '../../../reactHelper';
import RequestDevices from './RequestDevices';

const noop = () => null;

const RequestTab = ({ request }) => {
  const [missionTypes, setMissionTypes] = useState([]);

  useAsyncTask(async () => {
    const response = await fetch('/api/planning/missionstype');
    if (response.ok) setMissionTypes(await response.json());
  }, []);

  if (!request) {
    return (
      <Typography variant="body2" color="text.secondary">
        Nobody requested this mission: its plan was loaded by hand.
      </Typography>
    );
  }

  const objective = String(request.objective ?? '');
  const type = missionTypes.find((it) => String(it.id) === objective || it.name === objective);

  return (
    <>
      <TextField
        fullWidth
        size="small"
        label="Objective"
        value={type?.name || objective || '—'}
        slotProps={{ input: { readOnly: true } }}
        sx={{ mb: 1 }}
      />
      <Accordion disableGutters>
        <AccordionSummary expandIcon={<ExpandMore />}>
          <Typography>Interest elements</Typography>
        </AccordionSummary>
        <AccordionDetails>
          {request.locations && <SelectList Data={request.locations} />}
        </AccordionDetails>
      </Accordion>
      <Accordion disableGutters>
        <AccordionSummary expandIcon={<ExpandMore />}>
          <Typography>Devices</Typography>
        </AccordionSummary>
        <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
          <RequestDevices devices={request.devices} />
        </AccordionDetails>
      </Accordion>
    </>
  );
};

/** The map of the mission with its plan, what was asked and the playback of what was flown, all on one clock. */
const MissionMapPanel = ({
  plan,
  request,
  routes,
  markers,
  tracks,
  paths,
  startPositions,
  clock,
  tabValue,
  onTabChange,
}) => {
  const [followId, setFollowId] = useState(null);

  // RoutesList edits `route[]`; missions stored as a task graph only carry `tasks[]`.
  const editorMission = useMemo(() => plan && { ...plan, route: routes }, [plan, routes]);

  return (
    <Paper sx={{ overflow: 'hidden' }}>
      <Box
        sx={{
          display: 'flex',
          flexDirection: { xs: 'column-reverse', md: 'row' },
          height: { md: 560 },
        }}
      >
        <Box
          sx={{
            width: { xs: 'auto', md: 380 },
            maxHeight: { xs: 420, md: 'none' },
            flexShrink: 0,
            display: 'flex',
            flexDirection: 'column',
            borderRight: { md: 1 },
            borderColor: { md: 'divider' },
          }}
        >
          <TabContext value={tabValue}>
            <Box sx={{ borderBottom: 1, borderColor: 'divider' }}>
              <TabList onChange={onTabChange} variant="fullWidth" aria-label="Mission sections">
                <Tab label="Plan" value="plan" />
                <Tab label="Request" value="request" />
                <Tab label="Playback" value="playback" />
              </TabList>
            </Box>
            <Box sx={{ flex: 1, minHeight: 0, overflowY: 'auto' }}>
              <TabPanel value="plan" sx={{ p: 1 }}>
                {editorMission && (
                  <RoutesList
                    mission={editorMission}
                    setmission={noop}
                    setScrool={noop}
                    NoEdit={true}
                  />
                )}
              </TabPanel>
              <TabPanel value="request" sx={{ p: 1 }}>
                <RequestTab request={request} />
              </TabPanel>
              <TabPanel value="playback" sx={{ p: 1 }}>
                {tracks.length > 0 ? (
                  <PlaybackDrones
                    tracks={tracks}
                    clock={clock}
                    followId={followId}
                    onFollow={setFollowId}
                  />
                ) : (
                  <Typography variant="body2" color="text.secondary">
                    No recorded positions to play back.
                  </Typography>
                )}
              </TabPanel>
            </Box>
          </TabContext>
        </Box>
        <Box sx={{ flex: { xs: 'none', md: 1 }, minWidth: 0, height: { xs: 360, md: 'auto' } }}>
          <PlaybackView
            tracks={tracks}
            paths={paths}
            clock={clock}
            followId={followId}
            routes={routes}
            markers={markers}
            positions={startPositions}
          />
        </Box>
      </Box>
      <Box sx={{ borderTop: 1, borderColor: 'divider' }}>
        <PlaybackControls clock={clock} tracks={tracks} />
      </Box>
    </Paper>
  );
};

export default MissionMapPanel;
