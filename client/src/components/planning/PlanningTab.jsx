import {
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Box,
  Chip,
  Stack,
  TextField,
  Typography,
} from '@mui/material';
import ExpandMore from '@mui/icons-material/ExpandMore';
import SelectField from '../../common/components/SelectField';
import SelectList from '../../common/components/SelectList';

const PlanningTab = ({
  missionRequest,
  onUpdateId,
  onUpdateName,
  onUpdateObjective,
  onGetItems,
  setLocations,
  plannerId,
  onSelectPlanner,
}) => {
  const locCount = missionRequest.loc?.length ?? 0;

  return (
    <Box sx={{ height: '100%', overflowY: 'auto', p: 1.5 }}>
      <Stack spacing={1.5}>
        <Box sx={{ display: 'grid', gridTemplateColumns: '110px 1fr', gap: 1 }}>
          <TextField
            required
            fullWidth
            size="small"
            label="ID"
            type="number"
            variant="outlined"
            defaultValue={missionRequest.id ? missionRequest.id : 123}
            onBlur={onUpdateId}
          />
          <TextField
            required
            fullWidth
            size="small"
            label="Mission Name"
            variant="outlined"
            value={missionRequest.name ? missionRequest.name : ''}
            onChange={onUpdateName}
          />
        </Box>

        <SelectField
          emptyValue={null}
          fullWidth
          size="small"
          label="Objective"
          value={missionRequest.objetivo.hasOwnProperty('id') ? missionRequest.objetivo.id : 1}
          endpoint="/api/planning/missionstype"
          keyGetter={(it) => it.id}
          titleGetter={(it) => it.name}
          onChange={onUpdateObjective}
          getItems={onGetItems}
        />

        {/* The server says which planners can plan this objective and why not the others; keyed by the objective
            because SelectField keeps its old list until the new endpoint answers. */}
        <SelectField
          key={missionRequest.objetivo.id}
          fullWidth
          size="small"
          label="Planner"
          value={plannerId}
          emptyValue=""
          emptyTitle="Automatic (default planner for objective)"
          endpoint={`/api/planners?missionType=${missionRequest.objetivo.id}`}
          keyGetter={(it) => it.id}
          titleGetter={(it) =>
            it.supports ? it.label || it.id : `${it.label || it.id} — ${it.unsupportedReason}`
          }
          itemDisabled={(it) => !it.supports}
          onChange={(e) => onSelectPlanner(e.target.value)}
        />

        <Accordion
          variant="outlined"
          disableGutters
          defaultExpanded
          sx={{ '&::before': { display: 'none' } }}
        >
          <AccordionSummary
            expandIcon={<ExpandMore fontSize="small" />}
            sx={{
              minHeight: 42,
              px: 1.25,
              '& .MuiAccordionSummary-content': { my: 0.75, alignItems: 'center', gap: 1 },
            }}
          >
            <Typography variant="body2" sx={{ fontWeight: 600, flex: 1 }}>
              Points to inspect
            </Typography>
            <Chip
              size="small"
              variant="outlined"
              label={locCount}
              sx={{ height: 20, fontSize: '0.7rem' }}
            />
          </AccordionSummary>
          <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
            <Typography variant="caption" color="text.secondary">
              {missionRequest.objetivo.hasOwnProperty('description')
                ? missionRequest.objetivo.description
                : 'Select points by clicking on the 2D map'}
            </Typography>
            <SelectList Data={missionRequest.loc} setData={setLocations} />
          </AccordionDetails>
        </Accordion>
      </Stack>
    </Box>
  );
};

export default PlanningTab;
