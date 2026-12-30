import { useMemo } from 'react';
import {
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Autocomplete,
  Box,
  Button,
  Chip,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import ExpandMore from '@mui/icons-material/ExpandMore';
import SelectField from '../../common/components/SelectField';
import SelectList from '../../common/components/SelectList';
import { shapeGroupId, shapeName } from '../../common/util/planningService';
import { useMarkerTypes } from '../../common/util/useMarkerTypes';

const normalizeSearch = (text) =>
  String(text ?? '')
    .toLowerCase()
    .replace(/[\s_-]+/g, '');

const PlanningTab = ({
  missionRequest,
  markers,
  onUpdateId,
  onUpdateName,
  onUpdateObjective,
  onGetItems,
  setLocations,
  onAddLocation,
  plannerId,
  onSelectPlanner,
  shapeNumber,
  onNewShape,
}) => {
  const { types: markerTypes } = useMarkerTypes();
  // Lines and areas are drawn vertex by vertex: the page says which one the next click adds to
  const shape = shapeName(missionRequest.objetivo.type);
  const drawing = (missionRequest.loc ?? []).find(
    (group) => group.items?.[0]?.groupId === shapeGroupId(shapeNumber),
  );

  const totalTargets = useMemo(
    () => (missionRequest.loc ?? []).reduce((sum, group) => sum + (group.items?.length ?? 0), 0),
    [missionRequest.loc],
  );

  // Build flat options for selecting either a full target group or an individual target without clicking the map
  const targetOptions = useMemo(() => {
    const groups = markers?.elements ?? [];
    const typeNameById = new Map(markerTypes.map((t) => [t.id, t.name]));
    const options = [];
    groups.forEach((group, gIdx) => {
      const items = group.items ?? [];
      if (items.length === 0) return;
      const groupName = group.name || `Group ${gIdx + 1}`;
      const typeName = typeNameById.get(group.type) ?? (group.type ? String(group.type) : '');
      const groupHeader = typeName ? `${groupName} · ${typeName}` : groupName;
      const groupId = group.groupId ?? gIdx;

      if (items.length > 1) {
        options.push({
          key: `group-${groupId}`,
          kind: 'group',
          groupName,
          groupHeader,
          typeName,
          typeId: group.type,
          groupId,
          label: `All in "${groupName}" (${items.length} targets)`,
          items,
        });
      }

      items.forEach((item, iIdx) => {
        options.push({
          key: `item-${groupId}-${item.id ?? item.itemId ?? iIdx}`,
          kind: 'item',
          groupName,
          groupHeader,
          typeName,
          typeId: group.type,
          groupId,
          label: item.name || `Target ${iIdx + 1}`,
          item,
          itemIndex: iIdx,
        });
      });
    });
    return options;
  }, [markers?.elements, markerTypes]);

  const handlePickTarget = (_, option) => {
    if (!option || !onAddLocation) return;

    if (option.kind === 'group') {
      onAddLocation(
        option.items.map((item, idx) => ({
          latitude: item.latitude,
          longitude: item.longitude,
          name: item.name || `Target ${idx + 1}`,
          title: item.name || `${idx}`,
          groupId: option.groupId,
          groupName: option.groupName,
          typeId: option.typeId,
          id: item.id ?? idx,
          type: 'object',
        })),
      );
      return;
    }

    const { item, itemIndex, groupId, groupName, typeId } = option;
    onAddLocation({
      latitude: item.latitude,
      longitude: item.longitude,
      name: item.name || `Target ${itemIndex + 1}`,
      title: item.name || `${itemIndex}`,
      groupId,
      groupName,
      typeId,
      id: item.id ?? itemIndex,
      type: 'object',
    });
  };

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

        <Accordion defaultExpanded>
          <AccordionSummary expandIcon={<ExpandMore fontSize="small" />} component="div">
            <Typography variant="body2" sx={{ flexShrink: 0 }}>
              Inspect
            </Typography>
            <Tooltip
              title={
                missionRequest.objetivo.hasOwnProperty('description')
                  ? missionRequest.objetivo.description
                  : 'Select targets below or click on the 2D map'
              }
            >
              <Typography
                variant="caption"
                color="text.secondary"
                noWrap
                sx={{ flex: 1, minWidth: 0 }}
              >
                {`· ${
                  missionRequest.objetivo.hasOwnProperty('description')
                    ? missionRequest.objetivo.description
                    : 'Select targets below or on map'
                }`}
              </Typography>
            </Tooltip>
            <Chip
              size="small"
              variant="outlined"
              label={totalTargets}
              sx={{ height: 20, fontSize: '0.7rem', flexShrink: 0 }}
            />
            {totalTargets > 0 && (
              <Button
                size="small"
                color="inherit"
                sx={{
                  minWidth: 0,
                  px: 0.75,
                  py: 0,
                  fontSize: '0.72rem',
                  textTransform: 'none',
                  flexShrink: 0,
                }}
                onClick={(e) => {
                  e.stopPropagation();
                  setLocations([]);
                }}
              >
                Clear
              </Button>
            )}
          </AccordionSummary>
          <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1 }}>
            {targetOptions.length > 0 && (
              <Autocomplete
                size="small"
                options={targetOptions}
                value={null}
                blurOnSelect
                groupBy={(option) => option.groupHeader}
                getOptionLabel={(option) => option.label}
                isOptionEqualToValue={(a, b) => a.key === b.key}
                filterOptions={(options, { inputValue }) => {
                  const query = normalizeSearch(inputValue);
                  if (!query) return options;
                  return options.filter((opt) =>
                    normalizeSearch(`${opt.label} ${opt.groupName} ${opt.typeName}`).includes(
                      query,
                    ),
                  );
                }}
                onChange={handlePickTarget}
                renderOption={(props, option) => {
                  const { key, ...rest } = props;
                  return (
                    <Box
                      component="li"
                      key={key}
                      {...rest}
                      sx={{
                        fontSize: '0.82rem',
                        fontWeight: option.kind === 'group' ? 600 : 400,
                      }}
                    >
                      {option.label}
                    </Box>
                  );
                }}
                renderInput={(params) => (
                  <TextField
                    {...params}
                    label="Add target or group"
                    placeholder="Search by target, group or type…"
                    variant="outlined"
                  />
                )}
              />
            )}

            {shape && (
              <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
                <Typography variant="caption" color="text.secondary" sx={{ flex: 1 }}>
                  {`Each click on the map adds a vertex to ${shape} ${shapeNumber}. A whole group from the list is one of its own.`}
                </Typography>
                <Button
                  size="small"
                  variant="outlined"
                  disabled={!drawing}
                  onClick={onNewShape}
                  sx={{ flexShrink: 0, textTransform: 'none' }}
                >
                  {`New ${shape.toLowerCase()}`}
                </Button>
              </Box>
            )}

            <SelectList
              Data={missionRequest.loc}
              setData={setLocations}
              markersElements={markers?.elements}
            />
          </AccordionDetails>
        </Accordion>
      </Stack>
    </Box>
  );
};

export default PlanningTab;
