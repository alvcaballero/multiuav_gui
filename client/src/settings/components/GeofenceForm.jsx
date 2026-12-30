import {
  Alert,
  Box,
  Button,
  Checkbox,
  FormControlLabel,
  MenuItem,
  TextField,
  Typography,
} from '@mui/material';
import { useTheme } from '@mui/material/styles';
import {
  circleArea,
  isGeofenceComplete,
  isLineArea,
  parseCircle,
} from '../../common/util/geofenceArea';

const hintFor = (drawing, area) => {
  if (drawing === 'circle') return 'Click on the map to place the center.';
  if (drawing === 'polygon' && !area) {
    return 'Click on the map to add each corner. Click the first one again to close the shape.';
  }
  if (parseCircle(area)) return 'Set the radius here, or move the center.';
  return 'Drag a corner to move it, or a middle point to add one.';
};

const GeofenceForm = ({
  draft,
  drawing,
  onChange,
  onRedraw,
  onMoveCenter,
  onSave,
  onCancel,
  onDelete,
}) => {
  const theme = useTheme();
  const attributes = draft.attributes ?? {};
  const circle = parseCircle(draft.area);

  const setAttribute = (key, value) =>
    onChange({ ...draft, attributes: { ...attributes, [key]: value } });

  return (
    <Box sx={{ p: 2, display: 'flex', flexDirection: 'column', gap: 2, overflowY: 'auto' }}>
      <Typography variant="subtitle1">{draft.id ? 'Edit geofence' : 'New geofence'}</Typography>
      <Alert severity="info">{hintFor(drawing, draft.area)}</Alert>
      {isLineArea(draft.area) && (
        <Alert severity="warning">This is a line: it encloses no area. Redraw it as a shape.</Alert>
      )}

      <TextField
        label="Name"
        value={draft.name ?? ''}
        onChange={(event) => onChange({ ...draft, name: event.target.value })}
        required
        autoFocus
      />
      <TextField
        select
        label="Type"
        value={attributes.type ?? 'no-fly'}
        onChange={(e) => setAttribute('type', e.target.value)}
      >
        <MenuItem value="no-fly">No-fly zone</MenuItem>
      </TextField>
      {circle && (
        <TextField
          label="Radius (m)"
          type="number"
          value={circle.radius || ''}
          onChange={(event) =>
            onChange({
              ...draft,
              area: circleArea({ ...circle, radius: Number(event.target.value) }),
            })
          }
          slotProps={{ htmlInput: { min: 1 } }}
        />
      )}
      <TextField
        label="Description"
        value={draft.description ?? ''}
        onChange={(event) => onChange({ ...draft, description: event.target.value })}
        multiline
      />
      <TextField
        label="Color"
        type="color"
        value={attributes.color ?? theme.palette.geometry.main}
        onChange={(event) => setAttribute('color', event.target.value)}
      />
      <FormControlLabel
        control={
          <Checkbox
            checked={!!attributes.hide}
            onChange={(e) => setAttribute('hide', e.target.checked)}
          />
        }
        label="Hide on map"
      />

      <Box sx={{ display: 'flex', gap: 1, flexWrap: 'wrap' }}>
        {circle ? (
          <Button size="small" onClick={onMoveCenter}>
            Move center
          </Button>
        ) : (
          drawing !== 'circle' && (
            <Button size="small" onClick={onRedraw}>
              Redraw shape
            </Button>
          )
        )}
        {draft.id && (
          <Button size="small" color="error" onClick={onDelete}>
            Delete
          </Button>
        )}
      </Box>

      <Alert severity="warning">
        A device entering or leaving raises an alert. Plans are not checked against geofences yet.
      </Alert>

      <Box sx={{ display: 'flex', gap: 2 }}>
        <Button fullWidth variant="outlined" onClick={onCancel}>
          Cancel
        </Button>
        <Button
          fullWidth
          variant="contained"
          onClick={onSave}
          disabled={!isGeofenceComplete(draft)}
        >
          Save
        </Button>
      </Box>
    </Box>
  );
};

export default GeofenceForm;
