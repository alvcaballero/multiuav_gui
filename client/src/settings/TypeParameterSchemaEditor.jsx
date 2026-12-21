import {
  Box,
  Button,
  IconButton,
  MenuItem,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import DeleteIcon from '@mui/icons-material/Delete';
import AddIcon from '@mui/icons-material/Add';

const RESERVED_KEYS = new Set(['geometry', 'parameterDefs']);

const DATA_TYPES = [
  { value: 'number', label: 'Number' },
  { value: 'string', label: 'Text' },
  { value: 'boolean', label: 'Yes/No' },
  { value: 'enum', label: 'Enum' },
];

const emptyDef = () => ({
  key: '',
  label: '',
  dataType: 'number',
  unit: '',
  options: [],
  default: '',
});

const castDefault = (raw, dataType) => {
  if (raw === '' || raw == null) return raw;
  if (dataType === 'number') {
    const num = Number(raw);
    return Number.isFinite(num) ? num : raw;
  }
  if (dataType === 'boolean') {
    if (raw === 'true') return true;
    if (raw === 'false') return false;
    return raw;
  }
  return raw;
};

/**
 * Form-builder for an ElementType's `parameterDefs` — the set of
 * configurable state parameters every item of that type will expose (e.g. a
 * wind turbine's `nacelle_heading_deg`/`operational_status`).
 */
const TypeParameterSchemaEditor = ({ value, onChange }) => {
  const defs = value || [];

  const updateDef = (index, patch) => {
    const next = defs.map((def, i) => (i === index ? { ...def, ...patch } : def));
    onChange(next);
  };

  const addDef = () => onChange([...defs, emptyDef()]);
  const removeDef = (index) => onChange(defs.filter((_, i) => i !== index));

  const keyError = (def, index) => {
    if (!def.key) return null;
    if (RESERVED_KEYS.has(def.key)) return `"${def.key}" is a reserved key`;
    if (!/^[a-zA-Z_][a-zA-Z0-9_]*$/.test(def.key)) return 'Must be a valid identifier';
    if (defs.some((other, i) => i !== index && other.key === def.key)) return 'Duplicate key';
    return null;
  };

  return (
    <Stack spacing={1.25}>
      {defs.length === 0 && (
        <Typography variant="body2" color="text.secondary">
          This element type has no configurable parameters yet.
        </Typography>
      )}
      {defs.map((def, index) => {
        const error = keyError(def, index);
        return (
          <Box
            key={index}
            sx={{
              border: '1px solid',
              borderColor: 'divider',
              borderRadius: 1,
              p: 1.25,
              display: 'flex',
              flexDirection: 'column',
              gap: 1,
            }}
          >
            {/* Row 1: Key + Label + compact Delete button */}
            <Box sx={{ display: 'flex', alignItems: 'flex-start', gap: 1 }}>
              <TextField
                fullWidth
                required
                size="small"
                label="Key"
                value={def.key}
                error={Boolean(error)}
                helperText={error}
                onChange={(event) => updateDef(index, { key: event.target.value.trim() })}
              />
              <TextField
                fullWidth
                required
                size="small"
                label="Label"
                value={def.label}
                onChange={(event) => updateDef(index, { label: event.target.value })}
              />
              <Tooltip title="Remove parameter">
                <IconButton
                  size="small"
                  onClick={() => removeDef(index)}
                  aria-label="Remove parameter"
                  sx={{ mt: 0.5, flexShrink: 0 }}
                >
                  <DeleteIcon fontSize="small" />
                </IconButton>
              </Tooltip>
            </Box>

            {/* Row 2: Type + Unit + Default */}
            <Box
              sx={{
                display: 'grid',
                gridTemplateColumns: '1fr 0.85fr 1fr',
                gap: 1,
              }}
            >
              <TextField
                select
                fullWidth
                size="small"
                label="Data type"
                value={def.dataType}
                onChange={(event) => {
                  const dataType = event.target.value;
                  updateDef(index, { dataType, default: castDefault(def.default, dataType) });
                }}
              >
                {DATA_TYPES.map((option) => (
                  <MenuItem key={option.value} value={option.value}>
                    {option.label}
                  </MenuItem>
                ))}
              </TextField>

              <TextField
                fullWidth
                size="small"
                label="Unit"
                value={def.unit || ''}
                onChange={(event) => updateDef(index, { unit: event.target.value })}
              />

              <TextField
                fullWidth
                size="small"
                label="Default"
                value={def.default ?? ''}
                onChange={(event) =>
                  updateDef(index, { default: castDefault(event.target.value, def.dataType) })
                }
              />
            </Box>

            {def.dataType === 'enum' && (
              <TextField
                fullWidth
                required
                size="small"
                label="Options (comma-separated)"
                helperText="e.g. parked, running, maintenance"
                value={(def.options || []).join(', ')}
                onChange={(event) =>
                  updateDef(index, {
                    options: event.target.value
                      .split(',')
                      .map((option) => option.trim())
                      .filter(Boolean),
                  })
                }
              />
            )}
          </Box>
        );
      })}
      <Box>
        <Button size="small" startIcon={<AddIcon fontSize="small" />} onClick={addDef}>
          Add parameter
        </Button>
      </Box>
    </Stack>
  );
};

export default TypeParameterSchemaEditor;
