import { TextField, MenuItem, Grid } from '@mui/material';

export const DEFAULT_CIRCLE_GEOMETRY = {
  geometry_type: 'circle',
  dimensions: { radius: 1, height: 1 },
};

export const DEFAULT_RECTANGLE_GEOMETRY = {
  geometry_type: 'rectangle',
  dimensions: { width: 1, length: 1, height: 1 },
};

const toNumber = (raw) => {
  const num = Number(raw);
  return Number.isFinite(num) ? num : 0;
};

export const describeGeometry = (geometry) => {
  if (!geometry) return null;
  const { geometry_type: geometryType, dimensions } = geometry;
  if (geometryType === 'circle')
    return `circular, radio ${dimensions.radius}m, altura ${dimensions.height}m`;
  if (geometryType === 'rectangle') {
    return `rectangular, ${dimensions.width}×${dimensions.length}m, altura ${dimensions.height}m`;
  }
  return null;
};

/**
 * Controlled editor for an ElementType's default geometry
 * ({ geometry_type: 'circle'|'rectangle', dimensions: {...} }). Dimensions are
 * catalog-only — this never edits a per-item value. Orientation lives on the
 * item itself (`azimFront`, see OrientationFields.jsx), not here.
 */
const GeometryFields = ({ value, onChange }) => {
  const geometry = value || DEFAULT_CIRCLE_GEOMETRY;

  // Switching shape swaps the footprint keys (radius ↔ width/length) but keeps
  // height — wiping it would silently reset an already-configured height.
  const handleTypeChange = (geometryType) => {
    const base = geometryType === 'circle' ? DEFAULT_CIRCLE_GEOMETRY : DEFAULT_RECTANGLE_GEOMETRY;
    onChange({
      ...base,
      dimensions: {
        ...base.dimensions,
        height: geometry.dimensions?.height ?? base.dimensions.height,
      },
    });
  };

  const handleDimensionChange = (key, raw) => {
    onChange({ ...geometry, dimensions: { ...geometry.dimensions, [key]: toNumber(raw) } });
  };

  return (
    <Grid container spacing={2}>
      <Grid size={{ xs: 12, sm: 4 }}>
        <TextField
          select
          fullWidth
          size="small"
          label="Shape"
          value={geometry.geometry_type}
          onChange={(event) => handleTypeChange(event.target.value)}
        >
          <MenuItem value="circle">Circular</MenuItem>
          <MenuItem value="rectangle">Rectangular</MenuItem>
        </TextField>
      </Grid>

      {geometry.geometry_type === 'circle' ? (
        <Grid size={{ xs: 12, sm: 4 }}>
          <TextField
            fullWidth
            size="small"
            type="number"
            label="Radius (m)"
            value={geometry.dimensions.radius ?? ''}
            onChange={(event) => handleDimensionChange('radius', event.target.value)}
          />
        </Grid>
      ) : (
        <>
          <Grid size={{ xs: 12, sm: 4 }}>
            <TextField
              fullWidth
              size="small"
              type="number"
              label="Width (m)"
              value={geometry.dimensions.width ?? ''}
              onChange={(event) => handleDimensionChange('width', event.target.value)}
            />
          </Grid>
          <Grid size={{ xs: 12, sm: 4 }}>
            <TextField
              fullWidth
              size="small"
              type="number"
              label="Length (m)"
              value={geometry.dimensions.length ?? ''}
              onChange={(event) => handleDimensionChange('length', event.target.value)}
            />
          </Grid>
        </>
      )}

      <Grid size={{ xs: 12, sm: 4 }}>
        <TextField
          fullWidth
          size="small"
          type="number"
          label="Height (m)"
          value={geometry.dimensions.height ?? ''}
          onChange={(event) => handleDimensionChange('height', event.target.value)}
        />
      </Grid>
    </Grid>
  );
};

export default GeometryFields;
