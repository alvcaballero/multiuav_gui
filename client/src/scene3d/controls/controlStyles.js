// Shared look for 3D-view control buttons: a copy of MapLibre's native controls (.maplibregl-ctrl-group), so the
// 3D view's buttons look like the 2D map's. Literal colours on purpose: they mirror MapLibre's CSS, not the theme.
export const controlSurfaceStyle = {
  backgroundColor: '#fff',
  boxShadow: '0 0 0 2px rgba(0,0,0,0.1)',
  borderRadius: 4,
};

// One 29 px button of a group, as `.maplibregl-ctrl-group button`.
export const controlButtonStyle = {
  backgroundColor: 'transparent',
  border: 0,
  boxSizing: 'border-box',
  cursor: 'pointer',
  display: 'flex',
  alignItems: 'center',
  justifyContent: 'center',
  height: '29px',
  outline: 'none',
  padding: 0,
  width: '29px',
  color: '#333',
};

// Between two buttons of the same group.
export const controlDividerStyle = { borderTop: '1px solid #ddd' };
