import { useMemo, useState } from 'react';
import { Menu, MenuItem, ListItemText, Switch } from '@mui/material';
import LayersIcon from '@mui/icons-material/Layers';
import Scene3DControl from './registry/Scene3DControl';
import ControlButton from './ControlButton';
import { useScene3DLayerContext } from '../layers/Scene3DLayerProvider';

const Scene3DLayerSwitcher = () => {
  const { layers, hidden, setHidden } = useScene3DLayerContext();
  const [anchorEl, setAnchorEl] = useState(null);
  const titles = useMemo(() => [...new Set(Object.values(layers))], [layers]);

  return (
    <Scene3DControl corner="top-right">
      <ControlButton title="3D scene layers" onClick={(e) => setAnchorEl(e.currentTarget)}>
        <LayersIcon fontSize="small" />
      </ControlButton>
      <Menu
        anchorEl={anchorEl}
        open={Boolean(anchorEl)}
        onClose={() => setAnchorEl(null)}
        anchorOrigin={{ vertical: 'bottom', horizontal: 'right' }}
        transformOrigin={{ vertical: 'top', horizontal: 'right' }}
      >
        {titles.map((title) => (
          <MenuItem
            key={title}
            onClick={() =>
              setHidden((previous) =>
                previous.includes(title)
                  ? previous.filter((value) => value !== title)
                  : [...previous, title],
              )
            }
          >
            <ListItemText>{title}</ListItemText>
            <Switch edge="end" size="small" checked={!hidden.includes(title)} onChange={() => {}} />
          </MenuItem>
        ))}
      </Menu>
    </Scene3DControl>
  );
};

export default Scene3DLayerSwitcher;
