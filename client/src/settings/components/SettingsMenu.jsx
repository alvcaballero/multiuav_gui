import { List } from '@mui/material';
import BuildIcon from '@mui/icons-material/Build';
import SmartphoneIcon from '@mui/icons-material/Smartphone';
import CategoryIcon from '@mui/icons-material/Category';
import PrecisionManufacturingIcon from '@mui/icons-material/PrecisionManufacturing';
import FenceIcon from '@mui/icons-material/Fence';
import { useLocation } from 'react-router-dom';
import MenuItem from '../../common/components/MenuItem';

const SettingsMenu = () => {
  const location = useLocation();

  return (
    <List>
      <MenuItem
        title={'devices'}
        link="/settings/devices"
        icon={<SmartphoneIcon />}
        selected={location.pathname === '/settings/devices'}
      />
      <MenuItem
        title={'category'}
        link="/settings/category"
        icon={<BuildIcon />}
        selected={location.pathname === '/settings/category'}
      />
      <MenuItem
        title={'element types'}
        link="/settings/elementTypes"
        icon={<CategoryIcon />}
        selected={location.pathname.startsWith('/settings/elementTypes')}
      />
      <MenuItem
        title={'device models'}
        link="/settings/deviceModels"
        icon={<PrecisionManufacturingIcon />}
        selected={location.pathname.startsWith('/settings/deviceModels')}
      />
      <MenuItem
        title={'geofences'}
        link="/settings/geofences"
        icon={<FenceIcon />}
        selected={location.pathname.startsWith('/settings/geofences')}
      />
    </List>
  );
};

export default SettingsMenu;
