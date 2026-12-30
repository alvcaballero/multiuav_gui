import { Box, SvgIcon, Tooltip } from '@mui/material';
import RouteIcon from '@mui/icons-material/Route';

import MultirotorIcon from '../../resources/images/icon/drone1.svg?react';
import FixedWingIcon from '../../resources/images/icon/plane.svg?react';
import { VTOL_STATE, vtolLabel } from '../../common/util/vehicleState';

// A transition is drawn as the shape it is going to, in the warning colour.
const VTOL_ICONS = {
  [VTOL_STATE.MC]: { Icon: MultirotorIcon, color: 'action' },
  [VTOL_STATE.FW]: { Icon: FixedWingIcon, color: 'action' },
  [VTOL_STATE.TRANSITION_TO_MC]: { Icon: MultirotorIcon, color: 'warning' },
  [VTOL_STATE.TRANSITION_TO_FW]: { Icon: FixedWingIcon, color: 'warning' },
};

const Mark = ({ title, children }) => (
  <Tooltip title={title}>
    <Box component="span" role="img" aria-label={title} sx={{ display: 'flex', flexShrink: 0 }}>
      {children}
    </Box>
  </Tooltip>
);

// Icons next to the vehicle's name: it is executing a GCS mission (whatever its flight mode, which the
// views write as text) and, on a VTOL, its multicopter / fixed wing state. From `reconcileDeviceState`.
const FlightStateMarks = ({ executingGcsMission, vtolMark }) => {
  const vtol = VTOL_ICONS[vtolMark];
  return (
    <>
      {executingGcsMission && (
        <Mark title="Executing a GCS mission">
          <RouteIcon color="action" sx={{ fontSize: 16 }} />
        </Mark>
      )}
      {vtol && (
        <Mark title={`VTOL: ${vtolLabel(vtolMark)}`}>
          <SvgIcon component={vtol.Icon} inheritViewBox color={vtol.color} sx={{ fontSize: 16 }} />
        </Mark>
      )}
    </>
  );
};

export default FlightStateMarks;
