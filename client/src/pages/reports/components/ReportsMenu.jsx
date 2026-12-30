import { List } from '@mui/material';
import FlightTakeoffIcon from '@mui/icons-material/FlightTakeoff';
import FormatListBulletedIcon from '@mui/icons-material/FormatListBulleted';
import RouteIcon from '@mui/icons-material/Route';
import NotificationsActiveIcon from '@mui/icons-material/NotificationsActive';
import HistoryIcon from '@mui/icons-material/History';
import { useLocation } from 'react-router-dom';
import MenuItem from '../../../common/components/MenuItem';
import { REPLAY_PATH } from '../../../common/util/playback';

const ReportsMenu = () => {
  const location = useLocation();

  return (
    <List>
      <MenuItem
        title="Missions"
        link="/reports/mission"
        icon={<FlightTakeoffIcon />}
        selected={location.pathname === '/reports/mission'}
      />
      <MenuItem
        title="Tasks"
        link="/reports/task"
        icon={<FormatListBulletedIcon />}
        selected={location.pathname === '/reports/task'}
      />
      <MenuItem
        title="Plans"
        link="/reports/plans"
        icon={<RouteIcon />}
        selected={location.pathname === '/reports/plans'}
      />
      <MenuItem
        title="Replay"
        link={REPLAY_PATH}
        icon={<HistoryIcon />}
        selected={location.pathname === REPLAY_PATH}
      />
      <MenuItem
        title="Events"
        link="/reports/events"
        icon={<NotificationsActiveIcon />}
        selected={
          location.pathname === '/reports/events' || location.pathname.startsWith('/event/')
        }
      />
    </List>
  );
};

export default ReportsMenu;
