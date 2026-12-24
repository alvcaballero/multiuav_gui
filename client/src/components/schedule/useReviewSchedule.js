import { useDispatch } from 'react-redux';
import { useLocation, useNavigate } from 'react-router-dom';

import { schedulesActions } from '../../store';

const MAP_PATHS = ['/', '/3Dview'];

// Goes to the map, where the plan can be seen, and opens the confirmation of the schedule (`ScheduleHost`, which
// shows its plan first).
export function useReviewSchedule() {
  const dispatch = useDispatch();
  const navigate = useNavigate();
  const { pathname } = useLocation();

  return (id) => {
    if (!MAP_PATHS.includes(pathname)) navigate('/');
    dispatch(schedulesActions.openConfirm(id));
  };
}
