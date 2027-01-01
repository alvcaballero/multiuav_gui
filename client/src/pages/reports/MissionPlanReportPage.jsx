import { useState } from 'react';
import { useDispatch } from 'react-redux';
import { useAsyncTask } from '../../reactHelper';

import {
  IconButton,
  Table,
  TableContainer,
  TableHead,
  TableRow,
  TableCell,
  TableBody,
  Chip,
  Tooltip,
} from '@mui/material';

import MapIcon from '@mui/icons-material/Map';
import ScheduleIcon from '@mui/icons-material/Schedule';
import { useNavigate } from 'react-router-dom';
import { formatTime } from '../../common/util/formatter';
import WarningsDialog from '../../components/mission/WarningsDialog';
import { useShowSchedulePlan } from '../../components/schedule/useShowSchedulePlan';
import { schedulesActions } from '../../store';
import PageLayout from '../../common/components/PageLayout';
import TableShimmer from '../../common/components/TableShimmer';
import ReportsMenu from './components/ReportsMenu';

const COLUMNS_ARRAY = ['id', 'name', 'source', 'createdAt', 'tasks', 'warnings'];

const MissionPlanReportPage = () => {
  const navigate = useNavigate();
  const dispatch = useDispatch();

  const [plans, setPlans] = useState(null);
  const [warnings, setWarnings] = useState([]); // of the plan whose warnings are open

  const formatValue = (item, key) => {
    switch (key) {
      case 'name':
        return item.name ?? '-';
      case 'source':
        return (
          <Chip
            label={item.source.toUpperCase()}
            color={item.source === 'automatic' ? 'info' : 'default'}
            size="small"
          />
        );
      case 'createdAt':
        return formatTime(item.createdAt, 'minutes');
      case 'tasks': {
        // Plans store either a task graph (tasks[]) or legacy routes (route[]).
        const { tasks, route } = item.missionData ?? {};
        return (tasks ?? route ?? []).length;
      }
      case 'warnings':
        // what its planner warned about (string[]), null when it said nothing
        return item.warnings?.length ? (
          <Chip
            label={item.warnings.length}
            color="warning"
            size="small"
            onClick={() => setWarnings(item.warnings.map((message) => ({ message })))}
          />
        ) : (
          '-'
        );
      default:
        return item[key];
    }
  };

  const { showPlan, discardDialog } = useShowSchedulePlan();

  const handleLoad = async (planId) => {
    if (await showPlan(planId)) navigate('/');
  };

  // Nobody schedules a plan they do not see: it goes on the map first, and the dialog opens over it.
  const handleSchedule = async (planId) => {
    if (!(await showPlan(planId))) return;
    navigate('/');
    dispatch(schedulesActions.openPlanDialog());
  };

  useAsyncTask(async () => {
    const response = await fetch('/api/missions/plans');
    if (response.ok) {
      const myPlans = await response.json();
      myPlans.sort((a, b) => new Date(b.createdAt) - new Date(a.createdAt));
      setPlans(myPlans);
    } else {
      throw Error(await response.text());
    }
  }, []);

  return (
    <>
      <PageLayout menu={<ReportsMenu />} breadcrumbs={['Reports', 'Plans']}>
        <TableContainer>
          <Table>
            <TableHead>
              <TableRow>
                {COLUMNS_ARRAY.map((key) => (
                  <TableCell key={key}>{key.toUpperCase()}</TableCell>
                ))}
                <TableCell>Load</TableCell>
              </TableRow>
            </TableHead>
            <TableBody>
              {plans ? (
                plans.map((item) => (
                  <TableRow key={item.id} hover>
                    {COLUMNS_ARRAY.map((key) => (
                      <TableCell key={key}>{formatValue(item, key)}</TableCell>
                    ))}
                    <TableCell>
                      <Tooltip title="Load plan in map">
                        <IconButton size="small" onClick={() => handleLoad(item.id)}>
                          <MapIcon fontSize="small" />
                        </IconButton>
                      </Tooltip>
                      <Tooltip title="Schedule takeoff">
                        <IconButton size="small" onClick={() => handleSchedule(item.id)}>
                          <ScheduleIcon fontSize="small" />
                        </IconButton>
                      </Tooltip>
                    </TableCell>
                  </TableRow>
                ))
              ) : (
                <TableShimmer columns={COLUMNS_ARRAY.length + 1} endAction />
              )}
            </TableBody>
          </Table>
        </TableContainer>
      </PageLayout>
      <WarningsDialog
        title="The planner warned about this plan"
        warnings={warnings}
        onClose={() => setWarnings([])}
      />
      {discardDialog}
    </>
  );
};

export default MissionPlanReportPage;
