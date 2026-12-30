import { useState } from 'react';
import { useSelector } from 'react-redux';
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

import OpenInNewIcon from '@mui/icons-material/OpenInNew';
import { useNavigate } from 'react-router-dom';
import { formatTime } from '../../common/util/formatter';
import { taskStyle } from '../../common/util/styles/missionStatus';
import PageLayout from '../../common/components/PageLayout';
import TableShimmer from '../../common/components/TableShimmer';
import ReportsMenu from './components/ReportsMenu';

const COLUMNS_ARRAY = [
  'id',
  'missionId',
  'taskKey',
  'action',
  'initTime',
  'endTime',
  'deviceId',
  'status',
];

const MissionReportTaskPage = () => {
  const navigate = useNavigate();

  const [tasks, setTasks] = useState(null);
  const devices = useSelector((state) => state.devices.items);

  const formatValue = (item, key) => {
    const value = item[key];
    switch (key) {
      case 'deviceId':
        return devices[value]?.name ?? '—';
      case 'initTime':
        return formatTime(value, 'minutes');
      case 'endTime':
        return formatTime(value, 'minutes');

      case 'status': {
        const style = taskStyle(value);
        return <Chip label={style.label.toUpperCase()} sx={style.sx} />;
      }
      default:
        return value;
    }
  };

  useAsyncTask(async () => {
    const response = await fetch('/api/missions/tasks');
    if (response.ok) {
      const myTasks = await response.json();
      setTasks(myTasks);
    } else {
      throw Error(await response.text());
    }
  }, []);

  return (
    <PageLayout menu={<ReportsMenu />} breadcrumbs={['Reports', 'Tasks']}>
      <TableContainer>
        <Table>
          <TableHead>
            <TableRow>
              {COLUMNS_ARRAY.map((key) => (
                <TableCell key={key}>{key.toUpperCase()}</TableCell>
              ))}
              <TableCell>Details</TableCell>
            </TableRow>
          </TableHead>
          <TableBody>
            {tasks ? (
              tasks.map((item) => (
                <TableRow key={item.id} hover>
                  {COLUMNS_ARRAY.map((key) => (
                    <TableCell key={key}>{formatValue(item, key)}</TableCell>
                  ))}
                  <TableCell>
                    <Tooltip title="Mission details">
                      <span>
                        <IconButton
                          size="small"
                          disabled={item.missionId == null}
                          onClick={() => navigate(`/reports/mission/${item.missionId}`)}
                        >
                          <OpenInNewIcon fontSize="small" />
                        </IconButton>
                      </span>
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
  );
};

export default MissionReportTaskPage;
