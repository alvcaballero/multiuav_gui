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
import { missionStyle } from '../../common/util/styles/missionStatus';
import PageLayout from '../../common/components/PageLayout';
import TableShimmer from '../../common/components/TableShimmer';
import ReportsMenu from './components/ReportsMenu';

const COLUMNS_ARRAY = ['id', 'initTime', 'endTime', 'uav', 'status'];

const MissionReportPage = () => {
  const navigate = useNavigate();

  const [missions, setMissions] = useState(null);
  const devices = useSelector((state) => state.devices.items);

  // Missions are historical: they can reference devices that no longer exist in the store.
  const deviceName = (id) => devices[id]?.name ?? `#${id}`;

  const formatValue = (item, key) => {
    const value = item[key];
    switch (key) {
      case 'deviceId':
        return deviceName(value);
      case 'uav':
        return (value ?? []).map(deviceName).join(', ');
      case 'initTime':
        return formatTime(value, 'minutes');
      case 'endTime':
        return formatTime(value, 'minutes');

      case 'status': {
        const style = missionStyle(value);
        return <Chip label={style.label.toUpperCase()} sx={style.sx} />;
      }
      default:
        return value;
    }
  };

  useAsyncTask(async () => {
    const response = await fetch('/api/missions?all=true');
    if (response.ok) {
      const myMissions = await response.json();
      myMissions.sort((a, b) => new Date(b.initTime) - new Date(a.initTime));
      setMissions(myMissions);
    } else {
      throw Error(await response.text());
    }
  }, []);

  return (
    <PageLayout menu={<ReportsMenu />} breadcrumbs={['Reports', 'Missions']}>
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
            {missions ? (
              missions.map((item) => (
                <TableRow key={item.id} hover>
                  {COLUMNS_ARRAY.map((key) => (
                    <TableCell key={key}>{formatValue(item, key)}</TableCell>
                  ))}
                  <TableCell>
                    <Tooltip title="Details">
                      <IconButton
                        size="small"
                        onClick={() => navigate(`/reports/mission/${item.id}`)}
                      >
                        <OpenInNewIcon fontSize="small" />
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
  );
};

export default MissionReportPage;
