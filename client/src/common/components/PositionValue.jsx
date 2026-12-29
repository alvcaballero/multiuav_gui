import { useSelector } from 'react-redux';
import { Link } from '@mui/material';
//import { Link as RouterLink } from 'react-router-dom';
import {
  formatAlarm,
  formatAltitude,
  formatBoolean,
  formatCoordinate,
  formatCourse,
  formatDistance,
  formatNumber,
  formatNumericHours,
  formatPercentage,
  formatSpeed,
  formatTime,
} from '../util/formatter';

const PositionValue = ({ position, property, attribute }) => {
  const device = useSelector((state) => state.devices.items[position.deviceId]);

  const key = property || attribute;
  const value = property ? position[property] : position.attributes?.[attribute];

  const distanceUnit = 'm';
  const altitudeUnit = 'm';
  const speedUnit = 'm/s';
  const coordinateFormat = 'ddm';
  const hours12 = false;

  const formatValue = () => {
    switch (key) {
      case 'fixTime':
      case 'deviceTime':
      case 'serverTime':
        return formatTime(value, 'seconds', hours12);
      case 'latitude':
        return value == null ? '—' : formatCoordinate('latitude', value, coordinateFormat);
      case 'longitude':
        return value == null ? '—' : formatCoordinate('longitude', value, coordinateFormat);
      case 'speed':
        return value == null ? '—' : formatSpeed(value, speedUnit);
      case 'course':
        return value == null ? '—' : formatCourse(value);
      case 'altitude':
        return value == null ? '—' : formatAltitude(value, altitudeUnit);
      case 'batteryLevel':
        return formatPercentage(value);
      case 'alarm':
        return formatAlarm(value);
      case 'gimbal':
        if (value == null) {
          return '—';
        }
        return Array.isArray(value)
          ? value.map((v) => (v == null ? '—' : v)).join(', ')
          : String(value);
      case 'localposition':
        return Array.isArray(value) ? `[${value.join(', ')}] m` : String(value ?? '—');
      case 'obstacle_info':
        if (value == null) {
          return '—';
        }
        return Array.isArray(value)
          ? value.map((v) => (v == null ? '—' : v)).join(', ')
          : String(value);
      case 'odometer':
      case 'distance':
      case 'totalDistance':
        return value == null ? '—' : formatDistance(value, distanceUnit);
      case 'hours':
        return value == null ? '—' : formatNumericHours(value);
      default:
        if (typeof value === 'number') {
          return formatNumber(value);
        }
        if (typeof value === 'boolean') {
          return formatBoolean(value);
        }
        // An object or a list of them (missionEvents, position_gnss) is not a valid React child.
        if (value !== null && typeof value === 'object') {
          return JSON.stringify(value);
        }
        return value ?? '';
    }
  };

  switch (key) {
    case 'image':
    case 'video':
    case 'audio':
      return value ? (
        <Link href={`/api/media/${device?.uniqueId}/${value}`} target="_blank">
          {value}
        </Link>
      ) : (
        ''
      );
    case 'totalDistance':
    case 'hours':
    case 'address':
    case 'network':
      return '';
    default:
      return formatValue();
  }
};

export default PositionValue;
