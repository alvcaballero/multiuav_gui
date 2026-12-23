import { batch } from 'react-redux';

const DEVICES_UPDATE = 'devices/update';
const POSITIONS_UPDATE = 'session/updatePositions';

// Normal telemetry arrives at ~2 Hz from the server; only engage throttling above this rate.
const RATE_THRESHOLD = 8;
const FLUSH_INTERVAL_MS = 500;

export default () => (next) => {
  const pendingDevices = new Map();
  const pendingPositions = new Map();
  let throttle = false;
  let counter = 0;

  const flush = () => {
    if (pendingDevices.size === 0 && pendingPositions.size === 0) return;
    const devices = pendingDevices.size > 0 ? Array.from(pendingDevices.values()) : null;
    const positions = pendingPositions.size > 0 ? Array.from(pendingPositions.values()) : null;
    pendingDevices.clear();
    pendingPositions.clear();

    batch(() => {
      if (devices) next({ type: DEVICES_UPDATE, payload: devices });
      if (positions) next({ type: POSITIONS_UPDATE, payload: positions });
    });
  };

  setInterval(() => {
    if (typeof document !== 'undefined' && document.hidden) {
      // Keep coalescing into the maps while the tab is hidden; visibilitychange will flush.
      return;
    }
    if (throttle) {
      const bufferedCount = counter;
      counter = 0;
      flush();
      if (bufferedCount < RATE_THRESHOLD) {
        throttle = false;
      }
    } else {
      if (counter > RATE_THRESHOLD) {
        throttle = true;
      }
      counter = 0;
    }
  }, FLUSH_INTERVAL_MS);

  if (typeof document !== 'undefined') {
    document.addEventListener('visibilitychange', () => {
      if (!document.hidden) {
        counter = 0;
        flush();
      }
    });
  }

  return (action) => {
    const isDevices = action.type === DEVICES_UPDATE;
    const isPositions = action.type === POSITIONS_UPDATE;
    if (!isDevices && !isPositions) return next(action);
    if (!Array.isArray(action.payload)) return next(action);

    const hidden = typeof document !== 'undefined' && document.hidden;
    counter += 1;

    if (throttle || hidden) {
      if (isDevices) {
        for (const item of action.payload) {
          if (item?.id != null) pendingDevices.set(item.id, item);
        }
      } else {
        for (const item of action.payload) {
          if (item?.deviceId != null) pendingPositions.set(item.deviceId, item);
        }
      }
      return null;
    }

    return next(action);
  };
};
