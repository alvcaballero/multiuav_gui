import { shallowEqual, useSelector } from 'react-redux';

/**
 * The names of some devices, in order; `#id` for one that is no longer registered (a recording outlives it). The same
 * array while no name changes: `devices.items` is rebuilt with every status update, and what a playback derives from
 * the names would be remade with it, moving the camera back.
 */
export const useDeviceNames = (deviceIds) =>
  useSelector(
    (state) => deviceIds.map((id) => state.devices.items[id]?.name ?? `#${id}`),
    shallowEqual,
  );
