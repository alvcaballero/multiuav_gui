import { useEffect, useRef } from 'react';
import { useSelector, useDispatch } from 'react-redux';
import { sessionActions } from '../../store';

// Equirectangular distance in meters; plenty for "is it inside the 3D ground".
const metersBetween = (a, b) =>
  Math.hypot(
    (b.lat - a.lat) * 111320,
    (b.lng - a.lng) * 111320 * Math.cos((a.lat * Math.PI) / 180),
  );

const SelectDevice3D = () => {
  const selectedDeviceId = useSelector((state) => state.devices.selectedId);
  const mapFollow = useSelector((state) => state.devices.follow);
  const sceneOrigin = useSelector((state) => state.session.scene3d.origin);
  const sceneRange = useSelector((state) => state.session.scene3d.range);
  const position = useSelector((state) => state.session.positions[selectedDeviceId]);

  // Arranca en el id ya seleccionado al montar, para no disparar un recentrado
  // (y pisar el origen recién fijado por el Pegman/misión) en el primer render.
  const previousDeviceIdRef = useRef(selectedDeviceId);
  const dispatch = useDispatch();

  const latitude = position?.latitude;
  const longitude = position?.longitude;

  // Recenter and focus camera when switching to another selected device.
  useEffect(() => {
    if (selectedDeviceId !== previousDeviceIdRef.current && latitude != null && longitude != null) {
      const alt = position?.attributes?.home
        ? position.altitude - position.attributes.home[2]
        : (position?.altitude ?? 0);
      window.dispatchEvent(
        new CustomEvent('camera-focus-device', {
          detail: { deviceId: selectedDeviceId, lat: latitude, lng: longitude, alt },
        }),
      );
      dispatch(
        sessionActions.updateScene3dOrigin({
          lng: longitude,
          lat: latitude,
          alt: 400,
        }),
      );
    }
    previousDeviceIdRef.current = selectedDeviceId;
  }, [selectedDeviceId, latitude, longitude, position, dispatch]);

  // Floating origin: while following a device, recenter the 3D origin whenever it moves
  // past half the ground range so Float32 precision and raster/offline bounds stay centered.
  useEffect(() => {
    if (!mapFollow || latitude == null || longitude == null || !sceneOrigin) return;
    if (metersBetween(sceneOrigin, { lat: latitude, lng: longitude }) <= sceneRange / 2) return;
    dispatch(
      sessionActions.updateScene3dOrigin({
        lng: longitude,
        lat: latitude,
        alt: 400,
      }),
    );
  }, [mapFollow, latitude, longitude, sceneOrigin, sceneRange, dispatch]);

  return null;
};

export default SelectDevice3D;
