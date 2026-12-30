import { Suspense, useEffect, useMemo, useRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import { Billboard, Line, Text, useGLTF } from '@react-three/drei';
import { useDispatch, useSelector, useStore } from 'react-redux';
import * as THREE from 'three';

import { sessionActions } from '../../store';
import { positionAt, trackSegments, TRACK_STATE } from '../../common/util/playback';
import { getModelPath } from '../models/ModelLoader.jsx';
import { LatLon2XYZ } from '../core/conversion';
import { deviceSceneAltitude, useTerrainHeight } from '../core/terrainHeight';
import { MARINE_VEHICLE_TYPES } from './R3FDevices';

// Like the live drones (R3FDevices): after OrbitControls (-1) and before the camera's follow (0).
const FRAME_PRIORITY = -0.5;
const LABEL_LIFT = 2.5; // meters over the drone
const LABEL_DIST_FACTOR = 0.016; // about the same size on screen at any distance
const MIN_VIEW_M = 40;
const MAX_VIEW_M = 900;

export const replayObjectName = (deviceId) => `replay-device-${deviceId}`;

const toScene = (origin3d, position, getTerrainHeight) => {
  const { latitude: lat, longitude: lng } = position;
  const alt = deviceSceneAltitude(position, lat, lng, getTerrainHeight);
  const [east, north] = LatLon2XYZ(origin3d, { lat, lng, alt });
  return [east, alt, -north];
};

/**
 * One drone of a playback. It is placed from the clock on every frame, where it was at that instant: the live
 * `Device` glides from sample to sample as they arrive, so a jump of the slider would make it fly across the scene.
 * In a recording gap its model gives way to a translucent ball at the last known position.
 */
const ReplayDrone = ({ track, clock, model3d, vehicleType, origin3d, getTerrainHeight }) => {
  const groupRef = useRef();
  const modelRef = useRef();
  const lastKnownRef = useRef();
  const labelRef = useRef();
  const { scene } = useGLTF(getModelPath(model3d));

  const { model, footOffset } = useMemo(() => {
    const clone = scene.clone();
    clone.traverse((child) => {
      if (child.isMesh) child.castShadow = true;
    });
    clone.updateMatrixWorld(true);
    const bottom = new THREE.Box3().setFromObject(clone).min.y;
    return { model: clone, footOffset: Number.isFinite(bottom) && bottom < 0 ? -bottom : 0 };
  }, [scene]);

  useFrame(({ camera }) => {
    const group = groupRef.current;
    if (!group) return;
    const { state, position } = positionAt(track.samples, clock.getState().time);
    group.visible = position !== null;
    if (!position) return;
    const [x, y, z] = toScene(origin3d, position, getTerrainHeight);
    // The model's origin is its centre: on the ground it stands on its legs. A vessel keeps its draft.
    const ground = getTerrainHeight(position.latitude, position.longitude);
    const lands =
      !MARINE_VEHICLE_TYPES.has(vehicleType) && y >= ground - 0.3 && y < ground + footOffset;
    group.position.set(x, lands ? ground + footOffset : y, z);
    const known = state === TRACK_STATE.RECORDED;
    modelRef.current.visible = known;
    modelRef.current.rotation.y = -(position.course * Math.PI) / 180;
    lastKnownRef.current.visible = !known;
    labelRef.current.scale.setScalar(
      Math.max(camera.position.distanceTo(group.position) * LABEL_DIST_FACTOR, 0.4),
    );
  }, FRAME_PRIORITY);

  return (
    <group ref={groupRef} name={replayObjectName(track.deviceId)} visible={false}>
      <group ref={modelRef}>
        <primitive object={model} />
      </group>
      <mesh ref={lastKnownRef} visible={false}>
        <sphereGeometry args={[1, 16, 12]} />
        <meshBasicMaterial color={track.color} transparent opacity={0.35} depthWrite={false} />
      </mesh>
      <Billboard ref={labelRef} position={[0, LABEL_LIFT, 0]}>
        <Text
          font="/Inter-Bold.woff"
          fontSize={1}
          anchorX="center"
          anchorY="bottom"
          color={track.color}
          outlineWidth={0.08}
          outlineColor="#ffffff"
          material-toneMapped={false}
        >
          {track.name}
        </Text>
      </Billboard>
    </group>
  );
};

/** Looks at the whole flight when it opens, and puts the scene's origin back where it was when it closes. */
const useReplayOrigin = (paths) => {
  const dispatch = useDispatch();
  const store = useStore();

  // The origin is one for the whole app and survives a reload (the editor, the world export): only borrowed here.
  useEffect(() => {
    const { origin } = store.getState().session.scene3d;
    const restore = () => dispatch(sessionActions.updateScene3dOrigin(origin));
    // Closing or reloading the tab unmounts nothing, and the borrowed one is already in localStorage.
    window.addEventListener('pagehide', restore);
    return () => {
      window.removeEventListener('pagehide', restore);
      restore();
    };
  }, [dispatch, store]);

  useEffect(() => {
    const samples = paths.flatMap((path) => path.samples);
    if (samples.length === 0) return;
    let [south, north, west, east] = [Infinity, -Infinity, Infinity, -Infinity];
    samples.forEach(({ latitude, longitude }) => {
      south = Math.min(south, latitude);
      north = Math.max(north, latitude);
      west = Math.min(west, longitude);
      east = Math.max(east, longitude);
    });
    const origin = {
      lat: (south + north) / 2,
      lng: (west + east) / 2,
      alt: store.getState().session.scene3d.origin.alt,
    };
    const [width, height] = LatLon2XYZ(
      { lat: south, lng: west, alt: 0 },
      { lat: north, lng: east, alt: 0 },
    );
    const span = THREE.MathUtils.clamp(Math.hypot(width, height), MIN_VIEW_M, MAX_VIEW_M / 1.7);
    // Before the origin moves, like SelectDevice3D: the camera then frames the new (0, alt, 0). `alt` is where the
    // flight starts, not the ground: without a home the scene draws the height over the sea.
    const [first] = samples;
    const alt = deviceSceneAltitude(first, first.latitude, first.longitude);
    window.dispatchEvent(
      new CustomEvent('camera-focus-device', { detail: { alt, dist: span * 1.7 } }),
    );
    dispatch(sessionActions.updateScene3dOrigin(origin));
  }, [paths, dispatch, store]);
};

/**
 * A recorded flight in the 3D scene: the drones at the clock's instant and the lines they flew.
 *
 * @param {object} props
 * @param {Array<{ deviceId: number, name: string, color: string, samples: object[] }>} props.tracks - one per drone
 * @param {Array<{ color: string, samples: object[] }>} props.paths - the lines (a report has one per task)
 * @param {object} props.clock - createPlaybackClock()
 * @param {number|null} props.followId - the drone the camera follows (CameraControls does it, by object name)
 */
const R3FReplay = ({ tracks, paths, clock, followId }) => {
  const dispatch = useDispatch();
  const { invalidate } = useThree();
  const devices = useSelector((state) => state.devices.items);
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const range = useSelector((state) => state.session.scene3d.range);
  const getTerrainHeight = useTerrainHeight();
  useReplayOrigin(paths);

  // The canvas only draws on demand: every tick of the clock asks for a frame.
  useEffect(() => clock.onFrame(() => invalidate()), [clock, invalidate]);

  // Following a drone past half the ground, the origin goes with it (the live view does the same).
  const followed = tracks.find((track) => track.deviceId === followId);
  useEffect(() => {
    if (!followed) return undefined;
    const recenter = ({ time }) => {
      const { position } = positionAt(followed.samples, time);
      if (!position) return;
      const at = { lat: position.latitude, lng: position.longitude, alt: 0 };
      const [east, north] = LatLon2XYZ(origin3d, at);
      if (Math.hypot(east, north) <= range / 2) return;
      dispatch(sessionActions.updateScene3dOrigin({ ...at, alt: origin3d.alt }));
    };
    recenter(clock.getState());
    return clock.onFrame(recenter);
  }, [followed, clock, origin3d, range, dispatch]);

  const lines = useMemo(
    () =>
      paths.flatMap((path, pathIndex) =>
        trackSegments(path.samples)
          .filter((segment) => segment.length > 1)
          .map((segment, index) => ({
            key: `${pathIndex}-${index}`,
            color: path.color,
            points: segment.map((sample) => toScene(origin3d, sample, getTerrainHeight)),
          })),
      ),
    [paths, origin3d, getTerrainHeight],
  );

  useEffect(() => {
    invalidate();
  }, [lines, tracks, devices, invalidate]);

  return (
    <>
      {lines.map((line) => (
        <Line key={line.key} points={line.points} color={line.color} lineWidth={2} />
      ))}
      {tracks.map((track) => (
        // Its own boundary: a model still loading does not hide the lines nor the other drones.
        <Suspense key={track.deviceId} fallback={null}>
          <ReplayDrone
            track={track}
            clock={clock}
            model3d={devices[track.deviceId]?.platform?.model3d}
            vehicleType={devices[track.deviceId]?.platform?.vehicleType}
            origin3d={origin3d}
            getTerrainHeight={getTerrainHeight}
          />
        </Suspense>
      ))}
    </>
  );
};

export default R3FReplay;
