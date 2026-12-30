import { useEffect, useRef } from 'react';
import { useThree, useFrame, invalidate as r3fInvalidate } from '@react-three/fiber';
import { OrbitControls } from '@react-three/drei';
import { useDispatch, useSelector } from 'react-redux';
import * as THREE from 'three';
import { LatLon2XYZ, XYZ2LatLon } from './conversion';
import { deviceObjectName } from '../scene/R3FDevices';
import { GHOST_OBJECT_NAME } from '../scene/ghostSimState';
import { sessionActions } from '../../store';
import SpeedStreaks from './SpeedStreaks';
import { activeGeoPlayRef } from './geoPlayRef';
import { getTerrainHeightAtLatLng, isTerrainActive } from './terrainHeight';

const BASE_MOVE_SPEED = 2; // 2x faster than the previous 1 u/frame
const BOOST_MULTIPLIER = 2.5; // Shift boost
const BASE_FOV = 35;
const BOOST_FOV = 48;
const DOWN = new THREE.Vector3(0, -1, 0);
const WATER_CHECK_DIST_SQ = 4; // re-check water/land every 2 m of horizontal movement

// `followName`: the scene object the camera follows, null for none (a replay decides for itself). Not given, it
// follows the live fleet: the selected device while `devices.follow` is on.
export default function CameraControls({
  controlsRef: externalRef,
  underwaterView = false,
  followName,
}) {
  const followsFleet = followName === undefined;
  const { camera, scene } = useThree();
  const internalRef = useRef();
  const controlsRef = externalRef ?? internalRef;
  const lastAzimuthRef = useRef(null);
  const motionRef = useRef({ speed: 0, boost: false, localDir: new THREE.Vector3(0, 0, -1) });

  useEffect(() => {
    const handleOrientNorth = () => {
      if (!controlsRef.current) return;
      const controls = controlsRef.current;
      const target = controls.target.clone();
      const offset = camera.position.clone().sub(target);
      const horizontalDist = Math.sqrt(offset.x * offset.x + offset.z * offset.z);
      // Place camera south of target (positive Z) so it looks toward North (-Z)
      camera.position.set(target.x, camera.position.y, target.z + horizontalDist);
      controls.update();
    };

    const handleTopView = () => {
      if (!controlsRef.current) return;
      const controls = controlsRef.current;
      const target = controls.target.clone();
      const dist = camera.position.clone().sub(target).length();
      // Place camera directly above target looking straight down
      camera.position.set(target.x, target.y + dist, target.z);
      controls.update();
    };

    const handleZoomIn = () => {
      if (!controlsRef.current) return;
      const controls = controlsRef.current;
      const offset = camera.position.clone().sub(controls.target);
      camera.position.copy(controls.target).addScaledVector(offset, 0.7);
      controls.update();
    };

    const handleZoomOut = () => {
      if (!controlsRef.current) return;
      const controls = controlsRef.current;
      const offset = camera.position.clone().sub(controls.target);
      camera.position.copy(controls.target).addScaledVector(offset, 1.4);
      controls.update();
    };

    window.addEventListener('camera-orient-north', handleOrientNorth);
    window.addEventListener('camera-top-view', handleTopView);
    window.addEventListener('camera-zoom-in', handleZoomIn);
    window.addEventListener('camera-zoom-out', handleZoomOut);
    return () => {
      window.removeEventListener('camera-orient-north', handleOrientNorth);
      window.removeEventListener('camera-top-view', handleTopView);
      window.removeEventListener('camera-zoom-in', handleZoomIn);
      window.removeEventListener('camera-zoom-out', handleZoomOut);
    };
  }, [camera, controlsRef]);

  const dispatch = useDispatch();
  const fleetFollow = useSelector((state) => state.devices.follow);
  const mapFollow = followsFleet ? fleetFollow : followName !== null;
  const selectedDeviceId = useSelector((state) => state.devices.selectedId);
  const followPosition = useSelector((state) =>
    followsFleet ? state.session.positions[selectedDeviceId] : undefined,
  );
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const sceneRange = useSelector((state) => state.session.scene3d.range);
  const prevOriginRef = useRef(origin3d);
  const pendingRecenterRef = useRef(false);
  const skipNextOriginShiftRef = useRef(false);
  const focusAnimRef = useRef(null);

  // Fallback follow target from raw telemetry, for when the device is not drawn (devices layer hidden).
  // While it is drawn, the camera follows its interpolated group instead: two different smoothings of
  // the same telemetry made the drone wobble against the camera.
  const followTargetRef = useRef(null);
  const followObjectRef = useRef(null);
  // Once the camera has reached the drone it stays ON it: easing after a moving target kept the drone
  // off-centre by speed × lag and turned every change of speed into a wobble.
  const followLockedRef = useRef(false);
  const followGhostRef = useRef(false);
  const _followPosRef = useRef(null);
  if (_followPosRef.current === null) _followPosRef.current = new THREE.Vector3();

  useEffect(() => {
    const handleFollowGhost = (event) => {
      followGhostRef.current = Boolean(event.detail?.enabled);
      followLockedRef.current = false;
      if (followGhostRef.current) focusAnimRef.current = null;
      r3fInvalidate();
    };
    window.addEventListener('camera-follow-ghost', handleFollowGhost);
    return () => window.removeEventListener('camera-follow-ghost', handleFollowGhost);
  }, []);

  // Cancel any one-shot device focus animation if the user interacts with OrbitControls.
  useEffect(() => {
    const controls = controlsRef.current;
    if (!controls) return undefined;
    const cancelFocus = () => {
      focusAnimRef.current = null;
    };
    controls.addEventListener('start', cancelFocus);
    return () => controls.removeEventListener('start', cancelFocus);
  }, [controlsRef]);

  // Focus and frame the newly selected device at (0, alt, 0) after SelectDevice3D recenters origin3d.
  useEffect(() => {
    const handleFocusDevice = (event) => {
      const controls = controlsRef.current;
      if (!controls) return;
      const alt = Number.isFinite(event.detail?.alt) ? event.detail.alt : 0;
      const targetY = !underwaterView && alt < 0 ? 0 : alt;

      // Preserve current horizontal viewing azimuth so switching robots doesn't spin the world.
      const offset = camera.position.clone().sub(controls.target);
      const horizLen = Math.hypot(offset.x, offset.z);
      const dirX = horizLen > 1e-3 ? offset.x / horizLen : 0.707;
      const dirZ = horizLen > 1e-3 ? offset.z / horizLen : 0.707;
      const dist = event.detail?.dist ?? THREE.MathUtils.clamp(offset.length(), 25, 80);
      const camY = Math.max(underwaterView ? -140 : 2, targetY + dist * 0.45);

      skipNextOriginShiftRef.current = true;
      followLockedRef.current = false;
      focusAnimRef.current = {
        target: new THREE.Vector3(0, targetY, 0),
        cameraPos: new THREE.Vector3(dirX * dist, camY, dirZ * dist),
      };
      r3fInvalidate();
    };

    window.addEventListener('camera-focus-device', handleFocusDevice);
    return () => window.removeEventListener('camera-focus-device', handleFocusDevice);
  }, [camera, controlsRef, underwaterView]);

  // Smoothly frame an arbitrary 3D scene point (e.g. a selected waypoint's Ghost Drone),
  // positioning the camera slightly behind-and-above the aircraft heading when yawDeg is given
  // so both the Ghost Drone and what its gimbal camera points at are visible together.
  useEffect(() => {
    const handleFocusPoint = (event) => {
      const controls = controlsRef.current;
      if (!controls || !event.detail) return;
      const { x = 0, y = 0, z = 0, yawDeg = null } = event.detail;
      const targetY = !underwaterView && y < 0 ? 0 : y;

      let dirX;
      let dirZ;
      if (yawDeg != null && Number.isFinite(Number(yawDeg))) {
        // 25° off the drone's tail for an over-the-shoulder view of airframe + camera frustum
        const az = ((Number(yawDeg) + 205) * Math.PI) / 180;
        dirX = Math.sin(az);
        dirZ = -Math.cos(az);
      } else {
        const offset = camera.position.clone().sub(controls.target);
        const horizLen = Math.hypot(offset.x, offset.z);
        dirX = horizLen > 1e-3 ? offset.x / horizLen : 0.707;
        dirZ = horizLen > 1e-3 ? offset.z / horizLen : 0.707;
      }

      const dist = 22;
      const camY = Math.max(underwaterView ? -140 : 3, targetY + 7.5);
      focusAnimRef.current = {
        target: new THREE.Vector3(x, targetY, z),
        cameraPos: new THREE.Vector3(x + dirX * dist, camY, z + dirZ * dist),
      };
      r3fInvalidate();
    };

    window.addEventListener('camera-focus-point', handleFocusPoint);
    return () => window.removeEventListener('camera-focus-point', handleFocusPoint);
  }, [camera, controlsRef, underwaterView]);

  // Seamless floating-origin shift: when origin3d recenters onto a point the camera was already
  // looking near (e.g. while following a drone), shift camera & target by the exact same delta
  // so there is zero visual jump. If origin jumped to a distant place (Pegman / another city)
  // or a device focus jump is active, leave the camera to frame the new (0, 0, 0).
  useEffect(() => {
    pendingRecenterRef.current = false;
    const prev = prevOriginRef.current;
    prevOriginRef.current = origin3d;
    if (skipNextOriginShiftRef.current) {
      skipNextOriginShiftRef.current = false;
      return;
    }
    if (!prev || !origin3d || (prev.lat === origin3d.lat && prev.lng === origin3d.lng)) return;

    const controls = controlsRef.current;
    if (!controls) return;

    const delta = LatLon2XYZ(prev, origin3d);
    const dx = delta[0];
    const dz = -delta[1];
    const distToNewOrigin = Math.hypot(controls.target.x - dx, controls.target.z - dz);
    if (distToNewOrigin <= Math.max(sceneRange, 1000)) {
      controls.target.x -= dx;
      controls.target.z -= dz;
      camera.position.x -= dx;
      camera.position.z -= dz;
      if (followTargetRef.current) {
        followTargetRef.current.x -= dx;
        followTargetRef.current.z -= dz;
      }
      controls.update();
      r3fInvalidate();
    }
  }, [origin3d, sceneRange, camera, controlsRef]);

  useEffect(() => {
    if (!mapFollow || !followPosition?.latitude) return;
    const alt = followPosition.attributes?.home
      ? followPosition.altitude - followPosition.attributes.home[2]
      : (followPosition.altitude ?? 0);
    const xyz = LatLon2XYZ(origin3d, {
      lng: followPosition.longitude ?? origin3d.lng,
      lat: followPosition.latitude ?? origin3d.lat,
      alt,
    });
    followTargetRef.current = new THREE.Vector3(xyz[0], alt, -xyz[1]);
  }, [
    mapFollow,
    followPosition?.latitude,
    followPosition?.longitude,
    followPosition?.altitude,
    followPosition?.attributes?.home,
    origin3d,
  ]);
  // When turning Underwater view off while submerged, bring camera & target back above water.
  useEffect(() => {
    if (underwaterView) return;
    const controls = controlsRef.current;
    if (!controls) return;
    let changed = false;
    if (camera.position.y < 1) {
      camera.position.y = 10;
      changed = true;
    }
    if (controls.target.y < 0) {
      controls.target.y = 0;
      changed = true;
    }
    if (changed) {
      controls.update();
      r3fInvalidate();
    }
  }, [underwaterView, camera, controlsRef]);
  const keysRef = useRef({
    w: false,
    a: false,
    s: false,
    d: false,
    q: false, // Move up
    e: false, // Move down
    ArrowUp: false,
    ArrowDown: false,
    ArrowLeft: false,
    ArrowRight: false,
    Shift: false,
  });

  useEffect(() => {
    const handleKeyDown = (event) => {
      // Already handled elsewhere (e.g. the device page's manual control uses the same keys).
      if (event.defaultPrevented) return;
      if (event.key === 'Shift') {
        keysRef.current.Shift = true;
        return;
      }
      // For WASD keys, convert to lowercase
      const key = event.key.length === 1 ? event.key.toLowerCase() : event.key;
      if (keysRef.current.hasOwnProperty(key)) {
        keysRef.current[key] = true;
        keysRef.current.Shift = event.shiftKey;
        r3fInvalidate();
      }
    };

    const handleKeyUp = (event) => {
      keysRef.current.Shift = event.shiftKey;
      if (event.key === 'Shift') return;
      // For WASD keys, convert to lowercase
      const key = event.key.length === 1 ? event.key.toLowerCase() : event.key;
      if (keysRef.current.hasOwnProperty(key)) {
        keysRef.current[key] = false;
      }
    };

    const handleBlur = () => {
      Object.keys(keysRef.current).forEach((k) => {
        keysRef.current[k] = false;
      });
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup', handleKeyUp);
    window.addEventListener('blur', handleBlur);

    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup', handleKeyUp);
      window.removeEventListener('blur', handleBlur);
    };
  }, []);

  // Reusable vectors & raycaster to avoid per-frame allocation.
  const _dirRef = useRef(null);
  if (_dirRef.current === null) _dirRef.current = new THREE.Vector3();
  const _offsetRef = useRef(null);
  if (_offsetRef.current === null) _offsetRef.current = new THREE.Vector3();
  const waterProbeRef = useRef(null);
  if (waterProbeRef.current === null) {
    waterProbeRef.current = {
      raycaster: new THREE.Raycaster(),
      origin: new THREE.Vector3(),
      lastX: NaN,
      lastZ: NaN,
      overWater: false,
    };
  }

  const isOverWater = (x, z) => {
    if (!underwaterView) return false;
    const geo = activeGeoPlayRef.current;
    // Outside vector maps (offline/raster), allow diving freely when Underwater view is on.
    if (!geo) return true;
    const probe = waterProbeRef.current;
    const dx = x - probe.lastX;
    const dz = z - probe.lastZ;
    if (!Number.isNaN(probe.lastX) && dx * dx + dz * dz < WATER_CHECK_DIST_SQ) {
      return probe.overWater;
    }
    probe.origin.set(x, 50, z);
    probe.raycaster.set(probe.origin, DOWN);
    const hit = geo.pickFeature(probe.raycaster);
    probe.lastX = x;
    probe.lastZ = z;
    probe.overWater = hit?.layer === 'water' || hit?.layer === 'waterway';
    return probe.overWater;
  };

  useFrame((_, delta) => {
    if (!controlsRef.current) return;

    const controls = controlsRef.current;
    let didMove = false;

    // One-shot smooth framing onto a newly selected device (target + camera altitude & distance).
    if (focusAnimRef.current) {
      const { target: goalTarget, cameraPos: goalCam } = focusAnimRef.current;
      const alpha = 1 - Math.exp(-8 * Math.min(delta, 0.1));
      controls.target.lerp(goalTarget, alpha);
      camera.position.lerp(goalCam, alpha);
      controls.update();
      didMove = true;
      if (
        controls.target.distanceToSquared(goalTarget) < 0.05 &&
        camera.position.distanceToSquared(goalCam) < 0.05
      ) {
        controls.target.copy(goalTarget);
        camera.position.copy(goalCam);
        controls.update();
        focusAnimRef.current = null;
      }
    }

    let followTarget = null;
    if (followGhostRef.current && !focusAnimRef.current) {
      let ghostObj = followObjectRef.current;
      if (!ghostObj || ghostObj.name !== GHOST_OBJECT_NAME || !ghostObj.parent) {
        ghostObj = scene.getObjectByName(GHOST_OBJECT_NAME) ?? null;
        followObjectRef.current = ghostObj;
        followLockedRef.current = false;
      }
      if (ghostObj && ghostObj.visible) {
        followTarget = ghostObj.getWorldPosition(_followPosRef.current);
      }
    } else if (mapFollow && !focusAnimRef.current) {
      const name = followsFleet ? deviceObjectName(selectedDeviceId) : followName;
      let obj = followObjectRef.current;
      // Look it up again when the selection changed or the object left the scene (remount).
      if (!obj || obj.name !== name || !obj.parent) {
        obj = scene.getObjectByName(name) ?? null;
        followObjectRef.current = obj;
        followLockedRef.current = false;
      }
      followTarget = obj ? obj.getWorldPosition(_followPosRef.current) : followTargetRef.current;
    } else {
      followLockedRef.current = false;
    }

    if (followTarget) {
      _offsetRef.current.copy(camera.position).sub(controls.target);
      // Raw telemetry (no drawn drone) jumps at 2 Hz: that one is always eased, never locked.
      if (followObjectRef.current && controls.target.distanceToSquared(followTarget) < 0.25) {
        followLockedRef.current = true;
      }
      if (followLockedRef.current && followObjectRef.current) {
        controls.target.copy(followTarget);
      } else {
        controls.target.lerp(followTarget, 1 - Math.exp(-8 * delta));
      }
      camera.position.copy(controls.target).add(_offsetRef.current);
      controls.update();
      didMove = true;
    }

    const terrainActive = Boolean(origin3d) && isTerrainActive();
    let camGroundY = 0;
    let targetGroundY = 0;
    if (terrainActive) {
      const camLL = XYZ2LatLon(origin3d, camera.position.x, camera.position.z);
      camGroundY = getTerrainHeightAtLatLng(camLL.lat, camLL.lng);
      const targetLL = XYZ2LatLon(origin3d, controls.target.x, controls.target.z);
      targetGroundY = getTerrainHeightAtLatLng(targetLL.lat, targetLL.lng);
    }

    const canDive =
      !terrainActive && underwaterView && isOverWater(camera.position.x, camera.position.z);
    const effectiveMinHeight = canDive ? -150 : terrainActive ? camGroundY + 2 : 1;
    controls.maxPolarAngle = canDive ? Math.PI - 0.1 : Math.PI / 2 - 0.05;

    // Prevent swimming underneath solid land or clipping through terrain slopes.
    if (!canDive && camera.position.y < effectiveMinHeight) {
      camera.position.y = effectiveMinHeight;
      if (controls.target.y < targetGroundY) controls.target.y = targetGroundY;
      controls.update();
      didMove = true;
    }

    const boost = keysRef.current.Shift;
    const step = BASE_MOVE_SPEED * (boost ? BOOST_MULTIPLIER : 1);

    _dirRef.current.set(0, 0, 0);
    if (keysRef.current.w || keysRef.current.ArrowUp) _dirRef.current.z -= 1;
    if (keysRef.current.s || keysRef.current.ArrowDown) _dirRef.current.z += 1;
    if (keysRef.current.a || keysRef.current.ArrowLeft) _dirRef.current.x -= 1;
    if (keysRef.current.d || keysRef.current.ArrowRight) _dirRef.current.x += 1;
    if (keysRef.current.q) _dirRef.current.y += 1;
    if (keysRef.current.e) _dirRef.current.y -= 1;

    const isKeyMoving = _dirRef.current.lengthSq() > 0;
    if (isKeyMoving) {
      focusAnimRef.current = null;
      _dirRef.current.normalize();
      motionRef.current.localDir.copy(_dirRef.current);
      motionRef.current.speed = step;
      motionRef.current.boost = boost;

      _dirRef.current.multiplyScalar(step).applyQuaternion(camera.quaternion);
      const newY = camera.position.y + _dirRef.current.y;

      if (newY >= effectiveMinHeight) {
        camera.position.add(_dirRef.current);
        controls.target.add(_dirRef.current);
      } else {
        _dirRef.current.y = 0;
        camera.position.add(_dirRef.current);
        controls.target.add(_dirRef.current);
        camera.position.y = effectiveMinHeight;
        controls.target.y = Math.max(controls.target.y, effectiveMinHeight);
      }
      controls.update();
      didMove = true;
    } else {
      motionRef.current.speed = 0;
      motionRef.current.boost = false;
    }

    // Dynamic FOV kick reserved for Shift turbo boost.
    const targetFov = isKeyMoving && boost ? BOOST_FOV : BASE_FOV;
    if (Math.abs(camera.fov - targetFov) > 0.05) {
      camera.fov = THREE.MathUtils.damp(camera.fov, targetFov, 6, Math.min(delta, 0.1));
      camera.updateProjectionMatrix();
      didMove = true;
    }

    _offsetRef.current.copy(camera.position).sub(controls.target);
    const horizontalDist = Math.sqrt(
      _offsetRef.current.x * _offsetRef.current.x + _offsetRef.current.z * _offsetRef.current.z,
    );
    const bearing = Math.atan2(_offsetRef.current.x, -_offsetRef.current.z) * (180 / Math.PI);
    const pitch = Math.atan2(_offsetRef.current.y, horizontalDist) * (180 / Math.PI);

    const prev = lastAzimuthRef.current;
    if (!prev || Math.abs(bearing - prev.bearing) > 0.3 || Math.abs(pitch - prev.pitch) > 0.3) {
      lastAzimuthRef.current = { bearing, pitch, roll: 0 };
      window.dispatchEvent(
        new CustomEvent('camera-azimuth', { detail: { bearing, pitch, roll: 0 } }),
      );
      didMove = true;
    }

    // Floating origin on manual camera pan: when the user pans past half the ground range,
    // recenter origin3d so nearby markers, devices and raster tiles spawn automatically.
    if (
      !mapFollow &&
      !pendingRecenterRef.current &&
      origin3d &&
      Math.hypot(controls.target.x, controls.target.z) > sceneRange / 2
    ) {
      pendingRecenterRef.current = true;
      dispatch(
        sessionActions.updateScene3dOrigin(
          XYZ2LatLon(origin3d, controls.target.x, controls.target.z),
        ),
      );
    }

    if (didMove) r3fInvalidate();
  });

  return (
    <>
      <OrbitControls
        ref={controlsRef}
        camera={camera}
        enableDamping
        dampingFactor={0.08}
        screenSpacePanning={false}
        rotateSpeed={0.85}
        zoomSpeed={1}
        panSpeed={1}
        minDistance={2}
        maxDistance={1500}
        minPolarAngle={0}
        maxPolarAngle={underwaterView ? Math.PI - 0.1 : Math.PI / 2 - 0.05}
      />
      <SpeedStreaks motionRef={motionRef} />
    </>
  );
}
