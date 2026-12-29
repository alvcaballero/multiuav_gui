import { Suspense, useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { useFrame, useThree, invalidate as r3fInvalidate } from '@react-three/fiber';
import { Billboard, Line, Text, useGLTF } from '@react-three/drei';
import { useDispatch, useSelector } from 'react-redux';
import * as THREE from 'three';
import ChevronLeftIcon from '@mui/icons-material/ChevronLeft';
import ChevronRightIcon from '@mui/icons-material/ChevronRight';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import PauseIcon from '@mui/icons-material/Pause';
import VideocamIcon from '@mui/icons-material/Videocam';
import GpsFixedIcon from '@mui/icons-material/GpsFixed';
import VisibilityIcon from '@mui/icons-material/Visibility';
import OpenInFullIcon from '@mui/icons-material/OpenInFull';
import CloseFullscreenIcon from '@mui/icons-material/CloseFullscreen';
import CenterFocusStrongIcon from '@mui/icons-material/CenterFocusStrong';
import CloseIcon from '@mui/icons-material/Close';

import { missionActions } from '../../store';
import { routeColor } from '../../common/util/styles/routeColors';
import {
  DEFAULT_CAMERA_ASPECT,
  buildRouteTimeline,
  computeAimAnglesFromPoints,
  sampleRouteTimeline,
} from '../../common/util/waypointPose';
import { getModelPath } from '../models/ModelLoader.jsx';
import { activeGeoPlayRef } from '../core/geoPlayRef';
import { activeTerrainGroupRef } from '../core/terrainHeight';
import Scene3DControl from '../controls/registry/Scene3DControl';
import { controlButtonStyle, controlSurfaceStyle } from '../controls/controlStyles';
import {
  GHOST_OBJECT_NAME,
  MISSION_OVERLAY_NAME,
  aimModeActiveRef,
  povViewportElRef,
} from './ghostSimState';

const GHOST_EVENT = 'scene3d-waypoint-ghost';
const GHOST_CMD_EVENT = 'scene3d-ghost-cmd';
const SPEED_OPTIONS = [1, 2, 4, 8];

const MAX_LOS_M = 150;
const MAX_FRUSTUM_LOCK_M = 55;
const DEFAULT_OPEN_FRUSTUM_M = 7.5;
const MIN_FRUSTUM_M = 0.8;
const PLAYBACK_RAYCAST_INTERVAL_MS = 65;

// Runs after R3FDevices (-0.5) and before CameraControls (0) so camera-follow tracks THIS frame.
const GHOST_MOTION_PRIORITY = -0.25;
// Runs after OrientationGizmo (1) so the Gimbal POV scissor renders on top of the main viewport.
const GHOST_POV_PRIORITY = 2;

const YAW_ARROW_LEN = 2.2;
const COMPASS_RING_GEO = new THREE.RingGeometry(0.96, 1.04, 36);
COMPASS_RING_GEO.rotateX(-Math.PI / 2);
const HEADING_CONE_GEO = new THREE.ConeGeometry(0.12, 0.34, 12);
HEADING_CONE_GEO.rotateX(-Math.PI / 2);
const GIMBAL_MOUNT_GEO = new THREE.SphereGeometry(0.085, 12, 10);
const HIT_DOT_GEO = new THREE.SphereGeometry(1, 14, 12);
const HIT_RING_GEO = new THREE.RingGeometry(0.72, 1.0, 28);

const _raycaster = new THREE.Raycaster();
const _pointerNdc = new THREE.Vector2();
const _camWorldPos = new THREE.Vector3();
const _camWorldQuat = new THREE.Quaternion();
const _camWorldDir = new THREE.Vector3();
const _normalMatrix = new THREE.Matrix3();
const _worldNormal = new THREE.Vector3();
const _upZ = new THREE.Vector3(0, 0, 1);
const _hitQuat = new THREE.Quaternion();
const _hudWorldPos = new THREE.Vector3();
const _prevClearColor = new THREE.Color();
const POV_SKY_FALLBACK = new THREE.Color('#b9d6ec');

const formatDuration = (sec) => {
  const s = Math.max(0, Math.round(Number(sec) || 0));
  const m = Math.floor(s / 60);
  const rem = s % 60;
  return `${m}:${String(rem).padStart(2, '0')}`;
};

const findElementMeta = (obj) => {
  let cur = obj;
  while (cur) {
    if (cur.userData?.raycastKind) return cur.userData;
    cur = cur.parent;
  }
  return null;
};

/**
 * Raycasts 3D elements, ThreeGeoPlay vector buildings/ground, DEM terrain, and local ground plane.
 */
const raycastSceneTargets = (raycaster, scene, groundY = 0) => {
  let bestHit = null;
  const markersGroup = scene.getObjectByName('scene3d-markers');

  // 1. 3D elements & bases (wind turbines, towers, cranes, solar panels)
  if (markersGroup && markersGroup.children.length > 0) {
    const hits = raycaster.intersectObjects(markersGroup.children, true);
    const meshHit = hits.find((h) => h.object?.isMesh && !h.object.material?.wireframe);
    if (meshHit) {
      const meta = findElementMeta(meshHit.object);
      const label = meta
        ? `${meta.elementTypeName}${meta.elementTitle ? ` #${meta.elementTitle}` : ''}`
        : '3D Element';
      if (meshHit.face) {
        _normalMatrix.getNormalMatrix(meshHit.object.matrixWorld);
        _worldNormal.copy(meshHit.face.normal).applyMatrix3(_normalMatrix).normalize();
        if (_worldNormal.dot(raycaster.ray.direction) > 0) _worldNormal.negate();
      } else {
        _worldNormal.copy(raycaster.ray.direction).negate();
      }
      bestHit = {
        kind: 'element',
        label,
        distance: meshHit.distance,
        point: [meshHit.point.x, meshHit.point.y, meshHit.point.z],
        normal: [_worldNormal.x, _worldNormal.y, _worldNormal.z],
      };
    }
  }

  // 2. Vector 3D buildings & map features
  const geo = activeGeoPlayRef.current;
  if (geo) {
    const geoHit = geo.pickFeature(raycaster);
    const d = geoHit?.intersection?.distance;
    if (Number.isFinite(d) && d <= raycaster.far && (!bestHit || d < bestHit.distance)) {
      const pt = geoHit.intersection.point;
      const n = geoHit.intersection.face?.normal;
      bestHit = {
        kind: geoHit.layer === 'building' ? 'building' : 'ground',
        label: geoHit.layer === 'building' ? geoHit.properties?.name || '3D Building' : 'Ground',
        distance: d,
        point: [pt.x, pt.y, pt.z],
        normal: n ? [n.x, n.y, n.z] : [0, 1, 0],
      };
    }
  }

  // 3. DEM terrain mesh
  const terrainGroup = activeTerrainGroupRef.current;
  if (terrainGroup) {
    const tHits = raycaster.intersectObject(terrainGroup, true);
    if (tHits.length > 0 && (!bestHit || tHits[0].distance < bestHit.distance)) {
      const th = tHits[0];
      bestHit = {
        kind: 'terrain',
        label: 'Terrain',
        distance: th.distance,
        point: [th.point.x, th.point.y, th.point.z],
        normal: [0, 1, 0],
      };
    }
  }

  // 4. Analytical ground plane fallback (offline / raster base maps)
  const dir = raycaster.ray.direction;
  const orig = raycaster.ray.origin;
  if (dir.y < -1e-3 && orig.y > groundY) {
    const tGround = (orig.y - groundY) / -dir.y;
    if (
      tGround > raycaster.near &&
      tGround <= raycaster.far &&
      (!bestHit || tGround < bestHit.distance)
    ) {
      bestHit = {
        kind: 'ground',
        label: 'Ground',
        distance: tGround,
        point: [orig.x + dir.x * tGround, groundY + 0.04, orig.z + dir.z * tGround],
        normal: [0, 1, 0],
      };
    }
  }

  return bestHit;
};

// Loads the UAV's real GLB model and renders it as a translucent hologram.
const GhostAirframe = ({ model3d, accentColor, onCamPos }) => {
  const model = useGLTF(getModelPath(model3d));

  const { ghostScene, ghostMat, camPos } = useMemo(() => {
    const clone = model.scene.clone(true);
    clone.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(clone);

    let gimbalNode = null;
    clone.traverse((child) => {
      if (!gimbalNode && /gimbal|camera/i.test(child.name)) gimbalNode = child;
    });
    let computedCamPos = [0, 0.15, -0.15];
    if (gimbalNode) {
      const gBox = new THREE.Box3().setFromObject(gimbalNode);
      const gCenter = gBox.isEmpty()
        ? gimbalNode.getWorldPosition(new THREE.Vector3())
        : gBox.getCenter(new THREE.Vector3());
      computedCamPos = [gCenter.x, gCenter.y, gCenter.z];
    } else if (!box.isEmpty()) {
      const sizeY = box.max.y - box.min.y;
      computedCamPos = [0, box.min.y + sizeY * 0.55, box.min.z * 0.55];
    }

    const mat = new THREE.MeshStandardMaterial({
      color: '#4de8ff',
      emissive: new THREE.Color(accentColor),
      emissiveIntensity: 0.28,
      roughness: 0.25,
      metalness: 0.15,
      transparent: true,
      opacity: 0.5,
      depthWrite: true,
    });

    clone.traverse((child) => {
      if (child.isMesh) {
        child.castShadow = false;
        child.receiveShadow = false;
        child.material = mat;
        child.renderOrder = 4;
      }
    });

    return { ghostScene: clone, ghostMat: mat, camPos: computedCamPos };
  }, [model, accentColor]);

  useEffect(() => {
    onCamPos(camPos);
  }, [camPos, onCamPos]);

  useEffect(() => {
    return () => {
      ghostMat.dispose();
    };
  }, [ghostMat]);

  return <primitive object={ghostScene} />;
};

const FallbackGhostFrame = ({ accentColor }) => (
  <mesh renderOrder={4}>
    <boxGeometry args={[0.7, 0.22, 0.7]} />
    <meshBasicMaterial color={accentColor} transparent opacity={0.45} wireframe />
  </mesh>
);

const CameraFrustumVolume = ({ depth, vfovDeg, frustumColor, flash = false }) => {
  const { facesGeo, edgesPoints, topBarPoints, upChevronPoints } = useMemo(() => {
    const d = Math.max(MIN_FRUSTUM_M, depth);
    const halfH = d * Math.tan((vfovDeg * 0.5 * Math.PI) / 180);
    const halfW = halfH * DEFAULT_CAMERA_ASPECT;

    const apex = [0, 0, 0];
    const tl = [-halfW, halfH, -d];
    const tr = [halfW, halfH, -d];
    const br = [halfW, -halfH, -d];
    const bl = [-halfW, -halfH, -d];

    const verts = new Float32Array([
      ...apex,
      ...tl,
      ...tr,
      ...apex,
      ...tr,
      ...br,
      ...apex,
      ...br,
      ...bl,
      ...apex,
      ...bl,
      ...tl,
    ]);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(verts, 3));
    geo.computeVertexNormals();

    const edges = [apex, tl, tr, apex, br, tr, br, bl, apex, bl, tl];
    const topBar = [tl, tr];
    const chevW = halfW * 0.14;
    const chevH = halfH * 0.16;
    const upChevron = [
      [-chevW, halfH + chevH * 0.25, -d],
      [0, halfH + chevH, -d],
      [chevW, halfH + chevH * 0.25, -d],
    ];

    return {
      facesGeo: geo,
      edgesPoints: edges,
      topBarPoints: topBar,
      upChevronPoints: upChevron,
    };
  }, [depth, vfovDeg]);

  useEffect(() => {
    return () => {
      facesGeo.dispose();
    };
  }, [facesGeo]);

  return (
    <group renderOrder={5}>
      <mesh geometry={facesGeo}>
        <meshBasicMaterial
          color={flash ? '#ffffff' : frustumColor}
          transparent
          opacity={flash ? 0.28 : 0.09}
          side={THREE.DoubleSide}
          depthWrite={false}
          toneMapped={false}
        />
      </mesh>
      <Line
        points={edgesPoints}
        color={flash ? '#ffffff' : frustumColor}
        lineWidth={flash ? 2.4 : 1.5}
        transparent
        opacity={flash ? 0.95 : 0.65}
      />
      <Line points={topBarPoints} color="#ffffff" lineWidth={2.6} transparent opacity={0.9} />
      <Line points={upChevronPoints} color="#ffffff" lineWidth={2} transparent opacity={0.9} />
    </group>
  );
};

export const focusCameraOnScenePoint = (x, y, z, yawDeg = null) => {
  window.dispatchEvent(
    new CustomEvent('camera-focus-point', {
      detail: { x, y, z, yawDeg },
    }),
  );
};

/**
 * Inside-Canvas 3D Ghost Drone + Continuous Mission Playback + Gimbal POV Camera + 3D Aim-at-Point.
 */
const R3FWaypointGhost = ({ routes, routeWP, selectedRouteId, selectedWpId }) => {
  const dispatch = useDispatch();
  const { scene, camera, gl, invalidate } = useThree();
  const devices = useSelector((state) => state.devices.items);

  const ghostRootRef = useRef();
  const gimbalGroupRef = useRef();
  const hitReticleRef = useRef();
  const hudRef = useRef();
  const lastMarkerCountRef = useRef(-1);
  const raycastDirtyRef = useRef(true);
  const lastRaycastMsRef = useRef(0);

  // Playback state: playTime lives in a ref during 60 FPS playback and syncs to React sample state.
  const [isPlaying, setIsPlaying] = useState(false);
  const [speedMult, setSpeedMult] = useState(1);
  const [simTime, setSimTime] = useState(0);
  const playTimeRef = useRef(0);
  const isPlayingRef = useRef(false);
  isPlayingRef.current = isPlaying;

  // 3D Aim-at-Point state
  const [aimMode, setAimMode] = useState(false);
  const [aimHover, setAimHover] = useState(null);

  const [camPos, setCamPos] = useState([0, 0.15, -0.15]);
  const [hitInfo, setHitInfo] = useState(null);

  const povCam = useMemo(
    () => new THREE.PerspectiveCamera(57, DEFAULT_CAMERA_ASPECT, 0.25, 2000),
    [],
  );

  const handleCamPos = useCallback((nextPos) => {
    setCamPos((prev) =>
      prev[0] === nextPos[0] && prev[1] === nextPos[1] && prev[2] === nextPos[2] ? prev : nextPos,
    );
  }, []);

  const activeRoute = selectedRouteId >= 0 ? (routes[selectedRouteId] ?? null) : null;
  const routeWaypoints3D = useMemo(
    () => (selectedRouteId >= 0 ? routeWP.filter((w) => w.routeIndex === selectedRouteId) : []),
    [routeWP, selectedRouteId],
  );

  const timeline = useMemo(() => {
    if (!activeRoute || routeWaypoints3D.length === 0) return null;
    return buildRouteTimeline(activeRoute, routeWaypoints3D);
  }, [activeRoute, routeWaypoints3D]);

  // Snap simulation clock whenever the operator selects a discrete waypoint.
  useEffect(() => {
    if (!timeline || selectedWpId < 0 || selectedWpId >= timeline.wpCount) {
      setIsPlaying(false);
      setAimMode(false);
      return;
    }
    if (!isPlayingRef.current) {
      const t = timeline.wpTimes[selectedWpId]?.arriveTime ?? 0;
      playTimeRef.current = t;
      setSimTime(t);
      raycastDirtyRef.current = true;
      invalidate();
    }
  }, [timeline, selectedRouteId, selectedWpId, invalidate]);

  const currentSample = useMemo(
    () => (timeline && selectedWpId >= 0 ? sampleRouteTimeline(timeline, simTime) : null),
    [timeline, selectedWpId, simTime],
  );

  const matchedDevice = useMemo(() => {
    const uavName = activeRoute?.uav;
    if (!uavName) return null;
    return Object.values(devices || {}).find((d) => d?.name === uavName) ?? null;
  }, [devices, activeRoute?.uav]);

  const model3d = matchedDevice?.platform?.model3d;
  const hasGimbalCap = !matchedDevice || Boolean(matchedDevice.capabilities?.includes('gimbal'));

  // Handle commands dispatched from the bottom-left HTML Simulator & POV dock.
  useEffect(() => {
    const handleCmd = (event) => {
      const cmd = event.detail;
      if (!cmd) return;
      if (cmd.type === 'invalidate') {
        invalidate();
        return;
      }
      if (cmd.type === 'toggle-aim') {
        setIsPlaying(false);
        setAimMode((prev) => !prev);
        setAimHover(null);
        invalidate();
        return;
      }
      if (cmd.type === 'speed') {
        setSpeedMult(cmd.speed);
        return;
      }
      if (!timeline) return;

      if (cmd.type === 'play') {
        setAimMode(false);
        setAimHover(null);
        if (playTimeRef.current >= timeline.totalDuration - 0.05) {
          playTimeRef.current = 0;
          setSimTime(0);
        }
        setIsPlaying(true);
        invalidate();
      } else if (cmd.type === 'pause') {
        setIsPlaying(false);
        const snap = sampleRouteTimeline(timeline, playTimeRef.current);
        if (snap && selectedRouteId >= 0) {
          dispatch(
            missionActions.selectpoint({
              id: snap.nearestWpIndex,
              route_id: selectedRouteId,
            }),
          );
        }
        raycastDirtyRef.current = true;
        invalidate();
      } else if (cmd.type === 'scrub') {
        const nextT = Math.max(0, Math.min(Number(cmd.time) || 0, timeline.totalDuration));
        playTimeRef.current = nextT;
        setSimTime(nextT);
        if (cmd.commit && !isPlayingRef.current && selectedRouteId >= 0) {
          const snap = sampleRouteTimeline(timeline, nextT);
          if (snap && snap.nearestWpIndex !== selectedWpId) {
            dispatch(
              missionActions.selectpoint({
                id: snap.nearestWpIndex,
                route_id: selectedRouteId,
              }),
            );
          }
        }
        raycastDirtyRef.current = true;
        invalidate();
      }
    };

    window.addEventListener(GHOST_CMD_EVENT, handleCmd);
    return () => window.removeEventListener(GHOST_CMD_EVENT, handleCmd);
  }, [timeline, selectedRouteId, selectedWpId, dispatch, invalidate]);

  // 3D Aim-at-Point pointer & Escape interaction on the WebGL canvas.
  useEffect(() => {
    aimModeActiveRef.current = aimMode;
    const canvas = gl.domElement;
    if (!aimMode) {
      canvas.style.cursor = '';
      setAimHover(null);
      return undefined;
    }

    canvas.style.cursor = 'crosshair';
    let downPt = null;

    const pickAtClientXY = (clientX, clientY) => {
      const rect = canvas.getBoundingClientRect();
      _pointerNdc.set(
        ((clientX - rect.left) / rect.width) * 2 - 1,
        -((clientY - rect.top) / rect.height) * 2 + 1,
      );
      _raycaster.setFromCamera(_pointerNdc, camera);
      _raycaster.near = 0.2;
      _raycaster.far = 1600;
      return raycastSceneTargets(_raycaster, scene, currentSample?.groundY ?? 0);
    };

    const getGimbalOrigin = () => {
      if (gimbalGroupRef.current) {
        gimbalGroupRef.current.updateWorldMatrix(true, false);
        gimbalGroupRef.current.getWorldPosition(_camWorldPos);
        return [_camWorldPos.x, _camWorldPos.y, _camWorldPos.z];
      }
      return currentSample ? [currentSample.x, currentSample.y, currentSample.z] : [0, 0, 0];
    };

    const onPointerMove = (e) => {
      if (downPt) return;
      const hit = pickAtClientXY(e.clientX, e.clientY);
      if (!hit) {
        setAimHover(null);
        invalidate();
        return;
      }
      const angles = computeAimAnglesFromPoints(
        getGimbalOrigin(),
        hit.point,
        currentSample?.pose?.yaw ?? 0,
      );
      setAimHover(
        angles
          ? {
              point: hit.point,
              label: hit.label,
              ...angles,
            }
          : null,
      );
      invalidate();
    };

    const onPointerDown = (e) => {
      if (e.button === 0) downPt = { x: e.clientX, y: e.clientY };
    };

    const onPointerUp = (e) => {
      if (e.button !== 0 || !downPt) return;
      const moved = Math.hypot(e.clientX - downPt.x, e.clientY - downPt.y);
      downPt = null;
      if (moved > 4) return;

      const hit = pickAtClientXY(e.clientX, e.clientY);
      if (!hit || selectedRouteId < 0 || selectedWpId < 0) return;

      const angles = computeAimAnglesFromPoints(
        getGimbalOrigin(),
        hit.point,
        currentSample?.pose?.yaw ?? 0,
      );
      if (!angles) return;

      dispatch(
        missionActions.aimWaypointAt({
          routeIndex: selectedRouteId,
          wpIndex: selectedWpId,
          yawDeg: angles.yawDeg,
          gimbalPitchDeg: angles.gimbalPitchDeg,
          hasGimbal: hasGimbalCap,
        }),
      );
      if (!e.shiftKey) {
        setAimMode(false);
        setAimHover(null);
      }
      raycastDirtyRef.current = true;
      invalidate();
    };

    const onKeyDown = (e) => {
      if (e.key === 'Escape') {
        setAimMode(false);
        setAimHover(null);
        invalidate();
      }
    };

    canvas.addEventListener('pointermove', onPointerMove);
    canvas.addEventListener('pointerdown', onPointerDown, true);
    canvas.addEventListener('pointerup', onPointerUp, true);
    window.addEventListener('keydown', onKeyDown);
    return () => {
      aimModeActiveRef.current = false;
      canvas.style.cursor = '';
      canvas.removeEventListener('pointermove', onPointerMove);
      canvas.removeEventListener('pointerdown', onPointerDown, true);
      canvas.removeEventListener('pointerup', onPointerUp, true);
      window.removeEventListener('keydown', onKeyDown);
    };
  }, [
    aimMode,
    gl,
    camera,
    scene,
    currentSample,
    selectedRouteId,
    selectedWpId,
    hasGimbalCap,
    dispatch,
    invalidate,
  ]);

  // Mark raycast dirty whenever sample pose or camera mount changes.
  useEffect(() => {
    raycastDirtyRef.current = true;
    invalidate();
  }, [
    currentSample?.x,
    currentSample?.y,
    currentSample?.z,
    currentSample?.pose?.yaw,
    currentSample?.pose?.gimbalPitch,
    currentSample?.pose?.vfovDeg,
    camPos,
    invalidate,
  ]);

  // Reset follow-ghost camera lock when Ghost unmounts or selection clears.
  useEffect(() => {
    if (!currentSample) {
      setHitInfo(null);
      window.dispatchEvent(new CustomEvent('camera-follow-ghost', { detail: { enabled: false } }));
    }
  }, [currentSample]);

  useEffect(() => {
    return () => {
      aimModeActiveRef.current = false;
      window.dispatchEvent(new CustomEvent('camera-follow-ghost', { detail: { enabled: false } }));
      window.dispatchEvent(new CustomEvent(GHOST_EVENT, { detail: null }));
    };
  }, []);

  // Broadcast state to the bottom-left HTML Simulator & Gimbal POV dock.
  const routeOptionsSummary = useMemo(
    () =>
      routes
        .map((rt, idx) => ({
          routeIndex: idx,
          wpCount: rt?.wp?.length ?? 0,
          label: `${rt?.task_id || `Task ${idx}`}${rt?.uav ? ` · ${rt.uav}` : ''} (${rt?.wp?.length ?? 0} WPs)`,
        }))
        .filter((o) => o.wpCount > 0),
    [routes],
  );

  useEffect(() => {
    if (!currentSample || !activeRoute || !timeline) {
      window.dispatchEvent(
        new CustomEvent(GHOST_EVENT, {
          detail:
            routeOptionsSummary.length > 0
              ? { idle: true, routeOptions: routeOptionsSummary }
              : null,
        }),
      );
      return;
    }

    const pose = currentSample.pose;
    const dist = hitInfo?.distance ?? null;
    let frameW = null;
    let frameH = null;
    if (dist != null && Number.isFinite(dist)) {
      const halfH = dist * Math.tan((pose.vfovDeg * 0.5 * Math.PI) / 180);
      frameH = halfH * 2;
      frameW = frameH * DEFAULT_CAMERA_ASPECT;
    }

    const routeColorHex =
      routeWaypoints3D[0]?.color ?? routeColor(activeRoute.id ?? selectedRouteId);

    window.dispatchEvent(
      new CustomEvent(GHOST_EVENT, {
        detail: {
          idle: false,
          routeOptions: routeOptionsSummary,
          routeIndex: selectedRouteId,
          wpIndex: currentSample.nearestWpIndex,
          legFromIndex: currentSample.legFromIndex,
          legToIndex: currentSample.legToIndex,
          isDwelling: currentSample.isDwelling,
          shutterFlash: currentSample.shutterFlash,
          wpCount: timeline.wpCount,
          taskId: activeRoute.task_id,
          routeName: activeRoute.name,
          uav: activeRoute.uav,
          hasGimbalCap,
          color: routeColorHex,
          altitude: currentSample.rawAlt,
          clearance: currentSample.y - currentSample.groundY,
          scenePos: [currentSample.x, currentSample.y, currentSample.z],
          isPlaying,
          speedMult,
          simTime: currentSample.time,
          totalDuration: timeline.totalDuration,
          aimMode,
          aimHover,
          pose,
          hit: hitInfo
            ? {
                kind: hitInfo.kind,
                label: hitInfo.label,
                distance: hitInfo.distance,
                frameW,
                frameH,
              }
            : null,
        },
      }),
    );
  }, [
    currentSample,
    activeRoute,
    timeline,
    routeOptionsSummary,
    routeWaypoints3D,
    selectedRouteId,
    hasGimbalCap,
    isPlaying,
    speedMult,
    aimMode,
    aimHover,
    hitInfo,
  ]);

  // 1. Playback tick, adaptive HUD scaling, and optical LOS raycast (runs before CameraControls).
  useFrame(({ camera: mainCam }, delta) => {
    if (isPlaying && timeline) {
      const nextT = playTimeRef.current + Math.min(delta, 0.1) * speedMult;
      if (nextT >= timeline.totalDuration) {
        playTimeRef.current = timeline.totalDuration;
        setSimTime(timeline.totalDuration);
        setIsPlaying(false);
        dispatch(
          missionActions.selectpoint({
            id: timeline.wpCount - 1,
            route_id: selectedRouteId,
          }),
        );
      } else {
        playTimeRef.current = nextT;
        setSimTime(nextT);
      }
      raycastDirtyRef.current = true;
      invalidate();
    }

    if (!currentSample) return;

    if (hudRef.current) {
      hudRef.current.getWorldPosition(_hudWorldPos);
      const camDist = mainCam.position.distanceTo(_hudWorldPos);
      hudRef.current.scale.setScalar(THREE.MathUtils.clamp(camDist * 0.011, 0.14, 1.8));
    }
    if (hitReticleRef.current && hitInfo) {
      const hitDistToCam = mainCam.position.distanceTo(hitReticleRef.current.position);
      hitReticleRef.current.scale.setScalar(THREE.MathUtils.clamp(hitDistToCam * 0.012, 0.15, 1.6));
    }

    const markersGroup = scene.getObjectByName('scene3d-markers');
    const markerCount = markersGroup ? markersGroup.children.length : 0;
    if (markerCount !== lastMarkerCountRef.current) {
      lastMarkerCountRef.current = markerCount;
      raycastDirtyRef.current = true;
    }

    const nowMs = performance.now();
    if (
      !raycastDirtyRef.current ||
      !gimbalGroupRef.current ||
      (isPlaying && nowMs - lastRaycastMsRef.current < PLAYBACK_RAYCAST_INTERVAL_MS)
    ) {
      return;
    }
    raycastDirtyRef.current = false;
    lastRaycastMsRef.current = nowMs;

    gimbalGroupRef.current.updateWorldMatrix(true, false);
    gimbalGroupRef.current.getWorldPosition(_camWorldPos);
    gimbalGroupRef.current.getWorldQuaternion(_camWorldQuat);
    _camWorldDir.set(0, 0, -1).applyQuaternion(_camWorldQuat).normalize();

    _raycaster.set(_camWorldPos, _camWorldDir);
    _raycaster.near = 0.25;
    _raycaster.far = MAX_LOS_M;

    setHitInfo(raycastSceneTargets(_raycaster, scene, currentSample.groundY ?? 0));
  }, GHOST_MOTION_PRIORITY);

  // 2. Gimbal Camera POV Picture-in-Picture scissor pass (runs after OrientationGizmo).
  useFrame(({ gl: frameGl, size: frameSize }) => {
    const slotEl = povViewportElRef.current;
    if (!slotEl || !currentSample || !gimbalGroupRef.current) return;

    const canvasRect = frameGl.domElement.getBoundingClientRect();
    const boxRect = slotEl.getBoundingClientRect();
    const vw = Math.round(boxRect.width);
    const vh = Math.round(boxRect.height);
    if (vw < 8 || vh < 8 || canvasRect.width < 8 || canvasRect.height < 8) return;

    const vx = Math.round(boxRect.left - canvasRect.left);
    const vy = Math.round(canvasRect.bottom - boxRect.bottom);
    if (vx + vw <= 0 || vy + vh <= 0 || vx >= canvasRect.width || vy >= canvasRect.height) return;

    // Sync POV camera pose & FOV to the Ghost Drone's gimbal mount
    gimbalGroupRef.current.updateWorldMatrix(true, false);
    gimbalGroupRef.current.getWorldPosition(povCam.position);
    gimbalGroupRef.current.getWorldQuaternion(povCam.quaternion);
    const targetAspect = vw / vh;
    const targetFov = currentSample.pose.vfovDeg;
    if (Math.abs(povCam.aspect - targetAspect) > 1e-3 || Math.abs(povCam.fov - targetFov) > 1e-2) {
      povCam.aspect = targetAspect;
      povCam.fov = targetFov;
      povCam.updateProjectionMatrix();
    }

    // Hide mission overlays (route lines, waypoint badges, ghost airframe) for an authentic camera feed
    const missionOverlay = scene.getObjectByName(MISSION_OVERLAY_NAME);
    const prevOverlayVis = missionOverlay ? missionOverlay.visible : true;
    if (missionOverlay) missionOverlay.visible = false;

    frameGl.getClearColor(_prevClearColor);
    const prevClearAlpha = frameGl.getClearAlpha();

    frameGl.autoClear = false;
    frameGl.setScissorTest(true);
    frameGl.setScissor(vx, vy, vw, vh);
    frameGl.setViewport(vx, vy, vw, vh);
    frameGl.setClearColor(POV_SKY_FALLBACK, 1);
    frameGl.clear(true, true, true);
    frameGl.render(scene, povCam);

    // Restore renderer & overlay state
    if (missionOverlay) missionOverlay.visible = prevOverlayVis;
    frameGl.setClearColor(_prevClearColor, prevClearAlpha);
    frameGl.setScissorTest(false);
    frameGl.setViewport(0, 0, frameSize.width, frameSize.height);
    frameGl.autoClear = true;
  }, GHOST_POV_PRIORITY);

  if (!currentSample || !activeRoute) return null;

  const pose = currentSample.pose;
  const color = routeWaypoints3D[0]?.color ?? routeColor(activeRoute.id ?? selectedRouteId);
  const frustumColor =
    pose.hasPhoto || currentSample.shutterFlash
      ? '#ffd54f'
      : pose.isRecording
        ? '#ff5252'
        : '#00e676';

  const hitDist = hitInfo?.distance ?? null;
  const frustumDepth =
    hitDist != null && hitDist <= MAX_FRUSTUM_LOCK_M
      ? Math.max(MIN_FRUSTUM_M, hitDist)
      : DEFAULT_OPEN_FRUSTUM_M;
  const losLength = hitDist != null ? hitDist : 35;

  const wpLabel = currentSample.isDwelling
    ? `WP ${currentSample.nearestWpIndex}`
    : `WP ${currentSample.legFromIndex}->${currentSample.legToIndex}`;

  const actionBadges = [];
  if (pose.hasPhoto || currentSample.shutterFlash) actionBadges.push('PHOTO');
  if (pose.videoAction === 'start' || pose.isRecording) actionBadges.push('REC');
  if (pose.staySeconds != null && pose.staySeconds > 0) {
    actionBadges.push(`STAY ${pose.staySeconds}s`);
  }

  const headerLine = [
    `${activeRoute.task_id || `R${selectedRouteId}`} · ${wpLabel}`,
    pose.type ? pose.type.toUpperCase() : null,
    ...actionBadges,
  ]
    .filter(Boolean)
    .join(' · ');

  const poseLine = [
    `Yaw ${Math.round(pose.yaw)}°`,
    `Gimbal ${Math.round(pose.gimbalPitch)}°`,
    hitInfo ? `${hitInfo.label} ${hitInfo.distance.toFixed(1)}m` : 'No hit',
  ].join(' · ');

  let hitRotation = [0, 0, 0];
  if (hitInfo?.normal) {
    _worldNormal.set(hitInfo.normal[0], hitInfo.normal[1], hitInfo.normal[2]).normalize();
    _hitQuat.setFromUnitVectors(_upZ, _worldNormal);
    const euler = new THREE.Euler().setFromQuaternion(_hitQuat);
    hitRotation = [euler.x, euler.y, euler.z];
  }

  return (
    <group>
      {/* Ghost vehicle placed at interpolated/selected 3D point and rotated by aircraft Yaw */}
      <group
        ref={ghostRootRef}
        name={GHOST_OBJECT_NAME}
        position={[currentSample.x, currentSample.y, currentSample.z]}
        rotation={[0, (-pose.yaw * Math.PI) / 180, 0]}
      >
        <Suspense fallback={<FallbackGhostFrame accentColor={color} />}>
          <GhostAirframe model3d={model3d} accentColor={color} onCamPos={handleCamPos} />
        </Suspense>

        <mesh geometry={COMPASS_RING_GEO} renderOrder={4}>
          <meshBasicMaterial
            color={color}
            transparent
            opacity={0.55}
            side={THREE.DoubleSide}
            depthWrite={false}
          />
        </mesh>
        <Line
          points={[
            [0, 0, 0],
            [0, 0, -YAW_ARROW_LEN],
          ]}
          color={color}
          lineWidth={2.8}
        />
        <mesh geometry={HEADING_CONE_GEO} position={[0, 0, -YAW_ARROW_LEN]}>
          <meshBasicMaterial color={color} toneMapped={false} />
        </mesh>

        {/* Gimbal mount + camera FOV pyramid + optical Line-of-Sight ray */}
        <group
          ref={gimbalGroupRef}
          position={camPos}
          rotation={[(pose.gimbalPitch * Math.PI) / 180, 0, 0]}
        >
          <mesh geometry={GIMBAL_MOUNT_GEO}>
            <meshBasicMaterial color={frustumColor} toneMapped={false} />
          </mesh>
          <CameraFrustumVolume
            depth={frustumDepth}
            vfovDeg={pose.vfovDeg}
            frustumColor={frustumColor}
            flash={currentSample.shutterFlash}
          />
          <Line
            points={[
              [0, 0, 0],
              [0, 0, -losLength],
            ]}
            color={frustumColor}
            lineWidth={2}
            dashed={hitInfo == null || hitDist > MAX_FRUSTUM_LOCK_M}
            dashSize={0.8}
            gapSize={0.5}
          />
        </group>
      </group>

      {/* Floating 3D compact pose summary above the Ghost Drone */}
      <Billboard ref={hudRef} position={[currentSample.x, currentSample.y + 2.25, currentSample.z]}>
        <Text
          position={[0, 0.28, 0]}
          font="/Inter-Bold.woff"
          fontSize={0.42}
          color="#ffffff"
          outlineWidth={0.05}
          outlineColor="#111827"
          anchorX="center"
          anchorY="middle"
          material-toneMapped={false}
        >
          {headerLine}
        </Text>
        <Text
          position={[0, -0.22, 0]}
          font="/Inter-Bold.woff"
          fontSize={0.36}
          color={frustumColor}
          outlineWidth={0.045}
          outlineColor="#111827"
          anchorX="center"
          anchorY="middle"
          material-toneMapped={false}
        >
          {poseLine}
        </Text>
      </Billboard>

      {/* Impact reticle flush on the target 3D structure or ground */}
      {hitInfo && (
        <group ref={hitReticleRef} position={hitInfo.point} rotation={hitRotation} renderOrder={6}>
          <mesh geometry={HIT_DOT_GEO} scale={0.18}>
            <meshBasicMaterial color={frustumColor} depthTest={false} toneMapped={false} />
          </mesh>
          <mesh geometry={HIT_RING_GEO} position={[0, 0, 0.01]}>
            <meshBasicMaterial
              color={frustumColor}
              transparent
              opacity={0.85}
              side={THREE.DoubleSide}
              depthWrite={false}
              toneMapped={false}
            />
          </mesh>
        </group>
      )}

      {/* Live 3D Aim-at-Point preview ray from Ghost Drone to cursor hit point */}
      {aimMode && aimHover && (
        <group renderOrder={7}>
          <Line
            points={[[currentSample.x, currentSample.y, currentSample.z], aimHover.point]}
            color="#38bdf8"
            lineWidth={2.2}
            dashed
            dashSize={0.7}
            gapSize={0.4}
          />
          <mesh geometry={HIT_DOT_GEO} position={aimHover.point} scale={0.22}>
            <meshBasicMaterial color="#38bdf8" depthTest={false} toneMapped={false} />
          </mesh>
        </group>
      )}
    </group>
  );
};

const sendGhostCmd = (detail) => {
  window.dispatchEvent(new CustomEvent(GHOST_CMD_EVENT, { detail }));
};

/**
 * Bottom-left HTML Mission Simulator, Gimbal Camera POV Picture-in-Picture, and 3D Aim Dock.
 */
export const Scene3DWaypointReadout = () => {
  const dispatch = useDispatch();
  const [info, setInfo] = useState(null);
  const [povOpen, setPovOpen] = useState(true);
  const [povLarge, setPovLarge] = useState(false);
  const [followGhost, setFollowGhost] = useState(false);
  const [idleRouteIdx, setIdleRouteIdx] = useState(0);

  useEffect(() => {
    const handler = (event) => setInfo(event.detail ?? null);
    window.addEventListener(GHOST_EVENT, handler);
    return () => window.removeEventListener(GHOST_EVENT, handler);
  }, []);

  // Re-render WebGL frame once layout settles after toggling POV visibility or size.
  useEffect(() => {
    const id = requestAnimationFrame(() => {
      r3fInvalidate();
      sendGhostCmd({ type: 'invalidate' });
    });
    return () => cancelAnimationFrame(id);
  }, [povOpen, povLarge, info?.idle]);

  if (!info) return null;

  // Compact launcher bar when a plan is loaded on screen but no waypoint is selected yet.
  if (info.idle) {
    const opts = info.routeOptions ?? [];
    if (opts.length === 0) return null;
    const picked = opts.find((o) => o.routeIndex === idleRouteIdx) ?? opts[0];

    const handleStartSim = (autoPlay) => {
      dispatch(
        missionActions.selectpoint({
          id: 0,
          route_id: picked.routeIndex,
          ts: Date.now(),
        }),
      );
      if (autoPlay) {
        setTimeout(() => sendGhostCmd({ type: 'play' }), 40);
      }
    };

    return (
      <Scene3DControl corner="bottom-left">
        <div
          style={{
            ...controlSurfaceStyle,
            pointerEvents: 'auto',
            padding: '5px 8px',
            display: 'flex',
            alignItems: 'center',
            gap: 6,
            fontSize: 12,
            color: '#222',
          }}
        >
          {opts.length > 1 ? (
            <select
              aria-label="Select task to simulate"
              value={picked.routeIndex}
              onChange={(e) => setIdleRouteIdx(Number(e.target.value))}
              style={{
                fontSize: 11,
                padding: '2px 4px',
                borderRadius: 3,
                border: '1px solid #cbd5e1',
                backgroundColor: '#f8fafc',
                color: '#1e293b',
              }}
            >
              {opts.map((o) => (
                <option key={o.routeIndex} value={o.routeIndex}>
                  {o.label}
                </option>
              ))}
            </select>
          ) : (
            <span style={{ fontWeight: 600, fontSize: 11, paddingInline: 2 }}>{picked.label}</span>
          )}
          <button
            type="button"
            title="Inspect WP 0 ghost & camera"
            onClick={() => handleStartSim(false)}
            style={{
              ...controlButtonStyle,
              width: 'auto',
              height: 24,
              paddingInline: 7,
              gap: 3,
              fontSize: 11,
              fontWeight: 600,
              borderRadius: 3,
              backgroundColor: '#f1f5f9',
            }}
          >
            <VisibilityIcon style={{ fontSize: 14 }} />
            Ghost
          </button>
          <button
            type="button"
            title="Simulate task flight in 3D"
            onClick={() => handleStartSim(true)}
            style={{
              ...controlButtonStyle,
              width: 'auto',
              height: 24,
              paddingInline: 8,
              gap: 2,
              fontSize: 11,
              fontWeight: 600,
              borderRadius: 3,
              backgroundColor: '#1e40af',
              color: '#fff',
            }}
          >
            <PlayArrowIcon style={{ fontSize: 15 }} />
            Simulate
          </button>
        </div>
      </Scene3DControl>
    );
  }

  const { pose, hit, routeOptions = [] } = info;
  const canStep = info.wpCount > 1;
  const povWidth = povLarge ? 384 : 288;
  const povHeight = Math.round(povWidth / DEFAULT_CAMERA_ASPECT);

  const stepWp = (delta) => {
    sendGhostCmd({ type: 'pause' });
    const nextIdx = (info.wpIndex + delta + info.wpCount) % info.wpCount;
    dispatch(
      missionActions.selectpoint({
        id: nextIdx,
        route_id: info.routeIndex,
        ts: Date.now(),
      }),
    );
  };

  const handleSwitchRoute = (nextRouteIndex) => {
    sendGhostCmd({ type: 'pause' });
    dispatch(
      missionActions.selectpoint({
        id: 0,
        route_id: nextRouteIndex,
        ts: Date.now(),
      }),
    );
  };

  const handleToggleFollow = () => {
    const next = !followGhost;
    setFollowGhost(next);
    window.dispatchEvent(new CustomEvent('camera-follow-ghost', { detail: { enabled: next } }));
  };

  const handleCycleSpeed = () => {
    const idx = SPEED_OPTIONS.indexOf(info.speedMult);
    const next = SPEED_OPTIONS[(idx + 1) % SPEED_OPTIONS.length];
    sendGhostCmd({ type: 'speed', speed: next });
  };

  const handleFocus = () => {
    const [x, y, z] = info.scenePos;
    focusCameraOnScenePoint(x, y, z, pose.yaw);
  };

  const handleClose = () => {
    sendGhostCmd({ type: 'pause' });
    if (followGhost) {
      setFollowGhost(false);
      window.dispatchEvent(new CustomEvent('camera-follow-ghost', { detail: { enabled: false } }));
    }
    dispatch(missionActions.selectpoint({ id: -1 }));
  };

  const tags = [];
  if (pose.type) tags.push(pose.type);
  if (pose.hasPhoto || info.shutterFlash) tags.push('Take photo');
  if (pose.videoAction === 'start') tags.push('Start video');
  else if (pose.isRecording) tags.push('Recording');
  if (pose.videoAction === 'stop') tags.push('Stop video');
  if (pose.staySeconds != null && pose.staySeconds > 0) tags.push(`Stay ${pose.staySeconds}s`);
  if (pose.zoomMm != null) tags.push(`Zoom ${Math.round(pose.zoomMm)}mm`);

  return (
    <Scene3DControl corner="bottom-left">
      <div
        style={{
          display: 'flex',
          flexDirection: 'column',
          gap: 6,
          pointerEvents: 'none',
        }}
      >
        {/* 1. Gimbal Camera POV Picture-in-Picture Viewfinder (rendered directly via WebGL scissor) */}
        {povOpen && (
          <div
            ref={(el) => {
              povViewportElRef.current = el;
            }}
            style={{
              width: povWidth,
              height: povHeight,
              position: 'relative',
              pointerEvents: 'auto',
              borderRadius: 5,
              boxSizing: 'border-box',
              border: info.shutterFlash ? '3px solid #ffd54f' : '2px solid rgba(15, 23, 42, 0.85)',
              boxShadow: '0 3px 10px rgba(0, 0, 0, 0.25)',
              backgroundColor: 'transparent',
              overflow: 'hidden',
              userSelect: 'none',
            }}
          >
            {/* Rule-of-thirds subtle guidelines */}
            <div
              style={{
                position: 'absolute',
                inset: '33.33% 0',
                borderTop: '1px solid rgba(255,255,255,0.18)',
                borderBottom: '1px solid rgba(255,255,255,0.18)',
                pointerEvents: 'none',
              }}
            />
            <div
              style={{
                position: 'absolute',
                inset: '0 33.33%',
                borderLeft: '1px solid rgba(255,255,255,0.18)',
                borderRight: '1px solid rgba(255,255,255,0.18)',
                pointerEvents: 'none',
              }}
            />
            {/* Center optical crosshair */}
            <div
              style={{
                position: 'absolute',
                top: '50%',
                left: '50%',
                width: 18,
                height: 18,
                transform: 'translate(-50%, -50%)',
                border: '1.5px solid rgba(255,255,255,0.8)',
                borderRadius: '50%',
                pointerEvents: 'none',
              }}
            />
            <div
              style={{
                position: 'absolute',
                top: '50%',
                left: '50%',
                width: 4,
                height: 4,
                transform: 'translate(-50%, -50%)',
                backgroundColor: hit?.kind === 'element' ? '#00e676' : '#ffffff',
                borderRadius: '50%',
                pointerEvents: 'none',
              }}
            />

            {/* Top HUD overlay inside viewfinder */}
            <div
              style={{
                position: 'absolute',
                top: 0,
                left: 0,
                right: 0,
                padding: '4px 7px',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'space-between',
                background: 'linear-gradient(to bottom, rgba(15,23,42,0.65), transparent)',
                color: '#fff',
                fontSize: 10,
                fontWeight: 600,
                letterSpacing: 0.2,
              }}
            >
              <span>
                {`GIMBAL POV · ${pose.zoomMm ? `${Math.round(pose.zoomMm)}mm` : '72° HFOV'}`}
              </span>
              <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
                {(pose.hasPhoto || info.shutterFlash) && (
                  <span
                    style={{
                      backgroundColor: '#f59e0b',
                      color: '#111',
                      padding: '0 5px',
                      borderRadius: 2,
                      fontWeight: 700,
                    }}
                  >
                    PHOTO
                  </span>
                )}
                {pose.isRecording && (
                  <span style={{ color: '#ff5252', fontWeight: 700 }}>● REC</span>
                )}
                <button
                  type="button"
                  title={povLarge ? 'Compact POV size' : 'Expand POV size'}
                  onClick={() => setPovLarge((v) => !v)}
                  style={{
                    border: 0,
                    background: 'rgba(255,255,255,0.18)',
                    color: '#fff',
                    borderRadius: 3,
                    width: 19,
                    height: 19,
                    display: 'flex',
                    alignItems: 'center',
                    justifyContent: 'center',
                    cursor: 'pointer',
                    padding: 0,
                  }}
                >
                  {povLarge ? (
                    <CloseFullscreenIcon style={{ fontSize: 12 }} />
                  ) : (
                    <OpenInFullIcon style={{ fontSize: 12 }} />
                  )}
                </button>
              </div>
            </div>

            {/* Bottom HUD overlay inside viewfinder */}
            <div
              style={{
                position: 'absolute',
                bottom: 0,
                left: 0,
                right: 0,
                padding: '4px 7px',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'space-between',
                background: 'linear-gradient(to top, rgba(15,23,42,0.7), transparent)',
                color: '#f8fafc',
                fontSize: 10,
                fontFamily: 'monospace',
              }}
            >
              <span>{`P ${Math.round(pose.gimbalPitch)}° · Y ${Math.round(pose.yaw)}°`}</span>
              <span>{hit ? `${hit.label} · ${hit.distance.toFixed(1)}m` : `>${MAX_LOS_M}m`}</span>
            </div>
          </div>
        )}

        {/* 2. Waypoint Ghost Readout + Playback Scrubber + 3D Aim Controls */}
        <div
          style={{
            ...controlSurfaceStyle,
            pointerEvents: 'auto',
            padding: '8px 10px',
            display: 'flex',
            flexDirection: 'column',
            gap: 5,
            width: povOpen ? povWidth : 300,
            boxSizing: 'border-box',
            color: '#222',
            fontSize: 12,
            lineHeight: 1.35,
            borderLeft: `4px solid ${info.color || '#1976d2'}`,
          }}
        >
          {/* Header row: Task/WP title + tool buttons */}
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'space-between',
              gap: 4,
            }}
          >
            {routeOptions.length > 1 ? (
              <select
                aria-label="Switch simulated task"
                value={info.routeIndex}
                onChange={(e) => handleSwitchRoute(Number(e.target.value))}
                style={{
                  fontSize: 11,
                  fontWeight: 700,
                  padding: '1px 4px',
                  borderRadius: 3,
                  border: '1px solid #cbd5e1',
                  backgroundColor: '#f8fafc',
                  color: '#1e293b',
                  maxWidth: 145,
                }}
              >
                {routeOptions.map((o) => (
                  <option key={o.routeIndex} value={o.routeIndex}>
                    {o.label}
                  </option>
                ))}
              </select>
            ) : (
              <div
                style={{
                  fontWeight: 700,
                  whiteSpace: 'nowrap',
                  overflow: 'hidden',
                  textOverflow: 'ellipsis',
                }}
              >
                {`${info.taskId || `Task ${info.routeIndex}`}${info.uav ? ` · ${info.uav}` : ''}`}
              </div>
            )}

            <span
              style={{
                fontSize: 11,
                fontWeight: 600,
                color: '#475569',
                marginRight: 'auto',
                whiteSpace: 'nowrap',
              }}
            >
              {info.isDwelling
                ? `WP ${info.wpIndex}/${info.wpCount - 1}`
                : `WP ${info.legFromIndex}→${info.legToIndex}`}
            </span>

            <div style={{ display: 'flex', alignItems: 'center', gap: 2, flexShrink: 0 }}>
              <button
                type="button"
                title={
                  info.aimMode
                    ? 'Exit 3D Aim mode (Esc)'
                    : 'Aim camera at a 3D point (click any structure or ground)'
                }
                onClick={() => sendGhostCmd({ type: 'toggle-aim' })}
                style={{
                  ...controlButtonStyle,
                  width: 23,
                  height: 23,
                  borderRadius: 3,
                  backgroundColor: info.aimMode ? '#0284c7' : 'transparent',
                  color: info.aimMode ? '#fff' : '#333',
                }}
              >
                <GpsFixedIcon style={{ fontSize: 15 }} />
              </button>
              <button
                type="button"
                title={povOpen ? 'Hide Gimbal Camera POV' : 'Show Gimbal Camera POV'}
                onClick={() => setPovOpen((v) => !v)}
                style={{
                  ...controlButtonStyle,
                  width: 23,
                  height: 23,
                  borderRadius: 3,
                  backgroundColor: povOpen ? '#e0f2fe' : 'transparent',
                  color: povOpen ? '#0369a1' : '#333',
                }}
              >
                <VideocamIcon style={{ fontSize: 16 }} />
              </button>
              <button
                type="button"
                title={
                  followGhost ? 'Stop following Ghost Drone' : 'Follow Ghost Drone with 3D camera'
                }
                onClick={handleToggleFollow}
                style={{
                  ...controlButtonStyle,
                  width: 'auto',
                  height: 23,
                  paddingInline: 5,
                  borderRadius: 3,
                  fontSize: 10,
                  fontWeight: 700,
                  backgroundColor: followGhost ? '#dcfce7' : 'transparent',
                  color: followGhost ? '#15803d' : '#475569',
                }}
              >
                Follow
              </button>
              <button
                type="button"
                title="Focus 3D camera on Ghost Drone"
                onClick={handleFocus}
                style={{ ...controlButtonStyle, width: 22, height: 22 }}
              >
                <CenterFocusStrongIcon style={{ fontSize: 15 }} />
              </button>
              <button
                type="button"
                title="Close Ghost Simulator"
                onClick={handleClose}
                style={{ ...controlButtonStyle, width: 22, height: 22, color: '#666' }}
              >
                <CloseIcon style={{ fontSize: 15 }} />
              </button>
            </div>
          </div>

          {/* 3D Aim active banner */}
          {info.aimMode && (
            <div
              style={{
                backgroundColor: '#e0f2fe',
                color: '#075985',
                padding: '4px 7px',
                borderRadius: 3,
                fontSize: 11,
                fontWeight: 600,
              }}
            >
              {info.aimHover
                ? `Click to aim at ${info.aimHover.label} · Yaw ${info.aimHover.yawDeg}° · Gimbal ${info.aimHover.gimbalPitchDeg}°`
                : 'Click any 3D structure or ground to aim camera (Shift+click for multiple · Esc to cancel)'}
            </div>
          )}

          {/* Continuous Playback Transport + Scrubber */}
          {canStep && (
            <div style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
              <button
                type="button"
                title={info.isPlaying ? 'Pause simulation' : 'Play task simulation'}
                onClick={() => sendGhostCmd({ type: info.isPlaying ? 'pause' : 'play' })}
                style={{
                  ...controlButtonStyle,
                  width: 24,
                  height: 24,
                  borderRadius: 3,
                  backgroundColor: info.isPlaying ? '#fef3c7' : '#eff6ff',
                  color: info.isPlaying ? '#b45309' : '#1d4ed8',
                }}
              >
                {info.isPlaying ? (
                  <PauseIcon style={{ fontSize: 16 }} />
                ) : (
                  <PlayArrowIcon style={{ fontSize: 17 }} />
                )}
              </button>
              <button
                type="button"
                title="Previous waypoint"
                onClick={() => stepWp(-1)}
                style={{ ...controlButtonStyle, width: 20, height: 22 }}
              >
                <ChevronLeftIcon style={{ fontSize: 16 }} />
              </button>
              <button
                type="button"
                title="Next waypoint"
                onClick={() => stepWp(1)}
                style={{ ...controlButtonStyle, width: 20, height: 22 }}
              >
                <ChevronRightIcon style={{ fontSize: 16 }} />
              </button>
              <input
                type="range"
                aria-label="Mission simulation timeline"
                min={0}
                max={info.totalDuration}
                step={0.05}
                value={info.simTime}
                onChange={(e) =>
                  sendGhostCmd({ type: 'scrub', time: Number(e.target.value), commit: false })
                }
                onMouseUp={(e) =>
                  sendGhostCmd({
                    type: 'scrub',
                    time: Number(e.currentTarget.value),
                    commit: true,
                  })
                }
                onTouchEnd={(e) =>
                  sendGhostCmd({
                    type: 'scrub',
                    time: Number(e.currentTarget.value),
                    commit: true,
                  })
                }
                style={{ flex: 1, minWidth: 60, cursor: 'pointer', accentColor: info.color }}
              />
              <span
                style={{
                  fontSize: 10,
                  fontFamily: 'monospace',
                  color: '#475569',
                  whiteSpace: 'nowrap',
                }}
              >
                {`${formatDuration(info.simTime)}/${formatDuration(info.totalDuration)}`}
              </span>
              <button
                type="button"
                title="Simulation playback speed"
                onClick={handleCycleSpeed}
                style={{
                  ...controlButtonStyle,
                  width: 'auto',
                  height: 20,
                  paddingInline: 4,
                  borderRadius: 3,
                  backgroundColor: '#f1f5f9',
                  fontSize: 10,
                  fontWeight: 700,
                }}
              >
                {`${info.speedMult}x`}
              </button>
            </div>
          )}

          {/* Pose & Camera Target Metrics */}
          <div style={{ color: '#444', fontSize: 11 }}>
            <strong>Yaw:</strong> {`${Math.round(pose.yaw)}° (${pose.yawSource})`}
            {' · '}
            <strong>Gimbal:</strong> {`${Math.round(pose.gimbalPitch)}° (${pose.gimbalSource})`}
          </div>

          <div style={{ color: '#444', fontSize: 11 }}>
            <strong>Alt:</strong> {`${Number(info.altitude ?? 0).toFixed(1)} m`}
            {Number.isFinite(info.clearance) ? ` (AGL ${info.clearance.toFixed(1)} m)` : ''}
            {pose.speed ? ` · ${pose.speed} m/s` : ''}
          </div>

          <div
            style={{
              color: hit?.kind === 'element' ? '#0b7a43' : '#555',
              fontSize: 11,
              fontWeight: hit?.kind === 'element' ? 600 : 400,
            }}
          >
            <strong>Camera:</strong>{' '}
            {hit
              ? `${hit.label} at ${hit.distance.toFixed(1)} m · Frame ${hit.frameW.toFixed(1)}×${hit.frameH.toFixed(1)} m`
              : `No target hit within ${MAX_LOS_M} m`}
          </div>

          {tags.length > 0 && (
            <div style={{ display: 'flex', flexWrap: 'wrap', gap: 4, marginTop: 1 }}>
              {tags.map((t) => (
                <span
                  key={t}
                  style={{
                    fontSize: 10,
                    fontWeight: 600,
                    padding: '1px 6px',
                    borderRadius: 3,
                    backgroundColor:
                      t === 'Take photo'
                        ? '#fff3cd'
                        : t.includes('video') || t === 'Recording'
                          ? '#fde2e2'
                          : '#eef2f6',
                    color: '#222',
                  }}
                >
                  {t}
                </span>
              ))}
            </div>
          )}
        </div>
      </div>
    </Scene3DControl>
  );
};

export default R3FWaypointGhost;
