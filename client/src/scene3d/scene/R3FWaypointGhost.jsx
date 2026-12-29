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
import { HAZARD } from '../../common/theme/palette';
import {
  DEFAULT_CAMERA_ASPECT,
  DEFAULT_CAMERA_HFOV_DEG,
  computeAimAnglesFromPoints,
} from '../../common/util/waypointPose';
import {
  buildMission4DSchedule,
  globalTimeOfWaypoint,
  sampleMission4DAtTime,
} from '../../common/util/mission4dSim';
import {
  clearMissionSimScenePoints,
  getMissionSimState,
  playMissionSim,
  seekMissionSim,
  setMissionSimDuration,
  setMissionSimFocusRoute,
  setMissionSimFollow,
  setMissionSimScenePoints,
  setMissionSimSpeed,
  stopMissionSim,
  subscribeMissionSimFrame,
  togglePlayMissionSim,
  useMissionSimState,
} from '../../common/util/missionSimStore';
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
const SPEED_OPTIONS = [1, 2, 5, 10];

const MAX_LOS_M = 150;
const MAX_FRUSTUM_LOCK_M = 55;
const DEFAULT_OPEN_FRUSTUM_M = 7.5;
const SECONDARY_FRUSTUM_M = 5.5;
const MIN_FRUSTUM_M = 0.8;
const PLAYBACK_RAYCAST_INTERVAL_MS = 65;

// Runs after R3FDevices (-0.5) and before CameraControls (0) so camera-follow tracks THIS frame.
const GHOST_MOTION_PRIORITY = -0.25;
// Runs after OrientationGizmo (1) so the Gimbal POV scissor renders on top of the main viewport.
const GHOST_POV_PRIORITY = 2;

const YAW_ARROW_LEN = 2.2;
const COMPASS_RING_GEO = new THREE.RingGeometry(0.96, 1.04, 36);
COMPASS_RING_GEO.rotateX(-Math.PI / 2);
const FOCUS_RING_GEO = new THREE.RingGeometry(1.12, 1.24, 36);
FOCUS_RING_GEO.rotateX(-Math.PI / 2);
const HEADING_CONE_GEO = new THREE.ConeGeometry(0.12, 0.34, 12);
HEADING_CONE_GEO.rotateX(-Math.PI / 2);
const GIMBAL_MOUNT_GEO = new THREE.SphereGeometry(0.085, 12, 10);
const HIT_DOT_GEO = new THREE.SphereGeometry(1, 14, 12);
const HIT_RING_GEO = new THREE.RingGeometry(0.72, 1.0, 28);
const SAFETY_BUBBLE_GEO = new THREE.SphereGeometry(1, 20, 14);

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

const raycastSceneTargets = (raycaster, scene, groundY = 0) => {
  let bestHit = null;
  const markersGroup = scene.getObjectByName('scene3d-markers');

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

const GhostAirframe = ({ model3d, accentColor, onCamPos, onSelect }) => {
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
    if (onCamPos) onCamPos(camPos);
  }, [camPos, onCamPos]);

  useEffect(() => {
    return () => {
      ghostMat.dispose();
    };
  }, [ghostMat]);

  return (
    <primitive
      object={ghostScene}
      onClick={
        onSelect
          ? (e) => {
              if (aimModeActiveRef.current) return;
              e.stopPropagation();
              onSelect();
            }
          : undefined
      }
    />
  );
};

const FallbackGhostFrame = ({ accentColor }) => (
  <mesh renderOrder={4}>
    <boxGeometry args={[0.7, 0.22, 0.7]} />
    <meshBasicMaterial color={accentColor} transparent opacity={0.45} wireframe />
  </mesh>
);

const CameraFrustumVolume = ({
  depth,
  vfovDeg,
  aspect = DEFAULT_CAMERA_ASPECT,
  frustumColor,
  flash = false,
}) => {
  const { facesGeo, edgesPoints, topBarPoints, upChevronPoints } = useMemo(() => {
    const d = Math.max(MIN_FRUSTUM_M, depth);
    const halfH = d * Math.tan((vfovDeg * 0.5 * Math.PI) / 180);
    const halfW = halfH * aspect;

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
  }, [depth, vfovDeg, aspect]);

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

// One persistent 3D Ghost Drone slot per vehicle lane: updated at 60 FPS directly via refs in useFrame.
const FleetGhostSlot = ({
  lane,
  model3d,
  isFocused,
  inDanger,
  inCaution,
  safetyRadius,
  frustumDepth,
  losLength,
  hasHit,
  sampleSummary,
  slotsRef,
  onFocusLane,
}) => {
  const [camPos, setCamPos] = useState([0, 0.15, -0.15]);
  const handleCamPos = useCallback((nextPos) => {
    setCamPos((prev) =>
      prev[0] === nextPos[0] && prev[1] === nextPos[1] && prev[2] === nextPos[2] ? prev : nextPos,
    );
  }, []);

  const rootRef = useCallback(
    (el) => {
      if (!slotsRef.current[lane.laneKey]) slotsRef.current[lane.laneKey] = {};
      slotsRef.current[lane.laneKey].root = el;
    },
    [slotsRef, lane.laneKey],
  );
  const gimbalRef = useCallback(
    (el) => {
      if (!slotsRef.current[lane.laneKey]) slotsRef.current[lane.laneKey] = {};
      slotsRef.current[lane.laneKey].gimbal = el;
    },
    [slotsRef, lane.laneKey],
  );
  const hudRef = useCallback(
    (el) => {
      if (!slotsRef.current[lane.laneKey]) slotsRef.current[lane.laneKey] = {};
      slotsRef.current[lane.laneKey].hud = el;
    },
    [slotsRef, lane.laneKey],
  );

  const pose = sampleSummary?.pose;
  const color = sampleSummary?.color ?? lane.color;
  const frustumColor =
    pose?.hasPhoto || sampleSummary?.shutterFlash
      ? '#ffd54f'
      : pose?.isRecording
        ? '#ff5252'
        : '#00e676';

  const wpLabel = sampleSummary
    ? sampleSummary.isDwelling
      ? `WP ${sampleSummary.nearestWpIndex}`
      : `WP ${sampleSummary.legFromIndex}->${sampleSummary.legToIndex}`
    : '';

  const badges = [];
  if (pose?.hasPhoto || sampleSummary?.shutterFlash) badges.push('PHOTO');
  if (pose?.videoAction === 'start' || pose?.isRecording) badges.push('REC');
  if (pose?.staySeconds != null && pose.staySeconds > 0) badges.push(`STAY ${pose.staySeconds}s`);

  const headerLine = sampleSummary
    ? [
        sampleSummary.uav || sampleSummary.taskId,
        sampleSummary.uav ? sampleSummary.taskId : null,
        wpLabel,
        ...badges,
      ]
        .filter(Boolean)
        .join(' · ')
    : lane.label;

  const subLine = pose
    ? `Yaw ${Math.round(pose.yaw)}° · Gimbal ${Math.round(pose.gimbalPitch)}°`
    : '';

  const handleClickGhost = useCallback(() => {
    if (sampleSummary) {
      onFocusLane(sampleSummary.routeIndex);
    }
  }, [sampleSummary, onFocusLane]);

  return (
    <group>
      <group
        ref={rootRef}
        name={isFocused ? GHOST_OBJECT_NAME : undefined}
        visible={Boolean(sampleSummary)}
      >
        <Suspense fallback={<FallbackGhostFrame accentColor={color} />}>
          <GhostAirframe
            model3d={model3d}
            accentColor={color}
            onCamPos={handleCamPos}
            onSelect={handleClickGhost}
          />
        </Suspense>

        {/* Translucent safety radius envelope (half of server spatial danger threshold) */}
        {(inDanger || inCaution) && (
          <mesh geometry={SAFETY_BUBBLE_GEO} scale={safetyRadius} renderOrder={3}>
            <meshBasicMaterial
              color={inDanger ? HAZARD.danger : HAZARD.caution}
              transparent
              opacity={inDanger ? 0.16 : 0.08}
              wireframe={!inDanger}
              depthWrite={false}
            />
          </mesh>
        )}

        <mesh geometry={COMPASS_RING_GEO} renderOrder={4}>
          <meshBasicMaterial
            color={color}
            transparent
            opacity={isFocused ? 0.75 : 0.45}
            side={THREE.DoubleSide}
            depthWrite={false}
          />
        </mesh>
        {isFocused && (
          <mesh geometry={FOCUS_RING_GEO} renderOrder={4}>
            <meshBasicMaterial
              color="#ffffff"
              transparent
              opacity={0.85}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>
        )}
        <Line
          points={[
            [0, 0, 0],
            [0, 0, -YAW_ARROW_LEN],
          ]}
          color={color}
          lineWidth={isFocused ? 3 : 2.2}
        />
        <mesh geometry={HEADING_CONE_GEO} position={[0, 0, -YAW_ARROW_LEN]}>
          <meshBasicMaterial color={color} toneMapped={false} />
        </mesh>

        <group ref={gimbalRef} position={camPos}>
          <mesh geometry={GIMBAL_MOUNT_GEO}>
            <meshBasicMaterial color={frustumColor} toneMapped={false} />
          </mesh>
          <CameraFrustumVolume
            depth={isFocused ? frustumDepth : SECONDARY_FRUSTUM_M}
            vfovDeg={pose?.vfovDeg ?? 56.8}
            aspect={pose?.cameraAspect ?? DEFAULT_CAMERA_ASPECT}
            frustumColor={frustumColor}
            flash={Boolean(sampleSummary?.shutterFlash)}
          />
          {isFocused && (
            <Line
              points={[
                [0, 0, 0],
                [0, 0, -losLength],
              ]}
              color={frustumColor}
              lineWidth={2}
              dashed={!hasHit || frustumDepth >= MAX_FRUSTUM_LOCK_M}
              dashSize={0.8}
              gapSize={0.5}
            />
          )}
        </group>
      </group>

      <Billboard ref={hudRef} visible={Boolean(sampleSummary)}>
        <Text
          position={[0, 0.26, 0]}
          font="/Inter-Bold.woff"
          fontSize={isFocused ? 0.42 : 0.36}
          color="#ffffff"
          outlineWidth={0.05}
          outlineColor="#111827"
          anchorX="center"
          anchorY="middle"
          onClick={handleClickGhost}
          material-toneMapped={false}
        >
          {headerLine}
        </Text>
        {isFocused && subLine && (
          <Text
            position={[0, -0.22, 0]}
            font="/Inter-Bold.woff"
            fontSize={0.34}
            color={frustumColor}
            outlineWidth={0.045}
            outlineColor="#111827"
            anchorX="center"
            anchorY="middle"
            material-toneMapped={false}
          >
            {subLine}
          </Text>
        )}
      </Billboard>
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
 * Inside-Canvas 4D Fleet Ghost Renderer + Inter-UAV Proximity Links + Gimbal POV + 3D Aim-at-Point.
 */
const R3FWaypointGhost = ({ routes, routeWP, selectedRouteId, selectedWpId }) => {
  const dispatch = useDispatch();
  const { scene, camera, gl, invalidate } = useThree();
  const devices = useSelector((state) => state.devices.items);
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const simParams = useSelector((state) => state.session.server?.missionSim);
  const simUi = useMissionSimState();

  const slotsRef = useRef({});
  const hitReticleRef = useRef();
  const lastMarkerCountRef = useRef(-1);
  const raycastDirtyRef = useRef(true);
  const lastRaycastMsRef = useRef(0);

  const [aimMode, setAimMode] = useState(false);
  const [aimHover, setAimHover] = useState(null);
  const [hitInfo, setHitInfo] = useState(null);

  const povCam = useMemo(
    () => new THREE.PerspectiveCamera(57, DEFAULT_CAMERA_ASPECT, 0.25, 2000),
    [],
  );

  // Group 3D terrain-resolved scene points by routeIndex so 4D distances match the rendered 3D world.
  const scenePointsByRoute = useMemo(() => {
    const grouped = routes.map(() => []);
    for (const wp of routeWP) {
      if (grouped[wp.routeIndex]) {
        grouped[wp.routeIndex][wp.wpIndex] = {
          x: wp.x,
          y: wp.y,
          z: wp.z,
          groundY: wp.groundY,
          rawAlt: wp.rawAlt,
        };
      }
    }
    return grouped;
  }, [routes, routeWP]);

  const cameraByRoute = useMemo(() => {
    const devList = Object.values(devices || {});
    return routes.map((rt) => {
      if (!rt?.uav) return null;
      return devList.find((d) => d?.name === rt.uav)?.platform?.camera ?? null;
    });
  }, [routes, devices]);

  const schedule = useMemo(
    () =>
      buildMission4DSchedule(routes, scenePointsByRoute, origin3d, {
        simParams,
        cameraByRoute,
      }),
    [routes, scenePointsByRoute, origin3d, simParams, cameraByRoute],
  );

  // Share terrain-resolved 3D points so MissionTimeline4D and MapMissionSim match the 3D view.
  useEffect(() => {
    setMissionSimScenePoints(routes, scenePointsByRoute);
  }, [routes, scenePointsByRoute]);

  useEffect(() => () => clearMissionSimScenePoints(), []);

  useEffect(() => {
    setMissionSimDuration(schedule.totalDuration);
  }, [schedule.totalDuration]);

  // Re-render R3F (`frameloop="demand"`) on every 60 FPS tick of the shared 4D simulation clock.
  useEffect(() => {
    return subscribeMissionSimFrame(() => {
      raycastDirtyRef.current = true;
      invalidate();
    });
  }, [invalidate]);

  // Selecting a discrete waypoint jumps the 4D clock to that waypoint's arrival timestamp,
  // pausing playback so all concurrent drones appear at their simultaneous 4D positions.
  const selectTs = useSelector((state) => state.mission.selectpoint?.ts ?? 0);
  useEffect(() => {
    if (selectedRouteId < 0 || selectedWpId < 0 || schedule.tasks.length === 0) {
      setAimMode(false);
      return;
    }
    const targetT = globalTimeOfWaypoint(schedule, selectedRouteId, selectedWpId);
    seekMissionSim(targetT, {
      activate: true,
      pause: true,
      focusedRouteIndex: selectedRouteId,
    });
    raycastDirtyRef.current = true;
    invalidate();
  }, [selectedRouteId, selectedWpId, selectTs, schedule, invalidate]);

  const isVisible = simUi.active || (selectedRouteId >= 0 && selectedWpId >= 0);
  const effectiveTime = isVisible ? simUi.time : 0;

  const uiSnap = useMemo(
    () => (isVisible ? sampleMission4DAtTime(schedule, effectiveTime) : null),
    [isVisible, schedule, effectiveTime],
  );

  // Pick which active drone holds the Gimbal Camera POV & Follow lock.
  const focusedDrone = useMemo(() => {
    if (!uiSnap || uiSnap.activeDrones.length === 0) return null;
    return (
      uiSnap.activeDrones.find((d) => d.routeIndex === simUi.focusedRouteIndex) ??
      (selectedRouteId >= 0
        ? uiSnap.activeDrones.find((d) => d.routeIndex === selectedRouteId)
        : null) ??
      uiSnap.activeDrones[0]
    );
  }, [uiSnap, simUi.focusedRouteIndex, selectedRouteId]);

  const focusedDevice = useMemo(() => {
    if (!focusedDrone?.uav) return null;
    return Object.values(devices || {}).find((d) => d?.name === focusedDrone.uav) ?? null;
  }, [devices, focusedDrone?.uav]);

  const hasGimbalCap = !focusedDevice || Boolean(focusedDevice.capabilities?.includes('gimbal'));

  const handleFocusLane = useCallback(
    (routeIndex) => {
      setMissionSimFocusRoute(routeIndex);
      raycastDirtyRef.current = true;
      invalidate();
    },
    [invalidate],
  );

  // Handle commands from the 3D POV / Aim card.
  useEffect(() => {
    const handleCmd = (event) => {
      const cmd = event.detail;
      if (!cmd) return;
      if (cmd.type === 'invalidate') {
        invalidate();
      } else if (cmd.type === 'toggle-aim') {
        if (getMissionSimState().isPlaying) togglePlayMissionSim();
        setAimMode((prev) => !prev);
        setAimHover(null);
        invalidate();
      }
    };
    window.addEventListener(GHOST_CMD_EVENT, handleCmd);
    return () => window.removeEventListener(GHOST_CMD_EVENT, handleCmd);
  }, [invalidate]);

  // Editable target waypoint for Aim-at-Point: either the explicitly selected WP or the focused drone's nearest WP.
  const aimTargetWp = useMemo(() => {
    if (!focusedDrone) return null;
    if (selectedRouteId === focusedDrone.routeIndex && selectedWpId >= 0) {
      return { routeIndex: selectedRouteId, wpIndex: selectedWpId };
    }
    return { routeIndex: focusedDrone.routeIndex, wpIndex: focusedDrone.nearestWpIndex };
  }, [focusedDrone, selectedRouteId, selectedWpId]);

  // 3D Aim-at-Point pointer & Escape interaction on the WebGL canvas.
  useEffect(() => {
    aimModeActiveRef.current = aimMode;
    const canvas = gl.domElement;
    if (!aimMode || !focusedDrone || !aimTargetWp) {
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
      return raycastSceneTargets(_raycaster, scene, focusedDrone.groundY ?? 0);
    };

    const getGimbalOrigin = () => {
      const slot = slotsRef.current[focusedDrone.laneKey];
      if (slot?.gimbal) {
        slot.gimbal.updateWorldMatrix(true, false);
        slot.gimbal.getWorldPosition(_camWorldPos);
        return [_camWorldPos.x, _camWorldPos.y, _camWorldPos.z];
      }
      return [focusedDrone.x, focusedDrone.y, focusedDrone.z];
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
        focusedDrone.pose?.yaw ?? 0,
      );
      setAimHover(angles ? { point: hit.point, label: hit.label, ...angles } : null);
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
      if (!hit) return;

      const angles = computeAimAnglesFromPoints(
        getGimbalOrigin(),
        hit.point,
        focusedDrone.pose?.yaw ?? 0,
      );
      if (!angles) return;

      // Ensure the aimed waypoint is selected and paused at its exact arrival instant
      dispatch(
        missionActions.selectpoint({
          id: aimTargetWp.wpIndex,
          route_id: aimTargetWp.routeIndex,
          ts: Date.now(),
        }),
      );
      dispatch(
        missionActions.aimWaypointAt({
          routeIndex: aimTargetWp.routeIndex,
          wpIndex: aimTargetWp.wpIndex,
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
  }, [aimMode, focusedDrone, aimTargetWp, hasGimbalCap, gl, camera, scene, dispatch, invalidate]);

  useEffect(() => {
    if (!isVisible) setHitInfo(null);
  }, [isVisible]);

  useEffect(() => {
    return () => {
      aimModeActiveRef.current = false;
      window.dispatchEvent(new CustomEvent(GHOST_EVENT, { detail: null }));
    };
  }, []);

  // Broadcast focused drone & fleet status to the bottom-left 3D Camera Inspector card.
  const routeOptionsSummary = useMemo(
    () =>
      schedule.tasks.map((t) => ({
        routeIndex: t.routeIndex,
        wpCount: t.wpCount,
        label: `${t.taskId}${t.uav ? ` · ${t.uav}` : ''} (${t.wpCount} WPs)`,
      })),
    [schedule.tasks],
  );

  useEffect(() => {
    if (!isVisible || !uiSnap || !focusedDrone) {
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

    const pose = focusedDrone.pose;
    const dist = hitInfo?.distance ?? null;
    let frameW = null;
    let frameH = null;
    if (dist != null && Number.isFinite(dist)) {
      const halfH = dist * Math.tan((pose.vfovDeg * 0.5 * Math.PI) / 180);
      frameH = halfH * 2;
      frameW = frameH * (pose.cameraAspect ?? DEFAULT_CAMERA_ASPECT);
    }

    const taskMeta = schedule.tasks.find((t) => t.routeIndex === focusedDrone.routeIndex);

    window.dispatchEvent(
      new CustomEvent(GHOST_EVENT, {
        detail: {
          idle: false,
          routeOptions: routeOptionsSummary,
          activeDrones: uiSnap.activeDrones.map((d) => ({
            routeIndex: d.routeIndex,
            label: `${d.uav || d.taskId}${d.uav ? ` (${d.taskId})` : ''}`,
          })),
          proximityCount: uiSnap.proximityLinks.length,
          minFleetDistance: uiSnap.minDistance,
          routeIndex: focusedDrone.routeIndex,
          wpIndex: focusedDrone.nearestWpIndex,
          legFromIndex: focusedDrone.legFromIndex,
          legToIndex: focusedDrone.legToIndex,
          isDwelling: focusedDrone.isDwelling,
          shutterFlash: focusedDrone.shutterFlash,
          wpCount: taskMeta?.wpCount ?? 1,
          taskId: focusedDrone.taskId,
          uav: focusedDrone.uav,
          color: focusedDrone.color,
          altitude: focusedDrone.rawAlt,
          clearance: focusedDrone.y - focusedDrone.groundY,
          scenePos: [focusedDrone.x, focusedDrone.y, focusedDrone.z],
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
    isVisible,
    uiSnap,
    focusedDrone,
    routeOptionsSummary,
    schedule.tasks,
    aimMode,
    aimHover,
    hitInfo,
  ]);

  // 1. 60 FPS fleet pose update + adaptive HUD scaling + focused drone optical raycast.
  useFrame(({ camera: mainCam }) => {
    const liveSim = getMissionSimState();
    const visibleNow = liveSim.active || (selectedRouteId >= 0 && selectedWpId >= 0);
    if (!visibleNow || schedule.tasks.length === 0) return;

    const liveSnap = sampleMission4DAtTime(schedule, liveSim.time);
    const byLane = new Map(liveSnap.activeDrones.map((d) => [d.laneKey, d]));

    for (const lane of schedule.lanes) {
      const slot = slotsRef.current[lane.laneKey];
      if (!slot?.root) continue;
      const sample = byLane.get(lane.laneKey);
      if (!sample) {
        slot.root.visible = false;
        if (slot.hud) slot.hud.visible = false;
        continue;
      }
      slot.root.visible = true;
      slot.root.position.set(sample.x, sample.y, sample.z);
      slot.root.rotation.set(0, (-sample.pose.yaw * Math.PI) / 180, 0);
      if (slot.gimbal) {
        slot.gimbal.rotation.set((sample.pose.gimbalPitch * Math.PI) / 180, 0, 0);
      }
      if (slot.hud) {
        slot.hud.visible = true;
        slot.hud.position.set(sample.x, sample.y + 2.25, sample.z);
        slot.hud.getWorldPosition(_hudWorldPos);
        const camDist = mainCam.position.distanceTo(_hudWorldPos);
        slot.hud.scale.setScalar(THREE.MathUtils.clamp(camDist * 0.011, 0.14, 1.8));
      }
    }

    if (hitReticleRef.current && hitInfo) {
      const hitDistToCam = mainCam.position.distanceTo(hitReticleRef.current.position);
      hitReticleRef.current.scale.setScalar(THREE.MathUtils.clamp(hitDistToCam * 0.012, 0.15, 1.6));
    }

    const liveFocused =
      liveSnap.activeDrones.find((d) => d.routeIndex === liveSim.focusedRouteIndex) ??
      (selectedRouteId >= 0
        ? liveSnap.activeDrones.find((d) => d.routeIndex === selectedRouteId)
        : null) ??
      liveSnap.activeDrones[0];
    if (!liveFocused) return;

    const focusedSlot = slotsRef.current[liveFocused.laneKey];
    const markersGroup = scene.getObjectByName('scene3d-markers');
    const markerCount = markersGroup ? markersGroup.children.length : 0;
    if (markerCount !== lastMarkerCountRef.current) {
      lastMarkerCountRef.current = markerCount;
      raycastDirtyRef.current = true;
    }

    const nowMs = performance.now();
    if (
      !raycastDirtyRef.current ||
      !focusedSlot?.gimbal ||
      (liveSim.isPlaying && nowMs - lastRaycastMsRef.current < PLAYBACK_RAYCAST_INTERVAL_MS)
    ) {
      return;
    }
    raycastDirtyRef.current = false;
    lastRaycastMsRef.current = nowMs;

    focusedSlot.gimbal.updateWorldMatrix(true, false);
    focusedSlot.gimbal.getWorldPosition(_camWorldPos);
    focusedSlot.gimbal.getWorldQuaternion(_camWorldQuat);
    _camWorldDir.set(0, 0, -1).applyQuaternion(_camWorldQuat).normalize();

    _raycaster.set(_camWorldPos, _camWorldDir);
    _raycaster.near = 0.25;
    _raycaster.far = MAX_LOS_M;

    setHitInfo(raycastSceneTargets(_raycaster, scene, liveFocused.groundY ?? 0));
  }, GHOST_MOTION_PRIORITY);

  // 2. 60 FPS Gimbal Camera POV Picture-in-Picture scissor pass for the single focused drone.
  useFrame(({ gl: frameGl, size: frameSize }) => {
    const slotEl = povViewportElRef.current;
    if (!slotEl || !isVisible || schedule.tasks.length === 0) return;

    const liveSim = getMissionSimState();
    const liveSnap = sampleMission4DAtTime(schedule, liveSim.time);
    const liveFocused =
      liveSnap.activeDrones.find((d) => d.routeIndex === liveSim.focusedRouteIndex) ??
      (selectedRouteId >= 0
        ? liveSnap.activeDrones.find((d) => d.routeIndex === selectedRouteId)
        : null) ??
      liveSnap.activeDrones[0];
    const focusedSlot = liveFocused ? slotsRef.current[liveFocused.laneKey] : null;
    if (!liveFocused || !focusedSlot?.gimbal) return;

    const canvasRect = frameGl.domElement.getBoundingClientRect();
    const boxRect = slotEl.getBoundingClientRect();
    const vw = Math.round(boxRect.width);
    const vh = Math.round(boxRect.height);
    if (vw < 8 || vh < 8 || canvasRect.width < 8 || canvasRect.height < 8) return;

    const vx = Math.round(boxRect.left - canvasRect.left);
    const vy = Math.round(canvasRect.bottom - boxRect.bottom);
    if (vx + vw <= 0 || vy + vh <= 0 || vx >= canvasRect.width || vy >= canvasRect.height) return;

    focusedSlot.gimbal.updateWorldMatrix(true, false);
    focusedSlot.gimbal.getWorldPosition(povCam.position);
    focusedSlot.gimbal.getWorldQuaternion(povCam.quaternion);
    const targetAspect = vw / vh;
    const targetFov = liveFocused.pose.vfovDeg;
    if (Math.abs(povCam.aspect - targetAspect) > 1e-3 || Math.abs(povCam.fov - targetFov) > 1e-2) {
      povCam.aspect = targetAspect;
      povCam.fov = targetFov;
      povCam.updateProjectionMatrix();
    }

    // Hide virtual mission lines & badges, EXCEPT keep OTHER real-size Ghost Drones visible?
    // Actually hiding virtual mission overlay keeps the camera feed clean of route lines & floating numbers.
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

    if (missionOverlay) missionOverlay.visible = prevOverlayVis;
    frameGl.setClearColor(_prevClearColor, prevClearAlpha);
    frameGl.setScissorTest(false);
    frameGl.setViewport(0, 0, frameSize.width, frameSize.height);
    frameGl.autoClear = true;
  }, GHOST_POV_PRIORITY);

  if (!isVisible || !uiSnap) return null;

  const sampleByLane = new Map(uiSnap.activeDrones.map((d) => [d.laneKey, d]));
  const dangerLanes = new Set();
  const cautionLanes = new Set();
  for (const link of uiSnap.proximityLinks) {
    const dA = uiSnap.activeDrones.find((d) => d.routeIndex === link.routeIndexA);
    const dB = uiSnap.activeDrones.find((d) => d.routeIndex === link.routeIndexB);
    if (link.level === 'danger') {
      if (dA) dangerLanes.add(dA.laneKey);
      if (dB) dangerLanes.add(dB.laneKey);
    } else {
      if (dA) cautionLanes.add(dA.laneKey);
      if (dB) cautionLanes.add(dB.laneKey);
    }
  }

  const hitDist = hitInfo?.distance ?? null;
  const frustumDepth =
    hitDist != null && hitDist <= MAX_FRUSTUM_LOCK_M
      ? Math.max(MIN_FRUSTUM_M, hitDist)
      : DEFAULT_OPEN_FRUSTUM_M;
  const losLength = hitDist != null ? hitDist : 35;

  const focusedFrustumColor =
    focusedDrone?.pose?.hasPhoto || focusedDrone?.shutterFlash
      ? '#ffd54f'
      : focusedDrone?.pose?.isRecording
        ? '#ff5252'
        : '#00e676';

  let hitRotation = [0, 0, 0];
  if (hitInfo?.normal) {
    _worldNormal.set(hitInfo.normal[0], hitInfo.normal[1], hitInfo.normal[2]).normalize();
    _hitQuat.setFromUnitVectors(_upZ, _worldNormal);
    const euler = new THREE.Euler().setFromQuaternion(_hitQuat);
    hitRotation = [euler.x, euler.y, euler.z];
  }

  return (
    <group>
      {/* Persistent Ghost Drone slots for every vehicle lane in the mission */}
      {schedule.lanes.map((lane) => {
        const sample = sampleByLane.get(lane.laneKey) ?? null;
        const dev = lane.uav
          ? Object.values(devices || {}).find((d) => d?.name === lane.uav)
          : null;
        const isFocused = Boolean(focusedDrone && lane.laneKey === focusedDrone.laneKey);
        return (
          <FleetGhostSlot
            key={lane.laneKey}
            lane={lane}
            model3d={dev?.platform?.model3d}
            isFocused={isFocused}
            inDanger={dangerLanes.has(lane.laneKey)}
            inCaution={cautionLanes.has(lane.laneKey)}
            safetyRadius={schedule.thresholds.dangerM * 0.5}
            frustumDepth={frustumDepth}
            losLength={losLength}
            hasHit={hitInfo != null}
            sampleSummary={sample}
            slotsRef={slotsRef}
            onFocusLane={handleFocusLane}
          />
        );
      })}

      {/* 3D Inter-UAV Proximity / Conflict Tension Lines & Distance Alerts */}
      {uiSnap.proximityLinks.map((link) => {
        const linkColor = link.level === 'danger' ? HAZARD.danger : HAZARD.caution;
        const prefix = link.level === 'danger' ? 'CONFLICT' : 'CLOSE';
        return (
          <group key={link.key} renderOrder={7}>
            <Line
              points={[link.fromScene, link.toScene]}
              color={linkColor}
              lineWidth={link.level === 'danger' ? 3.2 : 2.2}
              dashed
              dashSize={0.9}
              gapSize={0.5}
            />
            <Billboard position={[link.midScene[0], link.midScene[1] + 1.1, link.midScene[2]]}>
              <Text
                font="/Inter-Bold.woff"
                fontSize={0.55}
                color="#ffffff"
                outlineWidth={0.08}
                outlineColor={linkColor}
                anchorX="center"
                anchorY="middle"
                material-toneMapped={false}
              >
                {`${prefix} ${link.distance.toFixed(1)}m (dZ ${link.vertDist.toFixed(1)}m)`}
              </Text>
            </Billboard>
          </group>
        );
      })}

      {/* Target surface impact reticle for the focused drone's gimbal camera */}
      {focusedDrone && hitInfo && (
        <group ref={hitReticleRef} position={hitInfo.point} rotation={hitRotation} renderOrder={6}>
          <mesh geometry={HIT_DOT_GEO} scale={0.18}>
            <meshBasicMaterial color={focusedFrustumColor} depthTest={false} toneMapped={false} />
          </mesh>
          <mesh geometry={HIT_RING_GEO} position={[0, 0, 0.01]}>
            <meshBasicMaterial
              color={focusedFrustumColor}
              transparent
              opacity={0.85}
              side={THREE.DoubleSide}
              depthWrite={false}
              toneMapped={false}
            />
          </mesh>
        </group>
      )}

      {/* Live 3D Aim-at-Point preview ray from focused Ghost Drone to hovered surface */}
      {aimMode && aimHover && focusedDrone && (
        <group renderOrder={7}>
          <Line
            points={[[focusedDrone.x, focusedDrone.y, focusedDrone.z], aimHover.point]}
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
 * Streamlined Bottom-Left 3D Camera Inspector (`GIMBAL POV` + `Aim` + Focused Drone Pose).
 * On `/mission`, timeline scrubbing lives in `MissionBottomDock`; on standalone 3D views (e.g. `/3Dview`),
 * this card also exposes compact transport controls.
 */
export const Scene3DWaypointReadout = () => {
  const dispatch = useDispatch();
  const simUi = useMissionSimState();
  const [info, setInfo] = useState(null);
  const [povOpen, setPovOpen] = useState(true);
  const [povLarge, setPovLarge] = useState(false);

  const hasBottomDock =
    typeof window !== 'undefined' && window.location.pathname.startsWith('/mission');

  useEffect(() => {
    const handler = (event) => setInfo(event.detail ?? null);
    window.addEventListener(GHOST_EVENT, handler);
    return () => {
      povViewportElRef.current = null;
      window.removeEventListener(GHOST_EVENT, handler);
    };
  }, []);

  useEffect(() => {
    const id = requestAnimationFrame(() => {
      r3fInvalidate();
      sendGhostCmd({ type: 'invalidate' });
    });
    return () => cancelAnimationFrame(id);
  }, [povOpen, povLarge, info?.idle]);

  if (!info) return null;

  // On `/mission`, `MissionBottomDock` provides the 4D launcher; only show idle pill on standalone 3D pages.
  if (info.idle) {
    if (hasBottomDock) return null;
    const opts = info.routeOptions ?? [];
    if (opts.length === 0) return null;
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
          <span style={{ fontWeight: 600, fontSize: 11 }}>{`${opts.length} task(s)`}</span>
          <button
            type="button"
            title="Inspect WP 0 ghost & camera"
            onClick={() =>
              dispatch(missionActions.selectpoint({ id: 0, route_id: opts[0].routeIndex }))
            }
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
            title="Simulate 4D mission in 3D"
            onClick={() => playMissionSim(opts[0].routeIndex)}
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
            Simulate 4D
          </button>
        </div>
      </Scene3DControl>
    );
  }

  const { pose, hit, activeDrones = [] } = info;
  const cameraAspect = pose.cameraAspect ?? DEFAULT_CAMERA_ASPECT;
  const cameraHfovDeg = pose.cameraHfovDeg ?? DEFAULT_CAMERA_HFOV_DEG;
  const povWidth = povLarge ? 384 : 288;
  const povHeight = Math.round(povWidth / cameraAspect);

  const stepWp = (delta) => {
    const nextIdx = (info.wpIndex + delta + info.wpCount) % info.wpCount;
    dispatch(
      missionActions.selectpoint({
        id: nextIdx,
        route_id: info.routeIndex,
        ts: Date.now(),
      }),
    );
  };

  const handleCycleSpeed = () => {
    const idx = SPEED_OPTIONS.indexOf(simUi.speedMult);
    setMissionSimSpeed(SPEED_OPTIONS[(idx + 1) % SPEED_OPTIONS.length]);
  };

  const handleFocus = () => {
    const [x, y, z] = info.scenePos;
    focusCameraOnScenePoint(x, y, z, pose.yaw);
  };

  const handleClose = () => {
    stopMissionSim();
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
        {/* 1. Gimbal Camera POV Picture-in-Picture Viewfinder (focused drone) */}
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
                background: 'linear-gradient(to bottom, rgba(15,23,42,0.68), transparent)',
                color: '#fff',
                fontSize: 10,
                fontWeight: 600,
                letterSpacing: 0.2,
              }}
            >
              <span>
                {`CAM · ${info.uav || info.taskId} · ${pose.zoomMm ? `${Math.round(pose.zoomMm)}mm` : `${Math.round(cameraHfovDeg)}°`}`}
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
                background: 'linear-gradient(to top, rgba(15,23,42,0.72), transparent)',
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

        {/* 2. Focused Ghost Inspector Card */}
        <div
          style={{
            ...controlSurfaceStyle,
            pointerEvents: 'auto',
            padding: '7px 10px',
            display: 'flex',
            flexDirection: 'column',
            gap: 4,
            width: povOpen ? povWidth : 296,
            boxSizing: 'border-box',
            color: '#222',
            fontSize: 12,
            lineHeight: 1.35,
            borderLeft: `4px solid ${info.color || '#1976d2'}`,
          }}
        >
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'space-between',
              gap: 4,
            }}
          >
            {activeDrones.length > 1 ? (
              <select
                aria-label="Select drone for Camera POV"
                value={info.routeIndex}
                onChange={(e) => setMissionSimFocusRoute(Number(e.target.value))}
                style={{
                  fontSize: 11,
                  fontWeight: 700,
                  padding: '1px 4px',
                  borderRadius: 3,
                  border: '1px solid #cbd5e1',
                  backgroundColor: '#f8fafc',
                  color: '#1e293b',
                  maxWidth: 130,
                }}
              >
                {activeDrones.map((d) => (
                  <option key={d.routeIndex} value={d.routeIndex}>
                    {d.label}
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
                {`${info.taskId}${info.uav ? ` · ${info.uav}` : ''}`}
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
              {info.wpCount > 1 && (
                <>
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
                </>
              )}
              <button
                type="button"
                title={
                  info.aimMode ? 'Exit 3D Aim mode (Esc)' : 'Aim waypoint camera at a 3D point'
                }
                onClick={() => sendGhostCmd({ type: 'toggle-aim' })}
                style={{
                  ...controlButtonStyle,
                  width: 22,
                  height: 22,
                  borderRadius: 3,
                  backgroundColor: info.aimMode ? '#0284c7' : 'transparent',
                  color: info.aimMode ? '#fff' : '#333',
                }}
              >
                <GpsFixedIcon style={{ fontSize: 14 }} />
              </button>
              <button
                type="button"
                title={povOpen ? 'Hide Gimbal Camera POV' : 'Show Gimbal Camera POV'}
                onClick={() => setPovOpen((v) => !v)}
                style={{
                  ...controlButtonStyle,
                  width: 22,
                  height: 22,
                  borderRadius: 3,
                  backgroundColor: povOpen ? '#e0f2fe' : 'transparent',
                  color: povOpen ? '#0369a1' : '#333',
                }}
              >
                <VideocamIcon style={{ fontSize: 15 }} />
              </button>
              <button
                type="button"
                title={
                  simUi.followGhost ? 'Stop following Ghost Drone' : 'Follow focused Ghost Drone'
                }
                onClick={() => setMissionSimFollow(!simUi.followGhost)}
                style={{
                  ...controlButtonStyle,
                  width: 'auto',
                  height: 22,
                  paddingInline: 5,
                  borderRadius: 3,
                  fontSize: 10,
                  fontWeight: 700,
                  backgroundColor: simUi.followGhost ? '#dcfce7' : 'transparent',
                  color: simUi.followGhost ? '#15803d' : '#475569',
                }}
              >
                Follow
              </button>
              <button
                type="button"
                title="Focus 3D camera on Ghost Drone"
                onClick={handleFocus}
                style={{ ...controlButtonStyle, width: 21, height: 22 }}
              >
                <CenterFocusStrongIcon style={{ fontSize: 14 }} />
              </button>
              <button
                type="button"
                title="Close Ghost Simulator"
                onClick={handleClose}
                style={{ ...controlButtonStyle, width: 21, height: 22, color: '#666' }}
              >
                <CloseIcon style={{ fontSize: 14 }} />
              </button>
            </div>
          </div>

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
                ? `Click to aim WP ${info.wpIndex} at ${info.aimHover.label} · Yaw ${info.aimHover.yawDeg}° · Gimbal ${info.aimHover.gimbalPitchDeg}°`
                : `Click any 3D surface to aim WP ${info.wpIndex} (Shift+click multiple · Esc cancel)`}
            </div>
          )}

          {/* Standalone playback scrubber ONLY on pages without MissionBottomDock (e.g. /3Dview) */}
          {!hasBottomDock && simUi.totalDuration > 0 && (
            <div style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
              <button
                type="button"
                title={simUi.isPlaying ? 'Pause' : 'Play 4D simulation'}
                onClick={() => togglePlayMissionSim(info.routeIndex)}
                style={{
                  ...controlButtonStyle,
                  width: 24,
                  height: 22,
                  borderRadius: 3,
                  backgroundColor: simUi.isPlaying ? '#fef3c7' : '#eff6ff',
                  color: simUi.isPlaying ? '#b45309' : '#1d4ed8',
                }}
              >
                {simUi.isPlaying ? (
                  <PauseIcon style={{ fontSize: 15 }} />
                ) : (
                  <PlayArrowIcon style={{ fontSize: 16 }} />
                )}
              </button>
              <input
                type="range"
                aria-label="4D simulation timeline"
                min={0}
                max={simUi.totalDuration}
                step={0.05}
                value={simUi.time}
                onChange={(e) => seekMissionSim(Number(e.target.value))}
                style={{ flex: 1, minWidth: 60, cursor: 'pointer', accentColor: info.color }}
              />
              <span style={{ fontSize: 10, fontFamily: 'monospace', color: '#475569' }}>
                {`${formatDuration(simUi.time)}/${formatDuration(simUi.totalDuration)}`}
              </span>
              <button
                type="button"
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
                {`${simUi.speedMult}x`}
              </button>
            </div>
          )}

          <div style={{ color: '#444', fontSize: 11 }}>
            <strong>Yaw:</strong> {`${Math.round(pose.yaw)}°`}
            {' · '}
            <strong>Gimbal:</strong> {`${Math.round(pose.gimbalPitch)}°`}
            {' · '}
            <strong>Alt:</strong> {`${Number(info.altitude ?? 0).toFixed(1)} m`}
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
