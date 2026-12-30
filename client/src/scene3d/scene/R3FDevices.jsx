import { useEffect, useMemo, useRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import { useSelector } from 'react-redux';
import * as THREE from 'three';
import { getModelPath } from '../models/ModelLoader.jsx';
import { LatLon2XYZ, LatLon2XYZObj, XYZ2LatLon } from '../core/conversion';
import {
  deviceSceneAltitude,
  getTerrainHeightAtLatLng,
  isTerrainActive,
  useTerrainHeight,
} from '../core/terrainHeight';
import { useGLTF, useHelper } from '@react-three/drei';
import R3FLidarCloud from '../lidar/R3FLidarCloud';

const RING_HEIGHT_OFFSET = 1; // meters above drone
const MAX_TRAIL_POINTS = 150;
const MIN_TRAIL_STEP_SQ = 0.25; // record a new trail sample every 0.5 m moved
// Surface/underwater vessels sit partially or fully below the waterline (y = 0) by design,
// so landing-gear footOffset must NOT lift their hull above the surface.
export const MARINE_VEHICLE_TYPES = new Set(['usv', 'uuv', 'rov', 'auv']);

// Positions arrive in batches (server WS_POSITIONS_INTERVAL_MS, 2 Hz by default). Each new sample is
// reached at CONSTANT speed (snapshot interpolation): the drone is drawn about one interval behind, but
// without the speed-up/slow-down that easing toward every sample produced (the "jumps" seen when flying fast).
const MIN_SAMPLE_GAP_MS = 50;
const MAX_SAMPLE_GAP_MS = 1000; // a drone that starts moving after standing still
// The motion lasts the AVERAGE gap times a margin, so the drone never reaches a sample before the next one
// arrives: lasting exactly the last gap, a sample 10 ms late stopped it for a frame twice per second, which
// the camera's follow turned into the whole world freezing. The margin costs (margin - 1) × gap of latency.
const SAMPLE_GAP_SMOOTHING = 0.2; // weight of the newest gap in the average
const PLAYOUT_MARGIN = 1.2;
// After OrbitControls' update (-1) and before CameraControls (0): the camera follows where the drone is
// drawn in THIS frame, not in the previous one.
const DEVICE_FRAME_PRIORITY = -0.5;

// Name of a device's group in the scene, so the camera can follow what is drawn (CameraControls).
export const deviceObjectName = (id) => `device-${id}`;

// Signed difference to[rad] - from[rad] along the shortest arc, in (-PI, PI].
const shortestAngle = (from, to) => {
  const d = (to - from) % (2 * Math.PI);
  if (d > Math.PI) return d - 2 * Math.PI;
  if (d <= -Math.PI) return d + 2 * Math.PI;
  return d;
};

// A new sample of a stream (`m`) starts its motion now, lasting the stream's average gap × the margin.
const retime = (m, now) => {
  if (m.lastSample !== null) {
    const gap = Math.min(Math.max(now - m.lastSample, MIN_SAMPLE_GAP_MS), MAX_SAMPLE_GAP_MS);
    m.gapMs = m.gapMs === null ? gap : m.gapMs + (gap - m.gapMs) * SAMPLE_GAP_SMOOTHING;
    m.duration = m.gapMs * PLAYOUT_MARGIN;
  }
  m.start = now;
  m.lastSample = now;
};

// Reusable objects to avoid per-frame allocations.
const _qYaw = new THREE.Quaternion();
const _qPitch = new THREE.Quaternion();
const _axisY = new THREE.Vector3(0, 1, 0);
const _axisX = new THREE.Vector3(1, 0, 0);

const Device = ({ id, loc, isSelected, model3d, vehicleType, origin3d, showTrail = true }) => {
  const meshRef = useRef();
  const camRef = useRef();
  const dropLineRef = useRef();
  const dropRingRef = useRef();
  const trailLineRef = useRef();
  const trailPointsRef = useRef([]);
  const originRef = useRef(origin3d);
  const { invalidate } = useThree();

  const accentColor = isSelected ? '#00c2ff' : '#ffffff';

  const { dropLineObj, trailLineObj } = useMemo(() => {
    const dropGeo = new THREE.BufferGeometry();
    dropGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
    const dropMat = new THREE.LineBasicMaterial({
      color: accentColor,
      transparent: true,
      opacity: isSelected ? 0.75 : 0.45,
      depthWrite: false,
    });
    const dropLine = new THREE.Line(dropGeo, dropMat);
    dropLine.frustumCulled = false;
    dropLine.renderOrder = 2;

    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute(
      'position',
      new THREE.BufferAttribute(new Float32Array(MAX_TRAIL_POINTS * 3), 3),
    );
    trailGeo.setAttribute(
      'color',
      new THREE.BufferAttribute(new Float32Array(MAX_TRAIL_POINTS * 3), 3),
    );
    trailGeo.setDrawRange(0, 0);
    const trailMat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: isSelected ? 0.9 : 0.6,
      depthWrite: false,
    });
    const trailLine = new THREE.Line(trailGeo, trailMat);
    trailLine.frustumCulled = false;
    trailLine.renderOrder = 3;

    return { dropLineObj: dropLine, trailLineObj: trailLine };
  }, [accentColor, isSelected]);

  useEffect(() => {
    return () => {
      dropLineObj.geometry.dispose();
      dropLineObj.material.dispose();
      trailLineObj.geometry.dispose();
      trailLineObj.material.dispose();
    };
  }, [dropLineObj, trailLineObj]);

  // From where the drone was drawn when the last sample arrived, to that sample, over `duration` ms.
  const motionRef = useRef(null);
  if (motionRef.current === null) {
    motionRef.current = {
      from: new THREE.Vector3(),
      to: new THREE.Vector3(),
      fromYaw: 0,
      toYaw: 0,
      start: 0,
      duration: MIN_SAMPLE_GAP_MS,
      gapMs: null, // average gap between samples
      lastSample: null,
    };
  }
  // The camera's orientation in the drone (its frustum is the CameraHelper), eased the same way: applied at
  // once it jumped on every batch, and its yaw, relative to the course, jumped against the turning body.
  const gimbalRef = useRef(null);
  if (gimbalRef.current === null) {
    gimbalRef.current = {
      pitch: 0, // as drawn now
      yaw: 0,
      fromPitch: 0,
      toPitch: 0,
      fromYaw: 0,
      toYaw: 0,
      start: 0,
      duration: MIN_SAMPLE_GAP_MS,
      gapMs: null,
      lastSample: null,
    };
  }

  // What the device IS (its device model's 3D model), not the name of its category.
  // Already resolved by the server: its own file, else the generic's (a private model this installation lacks).
  const model = useGLTF(getModelPath(model3d));
  // Cloned once per model: a new clone on every render swapped the whole scene graph on each tick.
  // Also measure landing-gear offset (`footOffset`) and camera mount point (`camPos`) from the GLB.
  const { modelScene, footOffset, camPos } = useMemo(() => {
    const clone = model.scene.clone();
    clone.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(clone);
    const offset = Number.isFinite(box.min.y) && box.min.y < 0 ? -box.min.y : 0;

    // Prefer an explicit gimbal/camera node inside the GLB (e.g. M300_Gimbal); otherwise
    // place the camera under the front belly of the model's bounding box (e.g. X500).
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

    return { modelScene: clone, footOffset: offset, camPos: computedCamPos };
  }, [model]);

  useHelper(camRef, THREE.CameraHelper);

  // Boost envMapIntensity so PBR materials pick up the scene environment.
  useEffect(() => {
    if (!meshRef.current) return;
    meshRef.current.traverse((child) => {
      if (child.isMesh) {
        child.castShadow = true;
        child.receiveShadow = true;
        const mats = Array.isArray(child.material) ? child.material : [child.material];
        mats.forEach((m) => {
          if (m.isMeshStandardMaterial) {
            m.envMapIntensity = 1.2;
            m.needsUpdate = true;
          }
        });
      }
    });
  }, [model]);

  // Scene axes: x east, y up, z = -north.
  // When landed near the ground, lift center-origin aerial/ground models (like X500) by `footOffset`
  // so their landing gear rests on the surface; marine vessels (USV/UUV) keep their waterline draft.
  const effectiveFootOffset = MARINE_VEHICLE_TYPES.has(vehicleType) ? 0 : footOffset;
  const x = loc.pos[0];
  const rawY = loc.pos[2];
  const locGroundY = loc.groundY ?? 0;
  const y =
    effectiveFootOffset > 0 && rawY >= locGroundY - 0.3 && rawY < locGroundY + effectiveFootOffset
      ? locGroundY + effectiveFootOffset
      : rawY;
  const z = -loc.pos[1];
  const { course, gimbalPitch, gimbalYaw } = loc;

  // react-doctor/no-event-handler false positive: the sample is live telemetry
  // pushed over WebSocket/Redux, not a value this component can react to from
  // a click/submit handler. meshRef/camRef are also only attached after commit,
  // so this mutation must run in an effect, not during render.
  // Keyed on the values, not on `loc`: every tick builds new objects for all devices,
  // and a device that did not move must not restart (or re-time) its motion.
  useEffect(() => {
    const m = motionRef.current;
    const mesh = meshRef.current;
    const yaw = course !== undefined ? -(course * Math.PI) / 180 : m.toYaw;

    // If only the 3D origin shifted (floating-origin recenter), shift the current mesh and
    // active interpolation endpoints by the exact same delta so the drone never flies across
    // the scene during recentering.
    const prevOrigin = originRef.current;
    if (
      prevOrigin &&
      origin3d &&
      (prevOrigin.lat !== origin3d.lat || prevOrigin.lng !== origin3d.lng)
    ) {
      originRef.current = origin3d;
      const delta = LatLon2XYZ(prevOrigin, origin3d);
      const dx = delta[0];
      const dz = -delta[1];
      if (mesh) {
        mesh.position.x -= dx;
        mesh.position.z -= dz;
      }
      // Shift live trail points along with the floating origin so the ribbon never stretches.
      const pts = trailPointsRef.current;
      if (pts.length > 0) {
        const posAttr = trailLineObj.geometry.attributes.position;
        for (let i = 0; i < pts.length; i++) {
          pts[i].x -= dx;
          pts[i].z -= dz;
          posAttr.setXYZ(i, pts[i].x, pts[i].y, pts[i].z);
        }
        posAttr.needsUpdate = true;
      }
      if (m.lastSample !== null) {
        m.from.x -= dx;
        m.from.z -= dz;
        m.to.set(x, y, z);
        invalidate();
        return;
      }
    }

    if (m.lastSample === null || !mesh) {
      m.from.set(x, y, z);
      m.fromYaw = yaw;
    } else {
      // Start from where it is drawn, so a sample arriving mid-motion never makes it jump.
      m.from.copy(mesh.position);
      m.fromYaw = mesh.rotation.y;
    }
    m.to.set(x, y, z);
    m.toYaw = m.fromYaw + shortestAngle(m.fromYaw, yaw);
    retime(m, performance.now());
    invalidate();
  }, [x, y, z, course, origin3d, trailLineObj, invalidate]);

  useEffect(() => {
    if (gimbalPitch === undefined) return;
    const g = gimbalRef.current;
    const pitch = (gimbalPitch * Math.PI) / 180;
    const yaw = gimbalYaw !== undefined ? (-(gimbalYaw - course) * Math.PI) / 180 : 0;
    if (g.lastSample === null) {
      g.pitch = pitch;
      g.yaw = yaw;
    }
    g.fromPitch = g.pitch;
    g.toPitch = pitch;
    g.fromYaw = g.yaw;
    g.toYaw = g.yaw + shortestAngle(g.yaw, yaw);
    retime(g, performance.now());
    invalidate();
  }, [gimbalPitch, gimbalYaw, course, invalidate]);

  useFrame(() => {
    const now = performance.now();
    const mesh = meshRef.current;
    const m = motionRef.current;
    let moving = false;
    if (mesh && m.lastSample !== null) {
      const t = Math.min((now - m.start) / m.duration, 1);
      mesh.position.lerpVectors(m.from, m.to, t);
      mesh.rotation.y = m.fromYaw + (m.toYaw - m.fromYaw) * t;
      moving = t < 1;

      const px = mesh.position.x;
      const py = mesh.position.y;
      const pz = mesh.position.z;

      // Update vertical drop line & surface/ground ring directly in useFrame.
      // Works both above ground/terrain and underwater (ROVs/AUVs -> water surface y = 0).
      let groundY = 0;
      if (originRef.current && isTerrainActive()) {
        const ll = XYZ2LatLon(originRef.current, px, pz);
        groundY = getTerrainHeightAtLatLng(ll.lat, ll.lng);
      }
      const clearance = py - effectiveFootOffset - groundY;
      const isSubmerged = py - groundY < -0.3;
      const showDrop = isSubmerged || clearance > 0.3;
      const dropColor = isSubmerged ? '#00e5c8' : accentColor;
      if (dropLineRef.current) {
        dropLineRef.current.visible = showDrop;
        if (showDrop) {
          dropLineRef.current.material.color.set(dropColor);
          const posAttr = dropLineRef.current.geometry.attributes.position;
          posAttr.setXYZ(0, px, py, pz);
          posAttr.setXYZ(1, px, groundY + 0.08, pz);
          posAttr.needsUpdate = true;
        }
      }
      if (dropRingRef.current) {
        dropRingRef.current.visible = showDrop;
        if (showDrop) {
          dropRingRef.current.material.color.set(dropColor);
          dropRingRef.current.position.set(px, groundY + 0.12, pz);
        }
      }

      // Append live 3D flight trail sample whenever the drone moves >= 0.5 m.
      if (showTrail && trailLineRef.current) {
        const pts = trailPointsRef.current;
        const last = pts[pts.length - 1];
        const distSq = last
          ? (px - last.x) ** 2 + (py - last.y) ** 2 + (pz - last.z) ** 2
          : Infinity;
        if (distSq >= MIN_TRAIL_STEP_SQ) {
          if (pts.length >= MAX_TRAIL_POINTS) pts.shift();
          pts.push({ x: px, y: py, z: pz });
          const posAttr = trailLineObj.geometry.attributes.position;
          const colAttr = trailLineObj.geometry.attributes.color;
          const headColor = isSelected ? [0.0, 0.76, 1.0] : [0.95, 0.95, 0.95];
          const tailColor = [0.4, 0.5, 0.6];
          const denom = Math.max(1, pts.length - 1);
          for (let i = 0; i < pts.length; i++) {
            const p = pts[i];
            posAttr.setXYZ(i, p.x, p.y, p.z);
            const f = (i / denom) ** 1.5;
            colAttr.setXYZ(
              i,
              tailColor[0] + (headColor[0] - tailColor[0]) * f,
              tailColor[1] + (headColor[1] - tailColor[1]) * f,
              tailColor[2] + (headColor[2] - tailColor[2]) * f,
            );
          }
          posAttr.needsUpdate = true;
          colAttr.needsUpdate = true;
          trailLineObj.geometry.setDrawRange(0, pts.length);
        }
      }
    }
    const g = gimbalRef.current;
    if (camRef.current && g.lastSample !== null) {
      const t = Math.min((now - g.start) / g.duration, 1);
      g.pitch = g.fromPitch + (g.toPitch - g.fromPitch) * t;
      g.yaw = g.fromYaw + (g.toYaw - g.fromYaw) * t;
      _qYaw.setFromAxisAngle(_axisY, g.yaw);
      _qPitch.setFromAxisAngle(_axisX, g.pitch);
      camRef.current.quaternion.copy(_qYaw.multiply(_qPitch));
      moving = moving || t < 1;
    }
    // Keep requesting frames until both reach their sample.
    if (moving) invalidate();
  }, DEVICE_FRAME_PRIORITY);

  if (!model) return null;

  return (
    <>
      <group ref={meshRef} name={deviceObjectName(id)}>
        <perspectiveCamera ref={camRef} fov={60} near={0.3} far={3.5} position={camPos} />
        <primitive object={modelScene} scale={[1, 1, 1]} />
        {/* Its lidar point cloud, only while the device page has the viewer on for this device */}
        <R3FLidarCloud deviceId={id} />
        {/* Camera helper: represents the drone's forward-looking camera direction */}
        {isSelected && (
          <mesh position={[0, RING_HEIGHT_OFFSET, 0]}>
            <boxGeometry args={[0.2, 0.2, 0.2]} />
            <meshBasicMaterial color="#00aaff" depthTest={false} depthWrite={false} />
          </mesh>
        )}
      </group>
      <primitive ref={dropLineRef} object={dropLineObj} visible={false} />
      <mesh ref={dropRingRef} rotation={[-Math.PI / 2, 0, 0]} visible={false} renderOrder={2}>
        <ringGeometry args={[0.35, 0.65, 24]} />
        <meshBasicMaterial
          color={accentColor}
          transparent
          opacity={isSelected ? 0.75 : 0.45}
          side={THREE.DoubleSide}
          depthWrite={false}
        />
      </mesh>
      {showTrail && <primitive ref={trailLineRef} object={trailLineObj} />}
    </>
  );
};

const R3FDevices = ({ showTrails = true, filteredPositions }) => {
  const devices = useSelector((state) => state.devices.items);
  const positions = useSelector((state) => state.session.positions);
  const selectedDeviceId = useSelector((state) => state.devices.selectedId);
  const origin3d = useSelector((state) => state.session.scene3d.origin);
  const range = useSelector((state) => state.session.scene3d.range);
  const getTerrainHeight = useTerrainHeight();

  const positionxyz = useMemo(() => {
    const sourcePositions = filteredPositions ?? Object.values(positions);
    const pos = sourcePositions.map((item) => {
      const lng = item.hasOwnProperty('longitude') ? item.longitude : origin3d.lng;
      const lat = item.hasOwnProperty('latitude') ? item.latitude : origin3d.lat;
      const groundY = getTerrainHeight(lat, lng);
      const alt = deviceSceneAltitude(item, lat, lng, getTerrainHeight);
      return { ...item, lng, lat, alt, groundY };
    });
    // Match R3DMarkers spawn radius (beyond CAMERA_FAR + recenter threshold) to avoid pop-in.
    const spawnRange = Math.max(range, 2600);
    const posxyz = LatLon2XYZObj(origin3d, pos, spawnRange);
    return posxyz.map((item) => ({
      ...item,
      name: devices[item.deviceId]?.name,
      course: positions[item.deviceId]?.course,
      gimbalPitch: positions[item.deviceId]?.attributes?.gimbal?.[0] ?? 0,
      gimbalYaw: positions[item.deviceId]?.attributes?.gimbal?.[2] ?? 0,
    }));
  }, [origin3d, range, positions, filteredPositions, devices, getTerrainHeight]);

  return (
    <>
      {positionxyz.map((item) => (
        <Device
          key={item.deviceId}
          id={item.deviceId}
          loc={item}
          isSelected={String(selectedDeviceId) === String(item.deviceId)}
          model3d={devices[item.deviceId]?.platform?.model3d}
          vehicleType={devices[item.deviceId]?.platform?.vehicleType}
          origin3d={origin3d}
          showTrail={showTrails}
        />
      ))}
    </>
  );
};

export default R3FDevices;
