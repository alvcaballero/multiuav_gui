import { useEffect, useMemo, useRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import * as THREE from 'three';

const STREAK_COUNT = 44;
const Z_NEAR = -4;
const Z_FAR = -32;
const Z_SPAN = Z_NEAR - Z_FAR;

// Lightweight peripheral wind streaks around the camera that appear only while
// flying with QEWASD (and intensify with Shift boost). Hidden when stationary (0 draw calls).
const SpeedStreaks = ({ motionRef }) => {
  const { camera } = useThree();
  const linesRef = useRef(null);
  const opacityRef = useRef(0);

  const { geometry, material, seeds } = useMemo(() => {
    const positions = new Float32Array(STREAK_COUNT * 2 * 3);
    const seedList = [];
    for (let i = 0; i < STREAK_COUNT; i++) {
      // Deterministic pseudo-random distribution around the peripheral ring (keeps center clear).
      const angle = ((i * 137.508) % 360) * (Math.PI / 180);
      const radius = 3.8 + ((i * 73) % 100) / 18;
      const z = Z_FAR + (((i * 29) % 100) / 100) * Z_SPAN;
      seedList.push({
        x: Math.cos(angle) * radius,
        y: Math.sin(angle) * radius,
        z,
      });
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));

    const mat = new THREE.LineBasicMaterial({
      color: 0xffffff,
      transparent: true,
      opacity: 0,
      depthWrite: false,
      fog: false,
    });

    return { geometry: geo, material: mat, seeds: seedList };
  }, []);

  useEffect(() => {
    return () => {
      geometry.dispose();
      material.dispose();
    };
  }, [geometry, material]);

  useFrame((_, delta) => {
    const lines = linesRef.current;
    if (!lines) return;

    const { speed, boost, localDir } = motionRef.current;
    const targetOpacity = speed > 0 && boost ? 0.42 : 0;
    const dt = Math.min(delta, 0.1);
    const nextOpacity = THREE.MathUtils.damp(opacityRef.current, targetOpacity, 8, dt);
    opacityRef.current = nextOpacity;

    if (nextOpacity < 0.005) {
      lines.visible = false;
      return;
    }

    lines.visible = true;
    material.opacity = nextOpacity;
    lines.position.copy(camera.position);
    lines.quaternion.copy(camera.quaternion);

    const posAttr = geometry.attributes.position;
    const arr = posAttr.array;
    const flowSpeed = (boost ? 68 : 34) * dt;
    const streakLen = boost ? 3.2 : 1.5;

    // Direction the streaks travel in camera-local space (opposite of camera movement).
    const dx = -localDir.x;
    const dy = -localDir.y;
    const dz = -localDir.z;
    const dLen = Math.hypot(dx, dy, dz) || 1;
    const nx = dx / dLen;
    const ny = dy / dLen;
    const nz = dz / dLen;

    for (let i = 0; i < STREAK_COUNT; i++) {
      const s = seeds[i];
      s.z += (nz !== 0 ? nz : 1) * flowSpeed;
      if (s.z > Z_NEAR) s.z -= Z_SPAN;
      else if (s.z < Z_FAR) s.z += Z_SPAN;

      const idx = i * 6;
      arr[idx] = s.x;
      arr[idx + 1] = s.y;
      arr[idx + 2] = s.z;
      arr[idx + 3] = s.x - nx * streakLen;
      arr[idx + 4] = s.y - ny * streakLen;
      arr[idx + 5] = s.z - nz * streakLen;
    }
    posAttr.needsUpdate = true;
  });

  return (
    <lineSegments ref={linesRef} geometry={geometry} material={material} frustumCulled={false} />
  );
};

export default SpeedStreaks;
