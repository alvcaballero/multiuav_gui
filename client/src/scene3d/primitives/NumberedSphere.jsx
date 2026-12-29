import { memo, useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { Billboard, Line, Text } from '@react-three/drei';
import * as THREE from 'three';
import { NO_ROUTE_COLOR } from '../../common/util/styles/routeColors';

// Gimbal sight direction color (distinct from route palette).
const GIMBAL_COLOR = '#00e676';

// Distance-adaptive sizing & LOD thresholds (meters).
const BADGE_DIST_FACTOR = 0.0095; // ~24 px diameter on screen across working distances
const BADGE_MIN_RADIUS = 0.075; // 15 cm diameter up close: never blocks structures or arrows
const BADGE_MAX_RADIUS = 1.35; // caps world size so distant badges shrink naturally
const ANCHOR_DIST_FACTOR = 0.003;
const ANCHOR_MIN_RADIUS = 0.055;
const ANCHOR_MAX_RADIUS = 0.32;
const TICK_DIST_FACTOR = 0.022;
const TICK_MIN_LEN = 0.55;
const TICK_MAX_LEN = 2.2;

const FADE_START_M = 380;
const FADE_END_M = 650;
const ANCHOR_CULL_M = 800;

// Shared unit geometries so 200+ waypoints share GPU buffers.
const SHARED_BADGE_CIRCLE = new THREE.CircleGeometry(1, 24);
const SHARED_SELECTED_RING = new THREE.RingGeometry(1.0, 1.3, 28);
const SHARED_ACTION_RING = new THREE.RingGeometry(0.96, 1.14, 24);
const SHARED_ANCHOR_SPHERE = new THREE.SphereGeometry(1, 12, 10);
const SHARED_ARROW_CONE = new THREE.ConeGeometry(0.11, 0.3, 10);
SHARED_ARROW_CONE.rotateX(-Math.PI / 2);

const UNIT_FORWARD_LINE = [
  [0, 0, 0],
  [0, 0, -1],
];

const WORD_FONT_PROPS = {
  font: '/Inter-Bold.woff',
  fontSize: 1.15,
  letterSpacing: -0.04,
  lineHeight: 1,
  anchorX: 'center',
  anchorY: 'middle',
  'material-toneMapped': false,
};

const _wpWorldPos = new THREE.Vector3();

// A 3D waypoint with:
// 1. Small 3D spatial anchor sphere right on the flight path vertex.
// 2. Offset numbered Billboard badge that clamps screen size when zooming in and fades out far away.
// 3. Unobstructed mini yaw & gimbal arrows (replaced by the full Ghost Drone when selected).
const NumberedSphere = memo(
  ({ position, properties, hideLabel = false, isSelected = false, onSelect }) => {
    const color = properties.color ?? NO_ROUTE_COLOR;
    const rootRef = useRef();
    const anchorRef = useRef();
    const badgeGroupRef = useRef();
    const badgeFillMatRef = useRef();
    const ringMatRef = useRef();
    const textRef = useRef();
    const ticksGroupRef = useRef();
    const hoveredRef = useRef(false);

    const hasMediaAction = Boolean(properties.hasPhoto || properties.isRecording);
    const showYawTick =
      !isSelected &&
      properties.yaw != null &&
      (properties.hasExplicitYaw ||
        properties.hasExplicitGimbal ||
        properties.type === 'inspection' ||
        hasMediaAction);
    const showGimbalTick =
      !isSelected &&
      properties.gimbal_pitch != null &&
      (properties.hasExplicitGimbal || hasMediaAction || Math.abs(properties.gimbal_pitch) > 0.5);

    const stemPoints = useMemo(
      () => [
        [0, 0, 0],
        [0, 1, 0],
      ],
      [],
    );
    const stemRef = useRef();

    useEffect(() => {
      return () => {
        if (hoveredRef.current) document.body.style.cursor = 'auto';
      };
    }, []);

    const handleOver = (e) => {
      e.stopPropagation();
      hoveredRef.current = true;
      document.body.style.cursor = 'pointer';
      if (textRef.current?.material) {
        textRef.current.material.color.set(isSelected ? '#ffffff' : '#111111');
      }
    };

    const handleOut = () => {
      hoveredRef.current = false;
      document.body.style.cursor = 'auto';
      if (textRef.current?.material) {
        textRef.current.material.color.set('#ffffff');
      }
    };

    const handleClick = (e) => {
      e.stopPropagation();
      if (onSelect) onSelect(properties);
    };

    useFrame(({ camera }) => {
      const root = rootRef.current;
      if (!root) return;

      root.getWorldPosition(_wpWorldPos);
      const dist = camera.position.distanceTo(_wpWorldPos);

      // Far-distance visibility & smooth fade-out (selected WP never fades out).
      if (!isSelected && dist > ANCHOR_CULL_M) {
        root.visible = false;
        return;
      }
      root.visible = true;

      const fade = isSelected
        ? 1
        : dist <= FADE_START_M
          ? 1
          : dist >= FADE_END_M
            ? 0
            : 1 - (dist - FADE_START_M) / (FADE_END_M - FADE_START_M);

      // 1. 3D anchor sphere at [0, 0, 0]
      const anchorR = THREE.MathUtils.clamp(
        dist * ANCHOR_DIST_FACTOR,
        ANCHOR_MIN_RADIUS,
        ANCHOR_MAX_RADIUS,
      );
      if (anchorRef.current) {
        anchorRef.current.visible = !isSelected;
        anchorRef.current.scale.setScalar(anchorR);
      }

      // 2. Adaptive badge scale & vertical lift (lifted above Ghost Drone when selected)
      const badgeVisible = (!hideLabel || isSelected) && fade > 0.02;
      if (badgeGroupRef.current) {
        badgeGroupRef.current.visible = badgeVisible;
        if (badgeVisible) {
          const baseR = THREE.MathUtils.clamp(
            dist * BADGE_DIST_FACTOR,
            isSelected ? 0.11 : BADGE_MIN_RADIUS,
            BADGE_MAX_RADIUS,
          );
          const badgeR = isSelected ? baseR * 1.22 : baseR;
          const liftY = isSelected ? 1.35 + badgeR * 1.15 : anchorR + badgeR * 1.25;

          badgeGroupRef.current.position.y = liftY;
          badgeGroupRef.current.scale.setScalar(badgeR);

          if (stemRef.current) {
            stemRef.current.visible = !isSelected;
            stemRef.current.scale.y = Math.max(0.01, liftY - badgeR * 0.9);
          }
          if (badgeFillMatRef.current) {
            badgeFillMatRef.current.opacity = fade * (isSelected ? 1 : 0.94);
          }
          if (ringMatRef.current) {
            ringMatRef.current.opacity = fade;
          }
          if (textRef.current?.material) {
            textRef.current.material.opacity = fade;
            textRef.current.material.transparent = fade < 0.99;
          }
        }
      } else if (stemRef.current) {
        stemRef.current.visible = false;
      }

      // 3. Unselected mini yaw/gimbal ticks scale cleanly with distance
      if (ticksGroupRef.current) {
        const ticksVisible = !isSelected && fade > 0.15;
        ticksGroupRef.current.visible = ticksVisible;
        if (ticksVisible) {
          const tickLen = THREE.MathUtils.clamp(
            dist * TICK_DIST_FACTOR,
            TICK_MIN_LEN,
            TICK_MAX_LEN,
          );
          ticksGroupRef.current.scale.setScalar(tickLen);
        }
      }
    });

    return (
      <group ref={rootRef} position={position}>
        {/* Exact 3D path vertex anchor */}
        <mesh
          ref={anchorRef}
          geometry={SHARED_ANCHOR_SPHERE}
          onPointerOver={handleOver}
          onPointerOut={handleOut}
          onClick={handleClick}
        >
          <meshStandardMaterial color={color} roughness={0.4} metalness={0.1} />
        </mesh>

        {/* Thin connector stem from vertex to floating badge */}
        <group ref={stemRef}>
          <Line points={stemPoints} color={color} lineWidth={1.2} transparent opacity={0.55} />
        </group>

        {/* Distance-clamped numbered Billboard badge */}
        <Billboard ref={badgeGroupRef} position={[0, 0.4, 0]}>
          {(isSelected || hasMediaAction) && (
            <mesh
              geometry={isSelected ? SHARED_SELECTED_RING : SHARED_ACTION_RING}
              position={[0, 0, -0.01]}
            >
              <meshBasicMaterial
                ref={ringMatRef}
                color={isSelected ? '#ffffff' : '#fff8e1'}
                transparent
                toneMapped={false}
              />
            </mesh>
          )}
          <mesh
            geometry={SHARED_BADGE_CIRCLE}
            onPointerOver={handleOver}
            onPointerOut={handleOut}
            onClick={handleClick}
          >
            <meshBasicMaterial ref={badgeFillMatRef} color={color} transparent toneMapped={false} />
          </mesh>
          <Text
            ref={textRef}
            position={[0, 0, 0.04]}
            color="#ffffff"
            onPointerOver={handleOver}
            onPointerOut={handleOut}
            onClick={handleClick}
            {...WORD_FONT_PROPS}
          >
            {properties.id ?? 0}
          </Text>
        </Billboard>

        {/* Unselected orientation arrows (yaw + gimbal pitch) */}
        {(showYawTick || showGimbalTick) && (
          <group ref={ticksGroupRef} rotation={[0, (-(properties.yaw ?? 0) * Math.PI) / 180, 0]}>
            {showYawTick && (
              <>
                <Line points={UNIT_FORWARD_LINE} color={color} lineWidth={2} />
                <mesh geometry={SHARED_ARROW_CONE} position={[0, 0, -1]}>
                  <meshStandardMaterial color={color} />
                </mesh>
              </>
            )}
            {showGimbalTick && (
              <group rotation={[(properties.gimbal_pitch * Math.PI) / 180, 0, 0]}>
                <Line points={UNIT_FORWARD_LINE} color={GIMBAL_COLOR} lineWidth={2} />
                <mesh geometry={SHARED_ARROW_CONE} position={[0, 0, -1]} scale={0.75}>
                  <meshBasicMaterial color={GIMBAL_COLOR} toneMapped={false} />
                </mesh>
              </group>
            )}
          </group>
        )}
      </group>
    );
  },
);

export default NumberedSphere;
