import { useEffect, useMemo, useRef, useState } from 'react';
import { useSelector } from 'react-redux';
import { useFrame, useThree } from '@react-three/fiber';
import { Sky } from '@react-three/drei';
import * as THREE from 'three';
import { getSunPosition, sunAnglesToDirection } from './sunPosition';

const DEFAULT_AZIMUTH = 235;
const DEFAULT_ELEVATION = 40;
const SUN_UPDATE_INTERVAL_MS = 60_000;

const UP = new THREE.Vector3(0, 1, 0);
const ZERO = new THREE.Vector3(0, 0, 0);
const DAY_SUN_COLOR = new THREE.Color('#fff2df');
const GOLDEN_SUN_COLOR = new THREE.Color('#ff9d54');
const NIGHT_MOON_COLOR = new THREE.Color('#8ba8d6');
const DAY_FOG_COLOR = new THREE.Color('#cce0f0');
const TWILIGHT_FOG_COLOR = new THREE.Color('#d8b89c');
const NIGHT_FOG_COLOR = new THREE.Color('#162033');
const UNDERWATER_FOG_COLOR = new THREE.Color('#0a3b57');

function computeLightingMood(elevation) {
  if (elevation >= 12) {
    return {
      sunColor: DAY_SUN_COLOR,
      sunIntensity: 2.4,
      ambientIntensity: 0.3,
      hemiSky: '#c8dff8',
      hemiGround: '#7a8a78',
      hemiIntensity: 1.0,
      fogColor: DAY_FOG_COLOR,
      isNight: false,
    };
  }
  if (elevation > -4) {
    const t = THREE.MathUtils.clamp((elevation + 4) / 16, 0, 1); // 0 at -4°, 1 at 12°
    const sunColor = GOLDEN_SUN_COLOR.clone().lerp(DAY_SUN_COLOR, t);
    const fogColor =
      t < 0.5
        ? NIGHT_FOG_COLOR.clone().lerp(TWILIGHT_FOG_COLOR, t * 2)
        : TWILIGHT_FOG_COLOR.clone().lerp(DAY_FOG_COLOR, (t - 0.5) * 2);
    return {
      sunColor,
      sunIntensity: THREE.MathUtils.lerp(0.5, 2.4, t),
      ambientIntensity: THREE.MathUtils.lerp(0.25, 0.3, t),
      hemiSky: t > 0.4 ? '#d8c4b8' : '#3a4a68',
      hemiGround: t > 0.4 ? '#6e6a60' : '#1e2430',
      hemiIntensity: THREE.MathUtils.lerp(0.55, 1.0, t),
      fogColor,
      isNight: elevation < 0,
    };
  }
  return {
    sunColor: NIGHT_MOON_COLOR,
    sunIntensity: 0.55,
    ambientIntensity: 0.25,
    hemiSky: '#243554',
    hemiGround: '#18202c',
    hemiIntensity: 0.55,
    fogColor: NIGHT_FOG_COLOR,
    isNight: true,
  };
}

/**
 * Dynamic Sky + Directional Sun with texel-snapped shadow camera following the orbit target.
 * When `realTimeSun` is enabled, updates solar azimuth & elevation every minute from `scene3d.origin`.
 */
const SunLighting = ({ controlsRef, realTimeSun = true, shadowsEnabled = true }) => {
  const { scene, camera, gl, invalidate } = useThree();
  const originLat = useSelector((state) => state.session.scene3d.origin?.lat);
  const originLng = useSelector((state) => state.session.scene3d.origin?.lng);

  const [now, setNow] = useState(() => new Date());

  useEffect(() => {
    if (!realTimeSun) return undefined;
    setNow(new Date());
    const id = setInterval(() => setNow(new Date()), SUN_UPDATE_INTERVAL_MS);
    return () => clearInterval(id);
  }, [realTimeSun]);

  const { azimuth, elevation } = useMemo(() => {
    if (!realTimeSun || originLat == null || originLng == null) {
      return { azimuth: DEFAULT_AZIMUTH, elevation: DEFAULT_ELEVATION };
    }
    return getSunPosition(originLat, originLng, now);
  }, [realTimeSun, originLat, originLng, now]);

  const mood = useMemo(() => computeLightingMood(elevation), [elevation]);
  const sunDir = useMemo(() => sunAnglesToDirection(azimuth, elevation), [azimuth, elevation]);
  const shadowMapSize = useMemo(
    () => (Math.min(window.screen.width, window.screen.height) < 700 ? 2048 : 4096),
    [],
  );

  // Direction used for the directional light (at night, keep a gentle high moonlight angle
  // so buildings & drones remain clearly illuminated from above instead of from under the floor).
  const lightDir = useMemo(() => {
    if (elevation >= 4) return sunDir;
    return sunAnglesToDirection((azimuth + 180) % 360, 35);
  }, [azimuth, elevation, sunDir]);

  const sunRef = useRef(null);
  const wasSubmergedRef = useRef(false);
  const targetObj = useMemo(() => new THREE.Object3D(), []);
  const scratch = useMemo(
    () => ({
      dir: new THREE.Vector3(),
      right: new THREE.Vector3(),
      up: new THREE.Vector3(),
      focus: new THREE.Vector3(),
    }),
    [],
  );

  // Sync renderer shadow map state & fog color
  useEffect(() => {
    gl.shadowMap.enabled = shadowsEnabled;
    gl.shadowMap.type = THREE.PCFShadowMap;
    gl.shadowMap.needsUpdate = true;
    invalidate();
  }, [gl, shadowsEnabled, invalidate]);

  useEffect(() => {
    if (scene.fog && !wasSubmergedRef.current) {
      scene.fog.color.copy(mood.fogColor);
    }
    invalidate();
  }, [scene, mood.fogColor, invalidate]);

  useFrame(() => {
    // Switch fog/background to deep underwater blue whenever the camera dives below y = 0.
    const isSubmerged = camera.position.y < 0;
    if (isSubmerged !== wasSubmergedRef.current) {
      wasSubmergedRef.current = isSubmerged;
      if (scene.fog) {
        scene.fog.color.copy(isSubmerged ? UNDERWATER_FOG_COLOR : mood.fogColor);
      }
      scene.background = isSubmerged ? UNDERWATER_FOG_COLOR : null;
    }

    const sun = sunRef.current;
    if (!sun) return;

    const target = controlsRef?.current?.target ?? ZERO;
    const distance = camera.position.distanceTo(target);
    const area = THREE.MathUtils.clamp(distance * 1.2, 30, 1200);
    const half = 2 ** (Math.ceil(Math.log2(area) * 2) / 2);
    const texel = (2 * half) / shadowMapSize;

    const { dir, right, up, focus } = scratch;
    dir.set(lightDir.x, lightDir.y, lightDir.z).normalize();

    // Snap focus to shadow-map texels so shadow edges never shimmer while moving.
    right.crossVectors(dir, UP).normalize();
    up.crossVectors(right, dir).normalize();
    const x = target.dot(right);
    const y = target.dot(up);
    focus
      .copy(target)
      .addScaledVector(right, Math.round(x / texel) * texel - x)
      .addScaledVector(up, Math.round(y / texel) * texel - y);

    targetObj.position.copy(focus);
    sun.position.copy(focus).addScaledVector(dir, half * 3);
    targetObj.updateMatrixWorld();

    const shadowCam = sun.shadow.camera;
    if (shadowCam.right !== half) {
      shadowCam.left = -half;
      shadowCam.right = half;
      shadowCam.top = half;
      shadowCam.bottom = -half;
      shadowCam.near = half * 0.5;
      shadowCam.far = half * 6;
      shadowCam.updateProjectionMatrix();
      sun.shadow.normalBias = texel * 1.5;
    }
  });

  const castShadow = shadowsEnabled && elevation >= 2;

  return (
    <>
      <Sky
        renderOrder={-10000}
        sunPosition={[sunDir.x * 100, sunDir.y * 100, sunDir.z * 100]}
        rayleigh={mood.isNight ? 0.1 : 0.8}
        turbidity={mood.isNight ? 10 : 8}
      />
      <ambientLight intensity={mood.ambientIntensity} />
      <hemisphereLight args={[mood.hemiSky, mood.hemiGround, mood.hemiIntensity]} />
      <primitive object={targetObj} />
      <directionalLight
        ref={sunRef}
        target={targetObj}
        color={mood.sunColor}
        intensity={mood.sunIntensity}
        castShadow={castShadow}
        shadow-mapSize-width={shadowMapSize}
        shadow-mapSize-height={shadowMapSize}
        shadow-bias={-0.0003}
      />
    </>
  );
};

export default SunLighting;
