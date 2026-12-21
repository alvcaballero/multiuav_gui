import * as THREE from 'three';

let installed = false;

/** Shared world-space XZ center for the radial fog (updated in place by the active ground). */
export const radialFogCenter = { x: 0, y: 0, z: 0 };

/**
 * Replaces Three.js' view-depth fog with a radial XZ fog around `radialFogCenter`,
 * so the map dissolves smoothly in a circle around the loaded tile area regardless
 * of camera angle. Based on Three-geo-play's demo/src/atmosphere.js.
 *
 * Safe to call multiple times; must run before materials compile.
 */
export function installRadialFog() {
  if (installed) return;
  installed = true;

  for (const shader of Object.values(THREE.ShaderLib)) {
    if (shader.uniforms?.fogColor) {
      shader.uniforms.fogCenter = { value: radialFogCenter };
    }
  }
  THREE.UniformsLib.fog.fogCenter = { value: radialFogCenter };

  THREE.ShaderChunk.fog_pars_vertex = /* glsl */ `
#ifdef USE_FOG
  varying vec3 vFogWorldPosition;
#endif`;

  THREE.ShaderChunk.fog_vertex = /* glsl */ `
#ifdef USE_FOG
  vFogWorldPosition = cameraPosition + transpose( mat3( viewMatrix ) ) * mvPosition.xyz;
#endif`;

  THREE.ShaderChunk.fog_pars_fragment = /* glsl */ `
#ifdef USE_FOG
  uniform vec3 fogColor;
  uniform vec3 fogCenter;
  uniform float fogNear;
  uniform float fogFar;
  varying vec3 vFogWorldPosition;
#endif`;

  THREE.ShaderChunk.fog_fragment = /* glsl */ `
#ifdef USE_FOG
  float fogDistance = length( vFogWorldPosition.xz - fogCenter.xz );
  float fogFactor   = smoothstep( fogNear, fogFar, fogDistance );
  gl_FragColor.rgb  = mix( gl_FragColor.rgb, fogColor, fogFactor );
#endif`;
}
