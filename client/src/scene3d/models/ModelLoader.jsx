import { useEffect, useState } from 'react';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader';

// Definir la ruta base para los modelos
const BASE_PATH = window.location.origin;

const modelPaths = {
  base1: `${BASE_PATH}/models/base.glb`,
  base: `${BASE_PATH}/models/LandingPad.glb`,
  drone2: `${BASE_PATH}/models/DroneLVL2A.glb`,
  // A device that reaches the client with no model3d (the server always resolves one): the M300's, which lives in its device model's folder.
  default: `${BASE_PATH}/api/device-models/dji_M300/model`,
};

/**
 * Registers 3D model paths from the custom element type catalog.
 * Call once on app init (after preloadImages).
 */
const loadCustomModelPaths = async () => {
  try {
    const res = await fetch('/api/markers/types');
    if (!res.ok) return;
    const types = await res.json();
    for (const t of types) {
      if (t.model3d) modelPaths[t.id] = t.model3d;
    }
  } catch {
    // server unavailable — skip
  }
};

// Cache para modelos ya cargados
const modelCache = new Map();
const loadingQueue = new Map();

const geometry = new THREE.BoxGeometry(2, 2, 2);
const material = new THREE.MeshStandardMaterial({ color: 0xff0000 }); // Color inicial
const redCube = new THREE.Mesh(geometry, material);
const defaultModel = new THREE.Group();
defaultModel.add(redCube);
modelCache.set('default', { scene: defaultModel });

// `key` is a modelPaths key: a device's `platform.model3d` (from its device model, see
// config/devices/device_models/ on the server), an element type or 'base'. Unknown → the red cube.
export const modelKey = (key) => (Object.hasOwn(modelPaths, key ?? '') ? key : 'default');

// A device's `platform.model3d` is already resolved by the server: a URL (`/api/device-models/<model>/model`, the
// file in its model's folder; the generic's when it has none).
export const getModelPath = (key) => {
  if (typeof key === 'string' && key.startsWith('/')) return key;
  return modelPaths[modelKey(key)];
};

const getModel = async (type) => {
  if (!type) return;

  // If path not registered yet, try fetching from catalog
  if (!modelPaths[type]) {
    try {
      await loadCustomModelPaths();
    } catch {
      // server unavailable — skip
    }
  }

  // Fall back to default if type has no 3D model
  const resolvedType = modelPaths[type] ? type : 'default';

  if (modelCache.has(resolvedType)) {
    return modelCache.get(resolvedType);
  }
  if (loadingQueue.has(resolvedType)) return await loadingQueue.get(resolvedType);

  const loader = new GLTFLoader();
  const modelPath = modelPaths[resolvedType];

  const loadPromise = new Promise((resolve, reject) => {
    loader.load(
      modelPath,
      (gltf) => {
        gltf.scene.traverse((child) => {
          if (child.isMesh) {
            child.castShadow = true;
            child.receiveShadow = true;
          }
        });
        modelCache.set(resolvedType, gltf);
        loadingQueue.delete(resolvedType);
        resolve(gltf);
      },
      undefined,
      (error) => {
        console.error(`Error cargando modelo "${resolvedType}":`, error);
        loadingQueue.delete(resolvedType);
        reject(error);
      },
    );
  });
  loadingQueue.set(resolvedType, loadPromise);
  return await loadPromise;
};

export const invalidateModelCache = (type) => {
  if (type == null) return;
  modelCache.delete(type);
  modelCache.delete(String(type));
  loadingQueue.delete(type);
  loadingQueue.delete(String(type));
  delete modelPaths[type];
};

export const useModelLoader = (type, reloadKey = 0) => {
  //const { getModel } = useContext(ModelContext);
  const [model, setModel] = useState(null);
  const [error, setError] = useState(null);

  useEffect(() => {
    if (!type) {
      setModel(null);
      return;
    }
    let cancelled = false;
    const load = async () => {
      try {
        const gltf = await getModel(type);
        if (cancelled) return;
        setModel(gltf);
        setError(null);
      } catch (err) {
        if (cancelled) return;
        setError(err);
        setModel(modelCache.get('default'));
      }
    };
    load();
    return () => {
      cancelled = true;
    };
  }, [type, reloadKey]);

  return { model, error };
};

export default useModelLoader;
