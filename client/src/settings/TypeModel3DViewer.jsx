import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import {
  Box,
  Button,
  ButtonGroup,
  Checkbox,
  CircularProgress,
  FormControlLabel,
  Tooltip,
  Typography,
} from '@mui/material';
import RefreshIcon from '@mui/icons-material/Refresh';
import UploadFileIcon from '@mui/icons-material/UploadFile';
import CenterFocusStrongIcon from '@mui/icons-material/CenterFocusStrong';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { Html, OrbitControls } from '@react-three/drei';
import useModelLoader from '../scene3d/models/ModelLoader.jsx';
import DefinitionModelTree from '../scene3d/models/DefinitionModelTree.jsx';
import GeometryWireframe, { FALLBACK_GEOMETRY } from '../scene3d/models/GeometryWireframe.jsx';
import { applyJoints, missingJointNodes } from '../scene3d/models/applyJoints.js';
import ItemParametersFields from '../common/components/ItemParametersFields.jsx';

// Camera directions from bounding-box center toward camera position.
// Three.js axes: +X = East / INSEM +x (asset front in rest pose), +Y = Up, -Z = North / INSEM +y.
const CAMERA_PRESETS = {
  // Slight 3/4 frontal view (~24 deg azimuth off +X, ~13 deg elevation above center) to show front + depth
  '3d': new THREE.Vector3(1, 0.25, 0.45).normalize(),
  // Pure front elevation looking straight at +X face
  front: new THREE.Vector3(1, 0, 0),
  // Plan / top-down view (+Y) with tiny +Z offset so -Z (North) stays up without OrbitControls gimbal lock
  top: new THREE.Vector3(0, 1, 0.001).normalize(),
};

const CAMERA_ANIM_DURATION = 0.26; // seconds
const FIT_MARGIN = 1.25;

const computeNiceStep = (rawValue) => {
  const safe = Math.max(1, rawValue);
  const exp = 10 ** Math.floor(Math.log10(safe));
  const frac = safe / exp;
  if (frac <= 1.5) return 1 * exp;
  if (frac <= 3.5) return 2 * exp;
  if (frac <= 7.5) return 5 * exp;
  return 10 * exp;
};

const estimateGeometryMaxDim = (geometry) => {
  const dims = geometry?.dimensions || FALLBACK_GEOMETRY.dimensions;
  const height = dims.height ?? FALLBACK_GEOMETRY.dimensions.height;
  const span =
    geometry?.geometry_type === 'rectangle'
      ? Math.max(dims.width ?? 4, dims.length ?? 4)
      : (dims.radius ?? FALLBACK_GEOMETRY.dimensions.radius) * 2;
  return Math.max(height, span, 5);
};

const buildFallbackBox = (geometry) => {
  const dims = geometry?.dimensions || FALLBACK_GEOMETRY.dimensions;
  const height = Math.max(dims.height ?? FALLBACK_GEOMETRY.dimensions.height, 1);
  const halfX =
    geometry?.geometry_type === 'rectangle'
      ? Math.max((dims.width ?? 4) / 2, 0.5)
      : Math.max(dims.radius ?? FALLBACK_GEOMETRY.dimensions.radius, 0.5);
  const halfZ =
    geometry?.geometry_type === 'rectangle'
      ? Math.max((dims.length ?? 4) / 2, 0.5)
      : Math.max(dims.radius ?? FALLBACK_GEOMETRY.dimensions.radius, 0.5);
  return new THREE.Box3(
    new THREE.Vector3(-halfX, 0, -halfZ),
    new THREE.Vector3(halfX, height, halfZ),
  );
};

const SceneReferences = ({ maxDim = 15 }) => {
  const axisLength = Math.max(5, computeNiceStep(maxDim * 0.3));
  const gridSize = axisLength * 4;

  return (
    <group>
      <gridHelper key={`grid-${gridSize}`} args={[gridSize, 20, '#64748b', '#cbd5e1']} />
      <axesHelper key={`axes-${axisLength}`} args={[axisLength]} />
      <mesh renderOrder={1}>
        <sphereGeometry args={[Math.max(0.06, axisLength * 0.012), 16, 16]} />
        <meshBasicMaterial color="#334155" depthTest={false} depthWrite={false} />
      </mesh>
      {[
        { label: 'X', position: [axisLength, 0, 0], color: '#dc2626' },
        { label: 'Y', position: [0, axisLength, 0], color: '#15803d' },
        { label: 'Z', position: [0, 0, axisLength], color: '#2563eb' },
        { label: '(0, 0, 0)', position: [0, 0, 0], color: '#334155' },
      ].map(({ label, position, color }) => (
        <Html key={label} position={position} style={{ pointerEvents: 'none' }}>
          <span
            style={{
              color,
              background: 'rgba(255, 255, 255, 0.85)',
              borderRadius: 3,
              padding: '2px 4px',
              fontSize: 12,
              fontWeight: 600,
              whiteSpace: 'nowrap',
            }}
          >
            {label}
          </span>
        </Html>
      ))}
    </group>
  );
};

// The GLB posed with the same resolved joints as the YAML wireframe, so both
// move together with the preview parameters (see applyJoints.js).
const GlbModel = ({ gltf, links }) => {
  const clone = useMemo(() => (gltf ? gltf.scene.clone() : null), [gltf]);

  if (!clone) return null;
  if (links) applyJoints(clone, links);
  return <primitive object={clone} />;
};

/**
 * Deterministic camera framer & preset controller.
 * Replaces @react-three/drei's `<Bounds fit observe>`, which derived its viewing ray
 * from `initialCameraPos - center` and placed the camera underground looking up
 * whenever an asset's center height exceeded the initial camera Y.
 */
const CameraController = ({
  subjectRef,
  controlsRef,
  fallbackGeometry,
  cameraCommand,
  onMeasuredScale,
}) => {
  const { camera, size, invalidate } = useThree();
  const animRef = useRef(null);
  const lastAppliedSeqRef = useRef(0);
  const hasSize = size.width > 0 && size.height > 0;

  // Cancel any in-flight preset transition if the user grabs OrbitControls.
  useEffect(() => {
    const controls = controlsRef.current;
    if (!controls) return undefined;
    const cancelAnim = () => {
      animRef.current = null;
    };
    controls.addEventListener('start', cancelAnim);
    return () => controls.removeEventListener('start', cancelAnim);
  }, [controlsRef]);

  useEffect(() => {
    if (!cameraCommand || cameraCommand.seq === 0 || !hasSize) return;
    if (lastAppliedSeqRef.current === cameraCommand.seq) return;
    const controls = controlsRef.current;
    if (!controls) return;
    lastAppliedSeqRef.current = cameraCommand.seq;

    const box = new THREE.Box3();
    if (subjectRef.current) {
      subjectRef.current.updateWorldMatrix(true, true);
      box.setFromObject(subjectRef.current);
    }
    if (box.isEmpty()) {
      box.copy(buildFallbackBox(fallbackGeometry));
    }

    const boxSize = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());
    const maxDim = Math.max(boxSize.x, boxSize.y, boxSize.z, 1);
    onMeasuredScale?.(maxDim);

    const aspect = size.width / size.height;
    const vFovRad = THREE.MathUtils.degToRad(camera.fov);
    const fitHeightDistance = maxDim / (2 * Math.tan(vFovRad / 2));
    const fitWidthDistance = fitHeightDistance / Math.max(aspect, 0.25);
    const distance = FIT_MARGIN * Math.max(fitHeightDistance, fitWidthDistance);

    let direction;
    if (cameraCommand.preset === 'fit') {
      const currentOffset = camera.position.clone().sub(controls.target);
      direction =
        currentOffset.lengthSq() > 1e-6 ? currentOffset.normalize() : CAMERA_PRESETS['3d'].clone();
    } else {
      direction = (CAMERA_PRESETS[cameraCommand.preset] || CAMERA_PRESETS['3d']).clone();
    }

    const goalPos = center.clone().addScaledVector(direction, distance);
    const goalTarget = center.clone();

    camera.near = Math.max(0.05, distance / 250);
    camera.far = Math.max(1000, distance * 50);
    camera.up.set(0, 1, 0);
    camera.updateProjectionMatrix();

    controls.minDistance = Math.max(0.2, distance * 0.04);
    controls.maxDistance = distance * 15;

    if (!cameraCommand.animate) {
      animRef.current = null;
      camera.position.copy(goalPos);
      controls.target.copy(goalTarget);
      controls.update();
      invalidate();
      return;
    }

    animRef.current = {
      elapsed: 0,
      fromPos: camera.position.clone(),
      toPos: goalPos,
      fromTarget: controls.target.clone(),
      toTarget: goalTarget,
    };
    invalidate();
  }, [
    cameraCommand,
    camera,
    controlsRef,
    fallbackGeometry,
    hasSize,
    invalidate,
    onMeasuredScale,
    size.height,
    size.width,
    subjectRef,
  ]);

  useFrame((_, delta) => {
    const anim = animRef.current;
    const controls = controlsRef.current;
    if (!anim || !controls) return;

    anim.elapsed += Math.min(delta, 0.05);
    const t = Math.min(1, anim.elapsed / CAMERA_ANIM_DURATION);
    const ease = 1 - (1 - t) ** 3;

    camera.position.lerpVectors(anim.fromPos, anim.toPos, ease);
    controls.target.lerpVectors(anim.fromTarget, anim.toTarget, ease);
    controls.update();
    invalidate();

    if (t >= 1) {
      animRef.current = null;
    }
  });

  return null;
};

/**
 * Unified 3D Studio viewer for an ElementType:
 * - Single persistent WebGL `<Canvas>` showing the uploaded GLB, the resolved
 *   `definition.yaml` wireframe, the Default Geometry bounding volume, and scaled axes/grid.
 * - Starts in a slight 3/4 front view above the horizon (never underground) with
 *   quick camera buttons (Front / 3D / Top / Fit).
 * - Evaluates YAML on initial load and external Modeler AI proposals, plus a manual
 *   Update YAML button when editing YAML text.
 */
const TypeModel3DViewer = ({
  item,
  isNew = false,
  yamlContent = '',
  compareTrigger = 0,
  modelVersion = 0,
  onUploadModel,
}) => {
  const [yamlModel, setYamlModel] = useState(null);
  const [lastEvaluatedYaml, setLastEvaluatedYaml] = useState('');
  const [status, setStatus] = useState('idle'); // idle | loading | error
  const [error, setError] = useState(null);
  const [visibleLayers, setVisibleLayers] = useState({
    glb: true,
    yaml: true,
    geometry: true,
    axes: true,
  });
  const [previewParameters, setPreviewParameters] = useState({});
  const [referenceScale, setReferenceScale] = useState(() =>
    estimateGeometryMaxDim(item?.attributes?.geometry),
  );
  const [cameraCommand, setCameraCommand] = useState({ seq: 0, preset: '3d', animate: false });

  const subjectRef = useRef(null);
  const controlsRef = useRef(null);
  const requestSequenceRef = useRef(0);
  const framedStateRef = useRef({
    typeKey: null,
    framedGlbVersion: -1,
    framedInitialYaml: false,
  });

  const hasGlb = Boolean(item?.model3d);
  const hasGeometry = Boolean(item?.attributes?.geometry);
  const trimmedYaml = yamlContent?.trim() || '';
  const canEvaluateYaml = !isNew && item?.id != null && trimmedYaml.length > 0;
  const isYamlStale = canEvaluateYaml && yamlContent !== lastEvaluatedYaml;
  const modelFileName = item?.model3d ? item.model3d.split('/').pop() : null;

  const { model: gltf } = useModelLoader(hasGlb ? item.id : null, modelVersion);
  const unarticulatedLinks =
    yamlModel && gltf ? missingJointNodes(gltf.scene, yamlModel.links) : [];

  const numericParameterDefs = useMemo(
    () => (item?.attributes?.parameterDefs || []).filter((def) => def.dataType === 'number'),
    [item?.attributes?.parameterDefs],
  );
  const defaultPreviewParameters = useMemo(
    () =>
      Object.fromEntries(
        numericParameterDefs
          .filter((def) => typeof def.default === 'number' && Number.isFinite(def.default))
          .map((def) => [def.key, def.default]),
      ),
    [numericParameterDefs],
  );
  const numericParameterKeys = useMemo(
    () => new Set(numericParameterDefs.map((def) => def.key)),
    [numericParameterDefs],
  );
  const currentPreviewParameters = Object.fromEntries(
    Object.entries(previewParameters).filter(([key]) => numericParameterKeys.has(key)),
  );
  const effectivePreviewParameters = { ...defaultPreviewParameters, ...currentPreviewParameters };

  const triggerCamera = useCallback((preset, animate = true) => {
    setCameraCommand((prev) => ({ seq: prev.seq + 1, preset, animate }));
  }, []);

  const evaluateYaml = async (contentToEvaluate, overrides = effectivePreviewParameters) => {
    if (isNew || item?.id == null || !contentToEvaluate?.trim()) return;
    const requestId = ++requestSequenceRef.current;
    setStatus('loading');
    setError(null);
    try {
      const response = await fetch(`/api/markers/types/${item.id}/definition/model`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ content: contentToEvaluate, overrides }),
      });
      const data = await response.json();
      if (requestId !== requestSequenceRef.current) return;
      if (!response.ok) {
        setError(data);
        setYamlModel(null);
        setStatus('error');
        return;
      }
      setYamlModel(data);
      setLastEvaluatedYaml(contentToEvaluate);
      setStatus('idle');
    } catch (err) {
      if (requestId !== requestSequenceRef.current) return;
      setError({ error: err.message });
      setStatus('error');
    }
  };

  const handlePreviewParametersChange = (nextParameters) => {
    const currentParameters = Object.fromEntries(
      Object.entries(nextParameters).filter(([key]) => numericParameterKeys.has(key)),
    );
    setPreviewParameters(currentParameters);
    if (canEvaluateYaml) {
      evaluateYaml(yamlContent, { ...defaultPreviewParameters, ...currentParameters });
    }
  };

  // Reset per-type YAML & framing state when switching to a different ElementType
  const typeKey = isNew ? 'new' : String(item?.id ?? '');
  useEffect(() => {
    requestSequenceRef.current += 1;
    setYamlModel(null);
    setLastEvaluatedYaml('');
    setError(null);
    setStatus('idle');
    setPreviewParameters({});
    setReferenceScale(estimateGeometryMaxDim(item?.attributes?.geometry));
    framedStateRef.current = {
      typeKey,
      framedGlbVersion: -1,
      framedInitialYaml: false,
    };
    triggerCamera('3d', false);
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [typeKey]);

  // Re-frame automatically once when the GLB finishes loading (initial load or after Upload 3D)
  useEffect(() => {
    if (!hasGlb || !gltf) return;
    if (
      framedStateRef.current.typeKey === typeKey &&
      framedStateRef.current.framedGlbVersion === modelVersion
    ) {
      return;
    }
    framedStateRef.current.typeKey = typeKey;
    framedStateRef.current.framedGlbVersion = modelVersion;
    triggerCamera('3d', false);
  }, [gltf, hasGlb, modelVersion, triggerCamera, typeKey]);

  // If the type has NO GLB, re-frame once when the initial YAML model resolves so large YAML-only assets fit cleanly
  useEffect(() => {
    if (hasGlb || !yamlModel) return;
    if (framedStateRef.current.framedInitialYaml) return;
    framedStateRef.current.framedInitialYaml = true;
    triggerCamera('3d', false);
  }, [hasGlb, triggerCamera, yamlModel]);

  // Auto-evaluate YAML ONLY on initial definition fetch for this type (not on every keystroke)
  useEffect(() => {
    if (canEvaluateYaml && !lastEvaluatedYaml && status === 'idle' && !error) {
      evaluateYaml(yamlContent);
    }
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [canEvaluateYaml, typeKey]);

  // Auto-evaluate YAML when an external source (Modeler AI) explicitly pushes a proposal
  useEffect(() => {
    if (compareTrigger > 0 && canEvaluateYaml) {
      evaluateYaml(yamlContent);
    }
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [compareTrigger]);

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', height: '100%', minHeight: 0 }}>
      {/* Unified top toolbar: Camera presets + YAML refresh + Upload 3D */}
      <Box
        sx={{
          px: 1.5,
          py: 0.75,
          minHeight: 38,
          borderBottom: 1,
          borderColor: 'divider',
          display: 'flex',
          alignItems: 'center',
          gap: 1,
          flexWrap: 'wrap',
          flexShrink: 0,
        }}
      >
        <ButtonGroup
          size="small"
          variant="outlined"
          aria-label="Camera view presets"
          sx={{
            '& .MuiButton-root': {
              py: 0.25,
              px: 0.9,
              fontSize: '0.74rem',
              textTransform: 'none',
              minWidth: 0,
            },
          }}
        >
          <Tooltip title="Front view (+X)">
            <Button onClick={() => triggerCamera('front', true)}>Front</Button>
          </Tooltip>
          <Tooltip title="3/4 frontal 3D view">
            <Button onClick={() => triggerCamera('3d', true)}>3D</Button>
          </Tooltip>
          <Tooltip title="Top / plan view (+Y)">
            <Button onClick={() => triggerCamera('top', true)}>Top</Button>
          </Tooltip>
          <Tooltip title="Fit current view to visible bounds">
            <Button
              onClick={() => triggerCamera('fit', true)}
              startIcon={<CenterFocusStrongIcon sx={{ fontSize: '14px !important' }} />}
            >
              Fit
            </Button>
          </Tooltip>
        </ButtonGroup>

        <Tooltip
          title={
            isNew
              ? 'Save the element type first to evaluate YAML'
              : !trimmedYaml
                ? 'Write or load a YAML definition to render its wireframe'
                : 'Re-evaluate YAML definition in the 3D scene'
          }
        >
          <span>
            <Button
              size="small"
              variant={isYamlStale ? 'contained' : 'outlined'}
              color={isYamlStale ? 'primary' : 'inherit'}
              startIcon={
                status === 'loading' ? (
                  <CircularProgress size={13} color="inherit" />
                ) : (
                  <RefreshIcon fontSize="small" />
                )
              }
              onClick={() => evaluateYaml(yamlContent)}
              disabled={!canEvaluateYaml || status === 'loading'}
              sx={{ py: 0.25, textTransform: 'none', fontSize: '0.75rem' }}
            >
              Update YAML
            </Button>
          </span>
        </Tooltip>

        <Tooltip
          title={
            isNew
              ? 'Save the element type first to upload a 3D model'
              : 'Upload 3D model (.glb / .gltf)'
          }
        >
          <span>
            <Button
              component="label"
              size="small"
              variant="outlined"
              disabled={isNew}
              startIcon={<UploadFileIcon fontSize="small" />}
              sx={{ py: 0.25, textTransform: 'none', fontSize: '0.75rem' }}
            >
              Upload 3D
              <input
                hidden
                type="file"
                accept=".glb,.gltf"
                onChange={(event) => {
                  const file = event.target.files?.[0];
                  if (file) onUploadModel?.(file);
                  event.target.value = '';
                }}
              />
            </Button>
          </span>
        </Tooltip>

        {modelFileName && (
          <Tooltip title={item.model3d}>
            <Typography
              variant="caption"
              color="text.secondary"
              noWrap
              sx={{ fontFamily: 'monospace', maxWidth: 150, ml: 'auto' }}
            >
              {modelFileName}
            </Typography>
          </Tooltip>
        )}
      </Box>

      {/* Main viewer body */}
      <Box
        sx={{
          flex: 1,
          minHeight: 0,
          p: 1.25,
          display: 'flex',
          flexDirection: 'column',
          gap: 1,
          overflow: 'hidden',
        }}
      >
        {/* Layer toggles */}
        <Box
          sx={{
            display: 'flex',
            alignItems: 'center',
            flexWrap: 'wrap',
            columnGap: 1.5,
            rowGap: 0.25,
            flexShrink: 0,
          }}
        >
          <FormControlLabel
            sx={{ m: 0 }}
            control={
              <Checkbox
                size="small"
                sx={{ p: 0.35 }}
                checked={hasGlb && visibleLayers.glb}
                disabled={!hasGlb}
                onChange={(event) =>
                  setVisibleLayers((current) => ({ ...current, glb: event.target.checked }))
                }
              />
            }
            label={
              <Typography variant="caption" color={hasGlb ? 'text.primary' : 'text.disabled'}>
                GLB model
              </Typography>
            }
          />
          <FormControlLabel
            sx={{ m: 0 }}
            control={
              <Checkbox
                size="small"
                sx={{ p: 0.35 }}
                checked={Boolean(yamlModel) && visibleLayers.yaml}
                disabled={!yamlModel}
                onChange={(event) =>
                  setVisibleLayers((current) => ({ ...current, yaml: event.target.checked }))
                }
              />
            }
            label={
              <Typography variant="caption" color={yamlModel ? 'text.primary' : 'text.disabled'}>
                YAML wireframe (orange)
              </Typography>
            }
          />
          <FormControlLabel
            sx={{ m: 0 }}
            control={
              <Checkbox
                size="small"
                sx={{ p: 0.35 }}
                checked={hasGeometry && visibleLayers.geometry}
                disabled={!hasGeometry}
                onChange={(event) =>
                  setVisibleLayers((current) => ({ ...current, geometry: event.target.checked }))
                }
              />
            }
            label={
              <Typography variant="caption" color={hasGeometry ? 'text.primary' : 'text.disabled'}>
                Default geometry (blue)
              </Typography>
            }
          />
          <FormControlLabel
            sx={{ m: 0 }}
            control={
              <Checkbox
                size="small"
                sx={{ p: 0.35 }}
                checked={visibleLayers.axes}
                onChange={(event) =>
                  setVisibleLayers((current) => ({ ...current, axes: event.target.checked }))
                }
              />
            }
            label={<Typography variant="caption">Axes &amp; grid</Typography>}
          />
        </Box>

        {error && (
          <Typography variant="caption" color="error.main" sx={{ flexShrink: 0 }}>
            {error.link ? `Error in "${error.link}"` : 'Error'}
            {error.expression ? ` (expression: ${error.expression})` : ''}: {error.error}
          </Typography>
        )}

        {hasGlb && unarticulatedLinks.length > 0 && (
          <Typography variant="caption" color="warning.main" sx={{ flexShrink: 0 }}>
            GLB has no node named after these articulated links: {unarticulatedLinks.join(', ')}.
          </Typography>
        )}

        {/* Single persistent 3D Canvas */}
        <Box
          sx={{
            position: 'relative',
            flex: 1,
            minHeight: 260,
            border: '1px solid',
            borderColor: 'divider',
            borderRadius: 1,
            overflow: 'hidden',
            bgcolor: 'background.default',
          }}
        >
          <Canvas camera={{ fov: 40, position: [15, 8, 7] }}>
            <ambientLight intensity={0.65} />
            <hemisphereLight args={['#ffffff', '#94a3b8', 0.45]} />
            <directionalLight position={[5, 8, 5]} intensity={1.5} />
            <directionalLight position={[-5, 3, -5]} intensity={0.5} />

            {visibleLayers.axes && <SceneReferences maxDim={referenceScale} />}

            <group ref={subjectRef}>
              {hasGlb && visibleLayers.glb && gltf && (
                <GlbModel gltf={gltf} links={yamlModel?.links} />
              )}
              {yamlModel && visibleLayers.yaml && <DefinitionModelTree model={yamlModel} />}
              {hasGeometry && visibleLayers.geometry && (
                <GeometryWireframe geometry={item.attributes.geometry} color="#2563eb" />
              )}
            </group>

            <OrbitControls ref={controlsRef} makeDefault enableDamping dampingFactor={0.1} />
            <CameraController
              subjectRef={subjectRef}
              controlsRef={controlsRef}
              fallbackGeometry={item?.attributes?.geometry}
              cameraCommand={cameraCommand}
              onMeasuredScale={setReferenceScale}
            />
          </Canvas>

          {!hasGlb && !yamlModel && (
            <Box
              sx={{
                position: 'absolute',
                bottom: 8,
                left: 10,
                px: 1,
                py: 0.4,
                borderRadius: 1,
                bgcolor: 'background.paper',
                opacity: 0.88,
                border: '1px solid',
                borderColor: 'divider',
                pointerEvents: 'none',
              }}
            >
              <Typography variant="caption" color="text.secondary">
                No GLB or YAML model yet — showing Default Geometry wireframe.
              </Typography>
            </Box>
          )}
        </Box>

        {numericParameterDefs.length > 0 && yamlModel && (
          <Box
            sx={{
              border: '1px solid',
              borderColor: 'divider',
              borderRadius: 1,
              p: 1.25,
              flexShrink: 0,
              maxHeight: 160,
              overflowY: 'auto',
            }}
          >
            <ItemParametersFields
              parameterDefs={numericParameterDefs}
              attributes={effectivePreviewParameters}
              onChange={handlePreviewParametersChange}
              title="Preview parameters"
            />
          </Box>
        )}
      </Box>
    </Box>
  );
};

export default TypeModel3DViewer;
