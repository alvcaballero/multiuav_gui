import { useEffect, useMemo, useRef, useState } from 'react';
import {
  Box,
  Button,
  Checkbox,
  CircularProgress,
  FormControlLabel,
  Typography,
} from '@mui/material';
import RefreshIcon from '@mui/icons-material/Refresh';
import { Canvas } from '@react-three/fiber';
import { OrbitControls, Bounds, Html } from '@react-three/drei';
import useModelLoader from '../scene3d/models/ModelLoader.jsx';
import DefinitionModelTree from '../scene3d/models/DefinitionModelTree.jsx';
import GeometryWireframe from '../scene3d/models/GeometryWireframe.jsx';
import { applyJoints, missingJointNodes } from '../scene3d/models/applyJoints.js';
import ItemParametersFields from '../common/components/ItemParametersFields.jsx';

const SceneReferences = () => (
  <group>
    <gridHelper args={[20, 20, '#64748b', '#cbd5e1']} />
    <axesHelper args={[5]} />
    <mesh renderOrder={1}>
      <sphereGeometry args={[0.06, 16, 16]} />
      <meshBasicMaterial color="#334155" depthTest={false} depthWrite={false} />
    </mesh>
    {[
      { label: 'X', position: [5, 0, 0], color: '#dc2626' },
      { label: 'Y', position: [0, 5, 0], color: '#15803d' },
      { label: 'Z', position: [0, 0, 5], color: '#2563eb' },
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

// The GLB posed with the same resolved joints as the YAML wireframe, so both
// move together with the preview parameters (see applyJoints.js for the
// node-naming convention the GLB has to follow).
const GlbModel = ({ gltf, links }) => {
  const clone = useMemo(() => (gltf ? gltf.scene.clone() : null), [gltf]);

  if (!clone) return null;
  // Idempotent and cheap (a handful of nodes): safe to run on every render.
  applyJoints(clone, links);
  return <primitive object={clone} />;
};

// Both models share ONE <Bounds> and the same origin so the YAML-derived
// wireframe overlays the GLB. This makes scale, orientation, and coverage
// differences directly visible.
//
// Without a GLB (no `model3d` uploaded yet) there's nothing to share a frame
// with — just show the YAML-derived model on its own, fit to itself.
const CompareScene = ({ gltf, model, hasGlb, geometry, visibleLayers }) => (
  <Bounds fit clip observe margin={1.3}>
    {hasGlb && visibleLayers.glb && <GlbModel gltf={gltf} links={model.links} />}
    {visibleLayers.yaml && <DefinitionModelTree model={model} />}
    {geometry && visibleLayers.geometry && (
      <GeometryWireframe geometry={geometry} color="#2563eb" />
    )}
  </Bounds>
);

/**
 * "Comprobar YAML vs modelo 3D" — resolves the type's definition.yaml
 * (current editor content, saved or not) into a link tree server-side
 * (POST .../definition/model) and overlays it on the real GLB, at
 * matching relative scale, for a visual sanity check of whether they
 * coincide in shape/proportions. Not a numeric comparison (see the boolean-
 * subtraction volume check this is a first step towards) — this is "does it
 * look roughly right", nothing more.
 *
 * A `model3d` isn't required — without one this just shows the YAML-derived
 * model on its own, which is useful on its own (e.g. before anyone's
 * uploaded a GLB yet).
 */
const TypeYamlCompareViewer = ({ item, yamlContent, compareTrigger = 0 }) => {
  const [model, setModel] = useState(null);
  const [status, setStatus] = useState('idle'); // idle | loading | error
  const [error, setError] = useState(null);
  const [visibleLayers, setVisibleLayers] = useState({ glb: true, yaml: true, geometry: true });
  const [previewParameters, setPreviewParameters] = useState({});
  const requestSequenceRef = useRef(0);

  const hasGlb = Boolean(item?.model3d);
  const { model: gltf } = useModelLoader(hasGlb ? item.id : null);
  const unarticulatedLinks = model && gltf ? missingJointNodes(gltf.scene, model.links) : [];
  const canCompare = Boolean(yamlContent);
  const numericParameterDefs = useMemo(
    () => (item.attributes?.parameterDefs || []).filter((def) => def.dataType === 'number'),
    [item.attributes?.parameterDefs],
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

  const handleCompare = async (overrides = effectivePreviewParameters) => {
    const requestId = ++requestSequenceRef.current;
    setStatus('loading');
    setError(null);
    try {
      const response = await fetch(`/api/markers/types/${item.id}/definition/model`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ content: yamlContent, overrides }),
      });
      const data = await response.json();
      if (requestId !== requestSequenceRef.current) return;
      if (!response.ok) {
        setError(data);
        setModel(null);
        setStatus('error');
        return;
      }
      setModel(data);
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
    handleCompare({ ...defaultPreviewParameters, ...currentParameters });
  };

  // Auto-resolve when Compare mode opens with YAML or when an external YAML update arrives (e.g. from modeler)
  useEffect(() => {
    if (yamlContent && item?.id != null) {
      handleCompare();
    }
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [compareTrigger, item?.id, Boolean(yamlContent)]);

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', gap: 1.25, height: '100%', minHeight: 0 }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap', flexShrink: 0 }}>
        <Button
          size="small"
          variant="contained"
          startIcon={
            status === 'loading' ? (
              <CircularProgress size={14} color="inherit" />
            ) : (
              <RefreshIcon fontSize="small" />
            )
          }
          onClick={() => handleCompare()}
          disabled={!canCompare || status === 'loading'}
        >
          {hasGlb ? 'Compare YAML vs 3D' : 'Render YAML model'}
        </Button>

        {!hasGlb && (
          <Typography variant="caption" color="text.secondary">
            No GLB uploaded yet — showing YAML wireframe only.
          </Typography>
        )}
      </Box>

      {error && (
        <Typography variant="caption" color="error.main" sx={{ flexShrink: 0 }}>
          {error.link ? `Error in "${error.link}"` : 'Error'}
          {error.expression ? ` (expression: ${error.expression})` : ''}: {error.error}
        </Typography>
      )}

      {model && (
        <>
          <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 1.5, flexShrink: 0 }}>
            <FormControlLabel
              sx={{ m: 0 }}
              control={
                <Checkbox
                  size="small"
                  sx={{ p: 0.4 }}
                  checked={visibleLayers.glb}
                  disabled={!hasGlb}
                  onChange={(event) =>
                    setVisibleLayers((current) => ({ ...current, glb: event.target.checked }))
                  }
                />
              }
              label={<Typography variant="caption">GLB model</Typography>}
            />
            <FormControlLabel
              sx={{ m: 0 }}
              control={
                <Checkbox
                  size="small"
                  sx={{ p: 0.4 }}
                  checked={visibleLayers.yaml}
                  onChange={(event) =>
                    setVisibleLayers((current) => ({ ...current, yaml: event.target.checked }))
                  }
                />
              }
              label={<Typography variant="caption">YAML wireframe (orange)</Typography>}
            />
            <FormControlLabel
              sx={{ m: 0 }}
              control={
                <Checkbox
                  size="small"
                  sx={{ p: 0.4 }}
                  checked={visibleLayers.geometry}
                  disabled={!item.attributes?.geometry}
                  onChange={(event) =>
                    setVisibleLayers((current) => ({ ...current, geometry: event.target.checked }))
                  }
                />
              }
              label={<Typography variant="caption">Default geometry (blue)</Typography>}
            />
          </Box>

          {hasGlb && unarticulatedLinks.length > 0 && (
            <Typography variant="caption" color="warning.main" sx={{ flexShrink: 0 }}>
              GLB has no node named after these articulated links: {unarticulatedLinks.join(', ')}.
            </Typography>
          )}

          <Box
            sx={{
              flex: 1,
              minHeight: 280,
              border: '1px solid',
              borderColor: 'divider',
              borderRadius: 1,
              overflow: 'hidden',
              bgcolor: 'background.default',
            }}
          >
            <Canvas camera={{ fov: 40, position: [6, 4, 6] }}>
              <ambientLight intensity={0.6} />
              <directionalLight position={[5, 8, 5]} intensity={1.5} />
              <directionalLight position={[-5, 3, -5]} intensity={0.5} />
              <SceneReferences />
              <CompareScene
                gltf={gltf}
                model={model}
                hasGlb={hasGlb}
                geometry={item.attributes?.geometry}
                visibleLayers={visibleLayers}
              />
              <OrbitControls makeDefault enableDamping dampingFactor={0.1} />
            </Canvas>
          </Box>
        </>
      )}

      {numericParameterDefs.length > 0 && (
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
  );
};

export default TypeYamlCompareViewer;
