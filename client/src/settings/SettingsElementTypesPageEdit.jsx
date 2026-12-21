import { useEffect, useMemo, useRef, useState } from 'react';
import { useNavigate, useParams } from 'react-router-dom';
import {
  Avatar,
  Box,
  Button,
  Chip,
  Divider,
  IconButton,
  Paper,
  Skeleton,
  Stack,
  Switch,
  Tab,
  Tabs,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import ArrowBackIcon from '@mui/icons-material/ArrowBack';
import UploadFileIcon from '@mui/icons-material/UploadFile';
import ViewInArIcon from '@mui/icons-material/ViewInAr';
import CompareIcon from '@mui/icons-material/Compare';
import SmartToyOutlinedIcon from '@mui/icons-material/SmartToyOutlined';
import AutoFixHighIcon from '@mui/icons-material/AutoFixHigh';
import ImageOutlinedIcon from '@mui/icons-material/ImageOutlined';
import { useAsyncTask, useCatch } from '../reactHelper';
import PageLayout from '../common/components/PageLayout';
import SettingsMenu from './components/SettingsMenu';
import GeometryFields, { DEFAULT_CIRCLE_GEOMETRY } from '../common/components/GeometryFields';
import TypeParameterSchemaEditor from './TypeParameterSchemaEditor';
import TypeDefinitionYamlEditor from './TypeDefinitionYamlEditor';
import TypeModel3DViewer from './TypeModel3DViewer';
import TypeYamlCompareViewer from './TypeYamlCompareViewer';
import { invalidateMarkerTypesCache } from '../common/util/useMarkerTypes';
import ChatPanel from '../components/chat/ChatPanel';
import useChatLogic from '../components/chat/useChatLogic';
import { getMessageView } from '../common/util/chatMessage';

const MODELER_AGENT = { engine: 'eve', name: 'modeler' };

const DEFAULT_ITEM = {
  name: '',
  description: '',
  color: '#1976d2',
  attributes: { geometry: DEFAULT_CIRCLE_GEOMETRY },
};

/**
 * Extracts the latest `definitionYaml` returned by modeler's `check_definition` tool
 * in the active chat transcript.
 */
const findLatestModelerYaml = (messages) => {
  if (!Array.isArray(messages) || messages.length === 0) return null;
  for (let i = messages.length - 1; i >= 0; i--) {
    const msg = messages[i];
    const view = getMessageView(msg);
    const yaml = view?.content?.definitionYaml;
    if (typeof yaml === 'string' && yaml.trim().length > 0) {
      return {
        id: msg.id ?? msg.timestamp ?? `${i}-${yaml.length}`,
        yaml,
        valid: view?.content?.valid,
      };
    }
  }
  return null;
};

const ModelerChatPane = ({ item, isNew, onApplyYaml, onClose }) => {
  const chatLogic = useChatLogic(true, { defaultAgent: MODELER_AGENT });
  const [autoApply, setAutoApply] = useState(true);
  const lastAppliedIdRef = useRef(null);

  const latestProposal = useMemo(
    () => findLatestModelerYaml(chatLogic.messages),
    [chatLogic.messages],
  );

  // Auto-apply newly produced definitionYaml from modeler directly into the YAML editor & 3D compare viewer
  useEffect(() => {
    if (!autoApply || !latestProposal) return;
    if (lastAppliedIdRef.current === latestProposal.id) return;
    lastAppliedIdRef.current = latestProposal.id;
    onApplyYaml(latestProposal.yaml);
  }, [autoApply, latestProposal, onApplyYaml]);

  const handleSendContext = () => {
    if (!item) return;
    const prompt = isNew
      ? `I am creating a new element type named "${item.name || 'unnamed'}". Help me design its definition.yaml.`
      : `I am editing element type #${item.id} ("${item.name}"). Please fetch it with fetch_element_type and help me refine its definition.yaml so it matches the 3D model.`;
    chatLogic.handleSendMessage(prompt);
  };

  return (
    <Box
      sx={{
        width: 390,
        minWidth: 340,
        maxWidth: '42vw',
        height: '100%',
        display: 'flex',
        flexDirection: 'column',
        borderLeft: 1,
        borderColor: 'divider',
        bgcolor: 'background.paper',
        flexShrink: 0,
      }}
    >
      <Box
        sx={{
          px: 1.25,
          py: 0.75,
          display: 'flex',
          alignItems: 'center',
          gap: 0.75,
          borderBottom: 1,
          borderColor: 'divider',
          bgcolor: 'action.hover',
          flexWrap: 'wrap',
          flexShrink: 0,
        }}
      >
        <SmartToyOutlinedIcon sx={{ fontSize: 16 }} color="primary" />
        <Typography variant="caption" sx={{ fontWeight: 600, mr: 'auto' }}>
          Modeler AI
        </Typography>

        <Tooltip title="Auto-load definition.yaml into the editor and 3D viewer whenever modeler validates one">
          <Box sx={{ display: 'flex', alignItems: 'center' }}>
            <Typography variant="caption" color="text.secondary">
              Auto-preview
            </Typography>
            <Switch
              size="small"
              checked={autoApply}
              onChange={(e) => setAutoApply(e.target.checked)}
            />
          </Box>
        </Tooltip>

        <Tooltip title="Tell modeler which element type you are editing">
          <Button
            size="small"
            variant="outlined"
            sx={{ py: 0.15, px: 0.85, fontSize: '0.72rem', textTransform: 'none', minWidth: 0 }}
            onClick={handleSendContext}
            disabled={chatLogic.loading?.sendingMessage || chatLogic.processing}
          >
            Send context
          </Button>
        </Tooltip>

        {latestProposal && (
          <Button
            size="small"
            variant="contained"
            color="success"
            startIcon={<AutoFixHighIcon sx={{ fontSize: 14 }} />}
            sx={{ py: 0.15, px: 0.85, fontSize: '0.72rem', textTransform: 'none', width: '100%' }}
            onClick={() => {
              lastAppliedIdRef.current = latestProposal.id;
              onApplyYaml(latestProposal.yaml);
            }}
          >
            Apply latest YAML to editor & 3D
          </Button>
        )}
      </Box>

      <Box sx={{ flex: 1, minHeight: 0, display: 'flex', flexDirection: 'column' }}>
        <ChatPanel {...chatLogic} onClose={onClose} sx={{ height: '100%' }} />
      </Box>
    </Box>
  );
};

const SettingsElementTypesPageEdit = () => {
  const navigate = useNavigate();
  const { id } = useParams();
  const isNew = !id;

  const [item, setItem] = useState(null);
  const [leftTab, setLeftTab] = useState('geometry');
  const [viewerMode, setViewerMode] = useState('model'); // 'model' | 'compare'
  const [chatOpen, setChatOpen] = useState(false);

  // Live YAML mirror + external push state (for modeler agent proposals)
  const [yamlContent, setYamlContent] = useState('');
  const [externalYaml, setExternalYaml] = useState({ content: '', version: 0 });
  const [compareTrigger, setCompareTrigger] = useState(0);

  useAsyncTask(async () => {
    if (item) return;
    if (id) {
      const response = await fetch(`/api/markers/types/${id}`);
      if (response.ok) {
        setItem(await response.json());
      } else {
        throw Error(await response.text());
      }
    } else {
      setItem(DEFAULT_ITEM);
    }
  }, [id, item]);

  const validate = () => Boolean(item && item.name);

  const handleSave = useCatch(async () => {
    const url = id ? `/api/markers/types/${id}` : '/api/markers/types';
    const response = await fetch(url, {
      method: id ? 'PUT' : 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(item),
    });
    if (!response.ok) throw Error(await response.text());
    await response.json();
    invalidateMarkerTypesCache();
    navigate(-1);
  });

  const handleUploadIcon = useCatch(async (file) => {
    const body = new FormData();
    body.append('file', file);
    const response = await fetch(`/api/markers/types/${item.id}/icon`, { method: 'POST', body });
    if (!response.ok) throw Error(await response.text());
    setItem(await response.json());
    invalidateMarkerTypesCache();
  });

  const handleUploadModel = useCatch(async (file) => {
    const body = new FormData();
    body.append('file', file);
    const response = await fetch(`/api/markers/types/${item.id}/model`, { method: 'POST', body });
    if (!response.ok) throw Error(await response.text());
    setItem(await response.json());
    invalidateMarkerTypesCache();
  });

  const handleApplyModelerYaml = (nextYaml) => {
    setExternalYaml((prev) => ({ content: nextYaml, version: prev.version + 1 }));
    setLeftTab('yaml');
    setViewerMode('compare');
    setCompareTrigger((v) => v + 1);
  };

  const modelFileName = item?.model3d ? item.model3d.split('/').pop() : null;

  return (
    <PageLayout menu={<SettingsMenu />} breadcrumbs={['Settings', 'Element Types']}>
      <Box
        sx={{
          height: '100%',
          display: 'flex',
          flexDirection: 'column',
          overflow: 'hidden',
        }}
      >
        {/* Top identity & actions bar */}
        <Paper
          square
          elevation={0}
          sx={{
            px: 2,
            py: 1.25,
            borderBottom: 1,
            borderColor: 'divider',
            display: 'flex',
            alignItems: 'center',
            gap: 1.5,
            flexWrap: 'wrap',
            flexShrink: 0,
          }}
        >
          <Tooltip title="Back">
            <IconButton size="small" onClick={() => navigate(-1)}>
              <ArrowBackIcon fontSize="small" />
            </IconButton>
          </Tooltip>

          {/* Icon preview + upload */}
          <Tooltip
            title={
              isNew
                ? 'Save the element type first to upload an icon'
                : 'Click to upload element icon (PNG/SVG/JPG)'
            }
          >
            <span>
              <Box
                component="label"
                sx={{
                  position: 'relative',
                  display: 'inline-flex',
                  cursor: isNew ? 'default' : 'pointer',
                  opacity: isNew ? 0.6 : 1,
                }}
              >
                <Avatar
                  variant="rounded"
                  src={item?.icon || undefined}
                  sx={{
                    width: 42,
                    height: 42,
                    bgcolor: item?.color || 'action.hover',
                    border: 1,
                    borderColor: 'divider',
                  }}
                >
                  <ImageOutlinedIcon fontSize="small" />
                </Avatar>
                {!isNew && (
                  <input
                    hidden
                    type="file"
                    accept="image/png,image/svg+xml,image/jpeg"
                    onChange={(event) =>
                      event.target.files[0] && handleUploadIcon(event.target.files[0])
                    }
                  />
                )}
              </Box>
            </span>
          </Tooltip>

          {item ? (
            <>
              <TextField
                required
                size="small"
                label="Name"
                value={item.name}
                onChange={(event) => setItem({ ...item, name: event.target.value })}
                sx={{ width: 200 }}
              />
              <TextField
                size="small"
                label="Description"
                value={item.description || ''}
                onChange={(event) => setItem({ ...item, description: event.target.value })}
                sx={{ flex: 1, minWidth: 180 }}
              />
              <Tooltip title="Display color">
                <TextField
                  size="small"
                  label="Color"
                  type="color"
                  value={item.color || '#1976d2'}
                  onChange={(event) => setItem({ ...item, color: event.target.value })}
                  sx={{ width: 68 }}
                />
              </Tooltip>
              {!isNew && (
                <Chip
                  size="small"
                  variant="outlined"
                  label={`ID ${item.id}`}
                  sx={{ fontFamily: 'monospace', fontSize: '0.72rem' }}
                />
              )}
            </>
          ) : (
            <Skeleton width={320} height={36} />
          )}

          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, ml: 'auto' }}>
            <Button
              size="small"
              variant={chatOpen ? 'contained' : 'outlined'}
              color="secondary"
              startIcon={<SmartToyOutlinedIcon fontSize="small" />}
              onClick={() => setChatOpen((open) => !open)}
              sx={{ textTransform: 'none' }}
            >
              Modeler AI
            </Button>
            <Divider orientation="vertical" flexItem sx={{ my: 0.5 }} />
            <Button size="small" variant="outlined" onClick={() => navigate(-1)} disabled={!item}>
              Cancel
            </Button>
            <Button
              size="small"
              variant="contained"
              onClick={handleSave}
              disabled={!item || !validate()}
            >
              Save
            </Button>
          </Box>
        </Paper>

        {/* Main 3-zone Studio workspace */}
        {item ? (
          <Box sx={{ flex: 1, minHeight: 0, display: 'flex', overflow: 'hidden' }}>
            {/* Left column: Geometry/Parameters + YAML Definition */}
            <Box
              sx={{
                flex: chatOpen ? '0 0 36%' : '0 0 50%',
                minWidth: 320,
                display: 'flex',
                flexDirection: 'column',
                overflow: 'hidden',
              }}
            >
              <Tabs
                value={leftTab}
                onChange={(_, next) => setLeftTab(next)}
                variant="fullWidth"
                sx={{
                  minHeight: 38,
                  borderBottom: 1,
                  borderColor: 'divider',
                  flexShrink: 0,
                  '& .MuiTab-root': {
                    minHeight: 38,
                    py: 0,
                    textTransform: 'none',
                    fontSize: '0.82rem',
                    fontWeight: 500,
                  },
                }}
              >
                <Tab value="geometry" label="Geometry & Parameters" />
                <Tab value="yaml" label="YAML Definition" />
              </Tabs>

              {/* Geometry & Parameters tab */}
              <Box
                sx={{
                  flex: 1,
                  minHeight: 0,
                  overflowY: 'auto',
                  p: 2,
                  display: leftTab === 'geometry' ? 'block' : 'none',
                }}
              >
                <Stack spacing={2.5}>
                  <Box>
                    <Typography variant="subtitle2" sx={{ mb: 1.25 }}>
                      Default Geometry
                    </Typography>
                    <GeometryFields
                      value={item.attributes?.geometry}
                      onChange={(geometry) =>
                        setItem({ ...item, attributes: { ...item.attributes, geometry } })
                      }
                    />
                  </Box>

                  <Divider />

                  <Box>
                    <Typography variant="subtitle2" sx={{ mb: 1.25 }}>
                      Configurable Parameters
                    </Typography>
                    <TypeParameterSchemaEditor
                      value={item.attributes?.parameterDefs}
                      onChange={(parameterDefs) =>
                        setItem({ ...item, attributes: { ...item.attributes, parameterDefs } })
                      }
                    />
                  </Box>
                </Stack>
              </Box>

              {/* Keep YAML editor mounted so yamlContent is always loaded for Compare mode */}
              <Box
                sx={{
                  flex: 1,
                  minHeight: 0,
                  p: 1.5,
                  display: leftTab === 'yaml' ? 'flex' : 'none',
                  flexDirection: 'column',
                }}
              >
                <TypeDefinitionYamlEditor
                  typeId={item.id}
                  isNew={isNew}
                  onContentChange={setYamlContent}
                  externalContent={externalYaml.content}
                  externalVersion={externalYaml.version}
                />
              </Box>
            </Box>

            {/* Center column: Unified 3D Model & YAML Compare viewer */}
            <Box
              sx={{
                flex: 1,
                minWidth: 320,
                display: 'flex',
                flexDirection: 'column',
                borderLeft: 1,
                borderColor: 'divider',
                overflow: 'hidden',
              }}
            >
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
                <ToggleButtonGroup
                  value={viewerMode}
                  exclusive
                  size="small"
                  onChange={(_, next) => {
                    if (!next) return;
                    setViewerMode(next);
                    if (next === 'compare') setCompareTrigger((v) => v + 1);
                  }}
                  sx={{
                    '& .MuiToggleButton-root': {
                      py: 0.25,
                      px: 1,
                      fontSize: '0.75rem',
                      textTransform: 'none',
                      gap: 0.5,
                    },
                  }}
                >
                  <ToggleButton value="model">
                    <ViewInArIcon sx={{ fontSize: 15 }} />
                    3D Model
                  </ToggleButton>
                  <ToggleButton value="compare" disabled={isNew}>
                    <CompareIcon sx={{ fontSize: 15 }} />
                    Compare YAML
                  </ToggleButton>
                </ToggleButtonGroup>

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
                        onChange={(event) =>
                          event.target.files[0] && handleUploadModel(event.target.files[0])
                        }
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
                      sx={{ fontFamily: 'monospace', maxWidth: 160, ml: 'auto' }}
                    >
                      {modelFileName}
                    </Typography>
                  </Tooltip>
                )}
              </Box>

              <Box
                sx={{
                  flex: 1,
                  minHeight: 0,
                  p: 1.5,
                  display: 'flex',
                  flexDirection: 'column',
                  overflow: 'hidden',
                }}
              >
                {viewerMode === 'model' ? (
                  <TypeModel3DViewer item={item} />
                ) : (
                  <TypeYamlCompareViewer
                    item={item}
                    yamlContent={yamlContent}
                    compareTrigger={compareTrigger}
                  />
                )}
              </Box>
            </Box>

            {/* Right column: Collapsible Modeler AI chat panel */}
            {chatOpen && (
              <ModelerChatPane
                item={item}
                isNew={isNew}
                onApplyYaml={handleApplyModelerYaml}
                onClose={() => setChatOpen(false)}
              />
            )}
          </Box>
        ) : (
          <Box sx={{ p: 3 }}>
            <Skeleton height={48} />
            <Skeleton height={320} />
          </Box>
        )}
      </Box>
    </PageLayout>
  );
};

export default SettingsElementTypesPageEdit;
