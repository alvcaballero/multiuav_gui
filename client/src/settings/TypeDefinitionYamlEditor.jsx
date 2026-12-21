import { useEffect, useState } from 'react';
import { Box, Button, Chip, Typography } from '@mui/material';
import UploadFileIcon from '@mui/icons-material/UploadFile';
import SaveIcon from '@mui/icons-material/Save';
import Editor from 'react-simple-code-editor';
import Prism from 'prismjs';
import 'prismjs/components/prism-yaml';
import 'prismjs/themes/prism.css';
import { useCatch } from '../reactHelper';

const highlightYaml = (code) => Prism.highlight(code, Prism.languages.yaml, 'yaml');

/**
 * Raw view/edit of an ElementType's stored semantic/parametric model file
 * (e.g. a wtsem/insem .type.yaml) — an asset like icon/model3d, not a
 * structured form for its (much richer) schema. Its `state_defaults` back
 * `parameterDefs` when the type's own DB copy is empty — see
 * elementTypesModel.resolveEffectiveParameterDefs on the server.
 */
const TypeDefinitionYamlEditor = ({
  typeId,
  isNew,
  onContentChange,
  externalContent,
  externalVersion = 0,
}) => {
  const [content, setContent] = useState('');
  const [savedContent, setSavedContent] = useState('');
  const [status, setStatus] = useState('idle'); // idle | loading | saving | ok | error

  const updateContent = (value) => {
    setContent(value);
    onContentChange?.(value);
  };

  useEffect(() => {
    if (!typeId || isNew) return undefined;
    const controller = new AbortController();
    setStatus('loading');
    fetch(`/api/markers/types/${typeId}/definition`, { signal: controller.signal })
      .then((response) => (response.ok ? response.text() : ''))
      .then((text) => {
        setSavedContent(text);
        updateContent(text);
      })
      .catch(() => {})
      .finally(() => setStatus('idle'));
    return () => controller.abort();
    // updateContent is a local wrapper; re-fetching should only happen when typeId/isNew changes.
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [typeId, isNew]);

  // Apply YAML pushed from external source (e.g. modeler agent check_definition)
  useEffect(() => {
    if (externalVersion > 0 && typeof externalContent === 'string') {
      updateContent(externalContent);
    }
    // eslint-disable-next-line @eslint-react/exhaustive-deps
  }, [externalVersion]);

  const handleSave = useCatch(async () => {
    setStatus('saving');
    const body = new FormData();
    body.append('file', new Blob([content], { type: 'text/yaml' }), 'definition.yaml');
    const response = await fetch(`/api/markers/types/${typeId}/definition`, {
      method: 'POST',
      body,
    });
    if (!response.ok) {
      setStatus('error');
      throw new Error(await response.text());
    }
    setSavedContent(content);
    setStatus('ok');
    setTimeout(() => setStatus('idle'), 2000);
  });

  const handleLoadFromDisk = (file) => {
    const reader = new FileReader();
    reader.onload = () => updateContent(String(reader.result));
    reader.readAsText(file);
  };

  if (isNew) {
    return (
      <Typography variant="body2" color="text.secondary">
        Save the element type first to attach a YAML definition.
      </Typography>
    );
  }

  const isDirty = content !== savedContent;

  return (
    <Box sx={{ display: 'flex', flexDirection: 'column', gap: 1.25, height: '100%' }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, flexWrap: 'wrap', flexShrink: 0 }}>
        <Button
          component="label"
          size="small"
          variant="outlined"
          startIcon={<UploadFileIcon fontSize="small" />}
        >
          Load file
          <input
            hidden
            type="file"
            accept=".yaml,.yml"
            onChange={(event) => event.target.files[0] && handleLoadFromDisk(event.target.files[0])}
          />
        </Button>

        <Button
          size="small"
          variant="contained"
          startIcon={<SaveIcon fontSize="small" />}
          onClick={handleSave}
          disabled={status === 'saving' || !content}
        >
          {status === 'saving' ? 'Saving…' : 'Save definition'}
        </Button>

        {isDirty && (
          <Chip size="small" color="warning" variant="outlined" label="Unsaved changes" />
        )}
        {status === 'ok' && <Chip size="small" color="success" label="Saved" />}
        {status === 'error' && <Chip size="small" color="error" label="Invalid YAML — not saved" />}
      </Box>

      <Box
        sx={{
          flex: 1,
          minHeight: 280,
          border: '1px solid',
          borderColor: 'divider',
          borderRadius: 1,
          overflow: 'auto',
          bgcolor: 'background.paper',
          '& textarea:focus': { outline: 'none' },
        }}
      >
        <Editor
          value={content}
          onValueChange={updateContent}
          highlight={highlightYaml}
          padding={10}
          style={{ fontFamily: '"Roboto Mono", monospace', fontSize: 12.5, minHeight: '100%' }}
        />
      </Box>
    </Box>
  );
};

export default TypeDefinitionYamlEditor;
