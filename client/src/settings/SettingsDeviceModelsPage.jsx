import { useEffect, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Chip,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Fab,
  IconButton,
  Stack,
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableRow,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import DeleteIcon from '@mui/icons-material/Delete';
import EditIcon from '@mui/icons-material/Edit';
import RefreshIcon from '@mui/icons-material/Refresh';
import UploadFileIcon from '@mui/icons-material/UploadFile';
import ViewInArIcon from '@mui/icons-material/ViewInAr';
import { useCatchCallback } from '../reactHelper';
import PageLayout from '../common/components/PageLayout';
import TableShimmer from '../common/components/TableShimmer';
import RemoveDialog from '../common/components/RemoveDialog';
import SettingsMenu from './components/SettingsMenu';
import SearchHeader from './components/SearchHeader';
import useSettingsStyles from './common/useSettingsStyles';

const MODEL_KEY_RE = /^[A-Za-z0-9_]+$/;

const MODEL_TEMPLATE = `vehicleType: multirotor
label: Custom UAV
firmware: [px4]
interfaces: [px4_ros2]
capabilities:
  camera: standard
  gimbal: optional
speeds:
  max: 12
  navigation: 10
  mission: 5
battery:
  flight_time_min: 25
`;

const SettingsDeviceModelsPage = () => {
  const { classes } = useSettingsStyles();

  const [items, setItems] = useState([]);
  const [searchKeyword, setSearchKeyword] = useState('');
  const [loading, setLoading] = useState(false);
  const [reloading, setReloading] = useState(false);
  const [removingKey, setRemovingKey] = useState(null);

  const [dialogOpen, setDialogOpen] = useState(false);
  const [editingKey, setEditingKey] = useState(null);
  const [modelKey, setModelKey] = useState('');
  const [yamlText, setYamlText] = useState('');
  const [glbFile, setGlbFile] = useState(null);
  const [hasExistingGlb, setHasExistingGlb] = useState(false);
  const [saving, setSaving] = useState(false);
  const [saveError, setSaveError] = useState('');

  const loadItems = useCatchCallback(async () => {
    setLoading(true);
    try {
      const response = await fetch('/api/device-models');
      if (response.ok) {
        setItems(await response.json());
      } else {
        throw Error(await response.text());
      }
    } finally {
      setLoading(false);
    }
  }, []);

  useEffect(() => {
    loadItems();
  }, [loadItems]);

  const handleReload = useCatchCallback(async () => {
    setReloading(true);
    try {
      const response = await fetch('/api/device-models/reload', { method: 'POST' });
      if (!response.ok) throw Error(await response.text());
      await loadItems();
    } finally {
      setReloading(false);
    }
  }, [loadItems]);

  const openCreateDialog = () => {
    setEditingKey(null);
    setModelKey('');
    setYamlText(MODEL_TEMPLATE);
    setGlbFile(null);
    setHasExistingGlb(false);
    setSaveError('');
    setDialogOpen(true);
  };

  const openEditDialog = useCatchCallback(async (key) => {
    const response = await fetch(`/api/device-models/${encodeURIComponent(key)}/raw`);
    if (!response.ok) throw Error(await response.text());
    const data = await response.json();
    setEditingKey(key);
    setModelKey(key);
    setYamlText(data.yaml ?? '');
    setGlbFile(null);
    setHasExistingGlb(Boolean(data.hasModel3d));
    setSaveError('');
    setDialogOpen(true);
  }, []);

  const closeDialog = () => {
    if (saving) return;
    setDialogOpen(false);
  };

  const handleYamlFilePick = async (event) => {
    const file = event.target.files?.[0];
    if (!file) return;
    setYamlText(await file.text());
    if (!editingKey && !modelKey.trim()) {
      const stem = file.name.replace(/\.(ya?ml)$/i, '').replace(/[^A-Za-z0-9_]/g, '_');
      if (MODEL_KEY_RE.test(stem) && stem !== 'model') setModelKey(stem);
    }
    event.target.value = '';
  };

  const handleGlbFilePick = (event) => {
    const file = event.target.files?.[0];
    if (file) setGlbFile(file);
    event.target.value = '';
  };

  const trimmedKey = modelKey.trim();
  const keyInvalid = !editingKey && trimmedKey.length > 0 && !MODEL_KEY_RE.test(trimmedKey);
  const canSave =
    !saving && Boolean(yamlText.trim()) && (Boolean(editingKey) || MODEL_KEY_RE.test(trimmedKey));

  const handleSave = async () => {
    if (!canSave) return;
    setSaving(true);
    setSaveError('');
    try {
      const form = new FormData();
      if (!editingKey) form.set('key', trimmedKey);
      form.set('yaml', yamlText);
      if (glbFile) form.set('glb', glbFile, 'model.glb');

      const url = editingKey
        ? `/api/device-models/${encodeURIComponent(editingKey)}`
        : '/api/device-models';
      const response = await fetch(url, {
        method: editingKey ? 'PUT' : 'POST',
        body: form,
      });

      if (!response.ok) {
        let message = 'Failed to save device model';
        try {
          const data = await response.json();
          if (data?.error) message = data.error;
        } catch {
          const text = await response.text();
          if (text) message = text;
        }
        setSaveError(message);
        return;
      }

      setDialogOpen(false);
      await loadItems();
    } finally {
      setSaving(false);
    }
  };

  const handleRemoveResult = (removed) => {
    setRemovingKey(null);
    if (removed) loadItems();
  };

  const query = searchKeyword.trim().toLowerCase();
  const visibleItems = items.filter((item) => {
    if (!query) return true;
    return (
      item.name.toLowerCase().includes(query) ||
      (item.label ?? '').toLowerCase().includes(query) ||
      (item.vehicleType ?? '').toLowerCase().includes(query)
    );
  });

  return (
    <>
      <PageLayout menu={<SettingsMenu />} breadcrumbs={['Settings', 'Device Models']}>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1, pr: 2 }}>
          <Box sx={{ flex: 1 }}>
            <SearchHeader keyword={searchKeyword} setKeyword={setSearchKeyword} />
          </Box>
          <Button
            size="small"
            variant="outlined"
            startIcon={<RefreshIcon />}
            disabled={reloading}
            onClick={handleReload}
          >
            {reloading ? 'Reloading…' : 'Reload catalog'}
          </Button>
        </Box>
        <Table className={classes.table} sx={{ mb: 10 }}>
          <TableHead>
            <TableRow>
              <TableCell>Key</TableCell>
              <TableCell>Label</TableCell>
              <TableCell>Vehicle type</TableCell>
              <TableCell>Interfaces</TableCell>
              <TableCell>Source</TableCell>
              <TableCell className={classes.columnAction} />
            </TableRow>
          </TableHead>
          <TableBody>
            {!loading ? (
              visibleItems.map((item) => (
                <TableRow key={item.name}>
                  <TableCell sx={{ fontFamily: 'monospace', fontSize: 13 }}>{item.name}</TableCell>
                  <TableCell>{item.label ?? '—'}</TableCell>
                  <TableCell>
                    <Chip size="small" variant="outlined" label={item.vehicleType} />
                  </TableCell>
                  <TableCell>{(item.interfaces ?? []).join(', ') || '—'}</TableCell>
                  <TableCell>
                    <Stack direction="row" spacing={0.5} sx={{ alignItems: 'center' }}>
                      <Chip
                        size="small"
                        color={item.isCustom ? 'primary' : 'default'}
                        variant={item.isCustom ? 'filled' : 'outlined'}
                        label={item.isCustom ? 'Custom' : 'Built-in'}
                      />
                      {item.hasModel3d && (
                        <Tooltip title="Has own 3D GLB model">
                          <Chip
                            size="small"
                            variant="outlined"
                            icon={<ViewInArIcon sx={{ fontSize: 14 }} />}
                            label="3D"
                          />
                        </Tooltip>
                      )}
                    </Stack>
                  </TableCell>
                  <TableCell className={classes.columnAction} padding="none">
                    <div className={classes.row}>
                      <Tooltip
                        title={item.isCustom ? 'Edit' : 'Built-in models are read-only from the UI'}
                      >
                        <span>
                          <IconButton
                            size="small"
                            disabled={!item.isCustom}
                            onClick={() => openEditDialog(item.name)}
                          >
                            <EditIcon fontSize="small" />
                          </IconButton>
                        </span>
                      </Tooltip>
                      <Tooltip
                        title={item.isCustom ? 'Remove' : 'Built-in models cannot be deleted'}
                      >
                        <span>
                          <IconButton
                            size="small"
                            disabled={!item.isCustom}
                            onClick={() => setRemovingKey(item.name)}
                          >
                            <DeleteIcon fontSize="small" />
                          </IconButton>
                        </span>
                      </Tooltip>
                    </div>
                  </TableCell>
                </TableRow>
              ))
            ) : (
              <TableShimmer columns={6} endAction />
            )}
          </TableBody>
        </Table>
        <Tooltip title="Add device model">
          <Fab
            color="primary"
            size="medium"
            onClick={openCreateDialog}
            sx={{ position: 'fixed', bottom: 24, right: 24 }}
          >
            <AddIcon />
          </Fab>
        </Tooltip>
      </PageLayout>

      {removingKey && (
        <RemoveDialog
          open={Boolean(removingKey)}
          endpoint="device-models"
          itemId={removingKey}
          onResult={handleRemoveResult}
        />
      )}

      <Dialog open={dialogOpen} onClose={closeDialog} maxWidth="md" fullWidth>
        <DialogTitle>
          {editingKey ? `Edit device model: ${editingKey}` : 'Upload custom device model'}
        </DialogTitle>
        <DialogContent>
          <Stack spacing={2} sx={{ mt: 1 }}>
            {saveError && <Alert severity="error">{saveError}</Alert>}
            <TextField
              required
              label="Model key"
              value={modelKey}
              disabled={Boolean(editingKey)}
              error={keyInvalid}
              helperText={
                keyInvalid
                  ? 'Use only letters, digits, and underscores (e.g. my_uav_v2)'
                  : 'Saved to server/data/device-models/<key>/ and loaded immediately'
              }
              onChange={(e) => setModelKey(e.target.value)}
            />
            <Stack direction="row" spacing={1} sx={{ alignItems: 'center', flexWrap: 'wrap' }}>
              <Button
                component="label"
                size="small"
                variant="outlined"
                startIcon={<UploadFileIcon />}
              >
                Load model.yaml
                <input type="file" accept=".yaml,.yml" hidden onChange={handleYamlFilePick} />
              </Button>
              <Button
                component="label"
                size="small"
                variant="outlined"
                startIcon={<ViewInArIcon />}
              >
                {glbFile ? 'Change model.glb' : 'Upload model.glb (optional)'}
                <input type="file" accept=".glb" hidden onChange={handleGlbFilePick} />
              </Button>
              {glbFile ? (
                <Chip
                  size="small"
                  label={`${glbFile.name} (${Math.max(1, Math.round(glbFile.size / 1024))} KB)`}
                  onDelete={() => setGlbFile(null)}
                />
              ) : (
                hasExistingGlb && (
                  <Typography variant="caption" color="text.secondary">
                    Existing model.glb will be kept unless replaced
                  </Typography>
                )
              )}
            </Stack>
            <TextField
              required
              multiline
              minRows={12}
              maxRows={20}
              label="model.yaml"
              value={yamlText}
              onChange={(e) => setYamlText(e.target.value)}
              slotProps={{
                htmlInput: {
                  style: { fontFamily: 'monospace', fontSize: 13 },
                },
              }}
            />
          </Stack>
        </DialogContent>
        <DialogActions>
          <Button onClick={closeDialog} disabled={saving}>
            Cancel
          </Button>
          <Button variant="contained" onClick={handleSave} disabled={!canSave}>
            {saving ? 'Saving…' : 'Save & reload'}
          </Button>
        </DialogActions>
      </Dialog>
    </>
  );
};

export default SettingsDeviceModelsPage;
