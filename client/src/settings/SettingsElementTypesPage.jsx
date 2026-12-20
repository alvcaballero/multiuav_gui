import { useState, useEffect } from 'react';
import { useNavigate } from 'react-router-dom';
import {
  Table,
  TableRow,
  TableCell,
  TableHead,
  TableBody,
  IconButton,
  Fab,
  Chip,
  Stack,
  Dialog,
  DialogTitle,
  DialogContent,
  DialogActions,
  TextField,
  Button,
} from '@mui/material';
import Tooltip from '@mui/material/Tooltip';
import EditIcon from '@mui/icons-material/Edit';
import DeleteIcon from '@mui/icons-material/Delete';
import AddIcon from '@mui/icons-material/Add';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import { useCatchCallback } from '../reactHelper';
import PageLayout from '../common/components/PageLayout';
import SettingsMenu from './components/SettingsMenu';
import TableShimmer from '../common/components/TableShimmer';
import SearchHeader from './components/SearchHeader';
import { filterByKeyword } from './components/filterByKeyword';
import useSettingsStyles from './common/useSettingsStyles';
import RemoveDialog from '../common/components/RemoveDialog';
import { invalidateMarkerTypesCache } from '../common/util/useMarkerTypes';
import { describeGeometry } from '../common/components/GeometryFields';

const SettingsElementTypesPage = () => {
  const { classes } = useSettingsStyles();
  const navigate = useNavigate();

  const [items, setItems] = useState([]);
  const [searchKeyword, setSearchKeyword] = useState('');
  const [loading, setLoading] = useState(false);
  const [removing, setRemoving] = useState(false);
  const [removingId, setRemovingId] = useState(null);
  const [duplicatingItem, setDuplicatingItem] = useState(null);
  const [duplicateName, setDuplicateName] = useState('');
  const [duplicateError, setDuplicateError] = useState('');
  const [duplicating, setDuplicating] = useState(false);

  const loadItems = useCatchCallback(async () => {
    setLoading(true);
    try {
      const response = await fetch('/api/markers/types');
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

  const handleRemove = (id) => {
    setRemovingId(id);
    setRemoving(true);
  };

  const handleRemoveResult = (removed) => {
    setRemoving(false);
    setRemovingId(null);
    if (removed) {
      invalidateMarkerTypesCache();
      loadItems();
    }
  };

  const handleOpenDuplicate = (item) => {
    setDuplicatingItem(item);
    setDuplicateName(`${item.name}-copy`);
    setDuplicateError('');
  };

  const handleCloseDuplicate = () => {
    if (duplicating) return;
    setDuplicatingItem(null);
    setDuplicateName('');
    setDuplicateError('');
  };

  const handleConfirmDuplicate = async () => {
    if (!duplicatingItem || !duplicateName.trim()) return;
    setDuplicating(true);
    setDuplicateError('');
    try {
      const response = await fetch(`/api/markers/types/${duplicatingItem.id}/duplicate`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ name: duplicateName }),
      });
      if (!response.ok) {
        let message = 'Failed to duplicate element type';
        try {
          const data = await response.json();
          if (data?.error) message = data.error;
        } catch {
          const text = await response.text();
          if (text) message = text;
        }
        setDuplicateError(message);
        return;
      }
      setDuplicatingItem(null);
      setDuplicateName('');
      invalidateMarkerTypesCache();
      loadItems();
    } catch (error) {
      setDuplicateError(error.message || 'Failed to duplicate element type');
    } finally {
      setDuplicating(false);
    }
  };

  return (
    <>
      <PageLayout menu={<SettingsMenu />} breadcrumbs={['Settings', 'Element Types']}>
        <SearchHeader keyword={searchKeyword} setKeyword={setSearchKeyword} />
        <Table className={classes.table}>
          <TableHead>
            <TableRow>
              <TableCell>{'Id'}</TableCell>
              <TableCell>{'Name'}</TableCell>
              <TableCell>{'Geometría por defecto'}</TableCell>
              <TableCell className={classes.columnAction} />
            </TableRow>
          </TableHead>
          <TableBody>
            {!loading ? (
              items.flatMap((item) =>
                filterByKeyword(searchKeyword)(item)
                  ? [
                      <TableRow key={item.id}>
                        <TableCell>{item.id}</TableCell>
                        <TableCell>
                          <Stack direction="row" spacing={1} alignItems="center">
                            <span>{item.name}</span>
                            {!item.isCustom && (
                              <Chip label="Built-in" size="small" variant="outlined" />
                            )}
                          </Stack>
                        </TableCell>
                        <TableCell>{describeGeometry(item.attributes?.geometry) ?? '—'}</TableCell>
                        <TableCell className={classes.columnAction} padding="none">
                          <div className={classes.row}>
                            {/* `editable` comes from the server: a built-in type is read-only where
                                ELEMENT_TYPES_EDIT_BUILTIN is off (production); duplicate it to change it. */}
                            <Tooltip
                              title={
                                item.editable === false
                                  ? 'Built-in type cannot be edited here: duplicate it'
                                  : 'Edit'
                              }
                            >
                              <span>
                                <IconButton
                                  size="small"
                                  disabled={item.editable === false}
                                  onClick={() => navigate(`/settings/elementTypes/${item.id}`)}
                                >
                                  <EditIcon fontSize="small" />
                                </IconButton>
                              </span>
                            </Tooltip>
                            <Tooltip title={'Duplicate'}>
                              <IconButton size="small" onClick={() => handleOpenDuplicate(item)}>
                                <ContentCopyIcon fontSize="small" />
                              </IconButton>
                            </Tooltip>
                            <Tooltip
                              title={item.isCustom ? 'Remove' : 'Built-in type cannot be deleted'}
                            >
                              <span>
                                <IconButton
                                  size="small"
                                  disabled={!item.isCustom}
                                  onClick={() => handleRemove(item.id)}
                                >
                                  <DeleteIcon fontSize="small" />
                                </IconButton>
                              </span>
                            </Tooltip>
                          </div>
                        </TableCell>
                      </TableRow>,
                    ]
                  : [],
              )
            ) : (
              <TableShimmer columns={4} endAction />
            )}
          </TableBody>
        </Table>
        <Tooltip title={'Add element type'}>
          <Fab
            color="primary"
            size="medium"
            onClick={() => navigate('/settings/elementTypes/new')}
            sx={{ position: 'fixed', bottom: 24, right: 24 }}
          >
            <AddIcon />
          </Fab>
        </Tooltip>
      </PageLayout>
      {removingId && (
        <RemoveDialog
          open={removing}
          endpoint="markers/types"
          itemId={removingId}
          onResult={handleRemoveResult}
        />
      )}
      <Dialog
        open={Boolean(duplicatingItem)}
        onClose={handleCloseDuplicate}
        maxWidth="xs"
        fullWidth
      >
        <DialogTitle>Duplicate element type</DialogTitle>
        <DialogContent>
          <TextField
            autoFocus
            margin="dense"
            label="New name"
            fullWidth
            value={duplicateName}
            error={Boolean(duplicateError)}
            helperText={duplicateError}
            onChange={(event) => {
              setDuplicateName(event.target.value);
              if (duplicateError) setDuplicateError('');
            }}
            onKeyDown={(event) => {
              if (event.key === 'Enter' && duplicateName.trim() && !duplicating) {
                handleConfirmDuplicate();
              }
            }}
          />
        </DialogContent>
        <DialogActions>
          <Button onClick={handleCloseDuplicate} disabled={duplicating}>
            Cancel
          </Button>
          <Button
            variant="contained"
            onClick={handleConfirmDuplicate}
            disabled={!duplicateName.trim() || duplicating}
          >
            Duplicate
          </Button>
        </DialogActions>
      </Dialog>
    </>
  );
};

export default SettingsElementTypesPage;
