import { useState } from 'react';
import { useParams } from 'react-router-dom';
import {
  IconButton,
  Button,
  TextField,
  Accordion,
  AccordionSummary,
  AccordionDetails,
  Typography,
  Table,
  TableHead,
  TableRow,
  TableCell,
  TableBody,
  Box,
  FormControl,
  InputLabel,
  Select,
  MenuItem,
  FormHelperText,
} from '@mui/material';
import Tooltip from '@mui/material/Tooltip';
import DeleteIcon from '@mui/icons-material/Delete';
import ExpandMoreIcon from '@mui/icons-material/ExpandMore';
import SelectField from '../common/components/SelectField';
import { FIRMWARE_LABELS, VEHICLE_TYPE_LABELS } from '../components/devices/deviceIdentity';
import { useAsyncTask } from '../reactHelper';
import SettingsMenu from './components/SettingsMenu';
import useSettingsStyles from './common/useSettingsStyles';
import EditItemView from './components/EditItemView';

// The blocks a category (server/config/devices/interfaces/<name>.yaml) declares; every block names
// its type with `messageType`.
// Which keys and types can be picked comes from GET /api/category/messages, derived on the
// server from the decoders and from what categories already declare.
const BLOCKS = [
  { block: 'subscribers', title: 'Telemetry - subscribers' },
  { block: 'services', title: 'Commands - services' },
  { block: 'actions', title: 'Commands - actions' },
  { block: 'publishers', title: 'Commands - publishers' },
];

const EndpointSection = ({ block, title, item, setItem, options }) => {
  const { classes } = useSettingsStyles();
  const [adding, setAdding] = useState(false);
  const [newKey, setNewKey] = useState(null);

  const entries = item[block] ?? {};
  const available = Object.keys(options).filter((key) => !(key in entries));

  const update = (key, field, value) =>
    setItem({ ...item, [block]: { ...entries, [key]: { ...entries[key], [field]: value } } });

  const remove = (key) => {
    const rest = { ...entries };
    delete rest[key];
    setItem({ ...item, [block]: rest });
  };

  const add = () => {
    if (newKey) update(newKey, 'messageType', options[newKey][0]);
    setNewKey(null);
    setAdding(false);
  };

  return (
    <Accordion>
      <AccordionSummary expandIcon={<ExpandMoreIcon />}>
        <Typography variant="subtitle1">{title}</Typography>
      </AccordionSummary>
      <AccordionDetails className={classes.details}>
        <Table className={classes.table}>
          <TableHead>
            <TableRow>
              <TableCell>Key</TableCell>
              <TableCell>Name</TableCell>
              <TableCell>Type</TableCell>
              <TableCell className={classes.columnAction} />
            </TableRow>
          </TableHead>
          <TableBody>
            {Object.entries(entries).map(([key, entry]) => (
              <TableRow key={key}>
                <TableCell>{key}</TableCell>
                <TableCell>
                  <TextField
                    value={entry.name ?? ''}
                    onChange={(e) => update(key, 'name', e.target.value)}
                    placeholder="/topic_or_service"
                  />
                </TableCell>
                <TableCell>
                  <SelectField
                    data={options[key] ?? [entry.messageType]}
                    value={entry.messageType}
                    keyGetter={(e) => e}
                    titleGetter={(e) => e}
                    onChange={(e) => update(key, 'messageType', e.target.value)}
                    emptyValue={null}
                  />
                </TableCell>
                <TableCell className={classes.columnAction} padding="none">
                  <Tooltip title="Remove">
                    <IconButton size="small" onClick={() => remove(key)}>
                      <DeleteIcon fontSize="small" />
                    </IconButton>
                  </Tooltip>
                </TableCell>
              </TableRow>
            ))}
          </TableBody>
        </Table>

        <Box sx={{ textAlign: 'center' }}>
          {adding ? (
            <div>
              <SelectField
                fullWidth
                label="Key"
                data={available}
                emptyValue={null}
                value={newKey}
                onChange={(e) => setNewKey(e.target.value)}
                keyGetter={(e) => e}
                titleGetter={(e) => e}
              />
              <div>
                <Button onClick={() => setAdding(false)}>Cancel</Button>
                <Button onClick={add} disabled={!newKey}>
                  Add
                </Button>
              </div>
            </div>
          ) : (
            <Button
              variant="contained"
              onClick={() => setAdding(true)}
              disabled={!available.length}
            >
              Add
            </Button>
          )}
        </Box>
      </AccordionDetails>
    </Accordion>
  );
};

const CATEGORY_KEY_RE = /^[A-Za-z0-9_]+$/;
const DEFAULT_NEW_CATEGORY = {};

const SettingsCategoryPageEdit = () => {
  const { classes } = useSettingsStyles();
  const { id } = useParams();
  const isNew = !id;
  const [item, setItem] = useState(null);
  const [catalog, setCatalog] = useState(null);
  const [existingCategories, setExistingCategories] = useState([]);
  const [categoryName, setCategoryName] = useState('');

  useAsyncTask(async () => {
    const [msgRes, listRes] = await Promise.all([
      fetch('/api/category/messages'),
      isNew ? fetch('/api/category') : Promise.resolve(null),
    ]);
    if (msgRes.ok) {
      setCatalog(await msgRes.json());
    } else {
      throw Error(await msgRes.text());
    }
    if (listRes?.ok) {
      setExistingCategories(await listRes.json());
    }
  }, [isNew]);

  const trimmedName = categoryName.trim();
  const nameInvalid = isNew && trimmedName.length > 0 && !CATEGORY_KEY_RE.test(trimmedName);
  const needsIdentity = Boolean(item && !item.extends);
  const hasFirmwares = Array.isArray(item?.firmwares) && item.firmwares.length > 0;
  const hasVehicleTypes = Array.isArray(item?.vehicleTypes) && item.vehicleTypes.length > 0;

  const handleExtendsChange = (value) => {
    const next = { ...item };
    if (value) next.extends = value;
    else delete next.extends;
    setItem(next);
  };

  const handleListChange = (field, values) => {
    const list = Array.isArray(values) ? values : [];
    const next = { ...item };
    if (list.length > 0) next[field] = list;
    else delete next[field];
    setItem(next);
  };

  return (
    <EditItemView
      endpoint="category"
      // The file as written (own entries + `extends`), not the resolved category: saving the
      // resolved one would copy every inherited entry into this file and cut it off from its parent.
      loadPath={(categoryId) => `/api/category/${encodeURIComponent(categoryId)}/raw`}
      savePath={(categoryId) => `/api/category/${encodeURIComponent(categoryId || trimmedName)}`}
      defaultItem={DEFAULT_NEW_CATEGORY}
      item={item}
      setItem={setItem}
      validate={() =>
        Boolean(item) &&
        (!isNew || CATEGORY_KEY_RE.test(trimmedName)) &&
        (!needsIdentity || (hasFirmwares && hasVehicleTypes))
      }
      menu={<SettingsMenu />}
      breadcrumbs={['Category', id ?? 'New']}
    >
      {item && (
        <Accordion defaultExpanded={isNew || needsIdentity}>
          <AccordionSummary expandIcon={<ExpandMoreIcon />}>
            <Typography variant="subtitle1">Category</Typography>
          </AccordionSummary>
          <AccordionDetails className={classes.details}>
            {isNew && (
              <>
                <TextField
                  required
                  label="Name"
                  value={categoryName}
                  error={nameInvalid}
                  helperText={
                    nameInvalid
                      ? 'Use only letters, digits, and underscores (e.g. px4_custom)'
                      : 'File key in config/devices/interfaces/<name>.yaml'
                  }
                  onChange={(e) => setCategoryName(e.target.value)}
                />
                <SelectField
                  fullWidth
                  label="Extends (optional)"
                  data={existingCategories}
                  value={item.extends ?? ''}
                  keyGetter={(e) => e}
                  titleGetter={(e) => e}
                  onChange={(e) => handleExtendsChange(e.target.value)}
                />
              </>
            )}
            {!isNew && item.extends && (
              <Typography variant="body2" color="text.secondary">
                Extends <b>{item.extends}</b>: only what this category changes is listed below;
                everything else comes from {item.extends}.
              </Typography>
            )}
            <FormControl fullWidth required={needsIdentity}>
              <InputLabel>Firmwares</InputLabel>
              <Select
                multiple
                label="Firmwares"
                value={item.firmwares ?? []}
                onChange={(e) => handleListChange('firmwares', e.target.value)}
                renderValue={(selected) =>
                  selected.map((key) => FIRMWARE_LABELS[key] ?? key).join(', ')
                }
              >
                {Object.entries(FIRMWARE_LABELS).map(([key, label]) => (
                  <MenuItem key={key} value={key}>
                    {label}
                  </MenuItem>
                ))}
              </Select>
              <FormHelperText>
                {needsIdentity
                  ? 'Required when not extending another category'
                  : 'Optional: leave empty to inherit from parent'}
              </FormHelperText>
            </FormControl>
            <FormControl fullWidth required={needsIdentity}>
              <InputLabel>Vehicle types</InputLabel>
              <Select
                multiple
                label="Vehicle types"
                value={item.vehicleTypes ?? []}
                onChange={(e) => handleListChange('vehicleTypes', e.target.value)}
                renderValue={(selected) =>
                  selected.map((key) => VEHICLE_TYPE_LABELS[key] ?? key).join(', ')
                }
              >
                {Object.entries(VEHICLE_TYPE_LABELS).map(([key, label]) => (
                  <MenuItem key={key} value={key}>
                    {label}
                  </MenuItem>
                ))}
              </Select>
              <FormHelperText>
                {needsIdentity
                  ? 'Required when not extending another category'
                  : 'Optional: leave empty to inherit from parent'}
              </FormHelperText>
            </FormControl>
          </AccordionDetails>
        </Accordion>
      )}
      {catalog &&
        item &&
        BLOCKS.map((section) => (
          <EndpointSection
            key={section.block}
            {...section}
            item={item}
            setItem={setItem}
            options={catalog[section.block] ?? {}}
          />
        ))}
    </EditItemView>
  );
};

export default SettingsCategoryPageEdit;
