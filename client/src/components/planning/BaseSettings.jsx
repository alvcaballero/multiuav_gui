import { useEffect, useState } from 'react';
import { useSelector } from 'react-redux';

import {
  Accordion,
  AccordionDetails,
  AccordionSummary,
  Box,
  Button,
  Chip,
  IconButton,
  Stack,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';

import ExpandMore from '@mui/icons-material/ExpandMore';
import DeleteIcon from '@mui/icons-material/Delete';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import AddIcon from '@mui/icons-material/Add';
import SelectField from '../../common/components/SelectField';
import { map } from '../../map/core/mapInstance';
import { useMarkerTypes } from '../../common/util/useMarkerTypes';
import { describeGeometry } from '../../common/components/GeometryFields';
import ItemParametersFields from '../../common/components/ItemParametersFields';
import OrientationFields from '../../common/components/OrientationFields';
import { baseLabel } from './baseLabel';

const EMPTY_SETTINGS = {};

// The fastest the assigned device may fly (its interface and its vehicle), as the server says; null until known.
const useMaxSpeed = (deviceId) => {
  const category = useSelector((state) => state.devices.items[deviceId]?.category);
  const [max, setMax] = useState({ deviceId: null, value: null });

  useEffect(() => {
    if (!category) return undefined;
    const controller = new AbortController();
    fetch(`/api/category/waypointparams/${category}?deviceId=${deviceId}`, {
      signal: controller.signal,
    })
      .then((response) => (response.ok ? response.json() : []))
      .then((params) =>
        setMax({ deviceId, value: params.find((p) => p.id === 'speed')?.max ?? null }),
      )
      .catch(() => {}); // the server limits the speed anyway
    return () => controller.abort();
  }, [category, deviceId]);

  return max.deviceId === deviceId ? max.value : null;
};

// The settings of the mission type for one assignment. A speed cannot be set above the device's maximum.
const MissionSettings = ({ schema, assignment, onChange }) => {
  const maxSpeed = useMaxSpeed(assignment?.device?.id);

  return (
    <Box>
      <Typography
        variant="caption"
        color="text.secondary"
        sx={{ display: 'block', mb: 0.75, fontWeight: 600 }}
      >
        Mission settings
      </Typography>
      <Box sx={{ display: 'grid', gridTemplateColumns: 'repeat(2, minmax(0, 1fr))', gap: 1 }}>
        {Object.keys(schema).map((actionKey) => {
          if (!schema[actionKey].name) return null;
          const max = actionKey.endsWith('_speed') ? maxSpeed : null;
          const limit = (value) => (max != null && value > max ? max : value);
          const value = limit(assignment?.settings?.[actionKey] ?? schema[actionKey].default);
          return (
            <TextField
              // Uncontrolled: remounted when the maximum arrives or changes, to show the limited value.
              key={`${actionKey}-${max}`}
              required
              fullWidth
              size="small"
              variant="outlined"
              label={schema[actionKey].name}
              type="number"
              defaultValue={value}
              helperText={max != null ? `Max ${max} m/s` : undefined}
              slotProps={{ htmlInput: { max: max ?? undefined } }}
              onBlur={(e) => {
                const typed = limit(+e.target.value);
                e.target.value = typed;
                onChange({ [actionKey]: typed });
              }}
            />
          );
        })}
      </Box>
    </Box>
  );
};

const BaseSettings = ({
  data,
  markers,
  param,
  defaultSettings = EMPTY_SETTINGS,
  setData,
  setMarkersBase,
  type = 'Base',
  goToBase = () => null,
}) => {
  const { types: markerTypes } = useMarkerTypes();
  const origin = useSelector((state) => state.session.scene3d.origin);
  const [expanded, setExpanded] = useState(false);

  const bases = markers?.bases ?? [];

  const handleChange = (panel) => (_, isExpanded) => {
    setExpanded(isExpanded ? panel : false);
  };

  const modifyData = (assignmentIndex, field, objvalue) => {
    const auxData = structuredClone(data);

    if (field === 'device') {
      auxData[assignmentIndex].device = { ...auxData[assignmentIndex].device, ...objvalue };
    } else if (field === 'settings') {
      auxData[assignmentIndex].settings = { ...auxData[assignmentIndex].settings, ...objvalue };
    }

    setData(auxData);
  };

  const updateBaseField = (index, patch) => {
    if (!setMarkersBase) return;
    const auxBases = structuredClone(bases);
    auxBases[index] = { ...auxBases[index], ...patch };
    setMarkersBase(auxBases, { meth: 'mod', index });
  };

  const addNewBase = () => {
    if (!setMarkersBase) return;
    const center = map?.getContainer()?.isConnected ? map.getCenter() : origin;
    const auxBases = structuredClone(bases);
    auxBases.push({ latitude: center.lat, longitude: center.lng });
    setMarkersBase(auxBases, { meth: 'add' });
  };

  const deleteBase = (index) => {
    if (!setMarkersBase) return;
    const deletedId = bases[index]?.id ?? bases[index]?.itemId;
    const auxBases = structuredClone(bases);
    auxBases.splice(index, 1);
    setMarkersBase(auxBases, { meth: 'del', id: deletedId });
  };

  return (
    <Stack spacing={1}>
      {bases.length === 0 && (
        <Typography variant="body2" color="text.secondary" sx={{ textAlign: 'center', py: 2 }}>
          No bases defined yet.
        </Typography>
      )}

      {bases.map((base, baseIndex) => {
        const rowKey = base.id ?? base.tempId ?? baseIndex;
        const assignmentIndex = base.id != null ? data.findIndex((a) => a.baseId === base.id) : -1;
        const assignment = assignmentIndex >= 0 ? data[assignmentIndex] : null;
        const isOpen = expanded === `base-${rowKey}`;

        const resolvedType = markerTypes.find((t) => t.id === base.typeId);
        const typeDefaultGeometry = resolvedType?.attributes?.geometry;
        const parameterDefs = resolvedType?.attributes?.parameterDefs;

        return (
          <Accordion key={rowKey} expanded={isOpen} onChange={handleChange(`base-${rowKey}`)}>
            <AccordionSummary expandIcon={<ExpandMore fontSize="small" />} component="div">
              <Typography variant="body2" noWrap sx={{ minWidth: 0, flex: 1 }}>
                {baseLabel(base, baseIndex, type)}
              </Typography>
              {assignment?.device?.name ? (
                <Chip
                  size="small"
                  color="primary"
                  variant="outlined"
                  label={assignment.device.name}
                  sx={{ height: 20, fontSize: '0.7rem', flexShrink: 0 }}
                />
              ) : (
                <Typography variant="caption" color="text.disabled" sx={{ flexShrink: 0 }}>
                  No UAV
                </Typography>
              )}
              <Tooltip title="Center map on base">
                <IconButton
                  size="small"
                  sx={{ p: 0.25, flexShrink: 0 }}
                  onClick={(e) => {
                    e.stopPropagation();
                    if (base.id != null) {
                      goToBase(base.id);
                    } else if (map?.getContainer()?.isConnected) {
                      map.flyTo({
                        center: [base.longitude, base.latitude],
                        zoom: Math.max(map.getZoom(), 16),
                      });
                    }
                  }}
                >
                  <MyLocationIcon fontSize="small" />
                </IconButton>
              </Tooltip>
              {setMarkersBase && (
                <Tooltip title="Delete base">
                  <IconButton
                    size="small"
                    sx={{ p: 0.25, flexShrink: 0 }}
                    onClick={(e) => {
                      e.stopPropagation();
                      deleteBase(baseIndex);
                    }}
                  >
                    <DeleteIcon fontSize="small" />
                  </IconButton>
                </Tooltip>
              )}
            </AccordionSummary>

            <AccordionDetails sx={{ display: 'flex', flexDirection: 'column', gap: 1.5 }}>
              {isOpen && (
                <>
                  {/* 1. Assignment: Device + Objective Settings */}
                  {base.id == null ? (
                    <Typography variant="caption" color="warning.main">
                      Save global bases first to assign a device to this new base.
                    </Typography>
                  ) : (
                    <Stack spacing={1.25}>
                      {param?.devices?.id && (
                        <SelectField
                          emptyValue={''}
                          fullWidth
                          size="small"
                          label="Assigned UAV"
                          value={assignment?.device?.id || ''}
                          endpoint="/api/devices"
                          keyGetter={(it) => String(it.id)}
                          titleGetter={(it) => `${it.name} - ${it.category}`}
                          onChange={(e, items) => {
                            const auxData = structuredClone(data);
                            const deviceId = e.target.value;
                            const selectedDevice = items.find((item) => +item.id === +deviceId);

                            if (assignmentIndex >= 0) {
                              auxData[assignmentIndex].device = {
                                id: deviceId,
                                name: deviceId === '' ? '' : selectedDevice?.name || '',
                              };
                            } else {
                              auxData.push({
                                baseId: base.id,
                                device: {
                                  id: deviceId,
                                  name: deviceId === '' ? '' : selectedDevice?.name || '',
                                },
                                settings: defaultSettings,
                              });
                            }

                            setData(auxData);
                          }}
                        />
                      )}

                      {param?.settings && Object.keys(param.settings).length > 0 && (
                        <MissionSettings
                          schema={param.settings}
                          assignment={assignment}
                          onChange={(patch) => {
                            if (assignmentIndex >= 0) {
                              modifyData(assignmentIndex, 'settings', patch);
                            }
                          }}
                        />
                      )}
                    </Stack>
                  )}

                  {/* 2. Collapsible Base geometry / position details */}
                  {setMarkersBase && (
                    <Accordion sx={{ bgcolor: 'action.hover' }}>
                      <AccordionSummary
                        expandIcon={<ExpandMore fontSize="small" />}
                        sx={{ minHeight: 36, '&.Mui-expanded': { minHeight: 36 } }}
                      >
                        <Typography variant="body2">Base details & position</Typography>
                      </AccordionSummary>
                      <AccordionDetails
                        sx={{ display: 'flex', flexDirection: 'column', gap: 1.25 }}
                      >
                        <TextField
                          fullWidth
                          size="small"
                          label="Name"
                          variant="outlined"
                          value={base.name ? base.name : ''}
                          onChange={(e) => updateBaseField(baseIndex, { name: e.target.value })}
                        />
                        <Box sx={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 1 }}>
                          <TextField
                            required
                            fullWidth
                            size="small"
                            label="Latitude"
                            type="number"
                            variant="outlined"
                            slotProps={{ htmlInput: { step: 0.0001 } }}
                            defaultValue={base.latitude}
                            onBlur={(e) =>
                              updateBaseField(baseIndex, { latitude: +e.target.value })
                            }
                          />
                          <TextField
                            required
                            fullWidth
                            size="small"
                            label="Longitude"
                            type="number"
                            variant="outlined"
                            slotProps={{ htmlInput: { step: 0.0001 } }}
                            defaultValue={base.longitude}
                            onBlur={(e) =>
                              updateBaseField(baseIndex, { longitude: +e.target.value })
                            }
                          />
                        </Box>

                        <Box>
                          <Typography
                            variant="caption"
                            color="text.secondary"
                            sx={{ display: 'block' }}
                          >
                            Geometry (from type)
                          </Typography>
                          <Typography variant="caption" color="text.secondary">
                            {typeDefaultGeometry
                              ? describeGeometry(typeDefaultGeometry)
                              : 'No geometry defined for this type.'}
                          </Typography>
                        </Box>

                        <OrientationFields
                          azimFront={base.azimFront}
                          onChangeAzimFront={(value) =>
                            updateBaseField(baseIndex, {
                              azimFront: Math.min(360, Math.max(0, +value)),
                            })
                          }
                        />

                        {parameterDefs && parameterDefs.length > 0 && (
                          <ItemParametersFields
                            parameterDefs={parameterDefs}
                            attributes={base.attributes}
                            onChange={(attributes) => updateBaseField(baseIndex, { attributes })}
                          />
                        )}
                      </AccordionDetails>
                    </Accordion>
                  )}
                </>
              )}
            </AccordionDetails>
          </Accordion>
        );
      })}

      {setMarkersBase && (
        <Button
          variant="outlined"
          size="small"
          fullWidth
          startIcon={<AddIcon fontSize="small" />}
          onClick={addNewBase}
          sx={{ mt: 0.5 }}
        >
          Add Base
        </Button>
      )}
    </Stack>
  );
};

export default BaseSettings;
