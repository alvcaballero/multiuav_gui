import { useMemo } from 'react';
import { Box, Chip, IconButton, List, ListItem, Stack, Tooltip, Typography } from '@mui/material';
import DeleteIcon from '@mui/icons-material/Delete';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import { map } from '../../map/core/mapInstance';
import { useMarkerTypes } from '../util/useMarkerTypes';

const COORD_EPS = 1e-6;

const formatCoords = (lat, lon) => `${Number(lat ?? 0).toFixed(5)}, ${Number(lon ?? 0).toFixed(5)}`;

const flyToPoint = (lat, lon) => {
  if (!Number.isFinite(Number(lat)) || !Number.isFinite(Number(lon))) return;
  if (map?.getContainer()?.isConnected) {
    map.flyTo({ center: [Number(lon), Number(lat)], zoom: Math.max(map.getZoom(), 16) });
  }
};

const isSamePoint = (a, b) =>
  Math.abs(Number(a.latitude) - Number(b.latitude)) < COORD_EPS &&
  Math.abs(Number(a.longitude) - Number(b.longitude)) < COORD_EPS;

const SelectList = ({ Data, setData, markersElements = [] }) => {
  const { types: markerTypes } = useMarkerTypes();
  const editable = typeof setData === 'function';
  const groups = Array.isArray(Data) ? Data : [];

  const typeNameById = useMemo(
    () => new Map(markerTypes.map((t) => [t.id, t.name])),
    [markerTypes],
  );

  // Resolve target's real name and type from markersElements when clicked on map (where only title/lat/lon may be stored)
  const resolveTargetInfo = (element, group) => {
    let matchedGroup = null;
    let matchedItem = null;
    if (element.type !== 'point' && markersElements.length > 0) {
      for (const g of markersElements) {
        const found = (g.items ?? []).find((it) => isSamePoint(it, element));
        if (found) {
          matchedGroup = g;
          matchedItem = found;
          break;
        }
      }
    }
    const label = matchedItem?.name || element.name || element.title || null;
    const rawType = matchedGroup?.type ?? element.typeId ?? group?.type;
    const typeName =
      element.type === 'point'
        ? null
        : (typeNameById.get(rawType) ?? (typeof rawType === 'string' ? rawType : null));
    return { label, typeName };
  };

  if (groups.length === 0) {
    return (
      <Typography variant="caption" color="text.disabled" sx={{ display: 'block', py: 0.5 }}>
        No targets selected yet.
      </Typography>
    );
  }

  const deleteGroup = (groupIndex) => {
    if (!editable) return;
    const next = structuredClone(groups);
    next.splice(groupIndex, 1);
    setData(next);
  };

  const deleteElement = (groupIndex, itemIndex) => {
    if (!editable) return;
    const next = structuredClone(groups);
    next[groupIndex].items.splice(itemIndex, 1);
    if (next[groupIndex].items.length === 0) {
      next.splice(groupIndex, 1);
    }
    setData(next);
  };

  const hasAnyMultiGroup = groups.some((g) => (g.items?.length ?? 0) > 1);

  const renderRow = ({ key, index, element, group, divider, onDelete, showTypeInline }) => {
    const { label, typeName } = resolveTargetInfo(element, group);
    const coords = formatCoords(element.latitude, element.longitude);
    const isFreePoint = !label;

    return (
      <ListItem
        key={key}
        divider={divider}
        sx={{
          py: 0.4,
          px: 1,
          pr: editable ? 7.5 : 4.5,
          minHeight: 32,
        }}
        secondaryAction={
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.25 }}>
            <Tooltip title={`Center map (${coords})`}>
              <IconButton
                size="small"
                sx={{ p: 0.3 }}
                onClick={() => flyToPoint(element.latitude, element.longitude)}
              >
                <MyLocationIcon sx={{ fontSize: 15 }} />
              </IconButton>
            </Tooltip>
            {editable && (
              <Tooltip title="Remove">
                <IconButton size="small" sx={{ p: 0.3 }} onClick={onDelete}>
                  <DeleteIcon sx={{ fontSize: 15 }} />
                </IconButton>
              </Tooltip>
            )}
          </Box>
        }
      >
        <Tooltip title={isFreePoint ? 'Free point' : coords} placement="left">
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 0.75, minWidth: 0, flex: 1 }}>
            <Typography
              variant="caption"
              color="text.disabled"
              sx={{ fontVariantNumeric: 'tabular-nums', minWidth: 18, flexShrink: 0 }}
            >
              {`${index + 1}.`}
            </Typography>
            <Typography
              variant="body2"
              noWrap
              sx={{
                fontSize: '0.8rem',
                fontFamily: isFreePoint ? 'monospace' : 'inherit',
                minWidth: 0,
              }}
            >
              {isFreePoint ? coords : label}
            </Typography>
            {showTypeInline && typeName && (
              <Typography
                variant="caption"
                color="text.secondary"
                noWrap
                sx={{ fontSize: '0.7rem', flexShrink: 0 }}
              >
                {`· ${typeName}`}
              </Typography>
            )}
          </Box>
        </Tooltip>
      </ListItem>
    );
  };

  if (!hasAnyMultiGroup) {
    return (
      <List
        dense
        disablePadding
        sx={{
          border: 1,
          borderColor: 'divider',
          borderRadius: 1,
          overflow: 'hidden',
        }}
      >
        {groups.map((group, groupIndex) => {
          const element = group.items?.[0];
          if (!element) return null;
          return renderRow({
            key: `${element.id ?? element.title ?? 'pt'}-${element.latitude}-${element.longitude}-${groupIndex}`,
            index: groupIndex,
            element,
            group,
            divider: groupIndex < groups.length - 1,
            onDelete: () => deleteGroup(groupIndex),
            showTypeInline: true,
          });
        })}
      </List>
    );
  }

  return (
    <Stack spacing={1}>
      {groups.map((group, groupIndex) => {
        const items = group.items ?? [];
        const groupTitle =
          group.name && group.name !== 'Elements' ? group.name : `Group ${groupIndex + 1}`;
        const firstInfo = items[0] ? resolveTargetInfo(items[0], group) : { typeName: null };
        const groupTypeName = firstInfo.typeName ?? typeNameById.get(group.type) ?? null;

        return (
          <Box
            key={`${groupTitle}-${groupIndex}`}
            sx={{
              border: 1,
              borderColor: 'divider',
              borderRadius: 1,
              overflow: 'hidden',
            }}
          >
            <Box
              sx={{
                display: 'flex',
                alignItems: 'center',
                gap: 0.75,
                px: 1,
                py: 0.4,
                bgcolor: 'action.hover',
                borderBottom: items.length > 0 ? 1 : 0,
                borderColor: 'divider',
              }}
            >
              <Typography variant="caption" noWrap sx={{ fontWeight: 600 }}>
                {groupTitle}
              </Typography>
              {groupTypeName && (
                <Typography
                  variant="caption"
                  color="text.secondary"
                  noWrap
                  sx={{ fontSize: '0.7rem', flex: 1, minWidth: 0 }}
                >
                  {`· ${groupTypeName}`}
                </Typography>
              )}
              {!groupTypeName && <Box sx={{ flex: 1 }} />}
              <Chip
                size="small"
                variant="outlined"
                label={`${items.length}`}
                sx={{ height: 18, fontSize: '0.68rem', flexShrink: 0 }}
              />
              {editable && (
                <Tooltip title="Remove group">
                  <IconButton
                    size="small"
                    sx={{ p: 0.25, flexShrink: 0 }}
                    onClick={() => deleteGroup(groupIndex)}
                  >
                    <DeleteIcon sx={{ fontSize: 15 }} />
                  </IconButton>
                </Tooltip>
              )}
            </Box>

            <List dense disablePadding>
              {items.map((element, itemIndex) =>
                renderRow({
                  key: `${element.id ?? element.title ?? 'el'}-${element.latitude}-${element.longitude}-${itemIndex}`,
                  index: itemIndex,
                  element,
                  group,
                  divider: itemIndex < items.length - 1,
                  onDelete: () => deleteElement(groupIndex, itemIndex),
                  showTypeInline: false,
                }),
              )}
            </List>
          </Box>
        );
      })}
    </Stack>
  );
};

export default SelectList;
