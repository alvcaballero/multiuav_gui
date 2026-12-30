/**
 * Planning Service
 *
 * Contiene toda la lógica de negocio relacionada con planning y gestión de puntos.
 * Separada del componente UI para mejor testabilidad y reutilización.
 */

/**
 * Tipos de objetivo disponibles
 */
const OBJETIVO_TYPES = {
  PATH_OBJECT: 'path-object',
  OBJECT: 'object',
  POINT: 'point',
  PATH: 'path',
  AREA: 'area',
};

/** Name of one shape for the mission types whose targets are drawn vertex by vertex; undefined for the rest. */
const SHAPE_NAMES = { [OBJETIVO_TYPES.PATH]: 'Line', [OBJETIVO_TYPES.AREA]: 'Area' };
export const shapeName = (objetivoType) => SHAPE_NAMES[objetivoType];

const DRAWN_PREFIX = 'drawn-';

/** The number of the next shape to draw: one more than the last one in the list. */
export const nextShapeNumber = (locations) =>
  1 +
  Math.max(
    0,
    ...(locations ?? []).map((group) => {
      const groupId = String(group.items?.[0]?.groupId ?? '');
      return groupId.startsWith(DRAWN_PREFIX) ? Number(groupId.slice(DRAWN_PREFIX.length)) : 0;
    }),
  );

export const shapeGroupId = (number) => `${DRAWN_PREFIX}${number}`;

/** A clicked point as a vertex of the shape being drawn, whatever it was clicked on (an element or empty map). */
export const asShapeVertex = (point, objetivoType, number) => ({
  ...point,
  groupId: shapeGroupId(number),
  groupName: `${shapeName(objetivoType)} ${number}`,
});

const COORD_EPS = 1e-6;

const isSamePoint = (a, b) =>
  Math.abs(Number(a.latitude) - Number(b.latitude)) < COORD_EPS &&
  Math.abs(Number(a.longitude) - Number(b.longitude)) < COORD_EPS;

const hasPoint = (locations, point) =>
  locations.some((group) => (group.items ?? []).some((item) => isSamePoint(item, point)));

/**
 * Gestiona la adición de puntos a la lista de localizaciones según el tipo de objetivo.
 *
 * @param {Array} locations - Array actual de localizaciones (no se muta)
 * @param {Object} point - Punto a agregar con {latitude, longitude, groupId?}
 * @param {string} objetivoType - Tipo de objetivo ('path-object', 'object', 'point', 'path', 'area')
 * @param {number} powerTowerTypeId - id del ElementType 'Power-Tower' (catálogo dinámico, ver useMarkerTypes)
 * @returns {Array} Nuevo array de localizaciones con el punto agregado
 */
export const manageLocationPoints = (locations, point, objetivoType, powerTowerTypeId) => {
  // Evitar duplicar el mismo target/punto si se vuelve a hacer clic o seleccionar.
  // Dos líneas o áreas distintas sí pueden compartir un vértice: ahí solo cuenta la propia.
  const candidates = shapeName(objetivoType)
    ? locations.filter((group) => group.items?.[0]?.groupId === point.groupId)
    : locations;
  if (hasPoint(candidates, point)) {
    return locations;
  }

  // Crear copia para no mutar el original
  const newLocations = [...locations];

  switch (objetivoType) {
    case OBJETIVO_TYPES.PATH_OBJECT:
    case OBJETIVO_TYPES.PATH:
    case OBJETIVO_TYPES.AREA:
      return managePathObjectPoints(newLocations, point, powerTowerTypeId);

    case OBJETIVO_TYPES.OBJECT:
      return manageObjectPoints(newLocations, point, powerTowerTypeId);

    case OBJETIVO_TYPES.POINT:
      return managePointPoints(newLocations, point, powerTowerTypeId);

    default:
      console.warn(`Unknown objetivo type: ${objetivoType}`);
      return newLocations;
  }
};

/**
 * Gestiona puntos para objetivos de tipo 'path-object', 'path' y 'area'
 * Agrupa puntos por groupId en el mismo elemento
 *
 * @private
 */
const managePathObjectPoints = (locations, point, powerTowerTypeId) => {
  // Si no hay localizaciones, crear la primera
  if (locations.length === 0) {
    return [createNewElement(point, powerTowerTypeId)];
  }

  // Buscar si ya existe un elemento con el mismo groupId
  const existingRouteIndex = locations.findIndex(
    (element) => element.items[0]?.groupId === point.groupId,
  );

  if (existingRouteIndex === -1) {
    // No existe, crear nuevo elemento
    return [...locations, createNewElement(point, powerTowerTypeId)];
  } else {
    // Ya existe, agregar punto al elemento existente
    const updatedLocations = [...locations];
    updatedLocations[existingRouteIndex] = {
      ...updatedLocations[existingRouteIndex],
      items: [...updatedLocations[existingRouteIndex].items, point],
    };
    return updatedLocations;
  }
};

/**
 * Gestiona puntos para objetivos de tipo 'object'
 * Cada punto crea un nuevo elemento
 *
 * @private
 */
const manageObjectPoints = (locations, point, powerTowerTypeId) => {
  return [...locations, createNewElement(point, powerTowerTypeId)];
};

/**
 * Gestiona puntos para objetivos de tipo 'point'
 * Cada punto crea un nuevo elemento
 *
 * @private
 */
const managePointPoints = (locations, point, powerTowerTypeId) => {
  return [...locations, createNewElement(point, powerTowerTypeId)];
};

/**
 * Crea un nuevo elemento de tipo Power Tower
 *
 * @private
 * @param {Object} point - Punto inicial del elemento
 * @param {number} powerTowerTypeId - id del ElementType 'Power-Tower'
 * @returns {Object} Nuevo elemento con estructura estándar
 */
const createNewElement = (point, powerTowerTypeId) => {
  return {
    type: point.typeId ?? powerTowerTypeId,
    name: point.groupName || 'Elements',
    linea: true,
    items: [point],
  };
};

/**
 * Sincroniza `missionRequest.loc` cuando se editan o mueven targets en `markers.elements`.
 * Si un target seleccionado cambió de coordenadas o nombre, actualiza la copia en `loc`.
 * Si fue eliminado, lo quita de `loc` (y elimina grupos que queden vacíos).
 */
export const syncLocationsWithElements = (locations, prevElements = [], nextElements = []) => {
  if (!Array.isArray(locations) || locations.length === 0) return locations;

  const findInElements = (elements, locItem) => {
    for (let gIdx = 0; gIdx < elements.length; gIdx++) {
      const items = elements[gIdx]?.items ?? [];
      for (let iIdx = 0; iIdx < items.length; iIdx++) {
        if (isSamePoint(items[iIdx], locItem)) {
          return { gIdx, iIdx, group: elements[gIdx], item: items[iIdx] };
        }
      }
    }
    return null;
  };

  const findCounterpart = (prevMatch) => {
    const { gIdx, iIdx, group: prevGroup, item: prevItem } = prevMatch;
    const prevStableId = prevItem.id ?? prevItem.itemId;

    // 1. Prefer stable id match across nextElements
    if (prevStableId != null) {
      for (let ng = 0; ng < nextElements.length; ng++) {
        const items = nextElements[ng]?.items ?? [];
        for (let ni = 0; ni < items.length; ni++) {
          const candidateId = items[ni].id ?? items[ni].itemId;
          if (candidateId === prevStableId) {
            return { group: nextElements[ng], item: items[ni] };
          }
        }
      }
      // Had a stable id and it's gone → target was deleted
      return null;
    }

    // 2. Fallback to same (gIdx, iIdx) when group & item count didn't shrink
    const nextGroup = nextElements[gIdx];
    if (
      nextGroup &&
      (nextGroup.items?.length ?? 0) === (prevGroup.items?.length ?? 0) &&
      nextGroup.items[iIdx]
    ) {
      return { group: nextGroup, item: nextGroup.items[iIdx] };
    }
    return null;
  };

  let changed = false;
  const nextLocations = locations
    .map((locGroup) => {
      const nextItems = [];
      (locGroup.items ?? []).forEach((locItem) => {
        if (locItem.type === 'point') {
          nextItems.push(locItem);
          return;
        }
        const prevMatch = findInElements(prevElements, locItem);
        if (!prevMatch) {
          nextItems.push(locItem);
          return;
        }
        const counterpart = findCounterpart(prevMatch);
        if (!counterpart) {
          changed = true;
          return;
        }
        const { item: nextItem } = counterpart;
        if (!isSamePoint(locItem, nextItem) || (nextItem.name && nextItem.name !== locItem.name)) {
          changed = true;
          nextItems.push({
            ...locItem,
            latitude: nextItem.latitude,
            longitude: nextItem.longitude,
            ...(nextItem.name ? { name: nextItem.name } : {}),
          });
        } else {
          nextItems.push(locItem);
        }
      });
      return { ...locGroup, items: nextItems };
    })
    .filter((locGroup) => locGroup.items.length > 0);

  return changed ? nextLocations : locations;
};

/**
 * Transforma locations a formato de API
 *
 * @param {Array} locations - Array de locations
 * @returns {Array} Locations transformadas para la API
 */
export const transformLocationsForAPI = (locations) => {
  return locations.map((group) => ({
    name: group.name,
    items: group.items.map((element) => ({
      latitude: element.latitude,
      longitude: element.longitude,
    })),
  }));
};

/**
 * Valida que no haya dispositivos duplicados en assignments
 *
 * @param {Array} assignments - Array de assignments
 * @returns {Object} { isValid: boolean, duplicates: Array, errorMsg: string }
 */
export const validateUniqueDevices = (assignments) => {
  const deviceIds = assignments.flatMap((assignment) =>
    assignment.device.id !== '' ? [assignment.device.id] : [],
  );

  const hasDuplicates = deviceIds.some((id, index, list) => list.indexOf(id) !== index);

  if (hasDuplicates) {
    const duplicates = deviceIds.filter((id, index, list) => list.indexOf(id) !== index);
    const uniqueDuplicates = [...new Set(duplicates)];

    return {
      isValid: false,
      duplicates: uniqueDuplicates,
      errorMsg: `Device(s) repeated: ${uniqueDuplicates.join(', ')}. Please assign different devices to each base.`,
    };
  }

  return {
    isValid: true,
    duplicates: [],
    errorMsg: '',
  };
};
