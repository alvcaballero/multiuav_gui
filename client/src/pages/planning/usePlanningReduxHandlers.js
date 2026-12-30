import { useCallback, useMemo } from 'react';

import { sessionActions } from '../../store';
import {
  asShapeVertex,
  manageLocationPoints,
  shapeName,
  syncLocationsWithElements,
} from '../../common/util/planningService';
import { POWER_TOWER_TYPE_NAME, useMarkerTypes } from '../../common/util/useMarkerTypes';

export const usePlanningReduxHandlers = ({
  dispatch,
  markers,
  missionRequest,
  missionRequestRef,
  shapeNumber, // the line or area being drawn: a click adds a vertex to it
}) => {
  const { types: markerTypes } = useMarkerTypes();
  // 'Power-Tower' is the default type for a line drawn via addLocations
  // (path-object/object/point) — resolved by name since the catalog's PK is
  // an opaque autoincrement id, not a stable slug.
  const powerTowerTypeId = useMemo(
    () => markerTypes.find((type) => type.name === POWER_TOWER_TYPE_NAME)?.id,
    [markerTypes],
  );

  const setMarkersBase = useCallback(
    (value, meta = {}) => {
      dispatch(sessionActions.updateMarker({ ...markers, bases: value }));

      if (meta.meth === 'del' && meta.id) {
        const newAssignments = (missionRequest.assignments || []).filter(
          (a) => a.baseId !== meta.id,
        );
        dispatch(sessionActions.updatePlanning({ ...missionRequest, assignments: newAssignments }));
      }
    },
    [dispatch, markers, missionRequest],
  );

  const setMarkersElements = useCallback(
    (value) => {
      const syncedLoc = syncLocationsWithElements(
        missionRequestRef.current.loc,
        markers.elements,
        value,
      );
      dispatch(sessionActions.updateMarker({ ...markers, elements: value }));
      if (syncedLoc !== missionRequestRef.current.loc) {
        dispatch(sessionActions.updatePlanning({ ...missionRequestRef.current, loc: syncedLoc }));
      }
    },
    [dispatch, markers, missionRequestRef],
  );

  const SetMapMarkers = useCallback(
    (value) => {
      const syncedLoc = syncLocationsWithElements(
        missionRequestRef.current.loc,
        markers.elements,
        value.elements,
      );
      dispatch(sessionActions.updateMarker(value));
      if (syncedLoc !== missionRequestRef.current.loc) {
        dispatch(sessionActions.updatePlanning({ ...missionRequestRef.current, loc: syncedLoc }));
      }
    },
    [dispatch, markers.elements, missionRequestRef],
  );

  const setLocations = useCallback(
    (value) => dispatch(sessionActions.updatePlanning({ ...missionRequest, loc: value })),
    [dispatch, missionRequest],
  );

  const addLocations = useCallback(
    (value) => {
      let nextLoc = structuredClone(missionRequestRef.current.loc);
      const objetivoType = missionRequestRef.current.objetivo.type;
      // A whole group (an array) is a line or an area of its own; one point is a vertex of the one being drawn.
      const single = shapeName(objetivoType)
        ? (point) => asShapeVertex(point, objetivoType, shapeNumber)
        : (point) => point;
      const points = Array.isArray(value) ? value : [single(value)];
      points.forEach((point) => {
        nextLoc = manageLocationPoints(nextLoc, point, objetivoType, powerTowerTypeId);
      });
      dispatch(sessionActions.updatePlanning({ ...missionRequestRef.current, loc: nextLoc }));
    },
    [dispatch, missionRequestRef, powerTowerTypeId, shapeNumber],
  );

  const setBaseSettings = useCallback(
    (assignments) => dispatch(sessionActions.updatePlanning({ ...missionRequest, assignments })),
    [dispatch, missionRequest],
  );

  const updateObjetive = useCallback(
    (newObjetive) => {
      const nextRequest = structuredClone(missionRequestRef.current);
      nextRequest.objetivo = newObjetive;
      if (newObjetive.type !== missionRequestRef.current.objetivo.type) nextRequest.loc = [];
      dispatch(sessionActions.updatePlanning(nextRequest));
    },
    [dispatch, missionRequestRef],
  );

  return {
    setMarkersBase,
    setMarkersElements,
    SetMapMarkers,
    setLocations,
    addLocations,
    setBaseSettings,
    updateObjetive,
  };
};
