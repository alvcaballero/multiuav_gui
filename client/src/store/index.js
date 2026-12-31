import { combineReducers, configureStore } from '@reduxjs/toolkit';
import { errorsReducer as errors } from './errors';
import { devicesReducer as devices } from './devices';
import { missionReducer as mission } from './mission';
import { sessionReducer as session } from './session';
import { eventsReducer as events } from './events';
import { geofencesReducer as geofences } from './geofences';
import { chatReducer as chat } from './chat';
import { activeMissionsReducer as activeMissions } from './activeMissions';
import { schedulesReducer as schedules } from './schedules';
import { supervisionReducer as supervision } from './supervision';

import throttleMiddleware from './throttleMiddleware';
import { saveScene3dOrigin } from './scene3dOrigin';

const reducer = combineReducers({
  errors,
  devices,
  mission,
  session,
  events,
  geofences,
  chat,
  activeMissions,
  schedules,
  supervision,
});

export { errorsActions } from './errors';
export { devicesActions } from './devices';
export { eventsActions } from './events';
export { missionActions } from './mission';
export { sessionActions } from './session';
export { geofencesActions } from './geofences';
export { chatActions } from './chat';
export { activeMissionsActions, getCommandBlock } from './activeMissions';
export { schedulesActions } from './schedules';
export { supervisionActions } from './supervision';

// Export selectors
export * as sessionSelectors from './sessionSelectors';

// Export migration helpers
export { planningToLegacy, migratePlanning, migrateMarkers } from './sessionMigration';

const store = configureStore({
  reducer,
  middleware: (getDefaultMiddleware) => getDefaultMiddleware().concat(throttleMiddleware),
});

// The reducer stays pure: the 3D origin is written from here, only when it actually changed.
let lastScene3dOrigin = store.getState().session.scene3d.origin;
store.subscribe(() => {
  const origin = store.getState().session.scene3d.origin;
  if (origin === lastScene3dOrigin) return;
  lastScene3dOrigin = origin;
  saveScene3dOrigin(origin);
});

export { store };
