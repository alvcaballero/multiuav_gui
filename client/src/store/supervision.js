import { createSlice } from '@reduxjs/toolkit';
import {
  applyIncidentEvent,
  mergeDecisions,
  seedIncidents,
  upsertDecision,
} from '../common/util/supervisionRules';

// What supervising a mission in flight needs: failure decisions (server `MissionDecision` rows), open incidents, the
// orders given here with what each vehicle did, and the dialog `SupervisionHost` shows. `updatedAt` and `requestedAt`
// are this browser's clock.
const { reducer: supervisionReducer, actions: supervisionActions } = createSlice({
  name: 'supervision',
  initialState: {
    decisions: {},
    incidents: {},
    // { 'task:<id>' | 'mission:<id>': { requestId, order, pending, result, results, warnings, error } }
    orders: {},
    coverage: {}, // by mission
    supports: {}, // by device: { pause, resume, abort: 'return_home' | 'stop_only' | false }
    // { type: 'confirm' | 'relief' | 'obstacle', ... }
    dialog: null,
  },
  reducers: {
    upsertDecision(state, { payload }) {
      state.decisions = upsertDecision(state.decisions, payload.row, payload.now);
    },
    setPendingDecisions(state, { payload }) {
      state.decisions = mergeDecisions(
        state.decisions,
        payload.rows,
        payload.requestedAt,
        payload.now,
      );
    },
    incidentEvents(state, { payload }) {
      for (const event of payload.events) {
        state.incidents = applyIncidentEvent(state.incidents, event, payload.now);
      }
    },
    missionStatus(state, { payload }) {
      const { status, requestedAt, now } = payload;
      const missionId = status.mission.id;
      state.incidents = seedIncidents(
        state.incidents,
        missionId,
        status.openIncidents,
        requestedAt,
        now,
      );
      state.coverage[missionId] = status.coverage;
      for (const device of status.devices) state.supports[device.deviceId] = device.supports;
    },
    orderStarted(state, { payload: { key, order, requestId } }) {
      state.orders[key] = { order, requestId, pending: true };
    },
    // Only the last order given on a key writes: an abort overtakes a pause still waiting.
    orderFinished(state, { payload: { key, requestId, ...outcome } }) {
      const entry = state.orders[key];
      if (entry?.requestId !== requestId) return;
      state.orders[key] = { order: entry.order, requestId, pending: false, ...outcome };
    },
    // The part of a mission order's answer for one task: an order given on that task afterwards keeps its place.
    taskResult(state, { payload: { key, order, requestId, result } }) {
      if (state.orders[key]?.requestId > requestId) return;
      state.orders[key] = { order, requestId, pending: false, result };
    },
    dismissOrder(state, { payload }) {
      delete state.orders[payload];
    },
    // A confirmed order is old news soon, and next to a later state it misleads. Newer orders stay.
    expireOrder(state, { payload: requestId }) {
      for (const [key, entry] of Object.entries(state.orders)) {
        if (entry.requestId === requestId) delete state.orders[key];
      }
    },
    openDialog(state, { payload }) {
      state.dialog = payload;
    },
    closeDialog(state) {
      state.dialog = null;
    },
  },
});

export { supervisionReducer, supervisionActions };
