import { createSlice } from '@reduxjs/toolkit';
import { isOpenSchedule } from '../common/util/scheduleRules';

// Scheduled takeoffs and approvals (server `MissionSchedule` rows): fetched on every socket connection, then kept by `scheduleUpdated`.
const { reducer: schedulesReducer, actions: schedulesActions } = createSlice({
  name: 'schedules',
  initialState: {
    items: {},
    // What `ScheduleHost` shows, asked from any page: the confirmation of one row, or the dialog that schedules the
    // plan on screen.
    confirmId: null,
    planDialogOpen: false,
  },
  reducers: {
    setSchedules(state, action) {
      state.items = Object.fromEntries(action.payload.map((row) => [row.id, row]));
    },
    upsertSchedule(state, action) {
      const current = state.items[action.payload.id];
      // A closed row never opens again: this is an HTTP answer that arrived after the socket's newer update.
      if (current && !isOpenSchedule(current) && isOpenSchedule(action.payload)) return;
      state.items[action.payload.id] = action.payload;
    },
    openConfirm(state, action) {
      state.confirmId = action.payload;
    },
    closeConfirm(state) {
      state.confirmId = null;
    },
    openPlanDialog(state) {
      state.planDialogOpen = true;
    },
    closePlanDialog(state) {
      state.planDialogOpen = false;
    },
  },
});

export { schedulesReducer, schedulesActions };
