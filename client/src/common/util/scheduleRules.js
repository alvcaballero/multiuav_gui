// What a schedule (server `MissionSchedule`) says and allows, and the date the operator types turned into the one the
// server takes. Pure, so server/test can run it (the client has no test runner): imports carry their `.js`.

import { planBlock } from './commandRule.js';

export const SCHEDULE_STATUS = {
  PLANNING: 'planning',
  SCHEDULED: 'scheduled',
  AWAITING: 'awaiting_confirmation',
  CONFIRMED: 'confirmed',
  LAUNCHING: 'launching',
  LAUNCHED: 'launched',
  MISSED: 'missed',
  CANCELLED: 'cancelled',
  ERROR: 'error',
};

const STATUS_TEXT = {
  planning: 'Being planned',
  scheduled: 'Scheduled',
  awaiting_confirmation: 'Waiting for your confirmation',
  confirmed: 'Confirmed',
  launching: 'Launching',
  launched: 'Launched',
  missed: 'Missed',
  cancelled: 'Cancelled',
  error: 'Error',
};

export const scheduleStatusText = (status) => STATUS_TEXT[status] ?? status ?? 'unknown';

export const DEFAULT_TOLERANCE_MIN = 5;

const { PLANNING, SCHEDULED, AWAITING, CONFIRMED, LAUNCHING } = SCHEDULE_STATUS;
const OPEN = [PLANNING, SCHEDULED, AWAITING, CONFIRMED, LAUNCHING];
const CHANGEABLE = [SCHEDULED, AWAITING, CONFIRMED];

export const isOpenSchedule = (row) => OPEN.includes(row.status);
export const isWaitingForPerson = (row) => row.status === AWAITING;

/** A request whose plan is ready but may not fly on its own: no takeoff time, confirming flies it now. */
export const isApproval = (row) => !row.scheduledAt;

const expired = (row, now) => Boolean(row.expiresAt) && new Date(row.expiresAt).getTime() <= now;

/**
 * What the operator may do with a row.
 * @param {object} row
 * @param {number} [now]
 */
export const scheduleActions = (row, now = Date.now()) => ({
  // An agenda row may be confirmed ahead of time: the takeoff keeps its hour.
  confirm:
    row.planId != null &&
    (row.status === AWAITING || (row.status === SCHEDULED && !isApproval(row))) &&
    !expired(row, now),
  edit: !isApproval(row) && CHANGEABLE.includes(row.status),
  cancel: row.status === PLANNING || CHANGEABLE.includes(row.status),
  replan: row.requestId != null && CHANGEABLE.includes(row.status),
  extend: isApproval(row) && row.status === AWAITING,
});

// What the operator was looking at when the confirmation opened.
export const confirmSnapshot = (row) => ({
  planId: row?.planId,
  scheduledAt: row?.scheduledAt,
  toleranceS: row?.toleranceS,
  autoLaunch: row?.autoLaunch,
});

/**
 * Why the schedule cannot be confirmed now, or null if it can: the plan on screen rule, plus the row's own state.
 * @param {object} args
 * @param {object|undefined} args.row
 * @param {object} args.editor `state.mission`
 * @param {object} [args.expected] `confirmSnapshot` of the row when the confirmation opened
 * @param {number} [args.now]
 * @returns {string|null}
 */
export const confirmBlock = ({ row, editor, expected, now = Date.now() }) => {
  if (!row) return 'This schedule no longer exists';
  if (!scheduleActions(row, now).confirm) {
    return expired(row, now) ? 'The approval expired' : 'This schedule cannot be confirmed now';
  }
  const changed =
    expected &&
    Object.entries(confirmSnapshot(row)).some(([key, value]) => expected[key] !== value);
  if (changed) return 'The schedule changed: check it and confirm again';
  return planBlock(row.planId, editor);
};

/**
 * Why "Launch" (or scheduling) the plan on screen cannot be done, or null. `expectedRoute` is the `route` that was
 * on screen when the confirmation opened.
 */
export const screenPlanBlock = (editor, expectedRoute) => {
  if (editor.route.length === 0) return 'No plan on screen';
  if (expectedRoute && editor.route !== expectedRoute) {
    return 'The plan on screen changed: check it and try again';
  }
  return null;
};

const time = (value) => new Date(value).getTime();

const dayKey = (value) => {
  const date = new Date(value);
  const two = (n) => String(n).padStart(2, '0');
  return `${date.getFullYear()}-${two(date.getMonth() + 1)}-${two(date.getDate())}`;
};

/**
 * The agenda as it is shown: first the approvals still open (the one expiring soonest on top), then everything else
 * by LOCAL day of its takeoff (a closed approval: of its creation), in time order.
 * @param {object[]} rows
 * @returns {{ approvals: object[], days: { day: string, rows: object[] }[] }}
 */
export const groupSchedules = (rows) => {
  const approvals = rows
    .filter((row) => isApproval(row) && isOpenSchedule(row))
    .sort((a, b) => time(a.expiresAt ?? a.createdAt) - time(b.expiresAt ?? b.createdAt));
  const when = (row) => row.scheduledAt ?? row.createdAt;
  const days = new Map();
  rows
    .filter((row) => !approvals.includes(row))
    .sort((a, b) => time(when(a)) - time(when(b)))
    .forEach((row) => {
      const day = dayKey(when(row));
      if (!days.has(day)) days.set(day, []);
      days.get(day).push(row);
    });
  return { approvals, days: [...days].map(([day, list]) => ({ day, rows: list })) };
};

/** The device names a plan flies, from its `missionData` (task graph or legacy routes). */
export const planVehicles = (missionData) => {
  const names = missionData?.tasks
    ? missionData.tasks.map((task) => task.device)
    : (missionData?.route ?? []).map((route) => route.uav);
  return [...new Set(names.filter(Boolean))];
};

/** `UTC+02:00`, the offset the browser's zone has at that instant. */
export const utcOffset = (date) => {
  const minutes = -date.getTimezoneOffset();
  const two = (n) => String(n).padStart(2, '0');
  const abs = Math.abs(minutes);
  return `${minutes < 0 ? '-' : '+'}${two(Math.floor(abs / 60))}:${two(abs % 60)}`;
};

/** The values of a `date` and a `time` input for an instant, in local time. */
export const localFields = (value) => {
  const date = new Date(value);
  const two = (n) => String(n).padStart(2, '0');
  return { date: dayKey(date), time: `${two(date.getHours())}:${two(date.getMinutes())}` };
};

/**
 * The local date and time the operator typed as ISO 8601 with its offset. Refused: what is not a date, an hour that
 * does not exist (the clocks jump over it) and the past. `repeated`: the hour happens twice (the clocks go back) and
 * the first one is meant.
 * @param {string} date `YYYY-MM-DD`
 * @param {string} clock `HH:MM`
 * @param {number} [now]
 * @returns {{ iso: string, at: Date, repeated: boolean }|{ error: string }}
 */
export const zonedDateTime = (date, clock, now = Date.now()) => {
  const day = /^(\d{4})-(\d{2})-(\d{2})$/.exec(date ?? '');
  const hour = /^(\d{2}):(\d{2})/.exec(clock ?? '');
  if (!day || !hour) return { error: 'Enter a date and a time' };
  const at = new Date(+day[1], +day[2] - 1, +day[3], +hour[1], +hour[2]);
  const typed = `${day[0]} ${hour[1]}:${hour[2]}`;
  const read = (value) => {
    const fields = localFields(value);
    return `${fields.date} ${fields.time}`;
  };
  // Date moves an impossible value (31 February, the skipped hour) to another one instead of refusing it.
  if (read(at) !== typed) return { error: 'That date or time does not exist here' };
  if (at.getTime() <= now) return { error: 'That time is in the past' };
  // The clocks go back one hour (half an hour in a few places).
  const repeated = [30, 60].some((minutes) => read(at.getTime() + minutes * 60000) === typed);
  return { iso: `${day[0]}T${hour[1]}:${hour[2]}:00${utcOffset(at)}`, at, repeated };
};

/**
 * The body of a schedule from what the dialog holds, or why it cannot be sent.
 * @returns {{ body: object, at: Date, repeated: boolean }|{ error: string }}
 */
export const scheduleBody = (
  { date, time: clock, toleranceMin, autoLaunch = false, replan },
  now = Date.now(),
) => {
  const when = zonedDateTime(date, clock, now);
  if (when.error) return when;
  const tolerance = Number(toleranceMin);
  if (!Number.isInteger(tolerance) || tolerance < 1) {
    return { error: 'The tolerance is a whole number of minutes, 1 or more' };
  }
  return {
    at: when.at,
    repeated: when.repeated,
    body: {
      scheduledAt: when.iso,
      toleranceS: tolerance * 60,
      autoLaunch: Boolean(autoLaunch),
      ...(replan !== undefined && { replan: Boolean(replan) }),
    },
  };
};
