// Pure parts of the mission report, tested from server/test/client/test-mission-report-client.js.

/** From one date to another, as text ("1 h 4 min", "3 min 20 s"); null while it has not ended. */
export const formatElapsed = (from, to) => {
  if (!from || !to) return null;
  const seconds = Math.round((new Date(to) - new Date(from)) / 1000);
  if (!(seconds >= 0)) return null;
  const minutes = Math.floor(seconds / 60);
  if (minutes >= 60) return `${Math.floor(minutes / 60)} h ${minutes % 60} min`;
  return minutes > 0 ? `${minutes} min ${seconds % 60} s` : `${seconds} s`;
};

/** What a result measured: `[{ name, value }]`. */
export const measuresOf = (result) => (Array.isArray(result?.measures) ? result.measures : []);

const ALIVE_STATUS = new Set(['init', 'running']);
const UNKNOWN_END_MS = 3600 * 1000;

/** A mission that is over without a date: a server restarted while it flew, for one. */
export const endIsUnknown = (mission) => !mission.endTime && !ALIVE_STATUS.has(mission.status);

/**
 * `{ start, end }` of a task, in ms. The server gives no `endTime` to one that failed or was cancelled: it ended with
 * its mission at the latest. When nobody knows when that was, an hour: until now would be months of other flights.
 */
export const taskWindow = (task, mission) => {
  const start = new Date(task.initTime).getTime();
  const end = task.endTime ?? mission.endTime;
  if (end) return { start, end: Math.max(new Date(end).getTime(), start) };
  const now = Date.now();
  return { start, end: endIsUnknown(mission) ? Math.min(now, start + UNKNOWN_END_MS) : now };
};

const NOT_FLOWN_STATUS = new Set(['init', 'loaded', 'skipped']);
const STOPPED_STATUS = new Set(['cancelled', 'error']);
/** The tasks of a mission are created right after it, and restamped when they are commanded. */
const CREATION_MS = 1000;

/**
 * Whether the task left the ground, so what its drone flew can be drawn as that task. One stopped before its command
 * still carries the date the mission was created: its window would take the flights of the other tasks of its drone.
 */
export const taskFlew = (task, mission) => {
  if (NOT_FLOWN_STATUS.has(task.status)) return false;
  if (!STOPPED_STATUS.has(task.status) || task.endTime) return true;
  return new Date(task.initTime) - new Date(mission.initTime) >= CREATION_MS;
};

/**
 * The events of a task, oldest first. Events carry a device and a time but no task, so they are what its device logged
 * while the task lasted. The window of one that never flew covers the flights of the others: those events are theirs.
 */
export const taskEvents = (events, task, tasks, mission) => {
  const during = (event, other) => {
    const { start, end } = taskWindow(other, mission);
    const time = new Date(event.eventTime).getTime();
    return time >= start && time <= end;
  };
  const flights = taskFlew(task, mission)
    ? []
    : tasks.filter((other) => other.deviceId === task.deviceId && taskFlew(other, mission));
  return events
    .filter((event) => event.deviceId === task.deviceId && during(event, task))
    .filter((event) => !flights.some((flight) => during(event, flight)))
    .sort((a, b) => new Date(a.eventTime) - new Date(b.eventTime));
};
