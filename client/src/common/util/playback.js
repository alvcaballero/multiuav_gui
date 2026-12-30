// Where a drone was at an instant, from its recorded positions (`GET /api/positions?from&to`). Pure, shared by the
// replay page and the mission report, and tested from server/test/client/test-playback-client.js.
//
// How the server records (positionHistorySampler.js) decides how to read it: one look per second, a row ONLY when
// something changed, and one every 30 s when nothing did. So a silence of up to 30 s means "it stayed where it was",
// not "it glided slowly to the next row"; a longer one means nobody knows.

/** The server's heartbeat (HEARTBEAT_MS, 30 s) plus margin: a longer silence is a hole in the recording. */
export const MAX_SILENCE_MS = 35_000;
/** A drone that was still starts moving at most this long before its next row. */
const MOVE_MS = 2_000;
/** A step that would need more than this is a jump (telemetry back after a cut, a GPS glitch): not drawn as a flight. */
const MAX_SPEED_MS = 60;

export const TRACK_STATE = Object.freeze({
  BEFORE: 'before', // its recording has not started yet
  RECORDED: 'recorded',
  GAP: 'gap', // nothing recorded around this instant: the position is the last known one
});

const M_PER_DEG = 111320;
const metersBetween = (a, b) =>
  Math.hypot(
    (b.latitude - a.latitude) * M_PER_DEG,
    (b.longitude - a.longitude) * M_PER_DEG * Math.cos((a.latitude * Math.PI) / 180),
  );

/**
 * Epoch ms of a stored date, NaN when it is not one. SQLite hands them over as `2026-12-30 13:30:04.598 +00:00`,
 * which is not ISO 8601: Safari refuses it.
 */
export const toEpoch = (value) => {
  if (value == null) return NaN;
  if (typeof value !== 'string') return new Date(value).getTime();
  const iso = value.replace(
    /^(\d{4}-\d{2}-\d{2}) (\d{2}:\d{2}:\d{2}(?:\.\d+)?) ?([+-]\d{2}:\d{2}|Z)?$/,
    (_, date, time, zone) => `${date}T${time}${zone ?? 'Z'}`,
  );
  return new Date(iso).getTime();
};

/** The rows of ONE drone as samples `{ time, latitude, longitude, altitude, course, speed, attributes }`, in order. */
export const toSamples = (rows) =>
  (rows ?? [])
    .filter((row) => Number.isFinite(row.latitude) && Number.isFinite(row.longitude))
    .map((row) => ({
      time: toEpoch(row.fixTime),
      latitude: row.latitude,
      longitude: row.longitude,
      altitude: row.altitude ?? null,
      course: row.course ?? 0,
      speed: row.speed ?? null,
      attributes: row.attributes ?? {},
    }))
    .filter((sample) => Number.isFinite(sample.time))
    .sort((a, b) => a.time - b.time);

/** Index of the last sample at or before `time`, -1 when there is none. Binary search: it runs on every frame. */
export const indexAt = (samples, time) => {
  let low = 0;
  let high = samples.length;
  while (low < high) {
    const middle = (low + high) >>> 1;
    if (samples[middle].time <= time) low = middle + 1;
    else high = middle;
  }
  return low - 1;
};

// Nothing says how the drone went from `a` to `b`: a hole in the recording, or a jump no vehicle could fly.
const isBroken = (a, b) => {
  const elapsed = b.time - a.time;
  if (elapsed > MAX_SILENCE_MS) return true;
  const moving = Math.max(Math.min(elapsed, MOVE_MS), 1000) / 1000;
  return metersBetween(a, b) / moving > MAX_SPEED_MS;
};

const lerp = (a, b, k) => a + (b - a) * k;

// Along the shortest arc: from 350° to 10° it turns 20°, not 340° back.
const lerpCourse = (a, b, k) => {
  const turn = ((((b - a) % 360) + 540) % 360) - 180;
  return (a + turn * k + 360) % 360;
};

/**
 * Where the drone was at `time`: `{ state, position }`. `position` is null while its recording has not started. In a
 * gap it is the last known one, and `state` says so: the caller must not draw it as if the drone were there.
 */
export const positionAt = (samples, time) => {
  const index = indexAt(samples, time);
  if (index < 0) return { state: TRACK_STATE.BEFORE, position: null };
  const a = samples[index];
  const b = samples[index + 1];
  if (!b) {
    const state = time - a.time > MAX_SILENCE_MS ? TRACK_STATE.GAP : TRACK_STATE.RECORDED;
    return { state, position: a };
  }
  if (time === a.time) return { state: TRACK_STATE.RECORDED, position: a };
  if (b.time - a.time > MAX_SILENCE_MS) return { state: TRACK_STATE.GAP, position: a };
  const moveStart = Math.max(a.time, b.time - MOVE_MS);
  if (time <= moveStart || isBroken(a, b)) return { state: TRACK_STATE.RECORDED, position: a };
  const k = (time - moveStart) / (b.time - moveStart);
  return {
    state: TRACK_STATE.RECORDED,
    position: {
      ...a,
      time,
      latitude: lerp(a.latitude, b.latitude, k),
      longitude: lerp(a.longitude, b.longitude, k),
      altitude:
        a.altitude == null || b.altitude == null ? a.altitude : lerp(a.altitude, b.altitude, k),
      course: lerpCourse(a.course, b.course, k),
    },
  };
};

/** The samples split where the recording is broken: each piece can be drawn as one line. */
export const trackSegments = (samples) => {
  const segments = [];
  samples.forEach((sample, index) => {
    if (index === 0 || isBroken(samples[index - 1], sample)) segments.push([]);
    segments.at(-1).push(sample);
  });
  return segments;
};

/** `[start, end]` of each stretch with recording, for the timeline. A jump does not cut it: there was telemetry. */
export const recordedSpans = (samples) => {
  const spans = [];
  samples.forEach(({ time }) => {
    const last = spans.at(-1);
    if (last && time - last[1] <= MAX_SILENCE_MS) last[1] = time;
    else spans.push([time, time]);
  });
  return spans;
};

/** `{ start, end }` that holds every sample of every track, null when nothing was recorded. */
export const tracksRange = (tracks) => {
  const recorded = tracks.filter((track) => track.samples.length > 0);
  if (recorded.length === 0) return null;
  return {
    start: Math.min(...recorded.map((track) => track.samples[0].time)),
    end: Math.max(...recorded.map((track) => track.samples.at(-1).time)),
  };
};

/** When no drone has recording at `time`, the instant the next one does; null when one has, or none is left. */
export const nextRecordedTime = (tracks, time) => {
  let next = null;
  for (const { samples } of tracks) {
    if (positionAt(samples, time).state === TRACK_STATE.RECORDED && samples.length > 0) return null;
    const sample = samples[indexAt(samples, time) + 1];
    if (sample && (next === null || sample.time < next)) next = sample.time;
  }
  return next;
};

export const REPLAY_PATH = '/reports/replay';

/** The replay page with its drones and dates already chosen. */
export const replayLink = ({ deviceIds, from, to }) => {
  const params = new URLSearchParams({
    deviceId: deviceIds.join(','),
    from: new Date(from).toISOString(),
    to: new Date(to).toISOString(),
  });
  return `${REPLAY_PATH}?${params}`;
};

/** What a replay URL asks for; null when it is not complete or makes no sense (then the page only shows its form). */
export const parseReplayQuery = (params) => {
  const deviceIds = [
    ...new Set(
      (params.get('deviceId') ?? '')
        .split(',')
        .map((id) => Number(id.trim() || NaN))
        .filter((id) => Number.isInteger(id) && id > 0),
    ),
  ];
  const from = Date.parse(params.get('from') ?? '');
  const to = Date.parse(params.get('to') ?? '');
  if (deviceIds.length === 0 || !(from < to)) return null;
  return { deviceIds, from, to };
};

/**
 * The recording of several drones in one range, one request each (the endpoint takes a single deviceId with dates).
 * `truncated`: the server reached its row limit, so what is missing is the END of the range.
 * @returns {Promise<Array<{ deviceId: number, samples: object[], truncated: boolean }>>}
 */
export const fetchRecordings = ({ deviceIds, from, to, signal, fetchFn = fetch }) =>
  Promise.all(
    deviceIds.map(async (deviceId) => {
      const params = new URLSearchParams({
        deviceId,
        from: new Date(from).toISOString(),
        to: new Date(to).toISOString(),
      });
      const response = await fetchFn(`/api/positions?${params}`, { signal });
      if (!response.ok) throw new Error(await response.text());
      return {
        deviceId,
        samples: toSamples(await response.json()),
        truncated: response.headers.get('X-Result-Truncated') === 'true',
      };
    }),
  );
