import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import {
  fetchRecordings,
  indexAt,
  nextRecordedTime,
  parseReplayQuery,
  positionAt,
  recordedSpans,
  replayLink,
  toEpoch,
  toSamples,
  TRACK_STATE,
  trackSegments,
  tracksRange,
} from '../../../client/src/common/util/playback.js';
import { createPlaybackClock } from '../../../client/src/common/util/playbackClock.js';

// The client has no test runner: the pure part of the replay (page and mission report) is tested from here.

const T0 = Date.parse('2026-12-30T13:30:00.000Z');
const M = 1 / 111320; // one meter of latitude, in degrees
const at = (seconds, north = 0, extra = {}) => ({
  time: T0 + seconds * 1000,
  latitude: 40 + north * M,
  longitude: -6,
  altitude: 100,
  course: 0,
  speed: 0,
  attributes: {},
  ...extra,
});
const northOf = (position) => (position.latitude - 40) / M;
const near = (actual, expected, tolerance = 0.01) =>
  assert.ok(Math.abs(actual - expected) < tolerance, `${actual} is not ${expected}`);

describe('samples', () => {
  test('the date format SQLite sends is read as ISO, and anything else is not a date', () => {
    assert.equal(toEpoch('2026-12-30 13:30:00.000 +00:00'), T0);
    assert.equal(toEpoch('2026-12-30 14:30:00.000 +01:00'), T0);
    assert.equal(toEpoch('2026-12-30T13:30:00.000Z'), T0);
    assert.ok(Number.isNaN(toEpoch(null)));
    assert.ok(Number.isNaN(toEpoch('soon')));
  });

  test('rows without a position or a date are left out, the rest in order', () => {
    const samples = toSamples([
      { fixTime: '2026-12-30 13:30:02.000 +00:00', latitude: 2, longitude: 1 },
      { fixTime: '2026-12-30 13:30:01.000 +00:00', latitude: null, longitude: 1 },
      { fixTime: null, latitude: 3, longitude: 1 },
      { fixTime: '2026-12-30 13:30:00.000 +00:00', latitude: 1, longitude: 1 },
    ]);
    assert.deepEqual(
      samples.map((sample) => sample.latitude),
      [1, 2]
    );
    assert.deepEqual(samples[0].attributes, {});
  });

  test('indexAt finds the last sample at or before the instant', () => {
    const samples = [at(0), at(1), at(2), at(5)];
    const index = (seconds) => indexAt(samples, T0 + seconds * 1000);
    assert.deepEqual([-1, 0, 0.5, 1, 4.9, 5, 99].map(index), [-1, 0, 0, 1, 2, 3, 3]);
    assert.equal(indexAt([], T0), -1);
  });
});

describe('positionAt', () => {
  const when = (samples, seconds) => positionAt(samples, T0 + seconds * 1000);

  test('in flight it goes from sample to sample at a constant speed', () => {
    const { state, position } = when([at(0), at(1, 10, { altitude: 110 })], 0.5);
    assert.equal(state, TRACK_STATE.RECORDED);
    near(northOf(position), 5);
    near(position.altitude, 105);
  });

  test('the course turns along the shortest arc', () => {
    const { position } = when([at(0, 0, { course: 350 }), at(1, 5, { course: 10 })], 0.5);
    near(position.course % 360, 0);
  });

  test('a silence shorter than the heartbeat is a still drone, not a slow glide', () => {
    const samples = [at(0), at(20, 3)];
    near(northOf(when(samples, 10).position), 0);
    near(northOf(when(samples, 17.9).position), 0);
    near(northOf(when(samples, 19).position), 1.5);
  });

  test('a recording gap keeps the last known position and says so', () => {
    const { state, position } = when([at(0), at(120, 500)], 60);
    assert.equal(state, TRACK_STATE.GAP);
    near(northOf(position), 0);
    assert.equal(when([at(0), at(120, 500)], 120).state, TRACK_STATE.RECORDED);
  });

  test('a jump no vehicle could fly is not drawn as a flight', () => {
    near(northOf(when([at(0), at(10, 400)], 9.5).position), 0);
  });

  test('before the first sample there is no position; after the last one it soon becomes a gap', () => {
    assert.deepEqual(when([at(0)], -1), { state: TRACK_STATE.BEFORE, position: null });
    assert.deepEqual(when([], 0), { state: TRACK_STATE.BEFORE, position: null });
    assert.equal(when([at(0)], 20).state, TRACK_STATE.RECORDED);
    assert.equal(when([at(0)], 60).state, TRACK_STATE.GAP);
  });
});

describe('tracks', () => {
  const first = { samples: [at(0), at(1, 5), at(100, 5), at(101, 10)] };
  const second = { samples: [at(50), at(60)] };

  test('a line is cut at a gap and at a jump; the timeline only at a gap', () => {
    assert.deepEqual(
      trackSegments(first.samples).map((segment) => segment.length),
      [2, 2]
    );
    const jump = [at(0), at(1, 1000), at(2, 1005)];
    assert.deepEqual(
      trackSegments(jump).map((segment) => segment.length),
      [1, 2]
    );
    assert.equal(recordedSpans(jump).length, 1);
    assert.deepEqual(recordedSpans(first.samples), [
      [T0, T0 + 1000],
      [T0 + 100_000, T0 + 101_000],
    ]);
  });

  test('the range holds every drone, ignoring those without recording', () => {
    assert.deepEqual(tracksRange([second, first, { samples: [] }]), { start: T0, end: T0 + 101_000 });
    assert.equal(tracksRange([{ samples: [] }]), null);
  });

  test('what nobody recorded is skipped only when no drone has data', () => {
    const next = (seconds, tracks) => nextRecordedTime(tracks, T0 + seconds * 1000);
    assert.equal(next(20, [first]), T0 + 100_000);
    assert.equal(next(20, [first, second]), T0 + 50_000);
    assert.equal(next(55, [first, second]), null, 'the second one is flying');
    assert.equal(next(200, [first]), null, 'nothing left');
  });
});

describe('the replay URL', () => {
  test('what the report links is what the page reads', () => {
    const query = { deviceIds: [3, 24], from: T0, to: T0 + 60_000 };
    const [path, search] = replayLink(query).split('?');
    assert.equal(path, '/reports/replay');
    assert.deepEqual(parseReplayQuery(new URLSearchParams(search)), query);
  });

  test('an incomplete or senseless one is no query', () => {
    const parse = (search) => parseReplayQuery(new URLSearchParams(search));
    const dates = 'from=2026-12-30T13:00:00Z&to=2026-12-30T14:00:00Z';
    assert.equal(parse(''), null);
    assert.equal(parse(dates), null);
    assert.equal(parse(`deviceId=x,-1,&${dates}`), null);
    assert.equal(parse('deviceId=1&from=2026-12-30T14:00:00Z&to=2026-12-30T13:00:00Z'), null);
    assert.equal(parse('deviceId=1&from=later&to=never'), null);
    assert.deepEqual(parse(`deviceId=1,1,x,2&${dates}`).deviceIds, [1, 2]);
  });
});

describe('fetchRecordings', () => {
  const answer = (rows, headers = {}) => new Response(JSON.stringify(rows), { headers });

  test('one request per drone, and a cut answer is marked', async () => {
    const urls = [];
    const row = { fixTime: '2026-12-30 13:30:00.000 +00:00', latitude: 1, longitude: 2 };
    const recordings = await fetchRecordings({
      deviceIds: [1, 2],
      from: T0,
      to: T0 + 1000,
      fetchFn: async (url) => {
        urls.push(new URL(url, 'http://gcs').searchParams.get('deviceId'));
        return answer([row], urls.length === 1 ? { 'X-Result-Truncated': 'true' } : {});
      },
    });
    assert.deepEqual(urls, ['1', '2']);
    assert.deepEqual(
      recordings.map(({ deviceId, truncated, samples }) => [deviceId, truncated, samples.length]),
      [
        [1, true, 1],
        [2, false, 1],
      ]
    );
  });

  test('a refusal is an error with the reason of the server', async () => {
    const fetchFn = async () => new Response('no such range', { status: 400 });
    await assert.rejects(fetchRecordings({ deviceIds: [1], from: T0, to: T0 + 1, fetchFn }), /no such range/);
  });
});

describe('playback clock', () => {
  // Frames by hand: `advance(ms)` is the browser drawing one, `ms` later.
  const setup = () => {
    let time = 0;
    let frame = null;
    const clock = createPlaybackClock({
      now: () => time,
      requestFrame: (callback) => {
        frame = callback;
        return 1;
      },
      cancelFrame: () => {
        frame = null;
      },
    });
    clock.setRange({ start: 1000, end: 5000 });
    return {
      clock,
      running: () => frame !== null,
      advance: (ms) => {
        time += ms;
        const callback = frame;
        frame = null;
        callback?.();
      },
    };
  };

  test('it plays at its speed and stops at the end', () => {
    const { clock, advance, running } = setup();
    clock.play();
    advance(100);
    assert.equal(clock.getState().time, 1100);
    clock.setSpeed(10);
    advance(100);
    assert.equal(clock.getState().time, 2100);
    advance(200);
    advance(200);
    assert.deepEqual([clock.getState().time, clock.getState().playing, running()], [5000, false, false]);
    clock.play();
    assert.equal(clock.getState().time, 1000, 'play at the end starts again');
  });

  test('a hidden tab does not make it jump', () => {
    const { clock, advance } = setup();
    clock.play();
    advance(3000);
    assert.equal(clock.getState().time, 1250);
  });

  test('seeking stays inside the range and pause stops the frames', () => {
    const { clock, running } = setup();
    clock.seek(0);
    assert.equal(clock.getState().time, 1000);
    clock.seek(99_999);
    assert.equal(clock.getState().time, 5000);
    clock.seek(2000);
    clock.toggle();
    assert.equal(running(), true);
    clock.toggle();
    assert.deepEqual([clock.getState().time, clock.getState().playing, running()], [2000, false, false]);
  });

  test('it jumps what nobody recorded', () => {
    const { clock, advance } = setup();
    clock.setSkip((time) => (time > 1000 && time < 4000 ? 4000 : null));
    clock.play();
    advance(100);
    assert.equal(clock.getState().time, 4000);
  });

  test('what draws hears every frame; the interface only some', () => {
    const { clock, advance } = setup();
    const heard = { frames: 0, ui: 0 };
    clock.play();
    clock.onFrame(() => (heard.frames += 1));
    const stop = clock.subscribe(() => (heard.ui += 1));
    for (let i = 0; i < 10; i += 1) advance(16);
    assert.equal(heard.frames, 10);
    assert.equal(heard.ui, 2);
    stop();
    clock.seek(1500);
    assert.equal(heard.ui, 2);
  });
});
