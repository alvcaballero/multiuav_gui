import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import { createLineReader } from '../../models/chat/eve/eveClient.js';

const FIXTURES = join(dirname(fileURLToPath(import.meta.url)), '..', 'fixtures', 'eve');

/**
 * An eve session stream as it comes off the wire (NDJSON records, session stream v27): commits
 * `{at, facts}`, stored progress `{progress}` and transport records `{$eve}`.
 *
 * `turn-tools` and `turn-followup` are real captures (eve 1.21.0, the `assistant` agent: one turn
 * with a read-only MCP call, then a second turn on the same session), with the deltas trimmed to
 * three per run, consecutive heartbeats collapsed, traces dropped and long tool outputs cut. The
 * `*.synthetic` ones were written by hand from eve 1.21's own types
 * (`protocol/session-events/families/*.d.ts`) and the outcomes its approval code writes
 * (`harness/hitl/approvals.js`): capturing them needs a flight tool approved or denied against a
 * live GCS, or a whole planner run. Swap them for captures when there are some.
 */
export const loadEveRecords = (name) =>
  readFileSync(join(FIXTURES, `${name}.ndjson`), 'utf8')
    .split('\n')
    .filter(Boolean)
    .map((line) => JSON.parse(line));

const isTransport = (record) => typeof record?.$eve === 'string';

/** What a server sends for `GET .../stream?startIndex=n`: the lines from `n`, transport records kept. */
export const recordsFrom = (records, startIndex = 0) => {
  let line = 0;
  return records.filter((record) => {
    if (isTransport(record)) return line >= startIndex;
    return line++ >= startIndex;
  });
};

/** The items `eveClient.streamEvents` yields for those records, through the same reader. */
export const itemsOf = (records, startIndex = 0) => {
  const reader = createLineReader(startIndex);
  const items = [];
  for (const record of recordsFrom(records, startIndex)) {
    const { items: read, done } = reader.read(record);
    items.push(...read);
    if (done) break;
  }
  return items;
};

/** Just the facts and progress records, in order, as the reducer sees them. */
export const eventsOf = (records) => itemsOf(records).flatMap((item) => (item.event ? [item.event] : []));

/** The facts of a fixture, as the reducer sees them. */
export const loadEveFixture = (name) => eventsOf(loadEveRecords(name));

/** How many lines (positions) a fixture holds: what a cursor past its end points at. */
export const lineCount = (records) => records.filter((record) => !isTransport(record)).length;

/** One commit holding the given facts, for the cases a fixture does not cover. */
export const commit = (...facts) => ({ at: new Date(0).toISOString(), facts });

/** A bare fact. */
export const fact = (type, data = {}) => ({ type, data });

/** A commit holding one fact. */
export const eveLine = (type, data = {}) => commit(fact(type, data));

/**
 * A fake `eveClient.streamEvents` over a mutable list of records, the way a durable eve stream
 * behaves: every read starts at its `startIndex` LINE. `script.hang` keeps the stream open after
 * the last record (what eve does while a turn waits on a person); `script.cutAt` closes it early,
 * once per entry, after that many lines of the whole stream.
 */
export const fakeStream = (script, opens = []) =>
  async function* streamEvents(_agent, _sessionId, { startIndex = 0, signal } = {}) {
    opens.push(startIndex);
    if (script.throwOnOpen) throw script.throwOnOpen;
    const limit = script.cutAt?.length ? script.cutAt.shift() : Infinity;
    const records = recordsFrom(script.records, startIndex);
    const reader = createLineReader(startIndex);
    let line = startIndex;
    for (const record of records) {
      if (!isTransport(record) && line++ >= limit) return;
      const { items, done } = reader.read(record);
      yield* items;
      if (done) return;
    }
    if (script.hang && limit === Infinity) {
      // Stay open until the reader aborts or leaves: the stream of a turn parked on a person.
      await new Promise((resolve) => {
        signal?.addEventListener('abort', resolve);
        setTimeout(resolve, 60_000).unref();
      });
    }
  };
