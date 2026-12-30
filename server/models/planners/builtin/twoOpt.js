// 2-opt over the blocks one drone visits (docs/decisions/planner-api.md › Mejoras del builtin). Pure, in local meters.

/** Rounds over the whole tour before giving up: it converges in far fewer; this only bounds the time. */
export const MAX_ROUNDS = 50;
/** A change has to save at least this (m): float noise must not keep it going. */
const MIN_GAIN_M = 0.01;

/** Not Math.hypot: several times slower, and 2-opt asks for millions of these. */
export const gap = (a, b) => Math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2);

/** Meters of the closed tour: `home` → every point of every block → `home`. */
export function tourLength(home, blocks) {
  let length = 0;
  let at = home;
  for (const point of [...blocks.flatMap((block) => block.points), home]) {
    length += gap(at, point);
    at = point;
  }
  return length;
}

/**
 * The same blocks in an order (and direction each) whose tour from `home` and back is never longer. A block stays
 * whole: turning a stretch of the tour around flies its blocks backwards, which costs the same inside each one, so
 * only the two legs at the ends of the stretch change.
 * @param {{ x: number, y: number }} home
 * @param {{ points: { x: number, y: number }[] }[]} blocks
 */
export function improveOrder(home, blocks) {
  const stops = blocks.map((block) => ({ block, first: block.points[0], last: block.points.at(-1), flipped: false }));
  let improved = true;
  for (let round = 0; improved && round < MAX_ROUNDS; round += 1) {
    improved = false;
    for (let i = 0; i < stops.length; i += 1) {
      const before = i > 0 ? stops[i - 1].last : home;
      for (let j = i; j < stops.length; j += 1) {
        const after = j + 1 < stops.length ? stops[j + 1].first : home;
        const { first } = stops[i];
        const { last } = stops[j];
        const change = gap(before, last) + gap(first, after) - gap(before, first) - gap(last, after);
        if (change > -MIN_GAIN_M) continue;
        const turned = stops
          .slice(i, j + 1)
          .reverse()
          .map((s) => ({ block: s.block, first: s.last, last: s.first, flipped: !s.flipped }));
        stops.splice(i, turned.length, ...turned);
        improved = true;
      }
    }
  }
  return stops.map(({ block, flipped }) => (flipped ? { ...block, points: [...block.points].reverse() } : block));
}
