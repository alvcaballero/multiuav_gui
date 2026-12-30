// Sweeps a polygon with parallel passes (boustrophedon). Pure, in local meters: a point is `{ x, y }`.
// docs/decisions/planner-api.md › Mejoras del builtin.
//
// The passes are parallel to one of the polygon's own sides: the one that needs the fewest (a turn is what costs), which
// for a convex polygon is across its narrowest width. A pass over a concave polygon can be cut in several pieces: the
// pieces that follow each other from pass to pass make a cell, each cell is swept whole, and the cells are visited
// nearest first. The hop between two cells is a straight line and can leave the polygon: `outside` counts those.

const SAME_POINT_M = 0.01;
const MIN_SURFACE_M2 = 1;
/** How far outside the outline a hop has to go to count: it starts and ends ON the outline. */
const OUTSIDE_TOLERANCE_M = 0.1;

const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
const edgesOf = (polygon) => polygon.map((a, i) => [a, polygon[(i + 1) % polygon.length]]);
const cross = (o, a, b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
const turn = (point, angle) => ({
  x: point.x * Math.cos(angle) - point.y * Math.sin(angle),
  y: point.x * Math.sin(angle) + point.y * Math.cos(angle),
});

/** Without repeated vertices in a row, nor the last one when it closes the ring: both ways of writing it are taken. */
function openRing(vertices) {
  const ring = vertices.filter((v, i) => i === 0 || distance(v, vertices[i - 1]) > SAME_POINT_M);
  while (ring.length > 1 && distance(ring[0], ring.at(-1)) <= SAME_POINT_M) ring.pop();
  return ring;
}

const surface = (polygon) => Math.abs(edgesOf(polygon).reduce((sum, [a, b]) => sum + a.x * b.y - b.x * a.y, 0)) / 2;

const segmentsCross = ([a, b], [c, d]) => cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0;

function crossesItself(polygon) {
  const edges = edgesOf(polygon);
  return edges.some((edge, i) => edges.slice(i + 1).some((other) => segmentsCross(edge, other)));
}

/** The pieces `[from, to]` of the horizontal line at `y` inside the polygon (even-odd rule), left to right. */
function piecesAt(edges, y) {
  const xs = [];
  for (const [a, b] of edges) {
    // Half-open: a vertex exactly on the line counts once.
    if (a.y <= y !== b.y <= y) xs.push(a.x + ((y - a.y) / (b.y - a.y)) * (b.x - a.x));
  }
  xs.sort((p, q) => p - q);
  const pieces = [];
  for (let i = 0; i + 1 < xs.length; i += 2) {
    if (xs[i + 1] - xs[i] > SAME_POINT_M) pieces.push({ from: xs[i], to: xs[i + 1], y });
  }
  return pieces;
}

/** The passes with that direction, each one as its pieces, on the polygon turned to make them horizontal. Null when
 *  they add up to more than `maxPieces` (given up as soon as it is known). */
function passesAlong(polygon, angle, spacing, maxPieces) {
  const turned = polygon.map((p) => turn(p, -angle));
  const ys = turned.map((p) => p.y);
  const low = Math.min(...ys);
  const width = Math.max(...ys) - low;
  const count = Math.max(1, Math.ceil(width / spacing - 1e-9));
  if (count > maxPieces) return null;
  // Each pass runs along the middle of its strip, so the strips cover the polygon from side to side.
  const edges = edgesOf(turned);
  const passes = [];
  let pieces = 0;
  for (let i = 0; i < count; i += 1) {
    const pass = piecesAt(edges, low + ((i + 0.5) * width) / count);
    pieces += pass.length;
    if (pieces > maxPieces) return null;
    passes.push(pass);
  }
  return pieces > 0 ? { angle, width, passes, pieces } : null;
}

const overlap = (a, b) => Math.min(a.to, b.to) > Math.max(a.from, b.from);

/** Pieces of consecutive passes that follow each other one to one, as cells: a split or a merge starts new ones. */
function cellsOf(passes) {
  const cells = [];
  let open = [];
  for (const pass of passes) {
    const next = [];
    for (const piece of pass) {
      const under = open.filter((cell) => overlap(cell.at(-1), piece));
      const alone = under.length === 1 && pass.filter((p) => overlap(under[0].at(-1), p)).length === 1;
      const cell = alone ? under[0] : [];
      if (!alone) cells.push(cell);
      next.push([cell, piece]);
    }
    for (const [cell, piece] of next) cell.push(piece);
    open = next.map(([cell]) => cell);
  }
  return cells;
}

/** The four ways to sweep a cell: from its first or its last pass, starting at either end of it. */
function waysThrough(cell) {
  return [cell, [...cell].reverse()].flatMap((rows) =>
    [0, 1].map((side) =>
      rows.flatMap(({ from, to, y }, i) => {
        const ends = [
          { x: from, y },
          { x: to, y },
        ];
        return (i + side) % 2 === 0 ? ends : ends.reverse();
      })
    )
  );
}

function distanceToSegment(p, a, b) {
  const [dx, dy] = [b.x - a.x, b.y - a.y];
  const squared = dx * dx + dy * dy;
  const t = squared === 0 ? 0 : Math.min(1, Math.max(0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / squared));
  return Math.hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

const isInside = (p, edges) => {
  let inside = false;
  for (const [a, b] of edges) {
    if (a.y <= p.y !== b.y <= p.y && p.x < a.x + ((p.y - a.y) / (b.y - a.y)) * (b.x - a.x)) inside = !inside;
  }
  return inside;
};

/** Whether the straight line a → b leaves the polygon: cut where it meets the outline, each stretch by its middle. */
function leaves(a, b, edges) {
  const cuts = [0, 1];
  for (const [c, d] of edges) {
    const fromA = cross(c, d, a);
    const fromB = cross(c, d, b);
    if (fromA * fromB < 0) cuts.push(fromA / (fromA - fromB));
  }
  cuts.sort((p, q) => p - q);
  return cuts.slice(1).some((cut, i) => {
    const t = (cut + cuts[i]) / 2;
    const middle = { x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) };
    if (isInside(middle, edges)) return false;
    return edges.every(([c, d]) => distanceToSegment(middle, c, d) > OUTSIDE_TOLERANCE_M);
  });
}

/**
 * @param {{ x: number, y: number }[]} vertices the outline in order, closed (first vertex repeated) or not
 * @param {object} options
 * @param {number} options.spacing meters between passes (the most: they are spread evenly over the width)
 * @param {number} options.maxPoints the most points it may give
 * @param {{ x: number, y: number }} options.from where the drone comes from: the sweep starts at the corner nearest to it
 * @returns {{ points: object[], outside: number, uncovered: number }|{ error: string }} `outside`: hops that leave the
 *   polygon; `uncovered`: corners further than `spacing` from every pass (a spike narrower than the spacing)
 */
export function sweepArea(vertices, { spacing, maxPoints, from }) {
  const polygon = openRing(vertices);
  if (polygon.length < 3) return { error: `needs at least 3 different vertices, it has ${polygon.length}` };
  if (crossesItself(polygon)) return { error: 'its outline crosses itself: check the order of its vertices' };
  if (surface(polygon) < MIN_SURFACE_M2) return { error: 'its vertices are in a line: it has no surface to sweep' };

  // One direction per side, sides within a degree of each other counted once.
  const angles = new Map();
  for (const [a, b] of edgesOf(polygon)) {
    const angle = (Math.atan2(b.y - a.y, b.x - a.x) + Math.PI) % Math.PI;
    const degree = Math.round((angle * 180) / Math.PI) % 180;
    if (!angles.has(degree)) angles.set(degree, angle);
  }
  let best = null;
  for (const angle of angles.values()) {
    // The fewest pieces, then the narrowest width.
    const sweep = passesAlong(polygon, angle, spacing, best?.pieces ?? Math.floor(maxPoints / 2));
    if (sweep && (!best || sweep.pieces < best.pieces || sweep.width < best.width)) best = sweep;
  }
  if (!best) {
    return {
      error:
        `passes every ${spacing} m need more points than the ${maxPoints} left for it: ` +
        'use a wider spacing or a smaller area',
    };
  }

  const pending = cellsOf(best.passes).map(waysThrough);
  const start = turn(from, -best.angle);
  const swept = [];
  const hops = [];
  while (pending.length > 0) {
    const at = swept.at(-1) ?? start;
    let next = null;
    pending.forEach((ways, index) => {
      for (const way of ways) {
        const away = distance(at, way[0]);
        if (!next || away < next.away) next = { index, way, away };
      }
    });
    pending.splice(next.index, 1);
    if (swept.length > 0) hops.push([at, next.way[0]]);
    for (let i = 1; i + 1 < next.way.length; i += 2) hops.push([next.way[i], next.way[i + 1]]);
    swept.push(...next.way);
  }

  const turned = polygon.map((p) => turn(p, -best.angle));
  const edges = edgesOf(turned);
  const isFar = (vertex) => {
    for (let i = 0; i < swept.length; i += 2) {
      if (distanceToSegment(vertex, swept[i], swept[i + 1]) <= spacing) return false;
    }
    return true;
  };
  return {
    points: swept.map((p) => turn(p, best.angle)),
    outside: hops.filter(([a, b]) => leaves(a, b, edges)).length,
    uncovered: turned.filter(isFar).length,
  };
}
