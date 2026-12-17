// Clearance between parts. Every part that has a radius is a set of round bars
// (capsules) along its skeleton; a rod or actuator with a radius is one bar
// between its ends. The clearance of two parts is the smallest gap between
// their bars; a negative value means they overlap by at least that much.
import { GROUND, type BodyPose, type ClearancePair, type ClosestPair, type Model, type SweepResult, type Vec3 } from './types';

export type { ClearancePair, ClosestPair };
import { skeleton } from './shape';

export interface Nearest {
  d: number; // distance between the two closest points
  a: Vec3; // closest point on the first segment
  b: Vec3; // closest point on the second segment
}

/** Shortest distance between the segments p1-q1 and p2-q2 (either may be a single point). */
export function segmentDistance(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3): Nearest {
  const d1: Vec3 = [q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]];
  const d2: Vec3 = [q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]];
  const r: Vec3 = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
  const a = d1[0] * d1[0] + d1[1] * d1[1] + d1[2] * d1[2];
  const e = d2[0] * d2[0] + d2[1] * d2[1] + d2[2] * d2[2];
  const f = d2[0] * r[0] + d2[1] * r[1] + d2[2] * r[2];
  const clamp = (v: number) => (v < 0 ? 0 : v > 1 ? 1 : v);
  const tiny = 1e-18;
  let s = 0;
  let t = 0;
  if (a <= tiny && e <= tiny) {
    s = 0;
    t = 0;
  } else if (a <= tiny) {
    t = clamp(f / e);
  } else {
    const c = d1[0] * r[0] + d1[1] * r[1] + d1[2] * r[2];
    if (e <= tiny) {
      s = clamp(-c / a);
    } else {
      const b = d1[0] * d2[0] + d1[1] * d2[1] + d1[2] * d2[2];
      const denom = a * e - b * b;
      s = denom > 1e-12 * a * e ? clamp((b * f - c * e) / denom) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a);
      }
    }
  }
  const pa: Vec3 = [p1[0] + s * d1[0], p1[1] + s * d1[1], p1[2] + s * d1[2]];
  const pb: Vec3 = [p2[0] + t * d2[0], p2[1] + t * d2[1], p2[2] + t * d2[2]];
  return { d: Math.hypot(pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]), a: pa, b: pb };
}

interface End {
  body: string; // the part this end moves with
  pos: Vec3; // where it is in the drawn position
}

interface Bar {
  a: End;
  b: End;
}

interface Item {
  id: string;
  name: string;
  radius: number;
  bars: Bar[];
}

export interface ClearanceSetup {
  items: Item[];
  /**
   * Pairs of parts to check. `skip` holds the bar pairs that are never
   * compared (the parts slide on or are welded to each other there); `trim`
   * holds, for bar pairs that run into a shared pivot, the pivots around which
   * both bars are cut back before they are compared.
   */
  pairs: { i: number; j: number; skip: Set<number>; trim: Map<number, End[]> }[];
}

/**
 * Parts joined at a pivot touch there by design. Bars that run into the same
 * pivot are compared only beyond this many times their combined radius from
 * it, which reports them once they fold to within about 19 degrees of each other.
 */
export const PIVOT_TRIM = 3;

const radiusOf = (r: number | undefined): number => (typeof r === 'number' && Number.isFinite(r) && r > 0 ? r : 0);
const gap = (p: Vec3, q: Vec3) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);

/**
 * The bars of every part that has a radius, and which pairs of them are
 * compared. Parts that meet at a joint or a mount touch there by design. Where
 * they turn about it (hinge, ball joint, rod end), the bars that run into it
 * are compared only beyond PIVOT_TRIM combined radii from it. Where they
 * slide on or are welded to each other, those bars are not compared at all.
 * Every other pair of bars is compared in full.
 */
export function clearanceSetup(model: Model): ClearanceSetup {
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  const items: Item[] = [];
  let size = 0;
  for (const p of model.points) for (const q of model.points) size = Math.max(size, gap(p.pos, q.pos));
  const tol = 1e-6 * Math.max(1, size);

  // Pins: places where parts are joined, and which parts meet there. At a hinge, a ball joint or the
  // end of a rod the parts turn about the pin; at a slide or a weld they stay in contact along it.
  const pins: { at: Vec3; body: string; turns: boolean; parts: Set<string> }[] = [];
  const pin = (at: Vec3 | undefined, body: string, turns: boolean, ...parts: string[]) => {
    if (!at) return;
    let found = pins.find((x) => x.turns === turns && gap(x.at, at) <= tol);
    if (!found) {
      found = { at, body, turns, parts: new Set() };
      pins.push(found);
    }
    for (const id of parts) found.parts.add(id);
  };
  for (const j of model.joints) {
    pin(pos.get(j.point), j.bodyB, j.type === 'revolute' || j.type === 'spherical', `body:${j.bodyA}`, `body:${j.bodyB}`);
  }
  for (const l of model.links) {
    pin(pos.get(l.pointA), l.bodyA, true, `link:${l.id}`, `body:${l.bodyA}`);
    pin(pos.get(l.pointB), l.bodyB, true, `link:${l.id}`, `body:${l.bodyB}`);
  }

  for (const b of model.bodies) {
    const radius = radiusOf(b.radius);
    if (radius === 0) continue;
    // the same points the 3D view draws the part through: joints, mounts and load points
    const used = new Set<string>();
    for (const j of model.joints) if (j.bodyA === b.id || j.bodyB === b.id) used.add(j.point);
    for (const l of model.links) {
      if (l.bodyA === b.id) used.add(l.pointA);
      if (l.bodyB === b.id) used.add(l.pointB);
    }
    for (const l of model.loads) if (l.body === b.id) used.add(l.point);
    for (const id of b.shape ?? []) used.add(id);
    if (used.size === 0 && b.com) used.add(b.com);
    const at = [...used].map((id) => pos.get(id)).filter((p): p is Vec3 => !!p);
    if (at.length === 0) continue;
    const sk = skeleton(at, tol);
    const bars: Bar[] =
      sk.edges.length > 0
        ? sk.edges.map(([i, k]) => ({ a: { body: b.id, pos: sk.pts[i] }, b: { body: b.id, pos: sk.pts[k] } }))
        : [{ a: { body: b.id, pos: sk.pts[0] }, b: { body: b.id, pos: sk.pts[0] } }];
    items.push({ id: `body:${b.id}`, name: b.name, radius, bars });
  }
  for (const l of model.links) {
    const radius = radiusOf(l.radius);
    const pa = pos.get(l.pointA);
    const pb = pos.get(l.pointB);
    if (radius === 0 || !pa || !pb) continue;
    items.push({ id: `link:${l.id}`, name: l.name, radius, bars: [{ a: { body: l.bodyA, pos: pa }, b: { body: l.bodyB, pos: pb } }] });
  }

  const pairs: ClearanceSetup['pairs'] = [];
  for (let i = 0; i < items.length; i++) {
    for (let j = i + 1; j < items.length; j++) {
      const A = items[i];
      const B = items[j];
      const reach = A.radius + B.radius + tol;
      const shared = pins.filter((x) => x.parts.has(A.id) && x.parts.has(B.id));
      const skip = new Set<number>();
      const trim = new Map<number, End[]>();
      for (const x of shared) {
        const near = (bar: Bar) => segmentDistance(bar.a.pos, bar.b.pos, x.at, x.at).d <= reach;
        const nearA = A.bars.map(near);
        const nearB = B.bars.map(near);
        for (let u = 0; u < A.bars.length; u++) {
          for (let v = 0; v < B.bars.length; v++) {
            if (!nearA[u] || !nearB[v]) continue;
            const key = u * B.bars.length + v;
            if (!x.turns) skip.add(key);
            else trim.set(key, [...(trim.get(key) ?? []), { body: x.body, pos: x.at }]);
          }
        }
      }
      if (skip.size < A.bars.length * B.bars.length) pairs.push({ i, j, skip, trim });
    }
  }
  return { items, pairs };
}

/** World position of a bar end for the given body poses. */
function place(end: End, bodyIds: string[], origins: Vec3[], poses: BodyPose[]): Vec3 {
  if (end.body === GROUND) return end.pos;
  const i = bodyIds.indexOf(end.body);
  if (i < 0) return end.pos;
  const { p, R } = poses[i];
  const x = end.pos[0] - origins[i][0];
  const y = end.pos[1] - origins[i][1];
  const z = end.pos[2] - origins[i][2];
  return [p[0] + R[0] * x + R[1] * y + R[2] * z, p[1] + R[3] * x + R[4] * y + R[5] * z, p[2] + R[6] * x + R[7] * y + R[8] * z];
}

type Seg = [Vec3, Vec3];

/** What is left of the segments after removing everything closer than `r` to the point x. */
function cutAround(segs: Seg[], x: Vec3, r: number): Seg[] {
  const out: Seg[] = [];
  for (const [p, q] of segs) {
    const d: Vec3 = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
    const w: Vec3 = [p[0] - x[0], p[1] - x[1], p[2] - x[2]];
    const a = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    const b = d[0] * w[0] + d[1] * w[1] + d[2] * w[2];
    const c = w[0] * w[0] + w[1] * w[1] + w[2] * w[2] - r * r;
    if (a <= 1e-18) {
      if (c >= 0) out.push([p, q]);
      continue;
    }
    const disc = b * b - a * c;
    if (disc <= 0) {
      out.push([p, q]); // the line of the bar stays clear of the ball
      continue;
    }
    const root = Math.sqrt(disc);
    const t1 = (-b - root) / a;
    const t2 = (-b + root) / a;
    const at = (t: number): Vec3 => [p[0] + t * d[0], p[1] + t * d[1], p[2] + t * d[2]];
    if (t1 > 0) out.push([p, at(Math.min(t1, 1))]);
    if (t2 < 1) out.push([at(Math.max(t2, 0)), q]);
  }
  return out;
}

/**
 * Clearance of every checked pair at one position. `out[k]` receives the
 * clearance of setup.pairs[k] (Infinity when nothing of the two is left to
 * compare); the return value is the closest pair overall, or null when
 * nothing is checked.
 */
export function clearanceAt(
  setup: ClearanceSetup,
  bodyIds: string[],
  origins: Vec3[],
  poses: BodyPose[],
  out: Float64Array,
): ClosestPair | null {
  const world = setup.items.map((item) => item.bars.map((bar) => [place(bar.a, bodyIds, origins, poses), place(bar.b, bodyIds, origins, poses)] as Seg));
  let best: ClosestPair | null = null;
  setup.pairs.forEach((pair, k) => {
    const A = setup.items[pair.i];
    const B = setup.items[pair.j];
    const wa = world[pair.i];
    const wb = world[pair.j];
    const cut = PIVOT_TRIM * (A.radius + B.radius);
    let least = Infinity;
    let hit: Nearest | null = null;
    for (let u = 0; u < wa.length; u++) {
      for (let v = 0; v < wb.length; v++) {
        const key = u * wb.length + v;
        if (pair.skip.has(key)) continue;
        const pivots = pair.trim.get(key);
        let sa: Seg[] = [wa[u]];
        let sb: Seg[] = [wb[v]];
        if (pivots) {
          for (const pivot of pivots) {
            const x = place(pivot, bodyIds, origins, poses);
            sa = cutAround(sa, x, cut);
            sb = cutAround(sb, x, cut);
          }
        }
        for (const a of sa) {
          for (const b of sb) {
            const near = segmentDistance(a[0], a[1], b[0], b[1]);
            if (near.d < least) {
              least = near.d;
              hit = near;
            }
          }
        }
      }
    }
    const clearance = least - A.radius - B.radius;
    out[k] = clearance;
    if (hit && (!best || clearance < best.clearance)) {
      // the nearest points on the surfaces: step in from each axis by its radius
      const n: Vec3 = least > 1e-12 ? [(hit.b[0] - hit.a[0]) / least, (hit.b[1] - hit.a[1]) / least, (hit.b[2] - hit.a[2]) / least] : [0, 0, 0];
      best = {
        a: A.id,
        b: B.id,
        clearance,
        from: [hit.a[0] + n[0] * A.radius, hit.a[1] + n[1] * A.radius, hit.a[2] + n[2] * A.radius],
        to: [hit.b[0] - n[0] * B.radius, hit.b[1] - n[1] * B.radius, hit.b[2] - n[2] * B.radius],
      };
    }
  });
  return best;
}

/** Key of the series that holds the smallest clearance between any two checked parts. */
export const CLEARANCE_KEY = 'clearance:min';

const fmt = (v: number) => (Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2));

/**
 * Adds the clearance check to a finished sweep: the smallest clearance at
 * every reached position as a series, the closest pair at each position, a
 * summary per pair of parts, and a warning for every pair that overlaps.
 * Does nothing when no part has a radius.
 */
export function addClearance(model: Model, res: SweepResult): void {
  res.clearance = [];
  if (res.steps.length === 0) return;
  const setup = clearanceSetup(model);
  if (setup.pairs.length === 0) return;
  const out = new Float64Array(setup.pairs.length);
  const pairs: ClearancePair[] = setup.pairs.map((pair) => ({
    a: setup.items[pair.i].id,
    b: setup.items[pair.j].id,
    nameA: setup.items[pair.i].name,
    nameB: setup.items[pair.j].name,
    min: Infinity,
    step: -1,
    overlaps: 0,
  }));
  let reached = 0;
  res.steps.forEach((step, k) => {
    if (!step.ok) {
      step.values[CLEARANCE_KEY] = NaN;
      step.closest = null;
      return;
    }
    reached++;
    const closest = clearanceAt(setup, res.bodyIds, res.origins, step.poses, out);
    step.closest = closest;
    step.values[CLEARANCE_KEY] = closest ? closest.clearance : NaN;
    pairs.forEach((pair, i) => {
      if (out[i] < pair.min) {
        pair.min = out[i];
        pair.step = k;
      }
      if (out[i] < 0) pair.overlaps++;
    });
  });
  if (reached === 0) return;
  res.series.push({ key: CLEARANCE_KEY, label: 'Smallest clearance between parts', unit: 'mm', group: 'geometry' });
  res.clearance = pairs.filter((p) => p.step >= 0).sort((p, q) => p.min - q.min);
  const hits = res.clearance.filter((p) => p.overlaps > 0);
  for (const p of hits.slice(0, 6)) {
    const at = res.steps[p.step].s;
    res.issues.push({
      level: 'warning',
      message:
        `"${p.nameA}" and "${p.nameB}" run into each other at ${p.overlaps} of ${reached} positions, ` +
        `deepest by ${fmt(-p.min)} mm at ${fmt(at)} ${res.driverUnit}.`,
    });
  }
  if (hits.length > 6) res.issues.push({ level: 'warning', message: `${hits.length - 6} more pairs of parts run into each other.` });
}
