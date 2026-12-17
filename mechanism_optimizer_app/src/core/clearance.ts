// Clearance between parts. Every part that has a radius is a set of round bars
// (capsules): the bars it was given, or else a spoke from the middle of its
// outline points to each of them. A rod or actuator with a radius is one bar
// between its ends. The clearance of two parts is the smallest gap between
// their bars; a negative value means they overlap by at least that much.
import { GROUND, type BodyPose, type ClearancePair, type ClosestPair, type Model, type SweepResult, type Vec3 } from './types';

export type { ClearancePair, ClosestPair };
import { outlinePoints } from './shape';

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

/** A place where two parts are joined: a point they turn about or are fixed at, or a line they slide along. */
interface Meeting {
  at: End;
  /** Set for a slide: a second point on the slide's line, carried by the same part. */
  along?: End;
}

export interface ClearanceSetup {
  items: Item[];
  /** Pairs of parts to check, each with the places where the two are joined. */
  pairs: { i: number; j: number; meetings: Meeting[] }[];
}

/**
 * Parts that are joined touch at the joint by design. What lies within this
 * many times their combined radius of a joint they share (of the point for a
 * hinge, ball joint, weld or rod end; of the line for a slide) is left out of
 * the comparison of those two parts. Everything else is compared. Two bars on
 * one pivot are therefore reported once they fold to within about 19 degrees
 * of each other.
 */
export const PIVOT_TRIM = 3;

const radiusOf = (r: number | undefined): number => (typeof r === 'number' && Number.isFinite(r) && r > 0 ? r : 0);
const gap = (p: Vec3, q: Vec3) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);

/**
 * The bars of a part. If it was given its own bars, those and nothing else.
 * Otherwise a spoke from the middle of its outline points to each of them; a
 * part with two points is one bar, a part with one point a ball.
 *
 * Spokes, not a chosen skeleton or every connection: the result then does not
 * depend on the order of the points or on how the model is placed, and does
 * not jump when a point moves a little. They are a guess at the shape. Where
 * the guess is wrong (two spokes of joined parts leaving a pin at a narrow
 * angle, a spoke running through a neighbour) the part's own bars say what is
 * really there.
 */
export function partBars(model: Model, bodyId: string): [Vec3, Vec3][] {
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  const ok = (p: Vec3 | undefined): p is Vec3 => !!p && p.every((v) => Number.isFinite(v));
  const body = model.bodies.find((b) => b.id === bodyId);
  const own: [Vec3, Vec3][] = [];
  for (const [a, b] of body?.bars ?? []) {
    const p = pos.get(a);
    const q = pos.get(b);
    if (ok(p) && ok(q)) own.push([p, q]);
  }
  if (own.length > 0) return own;
  const ids = outlinePoints(model, bodyId);
  if (ids.length === 0 && body?.com) ids.push(body.com);
  const at = ids.map((id) => pos.get(id)).filter(ok);
  if (at.length === 0) return [];
  if (at.length === 1) return [[at[0], at[0]]];
  if (at.length === 2) return [[at[0], at[1]]];
  const mid: Vec3 = [0, 1, 2].map((a) => at.reduce((sum, p) => sum + p[a], 0) / at.length) as Vec3;
  return at.map((p) => [mid, p] as [Vec3, Vec3]);
}

/** The bars of every part that has a radius, which pairs of parts are compared, and where each pair is joined. */
export function clearanceSetup(model: Model): ClearanceSetup {
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  const items: Item[] = [];
  let size = 0;
  for (const p of model.points) for (const q of model.points) size = Math.max(size, gap(p.pos, q.pos));
  const tol = 1e-6 * Math.max(1, size);

  // Parts welded together move as one. Ground is left out: what is welded to ground is a
  // separate thing standing in the world, not a piece of whatever else is mounted on ground.
  const groupOf = new Map<string, string>(model.bodies.map((b) => [b.id, b.id]));
  const group = (id: string): string => {
    let g = id;
    for (;;) {
      const up = groupOf.get(g);
      if (up === undefined || up === g) return g;
      g = up;
    }
  };
  for (const j of model.joints) {
    if (j.type !== 'fixed' || j.bodyA === GROUND || j.bodyB === GROUND) continue;
    const ga = group(j.bodyA);
    const gb = group(j.bodyB);
    if (ga !== gb) groupOf.set(ga, gb);
  }

  // A mount is a point on a part where something is attached: one side of a hinge, ball joint or
  // weld, or the end of a rod. Two mounts are the same pin when a joint holds them together, or
  // when they are the same point of the same rigid part. Pins are therefore told apart by what
  // they connect, not by where they are drawn: two pivots that only happen to lie at one place in
  // the drawn position stay two pivots.
  interface Mount {
    body: string;
    pos: Vec3;
    pin: number; // index of the mount that stands for its pin
    items: string[]; // what is attached here directly
  }
  const mounts: Mount[] = [];
  const rootOf = (i: number): number => {
    while (mounts[i].pin !== i) i = mounts[i].pin;
    return i;
  };
  const tie = (i: number, j: number) => {
    const a = rootOf(i);
    const b = rootOf(j);
    if (a !== b) mounts[Math.max(a, b)].pin = Math.min(a, b);
  };
  const mount = (body: string, at: Vec3, ...items: string[]): number => {
    mounts.push({ body, pos: at, pin: mounts.length, items });
    return mounts.length - 1;
  };
  const slides: { meeting: Meeting; a: string; b: string }[] = [];
  for (const j of model.joints) {
    const at = pos.get(j.point);
    if (!at) continue;
    const n = Math.hypot(j.axis[0], j.axis[1], j.axis[2]);
    if ((j.type === 'prismatic' || j.type === 'cylindrical') && n > 0) {
      // The line is fixed in the first part and the second part's joint point stays on it. Where
      // along the line the point is drawn says nothing, so a slide is never the same pin as
      // anything else: it joins only the two parts it is between.
      slides.push({
        meeting: { at: { body: j.bodyA, pos: at }, along: { body: j.bodyA, pos: [at[0] + j.axis[0] / n, at[1] + j.axis[1] / n, at[2] + j.axis[2] / n] } },
        a: j.bodyA,
        b: j.bodyB,
      });
      continue;
    }
    tie(mount(j.bodyA, at, `body:${j.bodyA}`), mount(j.bodyB, at, `body:${j.bodyB}`));
  }
  for (const l of model.links) {
    const a = pos.get(l.pointA);
    const b = pos.get(l.pointB);
    if (a) mount(l.bodyA, a, `link:${l.id}`, `body:${l.bodyA}`);
    if (b) mount(l.bodyB, b, `link:${l.id}`, `body:${l.bodyB}`);
  }
  for (let i = 0; i < mounts.length; i++) {
    for (let j = i + 1; j < mounts.length; j++) {
      if (group(mounts[i].body) === group(mounts[j].body) && gap(mounts[i].pos, mounts[j].pos) <= tol) tie(i, j);
    }
  }
  // Per pin: where it is, what is attached to it directly, and which rigid groups it sits on.
  const pins = new Map<number, { meeting: Meeting; direct: Set<string>; groups: Set<string> }>();
  mounts.forEach((m, i) => {
    const root = rootOf(i);
    let found = pins.get(root);
    if (!found) {
      found = { meeting: { at: { body: mounts[root].body, pos: mounts[root].pos } }, direct: new Set(), groups: new Set() };
      pins.set(root, found);
    }
    for (const id of m.items) found.direct.add(id);
    if (m.body !== GROUND) found.groups.add(group(m.body));
  });
  const bodyOf = (item: string): string | null => (item.startsWith('body:') ? item.slice(5) : null);
  /** Whether the item is on the pin: attached to it, or welded to a part that is. */
  const onPin = (pin: { direct: Set<string>; groups: Set<string> }, item: string): boolean => {
    if (pin.direct.has(item)) return true;
    const body = bodyOf(item);
    return body !== null && pin.groups.has(group(body));
  };
  /** The places where two checked items are joined. */
  const meetingsOf = (a: string, b: string): Meeting[] => {
    const ba = bodyOf(a);
    const bb = bodyOf(b);
    // Two parts welded to each other are compared everywhere except at the welds themselves.
    const welded = ba !== null && bb !== null && group(ba) === group(bb);
    const out: Meeting[] = [];
    for (const pin of pins.values()) {
      if (welded ? pin.direct.has(a) && pin.direct.has(b) : onPin(pin, a) && onPin(pin, b)) out.push(pin.meeting);
    }
    if (ba !== null && bb !== null && !welded) {
      for (const s of slides) {
        const ga = s.a === GROUND ? null : group(s.a);
        const gb = s.b === GROUND ? null : group(s.b);
        if ((group(ba) === ga && group(bb) === gb) || (group(ba) === gb && group(bb) === ga)) out.push(s.meeting);
      }
    }
    return out;
  };

  for (const b of model.bodies) {
    const radius = radiusOf(b.radius);
    // Ground has no shape of its own: a fixed obstacle is a part welded to ground.
    if (radius === 0 || b.id === GROUND) continue;
    const bars = partBars(model, b.id).map(([p, q]) => ({ a: { body: b.id, pos: p }, b: { body: b.id, pos: q } }));
    if (bars.length > 0) items.push({ id: `body:${b.id}`, name: b.name, radius, bars });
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
      pairs.push({ i, j, meetings: meetingsOf(items[i].id, items[j].id) });
    }
  }
  return { items, pairs };
}

/** World position of a drawn-position point carried by a part, for the given body poses. */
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

/**
 * What is left of the segments after removing everything closer than `r` to
 * the point x, or, when a unit direction is given, to the line through x in
 * that direction.
 */
function cutAround(segs: Seg[], x: Vec3, r: number, line?: Vec3): Seg[] {
  const out: Seg[] = [];
  for (const [p, q] of segs) {
    let d: Vec3 = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
    let w: Vec3 = [p[0] - x[0], p[1] - x[1], p[2] - x[2]];
    const full = d;
    if (line) {
      // only what is square to the line counts
      const dl = d[0] * line[0] + d[1] * line[1] + d[2] * line[2];
      const wl = w[0] * line[0] + w[1] * line[1] + w[2] * line[2];
      d = [d[0] - dl * line[0], d[1] - dl * line[1], d[2] - dl * line[2]];
      w = [w[0] - wl * line[0], w[1] - wl * line[1], w[2] - wl * line[2]];
    }
    const a = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    const b = d[0] * w[0] + d[1] * w[1] + d[2] * w[2];
    const c = w[0] * w[0] + w[1] * w[1] + w[2] * w[2] - r * r;
    const whole = full[0] * full[0] + full[1] * full[1] + full[2] * full[2];
    if (a <= 1e-18 * Math.max(1, whole)) {
      // a single point, or a bar that runs along the line: all of it is as far away as its start
      if (c >= 0) out.push([p, q]);
      continue;
    }
    const disc = b * b - a * c;
    if (disc <= 0) {
      out.push([p, q]); // stays clear all the way
      continue;
    }
    const root = Math.sqrt(disc);
    const t1 = (-b - root) / a;
    const t2 = (-b + root) / a;
    const at = (t: number): Vec3 => [p[0] + t * full[0], p[1] + t * full[1], p[2] + t * full[2]];
    if (t1 > 0) out.push([p, at(Math.min(t1, 1))]);
    if (t2 < 1) out.push([at(Math.max(t2, 0)), q]);
  }
  return out;
}

/**
 * Clearance of every checked pair at one position. `out[k]` receives the
 * clearance of setup.pairs[k], or Infinity when nothing of the two is left to
 * compare outside the joints they share. The return value is the closest
 * pair overall, or null when nothing can be compared.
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
    let sa = world[pair.i];
    let sb = world[pair.j];
    const cut = PIVOT_TRIM * (A.radius + B.radius);
    for (const m of pair.meetings) {
      const x = place(m.at, bodyIds, origins, poses);
      let line: Vec3 | undefined;
      if (m.along) {
        const y = place(m.along, bodyIds, origins, poses);
        line = [y[0] - x[0], y[1] - x[1], y[2] - x[2]];
      }
      sa = cutAround(sa, x, cut, line);
      sb = cutAround(sb, x, cut, line);
    }
    let least = Infinity;
    let hit: Nearest | null = null;
    for (const a of sa) {
      for (const b of sb) {
        const near = segmentDistance(a[0], a[1], b[0], b[1]);
        if (near.d < least) {
          least = near.d;
          hit = near;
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

const setups = new WeakMap<Model, ClearanceSetup>();

/**
 * The gap between two named items ('body:<id>' or 'link:<id>') at one position of a sweep of the
 * model: their clearance and the nearest points on their surfaces. Null when the position is not
 * reached, the two are not both checked, or nothing of them lies outside the joints they share.
 */
export function gapOfPair(model: Model, res: SweepResult, stepIndex: number, a: string, b: string): ClosestPair | null {
  const step = res.steps[stepIndex];
  if (!step || !step.ok) return null;
  let setup = setups.get(model);
  if (!setup) {
    setup = clearanceSetup(model);
    setups.set(model, setup);
  }
  const pair = setup.pairs.find((x) => {
    const ia = setup.items[x.i].id;
    const ib = setup.items[x.j].id;
    return (ia === a && ib === b) || (ia === b && ib === a);
  });
  if (!pair) return null;
  return clearanceAt({ items: setup.items, pairs: [pair] }, res.bodyIds, res.origins, step.poses, new Float64Array(1));
}

/** Key of the series that holds the smallest clearance between any two checked parts. */
export const CLEARANCE_KEY = 'clearance:min';

const fmt = (v: number) => String(Number(Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2)));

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
  if (setup.pairs.length === 0) {
    const opt = model.optimization;
    if (opt.objective.metric === CLEARANCE_KEY || opt.constraints.some((con) => con.metric === CLEARANCE_KEY)) {
      res.issues.push({
        level: 'warning',
        message: 'The optimization uses the smallest clearance between parts, but fewer than two parts have a radius, so there is nothing to measure. Give the parts concerned a bar radius.',
      });
    }
    return;
  }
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
  let blank = 0;
  res.steps.forEach((step, k) => {
    if (!step.ok) {
      step.values[CLEARANCE_KEY] = NaN;
      step.closest = null;
      return;
    }
    reached++;
    const closest = clearanceAt(setup, res.bodyIds, res.origins, step.poses, out);
    step.closest = closest;
    // Nothing to compare here: no limit on the clearance at this position (summaries skip it).
    step.values[CLEARANCE_KEY] = closest ? closest.clearance : Infinity;
    if (!closest) blank++;
    pairs.forEach((pair, i) => {
      if (out[i] < pair.min) {
        pair.min = out[i];
        pair.step = k;
      }
      if (out[i] < 0) pair.overlaps++;
    });
  });
  if (reached === 0) return;
  if (blank === reached) {
    // nothing was compared anywhere: say so instead of showing an empty quantity
    for (const step of res.steps) {
      delete step.values[CLEARANCE_KEY];
      delete step.closest;
    }
    res.issues.push({
      level: 'warning',
      message: `Clearance is not checked: of the parts with a radius, nothing lies further than ${PIVOT_TRIM} times their combined radius from the joints they share. Use smaller radii, or add outline points to the parts.`,
    });
    return;
  }
  if (blank > 0) {
    res.issues.push({
      level: 'warning',
      message: `At ${blank} of ${reached} positions nothing of the parts lies outside the joints they share, so there is no clearance figure there.`,
    });
  }
  res.series.push({ key: CLEARANCE_KEY, label: 'Smallest clearance between parts', unit: 'mm', group: 'geometry' });
  res.clearance = pairs.filter((p) => p.step >= 0).sort((p, q) => p.min - q.min);
  const hits = res.clearance.filter((p) => p.overlaps > 0);
  for (const p of hits.slice(0, 6)) {
    const at = res.steps[p.step].s;
    res.issues.push({
      level: 'warning',
      message:
        `"${p.nameA}" and "${p.nameB}" run into each other at ${p.overlaps} of ${reached} positions, ` +
        `deepest by ${fmt(-p.min)} mm at ${fmt(at)} ${res.driverUnit}.` +
        (p.overlaps === reached && reached > 1
          ? ' They overlap in every position, which points to the simple shapes rather than the motion: check the two radii, or give a part its own bars under Bodies.'
          : ''),
    });
  }
  if (hits.length > 6) res.issues.push({ level: 'warning', message: `${hits.length - 6} more pairs of parts run into each other.` });
}
