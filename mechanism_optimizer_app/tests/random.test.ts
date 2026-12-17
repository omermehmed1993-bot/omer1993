import { describe, expect, test } from 'vitest';
import { GROUND, runSweep, type Joint, type Link, type Model, type Point, type Vec3 } from '../src/core';
import { mulberry32 } from '../src/core/math';
import { freeBodyError, geometryError, momentScale, seriesDifference, workError } from './invariants';
import { moved, reordered, rotation } from './models';

/**
 * Mechanisms generated from a seed: a tree of parts joined by hinges, slides,
 * welds, turn-and-slide and ball joints, every freedom held by a motor or by
 * enough actuators, sometimes with an extra rod that closes a loop and an
 * extra actuator that shares a freedom. Nothing about them is tuned, so they
 * reach combinations the hand-built cases do not.
 */
export function randomMechanism(seed: number): Model {
  const rnd = mulberry32(seed);
  const pick = <T>(xs: T[]): T => xs[Math.floor(rnd() * xs.length)];
  const span = (lo: number, hi: number) => lo + (hi - lo) * rnd();
  const vec = (r: number): Vec3 => [span(-r, r), span(-r, r), span(-r, r)];
  const axis = (): Vec3 => {
    for (;;) {
      const v = vec(1);
      const n = Math.hypot(v[0], v[1], v[2]);
      if (n > 0.3) return [v[0] / n, v[1] / n, v[2] / n];
    }
  };

  const points: Point[] = [];
  const point = (id: string, pos: Vec3) => {
    points.push({ id, name: id, pos: [Math.round(pos[0] * 100) / 100, Math.round(pos[1] * 100) / 100, Math.round(pos[2] * 100) / 100] });
    return id;
  };
  const bodies: Model['bodies'] = [{ id: GROUND, name: 'Ground', mass: 0 }];
  const joints: Joint[] = [];
  const links: Link[] = [];
  const loads: Model['loads'] = [];
  const centre = new Map<string, Vec3>([[GROUND, [0, 0, 0]]]);
  const drivable: Model['sweep']['driver'][] = [];
  let n = 0;
  // An actuator across a joint has its two ends in unrelated directions from that joint, so it
  // is neither fully extended nor folded in the drawn position and has a real lever arm.
  const actuator = (a: string, b: string, kind: 'rod' | 'actuator' = 'actuator', about?: Vec3) => {
    const id = `${kind === 'rod' ? 'r' : 'a'}${n++}`;
    const ca = about ?? centre.get(a)!;
    const cb = about ?? centre.get(b)!;
    const off = (): Vec3 => {
      const d = axis();
      const r = span(110, 220);
      return [d[0] * r, d[1] * r, d[2] * r];
    };
    const oa = off();
    const ob = off();
    links.push({
      id, name: id, kind,
      bodyA: a, pointA: point(`${id}a`, [ca[0] + oa[0], ca[1] + oa[1], ca[2] + oa[2]]),
      bodyB: b, pointB: point(`${id}b`, [cb[0] + ob[0], cb[1] + ob[1], cb[2] + ob[2]]),
    });
    return id;
  };

  const count = 3 + Math.floor(rnd() * 6); // 3 to 8 moving parts
  for (let i = 0; i < count; i++) {
    const id = `b${i}`;
    const parent = pick(bodies.map((b) => b.id));
    const pc = centre.get(parent)!;
    const c: Vec3 = [pc[0] + span(-300, 300), pc[1] + span(-300, 300), pc[2] + span(100, 350)];
    centre.set(id, c);
    const com = rnd() < 0.8 ? point(`c${i}`, [c[0] + span(-60, 60), c[1] + span(-60, 60), c[2] + span(-60, 60)]) : undefined;
    bodies.push({ id, name: id, mass: com ? span(0.5, 8) : 0, com });
    const jp: Vec3 = [(pc[0] + c[0]) / 2 + span(-40, 40), (pc[1] + c[1]) / 2 + span(-40, 40), (pc[2] + c[2]) / 2 + span(-40, 40)];
    const at = point(`j${i}`, jp);
    const roll = rnd();
    const type: Joint['type'] = roll < 0.4 ? 'revolute' : roll < 0.6 ? 'prismatic' : roll < 0.72 ? 'fixed' : roll < 0.86 ? 'cylindrical' : 'spherical';
    const base = { id: `j${i}`, name: `j${i}`, bodyA: parent, bodyB: id, point: at, axis: axis() };
    if (type === 'revolute' || type === 'prismatic') {
      if (rnd() < 0.6) {
        joints.push({ ...base, type, motor: true });
        drivable.push({ kind: 'joint', id: base.id });
      } else {
        joints.push({ ...base, type });
        drivable.push({ kind: 'link', id: actuator(parent, id, 'actuator', jp) });
      }
    } else {
      joints.push({ ...base, type });
      const need = type === 'cylindrical' ? 2 : type === 'spherical' ? 3 : 0;
      for (let k = 0; k < need; k++) drivable.push({ kind: 'link', id: actuator(parent, id, 'actuator', jp) });
    }
    if (rnd() < 0.5) {
      loads.push({ id: `f${i}`, name: `f${i}`, body: id, point: point(`q${i}`, [c[0] + span(-80, 80), c[1] + span(-80, 80), c[2] + span(-80, 80)]), force: vec(60), follow: rnd() < 0.25 });
    }
  }
  if (loads.length === 0) loads.push({ id: 'f', name: 'f', body: `b${count - 1}`, point: point('q', centre.get(`b${count - 1}`)!), force: [15, -25, -40] });

  const extra = rnd();
  const two = () => {
    const a = pick(bodies.map((b) => b.id));
    const others = bodies.map((b) => b.id).filter((x) => x !== a);
    return [a, pick(others)] as const;
  };
  if (extra < 0.3) actuator(...two(), 'rod'); // closes a loop: some actuators must follow the moving one
  else if (extra < 0.55) actuator(...two()); // one actuator more than there are freedoms

  const driver = pick(drivable);
  const turning = driver.kind === 'joint' && joints.find((j) => j.id === driver.id)!.type === 'revolute';
  const reach = turning ? span(4, 12) : span(5, 15);
  return {
    name: `random ${seed}`,
    points, bodies, joints, links, loads,
    gravity: [0, 0, -9.81],
    sweep: { driver, from: -reach, to: reach, steps: 8 },
    optimization: { variables: [], objective: { metric: `coord:${joints[0].id}`, aggregate: 'peak', goal: 'min' }, constraints: [] },
  };
}

const SEEDS = Array.from({ length: 120 }, (_, i) => 1000 + i * 7);

/** Work balance with a check that a leftover is only the step size: it must shrink as the steps do. */
function workHolds(model: Model): boolean {
  const at = (steps: number) => workError({ ...model, sweep: { ...model.sweep, steps } }, runSweep({ ...model, sweep: { ...model.sweep, steps } }));
  const coarse = at(100);
  if (coarse < 1e-3) return true;
  const fine = at(400); // the trapezium rule is second order: 4 times the steps, 16 times smaller
  return fine < coarse / 8;
}

describe('randomly generated mechanisms obey the same physical laws', () => {
  let complete = 0;
  test.each(SEEDS)('seed %i', (seed) => {
    const model = randomMechanism(seed);
    const res = runSweep(model);
    const errors = res.issues.filter((i) => i.level === 'error');
    // The extra rod can lock the very motion that was chosen to be moved; that must be reported, not hidden.
    if (errors.length > 0) {
      expect(model.links.some((l) => l.kind === 'rod')).toBe(true);
      expect(errors.map((e) => e.message).join()).toContain('cannot change: the joints and rods hold it fixed');
      expect(res.steps).toEqual([]);
      return;
    }
    expect(res.analysis!.free).toBe(0);
    // The drawn position is always reached. An actuator can run out of stroke inside the range;
    // whatever is reached must be a single stretch around the drawn position, and must be right.
    const zero = res.steps.findIndex((s) => Math.abs(s.s) < 1e-9);
    expect(res.steps[zero].ok).toBe(true);
    const reached = res.steps.map((s) => s.ok);
    const firstOk = reached.indexOf(true);
    const lastOk = reached.lastIndexOf(true);
    expect(reached.slice(firstOk, lastOk + 1).every(Boolean)).toBe(true);
    expect(res.steps.every((s) => !s.ok || s.balanced)).toBe(true);
    expect(geometryError(model, res)).toBeLessThan(1e-6);
    expect(freeBodyError(model, res)).toBeLessThan(1e-6);
    if (!reached.every(Boolean)) return;
    complete++;

    expect(workHolds(model)).toBe(true);

    // When no freedom has more actuators than it needs, the answer is unique and must not depend
    // on where the mechanism sits in space or on the order of the lists.
    if (res.analysis!.repeatedActuators === 0 && res.analysis!.redundant === 0 && res.analysis!.followers.length === 0) {
      const keys = res.series.map((s) => s.key);
      const floor = momentScale(model);
      const elsewhere = runSweep(moved(model, rotation([0.6, 0.2, -0.7], 1.3), [-200, 310, 75]));
      expect(seriesDifference(res, elsewhere, keys, () => 1, floor)).toBeLessThan(1e-5);
      expect(seriesDifference(res, runSweep(reordered(model)), keys, () => 1, floor)).toBeLessThan(1e-5);
    }
  });
  test('most of them move through their whole range', () => {
    expect(complete).toBeGreaterThan(SEEDS.length * 0.6);
  });
});
