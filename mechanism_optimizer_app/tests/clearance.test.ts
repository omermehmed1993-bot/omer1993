import { describe, expect, test } from 'vitest';
import { GROUND, pointAt, runSweep, type Model, type Vec3 } from '../src/core';
import { PIVOT_TRIM, clearanceAt, clearanceSetup, segmentDistance } from '../src/core/clearance';
import { mulberry32 } from '../src/core/math';
import { moved, rotation } from './models';

const at = (p: Vec3, q: Vec3, t: number): Vec3 => [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]), p[2] + t * (q[2] - p[2])];
const dist = (a: Vec3, b: Vec3) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

/** Distance between two segments by brute force: a grid over both, refined around the best cell. */
function bruteDistance(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3): number {
  let lo1 = 0, hi1 = 1, lo2 = 0, hi2 = 1;
  let best = Infinity;
  for (let level = 0; level < 24; level++) {
    const n = 20;
    let bs = 0, bt = 0, here = Infinity;
    for (let i = 0; i <= n; i++) {
      for (let k = 0; k <= n; k++) {
        const s = lo1 + ((hi1 - lo1) * i) / n;
        const t = lo2 + ((hi2 - lo2) * k) / n;
        const d = dist(at(p1, q1, s), at(p2, q2, t));
        if (d < here) { here = d; bs = s; bt = t; }
      }
    }
    best = Math.min(best, here);
    const w1 = (hi1 - lo1) / n, w2 = (hi2 - lo2) / n;
    lo1 = Math.max(0, bs - 3 * w1); hi1 = Math.min(1, bs + 3 * w1);
    lo2 = Math.max(0, bt - 3 * w2); hi2 = Math.min(1, bt + 3 * w2);
  }
  return best;
}

describe('distance between two bars', () => {
  test('matches a brute-force search for 400 random pairs', () => {
    const rnd = mulberry32(7);
    const v = (): Vec3 => [rnd() * 200 - 100, rnd() * 200 - 100, rnd() * 200 - 100];
    for (let i = 0; i < 400; i++) {
      const [p1, q1, p2, q2] = [v(), v(), v(), v()];
      const near = segmentDistance(p1, q1, p2, q2);
      const brute = bruteDistance(p1, q1, p2, q2);
      // the reported points lie on the two bars and are that far apart, so the true minimum is no larger;
      // the search can only end at or above the true minimum
      expect(dist(near.a, near.b)).toBeCloseTo(near.d, 9);
      expect(near.d).toBeLessThanOrEqual(brute + 1e-9);
      expect(near.d).toBeGreaterThan(brute - 1e-6);
    }
  });

  test('special cases: crossing, parallel, in line, end to end, single points', () => {
    expect(segmentDistance([-1, 0, 0], [1, 0, 0], [0, -1, 0], [0, 1, 0]).d).toBeCloseTo(0, 12); // crossing
    expect(segmentDistance([-1, 0, 0], [1, 0, 0], [0, -1, 5], [0, 1, 5]).d).toBeCloseTo(5, 12); // skew, square
    expect(segmentDistance([0, 0, 0], [10, 0, 0], [3, 4, 0], [20, 4, 0]).d).toBeCloseTo(4, 12); // parallel, overlapping
    expect(segmentDistance([0, 0, 0], [10, 0, 0], [13, 4, 0], [20, 4, 0]).d).toBeCloseTo(5, 12); // parallel, offset
    expect(segmentDistance([0, 0, 0], [10, 0, 0], [12, 0, 0], [20, 0, 0]).d).toBeCloseTo(2, 12); // in line
    expect(segmentDistance([0, 0, 0], [10, 0, 0], [5, 0, 0], [20, 0, 0]).d).toBeCloseTo(0, 12); // in line, overlapping
    expect(segmentDistance([0, 0, 0], [0, 0, 0], [3, 4, 0], [3, 4, 0]).d).toBeCloseTo(5, 12); // two points
    expect(segmentDistance([0, 0, 0], [0, 0, 0], [-5, 2, 0], [5, 2, 0]).d).toBeCloseTo(2, 12); // point and bar
  });
});

/** An arm that swings up towards a fixed cross bar. */
function armAndPost(): Model {
  return {
    name: 'arm and post',
    points: [
      { id: 'O', name: 'Hinge', pos: [0, 0, 0] },
      { id: 'T', name: 'Tip', pos: [600, 0, 0] },
      { id: 'P1', name: 'Post foot', pos: [400, -100, 200] },
      { id: 'P2', name: 'Post top', pos: [400, 100, 200] },
    ],
    bodies: [
      { id: GROUND, name: 'Ground', mass: 0 },
      { id: 'arm', name: 'Arm', mass: 0, radius: 10 },
      { id: 'post', name: 'Post', mass: 0, radius: 15, shape: ['P2'] },
    ],
    joints: [
      { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, -1, 0], motor: true },
      { id: 'w', name: 'Weld', type: 'fixed', bodyA: GROUND, bodyB: 'post', point: 'P1', axis: [0, 0, 1] },
    ],
    links: [],
    loads: [{ id: 'f', name: 'Tip load', body: 'arm', point: 'T', force: [0, 0, -10] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'h' }, from: -20, to: 60, steps: 40 },
    optimization: { variables: [], objective: { metric: 'motor:h', aggregate: 'peak', goal: 'min' }, constraints: [] },
  };
}

/** Shoulder and elbow in one plane; the elbow is driven so the forearm folds back onto the upper arm. */
function foldingArm(bracket: boolean): Model {
  return {
    name: 'folding arm',
    points: [
      { id: 'S', name: 'Shoulder', pos: [0, 0, 0] }, { id: 'E', name: 'Elbow', pos: [300, 0, 0] },
      { id: 'K', name: 'Bracket', pos: [150, 0, 80] }, { id: 'W', name: 'Wrist', pos: [550, 0, 0] },
    ],
    bodies: [
      { id: GROUND, name: 'Ground', mass: 0 },
      { id: 'upper', name: 'Upper arm', mass: 0, radius: 8, shape: bracket ? ['K'] : [] },
      { id: 'fore', name: 'Forearm', mass: 0, radius: 8 },
    ],
    joints: [
      { id: 's', name: 'Shoulder', type: 'revolute', bodyA: GROUND, bodyB: 'upper', point: 'S', axis: [0, -1, 0], motor: true },
      { id: 'e', name: 'Elbow', type: 'revolute', bodyA: 'upper', bodyB: 'fore', point: 'E', axis: [0, -1, 0], motor: true },
    ],
    links: [],
    loads: [{ id: 'f', name: 'Load', body: 'fore', point: 'W', force: [0, 0, -10] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'e' }, from: 0, to: 170, steps: 34 },
    optimization: { variables: [], objective: { metric: 'motor:e', aggregate: 'peak', goal: 'min' }, constraints: [] },
  };
}

const gapsOf = (model: Model) => {
  const res = runSweep(model);
  const setup = clearanceSetup(model);
  const out = new Float64Array(setup.pairs.length);
  const gaps = res.steps.map((step) => {
    clearanceAt(setup, res.bodyIds, res.origins, step.poses, out);
    return out[0];
  });
  return { res, setup, gaps };
};

describe('clearance between parts', () => {
  test('arm against a cross bar: the gap follows from plane geometry at every position', () => {
    const model = armAndPost();
    const res = runSweep(model);
    const setup = clearanceSetup(model);
    expect(setup.items.map((i) => i.name)).toEqual(['Arm', 'Post']);
    expect(setup.pairs.length).toBe(1);
    const out = new Float64Array(setup.pairs.length);
    let touched = 0;
    res.steps.forEach((step, k) => {
      const closest = clearanceAt(setup, res.bodyIds, res.origins, step.poses, out)!;
      // the bar is square to the plane of motion and meets it at (400, 200): distance from that point to the arm axis
      const tip = pointAt(res, k, 'arm', [600, 0, 0]);
      const along = (400 * tip[0] + 200 * tip[2]) / 600;
      const expected = along >= 0 && along <= 600 ? Math.abs(400 * tip[2] - 200 * tip[0]) / 600 : Math.min(Math.hypot(400, 200), Math.hypot(400 - tip[0], 200 - tip[2]));
      expect(out[0]).toBeCloseTo(expected - 25, 8);
      expect(closest.clearance).toBeCloseTo(out[0], 12);
      expect(dist(closest.from, closest.to)).toBeCloseTo(Math.abs(expected - 25), 6);
      if (out[0] < 0) touched++;
    });
    expect(touched).toBeGreaterThan(0); // the arm sweeps through the bar's height
    expect(touched).toBeLessThan(res.steps.length);
  });

  test('the same gaps wherever the mechanism is placed', () => {
    const model = armAndPost();
    const turned = moved(model, rotation([0.4, 0.5, -0.6], 0.8), [70, -20, 300]);
    const a = runSweep(model);
    const b = runSweep(turned);
    const sa = clearanceSetup(model);
    const sb = clearanceSetup(turned);
    const oa = new Float64Array(1);
    const ob = new Float64Array(1);
    a.steps.forEach((step, k) => {
      clearanceAt(sa, a.bodyIds, a.origins, step.poses, oa);
      clearanceAt(sb, b.bodyIds, b.origins, b.steps[k].poses, ob);
      expect(ob[0]).toBeCloseTo(oa[0], 7);
    });
  });

  test('two bars on one pivot: compared beyond three combined radii from it, a closed form in the fold angle', () => {
    const { res, setup, gaps } = gapsOf(foldingArm(false));
    expect(setup.pairs.length).toBe(1);
    expect(PIVOT_TRIM).toBe(3);
    res.steps.forEach((step, k) => {
      const between = ((180 - step.s) * Math.PI) / 180; // angle between the two bars at the elbow
      expect(gaps[k]).toBeCloseTo(16 * (2 * PIVOT_TRIM * Math.sin(between / 2) - 1), 8);
    });
    // straight arm: the cut ends are 2 x 48 mm apart; folded to 10 degrees they overlap
    expect(gaps[0]).toBeCloseTo(96 - 16, 9);
    expect(gaps[gaps.length - 1]).toBeLessThan(0);
    // the overlap starts where the bars are within 2 asin(1/6) = 19.19 degrees of each other
    const first = gaps.findIndex((g) => g < 0);
    expect(180 - res.steps[first].s).toBeLessThan(19.19);
    expect(180 - res.steps[first - 1].s).toBeGreaterThan(19.19);
  });

  test('a part with a bracket: bars away from the pivot are compared in full', () => {
    const { res, setup, gaps } = gapsOf(foldingArm(true));
    expect(setup.pairs.length).toBe(1);
    expect(setup.items[0].bars.length).toBe(3); // shoulder-elbow, shoulder-bracket, bracket-elbow
    const S: Vec3 = [0, 0, 0];
    const E: Vec3 = [300, 0, 0];
    const K: Vec3 = [150, 0, 80];
    const cut = 3 * 16;
    const towards = (from: Vec3, to: Vec3, d: number): Vec3 => at(from, to, d / dist(from, to));
    res.steps.forEach((_, k) => {
      const W = pointAt(res, k, 'fore', [550, 0, 0]);
      const fore0 = towards(E, W, cut);
      const byHand = Math.min(
        segmentDistance(fore0, W, S, K).d, // the bar that does not reach the elbow: all of it
        segmentDistance(fore0, W, S, towards(E, S, cut)).d,
        segmentDistance(fore0, W, K, towards(E, K, cut)).d,
      );
      expect(gaps[k]).toBeCloseTo(byHand - 16, 8);
    });
    // folded far enough the forearm crosses the shoulder-bracket bar: the bar axes meet
    expect(Math.min(...gaps)).toBeCloseTo(-16, 6);
  });

  test('bars that slide on or are welded to each other are not compared there', () => {
    const model = foldingArm(false);
    model.joints[1] = { ...model.joints[1], type: 'prismatic', axis: [1, 0, 0] };
    model.sweep = { ...model.sweep, from: -100, to: 100, steps: 10 };
    expect(clearanceSetup(model).pairs.length).toBe(0);
    model.joints[1] = { ...model.joints[1], type: 'fixed' };
    expect(clearanceSetup(model).pairs.length).toBe(0);
  });

  test('a part without a radius is not checked; an actuator is one bar, cut back at its mount', () => {
    const model = armAndPost();
    model.bodies = model.bodies.map((b) => (b.id === 'post' ? { ...b, radius: undefined } : b));
    expect(clearanceSetup(model).pairs.length).toBe(0);
    model.points.push({ id: 'G', name: 'Base', pos: [200, 0, -300] }, { id: 'M', name: 'Mount', pos: [300, 0, 0] });
    model.links.push({ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'M', radius: 12 });
    const setup = clearanceSetup(model);
    expect(setup.items.map((i) => i.name)).toEqual(['Arm', 'Actuator']);
    // the actuator is mounted on the arm: both arm bars run into the mount, so both are cut back there
    expect(setup.pairs.length).toBe(1);
    expect(setup.pairs[0].trim.size).toBe(2);
    const res = runSweep(model);
    const out = new Float64Array(1);
    res.steps.forEach((step, k) => {
      clearanceAt(setup, res.bodyIds, res.origins, step.poses, out);
      // angle at the mount between the actuator and whichever half of the arm is closer to it
      const M = pointAt(res, k, 'arm', [300, 0, 0]);
      const u: Vec3 = [200 - M[0], 0 - M[1], -300 - M[2]];
      const cos = (u[0] * M[0] + u[1] * M[1] + u[2] * M[2]) / (Math.hypot(...u) * 300);
      const between = Math.acos(Math.min(1, Math.abs(cos)));
      expect(out[0]).toBeCloseTo(22 * (2 * PIVOT_TRIM * Math.sin(between / 2) - 1), 7);
    });
  });
});
