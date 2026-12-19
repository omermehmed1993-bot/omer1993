import { describe, expect, test } from 'vitest';
import { CLEARANCE_KEY, GROUND, aggregate, armPreset, excavatorPreset, optimizeSync, pointAt, runSweep, validateModel, type Model, type Vec3 } from '../src/core';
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

  test('a part with three points is three spokes from its middle; its own bars replace them', () => {
    const S: Vec3 = [0, 0, 0];
    const E: Vec3 = [300, 0, 0];
    const K: Vec3 = [150, 0, 80];
    const G: Vec3 = [150, 0, 80 / 3]; // middle of the three points
    const cut = 3 * 16;
    const towards = (from: Vec3, to: Vec3, d: number): Vec3 => at(from, to, d / dist(from, to));
    const check = (model: Model, own: boolean) => {
      const { res, setup, gaps } = gapsOf(model);
      expect(setup.pairs.length).toBe(1);
      expect(setup.items[0].bars.length).toBe(own ? 2 : 3);
      res.steps.forEach((_, k) => {
        const W = pointAt(res, k, 'fore', [550, 0, 0]);
        const fore0 = towards(E, W, cut); // the forearm, from 48 mm beyond the elbow
        const byHand = own
          ? Math.min(
              segmentDistance(fore0, W, S, K).d, // the bar from shoulder to bracket, nowhere near the elbow
              segmentDistance(fore0, W, S, towards(E, S, cut)).d, // the bar to the elbow, up to 48 mm from it
            )
          : Math.min(
              segmentDistance(fore0, W, G, S).d, // spokes that stay clear of the elbow: all of them
              segmentDistance(fore0, W, G, K).d,
              segmentDistance(fore0, W, G, towards(E, G, cut)).d, // the spoke to the elbow, up to 48 mm from it
            );
        expect(gaps[k]).toBeCloseTo(byHand - 16, 8);
      });
      return gaps;
    };
    check(foldingArm(true), false);
    const edged = foldingArm(true);
    edged.bodies[1] = { ...edged.bodies[1], bars: [['S', 'E'], ['S', 'K']] };
    const gaps = check(edged, true);
    // folded far enough the forearm crosses the bar from shoulder to bracket: the axes meet
    expect(Math.min(...gaps)).toBeCloseTo(-16, 6);
  });

  test('a tube sliding in a tube is not a collision: what lies along the slide is left out', () => {
    const model = foldingArm(false);
    model.joints[1] = { ...model.joints[1], type: 'prismatic', axis: [1, 0, 0] };
    model.sweep = { ...model.sweep, from: -100, to: 100, steps: 10 };
    const res = runSweep(model);
    expect(res.series.some((x) => x.key === CLEARANCE_KEY)).toBe(false);
    expect(res.issues.some((i) => i.message.includes('Clearance is not checked'))).toBe(true);
    expect(res.issues.some((i) => i.message.includes('run into each other'))).toBe(false);
  });

  test('a part without a radius is not checked; an actuator is one bar, cut back at its mount', () => {
    const model = armAndPost();
    model.bodies = model.bodies.map((b) => (b.id === 'post' ? { ...b, radius: undefined } : b));
    expect(clearanceSetup(model).pairs.length).toBe(0);
    model.points.push({ id: 'G', name: 'Base', pos: [200, 0, -300] }, { id: 'M', name: 'Mount', pos: [300, 0, 0] });
    model.links.push({ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'M', radius: 12 });
    const setup = clearanceSetup(model);
    expect(setup.items.map((i) => i.name)).toEqual(['Arm', 'Actuator']);
    // the actuator is mounted on the arm: around the mount, arm and actuator are both left out
    expect(setup.pairs.length).toBe(1);
    expect(setup.pairs[0].meetings.length).toBe(1);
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

describe('clearance in the results of a sweep', () => {
  test('the series, the summary per pair and the warning agree with a direct count', () => {
    const model = armAndPost();
    const res = runSweep(model);
    expect(res.series.some((x) => x.key === CLEARANCE_KEY && x.unit === 'mm')).toBe(true);
    const setup = clearanceSetup(model);
    const out = new Float64Array(1);
    let least = Infinity;
    let where = -1;
    let overlaps = 0;
    res.steps.forEach((step, k) => {
      clearanceAt(setup, res.bodyIds, res.origins, step.poses, out);
      expect(step.values[CLEARANCE_KEY]).toBeCloseTo(out[0], 12);
      expect(step.closest!.clearance).toBeCloseTo(out[0], 12);
      if (out[0] < least) { least = out[0]; where = k; }
      if (out[0] < 0) overlaps++;
    });
    expect(res.clearance).toEqual([{ a: 'body:arm', b: 'body:post', nameA: 'Arm', nameB: 'Post', min: least, step: where, overlaps }]);
    // the arm passes through the bar: at the step nearest atan(200/400) = 26.57 deg the axes almost meet
    expect(res.steps[where].s).toBe(26);
    expect(least).toBeCloseTo(Math.hypot(400, 200) * Math.sin((26.565051177 - 26) * (Math.PI / 180)) - 25, 6);
    const note = res.issues.find((i) => i.message.includes('run into each other'))!;
    expect(note.message).toContain(`"Arm" and "Post" run into each other at ${overlaps} of 41 positions`);
    expect(note.message).toContain('at 26 deg');
    expect(aggregate(res, CLEARANCE_KEY, 'min')).toBeCloseTo(least, 12);
  });

  test('nothing is added when no part has a radius, and a bad radius or outline point is refused', () => {
    const model = armAndPost();
    const plain: Model = { ...model, bodies: model.bodies.map((b) => ({ ...b, radius: undefined })) };
    const res = runSweep(plain);
    expect(res.series.some((x) => x.key === CLEARANCE_KEY)).toBe(false);
    expect(res.clearance).toEqual([]);
    expect(res.steps.every((step) => step.closest === undefined && !(CLEARANCE_KEY in step.values))).toBe(true);
    const bad: Model = { ...model, bodies: model.bodies.map((b) => (b.id === 'arm' ? { ...b, radius: -3 } : b)) };
    expect(validateModel(bad).some((i) => i.level === 'error' && i.message.includes('radius'))).toBe(true);
    const lost: Model = { ...model, bodies: model.bodies.map((b) => (b.id === 'post' ? { ...b, shape: ['gone'] } : b)) };
    expect(validateModel(lost).some((i) => i.level === 'error' && i.message.includes('outline point'))).toBe(true);
  });

  test('positions that are not reached have no clearance and are not counted', () => {
    const arm = armPreset();
    const model: Model = {
      ...arm,
      bodies: arm.bodies.map((b) => (b.id === 'arm' ? { ...b, radius: 15 } : b)),
      links: arm.links.map((l) => ({ ...l, radius: 12 })),
      sweep: { driver: { kind: 'link', id: 'act' }, from: -200, to: 400, steps: 30 }, // more than the actuator can reach, both ways
    };
    const res = runSweep(model);
    const reached = res.steps.filter((x) => x.ok).length;
    expect(reached).toBeGreaterThan(5);
    expect(reached).toBeLessThan(res.steps.length);
    for (const step of res.steps) {
      if (step.ok) expect(Number.isFinite(step.values[CLEARANCE_KEY])).toBe(true);
      else {
        expect(Number.isNaN(step.values[CLEARANCE_KEY])).toBe(true);
        expect(step.closest).toBeNull();
      }
    }
    expect(res.clearance[0].overlaps).toBeLessThanOrEqual(reached);
    expect(res.steps[res.clearance[0].step].ok).toBe(true);
  });
});

describe('clearance in the optimizer', () => {
  /** A ball that can be moved up and down between a swinging arm above it and a fixed bar below it. */
  function ballBetween(): Model {
    const base = armAndPost();
    return {
      ...base,
      points: [
        { id: 'O', name: 'Hinge', pos: [0, 0, 0] }, { id: 'T', name: 'Tip', pos: [600, 0, 0] },
        { id: 'Q', name: 'Ball', pos: [400, 0, -300] },
        { id: 'P1', name: 'Bar end 1', pos: [400, -100, -650] }, { id: 'P2', name: 'Bar end 2', pos: [400, 100, -650] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'arm', name: 'Arm', mass: 0, radius: 10 },
        { id: 'ball', name: 'Ball', mass: 0, radius: 20 },
        { id: 'post', name: 'Bar', mass: 0, radius: 10, shape: ['P2'] },
      ],
      joints: [
        base.joints[0],
        { id: 'wq', name: 'Ball weld', type: 'fixed', bodyA: GROUND, bodyB: 'ball', point: 'Q', axis: [0, 0, 1] },
        { id: 'w', name: 'Bar weld', type: 'fixed', bodyA: GROUND, bodyB: 'post', point: 'P1', axis: [0, 0, 1] },
      ],
      optimization: {
        variables: [{ point: 'Q', axis: 2, min: -600, max: -200 }],
        objective: { metric: CLEARANCE_KEY, aggregate: 'min', goal: 'max' },
        constraints: [],
      },
    };
  }

  test('largest smallest clearance: the ball ends where it is as far from the arm as from the bar', () => {
    const model = ballBetween();
    // Lowest arm position is -20 deg: distance from (400, z) to that line is -(400 sin20 + z cos20).
    // Distance to the bar is z + 650. Equal where z = -(650 + 400 sin20) / (1 + cos20).
    const s20 = Math.sin((20 * Math.PI) / 180);
    const c20 = Math.cos((20 * Math.PI) / 180);
    const z = -(650 + 400 * s20) / (1 + c20);
    const gap = z + 650 - 30;
    expect(z).toBeCloseTo(-405.63, 1);
    const run = optimizeSync(model);
    expect(run.best.feasible).toBe(true);
    expect(run.best.x[0]).toBeCloseTo(z, 1);
    expect(run.best.objective).toBeCloseTo(gap, 1);
    // the drawn design is worse, and both neighbours of the answer are no better
    expect(run.initial.objective).toBeLessThan(run.best.objective);
    const at = (zz: number) => {
      const m: Model = { ...model, points: model.points.map((p) => (p.id === 'Q' ? { ...p, pos: [400, 0, zz] as Vec3 } : p)) };
      return aggregate(runSweep(m), CLEARANCE_KEY, 'min');
    };
    expect(at(z)).toBeCloseTo(gap, 6);
    expect(at(z + 2)).toBeLessThan(gap);
    expect(at(z - 2)).toBeLessThan(gap);
  });

  test('as a limit it holds in the result, checked independently, and costs some of the goal', () => {
    const arm = armPreset();
    const model: Model = {
      ...arm,
      bodies: arm.bodies.map((b) => (b.id === 'arm' ? { ...b, radius: 15 } : b)),
      links: arm.links.map((l) => ({ ...l, radius: 12 })),
    };
    const free = optimizeSync(model);
    expect(free.best.feasible).toBe(true);
    const moved = (x: number[]): Model => ({
      ...model,
      points: model.points.map((p) => {
        const pos = [...p.pos] as Vec3;
        model.optimization.variables.forEach((v, i) => { if (v.point === p.id) pos[v.axis] = x[i]; });
        return { ...p, pos };
      }),
    });
    const gapOf = (x: number[]) => aggregate(runSweep(moved(x)), CLEARANCE_KEY, 'min');
    const without = gapOf(free.best.x);
    // ask for 15 mm more than the unlimited optimum leaves
    const limit = Math.ceil(without) + 15;
    const limited: Model = {
      ...model,
      optimization: { ...model.optimization, constraints: [...model.optimization.constraints, { metric: CLEARANCE_KEY, aggregate: 'min', op: '>=', limit }] },
    };
    const run = optimizeSync(limited);
    expect(run.best.feasible).toBe(true);
    expect(gapOf(run.best.x)).toBeGreaterThanOrEqual(limit - 1e-6);
    expect(run.best.constraintValues[run.best.constraintValues.length - 1]).toBeCloseTo(gapOf(run.best.x), 9);
    expect(run.best.objective).toBeGreaterThan(free.best.objective); // the limit is in the way of the goal
    expect(run.best.objective).toBeLessThan(run.initial.objective * 1.5);
  });
});

describe('found by the review of the clearance check', () => {
  test('a default shape that overlaps in every position says so; the part\'s own bars put it right', () => {
    // On the excavator the default spokes to the two cylinder mounts of the stick pass the bucket cylinder's
    // base pin about 16 degrees from that cylinder (two bars on one pin are reported below 19.19 degrees).
    const model = excavatorPreset();
    model.bodies = model.bodies.map((b) => (b.id === GROUND ? b : { ...b, radius: 12 }));
    model.links = model.links.map((l) => ({ ...l, radius: 8 }));
    const guess = runSweep(model);
    const hit = guess.issues.filter((i) => i.message.includes('run into each other'));
    expect(hit.length).toBe(1);
    expect(hit[0].message).toContain('"Stick" and "Bucket cylinder"');
    expect(hit[0].message).toContain(`${guess.steps.length} of ${guess.steps.length} positions`);
    expect(hit[0].message).toContain('in every position');
    // At the drawn position, worked out here from scratch: five spokes from the middle of the stick's points,
    // the cylinder from its base to the rocker pin, and of each only what lies outside a ball of 3 x 20 mm
    // around the base pin, the one place the two are joined.
    const pos = new Map(model.points.map((p) => [p.id, p.pos]));
    const outline = ['BS', 'SB', 'SCS', 'KCS', 'RKS'].map((id) => pos.get(id)!);
    const mid = [0, 1, 2].map((a) => outline.reduce((sum, p) => sum + p[a], 0) / outline.length) as Vec3;
    const pin = pos.get('KCS')!;
    const outside = (p: Vec3, q: Vec3): [Vec3, Vec3][] => {
      // |p + t (q - p) - pin| = 60 is a quadratic in t
      const d = [0, 1, 2].map((a) => q[a] - p[a]);
      const f = [0, 1, 2].map((a) => p[a] - pin[a]);
      const A = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
      const B = 2 * (d[0] * f[0] + d[1] * f[1] + d[2] * f[2]);
      const C = f[0] * f[0] + f[1] * f[1] + f[2] * f[2] - 60 * 60;
      const disc = B * B - 4 * A * C;
      if (disc <= 0) return [[p, q]];
      const t1 = (-B - Math.sqrt(disc)) / (2 * A);
      const t2 = (-B + Math.sqrt(disc)) / (2 * A);
      const kept: [Vec3, Vec3][] = [];
      if (t1 > 0) kept.push([p, at(p, q, Math.min(t1, 1))]);
      if (t2 < 1) kept.push([at(p, q, Math.max(t2, 0)), q]);
      return kept;
    };
    const [rod] = outside(pin, pos.get('RKP')!);
    let byHand = Infinity;
    for (const end of outline) for (const [p, q] of outside(mid, end)) byHand = Math.min(byHand, segmentDistance(p, q, rod[0], rod[1]).d - 20);
    expect(byHand).toBeLessThan(0);
    const drawn = guess.steps.findIndex((st) => st.s === 0);
    const pair = clearanceSetup(model);
    const out = new Float64Array(pair.pairs.length);
    clearanceAt(pair, guess.bodyIds, guess.origins, guess.steps[drawn].poses, out);
    const k = pair.pairs.findIndex((q) => [pair.items[q.i].name, pair.items[q.j].name].sort().join() === 'Bucket cylinder,Stick');
    expect(out[k]).toBeCloseTo(byHand, 6);

    // the stick as it is built: a beam from pivot to pivot and two lugs for the cylinders
    const built: Model = { ...model, bodies: model.bodies.map((b) => (b.id === 'stick' ? { ...b, bars: [['BS', 'SB'], ['BS', 'SCS'], ['BS', 'KCS']] } : b)) };
    const real = runSweep(built);
    expect(real.issues.filter((i) => i.message.includes('run into each other'))).toEqual([]);
    expect(aggregate(real, CLEARANCE_KEY, 'min')).toBeGreaterThan(10);
    // nothing but the shape changed: the forces are the same
    expect(aggregate(real, 'link:bucketCyl', 'peak')).toBeCloseTo(aggregate(guess, 'link:bucketCyl', 'peak'), 6);
  });

  /** A thin plate on a hinge above a fixed bar. Its outline points can be listed in any order. */
  function plate(shape: string[], height = 30): Model {
    return {
      name: 'plate over bar',
      points: [
        { id: 'A', name: 'A', pos: [0, 0, 0] }, { id: 'B', name: 'B', pos: [300, 0, 0] },
        { id: 'C', name: 'C', pos: [300, 0, height] }, { id: 'D', name: 'D', pos: [0, 0, height] },
        { id: 'O1', name: 'O1', pos: [150, -100, -15] }, { id: 'O2', name: 'O2', pos: [150, 100, -15] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'pl', name: 'Plate', mass: 0, radius: 5, shape },
        { id: 'ob', name: 'Bar', mass: 0, radius: 5, shape: ['O2'] },
      ],
      joints: [
        { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'pl', point: 'A', axis: [0, 1, 0], motor: true },
        { id: 'w', name: 'Weld', type: 'fixed', bodyA: GROUND, bodyB: 'ob', point: 'O1', axis: [0, 0, 1] },
      ],
      links: [],
      loads: [{ id: 'f', name: 'Load', body: 'pl', point: 'B', force: [0, 0, -1] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'h' }, from: 0, to: 0, steps: 1 },
      optimization: { variables: [], objective: { metric: 'motor:h', aggregate: 'peak', goal: 'min' }, constraints: [] },
    };
  }
  const gapNow = (m: Model) => runSweep(m).steps[0].values[CLEARANCE_KEY];

  test('the order of the outline points and the placement of the model do not change the clearance', () => {
    // spokes from the middle (150, 15) to the corners; the bar passes at (150, -15):
    // its distance to the spoke towards a lower corner is 150 x 30 / sqrt(150^2 + 15^2)
    const expected = (150 * 30) / Math.hypot(150, 15) - 10;
    expect(gapNow(plate(['B', 'C', 'D']))).toBeCloseTo(expected, 9);
    expect(gapNow(plate(['D', 'C', 'B']))).toBeCloseTo(expected, 9);
    expect(gapNow(plate(['C', 'B', 'D']))).toBeCloseTo(expected, 9);
    const rnd = mulberry32(11);
    for (let i = 0; i < 40; i++) {
      const turned = moved(plate(['B', 'C', 'D']), rotation([rnd() - 0.5, rnd() - 0.5, rnd() - 0.5], 6 * rnd()), [100 * rnd(), -50 * rnd(), 30 * rnd()]);
      expect(gapNow(turned)).toBeCloseTo(expected, 7);
    }
    // given its lower edge as its own bar, the plate is that bar alone: the bar 15 mm below it is 15 - 5 - 5 away
    const edged = plate(['B', 'C', 'D']);
    edged.bodies[1] = { ...edged.bodies[1], bars: [['A', 'B']] };
    expect(gapNow(edged)).toBeCloseTo(5, 9);
  });

  test('the clearance does not jump when a point moves a little', () => {
    // triangle A-B-C with a fixed bar 1 mm above the middle of its base; C is moved up step by step
    const at = (h: number): Model => {
      const m = plate(['B', 'C']);
      m.points = [
        { id: 'A', name: 'A', pos: [0, 0, 0] }, { id: 'B', name: 'B', pos: [100, 0, 0] }, { id: 'C', name: 'C', pos: [50, 0, h] },
        { id: 'D', name: 'D', pos: [0, 0, 50] }, { id: 'O1', name: 'O1', pos: [50, -50, 1] }, { id: 'O2', name: 'O2', pos: [50, 50, 1] },
      ];
      m.bodies = m.bodies.map((b) => (b.id === GROUND ? b : { ...b, radius: 1 }));
      return m;
    };
    // spokes from the middle (50, h/3): the nearest are the two to the base corners
    const byHand = (h: number) => (50 * (h / 3 - 1)) / Math.hypot(50, h / 3) - 2;
    const heights = [9, 10, 10.25, 10.5, 12, 20];
    const values = heights.map((h) => gapNow(at(h)));
    values.forEach((v, k) => expect(v).toBeCloseTo(byHand(heights[k]), 9));
    expect(Math.abs(values[3] - values[2])).toBeLessThan(0.1); // a quarter of a millimetre moves it by less than a tenth
  });

  /** An arm with a bracket welded on at W; `extra` hangs something else on W. */
  function bracketed(extra: 'actuator' | 'pendulum'): Model {
    const m: Model = {
      name: 'bracket on arm',
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'W', name: 'W', pos: [300, 0, 0] }, { id: 'T', name: 'T', pos: [600, 0, 0] },
        { id: 'K', name: 'K', pos: [300, 0, 150] }, { id: 'G', name: 'G', pos: [300, 0, -300] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'A', name: 'Arm', mass: 0, radius: 10, shape: ['T'] },
        { id: 'B', name: 'Bracket', mass: 0, radius: 10, shape: ['K'] },
      ],
      joints: [
        { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'A', point: 'O', axis: [0, 1, 0], motor: extra === 'pendulum' },
        { id: 'w', name: 'Weld', type: 'fixed', bodyA: 'A', bodyB: 'B', point: 'W', axis: [0, 0, 1] },
      ],
      links: [],
      loads: [{ id: 'f', name: 'Load', body: 'A', point: 'T', force: [0, 0, -10] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'h' }, from: 0, to: 20, steps: 4 },
      optimization: { variables: [], objective: { metric: 'reaction:h', aggregate: 'peak', goal: 'min' }, constraints: [] },
    };
    if (extra === 'actuator') {
      m.links.push({ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'B', pointB: 'W', radius: 10 });
      m.sweep = { driver: { kind: 'link', id: 'act' }, from: 0, to: 60, steps: 3 };
    } else {
      m.bodies.push({ id: 'C', name: 'Pendulum', mass: 0, radius: 10, shape: ['G'] });
      m.joints.push({ id: 'p', name: 'Pendulum hinge', type: 'revolute', bodyA: 'B', bodyB: 'C', point: 'W', axis: [0, 1, 0], motor: true });
    }
    return m;
  }

  test('an actuator mounted where a bracket is welded on is not in collision with the arm under the bracket', () => {
    const res = runSweep(bracketed('actuator'));
    expect(res.issues.some((i) => i.message.includes('run into each other'))).toBe(false);
    const withArm = res.clearance.find((p) => p.nameA === 'Arm' && p.nameB === 'Actuator')!;
    // 60 mm (3 x 20) from the mount the actuator, square to the arm, is 60 mm from the arm's axis
    expect(withArm.min).toBeGreaterThan(30);
    expect(res.steps[0].values[CLEARANCE_KEY]).toBeCloseTo(60 * Math.SQRT2 - 20, 6); // cut ends of two bars at right angles
  });

  test('a part hinged where another is welded on is not in collision with either', () => {
    const res = runSweep(bracketed('pendulum'));
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.issues.some((i) => i.message.includes('run into each other'))).toBe(false);
    expect(Math.min(...res.clearance.map((p) => p.min))).toBeGreaterThan(30);
  });

  test('a carriage riding along a rail is not a collision anywhere along the rail, but its upright is still checked', () => {
    const model: Model = {
      name: 'rail',
      points: [
        { id: 'R1', name: 'R1', pos: [0, 0, 0] }, { id: 'J', name: 'J', pos: [200, 0, 0] }, { id: 'M', name: 'M', pos: [500, 0, 0] },
        { id: 'R2', name: 'R2', pos: [1000, 0, 0] }, { id: 'S', name: 'S', pos: [200, 0, 100] },
        { id: 'Q1', name: 'Q1', pos: [700, -100, 90] }, { id: 'Q2', name: 'Q2', pos: [700, 100, 90] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'rail', name: 'Rail', mass: 0, radius: 10, shape: ['M', 'R2'] },
        { id: 'car', name: 'Carriage', mass: 0, radius: 10, shape: ['S'] },
      ],
      joints: [
        { id: 'w', name: 'Weld', type: 'fixed', bodyA: GROUND, bodyB: 'rail', point: 'R1', axis: [0, 0, 1] },
        { id: 's', name: 'Slide', type: 'prismatic', bodyA: 'rail', bodyB: 'car', point: 'J', axis: [1, 0, 0], motor: true },
      ],
      links: [],
      loads: [{ id: 'f', name: 'Load', body: 'car', point: 'S', force: [0, 0, -10] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 's' }, from: 0, to: 600, steps: 6 },
      optimization: { variables: [], objective: { metric: 'motor:s', aggregate: 'peak', goal: 'min' }, constraints: [] },
    };
    const alone = runSweep(model);
    expect(alone.issues.some((i) => i.message.includes('run into each other'))).toBe(false);
    expect(alone.issues.some((i) => i.message.includes('Clearance is not checked'))).toBe(true);
    // a cross bar over the rail at x = 700, 90 mm up: the upright (top at 100) runs into it as the carriage passes
    model.bodies.push({ id: 'gate', name: 'Gate', mass: 0, radius: 5, shape: ['Q2'] });
    model.joints.push({ id: 'wg', name: 'Gate weld', type: 'fixed', bodyA: GROUND, bodyB: 'gate', point: 'Q1', axis: [0, 0, 1] });
    const res = runSweep(model);
    const pair = res.clearance.find((p) => p.nameA === 'Carriage' && p.nameB === 'Gate')!;
    expect(res.steps[pair.step].s).toBe(500); // the upright is at x = 700 then
    expect(pair.min).toBeCloseTo(-15, 9); // the axes cross
    res.steps.forEach((step) => {
      const dx = Math.abs(200 + step.s - 700);
      // the gate is 90 mm above the rail all the time (90 - 15); the upright, 100 mm tall, is dx away from it
      expect(step.values[CLEARANCE_KEY]).toBeCloseTo(Math.min(75, dx - 15), 9);
    });
  });

  test('positions with nothing to compare do not turn a reached design into an unreachable one', () => {
    // a short actuator: at its shortest it lies entirely within three combined radii of its mount
    const model: Model = {
      name: 'short actuator',
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'M', name: 'M', pos: [100, 0, 0] },
        { id: 'T', name: 'T', pos: [300, 0, 0] }, { id: 'G', name: 'G', pos: [100, 0, -40] },
      ],
      bodies: [{ id: GROUND, name: 'Ground', mass: 0 }, { id: 'arm', name: 'Arm', mass: 0, radius: 10 }],
      joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0] }],
      links: [{ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'M', radius: 10 }],
      loads: [{ id: 'f', name: 'Load', body: 'arm', point: 'T', force: [0, 0, -10] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'link', id: 'act' }, from: 0, to: 60, steps: 6 },
      optimization: {
        variables: [{ point: 'G', axis: 0, min: 60, max: 140 }],
        objective: { metric: CLEARANCE_KEY, aggregate: 'min', goal: 'max' },
        constraints: [{ metric: CLEARANCE_KEY, aggregate: 'min', op: '>=', limit: 0 }],
      },
    };
    const res = runSweep(model);
    const values = res.steps.map((s) => s.values[CLEARANCE_KEY]);
    expect(res.steps.every((s) => s.ok && s.balanced)).toBe(true);
    expect(values.slice(0, 3)).toEqual([Infinity, Infinity, Infinity]); // up to 60 mm long: nothing beyond the mount
    expect(values.slice(3).every((v) => Number.isFinite(v) && v > 0)).toBe(true);
    expect(res.issues.some((i) => i.message.includes('At 3 of 7 positions nothing of the parts lies outside'))).toBe(true);
    expect(aggregate(res, CLEARANCE_KEY, 'min')).toBeCloseTo(Math.min(...values.slice(3)), 12);
    const run = optimizeSync(model);
    expect(run.initial.reachable).toBe(true);
    expect(run.initial.feasible).toBe(true);
    expect(Number.isFinite(run.initial.objective)).toBe(true);
  });

  test('a clearance goal with no radius anywhere, and a radius on Ground, are explained', () => {
    const arm = armPreset();
    const model: Model = { ...arm, optimization: { ...arm.optimization, constraints: [{ metric: CLEARANCE_KEY, aggregate: 'min', op: '>=', limit: 5 }] } };
    expect(runSweep(model).issues.some((i) => i.message.includes('fewer than two parts have a radius'))).toBe(true);
    const onGround: Model = { ...arm, bodies: arm.bodies.map((b) => (b.id === GROUND ? { ...b, radius: 10 } : b)) };
    expect(validateModel(onGround).some((i) => i.level === 'warning' && i.message.includes('Ground is not checked'))).toBe(true);
  });

  // ---- found by the second review: pins are told apart by what they connect ----

  const blank = { links: [], gravity: [0, 0, 0] as Vec3 };
  const noGoal = (metric: string) => ({ variables: [], objective: { metric, aggregate: 'peak' as const, goal: 'min' as const }, constraints: [] });

  test('a slide whose point is drawn on another part\'s pivot does not hide that part', () => {
    // A is a bar at 45 degrees on a pivot at the origin. B is an upright on a slide along X whose joint
    // point is drawn at the same origin. B's upright (x = s, z from 0 to 100) crosses A's bar at
    // (s, 0, s) until s = 100, so the two axes touch and the parts overlap by both radii.
    const model: Model = {
      name: 'slide through a pivot', ...blank,
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'TA', name: 'TA', pos: [200, 0, 200] }, { id: 'S', name: 'S', pos: [0, 0, 0] },
        { id: 'B0', name: 'B0', pos: [0, 0, 0] }, { id: 'BT', name: 'BT', pos: [0, 0, 100] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'A', name: 'A', mass: 0, radius: 10 },
        { id: 'B', name: 'B', mass: 0, radius: 10, bars: [['B0', 'BT']] },
      ],
      joints: [
        { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'A', point: 'O', axis: [0, 1, 0], motor: true },
        { id: 's', name: 'Slide', type: 'prismatic', bodyA: GROUND, bodyB: 'B', point: 'S', axis: [1, 0, 0], motor: true },
      ],
      loads: [{ id: 'f', name: 'Load', body: 'A', point: 'TA', force: [0, 0, -10] }],
      sweep: { driver: { kind: 'joint', id: 's' }, from: 0, to: 150, steps: 15 },
      optimization: noGoal('motor:s'),
    };
    const expected = (s: number) => Math.max(0, s - 100) / Math.SQRT2 - 20;
    for (const sx of [0, -0.01, -300]) {
      model.points[2].pos = [sx, 0, 0]; // where along its line the slide's point is drawn says nothing
      const res = runSweep(model);
      res.steps.forEach((step) => expect(step.values[CLEARANCE_KEY]).toBeCloseTo(expected(step.s), 8));
    }
  });

  test('two pivots that only lie at one place in the drawn position stay two pivots', () => {
    // A lies along X on a ground pivot at the origin. B hangs on a carrier C that turns about a point
    // 300 mm below; B's pivot on C is drawn at the origin too, and B points away from C's pivot from
    // 300 to 600 mm. Turned by t, B's axis crosses the X axis at x = 300 tan t, on A's bar: -20 throughout.
    const model: Model = {
      name: 'two pivots at one place', ...blank,
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'T', name: 'T', pos: [400, 0, 0] },
        { id: 'H', name: 'H', pos: [0, 0, -300] }, { id: 'BT', name: 'BT', pos: [0, 0, 300] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'A', name: 'A', mass: 0, radius: 10, shape: ['T'] },
        { id: 'C', name: 'C', mass: 0 },
        { id: 'B', name: 'B', mass: 0, radius: 10, shape: ['BT'] },
      ],
      joints: [
        { id: 'hA', name: 'A hinge', type: 'revolute', bodyA: GROUND, bodyB: 'A', point: 'O', axis: [0, 1, 0], motor: true },
        { id: 'hC', name: 'C hinge', type: 'revolute', bodyA: GROUND, bodyB: 'C', point: 'H', axis: [0, 1, 0], motor: true },
        { id: 'hB', name: 'B hinge', type: 'revolute', bodyA: 'C', bodyB: 'B', point: 'O', axis: [0, 1, 0], motor: true },
      ],
      loads: [{ id: 'f', name: 'Load', body: 'A', point: 'T', force: [0, 0, -10] }],
      sweep: { driver: { kind: 'joint', id: 'hC' }, from: 0, to: 50, steps: 10 },
      optimization: noGoal('motor:hC'),
    };
    const res = runSweep(model);
    expect(res.steps.every((s) => s.ok)).toBe(true);
    res.steps.forEach((step) => expect(step.values[CLEARANCE_KEY]).toBeCloseTo(-20, 8));
    // the same pivot, on the other hand: B hinged on ground at the origin like A is on A's pin,
    // and the two bars at right angles are compared from 60 mm out
    model.joints[2] = { ...model.joints[2], bodyA: GROUND };
    model.sweep = { driver: { kind: 'joint', id: 'hB' }, from: 0, to: 0, steps: 1 };
    expect(runSweep(model).steps[0].values[CLEARANCE_KEY]).toBeCloseTo(60 * Math.SQRT2 - 20, 8);
  });

  test('an actuator on a bracket welded to an arm: no jump as its mount moves off the weld point', () => {
    const at = (dz: number): Model => ({
      name: 'bracket', gravity: [0, 0, 0],
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'T', name: 'T', pos: [400, 0, 0] }, { id: 'P', name: 'P', pos: [200, 0, 0] },
        { id: 'M', name: 'M', pos: [200, 0, dz] }, { id: 'K', name: 'K', pos: [200, 0, 80] }, { id: 'G', name: 'G', pos: [100, 0, -250] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'arm', name: 'Arm', mass: 0, radius: 10, shape: ['T'] },
        { id: 'br', name: 'Bracket', mass: 0, radius: 8, bars: [['P', 'K']] },
      ],
      joints: [
        { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0] },
        { id: 'w', name: 'Weld', type: 'fixed', bodyA: 'arm', bodyB: 'br', point: 'P', axis: [0, 0, 1] },
      ],
      links: [{ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'br', pointB: 'M', radius: 10 }],
      loads: [{ id: 'f', name: 'Load', body: 'arm', point: 'T', force: [0, 0, -10] }],
      sweep: { driver: { kind: 'link', id: 'act' }, from: 0, to: 0, steps: 1 },
      optimization: noGoal('link:act'),
    });
    const value = (dz: number) => runSweep(at(dz)).steps[0].values[CLEARANCE_KEY];
    const onWeld = value(0);
    // on the weld point: the actuator, cut 60 mm from its mount, against the arm cut 60 mm either side of it
    const dir: Vec3 = [-100 / Math.hypot(100, 250), 0, -250 / Math.hypot(100, 250)];
    const cutEnd: Vec3 = [200 + 60 * dir[0], 0, 60 * dir[2]];
    expect(onWeld).toBeCloseTo(dist(cutEnd, [140, 0, 0]) - 20, 8);
    // the mount is on the welded assembly wherever it sits on the bracket, so moving it a little changes little
    for (const dz of [1e-5, 1e-4, 1e-3, 0.01, 1, 5]) expect(Math.abs(value(dz) - onWeld)).toBeLessThan(2 * dz + 1e-9);
  });

  test('the order in which joints and rods are listed does not change which parts share a pin', () => {
    const model = excavatorPreset();
    model.bodies = model.bodies.map((b) => (b.id === GROUND ? b : { ...b, radius: 40 }));
    model.links = model.links.map((l) => ({ ...l, radius: 50 }));
    const turned: Model = { ...model, joints: [...model.joints].reverse(), links: [...model.links].reverse(), points: [...model.points].reverse() };
    const a = runSweep(model);
    const b = runSweep(turned);
    a.steps.forEach((step, k) => {
      if (step.ok) expect(b.steps[k].values[CLEARANCE_KEY]).toBeCloseTo(step.values[CLEARANCE_KEY], 8);
    });
    expect(b.clearance.length).toBe(a.clearance.length);
  });

  test('a bar that is not a pair of points is refused, not crashed on', () => {
    const model = armPreset();
    const body = model.bodies.find((b) => b.id !== GROUND)!;
    (body as { bars?: unknown }).bars = [5];
    expect(validateModel(model).some((i) => i.level === 'error' && /bar/i.test(i.message))).toBe(true);
    (body as { bars?: unknown }).bars = 'x';
    expect(validateModel(model).some((i) => i.level === 'error' && /bar/i.test(i.message))).toBe(true);
  });
});
