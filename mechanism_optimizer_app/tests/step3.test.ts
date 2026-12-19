import { describe, expect, test } from 'vitest';
import {
  CLEARANCE_KEY,
  GOAL_MATCH,
  GROUND,
  armPreset,
  optimize,
  optimizeSync,
  repeatOptimize,
  repeatOptimizeSync,
  toleranceStudySync,
  type Model,
} from '../src/core';

const s20 = Math.sin((20 * Math.PI) / 180);

/** One finished search, with everything the optimizer reports at the end. */
function optimizeRun(model: Model, seed: number) {
  const it = optimize(model, seed);
  for (;;) {
    const r = it.next();
    if (r.done) return r.value;
  }
}
const c20 = Math.cos((20 * Math.PI) / 180);

/**
 * A ball that can be moved up and down beside an arm that swings 20 degrees
 * either way, with a fixed bar above and one below. The goal is the largest
 * smallest clearance. Above and below the arm there is one best place each:
 * where the ball is as far from the arm as from the bar on that side.
 */
function ballAndBars(upper: number, lower: number): Model {
  return {
    name: 'ball between bars',
    points: [
      { id: 'O', name: 'Hinge', pos: [0, 0, 0] }, { id: 'T', name: 'Tip', pos: [600, 0, 0] },
      { id: 'Q', name: 'Ball', pos: [400, 0, -300] },
      { id: 'L1', name: 'Lower bar end 1', pos: [400, -100, lower] }, { id: 'L2', name: 'Lower bar end 2', pos: [400, 100, lower] },
      { id: 'U1', name: 'Upper bar end 1', pos: [400, -100, upper] }, { id: 'U2', name: 'Upper bar end 2', pos: [400, 100, upper] },
    ],
    bodies: [
      { id: GROUND, name: 'Ground', mass: 0 },
      { id: 'arm', name: 'Arm', mass: 0, radius: 10 },
      { id: 'ball', name: 'Ball', mass: 0, radius: 20 },
      { id: 'low', name: 'Lower bar', mass: 0, radius: 10, shape: ['L2'] },
      { id: 'up', name: 'Upper bar', mass: 0, radius: 10, shape: ['U2'] },
    ],
    joints: [
      { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, -1, 0], motor: true },
      { id: 'wq', name: 'Ball weld', type: 'fixed', bodyA: GROUND, bodyB: 'ball', point: 'Q', axis: [0, 0, 1] },
      { id: 'wl', name: 'Lower weld', type: 'fixed', bodyA: GROUND, bodyB: 'low', point: 'L1', axis: [0, 0, 1] },
      { id: 'wu', name: 'Upper weld', type: 'fixed', bodyA: GROUND, bodyB: 'up', point: 'U1', axis: [0, 0, 1] },
    ],
    links: [],
    loads: [{ id: 'f', name: 'Tip load', body: 'arm', point: 'T', force: [0, 0, -10] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'h' }, from: -20, to: 20, steps: 20 },
    optimization: {
      variables: [{ point: 'Q', axis: 2, min: -600, max: 600 }],
      objective: { metric: CLEARANCE_KEY, aggregate: 'min', goal: 'max' },
      constraints: [],
    },
  };
}
/** Best height of the ball between the arm at 20 degrees and a bar at distance `bar` from the hinge height, and the gap there. */
const bestBeside = (bar: number) => {
  const z = (bar + 400 * s20) / (1 + c20);
  return { z, gap: bar - z - 30 };
};

describe('repeating the search from other random starts', () => {
  test('the arm example ends at the same design every time', () => {
    const report = repeatOptimizeSync(armPreset(), [1, 2, 3]);
    expect(report.results.length).toBe(3);
    expect(report.sameGoal).toBe(3);
    expect(report.sameDesign).toBe(3);
    expect(report.best.feasible).toBe(true);
    // the best of three is at least as good as any one of them, and they agree to a hundredth of a percent
    const single = optimizeSync(armPreset(), 1).best.objective;
    expect(report.best.objective).toBeLessThanOrEqual(single + 1e-9);
    expect(report.best.objective).toBeGreaterThan(single * (1 - 1e-4));
    for (const r of report.results) expect(Math.abs(r.objective - report.best.objective)).toBeLessThan(1e-4 * report.best.objective);
    expect(report.optima[0].repeats).toBe(3);
    expect(report.optima[0].behind).toBe(0);
    // every other place a search closed in on is listed as worse, never as better
    for (const o of report.optima.slice(1)) expect(o.behind).toBeGreaterThan(0);
  }, 120000);

  test('two places that are equally good are both listed', () => {
    const report = repeatOptimizeSync(ballAndBars(650, -650), [1, 2, 3]);
    const { z, gap } = bestBeside(650);
    expect(z).toBeCloseTo(405.63, 1);
    expect(report.best.objective).toBeCloseTo(gap, 1);
    const places = report.optima.filter((o) => o.behind < 1e-3).map((o) => o.design.x[0]).sort((a, b) => a - b);
    expect(places.length).toBe(2);
    expect(places[0]).toBeCloseTo(-z, 0);
    expect(places[1]).toBeCloseTo(z, 0);
    expect(report.sameGoal).toBe(3);
    expect(report.optima.reduce((n, o) => n + o.repeats, 0)).toBe(3);
  }, 120000);

  test('a place that is only locally best is listed with how far behind it is', () => {
    // lower bar further away: below the arm is better than above it
    const report = repeatOptimizeSync(ballAndBars(650, -700), [1, 2, 3]);
    const low = bestBeside(700);
    const high = bestBeside(650);
    expect(report.best.x[0]).toBeCloseTo(-low.z, 0);
    expect(report.best.objective).toBeCloseTo(low.gap, 1);
    expect(report.optima[0].behind).toBe(0);
    const other = report.optima.find((o) => Math.abs(o.design.x[0] - high.z) < 5)!;
    expect(other).toBeDefined();
    expect(other.design.objective).toBeCloseTo(high.gap, 1);
    expect(other.behind).toBeCloseTo((low.gap - high.gap) / low.gap, 2);
    expect(other.searches).toBeGreaterThan(0);
  }, 120000);
});

describe('a finished search handed to the repeats', () => {
  test('counts as one of them without being run again: the report is the same as running all the seeds', () => {
    const model = ballAndBars(650, -700);
    const first = optimizeRun(model, 1);
    const handed = repeatOptimizeSync(model, [2, 3], first);
    const direct = repeatOptimizeSync(model, [1, 2, 3]);
    expect(handed.results.map((r) => r.x)).toEqual(direct.results.map((r) => r.x));
    expect(handed.best.x).toEqual(direct.best.x);
    expect(handed.sameDesign).toBe(direct.sameDesign);
    expect(handed.sameGoal).toBe(direct.sameGoal);
    expect(handed.optima.map((o) => [o.design.x, o.searches, o.repeats, o.behind])).toEqual(direct.optima.map((o) => [o.design.x, o.searches, o.repeats, o.behind]));
    expect(handed.evaluations).toBe(direct.evaluations);
  }, 120000);

  test('the report never ranks the handed-in result below a worse one', () => {
    // seeds whose own best is behind the finished search must not push it out of first place
    const model = ballAndBars(650, -700);
    const first = optimizeRun(model, 1);
    const report = repeatOptimizeSync(model, [2], first);
    const better = (a: number, b: number) => a >= b - 1e-9; // the goal is maximised
    expect(better(report.best.objective, first.best.objective)).toBe(true);
    expect(report.optima[0].design.objective).toBeCloseTo(report.best.objective, 9);
  }, 120000);
});

/** A level arm on a motor with a weight at the tip, held in one position: torque = force x (tip x - hinge x). */
function lever(limit?: number): Model {
  return {
    name: 'lever',
    points: [{ id: 'O', name: 'Hinge', pos: [0, 0, 0] }, { id: 'T', name: 'Tip', pos: [600, 0, 0] }],
    bodies: [{ id: GROUND, name: 'Ground', mass: 0 }, { id: 'arm', name: 'Arm', mass: 0 }],
    joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0], motor: true }],
    links: [],
    loads: [{ id: 'f', name: 'Weight', body: 'arm', point: 'T', force: [0, 0, -100] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'h' }, from: 0, to: 0, steps: 1 },
    optimization: {
      variables: [],
      objective: { metric: 'motor:h', aggregate: 'peak', goal: 'min' },
      constraints: limit === undefined ? [] : [{ metric: 'motor:h', aggregate: 'peak', op: '<=', limit }],
    },
  };
}

describe('a best goal of nearly nothing', () => {
  /** The lever with the tip free to slide along the arm: the best place is on the hinge, where the torque is zero. */
  function freeTip(): Model {
    const model = lever();
    model.optimization.variables = [{ point: 'T', axis: 0, min: -300, max: 600 }];
    return model;
  }

  test('searches that all end at zero torque are reported as agreeing, not as far apart', () => {
    const report = repeatOptimizeSync(freeTip(), [1, 2, 3]);
    // 100 N at 0 mm: every search gets within rounding of no torque at all
    expect(Math.abs(report.best.objective)).toBeLessThan(0.01);
    for (const r of report.results) expect(Math.abs(r.objective)).toBeLessThan(0.05);
    // measured against the 60 N·m the search started from, not against the tiny best value
    for (const b of report.behind) expect(b).toBeLessThanOrEqual(GOAL_MATCH);
    expect(report.sameGoal).toBe(3);
    for (const o of report.optima) {
      expect(Number.isFinite(o.behind)).toBe(true);
      expect(o.behind).toBeLessThan(1.5);
    }
  }, 120000);

  test('a finished search of another model is refused', () => {
    const first = optimizeRun(freeTip(), 1);
    const other = ballAndBars(650, -700);
    other.optimization.variables.push({ point: 'T', axis: 0, min: 500, max: 700 });
    expect(() => repeatOptimizeSync(other, [2], first)).toThrow(/not a search of this model/);
  }, 120000);

  test('the work still to do never shrinks below the work done', () => {
    const model = freeTip();
    let last = 0;
    let top = 0;
    // with a finished search handed in, as the page does, its size is the yardstick for the others
    const it = repeatOptimize(model, [2, 3], optimizeRun(model, 1));
    for (;;) {
      const r = it.next();
      if (r.done) break;
      expect(r.value.budget).toBeGreaterThanOrEqual(r.value.evaluations);
      expect(r.value.evaluations).toBeGreaterThanOrEqual(last);
      last = r.value.evaluations;
      top = Math.max(top, r.value.budget);
    }
    // the estimate is of the same size as the work it turned out to be, not several times more
    expect(top).toBeLessThan(2.5 * last);
  }, 120000);
});

describe('goal under a manufacturing tolerance', () => {
  test('lever: worst case, spread and the coordinates that matter follow from torque = force x arm', () => {
    const report = toleranceStudySync(lever(), 0.5, 200);
    expect(report.nominal).toBeCloseTo(60, 9);
    // only the two x coordinates matter, 0.1 N·m per mm each
    expect(report.drivers.map((d) => `${d.point}${d.axis}`).sort()).toEqual(['O0', 'T0']);
    for (const d of report.drivers) expect(Math.abs(d.perMm)).toBeCloseTo(0.1, 6);
    expect(report.linearWorst).toBeCloseTo(0.1, 6);
    expect(report.linearRss).toBeCloseTo(0.1 * Math.SQRT1_2, 6);
    // the torque is exactly linear in both, so the worst build sampled is the worst possible
    expect(report.worst).toBeCloseTo(60.1, 6);
    expect(report.p95).toBeLessThanOrEqual(report.worst);
    expect(report.p95).toBeGreaterThan(60.05);
    expect(report.mean).toBeGreaterThan(59.98);
    expect(report.mean).toBeLessThan(60.02);
    expect(report.ok).toBe(200);
    expect(report.stuck).toBe(0);
  });

  test('lever: the share of builds over a limit is what the two error distributions give', () => {
    // Over 60.05 N·m: a quarter of the builds with both errors at an end, an eighth of the evenly spread ones.
    const report = toleranceStudySync(lever(60.05), 0.5, 400);
    expect(report.limitBroken[0]).toBeGreaterThan(400 * 0.1875 - 30);
    expect(report.limitBroken[0]).toBeLessThan(400 * 0.1875 + 30);
    expect(report.ok).toBe(400 - report.limitBroken[0]);
    // the same seed gives the same builds
    expect(toleranceStudySync(lever(60.05), 0.5, 400).limitBroken[0]).toBe(report.limitBroken[0]);
    // no tolerance, no loss
    const exact = toleranceStudySync(lever(60.05), 0, 20);
    expect(exact.worst).toBeCloseTo(60, 9);
    expect(exact.ok).toBe(20);
  });

  test('a design that already breaks its limit as drawn is flagged, and unusual inputs are tamed', () => {
    const broken = toleranceStudySync(lever(59.9), 0.5, 40);
    expect(broken.drawnBreaks).toEqual([true]);
    expect(broken.drawnPastStops).toBe(false);
    const fine = toleranceStudySync(lever(60.05), 0.5, 40);
    expect(fine.drawnBreaks).toEqual([false]);
    // a tolerance that is not a number is no tolerance; a sample count that is not a number is the usual 200
    const odd = toleranceStudySync(lever(), NaN, NaN);
    expect(odd.tolerance).toBe(0);
    expect(odd.samples).toBe(200);
    expect(odd.worst).toBeCloseTo(60, 9);
    expect(toleranceStudySync(lever(), -0.5, 1).samples).toBe(2);
    expect(toleranceStudySync(lever(), -0.5, 1).tolerance).toBe(0.5);
  });

  test('a maximised goal is judged on its low side', () => {
    const model = lever();
    model.optimization.objective.goal = 'max';
    const report = toleranceStudySync(model, 0.5, 200);
    expect(report.worst).toBeCloseTo(59.9, 6);
    expect(report.p95).toBeGreaterThanOrEqual(report.worst);
    expect(report.p95).toBeLessThan(59.95);
  });

  test('arm example: the first-order estimate brackets what the sampled builds show', () => {
    const arm = armPreset();
    const report = toleranceStudySync(arm, 0.2, 200);
    expect(report.nominal).toBeCloseTo(409.1, 0);
    const loss = report.worst - report.nominal;
    expect(loss).toBeGreaterThan(0);
    // corners with every coordinate off the worst way are rare, so the sampled worst stays below the
    // first-order bound, and above the root-sum-square figure divided by two
    expect(loss).toBeLessThan(report.linearWorst * 1.05);
    expect(loss).toBeGreaterThan(report.linearRss * 0.5);
    expect(report.stuck).toBe(0);
  });
});
