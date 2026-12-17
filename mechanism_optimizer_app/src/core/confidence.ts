// How far an optimized design can be trusted: whether repeated searches end
// at the same design, which other designs a search can end at, and how much of
// the goal is lost when the points are made within a manufacturing tolerance.

import { mulberry32 } from './math';
import { aggregate, evaluateDesign, limitMet, optimize, sensitivityOf, type Evaluation, type Sensitivity } from './optimize';
import { runSweep } from './solver';
import type { Model } from './types';

/** A design at which local searches ended. */
export interface Optimum {
  design: Evaluation;
  /** Local searches, over all repeats, that closed in on this design. */
  searches: number;
  /** Repeats (seeds) whose final answer is this design. */
  repeats: number;
  /** Goal relative to the best design found: 0 is as good, 0.02 is 2 % worse. */
  behind: number;
}

export interface RepeatReport {
  seeds: number[];
  results: Evaluation[]; // the final design of each repeat, in seed order
  best: Evaluation;
  /** Repeats that ended at the best design (same point coordinates within the match tolerance). */
  sameDesign: number;
  /** Repeats whose goal is within 0.5 % of the best, wherever they ended. */
  sameGoal: number;
  /** Distinct designs that searches closed in on and that meet every limit, best first. */
  optima: Optimum[];
  evaluations: number;
}

export interface RepeatProgress {
  repeat: number; // index of the repeat that is running
  repeats: number;
  evaluations: number;
  budget: number;
  report: RepeatReport | null; // set on the last yield
}

/** Two designs count as the same when every moved coordinate differs by less than 2 % of its range (at least 0.05 mm). */
function sameDesign(model: Model, a: number[], b: number[]): boolean {
  return model.optimization.variables.every((v, i) => Math.abs(a[i] - b[i]) <= Math.max(0.02 * Math.abs(v.max - v.min), 0.05));
}

const GOAL_MATCH = 5e-3;

/**
 * Runs the optimizer once per seed and compares where the searches end. The
 * search is the same each time; only the random starting designs differ. It
 * is a generator so the caller can run it in slices: each yield is one design
 * evaluated, and the last one carries the report.
 */
export function* repeatOptimize(model: Model, seeds: number[] = [1, 2, 3, 4, 5]): Generator<RepeatProgress, RepeatReport> {
  const goal = model.optimization.objective.goal;
  const results: Evaluation[] = [];
  const all: { design: Evaluation; converged: boolean }[] = [];
  let evaluations = 0;
  let budget = 0;
  for (let k = 0; k < seeds.length; k++) {
    const it = optimize(model, seeds[k]);
    let before = 0;
    for (;;) {
      const r = it.next();
      evaluations += r.value.evaluations - before;
      before = r.value.evaluations;
      if (k === 0) budget = r.value.budget * seeds.length;
      if (r.done) {
        results.push(r.value.best);
        all.push(...r.value.ends, { design: r.value.best, converged: true });
        break;
      }
      yield { repeat: k, repeats: seeds.length, evaluations, budget, report: null };
    }
  }
  const order = (a: Evaluation, b: Evaluation) => (a.feasible !== b.feasible ? (a.feasible ? -1 : 1) : a.cost - b.cost);
  const best = [...results].sort(order)[0];
  const behindOf = (e: Evaluation): number => {
    if (!Number.isFinite(e.objective) || !Number.isFinite(best.objective)) return Infinity;
    const scale = Math.max(Math.abs(best.objective), 1e-12);
    return ((goal === 'min' ? e.objective - best.objective : best.objective - e.objective) / scale);
  };
  // Group the ends of all searches into distinct designs, best first.
  const optima: Optimum[] = [];
  for (const end of all.filter((e) => e.converged && e.design.feasible).sort((a, b) => order(a.design, b.design))) {
    const home = optima.find((o) => sameDesign(model, o.design.x, end.design.x));
    if (home) home.searches++;
    else optima.push({ design: end.design, searches: 1, repeats: 0, behind: Math.max(0, behindOf(end.design)) });
  }
  for (const r of results) {
    const home = optima.find((o) => sameDesign(model, o.design.x, r.x));
    if (home) home.repeats++;
  }
  for (const o of optima) o.searches -= o.repeats; // each repeat's final answer was added as one more end above
  const report: RepeatReport = {
    seeds,
    results,
    best,
    sameDesign: results.filter((r) => r.feasible === best.feasible && sameDesign(model, r.x, best.x)).length,
    sameGoal: results.filter((r) => r.feasible === best.feasible && Math.abs(behindOf(r)) <= GOAL_MATCH).length,
    optima,
    evaluations,
  };
  yield { repeat: seeds.length - 1, repeats: seeds.length, evaluations, budget: evaluations, report };
  return report;
}

export function repeatOptimizeSync(model: Model, seeds?: number[]): RepeatReport {
  const it = repeatOptimize(model, seeds);
  for (;;) {
    const r = it.next();
    if (r.done) return r.value;
  }
}

export interface ToleranceReport {
  tolerance: number; // every point coordinate may be off by up to this much, mm
  samples: number;
  nominal: number; // goal of the design as drawn
  /** Goal over the sampled builds, on the side that is worse for the goal. */
  worst: number;
  /** 95 % of the sampled builds are no worse than this. */
  p95: number;
  mean: number;
  /** Builds that still move through the whole range, meet every limit and respect every travel stop. */
  ok: number;
  /** Builds that cannot move through the whole range or do not hold the loads. */
  stuck: number;
  /** Per limit, the builds that break it. */
  limitBroken: number[];
  pastStops: number;
  /** First-order estimates from the sensitivities: every coordinate off the worst way, and the root sum of squares. */
  linearWorst: number;
  linearRss: number;
  /** The coordinates the goal depends on most, largest first. */
  drivers: Sensitivity[];
}

export interface ToleranceProgress {
  done: number;
  total: number;
  report: ToleranceReport | null;
}

/**
 * What the goal becomes when every point coordinate is off by up to
 * `tolerance` mm. Half of the sampled builds have every coordinate at one end
 * of its tolerance (these find the worst cases), the other half are spread
 * evenly inside it. The same seed gives the same builds.
 */
export function* toleranceStudy(model: Model, tolerance: number, samples = 200, seed = 7): Generator<ToleranceProgress, ToleranceReport> {
  const opt = model.optimization;
  const { metric, aggregate: agg, goal } = opt.objective;
  const tol = Math.abs(tolerance);
  const count = Math.max(2, Math.round(samples));
  const total = count + 3 * model.points.length;
  let done = 0;

  const nominalRun = runSweep(model);
  const nominal = nominalRun.steps.every((s) => s.ok && s.balanced) ? aggregate(nominalRun, metric, agg) : NaN;

  // First-order picture: change of the goal per mm of every coordinate.
  const sens: Sensitivity[] = [];
  for (const p of model.points) {
    for (const axis of [0, 1, 2] as const) {
      sens.push(sensitivityOf(model, p.id, axis));
      done++;
      yield { done, total, report: null };
    }
  }
  const known = sens.filter((s) => Number.isFinite(s.perMm));
  const linearWorst = known.reduce((sum, s) => sum + Math.abs(s.perMm), 0) * tol;
  const linearRss = Math.sqrt(known.reduce((sum, s) => sum + s.perMm * s.perMm, 0)) * tol;
  const drivers = [...known].sort((a, b) => Math.abs(b.perMm) - Math.abs(a.perMm)).filter((s) => Math.abs(s.perMm) > 0).slice(0, 6);

  const rand = mulberry32(seed);
  const goals: number[] = [];
  let ok = 0;
  let stuck = 0;
  let pastStops = 0;
  const limitBroken = opt.constraints.map(() => 0);
  for (let k = 0; k < count; k++) {
    const corner = k % 2 === 0;
    const built: Model = {
      ...model,
      points: model.points.map((p) => ({
        ...p,
        pos: p.pos.map((v) => v + (corner ? (rand() < 0.5 ? -tol : tol) : (2 * rand() - 1) * tol)) as typeof p.pos,
      })),
    };
    const res = runSweep(built);
    done++;
    if (!res.steps.every((s) => s.ok && s.balanced)) {
      stuck++;
      yield { done, total, report: null };
      continue;
    }
    const value = aggregate(res, metric, agg);
    if (!Number.isFinite(value)) {
      stuck++;
      yield { done, total, report: null };
      continue;
    }
    goals.push(value);
    let fine = true;
    opt.constraints.forEach((con, i) => {
      if (!limitMet(aggregate(res, con.metric, con.aggregate), con.op, con.limit)) {
        limitBroken[i]++;
        fine = false;
      }
    });
    if (res.travel.some((t) => t.count > 0)) {
      pastStops++;
      fine = false;
    }
    if (fine) ok++;
    yield { done, total, report: null };
  }
  // "Worse" is larger for a goal that is minimised and smaller for one that is maximised.
  const sorted = [...goals].sort((a, b) => (goal === 'min' ? a - b : b - a));
  const report: ToleranceReport = {
    tolerance: tol,
    samples: count,
    nominal,
    worst: sorted.length ? sorted[sorted.length - 1] : NaN,
    p95: sorted.length ? sorted[Math.min(sorted.length - 1, Math.ceil(0.95 * sorted.length) - 1)] : NaN,
    mean: sorted.length ? sorted.reduce((s, v) => s + v, 0) / sorted.length : NaN,
    ok,
    stuck,
    limitBroken,
    pastStops,
    linearWorst,
    linearRss,
    drivers,
  };
  yield { done: total, total, report };
  return report;
}

export function toleranceStudySync(model: Model, tolerance: number, samples?: number, seed?: number): ToleranceReport {
  const it = toleranceStudy(model, tolerance, samples, seed);
  for (;;) {
    const r = it.next();
    if (r.done) return r.value;
  }
}

/** Whether a design as drawn meets its limits and stops (for showing next to a tolerance report). */
export function designIsAllowed(model: Model): boolean {
  const x = model.optimization.variables.map((v) => model.points.find((p) => p.id === v.point)?.pos[v.axis] ?? 0);
  return evaluateDesign(model, x, 1).feasible;
}
