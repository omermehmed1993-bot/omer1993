// Moves chosen hardpoint coordinates inside their bounds to improve one
// measured quantity over the range of motion, subject to limits on others.

import { mulberry32 } from './math';
import { runSweep } from './solver';
import type { Aggregate, Model, SweepResult } from './types';

/** One number summarising a series over the positions that were reached. */
export function aggregate(res: SweepResult, key: string, agg: Aggregate): number {
  // +Infinity marks a position where the quantity sets no limit (a clearance with nothing to compare).
  const v = res.steps.filter((s) => s.ok && s.values[key] !== Infinity).map((s) => s.values[key]);
  if (v.length === 0 || v.some((x) => !Number.isFinite(x))) return NaN;
  const max = Math.max(...v);
  const min = Math.min(...v);
  switch (agg) {
    case 'peak':
      return Math.max(Math.abs(max), Math.abs(min));
    case 'max':
      return max;
    case 'min':
      return min;
    case 'mean':
      return v.reduce((s, x) => s + Math.abs(x), 0) / v.length;
    case 'range':
      return max - min;
    case 'ratio':
      return min !== 0 ? max / min : NaN;
    case 'start':
      return v[0];
    case 'end':
      return v[v.length - 1];
  }
}

export const AGGREGATE_LABEL: Record<Aggregate, string> = {
  peak: 'largest magnitude',
  max: 'highest value',
  min: 'lowest value',
  mean: 'average magnitude',
  range: 'range (highest − lowest)',
  ratio: 'ratio (highest ÷ lowest)',
  start: 'value at the start',
  end: 'value at the end',
};

/** The model with the design variables set to x. */
export function applyDesign(model: Model, x: number[]): Model {
  const points = model.points.map((p) => ({ ...p, pos: [...p.pos] as typeof p.pos }));
  model.optimization.variables.forEach((v, i) => {
    const p = points.find((q) => q.id === v.point);
    if (p) p.pos[v.axis] = x[i];
  });
  return { ...model, points };
}

export function currentDesign(model: Model): number[] {
  return model.optimization.variables.map((v) => model.points.find((p) => p.id === v.point)?.pos[v.axis] ?? 0);
}

export interface Evaluation {
  x: number[];
  cost: number; // lower is better; includes penalties
  objective: number; // the objective in its own units (NaN if it could not be evaluated)
  constraintValues: number[];
  reachable: boolean; // every position reached and balanced
  feasible: boolean; // reachable, every limit met and every travel stop respected
  pastStops: number; // positions at which a joint or actuator is beyond a travel stop
}

/** Whether a value meets a limit, with one part in a million of slack for rounding. Shared with the interface. */
export function limitMet(value: number, op: '<=' | '>=', limit: number): boolean {
  if (!Number.isFinite(value)) return false;
  const slack = 1e-6 * Math.abs(limit) + 1e-12;
  return op === '<=' ? value <= limit + slack : value >= limit - slack;
}

/**
 * Goals and limits that cannot be used because their quantity is one of
 * several possible answers in this model (see Analysis.notUnique). Returns the
 * series keys concerned; empty when the optimization is well posed.
 */
export function ambiguousCriteria(model: Model): string[] {
  const res = runSweep({ ...model, sweep: { ...model.sweep, from: 0, to: 0, steps: 1 } });
  const loose = new Set(res.analysis?.notUnique ?? []);
  const opt = model.optimization;
  return [...new Set([opt.objective.metric, ...opt.constraints.map((c) => c.metric)])].filter((key) => loose.has(key));
}

/** Costs are ordered in tiers: a design that meets every limit, one that breaks a limit, one that cannot move through the range. */
const UNREACHABLE = 1e6;
const WORST_REACHABLE = 0.9 * UNREACHABLE;
const WORST_PENALTY = 1e4;

/**
 * `limitScales` gives the typical size of each limited quantity, so that a
 * limit of zero is judged against the quantity and not against zero.
 */
export function evaluateDesign(model: Model, x: number[], objScale: number, limitScales?: number[]): Evaluation {
  const opt = model.optimization;
  const res = runSweep(applyDesign(model, x));
  const total = res.steps.length;
  const bad = res.steps.filter((s) => !s.ok || !s.balanced).length;
  const out: Evaluation = {
    x,
    cost: 1e9,
    objective: NaN,
    constraintValues: opt.constraints.map(() => NaN),
    reachable: false,
    feasible: false,
    pastStops: 0,
  };
  if (total === 0) return out;
  if (bad > 0) {
    out.cost = UNREACHABLE * (1 + bad / total);
    return out;
  }
  const obj = aggregate(res, opt.objective.metric, opt.objective.aggregate);
  if (!Number.isFinite(obj)) {
    out.cost = UNREACHABLE;
    return out;
  }
  out.reachable = true;
  out.objective = obj;
  let cost = (opt.objective.goal === 'min' ? obj : -obj) / objScale;
  let feasible = true;
  opt.constraints.forEach((con, i) => {
    const v = aggregate(res, con.metric, con.aggregate);
    out.constraintValues[i] = v;
    const scale = Math.max(Math.abs(con.limit), limitScales?.[i] ?? 0, 1e-9);
    const excess = Number.isFinite(v) ? (con.op === '<=' ? v - con.limit : con.limit - v) / scale : 1;
    if (!limitMet(v, con.op, con.limit)) {
      feasible = false;
      cost += Math.min(100 * Math.max(excess, 0) + 1, WORST_PENALTY);
    }
  });
  // Travel stops of joints and actuators count as limits that are always on.
  for (const t of res.travel) {
    if (t.count === 0) continue;
    feasible = false;
    out.pastStops = Math.max(out.pastStops, t.count);
    const span = t.min !== undefined && t.max !== undefined ? t.max - t.min : 0;
    const scale = Math.max(span, Math.abs(t.min ?? 0), Math.abs(t.max ?? 0), 1);
    cost += Math.min((100 * t.excess) / scale + 1, WORST_PENALTY);
  }
  out.cost = Math.min(cost, WORST_REACHABLE);
  out.feasible = feasible;
  return out;
}

export interface OptProgress {
  evaluations: number;
  budget: number;
  initial: Evaluation;
  best: Evaluation;
  history: number[]; // best objective so far, one entry per improvement step
  /** Where each local search ended, in the order they were run. */
  ends: LocalEnd[];
  done: boolean;
}

export interface LocalEnd {
  design: Evaluation;
  /** The search closed in on this design (false: it ran out of its share of evaluations first). */
  converged: boolean;
}

const better = (a: Evaluation, b: Evaluation): boolean => {
  if (a.feasible !== b.feasible) return a.feasible;
  return a.cost < b.cost;
};

/**
 * Global sampling followed by Nelder-Mead searches from the best starting
 * points. It is a generator so the caller can run it in slices and show
 * progress; each yield is one design evaluated.
 */
export function* optimize(model: Model, seed = 1): Generator<OptProgress, OptProgress> {
  const vars = model.optimization.variables;
  const dim = vars.length;
  const lo = vars.map((v) => Math.min(v.min, v.max));
  const hi = vars.map((v) => Math.max(v.min, v.max));
  const span = hi.map((h, i) => h - lo[i]);
  const clamp = (x: number[]) => x.map((v, i) => Math.min(hi[i], Math.max(lo[i], v)));
  const rand = mulberry32(seed);

  const x0 = clamp(currentDesign(model));
  const first = evaluateDesign(model, currentDesign(model), 1);
  const objScale = Number.isFinite(first.objective) && first.objective !== 0 ? Math.abs(first.objective) : 1;
  // A limited quantity is judged against its own size in the current design.
  const limitScales = first.constraintValues.map((v) => (Number.isFinite(v) ? Math.abs(v) : 0));
  const evaluate = (x: number[]) => evaluateDesign(model, x, objScale, limitScales);
  const initial = evaluate(currentDesign(model));
  // The current design is the starting "best" only if it lies inside the allowed ranges.
  const inside = currentDesign(model).every((v, i) => v >= lo[i] && v <= hi[i]);

  const nSample = dim === 0 ? 0 : Math.min(80 * dim, 480);
  const nLocal = 120 * dim;
  const N_STARTS = 4; // the current design and the best distinct samples
  const N_RESTARTS = 2; // fresh searches around the best design found
  const budget = 1 + nSample + (N_STARTS + N_RESTARTS) * nLocal;
  let evaluations = 1;
  let best = inside ? initial : evaluate(x0);
  const history: number[] = [best.objective];
  const ends: LocalEnd[] = [];
  const progress = (done: boolean): OptProgress => ({ evaluations, budget, initial, best, history, ends, done });

  const run = (x: number[]): Evaluation => {
    const e = evaluate(x);
    evaluations++;
    if (better(e, best)) {
      best = e;
      history.push(e.objective);
    }
    return e;
  };

  if (dim === 0) return progress(true);
  yield progress(false);

  // 1. Spread samples over the whole box (Latin hypercube).
  const samples: Evaluation[] = [inside ? initial : best];
  const perm = vars.map(() => {
    const idx = Array.from({ length: nSample }, (_, k) => k);
    for (let k = nSample - 1; k > 0; k--) {
      const j = Math.floor(rand() * (k + 1));
      [idx[k], idx[j]] = [idx[j], idx[k]];
    }
    return idx;
  });
  for (let k = 0; k < nSample; k++) {
    const x = vars.map((_, i) => lo[i] + ((perm[i][k] + rand()) / nSample) * span[i]);
    samples.push(run(x));
    yield progress(false);
  }
  samples.sort((a, b) => (better(a, b) ? -1 : better(b, a) ? 1 : 0));

  // 2. Local searches: from the current design, from the best sample, then a
  //    restart from the best design found so far.
  const starts: { x: number[]; size: number }[] = [{ x: x0, size: 0.1 }];
  for (const cand of samples) {
    if (starts.length >= N_STARTS) break;
    // Skip samples that sit next to a start already chosen.
    const near = starts.some((st) => st.x.every((v, i) => span[i] === 0 || Math.abs(v - cand.x[i]) < 0.15 * span[i]));
    if (!near) starts.push({ x: cand.x, size: 0.1 });
  }
  const nRuns = starts.length + N_RESTARTS;
  for (let s = 0; s < nRuns; s++) {
    const start = s < starts.length ? starts[s] : { x: best.x.slice(), size: s === nRuns - 1 ? 0.02 : 0.06 };
    // Initial simplex.
    const simplex: Evaluation[] = [];
    const e0 = run(clamp(start.x));
    simplex.push(e0);
    yield progress(false);
    for (let i = 0; i < dim; i++) {
      const x = e0.x.slice();
      const h = start.size * span[i];
      x[i] = x[i] + h <= hi[i] ? x[i] + h : x[i] - h;
      simplex.push(run(clamp(x)));
      yield progress(false);
    }
    let used = dim + 1;
    const spread = () => {
      let size = 0;
      for (let i = 0; i < dim; i++) {
        if (span[i] === 0) continue;
        for (const v of simplex) size = Math.max(size, Math.abs(v.x[i] - simplex[0].x[i]) / span[i]);
      }
      return size;
    };
    while (used < nLocal) {
      simplex.sort((a, b) => a.cost - b.cost);
      // Stop when the simplex has collapsed.
      if (spread() < 1e-5) break;
      const worst = simplex[dim];
      const centroid = vars.map((_, i) => {
        let c = 0;
        for (let k = 0; k < dim; k++) c += simplex[k].x[i];
        return c / dim;
      });
      const along = (t: number) => clamp(centroid.map((c, i) => c + t * (worst.x[i] - c)));
      const reflected = run(along(-1));
      used++;
      yield progress(false);
      if (reflected.cost < simplex[0].cost) {
        const expanded = run(along(-2));
        used++;
        yield progress(false);
        simplex[dim] = expanded.cost < reflected.cost ? expanded : reflected;
      } else if (reflected.cost < simplex[dim - 1].cost) {
        simplex[dim] = reflected;
      } else {
        const contracted = run(along(reflected.cost < worst.cost ? -0.5 : 0.5));
        used++;
        yield progress(false);
        if (contracted.cost < Math.min(worst.cost, reflected.cost)) {
          simplex[dim] = contracted;
        } else {
          for (let k = 1; k <= dim; k++) {
            simplex[k] = run(simplex[k].x.map((v, i) => simplex[0].x[i] + 0.5 * (v - simplex[0].x[i])));
            used++;
            yield progress(false);
          }
        }
      }
    }
    simplex.sort((a, b) => a.cost - b.cost);
    ends.push({ design: simplex[0], converged: spread() < 1e-3 });
  }

  // Prefer round coordinates (0.01 mm, then 0.001 mm) when they are as good.
  for (const grid of [100, 1000]) {
    const rounded = evaluate(clamp(best.x.map((v) => Math.round(v * grid) / grid)));
    evaluations++;
    if (rounded.feasible === best.feasible && rounded.cost <= best.cost + 1e-4 * Math.max(1, Math.abs(best.cost))) {
      best = rounded;
      break;
    }
  }
  return progress(true);
}

/** Runs the optimisation to the end (for tests and scripts). */
export function optimizeSync(model: Model, seed = 1): OptProgress {
  const it = optimize(model, seed);
  for (;;) {
    const r = it.next();
    if (r.done) return r.value;
  }
}

export interface Sensitivity {
  point: string;
  axis: 0 | 1 | 2;
  perMm: number; // change of the objective per mm moved
}

/** How much the objective changes when each hardpoint coordinate moves by 1 mm. */
/** Change of the goal per mm of one point coordinate (central difference). */
export function sensitivityOf(model: Model, pointId: string, axis: 0 | 1 | 2, step = 0.5): Sensitivity {
  const { metric, aggregate: agg } = model.optimization.objective;
  const value = (delta: number): number => {
    const points = model.points.map((p) => {
      if (p.id !== pointId) return p;
      const pos = [...p.pos] as typeof p.pos;
      pos[axis] += delta;
      return { ...p, pos };
    });
    const res = runSweep({ ...model, points });
    return res.steps.every((s) => s.ok && s.balanced) ? aggregate(res, metric, agg) : NaN;
  };
  return { point: pointId, axis, perMm: (value(step) - value(-step)) / (2 * step) };
}

/** The same for every coordinate of every point. Use `sensitivityOf` to spread the work over time. */
export function sensitivities(model: Model, step = 0.5): Sensitivity[] {
  const out: Sensitivity[] = [];
  for (const p of model.points) {
    for (const axis of [0, 1, 2] as const) out.push(sensitivityOf(model, p.id, axis, step));
  }
  return out;
}
