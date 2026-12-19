// Checks that use only what the solver reports (poses, forces, moments),
// never its internals.
import { GROUND, pointAt, type Model, type SweepResult, type Vec3 } from '../src/core';

const DEG = Math.PI / 180;
const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a: Vec3, k: number): Vec3 => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
const unit = (a: Vec3): Vec3 => mul(a, 1 / len(a));

export const pos = (m: Model, id: string): Vec3 => m.points.find((p) => p.id === id)!.pos;

/** A direction fixed in a body, at a step. */
export function dirAt(res: SweepResult, k: number, bodyId: string, v: Vec3): Vec3 {
  const i = res.bodyIds.indexOf(bodyId);
  if (i < 0) return v;
  const R = res.steps[k].poses[i].R;
  return [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]];
}

/** Largest violation of the joints and rods over the sweep: a length in mm, or a sine for axis alignment. */
export function geometryError(model: Model, res: SweepResult): number {
  let worst = 0;
  res.steps.forEach((step, k) => {
    if (!step.ok) return;
    for (const j of model.joints) {
      const pa = pointAt(res, k, j.bodyA, pos(model, j.point));
      const pb = pointAt(res, k, j.bodyB, pos(model, j.point));
      const d = sub(pb, pa);
      const axisA = dirAt(res, k, j.bodyA, unit(len(j.axis) > 0 ? j.axis : [0, 0, 1]));
      const axisB = dirAt(res, k, j.bodyB, unit(len(j.axis) > 0 ? j.axis : [0, 0, 1]));
      if (j.type === 'revolute' || j.type === 'spherical' || j.type === 'fixed') worst = Math.max(worst, len(d));
      if (j.type === 'prismatic' || j.type === 'cylindrical') worst = Math.max(worst, len(cross(d, axisA))); // off-axis distance
      if (j.type !== 'spherical' && j.type !== 'fixed') worst = Math.max(worst, len(cross(axisA, axisB)));
      if (j.type === 'fixed' || j.type === 'prismatic') {
        // no relative rotation at all: two body-fixed directions stay equal
        for (const v of [[1, 0, 0], [0, 1, 0]] as Vec3[]) {
          worst = Math.max(worst, len(sub(dirAt(res, k, j.bodyA, v), dirAt(res, k, j.bodyB, v))));
        }
      }
    }
    for (const l of model.links) {
      if (l.kind !== 'rod') continue;
      const now = len(sub(pointAt(res, k, l.bodyB, pos(model, l.pointB)), pointAt(res, k, l.bodyA, pos(model, l.pointA))));
      worst = Math.max(worst, Math.abs(now - len(sub(pos(model, l.pointB), pos(model, l.pointA)))));
    }
  });
  return worst;
}

/**
 * Free-body balance of every moving body at every step, built from the
 * reported joint forces and moments, link forces, motor efforts, loads and
 * weights. Returns the largest leftover force and moment, relative to the
 * size of the loads.
 */
export function freeBodyError(model: Model, res: SweepResult): number {
  let size = 0; // typical lever arm
  for (const p of model.points) for (const q of model.points) size = Math.max(size, len(sub(p.pos, q.pos)));
  let worst = 0;
  res.steps.forEach((step, k) => {
    if (!step.ok) return;
    const F = new Map<string, Vec3>();
    const M = new Map<string, Vec3>();
    let scale = 0;
    const push = (body: string, force: Vec3, at: Vec3, moment: Vec3 = [0, 0, 0]) => {
      if (body === GROUND) return;
      F.set(body, add(F.get(body) ?? [0, 0, 0], force));
      M.set(body, add(M.get(body) ?? [0, 0, 0], add(cross(at, force), moment)));
    };
    for (const l of model.loads) {
      const f = l.follow ? dirAt(res, k, l.body, l.force) : l.force;
      push(l.body, f, pointAt(res, k, l.body, pos(model, l.point)));
      scale = Math.max(scale, len(f));
    }
    res.bodyIds.forEach((id, i) => {
      const b = model.bodies.find((x) => x.id === id)!;
      if (!(b.mass > 0)) return;
      const at = b.com ? pointAt(res, k, id, pos(model, b.com)) : step.poses[i].p;
      push(id, mul(model.gravity, b.mass), at);
      scale = Math.max(scale, len(model.gravity) * b.mass);
    });
    for (const j of model.joints) {
      const at = pointAt(res, k, j.bodyB, pos(model, j.point));
      const w = step.wrenches[j.id];
      push(j.bodyB, w.force, at, w.moment);
      push(j.bodyA, mul(w.force, -1), at, mul(w.moment, -1));
      if (j.motor && (j.type === 'revolute' || j.type === 'prismatic')) {
        const axis = dirAt(res, k, j.bodyA, unit(j.axis));
        const effort = step.values[`motor:${j.id}`];
        if (j.type === 'revolute') {
          push(j.bodyB, [0, 0, 0], at, mul(axis, effort * 1000));
          push(j.bodyA, [0, 0, 0], at, mul(axis, -effort * 1000));
        } else {
          push(j.bodyB, mul(axis, effort), at);
          push(j.bodyA, mul(axis, -effort), at);
        }
      }
    }
    for (const l of model.links) {
      const pa = pointAt(res, k, l.bodyA, pos(model, l.pointA));
      const pb = pointAt(res, k, l.bodyB, pos(model, l.pointB));
      const f = mul(unit(sub(pb, pa)), step.values[`link:${l.id}`]); // positive pushes the ends apart
      push(l.bodyB, f, pb);
      push(l.bodyA, mul(f, -1), pa);
    }
    for (const id of res.bodyIds) {
      worst = Math.max(worst, len(F.get(id) ?? [0, 0, 0]) / scale, len(M.get(id) ?? [0, 0, 0]) / (scale * size));
    }
  });
  return worst;
}

/** Actuator work against load work between neighbouring steps, relative to the load work. */
export function workError(model: Model, res: SweepResult): number {
  let worst = 0;
  let scale = 0;
  for (let k = 0; k + 1 < res.steps.length; k++) {
    const a = res.steps[k];
    const b = res.steps[k + 1];
    if (!a.ok || !b.ok) continue;
    let load = 0;
    for (const l of model.loads) {
      const p0 = pointAt(res, k, l.body, pos(model, l.point));
      const p1 = pointAt(res, k + 1, l.body, pos(model, l.point));
      // a force that turns with the body: use its mean direction over the step
      const f = l.follow ? mul(add(dirAt(res, k, l.body, l.force), dirAt(res, k + 1, l.body, l.force)), 0.5) : l.force;
      load += dot(f, sub(p1, p0));
    }
    res.bodyIds.forEach((id, i) => {
      const body = model.bodies.find((x) => x.id === id)!;
      if (!(body.mass > 0)) return;
      const p0 = body.com ? pointAt(res, k, id, pos(model, body.com)) : a.poses[i].p;
      const p1 = body.com ? pointAt(res, k + 1, id, pos(model, body.com)) : b.poses[i].p;
      load += body.mass * dot(model.gravity, sub(p1, p0));
    });
    let act = 0;
    for (const l of model.links) {
      if (l.kind !== 'actuator') continue;
      act += ((a.values[`link:${l.id}`] + b.values[`link:${l.id}`]) / 2) * (b.values[`length:${l.id}`] - a.values[`length:${l.id}`]);
    }
    for (const j of model.joints) {
      if (!j.motor) continue;
      const f = (a.values[`motor:${j.id}`] + b.values[`motor:${j.id}`]) / 2;
      const d = b.values[`coord:${j.id}`] - a.values[`coord:${j.id}`];
      act += j.type === 'revolute' ? f * 1000 * d * DEG : f * d;
    }
    worst = Math.max(worst, Math.abs(load + act));
    scale = Math.max(scale, Math.abs(load), Math.abs(act));
  }
  // A driver that moves nothing loaded does no work at all; the leftover is then rounding noise
  // and is judged against the work the loads would do over a thousandth of the model size.
  const floor = 1e-3 * momentScale(model);
  return worst / Math.max(scale, floor);
}

/**
 * Largest difference between two sweeps over the given series. A difference is
 * judged against the largest value of any series with the same unit, so a
 * quantity that is zero (apart from rounding) is not compared with itself.
 */
export function seriesDifference(
  a: SweepResult,
  b: SweepResult,
  keys: string[],
  factor: (key: string) => number = () => 1,
  momentFloor = 0,
): number {
  const unit = new Map(b.series.map((s) => [s.key, s.unit]));
  const size = new Map<string, number>();
  for (const s of b.series) {
    const big = Math.max(...b.steps.map((x) => Math.abs(x.values[s.key])));
    size.set(s.unit, Math.max(size.get(s.unit) ?? 1e-9, big));
  }
  // moments that are zero by symmetry are judged against force times mechanism size
  size.set('N·m', Math.max(size.get('N·m') ?? 0, momentFloor));
  // angles and travels that stay at zero (a held joint) are judged against one degree or millimetre
  size.set('deg', Math.max(size.get('deg') ?? 0, 1));
  size.set('mm', Math.max(size.get('mm') ?? 0, 1));
  let worst = 0;
  for (const key of keys) {
    const scale = size.get(unit.get(key) ?? '') ?? 1;
    for (let k = 0; k < a.steps.length; k++) {
      worst = Math.max(worst, Math.abs(a.steps[k].values[key] * factor(key) - b.steps[k].values[key]) / scale);
    }
  }
  return worst;
}

/** Solves a small dense system by Gaussian elimination with partial pivoting. */
export function solveDense(A: number[][], b: number[]): number[] {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}

/** A moment (N·m) of the size the loads could produce: total load times the mechanism's extent. */
export function momentScale(model: Model): number {
  let extent = 0;
  for (const p of model.points) for (const q of model.points) extent = Math.max(extent, len(sub(p.pos, q.pos)));
  let force = 0;
  for (const l of model.loads) force += len(l.force);
  for (const b of model.bodies) force += Math.abs(b.mass) * len(model.gravity);
  return (force * extent) / 1000;
}
