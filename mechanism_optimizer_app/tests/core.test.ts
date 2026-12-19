import { describe, expect, test } from 'vitest';
import {
  GROUND,
  PRESETS,
  aggregate,
  armPreset,
  optimizeSync,
  pointAt,
  runSweep,
  sensitivities,
  spatialPreset,
  type Model,
  type SweepResult,
  type Vec3,
} from '../src/core';
import { debugConstraints } from '../src/core/solver';
import { choleskyFactor, choleskySubst, matrixRank, mulberry32, singularValues } from '../src/core/math';

const DEG = Math.PI / 180;
const pos = (m: Model, id: string): Vec3 => m.points.find((p) => p.id === id)!.pos;

describe('linear algebra', () => {
  test('singular values and rank', () => {
    // diag(3, 2, 0) rotated by a known orthogonal matrix on the left
    const c = Math.cos(0.7);
    const s = Math.sin(0.7);
    const M = [3 * c, -2 * s, 0, 3 * s, 2 * c, 0, 0, 0, 0];
    const sv = singularValues(M, 3, 3);
    expect(sv[0]).toBeCloseTo(3, 10);
    expect(sv[1]).toBeCloseTo(2, 10);
    expect(sv[2]).toBeCloseTo(0, 10);
    expect(matrixRank(M, 3, 3)).toBe(2);
    // wide matrix: two identical rows of four entries
    expect(matrixRank([1, 2, 3, 4, 1, 2, 3, 4], 2, 4)).toBe(1);
  });
  test('Cholesky solve', () => {
    const A = new Float64Array([4, 0, 0, 2, 5, 0, 1, 3, 6]);
    A[1] = 2; A[2] = 1; A[5] = 3;
    const b = new Float64Array([7, 10, 10]); // A * [1, 1, 1]
    expect(choleskyFactor(A, 3)).toBe(true);
    choleskySubst(A, b, 3);
    for (const v of b) expect(v).toBeCloseTo(1, 12);
  });
});

describe('constraint Jacobian', () => {
  test.each(PRESETS.map((p) => [p.id, p.make] as const))('%s matches finite differences', (_id, make) => {
    const dbg = debugConstraints(make());
    const rand = mulberry32(7);
    const x0 = new Float64Array(dbg.n).map(() => (rand() - 0.5) * 40); // a pose away from the design one
    const J = dbg.jacobian(x0);
    const h = 1e-4;
    let worst = 0;
    for (let col = 0; col < dbg.n; col++) {
      const dp = new Float64Array(dbg.n);
      const dm = new Float64Array(dbg.n);
      dp[col] = h;
      dm[col] = -h;
      const fp = dbg.residual(x0, dp);
      const fm = dbg.residual(x0, dm);
      for (let row = 0; row < dbg.m; row++) {
        const numeric = (fp[row] - fm[row]) / (2 * h);
        worst = Math.max(worst, Math.abs(numeric - J[row * dbg.n + col]));
      }
    }
    expect(worst).toBeLessThan(1e-5);
  });
});

describe('statics', () => {
  test('arm: actuator force equals load moment over lever arm', () => {
    const m = armPreset();
    m.sweep = { ...m.sweep, from: 0, to: 10, steps: 1 };
    const r = runSweep(m);
    expect(r.ok).toBe(true);
    const B = pos(m, 'pB');
    const M = pos(m, 'pM');
    const len = Math.hypot(M[0] - B[0], M[2] - B[2]);
    // distance from the pivot (origin) to the actuator line, in the XZ plane
    const leverArm = Math.abs(B[0] * (M[2] - B[2]) - B[2] * (M[0] - B[0])) / len;
    const momentNmm = 100 * 600 + 3 * 9.81 * 300;
    expect(r.steps[0].values['link:act']).toBeCloseTo(momentNmm / leverArm, 6);
    // The pivot carries what the actuator and loads leave over.
    const act = r.steps[0].values['link:act'];
    const dir = [(M[0] - B[0]) / len, (M[2] - B[2]) / len];
    const fx = act * dir[0];
    const fz = act * dir[1] - 100 - 3 * 9.81;
    expect(r.steps[0].values['reaction:jS']).toBeCloseTo(Math.hypot(fx, fz), 6);
    expect(r.analysis).toMatchObject({ dof: 1, dofLocked: 0, redundant: 0, followers: ['act'], free: 0 });
  });

  // Work done by the actuators between two neighbouring positions must equal
  // the work the loads take (principle of virtual work).
  function workImbalance(model: Model, r: SweepResult): number {
    let worst = 0;
    let scale = 0;
    for (let k = 0; k + 1 < r.steps.length; k++) {
      const a = r.steps[k];
      const b = r.steps[k + 1];
      let loadWork = 0;
      for (const l of model.loads) {
        const p0 = pointAt(r, k, l.body, pos(model, l.point));
        const p1 = pointAt(r, k + 1, l.body, pos(model, l.point));
        loadWork += l.force[0] * (p1[0] - p0[0]) + l.force[1] * (p1[1] - p0[1]) + l.force[2] * (p1[2] - p0[2]);
      }
      for (const body of model.bodies) {
        if (body.id === GROUND || !(body.mass > 0) || !body.com) continue;
        const p0 = pointAt(r, k, body.id, pos(model, body.com));
        const p1 = pointAt(r, k + 1, body.id, pos(model, body.com));
        for (let i = 0; i < 3; i++) loadWork += body.mass * model.gravity[i] * (p1[i] - p0[i]);
      }
      let actuatorWork = 0;
      for (const l of model.links) {
        if (l.kind !== 'actuator') continue;
        const f = (a.values[`link:${l.id}`] + b.values[`link:${l.id}`]) / 2;
        actuatorWork += f * (b.values[`length:${l.id}`] - a.values[`length:${l.id}`]);
      }
      for (const j of model.joints) {
        if (!j.motor) continue;
        const f = (a.values[`motor:${j.id}`] + b.values[`motor:${j.id}`]) / 2;
        const d = b.values[`coord:${j.id}`] - a.values[`coord:${j.id}`];
        actuatorWork += j.type === 'revolute' ? f * 1000 * d * DEG : f * d;
      }
      worst = Math.max(worst, Math.abs(loadWork + actuatorWork));
      scale = Math.max(scale, Math.abs(loadWork));
    }
    return worst / scale;
  }

  test.each(PRESETS.map((p) => [p.id, p.make] as const))('%s: actuator work balances load work', (_id, make) => {
    const m = make();
    m.sweep = { ...m.sweep, steps: 400 };
    const r = runSweep(m);
    expect(r.ok).toBe(true);
    expect(workImbalance(m, r)).toBeLessThan(2e-4);
  });

  test('a four-bar built from four hinges is recognised as one freedom with repeated constraints', () => {
    const base = (): Model => ({
      name: 'four-bar',
      points: [
        { id: 'A', name: 'A', pos: [0, 0, 0] },
        { id: 'B', name: 'B', pos: [0, 0, 60] },
        { id: 'C', name: 'C', pos: [150, 0, 100] },
        { id: 'D', name: 'D', pos: [180, 0, 0] },
        { id: 'E', name: 'E', pos: [190, 0, 60] },
      ],
      bodies: [
        { id: GROUND, name: 'Ground', mass: 0 },
        { id: 'crank', name: 'Crank', mass: 0 },
        { id: 'rocker', name: 'Rocker', mass: 0 },
      ],
      joints: [
        { id: 'jA', name: 'jA', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'A', axis: [0, 1, 0], motor: true },
        { id: 'jD', name: 'jD', type: 'revolute', bodyA: GROUND, bodyB: 'rocker', point: 'D', axis: [0, 1, 0] },
      ],
      links: [],
      loads: [{ id: 'f', name: 'f', body: 'rocker', point: 'E', force: [40, 0, 0] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'jA' }, from: -20, to: 20, steps: 20 },
      optimization: { variables: [], objective: { metric: 'motor:jA', aggregate: 'peak', goal: 'min' }, constraints: [] },
    });
    // Coupler as a two-force rod.
    const rodModel = base();
    rodModel.links.push({ id: 'bc', name: 'bc', kind: 'rod', bodyA: 'crank', pointA: 'B', bodyB: 'rocker', pointB: 'C' });
    // Coupler as a rigid body hinged at both ends: over-constrained in 3D.
    const hingeModel = base();
    hingeModel.bodies.push({ id: 'coupler', name: 'Coupler', mass: 0 });
    hingeModel.joints.push(
      { id: 'jB', name: 'jB', type: 'revolute', bodyA: 'crank', bodyB: 'coupler', point: 'B', axis: [0, 1, 0] },
      { id: 'jC', name: 'jC', type: 'revolute', bodyA: 'coupler', bodyB: 'rocker', point: 'C', axis: [0, 1, 0] },
    );
    const a = runSweep(rodModel);
    const b = runSweep(hingeModel);
    expect(a.analysis).toMatchObject({ dof: 1, redundant: 0 });
    expect(b.analysis).toMatchObject({ dof: 1, redundant: 3 });
    expect(a.ok && b.ok).toBe(true);
    for (let k = 0; k < a.steps.length; k++) {
      expect(b.steps[k].values['motor:jA']).toBeCloseTo(a.steps[k].values['motor:jA'], 6);
    }
  });

  test('positions out of reach and unheld loads are reported', () => {
    const far = armPreset();
    far.sweep = { driver: { kind: 'link', id: 'act' }, from: 0, to: 900, steps: 30 };
    const r1 = runSweep(far);
    expect(r1.ok).toBe(false);
    expect(r1.steps[0].ok).toBe(true);
    expect(r1.steps[r1.steps.length - 1].ok).toBe(false);

    const loose = armPreset();
    loose.links = [];
    const r2 = runSweep(loose);
    expect(r2.steps.every((s) => s.ok)).toBe(true);
    expect(r2.steps.some((s) => !s.balanced)).toBe(true);
    expect(r2.ok).toBe(false);
  });

  test('a full crank turn keeps a continuous angle', () => {
    const r = runSweep(spatialPreset());
    expect(r.steps[r.steps.length - 1].values['coord:jO']).toBeCloseTo(360, 6);
    // back where it started
    expect(r.steps[r.steps.length - 1].values['motor:jO']).toBeCloseTo(r.steps[0].values['motor:jO'], 6);
  });
});

describe('optimisation', () => {
  test('arm: finds a lower peak force inside the stroke limit, the same from different starts', () => {
    const m = armPreset();
    const r0 = runSweep(m);
    expect(aggregate(r0, 'length:act', 'ratio')).toBeLessThan(1.8); // the example starts inside its limit
    const a = optimizeSync(m);
    expect(a.best.feasible).toBe(true);
    expect(a.best.objective).toBeLessThan(0.8 * a.initial.objective);
    expect(a.best.constraintValues[0]).toBeLessThanOrEqual(1.8 * (1 + 1e-5));

    const other = armPreset();
    other.points.find((p) => p.id === 'pB')!.pos = [250, 0, -150];
    other.points.find((p) => p.id === 'pM')!.pos = [400, 0, -60];
    const b = optimizeSync(other);
    expect(b.best.objective).toBeCloseTo(a.best.objective, 0);
  }, 60000);

  test.each(PRESETS.map((p) => [p.id, p.make] as const))('%s: example improves and stays within limits', (_id, make) => {
    const res = optimizeSync(make());
    expect(res.initial.feasible).toBe(true);
    expect(res.best.feasible).toBe(true);
    expect(res.best.objective).toBeLessThan(res.initial.objective);
  }, 60000);

  test('sensitivities are finite and largest where expected', () => {
    const m = armPreset();
    const s = sensitivities(m);
    expect(s.every((x) => Number.isFinite(x.perMm))).toBe(true);
    // Everything lies in the XZ plane, so moving any point sideways (Y) changes nothing to first order.
    for (const x of s.filter((v) => v.axis === 1)) expect(Math.abs(x.perMm)).toBeLessThan(1e-3);
    const mount = s.find((x) => x.point === 'pM' && x.axis === 0)!;
    expect(Math.abs(mount.perMm)).toBeGreaterThan(0.1);
  });
});
