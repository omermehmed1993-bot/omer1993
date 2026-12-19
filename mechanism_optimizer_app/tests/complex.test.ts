import { describe, expect, test } from 'vitest';
import { GROUND, PRESETS, armPreset, pointAt, runSweep, spatialPreset, type Model, type Vec3 } from '../src/core';
import { debugRanks } from '../src/core/solver';
import { SCISSOR, excavator, flipped, moved, reordered, rotation, rscr, scaled, scissor, serial6R, sliderCrank, stewart } from './models';
import { cross, dirAt, freeBodyError, geometryError, momentScale, pos, seriesDifference, solveDense, workError } from './invariants';

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const len = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);

const CASES: [string, () => Model][] = [
  ...PRESETS.map((p) => [`example ${p.id}`, p.make] as [string, () => Model]),
  ['serial 6R, joint 2 moving', () => serial6R('j2')],
  ['serial 6R, joint 4 moving', () => serial6R('j4')],
  ['serial 6R, joint 1 moving', () => serial6R('j1')],
  ['excavator, stick hinge moving', () => excavator({ kind: 'joint', id: 'stickPivot' }, -15, 15)],
  ['excavator, boom hinge moving', () => excavator({ kind: 'joint', id: 'boomPivot' }, -20, 20)],
  ['scissor lift, 3 stages', () => scissor(3)],
  ['scissor lift, 6 stages', () => scissor(6)],
  ['spatial RSCR with welded bracket', rscr],
  ['spatial slider-crank, rod', () => sliderCrank(false)],
  ['spatial slider-crank, ball-ended body', () => sliderCrank(true)],
];

describe('every mechanism: joints hold, every part is in balance, work balances', () => {
  test.each(CASES)('%s', (_name, make) => {
    const model = make();
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.steps.every((s) => s.ok)).toBe(true);
    expect(res.steps.every((s) => s.balanced)).toBe(true);
    expect(geometryError(model, res)).toBeLessThan(1e-6);
    expect(freeBodyError(model, res)).toBeLessThan(1e-6);
    // work check needs fine steps
    const fine = { ...model, sweep: { ...model.sweep, steps: 300 } };
    expect(workError(fine, runSweep(fine))).toBeLessThan(5e-4);
  });
});

describe('every mechanism: the answer does not depend on how the model is written down', () => {
  test.each(CASES)('%s', (_name, make) => {
    const model = make();
    const res = runSweep(model);
    const keys = res.series.map((s) => s.key);
    const one = () => 1;
    const floor = momentScale(model);

    // placed elsewhere in space
    const R = rotation([0.3, -0.5, 0.8], 0.9);
    const elsewhere = runSweep(moved(model, R, [150, -420, 90]));
    expect(seriesDifference(res, elsewhere, keys, one, floor)).toBeLessThan(1e-6);

    // lists in another order
    expect(seriesDifference(res, runSweep(reordered(model)), keys, one, floor)).toBeLessThan(1e-6);

    // drawn 2.5 times larger: forces the same, moments and lengths 2.5 times larger
    const big = runSweep(scaled(model, 2.5));
    const unitOf = new Map(res.series.map((s) => [s.key, s.unit]));
    const factor = (key: string) => (unitOf.get(key) === 'N·m' || unitOf.get(key) === 'mm' ? 2.5 : 1);
    expect(seriesDifference(res, big, keys, factor, floor * 2.5)).toBeLessThan(1e-6);

    // Bodies of each undriven, unmotored joint named in the other order, and link ends swapped.
    // A flipped joint's own angle or travel changes sign. The reaction moment of a sliding joint
    // is reported about the second body's point, which is a different point once the bodies are
    // swapped, so it is checked through the free-body balance instead.
    const passive = model.joints.filter((j) => !j.motor && j.id !== model.sweep.driver.id);
    const ids = passive.map((j) => j.id);
    const flippedModel = flipped(model, ids);
    const flip = runSweep(flippedModel);
    const sliding = passive.filter((j) => j.type === 'prismatic' || j.type === 'cylindrical').map((j) => `moment:${j.id}`);
    const same = keys.filter((k) => !ids.some((id) => k === `coord:${id}`) && !sliding.includes(k));
    expect(seriesDifference(res, flip, same, one, floor)).toBeLessThan(1e-6);
    for (const id of ids) {
      if (keys.includes(`coord:${id}`)) expect(seriesDifference(res, flip, [`coord:${id}`], () => -1)).toBeLessThan(1e-6);
    }
    expect(freeBodyError(flippedModel, flip)).toBeLessThan(1e-6);
    expect(geometryError(flippedModel, flip)).toBeLessThan(1e-6);
  });
});

describe('answers known in closed form', () => {
  test.each(['j1', 'j2', 'j4'])('serial 6R: every motor torque equals the moment of the loads beyond it (moving %s)', (driver) => {
    const model = serial6R(driver);
    const res = runSweep(model);
    const order = ['L1', 'L2', 'L3', 'L4', 'L5', 'L6'];
    res.steps.forEach((step, k) => {
      model.joints.forEach((j, i) => {
        const at = pointAt(res, k, j.bodyB, pos(model, j.point));
        const axis = dirAt(res, k, j.bodyA, j.axis);
        let moment: Vec3 = [0, 0, 0];
        for (const id of order.slice(i)) {
          const body = model.bodies.find((b) => b.id === id)!;
          const w: Vec3 = [0, 0, -9.81 * body.mass];
          const m = cross(sub(pointAt(res, k, id, pos(model, body.com!)), at), w);
          moment = [moment[0] + m[0], moment[1] + m[1], moment[2] + m[2]];
        }
        const tip = cross(sub(pointAt(res, k, 'L6', pos(model, 'TIP')), at), model.loads[0].force);
        moment = [moment[0] + tip[0], moment[1] + tip[1], moment[2] + tip[2]];
        expect(step.values[`motor:${j.id}`]).toBeCloseTo(-dot(axis, moment) / 1000, 6);
      });
    });
    expect(res.analysis).toMatchObject({ dof: 6, dofLocked: 0, redundant: 0 });
  });

  test('Stewart platform: leg forces equal the solution of the 6x6 wrench balance', () => {
    const model = stewart();
    const res = runSweep(model);
    expect(res.analysis).toMatchObject({ dof: 6, dofLocked: 0, redundant: 0 });
    res.steps.forEach((step, k) => {
      const rows: number[][] = [[], [], [], [], [], []];
      for (let i = 0; i < 6; i++) {
        const top = pointAt(res, k, 'platform', pos(model, `T${i}`));
        const d = sub(top, pos(model, `B${i}`));
        const u: Vec3 = [d[0] / len(d), d[1] / len(d), d[2] / len(d)];
        const m = cross(top, u);
        for (let r = 0; r < 3; r++) {
          rows[r].push(u[r]);
          rows[r + 3].push(m[r]);
        }
      }
      const weight: Vec3 = [0, 0, -9.81 * 12];
      const com = pointAt(res, k, 'platform', pos(model, 'COM'));
      const q = pointAt(res, k, 'platform', pos(model, 'Q'));
      const f = model.loads[0].force;
      const mw = cross(com, weight);
      const mf = cross(q, f);
      const rhs = [-(weight[0] + f[0]), -(weight[1] + f[1]), -(weight[2] + f[2]), -(mw[0] + mf[0]), -(mw[1] + mf[1]), -(mw[2] + mf[2])];
      const legs = solveDense(rows, rhs);
      for (let i = 0; i < 6; i++) expect(step.values[`link:leg${i}`]).toBeCloseTo(legs[i], 5);
    });
  });

  test('scissor lift: the platform stays level at height n L sin(theta)', () => {
    for (const n of [3, 6]) {
      const model = scissor(n);
      const res = runSweep(model);
      expect(res.analysis).toMatchObject({ dof: 1, dofLocked: 0 });
      expect(res.analysis!.redundant).toBeGreaterThan(0);
      res.steps.forEach((step, k) => {
        const theta = ((SCISSOR.theta0 + step.s) * Math.PI) / 180;
        const top = pointAt(res, k, 'platform', pos(model, `L${n}`));
        expect(top[2]).toBeCloseTo(n * SCISSOR.L * Math.sin(theta), 6);
        expect(dirAt(res, k, 'platform', [1, 0, 0])[2]).toBeCloseTo(0, 9);
      });
      // Ram force from the energy balance: F dL = (weights and cargo) dz
      const fine = runSweep({ ...model, sweep: { ...model.sweep, steps: 400 } });
      for (let k = 1; k + 1 < fine.steps.length; k += 40) {
        const dL = fine.steps[k + 1].values['length:ram'] - fine.steps[k - 1].values['length:ram'];
        let work = 0;
        for (const b of model.bodies) {
          if (b.id === GROUND || !(b.mass > 0) || !b.com) continue;
          work += 9.81 * b.mass * (pointAt(fine, k + 1, b.id, pos(model, b.com))[2] - pointAt(fine, k - 1, b.id, pos(model, b.com))[2]);
        }
        work += 500 * (pointAt(fine, k + 1, 'platform', pos(model, 'PL'))[2] - pointAt(fine, k - 1, 'platform', pos(model, 'PL'))[2]);
        expect(Math.abs(fine.steps[k].values['link:ram'] / (work / dL) - 1)).toBeLessThan(1e-5);
      }
    }
  });

  test('a connecting rod modelled as a ball-ended body gives the same forces as a rod', () => {
    const rod = runSweep(sliderCrank(false));
    const body = runSweep(sliderCrank(true));
    expect(body.analysis!.dof).toBe(rod.analysis!.dof + 1); // the body can spin about its own axis
    expect(seriesDifference(rod, body, ['motor:jO', 'reaction:jO', 'reaction:jG', 'moment:jG', 'coord:jG'])).toBeLessThan(1e-6);
    // the ball joints carry exactly the rod force
    for (let k = 0; k < rod.steps.length; k++) {
      expect(body.steps[k].values['reaction:jA']).toBeCloseTo(Math.abs(rod.steps[k].values['link:conrod']), 6);
    }
  });

  test('excavator: the stick cylinder is picked to follow the stick hinge, the others hold', () => {
    const res = runSweep(excavator({ kind: 'joint', id: 'stickPivot' }, -15, 15));
    expect(res.analysis).toMatchObject({ dof: 3, dofLocked: 0, redundant: 0 });
    const first = res.steps[0].values;
    const last = res.steps[res.steps.length - 1].values;
    expect(Math.abs(last['length:stickCyl'] - first['length:stickCyl'])).toBeGreaterThan(50);
    expect(last['length:boomCyl']).toBeCloseTo(first['length:boomCyl'], 6);
    expect(last['length:bucketCyl']).toBeCloseTo(first['length:bucketCyl'], 6);
  });
});

describe('cases that used to be mishandled or unchecked', () => {
  test.each(CASES)('%s: fast rank agrees with singular values', (_name, make) => {
    const r = debugRanks(make());
    expect(r.fast).toEqual(r.reference);
  });

  test('two actuators on one hinge: both follow it, and together they carry the load', () => {
    const one = armPreset();
    one.sweep = { ...one.sweep, steps: 10 };
    const two = armPreset();
    two.sweep = one.sweep;
    two.points.push({ id: 'pB2', name: 'Second base mount', pos: [60, 0, -200] }, { id: 'pM2', name: 'Second arm mount', pos: [300, 0, -20] });
    two.links.push({ id: 'act2', name: 'Second actuator', kind: 'actuator', bodyA: GROUND, pointA: 'pB2', bodyB: 'arm', pointB: 'pM2' });
    const r1 = runSweep(one);
    const r2 = runSweep(two);
    expect(r2.analysis).toMatchObject({ dof: 1, dofLocked: 0, free: 0, repeatedActuators: 1 });
    expect([...r2.analysis!.followers].sort()).toEqual(['act', 'act2']);
    expect(r2.ok).toBe(true);
    expect(r2.issues.some((i) => i.message.includes('how the effort is shared'))).toBe(true);
    expect(freeBodyError(two, r2)).toBeLessThan(1e-6);
    // The moment the two actuators give about the shoulder equals what the single one gave.
    r2.steps.forEach((step, k) => {
      const moment = (res: typeof r2, model: Model, id: string, base: string, mount: string) => {
        const b = pos(model, base);
        const m = pointAt(res, k, 'arm', pos(model, mount));
        const d = sub(m, b);
        return (res.steps[k].values[`link:${id}`] * cross(m, d)[1]) / len(d);
      };
      const single = moment(r1, one, 'act', 'pB', 'pM');
      const both = moment(r2, two, 'act', 'pB', 'pM') + moment(r2, two, 'act2', 'pB2', 'pM2');
      expect(both).toBeCloseTo(single, 4);
      expect(step.values['reaction:jS']).toBeGreaterThan(0);
    });
  });

  test('a full turn in one or two steps still follows the motion', () => {
    const fine = runSweep(spatialPreset());
    for (const steps of [1, 2, 3]) {
      const coarse = runSweep({ ...spatialPreset(), sweep: { ...spatialPreset().sweep, steps } });
      expect(coarse.ok).toBe(true);
      coarse.steps.forEach((step, k) => {
        const match = fine.steps[(k * 72) / steps];
        expect(step.values['coord:jO']).toBeCloseTo(match.values['coord:jO'], 6);
        expect(step.values['coord:jQ']).toBeCloseTo(match.values['coord:jQ'], 6);
        expect(step.values['motor:jO']).toBeCloseTo(match.values['motor:jO'], 6);
      });
    }
  });

  test('a range that starts far from the drawn pose is reached in small moves', () => {
    const a = runSweep({ ...spatialPreset(), sweep: { driver: { kind: 'joint', id: 'jO' }, from: 300, to: 330, steps: 3 } });
    const b = runSweep(spatialPreset());
    expect(a.ok).toBe(true);
    expect(a.steps[0].values['motor:jO']).toBeCloseTo(b.steps[60].values['motor:jO'], 6); // 300 deg
    expect(a.steps[3].values['coord:jQ']).toBeCloseTo(b.steps[66].values['coord:jQ'], 6); // 330 deg
  });

  test('an uncontrolled but unloaded freedom is reported, and does not spoil the forces', () => {
    const res = runSweep(sliderCrank(true));
    expect(res.analysis).toMatchObject({ dof: 2, free: 1 });
    expect(res.ok).toBe(true);
    expect(res.issues.some((i) => i.message.includes('not controlled'))).toBe(true);
  });

  test('past the last reachable position every later position is reported unreachable', () => {
    const m = armPreset();
    m.sweep = { driver: { kind: 'link', id: 'act' }, from: 0, to: 900, steps: 30 };
    const res = runSweep(m);
    const firstBad = res.steps.findIndex((s) => !s.ok);
    expect(firstBad).toBeGreaterThan(0);
    expect(res.steps.slice(firstBad).every((s) => !s.ok)).toBe(true);
    expect(res.steps.slice(0, firstBad).every((s) => s.ok && s.balanced)).toBe(true);
    // the reachable part still satisfies the checks
    expect(geometryError(m, res)).toBeLessThan(1e-6);
    expect(freeBodyError(m, res)).toBeLessThan(1e-6);
  });

  test('an actuator that the joints already hold rigid cannot be the driver', () => {
    const m = armPreset();
    m.points.push({ id: 'pX', name: 'Second arm point', pos: [400, 0, -40] });
    m.links.push({ id: 'stuck', name: 'Stuck actuator', kind: 'actuator', bodyA: 'arm', pointA: 'pM', bodyB: 'arm', pointB: 'pX' });
    const bad = runSweep(m);
    expect(bad.issues.some((i) => i.level === 'error')).toBe(true); // both ends on one body
  });
});

describe('size', () => {
  test('a 10-stage scissor lift (23 moving bodies) solves, and how long it takes', () => {
    const model = scissor(10, 40);
    const t0 = performance.now();
    const res = runSweep(model);
    const ms = performance.now() - t0;
    console.log(`scissor 10: ${res.bodyIds.length} bodies, ${model.joints.length} joints, ${res.steps.length} steps in ${ms.toFixed(0)} ms`);
    expect(res.steps.every((s) => s.ok && s.balanced)).toBe(true);
    expect(geometryError(model, res)).toBeLessThan(1e-6);
    expect(freeBodyError(model, res)).toBeLessThan(1e-6);
  });
});
