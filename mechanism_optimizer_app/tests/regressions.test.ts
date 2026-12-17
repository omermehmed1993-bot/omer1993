import { describe, expect, test } from 'vitest';
import { GROUND, armPreset, evaluateDesign, legPreset, optimizeSync, runSweep, type Model } from '../src/core';

/**
 * Each test here pins down a defect that an independent review or a browser
 * test found, so that it stays fixed.
 */

const DEG = Math.PI / 180;
const noGoal = (metric: string): Model['optimization'] => ({ variables: [], objective: { metric, aggregate: 'peak', goal: 'min' }, constraints: [] });

/** One hinged arm held by an actuator that is `short` degrees away from being fully stretched. */
function nearlyStretched(short = 5): Model {
  return {
    name: 'nearly stretched actuator',
    points: [
      { id: 'O', name: 'Hinge', pos: [0, 0, 0] },
      { id: 'G', name: 'Base', pos: [-100, 0, 0] },
      { id: 'B', name: 'Arm mount', pos: [100 * Math.cos(short * DEG), 0, 100 * Math.sin(short * DEG)] },
      { id: 'T', name: 'Tip', pos: [200, 0, 0] },
    ],
    bodies: [{ id: GROUND, name: 'Ground', mass: 0 }, { id: 'arm', name: 'Arm', mass: 0 }],
    joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0] }],
    links: [{ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'B' }],
    loads: [{ id: 'f', name: 'Tip load', body: 'arm', point: 'T', force: [0, 0, -50] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'link', id: 'act' }, from: -10, to: 10, steps: 20 },
    optimization: noGoal('link:act'),
  };
}

describe('range of motion', () => {
  const model = nearlyStretched();
  const travel = 200 - 200 * Math.cos(2.5 * DEG); // what is left before the actuator is fully stretched

  test('positions on the reachable side are found whichever end the range starts from', () => {
    const forward = runSweep(model);
    const backward = runSweep({ ...model, sweep: { ...model.sweep, from: 10, to: -10 } });
    for (const res of [forward, backward]) {
      for (const step of res.steps) expect(step.ok).toBe(step.s <= travel);
      expect(res.steps.filter((s) => s.ok).length).toBe(11);
    }
    // the same position gives the same force in both
    const at = (res: typeof forward, s: number) => res.steps.find((x) => Math.abs(x.s - s) < 1e-9)!.values['link:act'];
    for (const s of [-10, -5, 0]) expect(at(backward, s)).toBeCloseTo(at(forward, s), 8);
  });

  test('the end of travel is located to a small fraction of a step', () => {
    const fine = runSweep({ ...model, sweep: { ...model.sweep, from: 0, to: 2 * travel, steps: 400 } });
    const last = Math.max(...fine.steps.filter((s) => s.ok).map((s) => s.s));
    expect(last).toBeGreaterThan(travel * 0.99);
    expect(last).toBeLessThanOrEqual(travel + 1e-9);
  });

  test('a range that does not contain the drawn position is walked to and then through', () => {
    const res = runSweep({ ...model, sweep: { ...model.sweep, from: -30, to: -10, steps: 4 } });
    expect(res.steps.every((s) => s.ok && s.balanced)).toBe(true);
    // actuator force against the hinge moment, by hand: F * lever = 50 N * tip arm
    for (const step of res.steps) {
      const L = 200 * Math.cos(2.5 * DEG) + step.s;
      const half = Math.acos(L / 200); // base, hinge and mount form an isosceles triangle with two 100 mm sides
      const lever = 100 * Math.sin(half);
      const armAngle = 2 * half; // mount direction above the +X axis
      const tipArm = 200 * Math.cos(armAngle - 5 * DEG);
      expect(Math.abs(step.values['link:act'])).toBeCloseTo((50 * tipArm) / lever, 6);
    }
  });
});

describe('actuators that cannot each hold a position of their own', () => {
  test('a motor that is moved and an actuator on the same hinge: the motion is found, the split is flagged', () => {
    const leg = legPreset();
    const driver = leg.sweep.driver.id;
    const res = runSweep({ ...leg, joints: leg.joints.map((j) => (j.id === driver ? { ...j, motor: true } : j)) });
    expect(res.steps.every((s) => s.ok && s.balanced)).toBe(true);
    expect(res.analysis!.followers.length).toBe(1);
    expect(res.issues.some((i) => i.message.includes('shared between them'))).toBe(true);
  });

  test('an actuator whose line passes through the hinge it should turn is called out', () => {
    const model = nearlyStretched();
    model.points.push({ id: 'B2', name: 'In line', pos: [150, 0, 0] }, { id: 'G2', name: 'Hinge again', pos: [0, 0, 0] });
    model.links.push({ id: 'dead', name: 'In-line actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G2', bodyB: 'arm', pointB: 'B2' });
    model.sweep = { ...model.sweep, from: -10, to: 0, steps: 5 };
    const res = runSweep(model);
    expect(res.analysis!.idle).toEqual(['dead']);
    expect(res.issues.some((i) => i.message.includes('"In-line actuator" cannot change'))).toBe(true);
    expect(res.steps.every((s) => s.ok)).toBe(true);
  });

  test('when either of two actuators could be let go, the choice is reported', () => {
    // upper arm and forearm, each with an actuator from the ground; the elbow angle is moved
    const model: Model = {
      name: 'two-joint arm',
      points: [
        { id: 'S', name: 'Shoulder', pos: [0, 0, 0] }, { id: 'E', name: 'Elbow', pos: [300, 0, 0] }, { id: 'W', name: 'Wrist', pos: [550, 0, 0] },
        { id: 'G1', name: 'Base 1', pos: [0, 0, -200] }, { id: 'U', name: 'Upper mount', pos: [150, 0, 0] },
        { id: 'G2', name: 'Base 2', pos: [100, 0, -250] }, { id: 'F', name: 'Forearm mount', pos: [400, 0, 0] },
      ],
      bodies: [{ id: GROUND, name: 'Ground', mass: 0 }, { id: 'upper', name: 'Upper arm', mass: 0 }, { id: 'fore', name: 'Forearm', mass: 0 }],
      joints: [
        { id: 'shoulder', name: 'Shoulder', type: 'revolute', bodyA: GROUND, bodyB: 'upper', point: 'S', axis: [0, 1, 0] },
        { id: 'elbow', name: 'Elbow', type: 'revolute', bodyA: 'upper', bodyB: 'fore', point: 'E', axis: [0, 1, 0] },
      ],
      links: [
        { id: 'A1', name: 'Upper actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G1', bodyB: 'upper', pointB: 'U' },
        { id: 'A2', name: 'Forearm actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G2', bodyB: 'fore', pointB: 'F' },
      ],
      loads: [{ id: 'w', name: 'Wrist load', body: 'fore', point: 'W', force: [0, 0, -100] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'elbow' }, from: -10, to: 10, steps: 4 },
      optimization: noGoal('link:A1'),
    };
    const res = runSweep(model);
    expect(res.analysis!.followers).toEqual(['A2']);
    expect(res.analysis!.alternatives).toEqual(['A1']);
    expect(res.issues.some((i) => i.message.includes('"Forearm actuator" is let go') && i.message.includes('"Upper actuator" holds position'))).toBe(true);
    // with the lists the other way round the other one follows, and the message says so
    const other = runSweep({ ...model, links: [...model.links].reverse() });
    expect(other.analysis!.followers).toEqual(['A1']);
    expect(other.issues.some((i) => i.message.includes('"Upper actuator" is let go'))).toBe(true);
  });
});

describe('model checks', () => {
  test('two items with the same id are refused', () => {
    const arm = armPreset();
    const res = runSweep({ ...arm, joints: [...arm.joints, { ...arm.joints[0], name: 'Copy' }] });
    expect(res.issues.some((i) => i.level === 'error' && i.message.includes('same internal id'))).toBe(true);
    expect(res.steps).toEqual([]);
  });

  test('hinge axes that are almost parallel are pointed out', () => {
    const arm = armPreset();
    const extra = { ...arm.joints[0], id: 'tilted', name: 'Tilted', axis: [1e-6, 1, 0] as [number, number, number] };
    const res = runSweep({ ...arm, joints: [...arm.joints, extra] });
    expect(res.issues.some((i) => i.message.includes('almost, but not exactly, parallel'))).toBe(true);
    // identical and clearly different axes are not
    expect(runSweep(arm).issues.some((i) => i.message.includes('almost'))).toBe(false);
  });

  test('a mechanism drawn exactly at dead centre says so', () => {
    const model = nearlyStretched(0); // actuator fully stretched in the drawn position
    const res = runSweep(model);
    expect(res.issues.some((i) => i.level === 'error' && i.message.includes('dead-centre'))).toBe(true);
  });

  test('a stray reference point far away changes nothing', () => {
    const arm = armPreset();
    const far = { ...arm, points: [...arm.points, { id: 'far', name: 'Datum', pos: [20000, 5000, -3000] as [number, number, number] }] };
    const a = runSweep(arm);
    const b = runSweep(far);
    for (const info of a.series) {
      a.steps.forEach((step, k) => expect(b.steps[k].values[info.key]).toBeCloseTo(step.values[info.key], 8));
    }
  });

  test('many bodies without a centre of mass give one warning, not one each', () => {
    const arm = armPreset();
    const bodies = arm.bodies.map((b) => (b.id === GROUND ? b : { ...b, mass: 2, com: undefined }));
    const res = runSweep({ ...arm, bodies });
    expect(res.issues.filter((i) => i.message.includes('centre of mass')).length).toBeLessThanOrEqual(1);
  });
});

describe('optimizer bookkeeping', () => {
  test('a limit of zero is not punished harder than a design that cannot move', () => {
    const arm = armPreset();
    const model: Model = {
      ...arm,
      optimization: { ...arm.optimization, constraints: [{ metric: `coord:${arm.sweep.driver.id}`, aggregate: 'max', op: '<=', limit: 0 }] },
    };
    const here = evaluateDesign(model, model.optimization.variables.map((v) => model.points.find((p) => p.id === v.point)!.pos[v.axis]), 400, [60]);
    expect(here.reachable).toBe(true);
    expect(here.feasible).toBe(false);
    expect(here.cost).toBeLessThan(1e6);
    // and the search still returns a design that moves through the whole range
    const result = optimizeSync(model);
    expect(result.best.reachable).toBe(true);
  });

  test('the result lies inside the allowed ranges even when the current design does not', () => {
    const arm = armPreset();
    const v = arm.optimization.variables[0];
    const now = arm.points.find((p) => p.id === v.point)!.pos[v.axis];
    const model: Model = { ...arm, optimization: { ...arm.optimization, variables: [{ ...v, min: now + 70, max: now + 90 }] } };
    const result = optimizeSync(model);
    expect(result.best.x[0]).toBeGreaterThanOrEqual(now + 70);
    expect(result.best.x[0]).toBeLessThanOrEqual(now + 90);
    expect(result.initial.x[0]).toBe(now);
  });
});
