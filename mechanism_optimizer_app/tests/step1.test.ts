import { describe, expect, test } from 'vitest';
import {
  GROUND,
  ambiguousCriteria,
  armPreset,
  evaluateDesign,
  optimizeSync,
  runSweep,
  suggestRelaxation,
  type Model,
  type Vec3,
} from '../src/core';
import { freeBodyError, geometryError, momentScale, seriesDifference } from './invariants';
import { moved, reordered, rotation } from './models';

const DEG = Math.PI / 180;
const ground = { id: GROUND, name: 'Ground', mass: 0 };
const noGoal = (metric: string): Model['optimization'] => ({ variables: [], objective: { metric, aggregate: 'peak', goal: 'min' }, constraints: [] });

/** Planar slider-crank drawn with crank and connecting rod in line (top dead centre). */
const R = 60;
const L = 200;
function sliderCrankAtTdc(crankMotor: boolean, fold?: 1 | -1): Model {
  return {
    name: 'slider-crank at top dead centre',
    points: [
      { id: 'O', name: 'Crank pivot', pos: [0, 0, 0] },
      { id: 'A', name: 'Crank pin', pos: [R, 0, 0] },
      { id: 'B', name: 'Slider pin', pos: [R + L, 0, 0] },
    ],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'slider', name: 'Slider', mass: 0 }],
    joints: [
      { id: 'jO', name: 'Crank', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'O', axis: [0, 1, 0], motor: crankMotor },
      { id: 'jS', name: 'Slider', type: 'prismatic', bodyA: GROUND, bodyB: 'slider', point: 'B', axis: [1, 0, 0] },
    ],
    links: [{ id: 'rod', name: 'Connecting rod', kind: 'rod', bodyA: 'crank', pointA: 'A', bodyB: 'slider', pointB: 'B' }],
    loads: [{ id: 'gas', name: 'Gas force', body: 'slider', point: 'B', force: [-500, 0, 0] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'jS' }, from: -40, to: 20, steps: 12, fold },
    optimization: noGoal('motor:jO'),
  };
}
/** Crank angle (rad, positive value) for a slider that has moved by s <= 0 from top dead centre. */
function crankAngle(s: number): number {
  // x = R cos(phi) + sqrt(L^2 - R^2 sin^2(phi)); solved for phi by bisection, x falls as phi grows
  const x = R + L + s;
  let lo = 0;
  let hi = Math.PI;
  for (let i = 0; i < 80; i++) {
    const mid = (lo + hi) / 2;
    if (R * Math.cos(mid) + Math.sqrt(L * L - (R * Math.sin(mid)) ** 2) > x) lo = mid;
    else hi = mid;
  }
  return (lo + hi) / 2;
}

describe('a mechanism drawn at a dead centre', () => {
  test('slider-crank at top dead centre, slider moved: the crank angle follows the formula', () => {
    const model = sliderCrankAtTdc(true);
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.analysis!.deadCentre).toBe('Crank angle increasing');
    expect(res.issues.some((i) => i.message.includes('dead centre of Slider travel') && i.message.includes('can only decrease'))).toBe(true);
    for (const step of res.steps) {
      if (step.s > 1e-9) expect(step.ok).toBe(false); // the slider cannot go beyond top dead centre
      else expect(step.ok).toBe(true);
      if (step.ok) {
        expect(step.values['coord:jO']).toBeCloseTo(crankAngle(step.s) / DEG, 6);
        expect(step.values['coord:jS']).toBeCloseTo(step.s, 8);
      }
    }
    expect(geometryError(model, res)).toBeLessThan(1e-6);
    expect(freeBodyError(model, res)).toBeLessThan(1e-6);
  });

  test('the crank motor torque there equals force times slider speed per crank angle', () => {
    const res = runSweep(sliderCrankAtTdc(true));
    for (const step of res.steps) {
      if (!step.ok || step.s === 0) continue;
      const phi = crankAngle(step.s);
      const dxdphi = -R * Math.sin(phi) - (R * R * Math.sin(phi) * Math.cos(phi)) / Math.sqrt(L * L - (R * Math.sin(phi)) ** 2);
      // virtual work: T dphi + F dx = 0 with F = -500 N along x; mm to m
      const torque = (500 * dxdphi) / 1000;
      expect(Math.abs(step.values['motor:jO'])).toBeCloseTo(Math.abs(torque), 6);
    }
  });

  test('the other way out is the mirror image', () => {
    const one = runSweep(sliderCrankAtTdc(true, 1));
    const other = runSweep(sliderCrankAtTdc(true, -1));
    expect(other.analysis!.deadCentre).toBe('Crank angle decreasing');
    one.steps.forEach((step, k) => {
      expect(other.steps[k].ok).toBe(step.ok);
      if (!step.ok || step.s === 0) return;
      expect(other.steps[k].values['coord:jO']).toBeCloseTo(-step.values['coord:jO'], 6);
      expect(Math.abs(other.steps[k].values['motor:jO'])).toBeCloseTo(Math.abs(step.values['motor:jO']), 6);
      expect(other.steps[k].values['link:rod']).toBeCloseTo(step.values['link:rod'], 6);
    });
  });

  test('it also works when nothing holds the crank, and when placed anywhere in space', () => {
    const model = sliderCrankAtTdc(false);
    const res = runSweep(model);
    expect(res.steps.filter((s) => s.ok).length).toBe(9);
    const turned = runSweep(moved(model, rotation([0.2, 0.7, -0.4], 1.1), [300, -120, 40]));
    turned.steps.forEach((step, k) => {
      expect(step.ok).toBe(res.steps[k].ok);
      if (step.ok) expect(Math.abs(step.values['coord:jO'])).toBeCloseTo(Math.abs(res.steps[k].values['coord:jO']), 6);
    });
  });

  test('an actuator drawn fully stretched can only shorten, and its force is right once it has', () => {
    const model: Model = {
      name: 'stretched actuator',
      points: [
        { id: 'O', name: 'Hinge', pos: [0, 0, 0] },
        { id: 'G', name: 'Base', pos: [-100, 0, 0] },
        { id: 'B', name: 'Arm mount', pos: [100, 0, 0] },
        { id: 'T', name: 'Tip', pos: [200, 0, 0] },
      ],
      bodies: [ground, { id: 'arm', name: 'Arm', mass: 0 }],
      joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0] }],
      links: [{ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'B' }],
      loads: [{ id: 'f', name: 'Tip load', body: 'arm', point: 'T', force: [0, 0, -50] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'link', id: 'act' }, from: -30, to: 10, steps: 8 },
      optimization: noGoal('link:act'),
    };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.analysis!.deadCentre).not.toBeNull();
    for (const step of res.steps) {
      expect(step.ok).toBe(step.s <= 1e-9);
      if (step.s === 0) expect(step.balanced).toBe(false); // in line with the hinge it holds nothing
      if (!step.ok || step.s === 0) continue;
      // base, hinge and mount: isosceles triangle with two 100 mm sides
      const half = Math.acos((200 + step.s) / 200);
      const lever = 100 * Math.sin(half);
      const tipArm = 200 * Math.cos(2 * half);
      expect(Math.abs(step.values['link:act'])).toBeCloseTo((50 * Math.abs(tipArm)) / lever, 5);
      expect(Math.abs(step.values['coord:h'])).toBeCloseTo((2 * half) / DEG, 6);
    }
  });

  test('a mechanism that really is locked is still refused', () => {
    // crank off dead centre, and a strut from the ground to the slider that fixes it
    const off = sliderCrankAtTdc(true);
    off.points = off.points.map((p) => (p.id === 'A' ? { ...p, pos: [R * Math.cos(0.5), 0, R * Math.sin(0.5)] as Vec3 } : p));
    off.points.push({ id: 'X', name: 'Strut end', pos: [R + L - 50, 0, -80] });
    off.links.push({ id: 'strut', name: 'Strut', kind: 'rod', bodyA: GROUND, pointA: 'X', bodyB: 'slider', pointB: 'B' });
    const res = runSweep(off);
    expect(res.issues.some((i) => i.level === 'error' && i.message.includes('cannot change'))).toBe(true);
    expect(res.steps).toEqual([]);
  });

  test('a strut square to the slide locks it too: only the drawn position is reached, and that is said', () => {
    const off = sliderCrankAtTdc(true);
    off.points = off.points.map((p) => (p.id === 'A' ? { ...p, pos: [R * Math.cos(0.5), 0, R * Math.sin(0.5)] as Vec3 } : p));
    off.points.push({ id: 'X', name: 'Strut end', pos: [R + L, 0, -80] });
    off.links.push({ id: 'strut', name: 'Strut', kind: 'rod', bodyA: GROUND, pointA: 'X', bodyB: 'slider', pointB: 'B' });
    const res = runSweep(off);
    expect(res.steps.filter((s) => s.ok).map((s) => s.s)).toEqual([0]);
    expect(res.issues.some((i) => i.message.includes('cannot move away from the drawn position'))).toBe(true);
  });
});

/** Planar four-bar made of four hinges (three constraints too many), driven by a motor, with an outboard arm. */
function hingedFourBar(): Model {
  const y: Vec3 = [0, 1, 0];
  return {
    name: 'four-bar from four hinges',
    points: [
      { id: 'A', name: 'A', pos: [0, 0, 0] }, { id: 'B', name: 'B', pos: [40, 0, 90] }, { id: 'C', name: 'C', pos: [260, 0, 140] },
      { id: 'D', name: 'D', pos: [300, 0, 0] }, { id: 'E', name: 'E', pos: [330, 0, 220] }, { id: 'T', name: 'T', pos: [420, 0, 260] },
    ],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'coupler', name: 'Coupler', mass: 0 }, { id: 'rocker', name: 'Rocker', mass: 0 }, { id: 'tool', name: 'Tool', mass: 0 }],
    joints: [
      { id: 'jA', name: 'Hinge A', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'A', axis: y, motor: true },
      { id: 'jB', name: 'Hinge B', type: 'revolute', bodyA: 'crank', bodyB: 'coupler', point: 'B', axis: y },
      { id: 'jC', name: 'Hinge C', type: 'revolute', bodyA: 'coupler', bodyB: 'rocker', point: 'C', axis: y },
      { id: 'jD', name: 'Hinge D', type: 'revolute', bodyA: GROUND, bodyB: 'rocker', point: 'D', axis: y },
      { id: 'jE', name: 'Tool hinge', type: 'revolute', bodyA: 'rocker', bodyB: 'tool', point: 'E', axis: [1, 0, 0], motor: true },
    ],
    links: [],
    loads: [{ id: 'f', name: 'Tool force', body: 'tool', point: 'T', force: [30, 20, -80] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'jA' }, from: -20, to: 20, steps: 8 },
    optimization: noGoal('motor:jA'),
  };
}

describe('constraints that repeat each other', () => {
  const model = hingedFourBar();
  const res = runSweep(model);

  test('the joints whose reactions are not unique are named, the rest are not', () => {
    expect(res.analysis!.redundant).toBe(3);
    const loose = res.analysis!.notUnique;
    for (const id of ['jA', 'jB', 'jC', 'jD']) expect(loose).toContain(`moment:${id}`);
    // the motors and the outboard tool hinge are outside the loop that is over-constrained
    for (const key of ['motor:jA', 'motor:jE', 'reaction:jE', 'moment:jE', 'coord:jA', 'coord:jD']) expect(loose).not.toContain(key);
    const text = res.issues.map((i) => i.message).join(' ');
    expect(text).toContain('"Hinge A"');
    expect(text).not.toContain('"Tool hinge"');
  });

  test('every value not named is the same wherever the mechanism is placed and however it is listed', () => {
    const keys = res.series.map((s) => s.key).filter((k) => !res.analysis!.notUnique.includes(k));
    expect(keys.length).toBeGreaterThan(6);
    const floor = momentScale(model);
    const elsewhere = runSweep(moved(model, rotation([0.5, -0.3, 0.8], 0.7), [90, 40, -200]));
    expect(seriesDifference(res, elsewhere, keys, () => 1, floor)).toBeLessThan(1e-7);
    expect(seriesDifference(res, runSweep(reordered(model)), keys, () => 1, floor)).toBeLessThan(1e-7);
  });

  test('a goal on such a reaction is reported as unusable', () => {
    const bad = { ...model, optimization: { ...model.optimization, objective: { metric: 'moment:jC', aggregate: 'peak' as const, goal: 'min' as const } } };
    expect(ambiguousCriteria(bad)).toEqual(['moment:jC']);
    expect(ambiguousCriteria(model)).toEqual([]);
  });

  test('the suggested joint changes remove the repeats and leave motion and efforts as they were', () => {
    const fix = suggestRelaxation(model);
    expect(fix.left).toBe(0);
    expect(fix.changes.length).toBeGreaterThan(0);
    for (const ch of fix.changes) expect(['jB', 'jC', 'jD']).toContain(ch.joint); // never a motor or the moved joint
    const relaxed: Model = { ...model, joints: model.joints.map((j) => ({ ...j, type: fix.changes.find((ch) => ch.joint === j.id)?.type ?? j.type })) };
    const after = runSweep(relaxed);
    expect(after.analysis!.redundant).toBe(0);
    expect(after.analysis!.notUnique).toEqual([]);
    expect(after.analysis!.dof).toBe(res.analysis!.dof);
    expect(after.steps.every((s) => s.ok && s.balanced)).toBe(true);
    for (const key of ['motor:jA', 'motor:jE', 'reaction:jE', 'moment:jE', 'coord:jA']) {
      after.steps.forEach((step, k) => expect(step.values[key]).toBeCloseTo(res.steps[k].values[key], 6));
    }
    expect(freeBodyError(relaxed, after)).toBeLessThan(1e-6);
    // nothing to suggest for a mechanism without repeats
    expect(suggestRelaxation(relaxed)).toEqual({ changes: [], left: 0 });
  });

  test('two rods side by side share their load in a way that is not unique, and are named', () => {
    const arm = armPreset();
    const twin: Model = {
      ...arm,
      links: [
        { ...arm.links[0], kind: 'rod' },
        { ...arm.links[0], id: 'rod2', name: 'Second rod', kind: 'rod' },
      ],
      joints: arm.joints.map((j) => ({ ...j, motor: false })),
      sweep: { driver: { kind: 'joint', id: 'jS' }, from: 0, to: 0, steps: 1 },
    };
    // both rods lock the hinge, so the hinge cannot be moved: use an actuator as the moved member instead
    const model2: Model = { ...twin, links: [...twin.links, { ...arm.links[0], id: 'drv', name: 'Driver', kind: 'actuator', pointA: 'pS', pointB: 'pT' }] };
    const r = runSweep({ ...model2, sweep: { ...model2.sweep, driver: { kind: 'link', id: 'drv' } } });
    // locked by the rods: refused, not solved wrongly
    expect(r.issues.some((i) => i.level === 'error')).toBe(true);
  });
});

describe('travel stops', () => {
  test('positions beyond a hinge stop are marked and counted', () => {
    const arm = armPreset(); // shoulder swept from -20 to 60 deg in 40 steps
    const model: Model = { ...arm, joints: arm.joints.map((j) => ({ ...j, limits: { min: -10, max: 30 } })) };
    const res = runSweep(model);
    const check = res.travel.find((t) => t.key === 'coord:jS')!;
    expect(check.low).toBeCloseTo(-20, 9);
    expect(check.high).toBeCloseTo(60, 9);
    expect(check.excess).toBeCloseTo(30, 9);
    const beyond = res.steps.filter((s) => s.s < -10 - 1e-9 || s.s > 30 + 1e-9).length;
    expect(check.count).toBe(beyond);
    for (const step of res.steps) expect(step.past.includes('coord:jS')).toBe(step.s < -10 - 1e-9 || step.s > 30 + 1e-9);
    expect(res.issues.some((i) => i.message.includes('Shoulder angle passes its travel stop') && i.message.includes('up to 60 deg') && i.message.includes('down to -20 deg'))).toBe(true);
    // the motion itself is not cut short
    expect(res.steps.every((s) => s.ok && s.balanced)).toBe(true);
  });

  test('an actuator is checked against its shortest and longest length', () => {
    const arm = armPreset();
    const free = runSweep(arm);
    const lengths = free.steps.map((s) => s.values['length:act']);
    const longest = Math.max(...lengths);
    const shortest = Math.min(...lengths);
    const model: Model = { ...arm, links: arm.links.map((l) => ({ ...l, minLength: shortest - 1, maxLength: longest - 20 })) };
    const res = runSweep(model);
    const check = res.travel.find((t) => t.key === 'length:act')!;
    expect(check.count).toBe(lengths.filter((v) => v > longest - 20 + 1e-9).length);
    expect(check.excess).toBeCloseTo(20, 9);
    expect(runSweep({ ...arm, links: arm.links.map((l) => ({ ...l, minLength: shortest - 1, maxLength: longest + 1 })) }).travel[0].count).toBe(0);
  });

  test('stops that contradict each other or exclude the drawn position are reported', () => {
    const arm = armPreset();
    const crossed = runSweep({ ...arm, joints: arm.joints.map((j) => ({ ...j, limits: { min: 20, max: 10 } })) });
    expect(crossed.issues.some((i) => i.level === 'error' && i.message.includes('lower travel stop is above'))).toBe(true);
    const outside = runSweep({ ...arm, joints: arm.joints.map((j) => ({ ...j, limits: { min: 5, max: 50 } })) });
    expect(outside.issues.some((i) => i.level === 'warning' && i.message.includes('drawn outside its travel stops'))).toBe(true);
    const short = runSweep({ ...arm, links: arm.links.map((l) => ({ ...l, minLength: 5000 })) });
    expect(short.issues.some((i) => i.message.includes('shorter than its shortest length'))).toBe(true);
  });

  test('the optimizer treats stops as limits: a design that passes one is not accepted', () => {
    const arm = armPreset();
    const start = runSweep(arm);
    const longest = Math.max(...start.steps.map((s) => s.values['length:act']));
    const model: Model = { ...arm, links: arm.links.map((l) => ({ ...l, maxLength: longest - 15 })) };
    const here = evaluateDesign(model, model.optimization.variables.map((v) => model.points.find((p) => p.id === v.point)!.pos[v.axis]), 400);
    expect(here.reachable).toBe(true);
    expect(here.feasible).toBe(false);
    expect(here.pastStops).toBeGreaterThan(0);
    expect(here.cost).toBeLessThan(1e6);
    const result = optimizeSync(model);
    expect(result.best.feasible).toBe(true);
    expect(result.best.pastStops).toBe(0);
    // check the claim independently of the optimizer's own bookkeeping
    const points = model.points.map((p) => {
      const pos = [...p.pos] as Vec3;
      model.optimization.variables.forEach((v, i) => { if (v.point === p.id) pos[v.axis] = result.best.x[i]; });
      return { ...p, pos };
    });
    const check = runSweep({ ...model, points });
    expect(Math.max(...check.steps.map((s) => s.values['length:act']))).toBeLessThanOrEqual(longest - 15 + 1e-6);
  });
});

describe('found by the review of this step', () => {
  test('at the dead-centre position itself no forces are given, and parts beyond it are right next to it', () => {
    // stretched actuator on an arm that carries a tool held by its own actuator
    const model: Model = {
      name: 'stretched actuator with tool',
      points: [
        { id: 'O', name: 'Hinge', pos: [0, 0, 0] }, { id: 'G', name: 'Base', pos: [-100, 0, 0] },
        { id: 'B', name: 'Arm mount', pos: [100, 0, 0] }, { id: 'T', name: 'Tool hinge', pos: [200, 0, 0] },
        { id: 'M', name: 'Tool actuator on arm', pos: [150, 0, 30] }, { id: 'N', name: 'Tool actuator on tool', pos: [230, 0, 30] },
        { id: 'X', name: 'Tool tip', pos: [300, 0, 0] },
      ],
      bodies: [ground, { id: 'arm', name: 'Arm', mass: 0 }, { id: 'tool', name: 'Tool', mass: 0 }],
      joints: [
        { id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0] },
        { id: 't', name: 'Tool hinge', type: 'revolute', bodyA: 'arm', bodyB: 'tool', point: 'T', axis: [0, 1, 0] },
      ],
      links: [
        { id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'B' },
        { id: 'act2', name: 'Tool actuator', kind: 'actuator', bodyA: 'arm', pointA: 'M', bodyB: 'tool', pointB: 'N' },
      ],
      loads: [{ id: 'f', name: 'Tip load', body: 'tool', point: 'X', force: [0, 0, -50] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'link', id: 'act' }, from: -30, to: 0, steps: 3 },
      optimization: noGoal('link:act2'),
    };
    const res = runSweep(model);
    const last = res.steps[res.steps.length - 1];
    expect(last.s).toBe(0);
    expect(last.ok).toBe(true);
    expect(last.balanced).toBe(false);
    expect(Number.isNaN(last.values['link:act2'])).toBe(true);
    expect(Number.isNaN(last.values['link:act'])).toBe(true);
    expect(Number.isNaN(last.values['reaction:h'])).toBe(true);
    expect(last.values['length:act']).toBeCloseTo(200, 9); // the position itself is known
    expect(last.values['coord:h']).toBeCloseTo(0, 9);
    expect(res.issues.some((i) => i.message.includes('At the drawn position itself the loads cannot be held'))).toBe(true);
    for (const step of res.steps.slice(0, -1)) {
      // the tool turns with the arm: load arm 100 cos(angle) about the tool hinge, actuator lever 30
      const angle = step.values['coord:h'] * DEG;
      expect(Math.abs(step.values['link:act2'])).toBeCloseTo((50 * 100 * Math.cos(angle)) / 30, 5);
    }
  });

  test('where the loads are not held, no forces are given at all', () => {
    const arm = armPreset();
    const loose: Model = { ...arm, links: [], sweep: { ...arm.sweep, steps: 4 } };
    const res = runSweep(loose);
    for (const step of res.steps) {
      expect(step.ok).toBe(true);
      expect(step.balanced).toBe(false);
      expect(Number.isNaN(step.values['reaction:jS'])).toBe(true);
      expect(Number.isFinite(step.values['coord:jS'])).toBe(true);
    }
  });

  test('rods whose forces are not unique are named along with the joints', () => {
    const model: Model = {
      name: 'slider-crank with twin rods',
      points: [
        { id: 'O', name: 'Crank pivot', pos: [0, 0, 0] }, { id: 'S', name: 'Slider', pos: [240, 0, 0] },
        { id: 'A1', name: 'Pin 1', pos: [40, -20, 40] }, { id: 'B1', name: 'Slider pin 1', pos: [240, -20, 0] },
        { id: 'A2', name: 'Pin 2', pos: [40, 20, 40] }, { id: 'B2', name: 'Slider pin 2', pos: [240, 20, 0] },
        { id: 'C', name: 'Crank centre', pos: [20, 0, 20] },
      ],
      bodies: [ground, { id: 'crank', name: 'Crank', mass: 0.5, com: 'C' }, { id: 'slider', name: 'Slider', mass: 0 }],
      joints: [
        { id: 'jO', name: 'Crank hinge', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'O', axis: [0, 1, 0], motor: true },
        { id: 'jS', name: 'Slide', type: 'prismatic', bodyA: GROUND, bodyB: 'slider', point: 'S', axis: [1, 0, 0] },
      ],
      links: [
        { id: 'r1', name: 'Left rod', kind: 'rod', bodyA: 'crank', pointA: 'A1', bodyB: 'slider', pointB: 'B1' },
        { id: 'r2', name: 'Right rod', kind: 'rod', bodyA: 'crank', pointA: 'A2', bodyB: 'slider', pointB: 'B2' },
      ],
      loads: [{ id: 'f', name: 'Load', body: 'slider', point: 'S', force: [-300, 0, 20] }],
      gravity: [0, 0, -9.81],
      sweep: { driver: { kind: 'joint', id: 'jO' }, from: -30, to: 30, steps: 6 },
      optimization: noGoal('link:r1'),
    };
    const res = runSweep(model);
    expect(res.analysis!.notUnique).toContain('link:r1');
    expect(res.analysis!.notUnique).toContain('link:r2');
    const note = res.issues.find((i) => i.message.includes('one of several possible answers'))!;
    expect(note.message).toContain('"Left rod"');
    expect(note.message).toContain('"Right rod"');
    expect(note.message).toContain('"Crank hinge"');
    expect(ambiguousCriteria(model)).toContain('link:r1');
    // the motor torque is unique and is not named as a force
    expect(res.analysis!.notUnique).not.toContain('motor:jO');
    expect(note.message).not.toContain('motor');
  });

  test('a range on the side a dead centre cannot move to gets one explanation, not two that disagree', () => {
    const model = sliderCrankAtTdc(true);
    const res = runSweep({ ...model, sweep: { ...model.sweep, from: 0, to: 20, steps: 4 } });
    expect(res.steps.map((s) => s.ok)).toEqual([true, false, false, false, false]);
    const text = res.issues.map((i) => i.message).join('\n');
    expect(text).toContain('can only decrease');
    // here the load goes straight through crank and rod into the pivot: held, with no torque
    expect(res.steps[0].balanced).toBe(true);
    expect(res.steps[0].values['motor:jO']).toBeCloseTo(0, 6);
    expect(text).not.toContain('cannot be held');
    expect(text).toContain('lies on the side Slider travel cannot move to');
    expect(text).not.toContain('in either direction');
  });

  test('a dead centre with no hinge or slide to name it by still has two distinct ways out and shows no internal name', () => {
    const make = (fold: 1 | -1): Model => ({
      name: 'folded actuator on a turn-and-slide joint',
      points: [
        { id: 'O', name: 'Pivot', pos: [0, 0, 0] }, { id: 'G', name: 'Base', pos: [50, 0, 0] },
        { id: 'B', name: 'Mount', pos: [100, 0, 0] }, { id: 'T', name: 'Tip', pos: [200, 0, 0] },
        { id: 'S1', name: 'Stay on ground', pos: [0, -100, 0] }, { id: 'S2', name: 'Stay on arm', pos: [0, 50, 0] },
      ],
      bodies: [ground, { id: 'arm', name: 'Arm', mass: 0 }],
      joints: [{ id: 'c', name: 'Pivot', type: 'cylindrical', bodyA: GROUND, bodyB: 'arm', point: 'O', axis: [0, 1, 0] }],
      links: [
        { id: 'ax', name: 'Axial stay', kind: 'rod', bodyA: GROUND, pointA: 'S1', bodyB: 'arm', pointB: 'S2' },
        { id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'arm', pointB: 'B' },
      ],
      loads: [{ id: 'f', name: 'Tip load', body: 'arm', point: 'T', force: [0, 0, -50] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'link', id: 'act' }, from: -10, to: 30, steps: 4, fold },
      optimization: noGoal('link:act'),
    });
    const up = runSweep(make(1));
    const down = runSweep(make(-1));
    expect(up.analysis!.deadCentre).toBe('the first of the two');
    expect(down.analysis!.deadCentre).toBe('the second of the two');
    for (const res of [up, down]) expect(res.issues.map((i) => i.message).join('\n')).not.toContain('length:');
    // base 50, mount 100 from the pivot: actuator length 50 + s gives the arm angle; force from moments about the pivot
    for (const [k, step] of up.steps.entries()) {
      if (step.s <= 0) continue;
      expect(step.ok).toBe(true);
      const len = 50 + step.s;
      const angle = Math.acos((50 * 50 + 100 * 100 - len * len) / (2 * 50 * 100));
      const lever = (50 * 100 * Math.sin(angle)) / len;
      expect(Math.abs(step.values['link:act'])).toBeCloseTo((50 * 200 * Math.cos(angle)) / lever, 4);
      // the other way out is the mirror image: the tip goes the other way and the force changes sign
      expect(down.steps[k].values['link:act']).toBeCloseTo(-step.values['link:act'], 4);
    }
  });

  test('a stop message is given only for a stop that is counted as passed, and never shows two equal numbers', () => {
    const arm = armPreset();
    const withStops = (limits: { min?: number; max?: number }): Model => ({ ...arm, joints: arm.joints.map((j) => ({ ...j, limits })) });
    const a = runSweep(withStops({ min: -19.99999999, max: 30 }));
    const noteA = a.issues.find((i) => i.message.includes('passes its travel stop'))!.message;
    expect(noteA).not.toContain('goes down to');
    expect(noteA).toContain('it goes up to 60 deg and the stop is at 30 deg');
    const b = runSweep(withStops({ max: 59.99999 }));
    const noteB = b.issues.find((i) => i.message.includes('passes its travel stop'))!.message;
    expect(noteB).toContain('it goes up to 60 deg and the stop is at 59.99999 deg');
  });

  test('stops set on a joint that cannot have them are reported as ignored', () => {
    const arm = armPreset();
    const model: Model = { ...arm, joints: arm.joints.map((j) => ({ ...j, type: 'cylindrical' as const, limits: { min: -5, max: 5 } })) };
    const res = runSweep(model);
    expect(res.issues.some((i) => i.message.includes('travel stops work on hinges and slides only'))).toBe(true);
    expect(res.travel).toEqual([]);
  });
});
