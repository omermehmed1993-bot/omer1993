import { describe, expect, test } from 'vitest';
import { GROUND, type BodyPose, type Model, type Vec3 } from '../src/core';
import { inertialLoad, massProps, rateAt, rotationBetween } from '../src/core/dynamics';
import { expMap } from '../src/core/math';

describe('motion over time', () => {
  test('constant speed', () => {
    const r = rateAt({ time: 2, profile: 'constant' }, -20, 60, 20);
    expect(r).toEqual({ t: 1, rate: 40, accel: 0 });
  });

  test('smooth: starts and ends at rest, covers the range, and speed is the slope of position', () => {
    const m = { time: 2, profile: 'smooth' as const };
    const from = 10;
    const to = 70;
    const pos = (t: number) => from + (to - from) * (t / 2 - Math.sin((2 * Math.PI * t) / 2) / (2 * Math.PI));
    for (const t of [0.2, 0.5, 1, 1.3, 1.9]) {
      const r = rateAt(m, from, to, pos(t));
      expect(r.t).toBeCloseTo(t, 9);
      const e = 1e-5;
      expect(r.rate).toBeCloseTo((pos(t + e) - pos(t - e)) / (2 * e), 5);
      expect(r.accel).toBeCloseTo((pos(t + e) - 2 * pos(t) + pos(t - e)) / (e * e), 2);
    }
    expect(rateAt(m, from, to, from).rate).toBeCloseTo(0, 9);
    expect(rateAt(m, from, to, to).rate).toBeCloseTo(0, 6);
    expect(rateAt(m, from, to, 40).rate).toBeCloseTo((2 * 60) / 2, 9); // twice the mean speed at the middle
  });

  test('a move that runs backwards has negative speed', () => {
    expect(rateAt({ time: 4, profile: 'constant' }, 30, -10, 0).rate).toBe(-10);
    expect(rateAt({ time: 4, profile: 'constant' }, 30, -10, 0).t).toBeCloseTo(3, 12);
  });
});

describe('rotation between two poses', () => {
  test('recovers axis times angle', () => {
    const A = expMap([0.3, -0.2, 0.5]);
    for (const w of [[0.01, 0.02, -0.03], [0.4, 0, 0], [0, -1.2, 0.3], [1e-9, 0, 0]] as Vec3[]) {
      const E = expMap(w);
      const B = new Array<number>(9);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) B[3 * i + j] = E[3 * i] * A[j] + E[3 * i + 1] * A[3 + j] + E[3 * i + 2] * A[6 + j];
      const got = rotationBetween(A, B);
      for (let i = 0; i < 3; i++) expect(got[i]).toBeCloseTo(w[i], 10);
    }
  });
});

describe('mass properties', () => {
  const rod = (inertia?: Vec3): Model => ({
    name: 'rod',
    points: [
      { id: 'A', name: 'A', pos: [0, 0, 0] }, { id: 'B', name: 'B', pos: [600, 0, 0] }, { id: 'C', name: 'C', pos: [300, 0, 0] },
    ],
    bodies: [{ id: GROUND, name: 'Ground', mass: 0 }, { id: 'rod', name: 'Rod', mass: 2, com: 'C', inertia }],
    joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'rod', point: 'A', axis: [0, 1, 0], motor: true }],
    links: [],
    loads: [{ id: 'f', name: 'Tip', body: 'rod', point: 'B', force: [0, 0, 0] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'h' }, from: 0, to: 90, steps: 9 },
    optimization: { variables: [], objective: { metric: 'motor:h', aggregate: 'peak', goal: 'min' }, constraints: [] },
  });

  test('a thin bar: m L^2 / 12 across its length, nothing about it', () => {
    const model = rod();
    const props = massProps(model, model.bodies[1])!;
    expect(props.estimated).toBe(true);
    expect(props.inertia[0]).toBeCloseTo(0, 12);
    expect(props.inertia[4]).toBeCloseTo((2 * 0.6 * 0.6) / 12, 12);
    expect(props.inertia[8]).toBeCloseTo((2 * 0.6 * 0.6) / 12, 12);
  });

  test('an entered inertia is used as it is; no mass or no centre of mass gives none', () => {
    const model = rod([0.01, 0.2, 0.3]);
    const props = massProps(model, model.bodies[1])!;
    expect(props.estimated).toBe(false);
    expect([props.inertia[0], props.inertia[4], props.inertia[8]]).toEqual([0.01, 0.2, 0.3]);
    expect(massProps(model, { ...model.bodies[1], mass: 0 })).toBeNull();
    expect(massProps(model, { ...model.bodies[1], com: undefined })).toBeNull();
  });

  test('a centre of mass off the bar adds the parallel-axis term', () => {
    const model = rod();
    model.points[2].pos = [300, 0, 50];
    const props = massProps(model, model.bodies[1])!;
    // about Y: m L^2/12 + m d^2 with d = 50 mm; about X: m d^2; about Z: m L^2/12
    expect(props.inertia[4]).toBeCloseTo(0.06 + 2 * 0.05 * 0.05, 12);
    expect(props.inertia[0]).toBeCloseTo(2 * 0.05 * 0.05, 12);
    expect(props.inertia[8]).toBeCloseTo(0.06, 12);
  });
});

describe('inertial load of one part', () => {
  // A bar turning about the world Y axis through its end at the origin; its angle is the moved quantity (rad).
  const props = { mass: 2, com: [300, 0, 0] as Vec3, inertia: [0, 0, 0, 0, 0.06, 0, 0, 0, 0.06], estimated: false };
  const poseAt = (angle: number): BodyPose => ({ p: [0, 0, 0], R: expMap([0, angle, 0]) });
  const loadAt = (angle: number, rate: number, accel: number) => {
    const h = 1e-3;
    return inertialLoad(props, [0, 0, 0], poseAt(angle - h), poseAt(angle), poseAt(angle + h), h, rate, accel);
  };

  test('steady turning: the pull along the bar is m w^2 r, and there is no moment about the pivot', () => {
    const w = 3; // rad/s
    const out = loadAt(0.4, w, 0);
    const R = expMap([0, 0.4, 0]);
    const along: Vec3 = [R[0], R[3], R[6]]; // where the bar points
    const pull = 2 * w * w * 0.3; // N
    expect(out.force[0]).toBeCloseTo(pull * along[0], 5);
    expect(out.force[1]).toBeCloseTo(0, 9);
    expect(out.force[2]).toBeCloseTo(pull * along[2], 5);
    expect(out.moment[1]).toBeCloseTo(0, 4);
  });

  test('speeding up from rest: the moment about the pivot is (I + m r^2) times the angular acceleration', () => {
    const a = 5; // rad/s²
    const out = loadAt(0.4, 0, a);
    const aboutPivot = 0.06 + 2 * 0.3 * 0.3; // kg·m²
    expect(out.moment[1]).toBeCloseTo(-aboutPivot * a * 1000, 3); // N·mm, against the acceleration
    expect(Math.hypot(...out.force)).toBeCloseTo(2 * a * 0.3, 5); // m a r, square to the bar
  });

  test('a part that only slides has a force and no moment about its centre of mass', () => {
    const pose = (s: number): BodyPose => ({ p: [s, 0, 0], R: [1, 0, 0, 0, 1, 0, 0, 0, 1] });
    const out = inertialLoad({ ...props, com: [0, 0, 0] }, [0, 0, 0], pose(-0.5), pose(0), pose(0.5), 0.5, 100, 4000);
    expect(out.force).toEqual([-8, -0, -0]); // 2 kg x 4 m/s²
    expect(Math.hypot(...out.moment)).toBeCloseTo(0, 12);
  });
});
