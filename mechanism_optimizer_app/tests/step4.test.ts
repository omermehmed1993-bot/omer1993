import { describe, expect, test } from 'vitest';
import { GROUND, armPreset, pointAt, runSweep, type Model, type Motion, type Vec3 } from '../src/core';
import { massProps } from '../src/core/dynamics';

const DEG = Math.PI / 180;
const ground = { id: GROUND, name: 'Ground', mass: 0 };
const goal = (metric: string): Model['optimization'] => ({ variables: [], objective: { metric, aggregate: 'peak', goal: 'min' }, constraints: [] });
const errorsOf = (m: Model) => runSweep(m).issues.filter((i) => i.level === 'error');

/** A 600 mm bar of 2 kg on a motor hinge at its end, turning in the X-Z plane. */
function bar(motion: Motion | undefined, gravity: Vec3 = [0, 0, 0], to = 90): Model {
  return {
    name: 'bar on a motor',
    points: [{ id: 'O', name: 'Pivot', pos: [0, 0, 0] }, { id: 'T', name: 'Tip', pos: [600, 0, 0] }, { id: 'C', name: 'Centre', pos: [300, 0, 0] }],
    bodies: [ground, { id: 'bar', name: 'Bar', mass: 2, com: 'C' }],
    joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'bar', point: 'O', axis: [0, -1, 0], motor: true }],
    links: [],
    loads: [{ id: 'f', name: 'Tip', body: 'bar', point: 'T', force: [0, 0, 0] }],
    gravity,
    sweep: { driver: { kind: 'joint', id: 'h' }, from: 0, to, steps: 18 },
    motion,
    optimization: goal('motor:h'),
  };
}
/** Speed and acceleration of a smooth (cycloidal) move at time t. */
const smooth = (span: number, T: number, t: number) => ({
  rate: (span / T) * (1 - Math.cos((2 * Math.PI * t) / T)),
  accel: (span / (T * T)) * 2 * Math.PI * Math.sin((2 * Math.PI * t) / T),
});

describe('inertial loads', () => {
  test('bar at constant speed: no torque, and the hinge carries m w^2 r', () => {
    const res = runSweep(bar({ time: 0.5, profile: 'constant' }));
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    const w = (Math.PI / 2) / 0.5;
    for (const step of res.steps) {
      expect(step.ok && step.balanced).toBe(true);
      expect(Math.abs(step.values['motor:h'])).toBeLessThan(1e-6);
      expect(step.values['reaction:h']).toBeCloseTo(2 * w * w * 0.3, 5);
      expect(step.values.time).toBeCloseTo((step.s / 90) * 0.5, 9);
      expect(step.values['speed:motor:h']).toBeCloseTo(180, 6);
      expect(Math.abs(step.values['power:motor:h'])).toBeLessThan(1e-5);
    }
  });

  test('bar starting and ending at rest: torque is (I + m r^2) times the angular acceleration', () => {
    const T = 0.8;
    const res = runSweep(bar({ time: T, profile: 'smooth' }));
    const about = (2 * 0.6 * 0.6) / 12 + 2 * 0.3 * 0.3;
    for (const step of res.steps) {
      const t = step.values.time;
      const { rate, accel } = smooth(Math.PI / 2, T, t);
      expect(Math.abs(step.values['motor:h'])).toBeCloseTo(about * Math.abs(accel), 6);
      expect(step.values['reaction:h']).toBeCloseTo(2 * 0.3 * Math.hypot(rate * rate, accel), 5);
      expect(step.values['speed:motor:h']).toBeCloseTo(rate / DEG, 5);
      // speeding up takes power from the motor, slowing down gives it back
      expect(step.values['power:motor:h']).toBeCloseTo(about * accel * rate, 5);
    }
    expect(res.steps[0].values['motor:h']).toBeCloseTo(0, 9); // at rest and not yet accelerating
  });

  test('with weight as well, the two simply add up', () => {
    const T = 0.8;
    const res = runSweep(bar({ time: T, profile: 'smooth' }, [0, 0, -9.81]));
    const slow = runSweep(bar(undefined, [0, 0, -9.81]));
    const light = runSweep(bar({ time: T, profile: 'smooth' }));
    res.steps.forEach((step, k) => {
      expect(step.values['motor:h']).toBeCloseTo(slow.steps[k].values['motor:h'] + light.steps[k].values['motor:h'], 6);
      // weight alone: m g r cos(angle)
      expect(Math.abs(slow.steps[k].values['motor:h'])).toBeCloseTo(2 * 9.81 * 0.3 * Math.cos(step.s * DEG), 6);
    });
  });

  test('an entered inertia replaces the estimate', () => {
    const T = 0.8;
    const model = bar({ time: T, profile: 'smooth' });
    model.bodies[1] = { ...model.bodies[1], inertia: [0, 0.5, 0] };
    const res = runSweep(model);
    for (const step of res.steps) {
      const { accel } = smooth(Math.PI / 2, T, step.values.time);
      expect(Math.abs(step.values['motor:h'])).toBeCloseTo((0.5 + 2 * 0.09) * Math.abs(accel), 6);
    }
  });

  test('a mass pushed along a slide: force = mass x acceleration, power = force x speed', () => {
    const T = 0.4;
    const model: Model = {
      name: 'sled',
      points: [{ id: 'A', name: 'Sled', pos: [0, 0, 0] }],
      bodies: [ground, { id: 'sled', name: 'Sled', mass: 5, com: 'A' }],
      joints: [{ id: 's', name: 'Slide', type: 'prismatic', bodyA: GROUND, bodyB: 'sled', point: 'A', axis: [1, 0, 0], motor: true }],
      links: [],
      loads: [{ id: 'f', name: 'None', body: 'sled', point: 'A', force: [0, 0, 0] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 's' }, from: 0, to: 200, steps: 20 },
      motion: { time: T, profile: 'smooth' },
      optimization: goal('motor:s'),
    };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    for (const step of res.steps) {
      const { rate, accel } = smooth(200, T, step.values.time); // mm/s, mm/s²
      expect(Math.abs(step.values['motor:s'])).toBeCloseTo((5 * Math.abs(accel)) / 1000, 6);
      expect(step.values['speed:motor:s']).toBeCloseTo(rate, 5);
      expect(step.values['power:motor:s']).toBeCloseTo((5 * accel * rate) / 1e6, 6);
    }
  });

  test('two-link arm, elbow moved with the shoulder held: both motor torques match the textbook equations', () => {
    // upper arm 400 mm (massless), forearm 300 mm of 1.5 kg with its centre at 150 mm
    const T = 0.6;
    const model: Model = {
      name: 'two links',
      points: [
        { id: 'S', name: 'Shoulder', pos: [0, 0, 0] }, { id: 'E', name: 'Elbow', pos: [400, 0, 0] },
        { id: 'W', name: 'Wrist', pos: [700, 0, 0] }, { id: 'C', name: 'Forearm centre', pos: [550, 0, 0] },
      ],
      bodies: [ground, { id: 'upper', name: 'Upper arm', mass: 0 }, { id: 'fore', name: 'Forearm', mass: 1.5, com: 'C' }],
      joints: [
        { id: 'js', name: 'Shoulder', type: 'revolute', bodyA: GROUND, bodyB: 'upper', point: 'S', axis: [0, -1, 0], motor: true },
        { id: 'je', name: 'Elbow', type: 'revolute', bodyA: 'upper', bodyB: 'fore', point: 'E', axis: [0, -1, 0], motor: true },
      ],
      links: [],
      loads: [{ id: 'f', name: 'None', body: 'fore', point: 'W', force: [0, 0, 0] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'je' }, from: 0, to: 120, steps: 24 },
      motion: { time: T, profile: 'smooth' },
      optimization: goal('motor:je'),
    };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    const m = 1.5, l1 = 0.4, lc = 0.15;
    const I = (m * 0.3 * 0.3) / 12;
    for (const step of res.steps) {
      const { rate, accel } = smooth((120 * Math.PI) / 180, T, step.values.time);
      const q = step.s * DEG;
      const elbow = (I + m * lc * lc) * accel;
      const shoulder = (I + m * lc * lc + m * l1 * lc * Math.cos(q)) * accel - m * l1 * lc * Math.sin(q) * rate * rate;
      expect(Math.abs(step.values['motor:je'])).toBeCloseTo(Math.abs(elbow), 6);
      expect(Math.abs(step.values['motor:js'])).toBeCloseTo(Math.abs(shoulder), 6);
    }
  });

  test('slider-crank at constant crank speed: the torque that shakes the piston', () => {
    // crank 50, rod 180, piston 0.8 kg; everything else massless
    const r = 50, l = 180, T = 0.2;
    const model: Model = {
      name: 'slider-crank',
      points: [
        { id: 'O', name: 'Crank pivot', pos: [0, 0, 0] }, { id: 'A', name: 'Crank pin', pos: [r * Math.cos(0.5), 0, r * Math.sin(0.5)] },
        { id: 'B', name: 'Piston pin', pos: [r * Math.cos(0.5) + Math.sqrt(l * l - (r * Math.sin(0.5)) ** 2), 0, 0] },
      ],
      bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'piston', name: 'Piston', mass: 0.8, com: 'B' }],
      joints: [
        { id: 'jO', name: 'Crank', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'O', axis: [0, -1, 0], motor: true },
        { id: 'jS', name: 'Bore', type: 'prismatic', bodyA: GROUND, bodyB: 'piston', point: 'B', axis: [1, 0, 0] },
      ],
      links: [{ id: 'rod', name: 'Connecting rod', kind: 'rod', bodyA: 'crank', pointA: 'A', bodyB: 'piston', pointB: 'B' }],
      loads: [{ id: 'f', name: 'None', body: 'piston', point: 'B', force: [0, 0, 0] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'jO' }, from: 0, to: 300, steps: 30 },
      motion: { time: T, profile: 'constant' },
      optimization: goal('motor:jO'),
    };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    const w = (300 * DEG) / T;
    const x = (a: number) => r * Math.cos(a) + Math.sqrt(l * l - (r * Math.sin(a)) ** 2);
    for (const step of res.steps) {
      const a = 0.5 + step.s * DEG;
      const e = 1e-4;
      const dx = (x(a + e) - x(a - e)) / (2 * e); // mm per rad
      const ddx = (x(a + e) - 2 * x(a) + x(a - e)) / (e * e);
      // power balance: torque x w = m x acceleration x speed
      const torque = (0.8 * (ddx * w * w) * dx) / 1e6; // N·m
      expect(Math.abs(step.values['motor:jO'])).toBeCloseTo(Math.abs(torque), 4);
      expect(step.values['power:motor:jO']).toBeCloseTo(torque * w, 2);
      expect(Math.abs(step.values['link:rod'] * Math.cos(Math.asin((r * Math.sin(a)) / l)))).toBeCloseTo(Math.abs((0.8 * ddx * w * w) / 1000), 4);
    }
  });

  test('arm example run in one second: the energy put in by the actuator equals the height gained', () => {
    const arm = armPreset();
    const model: Model = { ...arm, sweep: { ...arm.sweep, steps: 400 }, motion: { time: 1, profile: 'smooth' } };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.series.some((x) => x.key === 'power:link:act')).toBe(true);
    // work = force x change of length, summed over the stroke (pushing and getting longer is work put in)
    let work = 0;
    let byPower = 0;
    for (let k = 1; k < res.steps.length; k++) {
      const a = res.steps[k - 1];
      const b = res.steps[k];
      work += (0.5 * (a.values['link:act'] + b.values['link:act']) * (b.values['length:act'] - a.values['length:act'])) / 1000;
      byPower += 0.5 * (a.values['power:link:act'] + b.values['power:link:act']) * (b.values.time - a.values.time);
    }
    // it starts and ends at rest, so all of it went into lifting the arm (3 kg) and the payload (100 N)
    const last = res.steps.length - 1;
    const rise = (p: Vec3) => (pointAt(res, last, 'arm', p)[2] - pointAt(res, 0, 'arm', p)[2]) / 1000;
    const gained = 3 * 9.81 * rise([300, 0, 0]) + 100 * rise([600, 0, 0]);
    expect(gained).toBeGreaterThan(50);
    expect(work).toBeCloseTo(gained, 3);
    // The reported power, summed over time, gives the same within what the sum can resolve: the positions are
    // evenly spaced in angle, so the first and last steps each take 7 % of the second.
    expect(Math.abs(byPower - gained)).toBeLessThan(0.005 * gained);
    // half way, at full speed, part of the work is in the motion: the arm's kinetic energy, 1/2 (I + m r^2) w^2
    const half = last / 2;
    let toHalf = 0;
    for (let k = 1; k <= half; k++) {
      const a = res.steps[k - 1];
      const b = res.steps[k];
      toHalf += (0.5 * (a.values['link:act'] + b.values['link:act']) * (b.values['length:act'] - a.values['length:act'])) / 1000;
    }
    const riseTo = (p: Vec3) => (pointAt(res, half, 'arm', p)[2] - pointAt(res, 0, 'arm', p)[2]) / 1000;
    const w = (2 * 80 * DEG) / 1; // the smooth profile peaks at twice the average speed
    // about the hinge axis (Y): the inertia about the centre of mass as estimated from the arm's shape, plus m r^2
    const about = massProps(model, model.bodies.find((x) => x.id === 'arm')!)!.inertia[4] + 3 * 0.3 * 0.3;
    const kinetic = 0.5 * about * w * w;
    // (to a few mJ: the sum over the first steps is coarse, because the acceleration starts like the cube root of the angle)
    expect(toHalf).toBeCloseTo(3 * 9.81 * riseTo([300, 0, 0]) + 100 * riseTo([600, 0, 0]) + kinetic, 2);
    // and the peak force is above the slow-motion one
    const slow = runSweep({ ...arm, sweep: { ...arm.sweep, steps: 400 } });
    const peak = (r: typeof res) => Math.max(...r.steps.map((s) => Math.abs(s.values['link:act'])));
    expect(peak(res)).not.toBeCloseTo(peak(slow), 1);
  });

  test('no duration: nothing changes and no new quantities appear', () => {
    const res = runSweep(armPreset());
    expect(res.series.some((x) => x.key === 'time' || x.key.startsWith('power:') || x.key.startsWith('friction:'))).toBe(false);
    expect(errorsOf({ ...armPreset(), motion: { time: 0, profile: 'smooth' } }).length).toBe(1);
  });
});

describe('joint friction', () => {
  test('motor arm: the hinge adds coefficient x pin radius x load to the torque', () => {
    const model = bar(undefined, [0, 0, 0], 60);
    model.loads = [{ id: 'f', name: 'Tip load', body: 'bar', point: 'T', force: [0, 0, -100] }];
    model.bodies[1] = { ...model.bodies[1], mass: 0 };
    model.joints[0] = { ...model.joints[0], friction: { mu: 0.1, radius: 10 } };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    for (const step of res.steps) {
      const plain = 100 * 0.6 * Math.cos(step.s * DEG);
      expect(Math.abs(step.values['motor:h'])).toBeCloseTo(plain, 6);
      expect(step.values['friction:motor:h']).toBeCloseTo(0.1 * 0.01 * 100, 6); // N·m
      expect(Math.abs(step.values['withfriction:motor:h'])).toBeCloseTo(plain + 0.1, 6);
    }
  });

  test('block on a slope pushed by an actuator: W sin(a) plus or minus mu W cos(a)', () => {
    const a = 25 * DEG;
    const up: Vec3 = [Math.cos(a), 0, Math.sin(a)];
    const model: Model = {
      name: 'slope',
      points: [{ id: 'G', name: 'Foot', pos: [0, 0, 0] }, { id: 'B', name: 'Block', pos: [300 * up[0], 0, 300 * up[2]] }],
      bodies: [ground, { id: 'block', name: 'Block', mass: 0 }],
      joints: [{ id: 's', name: 'Slope', type: 'prismatic', bodyA: GROUND, bodyB: 'block', point: 'B', axis: up, friction: { mu: 0.2 } }],
      links: [{ id: 'act', name: 'Pusher', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'block', pointB: 'B' }],
      loads: [{ id: 'w', name: 'Weight', body: 'block', point: 'B', force: [0, 0, -80] }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'link', id: 'act' }, from: 0, to: 100, steps: 5 },
      optimization: goal('link:act'),
    };
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    for (const step of res.steps) {
      expect(Math.abs(step.values['link:act'])).toBeCloseTo(80 * Math.sin(a), 6);
      expect(step.values['friction:link:act']).toBeCloseTo(0.2 * 80 * Math.cos(a), 6);
      expect(Math.abs(step.values['withfriction:link:act'])).toBeCloseTo(80 * Math.sin(a) + 0.2 * 80 * Math.cos(a), 6);
    }
  });

  test('arm example with hinge friction: friction torque divided by the actuator lever arm', () => {
    const arm = armPreset();
    const model: Model = { ...arm, joints: arm.joints.map((j) => ({ ...j, friction: { mu: 0.15, radius: 8 } })) };
    const res = runSweep(model);
    const plain = runSweep(arm);
    res.steps.forEach((step, k) => {
      expect(step.values['link:act']).toBeCloseTo(plain.steps[k].values['link:act'], 9);
      // lever arm of the actuator about the shoulder, from where its ends are
      const M = pointAt(res, k, 'arm', [170, 0, -10]);
      const B: Vec3 = [130, 0, -330];
      const lever = Math.abs(M[0] * (B[2] - M[2]) - M[2] * (B[0] - M[0])) / Math.hypot(B[0] - M[0], B[2] - M[2]);
      const torque = 0.15 * 8 * step.values['reaction:jS']; // N·mm
      expect(step.values['friction:link:act']).toBeCloseTo(torque / lever, 5);
    });
  });

  test('friction in the actuator end bearings: each end rubs by how far the actuator swings against its part', () => {
    const arm = armPreset();
    const model: Model = { ...arm, links: arm.links.map((l) => ({ ...l, friction: { mu: 0.12, radius: 6 } })) };
    const res = runSweep(model);
    const B: Vec3 = [130, 0, -330];
    // direction angle of the actuator and its length, as functions of the shoulder angle (the arm turns about -Y)
    const mount = (q: number): Vec3 => [170 * Math.cos(q) + 10 * Math.sin(q), 0, 170 * Math.sin(q) - 10 * Math.cos(q)];
    const lineAngle = (q: number) => Math.atan2(mount(q)[2] - B[2], mount(q)[0] - B[0]);
    const length = (q: number) => Math.hypot(mount(q)[2] - B[2], mount(q)[0] - B[0]);
    res.steps.forEach((step) => {
      const q = step.s * DEG;
      const e = 1e-5;
      const swing = (lineAngle(q + e) - lineAngle(q - e)) / (2 * e); // rad per rad of shoulder
      const stretch = (length(q + e) - length(q - e)) / (2 * e); // mm per rad
      // on the ground end the actuator swings by `swing`; on the arm end by `swing - 1` relative to the arm
      const lost = 0.12 * 6 * Math.abs(step.values['link:act']) * (Math.abs(swing) + Math.abs(swing - 1));
      expect(step.values['friction:link:act']).toBeCloseTo(lost / Math.abs(stretch), 4);
    });
  });

  test('friction entries that cannot be used are reported', () => {
    const arm = armPreset();
    const noRadius: Model = { ...arm, joints: arm.joints.map((j) => ({ ...j, friction: { mu: 0.1 } })) };
    expect(runSweep(noRadius).issues.some((i) => i.message.includes('no pin radius'))).toBe(true);
    const negative: Model = { ...arm, joints: arm.joints.map((j) => ({ ...j, friction: { mu: -0.1, radius: 5 } })) };
    expect(errorsOf(negative).length).toBe(1);
  });
});
