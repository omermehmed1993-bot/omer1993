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

describe('found by the review of acceleration forces and friction', () => {
  test('slotted lever: only the sliding along the slot rubs, not the turning of the slot', () => {
    // A crank pin P (100 mm from Q, 200 mm above the rocker pivot O) carries a block that slides in a
    // slotted rocker through O. Distance of the block from O at crank angle t: x = sqrt(50000 - 40000 sin t).
    // A force square to the rocker gives it a constant moment M about O, so the block presses on the slot
    // with M / x. Friction torque on the crank = mu (M / x) |dx/dt|, dx/dt = -20000 cos t / x.
    const u: Vec3 = [100 / Math.hypot(100, 200), 0, 200 / Math.hypot(100, 200)];
    const model: Model = {
      name: 'slotted lever',
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'Q', name: 'Q', pos: [0, 0, 200] }, { id: 'P', name: 'P', pos: [100, 0, 200] },
        { id: 'F', name: 'F', pos: [400 * u[0], 0, 400 * u[2]] },
      ],
      bodies: [ground, { id: 'rocker', name: 'Rocker', mass: 0 }, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'block', name: 'Block', mass: 0 }],
      joints: [
        { id: 'jo', name: 'Rocker pivot', type: 'revolute', bodyA: GROUND, bodyB: 'rocker', point: 'O', axis: [0, 1, 0] },
        { id: 'jc', name: 'Crank', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'Q', axis: [0, 1, 0], motor: true },
        { id: 'jp', name: 'Pin', type: 'revolute', bodyA: 'crank', bodyB: 'block', point: 'P', axis: [0, 1, 0] },
        { id: 'js', name: 'Slot', type: 'prismatic', bodyA: 'rocker', bodyB: 'block', point: 'P', axis: u, friction: { mu: 0.2 } },
      ],
      links: [],
      loads: [{ id: 'f', name: 'Load', body: 'rocker', point: 'F', force: [0, 0, -50], follow: true }],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'jc' }, from: 0, to: 120, steps: 12 },
      optimization: goal('motor:jc'),
    };
    const M = 50 * u[0] * 400; // N·mm: the part of the force square to the rocker, at 400 mm
    const byHand = (deg: number) => {
      const x = Math.sqrt(50000 - 40000 * Math.sin(deg * DEG));
      return (0.2 * (M / x) * Math.abs((20000 * Math.cos(deg * DEG)) / x)) / 1000; // N·m
    };
    for (const swap of [false, true]) {
      if (swap) model.joints[3] = { ...model.joints[3], bodyA: 'block', bodyB: 'rocker' };
      const res = runSweep(model);
      expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
      for (const step of res.steps) {
        expect(step.ok && step.balanced).toBe(true);
        expect(step.values['friction:motor:jc']).toBeCloseTo(byHand(step.s), 5);
      }
      expect(res.steps[9].values['friction:motor:jc']).toBeLessThan(1e-6); // at 90 degrees the block stands still in the slot
    }
  });

  /** A four-bar with every joint a hinge: more constraints than a flat mechanism needs. */
  function fourBar(sideLoad: number): Model {
    const hinge = (id: string, a: string, b: string, point: string, motor = false) =>
      ({ id, name: id, type: 'revolute' as const, bodyA: a, bodyB: b, point, axis: [0, 1, 0] as Vec3, motor, friction: { mu: 0.1, radius: 8 } });
    return {
      name: 'four-bar',
      points: [
        { id: 'A', name: 'A', pos: [0, 0, 0] }, { id: 'B', name: 'B', pos: [30, 0, 70] }, { id: 'C', name: 'C', pos: [230, 0, 110] },
        { id: 'D', name: 'D', pos: [240, 0, 0] }, { id: 'G', name: 'G', pos: [130, 60, 90] },
      ],
      bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'coupler', name: 'Coupler', mass: 2, com: 'G' }, { id: 'rocker', name: 'Rocker', mass: 0 }],
      joints: [hinge('jA', GROUND, 'crank', 'A', true), hinge('jB', 'crank', 'coupler', 'B'), hinge('jC', 'coupler', 'rocker', 'C'), hinge('jD', GROUND, 'rocker', 'D')],
      links: [],
      loads: [{ id: 'f', name: 'Load', body: 'coupler', point: 'G', force: [0, sideLoad, -30] }],
      gravity: [0, 0, -9.81],
      sweep: { driver: { kind: 'joint', id: 'jA' }, from: 0, to: 60, steps: 6 },
      optimization: goal('motor:jA'),
    };
  }

  test('friction worked out from reactions that are not unique is marked as not unique', () => {
    const res = runSweep(fourBar(40));
    expect(res.analysis!.redundant).toBeGreaterThan(0);
    expect(res.analysis!.notUnique).toContain('friction:motor:jA');
    expect(res.analysis!.notUnique).toContain('withfriction:motor:jA');
    expect(res.issues.some((i) => i.message.includes('friction share is worked out from those reactions'))).toBe(true);
    // the motor torque itself is unique and stays usable
    expect(res.analysis!.notUnique).not.toContain('motor:jA');
    // with the repeated constraints taken out (a ball and a slide-and-turn joint) nothing is marked
    const free = fourBar(40);
    free.joints[3] = { ...free.joints[3], type: 'spherical' };
    free.joints[2] = { ...free.joints[2], type: 'cylindrical' };
    const loose = runSweep(free);
    expect(loose.analysis!.redundant).toBe(0);
    expect(loose.analysis!.notUnique).toEqual([]);
    for (const step of loose.steps) expect(Number.isFinite(step.values['friction:motor:jA'])).toBe(true);
  });

  /**
   * Slider-crank moved by an actuator in line with the piston, towards top dead centre, at constant
   * speed. Only the crank has inertia (I about its pivot). Crank angle p, piston at
   * x = r cos p + sqrt(l^2 - r^2 sin^2 p). Power in = I p' p'' with p' = v / g, p'' = -g' v^2 / g^3,
   * g = dx/dp. Near top dead centre both grow without limit.
   */
  function towardsDeadCentre(stopShort: number, steps: number): { model: Model; power: (s: number) => number; travel: number } {
    const r = 50, l = 150, I = 0.004 + 1 * 0.025 * 0.025; // kg·m²: about the centre, moved to the pivot
    const p0 = 60 * DEG;
    const xOf = (p: number) => r * Math.cos(p) + Math.sqrt(l * l - r * r * Math.sin(p) * Math.sin(p));
    const x0 = xOf(p0);
    const travel = r + l - x0;
    const T = 0.5;
    const span = travel - stopShort;
    const model: Model = {
      name: 'slider-crank to top dead centre',
      points: [
        { id: 'O', name: 'O', pos: [0, 0, 0] }, { id: 'A', name: 'A', pos: [r * Math.cos(p0), 0, r * Math.sin(p0)] },
        { id: 'M', name: 'M', pos: [(r * Math.cos(p0)) / 2, 0, (r * Math.sin(p0)) / 2] },
        { id: 'B', name: 'B', pos: [x0, 0, 0] }, { id: 'G', name: 'G', pos: [x0 + 300, 0, 0] },
      ],
      bodies: [ground, { id: 'crank', name: 'Crank', mass: 1, com: 'M', inertia: [0, 0.004, 0] }, { id: 'rod', name: 'Rod', mass: 0 }, { id: 'piston', name: 'Piston', mass: 0 }],
      joints: [
        { id: 'jo', name: 'Main', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'O', axis: [0, 1, 0] },
        { id: 'ja', name: 'Crank pin', type: 'revolute', bodyA: 'crank', bodyB: 'rod', point: 'A', axis: [0, 1, 0] },
        { id: 'jb', name: 'Wrist pin', type: 'revolute', bodyA: 'rod', bodyB: 'piston', point: 'B', axis: [0, 1, 0] },
        { id: 'js', name: 'Bore', type: 'prismatic', bodyA: GROUND, bodyB: 'piston', point: 'B', axis: [1, 0, 0] },
      ],
      links: [{ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'G', bodyB: 'piston', pointB: 'B' }],
      loads: [],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'link', id: 'act' }, from: 0, to: -span, steps },
      motion: { time: T, profile: 'constant' },
      optimization: goal('link:act'),
    };
    const v = span / T / 1000; // m/s, piston towards the dead centre
    const power = (s: number) => {
      // crank angle where the piston has moved by -s: bisection on x(p), which falls as p grows
      const x = x0 - s;
      let lo = 0, hi = p0;
      for (let k = 0; k < 200; k++) {
        const mid = (lo + hi) / 2;
        if (xOf(mid) > x) lo = mid; else hi = mid;
      }
      const p = (lo + hi) / 2;
      const q = Math.sqrt(l * l - r * r * Math.sin(p) * Math.sin(p));
      const g = (-r * Math.sin(p) - (r * r * Math.sin(p) * Math.cos(p)) / q) / 1000; // m per rad
      const dg = (-r * Math.cos(p) - (r * r * (Math.cos(p) ** 2 - Math.sin(p) ** 2)) / q - (r ** 4 * Math.sin(p) ** 2 * Math.cos(p) ** 2) / q ** 3) / 1000;
      const rate = v / g; // rad/s
      const accel = (-dg * v * v) / g ** 3; // rad/s²
      return I * rate * accel; // W
    };
    return { model, power, travel };
  }

  test('close to a dead centre the acceleration forces still follow the closed form', () => {
    // stops 0.386 mm short of the dead centre; the last positions are 0.39, 0.89, 1.39 mm from it
    const { model, power } = towardsDeadCentre(0.386, 62);
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.issues.some((i) => i.message.includes('worked out reliably'))).toBe(false);
    for (const step of res.steps) {
      expect(step.ok && step.balanced).toBe(true);
      const want = power(step.s);
      expect(Math.abs(step.values['power:link:act'] - want)).toBeLessThan(2e-4 * Math.abs(want) + 1e-9);
    }
    // it is a steep climb: the last value is hundreds of times the first
    expect(Math.abs(power(res.steps[62].s) / power(res.steps[1].s))).toBeGreaterThan(100);
  });

  test('right up to the dead centre: every figure is either right or named as rough', () => {
    const { model, power } = towardsDeadCentre(0, 400);
    const res = runSweep(model);
    const roughNote = res.issues.find((i) => i.message.includes('worked out reliably'));
    const named = roughNote ? (roughNote.message.match(/-?\d+(\.\d+)?(e-?\d+)?/g) ?? []).map(Number) : [];
    let checked = 0;
    for (const step of res.steps) {
      const v = step.values['power:link:act'];
      if (!step.ok || !step.balanced || !Number.isFinite(v)) continue;
      if (named.some((n) => Math.abs(n - step.s) < 1e-4)) continue;
      const want = power(step.s);
      expect(Math.abs(v - want)).toBeLessThan(2e-3 * Math.abs(want) + 1e-9);
      checked++;
    }
    expect(checked).toBeGreaterThan(395);
  });

  test('a bar at an angle: the inertia matrix from CAD needs its off-diagonal entry to give the right torque', () => {
    // 2 kg bar, 400 mm long, lying along (1, 0, 1), turned about an axis square to it through its middle.
    // About its centre I = k (1 - u u^T) with k = m L^2 / 12: Ixx = Izz = k / 2, Iyy = k, Ixz = -k / 2.
    // Torque = k x angular acceleration.
    const k = (2 * 0.4 * 0.4) / 12;
    const e = 400 / Math.SQRT2;
    const tilted = (inertia: number[] | undefined): Model => ({
      name: 'tilted bar',
      points: [{ id: 'A', name: 'A', pos: [0, 0, 0] }, { id: 'B', name: 'B', pos: [e, 0, e] }, { id: 'C', name: 'C', pos: [e / 2, 0, e / 2] }],
      bodies: [ground, { id: 'bar', name: 'Bar', mass: 2, com: 'C', inertia, bars: [['A', 'B']] }],
      joints: [{ id: 'h', name: 'Hinge', type: 'revolute', bodyA: GROUND, bodyB: 'bar', point: 'C', axis: [1, 0, -1], motor: true }],
      links: [],
      loads: [],
      gravity: [0, 0, 0],
      sweep: { driver: { kind: 'joint', id: 'h' }, from: 0, to: 90, steps: 18 },
      motion: { time: 0.5, profile: 'smooth' },
      optimization: goal('motor:h'),
    });
    const full = runSweep(tilted([k / 2, k, k / 2, 0, -k / 2, 0]));
    const estimated = runSweep(tilted(undefined));
    const diagonalOnly = runSweep(tilted([k / 2, k, k / 2]));
    full.steps.forEach((step, i) => {
      const { accel } = smooth(Math.PI / 2, 0.5, step.values.time);
      expect(Math.abs(step.values['motor:h'])).toBeCloseTo(Math.abs(k * accel), 6);
      expect(estimated.steps[i].values['motor:h']).toBeCloseTo(step.values['motor:h'], 6);
      // without the off-diagonal entry the bar is a different body with half the inertia about this axis
      expect(diagonalOnly.steps[i].values['motor:h']).toBeCloseTo(step.values['motor:h'] / 2, 6);
    });
  });
});
