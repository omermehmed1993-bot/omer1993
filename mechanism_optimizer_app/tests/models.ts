// Larger mechanisms used to check the solver. Each has an answer that can be
// computed independently of the solver (a formula, a 6x6 solve, or a
// free-body balance).
import { GROUND, excavatorPreset, platformPreset, type Joint, type Link, type Model, type Point, type Vec3 } from '../src/core';

const ground = { id: GROUND, name: 'Ground', mass: 0 };
const noOpt = (metric: string): Model['optimization'] => ({
  variables: [],
  objective: { metric, aggregate: 'peak', goal: 'min' },
  constraints: [],
});
const P = (id: string, x: number, y: number, z: number): Point => ({ id, name: id, pos: [x, y, z] });
const hinge = (id: string, bodyA: string, bodyB: string, point: string, axis: Vec3, motor = false): Joint => ({
  id,
  name: id,
  type: 'revolute',
  bodyA,
  bodyB,
  point,
  axis,
  motor,
});
const link = (id: string, kind: 'rod' | 'actuator', bodyA: string, pointA: string, bodyB: string, pointB: string): Link => ({
  id,
  name: id,
  kind,
  bodyA,
  pointA,
  bodyB,
  pointB,
});

/** Six motor-driven hinges in series, non-planar, with link weights and a tip force. */
export function serial6R(driver = 'j2'): Model {
  return {
    name: 'serial 6R',
    points: [
      P('J1', 0, 0, 0), P('J2', 0, 0, 120), P('J3', 320, 0, 120), P('J4', 560, 0, 170), P('J5', 660, 0, 170),
      P('J6', 730, 0, 170), P('TIP', 820, 30, 150),
      P('C1', 0, 10, 60), P('C2', 160, 20, 120), P('C3', 440, -10, 150), P('C4', 610, 0, 170), P('C5', 700, 5, 170),
      P('C6', 770, 10, 160),
    ],
    bodies: [
      ground,
      { id: 'L1', name: 'L1', mass: 6, com: 'C1' }, { id: 'L2', name: 'L2', mass: 5, com: 'C2' },
      { id: 'L3', name: 'L3', mass: 4, com: 'C3' }, { id: 'L4', name: 'L4', mass: 2, com: 'C4' },
      { id: 'L5', name: 'L5', mass: 1.5, com: 'C5' }, { id: 'L6', name: 'L6', mass: 1, com: 'C6' },
    ],
    joints: [
      hinge('j1', GROUND, 'L1', 'J1', [0, 0, 1], true), hinge('j2', 'L1', 'L2', 'J2', [0, 1, 0], true),
      hinge('j3', 'L2', 'L3', 'J3', [0, 1, 0], true), hinge('j4', 'L3', 'L4', 'J4', [1, 0, 0], true),
      hinge('j5', 'L4', 'L5', 'J5', [0, 1, 0], true), hinge('j6', 'L5', 'L6', 'J6', [1, 0, 0], true),
    ],
    links: [],
    loads: [{ id: 'tip', name: 'tip', body: 'L6', point: 'TIP', force: [20, -35, -60] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: driver }, from: -40, to: 50, steps: 18 },
    optimization: noOpt('motor:j2'),
  };
}

/** A platform on six linear actuators (Stewart platform): the app's own example. */
export const stewart = (): Model => platformPreset();

/** Boom, stick and bucket with three cylinders and a bucket linkage; mm and kN-scale loads. */
export function excavator(driver: Model['sweep']['driver'] = { kind: 'link', id: 'bucketCyl' }, from = -150, to = 150): Model {
  return { ...excavatorPreset(), sweep: { driver, from, to, steps: 20 } };
}

export const SCISSOR = { L: 400, theta0: 30 };

/** An n-stage scissor lift: 2n bars, two sliders and a platform, hinged everywhere (heavily over-constrained in 3D). */
export function scissor(n: number, steps = 16): Model {
  const { L, theta0 } = SCISSOR;
  const t = (theta0 * Math.PI) / 180;
  const w = L * Math.cos(t);
  const h = L * Math.sin(t);
  const y: Vec3 = [0, -1, 0];
  const points: Point[] = [];
  const bodies: Model['bodies'] = [ground];
  const joints: Joint[] = [];
  for (let k = 0; k <= n; k++) points.push(P(`L${k}`, 0, 0, k * h), P(`R${k}`, w, 0, k * h));
  for (let k = 0; k < n; k++) {
    points.push(P(`M${k}`, w / 2, 0, k * h + h / 2));
    bodies.push({ id: `A${k}`, name: `A${k}`, mass: 1, com: `M${k}` }, { id: `B${k}`, name: `B${k}`, mass: 1, com: `M${k}` });
    joints.push(hinge(`mid${k}`, `A${k}`, `B${k}`, `M${k}`, y));
    if (k > 0) {
      // bar A runs from the left pin of its stage to the right pin of the next
      joints.push(hinge(`r${k}`, `A${k - 1}`, `B${k}`, `R${k}`, y), hinge(`l${k}`, `B${k - 1}`, `A${k}`, `L${k}`, y));
    }
  }
  bodies.push({ id: 'foot', name: 'Foot', mass: 0 }, { id: 'head', name: 'Head', mass: 0 });
  points.push(P('PC', w / 2, 0, n * h), P('PL', w / 2 + 30, 0, n * h), P('GA', w + 50, 0, -80));
  bodies.push({ id: 'platform', name: 'Platform', mass: 8, com: 'PC' });
  joints.push(
    hinge('base', GROUND, 'A0', 'L0', y),
    hinge('footPin', 'foot', 'B0', 'R0', y),
    { id: 'footSlide', name: 'footSlide', type: 'prismatic', bodyA: GROUND, bodyB: 'foot', point: 'R0', axis: [1, 0, 0] },
    hinge('topPin', 'platform', `B${n - 1}`, `L${n}`, y),
    hinge('headPin', 'head', `A${n - 1}`, `R${n}`, y),
    { id: 'headSlide', name: 'headSlide', type: 'prismatic', bodyA: 'platform', bodyB: 'head', point: `R${n}`, axis: [1, 0, 0] },
  );
  return {
    name: `scissor ${n}`,
    points,
    bodies,
    joints,
    links: [link('ram', 'actuator', GROUND, 'GA', 'A0', 'M0')],
    loads: [{ id: 'cargo', name: 'cargo', body: 'platform', point: 'PL', force: [0, 0, -500] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'base' }, from: -15, to: 25, steps },
    optimization: noOpt('link:ram'),
  };
}

/**
 * A spatial loop with one hinge, one ball, one slide-and-turn and one hinge
 * (freedoms 1 + 3 + 2 + 1 = 7, so one freedom of motion), plus a bracket
 * welded to the rocker.
 */
export function rscr(): Model {
  return {
    name: 'RSCR with welded bracket',
    points: [
      P('O', 0, 0, 0), P('A', 40, 0, 10), P('Q', 0, 220, 60), P('CP', 30, 200, 150), P('E', 20, 230, 200),
      P('CC', 35, 100, 80), P('W', -20, 240, 120), P('BP', -60, 260, 140),
    ],
    bodies: [
      ground,
      { id: 'crank', name: 'Crank', mass: 0 }, { id: 'coupler', name: 'Coupler', mass: 0.5, com: 'CC' },
      { id: 'rocker', name: 'Rocker', mass: 0 }, { id: 'bracket', name: 'Bracket', mass: 0.3, com: 'BP' },
    ],
    joints: [
      hinge('jO', GROUND, 'crank', 'O', [0, 0, 1], true),
      { id: 'jA', name: 'jA', type: 'spherical', bodyA: 'crank', bodyB: 'coupler', point: 'A', axis: [0, 0, 1] },
      { id: 'jC', name: 'jC', type: 'cylindrical', bodyA: 'rocker', bodyB: 'coupler', point: 'CP', axis: [-0.05, 0.9, 0.5] },
      hinge('jQ', GROUND, 'rocker', 'Q', [1, 0, 0]),
      { id: 'jW', name: 'jW', type: 'fixed', bodyA: 'rocker', bodyB: 'bracket', point: 'W', axis: [0, 0, 1] },
    ],
    links: [],
    loads: [
      { id: 'out', name: 'out', body: 'rocker', point: 'E', force: [30, -20, 10] },
      { id: 'side', name: 'side', body: 'bracket', point: 'BP', force: [5, 12, -8], follow: true },
    ],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jO' }, from: -30, to: 30, steps: 20 },
    optimization: noOpt('motor:jO'),
  };
}

/**
 * Spatial slider-crank. With asBody = false the connecting rod is a two-force
 * rod; with true it is a body with a ball joint at each end, which is free to
 * spin about its own axis.
 */
export function sliderCrank(asBody: boolean): Model {
  const m: Model = {
    name: 'spatial slider-crank',
    points: [P('O', 0, 0, 0), P('A', 0, 50, 20), P('B', 180, 40, 90), P('G', 180, 40, 60), P('F', 200, 40, 110)],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'slider', name: 'Slider', mass: 2, com: 'F' }],
    joints: [
      hinge('jO', GROUND, 'crank', 'O', [1, 0, 0], true),
      { id: 'jG', name: 'jG', type: 'prismatic', bodyA: GROUND, bodyB: 'slider', point: 'G', axis: [1, 0.2, 0.3] },
    ],
    links: [],
    loads: [{ id: 'push', name: 'push', body: 'slider', point: 'F', force: [-80, 10, 0] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jO' }, from: -25, to: 25, steps: 20 },
    optimization: noOpt('motor:jO'),
  };
  if (asBody) {
    m.bodies.push({ id: 'conrod', name: 'Conrod', mass: 0 });
    m.joints.push(
      { id: 'jA', name: 'jA', type: 'spherical', bodyA: 'crank', bodyB: 'conrod', point: 'A', axis: [0, 0, 1] },
      { id: 'jB', name: 'jB', type: 'spherical', bodyA: 'conrod', bodyB: 'slider', point: 'B', axis: [0, 0, 1] },
    );
  } else {
    m.links.push(link('conrod', 'rod', 'crank', 'A', 'slider', 'B'));
  }
  return m;
}

// ---- transformations that must not change the answers ----

type M3 = number[]; // row-major
const mul = (R: M3, v: Vec3): Vec3 => [
  R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
  R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
  R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
];

/** Rotation by angle (rad) about a unit axis. */
export function rotation(axis: Vec3, angle: number): M3 {
  const n = Math.hypot(...axis);
  const [x, y, z] = [axis[0] / n, axis[1] / n, axis[2] / n];
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    c + x * x * t, x * y * t - z * s, x * z * t + y * s,
    y * x * t + z * s, c + y * y * t, y * z * t - x * s,
    z * x * t - y * s, z * y * t + x * s, c + z * z * t,
  ];
}

/** The same mechanism placed elsewhere in space: every point, axis, force and gravity moved together. */
export function moved(model: Model, R: M3, shift: Vec3): Model {
  return {
    ...model,
    points: model.points.map((p) => {
      const q = mul(R, p.pos);
      return { ...p, pos: [q[0] + shift[0], q[1] + shift[1], q[2] + shift[2]] as Vec3 };
    }),
    joints: model.joints.map((j) => ({ ...j, axis: mul(R, j.axis) })),
    loads: model.loads.map((l) => ({ ...l, force: mul(R, l.force) })),
    gravity: mul(R, model.gravity),
  };
}

/** The same mechanism drawn k times larger (forces unchanged). */
export function scaled(model: Model, k: number): Model {
  const d = model.sweep.driver;
  const lengthDriver = d.kind === 'link' || model.joints.find((j) => j.id === d.id)?.type === 'prismatic';
  return {
    ...model,
    points: model.points.map((p) => ({ ...p, pos: [p.pos[0] * k, p.pos[1] * k, p.pos[2] * k] as Vec3 })),
    sweep: lengthDriver ? { ...model.sweep, from: model.sweep.from * k, to: model.sweep.to * k } : model.sweep,
  };
}

/** The same mechanism with every list in reverse order. */
export function reordered(model: Model): Model {
  return {
    ...model,
    points: [...model.points].reverse(),
    bodies: [...model.bodies].reverse(),
    joints: [...model.joints].reverse(),
    links: [...model.links].reverse(),
    loads: [...model.loads].reverse(),
  };
}

/** The same mechanism with the two bodies of the given joints, and the ends of every link, named in the other order. */
export function flipped(model: Model, jointIds: string[]): Model {
  return {
    ...model,
    joints: model.joints.map((j) => (jointIds.includes(j.id) ? { ...j, bodyA: j.bodyB, bodyB: j.bodyA } : j)),
    links: model.links.map((l) => ({ ...l, bodyA: l.bodyB, pointA: l.pointB, bodyB: l.bodyA, pointB: l.pointA })),
  };
}
