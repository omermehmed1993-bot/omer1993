// Motion over time and the inertial loads that go with it. The sweep gives
// every part's pose as a function of the moved quantity s; with s(t) known,
// velocities and accelerations follow, and each part's mass and inertia give
// the force and moment needed to accelerate it (applied with opposite sign as
// a load, d'Alembert's principle).

import { cross, rotate } from './math';
import { partBars } from './clearance';
import { GROUND, type Body, type BodyPose, type Friction, type Model, type Motion, type Vec3, type Wrench } from './types';

export interface Rate {
  t: number; // time since the start of the motion, s
  rate: number; // ds/dt, driver units per second
  accel: number; // d2s/dt2, driver units per second squared
}

/**
 * Time, speed and acceleration of the moved quantity when it is at `s`, for a
 * move from `from` to `to` that takes `motion.time` seconds.
 *  - 'constant': constant speed over the whole range.
 *  - 'smooth': starts and ends at rest (cycloidal: the acceleration is one
 *    full sine wave, so there is no jump in force at either end).
 */
export function rateAt(motion: Motion, from: number, to: number, s: number): Rate {
  const T = motion.time;
  const span = to - from;
  if (!(T > 0) || span === 0) return { t: 0, rate: 0, accel: 0 };
  const u = Math.min(1, Math.max(0, (s - from) / span)); // fraction of the range covered
  if (motion.profile === 'constant') return { t: u * T, rate: span / T, accel: 0 };
  // u = tau - sin(2 pi tau) / (2 pi): solved for tau by bisection (u rises with tau)
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 60; i++) {
    const mid = (lo + hi) / 2;
    if (mid - Math.sin(2 * Math.PI * mid) / (2 * Math.PI) < u) lo = mid;
    else hi = mid;
  }
  const tau = (lo + hi) / 2;
  return {
    t: tau * T,
    rate: (span / T) * (1 - Math.cos(2 * Math.PI * tau)),
    accel: (span / (T * T)) * 2 * Math.PI * Math.sin(2 * Math.PI * tau),
  };
}

/** Rotation vector (axis times angle, rad) of the rotation that takes pose A to pose B: B * A^T. */
export function rotationBetween(A: ArrayLike<number>, B: ArrayLike<number>): Vec3 {
  // M = B A^T
  const M = new Array<number>(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) M[3 * i + j] = B[3 * i] * A[3 * j] + B[3 * i + 1] * A[3 * j + 1] + B[3 * i + 2] * A[3 * j + 2];
  const v: Vec3 = [(M[7] - M[5]) / 2, (M[2] - M[6]) / 2, (M[3] - M[1]) / 2]; // axis * sin(angle)
  const sin = Math.hypot(v[0], v[1], v[2]);
  const cos = (M[0] + M[4] + M[8] - 1) / 2;
  const angle = Math.atan2(sin, cos);
  if (sin < 1e-12) return angle < 1 ? v : [0, 0, 0]; // no rotation (half turns do not occur between neighbouring poses)
  const k = angle / sin;
  return [v[0] * k, v[1] * k, v[2] * k];
}

/**
 * Whether an entered inertia can be used: three moments of zero or more, with
 * or without the three off-diagonal entries, each of which can be no larger
 * than the root of the product of its two moments. A flat mechanism needs
 * only the moment about the direction its hinges point in, so moments left at
 * zero are accepted.
 */
export function inertiaIsUsable(inertia: number[] | undefined): inertia is number[] {
  if (!inertia || (inertia.length !== 3 && inertia.length !== 6) || !inertia.every((v) => Number.isFinite(v))) return false;
  const [x, y, z, xy = 0, xz = 0, yz = 0] = inertia;
  if (x < 0 || y < 0 || z < 0) return false;
  const ok = (off: number, a: number, b: number) => off * off <= a * b * (1 + 1e-9) + 1e-300;
  return ok(xy, x, y) && ok(xz, x, z) && ok(yz, y, z);
}

/** Mass properties of a part as the inertial loads need them. */
export interface MassProps {
  mass: number; // kg
  com: Vec3; // centre of mass in the drawn position, mm
  /** Inertia about the centre of mass in world axes at the drawn position, kg·m², row-major 3x3. */
  inertia: number[];
  estimated: boolean; // the inertia was worked out from the part's shape, not entered
}

/**
 * Mass, centre of mass and inertia of a part (`middle` is where the mass is
 * taken to be when no centre of mass is chosen). An inertia that is not entered
 * is estimated by spreading the mass evenly along the part's bars (its own, or
 * one from its middle to each of its points; a single point when it has none), taken about the centre of mass.
 */
export function massProps(model: Model, body: Body, middle?: Vec3): MassProps | null {
  if (!(body.mass > 0)) return null;
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  // without a chosen centre of mass the weight acts at the middle of the part's points, and so does its inertia
  const com = body.com ? pos.get(body.com) : middle;
  if (!com) return null;
  if (inertiaIsUsable(body.inertia)) {
    const [x, y, z, xy = 0, xz = 0, yz = 0] = body.inertia;
    return { mass: body.mass, com, inertia: [x, xy, xz, xy, y, yz, xz, yz, z], estimated: false };
  }
  const I = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  {
    // the same bars the clearance check uses, so the estimate does not jump when a point moves a little
    const bars = partBars(model, body.id);
    const total = bars.reduce((sum, [p, q]) => sum + Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]), 0);
    if (total > 0) {
      for (const [p, q] of bars) {
        const L = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
        const m = (body.mass * L) / total;
        // a thin bar: m L^2 / 12 about its own centre, square to its length, plus the shift to the centre of mass
        const u: Vec3 = [(q[0] - p[0]) / L, (q[1] - p[1]) / L, (q[2] - p[2]) / L];
        const d: Vec3 = [(p[0] + q[0]) / 2 - com[0], (p[1] + q[1]) / 2 - com[1], (p[2] + q[2]) / 2 - com[2]];
        const d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        for (let i = 0; i < 3; i++) {
          for (let j = 0; j < 3; j++) {
            const eye = i === j ? 1 : 0;
            I[3 * i + j] += m * (((L * L) / 12) * (eye - u[i] * u[j]) + d2 * eye - d[i] * d[j]);
          }
        }
      }
    }
  }
  return { mass: body.mass, com, inertia: I.map((v) => v * 1e-6), estimated: true }; // kg·mm² -> kg·m²
}

/**
 * The load that stands for a part's inertia at one position: a force (N) and
 * a moment (N·mm) about the part's origin, in world axes.
 *
 * `before`, `here` and `after` are the part's poses at s - h, s and s + h;
 * `origin` is its origin in the drawn position. Speeds and accelerations
 * along the path come from these three poses (second-order differences).
 */
export function inertialLoad(
  props: MassProps,
  origin: Vec3,
  before: BodyPose,
  here: BodyPose,
  after: BodyPose,
  h: number,
  rate: number,
  accel: number,
): { force: Vec3; moment: Vec3 } {
  const local: Vec3 = [props.com[0] - origin[0], props.com[1] - origin[1], props.com[2] - origin[2]];
  const comAt = (pose: BodyPose): Vec3 => {
    const r = rotate(pose.R, 0, local);
    return [pose.p[0] + r[0], pose.p[1] + r[1], pose.p[2] + r[2]];
  };
  const c0 = comAt(before);
  const c1 = comAt(here);
  const c2 = comAt(after);
  // centre of mass: first and second derivative along the path, per driver unit
  const a: Vec3 = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const d1 = (c2[i] - c0[i]) / (2 * h);
    const d2 = (c2[i] - 2 * c1[i] + c0[i]) / (h * h);
    a[i] = d2 * rate * rate + d1 * accel; // mm/s²
  }
  // rotation: rate of turning per driver unit at the two half steps, and their mean and difference
  const w0 = rotationBetween(before.R, here.R);
  const w1 = rotationBetween(here.R, after.R);
  const omega: Vec3 = [0, 0, 0];
  const alpha: Vec3 = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const d1 = (w0[i] + w1[i]) / (2 * h);
    const d2 = (w1[i] - w0[i]) / (h * h);
    omega[i] = d1 * rate; // rad/s
    alpha[i] = d2 * rate * rate + d1 * accel; // rad/s²
  }
  // inertia in world axes here: R I R^T
  const R = here.R;
  const I = props.inertia;
  const RI = new Array<number>(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) RI[3 * i + j] = R[3 * i] * I[j] + R[3 * i + 1] * I[3 + j] + R[3 * i + 2] * I[6 + j];
  const Iw = new Array<number>(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Iw[3 * i + j] = RI[3 * i] * R[3 * j] + RI[3 * i + 1] * R[3 * j + 1] + RI[3 * i + 2] * R[3 * j + 2];
  const mul = (v: Vec3): Vec3 => [Iw[0] * v[0] + Iw[1] * v[1] + Iw[2] * v[2], Iw[3] * v[0] + Iw[4] * v[1] + Iw[5] * v[2], Iw[6] * v[0] + Iw[7] * v[1] + Iw[8] * v[2]];
  const Iomega = mul(omega);
  const Ialpha = mul(alpha);
  const gyro = cross(omega, Iomega);
  // force in N (kg·mm/s² / 1000); moment about the centre of mass in N·mm (kg·m²·rad/s² = N·m, x 1000)
  const force: Vec3 = [(-props.mass * a[0]) / 1000, (-props.mass * a[1]) / 1000, (-props.mass * a[2]) / 1000];
  const about: Vec3 = [-(Ialpha[0] + gyro[0]) * 1000, -(Ialpha[1] + gyro[1]) * 1000, -(Ialpha[2] + gyro[2]) * 1000];
  // moved to the part's origin
  const arm: Vec3 = [c1[0] - here.p[0], c1[1] - here.p[1], c1[2] - here.p[2]];
  const shift = cross(arm, force);
  return { force, moment: [about[0] + shift[0], about[1] + shift[1], about[2] + shift[2]] };
}

/** Poses of every moving part just before and just after a position: at s - h and s + h. */
export interface Neighbours {
  before: BodyPose[];
  after: BodyPose[];
  h: number; // in driver units
  /** The same at twice the distance (s - 2h and s + 2h), when those positions can be reached. */
  wide?: Neighbours;
}

/**
 * An estimate made from the neighbouring poses, with its leading error taken
 * out. Differences across s - h and s + h are off by a term in h squared; the
 * same estimate across twice the distance is off by four times as much, so
 * (4 near - wide) / 3 cancels it.
 */
export function refined(nb: Neighbours, estimate: (nb: Neighbours) => number): number {
  const near = estimate(nb);
  return nb.wide ? (4 * near - estimate(nb.wide)) / 3 : near;
}

/** The inertial load of part `i` from the neighbouring poses, refined in the same way. */
export function inertialLoadAt(
  props: MassProps,
  origin: Vec3,
  i: number,
  here: BodyPose,
  nb: Neighbours,
  rate: number,
  accel: number,
): { force: Vec3; moment: Vec3 } {
  const near = inertialLoad(props, origin, nb.before[i], here, nb.after[i], nb.h, rate, accel);
  if (!nb.wide) return near;
  const wide = inertialLoad(props, origin, nb.wide.before[i], here, nb.wide.after[i], nb.wide.h, rate, accel);
  const mix = (a: Vec3, b: Vec3): Vec3 => [(4 * a[0] - b[0]) / 3, (4 * a[1] - b[1]) / 3, (4 * a[2] - b[2]) / 3];
  return { force: mix(near.force, wide.force), moment: mix(near.moment, wide.moment) };
}

/** A usable friction entry: a coefficient above zero. */
export function frictionOf(f: Friction | undefined): { mu: number; radius: number } | null {
  if (!f || !(Number.isFinite(f.mu) && f.mu > 0)) return null;
  return { mu: f.mu, radius: Number.isFinite(f.radius) && (f.radius as number) > 0 ? (f.radius as number) : 0 };
}

interface Frame {
  bodyIds: string[];
  origins: Vec3[];
}

/** World position of a drawn-position point carried by a part, for the given poses. */
function carried(frame: Frame, poses: BodyPose[], body: string, pos: Vec3): Vec3 {
  if (body === GROUND) return pos;
  const i = frame.bodyIds.indexOf(body);
  if (i < 0) return pos;
  const o = frame.origins[i];
  const r = rotate(poses[i].R, 0, [pos[0] - o[0], pos[1] - o[1], pos[2] - o[2]]);
  return [poses[i].p[0] + r[0], poses[i].p[1] + r[1], poses[i].p[2] + r[2]];
}

/** Turn of a part between the two neighbouring poses, as a rotation vector (rad). Ground does not turn. */
function turn(frame: Frame, nb: Neighbours, body: string): Vec3 {
  const i = frame.bodyIds.indexOf(body);
  return body === GROUND || i < 0 ? [0, 0, 0] : rotationBetween(nb.before[i].R, nb.after[i].R);
}

/**
 * How far a slide has moved along its line in the given poses (mm): the gap between the joint
 * point as each of the two parts carries it, measured along the line as the first part carries it.
 * The line turns with the first part; measuring along it leaves that turning out.
 */
function slideAt(frame: Frame, poses: BodyPose[], j: Model['joints'][number], at: Vec3): number {
  const n = Math.hypot(j.axis[0], j.axis[1], j.axis[2]) || 1;
  const axis0: Vec3 = [j.axis[0] / n, j.axis[1] / n, j.axis[2] / n];
  const ia = frame.bodyIds.indexOf(j.bodyA);
  const axis = j.bodyA === GROUND || ia < 0 ? axis0 : rotate(poses[ia].R, 0, axis0);
  const pa = carried(frame, poses, j.bodyA, at);
  const pb = carried(frame, poses, j.bodyB, at);
  return (pb[0] - pa[0]) * axis[0] + (pb[1] - pa[1]) * axis[1] + (pb[2] - pa[2]) * axis[2];
}

/**
 * How fast an actuator's length (mm) or a motor's joint (rad for a hinge, mm
 * for a slide) changes per unit of the driver, from the neighbouring poses.
 * `key` is the effort's series key: 'link:<id>' or 'motor:<id>'.
 */
export function effortRate(model: Model, frame: Frame, nb: Neighbours, key: string): number {
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  const id = key.slice(key.indexOf(':') + 1);
  if (key.startsWith('link:')) {
    const l = model.links.find((x) => x.id === id);
    const a = l && pos.get(l.pointA);
    const b = l && pos.get(l.pointB);
    if (!l || !a || !b) return 0;
    const len = (poses: BodyPose[]) => {
      const pa = carried(frame, poses, l.bodyA, a);
      const pb = carried(frame, poses, l.bodyB, b);
      return Math.hypot(pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]);
    };
    return (len(nb.after) - len(nb.before)) / (2 * nb.h);
  }
  const j = model.joints.find((x) => x.id === id);
  const at = j && pos.get(j.point);
  if (!j || !at) return 0;
  const n = Math.hypot(j.axis[0], j.axis[1], j.axis[2]) || 1;
  // the axis as the first part carries it, at the middle position (the mean of the two neighbours is close enough for a direction)
  const ia = frame.bodyIds.indexOf(j.bodyA);
  const axis0: Vec3 = [j.axis[0] / n, j.axis[1] / n, j.axis[2] / n];
  const axis = j.bodyA === GROUND || ia < 0 ? axis0 : rotate(nb.after[ia].R, 0, axis0);
  if (j.type === 'prismatic') return (slideAt(frame, nb.after, j, at) - slideAt(frame, nb.before, j, at)) / (2 * nb.h);
  const wa = turn(frame, nb, j.bodyA);
  const wb = turn(frame, nb, j.bodyB);
  return ((wb[0] - wa[0]) * axis[0] + (wb[1] - wa[1]) * axis[1] + (wb[2] - wa[2]) * axis[2]) / (2 * nb.h);
}

/**
 * Work lost to dry friction per unit of the driver (N·mm per driver unit) at
 * one position: for every joint and rod end with friction, the coefficient
 * times the force it carries times how far its rubbing surfaces slide.
 *
 * The force carried is taken from the balance without friction, so this is a
 * first-order estimate: right for small coefficients, and it leaves out the
 * edge loads a joint carries when it also transmits a moment.
 */
export function frictionLoss(
  model: Model,
  frame: Frame,
  here: BodyPose[],
  nb: Neighbours,
  wrenches: Record<string, Wrench>,
  values: Record<string, number>,
): number {
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  const per = 1 / (2 * nb.h);
  let loss = 0;
  for (const j of model.joints) {
    const f = frictionOf(j.friction);
    const at = pos.get(j.point);
    const wr = wrenches[j.id];
    if (!f || !at || !wr || j.type === 'fixed') continue;
    const load = Math.hypot(wr.force[0], wr.force[1], wr.force[2]);
    // turning of the second part relative to the first, and sliding of its joint point relative to the first part's
    const wa = turn(frame, nb, j.bodyA);
    const wb = turn(frame, nb, j.bodyB);
    const turning = Math.hypot(wb[0] - wa[0], wb[1] - wa[1], wb[2] - wa[2]) * per; // rad per driver unit
    let sliding = 0;
    if (j.type === 'prismatic' || j.type === 'cylindrical') {
      // along the slide's own line: the line turning with its part is not sliding
      sliding = Math.abs(slideAt(frame, nb.after, j, at) - slideAt(frame, nb.before, j, at)) * per; // mm per driver unit
    }
    const rub = j.type === 'prismatic' ? sliding : Math.hypot(f.radius * turning, sliding);
    loss += f.mu * load * rub;
  }
  for (const l of model.links) {
    const f = frictionOf(l.friction);
    const a = pos.get(l.pointA);
    const b = pos.get(l.pointB);
    const force = values[`link:${l.id}`];
    if (!f || !a || !b || !Number.isFinite(force) || f.radius === 0) continue;
    // swing of the member's line between the neighbouring poses
    const dir = (poses: BodyPose[]): Vec3 => {
      const pa = carried(frame, poses, l.bodyA, a);
      const pb = carried(frame, poses, l.bodyB, b);
      const n = Math.hypot(pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]) || 1;
      return [(pb[0] - pa[0]) / n, (pb[1] - pa[1]) / n, (pb[2] - pa[2]) / n];
    };
    const u0 = dir(nb.before);
    const u1 = dir(nb.after);
    const u = dir(here);
    const swing = cross(u0, u1); // rotation vector of the line (small step), square to the line
    for (const body of [l.bodyA, l.bodyB]) {
      const w = turn(frame, nb, body);
      const rel: Vec3 = [swing[0] - w[0], swing[1] - w[1], swing[2] - w[2]];
      // turning of the part about the member's own line does not have to rub in a ball end
      const along = rel[0] * u[0] + rel[1] * u[1] + rel[2] * u[2];
      const across = Math.hypot(rel[0] - along * u[0], rel[1] - along * u[1], rel[2] - along * u[2]) * per;
      loss += f.mu * Math.abs(force) * f.radius * across;
    }
  }
  return loss;
}
