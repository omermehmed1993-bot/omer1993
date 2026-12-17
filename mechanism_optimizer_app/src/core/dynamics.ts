// Motion over time and the inertial loads that go with it. The sweep gives
// every part's pose as a function of the moved quantity s; with s(t) known,
// velocities and accelerations follow, and each part's mass and inertia give
// the force and moment needed to accelerate it (applied with opposite sign as
// a load, d'Alembert's principle).

import { cross, rotate } from './math';
import { partBars } from './clearance';
import type { Body, BodyPose, Model, Motion, Vec3 } from './types';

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

/** Mass properties of a part as the inertial loads need them. */
export interface MassProps {
  mass: number; // kg
  com: Vec3; // centre of mass in the drawn position, mm
  /** Inertia about the centre of mass in world axes at the drawn position, kg·m², row-major 3x3. */
  inertia: number[];
  estimated: boolean; // the inertia was worked out from the part's shape, not entered
}

/**
 * Mass, centre of mass and inertia of a part. An inertia that is not entered
 * is estimated by spreading the mass evenly along the part's bars (its own, or
 * one from its middle to each of its points; a single point when it has none), taken about the centre of mass.
 */
export function massProps(model: Model, body: Body): MassProps | null {
  if (!(body.mass > 0) || !body.com) return null;
  const pos = new Map(model.points.map((p) => [p.id, p.pos]));
  const com = pos.get(body.com);
  if (!com) return null;
  if (body.inertia && body.inertia.length === 3 && body.inertia.every((v) => Number.isFinite(v) && v >= 0)) {
    const [x, y, z] = body.inertia;
    return { mass: body.mass, com, inertia: [x, 0, 0, 0, y, 0, 0, 0, z], estimated: false };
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
