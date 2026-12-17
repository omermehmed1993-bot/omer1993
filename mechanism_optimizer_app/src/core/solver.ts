// Rigid-body kinematics and static force balance for a mechanism described
// by hardpoints, joints, two-force links and loads.
//
// Each moving body has a pose (p, R). A point fixed in the body at local
// offset s is at P = p + R s. Constraints are residuals Phi(pose) = 0; the
// position solve drives them to zero by damped Gauss-Newton, and the static
// balance finds multipliers lambda with  Q + J^T lambda = 0,  where Q are the
// applied loads and J is the constraint Jacobian. The multiplier of an
// actuator's constraint is the force (or torque) it has to supply.

import {
  GROUND,
  type Analysis,
  type BodyPose,
  type Issue,
  type Joint,
  type Model,
  type SeriesInfo,
  type StepResult,
  type SweepResult,
  type Vec3,
  type Wrench,
} from './types';
import {
  add,
  applyRotation,
  choleskyFactor,
  choleskySubst,
  cross,
  dot,
  expMap,
  matrixRank,
  rankByElimination,
  norm,
  normalize,
  perpBasis,
  rotate,
  scale,
  sub,
  wrapAngle,
} from './math';

type PrimType = 'P3' | 'PA' | 'DD' | 'DIST' | 'ANG';

interface Prim {
  type: PrimType;
  a: number; // body index, -1 = ground
  b: number;
  sa: Vec3; // point on A (local)
  sb: Vec3; // point on B (local)
  ua: Vec3; // direction fixed in A (local)
  vb: Vec3; // direction fixed in B (local)
  refA: Vec3; // angle reference in A (local)
  refB: Vec3; // angle reference in B (local)
  target: number;
  rows: number;
  tag: string; // 'joint:<id>' | 'link:<id>' | 'motor:<id>' | 'drive'
}

interface LoadC {
  body: number;
  s: Vec3;
  force: Vec3;
  follow: boolean;
}

interface Measure {
  key: string;
  prim: Prim; // ANG, PA or DIST primitive used only to read a value
  kind: 'angle' | 'travel' | 'length';
}

interface State {
  p: Float64Array;
  R: Float64Array;
}

export interface Compiled {
  model: Model;
  nb: number;
  n: number; // unknowns = 6 per moving body
  bodyIds: string[];
  origins: Vec3[];
  Lc: number; // characteristic length, used to balance length and angle terms
  passive: Prim[]; // joints and rods
  effort: Prim[]; // one per actuator or motor
  drive: Prim | null; // driver constraint when the driver is not itself an actuator
  driveEffort: Prim | null; // driver constraint when the driver is an actuator or motor
  driveScale: number; // user units -> internal units
  driveBase: number;
  loads: LoadC[];
  measures: Measure[];
  series: SeriesInfo[];
  driverLabel: string;
  driverUnit: string;
}

const ZERO: Vec3 = [0, 0, 0];
const DEG = Math.PI / 180;

/** Point ids attached to each body (through joints, links, loads and centres of mass). */
export function bodyPoints(model: Model): Map<string, string[]> {
  const map = new Map<string, Set<string>>();
  for (const b of model.bodies) map.set(b.id, new Set());
  const put = (body: string, point: string) => map.get(body)?.add(point);
  for (const j of model.joints) {
    put(j.bodyA, j.point);
    put(j.bodyB, j.point);
  }
  for (const l of model.links) {
    put(l.bodyA, l.pointA);
    put(l.bodyB, l.pointB);
  }
  for (const l of model.loads) put(l.body, l.point);
  for (const b of model.bodies) if (b.com) put(b.id, b.com);
  const out = new Map<string, string[]>();
  for (const [k, v] of map) out.set(k, [...v]);
  return out;
}

export function validateModel(model: Model): Issue[] {
  const issues: Issue[] = [];
  const err = (message: string) => issues.push({ level: 'error', message });
  const warn = (message: string) => issues.push({ level: 'warning', message });
  const points = new Map(model.points.map((p) => [p.id, p]));
  const bodies = new Map(model.bodies.map((b) => [b.id, b]));
  if (!bodies.has(GROUND)) err('The model has no fixed body.');
  // Every id must be unique: results are stored by id.
  const repeated = (kind: string, items: { id: string; name: string }[]) => {
    const seen = new Map<string, string>();
    for (const it of items) {
      const first = seen.get(it.id);
      if (first !== undefined) err(`${kind} "${it.name}" and "${first}" have the same internal id "${it.id}". Remove one of them and add it again.`);
      else seen.set(it.id, it.name);
    }
  };
  repeated('Points', model.points);
  repeated('Bodies', model.bodies);
  repeated('Joints, rods or actuators', [...model.joints, ...model.links]);
  repeated('Loads', model.loads);
  for (const p of model.points) {
    if (!p.pos.every((v) => Number.isFinite(v))) err(`Point "${p.name}" has a coordinate that is not a number.`);
  }
  for (const j of model.joints) {
    if (!bodies.has(j.bodyA) || !bodies.has(j.bodyB)) err(`Joint "${j.name}" refers to a body that does not exist. Choose the two bodies it connects.`);
    else if (j.bodyA === j.bodyB) err(`Joint "${j.name}" connects a body to itself. Choose two different bodies.`);
    if (!points.has(j.point)) err(`Joint "${j.name}" refers to a point that does not exist. Choose its point.`);
    if (j.type !== 'spherical' && j.type !== 'fixed' && !(norm(j.axis) > 1e-9)) {
      err(`Joint "${j.name}" needs an axis that is not zero.`);
    }
    if (j.motor && j.type !== 'revolute' && j.type !== 'prismatic') {
      warn(`Joint "${j.name}": only revolute and prismatic joints can be motors; the motor is ignored.`);
    }
  }
  for (const l of model.links) {
    const pa = points.get(l.pointA);
    const pb = points.get(l.pointB);
    const what = l.kind === 'rod' ? 'Rod' : 'Actuator';
    if (!bodies.has(l.bodyA) || !bodies.has(l.bodyB)) err(`${what} "${l.name}" refers to a body that does not exist. Choose a body for each end.`);
    else if (l.bodyA === l.bodyB) err(`${what} "${l.name}" has both ends on the same body. Put its ends on two different bodies.`);
    if (!pa || !pb) err(`${what} "${l.name}" refers to a point that does not exist. Choose a point for each end.`);
    else if (!(norm(sub(pa.pos, pb.pos)) > 1e-9)) err(`${what} "${l.name}" has zero length. Give its two ends different points.`);
  }
  for (const l of model.loads) {
    if (!bodies.has(l.body)) err(`Load "${l.name}" refers to a body that does not exist.`);
    else if (l.body === GROUND) warn(`Load "${l.name}" acts on the fixed body and has no effect.`);
    if (!points.has(l.point)) err(`Load "${l.name}" refers to a point that does not exist.`);
    if (!l.force.every((v) => Number.isFinite(v))) err(`Load "${l.name}" has a force that is not a number.`);
  }
  const attached = bodyPoints(model);
  const noCom: string[] = [];
  for (const b of model.bodies) {
    if (b.id === GROUND) continue;
    if (b.com && !points.has(b.com)) err(`Body "${b.name}" has a centre of mass point that does not exist.`);
    if (!(b.mass >= 0)) err(`Body "${b.name}" has a mass that is not valid.`);
    const used =
      model.joints.some((j) => j.bodyA === b.id || j.bodyB === b.id) ||
      model.links.some((l) => l.bodyA === b.id || l.bodyB === b.id);
    if (!used) warn(`Body "${b.name}" is not connected to anything.`);
    if (b.mass > 0 && !b.com && (attached.get(b.id)?.length ?? 0) > 0) noCom.push(b.name);
  }
  if (noCom.length === 1) warn(`Body "${noCom[0]}" has mass but no centre of mass point; the middle of its points is used.`);
  else if (noCom.length > 1) {
    warn(`${noCom.length} bodies have mass but no centre of mass point (${noCom.slice(0, 4).map((n) => `"${n}"`).join(', ')}${noCom.length > 4 ? ' and others' : ''}); the middle of each body's points is used.`);
  }
  // Axes that are meant to be parallel but differ in a late digit lock a loop of hinges.
  const axial = model.joints.filter((j) => j.type !== 'spherical' && j.type !== 'fixed' && norm(j.axis) > 1e-9);
  const skew: string[] = [];
  for (let i = 0; i < axial.length && skew.length < 3; i++) {
    for (let k = i + 1; k < axial.length && skew.length < 3; k++) {
      const angle = norm(cross(normalize(axial[i].axis), normalize(axial[k].axis))); // sine of the angle between them
      if (angle > 1e-12 && angle < 2e-3) skew.push(`"${axial[i].name}" and "${axial[k].name}" (${(Math.asin(angle) / DEG).toPrecision(2)} deg apart)`);
    }
  }
  if (skew.length > 0) {
    warn(`The axes of ${skew.join('; ')} are almost, but not exactly, parallel. If they are meant to be parallel, type the same axis for both: a closed chain of hinges whose axes differ even slightly cannot move.`);
  }
  const d = model.sweep.driver;
  if (d.kind === 'joint') {
    const j = model.joints.find((x) => x.id === d.id);
    if (!j) err('Choose which joint or actuator to move through its range.');
    else if (j.type !== 'revolute' && j.type !== 'prismatic') {
      err(`Joint "${j.name}" cannot be the driver: only revolute and prismatic joints can.`);
    }
  } else {
    const l = model.links.find((x) => x.id === d.id);
    if (!l) err('Choose which joint or actuator to move through its range.');
    else if (l.kind !== 'actuator') err(`"${l.name}" is a fixed-length rod and cannot be moved through a range. Make it an actuator or move something else.`);
  }
  if (!(model.sweep.steps >= 1) || !Number.isFinite(model.sweep.from) || !Number.isFinite(model.sweep.to)) {
    err('The range of motion needs a start, an end and at least one step.');
  }
  return issues;
}

function blankPrim(type: PrimType, rows: number, a: number, b: number, tag: string): Prim {
  return { type, a, b, sa: ZERO, sb: ZERO, ua: ZERO, vb: ZERO, refA: ZERO, refB: ZERO, target: 0, rows, tag };
}

/** Builds the constraint set. Call validateModel first; this assumes no errors. */
export function compile(model: Model): Compiled {
  const moving = model.bodies.filter((b) => b.id !== GROUND);
  const bodyIds = moving.map((b) => b.id);
  const index = new Map<string, number>([[GROUND, -1]]);
  bodyIds.forEach((id, i) => index.set(id, i));
  const pts = new Map(model.points.map((p) => [p.id, p.pos]));
  const P = (id: string): Vec3 => pts.get(id) as Vec3;

  const attached = bodyPoints(model);
  const origins: Vec3[] = moving.map((b) => {
    const ids = attached.get(b.id) ?? [];
    if (ids.length === 0) return [0, 0, 0];
    let c: Vec3 = [0, 0, 0];
    for (const id of ids) c = add(c, P(id));
    return scale(c, 1 / ids.length);
  });
  const local = (body: number, world: Vec3): Vec3 => (body < 0 ? world : sub(world, origins[body]));

  // Characteristic length: the size of the hardpoint cloud.
  let lo: Vec3 = [Infinity, Infinity, Infinity];
  let hi: Vec3 = [-Infinity, -Infinity, -Infinity];
  // Only points that something is attached to count: a stray reference point far away must not
  // change the scaling or the step size.
  const inUse = new Set<string>();
  for (const ids of attached.values()) for (const id of ids) inUse.add(id);
  for (const id of inUse) {
    const pos = pts.get(id);
    if (!pos) continue;
    lo = [Math.min(lo[0], pos[0]), Math.min(lo[1], pos[1]), Math.min(lo[2], pos[2])];
    hi = [Math.max(hi[0], pos[0]), Math.max(hi[1], pos[1]), Math.max(hi[2], pos[2])];
  }
  const Lc = Number.isFinite(lo[0]) ? Math.max(1, norm(sub(hi, lo))) : 1;

  const passive: Prim[] = [];
  const effort: Prim[] = [];
  const measures: Measure[] = [];
  const series: SeriesInfo[] = [];

  const jointCoordPrim = (j: Joint, tag: string): Prim => {
    const a = index.get(j.bodyA) as number;
    const b = index.get(j.bodyB) as number;
    const axis = normalize(j.axis);
    const [bx] = perpBasis(axis);
    const p0 = P(j.point);
    if (j.type === 'revolute') {
      const prim = blankPrim('ANG', 1, a, b, tag);
      prim.ua = axis;
      prim.refA = bx;
      prim.refB = bx;
      return prim;
    }
    const prim = blankPrim('PA', 1, a, b, tag);
    prim.sa = local(a, p0);
    prim.sb = local(b, p0);
    prim.ua = axis;
    return prim;
  };

  for (const j of model.joints) {
    const a = index.get(j.bodyA) as number;
    const b = index.get(j.bodyB) as number;
    const tag = `joint:${j.id}`;
    const p0 = P(j.point);
    const axis = j.type === 'spherical' || j.type === 'fixed' ? ([0, 0, 1] as Vec3) : normalize(j.axis);
    const [bx, cx] = perpBasis(axis);
    const pointPrim = (): Prim => {
      const prim = blankPrim('P3', 3, a, b, tag);
      prim.sa = local(a, p0);
      prim.sb = local(b, p0);
      return prim;
    };
    const onAxis = (u: Vec3): Prim => {
      const prim = blankPrim('PA', 1, a, b, tag);
      prim.sa = local(a, p0);
      prim.sb = local(b, p0);
      prim.ua = u;
      return prim;
    };
    const perp = (u: Vec3, v: Vec3): Prim => {
      const prim = blankPrim('DD', 1, a, b, tag);
      prim.ua = u;
      prim.vb = v;
      return prim;
    };
    switch (j.type) {
      case 'spherical':
        passive.push(pointPrim());
        break;
      case 'revolute':
        passive.push(pointPrim(), perp(axis, bx), perp(axis, cx));
        break;
      case 'fixed':
        passive.push(pointPrim(), perp(axis, bx), perp(axis, cx), perp(bx, cx));
        break;
      case 'cylindrical':
        passive.push(onAxis(bx), onAxis(cx), perp(axis, bx), perp(axis, cx));
        break;
      case 'prismatic':
        passive.push(onAxis(bx), onAxis(cx), perp(axis, bx), perp(axis, cx), perp(bx, cx));
        break;
    }
    series.push({ key: `reaction:${j.id}`, label: `${j.name} reaction force`, unit: 'N', group: 'reaction' });
    if (j.type !== 'spherical') {
      series.push({ key: `moment:${j.id}`, label: `${j.name} reaction moment`, unit: 'N·m', group: 'reaction' });
    }
    if (j.type === 'revolute' || j.type === 'prismatic') {
      const rev = j.type === 'revolute';
      measures.push({ key: `coord:${j.id}`, prim: jointCoordPrim(j, ''), kind: rev ? 'angle' : 'travel' });
      series.push({
        key: `coord:${j.id}`,
        label: rev ? `${j.name} angle` : `${j.name} travel`,
        unit: rev ? 'deg' : 'mm',
        group: 'geometry',
      });
      if (j.motor) {
        effort.push(jointCoordPrim(j, `motor:${j.id}`));
        series.push({
          key: `motor:${j.id}`,
          label: rev ? `${j.name} motor torque` : `${j.name} motor force`,
          unit: rev ? 'N·m' : 'N',
          group: 'effort',
        });
      }
    }
  }

  for (const l of model.links) {
    const a = index.get(l.bodyA) as number;
    const b = index.get(l.bodyB) as number;
    const prim = blankPrim('DIST', 1, a, b, `link:${l.id}`);
    prim.sa = local(a, P(l.pointA));
    prim.sb = local(b, P(l.pointB));
    prim.target = norm(sub(P(l.pointB), P(l.pointA)));
    if (l.kind === 'actuator') effort.push(prim);
    else passive.push(prim);
    measures.push({ key: `length:${l.id}`, prim, kind: 'length' });
    series.push({
      key: `link:${l.id}`,
      label: `${l.name} force`,
      unit: 'N',
      group: l.kind === 'actuator' ? 'effort' : 'member',
    });
    if (l.kind === 'actuator') {
      series.push({ key: `length:${l.id}`, label: `${l.name} length`, unit: 'mm', group: 'geometry' });
    }
  }
  // Show efforts first, then members, reactions and geometry.
  const order = { effort: 0, member: 1, reaction: 2, geometry: 3 };
  series.sort((x, y) => order[x.group] - order[y.group]);

  // Driver.
  let drive: Prim | null = null;
  let driveEffort: Prim | null = null;
  let driveScale = 1;
  let driveBase = 0;
  let driverLabel = '';
  let driverUnit = '';
  const d = model.sweep.driver;
  if (d.kind === 'link') {
    const l = model.links.find((x) => x.id === d.id);
    driveEffort = effort.find((e) => e.tag === `link:${d.id}`) ?? null;
    driveBase = driveEffort?.target ?? 0;
    driverLabel = `${l?.name ?? ''} extension`;
    driverUnit = 'mm';
  } else {
    const j = model.joints.find((x) => x.id === d.id);
    if (j) {
      const rev = j.type === 'revolute';
      driveScale = rev ? DEG : 1;
      driverLabel = rev ? `${j.name} angle` : `${j.name} travel`;
      driverUnit = rev ? 'deg' : 'mm';
      driveEffort = effort.find((e) => e.tag === `motor:${j.id}`) ?? null;
      if (!driveEffort) drive = jointCoordPrim(j, 'drive');
    }
  }

  // Loads, including weight.
  const loads: LoadC[] = [];
  for (const l of model.loads) {
    const body = index.get(l.body) as number;
    if (body < 0) continue;
    loads.push({ body, s: local(body, P(l.point)), force: l.force, follow: !!l.follow });
  }
  moving.forEach((b, i) => {
    if (b.mass > 0 && norm(model.gravity) > 0) {
      const s = b.com ? local(i, P(b.com)) : ([0, 0, 0] as Vec3);
      loads.push({ body: i, s, force: scale(model.gravity, b.mass), follow: false });
    }
  });

  return {
    model,
    nb: moving.length,
    n: 6 * moving.length,
    bodyIds,
    origins,
    Lc,
    passive,
    effort,
    drive,
    driveEffort,
    driveScale,
    driveBase,
    loads,
    measures,
    series,
    driverLabel,
    driverUnit,
  };
}

function newState(c: Compiled): State {
  const p = new Float64Array(3 * c.nb);
  const R = new Float64Array(9 * c.nb);
  for (let i = 0; i < c.nb; i++) {
    p[3 * i] = c.origins[i][0];
    p[3 * i + 1] = c.origins[i][1];
    p[3 * i + 2] = c.origins[i][2];
    R[9 * i] = 1;
    R[9 * i + 4] = 1;
    R[9 * i + 8] = 1;
  }
  return { p, R };
}

const lever = (st: State, body: number, s: Vec3): Vec3 => (body < 0 ? ZERO : rotate(st.R, 9 * body, s));
const position = (st: State, body: number, s: Vec3, r: Vec3): Vec3 =>
  body < 0 ? s : [st.p[3 * body] + r[0], st.p[3 * body + 1] + r[1], st.p[3 * body + 2] + r[2]];
const direction = (st: State, body: number, u: Vec3): Vec3 => (body < 0 ? u : rotate(st.R, 9 * body, u));

/** Current value of an angle primitive (rad). */
function primAngle(st: State, prim: Prim): number {
  const a = direction(st, prim.a, prim.ua);
  const bA = direction(st, prim.a, prim.refA);
  const bB = direction(st, prim.b, prim.refB);
  return Math.atan2(dot(a, cross(bA, bB)), dot(bA, bB));
}

const totalRows = (prims: Prim[]): number => prims.reduce((s, p) => s + p.rows, 0);

/**
 * Residuals and Jacobian of a constraint list. J is m x n row-major and must
 * be zero on entry (pass null to skip it). Rotation columns are divided by Lc
 * and rotation rows multiplied by Lc, so all entries are comparable in size.
 */
function evalPrims(c: Compiled, prims: Prim[], st: State, Phi: Float64Array, J: Float64Array | null): void {
  const n = c.n;
  const Lc = c.Lc;
  let row = 0;
  const put = (r: number, body: number, sign: number, f: Vec3, t: Vec3) => {
    if (body < 0 || !J) return;
    const o = r * n + 6 * body;
    J[o] += sign * f[0];
    J[o + 1] += sign * f[1];
    J[o + 2] += sign * f[2];
    J[o + 3] += (sign * t[0]) / Lc;
    J[o + 4] += (sign * t[1]) / Lc;
    J[o + 5] += (sign * t[2]) / Lc;
  };
  for (const prim of prims) {
    const { a, b } = prim;
    switch (prim.type) {
      case 'P3': {
        const rA = lever(st, a, prim.sa);
        const rB = lever(st, b, prim.sb);
        const d = sub(position(st, b, prim.sb, rB), position(st, a, prim.sa, rA));
        for (let k = 0; k < 3; k++) {
          const e: Vec3 = [k === 0 ? 1 : 0, k === 1 ? 1 : 0, k === 2 ? 1 : 0];
          Phi[row + k] = d[k];
          put(row + k, b, 1, e, cross(rB, e));
          put(row + k, a, -1, e, cross(rA, e));
        }
        break;
      }
      case 'PA': {
        const rA = lever(st, a, prim.sa);
        const rB = lever(st, b, prim.sb);
        const d = sub(position(st, b, prim.sb, rB), position(st, a, prim.sa, rA));
        const u = direction(st, a, prim.ua);
        Phi[row] = dot(u, d) - prim.target;
        put(row, b, 1, u, cross(rB, u));
        put(row, a, 1, scale(u, -1), sub(cross(u, d), cross(rA, u)));
        break;
      }
      case 'DD': {
        const u = direction(st, a, prim.ua);
        const v = direction(st, b, prim.vb);
        Phi[row] = Lc * dot(u, v);
        put(row, a, Lc, ZERO, cross(u, v));
        put(row, b, Lc, ZERO, cross(v, u));
        break;
      }
      case 'DIST': {
        const rA = lever(st, a, prim.sa);
        const rB = lever(st, b, prim.sb);
        const d = sub(position(st, b, prim.sb, rB), position(st, a, prim.sa, rA));
        const len = norm(d);
        const dh: Vec3 = len > 1e-12 ? scale(d, 1 / len) : [1, 0, 0];
        Phi[row] = len - prim.target;
        put(row, b, 1, dh, cross(rB, dh));
        put(row, a, -1, dh, cross(rA, dh));
        break;
      }
      case 'ANG': {
        // angle = atan2(y, x) with y = ax . (bA x bB), x = bA . bB
        const ax = direction(st, a, prim.ua);
        const bA = direction(st, a, prim.refA);
        const bB = direction(st, b, prim.refB);
        const n = cross(bA, bB);
        const x = dot(bA, bB);
        const y = dot(ax, n);
        Phi[row] = Lc * wrapAngle(Math.atan2(y, x) - prim.target);
        const dyA = add(cross(ax, n), sub(scale(bB, dot(ax, bA)), scale(ax, x)));
        const dyB = sub(scale(ax, x), scale(bA, dot(ax, bB)));
        const k = Lc / (x * x + y * y || 1);
        put(row, a, k, ZERO, sub(scale(dyA, x), scale(n, y)));
        put(row, b, k, ZERO, add(scale(dyB, x), scale(n, y)));
        break;
      }
    }
    row += prim.rows;
  }
}

function jacobianRank(c: Compiled, prims: Prim[], st: State): number {
  const m = totalRows(prims);
  if (m === 0 || c.n === 0) return 0;
  const Phi = new Float64Array(m);
  const J = new Float64Array(m * c.n);
  evalPrims(c, prims, st, Phi, J);
  return rankByElimination(J, m, c.n);
}

const tagId = (prim: Prim): string => prim.tag.slice(prim.tag.indexOf(':') + 1);

/**
 * Freedoms of motion, and which actuators hold position during the sweep, at
 * the design configuration.
 *
 * The driver prescribes one motion. Every other actuator and motor holds its
 * position if it can; one whose position is already decided by the driver and
 * the ones held so far has to move with them instead (a "follower"): it still
 * carries force, but it does not constrain the motion.
 */
export function analyze(c: Compiled): { analysis: Analysis; kin: Prim[]; issue: Issue | null } {
  const st = newState(c);
  const rPassive = jacobianRank(c, c.passive, st);
  const rLocked = jacobianRank(c, [...c.passive, ...c.effort], st);
  const driver = c.drive ?? c.driveEffort;
  const followers: string[] = [];
  const alternatives: string[] = [];
  const shared: string[] = [];
  const idle: string[] = [];
  let issue: Issue | null = null;
  const kin: Prim[] = [...c.passive];
  let rKin = rPassive;
  if (driver) {
    kin.push(driver);
    rKin = jacobianRank(c, kin, st);
    if (rKin === rPassive) {
      issue = {
        level: 'error',
        message: `${c.driverLabel} cannot change in the drawn position: the joints and rods hold it fixed there. Either the mechanism is locked, or it is drawn exactly at a dead-centre position of this motion. Move a different joint or actuator, or draw the mechanism slightly away from that position.`,
      };
    }
  }
  if (!issue) {
    const held: Prim[] = [];
    const dependent: Prim[] = [];
    for (const e of c.effort) {
      if (e === driver) continue;
      const r = jacobianRank(c, [...kin, e], st);
      if (r > rKin) {
        kin.push(e);
        held.push(e);
        rKin = r;
      } else {
        dependent.push(e);
      }
    }
    // Why each remaining actuator cannot hold a position of its own.
    if (dependent.length > 0) {
      const still = [...c.passive, ...held];
      const rStill = jacobianRank(c, still, st);
      const moving: Prim[] = [];
      for (const e of dependent) {
        if (jacobianRank(c, [...c.passive, e], st) === rPassive) idle.push(tagId(e));
        else if (jacobianRank(c, [...still, e], st) === rStill) shared.push(tagId(e));
        else moving.push(e);
      }
      for (const e of moving) followers.push(tagId(e));
      // A follower was chosen by list order. Any held actuator that could take its place is named.
      if (moving.length > 0) {
        for (const h of held) {
          const others = kin.filter((x) => x !== h);
          if (moving.some((f) => jacobianRank(c, [...others, f], st) === rKin)) alternatives.push(tagId(h));
        }
      }
    }
  }
  return {
    analysis: {
      dof: c.n - rPassive,
      dofLocked: c.n - rLocked,
      redundant: totalRows(c.passive) - rPassive,
      followers,
      alternatives,
      shared,
      idle,
      free: c.n - rKin,
      repeatedActuators: c.effort.length - (rLocked - rPassive),
    },
    kin,
    issue,
  };
}

interface Work {
  m: number;
  Phi: Float64Array;
  Phi2: Float64Array;
  J: Float64Array;
  H: Float64Array;
  A: Float64Array;
  g: Float64Array;
  step: Float64Array;
  nz: Int32Array;
  trial: State;
}

function makeWork(c: Compiled, prims: Prim[]): Work {
  const m = totalRows(prims);
  return {
    m,
    Phi: new Float64Array(m),
    Phi2: new Float64Array(m),
    J: new Float64Array(m * c.n),
    H: new Float64Array(c.n * c.n),
    A: new Float64Array(c.n * c.n),
    g: new Float64Array(c.n),
    step: new Float64Array(c.n),
    nz: new Int32Array(c.n),
    trial: { p: new Float64Array(3 * c.nb), R: new Float64Array(9 * c.nb) },
  };
}

const sumSq = (v: Float64Array): number => {
  let s = 0;
  for (let i = 0; i < v.length; i++) s += v[i] * v[i];
  return s;
};
const maxAbs = (v: Float64Array): number => {
  let s = 0;
  for (let i = 0; i < v.length; i++) s = Math.max(s, Math.abs(v[i]));
  return s;
};

/** Moves the state so the constraints hold (Levenberg-Marquardt). Returns false if they cannot be met. */
function solvePose(c: Compiled, prims: Prim[], st: State, w: Work): boolean {
  const n = c.n;
  const m = w.m;
  if (n === 0) return true;
  const tol = 1e-12 * c.Lc; // joint errors add up along a chain of parts, so each one is solved tightly
  const loose = 1e-7 * c.Lc; // accepted when rounding stops further progress
  let mu = 1e-10;
  for (let iter = 0; iter < 80; iter++) {
    w.J.fill(0);
    evalPrims(c, prims, st, w.Phi, w.J);
    if (maxAbs(w.Phi) < tol) return true;
    const err = sumSq(w.Phi);
    // H = J^T J, g = J^T Phi
    w.H.fill(0);
    w.g.fill(0);
    // Each constraint row touches at most two bodies, so only its non-zero columns are combined.
    for (let r = 0; r < m; r++) {
      const o = r * n;
      const phi = w.Phi[r];
      let cnt = 0;
      for (let i = 0; i < n; i++) if (w.J[o + i] !== 0) w.nz[cnt++] = i;
      for (let x = 0; x < cnt; x++) {
        const i = w.nz[x];
        const ji = w.J[o + i];
        w.g[i] += ji * phi;
        for (let y = 0; y <= x; y++) w.H[i * n + w.nz[y]] += ji * w.J[o + w.nz[y]];
      }
    }
    let maxDiag = 0;
    for (let i = 0; i < n; i++) maxDiag = Math.max(maxDiag, w.H[i * n + i]);
    if (maxDiag === 0) return false;
    let accepted = false;
    while (mu < 1e8) {
      for (let i = 0; i < n; i++) {
        for (let k = 0; k <= i; k++) w.A[i * n + k] = w.H[i * n + k];
        w.A[i * n + i] += mu * maxDiag;
        w.step[i] = -w.g[i];
      }
      if (!choleskyFactor(w.A, n)) {
        mu *= 10;
        continue;
      }
      choleskySubst(w.A, w.step, n);
      // Keep each step to a moderate rotation and translation.
      let big = 0;
      for (let i = 0; i < c.nb; i++) {
        const o = 6 * i;
        big = Math.max(big, Math.hypot(w.step[o], w.step[o + 1], w.step[o + 2]) / (0.5 * c.Lc));
        big = Math.max(big, Math.hypot(w.step[o + 3], w.step[o + 4], w.step[o + 5]) / c.Lc / 0.4);
      }
      const k = big > 1 ? 1 / big : 1;
      w.trial.p.set(st.p);
      w.trial.R.set(st.R);
      for (let i = 0; i < c.nb; i++) {
        const o = 6 * i;
        w.trial.p[3 * i] += k * w.step[o];
        w.trial.p[3 * i + 1] += k * w.step[o + 1];
        w.trial.p[3 * i + 2] += k * w.step[o + 2];
        const rot: Vec3 = [(k * w.step[o + 3]) / c.Lc, (k * w.step[o + 4]) / c.Lc, (k * w.step[o + 5]) / c.Lc];
        applyRotation(w.trial.R, 9 * i, expMap(rot));
      }
      evalPrims(c, prims, w.trial, w.Phi2, null);
      if (sumSq(w.Phi2) < err) {
        st.p.set(w.trial.p);
        st.R.set(w.trial.R);
        mu = Math.max(mu / 4, 1e-10);
        accepted = true;
        break;
      }
      mu *= 10;
    }
    if (!accepted) return maxAbs(w.Phi) < loose;
  }
  evalPrims(c, prims, st, w.Phi, null);
  return maxAbs(w.Phi) < loose;
}

interface StaticsWork {
  m: number;
  Phi: Float64Array;
  J: Float64Array;
  A: Float64Array;
  A0: Float64Array;
  lam: Float64Array;
  rhs: Float64Array;
  Q: Float64Array;
  res: Float64Array;
  nzStart: Int32Array; // non-zero columns of each Jacobian row
  nzCol: Int32Array;
  lastLeft: number;
}

function makeStaticsWork(c: Compiled, prims: Prim[]): StaticsWork {
  const m = totalRows(prims);
  return {
    m,
    Phi: new Float64Array(m),
    J: new Float64Array(m * c.n),
    A: new Float64Array(m * m),
    A0: new Float64Array(m * m),
    lam: new Float64Array(m),
    rhs: new Float64Array(m),
    Q: new Float64Array(c.n),
    res: new Float64Array(c.n),
    nzStart: new Int32Array(m + 1),
    nzCol: new Int32Array(m * 12), // a constraint row touches two bodies at most
    lastLeft: Infinity,
  };
}

/**
 * Solves Q + J^T lambda = 0 for the constraint forces lambda, in the
 * least-squares sense, and returns whether the loads are balanced.
 *
 * The normal equations (J J^T) lambda = -J Q are singular when constraints
 * repeat each other, so a small shift is added and the solution is refined
 * until the balance is met. The shift is large enough that rounding errors
 * are not blown up along the repeated constraints.
 */
function solveStatics(c: Compiled, prims: Prim[], st: State, w: StaticsWork): boolean {
  const n = c.n;
  const m = w.m;
  w.Q.fill(0);
  for (const l of c.loads) {
    const F = l.follow ? rotate(st.R, 9 * l.body, l.force) : l.force;
    const r = rotate(st.R, 9 * l.body, l.s);
    const t = cross(r, F);
    const o = 6 * l.body;
    w.Q[o] += F[0];
    w.Q[o + 1] += F[1];
    w.Q[o + 2] += F[2];
    w.Q[o + 3] += t[0] / c.Lc;
    w.Q[o + 4] += t[1] / c.Lc;
    w.Q[o + 5] += t[2] / c.Lc;
  }
  w.lam.fill(0);
  const qMax = maxAbs(w.Q);
  if (qMax === 0) return true;
  if (m === 0) return false;
  w.J.fill(0);
  evalPrims(c, prims, st, w.Phi, w.J);
  let cnt = 0;
  for (let i = 0; i < m; i++) {
    w.nzStart[i] = cnt;
    for (let col = 0; col < n; col++) if (w.J[i * n + col] !== 0) w.nzCol[cnt++] = col;
  }
  w.nzStart[m] = cnt;
  let maxDiag = 0;
  for (let i = 0; i < m; i++) {
    for (let k = 0; k <= i; k++) {
      let s = 0;
      for (let x = w.nzStart[i]; x < w.nzStart[i + 1]; x++) s += w.J[i * n + w.nzCol[x]] * w.J[k * n + w.nzCol[x]];
      w.A0[i * m + k] = s;
    }
    maxDiag = Math.max(maxDiag, w.A0[i * m + i]);
  }
  if (maxDiag === 0) return false;
  let shift = 1e-9 * maxDiag;
  for (;;) {
    w.A.set(w.A0);
    for (let i = 0; i < m; i++) w.A[i * m + i] += shift;
    if (choleskyFactor(w.A, m)) break;
    shift *= 100;
    if (shift > maxDiag) return false;
  }
  w.res.set(w.Q);
  w.lastLeft = Infinity;
  for (let pass = 0; pass < 200; pass++) {
    for (let i = 0; i < m; i++) {
      let s = 0;
      for (let x = w.nzStart[i]; x < w.nzStart[i + 1]; x++) s += w.J[i * n + w.nzCol[x]] * w.res[w.nzCol[x]];
      w.rhs[i] = -s;
    }
    choleskySubst(w.A, w.rhs, m);
    for (let i = 0; i < m; i++) w.lam[i] += w.rhs[i];
    w.res.set(w.Q);
    for (let i = 0; i < m; i++) {
      const li = w.lam[i];
      if (li === 0) continue;
      for (let x = w.nzStart[i]; x < w.nzStart[i + 1]; x++) w.res[w.nzCol[x]] += w.J[i * n + w.nzCol[x]] * li;
    }
    const left = maxAbs(w.res);
    if (left <= 1e-11 * qMax) break;
    // A load on a free motion never balances: stop once the leftover has stopped shrinking.
    if (pass >= 3 && left > 0.999 * w.lastLeft) break;
    w.lastLeft = left;
  }
  return maxAbs(w.res) <= 1e-6 * qMax;
}

function readValues(
  c: Compiled,
  prims: Prim[],
  st: State,
  lam: Float64Array,
  out: Record<string, number>,
  wrenches: Record<string, Wrench>,
): void {
  const force = new Map<string, Vec3>();
  const moment = new Map<string, Vec3>();
  let row = 0;
  for (const prim of prims) {
    const colon = prim.tag.indexOf(':');
    const kind = prim.tag.slice(0, colon);
    const id = prim.tag.slice(colon + 1);
    if (kind === 'link') {
      out[`link:${id}`] = lam[row];
    } else if (kind === 'motor') {
      out[`motor:${id}`] = prim.type === 'ANG' ? (lam[row] * c.Lc) / 1000 : lam[row];
    } else if (kind === 'joint') {
      let F = force.get(id) ?? ZERO;
      let M = moment.get(id) ?? ZERO;
      if (prim.type === 'P3') F = add(F, [lam[row], lam[row + 1], lam[row + 2]]);
      else if (prim.type === 'PA') F = add(F, scale(direction(st, prim.a, prim.ua), lam[row]));
      else if (prim.type === 'DD') {
        const u = direction(st, prim.a, prim.ua);
        const v = direction(st, prim.b, prim.vb);
        M = add(M, scale(cross(v, u), lam[row] * c.Lc));
      }
      force.set(id, F);
      moment.set(id, M);
    }
    row += prim.rows;
  }
  for (const [id, F] of force) {
    const M = moment.get(id) ?? ZERO;
    out[`reaction:${id}`] = norm(F);
    out[`moment:${id}`] = norm(M) / 1000;
    wrenches[id] = { force: F, moment: M };
  }
}

/**
 * Reads joint angles, travels and link lengths into `out`. An angle is taken
 * as the turn closest to its previous value in `prev`, so it stays continuous.
 */
function readMeasures(
  c: Compiled,
  st: State,
  prev: Record<string, number>,
  out: Record<string, number>,
  anglesOnly: boolean,
): void {
  for (const ms of c.measures) {
    const prim = ms.prim;
    if (ms.kind === 'angle') {
      let deg = primAngle(st, prim) / DEG;
      const before = prev[ms.key];
      if (before !== undefined && Number.isFinite(before)) deg += 360 * Math.round((before - deg) / 360);
      out[ms.key] = deg;
    } else if (!anglesOnly) {
      const rA = lever(st, prim.a, prim.sa);
      const rB = lever(st, prim.b, prim.sb);
      const d = sub(position(st, prim.b, prim.sb, rB), position(st, prim.a, prim.sa, rA));
      out[ms.key] = ms.kind === 'length' ? norm(d) : dot(direction(st, prim.a, prim.ua), d);
    }
  }
}

function snapshot(c: Compiled, st: State): BodyPose[] {
  const poses: BodyPose[] = [];
  for (let i = 0; i < c.nb; i++) {
    poses.push({
      p: [st.p[3 * i], st.p[3 * i + 1], st.p[3 * i + 2]],
      R: Array.from(st.R.subarray(9 * i, 9 * i + 9)),
    });
  }
  return poses;
}

function emptyResult(issues: Issue[]): SweepResult {
  return {
    ok: false,
    issues,
    analysis: null,
    series: [],
    steps: [],
    bodyIds: [],
    origins: [],
    driverLabel: '',
    driverUnit: '',
  };
}

/** Moves the driver through its range and balances the loads at every step. */
export function runSweep(model: Model): SweepResult {
  const issues = validateModel(model);
  if (issues.some((i) => i.level === 'error')) return emptyResult(issues);
  const c = compile(model);
  const { analysis, kin, issue } = analyze(c);
  if (issue) issues.push(issue);
  const base: SweepResult = {
    ok: false,
    issues,
    analysis,
    series: c.series,
    steps: [],
    bodyIds: c.bodyIds,
    origins: c.origins,
    driverLabel: c.driverLabel,
    driverUnit: c.driverUnit,
  };
  if (issue) return base;

  const stat: Prim[] = [...c.passive, ...c.effort];
  const drivePrim = c.drive ?? c.driveEffort;
  const setDriver = (s: number) => {
    if (drivePrim) drivePrim.target = c.driveBase + s * c.driveScale;
  };

  const st = newState(c);
  const good = newState(c);
  const kw = makeWork(c, kin);
  const sw = makeStaticsWork(c, stat);

  const { from, to } = model.sweep;
  const steps = Math.max(1, Math.round(model.sweep.steps));
  const ds = (to - from) / steps;

  // The driver is never moved by more than a small stride at once, however
  // coarse the requested steps are, so the solution follows one continuous
  // motion and an angle step can never wrap around.
  const stride = c.driverUnit === 'deg' ? 5 : 0.02 * c.Lc;
  let at = 0; // driver value of the state held in `good`
  // Joint angles are followed through every small move, so they stay
  // continuous past half a turn (a crank at 300 deg reads 300, not -60).
  let angles: Record<string, number> = {};
  let anglesGood: Record<string, number> = {};
  const mid = newState(c); // last pose solved inside the current move
  const moveTo = (target: number): boolean => {
    const parts = Math.max(1, Math.ceil(Math.abs(target - at) / stride - 1e-9));
    const full = (target - at) / parts;
    let step = full;
    let pos = at;
    let anglesMid = anglesGood;
    mid.p.set(good.p);
    mid.R.set(good.R);
    while (Math.abs(target - pos) > 1e-12 * Math.max(1, Math.abs(target), Math.abs(at))) {
      const last = Math.abs(target - pos) <= Math.abs(step) * (1 + 1e-9);
      const next = last ? target : pos + step;
      setDriver(next);
      if (solvePose(c, kin, st, kw)) {
        readMeasures(c, st, angles, angles, true);
        pos = next;
        mid.p.set(st.p);
        mid.R.set(st.R);
        anglesMid = { ...angles };
        if (Math.abs(step) < Math.abs(full)) step *= 2; // back towards the normal stride
      } else {
        // Close to the end of its travel a mechanism moves a long way for a small change of the
        // driver, so the same target is approached in smaller moves before it is given up.
        st.p.set(mid.p);
        st.R.set(mid.R);
        angles = { ...anglesMid };
        step /= 2;
        if (Math.abs(step) < Math.abs(full) / 256) {
          st.p.set(good.p);
          st.R.set(good.R);
          angles = { ...anglesGood };
          return false;
        }
      }
    }
    good.p.set(st.p);
    good.R.set(st.R);
    anglesGood = { ...angles };
    at = target;
    return true;
  };

  // Two walks, both starting from the drawn position (driver = 0): one through
  // the positions above it and one through those below it, nearest first.
  // Once a position cannot be reached, the ones beyond it in that direction
  // cannot be reached by continuous motion either; the other direction is
  // unaffected.
  const design = newState(c);
  const order = Array.from({ length: steps + 1 }, (_, k) => k);
  const valueOf = (k: number) => from + ds * k;
  const up = order.filter((k) => valueOf(k) >= 0).sort((x, y) => valueOf(x) - valueOf(y));
  const down = order.filter((k) => valueOf(k) < 0).sort((x, y) => valueOf(y) - valueOf(x));
  const results: StepResult[] = new Array(steps + 1);
  for (const walk of [up, down]) {
    st.p.set(design.p);
    st.R.set(design.R);
    good.p.set(design.p);
    good.R.set(design.R);
    at = 0;
    angles = {};
    anglesGood = {};
    let alive = true;
    for (const k of walk) {
      const s = valueOf(k);
      const values: Record<string, number> = {};
      const wrenches: Record<string, Wrench> = {};
      if (alive) alive = moveTo(s);
      const ok = alive;
      let balanced = false;
      if (ok) {
        balanced = solveStatics(c, stat, st, sw);
        readValues(c, stat, st, sw.lam, values, wrenches);
        readMeasures(c, st, angles, values, false);
      } else {
        for (const info of c.series) values[info.key] = NaN;
      }
      results[k] = { s, ok, balanced, values, wrenches, poses: snapshot(c, good) };
    }
  }
  base.steps = results;
  setDriver(0);

  const reached = base.steps.filter((x) => x.ok).length;
  const plural = (count: number, one: string, many: string) => (count === 1 ? one : many);
  if (reached < base.steps.length) {
    issues.push({
      level: 'warning',
      message:
        reached === 0
          ? 'The mechanism cannot reach any position in the range of motion.'
          : `The mechanism reaches only ${reached} of ${base.steps.length} positions in the range of motion.`,
    });
  }
  if (base.steps.some((x) => x.ok && !x.balanced)) {
    issues.push({
      level: 'warning',
      message:
        'The loads are not held in every position: a part is free to move under load. Add an actuator, a motor or a joint that holds it.',
    });
  } else if (analysis.free > 0) {
    issues.push({
      level: 'warning',
      message: `${analysis.free} ${plural(analysis.free, 'freedom of motion is', 'freedoms of motion are')} not controlled by the moved joint or a held actuator, for example a ball-ended part turning about its own axis. No load acts on ${plural(analysis.free, 'it', 'them')}, so the forces are right, but the drawn position of those parts is one of several possible.`,
    });
  }
  if (analysis.redundant > 0) {
    issues.push({
      level: 'warning',
      message: `${analysis.redundant} ${plural(analysis.redundant, 'constraint repeats', 'constraints repeat')} what other joints already enforce. Actuator and motor efforts are not affected, but the split of reaction forces between the joints involved is one of several possible, so do not use those reactions as a goal or a limit.`,
    });
  }
  const nameOf = (id: string): string =>
    model.links.find((l) => l.id === id)?.name ?? model.joints.find((j) => j.id === id)?.name ?? id;
  const list = (ids: string[]): string => ids.map((id) => `"${nameOf(id)}"`).join(', ');
  if (analysis.followers.length > 0 && analysis.alternatives.length > 0) {
    issues.push({
      level: 'warning',
      message: `${list(analysis.followers)} ${plural(analysis.followers.length, 'is', 'are')} let go to follow the motion, while ${list(analysis.alternatives)} ${plural(analysis.alternatives.length, 'holds', 'hold')} position. The other way round is just as possible and gives a different motion; the one later in the list is let go. To hold a part still for certain, replace its actuator with a rod.`,
    });
  }
  if (analysis.idle.length > 0) {
    issues.push({
      level: 'warning',
      message: `${list(analysis.idle)} cannot change ${plural(analysis.idle.length, 'its', 'their')} length or angle: the joints already fix it, for example because the line of an actuator passes through the hinge it should turn. The force shown for ${plural(analysis.idle.length, 'it', 'them')} is not determined, and it changes the reactions shown for the joints around it.`,
    });
  }
  const sharing = analysis.repeatedActuators - analysis.idle.length;
  if (sharing > 0) {
    issues.push({
      level: 'warning',
      message: `${sharing} ${plural(sharing, 'actuator or motor acts', 'actuators or motors act')} on a motion that others already control. Their combined effect is right, but how the effort is shared between them is one of several possible splits.`,
    });
  }
  base.ok = reached === base.steps.length && base.steps.every((x) => x.balanced);
  return base;
}

/** World position, at a step of a sweep, of a design-configuration point carried by a body. */
export function pointAt(res: SweepResult, stepIndex: number, bodyId: string, designPos: Vec3): Vec3 {
  const i = res.bodyIds.indexOf(bodyId);
  if (i < 0 || !res.steps[stepIndex]) return designPos;
  const pose = res.steps[stepIndex].poses[i];
  return add(pose.p, rotate(pose.R, 0, sub(designPos, res.origins[i])));
}

// Exposed for tests: residuals and analytic Jacobian of the constraint set at
// the pose reached by applying the twist x0 to the design configuration. The
// residual also takes a further small twist dx, so the Jacobian can be checked
// by finite differences.
export function debugConstraints(model: Model): {
  n: number;
  m: number;
  residual: (x0: Float64Array, dx: Float64Array) => Float64Array;
  jacobian: (x0: Float64Array) => Float64Array;
} {
  const c = compile(model);
  const prims = [...c.passive, ...c.effort];
  if (c.drive) prims.push(c.drive);
  const m = totalRows(prims);
  const twist = (st: State, x: Float64Array) => {
    for (let i = 0; i < c.nb; i++) {
      st.p[3 * i] += x[6 * i];
      st.p[3 * i + 1] += x[6 * i + 1];
      st.p[3 * i + 2] += x[6 * i + 2];
      applyRotation(st.R, 9 * i, expMap([x[6 * i + 3] / c.Lc, x[6 * i + 4] / c.Lc, x[6 * i + 5] / c.Lc]));
    }
    return st;
  };
  return {
    n: c.n,
    m,
    residual: (x0, dx) => {
      const Phi = new Float64Array(m);
      evalPrims(c, prims, twist(twist(newState(c), x0), dx), Phi, null);
      return Phi;
    },
    jacobian: (x0) => {
      const Phi = new Float64Array(m);
      const J = new Float64Array(m * c.n);
      evalPrims(c, prims, twist(newState(c), x0), Phi, J);
      return J;
    },
  };
}

// Exposed for tests: the rank of the joint-and-rod constraints, and of all
// constraints with actuators held, by the fast routine and by singular values.
export function debugRanks(model: Model): { fast: number[]; reference: number[] } {
  const c = compile(model);
  const st = newState(c);
  const sets = [c.passive, [...c.passive, ...c.effort]];
  const fast: number[] = [];
  const reference: number[] = [];
  for (const prims of sets) {
    const m = totalRows(prims);
    const Phi = new Float64Array(m);
    const J = new Float64Array(m * c.n);
    evalPrims(c, prims, st, Phi, J);
    fast.push(rankByElimination(J, m, c.n));
    reference.push(matrixRank(J, m, c.n));
  }
  return { fast, reference };
}
