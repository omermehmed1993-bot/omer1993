// Rigid-body kinematics and static force balance for a mechanism described
// by hardpoints, joints, two-force links and loads.
//
// Each moving body has a pose (p, R). A point fixed in the body at local
// offset s is at P = p + R s. Constraints are residuals Phi(pose) = 0; the
// position solve drives them to zero by damped Gauss-Newton, and the static
// balance finds multipliers lambda with  Q + J^T lambda = 0,  where Q are the
// applied loads and J is the constraint Jacobian. The multiplier of an
// actuator's constraint is the force (or torque) it has to supply.

import { addClearance } from './clearance';
import { effortRate, frictionLoss, frictionOf, inertiaIsUsable, inertialLoadAt, massProps, rateAt, refined, rotationBetween, type MassProps, type Neighbours } from './dynamics';
import {
  GROUND,
  type Analysis,
  type BodyPose,
  type Issue,
  type Joint,
  type JointType,
  type Model,
  type SeriesInfo,
  type StepResult,
  type SweepResult,
  type TravelCheck,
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
  dependentRows,
  matrixRank,
  mulberry32,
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

const finite = (v: number | undefined): v is number => typeof v === 'number' && Number.isFinite(v);
const round2 = (v: number): string => String(Number(v.toFixed(2)));

/** The travel stops of a hinge or slide, if any are set. */
function travelStops(j: Joint): { min?: number; max?: number } | null {
  if (j.type !== 'revolute' && j.type !== 'prismatic') return null;
  const min = finite(j.limits?.min) ? j.limits?.min : undefined;
  const max = finite(j.limits?.max) ? j.limits?.max : undefined;
  return min === undefined && max === undefined ? null : { min, max };
}

/** The shortest and longest length of an actuator, if set. */
function lengthStops(l: Model['links'][number]): { min?: number; max?: number } | null {
  if (l.kind !== 'actuator') return null;
  const min = finite(l.minLength) ? l.minLength : undefined;
  const max = finite(l.maxLength) ? l.maxLength : undefined;
  return min === undefined && max === undefined ? null : { min, max };
}

/** The most steps a range of motion is worked out in. */
export const MAX_STEPS = 720;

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
  if (model.motion) {
    if (!(Number.isFinite(model.motion.time) && model.motion.time > 0)) err('The duration of the motion must be a number above zero. Enter the time in seconds, or switch the motion back to slow.');
    if (model.motion.profile !== 'constant' && model.motion.profile !== 'smooth') err('The motion needs a speed profile: constant speed, or starting and ending at rest.');
  }
  const badFriction = (f: Model['joints'][number]['friction']) =>
    f !== undefined && (!(Number.isFinite(f.mu) && f.mu >= 0) || (f.radius !== undefined && !(Number.isFinite(f.radius) && f.radius >= 0)));
  for (const j of model.joints) {
    if (!badFriction(j.friction) && frictionOf(j.friction) && j.type !== 'fixed' && j.friction!.mu > 0.5) warn(`Joint "${j.name}" has a friction coefficient above 0.5. The friction figures are a first estimate that suits coefficients up to about 0.2; with this one they are rough.`);
    if (badFriction(j.friction)) err(`Joint "${j.name}": the friction coefficient and the pin radius must be numbers of zero or more.`);
    else if (frictionOf(j.friction) && j.type !== 'prismatic' && j.type !== 'fixed' && !(frictionOf(j.friction)!.radius > 0)) {
      warn(
        j.type === 'cylindrical'
          ? `Joint "${j.name}" has a friction coefficient but no pin radius, so only the friction of its sliding is counted, not that of its turning. Enter the radius of its pin.`
          : `Joint "${j.name}" has a friction coefficient but no pin radius, so its friction is not counted. Enter the radius of its pin or ball.`,
      );
    }
  }
  for (const l of model.links) {
    if (!badFriction(l.friction) && frictionOf(l.friction) && l.friction!.mu > 0.5) warn(`"${l.name}" has a friction coefficient above 0.5. The friction figures are a first estimate that suits coefficients up to about 0.2; with this one they are rough.`);
    if (badFriction(l.friction)) err(`"${l.name}": the friction coefficient and the bearing radius must be numbers of zero or more.`);
    else if (frictionOf(l.friction) && !(frictionOf(l.friction)!.radius > 0)) {
      warn(`"${l.name}" has a friction coefficient but no bearing radius, so its friction is not counted. Enter the radius of its end bearings.`);
    }
  }
  for (const b of model.bodies) {
    if (b.inertia !== undefined && !inertiaIsUsable(b.inertia)) {
      err(`Part "${b.name}": the moments of inertia must be numbers of zero or more, and an off-diagonal entry cannot be larger than its two moments allow. Correct them, or clear them to use the estimate.`);
    }
  }
  const badRadius = (r: number | undefined) => r !== undefined && !(Number.isFinite(r) && r >= 0);
  for (const b of model.bodies) {
    if (b.id === GROUND && b.radius !== undefined && b.radius > 0) warn('Ground has a radius, but Ground is not checked for clearance. For a fixed obstacle, weld a part to Ground and give that part the radius.');
    if (badRadius(b.radius)) err(`Part "${b.name}" has a radius that is not a number of zero or more. Enter its bar radius in mm, or clear it.`);
    for (const id of b.shape ?? []) {
      if (!points.has(id)) err(`Part "${b.name}" has an outline point that does not exist. Remove it from the part's outline.`);
    }
    const bars: unknown = b.bars ?? [];
    if (!Array.isArray(bars)) err(`Part "${b.name}" has bars that are not a list. Remove them and add the bars again.`);
    else {
      for (const bar of bars as unknown[]) {
        if (!Array.isArray(bar) || bar.length !== 2) err(`Part "${b.name}" has a bar that is not a pair of points. Remove that bar.`);
        else if (!points.has(bar[0]) || !points.has(bar[1])) err(`Part "${b.name}" has a bar to a point that does not exist. Remove that bar.`);
      }
    }
  }
  for (const l of model.links) {
    if (badRadius(l.radius)) err(`"${l.name}" has a radius that is not a number of zero or more. Enter its radius in mm, or clear it.`);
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
    if (j.type !== 'revolute' && j.type !== 'prismatic' && (finite(j.limits?.min) || finite(j.limits?.max))) {
      warn(`Joint "${j.name}": travel stops work on hinges and slides only; the stops are ignored.`);
    }
    const stops = travelStops(j);
    if (stops) {
      if (stops.min !== undefined && stops.max !== undefined && stops.min > stops.max) {
        err(`Joint "${j.name}": the lower travel stop is above the upper one. Swap them.`);
      } else if ((stops.min !== undefined && stops.min > 0) || (stops.max !== undefined && stops.max < 0)) {
        warn(`Joint "${j.name}" is drawn outside its travel stops, which are measured from the drawn position.`);
      }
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
    const stops = lengthStops(l);
    if (stops && pa && pb) {
      const drawn = norm(sub(pa.pos, pb.pos));
      if (stops.min !== undefined && stops.max !== undefined && stops.min > stops.max) {
        err(`Actuator "${l.name}": its shortest length is above its longest one. Swap them.`);
      } else if (stops.min !== undefined && drawn < stops.min - 1e-9) {
        warn(`Actuator "${l.name}" is drawn ${round2(drawn)} mm long, shorter than its shortest length.`);
      } else if (stops.max !== undefined && drawn > stops.max + 1e-9) {
        warn(`Actuator "${l.name}" is drawn ${round2(drawn)} mm long, longer than its longest length.`);
      }
    }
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
  } else if (model.sweep.steps > MAX_STEPS) {
    err(`The range of motion can have at most ${MAX_STEPS} steps.`);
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
export function analyze(c: Compiled, st: State = newState(c)): { analysis: Analysis; kin: Prim[]; issue: Issue | null } {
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
        message: `${c.driverLabel} cannot change: the joints and rods hold it fixed, and no small movement of the mechanism frees it. Move a different joint or actuator, or remove the joint or rod that locks it.`,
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
  const redundant = totalRows(c.passive) - rPassive;
  const repeatedActuators = c.effort.length - (rLocked - rPassive);
  return {
    analysis: {
      dof: c.n - rPassive,
      dofLocked: c.n - rLocked,
      redundant,
      followers,
      alternatives,
      shared,
      idle,
      free: c.n - rKin,
      repeatedActuators,
      notUnique: redundant > 0 || repeatedActuators > 0 ? nonUnique(c, st) : [],
      deadCentre: null,
    },
    kin,
    issue,
  };
}

/**
 * The series whose values are one of several possible answers: forces of
 * constraints that can be written as a combination of other constraints. A
 * self-balanced set of forces can be added to them without disturbing the
 * balance of any part.
 */
function nonUnique(c: Compiled, st: State): string[] {
  const prims = [...c.passive, ...c.effort];
  const m = totalRows(prims);
  if (m === 0 || c.n === 0) return [];
  const Phi = new Float64Array(m);
  const J = new Float64Array(m * c.n);
  evalPrims(c, prims, st, Phi, J);
  const dependent = dependentRows(J, m, c.n);
  const keys = new Set<string>();
  let row = 0;
  for (const prim of prims) {
    let hit = false;
    for (let k = 0; k < prim.rows; k++) hit = hit || dependent[row + k];
    if (hit) {
      const colon = prim.tag.indexOf(':');
      const kind = prim.tag.slice(0, colon);
      const id = prim.tag.slice(colon + 1);
      if (kind === 'joint') keys.add(prim.type === 'DD' ? `moment:${id}` : `reaction:${id}`);
      else keys.add(`${kind}:${id}`);
    }
    row += prim.rows;
  }
  return c.series.map((x) => x.key).filter((key) => keys.has(key));
}

/** Current value of the quantity a driver primitive controls (rad or mm). */
function primValue(st: State, prim: Prim): number {
  if (prim.type === 'ANG') return primAngle(st, prim);
  const rA = lever(st, prim.a, prim.sa);
  const rB = lever(st, prim.b, prim.sb);
  const d = sub(position(st, prim.b, prim.sb, rB), position(st, prim.a, prim.sa, rA));
  return prim.type === 'DIST' ? norm(d) : dot(direction(st, prim.a, prim.ua), d);
}

interface Escape {
  state: State; // a pose just off the dead centre
  at: number; // driver value there, in user units
  analysis: Analysis;
  kin: Prim[];
  label: string; // which of the two ways out this is
}

/**
 * A mechanism drawn exactly at a dead centre of the driver (a crank and
 * connecting rod in line, an actuator fully stretched) cannot be started from
 * that pose: the driver does not change for any small movement. This moves
 * the mechanism a hair along a motion that the joints and the other actuators
 * leave free, where the driver does have a grip, and returns that pose.
 *
 * There are two such ways out, mirror images of each other (the crank going
 * one way round or the other). `fold` picks one: +1 is the one in which the
 * first joint or actuator that moves gets a larger value.
 */
function leaveDeadCentre(c: Compiled, fold: 1 | -1): Escape | null {
  const driver = c.drive ?? c.driveEffort;
  if (!driver || c.n === 0) return null;
  const others = c.effort.filter((e) => e !== driver);
  const design = newState(c);
  const size = 2e-3 * c.Lc;
  const rnd = mulberry32(20240607);
  const x = new Float64Array(c.n);
  for (let i = 0; i < c.n; i++) x[i] = rnd() - 0.5;
  const moved = (twist: Float64Array, k: number): State => {
    const st = newState(c);
    for (let i = 0; i < c.nb; i++) {
      const o = 6 * i;
      st.p[3 * i] += k * twist[o];
      st.p[3 * i + 1] += k * twist[o + 1];
      st.p[3 * i + 2] += k * twist[o + 2];
      applyRotation(st.R, 9 * i, expMap([(k * twist[o + 3]) / c.Lc, (k * twist[o + 4]) / c.Lc, (k * twist[o + 5]) / c.Lc]));
    }
    return st;
  };
  // Displacement of a nearby pose from the drawn one, as a twist per body (small rotations).
  const twistOf = (st: State): Float64Array => {
    const d = new Float64Array(c.n);
    for (let i = 0; i < c.nb; i++) {
      const o = 6 * i;
      const r = 9 * i;
      d[o] = st.p[3 * i] - design.p[3 * i];
      d[o + 1] = st.p[3 * i + 1] - design.p[3 * i + 1];
      d[o + 2] = st.p[3 * i + 2] - design.p[3 * i + 2];
      d[o + 3] = 0.5 * (st.R[r + 7] - st.R[r + 5]) * c.Lc;
      d[o + 4] = 0.5 * (st.R[r + 2] - st.R[r + 6]) * c.Lc;
      d[o + 5] = 0.5 * (st.R[r + 3] - st.R[r + 1]) * c.Lc;
    }
    return d;
  };
  const before: Record<string, number> = {};
  readMeasures(c, design, {}, before, false);
  const base = primValue(design, driver);
  const own = c.drive ? '' : driver.tag.replace('link:', 'length:').replace('motor:', 'coord:');
  const ownKey = c.model.sweep.driver.kind === 'joint' ? `coord:${c.model.sweep.driver.id}` : own;

  for (const release of [null, ...others]) {
    const held = [...c.passive, ...others.filter((e) => e !== release)];
    const w = makeWork(c, held);
    const first = moved(x, size / Math.sqrt(sumSq(x)));
    if (!solvePose(c, held, first, w)) continue;
    const d = twistOf(first);
    const nd = Math.sqrt(sumSq(d));
    if (nd < 1e-3 * size) continue; // nothing is free to move while these are held
    const attempt = (sign: number) => {
      const st = moved(d, (sign * size) / nd);
      if (!solvePose(c, held, st, w)) return null;
      // A motion that is only free to first order (a strut square to a slide) is pulled back to
      // the drawn pose when the joints are closed again: that is a locked mechanism, not a dead centre.
      if (Math.sqrt(sumSq(twistOf(st))) < 0.3 * size) return null;
      const found = analyze(c, st);
      if (found.issue) return null;
      const now = primValue(st, driver);
      const at = (driver.type === 'ANG' ? wrapAngle(now - base) : now - base) / c.driveScale;
      if (!(Math.abs(at) > 1e-12 * (c.driverUnit === 'deg' ? 1 : c.Lc))) return null;
      return { st, found, at };
    };
    let out = attempt(1);
    if (!out) continue;
    // Name the way out by the first joint or actuator that moves noticeably.
    const after: Record<string, number> = {};
    readMeasures(c, out.st, {}, after, false);
    const change = (ms: Measure) => (after[ms.key] - before[ms.key]) * (ms.kind === 'angle' ? DEG * c.Lc : 1);
    // Only quantities that are shown and that really move count (a rod length never does).
    const candidates = c.measures.filter((ms) => ms.key !== ownKey && c.series.some((info) => info.key === ms.key));
    const top = Math.max(0, ...candidates.map((ms) => Math.abs(change(ms))));
    const ref = top > 0.02 * size ? candidates.find((ms) => Math.abs(change(ms)) >= 0.2 * top) : undefined;
    let label = 'the first of the two';
    if (ref) {
      if (Math.sign(change(ref)) !== fold) {
        const other = attempt(-1);
        if (other) out = other;
      }
      const name = c.series.find((info) => info.key === ref.key)?.label ?? ref.key;
      label = `${name} ${fold > 0 ? 'increasing' : 'decreasing'}`;
    } else {
      // No hinge or slide to name the way out by: the two ways are told apart by the direction
      // in which the parts leave the drawn position.
      const reach = Math.max(...Array.from(d, Math.abs));
      const lead = d.findIndex((v) => Math.abs(v) >= 0.2 * reach);
      if (Math.sign(d[lead]) !== fold) {
        const other = attempt(-1);
        if (other) out = other;
      }
      if (fold < 0) label = 'the second of the two';
    }
    return { state: out.st, at: out.at, analysis: out.found.analysis, kin: out.found.kin, label };
  }
  return null;
}

/**
 * Joint changes that remove repeated constraints without changing how the
 * mechanism moves: a hinge that only repeats what others enforce can become a
 * ball joint or a turn-and-slide joint. Joints with a motor, with travel stops,
 * or that are moved through the range are left alone. `left` is how many
 * repeated constraints remain after the changes.
 */
export function suggestRelaxation(model: Model): { changes: { joint: string; type: JointType }[]; left: number } {
  const changes: { joint: string; type: JointType }[] = [];
  if (validateModel(model).some((i) => i.level === 'error')) return { changes, left: 0 };
  const used = new Set<string>();
  if (model.sweep.driver.kind === 'joint') used.add(model.sweep.driver.id);
  for (const crit of [model.optimization.objective, ...model.optimization.constraints]) {
    if (crit.metric.startsWith('coord:')) used.add(crit.metric.slice(6));
  }
  let current = model;
  let c = compile(current);
  let st = newState(c);
  let rPassive = jacobianRank(c, c.passive, st);
  const rLocked = jacobianRank(c, [...c.passive, ...c.effort], st);
  let left = totalRows(c.passive) - rPassive;
  for (let guard = 0; guard < 60 && left > 0; guard++) {
    const involved = new Set(nonUnique(c, st).filter((k) => k.startsWith('reaction:') || k.startsWith('moment:')).map((k) => k.slice(k.indexOf(':') + 1)));
    let changed = false;
    for (const j of [...current.joints].reverse()) {
      if (changed) break;
      if (!involved.has(j.id) || j.motor || used.has(j.id) || travelStops(j)) continue;
      const options: JointType[] = j.type === 'revolute' ? (left >= 2 ? ['spherical', 'cylindrical'] : ['cylindrical']) : j.type === 'prismatic' ? ['cylindrical'] : [];
      for (const type of options) {
        const next = { ...current, joints: current.joints.map((q) => (q.id === j.id ? { ...q, type } : q)) };
        const c2 = compile(next);
        const st2 = newState(c2);
        const r2 = jacobianRank(c2, c2.passive, st2);
        if (r2 !== rPassive) continue; // the mechanism would gain a freedom
        if (jacobianRank(c2, [...c2.passive, ...c2.effort], st2) !== rLocked) continue;
        const left2 = totalRows(c2.passive) - r2;
        if (left2 >= left) continue;
        const earlier = changes.find((x) => x.joint === j.id);
        if (earlier) earlier.type = type;
        else changes.push({ joint: j.id, type });
        current = next;
        c = c2;
        st = st2;
        rPassive = r2;
        left = left2;
        changed = true;
        break;
      }
    }
    if (!changed) break;
  }
  return { changes, left };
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
function solveStatics(c: Compiled, prims: Prim[], st: State, w: StaticsWork, extra: Float64Array | null = null): boolean {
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
  if (extra) for (let i = 0; i < n; i++) w.Q[i] += extra[i];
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
    travel: [],
    clearance: [],
  };
}

/** Moves the driver through its range and balances the loads at every step. */
export function runSweep(model: Model): SweepResult {
  const issues = validateModel(model);
  if (issues.some((i) => i.level === 'error')) return emptyResult(issues);
  const c = compile(model);
  let { analysis, kin, issue } = analyze(c);
  // Drawn exactly at a dead centre of the driver: start from a pose a hair off it instead.
  let escape: Escape | null = null;
  if (issue) {
    escape = leaveDeadCentre(c, model.sweep.fold === -1 ? -1 : 1);
    if (escape) {
      analysis = { ...escape.analysis, deadCentre: escape.label };
      kin = escape.kin;
      issue = null;
    }
  }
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
    travel: [],
    clearance: [],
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

  // Motion over time (inertial loads) and joint friction both need to know how the parts move
  // per unit of the driver. The poses just before and just after each position give that.
  const motion = model.motion && model.motion.time > 0 ? model.motion : null;
  const props: (MassProps | null)[] = c.bodyIds.map((id) => {
    const body = model.bodies.find((b) => b.id === id);
    return motion && body ? massProps(model, body, c.origins[c.bodyIds.indexOf(id)]) : null;
  });
  const frame = { bodyIds: c.bodyIds, origins: c.origins };
  const hasFriction = model.joints.some((j) => frictionOf(j.friction)) || model.links.some((l) => frictionOf(l.friction));
  let frictionNotUnique = false;
  // The actuators and motors that do the moving: the moved one itself, and those let go to follow it.
  const working: string[] = [];
  if (c.driveEffort) working.push(c.driveEffort.tag);
  for (const e of c.effort) if (e !== c.driveEffort && analysis.followers.includes(tagId(e))) working.push(e.tag);
  const worker = working.length === 1 ? c.series.find((x) => x.key === working[0]) ?? null : null;
  const perRad = (key: string) => (key.startsWith('motor:') && model.joints.find((j) => j.id === key.slice(6))?.type !== 'prismatic');
  if (motion) {
    c.series.push({ key: 'time', label: 'Time', unit: 's', group: 'geometry' });
    if (worker) {
      c.series.push({ key: `speed:${worker.key}`, label: worker.label.replace(/ (force|torque)$/, '') + ' speed', unit: perRad(worker.key) ? 'deg/s' : 'mm/s', group: 'geometry' });
      c.series.push({ key: `power:${worker.key}`, label: worker.label.replace(/ (force|torque)$/, '') + ' power', unit: 'W', group: 'effort' });
    }
  }
  if (hasFriction && worker) {
    c.series.push({ key: `friction:${worker.key}`, label: `${worker.label}, friction share`, unit: worker.unit, group: 'effort' });
    c.series.push({ key: `withfriction:${worker.key}`, label: `${worker.label} with joint friction`, unit: worker.unit, group: 'effort' });
    // Friction is worked out from the forces the joints carry. Where those are one of several
    // possible answers, so is the friction.
    const loose = new Set(analysis.notUnique);
    frictionNotUnique =
      model.joints.some((j) => j.type !== 'fixed' && frictionOf(j.friction) && loose.has(`reaction:${j.id}`)) ||
      model.links.some((l) => frictionOf(l.friction) && loose.has(`link:${l.id}`));
    if (frictionNotUnique) analysis.notUnique.push(`friction:${worker.key}`, `withfriction:${worker.key}`);
  }
  const needRates = !!motion || (hasFriction && !!worker);
  const extra = motion ? new Float64Array(c.n) : null;
  const hold = newState(c);
  let noRates = 0;
  /** Positions where the speeds and accelerations of the parts could be formed, but not reliably. */
  const rough: number[] = [];
  /** The pose at driver value `v`, solved from the pose held in `hold`; `st` is left as `hold`. */
  const poseAt = (v: number): BodyPose[] | null => {
    setDriver(v);
    const got = solvePose(c, kin, st, kw) ? snapshot(c, st) : null;
    st.p.set(hold.p);
    st.R.set(hold.R);
    return got;
  };
  /**
   * Poses at s - h and s + h around the pose in `st` (which is left as it was), and at twice that
   * distance where the mechanism can go there. Next to an end of travel the distance is made smaller.
   */
  const neighbours = (s: number): Neighbours | null => {
    hold.p.set(st.p);
    hold.R.set(st.R);
    const here = snapshot(c, st);
    let found: Neighbours | null = null;
    let sure = false;
    let h = c.driverUnit === 'deg' ? 0.5 : 1e-3 * c.Lc;
    // Close to an end of travel or a dead centre the parts move like the square root of the distance
    // to it, and differences across a distance that is not small against that distance are wrong.
    // The distance is halved until the estimate of the accelerations stops changing.
    for (let attempt = 0; attempt < 9 && !sure; attempt++, h /= 2) {
      const after = poseAt(s + h);
      const before = after && poseAt(s - h);
      if (!after || !before) continue;
      found = { before, after, h };
      const far = poseAt(s + 2 * h);
      const back = far && poseAt(s - 2 * h);
      if (far && back) {
        found.wide = { before: back, after: far, h: 2 * h };
        sure = settled(here, found);
      }
    }
    setDriver(s);
    if (found && !sure) rough.push(s);
    return found;
  };
  /**
   * Whether the differences across h and across 2h agree on how the parts accelerate: the part of
   * the estimate that their combination removes is under a thousandth of the estimate itself.
   */
  const settled = (here: BodyPose[], nb: Neighbours): boolean => {
    const wide = nb.wide;
    if (!wide) return false;
    const unit = c.driverUnit === 'deg' ? 180 / Math.PI : c.Lc; // a change of the driver over which the motion changes character
    let size = 0;
    let off = 0;
    for (let i = 0; i < here.length; i++) {
      for (let a = 0; a < 3; a++) {
        const p = here[i].p[a];
        const near = (nb.after[i].p[a] - 2 * p + nb.before[i].p[a]) / (nb.h * nb.h);
        const far = (wide.after[i].p[a] - 2 * p + wide.before[i].p[a]) / (wide.h * wide.h);
        const speed = Math.abs(nb.after[i].p[a] - nb.before[i].p[a]) / (2 * nb.h);
        size = Math.max(size, Math.abs(near), speed / unit);
        off = Math.max(off, Math.abs(near - far) / 3);
      }
      // turning, as a length at the size of the mechanism
      const w0 = rotationBetween(nb.before[i].R, here[i].R);
      const w1 = rotationBetween(here[i].R, nb.after[i].R);
      const W0 = rotationBetween(wide.before[i].R, here[i].R);
      const W1 = rotationBetween(here[i].R, wide.after[i].R);
      for (let a = 0; a < 3; a++) {
        const near = ((w1[a] - w0[a]) / (nb.h * nb.h)) * c.Lc;
        const far = ((W1[a] - W0[a]) / (wide.h * wide.h)) * c.Lc;
        const speed = (Math.abs(w0[a] + w1[a]) / (2 * nb.h)) * c.Lc;
        size = Math.max(size, Math.abs(near), speed / unit);
        off = Math.max(off, Math.abs(near - far) / 3);
      }
    }
    return off <= 1e-3 * size;
  };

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
  // Leaving a dead centre, the parts move like the square root of the driver's change, so the
  // driver is first moved in steps that grow in proportion to how far it has come.
  let ramp = false;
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
      let next = last ? target : pos + step;
      if (ramp && pos !== 0) {
        const cap = pos * (1 + 3 * Math.min(1, Math.abs(step / full)));
        if (Math.abs(next) > Math.abs(cap)) next = cap;
      }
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
  const results: StepResult[] = new Array(steps + 1);
  const record = (k: number, ok: boolean) => {
    const values: Record<string, number> = {};
    const wrenches: Record<string, Wrench> = {};
    let balanced = false;
    if (ok) {
      const s = valueOf(k);
      const nb = needRates ? neighbours(s) : null;
      if (needRates && !nb) noRates++;
      const here = snapshot(c, st);
      const pace = motion ? rateAt(motion, from, to, s) : null;
      if (extra) {
        extra.fill(0);
        if (nb && pace) {
          for (let i = 0; i < c.nb; i++) {
            const mp = props[i];
            if (!mp) continue;
            const load = inertialLoadAt(mp, c.origins[i], i, here[i], nb, pace.rate, pace.accel);
            for (let a = 0; a < 3; a++) {
              extra[6 * i + a] = load.force[a];
              extra[6 * i + 3 + a] = load.moment[a] / c.Lc;
            }
          }
        }
      }
      balanced = solveStatics(c, stat, st, sw, extra);
      if (balanced) {
        readValues(c, stat, st, sw.lam, values, wrenches);
        if (worker) {
          const own = nb ? refined(nb, (x) => effortRate(model, frame, x, worker.key)) : NaN; // mm or rad per driver unit
          const effort = values[worker.key];
          if (pace) {
            const speed = own * pace.rate; // mm/s or rad/s
            values[`speed:${worker.key}`] = perRad(worker.key) ? speed / DEG : speed;
            // force (N) x mm/s / 1000, or torque (N·m) x rad/s
            values[`power:${worker.key}`] = perRad(worker.key) ? effort * speed : (effort * speed) / 1000;
          }
          if (hasFriction) {
            // What friction takes per unit of the driver has to come from the working actuator: divided by
            // how far that actuator moves per unit of the driver it is a force (or torque). Friction acts
            // against the motion, so it adds to the effort moving one way and takes from it moving the
            // other way; the larger of the two is given, with the sign of the effort.
            const loss = nb ? refined(nb, (x) => frictionLoss(model, frame, here, x, wrenches, values)) : NaN; // N·mm per driver unit
            const share = Math.abs(own) > 1e-12 ? loss / Math.abs(own) / (perRad(worker.key) ? 1000 : 1) : NaN;
            values[`friction:${worker.key}`] = share;
            values[`withfriction:${worker.key}`] = (effort < 0 ? -1 : 1) * (Math.abs(effort) + share);
          }
        }
      } else {
        // Where the loads are not held there is no set of forces that balances them: any numbers
        // would be a best fit that is wrong for every part, so none are given.
        for (const info of c.series) if (info.group !== 'geometry') values[info.key] = NaN;
      }
      readMeasures(c, st, angles, values, false);
      if (pace) values.time = pace.t;
    } else {
      for (const info of c.series) values[info.key] = NaN;
    }
    results[k] = { s: valueOf(k), ok, balanced, past: [], values, wrenches, poses: snapshot(c, ok ? st : good) };
  };
  const walkFrom = (start: State, startAt: number, ks: number[]) => {
    st.p.set(start.p);
    st.R.set(start.R);
    good.p.set(start.p);
    good.R.set(start.R);
    at = startAt;
    angles = {};
    anglesGood = {};
    let alive = true;
    for (const k of ks) {
      if (alive) alive = moveTo(valueOf(k));
      record(k, alive);
    }
  };
  if (!escape) {
    walkFrom(design, 0, order.filter((k) => valueOf(k) >= 0).sort((x, y) => valueOf(x) - valueOf(y)));
    walkFrom(design, 0, order.filter((k) => valueOf(k) < 0).sort((x, y) => valueOf(y) - valueOf(x)));
  } else {
    // From a dead centre the driver can only go one way. The drawn position itself is known;
    // positions on the other side do not exist.
    const side = Math.sign(escape.at);
    const tiny = 1e-12 * Math.max(1, Math.abs(from), Math.abs(to));
    ramp = true;
    walkFrom(escape.state, escape.at, order.filter((k) => valueOf(k) * side > tiny).sort((x, y) => Math.abs(valueOf(x)) - Math.abs(valueOf(y))));
    ramp = false;
    st.p.set(design.p);
    st.R.set(design.R);
    good.p.set(design.p);
    good.R.set(design.R);
    angles = {};
    for (const k of order) {
      if (results[k]) continue;
      record(k, Math.abs(valueOf(k)) <= tiny);
    }
  }
  base.steps = results;
  setDriver(0);

  const reached = base.steps.filter((x) => x.ok).length;
  const plural = (count: number, one: string, many: string) => (count === 1 ? one : many);

  // Travel stops: the motion is not cut short at a stop, the positions beyond it are marked.
  const checkTravel = (key: string, min: number | undefined, max: number | undefined) => {
    const info = c.series.find((x) => x.key === key);
    if (!info) return;
    const item: TravelCheck = { key, label: info.label, unit: info.unit, min, max, low: NaN, high: NaN, excess: 0, count: 0 };
    const slack = 1e-9 * Math.max(1, Math.abs(min ?? 0), Math.abs(max ?? 0));
    let lowPast = false;
    let highPast = false;
    // two numbers that differ are never printed as the same number
    const both = (v: number, stop: number): [string, string] => {
      for (let digits = 2; digits < 9; digits++) {
        const a = Number(v.toFixed(digits));
        const b = Number(stop.toFixed(digits));
        if (a !== b) return [String(a), String(b)];
      }
      return [String(v), String(stop)];
    };
    for (const step of base.steps) {
      if (!step.ok) continue;
      const v = step.values[key];
      if (!Number.isFinite(v)) continue;
      item.low = Number.isFinite(item.low) ? Math.min(item.low, v) : v;
      item.high = Number.isFinite(item.high) ? Math.max(item.high, v) : v;
      const below = min !== undefined ? min - v : 0;
      const above = max !== undefined ? v - max : 0;
      const over = Math.max(below, above);
      if (over > slack) {
        step.past.push(key);
        item.count++;
        item.excess = Math.max(item.excess, over);
        if (below > slack) lowPast = true;
        if (above > slack) highPast = true;
      }
    }
    base.travel.push(item);
    if (item.count > 0) {
      const parts: string[] = [];
      if (min !== undefined && lowPast) {
        const [v, stop] = both(item.low, min);
        parts.push(`it goes down to ${v} ${info.unit} and the stop is at ${stop} ${info.unit}`);
      }
      if (max !== undefined && highPast) {
        const [v, stop] = both(item.high, max);
        parts.push(`it goes up to ${v} ${info.unit} and the stop is at ${stop} ${info.unit}`);
      }
      issues.push({
        level: 'warning',
        message: `${info.label} passes its travel stop at ${item.count} of ${reached} positions: ${parts.join('; ')}.`,
      });
    }
  };
  for (const j of model.joints) {
    const stops = travelStops(j);
    if (stops) checkTravel(`coord:${j.id}`, stops.min, stops.max);
  }
  for (const l of model.links) {
    const stops = lengthStops(l);
    if (stops) checkTravel(`length:${l.id}`, stops.min, stops.max);
  }

  if (escape) {
    const way = escape.at > 0 ? 'increase' : 'decrease';
    issues.push({
      level: 'warning',
      message: `The mechanism is drawn at a dead centre of ${c.driverLabel}: from there it can only ${way}, and the parts can move out of that position in two ways. Shown is the one with ${escape.label}. ${
        base.steps.some((x) => x.ok && !x.balanced && Math.abs(x.s) < 1e-12)
          ? 'At the drawn position itself the loads cannot be held, so no forces are shown there, and close to it forces grow without limit.'
          : 'Close to the drawn position forces can change very quickly.'
      }`,
    });
  }
  if (reached < base.steps.length) {
    issues.push({
      level: 'warning',
      message:
        reached === 0
          ? 'The mechanism cannot reach any position in the range of motion.'
          : escape && base.steps.every((x) => !x.ok || Math.abs(x.s) < 1e-12)
            ? `The range of motion lies on the side ${c.driverLabel} cannot move to from the drawn position, so only the drawn position is shown. Set the range to the other side.`
            : reached === 1 && base.steps.length > 2 && base.steps.some((x) => x.ok && Math.abs(x.s) < 1e-12)
            ? `${c.driverLabel} cannot move away from the drawn position in either direction: the joints and rods lock the mechanism there, or it is at the very end of its travel both ways.`
            : `The mechanism reaches only ${reached} of ${base.steps.length} positions in the range of motion.`,
    });
  }
  // At a dead centre itself the driver has no grip on the load; that one position is explained above.
  const unheld = base.steps.filter((x) => x.ok && !x.balanced);
  if (unheld.length > 0 && !(escape && unheld.every((x) => x.s === 0 || Math.abs(x.s) < 1e-12))) {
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
    const reactions = new Set<string>();
    const efforts = new Set<string>();
    for (const key of analysis.notUnique) {
      const id = key.slice(key.indexOf(':') + 1);
      if (key.startsWith('reaction:') || key.startsWith('moment:')) reactions.add(`"${model.joints.find((j) => j.id === id)?.name ?? id}"`);
      else if (key.startsWith('link:')) efforts.add(`"${model.links.find((l) => l.id === id)?.name ?? id}"`);
      else if (key.startsWith('motor:')) efforts.add(`"${model.joints.find((j) => j.id === id)?.name ?? id}" motor`);
    }
    const some = (names: string[]) => (names.length > 6 ? `${names.slice(0, 6).join(', ')} and ${names.length - 6} more` : names.join(', '));
    const what = [
      reactions.size > 0 ? `the reactions of ${some([...reactions])}` : '',
      efforts.size > 0 ? `the forces of ${some([...efforts])}` : '',
    ].filter(Boolean);
    const subject = what.length > 0 ? what.join(' and ') : 'the reactions of the joints involved';
    issues.push({
      level: 'warning',
      message: `${analysis.redundant} ${plural(analysis.redundant, 'constraint repeats', 'constraints repeat')} what other joints already enforce. ${subject[0].toUpperCase()}${subject.slice(1)} are therefore one of several possible answers and cannot be used as a goal or a limit.${frictionNotUnique ? ' The friction share is worked out from those reactions, so it is one of several possible values as well.' : ''} Every other value is unique.`,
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
  if (noRates > 0) {
    issues.push({
      level: 'warning',
      message: `At ${noRates} ${plural(noRates, 'position', 'positions')} at the very end of travel the speed of the parts could not be worked out, so ${motion ? 'the forces of acceleration are left out there' : 'no friction is given there'}.`,
    });
  }
  if (rough.length > 0) {
    const where = [...new Set(rough.map((v) => Number(v.toPrecision(6))))].sort((p, q) => p - q);
    const shown = where.length > 4 ? `${where.slice(0, 4).join(', ')} and ${where.length - 4} more` : where.join(', ');
    issues.push({
      level: 'warning',
      message: `At ${shown} ${c.driverUnit}, next to an end of travel or a dead centre, the parts speed up too sharply for their speeds and accelerations to be worked out reliably. ${motion ? 'The forces of acceleration' : 'The friction figures'} there are rough.`,
    });
  }
  if ((hasFriction || motion) && working.length > 1) {
    issues.push({
      level: 'warning',
      message: `${list(working.map((key) => (c.series.find((x) => x.key === key)?.label ?? key).replace(/ (force|torque)$/, '')))} ${working.length === 2 ? 'both' : 'all'} move during this motion, so ${[motion ? 'speed and power' : '', hasFriction ? 'the friction in the joints' : ''].filter(Boolean).join(' and ')} cannot be put on one of them and ${motion ? 'are' : 'is'} left out. Move one actuator at a time to see ${motion && hasFriction ? 'them' : 'it'}.`,
    });
  }
  if (motion) {
    if (!model.bodies.some((b) => b.id !== GROUND && b.mass > 0)) {
      issues.push({ level: 'warning', message: 'The motion has a duration, but no part has a mass, so the forces are the same as for slow motion. Give the moving parts their mass under Bodies.' });
    }
  }
  const sharing = analysis.repeatedActuators - analysis.idle.length;
  if (sharing > 0) {
    issues.push({
      level: 'warning',
      message: `${sharing} ${plural(sharing, 'actuator or motor acts', 'actuators or motors act')} on a motion that others already control. Their combined effect is right, but how the effort is shared between them is one of several possible splits.`,
    });
  }
  base.ok = reached === base.steps.length && base.steps.every((x) => x.balanced);
  addClearance(model, base);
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
