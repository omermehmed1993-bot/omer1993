// Export of a mechanism to simulator files: MJCF for MuJoCo and URDF.
//
// Both files hold the same kinematic tree: a spanning tree of the bodies over
// the joints, grown from Ground. Every body frame sits at the joint point that
// attaches the body to its parent, with its axes parallel to the world in the
// drawn pose, so the drawn pose is the pose with every joint coordinate at 0.
// Joints left out of the tree close loops; in MJCF they become constraints
// that keep the mechanism assembled, in URDF they are listed in the notes.
//
// Units in the files: m, kg, N, rad, s. The app works in mm, N, kg.

import { partBars } from './clearance';
import { massProps } from './dynamics';
import { bodyPoints } from './solver';
import { GROUND, type Body, type Joint, type Link, type Load, type Model, type Vec3 } from './types';

export interface ExportResult {
  text: string;
  /** Plain sentences telling the user what was approximated or left out. */
  notes: string[];
}

// ---------------------------------------------------------------------------
// Small helpers

const MM = 0.001; // mm -> m
const DEG = Math.PI / 180;

const vadd = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const vsub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const vscale = (a: Vec3, k: number): Vec3 => [a[0] * k, a[1] * k, a[2] * k];
const vnorm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
const finiteVec = (v: unknown): v is Vec3 =>
  Array.isArray(v) && v.length === 3 && v.every((x) => typeof x === 'number' && Number.isFinite(x));
const finiteNum = (v: unknown): v is number => typeof v === 'number' && Number.isFinite(v);

/**
 * A number with 8 significant digits, without an exponent and without
 * trailing zeros. Values below 1e-20 in size are written as 0.
 */
export function fmt(x: number): string {
  if (!Number.isFinite(x)) return '0';
  const ax = Math.abs(x);
  if (ax < 1e-20) return '0';
  const digits = 8;
  const mag = Math.floor(Math.log10(ax));
  let s: string;
  if (mag >= 20) s = x.toFixed(0);
  else s = x.toFixed(Math.min(30, Math.max(0, digits - 1 - mag)));
  if (s.includes('.')) s = s.replace(/0+$/, '').replace(/\.$/, '');
  if (s === '-0' || /^-0(\.0*)?$/.test(s)) return '0';
  return s;
}
const fv = (v: ArrayLike<number>): string => Array.from(v, fmt).join(' ');

const xmlEscape = (s: string): string =>
  s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;').replace(/'/g, '&apos;');
/** Text that can stand inside an XML comment: no "--" and no trailing "-". */
const commentSafe = (s: string): string => s.replace(/[\u0000-\u0008\u000b\u000c\u000e-\u001f]/g, ' ').replace(/-{2,}/g, (m) => m.split('').join(' ')).replace(/-$/, '- ');

/** A name made of letters, digits, "_", "-" and "."; never empty. */
export function safeName(s: string | undefined): string {
  const t = String(s ?? '')
    .trim()
    .replace(/[^A-Za-z0-9_.-]+/g, '_')
    .replace(/^[_.-]+|[_.-]+$/g, '');
  return t || 'unnamed';
}

/** Gives unique names within one namespace, deterministically. */
class Namer {
  private used = new Set<string>();
  constructor(reserved: string[] = []) {
    for (const r of reserved) this.used.add(r);
  }
  get(base: string, id?: string): string {
    const b = safeName(base);
    if (!this.used.has(b)) {
      this.used.add(b);
      return b;
    }
    if (id !== undefined) {
      const c = `${b}_${safeName(id)}`;
      if (!this.used.has(c)) {
        this.used.add(c);
        return c;
      }
    }
    for (let k = 2; ; k++) {
      const c = `${b}_${k}`;
      if (!this.used.has(c)) {
        this.used.add(c);
        return c;
      }
    }
  }
}

/** Eigenvalues of a symmetric 3x3 matrix (row-major), by Jacobi rotations. */
function symEigenvalues(M: number[]): number[] {
  const a = [
    [M[0], M[1], M[2]],
    [M[3], M[4], M[5]],
    [M[6], M[7], M[8]],
  ];
  for (let sweep = 0; sweep < 50; sweep++) {
    const off = a[0][1] ** 2 + a[0][2] ** 2 + a[1][2] ** 2;
    if (off < 1e-30 * (a[0][0] ** 2 + a[1][1] ** 2 + a[2][2] ** 2 + 1e-300)) break;
    for (const [p, q] of [
      [0, 1],
      [0, 2],
      [1, 2],
    ]) {
      if (Math.abs(a[p][q]) < 1e-300) continue;
      const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1);
      const s = t * c;
      for (let k = 0; k < 3; k++) {
        const akp = a[k][p];
        const akq = a[k][q];
        a[k][p] = c * akp - s * akq;
        a[k][q] = s * akp + c * akq;
      }
      for (let k = 0; k < 3; k++) {
        const apk = a[p][k];
        const aqk = a[q][k];
        a[p][k] = c * apk - s * aqk;
        a[q][k] = s * apk + c * aqk;
      }
    }
  }
  return [a[0][0], a[1][1], a[2][2]].sort((x, y) => x - y);
}

// ---------------------------------------------------------------------------
// The plan: everything both writers need, worked out once.

type MjJointType = 'hinge' | 'slide' | 'ball' | 'free';

interface PJoint {
  name: string;
  type: MjJointType;
  axis: Vec3; // unit, world direction in the drawn pose (= body frame direction)
  range?: [number, number]; // rad or m
  appJoint?: string;
}

interface PSite {
  name: string;
  pos: Vec3; // drawn world position, mm
  point?: string; // model point id
  role: 'point' | 'axis' | 'closure' | 'load';
}

interface PGeom {
  from: Vec3; // drawn world, mm
  to: Vec3;
  radius: number; // mm
  collide: boolean;
}

interface PBody {
  key: string; // app body id, or 'closure:<joint id>' for a helper body
  name: string;
  appBody: string; // app body whose pose this body takes (for a helper body: the second body of the joint)
  parent: number; // index into bodies, -1 = world
  frame: Vec3; // drawn world position of the body frame, mm
  joints: PJoint[];
  via?: Joint; // the joint that attaches it to its parent
  reversed: boolean; // the parent is the joint's second body
  mass: number;
  com: Vec3; // drawn world, mm
  inertia: number[]; // 3x3 kg m^2 about com, world axes
  placeholder: boolean; // mass and inertia are stand-ins (no mass in the app, or a helper body)
  sites: PSite[];
  geoms: PGeom[];
  helper: boolean;
}

interface PTendon {
  link: Link;
  name: string;
  siteA: string;
  siteB: string;
  width: number; // mm
  range?: [number, number]; // m
  length: number; // mm, drawn
}

interface PEquality {
  kind: 'connect' | 'weld' | 'tendon';
  name: string;
  site1?: string;
  site2?: string;
  tendon?: string;
  appId: string;
  what: string; // comment
}

interface PActuator {
  name: string;
  joint?: string;
  tendon?: string;
  appKey: string; // values key whose number is the control: 'motor:<id>' or 'link:<id>'
  what: string;
}

interface PLoad {
  load: Load;
  site: string;
  numeric: string;
}

interface Cut {
  joint: Joint;
  kind: 'connect' | 'hinge' | 'weld' | 'helper';
}

interface Plan {
  model: Model;
  modelName: string;
  size: number; // mm
  thin: number; // display radius, mm
  bodies: PBody[]; // emission order (depth first); index 0.. ; world is -1
  groundSites: PSite[];
  groundGeoms: PGeom[];
  bodyIndex: Map<string, number>; // app body id -> index (main bodies only)
  bodyNames: Map<string, string>; // app body id -> exported name ('world' for ground)
  tendons: PTendon[];
  equalities: PEquality[];
  actuators: PActuator[];
  loads: PLoad[];
  excludes: [string, string][];
  cuts: Cut[];
  treeJoints: Joint[];
  notes: string[];
  urdfNotes: string[];
  sitesOf: Map<string, Map<string, string>>; // app body id -> point id -> site name
  pointName: Map<string, string>;
  linkName: Map<string, string>;
  jointName: Map<string, string>;
  placeholderMass: number;
}

const JOINT_WORDS: Record<string, string> = {
  revolute: 'hinge',
  spherical: 'ball joint',
  prismatic: 'slider',
  cylindrical: 'slide-and-turn joint',
  fixed: 'rigid joint',
};

function buildPlan(model: Model): Plan {
  const notes: string[] = [];
  const urdfNotes: string[] = [];
  const note = (s: string) => {
    if (!notes.includes(s)) notes.push(s);
  };
  const pointsIn = Array.isArray(model.points) ? model.points : [];
  const bodiesIn = Array.isArray(model.bodies) ? model.bodies : [];
  const jointsIn = Array.isArray(model.joints) ? model.joints : [];
  const linksIn = Array.isArray(model.links) ? model.links : [];
  const loadsIn = Array.isArray(model.loads) ? model.loads : [];

  // Points: the first of a repeated id counts.
  const pos = new Map<string, Vec3>();
  const pointLabel = new Map<string, string>();
  for (const p of pointsIn) {
    if (!p || pos.has(p.id)) {
      if (p) note(`Two points have the internal id "${p.id}"; only the first ("${pointLabel.get(p.id)}") is used.`);
      continue;
    }
    if (!finiteVec(p.pos)) {
      note(`Point "${p.name}" has a coordinate that is not a number and is left out.`);
      continue;
    }
    pos.set(p.id, p.pos);
    pointLabel.set(p.id, p.name);
  }
  const pointNamer = new Namer();
  const pointName = new Map<string, string>();
  for (const id of pos.keys()) pointName.set(id, pointNamer.get(pointLabel.get(id) ?? id, id));

  // Bodies.
  const bodyById = new Map<string, Body>();
  for (const b of bodiesIn) {
    if (!b) continue;
    if (bodyById.has(b.id)) {
      note(`Two bodies have the internal id "${b.id}"; only the first ("${bodyById.get(b.id)?.name}") is exported.`);
      continue;
    }
    bodyById.set(b.id, b);
  }
  if (!bodyById.has(GROUND)) note('The model has no Ground body; the world of the simulator stands in for it.');
  const moving = [...bodyById.values()].filter((b) => b.id !== GROUND);
  const known = (id: string) => id === GROUND || bodyById.has(id);
  const bodyLabel = (id: string) => (id === GROUND ? 'Ground' : bodyById.get(id)?.name ?? id);

  // Points each body carries: those the solver attaches to it plus its outline and bar points.
  const attached = bodyPoints({ ...model, points: pointsIn, bodies: [...bodyById.values()], joints: jointsIn, links: linksIn, loads: loadsIn });
  const carried = new Map<string, string[]>();
  for (const b of bodyById.values()) {
    const ids = new Set<string>(attached.get(b.id) ?? []);
    for (const s of b.shape ?? []) ids.add(s);
    for (const [p, q] of b.bars ?? []) {
      ids.add(p);
      ids.add(q);
    }
    carried.set(b.id, [...ids].filter((id) => pos.has(id)));
  }
  const missing = new Set<string>();
  for (const ids of attached.values()) for (const id of ids) if (!pos.has(id)) missing.add(id);
  for (const b of bodyById.values()) for (const id of [...(b.shape ?? []), ...(b.bars ?? []).flat()]) if (!pos.has(id)) missing.add(id);
  if (missing.size > 0) note(`These point ids are used but do not exist, so what uses them is left out: ${[...missing].map((m) => `"${m}"`).join(', ')}.`);
  const unused = [...pos.keys()].filter((id) => ![...carried.values()].some((ids) => ids.includes(id)));
  if (unused.length > 0)
    note(`Points that no body carries are not exported: ${unused.map((id) => `"${pointLabel.get(id)}"`).join(', ')}.`);

  // Body origins as the solver takes them: the middle of the points attached to the body.
  const origin = new Map<string, Vec3>();
  for (const b of moving) {
    const ids = (attached.get(b.id) ?? []).filter((id) => pos.has(id));
    let c: Vec3 = [0, 0, 0];
    for (const id of ids) c = vadd(c, pos.get(id) as Vec3);
    origin.set(b.id, ids.length ? vscale(c, 1 / ids.length) : [0, 0, 0]);
  }

  // Model size, as the solver measures it.
  let lo: Vec3 = [Infinity, Infinity, Infinity];
  let hi: Vec3 = [-Infinity, -Infinity, -Infinity];
  for (const ids of carried.values())
    for (const id of ids) {
      const p = pos.get(id) as Vec3;
      lo = [Math.min(lo[0], p[0]), Math.min(lo[1], p[1]), Math.min(lo[2], p[2])];
      hi = [Math.max(hi[0], p[0]), Math.max(hi[1], p[1]), Math.max(hi[2], p[2])];
    }
  const size = Number.isFinite(lo[0]) ? Math.max(1, vnorm(vsub(hi, lo))) : 1;
  const thin = Math.max(0.05, size * 0.005);
  const radiusOf = (r: number | undefined) => (finiteNum(r) && r > 0 ? r : 0);

  // Valid joints.
  const seenJoint = new Set<string>();
  const joints: Joint[] = [];
  for (const j of jointsIn) {
    if (!j) continue;
    const label = `${JOINT_WORDS[j.type] ?? 'joint'} "${j.name}"`;
    if (seenJoint.has(j.id)) {
      note(`The ${label} repeats the internal id "${j.id}" of another joint and is not exported.`);
      continue;
    }
    seenJoint.add(j.id);
    if (!JOINT_WORDS[j.type]) {
      note(`Joint "${j.name}" is of an unknown kind and is not exported.`);
      continue;
    }
    if (!known(j.bodyA) || !known(j.bodyB)) {
      note(`The ${label} names a body that does not exist and is not exported.`);
      continue;
    }
    if (j.bodyA === j.bodyB) {
      note(`The ${label} joins ${bodyLabel(j.bodyA)} to itself and is not exported.`);
      continue;
    }
    if (!pos.has(j.point)) {
      note(`The ${label} has no valid point and is not exported.`);
      continue;
    }
    if ((j.type === 'revolute' || j.type === 'prismatic' || j.type === 'cylindrical') && !(finiteVec(j.axis) && vnorm(j.axis) > 1e-12)) {
      note(`The ${label} has no usable axis direction; the vertical (Z) is written in its place.`);
    }
    if (j.motor && j.type !== 'revolute' && j.type !== 'prismatic') note(`The ${label} is marked as a motor, but only hinges and sliders can be; it is exported without a motor.`);
    joints.push(j);
  }
  const axisOf = (j: Joint): Vec3 => {
    if (j.type === 'spherical' || j.type === 'fixed') return [0, 0, 1];
    if (!(finiteVec(j.axis) && vnorm(j.axis) > 1e-12)) return [0, 0, 1];
    return vscale(j.axis, 1 / vnorm(j.axis));
  };
  const isMotor = (j: Joint) => !!j.motor && (j.type === 'revolute' || j.type === 'prismatic');
  const stopsOf = (j: Joint): [number, number] | undefined => {
    if (j.type !== 'revolute' && j.type !== 'prismatic') return undefined;
    const min = finiteNum(j.limits?.min) ? (j.limits?.min as number) : undefined;
    const max = finiteNum(j.limits?.max) ? (j.limits?.max as number) : undefined;
    if (min === undefined && max === undefined) return undefined;
    const k = j.type === 'revolute' ? DEG : MM;
    const open = j.type === 'revolute' ? 1000 : 1000 * size * MM; // an end left open: far away
    let a = min === undefined ? -open : min * k;
    let b = max === undefined ? open : max * k;
    if (min === undefined || max === undefined)
      note(`The ${JOINT_WORDS[j.type]} "${j.name}" has a travel stop at one end only; the open end is written as a stop so far away that it is never reached.`);
    if (a > b) {
      note(`The travel stops of the ${JOINT_WORDS[j.type]} "${j.name}" are in the wrong order and were swapped.`);
      [a, b] = [b, a];
    }
    if (a === b) {
      note(`The travel stops of the ${JOINT_WORDS[j.type]} "${j.name}" are equal and are not exported.`);
      return undefined;
    }
    return [a, b];
  };
  for (const j of joints) {
    if ((j.limits?.min !== undefined || j.limits?.max !== undefined) && j.type !== 'revolute' && j.type !== 'prismatic')
      note(`Travel stops are only used on hinges and sliders; those of the ${JOINT_WORDS[j.type]} "${j.name}" are not exported.`);
  }

  // Spanning tree over the joints, grown from Ground. Rigid joints, sliders and slide-and-turn
  // joints, then motor hinges and hinges with stops, then other hinges, then ball joints enter the
  // tree first, so loops close at plain hinges and ball joints where possible.
  const priority = (j: Joint): number => {
    if (j.type === 'fixed') return 0;
    if (j.type === 'prismatic') return 1;
    if (j.type === 'cylindrical') return 2;
    if (j.type === 'revolute') return isMotor(j) || stopsOf(j) ? 3 : 4;
    return 5;
  };
  const parentUF = new Map<string, string>();
  const find = (x: string): string => {
    let r = x;
    while (parentUF.get(r) !== undefined && parentUF.get(r) !== r) r = parentUF.get(r) as string;
    parentUF.set(x, r);
    return r;
  };
  parentUF.set(GROUND, GROUND);
  for (const b of moving) parentUF.set(b.id, b.id);
  const order = joints.map((j, i) => ({ j, i })).sort((x, y) => priority(x.j) - priority(y.j) || x.i - y.i);
  const treeSet = new Set<Joint>();
  for (const { j } of order) {
    const ra = find(j.bodyA);
    const rb = find(j.bodyB);
    if (ra === rb) continue;
    parentUF.set(ra, rb);
    treeSet.add(j);
  }
  const treeJoints = joints.filter((j) => treeSet.has(j));
  const cuts: Cut[] = joints
    .filter((j) => !treeSet.has(j))
    .map((j) => ({
      joint: j,
      kind:
        j.type === 'spherical'
          ? 'connect'
          : j.type === 'fixed'
            ? 'weld'
            : j.type === 'revolute' && !isMotor(j) && !stopsOf(j)
              ? 'hinge'
              : 'helper',
    }));

  // Names.
  const bodyNamer = new Namer(['world']);
  const bodyNames = new Map<string, string>([[GROUND, 'world']]);
  for (const b of moving) bodyNames.set(b.id, bodyNamer.get(b.name, b.id));
  const jointNamer = new Namer();
  const jointName = new Map<string, string>();
  for (const j of joints) jointName.set(j.id, jointNamer.get(j.name, j.id));

  // Mass properties.
  const realMasses = moving.filter((b) => finiteNum(b.mass) && b.mass > 0).map((b) => b.mass);
  const placeholderMass = realMasses.length ? 1e-3 * Math.min(...realMasses) : 1e-3;
  const placeholders: string[] = [];
  let anyEstimated = false;
  const massOf = (b: Body, frameRadius: number): { mass: number; com: Vec3; inertia: number[]; placeholder: boolean } => {
    const mid = origin.get(b.id) ?? [0, 0, 0];
    const real = finiteNum(b.mass) && b.mass > 0;
    const asBody: Body = { ...b, mass: real ? b.mass : placeholderMass };
    if (asBody.com && !pos.has(asBody.com)) {
      note(`The centre of mass point of "${b.name}" does not exist; the middle of its points is used.`);
      asBody.com = undefined;
    }
    if (!real) placeholders.push(b.name);
    const mp = massProps({ ...model, points: pointsIn, bodies: [...bodyById.values()] }, asBody, mid);
    const mass = asBody.mass;
    const com = mp?.com ?? mid;
    const I = mp ? [...mp.inertia] : [0, 0, 0, 0, 0, 0, 0, 0, 0];
    // MuJoCo needs a positive inertia that a real body could have: thin bars have none about their
    // own length, so the thickness of the bars is added; a given inertia is only repaired if needed.
    const floor = (mass * (frameRadius * MM) ** 2) / 2;
    const ev = symEigenvalues(I);
    const need = Math.max(-ev[0], ev[2] - ev[0] - ev[1], 0);
    const estimated = !mp || mp.estimated || !real;
    let add = 0;
    if (real && (!mp || mp.estimated)) anyEstimated = true;
    if (estimated) add = need + floor;
    else if (need > 0 || ev[0] <= 0) {
      add = need + floor;
      note(`The inertia given for "${b.name}" is not one a real body can have; a small equal amount was added about every axis so the simulator accepts it.`);
    }
    for (let k = 0; k < 3; k++) I[4 * k] += add;
    return { mass, com, inertia: I, placeholder: !real };
  };

  // Bodies of the tree, depth first from Ground; bodies no joint path reaches get a free joint.
  const adj = new Map<string, Joint[]>();
  for (const j of treeJoints) {
    for (const end of [j.bodyA, j.bodyB]) {
      if (!adj.has(end)) adj.set(end, []);
      adj.get(end)?.push(j);
    }
  }
  const bodies: PBody[] = [];
  const bodyIndex = new Map<string, number>();
  const sitesOf = new Map<string, Map<string, string>>();
  const siteNamer = new Namer();
  const groundSites: PSite[] = [];
  const makeSites = (bodyId: string): PSite[] => {
    const out: PSite[] = [];
    const m = new Map<string, string>();
    for (const id of carried.get(bodyId) ?? []) {
      const name = siteNamer.get(`${bodyNames.get(bodyId)}__${pointName.get(id)}`);
      m.set(id, name);
      out.push({ name, pos: pos.get(id) as Vec3, point: id, role: 'point' });
    }
    sitesOf.set(bodyId, m);
    return out;
  };
  const makeGeoms = (bodyId: string): PGeom[] => {
    const b = bodyById.get(bodyId);
    const r = radiusOf(b?.radius);
    return partBars({ ...model, points: pointsIn, bodies: [...bodyById.values()], joints: jointsIn, links: linksIn, loads: loadsIn }, bodyId).map(
      ([p, q]) => ({ from: p, to: q, radius: r > 0 ? r : thin, collide: r > 0 }),
    );
  };
  if (bodyById.has(GROUND)) {
    groundSites.push(...makeSites(GROUND));
  } else sitesOf.set(GROUND, new Map());
  const groundGeoms = bodyById.has(GROUND) ? makeGeoms(GROUND) : [];

  const addBody = (b: Body, parent: number, via: Joint | undefined, frame: Vec3): number => {
    const idx = bodies.length;
    const joints: PJoint[] = [];
    let reversed = false;
    if (via) {
      reversed = via.bodyB !== b.id; // the child is the joint's first body
      const sgn = reversed ? -1 : 1;
      const ax = vscale(axisOf(via), sgn);
      const jn = jointName.get(via.id) as string;
      const range = stopsOf(via);
      if (via.type === 'revolute') joints.push({ name: jn, type: 'hinge', axis: ax, range, appJoint: via.id });
      else if (via.type === 'prismatic') joints.push({ name: jn, type: 'slide', axis: ax, range, appJoint: via.id });
      else if (via.type === 'cylindrical') {
        joints.push({ name: `${jn}_slide`, type: 'slide', axis: ax, appJoint: via.id });
        joints.push({ name: `${jn}_turn`, type: 'hinge', axis: ax, appJoint: via.id });
      } else if (via.type === 'spherical') joints.push({ name: jn, type: 'ball', axis: [0, 0, 1], appJoint: via.id });
    } else {
      joints.push({ name: `${bodyNames.get(b.id)}_free`, type: 'free', axis: [0, 0, 1] });
    }
    const r = radiusOf(b.radius) || thin;
    const mp = massOf(b, r);
    bodies.push({
      key: b.id,
      name: bodyNames.get(b.id) as string,
      appBody: b.id,
      parent,
      frame,
      joints,
      via,
      reversed,
      mass: mp.mass,
      com: mp.com,
      inertia: mp.inertia,
      placeholder: mp.placeholder,
      sites: makeSites(b.id),
      geoms: makeGeoms(b.id),
      helper: false,
    });
    bodyIndex.set(b.id, idx);
    return idx;
  };
  const grow = (fromId: string, fromIdx: number) => {
    for (const j of adj.get(fromId) ?? []) {
      const other = j.bodyA === fromId ? j.bodyB : j.bodyA;
      if (other === GROUND || bodyIndex.has(other)) continue;
      const b = bodyById.get(other) as Body;
      const idx = addBody(b, fromIdx, j, pos.get(j.point) as Vec3);
      grow(other, idx);
    }
  };
  grow(GROUND, -1);
  const freeBodies: string[] = [];
  for (const b of moving) {
    if (bodyIndex.has(b.id)) continue;
    freeBodies.push(b.name);
    const idx = addBody(b, -1, undefined, origin.get(b.id) ?? [0, 0, 0]);
    grow(b.id, idx);
  }
  if (freeBodies.length > 0)
    note(
      `No chain of joints connects ${freeBodies.map((n) => `"${n}"`).join(', ')} to Ground, so ${freeBodies.length === 1 ? 'it gets' : 'each gets'} a free joint (it can move and turn in every direction) and is held only by its rods, actuators and joints to other parts.`,
    );

  // Helper bodies for loops that close at a slider, a slide-and-turn joint, or a hinge with a motor or stops.
  const equalities: PEquality[] = [];
  const eqNamer = new Namer();
  const actuators: PActuator[] = [];
  const actNamer = new Namer();
  const siteOn = (bodyId: string, pointId: string): string => sitesOf.get(bodyId)?.get(pointId) ?? '';
  const helperFor = new Map<string, number>();
  for (const cut of cuts) {
    const j = cut.joint;
    const what = `${JOINT_WORDS[j.type]} "${j.name}" between "${bodyLabel(j.bodyA)}" and "${bodyLabel(j.bodyB)}"`;
    const p = pos.get(j.point) as Vec3;
    const jn = jointName.get(j.id) as string;
    if (cut.kind === 'connect') {
      equalities.push({ kind: 'connect', name: eqNamer.get(jn, j.id), site1: siteOn(j.bodyA, j.point), site2: siteOn(j.bodyB, j.point), appId: j.id, what: `closes the loop at the ${what}: the two points stay together` });
      note(`The loop through the ${what} is closed by a constraint that keeps the joint point of both bodies together.`);
      urdfNotes.push(`The ${what} at point "${pointLabel.get(j.point)}" closes a loop and is not in the URDF; add it in your simulator as a ball joint (the point on "${bodyLabel(j.bodyA)}" and the point on "${bodyLabel(j.bodyB)}" stay together).`);
    } else if (cut.kind === 'weld') {
      equalities.push({ kind: 'weld', name: eqNamer.get(jn, j.id), site1: siteOn(j.bodyA, j.point), site2: siteOn(j.bodyB, j.point), appId: j.id, what: `closes the loop at the ${what}: the two bodies are held rigidly together` });
      note(`The loop through the ${what} is closed by a constraint that holds the two bodies rigidly together.`);
      urdfNotes.push(`The ${what} at point "${pointLabel.get(j.point)}" closes a loop and is not in the URDF; add it in your simulator as a rigid connection between "${bodyLabel(j.bodyA)}" and "${bodyLabel(j.bodyB)}".`);
    } else if (cut.kind === 'hinge') {
      // two points on the axis stay together
      const u = axisOf(j);
      const q = vadd(p, vscale(u, size / 4));
      const sa: PSite = { name: siteNamer.get(`${jn}__axis_on_${bodyNames.get(j.bodyA)}`), pos: q, role: 'axis' };
      const sb: PSite = { name: siteNamer.get(`${jn}__axis_on_${bodyNames.get(j.bodyB)}`), pos: q, role: 'axis' };
      for (const [bid, s] of [
        [j.bodyA, sa],
        [j.bodyB, sb],
      ] as [string, PSite][]) {
        if (bid === GROUND) groundSites.push(s);
        else bodies[bodyIndex.get(bid) as number].sites.push(s);
      }
      equalities.push({ kind: 'connect', name: eqNamer.get(`${jn}_point`, j.id), site1: siteOn(j.bodyA, j.point), site2: siteOn(j.bodyB, j.point), appId: j.id, what: `closes the loop at the ${what}: the joint points stay together` });
      equalities.push({ kind: 'connect', name: eqNamer.get(`${jn}_axis`, j.id), site1: sa.name, site2: sb.name, appId: j.id, what: `and a second point on its axis stays together, so only turning about the axis is left` });
      note(`The loop through the ${what} is closed by two constraints that keep two points on the hinge axis together on both bodies, which leaves only turning about the axis.`);
      urdfNotes.push(`The ${what} at point "${pointLabel.get(j.point)}" closes a loop and is not in the URDF; add it in your simulator as a hinge about the axis (${fv(axisOf(j))}) between "${bodyLabel(j.bodyA)}" and "${bodyLabel(j.bodyB)}".`);
    } else {
      // A helper body on the first body carries the joint's own motion and is welded to the second body.
      const parent = j.bodyA === GROUND ? -1 : (bodyIndex.get(j.bodyA) as number);
      const u = axisOf(j);
      const range = stopsOf(j);
      const pj: PJoint[] = [];
      if (j.type === 'revolute') pj.push({ name: jn, type: 'hinge', axis: u, range, appJoint: j.id });
      else if (j.type === 'prismatic') pj.push({ name: jn, type: 'slide', axis: u, range, appJoint: j.id });
      else {
        pj.push({ name: `${jn}_slide`, type: 'slide', axis: u, appJoint: j.id });
        pj.push({ name: `${jn}_turn`, type: 'hinge', axis: u, appJoint: j.id });
      }
      const name = bodyNamer.get(`${jn}__closure`);
      const site: PSite = { name: siteNamer.get(`${jn}__closure`), pos: p, role: 'closure' };
      const m = placeholderMass;
      const rr = thin * MM;
      bodies.push({
        key: `closure:${j.id}`,
        name,
        appBody: j.bodyB,
        parent,
        frame: p,
        joints: pj,
        via: j,
        reversed: false,
        mass: m,
        com: p,
        inertia: [m * rr * rr, 0, 0, 0, m * rr * rr, 0, 0, 0, m * rr * rr],
        placeholder: true,
        sites: [site],
        geoms: [],
        helper: true,
      });
      helperFor.set(j.id, bodies.length - 1);
      equalities.push({ kind: 'weld', name: eqNamer.get(jn, j.id), site1: site.name, site2: siteOn(j.bodyB, j.point), appId: j.id, what: `closes the loop at the ${what}: a helper body on "${bodyLabel(j.bodyA)}" makes the joint's motion and is held rigidly to "${bodyLabel(j.bodyB)}"` });
      note(
        `The loop through the ${what} is closed with a small helper body: it moves on "${bodyLabel(j.bodyA)}" the way the joint allows${isMotor(j) || range ? ' (with its motor and stops)' : ''} and is held rigidly to "${bodyLabel(j.bodyB)}". It has a tiny stand-in mass.`,
      );
      urdfNotes.push(`The ${what} at point "${pointLabel.get(j.point)}" closes a loop and is not in the URDF; add it in your simulator as a ${JOINT_WORDS[j.type]}${j.type !== 'spherical' ? ` along/about the axis (${fv(u)})` : ''} between "${bodyLabel(j.bodyA)}" and "${bodyLabel(j.bodyB)}"${isMotor(j) ? ', with its motor' : ''}.`);
    }
  }
  // Emission order must be depth first: helper bodies go right after their parent's subtree.
  const ordered: PBody[] = [];
  const children = new Map<number, number[]>();
  bodies.forEach((b, i) => {
    if (!children.has(b.parent)) children.set(b.parent, []);
    children.get(b.parent)?.push(i);
  });
  const newIndex = new Map<number, number>();
  const visit = (i: number) => {
    newIndex.set(i, ordered.length);
    ordered.push(bodies[i]);
    for (const c of children.get(i) ?? []) visit(c);
  };
  for (const c of children.get(-1) ?? []) visit(c);
  for (const b of ordered) b.parent = b.parent < 0 ? -1 : (newIndex.get(b.parent) as number);
  bodyIndex.clear();
  ordered.forEach((b, i) => {
    if (!b.helper) bodyIndex.set(b.key, i);
  });

  // Motors on hinges and sliders.
  for (const j of joints) {
    if (!isMotor(j)) continue;
    actuators.push({
      name: actNamer.get(`${jointName.get(j.id)}_motor`, j.id),
      joint: jointName.get(j.id),
      appKey: `motor:${j.id}`,
      what: `motor of the ${JOINT_WORDS[j.type]} "${j.name}": control = the app's motor ${j.type === 'revolute' ? 'torque (N m)' : 'force (N)'}, positive turning or pushing "${bodyLabel(j.bodyB)}" the positive way about or along the axis relative to "${bodyLabel(j.bodyA)}"`,
    });
  }

  // Rods and actuators: spatial tendons between two sites.
  const tendons: PTendon[] = [];
  const tendonNamer = new Namer();
  const linkName = new Map<string, string>();
  const seenLink = new Set<string>();
  let anyRod = false;
  let anyActuator = false;
  for (const l of linksIn) {
    if (!l) continue;
    const word = l.kind === 'actuator' ? 'actuator' : 'rod';
    if (seenJoint.has(l.id) || seenLink.has(l.id)) {
      note(`The ${word} "${l.name}" repeats the internal id "${l.id}" of another item and is not exported.`);
      continue;
    }
    seenLink.add(l.id);
    if (!known(l.bodyA) || !known(l.bodyB) || !pos.has(l.pointA) || !pos.has(l.pointB)) {
      note(`The ${word} "${l.name}" names a body or point that does not exist and is not exported.`);
      continue;
    }
    if (l.bodyA === l.bodyB) {
      note(`The ${word} "${l.name}" has both ends on "${bodyLabel(l.bodyA)}" and is not exported.`);
      continue;
    }
    const length = vnorm(vsub(pos.get(l.pointB) as Vec3, pos.get(l.pointA) as Vec3));
    if (!(length > 1e-9)) {
      note(`The ${word} "${l.name}" has no length and is not exported.`);
      continue;
    }
    const name = tendonNamer.get(l.name, l.id);
    linkName.set(l.id, name);
    let range: [number, number] | undefined;
    if (l.kind === 'actuator') {
      const mn = finiteNum(l.minLength) ? l.minLength : undefined;
      const mx = finiteNum(l.maxLength) ? l.maxLength : undefined;
      if (mn !== undefined || mx !== undefined) {
        let a = mn !== undefined ? mn * MM : 0;
        let b = mx !== undefined ? mx * MM : 1000 * size * MM;
        if (mn === undefined || mx === undefined) note(`The actuator "${l.name}" has a length stop at one end only; the open end is written as a stop that is never reached.`);
        if (a > b) [a, b] = [b, a];
        if (b > a) range = [a, b];
      }
    }
    tendons.push({ link: l, name, siteA: siteOn(l.bodyA, l.pointA), siteB: siteOn(l.bodyB, l.pointB), width: radiusOf(l.radius) || thin / 2, range, length });
    const what = `"${bodyLabel(l.bodyA)}" point "${pointLabel.get(l.pointA)}" to "${bodyLabel(l.bodyB)}" point "${pointLabel.get(l.pointB)}"`;
    if (l.kind === 'rod') {
      anyRod = true;
      equalities.push({ kind: 'tendon', name: eqNamer.get(name, l.id), tendon: name, appId: l.id, what: `rod "${l.name}": keeps its length of ${fmt(length * MM)} m` });
      urdfNotes.push(`The rod "${l.name}" (${fmt(length)} mm long, from ${what}) is not in the URDF; add it in your simulator as a constant-distance constraint or a bar with a ball joint at each end.`);
    } else {
      anyActuator = true;
      actuators.push({ name: actNamer.get(name, l.id), tendon: name, appKey: `link:${l.id}`, what: `actuator "${l.name}": control = the app's actuator force in N, positive = pushing (lengthening)` });
      urdfNotes.push(`The actuator "${l.name}" (from ${what}) is not in the URDF; add it in your simulator as a force along the line between the two points (positive pushing).`);
    }
    if (radiusOf(l.radius) > 0) note(`The ${word} "${l.name}" has a radius for the clearance check; in the simulator it is drawn at that width but does not collide.`);
  }
  if (anyRod) note('Each rod is a cable-like path between its two end points with a constraint that keeps its length fixed; it has no mass.');
  if (anyActuator)
    note(
      "Each linear actuator is a path between its two end points with a force actuator on it. Its control is the force in newtons with the app's sign: positive pushes the ends apart, negative pulls them together. It has no mass and no stiffness of its own: with no control it is free to change length.",
    );

  // Loads.
  const loads: PLoad[] = [];
  const loadNamer = new Namer();
  const seenLoad = new Set<string>();
  for (const ld of loadsIn) {
    if (!ld) continue;
    if (seenLoad.has(ld.id)) {
      note(`The load "${ld.name}" repeats the internal id "${ld.id}" of another load and is not exported.`);
      continue;
    }
    seenLoad.add(ld.id);
    if (!known(ld.body) || !pos.has(ld.point) || !finiteVec(ld.force)) {
      note(`The load "${ld.name}" names a body or point that does not exist, or its force is not a number, and is not exported.`);
      continue;
    }
    if (ld.body === GROUND) {
      note(`The load "${ld.name}" acts on Ground, which does not move; it is not exported.`);
      continue;
    }
    const n = loadNamer.get(`load_${safeName(ld.name)}`, ld.id);
    const site: PSite = { name: siteNamer.get(n), pos: pos.get(ld.point) as Vec3, point: ld.point, role: 'load' };
    ordered[bodyIndex.get(ld.body) as number].sites.push(site);
    loads.push({ load: ld, site: site.name, numeric: n });
    urdfNotes.push(`The load "${ld.name}" (${fv(ld.force)} N${ld.follow ? ', turning with the body' : ''}) on "${bodyLabel(ld.body)}" at point "${pointLabel.get(ld.point)}" is not in the URDF; apply it in your simulator.`);
  }
  if (loads.length > 0)
    note(
      'MJCF cannot hold a constant force, so the loads are listed in the <custom> block (one "numeric" per load with fx fy fz in newtons, world directions, and a fourth number that is 1 when the force turns with the body) with a site at the point where each acts. Apply them at every step of the simulation with xfrc_applied or mj_applyFT, as tools/check_export.py does.',
    );
  if (loads.some((l) => l.load.follow)) note('Some loads turn with their body: rotate their force by the body\'s rotation from the drawn pose before applying it.');

  // Contacts: only parts with a radius collide; parts joined by a joint, rod or actuator never do.
  const collides = (id: string) => (id === GROUND ? groundGeoms.some((g) => g.collide) : (bodyIndex.has(id) ? ordered[bodyIndex.get(id) as number].geoms.some((g) => g.collide) : false));
  const pairs = new Set<string>();
  const excludes: [string, string][] = [];
  const addPair = (a: string, b: string) => {
    if (a === b || !collides(a) || !collides(b)) return;
    const na = bodyNames.get(a) as string;
    const nb = bodyNames.get(b) as string;
    const k = [na, nb].sort().join('\u0000');
    if (pairs.has(k)) return;
    pairs.add(k);
    excludes.push([na, nb].sort() as [string, string]);
  };
  for (const j of joints) addPair(j.bodyA, j.bodyB);
  for (const t of tendons) addPair(t.link.bodyA, t.link.bodyB);
  const anyCollide = groundGeoms.some((g) => g.collide) || ordered.some((b) => b.geoms.some((g) => g.collide));
  note(
    anyCollide
      ? 'Parts with a radius are drawn as round bars of that radius and collide with each other, except parts joined by a joint, rod or actuator. Parts without a radius are drawn as thin bars that do not collide.'
      : 'No part has a radius, so nothing collides; the parts are drawn as thin bars that only show the shape.',
  );

  if (placeholders.length > 0)
    note(
      `The simulator needs every moving part to have mass, so ${placeholders.map((n) => `"${n}"`).join(', ')} ${placeholders.length === 1 ? 'gets' : 'get'} a tiny stand-in mass of ${fmt(placeholderMass)} kg with a matching small inertia${norm3(model.gravity) > 0 ? '; its weight is small but not zero' : ''}.`,
    );
  if (placeholders.length > 0 && equalities.length > 0)
    note(
      "MuJoCo's loop and rod constraints give a little under load (they are set as stiff as MuJoCo allows at its default time step of 0.002 s). On parts with a stand-in mass large forces can still pull the constraints apart in a simulation: give those parts their real masses, or use a smaller time step, before simulating motion.",
    );
  if (anyEstimated) note('Inertia that the app estimates from the bars of a part (no inertia given) is exported with the thickness of the bars added, so MuJoCo accepts it.');
  if (jointsIn.some((j) => j?.friction) || linksIn.some((l) => l?.friction)) note('Joint and bearing friction is not exported.');
  if (model.motion) note('The duration of the motion is not exported; the files hold the mechanism, not the motion.');
  for (const d of [model.sweep?.driver]) {
    if (!d) continue;
    const j = joints.find((x) => x.id === d.id);
    if (d.kind === 'joint' && j && !isMotor(j))
      note(`The range of motion is driven by the ${JOINT_WORDS[j.type]} "${j.name}", which is not a motor; in the simulator move it through the actuator or motor that the app found to supply the effort.`);
  }

  return {
    model,
    modelName: safeName(model.name),
    size,
    thin,
    bodies: ordered,
    groundSites,
    groundGeoms,
    bodyIndex,
    bodyNames,
    tendons,
    equalities,
    actuators,
    loads,
    excludes,
    cuts,
    treeJoints,
    notes,
    urdfNotes,
    sitesOf,
    pointName,
    linkName,
    jointName,
    placeholderMass,
  };
}

const norm3 = (g: unknown): number => (finiteVec(g) ? vnorm(g) : 0);

// ---------------------------------------------------------------------------
// MJCF

const m3 = (v: Vec3): string => fv(vscale(v, MM));

function geomXml(g: PGeom, frame: Vec3, name: string): string {
  const a = vsub(g.from, frame);
  const b = vsub(g.to, frame);
  const vis = g.collide ? 'contype="1" conaffinity="1" group="0"' : 'contype="0" conaffinity="0" group="2"';
  if (vnorm(vsub(b, a)) < 1e-9) return `<geom name="${xmlEscape(name)}" type="sphere" pos="${m3(a)}" size="${fmt(g.radius * MM)}" ${vis}/>`;
  return `<geom name="${xmlEscape(name)}" type="capsule" fromto="${m3(a)} ${m3(b)}" size="${fmt(g.radius * MM)}" ${vis}/>`;
}

export function toMJCF(model: Model): ExportResult {
  const P = buildPlan(model);
  const out: string[] = [];
  const ind = (n: number) => '  '.repeat(n);
  const geomNamer = new Namer();
  out.push(`<mujoco model="${xmlEscape(P.modelName)}">`);
  out.push(
    `${ind(1)}<!--
    Exported from the mechanism analysis app: ${commentSafe(model.name ?? '')}
    Units: m, kg, N, s; angles in radians. The app's mm are divided by 1000.
    Every body frame sits at the joint point that attaches it to its parent, with axes parallel to the
    world in the drawn pose, so the drawn pose is qpos = 0 (key "drawn"; a free joint holds the body's
    drawn position and an identity quaternion).
    Names are the app's names made safe; the app's ids are in the comment next to each element.
    Sign conventions:
      linear actuator (tendon "motor"): control = force in N, positive = PUSHING (lengthening), as in the app.
      hinge/slider motor: control = torque in N m or force in N on the joint, positive the positive way
      about/along the axis of the app's second body relative to its first (the axis is reversed where the
      tree runs from the second body to the first, so joint coordinates keep the app's sign).
    Loads: see <custom>: numeric "load_..." = fx fy fz (N, world) and follow (1 = turns with the body);
    apply each at the site of the same name with xfrc_applied or mj_applyFT at every step.
  -->`,
  );
  out.push(`${ind(1)}<compiler angle="radian" autolimits="true"/>`);
  const g = finiteVec(model.gravity) ? model.gravity : ([0, 0, 0] as Vec3);
  out.push(`${ind(1)}<option gravity="${fv(g)}" integrator="implicitfast"/>`);
  if (P.equalities.length) {
    // MuJoCo's constraints are slightly soft; this is the stiffest setting it allows at its default time step.
    out.push(`${ind(1)}<default>`);
    out.push(`${ind(2)}<equality solref="0.004 1" solimp="0.9999 0.9999 0.001"/>`);
    out.push(`${ind(1)}</default>`);
  }
  out.push(`${ind(1)}<worldbody>`);
  P.groundGeoms.forEach((gm, i) => out.push(ind(2) + geomXml(gm, [0, 0, 0], geomNamer.get(`world_bar${i + 1}`))));
  for (const s of P.groundSites) out.push(`${ind(2)}<site name="${xmlEscape(s.name)}" pos="${m3(s.pos)}" size="${fmt(P.thin * MM * 1.5)}"/>`);

  const qpos: number[] = [];
  const children = new Map<number, number[]>();
  P.bodies.forEach((b, i) => {
    if (!children.has(b.parent)) children.set(b.parent, []);
    children.get(b.parent)?.push(i);
  });
  const emit = (i: number, depth: number) => {
    const b = P.bodies[i];
    const pf = b.parent < 0 ? ([0, 0, 0] as Vec3) : P.bodies[b.parent].frame;
    const idNote = b.helper ? `helper body closing the loop at joint id ${b.via?.id ?? ''}` : `body id ${b.key}`;
    out.push(`${ind(depth)}<body name="${xmlEscape(b.name)}" pos="${m3(vsub(b.frame, pf))}"> <!-- ${commentSafe(idNote)} -->`);
    for (const j of b.joints) {
      if (j.type === 'free') {
        out.push(`${ind(depth + 1)}<freejoint name="${xmlEscape(j.name)}"/>`);
        qpos.push(...vscale(b.frame, MM), 1, 0, 0, 0);
        continue;
      }
      const range = j.range ? ` range="${fv(j.range)}"` : '';
      const axis = j.type === 'ball' ? '' : ` axis="${fv(j.axis)}"`;
      out.push(`${ind(depth + 1)}<joint name="${xmlEscape(j.name)}" type="${j.type}"${axis}${range}/> <!-- joint id ${commentSafe(j.appJoint ?? '')} -->`);
      if (j.type === 'ball') qpos.push(1, 0, 0, 0);
      else qpos.push(0);
    }
    const I = b.inertia;
    out.push(
      `${ind(depth + 1)}<inertial pos="${m3(vsub(b.com, b.frame))}" mass="${fmt(b.mass)}" fullinertia="${fv([I[0], I[4], I[8], I[1], I[2], I[5]])}"/>${b.placeholder ? ' <!-- stand-in mass: none in the app -->' : ''}`,
    );
    b.geoms.forEach((gm, k) => out.push(ind(depth + 1) + geomXml(gm, b.frame, geomNamer.get(`${b.name}_bar${k + 1}`))));
    for (const s of b.sites) out.push(`${ind(depth + 1)}<site name="${xmlEscape(s.name)}" pos="${m3(vsub(s.pos, b.frame))}" size="${fmt(P.thin * MM * 1.5)}"/>`);
    for (const c of children.get(i) ?? []) emit(c, depth + 1);
    out.push(`${ind(depth)}</body>`);
  };
  for (const c of children.get(-1) ?? []) emit(c, 2);
  out.push(`${ind(1)}</worldbody>`);

  if (P.tendons.length) {
    out.push(`${ind(1)}<tendon>`);
    for (const t of P.tendons) {
      const range = t.range ? ` range="${fv(t.range)}"` : '';
      out.push(`${ind(2)}<spatial name="${xmlEscape(t.name)}" width="${fmt(t.width * MM)}"${range}> <!-- ${t.link.kind} id ${commentSafe(t.link.id)} -->`);
      out.push(`${ind(3)}<site site="${xmlEscape(t.siteA)}"/>`);
      out.push(`${ind(3)}<site site="${xmlEscape(t.siteB)}"/>`);
      out.push(`${ind(2)}</spatial>`);
    }
    out.push(`${ind(1)}</tendon>`);
  }
  if (P.equalities.length) {
    out.push(`${ind(1)}<equality>`);
    for (const e of P.equalities) {
      const c = ` <!-- ${commentSafe(e.what)} (id ${commentSafe(e.appId)}) -->`;
      if (e.kind === 'tendon') out.push(`${ind(2)}<tendon name="${xmlEscape(e.name)}" tendon1="${xmlEscape(e.tendon ?? '')}"/>${c}`);
      else out.push(`${ind(2)}<${e.kind} name="${xmlEscape(e.name)}" site1="${xmlEscape(e.site1 ?? '')}" site2="${xmlEscape(e.site2 ?? '')}"/>${c}`);
    }
    out.push(`${ind(1)}</equality>`);
  }
  if (P.actuators.length) {
    out.push(`${ind(1)}<actuator>`);
    for (const a of P.actuators) {
      const target = a.joint ? `joint="${xmlEscape(a.joint)}"` : `tendon="${xmlEscape(a.tendon ?? '')}"`;
      out.push(`${ind(2)}<motor name="${xmlEscape(a.name)}" ${target} gear="1"/> <!-- ${commentSafe(a.what)} -->`);
    }
    out.push(`${ind(1)}</actuator>`);
  }
  if (P.excludes.length) {
    out.push(`${ind(1)}<contact>`);
    for (const [a, b] of P.excludes) out.push(`${ind(2)}<exclude body1="${xmlEscape(a)}" body2="${xmlEscape(b)}"/>`);
    out.push(`${ind(1)}</contact>`);
  }
  if (P.loads.length) {
    out.push(`${ind(1)}<custom>`);
    for (const l of P.loads)
      out.push(
        `${ind(2)}<numeric name="${xmlEscape(l.numeric)}" data="${fv([...l.load.force, l.load.follow ? 1 : 0])}"/> <!-- load id ${commentSafe(l.load.id)} at site ${commentSafe(l.site)}: fx fy fz (N, world) follow -->`,
      );
    out.push(`${ind(1)}</custom>`);
  }
  if (qpos.length) {
    out.push(`${ind(1)}<keyframe>`);
    out.push(`${ind(2)}<key name="drawn" qpos="${fv(qpos)}"/>`);
    out.push(`${ind(1)}</keyframe>`);
  }
  out.push('</mujoco>');
  return { text: out.join('\n') + '\n', notes: [...P.notes] };
}

// ---------------------------------------------------------------------------
// URDF

/** Roll, pitch, yaw (URDF fixed-axis X, Y, Z) of a rotation taking +Z to the unit vector d. */
function rpyZTo(d: Vec3): Vec3 {
  const z: Vec3 = [0, 0, 1];
  const c = d[2];
  let R: number[];
  if (c > 1 - 1e-12) R = [1, 0, 0, 0, 1, 0, 0, 0, 1];
  else if (c < -1 + 1e-12) R = [1, 0, 0, 0, -1, 0, 0, 0, -1];
  else {
    const v: Vec3 = [z[1] * d[2] - z[2] * d[1], z[2] * d[0] - z[0] * d[2], z[0] * d[1] - z[1] * d[0]];
    const k = 1 / (1 + c);
    const [x, y, w] = v;
    R = [1 - k * (y * y + w * w), k * x * y - w, k * x * w + y, k * x * y + w, 1 - k * (x * x + w * w), k * y * w - x, k * x * w - y, k * y * w + x, 1 - k * (x * x + y * y)];
  }
  const roll = Math.atan2(R[7], R[8]);
  const pitch = Math.atan2(-R[6], Math.hypot(R[7], R[8]));
  const yaw = Math.atan2(R[3], R[0]);
  return [roll, pitch, yaw];
}

function urdfShapes(geoms: PGeom[], frame: Vec3, ind: string): string[] {
  const out: string[] = [];
  for (const g of geoms) {
    const a = vsub(g.from, frame);
    const b = vsub(g.to, frame);
    const L = vnorm(vsub(b, a));
    const r = fmt(g.radius * MM);
    const parts: string[] = [];
    if (L > 1e-9) {
      const mid = vscale(vadd(a, b), 0.5);
      const rpy = rpyZTo(vscale(vsub(b, a), 1 / L));
      parts.push(`<origin xyz="${m3(mid)}" rpy="${fv(rpy)}"/><geometry><cylinder radius="${r}" length="${fmt(L * MM)}"/></geometry>`);
      parts.push(`<origin xyz="${m3(a)}"/><geometry><sphere radius="${r}"/></geometry>`);
      parts.push(`<origin xyz="${m3(b)}"/><geometry><sphere radius="${r}"/></geometry>`);
    } else parts.push(`<origin xyz="${m3(a)}"/><geometry><sphere radius="${r}"/></geometry>`);
    for (const p of parts) {
      out.push(`${ind}<visual>${p}</visual>`);
      if (g.collide) out.push(`${ind}<collision>${p}</collision>`);
    }
  }
  return out;
}

export function toURDF(model: Model): ExportResult {
  const P = buildPlan(model);
  const notes: string[] = [];
  const out: string[] = [];
  const linkNamer = new Namer(['world']);
  const jointNamer = new Namer();
  out.push('<?xml version="1.0"?>');
  out.push(`<robot name="${xmlEscape(P.modelName)}">`);
  out.push(`  <!--
    Exported from the mechanism analysis app: ${commentSafe(model.name ?? '')}
    Units: m, kg, rad. Every link frame sits at the joint point that attaches it to its parent, axes
    parallel to the world in the drawn pose, so the drawn pose is every joint at 0.
    Gravity in the app: ${commentSafe(fv(finiteVec(model.gravity) ? model.gravity : [0, 0, 0]))} m/s^2 (set it in your simulator).
    URDF holds only the tree: joints that close loops, rods, linear actuators and loads are listed
    in the export notes and must be added in the simulator.
  -->`);
  const tiny = P.placeholderMass;
  const tinyI = tiny * (P.thin * MM) ** 2;
  const inertialXml = (mass: number, com: Vec3, I: number[]) =>
    `    <inertial><origin xyz="${m3(com)}"/><mass value="${fmt(mass)}"/><inertia ixx="${fmt(I[0])}" ixy="${fmt(I[1])}" ixz="${fmt(I[2])}" iyy="${fmt(I[4])}" iyz="${fmt(I[5])}" izz="${fmt(I[8])}"/></inertial>`;
  const dummyLink = (name: string) => {
    out.push(`  <link name="${xmlEscape(name)}"> <!-- massless helper link (tiny stand-in mass) -->`);
    out.push(inertialXml(tiny, [0, 0, 0], [tinyI, 0, 0, 0, tinyI, 0, 0, 0, tinyI]));
    out.push('  </link>');
  };
  let anyDummy = false;
  let anyOpenSlide = false;
  let anyHingeLimitless = false;
  const linkOf = new Map<number, string>();
  out.push('  <link name="world"> <!-- Ground -->');
  out.push(...urdfShapes(P.groundGeoms, [0, 0, 0], '    '));
  out.push('  </link>');
  const jointXml = (name: string, type: string, parent: string, child: string, origin: Vec3, axis?: Vec3, limit?: [number, number], appId?: string) => {
    out.push(`  <joint name="${xmlEscape(name)}" type="${type}">${appId ? ` <!-- joint id ${commentSafe(appId)} -->` : ''}`);
    out.push(`    <parent link="${xmlEscape(parent)}"/>`);
    out.push(`    <child link="${xmlEscape(child)}"/>`);
    out.push(`    <origin xyz="${m3(origin)}" rpy="0 0 0"/>`);
    if (axis) out.push(`    <axis xyz="${fv(axis)}"/>`);
    if (limit) out.push(`    <limit lower="${fmt(limit[0])}" upper="${fmt(limit[1])}" effort="0" velocity="0"/>`);
    out.push('  </joint>');
  };
  const reserved = new Set(P.bodies.filter((b) => !b.helper).map((b) => b.name));
  for (const n of reserved) linkNamer.get(n);
  P.bodies.forEach((b, i) => {
    if (b.helper) return;
    linkOf.set(i, b.name);
    const parentName = b.parent < 0 ? 'world' : (linkOf.get(b.parent) as string);
    const pf = b.parent < 0 ? ([0, 0, 0] as Vec3) : P.bodies[b.parent].frame;
    const origin = vsub(b.frame, pf);
    const I = b.inertia;
    out.push(`  <link name="${xmlEscape(b.name)}"> <!-- body id ${commentSafe(b.key)}${b.placeholder ? '; stand-in mass, none in the app' : ''} -->`);
    out.push(inertialXml(b.mass, vsub(b.com, b.frame), I));
    out.push(...urdfShapes(b.geoms, b.frame, '    '));
    out.push('  </link>');
    const j = b.joints;
    const via = b.via;
    const base = via ? (P.jointName.get(via.id) as string) : `${b.name}_free`;
    if (!via) {
      jointXml(jointNamer.get(base), 'floating', 'world', b.name, origin);
    } else if (via.type === 'fixed') {
      jointXml(jointNamer.get(base), 'fixed', parentName, b.name, origin, undefined, undefined, via.id);
    } else if (via.type === 'revolute') {
      const h = j[0];
      if (!h.range) anyHingeLimitless = true;
      jointXml(jointNamer.get(base), h.range ? 'revolute' : 'continuous', parentName, b.name, origin, h.axis, h.range, via.id);
    } else if (via.type === 'prismatic') {
      const s = j[0];
      let lim = s.range;
      if (!lim) {
        anyOpenSlide = true;
        lim = [-1000 * P.size * MM, 1000 * P.size * MM];
      }
      jointXml(jointNamer.get(base), 'prismatic', parentName, b.name, origin, s.axis, lim, via.id);
    } else if (via.type === 'cylindrical') {
      anyDummy = true;
      anyOpenSlide = true;
      anyHingeLimitless = true;
      const mid = linkNamer.get(`${b.name}__slide`);
      dummyLink(mid);
      jointXml(jointNamer.get(`${base}_slide`), 'prismatic', parentName, mid, origin, j[0].axis, [-1000 * P.size * MM, 1000 * P.size * MM], via.id);
      jointXml(jointNamer.get(`${base}_turn`), 'continuous', mid, b.name, [0, 0, 0], j[1].axis, undefined, via.id);
    } else if (via.type === 'spherical') {
      anyDummy = true;
      const lx = linkNamer.get(`${b.name}__ball_x`);
      const ly = linkNamer.get(`${b.name}__ball_y`);
      dummyLink(lx);
      dummyLink(ly);
      jointXml(jointNamer.get(`${base}_x`), 'continuous', parentName, lx, origin, [1, 0, 0], undefined, via.id);
      jointXml(jointNamer.get(`${base}_y`), 'continuous', lx, ly, [0, 0, 0], [0, 1, 0], undefined, via.id);
      jointXml(jointNamer.get(`${base}_z`), 'continuous', ly, b.name, [0, 0, 0], [0, 0, 1], undefined, via.id);
    }
  });
  out.push('</robot>');

  notes.push(...P.notes.filter((n) => !/^(MJCF|Each rod|Each linear actuator|The loop through|Some loads turn)/.test(n)));
  if (anyDummy)
    notes.push('A ball joint is written as three hinges about X, Y and Z, and a slide-and-turn joint as a slider and a hinge, joined by helper links with a tiny stand-in mass.');
  if (anyOpenSlide) notes.push('URDF needs travel limits on a slider; sliders without stops get limits so far away that they are never reached.');
  if (anyHingeLimitless) notes.push('Hinges without travel stops are written as continuous joints.');
  notes.push('URDF effort and speed limits are not known in the app and are written as 0; set them before using the file with a controller.');
  if (norm3(model.gravity) > 0) notes.push(`URDF does not hold gravity; set it in your simulator to ${fv(model.gravity)} m/s².`);
  if (P.bodies.some((b) => b.via && b.via.motor)) notes.push('Motors are not part of URDF; the motor joints are ordinary joints here (add a transmission or controller for them).');
  notes.push(...P.urdfNotes);
  return { text: out.join('\n') + '\n', notes };
}

// ---------------------------------------------------------------------------
// Names, for scripts that compare the exported files with the app's results.

export interface ExportMap {
  /** Exported MJCF body name -> app body id whose pose it takes (helper bodies take their second body's). */
  mjBodies: Record<string, { body: string; helper: boolean; placeholder: boolean; frame: Vec3 }>;
  /** Site name -> the app body that carries it and its drawn position in mm (and the point id if it is a model point). */
  sites: Record<string, { body: string; pos: Vec3; point?: string; role: string }>;
  /** App joint id -> exported joint names (MJCF) and how a loop is closed there. */
  joints: Record<string, { names: string[]; inTree: boolean; closure?: string; equalities: string[] }>;
  /** App link id -> tendon name, and actuator or equality name. */
  links: Record<string, { tendon: string; actuator?: string; equality?: string; length: number }>;
  /** Actuator name -> values key whose number is its control. */
  actuators: Record<string, string>;
  /** App load id -> site and custom numeric name. */
  loads: Record<string, { site: string; numeric: string }>;
  /** URDF joints in file order: how each one's value follows from the app's body poses. */
  urdf: { name: string; kind: string; parent: string; child: string; axis: Vec3; frame: Vec3; appJoint?: string }[];
  /** URDF link name -> app body id. */
  urdfLinks: Record<string, string>;
  placeholderMass: number;
}

export function exportMap(model: Model): ExportMap {
  const P = buildPlan(model);
  const map: ExportMap = { mjBodies: {}, sites: {}, joints: {}, links: {}, actuators: {}, loads: {}, urdf: [], urdfLinks: {}, placeholderMass: P.placeholderMass };
  for (const s of P.groundSites) map.sites[s.name] = { body: GROUND, pos: s.pos, point: s.point, role: s.role };
  for (const b of P.bodies) {
    map.mjBodies[b.name] = { body: b.appBody, helper: b.helper, placeholder: b.placeholder, frame: b.frame };
    for (const s of b.sites) map.sites[s.name] = { body: b.appBody, pos: s.pos, point: s.point, role: s.role };
    for (const j of b.joints) {
      if (!j.appJoint) continue;
      const e = (map.joints[j.appJoint] ??= { names: [], inTree: !b.helper, equalities: [] });
      e.names.push(j.name);
    }
  }
  for (const j of P.treeJoints) map.joints[j.id] ??= { names: [], inTree: true, equalities: [] };
  for (const c of P.cuts) {
    const e = (map.joints[c.joint.id] ??= { names: [], inTree: false, equalities: [] });
    e.inTree = false;
    e.closure = c.kind;
  }
  for (const e of P.equalities) {
    if (map.joints[e.appId]) map.joints[e.appId].equalities.push(e.name);
  }
  for (const t of P.tendons) {
    map.links[t.link.id] = {
      tendon: t.name,
      length: t.length,
      actuator: P.actuators.find((a) => a.tendon === t.name)?.name,
      equality: P.equalities.find((e) => e.tendon === t.name)?.name,
    };
  }
  for (const a of P.actuators) map.actuators[a.name] = a.appKey;
  for (const l of P.loads) map.loads[l.load.id] = { site: l.site, numeric: l.numeric };
  // URDF joints, mirroring toURDF.
  const text = toURDF(model).text;
  const jointRe = /<joint name="([^"]*)" type="([^"]*)">/g;
  const names: string[] = [];
  for (let m = jointRe.exec(text); m; m = jointRe.exec(text)) names.push(m[1].replace(/&quot;/g, '"').replace(/&apos;/g, "'").replace(/&lt;/g, '<').replace(/&gt;/g, '>').replace(/&amp;/g, '&'));
  let k = 0;
  const parentBody = (b: PBody) => (b.parent < 0 ? GROUND : P.bodies[b.parent].appBody);
  for (const b of P.bodies) {
    if (b.helper) continue;
    map.urdfLinks[b.name] = b.appBody;
    const via = b.via;
    const base = { parent: parentBody(b), child: b.appBody, frame: b.frame, appJoint: via?.id };
    const push = (kind: string, axis: Vec3) => map.urdf.push({ name: names[k++] ?? '', kind, axis, ...base });
    if (!via) push('free', [0, 0, 1]);
    else if (via.type === 'fixed') push('fixed', [0, 0, 1]);
    else if (via.type === 'revolute') push('hinge', b.joints[0].axis);
    else if (via.type === 'prismatic') push('slide', b.joints[0].axis);
    else if (via.type === 'cylindrical') {
      push('slide', b.joints[0].axis);
      push('hinge', b.joints[1].axis);
    } else if (via.type === 'spherical') {
      push('ball_x', [1, 0, 0]);
      push('ball_y', [0, 1, 0]);
      push('ball_z', [0, 0, 1]);
    }
  }
  return map;
}
