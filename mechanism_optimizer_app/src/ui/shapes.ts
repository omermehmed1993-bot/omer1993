// Imported CAD shapes as the interface keeps them: a short description of each
// travels with the model, the triangles stay in the shape store.
import {
  GROUND,
  combineMass,
  massFromMesh,
  meshProperties,
  type Feature,
  type Mesh,
  type MeshProperties,
  type Model,
  type Vec3,
} from '../core';
import { uid } from './format';

export interface ShapeMeta {
  id: string;
  name: string;
  /** The part the shape moves with (Ground: it stands still). */
  body: string;
  /** kg/m³, for the mass of the shape. */
  density: number;
  visible: boolean;
  triangles: number;
  /** mm³ */
  volume: number;
  /** Centre of the enclosed volume in the drawn position, mm. */
  centroid: Vec3;
  /** Inertia of the volume about its centre for unit density, mm^5: Ixx, Iyy, Izz and the matrix entries Ixy, Ixz, Iyz. */
  inertia: number[];
  closed: boolean;
  openEdges: number;
  /** Size of the box around it, mm. */
  size: Vec3;
}

export const MATERIALS: { name: string; density: number }[] = [
  { name: 'Steel', density: 7850 },
  { name: 'Stainless steel', density: 8000 },
  { name: 'Aluminium', density: 2700 },
  { name: 'Titanium', density: 4430 },
  { name: 'Brass', density: 8500 },
  { name: 'Plastic (ABS, PLA)', density: 1100 },
  { name: 'Nylon', density: 1150 },
  { name: 'Carbon fibre laminate', density: 1600 },
];

let counter = 0;
/** An id no other shape of this browser has: stored meshes are kept under it across visits. */
export const newShapeId = (): string => `s${Date.now().toString(36)}${(counter++).toString(36)}`;

export function describeShape(id: string, mesh: Mesh, body: string, density: number): ShapeMeta {
  const p: MeshProperties = meshProperties(mesh);
  return {
    id,
    name: mesh.name || 'Shape',
    body,
    density,
    visible: true,
    triangles: p.triangles,
    volume: p.volume,
    centroid: p.centroid,
    inertia: [...p.inertia],
    closed: p.closed,
    openEdges: p.openEdges,
    size: [p.bounds.max[0] - p.bounds.min[0], p.bounds.max[1] - p.bounds.min[1], p.bounds.max[2] - p.bounds.min[2]],
  };
}

/** Mass (kg), centre of mass (mm) and inertia (kg·m²) of one shape at its density. */
export function shapeMass(s: ShapeMeta): { mass: number; com: Vec3; inertia: number[] } {
  return massFromMesh({ volume: s.volume, centroid: s.centroid, inertia: s.inertia as MeshProperties['inertia'] }, s.density);
}

/** Whether a shape has a mass that can be relied on: a closed surface with a volume and a density. */
export const hasMass = (s: ShapeMeta): boolean => s.closed && s.volume > 0 && s.density > 0;

/**
 * The shapes on a part taken together, or null when none of them has a mass. A surface that is not
 * closed encloses no volume (the number worked out for it depends on where it is measured from), so it
 * is left out.
 */
export function bodyMassFromShapes(shapes: ShapeMeta[], body: string): { mass: number; com: Vec3; inertia: number[] } | null {
  return combineMass(shapes.filter((s) => s.body === body && hasMass(s)).map(shapeMass));
}

const round = (v: number, digits = 6) => Number(v.toPrecision(digits));
/**
 * A position to a ten-thousandth of a millimetre. The corners of a shape are kept as 32-bit numbers,
 * which are good to about 0.00002 mm at 150 mm from the origin: digits beyond this are noise, and a
 * hole drawn at 150 would otherwise be stored as 149.999998.
 */
const tidyPos = (p: Vec3): Vec3 => [Math.round(p[0] * 1e4) / 1e4 + 0, Math.round(p[1] * 1e4) / 1e4 + 0, Math.round(p[2] * 1e4) / 1e4 + 0];
/** A direction without the same noise. */
const tidyDir = (p: Vec3): Vec3 => [Math.round(p[0] * 1e6) / 1e6 + 0, Math.round(p[1] * 1e6) / 1e6 + 0, Math.round(p[2] * 1e6) / 1e6 + 0];

/** Whether anything but the point list and `exceptBody`'s centre of mass refers to the point. */
function pointUsedElsewhere(model: Model, pointId: string, exceptBody: string): boolean {
  const rest = { ...model, points: [], bodies: model.bodies.map((b) => (b.id === exceptBody ? { ...b, com: undefined, name: '' } : { ...b, name: '' })) };
  return JSON.stringify(rest, (key, value: unknown) => (key === 'name' ? undefined : value)).includes(JSON.stringify(pointId));
}

/**
 * The model with the part's mass, centre of mass and inertia taken from its shapes. The centre of
 * mass is a point of its own: the part's present centre-of-mass point is moved when nothing else uses
 * it, otherwise a new one is made, so that no joint, rod or load shifts.
 */
export function withMassFromShapes(model: Model, shapes: ShapeMeta[], bodyId: string): Model {
  const got = bodyMassFromShapes(shapes, bodyId);
  const body = model.bodies.find((b) => b.id === bodyId);
  if (!got || !body || bodyId === GROUND) return model;
  const pos = tidyPos(got.com);
  const mine = body.com !== undefined && model.points.some((p) => p.id === body.com) && !pointUsedElsewhere(model, body.com, bodyId) ? body.com : null;
  const comId = mine ?? uid('com_', model.points.map((p) => p.id));
  const taken = new Set(model.points.map((p) => p.name));
  let label = `${body.name} centre of mass`;
  if (taken.has(label)) label = `${body.name} centre of mass (from shapes)`;
  for (let n = 2; taken.has(label); n++) label = `${body.name} centre of mass (from shapes ${n})`;
  const same = (a: Vec3, b: Vec3) => a.every((v, i) => v === b[i]);
  const points = mine
    ? model.points.map((p) => (p.id === comId && !same(p.pos, pos) ? { ...p, pos } : p))
    : [...model.points, { id: comId, name: label, pos }];
  // products that are rounding noise against the moments are zero
  const top = Math.max(got.inertia[0], got.inertia[1], got.inertia[2]);
  const inertia = got.inertia.map((v, i) => (i >= 3 && Math.abs(v) < 1e-9 * top ? 0 : round(v)));
  return {
    ...model,
    points,
    bodies: model.bodies.map((b) => (b.id === bodyId ? { ...b, mass: round(got.mass), com: comId, inertia: inertia.slice(3).every((v) => v === 0) ? inertia.slice(0, 3) : inertia } : b)),
  };
}

/** Whether the part's mass, centre of mass and inertia are what its shapes give now. */
export function massInUse(model: Model, shapes: ShapeMeta[], bodyId: string): boolean {
  const body = model.bodies.find((b) => b.id === bodyId);
  if (!body || !bodyMassFromShapes(shapes, bodyId)) return false;
  const next = withMassFromShapes(model, shapes, bodyId);
  const after = next.bodies.find((b) => b.id === bodyId);
  if (!after || JSON.stringify(after) !== JSON.stringify(body)) return false;
  const before = model.points.find((p) => p.id === after.com);
  const moved = next.points.find((p) => p.id === after.com);
  return !!before && !!moved && before.pos.every((v, i) => v === moved.pos[i]);
}

/** A name for a new part that no part has yet. */
export function freeBodyName(model: Model, name: string): string {
  const taken = new Set(model.bodies.map((b) => b.name));
  let label = name;
  for (let n = 2; taken.has(label); n++) label = `${name} ${n}`;
  return label;
}

/** The model with one more point at `pos`, and that point's id. */
export function withPoint(model: Model, name: string, pos: Vec3): { model: Model; id: string } {
  const id = uid('p', model.points.map((p) => p.id));
  const taken = new Set(model.points.map((p) => p.name));
  let label = name;
  for (let n = 2; taken.has(label); n++) label = `${name} ${n}`;
  return { model: { ...model, points: [...model.points, { id, name: label, pos: tidyPos(pos) }] }, id };
}

/** The model with a hinge between Ground and `body` at an existing point, about `axis`. */
export function withHinge(model: Model, name: string, body: string, point: string, axis: Vec3): Model {
  const id = uid('j', model.joints.map((j) => j.id));
  return {
    ...model,
    joints: [...model.joints, { id, name, type: 'revolute', bodyA: GROUND, bodyB: body, point, axis: tidyDir(axis) }],
  };
}

const mm = (v: number) => String(Number(v.toPrecision(5)));
const dir = (a: Vec3) => `(${a.map((v) => String(Number(v.toFixed(3)))).join(', ')})`;

/** What was found under a click on a shape, in words. */
export function featureText(f: Feature): string {
  if (f.kind === 'cylinder') return `Round face (hole or pin), diameter ${mm(2 * f.radius)} mm, ${mm(f.length)} mm long, axis ${dir(f.axis)}`;
  if (f.kind === 'plane') return `Flat face, facing ${dir(f.axis)}`;
  if (f.kind === 'sphere') return `Ball-shaped face, diameter ${mm(2 * f.radius)} mm`;
  return 'Curved face';
}
