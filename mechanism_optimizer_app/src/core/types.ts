// Model schema. Units: length mm, force N, mass kg, gravity m/s^2.
// Every hardpoint is a named 3D point given in world coordinates at the
// design configuration (the pose in which the mechanism is drawn).

export type Vec3 = [number, number, number];

export const GROUND = 'ground';

export interface Point {
  id: string;
  name: string;
  pos: Vec3;
}

export interface Body {
  id: string; // the fixed body has id GROUND
  name: string;
  mass: number; // kg, 0 = weightless
  com?: string; // point id of the centre of mass; centroid of the body's points if absent
  /** Radius (mm) of the round bars the part is made of for the clearance check. Absent or 0: not checked. */
  radius?: number;
  /** Ids of further points on the part that give it its outline (besides joints, mounts and load points). */
  shape?: string[];
  /**
   * The part's own bars for the clearance check, each between two point ids. When given they replace the
   * default (a bar from the middle of the part to each of its points).
   */
  bars?: [string, string][];
  /**
   * Inertia about the centre of mass, kg·m², in the world directions of the
   * drawn position: [Ixx, Iyy, Izz], or [Ixx, Iyy, Izz, Ixy, Ixz, Iyz] with
   * the off-diagonal entries of the inertia matrix (Ixy = -sum of m x y, and
   * so on). Absent: estimated from the part's bars. Used only when the motion
   * has a duration.
   */
  inertia?: number[];
}

export type JointType = 'revolute' | 'spherical' | 'prismatic' | 'cylindrical' | 'fixed';

export interface Joint {
  id: string;
  name: string;
  type: JointType;
  bodyA: string;
  bodyB: string;
  point: string;
  axis: Vec3; // used by revolute, prismatic, cylindrical
  motor?: boolean; // revolute or prismatic: the joint is actuated and its effort is reported
  /** Travel stops of a hinge (deg) or a slide (mm), measured from the drawn position. Either end may be left open. */
  limits?: { min?: number; max?: number };
  /** Dry friction in the joint: coefficient, and the pin or ball radius (mm) it acts at. A slide needs no radius. */
  friction?: Friction;
}

export interface Friction {
  mu: number;
  radius?: number;
}

// A two-force member between a point on body A and a point on body B.
// 'rod' has fixed length; 'actuator' is a linear actuator whose length can change.
export interface Link {
  id: string;
  name: string;
  kind: 'rod' | 'actuator';
  bodyA: string;
  pointA: string;
  bodyB: string;
  pointB: string;
  /** Actuators only: shortest and longest length (mm). Either may be left open. */
  minLength?: number;
  maxLength?: number;
  /** Radius (mm) of the member for the clearance check. Absent or 0: not checked. */
  radius?: number;
  /** Dry friction in the bearings at both ends: coefficient and bearing radius (mm). */
  friction?: Friction;
}

export interface Load {
  id: string;
  name: string;
  body: string;
  point: string;
  force: Vec3; // N, world direction
  follow?: boolean; // true: the direction rotates with the body
}

// What is moved through its range. 'joint' sweeps a revolute angle (deg) or a
// prismatic travel (mm); 'link' sweeps an actuator's extension (mm). All values
// are measured from the design configuration.
export interface Sweep {
  driver: { kind: 'joint' | 'link'; id: string };
  from: number;
  to: number;
  steps: number;
  /** Which of its two ways the mechanism leaves a dead-centre drawn position. Default 1. */
  fold?: 1 | -1;
}

export type Aggregate = 'peak' | 'max' | 'min' | 'mean' | 'range' | 'ratio' | 'start' | 'end';

export interface Criterion {
  metric: string; // a series key, see SeriesInfo
  aggregate: Aggregate;
}

export interface DesignVar {
  point: string;
  axis: 0 | 1 | 2;
  min: number;
  max: number;
}

export interface OptConstraint extends Criterion {
  op: '<=' | '>=';
  limit: number;
}

export interface OptConfig {
  variables: DesignVar[];
  objective: Criterion & { goal: 'min' | 'max' };
  constraints: OptConstraint[];
}

export interface Model {
  name: string;
  points: Point[];
  bodies: Body[];
  joints: Joint[];
  links: Link[];
  loads: Load[];
  gravity: Vec3;
  sweep: Sweep;
  /** How fast the range of motion is run through. Absent: slowly (static forces only). */
  motion?: Motion;
  optimization: OptConfig;
}

export interface Motion {
  time: number; // seconds for the move from the start to the end of the range
  profile: 'constant' | 'smooth'; // constant speed, or starting and ending at rest
}

export interface Issue {
  level: 'error' | 'warning';
  message: string;
}

export interface SeriesInfo {
  key: string; // 'link:<id>' | 'motor:<id>' | 'reaction:<id>' | 'moment:<id>' | 'length:<id>' | 'coord:<id>' | 'clearance:min' | 'time' | 'speed:<effort key>' | 'power:<effort key>' | 'friction:<effort key>' | 'withfriction:<effort key>'
  label: string;
  unit: string;
  group: 'effort' | 'member' | 'reaction' | 'geometry';
}

export interface BodyPose {
  p: Vec3; // world position of the body origin
  R: number[]; // 3x3 rotation, row-major
}

export interface StepResult {
  s: number; // driver value in user units (deg or mm)
  ok: boolean; // the pose was reached
  balanced: boolean; // the loads are carried (no loaded free motion)
  past: string[]; // series keys ('coord:<id>', 'length:<id>') that are beyond their travel stops here
  values: Record<string, number>;
  /**
   * Per joint id: the force (N) and moment (N·mm) the joint applies to its
   * second body, at that body's joint point, in world axes. The first body
   * gets the opposite. A motor's own torque or force is not included here.
   */
  wrenches: Record<string, Wrench>;
  poses: BodyPose[]; // one per moving body, in SweepResult.bodyIds order
  /** The two parts nearest each other here, when a clearance check is on and the position was reached. */
  closest?: ClosestPair | null;
}

export interface Wrench {
  force: Vec3;
  moment: Vec3;
}

export interface Analysis {
  dof: number; // freedoms with every actuator and motor free
  dofLocked: number; // freedoms left with every actuator and motor held
  redundant: number; // joint and rod constraints that repeat what others already enforce
  followers: string[]; // ids of actuators and motors that move with the driver instead of holding position
  alternatives: string[]; // held actuators and motors that could have been let go in place of a follower
  shared: string[]; // actuators and motors whose position the held ones already decide (their load share is not unique)
  idle: string[]; // actuators and motors the joints alone hold fixed (their force is not determined)
  free: number; // freedoms that neither the driver nor a held actuator controls during the motion
  repeatedActuators: number; // actuators and motors that act on a motion others already control
  /** Series keys whose values are one of several possible answers (constraints repeat each other). */
  notUnique: string[];
  /** Set when the drawn position is a dead centre of the driver: what is shown, in words. */
  deadCentre: string | null;
}

/** How one joint or actuator with travel stops fared over the range of motion. */
export interface TravelCheck {
  key: string; // series key: 'coord:<id>' or 'length:<id>'
  label: string;
  unit: string;
  min?: number;
  max?: number;
  low: number; // lowest and highest value over the positions reached
  high: number;
  excess: number; // how far it goes past a stop, 0 if it stays inside
  count: number; // positions beyond a stop
}

export interface SweepResult {
  ok: boolean;
  issues: Issue[];
  analysis: Analysis | null;
  series: SeriesInfo[];
  steps: StepResult[];
  bodyIds: string[]; // moving bodies
  origins: Vec3[]; // design-configuration origin of each moving body
  driverLabel: string;
  driverUnit: string;
  travel: TravelCheck[]; // one entry per joint or actuator that has travel stops
  clearance: ClearancePair[]; // one entry per pair of parts that is checked, closest first
}

/** How close two parts come over the motion. Parts are named 'body:<id>' or 'link:<id>'. */
export interface ClearancePair {
  a: string;
  b: string;
  nameA: string;
  nameB: string;
  min: number; // smallest clearance over the positions reached, mm; negative: they overlap
  step: number; // index of the position where it occurs
  overlaps: number; // positions at which the two overlap
}

export interface ClosestPair {
  a: string;
  b: string;
  clearance: number;
  from: Vec3; // the two nearest points, on the surfaces of the bars
  to: Vec3;
}
