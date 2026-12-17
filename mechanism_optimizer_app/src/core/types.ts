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
  optimization: OptConfig;
}

export interface Issue {
  level: 'error' | 'warning';
  message: string;
}

export interface SeriesInfo {
  key: string; // 'link:<id>' | 'motor:<id>' | 'reaction:<id>' | 'moment:<id>' | 'length:<id>' | 'coord:<id>'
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
  values: Record<string, number>;
  /**
   * Per joint id: the force (N) and moment (N·mm) the joint applies to its
   * second body, at that body's joint point, in world axes. The first body
   * gets the opposite. A motor's own torque or force is not included here.
   */
  wrenches: Record<string, Wrench>;
  poses: BodyPose[]; // one per moving body, in SweepResult.bodyIds order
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
}
