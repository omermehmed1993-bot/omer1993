import { GROUND, type Model } from './types';

const ground = { id: GROUND, name: 'Ground', mass: 0 };

/** One revolute joint lifted by a linear actuator, with a payload at the tip. */
export function armPreset(): Model {
  return {
    name: 'Arm joint with linear actuator',
    points: [
      { id: 'pS', name: 'Shoulder pivot', pos: [0, 0, 0] },
      { id: 'pT', name: 'Arm tip', pos: [600, 0, 0] },
      { id: 'pC', name: 'Arm centre of mass', pos: [300, 0, 0] },
      { id: 'pB', name: 'Actuator base mount', pos: [130, 0, -330] },
      { id: 'pM', name: 'Actuator arm mount', pos: [170, 0, -10] },
    ],
    bodies: [ground, { id: 'arm', name: 'Arm', mass: 3, com: 'pC' }],
    joints: [
      { id: 'jS', name: 'Shoulder', type: 'revolute', bodyA: GROUND, bodyB: 'arm', point: 'pS', axis: [0, -1, 0] },
    ],
    links: [{ id: 'act', name: 'Actuator', kind: 'actuator', bodyA: GROUND, pointA: 'pB', bodyB: 'arm', pointB: 'pM' }],
    loads: [{ id: 'payload', name: 'Payload', body: 'arm', point: 'pT', force: [0, 0, -100] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jS' }, from: -20, to: 60, steps: 40 },
    optimization: {
      variables: [
        { point: 'pB', axis: 0, min: 20, max: 300 },
        { point: 'pB', axis: 2, min: -350, max: -100 },
        { point: 'pM', axis: 0, min: 100, max: 450 },
        { point: 'pM', axis: 2, min: -80, max: 0 },
      ],
      objective: { metric: 'link:act', aggregate: 'peak', goal: 'min' },
      constraints: [{ metric: 'length:act', aggregate: 'ratio', op: '<=', limit: 1.8 }],
    },
  };
}

/** Hip motor and a knee driven by a linear actuator, loaded by a ground reaction at the foot. */
export function legPreset(): Model {
  return {
    name: 'Leg with knee actuator',
    points: [
      { id: 'pH', name: 'Hip pivot', pos: [0, 0, 0] },
      { id: 'pK', name: 'Knee pivot', pos: [150, 0, -260] },
      { id: 'pF', name: 'Foot', pos: [0, 0, -520] },
      { id: 'pTA', name: 'Actuator thigh mount', pos: [-10, 0, -40] },
      { id: 'pSA', name: 'Actuator shank mount', pos: [60, 0, -295] },
      { id: 'pTC', name: 'Thigh centre of mass', pos: [75, 0, -130] },
      { id: 'pSC', name: 'Shank centre of mass', pos: [75, 0, -390] },
    ],
    bodies: [
      ground,
      { id: 'thigh', name: 'Thigh', mass: 1.5, com: 'pTC' },
      { id: 'shank', name: 'Shank', mass: 1, com: 'pSC' },
    ],
    joints: [
      { id: 'jH', name: 'Hip', type: 'revolute', bodyA: GROUND, bodyB: 'thigh', point: 'pH', axis: [0, 1, 0], motor: true },
      { id: 'jK', name: 'Knee', type: 'revolute', bodyA: 'thigh', bodyB: 'shank', point: 'pK', axis: [0, 1, 0] },
    ],
    links: [
      { id: 'knee', name: 'Knee actuator', kind: 'actuator', bodyA: 'thigh', pointA: 'pTA', bodyB: 'shank', pointB: 'pSA' },
    ],
    loads: [{ id: 'grf', name: 'Ground reaction', body: 'shank', point: 'pF', force: [0, 0, 250] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jK' }, from: -35, to: 35, steps: 50 },
    optimization: {
      variables: [
        { point: 'pTA', axis: 0, min: -40, max: 80 },
        { point: 'pTA', axis: 2, min: -150, max: -20 },
        { point: 'pSA', axis: 0, min: 20, max: 140 },
        { point: 'pSA', axis: 2, min: -400, max: -280 },
      ],
      objective: { metric: 'link:knee', aggregate: 'peak', goal: 'min' },
      constraints: [{ metric: 'length:knee', aggregate: 'ratio', op: '<=', limit: 1.6 }],
    },
  };
}

/** A gripper finger closed by a sliding actuator through a push rod. */
export function gripperPreset(): Model {
  return {
    name: 'Gripper finger with slider',
    points: [
      { id: 'pP', name: 'Finger pivot', pos: [0, 0, 0] },
      { id: 'pF', name: 'Fingertip', pos: [-10, 0, 110] },
      { id: 'pD', name: 'Finger drive point', pos: [30, 0, 20] },
      { id: 'pR', name: 'Slider rod end', pos: [45, 0, -35] },
      { id: 'pG', name: 'Slider guide', pos: [45, 0, -50] },
    ],
    bodies: [ground, { id: 'finger', name: 'Finger', mass: 0 }, { id: 'slider', name: 'Slider', mass: 0 }],
    joints: [
      { id: 'jP', name: 'Finger pivot', type: 'revolute', bodyA: GROUND, bodyB: 'finger', point: 'pP', axis: [0, 1, 0] },
      { id: 'jG', name: 'Slider', type: 'prismatic', bodyA: GROUND, bodyB: 'slider', point: 'pG', axis: [0, 0, 1], motor: true },
    ],
    links: [{ id: 'rod', name: 'Push rod', kind: 'rod', bodyA: 'slider', pointA: 'pR', bodyB: 'finger', pointB: 'pD' }],
    loads: [{ id: 'grip', name: 'Grip reaction', body: 'finger', point: 'pF', force: [30, 0, 0] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'jP' }, from: 0, to: -20, steps: 40 },
    optimization: {
      variables: [
        { point: 'pD', axis: 0, min: 10, max: 60 },
        { point: 'pD', axis: 2, min: -10, max: 50 },
        { point: 'pR', axis: 2, min: -60, max: -10 },
      ],
      objective: { metric: 'motor:jG', aggregate: 'peak', goal: 'min' },
      constraints: [{ metric: 'coord:jG', aggregate: 'range', op: '<=', limit: 14 }],
    },
  };
}

/** A spatial crank and rocker: motor on a vertical axis, output on a horizontal axis, ball-ended coupler. */
export function spatialPreset(): Model {
  return {
    name: 'Spatial crank and rocker',
    points: [
      { id: 'pO', name: 'Crank pivot', pos: [0, 0, 0] },
      { id: 'pA', name: 'Crank pin', pos: [30, 0, 0] },
      { id: 'pQ', name: 'Rocker pivot', pos: [0, 200, 40] },
      { id: 'pB', name: 'Rocker pin', pos: [0, 200, 120] },
      { id: 'pE', name: 'Rocker output', pos: [0, 200, 190] },
    ],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'rocker', name: 'Rocker', mass: 0 }],
    joints: [
      { id: 'jO', name: 'Crank', type: 'revolute', bodyA: GROUND, bodyB: 'crank', point: 'pO', axis: [0, 0, 1], motor: true },
      { id: 'jQ', name: 'Rocker', type: 'revolute', bodyA: GROUND, bodyB: 'rocker', point: 'pQ', axis: [1, 0, 0] },
    ],
    links: [{ id: 'coupler', name: 'Coupler', kind: 'rod', bodyA: 'crank', pointA: 'pA', bodyB: 'rocker', pointB: 'pB' }],
    loads: [{ id: 'out', name: 'Output load', body: 'rocker', point: 'pE', force: [0, 60, 0] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'jO' }, from: 0, to: 360, steps: 72 },
    optimization: {
      variables: [
        { point: 'pB', axis: 1, min: 170, max: 230 },
        { point: 'pB', axis: 2, min: 80, max: 170 },
        { point: 'pA', axis: 0, min: 20, max: 45 },
      ],
      objective: { metric: 'motor:jO', aggregate: 'peak', goal: 'min' },
      constraints: [{ metric: 'coord:jQ', aggregate: 'range', op: '>=', limit: 30 }],
    },
  };
}

/** Boom, stick and bucket with three hydraulic cylinders and a bucket linkage. */
export function excavatorPreset(): Model {
  const y: [number, number, number] = [0, 1, 0];
  return {
    name: 'Excavator arm with three cylinders',
    points: [
      { id: 'BO', name: 'Boom foot', pos: [0, 0, 0] },
      { id: 'BCG', name: 'Boom cylinder base', pos: [300, 0, -250] },
      { id: 'BCB', name: 'Boom cylinder mount', pos: [1100, 0, 500] },
      { id: 'BS', name: 'Stick pivot', pos: [2800, 0, 1400] },
      { id: 'SCB', name: 'Stick cylinder base', pos: [1600, 0, 1300] },
      { id: 'SCS', name: 'Stick cylinder mount', pos: [2900, 0, 1900] },
      { id: 'SB', name: 'Bucket pivot', pos: [3300, 0, -200] },
      { id: 'KCS', name: 'Bucket cylinder base', pos: [2950, 0, 1500] },
      { id: 'RKS', name: 'Rocker pivot', pos: [3150, 0, 300] },
      { id: 'RKP', name: 'Rocker pin', pos: [3450, 0, 350] },
      { id: 'BKP', name: 'Bucket link pin', pos: [3550, 0, -50] },
      { id: 'TOOTH', name: 'Bucket tooth', pos: [3000, 0, -700] },
      { id: 'CBOOM', name: 'Boom centre of mass', pos: [1500, 0, 900] },
      { id: 'CSTICK', name: 'Stick centre of mass', pos: [3050, 0, 700] },
      { id: 'CBUCKET', name: 'Bucket centre of mass', pos: [3250, 0, -450] },
    ],
    bodies: [
      ground,
      { id: 'boom', name: 'Boom', mass: 900, com: 'CBOOM' },
      { id: 'stick', name: 'Stick', mass: 400, com: 'CSTICK' },
      { id: 'bucket', name: 'Bucket', mass: 250, com: 'CBUCKET' },
      { id: 'rocker', name: 'Rocker', mass: 0 },
    ],
    joints: [
      { id: 'boomPivot', name: 'Boom foot', type: 'revolute', bodyA: GROUND, bodyB: 'boom', point: 'BO', axis: y },
      { id: 'stickPivot', name: 'Stick pivot', type: 'revolute', bodyA: 'boom', bodyB: 'stick', point: 'BS', axis: y },
      { id: 'bucketPivot', name: 'Bucket pivot', type: 'revolute', bodyA: 'stick', bodyB: 'bucket', point: 'SB', axis: y },
      { id: 'rockerPivot', name: 'Rocker pivot', type: 'revolute', bodyA: 'stick', bodyB: 'rocker', point: 'RKS', axis: y },
    ],
    links: [
      { id: 'boomCyl', name: 'Boom cylinder', kind: 'actuator', bodyA: GROUND, pointA: 'BCG', bodyB: 'boom', pointB: 'BCB' },
      { id: 'stickCyl', name: 'Stick cylinder', kind: 'actuator', bodyA: 'boom', pointA: 'SCB', bodyB: 'stick', pointB: 'SCS' },
      { id: 'bucketCyl', name: 'Bucket cylinder', kind: 'actuator', bodyA: 'stick', pointA: 'KCS', bodyB: 'rocker', pointB: 'RKP' },
      { id: 'bucketRod', name: 'Bucket link', kind: 'rod', bodyA: 'rocker', pointA: 'RKP', bodyB: 'bucket', pointB: 'BKP' },
    ],
    loads: [{ id: 'dig', name: 'Digging force', body: 'bucket', point: 'TOOTH', force: [8000, 0, 12000] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'link', id: 'bucketCyl' }, from: -150, to: 150, steps: 20 },
    optimization: {
      variables: [
        { point: 'RKP', axis: 0, min: 3300, max: 3650 },
        { point: 'RKP', axis: 2, min: 250, max: 550 },
        { point: 'BKP', axis: 0, min: 3450, max: 3700 },
        { point: 'BKP', axis: 2, min: -200, max: 50 },
      ],
      objective: { metric: 'link:bucketCyl', aggregate: 'peak', goal: 'min' },
      constraints: [
        { metric: 'coord:bucketPivot', aggregate: 'range', op: '>=', limit: 60 },
        { metric: 'length:bucketCyl', aggregate: 'ratio', op: '<=', limit: 1.6 },
      ],
    },
  };
}

/** A platform carried by six linear actuators (Stewart platform). */
export function platformPreset(): Model {
  const deg = Math.PI / 180;
  const baseAngles = [-15, 15, 105, 135, 225, 255];
  const topAngles = [-45, 45, 75, 165, 195, 285];
  const round = (v: number) => Math.round(v * 1000) / 1000;
  const points: Model['points'] = [];
  const links: Model['links'] = [];
  for (let i = 0; i < 6; i++) {
    points.push({ id: `B${i}`, name: `Base mount ${i + 1}`, pos: [round(300 * Math.cos(baseAngles[i] * deg)), round(300 * Math.sin(baseAngles[i] * deg)), 0] });
    points.push({ id: `T${i}`, name: `Platform mount ${i + 1}`, pos: [round(180 * Math.cos(topAngles[i] * deg)), round(180 * Math.sin(topAngles[i] * deg)), 400] });
    links.push({ id: `leg${i}`, name: `Actuator ${i + 1}`, kind: 'actuator', bodyA: GROUND, pointA: `B${i}`, bodyB: 'platform', pointB: `T${i}` });
  }
  points.push({ id: 'COM', name: 'Platform centre of mass', pos: [10, -5, 420] }, { id: 'Q', name: 'Tool point', pos: [60, 40, 430] });
  return {
    name: 'Platform on six actuators',
    points,
    bodies: [ground, { id: 'platform', name: 'Platform', mass: 12, com: 'COM' }],
    joints: [],
    links,
    loads: [{ id: 'tool', name: 'Tool force', body: 'platform', point: 'Q', force: [40, 25, -150] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'link', id: 'leg0' }, from: -40, to: 40, steps: 16 },
    optimization: {
      variables: [
        { point: 'B0', axis: 0, min: 200, max: 380 },
        { point: 'B0', axis: 1, min: -200, max: 0 },
        { point: 'T0', axis: 0, min: 60, max: 200 },
        { point: 'T0', axis: 1, min: -200, max: -60 },
      ],
      objective: { metric: 'link:leg0', aggregate: 'peak', goal: 'min' },
      constraints: [],
    },
  };
}

export const PRESETS: { id: string; make: () => Model }[] = [
  { id: 'arm', make: armPreset },
  { id: 'leg', make: legPreset },
  { id: 'gripper', make: gripperPreset },
  { id: 'spatial', make: spatialPreset },
  { id: 'excavator', make: excavatorPreset },
  { id: 'platform', make: platformPreset },
];
