import { describe, expect, test } from 'vitest';
import { GROUND, armPreset, meshProperties, runSweep, validateModel, type Mesh, type Model } from '../src/core';
import { bodyMassFromShapes, describeShape, featureText, freeBodyName, hasMass, massInUse, shapeMass, withHinge, withMassFromShapes, withPoint } from '../src/ui/shapes';

/** A box from (x0, y0, z0) to (x1, y1, z1) as twelve triangles. */
function box(name: string, a: [number, number, number], b: [number, number, number]): Mesh {
  const [x0, y0, z0] = a;
  const [x1, y1, z1] = b;
  const positions = new Float32Array([x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0, x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1]);
  const indices = new Uint32Array([0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7]);
  return { name, positions, indices };
}

describe('mass of a part from its shapes', () => {
  test('one steel block: mass = density x volume, centre in the middle, inertia of a block', () => {
    // 600 x 40 x 20 mm of steel along the arm of the arm example
    const mesh = box('Arm block', [0, -20, -10], [600, 20, 10]);
    expect(meshProperties(mesh).closed).toBe(true);
    const shape = describeShape('s1', mesh, 'arm', 7850);
    const m = 0.6 * 0.04 * 0.02 * 7850;
    expect(shapeMass(shape).mass).toBeCloseTo(m, 9); // 3.768 kg
    const before = armPreset();
    const after = withMassFromShapes(before, [shape], 'arm');
    const arm = after.bodies.find((b) => b.id === 'arm')!;
    expect(arm.mass).toBeCloseTo(m, 5);
    const com = after.points.find((p) => p.id === arm.com)!;
    expect(com.pos).toEqual([300, 0, 0]);
    expect(com.name).toBe('Arm centre of mass');
    // every other point is where it was
    for (const p of before.points) expect(after.points.find((q) => q.id === p.id)!.pos).toEqual(p.pos);
    expect(arm.inertia!.length).toBe(3); // a block along the axes has no products
    expect(arm.inertia![0]).toBeCloseTo((m * (0.04 ** 2 + 0.02 ** 2)) / 12, 8);
    expect(arm.inertia![1]).toBeCloseTo((m * (0.6 ** 2 + 0.02 ** 2)) / 12, 6);
    expect(arm.inertia![2]).toBeCloseTo((m * (0.6 ** 2 + 0.04 ** 2)) / 12, 6);
    expect(validateModel(after).filter((i) => i.level === 'error')).toEqual([]);
    // the weight now shows in the forces: the actuator holds the payload and the block
    const res = runSweep(after);
    expect(res.steps.every((s) => s.ok && s.balanced)).toBe(true);
  });

  test('the centre-of-mass point of the part is moved when nothing else uses it, and no second one appears', () => {
    const mesh = box('Arm block', [0, -20, -10], [800, 20, 10]);
    const before = armPreset();
    const own = before.bodies.find((b) => b.id === 'arm')!.com!;
    const after = withMassFromShapes(before, [describeShape('s1', mesh, 'arm', 7850)], 'arm');
    expect(after.points.length).toBe(before.points.length);
    expect(after.bodies.find((b) => b.id === 'arm')!.com).toBe(own);
    expect(after.points.find((p) => p.id === own)!.pos).toEqual([400, 0, 0]);
    expect(after.points.filter((p) => p.name === 'Arm centre of mass')).toHaveLength(1);
  });

  test('a centre-of-mass point that a load also acts at stays where it is: a new point is made, under a name of its own', () => {
    const mesh = box('Arm block', [0, -20, -10], [800, 20, 10]);
    const before = armPreset();
    const own = before.bodies.find((b) => b.id === 'arm')!.com!;
    before.loads.push({ ...before.loads[0], id: 'extra', name: 'Extra', point: own });
    const first = withMassFromShapes(before, [describeShape('s1', mesh, 'arm', 7850)], 'arm');
    expect(first.points.find((p) => p.id === own)!.pos).toEqual([300, 0, 0]);
    const arm = first.bodies.find((b) => b.id === 'arm')!;
    expect(arm.com).not.toBe(own);
    const made = first.points.find((p) => p.id === arm.com)!;
    expect(made.pos).toEqual([400, 0, 0]);
    expect(made.name).toBe('Arm centre of mass (from shapes)');
    // doing it again with another shape moves the point that was made
    const second = withMassFromShapes(first, [describeShape('s1', box('Arm block', [0, -20, -10], [600, 20, 10]), 'arm', 7850)], 'arm');
    expect(second.points.length).toBe(first.points.length);
    expect(second.points.find((p) => p.id === arm.com)!.pos).toEqual([300, 0, 0]);
  });

  test('"in use" is true only while mass, centre and inertia are all what the shapes give', () => {
    const shapes = [describeShape('s1', box('Arm block', [0, -20, -10], [600, 20, 10]), 'arm', 7850)];
    const before = armPreset();
    expect(massInUse(before, shapes, 'arm')).toBe(false);
    const after = withMassFromShapes(before, shapes, 'arm');
    expect(massInUse(after, shapes, 'arm')).toBe(true);
    const arm = after.bodies.find((b) => b.id === 'arm')!;
    const edit = (change: (m: Model) => void): Model => {
      const copy = JSON.parse(JSON.stringify(after)) as Model;
      change(copy);
      return copy;
    };
    expect(massInUse(edit((m) => (m.bodies.find((b) => b.id === 'arm')!.inertia![0] = 0.5)), shapes, 'arm')).toBe(false);
    expect(massInUse(edit((m) => (m.points.find((p) => p.id === arm.com)!.pos[0] = 100)), shapes, 'arm')).toBe(false);
    expect(massInUse(edit((m) => (m.bodies.find((b) => b.id === 'arm')!.mass = 1)), shapes, 'arm')).toBe(false);
    expect(massInUse(after, [{ ...shapes[0], density: 2700 }], 'arm')).toBe(false);
  });

  test('a surface that is not closed gives no mass', () => {
    // a 50 x 40 x 30 box without its lid: the two triangles at z = 30 are missing
    const full = box('Tray', [0, 0, 0], [50, 40, 30]);
    const open: Mesh = { ...full, indices: Uint32Array.from([...full.indices].filter((_, i) => i < 6 || i >= 12)) };
    const tray = describeShape('s1', open, 'arm', 2700);
    expect(tray.closed).toBe(false);
    expect(tray.openEdges).toBe(4);
    expect(hasMass(tray)).toBe(false);
    expect(bodyMassFromShapes([tray], 'arm')).toBeNull();
    expect(withMassFromShapes(armPreset(), [tray], 'arm')).toEqual(armPreset());
    // beside a closed shape it is left out, the closed one counts
    const block = describeShape('s2', box('Block', [0, 0, 0], [10, 10, 10]), 'arm', 1000);
    expect(bodyMassFromShapes([tray, block], 'arm')!.mass).toBeCloseTo(0.001, 12);
  });

  test('a new part gets a name no part has yet', () => {
    const m = armPreset();
    expect(freeBodyName(m, 'plate')).toBe('plate');
    expect(freeBodyName(m, 'Arm')).toBe('Arm 2');
    m.bodies.push({ id: 'x', name: 'Arm 2', mass: 0 });
    expect(freeBodyName(m, 'Arm')).toBe('Arm 3');
  });

  test('two shapes on one part add up; a shape on another part or on Ground is left out', () => {
    const a = describeShape('s1', box('A', [0, 0, 0], [100, 100, 100]), 'arm', 1000); // 1 kg
    const b = describeShape('s2', box('B', [100, 0, 0], [200, 100, 100]), 'arm', 3000); // 3 kg
    const other = describeShape('s3', box('C', [0, 0, 0], [100, 100, 100]), GROUND, 1000);
    const got = bodyMassFromShapes([a, b, other], 'arm')!;
    expect(got.mass).toBeCloseTo(4, 9);
    expect(got.com[0]).toBeCloseTo((1 * 50 + 3 * 150) / 4, 6); // 125 mm
    expect(bodyMassFromShapes([other], 'arm')).toBeNull();
    // Ground takes no mass
    const model = armPreset();
    expect(withMassFromShapes(model, [other], GROUND)).toBe(model);
  });
});

describe('points and hinges from a picked face', () => {
  test('a point is added with a free id and a name of its own, at tidy coordinates', () => {
    const model = armPreset();
    const one = withPoint(model, 'plate axis', [180.00000000001, -5.5e-16, 50]);
    expect(one.model.points.length).toBe(model.points.length + 1);
    const p = one.model.points.find((q) => q.id === one.id)!;
    expect(p.pos).toEqual([180, 0, 50]);
    expect(Object.is(p.pos[1], -0)).toBe(false);
    const two = withPoint(one.model, 'plate axis', [20, 0, 50]);
    expect(two.id).not.toBe(one.id);
    expect(two.model.points.find((q) => q.id === two.id)!.name).toBe('plate axis 2');
  });

  test('a hinge about a hole axis makes the part turn about it', () => {
    const blank: Model = {
      name: 'from shapes',
      points: [],
      bodies: [{ id: GROUND, name: 'Ground', mass: 0 }, { id: 'b1', name: 'plate', mass: 1 }],
      joints: [],
      links: [],
      loads: [],
      gravity: [0, 0, -9.81],
      sweep: { driver: { kind: 'joint', id: 'j1' }, from: 0, to: 90, steps: 9 },
      optimization: { variables: [], objective: { metric: '', aggregate: 'peak', goal: 'min' }, constraints: [] },
    };
    const made = withPoint(blank, 'plate axis', [180, 0, 50]);
    const model = withHinge(made.model, 'plate axis hinge', 'b1', made.id, [0, 0, 1]);
    expect(model.joints[0]).toMatchObject({ id: 'j1', type: 'revolute', bodyA: GROUND, bodyB: 'b1', point: made.id, axis: [0, 0, 1] });
    const res = runSweep(model);
    expect(res.issues.filter((i) => i.level === 'error')).toEqual([]);
    expect(res.steps.every((s) => s.ok)).toBe(true);
  });

  test('what was picked is said in words', () => {
    expect(featureText({ kind: 'cylinder', centre: [0, 0, 0], axis: [0, 0, 1], radius: 6, length: 10, triangles: [] })).toBe(
      'Round face (hole or pin), diameter 12 mm, 10 mm long, axis (0, 0, 1)',
    );
    expect(featureText({ kind: 'plane', centre: [0, 0, 0], axis: [0, -1, 0], triangles: [] })).toBe('Flat face, facing (0, -1, 0)');
    expect(featureText({ kind: 'sphere', centre: [0, 0, 0], radius: 12.5, triangles: [] })).toBe('Ball-shaped face, diameter 25 mm');
  });
});
