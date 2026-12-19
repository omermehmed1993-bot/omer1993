import { describe, expect, test } from 'vitest';
import { combineMass, featureAt, massFromMesh, meshProperties, meshesFromStep, STEP_READ, stepName, weld, type Mesh, type StepResult, type Vec3 } from '../src/core';

// Node's own modules, reached by name so that the project needs no Node type definitions.
const fsName = 'node:fs';
const moduleName = 'node:module';

/**
 * The fixture is a two-part STEP assembly made for this test: a plate 200 x 40 x 10 mm with two
 * 12 mm holes 160 mm apart, placed with its middle at (100, 0, 50), and a 12 mm pin 30 mm long
 * through the first hole.
 */
async function fixture(): Promise<Mesh[]> {
  const { readFileSync } = (await import(/* @vite-ignore */ fsName)) as { readFileSync: (path: URL) => Uint8Array };
  const { createRequire } = (await import(/* @vite-ignore */ moduleName)) as { createRequire: (from: string) => (id: string) => unknown };
  const start = createRequire(import.meta.url)('occt-import-js') as () => Promise<{ ReadStepFile: (data: Uint8Array, params: unknown) => StepResult }>;
  const occt = await start();
  const data = readFileSync(new URL('./fixtures/link-and-pin.step', import.meta.url));
  const result = occt.ReadStepFile(new Uint8Array(data), { ...STEP_READ });
  return meshesFromStep(result, 'file').map((m) => weld(m));
}

describe('a STEP assembly read into shapes', () => {
  test('the parts keep their names, places and sizes, and are closed solids', async () => {
    const [plate, pin] = await fixture();
    expect([plate.name, pin.name]).toEqual(['plate', 'pin']);
    const a = meshProperties(plate);
    const b = meshProperties(pin);
    expect(a.closed && b.closed).toBe(true);
    expect(a.bounds.min).toEqual([0, -20, 45]);
    expect(a.bounds.max).toEqual([200, 20, 55]);
    // plate less two holes; the holes are polygons inside the true circles, so a little more is left
    const plateVolume = 200 * 40 * 10 - 2 * Math.PI * 36 * 10;
    expect(a.volume).toBeGreaterThan(plateVolume);
    expect(a.volume).toBeLessThan(plateVolume * 1.0005);
    a.centroid.forEach((v, i) => expect(v).toBeCloseTo([100, 0, 50][i], 5));
    // the pin is a polygon inside its circle, so a little less
    const pinVolume = Math.PI * 36 * 30;
    expect(b.volume).toBeLessThan(pinVolume);
    expect(b.volume).toBeGreaterThan(pinVolume * 0.99);
    b.centroid.forEach((v, i) => expect(v).toBeCloseTo([20, 0, 50][i], 5));
  });

  test('a click on a hole gives its centre, axis and diameter; on a face its middle and normal', async () => {
    const [plate, pin] = await fixture();
    const found = (plate.faces ?? []).map(([first]) => featureAt(plate, first));
    const holes = found.filter((f) => f.kind === 'cylinder');
    expect(holes.length).toBe(2);
    const centres = holes.map((h) => h.centre).sort((p, q) => p[0] - q[0]);
    centres[0].forEach((v, i) => expect(v).toBeCloseTo([20, 0, 50][i], 4));
    centres[1].forEach((v, i) => expect(v).toBeCloseTo([180, 0, 50][i], 4));
    for (const h of holes) {
      if (h.kind !== 'cylinder') continue;
      expect(h.radius).toBeCloseTo(6, 4);
      expect(h.length).toBeCloseTo(10, 4);
      expect(Math.abs(h.axis[2])).toBeCloseTo(1, 6);
    }
    const flats = found.filter((f) => f.kind === 'plane');
    expect(flats.length).toBe(6);
    const top = flats.find((f) => f.kind === 'plane' && f.axis[2] > 0.99)!;
    top.centre.forEach((v, i) => expect(v).toBeCloseTo([100, 0, 55][i], 4));
    // the pin: one round face about the same axis as the first hole
    const round = (pin.faces ?? []).map(([first]) => featureAt(pin, first)).filter((f) => f.kind === 'cylinder');
    expect(round.length).toBe(1);
    if (round[0].kind === 'cylinder') {
      expect(round[0].radius).toBeCloseTo(6, 4);
      expect(round[0].length).toBeCloseTo(30, 4);
      round[0].centre.forEach((v, i) => expect(v).toBeCloseTo([20, 0, 50][i], 4));
    }
  });

  test('mass, centre of mass and inertia of plate and pin together follow the parallel-axis rule', async () => {
    const [plate, pin] = await fixture();
    const steel = 7850;
    const a = massFromMesh(meshProperties(plate), steel);
    const b = massFromMesh(meshProperties(pin), steel);
    expect(a.mass).toBeCloseTo((200 * 40 * 10 - 2 * Math.PI * 36 * 10) * 1e-9 * steel, 3); // 0.610 kg
    expect(b.mass).toBeCloseTo(Math.PI * 36 * 30 * 1e-9 * steel, 3); // 0.027 kg
    const both = combineMass([a, b])!;
    expect(both.mass).toBeCloseTo(a.mass + b.mass, 12);
    // the pin sits 80 mm from the plate's middle along X
    expect(both.com[0]).toBeCloseTo(100 - (80 * b.mass) / (a.mass + b.mass), 4);
    expect(both.com[1]).toBeCloseTo(0, 5);
    expect(both.com[2]).toBeCloseTo(50, 5);
    // about Z through the common centre: each part's own Izz plus its mass times its distance squared
    const da = (a.com[0] - both.com[0]) / 1000;
    const db = (b.com[0] - both.com[0]) / 1000;
    expect(both.inertia[2]).toBeCloseTo(a.inertia[2] + a.mass * da * da + b.inertia[2] + b.mass * db * db, 9);
    // the plate alone, against a solid block less two round holes (m (a² + b²) / 12 and the hole terms)
    const block = (200 * 40 * 10 * 1e-9 * steel * (0.2 * 0.2 + 0.04 * 0.04)) / 12;
    const hole = Math.PI * 36 * 10 * 1e-9 * steel;
    const holes = 2 * (hole * (0.006 * 0.006) / 2 + hole * 0.08 * 0.08);
    expect(a.inertia[2]).toBeCloseTo(block - holes, 5);
  });
});

describe('several solids as one part', () => {
  test('two equal cubes side by side are one block', () => {
    // 1 kg cubes of 100 mm, centres 100 mm apart along X: together a 200 x 100 x 100 block of 2 kg
    const cube = (x: number) => ({ mass: 1, com: [x, 0, 0] as Vec3, inertia: [0.01 / 6, 0.01 / 6, 0.01 / 6] });
    const block = combineMass([cube(-50), cube(50)])!;
    expect(block.mass).toBe(2);
    expect(block.com).toEqual([0, 0, 0]);
    expect(block.inertia[0]).toBeCloseTo((2 * (0.1 * 0.1 + 0.1 * 0.1)) / 12, 12);
    expect(block.inertia[1]).toBeCloseTo((2 * (0.2 * 0.2 + 0.1 * 0.1)) / 12, 12);
    expect(block.inertia[2]).toBeCloseTo((2 * (0.2 * 0.2 + 0.1 * 0.1)) / 12, 12);
    expect(block.inertia.slice(3)).toEqual([0, 0, 0]);
  });

  test('masses off both axes give the product of inertia with the sign of the matrix entry', () => {
    // two point masses of 1 kg at (100, 100, 0) and (-100, -100, 0) mm: Ixy = -sum m x y = -0.02 kg·m²
    const dot = (x: number, y: number) => ({ mass: 1, com: [x, y, 0] as Vec3, inertia: [0, 0, 0] });
    const pair = combineMass([dot(100, 100), dot(-100, -100)])!;
    expect(pair.inertia[3]).toBeCloseTo(-0.02, 12);
    expect(pair.inertia[0]).toBeCloseTo(0.02, 12);
    expect(pair.inertia[2]).toBeCloseTo(0.04, 12);
    expect(combineMass([])).toBeNull();
  });
});

describe('names in a STEP file', () => {
  test('UTF-8 handed on one byte per letter is read as the letters meant', () => {
    expect(stepName('pin Ã\u009816')).toBe('pin Ø16');
    expect(stepName('WÃ¼rfel-Ð±Ð»Ð¾Ðº')).toBe('Würfel-блок');
  });
  test('the escapes of the STEP format are resolved', () => {
    expect(stepName('pin \\X2\\00D8\\X0\\16')).toBe('pin Ø16');
    expect(stepName('W\\X\\FCrfel')).toBe('Würfel');
    expect(stepName('\\X2\\0431043B043E043A\\X0\\')).toBe('блок');
  });
  test('plain names, and Latin-1 letters that are not UTF-8, stay as they are', () => {
    expect(stepName('  base plate ')).toBe('base plate');
    expect(stepName('Würfel')).toBe('Würfel');
  });
  test('names reach the meshes', () => {
    const tri = { attributes: { position: { array: [0, 0, 0, 1, 0, 0, 0, 1, 0] } }, index: { array: [0, 1, 2] } };
    const got = meshesFromStep({ success: true, root: { name: '', meshes: [], children: [{ name: 'WÃ¼rfel', meshes: [0], children: [] }, { name: 'WÃ¼rfel', meshes: [1], children: [] }] }, meshes: [{ ...tri, name: 'WÃ¼rfel' }, { ...tri, name: 'WÃ¼rfel' }] });
    expect(got.map((m) => m.name)).toEqual(['Würfel', 'Würfel 2']);
  });
});
