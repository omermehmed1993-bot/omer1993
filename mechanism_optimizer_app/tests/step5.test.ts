// Defects found by the independent test of CAD shapes: each case has an answer
// that follows by hand from how the solid is built.
import { describe, expect, it } from 'vitest';
import { MAX_STEPS, armPreset, featureAt, meshProperties, parseOBJ, parseSTL, runSweep, toMJCF, validateModel, weld, type Feature, type Mesh, type Vec3 } from '../src/core';

/** A prism: the outline (x, z, anticlockwise seen from -y) pushed from y = 0 to y = length, written as OBJ polygons that face outwards. */
function prism(outline: [number, number][], length: number, name = 'prism'): Mesh {
  const n = outline.length;
  const lines = [`o ${name}`];
  for (const [x, z] of outline) lines.push(`v ${x} 0 ${z}`);
  for (const [x, z] of outline) lines.push(`v ${x} ${length} ${z}`);
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    lines.push(`f ${n + i + 1} ${n + j + 1} ${j + 1} ${i + 1}`);
  }
  lines.push(`f ${outline.map((_, i) => i + 1).join(' ')}`);
  lines.push(`f ${outline.map((_, i) => 2 * n - i).join(' ')}`);
  return weld(parseOBJ(lines.join('\n'))[0]);
}

/** The triangle whose middle is nearest to `p`, among those that face along `facing` when that is given. */
function triangleAt(mesh: Mesh, p: Vec3, facing?: Vec3): number {
  let best = -1;
  let dBest = Infinity;
  const P = mesh.positions;
  for (let t = 0; t < mesh.indices.length / 3; t++) {
    const [i, j, k] = [3 * mesh.indices[3 * t], 3 * mesh.indices[3 * t + 1], 3 * mesh.indices[3 * t + 2]];
    if (facing) {
      const u = [P[j] - P[i], P[j + 1] - P[i + 1], P[j + 2] - P[i + 2]];
      const v = [P[k] - P[i], P[k + 1] - P[i + 1], P[k + 2] - P[i + 2]];
      const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const l = Math.hypot(n[0], n[1], n[2]);
      if (!(Math.abs(n[0] * facing[0] + n[1] * facing[1] + n[2] * facing[2]) > 0.99 * l)) continue;
    }
    const d = Math.hypot((P[i] + P[j] + P[k]) / 3 - p[0], (P[i + 1] + P[j + 1] + P[k + 1]) / 3 - p[1], (P[i + 2] + P[j + 2] + P[k + 2]) / 3 - p[2]);
    if (d < dBest) {
      dBest = d;
      best = t;
    }
  }
  return best;
}
const at = (mesh: Mesh, p: Vec3, facing?: Vec3): Feature => featureAt(mesh, triangleAt(mesh, p, facing));

/** Corners of an arc about (cx, cz), from angle a0 to a1 in degrees, in `steps` flats. */
function arc(cx: number, cz: number, r: number, a0: number, a1: number, steps: number, skipFirst = false): [number, number][] {
  const out: [number, number][] = [];
  for (let i = skipFirst ? 1 : 0; i <= steps; i++) {
    const a = ((a0 + ((a1 - a0) * i) / steps) * Math.PI) / 180;
    out.push([cx + r * Math.cos(a), cz + r * Math.sin(a)]);
  }
  return out;
}

describe('faces of a shape without CAD faces (STL, OBJ)', () => {
  it('two flat faces 20 degrees apart are two flat faces, not a round one', () => {
    const rise = 50 * Math.tan((10 * Math.PI) / 180);
    const mesh = prism([[0, 0], [100, 0], [100, 40], [50, 40 + rise], [0, 40]], 80);
    const left = at(mesh, [25, 40, 40 + rise / 2]);
    expect(left.kind).toBe('plane');
    if (left.kind === 'plane') {
      expect(Math.abs(left.axis[0])).toBeCloseTo(Math.sin((10 * Math.PI) / 180), 6);
      expect(Math.abs(left.axis[2])).toBeCloseTo(Math.cos((10 * Math.PI) / 180), 6);
      expect(left.centre[0]).toBeCloseTo(25, 4);
      expect(left.centre[1]).toBeCloseTo(40, 4);
    }
    expect(at(mesh, [75, 40, 40 + rise / 2]).kind).toBe('plane');
  });

  it('a face with a 30 degree chamfer on each side is three flat faces', () => {
    const drop = 10 * Math.tan((30 * Math.PI) / 180);
    const mesh = prism([[0, 0], [80, 0], [80, 40 - drop], [70, 40], [10, 40], [0, 40 - drop]], 60);
    const top = at(mesh, [40, 30, 40]);
    expect(top.kind).toBe('plane');
    if (top.kind === 'plane') {
      expect(top.centre[0]).toBeCloseTo(40, 4);
      expect(top.centre[2]).toBeCloseTo(40, 4);
      expect(Math.abs(top.axis[2])).toBeCloseTo(1, 6);
    }
    const side = at(mesh, [75, 30, 40 - drop / 2]);
    expect(side.kind).toBe('plane');
    if (side.kind === 'plane') expect(Math.abs(side.axis[0])).toBeCloseTo(Math.sin((30 * Math.PI) / 180), 6);
  });

  it.each([8, 10, 11, 12, 16])('a pin cut into %i flats is round, with its radius, centre and length', (flats) => {
    const mesh = prism(arc(30, 20, 10, 0, 360, flats).slice(0, flats), 50);
    const a = ((180 / flats) * Math.PI) / 180;
    const f = at(mesh, [30 + 10 * Math.cos(a) * Math.cos(a), 25, 20 + 10 * Math.cos(a) * Math.sin(a)]);
    expect(f.kind).toBe('cylinder');
    if (f.kind === 'cylinder') {
      expect(f.radius).toBeCloseTo(10, 4);
      expect(f.centre[0]).toBeCloseTo(30, 4);
      expect(f.centre[1]).toBeCloseTo(25, 4);
      expect(f.centre[2]).toBeCloseTo(20, 4);
      expect(f.length).toBeCloseTo(50, 4);
      expect(Math.abs(f.axis[1])).toBeCloseTo(1, 6);
    }
  });

  it('a hexagon bar has six flat faces', () => {
    const mesh = prism(arc(0, 0, 10, 0, 360, 6).slice(0, 6), 50);
    expect(at(mesh, [10 * Math.cos(Math.PI / 6) * Math.cos(Math.PI / 6), 25, 10 * Math.cos(Math.PI / 6) * Math.sin(Math.PI / 6)]).kind).toBe('plane');
  });

  it('a fillet between two flat faces: the fillet is round, the faces are flat', () => {
    // 60 x 40 block, corner at (60, 40) rounded with radius 15 in 8 flats
    const mesh = prism([[0, 0], [60, 0], ...arc(45, 25, 15, 0, 90, 8), [0, 40]], 30);
    const a = (45 * Math.PI) / 180;
    const fillet = at(mesh, [45 + 15 * Math.cos(a), 15, 25 + 15 * Math.sin(a)]);
    expect(fillet.kind).toBe('cylinder');
    if (fillet.kind === 'cylinder') {
      expect(fillet.radius).toBeCloseTo(15, 4);
      expect(fillet.centre[0]).toBeCloseTo(45, 4);
      expect(fillet.centre[2]).toBeCloseTo(25, 4);
      expect(fillet.triangles).toHaveLength(16);
    }
    const top = at(mesh, [20, 15, 40]);
    expect(top.kind).toBe('plane');
    if (top.kind === 'plane') {
      expect(Math.abs(top.axis[2])).toBeCloseTo(1, 6);
      expect(top.centre[0]).toBeCloseTo(22.5, 4); // the flat part runs from x = 0 to 45
    }
    const right = at(mesh, [60, 15, 10]);
    expect(right.kind).toBe('plane');
    if (right.kind === 'plane') expect(Math.abs(right.axis[0])).toBeCloseTo(1, 6);
  });

  it('the ends of a slot 20 wide and 20.2 long are each round with radius 10, about their own centre', () => {
    const mesh = prism([...arc(0.2, 0, 10, -90, 90, 12), ...arc(0, 0, 10, 90, 270, 12)], 8);
    const end = at(mesh, [0.2 + 10 * Math.cos(0.1), 4, 10 * Math.sin(0.1)]);
    expect(end.kind).toBe('cylinder');
    if (end.kind === 'cylinder') {
      expect(end.radius).toBeCloseTo(10, 4);
      expect(end.centre[0]).toBeCloseTo(0.2, 4);
      expect(end.centre[2]).toBeCloseTo(0, 4);
    }
    const other = at(mesh, [-10 * Math.cos(0.1), 4, 10 * Math.sin(0.1)]);
    expect(other.kind).toBe('cylinder');
    if (other.kind === 'cylinder') expect(other.centre[0]).toBeCloseTo(0, 4);
  });

  it('the cap of an L-shaped part written as one polygon is one flat face about its middle', () => {
    // L: 70 x 50 with a 40 x 30 notch; area 2300, middle by parts
    const mesh = prism([[0, 0], [70, 0], [70, 20], [30, 20], [30, 50], [0, 50]], 10);
    const p = meshProperties(mesh);
    expect(p.closed).toBe(true);
    expect(p.volume).toBeCloseTo(23000, 6);
    const cx = (70 * 20 * 35 + 30 * 30 * 15) / 2300;
    const cz = (70 * 20 * 10 + 30 * 30 * 35) / 2300;
    for (const click of [[60, 10, 10], [10, 10, 40], [20, 10, 15]] as Vec3[]) {
      const cap = at(mesh, click, [0, 1, 0]);
      expect(cap.kind).toBe('plane');
      if (cap.kind === 'plane') {
        expect(cap.centre[0]).toBeCloseTo(cx, 4);
        expect(cap.centre[2]).toBeCloseTo(cz, 4);
        expect(cap.centre[1]).toBeCloseTo(10, 6);
        expect(cap.axis[1]).toBeCloseTo(1, 6); // faces outwards
        expect(cap.triangles).toHaveLength(4);
      }
    }
  });
});

/** A box as OBJ text lines appended to `lines`; `inward` winds it inside out. */
function box(lines: string[], count: { v: number }, min: Vec3, size: number, inward = false): void {
  const [x, y, z] = min;
  const s = size;
  const corners = [[x, y, z], [x + s, y, z], [x + s, y + s, z], [x, y + s, z], [x, y, z + s], [x + s, y, z + s], [x + s, y + s, z + s], [x, y + s, z + s]];
  for (const c of corners) lines.push(`v ${c.join(' ')}`);
  const faces = [[1, 4, 3, 2], [5, 6, 7, 8], [1, 2, 6, 5], [2, 3, 7, 6], [3, 4, 8, 7], [4, 1, 5, 8]];
  for (const f of faces) lines.push(`f ${(inward ? [...f].reverse() : f).map((i) => i + count.v).join(' ')}`);
  count.v += 8;
}
function boxes(list: { min: Vec3; size: number; inward?: boolean }[]): Mesh {
  const lines: string[] = [];
  const count = { v: 0 };
  for (const b of list) box(lines, count, b.min, b.size, b.inward);
  return weld(parseOBJ(lines.join('\n'))[0]);
}

describe('volume of a shape made of several pieces', () => {
  it('two solids wound opposite ways are added, not taken off each other', () => {
    const mesh = boxes([{ min: [0, 0, 0], size: 10 }, { min: [100, 0, 0], size: 20, inward: true }]);
    const p = meshProperties(mesh);
    expect(p.closed).toBe(true);
    expect(p.pieces).toBe(2);
    expect(p.volume).toBeCloseTo(9000, 6);
    expect(p.centroid[0]).toBeCloseTo((1000 * 5 + 8000 * 110) / 9000, 6);
    expect(p.centroid[1]).toBeCloseTo((1000 * 5 + 8000 * 10) / 9000, 6);
    // about the common centre: own inertia of each cube plus mass times offset squared
    const g = p.centroid;
    const ixx = (1000 * 100) / 6 + 1000 * ((5 - g[1]) ** 2 + (5 - g[2]) ** 2) + (8000 * 400) / 6 + 8000 * ((10 - g[1]) ** 2 + (10 - g[2]) ** 2);
    expect(p.inertia[0] / ixx).toBeCloseTo(1, 9);
    expect(Math.min(p.inertia[0], p.inertia[1], p.inertia[2])).toBeGreaterThan(0);
  });

  it.each([
    ['cavity wound as a cavity', false, true],
    ['cavity wound like a solid', false, false],
    ['everything inside out', true, false],
  ])('a hollow cube loses its cavity (%s)', (_name, outerInward, innerInward) => {
    const mesh = boxes([{ min: [0, 0, 0], size: 30, inward: outerInward }, { min: [10, 10, 10], size: 10, inward: innerInward }]);
    const p = meshProperties(mesh);
    expect(p.volume).toBeCloseTo(27000 - 1000, 6);
    expect(p.centroid[0]).toBeCloseTo(15, 6);
    // (m a² / 6) of the outer cube less that of the cavity, per unit density
    expect(p.inertia[0]).toBeCloseTo((27000 * 900) / 6 - (1000 * 100) / 6, 3);
  });

  it('a solid inside a cavity counts again', () => {
    const mesh = boxes([{ min: [0, 0, 0], size: 30 }, { min: [5, 5, 5], size: 20, inward: true }, { min: [8, 8, 8], size: 10, inward: true }]);
    const p = meshProperties(mesh);
    expect(p.pieces).toBe(3);
    expect(p.volume).toBeCloseTo(27000 - 8000 + 1000, 6);
    const x = (27000 * 15 - 8000 * 15 + 1000 * 13) / 20000;
    expect(p.centroid[0]).toBeCloseTo(x, 6);
  });

  it('two solids side by side whose boxes overlap are both counted', () => {
    // a small cube beside a large one, inside its bounding box in no direction but one
    const mesh = boxes([{ min: [0, 0, 0], size: 30 }, { min: [40, 10, 10], size: 5, inward: true }]);
    expect(meshProperties(mesh).volume).toBeCloseTo(27000 + 125, 6);
  });
});

describe('messages for STL files that cannot be read', () => {
  const buffer = (text: string) => new TextEncoder().encode(text).buffer as ArrayBuffer;
  const facet = (v: string) => `facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\n${v}\nendloop\nendfacet\n`;
  it('names a decimal comma or a nan instead of calling the file cut short', () => {
    expect(() => parseSTL(buffer(`solid a\n${facet('vertex 0,5 1 0')}endsolid a\n`))).toThrow(/cannot be read/);
    expect(() => parseSTL(buffer(`solid a\n${facet('vertex nan 1 0')}endsolid a\n`))).toThrow(/cannot be read/);
  });
  it('says so when the text is UTF-16', () => {
    const text = `solid a\n${facet('vertex 0 1 0')}endsolid a\n`;
    const wide = new Uint16Array(text.length + 1);
    wide[0] = 0xfeff;
    for (let i = 0; i < text.length; i++) wide[i + 1] = text.charCodeAt(i);
    expect(() => parseSTL(wide.buffer as ArrayBuffer)).toThrow(/UTF-16/);
  });
});

describe('a model file with a senseless number of steps', () => {
  it('is refused by the checks instead of being worked out', () => {
    const m = armPreset();
    m.sweep.steps = 1e9;
    expect(validateModel(m).some((i) => i.level === 'error' && /at most/.test(i.message))).toBe(true);
    const t0 = Date.now();
    const res = runSweep(m);
    expect(Date.now() - t0).toBeLessThan(1000);
    expect(res.steps).toHaveLength(0);
    m.sweep.steps = MAX_STEPS;
    expect(validateModel(m).filter((i) => i.level === 'error')).toEqual([]);
  });
});

describe('export notes', () => {
  const estimated = (notes: string[]) => notes.some((n) => /estimates from the bars/.test(n));
  it('speak of estimated inertia only when a part with mass has no inertia of its own', () => {
    expect(estimated(toMJCF(armPreset()).notes)).toBe(true);
    const m = armPreset();
    for (const b of m.bodies) if (b.mass > 0) b.inertia = [0.01, 0.09, 0.09, 0, 0.001, 0];
    expect(estimated(toMJCF(m).notes)).toBe(false);
  });
});
