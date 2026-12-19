import { describe, expect, it } from 'vitest';
import type { Vec3 } from '../src/core/types';
import {
  circleThrough,
  featureAt,
  massFromMesh,
  meshProperties,
  nearestVertex,
  parseOBJ,
  parseSTL,
  weld,
  type Mesh,
  type MeshProperties,
} from '../src/core/mesh';

// ---------------------------------------------------------------------------
// Mesh builders
// ---------------------------------------------------------------------------

class Builder {
  pos: number[] = [];
  tri: number[] = [];
  faces: [number, number][] = [];
  v(x: number, y: number, z: number): number {
    this.pos.push(x, y, z);
    return this.pos.length / 3 - 1;
  }
  t(a: number, b: number, c: number): void {
    this.tri.push(a, b, c);
  }
  count(): number {
    return this.tri.length / 3;
  }
  /** Close a face that started at triangle `start`. */
  face(start: number): void {
    this.faces.push([start, this.count() - 1]);
  }
  xy = (id: number): [number, number] => [this.pos[3 * id], this.pos[3 * id + 1]];
  mesh(name = 'test', withFaces = true): Mesh {
    const m: Mesh = { name, positions: Float32Array.from(this.pos), indices: Uint32Array.from(this.tri) };
    if (withFaces) m.faces = this.faces.map((f) => [f[0], f[1]] as [number, number]);
    return m;
  }
}

/** Ear clipping of a simple counter-clockwise polygon given as vertex ids (xy plane). */
function earClip(ids: number[], xy: (id: number) => [number, number]): [number, number, number][] {
  const out: [number, number, number][] = [];
  const rem = ids.slice();
  const cross = (o: [number, number], a: [number, number], b: [number, number]) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  while (rem.length > 3) {
    let cut = false;
    for (let i = 0; i < rem.length && !cut; i++) {
      const ip = rem[(i + rem.length - 1) % rem.length];
      const ic = rem[i];
      const inx = rem[(i + 1) % rem.length];
      const p = xy(ip);
      const c = xy(ic);
      const n = xy(inx);
      if (cross(p, c, n) <= 1e-12) continue;
      let inside = false;
      for (const j of rem) {
        if (j === ip || j === ic || j === inx) continue;
        const q = xy(j);
        if (cross(p, c, q) >= -1e-12 && cross(c, n, q) >= -1e-12 && cross(n, p, q) >= -1e-12) {
          inside = true;
          break;
        }
      }
      if (inside) continue;
      out.push([ip, ic, inx]);
      rem.splice(i, 1);
      cut = true;
    }
    if (!cut) throw new Error('ear clipping failed');
  }
  out.push([rem[0], rem[1], rem[2]]);
  return out;
}

/**
 * Prism over a counter-clockwise polygon between z0 and z1, outward winding. Faces: top, bottom, then one
 * per side edge; consecutive side edges with the same `group` value form one face.
 */
function prism(poly: [number, number][], z0: number, z1: number, group?: (edge: number) => number): Builder {
  const b = new Builder();
  const n = poly.length;
  const bot = poly.map((p) => b.v(p[0], p[1], z0));
  const top = poly.map((p) => b.v(p[0], p[1], z1));
  let s = b.count();
  for (const [x, y, z] of earClip(top, b.xy)) b.t(x, y, z);
  b.face(s);
  s = b.count();
  for (const [x, y, z] of earClip(bot, b.xy)) b.t(x, z, y);
  b.face(s);
  let start = b.count();
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    b.t(bot[i], bot[j], top[j]);
    b.t(bot[i], top[j], top[i]);
    const last = i === n - 1 || !group || group(i) !== group(i + 1);
    if (last) {
      b.face(start);
      start = b.count();
    }
  }
  return b;
}

function boxMesh(a: number, bb: number, c: number): Mesh {
  const poly: [number, number][] = [
    [-a / 2, -bb / 2],
    [a / 2, -bb / 2],
    [a / 2, bb / 2],
    [-a / 2, bb / 2],
  ];
  return prism(poly, -c / 2, c / 2).mesh('box');
}

function ngon(n: number, r: number): [number, number][] {
  const pts: [number, number][] = [];
  for (let k = 0; k < n; k++) pts.push([r * Math.cos((2 * Math.PI * k) / n), r * Math.sin((2 * Math.PI * k) / n)]);
  return pts;
}

/** Square plate (half width w, height h, z from 0 to h) with a round through hole of n sides (n a multiple of 4) and radius r along z. */
function holedBox(n: number, w: number, r: number, h: number): { b: Builder; top: [number, number]; bottom: [number, number]; walls: [number, number][]; hole: [number, number] } {
  const b = new Builder();
  const ht: number[] = [];
  const hb: number[] = [];
  for (let k = 0; k < n; k++) {
    const a = (2 * Math.PI * k) / n;
    ht.push(b.v(r * Math.cos(a), r * Math.sin(a), h));
    hb.push(b.v(r * Math.cos(a), r * Math.sin(a), 0));
  }
  const cs: [number, number][] = [
    [w, w],
    [-w, w],
    [-w, -w],
    [w, -w],
  ];
  const ct = cs.map((c) => b.v(c[0], c[1], h));
  const cb = cs.map((c) => b.v(c[0], c[1], 0));
  const mm = [0, 1, 2, 3].map((j) => Math.round(((45 + 90 * j) / 360) * n));
  mm.push(mm[0] + n);
  const sectors = (corner: number[], hole: number[]): [number, number, number][] => {
    const res: [number, number, number][] = [];
    for (let j = 0; j < 4; j++) {
      const ids = [corner[j], corner[(j + 1) % 4]];
      for (let k = mm[j + 1]; k >= mm[j]; k--) ids.push(hole[((k % n) + n) % n]);
      res.push(...earClip(ids, b.xy));
    }
    return res;
  };
  let s = b.count();
  for (const [x, y, z] of sectors(ct, ht)) b.t(x, y, z);
  b.face(s);
  const top: [number, number] = b.faces[b.faces.length - 1];
  s = b.count();
  for (const [x, y, z] of sectors(cb, hb)) b.t(x, z, y);
  b.face(s);
  const bottom: [number, number] = b.faces[b.faces.length - 1];
  const walls: [number, number][] = [];
  for (let j = 0; j < 4; j++) {
    const k = (j + 1) % 4;
    s = b.count();
    b.t(cb[j], cb[k], ct[k]);
    b.t(cb[j], ct[k], ct[j]);
    b.face(s);
    walls.push(b.faces[b.faces.length - 1]);
  }
  s = b.count();
  for (let k = 0; k < n; k++) {
    const l = (k + 1) % n;
    b.t(hb[k], ht[l], hb[l]);
    b.t(hb[k], ht[k], ht[l]);
  }
  b.face(s);
  return { b, top, bottom, walls, hole: b.faces[b.faces.length - 1] };
}

function uvSphere(r: number, nLat: number, nLon: number, c: Vec3 = [0, 0, 0]): Mesh {
  const b = new Builder();
  const north = b.v(c[0], c[1], c[2] + r);
  const rings: number[][] = [];
  for (let i = 1; i < nLat; i++) {
    const th = (Math.PI * i) / nLat;
    const ring: number[] = [];
    for (let j = 0; j < nLon; j++) {
      const ph = (2 * Math.PI * j) / nLon;
      ring.push(b.v(c[0] + r * Math.sin(th) * Math.cos(ph), c[1] + r * Math.sin(th) * Math.sin(ph), c[2] + r * Math.cos(th)));
    }
    rings.push(ring);
  }
  const south = b.v(c[0], c[1], c[2] - r);
  for (let j = 0; j < nLon; j++) b.t(north, rings[0][j], rings[0][(j + 1) % nLon]);
  for (let i = 0; i + 1 < rings.length; i++) {
    for (let j = 0; j < nLon; j++) {
      const a = rings[i][j];
      const bq = rings[i][(j + 1) % nLon];
      const cq = rings[i + 1][(j + 1) % nLon];
      const d = rings[i + 1][j];
      b.t(a, d, cq);
      b.t(a, cq, bq);
    }
  }
  const last = rings[rings.length - 1];
  for (let j = 0; j < nLon; j++) b.t(south, last[(j + 1) % nLon], last[j]);
  return b.mesh('sphere', false);
}

function torus(R: number, r: number, nu: number, nv: number): Mesh {
  const b = new Builder();
  const id: number[][] = [];
  for (let i = 0; i < nu; i++) {
    id.push([]);
    for (let j = 0; j < nv; j++) {
      const u = (2 * Math.PI * i) / nu;
      const v = (2 * Math.PI * j) / nv;
      id[i].push(b.v((R + r * Math.cos(v)) * Math.cos(u), (R + r * Math.cos(v)) * Math.sin(u), r * Math.sin(v)));
    }
  }
  for (let i = 0; i < nu; i++) {
    for (let j = 0; j < nv; j++) {
      const a = id[i][j];
      const bq = id[(i + 1) % nu][j];
      const c = id[(i + 1) % nu][(j + 1) % nv];
      const d = id[i][(j + 1) % nv];
      b.t(a, bq, c);
      b.t(a, c, d);
    }
  }
  return b.mesh('torus', false);
}

type Mat = number[][];

function rotation(axis: Vec3, angle: number): Mat {
  const l = Math.hypot(...axis);
  const [x, y, z] = [axis[0] / l, axis[1] / l, axis[2] / l];
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
    [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
    [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
  ];
}

function mul(A: Mat, B: Mat): Mat {
  return A.map((row) => [0, 1, 2].map((j) => row[0] * B[0][j] + row[1] * B[1][j] + row[2] * B[2][j]));
}

function transpose(A: Mat): Mat {
  return [0, 1, 2].map((i) => [0, 1, 2].map((j) => A[j][i]));
}

function applyVec(R: Mat, v: Vec3): Vec3 {
  return [0, 1, 2].map((i) => R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2]) as Vec3;
}

/** x -> R x + t on every vertex (faces kept). */
function placed(mesh: Mesh, R: Mat, t: Vec3): Mesh {
  const p = new Float32Array(mesh.positions.length);
  for (let i = 0; i < p.length; i += 3) {
    const q = applyVec(R, [mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2]]);
    p[i] = q[0] + t[0];
    p[i + 1] = q[1] + t[1];
    p[i + 2] = q[2] + t[2];
  }
  return { ...mesh, positions: p };
}

function flipped(mesh: Mesh): Mesh {
  const idx = Uint32Array.from(mesh.indices);
  for (let i = 0; i < idx.length; i += 3) {
    const tmp = idx[i + 1];
    idx[i + 1] = idx[i + 2];
    idx[i + 2] = tmp;
  }
  return { ...mesh, indices: idx };
}

function soup(mesh: Mesh): Mesh {
  const n = mesh.indices.length;
  const p = new Float32Array(3 * n);
  for (let i = 0; i < n; i++) {
    for (let k = 0; k < 3; k++) p[3 * i + k] = mesh.positions[3 * mesh.indices[i] + k];
  }
  const idx = new Uint32Array(n);
  for (let i = 0; i < n; i++) idx[i] = i;
  return { name: mesh.name, positions: p, indices: idx, faces: mesh.faces };
}

function matOf(i: number[]): Mat {
  return [
    [i[0], i[3], i[4]],
    [i[3], i[1], i[5]],
    [i[4], i[5], i[2]],
  ];
}

function invariants(i: number[]): [number, number, number] {
  const m = matOf(i);
  const tr = m[0][0] + m[1][1] + m[2][2];
  const minors = m[0][0] * m[1][1] - m[0][1] * m[0][1] + m[0][0] * m[2][2] - m[0][2] * m[0][2] + m[1][1] * m[2][2] - m[1][2] * m[1][2];
  const det =
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  return [tr, minors, det];
}

function relClose(actual: number, expected: number, rel: number, what = ''): void {
  const err = Math.abs(actual - expected);
  const tol = rel * Math.abs(expected);
  if (!(err <= tol)) throw new Error(`${what} actual ${actual}, expected ${expected}, relative error ${err / Math.abs(expected)} > ${rel}`);
}

function absClose(actual: number, expected: number, tol: number, what = ''): void {
  if (!(Math.abs(actual - expected) <= tol)) throw new Error(`${what} actual ${actual}, expected ${expected}, tolerance ${tol}`);
}

/** Each entry within rel * (largest diagonal entry of the expected matrix). */
function inertiaClose(actual: number[], expected: number[], rel: number): void {
  const scale = Math.max(expected[0], expected[1], expected[2]);
  for (let k = 0; k < 6; k++) absClose(actual[k], expected[k], rel * scale, `inertia[${k}]`);
}

function boxInertia(a: number, b: number, c: number): number[] {
  const m = a * b * c;
  return [(m * (b * b + c * c)) / 12, (m * (a * a + c * c)) / 12, (m * (a * a + b * b)) / 12, 0, 0, 0];
}

function rotateInertia(i: number[], R: Mat): number[] {
  const W = mul(mul(R, matOf(i)), transpose(R));
  return [W[0][0], W[1][1], W[2][2], W[0][1], W[0][2], W[1][2]];
}

/** Parallel-axis term for a body of mass m displaced by d from the centroid. */
function parallel(m: number, d: Vec3): number[] {
  const d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
  return [m * (d2 - d[0] * d[0]), m * (d2 - d[1] * d[1]), m * (d2 - d[2] * d[2]), -m * d[0] * d[1], -m * d[0] * d[2], -m * d[1] * d[2]];
}

function expectVec(actual: Vec3, expected: Vec3, tol: number, what: string): void {
  for (let k = 0; k < 3; k++) absClose(actual[k], expected[k], tol, `${what}[${k}]`);
}

// ---------------------------------------------------------------------------
// STL writers
// ---------------------------------------------------------------------------

function normalOf(m: Mesh, t: number): Vec3 {
  const P = m.positions;
  const i = [m.indices[3 * t], m.indices[3 * t + 1], m.indices[3 * t + 2]];
  const u = [0, 1, 2].map((k) => P[3 * i[1] + k] - P[3 * i[0] + k]);
  const v = [0, 1, 2].map((k) => P[3 * i[2] + k] - P[3 * i[0] + k]);
  const n: Vec3 = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  const l = Math.hypot(...n) || 1;
  return [n[0] / l, n[1] / l, n[2] / l];
}

function writeBinaryStl(m: Mesh, header = 'binary test file'): ArrayBuffer {
  const nT = m.indices.length / 3;
  const buf = new ArrayBuffer(84 + 50 * nT);
  const dv = new DataView(buf);
  for (let i = 0; i < Math.min(80, header.length); i++) dv.setUint8(i, header.charCodeAt(i));
  dv.setUint32(80, nT, true);
  let off = 84;
  for (let t = 0; t < nT; t++) {
    const n = normalOf(m, t);
    for (const c of n) {
      dv.setFloat32(off, c, true);
      off += 4;
    }
    for (let k = 0; k < 3; k++) {
      for (let c = 0; c < 3; c++) {
        dv.setFloat32(off, m.positions[3 * m.indices[3 * t + k] + c], true);
        off += 4;
      }
    }
    off += 2;
  }
  return buf;
}

function writeAsciiStl(m: Mesh, name = 'part'): string {
  const lines = [`solid ${name}`];
  const f = (x: number) => x.toExponential(9);
  for (let t = 0; t < m.indices.length / 3; t++) {
    const n = normalOf(m, t);
    lines.push(`  facet normal ${f(n[0])} ${f(n[1])} ${f(n[2])}`, '    outer loop');
    for (let k = 0; k < 3; k++) {
      const i = m.indices[3 * t + k];
      lines.push(`      vertex ${f(m.positions[3 * i])} ${f(m.positions[3 * i + 1])} ${f(m.positions[3 * i + 2])}`);
    }
    lines.push('    endloop', '  endfacet');
  }
  lines.push(`endsolid ${name}`);
  return lines.join('\n') + '\n';
}

function textBuffer(s: string): ArrayBuffer {
  const u = new TextEncoder().encode(s);
  return u.buffer.slice(u.byteOffset, u.byteOffset + u.byteLength) as ArrayBuffer;
}

// ---------------------------------------------------------------------------
// Mass properties
// ---------------------------------------------------------------------------

describe('meshProperties: box', () => {
  const a = 20;
  const b = 30;
  const c = 40;
  const R = rotation([1, 2, 3], 0.7);
  const t: Vec3 = [10, -20, 30];

  it('plain box at the origin', () => {
    const p = meshProperties(boxMesh(a, b, c));
    expect(p.triangles).toBe(12);
    relClose(p.volume, a * b * c, 1e-12, 'volume');
    relClose(p.area, 2 * (a * b + a * c + b * c), 1e-12, 'area');
    expectVec(p.centroid, [0, 0, 0], 1e-9, 'centroid');
    inertiaClose(p.inertia, boxInertia(a, b, c), 1e-12);
    expect(p.closed).toBe(true);
    expect(p.openEdges).toBe(0);
    expectVec(p.bounds.min, [-10, -15, -20], 0, 'min');
    expectVec(p.bounds.max, [10, 15, 20], 0, 'max');
  });

  it('rotated and translated: volume, centroid, area, rotated inertia tensor', () => {
    const p = meshProperties(placed(boxMesh(a, b, c), R, t));
    // Float32 vertices near 30 mm: about 1e-6 relative error of the closed forms.
    relClose(p.volume, a * b * c, 2e-6, 'volume');
    relClose(p.area, 2 * (a * b + a * c + b * c), 2e-6, 'area');
    expectVec(p.centroid, t, 2e-5, 'centroid');
    inertiaClose(p.inertia, rotateInertia(boxInertia(a, b, c), R), 5e-6);
    // The off-diagonal entries of the rotated tensor are really non-zero, so the sign convention is tested.
    expect(Math.abs(rotateInertia(boxInertia(a, b, c), R)[3])).toBeGreaterThan(1e4);
  });

  it('volume and principal moments do not change with rotation and translation', () => {
    const base = meshProperties(boxMesh(a, b, c));
    const baseInv = invariants(base.inertia);
    const shifts: Vec3[] = [
      [0, 0, 0],
      [100, 0, -50],
      [1e3, 2e3, -3e3],
    ];
    for (const s of shifts) {
      const p = meshProperties(placed(boxMesh(a, b, c), R, s));
      relClose(p.volume, base.volume, 1e-5, 'volume');
      const inv = invariants(p.inertia);
      for (let k = 0; k < 3; k++) relClose(inv[k], baseInv[k], 1e-4, `invariant ${k}`);
    }
  });

  it('a mesh 1e5 mm from the origin: exact when the float32 vertices are exact', () => {
    // Integer coordinates are exact in float32 (ulp 0.0078 at 1e5), so the only error left is the algorithm's own round-off.
    const m = placed(boxMesh(a, b, c), rotation([0, 0, 1], 0), [1e5, -2e5, 3e5]);
    const p = meshProperties(m);
    relClose(p.volume, a * b * c, 1e-10, 'volume');
    expectVec(p.centroid, [1e5, -2e5, 3e5], 1e-6, 'centroid');
    inertiaClose(p.inertia, boxInertia(a, b, c), 1e-9);
  });

  it('a rotated mesh 1e5 mm from the origin: limited by float32 vertices only', () => {
    // The vertices are rounded to a multiple of 2^-7 mm (about 0.008 mm) at 1e5 mm; with 20-40 mm edges that
    // is a few 1e-4 relative error in volume and inertia. Without the shift to the bounding-box centre the
    // sums would lose far more (cubic terms of 1e5 mm).
    const p = meshProperties(placed(boxMesh(a, b, c), R, [1e5, -2e5, 3e5]));
    relClose(p.volume, a * b * c, 1e-3, 'volume');
    expectVec(p.centroid, [1e5, -2e5, 3e5], 0.02, 'centroid');
    const inv = invariants(p.inertia);
    const baseInv = invariants(boxInertia(a, b, c));
    // the determinant is cubic in the moments, so its error is about three times larger
    for (let k = 0; k < 3; k++) relClose(inv[k], baseInv[k], k === 2 ? 1e-2 : 4e-3, `invariant ${k}`);
  });

  it('wound inwards: same positive volume, centroid and inertia', () => {
    const m = placed(boxMesh(a, b, c), R, t);
    const p = meshProperties(m);
    const q = meshProperties(flipped(m));
    expect(q.volume).toBeGreaterThan(0);
    relClose(q.volume, p.volume, 1e-12);
    expectVec(q.centroid, p.centroid, 1e-9, 'centroid');
    for (let k = 0; k < 6; k++) absClose(q.inertia[k], p.inertia[k], 1e-9 * p.inertia[0], `inertia ${k}`);
    expect(q.closed).toBe(true);
  });

  it('a missing triangle: not closed, three open edges', () => {
    const m = boxMesh(a, b, c);
    const idx = m.indices.slice(0, m.indices.length - 3);
    const p = meshProperties({ ...m, indices: idx, faces: undefined });
    expect(p.closed).toBe(false);
    expect(p.openEdges).toBe(3);
  });

  it('one triangle turned the wrong way: not closed', () => {
    const m = boxMesh(a, b, c);
    const idx = Uint32Array.from(m.indices);
    const tmp = idx[1];
    idx[1] = idx[2];
    idx[2] = tmp;
    const p = meshProperties({ ...m, indices: idx });
    expect(p.closed).toBe(false);
    expect(p.openEdges).toBe(3);
  });
});

describe('meshProperties: cylinders, sphere, torus, L prism', () => {
  const r = 10;
  const h = 30;

  function ngonPrismExact(n: number): { volume: number; area: number; inertia: number[] } {
    // n triangles from the centre, central angle phi. Area of one: r² sin(phi) / 2.
    // Polar moment of a triangle (0, p, q): A/6 (|p|² + |q|² + p.q) = r⁴ sin(phi) (2 + cos(phi)) / 12.
    const phi = (2 * Math.PI) / n;
    const A = 0.5 * n * r * r * Math.sin(phi);
    const J = (n * r ** 4 * Math.sin(phi) * (2 + Math.cos(phi))) / 12;
    const perim = n * 2 * r * Math.sin(phi / 2);
    return {
      volume: A * h,
      area: 2 * A + perim * h,
      // regular polygon: Ix = Iy = J/2; the prism spans z in [-h/2, h/2]
      inertia: [(J / 2) * h + (A * h ** 3) / 12, (J / 2) * h + (A * h ** 3) / 12, J * h, 0, 0, 0],
    };
  }

  for (const n of [64, 256]) {
    it(`cylinder with ${n} sides: exact for the n-gon prism, near the round cylinder`, () => {
      const m = prism(ngon(n, r), -h / 2, h / 2).mesh();
      const p = meshProperties(m);
      const ex = ngonPrismExact(n);
      relClose(p.volume, ex.volume, 2e-6, 'volume');
      relClose(p.area, ex.area, 2e-6, 'area');
      expectVec(p.centroid, [0, 0, 0], 1e-5, 'centroid');
      inertiaClose(p.inertia, ex.inertia, 5e-6);
      // Round cylinder: error of the polygon is about (2 pi / n)² / 6 for the area.
      const vol = Math.PI * r * r * h;
      const mass = vol;
      const round = [(mass * (3 * r * r + h * h)) / 12, (mass * (3 * r * r + h * h)) / 12, (mass * r * r) / 2, 0, 0, 0];
      const tol = n === 64 ? 2e-3 : 2e-4;
      relClose(p.volume, vol, tol, 'volume vs round');
      inertiaClose(p.inertia, round, tol * 1.5);
    });
  }

  it('sphere: converges to 4/3 pi r³ and 2/5 m r²', () => {
    const rr = 10;
    const vol = (4 / 3) * Math.PI * rr ** 3;
    const errs: number[] = [];
    for (const n of [16, 32, 64]) {
      const p = meshProperties(uvSphere(rr, n, 2 * n, [5, -3, 2]));
      expect(p.closed).toBe(true);
      expectVec(p.centroid, [5, -3, 2], 1e-4, 'centroid');
      const iso = (2 / 5) * vol * rr * rr;
      errs.push(Math.abs(p.volume - vol) / vol);
      const ierr = Math.max(Math.abs(p.inertia[0] - iso), Math.abs(p.inertia[1] - iso), Math.abs(p.inertia[2] - iso)) / iso;
      expect(ierr).toBeLessThan(n === 16 ? 0.03 : n === 32 ? 0.01 : 0.003);
      for (let k = 3; k < 6; k++) absClose(p.inertia[k], 0, 1e-4 * iso, 'product');
    }
    expect(errs[1]).toBeLessThan(errs[0] / 3);
    expect(errs[2]).toBeLessThan(errs[1] / 3);
    expect(errs[2]).toBeLessThan(1.5e-3);
  });

  it('torus: volume 2 pi² R r² and the closed-form inertia, by convergence', () => {
    const R = 30;
    const rr = 8;
    const vol = 2 * Math.PI ** 2 * R * rr * rr;
    const Izz = vol * (R * R + 0.75 * rr * rr);
    const Ixx = vol * (R * R / 2 + (5 / 8) * rr * rr);
    let last = Infinity;
    for (const [nu, nv] of [
      [24, 12],
      [48, 24],
      [96, 48],
    ]) {
      const p = meshProperties(torus(R, rr, nu, nv));
      expect(p.closed).toBe(true);
      const err = Math.abs(p.volume - vol) / vol;
      expect(err).toBeLessThan(last);
      last = err;
      expectVec(p.centroid, [0, 0, 0], 1e-4, 'centroid');
      if (nu === 96) {
        expect(err).toBeLessThan(5e-3);
        relClose(p.inertia[2], Izz, 8e-3, 'Izz');
        relClose(p.inertia[0], Ixx, 8e-3, 'Ixx');
        relClose(p.inertia[1], Ixx, 8e-3, 'Iyy');
      }
    }
  });

  it('L-shaped prism: centroid and inertia from two boxes and the parallel-axis theorem', () => {
    const poly: [number, number][] = [
      [0, 0],
      [3, 0],
      [3, 1],
      [1, 1],
      [1, 2],
      [0, 2],
    ];
    const p = meshProperties(prism(poly, 0, 2).mesh());
    // box A: 3 x 1 x 2 centred (1.5, 0.5, 1), mass 6; box B: 1 x 1 x 2 centred (0.5, 1.5, 1), mass 2
    const mA = 6;
    const mB = 2;
    const cen: Vec3 = [(mA * 1.5 + mB * 0.5) / 8, (mA * 0.5 + mB * 1.5) / 8, 1];
    expect(cen[0]).toBeCloseTo(1.25, 12);
    expect(cen[1]).toBeCloseTo(0.75, 12);
    relClose(p.volume, 8, 1e-12);
    expectVec(p.centroid, cen, 1e-6, 'centroid');
    const iA = boxInertia(3, 1, 2);
    const iB = boxInertia(1, 1, 2);
    const dA: Vec3 = [1.5 - cen[0], 0.5 - cen[1], 0];
    const dB: Vec3 = [0.5 - cen[0], 1.5 - cen[1], 0];
    const pa = parallel(mA, dA);
    const pb = parallel(mB, dB);
    const expected = [0, 1, 2, 3, 4, 5].map((k) => iA[k] + iB[k] + pa[k] + pb[k]);
    expect(Math.abs(expected[3])).toBeGreaterThan(0.1);
    inertiaClose(p.inertia, expected, 1e-6);
    expect(p.closed).toBe(true);
  });

  it('box with a round hole: volume is the plate minus the n-gon prism', () => {
    const n = 16;
    const { b } = holedBox(n, 20, 6, 15);
    const p = meshProperties(b.mesh());
    expect(p.closed).toBe(true);
    const hole = 0.5 * n * 36 * Math.sin((2 * Math.PI) / n) * 15;
    relClose(p.volume, 40 * 40 * 15 - hole, 1e-6, 'volume');
    expectVec(p.centroid, [0, 0, 7.5], 1e-4, 'centroid');
  });
});

describe('massFromMesh', () => {
  it('steel box 100 x 50 x 20 mm at an offset', () => {
    const p = meshProperties(placed(boxMesh(100, 50, 20), rotation([0, 0, 1], 0), [10, 20, 30]));
    const m = massFromMesh(p, 7850);
    // 7850 kg/m³ * 1e-4 m³ = 0.785 kg
    relClose(m.mass, 0.785, 1e-9, 'mass');
    expectVec(m.com, [10, 20, 30], 1e-6, 'com');
    // I = m (b² + c²) / 12 with lengths in metres
    const expected = [(0.785 * (0.05 ** 2 + 0.02 ** 2)) / 12, (0.785 * (0.1 ** 2 + 0.02 ** 2)) / 12, (0.785 * (0.1 ** 2 + 0.05 ** 2)) / 12, 0, 0, 0];
    expect(expected[0]).toBeCloseTo(1.8971e-4, 8);
    expect(expected[2]).toBeCloseTo(8.1771e-4, 8);
    inertiaClose(m.inertia, expected, 1e-9);
  });

  it('keeps the sign of products of inertia', () => {
    const props: MeshProperties = {
      pieces: 1,
      triangles: 0,
      bounds: { min: [0, 0, 0], max: [1, 1, 1] },
      area: 0,
      volume: 1e9,
      centroid: [1, 2, 3],
      inertia: [1, 2, 3, -4, 5, -6],
      closed: true,
      openEdges: 0,
    };
    const m = massFromMesh(props, 1000);
    expect(m.mass).toBeCloseTo(1000, 9);
    expect(m.inertia[3]).toBeCloseTo(-4e-15 * 1000, 20);
    expect(m.inertia[5]).toBeCloseTo(-6e-15 * 1000, 20);
  });
});

// ---------------------------------------------------------------------------
// STL
// ---------------------------------------------------------------------------

describe('parseSTL', () => {
  const src = placed(boxMesh(20, 30, 40), rotation([1, 2, 3], 0.7), [10, -20, 30]);

  function sameProps(a: MeshProperties, b: MeshProperties): void {
    relClose(a.volume, b.volume, 1e-12);
    relClose(a.area, b.area, 1e-12);
    expectVec(a.centroid, b.centroid, 1e-6, 'centroid');
    for (let k = 0; k < 6; k++) absClose(a.inertia[k], b.inertia[k], 1e-11 * b.inertia[0], `inertia ${k}`);
  }

  it('binary round trip merges vertices (8, not 36)', () => {
    const m = parseSTL(writeBinaryStl(src), 'box');
    expect(m.positions.length / 3).toBe(8);
    expect(m.indices.length / 3).toBe(12);
    expect(m.name).toBe('box');
    const p = meshProperties(m);
    expect(p.closed).toBe(true);
    sameProps(p, meshProperties(src));
  });

  it('ASCII round trip, with the solid name', () => {
    const m = parseSTL(textBuffer(writeAsciiStl(src, 'my part')));
    expect(m.positions.length / 3).toBe(8);
    expect(m.name).toBe('my part');
    sameProps(meshProperties(m), meshProperties(src));
  });

  it('a binary file whose header begins with "solid" is still binary', () => {
    const m = parseSTL(writeBinaryStl(src, 'solid exported by some CAD program'));
    expect(m.indices.length / 3).toBe(12);
    sameProps(meshProperties(m), meshProperties(src));
  });

  it('ASCII with CRLF, upper case keywords, leading blanks and exponents', () => {
    let text = writeAsciiStl(src, 'x');
    text = '   \r\n  ' + text.toUpperCase().replace(/\n/g, '\r\n');
    const m = parseSTL(textBuffer(text));
    expect(m.indices.length / 3).toBe(12);
    sameProps(meshProperties(m), meshProperties(src));
    const small = parseSTL(
      textBuffer('solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1E+1 0 0\nvertex 0 1.5e1 -0.0\nendloop\nendfacet\nendsolid s\n'),
    );
    expect(Array.from(small.positions)).toEqual([0, 0, 0, 10, 0, 0, 0, 15, 0]);
  });

  it('truncated files give a clear error', () => {
    const bin = writeBinaryStl(src);
    expect(() => parseSTL(bin.slice(0, bin.byteLength - 10))).toThrow(/cut short/);
    expect(() => parseSTL(bin.slice(0, 100))).toThrow(/cut short/);
    const text = writeAsciiStl(src);
    const cut = text.slice(0, text.lastIndexOf('vertex') + 12);
    expect(() => parseSTL(textBuffer(cut))).toThrow(/cut short/);
  });

  it('garbage gives a clear error', () => {
    let s = 12345;
    const junk = new Uint8Array(300);
    for (let i = 0; i < junk.length; i++) {
      s = (Math.imul(s, 1103515245) + 12345) >>> 0;
      junk[i] = s >>> 24;
    }
    expect(() => parseSTL(junk.buffer)).toThrow(Error);
    expect(() => parseSTL(textBuffer('hello world'))).toThrow(/not an STL/);
    expect(() => parseSTL(new ArrayBuffer(0))).toThrow(/not an STL/);
    expect(() => parseSTL(new ArrayBuffer(200))).toThrow(Error);
  });
});

// ---------------------------------------------------------------------------
// OBJ
// ---------------------------------------------------------------------------

describe('parseOBJ', () => {
  const head = '# a comment\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\n';

  it('quads, n-gons and the four index forms', () => {
    const text =
      head +
      'vt 0 0\nvn 0 0 1\n' +
      'f 1 2 3 4\n' + // quad -> 2 triangles
      'f 1/1 2/1 5/1\n' +
      'f 1//1 3//1 5//1\n' +
      'f 1/1/1 4/1/1 5/1/1\n' +
      'f 1 2 3 4 5\n'; // pentagon -> 3 triangles
    const meshes = parseOBJ(text);
    expect(meshes).toHaveLength(1);
    const m = meshes[0];
    expect(m.positions.length / 3).toBe(5);
    expect(Array.from(m.indices)).toEqual([0, 1, 2, 0, 2, 3, 0, 1, 4, 0, 2, 4, 0, 3, 4, 0, 1, 2, 0, 2, 3, 0, 3, 4]);
  });

  it('negative indices count from the vertices read so far', () => {
    const text = 'v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\nv 5 5 5\nf -3 -2 -1\n';
    const m = parseOBJ(text)[0];
    // second face is vertices 2, 3, 4 (1-based); each mesh keeps used vertices in order of first use
    expect(Array.from(m.indices)).toEqual([0, 1, 2, 1, 2, 3]);
    expect(Array.from(m.positions.slice(9, 12))).toEqual([5, 5, 5]);
  });

  it('two o blocks give two meshes with their own vertices; CRLF', () => {
    const text = ['v 0 0 0', 'v 1 0 0', 'v 0 1 0', 'o first', 'f 1 2 3', 'v 10 0 0', 'v 11 0 0', 'v 10 1 0', 'o second', 'f 4 5 6', 'f -1 -2 -3', ''].join('\r\n');
    const meshes = parseOBJ(text);
    expect(meshes.map((m) => m.name)).toEqual(['first', 'second']);
    expect(meshes[0].indices.length / 3).toBe(1);
    expect(meshes[1].indices.length / 3).toBe(2);
    expect(Array.from(meshes[1].positions)).toEqual([10, 0, 0, 11, 0, 0, 10, 1, 0]);
  });

  it('g blocks, empty blocks, and a file without blocks', () => {
    const text = 'v 0 0 0\nv 1 0 0\nv 0 1 0\no empty\ng wing\nf 1 2 3\ng nothing\n';
    const meshes = parseOBJ(text);
    expect(meshes).toHaveLength(1);
    expect(meshes[0].name).toBe('wing');
    expect(parseOBJ('v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n', 'plain')[0].name).toBe('plain');
    expect(() => parseOBJ('v 0 0 0\nf 1 2 3\n')).toThrow(/does not exist/);
  });

  it('a full box with quads has the right volume', () => {
    const text = [
      'v 0 0 0',
      'v 2 0 0',
      'v 2 3 0',
      'v 0 3 0',
      'v 0 0 4',
      'v 2 0 4',
      'v 2 3 4',
      'v 0 3 4',
      'f 1 4 3 2',
      'f 5 6 7 8',
      'f 1 2 6 5',
      'f 2 3 7 6',
      'f 3 4 8 7',
      'f 4 1 5 8',
    ].join('\n');
    const p = meshProperties(parseOBJ(text)[0]);
    relClose(p.volume, 24, 1e-12);
    expect(p.closed).toBe(true);
    expectVec(p.centroid, [1, 1.5, 2], 1e-9, 'centroid');
  });
});

// ---------------------------------------------------------------------------
// weld
// ---------------------------------------------------------------------------

describe('weld', () => {
  it('merges a triangle soup into 8 vertices', () => {
    const w = weld(soup(boxMesh(20, 30, 40)));
    expect(w.positions.length / 3).toBe(8);
    expect(w.indices.length / 3).toBe(12);
    const p = meshProperties(w);
    expect(p.closed).toBe(true);
    relClose(p.volume, 24000, 1e-12);
  });

  it('merges vertices that differ by less than the default tolerance and keeps others apart', () => {
    const s = soup(boxMesh(20, 30, 40));
    // bounding diagonal about 54 mm, so the default tolerance is about 5.4e-5 mm
    for (let i = 0; i < s.positions.length; i++) s.positions[i] += ((i * 7919) % 13) * 1e-6 - 6e-6;
    expect(weld(s).positions.length / 3).toBe(8);
    expect(weld(s, 1e-9).positions.length / 3).toBeGreaterThan(8);
    expect(weld(soup(boxMesh(20, 30, 40)), 0).positions.length / 3).toBe(8);
  });

  it('drops degenerate triangles; faces are kept when nothing is dropped, remapped otherwise', () => {
    const base = soup(boxMesh(20, 30, 40));
    const faces: [number, number][] = [
      [0, 3],
      [4, 6],
      [7, 11],
    ];
    const kept = weld({ ...base, faces });
    expect(kept.faces).toEqual(faces);
    expect(kept.faces).not.toBe(faces);
    // a sliver in the middle of the second range
    const nT = 12;
    const pos = new Float32Array(base.positions.length + 9);
    pos.set(base.positions);
    pos.set([0, 0, 0, 1e-9, 0, 0, 5, 5, 5], base.positions.length);
    const idx = new Uint32Array(3 * (nT + 1));
    const sliver = [3 * nT, 3 * nT + 1, 3 * nT + 2];
    let o = 0;
    for (let t = 0; t < nT; t++) {
      if (t === 5) for (const s of sliver) idx[o++] = s;
      for (let k = 0; k < 3; k++) idx[o++] = base.indices[3 * t + k];
    }
    // the sliver has two vertices 1e-9 apart: after welding it is degenerate
    const w = weld({ name: 'x', positions: pos, indices: idx, faces: [[0, 3], [4, 8], [9, 12]] }, 1e-6);
    expect(w.indices.length / 3).toBe(12);
    expect(w.faces).toEqual([
      [0, 3],
      [4, 7],
      [8, 11],
    ]);
    // a range that consists only of dropped triangles disappears
    const w2 = weld({ name: 'x', positions: pos, indices: idx, faces: [[0, 4], [5, 5], [6, 12]] }, 1e-6);
    expect(w2.faces).toEqual([
      [0, 4],
      [5, 11],
    ]);
  });
});

// ---------------------------------------------------------------------------
// Features
// ---------------------------------------------------------------------------

function range(r: [number, number]): number[] {
  const out: number[] = [];
  for (let t = r[0]; t <= r[1]; t++) out.push(t);
  return out;
}

describe('featureAt on a plate with a round hole', () => {
  const w = 20;
  const h = 15;
  const r = 6;
  for (const n of [12, 16, 32, 64]) {
    for (const withFaces of [true, false]) {
      const label = `${n}-sided hole, ${withFaces ? 'CAD faces' : 'region growing'}`;
      const { b, top, bottom, walls, hole } = holedBox(n, w, r, h);
      const mesh = b.mesh('plate', withFaces);
      it(`${label}: hole is a cylinder`, () => {
        for (const tri of [hole[0], Math.floor((hole[0] + hole[1]) / 2), hole[1]]) {
          const f = featureAt(mesh, tri);
          expect(f.kind).toBe('cylinder');
          if (f.kind !== 'cylinder') return;
          // The vertices lie on the circumscribed circle, so the fitted radius is r up to float32 rounding (1e-6 relative).
          relClose(f.radius, r, 1e-5, 'radius');
          expect(Math.abs(f.axis[2])).toBeGreaterThan(1 - 1e-9);
          expect(Math.hypot(...f.axis)).toBeCloseTo(1, 12);
          expectVec(f.centre, [0, 0, h / 2], 1e-4, 'centre');
          relClose(f.length, h, 1e-6, 'length');
          // no leak across the sharp rim, all hole strips found
          expect(f.triangles).toEqual(range(hole));
        }
      });
      it(`${label}: faces are planes`, () => {
        const ft = featureAt(mesh, top[0] + 3);
        expect(ft.kind).toBe('plane');
        if (ft.kind !== 'plane') return;
        expectVec(ft.axis, [0, 0, 1], 1e-9, 'top normal');
        expectVec(ft.centre, [0, 0, h], 1e-4, 'top centre');
        expect(ft.triangles).toEqual(range(top));
        const fb = featureAt(mesh, bottom[1]);
        expect(fb.kind).toBe('plane');
        if (fb.kind !== 'plane') return;
        expectVec(fb.axis, [0, 0, -1], 1e-9, 'bottom normal');
        expect(fb.triangles).toEqual(range(bottom));
        const fw = featureAt(mesh, walls[0][0]); // wall at y = +w
        expect(fw.kind).toBe('plane');
        if (fw.kind !== 'plane') return;
        expectVec(fw.axis, [0, 1, 0], 1e-9, 'wall normal');
        expectVec(fw.centre, [0, w, h / 2], 1e-4, 'wall centre');
        expect(fw.triangles).toEqual(range(walls[0]));
      });
    }
  }
});

describe('featureAt on other shapes', () => {
  it('unsymmetrical flat face: the top of an L prism', () => {
    const poly: [number, number][] = [
      [0, 0],
      [3, 0],
      [3, 1],
      [1, 1],
      [1, 2],
      [0, 2],
    ];
    const b = prism(poly, 0, 2);
    for (const withFaces of [true, false]) {
      const mesh = b.mesh('L', withFaces);
      const f = featureAt(mesh, b.faces[0][0] + 1);
      expect(f.kind).toBe('plane');
      if (f.kind !== 'plane') return;
      expectVec(f.centre, [1.25, 0.75, 2], 1e-6, 'centre');
      expectVec(f.axis, [0, 0, 1], 1e-9, 'normal');
      expect(f.triangles).toEqual(range(b.faces[0]));
      // first side wall: y = 0, normal -y
      const wall = featureAt(mesh, b.faces[2][0]);
      expect(wall.kind).toBe('plane');
      if (wall.kind === 'plane') expectVec(wall.axis, [0, -1, 0], 1e-9, 'wall normal');
    }
  });

  it('a pin: cylinder with its centre, radius and length', () => {
    const poly = ngon(24, 5).map((p): [number, number] => [p[0] + 7, p[1] - 3]);
    const b = prism(poly, 2, 22, () => 1); // the whole side is one CAD face
    for (const withFaces of [true, false]) {
      const mesh = b.mesh('pin', withFaces);
      const f = featureAt(mesh, b.faces[2][0]);
      expect(f.kind).toBe('cylinder');
      if (f.kind !== 'cylinder') return;
      relClose(f.radius, 5, 1e-5);
      relClose(f.length, 20, 1e-6);
      expectVec(f.centre, [7, -3, 12], 1e-4, 'centre');
      expect(Math.abs(f.axis[2])).toBeGreaterThan(1 - 1e-9);
      expect(f.triangles).toHaveLength(48);
    }
  });

  it('sphere', () => {
    const mesh = uvSphere(10, 24, 48, [5, -3, 2]);
    const nT = mesh.indices.length / 3;
    for (const tri of [0, 100, nT - 1, Math.floor(nT / 2)]) {
      const f = featureAt(mesh, tri);
      expect(f.kind).toBe('sphere');
      if (f.kind !== 'sphere') return;
      relClose(f.radius, 10, 1e-5, 'radius');
      expectVec(f.centre, [5, -3, 2], 1e-4, 'centre');
      expect(f.triangles).toHaveLength(nT);
    }
  });

  function coneMesh(): Mesh {
    const n = 32;
    const rBase = 10;
    const H = 30;
    const b = new Builder();
    const ring = ngon(n, rBase).map((p) => b.v(p[0], p[1], 0));
    const apex = b.v(0, 0, H);
    const centre = b.v(0, 0, 0);
    for (let k = 0; k < n; k++) b.t(ring[k], ring[(k + 1) % n], apex);
    b.face(0);
    const s = b.count();
    for (let k = 0; k < n; k++) b.t(centre, ring[(k + 1) % n], ring[k]);
    b.face(s);
    return b.mesh('cone');
  }

  it('a cone is not a cylinder', () => {
    for (const withFaces of [true, false]) {
      const mesh = coneMesh();
      if (!withFaces) delete mesh.faces;
      const f = featureAt(mesh, 5);
      expect(f.kind).toBe('other');
      expect(f.triangles).toHaveLength(32);
      // area centroid of the lateral surface: every triangle has its centroid at one third of the height
      expectVec(f.centre, [0, 0, 10], 1e-4, 'centre');
      // the flat base is a plane
      const base = featureAt(mesh, 40);
      expect(base.kind).toBe('plane');
    }
  });

  /** Quarter (or other) arc of a cylinder around the y axis through the origin, radius rad, from angle 0 to `sweep`, length len. */
  function arcPatch(rad: number, sweep: number, len: number, k: number): Mesh {
    const b = new Builder();
    const lo: number[] = [];
    const hi: number[] = [];
    for (let i = 0; i <= k; i++) {
      const a = (sweep * i) / k;
      lo.push(b.v(rad * Math.cos(a), 0, rad * Math.sin(a)));
      hi.push(b.v(rad * Math.cos(a), len, rad * Math.sin(a)));
    }
    for (let i = 0; i < k; i++) {
      b.t(lo[i], lo[i + 1], hi[i + 1]);
      b.t(lo[i], hi[i + 1], hi[i]);
    }
    return b.mesh('patch', false);
  }

  it('a 90 degree fillet patch is a cylinder with the right axis and radius', () => {
    const mesh = arcPatch(8, Math.PI / 2, 20, 8);
    const f = featureAt(mesh, 3);
    expect(f.kind).toBe('cylinder');
    if (f.kind !== 'cylinder') return;
    relClose(f.radius, 8, 1e-5, 'radius');
    expect(Math.abs(f.axis[1])).toBeGreaterThan(1 - 1e-9);
    expectVec(f.centre, [0, 10, 0], 1e-4, 'centre');
    relClose(f.length, 20, 1e-6, 'length');
    expect(f.triangles).toHaveLength(16);
    // half a pipe
    const half = featureAt(arcPatch(8, Math.PI, 20, 12), 0);
    expect(half.kind).toBe('cylinder');
    if (half.kind === 'cylinder') relClose(half.radius, 8, 1e-5);
  });

  it('a fillet between two flat faces, given as CAD faces, is separated from its neighbours', () => {
    const W = 30;
    const R = 8;
    const k = 6;
    const poly: [number, number][] = [
      [0, 0],
      [W, 0],
    ];
    for (let i = 0; i <= k; i++) {
      const a = ((Math.PI / 2) * i) / k;
      poly.push([W - R + R * Math.cos(a), W - R + R * Math.sin(a)]);
    }
    poly.push([0, W]);
    // edges: 0 bottom, 1 right, 2..k+1 arc, k+2 top, k+3 left
    const b = prism(poly, 0, 12, (e) => (e >= 2 && e <= k + 1 ? 100 : e));
    const mesh = b.mesh('block');
    expect(mesh.faces).toHaveLength(2 + 1 + 1 + 1 + 1 + 1);
    const arcFace = mesh.faces![4];
    expect(arcFace[1] - arcFace[0] + 1).toBe(2 * k);
    const f = featureAt(mesh, arcFace[0] + 3);
    expect(f.kind).toBe('cylinder');
    if (f.kind !== 'cylinder') return;
    relClose(f.radius, R, 1e-5, 'radius');
    expectVec(f.centre, [W - R, W - R, 6], 1e-4, 'centre');
    expect(Math.abs(f.axis[2])).toBeGreaterThan(1 - 1e-9);
    relClose(f.length, 12, 1e-6);
    const right = featureAt(mesh, mesh.faces![3][0]);
    expect(right.kind).toBe('plane');
    if (right.kind === 'plane') expectVec(right.axis, [1, 0, 0], 1e-9, 'normal');
  });

  it('a triangle that no face range holds falls back to region growing; bad triangle numbers throw', () => {
    const mesh = arcPatch(8, Math.PI / 2, 20, 8);
    mesh.faces = [[0, 1]];
    const f = featureAt(mesh, 10);
    expect(f.kind).toBe('cylinder');
    expect(f.triangles).toHaveLength(16);
    expect(() => featureAt(mesh, 99)).toThrow(Error);
    expect(() => featureAt(mesh, -1)).toThrow(Error);
  });

  it('a very small maxAngle still finds the arc, through its strips of one width', () => {
    const mesh = arcPatch(8, Math.PI / 2, 20, 8); // 11.25 degrees between strips
    const f = featureAt(mesh, 0, 5);
    expect(f.kind).toBe('cylinder');
    expect(f.triangles).toHaveLength(16);
    if (f.kind === 'cylinder') expect(f.radius).toBeCloseTo(8, 4);
  });
});

// ---------------------------------------------------------------------------
// circleThrough, nearestVertex
// ---------------------------------------------------------------------------

describe('circleThrough', () => {
  it('a known circle in a tilted plane', () => {
    const n: Vec3 = [1 / Math.sqrt(3), 1 / Math.sqrt(3), 1 / Math.sqrt(3)];
    const u: Vec3 = [1 / Math.sqrt(2), -1 / Math.sqrt(2), 0];
    const v: Vec3 = [n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]];
    const c0: Vec3 = [1, 2, 3];
    const rad = 7.5;
    const at = (th: number): Vec3 => [0, 1, 2].map((k) => c0[k] + rad * (Math.cos(th) * u[k] + Math.sin(th) * v[k])) as Vec3;
    const res = circleThrough(at(0.3), at(1.9), at(4.0));
    expect(res).not.toBeNull();
    expectVec(res!.centre, c0, 1e-12, 'centre');
    expect(res!.radius).toBeCloseTo(rad, 12);
    // u x v = n, and the points run counter-clockwise about n
    expectVec(res!.axis, n, 1e-12, 'axis');
    const rev = circleThrough(at(4.0), at(1.9), at(0.3));
    expectVec(rev!.axis, [-n[0], -n[1], -n[2]], 1e-12, 'reversed axis');
  });

  it('collinear points give null', () => {
    expect(circleThrough([0, 0, 0], [1, 1, 1], [2, 2, 2])).toBeNull();
    expect(circleThrough([0, 0, 0], [0, 0, 0], [1, 0, 0])).toBeNull();
  });

  it('a hole centre from three picks on a mesh hole', () => {
    const { b } = holedBox(32, 20, 6, 15);
    const mesh = b.mesh();
    // vertices 0, 2*5 and 2*13 are top rim points (even ids are the top ring)
    const P = (i: number): Vec3 => [mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]];
    const res = circleThrough(P(0), P(10), P(26));
    expectVec(res!.centre, [0, 0, 15], 1e-5, 'centre');
    expect(res!.radius).toBeCloseTo(6, 5);
  });
});

describe('nearestVertex', () => {
  it('finds the closest corner of a box', () => {
    const mesh = boxMesh(20, 30, 40);
    const r = nearestVertex(mesh, [9, 14, -19]);
    expectVec(r.pos, [10, 15, -20], 0, 'pos');
    expect(r.distance).toBeCloseTo(Math.sqrt(3), 12);
    expect(mesh.positions[3 * r.index]).toBe(10);
    const far = nearestVertex(mesh, [-100, -100, 100]);
    expectVec(far.pos, [-10, -15, 20], 0, 'pos');
  });
  it('an empty mesh throws', () => {
    expect(() => nearestVertex({ name: 'e', positions: new Float32Array(0), indices: new Uint32Array(0) }, [0, 0, 0])).toThrow(Error);
  });
});

// ---------------------------------------------------------------------------
// Performance
// ---------------------------------------------------------------------------

describe('performance with about 200 000 triangles', () => {
  it('parses a binary STL, computes properties and picks a feature quickly', () => {
    const big = uvSphere(50, 224, 448);
    const nT = big.indices.length / 3;
    expect(nT).toBeGreaterThan(190000);
    const buf = writeBinaryStl(big);
    let t0 = performance.now();
    const m = parseSTL(buf);
    const tParse = performance.now() - t0;
    expect(m.indices.length / 3).toBe(nT);
    t0 = performance.now();
    const p = meshProperties(m);
    const tProps = performance.now() - t0;
    relClose(p.volume, (4 / 3) * Math.PI * 50 ** 3, 2e-4, 'volume');
    expect(p.closed).toBe(true);
    t0 = performance.now();
    const f = featureAt(m, 1000);
    const tFeature = performance.now() - t0;
    t0 = performance.now();
    featureAt(m, 5000); // adjacency is cached; only the region growing and the fit
    const tSecond = performance.now() - t0;
    expect(f.kind).toBe('sphere');
    expect(tParse).toBeLessThan(1000);
    expect(tProps).toBeLessThan(1000);
    expect(tFeature).toBeLessThan(3000);
    expect(tSecond).toBeLessThan(tFeature);
  });
});
