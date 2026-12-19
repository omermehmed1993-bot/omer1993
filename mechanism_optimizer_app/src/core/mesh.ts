// Triangle meshes for CAD shape import: STL and OBJ readers, mass properties of a
// closed mesh, and recognition of the surface feature (flat face, hole, pin, ball)
// under a picked triangle. Units: lengths in mm. No dependencies, no Node APIs.

import type { Vec3 } from './types';

export interface Mesh {
  name: string;
  positions: Float32Array; // x, y, z per vertex, mm
  indices: Uint32Array; // three vertex numbers per triangle
  /** Optional: triangle ranges that belong to one face of the original CAD solid: [firstTriangle, lastTriangle] inclusive. */
  faces?: [number, number][];
}

// ---------------------------------------------------------------------------
// Vertex merging by exact coordinates (used by the STL reader)
// ---------------------------------------------------------------------------

/**
 * Turns a triangle soup (9 floats per triangle) into an indexed mesh. Vertices with identical
 * coordinates become one vertex. Triangles that use a vertex twice are dropped.
 */
function mergeExact(raw: Float32Array): { positions: Float32Array; indices: Uint32Array } {
  const corners = raw.length / 3;
  for (let i = 0; i < raw.length; i++) raw[i] += 0; // turns -0 into +0 so that both hash alike
  const bits = new Uint32Array(raw.buffer, raw.byteOffset, raw.length);
  let size = 16;
  while (size < corners * 2) size <<= 1;
  const mask = size - 1;
  const table = new Int32Array(size).fill(-1);
  const pos = new Float32Array(raw.length);
  const posBits = new Uint32Array(pos.buffer);
  const corner = new Uint32Array(corners);
  let count = 0;
  for (let c = 0; c < corners; c++) {
    const x = bits[3 * c];
    const y = bits[3 * c + 1];
    const z = bits[3 * c + 2];
    let h = Math.imul(x, 0x9e3779b1) ^ Math.imul(y, 0x85ebca6b) ^ Math.imul(z, 0xc2b2ae35);
    h ^= h >>> 15;
    h = Math.imul(h, 0x2c1b3c6d);
    h ^= h >>> 13;
    let slot = h & mask;
    for (;;) {
      const v = table[slot];
      if (v < 0) {
        table[slot] = count;
        pos[3 * count] = raw[3 * c];
        pos[3 * count + 1] = raw[3 * c + 1];
        pos[3 * count + 2] = raw[3 * c + 2];
        corner[c] = count++;
        break;
      }
      if (posBits[3 * v] === x && posBits[3 * v + 1] === y && posBits[3 * v + 2] === z) {
        corner[c] = v;
        break;
      }
      slot = (slot + 1) & mask;
    }
  }
  return dropDegenerate(pos.slice(0, 3 * count), corner);
}

function dropDegenerate(positions: Float32Array, corner: Uint32Array): { positions: Float32Array; indices: Uint32Array } {
  const nT = corner.length / 3;
  const out = new Uint32Array(corner.length);
  let k = 0;
  for (let t = 0; t < nT; t++) {
    const a = corner[3 * t];
    const b = corner[3 * t + 1];
    const c = corner[3 * t + 2];
    if (a === b || b === c || a === c) continue;
    out[k++] = a;
    out[k++] = b;
    out[k++] = c;
  }
  return { positions, indices: out.slice(0, k) };
}

// ---------------------------------------------------------------------------
// STL
// ---------------------------------------------------------------------------

function soupToMesh(raw: Float32Array, name: string): Mesh {
  for (let i = 0; i < raw.length; i++) {
    if (!Number.isFinite(raw[i])) throw new Error('The STL file contains a coordinate that is not a number');
  }
  const { positions, indices } = mergeExact(raw);
  if (indices.length === 0) throw new Error('The STL file has no triangles');
  return { name, positions, indices };
}

const NUM = '[-+]?(?:\\d+\\.?\\d*|\\.\\d+)(?:[eE][-+]?\\d+)?';

/** Binary or ASCII STL (detected from the content, not the name). Vertices that coincide are merged; triangles with a repeated vertex are dropped. */
export function parseSTL(data: ArrayBuffer, name?: string): Mesh {
  const bytes = data.byteLength;
  let declared = -1;
  let view: DataView | null = null;
  if (bytes >= 84) {
    view = new DataView(data);
    declared = view.getUint32(80, true);
  }
  const readBinary = (n: number): Mesh => {
    const raw = new Float32Array(n * 9);
    let off = 84;
    for (let i = 0; i < n; i++) {
      off += 12; // facet normal, not used
      for (let k = 0; k < 9; k++) {
        raw[i * 9 + k] = view!.getFloat32(off, true);
        off += 4;
      }
      off += 2; // attribute byte count
    }
    return soupToMesh(raw, name ?? 'mesh');
  };
  // A binary file has exactly 84 + 50 * n bytes. The word "solid" at the start proves nothing.
  if (declared >= 0 && 84 + 50 * declared === bytes) return readBinary(declared);

  const text = new TextDecoder().decode(new Uint8Array(data));
  const re = new RegExp(`vertex\\s+(${NUM})\\s+(${NUM})\\s+(${NUM})`, 'gi');
  const values: number[] = [];
  for (let m = re.exec(text); m !== null; m = re.exec(text)) {
    values.push(parseFloat(m[1]), parseFloat(m[2]), parseFloat(m[3]));
  }
  // Corner lines that the pattern above did not take have numbers it cannot read.
  const corners = (text.match(/\bvertex\b/gi) ?? []).length;
  if (corners > values.length / 3) {
    const bad = corners - values.length / 3;
    // a single one at the very end of a file that never closes its solid is a file that was cut off
    if (bad === 1 && !/\bendsolid\b/i.test(text) && !/\n/.test(text.slice(text.search(/vertex(?![\s\S]*vertex)/i)).trimEnd())) throw new Error('The STL file is cut short');
    throw new Error(`${bad} corner line${bad === 1 ? '' : 's'} of the STL file ${bad === 1 ? 'has' : 'have'} numbers that cannot be read (a decimal comma or "nan", for example)`);
  }
  if (values.length === 0) {
    const b = new Uint8Array(data, 0, Math.min(4, bytes));
    const wide = bytes >= 4 && ((b[0] === 0xff && b[1] === 0xfe) || (b[0] === 0xfe && b[1] === 0xff) || (b[1] === 0 && b[3] === 0 && b[0] !== 0) || (b[0] === 0 && b[2] === 0 && b[1] !== 0));
    if (wide) throw new Error('The STL file is saved as UTF-16 text; save it as plain text (ASCII or UTF-8) or as a binary STL');
    // No ASCII facets. Maybe a binary file with trailing bytes, or one that is cut short.
    if (declared > 0 && 84 + 50 * declared < bytes) return readBinary(declared);
    if (declared > 0 && declared < 50_000_000 && !/^\s*solid\s[\s\S]*facet/i.test(text)) {
      throw new Error('The STL file is cut short');
    }
    throw new Error('This is not an STL file');
  }
  if (values.length % 9 !== 0) throw new Error('The STL file is cut short');
  const solid = /^\s*solid[ \t]*([^\r\n]*)/i.exec(text);
  const solidName = solid ? solid[1].trim() : '';
  return soupToMesh(Float32Array.from(values), name ?? (solidName || 'mesh'));
}

// ---------------------------------------------------------------------------
// OBJ
// ---------------------------------------------------------------------------

/**
 * Splits a polygon, given by its vertex numbers in order, into triangles that lie inside it. Ears are cut
 * in the polygon's own plane (its Newell normal), which is right for a polygon with notches as well; a fan
 * from the first corner would cover area outside such a polygon.
 */
function triangulate(ids: number[], V: number[], out: number[]): void {
  const n = ids.length;
  if (n < 3) return;
  if (n === 3) {
    out.push(ids[0], ids[1], ids[2]);
    return;
  }
  let nx = 0;
  let ny = 0;
  let nz = 0;
  for (let i = 0; i < n; i++) {
    const a = 3 * ids[i];
    const b = 3 * ids[(i + 1) % n];
    nx += (V[a + 1] - V[b + 1]) * (V[a + 2] + V[b + 2]);
    ny += (V[a + 2] - V[b + 2]) * (V[a] + V[b]);
    nz += (V[a] - V[b]) * (V[a + 1] + V[b + 1]);
  }
  const len = Math.hypot(nx, ny, nz);
  const rest: number[] = [];
  for (let i = 0; i < n; i++) rest.push(i);
  if (len > 0) {
    nx /= len;
    ny /= len;
    nz /= len;
    // two directions in the plane, so that the outline runs anticlockwise
    const h: Vec3 = Math.abs(nx) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    let ux = ny * h[2] - nz * h[1];
    let uy = nz * h[0] - nx * h[2];
    let uz = nx * h[1] - ny * h[0];
    const ul = Math.hypot(ux, uy, uz);
    ux /= ul;
    uy /= ul;
    uz /= ul;
    const wx = ny * uz - nz * uy;
    const wy = nz * ux - nx * uz;
    const wz = nx * uy - ny * ux;
    const x: number[] = [];
    const y: number[] = [];
    for (let i = 0; i < n; i++) {
      const a = 3 * ids[i];
      x.push(V[a] * ux + V[a + 1] * uy + V[a + 2] * uz);
      y.push(V[a] * wx + V[a + 1] * wy + V[a + 2] * wz);
    }
    const side = (a: number, b: number, c: number) => (x[b] - x[a]) * (y[c] - y[a]) - (y[b] - y[a]) * (x[c] - x[a]);
    // a polygon without a notch is a fan from its first corner
    let convex = true;
    for (let i = 0; convex && i < n; i++) if (side((i + n - 1) % n, i, (i + 1) % n) < 0) convex = false;
    let guard = convex ? 0 : n * n;
    while (rest.length > 3 && guard-- > 0) {
      let cut = false;
      for (let k = 0; k < rest.length; k++) {
        const a = rest[(k + rest.length - 1) % rest.length];
        const b = rest[k];
        const c = rest[(k + 1) % rest.length];
        const turn = side(a, b, c);
        if (!(turn > 0)) continue; // a notch or a straight corner is not an ear
        let empty = true;
        for (const j of rest) {
          if (j === a || j === b || j === c) continue;
          if (side(a, b, j) > 0 && side(b, c, j) > 0 && side(c, a, j) > 0) {
            empty = false;
            break;
          }
        }
        if (!empty) continue;
        out.push(ids[a], ids[b], ids[c]);
        rest.splice(k, 1);
        cut = true;
        break;
      }
      if (!cut) break;
    }
  }
  // what is left (a triangle, or an outline without area) as a fan
  for (let k = 1; k + 1 < rest.length; k++) out.push(ids[rest[0]], ids[rest[k]], ids[rest[k + 1]]);
}

/**
 * Wavefront OBJ text: one mesh per `o` or `g` block that has faces (a file without blocks gives one mesh).
 * Polygons are split into triangles inside their own outline, so one with a notch is covered correctly.
 * Negative (relative) indices are supported. Only `v` and `f`
 * matter; other lines are ignored. Vertices are not merged; each mesh holds only the vertices it uses.
 */
export function parseOBJ(text: string, name?: string): Mesh[] {
  const defaultName = name ?? 'mesh';
  const vertices: number[] = [];
  interface Block {
    name: string;
    tris: number[];
  }
  const blocks: Block[] = [];
  let cur: Block | null = null;
  const lines = text.split(/\r\n|\r|\n/);
  for (let ln = 0; ln < lines.length; ln++) {
    const line = lines[ln].trim();
    if (line === '' || line.charCodeAt(0) === 35) continue; // '#'
    const parts = line.split(/\s+/);
    const key = parts[0];
    if (key === 'v') {
      const x = parseFloat(parts[1]);
      const y = parseFloat(parts[2]);
      const z = parseFloat(parts[3]);
      if (!(Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z))) {
        throw new Error(`OBJ line ${ln + 1}: a vertex needs three numbers`);
      }
      vertices.push(x, y, z);
    } else if (key === 'o' || key === 'g') {
      const blockName = parts.slice(1).join(' ') || defaultName;
      if (cur && cur.tris.length === 0) cur.name = blockName;
      else {
        cur = { name: blockName, tris: [] };
        blocks.push(cur);
      }
    } else if (key === 'f') {
      if (!cur) {
        cur = { name: defaultName, tris: [] };
        blocks.push(cur);
      }
      const nv = vertices.length / 3;
      const ids: number[] = [];
      for (let k = 1; k < parts.length; k++) {
        const n = parseInt(parts[k].split('/')[0], 10);
        const idx = n < 0 ? nv + n : n - 1;
        if (!Number.isInteger(idx) || Number.isNaN(n) || idx < 0 || idx >= nv) {
          throw new Error(`OBJ line ${ln + 1}: face refers to a vertex that does not exist`);
        }
        ids.push(idx);
      }
      triangulate(ids, vertices, cur.tris);
    }
  }
  const meshes: Mesh[] = [];
  const nv = vertices.length / 3;
  for (const b of blocks) {
    if (b.tris.length === 0) continue;
    const local = new Int32Array(nv).fill(-1);
    const pos: number[] = [];
    const idx = new Uint32Array(b.tris.length);
    for (let i = 0; i < b.tris.length; i++) {
      const g = b.tris[i];
      if (local[g] < 0) {
        local[g] = pos.length / 3;
        pos.push(vertices[3 * g], vertices[3 * g + 1], vertices[3 * g + 2]);
      }
      idx[i] = local[g];
    }
    meshes.push({ name: b.name, positions: Float32Array.from(pos), indices: idx });
  }
  return meshes;
}

// ---------------------------------------------------------------------------
// Bounds and welding
// ---------------------------------------------------------------------------

function boundsOf(p: Float32Array): { min: Vec3; max: Vec3 } {
  if (p.length === 0) return { min: [0, 0, 0], max: [0, 0, 0] };
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < p.length; i += 3) {
    for (let k = 0; k < 3; k++) {
      const v = p[i + k];
      if (v < min[k]) min[k] = v;
      if (v > max[k]) max[k] = v;
    }
  }
  return { min, max };
}

/**
 * Merge vertices closer than `tolerance` (default: 1e-6 of the bounding-box diagonal) and drop triangles that
 * become degenerate. Vertices that no triangle uses afterwards are removed. `faces`: when no triangle is
 * dropped they are kept as they are; otherwise each range is remapped to the triangles that remain
 * (triangle order is preserved) and a range that loses all its triangles is dropped.
 * Merging is greedy: a vertex joins the first earlier representative within the tolerance.
 */
export function weld(mesh: Mesh, tolerance?: number): Mesh {
  const P = mesh.positions;
  const nV = P.length / 3;
  const nT = mesh.indices.length / 3;
  const b = boundsOf(P);
  const diag = Math.hypot(b.max[0] - b.min[0], b.max[1] - b.min[1], b.max[2] - b.min[2]);
  const tol = tolerance ?? 1e-6 * diag;
  const cell = tol > 0 ? tol : 1;
  const tol2 = tol * tol;
  const grid = new Map<number, number[]>();
  const key = (ix: number, iy: number, iz: number): number =>
    Math.imul(ix | 0, 73856093) ^ Math.imul(iy | 0, 19349663) ^ Math.imul(iz | 0, 83492791);
  const rep: number[] = []; // positions of representatives
  const remap = new Int32Array(nV);
  for (let i = 0; i < nV; i++) {
    const x = P[3 * i];
    const y = P[3 * i + 1];
    const z = P[3 * i + 2];
    const ix = Math.floor(x / cell);
    const iy = Math.floor(y / cell);
    const iz = Math.floor(z / cell);
    let found = -1;
    search: for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        for (let dz = -1; dz <= 1; dz++) {
          const list = grid.get(key(ix + dx, iy + dy, iz + dz));
          if (!list) continue;
          for (const j of list) {
            const ex = rep[3 * j] - x;
            const ey = rep[3 * j + 1] - y;
            const ez = rep[3 * j + 2] - z;
            if (ex * ex + ey * ey + ez * ez <= tol2) {
              found = j;
              break search;
            }
          }
        }
      }
    }
    if (found < 0) {
      found = rep.length / 3;
      rep.push(x, y, z);
      const k = key(ix, iy, iz);
      const list = grid.get(k);
      if (list) list.push(found);
      else grid.set(k, [found]);
    }
    remap[i] = found;
  }
  // Triangles that survive, with the representative numbers.
  const kept: number[] = [];
  const keptBefore = new Int32Array(nT + 1);
  for (let t = 0; t < nT; t++) {
    keptBefore[t] = kept.length / 3;
    const a = remap[mesh.indices[3 * t]];
    const bb = remap[mesh.indices[3 * t + 1]];
    const c = remap[mesh.indices[3 * t + 2]];
    if (a === bb || bb === c || a === c) continue;
    kept.push(a, bb, c);
  }
  keptBefore[nT] = kept.length / 3;
  // Compact the vertices that are still used.
  const nR = rep.length / 3;
  const compact = new Int32Array(nR).fill(-1);
  const pos: number[] = [];
  const idx = new Uint32Array(kept.length);
  for (let i = 0; i < kept.length; i++) {
    const r = kept[i];
    if (compact[r] < 0) {
      compact[r] = pos.length / 3;
      pos.push(rep[3 * r], rep[3 * r + 1], rep[3 * r + 2]);
    }
    idx[i] = compact[r];
  }
  const out: Mesh = { name: mesh.name, positions: Float32Array.from(pos), indices: idx };
  if (mesh.faces) {
    if (kept.length / 3 === nT) out.faces = mesh.faces.map((f) => [f[0], f[1]] as [number, number]);
    else {
      const faces: [number, number][] = [];
      for (const [f0, f1] of mesh.faces) {
        const lo = Math.max(0, Math.min(nT, f0));
        const hi = Math.max(-1, Math.min(nT - 1, f1));
        if (hi < lo) continue;
        const first = keptBefore[lo];
        const last = keptBefore[hi + 1] - 1;
        if (last >= first) faces.push([first, last]);
      }
      out.faces = faces;
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Mass properties
// ---------------------------------------------------------------------------

export interface MeshProperties {
  triangles: number;
  bounds: { min: Vec3; max: Vec3 };
  area: number; // mm²
  volume: number; // mm³, positive whichever way the triangles are wound
  centroid: Vec3; // of the enclosed volume, mm
  /** Inertia of the enclosed volume about its centroid for unit density, mm^5: [Ixx, Iyy, Izz, Ixy, Ixz, Iyz], where Ixy etc. are the off-diagonal ENTRIES of the inertia matrix (Ixy = -∫ x y dV). */
  inertia: [number, number, number, number, number, number];
  /** True when every edge is shared by exactly two triangles with opposite directions (a closed, consistently wound surface). */
  closed: boolean;
  /** Number of edges that are not shared by exactly two triangles. */
  openEdges: number;
  /** Number of separate pieces (sets of triangles joined through shared vertices). */
  pieces: number;
}

// Three skew directions for telling whether a point lies inside a closed piece.
const RAYS: Vec3[] = [
  [0.5377, 0.2183, 0.8143],
  [-0.3391, 0.8672, 0.3648],
  [0.7411, -0.6093, 0.2817],
];

/**
 * Area, volume, centroid and inertia of the volume enclosed by the mesh. The volume is the sum of signed
 * tetrahedra between each triangle and the centre of the bounding box (exact polynomial integration of
 * 1, x and x_i x_j over each tetrahedron); the sign is flipped when the mesh is wound inwards, for each
 * separate closed piece on its own, and a piece inside another counts as a cavity.
 * Accumulation is in doubles; the achievable accuracy is set by the float32 vertex positions.
 */
export function meshProperties(mesh: Mesh): MeshProperties {
  const P = mesh.positions;
  const I = mesh.indices;
  const nT = I.length / 3;
  const bounds = boundsOf(P);
  const ox = (bounds.min[0] + bounds.max[0]) / 2;
  const oy = (bounds.min[1] + bounds.max[1]) / 2;
  const oz = (bounds.min[2] + bounds.max[2]) / 2;

  // Separate pieces: triangles that share a vertex, directly or through others.
  const nV = P.length / 3;
  const parent = new Int32Array(nV);
  for (let v = 0; v < nV; v++) parent[v] = v;
  const find = (v: number): number => {
    while (parent[v] !== v) {
      parent[v] = parent[parent[v]];
      v = parent[v];
    }
    return v;
  };
  for (let t = 0; t < nT; t++) {
    const r0 = find(I[3 * t]);
    const r1 = find(I[3 * t + 1]);
    const r2 = find(I[3 * t + 2]);
    if (r1 !== r0) parent[r1] = r0;
    if (r2 !== r0) parent[find(r2)] = r0;
  }
  const pieceOfRoot = new Map<number, number>();
  const piece = new Int32Array(nT);
  for (let t = 0; t < nT; t++) {
    const r = find(I[3 * t]);
    let k = pieceOfRoot.get(r);
    if (k === undefined) {
      k = pieceOfRoot.size;
      pieceOfRoot.set(r, k);
    }
    piece[t] = k;
  }
  const nPieces = pieceOfRoot.size;

  // Per piece: 6 * signed volume, 24 * first moments (3), 120 * second moments (6), then its box (6).
  const W = 16;
  const acc = new Float64Array(nPieces * W);
  for (let k = 0; k < nPieces; k++) {
    acc[k * W + 10] = acc[k * W + 11] = acc[k * W + 12] = Infinity;
    acc[k * W + 13] = acc[k * W + 14] = acc[k * W + 15] = -Infinity;
  }
  let area = 0;
  for (let t = 0; t < nT; t++) {
    const i0 = 3 * I[3 * t];
    const i1 = 3 * I[3 * t + 1];
    const i2 = 3 * I[3 * t + 2];
    const ax = P[i0] - ox;
    const ay = P[i0 + 1] - oy;
    const az = P[i0 + 2] - oz;
    const bx = P[i1] - ox;
    const by = P[i1 + 1] - oy;
    const bz = P[i1 + 2] - oz;
    const cx = P[i2] - ox;
    const cy = P[i2 + 1] - oy;
    const cz = P[i2 + 2] - oz;
    // area
    const ux = bx - ax;
    const uy = by - ay;
    const uz = bz - az;
    const vx = cx - ax;
    const vy = cy - ay;
    const vz = cz - az;
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    area += 0.5 * Math.sqrt(nx * nx + ny * ny + nz * nz);
    // tetrahedron (0, a, b, c): 6 V = a . (b x c)
    const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    const sx = ax + bx + cx;
    const sy = ay + by + cy;
    const sz = az + bz + cz;
    const o = piece[t] * W;
    acc[o] += det;
    acc[o + 1] += det * sx;
    acc[o + 2] += det * sy;
    acc[o + 3] += det * sz;
    // integral of x_i x_j = V / 20 * (sum v_i v_j + S_i S_j), vertex 0 at the origin
    acc[o + 4] += det * (ax * ax + bx * bx + cx * cx + sx * sx);
    acc[o + 5] += det * (ay * ay + by * by + cy * cy + sy * sy);
    acc[o + 6] += det * (az * az + bz * bz + cz * cz + sz * sz);
    acc[o + 7] += det * (ax * ay + bx * by + cx * cy + sx * sy);
    acc[o + 8] += det * (ax * az + bx * bz + cx * cz + sx * sz);
    acc[o + 9] += det * (ay * az + by * bz + cy * cz + sy * sz);
    acc[o + 10] = Math.min(acc[o + 10], ax, bx, cx);
    acc[o + 11] = Math.min(acc[o + 11], ay, by, cy);
    acc[o + 12] = Math.min(acc[o + 12], az, bz, cz);
    acc[o + 13] = Math.max(acc[o + 13], ax, bx, cx);
    acc[o + 14] = Math.max(acc[o + 14], ay, by, cy);
    acc[o + 15] = Math.max(acc[o + 15], az, bz, cz);
  }

  // Edge check. Each directed edge becomes key*2 + direction; after sorting, equal keys are adjacent.
  const edges = new Float64Array(3 * nT);
  let ne = 0;
  for (let t = 0; t < nT; t++) {
    for (let e = 0; e < 3; e++) {
      const a = I[3 * t + e];
      const b = I[3 * t + (e + 1) % 3];
      if (a === b) continue;
      edges[ne++] = a < b ? (a * nV + b) * 2 : (b * nV + a) * 2 + 1;
    }
  }
  const sorted = edges.subarray(0, ne).sort();
  let openEdges = 0;
  for (let i = 0; i < ne; ) {
    const k = Math.floor(sorted[i] / 2);
    let j = i;
    let dirSum = 0;
    while (j < ne && Math.floor(sorted[j] / 2) === k) {
      dirSum += sorted[j] - 2 * k;
      j++;
    }
    if (!(j - i === 2 && dirSum === 1)) openEdges++;
    i = j;
  }
  const closed = openEdges === 0 && nT > 0;

  // The sign each piece counts with. One piece, or an open surface: the whole mesh is turned so that its
  // volume is positive. Several closed pieces: each is turned on its own, so that a file holding solids
  // wound both ways (mirrored copies are often written inside out) still adds them up. A piece that lies
  // inside another one is a cavity of it and is taken off; a piece inside a cavity is a solid again.
  const factor = new Float64Array(nPieces);
  let whole = 0;
  for (let k = 0; k < nPieces; k++) whole += acc[k * W];
  factor.fill(whole < 0 ? -1 : 1);
  if (closed && nPieces > 1) {
    let budget = 60_000_000; // triangle tests; beyond this the pieces are taken as lying side by side
    const inside = (a: number, b: number): boolean => {
      // a corner of piece a, and rays from it in three skew directions against the triangles of piece b
      let t0 = 0;
      while (piece[t0] !== a) t0++;
      const px = P[3 * I[3 * t0]] - ox;
      const py = P[3 * I[3 * t0] + 1] - oy;
      const pz = P[3 * I[3 * t0] + 2] - oz;
      let votes = 0;
      for (const d of RAYS) {
        let hits = 0;
        for (let t = 0; t < nT; t++) {
          if (piece[t] !== b) continue;
          const i0 = 3 * I[3 * t];
          const i1 = 3 * I[3 * t + 1];
          const i2 = 3 * I[3 * t + 2];
          const e1x = P[i1] - P[i0];
          const e1y = P[i1 + 1] - P[i0 + 1];
          const e1z = P[i1 + 2] - P[i0 + 2];
          const e2x = P[i2] - P[i0];
          const e2y = P[i2 + 1] - P[i0 + 1];
          const e2z = P[i2 + 2] - P[i0 + 2];
          const hx = d[1] * e2z - d[2] * e2y;
          const hy = d[2] * e2x - d[0] * e2z;
          const hz = d[0] * e2y - d[1] * e2x;
          const det = e1x * hx + e1y * hy + e1z * hz;
          if (det === 0) continue;
          const sx = px - (P[i0] - ox);
          const sy = py - (P[i0 + 1] - oy);
          const sz = pz - (P[i0 + 2] - oz);
          const u = (sx * hx + sy * hy + sz * hz) / det;
          if (u < 0 || u > 1) continue;
          const qx = sy * e1z - sz * e1y;
          const qy = sz * e1x - sx * e1z;
          const qz = sx * e1y - sy * e1x;
          const v = (d[0] * qx + d[1] * qy + d[2] * qz) / det;
          if (v < 0 || u + v > 1) continue;
          if ((e2x * qx + e2y * qy + e2z * qz) / det > 0) hits++;
        }
        if (hits % 2 === 1) votes++;
      }
      return votes >= 2;
    };
    const depth = new Int32Array(nPieces);
    for (let a = 0; a < nPieces && budget > 0; a++) {
      for (let b = 0; b < nPieces && budget > 0; b++) {
        if (a === b) continue;
        const oa = a * W;
        const ob = b * W;
        // only a piece whose box lies within the other's box can be inside it
        if (acc[oa + 10] < acc[ob + 10] || acc[oa + 11] < acc[ob + 11] || acc[oa + 12] < acc[ob + 12]) continue;
        if (acc[oa + 13] > acc[ob + 13] || acc[oa + 14] > acc[ob + 14] || acc[oa + 15] > acc[ob + 15]) continue;
        budget -= 3 * nT;
        if (inside(a, b)) depth[a]++;
      }
    }
    if (budget > 0) for (let k = 0; k < nPieces; k++) factor[k] = (depth[k] % 2 === 0 ? 1 : -1) * (acc[k * W] < 0 ? -1 : 1);
  }
  let det6 = 0;
  let fx = 0;
  let fy = 0;
  let fz = 0;
  let mxx = 0;
  let myy = 0;
  let mzz = 0;
  let mxy = 0;
  let mxz = 0;
  let myz = 0;
  for (let k = 0; k < nPieces; k++) {
    const o = k * W;
    const f = factor[k];
    det6 += f * acc[o];
    fx += f * acc[o + 1];
    fy += f * acc[o + 2];
    fz += f * acc[o + 3];
    mxx += f * acc[o + 4];
    myy += f * acc[o + 5];
    mzz += f * acc[o + 6];
    mxy += f * acc[o + 7];
    mxz += f * acc[o + 8];
    myz += f * acc[o + 9];
  }
  const volume = Math.max(0, det6 / 6);
  let centroid: Vec3 = [ox, oy, oz];
  let inertia: MeshProperties['inertia'] = [0, 0, 0, 0, 0, 0];
  if (volume > 0) {
    const gx = fx / 24 / volume;
    const gy = fy / 24 / volume;
    const gz = fz / 24 / volume;
    centroid = [ox + gx, oy + gy, oz + gz];
    // second moments about the centroid
    const qxx = mxx / 120 - volume * gx * gx;
    const qyy = myy / 120 - volume * gy * gy;
    const qzz = mzz / 120 - volume * gz * gz;
    const qxy = mxy / 120 - volume * gx * gy;
    const qxz = mxz / 120 - volume * gx * gz;
    const qyz = myz / 120 - volume * gy * gz;
    inertia = [qyy + qzz, qxx + qzz, qxx + qyy, -qxy, -qxz, -qyz];
  }

  return {
    triangles: nT,
    bounds,
    area,
    volume,
    centroid,
    inertia,
    closed,
    openEdges,
    pieces: nPieces,
  };
}

/** Mass (kg), centre of mass (mm) and inertia about it (kg·m², [Ixx, Iyy, Izz, Ixy, Ixz, Iyz], off-diagonal entries of the matrix) for a density in kg/m³. */
export function massFromMesh(props: Pick<MeshProperties, 'volume' | 'centroid' | 'inertia'>, density: number): { mass: number; com: Vec3; inertia: number[] } {
  const mass = density * props.volume * 1e-9; // mm³ -> m³
  const k = density * 1e-15; // mm^5 -> m^5
  return { mass, com: [props.centroid[0], props.centroid[1], props.centroid[2]], inertia: props.inertia.map((v) => v * k) };
}

// ---------------------------------------------------------------------------
// Small linear algebra
// ---------------------------------------------------------------------------

/** Eigen decomposition of a symmetric 3x3 matrix (Jacobi). Values ascending, vectors[i] belongs to values[i]. */
function eigenSym3(m: number[][]): { values: number[]; vectors: Vec3[] } {
  const a = m.map((r) => r.slice());
  const v = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
  const pairs = [
    [0, 1],
    [0, 2],
    [1, 2],
  ];
  for (let sweep = 0; sweep < 50; sweep++) {
    const off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
    if (off < 1e-30) break;
    for (const [p, q] of pairs) {
      if (Math.abs(a[p][q]) < 1e-300) continue;
      const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = (theta >= 0 ? 1 : -1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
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
      for (let k = 0; k < 3; k++) {
        const vkp = v[k][p];
        const vkq = v[k][q];
        v[k][p] = c * vkp - s * vkq;
        v[k][q] = s * vkp + c * vkq;
      }
    }
  }
  const order = [0, 1, 2].sort((i, j) => a[i][i] - a[j][j]);
  return {
    values: order.map((i) => a[i][i]),
    vectors: order.map((i) => [v[0][i], v[1][i], v[2][i]] as Vec3),
  };
}

/** Solves A x = b by Gaussian elimination with partial pivoting; null when A is singular. */
function solveLinear(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  let scale = 0;
  for (const row of A) for (const v of row) scale = Math.max(scale, Math.abs(v));
  for (let c = 0; c < n; c++) {
    let piv = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
    if (Math.abs(M[piv][c]) <= 1e-12 * scale) return null;
    [M[c], M[piv]] = [M[piv], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}

// ---------------------------------------------------------------------------
// Surface features
// ---------------------------------------------------------------------------

export type Feature =
  | { kind: 'cylinder'; centre: Vec3; axis: Vec3; radius: number; length: number; triangles: number[] } // centre = middle of the axis segment covered by the surface; axis is a unit vector
  | { kind: 'plane'; centre: Vec3; axis: Vec3; triangles: number[] } // centre = area centroid of the flat region; axis = its unit normal
  | { kind: 'sphere'; centre: Vec3; radius: number; triangles: number[] }
  | { kind: 'other'; centre: Vec3; triangles: number[] }; // centre = area centroid of the region

interface Adjacency {
  triangles: number;
  nbr: Int32Array; // nbr[3t+e] = triangle across edge e of triangle t (edge from corner e to corner e+1), -1 if none
  normal: Float64Array; // unit normals, zero for degenerate triangles
  area: Float64Array;
}

const adjacencyCache = new WeakMap<Mesh, Adjacency>();

/**
 * Edge adjacency, triangle normals and areas, built once per mesh. Two triangles are neighbours when they share
 * an edge by vertex numbers (so the mesh should be welded); an edge used by more than two triangles links only
 * the first two.
 */
function adjacencyOf(mesh: Mesh): Adjacency {
  const nT = mesh.indices.length / 3;
  const cached = adjacencyCache.get(mesh);
  if (cached && cached.triangles === nT) return cached;
  const P = mesh.positions;
  const I = mesh.indices;
  const nV = P.length / 3;
  const nbr = new Int32Array(3 * nT).fill(-1);
  const normal = new Float64Array(3 * nT);
  const area = new Float64Array(nT);
  const open = new Map<number, number>(); // edge key -> 3t+e of the first user, -2 once paired
  for (let t = 0; t < nT; t++) {
    const i0 = 3 * I[3 * t];
    const i1 = 3 * I[3 * t + 1];
    const i2 = 3 * I[3 * t + 2];
    const ux = P[i1] - P[i0];
    const uy = P[i1 + 1] - P[i0 + 1];
    const uz = P[i1 + 2] - P[i0 + 2];
    const vx = P[i2] - P[i0];
    const vy = P[i2 + 1] - P[i0 + 1];
    const vz = P[i2 + 2] - P[i0 + 2];
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
    area[t] = len / 2;
    if (len > 0) {
      normal[3 * t] = nx / len;
      normal[3 * t + 1] = ny / len;
      normal[3 * t + 2] = nz / len;
    }
    for (let e = 0; e < 3; e++) {
      const a = I[3 * t + e];
      const b = I[3 * t + (e + 1) % 3];
      if (a === b) continue;
      const k = a < b ? a * nV + b : b * nV + a;
      const prev = open.get(k);
      if (prev === undefined) open.set(k, 3 * t + e);
      else if (prev >= 0) {
        nbr[prev] = t;
        nbr[3 * t + e] = Math.floor(prev / 3);
        open.set(k, -2);
      }
    }
  }
  const adj: Adjacency = { triangles: nT, nbr, normal, area };
  adjacencyCache.set(mesh, adj);
  return adj;
}

/** Triangles reached from `seed` across shared edges while neighbouring normals differ by less than maxAngle. */
function growRegion(adj: Adjacency, seed: number, maxAngle: number): number[] {
  const cosLimit = Math.cos((maxAngle * Math.PI) / 180);
  const seen = new Uint8Array(adj.triangles);
  const region: number[] = [seed];
  seen[seed] = 1;
  const n = adj.normal;
  for (let head = 0; head < region.length; head++) {
    const t = region[head];
    for (let e = 0; e < 3; e++) {
      const u = adj.nbr[3 * t + e];
      if (u < 0 || seen[u]) continue;
      const dot = n[3 * t] * n[3 * u] + n[3 * t + 1] * n[3 * u + 1] + n[3 * t + 2] * n[3 * u + 2];
      // A degenerate triangle has no normal; it is taken along.
      const degenerate = adj.area[t] === 0 || adj.area[u] === 0;
      if (degenerate || dot > cosLimit) {
        seen[u] = 1;
        region.push(u);
      }
    }
  }
  return region;
}

// Fit tolerances. Angles are measured between triangle normals, lengths relative to the region.
const PLANE_ANGLE = (2 * Math.PI) / 180; // largest angle between a triangle normal and the mean normal
const PLANE_FLAT = 0.002; // largest distance from the plane, as a fraction of the region size
const CYL_PERP = Math.sin((2 * Math.PI) / 180); // rms of (normal . axis) for a cylinder
const CYL_SPREAD = 0.003; // second eigenvalue of the normal covariance: below this the arc is under about 11 degrees
const SPHERE_NORMAL = Math.cos((25 * Math.PI) / 180); // largest angle between a triangle normal and the radius of a sphere
const ROUND_DEV = 0.002; // largest deviation of a vertex distance from the fitted radius, as a fraction of the radius
const SPHERE_SPREAD = 2 * Math.sin((2 * Math.PI) / 180); // the normals of a ball face point in all three directions: least rms component

function normalise(v: Vec3): Vec3 {
  const l = Math.hypot(v[0], v[1], v[2]);
  return l > 0 ? [v[0] / l, v[1] / l, v[2] / l] : [0, 0, 1];
}

/**
 * Classify a set of triangles by fitting. Order: plane, cylinder, sphere, other.
 *
 * Plane: every normal within 2 degrees of the mean normal and every vertex within 0.2 % of the region size
 * from the plane through the area centroid.
 *
 * Cylinder: the area-weighted covariance of the normals has one eigenvalue near zero (all normals perpendicular
 * to one direction, rms within 2 degrees); that eigenvector is the axis. The vertices are projected on the plane
 * perpendicular to the axis and a circle is fitted (algebraic least squares); all vertices must lie within
 * 0.2 % of the radius from it. A cone or a general swept patch fails one of the two tests. For a partial arc
 * the normals must span at least about 11 degrees (second covariance eigenvalue >= 0.003); a shorter arc has no
 * reliable axis and is a plane if it is flat enough, else 'other'. From about 90 degrees on, the fit is well conditioned.
 *
 * With `strict` (a region found by growing, not a CAD face) a cylinder must also be made of at least three
 * flat strips with different directions, and with three or four strips none may be much wider than the
 * others: two flat faces that meet at a shallow angle, or a face with a chamfer on each side, have corners
 * that lie on a circle exactly and would otherwise pass.
 *
 * Sphere: least-squares sphere through the vertices, all within 0.2 % of the radius, and every triangle
 * normal within 25 degrees of the radius through the triangle (a cone's base circle and apex alone would fit).
 */
function classify(mesh: Mesh, adj: Adjacency, tris: number[], strict = false): Feature {
  const P = mesh.positions;
  const I = mesh.indices;
  let A = 0;
  let acx = 0;
  let acy = 0;
  let acz = 0;
  const vset = new Set<number>();
  for (const t of tris) {
    const a = I[3 * t];
    const b = I[3 * t + 1];
    const c = I[3 * t + 2];
    vset.add(a);
    vset.add(b);
    vset.add(c);
    const w = adj.area[t];
    A += w;
    acx += (w * (P[3 * a] + P[3 * b] + P[3 * c])) / 3;
    acy += (w * (P[3 * a + 1] + P[3 * b + 1] + P[3 * c + 1])) / 3;
    acz += (w * (P[3 * a + 2] + P[3 * b + 2] + P[3 * c + 2])) / 3;
  }
  const verts = Array.from(vset);
  const nv = verts.length;
  // Vertices relative to their mean, in doubles.
  let mx = 0;
  let my = 0;
  let mz = 0;
  for (const v of verts) {
    mx += P[3 * v];
    my += P[3 * v + 1];
    mz += P[3 * v + 2];
  }
  mx /= nv;
  my /= nv;
  mz /= nv;
  const X = new Float64Array(3 * nv);
  let lo0 = Infinity,
    lo1 = Infinity,
    lo2 = Infinity,
    hi0 = -Infinity,
    hi1 = -Infinity,
    hi2 = -Infinity;
  for (let i = 0; i < nv; i++) {
    const v = verts[i];
    const x = P[3 * v] - mx;
    const y = P[3 * v + 1] - my;
    const z = P[3 * v + 2] - mz;
    X[3 * i] = x;
    X[3 * i + 1] = y;
    X[3 * i + 2] = z;
    lo0 = Math.min(lo0, x);
    hi0 = Math.max(hi0, x);
    lo1 = Math.min(lo1, y);
    hi1 = Math.max(hi1, y);
    lo2 = Math.min(lo2, z);
    hi2 = Math.max(hi2, z);
  }
  const size = Math.hypot(hi0 - lo0, hi1 - lo1, hi2 - lo2);
  const sorted = tris.slice().sort((p, q) => p - q);
  if (!(A > 0) || !(size > 0)) {
    return { kind: 'other', centre: [mx, my, mz], triangles: sorted };
  }
  const centre: Vec3 = [acx / A, acy / A, acz / A];
  const other = (): Feature => ({ kind: 'other', centre, triangles: sorted });

  // Normals: area-weighted mean and covariance.
  const N = adj.normal;
  let sx = 0;
  let sy = 0;
  let sz = 0;
  const C = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (const t of tris) {
    const w = adj.area[t];
    const nx = N[3 * t];
    const ny = N[3 * t + 1];
    const nz = N[3 * t + 2];
    sx += w * nx;
    sy += w * ny;
    sz += w * nz;
    C[0][0] += w * nx * nx;
    C[0][1] += w * nx * ny;
    C[0][2] += w * nx * nz;
    C[1][1] += w * ny * ny;
    C[1][2] += w * ny * nz;
    C[2][2] += w * nz * nz;
  }
  C[1][0] = C[0][1];
  C[2][0] = C[0][2];
  C[2][1] = C[1][2];
  for (const row of C) for (let k = 0; k < 3; k++) row[k] /= A;

  // Plane
  const sl = Math.hypot(sx, sy, sz);
  if (sl > 0.5 * A) {
    const nb: Vec3 = [sx / sl, sy / sl, sz / sl];
    let minDot = 1;
    for (const t of tris) {
      if (adj.area[t] === 0) continue;
      minDot = Math.min(minDot, nb[0] * N[3 * t] + nb[1] * N[3 * t + 1] + nb[2] * N[3 * t + 2]);
    }
    if (minDot >= Math.cos(PLANE_ANGLE)) {
      let maxDist = 0;
      for (let i = 0; i < nv; i++) {
        const d = (X[3 * i] + mx - centre[0]) * nb[0] + (X[3 * i + 1] + my - centre[1]) * nb[1] + (X[3 * i + 2] + mz - centre[2]) * nb[2];
        maxDist = Math.max(maxDist, Math.abs(d));
      }
      if (maxDist <= PLANE_FLAT * size) return { kind: 'plane', centre, axis: nb, triangles: sorted };
    }
  }

  // Cylinder
  const eig = eigenSym3(C);
  if (Math.sqrt(Math.max(0, eig.values[0])) <= CYL_PERP && eig.values[1] >= CYL_SPREAD) {
    let axis = normalise(eig.vectors[0]);
    // Deterministic sign: the largest component is positive.
    const big = Math.abs(axis[0]) >= Math.abs(axis[1]) && Math.abs(axis[0]) >= Math.abs(axis[2]) ? 0 : Math.abs(axis[1]) >= Math.abs(axis[2]) ? 1 : 2;
    if (axis[big] < 0) axis = [-axis[0], -axis[1], -axis[2]];
    const helper: Vec3 = Math.abs(axis[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const u = normalise([axis[1] * helper[2] - axis[2] * helper[1], axis[2] * helper[0] - axis[0] * helper[2], axis[0] * helper[1] - axis[1] * helper[0]]);
    const w: Vec3 = [axis[1] * u[2] - axis[2] * u[1], axis[2] * u[0] - axis[0] * u[2], axis[0] * u[1] - axis[1] * u[0]];
    const xs = new Float64Array(nv);
    const ys = new Float64Array(nv);
    let xm = 0;
    let ym = 0;
    let smin = Infinity;
    let smax = -Infinity;
    for (let i = 0; i < nv; i++) {
      const x = X[3 * i];
      const y = X[3 * i + 1];
      const z = X[3 * i + 2];
      xs[i] = x * u[0] + y * u[1] + z * u[2];
      ys[i] = x * w[0] + y * w[1] + z * w[2];
      xm += xs[i];
      ym += ys[i];
      const s = x * axis[0] + y * axis[1] + z * axis[2];
      smin = Math.min(smin, s);
      smax = Math.max(smax, s);
    }
    xm /= nv;
    ym /= nv;
    // Algebraic circle fit: x² + y² = 2 a x + 2 b y + c
    const M = [
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0],
    ];
    const rhs = [0, 0, 0];
    for (let i = 0; i < nv; i++) {
      const x = xs[i] - xm;
      const y = ys[i] - ym;
      const row = [2 * x, 2 * y, 1];
      const q = x * x + y * y;
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) M[r][c] += row[r] * row[c];
        rhs[r] += row[r] * q;
      }
    }
    const sol = solveLinear(M, rhs);
    if (sol) {
      const r2 = sol[2] + sol[0] * sol[0] + sol[1] * sol[1];
      if (r2 > 0) {
        const r = Math.sqrt(r2);
        let dev = 0;
        for (let i = 0; i < nv; i++) {
          dev = Math.max(dev, Math.abs(Math.hypot(xs[i] - xm - sol[0], ys[i] - ym - sol[1]) - r));
        }
        if (dev <= ROUND_DEV * r && (!strict || roundStrips(mesh, adj, tris, axis, u, w))) {
          const ca = sol[0] + xm;
          const cb = sol[1] + ym;
          const sm = (smin + smax) / 2;
          return {
            kind: 'cylinder',
            centre: [mx + ca * u[0] + cb * w[0] + sm * axis[0], my + ca * u[1] + cb * w[1] + sm * axis[1], mz + ca * u[2] + cb * w[2] + sm * axis[2]],
            axis,
            radius: r,
            length: smax - smin,
            triangles: sorted,
          };
        }
      }
    }
  }

  // Sphere: |p|² = 2 c . p + k. Normals that all lie square to one direction are no ball: the corners of
  // two flat faces that share an edge lie on a sphere as well.
  if (Math.sqrt(Math.max(0, eig.values[0])) > SPHERE_SPREAD && (!strict || tris.length >= 8)) {
    const M = [
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 0, 0],
    ];
    const rhs = [0, 0, 0, 0];
    for (let i = 0; i < nv; i++) {
      const x = X[3 * i];
      const y = X[3 * i + 1];
      const z = X[3 * i + 2];
      const row = [2 * x, 2 * y, 2 * z, 1];
      const q = x * x + y * y + z * z;
      for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) M[r][c] += row[r] * row[c];
        rhs[r] += row[r] * q;
      }
    }
    const sol = solveLinear(M, rhs);
    if (sol) {
      const r2 = sol[3] + sol[0] * sol[0] + sol[1] * sol[1] + sol[2] * sol[2];
      if (r2 > 0) {
        const r = Math.sqrt(r2);
        let dev = 0;
        for (let i = 0; i < nv; i++) {
          dev = Math.max(dev, Math.abs(Math.hypot(X[3 * i] - sol[0], X[3 * i + 1] - sol[1], X[3 * i + 2] - sol[2]) - r));
        }
        // Vertices on a sphere is not enough (a cone's base circle and apex lie on one): every triangle
        // normal must also point along the radius through the triangle, within 25 degrees.
        let radial = dev <= ROUND_DEV * r;
        for (let k = 0; radial && k < tris.length; k++) {
          const t = tris[k];
          if (adj.area[t] === 0) continue;
          let gx = -sol[0];
          let gy = -sol[1];
          let gz = -sol[2];
          for (let c = 0; c < 3; c++) {
            const v = I[3 * t + c];
            gx += (P[3 * v] - mx) / 3;
            gy += (P[3 * v + 1] - my) / 3;
            gz += (P[3 * v + 2] - mz) / 3;
          }
          const gl = Math.hypot(gx, gy, gz);
          const cosine = Math.abs(gx * N[3 * t] + gy * N[3 * t + 1] + gz * N[3 * t + 2]) / gl;
          if (!(cosine >= SPHERE_NORMAL)) radial = false;
        }
        if (radial) {
          return { kind: 'sphere', centre: [mx + sol[0], my + sol[1], mz + sol[2]], radius: r, triangles: sorted };
        }
      }
    }
  }
  return other();
}

/**
 * Whether the triangles look like a round face cut into flat strips: at least three directions of normal
 * around the axis, and for three or four none of the strips more than 1.6 times as wide as the middle one.
 */
function roundStrips(mesh: Mesh, adj: Adjacency, tris: number[], axis: Vec3, u: Vec3, w: Vec3): boolean {
  const P = mesh.positions;
  const I = mesh.indices;
  const N = adj.normal;
  const list: { angle: number; t: number }[] = [];
  for (const t of tris) {
    if (adj.area[t] === 0) continue;
    const a = N[3 * t] * u[0] + N[3 * t + 1] * u[1] + N[3 * t + 2] * u[2];
    const b = N[3 * t] * w[0] + N[3 * t + 1] * w[1] + N[3 * t + 2] * w[2];
    list.push({ angle: Math.atan2(b, a), t });
  }
  if (list.length < 3) return false;
  list.sort((p, q) => p.angle - q.angle);
  const step = Math.PI / 180;
  // strips: runs of triangles whose normals are within a degree of the one before
  const strips: number[][] = [[list[0].t]];
  for (let i = 1; i < list.length; i++) {
    if (list[i].angle - list[i - 1].angle > step) strips.push([]);
    strips[strips.length - 1].push(list[i].t);
  }
  // the run that ends at +180 degrees and the one that starts at -180 are one strip
  if (strips.length > 1 && list[0].angle + 2 * Math.PI - list[list.length - 1].angle <= step) {
    const last = strips.pop()!;
    strips[0].push(...last);
  }
  if (strips.length < 3) return false;
  if (strips.length > 4) return true;
  const widths = strips.map((strip) => {
    // across the strip: along (axis x normal)
    const t0 = strip[0];
    const n: Vec3 = [N[3 * t0], N[3 * t0 + 1], N[3 * t0 + 2]];
    const d: Vec3 = [axis[1] * n[2] - axis[2] * n[1], axis[2] * n[0] - axis[0] * n[2], axis[0] * n[1] - axis[1] * n[0]];
    let lo = Infinity;
    let hi = -Infinity;
    for (const t of strip) {
      for (let c = 0; c < 3; c++) {
        const v = 3 * I[3 * t + c];
        const q = P[v] * d[0] + P[v + 1] * d[1] + P[v + 2] * d[2];
        lo = Math.min(lo, q);
        hi = Math.max(hi, q);
      }
    }
    return hi - lo;
  });
  widths.sort((p, q) => p - q);
  return widths[widths.length - 1] <= STRIP_RATIO * widths[Math.floor((widths.length - 1) / 2)];
}

const STRIP_RATIO = 1.6; // a strip of a round face is at most this much wider than its neighbour
const FLAT_STEP = Math.cos((1 * Math.PI) / 180); // neighbouring triangles of one flat patch
const FLAT_ALL = Math.cos((2 * Math.PI) / 180); // every triangle of a flat patch against the first

/**
 * The flat patch around `seed`: triangles reached across shared edges whose normals stay within a degree of
 * their neighbour's and within two degrees of the seed's. Marks them in `owner` with `id`.
 */
function flatPatch(adj: Adjacency, seed: number, owner: Int32Array, id: number): number[] {
  const n = adj.normal;
  const out = [seed];
  owner[seed] = id;
  for (let head = 0; head < out.length; head++) {
    const t = out[head];
    for (let e = 0; e < 3; e++) {
      const v = adj.nbr[3 * t + e];
      if (v < 0 || owner[v] !== -1) continue;
      const step = n[3 * t] * n[3 * v] + n[3 * t + 1] * n[3 * v + 1] + n[3 * t + 2] * n[3 * v + 2];
      const all = n[3 * seed] * n[3 * v] + n[3 * seed + 1] * n[3 * v + 1] + n[3 * seed + 2] * n[3 * v + 2];
      if (adj.area[v] === 0 || (step > FLAT_STEP && all > FLAT_ALL)) {
        owner[v] = id;
        out.push(v);
      }
    }
  }
  return out;
}

/**
 * The flat patch around `seed` together with the flat patches beside it that look like strips of the same
 * round face: they meet at less than `maxAngle` degrees and are about as wide, measured square to the edge
 * they share, as the patch they are reached from. A wide flat face next to a fillet is not taken along, and
 * neither is the fillet when the start is on the flat face.
 */
function stripChain(mesh: Mesh, adj: Adjacency, seed: number, maxAngle: number): { first: number[]; all: number[]; patches: number } {
  const P = mesh.positions;
  const I = mesh.indices;
  const n = adj.normal;
  const cosLimit = Math.cos((maxAngle * Math.PI) / 180);
  const owner = new Int32Array(adj.triangles).fill(-1);
  const patches: number[][] = [flatPatch(adj, seed, owner, 0)];
  const REFUSED = -2;
  // greatest distance of a patch's corners from the line through a and b
  const width = (patch: number[], a: number, b: number): number => {
    const ax = P[3 * a];
    const ay = P[3 * a + 1];
    const az = P[3 * a + 2];
    let dx = P[3 * b] - ax;
    let dy = P[3 * b + 1] - ay;
    let dz = P[3 * b + 2] - az;
    const dl = Math.hypot(dx, dy, dz);
    if (!(dl > 0)) return 0;
    dx /= dl;
    dy /= dl;
    dz /= dl;
    let far = 0;
    for (const t of patch) {
      for (let c = 0; c < 3; c++) {
        const v = 3 * I[3 * t + c];
        const px = P[v] - ax;
        const py = P[v + 1] - ay;
        const pz = P[v + 2] - az;
        const along = px * dx + py * dy + pz * dz;
        far = Math.max(far, Math.hypot(px - along * dx, py - along * dy, pz - along * dz));
      }
    }
    return far;
  };
  for (let k = 0; k < patches.length; k++) {
    const patch = patches[k];
    for (const t of patch) {
      for (let e = 0; e < 3; e++) {
        const v = adj.nbr[3 * t + e];
        if (v < 0 || owner[v] !== -1) continue;
        const dot = n[3 * t] * n[3 * v] + n[3 * t + 1] * n[3 * v + 1] + n[3 * t + 2] * n[3 * v + 2];
        if (!(dot > cosLimit)) continue;
        const id = patches.length;
        const next = flatPatch(adj, v, owner, id);
        const a = I[3 * t + e];
        const b = I[3 * t + (e + 1) % 3];
        const w0 = width(patch, a, b);
        const w1 = width(next, a, b);
        if (w0 > 0 && w1 > 0 && Math.max(w0, w1) <= STRIP_RATIO * Math.min(w0, w1)) patches.push(next);
        else for (const x of next) owner[x] = REFUSED;
      }
    }
  }
  return { first: patches[0], all: patches.flat(), patches: patches.length };
}

const COARSE_ANGLE = 50; // strips of a round face cut into as few as eight flats meet at 45 degrees

/**
 * The surface feature that contains triangle `triangle`.
 * The region is the CAD face that holds the triangle when `mesh.faces` is given (a triangle that no range
 * holds falls back to region growing) and is classified by fitting, see `classify`.
 *
 * Without `faces` the region is first grown from the triangle across shared edges while the angle between
 * neighbouring triangle normals stays below `maxAngle` degrees (default 32, so a hole made of 12 or more flat
 * strips is one region). If that is no round face, the flat strips of about one width around the picked one
 * are tried (a hole cut into 8 to 11 flats, a fillet between flat faces, the round end of a slot). Failing
 * that, the flat patch under the triangle is given when it is a face of its own, else the smooth region as
 * 'other'. Eight equal flats are always read as round: an octagonal bar and a coarse round one are the same
 * triangles.
 */
export function featureAt(mesh: Mesh, triangle: number, maxAngle = 32): Feature {
  const nT = mesh.indices.length / 3;
  if (!Number.isInteger(triangle) || triangle < 0 || triangle >= nT) throw new Error('There is no such triangle');
  const adj = adjacencyOf(mesh);
  let tris: number[] | null = null;
  if (mesh.faces) {
    for (const [f0, f1] of mesh.faces) {
      if (triangle >= f0 && triangle <= f1) {
        tris = [];
        for (let t = Math.max(0, f0); t <= Math.min(nT - 1, f1); t++) tris.push(t);
        break;
      }
    }
  }
  if (tris) return classify(mesh, adj, tris);
  // No CAD faces (an STL or OBJ file): the face has to be found from the triangles alone.
  const smooth = classify(mesh, adj, growRegion(adj, triangle, maxAngle), true);
  if (smooth.kind === 'cylinder' || smooth.kind === 'sphere') return smooth;
  // A round face cut into few flats, or one that runs smoothly into flat faces (a fillet, the end of a
  // slot): the strips of about one width around the picked one.
  const chain = stripChain(mesh, adj, triangle, Math.max(maxAngle, COARSE_ANGLE));
  if (chain.patches >= 4) {
    const round = classify(mesh, adj, chain.all, true);
    if (round.kind === 'cylinder') return round;
  }
  if (smooth.kind === 'plane') return smooth;
  // Neither: the flat patch that was picked, unless it is one of several strips of a curved face.
  if (chain.patches <= 2) {
    const flat = classify(mesh, adj, chain.first, true);
    if (flat.kind === 'plane') return flat;
  }
  return smooth;
}

/** Centre, unit normal and radius of the circle through three points (for placing a point at the centre of a hole from three picks on its edge). Null when the points are in line. */
export function circleThrough(a: Vec3, b: Vec3, c: Vec3): { centre: Vec3; axis: Vec3; radius: number } | null {
  const abx = b[0] - a[0];
  const aby = b[1] - a[1];
  const abz = b[2] - a[2];
  const acx = c[0] - a[0];
  const acy = c[1] - a[1];
  const acz = c[2] - a[2];
  const nx = aby * acz - abz * acy;
  const ny = abz * acx - abx * acz;
  const nz = abx * acy - aby * acx;
  const n2 = nx * nx + ny * ny + nz * nz;
  const ab2 = abx * abx + aby * aby + abz * abz;
  const ac2 = acx * acx + acy * acy + acz * acz;
  if (!(n2 > 1e-12 * ab2 * ac2) || !(n2 > 0)) return null;
  // centre = a + (|ac|² (n x ab) + |ab|² (ac x n)) / (2 |n|²)
  const t1x = ny * abz - nz * aby;
  const t1y = nz * abx - nx * abz;
  const t1z = nx * aby - ny * abx;
  const t2x = acy * nz - acz * ny;
  const t2y = acz * nx - acx * nz;
  const t2z = acx * ny - acy * nx;
  const f = 1 / (2 * n2);
  const px = (ac2 * t1x + ab2 * t2x) * f;
  const py = (ac2 * t1y + ab2 * t2y) * f;
  const pz = (ac2 * t1z + ab2 * t2z) * f;
  const nl = Math.sqrt(n2);
  return {
    centre: [a[0] + px, a[1] + py, a[2] + pz],
    axis: [nx / nl, ny / nl, nz / nl],
    radius: Math.hypot(px, py, pz),
  };
}

/** Nearest mesh vertex to a point, with its distance. */
export function nearestVertex(mesh: Mesh, p: Vec3): { index: number; pos: Vec3; distance: number } {
  const P = mesh.positions;
  const n = P.length / 3;
  if (n === 0) throw new Error('The mesh has no vertices');
  let best = 0;
  let bestD2 = Infinity;
  for (let i = 0; i < n; i++) {
    const dx = P[3 * i] - p[0];
    const dy = P[3 * i + 1] - p[1];
    const dz = P[3 * i + 2] - p[2];
    const d2 = dx * dx + dy * dy + dz * dz;
    if (d2 < bestD2) {
      bestD2 = d2;
      best = i;
    }
  }
  return { index: best, pos: [P[3 * best], P[3 * best + 1], P[3 * best + 2]], distance: Math.sqrt(bestD2) };
}

// ---------------------------------------------------------------------------
// Several shapes on one part
// ---------------------------------------------------------------------------

/**
 * Mass, centre of mass and inertia of several solids taken together (each as `massFromMesh` gives it:
 * kg, mm, kg·m² about its own centre of mass along the world axes). Each inertia is moved to the common
 * centre of mass by the parallel-axis rule. Null when the total mass is not above zero.
 */
export function combineMass(parts: { mass: number; com: Vec3; inertia: number[] }[]): { mass: number; com: Vec3; inertia: number[] } | null {
  const mass = parts.reduce((sum, p) => sum + p.mass, 0);
  if (!(mass > 0) || !Number.isFinite(mass)) return null;
  const com: Vec3 = [0, 0, 0];
  for (const p of parts) for (let a = 0; a < 3; a++) com[a] += (p.mass * p.com[a]) / mass;
  const inertia = [0, 0, 0, 0, 0, 0];
  for (const p of parts) {
    // offset in m, so that mass x offset² is in kg·m²
    const d: Vec3 = [(p.com[0] - com[0]) / 1000, (p.com[1] - com[1]) / 1000, (p.com[2] - com[2]) / 1000];
    const d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    const [xx, yy, zz, xy = 0, xz = 0, yz = 0] = p.inertia;
    inertia[0] += xx + p.mass * (d2 - d[0] * d[0]);
    inertia[1] += yy + p.mass * (d2 - d[1] * d[1]);
    inertia[2] += zz + p.mass * (d2 - d[2] * d[2]);
    inertia[3] += xy - p.mass * d[0] * d[1];
    inertia[4] += xz - p.mass * d[0] * d[2];
    inertia[5] += yz - p.mass * d[1] * d[2];
  }
  return { mass, com, inertia };
}
