// The simple shape of a part: bars through its points. The 3D view draws
// these bars and the clearance check measures between them, so what is drawn
// is what is checked.
import type { Model, Vec3 } from './types';

export const finite3 = (p: readonly number[] | undefined): p is Vec3 =>
  !!p && p.length >= 3 && Number.isFinite(p[0]) && Number.isFinite(p[1]) && Number.isFinite(p[2]);

const dist = (a: Vec3, b: Vec3) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

/** Eigen-decomposition of a symmetric 3x3 matrix (Jacobi). Sorted by value, largest first. */
export function symEig3(m: number[][]): { values: number[]; vectors: Vec3[] } {
  const a = m.map((r) => r.slice());
  const v = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
  for (let sweep = 0; sweep < 50; sweep++) {
    const off = Math.abs(a[0][1]) + Math.abs(a[0][2]) + Math.abs(a[1][2]);
    if (off < 1e-14 * (Math.abs(a[0][0]) + Math.abs(a[1][1]) + Math.abs(a[2][2]) + 1e-300)) break;
    for (const [p, q] of [
      [0, 1],
      [0, 2],
      [1, 2],
    ]) {
      if (Math.abs(a[p][q]) < 1e-300) continue;
      const theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = (theta >= 0 ? 1 : -1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1);
      const s = t * c;
      // A <- J^T A J, V <- V J with J_pp = J_qq = c, J_pq = s, J_qp = -s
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
  const order = [0, 1, 2].sort((i, j) => a[j][j] - a[i][i]);
  return {
    values: order.map((i) => a[i][i]),
    vectors: order.map((i) => [v[0][i], v[1][i], v[2][i]] as Vec3),
  };
}

/** Convex hull (monotone chain) of 2D points; returns indices in counter-clockwise order. */
export function hull2(pts: [number, number][]): number[] {
  const idx = pts.map((_, i) => i).sort((i, j) => pts[i][0] - pts[j][0] || pts[i][1] - pts[j][1]);
  if (idx.length < 3) return idx;
  const cross = (o: number, a: number, b: number) =>
    (pts[a][0] - pts[o][0]) * (pts[b][1] - pts[o][1]) - (pts[a][1] - pts[o][1]) * (pts[b][0] - pts[o][0]);
  const lower: number[] = [];
  for (const i of idx) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], i) <= 0) lower.pop();
    lower.push(i);
  }
  const upper: number[] = [];
  for (let k = idx.length - 1; k >= 0; k--) {
    const i = idx[k];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], i) <= 0) upper.pop();
    upper.push(i);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

/** Minimum spanning tree (Prim) over points; returns edges as index pairs. */
export function mst(pts: Vec3[]): [number, number][] {
  const n = pts.length;
  if (n < 2) return [];
  const inTree = new Array<boolean>(n).fill(false);
  const best = new Array<number>(n).fill(Infinity);
  const from = new Array<number>(n).fill(-1);
  best[0] = 0;
  const edges: [number, number][] = [];
  for (let it = 0; it < n; it++) {
    let u = -1;
    for (let i = 0; i < n; i++) if (!inTree[i] && (u < 0 || best[i] < best[u])) u = i;
    inTree[u] = true;
    if (from[u] >= 0) edges.push([from[u], u]);
    for (let i = 0; i < n; i++) {
      if (inTree[i]) continue;
      const d = dist(pts[u], pts[i]);
      if (d < best[i]) {
        best[i] = d;
        from[i] = u;
      }
    }
  }
  return edges;
}

export interface Skeleton {
  /** Unique positions (indices refer to these). */
  pts: Vec3[];
  edges: [number, number][];
  /** Hull polygon for a translucent face, when the body is planar-ish and broad. */
  face: number[] | null;
}

/** A rigid-body skeleton through the given points: a chain for slender bodies, outline + spanning tree otherwise. */
export function skeleton(input: Vec3[], tol: number): Skeleton {
  const pts: Vec3[] = [];
  for (const p of input) if (finite3(p) && !pts.some((q) => dist(p, q) <= tol)) pts.push(p);
  const n = pts.length;
  if (n < 2) return { pts, edges: [], face: null };
  if (n === 2) return { pts, edges: [[0, 1]], face: null };
  const c = [0, 0, 0];
  for (const p of pts) for (let k = 0; k < 3; k++) c[k] += p[k] / n;
  const cov = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (const p of pts)
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) cov[i][j] += ((p[i] - c[i]) * (p[j] - c[j])) / n;
  const { values, vectors } = symEig3(cov);
  const s = values.map((x) => Math.sqrt(Math.max(0, x)));
  const tree = mst(pts);
  if (s[0] <= 0 || s[1] < 0.12 * s[0]) return { pts, edges: tree, face: null };
  const [e1, e2] = vectors;
  const proj = pts.map((p): [number, number] => {
    const d = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
    return [d[0] * e1[0] + d[1] * e1[1] + d[2] * e1[2], d[0] * e2[0] + d[1] * e2[1] + d[2] * e2[2]];
  });
  const h = hull2(proj);
  const key = (a: number, b: number) => (a < b ? `${a},${b}` : `${b},${a}`);
  const seen = new Set<string>();
  const edges: [number, number][] = [];
  const add = (a: number, b: number) => {
    const k = key(a, b);
    if (a === b || seen.has(k)) return;
    seen.add(k);
    edges.push([a, b]);
  };
  for (let i = 0; i < h.length; i++) add(h[i], h[(i + 1) % h.length]);
  for (const [a, b] of tree) add(a, b);
  const face = h.length >= 3 && s[2] < 0.25 * s[1] ? h : null;
  return { pts, edges, face };
}

/**
 * Ids of the points a part's bars run through, in a fixed order: its joints,
 * the mounts of rods and actuators, its load points, any extra outline
 * points and the ends of its own bars. The centre of mass is not one of them unless it is also a mount.
 * The 3D view and the clearance check both use this list.
 */
export function outlinePoints(model: Model, bodyId: string): string[] {
  const used = new Set<string>();
  for (const j of model.joints) if (j.bodyA === bodyId || j.bodyB === bodyId) used.add(j.point);
  for (const l of model.links) {
    if (l.bodyA === bodyId) used.add(l.pointA);
    if (l.bodyB === bodyId) used.add(l.pointB);
  }
  for (const l of model.loads) if (l.body === bodyId) used.add(l.point);
  const body = model.bodies.find((b) => b.id === bodyId);
  for (const id of body?.shape ?? []) used.add(id);
  for (const [a, b] of body?.bars ?? []) {
    used.add(a);
    used.add(b);
  }
  return [...used];
}
