import type { Vec3 } from './types';

export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: Vec3, k: number): Vec3 => [a[0] * k, a[1] * k, a[2] * k];
export const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
export const normalize = (a: Vec3): Vec3 => {
  const n = norm(a);
  return n > 0 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 0];
};

/** Two unit vectors that, with the unit vector a, form a right-handed frame (b x c = a). */
export function perpBasis(a: Vec3): [Vec3, Vec3] {
  const ax = Math.abs(a[0]);
  const ay = Math.abs(a[1]);
  const az = Math.abs(a[2]);
  const seed: Vec3 = ax <= ay && ax <= az ? [1, 0, 0] : ay <= az ? [0, 1, 0] : [0, 0, 1];
  const b = normalize(cross(a, seed));
  const c = cross(a, b);
  return [b, c];
}

export const IDENTITY3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];

/** y = R x for a row-major 3x3 stored at offset o of R. */
export function rotate(R: ArrayLike<number>, o: number, x: Vec3): Vec3 {
  return [
    R[o] * x[0] + R[o + 1] * x[1] + R[o + 2] * x[2],
    R[o + 3] * x[0] + R[o + 4] * x[1] + R[o + 5] * x[2],
    R[o + 6] * x[0] + R[o + 7] * x[1] + R[o + 8] * x[2],
  ];
}

/** Rotation matrix of a rotation vector (axis * angle), row-major. */
export function expMap(w: Vec3): number[] {
  const th = norm(w);
  if (th < 1e-14) {
    return [1, -w[2], w[1], w[2], 1, -w[0], -w[1], w[0], 1];
  }
  const [x, y, z] = [w[0] / th, w[1] / th, w[2] / th];
  const c = Math.cos(th);
  const s = Math.sin(th);
  const t = 1 - c;
  return [
    c + x * x * t, x * y * t - z * s, x * z * t + y * s,
    y * x * t + z * s, c + y * y * t, y * z * t - x * s,
    z * x * t - y * s, z * y * t + x * s, c + z * z * t,
  ];
}

/** R[o..o+9) <- E * R[o..o+9), then re-orthonormalised so errors do not build up. */
export function applyRotation(R: Float64Array, o: number, E: number[]): void {
  const m = new Array<number>(9);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      m[3 * i + j] = E[3 * i] * R[o + j] + E[3 * i + 1] * R[o + 3 + j] + E[3 * i + 2] * R[o + 6 + j];
    }
  }
  // Gram-Schmidt on the columns.
  let c0: Vec3 = [m[0], m[3], m[6]];
  let c1: Vec3 = [m[1], m[4], m[7]];
  c0 = normalize(c0);
  c1 = normalize(sub(c1, scale(c0, dot(c0, c1))));
  const c2 = cross(c0, c1);
  R[o] = c0[0]; R[o + 3] = c0[1]; R[o + 6] = c0[2];
  R[o + 1] = c1[0]; R[o + 4] = c1[1]; R[o + 7] = c1[2];
  R[o + 2] = c2[0]; R[o + 5] = c2[1]; R[o + 8] = c2[2];
}

/**
 * Cholesky factorisation in place of a symmetric positive definite n x n
 * row-major matrix (lower triangle). Returns false if A is not positive definite.
 */
export function choleskyFactor(A: Float64Array, n: number): boolean {
  for (let j = 0; j < n; j++) {
    let d = A[j * n + j];
    for (let k = 0; k < j; k++) d -= A[j * n + k] * A[j * n + k];
    if (!(d > 0)) return false;
    d = Math.sqrt(d);
    A[j * n + j] = d;
    for (let i = j + 1; i < n; i++) {
      let v = A[i * n + j];
      for (let k = 0; k < j; k++) v -= A[i * n + k] * A[j * n + k];
      A[i * n + j] = v / d;
    }
  }
  return true;
}

/** Solves L L^T x = b in place, with L from choleskyFactor. */
export function choleskySubst(L: Float64Array, b: Float64Array, n: number): void {
  for (let i = 0; i < n; i++) {
    let v = b[i];
    for (let k = 0; k < i; k++) v -= L[i * n + k] * b[k];
    b[i] = v / L[i * n + i];
  }
  for (let i = n - 1; i >= 0; i--) {
    let v = b[i];
    for (let k = i + 1; k < n; k++) v -= L[k * n + i] * b[k];
    b[i] = v / L[i * n + i];
  }
}

/** Singular values of an m x n row-major matrix (one-sided Jacobi), largest first. */
export function singularValues(M: ArrayLike<number>, m: number, n: number): number[] {
  if (m === 0 || n === 0) return [];
  // Work on the transpose when that gives fewer columns to orthogonalise.
  let rows = m;
  let cols = n;
  const U = new Float64Array(m * n);
  if (n <= m) {
    for (let i = 0; i < m * n; i++) U[i] = M[i];
  } else {
    rows = n;
    cols = m;
    for (let i = 0; i < m; i++) for (let j = 0; j < n; j++) U[j * m + i] = M[i * n + j];
  }
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let p = 0; p < cols - 1; p++) {
      for (let q = p + 1; q < cols; q++) {
        let alpha = 0;
        let beta = 0;
        let gamma = 0;
        for (let i = 0; i < rows; i++) {
          const up = U[i * cols + p];
          const uq = U[i * cols + q];
          alpha += up * up;
          beta += uq * uq;
          gamma += up * uq;
        }
        if (gamma === 0) continue;
        off = Math.max(off, Math.abs(gamma) / Math.sqrt(alpha * beta + 1e-300));
        const zeta = (beta - alpha) / (2 * gamma);
        const t = Math.sign(zeta || 1) / (Math.abs(zeta) + Math.sqrt(1 + zeta * zeta));
        const c = 1 / Math.sqrt(1 + t * t);
        const s = c * t;
        for (let i = 0; i < rows; i++) {
          const up = U[i * cols + p];
          const uq = U[i * cols + q];
          U[i * cols + p] = c * up - s * uq;
          U[i * cols + q] = s * up + c * uq;
        }
      }
    }
    if (off < 1e-14) break;
  }
  const sv: number[] = [];
  for (let j = 0; j < cols; j++) {
    let s = 0;
    for (let i = 0; i < rows; i++) s += U[i * cols + j] * U[i * cols + j];
    sv.push(Math.sqrt(s));
  }
  return sv.sort((a, b) => b - a);
}

/** Numerical rank of an m x n row-major matrix. */
export function matrixRank(M: ArrayLike<number>, m: number, n: number, tol = 1e-7): number {
  const sv = singularValues(M, m, n);
  if (sv.length === 0 || sv[0] === 0) return 0;
  return sv.filter((s) => s > tol * sv[0]).length;
}

/**
 * Numerical rank of an m x n row-major matrix by Gaussian elimination with
 * complete pivoting. Far cheaper than singular values; used where the rank of
 * a large constraint matrix is needed many times.
 */
export function rankByElimination(M: ArrayLike<number>, m: number, n: number, tol = 1e-9): number {
  if (m === 0 || n === 0) return 0;
  const A = new Float64Array(m * n);
  for (let i = 0; i < m * n; i++) A[i] = M[i];
  let rank = 0;
  let first = 0;
  const lim = Math.min(m, n);
  for (let k = 0; k < lim; k++) {
    let big = 0;
    let pr = k;
    let pc = k;
    for (let i = k; i < m; i++) {
      for (let j = k; j < n; j++) {
        const v = Math.abs(A[i * n + j]);
        if (v > big) {
          big = v;
          pr = i;
          pc = j;
        }
      }
    }
    if (k === 0) first = big;
    if (big === 0 || big <= tol * first) break;
    if (pr !== k) {
      for (let j = 0; j < n; j++) {
        const t = A[k * n + j];
        A[k * n + j] = A[pr * n + j];
        A[pr * n + j] = t;
      }
    }
    if (pc !== k) {
      for (let i = 0; i < m; i++) {
        const t = A[i * n + k];
        A[i * n + k] = A[i * n + pc];
        A[i * n + pc] = t;
      }
    }
    const piv = A[k * n + k];
    for (let i = k + 1; i < m; i++) {
      const f = A[i * n + k] / piv;
      if (f === 0) continue;
      for (let j = k; j < n; j++) A[i * n + j] -= f * A[k * n + j];
    }
    rank++;
  }
  return rank;
}

/** Wraps an angle to (-pi, pi]. */
/**
 * Marks the rows of an m x n matrix that take part in a linear dependency
 * between rows, that is, rows that can be written as a combination of others.
 * For a constraint Jacobian these are the constraints whose forces are not
 * unique. Gaussian elimination with complete pivoting, carrying the row
 * combinations along.
 */
export function dependentRows(M: ArrayLike<number>, m: number, n: number, tol = 1e-9): boolean[] {
  const out = new Array<boolean>(m).fill(false);
  if (m === 0) return out;
  const A = new Float64Array(m * n);
  for (let i = 0; i < m * n; i++) A[i] = M[i];
  const T = new Float64Array(m * m); // T * M = A, up to the column swaps
  for (let i = 0; i < m; i++) T[i * m + i] = 1;
  let rank = 0;
  let first = 0;
  const lim = Math.min(m, n);
  for (let k = 0; k < lim; k++) {
    let big = 0;
    let pr = k;
    let pc = k;
    for (let i = k; i < m; i++) {
      for (let j = k; j < n; j++) {
        const v = Math.abs(A[i * n + j]);
        if (v > big) {
          big = v;
          pr = i;
          pc = j;
        }
      }
    }
    if (k === 0) first = big;
    if (big === 0 || big <= tol * first) break;
    if (pr !== k) {
      for (let j = 0; j < n; j++) {
        const t = A[k * n + j];
        A[k * n + j] = A[pr * n + j];
        A[pr * n + j] = t;
      }
      for (let j = 0; j < m; j++) {
        const t = T[k * m + j];
        T[k * m + j] = T[pr * m + j];
        T[pr * m + j] = t;
      }
    }
    if (pc !== k) {
      for (let i = 0; i < m; i++) {
        const t = A[i * n + k];
        A[i * n + k] = A[i * n + pc];
        A[i * n + pc] = t;
      }
    }
    const piv = A[k * n + k];
    for (let i = k + 1; i < m; i++) {
      const f = A[i * n + k] / piv;
      if (f === 0) continue;
      for (let j = k; j < n; j++) A[i * n + j] -= f * A[k * n + j];
      for (let j = 0; j < m; j++) T[i * m + j] -= f * T[k * m + j];
    }
    rank++;
  }
  // Rows rank..m-1 of A are zero: the matching rows of T are combinations of the original rows that vanish.
  for (let i = rank; i < m; i++) {
    let top = 0;
    for (let j = 0; j < m; j++) top = Math.max(top, Math.abs(T[i * m + j]));
    for (let j = 0; j < m; j++) if (Math.abs(T[i * m + j]) > 1e-7 * top) out[j] = true;
  }
  return out;
}

export function wrapAngle(a: number): number {
  let x = a % (2 * Math.PI);
  if (x > Math.PI) x -= 2 * Math.PI;
  if (x <= -Math.PI) x += 2 * Math.PI;
  return x;
}

/** Small deterministic random generator, so optimisation runs repeat exactly. */
export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
