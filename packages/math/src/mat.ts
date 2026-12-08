/** Matrices are arrays of rows. Small sizes only (≤ 8), so clarity beats speed. */
import { dot, type Vec } from './vec.ts';

export type Mat = readonly (readonly number[])[];
export type M = number[][];

export const identity = (n: number): M => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));
export const zerosM = (r: number, c = r): M => Array.from({ length: r }, () => new Array(c).fill(0));
export const clone = (A: Mat): M => A.map((r) => [...r]);
export const transpose = (A: Mat): M => A[0]!.map((_, j) => A.map((r) => r[j]!));
export const mulV = (A: Mat, v: Vec): number[] => A.map((r) => dot(r, v));
export const addM = (A: Mat, B: Mat): M => A.map((r, i) => r.map((x, j) => x + B[i]![j]!));
export const subM = (A: Mat, B: Mat): M => A.map((r, i) => r.map((x, j) => x - B[i]![j]!));
export const scaleM = (A: Mat, s: number): M => A.map((r) => r.map((x) => x * s));
export const trace = (A: Mat): number => A.reduce((s, r, i) => s + r[i]!, 0);
export const col = (A: Mat, j: number): number[] => A.map((r) => r[j]!);
export const fromCols = (...cols: Vec[]): M => cols[0]!.map((_, i) => cols.map((c) => c[i]!));
export const diag = (d: Vec): M => d.map((x, i) => d.map((_, j) => (i === j ? x : 0)));
export const frob = (A: Mat): number => Math.sqrt(A.reduce((s, r) => s + r.reduce((t, x) => t + x * x, 0), 0));
export const maxAbsDiff = (A: Mat, B: Mat): number => Math.max(...A.flatMap((r, i) => r.map((x, j) => Math.abs(x - B[i]![j]!))));

export function mul(A: Mat, B: Mat): M {
  const n = A.length, m = B[0]!.length, k = B.length;
  const C = zerosM(n, m);
  for (let i = 0; i < n; i++) for (let p = 0; p < k; p++) {
    const a = A[i]![p]!;
    if (a !== 0) for (let j = 0; j < m; j++) C[i]![j]! += a * B[p]![j]!;
  }
  return C;
}
export const chain = (...Ms: Mat[]): M => Ms.slice(1).reduce<M>((acc, X) => mul(acc, X), clone(Ms[0]!));

/** Gauss–Jordan inverse with partial pivoting; null when singular. */
export function inv(A: Mat): M | null {
  const n = A.length, I = identity(n);
  const W = A.map((r, i) => [...r, ...I[i]!]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(W[r]![c]!) > Math.abs(W[p]![c]!)) p = r;
    if (Math.abs(W[p]![c]!) < 1e-12) return null;
    [W[c], W[p]] = [W[p]!, W[c]!];
    const d = W[c]![c]!;
    for (let j = 0; j < 2 * n; j++) W[c]![j]! /= d;
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = W[r]![c]!;
      if (f !== 0) for (let j = 0; j < 2 * n; j++) W[r]![j]! -= f * W[c]![j]!;
    }
  }
  return W.map((r) => r.slice(n));
}

export function det(A: Mat): number {
  const n = A.length;
  if (n === 1) return A[0]![0]!;
  if (n === 2) return A[0]![0]! * A[1]![1]! - A[0]![1]! * A[1]![0]!;
  const W = clone(A);
  let d = 1;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(W[r]![c]!) > Math.abs(W[p]![c]!)) p = r;
    if (Math.abs(W[p]![c]!) < 1e-14) return 0;
    if (p !== c) { [W[c], W[p]] = [W[p]!, W[c]!]; d = -d; }
    d *= W[c]![c]!;
    for (let r = c + 1; r < n; r++) {
      const f = W[r]![c]! / W[c]![c]!;
      for (let j = c; j < n; j++) W[r]![j]! -= f * W[c]![j]!;
    }
  }
  return d;
}

export const solve = (A: Mat, b: Vec): number[] | null => { const Ai = inv(A); return Ai ? mulV(Ai, b) : null; };

/** Symmetric eigen-decomposition (cyclic Jacobi). Values descending; vectors as columns. */
export function symEig(S: Mat): { values: number[]; vectors: M } {
  const n = S.length, A = clone(S), V = identity(n);
  for (let sweep = 0; sweep < 80; sweep++) {
    let off = 0;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) off += A[p]![q]! ** 2;
    if (off < 1e-24) break;
    for (let p = 0; p < n; p++) for (let q = p + 1; q < n; q++) {
      const apq = A[p]![q]!;
      if (Math.abs(apq) < 1e-300) continue;
      const th = (A[q]![q]! - A[p]![p]!) / (2 * apq);
      const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < n; k++) { const x = A[k]![p]!, y = A[k]![q]!; A[k]![p] = c * x - s * y; A[k]![q] = s * x + c * y; }
      for (let k = 0; k < n; k++) { const x = A[p]![k]!, y = A[q]![k]!; A[p]![k] = c * x - s * y; A[q]![k] = s * x + c * y; }
      for (let k = 0; k < n; k++) { const x = V[k]![p]!, y = V[k]![q]!; V[k]![p] = c * x - s * y; V[k]![q] = s * x + c * y; }
    }
  }
  const idx = [...Array(n).keys()].sort((i, j) => A[j]![j]! - A[i]![i]!);
  return { values: idx.map((i) => A[i]![i]!), vectors: V.map((r) => idx.map((i) => r[i]!)) };
}

/** Eigenvalues of a real 2×2 (possibly complex): [{re, im}, {re, im}]. */
export function eig2(A: Mat): { re: number; im: number }[] {
  const tr = A[0]![0]! + A[1]![1]!, d = det(A), disc = (tr * tr) / 4 - d;
  if (disc >= 0) { const s = Math.sqrt(disc); return [{ re: tr / 2 + s, im: 0 }, { re: tr / 2 - s, im: 0 }]; }
  const s = Math.sqrt(-disc);
  return [{ re: tr / 2, im: s }, { re: tr / 2, im: -s }];
}

/** Singular value decomposition A = U Σ Vᵀ via the eigen-decomposition of AᵀA (fine for small, well-scaled matrices). */
export function svd(A: Mat): { U: M; S: number[]; V: M } {
  const m = A.length, n = A[0]!.length;
  if (m < n) { const r = svd(transpose(A)); return { U: r.V, S: r.S, V: r.U }; }
  const { values, vectors: V } = symEig(mul(transpose(A), A));
  const S = values.map((x) => Math.sqrt(Math.max(x, 0)));
  const AV = mul(A, V);
  const U = AV.map((r) => r.map((x, j) => (S[j]! > 1e-12 ? x / S[j]! : 0)));
  return { U, S, V };
}

/** Moore–Penrose pseudo-inverse. */
export function pinv(A: Mat, tol = 1e-9): M {
  const { U, S, V } = svd(A);
  const Si = S.map((s) => (s > tol ? 1 / s : 0));
  return mul(V.map((r) => r.map((x, j) => x * Si[j]!)), transpose(U));
}
/** Null-space basis (columns) of A. */
export function nullSpace(A: Mat, tol = 1e-9): M {
  const n = A[0]!.length;
  const { values, vectors } = symEig(mul(transpose(A), A));
  const cols = values.map((v, j) => [v, j] as const).filter(([v]) => Math.abs(v) < tol).map(([, j]) => col(vectors, j));
  return cols.length ? fromCols(...cols) : zerosM(n, 0);
}
/** Numerical rank. Singular values here come from √eig(AᵀA), which carries ~1e-8·σ_max of noise,
 *  so a value counts as zero below max(tol, 1e-7·σ_max). */
export const rank = (A: Mat, tol = 1e-9): number => {
  const S = svd(A).S, cut = Math.max(tol, 1e-7 * Math.max(0, ...S));
  return S.filter((s) => s > cut).length;
};
