// Nonholonomic motion planning, part 3: the endpoint Jacobian, formal exponentials and brackets as
// words, Philip Hall coordinates and the Chen–Fliess–Sussmann equation, steering with
// piecewise-constant loops and BCH, repositioning a rolling fingertip (grasp as a control system,
// ball on plate, contact twist = loop area), geometric phase, nilpotency tests and optimal inputs.
// Pictures: input plots, Hall ladders, word blocks, loops in the (h₁, h₂) plane, rolling discs,
// balls drawn in projection with latitude/longitude grids, angle dials. Given rates are violet.
import {
  defineProbe, scene2, ring, nudge, note, box, mark, bracket,
  truthPoint, truthArrow, truthText, shuffled, n, PI, DEG,
  type El2, type V2, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { rk4, rank, svd, planarFK, planarJacobian, wrap } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const SUBS = '₀₁₂₃₄₅₆₇₈₉';
const sb = (k: number) => String(k).split('').map((c) => SUBS[Number(c)]).join('');
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: { closed?: boolean; fill?: boolean; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: { fill?: boolean; width?: number; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = false, width = 2, opacity?: number): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill, role, width, ...(opacity !== undefined ? { opacity } : {}) });
const arcEl = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', wedge = false): El2 => ({ k: 'arc', c, r, a0: Math.min(a0, a1), a1: Math.max(a0, a1), role, ...(wedge ? { wedge } : {}) });
const circlePts = (c: V2, r: number, N = 48, a0 = 0, a1 = 2 * PI): V2[] => Array.from({ length: N + 1 }, (_, k) => addP(c, mulP(u2(a0 + ((a1 - a0) * k) / N), r)));
/** A plain card with a big symbol and an optional small caption. */
const textCard = (s: string, size = 24, role: Role = 'given', sub?: string): Scene2 =>
  scene2([-2.2, -1.3, 2.2, 1.3], txt([0, sub ? 0.3 : 0], s, size, role), sub ? txt([0, -0.65], sub, 14, 'fixed') : null);
/** One targeted note per wrong card (choice). */
function optMis<I extends { answer: number }>(count: number, hint: (i: I, k: number) => El2[]) {
  return Array.from({ length: count }, (_, k) => ({ test: (p: number, i: I) => p === k && k !== i.answer, hint: (i: I) => hint(i, k) }));
}
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
/** Integrate ẋ = f(x) for time T in N rk4 steps; returns the samples (N + 1). */
function integ(f: (x: number[]) => number[], x0: number[], T: number, N = 40): number[][] {
  const out = [x0]; let x = x0; const h = T / N;
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => f(y), 0, x, h); out.push(x); }
  return out;
}
/** A curved arrow on a circle about c from a0 to a1 (radians), head at a1. */
function curl(c: V2, r: number, a0: number, a1: number, role: Role = 'accent', width = 2.5): El2[] {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(0.3, Math.abs(a1 - a0) * 0.3);
  return [arcEl(c, r, a0, back, role), { k: 'arrow', from: addP(c, mulP(u2(back), r)), to: addP(c, mulP(u2(a1), r)), role, width }];
}
/** A dial: circle, zero tick and a needle at angle a (radians, 0 = right). */
const dial = (c: V2, r: number, a: number | null, role: Role = 'given', label?: string): El2[] => [
  circ(c, r, 'fixed', { width: 1.5 }), seg(addP(c, [r * 0.85, 0]), addP(c, [r * 1.1, 0]), 'fixed', 2),
  ...(a === null ? [] : [arr(c, addP(c, mulP(u2(a), r * 0.9)), role, 3)]),
  ...(label ? [txt(addP(c, [0, -r - 0.35]), label, 14, 'fixed')] : []),
];

// ── piecewise-constant input plots: rows u₁ (top) and u₂ ──
type Seg = { u1: number; u2: number; T: number };
/** Two step plots at (x0, y0) going right, each row height ±h, time scale S per second. */
function inputPlot(segs: readonly Seg[], x0: number, y0: number, S = 1, h = 0.55, role: Role = 'accent', names: [string, string] = ['u₁', 'u₂'], gap = 1.7): El2[] {
  const Ttot = segs.reduce((s, q) => s + q.T, 0), out: El2[] = [];
  ([0, 1] as const).forEach((row) => {
    const yb = y0 - row * gap, pts: V2[] = []; let t = 0;
    out.push(seg([x0, yb], [x0 + S * Ttot + 0.2, yb], 'fixed', 1.2), txt([x0 - 0.45, yb], names[row], 15, 'fixed'));
    for (const q of segs) { const v = row === 0 ? q.u1 : q.u2; pts.push([x0 + S * t, yb + v * h], [x0 + S * (t + q.T), yb + v * h]); t += q.T; }
    out.push(poly(pts, role, 2.5));
  });
  return out;
}

// ── a unit ball drawn in orthographic projection ──
const EL = 22 * DEG, AZ = -25 * DEG;
const camD: [number, number, number] = [Math.cos(EL) * Math.cos(AZ), Math.cos(EL) * Math.sin(AZ), Math.sin(EL)];
const camR: [number, number, number] = [-Math.sin(AZ), Math.cos(AZ), 0];
const camU: [number, number, number] = [-Math.sin(EL) * Math.cos(AZ), -Math.sin(EL) * Math.sin(AZ), Math.cos(EL)];
type P3 = [number, number, number];
const d3 = (a: P3, b: P3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sph = (u: number, v: number): P3 => [Math.cos(u) * Math.cos(v), Math.cos(u) * Math.sin(v), Math.sin(u)];
const proj = (p: P3, c: V2, R: number): V2 => [c[0] + R * d3(p, camR), c[1] + R * d3(p, camU)];
/** Curve on the sphere split into visible (solid) and hidden (dashed) runs. */
function sphCurve(pts: readonly P3[], c: V2, R: number, role: Role = 'given', width = 2, hiddenToo = true): El2[] {
  const out: El2[] = []; let run: V2[] = []; let vis: boolean | null = null;
  const flush = () => { if (run.length > 1 && (vis || hiddenToo)) out.push(poly(run, role, vis ? width : 1.2, vis ? {} : { dash: true, opacity: 0.6 })); };
  for (const p of pts) {
    const v = d3(p, camD) >= -0.02;
    if (vis !== null && v !== vis) { const q = proj(p, c, R); run.push(q); flush(); run = [q]; } else run.push(proj(p, c, R));
    vis = v;
  }
  flush();
  return out;
}
/** Outline, equator and a light latitude/longitude grid. */
function ballEls(c: V2, R: number, grid = true): El2[] {
  const out: El2[] = [circ(c, R, 'given', { width: 2 })];
  if (grid) {
    for (const u of [-60, -30, 30, 60]) out.push(...sphCurve(Array.from({ length: 49 }, (_, k) => sph(u * DEG, (2 * PI * k) / 48)), c, R, 'fixed', 1, false));
    for (const v of [0, 45, 90, 135, 180, 225, 270, 315]) out.push(...sphCurve(Array.from({ length: 25 }, (_, k) => sph(-PI / 2 + (PI * k) / 24, v * DEG)), c, R, 'fixed', 1, false));
  }
  out.push(...sphCurve(Array.from({ length: 61 }, (_, k) => sph(0, (2 * PI * k) / 60)), c, R, 'fixed', 1.6, false));
  return out;
}
const sphPath = (f: (s: number) => P3, N = 40): P3[] => Array.from({ length: N + 1 }, (_, k) => f(k / N));

// ── noncommutative words (formal products of fields) ──
type Poly = Map<string, number>; // word ("121") → coefficient
const wAdd = (a: Poly, b: Poly, s = 1): Poly => { const o = new Map(a); for (const [w, c] of b) o.set(w, (o.get(w) ?? 0) + s * c); for (const [w, c] of o) if (Math.abs(c) < 1e-12) o.delete(w); return o; };
const wMul = (a: Poly, b: Poly): Poly => { const o: Poly = new Map(); for (const [x, c] of a) for (const [y, d] of b) o.set(x + y, (o.get(x + y) ?? 0) + c * d); for (const [w, c] of o) if (Math.abs(c) < 1e-12) o.delete(w); return o; };
type Tree = number | [Tree, Tree];
const wOf = (t: Tree): Poly => (typeof t === 'number' ? new Map([[String(t), 1]]) : wAdd(wMul(wOf(t[0]), wOf(t[1])), wMul(wOf(t[1]), wOf(t[0])), -1));
const tStr = (t: Tree): string => (typeof t === 'number' ? `g${sb(t)}` : `[${tStr(t[0])}, ${tStr(t[1])}]`);
const tLen = (t: Tree): number => (typeof t === 'number' ? 1 : tLen(t[0]) + tLen(t[1]));
const wordStr = (w: string) => w.split('').map((c) => `g${sb(Number(c))}`).join('');

// ── polynomial vector fields (for nilpotency) ──
type PolyQ = Map<string, number>; // exponent tuple "a,b,c,…" → coefficient
type VF = PolyQ[];
const NV = 5;
const key = (e: number[]) => e.join(',');
const mono = (c: number, e: number[]): PolyQ => new Map([[key(e), c]]);
const pAdd = (a: PolyQ, b: PolyQ, s = 1): PolyQ => { const o = new Map(a); for (const [k, c] of b) o.set(k, (o.get(k) ?? 0) + s * c); for (const [k, c] of o) if (Math.abs(c) < 1e-12) o.delete(k); return o; };
const pMul = (a: PolyQ, b: PolyQ): PolyQ => { const o: PolyQ = new Map(); for (const [x, c] of a) for (const [y, d] of b) { const e = x.split(',').map((v, i) => Number(v) + Number(y.split(',')[i])); const k = key(e); o.set(k, (o.get(k) ?? 0) + c * d); } for (const [k, c] of o) if (Math.abs(c) < 1e-12) o.delete(k); return o; };
const pDer = (a: PolyQ, i: number): PolyQ => { const o: PolyQ = new Map(); for (const [x, c] of a) { const e = x.split(',').map(Number); if (e[i]! > 0) { const m = e[i]!; e[i] = m - 1; o.set(key(e), (o.get(key(e)) ?? 0) + c * m); } } return o; };
/** [f, g] = (∂g/∂q) f − (∂f/∂q) g. */
const vBr = (f: VF, g: VF): VF => g.map((_, i) => {
  let s: PolyQ = new Map();
  for (let j = 0; j < NV; j++) { s = pAdd(s, pMul(pDer(g[i]!, j), f[j]!)); s = pAdd(s, pMul(pDer(f[i]!, j), g[j]!), -1); }
  return s;
});
const vZero = (f: VF) => f.every((p) => p.size === 0);
const E = (...e: number[]) => { const x = [0, 0, 0, 0, 0]; e.forEach((v, i) => (x[i] = v)); return x; };
/** A field: list of [component index, coefficient, exponents]. */
const vf = (...terms: [number, number, number[]][]): VF => { const f: VF = Array.from({ length: NV }, () => new Map()); for (const [i, c, e] of terms) f[i] = pAdd(f[i]!, mono(c, E(...e))); return f; };
/** Smallest L ≥ 2 such that every bracket of length L vanishes (left-normed brackets span); 99 if none up to maxL. */
function vanishLength(g: VF[], maxL = 7): number {
  let level: VF[] = [...g];
  for (let L = 2; L <= maxL; L++) {
    const next: VF[] = [];
    for (const a of g) for (const b of level) { const c = vBr(a, b); if (!vZero(c)) next.push(c); }
    if (next.length === 0) return L;
    level = next;
  }
  return 99;
}

// ── the degree-3 Chen–Fliess–Sussmann equation ──
const cfs3 = (h: number[], v: number[]): number[] => [v[0]!, v[1]!, h[0]! * v[1]! + v[2]!, 0.5 * h[0]! ** 2 * v[1]! + h[0]! * v[2]! + v[3]!, h[1]! * v[2]! + h[0]! * h[1]! * v[1]!];
/** Run real inputs (v₁, v₂) piecewise constant; returns h after each segment (and samples). */
function runCfs(segs: readonly Seg[], N = 30): { ends: number[][]; samples: { t: number; h: number[] }[] } {
  let h = [0, 0, 0, 0, 0], t = 0; const ends: number[][] = [h], samples = [{ t: 0, h }];
  for (const q of segs) {
    const path = integ((x) => cfs3(x, [q.u1, q.u2, 0, 0, 0]), h, q.T, N);
    path.slice(1).forEach((x, k) => samples.push({ t: t + (q.T * (k + 1)) / N, h: x }));
    h = last(path).map(cl); t += q.T; ends.push(h);
  }
  return { ends, samples };
}
/** Hall basis size for m generators and length exactly L (Witt's formula). */
function witt(m: number, L: number): number {
  const mu = (k: number): number => { let x = k, r = 1; for (let p = 2; p * p <= x; p++) if (x % p === 0) { x /= p; if (x % p === 0) return 0; r = -r; } return x > 1 ? -r : r; };
  let s = 0; for (let d = 1; d <= L; d++) if (L % d === 0) s += mu(d) * m ** (L / d);
  return s / L;
}
const hallUpTo = (m: number, k: number) => Array.from({ length: k }, (_, j) => witt(m, j + 1)).reduce((a, b) => a + b, 0);
/** Ladder rows for bracket lengths 1..k (row 1 at top), each with `count` slots of width w. */
function ladder(k: number, x0: number, yTop: number, dy: number, label = (L: number) => `length ${L}`): El2[] {
  return Array.from({ length: k }, (_, j): El2[] => [seg([x0, yTop - j * dy - 0.45], [x0 + 8.6, yTop - j * dy - 0.45], 'fixed', 1), txt([x0 - 0.9, yTop - j * dy], label(j + 1), 13, 'fixed')]).flat();
}
const slotBox = (at: V2, s: string, role: Role = 'given', w = 1.25, size = 14): El2[] => [rect(at[0] - w / 2, at[1] - 0.3, at[0] + w / 2, at[1] + 0.3, role === 'given' ? 'fixed' : role, false, 1.5), txt(at, s, size, role)];
