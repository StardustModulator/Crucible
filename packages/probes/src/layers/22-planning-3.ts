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
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const normP = (a: V2): V2 => { const l = Math.hypot(a[0], a[1]) || 1; return [a[0] / l, a[1] / l]; };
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

// ═════════════════════════ nonholonomic.input-to-endpoint-jacobian ═════════════════════════
const chainEqs = (nq: number, x: number, yTop: number, dy = 0.62, size = 16): El2[] =>
  Array.from({ length: nq }, (_, k) => txt([x, yTop - k * dy], k === 0 ? 'q̇₁ = u₁' : k === 1 ? 'q̇₂ = u₂' : `q̇${sb(k + 1)} = q${sb(k)}u₁`, size));
const colBoxes = (x: number, labels: readonly string[], role: Role = 'given', h = 0.5, w = 0.9): El2[] => {
  const y0 = ((labels.length - 1) * h) / 2;
  return labels.flatMap((s, k) => [rect(x - w / 2, y0 - k * h - h / 2, x + w / 2, y0 - k * h + h / 2, role === 'given' ? 'fixed' : role, false, 1.5), txt([x, y0 - k * h], s, 12, role)]);
};
type JacI = { n: number; N: number; cards: [number, number][]; answer: number };
const jacCard = (W: number, H: number) => ([r, c]: [number, number]): Scene2 => {
  const ox = (W - c) / 2, els: El2[] = [];
  for (let i = 0; i < r; i++) for (let j = 0; j < c; j++) els.push(rect(ox + j, H - i - 1, ox + j + 1, H - i, 'fixed', false, 1.2));
  return scene2([-0.6, -1.5, W + 0.6, H + 0.4], rect(ox, H - r, ox + c, H, 'given', false, 2.5), ...els, txt([W / 2, -0.75], `${r} × ${c}`, 18));
};
P.push(defineProbe<JacI, number>({
  id: 'nonholonomic.input-to-endpoint-jacobian/matrix-size', concept: 'nonholonomic.input-to-endpoint-jacobian', pattern: 'pick-picture',
  prompt: 'Which shape has the endpoint Jacobian?', difficulty: 2,
  generate: (r) => {
    let n = 3, N = 3;
    for (let k = 0; k < 20; k++) { n = r.int(3, 5); N = r.int(2, 4); if (2 * N !== n) break; }
    const good: [number, number] = [n, 2 * N];
    const pool: [number, number][] = [[2 * N, n], [n, N], [n, n], [2, 2 * N], [n + 1, 2 * N]];
    const wrong: [number, number][] = [];
    for (const c of pool) if (!(c[0] === n && c[1] === 2 * N) && !wrong.some((w) => w[0] === c[0] && w[1] === c[1]) && wrong.length < 3) wrong.push(c);
    const { options, answer } = shuffled(r, good, wrong);
    return { n, N, cards: options, answer };
  },
  scene: ({ n, N }) => {
    const al = [1, 2].flatMap((i) => Array.from({ length: N }, (_, k) => `α${sb(i)}${sb(k + 1)}`));
    const ql = Array.from({ length: n }, (_, k) => `q${sb(k + 1)}(1)`);
    return scene2([-6.6, -3.6, 6.6, 3.8],
      txt([-5.0, 3.3], 'system', 14, 'fixed'), ...chainEqs(n, -5.0, 2.6),
      txt([-1.6, 3.3], `uᵢ = Σ αᵢₖψₖ`, 18, 'accent'), txt([-1.6, 2.6], `k = 1 … ${N}`, 15, 'accent'),
      ...Array.from({ length: N }, (_, k): El2 => ({ k: 'param', f: (s) => [-3.0 + 2.8 * s, 0.9 - k * 0.75 + 0.28 * (k === 0 ? 0.6 : Math.sin(2 * PI * Math.ceil(k / 2) * s + (k % 2 ? 0 : PI / 2)))], from: 0, to: 1, role: 'accent', width: 1.8 })),
      ...Array.from({ length: N }, (_, k) => txt([-3.4, 0.9 - k * 0.75], `ψ${sb(k + 1)}`, 13, 'fixed')),
      ...colBoxes(1.5, al, 'accent'), txt([1.5, 3.3], 'α', 18, 'accent'),
      ...colBoxes(5.2, ql), txt([5.2, 3.3], 'q(1)', 18),
      arr([2.2, 0], [4.5, 0], 'given', 2.5), txt([3.35, 0.45], '∂q(1)/∂α', 16));
  },
  widget: ({ n, N, cards }) => ({ k: 'choice', options: cards.map(jacCard(Math.max(...cards.map((c) => c[1])), Math.max(...cards.map((c) => c[0])))) }),
  truth: ({ answer }) => answer,
  reveal: ({ n, N }) => [truthText([3.35, -2.9], `${n} × ${2 * N}`, 26)],
  hints: ({ n, N }) => [
    [box([5.2, 0], 1.3, n * 0.5 + 0.3), box([1.5, 0], 1.3, 2 * N * 0.5 + 0.3)],
    [note([5.2, -0.25 * n - 0.65], 'rows: outputs', 14)],
    [note([1.5, -0.5 * N - 0.65], 'columns: inputs', 14)],
    [note([-1.6, -2.9], `2 inputs × ${N} = ${2 * N}`, 15)],
  ],
  misconceptions: optMis<JacI>(4, (i, k) => {
    const [r, c] = i.cards[k]!;
    return [note([0, -3.2], r === 2 * i.N && c === i.n ? 'rows go with q(1)' : c === i.N ? 'u₁ and u₂ both count' : 'one column per α', 15)];
  }),
}));

// rank of ∂q(1)/∂α for the chained system, at α = 0 or at a generic α
const PSI = (k: number, t: number) => (k === 0 ? 1 : k === 1 ? Math.SQRT2 * Math.sin(2 * PI * t) : Math.SQRT2 * Math.cos(2 * PI * t));
function chainEnd(nq: number, al: readonly number[], N = 60): { end: number[]; path: V2[] } {
  const u = (t: number, i: number) => [0, 1, 2].reduce((s, k) => s + al[i * 3 + k]! * PSI(k, t), 0);
  let q = new Array(nq).fill(0) as number[]; const path: V2[] = [[0, 0]]; const h = 1 / N;
  for (let s = 0; s < N; s++) {
    q = rk4((t, y) => y.map((_, k) => (k === 0 ? u(t, 0) : k === 1 ? u(t, 1) : y[k - 1]! * u(t, 0))), s * h, q, h);
    path.push([q[0]!, q[1]!]);
  }
  return { end: q, path };
}
function chainRank(nq: number, al: readonly number[]): number {
  const e = 1e-5, J: number[][] = Array.from({ length: nq }, () => new Array(6).fill(0));
  for (let j = 0; j < 6; j++) {
    const a = [...al], b = [...al]; a[j] = a[j]! + e; b[j] = b[j]! - e;
    const qa = chainEnd(nq, a, 40).end, qb = chainEnd(nq, b, 40).end;
    for (let i = 0; i < nq; i++) J[i]![j] = (qa[i]! - qb[i]!) / (2 * e);
  }
  const S = svd(J).S; return S.filter((x) => x > 1e-4 * Math.max(1, S[0]!)).length;
}
type RankI = { n: number; zero: boolean; al: number[]; rk: number };
P.push(defineProbe<RankI, number>({
  id: 'nonholonomic.input-to-endpoint-jacobian/rank-at-alpha', concept: 'nonholonomic.input-to-endpoint-jacobian', pattern: 'count',
  prompt: 'What rank has ∂q(1)/∂α here?', difficulty: 3,
  generate: (r) => {
    const n = r.pick([3, 4]), zero = r() < 0.5;
    let al = new Array(6).fill(0) as number[];
    if (!zero) {
      for (let k = 0; k < 10; k++) { al = Array.from({ length: 6 }, (_, j) => (j % 3 === 0 ? r.pick([0, 0.5]) : r.pick([-1, -0.5, 0.5, 1]))); if (chainRank(n, al) === n) break; }
    }
    return { n, zero, al, rk: chainRank(n, al) };
  },
  scene: ({ n, zero, al }) => {
    const u = (t: number, i: number) => [0, 1, 2].reduce((s, k) => s + al[i * 3 + k]! * PSI(k, t), 0);
    const { path } = chainEnd(n, al, 50);
    const sc = Math.min(1, 1.6 / Math.max(0.3, ...path.map((p) => Math.hypot(p[0], p[1]))));
    return scene2([-6.6, -3.6, 6.6, 3.8],
      txt([-5.3, 3.3], 'system', 14, 'fixed'), ...chainEqs(n, -5.3, 2.6, 0.6, 15),
      ...([0, 1] as const).flatMap((i): El2[] => {
        const y0 = 2.3 - i * 1.9;
        return [seg([-2.6, y0], [0.6, y0], 'fixed', 1.2), txt([-3.05, y0], `u${sb(i + 1)}`, 15, 'fixed'),
          { k: 'param', f: (s) => [-2.6 + 3.2 * s, y0 + 0.35 * u(s, i)], from: 0, to: 1, role: 'accent', width: 2.5 }];
      }),
      txt([-1.0, -1.6], zero ? 'α = 0' : 'α ≠ 0', 22, 'accent'),
      seg([2.0, 0.6], [5.8, 0.6], 'fixed', 1), seg([3.9, -1.3], [3.9, 2.5], 'fixed', 1), txt([5.9, 0.3], 'q₁', 13, 'fixed'), txt([4.15, 2.5], 'q₂', 13, 'fixed'),
      poly(path.map((p) => addP([3.9, 0.6], mulP(p, sc))), 'given', 2.2), pt([3.9, 0.6], 'given', 6, 'q₀'),
      txt([3.9, -2.4], `q(1) ∈ R${n === 3 ? '³' : '⁴'}`, 18));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ rk }) => rk,
  reveal: ({ rk }) => [truthText([3.9, -3.15], `rank ${rk}`, 24)],
  hints: ({ n, zero }) => [
    [box([-1.0, 1.35], 4.0, 3.4)],
    [note([-1.0, -2.3], zero ? 'nudge one α' : 'nudge bends loop', 15)],
    [note([3.9, 2.95], `rank ≤ ${n}`, 15)],
    zero ? [note([-5.1, -0.9], 'only q₁, q₂ move', 14), note([-5.1, -1.5], 'first order', 14)]
      : [note([-5.1, -0.9], 'loops move q₃', 14), note([-5.1, -1.5], '6 α, all directions', 14)],
  ],
  misconceptions: [
    { test: (p, { zero, n }) => zero && p === n, hint: () => [note([0, -3.2], 'q₃ needs q₂ ≠ 0 first', 15)] },
    { test: (p, { zero }) => !zero && p === 2, hint: () => [note([0, -3.2], 'loops reach bracket directions', 15)] },
    { test: (p) => p === 6, hint: () => [note([0, -3.2], 'rank ≤ number of rows', 15)] },
  ],
}));

// ═════════════════════════ nonholonomic.formal-exponential ═════════════════════════
type ShiftI = { x0: number; t: number };
const SQ_V: [number, number, number, number] = [-4.4, -2.2, 8.6, 10.2];
P.push(defineProbe<ShiftI, number>({
  id: 'nonholonomic.formal-exponential/shift-square', concept: 'nonholonomic.formal-exponential', pattern: 'set-value',
  prompt: 'What is e^(tg)h at x₀?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) { const x0 = r.pick([-2, -1, 0, 1]), t = r.pick([0.5, 1, 1.5, 2]); const y = x0 + t; if (y !== 0 && Math.abs(y) <= 3 && y !== x0) return { x0, t }; }
    return { x0: 1, t: 1 };
  },
  scene: ({ x0, t }) => scene2(SQ_V,
    seg([-3.3, 0], [3.3, 0], 'fixed', 1.4), seg([0, -0.3], [0, 9.6], 'fixed', 1.4),
    ...[2, 4, 6, 8].flatMap((y): El2[] => [seg([-0.1, y], [0.1, y], 'fixed', 1.2), txt([-0.4, y], String(y), 12, 'fixed')]),
    ...[-3, -2, -1, 1, 2, 3].flatMap((x): El2[] => [seg([x, -0.12], [x, 0.12], 'fixed', 1.2), ...(x === x0 ? [] : [txt([x, -0.5], n(x), 12, 'fixed')])]),
    { k: 'curve', f: (x) => x * x, from: -3.1, to: 3.1, role: 'given', width: 2.5 },
    txt([6.0, 9.4], 'h = x²', 20), txt([6.0, 8.5], 'g = ∂/∂x', 18, 'accent'), txt([6.0, 7.6], `t = ${n(t)}`, 18, 'accent'),
    pt([x0, x0 * x0], 'given', 7), seg([x0, 0], [x0, x0 * x0], 'fixed', 1.2, true), txt([x0, -0.55], 'x₀', 15),
    arr([x0, -1.35], [x0 + t, -1.35], 'accent', 2.5), txt([x0 + t + 0.8, -1.35], 'e^(tg)', 13, 'accent'),
    txt([6.0, 6.4], 'h + t h′ + t²/2 h″', 15)),
  widget: () => ({ k: 'value', min: 0, max: 9, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ x0, t }) => (x0 + t) ** 2,
  live: ({ x0 }, p) => [seg([0, p], [x0, p], 'pred', 1.8, true), pt([x0, p], 'pred', 7)],
  reveal: ({ x0, t }) => [pt([x0 + t, (x0 + t) ** 2], 'truth', 8), seg([0, (x0 + t) ** 2], [x0 + t, (x0 + t) ** 2], 'truth', 2, true), truthText([6.0, 2.2], `(x₀ + t)² = ${n((x0 + t) ** 2)}`, 18)],
  hints: ({ x0, t }) => [
    [box([6.0, 6.4], 3.6, 0.7)],
    [ring([x0 + t, 0], 0.35), note([6.0, 5.4], 'read h at x₀ + t', 14)],
    [seg([0.15, Math.max(0, (x0 + t) ** 2 - 1.2)], [0.15, (x0 + t) ** 2 + 1.2], 'hint', 6)],
    [note([6.0, 4.6], `h = ${n(x0 * x0)}`, 15), note([6.0, 3.9], `t h′ = ${n(2 * x0 * t)}`, 15), note([6.0, 3.2], 't²/2 h″ = ?', 15)],
  ],
  misconceptions: [
    { test: (p, { x0, t }) => Math.abs(p - (x0 * x0 + 2 * x0 * t)) < 0.1 && t !== 0, hint: () => [note([6.0, 1.2], 'keep the t² term')] },
    { test: (p, { x0 }) => Math.abs(p - x0 * x0) < 0.1, hint: () => [note([6.0, 1.2], 'the flow moves x₀')] },
    { test: (p, { x0, t }) => Math.abs(p - (x0 - t) ** 2) < 0.1, hint: () => [note([6.0, 1.2], 'g points along +x')] },
  ],
}));

type TermI = { a: number; b: number; dir: 0 | 1 };
const pw = (v: string, e: number) => (e === 0 ? '' : e === 1 ? v : `${v}${'⁰¹²³⁴⁵⁶⁷⁸⁹'[e]}`);
const xy = (a: number, b: number) => (a === 0 && b === 0 ? '1' : `${pw('x', a)}${pw('y', b)}`);
const coefTerm = (c: number, a: number, b: number) => `${c === 1 ? '' : c}${xy(a, b)}`;
P.push(defineProbe<TermI, number>({
  id: 'nonholonomic.formal-exponential/terms-needed', concept: 'nonholonomic.formal-exponential', pattern: 'count',
  prompt: 'How many series terms are non-zero?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) { const a = r.int(0, 4), b = r.int(0, 4), dir = r.pick([0, 1] as const); const act = dir === 0 ? a : b; if (act >= 2 && a !== b && a + b <= 6) return { a, b, dir }; }
    return { a: 3, b: 1, dir: 0 };
  },
  scene: ({ a, b, dir }) => {
    const act = dir === 0 ? a : b, first = dir === 0 ? coefTerm(a, a - 1, b) : coefTerm(b, a, b - 1);
    const arrows: El2[] = [];
    for (let x = -1; x <= 1; x++) for (let y = -1; y <= 1; y++) arrows.push(arr([-4.4 + x * 0.9, 0.2 + y * 0.9], [-4.4 + x * 0.9 + (dir === 0 ? 0.55 : 0), 0.2 + y * 0.9 + (dir === 1 ? 0.55 : 0)], 'accent', 2));
    void act;
    return scene2([-6.4, -3.2, 6.4, 3.6],
      ...arrows, txt([-4.4, -1.6], dir === 0 ? 'g = ∂/∂x' : 'g = ∂/∂y', 18, 'accent'),
      txt([1.2, 2.9], `h = ${xy(a, b)}`, 26),
      txt([1.2, 2.0], 'e^(tg)h = Σ tᵏ/k! L_{g}ᵏh', 16),
      ...slotBox([-1.2, 0.6], 'h', 'given', 1.5, 15), txt([-1.2, 0.0], xy(a, b), 14),
      ...slotBox([0.6, 0.6], 'L_{g}h', 'given', 1.5, 15), txt([0.6, 0.0], first, 14),
      ...slotBox([2.4, 0.6], 'L_{g}²h', 'given', 1.5, 15), txt([2.4, 0.0], '?', 16),
      ...slotBox([4.2, 0.6], 'L_{g}³h', 'given', 1.5, 15), txt([4.2, 0.0], '?', 16),
      txt([5.6, 0.6], '…', 20));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ a, b, dir }) => (dir === 0 ? a : b) + 1,
  reveal: ({ a, b, dir }) => [truthText([1.5, -2.3], `${(dir === 0 ? a : b) + 1} terms`, 24)],
  hints: ({ dir }) => [
    [box([-4.4, -1.6], 2.4, 0.6)],
    [note([-4.4, -2.3], dir === 0 ? 'only x changes' : 'only y changes', 15)],
    [note([1.5, -1.0], 'each L_{g} drops a power', 15)],
    [note([2.4, -0.55], 'next: one less', 13), nudge([0.6, -0.4], [2.2, -0.4])],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === a + b + 1, hint: ({ dir }) => [note([1.5, -2.9], dir === 0 ? 'y is a constant here' : 'x is a constant here')] },
    { test: (p, { a, b, dir }) => p === (dir === 0 ? a : b), hint: () => [note([1.5, -2.9], 'h itself is a term')] },
    { test: (p) => p === 10, hint: () => [note([1.5, -2.9], 'a polynomial runs out')] },
  ],
}));

// ═════════════════════════ nonholonomic.formal-bracket-products ═════════════════════════
const BR_POOL: Tree[] = [[1, [1, 2]], [2, [1, 2]], [1, [2, 3]], [3, [1, 2]], [2, [1, 3]], [1, [1, [1, 2]]], [2, [1, [1, 2]]], [[1, 2], [1, 3]]];
/** A bracket drawn as a tree: leaves at the bottom. */
function treeEls(t: Tree, c: V2, w: number, dy = 0.9, role: Role = 'given'): El2[] {
  if (typeof t === 'number') return [circ(c, 0.32, 'fixed', { width: 1.5 }), txt(c, `g${sb(t)}`, 15, role)];
  const l: V2 = [c[0] - w / 2, c[1] - dy], rr: V2 = [c[0] + w / 2, c[1] - dy];
  const tip = (p: V2, ch: Tree): V2 => { if (typeof ch !== 'number') return p; const dx = p[0] - c[0], dy2 = p[1] - c[1], L = Math.hypot(dx, dy2), k = (L - 0.34) / L; return [c[0] + dx * k, c[1] + dy2 * k]; };
  return [seg(c, tip(l, t[0]), 'fixed', 1.5), seg(c, tip(rr, t[1]), 'fixed', 1.5), pt(c, role, 6), ...treeEls(t[0], l, w / 2, dy, role), ...treeEls(t[1], rr, w / 2, dy, role)];
}
const expandOnce = (t: Tree): string => {
  if (typeof t === 'number' || typeof t[1] === 'number') return tStr(t);
  const a = tStr(t[0]), inner = t[1];
  const x = tStr(inner[0]), y = tStr(inner[1]);
  return `${a}(${x}${y} − ${y}${x}) − (${x}${y} − ${y}${x})${a}`;
};
type WordI = { t: number };
P.push(defineProbe<WordI, number>({
  id: 'nonholonomic.formal-bracket-products/word-count', concept: 'nonholonomic.formal-bracket-products', pattern: 'count',
  prompt: 'How many different words survive?', difficulty: 3,
  generate: (r) => ({ t: r.int(0, BR_POOL.length - 1) }),
  scene: ({ t }) => {
    const T = BR_POOL[t]!;
    return scene2([-6.4, -3.6, 6.4, 3.6],
      txt([0, 3.0], tStr(T), 28), ...treeEls(T, [-3.6, 1.6], 3.4),
      txt([3.2, 1.4], '[X, Y] = XY − YX', 20, 'accent'), txt([3.2, 0.6], 'words: g₁g₂g₁ …', 15, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ t }) => wOf(BR_POOL[t]!).size,
  reveal: ({ t }) => {
    const W = [...wOf(BR_POOL[t]!)].map(([w, c]) => `${c < 0 ? '−' : '+'}${Math.abs(c) === 1 ? '' : Math.abs(c)}${wordStr(w)}`);
    return W.map((s, k) => truthText([-4.6 + (k % 4) * 3.1, -1.8 - Math.floor(k / 4) * 0.75], s, 16));
  },
  hints: ({ t }) => {
    const T = BR_POOL[t]!, L = tLen(T);
    return [
      [box([3.2, 1.4], 4.6, 0.75)],
      [note([0, -0.3], expandOnce(T), 14)],
      [note([3.2, -1.0], `at most ${2 ** (L - 1)} words`, 15)],
      [note([3.2, -1.7], 'equal words merge', 15), note([3.2, -2.3], 'some cancel', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { t }) => p === 2 ** (tLen(BR_POOL[t]!) - 1) && p !== wOf(BR_POOL[t]!).size, hint: () => [note([0, -3.1], 'equal words combine or cancel')] },
    { test: (p, { t }) => p === tLen(BR_POOL[t]!), hint: () => [note([0, -3.1], 'count words, not letters')] },
  ],
}));

const PICK_TREES: Tree[] = [[1, [1, 2]], [2, [1, 2]], [1, [2, 3]], [3, [1, 2]], [2, [1, 3]], [2, [2, 1]]];
const LET_ROLE: Record<string, Role> = { 1: 'accent', 2: 'given', 3: 'y' };
const wordCard = (w: string): Scene2 => scene2([-2.2, -1.3, 2.2, 1.3],
  ...w.split('').flatMap((c, k): El2[] => { const x = -1.2 + k * 1.2; return [rect(x - 0.5, -0.5, x + 0.5, 0.5, LET_ROLE[c]!, false, 2.5), txt([x, 0], `g${sb(Number(c))}`, 20, LET_ROLE[c]!)]; }));
type PickWI = { t: number; words: string[]; truth: number[] };
P.push(defineProbe<PickWI, number[]>({
  id: 'nonholonomic.formal-bracket-products/which-words', concept: 'nonholonomic.formal-bracket-products', pattern: 'pick-picture',
  prompt: 'Pick every word in the expansion.', difficulty: 3,
  generate: (r) => {
    const t = r.int(0, PICK_TREES.length - 1), T = PICK_TREES[t]!, inW = [...wOf(T).keys()];
    const letters = inW[0]!.split('').sort();
    const perms = new Set<string>(); const go = (pre: string, rest: string[]) => { if (!rest.length) perms.add(pre); rest.forEach((c, i) => go(pre + c, rest.filter((_, j) => j !== i))); }; go('', letters);
    const absentSame = [...perms].filter((w) => !inW.includes(w));
    const other = ['1', '2', '3'].filter((c) => letters.includes(c) || c !== '3');
    const wrongSet = new Set<string>();
    for (const a of other) for (const b of other) for (const c of other) { const w = a + b + c; if ([...w].sort().join() !== letters.join()) wrongSet.add(w); }
    const nIn = r.int(1, Math.min(3, inW.length)), absent = r.shuffle([...absentSame, ...r.shuffle([...wrongSet]).slice(0, 3)]);
    const chosen = [...r.shuffle(inW).slice(0, nIn), ...absent.slice(0, 4 - nIn)];
    const words = r.shuffle(chosen);
    return { t, words, truth: words.map((w, k) => (inW.includes(w) ? k : -1)).filter((k) => k >= 0) };
  },
  scene: ({ t }) => {
    const T = PICK_TREES[t]!;
    return scene2([-6.4, -3.4, 6.4, 3.4],
      txt([0, 2.6], tStr(T), 30), ...treeEls(T, [-3.4, 1.2], 3.0),
      txt([3.0, 1.0], '[X, Y] = XY − YX', 20, 'accent'),
      ...['1', '2', '3'].filter((c) => tStr(T).includes(`g${sb(Number(c))}`)).flatMap((c, k): El2[] => { const x = 1.6 + k * 1.4; return [rect(x - 0.45, -1.15, x + 0.45, -0.25, LET_ROLE[c]!, false, 2.5), txt([x, -0.7], `g${sb(Number(c))}`, 17, LET_ROLE[c]!)]; }));
  },
  widget: ({ words }) => ({ k: 'pick', options: words.map(wordCard) }),
  truth: ({ truth }) => truth,
  reveal: ({ t }) => [...wOf(PICK_TREES[t]!)].map(([w, c], k) => truthText([-4.8 + k * 3.2, -2.6], `${c < 0 ? '−' : '+'}${Math.abs(c) === 1 ? '' : Math.abs(c)}${wordStr(w)}`, 17)),
  hints: ({ t }) => {
    const T = PICK_TREES[t]!, letters = [...wOf(T).keys()][0]!.split('').sort().map((c) => `g${sb(Number(c))}`).join(', ');
    return [
      [box([3.0, 1.0], 4.6, 0.75)],
      [note([0, -1.75], `letters: ${letters}`, 15)],
      [note([0, -2.4], 'same letters, reordered', 15)],
      [note([0, 0.05], expandOnce(T), 14)],
    ];
  },
  misconceptions: [
    { test: (p, { t, words }) => p.some((k) => [...words[k]!].sort().join() !== [...wOf(PICK_TREES[t]!).keys()][0]!.split('').sort().join()), hint: () => [note([0, -3.0], 'count each letter first')] },
    { test: (p, { truth }) => p.length > truth.length, hint: () => [note([0, -3.0], 'some orders cancel out')] },
  ],
}));

// ═════════════════════════ nonholonomic.chen-fliess-product ═════════════════════════
type HallI = { kind: 'loop' | 'loopX' | 'loopY' | 'spur'; segs: Seg[]; h: number[]; truth: number[] };
/** Heisenberg-type model ẋ = u₁, ẏ = u₂, ż = x u₂. */
function heisRun(segs: readonly Seg[]): { pts: V2[]; z: number } {
  let q = [0, 0, 0]; const pts: V2[] = [[0, 0]];
  for (const s of segs) { const path = integ((x) => [s.u1, s.u2, x[0]! * s.u2], q, s.T, 20); q = last(path); pts.push([q[0]!, q[1]!]); }
  return { pts, z: cl(q[2]!) };
}
P.push(defineProbe<HallI, number[]>({
  id: 'nonholonomic.chen-fliess-product/nonzero-coordinates', concept: 'nonholonomic.chen-fliess-product', pattern: 'pick-picture',
  prompt: 'Which Hall coordinates are non-zero?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['loop', 'loopX', 'loopY', 'spur'] as const), d = r.pick([1.5, 2]), s = r.sign(), a = r.pick([1, 1.5, 2]);
    const loop: Seg[] = s > 0 ? [{ u1: 1, u2: 0, T: d }, { u1: 0, u2: 1, T: d }, { u1: -1, u2: 0, T: d }, { u1: 0, u2: -1, T: d }]
      : [{ u1: 0, u2: 1, T: d }, { u1: 1, u2: 0, T: d }, { u1: 0, u2: -1, T: d }, { u1: -1, u2: 0, T: d }];
    const segs: Seg[] = kind === 'loop' ? loop : kind === 'loopX' ? [...loop, { u1: 1, u2: 0, T: a }] : kind === 'loopY' ? [...loop, { u1: 0, u2: 1, T: a }]
      : [{ u1: 1, u2: 0, T: a + 1 }, { u1: 0, u2: 1, T: d }, { u1: 0, u2: -1, T: d }];
    const { pts, z } = heisRun(segs), e = last(pts), h = [cl(e[0]), cl(e[1]), z];
    return { kind, segs, h, truth: h.map((v, k) => (Math.abs(v) > 1e-6 ? k : -1)).filter((k) => k >= 0) };
  },
  scene: ({ segs }) => {
    const { pts } = heisRun(segs), e = last(pts);
    return scene2([-1.5, -1.2, 9.4, 4.6],
      { k: 'grid', step: 1, role: 'fixed' } as El2,
      ...pts.slice(1).map((p, k) => arr(k === 0 ? [0, 0] : pts[k]!, p, 'accent', 2.8)),
      pt([0, 0], 'given', 8, 'start'), pt(e, 'given', 8, 'end'),
      txt([7.4, 4.0], 'ẋ = u₁, ẏ = u₂', 15), txt([7.4, 3.4], 'ż = x u₂', 15),
      txt([7.4, 2.4], 'B₁ = g₁ (x)', 14, 'fixed'), txt([7.4, 1.8], 'B₂ = g₂ (y)', 14, 'fixed'), txt([7.4, 1.2], 'B₃ = [g₁, g₂]', 14, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: [textCard('h₁', 28, 'given', 'along g₁'), textCard('h₂', 28, 'given', 'along g₂'), textCard('h₃', 28, 'given', 'along [g₁, g₂]')] }),
  truth: ({ truth }) => truth,
  reveal: ({ h }) => [truthText([4.2, -0.7], `h = (${h.map((v) => n(v, 2)).join(', ')})`, 18)],
  hints: ({ segs, kind }) => {
    const { pts } = heisRun(segs), e = last(pts);
    const loopPts = kind === 'spur' ? pts.slice(1, 3) : pts.slice(0, 5);
    return [
      [ring([0, 0], 0.45), ring(e, 0.45)],
      [note([4.2, 4.25], 'ends give h₁, h₂', 15)],
      [poly(loopPts, 'hint', 2, { closed: kind !== 'spur', fill: kind !== 'spur', opacity: 0.25 }), note([4.2, -0.7], kind === 'spur' ? 'retraced: no area' : 'enclosed area', 15)],
      [note([e[0] + 0.9, e[1] - 0.6], `x = ${n(e[0])}, y = ${n(e[1])}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { kind }) => kind === 'loop' && (p.includes(0) || p.includes(1)), hint: () => [note([4.2, -0.75], 'the loop closes up')] },
    { test: (p, { kind }) => kind !== 'spur' && !p.includes(2), hint: () => [note([4.2, -0.75], 'a loop leaves a bracket')] },
    { test: (p, { kind }) => kind === 'spur' && p.includes(2), hint: () => [note([4.2, -0.75], 'retraced legs cancel')] },
  ],
}));

type CntI = { m: number; k: number };
P.push(defineProbe<CntI, number>({
  id: 'nonholonomic.chen-fliess-product/how-many-coordinates', concept: 'nonholonomic.chen-fliess-product', pattern: 'count',
  prompt: 'How many Hall coordinates does it need?', difficulty: 3,
  generate: (r) => r.pick([{ m: 2, k: 2 }, { m: 2, k: 3 }, { m: 2, k: 4 }, { m: 3, k: 2 }, { m: 3, k: 3 }]),
  scene: ({ m, k }) => scene2([-6.6, -3.6, 6.6, 3.8],
    txt([-3.6, 3.2], `${m} inputs`, 22, 'accent'), txt([1.2, 3.2], `nilpotent, degree ${k}`, 20),
    txt([0, 2.35], 'S(t) = e^(h_{s}B_{s}) ⋯ e^(h₁B₁)', 18),
    ...ladder(k, -3.8, 1.3, 1.05),
    ...Array.from({ length: m }, (_, j) => slotBox([-2.4 + j * 1.5, 1.3], `g${sb(j + 1)}`, 'accent')).flat(),
    ...Array.from({ length: k - 1 }, (_, j) => slotBox([-2.4, 1.3 - (j + 1) * 1.05], '?', 'given')).flat()),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m, k }) => hallUpTo(m, k),
  reveal: ({ m, k }) => [truthText([3.8, -3.0], `s = ${Array.from({ length: k }, (_, j) => witt(m, j + 1)).join(' + ')} = ${hallUpTo(m, k)}`, 18)],
  hints: ({ m, k }) => [
    [box([-1.65 + (m - 2) * 0.75, 1.3], m * 1.5 + 0.3, 0.8)],
    [note([3.6, 0.25], 'one hⱼ per element', 14)],
    [note([3.6, -0.5], `length 2: ${witt(m, 2)} pairs`, 14)],
    [note([3.6, -1.25], k >= 3 ? `length 3: ${witt(m, 3)}` : 'longer ones vanish', 14)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === m, hint: () => [note([0, -3.15], 'brackets need coordinates too')] },
    { test: (p, { m, k }) => p === m * k && p !== hallUpTo(m, k), hint: () => [note([0, -3.15], 'levels differ in size')] },
  ],
}));

// ═════════════════════════ nonholonomic.fictitious-inputs ═════════════════════════
const BASIS = (m: number) => (m === 2 ? ['g₁', 'g₂', '[g₁, g₂]', '[g₁, [g₁, g₂]]'] : ['g₁', 'g₂', 'g₃', '[g₁, g₂]']);
type FicI = { m: number; perm: number[] };
P.push(defineProbe<FicI, number[]>({
  id: 'nonholonomic.fictitious-inputs/direct-inputs', concept: 'nonholonomic.fictitious-inputs', pattern: 'pick-picture',
  prompt: 'Pick every input you can apply directly.', difficulty: 2,
  generate: (r) => ({ m: r.pick([2, 3]), perm: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ m }) => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([0, 2.8], 'Ṡ = S(B₁v₁ + … + B_{s}v_{s})', 22),
    ...Array.from({ length: m }, (_, j): El2[] => { const x = -4.6 + j * 1.9; return [rect(x - 0.7, -0.6, x + 0.7, 0.9, 'accent', false, 2.5), circ([x, 0.45], 0.22, 'accent', { fill: true }), seg([x, 0.45], [x, -0.35], 'accent', 3), txt([x, -1.05], `u${sb(j + 1)}`, 16, 'accent')]; }).flat(),
    txt([-4.6 + (m - 1) * 0.95, 1.55], `${m} real knobs`, 15, 'fixed'),
    ...BASIS(m).map((b, j) => txt([3.4, 1.6 - j * 0.75], `B${sb(j + 1)} = ${b}`, 16))),
  widget: ({ m, perm }) => ({ k: 'pick', options: perm.map((j) => textCard(`v${sb(j + 1)}`, 28, 'given', BASIS(m)[j]!)) }),
  truth: ({ m, perm }) => perm.map((j, k) => (j < m ? k : -1)).filter((k) => k >= 0),
  reveal: ({ m }) => Array.from({ length: m }, (_, j) => truthText([3.4 - 2.4, 1.6 - j * 0.75], `v${sb(j + 1)} = u${sb(j + 1)}`, 15)),
  hints: ({ m }) => [
    [box([-4.6 + (m - 1) * 0.95, 0.15], m * 1.9 + 0.2, 2.0)],
    [note([-2.6, -1.9], 'a knob per field gᵢ', 15)],
    [box([3.4, 1.6 - ((m - 1) * 0.75) / 2], 3.6, m * 0.75 + 0.1)],
    [note([3.4, -1.9], 'brackets need loops', 15)],
  ],
  misconceptions: [
    { test: (p, { m, perm }) => p.some((k) => perm[k]! >= m), hint: () => [note([0, -2.7], 'no knob turns a bracket')] },
    { test: (p, { m }) => p.length < m, hint: ({ m }) => [note([0, -2.7], `all ${m} gᵢ have knobs`)] },
  ],
}));

type V3I = { s: number; opts: ('loop' | 'rev' | 'cancel' | 'oneway')[]; answer: number };
const LOOPS: Record<V3I['opts'][number], (s: number) => Seg[]> = {
  loop: (s) => (s > 0 ? [{ u1: 1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }, { u1: -1, u2: 0, T: 1 }, { u1: 0, u2: -1, T: 1 }] : [{ u1: 0, u2: 1, T: 1 }, { u1: 1, u2: 0, T: 1 }, { u1: 0, u2: -1, T: 1 }, { u1: -1, u2: 0, T: 1 }]),
  rev: (s) => LOOPS.loop(-s),
  cancel: () => [{ u1: 1, u2: 0, T: 1 }, { u1: -1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }, { u1: 0, u2: -1, T: 1 }],
  oneway: () => [{ u1: 1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }],
};
P.push(defineProbe<V3I, number>({
  id: 'nonholonomic.fictitious-inputs/loop-for-bracket', concept: 'nonholonomic.fictitious-inputs', pattern: 'pick-picture',
  prompt: 'Which real inputs make this v₃?', difficulty: 3,
  generate: (r) => {
    const s = r.sign(); const { options, answer } = shuffled<V3I['opts'][number]>(r, 'loop', ['rev', 'cancel', 'oneway']);
    return { s, opts: options, answer };
  },
  scene: ({ s }) => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([-3.2, 2.7], `v₃ = ${s > 0 ? '+1' : '−1'}`, 28, 'accent'), txt([-3.2, 1.8], 'v₁ = v₂ = 0', 18),
    txt([-3.2, 0.6], 'B₃ = [g₁, g₂]', 18),
    arr([3.0, 0], [3.0, s * 2.2], 'accent', 3.5), pt([3.0, 0], 'given', 7, 'q'), txt([4.6, s * 1.4], 'along [g₁, g₂]', 15, 'accent'),
    txt([-3.2, -1.4], 'real: u₁, u₂', 16, 'fixed')),
  widget: ({ s, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-1.0, -2.5, 4.6, 1.1], ...inputPlot(LOOPS[o](s), 0.2, 0.4, 1, 0.45, 'given', ['u₁', 'u₂'], 1.75))) }),
  truth: ({ answer }) => answer,
  reveal: ({ s }) => [truthText([-3.2, -2.4], s > 0 ? 'u₁, u₂, −u₁, −u₂' : 'u₂, u₁, −u₂, −u₁', 18)],
  hints: ({ s }) => [
    [ring([3.0, s * 1.1], 0.6)],
    [note([3.0, -s * 0.9], 'a loop, not a line', 15)],
    [note([-3.2, -2.3], 'u₁, u₂ net zero', 15)],
    [note([-3.2, -2.9], 'order sets sign', 15)],
  ],
  misconceptions: optMis<V3I>(4, (i, k) => [note([0, -2.9], i.opts[k] === 'rev' ? 'reversed loop flips sign' : i.opts[k] === 'cancel' ? 'back and forth: no area' : 'inputs must return to zero')]),
}));

// ═════════════════════════ nonholonomic.hall-adjoint-expansion ═════════════════════════
type AdI = { h: number };
P.push(defineProbe<AdI, V2>({
  id: 'nonholonomic.hall-adjoint-expansion/second-order', concept: 'nonholonomic.hall-adjoint-expansion', pattern: 'place-point',
  prompt: 'Place the B₃ and B₄ coefficients.', difficulty: 3,
  generate: (r) => ({ h: r.pick([-3, -2, -1, 1, 2, 3]) }),
  scene: ({ h }) => scene2([-5.2, -1.6, 5.2, 7.6],
    ...[-4, -3, -2, -1, 1, 2, 3, 4].map((x) => seg([x, -0.6], [x, 5.0], 'fixed', 0.8, true)),
    ...[1, 2, 3, 4, 5].map((y) => seg([-4.4, y], [4.4, y], 'fixed', 0.8, true)),
    arr([-4.6, 0], [4.7, 0], 'fixed', 1.6), arr([0, -0.8], [0, 5.3], 'fixed', 1.6),
    txt([4.7, -0.45], 'B₃ part', 14, 'fixed'), txt([0.95, 5.3], 'B₄ part', 14, 'fixed'),
    ...[-4, -2, 2, 4].map((x) => txt([x, -0.45], n(x), 12, 'fixed')), ...[2, 4].map((y) => txt([-0.35, y], n(y), 12, 'fixed')),
    txt([0, 7.05], 'e^(−hA) B e^(hA) = B − h[A, B] + h²/2 [A, [A, B]] − …', 15),
    txt([-2.6, 6.2], `Ad_{e^(−h₁B₁)}B₂, h₁ = ${n(h)}`, 17, 'accent'),
    txt([2.9, 6.2], 'B₃ = [B₁, B₂]', 14), txt([2.9, 5.65], 'B₄ = [B₁, B₃]', 14)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ h }) => [-h, (h * h) / 2],
  live: (_i, p) => [txt([-2.6, 5.5], `B₂ ${p[0] < 0 ? '−' : '+'} ${n(Math.abs(p[0]))}B₃ ${p[1] < 0 ? '−' : '+'} ${n(Math.abs(p[1]))}B₄`, 15, 'pred')],
  reveal: ({ h }) => [truthPoint([-h, (h * h) / 2], `(${n(-h)}, ${n((h * h) / 2)})`)],
  hints: ({ h }) => [
    [box([0, 7.05], 9.8, 0.6)],
    [nudge([0, 0.4], [-Math.sign(h) * 2, 0.4], '−h₁')],
    [{ k: 'polyline', pts: [[-4.4, 0], [4.4, 0], [4.4, 5], [-4.4, 5]], closed: true, fill: true, role: 'hint', width: 0, opacity: 0.12 }, note([3.0, 3.0], 'B₄ part ≥ 0', 14)],
    [seg([-h, -0.5], [-h, 5], 'hint', 2.5), note([-h, -1.1], `x = ${n(-h)}`, 13)],
  ],
  misconceptions: [
    { test: (p, { h }) => Math.abs(p[0] - h) < 0.1 && h !== 0, hint: () => [note([0, 3.6], 'the series starts with −h')] },
    { test: (p, { h }) => Math.abs(p[0] + h) < 0.1 && Math.abs(p[1] - h * h) < 0.1, hint: () => [note([0, 3.6], 'keep the ½ in h²/2')] },
    { test: (p, { h }) => Math.abs(p[1] + (h * h) / 2) < 0.1, hint: () => [note([0, 3.6], 'h² is never negative')] },
    { test: (p) => Math.abs(p[1]) < 0.1, hint: () => [note([0, 3.6], 'second-order term reaches B₄')] },
  ],
}));

type PowI = { L: number; d: 1 | 2 };
P.push(defineProbe<PowI, number>({
  id: 'nonholonomic.hall-adjoint-expansion/highest-power', concept: 'nonholonomic.hall-adjoint-expansion', pattern: 'count',
  prompt: 'What is the highest power of h₁?', difficulty: 3,
  generate: (r) => r.pick([{ L: 3, d: 1 }, { L: 4, d: 1 }, { L: 5, d: 1 }, { L: 4, d: 2 }, { L: 5, d: 2 }] as PowI[]),
  scene: ({ L, d }) => {
    const Y = (lv: number) => -2.6 + (lv - 1) * 1.15;
    return scene2([-6.6, -3.4, 6.6, 4.1],
      txt([0, 3.6], 'Ad_{e^(−h₁B₁)}B = Σ (−h₁)ᵏ/k! ad_{B₁}ᵏB', 18),
      ...[1, 2, 3, 4, 5].flatMap((lv): El2[] => [seg([-4.6, Y(lv)], [1.2, Y(lv)], lv >= L ? 'fixed' : 'given', lv >= L ? 1 : 1.8, lv >= L), txt([-5.4, Y(lv)], `length ${lv}`, 13, 'fixed')]),
      { k: 'polyline', pts: [[-4.6, Y(L) - 0.35], [1.2, Y(L) - 0.35], [1.2, Y(5) + 0.4], [-4.6, Y(5) + 0.4]], closed: true, fill: true, role: 'fixed', width: 0, opacity: 0.35 },
      txt([3.0, (Y(L) + Y(5)) / 2], `length ≥ ${L}: 0`, 17),
      pt([-3.2, Y(d)], 'accent', 9), txt([-3.2, Y(d) - 0.45], d === 1 ? 'B = B₂' : 'B = B₃', 14, 'accent'),
      arr([-3.2, Y(d) + 0.12], [-2.4, Y(d + 1) - 0.12], 'accent', 2.5), txt([-1.6, (Y(d) + Y(d + 1)) / 2], 'ad_{B₁}', 15, 'accent'),
      );
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ L, d }) => L - d - 1,
  reveal: ({ L, d }) => [truthText([4.4, -0.6], `h₁${'⁰¹²³⁴⁵⁶'[L - d - 1]} last`, 22)],
  hints: ({ L, d }) => {
    const Y = (lv: number) => -2.6 + (lv - 1) * 1.15;
    return [
      [ring([-3.2, Y(d)], 0.45)],
      [nudge([0.4, Y(d)], [0.4, Y(d + 1)], 'one rung per h₁')],
      [{ k: 'polyline', pts: [[-4.6, Y(1) - 0.35], [1.2, Y(1) - 0.35], [1.2, Y(L) - 0.4], [-4.6, Y(L) - 0.4]], closed: true, fill: true, role: 'hint', width: 0, opacity: 0.15 }, note([4.4, -1.6], 'survives below', 14)],
      [note([-0.5, Y(d)], 'h₁⁰', 15), note([-0.5, Y(d + 1)], 'h₁¹', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { L, d }) => p === L - d, hint: () => [note([0, -3.15], 'that rung is already zero')] },
    { test: (p, { L, d }) => p === L - 1, hint: () => [note([0, -3.15], 'start from B’s own rung')] },
  ],
}));

// ═════════════════════════ nonholonomic.chen-fliess-sussmann ═════════════════════════
type SI = { n: number; k: number };
const HALL_ROWS: string[][] = [['g₁', 'g₂'], ['[g₁, g₂]'], ['[g₁, [g₁, g₂]]', '[g₂, [g₁, g₂]]']];
P.push(defineProbe<SI, number>({
  id: 'nonholonomic.chen-fliess-sussmann/how-many-h', concept: 'nonholonomic.chen-fliess-sussmann', pattern: 'count',
  prompt: 'How many h coordinates does ḣ = Q(h)v need?', difficulty: 3,
  generate: (r) => r.pick([{ n: 3, k: 2 }, { n: 4, k: 3 }, { n: 5, k: 4 }, { n: 6, k: 5 }]),
  scene: ({ n: nq, k }) => scene2([-6.8, -3.8, 6.8, 3.9],
    txt([-3.6, 3.4], 'two inputs', 20, 'accent'), txt([2.0, 3.4], `nilpotent, degree ${k}`, 20),
    txt([-4.6, 2.5], `q ∈ R${'⁰¹²³⁴⁵⁶⁷'[nq]}`, 18), ...Array.from({ length: nq }, (_, j) => rect(-3.3 + j * 0.5, 2.3, -2.9 + j * 0.5, 2.7, 'given', false, 1.5)),
    txt([3.4, 2.5], 'ḣ = Q(h)v, h(0) = 0', 17),
    ...ladder(k, -4.0, 1.4, 1.0),
    ...HALL_ROWS.slice(0, Math.min(2, k)).flatMap((row, j) => row.flatMap((s, c) => slotBox([-2.4 + c * 2.0, 1.4 - j * 1.0], s, 'given', 1.8, 13))),
    ...Array.from({ length: k - 2 }, (_, j) => slotBox([-2.4, 1.4 - (j + 2) * 1.0], '?', 'given', 1.8)).flat()),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k }) => hallUpTo(2, k),
  reveal: ({ k }) => [truthText([3.6, -3.2], `s = ${hallUpTo(2, k)}`, 24)],
  hints: ({ n: nq, k }) => [
    [box([0.2, 1.4 - ((k - 1) * 1.0) / 2], 8.8, k * 1.0 + 0.1)],
    [note([4.2, 1.2], 'one hⱼ per element', 14)],
    [note([4.2, 0.4], `s ≥ n = ${nq}`, 14)],
    [note([4.2, -0.4], k >= 3 ? 'length 3: 2' : 'length 2: 1', 14), ...(k >= 4 ? [note([4.2, -1.1], 'length 4: 3', 14)] : [])],
  ],
  misconceptions: [
    { test: (p, { n: nq, k }) => p === nq && nq !== hallUpTo(2, k), hint: () => [note([0, -3.3], 'Hall list outgrows the state')] },
    { test: (p, { k }) => p === 2 * k, hint: () => [note([0, -3.3], 'levels differ in size')] },
  ],
}));

type MoveI = { j: number; h1: number };
const QCELL = (h1: number): string[][] => [['1', '0', '0', '0'], ['0', '1', '0', '0'], ['0', 'h₁', '1', '0'], ['0', '½h₁²', 'h₁', '1']];
const qGrid = (x0: number, y0: number, j: number | null, h1: number): El2[] => {
  const cw = 1.05, ch = 0.62, out: El2[] = [];
  QCELL(h1).forEach((row, i) => row.forEach((s, c) => out.push(txt([x0 + c * cw, y0 - i * ch], s, 16, c === j ? 'accent' : s === '0' ? 'fixed' : 'given'))));
  out.push(poly([[x0 - 0.4, y0 + 0.35], [x0 - 0.55, y0 + 0.35], [x0 - 0.55, y0 - 3 * ch - 0.35], [x0 - 0.4, y0 - 3 * ch - 0.35]], 'given', 1.8));
  out.push(poly([[x0 + 3 * cw + 0.4, y0 + 0.35], [x0 + 3 * cw + 0.55, y0 + 0.35], [x0 + 3 * cw + 0.55, y0 - 3 * ch - 0.35], [x0 + 3 * cw + 0.4, y0 - 3 * ch - 0.35]], 'given', 1.8));
  if (j !== null) out.push(rect(x0 + j * cw - 0.45, y0 - 3 * ch - 0.32, x0 + j * cw + 0.45, y0 + 0.32, 'accent', false, 2));
  return out;
};
const colRates = (j: number, h1: number) => [j === 0 ? 1 : 0, j === 1 ? 1 : 0, j === 1 ? h1 : j === 2 ? 1 : 0, j === 1 ? (h1 * h1) / 2 : j === 2 ? h1 : j === 3 ? 1 : 0];
P.push(defineProbe<MoveI, number[]>({
  id: 'nonholonomic.chen-fliess-sussmann/which-h-move', concept: 'nonholonomic.chen-fliess-sussmann', pattern: 'pick-picture',
  prompt: 'Pick every h that starts moving.', difficulty: 3,
  generate: (r) => {
    const j = r.pick([0, 1, 1, 2, 2]);
    return { j, h1: j === 0 ? r.pick([0, 1, 1.5]) : r.pick([0, 1, 1.5, -1]) };
  },
  scene: ({ j, h1 }) => scene2([-6.6, -3.5, 6.6, 3.6],
    txt([-3.4, 3.1], 'ḣ = Q(h)v', 22), ...qGrid(-5.0, 1.8, null, h1),
    txt([-0.9, 0.9], '·', 30),
    ...[0, 1, 2, 3].map((k) => txt([0.0, 1.8 - k * 0.62], k === j ? '1' : '0', 16, k === j ? 'accent' : 'fixed')), txt([0.0, 2.65], 'v', 17, 'accent'),
    txt([4.2, 2.1], 'now', 16, 'fixed'),
    seg([3.6, 0], [4.8, 0], 'fixed', 1.2), rect(3.9, Math.min(0, h1), 4.5, Math.max(0, h1), 'given', true, 1.5, 0.5), txt([4.2, h1 < 0 ? 0.4 : -0.45], 'h₁', 14),
    txt([4.2, -1.6], `h₁ = ${n(h1)}`, 18, 'accent')),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3].map((k) => textCard(`h${sb(k + 1)}`, 28)) }),
  truth: ({ j, h1 }) => colRates(j, h1).map((v, k) => (Math.abs(v) > 1e-9 ? k : -1)).filter((k) => k >= 0),
  reveal: ({ j, h1 }) => colRates(j, h1).map((v, k) => truthText([1.4, 1.8 - k * 0.62], `ḣ${sb(k + 1)} = ${n(v)}`, 15)),
  hints: ({ j, h1 }) => [
    [box([0.0, 0.87], 0.7, 2.6)],
    [...qGrid(-5.0, 1.8, j, h1).filter((e) => e.k === 'polyline' && e.role === 'accent').map((e) => ({ ...e, role: 'hint' as Role }))],
    [note([-3.4, -1.0], `column ${j + 1} of Q`, 15)],
    [note([-3.4, -1.7], `put h₁ = ${n(h1)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { j, h1 }) => j >= 1 && h1 !== 0 && p.length === 1, hint: () => [note([0, -2.8], 'Q has h₁ below the diagonal')] },
    { test: (p, { h1 }) => h1 === 0 && p.length > 1, hint: () => [note([0, -2.8], 'at h₁ = 0, Q = I')] },
  ],
}));

// ═════════════════════════ nonholonomic.cfs-degree-three ═════════════════════════
type H3I = { first: 1 | 2; a: number; b: number; s1: number; s2: number; ask: 3 | 4 };
const h3Segs = ({ first, a, b, s1, s2 }: H3I): Seg[] => first === 1 ? [{ u1: s1, u2: 0, T: a }, { u1: 0, u2: s2, T: b }] : [{ u1: 0, u2: s1, T: a }, { u1: s2, u2: 0, T: b }];
const CFS3_EQ = (x: number, y: number, size = 15): El2[] => ['ḣ₁ = v₁', 'ḣ₂ = v₂', 'ḣ₃ = h₁v₂ + v₃', 'ḣ₄ = ½h₁²v₂ + h₁v₃ + v₄'].map((s, k) => txt([x, y - k * 0.6], s, size));
P.push(defineProbe<H3I, number>({
  id: 'nonholonomic.cfs-degree-three/two-pulses', concept: 'nonholonomic.cfs-degree-three', pattern: 'set-value',
  prompt: 'What is h at the end?', difficulty: 3,
  promptFor: ({ ask }) => `What is h${sb(ask)} at the end?`,
  generate: (r) => {
    const first = r() < 0.72 ? 1 : 2, ask = first === 1 && r() < 0.4 ? 4 : 3;
    const a = ask === 4 ? r.pick([1, 2]) : r.pick([0.5, 1, 1.5, 2]), b = r.pick([0.5, 1, 1.5]);
    return { first, a, b, s1: r.sign(), s2: r.sign(), ask } as H3I;
  },
  scene: (i) => {
    const segs = h3Segs(i), S = 1.6;
    return scene2([-6.6, -3.6, 6.6, 3.6],
      ...inputPlot(segs, -5.2, 2.2, S, 0.5, 'accent', ['v₁', 'v₂'], 1.9),
      ...[0, i.a, i.a + i.b].map((t, k) => txt([-5.2 + S * t, -0.25], k === 0 ? '0' : n(t), 12, 'fixed')), txt([-5.2 + S * (i.a + i.b) + 0.6, -0.25], 't', 13, 'fixed'),
      ...CFS3_EQ(2.6, 2.8), txt([2.6, 0.3], 'h(0) = 0, v₃ = v₄ = 0', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.25, start: -5, display: 'slider' }),
  truth: (i) => { const e = last(runCfs(h3Segs(i)).ends); return cl(e[i.ask - 1]!); },
  reveal: (i) => { const e = last(runCfs(h3Segs(i)).ends); return [truthText([2.6, -1.4], `h${sb(i.ask)} = ${n(cl(e[i.ask - 1]!))}`, 24)]; },
  hints: (i) => {
    const segs = h3Segs(i), S = 1.6, { samples } = runCfs(segs, 12), Tt = i.a + i.b;
    const hmax = Math.max(1, ...samples.map((s) => Math.abs(s.h[0]!)));
    return [
      [box([2.6, 2.8 - (i.ask - 1) * 0.6], 4.6, 0.55)],
      [note([2.6, -0.6], 'h₁ grows only under v₁', 14)],
      [note([2.6, -2.2], i.ask === 3 ? 'needs h₁ ≠ 0 while v₂ on' : 'h₁² sign never flips', 14)],
      [seg([-5.2, -1.9], [-5.2 + S * Tt + 0.2, -1.9], 'fixed', 1), txt([-5.65, -1.9], 'h₁', 14, 'hint'),
        poly(samples.map((s): V2 => [-5.2 + S * s.t, -1.9 + (0.8 * s.h[0]!) / hmax]), 'hint', 2.5), note([-5.2 + S * Tt + 0.5, -1.9 + (0.8 * samples[samples.length - 1]!.h[0]!) / hmax], n(samples[samples.length - 1]!.h[0]!), 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.first === 2 && Math.abs(Math.abs(p) - i.a * i.b) < 0.1, hint: () => [note([0, -3.2], 'h₁ was still 0 then')] },
    { test: (p, i) => i.ask === 4 && Math.abs(Math.abs(p) - i.a * i.a * i.b) < 0.1, hint: () => [note([0, -3.2], 'keep the ½ in ½h₁²')] },
    { test: (p, i) => { const e = last(runCfs(h3Segs(i)).ends)[i.ask - 1]!; return Math.abs(e) > 0.1 && Math.abs(p + e) < 0.1; }, hint: () => [note([0, -3.2], 'check the signs of v')] },
  ],
}));

type SkI = { pat: 0 | 1 | 2 | 3; d: number };
const SK_PATS: [number, number][][] = [[[1, 0], [0, 1], [-1, 0], [0, -1]], [[0, 1], [1, 0], [0, -1], [-1, 0]], [[1, 0], [0, 1], [0, -1], [-1, 0]], [[0, 1], [1, 0], [0, 1], [-1, 0]]];
const skSegs = ({ pat, d }: SkI): Seg[] => SK_PATS[pat]!.map(([a, b]) => ({ u1: a * d, u2: b * d, T: 1 }));
const SK_S = 2;
const h3At = (segs: readonly Seg[], t: number): number => {
  let h = [0, 0, 0, 0, 0], left = t;
  for (const s of segs) { const T = Math.min(s.T, left); if (T <= 0) break; h = last(integ((x) => cfs3(x, [s.u1, s.u2, 0, 0, 0]), h, T, 20)); left -= T; }
  return h[2]!;
};
const skTruth = (i: SkI) => Array.from({ length: 33 }, (_, k) => cl(h3At(skSegs(i), (4 * k) / 32)));
P.push(defineProbe<SkI, number[]>({
  id: 'nonholonomic.cfs-degree-three/sketch-h3', concept: 'nonholonomic.cfs-degree-three', pattern: 'sketch-curve',
  prompt: 'Sketch h₃ over the four pulses.', difficulty: 3,
  generate: (r) => ({ pat: r.pick([0, 1, 2, 3] as const), d: r.pick([1, 1.5]) }),
  scene: (i) => scene2([-1.6, -3.1, 9.6, 6.6],
    ...inputPlot(skSegs(i).map((s) => ({ ...s, u1: s.u1 / i.d, u2: s.u2 / i.d })), 0, 5.6, SK_S, 0.45, 'accent', ['v₁', 'v₂'], 1.35),
    txt([-0.6, 6.25], `|v| = ${n(i.d)}`, 13, 'accent'),
    arr([0, 0], [8.5, 0], 'fixed', 1.4), seg([0, -2.7], [0, 2.7], 'fixed', 1.4), txt([8.6, -0.4], 't', 14, 'fixed'), txt([-0.55, 2.6], 'h₃', 16),
    ...[1, 2, 3, 4].flatMap((t): El2[] => [seg([SK_S * t, -0.1], [SK_S * t, 0.1], 'fixed', 1.2), txt([SK_S * t, -0.4], String(t), 12, 'fixed'), seg([SK_S * t, 0.3], [SK_S * t, 6.3], 'fixed', 0.7, true)]),
    ...[-2, 2].flatMap((y): El2[] => [seg([-0.1, y], [0.1, y], 'fixed', 1.2), txt([-0.45, y], n(y), 12, 'fixed')]),
    txt([7.2, 2.4], 'ḣ₃ = h₁v₂', 16), txt([7.2, 1.8], 'h(0) = 0', 14, 'fixed')),
  widget: () => ({ k: 'sketch', from: 0, to: 4 * SK_S, samples: 33, yMin: -2.6, yMax: 2.6 }),
  truth: skTruth,
  judge: (p, i) => { const t = skTruth(i), e = Math.sqrt(p.reduce((s, y, k) => s + (y - t[k]!) ** 2, 0) / p.length); return { ok: e <= 0.32, err: e }; },
  reveal: (i) => [poly(skTruth(i).map((y, k): V2 => [(SK_S * 4 * k) / 32, y]), 'truth', 3)],
  hints: (i) => {
    const segs = skSegs(i), h1 = Array.from({ length: 33 }, (_, k): V2 => { let t = (4 * k) / 32, h = 0; for (const s of segs) { const T = Math.min(s.T, t); if (T <= 0) break; h += s.u1 * T; t -= T; } return [(SK_S * 4 * k) / 32, h]; });
    const act = segs.findIndex((s, k) => s.u2 !== 0 && h1[k * 8]![1] !== 0);
    return [
      [box([7.2, 2.4], 2.4, 0.55)],
      [note([4, -2.0], 'moves only while v₂ ≠ 0', 14)],
      [poly(h1, 'hint', 2, { dash: true }), note([SK_S * 4 + 0.6, h1[32]![1] + 0.3], 'h₁', 14)],
      act >= 0 ? [ring([SK_S * (act + 0.5), 0], 0.5), note([SK_S * (act + 0.5), -1.3], `slope ${n(h1[act * 8]![1] * segs[act]!.u2)}`, 13)] : [note([4, 1.2], 'h₁ = 0 whenever v₂ on', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const t = skTruth(i); return Math.abs(t[32]!) > 0.5 && Math.abs(p[32]!) < 0.3; }, hint: () => [note([4, 2.3], 'the loop leaves h₃ behind')] },
    { test: (p, i) => { const t = skTruth(i); return Math.abs(t[32]!) > 0.5 && p[32]! * t[32]! < 0; }, hint: () => [note([4, 2.3], 'sign of h₁·v₂ decides')] },
  ],
}));

// ═════════════════════════ nonholonomic.cfs-chained-five ═════════════════════════
type C5I = { k: number };
P.push(defineProbe<C5I, number>({
  id: 'nonholonomic.cfs-chained-five/hall-count', concept: 'nonholonomic.cfs-chained-five', pattern: 'count',
  prompt: 'How many Hall elements up to this length?', difficulty: 3,
  promptFor: ({ k }) => `How many Hall elements up to length ${k}?`,
  generate: (r) => ({ k: r.pick([3, 4, 4, 5]) }),
  scene: ({ k }) => scene2([-6.8, -3.8, 6.8, 3.9],
    txt([-3.0, 3.4], 'g₁, g₂: chained form', 18, 'accent'), txt([3.6, 3.4], `lengths ≤ ${k}`, 20),
    ...ladder(k, -4.0, 2.3, 1.05),
    ...HALL_ROWS.flatMap((row, j) => row.flatMap((s, c) => slotBox([-2.0 + c * 2.6, 2.3 - j * 1.05], s, 'given', 2.4, 13))),
    ...Array.from({ length: k - 3 }, (_, j) => slotBox([-2.0, 2.3 - (j + 3) * 1.05], '?', 'given', 2.4)).flat()),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k }) => hallUpTo(2, k),
  reveal: ({ k }) => [truthText([4.4, -3.1], `${Array.from({ length: k }, (_, j) => witt(2, j + 1)).join(' + ')} = ${hallUpTo(2, k)}`, 18)],
  hints: ({ k }) => [
    [box([0.4, 1.25], 9.4, 3.3)],
    [note([4.6, 1.8], '2 + 1 + 2 so far', 14)],
    [note([4.6, 1.0], 'length 4: (2⁴ − 2²)/4', 14)],
    [note([4.6, 0.2], k >= 5 ? 'length 5: (2⁵ − 2)/5' : 'length 4 adds 3', 14)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k + 1 && p !== hallUpTo(2, k), hint: () => [note([0, -3.3], 'Hall list ≠ number of states')] },
    { test: (p, { k }) => p === 2 * k, hint: () => [note([0, -3.3], 'deeper rows hold more')] },
  ],
}));

const CH5 = { g1: vf([0, 1, []], [2, 1, [0, 1]], [3, 1, [0, 0, 1]], [4, 1, [0, 0, 0, 1]]), g2: vf([1, 1, []]) };
const evalTree = (t: Tree, gs: VF[]): VF => (typeof t === 'number' ? gs[t - 1]! : vBr(evalTree(t[0], gs), evalTree(t[1], gs)));
const C5_TREES: Tree[] = [[1, 2], [1, [1, 2]], [2, [1, 2]], [1, [1, [1, 2]]], [2, [1, [1, 2]]], [2, [2, [1, 2]]]];
const C5_ZERO = C5_TREES.map((t) => vZero(evalTree(t, [CH5.g1, CH5.g2])));
type VanI = { cards: number[] };
P.push(defineProbe<VanI, number[]>({
  id: 'nonholonomic.cfs-chained-five/vanishing-elements', concept: 'nonholonomic.cfs-chained-five', pattern: 'pick-picture',
  prompt: 'Pick every bracket that vanishes here.', difficulty: 4,
  generate: (r) => {
    for (let k = 0; k < 30; k++) { const cards = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 4); const z = cards.filter((c) => C5_ZERO[c]).length; if (z >= 1 && z <= 3) return { cards }; }
    return { cards: [0, 2, 3, 4] };
  },
  scene: () => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([-3.2, 2.9], 'q̇₁ = u₁, q̇₂ = u₂', 16), txt([-3.2, 2.3], 'q̇₃ = q₂u₁, q̇₄ = q₃u₁', 16), txt([-3.2, 1.7], 'q̇₅ = q₄u₁', 16),
    txt([2.6, 2.6], 'g₁ = ∂₁ + q₂∂₃ + q₃∂₄ + q₄∂₅', 16, 'accent'), txt([2.6, 1.9], 'g₂ = ∂₂', 18, 'accent'),
    txt([0, 0.6], '[f, g] = (∂g/∂q)f − (∂f/∂q)g', 15, 'fixed')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(tStr(C5_TREES[c]!), 16)) }),
  truth: ({ cards }) => cards.map((c, k) => (C5_ZERO[c] ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.5], '[g₁, g₂] = −∂₃', 16), truthText([0, -2.2], '[g₁, [g₁, g₂]] = ∂₄', 16), truthText([0, -2.9], 'with two g₂: 0', 16)],
  hints: () => [
    [box([2.6, 1.9], 2.2, 0.6)],
    [note([2.6, 1.25], 'g₂ is constant', 14)],
    [note([-3.0, -0.4], '[g₁, g₂] = −∂₃', 15)],
    [note([2.8, -0.4], '[g₂, −∂₃] = ?', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => [0, 1, 3].includes(cards[k]!)), hint: () => [note([0, -2.9], 'ad_{g₁} climbs the chain')] },
    { test: (p, { cards }) => cards.some((c, k) => C5_ZERO[c] && !p.includes(k)), hint: () => [note([0, -2.9], 'a second g₂ kills it')] },
  ],
}));

// ═════════════════════════ nonholonomic.piecewise-constant-steering ═════════════════════════
type DurI = { eps: number };
P.push(defineProbe<DurI, number>({
  id: 'nonholonomic.piecewise-constant-steering/segment-length', concept: 'nonholonomic.piecewise-constant-steering', pattern: 'set-value',
  prompt: 'How long is each of the four segments?', difficulty: 3,
  generate: (r) => ({ eps: r.pick([0.25, 0.36, 0.49, 0.64, 0.81, 1.44, 1.69, 2.25]) }),
  scene: ({ eps }) => scene2([-6.6, -3.4, 6.6, 3.8],
    ...inputPlot([{ u1: 1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }, { u1: -1, u2: 0, T: 1 }, { u1: 0, u2: -1, T: 1 }], -5.6, 2.6, 0.9, 0.45, 'accent', ['u₁', 'u₂'], 1.6),
    ...[0, 1, 2, 3].map((k) => txt([-5.6 + 0.9 * (k + 0.5), 0.15], 'T', 13, 'fixed')),
    txt([-3.8, -1.2], 'ẋ = u₁, ẏ = u₂', 15), txt([-3.8, -1.8], 'ż = x u₂', 15), txt([-3.8, -2.6], `goal: ε = ${n(eps)}`, 18, 'accent'),
    seg([0.6, -2.6], [5.0, -2.6], 'fixed', 1.2), seg([0.6, -2.6], [0.6, 1.8], 'fixed', 1.2), txt([5.1, -2.9], 'x', 13, 'fixed'), txt([0.35, 1.8], 'y', 13, 'fixed'),
    seg([5.8, -2.6], [5.8, 3.0], 'fixed', 1.2), seg([5.6, -2.6 + 2 * eps], [6.3, -2.6 + 2 * eps], 'accent', 3), txt([5.9, 3.3], 'z', 14, 'fixed'), txt([6.25, -2.6 + 2 * eps + 0.35], 'ε', 15, 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 0, display: 'slider' }),
  tolerance: 0.03,
  truth: ({ eps }) => cl(Math.sqrt(eps)),
  live: (_i, p) => [poly([[0.6, -2.6], [0.6 + 2 * p, -2.6], [0.6 + 2 * p, -2.6 + 2 * p], [0.6, -2.6 + 2 * p]], 'pred', 2.5, { closed: true })],
  reveal: ({ eps }) => [poly([[0.6, -2.6], [0.6 + 2 * Math.sqrt(eps), -2.6], [0.6 + 2 * Math.sqrt(eps), -2.6 + 2 * Math.sqrt(eps)], [0.6, -2.6 + 2 * Math.sqrt(eps)]], 'truth', 2.5, { closed: true }), truthText([3.0, 2.6], `T = √ε = ${n(Math.sqrt(eps))}`, 18)],
  hints: ({ eps }) => [
    [ring([5.95, -2.6 + 2 * eps], 0.4)],
    [note([2.8, 2.9], 'lift = loop area', 15)],
    [note([2.8, 2.2], 'area = T × T', 15)],
    [note([2.8, 1.5], `T² = ${n(eps)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { eps }) => Math.abs(p - eps) < 0.03 && Math.abs(eps - Math.sqrt(eps)) > 0.05, hint: () => [note([2.8, -0.5], 'lift grows like T²')] },
    { test: (p, { eps }) => Math.abs(p - eps / 4) < 0.03, hint: () => [note([2.8, -0.5], 'area is one T × T')] },
  ],
}));

type CycI = { order: 1 | 2; d: number; opts: ('ok' | 'h12' | 'zero' | 'h12only')[]; answer: number };
const cycSegs = ({ order, d }: { order: 1 | 2; d: number }): Seg[] => (order === 1
  ? [{ u1: 1, u2: 0, T: d }, { u1: 0, u2: 1, T: d }, { u1: -1, u2: 0, T: d }, { u1: 0, u2: -1, T: d }]
  : [{ u1: 0, u2: 1, T: d }, { u1: 1, u2: 0, T: d }, { u1: 0, u2: -1, T: d }, { u1: -1, u2: 0, T: d }]);
const barsCard = (h: readonly number[]): Scene2 => scene2([-0.4, -2.0, 4.0, 2.4],
  seg([-0.1, 0], [3.7, 0], 'fixed', 1.2),
  ...h.flatMap((v, k): El2[] => [Math.abs(v) < 1e-6 ? seg([0.35 + k * 1.2, 0], [1.05 + k * 1.2, 0], 'given', 4) : rect(0.35 + k * 1.2, Math.min(0, v), 1.05 + k * 1.2, Math.max(0, v), 'given', true, 1.5, 0.75), txt([0.7 + k * 1.2, v >= 0 ? -0.4 : 0.4], `h${sb(k + 1)}`, 14)]));
P.push(defineProbe<CycI, number>({
  id: 'nonholonomic.piecewise-constant-steering/after-cycle', concept: 'nonholonomic.piecewise-constant-steering', pattern: 'pick-picture',
  prompt: 'Which bars show h after the cycle?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<CycI['opts'][number]>(r, 'ok', ['h12', 'zero', 'h12only']); return { order: r.pick([1, 2] as const), d: r.pick([1, 1.2]), opts: options, answer }; },
  scene: (i) => scene2([-6.6, -3.2, 6.6, 3.6],
    ...inputPlot(cycSegs(i), -5.4, 2.4, 1.0 / i.d, 0.45, 'accent', ['v₁', 'v₂'], 1.6),
    txt([2.8, 2.8], 'ḣ₁ = v₁', 16), txt([2.8, 2.2], 'ḣ₂ = v₂', 16), txt([2.8, 1.6], 'ḣ₃ = h₁v₂ + v₃', 16),
    txt([2.8, 0.6], 'h(0) = 0', 15, 'fixed'), txt([-3.4, -1.0], 'four legs, |v| = 1', 15, 'fixed')),
  widget: (i) => {
    const e = last(runCfs(cycSegs(i)).ends), h3 = e[2]!;
    const pic = { ok: [0, 0, h3], h12: [i.d, i.d, h3], zero: [0, 0, 0], h12only: [i.d, i.d, 0] };
    return { k: 'choice', options: i.opts.map((o) => barsCard(pic[o])) };
  },
  truth: ({ answer }) => answer,
  reveal: (i) => { const e = last(runCfs(cycSegs(i)).ends); return [truthText([0, -2.4], `h = (0, 0, ${n(e[2]!)})`, 20)]; },
  hints: (i) => [
    [box([-3.4, 1.6], 5.2, 2.6)],
    [note([2.8, -0.3], 'h₁ = ∫v₁, h₂ = ∫v₂', 14)],
    [note([2.8, -1.0], 'net ∫v₁ = net ∫v₂ = 0', 14)],
    [note([2.8, -1.7], i.order === 1 ? 'leg 2: h₁ ≠ 0, v₂ on' : 'leg 3: h₁ ≠ 0, v₂ on', 14)],
  ],
  misconceptions: optMis<CycI>(4, (i, k) => [note([0, -2.9], i.opts[k] === 'zero' ? 'a loop leaves h₃' : i.opts[k] === 'h12' || i.opts[k] === 'h12only' ? 'each input returns to zero' : 'check h₃')]),
}));

// ═════════════════════════ nonholonomic.bch-vector-fields ═════════════════════════
type BchI = { a: number; b: number };
P.push(defineProbe<BchI, number>({
  id: 'nonholonomic.bch-vector-fields/eps-squared', concept: 'nonholonomic.bch-vector-fields', pattern: 'set-value',
  prompt: 'What multiplies ε²[g₁, g₂] in the exponent?', difficulty: 3,
  generate: (r) => { for (let k = 0; k < 40; k++) { const a = r.pick([-3, -2, -1, 1, 2, 3]), b = r.pick([-3, -2, -1, 1, 2, 3]); if (Math.abs(a * b) <= 9 && Math.abs(a * b) >= 1) return { a, b }; } return { a: 2, b: 1 }; },
  scene: ({ a, b }) => scene2([-6.8, -3.6, 6.8, 4.0],
    seg([-6.0, 0], [-0.4, 0], 'fixed', 1), seg([-3.2, -3.2], [-3.2, 3.2], 'fixed', 1),
    arr([-3.2, 0], [-3.2 + 0.85 * a, 0], 'accent', 3), arr([-3.2 + 0.85 * a, 0], [-3.2 + 0.85 * a, 0.85 * b], 'accent', 3),
    txt([-3.2 + 0.425 * a, -0.45 * Math.sign(b)], `εa g₁`, 14, 'accent'), txt([-3.2 + 0.85 * a + 0.75 * Math.sign(a), 0.425 * b], `εb g₂`, 14, 'accent'),
    seg([-3.2, 0], [-3.2 + 0.85 * a, 0.85 * b], 'given', 1.8, true), pt([-3.2, 0], 'given', 6),
    txt([3.2, 3.3], `a = ${n(a)}, b = ${n(b)}`, 20, 'accent'),
    txt([3.2, 2.3], 'e^(εag₁)e^(εbg₂) = e^Z', 17),
    txt([3.2, 1.5], 'Z = ε(ag₁ + bg₂) + ε²(?)[g₁, g₂] + …', 14),
    txt([3.2, 0.3], 'e^X e^Y = e^(X + Y + ½[X, Y] + …)', 17, 'fixed')),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ a, b }) => (a * b) / 2,
  reveal: ({ a, b }) => [poly([[-3.2, 0], [-3.2 + 0.85 * a, 0], [-3.2 + 0.85 * a, 0.85 * b]], 'truth', 0, { closed: true, fill: true, opacity: 0.3 }), truthText([3.2, -1.2], `ab/2 = ${n((a * b) / 2)}`, 22)],
  hints: ({ a, b }) => [
    [box([3.2, 0.3], 4.6, 0.6)],
    [note([3.2, -0.5], 'X = εa g₁, Y = εb g₂', 14)],
    [note([3.2, -1.3], '½[X, Y] = ½ε²ab[g₁, g₂]', 14)],
    [poly([[-3.2, 0], [-3.2 + 0.85 * a, 0], [-3.2 + 0.85 * a, 0.85 * b]], 'hint', 2, { closed: true, fill: true, opacity: 0.25 }), note([-3.2 - 1.4 * Math.sign(a), 0.425 * b], 'signed area', 14)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => Math.abs(p - a * b) < 0.1, hint: () => [note([3.2, -2.6], 'keep the ½')] },
    { test: (p, { a, b }) => Math.abs(p + (a * b) / 2) < 0.1, hint: () => [note([3.2, -2.6], '½[X, Y]: X comes first')] },
  ],
}));

type BtI = { L: 2 | 3 | 4 };
const BCH_TILES: { s: string; lv: number }[] = [{ s: 'g₁', lv: 1 }, { s: 'g₂', lv: 1 }, { s: '½[g₁, g₂]', lv: 2 }, { s: '1/12[g₁, [g₁, g₂]]', lv: 3 }, { s: '−1/12[g₂, [g₁, g₂]]', lv: 3 }, { s: '…', lv: 4 }];
const bchTileX = (k: number) => [-5.6, -4.4, -2.6, 0.4, 3.9, 6.0][k]!;
P.push(defineProbe<BtI, number>({
  id: 'nonholonomic.bch-vector-fields/term-count', concept: 'nonholonomic.bch-vector-fields', pattern: 'count',
  prompt: 'How many terms does the exponent keep?', difficulty: 2,
  generate: (r) => ({ L: r.pick([2, 3, 4] as const) }),
  scene: ({ L }) => scene2([-6.8, -3.2, 6.8, 3.4],
    txt([0, 2.8], 'e^(g₁)e^(g₂) = e^Z', 22),
    ...BCH_TILES.flatMap((t, k): El2[] => [txt([bchTileX(k), 1.3], t.s, 15), txt([bchTileX(k), 0.6], t.lv < 4 ? `length ${t.lv}` : '', 11, 'fixed')]),
    ...[0, 1, 2, 3, 4].slice(0, 4).map((k) => txt([(bchTileX(k) + bchTileX(k + 1)) / 2, 1.3], '+', 15, 'fixed')),
    txt([0, -1.0], L === 2 ? '[g₁, g₂] = 0' : L === 3 ? 'double brackets = 0' : 'triple brackets = 0', 22, 'accent')),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ L }) => BCH_TILES.filter((t) => t.lv < L).length,
  reveal: ({ L }) => BCH_TILES.filter((t) => t.lv < L).map((t, k) => truthText([bchTileX(k), 2.0], '✓', 18)),
  hints: ({ L }) => [
    [box([0, -1.0], 5.6, 0.7)],
    [note([0, -1.8], `length ≥ ${L} vanishes`, 15)],
    [seg([(bchTileX(BCH_TILES.findIndex((t) => t.lv >= L) - 1) + bchTileX(BCH_TILES.findIndex((t) => t.lv >= L))) / 2 + 0.2, 0.2], [(bchTileX(BCH_TILES.findIndex((t) => t.lv >= L) - 1) + bchTileX(BCH_TILES.findIndex((t) => t.lv >= L))) / 2 + 0.2, 2.0], 'hint', 3)],
    [note([bchTileX(0) + 0.6, -0.1], '2 at length 1', 13)],
  ],
  misconceptions: [
    { test: (p) => p >= 6, hint: () => [note([0, -2.6], 'drop terms that vanish')] },
    { test: (p, { L }) => p === L && p !== BCH_TILES.filter((t) => t.lv < L).length, hint: () => [note([0, -2.6], 'count terms, not lengths')] },
  ],
}));

// ═════════════════════════ nonholonomic.loop-hall-coordinates ═════════════════════════
type ScI = { s1: number; c: number };
P.push(defineProbe<ScI, number>({
  id: 'nonholonomic.loop-hall-coordinates/area-scaling', concept: 'nonholonomic.loop-hall-coordinates', pattern: 'set-value',
  prompt: 'How big is h₃ for the bigger loop?', difficulty: 2,
  promptFor: ({ c }) => (c < 1 ? 'How big is h₃ for the smaller loop?' : 'How big is h₃ for the bigger loop?'),
  generate: (r) => r.pick([{ s1: 1, c: 2 }, { s1: 1, c: 1.5 }, { s1: 0.5, c: 3 }, { s1: 0.5, c: 2 }, { s1: 1, c: 0.5 }, { s1: 0.5, c: 4 }]),
  scene: ({ s1, c }) => {
    const K = 1.4, s2 = s1 * c, h1 = s1 * s1;
    return scene2([-6.6, -3.4, 6.6, 3.8],
      poly([[-5.6, -2.4], [-5.6 + K * s1, -2.4], [-5.6 + K * s1, -2.4 + K * s1], [-5.6, -2.4 + K * s1]], 'accent', 2.5, { closed: true }),
      txt([-5.6 + (K * s1) / 2, -2.85], `side ${n(s1)}`, 13, 'accent'),
      poly([[-2.8, -2.4], [-2.8 + K * s2, -2.4], [-2.8 + K * s2, -2.4 + K * s2], [-2.8, -2.4 + K * s2]], 'given', 2.5, { closed: true }),
      txt([-2.8 + (K * s2) / 2, -2.85], `side ${n(s2)}`, 13),
      seg([2.2, -2.4], [6.0, -2.4], 'fixed', 1.2),
      rect(2.6, -2.4, 3.5, -2.4 + 1.2 * h1, 'accent', true, 1.5, 0.7), txt([3.05, -2.4 + 1.2 * h1 + 0.35], `h₃ = ${n(h1)}`, 14, 'accent'),
      rect(4.6, -2.4, 5.5, -2.4 + 0.05, 'given', false, 1.5), txt([5.05, -2.85], '?', 16),
      txt([0, 3.3], 'u₁, u₂, −u₁, −u₂', 17), txt([0, 2.6], 'h = (0, 0, h₃, …)', 15, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ s1, c }) => cl((s1 * c) ** 2),
  live: (_i, p) => [rect(4.6, -2.4, 5.5, -2.4 + 1.2 * p, 'pred', true, 1.5, 0.5)],
  reveal: ({ s1, c }) => [rect(4.6, -2.4, 5.5, -2.4 + 1.2 * (s1 * c) ** 2, 'truth', false, 2.5), truthText([5.05, -2.4 + 1.2 * (s1 * c) ** 2 + 0.35], n((s1 * c) ** 2), 15)],
  hints: ({ s1, c }) => {
    const K = 1.4, s2 = s1 * c, tiles: El2[] = [];
    if (c >= 1 && Number.isInteger(c)) for (let i = 0; i < c; i++) for (let j = 0; j < c; j++) tiles.push(rect(-2.8 + K * s1 * i, -2.4 + K * s1 * j, -2.8 + K * s1 * (i + 1), -2.4 + K * s1 * (j + 1), 'hint', false, 1.2));
    return [
      [ring([-2.8 + (K * s2) / 2, -2.4 + (K * s2) / 2], Math.max(0.4, (K * s2) / 1.6))],
      [note([0.5, 1.6], `side × ${n(c)}`, 15)],
      [note([0.5, 0.9], 'h₃ ∝ loop area', 15)],
      tiles.length ? tiles : [note([0.5, 0.2], `area × ${n(c)} × ${n(c)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { s1, c }) => Math.abs(p - s1 * s1 * c) < 0.1 && c !== 1, hint: () => [note([0.5, -0.6], 'area grows as side²')] },
    { test: (p, { s1 }) => Math.abs(p - s1 * s1) < 0.1, hint: () => [note([0.5, -0.6], 'a new loop size')] },
  ],
}));

type LkI = { kind: 'sq1' | 'sq2' | 'sqX' | 'sqY'; d: number; a: number };
const lkSegs = ({ kind, d, a }: LkI): Seg[] => {
  const sq = cycSegs({ order: kind === 'sq2' ? 2 : 1, d });
  return kind === 'sqX' ? [...sq, { u1: 1, u2: 0, T: a }] : kind === 'sqY' ? [...sq, { u1: 0, u2: 1, T: a }] : sq;
};
const lkH = (i: LkI) => last(runCfs(lkSegs(i)).ends);
P.push(defineProbe<LkI, number[]>({
  id: 'nonholonomic.loop-hall-coordinates/which-coordinates', concept: 'nonholonomic.loop-hall-coordinates', pattern: 'pick-picture',
  prompt: 'Pick every h that ends non-zero.', difficulty: 4,
  generate: (r) => ({ kind: r.pick(['sq1', 'sq2', 'sqX', 'sqY'] as const), d: r.pick([1, 1.5]), a: r.pick([1, 1.5]) }),
  scene: (i) => {
    const { ends } = runCfs(lkSegs(i)), K = 1.3, O: V2 = [-4.2, -1.6];
    const pts = ends.map((h): V2 => [O[0] + K * h[0]!, O[1] + K * h[1]!]);
    return scene2([-6.6, -3.4, 6.6, 3.8],
      seg([O[0] - 0.6, O[1]], [O[0] + 4.4, O[1]], 'fixed', 1.2), seg([O[0], O[1] - 0.6], [O[0], O[1] + 4.6], 'fixed', 1.2), txt([O[0] + 4.5, O[1] - 0.35], 'h₁', 14, 'fixed'), txt([O[0] - 0.35, O[1] + 4.6], 'h₂', 14, 'fixed'),
      ...pts.slice(1).map((p, k) => arr(pts[k]!, p, 'accent', 2.8)), pt(pts[0]!, 'given', 7), txt([pts[0]![0] - 0.6, pts[0]![1] - 0.4], 'start', 13),
      ...CFS3_EQ(3.2, 3.0, 15), txt([3.2, 0.6], 'h(0) = 0, real v₁, v₂', 13, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: ['along g₁', 'along g₂', '[g₁, g₂]', '[g₁, [g₁, g₂]]'].map((s, k) => textCard(`h${sb(k + 1)}`, 26, 'given', s)) }),
  truth: (i) => lkH(i).slice(0, 4).map((v, k) => (Math.abs(v) > 1e-6 ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => [truthText([3.2, -0.6], `h = (${lkH(i).slice(0, 4).map((v) => n(v, 2)).join(', ')}, …)`, 15)],
  hints: (i) => {
    const e = lkH(i), K = 1.3, O: V2 = [-4.2, -1.6];
    return [
      [ring(O, 0.4), ring([O[0] + K * e[0]!, O[1] + K * e[1]!], 0.55)],
      [note([-1.6, 3.2], 'enclosed area → h₃', 14)],
      [box([3.2, 1.2], 5.0, 0.55)],
      [note([3.2, -1.4], 'v₂ acts while h₁ ≠ 0', 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p.includes(2) && !p.includes(3), hint: () => [note([0, -2.9], 'h₄ leaks: ½h₁²v₂ ≠ 0')] },
    { test: (p, i) => (i.kind === 'sq1' || i.kind === 'sq2') && (p.includes(0) || p.includes(1)), hint: () => [note([0, -2.9], 'the square closes up')] },
    { test: (p) => !p.includes(2), hint: () => [note([0, -2.9], 'a loop leaves h₃')] },
  ],
}));

// ═════════════════════════ fingers on objects (planar pictures) ═════════════════════════
/** A finger from base to tip with n links bulging sideways by `bend`. */
function fingerPts(base: V2, tip: V2, nl: number, bend = 0.8): V2[] {
  const m: V2 = [(base[0] + tip[0]) / 2, (base[1] + tip[1]) / 2], dx = tip[0] - base[0], dy = tip[1] - base[1], L = Math.hypot(dx, dy) || 1;
  const ctrl: V2 = [m[0] - (dy / L) * bend * 2, m[1] + (dx / L) * bend * 2];
  return Array.from({ length: nl + 1 }, (_, k) => { const s = k / nl; return [(1 - s) ** 2 * base[0] + 2 * s * (1 - s) * ctrl[0] + s * s * tip[0], (1 - s) ** 2 * base[1] + 2 * s * (1 - s) * ctrl[1] + s * s * tip[1]] as V2; });
}
/** Rank of the fingertip position Jacobian for a chain through these joint points. */
function tipRank(pts: readonly V2[]): number {
  const L = pts.slice(1).map((p, k) => Math.hypot(p[0] - pts[k]![0], p[1] - pts[k]![1]));
  const abs = pts.slice(1).map((p, k) => Math.atan2(p[1] - pts[k]![1], p[0] - pts[k]![0]));
  const q = abs.map((a, k) => (k === 0 ? a : a - abs[k - 1]!));
  void planarFK;
  return rank(planarJacobian(L, q), 1e-6);
}
const fingerEls = (pts: readonly V2[], role: Role = 'given', ex: { dash?: boolean; opacity?: number } = {}): El2[] => [
  { k: 'arm', pts, role, width: 5, ...ex } as El2, circ(last(pts), 0.22, role, { fill: true, ...(ex.opacity ? { opacity: ex.opacity } : {}) }),
];
const block = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', dash = false): El2 => ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill: !dash, role, width: 2, opacity: dash ? 1 : 0.18, ...(dash ? { dash } : {}) });

// ═════════════════════════ nonholonomic.finger-repositioning-problem ═════════════════════════
type RollI = { r: number; d: number; s: number };
const rollC = ({ r }: RollI): V2 => [r, 0];
const rollTruthAng = ({ r, d, s }: RollI) => PI - (s * d) / r;
P.push(defineProbe<RollI, V2>({
  id: 'nonholonomic.finger-repositioning-problem/roll-down-face', concept: 'nonholonomic.finger-repositioning-problem', pattern: 'place-point',
  prompt: 'Which fingertip point touches at the end?', difficulty: 3,
  generate: (r) => { const rr = r.pick([1.2, 1.6]); return { r: rr, d: r.pick([0.8, 1.2, 1.6, 2.0]), s: r.pick([-1, -1, 1]) }; },
  scene: (i) => {
    const c = rollC(i);
    return scene2([-3.4, -3.6, 5.6, 3.6],
      block(-3.0, -3.3, 0, 3.3), seg([0, -3.3], [0, 3.3], 'given', 2.5), txt([-1.5, 2.9], 'object', 14, 'fixed'),
      circ(c, i.r, 'given', { width: 2.5 }),
      ...Array.from({ length: 24 }, (_, k) => { const a = (k * PI) / 12; return seg(addP(c, mulP(u2(a), i.r * 0.9)), addP(c, mulP(u2(a), i.r)), 'fixed', 1.2); }),
      { k: 'arm', pts: [c, [c[0] + 2.6, c[1] + 1.4], [c[0] + 3.4, c[1] + 3.2]], role: 'given', width: 5, base: false } as El2,
      pt([0, 0], 'given', 7, 'contact'), arr([0.0, 0], [0.0, i.s * i.d], 'accent', 3), pt([0, i.s * i.d], 'accent', 6),
      txt([-0.7, (i.s * i.d) / 2], `d = ${n(i.d)}`, 14, 'accent'), txt([c[0], c[1] - i.r - 0.4], `r = ${n(i.r)}`, 13, 'fixed'),
      txt([3.9, -2.6], 'roll, no slip', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'point', start: [rollC(i)[0] + i.r + 1.4, -2.0], snap: 0.05 }),
  truth: (i) => { const c = rollC(i), a = rollTruthAng(i); return [cl(c[0] + i.r * Math.cos(a)), cl(c[1] + i.r * Math.sin(a))]; },
  tolerance: 0.25,
  live: (i, p) => {
    const c = rollC(i), a = Math.atan2(p[1] - c[1], p[0] - c[0]), a1 = a < 0 ? a + 2 * PI : a;
    return [arcEl(c, i.r + 0.12, Math.min(PI, a1), Math.max(PI, a1), 'pred'), txt(addP(c, mulP(u2(a1), i.r + 0.55)), `arc ${n(i.r * Math.abs(a1 - PI), 1)}`, 13, 'pred')];
  },
  reveal: (i) => { const c = rollC(i), a = rollTruthAng(i); return [truthPoint(addP(c, mulP(u2(a), i.r)), 'touches'), arcEl(c, i.r + 0.12, Math.min(PI, a), Math.max(PI, a), 'truth')]; },
  hints: (i) => {
    const c = rollC(i), a = rollTruthAng(i);
    return [
      [ring([0, 0], 0.4)],
      [nudge(addP(c, mulP(u2(PI - i.s * 0.25), i.r + 0.35)), addP(c, mulP(u2(PI - i.s * 0.75), i.r + 0.35)), i.s < 0 ? 'down' : 'up')],
      [arcEl(c, i.r + 0.3, a - 0.35, a + 0.35, 'hint', true)],
      [note([3.9, -1.9], `arc on tip = ${n(i.d)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.hypot(p[0], p[1]) < 0.3, hint: () => [note([3.9, 2.7], 'rolling moves both contacts')] },
    { test: (p, i) => { const c = rollC(i), a = PI + (i.s * i.d) / i.r; return Math.hypot(p[0] - c[0] - i.r * Math.cos(a), p[1] - c[1] - i.r * Math.sin(a)) < 0.3; }, hint: () => [note([3.9, 2.7], 'the point ahead touches next')] },
  ],
}));

type MoveK = 'roll' | 'slide' | 'lift' | 'spin';
type WmI = { ask: 'roll' | 'slide' | 'lift'; opts: MoveK[]; answer: number };
const moveCard = (k: MoveK): Scene2 => {
  const R = 0.9, D = 1.1, c0: V2 = [R, 0.6];
  const c1: V2 = k === 'roll' || k === 'slide' ? [R, 0.6 - D] : k === 'lift' ? [R + 0.7, 0.6] : c0;
  const m1 = k === 'roll' ? PI - D / R : k === 'spin' ? PI - 1.1 : PI;
  return scene2([-1.4, -1.9, 3.4, 2.0],
    block(-1.2, -1.8, 0, 1.9), seg([0, -1.8], [0, 1.9], 'given', 2),
    circ(c0, R, 'fixed', { dash: true, width: 1.5 }), pt(addP(c0, mulP(u2(PI), R)), 'fixed', 5),
    circ(c1, R, 'given', { width: 2.5 }), pt(addP(c1, mulP(u2(m1), R)), 'accent', 7),
    seg([-0.25, 0.6], [0, 0.6], 'accent', 3));
};
P.push(defineProbe<WmI, number>({
  id: 'nonholonomic.finger-repositioning-problem/which-move', concept: 'nonholonomic.finger-repositioning-problem', pattern: 'pick-picture',
  prompt: 'Which move rolls the fingertip?', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'roll' ? 'Which move rolls the fingertip?' : ask === 'slide' ? 'Which move slides the fingertip?' : 'Which move lifts the fingertip off?'),
  generate: (r) => {
    const ask = r.pick(['roll', 'roll', 'slide', 'lift'] as const), others = (['roll', 'slide', 'lift', 'spin'] as MoveK[]).filter((k) => k !== ask);
    const { options, answer } = shuffled<MoveK>(r, ask, others); return { ask, opts: options, answer };
  },
  scene: () => scene2([-3.6, -3.2, 5.6, 3.2],
    block(-3.2, -3.0, 0, 3.0), seg([0, -3.0], [0, 3.0], 'given', 2.5),
    circ([1.4, 0.6], 1.4, 'given', { width: 2.5 }), { k: 'arm', pts: [[1.4, 0.6], [3.6, 1.8], [4.6, 3.0]], role: 'given', width: 5, base: false } as El2,
    pt([0, 0.6], 'accent', 7), seg([-0.35, 0.6], [0, 0.6], 'accent', 3),
    txt([-1.6, 0.6], 'object mark', 14, 'accent'), txt([3.6, -0.6], 'finger mark', 14, 'accent'), arr([2.9, -0.45], [0.25, 0.45], 'fixed', 1.5),
    txt([3.9, -2.8], 'dashed: before', 14, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(moveCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ ask }) => [truthText([-1.6, 2.3], ask === 'roll' ? 'equal arcs roll' : ask === 'slide' ? 'same finger point' : 'a gap opens', 18)],
  hints: ({ ask }) => [
    [ring([0, 0.6], 0.45)],
    [note([3.9, -1.2], ask === 'lift' ? 'look for a gap' : 'contact kept', 15)],
    [note([3.9, -1.75], ask === 'roll' ? 'new finger point' : ask === 'slide' ? 'old finger point' : 'no touching', 15)],
    [note([3.9, -2.3], ask === 'roll' ? 'marks part equally' : ask === 'slide' ? 'finger mark stays' : 'disc moved away', 14)],
  ],
  misconceptions: optMis<WmI>(4, (i, k) => [note([-1.6, -2.3], i.opts[k] === 'spin' ? 'spinning in place slips' : i.opts[k] === 'slide' ? 'same finger point: slipping' : i.opts[k] === 'lift' ? 'contact is broken there' : 'that one rolls')]),
}));

// ═════════════════════════ nonholonomic.grasp-as-control-system ═════════════════════════
type KcI = { ns: number[]; ys: number[] };
const kcFingers = ({ ns, ys }: KcI): V2[][] => ns.map((nl, f) => fingerPts(f === 0 ? [-4.6, -3.0] : [4.6, -3.0], f === 0 ? [-1.2, ys[f]!] : [1.2, ys[f]!], nl, f === 0 ? 0.7 : -0.7));
P.push(defineProbe<KcI, number>({
  id: 'nonholonomic.grasp-as-control-system/k-columns', concept: 'nonholonomic.grasp-as-control-system', pattern: 'count',
  prompt: 'How many columns does K have?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 40; k++) {
      const two = r() < 0.6, ns = two ? [r.int(2, 4), r.int(2, 4)] : [r.int(3, 4)], ys = ns.map(() => r.pick([-0.4, 0, 0.4]));
      const tot = ns.reduce((s, x) => s + x - 2, 0); if (tot >= 1) return { ns, ys };
    }
    return { ns: [3, 2], ys: [0, 0] };
  },
  scene: (i) => scene2([-6.4, -3.6, 6.4, 3.6],
    block(-1.2, -1.0, 1.2, 1.0), txt([0, 0], 'object', 14, 'fixed'), seg([-6.0, -3.0], [6.0, -3.0], 'fixed', 1.5),
    ...kcFingers(i).flatMap((pts) => [...fingerEls(pts), ...pts.slice(0, -1).map((p) => pt(p, 'given', 6))]),
    txt([0, 3.1], 'J_h θ̇ = Gᵀẋ', 20), txt([0, 2.3], 'K: null(J_h)', 17, 'accent'),
    txt([-4.8, 2.0], 'planar contacts', 13, 'fixed')),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: (i) => kcFingers(i).reduce((s, pts) => s + (pts.length - 1) - tipRank(pts), 0),
  reveal: (i) => [truthText([0, -2.3], `${kcFingers(i).map((pts) => `${pts.length - 1} − ${tipRank(pts)}`).join(' + ')} = ${kcFingers(i).reduce((s, pts) => s + (pts.length - 1) - tipRank(pts), 0)}`, 20)],
  hints: (i) => {
    const F = kcFingers(i);
    return [
      F.flatMap((pts) => pts.slice(0, -1).map((p) => ring(p, 0.3))),
      [note([4.4, 2.3], '2 rows per contact', 14)],
      [note([4.4, 1.6], 'joints − 2 each', 14)],
      [note(addP(F[0]![1]!, [-0.9, 0.5]), `${F[0]!.length - 1} joints`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === i.ns.reduce((s, x) => s + x, 0), hint: () => [note([0, -3.3], 'contacts use up two each')] },
    { test: (p, i) => p === i.ns.length && p !== i.ns.reduce((s, x) => s + x - 2, 0), hint: () => [note([0, -3.3], 'count spare joints, not fingers')] },
  ],
}));

type UcK = 'fingerOnly' | 'both' | 'none' | 'objOnly';
type UcI = { u1: number; u2: number; opts: UcK[]; answer: number };
const ucTruth = (u1: number, u2: number): UcK => (u1 !== 0 ? 'both' : u2 !== 0 ? 'fingerOnly' : 'none');
const HAND_F: V2[] = fingerPts([3.4, -2.2], [1.0, 0], 3, -0.6);
const ucCard = (k: UcK): Scene2 => {
  const objM = k === 'both' || k === 'objOnly', fM = k === 'both' || k === 'fingerOnly';
  const F2 = fingerPts([3.4, -2.2], objM ? [1.6, 0.5] : [1.0, 0], 3, fM && !objM ? -1.1 : -0.6);
  return scene2([-1.8, -2.6, 4.0, 1.9],
    block(-1.0, -0.8, 1.0, 0.8, 'given', objM), ...(objM ? [block(-0.4, -0.3, 1.6, 1.3), arr([0, 0], [0.6, 0.5], 'accent', 2.5)] : []),
    ...(fM ? [...fingerEls(HAND_F, 'fixed', { dash: true }), ...fingerEls(F2)] : fingerEls(HAND_F)),
    seg([2.6, -2.2], [4.0, -2.2], 'fixed', 1.5));
};
P.push(defineProbe<UcI, number>({
  id: 'nonholonomic.grasp-as-control-system/what-moves', concept: 'nonholonomic.grasp-as-control-system', pattern: 'pick-picture',
  prompt: 'Which picture shows what moves?', difficulty: 2,
  generate: (r) => {
    const [u1, u2] = r.pick([[0, 1], [0, 1], [1, 0], [1, 1], [0, 0]] as [number, number][]);
    const t = ucTruth(u1, u2), { options, answer } = shuffled<UcK>(r, t, (['fingerOnly', 'both', 'none', 'objOnly'] as UcK[]).filter((k) => k !== t));
    return { u1, u2, opts: options, answer };
  },
  scene: ({ u1, u2 }) => scene2([-6.4, -3.4, 6.4, 3.4],
    block(-1.0, -0.8, 1.0, 0.8), ...fingerEls(HAND_F), seg([2.6, -2.2], [4.4, -2.2], 'fixed', 1.5), txt([0, 0], 'x', 16),
    txt([-4.2, 2.8], 'ẋ = u₁', 20), txt([-3.2, 2.0], 'θ̇ = J_h⁺Gᵀu₁ + Ku₂', 17),
    txt([-4.2, 0.6], `u₁ = ${u1}`, 24, 'accent'), txt([-4.2, -0.4], `u₂ = ${u2}`, 24, 'accent'),
    txt([3.6, 2.6], 'redundant finger', 14, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(ucCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ u1, u2 }) => [truthText([0, -2.8], ucTruth(u1, u2) === 'both' ? 'both move' : ucTruth(u1, u2) === 'fingerOnly' ? 'finger only' : 'nothing moves', 20)],
  hints: ({ u1 }) => [
    [box([-4.2, 2.8], 2.4, 0.7)],
    [note([-4.2, -1.3], `ẋ = ${u1}`, 16)],
    [note([3.4, 1.4], 'Ku₂ keeps contacts', 14)],
    [note([3.4, 0.7], 'θ̇ ≠ 0 ⇒ finger moves', 14)],
  ],
  misconceptions: optMis<UcI>(4, (i, k) => [note([0, -2.9], i.opts[k] === 'objOnly' ? 'fingers must follow the object' : i.opts[k] === 'none' ? 'Ku₂ still turns joints' : i.u1 === 0 ? 'ẋ = u₁ = 0 here' : 'ẋ = u₁ ≠ 0 here')]),
}));

// ═════════════════════════ nonholonomic.repositioning-cases ═════════════════════════
type RcCase = 'nrFixed' | 'nrLoop' | 'redFixed';
type RcK = 'same' | 'contacts' | 'both' | 'object';
type RcI = { cs: RcCase; opts: RcK[]; answer: number };
const rcTruth = (cs: RcCase): RcK => (cs === 'nrFixed' ? 'same' : 'contacts');
const OBJ_SQ = (c: V2, a: number): V2[] => [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([x, y]) => addP(c, [x! * Math.cos(a) - y! * Math.sin(a), x! * Math.sin(a) + y! * Math.cos(a)]));
const rcCard = (k: RcK): Scene2 => {
  const objM = k === 'both' || k === 'object', conM = k === 'both' || k === 'contacts';
  const c: V2 = objM ? [0.7, 0.4] : [0, 0], a = objM ? 0.3 : 0;
  const on = (x: number, y: number): V2 => addP(c, [x * Math.cos(a) - y * Math.sin(a), x * Math.sin(a) + y * Math.cos(a)]);
  return scene2([-2.2, -2.0, 2.8, 2.0],
    ...(objM ? [poly(OBJ_SQ([0, 0], 0), 'fixed', 1.5, { closed: true, dash: true })] : []),
    poly(OBJ_SQ(c, a), 'given', 2.5, { closed: true }),
    pt(on(-1, 0.0), 'fixed', 6), pt(on(1, 0.0), 'fixed', 6),
    pt(on(-1, conM ? -0.6 : 0.0), 'accent', 8), pt(on(1, conM ? 0.6 : 0.0), 'accent', 8));
};
P.push(defineProbe<RcI, number>({
  id: 'nonholonomic.repositioning-cases/outcome', concept: 'nonholonomic.repositioning-cases', pattern: 'pick-picture',
  prompt: 'What does the hand achieve here?', difficulty: 3,
  generate: (r) => {
    const cs = r.pick(['nrFixed', 'nrLoop', 'nrLoop', 'redFixed'] as const), t = rcTruth(cs);
    const { options, answer } = shuffled<RcK>(r, t, (['same', 'contacts', 'both', 'object'] as RcK[]).filter((k) => k !== t));
    return { cs, opts: options, answer };
  },
  scene: ({ cs }) => {
    const nl = cs === 'redFixed' ? 3 : 2;
    const L = fingerPts([-4.4, -3.0], [-1.2, 0], nl, 0.6), R = fingerPts([4.4, -3.0], [1.2, 0], nl, -0.6);
    return scene2([-6.4, -3.4, 6.4, 3.6],
      poly(OBJ_SQ([0, 0], 0).map((p) => mulP(p, 1.2)), 'given', 2.5, { closed: true }), ...fingerEls(L), ...fingerEls(R), seg([-6, -3.0], [6, -3.0], 'fixed', 1.5),
      ...[...L, ...R].filter((_, k) => k % (nl + 1) !== nl).map((p) => pt(p, 'given', 6)),
      txt([-4.4, 3.0], cs === 'redFixed' ? 'K ≠ 0' : 'K = 0', 22, 'accent'),
      txt([-4.4, 2.2], cs === 'redFixed' ? 'redundant' : 'no redundancy', 14, 'fixed'),
      ...(cs === 'nrLoop' ? [poly(circlePts([0, 0], 0.6, 30, 0, 1.8 * PI), 'accent', 2.5), arr(addP([0, 0], mulP(u2(1.75 * PI), 0.6)), addP([0, 0], mulP(u2(1.95 * PI), 0.6)), 'accent', 2.5), txt([3.6, 2.6], 'object loop', 15, 'accent')]
        : [txt([3.6, 2.6], 'object held', 15, 'accent'), seg([-0.3, 0], [0.3, 0], 'accent', 3), seg([0, -0.3], [0, 0.3], 'accent', 3)]));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(rcCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ cs }) => [truthText([0, -2.3], cs === 'nrFixed' ? 'nothing changes' : 'contacts relocate', 20)],
  hints: ({ cs }) => [
    [ring([0, 0], 0.9)],
    [note([3.6, 1.9], cs === 'nrLoop' ? 'loop returns object' : 'object never moves', 14)],
    [note([3.6, 1.2], cs === 'redFixed' ? 'K rolls fingers' : cs === 'nrLoop' ? 'rolling leaves phase' : 'K = 0: θ̇ set by ẋ', 14)],
    [note([3.6, 0.5], cs === 'nrFixed' ? 'ẋ = 0 ⇒ θ̇ = 0' : 'contacts can shift', 14)],
  ],
  misconceptions: optMis<RcI>(4, (i, k) => [note([0, -2.9], i.opts[k] === 'object' || i.opts[k] === 'both' ? (i.cs === 'nrLoop' ? 'a closed loop returns' : 'the object is held') : i.opts[k] === 'same' ? 'rolling relocates the contacts' : 'without K nothing rolls')]),
}));

type DfI = { u1: number; j: number };
const DF_F = (): V2[][] => [fingerPts([-4.6, -3.0], [-1.2, -0.2], 3, 0.6), fingerPts([4.6, -3.0], [1.2, -0.2], 3, -0.6), fingerPts([0.4, 3.4], [0, 1.2], 3, 0.5)];
const dfCard = (k: number): Scene2 => {
  const F = DF_F();
  return scene2([-5.4, -3.4, 5.4, 3.8], poly(OBJ_SQ([0, 0], 0).map((p) => mulP(p, 1.2)), 'fixed', 2, { closed: true }),
    ...F.flatMap((pts, f) => fingerEls(pts, f === k ? 'accent' : 'fixed')), txt([-3.6, 3.0], `F${sb(k + 1)}`, 34, 'accent'));
};
P.push(defineProbe<DfI, number[]>({
  id: 'nonholonomic.repositioning-cases/which-fingers-move', concept: 'nonholonomic.repositioning-cases', pattern: 'pick-picture',
  prompt: 'Pick every finger whose joints move.', difficulty: 2,
  generate: (r) => ({ u1: r() < 0.7 ? 0 : 1, j: r.int(0, 2) }),
  scene: ({ u1, j }) => {
    const F = DF_F();
    return scene2([-6.4, -3.6, 6.4, 3.8], poly(OBJ_SQ([0, 0], 0).map((p) => mulP(p, 1.2)), 'given', 2.5, { closed: true }), seg([-6, -3.0], [6, -3.0], 'fixed', 1.5),
      ...F.flatMap((pts, f) => [...fingerEls(pts), txt(addP(pts[1]!, f === 2 ? [0.8, 0.2] : [f === 0 ? -0.7 : 0.7, 0.4]), `F${sb(f + 1)}`, 16)]),
      ...curl(F[j]![1]!, 0.6, 0.3, 2.6, 'accent'), txt(addP(F[j]![1]!, [0, j === 2 ? -1.0 : 1.0]), `K${sb(j + 1)}u₂`, 15, 'accent'),
      txt([-4.4, 3.2], `u₁ = ${u1}`, 22, 'accent'), txt([-4.4, 2.4], 'redundant fingers', 13, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: [0, 1, 2].map(dfCard) }),
  truth: ({ u1, j }) => (u1 === 0 ? [j] : [0, 1, 2]),
  reveal: ({ u1 }) => [truthText([4.0, 3.2], u1 === 0 ? 'one finger only' : 'all follow', 20)],
  hints: ({ u1 }) => [
    [ring([0, 0], 1.0)],
    [note([4.0, 2.6], u1 === 0 ? 'object stays put' : 'object moves', 14)],
    [note([4.0, 1.9], u1 === 0 ? 'other contacts fixed' : 'every contact follows', 14)],
    [note([4.0, 1.2], 'one K per finger', 14)],
  ],
  misconceptions: [
    { test: (p, { u1, j }) => u1 === 0 && p.some((k) => k !== j), hint: () => [note([0, -3.3], 'fixed object decouples the fingers')] },
    { test: (p, { u1 }) => u1 !== 0 && p.length < 3, hint: () => [note([0, -3.3], 'a moving object drags all')] },
  ],
}));

// ═════════════════════════ nonholonomic.finger-two-chained ═════════════════════════
type LjK = 'ok' | 'freq' | 'drift' | 'spiral';
type LjI = { k: 1 | 2; a: number; b: number; opts: LjK[]; answer: number };
const ljCurve = (i: { k: number; a: number; b: number }, kind: LjK): V2[] => Array.from({ length: 61 }, (_, s) => {
  const t = (2 * PI * s) / 60, kk = kind === 'freq' ? 3 - i.k : i.k, sc = kind === 'spiral' ? 1 - 0.07 * t : 1;
  return [sc * i.a * (1 - Math.cos(t)) + (kind === 'drift' ? 0.22 * t : 0), sc * (i.b / kk) * Math.sin(kk * t)] as V2;
});
P.push(defineProbe<LjI, number>({
  id: 'nonholonomic.finger-two-chained/finger-contact-curve', concept: 'nonholonomic.finger-two-chained', pattern: 'pick-picture',
  prompt: 'Which curve does the finger contact trace?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<LjK>(r, 'ok', ['freq', 'drift', 'spiral']); return { k: r.pick([1, 2] as const), a: r.pick([1.2, 1.5]), b: r.pick([1.2, 1.5]), opts: options, answer }; },
  scene: (i) => scene2([-6.6, -3.4, 6.6, 3.6],
    ...([0, 1] as const).flatMap((row): El2[] => {
      const y0 = 2.0 - row * 2.6;
      return [seg([-5.6, y0], [-0.4, y0], 'fixed', 1.2), txt([-6.0, y0], `v${sb(row + 1)}`, 15, 'fixed'),
        { k: 'param', f: (s) => [-5.6 + 5.0 * s, y0 + 0.8 * (row === 0 ? Math.sin(2 * PI * s) : Math.cos(2 * PI * i.k * s))], from: 0, to: 1, role: 'accent', width: 2.5 },
        txt([-3.1, y0 + 1.15], row === 0 ? `${n(i.a)} sin t` : `${n(i.b)} cos ${i.k === 1 ? '' : '2'}t`, 14, 'accent')];
    }),
    txt([-3.0, -2.6], 't: 0 → 2π', 14, 'fixed'),
    txt([3.4, 2.6], 'ż₁ = v₁, ż₂ = v₂', 18), txt([3.4, 1.8], '(z₁, z₂) = (u_f, v_f)', 16), txt([3.4, 0.9], 'finger contact', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => scene2([-0.6, -2.2, 4.8, 2.2], seg([-0.4, 0], [4.6, 0], 'fixed', 1), seg([0, -2.0], [0, 2.0], 'fixed', 1), poly(ljCurve(i, o), 'given', 2.5), pt([0, 0], 'accent', 6))) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [poly(ljCurve(i, 'ok').map((p) => addP(mulP(p, 0.6), [2.4, -2.0])), 'truth', 2.5), truthText([4.8, -1.0], 'closed loop', 16)],
  hints: (i) => [
    [box([-3.0, 0.7], 5.6, 4.4)],
    [note([3.4, -0.2], 'zero-mean inputs', 15)],
    [note([3.4, -0.9], 'z back at t = 2π', 15)],
    [note([3.4, -1.6], i.k === 1 ? 'v₂: one wave' : 'v₂: two waves', 15)],
  ],
  misconceptions: optMis<LjI>(4, (i, k) => [note([0, -3.1], i.opts[k] === 'freq' ? 'count the v₂ waves' : 'sinusoids integrate back')]),
}));

type SecI = { lat: number; v2: number };
P.push(defineProbe<SecI, number>({
  id: 'nonholonomic.finger-two-chained/sec-factor', concept: 'nonholonomic.finger-two-chained', pattern: 'set-value',
  prompt: 'How fast must the ball roll?', difficulty: 3,
  generate: (r) => ({ lat: r.pick([20, 30, 45, 60, 70]), v2: r.pick([1, 1.5, 2]) }),
  scene: ({ lat, v2 }) => {
    const c: V2 = [-2.6, -0.2], R = 2.6, u = lat * DEG;
    return scene2([-6.4, -3.4, 6.4, 3.6],
      ...ballEls(c, R, false),
      ...sphCurve(sphPath((s) => sph(u, 2 * PI * s), 60), c, R, 'accent', 2.5),
      seg(proj([0, 0, Math.sin(u)], c, R), proj(sph(u, -25 * DEG), c, R), 'fixed', 1.5, true),
      seg(proj([0, 0, -1], c, R), proj([0, 0, 1], c, R), 'fixed', 1, true),
      ...sphCurve(sphPath((s) => sph(u * s, -25 * DEG), 12), c, R, 'fixed', 1.5),
      txt(addP(proj(sph(u, 20 * DEG), c, R), [0.6, 0.35]), 'v_f', 15, 'accent'),
      txt([3.4, 2.8], 'v₂ = sec q₁ · u₁', 20), txt([3.4, 1.9], `q₁ = u_f = ${lat}°`, 18, 'accent'), txt([3.4, 1.1], `v₂ = v̇_f = ${n(v2)}`, 18, 'accent'),
      txt([3.4, -0.2], 'u₁ = ?', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.05, start: 0, display: 'slider' }),
  tolerance: 0.05,
  truth: ({ lat, v2 }) => cl(Math.cos(lat * DEG) * v2),
  reveal: ({ lat, v2 }) => [truthText([3.4, -1.2], `cos ${lat}° · ${n(v2)} = ${n(Math.cos(lat * DEG) * v2)}`, 18)],
  hints: ({ lat }) => {
    const c: V2 = [-2.6, -0.2], R = 2.6, u = lat * DEG;
    return [
      [box([3.4, 2.8], 3.6, 0.7)],
      [ring(proj(sph(u, -25 * DEG), c, R), 0.4), note([3.4, -1.6], 'smaller near pole', 14)],
      [note([3.4, -2.3], 'circle radius cos q₁', 14)],
      [note([3.4, -3.0], `cos ${lat}° = ${n(Math.cos(u))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { lat, v2 }) => Math.abs(p - v2 / Math.cos(lat * DEG)) < 0.06, hint: () => [note([0, 3.2], 'solve for u₁: multiply by cos')] },
    { test: (p, { v2 }) => Math.abs(p - v2) < 0.03, hint: () => [note([0, 3.2], 'the sec q₁ factor matters')] },
  ],
}));

// ═════════════════════════ ball on plate: shared pieces ═════════════════════════
const tE = (u: number, v: number): P3 => [-Math.sin(v), Math.cos(v), 0];
const tN = (u: number, v: number): P3 => [-Math.sin(u) * Math.cos(v), -Math.sin(u) * Math.sin(v), Math.cos(u)];
const p3add = (a: P3, b: P3, s = 1): P3 => [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]];
/** Arrow on the ball surface from (u, v) along tangent T (projected). */
const ballArrow = (c: V2, R: number, u: number, v: number, T: P3, len = 0.35, role: Role = 'fixed', label?: string): El2 =>
  ({ k: 'arrow', from: proj(sph(u, v), c, R), to: proj(p3add(sph(u, v), T, len), c, R), role, width: 2.2, ...(label ? { label } : {}) });
/** Lift a ball path (u(s), v(s)) to the plate: d(x, y) = R(ψ)(cos u dv, du), dψ = −sin u dv. */
function liftPath(f: (s: number) => [number, number], N = 60): { pts: V2[]; psi: number } {
  let x = 0, y = 0, psi = 0; const pts: V2[] = [[0, 0]]; let [u, v] = f(0);
  for (let k = 1; k <= N; k++) {
    const [u1, v1] = f(k / N), du = u1 - u, dv = v1 - v, um = (u + u1) / 2, dpsi = -Math.sin(um) * dv, pm = psi + dpsi / 2;
    const a = Math.cos(um) * dv, b = du;
    x += Math.cos(pm) * a - Math.sin(pm) * b; y += Math.sin(pm) * a + Math.cos(pm) * b; psi += dpsi; pts.push([x, y]); u = u1; v = v1;
  }
  return { pts, psi };
}
/** Plate path that starts at the origin heading h0, turning at signed curvature κ for length ℓ. */
const arcPath = (h0: number, kap: number, len: number, N = 30): V2[] => Array.from({ length: N + 1 }, (_, k) => {
  const s = (len * k) / N;
  return Math.abs(kap) < 1e-9 ? [s * Math.cos(h0), s * Math.sin(h0)] as V2 : [(Math.sin(h0 + kap * s) - Math.sin(h0)) / kap, (Math.cos(h0) - Math.cos(h0 + kap * s)) / kap] as V2;
});
const V0 = -25 * DEG; // longitude facing the camera

// ═════════════════════════ nonholonomic.rolling-path-lift ═════════════════════════
type LiftK = 'ok' | 'dir' | 'curved' | 'half' | 'straightCos' | 'straightFull' | 'arcFull';
type LiftI = { kind: 'mer' | 'equ' | 'lat'; u0: number; L: number; opts: LiftK[]; answer: number };
const liftBall = (i: LiftI) => (s: number): [number, number] => (i.kind === 'mer' ? [i.u0 + i.L * s, V0] : [i.u0, V0 - i.L / 2 + i.L * s]);
const PS = 1.3;
function liftCandidate(i: LiftI, k: LiftK): V2[] {
  const h0 = i.kind === 'mer' ? PI / 2 : 0;
  switch (k) {
    case 'ok': return liftPath(liftBall(i)).pts;
    case 'dir': return arcPath(h0 === 0 ? PI / 2 : 0, 0, i.L);
    case 'curved': return arcPath(h0, -0.6, i.L);
    case 'half': return arcPath(h0, 0, i.L / 2);
    case 'straightCos': return arcPath(0, 0, Math.cos(i.u0) * i.L);
    case 'straightFull': return arcPath(0, 0, i.L);
    case 'arcFull': return arcPath(0, -Math.tan(i.u0), i.L);
  }
}
const plateFrame = (o: V2, s = 0.7): El2[] => [arr(o, addP(o, [s, 0]), 'fixed', 1.8, 'E'), arr(o, addP(o, [0, s]), 'fixed', 1.8, 'N')];
P.push(defineProbe<LiftI, number>({
  id: 'nonholonomic.rolling-path-lift/plate-path', concept: 'nonholonomic.rolling-path-lift', pattern: 'pick-picture',
  prompt: 'Which path does the plate contact trace?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['mer', 'equ', 'lat', 'lat'] as const);
    const u0 = kind === 'lat' ? r.pick([35, 50]) * DEG : kind === 'mer' ? r.pick([-20, 0]) * DEG : 0, L = kind === 'lat' ? r.pick([1.3, 1.7]) : r.pick([1.0, 1.3, 1.6]);
    const wrong: LiftK[] = kind === 'lat' ? ['straightCos', 'straightFull', 'arcFull'] : ['dir', 'curved', 'half'];
    const { options, answer } = shuffled<LiftK>(r, 'ok', wrong); return { kind, u0, L, opts: options, answer };
  },
  scene: (i) => {
    const c: V2 = [-3.0, -0.1], R = 2.5, [u, v] = liftBall(i)(0);
    return scene2([-6.4, -3.4, 6.4, 3.4],
      ...ballEls(c, R), ...sphCurve(sphPath((s) => sph(...liftBall(i)(s)), 40), c, R, 'accent', 3),
      pt(proj(sph(u, v), c, R), 'given', 7), ballArrow(c, R, u, v, tE(u, v), 0.4, 'fixed', 'E'), ballArrow(c, R, u, v, tN(u, v), 0.4, 'fixed', 'N'),
      rect(1.0, -2.8, 6.2, 2.8, 'fixed', false, 1.5), txt([5.4, 2.4], 'plate', 14, 'fixed'), pt([2.0, -1.4], 'given', 7), ...plateFrame([2.0, -1.4]), txt([3.8, 0.6], '?', 30),
      txt([-3.0, 3.0], `arc ${n(i.L)} on ball`, 15, 'accent'));
  },
  widget: (i) => {
    const all = i.opts.flatMap((o) => liftCandidate(i, o).map((p) => mulP(p, PS))).concat([[0, 0], [0.7, 0.7]]);
    const x0 = Math.min(...all.map((p) => p[0])) - 0.4, x1 = Math.max(...all.map((p) => p[0])) + 0.4, y0 = Math.min(...all.map((p) => p[1])) - 0.4, y1 = Math.max(...all.map((p) => p[1])) + 0.4;
    return { k: 'choice', options: i.opts.map((o) => scene2([x0, y0, x1, y1], pt([0, 0], 'given', 6), ...plateFrame([0, 0], 0.45), poly(liftCandidate(i, o).map((p) => mulP(p, PS)), 'given', 2.8))) };
  },
  truth: ({ answer }) => answer,
  reveal: (i) => [poly(liftCandidate(i, 'ok').map((p) => addP([2.0, -1.4], mulP(p, PS))), 'truth', 3)],
  hints: (i) => {
    const c: V2 = [-3.0, -0.1], R = 2.5, [u, v] = liftBall(i)(0);
    return [
      [ring(proj(sph(u, v), c, R), 0.45)],
      [note([3.6, 2.2], 'same length rolled', 14)],
      [note([3.6, 1.6], i.kind === 'lat' ? 'latitude circles turn' : 'great circles: straight', 14)],
      [note([3.6, -2.3], `length ${n(i.kind === 'lat' ? Math.cos(i.u0) * i.L : i.L)}`, 14)],
    ];
  },
  misconceptions: optMis<LiftI>(4, (i, k) => {
    const o = i.opts[k]!;
    return [note([0, -3.1], o === 'dir' ? 'north on ball, N on plate' : o === 'half' ? 'arc lengths are equal' : o === 'curved' ? 'great circles roll straight' : o === 'straightFull' || o === 'arcFull' ? 'latitude circles shrink: cos u' : 'off the equator it turns')];
  }),
}));

type PsiK = 'ok' | 'same' | 'swap' | 'both';
type PsiI = { u1: number; dv: number; opts: PsiK[]; answer: number };
const psiCard = (b: number) => (k: PsiK): Scene2 => {
  const a = k === 'swap' || k === 'both' ? b : 0, bb = k === 'ok' || k === 'both' ? b : 0;
  return scene2([-2.4, -1.5, 2.4, 1.4], ...dial([-1.15, 0.1], 0.9, PI / 2 + a, 'accent', 'ψ_A'), ...dial([1.15, 0.1], 0.9, PI / 2 + bb, 'given', 'ψ_B'));
};
P.push(defineProbe<PsiI, number>({
  id: 'nonholonomic.rolling-path-lift/same-ends-psi', concept: 'nonholonomic.rolling-path-lift', pattern: 'pick-picture',
  prompt: 'Which dials show the final contact angles?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<PsiK>(r, 'ok', ['same', 'swap', 'both']); return { u1: r.pick([35, 45, 60]) * DEG, dv: r.pick([70, 90]) * DEG, opts: options, answer }; },
  scene: ({ u1, dv }) => {
    const c: V2 = [-2.4, -0.2], R = 2.7, va = V0 - dv / 2, vb = V0 + dv / 2;
    return scene2([-6.4, -3.4, 6.4, 3.4],
      ...ballEls(c, R),
      ...sphCurve(sphPath((s) => sph(0, va + dv * s), 20), c, R, 'accent', 3), ...sphCurve(sphPath((s) => sph(u1 * s, vb), 20), c, R, 'accent', 3),
      ...sphCurve(sphPath((s) => sph(u1 * s, va), 20), c, R, 'given', 3), ...sphCurve(sphPath((s) => sph(u1, va + dv * s), 20), c, R, 'given', 3),
      pt(proj(sph(0, va), c, R), 'given', 7, 'start'), pt(proj(sph(u1, vb), c, R), 'given', 7, 'end'),
      txt([3.6, 2.7], 'A: east, then north', 15, 'accent'), txt([3.6, 2.0], 'B: north, then east', 15),
      txt([3.6, 0.9], 'ψ starts at 0', 15, 'fixed'), txt([3.6, 0.1], 'ψ̇ = −tan u ω_x', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.opts.map(psiCard(-Math.sin(i.u1) * i.dv)) }),
  truth: ({ answer }) => answer,
  reveal: ({ u1, dv }) => [truthText([3.6, -1.2], `ψ_B = ${n(-Math.sin(u1) * dv / DEG, 0)}°`, 20), truthText([3.6, -2.0], 'ψ_A = 0°', 18)],
  hints: ({ u1, dv }) => {
    const c: V2 = [-2.4, -0.2], R = 2.7, va = V0 - dv / 2;
    return [
      [ring(proj(sph(0, va), c, R), 0.45), ring(proj(sph(u1, V0 + dv / 2), c, R), 0.45)],
      [note([3.6, -0.7], 'drift needs u ≠ 0', 14)],
      [note([3.6, -1.4], 'A turns at u = 0', 14)],
      [note([3.6, -2.1], 'B turns at latitude u', 14)],
    ];
  },
  misconceptions: optMis<PsiI>(4, (i, k) => [note([0, -3.1], i.opts[k] === 'same' ? 'different paths, different ψ' : i.opts[k] === 'swap' ? 'A turned on the equator' : 'A never leaves u = 0 turning')]),
}));

// ═════════════════════════ nonholonomic.contact-angle-rate ═════════════════════════
type CarI = { u: number; dv: number };
const carScene = ({ u, dv }: CarI, c: V2, R: number): El2[] => {
  const v0 = V0 - (dv * DEG) / 2;
  return [...ballEls(c, R), ...sphCurve(sphPath((s) => sph(u * DEG, v0 + dv * DEG * s), 30), c, R, 'accent', 3),
    pt(proj(sph(u * DEG, v0), c, R), 'given', 6), { k: 'arrow', from: proj(sph(u * DEG, v0 + dv * DEG * 0.9), c, R), to: proj(sph(u * DEG, v0 + dv * DEG), c, R), role: 'accent', width: 3 }];
};
P.push(defineProbe<CarI, number>({
  id: 'nonholonomic.contact-angle-rate/latitude-roll', concept: 'nonholonomic.contact-angle-rate', pattern: 'set-value',
  prompt: 'How far does the contact angle turn?', difficulty: 3,
  generate: (r) => ({ u: r.pick([0, 30, -30, 45, 60, -45]), dv: r.pick([60, -60, 90, -90, 120]) }),
  scene: (i) => scene2([-6.4, -3.4, 6.4, 3.4], ...carScene(i, [-2.6, -0.2], 2.7),
    txt([3.6, 2.9], 'ψ̇ = −sin u_f v̇_f', 18), txt([3.6, 2.1], `u_f = ${n(i.u)}°`, 17, 'accent'), txt([3.6, 1.4], `Δv_f = ${n(i.dv)}°`, 17, 'accent'),
    ...dial([3.6, -1.1], 1.3, null), arr([3.6, -1.1], [4.75, -1.1], 'fixed', 2), txt([3.6, -2.75], 'Δψ in degrees', 13, 'fixed')),
  widget: () => ({ k: 'value', min: -120, max: 120, step: 1, start: -120, display: 'slider' }),
  tolerance: 4,
  truth: ({ u, dv }) => cl(-Math.sin(u * DEG) * dv),
  live: (_i, p) => [arr([3.6, -1.1], addP([3.6, -1.1], mulP(u2(p * DEG), 1.15)), 'pred', 3)],
  reveal: ({ u, dv }) => [arr([3.6, -1.1], addP([3.6, -1.1], mulP(u2(-Math.sin(u * DEG) * dv * DEG), 1.15)), 'truth', 3), truthText([3.6, 0.5], `Δψ = ${n(-Math.sin(u * DEG) * dv, 1)}°`, 18)],
  hints: ({ u }) => [
    [box([3.6, 2.9], 3.8, 0.7)],
    [note([-2.6, 3.0], 'u_f stays fixed', 14)],
    [note([3.6, 0.5], u === 0 ? 'sin 0° = ?' : `sign: −sin u · Δv`, 14)],
    [note([-2.6, -3.1], `sin ${n(u)}° = ${n(Math.sin(u * DEG))}`, 14)],
  ],
  misconceptions: [
    { test: (p, { u, dv }) => u !== 0 && Math.abs(p - dv) < 4, hint: () => [note([0, -3.2], 'multiply by sin u_f')] },
    { test: (p, { u, dv }) => u !== 0 && Math.abs(p - Math.sin(u * DEG) * dv) < 4, hint: () => [note([0, -3.2], 'mind the minus sign')] },
    { test: (p, { u, dv }) => Math.abs(p + Math.cos(u * DEG) * dv) < 4 && Math.abs(Math.cos(u * DEG) - Math.abs(Math.sin(u * DEG))) > 0.2, hint: () => [note([0, -3.2], 'sine, not cosine')] },
  ],
}));

type RadI = { u: number; dv: number; R: number };
P.push(defineProbe<RadI, number>({
  id: 'nonholonomic.contact-angle-rate/radius-drops-out', concept: 'nonholonomic.contact-angle-rate', pattern: 'set-value',
  prompt: 'How far does the bigger ball turn?', difficulty: 2,
  generate: (r) => ({ u: r.pick([30, 45, 60, -30]), dv: r.pick([60, 90, -90]), R: r.pick([2, 3]) }),
  scene: (i) => {
    const d1 = cl(-Math.sin(i.u * DEG) * i.dv);
    return scene2([-6.6, -3.6, 6.6, 3.6],
      ...carScene(i, [-5.0, 1.4], 1.1), txt([-5.0, -0.2], 'radius 1', 14, 'fixed'),
      ...carScene(i, [-1.4, -0.3], 1.1 * Math.min(i.R, 2.4)), txt([-1.4, -3.35], `radius ${i.R}`, 14, 'fixed'),
      txt([-5.0, 3.2], `u_f = ${n(i.u)}°, Δv_f = ${n(i.dv)}°`, 14, 'accent'),
      ...dial([3.0, 1.6], 1.0, PI / 2 + d1 * DEG, 'given', `Δψ = ${n(d1, 1)}°`), seg([3.0, 1.6], [3.0, 2.5], 'fixed', 1.5, true),
      ...dial([3.0, -1.6], 1.0, null, 'given', '?'), seg([3.0, -1.6], [3.0, -0.7], 'fixed', 1.5, true),
      txt([5.4, 1.6], 'ball 1', 13, 'fixed'), txt([5.4, -1.6], `ball ${i.R}×`, 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -120, max: 120, step: 1, start: -120, display: 'slider' }),
  tolerance: 4,
  truth: ({ u, dv }) => cl(-Math.sin(u * DEG) * dv),
  live: (_i, p) => [arr([3.0, -1.6], addP([3.0, -1.6], mulP(u2(PI / 2 + p * DEG), 0.9)), 'pred', 3)],
  reveal: ({ u, dv }) => [arr([3.0, -1.6], addP([3.0, -1.6], mulP(u2(PI / 2 - Math.sin(u * DEG) * dv * DEG), 0.9)), 'truth', 3), truthText([5.0, -3.0], 'same Δψ', 18)],
  hints: () => [
    [box([-5.0, 3.2], 3.4, 0.6)],
    [note([5.0, 3.1], 'ψ̇ = −sin u_f v̇_f', 14)],
    [note([5.0, 0.0], 'no ρ in it', 15)],
    [note([5.0, -0.6], 'same u_f, v_f', 15)],
  ],
  misconceptions: [
    { test: (p, { u, dv, R }) => Math.abs(p - R * -Math.sin(u * DEG) * dv) < 4, hint: () => [note([0, -3.3], 'the radius drops out')] },
    { test: (p, { u, dv, R }) => Math.abs(p - (-Math.sin(u * DEG) * dv) / R) < 4, hint: () => [note([0, -3.3], 'angles do not shrink')] },
  ],
}));

// ═════════════════════════ nonholonomic.gauss-bonnet-phase ═════════════════════════
type GbI = { cap: boolean; u1: number; u2: number; dv: number; dir: number };
/** Loop boundary as (u, v) samples, traversed east-first when dir = +1. */
function gbLoop(i: GbI, N = 60): [number, number][] {
  const out: [number, number][] = [];
  if (i.cap) for (let k = 0; k <= N; k++) out.push([i.u1, V0 + i.dir * (2 * PI * k) / N]);
  else {
    const a = V0 - i.dv / 2, b = V0 + i.dv / 2, q = N / 4;
    const legs: [number, number][][] = [
      Array.from({ length: q + 1 }, (_, k) => [i.u1, a + ((b - a) * k) / q] as [number, number]),
      Array.from({ length: q + 1 }, (_, k) => [i.u1 + ((i.u2 - i.u1) * k) / q, b] as [number, number]),
      Array.from({ length: q + 1 }, (_, k) => [i.u2, b - ((b - a) * k) / q] as [number, number]),
      Array.from({ length: q + 1 }, (_, k) => [i.u2 - ((i.u2 - i.u1) * k) / q, a] as [number, number]),
    ];
    for (const L of legs) out.push(...L);
    if (i.dir < 0) out.reverse();
  }
  return out;
}
const gbDpsi = (i: GbI) => { const L = gbLoop(i, 400); let s = 0; for (let k = 1; k < L.length; k++) s += -Math.sin((L[k]![0] + L[k - 1]![0]) / 2) * (L[k]![1] - L[k - 1]![1]); return s; };
const gbArea = (i: GbI) => (i.cap ? 2 * PI * (1 - Math.sin(i.u1)) : (Math.sin(i.u2) - Math.sin(i.u1)) * i.dv);
const gbBall = (i: GbI, c: V2, R: number, role: Role = 'accent'): El2[] => {
  const L = gbLoop(i, 60), P2 = L.map(([u, v]) => proj(sph(u, v), c, R)), k = Math.floor(L.length * (i.cap ? 0.5 : 0.12));
  return [poly(P2, role, 0, { closed: true, fill: true, opacity: 0.15 }), ...sphCurve(L.map(([u, v]) => sph(u, v)), c, R, role, 3), { k: 'arrow', from: P2[k]!, to: P2[k + 2]!, role, width: 3.5 }];
};
P.push(defineProbe<GbI, number>({
  id: 'nonholonomic.gauss-bonnet-phase/loop-twist', concept: 'nonholonomic.gauss-bonnet-phase', pattern: 'set-angle',
  prompt: 'Turn the contact frame by the loop’s twist.', difficulty: 4,
  generate: (r) => {
    const cap = r() < 0.5, dir = r.sign();
    if (cap) return { cap, u1: r.pick([45, 60, 75]) * DEG, u2: PI / 2, dv: 2 * PI, dir };
    const [u1, u2] = r.pick([[0, 30], [0, 45], [30, 60], [15, 50]]); return { cap, u1: u1! * DEG, u2: u2! * DEG, dv: r.pick([60, 90, 120]) * DEG, dir };
  },
  scene: (i) => scene2([-6.4, -3.4, 6.4, 3.4],
    ...ballEls([-2.6, -0.2], 2.7), ...gbBall(i, [-2.6, -0.2], 2.7),
    txt([-2.6, 3.1], i.cap ? `cap above ${n(i.u1 / DEG)}°` : `${n(i.u1 / DEG)}°–${n(i.u2 / DEG)}°, ${n(i.dv / DEG)}° wide`, 15, 'accent'),
    circ([3.6, -0.2], 1.9, 'fixed', { width: 1.5 }), arr([3.6, -0.2], [5.3, -0.2], 'fixed', 2.5), txt([3.6, 2.2], 'contact frame', 14, 'fixed'),
    txt([3.6, -2.7], 'ψ̇ = −sin u v̇', 15)),
  widget: () => ({ k: 'angle', center: [3.6, -0.2], start: 0, radius: 1.7 }),
  truth: (i) => cl(wrap(gbDpsi(i))),
  reveal: (i) => [arr([3.6, -0.2], addP([3.6, -0.2], mulP(u2(gbDpsi(i)), 1.7)), 'truth', 3), truthText([3.6, 2.9], `Δψ = ${n(wrap(gbDpsi(i)) / DEG, 0)}°`, 18)],
  hints: (i) => [
    [ring([-2.6, i.cap ? 2.1 : 0.6], 0.9)],
    [note([0.9, -3.0], i.dir > 0 ? 'turn one way' : 'turn other way', 14), ...curl([3.6, -0.2], 0.8, 0, Math.sign(gbDpsi(i)) * 0.9, 'hint')],
    [note([3.6, 2.9], '|Δψ| = area', 15)],
    [note([0.9, 2.5], i.cap ? `2π(1 − sin ${n(i.u1 / DEG)}°)` : `(sin u₂ − sin u₁)Δv`, 13), note([0.9, 1.9], `= ${n(gbArea(i))}`, 13)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(wrap(p + gbDpsi(i))) < 10 * DEG, hint: () => [note([0, -3.2], 'loop direction sets the sign')] },
    { test: (p) => Math.abs(wrap(p)) < 5 * DEG, hint: () => [note([0, -3.2], 'a closed loop still twists')] },
  ],
}));

type RvK = 'ok' | 'same' | 'zero' | 'double';
type RvI = { g: GbI; opts: RvK[]; answer: number };
P.push(defineProbe<RvI, number>({
  id: 'nonholonomic.gauss-bonnet-phase/reverse-loop', concept: 'nonholonomic.gauss-bonnet-phase', pattern: 'pick-picture',
  prompt: 'Run the loop backwards. Which dial?', difficulty: 2,
  generate: (r) => {
    const [u1, u2] = r.pick([[0, 30], [0, 45], [30, 60], [15, 50]]);
    const g: GbI = { cap: false, u1: u1! * DEG, u2: u2! * DEG, dv: r.pick([60, 90]) * DEG, dir: r.sign() };
    const { options, answer } = shuffled<RvK>(r, 'ok', ['same', 'zero', 'double']); return { g, opts: options, answer };
  },
  scene: ({ g }) => {
    const d = wrap(gbDpsi(g));
    return scene2([-6.4, -3.4, 6.4, 3.4],
      ...ballEls([-3.4, 0.2], 2.4), ...gbBall(g, [-3.4, 0.2], 2.4), txt([-3.4, -2.6], 'forward loop', 14, 'accent'),
      ...dial([1.0, 0.4], 1.3, d, 'accent', `Δψ = ${n(d / DEG, 0)}°`), seg([1.0, 0.4], [2.3, 0.4], 'fixed', 1.5, true),
      ...dial([4.6, 0.4], 1.3, null, 'given', 'backwards: ?'), seg([4.6, 0.4], [5.9, 0.4], 'fixed', 1.5, true));
  },
  widget: (i) => {
    const d = wrap(gbDpsi(i.g)), ang: Record<RvK, number> = { ok: -d, same: d, zero: 0, double: 2 * d };
    return { k: 'choice', options: i.opts.map((o) => scene2([-1.6, -1.6, 1.6, 1.6], ...dial([0, 0], 1.2, ang[o], 'given'), seg([0, 0], [1.2, 0], 'fixed', 1.5, true))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ g }) => [arr([4.6, 0.4], addP([4.6, 0.4], mulP(u2(-wrap(gbDpsi(g))), 1.15)), 'truth', 3), truthText([4.6, 2.3], `${n(-wrap(gbDpsi(g)) / DEG, 0)}°`, 18)],
  hints: () => [
    [ring([1.0, 0.4], 1.5)],
    [note([1.0, 2.5], 'same area', 15)],
    [note([1.0, -2.0], 'each v̇ flips sign', 14)],
    [note([4.6, -2.0], '−∮ reverses', 14)],
  ],
  misconceptions: optMis<RvI>(4, (i, k) => [note([0, -3.1], i.opts[k] === 'same' ? 'reversing flips the sign' : i.opts[k] === 'zero' ? 'area is still enclosed' : 'one loop, one area')]),
}));

// ═════════════════════════ nonholonomic.rolling-arc-equality ═════════════════════════
type ArcI = { L: number; s: number };
const AC: V2 = [-2.6, 0.4], AR = 2.3;
P.push(defineProbe<ArcI, number>({
  id: 'nonholonomic.rolling-arc-equality/contact-on-ball', concept: 'nonholonomic.rolling-arc-equality', pattern: 'set-angle',
  prompt: 'Where is the contact on the ball now?', difficulty: 2,
  generate: (r) => ({ L: r.pick([0.6, 0.8, 1.0, 1.2, 1.57, 2.0, 2.4]), s: r.pick([1, 1, -1]) }),
  scene: ({ L, s }) => scene2([-6.4, -3.4, 6.4, 3.6],
    circ(AC, AR, 'given', { width: 2.5 }), seg([AC[0] - AR, AC[1]], [AC[0] + AR, AC[1]], 'fixed', 1.2, true), seg([AC[0], AC[1] - AR], [AC[0], AC[1] + AR], 'fixed', 1, true),
    txt([AC[0], AC[1] + AR + 0.35], 'N pole', 13, 'fixed'), txt([AC[0] - AR - 0.7, AC[1]], 'equator', 12, 'fixed'),
    pt([AC[0] + AR, AC[1]], 'given', 8), txt([AC[0] + AR + 0.75, AC[1] - 0.4 * s], 'start', 13), arr([AC[0] + AR + 0.25, AC[1]], [AC[0] + AR + 0.25, AC[1] + s * 0.7], 'accent', 2.5),
    txt([-2.6, -2.6], 'unit ball, cut', 13, 'fixed'),
    seg([1.6, -1.4], [6.2, -1.4], 'fixed', 1.5), txt([3.9, -1.9], 'plate', 13, 'fixed'),
    arr([1.9, -0.8], [1.9 + 1.7 * L, -0.8], 'accent', 3), txt([1.9 + 0.85 * L, -0.35], `${n(L)} rolled`, 15, 'accent'),
    txt([3.9, 1.6], s > 0 ? 'heading north' : 'heading south', 16, 'accent')),
  widget: () => ({ k: 'angle', center: AC, start: 0, radius: AR }),
  truth: ({ L, s }) => cl(wrap(s * L)),
  live: (_i, p) => [arcEl(AC, AR + 0.15, Math.min(0, p), Math.max(0, p), 'pred'), txt(addP(AC, mulP(u2(p / 2), AR + 0.7)), `arc ${n(Math.abs(p), 2)}`, 13, 'pred')],
  reveal: ({ L, s }) => [truthPoint(addP(AC, mulP(u2(s * L), AR)), `arc ${n(L)}`), arcEl(AC, AR + 0.15, Math.min(0, s * L), Math.max(0, s * L), 'truth')],
  hints: ({ L, s }) => [
    [ring([AC[0] + AR, AC[1]], 0.45)],
    [nudge([AC[0] + AR + 0.6, AC[1]], [AC[0] + AR * Math.cos(s * 0.5) + 0.6, AC[1] + AR * Math.sin(s * 0.5)], s > 0 ? 'north' : 'south')],
    [arcEl(AC, AR + 0.45, s * L - 0.3, s * L + 0.3, 'hint', true)],
    [note([3.9, 2.4], 'arc = rolled length', 14), note([3.9, 0.6], '1 rad per unit', 14)],
  ],
  misconceptions: [
    { test: (p, { L, s }) => Math.abs(wrap(p + s * L)) < 8 * DEG, hint: () => [note([0, -3.1], 'north is up the circle')] },
    { test: (p, { L, s }) => Math.abs(wrap(p - (s * L) / 2)) < 8 * DEG || Math.abs(wrap(p - 2 * s * L)) < 8 * DEG, hint: () => [note([0, -3.1], 'ball arc = plate length')] },
  ],
}));

type GcK = 'gc' | 'lat' | 'mer' | 'alt';
type GcI = { u0: number; beta: number; opts: GcK[]; answer: number };
const rodrigues = (p: P3, ax: P3, a: number): P3 => { const c = Math.cos(a), s = Math.sin(a), d = d3(ax, p); const cr: P3 = [ax[1] * p[2] - ax[2] * p[1], ax[2] * p[0] - ax[0] * p[2], ax[0] * p[1] - ax[1] * p[0]]; return [p[0] * c + cr[0] * s + ax[0] * d * (1 - c), p[1] * c + cr[1] * s + ax[1] * d * (1 - c), p[2] * c + cr[2] * s + ax[2] * d * (1 - c)]; };
function gcCurve(i: GcI, k: GcK): P3[] {
  const P0 = sph(i.u0, V0), T = p3add(mulT(tE(i.u0, V0), Math.cos(i.beta)), tN(i.u0, V0), Math.sin(i.beta));
  switch (k) {
    case 'gc': return sphPath((s) => p3add(mulT(P0, Math.cos(PI * s)), T, Math.sin(PI * s)), 40);
    case 'lat': return sphPath((s) => sph(i.u0, V0 + PI * s), 40);
    case 'mer': return sphPath((s) => sph(i.u0 + (PI / 2 - i.u0) * s, V0), 20);
    case 'alt': {
      if (i.beta !== 0) return sphPath((s) => { const u = i.u0 + 1.4 * s * Math.sin(i.beta); return sph(Math.min(u, 1.5), V0 + (1.4 * s * Math.cos(i.beta)) / Math.cos(Math.min(u, 1.5))); }, 40);
      const rho = 0.45, axis = rodrigues(P0, normT(crossT(P0, T)), rho);
      return sphPath((s) => rodrigues(P0, axis, 2 * PI * s), 40);
    }
  }
}
function mulT(a: P3, s: number): P3 { return [a[0] * s, a[1] * s, a[2] * s]; }
function crossT(a: P3, b: P3): P3 { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
function normT(a: P3): P3 { const l = Math.hypot(...a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; }
const gcCard = (i: GcI) => (k: GcK): Scene2 => {
  const c: V2 = [0, 0], R = 1.6, T = p3add(mulT(tE(i.u0, V0), Math.cos(i.beta)), tN(i.u0, V0), Math.sin(i.beta));
  return scene2([-1.9, -1.8, 1.9, 1.8], circ(c, R, 'given', { width: 1.8 }), ...sphCurve(sphPath((s) => sph(0, 2 * PI * s), 40), c, R, 'fixed', 1.2, false),
    ...sphCurve(gcCurve(i, k), c, R, 'accent', 2.6), pt(proj(sph(i.u0, V0), c, R), 'given', 6),
    { k: 'arrow', from: proj(sph(i.u0, V0), c, R), to: proj(p3add(sph(i.u0, V0), T, 0.45), c, R), role: 'given', width: 2.5 });
};
P.push(defineProbe<GcI, number>({
  id: 'nonholonomic.rolling-arc-equality/straight-is-great-circle', concept: 'nonholonomic.rolling-arc-equality', pattern: 'pick-picture',
  prompt: 'Which curve does the ball contact trace?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<GcK>(r, 'gc', ['lat', 'mer', 'alt']); return { u0: r.pick([30, 40]) * DEG, beta: r.pick([0, 0, 30]) * DEG, opts: options, answer }; },
  scene: (i) => {
    const c: V2 = [-2.8, 0], R = 2.6, T = p3add(mulT(tE(i.u0, V0), Math.cos(i.beta)), tN(i.u0, V0), Math.sin(i.beta));
    return scene2([-6.4, -3.2, 6.4, 3.2],
      ...ballEls(c, R), pt(proj(sph(i.u0, V0), c, R), 'given', 8),
      txt(addP(proj(sph(i.u0, V0), c, R), mulP(normP(subP(proj(p3add(sph(i.u0, V0), T, 0.45), c, R), proj(sph(i.u0, V0), c, R))), -0.55)), 'start', 13),
      { k: 'arrow', from: proj(sph(i.u0, V0), c, R), to: proj(p3add(sph(i.u0, V0), T, 0.45), c, R), role: 'accent', width: 3 },
      rect(1.4, -2.4, 6.2, 2.4, 'fixed', false, 1.5), txt([5.4, 2.0], 'plate', 14, 'fixed'),
      arr([2.0, -1.6], [5.6, 1.4], 'accent', 3), pt([2.0, -1.6], 'given', 7), txt([3.4, 0.6], 'straight', 15, 'accent'),
      txt([-2.8, 2.95], i.beta === 0 ? `latitude ${n(i.u0 / DEG)}°, east` : `latitude ${n(i.u0 / DEG)}°, NE`, 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.opts.map(gcCard(i)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => sphCurve(gcCurve(i, 'gc'), [-2.8, 0], 2.6, 'truth', 3),
  hints: (i) => [
    [ring(proj(sph(i.u0, V0), [-2.8, 0], 2.6), 0.45)],
    [note([3.8, -2.0], 'no plate turning', 14)],
    [note([-2.8, -2.95], 'shortest ball path', 14)],
    [note([3.8, -2.7], 'crosses equator twice', 14)],
  ],
  misconceptions: optMis<GcI>(4, (i, k) => [note([0, -3.0], i.opts[k] === 'lat' ? 'latitude circles bend sideways' : i.opts[k] === 'mer' ? 'keep the start heading' : 'that one keeps turning')]),
}));

// ═════════════════════════ nonholonomic.square-loop-relocation ═════════════════════════
const fSq = (x: number) => 2 * x - 2 * Math.atan((2 * x) / PI);
const fSqInv = (l: number) => { let a = 0, b = PI / 2; for (let k = 0; k < 60; k++) { const m = (a + b) / 2; if (fSq(m) < l) a = m; else b = m; } return (a + b) / 2; };
const sqAxes = (): El2[] => [
  arr([0, 0], [1.85, 0], 'fixed', 1.5), arr([0, 0], [0, 1.85], 'fixed', 1.5), txt([1.9, -0.12], 'x', 14, 'fixed'), txt([0.1, 1.9], 'f', 14, 'fixed'),
  ...[0.5, 1, 1.5].flatMap((v): El2[] => [seg([v, -0.025], [v, 0.025], 'fixed', 1.2), txt([v, -0.1], n(v), 12, 'fixed'), seg([-0.025, v], [0.025, v], 'fixed', 1.2), txt([-0.1, v], n(v), 12, 'fixed')]),
  txt([1.1, 1.82], 'f(x) = 2x − 2tan⁻¹(2x/π)', 15),
];
type SqI = { l: number };
P.push(defineProbe<SqI, number>({
  id: 'nonholonomic.square-loop-relocation/solve-x', concept: 'nonholonomic.square-loop-relocation', pattern: 'place-point',
  prompt: 'Which side x shifts the contact by l?', difficulty: 3,
  generate: (r) => ({ l: r.pick([0.2, 0.3, 0.5, 0.7, 0.9, 1.1, 1.3]) }),
  scene: ({ l }) => scene2([-0.3, -0.4, 2.1, 2.0], ...sqAxes(),
    { k: 'curve', f: fSq, from: 0, to: 1.7, role: 'given', width: 2.5 },
    seg([0, l], [1.75, l], 'accent', 2, true), txt([1.95, l + 0.06], `l = ${n(l)}`, 14, 'accent'),
    seg([PI / 2, -0.03], [PI / 2, 0.03], 'given', 2), txt([PI / 2, 0.1], 'π/2', 12)),
  widget: () => ({ k: 'value', min: 0, max: 1.6, step: 0.02, start: 0, display: 'numberline' }),
  tolerance: 0.05,
  truth: ({ l }) => cl(fSqInv(l)),
  live: (_i, p) => [seg([p, 0], [p, fSq(p)], 'pred', 1.8, true), pt([p, fSq(p)], 'pred', 6)],
  reveal: ({ l }) => [truthPoint([fSqInv(l), l], `x = ${n(fSqInv(l))}`), seg([fSqInv(l), 0], [fSqInv(l), l], 'truth', 2, true)],
  hints: ({ l }) => [
    [ring([0, l], 0.08)],
    [nudge([0.05, l + 0.06], [0.45, l + 0.06], 'across to f')],
    [bracket(Math.max(0, fSqInv(l) - 0.15), Math.min(1.6, fSqInv(l) + 0.15), 0)],
    [note([1.2, 0.35], 'f rises: one x', 14)],
  ],
  misconceptions: [
    { test: (p, { l }) => Math.abs(p - l) < 0.05 && Math.abs(fSqInv(l) - l) > 0.1, hint: () => [note([1.1, 1.6], 'x is not l: read f', 14)] },
  ],
}));

type SqbI = { a: number };
P.push(defineProbe<SqbI, V2>({
  id: 'nonholonomic.square-loop-relocation/value-at-half-pi', concept: 'nonholonomic.square-loop-relocation', pattern: 'place-point',
  prompt: 'Where is the curve at x = π/2?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.6, 0.8, 1.0]) }),
  scene: ({ a }) => scene2([-0.3, -0.4, 2.1, 2.0], ...sqAxes(),
    { k: 'curve', f: fSq, from: 0, to: a, role: 'given', width: 2.5 }, { k: 'curve', f: fSq, from: a, to: a + 0.15, role: 'fixed', width: 1.5, dash: true },
    seg([PI / 2, -0.03], [PI / 2, 0.03], 'given', 2), txt([PI / 2, 0.1], 'π/2', 12), seg([PI / 2, 0], [PI / 2, 1.75], 'fixed', 1, true)),
  widget: () => ({ k: 'point', start: [0.3, 1.6], snap: 0.05 }),
  tolerance: 0.1,
  truth: () => [cl(PI / 2), cl(PI / 2)],
  reveal: () => [truthPoint([PI / 2, PI / 2], 'π/2'), { k: 'curve', f: fSq, from: 0, to: PI / 2, role: 'truth', width: 2 }],
  hints: () => [
    [box([1.1, 1.82], 1.5, 0.14)],
    [note([1.15, 0.45], '2x/π = 1 here', 14)],
    [note([1.15, 0.3], 'tan⁻¹ 1 = π/4', 14)],
    [note([1.15, 0.15], 'π − 2·π/4', 14)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p[1] - PI / 4) < 0.1, hint: () => [note([0.9, 1.55], '2 tan⁻¹ 1 = π/2', 14)] },
    { test: (p) => Math.abs(p[0] - PI / 2) > 0.1, hint: () => [note([0.9, 1.55], 'go to x = π/2 ≈ 1.57', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.geometric-phase-applications ═════════════════════════
type SatI = { th1: number; a2: number; b2: number };
const satEls = (c: V2, a: number, role: Role = 'given'): El2[] => {
  const R = (p: V2): V2 => addP(c, [p[0] * Math.cos(a) - p[1] * Math.sin(a), p[0] * Math.sin(a) + p[1] * Math.cos(a)]);
  const sq = (pts: V2[]) => poly(pts.map(R), role, 2, { closed: true });
  return [sq([[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]]), sq([[0.5, -0.18], [1.4, -0.18], [1.4, 0.18], [0.5, 0.18]]), sq([[-0.5, -0.18], [-1.4, -0.18], [-1.4, 0.18], [-0.5, 0.18]])];
};
P.push(defineProbe<SatI, number>({
  id: 'nonholonomic.geometric-phase-applications/bigger-loop', concept: 'nonholonomic.geometric-phase-applications', pattern: 'set-value',
  prompt: 'How far does loop B turn the satellite?', difficulty: 2,
  generate: (r) => { for (let k = 0; k < 40; k++) { const th1 = r.pick([6, 8, 10, 12]), a2 = r.pick([1, 1.5, 2]), b2 = r.pick([1, 1.5, 2]); if (a2 * b2 !== 1 && th1 * a2 * b2 <= 48) return { th1, a2, b2 }; } return { th1: 8, a2: 2, b2: 1.5 }; },
  scene: ({ th1, a2, b2 }) => scene2([-6.6, -3.4, 6.6, 3.6],
    arr([-6.2, -2.6], [-1.2, -2.6], 'fixed', 1.4), arr([-6.2, -2.6], [-6.2, 2.0], 'fixed', 1.4), txt([-1.2, -2.95], 'rotor 1', 12, 'fixed'), txt([-6.2, 2.3], 'rotor 2', 12, 'fixed'),
    poly([[-5.8, -2.2], [-4.8, -2.2], [-4.8, -1.2], [-5.8, -1.2]], 'accent', 2.5, { closed: true }), txt([-5.3, -0.9], 'A', 15, 'accent'),
    poly([[-4.2, -2.2], [-4.2 + a2 * 1.2, -2.2], [-4.2 + a2 * 1.2, -2.2 + b2 * 1.2], [-4.2, -2.2 + b2 * 1.2]], 'given', 2.5, { closed: true }), txt([-4.2 + a2 * 0.6, -2.2 + b2 * 1.2 + 0.3], 'B', 15),
    txt([-5.3, -2.6 - 0.35], '1 × 1', 12, 'accent'), txt([-4.2 + a2 * 0.6, -2.95], `${n(a2)} × ${n(b2)}`, 12),
    ...satEls([1.6, 1.6], th1 * DEG, 'accent'), txt([1.6, 3.1], `A: ${th1}°`, 16, 'accent'),
    ...satEls([4.6, -1.0], 0, 'fixed'), txt([4.6, 0.6], 'B: ?', 16), txt([3.0, -3.0], 'small loops', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 60, step: 1, start: 0, display: 'slider' }),
  tolerance: 1.5,
  truth: ({ th1, a2, b2 }) => cl(th1 * a2 * b2),
  live: (_i, p) => satEls([4.6, -1.0], p * DEG, 'pred'),
  reveal: ({ th1, a2, b2 }) => [...satEls([4.6, -1.0], th1 * a2 * b2 * DEG, 'truth'), truthText([4.6, -2.6], `${n(th1 * a2 * b2)}°`, 18)],
  hints: ({ a2, b2 }) => [
    [ring([-4.2 + a2 * 0.6, -2.2 + b2 * 0.6], 0.5 + 0.4 * Math.max(a2, b2))],
    [note([1.3, -0.9], 'turn ∝ loop area', 14)],
    [note([1.3, -1.6], 'area A = 1', 14)],
    [note([1.3, -2.3], `area B = ${n(a2 * b2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { th1 }) => Math.abs(p - th1) < 1.5, hint: () => [note([0, -3.2], 'bigger loop, more turn')] },
    { test: (p, { th1, a2, b2 }) => Math.abs(p - th1 * (a2 + b2) / 2) < 1.5 && Math.abs((a2 + b2) / 2 - a2 * b2) > 0.2, hint: () => [note([0, -3.2], 'area, not perimeter')] },
  ],
}));

type CilK = 'opp' | 'same' | 'twice' | 'none';
type CilI = { v: 'rev' | 'shift' | 'twice'; dir: number; opts: CilK[]; answer: number };
const cilTruth = (v: CilI['v']): CilK => (v === 'rev' ? 'opp' : v === 'shift' ? 'same' : 'twice');
const swimmer = (c: V2, role: Role = 'given'): El2[] => [
  poly(circlePts([0, 0], 1, 24).map((p) => addP(c, [p[0] * 0.8, p[1] * 0.4])), role, 2.2, { closed: true }),
  ...[-0.5, -0.1, 0.3].map((x) => poly([addP(c, [x, 0.38]), addP(c, [x - 0.2, 0.8]), addP(c, [x - 0.45, 0.95])], role, 1.5)),
];
P.push(defineProbe<CilI, number>({
  id: 'nonholonomic.geometric-phase-applications/cilia-cycle', concept: 'nonholonomic.geometric-phase-applications', pattern: 'pick-picture',
  prompt: 'Change the beat cycle. Where does it swim?', difficulty: 2,
  promptFor: ({ v }) => (v === 'rev' ? 'Reverse the beat. Which way now?' : v === 'shift' ? 'Start the beat elsewhere. Which way?' : 'Beat the cycle twice. Where?'),
  generate: (r) => { const v = r.pick(['rev', 'rev', 'shift', 'twice'] as const), t = cilTruth(v); const { options, answer } = shuffled<CilK>(r, t, (['opp', 'same', 'twice', 'none'] as CilK[]).filter((k) => k !== t)); return { v, dir: r.sign(), opts: options, answer }; },
  scene: ({ v, dir }) => {
    const loop = circlePts([-3.6, 0.2], 1.4, 40), rev = v === 'rev';
    return scene2([-6.6, -3.4, 6.6, 3.4],
      arr([-5.4, -1.6], [-1.6, -1.6], 'fixed', 1.4), arr([-5.4, -1.6], [-5.4, 2.0], 'fixed', 1.4), txt([-1.7, -1.95], 'cilium 1', 12, 'fixed'), txt([-5.4, 2.3], 'cilium 2', 12, 'fixed'),
      poly(loop, 'accent', 2.5, { closed: true }), arr(loop[8]!, loop[10]!, 'accent', 3), txt([-3.6, 0.2], 'forward', 13, 'accent'),
      ...(v === 'shift' ? [pt(loop[25]!, 'given', 8, 'new start')] : v === 'twice' ? [txt([-3.6, -0.4], '× 2', 18)] : [arr(loop[32]!, loop[30]!, 'given', 3), txt([-3.6, -0.4], 'reversed', 13)]),
      ...swimmer([3.4, 1.6]), arr([3.4, 0.9], [3.4 + dir * 1.6, 0.9], 'accent', 3), txt([3.4 + dir * 0.8, 0.45], 'forward cycle', 13, 'accent'),
      ...swimmer([3.4, -1.6], 'fixed'), txt([3.4, -2.6], rev ? 'reversed: ?' : '?', 15));
  },
  widget: ({ dir, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-2.6, -1.4, 2.6, 1.4], ...swimmer([0, 0.3]),
    ...(o === 'none' ? [pt([0, -0.6], 'given', 7), txt([0, -1.0], 'stays', 13, 'fixed')] : [arr([0, -0.6], [dir * (o === 'opp' ? -1 : 1) * (o === 'twice' ? 2.3 : 1.15), -0.6], 'given', 3)]))) }),
  truth: ({ answer }) => answer,
  reveal: ({ v }) => [truthText([3.4, -3.05], v === 'rev' ? 'opposite way' : v === 'shift' ? 'same way' : 'twice as far', 16)],
  hints: ({ v }) => [
    [ring([-3.6, 0.2], 1.7)],
    [note([0, 2.9], 'net ∝ signed area', 14)],
    [note([0, 2.3], v === 'rev' ? 'area sign flips' : v === 'shift' ? 'same area' : 'area counted twice', 14)],
    [note([0, -2.9], v === 'rev' ? 'reverse the arrow' : v === 'shift' ? 'start is irrelevant' : 'distance adds up', 14)],
  ],
  misconceptions: optMis<CilI>(4, (i, k) => [note([0, -3.1], i.opts[k] === 'none' ? 'loops always move it' : i.v === 'rev' ? 'reversed area flips direction' : i.v === 'shift' ? 'the loop is unchanged' : 'two loops, twice the area')]),
}));

// ═════════════════════════ nonholonomic.nilpotent-test ═════════════════════════
const SUPS = '⁰¹²³⁴⁵⁶⁷⁸⁹';
const monoStr = (e: number[]) => e.map((p, i) => (p === 0 ? '' : `q${sb(i + 1)}${p === 1 ? '' : SUPS[p]}`)).join('');
const polyStr = (p: PolyQ) => [...p].map(([k, c], j) => { const m = monoStr(k.split(',').map(Number)); const a = Math.abs(c); return `${c < 0 ? '−' : j ? '+' : ''}${a === 1 && m ? '' : n(a)}${m}`; }).join('');
const vfStr = (f: VF) => { const coef = (p: PolyQ) => { const s = polyStr(p); return p.size > 1 ? `(${s})` : s === '1' ? '' : s === '−1' ? '−' : s; }; const parts = f.map((p, i) => (p.size ? `${coef(p)}∂${sb(i + 1)}` : '')).filter(Boolean); return parts.length ? parts.join(' + ').replace(/\+ −/g, '− ') : '0'; };
type NilModel = { eqs: string[]; g: VF[] };
const NIL_MODELS: NilModel[] = [
  { eqs: ['q̇₃ = q₁u₂'], g: [vf([0, 1, []]), vf([1, 1, []], [2, 1, [1]])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₁²u₂'], g: [vf([0, 1, []]), vf([1, 1, []], [2, 1, [1]], [3, 1, [2]])] },
  { eqs: ['q̇₃ = q₂u₁', 'q̇₄ = q₃u₁'], g: [vf([0, 1, []], [2, 1, [0, 1]], [3, 1, [0, 0, 1]]), vf([1, 1, []])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₂u₁'], g: [vf([0, 1, []], [3, 1, [0, 1]]), vf([1, 1, []], [2, 1, [1]])] },
  { eqs: ['q̇₃ = q₂u₁', 'q̇₄ = q₃u₁', 'q̇₅ = q₄u₁'], g: [vf([0, 1, []], [2, 1, [0, 1]], [3, 1, [0, 0, 1]], [4, 1, [0, 0, 0, 1]]), vf([1, 1, []])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₁²u₂', 'q̇₅ = q₁³u₂'], g: [vf([0, 1, []]), vf([1, 1, []], [2, 1, [1]], [3, 1, [2]], [4, 1, [3]])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₃u₁'], g: [vf([0, 1, []], [3, 1, [0, 0, 1]]), vf([1, 1, []], [2, 1, [1]])] },
];
const NIL_L = NIL_MODELS.map((m) => vanishLength(m.g));
type NlI = { m: number };
P.push(defineProbe<NlI, number>({
  id: 'nonholonomic.nilpotent-test/vanishing-length', concept: 'nonholonomic.nilpotent-test', pattern: 'count',
  prompt: 'At what length do all brackets vanish?', difficulty: 4,
  generate: (r) => ({ m: r.int(0, NIL_MODELS.length - 1) }),
  scene: ({ m }) => {
    const M = NIL_MODELS[m]!;
    return scene2([-6.4, -3.4, 6.4, 3.4],
      txt([-3.6, 2.8], 'q̇₁ = u₁, q̇₂ = u₂', 18), ...M.eqs.map((s, k) => txt([-3.6, 2.0 - k * 0.75], s, 18, 'accent')),
      txt([3.0, 2.8], `g₁ = ${vfStr(M.g[0]!)}`, 15), txt([3.0, 2.1], `g₂ = ${vfStr(M.g[1]!)}`, 15),
      txt([3.0, 0.9], '[f, g] = (∂g/∂q)f − (∂f/∂q)g', 14, 'fixed'),
      txt([0, -1.4], 'length = number of g’s', 15, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ m }) => NIL_L[m]!,
  reveal: ({ m }) => [truthText([0, -2.4], `length ${NIL_L[m]}: all 0`, 22)],
  hints: ({ m }) => {
    const M = NIL_MODELS[m]!, b = vBr(M.g[0]!, M.g[1]!);
    return [
      [box([-3.6, 2.0 - ((M.eqs.length - 1) * 0.75) / 2], 4.2, M.eqs.length * 0.75 + 0.1)],
      [note([3.0, 0.2], 'brackets drop degree', 14)],
      [note([3.0, -0.5], `[g₁, g₂] = ${vfStr(b)}`, 14)],
      [note([-3.6, -0.5], 'constants vanish next', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === NIL_L[m]! - 1, hint: () => [note([0, -3.1], 'that length still survives')] },
    { test: (p, { m }) => p === NIL_L[m]! + 1, hint: () => [note([0, -3.1], 'one level earlier already')] },
  ],
}));

const ADD_YES = ['q₂²u₁', 'q₄u₁', 'q₁q₂u₂', 'q₃u₁'];
const ADD_YES_F: [number, number, number[]][] = [[0, 1, [0, 2]], [0, 1, [0, 0, 0, 1]], [1, 1, [1, 1]], [0, 1, [0, 0, 1]]];
const ADD_NO = ['sin(q₁)u₂', 'e^(q₂)u₁', 'cos(q₂)u₁', 'e^(q₁)u₂'];
const ADD_OK = ADD_YES_F.map(([inp, c, e]) => { const base = NIL_MODELS[1]!.g; const g = base.map((f) => f.map((p) => new Map(p))); g[inp]![4] = pAdd(g[inp]![4]!, mono(c, E(...e))); return vanishLength(g) < 99; });
type AddI = { cards: { s: string; ok: boolean }[] };
P.push(defineProbe<AddI, number[]>({
  id: 'nonholonomic.nilpotent-test/keeps-nilpotent', concept: 'nonholonomic.nilpotent-test', pattern: 'pick-picture',
  prompt: 'Pick every added equation that stays nilpotent.', difficulty: 3,
  generate: (r) => {
    const ny = r.int(1, 3), yes = r.shuffle(ADD_YES.map((s, k) => ({ s, ok: ADD_OK[k]! }))).slice(0, ny), no = r.shuffle(ADD_NO.map((s) => ({ s, ok: false }))).slice(0, 4 - ny);
    return { cards: r.shuffle([...yes, ...no]) };
  },
  scene: () => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([0, 2.8], 'q̇₁ = u₁, q̇₂ = u₂', 18), txt([0, 2.0], 'q̇₃ = q₁u₂, q̇₄ = q₁²u₂', 18),
    txt([0, 0.9], 'nilpotent of order 3', 15, 'fixed'), txt([0, -0.4], 'add q̇₅ = ?', 22, 'accent')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(`q̇₅ = ${c.s}`, 20)) }),
  truth: ({ cards }) => cards.map((c, k) => (c.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.5], 'polynomials stop', 18), truthText([0, -2.3], 'sin, e^(q) never do', 16)],
  hints: () => [
    [box([0, 2.0], 5.6, 0.7)],
    [note([0, -1.3], 'brackets differentiate', 15)],
    [note([0, -2.0], 'polynomial: degree drops', 15)],
    [note([0, -2.7], '∂ sin = cos, ∂ cos = −sin', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => !cards[k]!.ok), hint: () => [note([0, -3.0], 'sin and e^(q) never vanish')] },
    { test: (p, { cards }) => cards.some((c, k) => c.ok && !p.includes(k)), hint: () => [note([0, -3.0], 'polynomial terms run out')] },
  ],
}));

// ═════════════════════════ nonholonomic.optimal-input-higher-derivatives ═════════════════════════
type UddI = { u: V2; w: number };
P.push(defineProbe<UddI, V2>({
  id: 'nonholonomic.optimal-input-higher-derivatives/input-acceleration', concept: 'nonholonomic.optimal-input-higher-derivatives', pattern: 'place-vector',
  prompt: 'Draw ü at the tip of u.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 40; k++) { const u: V2 = [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 0, 1, 2])], w = r.pick([0.5, 1, 1.5]); const L = Math.hypot(u[0], u[1]); if (L <= 2.3 && L >= 1) return { u, w }; }
    return { u: [2, 0], w: 1 };
  },
  scene: ({ u, w }) => {
    const ud: V2 = [-w * u[1], w * u[0]], L = Math.hypot(u[0], u[1]);
    return scene2([-6.6, -3.6, 4.4, 3.6],
      ...[-3, -2, -1, 1, 2, 3].flatMap((x): El2[] => [seg([x, -3.3], [x, 3.3], 'fixed', 0.6, true), seg([-3.3, x], [3.3, x], 'fixed', 0.6, true)]),
      arr([-3.4, 0], [3.5, 0], 'fixed', 1.4), arr([0, -3.4], [0, 3.5], 'fixed', 1.4), txt([3.6, -0.3], 'u₁', 13, 'fixed'), txt([0.3, 3.5], 'u₂', 13, 'fixed'),
      circ([0, 0], L, 'fixed', { dash: true, width: 1.2 }),
      arr([0, 0], u, 'given', 3, 'u'), arr(u, addP(u, mulP(ud, 0.6)), 'accent', 2.5, 'u̇ (scaled)'),
      txt([-5.0, 3.0], 'u̇ = Ωu', 18), txt([-5.0, 2.2], `Ω = [0 −w; w 0]`, 14), txt([-5.0, 1.4], `w = ${n(w)}`, 18, 'accent'),
      txt([-5.0, 0.2], 'Brockett system', 13, 'fixed'), txt([-5.0, -0.4], '[gᵢ, [gⱼ, gₖ]] = 0', 13, 'fixed'), txt([-5.0, -1.0], 'w stays constant', 13, 'fixed'));
  },
  widget: ({ u }) => ({ k: 'vector', from: u, start: addP(u, [0.5, 0.5]), snap: 0.25 }),
  tolerance: 0.3,
  truth: ({ u, w }) => [cl(u[0] - w * w * u[0]), cl(u[1] - w * w * u[1])],
  reveal: ({ u, w }) => [truthArrow(u, [u[0] - w * w * u[0], u[1] - w * w * u[1]], 'ü = −w²u')],
  hints: ({ u, w }) => {
    const ud: V2 = [-w * u[1], w * u[0]], L = Math.hypot(u[0], u[1]);
    return [
      [ring(addP(u, mulP(ud, 0.3)), 0.45)],
      [note([-5.0, -1.6], 'ü = Ω u̇', 15)],
      [nudge(u, mulP(u, 1 - 0.7 / L)), note([-5.0, -2.2], 'turn u̇ again', 14)],
      [note([-5.0, -2.8], `|ü| = w²|u| = ${n(w * w * L)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { u, w }) => Math.hypot(p[0] - u[0] - w * w * u[0], p[1] - u[1] - w * w * u[1]) < 0.3, hint: () => [note([-5.0, -3.35], 'ü points inward')] },
    { test: (p, { u, w }) => Math.hypot(p[0] - u[0] + w * u[0], p[1] - u[1] + w * u[1]) < 0.3 && w !== 1, hint: () => [note([-5.0, -3.35], 'Ω twice: w², not w')] },
    { test: (p, { u, w }) => Math.hypot(p[0] - u[0] + w * u[1], p[1] - u[1] - w * u[0]) < 0.3, hint: () => [note([-5.0, -3.35], 'that is u̇, apply Ω again')] },
  ],
}));

type UskI = { brock: boolean; w: number; a: number; b: number };
const uskTruth = ({ brock, w, a, b }: UskI) => Array.from({ length: 33 }, (_, k) => { const t = (2 * PI * k) / 32; return cl(brock ? a * Math.cos(w * t) - b * Math.sin(w * t) : a); });
P.push(defineProbe<UskI, number[]>({
  id: 'nonholonomic.optimal-input-higher-derivatives/sketch-u1', concept: 'nonholonomic.optimal-input-higher-derivatives', pattern: 'sketch-curve',
  prompt: 'Sketch the optimal u₁ over time.', difficulty: 3,
  generate: (r) => { const brock = r() < 0.7; let a = 1, b = 1; for (let k = 0; k < 20; k++) { a = r.pick([-2, -1, 1, 2]); b = r.pick([-1, 0, 1]); if (Math.hypot(a, b) <= 2.3) break; } return { brock, w: r.pick([1, 2]), a, b }; },
  scene: (i) => scene2([-3.4, -3.2, 7.0, 3.6],
    arr([0, 0], [6.7, 0], 'fixed', 1.4), seg([0, -2.7], [0, 2.7], 'fixed', 1.4), txt([6.8, -0.35], 't', 13, 'fixed'), txt([-0.4, 2.7], 'u₁', 15),
    ...[1, 2].flatMap((y): El2[] => [seg([-0.08, y], [0.08, y], 'fixed', 1.2), txt([-0.35, y], String(y), 12, 'fixed'), seg([-0.08, -y], [0.08, -y], 'fixed', 1.2), txt([-0.4, -y], `−${y}`, 12, 'fixed')]),
    ...[PI, 2 * PI].flatMap((t, k): El2[] => [seg([t, -0.08], [t, 0.08], 'fixed', 1.2), txt([t, -0.35], k ? '2π' : 'π', 12, 'fixed')]),
    pt([0, i.a], 'accent', 7), arr([0, i.a], [0.6, i.a + 0.6 * (i.brock ? -i.w * i.b : 0)], 'accent', 2.2),
    txt([-1.9, 3.1], i.brock ? 'q̇₃ = q₁u₂ − q₂u₁' : 'q̇₃ = q₂u₁ + q₁u₂', 14), txt([-1.9, 2.4], i.brock ? '[g₁, g₂] ≠ 0' : '[g₁, g₂] = 0', 14, 'accent'),
    txt([-1.9, 1.5], `u(0) = (${n(i.a)}, ${n(i.b)})`, 13), txt([-1.9, 0.9], i.brock ? `w = ${i.w}` : 'u̇ = Ωu', 14)),
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: 33, yMin: -2.6, yMax: 2.6 }),
  truth: uskTruth,
  judge: (p, i) => { const t = uskTruth(i), e = Math.sqrt(p.reduce((s, y, k) => s + (y - t[k]!) ** 2, 0) / p.length); return { ok: e <= 0.4, err: e }; },
  reveal: (i) => [poly(uskTruth(i).map((y, k): V2 => [(2 * PI * k) / 32, y]), 'truth', 3)],
  hints: (i) => {
    const A = Math.hypot(i.a, i.b);
    return [
      [box([-1.9, 2.4], 2.6, 0.6)],
      [note([3.4, 3.1], i.brock ? 'u turns at rate w' : 'Ω = 0: u̇ = 0', 14)],
      [seg([0, A], [6.4, A], 'hint', 1.5), seg([0, -A], [6.4, -A], 'hint', 1.5), note([5.2, A + 0.25], i.brock ? '|u| fixed' : 'stays here', 13)],
      i.brock ? [mark([(PI / i.w) * 1, -i.a]), note([PI / i.w, -i.a - 0.35], `t = π/${i.w}`, 12)] : [mark([PI, i.a]), note([PI, i.a + 0.35], `still ${n(i.a)}`, 12)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.brock && Math.max(...p) - Math.min(...p) < 0.6, hint: () => [note([3.4, -3.0], 'Ω ≠ 0 rotates u')] },
    { test: (p, i) => !i.brock && Math.max(...p) - Math.min(...p) > 1.0, hint: () => [note([3.4, -3.0], 'Ω = 0: u stays put')] },
  ],
}));

// ═════════════════════════ nonholonomic.optimal-inputs-with-drift ═════════════════════════
type DrCase = 'nodrift' | 'drift' | 'commute';
type DrK = 'circle' | 'wander' | 'dot' | 'line';
type DrI = { cs: DrCase; opts: DrK[]; answer: number };
const drTruth = (cs: DrCase): DrK => (cs === 'nodrift' ? 'circle' : cs === 'drift' ? 'wander' : 'dot');
const drCard = (k: DrK): Scene2 => scene2([-2.2, -2.0, 2.2, 2.0], seg([-2.0, 0], [2.0, 0], 'fixed', 1), seg([0, -1.9], [0, 1.9], 'fixed', 1),
  ...(k === 'circle' ? [poly(circlePts([0, 0], 1.3, 40), 'given', 2.5, { closed: true })]
    : k === 'wander' ? [poly(Array.from({ length: 61 }, (_, s): V2 => { const t = (4 * PI * s) / 60; const r = 0.5 + 0.22 * t; return [r * Math.cos(t), r * Math.sin(t)]; }).filter((p) => Math.hypot(...p) < 1.9), 'given', 2.5)]
      : k === 'dot' ? [pt([0.9, 0.7], 'given', 9)] : [seg([-1.4, -1.1], [1.4, 1.1], 'given', 2.5)]),
  pt([0, 0], 'fixed', 4));
P.push(defineProbe<DrI, number>({
  id: 'nonholonomic.optimal-inputs-with-drift/norm-path', concept: 'nonholonomic.optimal-inputs-with-drift', pattern: 'pick-picture',
  prompt: 'Which path does u(t) trace?', difficulty: 3,
  generate: (r) => { const cs = r.pick(['nodrift', 'drift', 'drift', 'commute'] as const), t = drTruth(cs); const { options, answer } = shuffled<DrK>(r, t, (['circle', 'wander', 'dot', 'line'] as DrK[]).filter((k) => k !== t)); return { cs, opts: options, answer }; },
  scene: ({ cs }) => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([0, 2.8], 'u̇ = Ω(q, p)u + (pᵀ[f, gᵢ])ᵢ', 20), txt([0, 2.0], 'Ω skew: Ωᵀ = −Ω', 15, 'fixed'),
    txt([0, 0.6], cs === 'drift' ? 'q̇ = f + g₁u₁ + g₂u₂' : 'q̇ = g₁u₁ + g₂u₂', 20, 'accent'),
    txt([0, -0.3], cs === 'drift' ? '[f, gᵢ] ≠ 0' : cs === 'nodrift' ? 'f = 0, [g₁, g₂] ≠ 0' : 'f = 0, [g₁, g₂] = 0', 18, 'accent'),
    txt([0, -1.6], 'u in the (u₁, u₂) plane', 14, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(drCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ cs }) => [truthText([0, -2.5], cs === 'nodrift' ? '‖u‖ constant' : cs === 'drift' ? '‖u‖ changes' : 'u constant', 20)],
  hints: ({ cs }) => [
    [box([0, 2.8], 7.0, 0.75)],
    [note([0, -2.2], 'skew Ω keeps ‖u‖', 14)],
    [note([0, -2.8], cs === 'drift' ? 'extra term ≠ 0' : cs === 'nodrift' ? 'extra term = 0' : 'Ω = 0 here', 14)],
    [note([4.6, 0.6], cs === 'commute' ? 'u̇ = 0' : cs === 'nodrift' ? 'u̇ ⊥ u' : 'pushes off circle', 14)],
  ],
  misconceptions: optMis<DrI>(4, (i, k) => [note([0, -3.0], i.opts[k] === 'circle' ? (i.cs === 'drift' ? 'drift term changes ‖u‖' : 'Ω = 0: nothing rotates') : i.opts[k] === 'dot' ? 'Ω ≠ 0 turns u' : i.opts[k] === 'line' ? 'u̇ = Ωu never points outward' : 'no drift: ‖u‖ is constant')]),
}));

type ExI = { p: V2; b1: V2; b2: V2; comm: boolean };
const EX_O: V2 = [3.2, -0.2];
P.push(defineProbe<ExI, V2>({
  id: 'nonholonomic.optimal-inputs-with-drift/extra-term', concept: 'nonholonomic.optimal-inputs-with-drift', pattern: 'place-vector',
  prompt: 'Draw the drift’s extra term in u̇.', difficulty: 3,
  generate: (r) => {
    const comm = r() < 0.3, p = r.pick([[1, 0], [0, 1], [1, 1], [-1, 1]] as V2[]);
    for (let k = 0; k < 40; k++) {
      const b1: V2 = comm ? [0, 0] : [r.int(-2, 2), r.int(-2, 2)], b2: V2 = comm ? [0, 0] : [r.int(-2, 2), r.int(-2, 2)];
      const d1 = p[0] * b1[0] + p[1] * b1[1], d2 = p[0] * b2[0] + p[1] * b2[1];
      if (comm || (Math.abs(d1) <= 2.5 && Math.abs(d2) <= 2.5 && (d1 !== 0 || d2 !== 0) && d1 !== d2)) return { p, b1, b2, comm };
    }
    return { p: [1, 0], b1: [1, 1], b2: [-2, 0], comm: false };
  },
  scene: ({ p, b1, b2, comm }) => {
    const O: V2 = [-3.6, -0.2];
    return scene2([-6.6, -3.4, 6.6, 3.6],
      seg([-6.2, -0.2], [-1.0, -0.2], 'fixed', 1), seg([-3.6, -2.8], [-3.6, 2.6], 'fixed', 1), txt([-3.6, 3.1], 'state space', 13, 'fixed'),
      arr(O, addP(O, p), 'accent', 3, 'p'),
      ...(comm ? [txt([-5.2, -2.4], '[f, g₁] = 0', 14), txt([-2.0, -2.4], '[f, g₂] = 0', 14)]
        : [arr(O, addP(O, b1), 'given', 2.5, '[f, g₁]'), arr(O, addP(O, b2), 'given', 2.5, '[f, g₂]')]),
      seg([0.4, -0.2], [6.0, -0.2], 'fixed', 1), seg([3.2, -3.0], [3.2, 2.6], 'fixed', 1), txt([6.1, -0.5], 'u̇₁', 13, 'fixed'), txt([3.5, 2.7], 'u̇₂', 13, 'fixed'),
      ...[-2, -1, 1, 2].flatMap((v): El2[] => [seg([EX_O[0] + v, EX_O[1] - 0.08], [EX_O[0] + v, EX_O[1] + 0.08], 'fixed', 1.2), seg([EX_O[0] - 0.08, EX_O[1] + v], [EX_O[0] + 0.08, EX_O[1] + v], 'fixed', 1.2)]),
      txt([3.2, 3.2], '(pᵀ[f, g₁], pᵀ[f, g₂])', 15));
  },
  widget: () => ({ k: 'vector', from: EX_O, start: addP(EX_O, [1, 0.5]), snap: 0.5 }),
  tolerance: 0.3,
  truth: ({ p, b1, b2 }) => [EX_O[0] + p[0] * b1[0] + p[1] * b1[1], EX_O[1] + p[0] * b2[0] + p[1] * b2[1]],
  reveal: ({ p, b1, b2, comm }) => comm ? [truthPoint(EX_O, 'zero')] : [truthArrow(EX_O, [EX_O[0] + p[0] * b1[0] + p[1] * b1[1], EX_O[1] + p[0] * b2[0] + p[1] * b2[1]])],
  hints: ({ p, b1, comm }) => {
    const O: V2 = [-3.6, -0.2];
    return [
      [ring(addP(O, p), 0.35)],
      [note([-5.5, 3.1], comm ? 'brackets are zero' : 'dot p with each', 14)],
      [note([-5.5, 2.5], comm ? 'pᵀ0 = 0' : 'first: pᵀ[f, g₁]', 14)],
      comm ? [mark(EX_O, 'origin')] : [seg([EX_O[0] + p[0] * b1[0] + p[1] * b1[1], -2.9], [EX_O[0] + p[0] * b1[0] + p[1] * b1[1], 2.5], 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (pp, { comm }) => comm && Math.hypot(pp[0] - EX_O[0], pp[1] - EX_O[1]) > 0.3, hint: () => [note([0.2, 3.2], '[f, gᵢ] = 0: no extra term')] },
    { test: (pp, { p, b1, b2 }) => Math.hypot(pp[0] - EX_O[0] - (p[0] * b2[0] + p[1] * b2[1]), pp[1] - EX_O[1] - (p[0] * b1[0] + p[1] * b1[1])) < 0.3, hint: () => [note([0.2, 3.2], 'first entry uses [f, g₁]')] },
  ],
}));
