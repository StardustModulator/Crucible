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
import { rk4, rank, svd, planarFK, planarJacobian, wrap, pinv, nullSpace } from '@crucible/math';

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
/** An unknown ladder row: one wide dashed box (its size is the question). */
const unknownRow = (x0: number, y: number, w = 7.4): El2[] => [poly([[x0, y - 0.3], [x0 + w, y - 0.3], [x0 + w, y + 0.3], [x0, y + 0.3]], 'fixed', 1.5, { closed: true, dash: true }), txt([x0 + w + 0.85, y], '? elements', 13, 'fixed')];
/** Reveal: rows `from`..k filled with numbered blue slots B_{j}, numbering continuing from the shorter rows. */
function hallFill(m: number, k: number, from: number, x0: number, yTop: number, dy: number, w = 7.4): El2[] {
  const out: El2[] = []; let j = Array.from({ length: from - 1 }, (_, L) => witt(m, L + 1)).reduce((a, b) => a + b, 0);
  for (let L = from; L <= k; L++) {
    const c = witt(m, L), sw = Math.min(1.25, w / c);
    for (let i = 0; i < c; i++) out.push(...slotBox([x0 + (i + 0.5) * sw, yTop - (L - 1) * dy], `B${sb(++j)}`, 'truth', sw - 0.1, c > 6 ? 11 : 13));
  }
  return out;
}

// ═════════════════════════ nonholonomic.input-to-endpoint-jacobian ═════════════════════════
const chainEqs = (nq: number, x: number, yTop: number, dy = 0.62, size = 16): El2[] =>
  Array.from({ length: nq }, (_, k) => txt([x, yTop - k * dy], k === 0 ? 'q̇₁ = u₁' : k === 1 ? 'q̇₂ = u₂' : `q̇${sb(k + 1)} = q${sb(k)}u₁`, size));
const colBoxes = (x: number, labels: readonly string[], role: Role = 'given', h = 0.5, w = 0.9): El2[] => {
  const y0 = ((labels.length - 1) * h) / 2;
  return labels.flatMap((s, k) => [rect(x - w / 2, y0 - k * h - h / 2, x + w / 2, y0 - k * h + h / 2, role === 'given' ? 'fixed' : role, false, 1.5), txt([x, y0 - k * h], s, 12, role)]);
};
type JacK = 'ok' | 'kFrom1' | 'oneInput' | 'flip' | 'square' | 'rows2';
type JacI = { n: number; N: number; cards: [number, number][]; kinds: JacK[]; answer: number };
const jacCard = (W: number, H: number) => ([r, c]: [number, number]): Scene2 => {
  const ox = (W - c) / 2, els: El2[] = [];
  for (let i = 0; i < r; i++) for (let j = 0; j < c; j++) els.push(rect(ox + j, H - i - 1, ox + j + 1, H - i, 'fixed', false, 1.2));
  return scene2([-0.6, -1.5, W + 0.6, H + 0.4], rect(ox, H - r, ox + c, H, 'given', false, 2.5), ...els, txt([W / 2, -0.75], `${r} × ${c}`, 18));
};
// Ritz basis as in the book: ψ₀ = 1, ψ₂ₖ₋₁ = √2 cos 2kπt, ψ₂ₖ = √2 sin 2kπt, k = 0 … N, so each input has N + 1 coefficients
const psiCurve = (k: number, s: number) => (k === 0 ? 0.6 : (k % 2 ? Math.cos : Math.sin)(2 * PI * Math.ceil(k / 2) * s));
const JAC_NOTE: Record<JacK, string> = { ok: '', kFrom1: 'k starts at 0', oneInput: 'u₁ and u₂ both count', flip: 'rows go with q(1)', square: 'one column per α', rows2: 'one row per qᵢ(1)' };
P.push(defineProbe<JacI, number>({
  id: 'nonholonomic.input-to-endpoint-jacobian/matrix-size', concept: 'nonholonomic.input-to-endpoint-jacobian', pattern: 'pick-picture',
  prompt: 'Which shape has the endpoint Jacobian?', difficulty: 2,
  generate: (r) => {
    let n = 3, N = 2;
    for (let k = 0; k < 20; k++) { n = r.int(3, 5); N = r.int(1, 3); if (2 * (N + 1) !== n) break; }
    const M = 2 * (N + 1), good: [number, number] = [n, M];
    const pool: [JacK, [number, number]][] = [['kFrom1', [n, 2 * N]], ['oneInput', [n, N + 1]], ['flip', [M, n]], ['square', [n, n]], ['rows2', [2, M]]];
    const wrong: [JacK, [number, number]][] = [];
    for (const [kd, c] of pool) if (!(c[0] === n && c[1] === M) && !wrong.some((w) => w[1][0] === c[0] && w[1][1] === c[1]) && wrong.length < 3) wrong.push([kd, c]);
    const { options, answer } = shuffled<[JacK, [number, number]]>(r, ['ok', good], wrong);
    return { n, N, cards: options.map((o) => o[1]), kinds: options.map((o) => o[0]), answer };
  },
  scene: ({ n, N }) => {
    const al = [1, 2].flatMap((i) => Array.from({ length: N + 1 }, (_, k) => `α${sb(i)}${sb(k)}`));
    return scene2([-6.6, -3.6, 6.6, 3.8],
      txt([-5.0, 3.3], 'system', 14, 'fixed'), ...chainEqs(n, -5.0, 2.6),
      txt([-1.6, 3.3], `uᵢ = Σ αᵢₖψₖ`, 18, 'accent'), txt([-1.6, 2.6], `k = 0 … ${N}`, 15, 'accent'),
      ...Array.from({ length: N + 1 }, (_, k): El2 => ({ k: 'param', f: (s) => [-3.0 + 2.8 * s, 1.5 - k * 0.75 + 0.26 * psiCurve(k, s)], from: 0, to: 1, role: 'accent', width: 1.8 })),
      ...Array.from({ length: N + 1 }, (_, k) => txt([-3.4, 1.5 - k * 0.75], `ψ${sb(k)}`, 13, 'fixed')),
      ...colBoxes(1.5, al, 'accent'), txt([1.5, 3.3], 'α', 18, 'accent'),
      ...colBoxes(5.2, Array.from({ length: n }, (_, k) => `q${sb(k + 1)}(1)`)), txt([5.2, 3.3], 'q(1)', 18),
      arr([2.2, 0], [4.5, 0], 'given', 2.5), txt([3.35, 0.45], '∂q(1)/∂α', 16));
  },
  widget: ({ cards }) => ({ k: 'choice', options: cards.map(jacCard(Math.max(...cards.map((c) => c[1])), Math.max(...cards.map((c) => c[0])))) }),
  truth: ({ answer }) => answer,
  reveal: ({ n, N }) => [truthText([3.35, -2.9], `${n} × ${2 * (N + 1)}`, 26), truthText([3.35, -2.2], `${n} rows, ${2 * (N + 1)} columns`, 14)],
  hints: ({ n, N }) => [
    [box([5.2, 0], 1.3, n * 0.5 + 0.3), box([1.5, 0], 1.3, 2 * (N + 1) * 0.5 + 0.3)],
    [note([5.2, -0.25 * n - 0.65], 'rows: outputs', 14)],
    [note([1.5, -0.5 * (N + 1) - 0.65], 'columns: inputs', 14)],
    [note([-1.6, -2.9], `2 inputs × ${N + 1}`, 15), box([-1.6, 2.6], 2.2, 0.55)],
  ],
  misconceptions: optMis<JacI>(4, (i, k) => [note([0, -3.2], JAC_NOTE[i.kinds[k]!], 15)]),
}));

// rank of ∂q(1)/∂α for the chained system, at α = 0 or at a generic α
const PSI = (k: number, t: number) => (k === 0 ? 1 : k === 1 ? Math.SQRT2 * Math.cos(2 * PI * t) : Math.SQRT2 * Math.sin(2 * PI * t));
function chainEnd(nq: number, al: readonly number[], N = 60): { end: number[]; path: V2[] } {
  const u = (t: number, i: number) => [0, 1, 2].reduce((s, k) => s + al[i * 3 + k]! * PSI(k, t), 0);
  let q = new Array(nq).fill(0) as number[]; const path: V2[] = [[0, 0]]; const h = 1 / N;
  for (let s = 0; s < N; s++) {
    q = rk4((t, y) => y.map((_, k) => (k === 0 ? u(t, 0) : k === 1 ? u(t, 1) : y[k - 1]! * u(t, 0))), s * h, q, h);
    path.push([q[0]!, q[1]!]);
  }
  return { end: q, path };
}
/** Endpoint Jacobian ∂q(1)/∂α (n × 6) by central differences. */
function chainJ(nq: number, al: readonly number[]): number[][] {
  const e = 1e-5, J: number[][] = Array.from({ length: nq }, () => new Array(6).fill(0));
  for (let j = 0; j < 6; j++) {
    const a = [...al], b = [...al]; a[j] = a[j]! + e; b[j] = b[j]! - e;
    const qa = chainEnd(nq, a, 40).end, qb = chainEnd(nq, b, 40).end;
    for (let i = 0; i < nq; i++) J[i]![j] = cl((qa[i]! - qb[i]!) / (2 * e));
  }
  return J;
}
const rankOf = (J: number[][]) => { const S = svd(J).S; return S.filter((x) => x > 1e-4 * Math.max(1, S[0]!)).length; };
const chainRank = (nq: number, al: readonly number[]) => rankOf(chainJ(nq, al));
type RankK = 'zero' | 'u1off' | 'generic';
type RankI = { n: number; kind: RankK; al: number[]; J: number[][]; rk: number };
// the n × 6 grid of ∂qᵢ(1)/∂αⱼ drawn as signed bars
const RG = { x0: -2.4, dx: 0.62, y0: -1.15, dy: 0.55 };
const rgAt = (i: number, j: number): V2 => [RG.x0 + j * RG.dx, RG.y0 - i * RG.dy];
const zeroRow = (row: readonly number[]) => row.every((v) => Math.abs(v) < 1e-6);
function rgBars(J: number[][], cols: readonly number[], role: Role): El2[] {
  return J.flatMap((row, i) => cols.map((j) => {
    const M = Math.max(1e-9, ...row.map(Math.abs)), v = row[j]!, [x, y] = rgAt(i, j), h = Math.sign(v) * Math.max(0.07, (0.22 * Math.abs(v)) / M);
    return Math.abs(v) < 1e-6 ? seg([x - 0.18, y], [x + 0.18, y], role, 2) : rect(x - 0.17, Math.min(y, y + h), x + 0.17, Math.max(y, y + h), role, true, 1, 0.7);
  }));
}
P.push(defineProbe<RankI, number>({
  id: 'nonholonomic.input-to-endpoint-jacobian/rank-at-alpha', concept: 'nonholonomic.input-to-endpoint-jacobian', pattern: 'count',
  prompt: 'What rank has ∂q(1)/∂α here?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['zero', 'zero', 'u1off', 'generic', 'generic'] as const), n = kind === 'u1off' ? 4 : r.pick([3, 4]);
    let al = new Array(6).fill(0) as number[];
    if (kind === 'u1off') al = [0, 0, 0, r.pick([0, 0.5]), r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1])];
    if (kind === 'generic') for (let k = 0; k < 10; k++) { al = Array.from({ length: 6 }, (_, j) => (j % 3 === 0 ? r.pick([0, 0.5]) : r.pick([-1, -0.5, 0.5, 1]))); if (chainRank(n, al) === n) break; }
    const J = chainJ(n, al);
    return { n, kind, al, J, rk: rankOf(J) };
  },
  scene: ({ n, kind, al }) => {
    const u = (t: number, i: number) => [0, 1, 2].reduce((s, k) => s + al[i * 3 + k]! * PSI(k, t), 0);
    const { path } = chainEnd(n, al, 50);
    const sc = 1.6 / Math.max(0.3, ...path.map((p) => Math.hypot(p[0], p[1])));
    const uM = Math.max(1, ...Array.from({ length: 41 }, (_, k) => Math.max(Math.abs(u(k / 40, 0)), Math.abs(u(k / 40, 1)))));
    return scene2([-6.6, -4.0, 6.6, 3.8],
      txt([-5.3, 3.3], 'system', 14, 'fixed'), ...chainEqs(n, -5.3, 2.6, 0.6, 15),
      ...([0, 1] as const).flatMap((i): El2[] => {
        const y0 = 2.5 - i * 1.6;
        return [seg([-2.6, y0], [0.6, y0], 'fixed', 1.2), txt([-3.05, y0], `u${sb(i + 1)}`, 15, 'fixed'),
          { k: 'param', f: (s) => [-2.6 + 3.2 * s, y0 + (0.5 * u(s, i)) / uM], from: 0, to: 1, role: 'accent', width: 2.5 }];
      }),
      txt([-5.3, -0.3], kind === 'zero' ? 'α = 0' : kind === 'u1off' ? 'u₁ ≡ 0' : 'α ≠ 0', 22, 'accent'),
      ...[0, 1, 2, 3, 4, 5].map((j) => txt(addP(rgAt(0, j), [0, 0.5]), `α${sb(j < 3 ? 1 : 2)}${sb(j % 3)}`, 11, 'fixed')),
      ...Array.from({ length: n }, (_, i): El2[] => [txt(addP(rgAt(i, 0), [-0.75, 0]), `q${sb(i + 1)}`, 12, 'fixed'),
        ...[0, 1, 2, 3, 4, 5].map((j) => { const [x, y] = rgAt(i, j); return rect(x - 0.27, y - 0.25, x + 0.27, y + 0.25, 'fixed', false, 0.8); })]).flat(),
      txt([-0.85, rgAt(n - 1, 0)[1] - 0.6], '∂q(1)/∂α', 13, 'fixed'),
      seg([2.0, 0.6], [5.8, 0.6], 'fixed', 1), seg([3.9, -1.3], [3.9, 2.5], 'fixed', 1), txt([5.9, 0.3], 'q₁', 13, 'fixed'), txt([4.15, 2.5], 'q₂', 13, 'fixed'),
      poly(path.map((p) => addP([3.9, 0.6], mulP(p, sc))), 'given', 2.2), pt([3.9, 0.6], 'given', 6), txt([3.6, 0.3], 'q₀', 13),
      txt([3.9, -2.4], `q(1) ∈ R${n === 3 ? '³' : '⁴'}`, 18));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ rk }) => rk,
  reveal: ({ J, rk }) => [...rgBars(J, [0, 1, 2, 3, 4, 5], 'truth'), truthText([3.9, -3.15], `rank ${rk}`, 24)],
  hints: ({ n, kind, J }) => {
    const col = [0, 1, 2, 3, 4, 5].reduce((b, j) => (J.filter((row) => Math.abs(row[j]!) > 1e-6).length > J.filter((row) => Math.abs(row[b]!) > 1e-6).length ? j : b), 0);
    const zr = J.map((row, i) => (zeroRow(row) ? i : -1)).filter((i) => i >= 0);
    const [cx] = rgAt(0, col);
    return [
      [box([-1.0, 1.7], 4.5, 2.6)],
      [...rgBars(J, [col], 'hint'), box([cx, rgAt((n - 1) / 2, 0)[1]], 0.62, n * RG.dy + 0.1), note([cx, rgAt(n - 1, 0)[1] - 1.05], 'nudge one α', 13)],
      [note([3.9, 2.95], `rank ≤ ${n}`, 15)],
      zr.length ? [...zr.map((i) => { const y = rgAt(i, 0)[1]; return rect(RG.x0 - 0.33, y - 0.27, RG.x0 + 5 * RG.dx + 0.33, y + 0.27, 'hint', true, 1, 0.3); }),
        note([-5.3, -1.3], kind === 'zero' ? 'first order only' : 'q₃ ≡ 0: q₄ stuck', 13), note([-5.3, -1.9], `${zr.length} empty rows`, 13)]
        : [note([-5.3, -1.3], 'loops move q₃', 13), note([-5.3, -1.9], 'no empty row', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { kind, n }) => kind === 'zero' && p === n, hint: () => [note([0, -3.6], 'q₃ needs q₂ ≠ 0 first', 15)] },
    { test: (p, { kind, n }) => kind === 'u1off' && p === n, hint: () => [note([0, -3.6], 'q₄ needs q₃ ≠ 0 first', 15)] },
    { test: (p, { kind }) => kind !== 'zero' && p === 2, hint: () => [note([0, -3.6], 'nudging reaches bracket directions', 15)] },
    { test: (p) => p === 6, hint: () => [note([0, -3.6], 'rank ≤ number of rows', 15)] },
  ],
}));

// which small endpoint moves δq does the linear step J δα reach? (full rank: all; α = 0: none with δq₃ ≠ 0)
function chainJac(al: readonly number[]): number[][] {
  const e = 1e-5, J: number[][] = Array.from({ length: 3 }, () => new Array(6).fill(0));
  for (let j = 0; j < 6; j++) {
    const a = [...al], b = [...al]; a[j] = a[j]! + e; b[j] = b[j]! - e;
    const qa = chainEnd(3, a, 40).end, qb = chainEnd(3, b, 40).end;
    for (let i = 0; i < 3; i++) J[i]![j] = (qa[i]! - qb[i]!) / (2 * e);
  }
  return J;
}
/** Distance from δq to the column space of J (least squares residual, via Gram–Schmidt on the columns). */
function colResidual(J: number[][], dq: readonly number[]): number {
  const basis: number[][] = [];
  for (let j = 0; j < J[0]!.length; j++) {
    let c = J.map((row) => row[j]!);
    for (const b of basis) { const d = c.reduce((s, x, k) => s + x * b[k]!, 0); c = c.map((x, k) => x - d * b[k]!); }
    const L = Math.hypot(...c); if (L > 1e-6) basis.push(c.map((x) => x / L));
  }
  let r = [...dq];
  for (const b of basis) { const d = r.reduce((s, x, k) => s + x * b[k]!, 0); r = r.map((x, k) => x - d * b[k]!); }
  return Math.hypot(...r);
}
type ReachI = { zero: boolean; al: number[]; cards: number[][]; ok: boolean[] };
const reachCard = (dq: readonly number[]): Scene2 => scene2([-0.3, -1.7, 3.9, 1.7],
  seg([-0.1, 0], [3.7, 0], 'fixed', 1.2),
  ...dq.flatMap((v, k): El2[] => [Math.abs(v) < 1e-9 ? seg([0.3 + k * 1.2, 0], [1.1 + k * 1.2, 0], 'given', 4) : rect(0.3 + k * 1.2, Math.min(0, v), 1.1 + k * 1.2, Math.max(0, v), 'given', true, 1.5, 0.75),
    txt([0.7 + k * 1.2, v >= 0 ? -0.35 : 0.35], `δq${sb(k + 1)}`, 13)]));
P.push(defineProbe<ReachI, number[]>({
  id: 'nonholonomic.input-to-endpoint-jacobian/reach-patch', concept: 'nonholonomic.input-to-endpoint-jacobian', pattern: 'pick-picture',
  prompt: 'Pick every end move a small nudge reaches.', difficulty: 3,
  generate: (r) => {
    const zero = r() < 0.5;
    let al = new Array(6).fill(0) as number[];
    if (!zero) for (let k = 0; k < 10; k++) { al = Array.from({ length: 6 }, (_, j) => (j % 3 === 0 ? r.pick([0, 0.5]) : r.pick([-1, -0.5, 0.5, 1]))); if (chainRank(3, al) === 3) break; }
    const J = chainJac(al);
    for (let k = 0; k < 40; k++) {
      const cards = Array.from({ length: 4 }, () => { for (;;) { const d = [r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([-1, -0.5, 0, 0, 0.5, 1])]; if (d.some((x) => x !== 0)) return d; } });
      const ok = cards.map((d) => colResidual(J, d) < 1e-3);
      if (ok.some(Boolean) && (zero ? !ok.every(Boolean) : true)) return { zero, al, cards, ok };
    }
    return { zero, al, cards: [[0.5, 0, 0], [0, 0, 1], [0, 1, 0], [0.5, 0.5, 0.5]], ok: zero ? [true, false, true, false] : [true, true, true, true] };
  },
  scene: ({ zero, al }) => {
    const u = (t: number, i: number) => [0, 1, 2].reduce((s, k) => s + al[i * 3 + k]! * PSI(k, t), 0);
    return scene2([-6.6, -3.6, 6.6, 3.8],
      txt([-5.3, 3.3], 'system', 14, 'fixed'), ...chainEqs(3, -5.3, 2.6, 0.6, 15),
      ...([0, 1] as const).flatMap((i): El2[] => {
        const y0 = 2.3 - i * 1.9;
        return [seg([-2.6, y0], [0.6, y0], 'fixed', 1.2), txt([-3.05, y0], `u${sb(i + 1)}`, 15, 'fixed'),
          { k: 'param', f: (s) => [-2.6 + 3.2 * s, y0 + 0.35 * u(s, i)], from: 0, to: 1, role: 'accent', width: 2.5 }];
      }),
      txt([-1.0, -1.6], zero ? 'α = 0' : 'α ≠ 0', 22, 'accent'),
      txt([3.9, 2.6], 'δq(1) = J δα', 20), txt([3.9, 1.8], 'J: 3 × 6', 15, 'fixed'),
      txt([3.9, 0.6], 'small δα only', 14, 'fixed'));
  },
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(reachCard) }),
  truth: ({ ok }) => ok.map((o, k) => (o ? k : -1)).filter((k) => k >= 0),
  reveal: ({ zero }) => zero
    ? [truthText([3.9, -0.6], 'q₃ row = 0', 18), truthText([3.9, -1.4], 'rank 2: δq₃ = 0', 16)]
    : [truthText([3.9, -0.6], 'rank 3', 20), truthText([3.9, -1.4], 'every δq reached', 16)],
  hints: ({ zero }) => [
    [box([-1.0, 1.35], 4.0, 3.4)],
    [note([3.9, -0.4], 'columns: nudge moves', 14)],
    [note([3.9, -1.1], zero ? 'q₃ = ∫q₂u₁' : 'rank 3 = all', 14)],
    zero ? [note([3.9, -1.8], 'q₂ = 0: no δq₃', 14), note([-1.0, -2.4], 'first order', 14)]
      : [note([3.9, -1.8], '3 rows, rank 3', 14), note([-1.0, -2.4], 'loops tilt J', 14)],
  ],
  misconceptions: [
    { test: (p, { ok }) => p.some((k) => !ok[k]), hint: () => [note([0, -3.2], 'at α = 0 δq₃ is stuck', 15)] },
    { test: (p, { ok, zero }) => !zero && ok.some((o, k) => o && !p.includes(k)), hint: () => [note([0, -3.2], 'full rank reaches every direction', 15)] },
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
/** L_gᵏ h for h = xᵃyᵇ, g = ∂/∂x (dir 0) or ∂/∂y (dir 1); '0' once the power runs out. */
function lgTerm(a: number, b: number, dir: 0 | 1, k: number): string {
  const e = dir === 0 ? a : b; if (k > e) return '0';
  let c = 1; for (let j = 0; j < k; j++) c *= e - j;
  return coefTerm(c, dir === 0 ? a - k : a, dir === 0 ? b : b - k);
}
const TN_X = (k: number) => -1.6 + k * 1.25;
const TN_LBL = ['h', 'L_{g}h', 'L_{g}²h', 'L_{g}³h', 'L_{g}⁴h', 'L_{g}⁵h'];
P.push(defineProbe<TermI, number>({
  id: 'nonholonomic.formal-exponential/terms-needed', concept: 'nonholonomic.formal-exponential', pattern: 'count',
  prompt: 'How many series terms are non-zero?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) { const a = r.int(0, 4), b = r.int(0, 4), dir = r.pick([0, 1] as const); const act = dir === 0 ? a : b; if (act >= 2 && a !== b && a + b <= 6) return { a, b, dir }; }
    return { a: 3, b: 1, dir: 0 };
  },
  scene: ({ a, b, dir }) => {
    const arrows: El2[] = [];
    for (let x = -1; x <= 1; x++) for (let y = -1; y <= 1; y++) arrows.push(arr([-4.7 + x * 0.8, 0.2 + y * 0.8], [-4.7 + x * 0.8 + (dir === 0 ? 0.5 : 0), 0.2 + y * 0.8 + (dir === 1 ? 0.5 : 0)], 'accent', 2));
    return scene2([-6.4, -3.2, 6.4, 3.6],
      ...arrows, txt([-4.7, -1.6], dir === 0 ? 'g = ∂/∂x' : 'g = ∂/∂y', 18, 'accent'),
      txt([1.5, 2.9], `h = ${xy(a, b)}`, 26),
      txt([1.5, 2.0], 'e^(tg)h = Σ tᵏ/k! L_{g}ᵏh', 16),
      ...TN_LBL.flatMap((l, k) => slotBox([TN_X(k), 0.6], l, 'given', 1.1, 13)),
      txt([TN_X(0), 0.0], xy(a, b), 13), txt([TN_X(1), 0.0], lgTerm(a, b, dir, 1), 13),
      txt([TN_X(5) + 0.95, 0.6], '…', 20));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ a, b, dir }) => (dir === 0 ? a : b) + 1,
  reveal: ({ a, b, dir }) => {
    const e = dir === 0 ? a : b;
    return [...TN_LBL.flatMap((_, k): El2[] => k <= e + 1 ? [truthText([TN_X(k), 0.0], lgTerm(a, b, dir, k), 13)] : []),
      seg([TN_X(e + 1) - 0.35, -0.2], [TN_X(e + 1) + 0.35, 0.2], 'truth', 2.5),
      truthText([1.5, -2.3], `${e + 1} terms`, 24)];
  },
  hints: ({ a, b, dir }) => [
    [box([-4.7, -1.6], 2.4, 0.6)],
    [note([-4.7, -2.3], dir === 0 ? 'only x changes' : 'only y changes', 15)],
    [note([1.5, -1.1], 'each L_{g} drops a power', 15)],
    [nudge([TN_X(1) + 0.1, -0.45], [TN_X(2) - 0.1, -0.45]), note([TN_X(3) + 0.6, -0.45], `L_{g}²h = ${lgTerm(a, b, dir, 2)}`, 13)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === a + b + 1, hint: ({ dir }) => [note([1.5, -2.9], dir === 0 ? 'y is a constant here' : 'x is a constant here')] },
    { test: (p, { a, b, dir }) => p === (dir === 0 ? a : b), hint: () => [note([1.5, -2.9], 'h itself is a term')] },
    { test: (p) => p === 10, hint: () => [note([1.5, -2.9], 'a polynomial runs out')] },
  ],
}));

// ═════════════════════════ nonholonomic.formal-bracket-products ═════════════════════════
// grouped so every word count (0, 2, 3, 4, 6, 8) is equally likely
const BR_GROUPS: Tree[][] = [[[[1, 2], [2, 1]]], [[1, 2]], [[1, [1, 2]], [2, [1, 2]]], [[1, [2, 3]], [3, [1, 2]], [1, [1, [1, 2]]], [2, [1, [1, 2]]]],
  [[1, [1, [2, 3]]], [3, [1, [1, 2]]], [3, [2, [1, 2]]]], [[[1, 2], [1, 3]], [1, [2, [1, 3]]], [2, [3, [1, 2]]]]];
const BR_POOL: Tree[] = BR_GROUPS.flat();
/** The expansion before merging: 2^(L−1) signed words. */
const rawWords = (t: Tree): [string, number][] => typeof t === 'number' ? [[String(t), 1]]
  : [...rawWords(t[0]).flatMap(([x, a]) => rawWords(t[1]).map(([y, b]): [string, number] => [x + y, a * b])), ...rawWords(t[1]).flatMap(([y, b]) => rawWords(t[0]).map(([x, a]): [string, number] => [y + x, -a * b]))];
const tDepth = (t: Tree): number => (typeof t === 'number' ? 0 : 1 + Math.max(tDepth(t[0]), tDepth(t[1])));
/** A signed word as small coloured letter tiles centred on `at`. */
const wordTiles = (at: V2, w: string, sgn: number, role: Role = 'hint'): El2[] => {
  const x0 = at[0] - ((w.length - 1) * 0.42) / 2;
  return [txt([x0 - 0.45, at[1]], sgn < 0 ? '−' : '+', 15, role), ...w.split('').flatMap((c, k): El2[] => [rect(x0 + k * 0.42 - 0.19, at[1] - 0.22, x0 + k * 0.42 + 0.19, at[1] + 0.22, role, false, 1.5), txt([x0 + k * 0.42, at[1]], c, 12, role)])];
};
const RW_AT = (k: number): V2 => [-4.8 + (k % 4) * 3.2, -1.7 - Math.floor(k / 4) * 0.75];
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
  generate: (r) => { const g = r.int(0, BR_GROUPS.length - 1); return { t: BR_POOL.indexOf(r.pick(BR_GROUPS[g]!)) }; },
  scene: ({ t }) => {
    const T = BR_POOL[t]!;
    return scene2([-6.4, -3.6, 6.4, 3.6],
      txt([0, 3.0], tStr(T), 26), ...treeEls(T, [-3.6, 2.1], tDepth(T) >= 3 ? 3.6 : 3.0, 0.75),
      txt([3.2, 1.4], '[X, Y] = XY − YX', 20, 'accent'), txt([3.2, 0.6], 'words: g₁g₂g₁ …', 15, 'fixed'), txt([3.2, 0.0], 'letters 1, 2, 3 = g₁, g₂, g₃', 12, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 12, start: 1 }),
  truth: ({ t }) => wOf(BR_POOL[t]!).size,
  reveal: ({ t }) => {
    const W = [...wOf(BR_POOL[t]!)];
    if (!W.length) return [truthText([0, -3.2], 'all cancel: 0', 20)];
    return [...W.flatMap(([w, c], k) => [...wordTiles(addP(RW_AT(k), [0, 0.32]), w, c, 'truth'), ...(Math.abs(c) > 1 ? [truthText(addP(RW_AT(k), [1.25, 0.32]), `×${Math.abs(c)}`, 12)] : [])]),
      truthText([0, -3.35], `${W.length} words`, 18)];
  },
  hints: ({ t }) => {
    const T = BR_POOL[t]!, raw = rawWords(T), cnt = new Map<string, number>();
    for (const [w] of raw) cnt.set(w, (cnt.get(w) ?? 0) + 1);
    const net = wOf(T);
    return [
      [box([3.2, 1.4], 4.6, 0.75)],
      [...raw.flatMap(([w, sg], k) => wordTiles(RW_AT(k), w, sg)), note([3.2, -0.7], `${raw.length} raw words`, 13)],
      [...raw.flatMap(([w], k) => ((cnt.get(w) ?? 0) > 1 ? [box(addP(RW_AT(k), [-0.2, 0]), 2.5, 0.62)] : [])), note([-3.0, -0.7], 'equal words merge', 13)],
      [...raw.flatMap(([w], k) => (!net.has(w) ? [seg(addP(RW_AT(k), [-1.1, -0.25]), addP(RW_AT(k), [1.0, 0.25]), 'hint', 2.5)] : [])), note([0.4, -0.7], '+w and −w cancel', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { t }) => p === 2 ** (tLen(BR_POOL[t]!) - 1) && p !== wOf(BR_POOL[t]!).size, hint: () => [note([0, -3.3], 'equal words combine or cancel')] },
    { test: (p, { t }) => p === tLen(BR_POOL[t]!), hint: () => [note([0, -3.3], 'count words, not letters')] },
  ],
}));

// every tree leaves some reorderings of its letters out, so letter counting alone never decides
const PICK_TREES: Tree[] = [[1, [2, 3]], [3, [1, 2]], [2, [1, 3]], [2, [1, [1, 2]]], [1, [2, [1, 2]]]];
const LET_ROLE: Record<string, Role> = { 1: 'accent', 2: 'given', 3: 'y' };
const wordCard = (w: string): Scene2 => scene2([-2.2, -1.3, 2.2, 1.3],
  ...w.split('').flatMap((c, k): El2[] => { const d = w.length > 3 ? 1.0 : 1.2, x = (k - (w.length - 1) / 2) * d, h = d * 0.42; return [rect(x - h, -h, x + h, h, LET_ROLE[c]!, false, 2.5), txt([x, 0], `g${sb(Number(c))}`, w.length > 3 ? 17 : 20, LET_ROLE[c]!)]; }));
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
    const all = (pre: string): void => { if (pre.length === letters.length) { if ([...pre].sort().join() !== letters.join()) wrongSet.add(pre); return; } for (const c of other) all(pre + c); }; all('');
    // same-letter words that are missing come first, so a card always shares the right letters
    const nIn = r.int(1, Math.min(3, inW.length)), absent = [...r.shuffle(absentSame), ...r.shuffle([...wrongSet]).slice(0, 3)];
    const chosen = [...r.shuffle(inW).slice(0, nIn), ...absent.slice(0, 4 - nIn)];
    const words = r.shuffle(chosen);
    return { t, words, truth: words.map((w, k) => (inW.includes(w) ? k : -1)).filter((k) => k >= 0) };
  },
  scene: ({ t }) => {
    const T = PICK_TREES[t]!;
    return scene2([-6.4, -3.4, 6.4, 3.4],
      txt([0, 2.7], tStr(T), 30), ...treeEls(T, [-3.4, 1.7], 3.0, 0.68),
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
      [note([3.0, -1.75], `letters: ${letters}`, 15)],
      [note([3.0, -2.35], 'same letters, reordered', 15)],
      [note([0, -3.0], expandOnce(T), 12)],
    ];
  },
  misconceptions: [
    { test: (p, { t, words }) => p.some((k) => [...words[k]!].sort().join() !== [...wOf(PICK_TREES[t]!).keys()][0]!.split('').sort().join()), hint: () => [note([-3.4, -1.9], 'count each letter first')] },
    { test: (p, { truth }) => p.length > truth.length, hint: () => [note([-3.4, -1.9], 'some orders cancel out')] },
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
/** z gauge beside the (x, y) plot: base height HZ_B, HZ_S units per unit of z. */
const HZ_X = 5.3, HZ_B = 1.6, HZ_S = 0.6;
const zGauge = (): El2[] => [seg([HZ_X, -0.9], [HZ_X, 4.3], 'fixed', 1.2), seg([HZ_X - 0.2, HZ_B], [HZ_X + 0.2, HZ_B], 'fixed', 2), txt([HZ_X, 4.45], 'z', 14, 'fixed')];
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
      txt([7.4, 2.4], 'B₁ = g₁ (x)', 14, 'fixed'), txt([7.4, 1.8], 'B₂ = g₂ (y)', 14, 'fixed'), txt([7.4, 1.2], 'B₃ = [g₁, g₂] (z)', 14, 'fixed'),
      ...zGauge(), txt([HZ_X + 0.45, HZ_B], 'z = ?', 13, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: [textCard('h₁', 28, 'given', 'along g₁'), textCard('h₂', 28, 'given', 'along g₂'), textCard('h₃', 28, 'given', 'along [g₁, g₂]')] }),
  truth: ({ truth }) => truth,
  reveal: ({ h }) => [truthText([4.2, -0.7], `h = (${h.map((v) => n(v, 2)).join(', ')})`, 18),
    ...(Math.abs(h[2]!) > 1e-6 ? [truthArrow([HZ_X, HZ_B], [HZ_X, HZ_B + HZ_S * h[2]!]), truthText([HZ_X - 0.75, HZ_B + (HZ_S * h[2]!) / 2], '1: e^(h₃B₃)', 13)] : [pt([HZ_X, HZ_B], 'truth', 7, 'h₃ = 0')]),
    ...(Math.abs(h[1]!) > 1e-6 ? [truthArrow([-0.15, 0], [-0.15, h[1]!]), truthText([-0.8, h[1]! / 2], '2: e^(h₂B₂)', 12)] : []),
    ...(Math.abs(h[0]!) > 1e-6 ? [truthArrow([0, h[1]! - 0.15], [h[0]!, h[1]! - 0.15]), truthText([h[0]! / 2, h[1]! - 0.5], '3: e^(h₁B₁)', 13)] : [])],
  hints: ({ segs, kind }) => {
    const { pts } = heisRun(segs), e = last(pts);
    const loopPts = kind === 'spur' ? pts.slice(1, 3) : pts.slice(0, 5);
    return [
      [ring([0, 0], 0.45), ring(e, 0.45)],
      [note([4.2, 4.25], 'ends give h₁, h₂', 15)],
      [poly(loopPts, 'hint', 2, { closed: kind !== 'spur', fill: kind !== 'spur', opacity: 0.25 }), note([4.2, -0.7], kind === 'spur' ? 'retraced: no area' : 'area = h₃', 15)],
      [note([e[0] + 0.9, e[1] - 0.6], `x = ${n(e[0])}, y = ${n(e[1])}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { kind }) => kind === 'loop' && (p.includes(0) || p.includes(1)), hint: () => [note([4.2, -0.75], 'the loop closes up')] },
    { test: (p, { kind }) => kind !== 'spur' && !p.includes(2), hint: () => [note([4.2, -0.75], 'a loop leaves a bracket')] },
    { test: (p, { kind }) => kind === 'spur' && p.includes(2), hint: () => [note([4.2, -0.75], 'retraced legs cancel')] },
  ],
}));

// compose the three Hall flows in different orders: which orders end at the goal (h₁, h₂, h₃)?
type OrdI = { h: number[]; cards: number[][]; ok: boolean[] };
const ORDERS = [[3, 2, 1], [2, 3, 1], [2, 1, 3], [1, 2, 3], [1, 3, 2], [3, 1, 2]];
/** Flow h_j along B_j in the given order for ẋ = u₁, ẏ = u₂, ż = x u₂ (B₁ = ∂x, B₂ = ∂y + x∂z, B₃ = ∂z); returns (x, y, z) after each leg. */
function legRun(h: readonly number[], order: readonly number[]): number[][] {
  let q = [0, 0, 0]; const out = [q];
  for (const j of order) {
    const v = j === 1 ? [1, 0] : j === 2 ? [0, 1] : [0, 0];
    q = j === 3 ? [q[0]!, q[1]!, q[2]! + h[2]!] : last(integ((x) => [v[0]!, v[1]!, x[0]! * v[1]!], q, h[j - 1]!, 20));
    out.push(q.map(cl));
  }
  return out;
}
const OG: V2 = [2.4, 1.2], OZ: V2 = [6.6, 1.2];
P.push(defineProbe<OrdI, number[]>({
  id: 'nonholonomic.chen-fliess-product/leg-order', concept: 'nonholonomic.chen-fliess-product', pattern: 'pick-picture',
  prompt: 'Pick every order that reaches the goal.', difficulty: 3,
  generate: (r) => {
    const h = [r.pick([-1.5, -1, 1, 1.5]), r.pick([-1.5, -1, 1, 1.5]), r.pick([-1, 1])];
    for (let k = 0; k < 30; k++) {
      const cards = r.shuffle([...ORDERS]).slice(0, 4), ok = cards.map((o) => Math.abs(last(legRun(h, o))[2]! - h[2]!) < 1e-6);
      if (ok.some(Boolean) && !ok.every(Boolean)) return { h, cards, ok };
    }
    return { h, cards: [ORDERS[0]!, ORDERS[3]!, ORDERS[2]!, ORDERS[4]!], ok: [true, false, true, false] };
  },
  scene: ({ h }) => scene2([-1.4, -2.0, 10.4, 4.4],
    seg([OG[0] - 2.0, OG[1]], [OG[0] + 2.0, OG[1]], 'fixed', 1.2), seg([OG[0], OG[1] - 2.0], [OG[0], OG[1] + 2.0], 'fixed', 1.2),
    txt([OG[0] + 2.2, OG[1] - 0.3], 'x', 13, 'fixed'), txt([OG[0] + 0.3, OG[1] + 2.1], 'y', 13, 'fixed'),
    pt(OG, 'given', 6, 'start'), pt(addP(OG, [h[0]!, h[1]!]), 'accent', 8, 'goal'),
    seg([OZ[0], OZ[1] - 2.6], [OZ[0], OZ[1] + 2.9], 'fixed', 1.2), seg([OZ[0] - 0.2, OZ[1]], [OZ[0] + 0.2, OZ[1]], 'fixed', 2), txt([OZ[0], OZ[1] + 3.1], 'z', 14, 'fixed'),
    seg([OZ[0] - 0.35, OZ[1] + 0.7 * h[2]!], [OZ[0] + 0.35, OZ[1] + 0.7 * h[2]!], 'accent', 3.5), txt([OZ[0] + 0.95, OZ[1] + 0.7 * h[2]!], `goal ${n(h[2]!)}`, 13, 'accent'),
    txt([-0.4, 4.0], `h = (${h.map((v) => n(v)).join(', ')})`, 15, 'accent'),
    txt([8.9, 4.0], 'ẋ = u₁, ẏ = u₂', 15), txt([8.9, 3.4], 'ż = x u₂', 15), txt([8.9, 2.8], 'B₁ = ∂x', 14, 'fixed'), txt([8.9, 2.2], 'B₂ = ∂y + x∂z', 14, 'fixed'), txt([8.9, 1.6], 'B₃ = ∂z', 14, 'fixed'),
    txt([8.9, 0.4], 'leg j: h_{j} along B_{j}', 13, 'fixed')),
  widget: ({ h, cards }) => ({ k: 'pick', options: cards.map((o) => {
    const q = legRun(h, o), xy = q.map((p): V2 => [0.8 * p[0]!, -0.3 + 0.8 * p[1]!]);
    return scene2([-2.2, -1.9, 2.2, 1.9], txt([0, 1.45], o.map((j) => `B${sb(j)}`).join(' → '), 17),
      seg([-1.4, -0.3], [1.4, -0.3], 'fixed', 1), seg([0, -1.6], [0, 1.0], 'fixed', 1),
      ...xy.slice(1).map((p2, k) => (o[k] === 3 ? pt(xy[k]!, 'accent', 7) : arr(xy[k]!, p2, 'given', 2.2))));
  }) }),
  truth: ({ ok }) => ok.map((o, k) => (o ? k : -1)).filter((k) => k >= 0),
  reveal: ({ h }) => [truthText([4.4, -1.4], 'B₂ before B₁', 18), truthText([8.9, -0.4], 'e^(h₃B₃)e^(h₂B₂)e^(h₁B₁)', 17),
    seg([OZ[0] - 0.35, OZ[1] + 0.7 * (h[2]! + h[0]! * h[1]!)], [OZ[0] + 0.35, OZ[1] + 0.7 * (h[2]! + h[0]! * h[1]!)], 'truth', 2.5), txt([OZ[0] - 1.0, OZ[1] + 0.7 * (h[2]! + h[0]! * h[1]!)], 'B₁ first', 12, 'truth')],
  hints: ({ h }) => [
    [ring([OZ[0], OZ[1] + 0.7 * h[2]!], 0.45)],
    [note([8.9, -0.4], 'B₂ lifts z: x·h₂', 14)],
    [note([8.9, -1.0], 'x = 0 until B₁', 14)],
    [note([8.9, -1.6], `B₁ first: +${n(h[0]! * h[1]!)}`.replace('+−', '−'), 14)],
  ],
  misconceptions: [
    { test: (p, { ok }) => p.some((k) => !ok[k]), hint: () => [note([4.4, -1.4], 'B₂ after B₁ adds h₁h₂', 15)] },
    { test: (p, { ok }) => ok.some((o, k) => o && !p.includes(k)), hint: () => [note([4.4, -1.4], 'B₃ can go anywhere', 15)] },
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
    ...Array.from({ length: k - 1 }, (_, j) => unknownRow(-3.1, 1.3 - (j + 1) * 1.05, 6.6)).flat()),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m, k }) => hallUpTo(m, k),
  reveal: ({ m, k }) => [...hallFill(m, k, 2, -3.1, 1.3, 1.05, 6.6), truthText([3.8, -3.0], `s = ${Array.from({ length: k }, (_, j) => witt(m, j + 1)).join(' + ')} = ${hallUpTo(m, k)}`, 18)],
  hints: ({ m, k }) => [
    [box([-1.65 + (m - 2) * 0.75, 1.3], m * 1.5 + 0.3, 0.8)],
    [note([-3.4, -2.75], 'one hⱼ per element', 14)],
    [note([-3.4, -3.3], `length 2: ${witt(m, 2)} pairs`, 14)],
    [note([0.6, -3.3], k >= 3 ? `length 3: ${witt(m, 3)}` : 'longer ones vanish', 14)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === m, hint: () => [note([0, -3.15], 'brackets need coordinates too')] },
    { test: (p, { m, k }) => p === m * k && p !== hallUpTo(m, k), hint: () => [note([0, -3.15], 'levels differ in size')] },
  ],
}));

// ═════════════════════════ nonholonomic.fictitious-inputs ═════════════════════════
const BASIS = (m: number, ns: number): string[] => (m === 2 ? ['g₁', 'g₂', '[g₁, g₂]', '[g₁, [g₁, g₂]]', '[g₂, [g₁, g₂]]'] : ['g₁', 'g₂', 'g₃', '[g₁, g₂]', '[g₁, g₃]', '[g₂, g₃]']).slice(0, ns);
type FicI = { m: number; ns: number; perm: number[] };
P.push(defineProbe<FicI, number[]>({
  id: 'nonholonomic.fictitious-inputs/direct-inputs', concept: 'nonholonomic.fictitious-inputs', pattern: 'pick-picture',
  prompt: 'Pick every input you can apply directly.', difficulty: 2,
  generate: (r) => { const [m, ns] = r.pick([[2, 4], [2, 5], [3, 6]] as const); return { m, ns, perm: r.shuffle(Array.from({ length: ns }, (_, k) => k)) }; },
  scene: ({ m, ns }) => scene2([-6.4, -3.4, 6.4, 3.4],
    txt([0, 2.8], 'Ṡ = S(B₁v₁ + … + B_{s}v_{s})', 22),
    ...Array.from({ length: m }, (_, j): El2[] => { const x = -4.6 + j * 1.9; return [rect(x - 0.7, -0.6, x + 0.7, 0.9, 'accent', false, 2.5), circ([x, 0.45], 0.22, 'accent', { fill: true }), seg([x, 0.45], [x, -0.35], 'accent', 3), txt([x, -1.05], `u${sb(j + 1)}`, 16, 'accent')]; }).flat(),
    txt([-4.6 + (m - 1) * 0.95, 1.55], `${m} real knobs`, 15, 'fixed'),
    txt([3.4, 2.05], `Hall basis, s = ${ns}`, 13, 'fixed'),
    ...BASIS(m, ns).map((b, j) => txt([3.4, 1.5 - j * 0.6], `B${sb(j + 1)} = ${b}`, 15))),
  widget: ({ perm }) => ({ k: 'pick', options: perm.map((j) => textCard(`v${sb(j + 1)}`, 28)) }),
  truth: ({ m, perm }) => perm.map((j, k) => (j < m ? k : -1)).filter((k) => k >= 0),
  reveal: ({ m }) => Array.from({ length: m }, (_, j) => truthText([0.9, 1.5 - j * 0.6], `v${sb(j + 1)} = u${sb(j + 1)}`, 15)),
  hints: ({ m, ns }) => [
    [box([-4.6 + (m - 1) * 0.95, 0.15], m * 1.9 + 0.2, 2.0)],
    [note([-2.6, -1.9], 'a knob per field gᵢ', 15)],
    [box([3.4, 1.5 - ((ns - 1) * 0.6) / 2], 3.6, ns * 0.6 + 0.1)],
    [note([-2.6, -2.6], 'brackets need loops', 15)],
  ],
  misconceptions: [
    { test: (p, { m, perm }) => p.some((k) => perm[k]! >= m), hint: () => [note([-2.6, -3.0], 'no knob turns a bracket')] },
    { test: (p, { m }) => p.length < m, hint: ({ m }) => [note([-2.6, -3.0], `all ${m} gᵢ have knobs`)] },
  ],
}));

type V3I = { s: number; opts: ('loop' | 'rev' | 'cancel' | 'oneway')[]; answer: number };
const LOOPS: Record<V3I['opts'][number], (s: number) => Seg[]> = {
  loop: (s) => (s > 0 ? [{ u1: 1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }, { u1: -1, u2: 0, T: 1 }, { u1: 0, u2: -1, T: 1 }] : [{ u1: 0, u2: 1, T: 1 }, { u1: 1, u2: 0, T: 1 }, { u1: 0, u2: -1, T: 1 }, { u1: -1, u2: 0, T: 1 }]),
  rev: (s) => LOOPS.loop(-s),
  cancel: () => [{ u1: 1, u2: 0, T: 1 }, { u1: -1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }, { u1: 0, u2: -1, T: 1 }],
  oneway: () => [{ u1: 1, u2: 0, T: 1 }, { u1: 0, u2: 1, T: 1 }],
};
/** The (∫u₁, ∫u₂) path a card's inputs trace, centred at c, one arrow per leg. */
function inputTrace(segs: readonly Seg[], c: V2, sc: number, role: Role = 'hint'): El2[] {
  const pts: V2[] = [[0, 0]];
  for (const q of segs) { const p0 = last(pts); pts.push([p0[0] + q.u1 * q.T, p0[1] + q.u2 * q.T]); }
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]), m: V2 = [(Math.min(...xs) + Math.max(...xs)) / 2, (Math.min(...ys) + Math.max(...ys)) / 2];
  const P2 = pts.map((p) => addP(c, mulP(subP(p, m), sc)));
  // retraced legs are nudged sideways so both directions show
  return P2.slice(1).map((p, k) => { const a = P2[k]!, d = normP(subP(p, a)), off: V2 = [-d[1] * 0.08, d[0] * 0.08]; return arr(addP(a, off), addP(p, off), role, 2.2); }).concat([pt(P2[0]!, role, 5)]);
}
const TRACE_X = [-4.8, -1.6, 1.6, 4.8];
P.push(defineProbe<V3I, number>({
  id: 'nonholonomic.fictitious-inputs/loop-for-bracket', concept: 'nonholonomic.fictitious-inputs', pattern: 'pick-picture',
  prompt: 'Which real inputs make this v₃?', difficulty: 3,
  generate: (r) => {
    const s = r.sign(); const { options, answer } = shuffled<V3I['opts'][number]>(r, 'loop', ['rev', 'cancel', 'oneway']);
    return { s, opts: options, answer };
  },
  scene: ({ s }) => scene2([-6.4, -4.7, 6.4, 3.4],
    txt([-3.2, 2.7], `v₃ = ${s > 0 ? '+1' : '−1'}`, 28, 'accent'), txt([-3.2, 1.8], 'v₁ = v₂ = 0', 18),
    txt([-3.2, 0.6], 'B₃ = [g₁, g₂]', 18),
    arr([3.0, 0], [3.0, s * 2.2], 'accent', 3.5), pt([3.0, 0], 'given', 7, 'q'), txt([4.6, s * 1.4], 'along [g₁, g₂]', 15, 'accent'),
    txt([-3.2, -1.4], 'real: u₁, u₂', 16, 'fixed')),
  widget: ({ s, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-1.0, -2.5, 4.6, 1.1], ...inputPlot(LOOPS[o](s), 0.2, 0.4, 1, 0.45, 'given', ['u₁', 'u₂'], 1.75))) }),
  truth: ({ answer }) => answer,
  reveal: ({ s }) => {
    const sq = LOOPS.loop(s), c: V2 = [0.6, s * 1.3];
    return [poly([[-0.1, c[1] - 0.7], [1.3, c[1] - 0.7], [1.3, c[1] + 0.7], [-0.1, c[1] + 0.7]], 'truth', 0, { closed: true, fill: true, opacity: 0.18 }),
      ...inputTrace(sq, c, 1.2, 'truth'), truthText([0.6, s * 2.45], s > 0 ? '+area: +[g₁, g₂]' : '−area: −[g₁, g₂]', 15),
      truthText([-3.2, -0.45], s > 0 ? 'u₁, u₂, −u₁, −u₂' : 'u₂, u₁, −u₂, −u₁', 16)];
  },
  hints: ({ s, opts }) => [
    [ring([3.0, s * 1.1], 0.6)],
    [note([3.0, -s * 0.9], 'a loop, not a line', 15)],
    [...opts.flatMap((o, k) => [...inputTrace(LOOPS[o](s), [TRACE_X[k]!, -3.6], 0.75), note([TRACE_X[k]! - 1.1, -2.85], String(k + 1), 14)]), note([-3.2, -2.1], 'paths of ∫u₁, ∫u₂', 14)],
    [note([3.0, -s * 1.55], s > 0 ? 'counter-clockwise: +' : 'clockwise: −', 15)],
  ],
  misconceptions: optMis<V3I>(4, (i, k) => [note([0, -2.6], i.opts[k] === 'rev' ? 'reversed loop flips sign' : i.opts[k] === 'cancel' ? 'back and forth: no area' : 'inputs must return to zero')]),
}));

// s = 5 Hall directions in R⁴: the inputs of the dependent ones are set to zero
type DropI = { cols: number[][] };
/** Indices of columns that add nothing new to the earlier ones (greedy, in basis order). */
const dependentCols = (cols: readonly number[][]): number[] => {
  const kept: number[][] = [], dep: number[] = [];
  cols.forEach((c, j) => { const J = c.map((_, i) => kept.map((k) => k[i]!)); if (kept.length && colResidual(J, c) < 1e-6) dep.push(j); else kept.push(c); });
  return dep;
};
const DROP_X = (j: number) => -2.5 + j * 1.2, DROP_Y = (i: number) => 1.6 - i * 1.0;
P.push(defineProbe<DropI, number[]>({
  id: 'nonholonomic.fictitious-inputs/drop-dependent', concept: 'nonholonomic.fictitious-inputs', pattern: 'pick-picture',
  prompt: 'Which fictitious inputs can be set to zero?', difficulty: 3,
  generate: (r) => {
    const a = r.pick([-1, 1, 2]), b = r.pick([-1, 1]), c = r.pick([1, 2]);
    const B1 = [1, 0, 0, 0], B2 = [0, 1, r.pick([0, 1]), 0], B3 = [0, 0, 1, 0];
    const kind = r.pick(['late', 'late', 'early', 'twin'] as const);
    const B4 = kind === 'early' ? B3.map((x) => a * x) : [0, 0, 0, c];
    const B5 = kind === 'late' ? B3.map((x, i) => a * x + b * B4[i]!) : kind === 'early' ? [0, 0, b, c] : [0, 0, 0, b * c];
    return { cols: [B1, B2, B3, B4, B5] };
  },
  scene: ({ cols }) => scene2([-6.6, -3.6, 6.6, 3.8],
    txt([-5.3, 3.2], 'q ∈ R⁴', 20, 'accent'), txt([-5.3, 2.3], 's = 5 > 4', 17), txt([-5.3, 1.4], 'at this q', 13, 'fixed'),
    ...[0, 1, 2, 3].map((i) => txt([-3.4, DROP_Y(i)], `∂${sb(i + 1)}`, 14, 'fixed')),
    ...cols.flatMap((c, j): El2[] => [txt([DROP_X(j), 2.6], `B${sb(j + 1)}`, 16),
      ...c.flatMap((v, i): El2[] => [rect(DROP_X(j) - 0.5, DROP_Y(i) - 0.4, DROP_X(j) + 0.5, DROP_Y(i) + 0.4, v === 0 ? 'fixed' : 'given', v !== 0, 1, v === 0 ? undefined : 0.12),
        txt([DROP_X(j), DROP_Y(i)], v === 0 ? '0' : n(v), 15, v === 0 ? 'fixed' : 'given')])]),
    txt([4.9, 2.6], 'Ṡ = S Σ B_{j}v_{j}', 15), txt([4.9, 1.8], 'B₁, B₂ = g₁, g₂', 13, 'fixed')),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3, 4].map((j) => textCard(`v${sb(j + 1)}`, 28)) }),
  truth: ({ cols }) => dependentCols(cols),
  reveal: ({ cols }) => dependentCols(cols).flatMap((j) => [poly([[DROP_X(j) - 0.6, -1.9], [DROP_X(j) + 0.6, 2.1]], 'truth', 3), truthText([DROP_X(j), -2.5], `v${sb(j + 1)} ≡ 0`, 16)]),
  hints: ({ cols }) => {
    const d = dependentCols(cols)[0]!;
    return [
      [box([DROP_X(3.5), 0.1], 2.8, 4.2)],
      [note([4.9, 0.6], 'R⁴: four kept', 14)],
      [note([4.9, -0.1], 'keep in order', 14), note([4.9, -0.7], 'skip repeats', 14)],
      [ring([DROP_X(d), 0.1], 0.75), note([4.9, -1.5], `B${sb(d + 1)}: not new`, 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p.some((k) => k < 3), hint: () => [note([0, -3.2], 'B₁, B₂, B₃ are independent')] },
    { test: (p, { cols }) => p.length > dependentCols(cols).length, hint: () => [note([0, -3.2], 'only dependent ones drop')] },
    { test: (p, { cols }) => dependentCols(cols).some((j) => !p.includes(j)), hint: () => [note([0, -3.2], 'that column adds nothing new')] },
  ],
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

// composite conjugation Ad_{e^(−h₁B₁)} Ad_{e^(−h₂B₂)} B₃ on the Hall ladder B₃ → (B₄, B₅) → (B₆, B₇, B₈)
type Comb = Map<number, number>; // Hall index → coefficient
const AD1_5: Record<number, number> = { 3: 4, 4: 6, 5: 7 }, AD2_5: Record<number, number> = { 3: 5, 4: 7, 5: 8 };
const AD1_3: Record<number, number> = { 3: 4 }, AD2_3: Record<number, number> = { 3: 5 };
/** Ad_{e^(−hB)} X = Σ (−h)ᵏ/k! ad_Bᵏ X, with ad_B given as a map on Hall indices (missing = 0). */
function adExp(h: number, ad: Record<number, number>, X: Comb): Comb {
  const out: Comb = new Map(X); let term: Comb = X, f = 1;
  for (let k = 1; k <= 4; k++) {
    const nx: Comb = new Map(); f *= k;
    for (const [i, c] of term) { const j = ad[i]; if (j !== undefined) nx.set(j, (nx.get(j) ?? 0) + c); }
    for (const [j, c] of nx) out.set(j, (out.get(j) ?? 0) + (c * (-h) ** k) / f);
    term = nx; if (!term.size) break;
  }
  return out;
}
type TfI = { five: boolean; h1: number; h2: number };
const tfAxes = ({ five }: TfI): [number, number] => (five ? [5, 7] : [4, 5]);
const tfComb = ({ five, h1, h2 }: TfI) => adExp(h1, five ? AD1_5 : AD1_3, adExp(h2, five ? AD2_5 : AD2_3, new Map([[3, 1]])));
const TF_POS: Record<number, V2> = { 3: [-7.6, 3.4], 4: [-9.2, 1.4], 5: [-6.0, 1.4], 6: [-10.4, -0.8], 7: [-7.6, -0.8], 8: [-4.8, -0.8] };
const tfStep = (a: number, b: number, role: Role, label?: string): El2 => arr(addP(TF_POS[a]!, [0, -0.35]), addP(TF_POS[b]!, [0, 0.4]), role, 2.2, label);
P.push(defineProbe<TfI, V2>({
  id: 'nonholonomic.hall-adjoint-expansion/two-factor', concept: 'nonholonomic.hall-adjoint-expansion', pattern: 'place-point',
  prompt: 'Place the two marked coefficients.', difficulty: 4,
  promptFor: (i) => `Place the B${sb(tfAxes(i)[0]!)} and B${sb(tfAxes(i)[1]!)} coefficients.`,
  generate: (r) => ({ five: r() < 0.5, h1: r.pick([-2, -1, 1, 2]), h2: r.pick([-2, -1, 1, 2]) }),
  scene: (i) => {
    const [ax, ay] = tfAxes(i), top = i.five ? 8 : 5;
    return scene2([-11.8, -5.0, 3.6, 6.6],
      ...[-2, -1, 1, 2].map((x) => seg([x, -4.4], [x, 4.4], 'fixed', 0.8, true)),
      ...[-4, -3, -2, -1, 1, 2, 3, 4].map((y) => seg([-2.6, y], [2.6, y], 'fixed', 0.8, true)),
      arr([-2.8, 0], [2.9, 0], 'fixed', 1.6), arr([0, -4.6], [0, 4.7], 'fixed', 1.6),
      txt([2.6, 0.45], `B${sb(ax)} part`, 13, 'fixed'), txt([1.0, 4.75], `B${sb(ay)} part`, 13, 'fixed'),
      ...[-2, 2].map((x) => txt([x, -0.4], n(x), 12, 'fixed')), ...[-4, -2, 2, 4].map((y) => txt([-0.35, y], n(y), 12, 'fixed')),
      txt([-4.2, 6.0], 'Ad_{e^(−h₁B₁)}Ad_{e^(−h₂B₂)}B₃', 17, 'accent'), txt([-7.6, 5.0], `h₁ = ${n(i.h1)}, h₂ = ${n(i.h2)}`, 17, 'accent'),
      ...Object.entries(TF_POS).filter(([k]) => Number(k) <= top).flatMap(([k, at]) => slotBox(at, `B${sb(Number(k))}`, 'given', 1.1, 15)),
      tfStep(3, 4, 'accent', 'ad_{B₁}'), tfStep(3, 5, 'given', 'ad_{B₂}'),
      ...(i.five ? [tfStep(4, 6, 'accent'), tfStep(5, 7, 'accent'), tfStep(4, 7, 'given'), tfStep(5, 8, 'given')] : [txt([-7.6, -0.8], 'length 4: 0', 14, 'fixed')]),
      txt([-7.6, -2.6], 'Ad_{e^(−hB)}X =', 14, 'fixed'), txt([-7.6, -3.3], 'X − h[B, X] + h²/2 [B, [B, X]] …', 13, 'fixed'),
      txt([-7.6, -4.4], i.five ? 'five-state chain' : 'degree 3, R⁴', 13, 'fixed'));
  },
  widget: () => ({ k: 'point', start: [2.5, -3.5], snap: 0.5 }),
  truth: (i) => { const c = tfComb(i), [ax, ay] = tfAxes(i); return [cl(c.get(ax!) ?? 0), cl(c.get(ay!) ?? 0)]; },
  live: (i, p) => { const [ax, ay] = tfAxes(i); return [txt([-4.2, -1.8], `B₃ ⋯ ${p[0] < 0 ? '−' : '+'} ${n(Math.abs(p[0]))}B${sb(ax!)} ${p[1] < 0 ? '−' : '+'} ${n(Math.abs(p[1]))}B${sb(ay!)} ⋯`, 14, 'pred')]; },
  reveal: (i) => {
    const c = tfComb(i), [ax, ay] = tfAxes(i), x = cl(c.get(ax!) ?? 0), y = cl(c.get(ay!) ?? 0);
    const terms = [...c].filter(([, v]) => Math.abs(v) > 1e-9).sort((a, b) => a[0] - b[0]).map(([k, v]) => `${v < 0 ? '−' : '+'} ${Math.abs(v) === 1 ? '' : n(Math.abs(v))}B${sb(k)}`).join(' ').replace(/^\+ /, '');
    return [truthPoint([x, y], `(${n(x)}, ${n(y)})`), truthText([-4.2, 5.5], terms, 13)];
  },
  hints: (i) => {
    const t = (() => { const c = tfComb(i), [ax] = tfAxes(i); return cl(c.get(ax!) ?? 0); })();
    return [
      [box([-4.2, 6.0], 5.4, 0.6), note([-10.4, 3.4], 'inner first', 13)],
      [ring(TF_POS[5]!, 0.6), nudge(addP(TF_POS[3]!, [0.6, -0.1]), addP(TF_POS[5]!, [0.6, 0.3])), note([-4.2, 2.6], '−h₂', 14)],
      i.five ? [ring(TF_POS[7]!, 0.6), note([-4.8, 0.2], 'then −h₁ on B₅', 13)] : [ring(TF_POS[4]!, 0.6), note([-10.4, 0.2], 'outer: −h₁', 13)],
      [seg([t, -4.4], [t, 4.4], 'hint', 2.5), note([t, -4.75], `x = ${n(t)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { five, h1, h2 }) => !five && Math.abs(p[0] - h1) < 0.1 && Math.abs(p[1] - h2) < 0.1, hint: () => [note([-4.2, -1.1], 'each rung brings −h')] },
    { test: (p, { five, h1, h2 }) => !five && h1 !== h2 && Math.abs(p[0] + h2) < 0.1 && Math.abs(p[1] + h1) < 0.1, hint: () => [note([-4.2, -1.1], 'ad_{B₁} climbs to B₄')] },
    { test: (p, { five, h1, h2 }) => five && Math.abs(p[1] + h1 * h2) < 0.1, hint: () => [note([-4.2, -1.1], 'two minus signs: +h₁h₂')] },
    { test: (p, { five }) => five && Math.abs(p[1]) < 0.1, hint: () => [note([-4.2, -1.1], 'B₅ then climbs to B₇')] },
    { test: (p, { five, h1, h2 }) => five && h1 !== h2 && Math.abs(p[0] + h1) < 0.1, hint: () => [note([-4.2, -1.1], 'B₅ comes from h₂')] },
  ],
}));

// differentiating S = e^(h₅B₅)⋯e^(h₁B₁): the term ḣⱼBⱼ comes out conjugated by the factors to its right
type WwI = { j: number };
const WW_X = (k: number) => -4.4 + (5 - k) * 2.2; // factor k (5 … 1) left to right
P.push(defineProbe<WwI, number[]>({
  id: 'nonholonomic.hall-adjoint-expansion/which-wrap', concept: 'nonholonomic.hall-adjoint-expansion', pattern: 'pick-picture',
  prompt: 'Pick every factor whose inverse wraps it.', difficulty: 3,
  generate: (r) => ({ j: r.int(2, 5) }),
  scene: ({ j }) => scene2([-6.6, -3.4, 6.6, 3.6],
    txt([0, 3.0], 'S(t) = e^(h₅B₅)e^(h₄B₄)e^(h₃B₃)e^(h₂B₂)e^(h₁B₁)', 16),
    ...[5, 4, 3, 2, 1].flatMap((k): El2[] => [rect(WW_X(k) - 0.95, 0.9, WW_X(k) + 0.95, 1.8, k === j ? 'accent' : 'fixed', k === j, 2, k === j ? 0.15 : undefined), txt([WW_X(k), 1.35], `e^(h${sb(k)}B${sb(k)})`, 16, k === j ? 'accent' : 'given'), ...(k === j ? [txt([WW_X(k), 0.55], `·ḣ${sb(k)}B${sb(k)}`, 15, 'accent')] : [])]),
    txt([0, -0.3], `Ṡ term ${j}: factor ${j} differentiated`, 13, 'fixed'),
    txt([0, -0.95], 'Ṡ = S · Ad_{(…)}(ḣⱼBⱼ)', 17), txt([0, -1.65], 'Ad_{e^(−hB)}X = e^(−hB) X e^(hB)', 14, 'fixed')),
  widget: () => ({ k: 'pick', options: [5, 4, 3, 2, 1].map((k) => textCard(`e^(h${sb(k)}B${sb(k)})`, 22)) }),
  truth: ({ j }) => [5, 4, 3, 2, 1].map((k, idx) => (k < j ? idx : -1)).filter((x) => x >= 0),
  reveal: ({ j }) => [
    ...[5, 4, 3, 2, 1].filter((k) => k < j).map((k) => rect(WW_X(k) - 1.0, 0.85, WW_X(k) + 1.0, 1.85, 'truth', false, 2.5)),
    truthText([0, -2.5], j === 2 ? 'S·e^(−h₁B₁) ḣ₂B₂ e^(h₁B₁)' : `S·e^(−h₁B₁)⋯e^(−h${sb(j - 1)}B${sb(j - 1)}) ḣ${sb(j)}B${sb(j)} e^(h${sb(j - 1)}B${sb(j - 1)})⋯e^(h₁B₁)`, 13)],
  hints: ({ j }) => [
    [ring([WW_X(j), 1.35], 1.1)],
    [note([0, -2.3], 'pull S out front', 14)],
    [nudge([WW_X(j) + 1.0, 2.15], [WW_X(1) + 0.9, 2.15], 'to its right')],
    [note([0, -2.9], `left of ${j}: in S`, 13)],
  ],
  misconceptions: [
    { test: (p, { j }) => p.includes(5 - j), hint: () => [note([0, -3.15], 'its own factor commutes')] },
    { test: (p, { j }) => p.some((idx) => 5 - idx > j), hint: () => [note([0, -3.15], 'left factors stay in S')] },
    { test: (p, { j }) => [5, 4, 3, 2, 1].some((k, idx) => k < j && !p.includes(idx)), hint: () => [note([0, -3.15], 'every factor to its right')] },
  ],
}));

// ═════════════════════════ nonholonomic.chen-fliess-sussmann ═════════════════════════
const HALL_ROWS: string[][] = [['g₁', 'g₂'], ['[g₁, g₂]'], ['[g₁, [g₁, g₂]]', '[g₂, [g₁, g₂]]']];

// solve the B_k balance Σ_j p_jk(h) ḣ_j = v_k for (ḣ₃, ḣ₄) in the degree-3 example (table of the ḣ_j coefficients)
type SolI = { h1: number; k: 2 | 3 };
const P_TAB: string[][] = [['1', '', '', ''], ['', '1', '−h₁', '½h₁²'], ['', '', '1', '−h₁'], ['', '', '', '1']];
const solTruth = ({ h1, k }: SolI): V2 => {
  const v = [0, k === 2 ? 1 : 0, k === 3 ? 1 : 0, 0], hd2 = v[1]!;
  const hd3 = v[2]! + h1 * hd2, hd4 = v[3]! - 0.5 * h1 * h1 * hd2 + h1 * hd3; // B₃: ḣ₃ − h₁ḣ₂ = v₃; B₄: ḣ₄ − h₁ḣ₃ + ½h₁²ḣ₂ = v₄
  return [cl(hd3), cl(hd4)];
};
const ST = { x0: -9.9, y0: 3.0, cw: 1.45, ch: 0.75 };
const stCell = (r: number, c: number): V2 => [ST.x0 + c * ST.cw, ST.y0 - r * ST.ch];
P.push(defineProbe<SolI, V2>({
  id: 'nonholonomic.chen-fliess-sussmann/solve-for-hdot', concept: 'nonholonomic.chen-fliess-sussmann', pattern: 'place-point',
  prompt: 'Place how fast h₃ and h₄ change.', difficulty: 4,
  generate: (r) => { const k = r.pick([2, 2, 3] as const); return { k, h1: r.pick([-2, -1, 1, 2]) }; },
  scene: ({ h1, k }) => scene2([-11.8, -3.8, 3.4, 4.6],
    ...[-2, -1, 1, 2].flatMap((x): El2[] => [seg([x, -2.6], [x, 2.6], 'fixed', 0.8, true), seg([-2.6, x], [2.6, x], 'fixed', 0.8, true)]),
    arr([-2.8, 0], [2.9, 0], 'fixed', 1.6), arr([0, -2.8], [0, 2.9], 'fixed', 1.6),
    txt([2.6, -0.4], 'ḣ₃', 15, 'fixed'), txt([0.45, 2.9], 'ḣ₄', 15, 'fixed'), ...[-2, 2].flatMap((x): El2[] => [txt([x, -0.4], n(x), 12, 'fixed'), txt([-0.35, x], n(x), 12, 'fixed')]),
    ...[0, 1, 2, 3].map((c) => txt(addP(stCell(-1, c), [0, -0.1]), `B${sb(c + 1)}`, 15, 'fixed')),
    ...P_TAB.flatMap((row, r): El2[] => [txt(addP(stCell(r, 0), [-1.1, 0]), `ḣ${sb(r + 1)}:`, 15), ...row.map((e, c) => txt(stCell(r, c), e || '·', 15, e ? 'given' : 'fixed'))]),
    seg(addP(stCell(3.6, 0), [-0.6, 0]), addP(stCell(3.6, 3), [0.6, 0]), 'fixed', 1.5),
    txt(addP(stCell(4.2, 0), [-1.1, 0]), 'v:', 15, 'accent'), ...[0, 1, 2, 3].map((c) => txt(stCell(4.2, c), c + 1 === k ? '1' : '0', 16, 'accent')),
    txt([-7.7, -1.2], 'columns sum to v_{k}', 13, 'fixed'), txt([-7.7, -2.0], `h₁ = ${n(h1)}`, 20, 'accent'), txt([-7.7, -2.8], 'v₅ ≡ 0: B₅ dropped', 12, 'fixed')),
  widget: () => ({ k: 'point', start: [-2.5, -2.5], snap: 0.5 }),
  truth: solTruth,
  live: (_i, p) => [txt([-1.4, 3.9], `ḣ₃ = ${n(p[0])}, ḣ₄ = ${n(p[1])}`, 14, 'pred')],
  reveal: (i) => { const [x, y] = solTruth(i); return [truthPoint([x, y], `(${n(x)}, ${n(y)})`), truthText([-7.7, -3.5], i.k === 2 ? 'ḣ₃ = h₁, ḣ₄ = ½h₁²' : 'ḣ₃ = 1, ḣ₄ = h₁', 13)]; },
  hints: (i) => {
    const [x] = solTruth(i);
    return [
      [box(addP(stCell(1.5, 2), [0, 0.0]), 0.9, 4 * ST.ch + 0.4)],
      [box(addP(stCell(1.5, 3), [0, 0.0]), 0.9, 4 * ST.ch + 0.4), note(addP(stCell(-1.7, 2.5), [0, 0]), 'top row first', 13)],
      [note([-4.3, -2.0], 'ḣ₃ − h₁ḣ₂ = v₃', 13)],
      [seg([x, -2.6], [x, 2.6], 'hint', 2.5), note([x, -3.0], `ḣ₃ = ${n(x)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const [x] = solTruth(i); return Math.abs(x) > 0.1 && Math.abs(p[0] + x) < 0.1; }, hint: () => [note([-1.4, -3.4], 'sign flips when solving')] },
    { test: (p, i) => { const [x, y] = solTruth(i); return Math.abs(p[0] - x) < 0.1 && Math.abs(y) > 0.1 && Math.abs(p[1] + y) < 0.1; }, hint: () => [note([-1.4, -3.4], 'h₁ḣ₃ also feeds B₄')] },
    { test: (p, i) => { const [x, y] = solTruth(i); return Math.abs(p[0] - x) < 0.1 && Math.abs(y) > 0.1 && Math.abs(p[1]) < 0.1; }, hint: () => [note([-1.4, -3.4], 'B₄ column still balances')] },
  ],
}));

type MoveI = { j: number; h1: number; h2: number };
const QCELL: string[][] = [['1', '0', '0', '0'], ['0', '1', '0', '0'], ['0', 'h₁', '1', '0'], ['0', '½h₁²', 'h₁', '1'], ['0', 'h₁h₂', 'h₂', '0']];
const qGrid = (x0: number, y0: number, j: number | null): El2[] => {
  const cw = 1.05, ch = 0.62, out: El2[] = [], R = QCELL.length - 1;
  QCELL.forEach((row, i) => row.forEach((s, c) => out.push(txt([x0 + c * cw, y0 - i * ch], s, 16, c === j ? 'accent' : s === '0' ? 'fixed' : 'given'))));
  out.push(poly([[x0 - 0.4, y0 + 0.35], [x0 - 0.55, y0 + 0.35], [x0 - 0.55, y0 - R * ch - 0.35], [x0 - 0.4, y0 - R * ch - 0.35]], 'given', 1.8));
  out.push(poly([[x0 + 3 * cw + 0.4, y0 + 0.35], [x0 + 3 * cw + 0.55, y0 + 0.35], [x0 + 3 * cw + 0.55, y0 - R * ch - 0.35], [x0 + 3 * cw + 0.4, y0 - R * ch - 0.35]], 'given', 1.8));
  if (j !== null) out.push(rect(x0 + j * cw - 0.45, y0 - R * ch - 0.32, x0 + j * cw + 0.45, y0 + 0.32, 'accent', false, 2));
  return out;
};
const colRates = (j: number, h1: number, h2: number) => [j === 0 ? 1 : 0, j === 1 ? 1 : 0, j === 1 ? h1 : j === 2 ? 1 : 0, j === 1 ? (h1 * h1) / 2 : j === 2 ? h1 : j === 3 ? 1 : 0, j === 1 ? h1 * h2 : j === 2 ? h2 : 0];
P.push(defineProbe<MoveI, number[]>({
  id: 'nonholonomic.chen-fliess-sussmann/which-h-move', concept: 'nonholonomic.chen-fliess-sussmann', pattern: 'pick-picture',
  prompt: 'Pick every h that starts moving.', difficulty: 3,
  generate: (r) => {
    const j = r.pick([0, 1, 1, 2, 2]);
    return { j, h1: j === 0 ? r.pick([0, 1, 1.5]) : r.pick([0, 1, 1.5, -1]), h2: r.pick([0, 0, 1, -1]) };
  },
  scene: ({ j, h1, h2 }) => scene2([-6.6, -3.5, 6.6, 3.6],
    txt([-3.4, 3.1], 'ḣ = Q(h)v', 22), ...qGrid(-5.0, 1.8, null),
    txt([-0.9, 0.6], '·', 30),
    ...[0, 1, 2, 3].map((k) => txt([0.0, 1.8 - k * 0.62], k === j ? '1' : '0', 16, k === j ? 'accent' : 'fixed')), txt([0.0, 2.65], 'v', 17, 'accent'),
    txt([4.2, 2.1], 'now', 16, 'fixed'),
    seg([3.0, 0], [5.4, 0], 'fixed', 1.2),
    rect(3.3, Math.min(0, h1), 3.9, Math.max(0, h1), 'given', true, 1.5, 0.5), txt([3.6, h1 < 0 ? 0.4 : -0.45], 'h₁', 14),
    rect(4.5, Math.min(0, h2), 5.1, Math.max(0, h2), 'given', true, 1.5, 0.5), txt([4.8, h2 < 0 ? 0.4 : -0.45], 'h₂', 14),
    txt([4.2, -1.6], `h₁ = ${n(h1)}, h₂ = ${n(h2)}`, 16, 'accent')),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3, 4].map((k) => textCard(`h${sb(k + 1)}`, 28)) }),
  truth: ({ j, h1, h2 }) => colRates(j, h1, h2).map((v, k) => (Math.abs(v) > 1e-9 ? k : -1)).filter((k) => k >= 0),
  reveal: ({ j, h1, h2 }) => colRates(j, h1, h2).map((v, k) => truthText([1.4, 1.8 - k * 0.62], `ḣ${sb(k + 1)} = ${n(v)}`, 15)),
  hints: ({ j, h1, h2 }) => [
    [box([0.0, 0.87], 0.7, 2.6)],
    [...qGrid(-5.0, 1.8, j).filter((e) => e.k === 'polyline' && e.role === 'accent').map((e) => ({ ...e, role: 'hint' as Role }))],
    [note([-3.4, -1.7], `column ${j + 1} of Q`, 15)],
    [note([-3.4, -2.4], `put h₁ = ${n(h1)}, h₂ = ${n(h2)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { j, h1 }) => j >= 1 && h1 !== 0 && p.length === 1, hint: () => [note([0, -2.9], 'Q has h₁ below the diagonal')] },
    { test: (p, { h1, h2 }) => h1 === 0 && h2 === 0 && p.length > 1, hint: () => [note([0, -2.9], 'at h = 0, Q = I')] },
    { test: (p, { j, h1, h2 }) => Math.abs(colRates(j, h1, h2)[4]!) > 1e-9 && !p.includes(4), hint: () => [note([0, -2.9], 'h₅ row: h₁h₂, h₂')] },
  ],
}));

// ═════════════════════════ nonholonomic.cfs-degree-three ═════════════════════════
type H3I = { first: 1 | 2; a: number; b: number; s1: number; s2: number; ask: 3 | 4 | 5 };
const h3Segs = ({ first, a, b, s1, s2 }: H3I): Seg[] => first === 1 ? [{ u1: s1, u2: 0, T: a }, { u1: 0, u2: s2, T: b }] : [{ u1: 0, u2: s1, T: a }, { u1: s2, u2: 0, T: b }];
const CFS3_EQ = (x: number, y: number, size = 15, rows = 5): El2[] => ['ḣ₁ = v₁', 'ḣ₂ = v₂', 'ḣ₃ = h₁v₂ + v₃', 'ḣ₄ = ½h₁²v₂ + h₁v₃ + v₄', 'ḣ₅ = h₁h₂v₂ + h₂v₃'].slice(0, rows).map((s, k) => txt([x, y - k * 0.6], s, size));
const H5_AB: [number, number][] = [[1, 1], [2, 1], [2, 0.5], [2, 1.5], [1.5, 1], [0.5, 1]];
const TP = { x0: -5.2, S: 1.6, hy: -1.45, ry: -2.95 };
/** A small time strip at height y: axis plus the samples of f(h) scaled into ±amp. */
function tpStrip(i: H3I, y: number, f: (h: number[]) => number, role: Role, name: string, amp = 0.55): El2[] {
  const { samples } = runCfs(h3Segs(i), 12), Tt = i.a + i.b, m = Math.max(1, ...samples.map((q) => Math.abs(f(q.h))));
  const pts = samples.map((q): V2 => [TP.x0 + TP.S * q.t, y + (amp * f(q.h)) / m]), e = last(samples);
  return [seg([TP.x0, y], [TP.x0 + TP.S * Tt + 0.2, y], 'fixed', 1), txt([TP.x0 - 0.45, y], name, 14, role), poly(pts, role, 2.5), txt([TP.x0 + TP.S * Tt + 0.55, last(pts)[1]], n(cl(f(e.h))), 13, role)];
}
P.push(defineProbe<H3I, number>({
  id: 'nonholonomic.cfs-degree-three/two-pulses', concept: 'nonholonomic.cfs-degree-three', pattern: 'set-value',
  prompt: 'What is h at the end?', difficulty: 3,
  promptFor: ({ ask }) => `What is h${sb(ask)} at the end?`,
  generate: (r) => {
    const first = r() < 0.72 ? 1 : 2, ask = (first === 1 ? r.pick([3, 4, 5]) : r.pick([3, 3, 5])) as 3 | 4 | 5;
    const [a, b] = ask === 5 ? r.pick(H5_AB) : ask === 4 ? [r.pick([1, 2]), r.pick([0.5, 1, 1.5])] : [r.pick([0.5, 1, 1.5, 2]), r.pick([0.5, 1, 1.5])];
    return { first, a, b, s1: r.sign(), s2: r.sign(), ask } as H3I;
  },
  scene: (i) => {
    const segs = h3Segs(i);
    return scene2([-6.6, -3.6, 6.6, 3.6],
      ...inputPlot(segs, TP.x0, 2.2, TP.S, 0.5, 'accent', ['v₁', 'v₂'], 1.9),
      ...[0, i.a, i.a + i.b].map((t, k) => txt([TP.x0 + TP.S * t, -0.6], k === 0 ? '0' : n(t), 12, 'fixed')), txt([TP.x0 + TP.S * (i.a + i.b) + 0.6, -0.6], 't', 13, 'fixed'),
      ...CFS3_EQ(2.6, 2.8), txt([2.6, -0.3], 'h(0) = 0, v₃ = v₄ = 0', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.25, start: -5, display: 'slider' }),
  truth: (i) => { const e = last(runCfs(h3Segs(i)).ends); return cl(e[i.ask - 1]!); },
  reveal: (i) => {
    const e = last(runCfs(h3Segs(i)).ends), v = cl(e[i.ask - 1]!), on = i.first === 1 ? i.a + i.b / 2 : i.a / 2;
    return [truthText([2.6, -1.6], `h${sb(i.ask)} = ${n(v)}`, 24), ...tpStrip(i, TP.ry, (h) => h[i.ask - 1]!, 'truth', `h${sb(i.ask)}`),
      truthText([TP.x0 + TP.S * on, TP.ry + 0.75], i.first === 2 ? 'flat: h₁ = 0' : i.ask === 3 ? 'slope h₁v₂' : i.ask === 4 ? 'slope ½h₁²v₂' : 'slope h₁h₂v₂', 12)];
  },
  hints: (i) => [
    [box([2.6, 2.8 - (i.ask - 1) * 0.6], 4.6, 0.55)],
    [note([2.6, -0.9], 'h₁ grows only under v₁', 14)],
    [note([2.6, -2.3], i.ask === 3 ? 'needs h₁ ≠ 0 while v₂ on' : i.ask === 4 ? 'h₁² sign never flips' : 'h₂ grows during v₂', 14)],
    i.ask === 5
      ? [...tpStrip(i, TP.hy, (h) => h[0]! * h[1]! * (i.first === 1 ? i.s2 : 0), 'hint', 'ḣ₅'), note([TP.x0 + TP.S * (i.a + i.b / 2), TP.hy + 0.75], i.first === 1 ? 'area = h₅' : 'h₁ = 0 then', 12)]
      : tpStrip(i, TP.hy, (h) => h[0]!, 'hint', 'h₁'),
  ],
  misconceptions: [
    { test: (p, i) => i.first === 2 && Math.abs(p) > 0.1, hint: () => [note([2.6, -3.1], 'h₁ was still 0 then')] },
    { test: (p, i) => i.ask === 4 && Math.abs(Math.abs(p) - i.a * i.a * i.b) < 0.1, hint: () => [note([2.6, -3.1], 'keep the ½ in ½h₁²')] },
    { test: (p, i) => i.ask === 5 && i.first === 1 && Math.abs(Math.abs(p) - i.a * i.b * i.b) < 0.1, hint: () => [note([2.6, -3.1], 'h₂ grows: a triangle, ½')] },
    { test: (p, i) => i.ask === 5 && i.first === 1 && i.b !== 1 && Math.abs(Math.abs(p) - i.a * i.b) < 0.1, hint: () => [note([2.6, -3.1], 'that is h₃, not h₅')] },
    { test: (p, i) => { const e = last(runCfs(h3Segs(i)).ends)[i.ask - 1]!; return Math.abs(e) > 0.1 && Math.abs(p + e) < 0.1; }, hint: () => [note([2.6, -3.1], 'check the signs of v')] },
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
    ...Array.from({ length: k - 3 }, (_, j) => unknownRow(-3.2, 2.3 - (j + 3) * 1.05, 6.4)).flat()),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k }) => hallUpTo(2, k),
  reveal: ({ k }) => [...hallFill(2, k, 4, -3.2, 2.3, 1.05, 6.4), truthText([4.4, -3.1], `${Array.from({ length: k }, (_, j) => witt(2, j + 1)).join(' + ')} = ${hallUpTo(2, k)}`, 18)],
  hints: ({ k }) => [
    [box([0.4, 1.25], 9.4, 3.3)],
    [note([-1.0, -2.65], '2 + 1 + 2 so far', 14), note([-4.2, -3.15], 's ≥ n = 5', 14)],
    [note([2.9, -2.65], 'length 4: (2⁴ − 2²)/4', 14)],
    [note([-1.0, -3.15], k >= 5 ? 'length 5: (2⁵ − 2)/5' : 'length 4 adds 3', 14)],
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
const rungY = (k: number) => -3.0 + (k - 2) * 0.8;
/** The chain as a ladder of constant fields ∂₂ … ∂₅: g₁'s entry q_k links rung k to rung k + 1, g₂ = ∂₂ sits on the bottom rung. */
const chainLadder = (): El2[] => [
  ...[2, 3, 4, 5].flatMap((k): El2[] => [seg([-5.4, rungY(k)], [-2.2, rungY(k)], 'fixed', 2), txt([-5.9, rungY(k)], `∂${sb(k)}`, 15, 'fixed')]),
  ...[2, 3, 4].flatMap((k): El2[] => { const x = -4.9 + (k - 2) * 0.9; return [arr([x, rungY(k) + 0.08], [x, rungY(k + 1) - 0.08], 'accent', 2.2), txt([x + 0.35, (rungY(k) + rungY(k + 1)) / 2], `q${sb(k)}`, 13, 'accent')]; }),
  arr([-3.2, rungY(2) + 0.18], [-2.3, rungY(2) + 0.18], 'accent', 2.5), txt([-2.75, rungY(2) + 0.45], 'g₂', 14, 'accent'),
  txt([-3.8, rungY(5) + 0.5], 'g₁ links rungs', 12, 'fixed'),
];
const vanVal = (c: number) => evalTree(C5_TREES[c]!, [CH5.g1, CH5.g2]);
const vanRung = (f: VF) => f.findIndex((p) => p.size > 0);
P.push(defineProbe<VanI, number[]>({
  id: 'nonholonomic.cfs-chained-five/vanishing-elements', concept: 'nonholonomic.cfs-chained-five', pattern: 'pick-picture',
  prompt: 'Pick every bracket that vanishes here.', difficulty: 4,
  generate: (r) => {
    for (let k = 0; k < 30; k++) { const cards = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 4); const z = cards.filter((c) => C5_ZERO[c]).length; if (z >= 1 && z <= 3) return { cards }; }
    return { cards: [0, 2, 3, 4] };
  },
  scene: () => scene2([-6.4, -3.6, 6.4, 3.4],
    txt([-3.2, 2.9], 'q̇₁ = u₁, q̇₂ = u₂', 16), txt([-3.2, 2.3], 'q̇₃ = q₂u₁, q̇₄ = q₃u₁', 16), txt([-3.2, 1.7], 'q̇₅ = q₄u₁', 16),
    txt([2.6, 2.6], 'g₁ = ∂₁ + q₂∂₃ + q₃∂₄ + q₄∂₅', 16, 'accent'), txt([2.6, 1.9], 'g₂ = ∂₂', 18, 'accent'),
    txt([1.6, 0.6], '[f, g] = (∂g/∂q)f − (∂f/∂q)g', 15, 'fixed'), ...chainLadder()),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(tStr(C5_TREES[c]!), 16)) }),
  truth: ({ cards }) => cards.map((c, k) => (C5_ZERO[c] ? k : -1)).filter((k) => k >= 0),
  reveal: ({ cards }) => cards.flatMap((c, k): El2[] => {
    const f = vanVal(c), z = vZero(f), rr = vanRung(f);
    return [truthText([2.6, -1.6 - 0.5 * k], `${tStr(C5_TREES[c]!)} = ${vfStr(f)}`, 13), ...(z ? [] : [truthPoint([-1.6, rungY(rr + 1)], vfStr(f))])];
  }),
  hints: () => [
    [box([2.6, 1.9], 2.2, 0.6)],
    [note([2.6, 1.25], 'constant fields commute', 14)],
    [nudge([-1.9, rungY(3)], [-1.9, rungY(4)], '[g₁, ·]: up'), note([2.6, -0.4], '[g₁, g₂] = −∂₃', 15)],
    [note([2.6, -1.0], '[g₂, −∂₃] = ?', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => [0, 1, 3].includes(cards[k]!)), hint: () => [note([-3.6, 1.05], 'ad_{g₁} climbs the chain')] },
    { test: (p, { cards }) => cards.some((c, k) => C5_ZERO[c] && !p.includes(k)), hint: () => [note([-3.6, 1.05], 'a second g₂ kills it')] },
  ],
}));

// the eight Hall coordinates of the five-state chain (v₅ = v₇ = v₈ = 0)
const cfs8 = (h: number[], v: number[]): number[] => {
  const [h1, h2] = [h[0]!, h[1]!], [v1, v2, v3, v4, , v6] = [v[0]!, v[1]!, v[2]!, v[3]!, 0, v[5]!];
  return [v1, v2, h1 * v2 + v3, 0.5 * h1 ** 2 * v2 + h1 * v3 + v4, h1 * h2 * v2 + h2 * v3, (h1 ** 3 * v2) / 6 + 0.5 * h1 ** 2 * v3 + h1 * v4 + v6, 0.5 * h1 ** 2 * h2 * v2 + h1 * h2 * v3 + h2 * v4, 0.5 * h1 * h2 ** 2 * v2 + 0.5 * h2 ** 2 * v3];
};
const CFS8_EQ = ['ḣ₁ = v₁', 'ḣ₂ = v₂', 'ḣ₃ = h₁v₂ + v₃', 'ḣ₄ = ½h₁²v₂ + h₁v₃ + v₄', 'ḣ₅ = h₁h₂v₂ + h₂v₃', 'ḣ₆ = ⅙h₁³v₂ + ½h₁²v₃ + h₁v₄ + v₆', 'ḣ₇ = ½h₁²h₂v₂ + h₁h₂v₃ + h₂v₄', 'ḣ₈ = ½h₁h₂²v₂ + ½h₂²v₃'];
/** The v_j coefficient in each row, as text (column j of Q). */
const Q8COL: Record<number, string[]> = {
  2: ['0', '1', 'h₁', '½h₁²', 'h₁h₂', '⅙h₁³', '½h₁²h₂', '½h₁h₂²'],
  3: ['0', '0', '1', 'h₁', 'h₂', '½h₁²', 'h₁h₂', '½h₂²'],
  4: ['0', '0', '0', '1', '0', 'h₁', 'h₂', '0'],
};
type W8I = { j: 2 | 3 | 4; h1: number; h2: number };
const w8Rates = ({ j, h1, h2 }: W8I) => cfs8([h1, h2, 0, 0, 0, 0, 0, 0], [0, 1, 2, 3, 4, 5].map((k) => (k === j - 1 ? 1 : 0))).map(cl);
const E8Y = (k: number) => 3.1 - k * 0.62;
P.push(defineProbe<W8I, number[]>({
  id: 'nonholonomic.cfs-chained-five/which-h-move-8', concept: 'nonholonomic.cfs-chained-five', pattern: 'pick-picture',
  prompt: 'Pick every h that starts moving.', difficulty: 4,
  generate: (r) => {
    for (let k = 0; k < 30; k++) { const j = r.pick([2, 2, 3, 4] as const), h1 = r.pick([0, 1, -1, 2]), h2 = r.pick([0, 1, -1, 2]); if (h1 !== 0 || h2 !== 0 || j === 2) return { j, h1, h2 }; }
    return { j: 2, h1: 1, h2: 0 };
  },
  scene: ({ j, h1, h2 }) => scene2([-6.8, -2.6, 7.4, 3.6],
    ...CFS8_EQ.map((e, k) => txt([-3.7, E8Y(k)], e, 14)),
    txt([4.9, 3.1], 'R⁸, v₅ = v₇ = v₈ = 0', 13, 'fixed'),
    txt([4.9, 2.2], `only v${sb(j)} = 1`, 18, 'accent'),
    txt([4.9, 1.4], 'now', 15, 'fixed'), seg([3.7, -0.4], [6.1, -0.4], 'fixed', 1.2),
    rect(4.0, -0.4 + Math.min(0, h1 * 0.6), 4.6, -0.4 + Math.max(0, h1 * 0.6), 'given', true, 1.5, 0.5), txt([4.3, h1 < 0 ? 0.0 : -0.8], 'h₁', 14),
    rect(5.2, -0.4 + Math.min(0, h2 * 0.6), 5.8, -0.4 + Math.max(0, h2 * 0.6), 'given', true, 1.5, 0.5), txt([5.5, h2 < 0 ? 0.0 : -0.8], 'h₂', 14),
    txt([4.9, -1.5], `h₁ = ${n(h1)}, h₂ = ${n(h2)}`, 16, 'accent')),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3, 4, 5, 6, 7].map((k) => textCard(`h${sb(k + 1)}`, 28)) }),
  truth: (i) => w8Rates(i).map((v, k) => (Math.abs(v) > 1e-9 ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => w8Rates(i).map((v, k) => truthText([2.2, E8Y(k)], `= ${n(v, 2)}`, 14)),
  hints: ({ j, h1, h2 }) => [
    [box([4.9, 2.2], 2.6, 0.6)],
    [note([4.9, -2.2], `keep v${sb(j)} terms`, 14)],
    [note([-1.2, -2.2], h1 === 0 && h2 === 0 ? 'h = 0 kills products' : h1 === 0 ? 'h₁ = 0 kills h₁ terms' : h2 === 0 ? 'h₂ = 0 kills h₂ terms' : 'no zero factor', 14)],
    Q8COL[j]!.map((c, k) => note([0.9, E8Y(k)], c, 12)),
  ],
  misconceptions: [
    { test: (p, i) => w8Rates(i).some((v, k) => Math.abs(v) < 1e-9 && p.includes(k)), hint: () => [note([-1.2, -2.2], 'a zero factor stops it')] },
    { test: (p, i) => w8Rates(i).some((v, k) => Math.abs(v) > 1e-9 && !p.includes(k)), hint: () => [note([-1.2, -2.2], 'deep rows move too')] },
  ],
}));

// two real pulses, read off a length-4 Hall coordinate of the eight-state equation
type HiI = { first: 1 | 2; A: number; B: number; sa: number; sb2: number; ask: 6 | 7 | 8 };
const HI_AB: Record<6 | 7 | 8, [number, number][]> = { 6: [[1, 1.5], [2, 1.5], [1, 3], [2, 0.75], [1.5, 2]], 7: [[1, 1], [2, 1], [1, 2], [2, 1.5], [1, 3]], 8: [[3, 1], [0.75, 2], [1.5, 2], [2, 1.5]] };
const hiSegs = ({ first, A, B, sa, sb2 }: HiI): { v: number[]; T: number }[] => first === 1
  ? [{ v: [sa, 0, 0, 0, 0, 0], T: A }, { v: [0, sb2, 0, 0, 0, 0], T: B }] : [{ v: [0, sa, 0, 0, 0, 0], T: A }, { v: [sb2, 0, 0, 0, 0, 0], T: B }];
function hiRun(i: HiI): { t: number; h: number[] }[] {
  let h = new Array(8).fill(0) as number[], t = 0; const out = [{ t, h }];
  for (const q of hiSegs(i)) { const path = integ((x) => cfs8(x, q.v), h, q.T, 30); path.slice(1).forEach((x, k) => out.push({ t: t + (q.T * (k + 1)) / 30, h: x })); h = last(path); t += q.T; }
  return out;
}
const HS = { x0: -5.4, S: 1.1 };
P.push(defineProbe<HiI, number>({
  id: 'nonholonomic.cfs-chained-five/two-pulse-high', concept: 'nonholonomic.cfs-chained-five', pattern: 'set-value',
  prompt: 'What is h at the end?', difficulty: 4,
  promptFor: ({ ask }) => `What is h${sb(ask)} at the end?`,
  generate: (r) => {
    const ask = r.pick([6, 6, 7, 8] as const), first = r() < 0.85 ? 1 : 2, [A, B] = r.pick(HI_AB[ask]);
    return { first, A, B, sa: r.sign(), sb2: r.sign(), ask } as HiI;
  },
  scene: (i) => scene2([-6.6, -3.6, 6.6, 3.6],
    ...inputPlot(hiSegs(i).map((q) => ({ u1: q.v[0]!, u2: q.v[1]!, T: q.T })), HS.x0, 2.4, HS.S, 0.5, 'accent', ['v₁', 'v₂'], 1.9),
    ...[0, i.A, i.A + i.B].map((t, k) => txt([HS.x0 + HS.S * t, -0.45], k === 0 ? '0' : n(t), 12, 'fixed')),
    txt([3.0, 3.0], 'ḣ₁ = v₁, ḣ₂ = v₂', 15), txt([2.4, 2.2], CFS8_EQ[i.ask - 1]!, 14),
    txt([3.0, 1.3], 'v₃ … v₈ = 0', 14, 'fixed'), txt([3.0, 0.7], 'h(0) = 0', 14, 'fixed')),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.125, start: -3, display: 'slider' }),
  tolerance: 0.07,
  truth: (i) => cl(last(hiRun(i)).h[i.ask - 1]!),
  reveal: (i) => {
    const run = hiRun(i), v = cl(last(run).h[i.ask - 1]!), m = Math.max(1, ...run.map((q) => Math.abs(q.h[i.ask - 1]!)));
    return [truthText([3.0, -0.6], `h${sb(i.ask)} = ${n(v, 3)}`, 22), seg([HS.x0, -2.9], [HS.x0 + HS.S * (i.A + i.B) + 0.2, -2.9], 'fixed', 1),
      poly(run.map((q): V2 => [HS.x0 + HS.S * q.t, -2.9 + (0.55 * q.h[i.ask - 1]!) / m]), 'truth', 2.5), txt([HS.x0 - 0.45, -2.9], `h${sb(i.ask)}`, 14, 'truth')];
  },
  hints: (i) => {
    const run = hiRun(i), rate = run.map((q) => (q.t > i.A + 1e-9 ? cfs8(q.h, hiSegs(i)[1]!.v)[i.ask - 1]! : 0)), m = Math.max(0.5, ...rate.map(Math.abs));
    const pts = run.map((q, k): V2 => [HS.x0 + HS.S * q.t, -1.6 + (0.55 * rate[k]!) / m]);
    return [
      [box([2.4, 2.2], 5.6, 0.55)],
      [note([3.0, -1.3], i.first === 1 ? 'only the v₂ term' : 'h₁ while v₂ on?', 14)],
      [note([3.0, -2.0], i.first === 1 ? `h₁ frozen at ${n(i.sa * i.A)}` : 'h₁ = 0 during v₂', 14)],
      [seg([HS.x0, -1.6], [HS.x0 + HS.S * (i.A + i.B) + 0.2, -1.6], 'fixed', 1), txt([HS.x0 - 0.45, -1.6], `ḣ${sb(i.ask)}`, 13, 'hint'),
        poly([...pts, [last(pts)[0], -1.6], [HS.x0 + HS.S * i.A, -1.6]], 'hint', 2, { closed: true, fill: true, opacity: 0.25 }), note([3.0, -2.7], 'area = answer', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.first === 2 && Math.abs(p) > 0.1, hint: () => [note([3.0, -3.2], 'h₁ was 0 while v₂ on')] },
    { test: (p, i) => i.first === 1 && i.ask === 6 && Math.abs(Math.abs(p) - i.A ** 3 * i.B) < 0.07, hint: () => [note([3.0, -3.2], 'keep the ⅙')] },
    { test: (p, i) => i.first === 1 && i.ask === 7 && Math.abs(Math.abs(p) - (i.A * i.B) ** 2 / 2) < 0.07, hint: () => [note([3.0, -3.2], 'h₂ grows: another ½')] },
    { test: (p, i) => i.first === 1 && i.ask === 8 && Math.abs(Math.abs(p) - (i.A * i.B ** 3) / 2) < 0.07, hint: () => [note([3.0, -3.2], '∫t² dt = t³/3')] },
    { test: (p, i) => { const t = last(hiRun(i)).h[i.ask - 1]!; return Math.abs(t) > 0.1 && Math.abs(p + t) < 0.07; }, hint: () => [note([3.0, -3.2], 'check the signs of v')] },
  ],
}));

// which length-4 products are Philip Hall basis elements?
type L4I = { cards: number[] };
const L4_TREES: Tree[] = [[1, [1, [1, 2]]], [2, [1, [1, 2]]], [1, [2, [1, 2]]], [2, [2, [1, 2]]], [[1, 2], [1, 2]], [[1, [1, 2]], 2]];
const HALL_ORDER: Tree[] = [1, 2, [1, 2], [1, [1, 2]], [2, [1, 2]]];
const hIdx = (t: Tree) => HALL_ORDER.findIndex((u) => JSON.stringify(u) === JSON.stringify(t));
/** [X, Y] with X, Y basis elements is a Hall element when X < Y and, if Y = [Y₁, Y₂], Y₁ ≤ X. */
const isHall = (t: Tree): boolean => {
  if (typeof t === 'number') return true;
  const [X, Y] = t, x = hIdx(X), y = hIdx(Y);
  if (x < 0 || y < 0 || x >= y) return false;
  return typeof Y === 'number' || hIdx(Y[0]) <= x;
};
P.push(defineProbe<L4I, number[]>({
  id: 'nonholonomic.cfs-chained-five/length-four-pick', concept: 'nonholonomic.cfs-chained-five', pattern: 'pick-picture',
  prompt: 'Pick every length-4 Hall basis element.', difficulty: 4,
  generate: (r) => ({ cards: r.shuffle([0, 1, 2, 3, 4, 5]) }),
  scene: () => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([0, 2.9], 'ordered so far', 14, 'fixed'),
    ...HALL_ORDER.map((t, k) => txt([-5.2 + k * 2.6, 2.1], tStr(t), 15)), ...[0, 1, 2, 3].map((k) => txt([-3.9 + k * 2.6, 2.1], '<', 15, 'fixed')),
    txt([0, 0.9], 'B = [X, Y], X, Y basis', 15, 'accent'), txt([0, 0.2], 'length 4', 15, 'accent')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(tStr(L4_TREES[c]!), 15)) }),
  truth: ({ cards }) => cards.map((c, k) => (isHall(L4_TREES[c]!) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.3], 'B₆, B₇, B₈', 20), truthText([0, -2.1], '[g₁, [g₂, ·]]: Jacobi', 15)],
  hints: () => [
    [box([0, 2.1], 12.4, 0.65)],
    [note([-3.4, -0.6], 'need X < Y', 14)],
    [note([3.4, -0.6], 'Y = [Y₁, Y₂]: Y₁ ≤ X', 14)],
    [note([0, -1.3], '[A, A] = 0', 14), note([0, -2.0], 'three survive', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => cards[k] === 2), hint: () => [note([0, -2.8], 'Jacobi: it equals B₇')] },
    { test: (p, { cards }) => p.some((k) => cards[k] === 5), hint: () => [note([0, -2.8], 'order fails: swap it')] },
    { test: (p, { cards }) => p.some((k) => cards[k] === 4), hint: () => [note([0, -2.8], '[A, A] = 0')] },
    { test: (p, { cards }) => cards.some((c, k) => isHall(L4_TREES[c]!) && !p.includes(k)), hint: () => [note([0, -2.8], 'B₆, B₇, B₈: three')] },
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

// plan: two straight legs to (a, b), then one square loop that adds the missing z
type FdI = { a: number; b: number; c: number; xFirst: boolean };
const fdLegs = ({ a, b, xFirst }: FdI): Seg[] => (xFirst ? [{ u1: 1, u2: 0, T: a }, { u1: 0, u2: 1, T: b }] : [{ u1: 0, u2: 1, T: b }, { u1: 1, u2: 0, T: a }]);
/** Square loop of side |T| starting at the corner reached by the legs: counter-clockwise for T > 0. */
const fdLoop = (T: number): Seg[] => { const d = Math.abs(T); return T >= 0 ? [{ u1: 1, u2: 0, T: d }, { u1: 0, u2: 1, T: d }, { u1: -1, u2: 0, T: d }, { u1: 0, u2: -1, T: d }] : [{ u1: 0, u2: 1, T: d }, { u1: 1, u2: 0, T: d }, { u1: 0, u2: -1, T: d }, { u1: -1, u2: 0, T: d }]; };
const fdLegZ = (i: FdI) => heisRun(fdLegs(i)).z;
const FD_O: V2 = [-1.2, -3.0], FD_G = { x: 5.4, b: -1.0, s: 0.5 };
const fdPath = (segs: readonly Seg[], from: V2 = [0, 0]): V2[] => { const out: V2[] = [from]; for (const q of segs) { const p0 = last(out); out.push([p0[0] + q.u1 * q.T, p0[1] + q.u2 * q.T]); } return out; };
const fdDraw = (segs: readonly Seg[], from: V2, role: Role, w = 2.5): El2[] => { const P2 = fdPath(segs, from).map((p) => addP(FD_O, p)); return P2.slice(1).map((p, k) => arr(P2[k]!, p, role, w)); };
P.push(defineProbe<FdI, number>({
  id: 'nonholonomic.piecewise-constant-steering/fix-the-drift', concept: 'nonholonomic.piecewise-constant-steering', pattern: 'set-value',
  prompt: 'What loop side fixes the z gap?', difficulty: 4,
  generate: (r) => {
    const a = r.pick([1, 1.5, 2]), b = r.pick([1, 1.5, 2]), xFirst = r() < 0.75, gap = r.sign() * r.pick([0.25, 0.49, 1, 1.44, 2.25]);
    return { a, b, xFirst, c: cl((xFirst ? a * b : 0) + gap) };
  },
  scene: (i) => scene2([-6.6, -3.6, 6.6, 3.8],
    seg([FD_O[0] - 0.3, FD_O[1]], [FD_O[0] + 4.2, FD_O[1]], 'fixed', 1.2), seg([FD_O[0], FD_O[1] - 0.3], [FD_O[0], FD_O[1] + 4.6], 'fixed', 1.2),
    txt([FD_O[0] + 4.35, FD_O[1] - 0.3], 'x', 13, 'fixed'), txt([FD_O[0] - 0.3, FD_O[1] + 4.6], 'y', 13, 'fixed'),
    ...fdDraw(fdLegs(i), [0, 0], 'accent'), pt(addP(FD_O, [i.a, i.b]), 'given', 6),
    seg([FD_G.x, -3.4], [FD_G.x, 3.4], 'fixed', 1.2), seg([FD_G.x - 0.2, FD_G.b], [FD_G.x + 0.2, FD_G.b], 'fixed', 2), txt([FD_G.x, 3.6], 'z', 14, 'fixed'),
    seg([FD_G.x - 0.4, FD_G.b + FD_G.s * i.c], [FD_G.x + 0.4, FD_G.b + FD_G.s * i.c], 'accent', 3.5), txt([FD_G.x + 0.85, FD_G.b + FD_G.s * i.c], `goal ${n(i.c)}`, 12, 'accent'),
    txt([-4.8, 3.3], 'ẋ = u₁, ẏ = u₂', 15), txt([-4.8, 2.7], 'ż = x u₂', 15),
    txt([-4.8, 1.7], `goal (${n(i.a)}, ${n(i.b)}, ${n(i.c)})`, 15, 'accent'),
    txt([-4.8, 0.8], i.xFirst ? '1: u₁ for a' : '1: u₂ for b', 14), txt([-4.8, 0.2], i.xFirst ? '2: u₂ for b' : '2: u₁ for a', 14), txt([-4.8, -0.4], '3: square, side T', 14),
    txt([-4.8, -1.4], 'T < 0: reversed', 12, 'fixed')),
  widget: () => ({ k: 'value', min: -1.6, max: 1.6, step: 0.05, start: 0, display: 'slider' }),
  tolerance: 0.03,
  truth: (i) => { const g = i.c - fdLegZ(i); return cl(Math.sign(g) * Math.sqrt(Math.abs(g))); },
  live: (i, p) => Math.abs(p) < 0.01 ? [] : fdDraw(fdLoop(p), [i.a, i.b], 'pred', 2),
  reveal: (i) => {
    const g = i.c - fdLegZ(i), T = Math.sign(g) * Math.sqrt(Math.abs(g)), sq = fdPath(fdLoop(T), [i.a, i.b]).map((p) => addP(FD_O, p));
    return [poly(sq, 'truth', 0, { closed: true, fill: true, opacity: 0.2 }), ...fdDraw(fdLoop(T), [i.a, i.b], 'truth', 2.5),
      truthArrow([FD_G.x + 0.25, FD_G.b + FD_G.s * fdLegZ(i)], [FD_G.x + 0.25, FD_G.b + FD_G.s * i.c]), truthText([FD_G.x - 1.1, FD_G.b + FD_G.s * (fdLegZ(i) + i.c) / 2], `T² = ${n(Math.abs(g))}`, 13), truthText([-4.8, -2.4], `T = ${n(cl(T))}`, 20)];
  },
  hints: (i) => {
    const z = fdLegZ(i), g = i.c - z;
    return [
      [seg([FD_G.x - 0.4, FD_G.b + FD_G.s * z], [FD_G.x + 0.4, FD_G.b + FD_G.s * z], 'hint', 3), note([FD_G.x - 1.1, FD_G.b + FD_G.s * z], 'after legs', 12)],
      [note([2.0, 3.3], i.xFirst ? 'legs lift z: ab' : 'x = 0 on u₂ leg', 13)],
      [note([2.0, 2.7], `loop adds ${n(cl(g))}`, 13)],
      [note([2.0, 2.1], 'loop adds ±T²', 13), note([2.0, 1.5], g > 0 ? 'z up: CCW' : 'z down: CW', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => fdLegZ(i) !== 0 && Math.abs(Math.abs(p) - Math.sqrt(Math.abs(i.c))) < 0.03, hint: () => [note([0.6, -3.3], 'the legs already lift z', 13)] },
    { test: (p, i) => { const g = i.c - fdLegZ(i); return Math.abs(p + Math.sign(g) * Math.sqrt(Math.abs(g))) < 0.03; }, hint: () => [note([0.6, -3.3], 'reversed loop: wrong sign', 13)] },
    { test: (p, i) => { const g = i.c - fdLegZ(i); return Math.abs(g) !== 1 && Math.abs(p - g) < 0.03; }, hint: () => [note([0.6, -3.3], 'the lift is T², not T', 13)] },
  ],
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

type BtKind = 'L2' | 'L3' | 'L4' | 'no221' | 'no112';
type BtI = { kind: BtKind };
const BCH_TILES: { s: string; lv: number }[] = [{ s: 'g₁', lv: 1 }, { s: 'g₂', lv: 1 }, { s: '½[g₁, g₂]', lv: 2 }, { s: '1/12[g₁, [g₁, g₂]]', lv: 3 }, { s: '−1/12[g₂, [g₁, g₂]]', lv: 3 }, { s: '…', lv: 4 }];
/** Tiles that vanish for each kind of nilpotency. */
const BT_ZERO: Record<BtKind, number[]> = { L2: [2, 3, 4, 5], L3: [3, 4, 5], L4: [5], no221: [4, 5], no112: [3, 5] };
const BT_TEXT: Record<BtKind, [string, string]> = {
  L2: ['g₁, g₂ commute', '[g₁, g₂] = 0'], L3: ['double brackets = 0', 'length ≥ 3: 0'], L4: ['triple brackets = 0', 'length ≥ 4: 0'],
  no221: ['only [g₂, [g₁, g₂]] = 0', 'length ≥ 4: 0'], no112: ['only [g₁, [g₁, g₂]] = 0', 'length ≥ 4: 0'],
};
const bchTileX = (k: number) => [-5.6, -4.4, -2.6, 0.4, 3.9, 6.0][k]!;
const btKept = ({ kind }: BtI) => BCH_TILES.length - BT_ZERO[kind].length;
P.push(defineProbe<BtI, number>({
  id: 'nonholonomic.bch-vector-fields/term-count', concept: 'nonholonomic.bch-vector-fields', pattern: 'count',
  prompt: 'How many terms does the exponent keep?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['L2', 'L3', 'L4', 'no221', 'no112'] as const) }),
  scene: ({ kind }) => scene2([-6.8, -3.2, 6.8, 3.4],
    txt([0, 2.8], 'e^(g₁)e^(g₂) = e^Z', 22),
    ...BCH_TILES.flatMap((t, k): El2[] => [txt([bchTileX(k), 1.3], t.s, 15), txt([bchTileX(k), 0.6], t.lv < 4 ? `length ${t.lv}` : '', 11, 'fixed')]),
    ...[0, 1, 2, 3, 4].map((k) => txt([(bchTileX(k) + bchTileX(k + 1)) / 2, 1.3], '+', 15, 'fixed')),
    txt([0, -0.9], BT_TEXT[kind][0], 20, 'accent'), txt([0, -1.6], BT_TEXT[kind][1], 16, 'accent')),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: btKept,
  reveal: ({ kind }) => BCH_TILES.map((_, k) => k).filter((k) => !BT_ZERO[kind].includes(k)).map((k) => truthText([bchTileX(k), 2.0], '✓', 18)),
  hints: ({ kind }) => [
    [box([0, -1.25], 6.2, 1.4)],
    [note([0, -2.3], 'zero brackets drop', 15)],
    BT_ZERO[kind].map((k) => seg([bchTileX(k) - (k === 5 ? 0.3 : 1.2), 1.0], [bchTileX(k) + (k === 5 ? 0.3 : 1.2), 1.6], 'hint', 3)),
    [note([bchTileX(0) + 0.6, -0.1], '2 at length 1', 13)],
  ],
  misconceptions: [
    { test: (p) => p >= 6, hint: () => [note([0, -2.9], 'drop terms that vanish')] },
    { test: (p, { kind }) => (kind === 'no221' || kind === 'no112') && p === 3, hint: () => [note([0, -2.9], 'one length-3 term survives')] },
    { test: (p, i) => (i.kind === 'L2' || i.kind === 'L3' || i.kind === 'L4') && p === Number(i.kind[1]) && p !== btKept(i), hint: () => [note([0, -2.9], 'count terms, not lengths')] },
  ],
}));

// third-order BCH: the coefficients of [g₁, [g₁, g₂]] and [g₂, [g₁, g₂]] in log(e^(ag₁) e^(bg₂))
type B3I = { a: number; b: number; ask: 'X' | 'Y' };
const B3_AB: [number, number][] = [[3, 1], [3, 2], [3, 3], [1, 3], [2, 3]];
/** Z = X + Y + ½[X, Y] + 1/12[X, [X, Y]] − 1/12[Y, [X, Y]] + …, X = ag₁, Y = bg₂. */
const b3Truth = ({ a, b, ask }: B3I) => cl(ask === 'X' ? (a * a * b) / 12 : -(a * b * b) / 12);
P.push(defineProbe<B3I, number>({
  id: 'nonholonomic.bch-vector-fields/third-order', concept: 'nonholonomic.bch-vector-fields', pattern: 'set-value',
  prompt: 'What multiplies this double bracket in Z?', difficulty: 4,
  generate: (r) => { const [a, b] = r.pick(B3_AB); return { a: a * r.sign(), b: b * r.sign(), ask: r.pick(['X', 'Y'] as const) }; },
  scene: ({ a, b, ask }) => scene2([-6.8, -3.6, 6.8, 4.0],
    seg([-6.4, 0], [-1.0, 0], 'fixed', 1), seg([-3.7, -2.6], [-3.7, 2.6], 'fixed', 1),
    arr([-3.7, 0], [-3.7 + 0.7 * a, 0], 'accent', 3), arr([-3.7 + 0.7 * a, 0], [-3.7 + 0.7 * a, 0.7 * b], 'accent', 3),
    txt([-3.7 + 0.35 * a, -0.4 * Math.sign(b)], 'a g₁', 14, 'accent'), txt([-3.7 + 0.7 * a + 0.55 * Math.sign(a), 0.35 * b], 'b g₂', 14, 'accent'),
    txt([3.0, 3.4], `a = ${n(a)}, b = ${n(b)}`, 20, 'accent'),
    txt([3.0, 2.5], 'e^(ag₁)e^(bg₂) = e^Z', 17),
    txt([3.0, 1.6], 'Z = ag₁ + bg₂ + ½ab[g₁, g₂]', 14),
    txt([3.0, 0.9], ask === 'X' ? '+ (?)[g₁, [g₁, g₂]] + …' : '+ (?)[g₂, [g₁, g₂]] + …', 15, 'accent'),
    txt([3.0, -0.3], 'e^X e^Y = e^(X + Y + ½[X, Y] + …)', 14, 'fixed')),
  widget: () => ({ k: 'value', min: -2.5, max: 2.5, step: 0.25, start: 0, display: 'slider' }),
  truth: b3Truth,
  reveal: (i) => [truthText([3.0, -2.9], `${i.ask === 'X' ? 'a²b/12' : '−ab²/12'} = ${n(b3Truth(i))}`, 20)],
  hints: ({ a, b, ask }) => [
    [box([3.0, 0.9], 5.2, 0.6)],
    [note([3.0, -1.0], '+1/12[X, [X, Y]]', 14), note([3.0, -1.55], '−1/12[Y, [X, Y]]', 14)],
    [note([3.0, -2.1], 'X = ag₁, Y = bg₂', 14)],
    [note([-3.7, -3.0], ask === 'X' ? `[X, [X, Y]] = ${n(a * a * b)}[g₁, [g₁, g₂]]` : `[Y, [X, Y]] = ${n(a * b * b)}[g₂, [g₁, g₂]]`, 13)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p + b3Truth(i)) < 0.1, hint: () => [note([3.0, -3.4], 'the Y term subtracts')] },
    { test: (p, i) => Math.abs(Math.abs(p) - Math.abs(b3Truth(i)) * 6) < 0.1, hint: () => [note([3.0, -3.4], 'third order: 1/12, not ½')] },
    { test: (p, { a, b, ask }) => Math.abs(a) !== Math.abs(b) && Math.abs(Math.abs(p) - Math.abs(ask === 'X' ? a * b * b : a * a * b) / 12) < 0.1, hint: () => [note([3.0, -3.4], 'X twice: a²b; Y twice: ab²')] },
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

type LkI = { kind: 'sq1' | 'sq2' | 'sqX' | 'sqY' | 'oct'; d: number; a: number };
const OCT_LEGS: [number, number][] = [[1, 0], [0, 1], [-1, 0], [0, -1], [-1, 0], [0, 1], [1, 0], [0, -1]];
const lkSegs = ({ kind, d, a }: LkI): Seg[] => {
  if (kind === 'oct') return OCT_LEGS.map(([u1, u2]) => ({ u1, u2, T: d }));
  const sq = cycSegs({ order: kind === 'sq2' ? 2 : 1, d });
  return kind === 'sqX' ? [...sq, { u1: 1, u2: 0, T: a }] : kind === 'sqY' ? [...sq, { u1: 0, u2: 1, T: a }] : sq;
};
const lkH = (i: LkI) => last(runCfs(lkSegs(i)).ends);
const LK_O: V2 = [-3.4, -1.6], LK_K = 1.2;
/** The legs in the (h₁, h₂) plane: numbered, the extra fifth leg dashed and set off, the second square of the eight set off. */
function lkLegs(i: LkI, role: Role = 'accent'): El2[] {
  const pts = runCfs(lkSegs(i)).ends.map((h): V2 => [LK_O[0] + LK_K * h[0]!, LK_O[1] + LK_K * h[1]!]);
  return pts.slice(1).flatMap((p, k): El2[] => {
    const a = pts[k]!, dn = normP(subP(p, a)), nrm: V2 = [-dn[1], dn[0]];
    const extra = (i.kind === 'sqX' || i.kind === 'sqY') && k === 4, second = i.kind === 'oct' && k >= 4;
    const off = mulP(nrm, extra ? -0.15 : second ? -0.08 : i.kind === 'oct' ? 0.08 : 0);
    const mid = addP(mulP(addP(a, p), 0.5), addP(off, mulP(nrm, extra || second ? -0.25 : 0.25)));
    return [{ k: 'arrow', from: addP(a, off), to: addP(p, off), role, width: 2.8, ...(extra ? { dash: true } : {}) } as El2, txt(mid, String(k + 1), 11, 'fixed')];
  });
}
P.push(defineProbe<LkI, number[]>({
  id: 'nonholonomic.loop-hall-coordinates/which-coordinates', concept: 'nonholonomic.loop-hall-coordinates', pattern: 'pick-picture',
  prompt: 'Pick every h that ends non-zero.', difficulty: 4,
  generate: (r) => ({ kind: r.pick(['sq1', 'sq2', 'sqX', 'sqY', 'oct'] as const), d: r.pick([1, 1.5]), a: r.pick([1, 1.5]) }),
  scene: (i) => {
    const O = LK_O, minX = i.kind === 'oct' ? -1.5 * LK_K * i.d : 0;
    return scene2([-6.6, -3.4, 6.6, 3.8],
      seg([O[0] - 0.6 + minX, O[1]], [O[0] + 3.6, O[1]], 'fixed', 1.2), seg([O[0], O[1] - 0.6], [O[0], O[1] + 4.4], 'fixed', 1.2), txt([O[0] + 3.7, O[1] - 0.35], 'h₁', 14, 'fixed'), txt([O[0] - 0.35, O[1] + 4.5], 'h₂', 14, 'fixed'),
      ...lkLegs(i), pt(O, 'given', 7), txt([O[0] + 0.55, O[1] - 0.45], 'start', 13),
      txt([-3.4, 3.4], i.kind === 'oct' ? 'legs 1–8' : (i.kind === 'sqX' || i.kind === 'sqY') ? 'legs 1–5' : 'legs 1–4', 13, 'fixed'),
      ...CFS3_EQ(3.4, 3.0, 15, 4), txt([3.4, 0.6], 'h(0) = 0, real v₁, v₂', 13, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: ['along g₁', 'along g₂', '[g₁, g₂]', '[g₁, [g₁, g₂]]'].map((s, k) => textCard(`h${sb(k + 1)}`, 26, 'given', s)) }),
  truth: (i) => lkH(i).slice(0, 4).map((v, k) => (Math.abs(v) > 1e-6 ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => [truthText([3.4, -0.6], `h = (${lkH(i).slice(0, 4).map((v) => n(v, 2)).join(', ')}, …)`, 15)],
  hints: (i) => {
    const e = lkH(i);
    return [
      [ring(LK_O, 0.4), ring([LK_O[0] + LK_K * e[0]!, LK_O[1] + LK_K * e[1]!], 0.55)],
      [note([3.4, -1.3], i.kind === 'oct' ? 'opposite turns' : 'enclosed area → h₃', 14)],
      [box([3.4, 1.2], 5.0, 0.55)],
      [note([3.4, -2.0], i.kind === 'oct' ? 'h₁² ≥ 0: both add' : 'v₂ acts while h₁ ≠ 0', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind === 'oct' && p.includes(2), hint: () => [note([0, -2.9], 'opposite loops: areas cancel')] },
    { test: (p, i) => i.kind === 'oct' && !p.includes(3), hint: () => [note([0, -2.9], 'h₄ = ½∫h₁²dh₂: both add')] },
    { test: (p) => p.includes(2) && !p.includes(3), hint: () => [note([0, -2.9], 'h₄ leaks: ½h₁²v₂ ≠ 0')] },
    { test: (p, i) => (i.kind === 'sq1' || i.kind === 'sq2' || i.kind === 'oct') && (p.includes(0) || p.includes(1)), hint: () => [note([0, -2.9], 'the loop closes up')] },
    { test: (p, i) => i.kind !== 'oct' && !p.includes(2), hint: () => [note([0, -2.9], 'a loop leaves h₃')] },
  ],
}));

// eight legs (two squares, opposite turns) cancel h₃ and leave h₄ ∝ s³
type CrI = { mode: 'bar' | 'seg'; s1: number; c: number; eps: number };
const eightSegs = (s: number): Seg[] => [[1, 0], [0, 1], [-1, 0], [0, -1], [-1, 0], [0, 1], [1, 0], [0, -1]].map(([a, b]) => ({ u1: a!, u2: b!, T: s }));
const eightH4 = (s: number) => last(runCfs(eightSegs(s)).ends)[3]!;
const CR_O: V2 = [-3.6, -0.4];
P.push(defineProbe<CrI, number>({
  id: 'nonholonomic.loop-hall-coordinates/cube-root-segment', concept: 'nonholonomic.loop-hall-coordinates', pattern: 'set-value',
  prompt: 'How big is h₄ for this segment?', difficulty: 3,
  promptFor: ({ mode }) => (mode === 'bar' ? 'How big is h₄ for this segment?' : 'How long must each segment be?'),
  generate: (r) => {
    const mode = r() < 0.6 ? 'bar' : 'seg';
    const [s1, c] = r.pick([[1, 0.5], [1, 1.5], [1, 2], [0.5, 2], [0.5, 3]] as [number, number][]);
    return { mode, s1: mode === 'bar' ? s1 : 1, c: mode === 'bar' ? c : 1, eps: mode === 'seg' ? r.pick([0.125, 3.375, 8, 1.728]) : 0 };
  },
  scene: (i) => {
    const K = 1.1 / Math.max(1, i.s1), segs = eightSegs(i.s1), ref = eightH4(i.s1), pts = fdPath(segs).map((p) => addP(CR_O, mulP(p, K)));
    return scene2([-6.6, -3.6, 6.6, 3.8],
      seg([CR_O[0] - 1.6, CR_O[1]], [CR_O[0] + 1.6, CR_O[1]], 'fixed', 1), seg([CR_O[0], CR_O[1] - 1.0], [CR_O[0], CR_O[1] + 1.6], 'fixed', 1),
      txt([CR_O[0] + 1.75, CR_O[1] - 0.3], 'h₁', 13, 'fixed'), txt([CR_O[0] - 0.3, CR_O[1] + 1.7], 'h₂', 13, 'fixed'),
      ...pts.slice(1).map((p, k) => { const a = pts[k]!, d = normP(subP(p, a)), off: V2 = mulP([-d[1], d[0]], k < 4 ? 0.06 : -0.06); return arr(addP(a, off), addP(p, off), 'accent', 2.2); }),
      txt([CR_O[0], 2.4], `8 legs, side ${n(i.s1)}`, 14, 'accent'), txt([CR_O[0], 3.1], 'u₁, u₂, −u₁, −u₂, −u₁, u₂, u₁, −u₂', 12, 'fixed'),
      txt([CR_O[0], -2.6], 'h = (0, 0, 0, h₄, 0)', 14, 'fixed'),
      seg([0.8, -2.8], [6.2, -2.8], 'fixed', 1.2),
      rect(1.4, -2.8, 2.4, -2.8 + 0.6 * ref, 'accent', true, 1.5, 0.7), txt([1.9, -2.8 + 0.6 * ref + 0.35], `h₄ = ${n(ref, 3)}`, 13, 'accent'), txt([1.9, -3.2], `side ${n(i.s1)}`, 12, 'accent'),
      ...(i.mode === 'bar'
        ? [rect(4.2, -2.8, 5.2, -2.75, 'given', false, 1.5), txt([4.7, -3.2], `side ${n(i.s1 * i.c)}`, 12), txt([4.7, -2.4], '?', 18)]
        : [rect(4.2, -2.8, 5.2, -2.8 + 0.6 * i.eps, 'given', false, 2), txt([4.7, -2.8 + 0.6 * i.eps + 0.35], `goal ${n(i.eps, 3)}`, 13), txt([4.7, -3.2], 'side ?', 12)]));
  },
  widget: (i) => (i.mode === 'bar' ? { k: 'value', min: 0, max: 8, step: 0.125, start: 0, display: 'slider' } : { k: 'value', min: 0, max: 2.5, step: 0.05, start: 0, display: 'slider' }),
  tolerance: 0.03,
  truth: (i) => (i.mode === 'bar' ? cl(eightH4(i.s1 * i.c)) : cl(Math.cbrt(i.eps / eightH4(1)))),
  live: (i, p) => (i.mode === 'bar' ? [rect(4.2, -2.8, 5.2, -2.8 + 0.6 * p, 'pred', true, 1.5, 0.5)] : [txt([4.7, 0.6], `side ${n(p)}`, 14, 'pred')]),
  reveal: (i) => i.mode === 'bar'
    ? [rect(4.2, -2.8, 5.2, -2.8 + 0.6 * eightH4(i.s1 * i.c), 'truth', false, 2.5), truthText([4.7, -2.8 + 0.6 * eightH4(i.s1 * i.c) + 0.35], n(eightH4(i.s1 * i.c), 3), 15), truthText([3.3, 3.2], `× ${n(i.c)}³`, 18)]
    : [truthText([3.3, 3.2], `side = ∛${n(i.eps, 3)} = ${n(Math.cbrt(i.eps), 2)}`, 16)],
  hints: (i) => [
    [ring(CR_O, 1.5)],
    [note([3.3, 2.5], 'areas cancel: h₃ = 0', 13)],
    [note([3.3, 1.8], 'h₄ = ½∫h₁² dh₂', 13), note([3.3, 1.2], 'h₄ ∝ side³', 13)],
    i.mode === 'bar' ? [note([3.3, 0.5], `side × ${n(i.c)}`, 14), note([3.3, -0.1], `h₄ × ${n(i.c)}·${n(i.c)}·${n(i.c)}`, 14)] : [note([3.3, 0.5], 'side³ = goal', 14), note([3.3, -0.1], 'cube root', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mode === 'bar' && Math.abs(p - eightH4(i.s1) * i.c * i.c) < 0.06, hint: () => [note([0.5, -3.3], 'a double bracket: s³', 13)] },
    { test: (p, i) => i.mode === 'bar' && Math.abs(p - eightH4(i.s1) * i.c) < 0.06, hint: () => [note([0.5, -3.3], 'grows faster than the side', 13)] },
    { test: (p, i) => i.mode === 'seg' && i.eps !== 1 && Math.abs(p - Math.sqrt(i.eps)) < 0.05, hint: () => [note([0.5, -3.3], 'cube root, not square root', 13)] },
    { test: (p, i) => i.mode === 'seg' && i.eps !== 1 && Math.abs(p - i.eps) < 0.05, hint: () => [note([0.5, -3.3], 'h₄ grows like side³', 13)] },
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
/** Link lengths and relative joint angles of a planar chain through these points. */
function chainOf(pts: readonly V2[]): { L: number[]; q: number[] } {
  const L = pts.slice(1).map((p, k) => Math.hypot(p[0] - pts[k]![0], p[1] - pts[k]![1]));
  const abs = pts.slice(1).map((p, k) => Math.atan2(p[1] - pts[k]![1], p[0] - pts[k]![0]));
  return { L, q: abs.map((a, k) => (k === 0 ? a : a - abs[k - 1]!)) };
}
/** Move the joints so the tip reaches `tip` (same links, same base), starting from q + δq. */
function chainTo(pts: readonly V2[], tip: V2, dq: readonly number[] = []): V2[] {
  const { L } = chainOf(pts), base = pts[0]!;
  let q = chainOf(pts).q.map((x, k) => x + (dq[k] ?? 0));
  for (let it = 0; it < 30; it++) {
    const t = planarFK(L, q, base).tip, e = [tip[0] - t[0]!, tip[1] - t[1]!];
    const Jp = pinv(planarJacobian(L, q)); q = q.map((x, k) => x + Jp[k]![0]! * e[0]! + Jp[k]![1]! * e[1]!);
  }
  return planarFK(L, q, base).points.map((p) => [p[0]!, p[1]!] as V2);
}
/** A self-motion of the chain: joints swing along null(J) while the tip stays put. */
function selfMove(pts: readonly V2[], s: number): V2[] {
  const { L, q } = chainOf(pts), N = nullSpace(planarJacobian(L, q));
  if (!N[0]?.length) return [...pts];
  const dq = q.map((_, k) => s * N[k]![0]!);
  return chainTo(pts, last(pts), dq);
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
  generate: (r) => { const s = r.pick([-1, -1, 1]), d = r.pick([0.8, 1.2, 1.6, 2.0]); return { r: r.pick([1.2, 1.6]), d, s }; },
  scene: (i) => {
    const c = rollC(i);
    return scene2([-3.4, -3.6, 5.6, 3.6],
      block(-3.0, -3.3, 0, 3.3), seg([0, -3.3], [0, 3.3], 'given', 2.5), txt([-1.5, 2.9], 'object', 14, 'fixed'),
      circ(c, i.r, 'given', { width: 2.5 }),
      ...Array.from({ length: 24 }, (_, k) => { const a = (k * PI) / 12; return seg(addP(c, mulP(u2(a), i.r * 0.9)), addP(c, mulP(u2(a), i.r)), 'fixed', 1.2); }),
      { k: 'arm', pts: [c, [c[0] + 2.6, c[1] + 1.4], [c[0] + 3.4, c[1] + 3.2]], role: 'given', width: 5, base: false } as El2,
      pt([0, 0], 'given', 7, 'contact'), arr([0.0, 0], [0.0, i.s * i.d], 'accent', 3), pt([0, i.s * i.d], 'accent', 6),
      txt([-1.0, (i.s * i.d) / 2], `d = ${n(i.d)}`, 14, 'accent'), txt([c[0], c[1] - 0.45], `r = ${n(i.r)}`, 13, 'fixed'),
      txt([3.9, -2.6], 'roll, no slip', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'point', start: [rollC(i)[0] + i.r + 1.4, -2.0], snap: 0.05 }),
  truth: (i) => { const c = rollC(i), a = rollTruthAng(i); return [cl(c[0] + i.r * Math.cos(a)), cl(c[1] + i.r * Math.sin(a))]; },
  tolerance: 0.25,
  live: (i, p) => {
    const c = rollC(i), a = Math.atan2(p[1] - c[1], p[0] - c[0]), a1 = a < 0 ? a + 2 * PI : a;
    return [arcEl(c, i.r + 0.12, Math.min(PI, a1), Math.max(PI, a1), 'pred'), txt(addP(c, mulP(u2(a1), i.r + 0.9)), `arc ${n(i.r * Math.abs(a1 - PI), 1)}`, 13, 'pred')];
  },
  reveal: (i) => {
    const c = rollC(i), a = rollTruthAng(i), c1: V2 = [i.r, i.s * i.d], turn = (i.s * i.d) / i.r;
    return [truthPoint(addP(c, mulP(u2(a), i.r))), truthText(addP(c, mulP(u2(a), i.r - 0.5)), 'touches', 13), arcEl(c, i.r + 0.12, Math.min(PI, a), Math.max(PI, a), 'truth'),
      circ(c1, i.r, 'truth', { dash: true, width: 2 }), pt(c1, 'truth', 5), pt([0, i.s * i.d], 'truth', 7),
      seg(addP(c1, mulP(u2(PI), i.r * 0.75)), addP(c1, mulP(u2(PI), i.r)), 'truth', 3),
      ...Array.from({ length: 24 }, (_, k) => { const b = (k * PI) / 12 + turn; return seg(addP(c1, mulP(u2(b), i.r * 0.9)), addP(c1, mulP(u2(b), i.r)), 'truth', 1); }),
      txt([c[0] + i.r + 1.1, -0.35 * i.s], 'θ₀, x₀', 13, 'fixed'), txt([c1[0] + i.r + 1.1, c1[1] + 0.35 * i.s], 'θ_f, x₀', 13, 'truth')];
  },
  hints: (i) => {
    const c = rollC(i), a = rollTruthAng(i);
    return [
      [ring([0, 0], 0.4)],
      [nudge(addP(c, mulP(u2(PI - i.s * 0.25), i.r + 0.35)), addP(c, mulP(u2(PI - i.s * 0.75), i.r + 0.35)), i.s < 0 ? 'down' : 'up')],
      [...curl(c, i.r + 0.3, PI, PI - (i.s * 0.4) / i.r, 'hint'), note(addP(c, mulP(u2(PI + i.s * 0.25), i.r + 0.75)), 'this arc: 0.4', 13)],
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
  reveal: (i) => {
    const F = kcFingers(i);
    return [...F.flatMap((pts) => (pts.length - 1 > tipRank(pts) ? [selfMove(pts, 0.8), selfMove(pts, -0.8)].map((g): El2 => ({ k: 'arm', pts: g, role: 'truth', width: 3, dash: true, base: false } as El2)) : [])),
      ...F.filter((pts) => pts.length - 1 > tipRank(pts)).map((pts) => truthText(addP(pts[1]!, [pts[0]![0] < 0 ? -1.2 : 1.2, 0]), 'K swings', 13)),
      truthText([0, -2.3], `${F.map((pts) => `${pts.length - 1} − ${tipRank(pts)}`).join(' + ')} = ${F.reduce((s, pts) => s + (pts.length - 1) - tipRank(pts), 0)}`, 20)];
  },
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
  reveal: ({ u1, j }) => {
    const F = DF_F(), off: V2 = [0.35, 0.3];
    const ghosts = u1 === 0 ? [selfMove(F[j]!, 0.5), selfMove(F[j]!, -0.5)] : F.map((pts) => chainTo(pts, addP(last(pts), off)));
    return [...(u1 === 0 ? [] : [poly(OBJ_SQ(off, 0).map((p) => addP(off, mulP(subP(p, off), 1.2))), 'truth', 2, { closed: true, dash: true })]),
      ...ghosts.map((g): El2 => ({ k: 'arm', pts: g, role: 'truth', width: 3, dash: true } as El2)),
      truthText([4.0, 3.2], u1 === 0 ? 'one finger only' : 'all follow', 20)];
  },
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
type LjK = 'ok' | 'freq' | 'drift' | 'amp';
type LjI = { k: 1 | 2; a: number; b: number; opts: LjK[]; answer: number };
const ljCurve = (i: { k: number; a: number; b: number }, kind: LjK): V2[] => Array.from({ length: 61 }, (_, s) => {
  const t = (2 * PI * s) / 60, kk = kind === 'freq' ? 3 - i.k : i.k;
  return [(kind === 'amp' ? 0.5 : 1) * i.a * (1 - Math.cos(t)) + (kind === 'drift' ? 0.22 * t : 0), (i.b / kk) * Math.sin(kk * t)] as V2;
});
/** A (z₁, z₂) card with ticks at z₁ = 2a and z₂ = ±b/k. */
const ljCard = (i: LjI, o: LjK): Scene2 => {
  const x2 = 2 * i.a, yb = i.b / i.k;
  return scene2([-0.6, -2.2, 4.8, 2.2], seg([-0.4, 0], [4.6, 0], 'fixed', 1), seg([0, -2.0], [0, 2.0], 'fixed', 1),
    seg([x2, -0.12], [x2, 0.12], 'fixed', 2), txt([x2, -0.4], n(x2), 12, 'fixed'),
    seg([-0.12, yb], [0.12, yb], 'fixed', 2), seg([-0.12, -yb], [0.12, -yb], 'fixed', 2), txt([-0.38, yb], n(yb), 11, 'fixed'),
    poly(ljCurve(i, o), 'given', 2.5), pt([0, 0], 'accent', 6));
};
P.push(defineProbe<LjI, number>({
  id: 'nonholonomic.finger-two-chained/finger-contact-curve', concept: 'nonholonomic.finger-two-chained', pattern: 'pick-picture',
  prompt: 'Which curve does the finger contact trace?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<LjK>(r, 'ok', ['freq', 'drift', 'amp']); return { k: r.pick([1, 2] as const), a: r.pick([1.2, 1.5]), b: r.pick([1.2, 1.5]), opts: options, answer }; },
  scene: (i) => scene2([-6.6, -3.4, 6.6, 3.6],
    ...([0, 1] as const).flatMap((row): El2[] => {
      const y0 = 2.0 - row * 2.6;
      return [seg([-5.6, y0], [-0.4, y0], 'fixed', 1.2), txt([-6.0, y0], `v${sb(row + 1)}`, 15, 'fixed'),
        { k: 'param', f: (s) => [-5.6 + 5.0 * s, y0 + 0.8 * (row === 0 ? Math.sin(2 * PI * s) : Math.cos(2 * PI * i.k * s))], from: 0, to: 1, role: 'accent', width: 2.5 },
        txt([-3.1, y0 + 1.15], row === 0 ? `${n(i.a)} sin t` : `${n(i.b)} cos ${i.k === 1 ? '' : '2'}t`, 14, 'accent')];
    }),
    txt([-3.0, -2.6], 't: 0 → 2π', 14, 'fixed'),
    txt([3.4, 2.6], 'ż₁ = v₁, ż₂ = v₂', 18), txt([3.4, 1.8], '(z₁, z₂) = (u_f, v_f)', 16), txt([3.4, 0.9], 'finger contact', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => ljCard(i, o)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [poly(ljCurve(i, 'ok').map((p) => addP(mulP(p, 0.6), [2.4, -2.0])), 'truth', 2.5), truthText([4.8, -1.0], 'closed loop', 16),
    truthText([3.4, -3.0], `z₁ = ${n(i.a)}(1 − cos t)`, 14)],
  hints: (i) => [
    [box([-3.0, 0.7], 5.6, 4.4)],
    [note([3.4, -0.2], 'zero-mean inputs', 15)],
    [note([3.4, -0.9], 'z back at t = 2π', 15), note([3.4, -1.6], i.k === 1 ? 'v₂: one wave' : 'v₂: two waves', 15)],
    [note([3.4, -2.3], `z₁(π) = 2·${n(i.a)} = ${n(2 * i.a)}`, 14)],
  ],
  misconceptions: optMis<LjI>(4, (i, k) => [note([0, -3.1], i.opts[k] === 'freq' ? 'count the v₂ waves' : i.opts[k] === 'amp' ? '∫ a sin = a(1 − cos t)' : 'sinusoids integrate back')]),
}));

// the full two-chain model: the finger contact comes back, the object contact (and ψ) may not
type OdK = 'uf' | 'vf' | 'uo' | 'vo' | 'psi';
type OdI = { a: number; b: number; f1: 'sin' | 'cos'; k1: 1 | 2; f2: 'sin' | 'cos'; k2: 1 | 2 };
const OD_CASES: Omit<OdI, 'a' | 'b'>[] = [{ f1: 'sin', k1: 1, f2: 'cos', k2: 2 }, { f1: 'sin', k1: 1, f2: 'cos', k2: 1 }, { f1: 'cos', k1: 2, f2: 'sin', k2: 1 }, { f1: 'cos', k1: 1, f2: 'sin', k2: 1 }, { f1: 'cos', k1: 2, f2: 'cos', k2: 1 }, { f1: 'cos', k1: 1, f2: 'cos', k2: 2 }];
const odV = (f: 'sin' | 'cos', k: number, A: number) => (t: number) => A * (f === 'sin' ? Math.sin(k * t) : Math.cos(k * t));
/** z over t ∈ [0, 2π]: ż₁ = v₁, ż₂ = v₂, ż₃ = z₁v₂, ż₄ = z₃v₂, ż₅ = z₃v₁. */
function odRun(i: OdI, N = 400): number[][] {
  const v1 = odV(i.f1, i.k1, i.a), v2 = odV(i.f2, i.k2, i.b), h = (2 * PI) / N; let z = [0, 0, 0, 0, 0]; const out = [z];
  for (let s = 0; s < N; s++) { z = rk4((t, y) => { const a = v1(t), b = v2(t); return [a, b, y[0]! * b, y[2]! * b, y[2]! * a]; }, s * h, z, h); out.push(z); }
  return out;
}
const OD_NAMES: OdK[] = ['uf', 'vf', 'uo', 'vo', 'psi'];
const OD_LBL: Record<OdK, [string, string]> = { uf: ['u_f', 'finger'], vf: ['v_f', 'finger'], uo: ['u_o', 'object'], vo: ['v_o', 'object'], psi: ['ψ', 'contact angle'] };
/** (u_f, v_f, u_o, v_o, ψ) = (z₁, z₂, z₄ + z₁, z₅ − z₂, −z₃). */
const odQ = (z: readonly number[]) => [z[0]!, z[1]!, z[3]! + z[0]!, z[4]! - z[1]!, -z[2]!];
const odEnd = (i: OdI) => odQ(last(odRun(i)));
P.push(defineProbe<OdI, number[]>({
  id: 'nonholonomic.finger-two-chained/object-drift', concept: 'nonholonomic.finger-two-chained', pattern: 'pick-picture',
  prompt: 'Pick every coordinate that ends displaced.', difficulty: 4,
  generate: (r) => ({ ...r.pick(OD_CASES), a: r.pick([0.6, 0.8]), b: r.pick([0.6, 0.8]) }),
  scene: (i) => scene2([-6.6, -4.0, 6.6, 4.1],
    ...([0, 1] as const).flatMap((row): El2[] => {
      const y0 = 2.4 - row * 2.2, f = row === 0 ? i.f1 : i.f2, k = row === 0 ? i.k1 : i.k2, A = row === 0 ? i.a : i.b;
      return [seg([-5.6, y0], [-1.0, y0], 'fixed', 1.2), txt([-6.0, y0], `v${sb(row + 1)}`, 15, 'fixed'),
        { k: 'param', f: (s) => [-5.6 + 4.6 * s, y0 + 0.7 * odV(f, k, 1)(2 * PI * s)], from: 0, to: 1, role: 'accent', width: 2.5 },
        txt([-3.3, y0 + 0.95], `${n(A)} ${f} ${k === 1 ? '' : '2'}t`, 14, 'accent')];
    }),
    txt([-3.3, -0.9], 't: 0 → 2π', 13, 'fixed'),
    txt([3.0, 3.2], 'ż₁ = v₁, ż₂ = v₂', 15), txt([3.0, 2.55], 'ż₃ = z₁v₂', 15), txt([3.0, 1.9], 'ż₄ = z₃v₂, ż₅ = z₃v₁', 15),
    txt([3.0, 1.0], 'u_f = z₁, v_f = z₂', 14, 'fixed'), txt([3.0, 0.4], 'u_o = z₄ + z₁', 14, 'fixed'), txt([3.0, -0.2], 'v_o = z₅ − z₂', 14, 'fixed'), txt([3.0, -0.8], 'ψ = −z₃', 14, 'fixed')),
  widget: () => ({ k: 'pick', options: OD_NAMES.map((k) => textCard(OD_LBL[k][0], 26, 'given', OD_LBL[k][1])) }),
  truth: (i) => odEnd(i).map((v, k) => (Math.abs(v) > 0.02 ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => {
    const Z = odRun(i).filter((_, k) => k % 8 === 0).map(odQ), e = odEnd(i), O: V2 = [-4.8, -2.9], S = 1.2;
    return [seg([O[0] - 0.8, O[1]], [O[0] + 1.6, O[1]], 'fixed', 1), seg([O[0], O[1] - 0.8], [O[0], O[1] + 1.4], 'fixed', 1), txt([O[0] + 1.9, O[1]], 'u', 12, 'fixed'), txt([O[0], O[1] + 1.6], 'v', 12, 'fixed'),
      poly(Z.map((q) => addP(O, mulP([q[0]!, q[1]!], S))), 'accent', 2), poly(Z.map((q) => addP(O, mulP([q[2]!, q[3]!], S))), 'truth', 2.5),
      pt(addP(O, mulP([e[2]!, e[3]!], S)), 'truth', 6), truthText([O[0] + 3.6, O[1] + 0.6], 'object contact', 12), txt([O[0] + 3.6, O[1]], 'finger contact', 12, 'accent'),
      truthText([3.0, -1.7], `Δu_o = ${n(e[2]!)}, Δv_o = ${n(e[3]!)}`, 13), truthText([3.0, -2.3], `Δψ = ${n(e[4]!)}`, 13)];
  },
  hints: (i) => {
    const Z = odRun(i), z3 = Z.map((z) => z[2]!), M = Math.max(0.05, ...z3.map(Math.abs));
    const prod = (j: 0 | 1) => Z.map((z, k) => z[2]! * odV(j === 0 ? i.f1 : i.f2, j === 0 ? i.k1 : i.k2, j === 0 ? i.a : i.b)((2 * PI * k) / (Z.length - 1)));
    const pr = (j: 0 | 1, y0: number): El2[] => { const P1 = prod(j), Mp = Math.max(0.05, ...P1.map(Math.abs)); return [seg([0.6, y0], [5.4, y0], 'fixed', 1), poly(P1.map((v, k): V2 => [0.6 + (4.8 * k) / (P1.length - 1), y0 + (0.4 * v) / Mp]), 'hint', 2, { closed: false, fill: true, opacity: 0.35 })]; };
    return [
      [box([-3.3, 1.3], 5.0, 3.6)],
      [note([3.0, -1.5], 'z₁, z₂: zero mean', 13)],
      [poly(z3.map((v, k): V2 => [-5.6 + (4.6 * k) / (z3.length - 1), -2.7 + (0.6 * v) / M]), 'hint', 2.5), seg([-5.6, -2.7], [-1.0, -2.7], 'fixed', 1), note([-6.1, -2.7], 'z₃', 13), note([-3.3, -3.45], 'z₃ end = −Δψ', 12)],
      [...pr(1, -2.4), note([6.0, -2.4], 'z₃v₂', 12), ...pr(0, -3.3), note([6.0, -3.3], 'z₃v₁', 12), note([3.0, -1.95], 'net area moves u_o, v_o', 12)],
    ];
  },
  misconceptions: [
    { test: (p) => p.includes(0) || p.includes(1), hint: () => [note([0, -3.4], 'u_f, v_f return to start')] },
    { test: (p, i) => { const e = odEnd(i); return Math.abs(e[4]!) > 0.02 && !p.includes(4); }, hint: () => [note([0, -3.4], 'the (z₁, z₂) loop has area')] },
    { test: (p, i) => { const e = odEnd(i); return Math.abs(e[4]!) < 0.02 && p.includes(4); }, hint: () => [note([0, -3.4], 'figure eight: areas cancel')] },
    { test: (p, i) => { const e = odEnd(i); return !p.includes(2) && !p.includes(3) && (Math.abs(e[2]!) > 0.02 || Math.abs(e[3]!) > 0.02); }, hint: () => [note([0, -3.4], 'the object contact drifts')] },
  ],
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

// z = (q₁, q₂, −q₅, q₃ − q₁, q₄ + q₂): where does the object contact (u_o, v_o) = (q₃, q₄) end up?
type OcI = { q3: number; q4: number; dz: number[] }; // dz = (Δz₁, Δz₂, Δz₄, Δz₅)
const ocTruth = ({ q3, q4, dz }: OcI): V2 => [cl(q3 + dz[2]! + dz[0]!), cl(q4 + dz[3]! - dz[1]!)];
const OC_M: V2 = [7.4, 2.4], OC_BX = (k: number) => 5.0 + k * 1.15, OC_BY = -2.3;
P.push(defineProbe<OcI, V2>({
  id: 'nonholonomic.finger-two-chained/object-contact-shift', concept: 'nonholonomic.finger-two-chained', pattern: 'place-point',
  prompt: 'Where is the object contact now?', difficulty: 3,
  generate: (r) => {
    const open = r() < 0.33, q3 = r.pick([-1, -0.5, 0, 0.5, 1]), q4 = r.pick([-1, -0.5, 0, 0.5, 1]);
    for (;;) {
      const dz = [open ? r.pick([-0.5, 0, 0.5]) : 0, open ? r.pick([-0.5, 0, 0.5]) : 0, r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([-1, -0.5, 0, 0.5, 1])];
      if ((dz[2] !== 0 || dz[3] !== 0) && (!open || dz[0] !== 0 || dz[1] !== 0)) return { q3, q4, dz };
    }
  },
  scene: ({ q3, q4, dz }) => {
    const open = dz[0] !== 0 || dz[1] !== 0;
    return scene2([-3.2, -3.6, 9.8, 3.8],
      rect(-2.8, -2.8, 2.8, 2.8, 'given', true, 1.5, 0.08),
      ...[-2, -1, 1, 2].flatMap((x): El2[] => [seg([x, -2.8], [x, 2.8], 'fixed', 0.7, true), seg([-2.8, x], [2.8, x], 'fixed', 0.7, true)]),
      arr([-2.9, 0], [3.0, 0], 'fixed', 1.4), arr([0, -2.9], [0, 3.1], 'fixed', 1.4), txt([3.0, -0.35], 'u_o', 14, 'fixed'), txt([0.4, 3.3], 'v_o', 14, 'fixed'),
      txt([-1.6, 3.3], 'object face', 13, 'fixed'), pt([q3, q4], 'accent', 7, 'start'),
      { k: 'param', f: (t) => addP(OC_M, [0.7 * (1 - Math.cos(2 * PI * t)) - 0.7 + 0.9 * dz[0]! * t, 0.5 * Math.sin(2 * PI * t) + 0.9 * dz[1]! * t]), from: 0, to: 1, role: 'accent', width: 2.2 } as El2,
      pt(addP(OC_M, [-0.7, 0]), 'fixed', 5), txt([OC_M[0], OC_M[1] + 0.95], open ? 'finger: open' : 'finger: closed', 13, 'accent'), txt([OC_M[0] - 2.3, OC_M[1]], '(z₁, z₂)', 13, 'fixed'),
      txt([4.6, 0.9], 'z₄ = q₃ − q₁', 15), txt([4.6, 0.25], 'z₅ = q₄ + q₂', 15), txt([8.0, 0.9], 'q₁, q₂: finger', 12, 'fixed'), txt([8.0, 0.25], 'q₃, q₄: object', 12, 'fixed'),
      seg([4.5, OC_BY], [9.6, OC_BY], 'fixed', 1.2),
      ...['Δz₁', 'Δz₂', 'Δz₄', 'Δz₅'].flatMap((nm, k): El2[] => [dz[k] === 0 ? seg([OC_BX(k) - 0.35, OC_BY], [OC_BX(k) + 0.35, OC_BY], 'accent', 4) : rect(OC_BX(k) - 0.35, OC_BY, OC_BX(k) + 0.35, OC_BY + dz[k]!, 'accent', true, 1.5, 0.6),
        txt([OC_BX(k), OC_BY - 0.35 + (dz[k]! < 0 ? dz[k]! : 0)], nm, 13), txt([OC_BX(k), OC_BY + Math.max(0, dz[k]!) + 0.3], n(dz[k]!), 12, 'accent')]));
  },
  widget: () => ({ k: 'point', start: [2.25, -2.25], snap: 0.25 }),
  truth: ocTruth,
  reveal: (i) => { const t = ocTruth(i); return [truthArrow([i.q3, i.q4], t), truthPoint(t, `(${n(t[0])}, ${n(t[1])})`)]; },
  hints: ({ q3, q4, dz }) => [
    [box([OC_BX(2.5), OC_BY + 0.2], 2.6, 2.6)],
    [ring(addP(OC_M, [-0.7, 0]), 0.4), note([OC_M[0], OC_M[1] - 0.85], dz[0] === 0 && dz[1] === 0 ? 'q₁, q₂ return' : 'q₁, q₂ moved', 13)],
    [box([4.6, 0.58], 3.0, 1.3)],
    [note([6.4, -0.3], 'Δq₃ = Δz₄ + Δz₁', 13), note([6.4, -0.8], 'Δq₄ = Δz₅ − Δz₂', 13), mark([q3, q4])],
  ],
  misconceptions: [
    { test: (p, { q3, q4 }) => Math.hypot(p[0] - q3, p[1] - q4) < 0.1, hint: () => [note([4.6, -3.3], 'the object contact drifts', 13)] },
    { test: (p, i) => (i.dz[0] !== 0 || i.dz[1] !== 0) && Math.hypot(p[0] - i.q3 - i.dz[2]!, p[1] - i.q4 - i.dz[3]!) < 0.1, hint: () => [note([4.6, -3.3], 'q₁, q₂ moved too', 13)] },
    { test: (p, i) => i.dz[1] !== 0 && Math.abs(p[1] - i.q4 - i.dz[3]! - i.dz[1]!) < 0.1, hint: () => [note([4.6, -3.3], 'z₅ = q₄ + q₂: subtract', 13)] },
    { test: (p, i) => i.dz[2] !== i.dz[3] && Math.hypot(p[0] - i.q3 - i.dz[3]!, p[1] - i.q4 - i.dz[2]!) < 0.1, hint: () => [note([4.6, -3.3], 'z₄ moves u_o', 13)] },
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

type RadI = { u: number; dv: number; R: number; dist: boolean };
const radD1 = ({ u, dv }: RadI) => cl(-Math.sin(u * DEG) * dv);
/** Same path in (u_f, v_f): same Δψ. Same distance rolled: the big ball covers only Δv_f / R. */
const radTruth = (i: RadI) => cl(i.dist ? radD1(i) / i.R : radD1(i));
P.push(defineProbe<RadI, number>({
  id: 'nonholonomic.contact-angle-rate/radius-drops-out', concept: 'nonholonomic.contact-angle-rate', pattern: 'set-value',
  prompt: 'How far does the bigger ball turn?', difficulty: 2,
  generate: (r) => ({ u: r.pick([30, 45, 60, -30]), dv: r.pick([60, 90, -90]), R: r.pick([2, 3]), dist: r() < 0.5 }),
  scene: (i) => {
    const d1 = radD1(i);
    return scene2([-6.6, -3.6, 6.6, 3.6],
      ...carScene(i, [-5.0, 1.4], 1.1), txt([-5.0, -0.2], 'radius 1', 14, 'fixed'),
      ...carScene({ u: i.u, dv: i.dist ? i.dv / i.R : i.dv }, [-1.4, -0.3], 1.1 * Math.min(i.R, 2.4)), txt([-1.4, -3.35], `radius ${i.R}`, 14, 'fixed'),
      txt([-5.0, 3.2], `u_f = ${n(i.u)}°, Δv_f = ${n(i.dv)}°`, 14, 'accent'),
      txt([-1.4, 3.2], i.dist ? 'same plate distance' : 'same u_f, Δv_f', 14, 'accent'),
      ...dial([3.0, 1.6], 1.0, PI / 2 + d1 * DEG, 'given', `Δψ = ${n(d1, 1)}°`), seg([3.0, 1.6], [3.0, 2.5], 'fixed', 1.5, true),
      ...dial([3.0, -1.6], 1.0, null, 'given', '?'), seg([3.0, -1.6], [3.0, -0.7], 'fixed', 1.5, true),
      txt([5.4, 1.6], 'ball 1', 13, 'fixed'), txt([5.4, -1.6], `ball ${i.R}×`, 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -120, max: 120, step: 1, start: -120, display: 'slider' }),
  tolerance: 4,
  truth: radTruth,
  live: (_i, p) => [arr([3.0, -1.6], addP([3.0, -1.6], mulP(u2(PI / 2 + p * DEG), 0.9)), 'pred', 3)],
  reveal: (i) => [arr([3.0, -1.6], addP([3.0, -1.6], mulP(u2(PI / 2 + radTruth(i) * DEG), 0.9)), 'truth', 3),
    truthText([5.0, -3.0], i.dist ? `Δψ ÷ ${i.R}` : 'same Δψ', 18), ...(i.dist ? [truthText([-1.4, 2.6], `Δv_f = ${n(i.dv / i.R, 1)}°`, 14)] : [])],
  hints: (i) => [
    [box([-1.4, 3.2], 3.4, 0.6)],
    [note([5.0, 3.1], 'ψ̇ = −sin u_f v̇_f', 14)],
    [note([5.0, 0.0], 'no ρ in it', 15)],
    [note([5.0, -0.6], i.dist ? 'arc = R·cos u·Δv' : 'same u_f, v_f', 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.R * radD1(i)) < 4, hint: () => [note([0, -3.3], 'the radius drops out')] },
    { test: (p, i) => !i.dist && Math.abs(p - radD1(i) / i.R) < 4, hint: () => [note([0, -3.3], 'angles do not shrink')] },
    { test: (p, i) => i.dist && Math.abs(p - radD1(i)) < 4, hint: () => [note([0, -3.3], 'same distance, smaller Δv_f')] },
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
  // A cap loop's first arrowhead sits at the back of the ball; a second one goes on the visible front.
  const k2 = Math.floor(L.length * 0.08);
  return [poly(P2, role, 0, { closed: true, fill: true, opacity: 0.15 }), ...sphCurve(L.map(([u, v]) => sph(u, v)), c, R, role, 3), { k: 'arrow', from: P2[k]!, to: P2[k + 2]!, role, width: 3.5 },
    ...(i.cap ? [{ k: 'arrow', from: P2[k2]!, to: P2[k2 + 2]!, role, width: 3.5 } as El2] : [])];
};
const GB_C: V2 = [-2.6, -0.2], GB_R = 2.7;
/** The loop's legs with their own −sin u·Δv (degrees), label anchors on the ball. */
function gbLegs(i: GbI): { at: V2; txt: string; val: number }[] {
  const lab = (u: number, v: number, dy: number): V2 => addP(proj(sph(u, v), GB_C, GB_R), [0, dy]);
  const D = (x: number) => n(x / DEG, 0);
  if (i.cap) { const dv = i.dir * 2 * PI; return [{ at: lab(i.u1, V0, -0.45), txt: `−sin ${D(i.u1)}°·(${i.dir > 0 ? '+' : '−'}360°)`, val: -Math.sin(i.u1) * dv }]; }
  const s1 = i.dir * i.dv, s2 = -i.dir * i.dv;
  return [
    { at: lab(i.u1, V0, -0.45), txt: `−sin ${D(i.u1)}°·(${s1 > 0 ? '+' : '−'}${D(i.dv)}°)`, val: -Math.sin(i.u1) * s1 },
    { at: lab(i.u2, V0, 0.45), txt: `−sin ${D(i.u2)}°·(${s2 > 0 ? '+' : '−'}${D(i.dv)}°)`, val: -Math.sin(i.u2) * s2 },
  ];
}
P.push(defineProbe<GbI, number>({
  id: 'nonholonomic.gauss-bonnet-phase/loop-twist', concept: 'nonholonomic.gauss-bonnet-phase', pattern: 'set-angle',
  prompt: 'Turn the contact frame by the loop’s twist.', difficulty: 4,
  generate: (r) => {
    const cap = r() < 0.5, dir = r.sign();
    if (cap) return { cap, u1: r.pick([45, 60, 75]) * DEG, u2: PI / 2, dv: 2 * PI, dir };
    const [u1, u2] = r.pick([[0, 30], [0, 45], [30, 60], [15, 50]]); return { cap, u1: u1! * DEG, u2: u2! * DEG, dv: r.pick([60, 90, 120]) * DEG, dir };
  },
  scene: (i) => {
    const vA = i.cap ? V0 - 0.35 : V0 - i.dv / 2, uA = i.u1;
    return scene2([-6.4, -3.4, 6.4, 3.4],
      ...ballEls(GB_C, GB_R), ...gbBall(i, GB_C, GB_R),
      ballArrow(GB_C, GB_R, uA, vA, tE(uA, vA), 0.45, 'given', '+v'),
      txt([-2.6, 3.1], i.cap ? `cap above ${n(i.u1 / DEG)}°` : `${n(i.u1 / DEG)}°–${n(i.u2 / DEG)}°, ${n(i.dv / DEG)}° wide`, 15, 'accent'),
      circ([3.6, -0.2], 1.9, 'fixed', { width: 1.5 }), arr([3.6, -0.2], [5.3, -0.2], 'fixed', 2.5), txt([3.6, 2.2], 'contact frame', 14, 'fixed'),
      txt([3.6, -2.7], 'ψ̇ = −sin u v̇', 15), txt([3.6, -3.2], 'up = north', 12, 'fixed'));
  },
  widget: () => ({ k: 'angle', center: [3.6, -0.2], start: 0, radius: 1.7 }),
  truth: (i) => cl(wrap(gbDpsi(i))),
  reveal: (i) => [arr([3.6, -0.2], addP([3.6, -0.2], mulP(u2(wrap(gbDpsi(i))), 1.7)), 'truth', 3), truthText([3.6, 2.9], `Δψ = ${n(wrap(gbDpsi(i)) / DEG, 0)}°`, 18),
    truthText([-4.6, -3.1], wrap(gbDpsi(i)) > 0 ? 'Ω on left: +area' : 'Ω on right: −area', 14),
    ...gbLegs(i).map((L) => truthText(addP(L.at, [0, L.at[1] > proj(sph(i.u1, V0), GB_C, GB_R)[1] ? 0.4 : -0.4]), `${L.val >= 0 ? '+' : '−'}${n(Math.abs(L.val) / DEG, 0)}°`, 12))],
  hints: (i) => {
    const d = wrap(gbDpsi(i)), legs = gbLegs(i), sum = legs.reduce((s2, L) => s2 + L.val, 0);
    return [
      [ring([-2.6, i.cap ? 2.1 : 0.6], 0.9)],
      [note([0.9, -3.0], d > 0 ? 'region on left: +' : 'region on right: −', 14), ...curl([3.6, -0.2], 0.8, 0, Math.sign(d) * 0.9, 'hint')],
      [...legs.map((L) => note(L.at, L.txt, 12)), note([-5.2, -2.9], 'N–S legs: 0', 12)],
      [note([0.9, 2.5], i.cap ? `2π(1 − sin ${n(i.u1 / DEG)}°)` : `(sin u₂ − sin u₁)Δv`, 13), note([0.9, 1.9], `|area| = ${n(gbArea(i))} = ${n(gbArea(i) / DEG, 0)}°`, 13),
        ...(i.cap ? [note([0.9, 1.3], `${n(sum / DEG, 0)}° ≡ ${n(wrap(sum) / DEG, 0)}°`, 13)] : [])],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(wrap(p + gbDpsi(i))) < 10 * DEG, hint: () => [note([0, -3.2], 'loop direction sets the sign')] },
    { test: (p) => Math.abs(wrap(p)) < 5 * DEG, hint: () => [note([0, -3.2], 'a closed loop still twists')] },
  ],
}));

// the inverse use: pick the loop width that produces a wanted twist
type SzI = { u1: number; u2: number; want: number };
const szDv = ({ u1, u2, want }: SzI) => want / (Math.sin(u2 * DEG) - Math.sin(u1 * DEG)); // degrees, signed (+: east first)
const szLoop = (i: SzI, dv: number): GbI => ({ cap: false, u1: i.u1 * DEG, u2: i.u2 * DEG, dv: Math.max(Math.abs(dv), 1) * DEG, dir: dv < 0 ? -1 : 1 });
P.push(defineProbe<SzI, number>({
  id: 'nonholonomic.gauss-bonnet-phase/size-the-loop', concept: 'nonholonomic.gauss-bonnet-phase', pattern: 'set-value',
  prompt: 'How wide must the loop be?', difficulty: 4,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const [u1, u2] = r.pick([[0, 30], [0, 45], [30, 60], [15, 50], [0, 60]] as [number, number][]), want = r.pick([-60, -45, -30, -20, 20, 30, 45]);
      const dv = szDv({ u1, u2, want }); if (Math.abs(dv) >= 40 && Math.abs(dv) <= 170) return { u1, u2, want };
    }
    return { u1: 0, u2: 30, want: 45 };
  },
  scene: (i) => scene2([-6.4, -3.4, 6.4, 3.4],
    ...ballEls(GB_C, GB_R),
    ...sphCurve(Array.from({ length: 49 }, (_, k) => sph(i.u1 * DEG, (2 * PI * k) / 48)), GB_C, GB_R, 'accent', 1.5, false),
    ...sphCurve(Array.from({ length: 49 }, (_, k) => sph(i.u2 * DEG, (2 * PI * k) / 48)), GB_C, GB_R, 'accent', 1.5, false),
    ballArrow(GB_C, GB_R, 0, V0 - 0.6, tE(0, V0 - 0.6), 0.45, 'given', '+v'),
    txt([-2.6, 3.1], `band ${i.u1}°–${i.u2}°`, 15, 'accent'),
    ...dial([3.6, 0.6], 1.6, i.want * DEG, 'accent'), txt([3.6, 2.6], `goal Δψ = ${n(i.want)}°`, 15, 'accent'),
    txt([3.6, -1.9], 'ψ̇ = −sin u v̇', 14), txt([3.6, -2.5], '+ width: east first', 12, 'fixed'), txt([3.6, -3.0], '− width: west first', 12, 'fixed')),
  widget: () => ({ k: 'value', min: -180, max: 180, step: 1, start: 0, display: 'slider' }),
  tolerance: 4,
  truth: (i) => cl(szDv(i)),
  live: (i, p) => {
    const g = szLoop(i, p), d = Math.abs(p) < 1 ? 0 : wrap(gbDpsi(g));
    return [...(Math.abs(p) < 1 ? [] : gbBall(g, GB_C, GB_R, 'pred')), arr([3.6, 0.6], addP([3.6, 0.6], mulP(u2(d), 1.4)), 'pred', 2.5), txt([5.6, -0.9], `${n(d / DEG, 0)}°`, 13, 'pred')];
  },
  reveal: (i) => {
    const dv = szDv(i);
    return [...gbBall(szLoop(i, dv), GB_C, GB_R, 'truth'), truthText([-2.6, -3.05], `width ${n(dv, 0)}°`, 16)];
  },
  hints: (i) => {
    const k = Math.sin(i.u2 * DEG) - Math.sin(i.u1 * DEG);
    return [
      [box([3.6, 2.6], 3.6, 0.6), ring([-2.6, 0.6], 1.0)],
      [note([0.9, 2.9], '|Δψ| = area', 13)],
      [note([0.9, 2.3], 'area = (sin u₂ − sin u₁)Δv', 12), note([0.9, 1.7], i.want > 0 ? 'Δψ > 0: east first' : 'Δψ < 0: west first', 12)],
      [note([0.9, 1.1], `sin u₂ − sin u₁ = ${n(k)}`, 12)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + szDv(i)) < 6, hint: () => [note([0, -3.3], 'direction sets the sign')] },
    { test: (p, i) => Math.abs(Math.abs(p) - Math.abs(i.want)) < 4, hint: () => [note([0, -3.3], 'width × (sin u₂ − sin u₁)')] },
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
type SatI = { th1: number; a2: number; b2: number; rev: boolean };
const satEls = (c: V2, a: number, role: Role = 'given'): El2[] => {
  const R = (p: V2): V2 => addP(c, [p[0] * Math.cos(a) - p[1] * Math.sin(a), p[0] * Math.sin(a) + p[1] * Math.cos(a)]);
  const sq = (pts: V2[]) => poly(pts.map(R), role, 2, { closed: true });
  return [sq([[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]]), sq([[0.5, -0.18], [1.4, -0.18], [1.4, 0.18], [0.5, 0.18]]), sq([[-0.5, -0.18], [-1.4, -0.18], [-1.4, 0.18], [-0.5, 0.18]])];
};
/** Square loop with one arrowhead on its top edge (ccw: pointing left). */
const satLoop = (x0: number, y0: number, w: number, h: number, ccw: boolean, role: Role): El2[] => [
  poly([[x0, y0], [x0 + w, y0], [x0 + w, y0 + h], [x0, y0 + h]], role, 2.5, { closed: true }),
  arr([x0 + w / 2 + (ccw ? 0.3 : -0.3), y0 + h], [x0 + w / 2 + (ccw ? -0.3 : 0.3), y0 + h], role, 3),
  arr([x0 + w / 2 + (ccw ? -0.3 : 0.3), y0], [x0 + w / 2 + (ccw ? 0.3 : -0.3), y0], role, 3)];
const satTruth = ({ th1, a2, b2, rev }: SatI) => cl((rev ? -1 : 1) * th1 * a2 * b2);
P.push(defineProbe<SatI, number>({
  id: 'nonholonomic.geometric-phase-applications/bigger-loop', concept: 'nonholonomic.geometric-phase-applications', pattern: 'set-value',
  prompt: 'How far does loop B turn the satellite?', difficulty: 2,
  generate: (r) => { const rev = r() < 0.35; for (let k = 0; k < 40; k++) { const th1 = r.pick([6, 8, 10, 12]), a2 = r.pick([1, 1.5, 2]), b2 = r.pick([1, 1.5, 2]); if (a2 * b2 !== 1 && th1 * a2 * b2 <= 48) return { th1, a2, b2, rev }; } return { th1: 8, a2: 2, b2: 1.5, rev }; },
  scene: ({ th1, a2, b2, rev }) => scene2([-6.6, -3.4, 6.6, 3.6],
    arr([-6.2, -2.6], [-1.2, -2.6], 'fixed', 1.4), arr([-6.2, -2.6], [-6.2, 2.0], 'fixed', 1.4), txt([-1.2, -2.95], 'rotor 1', 12, 'fixed'), txt([-6.2, 2.3], 'rotor 2', 12, 'fixed'),
    ...satLoop(-5.8, -2.2, 1, 1, true, 'accent'), txt([-5.3, -0.9], 'A', 15, 'accent'),
    ...satLoop(-4.2, -2.2, a2 * 1.2, b2 * 1.2, !rev, 'given'), txt([-4.2 + a2 * 0.6, -2.2 + b2 * 1.2 + 0.35], 'B', 15),
    txt([-5.3, -2.6 - 0.35], '1 × 1', 12, 'accent'), txt([-4.2 + a2 * 0.6, -2.95], `${n(a2)} × ${n(b2)}`, 12),
    ...satEls([1.6, 1.6], th1 * DEG, 'accent'), txt([1.6, 3.1], `A: +${th1}°`, 16, 'accent'),
    ...satEls([4.6, -1.0], 0, 'fixed'), txt([4.6, 0.6], 'B: ?', 16), txt([3.0, -3.0], 'small loops', 13, 'fixed')),
  widget: () => ({ k: 'value', min: -60, max: 60, step: 1, start: 0, display: 'slider' }),
  tolerance: 1.5,
  truth: satTruth,
  live: (_i, p) => satEls([4.6, -1.0], p * DEG, 'pred'),
  reveal: (i) => [...satEls([4.6, -1.0], satTruth(i) * DEG, 'truth'), truthText([4.6, -2.6], `${n(satTruth(i))}°`, 18)],
  hints: ({ a2, b2, rev }) => [
    [ring([-4.2 + a2 * 0.6, -2.2 + b2 * 0.6], 0.5 + 0.4 * Math.max(a2, b2))],
    [note([1.3, -0.9], 'turn ∝ signed area', 14), note([-2.2, 2.4], rev ? 'B: reversed' : 'B: same way', 13)],
    [note([1.3, -1.6], 'area A = 1', 14)],
    [note([1.3, -2.3], `area B = ${rev ? '−' : ''}${n(a2 * b2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.rev && Math.abs(p + satTruth(i)) < 1.5, hint: () => [note([0, -3.2], 'reversed loop, opposite turn')] },
    { test: (p, { th1 }) => Math.abs(Math.abs(p) - th1) < 1.5, hint: () => [note([0, -3.2], 'bigger loop, more turn')] },
    { test: (p, { th1, a2, b2 }) => Math.abs(Math.abs(p) - th1 * (a2 + b2) / 2) < 1.5 && Math.abs((a2 + b2) / 2 - a2 * b2) > 0.2, hint: () => [note([0, -3.2], 'area, not perimeter')] },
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
type NilModel = { eqs: string[]; g: VF[]; cons?: string }; // cons: a quantity the inputs can never change (when the brackets never fill)
const NIL_MODELS: NilModel[] = [
  { eqs: ['q̇₃ = q₁u₂'], g: [vf([0, 1, []]), vf([1, 1, []], [2, 1, [1]])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₁²u₂'], g: [vf([0, 1, []]), vf([1, 1, []], [2, 1, [1]], [3, 1, [2]])] },
  { eqs: ['q̇₃ = q₂u₁', 'q̇₄ = q₃u₁'], g: [vf([0, 1, []], [2, 1, [0, 1]], [3, 1, [0, 0, 1]]), vf([1, 1, []])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₂u₁'], g: [vf([0, 1, []], [3, 1, [0, 1]]), vf([1, 1, []], [2, 1, [1]])], cons: 'q₃ + q₄ − q₁q₂ fixed' },
  { eqs: ['q̇₃ = q₂u₁', 'q̇₄ = q₃u₁', 'q̇₅ = q₄u₁'], g: [vf([0, 1, []], [2, 1, [0, 1]], [3, 1, [0, 0, 1]], [4, 1, [0, 0, 0, 1]]), vf([1, 1, []])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₁²u₂', 'q̇₅ = q₁³u₂'], g: [vf([0, 1, []]), vf([1, 1, []], [2, 1, [1]], [3, 1, [2]], [4, 1, [3]])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₃u₁'], g: [vf([0, 1, []], [3, 1, [0, 0, 1]]), vf([1, 1, []], [2, 1, [1]])] },
  { eqs: ['q̇₃ = q₁u₂ − q₂u₁', 'q̇₄ = q₁²u₂', 'q̇₅ = q₂²u₁'], g: [vf([0, 1, []], [2, -1, [0, 1]], [4, 1, [0, 2]]), vf([1, 1, []], [2, 1, [1]], [3, 1, [2]])] },
  { eqs: ['q̇₃ = q₁u₂', 'q̇₄ = q₁u₁'], g: [vf([0, 1, []], [3, 1, [1]]), vf([1, 1, []], [2, 1, [1]])], cons: 'q₄ − q₁²/2 fixed' },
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

// added q̇₅ terms as polynomial fields; a term that feeds q₅ back into itself never runs out of brackets
type AddT = [number, number, number[]];
const ADD_POLY: { s: string; terms: AddT[] }[] = [
  { s: 'q₂²u₁', terms: [[0, 1, [0, 2]]] }, { s: 'q₄u₁', terms: [[0, 1, [0, 0, 0, 1]]] }, { s: 'q₁q₂u₂', terms: [[1, 1, [1, 1]]] }, { s: 'q₃u₁', terms: [[0, 1, [0, 0, 1]]] },
  { s: 'q₅u₁ + q₁u₂', terms: [[0, 1, [0, 0, 0, 0, 1]], [1, 1, [1]]] }, { s: 'q₅u₁ + u₂', terms: [[0, 1, [0, 0, 0, 0, 1]], [1, 1, []]] }, { s: 'q₅u₂ + q₁u₁', terms: [[1, 1, [0, 0, 0, 0, 1]], [0, 1, [1]]] },
];
const ADD_OK = ADD_POLY.map(({ terms }) => { const g = NIL_MODELS[1]!.g.map((f) => f.map((p) => new Map(p))); for (const [inp, c, e] of terms) g[inp]![4] = pAdd(g[inp]![4]!, mono(c, E(...e))); return vanishLength(g) < 99; });
const ADD_NO = ['sin(q₁)u₂', 'e^(q₂)u₁', 'cos(q₂)u₁', 'e^(q₁)u₂'];
type AddI = { cards: { s: string; ok: boolean; poly: boolean; self: boolean }[] };
P.push(defineProbe<AddI, number[]>({
  id: 'nonholonomic.nilpotent-test/keeps-nilpotent', concept: 'nonholonomic.nilpotent-test', pattern: 'pick-picture',
  prompt: 'Pick every added equation that stays nilpotent.', difficulty: 3,
  generate: (r) => {
    const poly = ADD_POLY.map((c, k) => ({ s: c.s, ok: ADD_OK[k]!, poly: true, self: c.s.includes('q₅') }));
    const yes = r.shuffle(poly.filter((c) => c.ok)), selfNo = r.shuffle(poly.filter((c) => !c.ok));
    const ny = r.int(1, 2), nSelf = r.int(1, Math.min(2, 4 - ny));
    const no = [...selfNo.slice(0, nSelf), ...r.shuffle(ADD_NO.map((s) => ({ s, ok: false, poly: false, self: false }))).slice(0, 4 - ny - nSelf)];
    return { cards: r.shuffle([...yes.slice(0, ny), ...no]) };
  },
  scene: () => scene2([-6.4, -3.2, 6.4, 3.4],
    txt([0, 2.8], 'q̇₁ = u₁, q̇₂ = u₂', 18), txt([0, 2.0], 'q̇₃ = q₁u₂, q̇₄ = q₁²u₂', 18),
    txt([0, 0.9], 'nilpotent of order 3', 15, 'fixed'), txt([0, -0.4], 'add q̇₅ = ?', 22, 'accent')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(`q̇₅ = ${c.s}`, c.s.length > 8 ? 17 : 20)) }),
  truth: ({ cards }) => cards.map((c, k) => (c.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.5], 'earlier q’s only', 18), truthText([0, -2.3], 'degree drops', 16)],
  hints: () => {
    const nd = (x: number, s2: string): El2[] => [circ([x, -1.6], 0.32, 'hint', { width: 2 }), note([x, -1.6], s2, 13)];
    return [
      [box([0, 2.0], 5.6, 0.7)],
      [note([0, -1.0], 'brackets differentiate', 15)],
      [...nd(-4.6, 'q₁'), ...nd(-3.2, 'q₃'), ...nd(-1.8, 'q₄'), nudge([-4.25, -1.6], [-3.55, -1.6]), nudge([-4.4, -1.85], [-2.05, -1.85]), note([1.6, -1.6], 'feeds later q only', 13)],
      [note([0, -2.4], 'q₅ feeding q̇₅: never stops', 13), note([0, -2.95], '∂ sin = cos, ∂ cos = −sin', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => !cards[k]!.ok && cards[k]!.self), hint: () => [note([0, -3.0], 'q₅ feeds itself: never stops')] },
    { test: (p, { cards }) => p.some((k) => !cards[k]!.ok), hint: () => [note([0, -3.0], 'sin and e^(q) never vanish')] },
    { test: (p, { cards }) => cards.some((c, k) => c.ok && !p.includes(k)), hint: () => [note([0, -3.0], 'polynomial terms run out')] },
  ],
}));

// do the brackets (at q = 0) fill every direction, and by which length?
const SPAN_TREES: Tree[] = [1, 2, [1, 2], [1, [1, 2]], [2, [1, 2]], [1, [1, [1, 2]]], [2, [1, [1, 2]]], [2, [2, [1, 2]]]];
const SPAN_HEAD = ['g₁', 'g₂', 'B₃', 'B₄', 'B₅', 'B₆', 'B₇', 'B₈'];
const at0 = (f: VF): number[] => f.map((p) => p.get('0,0,0,0,0') ?? 0);
const spanCols = (m: number): number[][] => { const M = NIL_MODELS[m]!, nq = 2 + M.eqs.length; return SPAN_TREES.map((t) => at0(evalTree(t, M.g)).slice(0, nq)); };
/** Shortest bracket length whose columns span R^n at q = 0 (99: never). */
const spanLen = (m: number): number => {
  const cols = spanCols(m), nq = cols[0]!.length;
  for (const L of [2, 3, 4]) { const use = cols.filter((_, k) => tLen(SPAN_TREES[k]!) <= L); const J = Array.from({ length: nq }, (_, i) => use.map((c) => c[i]!)); if (rank(J, 1e-9) === nq) return L; }
  return 99;
};
const SPAN_OPTS = [2, 3, 4, 99];
const spX = (k: number) => 0.4 + k * 0.75, spY = (i: number) => 1.4 - i * 0.62;
P.push(defineProbe<NlI, number>({
  id: 'nonholonomic.nilpotent-test/spans-all', concept: 'nonholonomic.nilpotent-test', pattern: 'pick-picture',
  prompt: 'By which length do brackets span everything?', difficulty: 4,
  generate: (r) => ({ m: r.int(0, NIL_MODELS.length - 1) }),
  scene: ({ m }) => {
    const M = NIL_MODELS[m]!, cols = spanCols(m), nq = cols[0]!.length;
    return scene2([-6.6, -3.6, 6.6, 3.6],
      txt([-4.2, 3.0], 'q̇₁ = u₁, q̇₂ = u₂', 16), ...M.eqs.map((e, k) => txt([-4.2, 2.3 - k * 0.65], e, 16, 'accent')),
      txt([-4.2, -0.4], `g₁ = ${vfStr(M.g[0]!)}`, 12), txt([-4.2, -1.0], `g₂ = ${vfStr(M.g[1]!)}`, 12),
      txt([-4.2, -2.0], 'columns at q = 0', 13, 'fixed'),
      ...SPAN_HEAD.map((h, k) => txt([spX(k), 2.15], h, 13, k < 2 ? 'accent' : 'given')),
      ...[1, 2, 3, 4].map((L) => txt([L === 1 ? (spX(0) + spX(1)) / 2 : L === 2 ? spX(2) : L === 3 ? (spX(3) + spX(4)) / 2 : spX(6), 2.75], `len ${L}`, 11, 'fixed')),
      ...Array.from({ length: nq }, (_, i) => txt([-0.3, spY(i)], `∂${sb(i + 1)}`, 13, 'fixed')),
      ...cols.flatMap((c, k) => c.map((v, i) => (k < 2 && v !== 0 ? rect(spX(k) - 0.28, spY(i) - 0.24, spX(k) + 0.28, spY(i) + 0.24, 'accent', true, 1, 0.55) : rect(spX(k) - 0.28, spY(i) - 0.24, spX(k) + 0.28, spY(i) + 0.24, 'fixed', false, 0.8)))),
      ...SPAN_HEAD.slice(2).map((_, k) => txt([spX(k + 2), spY(nq - 1) - 0.6], '?', 14, 'fixed')));
  },
  widget: () => ({ k: 'choice', options: SPAN_OPTS.map((L) => textCard(L === 99 ? 'never fills' : `length ≤ ${L}`, 22)) }),
  truth: ({ m }) => SPAN_OPTS.indexOf(spanLen(m)),
  reveal: ({ m }) => {
    const cols = spanCols(m);
    return [...cols.flatMap((c, k) => c.flatMap((v, i) => (k >= 2 && v !== 0 ? [rect(spX(k) - 0.28, spY(i) - 0.24, spX(k) + 0.28, spY(i) + 0.24, 'truth', true, 1, 0.55)] : []))),
      truthText([3.0, -2.9], spanLen(m) === 99 ? 'a row stays empty' : `full by length ${spanLen(m)}`, 16)];
  },
  hints: ({ m }) => {
    const cols = spanCols(m), nq = cols[0]!.length, b = cols[2]!;
    return [
      [box([spX(3.5), spY((nq - 1) / 2)], 6.2, nq * 0.62 + 0.2)],
      [note([4.4, -2.3], `need ${nq} directions`, 14)],
      b.flatMap((v, i) => (v !== 0 ? [rect(spX(2) - 0.28, spY(i) - 0.24, spX(2) + 0.28, spY(i) + 0.24, 'hint', true, 1, 0.55)] : [])).concat([note([spX(2), spY(nq - 1) - 1.1], '[g₁, g₂]', 12)]),
      [note([-4.2, -2.7], spanLen(m) === 99 ? (NIL_MODELS[m]!.cons ?? 'a row stays 0') : 'ad_{g₁} climbs on', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => spanLen(m) === 99 && p !== 3, hint: () => [note([0, -3.3], 'one direction never fills')] },
    { test: (p, { m }) => spanLen(m) !== 99 && p === 3, hint: () => [note([0, -3.3], 'deeper brackets fill it')] },
    { test: (p, { m }) => spanLen(m) !== 99 && p !== 3 && SPAN_OPTS[p]! < spanLen(m), hint: () => [note([0, -3.3], 'a row is still empty')] },
  ],
}));

// ═════════════════════════ nonholonomic.optimal-input-higher-derivatives ═════════════════════════
type UddI = { u: V2; w: number };
P.push(defineProbe<UddI, V2>({
  id: 'nonholonomic.optimal-input-higher-derivatives/input-acceleration', concept: 'nonholonomic.optimal-input-higher-derivatives', pattern: 'place-vector',
  prompt: 'Draw ü at the tip of u.', difficulty: 3,
  generate: (r) => {
    // u̇ is drawn at its true length, so u + u̇ must stay on the grid
    for (let k = 0; k < 60; k++) { const u: V2 = [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 0, 1, 2])], w = r.pick([0.5, 0.5, 1, 1.5, 1.5]); const L = Math.hypot(u[0], u[1]); if (L <= 2.3 && L >= 1 && L * Math.hypot(1, w) <= 3.2) return { u, w }; }
    return { u: [2, 0], w: 1 };
  },
  scene: ({ u, w }) => {
    const ud: V2 = [-w * u[1], w * u[0]], L = Math.hypot(u[0], u[1]);
    return scene2([-6.6, -3.6, 4.4, 3.6],
      ...[-3, -2, -1, 1, 2, 3].flatMap((x): El2[] => [seg([x, -3.3], [x, 3.3], 'fixed', 0.6, true), seg([-3.3, x], [3.3, x], 'fixed', 0.6, true)]),
      arr([-3.4, 0], [3.5, 0], 'fixed', 1.4), arr([0, -3.4], [0, 3.5], 'fixed', 1.4), txt([3.6, -0.3], 'u₁', 13, 'fixed'), txt([0.3, 3.5], 'u₂', 13, 'fixed'),
      circ([0, 0], L, 'fixed', { dash: true, width: 1.2 }),
      arr([0, 0], u, 'given', 3, 'u'), arr(u, addP(u, ud), 'accent', 2.5, 'u̇'),
      txt([-5.0, 3.0], 'u̇ = Ωu', 18), txt([-5.0, 2.2], `Ω = [0 −w; w 0]`, 14), txt([-5.0, 1.4], `w = ${n(w)}`, 18, 'accent'),
      txt([-5.0, 0.2], 'Brockett system', 13, 'fixed'), txt([-5.0, -0.4], '[gᵢ, [gⱼ, gₖ]] = 0', 13, 'fixed'), txt([-5.0, -1.0], 'w stays constant', 13, 'fixed'));
  },
  widget: ({ u }) => ({ k: 'vector', from: u, start: addP(u, [0.5, 0.5]), snap: 0.25 }),
  tolerance: 0.3,
  truth: ({ u, w }) => [cl(u[0] - w * w * u[0]), cl(u[1] - w * w * u[1])],
  reveal: ({ u, w }) => { const ud: V2 = [-w * u[1], w * u[0]], a0 = Math.atan2(ud[1], ud[0]);
    return [truthArrow(u, [u[0] - w * w * u[0], u[1] - w * w * u[1]], 'ü = −w²u'), ...curl(u, 0.7, a0, a0 + PI / 2, 'truth', 2), seg(u, addP(u, mulP(ud, 1)), 'truth', 1.5, true)]; },
  hints: ({ u, w }) => {
    const ud: V2 = [-w * u[1], w * u[0]], L = Math.hypot(u[0], u[1]);
    return [
      [ring(addP(u, mulP(ud, 0.5)), 0.45)],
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

// Engel's system: the double bracket [g₁, [g₁, g₂]] = 2∂₄ makes Ω₁₂ = pᵀ[g₁, g₂] = 2(p₃ + p₄q₁) change, so ü gains a sideways part
type EuI = { p3: number; p4: number; q1: number; u: V2 };
const euW = ({ p3, p4, q1 }: EuI) => 2 * (p3 + p4 * q1);
const euJ = (v: V2): V2 => [v[1], -v[0]]; // u̇₁ = Ω₁₂u₂, u̇₂ = −Ω₁₂u₁
const euParts = (i: EuI): { inward: V2; side: V2 } => { const W = euW(i), Wd = 2 * i.p4 * i.u[0]; return { inward: mulP(i.u, -W * W), side: mulP(euJ(i.u), Wd) }; };
const euUdd = (i: EuI): V2 => { const { inward, side } = euParts(i); return [cl(inward[0] + side[0]), cl(inward[1] + side[1])]; };
P.push(defineProbe<EuI, V2>({
  id: 'nonholonomic.optimal-input-higher-derivatives/engel-udd', concept: 'nonholonomic.optimal-input-higher-derivatives', pattern: 'place-vector',
  prompt: 'Draw ü at the tip of u.', difficulty: 4,
  generate: (r) => {
    for (let k = 0; k < 200; k++) {
      const i: EuI = { p3: r.pick([-0.5, -0.25, 0.25, 0.5]), p4: r.pick([-0.5, -0.25, 0.25, 0.5]), q1: r.pick([-1, 0, 1]), u: [r.pick([-1, 1, 2, -2]), r.pick([-1, 0, 1])] as V2 };
      const W = euW(i), { side } = euParts(i), a = euUdd(i), tip = addP(i.u, a), ud = mulP(euJ(i.u), W);
      if (W !== 0 && Math.abs(W) <= 1.5 && Math.hypot(...side) >= 0.5 && Math.max(Math.abs(tip[0]), Math.abs(tip[1])) <= 3 && Math.max(Math.abs(i.u[0] + ud[0]), Math.abs(i.u[1] + ud[1])) <= 3.2 && Math.hypot(...a) >= 0.75) return i;
    }
    return { p3: 0.5, p4: 0.5, q1: 0, u: [1, 1] };
  },
  scene: (i) => {
    const W = euW(i), ud = mulP(euJ(i.u), W);
    return scene2([-7.4, -3.6, 4.0, 3.6],
      ...[-3, -2, -1, 1, 2, 3].flatMap((x): El2[] => [seg([x, -3.3], [x, 3.3], 'fixed', 0.6, true), seg([-3.3, x], [3.3, x], 'fixed', 0.6, true)]),
      arr([-3.4, 0], [3.5, 0], 'fixed', 1.4), arr([0, -3.4], [0, 3.5], 'fixed', 1.4), txt([3.65, -0.3], 'u₁', 13, 'fixed'), txt([0.3, 3.5], 'u₂', 13, 'fixed'),
      arr([0, 0], i.u, 'given', 3, 'u'), arr(i.u, addP(i.u, ud), 'accent', 2.5, 'u̇'),
      txt([-5.6, 3.2], 'q̇₃ = q₁u₂ − q₂u₁', 13), txt([-5.6, 2.6], 'q̇₄ = q₁²u₂', 13),
      txt([-5.6, 1.9], '[g₁, g₂] = 2∂₃ + 2q₁∂₄', 12), txt([-5.6, 1.3], '[g₁, [g₁, g₂]] = 2∂₄', 12), txt([-5.6, 0.7], '[g₂, [g₁, g₂]] = 0', 12),
      txt([-5.6, -0.1], `p₃ = ${n(i.p3)}, p₄ = ${n(i.p4)}`, 14, 'accent'), txt([-5.6, -0.7], `q₁ = ${n(i.q1)}`, 14, 'accent'),
      txt([-5.6, -1.4], 'u̇₁ = Ω₁₂u₂', 13), txt([-5.6, -1.95], 'u̇₂ = −Ω₁₂u₁', 13), txt([-5.6, -2.6], `Ω₁₂ = pᵀ[g₁, g₂] = ${n(W)}`, 12));
  },
  widget: ({ u }) => ({ k: 'vector', from: u, start: addP(u, [0.5, -1.25]), snap: 0.25 }),
  tolerance: 0.3,
  truth: (i) => addP(i.u, euUdd(i)),
  reveal: (i) => { const { inward, side } = euParts(i); return [seg(i.u, addP(i.u, inward), 'truth', 1.5, true), seg(addP(i.u, inward), addP(i.u, euUdd(i)), 'truth', 1.5, true), truthArrow(i.u, addP(i.u, euUdd(i)), 'ü')]; },
  hints: (i) => {
    const { inward, side } = euParts(i);
    return [
      [box([-5.6, 1.3], 3.4, 0.55)],
      [arr(i.u, addP(i.u, inward), 'hint', 2.5, '−Ω₁₂²u'), note([-5.6, -3.2], 'Ω₁₂ turns u̇ again', 12)],
      [note([1.5, -3.2], `Ω̇₁₂ = 2p₄u₁ = ${n(2 * i.p4 * i.u[0])}`, 12)],
      [arr(i.u, addP(i.u, side), 'hint', 2.5, 'Ω̇₁₂·(u₂, −u₁)')],
    ];
  },
  misconceptions: [
    { test: (pp, i) => { const { inward } = euParts(i); return Math.hypot(pp[0] - i.u[0] - inward[0], pp[1] - i.u[1] - inward[1]) < 0.3; }, hint: () => [note([1.5, -3.2], 'q₁ moves, so Ω moves')] },
    { test: (pp, i) => { const ud = mulP(euJ(i.u), euW(i)); return Math.hypot(pp[0] - i.u[0] - ud[0], pp[1] - i.u[1] - ud[1]) < 0.3; }, hint: () => [note([1.5, -3.2], 'that is u̇, not ü')] },
    { test: (pp, i) => { const { inward, side } = euParts(i); return Math.hypot(pp[0] - i.u[0] - inward[0] + side[0], pp[1] - i.u[1] - inward[1] + side[1]) < 0.3; }, hint: () => [note([1.5, -3.2], 'Ω̇₁₂ = 2p₄u₁: check sign')] },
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

// a non-zero double bracket: w = pᵀ[g₁, g₂] = p₃ + q₁p₄ changes at ẇ = p₄u₁ (q̇₃ = q₁u₂, q̇₄ = ½q₁²u₂)
type RtI = { p4: number; ang: number; w0: number };
const rtSign = ({ p4, ang }: RtI) => Math.sign(p4 * Math.cos(ang * DEG));
const RT_CARDS = [0.7, 0, -0.7];
const rtCard = (w0: number, kap: number): Scene2 => scene2([-0.5, -0.6, 3.0, 3.2],
  arr([0, 0], [2.8, 0], 'fixed', 1.2), arr([0, 0], [0, 3.0], 'fixed', 1.2), txt([2.75, -0.3], 't', 12, 'fixed'), txt([-0.3, 2.9], 'θ', 13, 'fixed'),
  { k: 'param', f: (t) => [t, Math.max(0, w0 * t + 0.5 * kap * t * t)], from: 0, to: 2.2, role: 'given', width: 2.8 } as El2,
  seg([0, 0], [1.4, 1.4 * w0], 'fixed', 1, true));
const RT_U: V2 = [3.6, -0.8];
P.push(defineProbe<RtI, number>({
  id: 'nonholonomic.optimal-input-higher-derivatives/rate-changes', concept: 'nonholonomic.optimal-input-higher-derivatives', pattern: 'pick-picture',
  prompt: 'How does the turning of u change?', difficulty: 4,
  generate: (r) => ({ p4: r.pick([-1, 0, 1]), ang: r.pick([-60, -30, 0, 30, 60, 120, 150, 180, 210, 240]), w0: r.pick([1, 1.2]) }),
  scene: ({ p4, ang, w0 }) => {
    const u: V2 = mulP(u2(ang * DEG), 1.5);
    return scene2([-6.6, -3.6, 6.6, 3.6],
      txt([-3.9, 3.1], 'q̇₃ = q₁u₂, q̇₄ = ½q₁²u₂', 15), txt([-3.9, 2.3], '[g₁, g₂] = ∂₃ + q₁∂₄', 14), txt([-3.9, 1.6], '[g₁, [g₁, g₂]] = ∂₄', 14), txt([-3.9, 0.9], '[g₂, [g₁, g₂]] = 0', 14),
      txt([-3.9, -0.2], 'u̇ = Ωu, w = pᵀ[g₁, g₂]', 14), txt([-3.9, -1.0], 'p₃, p₄ constant', 13, 'fixed'),
      txt([-3.9, -2.1], `p₄ = ${n(p4)}`, 22, 'accent'), txt([-3.9, -2.9], `w(0) = ${n(w0)} > 0`, 15, 'accent'),
      seg([RT_U[0] - 2.4, RT_U[1]], [RT_U[0] + 2.4, RT_U[1]], 'fixed', 1), seg([RT_U[0], RT_U[1] - 2.4], [RT_U[0], RT_U[1] + 2.4], 'fixed', 1),
      txt([RT_U[0] + 2.55, RT_U[1] - 0.3], 'u₁', 13, 'fixed'), txt([RT_U[0] + 0.3, RT_U[1] + 2.5], 'u₂', 13, 'fixed'),
      arr(RT_U, addP(RT_U, u), 'given', 3, 'u(0)'), ...curl(RT_U, 0.7, ang * DEG + 0.3, ang * DEG + 1.6, 'accent', 2.2),
      circ(RT_U, 1.5, 'fixed', { dash: true, width: 1 }), txt([RT_U[0], 2.4], 'θ: angle of u', 13, 'fixed'));
  },
  widget: ({ w0 }) => ({ k: 'choice', options: RT_CARDS.map((k) => rtCard(w0, k)) }),
  truth: (i) => [0, 1, 2][1 - rtSign(i)]!,
  reveal: (i) => [truthText([RT_U[0], 3.1], rtSign(i) > 0 ? 'w grows: faster' : rtSign(i) < 0 ? 'w shrinks: slower' : 'w stays: steady', 16)],
  hints: ({ p4, ang }) => [
    [box([-3.9, -0.2], 5.0, 0.6)],
    [note([-0.6, -1.0], 'w = p₃ + q₁p₄', 13)],
    [note([-0.6, -1.6], 'q̇₁ = u₁', 13), ring(addP(RT_U, [1.5 * Math.cos(ang * DEG), 0]), 0.35)],
    [note([-0.6, -2.2], `ẇ = p₄u₁ = ${n(p4)}·u₁`, 13), note([-0.6, -2.8], Math.cos(ang * DEG) > 0 ? 'u₁ > 0 now' : 'u₁ < 0 now', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p === 1 && i.p4 !== 0, hint: () => [note([0.6, -3.35], '[g₁, [g₁, g₂]] ≠ 0 here')] },
    { test: (p, i) => p !== 1 && i.p4 === 0, hint: () => [note([0.6, -3.35], 'p₄ = 0: w stays')] },
    { test: (p, i) => p !== 1 && i.p4 !== 0, hint: () => [note([0.6, -3.35], 'sign of p₄u₁ decides')] },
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
    txt([0, 2.8], 'u̇ = Ω(q, p)u + (pᵀ[gᵢ, f])ᵢ', 20), txt([0, 2.0], 'Ω skew: Ωᵀ = −Ω', 15, 'fixed'),
    txt([0, 0.6], cs === 'drift' ? 'q̇ = f + g₁u₁ + g₂u₂' : 'q̇ = g₁u₁ + g₂u₂', 20, 'accent'),
    txt([0, -0.3], cs === 'drift' ? '[gᵢ, f] ≠ 0' : cs === 'nodrift' ? 'f = 0, [g₁, g₂] ≠ 0' : 'f = 0, [g₁, g₂] = 0', 18, 'accent'),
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
const EX_O: V2 = [3.2, -0.2], EX_S: V2 = [-3.6, -0.2];
const exDot = (p: V2, b: V2) => p[0] * b[0] + p[1] * b[1];
/** The extra term (pᵀ[g₁, f], pᵀ[g₂, f]) = −(pᵀ[f, g₁], pᵀ[f, g₂]); the arrows show [f, gᵢ]. */
const exTerm = ({ p, b1, b2 }: ExI): V2 => [cl(-exDot(p, b1)), cl(-exDot(p, b2))];
/** Foot of the perpendicular from b onto the line through p (state-space panel). */
const exFoot = (p: V2, b: V2): V2 => mulP(p, exDot(p, b) / exDot(p, p));
P.push(defineProbe<ExI, V2>({
  id: 'nonholonomic.optimal-inputs-with-drift/extra-term', concept: 'nonholonomic.optimal-inputs-with-drift', pattern: 'place-vector',
  prompt: 'Draw the drift’s extra term in u̇.', difficulty: 3,
  generate: (r) => {
    const comm = r() < 0.3, p = r.pick([[1, 0], [0, 1], [1, 1], [-1, 1]] as V2[]);
    for (let k = 0; k < 40; k++) {
      const b1: V2 = comm ? [0, 0] : [r.int(-2, 2), r.int(-2, 2)], b2: V2 = comm ? [0, 0] : [r.int(-2, 2), r.int(-2, 2)];
      const d1 = exDot(p, b1), d2 = exDot(p, b2);
      if (comm || (Math.abs(d1) <= 2.5 && Math.abs(d2) <= 2.5 && (d1 !== 0 || d2 !== 0) && d1 !== d2 && d1 !== -d2)) return { p, b1, b2, comm };
    }
    return { p: [1, 0], b1: [1, 1], b2: [-2, 0], comm: false };
  },
  scene: ({ p, b1, b2, comm }) => {
    const O = EX_S;
    return scene2([-6.6, -3.4, 6.6, 3.6],
      ...[-2, -1, 1, 2].flatMap((v): El2[] => [seg([O[0] + v, -2.6], [O[0] + v, 2.2], 'fixed', 0.6, true), seg([O[0] - 2.5, O[1] + v], [O[0] + 2.5, O[1] + v], 'fixed', 0.6, true)]),
      seg([-6.2, -0.2], [-1.0, -0.2], 'fixed', 1), seg([-3.6, -2.8], [-3.6, 2.6], 'fixed', 1), txt([-3.6, 3.1], 'state space', 13, 'fixed'),
      arr(O, addP(O, p), 'accent', 3, 'p'),
      ...(comm ? [txt([-5.2, -2.4], '[f, g₁] = 0', 14), txt([-2.0, -2.4], '[f, g₂] = 0', 14)]
        : [arr(O, addP(O, b1), 'given', 2.5, '[f, g₁]'), arr(O, addP(O, b2), 'given', 2.5, '[f, g₂]')]),
      seg([0.4, -0.2], [6.0, -0.2], 'fixed', 1), seg([3.2, -3.0], [3.2, 2.6], 'fixed', 1), txt([6.1, -0.5], 'u̇₁', 13, 'fixed'), txt([3.5, 2.7], 'u̇₂', 13, 'fixed'),
      ...[-2, -1, 1, 2].flatMap((v): El2[] => [seg([EX_O[0] + v, EX_O[1] - 0.08], [EX_O[0] + v, EX_O[1] + 0.08], 'fixed', 1.2), seg([EX_O[0] - 0.08, EX_O[1] + v], [EX_O[0] + 0.08, EX_O[1] + v], 'fixed', 1.2)]),
      txt([3.2, 3.2], '(pᵀ[g₁, f], pᵀ[g₂, f])', 15));
  },
  widget: () => ({ k: 'vector', from: EX_O, start: addP(EX_O, [1, 0.5]), snap: 0.5 }),
  tolerance: 0.3,
  truth: (i) => addP(EX_O, exTerm(i)),
  reveal: (i) => i.comm ? [truthPoint(EX_O, 'zero')] : [truthArrow(EX_O, addP(EX_O, exTerm(i))), truthText([5.0, -2.7], `(${n(exTerm(i)[0])}, ${n(exTerm(i)[1])})`, 15)],
  hints: (i) => {
    const { p, b1, b2, comm } = i, O = EX_S, t = exTerm(i);
    const drop = (b: V2): El2[] => { const f = exFoot(p, b); return [seg(addP(O, b), addP(O, f), 'hint', 1.5, true), mark(addP(O, f)), note(addP(addP(O, f), [0.45, -0.3]), n(exDot(p, b)), 12)]; };
    return [
      [ring(addP(O, p), 0.35)],
      [note([-5.5, 3.1], comm ? 'brackets are zero' : 'dot p with each', 14)],
      comm ? [note([-5.5, 2.5], 'pᵀ0 = 0', 14)] : [...drop(b1), ...drop(b2), note([0.2, 2.5], '[gᵢ, f] = −[f, gᵢ]', 13)],
      comm ? [mark(EX_O, 'origin')] : [seg([EX_O[0] + t[0], -2.9], [EX_O[0] + t[0], 2.5], 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (pp, { comm }) => comm && Math.hypot(pp[0] - EX_O[0], pp[1] - EX_O[1]) > 0.3, hint: () => [note([0.2, 3.2], '[f, gᵢ] = 0: no extra term')] },
    { test: (pp, i) => { const t = exTerm(i); return Math.hypot(pp[0] - EX_O[0] + t[0], pp[1] - EX_O[1] + t[1]) < 0.3; }, hint: () => [note([0.2, 3.2], 'order flips the sign')] },
    { test: (pp, i) => { const t = exTerm(i); return Math.hypot(pp[0] - EX_O[0] - t[1], pp[1] - EX_O[1] - t[0]) < 0.3; }, hint: () => [note([0.2, 3.2], 'first entry uses g₁')] },
  ],
}));
