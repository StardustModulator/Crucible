// Nonholonomic motion planning, part 2: chained form (bracket lemma, controllability, the frequency
// ladder, the sinusoid steering algorithm and why it works, multi-chain systems), Fourier steering of
// near-chained systems (hopper flips, the car in near-chained coordinates, the parking manoeuvre and its
// Lissajous figures), conversion to chained form, optimal steering (Hamiltonian, uᵢ = −pᵀgᵢ, the skew
// rotation of optimal inputs, constant size, Engel's system and its pendulum-like inputs) and the Ritz
// approximation with a goal penalty.
// Pictures: given inputs / rates are violet (accent); the learner's guess is red; truths come from small
// numerics (RK4, Simpson, finite-difference Lie brackets) so they are right.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, note3,
  truthPoint, truthArrow, truthText, n, PI, DEG, scramble,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type ProbeDef, type Rng,
} from '../kit.ts';
import { rk4, clamp, det, rank, homog, rotZ, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box4 = readonly [number, number, number, number];
const D = DEG;
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const rotP = (a: V2, rad: number): V2 => { const c = Math.cos(rad), s = Math.sin(rad); return [c * a[0] - s * a[1], s * a[0] + c * a[1]]; };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2.5, dash = false, closed = false, fill = false): El2 => ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}), ...(closed ? { closed } : {}), ...(fill ? { fill } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', fill = false, dash = false, width?: number): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}), ...(width ? { width } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2, dash = false): El2 => poly(rectPts(x0, y0, x1, y1), role, width, dash, true, fill);
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 28): El2 => ({ k: 'matrix', at, rows, role, cell });
/** A matrix drawn in world units: entry (i, j) centred at (x0 + j·cw, y0 − i·ch); returns elements and a cell locator. */
function wmat(x0: number, y0: number, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cw = 0.7, ch = 0.55, size = 16): { els: El2[]; cell: (i: number, j: number) => V2; w: number; h: number; c: V2 } {
  const R = rows.length, C = rows[0]?.length ?? 1, xl = x0 - cw * 0.55, xr = x0 + (C - 1) * cw + cw * 0.55, yt = y0 + ch * 0.55, yb = y0 - (R - 1) * ch - ch * 0.55;
  const fmtE = (v: number | string) => (typeof v === 'number' ? n(v) : v);
  return {
    els: [
      poly([[xl + 0.12, yt], [xl, yt], [xl, yb], [xl + 0.12, yb]], role, 1.6), poly([[xr - 0.12, yt], [xr, yt], [xr, yb], [xr - 0.12, yb]], role, 1.6),
      ...rows.flatMap((r, i) => r.map((v, j) => txt([x0 + j * cw, y0 - i * ch], fmtE(v), role, size))),
    ],
    cell: (i, j) => [x0 + j * cw, y0 - i * ch], w: xr - xl, h: yt - yb, c: [(xl + xr) / 2, (yt + yb) / 2],
  };
}
const card = (view: Box4, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
/** A curved arrow on a circle about c from a0 to a1 (degrees), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string, width = 2.5): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role),
    { k: 'arrow', from: addP(c, mulP(u(back), r)), to: addP(c, mulP(u(a1), r)), role, width, ...(label ? { label } : {}) }];
};
/** A turn about c: counter-clockwise for w > 0. */
const spin = (c: V2, w: number, role: Role = 'accent', r = 0.5, label?: string): El2[] =>
  Math.abs(w) < 1e-9 ? [] : w > 0 ? curl(c, r, 20, 160, role, label) : curl(c, r, 160, 20, role, label);
const at = <T,>(order: readonly T[], kind: T) => order.indexOf(kind);
function perm<T>(r: Rng, xs: readonly T[]): T[] { return r.shuffle([...xs]); }
function memo<I, R>(fn: (i: I) => R): (i: I) => R {
  const m = new Map<string, R>();
  return (i) => { const k = JSON.stringify(i); let v = m.get(k); if (v === undefined) { if (m.size > 300) m.clear(); v = fn(i); m.set(k, v); } return v; };
}
const SUP = '⁰¹²³⁴⁵⁶⁷⁸⁹', SUB = '₀₁₂₃₄₅₆₇₈₉';
const sup = (k: number) => String(k).split('').map((c) => SUP[Number(c)]).join('');
const sub = (k: number) => String(k).split('').map((c) => SUB[Number(c)]).join('');
const fact = (k: number): number => (k <= 1 ? 1 : k * fact(k - 1));
const sgnS = (x: number) => (x > 0 ? '+' : x < 0 ? '−' : '0');
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
/** Simpson's rule on [a, b] with m (even) panels. */
function simpson(f: (x: number) => number, a: number, b: number, m = 200): number {
  const h = (b - a) / m; let s = f(a) + f(b);
  for (let k = 1; k < m; k++) s += (k % 2 ? 4 : 2) * f(a + k * h);
  return (s * h) / 3;
}
/** RK4 trajectory of ẋ = f(t, x) on [0, T]: N + 1 samples. */
function traj(f: (t: number, x: number[]) => number[], x0: number[], T = 1, N = 400): number[][] {
  const out = [x0.slice()]; let x = x0.slice();
  for (let k = 0; k < N; k++) { x = rk4(f, (k * T) / N, x, T / N); out.push(x); }
  return out;
}
const endOf = (f: (t: number, x: number[]) => number[], x0: number[], T = 1, N = 400) => traj(f, x0, T, N)[N]!;

// ── vector fields and numeric Lie brackets: [f, g] = (∂g/∂q) f − (∂f/∂q) g ──
type VF = (q: readonly number[]) => number[];
const dirD = (g: VF, q: readonly number[], v: readonly number[], h = 1e-3) => {
  const a = g(q.map((x, i) => x + h * v[i]!)), b = g(q.map((x, i) => x - h * v[i]!));
  return a.map((x, i) => (x - b[i]!) / (2 * h));
};
const lieBr = (f: VF, g: VF): VF => (q) => { const a = dirD(g, q, f(q)), b = dirD(f, q, g(q)); return a.map((x, i) => x - b[i]!); };
const adK = (f: VF, g: VF, k: number): VF => (k <= 0 ? g : lieBr(f, adK(f, g, k - 1)));
const rnd = (v: readonly number[], d = 4) => v.map((x) => (Math.abs(x) < 10 ** -d ? 0 : Number(x.toFixed(d))));
/** Chained form fields in ℝⁿ: g₁ = (1, 0, q₂, …, qₙ₋₁), g₂ = e₂. */
const chG1 = (nn: number): VF => (q) => [1, 0, ...Array.from({ length: nn - 2 }, (_, i) => q[i + 1]!)];
const chG2 = (nn: number): VF => () => Array.from({ length: nn }, (_, i) => (i === 1 ? 1 : 0));
/** Chained dynamics with inputs u₁(t), u₂(t). */
const chained = (nn: number, u1: (t: number) => number, u2: (t: number) => number) => (t: number, q: number[]) => {
  const a = u1(t), b = u2(t); const d = [a, b];
  for (let i = 2; i < nn; i++) d.push(q[i - 1]! * a);
  return d;
};

// ── time plots (for sketches): t ∈ [x0, x1] → X ∈ [ox, ox + W]; value v → Y ──
interface Plot { x0: number; x1: number; lo: number; hi: number; W: number; X: (t: number) => number; Y: (v: number) => number; P: (t: number, v: number) => V2 }
function mkPlot(x0: number, x1: number, lo: number, hi: number, H = 6, W = 10, ox = 0, oy = 0): Plot {
  const base = lo <= 0 && hi >= 0 ? 0 : lo, sy = H / (hi - lo);
  const X = (t: number) => ox + ((t - x0) / (x1 - x0)) * W, Y = (v: number) => oy + (v - base) * sy;
  return { x0, x1, lo, hi, W, X, Y, P: (t, v) => [X(t), Y(v)] };
}
function axesP(p: Plot, xl: string, yl: string, yt: readonly number[] = [], xt: readonly number[] = [], fx: (v: number) => string = n, fy: (v: number) => string = n): El2[] {
  const y0 = p.Y(p.lo <= 0 && p.hi >= 0 ? 0 : p.lo), ox = p.X(p.x0);
  return [
    arr([ox, y0], [ox + p.W + 0.5, y0], 'fixed', undefined, 1.8), arr([ox, p.Y(p.lo) - 0.15], [ox, p.Y(p.hi) + 0.45], 'fixed', undefined, 1.8),
    txt([ox + p.W + 0.55, y0 - 0.42], xl, 'fixed', 15), txt([ox + 0.05, p.Y(p.hi) + 0.75], yl, 'fixed', 15),
    ...xt.flatMap((t): El2[] => [seg([p.X(t), y0 - 0.1], [p.X(t), y0 + 0.1], 'fixed', 1.5), txt([p.X(t), y0 - 0.42], fx(t), 'fixed', 13)]),
    ...yt.flatMap((v): El2[] => [seg([ox - 0.1, p.Y(v)], [ox + 0.1, p.Y(v)], 'fixed', 1.5), txt([ox - 0.55, p.Y(v)], fy(v), 'fixed', 13)]),
  ];
}
function curveP(p: Plot, f: (t: number) => number, t0: number, t1: number, role: Role = 'given', width = 2.5, dash = false, N = 60): El2[] {
  const out: El2[] = []; let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, dash)); cur = []; };
  for (let k = 0; k <= N; k++) {
    const t = t0 + ((t1 - t0) * k) / N, v = f(t);
    if (Number.isFinite(v) && v >= p.lo - 1e-9 && v <= p.hi + 1e-9) cur.push(clP(p.P(t, v))); else flush();
  }
  flush();
  return out;
}
const skW = (p: Plot, N = 31) => ({ k: 'sketch' as const, from: p.X(p.x0), to: p.X(p.x1), samples: N, yMin: p.Y(p.lo), yMax: p.Y(p.hi) });
const skT = (p: Plot, f: (t: number) => number, N = 31) =>
  Array.from({ length: N }, (_, k) => cl(clamp(p.Y(f(p.x0 + ((p.x1 - p.x0) * k) / (N - 1))), p.Y(p.lo), p.Y(p.hi))));
/** Sketch sample k back in plot units. */
const skV = (p: Plot, ys: readonly number[], k: number) => ((ys[k]! - p.Y(p.lo)) / (p.Y(p.hi) - p.Y(p.lo))) * (p.hi - p.lo) + p.lo;
const skRms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
/** Shape-aware sketch judge: near the truth (RMS ≤ tol) AND wiggling like it (not a flat line through it). */
const skShape = <I,>(truth: (i: I) => number[], tol: number) => (p: number[], i: I) => {
  const t = truth(i), N = t.length, mt = t.reduce((s, x) => s + x, 0) / N, mp = p.reduce((s, x) => s + x, 0) / N;
  const st = Math.sqrt(t.reduce((s, x) => s + (x - mt) ** 2, 0) / N), sp = Math.sqrt(p.reduce((s, x) => s + (x - mp) ** 2, 0) / N);
  const corr = st < 1e-9 || sp < 1e-9 ? 0 : t.reduce((s, x, k) => s + (x - mt) * (p[k]! - mp), 0) / (N * st * sp);
  const rms = skRms(p, t);
  return { ok: rms <= tol && (st < 1e-6 || (sp >= 0.4 * st && corr >= 0.6)), err: rms };
};
/** A small wave glyph with m cycles across [x, x + w] (m = 0: a drift ramp); `cos` starts it at its peak. */
const waveGlyph = (x: number, y: number, w: number, h: number, m: number, role: Role = 'given', width = 2.2, cos = false): El2 =>
  poly(xsOf(0, 1, Math.max(24, 12 * m + 1)).map((s): V2 => [x + w * s, y + (m === 0 ? h * (2 * s - 1) * 0.9 : h * (cos ? Math.cos : Math.sin)(2 * PI * m * s))]), role, width);

// ── vehicles (top view). A pose is the rear-axle midpoint and heading. ──
interface Pz { x: number; y: number; t: number }
const wpt = (p: Pz, q: V2): V2 => addP([p.x, p.y], rotP(q, p.t));
const WHEEL: V2[] = rectPts(-0.24, -0.08, 0.24, 0.08);
const wheel = (p: Pz, q: V2, steer = 0, role: Role = 'given'): El2 => { const c = wpt(p, q); return { k: 'body', pose: { t: p.t + steer, x: c[0], y: c[1] }, shape: WHEEL, role }; };
function carEls(p: Pz, phi: number, role: Role = 'given', l = 1.4, s = 1, opacity = 0.55): El2[] {
  const w = 0.42 * s;
  return [
    { k: 'body', pose: { t: p.t, x: p.x, y: p.y }, shape: rectPts(-0.42 * s, -0.3 * s, l + 0.42 * s, 0.3 * s), role, opacity },
    wheel(p, [0, w], 0, role), wheel(p, [0, -w], 0, role), wheel(p, [l, w], phi, role), wheel(p, [l, -w], phi, role),
    seg(wpt(p, [0, -w]), wpt(p, [0, w]), role, 1.5), seg(wpt(p, [l, -w]), wpt(p, [l, w]), role, 1.5),
  ];
}

/** A small arrow-nosed car body centred at c (for zoomed-in pictures). */
const miniCar = (c: V2, t: number, L = 1, role: Role = 'given'): El2 => ({ k: 'body', pose: { t, x: c[0], y: c[1] }, role, opacity: 0.6,
  shape: [[-0.5 * L, -0.2 * L], [0.25 * L, -0.2 * L], [0.5 * L, 0], [0.25 * L, 0.2 * L], [-0.5 * L, 0.2 * L]] });

// ── hopper (m = 1, I = 1, d = 0.5): α̇ = f(l) u₁, f(0) = 0, f′(0) = −0.64 ──
const HOP = { m: 1, I: 1, d: 0.5 };
const hopF = (l: number) => (HOP.m * HOP.d ** 2) / (HOP.m * HOP.d ** 2 + HOP.I) - (HOP.m * (l + HOP.d) ** 2) / (HOP.I + HOP.m * (l + HOP.d) ** 2);
/** A hopper: body square at c, leg at angle psi (rad, from straight down), extension l. */
function hopperEls(c: V2, psi: number, l: number, role: Role = 'given', s = 1): El2[] {
  const dir = u(-90 + psi / D), foot = addP(c, mulP(dir, (l + 0.9) * s));
  return [
    { k: 'body', pose: { t: 0, x: c[0], y: c[1] }, shape: rectPts(-0.6 * s, -0.35 * s, 0.6 * s, 0.35 * s), role, opacity: 0.55 },
    seg(c, foot, role, 4), pt(foot, role, undefined, 6), pt(c, role, undefined, 3),
  ];
}
/** One targeted note per wrong card. */
function optMis<I extends { order: readonly string[] }>(kinds: readonly string[], truthKind: (i: I) => string, hint: (i: I, kind: string) => El2[]) {
  return kinds.map((kind) => ({ test: (p: number, i: I) => i.order[p] === kind && kind !== truthKind(i), hint: (i: I) => hint(i, kind) }));
}

// ═════════════ nonholonomic.chained-bracket-lemma ═════════════
// adᵏ_{g₁}g₂ = (−1)ᵏ e_{k+2}: drag the one non-zero entry to its row and sign.
interface BlI { k: number; q: number[] }
const BL_N = 6;
const blVec = memo((i: BlI) => rnd(adK(chG1(BL_N), chG2(BL_N), i.k)(i.q), 3));
const blTruth = (i: BlI): V2 => { const v = blVec(i), j = v.findIndex((x) => Math.abs(x) > 0.5); return [j + 1, Math.sign(v[j]!)]; };
/** A row of entry bars: entries 1…n at x = 1…n, baseline y0, bar height h per unit. */
function barRow(v: readonly number[], y0: number, role: Role = 'given', h = 0.8, labels = false): El2[] {
  return [seg([0.4, y0], [v.length + 0.6, y0], 'fixed', 1.5),
    ...v.flatMap((x, j): El2[] => [
      ...(Math.abs(x) > 1e-9 ? [rect(j + 1 - 0.28, y0, j + 1 + 0.28, y0 + x * h, role, true, 1.5)] : [pt([j + 1, y0], 'fixed', undefined, 2.5)]),
      ...(labels ? [txt([j + 1, y0 - 0.45], `q${sub(j + 1)}`, 'fixed', 13)] : []),
    ])];
}
P.push(defineProbe<BlI, V2>({
  id: 'nonholonomic.chained-bracket-lemma/next-bracket', concept: 'nonholonomic.chained-bracket-lemma', pattern: 'place-point',
  prompt: 'Drag the one non-zero entry of this bracket.', difficulty: 3,
  generate: (r) => ({ k: r.pick([2, 3, 4]), q: Array.from({ length: BL_N }, () => r.int(-2, 2)) }),
  scene: ({ k }) => scene2([-3.4, -2.3, 7.6, 8.6],
    txt([3.5, 8.0], 'g₁ = (1, 0, q₂, q₃, q₄, q₅)', 'given', 20),
    txt([-1.8, 6.2], 'g₂', 'given', 18), ...barRow([0, 1, 0, 0, 0, 0], 6.0, 'given'),
    txt([-1.8, 3.8], 'ad¹_{g₁} g₂', 'given', 18), ...barRow([0, 0, -1, 0, 0, 0], 3.6, 'accent'),
    txt([-1.8, 0.1], `ad${sup(k)}_{g₁} g₂`, 'given', 20),
    seg([0.4, 1], [6.6, 1], 'fixed', 1, true), seg([0.4, -1], [6.6, -1], 'fixed', 1, true),
    txt([6.95, 1], '+1', 'fixed', 13), txt([6.95, -1], '−1', 'fixed', 13),
    ...barRow([0, 0, 0, 0, 0, 0], 0, 'fixed', 0.8, true),
    txt([-1.8, -0.75], '= ?', 'ghost', 20)),
  widget: () => ({ k: 'point', start: [1, 0], snap: 1 }),
  truth: (i) => blTruth(i),
  tolerance: 0.3,
  reveal: (i) => { const [x, y] = blTruth(i); return [rect(x - 0.28, 0, x + 0.28, y * 0.8, 'truth', true, 2), truthPoint([x, y], `${y > 0 ? '+' : '−'}e${sub(x)}`)]; },
  hints: ({ k }) => [
    [box([3.5, 8.0], 7.4, 0.8), note([3.5, 7.25], 'row i holds q_{i−1}', 14)],
    [nudge([3, 2.9], [4, 1.5], 'one row on'), note([5.6, 2.6], 'sign flips', 14)],
    [bracket(k + 1, k + 3, -1.7)],
    [mark([k + 2, 0], `row ${k + 2}`)],
  ],
  misconceptions: [
    { test: (p, i) => p[0] === blTruth(i)[0] && p[1] === -blTruth(i)[1], hint: () => [note([3.5, -1.75], 'each bracket flips the sign', 14)] },
    { test: (p, i) => p[0] === blTruth(i)[0] - 1, hint: () => [note([3.5, -1.75], 'ad¹ already sits in row 3', 14)] },
    { test: (p) => p[1] === 0, hint: () => [note([3.5, -1.75], 'it is never zero', 14)] },
  ],
}));

// Choice: the matrix step −(∂g₁/∂q)·v that makes the next bracket.
type BsCard = 'truth' | 'flip' | 'stay' | 'zero';
interface BsI { k: number; order: BsCard[] }
const BS_N = 5;
const bsVec = (k: number) => rnd(adK(chG1(BS_N), chG2(BS_N), k)([0.3, -0.7, 1.1, 0.4, -0.2]), 3);
const bsCardVec = (k: number, c: BsCard): number[] => {
  const v = bsVec(k), prev = bsVec(k - 1);
  return c === 'truth' ? v : c === 'flip' ? v.map((x) => -x) : c === 'stay' ? prev.map((x) => -x) : v.map(() => 0);
};
const bsJ = () => wmat(1.0, 1.4, Array.from({ length: BS_N }, (_, i) => Array.from({ length: BS_N }, (_, j) => (i >= 2 && j === i - 1 ? 1 : 0))), 'given', 0.7, 0.55);
const bsCard = (v: readonly number[]): Scene2 => card([-0.4, -1.9, 6.0, 1.6], ...barRow(v, 0, 'given', 1.1, true),
  seg([0.4, 1.1], [5.6, 1.1], 'fixed', 1, true), seg([0.4, -1.1], [5.6, -1.1], 'fixed', 1, true));
P.push(defineProbe<BsI, number>({
  id: 'nonholonomic.chained-bracket-lemma/sign-of-entry', concept: 'nonholonomic.chained-bracket-lemma', pattern: 'pick-picture',
  prompt: 'Which bars show the next bracket?', difficulty: 3,
  generate: (r) => ({ k: r.pick([2, 3]), order: perm(r, ['truth', 'flip', 'stay', 'zero'] as BsCard[]) }),
  scene: ({ k }) => {
    const J = bsJ(), v = wmat(6.4, 1.4, bsVec(k - 1).map((x) => [x]), 'accent');
    return scene2([-0.4, -2.6, 9.6, 3.6],
      txt([4.6, 3.0], `ad${sup(k)}_{g₁} g₂ = −(∂g₁/∂q) · ad${sup(k - 1)}_{g₁} g₂`, 'given', 20),
      txt([2.4, 2.1], '∂g₁/∂q', 'given', 16), ...J.els,
      txt([5.6, 0.3], '·', 'given', 30),
      txt([6.4, 2.1], `ad${sup(k - 1)} g₂`, 'accent', 16), ...v.els,
      txt([7.6, 0.3], '= ?', 'ghost', 26),
      txt([4.6, -2.3], 'g₁ = (1, 0, q₂, q₃, q₄)', 'fixed', 14));
  },
  widget: ({ k, order }) => ({ k: 'choice', options: order.map((c) => bsCard(bsCardVec(k, c))) }),
  truth: ({ order }) => at(order, 'truth'),
  reveal: ({ k }) => { const v = bsVec(k), j = v.findIndex((x) => Math.abs(x) > 0.5); return [truthText([8.6, 0.3], `${v[j]! > 0 ? '+' : '−'}e${sub(j + 1)}`, 28)]; },
  hints: ({ k }) => {
    const j = k, J = bsJ(); // ad^{k−1} is non-zero in row k + 1 (index k)
    return [
      [box([6.4, 1.4 - j * 0.55], 0.9, 0.55)],
      [note([2.4, -1.6], `picks column ${j + 1}`, 15)],
      [ring(J.cell(j + 1, j), 0.32)],
      [note([7.0, -1.6], 'then × (−1)', 15)],
    ];
  },
  misconceptions: optMis<BsI>(['flip', 'stay', 'zero'], () => 'truth', (_i, kind) => [note([7.3, -3.2], kind === 'flip' ? 'two minus signs cancel' : kind === 'stay' ? 'the bracket moves a row' : 'that column is not zero', 14)]),
}));

// ═════════════ nonholonomic.chained-controllable ═════════════
interface CcI { nn: number; j: number; ask: 'rank' | 'levels'; q: number[] }
const ccRank = memo(({ nn, j, q }: CcI) => rank(Array.from({ length: j + 1 }, (_, c) => (c === 0 ? chG1(nn)(q) : adK(chG1(nn), chG2(nn), c - 1)(q)))));
const CC_C = 0.55;
const ccBarX = (k: number) => 1.2 + k * 1.3;
P.push(defineProbe<CcI, number>({
  id: 'nonholonomic.chained-controllable/growth-step', concept: 'nonholonomic.chained-controllable', pattern: 'count',
  prompt: 'How many directions at this bracket level?', difficulty: 2,
  promptFor: ({ ask, j }) => (ask === 'rank' ? `How many directions by level ${j}?` : 'How many levels until every direction?'),
  generate: (r) => { const nn = r.int(4, 6); return { nn, j: r.int(2, nn - 1), ask: r.pick(['rank', 'rank', 'levels'] as const), q: Array.from({ length: nn }, () => r.int(-2, 2)) }; },
  scene: ({ nn, j, ask }) => {
    const lv = ask === 'rank' ? j : nn - 1, H = nn * CC_C;
    return scene2([-6.4, -1.6, 8.4, Math.max(H, 3.8) + 1.2],
      txt([-3.6, Math.max(H, 3.8) + 0.5], `chained, n = ${nn}`, 'given', 18),
      ...Array.from({ length: nn }, (_, i): El2 => txt([-3.6, Math.max(H, 3.8) - 0.35 - i * 0.58], i === 0 ? 'q̇₁ = u₁' : i === 1 ? 'q̇₂ = u₂' : `q̇${sub(i + 1)} = q${sub(i)} u₁`, 'given', 14)),
      seg([0.4, 0], [ccBarX(nn - 2) + 0.9, 0], 'fixed', 1.8),
      ...Array.from({ length: nn - 1 }, (_, k): El2 => txt([ccBarX(k), -0.4], String(k + 1), 'fixed', 14)), txt([ccBarX((nn - 2) / 2), -1.05], 'level', 'fixed', 13),
      ...Array.from({ length: 2 }, (_, c): El2 => rect(ccBarX(0) - 0.4, c * CC_C, ccBarX(0) + 0.4, (c + 1) * CC_C, 'accent', true, 1.5)),
      txt([ccBarX(0), 2 * CC_C + 0.3], 'g₁, g₂', 'accent', 13),
      seg([0.4, H], [ccBarX(nn - 2) + 0.9, H], 'fixed', 1.2, true), txt([ccBarX(nn - 2) + 1.4, H], `ℝ${sup(nn)}`, 'fixed', 15),
      ask === 'rank' ? txt([ccBarX(lv - 1), 0.5], '?', 'ghost', 24) : txt([ccBarX(nn - 2) + 1.4, H - 0.6], 'full?', 'ghost', 14));
  },
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: (i) => (i.ask === 'rank' ? ccRank(i) : (() => { for (let L = 1; L < 9; L++) if (ccRank({ ...i, j: L }) === i.nn) return L; return 0; })()),
  reveal: (i) => {
    const L = i.ask === 'rank' ? i.j : i.nn - 1;
    return [...Array.from({ length: L }, (_, k) => rect(ccBarX(k) - 0.4, 0, ccBarX(k) + 0.4, (k + 2) * CC_C, 'truth', false, 2)),
      truthText([ccBarX(L - 1), (L + 1) * CC_C + 0.4], i.ask === 'rank' ? String(L + 1) : `level ${L}`, 18)];
  },
  hints: ({ nn, j, ask }) => [
    [ring([ccBarX(0), CC_C], 0.6)],
    [nudge([ccBarX(0) + 0.4, 2 * CC_C + 0.1], [ccBarX(1), 3 * CC_C + 0.1], '+ ad g₂'), note([ccBarX(1) + 1.2, 3 * CC_C + 0.7], 'one new each', 14)],
    [note([-3.6, -0.9], ask === 'rank' ? `at most ${nn}` : `need ${nn} in all`, 14)],
    [rect(ccBarX(1) - 0.4, 0, ccBarX(1) + 0.4, 3 * CC_C, 'hint', false, 2), note([ccBarX(1), 3 * CC_C + 0.35], '3', 14), note([ccBarX(nn - 2) + 0.6, 2.2], 'level k: k + 1', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.ask === 'rank' && p === i.j, hint: () => [note([3, -1.5], 'level 1 already has 2', 14)] },
    { test: (p, i) => i.ask === 'rank' && p === 2 * i.j, hint: () => [note([3, -1.5], 'one new field per level', 14)] },
    { test: (p, i) => i.ask === 'levels' && p === i.nn, hint: () => [note([3, -1.5], 'level 1 gives two', 14)] },
    { test: (p, i) => i.ask === 'levels' && p === i.nn - 2, hint: () => [note([3, -1.5], 'count g₁, g₂ as level 1', 14)] },
  ],
}));

// Sketch det[g₁ g₂ ad¹ … adⁿ⁻²] along a line: lower-triangular, so it never moves.
interface CdI { nn: number; q: number[] }
const CD_P = mkPlot(-3, 3, -2, 2, 4.4, 8, 0, 0);
const cdCols = (nn: number, q: readonly number[]) => [chG1(nn)(q), ...Array.from({ length: nn - 1 }, (_, c) => adK(chG1(nn), chG2(nn), c)(q))];
const cdDet = (nn: number, q: readonly number[]) => { const C = cdCols(nn, q); return det(Array.from({ length: nn }, (_, i) => C.map((c) => c[i]!))); };
const cdF = (i: CdI) => (s: number) => cdDet(i.nn, i.q.map((x, k) => (k === 1 ? s : x)));
const cdMat = (nn: number) => wmat(-5.6 - ((nn - 1) * 0.85) / 2, 2.1, Array.from({ length: nn }, (_, i) => Array.from({ length: nn }, (_, c): number | string => {
  if (c === 0) return i === 0 ? 1 : i === 1 ? 0 : `q${sub(i)}`;
  return i === c ? (c === 1 ? 1 : (-1) ** (c - 1)) : 0;
})), 'given', 0.85, 0.75, 17);
const cdSign = memo((i: CdI) => Math.sign(cdF(i)(0)));
P.push(defineProbe<CdI, number[]>({
  id: 'nonholonomic.chained-controllable/det-along-line', concept: 'nonholonomic.chained-controllable', pattern: 'sketch-curve',
  prompt: 'Sketch the determinant as q₂ slides.', difficulty: 3,
  generate: (r) => { const nn = r.int(3, 5); return { nn, q: Array.from({ length: nn }, () => r.int(-2, 2)) }; },
  scene: ({ nn }) => scene2([-9.4, -3.3, 9.6, 3.6],
    txt([-5.6, 3.0], `[g₁ g₂ ad¹ … ad${sup(nn - 2)}]`, 'given', 17),
    ...cdMat(nn).els,
    txt([-5.6, -2.9], `n = ${nn}`, 'fixed', 15),
    ...axesP(CD_P, 'q₂', 'det', [-2, -1, 1, 2], [-3, 0, 3])),
  widget: () => skW(CD_P),
  truth: (i) => skT(CD_P, cdF(i)),
  reveal: (i) => curveP(CD_P, cdF(i), -3, 3, 'truth', 3.5),
  hints: ({ nn }) => {
    const M = cdMat(nn);
    return [
      [box(M.c, M.w + 0.3, M.h + 0.2)],
      [{ k: 'polyline', pts: [addP(M.cell(0, 1), [-0.35, 0.3]), addP(M.cell(0, nn - 1), [0.35, 0.3]), addP(M.cell(nn - 2, nn - 1), [0.35, -0.3])], closed: true, fill: true, role: 'hint', opacity: 0.2, width: 1 }, note([-5.6, -2.3], 'zeros above diagonal', 14)],
      [note([4, 3.1], 'det = diagonal product', 14)],
      Array.from({ length: nn }, (_, i) => ring(M.cell(i, i), 0.3)),
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(skV(CD_P, p, 15) - cdSign(i) * -1) < 0.4, hint: () => [note([4, -2.6], 'count the −1s again', 14)] },
    { test: (p) => Math.abs(skV(CD_P, p, 15)) < 0.4, hint: () => [note([4, -2.6], 'q₂ sits below the diagonal', 14)] },
  ],
}));

// ═════════════ nonholonomic.chained-frequency-ladder ═════════════
// u₁ = sin 2πt, u₂ = cos 2πkt: q₂ at k, q₃ at k ± 1, …; the first state to drift is q_{k+2}.
interface FlI { k: number }
const FL_N = 7;
const flEnd = memo(({ k }: FlI) => endOf(chained(FL_N, (t) => Math.sin(2 * PI * t), (t) => Math.cos(2 * PI * k * t)), Array(FL_N).fill(0), 1, 800));
const flFirst = (i: FlI) => { const e = flEnd(i); for (let j = 2; j < FL_N; j++) if (Math.abs(e[j]!) > 1e-9) return j + 1; return FL_N; };
const ladderEls = (k: number, ask?: number): El2[] => [
  txt([1.5, 4.6], 'u₁ = sin 2πt', 'accent', 16), waveGlyph(0.2, 3.7, 2.6, 0.45, 1, 'accent'),
  txt([5.5, 4.6], `u₂ = cos 2π·${k}t`, 'accent', 16), waveGlyph(4.2, 3.7, 2.6, 0.45, k, 'accent', 2.2, true),
  ...Array.from({ length: FL_N - 1 }, (_, c): El2[] => {
    const j = c + 2;
    return [rect(j - 0.42, 0.55, j + 0.42, 2.2, j === ask ? 'accent' : 'fixed', false, 1.5),
      j === 2 ? waveGlyph(j - 0.36, 1.4, 0.72, 0.4, k, 'given', 1.8) : txt([j, 1.85], '?', 'ghost', 15),
      txt([j, -0.55], `q${sub(j)}`, 'given', 15)];
  }).flat(),
  txt([2, 2.55], `${k} cycles`, 'given', 13),
];
P.push(defineProbe<FlI, number>({
  id: 'nonholonomic.chained-frequency-ladder/first-drift', concept: 'nonholonomic.chained-frequency-ladder', pattern: 'place-point',
  prompt: 'Which state is first to drift?', difficulty: 3,
  generate: (r) => ({ k: r.int(1, 4) }),
  scene: ({ k }) => scene2([-0.4, -1.6, 8.4, 5.2], { k: 'numberline', from: 2, to: 7, step: 1, role: 'fixed', labels: false }, ...ladderEls(k)),
  widget: () => ({ k: 'value', min: 2, max: 7, step: 1, start: 2, display: 'numberline' }),
  truth: (i) => flFirst(i),
  reveal: (i) => {
    const j = flFirst(i);
    // the ladder: box q_m holds k + 2 − m cycles at its lowest, down to a drift ramp at q_{k+2}
    const rungs = Array.from({ length: j - 2 }, (_, c): El2[] => { const m = c + 3, cyc = i.k + 2 - m;
      return [waveGlyph(m - 0.34, 1.05, 0.68, 0.3, cyc, 'truth', 2), truthText([m, 2.55], cyc === 0 ? 'drift' : `${cyc}`, 14)]; }).flat();
    return [truthPoint([j, 0], 'drifts'), rect(j - 0.42, 0.55, j + 0.42, 2.2, 'truth', false, 3), ...rungs];
  },
  hints: ({ k }) => [
    [ring([2, 1.4], 0.55)],
    [nudge([2.5, 2.9], [3.5, 2.9], '× u₁: ±1'), note([5.2, 2.9], 'one rung down', 14)],
    [bracket(Math.max(2, k + 1), Math.min(7, k + 3), -1.15)],
    [note([3, 2.55], `${k - 1}, ${k + 1}`, 14)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k + 1, hint: () => [note([4.2, -1.3], 'that one still oscillates', 14)] },
    { test: (p, { k }) => p > k + 2, hint: () => [note([4.2, -1.3], 'zero frequency comes sooner', 14)] },
    { test: (p, { k }) => p < k + 1, hint: () => [note([4.2, -1.3], 'too few rungs down', 14)] },
  ],
}));

// Choice: the slowest wave inside q_j.
interface FsI { k: number; j: number; ms: number[] }
const fsSlow = (i: FsI) => i.k + 2 - i.j;
const fsCard = (m: number): Scene2 => card([-0.4, -1.5, 4.4, 1.6], seg([0, 0], [4, 0], 'fixed', 1.2),
  waveGlyph(0, 0, 4, 0.95, m, 'given', 2.6), txt([2, -1.2], m === 0 ? 'drift' : `${m} cycle${m > 1 ? 's' : ''}`, 'given', 15));
P.push(defineProbe<FsI, number>({
  id: 'nonholonomic.chained-frequency-ladder/slowest-wave', concept: 'nonholonomic.chained-frequency-ladder', pattern: 'pick-picture',
  prompt: 'Which is the slowest wave in this state?', difficulty: 3,
  promptFor: ({ j }) => `Slowest wave inside q_${j}?`,
  generate: (r) => {
    const k = r.int(2, 4), j = r.int(3, Math.min(6, k + 2)), slow = k + 2 - j;
    const others = r.shuffle([0, 1, 2, 3, 4].filter((m) => m !== slow)).slice(0, 3);
    return { k, j, ms: r.shuffle([slow, ...others]) };
  },
  scene: ({ k, j }) => scene2([-0.4, -1.4, 8.4, 5.2], ...ladderEls(k, j), seg([1.6, 0], [7.4, 0], 'fixed', 1)),
  widget: ({ ms }) => ({ k: 'choice', options: ms.map(fsCard) }),
  truth: (i) => i.ms.indexOf(fsSlow(i)),
  reveal: (i) => [truthText([i.j, 1.1], fsSlow(i) === 0 ? 'drift' : `${fsSlow(i)}`, 18)],
  hints: ({ k, j }) => [
    [ring([2, 1.4], 0.55)],
    [note([4.6, 2.9], '× u₁ shifts ±1', 14)],
    [note([4.6, -1.0], `${j - 2} rungs down`, 14)],
    [note([3, 2.55], `${k - 1}, ${k + 1}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.ms[p] === i.k, hint: () => [note([4.6, -1.0], 'only q₂ keeps k', 14)] },
    { test: (p, i) => i.ms[p] === fsSlow(i) + 2, hint: () => [note([4.6, -1.0], 'take the lowest, not highest', 14)] },
  ],
}));

// ═════════════ nonholonomic.algorithm-chained ═════════════
// One period of u₁ = a sin 2πt, u₂ = b cos 2πkt moves q_{k+2} by (a/4π)ᵏ b / k!.
const AC_N = 6;
const acDrift = (k: number, a: number, b: number) => endOf(chained(AC_N, (t) => a * Math.sin(2 * PI * t), (t) => b * Math.cos(2 * PI * k * t)), Array(AC_N).fill(0), 1, 600)[k + 1]!;
const AC_POOL = (() => {
  const out: { k: number; aPi: number; b: number }[] = [];
  for (const k of [1, 2, 3]) for (const aPi of [2, 4, 8]) for (const b of [0.5, 1, 2, 3]) {
    const v = ((aPi / 4) ** k * b) / fact(k);
    if (v <= 4 && v >= 0.25 && Math.abs(v * 4 - Math.round(v * 4)) < 1e-9) out.push({ k, aPi, b });
  }
  return out;
})();
const acInputs = (k: number, aTxt: string, bTxt: string, ox = 0, oy = 0, bScale = 1): El2[] => [
  txt([ox + 1.6, oy + 1.4], `u₁ = ${aTxt} sin 2πt`, 'accent', 16), waveGlyph(ox, oy + 0.4, 3.2, 0.5, 1, 'accent'),
  txt([ox + 6.0, oy + 1.4], `u₂ = ${bTxt === '1' ? '' : bTxt + ' '}cos 2π·${k}t`, 'accent', 16), waveGlyph(ox + 4.4, oy + 0.4, 3.2, 0.5 * bScale, k, 'accent', 2.2, true),
  seg([ox, oy + 0.4], [ox + 3.2, oy + 0.4], 'fixed', 1), seg([ox + 4.4, oy + 0.4], [ox + 7.6, oy + 0.4], 'fixed', 1),
];
/** Box centre of state q_{c+1} in the chain row. */
const acBX = (c: number, x0 = 0.4) => x0 + c * 1.3;
/** The whole chain q₁ … q_nn as boxes (labels above), q_{k+2} highlighted when k ≥ 1; arrows show which state feeds the next. */
const chainBoxes = (k: number, y: number, x0 = 0.4, nn = AC_N): El2[] => Array.from({ length: nn }, (_, c): El2[] => [
  rect(acBX(c, x0) - 0.45, y - 0.4, acBX(c, x0) + 0.45, y + 0.4, c === k + 1 ? 'accent' : 'fixed', c === k + 1, 1.5),
  txt([acBX(c, x0), y + 0.65], `q${sub(c + 1)}`, c === k + 1 ? 'accent' : 'given', 15),
  ...(c > 0 && c < nn - 1 ? [arr([acBX(c, x0) + 0.47, y], [acBX(c, x0) + 0.83, y], 'fixed', undefined, 1.5)] : []),
]).flat();
/** One period of u₁ = a sin 2πt, u₂ = b cos 2πkt on the full chain from rest. */
const acRun = memo(({ k, aPi, b }: { k: number; aPi: number; b: number }) =>
  traj(chained(AC_N, (t) => aPi * PI * Math.sin(2 * PI * t), (t) => b * Math.cos(2 * PI * k * t)), Array(AC_N).fill(0), 1, 600));
/** Sparklines of every state over the period, drawn inside its box: blue up to q_{k+2} (back home, or the drift), grey after (knocked off). */
const acSparks = (run: readonly number[][], k: number, y: number, x0 = 0.4): El2[] => Array.from({ length: AC_N }, (_, c): El2[] => {
  const vs = run.filter((_, j) => j % 10 === 0).map((q) => q[c]!), M = Math.max(1e-9, ...vs.map(Math.abs));
  const pts = vs.map((v, j): V2 => clP([acBX(c, x0) - 0.38 + (0.76 * j) / (vs.length - 1), y + (0.3 * v) / M]));
  const role: Role = c <= k + 1 ? 'truth' : 'fixed';
  return [poly(pts, role, 2), pt(pts[pts.length - 1]!, role, undefined, 4)];
}).flat();
/** Where the notes go: away from the target box. */
const acNX = (k: number) => (k >= 3 ? 1.9 : 5.6);
interface AcI { k: number; aPi: number; b: number }
const acTruth = memo((i: AcI) => cl(acDrift(i.k, i.aPi * PI, i.b)));
const AC_VIEW = [-0.6, -2.7, 8.6, 3.9] as const;
P.push(defineProbe<AcI, number>({
  id: 'nonholonomic.algorithm-chained/one-period-change', concept: 'nonholonomic.algorithm-chained', pattern: 'set-value',
  prompt: 'How far does the target state move?', difficulty: 3,
  promptFor: ({ k }) => `How far does q_${k + 2} move?`,
  generate: (r) => ({ ...r.pick(AC_POOL) }),
  scene: ({ k, aPi, b }) => scene2(AC_VIEW,
    ...acInputs(k, `${aPi}π`, n(b), 0, 1.4),
    ...chainBoxes(k, -0.6), txt([acBX(k + 1), -1.35], 'Δ = ?', 'ghost', 16),
    txt([7.7, -2.35], 'one period', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => acTruth(i),
  reveal: (i) => [...acSparks(acRun(i), i.k, -0.6), truthText([acBX(i.k + 1), -1.95], `Δ = ${n(acTruth(i))}`, 18)],
  hints: ({ k, aPi }) => [
    [box([acBX(k + 1), -0.6], 1.15, 1.05)],
    [note([acNX(k), -1.25], `grows as a${sup(k)} b`, 14)],
    [note([acNX(k), -1.85], `(a/4π)${sup(k)} b / ${k}!`, 16)],
    [note([1.6, 3.45], `a/4π = ${n(aPi / 4)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.k > 1 && Math.abs(p - acTruth(i) * fact(i.k)) < 0.13, hint: ({ k }) => [note([acNX(k), -2.4], `divide by ${k}!`, 14)] },
    { test: (p, i) => Math.abs(p - acTruth(i) * 2 ** i.k) < 0.13, hint: ({ k }) => [note([acNX(k), -2.4], 'use a/4π, not a/2π', 14)] },
  ],
}));

/** An exact fraction for a small rational factor (1/8, 1/2, 1, 2 …). */
const frac = (x: number) => { for (let d = 1; d <= 64; d++) if (Math.abs(x * d - Math.round(x * d)) < 1e-9) return d === 1 ? n(Math.round(x * d)) : `${n(Math.round(x * d))}/${d}`; return n(x, 3); };
interface AbI { k: number; aPi: number; goal: number }
const abNeed = memo((i: AbI) => cl(i.goal / acDrift(i.k, i.aPi * PI, 1)));
P.push(defineProbe<AbI, number>({
  id: 'nonholonomic.algorithm-chained/amplitude-for-goal', concept: 'nonholonomic.algorithm-chained', pattern: 'set-value',
  prompt: 'Set b so the target moves this far.', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 2]), aPi: r.pick([2, 4]), goal: r.pick([0.5, 1, 1.5]) }),
  scene: ({ k, aPi, goal }) => scene2(AC_VIEW,
    ...acInputs(k, `${aPi}π`, 'b', 0, 1.4, 0),
    ...chainBoxes(k, -0.6), txt([acBX(k + 1), -1.35], `+${n(goal)}`, 'accent', 18),
    txt([7.7, -2.35], 'one period', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => abNeed(i),
  live: (i, b) => [waveGlyph(4.4, 1.8, 3.2, clamp(0.08 * b, 0, 1.0), i.k, 'pred', 2.4, true)],
  reveal: (i) => [...acSparks(acRun({ k: i.k, aPi: i.aPi, b: abNeed(i) }), i.k, -0.6), truthText([6.0, 3.45], `b = ${n(abNeed(i))}`, 18)],
  hints: ({ k, aPi, goal }) => [
    [box([acBX(k + 1), -0.6], 1.15, 1.05)],
    [note([acNX(k), -1.25], 'Δ grows with b', 14)],
    [note([acNX(k), -1.8], `(a/4π)${sup(k)} b / ${k}! = ${n(goal)}`, 15)],
    [note([acNX(k), -2.35], `(a/4π)${sup(k)}/${k}! = ${frac((aPi / 4) ** k / fact(k))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.goal) < 0.13 && Math.abs(abNeed(i) - i.goal) > 0.2, hint: ({ k }) => [note([acNX(k), -2.35], 'scale by the factor', 14)] },
    { test: (p, i) => i.k > 1 && Math.abs(p - abNeed(i) / fact(i.k)) < 0.13, hint: ({ k }) => [note([acNX(k), -2.35], `b also carries ${k}!`, 14)] },
  ],
}));

// One step of Algorithm 3 leaves q₁ … q_{k+1} where they were, moves q_{k+2}, and knocks every later state off.
interface ScI { k: number; b: number }
const scEnd = memo((i: ScI) => acRun({ k: i.k, aPi: 4, b: i.b })[600]!);
const scMoved = (i: ScI) => scEnd(i).map((x, j) => (Math.abs(x) > 1e-6 ? j : -1)).filter((j) => j >= 0);
const scCard = (j: number): Scene2 => card([-1.2, -1.0, 1.2, 1.0], txt([0, 0], `q${sub(j + 1)}`, 'given', 26));
const SC_X0 = 8.6;
P.push(defineProbe<ScI, number[]>({
  id: 'nonholonomic.algorithm-chained/states-changed', concept: 'nonholonomic.algorithm-chained', pattern: 'pick-picture',
  prompt: 'Pick every state this step changes.', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 2, 3]), b: r.pick([0.5, 1, 2]) }),
  scene: ({ k, b }) => scene2([-0.6, -2.7, 15.8, 1.3],
    ...acInputs(k, '4π', n(b), 0, -1.4),
    ...chainBoxes(-5, -0.6, SC_X0),
    txt([10.2, -1.95], 'q̇₁ = u₁, q̇₂ = u₂', 'fixed', 14), txt([13.8, -1.95], 'q̇ⱼ = qⱼ₋₁ u₁', 'fixed', 14),
    txt([1.6, -2.35], 'one period', 'fixed', 13)),
  widget: () => ({ k: 'pick', options: Array.from({ length: AC_N }, (_, j) => scCard(j)) }),
  truth: (i) => scMoved(i),
  reveal: (i) => [...acSparks(acRun({ k: i.k, aPi: 4, b: i.b }), i.k, -0.6, SC_X0),
    ...scEnd(i).map((x, j) => truthText([acBX(j, SC_X0), -1.35], Math.abs(x) > 1e-6 ? n(x) : '0', 13))],
  hints: ({ k }) => [
    [box([6.0, 0.0], 3.6, 0.6)],
    [note([5.6, -2.35], `q${sub(k + 2)} drifts first`, 14)],
    [nudge([acBX(k + 1, SC_X0) + 0.2, -1.3], [acBX(k + 1, SC_X0) + 1.4, -1.3], 'feeds on')],
    [note([11.6, 0.85], 'earlier ones return', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.length === 1 && p[0] === i.k + 1, hint: () => [note([4.0, 0.85], 'later states move too', 14)] },
    { test: (p, i) => p.some((j) => j < i.k + 1), hint: () => [note([4.0, 0.85], 'earlier states return', 14)] },
    { test: (p, i) => !p.includes(i.k + 1), hint: ({ k }) => [note([4.0, 0.85], `q${sub(k + 2)} is the target`, 14)] },
  ],
}));

// Algorithm 3 as a procedure: run the steps in your order and watch what is left to fix.
const OR_N = 5;
const OR_TILES = ['q₁, q₂ direct', 'k = 1', 'k = 2', 'k = 3'];
interface OrI { goal: number[]; ids: number[] }
const orStep = (q: number[], g: readonly number[], step: number): number[] => {
  if (step === 0) { const d1 = g[0]! - q[0]!, d2 = g[1]! - q[1]!; return endOf(chained(OR_N, () => d1, () => d2), q, 1, 4); } // polynomial in t: RK4 is exact
  const b = (g[step + 1]! - q[step + 1]!) * fact(step); // a = 4π, so (a/4π)ᵏ = 1
  return endOf(chained(OR_N, (t) => 4 * PI * Math.sin(2 * PI * t), (t) => b * Math.cos(2 * PI * step * t)), q, 1, 40); // miss error < 1e-3
};
/** The state after running the steps in this order from rest (prefixes are shared, so every order is cheap). */
const orState: (k: { goal: number[]; steps: number[] }) => number[] = memo(({ goal, steps }) =>
  (steps.length === 0 ? Array(OR_N).fill(0) : orStep(orState({ goal, steps: steps.slice(0, -1) }), goal, steps[steps.length - 1]!)));
const orMiss = ({ goal, steps }: { goal: number[]; steps: number[] }) => { const q = orState({ goal, steps }); return goal.map((g, j) => g - q[j]!); };
/** Every wrong order must visibly miss (no step that happens to do nothing). */
const OR_PERMS = (() => { const out: number[][] = []; const go = (pre: number[]) => { if (pre.length === 4) { out.push(pre); return; } for (let k = 0; k < 4; k++) if (!pre.includes(k)) go([...pre, k]); }; go([]); return out; })();
const orClear = memo((goal: number[]) => OR_PERMS.every((o) => o.every((k, j) => k === j) || Math.max(...orMiss({ goal, steps: o }).map(Math.abs)) > 0.1));
const OR_X = (j: number) => 0.6 + j * 1.25;
const orBars = (v: readonly number[], y0: number, role: Role, s = 0.45): El2[] => [seg([0, y0], [6.2, y0], 'fixed', 1.5),
  ...v.map((x, j): El2 => (Math.abs(x) > 0.02 ? rect(OR_X(j) - 0.28, y0, OR_X(j) + 0.28, y0 + clamp(x, -3, 3) * s, role, true, 1.5) : pt([OR_X(j), y0], role, undefined, 4)))];
P.push(defineProbe<OrI, number[]>({
  id: 'nonholonomic.algorithm-chained/order-steps', concept: 'nonholonomic.algorithm-chained', pattern: 'order-steps',
  prompt: 'Order the steering steps.', difficulty: 3,
  generate: (r) => {
    let goal: number[] = [];
    for (let t = 0; t < 40; t++) { goal = [r.pick([1, 1.5, 2]) * r.sign(), ...Array.from({ length: OR_N - 1 }, () => r.pick([-1, -0.5, 0.5, 1]))]; if (orClear(goal)) break; }
    return { goal, ids: scramble(r, 4) };
  },
  scene: ({ goal }) => scene2([-0.6, -3.6, 11.4, 3.6],
    txt([3.1, 3.1], 'goal', 'accent', 15), ...orBars(goal, 1.7, 'accent'),
    ...goal.map((_, j): El2 => txt([OR_X(j), 0.2], `q${sub(j + 1)}`, 'given', 15)),
    txt([3.1, -0.55], 'left to fix', 'fixed', 14), seg([0, -2.0], [6.2, -2.0], 'fixed', 1.5),
    txt([8.9, 2.4], 'from rest', 'fixed', 14), txt([8.9, 1.5], 'u₁ = 4π sin 2πt', 'given', 15), txt([8.9, 0.8], 'k: u₂ = b cos 2πkt', 'given', 15),
    txt([8.9, -0.3], 'direct: u constant', 'given', 15)),
  widget: ({ ids }) => ({ k: 'order', tiles: ids.map((k) => OR_TILES[k]!) }),
  truth: ({ ids }) => Array.from({ length: 4 }, (_, j) => ids.indexOf(j)),
  live: (i, p) => orBars(orMiss({ goal: i.goal, steps: p.map((t) => i.ids[t]!) }), -2.0, 'pred'),
  reveal: () => [truthText([8.9, -1.6], 'direct, 1, 2, 3', 18), ...Array.from({ length: OR_N }, (_, j) => truthPoint([OR_X(j), -2.0]))],
  hints: () => [
    [box([8.9, 0.8], 4.2, 0.6)],
    [note([8.9, -1.0], 'step k fixes q_{k+2}', 14)],
    [note([8.9, -1.6], 'later ones shift', 14)],
    [note([8.9, -2.2], 'steer q₁, q₂ first', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.ids[p[0]!] !== 0, hint: () => [note([8.9, -2.9], 'direct steps move q₃ on', 14)] },
    { test: (p, i) => { const ks = p.map((t) => i.ids[t]!).filter((s) => s > 0); return ks.some((s, j) => j > 0 && s < ks[j - 1]!); }, hint: () => [note([8.9, -2.9], 'small k shoves bigger ones', 14)] },
  ],
}));

// ═════════════ nonholonomic.chained-steering-proof ═════════════
// Start with q₂(0) = c: the q₃ change after one period is the same; q₂ comes back to c.
interface SpI { c: number; dq: number }
const spRun = memo((i: SpI) => traj(chained(3, (t) => 2 * PI * Math.sin(2 * PI * t), (t) => 2 * i.dq * Math.cos(2 * PI * t)), [0, i.c, 0], 1, 200));
const spEnd = (i: SpI): V2 => { const e = spRun(i)[200]!; return [cl(e[1]!), cl(e[2]!)]; };
P.push(defineProbe<SpI, V2>({
  id: 'nonholonomic.chained-steering-proof/offset-start', concept: 'nonholonomic.chained-steering-proof', pattern: 'place-point',
  prompt: 'Same inputs, new start. Where does it end?', difficulty: 3,
  generate: (r) => ({ c: r.pick([-1.5, -1, 1, 1.5]), dq: r.pick([1, 1.5, 2]) }),
  scene: (i) => {
    const run0 = spRun({ c: 0, dq: i.dq });
    return scene2([-3.4, -4.0, 6.6, 5.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      txt([3.2, -3.5], 'q₂', 'fixed', 15), txt([-0.45, 5.0], 'q₃', 'fixed', 15),
      poly(run0.filter((_, k) => k % 4 === 0).map((x): V2 => clP([x[1]!, x[2]!])), 'given', 2.5),
      pt([0, 0], 'given', 'start 1'), pt([0, i.dq], 'given', 'end 1'),
      pt([i.c, 0], 'accent', 'start 2', 7),
      txt([4.9, 4.6], 'u₁ = 2π sin 2πt', 'accent', 14), txt([4.9, 3.9], `u₂ = ${n(2 * i.dq)} cos 2πt`, 'accent', 14),
      txt([4.9, 3.0], 'same inputs', 'fixed', 13));
  },
  widget: ({ c }) => ({ k: 'point', start: [c + (c > 0 ? -2 : 2), -2], snap: 0.1 }),
  truth: (i) => spEnd(i),
  tolerance: 0.25,
  reveal: (i) => [poly(spRun(i).filter((_, k) => k % 4 === 0).map((x): V2 => clP([x[1]!, x[2]!])), 'truth', 2.5), truthPoint(spEnd(i), 'end 2')],
  hints: (i) => [
    [ring([0, i.dq], 0.4)],
    [nudge([i.c, 0.3], [i.c + 0.8, 0.3]), nudge([i.c + 0.8, 0.6], [i.c, 0.6], 'q₂ comes back')],
    [seg([i.c, -3.8], [i.c, 5.2], 'hint', 2, true)],
    [note([4.9, 1.6], 'c · ∫u₁ dt = 0', 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0], p[1] - i.dq) < 0.3, hint: () => [note([4.9, 1.0], 'q₂ returns to its start', 14)] },
    { test: (p, i) => Math.abs(p[0] - i.c) < 0.3 && Math.abs(p[1] - i.dq) > 0.4, hint: () => [note([4.9, 1.0], 'the extra term averages out', 14)] },
  ],
}));

interface SqI { m: number; A: number; q0: number }
const SQ_U = mkPlot(0, 1, -1, 1, 1.6, 9, 0, 4.2);
const SQ_P = mkPlot(0, 1, -3, 3, 6, 9, 0, 0);
const sqF = ({ m, A, q0 }: SqI) => (t: number) => q0 + A * Math.sin(2 * PI * m * t);
P.push(defineProbe<SqI, number[]>({
  id: 'nonholonomic.chained-steering-proof/sketch-q2', concept: 'nonholonomic.chained-steering-proof', pattern: 'sketch-curve',
  prompt: 'Sketch q₂ over one period.', difficulty: 2,
  generate: (r) => ({ m: r.int(1, 3), A: r.pick([1.2, 1.5]), q0: r.pick([-1, 0, 1]) }),
  scene: (i) => scene2([-1.6, -3.9, 10.6, 7.0],
    ...curveP(SQ_U, (t) => Math.cos(2 * PI * i.m * t), 0, 1, 'accent', 2.5, false, 30 * i.m), seg([0, 4.2], [9, 4.2], 'fixed', 1.2),
    txt([4.5, 6.4], `u₂ = ${n(2 * i.m * i.A)}π cos 2π·${i.m}t`, 'accent', 16),
    ...axesP(SQ_P, 't', 'q₂', [-3, -2, -1, 1, 2, 3], [0, 0.5, 1]),
    pt(SQ_P.P(0, i.q0), 'given', 'q₂(0)')),
  widget: () => skW(SQ_P),
  truth: (i) => skT(SQ_P, sqF(i)),
  reveal: (i) => curveP(SQ_P, sqF(i), 0, 1, 'truth', 3, false, 40 * i.m),
  hints: (i) => [
    [ring(SQ_P.P(0, i.q0), 0.4)],
    [nudge(SQ_P.P(0, i.q0), SQ_P.P(0.06 / i.m, i.q0 + 1), 'slope = u₂')],
    [mark(SQ_P.P(1, i.q0), 'returns')],
    [mark(SQ_P.P(0.25 / i.m, i.q0 + i.A), n(i.q0 + i.A))],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(SQ_P, p, 30) - i.q0) > 0.8, hint: () => [note([6, -3.4], '∫ cos over periods = 0', 14)] },
    { test: (p, i) => Math.abs(skV(SQ_P, p, 0) - i.q0) > 0.8, hint: () => [note([6, -3.4], 'start at q₂(0)', 14)] },
  ],
}));

// ═════════════ nonholonomic.multi-chained ═════════════
// Two chains: A (q₃, q₄) pushed by u₁, B (q₅, q₆) pushed by u₂.
const mcSys = (u1: (t: number) => number, u2: (t: number) => number) => (t: number, q: number[]) => {
  const a = u1(t), b = u2(t); return [a, b, q[1]! * a, q[2]! * a, q[0]! * b, q[4]! * b];
};
/** One input: f(2π·m·t) scaled by sg. */
interface McU { f: 'sin' | 'cos'; m: number; sg: number }
const mcFn = (w: McU) => (t: number) => w.sg * (w.f === 'sin' ? Math.sin : Math.cos)(2 * PI * w.m * t);
const mcTxt = (w: McU) => `${w.sg < 0 ? '−' : ''}a ${w.f} ${2 * w.m}πt`;
/** Net change of q₃ … q₆ over one period (RK4, a = 2π). */
const mcEnd = memo((c: { u1: McU; u2: McU }) => {
  const a = 2 * PI, e = endOf(mcSys((t) => a * mcFn(c.u1)(t), (t) => a * mcFn(c.u2)(t)), [0, 0, 0, 0, 0, 0], 1, 800);
  return [e[2]!, e[3]!, e[4]!, e[5]!].map((x) => (Math.abs(x) < 1e-3 ? 0 : cl(x)));
});
type McCase = 'A' | 'B' | 'AB' | 'none';
const mcKind = (c: { u1: McU; u2: McU }): McCase => { const d = mcEnd(c), A = d[0] !== 0 || d[1] !== 0, B = d[2] !== 0 || d[3] !== 0; return A && B ? 'AB' : A ? 'A' : B ? 'B' : 'none'; };
/** A card: the four chain states, each lit with the way it moves (from the simulation for the true card). */
const mcCard = (kind: McCase, d: readonly number[]): Scene2 => {
  const sgOf = (j: number) => (d[j] !== 0 ? Math.sign(d[j]!) : 1);
  const lit = (j: number) => (j === 1 && (kind === 'A' || kind === 'AB')) || (j === 3 && (kind === 'B' || kind === 'AB'));
  const bx = (x: number, y: number, j: number, lab: string): El2[] => [
    rect(x - 0.55, y - 0.35, x + 0.55, y + 0.35, lit(j) ? 'accent' : 'fixed', lit(j), 1.5), txt([x, y], lab, 'given', 14),
    ...(lit(j) ? [arr([x + 0.8, y - 0.45 * sgOf(j)], [x + 0.8, y + 0.45 * sgOf(j)], 'accent', undefined, 2.5)] : []),
  ];
  return card([-2.4, -1.7, 2.4, 1.6], ...bx(-1.2, -0.55, 0, 'q₃'), ...bx(-1.2, 0.55, 1, 'q₄'), ...bx(1.0, -0.55, 2, 'q₅'), ...bx(1.0, 0.55, 3, 'q₆'),
    txt([-1.2, -1.3], 'chain A', 'fixed', 13), txt([1.0, -1.3], 'chain B', 'fixed', 13),
    ...(kind === 'none' ? [txt([0, 1.35], 'all return', 'given', 14)] : []));
};
const MC_POOL: { u1: McU; u2: McU }[] = (() => {
  const out: { u1: McU; u2: McU }[] = [];
  for (const sg of [1, -1]) {
    out.push({ u1: { f: 'sin', m: 1, sg: 1 }, u2: { f: 'cos', m: 2, sg } }, { u1: { f: 'sin', m: 2, sg: 1 }, u2: { f: 'cos', m: 4, sg } });
    out.push({ u1: { f: 'cos', m: 2, sg }, u2: { f: 'sin', m: 1, sg: 1 } }, { u1: { f: 'cos', m: 4, sg }, u2: { f: 'sin', m: 2, sg: 1 } });
    out.push({ u1: { f: 'sin', m: 1, sg: 1 }, u2: { f: 'cos', m: 3, sg } }, { u1: { f: 'cos', m: 3, sg }, u2: { f: 'sin', m: 1, sg: 1 } });
  }
  return out;
})();
const MC_KINDS: McCase[] = ['A', 'B', 'AB', 'none'];
interface McI { c: { u1: McU; u2: McU }; order: McCase[] }
const MC_EQ_Y = [1.1, 0.4, 1.1, 0.4];
P.push(defineProbe<McI, number>({
  id: 'nonholonomic.multi-chained/which-chain', concept: 'nonholonomic.multi-chained', pattern: 'pick-picture',
  prompt: 'Which chain drifts after one period?', difficulty: 3,
  generate: (r) => ({ c: r.pick(MC_POOL), order: perm(r, MC_KINDS) }),
  scene: ({ c }) => scene2([-0.6, -3.4, 11.6, 3.6],
    txt([1.6, 3.0], 'q̇₁ = u₁', 'given', 16), txt([5.0, 3.0], 'q̇₂ = u₂', 'given', 16),
    txt([1.6, 1.8], 'chain A', 'fixed', 14), txt([1.6, 1.1], 'q̇₃ = q₂ u₁', 'given', 16), txt([1.6, 0.4], 'q̇₄ = q₃ u₁', 'given', 16),
    txt([5.0, 1.8], 'chain B', 'fixed', 14), txt([5.0, 1.1], 'q̇₅ = q₁ u₂', 'given', 16), txt([5.0, 0.4], 'q̇₆ = q₅ u₂', 'given', 16),
    txt([5.0, -0.2], 'q₅ = q₁q₂ − q₃', 'fixed', 13),
    txt([1.6, -0.9], `u₁ = ${mcTxt(c.u1)}`, 'accent', 16), waveGlyph(0.2, -2.2, 2.8, 0.5 * c.u1.sg, c.u1.m, 'accent', 2.2, c.u1.f === 'cos'),
    txt([5.6, -0.9], `u₂ = ${mcTxt(c.u2)}`, 'accent', 16), waveGlyph(4.2, -2.2, 2.8, 0.5 * c.u2.sg, c.u2.m, 'accent', 2.2, c.u2.f === 'cos'),
    seg([0.2, -2.2], [3.0, -2.2], 'fixed', 1), seg([4.2, -2.2], [7.0, -2.2], 'fixed', 1)),
  widget: ({ c, order }) => ({ k: 'choice', options: order.map((k) => mcCard(k, mcEnd(c))) }),
  truth: ({ c, order }) => at(order, mcKind(c)),
  reveal: ({ c }) => {
    const d = mcEnd(c), k = mcKind(c);
    return [truthText([9.6, -2.0], k === 'none' ? 'none drift' : k === 'A' ? 'only q₄ drifts' : 'only q₆ drifts', 18),
      ...d.flatMap((v, j): El2[] => (v === 0 ? [] : [truthArrow([(j < 2 ? 1.6 : 5.0) + 1.7, MC_EQ_Y[j]! - 0.3 * Math.sign(v)], [(j < 2 ? 1.6 : 5.0) + 1.7, MC_EQ_Y[j]! + 0.3 * Math.sign(v)])]))];
  },
  hints: ({ c }) => [
    [box([1.6, -0.9], 3.4, 0.6), box([5.6, -0.9], 3.4, 0.6)],
    [note([9.6, 2.6], 'q₄: ω₂ ± ω₁ ± ω₁', 14), note([9.6, 2.0], 'q₆: ω₁ ± ω₂ ± ω₂', 14)],
    [note([9.6, 1.2], 'zero ⇒ drift', 14)],
    [note([9.6, 0.4], `ω₁ = ${c.u1.m}, ω₂ = ${c.u2.m}`, 14)],
  ],
  misconceptions: [
    ...optMis<McI>(MC_KINDS, (i) => mcKind(i.c), (i, kind) => [note([5, -3.0],
      kind === 'none' ? 'one frequency sum is zero' : kind === 'AB' ? 'only one sum is zero' : mcKind(i.c) === 'none' ? 'no sum reaches zero' : `chain ${kind}: no zero sum`, 14)]),
  ],
}));

// Chain B's first state is tied to chain A's: q₅ = q₁q₂ − q₃, so the two areas fill the q₁ × q₂ box.
interface TfI { a: number; b: number; X: number; Y: number }
const TF_POOL: TfI[] = (() => {
  const out: TfI[] = [];
  for (const X of [3, 4, 5]) for (const Y of [2, 3, 4]) for (let a = 1; a < X; a++) for (let b = 0; b <= Y; b++) if (a * Y !== b * X && !(a === 1 && b === 0)) out.push({ a, b, X, Y });
  return out;
})();
/** q₃ and q₅ at the end of the path (0,0) → (a,b) → (X,Y): integrate q̇₃ = q₂u₁, q̇₅ = q₁u₂ (RK4). */
const tfEnd = memo((i: TfI) => {
  const legs: [V2, V2][] = [[[0, 0], [i.a, i.b]], [[i.a, i.b], [i.X, i.Y]]];
  let z = [0, 0, 0, 0];
  for (const [p0, p1] of legs) {
    const u1 = p1[0] - p0[0], u2 = p1[1] - p0[1];
    z = endOf((_t, x) => [u1, u2, x[1]! * u1, x[0]! * u2], z, 1, 100);
  }
  return { q3: cl(z[2]!), q5: cl(z[3]!) };
});
const TF_O: V2 = [0, 0];
P.push(defineProbe<TfI, number>({
  id: 'nonholonomic.multi-chained/tied-first-state', concept: 'nonholonomic.multi-chained', pattern: 'set-value',
  prompt: 'Where does q₅ end up after this path?', difficulty: 3,
  generate: (r) => ({ ...r.pick(TF_POOL) }),
  scene: (i) => scene2([-1.2, -1.2, 13.0, 5.6],
    ...Array.from({ length: 6 }, (_, k): El2 => seg([k + 1, 0], [k + 1, 4.6], 'fixed', 0.6)), ...Array.from({ length: 4 }, (_, k): El2 => seg([0, k + 1], [6.4, k + 1], 'fixed', 0.6)),
    arr([0, 0], [6.8, 0], 'fixed', undefined, 1.8), arr([0, 0], [0, 5.0], 'fixed', undefined, 1.8),
    ...[1, 2, 3, 4, 5, 6].map((k): El2 => txt([k, -0.4], String(k), 'fixed', 13)), ...[1, 2, 3, 4].map((k): El2 => txt([-0.35, k], String(k), 'fixed', 13)),
    txt([7.1, -0.4], 'q₁', 'fixed', 15), txt([0.45, 5.2], 'q₂', 'fixed', 15),
    poly([TF_O, [i.a, i.b], [i.X, i.Y], [i.X, 0]], 'accent', 1, false, true, true),
    poly([TF_O, [i.a, i.b], [i.X, i.Y]], 'given', 3), arr([i.a + (i.X - i.a) * 0.45, i.b + (i.Y - i.b) * 0.45], [i.a + (i.X - i.a) * 0.6, i.b + (i.Y - i.b) * 0.6], 'given', undefined, 3),
    pt([i.X, i.Y], 'given', 'end', 6),
    txt([9.6, 4.6], 'q̇₃ = q₂ u₁', 'given', 17), txt([9.6, 3.8], 'q̇₅ = q₁ u₂', 'given', 17),
    txt([9.6, 2.6], `q₃ = ${n(tfEnd(i).q3)}`, 'accent', 18), txt([9.6, 1.8], 'q₃, q₅ start at 0', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => tfEnd(i).q5,
  live: (_i, v) => [txt([9.6, 0.4], `q₅ = ${n(v)}`, 'pred', 18)],
  reveal: (i) => [poly([TF_O, [i.a, i.b], [i.X, i.Y], [0, i.Y]], 'truth', 2, false, true, true),
    truthText([Math.min(i.a, i.X / 2) * 0.5 + 0.2, i.Y - 0.45], `q₅ = ${n(tfEnd(i).q5)}`, 17)],
  hints: (i) => [
    [box([9.6, 3.8], 3.2, 0.6)],
    [note([9.6, -0.4], 'q₅ = ∫ q₁ dq₂', 14), nudge([-0.6, 0.3], [-0.6, i.Y - 0.3])],
    [poly([TF_O, [i.X, 0], [i.X, i.Y], [0, i.Y]], 'hint', 2.5, true, true), note([i.X + 1.3, i.Y + 0.4], `${i.X} × ${i.Y}`, 15)],
    [note([9.6, -1.1], 'q₃ + q₅ = q₁q₂', 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - tfEnd(i).q3) < 0.2 && Math.abs(tfEnd(i).q3 - tfEnd(i).q5) > 0.4, hint: () => [note([9.6, -1.1], 'q₅ is the other area', 14)] },
    { test: (p, i) => Math.abs(p - i.X * i.Y) < 0.2, hint: () => [note([9.6, -1.1], 'take away q₃', 14)] },
    { test: (p, i) => Math.abs(p - (i.X * i.Y + tfEnd(i).q3)) < 0.2, hint: () => [note([9.6, -1.1], 'the areas share q₁q₂', 14)] },
  ],
}));

// Swap the input roles: the drift jumps to the other chain.
interface MsI { s: number; sg: number }
const msEnd = (i: MsI, swap: boolean): V2 => {
  const a = 2 * PI * i.s, f1 = swap ? (t: number) => i.sg * a * Math.cos(4 * PI * t) : (t: number) => a * Math.sin(2 * PI * t);
  const f2 = swap ? (t: number) => a * Math.sin(2 * PI * t) : (t: number) => i.sg * a * Math.cos(4 * PI * t);
  const e = endOf(mcSys(f1, f2), [0, 0, 0, 0, 0, 0], 1, 800);
  return [cl(e[3]!), cl(e[5]!)];
};
const msE = memo((i: MsI) => ({ first: msEnd(i, false), second: msEnd(i, true) }));
P.push(defineProbe<MsI, V2>({
  id: 'nonholonomic.multi-chained/swap-roles', concept: 'nonholonomic.multi-chained', pattern: 'place-point',
  prompt: 'Swap the inputs. Where do q₄, q₆ end?', difficulty: 4,
  generate: (r) => ({ s: r.pick([1.2, 1.4]), sg: r.sign() }),
  scene: (i) => {
    const f = msE(i).first, sgT = i.sg > 0 ? '' : '−';
    return scene2([-3.4, -3.4, 8.6, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      txt([3.1, -0.45], 'Δq₄', 'fixed', 14), txt([0.55, 3.1], 'Δq₆', 'fixed', 14),
      arr([0, 0], f, 'given', 'run 1', 2.5), pt(f, 'given'),
      txt([6.0, 2.7], 'run 1', 'given', 15), txt([6.0, 2.1], 'u₁ = a sin 2πt', 'given', 14), txt([6.0, 1.5], `u₂ = ${sgT}a cos 4πt`, 'given', 14),
      txt([6.0, 0.4], 'run 2', 'accent', 15), txt([6.0, -0.2], `u₁ = ${sgT}a cos 4πt`, 'accent', 14), txt([6.0, -0.8], 'u₂ = a sin 2πt', 'accent', 14),
      txt([6.0, -2.2], 'A: q̇₄ = q₃ u₁', 'fixed', 13), txt([6.0, -2.8], 'B: q̇₆ = q₅ u₂', 'fixed', 13));
  },
  widget: () => ({ k: 'point', start: [-2, -2], snap: 0.1 }),
  truth: (i) => msE(i).second,
  tolerance: 0.25,
  reveal: (i) => [truthArrow([0, 0], msE(i).second, 'run 2')],
  hints: (i) => [
    [ring(msE(i).first, 0.4)],
    [nudge([1.4, 0.3], [0.3, 1.4], 'A ↔ B')],
    [seg([0, -3.2], [0, 3.2], 'hint', 3, true)],
    [note([2.2, -2.6], `same size ${n(Math.abs(msE(i).first[0]))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] - msE(i).first[0], p[1]) < 0.3, hint: () => [note([2.2, -2.6], 'now chain B is driven', 14)] },
    { test: (p, i) => Math.hypot(p[0], p[1] + msE(i).second[1]) < 0.3, hint: () => [note([2.2, -2.6], 'mirror the roles exactly', 14)] },
  ],
}));

// ═════════════ nonholonomic.fourier-steering ═════════════
// α̇ = f(l)u₁ with u₁ = a sin 2πt: only the sin 2πt part of f(l(t)) leaves net motion, Δα = a·β₁/2.
interface FhI { c0: number; s1: number; c1: number; s2: number; a: number }
const fhF = (i: FhI) => (t: number) => i.c0 + i.s1 * Math.sin(2 * PI * t) + i.c1 * Math.cos(2 * PI * t) + i.s2 * Math.sin(4 * PI * t);
const fhTruth = memo((i: FhI) => cl(simpson((t) => fhF(i)(t) * i.a * Math.sin(2 * PI * t), 0, 1, 200)));
const FH_P = mkPlot(0, 1, -8, 8, 6, 6, 6.4, 0.2);
const FH_LAB = ['1', 'sin 2πt', 'cos 2πt', 'sin 4πt'];
const fhBarX = (k: number) => 0.7 + k * 1.35;
const FH_W: ((t: number) => number)[] = [() => 1, (t) => Math.sin(2 * PI * t), (t) => Math.cos(2 * PI * t), (t) => Math.sin(4 * PI * t)];
/** Strip k: the product wave_k(t)·sin 2πt over one period, + and − parts filled; only sin 2πt leaves net area. */
const fhStrip = (k: number, role: Role, y0 = -4.9, w = 1.15, h = 0.55): El2[] => {
  const x0 = fhBarX(k) - w / 2, ts = xsOf(0, 1, 41), f = (t: number) => FH_W[k]!(t) * Math.sin(2 * PI * t);
  const part = (sg: number): El2 => poly([[x0, y0], ...ts.map((t): V2 => clP([x0 + w * t, y0 + h * (sg > 0 ? Math.max(0, f(t)) : Math.min(0, f(t)))])), [x0 + w, y0]], role, 1.2, sg < 0, true, true);
  return [seg([x0, y0], [x0 + w, y0], 'fixed', 1), part(1), part(-1), poly(ts.map((t): V2 => clP([x0 + w * t, y0 + h * f(t)])), role, 2)];
};
P.push(defineProbe<FhI, number>({
  id: 'nonholonomic.fourier-steering/first-harmonic', concept: 'nonholonomic.fourier-steering', pattern: 'set-value',
  prompt: 'How far does α move in one period?', difficulty: 3,
  generate: (r) => ({ c0: r.pick([-1, 0, 1, 2]), s1: r.pick([-3, -2, -1, 1, 2, 3]), c1: r.pick([-2, -1, 1, 2]), s2: r.pick([-2, -1, 1, 2]), a: r.pick([1, 2]) }),
  scene: (i) => {
    const cs = [i.c0, i.s1, i.c1, i.s2];
    return scene2([-0.6, -6.0, 13.6, 4.4],
      txt([2.7, 3.8], 'f(l(t)) = Σ β · wave', 'given', 17),
      seg([0, 0.2], [5.4, 0.2], 'fixed', 1.5),
      ...cs.flatMap((c, k): El2[] => [
        ...(c !== 0 ? [rect(fhBarX(k) - 0.35, 0.2, fhBarX(k) + 0.35, 0.2 + c * 0.6, 'given', true, 1.5)] : []),
        txt([fhBarX(k), 0.2 + c * 0.6 + (c >= 0 ? 0.35 : -0.35)], n(c), 'given', 14),
        txt([fhBarX(k), -2.6], FH_LAB[k]!, 'fixed', 13)]),
      ...axesP(FH_P, 't', 'f', [-8, 8], [0, 1]),
      ...curveP(FH_P, fhF(i), 0, 1, 'given', 2.5, false, 60),
      txt([9.4, 3.8], `u₁ = ${i.a === 1 ? '' : i.a + ' '}sin 2πt`, 'accent', 17),
      txt([9.4, -3.3], 'α̇ = f(l) u₁', 'given', 16));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => fhTruth(i),
  reveal: (i) => [...[0, 2, 3].flatMap((k) => [...fhStrip(k, 'fixed'), txt([fhBarX(k), -5.75], 'net 0', 'fixed', 12)]), ...fhStrip(1, 'truth'),
    txt([fhBarX(1), -5.75], 'net ½', 'truth', 12), txt([6.3, -4.9], '× sin 2πt', 'fixed', 13), truthText([2.7, -3.3], `Δα = ${n(fhTruth(i))}`, 20)],
  hints: (i) => [
    [box([9.4, 3.8], 3.2, 0.6)],
    [ring([fhBarX(1), 0.2 + i.s1 * 0.3], 0.55), note([2.7, 3.1], 'only match survives', 14), ...[0, 1, 2, 3].flatMap((k) => fhStrip(k, 'hint')), note([6.3, -4.9], '× sin 2πt', 13)],
    [note([9.4, 3.1], '∫₀¹ sin² 2πt dt = ½', 14)],
    [note([2.7, -3.3], `${i.a} × ${i.s1 < 0 ? `(${n(i.s1)})` : n(i.s1)} × ½`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.a * i.s1) < 0.13, hint: () => [note([9.4, 2.4], 'the average of sin² is ½', 14)] },
    { test: (p, i) => Math.abs(p - (i.a * (i.c0 + i.s1 + i.c1 + i.s2)) / 2) < 0.13 && i.c0 + i.c1 + i.s2 !== 0, hint: () => [note([9.4, 2.4], 'other waves average to zero', 14)] },
    { test: (p, i) => Math.abs(p - i.a * i.c0) < 0.13 && i.c0 !== 0, hint: () => [note([9.4, 2.4], 'constant × sine averages out', 14)] },
  ],
}));

// Grow the amplitude: a non-linear f makes Δα bend away from the straight line.
interface FgI { k1: number; k3: number }
const FG_A = 1.4;
const fgF = (i: FgI) => (l: number) => i.k1 * l + i.k3 * l ** 3;
const fgD = (i: FgI) => (A: number) => simpson((t) => fgF(i)(A * Math.sin(2 * PI * t)) * 2 * Math.sin(2 * PI * t), 0, 1, 80);
const FG_L = mkPlot(-1.4, 1.4, -7, 7, 5, 5, -7.6, 0);
const FG_P = mkPlot(0, FG_A, -4, 6, 7, 7, 1.6, -0.7);
const fgTruth = memo((i: FgI) => skT(FG_P, fgD(i)));
P.push(defineProbe<FgI, number[]>({
  id: 'nonholonomic.fourier-steering/amplitude-growth', concept: 'nonholonomic.fourier-steering', pattern: 'sketch-curve',
  prompt: 'Sketch the net change as amplitude grows.', difficulty: 4,
  generate: (r) => ({ k1: r.pick([0.5, 1]), k3: r.pick([-2, -1.5, 1.5, 2]) }),
  scene: (i) => scene2([-9.6, -4.0, 10.2, 5.4],
    ...axesP(FG_L, 'l', 'f(l)', [], [-1, 1]), ...curveP(FG_L, fgF(i), -1.4, 1.4, 'given', 2.5, false, 40),
    txt([-5.1, -3.0], `f = ${i.k1 === 1 ? '' : n(i.k1) + ' '}l ${i.k3 > 0 ? '+' : '−'} ${n(Math.abs(i.k3))} l³`, 'given', 15),
    txt([-5.1, 4.6], 'u₁ = 2 sin 2πt', 'accent', 15), txt([-5.1, 3.9], 'l = A sin 2πt', 'accent', 15),
    ...axesP(FG_P, 'A', 'Δα', [-4, -2, 2, 4, 6], [0.5, 1]),
    seg(FG_P.P(0, 0), FG_P.P(0.5, i.k1 * 0.5), 'accent', 3, true), txt(addP(FG_P.P(0.5, i.k1 * 0.5), [0.2, 0.45]), 'small A', 'accent', 13)),
  widget: () => skW(FG_P),
  truth: (i) => fgTruth(i),
  judge: skShape((i: FgI) => fgTruth(i), 0.7 * (FG_P.Y(1) - FG_P.Y(0))),
  reveal: (i) => curveP(FG_P, fgD(i), 0, FG_A, 'truth', 3, false, 30),
  hints: (i) => [
    [ring(FG_L.P(1, fgF(i)(1)), 0.45)],
    [note([5.1, 5.0], i.k3 > 0 ? 'l³ bends it up' : 'l³ bends it down', 14)],
    [mark(FG_P.P(0.7, fgD(i)(0.7)), n(fgD(i)(0.7), 1))],
    [mark(FG_P.P(FG_A, fgD(i)(FG_A)), n(fgD(i)(FG_A), 1)), note([5.1, -3.6], 'β₁ = k₁A + ¾k₃A³', 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(FG_P, p, 30) - i.k1 * FG_A) < 0.6, hint: () => [note([5.1, -3.6], 'the cube term adds A³', 14)] },
    { test: (p, i) => Math.sign(skV(FG_P, p, 30) - i.k1 * FG_A) === -Math.sign(i.k3), hint: () => [note([5.1, -3.6], 'follow the sign of k₃', 14)] },
  ],
}));

// ═════════════ nonholonomic.hopper-near-chained ═════════════
// With the leg held at l₀ the shifted angle follows α = f(l₀)ψ, so it returns; at l₀ = 0 it never moves.
interface HaI { l0: number }
const HA_F = mkPlot(-0.6, 1.2, -0.6, 0.3, 4.2, 5, -9.6, 0.6);
const HA_S = mkPlot(0, 1, -1, 1, 1.8, 8, 1.4, 3.4);
const HA_A = mkPlot(0, 1, -0.8, 0.8, 5, 8, 1.4, -1.0);
const haF = (i: HaI) => (t: number) => hopF(i.l0) * Math.sin(2 * PI * t);
P.push(defineProbe<HaI, number[]>({
  id: 'nonholonomic.hopper-near-chained/sketch-alpha', concept: 'nonholonomic.hopper-near-chained', pattern: 'sketch-curve',
  prompt: 'Leg held fixed, hip swings. Sketch α.', difficulty: 3,
  generate: (r) => ({ l0: r.pick([0, 0.5, 1, -0.4]) }),
  scene: (i) => scene2([-10.6, -4.4, 10.8, 5.6],
    ...axesP(HA_F, 'l', 'f(l)', [-0.4, -0.2, 0.2], [0, 1]), ...curveP(HA_F, hopF, -0.6, 1.2, 'given', 2.5, false, 40),
    seg(HA_F.P(-0.6, hopF(i.l0)), HA_F.P(i.l0, hopF(i.l0)), 'accent', 1.5, true),
    pt(HA_F.P(i.l0, hopF(i.l0)), 'accent', `l₀ = ${n(i.l0)}`, 6),
    ...hopperEls([-2.4, 2.2], 0, i.l0, 'given', 1), ...curl([-2.4, 2.2], 1.25, 230, 310, 'accent', 'ψ swings'),
    txt([-2.4, -2.4], 'α̇ = f(l) ψ̇', 'given', 17),
    ...axesP(HA_S, 't', 'ψ', [1], []), ...curveP(HA_S, (t) => Math.sin(2 * PI * t), 0, 1, 'accent', 2.5, false, 40),
    ...axesP(HA_A, 't', 'α', [-0.5, 0.5], [0.5, 1])),
  widget: () => skW(HA_A),
  truth: (i) => skT(HA_A, haF(i)),
  judge: skShape((i: HaI) => skT(HA_A, haF(i)), 0.6),
  reveal: (i) => curveP(HA_A, haF(i), 0, 1, 'truth', 3, false, 40),
  hints: (i) => [
    [ring(HA_F.P(i.l0, hopF(i.l0)), 0.35)],
    [note([-2.4, -3.2], `α = f(l₀) ψ`, 15)],
    [mark(HA_A.P(1, 0), 'returns')],
    [mark(HA_A.P(0.25, hopF(i.l0)), n(hopF(i.l0)))],
  ],
  misconceptions: [
    { test: (p) => Math.abs(skV(HA_A, p, 30)) > 0.25, hint: () => [note([5.4, -4.0], 'ψ comes back, so α does', 14)] },
    { test: (p, i) => i.l0 === 0 && skRms(p, skT(HA_A, () => 0)) > 0.2, hint: () => [note([5.4, -4.0], 'f(0) = 0: no change', 14)] },
    { test: (p, i) => i.l0 !== 0 && Math.sign(skV(HA_A, p, 7)) === -Math.sign(hopF(i.l0)), hint: () => [note([5.4, -4.0], 'read the sign of f(l₀)', 14)] },
  ],
}));

// Choice: which way does α turn right now?
type HrCard = 'ccw' | 'cw' | 'still';
interface HrI { l: number; s: number; order: HrCard[] }
const hrRate = (i: HrI) => hopF(i.l) * i.s;
const hrKind = (i: HrI): HrCard => (Math.abs(hrRate(i)) < 1e-6 ? 'still' : hrRate(i) > 0 ? 'ccw' : 'cw');
const hrCard = (kind: HrCard): Scene2 => card([-2.2, -2.4, 2.2, 1.8], ...hopperEls([0, 0.4], 0, 0.3, 'fixed', 0.7),
  ...(kind === 'ccw' ? curl([0, 0.4], 0.95, 20, 160, 'accent') : kind === 'cw' ? curl([0, 0.4], 0.95, 160, 20, 'accent') : [pt([0, 1.4], 'accent', undefined, 5)]),
  txt([0, -1.95], kind === 'ccw' ? 'α grows ↺' : kind === 'cw' ? 'α shrinks ↻' : 'α still', 'given', 18));
P.push(defineProbe<HrI, number>({
  id: 'nonholonomic.hopper-near-chained/rate-sign', concept: 'nonholonomic.hopper-near-chained', pattern: 'pick-picture',
  prompt: 'Which way does α turn right now?', difficulty: 2,
  generate: (r) => ({ l: r.pick([-0.4, 0, 0.5, 0.8]), s: r.sign(), order: perm(r, ['ccw', 'cw', 'still'] as HrCard[]) }),
  scene: (i) => scene2([-6.4, -3.0, 6.4, 3.2],
    ...hopperEls([-2.2, 1.0], 0, i.l, 'given', 1.1),
    seg([-2.75, 1.0 - 0.9 * 1.1], [-1.65, 1.0 - 0.9 * 1.1], 'fixed', 1.5, true), txt([-3.45, 1.0 - 0.9 * 1.1], 'l = 0', 'fixed', 13),
    ...spin([-2.2, 1.0], i.s, 'accent', 0.85, i.s > 0 ? 'ψ̇ > 0' : 'ψ̇ < 0'),
    txt([2.8, 2.4], `l = ${n(i.l)}`, 'given', 20), txt([2.8, 1.5], `u₁ = ψ̇ ${i.s > 0 ? '> 0' : '< 0'}`, 'accent', 20),
    txt([2.8, 0.2], 'α̇ = f(l) u₁', 'given', 18), txt([2.8, -0.7], 'f(l) ≈ −0.64 l', 'given', 18),
    false),
  widget: ({ order }) => ({ k: 'choice', options: order.map(hrCard) }),
  truth: (i) => at(i.order, hrKind(i)),
  reveal: (i) => [...spin([-2.2, 1.0], hrRate(i), 'truth', 1.35), truthText([2.8, -2.0], hrKind(i) === 'still' ? 'α̇ = 0' : `α̇ ${hrRate(i) > 0 ? '> 0' : '< 0'}`, 22)],
  hints: (i) => [
    [box([2.8, 0.2], 3.4, 0.7)],
    [note([2.8, -1.4], `f(l) is ${Math.abs(hopF(i.l)) < 1e-9 ? '0' : hopF(i.l) > 0 ? 'positive' : 'negative'}`, 14)],
    [note([2.8, -2.0], 'sign f × sign u₁', 14)],
    [note([-2.2, 2.55], `${sgnS(hopF(i.l))} × ${sgnS(i.s)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'still' && hrKind(i) !== 'still', hint: () => [note([0, -2.9], 'f(l) ≠ 0 here', 14)] },
    { test: (p, i) => i.order[p] !== 'still' && hrKind(i) === 'still', hint: () => [note([0, -2.9], 'f(0) = 0: no turn', 14)] },
    { test: (p, i) => i.order[p] !== 'still' && hrKind(i) !== 'still' && i.order[p] !== hrKind(i), hint: () => [note([0, -2.9], 'f(l) has the opposite sign to l', 14)] },
  ],
}));

// The shift α = θ + cψ: at l = 0 the body turns back by k(0)ψ, so c = k(0) = md²/(md² + I) keeps α still.
interface HpI { m: number; I: number; d: number }
const HP_POOL: HpI[] = [{ m: 1, I: 1, d: 0.5 }, { m: 1, I: 0.75, d: 0.5 }, { m: 1, I: 0.25, d: 0.5 }, { m: 3, I: 1, d: 1 }];
const hpK = (i: HpI) => (l: number) => (i.m * (l + i.d) ** 2) / (i.I + i.m * (l + i.d) ** 2);
const hpC = (i: HpI) => cl(hpK(i)(0));
const hpTxt = (i: HpI) => `m = ${n(i.m)}, I = ${n(i.I)}, d = ${n(i.d)}`;
const HP_P = mkPlot(0, 1, -1.2, 1.2, 4.4, 7, 2.8, 0.6);
P.push(defineProbe<HpI, number>({
  id: 'nonholonomic.hopper-near-chained/shift-constant', concept: 'nonholonomic.hopper-near-chained', pattern: 'set-value',
  prompt: 'Set c so that α never moves.', difficulty: 3,
  generate: (r) => ({ ...r.pick(HP_POOL) }),
  scene: (i) => scene2([-7.0, -3.6, 11.4, 4.4],
    ...hopperEls([-4.6, 2.6], 0, 0, 'given', 1), ...curl([-4.6, 2.6], 1.25, 235, 305, 'accent', 'ψ swings'), ...curl([-4.6, 2.6], 0.85, 140, 40, 'given'),
    txt([-4.6, 0.75], 'l = 0 held', 'fixed', 13),
    txt([-3.6, -0.3], hpTxt(i), 'accent', 16), txt([-3.6, -1.1], 'θ̇ = −k(l) ψ̇', 'given', 16),
    txt([-3.6, -1.9], 'k(l) = m(l+d)² / (I + m(l+d)²)', 'given', 14), txt([-3.6, -3.0], 'α = θ + c ψ', 'given', 18),
    ...axesP(HP_P, 't', '', [-1, 1], [0.5, 1]),
    ...curveP(HP_P, (t) => Math.sin(2 * PI * t), 0, 1, 'accent', 2.5, false, 50), txt(HP_P.P(0.27, 1.2), 'ψ', 'accent', 16),
    ...curveP(HP_P, (t) => -hpC(i) * Math.sin(2 * PI * t), 0, 1, 'given', 2.5, false, 50), txt(addP(HP_P.P(0.25, -hpC(i)), [0, -0.4]), 'θ', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => hpC(i),
  tolerance: 0.03,
  reveal: (i) => [seg(HP_P.P(0, 0), HP_P.P(1, 0), 'truth', 3.5), txt(addP(HP_P.P(1, 0), [0.6, 0.35]), 'α', 'truth', 16), truthText([9.4, 3.7], `c = ${n(hpC(i))}`, 20)],
  hints: (i) => [
    [box([-3.6, -1.9], 6.4, 0.65)],
    [note([6.3, -2.6], 'θ turns against ψ', 14)],
    [note([6.3, -3.2], 'α̇ = θ̇ + c ψ̇ = 0', 14)],
    [note([-3.6, -2.5], `k(0) = ${n(i.m)}·${n(i.d)}² / (${n(i.m)}·${n(i.d)}² + ${n(i.I)})`, 14)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p) < 0.03, hint: () => [note([6.3, 3.9], 'the body turns at l = 0', 14)] },
    { test: (p, i) => Math.abs(p - (i.m * i.d ** 2) / i.I) < 0.03 && (i.m * i.d ** 2) / i.I <= 1, hint: () => [note([6.3, 3.9], 'divide by md² + I', 14)] },
    { test: (p) => Math.abs(p - 1) < 0.03, hint: () => [note([6.3, 3.9], 'θ turns less than ψ', 14)] },
  ],
}));

// f(l) = k(0) − k(l) ≈ f′(0) l: aim the tangent at l = 0 (world X = 4l, Y = 3f).
const htF = (i: HpI) => (l: number) => hpC(i) - hpK(i)(l);
const htSlope = memo((i: HpI) => cl((htF(i)(1e-5) - htF(i)(-1e-5)) / 2e-5));
const htW = (l: number, f: number): V2 => [4 * l, 3 * f];
P.push(defineProbe<HpI, V2>({
  id: 'nonholonomic.hopper-near-chained/tangent-slope', concept: 'nonholonomic.hopper-near-chained', pattern: 'place-point',
  prompt: 'Aim the tangent of f at l = 0.', difficulty: 3,
  generate: (r) => ({ ...r.pick(HP_POOL) }),
  scene: (i) => scene2([-3.4, -3.6, 10.6, 2.8],
    arr([-2.6, 0], [5.4, 0], 'fixed', undefined, 1.8), arr([0, -2.9], [0, 2.3], 'fixed', undefined, 1.8),
    txt([5.6, -0.4], 'l', 'fixed', 15), txt([0.6, 2.4], 'f(l)', 'fixed', 15),
    ...[-0.5, 0.5, 1].flatMap((l): El2[] => [seg([4 * l, -0.1], [4 * l, 0.1], 'fixed', 1.5), txt([4 * l, -0.42], n(l), 'fixed', 13)]),
    ...[-0.5, 0.5].flatMap((f): El2[] => [seg([-0.1, 3 * f], [0.1, 3 * f], 'fixed', 1.5), txt([-0.5, 3 * f], n(f), 'fixed', 13)]),
    poly(xsOf(-0.6, 1.25, 60).map((l) => clP(htW(l, htF(i)(l)))), 'given', 2.5),
    txt([8.2, 2.0], 'f(l) = k(0) − k(l)', 'given', 16), txt([8.2, 1.2], 'k(l) = m(l+d)² / (I + m(l+d)²)', 'given', 13),
    txt([8.2, 0.2], hpTxt(i), 'accent', 16), txt([8.2, -0.8], 'α̇ ≈ f′(0) l u₁', 'given', 16)),
  widget: () => ({ k: 'point', through: [0, 0], start: [3, 1.2], snap: 0.1 }),
  truth: (i) => clP([3, 3 * 0.75 * htSlope(i)]),
  judge: (p, i) => { if (Math.abs(p[0]) < 0.5) return { ok: false, err: 9 }; const e = Math.abs((p[1] / 3) / (p[0] / 4) - htSlope(i)); return { ok: e <= 0.06, err: e }; },
  reveal: (i) => [seg(htW(-0.5, -0.5 * htSlope(i)), htW(1.2, 1.2 * htSlope(i)), 'truth', 3), truthText([8.2, -2.0], `f′(0) = ${n(htSlope(i))}`, 20)],
  hints: (i) => [
    [ring([0, 0], 0.4), note([-1.4, 0.5], 'f(0) = 0', 14)],
    [nudge([1.2, 1.7], [2.8, 0.5], 'f falls')],
    [seg([0, 0], htW(0.3, htF(i)(0.3)), 'hint', 2.5, true), seg([0, 0], htW(-0.3, htF(i)(-0.3)), 'hint', 2.5, true),
      mark(htW(0.3, htF(i)(0.3))), mark(htW(-0.3, htF(i)(-0.3)))],
    [note([8.2, -2.0], `−2·${n(i.m)}·${n(i.d)}·${n(i.I)} / (${n(i.m * i.d ** 2 + i.I)})²`, 14)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p[0]) >= 0.5 && p[1] / p[0] >= 0, hint: () => [note([8.2, -3.0], 'f falls as l grows', 14)] },
    { test: (p, i) => Math.abs(p[0]) >= 0.5 && Math.abs((p[1] / 3) / (p[0] / 4) - htF(i)(1)) < 0.06, hint: () => [note([8.2, -3.0], 'tangent at 0, not a chord', 14)] },
    { test: (p, i) => Math.abs(p[0]) >= 0.5 && Math.abs((p[1] / 3) / (p[0] / 4) - htSlope(i) / 2) < 0.04, hint: () => [note([8.2, -3.0], 'the square gives a 2', 14)] },
  ],
}));

// ═════════════ nonholonomic.hopper-fourier-flip ═════════════
// Δα = ½ a₁ β₁(a₂): linear in a₁.
const hfD = (a1: number, a2: number) => simpson((t) => hopF((a2 / (2 * PI)) * Math.sin(2 * PI * t)) * a1 * Math.sin(2 * PI * t), 0, 1, 200);
interface HsI { L: number; s: number }
const hsBase = memo((i: HsI) => cl(hfD(4 * PI, 2 * PI * i.L)));
const hsTruth = memo((i: HsI) => cl(hfD(4 * PI * i.s, 2 * PI * i.L)));
P.push(defineProbe<HsI, number>({
  id: 'nonholonomic.hopper-fourier-flip/scale-swing', concept: 'nonholonomic.hopper-fourier-flip', pattern: 'place-point',
  prompt: 'Scale the hip swing. Where does Δα land?', difficulty: 3,
  generate: (r) => ({ L: r.pick([0.3, 0.4]), s: r.pick([2, -1, -2, 0.5, 1.5]) }),
  scene: (i) => scene2([-4.6, -2.0, 4.6, 4.4],
    { k: 'numberline', from: -4, to: 4, step: 0.5, role: 'fixed' }, txt([4.3, -0.55], 'Δα', 'fixed', 15),
    pt([hsBase(i), 0], 'accent', 'before', 7),
    txt([-2.4, 3.8], 'before: a₁ = 4π', 'given', 16), waveGlyph(-3.8, 2.8, 2.8, 0.45, 1, 'given'),
    txt([2.2, 3.8], `after: a₁ × ${n(i.s)}`, 'accent', 16), waveGlyph(0.8, 2.8, 2.8, 0.45 * Math.min(Math.abs(i.s), 2) * Math.sign(i.s), 1, 'accent'),
    txt([0, 1.5], `a₂ = ${n(2 * i.L)}π both`, 'fixed', 15)),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.05, start: 0, display: 'numberline' }),
  truth: (i) => hsTruth(i),
  tolerance: 0.12,
  reveal: (i) => [truthPoint([hsTruth(i), 0], n(hsTruth(i))), truthArrow([hsBase(i), 0.6], [hsTruth(i), 0.6])],
  hints: (i) => [
    [ring([hsBase(i), 0], 0.4)],
    [note([0, 2.1], 'Δα = ½ a₁ β₁(a₂)', 15)],
    [bracket(Math.min(0, hsTruth(i) * 1.3), Math.max(0, hsTruth(i) * 1.3), -1.2)],
    [note([0, -1.7], `× ${n(i.s)}, not × ${n(i.s * i.s)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - hsBase(i) * i.s * i.s) < 0.12 && Math.abs(i.s) !== 1, hint: () => [note([0, -1.7], 'a₁ enters only once', 14)] },
    { test: (p, i) => Math.abs(p + hsTruth(i)) < 0.12, hint: () => [note([0, -1.7], 'keep the scale’s sign', 14)] },
    { test: (p, i) => Math.abs(p - hsBase(i) / i.s) < 0.12 && Math.abs(i.s) !== 1, hint: () => [note([0, -1.7], 'bigger swing, bigger turn', 14)] },
  ],
}));

// Solve for a target turn: Δα is linear in a₁, so the scale is target ÷ (Δα at a₁ = 4π), sign included.
interface HtgI { L: number; tg: number }
const htgBase = (i: HtgI) => hsBase({ L: i.L, s: 1 });
const htgTruth = (i: HtgI) => cl(Number(((i.tg * PI) / htgBase(i)).toFixed(4)));
const htgTxt = (tg: number) => (tg === 0.5 ? 'π/2' : tg === -0.5 ? '−π/2' : tg === 1 ? 'π' : tg === -1 ? '−π' : `${n(tg)}π`);
/** The hopper body turned by ang (rad) about c, leg straight down in the body frame. */
const hopTurned = (c: V2, ang: number, role: Role, dash = false): El2[] => [
  { k: 'body', pose: { t: ang, x: c[0], y: c[1] }, shape: rectPts(-0.6, -0.35, 0.6, 0.35), role, opacity: dash ? 0.15 : 0.55, ...(dash ? { dash } : {}) },
  seg(c, addP(c, rotP([0, -1.2], ang)), role, 3, dash)];
/** An arc arrow of signed size ang (rad) about c, starting straight up. */
const turnArc = (c: V2, r: number, ang: number, role: Role, label?: string): El2[] => {
  const a0 = 90, a1 = 90 + (clamp(ang, -1.95 * PI, 1.95 * PI) / D);
  return Math.abs(ang) < 1e-6 ? [] : curl(c, r, a0, a1, role, label, 2.8);
};
const HTG_C: V2 = [-3.2, 0.4];
P.push(defineProbe<HtgI, number>({
  id: 'nonholonomic.hopper-fourier-flip/target-turn', concept: 'nonholonomic.hopper-fourier-flip', pattern: 'set-value',
  prompt: 'Scale the hip swing to hit this turn.', difficulty: 4,
  generate: (r) => ({ L: r.pick([0.3, 0.4]), tg: r.pick([0.5, -0.5, 1, 2]) }),
  scene: (i) => scene2([-6.4, -3.4, 8.4, 3.6],
    ...hopTurned(HTG_C, 0, 'given'), ...(Math.abs(i.tg) < 2 ? hopTurned(HTG_C, i.tg * PI, 'accent', true) : []),
    ...turnArc(HTG_C, 1.7, i.tg * PI, 'accent', `target ${htgTxt(i.tg)}`),
    txt([3.6, 2.9], 'with a₁ = 4π:', 'given', 16), txt([3.6, 2.2], `Δα = ${n(htgBase(i))}`, 'given', 18),
    txt([3.6, 1.2], `a₂ = ${n(2 * i.L)}π fixed`, 'fixed', 15),
    txt([3.6, 0.1], `target Δα = ${htgTxt(i.tg)}`, 'accent', 18), txt([3.6, -0.9], 'a₁ = s · 4π', 'given', 18),
    seg([2.0, -2.4], [5.2, -2.4], 'fixed', 1), txt([1.3, -2.4], 'u₁', 'fixed', 15)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => htgTruth(i),
  tolerance: 0.08,
  live: (_i, v) => [waveGlyph(2.0, -2.4, 3.2, clamp(0.12 * v, -0.95, 0.95), 1, 'pred', 2.4)],
  reveal: (i) => [...hopTurned(HTG_C, i.tg * PI, 'truth'), ...turnArc(HTG_C, 2.3, htgTruth(i) * htgBase(i), 'truth'),
    truthText([3.6, -1.7], `s = ${n(htgTruth(i))}`, 20)],
  hints: (i) => [
    [box([3.6, 2.55], 3.6, 1.4)],
    [note([-3.2, -2.6], 'Δα ∝ a₁', 15)],
    [note([-3.2, -3.1], Math.sign(htgBase(i)) !== Math.sign(i.tg) ? 'signs differ: s < 0' : 'same sign: s > 0', 14)],
    [note([3.6, -2.95], `s = ${htgTxt(i.tg)} ÷ (${n(htgBase(i))})`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p + htgTruth(i)) < 0.08, hint: () => [note([3.6, 3.4], 'this hopper turns backwards', 14)] },
    { test: (p, i) => Math.abs(htgTruth(i)) > 1.5 && Math.abs(p - Math.sign(htgTruth(i)) * Math.sqrt(Math.abs(htgTruth(i)))) < 0.08, hint: () => [note([3.6, 3.4], 'a₁ enters only once', 14)] },
    { test: (p, i) => Math.abs(p - htgBase(i) / (i.tg * PI)) < 0.08, hint: () => [note([3.6, 3.4], 'target over base', 14)] },
  ],
}));

// Choice: the net turn of one loop in (ψ, l): its orientation sets the sign.
type HfCard = 'ccw' | 'cw' | 'none';
interface HfI { s1: number; s2: number; order: HfCard[] }
const hfNet = memo((i: HfI) => hfD(i.s1 * 2 * PI * 0.8, i.s2 * 2 * PI * 0.35));
const hfLoop = (i: HfI) => (t: number): V2 => [-3.0 + 2.2 * i.s1 * 0.8 * (1 - Math.cos(2 * PI * t)), 4.5 * i.s2 * 0.35 * Math.sin(2 * PI * t)];
const hfCard = (kind: HfCard): Scene2 => card([-2.2, -2.4, 2.2, 1.8], ...hopperEls([0, 0.4], 0, 0.3, 'fixed', 0.7),
  ...(kind === 'ccw' ? curl([0, 0.4], 0.95, 20, 160, 'accent') : kind === 'cw' ? curl([0, 0.4], 0.95, 160, 20, 'accent') : []),
  txt([0, -1.95], kind === 'ccw' ? 'net ↺' : kind === 'cw' ? 'net ↻' : 'no net turn', 'given', 18));
P.push(defineProbe<HfI, number>({
  id: 'nonholonomic.hopper-fourier-flip/flip-sign', concept: 'nonholonomic.hopper-fourier-flip', pattern: 'pick-picture',
  prompt: 'After one loop, which way did α turn?', difficulty: 3,
  generate: (r) => ({ s1: r.sign(), s2: r.sign(), order: perm(r, ['ccw', 'cw', 'none'] as HfCard[]) }),
  scene: (i) => {
    const L = hfLoop(i), pts = xsOf(0, 1, 49).map((t) => clP(L(t)));
    return scene2([-7.0, -3.2, 6.6, 3.4],
      arr([-6.9, 0], [1.4, 0], 'fixed', undefined, 1.5), arr([-3.0, -2.6], [-3.0, 2.8], 'fixed', undefined, 1.5),
      txt([1.6, -0.4], 'ψ', 'fixed', 16), txt([-2.6, 2.9], 'l', 'fixed', 16),
      poly(pts, 'accent', 2.5), arr(clP(L(0.2)), clP(L(0.26)), 'accent', undefined, 3), arr(clP(L(0.7)), clP(L(0.76)), 'accent', undefined, 3),
      pt(clP(L(0)), 'given', 'start', 5),
      txt([3.8, 2.6], `u₁ = ${i.s1 > 0 ? '' : '−'}a₁ sin 2πt`, 'accent', 15), txt([3.8, 1.9], `u₂ = ${i.s2 > 0 ? '' : '−'}a₂ cos 2πt`, 'accent', 15),
      txt([3.8, 0.8], 'α̇ = f(l) ψ̇', 'given', 16), txt([3.8, 0.1], 'f(l) ≈ −0.64 l', 'given', 16), txt([3.8, -1.3], 'a₁, a₂ > 0', 'fixed', 13));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(hfCard) }),
  truth: (i) => at(i.order, hfNet(i) > 0 ? 'ccw' : 'cw'),
  reveal: (i) => {
    const L = hfLoop(i), pts = xsOf(0, 1, 49).map((t) => clP(L(t))), c: V2 = [-3.0 + 1.76 * i.s1, 0];
    return [poly(pts, 'truth', 2, false, true, true), ...spin(c, -i.s1 * i.s2, 'truth', 0.55),
      txt([c[0], -2.75], 'area × (−0.64)', 'truth', 14),
      ...spin([3.8, -2.3], hfNet(i), 'truth', 0.6), truthText([5.3, -2.3], `${n(hfNet(i))} rad`, 16)];
  },
  hints: (i) => [
    [ring(clP(hfLoop(i)(0.25)), 0.45)],
    [note([3.8, -2.0], 'Δα = ∮ f(l) dψ', 14)],
    [note([-1.2, 2.85], i.s2 > 0 ? 'out with l > 0' : 'out with l < 0', 14)],
    [note([3.8, -2.7], `f ${i.s2 > 0 ? '< 0' : '> 0'} going out`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'none', hint: () => [note([-3, -3.0], 'a loop leaves net turn', 14)] },
    { test: (p, i) => i.order[p] !== 'none' && i.order[p] !== (hfNet(i) > 0 ? 'ccw' : 'cw'), hint: () => [note([-3, -3.0], 'f(l) is minus l: flip', 14)] },
  ],
}));

// ═════════════ nonholonomic.car-near-chained ═════════════
type CarQ = 'x' | 'phi' | 'th' | 'y';
const CARQ_TXT: Record<CarQ, string> = { x: 'x', phi: 'φ', th: 'sin θ', y: 'y' };
/** A car card that highlights one of its states. */
function carQCard(kind: CarQ | 'x2', lab = kind === 'x2' ? '2x' : CARQ_TXT[kind]): Scene2 {
  const p: Pz = { x: -1.1, y: -0.75, t: 25 * D }, phi = 30 * D, l = 1.4;
  const front = wpt(p, [l, 0]);
  const hl: El2[] = kind === 'x' ? [arr([-1.9, -1.45], [1.6, -1.45], 'accent', undefined, 3), txt([1.9, -1.1], lab, 'accent', 20)]
    : kind === 'x2' ? [arr([-1.9, -1.35], [1.6, -1.35], 'accent', undefined, 3), arr([-1.9, -1.6], [1.6, -1.6], 'accent', undefined, 3), txt([1.9, -1.0], lab, 'accent', 20)]
    : kind === 'y' ? [arr([2.0, -1.4], [2.0, 1.4], 'accent', undefined, 3), txt([1.55, 1.3], lab, 'accent', 20)]
      : kind === 'th' ? [seg([p.x, p.y], [p.x + 2.3, p.y], 'fixed', 1.4, true), arcE([p.x, p.y], 1.75, 0, 25, 'accent'), arcE([p.x, p.y], 1.8, 0, 25, 'accent'), txt(addP([p.x, p.y], mulP(u(10), 2.6)), lab, 'accent', 18)]
        : [seg(front, addP(front, mulP(u(25), 1.1)), 'fixed', 1.4, true), arcE(front, 0.85, 25, 55, 'accent'), arcE(front, 0.9, 25, 55, 'accent'), txt(addP(front, mulP(u(45), 1.3)), lab, 'accent', 20)];
  return card([-2.3, -1.9, 2.5, 1.8], ...carEls(p, phi, 'given', l, 0.9, 0.3), ...hl);
}
interface CqI { j: number; order: CarQ[] }
const CQ_ORDER: CarQ[] = ['x', 'phi', 'th', 'y'];
P.push(defineProbe<CqI, number>({
  id: 'nonholonomic.car-near-chained/which-state', concept: 'nonholonomic.car-near-chained', pattern: 'pick-picture',
  prompt: 'Which car state plays this chained role?', difficulty: 3,
  promptFor: ({ j }) => `Which car state plays q_${j}?`,
  generate: (r) => ({ j: r.pick([2, 3, 3, 4]), order: perm(r, CQ_ORDER) }),
  scene: ({ j }) => scene2([-7.0, -3.2, 7.0, 3.2],
    txt([-4.3, 2.6], 'chained', 'fixed', 14),
    ...['q̇₁ = v₁', 'q̇₂ = v₂', 'q̇₃ = q₂ v₁', 'q̇₄ = q₃ v₁'].map((s, k): El2 => txt([-4.3, 1.8 - k * 0.8], s, k + 1 === j ? 'accent' : 'given', 18)),
    txt([3.6, 2.6], 'car', 'fixed', 14),
    ...['ẋ = cos θ u₁', 'ẏ = sin θ u₁', 'θ̇ = tan φ u₁ / l', 'φ̇ = u₂'].map((s, k): El2 => txt([3.6, 1.8 - k * 0.8], s, 'given', 17)),
    txt([0, -1.35], 'v₁ = cos θ u₁', 'accent', 15),
    ...carEls({ x: -0.9, y: -2.4, t: 0 }, 10 * D, 'given', 1.2, 0.8, 0.4), txt([1.6, -2.4], 'θ, φ ≈ 0', 'fixed', 14)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((c) => carQCard(c)) }),
  truth: ({ j, order }) => at(order, CQ_ORDER[j - 1]!),
  reveal: ({ j }) => [truthText([0, 2.6], `q${sub(j)} = ${CARQ_TXT[CQ_ORDER[j - 1]!]}`, 22)],
  hints: ({ j }) => [
    [box([-4.3, 1.8 - (j - 1) * 0.8], 2.9, 0.65)],
    [note([0, 1.6], j === 2 ? 'set by v₂ alone' : j === 3 ? 'pushed by φ' : 'pushed by θ', 14)],
    [note([0, 0.9], j === 2 ? 'the steering rate' : j === 3 ? 'θ̇ ≈ φ v₁ / l' : 'ẏ ≈ θ v₁', 14)],
    [note([0, 0.2], j === 2 ? 'φ̇ = u₂' : j === 3 ? '(sin θ)˙ = tan φ v₁/l' : 'ẏ = sin θ · u₁', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'x', hint: () => [note([0, -0.6], 'x is driven directly: q₁', 14)] },
    { test: (p, i) => i.order[p] === 'th' && i.j === 4, hint: () => [note([0, -0.6], 'θ pushes y, so y is last', 14)] },
    { test: (p, i) => i.order[p] === 'phi' && i.j === 3, hint: () => [note([0, -0.6], 'φ is steered: q₂', 14)] },
    { test: (p, i) => i.order[p] === 'y' && i.j !== 4, hint: () => [note([0, -0.6], 'y ends the chain', 14)] },
  ],
}));

// Exact sideways rate at large heading: ẏ = tan θ · ẋ, larger than the chained guess sin θ · ẋ.
interface CtI { th: number }
const CT_V = 2;
P.push(defineProbe<CtI, V2>({
  id: 'nonholonomic.car-near-chained/true-sideways-rate', concept: 'nonholonomic.car-near-chained', pattern: 'place-point',
  prompt: 'Place the tip of the true velocity.', difficulty: 3,
  generate: (r) => ({ th: r.pick([40, 50, 60]) * r.sign() }),
  scene: ({ th }) => {
    const t = th * D;
    return scene2([-1.8, -4.4, 6.2, 4.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      ...carEls({ x: -0.55 * Math.cos(t), y: -0.55 * Math.sin(t), t }, 0, 'given', 0.9, 0.7, 0.5),
      arr([0, 0], [CT_V, 0], 'accent', 'ẋ = v₁ = 2', 2.5),
      arr([0, 0], [CT_V, CT_V * Math.sin(t)], 'accent', undefined, 2), seg([0, 0], [CT_V, CT_V * Math.sin(t)], 'accent', 1, true),
      txt([CT_V + 1.3, CT_V * Math.sin(t)], 'z₃ v₁ guess', 'accent', 14),
      txt([4.6, th > 0 ? -3.6 : 3.6], `θ = ${n(th)}°`, 'given', 18));
  },
  widget: ({ th }) => ({ k: 'point', start: [CT_V + 1, th > 0 ? -2 : 2], snap: 0.1 }),
  truth: ({ th }) => [CT_V, cl(CT_V * Math.tan(th * D))],
  tolerance: 0.22,
  live: (_i, p) => [arr([0, 0], p, 'pred', undefined, 2.5)],
  reveal: ({ th }) => {
    const t = th * D, tip: V2 = [CT_V, CT_V * Math.tan(t)], side = th > 0 ? 1 : -1;
    return [truthArrow([0, 0], tip, `${n(tip[1])}`), seg(tip, [CT_V, 0], 'truth', 1.5, true),
      truthText(addP(mulP(tip, 0.5), mulP(rotP(u(th), 90 * D), 0.55 * side)), `u₁ = ${n(CT_V / Math.cos(t))}`, 15),
      truthText([CT_V + 1.0, -0.45 * side], 'x-shadow v₁', 13)];
  },
  hints: ({ th }) => [
    [ring([0, 0], 0.6)],
    [nudge([0.3, 0.3 * Math.tan(th * D)], [1.2, 1.2 * Math.tan(th * D)], 'along heading')],
    [seg([CT_V, -4.2], [CT_V, 4.2], 'hint', 2, true), note([CT_V + 0.6, th > 0 ? -1.0 : 1.0], 'ẋ stays 2', 14)],
    [seg([0, 0], [4.4 * Math.cos(th * D), 4.4 * Math.sin(th * D)], 'hint', 2, true)],
  ],
  misconceptions: [
    { test: (p, { th }) => Math.hypot(p[0] - CT_V, p[1] - CT_V * Math.sin(th * D)) < 0.25, hint: () => [note([4.6, 0.6], 'that is the approximation', 14)] },
    { test: (p, { th }) => Math.hypot(p[0] - CT_V * Math.cos(th * D), p[1] - CT_V * Math.sin(th * D)) < 0.25, hint: () => [note([4.6, 0.6], 'x-speed must stay v₁', 14)] },
  ],
}));

// ═════════════ nonholonomic.car-sinusoid-maneuver ═════════════
// The near-chained car z = (x, φ, sin θ, y) is parked in three phases: constant inputs, a 1 : 1 sine pair, a 1 : 2 pair.
type Ph = 'A' | 'B' | 'C';
const CQ_PLAIN: Record<CarQ, string> = { x: 'x', phi: 'φ', th: 'θ', y: 'y' };
const PA_S = [-5.9, 0, 0, -0.4];
interface PaI { ph: Ph; g: number[]; order: CarQ[] }
const paRuns = memo((g: number[]) => {
  const A = traj(chained(4, () => g[0]! - PA_S[0]!, () => g[1]! - PA_S[1]!), PA_S, 1, 200), zA = A[200]!;
  const bB = 2 * (g[2]! - zA[2]!), B = traj(chained(4, (t) => 2 * PI * Math.sin(2 * PI * t), (t) => bB * Math.cos(2 * PI * t)), zA, 1, 200), zB = B[200]!;
  const bC = 8 * (g[3]! - zB[3]!), C = traj(chained(4, (t) => 2 * PI * Math.sin(2 * PI * t), (t) => bC * Math.cos(4 * PI * t)), zB, 1, 200);
  return { A, B, C } as Record<Ph, number[][]>;
});
const PH_IX: Record<Ph, number> = { A: 0, B: 1, C: 2 };
const paEnd = (i: PaI) => paRuns(i.g)[i.ph][200]!;
const paStart = (i: PaI) => paRuns(i.g)[i.ph][0]!;
/** States already at the goal after the asked phase (from the simulation). */
const paDone = (i: PaI): CarQ[] => CQ_ORDER.filter((_, j) => Math.abs(paEnd(i)[j]! - i.g[j]!) < 1e-3);
const paPose = (z: readonly number[]): Pz => ({ x: z[0]!, y: z[3]!, t: Math.asin(clamp(z[2]!, -0.99, 0.99)) });
const paPath = (run: readonly number[][], role: Role, width = 2): El2 => poly(run.filter((_, k) => k % 5 === 0).map((z): V2 => clP([z[0]!, z[3]!])), role, width, true);
/** The asked phase's inputs as two glyphs (flat lines for constants). */
const PA_GX = 3.4;
const paGlyph = (ph: Ph, which: 1 | 2, y: number): El2 => (ph === 'A'
  ? poly([[PA_GX - 1.3, y + (which === 1 ? 0.35 : -0.25)], [PA_GX + 1.3, y + (which === 1 ? 0.35 : -0.25)]], 'accent', 2.4)
  : waveGlyph(PA_GX - 1.3, y, 2.6, 0.4, which === 1 ? 1 : ph === 'B' ? 1 : 2, 'accent', 2.2, which === 2));
const PA_TXT: Record<Ph, [string, string]> = { A: ['v₁ constant', 'v₂ constant'], B: ['v₁ = a sin 2πt', 'v₂ = b cos 2πt'], C: ['v₁ = a sin 2πt', 'v₂ = b cos 4πt'] };
const PA_GY: [number, number] = [1.9, -0.1];
const paGauge = (j: number): V2 => [1.9 + j * 1.25, -2.4];
P.push(defineProbe<PaI, number[]>({
  id: 'nonholonomic.car-sinusoid-maneuver/after-phase', concept: 'nonholonomic.car-sinusoid-maneuver', pattern: 'pick-picture',
  prompt: 'After these inputs, which states are done?', difficulty: 3,
  generate: (r) => ({ ph: r.pick(['A', 'B', 'C'] as Ph[]), g: [-2.2, r.pick([-0.25, 0.25]), Math.sin(r.pick([-12, 12]) * D), r.pick([-1.4, 1.0])], order: perm(r, CQ_ORDER) }),
  scene: (i) => {
    const runs = paRuns(i.g), k = PH_IX[i.ph], z0 = paStart(i);
    return scene2([-7.4, -3.2, 7.4, 3.2],
      ...carEls(paPose(PA_S), PA_S[1]!, 'fixed', 1.3, 0.8, 0.25), txt([PA_S[0]!, PA_S[3]! - 0.9], 'start', 'fixed', 13),
      ...carEls(paPose(i.g), i.g[1]!, 'fixed', 1.3, 0.8, 0.12), txt([i.g[0]! + 0.4, i.g[3]! + (i.g[3]! > 0 ? 0.9 : -0.9)], 'goal', 'fixed', 14),
      ...(['A', 'B', 'C'] as Ph[]).slice(0, k).map((q) => paPath(runs[q], 'fixed', 1.6)),
      ...carEls(paPose(z0), z0[1]!, 'given', 1.3, 0.8, 0.55),
      txt([PA_GX, 2.8], 'next inputs', 'fixed', 14),
      txt([PA_GX + 2.6, PA_GY[0]], PA_TXT[i.ph][0], 'accent', 15), paGlyph(i.ph, 1, PA_GY[0]),
      txt([PA_GX + 2.6, PA_GY[1]], PA_TXT[i.ph][1], 'accent', 15), paGlyph(i.ph, 2, PA_GY[1]),
      txt([PA_GX + 1.9, -0.85], 'z = (x, φ, sin θ, y)', 'fixed', 13),
      ...CQ_ORDER.map((c, j): El2 => txt(addP(paGauge(j), [0, -0.55]), CQ_PLAIN[c], 'given', 15)),
      seg([paGauge(0)[0] - 0.5, paGauge(0)[1]], [paGauge(3)[0] + 0.5, paGauge(3)[1]], 'fixed', 1.2));
  },
  widget: ({ order }) => ({ k: 'pick', options: order.map((c) => carQCard(c, CQ_PLAIN[c])) }),
  truth: (i) => i.order.map((c, k) => (paDone(i).includes(c) ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => {
    const e = paEnd(i), sc = [0.5, 2, 2, 0.6];
    return [paPath(paRuns(i.g)[i.ph], 'truth', 2.2), ...carEls(paPose(e), e[1]!, 'truth', 1.3, 0.8, 0.35),
      ...CQ_ORDER.flatMap((_, j): El2[] => { const d = Math.abs(e[j]! - i.g[j]!), c = paGauge(j);
        return d < 1e-3 ? [pt(c, 'truth', undefined, 6), truthText(addP(c, [0, 0.4]), '✓', 15)] : [rect(c[0] - 0.25, c[1], c[0] + 0.25, c[1] + Math.min(0.95, 0.25 + d * sc[j]!), 'fixed', true, 1.5)]; })];
  },
  hints: (i) => {
    const gl = (w: 1 | 2): V2 => [PA_GX + 1.4, (w === 1 ? PA_GY[0] : PA_GY[1]) + 0.1];
    return [
      [box([PA_GX + 1.3, 0.9], 5.6, 2.8)],
      [note([PA_GX + 1.3, 2.5], i.ph === 'A' ? 'constants just push' : 'sines come back', 14)],
      [note([-3.0, 2.6], i.ph === 'A' ? 'v₁ → x, v₂ → φ' : i.ph === 'B' ? 'ratio 1 : 1' : 'ratio 1 : 2', 14)],
      i.ph === 'A' ? [nudge(gl(1), addP(paGauge(0), [0, 0.15])), nudge(gl(2), addP(paGauge(1), [0, 0.15]))]
        : [nudge(gl(2), addP(paGauge(i.ph === 'B' ? 2 : 3), [0, 0.15])), note(addP(paGauge(i.ph === 'B' ? 2 : 3), [0.75, 0.75]), 'drifts', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ph !== 'A' && !p.some((k) => i.order[k] === 'x' || i.order[k] === 'phi'), hint: () => [note([-3.0, -2.8], 'sines return x and φ', 14)] },
    { test: (p, i) => p.length < paDone(i).length, hint: () => [note([-3.0, -2.8], 'earlier states stay done', 14)] },
    { test: (p, i) => p.length > paDone(i).length, hint: () => [note([-3.0, -2.8], 'deeper states come later', 14)] },
  ],
}));


interface PsI { s: 'x' | 'phi'; A: number; q0: number }
const PS_U = mkPlot(0, 1, -1, 1, 1.6, 9, 0, 4.4);
const PS_P = mkPlot(0, 1, -3, 3, 6, 9, 0, 0);
const psF = (i: PsI) => (t: number) => (i.s === 'x' ? i.q0 + i.A * (1 - Math.cos(2 * PI * t)) : i.q0 + i.A * Math.sin(4 * PI * t));
P.push(defineProbe<PsI, number[]>({
  id: 'nonholonomic.car-sinusoid-maneuver/sketch-last-phase', concept: 'nonholonomic.car-sinusoid-maneuver', pattern: 'sketch-curve',
  prompt: 'Sketch this state during the last phase.', difficulty: 3,
  promptFor: ({ s }) => `Sketch ${s === 'x' ? 'x' : 'φ'} during the last phase.`,
  generate: (r) => { const s = r.pick(['x', 'phi'] as const); return s === 'x' ? { s, A: r.pick([0.8, 1.2]), q0: r.pick([-1.5, -1]) } : { s, A: r.pick([1, 1.4]), q0: r.pick([-0.5, 0, 0.5]) }; },
  scene: (i) => scene2([-1.6, -3.9, 13.6, 7.2],
    ...curveP(PS_U, i.s === 'x' ? (t) => Math.sin(2 * PI * t) : (t) => Math.cos(4 * PI * t), 0, 1, 'accent', 2.5, false, 50), seg([0, 4.4], [9, 4.4], 'fixed', 1.2),
    txt([4.5, 6.6], i.s === 'x' ? `v₁ = ${n(2 * i.A)}π sin 2πt` : `v₂ = ${n(4 * i.A)}π cos 4πt`, 'accent', 16),
    txt([11.4, 4.4], i.s === 'x' ? 'ẋ = v₁' : 'φ̇ = v₂', 'given', 17),
    txt([11.4, 1.0], 'phase C', 'fixed', 14), txt([11.4, 0.3], 'moves y', 'fixed', 14),
    ...axesP(PS_P, 't', i.s === 'x' ? 'x' : 'φ', [-3, -2, -1, 1, 2, 3], [0, 0.5, 1]),
    pt(PS_P.P(0, i.q0), 'given', 'start')),
  widget: () => skW(PS_P),
  truth: (i) => skT(PS_P, psF(i)),
  judge: skShape((i: PsI) => skT(PS_P, psF(i)), 0.72),
  reveal: (i) => curveP(PS_P, psF(i), 0, 1, 'truth', 3, false, 60),
  hints: (i) => [
    [ring(PS_P.P(0, i.q0), 0.4)],
    [note([11.4, 3.4], i.s === 'x' ? 'rises while v₁ > 0' : 'rises while v₂ > 0', 14)],
    [mark(PS_P.P(1, i.q0), 'back here')],
    [mark(i.s === 'x' ? PS_P.P(0.5, i.q0 + 2 * i.A) : PS_P.P(0.125, i.q0 + i.A), n(i.s === 'x' ? i.q0 + 2 * i.A : i.q0 + i.A))],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(PS_P, p, 30) - i.q0) > 0.7, hint: () => [note([11.4, -1.8], 'every sinusoid integrates to 0', 14)] },
    { test: (p, i) => i.s === 'x' && skV(PS_P, p, 15) < i.q0 + 0.3, hint: () => [note([11.4, -1.8], 'v₁ > 0 first: x rises', 14)] },
    { test: (p, i) => { const t = skT(PS_P, psF(i)), sd = (v: number[]) => { const m = v.reduce((x, y) => x + y, 0) / v.length; return Math.sqrt(v.reduce((x, y) => x + (y - m) ** 2, 0) / v.length); }; return sd(p) < 0.4 * sd(t); },
      hint: (i) => [note([11.4, -1.8], i.s === 'x' ? 'x goes out and back' : 'φ swings twice, then returns', 14)] },
  ],
}));

// ═════════════ nonholonomic.lissajous-bracket ═════════════
// u₁ = sin 2πt, u₂ = cos 2π·m·t on a chain: each level down mixes the frequency one step lower, so (q₁, q_j)
// draws m + 2 − j loops, and the state where it reaches zero drifts (an open curve).
interface LcI { m: number; j: number; order: string[] }
const lcRun = memo((m: number) => traj(chained(m + 2, (t) => 2 * PI * Math.sin(2 * PI * t), (t) => 2 * PI * m * Math.cos(2 * PI * m * t)), Array(m + 2).fill(0), 1, 800).filter((_, k) => k % 4 === 0));
const lcPts = (i: { m: number; j: number }): V2[] => lcRun(i.m).map((q): V2 => [q[0]!, q[i.j - 1]!]);
/**
 * 'open' when the state does not come back, otherwise the loop count (self-crossings + 1), from the simulation.
 * q₁ = 1 − cos 2πt retraces the same q₁ values on the way back (t ↔ 1 − t), so the outgoing and returning branches
 * cross exactly where q_j(t) − q_j(1 − t) changes sign (the two cusps at the ends are not crossings).
 */
const lcKind = memo((i: { m: number; j: number }): string => {
  const R = lcRun(i.m), N = R.length - 1, ys = R.map((q) => q[i.j - 1]!), span = Math.max(...ys) - Math.min(...ys);
  if (Math.abs(ys[N]! - ys[0]!) > 1e-3 * Math.max(span, 1e-6)) return 'open';
  let c = 0, last = 0;
  for (let k = Math.ceil(N * 0.02); k <= Math.floor(N * 0.48); k++) {
    const g = ys[k]! - ys[N - k]!;
    if (Math.abs(g) < 1e-6 * span) continue;
    const s = Math.sign(g); if (last !== 0 && s !== last) c++; last = s;
  }
  return String(c + 1);
});
const LC_ALL = ['1', '2', '3', '4', 'open'];
const lcCard = (kind: string): Scene2 => {
  const pts = kind === 'open' ? ltNorm(lcPts({ m: 2, j: 4 })) : ltNorm(xsOf(0, 1, 121).map((t): V2 => [1 - Math.cos(2 * PI * t), Math.sin(2 * PI * Number(kind) * t)]));
  const sc = pts.map((p): V2 => [p[0], p[1] * 0.8 + 0.2]);
  return card([-1.9, -1.7, 1.9, 1.4], poly(sc, 'given', 2.5), pt(sc[0]!, 'accent', undefined, 5), pt(sc[sc.length - 1]!, 'given', undefined, 4),
    txt([0, -1.35], kind === 'open' ? 'open' : kind === '1' ? '1 loop' : `${kind} loops`, 'given', 15));
};
const LC_BOX: Box4 = [1.0, -3.0, 7.0, 0.4];
const lcMain = (i: { m: number; j: number }, role: Role, width = 3): El2[] => {
  const P = ltNorm(lcPts(i)).map((p): V2 => clP([LC_BOX[0] + ((p[0] + 1.5) / 3) * (LC_BOX[2] - LC_BOX[0]), LC_BOX[1] + ((p[1] + 1) / 2) * (LC_BOX[3] - LC_BOX[1])]));
  return [poly(P, role, width), pt(P[0]!, role, undefined, 6), pt(P[P.length - 1]!, role, undefined, 5)];
};
const LC_EQ = (k: number) => (k === 1 ? 'q̇₁ = u₁' : k === 2 ? 'q̇₂ = u₂' : `q̇${sub(k)} = q${sub(k - 1)} u₁`);
const LC_P = mkPlot(0, 1, -1, 1, 2.2, 3.2, 8.9, -1.9);
P.push(defineProbe<LcI, number>({
  id: 'nonholonomic.lissajous-bracket/count-loops', concept: 'nonholonomic.lissajous-bracket', pattern: 'pick-picture',
  prompt: 'How many loops does this state pair trace?', difficulty: 4,
  promptFor: ({ j }) => `How many loops does (q₁, q${sub(j)}) trace?`,
  generate: (r) => {
    const m = r.pick([2, 3, 4]), j = r.int(2, m + 2), t = lcKind({ m, j });
    const wrong = r.shuffle(LC_ALL.filter((k) => k !== t && k !== String(m) && k !== 'open'));
    const opts = [t, ...[String(m), 'open'].filter((k) => k !== t), ...wrong].slice(0, 4);
    return { m, j, order: r.shuffle(opts) };
  },
  scene: ({ m, j }) => scene2([-0.6, -4.1, 12.8, 4.6],
    txt([0.3, 3.9], 'u₁', 'accent', 17), waveGlyph(0.8, 3.6, 2.8, 0.45, 1, 'accent'), seg([0.8, 3.6], [3.6, 3.6], 'fixed', 1),
    txt([4.6, 3.9], 'u₂', 'accent', 17), waveGlyph(5.1, 3.6, 2.8, 0.45, m, 'accent', 2.2, true), seg([5.1, 3.6], [7.9, 3.6], 'fixed', 1),
    txt([4.3, 2.6], 'one period', 'fixed', 13),
    ...Array.from({ length: m + 2 }, (_, c): El2 => txt([10.8, 3.9 - c * 0.62], LC_EQ(c + 1), c === 0 || c + 1 === j ? 'accent' : 'given', 15)),
    arr([LC_BOX[0], LC_BOX[1] - 0.2], [LC_BOX[2] + 0.4, LC_BOX[1] - 0.2], 'fixed', undefined, 1.5), arr([LC_BOX[0] - 0.2, LC_BOX[1] - 0.2], [LC_BOX[0] - 0.2, LC_BOX[3] + 0.5], 'fixed', undefined, 1.5),
    txt([LC_BOX[2] + 0.7, LC_BOX[1] - 0.5], 'q₁', 'fixed', 15), txt([LC_BOX[0] - 0.6, LC_BOX[3] + 0.4], `q${sub(j)}`, 'fixed', 15),
    txt([4.0, 1.4], `trace (q₁, q${sub(j)})`, 'given', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(lcCard) }),
  truth: (i) => at(i.order, lcKind(i)),
  reveal: (i) => [...lcMain(i, 'truth'), truthText([4.0, 0.9], lcKind(i) === 'open' ? 'open: drifts' : lcKind(i) === '1' ? '1 loop' : `${lcKind(i)} loops`, 18)],
  hints: ({ m, j }) => [
    [box([6.5, 3.6], 3.2, 1.2), note([6.5, 2.6], 'count its cycles', 14)],
    [note([10.8, 3.9 - (m + 2) * 0.62], 'each level: −1', 14)],
    [...axesP(LC_P, 't', `q${sub(j)}`), ...curveP(LC_P, (t) => { const R = lcRun(m), v = R[clamp(Math.round(t * (R.length - 1)), 0, R.length - 1)]![j - 1]!, ys = R.map((q) => q[j - 1]!); const s = Math.max(...ys.map(Math.abs), 1e-6); return v / s; }, 0, 1, 'hint', 2.2, false, 100)],
    [note([10.6, -3.6], m + 2 - j > 0 ? `q${sub(j)}: ${m + 2 - j} slow cycle${m + 2 - j > 1 ? 's' : ''}` : `q${sub(j)}: no cycle left`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === String(i.m) && i.j !== 2, hint: (i) => [note([4.0, 1.9], `that counts q₂, not q${sub(i.j)}`, 14)] },
    { test: (p, i) => i.order[p] === 'open' && lcKind(i) !== 'open', hint: (i) => [note([4.0, 1.9], `q${sub(i.j)} comes back here`, 14)] },
    { test: (p, i) => i.order[p] !== 'open' && lcKind(i) === 'open', hint: (i) => [note([4.0, 1.9], `q${sub(i.j)} does not return`, 14)] },
  ],
}));

// Which picture is the trace of a state pair during the 1 : 2 phase? Drifting states leave it open.
type LtCard = 'truth' | 'toggle' | 'ellipse' | 'other';
type LtPair = '12' | '14' | '24';
interface LtI { pair: LtPair; order: LtCard[] }
const LT_RUN = (() => traj(chained(4, (t) => 2 * PI * Math.sin(2 * PI * t), (t) => 4 * PI * Math.cos(4 * PI * t)), [0, 0, 0, 0], 1, 400).filter((_, k) => k % 5 === 0))();
const ltRaw = (pair: LtPair, c: LtCard): V2[] => {
  const N = LT_RUN.length - 1, ix = Number(pair[0]) - 1, iy = Number(pair[1]) - 1;
  const base = LT_RUN.map((q): V2 => [q[ix]!, q[iy]!]);
  if (c === 'truth') return base;
  if (c === 'toggle') {
    const d = base[N]![1] - base[0]![1], ys = base.map((p) => p[1]), span = Math.max(...ys) - Math.min(...ys);
    return base.map((p, k): V2 => [p[0], Math.abs(d) > 1e-3 ? p[1] - (d * k) / N : p[1] + (0.9 * span * k) / N]);
  }
  const m = c === 'ellipse' ? 1 : 3;
  return xsOf(0, 1, N + 1).map((t): V2 => [1 - Math.cos(2 * PI * t), Math.sin(2 * PI * m * t)]);
};
const ltNorm = (pts: readonly V2[]): V2[] => {
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  return pts.map((p): V2 => clP([-1.5 + (3 * (p[0] - x0)) / Math.max(1e-6, x1 - x0), -1.0 + (2 * (p[1] - y0)) / Math.max(1e-6, y1 - y0)]));
};
const ltCard = (pair: LtPair, c: LtCard): Scene2 => {
  const pts = ltNorm(ltRaw(pair, c));
  return card([-1.9, -1.4, 1.9, 1.4], poly(pts, 'given', 2.5), pt(pts[0]!, 'accent', undefined, 5), pt(pts[pts.length - 1]!, 'given', undefined, 4));
};
P.push(defineProbe<LtI, number>({
  id: 'nonholonomic.lissajous-bracket/which-trace', concept: 'nonholonomic.lissajous-bracket', pattern: 'pick-picture',
  prompt: 'Which picture traces this state pair?', difficulty: 4,
  promptFor: ({ pair }) => `Which picture traces (q_${pair[0]}, q_${pair[1]})?`,
  generate: (r) => ({ pair: r.pick(['12', '14', '24'] as LtPair[]), order: perm(r, ['truth', 'toggle', 'ellipse', 'other'] as LtCard[]) }),
  scene: ({ pair }) => scene2([-0.6, -5.2, 11.6, 3.6],
    txt([2.2, 3.0], 'u₁ = a sin 2πt', 'accent', 16), waveGlyph(0.8, 1.9, 2.8, 0.45, 1, 'accent'),
    txt([7.2, 3.0], 'u₂ = b cos 4πt', 'accent', 16), waveGlyph(5.8, 1.9, 2.8, 0.45, 2, 'accent', 2.2, true),
    ...['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₂ u₁', 'q̇₄ = q₃ u₁'].map((s, k): El2 => txt([1.4 + k * 2.6, 0.0], s, pair.includes(String(k + 1)) ? 'accent' : 'given', 16)),
    txt([5.0, -1.4], `trace (q${sub(Number(pair[0]))}, q${sub(Number(pair[1]))})`, 'given', 18), txt([5.0, -2.1], 'violet dot: start', 'fixed', 13)),
  widget: ({ pair, order }) => ({ k: 'choice', options: order.map((c) => ltCard(pair, c)) }),
  truth: ({ order }) => at(order, 'truth'),
  reveal: ({ pair }) => {
    const P = ltNorm(ltRaw(pair, 'truth')).map((p): V2 => clP([5.0 + p[0] * 1.2, -4.0 + p[1] * 0.95])), s0 = P[0]!, s1 = P[P.length - 1]!;
    return [poly(P, 'truth', 3), pt(s0, 'truth', undefined, 6), pt(s1, 'truth', undefined, 5),
      ...(pair === '12' ? [] : [seg([3.4, s0[1]], [3.4, s1[1]], 'truth', 2.5), seg([3.4, s0[1]], s0, 'truth', 1, true), seg([3.4, s1[1]], s1, 'truth', 1, true), txt([2.8, (s0[1] + s1[1]) / 2], 'gap', 'truth', 14)]),
      truthText([9.6, -1.4], pair === '12' ? 'closed, 2 lobes' : 'open: q₄ drifts', 18)];
  },
  hints: ({ pair }) => [
    [box([7.2, 3.0], 3.4, 0.6)],
    [note([9.6, -0.8], pair === '12' ? 'q₁, q₂ return' : 'q₄ drifts', 14), ...(pair === '12' ? [] : [waveGlyph(8.5, 0.75, 1.4, 0.25, 0, 'hint', 2.2)])],
    [note([9.6, -1.5], pair === '12' ? 'closed curve' : 'ends apart', 14)],
    [note([9.6, -2.2], pair === '12' ? '1 : 2 → figure 8' : 'start ≠ end', 14)],
  ],
  misconceptions: optMis<LtI>(['toggle', 'ellipse', 'other'], () => 'truth', (i, kind) => [note([5.0, -2.5],
    kind === 'toggle' ? (i.pair === '12' ? 'both states come back' : 'q₄ does not come back') : kind === 'ellipse' ? 'that is a 1 : 1 ratio' : 'count the frequency ratio', 14)]),
}));

// ═════════════ nonholonomic.chained-conversion-problem ═════════════
const LET = ['x', 'y', 'z', 'w', 's'] as const;
const DOT: Record<string, string> = { x: 'ẋ', y: 'ẏ', z: 'ż', w: 'ẇ', s: 'ṡ' };
interface OvI { nn: number; names: string[]; drive: 1 | 2; lines: number[]; ids: number[] }
const ovEq = (i: OvI, k: number) => {
  const d = `u${sub(i.drive)}`, o = `u${sub(3 - i.drive)}`, v = i.names[k]!;
  return k === 0 ? `${DOT[v]} = ${d}` : k === 1 ? `${DOT[v]} = ${o}` : `${DOT[v]} = ${i.names[k - 1]} ${d}`;
};
P.push(defineProbe<OvI, number[]>({
  id: 'nonholonomic.chained-conversion-problem/order-variables', concept: 'nonholonomic.chained-conversion-problem', pattern: 'order-steps',
  prompt: 'Order the variables as q₁, q₂, … of a chain.', difficulty: 3,
  generate: (r) => {
    const nn = r.int(4, 5), names = r.shuffle([...LET]).slice(0, nn);
    return { nn, names, drive: r.pick([1, 2] as const), lines: r.shuffle(Array.from({ length: nn }, (_, k) => k)), ids: scramble(r, nn) };
  },
  scene: (i) => scene2([-0.6, -3.2, 12.6, 3.4],
    ...i.lines.map((k, row): El2 => txt([2.2, 2.6 - row * 1.0], ovEq(i, k), 'given', 20)),
    ...Array.from({ length: i.nn }, (_, c): El2[] => [
      rect(5.6 + c * 1.45 - 0.5, -0.4, 5.6 + c * 1.45 + 0.5, 0.4, 'fixed', false, 1.5),
      txt([5.6 + c * 1.45, -0.8], `q${sub(c + 1)}`, 'fixed', 15),
      ...(c > 0 ? [arr([5.6 + c * 1.45 - 0.95, 0], [5.6 + c * 1.45 - 0.55, 0], 'fixed', undefined, 1.5)] : []),
    ]).flat(),
    txt([8.5, 1.6], 'q̇₁ = v₁, q̇₂ = v₂', 'fixed', 15), txt([8.5, 1.0], 'q̇ₖ = qₖ₋₁ v₁', 'fixed', 15)),
  widget: (i) => ({ k: 'order', tiles: i.ids.map((k) => i.names[k]!) }),
  truth: (i) => Array.from({ length: i.nn }, (_, j) => i.ids.indexOf(j)),
  reveal: (i) => i.names.map((v, c) => truthText([5.6 + c * 1.45, 0], v, 22)),
  hints: (i) => [
    [box([2.2, 2.6 - i.lines.indexOf(0) * 1.0], 2.8, 0.8), box([2.2, 2.6 - i.lines.indexOf(1) * 1.0], 2.8, 0.8)],
    [note([8.5, -1.6], `u${sub(i.drive)} multiplies: v₁`, 14)],
    [note([8.5, -2.2], 'q₃ is pushed by q₂', 14)],
    [txt([5.6, 0.75], i.names[0]!, 'hint', 18), txt([5.6 + 1.45, 0.75], i.names[1]!, 'hint', 18)],
  ],
  misconceptions: [
    { test: (p, i) => i.ids[p[0]!] === 1 && i.ids[p[1]!] === 0, hint: () => [note([8.5, -2.8], 'q₁’s input does the pushing', 14)] },
    { test: (p, i) => i.ids[p[0]!] === i.nn - 1, hint: () => [note([8.5, -2.8], 'chains start at an input', 14)] },
  ],
}));

const CH_POOL: { eq: [string, string, string]; ok: boolean }[] = [
  { eq: ['ẋ = u₁', 'ẏ = u₂', 'ż = y u₁'], ok: true },
  { eq: ['ẋ = u₂', 'ẏ = u₁', 'ż = y u₂'], ok: true },
  { eq: ['ẋ = u₁', 'ẏ = u₂', 'ż = x u₂'], ok: true },
  { eq: ['ẏ = u₁', 'ż = u₂', 'ẋ = z u₁'], ok: true },
  { eq: ['ẋ = u₁', 'ẏ = u₂', 'ż = x u₁'], ok: false },
  { eq: ['ẋ = u₁', 'ẏ = u₂', 'ż = y² u₁'], ok: false },
  { eq: ['ẋ = u₁', 'ẏ = u₂', 'ż = u₁ + u₂'], ok: false },
  { eq: ['ẋ = u₁', 'ẏ = x u₂', 'ż = y u₁'], ok: false },
];
interface PcI { ids: number[] }
/** Hint 4: the reason for the first not-chainable card that is actually shown, named by its letter. */
const PC_WHY: Record<number, string> = { 4: 'ż = x ẋ: stuck', 5: 'y² not a state', 6: 'u₁ + u₂ mixes inputs', 7: 'ẏ needs u₂ alone' };
const pcBad = (ids: readonly number[]): El2[] => { const c = ids.findIndex((k) => !CH_POOL[k]!.ok); return [note([0, -1.85], `${'ABCD'[c]}: ${PC_WHY[ids[c]!]}`, 14)]; };
const chCard = (k: number): Scene2 => card([-2.0, -1.7, 2.0, 1.7], ...CH_POOL[k]!.eq.map((s, r): El2 => txt([0, 0.95 - r * 0.95], s, 'given', 20)));
P.push(defineProbe<PcI, number[]>({
  id: 'nonholonomic.chained-conversion-problem/pick-chainable', concept: 'nonholonomic.chained-conversion-problem', pattern: 'pick-picture',
  prompt: 'Pick every system that is chained after renaming.', difficulty: 3,
  generate: (r) => {
    const oks = r.shuffle([0, 1, 2, 3]), bads = r.shuffle([4, 5, 6, 7]), m = r.int(1, 3);
    return { ids: r.shuffle([...oks.slice(0, m), ...bads.slice(0, 4 - m)]) };
  },
  scene: () => scene2([-4.6, -2.0, 4.6, 2.4],
    txt([0, 1.8], 'chained form', 'fixed', 15),
    txt([-2.8, 0.8], 'q̇₁ = v₁', 'given', 20), txt([0, 0.8], 'q̇₂ = v₂', 'given', 20), txt([2.8, 0.8], 'q̇₃ = q₂ v₁', 'given', 20),
    txt([0, -0.6], 'renaming only', 'fixed', 14), txt([0, -1.3], 'no new coordinates', 'fixed', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map(chCard) }),
  truth: ({ ids }) => ids.map((k, i) => (CH_POOL[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([0, -1.85], ids.map((k, i) => (CH_POOL[k]!.ok ? 'ABCD'[i] : '')).filter(Boolean).join(' · '), 22)],
  hints: ({ ids }) => [
    [box([2.8, 0.8], 2.6, 0.7)],
    [note([2.8, 1.6], 'other state × v₁', 14)],
    [note([-2.8, 1.6], `${ids.filter((k) => CH_POOL[k]!.ok).length} of 4 fit`, 14)],
    pcBad(ids),
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => CH_POOL[ids[i]!]!.eq[2] === 'ż = x u₁'), hint: () => [note([0, -1.85], 'ż = x ẋ never leaves z − x²/2', 14)] },
    { test: (p, { ids }) => p.some((i) => CH_POOL[ids[i]!]!.eq[2] === 'ż = y² u₁'), hint: () => [note([0, -1.85], 'y² needs a new coordinate', 14)] },
    { test: (p, { ids }) => ids.some((k, i) => CH_POOL[k]!.ok && CH_POOL[k]!.eq[0] !== 'ẋ = u₁' && !p.includes(i)), hint: () => [note([0, -1.85], 'swapping input names is allowed', 14)] },
  ],
}));

// Make it chained with a real change of coordinates and inputs: z₂ = k·y with v₁ = c·u₁, or z₂ = yᵐ with v₂ = m yᵐ⁻¹ u₂.
type MkK = 'scale' | 'power';
interface MkI { kind: MkK; c: number; m: number }
const MK_Y = 1.5;
const mkTruth = (i: MkI) => (i.kind === 'scale' ? cl(1 / i.c) : i.m);
/** ż of the system and z₂·v₁ of the learner's choice at the sample state y = 1.5, u₁ = 1. */
const mkSys = (i: MkI) => (i.kind === 'scale' ? MK_Y : MK_Y ** i.m);
const mkMine = (i: MkI, v: number) => (i.kind === 'scale' ? v * MK_Y * i.c : MK_Y ** v);
const mkBars = (i: MkI, v: number | null, role: Role): El2[] => {
  const x = v === null ? 6.4 : 8.0, h = (v === null ? mkSys(i) : mkMine(i, v)) * 0.55;
  return [rect(x - 0.4, -2.2, x + 0.4, -2.2 + clamp(h, 0, 4.6), role, true, 1.5)];
};
P.push(defineProbe<MkI, number>({
  id: 'nonholonomic.chained-conversion-problem/make-it-chained', concept: 'nonholonomic.chained-conversion-problem', pattern: 'set-value',
  prompt: 'Choose the new coordinate that makes it chained.', difficulty: 3,
  promptFor: ({ kind }) => (kind === 'scale' ? 'Set k so the system is chained.' : 'Set the power m that makes it chained.'),
  generate: (r) => { const kind = r.pick(['scale', 'power'] as MkK[]); return { kind, c: kind === 'scale' ? r.pick([2, 3, 0.5]) : 1, m: kind === 'power' ? r.pick([2, 3]) : 1 }; },
  scene: (i) => scene2([-0.6, -2.9, 10.4, 3.6],
    txt([2.0, 3.0], 'system', 'fixed', 14),
    txt([2.0, 2.2], i.kind === 'scale' ? `ẋ = ${n(i.c)} u₁` : 'ẋ = u₁', 'given', 18), txt([2.0, 1.4], 'ẏ = u₂', 'given', 18),
    txt([2.0, 0.6], i.kind === 'scale' ? 'ż = y u₁' : `ż = y${sup(i.m)} u₁`, 'given', 18),
    txt([2.0, -0.6], 'new', 'fixed', 14),
    txt([2.0, -1.3], i.kind === 'scale' ? 'z₂ = k y' : 'z₂ = yᵐ', 'accent', 18),
    txt([2.0, -2.1], i.kind === 'scale' ? `v₁ = ${n(i.c)} u₁` : 'v₂ = ż₂', 'accent', 16),
    txt([7.2, 3.0], 'want ż₃ = z₂ v₁', 'fixed', 15),
    seg([5.6, -2.2], [8.8, -2.2], 'fixed', 1.5), txt([7.2, 2.3], `at y = ${MK_Y}, u₁ = 1`, 'fixed', 13),
    ...mkBars(i, null, 'accent'), txt([6.4, -2.6], 'ż', 'accent', 15), txt([8.0, -2.6], 'z₂ v₁', 'given', 15)),
  widget: (i) => (i.kind === 'scale' ? { k: 'value', min: 0, max: 3, step: 0.05, start: 0, display: 'slider' } : { k: 'value', min: 0, max: 4, step: 1, start: 0, display: 'slider' }),
  truth: (i) => mkTruth(i),
  tolerance: 0.03,
  live: (i, v) => mkBars(i, v, 'pred'),
  reveal: (i) => [...mkBars(i, mkTruth(i), 'truth'),
    truthText([2.0, -1.3], i.kind === 'scale' ? `z₂ = y / ${n(i.c)}` : `z₂ = y${sup(i.m)}`, 18),
    ...(i.kind === 'power' ? [truthText([7.2, 1.4], `v₂ = ${i.m}y${i.m === 2 ? '' : sup(i.m - 1)} u₂`, 15), txt([7.2, 0.7], 'stuck at y = 0', 'fixed', 13)] : [truthText([7.2, 1.4], `ż = (y/${n(i.c)}) v₁`, 15)])],
  hints: (i) => [
    [box([2.0, 0.6], 2.8, 0.7)],
    [note([7.2, 1.4], 'make ż = z₂ v₁', 14)],
    [note([7.2, 0.7], i.kind === 'scale' ? `u₁ = v₁ / ${n(i.c)}` : 'v₁ = u₁ here', 14)],
    [note([7.2, 0.0], i.kind === 'scale' ? `ż = y v₁ / ${n(i.c)}` : `ż = (y${sup(i.m)}) v₁`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'scale' && Math.abs(p - i.c) < 0.03 && i.c !== 1, hint: () => [note([7.2, -0.7], 'v₁ already carries c', 14)] },
    { test: (p, i) => i.kind === 'scale' && Math.abs(p - 1) < 0.03, hint: () => [note([7.2, -0.7], 'u₁ = v₁/c rescales ż', 14)] },
    { test: (p, i) => i.kind === 'power' && p === 1, hint: () => [note([7.2, -0.7], 'z₂ must hold all of yᵐ', 14)] },
  ],
}));

// A coordinate change keeps the rank of every bracket level, so only growth (2, 3, …, n) can be chained.
interface GmSys { nn: number; g1: VF; g2: VF }
const GM_SYS: GmSys[] = [
  { nn: 4, g1: chG1(4), g2: chG2(4) },
  { nn: 5, g1: chG1(5), g2: chG2(5) },
  { nn: 4, g1: (q) => [1, Math.tan(q[2]!), Math.tan(q[3]!) / 1.4, 0], g2: () => [0, 0, 0, 1] },
  { nn: 4, g1: (q) => [1, 0, -q[1]!, 0], g2: (q) => [0, 1, q[0]!, q[0]! ** 2] },
  { nn: 3, g1: (q) => [1, 0, -q[1]!], g2: (q) => [0, 1, q[0]!] },
  { nn: 5, g1: () => [1, 0, 0, 0, 0], g2: (q) => [0, 1, q[0]!, q[0]! ** 2, q[2]!] },
  { nn: 3, g1: () => [1, 0, 0], g2: () => [0, 1, 0] },
  { nn: 4, g1: () => [1, 0, 0, 0], g2: (q) => [0, 1, q[0]!, 0] },
  { nn: 5, g1: (q) => [1, 0, q[1]!, q[2]!, 0], g2: () => [0, 1, 0, 0, 0] },
];
const GM_Q = [0.31, -0.42, 0.53, 0.24, -0.61];
const gmGrowth = memo((k: number) => {
  const S = GM_SYS[k]!, q = GM_Q.slice(0, S.nn), out: number[] = [];
  let all: VF[] = [S.g1, S.g2], last: VF[] = [lieBr(S.g1, S.g2)];
  out.push(rank(all.map((f) => f(q)), 1e-4));
  for (let L = 2; L <= S.nn - 1; L++) {
    all = [...all, ...last]; out.push(rank(all.map((f) => f(q)), 1e-4));
    last = last.flatMap((b) => [lieBr(S.g1, b), lieBr(S.g2, b)]);
  }
  return out;
});
const gmOk = (k: number) => gmGrowth(k).every((r, L) => r === L + 2);
const GM_GOOD = GM_SYS.map((_, k) => k).filter(gmOk), GM_BAD = GM_SYS.map((_, k) => k).filter((k) => !gmOk(k));
const GM_H = 0.34;
const gmCard = (k: number): Scene2 => {
  const g = gmGrowth(k), nn = GM_SYS[k]!.nn, X = (L: number) => 0.5 + (L - 1) * 0.95;
  return card([-0.5, -0.9, 5.1, 2.5], seg([0, 0], [3.9, 0], 'fixed', 1.2),
    seg([0, nn * GM_H], [3.9, nn * GM_H], 'fixed', 1.2, true), txt([4.5, nn * GM_H], `n = ${nn}`, 'fixed', 13),
    ...g.flatMap((r, j): El2[] => [rect(X(j + 1) - 0.3, 0, X(j + 1) + 0.3, r * GM_H, 'given', true, 1.5), txt([X(j + 1), r * GM_H + 0.25], String(r), 'given', 14), txt([X(j + 1), -0.4], String(j + 1), 'fixed', 12)]));
};
interface GmI { ks: number[] }
P.push(defineProbe<GmI, number[]>({
  id: 'nonholonomic.chained-conversion-problem/growth-mismatch', concept: 'nonholonomic.chained-conversion-problem', pattern: 'pick-picture',
  prompt: 'Pick every system that can become chained.', difficulty: 3,
  generate: (r) => { const m = r.int(1, 3); return { ks: r.shuffle([...r.shuffle([...GM_GOOD]).slice(0, m), ...r.shuffle([...GM_BAD]).slice(0, 4 - m)]) }; },
  scene: () => scene2([-4.6, -2.2, 4.6, 2.6],
    txt([0, 2.0], 'bars: rank by level', 'given', 17), txt([0, 1.25], 'level 1: g₁, g₂', 'fixed', 14), txt([0, 0.65], 'level j: j-fold brackets', 'fixed', 14),
    txt([0, -0.3], 'new z and v allowed', 'fixed', 14)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(gmCard) }),
  truth: ({ ks }) => ks.map((k, i) => (gmOk(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -1.7], ks.map((k, i) => `${'ABCD'[i]}${gmOk(k) ? '✓' : '✗'}`).join('  '), 20)],
  hints: ({ ks }) => [
    [box([0, 2.0], 4.6, 0.7)],
    [note([0, -0.95], 'new z keeps ranks', 14)],
    [...[2, 3, 4, 5].map((r, j) => rect(-3.9 + j * 0.45, -2.1, -3.6 + j * 0.45, -2.1 + r * 0.22, 'hint', false, 1.5)), note([-2.5, -0.95], 'chained', 13)],
    [note([2.6, -1.7], `${ks.filter(gmOk).length} of 4 fit`, 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => !gmOk(ks[i]!) && gmGrowth(ks[i]!).at(-1) === GM_SYS[ks[i]!]!.nn), hint: () => [note([0, -1.7], 'chained grows one per level', 14)] },
    { test: (p, { ks }) => p.some((i) => !gmOk(ks[i]!) && gmGrowth(ks[i]!).at(-1)! < GM_SYS[ks[i]!]!.nn), hint: () => [note([0, -1.7], 'chained reaches every direction', 14)] },
    { test: (p, { ks }) => ks.some((k, i) => gmOk(k) && !p.includes(i)), hint: () => [note([0, -1.7], 'new coordinates keep ranks', 14)] },
  ],
}));

// ═════════════ nonholonomic.chained-conversion-conditions ═════════════
type HwQ = CarQ | 'x2';
interface HwI { which: 1 | 2; order: HwQ[] }
const hwLab = (c: HwQ) => (c === 'x2' ? '2x' : CQ_PLAIN[c]);
const HW_P: Pz = { x: -2.4, y: -0.6, t: 20 * D };
P.push(defineProbe<HwI, number>({
  id: 'nonholonomic.chained-conversion-conditions/which-h', concept: 'nonholonomic.chained-conversion-conditions', pattern: 'pick-picture',
  prompt: 'Which car coordinate can serve here?', difficulty: 4,
  promptFor: ({ which }) => `Which car coordinate can be h${sub(which)}?`,
  generate: (r) => { const which = r.pick([1, 2] as const); return { which, order: perm<HwQ>(r, which === 1 ? ['x', 'x2', r.pick(['phi', 'th'] as CarQ[]), 'y'] : CQ_ORDER) }; },
  scene: ({ which }) => {
    const front = wpt(HW_P, [1.4, 0]);
    return scene2([-5.6, -3.0, 6.6, 3.0],
      ...carEls(HW_P, 25 * D, 'given', 1.4, 1),
      arr([HW_P.x, HW_P.y], [HW_P.x + 1.6, HW_P.y + 1.6 * Math.tan(HW_P.t)], 'given', 'g₁', 2.5),
      ...curl(front, 0.75, 20, 95, 'accent', '∂φ'), ...curl([HW_P.x, HW_P.y], 1.05, 200, 290, 'accent', '∂θ'),
      ...(which === 1 ? [arr([HW_P.x - 0.9, HW_P.y - 0.6], [HW_P.x - 0.9, HW_P.y + 1.6], 'accent', '∂y', 3)] : []),
      txt([3.4, 2.4], which === 1 ? 'Δ₁ = span{∂φ, ∂θ, ∂y}' : 'Δ₂ = span{∂φ, ∂θ}', 'accent', 17),
      txt([3.4, 1.4], which === 1 ? 'dh₁ · Δ₁ = 0' : 'dh₂ · Δ₂ = 0', 'given', 17),
      txt([3.4, 0.6], which === 1 ? 'dh₁ · g₁ = 1' : 'h₂ ≠ h₁ = x', 'given', 17),
      txt([3.4, -0.6], 'g₁ = (1, tan θ, …)', 'fixed', 15), txt([3.4, -1.3], 'x-speed 1', 'fixed', 13));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((c) => carQCard(c, hwLab(c))) }),
  truth: ({ which, order }) => at<HwQ>(order, which === 1 ? 'x' : 'y'),
  reveal: ({ which }) => [truthText([3.4, -2.4], which === 1 ? 'h₁ = x' : 'h₂ = y', 24)],
  hints: ({ which }) => [
    [box([3.4, 1.4], 3.6, 0.6)],
    [note([3.4, -2.0], 'unchanged along each', 14)],
    [note([-2.4, 2.5], which === 1 ? 'not φ, θ or y' : 'not φ or θ', 14)],
    [note([3.4, -2.6], which === 1 ? 'dx · g₁ = 1' : 'x is taken', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'phi' || i.order[p] === 'th', hint: () => [note([0, -2.75], 'it changes along a Δ arrow', 14)] },
    { test: (p, i) => i.which === 1 && i.order[p] === 'y', hint: () => [note([0, -2.75], 'y moves along ∂y', 14)] },
    { test: (p, i) => i.which === 2 && i.order[p] === 'x', hint: () => [note([0, -2.75], 'x is already h₁', 14)] },
    { test: (p, i) => i.order[p] === 'x2', hint: () => [note([0, -2.75], 'd(2x) · g₁ = 2, not 1', 14)] },
  ],
}));

// Count independent functions constant on Δ₀, Δ₁, Δ₂ for chained form in ℝ³ (n − rank).
type CiK = 0 | 1 | 2;
interface CiI { d: CiK; yaw: number }
const CI_PTS: V3[] = [-1.2, 0, 1.2].flatMap((x) => [-0.9, 0.9].map((y): V3 => [x, y, 0]));
P.push(defineProbe<CiI, number>({
  id: 'nonholonomic.chained-conversion-conditions/count-invariants', concept: 'nonholonomic.chained-conversion-conditions', pattern: 'count',
  prompt: 'How many functions stay constant on these?', difficulty: 3,
  promptFor: ({ d }) => `How many functions stay constant on Δ${sub(d)}?`,
  generate: (r) => ({ d: r.pick([0, 1, 1, 2, 2] as CiK[]), yaw: r.pick([-0.9, -0.6]) }),
  scene: ({ d, yaw }) => scene3([
    { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 4, role: 'x', solid: true }, { k: 'text3', at: [2.1, 0, 0], text: 'q₁', size: 16 },
    { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 3.4, role: 'y', solid: true }, { k: 'text3', at: [0, 1.8, 0], text: 'q₂', size: 16 },
    { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3, role: 'z', solid: true }, { k: 'text3', at: [0, 0, 1.6], text: 'q₃', size: 16 },
    ...CI_PTS.flatMap((p): El3[] => d === 1 ? [{ k: 'plane3', point: p, normal: [1, 0, 0], size: 0.9, role: 'accent', opacity: 0.35 }]
      : d === 2 ? [{ k: 'segment3', a: [p[0], p[1] - 0.45, p[2]], b: [p[0], p[1] + 0.45, p[2]], role: 'accent', width: 4 }]
        : [{ k: 'box3', g: homog(rotZ(0), p), half: [0.25, 0.25, 0.25], role: 'accent', opacity: 0.35 }]),
    ...CI_PTS.map((p): El3 => ({ k: 'point3', at: p, size: 0.06, role: 'given' })),
    { k: 'text3', at: [-1.2, -1.6, 1.4], text: d === 0 ? 'Δ₀: rank 3' : d === 1 ? 'Δ₁ = span{e₂, e₃}' : 'Δ₂ = span{e₂}', size: 16, role: 'accent' },
  ], { distance: 7.5, target: [0, 0, 0.2], yaw, pitch: 0.5 }),
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ d }) => d,
  reveal: ({ d }) => [{ k: 'text3', at: [1.2, -1.6, 1.4], text: d === 0 ? 'none' : d === 1 ? 'q₁ only' : 'q₁ and q₃', size: 20, role: 'truth' }],
  hints: ({ d }) => [
    [ring3(CI_PTS[2]!, 0.55)],
    [note3([1.2, -1.6, 1.9], 'count = 3 − rank')],
    [note3([1.2, -1.6, 1.4], `rank ${3 - d}`)],
    [note3([1.2, -1.6, 0.9], d === 0 ? 'every direction allowed' : d === 1 ? 'q₁ fixed on planes' : 'q₂ alone moves')],
  ],
  misconceptions: [
    { test: (p, { d }) => p === 3 - d, hint: () => [note3([0, 0, -0.8], 'that is the rank itself')] },
    { test: (p) => p === 3, hint: () => [note3([0, 0, -0.8], 'functions not moved by Δ')] },
  ],
}));

// Which fields span Δ₁ (or Δ₂)? Δ₀ = span{g₁, g₂, ad g₂, …, adⁿ⁻² g₂}; Δ₁ drops g₁; Δ₂ also drops the top bracket.
interface DfI { sys: 'chain' | 'car'; nn: number; d: 1 | 2 }
const DF_Q = [0.3, -0.5, 0.4, 0.25, -0.35];
const dfFields = (i: DfI): VF[] => {
  const g1: VF = i.sys === 'chain' ? chG1(i.nn) : (q) => [1, Math.tan(q[2]!), Math.tan(q[3]!) / 1.4, 0];
  const g2: VF = i.sys === 'chain' ? chG2(i.nn) : () => [0, 0, 0, 1];
  return [g1, ...Array.from({ length: i.nn - 1 }, (_, k) => adK(g1, g2, k))];
};
const dfVecs = memo((i: DfI) => dfFields(i).map((f) => rnd(f(DF_Q.slice(0, i.nn)), 3)));
const dfLab = (k: number) => (k === 0 ? 'g₁' : k === 1 ? 'g₂' : `ad${k > 2 ? sup(k - 1) : ''}_{g₁} g₂`);
const dfCard = (v: readonly number[], k: number): Scene2 => {
  const M = Math.max(1e-9, ...v.map(Math.abs));
  return card([-0.2, -1.8, v.length + 0.8, 1.9], ...barRow(v.map((x) => (0.9 * x) / M), -0.1, 'given', 1.0),
    ...v.map((_, j): El2 => txt([j + 1, -1.45], `q${sub(j + 1)}`, 'fixed', 13)), txt([(v.length + 1) / 2, 1.45], dfLab(k), 'given', 18));
};
const dfTruth = (i: DfI) => Array.from({ length: i.nn - i.d }, (_, j) => j + 1);
P.push(defineProbe<DfI, number[]>({
  id: 'nonholonomic.chained-conversion-conditions/pick-delta-fields', concept: 'nonholonomic.chained-conversion-conditions', pattern: 'pick-picture',
  prompt: 'Pick the fields that span this distribution.', difficulty: 3,
  promptFor: ({ d }) => `Pick the fields that span Δ${sub(d)}.`,
  generate: (r) => { const sys = r.pick(['chain', 'chain', 'car'] as const); return { sys, nn: sys === 'car' ? 4 : r.pick([4, 5]), d: r.pick([1, 2] as const) }; },
  scene: (i) => scene2([-4.8, -2.2, 4.8, 2.6],
    txt([0, 2.0], i.sys === 'chain' ? `chained, n = ${i.nn}` : 'car, x-speed form', 'fixed', 15),
    txt([0, 1.1], `Δ₀ = span{g₁, g₂, …, ad${sup(i.nn - 2)}_{g₁} g₂}`, 'given', 18),
    txt([0, 0.1], `Δ${sub(i.d)} = ?`, 'accent', 20),
    txt([0, -0.8], 'bars: field at q', 'fixed', 13)),
  widget: (i) => ({ k: 'pick', options: dfVecs(i).map((v, k) => dfCard(v, k)) }),
  truth: (i) => dfTruth(i),
  reveal: (i) => [truthText([0, -1.6], i.nn - 1 - i.d === 1 ? 'g₂, ad_{g₁} g₂' : `g₂, …, ad${sup(i.nn - 1 - i.d)}_{g₁} g₂`, 20)],
  hints: (i) => [
    [box([0, 1.1], 7.4, 0.8)],
    [note([0, -1.15], 'Δ₁, Δ₂ drop g₁', 14)],
    [note([0, -1.7], i.d === 1 ? 'Δ₁ keeps every ad' : 'Δ₂ drops the top ad', 14)],
    [note([0, 2.45], `${i.nn - i.d} fields`, 14)],
  ],
  misconceptions: [
    { test: (p) => p.includes(0), hint: () => [note([0, -2.0], 'Δ₁, Δ₂ leave out g₁', 14)] },
    { test: (p, i) => i.d === 2 && p.includes(i.nn - 1), hint: () => [note([0, -2.0], 'Δ₂ stops one bracket sooner', 14)] },
    { test: (p, i) => i.d === 1 && !p.includes(i.nn - 1), hint: ({ nn }) => [note([0, -2.0], `Δ₁ goes up to ad${sup(nn - 2)}`, 14)] },
  ],
}));

// Does the three-state system pass the test? Δ₀ rank 3 everywhere and Δ₁ = span{g₂, ad g₂} involutive (rank 2, no twist).
interface CtSys { l1: string; l2: string; g1: VF; g2: VF }
const CT_SYS: CtSys[] = [
  { l1: 'g₁ = (1, 0, q₂)', l2: 'g₂ = e₂', g1: (q) => [1, 0, q[1]!], g2: () => [0, 1, 0] },
  { l1: 'g₁ = (1, tan q₃, 0)', l2: 'g₂ = e₃', g1: (q) => [1, Math.tan(q[2]!), 0], g2: () => [0, 0, 1] },
  { l1: 'g₁ = (1, q₃, 0)', l2: 'g₂ = e₃', g1: (q) => [1, q[2]!, 0], g2: () => [0, 0, 1] },
  { l1: 'g₁ = (1, 0, q₁ + q₂)', l2: 'g₂ = e₂', g1: (q) => [1, 0, q[0]! + q[1]!], g2: () => [0, 1, 0] },
  { l1: 'g₁ = (1, 0, q₂²)', l2: 'g₂ = e₂', g1: (q) => [1, 0, q[1]! ** 2], g2: () => [0, 1, 0] },
  { l1: 'g₁ = e₁', l2: 'g₂ = (q₃, 1, q₁)', g1: () => [1, 0, 0], g2: (q) => [q[2]!, 1, q[0]!] },
  { l1: 'g₁ = e₁', l2: 'g₂ = e₂', g1: () => [1, 0, 0], g2: () => [0, 1, 0] },
];
/** Sample points (q₁, s, s): a 3 × 3 grid that also varies q₃, so a twisting plane field shows. */
const CT_PTS: V3[] = [-1.2, 0, 1.2].flatMap((a) => [-1.2, 0, 1.2].map((s): V3 => [a, s, s]));
const ctAd = (S: CtSys) => lieBr(S.g1, S.g2);
const ctRank0 = (S: CtSys, q: V3) => rank([S.g1(q), S.g2(q), ctAd(S)(q)], 1e-5);
const ctPass = memo((k: number) => {
  const S = CT_SYS[k]!, ad = ctAd(S), br = lieBr(S.g2, ad);
  return [...CT_PTS, [0.4, -0.7, 0.9] as V3, [-0.8, 0.5, -0.3] as V3].every((q) => ctRank0(S, q) === 3 && Math.abs(det([S.g2(q), ad(q), br(q)])) < 1e-4);
});
const CT_GOOD = CT_SYS.map((_, k) => k).filter(ctPass), CT_BAD = CT_SYS.map((_, k) => k).filter((k) => !ctPass(k));
const CT_CAM = { az: 50, el: 22, s: 0.95 };
const ctPrj = (p: V3): V2 => {
  const a = CT_CAM.az * D, e = CT_CAM.el * D;
  return clP([CT_CAM.s * (-Math.sin(a) * p[0] + Math.cos(a) * p[1]), CT_CAM.s * (-Math.sin(e) * Math.cos(a) * p[0] - Math.sin(e) * Math.sin(a) * p[1] + Math.cos(e) * p[2]) + 0.35]);
};
const nrm3 = (v: readonly number[]) => { const L = Math.hypot(...v) || 1; return v.map((x) => x / L); };
/** Δ₁ at one point: a small square of span{g₂, ad g₂}, or just a line where ad g₂ vanishes (rank drop). */
const ctPatch = (S: CtSys, q: V3, s = 0.34): El2 => {
  const a = S.g2(q), b = ctAd(S)(q), e1 = nrm3(a), w = b.map((x, k) => x - (b[0]! * e1[0]! + b[1]! * e1[1]! + b[2]! * e1[2]!) * e1[k]!);
  const P3 = (x: number, y: number, e2: number[]): V3 => [q[0] + s * (x * e1[0]! + y * e2[0]!), q[1] + s * (x * e1[1]! + y * e2[1]!), q[2] + s * (x * e1[2]! + y * e2[2]!)];
  if (Math.hypot(...w) < 1e-4) return seg(ctPrj(P3(-1.3, 0, [0, 0, 0])), ctPrj(P3(1.3, 0, [0, 0, 0])), 'given', 3);
  const e2 = nrm3(w);
  return { ...poly([P3(-1, -1, e2), P3(1, -1, e2), P3(1, 1, e2), P3(-1, 1, e2)].map(ctPrj), 'accent', 1.5, false, true, true), opacity: 0.75 };
};
const ctCard = (k: number): Scene2 => {
  const S = CT_SYS[k]!;
  return card([-2.6, -2.7, 2.6, 2.2], ...CT_PTS.map((q) => ctPatch(S, q)),
    txt([0, -1.85], S.l1, 'given', 14), txt([0, -2.4], S.l2, 'given', 14));
};
interface PpI { ks: number[] }
P.push(defineProbe<PpI, number[]>({
  id: 'nonholonomic.chained-conversion-conditions/pick-passing', concept: 'nonholonomic.chained-conversion-conditions', pattern: 'pick-picture',
  prompt: 'Pick every system that passes the test.', difficulty: 4,
  generate: (r) => { const m = r.int(1, 3); return { ks: r.shuffle([...r.shuffle([...CT_GOOD]).slice(0, m), ...r.shuffle([...CT_BAD]).slice(0, 4 - m)]) }; },
  scene: () => scene2([-4.8, -2.4, 4.8, 2.6],
    txt([0, 2.0], 'patch: Δ₁ = span{g₂, ad g₂}', 'accent', 17),
    txt([0, 1.1], 'test: Δ₀ rank 3', 'given', 17), txt([0, 0.4], 'Δ₁ involutive', 'given', 17),
    txt([0, -0.5], 'n = 3', 'fixed', 14)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(ctCard), tall: true }),
  truth: ({ ks }) => ks.map((k, i) => (ctPass(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -1.6], ks.map((k, i) => `${'ABCD'[i]}${ctPass(k) ? '✓' : '✗'}`).join('  '), 20)],
  hints: ({ ks }) => [
    [box([0, 0.75], 4.0, 1.4)],
    [note([0, -1.05], 'a line: rank drops', 14)],
    [note([0, -1.6], 'twisting: not involutive', 14)],
    [note([0, -2.15], `${ks.filter(ctPass).length} of 4 pass`, 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => !ctPass(ks[i]!) && CT_PTS.some((q) => ctRank0(CT_SYS[ks[i]!]!, q) < 3)), hint: () => [note([0, -2.15], 'rank must never drop', 14)] },
    { test: (p, { ks }) => p.some((i) => !ctPass(ks[i]!) && CT_PTS.every((q) => ctRank0(CT_SYS[ks[i]!]!, q) === 3)), hint: () => [note([0, -2.15], 'twisted Δ₁: not involutive', 14)] },
    { test: (p, { ks }) => ks.some((k, i) => ctPass(k) && !p.includes(i)), hint: () => [note([0, -2.15], 'parallel layers pass', 14)] },
  ],
}));

// ═════════════ nonholonomic.chained-coordinates-from-h ═════════════
interface LdI { th: number }
P.push(defineProbe<LdI, number>({
  id: 'nonholonomic.chained-coordinates-from-h/lie-derivative', concept: 'nonholonomic.chained-coordinates-from-h', pattern: 'set-value',
  prompt: 'Set L_{g₁}h₂ for h₂ = y here.', difficulty: 3,
  generate: (r) => ({ th: r.pick([20, 35, 50, 60]) * r.sign() }),
  scene: ({ th }) => {
    const t = th * D, sd = th > 0 ? -1 : 1;
    return scene2([-1.6, -2.4, 3.8, 2.4], { k: 'grid', step: 0.5, role: 'fixed', labels: 2 },
      ...[-2, -1, 1, 2].map((y): El2 => seg([-1.5, y], [3.7, y], 'fixed', 1.2, true)), txt([3.2, -sd * 2.2], 'y = const', 'fixed', 13),
      miniCar([-0.45 * Math.cos(t), -0.45 * Math.sin(t)], t, 0.9),
      arr([0, 0], [1, 0], 'accent', 'ẋ = 1', 2.5),
      txt([2.6, sd * 1.3], `θ = ${n(th)}°`, 'given', 18),
      txt([2.6, sd * 1.68], 'g₁ = (1, tan θ, …)', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -2.5, max: 2.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ th }) => cl(Math.tan(th * D)),
  tolerance: 0.06,
  live: (_i, v) => [arr([0, 0], [1, clamp(v, -2.4, 2.4)], 'pred', undefined, 2.5), seg([1, 0], [1, clamp(v, -2.4, 2.4)], 'pred', 1.5, true)],
  reveal: ({ th }) => [truthArrow([0, 0], [1, Math.tan(th * D)]), truthText([1.6, Math.tan(th * D) * 0.5], n(Math.tan(th * D)), 18)],
  hints: ({ th }) => {
    const sd = th > 0 ? -1 : 1;
    return [
      [ring([0, 0], 0.3), note([-0.9, -sd * 1.2], 'dy · g₁', 14)],
      [note([-0.9, -sd * 1.7], 'rate of y', 14)],
      [seg([-1.4 * Math.cos(th * D), -1.4 * Math.sin(th * D)], [2.4 * Math.cos(th * D), 2.4 * Math.sin(th * D)], 'hint', 2, true)],
      [note([2.6, sd * 0.8], 'slope tan θ', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { th }) => Math.abs(p - Math.sin(th * D)) < 0.06, hint: () => [note([2.6, 0.3], 'x-speed is 1, not speed', 14)] },
    { test: (p, { th }) => Math.abs(p - th * D) < 0.06, hint: () => [note([2.6, 0.3], 'tan θ, not θ', 14)] },
    { test: (p, { th }) => Math.abs(p + Math.tan(th * D)) < 0.1, hint: () => [note([2.6, 0.3], 'follow the heading’s sign', 14)] },
  ],
}));

interface OzI { nn: number; ids: number[] }
const ozTile = (nn: number, k: number) => (k === 0 ? 'h₁' : k === nn - 1 ? 'h₂' : `L${nn - 1 - k > 1 ? sup(nn - 1 - k) : ''}_{g₁} h₂`);
P.push(defineProbe<OzI, number[]>({
  id: 'nonholonomic.chained-coordinates-from-h/order-z', concept: 'nonholonomic.chained-coordinates-from-h', pattern: 'order-steps',
  prompt: 'Put z₁ … zₙ in order.', difficulty: 3,
  generate: (r) => { const nn = r.int(4, 5); return { nn, ids: scramble(r, nn) }; },
  scene: ({ nn }) => scene2([-0.6, -2.6, 9.0, 3.0],
    ...Array.from({ length: nn }, (_, c): El2[] => [
      rect(0.9 + c * 1.7 - 0.6, 0.6, 0.9 + c * 1.7 + 0.6, 1.4, 'fixed', false, 1.5),
      txt([0.9 + c * 1.7, 0.15], `z${sub(c + 1)}`, 'given', 16),
      ...(c > 0 ? [arr([0.9 + c * 1.7 - 1.05, 1.0], [0.9 + c * 1.7 - 0.65, 1.0], 'fixed', undefined, 1.5)] : []),
    ]).flat(),
    txt([4.2, 2.5], 'ż₁ = v₁, ż₂ = v₂, żₖ = zₖ₋₁ v₁', 'given', 17),
    txt([4.2, -1.0], 'ḣ = (L_{g₁} h) v₁', 'fixed', 16), txt([4.2, -1.8], 'when v₂ = 0', 'fixed', 13)),
  widget: ({ nn, ids }) => ({ k: 'order', tiles: ids.map((k) => ozTile(nn, k)) }),
  truth: ({ nn, ids }) => Array.from({ length: nn }, (_, j) => ids.indexOf(j)),
  reveal: ({ nn }) => Array.from({ length: nn }, (_, c) => truthText([0.9 + c * 1.7, 1.0], ozTile(nn, c), 15)),
  hints: ({ nn }) => [
    [box([4.2, 2.5], 7.4, 0.7)],
    [note([0.9 + (nn - 1) * 1.7, 1.9], 'last: h₂ itself', 14)],
    [note([0.9 + (nn - 2) * 1.7, -0.4], 'its rate: L h₂', 14)],
    [note([0.9, -0.4], 'first: h₁', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.ids[p[0]!] === i.nn - 1, hint: () => [note([4.2, -2.4], 'h₂ sits at the end', 14)] },
    { test: (p, i) => i.ids[p[1]!] !== 1, hint: () => [note([4.2, -2.4], 'z₂ has the most derivatives', 14)] },
  ],
}));

// Why the h₁, h₂ coordinates are chained: steering (g₂) moves only z₂, and driving moves z_k at the rate z_{k−1}.
// Car in x-speed form, q = (x, y, θ, φ): z = (x, sec²θ tan φ/ℓ, tan θ, y).
type ZgMode = 'steer' | 'drive';
interface ZgI { mode: ZgMode; th: number; ph: number }
const ZG_L = 1.4;
const zgZ = (q: readonly number[]) => [q[0]!, Math.tan(q[3]!) / (ZG_L * Math.cos(q[2]!) ** 2), Math.tan(q[2]!), q[1]!];
const zgRates = memo((i: ZgI) => {
  const q = [0, 0, i.th * D, i.ph * D], f = i.mode === 'steer' ? [0, 0, 0, 1] : [1, Math.tan(q[2]!), Math.tan(q[3]!) / ZG_L, 0], h = 1e-4;
  const a = zgZ(q.map((x, k) => x + h * f[k]!)), b = zgZ(q.map((x, k) => x - h * f[k]!));
  return a.map((x, k) => (x - b[k]!) / (2 * h));
});
const zgMoved = (i: ZgI) => zgRates(i).map((x, k) => (Math.abs(x) > 1e-6 ? k : -1)).filter((k) => k >= 0);
const ZG_TXT = ['z₁ = x', 'z₂ = sec²θ tan φ/ℓ', 'z₃ = tan θ', 'z₄ = y'];
const zgCard = (k: number): Scene2 => card([-2.0, -1.4, 2.0, 1.5],
  arcE([0, -0.3], 1.1, 0, 180, 'fixed'), seg([0, -0.3], addP([0, -0.3], mulP(u(125), 0.95)), 'given', 2.5), pt([0, -0.3], 'given', undefined, 4),
  txt([0, -0.95], ZG_TXT[k]!, 'given', k === 1 ? 14 : 17));
const ZG_CAR: Pz = { x: -3.6, y: -0.9, t: 0 };
P.push(defineProbe<ZgI, number[]>({
  id: 'nonholonomic.chained-coordinates-from-h/which-z-move', concept: 'nonholonomic.chained-coordinates-from-h', pattern: 'pick-picture',
  prompt: 'Which z gauges move right now?', difficulty: 3,
  generate: (r) => { const mode = r.pick(['steer', 'drive', 'drive'] as ZgMode[]); return { mode, th: r.pick([0, 20, -30]), ph: mode === 'steer' ? r.pick([0, 25, -20]) : r.pick([0, 25, -20]) }; },
  scene: (i) => {
    const p: Pz = { ...ZG_CAR, t: i.th * D }, front = wpt(p, [1.4, 0]);
    return scene2([-6.0, -3.0, 5.0, 3.0],
      ...carEls(p, i.ph * D, 'given', 1.4, 1),
      ...(i.mode === 'steer' ? curl(front, 0.8, 30, 150, 'accent', 'φ turns') : [arr(wpt(p, [1.9, 0]), wpt(p, [3.2, 0]), 'accent', 'x-speed 1', 3)]),
      txt([2.6, 2.3], i.mode === 'steer' ? 'steer only' : 'drive, φ held', 'accent', 18),
      txt([2.6, 1.4], i.mode === 'steer' ? 'car stands still' : `ẏ = tan θ`, 'given', 16),
      txt([2.6, 0.4], `θ = ${i.th}°, φ = ${i.ph}°`, 'given', 17),
      txt([2.6, -0.5], 'h₁ = x, h₂ = y', 'fixed', 14),
      txt([2.6, -1.2], 'θ̇ = tan φ ẋ / ℓ', 'fixed', 14));
  },
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3].map(zgCard) }),
  truth: (i) => zgMoved(i),
  reveal: (i) => [truthText([2.6, -2.2], zgMoved(i).map((k) => `z${sub(k + 1)}`).join(', '), 20)],
  hints: (i) => [
    [box([2.6, 2.3], 3.8, 0.7)],
    [note([-1.6, 2.4], i.mode === 'steer' ? 'only φ changes' : 'ż_k = z_{k−1} ẋ', 14)],
    [note([-1.6, 1.8], i.mode === 'steer' ? 'x, y, θ frozen' : `z₂ = ${n(zgZ([0, 0, i.th * D, i.ph * D])[1]!)}, z₃ = ${n(Math.tan(i.th * D))}`, 14)],
    [note([2.6, -1.8], i.mode === 'steer' ? 'which hold φ?' : i.th === 0 ? 'θ = 0: ż₄ = 0' : i.ph === 0 ? 'φ = 0: ż₃ = 0' : 'θ, φ both ≠ 0', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mode === 'steer' && p.includes(2), hint: () => [note([-1.6, -2.6], 'tan θ ignores steering', 14)] },
    { test: (p, i) => i.mode === 'steer' && (p.includes(0) || p.includes(3)), hint: () => [note([-1.6, -2.6], 'the car stands still', 14)] },
    { test: (p, i) => i.mode === 'drive' && !p.includes(0), hint: () => [note([-1.6, -2.6], 'driving always moves x', 14)] },
    { test: (p, i) => i.mode === 'drive' && i.ph === 0 && p.includes(2), hint: () => [note([-1.6, -2.6], 'φ = 0: θ holds', 14)] },
    { test: (p, i) => i.mode === 'drive' && i.th === 0 && p.includes(3), hint: () => [note([-1.6, -2.6], 'θ = 0: y holds', 14)] },
  ],
}));

// ż₃ = z₂ v₁: the slope tan θ changes at the bend coordinate times the x-speed.
interface ZrI { th: number; ph: number; l: number; v: number }
const zrTh = (i: ZrI) => (t: number) => i.th * D + (Math.tan(i.ph * D) * i.v * t) / i.l;
const zrZ2 = (i: ZrI) => (t: number) => Math.tan(i.ph * D) / (i.l * Math.cos(zrTh(i)(t)) ** 2);
const zrDot = (i: ZrI) => (t: number) => (Math.tan(zrTh(i)(t + 1e-4)) - Math.tan(zrTh(i)(t - 1e-4))) / 2e-4;
const zrTruth = (i: ZrI) => cl(zrZ2(i)(0) * i.v);
const ZR_POOL = (() => {
  const out: ZrI[] = [];
  for (const th of [0, 20, -30, 40]) for (const ph of [-25, 15, 30]) for (const l of [1, 2]) for (const v of [0.5, 1, 1.5]) {
    const i = { th, ph, l, v }, ths = xsOf(0, 1, 21).map(zrTh(i)), rs = xsOf(0, 1, 21).map((t) => zrZ2(i)(t) * v);
    if (Math.max(...ths.map(Math.abs)) <= 58 * D && Math.max(...rs.map(Math.abs)) <= 2.4 && Math.abs(rs[0]!) >= 0.15) out.push(i);
  }
  return out;
})();
const ZR_P = mkPlot(0, 1, -2.5, 2.5, 5, 6, 3.6, 0);
P.push(defineProbe<ZrI, number>({
  id: 'nonholonomic.chained-coordinates-from-h/z3-rate', concept: 'nonholonomic.chained-coordinates-from-h', pattern: 'set-value',
  prompt: 'Set the rate of z₃ as it drives.', difficulty: 3,
  generate: (r) => ({ ...r.pick(ZR_POOL) }),
  scene: (i) => scene2([-6.4, -3.4, 11.4, 3.6],
    ...carEls({ x: -5.4, y: 1.4, t: i.th * D }, i.ph * D, 'given', 1.4, 0.9),
    txt([-3.4, -0.3], `θ = ${i.th}°, φ = ${i.ph}°`, 'given', 16), txt([-3.4, -1.0], `ℓ = ${i.l}, v₁ = ${n(i.v)}`, 'given', 16),
    txt([-3.4, -2.0], 'z₃ = tan θ', 'accent', 16), txt([-3.4, -2.7], 'θ̇ = tan φ v₁ / ℓ', 'fixed', 13),
    ...axesP(ZR_P, 't', 'ż₃', [-2, -1, 1, 2], [0.5, 1]),
    txt([ZR_P.X(0) + 0.9, ZR_P.Y(2.4)], 'at t = 0', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -2.5, max: 2.5, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => zrTruth(i),
  tolerance: 0.06,
  live: (_i, v) => [pt(ZR_P.P(0, clamp(v, -2.5, 2.5)), 'pred', undefined, 7), seg(ZR_P.P(0, clamp(v, -2.5, 2.5)), ZR_P.P(0.12, clamp(v, -2.5, 2.5)), 'pred', 2.5)],
  reveal: (i) => [...curveP(ZR_P, zrDot(i), 0, 1, 'truth', 4, false, 40), ...curveP(ZR_P, (t) => zrZ2(i)(t) * i.v, 0, 1, 'accent', 2, true, 40),
    truthPoint(ZR_P.P(0, zrTruth(i)), n(zrTruth(i))), truthText([ZR_P.X(0.6), ZR_P.Y(-2.0)], 'ż₃ = z₂ v₁', 16)],
  hints: (i) => [
    [box([-3.4, -2.0], 2.6, 0.6)],
    [note([-3.4, 2.9], 'ż₃ = z₂ v₁', 15)],
    [note([ZR_P.X(0.5), 3.2], 'z₂ = sec²θ tan φ / ℓ', 14)],
    [note([ZR_P.X(0.5), -2.9], `z₂ = ${n(zrZ2(i)(0))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.th !== 0 && Math.abs(p - (Math.tan(i.ph * D) * i.v) / i.l) < 0.06 && Math.abs((Math.tan(i.ph * D) * i.v) / i.l - zrTruth(i)) > 0.1, hint: () => [note([-3.4, 2.3], 'z₂ carries sec²θ', 14)] },
    { test: (p, i) => i.th !== 0 && Math.abs(p - Math.tan(i.th * D) * i.v) < 0.06 && Math.abs(Math.tan(i.th * D) * i.v - zrTruth(i)) > 0.1, hint: () => [note([-3.4, 2.3], 'z₃ v₁ is ż₄', 14)] },
    { test: (p, i) => i.v !== 1 && Math.abs(p - zrZ2(i)(0)) < 0.06 && Math.abs(zrZ2(i)(0) - zrTruth(i)) > 0.1, hint: () => [note([-3.4, 2.3], 'times the x-speed v₁', 14)] },
  ],
}));

// ═════════════ nonholonomic.car-chained-conversion ═════════════
interface SzI { A: number; w: number; x: number }
const SZ_POOL = (() => {
  const out: SzI[] = [];
  for (const A of [0.8, 1.2, 1.6]) for (const w of [0.6, 0.8]) for (const x of [-3, -2, -1, 1, 2, 3]) if (Math.abs(A * w * Math.cos(w * x)) > 0.25) out.push({ A, w, x });
  return out;
})();
const szY = (i: SzI) => (x: number) => i.A * Math.sin(i.w * x);
const szS = (i: SzI) => i.A * i.w * Math.cos(i.w * i.x);
P.push(defineProbe<SzI, number>({
  id: 'nonholonomic.car-chained-conversion/slope-coordinate', concept: 'nonholonomic.car-chained-conversion', pattern: 'set-value',
  prompt: 'The car follows this path. Set z₃.', difficulty: 3,
  generate: (r) => ({ ...r.pick(SZ_POOL) }),
  scene: (i) => {
    const y0 = szY(i)(i.x), t = Math.atan(szS(i));
    return scene2([-5, -3.2, 5, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      { k: 'curve', f: szY(i), from: -4.8, to: 4.8, role: 'fixed', width: 2.5, dash: true },
      miniCar([i.x - 0.15 * Math.cos(t), y0 - 0.15 * Math.sin(t)], t, 1.1),
      pt([i.x, y0], 'accent', undefined, 5),
      txt([0, 2.9], 'z = (x, z₂, z₃, y)', 'given', 17), txt([3.4, -2.7], 'z₃ = ?', 'ghost', 20));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(szS(i)),
  tolerance: 0.07,
  live: (i, v) => { const y0 = szY(i)(i.x), c = 2.2 / Math.hypot(1, v); return [seg([i.x - c, y0 - c * v], [i.x + c, y0 + c * v], 'pred', 2.5)]; },
  reveal: (i) => { const y0 = szY(i)(i.x), s = szS(i), c = 2.4 / Math.hypot(1, s); return [seg([i.x - c, y0 - c * s], [i.x + c, y0 + c * s], 'truth', 3), truthText([3.4, -2.1], `z₃ = ${n(s)}`, 20)]; },
  hints: (i) => [
    [ring([i.x, szY(i)(i.x)], 0.45), note([0, 2.3], 'z₃ = L_{g₁} y', 14)],
    [note([-3.4, -2.7], 'z₃ = tan θ', 15)],
    [{ k: 'curve', f: szY(i), from: i.x - 1.2, to: i.x + 1.2, role: 'hint', width: 4 }],
    [note([-3.4, -2.1], `θ = ${n(Math.atan(szS(i)) / D, 0)}°`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - Math.atan(szS(i))) < 0.05 && Math.abs(Math.atan(szS(i)) - szS(i)) > 0.08, hint: () => [note([0, -2.9], 'tan θ, not θ', 14)] },
    { test: (p, i) => Math.abs(p + szS(i)) < 0.1, hint: (i) => [note([0, -2.9], szS(i) > 0 ? 'uphill to the right: positive' : 'downhill to the right: negative', 14)] },
  ],
}));

interface SuI { th: number; ph: number; l: number; v2: number }
const SU_POOL = (() => {
  const out: SuI[] = [];
  for (const th of [0, 30, 45]) for (const ph of [0, 30]) for (const l of [1, 2]) for (const v2 of [1, 2]) out.push({ th, ph, l, v2 });
  return out;
})();
const suZ2 = (i: SuI) => (phi: number) => Math.tan(phi) / (i.l * Math.cos(i.th * D) ** 2);
const suSlope = (i: SuI) => (suZ2(i)(i.ph * D + 1e-5) - suZ2(i)(i.ph * D - 1e-5)) / 2e-5;
const SU_P = mkPlot(-60 * D, 60 * D, -1.6, 1.6, 5, 6.4, 0.6, 0);
/** Both arrows show the change over the same short time τ, so the tangent closes the triangle exactly at the truth. */
const SU_TAU = 0.25;
const suPt = (i: SuI) => SU_P.P(i.ph * D, suZ2(i)(i.ph * D));
const radLab = (v: number) => (Math.abs(v) < 1e-9 ? '0' : `${v < 0 ? '−' : ''}π/3`);
P.push(defineProbe<SuI, number>({
  id: 'nonholonomic.car-chained-conversion/steer-input', concept: 'nonholonomic.car-chained-conversion', pattern: 'set-value',
  prompt: 'Parked car: which steering rate gives this ż₂?', difficulty: 4,
  generate: (r) => ({ ...r.pick(SU_POOL) }),
  scene: (i) => {
    const p = SU_P.P(i.ph * D, suZ2(i)(i.ph * D));
    return scene2([-6.6, -3.2, 8.6, 3.4],
      ...carEls({ x: -5.2, y: 1.2, t: i.th * D }, i.ph * D, 'given', 1.4, 0.9),
      txt([-3.6, -0.6], `θ = ${i.th}°, φ = ${i.ph}°`, 'given', 16), txt([-3.6, -1.3], `ℓ = ${i.l}, v₁ = 0`, 'given', 16),
      txt([-3.6, -2.3], 'z₂ = tan φ / (ℓ cos²θ)', 'fixed', 14),
      ...axesP(SU_P, 'φ (rad)', 'z₂', [-1, 1], [-60 * D, 0, 60 * D], radLab),
      ...curveP(SU_P, suZ2(i), -60 * D, 60 * D, 'given', 2.5, false, 50),
      pt(p, 'given', undefined, 6), arr(p, [p[0], SU_P.Y(suZ2(i)(i.ph * D) + SU_TAU * i.v2)], 'accent', `ż₂ = v₂ = ${i.v2}`, 3),
      seg([p[0], SU_P.Y(suZ2(i)(i.ph * D) + SU_TAU * i.v2)], [p[0] + 3.6, SU_P.Y(suZ2(i)(i.ph * D) + SU_TAU * i.v2)], 'accent', 1.2, true),
      txt([-3.6, -2.95], 'arrows: Δt = 0.25', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(i.v2 / suSlope(i)),
  tolerance: 0.06,
  live: (i, v) => {
    const vv = clamp(v, 0, 4), ph = i.ph * D, z = suZ2(i)(ph), p = suPt(i), q = SU_P.P(ph + SU_TAU * vv, z), top = SU_P.P(ph + SU_TAU * vv, z + SU_TAU * suSlope(i) * vv);
    return vv < 1e-9 ? [pt(p, 'pred', undefined, 5)] : [arr(p, q, 'pred', 'Δφ', 2.5), arr(q, top, 'pred', undefined, 2.5)];
  },
  reveal: (i) => [truthText([5.4, 2.8], `u₂ = ${n(i.v2 / suSlope(i))}`, 20)],
  hints: (i) => {
    const p = SU_P.P(i.ph * D, suZ2(i)(i.ph * D)), s = suSlope(i), k = (SU_P.Y(1) - SU_P.Y(0)) / (SU_P.X(1) - SU_P.X(0));
    return [
      [ring(p, 0.35)],
      [note([5.4, -2.6], 'ż₂ = (∂z₂/∂φ) φ̇', 14)],
      [seg([p[0] - 0.9, p[1] - 0.9 * s * k], [p[0] + 2.6, p[1] + 2.6 * s * k], 'hint', 2.5)],
      [note([5.4, 2.8], `∂z₂/∂φ = ${n(s)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.v2) < 0.06 && Math.abs(suSlope(i) - 1) > 0.1, hint: () => [note([1.4, -2.9], 'divide by the slope', 14)] },
    { test: (p, i) => Math.abs(p - i.v2 * suSlope(i)) < 0.06 && Math.abs(suSlope(i) - 1) > 0.1, hint: () => [note([1.4, -2.9], 'φ̇ = v₂ / slope', 14)] },
  ],
}));

// z₂ = sec²θ tan φ / ℓ is how fast the slope tan θ changes per unit x: the path's y″(x).
const BC_POOL = (() => {
  const out: SzI[] = [];
  for (const A of [0.8, 1.2, 1.6]) for (const w of [0.6, 0.8]) for (const x of [-3, -2, -1, 1, 2, 3]) if (Math.abs(A * w * w * Math.sin(w * x)) > 0.2) out.push({ A, w, x });
  return out;
})();
const bcB = (i: SzI) => -i.A * i.w * i.w * Math.sin(i.w * i.x);
const bcSlope = (i: SzI, x: number) => i.A * i.w * Math.cos(i.w * x);
/** The parabola through the car with the path's slope and bend c (osculating when c = y″). */
const bcPar = (i: SzI, c: number, role: Role, width = 2.5): El2 => {
  const y0 = szY(i)(i.x), s = szS(i);
  return poly(xsOf(i.x - 1.7, i.x + 1.7, 25).map((X): V2 => clP([X, clamp(y0 + s * (X - i.x) + 0.5 * c * (X - i.x) ** 2, -3.1, 3.3)])), role, width);
};
P.push(defineProbe<SzI, number>({
  id: 'nonholonomic.car-chained-conversion/bend-coordinate', concept: 'nonholonomic.car-chained-conversion', pattern: 'set-value',
  prompt: 'The car follows this path. Set z₂.', difficulty: 4,
  generate: (r) => ({ ...r.pick(BC_POOL) }),
  scene: (i) => {
    const y0 = szY(i)(i.x), t = Math.atan(szS(i));
    return scene2([-5, -3.2, 5, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      { k: 'curve', f: szY(i), from: -4.8, to: 4.8, role: 'fixed', width: 2.5, dash: true },
      miniCar([i.x - 0.15 * Math.cos(t), y0 - 0.15 * Math.sin(t)], t, 1.1),
      pt([i.x, y0], 'accent', undefined, 5),
      txt([0, 2.9], 'z = (x, z₂, z₃, y)', 'given', 17), txt([-3.3, -2.75], `z₃ = ${n(szS(i))}`, 'accent', 16));
  },
  widget: () => ({ k: 'value', min: -1.5, max: 1.5, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(bcB(i)),
  tolerance: 0.06,
  live: (i, v) => [bcPar(i, v, 'pred')],
  reveal: (i) => [bcPar(i, bcB(i), 'truth', 3), truthText([3.3, -2.1], `z₂ = ${n(bcB(i))}`, 20)],
  hints: (i) => [
    [ring([i.x, szY(i)(i.x)], 0.45), note([0, 2.3], 'z₂ = L_{g₁} z₃', 14)],
    [note([3.3, -2.75], 'slope change per x', 14)],
    [-0.5, 0.5].flatMap((d): El2[] => { const X = i.x + d, Y = szY(i)(X), s = bcSlope(i, X), c = 0.55 / Math.hypot(1, s); return [seg([X - c, Y - c * s], [X + c, Y + c * s], 'hint', 3), mark([X, Y])]; }),
    [note([-3.3, -2.15], `slopes ${n(bcSlope(i, i.x - 0.5))} → ${n(bcSlope(i, i.x + 0.5))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - szS(i)) < 0.06 && Math.abs(szS(i) - bcB(i)) > 0.1, hint: () => [note([0, -2.9], 'that is z₃, the slope', 14)] },
    { test: (p, i) => Math.abs(p + bcB(i)) < 0.08, hint: (i) => [note([0, -2.9], bcB(i) > 0 ? 'bends up: positive' : 'bends down: negative', 14)] },
  ],
}));

// Steering while driving: the drive already pushes z₂ (through θ), so u₂ must make up the rest.
interface SwI { th: number; ph: number; l: number; v1: number; v2: number }
const swSlope = (i: SwI) => 1 / (i.l * Math.cos(i.th * D) ** 2 * Math.cos(i.ph * D) ** 2);
const swDrift = (i: SwI) => ((2 * Math.tan(i.th * D) * Math.tan(i.ph * D)) / (i.l * Math.cos(i.th * D) ** 2)) * (Math.tan(i.ph * D) * i.v1) / i.l;
const swTruth = (i: SwI) => cl(-(2 / i.l) * Math.sin(i.ph * D) ** 2 * Math.tan(i.th * D) * i.v1 + i.l * Math.cos(i.th * D) ** 2 * Math.cos(i.ph * D) ** 2 * i.v2);
const SW_POOL = (() => {
  const out: SwI[] = [];
  for (const th of [30, 45, -30]) for (const ph of [20, 30]) for (const l of [1, 2]) for (const v1 of [0.5, 1]) for (const v2 of [1, 2]) {
    const i = { th, ph, l, v1, v2 }, t = swTruth(i), d = swDrift(i);
    if (Math.abs(d) >= 0.2 && Math.abs(d) <= 2.2 && t >= -2 && t <= 4 && Math.abs(t - v2 / swSlope(i)) >= 0.1) out.push(i);
  }
  return out;
})();
const SW_B = -2.6, SW_K = 0.9, SW_X1 = 3.2, SW_X2 = 5.4;
const swY = (v: number) => SW_B + SW_K * v;
P.push(defineProbe<SwI, number>({
  id: 'nonholonomic.car-chained-conversion/steer-while-driving', concept: 'nonholonomic.car-chained-conversion', pattern: 'set-value',
  prompt: 'Driving too: which steering rate gives this ż₂?', difficulty: 4,
  generate: (r) => ({ ...r.pick(SW_POOL) }),
  scene: (i) => scene2([-6.6, -3.4, 8.2, 3.6],
    ...carEls({ x: -5.4, y: 1.6, t: i.th * D }, i.ph * D, 'given', 1.4, 0.9),
    arr(wpt({ x: -5.4, y: 1.6, t: i.th * D }, [2.0, 0]), wpt({ x: -5.4, y: 1.6, t: i.th * D }, [3.0, 0]), 'accent', 'v₁', 2.5),
    txt([-3.4, -0.2], `θ = ${i.th}°, φ = ${i.ph}°`, 'given', 16), txt([-3.4, -0.9], `ℓ = ${i.l}, v₁ = ${n(i.v1)}`, 'given', 16),
    txt([-3.4, -1.9], 'z₂ = sec²θ tan φ / ℓ', 'fixed', 14), txt([-3.4, -2.6], 'θ̇ = tan φ v₁ / ℓ', 'fixed', 14),
    seg([2.4, SW_B], [6.4, SW_B], 'fixed', 1.5),
    arr([SW_X1, SW_B], [SW_X1, swY(i.v2)], 'accent', undefined, 3), txt([SW_X1, swY(i.v2) + 0.4], `want v₂ = ${i.v2}`, 'accent', 14),
    seg([SW_X1, swY(i.v2)], [SW_X2 + 0.8, swY(i.v2)], 'accent', 1.2, true),
    arr([SW_X2, SW_B], [SW_X2, swY(swDrift(i))], 'given', undefined, 3), txt([SW_X2 + 1.3, swY(swDrift(i) / 2)], `drive: ${n(swDrift(i))}`, 'given', 14),
    txt([4.3, SW_B - 0.45], 'ż₂ parts', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -2, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => swTruth(i),
  tolerance: 0.06,
  live: (i, v) => { const a = swY(swDrift(i)), b = clamp(swY(swDrift(i) + swSlope(i) * v), -3.3, 3.5); return Math.abs(b - a) < 1e-6 ? [pt([SW_X2, a], 'pred', undefined, 5)] : [arr([SW_X2, a], [SW_X2, b], 'pred', 'steer', 3)]; },
  reveal: (i) => [arr([SW_X2, swY(swDrift(i))], [SW_X2, swY(i.v2)], 'truth', undefined, 3), truthText([0.4, 3.0], `u₂ = ${n(swTruth(i))}`, 20)],
  hints: (i) => [
    [ring([SW_X2, swY(swDrift(i) / 2)], 0.5)],
    [note([0.4, 2.3], 'ż₂ = drive + slope·u₂', 14)],
    [note([0.4, 1.6], 'slope = ∂z₂/∂φ', 14)],
    [note([0.4, 0.9], `slope = ${n(swSlope(i))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.v2 / swSlope(i)) < 0.06, hint: () => [note([0.4, -3.0], 'driving moves z₂ too', 14)] },
    { test: (p, i) => Math.abs(p - (i.v2 + swDrift(i)) / swSlope(i)) < 0.06, hint: () => [note([0.4, -3.0], 'subtract the drive part', 14)] },
    { test: (p, i) => Math.abs(p - (i.v2 - swDrift(i))) < 0.06 && Math.abs(swSlope(i) - 1) > 0.1, hint: () => [note([0.4, -3.0], 'then divide by the slope', 14)] },
  ],
}));

// ═════════════ nonholonomic.optimal-steering-hamiltonian ═════════════
// q̇ = g₁u₁ with g₁ = (1, q₁): H = ½u₁² + (p₁ + p₂q₁)u₁, so ∂H/∂u₁ = u₁ + p₁ + p₂q₁ (the slope of H in u₁).
interface HsdI { p1: number; p2: number; q1: number; u: number }
const HSD_POOL = (() => {
  const out: HsdI[] = [];
  for (const p1 of [-2, -1, 0, 1, 2]) for (const p2 of [-1, 1, 2]) for (const q1 of [-1, 0, 1]) for (const uu of [-2, -1, 0, 1, 2]) {
    const c = p1 + p2 * q1, s = uu + c;
    if (Math.abs(c) <= 3 && Math.abs(s) >= 0.5 && Math.abs(s) <= 4) out.push({ p1, p2, q1, u: uu });
  }
  return out;
})();
const hsdC = (i: HsdI) => i.p1 + i.p2 * i.q1;
const hsdH = (i: HsdI) => (x: number) => 0.5 * x * x + hsdC(i) * x;
const HSD_P = mkPlot(-5, 5, -5, 12, 6.4, 8.4, 0.6, -0.4);
const hsdK = (HSD_P.Y(1) - HSD_P.Y(0)) / (HSD_P.X(1) - HSD_P.X(0));
P.push(defineProbe<HsdI, number>({
  id: 'nonholonomic.optimal-steering-hamiltonian/slope-in-u', concept: 'nonholonomic.optimal-steering-hamiltonian', pattern: 'set-value',
  prompt: 'Set ∂H/∂u₁ at the marked input.', difficulty: 3,
  generate: (r) => ({ ...r.pick(HSD_POOL) }),
  scene: (i) => scene2([-7.2, -3.2, 10.0, 6.8],
    txt([-3.6, 6.0], 'q̇ = g₁ u₁', 'given', 18), txt([-3.6, 5.2], 'g₁ = (1, q₁)', 'given', 18),
    txt([-3.6, 4.0], 'H = ½u₁² + pᵀg₁ u₁', 'given', 17),
    txt([-3.6, 2.6], `p = (${n(i.p1)}, ${n(i.p2)})`, 'accent', 18), txt([-3.6, 1.8], `q₁ = ${n(i.q1)}`, 'accent', 18),
    ...axesP(HSD_P, 'u₁', 'H', [-4, 4, 8, 12], [-4, -2, 0, 2, 4]),
    ...curveP(HSD_P, hsdH(i), -5, 5, 'given', 2.5, false, 50),
    pt(HSD_P.P(i.u, hsdH(i)(i.u)), 'accent', `u₁ = ${n(i.u)}`, 7)),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => cl(i.u + hsdC(i)),
  tolerance: 0.12,
  live: (i, v) => { const p = HSD_P.P(i.u, hsdH(i)(i.u)), c = 1.6 / Math.hypot(1, v * hsdK); return [seg([p[0] - c, p[1] - c * v * hsdK], [p[0] + c, p[1] + c * v * hsdK], 'pred', 2.5)]; },
  reveal: (i) => { const p = HSD_P.P(i.u, hsdH(i)(i.u)), s = i.u + hsdC(i), c = 1.8 / Math.hypot(1, s * hsdK); return [seg([p[0] - c, p[1] - c * s * hsdK], [p[0] + c, p[1] + c * s * hsdK], 'truth', 3), truthText([-3.6, -1.8], `∂H/∂u₁ = ${n(s)}`, 20)]; },
  hints: (i) => [
    [box([-3.6, 4.0], 5.4, 0.7)],
    [note([-3.6, 0.8], '∂H/∂u₁ = u₁ + pᵀg₁', 14)],
    [note([-3.6, 0.1], `pᵀg₁ = ${n(i.p1)} + ${i.p2 === 1 ? '' : `(${n(i.p2)})`}(${n(i.q1)})`, 14)],
    [mark(HSD_P.P(-hsdC(i), hsdH(i)(-hsdC(i))), 'slope 0')],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.u) < 0.12, hint: () => [note([-3.6, -2.6], 'add the pᵀg₁ term', 14)] },
    { test: (p, i) => Math.abs(p - hsdC(i)) < 0.12, hint: () => [note([-3.6, -2.6], '½u₁² adds slope u₁', 14)] },
    { test: (p, i) => Math.abs(p - (i.u + i.p1)) < 0.12 && i.q1 !== 0, hint: () => [note([-3.6, -2.6], 'g₁ has a q₁ entry', 14)] },
  ],
}));

// Constant fields: ṗ = −∂H/∂q = 0; with g₁ = (1, q₁): ṗ₁ = −p₂u₁.
interface HcI { kind: 'const' | 'lin'; A: number; p10: number; p2: number }
const HC_U = mkPlot(0, 1, -1, 1, 1.6, 9, 0, 4.6);
const HC_P = mkPlot(0, 1, -4, 4, 6.4, 9, 0, 0);
const hcF = (i: HcI) => (t: number) => (i.kind === 'const' ? i.p10 : i.p10 - i.p2 * i.A * (1 - Math.cos(2 * PI * t)));
P.push(defineProbe<HcI, number[]>({
  id: 'nonholonomic.optimal-steering-hamiltonian/costate-sketch', concept: 'nonholonomic.optimal-steering-hamiltonian', pattern: 'sketch-curve',
  prompt: 'Sketch the costate p₁ along this motion.', difficulty: 3,
  generate: (r) => ({ kind: r.pick(['const', 'lin'] as const), A: r.pick([0.6, 0.8]), p10: r.pick([-1, 0, 1]), p2: r.pick([-1.5, -1, 1, 1.5]) }),
  scene: (i) => scene2([-1.6, -3.9, 14.6, 7.4],
    ...curveP(HC_U, (t) => Math.sin(2 * PI * t), 0, 1, 'accent', 2.5, false, 40), seg([0, 4.6], [9, 4.6], 'fixed', 1.2),
    txt([4.5, 6.8], `u₁ = ${n(2 * i.A)}π sin 2πt`, 'accent', 16),
    txt([12.0, 5.2], i.kind === 'const' ? 'q̇₁ = u₁' : 'q̇₁ = u₁', 'given', 17), txt([12.0, 4.4], i.kind === 'const' ? 'q̇₂ = u₂' : 'q̇₂ = q₁ u₁', 'given', 17),
    txt([12.0, 3.4], i.kind === 'const' ? 'g₁, g₂ constant' : 'g₁ = (1, q₁)', 'fixed', 14),
    txt([12.0, 1.8], `p₂ = ${n(i.p2)}`, 'accent', 17), txt([12.0, 1.0], 'q₁(0) = 0', 'fixed', 14),
    ...axesP(HC_P, 't', 'p₁', [-4, -2, 2, 4], [0, 0.5, 1]),
    pt(HC_P.P(0, i.p10), 'given', 'p₁(0)')),
  widget: () => skW(HC_P),
  truth: (i) => skT(HC_P, hcF(i)),
  judge: skShape((i: HcI) => skT(HC_P, hcF(i)), 0.768),
  reveal: (i) => curveP(HC_P, hcF(i), 0, 1, 'truth', 3, false, 50),
  hints: (i) => [
    [box([12.0, i.kind === 'const' ? 4.8 : 4.4], 3.2, i.kind === 'const' ? 1.5 : 0.7)],
    [note([12.0, -0.4], 'ṗ = −∂H/∂q', 15)],
    [note([12.0, -1.2], i.kind === 'const' ? '∂H/∂q = 0' : 'ṗ₁ = −p₂ u₁', 15)],
    [mark(HC_P.P(0.5, hcF(i)(0.5)), n(hcF(i)(0.5)))],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'const' && skRms(p, skT(HC_P, () => i.p10)) > 0.6, hint: () => [note([12.0, -2.2], 'H has no q in it', 14)] },
    { test: (p, i) => i.kind === 'lin' && Math.max(...p) - Math.min(...p) < 0.5 * (HC_P.Y(2 * i.A * Math.abs(i.p2)) - HC_P.Y(0)), hint: () => [note([12.0, -2.2], 'H depends on q₁ here', 14)] },
    { test: (p, i) => i.kind === 'lin' && Math.sign(skV(HC_P, p, 15) - i.p10) === Math.sign(i.p2), hint: () => [note([12.0, -2.2], 'mind the minus sign', 14)] },
  ],
}));

// ═════════════ nonholonomic.optimal-input-formula ═════════════
// Brockett fields g₁ = (1, 0, −q₂), g₂ = (0, 1, q₁): u = −(pᵀg₁, pᵀg₂).
const BR_G1: VF = (q) => [1, 0, -q[1]!];
const BR_G2: VF = (q) => [0, 1, q[0]!];
interface IfI { p: number[]; q: number[] }
const IF_POOL = (() => {
  const out: IfI[] = [];
  for (const p1 of [-2, -1, 0, 1, 2]) for (const p2 of [-2, -1, 1, 2]) for (const p3 of [-2, -1, 1, 2]) for (const q1 of [-1, 1]) for (const q2 of [-1, 0, 1]) {
    const a = -(p1 - p3 * q2), b = -(p2 + p3 * q1);
    if (Math.abs(a) <= 4 && Math.abs(b) <= 4 && Math.abs(a) + Math.abs(b) >= 2 && a !== 0) out.push({ p: [p1, p2, p3], q: [q1, q2, 0] });
  }
  return out;
})();
const dot3 = (a: readonly number[], b: readonly number[]) => a.reduce((s, x, k) => s + x * b[k]!, 0);
const ifU = (i: IfI): V2 => [cl(-dot3(i.p, BR_G1(i.q))), cl(-dot3(i.p, BR_G2(i.q)))];
P.push(defineProbe<IfI, V2>({
  id: 'nonholonomic.optimal-input-formula/input-point', concept: 'nonholonomic.optimal-input-formula', pattern: 'place-point',
  prompt: 'Place the optimal input u right now.', difficulty: 3,
  generate: (r) => ({ ...r.pick(IF_POOL) }),
  scene: (i) => scene2([-12.4, -5, 5.2, 5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    txt([4.7, -0.45], 'u₁', 'fixed', 15), txt([0.45, 4.7], 'u₂', 'fixed', 15),
    rect(-12.2, -4.8, -5.6, 4.8, 'fixed', false, 0),
    txt([-8.9, 4.0], 'g₁ = (1, 0, −q₂)', 'given', 17), txt([-8.9, 3.2], 'g₂ = (0, 1, q₁)', 'given', 17),
    txt([-8.9, 1.6], `p = (${i.p.map(n).join(', ')})`, 'accent', 18), txt([-8.9, 0.8], `q₁ = ${n(i.q[0]!)}, q₂ = ${n(i.q[1]!)}`, 'accent', 18),
    txt([-8.9, -1.0], '∂H/∂u = 0', 'given', 17)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: (i) => ifU(i),
  tolerance: 0.3,
  reveal: (i) => [truthPoint(ifU(i), `(${n(ifU(i)[0])}, ${n(ifU(i)[1])})`), truthArrow([0, 0], ifU(i))],
  hints: (i) => [
    [box([-8.9, -1.0], 3.2, 0.7), note([-8.9, -1.8], 'u + pᵀg = 0', 14)],
    [note([-8.9, -2.6], 'uᵢ = −pᵀgᵢ', 16)],
    [note([-8.9, -3.4], `pᵀg₁ = ${n(-ifU(i)[0])}`, 14)],
    [note([-8.9, -4.2], `pᵀg₂ = ${n(-ifU(i)[1])}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] + ifU(i)[0], p[1] + ifU(i)[1]) < 0.3, hint: () => [note([2.6, -4.4], 'u = −pᵀg: flip it', 14)] },
    { test: (p, i) => Math.hypot(p[0] - ifU(i)[1], p[1] - ifU(i)[0]) < 0.3 && ifU(i)[0] !== ifU(i)[1], hint: () => [note([2.6, -4.4], 'u₁ pairs with g₁', 14)] },
  ],
}));

// H* = −½Σ(pᵀgᵢ)²: scaling p by s scales H* by s².
interface ShI { w: [number, number]; s: number }
const SH_POOL = (() => {
  const out: ShI[] = [];
  for (const w of [[1, 0], [0, -1], [1, 1], [-1, 1], [2, 0], [1, -2]] as [number, number][]) for (const s of [2, 3, -1, -2, 0.5, 1.5]) {
    const h0 = -0.5 * (w[0] ** 2 + w[1] ** 2);
    if (s * s * h0 >= -10 && s * s * h0 <= -0.5) out.push({ w, s });
  }
  return out;
})();
const shH0 = (i: ShI) => -0.5 * (i.w[0] ** 2 + i.w[1] ** 2);
P.push(defineProbe<ShI, number>({
  id: 'nonholonomic.optimal-input-formula/scale-hamiltonian', concept: 'nonholonomic.optimal-input-formula', pattern: 'place-point',
  prompt: 'Scale the costate. Where does H* land?', difficulty: 3,
  generate: (r) => ({ ...r.pick(SH_POOL) }),
  scene: (i) => scene2([-10.8, -2.4, 1.8, 5.2],
    { k: 'numberline', from: -10, to: 1, step: 1, role: 'fixed' }, txt([1.4, -0.6], 'H*', 'fixed', 15),
    pt([shH0(i), 0], 'accent', 'at p', 7),
    txt([-4.6, 4.5], 'H* = −½ Σ (pᵀgᵢ)²', 'given', 20),
    txt([-4.6, 3.4], `pᵀg₁ = ${n(i.w[0])}, pᵀg₂ = ${n(i.w[1])}`, 'accent', 17),
    txt([-4.6, 2.2], `p → ${n(i.s)} p`, 'accent', 22)),
  widget: () => ({ k: 'value', min: -10, max: 1, step: 0.25, start: 0, display: 'numberline' }),
  truth: (i) => cl(-0.5 * ((i.s * i.w[0]) ** 2 + (i.s * i.w[1]) ** 2)),
  reveal: (i) => [truthPoint([i.s * i.s * shH0(i), 0], n(i.s * i.s * shH0(i)))],
  hints: (i) => [
    [box([-4.6, 4.5], 6.2, 0.8)],
    [note([-4.6, 1.3], 'each pᵀgᵢ scales by s', 14)],
    [bracket(Math.max(-10, i.s * i.s * shH0(i) - 1.5), Math.min(1, i.s * i.s * shH0(i) + 1.5), -1.3)],
    [note([-4.6, 0.7], `squared: × ${n(i.s * i.s)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.s * shH0(i)) < 0.13 && Math.abs(i.s) !== 1, hint: () => [note([-4.6, -1.9], 'H* is quadratic in p', 14)] },
    { test: (p, i) => p > 0, hint: () => [note([-4.6, -1.9], 'H* is never positive', 14)] },
    { test: (p, i) => i.s === -1 && Math.abs(p - shH0(i)) > 0.13, hint: () => [note([-4.6, -1.9], 'the sign squares away', 14)] },
  ],
}));

// Minimise H = ½u₁² + c·u₁ (c = pᵀg₁): the bottom is at u₁ = −c with height H* = −½c².
interface VxI { c: number }
const vxH = (c: number) => (x: number) => 0.5 * x * x + c * x;
P.push(defineProbe<VxI, V2>({
  id: 'nonholonomic.optimal-input-formula/vertex', concept: 'nonholonomic.optimal-input-formula', pattern: 'place-point',
  prompt: 'Place the lowest point of H.', difficulty: 2,
  generate: (r) => ({ c: r.pick([-3, -2, -1, 1, 2, 3]) }),
  scene: ({ c }) => scene2([-7.4, -5.4, 12.6, 6.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    txt([7.0, -0.45], 'u₁', 'fixed', 15), txt([0.5, 6.2], 'H', 'fixed', 15),
    rect(7.6, -5.3, 12.5, 6.5, 'fixed', false, 0),
    poly(xsOf(-3.5, 3.5, 71).map((x): V2 => clP([x, 0.5 * x * x])), 'fixed', 2.2, true), txt([3.9, 6.0], '½u₁²', 'fixed', 14),
    poly(xsOf(-5.2 / Math.abs(c), 5.2 / Math.abs(c), 2).map((x): V2 => clP([x, c * x])), 'accent', 2.2), txt(clP([5.0 / Math.abs(c) + 0.5, 5.0 * Math.sign(c)]), 'pᵀg₁ u₁', 'accent', 14),
    txt([10.0, 5.6], 'H = ½u₁² + pᵀg₁ u₁', 'given', 15), txt([10.0, 4.8], 'H is their sum', 'fixed', 13),
    rect(9.6, 2.4, 10.4, 2.4 + c * 0.5, 'accent', true, 1.5), txt([10.0, 2.4 + c * 0.5 + (c > 0 ? 0.35 : -0.35)], `pᵀg₁ = ${n(c)}`, 'accent', 15),
    seg([9.2, 2.4], [10.8, 2.4], 'fixed', 1.2)),
  widget: () => ({ k: 'point', start: [0, 3], snap: 0.5 }),
  truth: ({ c }) => [-c, -0.5 * c * c],
  tolerance: 0.2,
  reveal: ({ c }) => [poly(xsOf(-7.2, 7.2, 145).map((x): V2 => [x, vxH(c)(x)]).filter((q) => q[1] <= 6.3 && q[1] >= -5.3).map(clP), 'truth', 2.5),
    seg([-c - 1.6, -0.5 * c * c], [-c + 1.6, -0.5 * c * c], 'truth', 3), truthPoint([-c, -0.5 * c * c]), truthText([10.0, -2.2], `H* = ${n(-0.5 * c * c)}`, 20)],
  hints: ({ c }) => [
    [box([10.0, 5.6], 4.6, 0.6)],
    [note([10.0, 0.2], 'bottom: ∂H/∂u₁ = 0', 14)],
    [seg([-c, -5.2], [-c, 6.2], 'hint', 2.5, true), note([10.0, -0.6], 'u₁ = −pᵀg₁', 15)],
    [note([10.0, -1.4], `H = ½(${n(-c)})² + (${n(c)})(${n(-c)})`, 14)],
  ],
  misconceptions: [
    { test: (p, { c }) => Math.abs(p[0] - c) < 0.3, hint: () => [note([10.0, -3.4], 'u₁ = −pᵀg₁: flip it', 14)] },
    { test: (p, { c }) => Math.abs(p[0] + c) < 0.3 && Math.abs(p[1] - 0.5 * c * c) < 0.3, hint: () => [note([10.0, -3.4], 'the bottom dips below 0', 14)] },
    { test: (p, { c }) => Math.abs(p[0] + c) < 0.3 && Math.abs(p[1] + c * c) < 0.3, hint: () => [note([10.0, -3.4], '½u₁² is only half', 14)] },
  ],
}));

// ═════════════ nonholonomic.optimal-input-rate ═════════════
// Ω₁₂ = pᵀ[g₁, g₂] at the current q: the field pair is drawn from a pool, so the bracket must be worked out each time.
const OE_FIELDS: { t1: string; t2: string; g1: VF; g2: VF }[] = [
  { t1: 'g₁ = (1, 0, −q₂)', t2: 'g₂ = (0, 1, q₁)', g1: BR_G1, g2: BR_G2 },
  { t1: 'g₁ = (1, 0, q₂)', t2: 'g₂ = (0, 1, 0)', g1: (q) => [1, 0, q[1]!], g2: () => [0, 1, 0] },
  { t1: 'g₁ = (1, 0, 0)', t2: 'g₂ = (0, 1, q₁²)', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[0]! ** 2] },
];
interface OeI { f: number; p: number[]; q: number[]; u0: V2 }
const oeBr = memo((i: OeI) => rnd(lieBr(OE_FIELDS[i.f]!.g1, OE_FIELDS[i.f]!.g2)(i.q), 3));
const oeOmega = memo((i: OeI) => cl(Number(dot3(i.p, oeBr(i)).toFixed(3))));
const OE_C: V2 = [5.6, 0];
const oeP = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
P.push(defineProbe<OeI, number>({
  id: 'nonholonomic.optimal-input-rate/omega-entry', concept: 'nonholonomic.optimal-input-rate', pattern: 'set-value',
  prompt: 'Set Ω₁₂ for this costate.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const f = r.int(0, 2), i: OeI = { f, p: [r.int(-2, 2), r.int(-2, 2), r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2])], q: [r.pick([-1, 1]), r.int(-1, 1), 0], u0: r.pick([[1.6, 0.6], [0.4, 1.6], [-1.2, 1.2]] as V2[]) };
      if (oeOmega(i) !== 0 && Math.abs(oeOmega(i)) <= 4) return i;
    }
  },
  scene: (i) => scene2([-6.2, -4.4, 8.8, 3.2],
    txt([-3.4, 2.6], OE_FIELDS[i.f]!.t1, 'given', 17), txt([-3.4, 1.9], OE_FIELDS[i.f]!.t2, 'given', 17),
    txt([-3.4, 0.9], `p = (${i.p.map(n).join(', ')})`, 'accent', 18), txt([-3.4, 0.2], `q₁ = ${n(i.q[0]!)}, q₂ = ${n(i.q[1]!)}`, 'accent', 16),
    txt([-3.4, -0.7], 'u̇ = Ω u', 'given', 18), txt([-3.4, -1.4], 'Ωᵢⱼ = pᵀ[gᵢ, gⱼ]', 'given', 16),
    txt([1.6, 0.6], 'Ω =', 'given', 18),
    circ(OE_C, 1.8, 'fixed', false, true, 1), seg([OE_C[0] - 2.2, 0], [OE_C[0] + 2.2, 0], 'fixed', 1), seg([OE_C[0], -2.2], [OE_C[0], 2.4], 'fixed', 1),
    txt([OE_C[0] + 2.4, -0.3], 'u₁', 'fixed', 14), txt([OE_C[0] + 0.3, 2.6], 'u₂', 'fixed', 14),
    arr(OE_C, addP(OE_C, i.u0), 'given', 'u', 3)),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => oeOmega(i),
  live: (i, v) => {
    const tip = addP(OE_C, i.u0), d: V2 = [v * i.u0[1] * 0.3, -v * i.u0[0] * 0.3];
    return [...wmat(2.4, 0.9, [[0, n(v)], [n(-v), 0]], 'pred', 0.6, 0.6, 16).els, ...(Math.abs(v) > 1e-9 ? [arr(tip, addP(tip, d), 'pred', 'u̇', 2.5)] : [])];
  },
  reveal: (i) => [truthText([-3.4, -2.6], `Ω₁₂ = ${n(oeOmega(i))}`, 22)],
  hints: (i) => [
    [box([-3.4, -1.4], 3.6, 0.6)],
    [note([-3.4, -2.0], '[g₁, g₂] = ∂g₂·g₁ − ∂g₁·g₂', 13)],
    [seg([-5.5, -3.7], [-3.0, -3.7], 'hint', 1.2), ...oeBr(i).flatMap((v, k): El2[] => [...(Math.abs(v) > 1e-9 ? [rect(-5.2 + k * 0.8, -3.7, -4.8 + k * 0.8, -3.7 + v * 0.3, 'hint', true, 1.5)] : [pt([-5.0 + k * 0.8, -3.7], 'hint', undefined, 3)]),
      txt([-5.0 + k * 0.8, -3.7 + v * 0.3 + (v >= 0 ? 0.25 : -0.25)], n(v), 'hint', 12)]), note([-1.9, -3.7], '[g₁, g₂]', 13)],
    [note([1.6, -1.2], `${oeP(i.p[0]!)}·${oeP(oeBr(i)[0]!)} + ${oeP(i.p[1]!)}·${oeP(oeBr(i)[1]!)} + ${oeP(i.p[2]!)}·${oeP(oeBr(i)[2]!)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p + oeOmega(i)) < 0.25, hint: () => [note([1.6, -2.4], 'Ω₁₂ uses [g₁, g₂]', 14)] },
    { test: (p, i) => i.f !== 0 && Math.abs(p - 2 * i.p[2]!) < 0.25, hint: () => [note([1.6, -2.4], 'work out this bracket', 14)] },
    { test: (p, i) => Math.abs(p - i.p[2]!) < 0.25 && Math.abs(oeBr(i)[2]!) !== 1, hint: () => [note([1.6, -2.4], 'scale p₃ by the bracket', 14)] },
  ],
}));

interface OsI { kind: 'flat' | 'turn'; w: number; u0: V2 }
const OS_P = mkPlot(0, 1, -3, 3, 6, 9, 0, 0);
const osRun = memo((i: OsI) => traj((_t, x) => [i.w * x[1]!, -i.w * x[0]!], [i.u0[0], i.u0[1]], 1, 200));
const osF = (i: OsI) => (t: number) => { const R = osRun(i), k = clamp(Math.round(t * 200), 0, 200); return R[k]![0]!; };
/** Hint inset: u(0) on its circle in the (u₁, u₂) plane, turning clockwise when Ω₁₂ > 0. */
const OS_IC: V2 = [16.0, -1.9];
const osInset = (i: OsI): El2[] => {
  const s = 0.42, tip = addP(OS_IC, mulP(i.u0, s)), R = Math.hypot(...i.u0) * s, a0 = Math.atan2(i.u0[1], i.u0[0]) / D;
  return [seg([OS_IC[0] - 1.4, OS_IC[1]], [OS_IC[0] + 1.4, OS_IC[1]], 'fixed', 1), seg([OS_IC[0], OS_IC[1] - 1.3], [OS_IC[0], OS_IC[1] + 1.3], 'fixed', 1),
    circ(OS_IC, R, 'hint', false, true, 1.2), arr(OS_IC, tip, 'hint', 'u(0)', 2.5),
    ...(i.kind === 'turn' ? curl(OS_IC, R + 0.3, a0 + 10, a0 - 60, 'hint', undefined, 2.2) : []),
    note([OS_IC[0], OS_IC[1] - 1.6], i.kind === 'turn' ? 'u̇₁ = Ω₁₂u₂' : 'u̇ = 0', 13)];
};
P.push(defineProbe<OsI, number[]>({
  id: 'nonholonomic.optimal-input-rate/input-over-time', concept: 'nonholonomic.optimal-input-rate', pattern: 'sketch-curve',
  prompt: 'Sketch the optimal u₁ over time.', difficulty: 3,
  generate: (r) => { const kind = r.pick(['flat', 'turn'] as const); return { kind, w: kind === 'flat' ? 0 : r.pick([PI, 2 * PI]), u0: r.pick([[2, 0], [0, 2], [-2, 1], [1.5, -1.5]] as V2[]) }; },
  scene: (i) => scene2([-1.6, -3.6, 17.8, 4.4],
    ...axesP(OS_P, 't', 'u₁', [-3, -2, -1, 1, 2, 3], [0, 0.5, 1]),
    pt(OS_P.P(0, i.u0[0]), 'given', 'u₁(0)'),
    txt([12.6, 3.7], i.kind === 'flat' ? 'g₁ = (1, 0, 1)' : 'g₁ = (1, 0, −q₂)', 'given', 16),
    txt([12.6, 3.0], i.kind === 'flat' ? 'g₂ = (0, 1, 1)' : 'g₂ = (0, 1, q₁)', 'given', 16),
    txt([12.6, 1.9], i.kind === 'flat' ? 'p = (1, 2, 1)' : `p₃ = ${i.w === PI ? 'π/2' : 'π'}`, 'accent', 17),
    txt([12.6, 0.8], `u(0) = (${n(i.u0[0])}, ${n(i.u0[1])})`, 'accent', 16),
    txt([12.6, -0.4], 'u̇ = Ω u', 'given', 17)),
  widget: () => skW(OS_P),
  truth: (i) => skT(OS_P, osF(i)),
  judge: skShape((i: OsI) => skT(OS_P, osF(i)), 0.12 * (OS_P.Y(3) - OS_P.Y(-3))),
  reveal: (i) => curveP(OS_P, osF(i), 0, 1, 'truth', 3, false, 50),
  hints: (i) => [
    [box([12.6, 3.35], 3.6, 1.4)],
    [note([12.6, -1.2], i.kind === 'flat' ? '[g₁, g₂] = 0' : '[g₁, g₂] = (0, 0, 2)', 14)],
    [note([12.6, -2.0], i.kind === 'flat' ? 'Ω = 0: u fixed' : `turns ${i.w === PI ? 'half' : 'once'} in t = 1`, 14),
      ...osInset(i)],
    [mark(OS_P.P(0.5, osF(i)(0.5)), n(osF(i)(0.5)))],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'turn' && skRms(p, skT(OS_P, osF({ ...i, w: -i.w }))) < 0.5 && skRms(skT(OS_P, osF(i)), skT(OS_P, osF({ ...i, w: -i.w }))) > 0.8, hint: () => [note([12.6, -2.9], 'Ω₁₂ > 0: clockwise', 14)] },
    { test: (p, i) => i.kind === 'flat' && skRms(p, skT(OS_P, () => i.u0[0])) > 0.7, hint: () => [note([12.6, -2.9], 'no bracket, no turning', 14)] },
    { test: (p, i) => i.kind === 'turn' && skRms(p, skT(OS_P, () => i.u0[0])) < 0.5, hint: () => [note([12.6, -2.9], 'a bracket makes u rotate', 14)] },
  ],
}));

// ═════════════ nonholonomic.constant-norm-optimal ═════════════
interface CnI { r: number; w: number; a0: number; ts: number }
const cnU = (i: CnI, t: number): V2 => [i.r * Math.cos(i.a0 * D - i.w * t), i.r * Math.sin(i.a0 * D - i.w * t)];
const CN_P = mkPlot(0, 1, -3.5, 3.5, 7, 7, -12, 0);
P.push(defineProbe<CnI, V2>({
  id: 'nonholonomic.constant-norm-optimal/place-input', concept: 'nonholonomic.constant-norm-optimal', pattern: 'place-point',
  prompt: 'Place u at the marked time.', difficulty: 3,
  generate: (r) => ({ r: r.pick([2, 2.5, 3]), w: r.pick([PI, 2 * PI, -PI]), a0: r.pick([0, 30, 60, 120, 200, 300]), ts: r.pick([0.25, 0.4, 0.6, 0.75]) }),
  scene: (i) => scene2([-13.6, -4.2, 4.4, 4.2], { k: 'grid', step: 1, role: 'fixed' },
    ...axesP(CN_P, 't', 'u₁', [-3, -2, -1, 1, 2, 3], [0, 0.5, 1]),
    ...curveP(CN_P, (t) => cnU(i, t)[0], 0, 1, 'given', 2.5, false, 50),
    seg(CN_P.P(i.ts, -3.5), CN_P.P(i.ts, 3.5), 'accent', 2, true), pt(CN_P.P(i.ts, cnU(i, i.ts)[0]), 'accent', `t = ${n(i.ts)}`, 6),
    txt([3.4, -0.4], 'u₁', 'fixed', 14), txt([0.35, 3.7], 'u₂', 'fixed', 14),
    arr([0, 0], cnU(i, 0), 'given', 'u(0)', 3)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: (i) => clP(cnU(i, i.ts)),
  judge: (p, i) => { const c = cnU(i, i.ts)[0], e = Math.abs(p[0] - c) + Math.abs(Math.hypot(p[0], p[1]) - i.r); return { ok: Math.abs(p[0] - c) <= 0.25 && Math.abs(Math.hypot(p[0], p[1]) - i.r) <= 0.25, err: e }; },
  reveal: (i) => [truthArrow([0, 0], cnU(i, i.ts), `u(${n(i.ts)})`), { k: 'circle', c: [0, 0], r: i.r, role: 'truth', dash: true }],
  hints: (i) => [
    [ring(cnU(i, 0), 0.4), note([-2.0, 3.6], `‖u(0)‖ = ${n(i.r)}`, 14)],
    [note([-2.0, 3.0], '‖u‖ never changes', 14)],
    [circ([0, 0], i.r, 'hint', false, true, 2)],
    [seg([cnU(i, i.ts)[0], -4], [cnU(i, i.ts)[0], 4], 'hint', 2, true), note([-2.0, 2.4], `u₁ = ${n(cnU(i, i.ts)[0])}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[0] - cnU(i, i.ts)[0]) <= 0.25 && Math.abs(Math.hypot(p[0], p[1]) - i.r) > 0.25, hint: () => [note([-2.0, -3.1], 'size stays ‖u(0)‖', 14)] },
    { test: (p, i) => Math.abs(p[0] - cnU(i, i.ts)[0]) > 0.25 && Math.abs(Math.hypot(p[0], p[1]) - i.r) <= 0.25, hint: () => [note([-2.0, -3.1], 'read u₁ off the plot', 14)] },
  ],
}));

type CpK = 'rot' | 'half' | 'const' | 'slow' | 'ellipse' | 'ramp' | 'same' | 'decay';
const CP_F: Record<CpK, (t: number) => V2> = {
  rot: (t) => [2 * Math.cos(2 * PI * t), -2 * Math.sin(2 * PI * t)],
  half: (t) => [2 * Math.sin(PI * t), 2 * Math.cos(PI * t)],
  const: () => [1.5, -1],
  slow: (t) => [2.2 * Math.cos(PI * t + 1), 2.2 * Math.sin(PI * t + 1)],
  ellipse: (t) => [2 * Math.cos(2 * PI * t), Math.sin(2 * PI * t)],
  ramp: (t) => [3 * t - 1.5, 1],
  same: (t) => [2 * Math.sin(2 * PI * t), 2 * Math.sin(2 * PI * t)],
  decay: (t) => [2 * Math.exp(-1.5 * t) * Math.cos(2 * PI * t), 2 * Math.exp(-1.5 * t) * Math.sin(2 * PI * t)],
};
const CP_OK: CpK[] = ['rot', 'half', 'const', 'slow'], CP_BAD: CpK[] = ['ellipse', 'ramp', 'same', 'decay'];
const cpCard = (k: CpK): Scene2 => {
  const ts = xsOf(0, 1, 41), f = CP_F[k], S = 0.75;
  return card([-0.5, -2.4, 4.8, 2.4], seg([0, 0], [4, 0], 'fixed', 1.2), seg([0, -2.1], [0, 2.1], 'fixed', 1.2),
    poly(ts.map((t): V2 => clP([4 * t, S * f(t)[0]])), 'given', 2.5), poly(ts.map((t): V2 => clP([4 * t, S * f(t)[1]])), 'accent', 2.5, true),
    txt([4.45, S * f(1)[0]], 'u₁', 'given', 14), txt([4.45, S * f(1)[1] + (Math.abs(f(1)[1] - f(1)[0]) < 0.5 ? 0.45 : 0)], 'u₂', 'accent', 14));
};
interface CpI { ks: CpK[] }
/** Reveal: each card's size ‖u(t)‖ as a strip — flat for the ones that qualify. */
const cpNorms = (ks: readonly CpK[]): El2[] => ks.flatMap((k, j): El2[] => {
  const x0 = -4.1 + j * 2.2, y0 = -3.0, ok = CP_OK.includes(k), role: Role = ok ? 'truth' : 'fixed';
  return [txt([x0 - 0.15, y0 + 0.45], 'ABCD'[j]!, role, 13), seg([x0, y0], [x0 + 1.7, y0], 'fixed', 1),
    poly(xsOf(0, 1, 31).map((t): V2 => clP([x0 + 1.7 * t, y0 + 0.28 * Math.hypot(...CP_F[k](t))])), role, ok ? 2.5 : 2)];
});
P.push(defineProbe<CpI, number[]>({
  id: 'nonholonomic.constant-norm-optimal/pick-plots', concept: 'nonholonomic.constant-norm-optimal', pattern: 'pick-picture',
  prompt: 'Pick every input that could be least-squares optimal.', difficulty: 3,
  generate: (r) => { const m = r.int(1, 3); return { ks: r.shuffle([...r.shuffle([...CP_OK]).slice(0, m), ...r.shuffle([...CP_BAD]).slice(0, 4 - m)]) }; },
  scene: () => scene2([-4.6, -3.2, 4.6, 2.4],
    txt([-2.0, 1.6], 'u₁ solid', 'given', 18), txt([2.0, 1.6], 'u₂ dashed', 'accent', 18),
    txt([0, 0.3], 'drift-free, ∫‖u‖² least', 'fixed', 16), txt([0, -0.6], 'u̇ = Ω u, Ω skew', 'fixed', 16)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(cpCard) }),
  truth: ({ ks }) => ks.map((k, i) => (CP_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -1.6], ks.map((k, i) => (CP_OK.includes(k) ? 'ABCD'[i] : '')).filter(Boolean).join(' · '), 22), ...cpNorms(ks)],
  hints: ({ ks }) => [
    [box([0, -0.6], 4.6, 0.7)],
    [note([0, -1.3], 'u₁² + u₂² stays put', 14)],
    [note([-3.4, -1.7], `${ks.filter((k) => CP_OK.includes(k)).length} of 4 fit`, 14)],
    [note([2.6, -1.7], 'u₁ peaks ⇔ u₂ = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i] === 'ellipse'), hint: () => [note([0, 2.2], 'unequal peaks: size changes', 14)] },
    { test: (p, { ks }) => p.some((i) => ks[i] === 'same'), hint: () => [note([0, 2.2], 'both zero together: size dips', 14)] },
    { test: (p, { ks }) => ks.some((k, i) => k === 'const' && !p.includes(i)), hint: () => [note([0, 2.2], 'constant inputs also qualify', 14)] },
    { test: (p, { ks }) => p.some((i) => ks[i] === 'decay' || ks[i] === 'ramp'), hint: () => [note([0, 2.2], 'its size drifts', 14)] },
  ],
}));

// ═════════════ nonholonomic.same-optimum-other-costs ═════════════
// Least squares moves at constant speed r for T = 1, so the path has length r; capped at ‖u‖ ≤ s the fastest time is r/s.
interface MtI { r: number; s: number }
const MT_POOL = (() => {
  const out: MtI[] = [];
  for (const r of [2, 3, 4, 6]) for (const s of [1, 2, 3, 4]) { const T = r / s; if (s !== r && T <= 6 && Number.isInteger(T * 4)) out.push({ r, s }); }
  return out;
})();
const MT_K = 5 / 6;
P.push(defineProbe<MtI, number>({
  id: 'nonholonomic.same-optimum-other-costs/min-time', concept: 'nonholonomic.same-optimum-other-costs', pattern: 'place-point',
  prompt: 'Cap the speed. Find the fastest time.', difficulty: 3,
  generate: (r) => ({ ...r.pick(MT_POOL) }),
  scene: (i) => scene2([-1.6, -1.7, 7.6, 7.2],
    { k: 'numberline', from: 0, to: 6, step: 1, role: 'fixed' }, txt([6.9, -0.5], 't', 'fixed', 15),
    arr([0, 0], [0, 5.6], 'fixed', undefined, 1.8), txt([-0.7, 5.5], '‖u‖', 'fixed', 15),
    ...[2, 4, 6].map((v) => txt([-0.45, v * MT_K], n(v), 'fixed', 13)),
    rect(0, 0, 1, i.r * MT_K, 'given', true, 2), txt([1.25, i.r * MT_K + 0.35], `T = 1, ‖u‖ = ${i.r}`, 'given', 15),
    seg([0, i.s * MT_K], [6.3, i.s * MT_K], 'accent', 2, true), txt([6.3, i.s * MT_K + 0.35], `cap ${i.s}`, 'accent', 15),
    txt([3.5, 6.6], 'same path, ‖u‖ ≤ cap', 'fixed', 15)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'numberline' }),
  truth: (i) => cl(i.r / i.s),
  live: (_i, v) => (v > 0 ? [rect(0, 0, v, _i.s * MT_K, 'pred', true, 2)] : []),
  reveal: (i) => [rect(0, 0, i.r / i.s, i.s * MT_K, 'truth', false, 3), truthPoint([i.r / i.s, 0], `T = ${n(i.r / i.s)}`)],
  hints: (i) => [
    [box([0.5, i.r * MT_K / 2], 1.4, i.r * MT_K + 0.3)],
    [note([3.5, 5.9], 'area = path length', 14)],
    [note([3.5, 5.3], `same path: area ${i.r}`, 14)],
    [note([3.5, 4.7], `height ${i.s} × T`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - 1) < 0.13, hint: () => [note([3.5, -1.2], 'the cap changes T', 14)] },
    { test: (p, i) => Math.abs(p - i.s / i.r) < 0.13, hint: () => [note([3.5, -1.2], 'time = length ÷ speed', 14)] },
    { test: (p, i) => Math.abs(p - i.r * i.s) < 0.13, hint: () => [note([3.5, -1.2], 'faster cap, shorter time', 14)] },
  ],
}));

// Two speed profiles with the same area (same path, same T): ∫‖u‖ ties; ∫‖u‖² favours the constant one.
type SpK = 'tri' | 'ramp' | 'step';
const SP_F: Record<SpK, (t: number) => number> = { tri: (t) => 8 * (0.5 - Math.abs(t - 0.5)), ramp: (t) => 4 * t, step: (t) => (t < 0.5 ? 3 : 1) };
interface CpfI { kind: 'len' | 'sq'; constFirst: boolean; shape: SpK }
const spPlot = (x0: number, f: (t: number) => number, lab: string, role: Role): El2[] => {
  const p = mkPlot(0, 1, 0, 4, 3, 3.2, x0, 0);
  return [...axesP(p, 't', '‖u‖', [2, 4], [1]), ...curveP(p, f, 0, 1, role, 3, false, 60), { k: 'polyline', pts: [...xsOf(0, 1, 41).map((t): V2 => clP(p.P(t, Math.min(4, f(t))))), [p.X(1), 0], [p.X(0), 0]], closed: true, fill: true, role, width: 0, opacity: 0.18 } as El2, txt([x0 + 1.6, 4.4], lab, 'given', 20)];
};
const spCard = (lab: string): Scene2 => card([-2, -0.8, 2, 0.8], txt([0, 0], lab, 'given', 20));
P.push(defineProbe<CpfI, number>({
  id: 'nonholonomic.same-optimum-other-costs/cheaper-profile', concept: 'nonholonomic.same-optimum-other-costs', pattern: 'pick-picture',
  prompt: 'Which profile costs less?',
  promptFor: ({ kind }) => (kind === 'len' ? 'Which costs less in ∫‖u‖ dt?' : 'Which costs less in ∫‖u‖² dt?'), difficulty: 3,
  generate: (r) => ({ kind: r.pick(['len', 'sq'] as const), constFirst: r.pick([true, false]), shape: r.pick(['tri', 'ramp', 'step'] as const) }),
  scene: (i) => scene2([-1.4, -1.9, 10.4, 5.4],
    ...spPlot(0, i.constFirst ? () => 2 : SP_F[i.shape], 'A', i.constFirst ? 'given' : 'accent'),
    ...spPlot(5.6, i.constFirst ? SP_F[i.shape] : () => 2, 'B', i.constFirst ? 'accent' : 'given'),
    txt([4.5, -1.3], 'same path, same T', 'fixed', 15)),
  widget: () => ({ k: 'choice', options: [spCard('A cheaper'), spCard('B cheaper'), spCard('tie')] }),
  truth: (i) => (i.kind === 'len' ? 2 : i.constFirst ? 0 : 1),
  reveal: (i) => [truthText([4.5, 5.0], i.kind === 'len' ? 'both: 2' : `${i.constFirst ? 'A' : 'B'}: 4, ${i.constFirst ? 'B' : 'A'}: ${n(Number(simpson((t) => SP_F[i.shape](t) ** 2, 0, 1, 400).toFixed(2)))}`, 20)],
  hints: (i) => [
    [box([i.constFirst ? 1.6 : 7.2, 1.5], 3.6, 3.4)],
    [note([4.5, 5.0], i.kind === 'len' ? 'cost = area under ‖u‖' : 'cost = area under ‖u‖²', 14)],
    [note([4.5, 4.4], i.kind === 'len' ? 'compare shaded areas' : 'squaring punishes peaks', 14)],
    [note([4.5, 3.8], i.kind === 'len' ? 'constant: 2 × 1' : 'constant: 2² × 1', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'len' && p !== 2, hint: () => [note([4.5, -0.6], 'length ignores timing', 14)] },
    { test: (p, i) => i.kind === 'sq' && p === 2, hint: () => [note([4.5, -0.6], 'squares punish peaks', 14)] },
    { test: (p, i) => i.kind === 'sq' && p === (i.constFirst ? 1 : 0), hint: () => [note([4.5, -0.6], 'uneven speed costs more', 14)] },
  ],
}));

// ═════════════ nonholonomic.engel-system ═════════════
// q̇₁ = u₁, q̇₂ = u₂, q̇₃ = q₁u₂ − q₂u₁, q̇₄ = q₁²u₂.
const EN_G1: VF = (q) => [1, 0, -q[1]!, 0];
const EN_G2: VF = (q) => [0, 1, q[0]!, q[0]! ** 2];
const ENGEL_TXT = (x: number, y: number, size = 16): El2[] => [
  txt([x, y], 'q̇₁ = u₁', 'given', size), txt([x, y - 0.75], 'q̇₂ = u₂', 'given', size),
  txt([x, y - 1.5], 'q̇₃ = q₁u₂ − q₂u₁', 'given', size), txt([x, y - 2.25], 'q̇₄ = q₁² u₂', 'given', size)];
interface EbI { q1: number; q2: number; flip: boolean }
const ebT = memo((i: EbI): V2 => { const b = rnd(lieBr(i.flip ? EN_G2 : EN_G1, i.flip ? EN_G1 : EN_G2)([i.q1, i.q2, 0, 0]), 4); return [b[2]!, b[3]!]; });
P.push(defineProbe<EbI, V2>({
  id: 'nonholonomic.engel-system/bracket-vector', concept: 'nonholonomic.engel-system', pattern: 'place-vector',
  prompt: 'Draw the bracket’s (q₃, q₄) part here.', difficulty: 3,
  generate: (r) => ({ q1: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), q2: r.pick([-1, 0, 1]), flip: r.pick([true, false]) }),
  scene: (i) => scene2([-11.4, -4.2, 4.4, 4.2], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    rect(-11.3, -4.1, -4.6, 4.1, 'fixed', false, 0),
    txt([3.9, -0.45], 'q₃', 'fixed', 15), txt([0.45, 3.8], 'q₄', 'fixed', 15),
    ...ENGEL_TXT(-8.0, 3.5, 17),
    txt([-8.0, 0.3], `q₁ = ${n(i.q1)}, q₂ = ${n(i.q2)}`, 'accent', 17),
    txt([-8.0, -0.8], i.flip ? '[g₂, g₁] = ?' : '[g₁, g₂] = ?', 'accent', 22)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [1, 0], snap: 0.5 }),
  truth: (i) => ebT(i),
  tolerance: 0.3,
  reveal: (i) => [truthArrow([0, 0], ebT(i), `(${n(ebT(i)[0])}, ${n(ebT(i)[1])})`)],
  hints: (i) => [
    [box([-8.0, 2.4], 5.4, 3.4)],
    [note([-8.0, -1.7], '[f, g] = (∂g/∂q) f − (∂f/∂q) g', 13)],
    [note([-8.0, -2.5], '∂g₂/∂q₁ = (0, 0, 1, 2q₁)', 14)],
    [note([-8.0, -3.3], '∂g₁/∂q₂ = (0, 0, −1, 0)', 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] + ebT(i)[0], p[1] + ebT(i)[1]) < 0.3, hint: () => [note([-8.0, -4.0], 'order flips the sign', 13)] },
    { test: (p, i) => Math.abs(Math.abs(p[0]) - 1) < 0.3, hint: () => [note([-8.0, -4.0], 'both fields feed q₃', 13)] },
    { test: (p, i) => Math.abs(Math.abs(p[1]) - i.q1 * i.q1 * 2) < 0.3 && Math.abs(i.q1) !== 1, hint: () => [note([-8.0, -4.0], 'd(q₁²)/dq₁ = 2q₁', 13)] },
  ],
}));

// Optimal Engel inputs turn at Ω = 2(p₃ + p₄q₁): p₃, p₄ are constant, q₁ moves.
interface EtI { p3: number; p4: number; a: number }
const etRun = memo((i: EtI) => traj((_t, x) => { const w = 2 * (i.p3 + i.p4 * x[0]!); return [x[1]!, w * x[2]!, -w * x[1]!]; }, [0, 2 * Math.cos(i.a * D), 2 * Math.sin(i.a * D)], 1, 200));
const etQ = (i: EtI) => (t: number) => etRun(i)[clamp(Math.round(t * 200), 0, 200)]![0]!;
const etW = (i: EtI) => (t: number) => 2 * (i.p3 + i.p4 * etQ(i)(t));
const ET_POOL = (() => {
  const out: EtI[] = [];
  for (const p3 of [-1, -0.5, 0.5, 1]) for (const p4 of [-1, 0, 0, 1]) for (const a of [0, 45, 90, 180, 270]) {
    const i = { p3, p4, a }, qs = xsOf(0, 1, 41).map(etQ(i)), ws = qs.map((q) => 2 * (p3 + p4 * q));
    if (Math.max(...ws.map(Math.abs)) <= 4.5 && Math.max(...qs.map(Math.abs)) <= 2.4 && (p4 === 0 || Math.max(...qs) - Math.min(...qs) >= 1.2)) out.push(i);
  }
  return out;
})();
const ET_Q = mkPlot(0, 1, -2.5, 2.5, 3, 9, 0, 4.6);
const ET_W = mkPlot(0, 1, -5, 5, 5, 9, 0, -1.4);
P.push(defineProbe<EtI, number[]>({
  id: 'nonholonomic.engel-system/turn-rate-sketch', concept: 'nonholonomic.engel-system', pattern: 'sketch-curve',
  prompt: 'Sketch the turn rate Ω along this path.', difficulty: 3,
  generate: (r) => ({ ...r.pick(ET_POOL) }),
  scene: (i) => scene2([-1.6, -4.5, 16.2, 7.4],
    ...axesP(ET_Q, 't', 'q₁', [-2, -1, 1, 2]), ...curveP(ET_Q, etQ(i), 0, 1, 'given', 2.5, false, 60),
    ...axesP(ET_W, 't', 'Ω', [-4, -2, 2, 4], [0.5, 1]),
    ...ENGEL_TXT(12.8, 6.4, 15),
    txt([12.8, 2.6], 'Ω = 2(p₃ + p₄ q₁)', 'given', 16),
    txt([12.8, 1.4], `p₃ = ${n(i.p3)}, p₄ = ${n(i.p4)}`, 'accent', 16)),
  widget: () => skW(ET_W),
  truth: (i) => skT(ET_W, etW(i)),
  judge: skShape((i: EtI) => skT(ET_W, etW(i)), 0.6),
  reveal: (i) => curveP(ET_W, etW(i), 0, 1, 'truth', 3, false, 60),
  hints: (i) => [
    [box([12.8, 2.6], 4.2, 0.7)],
    [note([12.8, 0.4], 'p₃, p₄ stay fixed', 14)],
    [note([12.8, -0.4], i.p4 === 0 ? 'no q₁ term left' : `Ω = ${n(2 * i.p3)} ${i.p4 > 0 ? '+' : '−'} 2q₁`, 14)],
    [mark(ET_W.P(0, etW(i)(0)), `Ω(0) = ${n(2 * i.p3)}`)],
  ],
  misconceptions: [
    { test: (p, i) => i.p4 === 0 && skRms(p, skT(ET_W, () => 2 * i.p3)) > 0.6, hint: () => [note([12.8, -1.4], 'p₄ = 0: Ω is fixed', 14)] },
    { test: (p, i) => i.p4 !== 0 && skRms(p, skT(ET_W, () => skV(ET_W, p, 0))) < 0.25, hint: () => [note([12.8, -1.4], 'q₁ moves, so Ω moves', 14)] },
    {
      test: (p, i) => {
        if (i.p4 === 0) return false;
        const qs = xsOf(0, 1, 31).map(etQ(i)), k = qs.reduce((b, q, j) => (Math.abs(q) > Math.abs(qs[b]!) ? j : b), 0);
        return Math.sign(skV(ET_W, p, k) - 2 * i.p3) === -Math.sign(i.p4 * qs[k]!);
      },
      hint: () => [note([12.8, -1.4], 'check the sign of p₄', 14)],
    },
  ],
}));

// Growth after level-3 brackets: Engel reaches all 4 directions (2, 3, 4); other systems stop earlier or need 5.
interface GwSys { eq: string[]; g1: VF; g2: VF; b12: string; b112: string; b212: string }
const GW_SYS: GwSys[] = [
  { eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁', 'q̇₄ = q₁² u₂'], g1: EN_G1, g2: EN_G2, b12: '(0, 0, 2, 2q₁)', b112: '(0, 0, 0, 2)', b212: '0' },
  { eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁'], g1: (q) => [1, 0, -q[1]!], g2: (q) => [0, 1, q[0]!], b12: '(0, 0, 2)', b112: '0', b212: '0' },
  { eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁', 'q̇₄ = q₁² u₂', 'q̇₅ = q₂² u₁'], g1: (q) => [1, 0, -q[1]!, 0, q[1]! ** 2], g2: (q) => [0, 1, q[0]!, q[0]! ** 2, 0], b12: '(0, 0, 2, 2q₁, −2q₂)', b112: '(0, 0, 0, 2, 0)', b212: '(0, 0, 0, 0, −2)' },
  { eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₂ u₁', 'q̇₄ = q₃ u₁'], g1: chG1(4), g2: chG2(4), b12: '(0, 0, −1, 0)', b112: '(0, 0, 0, 1)', b212: '0' },
];
/** Rank of {g₁, g₂, [g₁, g₂], [g₁, [g₁, g₂]], [g₂, [g₁, g₂]]} at a generic point. */
const gwRank = memo((k: number) => {
  const S = GW_SYS[k]!, nn = S.eq.length, q = [0.37, -0.61, 0.23, 0.41, -0.29].slice(0, nn), b = lieBr(S.g1, S.g2);
  return rank([S.g1(q), S.g2(q), b(q), lieBr(S.g1, b)(q), lieBr(S.g2, b)(q)].map((v) => rnd(v, 3)) as Mat);
});
interface GwI { k: number }
P.push(defineProbe<GwI, number>({
  id: 'nonholonomic.engel-system/growth', concept: 'nonholonomic.engel-system', pattern: 'count',
  prompt: 'How many directions with brackets up to level 3?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, GW_SYS.length - 1) }),
  scene: ({ k }) => scene2([-0.6, -3.6, 12.6, 3.4],
    ...GW_SYS[k]!.eq.map((e, j): El2 => txt([2.4, 2.8 - j * 0.8], e, 'given', 16)),
    txt([8.6, 2.8], 'level 1: g₁, g₂', 'given', 15), txt([8.6, 1.9], `[g₁, g₂] = ${GW_SYS[k]!.b12}`, 'accent', 15),
    txt([8.6, 0.8], 'level 3:', 'given', 15), txt([8.6, 0.1], '[g₁, [g₁, g₂]], [g₂, [g₁, g₂]]', 'given', 14),
    txt([8.6, -0.9], `${GW_SYS[k]!.eq.length} states`, 'fixed', 13)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ k }) => gwRank(k),
  reveal: ({ k }) => [truthText([8.6, -3.0], `growth (2, 3, ${gwRank(k)})`, 20)],
  hints: ({ k }) => [
    [box([8.6, 1.9], 5.4, 0.6)],
    [note([2.4, -1.6], 'differentiate it along g₁, g₂', 13)],
    [note([8.6, -1.6], `[g₁, [g₁, g₂]] = ${GW_SYS[k]!.b112}`, 14)],
    [note([8.6, -2.3], `[g₂, [g₁, g₂]] = ${GW_SYS[k]!.b212}`, 14)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === GW_SYS[k]!.eq.length && gwRank(k) < p, hint: () => [note([2.4, -3.0], 'level 3 adds nothing new', 14)] },
    { test: (p, { k }) => p === 3 && gwRank(k) > 3, hint: () => [note([2.4, -3.0], 'the new brackets add directions', 14)] },
    { test: (p) => p > 5, hint: () => [note([2.4, -3.0], 'count independent ones only', 14)] },
  ],
}));

// ═════════════ nonholonomic.engel-elliptic-inputs ═════════════
// u = r(sin α, cos α) (α from the u₂ axis, growing clockwise) obeys α̈ = δ sin α with δ = 2p₄r: a pendulum whose
// rest point is α = π (u pointing down). From there it clears the top (α = 0) iff α̇² > 4δ.
type TsK = 'turn' | 'swing' | 'still';
interface TsI { p4: number; r: number; w: number }
const tsD = (i: { p4: number; r: number }) => 2 * i.p4 * i.r;
const tsKind = (i: TsI): TsK => (i.w === 0 ? 'still' : i.w * i.w > 4 * tsD(i) ? 'turn' : 'swing');
const TS_POOL = (() => {
  const out: TsI[] = [];
  for (const p4 of [0.25, 0.5, 1]) for (const r of [1, 2]) for (const w of [0, 0.5, 1, 1.5, 2, 2.5, 3, 3.5, 4, -1, -2, -3]) {
    const d = 2 * p4 * r;
    if (Math.abs(w * w - 4 * d) >= 0.75 && Math.abs(w) <= 3.5 + d) out.push({ p4, r, w });
  }
  return out;
})();
const TS_ORDER: TsK[] = ['turn', 'swing', 'still'];
/** Screen point on a circle of radius R about c for input angle α (rad): u = (sin α, cos α). */
const uAt = (c: V2, R: number, al: number): V2 => [c[0] + R * Math.sin(al), c[1] + R * Math.cos(al)];
const tsCard = (k: TsK): Scene2 => {
  const c: V2 = [0, 0.3], frame: El2[] = [circ(c, 1, 'fixed', false, true, 1.5), seg([0, -0.85], [0, 1.45], 'fixed', 1), pt(uAt(c, 1, 0), 'fixed', undefined, 3)];
  if (k === 'turn') return card([-2, -1.6, 2, 1.8], ...frame, poly(xsOf(PI + 0.2, 3 * PI - 0.35, 40).map((a) => clP(uAt(c, 1, a))), 'given', 3), arr(clP(uAt(c, 1, 3 * PI - 0.5)), clP(uAt(c, 1, 3 * PI - 0.2)), 'given', undefined, 3), txt([0, -1.3], 'keeps turning', 'given', 15));
  if (k === 'swing') return card([-2, -1.6, 2, 1.8], ...frame, poly(xsOf(PI - 1, PI + 1, 30).map((a) => clP(uAt(c, 1, a))), 'given', 3), arr(clP(uAt(c, 1, PI + 0.85)), clP(uAt(c, 1, PI + 1.08)), 'given', undefined, 3), arr(clP(uAt(c, 1, PI - 0.85)), clP(uAt(c, 1, PI - 1.08)), 'given', undefined, 3), txt([0, -1.3], 'swings back', 'given', 15));
  return card([-2, -1.6, 2, 1.8], ...frame, arr(c, clP(uAt(c, 1, PI)), 'given', undefined, 3), txt([0, -1.3], 'stays put', 'given', 15));
};
/** The (u₁, u₂) frame of the input circle. */
const uFrame = (c: V2, R: number): El2[] => [
  seg([c[0] - R - 0.5, c[1]], [c[0] + R + 0.5, c[1]], 'fixed', 1.2), seg([c[0], c[1] - R - 0.5], [c[0], c[1] + R + 0.5], 'fixed', 1.2),
  txt([c[0] + R + 0.8, c[1] - 0.3], 'u₁', 'fixed', 14), txt([c[0] + 0.35, c[1] + R + 0.7], 'u₂', 'fixed', 14),
  circ(c, R, 'fixed', false, true, 1.5)];
const TS_C: V2 = [0, 0];
const TS_BX = 9.0, TS_BY = -2.6, TS_BS = 0.28;
P.push(defineProbe<TsI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/turn-or-swing', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'pick-picture',
  prompt: 'What does the input direction do?', difficulty: 3,
  generate: (r) => ({ ...r.pick(TS_POOL) }),
  scene: (i) => scene2([-3.4, -3.2, 10.4, 3.4],
    ...uFrame(TS_C, 2), arr(TS_C, uAt(TS_C, 2, PI), 'given', 'u', 3),
    txt([0.75, 2.55], 'α = 0', 'fixed', 13), txt([0.75, -2.55], 'α = π', 'fixed', 13),
    ...(i.w !== 0 ? curl(TS_C, 2.5, -90, -90 - Math.sign(i.w) * 35, 'accent') : []),
    txt([5.2, 2.7], 'u = r(sin α, cos α)', 'given', 16), txt([5.2, 1.9], 'α̈ = δ sin α', 'given', 18),
    txt([5.2, 1.0], `δ = 2p₄r = ${n(tsD(i))}`, 'accent', 18),
    txt([5.2, 0.1], `α̇(0) = ${n(i.w)}`, 'accent', 18), txt([5.2, -0.7], 'α(0) = π', 'given', 16)),
  widget: () => ({ k: 'choice', options: TS_ORDER.map(tsCard) }),
  truth: (i) => TS_ORDER.indexOf(tsKind(i)),
  reveal: (i) => {
    const k = tsKind(i), d = tsD(i), e = (i.w * i.w) / 2, sg = Math.sign(i.w) || 1;
    const path: El2[] = k === 'turn' ? [poly(xsOf(PI, 3 * PI - 0.3, 60).map((a) => clP(uAt(TS_C, 2, PI + sg * (a - PI)))), 'truth', 3), arr(clP(uAt(TS_C, 2, PI + sg * (2 * PI - 0.45))), clP(uAt(TS_C, 2, PI + sg * (2 * PI - 0.2))), 'truth', undefined, 3)]
      : k === 'swing' ? (() => { const am = Math.acos(clamp(1 - (i.w * i.w) / (2 * d), -1, 1)); return [poly(xsOf(PI - am, PI + am, 40).map((a) => clP(uAt(TS_C, 2, a))), 'truth', 3.5), pt(uAt(TS_C, 2, PI - am), 'truth', undefined, 5), pt(uAt(TS_C, 2, PI + am), 'truth', undefined, 5)]; })()
        : [pt(uAt(TS_C, 2, PI), 'truth', undefined, 8)];
    return [...path,
      rect(TS_BX - 0.35, TS_BY, TS_BX + 0.35, TS_BY + Math.min(e, 20) * TS_BS, 'truth', true, 1.5), txt([TS_BX, TS_BY - 0.35], '½α̇²', 'truth', 13),
      seg([TS_BX - 0.9, TS_BY + 2 * d * TS_BS], [TS_BX + 0.9, TS_BY + 2 * d * TS_BS], 'given', 2, true), txt([TS_BX - 1.6, TS_BY + 2 * d * TS_BS + 0.3], `top: 2δ = ${n(2 * d)}`, 'given', 13),
      truthText([5.2, -1.6], k === 'turn' ? 'over the top' : k === 'swing' ? 'falls short' : 'rests at α = π', 18)];
  },
  hints: (i) => [
    [box([5.2, 1.9], 3.0, 0.7)],
    [note([5.2, -1.6], 'a pendulum in α', 14)],
    [note([5.2, -2.2], 'top needs α̇² > 4δ', 14)],
    [note([5.2, -2.8], `α̇(0)² = ${n(i.w * i.w)}, 4δ = ${n(4 * tsD(i))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => p === 2 && i.w !== 0, hint: () => [note([-0.4, 3.0], 'it starts turning', 14)] },
    { test: (p, i) => p === 0 && tsKind(i) === 'swing', hint: () => [note([-0.4, 3.0], 'too slow for the top', 14)] },
    { test: (p, i) => p === 1 && tsKind(i) === 'turn', hint: () => [note([-0.4, 3.0], 'fast enough to clear', 14)] },
    { test: (p, i) => p !== 2 && i.w === 0, hint: () => [note([-0.4, 3.0], 'α = π is a rest point', 14)] },
  ],
}));

// The first integral α̇² = b − 2δ cos α: from α̇ at the bottom (α = π), the rate at the top (α = 2π) is √(α̇² − 4δ).
interface RtI { d: number; w: number }
const RT_POOL = (() => {
  const out: RtI[] = [];
  for (const w of [1.5, 2, 2.5, 3, 3.5]) for (const b of [0.25, 1, 2.25, 4, 6.25]) { const d = (w * w - b) / 4; if (d >= 0.25 && d <= 3 && Number.isInteger(d * 4)) out.push({ d, w }); }
  return out;
})();
const rtV = (i: RtI) => (al: number) => Math.sqrt(Math.max(0, i.w * i.w - 2 * i.d * (1 + Math.cos(al))));
const RT_P = mkPlot(PI, 3 * PI, 0, 4, 5, 9, 0, 0);
const piLab = (v: number) => { const k = Math.round((v / PI) * 2); return k % 2 === 0 ? (k === 2 ? 'π' : `${k / 2}π`) : `${k}π/2`; };
P.push(defineProbe<RtI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/rate-at-top', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'set-value',
  prompt: 'Set α̇ as the input passes the top.', difficulty: 3,
  generate: (r) => ({ ...r.pick(RT_POOL) }),
  scene: (i) => scene2([-1.6, -1.4, 15.6, 6.4],
    ...axesP(RT_P, 'α', 'α̇', [1, 2, 3, 4], [1.5 * PI, 2 * PI, 2.5 * PI, 3 * PI], piLab),
    txt([0, -0.42], 'π', 'fixed', 13),
    ...curveP(RT_P, rtV(i), PI, 1.5 * PI, 'given', 3, false, 30),
    pt(RT_P.P(PI, i.w), 'given', `α̇ = ${n(i.w)}`),
    seg(RT_P.P(2 * PI, 0), RT_P.P(2 * PI, 4), 'accent', 2, true), txt(RT_P.P(2 * PI + 0.25, 4.3), '?', 'accent', 20), txt(addP(RT_P.P(2 * PI, 0), [0, -0.85]), 'top', 'accent', 13),
    txt([12.6, 5.0], 'α̈ = δ sin α', 'given', 18), txt([12.6, 4.0], `δ = ${n(i.d)}`, 'accent', 19)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(rtV(i)(2 * PI)),
  tolerance: 0.08,
  live: (_i, v) => [pt(RT_P.P(2 * PI, v), 'pred', undefined, 7)],
  reveal: (i) => [...curveP(RT_P, rtV(i), 1.5 * PI, 3 * PI, 'truth', 3, true, 60), truthPoint(RT_P.P(2 * PI, rtV(i)(2 * PI)), n(rtV(i)(2 * PI)))],
  hints: (i) => [
    [ring(RT_P.P(PI, i.w), 0.4)],
    [note([12.6, 2.9], '½α̇² + δ cos α holds', 13)],
    [note([12.6, 2.2], 'cos α: −1 → +1', 14)],
    [note([12.6, 1.5], `start: ½·${n(i.w)}² − ${n(i.d)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.w) < 0.08, hint: () => [note([12.6, 0.4], 'it slows on the climb', 14)] },
    { test: (p, i) => Math.abs(p - Math.sqrt(i.w * i.w - 2 * i.d)) < 0.08, hint: () => [note([12.6, 0.4], 'the climb costs 2δ', 14)] },
    { test: (p, i) => Math.abs(p - (i.w * i.w - 4 * i.d)) < 0.08 && Math.abs(i.w * i.w - 4 * i.d - 1) > 0.01, hint: () => [note([12.6, 0.4], 'take the square root', 14)] },
  ],
}));

// H* has no q₃, q₄ (Engel) — any costate whose qᵢ never appears in the fields stays constant.
interface CcSys { name: string; eq: string[]; g1: VF; g2: VF }
const CC_SYS: CcSys[] = [
  { name: 'Engel', eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁', 'q̇₄ = q₁² u₂'], g1: EN_G1, g2: EN_G2 },
  { name: 'Brockett', eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁'], g1: (q) => [1, 0, -q[1]!], g2: (q) => [0, 1, q[0]!] },
  { name: 'chain', eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₂ u₁', 'q̇₄ = q₃ u₁'], g1: chG1(4), g2: chG2(4) },
  { name: 'five', eq: ['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁', 'q̇₄ = q₁² u₂', 'q̇₅ = q₂² u₁'], g1: (q) => [1, 0, -q[1]!, 0, q[1]! ** 2], g2: (q) => [0, 1, q[0]!, q[0]! ** 2, 0] },
];
/** Indices of the states no field depends on (numeric partials at a few points). */
const ccFree = memo((k: number): number[] => {
  const S = CC_SYS[k]!, nn = S.eq.length, pts = [[0.3, -0.7, 0.2, 0.5, -0.4], [-1.1, 0.6, -0.3, 0.9, 0.8]].map((q) => q.slice(0, nn));
  return Array.from({ length: nn }, (_, j) => j).filter((j) => pts.every((q) => [S.g1, S.g2].every((g) => dirD(g, q, q.map((_, m) => (m === j ? 1 : 0))).every((x) => Math.abs(x) < 1e-6))));
});
const ccCard = (j: number): Scene2 => card([-1.6, -1.2, 1.6, 1.2], txt([0, 0.15], `p${sub(j + 1)}`, 'given', 26), txt([0, -0.8], `ṗ${sub(j + 1)} = 0?`, 'fixed', 13));
interface CoI { k: number }
P.push(defineProbe<CoI, number[]>({
  id: 'nonholonomic.engel-elliptic-inputs/constant-costates', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'pick-picture',
  prompt: 'Which costates stay constant on the optimum?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, CC_SYS.length - 1) }),
  scene: ({ k }) => scene2([-0.6, -3.4, 11.6, 3.4],
    ...CC_SYS[k]!.eq.map((e, j): El2 => txt([2.6, 2.6 - j * 0.85], e, 'given', 17)),
    txt([8.2, 2.4], 'H* = −½Σ(pᵀgᵢ)²', 'given', 17), txt([8.2, 1.4], 'ṗᵢ = −∂H*/∂qᵢ', 'given', 17),
    txt([8.2, 0.2], 'p, q along the optimum', 'fixed', 13)),
  widget: ({ k }) => ({ k: 'pick', options: CC_SYS[k]!.eq.map((_, j) => ccCard(j)) }),
  truth: ({ k }) => ccFree(k),
  reveal: ({ k }) => [...ccFree(k).map((j): El2 => truthArrow([5.3, 2.6 - j * 0.85], [4.7, 2.6 - j * 0.85])), truthText([8.2, -1.0], ccFree(k).map((j) => `p${sub(j + 1)}`).join(', ') + ' fixed', 18)],
  hints: ({ k }) => [
    [box([2.6, 2.6 - (CC_SYS[k]!.eq.length - 1) * 0.425], 4.4, CC_SYS[k]!.eq.length * 0.85)],
    [note([8.2, -1.8], 'no qᵢ in H* ⇒ ṗᵢ = 0', 14)],
    [note([8.2, -2.4], 'look for each qᵢ', 14)],
    [note([8.2, -3.0], `uses: ${CC_SYS[k]!.eq.map((_, j) => j).filter((j) => !ccFree(k).includes(j)).map((j) => `q${sub(j + 1)}`).join(', ')}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => !ccFree(i.k).includes(j)), hint: (i, p) => { const j = (p ?? []).find((x) => !ccFree(i.k).includes(x)) ?? 0; return [note([5.0, -3.0], `q${sub(j + 1)} appears in H*`, 14)]; } },
    { test: (p, i) => ccFree(i.k).some((j) => !p.includes(j)), hint: (i, p) => { const j = ccFree(i.k).find((x) => !(p ?? []).includes(x)) ?? 0; return [note([5.0, -3.0], `q${sub(j + 1)} never appears`, 14)]; } },
  ],
}));

// The input direction turns at α̇ = Ω₁₂ = pᵀ[g₁, g₂] = 2(p₃ + p₄q₁).
interface ArI { p3: number; p4: number; q1: number; al: number }
const arRate = memo((i: ArI) => cl(Number(dot3([0, 0, i.p3, i.p4], lieBr(EN_G1, EN_G2)([i.q1, 0.3, 0, 0])).toFixed(4))));
const AR_POOL = (() => {
  const out: ArI[] = [];
  for (const p3 of [-1, -0.5, 0.5, 1]) for (const p4 of [-1, -0.5, 0.5, 1]) for (const q1 of [-2, -1, 1, 2]) for (const al of [40, 130, 220, 310]) {
    const v = 2 * (p3 + p4 * q1);
    if (v !== 0 && Math.abs(v) <= 5) out.push({ p3, p4, q1, al });
  }
  return out;
})();
const AR_C: V2 = [0, 0];
const arCurl = (i: ArI, v: number, role: Role): El2[] => {
  const b = 90 - i.al, R = 2.45;
  return Math.abs(v) < 1e-9 ? [] : curl(AR_C, R, b, b - clamp(v, -6, 6) * 0.25 / D, role, undefined, 3);
};
P.push(defineProbe<ArI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/angle-rate', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'set-value',
  prompt: 'How fast does the input direction turn?', difficulty: 3,
  generate: (r) => ({ ...r.pick(AR_POOL) }),
  scene: (i) => scene2([-3.4, -3.4, 11.4, 3.4],
    ...uFrame(AR_C, 2), arr(AR_C, clP(uAt(AR_C, 2, i.al * D)), 'given', 'u', 3),
    arcE(AR_C, 0.7, 90 - i.al, 90, 'accent'), txt(clP(uAt(AR_C, 1.0, (i.al / 2) * D)), 'α', 'accent', 15),
    ...ENGEL_TXT(5.6, 2.9, 15),
    txt([9.6, 2.9], 'u = r(sin α, cos α)', 'given', 14), txt([9.6, 2.15], 'u̇ = Ω u', 'given', 16), txt([9.6, 1.4], 'Ω₁₂ = pᵀ[g₁, g₂]', 'given', 15),
    txt([7.6, -0.7], `p₃ = ${n(i.p3)}, p₄ = ${n(i.p4)}`, 'accent', 17), txt([7.6, -1.5], `q₁ = ${n(i.q1)}`, 'accent', 17),
    txt([7.6, -2.6], 'α̇ > 0: clockwise', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => arRate(i),
  live: (i, v) => arCurl(i, v, 'pred'),
  reveal: (i) => [...arCurl(i, arRate(i), 'truth'), truthText([7.6, -3.2], `α̇ = ${n(arRate(i))}`, 20)],
  hints: (i) => [
    [box([9.6, 1.4], 3.2, 0.6)],
    [note([9.6, 0.6], 'α̇ = Ω₁₂', 15)],
    [note([4.4, -0.2], '[g₁, g₂] = (0, 0, 2, 2q₁)', 14)],
    [note([4.4, -3.0], `2(${n(i.p3)} + ${i.p4 < 0 ? `(${n(i.p4)})` : n(i.p4)}·${i.q1 < 0 ? `(${n(i.q1)})` : n(i.q1)})`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p + arRate(i)) < 0.2, hint: () => [note([4.4, 3.2], 'α̇ = +Ω₁₂', 14)] },
    { test: (p, i) => Math.abs(p - arRate(i) / 2) < 0.2, hint: () => [note([4.4, 3.2], 'the bracket carries 2s', 14)] },
    { test: (p, i) => Math.abs(p - 2 * i.p3) < 0.2 && i.p4 * i.q1 !== 0, hint: () => [note([4.4, 3.2], 'q₁ enters with p₄', 14)] },
  ],
}));

// Adding q̇₅ = q₂²u₁ tilts the pendulum: α̈ = 2r(p₄ sin α − p₅ cos α), so u rests opposite to (p₅, p₄).
const EX_G1: VF = (q) => [1, 0, -q[1]!, 0, q[1]! ** 2];
const EX_G2: VF = (q) => [0, 1, q[0]!, q[0]! ** 2, 0];
interface ShpI { p4: number; p5: number }
/** α̈ = c₁u₁ + c₂u₂ with cⱼ = pᵀ ∂[g₁, g₂]/∂qⱼ; the stable rest direction of u (screen angle). */
const spRest = memo((i: ShpI) => {
  const B = lieBr(EX_G1, EX_G2), q = [0.4, -0.3, 0, 0, 0], p = [0, 0, 0, i.p4, i.p5];
  const c1 = dot3(p, dirD(B, q, [1, 0, 0, 0, 0])), c2 = dot3(p, dirD(B, q, [0, 1, 0, 0, 0]));
  return { c1: cl(Number(c1.toFixed(4))), c2: cl(Number(c2.toFixed(4))), th: Math.atan2(-c1, c2) };
});
const SP_POOL: ShpI[] = (() => { const out: ShpI[] = []; for (const p4 of [-1, 0, 1, 2]) for (const p5 of [-1, 0, 1, 2]) if (p4 !== 0 || p5 !== 0) out.push({ p4, p5 }); return out; })();
const SP_C: V2 = [0, 0];
P.push(defineProbe<ShpI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/shifted-pendulum', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'set-angle',
  prompt: 'Where does the input direction come to rest?', difficulty: 4,
  generate: (r) => ({ ...r.pick(SP_POOL) }),
  scene: (i) => scene2([-3.4, -3.4, 11.4, 3.4],
    ...uFrame(SP_C, 2),
    ...['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₁u₂ − q₂u₁', 'q̇₄ = q₁² u₂', 'q̇₅ = q₂² u₁'].map((e, j): El2 => txt([5.6, 2.9 - j * 0.7], e, j === 4 ? 'accent' : 'given', 15)),
    txt([9.8, 2.9], 'u = r(sin α, cos α)', 'given', 14), txt([9.8, 2.2], 'α̇ = pᵀ[g₁, g₂]', 'given', 15),
    txt([7.6, -0.9], `p₄ = ${n(i.p4)}, p₅ = ${n(i.p5)}`, 'accent', 17), txt([7.6, -1.7], 'r = 1', 'accent', 17)),
  widget: () => ({ k: 'angle', center: SP_C, radius: 2, start: 0.39 }),
  truth: (i) => cl(spRest(i).th),
  reveal: (i) => { const th = spRest(i).th, tip: V2 = [2 * Math.cos(th), 2 * Math.sin(th)]; return [truthArrow(SP_C, clP(tip)), ...curl(SP_C, 2.4, th / D - 30, th / D + 30, 'truth'), truthText([7.6, -3.0], 'rest here', 18)]; },
  hints: (i) => [
    [box([5.6, 2.9 - 4 * 0.7], 3.2, 0.55)],
    [note([7.6, -2.5], '[g₁, g₂] gains −2q₂', 14)],
    [note([7.6, -3.1], 'α̈ = 2r(p₄ sin α − p₅ cos α)', 13)],
    [arr(SP_C, clP([1.6 * i.p5 / Math.hypot(i.p4, i.p5), 1.6 * i.p4 / Math.hypot(i.p4, i.p5)]), 'hint', '(p₅, p₄)', 2.5), note([-1.8, -3.0], 'rest points away', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.p5 !== 0 && Math.abs(((p + PI / 2 + 3 * PI) % (2 * PI)) - PI) < 8 * D, hint: () => [note([-0.6, 3.0], 'p₅ tilts the pendulum', 14)] },
    { test: (p, i) => Math.abs(((p - spRest(i).th + 4 * PI) % (2 * PI)) - PI) < 8 * D, hint: () => [note([-0.6, 3.0], 'that balance is unstable', 14)] },
  ],
}));

// Why a pendulum: α̇ = Ω = 2(p₃ + p₄q₁) with p₃, p₄ constant, so α̈ = 2p₄q̇₁ = 2p₄u₁ = 2p₄ r sin α.
interface TaI { al: number; r: number; p4: number }
const TA_S = 1.15;
const taTruth = (i: TaI) => cl(2 * i.p4 * i.r * Math.sin(i.al * D));
const taTip = (i: TaI): V2 => clP([TA_S * i.r * Math.sin(i.al * D), TA_S * i.r * Math.cos(i.al * D)]);
const TA_P = mkPlot(0, 2 * PI, -4.5, 4.5, 2.4, 3.8, 4.9, -2.3);
/** A turn of the input arrow: positive α̈ turns it clockwise (α grows from u₂ toward u₁). */
const taCurl = (i: TaI, v: number, role: Role): El2[] => {
  const b = 90 - i.al, R = TA_S * i.r + 0.4;
  return Math.abs(v) < 1e-9 ? [] : curl([0, 0], R, b, b - clamp(v, -4.5, 4.5) * 14, role, undefined, 3);
};
P.push(defineProbe<TaI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/turn-acceleration', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'set-value',
  prompt: 'Set the turning acceleration of the input.', difficulty: 3,
  generate: (r) => ({ al: r.pick([30, 60, 90, 150, 210, 270]), r: r.pick([1, 2]), p4: r.pick([-1, -0.5, 0.5, 1]) }),
  scene: (i) => scene2([-3.6, -3.4, 9.6, 3.4],
    seg([-3.0, 0], [3.0, 0], 'fixed', 1.2), seg([0, -3.0], [0, 3.0], 'fixed', 1.2), txt([3.2, -0.35], 'u₁', 'fixed', 14), txt([0.35, 3.1], 'u₂', 'fixed', 14),
    circ([0, 0], TA_S * i.r, 'fixed', false, true, 1.2),
    arr([0, 0], taTip(i), 'given', 'u', 3), arcE([0, 0], 0.7, 90 - i.al, 90, 'accent'), txt(mulP(u(90 - i.al / 2), 1.0), 'α', 'accent', 15),
    txt([6.6, 2.8], 'u = r(sin α, cos α)', 'given', 16), txt([6.6, 2.05], 'α̇ = Ω = 2(p₃ + p₄ q₁)', 'given', 16),
    txt([6.6, 1.3], 'q̇₁ = u₁', 'given', 16),
    txt([6.6, 0.3], `α = ${i.al}°, r = ${i.r}`, 'accent', 17), txt([6.6, -0.45], `p₄ = ${n(i.p4)}`, 'accent', 17)),
  widget: () => ({ k: 'value', min: -4.5, max: 4.5, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => taTruth(i),
  tolerance: 0.06,
  live: (i, v) => taCurl(i, v, 'pred'),
  reveal: (i) => [...taCurl(i, taTruth(i), 'truth'), seg([TA_P.X(0), TA_P.Y(0)], [TA_P.X(2 * PI), TA_P.Y(0)], 'fixed', 1),
    ...curveP(TA_P, (a) => 2 * i.p4 * i.r * Math.sin(a), 0, 2 * PI, 'truth', 2.5, false, 40), truthPoint(TA_P.P(i.al * D, taTruth(i)), `α̈ = ${n(taTruth(i))}`),
    txt([TA_P.X(2 * PI) + 0.4, TA_P.Y(0) - 0.35], 'α', 'fixed', 13)],
  hints: (i) => [
    [box([6.6, 2.05], 5.0, 0.6)],
    [note([6.6, -1.3], 'p₃, p₄ never change', 14)],
    [seg([0, -0.12], [taTip(i)[0], -0.12], 'hint', 5), note([taTip(i)[0] / 2, -0.55], 'u₁', 15)],
    [note([6.6, -2.0], `α̈ = 2p₄ u₁, u₁ = ${n(i.r * Math.sin(i.al * D))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p + taTruth(i)) < 0.08, hint: () => [note([6.6, -2.8], 'keep the sign of p₄', 14)] },
    { test: (p, i) => Math.abs(p - 2 * i.p4 * i.r * Math.cos(i.al * D)) < 0.08 && Math.abs(Math.cos(i.al * D) - Math.sin(i.al * D)) > 0.05, hint: () => [note([6.6, -2.8], 'q̇₁ = u₁, not u₂', 14)] },
    { test: (p, i) => Math.abs(p - taTruth(i) / 2) < 0.08, hint: () => [note([6.6, -2.8], 'Ω carries a 2', 14)] },
    { test: (p, i) => Math.abs(p - 2 * i.p4 * i.r) < 0.08 && Math.abs(Math.sin(i.al * D)) < 0.99, hint: () => [note([6.6, -2.8], 'only the u₁ part counts', 14)] },
  ],
}));

// ═════════════ nonholonomic.ritz-approximation ═════════════
// u = α₀·1 + α₁√2 cos 2πt + α₂√2 sin 2πt: orthonormal, so ∫u² = Σα².
interface ReI { a: [number, number, number] }
const RE_POOL = (() => {
  const out: ReI[] = [];
  for (let a0 = -2; a0 <= 2; a0++) for (let a1 = -2; a1 <= 2; a1++) for (let a2 = -2; a2 <= 2; a2++) {
    const s = a0 * a0 + a1 * a1 + a2 * a2, nz = [a0, a1, a2].filter((x) => x !== 0).length;
    if (nz >= 2 && s <= 10 && Math.abs(a0) + Math.SQRT2 * Math.hypot(a1, a2) <= 4.8) out.push({ a: [a0, a1, a2] });
  }
  return out;
})();
const reU = (i: ReI) => (t: number) => i.a[0] + Math.SQRT2 * (i.a[1] * Math.cos(2 * PI * t) + i.a[2] * Math.sin(2 * PI * t));
const RE_P = mkPlot(0, 1, -5, 5, 5.6, 8, 0, 0);
const RE_W: ((t: number) => number)[] = [() => 1, (t) => Math.SQRT2 * Math.cos(2 * PI * t), (t) => Math.SQRT2 * Math.sin(2 * PI * t)];
P.push(defineProbe<ReI, number>({
  id: 'nonholonomic.ritz-approximation/input-energy', concept: 'nonholonomic.ritz-approximation', pattern: 'set-value',
  prompt: 'Set the cost ∫u² dt of this input.', difficulty: 3,
  generate: (r) => ({ a: [...r.pick(RE_POOL).a] as [number, number, number] }),
  scene: (i) => scene2([-1.6, -3.6, 16.4, 3.8],
    ...axesP(RE_P, 't', 'u', [-4, -2, 2, 4], [0.5, 1]), ...curveP(RE_P, reU(i), 0, 1, 'given', 3, false, 60),
    txt([11.9, 3.0], 'ψ₀ = 1', 'given', 16), txt([11.9, 2.3], 'ψ₁ = √2 cos 2πt', 'given', 16), txt([11.9, 1.6], 'ψ₂ = √2 sin 2πt', 'given', 16),
    txt([12.6, 0.4], 'u = Σ αₖ ψₖ', 'given', 17),
    txt([12.6, -0.6], `α = (${i.a.map(n).join(', ')})`, 'accent', 18)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => cl(Number(simpson((t) => reU(i)(t) ** 2, 0, 1, 400).toFixed(4))),
  reveal: (i) => [
    ...RE_W.flatMap((w, k) => (i.a[k] === 0 ? [] : [
      ...curveP(RE_P, (t) => i.a[k]! * w(t), 0, 1, 'truth', 1.5, true, 50),
      { k: 'text', at: [15.2, [3.0, 2.3, 1.6][k]!], text: `α${sub(k)}² = ${n(i.a[k]! ** 2)}`, role: 'truth', size: 14 } as El2,
    ])),
    truthText([12.6, -2.8], `∫u² = ${i.a.map((x) => (x < 0 ? `(${n(x)})²` : `${n(x)}²`)).join(' + ')} = ${n(i.a.reduce((s, x) => s + x * x, 0))}`, 16)],
  hints: (i) => [
    [box([11.9, 2.3], 3.8, 2.2)],
    [note([12.6, -1.4], 'orthonormal basis', 13)],
    [note([12.6, -2.0], '∫ ψⱼ ψₖ = 0 (j ≠ k)', 13)],
    [note([12.6, -2.6], `α₀² = ${n(i.a[0] ** 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.a[0] ** 2 + 2 * (i.a[1] ** 2 + i.a[2] ** 2))) < 0.25 && i.a[1] ** 2 + i.a[2] ** 2 > 0, hint: () => [note([5, -3.3], 'the √2 makes each ψₖ unit', 14)] },
    { test: (p, i) => Math.abs(p - Math.abs(i.a.reduce((s, x) => s + x, 0)) ** 2) < 0.25 && Math.abs(i.a.reduce((s, x) => s + x, 0)) ** 2 !== i.a.reduce((s, x) => s + x * x, 0), hint: () => [note([5, -3.3], 'cross terms vanish', 14)] },
    { test: (p, i) => Math.abs(p - i.a.reduce((s, x) => s + Math.abs(x), 0)) < 0.25 && i.a.reduce((s, x) => s + Math.abs(x), 0) !== i.a.reduce((s, x) => s + x * x, 0), hint: () => [note([5, -3.3], 'square each weight', 14)] },
  ],
}));

// The best cost over N basis functions can only drop as N grows (nested spaces), levelling off at the true optimum.
type CnK = 'decay' | 'steps' | 'rise' | 'ushape' | 'zigzag' | 'toZero';
const CN_F: Record<CnK, (N: number) => number> = {
  decay: (N) => 1 + 3 * 0.55 ** (N - 1),
  steps: (N) => 1 + 3 * 0.45 ** Math.floor((N - 1) / 2),
  rise: (N) => 1 + 2.6 * (1 - 0.7 ** (N - 1)),
  ushape: (N) => 1.2 + 0.18 * (N - 4) ** 2,
  zigzag: (N) => 1.3 + 1.2 * 0.8 ** N + (N % 2 ? 0.9 : 0),
  toZero: (N) => 3.5 * 0.6 ** (N - 1),
};
/** The true optimum J* (over all inputs) sits at J = 1 in every card. */
const CN_STAR = 1;
const cnCard = (k: CnK): Scene2 => card([-0.6, -0.7, 4.6, 4.4],
  arr([0, 0], [4.3, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 4.2], 'fixed', undefined, 1.5),
  txt([4.3, -0.4], 'N', 'fixed', 13), txt([-0.35, 4.0], 'J', 'fixed', 13),
  seg([0, CN_STAR], [4.3, CN_STAR], 'fixed', 1.5, true), txt([-0.35, CN_STAR], 'J*', 'fixed', 13),
  poly([1, 2, 3, 4, 5, 6, 7, 8].map((N): V2 => clP([N * 0.5, CN_F[k](N)])), 'given', 1.6),
  ...[1, 2, 3, 4, 5, 6, 7, 8].map((N) => pt(clP([N * 0.5, CN_F[k](N)]), 'given', undefined, 5)));
interface CvI { ks: CnK[] }
P.push(defineProbe<CvI, number>({
  id: 'nonholonomic.ritz-approximation/cost-vs-basis', concept: 'nonholonomic.ritz-approximation', pattern: 'pick-picture',
  prompt: 'Best Ritz cost as the basis grows?', difficulty: 2,
  generate: (r) => ({ ks: r.shuffle([r.pick(['decay', 'steps'] as const), 'toZero', ...r.shuffle(['rise', 'ushape', 'zigzag'] as CnK[]).slice(0, 2)]) }),
  scene: () => scene2([-4.6, -2.0, 4.6, 2.2],
    txt([0, 1.4], 'span{ψ₀, …, ψ_{N−1}}', 'given', 19), txt([0, 0.4], 'best α for N terms', 'given', 17),
    txt([-1.6, -0.6], 'J = least cost', 'fixed', 16), txt([1.9, -0.6], 'dashed J* = optimum', 'fixed', 15)),
  widget: ({ ks }) => ({ k: 'choice', options: ks.map(cnCard) }),
  truth: ({ ks }) => ks.findIndex((k) => k === 'decay' || k === 'steps'),
  reveal: () => [truthText([-1.8, -1.5], 'never rises', 18), truthText([1.9, -1.5], 'levels near J*', 18)],
  hints: () => [
    [box([0, 1.4], 4.2, 0.8)],
    [note([0, -1.3], 'N + 1 terms contain N', 14)],
    [note([0, 2.0], 'old choices remain', 14), note([2.8, -1.8], 'nothing beats J*', 13)],
    [note([-2.8, -1.8], 'compare J at N and N + 1', 13)],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'rise', hint: () => [note([0, -1.9], 'more freedom never hurts', 14)] },
    { test: (p, { ks }) => ks[p] === 'ushape', hint: () => [note([0, -1.9], 'the old optimum stays allowed', 14)] },
    { test: (p, { ks }) => ks[p] === 'zigzag', hint: () => [note([0, -1.9], 'nested spaces cannot bounce', 14)] },
    { test: (p, { ks }) => ks[p] === 'toZero', hint: () => [note([0, -1.9], 'cannot beat the true optimum', 14)] },
  ],
}));

// Ritz on a real drift-free system: ẋ = u₁, ẏ = u₂, ż = x u₂ with u₁ = a√2 cos 2πt, u₂ = b√2 sin 2πt.
// x(1) = y(1) = 0 for every (a, b) and z(1) = ab/(2π) (a product: the endpoint is nonlinear in the coefficients);
// the cheapest (a, b) reaching z(1) = z_f is the point of the hyperbola ab = 2πz_f closest to the origin.
interface RkI { zf: number }
/** z(1) for coefficients (a, b), by RK4 on the real system. */
const rkZ = (a: number, b: number) => endOf((t, q) => {
  const u1 = a * Math.SQRT2 * Math.cos(2 * PI * t), u2 = b * Math.SQRT2 * Math.sin(2 * PI * t);
  return [u1, u2, q[0]! * u2];
}, [0, 0, 0], 1, 200)[2]!;
const rkS = (i: RkI) => Math.sqrt(2 * PI * Math.abs(i.zf));
const rkTruths = (i: RkI): V2[] => { const s = rkS(i), g = Math.sign(i.zf); return [clP([s, g * s]), clP([-s, -g * s])]; };
const RK_R = 2.5;
const rkAxes = (): El2[] => [
  arr([-RK_R - 0.2, 0], [RK_R + 0.4, 0], 'fixed', undefined, 1.8), arr([0, -RK_R - 0.2], [0, RK_R + 0.4], 'fixed', undefined, 1.8),
  txt([RK_R + 0.55, -0.35], 'a', 'fixed', 16), txt([0.35, RK_R + 0.45], 'b', 'fixed', 16),
  ...[-2, -1, 1, 2].flatMap((v): El2[] => [
    seg([v, -0.08], [v, 0.08], 'fixed', 1.5), txt([v, -0.38], n(v), 'fixed', 13),
    seg([-0.08, v], [0.08, v], 'fixed', 1.5), txt([-0.38, v], n(v), 'fixed', 13),
  ]),
];
/** The goal curve ab = 2πz_f inside the box (two branches). */
const rkHyp = (i: RkI, role: Role): El2[] => {
  const k = 2 * PI * i.zf, a0 = Math.abs(k) / RK_R;
  return [1, -1].map((sg) => poly(xsOf(a0, RK_R, 60).map((a): V2 => clP([sg * a, (sg * k) / a])), role, 2.2, true));
};
P.push(defineProbe<RkI, V2>({
  id: 'nonholonomic.ritz-approximation/steer-coefficients', concept: 'nonholonomic.ritz-approximation', pattern: 'place-point',
  prompt: 'Cheapest coefficients that reach the goal?', difficulty: 4,
  generate: (r) => ({ zf: r.sign() * r.pick([0.1, 0.2, 0.3, 0.4]) }),
  scene: (i) => scene2([-3.2, -3.1, 10.6, 3.3],
    ...rkAxes(),
    txt([7.0, 2.7], 'ẋ = u₁, ẏ = u₂', 'given', 16), txt([7.0, 2.0], 'ż = x u₂', 'given', 16),
    txt([7.0, 1.1], 'u₁ = a√2 cos 2πt', 'given', 15), txt([7.0, 0.5], 'u₂ = b√2 sin 2πt', 'given', 15),
    txt([7.0, -0.4], 'z(1) = ab/2π', 'fixed', 16),
    txt([7.0, -1.3], `goal z(1) = ${n(i.zf)}`, 'accent', 17), txt([7.0, -2.1], 'cost = a² + b²', 'given', 16)),
  widget: () => ({ k: 'point', start: [0.4, 2.2], snap: 0.1 }),
  truth: (i) => rkTruths(i)[0]!,
  judge: (p, i) => { const e = Math.min(...rkTruths(i).map((q) => Math.hypot(p[0] - q[0], p[1] - q[1]))); return { ok: e <= 0.12, err: e }; },
  live: (_i, p) => {
    const rr = Math.hypot(p[0], p[1]);
    return [...(rr > 0.05 ? [circ([0, 0], rr, 'pred', false, true, 1.5)] : []),
      txt(clP([p[0] + (p[0] > 1.6 ? -0.9 : 0.9), p[1] + 0.4]), `z = ${n(Number(rkZ(p[0], p[1]).toFixed(2)))}`, 'pred', 14)];
  },
  reveal: (i) => {
    const s = rkS(i);
    return [...rkHyp(i, 'truth'), circ([0, 0], s * Math.SQRT2, 'truth', false, false, 2.5),
      ...rkTruths(i).map((q) => truthPoint(q)), truthText([7.0, -2.8], `cost ${n(Number((2 * s * s).toFixed(2)))}`, 18)];
  },
  hints: (i) => [
    [box([7.0, -0.85], 3.8, 1.5)],
    [note([2.4, -2.7], 'cost = radius²', 14)],
    [...rkHyp(i, 'hint'), note([-1.6, 2.9], 'goal curve', 14)],
    [seg([-RK_R, -Math.sign(i.zf) * RK_R], [RK_R, Math.sign(i.zf) * RK_R], 'hint', 2, true), note([-1.6, -2.7], 'smallest circle touches', 13)],
  ],
  misconceptions: [
    { test: (p) => Math.hypot(p[0], p[1]) < 0.3, hint: () => [note([2.4, 2.9], 'no input, no motion', 14)] },
    { test: (p, i) => Math.abs(p[0] * p[1] + 2 * PI * i.zf) < 0.35 && Math.abs(i.zf) > 0, hint: () => [note([2.4, 2.9], 'sign of ab sets z', 14)] },
    { test: (p, i) => Math.abs(p[0] * p[1] - 2 * PI * i.zf) < 0.35 && Math.min(...rkTruths(i).map((q) => Math.hypot(p[0] - q[0], p[1] - q[1]))) > 0.12, hint: () => [note([2.4, 2.9], 'a smaller circle reaches', 14)] },
  ],
}));

// ═════════════ nonholonomic.ritz-penalty-cost ═════════════
// J(α) = α² + γ(d − cα)²: α* = γcd/(1 + γc²), miss d/(1 + γc²), energy α*² rising to (d/c)².
interface RmI { c: number; d: number }
const rmMiss = (i: RmI) => (x: number) => i.d / (1 + 10 ** x * i.c * i.c);
const RM_P = mkPlot(-2, 2, 0, 3, 5, 9, 0, 0);
const logLab = (v: number) => (v === 0 ? '1' : `10${v < 0 ? '⁻' : ''}${SUP_[Math.abs(v)]}`);
const SUP_ = '⁰¹²³⁴⁵⁶⁷⁸⁹';
P.push(defineProbe<RmI, number[]>({
  id: 'nonholonomic.ritz-penalty-cost/miss-vs-weight', concept: 'nonholonomic.ritz-penalty-cost', pattern: 'sketch-curve',
  prompt: 'Sketch the endpoint miss as γ grows.', difficulty: 3,
  generate: (r) => ({ c: r.pick([0.5, 1, 2]), d: r.pick([1.5, 2, 2.5, 3]) }),
  scene: (i) => scene2([-1.6, -1.6, 16.4, 5.8],
    ...axesP(RM_P, 'γ', 'miss', [1, 2, 3], [-2, -1, 0, 1, 2], logLab),
    pt(RM_P.P(-2, rmMiss(i)(-2)), 'given', 'tiny γ'),
    txt([12.8, 4.8], 'J = α² + γ·miss²', 'given', 17),
    txt([12.8, 3.8], `miss = ${n(i.d)} − ${i.c === 1 ? '' : n(i.c)}α`, 'accent', 18),
    txt([12.8, 2.8], 'α minimises J', 'fixed', 15)),
  widget: () => skW(RM_P),
  truth: (i) => skT(RM_P, rmMiss(i)),
  reveal: (i) => curveP(RM_P, rmMiss(i), -2, 2, 'truth', 3, false, 60),
  hints: (i) => [
    [box([12.8, 4.8], 4.0, 0.7)],
    [note([12.8, 1.8], 'big γ: costly misses', 14)],
    [note([12.8, 1.1], 'set dJ/dα = 0', 14)],
    [mark(RM_P.P(Math.log10(1 / (i.c * i.c)), i.d / 2), `γc² = 1: ${n(i.d / 2)}`)],
  ],
  misconceptions: [
    { test: (p, i) => skV(RM_P, p, 30) > skV(RM_P, p, 0) + 0.3, hint: () => [note([12.8, 0.2], 'γ punishes the miss', 14)] },
    { test: (p, i) => skV(RM_P, p, 30) > 0.6 && skV(RM_P, p, 30) <= skV(RM_P, p, 0) + 0.3, hint: () => [note([12.8, 0.2], 'huge γ: miss nearly 0', 14)] },
  ],
}));

type RgK = 'levels' | 'falls' | 'grows' | 'peak';
const RG_F: Record<RgK, (x: number) => number> = {
  levels: (x) => 3.2 / (1 + 10 ** -(x * 1.3)) + 0.2,
  falls: (x) => 3.4 / (1 + 10 ** (x * 1.3)),
  grows: (x) => 0.3 + 0.9 * 1.8 ** (x + 2) * 0.35,
  peak: (x) => 0.3 + 3 * Math.exp(-((x - 0.2) ** 2) / 1.1),
};
const rgCard = (k: RgK): Scene2 => card([-0.7, -0.9, 4.8, 4.3],
  arr([0, 0], [4.4, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 4.0], 'fixed', undefined, 1.5),
  txt([4.2, -0.5], 'log γ', 'fixed', 13),
  poly(xsOf(-2, 2, 41).map((x): V2 => clP([(x + 2), Math.min(3.8, RG_F[k](x))])), 'given', 3));
interface RgI { kind: 'energy' | 'miss'; ks: RgK[]; c: number; r: number }
const RG_G = [0.1, 1, 10];
const rgD = (i: RgI) => i.c * i.r;
const rgJ = (i: RgI, g: number) => (a: number) => a * a + g * (rgD(i) - i.c * a) ** 2;
const rgA = (i: RgI, g: number) => (g * i.c * rgD(i)) / (1 + g * i.c * i.c);
const rgM = (i: RgI) => Math.max(2, Math.ceil(1.5 * i.r * i.r));
const rgP = (i: RgI) => mkPlot(0, i.r + 0.8, 0, rgM(i), 5.4, 8.4, 0, 0);
/** Label spot for the γ bowl: just left of its left arm a little above its minimum, else straight above the minimum. */
const rgLab = (i: RgI, g: number): V2 => {
  const p = rgP(i), a = rgA(i, g), J = rgJ(i, g)(a), dJ = 0.12 * rgM(i), aL = a - Math.sqrt(dJ / (1 + g * i.c * i.c));
  return clP(p.X(aL) - 0.95 >= p.X(0) + 0.1 ? [p.X(aL) - 0.55, p.Y(J + dJ)] : addP(p.P(a, J), [0, 0.4]));
};
P.push(defineProbe<RgI, number>({
  id: 'nonholonomic.ritz-penalty-cost/trend-vs-weight', concept: 'nonholonomic.ritz-penalty-cost', pattern: 'pick-picture',
  prompt: 'How does it change as γ grows?',
  promptFor: ({ kind }) => (kind === 'energy' ? 'Input energy α² as γ grows?' : 'Endpoint miss as γ grows?'), difficulty: 3,
  generate: (r) => ({ kind: r.int(1, 5) === 1 ? 'miss' as const : 'energy' as const, ks: r.shuffle(['levels', 'falls', 'grows', 'peak'] as RgK[]), c: r.pick([0.7, 1, 1.4]), r: r.pick([1, 1.5, 2]) }),
  scene: (i) => {
    const p = rgP(i);
    return scene2([-1.6, -2.2, 15.6, 6.6],
      ...axesP(p, 'α', 'J', [rgM(i) / 2, rgM(i)], [0, i.r]),
      seg(p.P(i.r, 0), p.P(i.r, 0.93 * rgM(i)), 'fixed', 1.5, true), txt(p.P(i.r, 0.99 * rgM(i)), 'd/c', 'fixed', 14),
      ...curveP(p, (a) => a * a, 0, i.r + 0.8, 'fixed', 2, false, 60),
      ...RG_G.flatMap((g, k): El2[] => {
        const a = rgA(i, g), J = rgJ(i, g)(a);
        return [...curveP(p, rgJ(i, g), 0, i.r + 0.8, 'accent', 2.2, false, 120), pt(clP(p.P(a, J)), 'accent', undefined, 5),
          txt(rgLab(i, g), `γ = ${n(g)}`, 'accent', 13)];
      }),
      txt([12.4, 5.6], 'J = α² + γ(d − cα)²', 'given', 16),
      txt([12.4, 4.7], `c = ${n(i.c)}, d = ${n(rgD(i))}`, 'given', 16),
      txt([12.4, 3.8], 'grey: α²', 'fixed', 14), txt([12.4, 3.2], 'violet: J', 'accent', 14), txt([12.4, 2.6], 'dot: least J', 'accent', 14),
      txt([12.4, 1.4], i.kind === 'energy' ? 'track α²' : 'track |d − cα|', 'accent', 18));
  },
  widget: ({ ks }) => ({ k: 'choice', options: ks.map(rgCard) }),
  truth: ({ kind, ks }) => ks.indexOf(kind === 'energy' ? 'levels' : 'falls'),
  reveal: (i) => {
    const p = rgP(i), gs = [0.01, 0.1, 0.3, 1, 3, 10, 100, 1000];
    return [...gs.map((g) => truthPoint(clP(p.P(rgA(i, g), 0)))),
      truthText([12.4, -1.5], i.kind === 'energy' ? `α² → ${n(i.r * i.r)}` : 'miss → 0', 18)];
  },
  hints: (i) => {
    const p = rgP(i), ms = RG_G.map((g) => clP(p.P(rgA(i, g), rgJ(i, g)(rgA(i, g)))));
    return [
      [box([12.4, 5.6], 4.6, 0.7)],
      [note([12.4, 0.6], 'tiny γ: α ≈ 0', 14)],
      [poly(ms, 'hint', 2.5, true), note([12.4, 0.0], 'huge γ: cα ≈ d', 14)],
      [note([12.4, -0.6], 'α* = γcd/(1 + γc²)', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ks[p] === 'grows', hint: () => [note([4.2, -1.4], 'α stops at d/c', 14)] },
    { test: (p, i) => i.ks[p] === 'peak', hint: () => [note([4.2, -1.4], 'it changes one way only', 14)] },
    { test: (p, i) => (i.kind === 'energy' && i.ks[p] === 'falls') || (i.kind === 'miss' && i.ks[p] === 'levels'), hint: () => [note([4.2, -1.4], 'γ trades miss for energy', 14)] },
  ],
}));
