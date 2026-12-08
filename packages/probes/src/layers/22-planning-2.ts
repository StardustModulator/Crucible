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
/** A small wave glyph with m cycles across [x, x + w] (m = 0: a drift ramp). */
const waveGlyph = (x: number, y: number, w: number, h: number, m: number, role: Role = 'given', width = 2.2): El2 =>
  poly(xsOf(0, 1, Math.max(24, 12 * m + 1)).map((s): V2 => [x + w * s, y + (m === 0 ? h * (2 * s - 1) * 0.9 : h * Math.sin(2 * PI * m * s))]), role, width);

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
  txt([5.5, 4.6], `u₂ = cos 2π·${k}t`, 'accent', 16), waveGlyph(4.2, 3.7, 2.6, 0.45, k, 'accent'),
  ...Array.from({ length: FL_N - 1 }, (_, c): El2[] => {
    const j = c + 2;
    return [rect(j - 0.42, 0.55, j + 0.42, 2.2, j === ask ? 'accent' : 'fixed', false, 1.5),
      j === 2 ? waveGlyph(j - 0.36, 1.4, 0.72, 0.4, k, 'given', 1.8) : txt([j, 1.4], '?', 'ghost', 18),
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
  reveal: (i) => { const j = flFirst(i); return [truthPoint([j, 0], 'drifts'), rect(j - 0.42, 0.55, j + 0.42, 2.2, 'truth', false, 3), truthText([j, 2.55], '0 cycles', 14)]; },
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
  reveal: (i) => [truthText([i.j, 1.4], fsSlow(i) === 0 ? 'drift' : `${fsSlow(i)}`, 18)],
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
  txt([ox + 6.0, oy + 1.4], `u₂ = ${bTxt} cos 2π·${k}t`, 'accent', 16), waveGlyph(ox + 4.4, oy + 0.4, 3.2, 0.5 * bScale, k, 'accent'),
  seg([ox, oy + 0.4], [ox + 3.2, oy + 0.4], 'fixed', 1), seg([ox + 4.4, oy + 0.4], [ox + 7.6, oy + 0.4], 'fixed', 1),
];
const chainBoxes = (k: number, y: number, x0 = 0.4): El2[] => Array.from({ length: k + 2 }, (_, c): El2[] => [
  rect(x0 + c * 1.3 - 0.45, y - 0.35, x0 + c * 1.3 + 0.45, y + 0.35, c === k + 1 ? 'accent' : 'fixed', c === k + 1, 1.5),
  txt([x0 + c * 1.3, y], `q${sub(c + 1)}`, 'given', 15),
  ...(c > 0 && c < k + 1 ? [arr([x0 + c * 1.3 + 0.5, y], [x0 + c * 1.3 + 0.8, y], 'fixed', undefined, 1.5)] : []),
]).flat();
interface AcI { k: number; aPi: number; b: number }
const acTruth = memo((i: AcI) => cl(acDrift(i.k, i.aPi * PI, i.b)));
P.push(defineProbe<AcI, number>({
  id: 'nonholonomic.algorithm-chained/one-period-change', concept: 'nonholonomic.algorithm-chained', pattern: 'set-value',
  prompt: 'How far does the target state move?', difficulty: 3,
  promptFor: ({ k }) => `How far does q_${k + 2} move?`,
  generate: (r) => ({ ...r.pick(AC_POOL) }),
  scene: ({ k, aPi, b }) => scene2([-0.6, -2.6, 8.2, 3.4],
    ...acInputs(k, `${aPi}π`, n(b), 0, 1.4),
    ...chainBoxes(k, -0.6), txt([0.4 + (k + 1) * 1.3, -1.4], 'Δ = ?', 'ghost', 16),
    txt([6.6, -2.2], 'one period', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => acTruth(i),
  reveal: (i) => [truthText([0.4 + (i.k + 1) * 1.3, -1.6], `Δ = ${n(acTruth(i))}`, 20)],
  hints: ({ k, aPi }) => [
    [ring([0.4 + (k + 1) * 1.3, -0.6], 0.6)],
    [note([4.2, -2.3], `grows as a${sup(k)} b`, 14)],
    [note([4.2, -1.6], `(a/4π)${sup(k)} b / ${k}!`, 16)],
    [note([1.6, 2.9], `a/4π = ${n(aPi / 4)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.k > 1 && Math.abs(p - acTruth(i) * fact(i.k)) < 0.13, hint: ({ k }) => [note([4.2, -2.3], `divide by ${k}!`, 14)] },
    { test: (p, i) => Math.abs(p - acTruth(i) * 2 ** i.k) < 0.13, hint: () => [note([4.2, -2.3], 'use a/4π, not a/2π', 14)] },
  ],
}));

interface AbI { k: number; aPi: number; goal: number }
const abNeed = memo((i: AbI) => cl(i.goal / acDrift(i.k, i.aPi * PI, 1)));
P.push(defineProbe<AbI, number>({
  id: 'nonholonomic.algorithm-chained/amplitude-for-goal', concept: 'nonholonomic.algorithm-chained', pattern: 'set-value',
  prompt: 'Set b so the target moves this far.', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 2]), aPi: r.pick([2, 4]), goal: r.pick([0.5, 1, 1.5]) }),
  scene: ({ k, aPi, goal }) => scene2([-0.6, -2.6, 8.2, 3.4],
    ...acInputs(k, `${aPi}π`, 'b', 0, 1.4, 0),
    ...chainBoxes(k, -0.6), txt([0.4 + (k + 1) * 1.3, -1.4], `+${n(goal)}`, 'accent', 18),
    txt([6.6, -2.2], 'one period', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => abNeed(i),
  live: (i, b) => [waveGlyph(4.4, 1.8, 3.2, clamp(0.08 * b, 0, 1.0), i.k, 'pred', 2.4)],
  reveal: (i) => [truthText([6.0, -0.6], `b = ${n(abNeed(i))}`, 20)],
  hints: ({ k, aPi, goal }) => [
    [ring([0.4 + (k + 1) * 1.3, -0.6], 0.6)],
    [note([6.0, -0.6], 'Δ grows with b', 14)],
    [note([4.2, -1.9], `(a/4π)${sup(k)} b / ${k}! = ${n(goal)}`, 15)],
    [note([4.2, -2.45], `(a/4π)${sup(k)}/${k}! = ${n((aPi / 4) ** k / fact(k))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.goal) < 0.13 && Math.abs(abNeed(i) - i.goal) > 0.2, hint: () => [note([4.2, -2.3], 'scale by the factor', 14)] },
    { test: (p, i) => i.k > 1 && Math.abs(p - abNeed(i) / fact(i.k)) < 0.13, hint: ({ k }) => [note([4.2, -2.3], `b also carries ${k}!`, 14)] },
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
    [nudge([i.c, 0.2], [i.c, 1.4], 'q₂ comes back')],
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
type McCase = 'A' | 'B' | 'both' | 'neither';
const MC_IN: Record<McCase, { u1: string; u2: string; f1: (t: number) => number; f2: (t: number) => number; m1: number; m2: number }> = {
  A: { u1: 'a sin 2πt', u2: 'a cos 4πt', f1: (t) => Math.sin(2 * PI * t), f2: (t) => Math.cos(4 * PI * t), m1: 1, m2: 2 },
  B: { u1: 'a cos 4πt', u2: 'a sin 2πt', f1: (t) => Math.cos(4 * PI * t), f2: (t) => Math.sin(2 * PI * t), m1: 2, m2: 1 },
  both: { u1: 'a sin 2πt', u2: 'a cos 2πt', f1: (t) => Math.sin(2 * PI * t), f2: (t) => Math.cos(2 * PI * t), m1: 1, m2: 1 },
  neither: { u1: 'a sin 2πt', u2: 'a cos 6πt', f1: (t) => Math.sin(2 * PI * t), f2: (t) => Math.cos(6 * PI * t), m1: 1, m2: 3 },
};
const mcMoves = memo((c: McCase) => {
  const a = 2 * PI, e = endOf(mcSys((t) => a * MC_IN[c].f1(t), (t) => a * MC_IN[c].f2(t)), [0, 0, 0, 0, 0, 0], 1, 800);
  const A = Math.abs(e[2]!) + Math.abs(e[3]!) > 1e-3, B = Math.abs(e[4]!) + Math.abs(e[5]!) > 1e-3;
  return (A && B ? 'both' : A ? 'A' : B ? 'B' : 'neither') as McCase;
});
const mcCard = (kind: McCase): Scene2 => {
  const mv = (ch: 'A' | 'B') => kind === 'both' || kind === ch;
  const col = (x: number, ch: 'A' | 'B', top: string, low: string): El2[] => [
    rect(x - 0.55, -0.9, x + 0.55, -0.2, 'fixed', false, 1.5), txt([x, -0.55], low, 'given', 14),
    rect(x - 0.55, 0.2, x + 0.55, 0.9, mv(ch) ? 'accent' : 'fixed', mv(ch), 1.5), txt([x, 0.55], top, 'given', 14),
    ...(mv(ch) ? [arr([x + 0.75, 0.2], [x + 0.75, 1.2], 'accent', undefined, 2.5)] : []),
    txt([x, -1.3], `chain ${ch}`, 'fixed', 13),
  ];
  return card([-2.4, -1.7, 2.4, 1.6], ...col(-1.1, 'A', 'q₄', 'q₃'), ...col(1.1, 'B', 'q₆', 'q₅'),
    ...(kind === 'neither' ? [txt([0, 1.35], 'all return', 'given', 14)] : []));
};
interface McI { c: McCase; order: McCase[] }
P.push(defineProbe<McI, number>({
  id: 'nonholonomic.multi-chained/which-chain', concept: 'nonholonomic.multi-chained', pattern: 'pick-picture',
  prompt: 'Which chain drifts after one period?', difficulty: 3,
  generate: (r) => ({ c: r.pick(['A', 'B', 'both', 'neither'] as McCase[]), order: perm(r, ['A', 'B', 'both', 'neither'] as McCase[]) }),
  scene: ({ c }) => scene2([-0.6, -3.4, 10.6, 3.6],
    txt([1.6, 3.0], 'q̇₁ = u₁', 'given', 16), txt([5.0, 3.0], 'q̇₂ = u₂', 'given', 16),
    txt([1.6, 1.8], 'chain A', 'fixed', 14), txt([1.6, 1.1], 'q̇₃ = q₂ u₁', 'given', 16), txt([1.6, 0.4], 'q̇₄ = q₃ u₁', 'given', 16),
    txt([5.0, 1.8], 'chain B', 'fixed', 14), txt([5.0, 1.1], 'q̇₅ = q₁ u₂', 'given', 16), txt([5.0, 0.4], 'q̇₆ = q₅ u₂', 'given', 16),
    txt([1.6, -0.9], `u₁ = ${MC_IN[c].u1}`, 'accent', 16), waveGlyph(0.2, -2.2, 2.8, 0.5, MC_IN[c].m1, 'accent'),
    txt([5.6, -0.9], `u₂ = ${MC_IN[c].u2}`, 'accent', 16), waveGlyph(4.2, -2.2, 2.8, 0.5, MC_IN[c].m2, 'accent'),
    seg([0.2, -2.2], [3.0, -2.2], 'fixed', 1), seg([4.2, -2.2], [7.0, -2.2], 'fixed', 1)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(mcCard) }),
  truth: ({ c, order }) => at(order, mcMoves(c)),
  reveal: ({ c }) => [truthText([8.9, 0.8], mcMoves(c) === 'neither' ? 'none drift' : mcMoves(c) === 'both' ? 'both drift' : `chain ${mcMoves(c)}`, 20)],
  hints: ({ c }) => [
    [box([1.6, -0.9], 3.4, 0.6), box([5.6, -0.9], 3.4, 0.6)],
    [note([8.9, 2.4], 'A: ω₂ ± ω₁ ± ω₁', 14), note([8.9, 1.7], 'B: ω₁ ± ω₂ ± ω₂', 14)],
    [note([8.9, -0.5], 'zero ⇒ drift', 14)],
    [note([8.9, -1.4], `ω₁ = ${MC_IN[c].m1}, ω₂ = ${MC_IN[c].m2}`, 14)],
  ],
  misconceptions: optMis<McI & { order: McCase[] }>(['A', 'B', 'both', 'neither'], (i) => mcMoves(i.c), (i, kind) => [note([5, -3.0],
    kind === 'neither' ? 'some frequency sum is zero' : kind === 'both' ? 'only one chain matches' : `chain ${kind} misses zero`, 14)]),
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
P.push(defineProbe<FhI, number>({
  id: 'nonholonomic.fourier-steering/first-harmonic', concept: 'nonholonomic.fourier-steering', pattern: 'set-value',
  prompt: 'How far does α move in one period?', difficulty: 3,
  generate: (r) => ({ c0: r.pick([-1, 0, 1, 2]), s1: r.pick([-3, -2, -1, 1, 2, 3]), c1: r.pick([-2, -1, 1, 2]), s2: r.pick([-2, -1, 1, 2]), a: r.pick([1, 2]) }),
  scene: (i) => {
    const cs = [i.c0, i.s1, i.c1, i.s2];
    return scene2([-0.6, -3.7, 13.6, 4.4],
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
  reveal: (i) => [truthText([2.7, -3.3], `Δα = ${n(fhTruth(i))}`, 20)],
  hints: (i) => [
    [box([9.4, 3.8], 3.2, 0.6)],
    [ring([fhBarX(1), 0.2 + i.s1 * 0.3], 0.55), note([2.7, 3.1], 'only match survives', 14)],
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
  judge: (p, i) => { const e = skRms(p, fgTruth(i)) / (FG_P.Y(1) - FG_P.Y(0)); return { ok: e <= 0.7, err: e }; },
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
    ...axesP(HA_F, 'l', 'f(l)', [], [0, 1]), ...curveP(HA_F, hopF, -0.6, 1.2, 'given', 2.5, false, 40),
    pt(HA_F.P(i.l0, hopF(i.l0)), 'accent', `l₀ = ${n(i.l0)}`, 6),
    ...hopperEls([-2.4, 2.2], 0, i.l0, 'given', 1), ...curl([-2.4, 2.2], 1.25, 230, 310, 'accent', 'ψ swings'),
    txt([-2.4, -2.4], 'α̇ = f(l) ψ̇', 'given', 17),
    ...axesP(HA_S, 't', 'ψ', [], []), ...curveP(HA_S, (t) => Math.sin(2 * PI * t), 0, 1, 'accent', 2.5, false, 40),
    ...axesP(HA_A, 't', 'α', [-0.5, 0.5], [0.5, 1])),
  widget: () => skW(HA_A),
  truth: (i) => skT(HA_A, haF(i)),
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
    return scene2([-5.6, -3.2, 6.4, 3.4],
      arr([-5.4, 0], [1.4, 0], 'fixed', undefined, 1.5), arr([-3.0, -2.6], [-3.0, 2.8], 'fixed', undefined, 1.5),
      txt([1.6, -0.4], 'ψ', 'fixed', 16), txt([-2.6, 2.9], 'l', 'fixed', 16),
      poly(pts, 'accent', 2.5), arr(clP(L(0.2)), clP(L(0.26)), 'accent', undefined, 3), arr(clP(L(0.7)), clP(L(0.76)), 'accent', undefined, 3),
      pt(clP(L(0)), 'given', 'start', 5),
      txt([3.8, 2.6], `u₁ = ${i.s1 > 0 ? '' : '−'}a₁ sin 2πt`, 'accent', 15), txt([3.8, 1.9], `u₂ = ${i.s2 > 0 ? '' : '−'}a₂ cos 2πt`, 'accent', 15),
      txt([3.8, 0.8], 'α̇ = f(l) ψ̇', 'given', 16), txt([3.8, 0.1], 'f(l) ≈ −0.64 l', 'given', 16), txt([3.8, -1.3], 'a₁, a₂ > 0', 'fixed', 13));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(hfCard) }),
  truth: (i) => at(i.order, hfNet(i) > 0 ? 'ccw' : 'cw'),
  reveal: (i) => [...spin([3.8, -2.3], hfNet(i), 'truth', 0.6), truthText([5.3, -2.3], `${n(hfNet(i))} rad`, 16)],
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
function carQCard(kind: CarQ, lab = CARQ_TXT[kind]): Scene2 {
  const p: Pz = { x: -1.1, y: -0.75, t: 25 * D }, phi = 30 * D, l = 1.4;
  const front = wpt(p, [l, 0]);
  const hl: El2[] = kind === 'x' ? [arr([-1.9, -1.45], [1.6, -1.45], 'accent', undefined, 3), txt([1.9, -1.1], lab, 'accent', 20)]
    : kind === 'y' ? [arr([2.0, -1.4], [2.0, 1.4], 'accent', undefined, 3), txt([1.55, 1.3], lab, 'accent', 20)]
      : kind === 'th' ? [seg([p.x, p.y], [p.x + 2.3, p.y], 'fixed', 1.4, true), arcE([p.x, p.y], 1.75, 0, 25, 'accent'), arcE([p.x, p.y], 1.8, 0, 25, 'accent'), txt(addP([p.x, p.y], mulP(u(12), 2.3)), lab, 'accent', 18)]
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
  generate: (r) => ({ th: r.pick([30, 45, 60]) * r.sign() }),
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
  reveal: ({ th }) => [truthArrow([0, 0], [CT_V, CT_V * Math.tan(th * D)], `${n(CT_V * Math.tan(th * D))}`)],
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
type Ph = 'A' | 'B' | 'C';
const PH_DONE: Record<Ph, CarQ[]> = { A: ['x', 'phi'], B: ['x', 'phi', 'th'], C: ['x', 'phi', 'th', 'y'] };
const PH_TXT: Record<Ph, [string, string]> = { A: ['A', 'constant'], B: ['B', 'sin / cos'], C: ['C', '2 : 1 sines'] };
interface PaI { ph: Ph; order: CarQ[] }
const CQ_PLAIN: Record<CarQ, string> = { x: 'x', phi: 'φ', th: 'θ', y: 'y' };
P.push(defineProbe<PaI, number[]>({
  id: 'nonholonomic.car-sinusoid-maneuver/after-phase', concept: 'nonholonomic.car-sinusoid-maneuver', pattern: 'pick-picture',
  prompt: 'After this phase, which states are done?', difficulty: 3,
  promptFor: ({ ph }) => `After phase ${ph}, which states are done?`,
  generate: (r) => ({ ph: r.pick(['A', 'B', 'C'] as Ph[]), order: perm(r, CQ_ORDER) }),
  scene: ({ ph }) => scene2([-7.4, -3.2, 7.4, 3.0],
    ...carEls({ x: -6.0, y: 0.2, t: -20 * D }, -20 * D, 'given', 1.3, 0.9), txt([-5.3, -1.3], 'start', 'given', 14),
    ...carEls({ x: 4.6, y: 1.4, t: 10 * D }, 15 * D, 'fixed', 1.3, 0.9, 0.25), txt([5.3, 0.3], 'goal', 'fixed', 14),
    ...(['A', 'B', 'C'] as Ph[]).flatMap((q, k): El2[] => [
      rect(-4.2 + k * 3.0, -2.9, -1.6 + k * 3.0, -1.7, q === ph ? 'accent' : 'fixed', false, q === ph ? 3 : 1.5),
      txt([-2.9 + k * 3.0, -2.05], PH_TXT[q][0], q === ph ? 'accent' : 'given', 16), txt([-2.9 + k * 3.0, -2.6], PH_TXT[q][1], 'fixed', 13),
      ...(k < 2 ? [arr([-1.5 + k * 3.0, -2.3], [-1.2 + k * 3.0, -2.3], 'fixed', undefined, 1.5)] : []),
    ]),
    txt([0, 2.4], 'x, φ, θ, y to goal', 'fixed', 14)),
  widget: ({ order }) => ({ k: 'pick', options: order.map((c) => carQCard(c, CQ_PLAIN[c])) }),
  truth: ({ ph, order }) => order.map((c, k) => (PH_DONE[ph].includes(c) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ ph }) => [truthText([0, 1.4], PH_DONE[ph].map((c) => CQ_PLAIN[c]).join(', '), 22)],
  hints: ({ ph }) => {
    const k = ph === 'A' ? 0 : ph === 'B' ? 1 : 2;
    return [
      [box([-2.9 + k * 3.0, -2.3], 2.8, 1.4)],
      [note([0, 1.4], 'later phases restore', 14)],
      [note([0, 0.7], `${PH_DONE[ph].length} of 4 done`, 14)],
      [note([0, 0.0], ph === 'A' ? 'A sets x and φ' : ph === 'B' ? 'B adds θ' : 'C adds y', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.length < PH_DONE[i.ph].length, hint: () => [note([0, -1.2], 'earlier states stay done', 14)] },
    { test: (p, i) => p.length > PH_DONE[i.ph].length, hint: () => [note([0, -1.2], 'deeper states come later', 14)] },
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
  ],
}));

// ═════════════ nonholonomic.lissajous-bracket ═════════════
// (x, φ) = (1 − cos 2πt, sin 2πkt): k lobes.
interface LcI { k: number }
const lcPt = (k: number) => (t: number): V2 => [1 + 2.6 * (1 - Math.cos(2 * PI * t)), -0.7 + 1.8 * Math.sin(2 * PI * k * t)];
P.push(defineProbe<LcI, number>({
  id: 'nonholonomic.lissajous-bracket/count-loops', concept: 'nonholonomic.lissajous-bracket', pattern: 'count',
  prompt: 'How many loops does (x, φ) trace?', difficulty: 3,
  generate: (r) => ({ k: r.int(1, 4) }),
  scene: ({ k }) => scene2([-0.6, -3.2, 11.6, 4.9],
    txt([2.2, 4.4], 'u₁ = a sin 2πt', 'accent', 16), waveGlyph(0.8, 3.3, 2.8, 0.45, 1, 'accent'),
    txt([7.2, 4.4], `u₂ = b cos 2π·${k}t`, 'accent', 16), waveGlyph(5.8, 3.3, 2.8, 0.45, k, 'accent'),
    arr([0.6, -0.7], [7.0, -0.7], 'fixed', undefined, 1.5), arr([1, -2.9], [1, 1.6], 'fixed', undefined, 1.5),
    txt([7.3, -1.1], 'x', 'fixed', 16), txt([0.6, 1.7], 'φ', 'fixed', 16), pt([1, -0.7], 'given', 'start', 6),
    txt([9.6, 1.0], 'ẋ = u₁', 'given', 17), txt([9.6, 0.2], 'φ̇ = u₂', 'given', 17), txt([9.6, -1.6], 'one period', 'fixed', 13)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k }) => k,
  reveal: ({ k }) => [poly(xsOf(0, 1, 30 * k + 30).map((t) => clP(lcPt(k)(t))), 'truth', 3, false, true), truthText([9.6, -2.5], `${k} loop${k > 1 ? 's' : ''}`, 20)],
  hints: ({ k }) => [
    [box([7.2, 4.4], 3.4, 0.6)],
    [nudge([1.6, -2.4], [6.0, -2.4], 'x out, then back')],
    [note([4.2, 2.3], `φ wiggles ${k} time${k > 1 ? 's' : ''}`, 14)],
    [poly(xsOf(0, 0.5, 15 * k + 15).map((t) => clP(lcPt(k)(t))), 'hint', 3)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === 2 * k, hint: () => [note([4.2, -3.0], 'out and back share loops', 14)] },
    { test: (p, { k }) => p === k + 1 || p === k - 1, hint: () => [note([4.2, -3.0], 'one loop per φ cycle', 14)] },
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
  scene: ({ pair }) => scene2([-0.6, -2.6, 11.6, 3.6],
    txt([2.2, 3.0], 'u₁ = a sin 2πt', 'accent', 16), waveGlyph(0.8, 1.9, 2.8, 0.45, 1, 'accent'),
    txt([7.2, 3.0], 'u₂ = b cos 4πt', 'accent', 16), waveGlyph(5.8, 1.9, 2.8, 0.45, 2, 'accent'),
    ...['q̇₁ = u₁', 'q̇₂ = u₂', 'q̇₃ = q₂ u₁', 'q̇₄ = q₃ u₁'].map((s, k): El2 => txt([1.4 + k * 2.6, 0.0], s, pair.includes(String(k + 1)) ? 'accent' : 'given', 16)),
    txt([5.0, -1.4], `trace (q${sub(Number(pair[0]))}, q${sub(Number(pair[1]))})`, 'given', 18), txt([5.0, -2.1], 'violet dot: start', 'fixed', 13)),
  widget: ({ pair, order }) => ({ k: 'choice', options: order.map((c) => ltCard(pair, c)) }),
  truth: ({ order }) => at(order, 'truth'),
  reveal: ({ pair }) => [truthText([9.6, -1.4], pair === '12' ? 'closed, 2 lobes' : 'open: q₄ drifts', 18)],
  hints: ({ pair }) => [
    [box([7.2, 3.0], 3.4, 0.6)],
    [note([9.6, -0.8], pair === '12' ? 'q₁, q₂ return' : 'q₄ is q_{k+2}', 14)],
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
      rect(5.6 + c * 1.45 - 0.5, -0.4, 5.6 + c * 1.45 + 0.5, 0.4, 'fixed', false, 1.5), txt([5.6 + c * 1.45, 0], '?', 'ghost', 18),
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
    [note([0, -1.85], 'x u₁ = (x²/2)˙: stuck', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => CH_POOL[ids[i]!]!.eq[2] === 'ż = x u₁'), hint: () => [note([0, -1.85], 'ż = x ẋ never leaves z − x²/2', 14)] },
    { test: (p, { ids }) => p.some((i) => CH_POOL[ids[i]!]!.eq[2] === 'ż = y² u₁'), hint: () => [note([0, -1.85], 'y² needs a new coordinate', 14)] },
    { test: (p, { ids }) => ids.some((k, i) => CH_POOL[k]!.ok && CH_POOL[k]!.eq[0] !== 'ẋ = u₁' && !p.includes(i)), hint: () => [note([0, -1.85], 'swapping input names is allowed', 14)] },
  ],
}));

// ═════════════ nonholonomic.chained-conversion-conditions ═════════════
interface HwI { which: 1 | 2; order: CarQ[] }
const HW_P: Pz = { x: -2.4, y: -0.6, t: 20 * D };
P.push(defineProbe<HwI, number>({
  id: 'nonholonomic.chained-conversion-conditions/which-h', concept: 'nonholonomic.chained-conversion-conditions', pattern: 'pick-picture',
  prompt: 'Which car coordinate can serve here?', difficulty: 4,
  promptFor: ({ which }) => `Which car coordinate can be h${sub(which)}?`,
  generate: (r) => ({ which: r.pick([1, 2] as const), order: perm(r, CQ_ORDER) }),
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
  widget: ({ order }) => ({ k: 'choice', options: order.map((c) => carQCard(c, CQ_PLAIN[c])) }),
  truth: ({ which, order }) => at(order, which === 1 ? 'x' : 'y'),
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
      rect(0.9 + c * 1.7 - 0.6, 0.6, 0.9 + c * 1.7 + 0.6, 1.4, 'fixed', false, 1.5), txt([0.9 + c * 1.7, 1.0], '?', 'ghost', 18),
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
    { test: (p, i) => i.ids[p[1]!] === 1, hint: () => [note([4.2, -2.4], 'z₂ has the most derivatives', 14)] },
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
    { test: (p, i) => Math.abs(p + szS(i)) < 0.1, hint: () => [note([0, -2.9], 'uphill to the right: positive', 14)] },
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
const SU_P = mkPlot(-60 * D, 60 * D, -2.5, 2.5, 5, 6.4, 0.6, 0);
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
      ...axesP(SU_P, 'φ', 'z₂', [-2, 2], [-60 * D, 0, 60 * D], (v) => `${n(v / D, 0)}°`),
      ...curveP(SU_P, suZ2(i), -60 * D, 60 * D, 'given', 2.5, false, 50),
      pt(p, 'given', undefined, 6), arr(p, [p[0], p[1] + 0.5 * i.v2], 'accent', `ż₂ = v₂ = ${i.v2}`, 3));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(i.v2 / suSlope(i)),
  tolerance: 0.06,
  live: (i, v) => { const p = SU_P.P(i.ph * D, suZ2(i)(i.ph * D)); return [arr(p, [p[0] + clamp(v, 0, 4) * (SU_P.W / (120 * D)) * 0.2, p[1]], 'pred', 'φ̇', 2.5)]; },
  reveal: (i) => [truthText([5.4, 2.8], `u₂ = ${n(i.v2 / suSlope(i))}`, 20)],
  hints: (i) => {
    const p = SU_P.P(i.ph * D, suZ2(i)(i.ph * D)), s = suSlope(i), k = (SU_P.Y(1) - SU_P.Y(0)) / (SU_P.X(1) - SU_P.X(0));
    return [
      [ring(p, 0.35)],
      [note([5.4, -2.6], 'ż₂ = (∂z₂/∂φ) φ̇', 14)],
      [seg([p[0] - 0.9, p[1] - 0.9 * s * k], [p[0] + 0.9, p[1] + 0.9 * s * k], 'hint', 2.5)],
      [note([5.4, 2.8], `∂z₂/∂φ = ${n(s)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.v2) < 0.06 && Math.abs(suSlope(i) - 1) > 0.1, hint: () => [note([1.4, -2.9], 'divide by the slope', 14)] },
    { test: (p, i) => Math.abs(p - i.v2 * suSlope(i)) < 0.06, hint: () => [note([1.4, -2.9], 'φ̇ = v₂ / slope', 14)] },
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
  reveal: (i) => curveP(HC_P, hcF(i), 0, 1, 'truth', 3, false, 50),
  hints: (i) => [
    [box([12.0, i.kind === 'const' ? 4.8 : 4.4], 3.2, i.kind === 'const' ? 1.5 : 0.7)],
    [note([12.0, -0.4], 'ṗ = −∂H/∂q', 15)],
    [note([12.0, -1.2], i.kind === 'const' ? '∂H/∂q = 0' : 'ṗ₁ = −p₂ u₁', 15)],
    [mark(HC_P.P(0.5, hcF(i)(0.5)), n(hcF(i)(0.5)))],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'const' && skRms(p, skT(HC_P, () => i.p10)) > 0.6, hint: () => [note([12.0, -2.2], 'H has no q in it', 14)] },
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
    if (s * s * h0 >= -10) out.push({ w, s });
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

// ═════════════ nonholonomic.optimal-input-rate ═════════════
// Brockett: Ω₁₂ = pᵀ[g₁, g₂] = 2p₃; the optimal u turns at that rate.
interface OeI { p: number[]; q: number[]; u0: V2 }
const oeOmega = memo((i: OeI) => cl(Number(dot3(i.p, lieBr(BR_G1, BR_G2)(i.q)).toFixed(3))));
const OE_C: V2 = [5.6, 0];
P.push(defineProbe<OeI, number>({
  id: 'nonholonomic.optimal-input-rate/omega-entry', concept: 'nonholonomic.optimal-input-rate', pattern: 'set-value',
  prompt: 'Set Ω₁₂ for this costate.', difficulty: 3,
  generate: (r) => ({ p: [r.int(-2, 2), r.int(-2, 2), r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2])], q: [r.int(-1, 1), r.int(-1, 1), 0], u0: r.pick([[1.6, 0.6], [0.4, 1.6], [-1.2, 1.2]] as V2[]) }),
  scene: (i) => scene2([-6.2, -3.0, 8.8, 3.2],
    txt([-3.4, 2.6], 'g₁ = (1, 0, −q₂)', 'given', 17), txt([-3.4, 1.9], 'g₂ = (0, 1, q₁)', 'given', 17),
    txt([-3.4, 0.9], `p = (${i.p.map(n).join(', ')})`, 'accent', 18),
    txt([-3.4, -0.3], 'u̇ = Ω u', 'given', 18), txt([-3.4, -1.0], 'Ωᵢⱼ = pᵀ[gᵢ, gⱼ]', 'given', 16),
    txt([1.6, 0.6], 'Ω =', 'given', 18), ...wmat(2.4, 0.9, [[0, '?'], ['?', 0]], 'ghost', 0.6, 0.6, 16).els,
    circ(OE_C, 1.8, 'fixed', false, true, 1), seg([OE_C[0] - 2.2, 0], [OE_C[0] + 2.2, 0], 'fixed', 1), seg([OE_C[0], -2.2], [OE_C[0], 2.4], 'fixed', 1),
    txt([OE_C[0] + 2.4, -0.3], 'u₁', 'fixed', 14), txt([OE_C[0] + 0.3, 2.6], 'u₂', 'fixed', 14),
    arr(OE_C, addP(OE_C, i.u0), 'given', 'u', 3)),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => oeOmega(i),
  live: (i, v) => {
    const tip = addP(OE_C, i.u0), d: V2 = [v * i.u0[1] * 0.3, -v * i.u0[0] * 0.3];
    return [...wmat(2.4, 0.9, [[0, n(v)], [n(-v), 0]], 'pred', 0.6, 0.6, 16).els, ...(Math.abs(v) > 1e-9 ? [arr(tip, addP(tip, d), 'pred', 'u̇', 2.5)] : [])];
  },
  reveal: (i) => [truthText([-3.4, -2.4], `Ω₁₂ = ${n(oeOmega(i))}`, 22)],
  hints: (i) => [
    [box([-3.4, -1.0], 3.6, 0.6)],
    [note([-3.4, -1.7], '[g₁, g₂] = (0, 0, 2)', 15)],
    [note([-3.4, -2.4], 'only p₃ counts', 15)],
    [note([1.6, -1.2], `2 × ${i.p[2]! < 0 ? `(${n(i.p[2]!)})` : n(i.p[2]!)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.p[2]!) < 0.25, hint: () => [note([1.6, -2.4], 'the bracket has a 2', 14)] },
    { test: (p, i) => Math.abs(p + oeOmega(i)) < 0.25, hint: () => [note([1.6, -2.4], 'Ω₁₂ uses [g₁, g₂]', 14)] },
    { test: (p, i) => Math.abs(p - 2 * (i.p[0]! + i.p[1]!)) < 0.25 && i.p[0]! + i.p[1]! !== i.p[2]!, hint: () => [note([1.6, -2.4], 'p₁, p₂ meet zeros', 14)] },
  ],
}));

interface OsI { kind: 'flat' | 'turn'; w: number; u0: V2 }
const OS_P = mkPlot(0, 1, -3, 3, 6, 9, 0, 0);
const osRun = memo((i: OsI) => traj((_t, x) => [i.w * x[1]!, -i.w * x[0]!], [i.u0[0], i.u0[1]], 1, 200));
const osF = (i: OsI) => (t: number) => { const R = osRun(i), k = clamp(Math.round(t * 200), 0, 200); return R[k]![0]!; };
P.push(defineProbe<OsI, number[]>({
  id: 'nonholonomic.optimal-input-rate/input-over-time', concept: 'nonholonomic.optimal-input-rate', pattern: 'sketch-curve',
  prompt: 'Sketch the optimal u₁ over time.', difficulty: 3,
  generate: (r) => { const kind = r.pick(['flat', 'turn'] as const); return { kind, w: kind === 'flat' ? 0 : r.pick([PI, 2 * PI]), u0: r.pick([[2, 0], [0, 2], [-2, 1], [1.5, -1.5]] as V2[]) }; },
  scene: (i) => scene2([-1.6, -3.6, 15.4, 4.4],
    ...axesP(OS_P, 't', 'u₁', [-3, -2, -1, 1, 2, 3], [0, 0.5, 1]),
    pt(OS_P.P(0, i.u0[0]), 'given', 'u₁(0)'),
    txt([12.6, 3.7], i.kind === 'flat' ? 'g₁ = (1, 0, 1)' : 'g₁ = (1, 0, −q₂)', 'given', 16),
    txt([12.6, 3.0], i.kind === 'flat' ? 'g₂ = (0, 1, 1)' : 'g₂ = (0, 1, q₁)', 'given', 16),
    txt([12.6, 1.9], i.kind === 'flat' ? 'p = (1, 2, 1)' : `p₃ = ${i.w === PI ? 'π/2' : 'π'}`, 'accent', 17),
    txt([12.6, 0.8], `u(0) = (${n(i.u0[0])}, ${n(i.u0[1])})`, 'accent', 16),
    txt([12.6, -0.4], 'u̇ = Ω u', 'given', 17)),
  widget: () => skW(OS_P),
  truth: (i) => skT(OS_P, osF(i)),
  reveal: (i) => curveP(OS_P, osF(i), 0, 1, 'truth', 3, false, 50),
  hints: (i) => [
    [box([12.6, 3.35], 3.6, 1.4)],
    [note([12.6, -1.2], i.kind === 'flat' ? '[g₁, g₂] = 0' : '[g₁, g₂] = (0, 0, 2)', 14)],
    [note([12.6, -2.0], i.kind === 'flat' ? 'Ω = 0: u fixed' : `turns ${i.w === PI ? 'half' : 'once'} in t = 1`, 14)],
    [mark(OS_P.P(0.5, osF(i)(0.5)), n(osF(i)(0.5)))],
  ],
  misconceptions: [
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
P.push(defineProbe<CpI, number[]>({
  id: 'nonholonomic.constant-norm-optimal/pick-plots', concept: 'nonholonomic.constant-norm-optimal', pattern: 'pick-picture',
  prompt: 'Pick every input that could be least-squares optimal.', difficulty: 3,
  generate: (r) => { const m = r.int(1, 3); return { ks: r.shuffle([...r.shuffle([...CP_OK]).slice(0, m), ...r.shuffle([...CP_BAD]).slice(0, 4 - m)]) }; },
  scene: () => scene2([-4.6, -2.0, 4.6, 2.4],
    txt([-2.0, 1.6], 'u₁ solid', 'given', 18), txt([2.0, 1.6], 'u₂ dashed', 'accent', 18),
    txt([0, 0.3], 'drift-free, ∫‖u‖² least', 'fixed', 16), txt([0, -0.6], 'u̇ = Ω u, Ω skew', 'fixed', 16)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(cpCard) }),
  truth: ({ ks }) => ks.map((k, i) => (CP_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -1.6], ks.map((k, i) => (CP_OK.includes(k) ? 'ABCD'[i] : '')).filter(Boolean).join(' · '), 22)],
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
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 6, display: 'numberline' }),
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
const SP_F: Record<SpK, (t: number) => number> = { tri: (t) => 4 * (0.5 - Math.abs(t - 0.5)), ramp: (t) => 4 * t, step: (t) => (t < 0.5 ? 3 : 1) };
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
    if (Math.max(...ws.map(Math.abs)) <= 4.5 && Math.max(...qs.map(Math.abs)) <= 2.4 && (p4 === 0 || Math.max(...qs) - Math.min(...qs) >= 0.8)) out.push(i);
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
    ...axesP(ET_Q, 't', 'q₁', [-2, 2]), ...curveP(ET_Q, etQ(i), 0, 1, 'given', 2.5, false, 60),
    ...axesP(ET_W, 't', 'Ω', [-4, -2, 2, 4], [0.5, 1]),
    ...ENGEL_TXT(12.8, 6.4, 15),
    txt([12.8, 2.6], 'Ω = 2(p₃ + p₄ q₁)', 'given', 16),
    txt([12.8, 1.4], `p₃ = ${n(i.p3)}, p₄ = ${n(i.p4)}`, 'accent', 16)),
  widget: () => skW(ET_W),
  truth: (i) => skT(ET_W, etW(i)),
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

// ═════════════ nonholonomic.engel-elliptic-inputs ═════════════
// The input angle obeys φ̈ = −k sin φ (k = 2p₄‖u‖): a pendulum. From φ = 0 it clears the top iff φ̇(0)² > 4k.
type TsK = 'turn' | 'swing' | 'still';
interface TsI { k: number; w: number }
const tsKind = (i: TsI): TsK => (i.w === 0 ? 'still' : i.w * i.w > 4 * i.k ? 'turn' : 'swing');
const TS_POOL = (() => {
  const out: TsI[] = [];
  for (const k of [0.5, 1, 2]) for (const w of [0, 0.5, 1, 1.5, 2, 2.5, 3, 3.5, -1, -2, -3]) if (Math.abs(w * w - 4 * k) >= 0.75) out.push({ k, w });
  return out;
})();
const TS_ORDER: TsK[] = ['turn', 'swing', 'still'];
const tsCard = (k: TsK): Scene2 => {
  const c: V2 = [0, 0.3];
  if (k === 'turn') return card([-2, -1.6, 2, 1.8], circ(c, 1, 'fixed', false, true, 1.5), poly(xsOf(20, 320, 40).map((a): V2 => [Math.cos(a * D), 0.3 + Math.sin(a * D)]), 'given', 3), arr([Math.cos(320 * D), 0.3 + Math.sin(320 * D)], [Math.cos(340 * D), 0.3 + Math.sin(340 * D)], 'given', undefined, 3), txt([0, -1.3], 'keeps turning', 'given', 15));
  if (k === 'swing') return card([-2, -1.6, 2, 1.8], circ(c, 1, 'fixed', false, true, 1.5), poly(xsOf(-60, 60, 30).map((a): V2 => [Math.cos(a * D), 0.3 + Math.sin(a * D)]), 'given', 3), arr([Math.cos(50 * D), 0.3 + Math.sin(50 * D)], [Math.cos(62 * D), 0.3 + Math.sin(62 * D)], 'given', undefined, 3), arr([Math.cos(-50 * D), 0.3 + Math.sin(-50 * D)], [Math.cos(-62 * D), 0.3 + Math.sin(-62 * D)], 'given', undefined, 3), txt([0, -1.3], 'swings back', 'given', 15));
  return card([-2, -1.6, 2, 1.8], circ(c, 1, 'fixed', false, true, 1.5), arr(c, [1, 0.3], 'given', undefined, 3), pt([1, 0.3], 'given'), txt([0, -1.3], 'stays put', 'given', 15));
};
P.push(defineProbe<TsI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/turn-or-swing', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'pick-picture',
  prompt: 'What does the input direction do?', difficulty: 3,
  generate: (r) => ({ ...r.pick(TS_POOL) }),
  scene: (i) => scene2([-4.2, -3.0, 6.4, 3.0],
    circ([0, 0], 2, 'fixed', false, true, 1.5), arr([0, 0], [2, 0], 'given', 'u', 3),
    ...(i.w !== 0 ? [poly(xsOf(0, Math.sign(i.w) * 35, 12).map((a): V2 => [2.5 * Math.cos(a * D), 2.5 * Math.sin(a * D)]), 'accent', 2.5), arr([2.5 * Math.cos(Math.sign(i.w) * 35 * D), 2.5 * Math.sin(Math.sign(i.w) * 35 * D)], [2.5 * Math.cos(Math.sign(i.w) * 45 * D), 2.5 * Math.sin(Math.sign(i.w) * 45 * D)], 'accent', undefined, 2.5)] : []),
    txt([2.6, -0.45], 'φ = 0', 'fixed', 14),
    txt([4.0, 2.2], 'φ̈ = −k sin φ', 'given', 19), txt([4.0, 1.2], `k = ${n(i.k)}`, 'accent', 19),
    txt([4.0, 0.2], `φ̇(0) = ${n(i.w)}`, 'accent', 19), txt([4.0, -0.8], 'φ(0) = 0', 'given', 16)),
  widget: () => ({ k: 'choice', options: TS_ORDER.map(tsCard) }),
  truth: (i) => TS_ORDER.indexOf(tsKind(i)),
  reveal: (i) => [truthText([4.0, -2.2], tsKind(i) === 'turn' ? 'over the top' : tsKind(i) === 'swing' ? 'falls short' : 'rests at φ = 0', 18)],
  hints: (i) => [
    [box([4.0, 2.2], 3.2, 0.7)],
    [note([4.0, -1.6], 'a pendulum in φ', 14)],
    [note([4.0, -2.2], 'top needs φ̇² > 4k', 14)],
    [note([4.0, -2.8], `φ̇(0)² = ${n(i.w * i.w)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => p === 2 && i.w !== 0, hint: () => [note([-1.0, 2.6], 'it starts spinning', 14)] },
    { test: (p, i) => p === 0 && tsKind(i) === 'swing', hint: () => [note([-1.0, 2.6], 'too slow for the top', 14)] },
    { test: (p, i) => p === 1 && tsKind(i) === 'turn', hint: () => [note([-1.0, 2.6], 'fast enough to clear', 14)] },
    { test: (p, i) => p !== 2 && i.w === 0, hint: () => [note([-1.0, 2.6], 'φ = 0 is a rest point', 14)] },
  ],
}));

// Energy ½φ̇² + k(1 − cos φ) is conserved: at the top φ̇ = √(φ̇(0)² − 4k).
interface RtI { k: number; w: number }
const RT_POOL = (() => {
  const out: RtI[] = [];
  for (const w of [1.5, 2, 2.5, 3, 3.5]) for (const b of [0.25, 1, 2.25, 4, 6.25]) { const k = (w * w - b) / 4; if (k >= 0.25 && k <= 3 && Number.isInteger(k * 4)) out.push({ k, w }); }
  return out;
})();
const rtV = (i: RtI) => (ph: number) => Math.sqrt(Math.max(0, i.w * i.w - 2 * i.k * (1 - Math.cos(ph))));
const RT_P = mkPlot(0, 2 * PI, 0, 4, 5, 9, 0, 0);
const piLab = (v: number) => (v === 0 ? '0' : v === PI ? 'π' : v === PI / 2 ? 'π/2' : v === 2 * PI ? '2π' : '3π/2');
P.push(defineProbe<RtI, number>({
  id: 'nonholonomic.engel-elliptic-inputs/rate-at-top', concept: 'nonholonomic.engel-elliptic-inputs', pattern: 'set-value',
  prompt: 'Set φ̇ as the input passes φ = π.', difficulty: 3,
  generate: (r) => ({ ...r.pick(RT_POOL) }),
  scene: (i) => scene2([-1.6, -1.4, 15.6, 6.4],
    ...axesP(RT_P, 'φ', 'φ̇', [1, 2, 3, 4], [PI / 2, PI, 1.5 * PI, 2 * PI], piLab),
    ...curveP(RT_P, rtV(i), 0, PI / 2, 'given', 3, false, 30),
    pt(RT_P.P(0, i.w), 'given', `φ̇(0) = ${n(i.w)}`),
    seg(RT_P.P(PI, 0), RT_P.P(PI, 4), 'accent', 2, true), txt(RT_P.P(PI + 0.25, 4.3), '?', 'accent', 20),
    txt([12.6, 5.0], 'φ̈ = −k sin φ', 'given', 18), txt([12.6, 4.0], `k = ${n(i.k)}`, 'accent', 19)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(rtV(i)(PI)),
  tolerance: 0.08,
  live: (_i, v) => [pt(RT_P.P(PI, v), 'pred', undefined, 7)],
  reveal: (i) => [...curveP(RT_P, rtV(i), PI / 2, 2 * PI, 'truth', 3, true, 60), truthPoint(RT_P.P(PI, rtV(i)(PI)), n(rtV(i)(PI)))],
  hints: (i) => [
    [ring(RT_P.P(0, i.w), 0.4)],
    [note([12.6, 2.9], '½φ̇² + k(1 − cos φ) holds', 13)],
    [note([12.6, 2.2], 'at π: 1 − cos π = 2', 14)],
    [note([12.6, 1.5], `start: ½·${n(i.w)}² = ${n(i.w * i.w / 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.w) < 0.08, hint: () => [note([12.6, 0.4], 'it slows on the climb', 14)] },
    { test: (p, i) => Math.abs(p - Math.sqrt(i.w * i.w - 2 * i.k)) < 0.08, hint: () => [note([12.6, 0.4], 'the top costs 2k', 14)] },
    { test: (p, i) => Math.abs(p - (i.w * i.w - 4 * i.k)) < 0.08 && Math.abs(i.w * i.w - 4 * i.k - 1) > 0.01, hint: () => [note([12.6, 0.4], 'take the square root', 14)] },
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
P.push(defineProbe<ReI, number>({
  id: 'nonholonomic.ritz-approximation/input-energy', concept: 'nonholonomic.ritz-approximation', pattern: 'set-value',
  prompt: 'Set the cost ∫u² dt of this input.', difficulty: 3,
  generate: (r) => ({ a: [...r.pick(RE_POOL).a] as [number, number, number] }),
  scene: (i) => scene2([-1.6, -3.6, 16.4, 3.8],
    ...axesP(RE_P, 't', 'u', [-4, -2, 2, 4], [0.5, 1]), ...curveP(RE_P, reU(i), 0, 1, 'given', 3, false, 60),
    txt([12.6, 3.0], 'e₀ = 1', 'given', 16), txt([12.6, 2.3], 'e₁ = √2 cos 2πt', 'given', 16), txt([12.6, 1.6], 'e₂ = √2 sin 2πt', 'given', 16),
    txt([12.6, 0.4], 'u = Σ αₖ eₖ', 'given', 17),
    txt([12.6, -0.6], `α = (${i.a.map(n).join(', ')})`, 'accent', 18)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => cl(Number(simpson((t) => reU(i)(t) ** 2, 0, 1, 400).toFixed(4))),
  reveal: (i) => [truthText([12.6, -2.8], `∫u² = ${i.a.map((x) => (x < 0 ? `(${n(x)})²` : `${n(x)}²`)).join(' + ')} = ${n(i.a.reduce((s, x) => s + x * x, 0))}`, 16)],
  hints: (i) => [
    [box([12.6, 2.3], 3.8, 2.2)],
    [note([12.6, -1.4], 'orthonormal basis', 13)],
    [note([12.6, -2.0], '∫ eⱼ eₖ = 0 (j ≠ k)', 13)],
    [note([12.6, -2.6], `α₀² = ${n(i.a[0] ** 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.a[0] ** 2 + 2 * (i.a[1] ** 2 + i.a[2] ** 2))) < 0.25 && i.a[1] ** 2 + i.a[2] ** 2 > 0, hint: () => [note([5, -3.3], 'the √2 makes each eₖ unit', 14)] },
    { test: (p, i) => Math.abs(p - Math.abs(i.a.reduce((s, x) => s + x, 0)) ** 2) < 0.25 && Math.abs(i.a.reduce((s, x) => s + x, 0)) ** 2 !== i.a.reduce((s, x) => s + x * x, 0), hint: () => [note([5, -3.3], 'cross terms vanish', 14)] },
    { test: (p, i) => Math.abs(p - i.a.reduce((s, x) => s + Math.abs(x), 0)) < 0.25 && i.a.reduce((s, x) => s + Math.abs(x), 0) !== i.a.reduce((s, x) => s + x * x, 0), hint: () => [note([5, -3.3], 'square each weight', 14)] },
  ],
}));

// The best cost over N basis functions can only drop as N grows (nested spaces), levelling off at the true optimum.
type CnK = 'decay' | 'steps' | 'rise' | 'ushape' | 'zigzag';
const CN_F: Record<CnK, (N: number) => number> = {
  decay: (N) => 1 + 3 * 0.55 ** (N - 1),
  steps: (N) => 1 + 3 * 0.45 ** Math.floor((N - 1) / 2),
  rise: (N) => 1 + 2.6 * (1 - 0.7 ** (N - 1)),
  ushape: (N) => 1.2 + 0.18 * (N - 4) ** 2,
  zigzag: (N) => 1.3 + 1.2 * 0.8 ** N + (N % 2 ? 0.9 : 0),
};
const cnCard = (k: CnK): Scene2 => card([-0.6, -0.7, 4.6, 4.4],
  arr([0, 0], [4.3, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 4.2], 'fixed', undefined, 1.5),
  txt([4.3, -0.4], 'N', 'fixed', 13), txt([-0.35, 4.0], 'J', 'fixed', 13),
  poly([1, 2, 3, 4, 5, 6, 7, 8].map((N): V2 => clP([N * 0.5, CN_F[k](N)])), 'given', 1.6),
  ...[1, 2, 3, 4, 5, 6, 7, 8].map((N) => pt(clP([N * 0.5, CN_F[k](N)]), 'given', undefined, 5)));
interface CvI { ks: CnK[] }
P.push(defineProbe<CvI, number>({
  id: 'nonholonomic.ritz-approximation/cost-vs-basis', concept: 'nonholonomic.ritz-approximation', pattern: 'pick-picture',
  prompt: 'Best Ritz cost as the basis grows?', difficulty: 2,
  generate: (r) => ({ ks: r.shuffle([r.pick(['decay', 'steps'] as const), ...r.shuffle(['rise', 'ushape', 'zigzag'] as CnK[])]) }),
  scene: () => scene2([-4.6, -2.0, 4.6, 2.2],
    txt([0, 1.4], 'span{e₀, …, e_{N−1}}', 'given', 19), txt([0, 0.4], 'best α for N terms', 'given', 17),
    txt([0, -0.6], 'J = least cost found', 'fixed', 16)),
  widget: ({ ks }) => ({ k: 'choice', options: ks.map(cnCard) }),
  truth: ({ ks }) => ks.findIndex((k) => k === 'decay' || k === 'steps'),
  reveal: () => [truthText([0, -1.5], 'never rises; plateaus', 18)],
  hints: () => [
    [box([0, 1.4], 4.2, 0.8)],
    [note([0, -1.3], 'N + 1 terms contain N', 14)],
    [note([0, 2.0], 'old choices remain', 14)],
    [note([-2.8, -1.8], 'compare J at N and N + 1', 13)],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'rise', hint: () => [note([0, -1.9], 'more freedom never hurts', 14)] },
    { test: (p, { ks }) => ks[p] === 'ushape', hint: () => [note([0, -1.9], 'the old optimum stays allowed', 14)] },
    { test: (p, { ks }) => ks[p] === 'zigzag', hint: () => [note([0, -1.9], 'nested spaces cannot bounce', 14)] },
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
interface RgI { kind: 'energy' | 'miss'; ks: RgK[] }
P.push(defineProbe<RgI, number>({
  id: 'nonholonomic.ritz-penalty-cost/trend-vs-weight', concept: 'nonholonomic.ritz-penalty-cost', pattern: 'pick-picture',
  prompt: 'How does it change as γ grows?',
  promptFor: ({ kind }) => (kind === 'energy' ? 'Input energy α² as γ grows?' : 'Endpoint miss as γ grows?'), difficulty: 3,
  generate: (r) => ({ kind: r.pick(['energy', 'miss'] as const), ks: r.shuffle(['levels', 'falls', 'grows', 'peak'] as RgK[]) }),
  scene: (i) => scene2([-4.6, -2.0, 4.6, 2.2],
    txt([0, 1.4], 'J = α² + γ (d − cα)²', 'given', 19), txt([0, 0.4], 'α minimises J', 'fixed', 16),
    txt([0, -0.6], i.kind === 'energy' ? 'track α²' : 'track |d − cα|', 'accent', 18)),
  widget: ({ ks }) => ({ k: 'choice', options: ks.map(rgCard) }),
  truth: ({ kind, ks }) => ks.indexOf(kind === 'energy' ? 'levels' : 'falls'),
  reveal: (i) => [truthText([0, -1.5], i.kind === 'energy' ? 'rises to (d/c)²' : 'falls to 0', 18)],
  hints: (i) => [
    [box([0, 1.4], 4.6, 0.8)],
    [note([0, -1.3], 'tiny γ: α ≈ 0', 14)],
    [note([0, 2.0], 'huge γ: cα ≈ d', 14)],
    [note([-2.6, -1.8], 'α* = γcd/(1 + γc²)', 13)],
  ],
  misconceptions: [
    { test: (p, i) => i.ks[p] === 'grows', hint: () => [note([0, -1.9], 'α stops at d/c', 14)] },
    { test: (p, i) => i.ks[p] === 'peak', hint: () => [note([0, -1.9], 'it changes one way only', 14)] },
    { test: (p, i) => (i.kind === 'energy' && i.ks[p] === 'falls') || (i.kind === 'miss' && i.ks[p] === 'levels'), hint: () => [note([0, -1.9], 'γ trades miss for energy', 14)] },
  ],
}));
