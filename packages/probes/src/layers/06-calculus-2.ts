// Calculus, part 2: mixed partials, continuity, series, path chain rule, integrals over regions,
// running totals, ε–δ, wiggled paths, Euler–Lagrange, arc length, curvature, level sets,
// implicit/inverse functions, open/compact sets, homeomorphisms, smoothness, tangent planes,
// directional derivatives and change of variables. Every probe is a picture: slopes, areas,
// tangent lines and sketched curves. Truths come from @crucible/math or the small numerics below.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, n, PI, DEG, shuffled, scramble,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Rng,
} from '../kit.ts';
import { dot, norm, angleDiff, wrap, mulV, det, rot2, type Mat } from '@crucible/math';

// ───────────── helpers ─────────────
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const hseg = (a: V2, b: V2, dash = true): El2 => seg(a, b, 'hint', 2.5, dash);
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const crv = (f: (x: number) => number, from: number, to: number, role: Role = 'given', width = 2.5, dash = false): El2 =>
  ({ k: 'curve', f, from, to, role, width, ...(dash ? { dash } : {}) });
const prm = (f: (s: number) => V2, from: number, to: number, role: Role = 'given', width = 2.5, dash = false): El2 =>
  ({ k: 'param', f, from, to, role, width, ...(dash ? { dash } : {}) });
const circ = (c: V2, r: number, role: Role = 'given', dash = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}) });
/** A soft filled polygon, stacked `level` times to make it darker (each layer adds ~12%). */
const shade = (pts: readonly V2[], role: Role = 'accent', level = 1): El2[] =>
  Array.from({ length: Math.max(1, Math.round(level)) }, (): El2 => ({ k: 'polyline', pts, closed: true, fill: true, role, width: 0 }));
const box = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const GRID: El2 = { k: 'grid', step: 1, role: 'fixed' };
const lin = (a: number, b: number, N: number) => Array.from({ length: N }, (_, k) => a + ((b - a) * k) / (N - 1));
const rmsOf = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
/** Simpson's rule on [a, b] with m (even) panels. */
function simpson(f: (x: number) => number, a: number, b: number, m = 200): number {
  if (a === b) return 0;
  const h = (b - a) / m; let s = f(a) + f(b);
  for (let k = 1; k < m; k++) s += (k % 2 ? 4 : 2) * f(a + k * h);
  return (s * h) / 3;
}
const SUP = '⁰¹²³⁴⁵⁶⁷⁸⁹';
const sup = (k: number) => String(k).split('').map((d) => (d === '-' ? '⁻' : SUP[Number(d)]!)).join('');
/** v^k as text: '' for k = 0, 'x' for k = 1, 'x³' otherwise. */
const pw = (v: string, k: number) => (k === 0 ? '' : k === 1 ? v : v + sup(k));
const fact = (k: number): number => (k <= 1 ? 1 : k * fact(k - 1));
/** Polygon under f from a to b down to y = y0. */
const under = (f: (x: number) => number, a: number, b: number, y0 = 0, N = 40): V2[] =>
  [[a, y0], ...lin(a, b, N).map((x): V2 => [x, f(x)]), [b, y0]];
/** Short x/y axes with arrowless lines. */
const axes = (x0: number, x1: number, y0: number, y1: number, role: Role = 'fixed'): El2[] => [seg([x0, 0], [x1, 0], role, 1.6), seg([0, y0], [0, y1], role, 1.6)];
/** Tick marks along the x axis (at y) with small labels underneath. */
const xticks = (xs: readonly number[], y = 0, lab: (x: number) => string = (x) => n(x), size = 12, drop = 0.28): El2[] =>
  xs.flatMap((x) => [seg([x, y - 0.07], [x, y + 0.07], 'fixed', 1.5), txt([x, y - drop], lab(x), 'fixed', size)]);
const yticks = (ys: readonly number[], x = 0, lab: (y: number) => string = (y) => n(y), size = 12, off = 0.3): El2[] =>
  ys.flatMap((y) => [seg([x - 0.07, y], [x + 0.07, y], 'fixed', 1.5), txt([x - off, y], lab(y), 'fixed', size)]);
/** Clamp a function's output to a band so curves that blow up stay finite and off-stage. */
const clampF = (f: (x: number) => number, lo: number, hi: number) => (x: number) => { const y = f(x); return Number.isFinite(y) ? Math.max(lo, Math.min(hi, y)) : hi; };
const LET = ['A', 'B', 'C', 'D'];
/** One targeted misconception per wrong picture: when the learner picks option k, show hint(i, k). */
function optMis<I extends { answer: number }>(count: number, hint: (i: I, k: number) => El2[]) {
  return Array.from({ length: count }, (_, k) => ({ test: (p: number, i: I) => p === k && k !== i.answer, hint: (i: I) => hint(i, k) }));
}
/** Move a whole picture: scale by s about the origin, then shift to c. */
function place(e: El2, c: V2, s: number): El2 {
  const T = (p: V2): V2 => [c[0] + s * p[0], c[1] + s * p[1]];
  switch (e.k) {
    case 'point': return { ...e, at: T(e.at) };
    case 'dots': return { ...e, pts: e.pts.map(T) };
    case 'segment': return { ...e, a: T(e.a), b: T(e.b) };
    case 'arrow': return { ...e, from: T(e.from), to: T(e.to) };
    case 'polyline': return { ...e, pts: e.pts.map(T) };
    case 'circle': return { ...e, c: T(e.c), r: e.r * s };
    case 'arc': return { ...e, c: T(e.c), r: e.r * s };
    case 'curve': { const f = e.f; return { k: 'param', f: (x: number) => T([x, f(x)]), from: e.from, to: e.to, role: e.role, width: e.width, dash: e.dash, opacity: e.opacity }; }
    case 'param': { const f = e.f; return { ...e, f: (u: number) => T(f(u)) }; }
    case 'text': return { ...e, at: T(e.at) };
    case 'interval': return { ...e, a: c[0] + s * e.a, b: c[0] + s * e.b, y: c[1] + s * (e.y ?? 0) };
    default: return e;
  }
}
const placeAll = (els: readonly El2[], c: V2, s: number) => els.map((e) => place(e, c, s));
/** A 2 × 2 sheet of the four option pictures (local view [−2.2, 2.2] × [−1.7, 1.7]) with letters. */
const SHEET: V2[] = [[-2.45, 1.95], [2.45, 1.95], [-2.45, -1.95], [2.45, -1.95]];
const SHEET_VIEW = [-4.9, -3.9, 4.9, 3.9] as const;
const sheet = (opts: readonly El2[][]): El2[] => opts.flatMap((els, k) => [
  ...placeAll(els, SHEET[k]!, 1), { k: 'polyline', pts: box(SHEET[k]![0] - 2.3, SHEET[k]![1] - 1.8, SHEET[k]![0] + 2.3, SHEET[k]![1] + 1.8), closed: true, role: 'fixed', width: 1 } as El2,
  txt([SHEET[k]![0] - 2.0, SHEET[k]![1] + 1.5], LET[k]!, 'fixed', 15),
]);
const optScene = (els: readonly El2[]): Scene2 => scene2([-2.3, -1.8, 2.3, 1.8], ...els);
/** A "cross out" over a sheet panel. */
const strike = (k: number): El2[] => { const [cx, cy] = SHEET[k]!; return [seg([cx - 1.6, cy - 1.2], [cx + 1.6, cy + 1.2], 'hint', 3), seg([cx - 1.6, cy + 1.2], [cx + 1.6, cy - 1.2], 'hint', 3)]; };
/** e^(Aθ) for a 2×2 matrix by Taylor series (A small). */
function expm2(A: Mat, th: number): number[][] {
  let term = [[1, 0], [0, 1]], S = [[1, 0], [0, 1]];
  for (let k = 1; k < 40; k++) {
    term = [[0, 1].map((j) => (term[0]![0]! * A[0]![j]! + term[0]![1]! * A[1]![j]!) * th / k), [0, 1].map((j) => (term[1]![0]! * A[0]![j]! + term[1]![1]! * A[1]![j]!) * th / k)];
    S = [[S[0]![0]! + term[0]![0]!, S[0]![1]! + term[0]![1]!], [S[1]![0]! + term[1]![0]!, S[1]![1]! + term[1]![1]!]];
  }
  return S;
}
const mv = (A: Mat, v: V2): V2 => { const r = mulV(A, v); return [r[0]!, r[1]!]; };
const addV = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subV = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const sc = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const unit = (a: V2): V2 => { const l = Math.hypot(a[0], a[1]) || 1; return [a[0] / l, a[1] / l]; };
const perp = (a: V2): V2 => [-a[1], a[0]];
const dist2 = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const ang = (a: V2) => Math.atan2(a[1], a[0]);
/** Linear expression p·x + q·y as text: '2x + y', '−y', '0'. */
function linStr(p: number, q: number): string {
  const parts: string[] = [];
  const term = (c: number, v: string) => (c === 0 ? '' : `${Math.abs(c) === 1 ? '' : Math.abs(c)}${v}`);
  if (p) parts.push(`${p < 0 ? '−' : ''}${term(p, 'x')}`);
  if (q) parts.push(parts.length ? `${q < 0 ? '− ' : '+ '}${term(q, 'y')}` : `${q < 0 ? '−' : ''}${term(q, 'y')}`);
  return parts.length ? parts.join(' ') : '0';
}
/** Vector judge for "direction" arrows: angle within 12° and a sensible length. */
const dirJudge = (from: V2, maxLen = 2.2) => (p: V2, t: V2) => {
  const a: V2 = subV(p, from), b: V2 = subV(t, from), la = Math.hypot(a[0], a[1]);
  const e = la < 1e-9 ? PI : angleDiff(ang(a), ang(b));
  return { ok: e <= 12 * DEG && la >= 0.4 && la <= maxLen, err: e + Math.max(0, la - maxLen) + Math.max(0, 0.4 - la) };
};

// ═════════════ calculus.mixed-partials ═════════════
/** f = xᵃyᵇ: both orders of differentiation meet in the same box. */
const mpSquare = defineProbe<{ a: number; b: number }, number>({
  id: 'calculus.mixed-partials/both-orders', concept: 'calculus.mixed-partials', pattern: 'count', prompt: 'What number goes in the bottom box?', difficulty: 2,
  generate: (r) => ({ a: r.int(2, 4), b: r.int(2, 4) }),
  scene: ({ a, b }) => scene2([-5.2, -3.4, 5.2, 3.4],
    txt([0, 2.75], `f = ${pw('x', a)}${pw('y', b)}`, 'given', 28),
    txt([-3.2, 0.25], `f_x = ${a}${pw('x', a - 1)}${pw('y', b)}`, 'given', 20),
    txt([3.2, 0.25], `f_y = ${b}${pw('x', a)}${pw('y', b - 1)}`, 'given', 20),
    txt([0, -2.55], `f_xy = ? · ${pw('x', a - 1)}${pw('y', b - 1)}`, 'accent', 24),
    arr([-0.7, 2.3], [-2.7, 0.8], 'given'), txt([-2.1, 1.85], '∂x', 'fixed', 16),
    arr([0.7, 2.3], [2.7, 0.8], 'given'), txt([2.1, 1.85], '∂y', 'fixed', 16),
    arr([-2.7, -0.3], [-0.9, -2.05], 'given'), txt([-2.2, -1.4], 'then ∂y', 'fixed', 15),
    arr([2.7, -0.3], [0.9, -2.05], 'given'), txt([2.2, -1.4], 'then ∂x', 'fixed', 15)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ a, b }) => a * b,
  reveal: ({ a, b }) => [truthText([0, -3.1], `${a} · ${b} = ${a * b} either way`, 20)],
  hints: ({ a, b }) => [
    [ring([-3.2, 0.25], 1.0)],
    [nudge([-3.6, -0.45], [-1.7, -2.25], 'now ∂y')],
    [note([-4.1, -1.0], `${pw('y', b)} → ${b}${pw('y', b - 1)}`, 16)],
    [note([4.1, -1.0], `${pw('x', a)} → ${a}${pw('x', a - 1)}`, 16), note([0, -1.3], `${a} × ? `, 16)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === a + b && a + b !== a * b, hint: () => [note([0, -1.3], 'multiply, not add', 16)] },
    { test: (p, { a, b }) => p === a && a !== a * b, hint: ({ b }) => [note([-4.1, -1.0], `∂y brings down ${b}`, 16)] },
    { test: (p, { a, b }) => p === b && b !== a * b, hint: ({ a }) => [note([4.1, -1.0], `∂x brings down ${a}`, 16)] },
  ],
});

/** Four linear fields: only one can be the slope field of a height map. */
type Lin4 = readonly [number, number, number, number]; // (a, b) = (p x + q y, r x + s y)
const GRAD_F: Lin4[] = [[1, 0, 0, 1], [0, 1, 1, 0], [1, 1, 1, -1], [1, 0, 0, -1], [2, 1, 1, 0], [0, -1, -1, 0]];
const CURL_F: Lin4[] = [[0, -1, 1, 0], [0, 1, 0, 0], [0, 0, 1, 0], [1, -1, 1, 1], [0, 1, -1, 0], [1, 1, 0, 1], [0, 2, 1, 0]];
const fieldStr = (F: Lin4) => `(${linStr(F[0], F[1])}, ${linStr(F[2], F[3])})`;
const fieldPic = (F: Lin4): El2[] => [
  { k: 'grid', step: 1, role: 'fixed' },
  { k: 'field', f: (p) => [F[0] * p[0] + F[1] * p[1], F[2] * p[0] + F[3] * p[1]], step: 0.5, role: 'given' },
];
const mpField = defineProbe<{ opts: Lin4[]; answer: number }, number>({
  id: 'calculus.mixed-partials/gradient-field', concept: 'calculus.mixed-partials', pattern: 'pick-picture', prompt: 'Which field is the slope of a height?', difficulty: 3,
  generate: (r) => {
    const good = r.pick(GRAD_F), bad = r.shuffle([...CURL_F]).slice(0, 3);
    const { options, answer } = shuffled<Lin4>(r, good, bad);
    return { opts: options, answer };
  },
  scene: ({ opts }) => scene2([-4.6, -3.0, 4.6, 3.0],
    txt([0, 2.45], '(a, b) = ∇h only if', 'given', 18),
    txt([0, 1.75], '∂a/∂y = ∂b/∂x', 'accent', 24),
    ...opts.flatMap((F, k) => [txt([-2.2, 0.7 - k * 0.85], `${LET[k]}:`, 'fixed', 18), txt([-0.4, 0.7 - k * 0.85], fieldStr(F), 'given', 20)])),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((F) => optScene(fieldPic(F))) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => [truthText([2.9, 0.7 - answer * 0.85], `${n(opts[answer]![1])} = ${n(opts[answer]![2])}`, 18)],
  hints: ({ opts, answer }) => {
    const wrong = [0, 1, 2, 3].filter((k) => k !== answer);
    const qr = (k: number) => note([2.9, 0.7 - k * 0.85], `${n(opts[k]![1])} ≠ ${n(opts[k]![2])}`, 16);
    return [
      [ring([0, 1.75], 1.5)],
      [note([0, -2.75], '∂a/∂y: y-coefficient of a', 14)],
      [qr(wrong[0]!)],
      [qr(wrong[0]!), qr(wrong[1]!)],
    ];
  },
  misconceptions: optMis(4, ({ opts }, k) => [note([2.9, 0.7 - k * 0.85], `${n(opts[k]![1])} ≠ ${n(opts[k]![2])}`, 16), note([0, -2.75], 'swirls: no height', 14)]),
});

// ═════════════ calculus.continuity ═════════════
const CT_N = 21;
/** f(0) = ±1 and f can only be ±1: sketch it on [0, 1]. */
const ctSketch = defineProbe<{ s0: 1 | -1 }, number[]>({
  id: 'calculus.continuity/only-plus-minus', concept: 'calculus.continuity', pattern: 'sketch-curve', prompt: 'Sketch f: continuous, values ±1 only.', difficulty: 2,
  generate: (r) => ({ s0: r.sign() }),
  scene: ({ s0 }) => scene2([-0.32, -1.75, 1.2, 1.75],
    seg([0, 0], [1.08, 0], 'fixed', 1.6), seg([0, -1.5], [0, 1.5], 'fixed', 1.6), txt([1.13, -0.12], 't', 'fixed', 14),
    seg([0, 1], [1, 1], 'fixed', 1, true), seg([0, -1], [1, -1], 'fixed', 1, true),
    txt([-0.15, 1], '+1', 'fixed', 13), txt([-0.15, -1], '−1', 'fixed', 13), txt([1, -0.2], '1', 'fixed', 12),
    pt([0, s0], 'accent', 'f(0)', 7)),
  widget: () => ({ k: 'sketch', from: 0, to: 1, samples: CT_N, yMin: -1.4, yMax: 1.4 }),
  truth: ({ s0 }) => lin(0, 1, CT_N).map(() => s0),
  reveal: ({ s0 }) => [seg([0, s0], [1, s0], 'truth', 3.5), truthText([0.5, s0 * 0.55], `f = ${s0 > 0 ? '+1' : '−1'} always`, 16)],
  hints: ({ s0 }) => [
    [ring([0, s0], 0.12)],
    [note([0.5, -s0 * 0.45], 'no jumps allowed', 15)],
    [...shade(box(0, s0 - 0.2, 1, s0 + 0.2), 'hint')],
    [seg([0, s0], [0.3, s0], 'hint', 3), note([0.62, 0.0], 'to reach ∓1 …', 14)],
  ],
  misconceptions: [{
    test: (p, { s0 }) => p.some((y) => y * s0 < -0.5),
    hint: ({ s0 }) => [seg([0.5, s0], [0.5, -s0], 'hint', 2, true), note([0.72, 0], 'must pass 0', 15)],
  }],
});

/** Four graphs; one can be drawn without lifting the pen. */
type CtKind = 'smooth' | 'kink' | 'jump' | 'hole' | 'pole';
const ctBase = (c: number, a: number) => (x: number) => a * Math.sin(1.3 * x + c) * 0.9;
function ctPic(kind: CtKind, c: number, a: number, x0: number): El2[] {
  const g = ctBase(c, a), ax: El2[] = axes(-2.1, 2.1, -1.6, 1.6);
  switch (kind) {
    case 'smooth': return [...ax, crv(g, -2, 2, 'given', 3)];
    case 'kink': return [...ax, crv((x) => 0.95 * Math.sign(a) * (1 - 0.8 * Math.abs(x - x0)), -2, 2, 'given', 3)];
    case 'jump': return [...ax, crv(g, -2, x0, 'given', 3), crv((x) => g(x) - Math.sign(a) * 0.9, x0, 2, 'given', 3), circ([x0, g(x0)], 0.07, 'given'), pt([x0, g(x0) - Math.sign(a) * 0.9], 'given', undefined, 5)];
    case 'hole': return [...ax, crv(g, -2, 2, 'given', 3), { k: 'circle', c: [x0, g(x0)], r: 0.08, role: 'given', fill: true }, circ([x0, g(x0)], 0.08, 'given'), pt([x0, g(x0) + 0.8 * (g(x0) > 0 ? -1 : 1)], 'given', undefined, 5)];
    case 'pole': return [...ax, crv(clampF((x) => 0.3 / (x - x0), -1.6, 1.6), -2, x0 - 0.02, 'given', 3), crv(clampF((x) => 0.3 / (x - x0), -1.6, 1.6), x0 + 0.02, 2, 'given', 3), seg([x0, -1.6], [x0, 1.6], 'fixed', 1, true)];
  }
}
const ctBreak = (kind: CtKind, c: number, a: number, x0: number): V2 => kind === 'pole' ? [x0, 0] : [x0, ctBase(c, a)(x0) - (kind === 'jump' ? Math.sign(a) * 0.45 : 0)];
const ctPick = defineProbe<{ kinds: CtKind[]; cs: number[]; as: number[]; x0s: number[]; answer: number }, number>({
  id: 'calculus.continuity/pick-graph', concept: 'calculus.continuity', pattern: 'pick-picture', prompt: 'Which graph is continuous?', difficulty: 1,
  generate: (r) => {
    const good: CtKind = r.pick(['smooth', 'kink'] as const);
    const { options, answer } = shuffled<CtKind>(r, good, r.shuffle(['jump', 'hole', 'pole'] as CtKind[]));
    return { kinds: options, cs: options.map(() => r.uniform(-1.5, 1.5)), as: options.map(() => r.sign() * r.uniform(0.9, 1.3)), x0s: options.map(() => r.pick([-0.8, -0.4, 0.4, 0.8])), answer };
  },
  scene: ({ kinds, cs, as, x0s }) => scene2(SHEET_VIEW, ...sheet(kinds.map((k, j) => ctPic(k, cs[j]!, as[j]!, x0s[j]!)))),
  widget: ({ kinds, cs, as, x0s }) => ({ k: 'choice', options: kinds.map((k, j) => optScene(ctPic(k, cs[j]!, as[j]!, x0s[j]!))) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [{ k: 'polyline', pts: box(SHEET[answer]![0] - 2.25, SHEET[answer]![1] - 1.75, SHEET[answer]![0] + 2.25, SHEET[answer]![1] + 1.75), closed: true, role: 'truth', width: 4 }, truthText([SHEET[answer]![0] + 1.2, SHEET[answer]![1] + 1.4], 'one stroke', 16)],
  hints: ({ kinds, cs, as, x0s, answer }) => {
    const wrong = [0, 1, 2, 3].filter((k) => k !== answer);
    const at = (k: number) => addV(SHEET[k]!, ctBreak(kinds[k]!, cs[k]!, as[k]!, x0s[k]!));
    return [
      [ring(at(wrong[0]!), 0.5)],
      [note([-2.45, 0], 'pen never lifts', 15)],
      [...strike(wrong[0]!)],
      [ring(at(wrong[1]!), 0.5), ring(at(wrong[2]!), 0.5)],
    ];
  },
  misconceptions: optMis(4, ({ kinds, cs, as, x0s }, k) => [ring(addV(SHEET[k]!, ctBreak(kinds[k]!, cs[k]!, as[k]!, x0s[k]!)), 0.5), note([2.45, 0], kinds[k] === 'pole' ? 'it blows up' : 'pen lifts here', 16)]),
});

/** Values of a continuous f at 0 … 6: where must it cross zero? */
const ctIvt = defineProbe<{ ys: number[]; c: number }, [number, number]>({
  id: 'calculus.continuity/must-cross', concept: 'calculus.continuity', pattern: 'mark-interval', prompt: 'Between which marks must f hit 0?', difficulty: 2,
  generate: (r) => {
    const c = r.int(0, 5), sg = r.sign();
    const ys = Array.from({ length: 7 }, (_, k) => (k === 0 ? -2 : k === 6 ? 3 : (k <= c ? -1 : 1) * r.pick([0.5, 1, 1.5, 2, 2.5]))).map((y) => y * sg);
    return { ys, c };
  },
  scene: ({ ys }) => scene2([-0.8, -4.0, 6.8, 4.1],
    { k: 'numberline', from: 0, to: 6, step: 1, role: 'fixed' },
    ...ys.flatMap((y, k): El2[] => [seg([k, 0], [k, y], 'fixed', 1.2, true), pt([k, y], 'given', undefined, 7)]),
    txt([0.5, ys[0]! + (ys[0]! > 0 ? 0.4 : -0.4)], `f(0) = ${n(ys[0]!)}`, 'given', 14), txt([5.6, ys[6]! + (ys[6]! > 0 ? 0.4 : -0.4)], `f(6) = ${n(ys[6]!)}`, 'given', 14),
    txt([3, 3.75], 'f continuous', 'accent', 18)),
  widget: () => ({ k: 'interval', min: 0, max: 6, step: 1 }),
  truth: ({ c }) => [c, c + 1],
  reveal: ({ ys, c }) => [{ k: 'interval', a: c, b: c + 1, y: 0, role: 'truth' }, prm((s) => [c + s, ys[c]! + (ys[c + 1]! - ys[c]!) * (3 * s * s - 2 * s * s * s)], 0, 1, 'truth', 3), truthPoint([c + ys[c]! / (ys[c]! - ys[c + 1]!), 0], 'f = 0')],
  hints: ({ ys, c }) => [
    [ring([0, ys[0]!], 0.4), ring([6, ys[6]!], 0.4)],
    [note([3, -3.6], 'sign must flip', 16)],
    [bracket(Math.max(0, c - 1), Math.min(6, c + 2), -0.7)],
    ys.map((y, k) => note([k + 0.3, y + (y > 0 ? 0.35 : -0.35)], y > 0 ? '+' : '−', 18)),
  ],
  misconceptions: [
    { test: (p, { c }) => p[0] <= c && p[1] >= c + 1 && p[1] - p[0] > 1, hint: () => [note([3, -3.6], 'one gap only', 15)] },
  ],
});

// ═════════════ calculus.sin-cos-series ═════════════
const SC_N = 31;
const tsum = (fn: 'sin' | 'cos', N: number) => (t: number) => { let s = 0; for (let j = 0; j < N; j++) { const k = 2 * j + (fn === 'sin' ? 1 : 0); s += ((j % 2 ? -1 : 1) * t ** k) / fact(k); } return s; };
const tsumStr = (fn: 'sin' | 'cos', N: number) => Array.from({ length: N }, (_, j) => { const k = 2 * j + (fn === 'sin' ? 1 : 0); const body = k === 0 ? '1' : k === 1 ? 'θ' : `θ${sup(k)}/${k}!`; return j === 0 ? body : `${j % 2 ? '−' : '+'} ${body}`; }).join(' ');
/** Sketch the 2- or 3-term partial sum against the true wave. */
const scSketch = defineProbe<{ fn: 'sin' | 'cos'; N: number; L: number; lo: number; hi: number }, number[]>({
  id: 'calculus.sin-cos-series/partial-sum', concept: 'calculus.sin-cos-series', pattern: 'sketch-curve', prompt: 'Sketch the partial sum shown.', difficulty: 3,
  generate: (r) => {
    const fn = r.pick(['sin', 'cos'] as const), N = r.pick([2, 3]), L = N === 2 ? 3.4 : 4;
    const ys = lin(0, L, 60).map(tsum(fn, N));
    return { fn, N, L, lo: Math.floor(Math.min(-1.2, ...ys) * 2) / 2 - 0.3, hi: Math.ceil(Math.max(1.2, ...ys) * 2) / 2 + 0.3 };
  },
  scene: ({ fn, N, L, lo, hi }) => scene2([-0.7, lo - 0.3, L + 0.7, hi + 0.9],
    ...axes(-0.1, L + 0.3, lo, hi), ...xticks([1, 2, 3, ...(L >= 4 ? [4] : [])].filter((x) => x <= L), 0), ...yticks([-1, 1], 0),
    crv(fn === 'sin' ? Math.sin : Math.cos, 0, L, 'fixed', 2, true), txt([L - 0.35, (fn === 'sin' ? Math.sin(L) : Math.cos(L)) + 0.35], `${fn} θ`, 'fixed', 14),
    txt([L / 2, hi + 0.5], tsumStr(fn, N), 'accent', 20)),
  widget: ({ L, lo, hi }) => ({ k: 'sketch', from: 0, to: L, samples: SC_N, yMin: lo, yMax: hi }),
  truth: ({ fn, N, L }) => lin(0, L, SC_N).map(tsum(fn, N)),
  tolerance: 0.3,
  reveal: ({ fn, N, L }) => [crv(tsum(fn, N), 0, L, 'truth', 3), truthPoint([L, tsum(fn, N)(L)], n(tsum(fn, N)(L), 1))],
  hints: ({ fn, N, L }) => {
    const p = tsum(fn, N), end = p(L), lastSign = (N - 1) % 2 ? -1 : 1;
    return [
      [ring([0, p(0)], 0.3)],
      [note([0.9, p(0.6) + 0.55], `hugs ${fn} early`, 14)],
      [nudge([L - 0.6, Math.max(-0.5, Math.min(0.5, end * 0.3))], [L - 0.6, Math.max(-0.5, Math.min(0.5, end * 0.3)) + lastSign * 1.0], lastSign > 0 ? 'last term: up' : 'last term: down')],
      [crv(p, 0, L * 0.6, 'hint', 3)],
    ];
  },
  misconceptions: [{ test: (s, { fn, L }) => rmsOf(s, lin(0, L, SC_N).map(fn === 'sin' ? Math.sin : Math.cos)) < 0.3, hint: () => [note([1.4, -0.6], 'a polynomial escapes', 15)] }],
});

/** How many terms of the series until it is within 0.01? */
const SC_TH: readonly [number, string][] = [[1, '1'], [PI / 2, 'π/2'], [2, '2'], [3, '3'], [PI, 'π']];
const scTermsNeeded = (fn: 'sin' | 'cos', th: number) => { const t = fn === 'sin' ? Math.sin(th) : Math.cos(th); for (let N = 1; N < 12; N++) if (Math.abs(tsum(fn, N)(th) - t) <= 0.01) return N; return 12; };
const scTerms = defineProbe<{ fn: 'sin' | 'cos'; th: number; lab: string }, number>({
  id: 'calculus.sin-cos-series/terms-needed', concept: 'calculus.sin-cos-series', pattern: 'count', prompt: 'How many terms until within 0.01?', difficulty: 3,
  generate: (r) => { const [th, lab] = r.pick(SC_TH); return { fn: r.pick(['sin', 'cos'] as const), th, lab }; },
  scene: ({ fn, th, lab }) => {
    const target = fn === 'sin' ? Math.sin(th) : Math.cos(th);
    const S = [1, 2, 3].map((N) => tsum(fn, N)(th));
    const lo = Math.min(-1.3, ...S) - 0.4, hi = Math.max(1.3, ...S) + 0.9;
    return scene2([-0.9, lo - 1.0, 8.8, hi + 0.2],
      seg([0.4, lo - 0.1], [8.4, lo - 0.1], 'fixed', 1.4), ...xticks([1, 2, 3, 4, 5, 6, 7, 8], lo - 0.1, (x) => String(x), 13, 0.3),
      seg([0.4, 0], [8.4, 0], 'fixed', 1, true), txt([0.1, 0], '0', 'fixed', 12),
      txt([4.4, lo - 0.8], 'terms used', 'fixed', 13),
      seg([0.4, target], [8.4, target], 'accent', 2, true), txt([8.1, target + 0.3], `${fn} ${lab}`, 'accent', 14),
      ...S.map((y, k) => pt([k + 1, y], 'given', undefined, 7)),
      ...S.slice(1).map((y, k) => seg([k + 1, S[k]!], [k + 2, y], 'given', 1.5)),
      txt([4.4, hi - 0.3], `${fn} series at θ = ${lab}`, 'given', 18));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ fn, th }) => scTermsNeeded(fn, th),
  reveal: ({ fn, th }) => { const N = scTermsNeeded(fn, th); return [...Array.from({ length: N }, (_, k) => pt([k + 1, tsum(fn, k + 1)(th)], 'truth', undefined, 6)), truthText([N, tsum(fn, N)(th) - 0.5], `${N} terms`, 16)]; },
  hints: ({ fn, th }) => {
    const target = fn === 'sin' ? Math.sin(th) : Math.cos(th), N = scTermsNeeded(fn, th);
    const tk = (j: number) => { const k = 2 * j + (fn === 'sin' ? 1 : 0); return th ** k / fact(k); };
    return [
      [ring([8, target], 0.4)],
      [note([5.5, target + 0.9], 'error ≈ next term', 15)],
      [note([5.5, target - 0.8], `between ${Math.max(1, N - 2)} and ${N + 2}`, 15)],
      [3, 4].map((j) => note([5.5, target - 1.5 - (j - 3) * 0.55], `term ${j + 1} ≈ ${n(tk(j), 3)}`, 14)),
    ];
  },
  misconceptions: [
    { test: (p, i) => p === scTermsNeeded(i.fn, i.th) - 1, hint: () => [note([5.5, -0.3], 'still off by > 0.01', 15)] },
    { test: (p) => p <= 3, hint: () => [note([5.5, -0.3], 'dots still swing', 15)] },
  ],
});

/** Odd powers make an odd graph: point-symmetric through the origin. */
type ScFam = 'sin' | 'cos' | 'exp' | 'log';
const scPoly = (fam: ScFam, N: number) => (t: number) => {
  let s = 0;
  for (let j = 0; j < N; j++) {
    if (fam === 'sin' || fam === 'cos') { const k = 2 * j + (fam === 'sin' ? 1 : 0); s += ((j % 2 ? -1 : 1) * t ** k) / fact(k); }
    else if (fam === 'exp') s += t ** j / fact(j);
    else s += ((j % 2 ? -1 : 1) * t ** (j + 1)) / (j + 1);
  }
  return s;
};
const scOddPic = (fam: ScFam, N: number): El2[] => [...axes(-2.1, 2.1, -1.6, 1.6), crv(clampF(scPoly(fam, N), -1.7, 1.7), -2, 2, 'given', 3), pt([0, 0], 'fixed', undefined, 3)];
const scOdd = defineProbe<{ fams: ScFam[]; Ns: number[]; answer: number }, number>({
  id: 'calculus.sin-cos-series/odd-powers', concept: 'calculus.sin-cos-series', pattern: 'pick-picture', prompt: 'Which graph uses only odd powers?', difficulty: 2,
  generate: (r) => {
    const { options, answer } = shuffled<ScFam>(r, 'sin', ['cos', 'exp', 'log']);
    return { fams: options, Ns: options.map((f) => (f === 'exp' || f === 'log' ? r.pick([3, 4]) : r.pick([2, 3]))), answer };
  },
  scene: () => scene2([-4.2, -2.1, 4.2, 2.3],
    ...axes(-4, 4, -1.5, 1.5), crv(Math.sin, -4, 4, 'given', 2.5), txt([0, 1.9], 'sin θ = θ − θ³/3! + …', 'accent', 22),
    pt([1.2, Math.sin(1.2)], 'given', undefined, 6), pt([-1.2, -Math.sin(1.2)], 'given', undefined, 6)),
  widget: ({ fams, Ns }) => ({ k: 'choice', options: fams.map((f, k) => optScene(scOddPic(f, Ns[k]!))) }),
  truth: ({ answer }) => answer,
  reveal: () => [seg([1.2, Math.sin(1.2)], [-1.2, -Math.sin(1.2)], 'truth', 2.5, true), truthText([2.8, -1.2], 'f(−θ) = −f(θ)', 18)],
  hints: () => [
    [ring([0, 0], 0.35)],
    [note([2.6, -1.25], '(−θ)³ = −θ³', 16)],
    [nudge([1.2, Math.sin(1.2)], [-1.15, -Math.sin(1.2) + 0.05], 'spin 180°')],
    [note([-2.6, 1.25], 'even powers: mirror', 14), note([-2.6, -1.25], 'odd: spin about 0', 14)],
  ],
  misconceptions: optMis(4, ({ fams }, k) => [note([0, -1.85], fams[k] === 'cos' ? 'mirror shape: even' : 'no symmetry: mixed', 16)]),
});

// ═════════════ calculus.matrix-exp-derivative ═════════════
interface MeA { A: number[][]; lab: string }
const ME_AS: MeA[] = [
  { A: [[0, -1], [1, 0]], lab: 'turn ↺' },
  { A: [[0, 1], [-1, 0]], lab: 'turn ↻' },
  { A: [[1, 0], [0, -1]], lab: 'stretch' },
  { A: [[0.5, 0], [0, 0.5]], lab: 'grow' },
];
interface MeI { a: number; p0: V2; th: number; w: number }
const meQ = ({ a, p0, th }: MeI): V2 => mv(expm2(ME_AS[a]!.A, th), p0);
const meV = (i: MeI): V2 => sc(mv(ME_AS[i.a]!.A, meQ(i)), i.w);
function meGen(r: Rng): MeI {
  for (;;) {
    const a = r.int(0, 3);
    const p0: V2 = a < 2 ? [r.pick([1.5, 2]), 0] : a === 2 ? [r.pick([0.6, 0.8]), r.pick([1.6, 2])] : [r.pick([1, -1]), r.pick([0.6, -0.6])];
    const th = a < 2 ? r.pick([PI / 6, PI / 3, PI / 2, (2 * PI) / 3]) : r.pick([0.4, 0.7]);
    const w = r.pick([1, 2, -1, 0.5]);
    const i = { a, p0, th, w }, q = meQ(i), v = meV(i);
    if (Math.hypot(...v) > 0.6 && Math.hypot(...v) < 3.3 && Math.abs(q[0] + v[0]) < 3.8 && Math.abs(q[1] + v[1]) < 3.8) return i;
  }
}
const mePath = (i: MeI, role: Role = 'fixed'): El2 => prm((s) => mv(expm2(ME_AS[i.a]!.A, s), i.p0), Math.min(0, i.th) - 0.3, Math.max(0, i.th) + 0.6, role, 2, true);
const meBase = (i: MeI): El2[] => [
  GRID, mePath(i), pt(i.p0, 'fixed', 'p', 5), pt(meQ(i), 'accent', 'e^(Aθ)p', 7),
  txt([-3.3, 3.55], 'A =', 'given', 16), { k: 'matrix', at: [-2.9, 3.85], rows: ME_AS[i.a]!.A, cell: 22 },
  txt([-3.1, 2.4], ME_AS[i.a]!.lab, 'fixed', 13),
];
/** The point rides e^(Aθ(t))p with speed θ̇: draw its velocity. */
const meVel = defineProbe<MeI, V2>({
  id: 'calculus.matrix-exp-derivative/velocity-arrow', concept: 'calculus.matrix-exp-derivative', pattern: 'place-vector', prompt: 'Draw the point’s velocity arrow.', difficulty: 3,
  generate: meGen,
  scene: (i) => scene2([-4, -4, 4, 4], ...meBase(i), txt([2.6, 3.5], `θ̇ = ${n(i.w)}`, 'accent', 22)),
  widget: (i) => { const q = meQ(i); return { k: 'vector', from: q, start: addV(q, sc(unit(perp(meV(i))), 0.9)), snap: 0.1 }; },
  truth: (i) => addV(meQ(i), meV(i)),
  tolerance: 0.3,
  reveal: (i) => [truthArrow(meQ(i), addV(meQ(i), meV(i)), 'θ̇ A q'), mePath(i, 'truth')],
  hints: (i) => {
    const q = meQ(i), Aq = mv(ME_AS[i.a]!.A, q), d = unit(Aq);
    return [
      [ring(q, 0.4)],
      [hseg(subV(q, sc(d, 2)), addV(q, sc(d, 2))), note(addV(q, sc(perp(d), 0.6)), 'along the path', 14)],
      [note([2.4, -3.4], `|v| = ${n(Math.abs(i.w))} × |Aq|`, 15)],
      [arr(q, addV(q, Aq), 'hint', 2.5, 'Aq'), note([2.4, -2.8], `then × ${n(i.w)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(subV(p, meQ(i)), sc(mv(ME_AS[i.a]!.A, i.p0), i.w)) < 0.3 && dist2(i.p0, meQ(i)) > 0.4, hint: (i) => [ring(i.p0, 0.3), note([2.4, -3.4], 'use current point', 14)] },
    { test: (p, i) => i.w !== 1 && dist2(subV(p, meQ(i)), mv(ME_AS[i.a]!.A, meQ(i))) < 0.3, hint: (i) => [note([2.4, -3.4], `don’t forget θ̇ = ${n(i.w)}`, 14)] },
    { test: (p, i) => dist2(subV(p, meQ(i)), sc(meV(i), -1)) < 0.3, hint: (i) => [note([2.4, -3.4], i.w < 0 ? 'θ̇ < 0: backwards' : 'θ̇ > 0: forwards', 14)] },
  ],
});

/** A e^(Aθ)p versus e^(Aθ)A p: which picture shows both? */
type MeOpt = 'same' | 'start' | 'flip' | 'quarter';
const meCommutePic = (i: MeI, kind: MeOpt, s = 1): El2[] => {
  const q = meQ(i), v = mv(ME_AS[i.a]!.A, q);
  const w: V2 = kind === 'same' ? v : kind === 'start' ? mv(ME_AS[i.a]!.A, i.p0) : kind === 'flip' ? sc(v, -1) : perp(v);
  return [GRID, mePath(i), pt(q, 'given', undefined, 6), arr(q, addV(q, v), 'given', 4), arr(q, addV(q, w), 'accent', 2.5)].map((e) => place(e, [0, 0], s));
};
const meCommute = defineProbe<MeI & { opts: MeOpt[]; answer: number }, number>({
  id: 'calculus.matrix-exp-derivative/order-free', concept: 'calculus.matrix-exp-derivative', pattern: 'pick-picture', prompt: 'Which picture shows both velocity formulas?', difficulty: 3,
  generate: (r) => {
    let i = meGen(r); while (dist2(i.p0, meQ(i)) < 0.6 || i.a === 3) i = meGen(r);
    const { options, answer } = shuffled<MeOpt>(r, 'same', ['start', 'flip', 'quarter']);
    return { ...i, w: 1, opts: options, answer };
  },
  scene: (i) => scene2([-4, -4, 4, 4], ...meBase(i), txt([2.2, -3.0], 'black: Ae^(Aθ)p', 'given', 15), txt([2.2, -3.55], 'red: e^(Aθ)Ap', 'accent', 15), txt([2.6, 3.5], 'θ̇ = 1', 'given', 18)),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => scene2([-4, -4, 4, 4], ...meCommutePic(i, o))) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthArrow(meQ(i), addV(meQ(i), mv(ME_AS[i.a]!.A, meQ(i))), 'same arrow')],
  hints: (i) => {
    const Ap = mv(ME_AS[i.a]!.A, i.p0);
    return [
      [ring(meQ(i), 0.4)],
      [note([0, -2.3], 'A commutes with e^(Aθ)', 14)],
      [arr(i.p0, addV(i.p0, Ap), 'hint', 2.5, 'Ap')],
      [note([0, -1.7], 'carry Ap along', 14), prm((s) => mv(expm2(ME_AS[i.a]!.A, s * i.th), addV(i.p0, Ap)), 0, 1, 'hint', 2, true)],
    ];
  },
  misconceptions: optMis(4, (i, k) => [note([0, -2.3], i.opts[k] === 'start' ? 'Ap rides along' : 'same arrow: commute', 15)]),
});

/** θ̇ changes by a factor: where does the velocity arrow go? */
const meScale = defineProbe<MeI & { k: number }, V2>({
  id: 'calculus.matrix-exp-derivative/rate-scale', concept: 'calculus.matrix-exp-derivative', pattern: 'place-vector', prompt: 'θ̇ changes: drag the new velocity.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = meGen(r), k = r.pick([2, 3, 0.5, -1]), v = meV({ ...i, w: 1 }), q = meQ(i);
      if (Math.hypot(...v) * Math.abs(k) < 3.4 && Math.hypot(...v) > 0.5 && Math.abs(q[0] + k * v[0]) < 3.8 && Math.abs(q[1] + k * v[1]) < 3.8) return { ...i, w: 1, k };
    }
  },
  scene: (i) => { const q = meQ(i), v = meV(i); return scene2([-4, -4, 4, 4], ...meBase(i), arr(q, addV(q, v), 'given', 3, 'θ̇ = 1'), txt([2.4, 3.5], `now θ̇ = ${n(i.k)}`, 'accent', 20)); },
  widget: (i) => { const q = meQ(i), v = meV(i); return { k: 'vector', from: q, start: addV(q, v), snap: 0.1 }; },
  truth: (i) => addV(meQ(i), sc(meV(i), i.k)),
  tolerance: 0.25,
  reveal: (i) => [truthArrow(meQ(i), addV(meQ(i), sc(meV(i), i.k)), `${n(i.k)} × v`)],
  hints: (i) => {
    const q = meQ(i), v = meV(i), d = unit(v);
    return [
      [ring(addV(q, v), 0.35)],
      [note([2.4, -3.4], i.k < 0 ? 'direction flips' : 'same direction', 15)],
      [hseg(subV(q, sc(d, 3.2)), addV(q, sc(d, 3.2)))],
      [...[1, 2, 3].map((m) => mark(addV(q, sc(v, m * Math.sign(i.k)))))],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(i.k) !== 1 && dist2(p, addV(meQ(i), sc(meV(i), i.k * Math.abs(i.k)))) < 0.25, hint: () => [note([2.4, -3.4], 'linear in θ̇', 14)] },
    { test: (p, i) => dist2(p, addV(meQ(i), meV(i))) < 0.25, hint: (i) => [note([2.4, -3.4], `θ̇ is now ${n(i.k)}`, 15)] },
  ],
});

// ═════════════ calculus.path-chain-rule ═════════════
/** f = ax + by; x and y move at given rates: how fast does f change? */
const pcLinear = defineProbe<{ a: number; b: number; u: number; w: number }, number>({
  id: 'calculus.path-chain-rule/two-rates', concept: 'calculus.path-chain-rule', pattern: 'set-value', prompt: 'How fast is f changing?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.sign() * r.int(1, 4), b = r.sign() * r.int(1, 4), u = r.sign() * r.int(1, 2), w = r.sign() * r.int(1, 2);
      if (a * u + b * w !== 0) return { a, b, u, w };
    }
  },
  scene: ({ a, b, u, w }) => {
    const g = unit([a, b]), t = perp(g), m = Math.hypot(a, b);
    return scene2([-4.2, -3.2, 4.2, 3.2], GRID,
      ...[-6, -4, -2, 2, 4, 6].map((c) => prm((s) => addV(sc(g, c / m), sc(t, s)), -7, 7, 'fixed', 1.2, true)),
      prm((s) => sc(t, s), -7, 7, 'fixed', 1.8), pt([0, 0], 'given', undefined, 7),
      arr([0, 0], [u, w], 'accent', 3.5, `(ẋ, ẏ) = (${n(u)}, ${n(w)})`),
      txt([0, 2.75], `f = ${linStr(a, b)}`, 'given', 24));
  },
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b, u, w }) => a * u + b * w,
  reveal: ({ a, b, u, w }) => [truthText([0, -2.7], `${n(a)}·${n(u)} + ${n(b)}·${n(w)} = ${n(a * u + b * w)}`, 22)],
  hints: ({ a, b, u, w }) => [
    [ring([u, w], 0.45)],
    [note([0, -2.0], 'ḟ = f_x·ẋ + f_y·ẏ', 18)],
    [note([0, -2.65], `f_x = ${n(a)}, f_y = ${n(b)}`, 16)],
    [arr([0, 0], [u, 0], 'hint', 3, `${n(a)}·${n(u)}`), arr([u, 0], [u, w], 'hint', 3, `${n(b)}·${n(w)}`)],
  ],
  misconceptions: [
    { test: (p, { a, b, u, w }) => p === a * u - b * w && b * w !== 0, hint: () => [note([0, -2.65], 'add both parts', 16)] },
    { test: (p, { a, b, u, w }) => p === a + b && a + b !== a * u + b * w, hint: () => [note([0, -2.65], 'times each speed', 16)] },
    { test: (p, { a, b, u, w }) => (p === a * u || p === b * w) && p !== a * u + b * w, hint: () => [note([0, -2.65], 'both inputs move', 16)] },
  ],
});

/** A walker on a contour map: height rate from the two slopes. */
const pcWalker = defineProbe<{ x0: number; y0: number; vx: number; vy: number }, number>({
  id: 'calculus.path-chain-rule/walker', concept: 'calculus.path-chain-rule', pattern: 'set-value', prompt: 'How fast is her height changing?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const x0 = r.pick([-2, -1, 1, 2]), y0 = r.pick([-1, 1]), vx = r.pick([-2, -1, 1, 2]), vy = r.pick([-1, 0, 1]);
      if (x0 * vx + 2 * y0 * vy !== 0) return { x0, y0, vx, vy };
    }
  },
  scene: ({ x0, y0, vx, vy }) => scene2([-4.2, -3.2, 4.2, 3.2], GRID,
    ...[0.5, 1.5, 3, 4.5, 6].map((h) => prm((s) => [Math.sqrt(2 * h) * Math.cos(s), Math.sqrt(h) * Math.sin(s)], 0, 2 * PI, 'fixed', 1.3, true)),
    txt([0, 2.8], 'h = x²/2 + y²', 'given', 20),
    pt([x0, y0], 'given', undefined, 8), arr([x0, y0], [x0 + vx, y0 + vy], 'accent', 3.5, 'v'),
    txt([-2.9, -2.4], `∂h/∂x = ${n(x0)}`, 'given', 16), txt([-2.9, -2.9], `∂h/∂y = ${n(2 * y0)}`, 'given', 16)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, display: 'slider', start: 0 }),
  truth: ({ x0, y0, vx, vy }) => x0 * vx + 2 * y0 * vy,
  reveal: ({ x0, y0, vx, vy }) => [truthText([2, -2.65], `${n(x0)}·${n(vx)} + ${n(2 * y0)}·${n(vy)} = ${n(x0 * vx + 2 * y0 * vy)}`, 20)],
  hints: ({ x0, y0, vx, vy }) => [
    [ring([x0, y0], 0.4)],
    [note([2, -2.1], 'slope × speed, twice', 15)],
    [arr([x0, y0], [x0 + vx, y0], 'hint', 3, `ẋ = ${n(vx)}`), arr([x0 + vx, y0], [x0 + vx, y0 + vy], 'hint', 3, `ẏ = ${n(vy)}`)],
    [note([2, -2.65], `${n(x0)}·${n(vx)} + …`, 16)],
  ],
  misconceptions: [
    { test: (p, { x0, y0, vx, vy }) => p === x0 + 2 * y0 && p !== x0 * vx + 2 * y0 * vy, hint: () => [note([2, -2.65], 'multiply by speeds', 15)] },
    { test: (p, { x0, y0, vx, vy }) => p === -(x0 * vx + 2 * y0 * vy), hint: () => [note([2, -2.65], 'uphill or downhill?', 15)] },
  ],
});

/** Two joints of an arm each push the tip; add their velocities. */
interface PcArm { t1: number; t2: number; w1: number; w2: number }
const PC_L1 = 2, PC_L2 = 1.5;
const pcPts = ({ t1, t2 }: PcArm): [V2, V2, V2] => { const e: V2 = [PC_L1 * Math.cos(t1), PC_L1 * Math.sin(t1)]; return [[0, 0], e, addV(e, [PC_L2 * Math.cos(t1 + t2), PC_L2 * Math.sin(t1 + t2)])]; };
const pcVs = (i: PcArm): [V2, V2] => { const [, e, tip] = pcPts(i); return [sc(perp(tip), i.w1), sc(perp(subV(tip, e)), i.w2)]; };
const pcAdd = defineProbe<PcArm, V2>({
  id: 'calculus.path-chain-rule/add-velocities', concept: 'calculus.path-chain-rule', pattern: 'place-vector', prompt: 'Both joints turn: draw the tip velocity.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { t1: r.pick([20, 35, 50, 70]) * DEG, t2: r.pick([-70, -45, 45, 70, 90]) * DEG, w1: r.pick([-0.5, 0.5, 1]), w2: r.pick([-1, 1, 1.5]) };
      const tip = pcPts(i)[2], [v1, v2] = pcVs(i), s = addV(v1, v2);
      const end = addV(tip, s), pts = [addV(tip, v1), addV(tip, v2), end];
      if (Math.hypot(...s) > 0.6 && Math.hypot(...v1) > 0.5 && pts.every((p) => p[0] > -3.1 && p[0] < 5.2 && p[1] > -0.8 && p[1] < 5.4)) return i;
    }
  },
  scene: (i) => {
    const [b, e, tip] = pcPts(i), [v1, v2] = pcVs(i);
    return scene2([-3.4, -1.0, 5.4, 5.6], GRID,
      { k: 'arm', pts: [b, e, tip], role: 'given' },
      arr(tip, addV(tip, v1), 'x', 3, 'joint 1'), arr(tip, addV(tip, v2), 'y', 3, 'joint 2'),
      txt([-2.0, 5.1], `θ̇₁ = ${n(i.w1)}, θ̇₂ = ${n(i.w2)}`, 'fixed', 14));
  },
  widget: (i) => { const tip = pcPts(i)[2]; return { k: 'vector', from: tip, start: [tip[0] + 0.5, tip[1] - 0.5], snap: 0.1 }; },
  truth: (i) => { const tip = pcPts(i)[2], [v1, v2] = pcVs(i); return addV(tip, addV(v1, v2)); },
  tolerance: 0.3,
  reveal: (i) => { const tip = pcPts(i)[2], [v1, v2] = pcVs(i); return [truthArrow(tip, addV(tip, addV(v1, v2)), 'J θ̇')]; },
  hints: (i) => {
    const tip = pcPts(i)[2], [v1, v2] = pcVs(i);
    return [
      [ring(tip, 0.4)],
      [note([-1.8, 4.5], 'rates add up', 15)],
      [arr(addV(tip, v1), addV(addV(tip, v1), v2), 'hint', 2.5)],
      [arr(addV(tip, v2), addV(addV(tip, v1), v2), 'hint', 2.5), note([-1.8, 4.0], 'tip-to-tail', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const tip = pcPts(i)[2], [v1, v2] = pcVs(i); return dist2(p, addV(tip, subV(v1, v2))) < 0.3 || dist2(p, addV(tip, subV(v2, v1))) < 0.3; }, hint: () => [note([-1.8, 4.5], 'add, don’t subtract', 15)] },
    { test: (p, i) => { const tip = pcPts(i)[2], [v1, v2] = pcVs(i); return dist2(p, addV(tip, v1)) < 0.3 || dist2(p, addV(tip, v2)) < 0.3; }, hint: () => [note([-1.8, 4.5], 'both joints move', 15)] },
  ],
});

// ═════════════ calculus.multiple-integral ═════════════
/** A square plate gets denser to the right: total mass. */
const miPlate = defineProbe<{ a: number; b: number; L: number }, number>({
  id: 'calculus.multiple-integral/plate-mass', concept: 'calculus.multiple-integral', pattern: 'set-value', prompt: 'What is the plate’s total mass?', difficulty: 2,
  generate: (r) => { for (;;) { const a = r.int(0, 2), b = r.int(1, 2), L = r.pick([2, 3]); if (a * L * L + (b * L ** 3) / 2 <= 30) return { a, b, L }; } },
  scene: ({ a, b, L }) => {
    const top = a + b * L, N = 8;
    return scene2([-1.4, -1.6, L + 1.4, L + 1.3], GRID,
      ...Array.from({ length: N }, (_, k) => shade(box((k * L) / N, 0, ((k + 1) * L) / N, L), 'accent', 1 + (5 * (a + (b * (k + 0.5) * L) / N)) / top)).flat(),
      { k: 'polyline', pts: box(0, 0, L, L), closed: true, role: 'given', width: 2 },
      txt([0, -0.45], `ρ = ${a}`, 'given', 15), txt([L, -0.45], `ρ = ${top}`, 'given', 15),
      txt([L / 2, L + 0.65], `ρ = ${a ? `${a} + ` : ''}${b === 1 ? '' : b}x`, 'accent', 22),
      txt([-0.6, L / 2], `${L}`, 'fixed', 16), txt([L / 2, -1.1], `side ${L}`, 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ a, b, L }) => a * L * L + (b * L ** 3) / 2,
  reveal: ({ a, b, L }) => [truthText([L / 2, L / 2], `M = ${n(a * L * L + (b * L ** 3) / 2)}`, 24)],
  hints: ({ a, b, L }) => [
    [ring([L - 0.2, L / 2], 0.5), ring([0.2, L / 2], 0.5)],
    [note([L / 2, L / 2 + 0.4], 'mass = ρ × area', 16)],
    [note([L / 2, L / 2 - 0.3], `${a * L * L} < M < ${(a + b * L) * L * L}`, 16)],
    [seg([L / 2, 0], [L / 2, L], 'hint', 3), note([L / 2, -0.95], `ρ at middle: ${n(a + (b * L) / 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { a, b, L }) => p === (a + b * L) * L * L, hint: () => [note([0.7, 0.4], 'left is lighter', 14)] },
    { test: (p, { a, b, L }) => p === a * L * L + b * L ** 3, hint: () => [note([0.7, 0.4], '∫x dx = x²/2', 14)] },
    { test: (p, { a, b, L }) => p === a * L + (b * L * L) / 2 && L !== 1, hint: ({ L }) => [note([0.7, 0.4], `× height ${L}`, 14)] },
  ],
});

/** Cut a bar with a sweeping plane: sketch the mass on the left of the cut. */
type MiProf = 'flat' | 'up' | 'down' | 'bump';
const MI_RHO: Record<MiProf, (x: number) => number> = { flat: () => 1, up: (x) => 0.25 + x / 2, down: (x) => 2 - x / 2.2, bump: (x) => 0.2 + 1.5 * Math.sin((PI * x) / 4) };
const MI_N = 25;
const miRun = (p: MiProf) => (x: number) => simpson(MI_RHO[p], 0, x, 60);
const miRunning = defineProbe<{ prof: MiProf }, number[]>({
  id: 'calculus.multiple-integral/running-mass', concept: 'calculus.multiple-integral', pattern: 'sketch-curve', prompt: 'Sketch the mass left of the cut.', difficulty: 2,
  generate: (r) => ({ prof: r.pick(['flat', 'up', 'down', 'bump'] as const) }),
  scene: ({ prof }) => {
    const top = Math.max(...lin(0, 4, 20).map(MI_RHO[prof])), M = Math.ceil(miRun(prof)(4)) + 0.5;
    return scene2([-0.9, -2.4, 4.7, M + 0.6],
      ...Array.from({ length: 16 }, (_, k) => shade(box(k / 4, -1.9, (k + 1) / 4, -0.9), 'accent', 1 + (5 * MI_RHO[prof]((k + 0.5) / 4)) / top)).flat(),
      { k: 'polyline', pts: box(0, -1.9, 4, -0.9), closed: true, role: 'given', width: 2 },
      seg([1.4, -2.15], [1.4, -0.65], 'accent', 3), txt([1.4, -2.3], 'cut x', 'accent', 13),
      ...axes(0, 4.3, 0, M), ...xticks([1, 2, 3, 4], 0), ...yticks([1, 2, 3, 4, 5].filter((y) => y < M), 0),
      txt([4.45, 0.15], 'x', 'fixed', 14), txt([0.5, M + 0.25], 'mass', 'fixed', 14), txt([2.0, -0.6], 'darker = denser', 'fixed', 12));
  },
  widget: ({ prof }) => ({ k: 'sketch', from: 0, to: 4, samples: MI_N, yMin: 0, yMax: Math.ceil(miRun(prof)(4)) + 0.5 }),
  truth: ({ prof }) => lin(0, 4, MI_N).map(miRun(prof)),
  reveal: ({ prof }) => [crv(miRun(prof), 0, 4, 'truth', 3), truthPoint([4, miRun(prof)(4)], `M = ${n(miRun(prof)(4), 1)}`)],
  hints: ({ prof }) => {
    const M = miRun(prof);
    return [
      [ring([0, 0], 0.3)],
      [note([2, M(4) + 0.4], 'steep where dark', 14)],
      [mark([4, M(4)], 'whole bar')],
      [crv(M, 0, 1.2, 'hint', 3)],
    ];
  },
  misconceptions: [{ test: (s, { prof }) => prof !== 'flat' && rmsOf(s, lin(0, 4, MI_N).map(MI_RHO[prof])) < rmsOf(s, lin(0, 4, MI_N).map(miRun(prof))), hint: () => [note([2, 0.4], 'running total, not ρ', 14)] }],
});

/** Three density maps on the same disk: which holds the most (or least)? */
type MiDisk = 'rim' | 'flat' | 'core';
const MI_DRHO: Record<MiDisk, (r: number) => number> = { rim: (r) => 1 + r, flat: () => 1.5, core: (r) => 2 - r };
const MI_DMASS: Record<MiDisk, number> = { rim: 2 * PI * (1 / 2 + 1 / 3), flat: 1.5 * PI, core: 2 * PI * (1 - 1 / 3) };
const annulus = (r0: number, r1: number, c: V2 = [0, 0]): V2[] => [
  ...lin(0, 2 * PI, 40).map((t): V2 => [c[0] + r1 * Math.cos(t), c[1] + r1 * Math.sin(t)]),
  ...lin(2 * PI, 0, 40).map((t): V2 => [c[0] + r0 * Math.cos(t), c[1] + r0 * Math.sin(t)]),
];
const diskPic = (kind: MiDisk, c: V2 = [0, 0], R = 1.3): El2[] => [
  ...Array.from({ length: 6 }, (_, k) => shade(annulus((k * R) / 6, ((k + 1) * R) / 6, c), 'accent', 1 + 3 * (MI_DRHO[kind]((k + 0.5) / 6) - 1))).flat(),
  circ(c, R, 'given'),
];
const miDisk = defineProbe<{ kinds: MiDisk[]; most: boolean; answer: number }, number>({
  id: 'calculus.multiple-integral/heaviest-disk', concept: 'calculus.multiple-integral', pattern: 'pick-picture', prompt: 'Which disk answers the question?', difficulty: 3,
  generate: (r) => {
    const most = r() < 0.5, good: MiDisk = most ? 'rim' : 'core';
    const { options, answer } = shuffled<MiDisk>(r, good, (['rim', 'flat', 'core'] as MiDisk[]).filter((k) => k !== good));
    return { kinds: options, most, answer };
  },
  scene: ({ kinds, most }) => scene2([-4.6, -2.3, 4.6, 2.3],
    ...kinds.flatMap((k, j) => [...diskPic(k, [(j - 1) * 3, 0]), txt([(j - 1) * 3 - 1.2, 1.4], LET[j]!, 'fixed', 15)]),
    txt([0, 1.95], `${most ? 'most' : 'least'} mass?`, 'accent', 20), txt([3.4, -1.85], 'ρ: 1 to 2', 'fixed', 13), txt([0, -1.85], 'darker = denser', 'fixed', 13)),
  widget: ({ kinds }) => ({ k: 'choice', options: kinds.map((k) => scene2([-1.6, -1.5, 1.6, 1.5], ...diskPic(k))) }),
  truth: ({ answer }) => answer,
  reveal: ({ kinds }) => kinds.map((k, j) => truthText([(j - 1) * 3, -1.55], `M = ${n(MI_DMASS[k], 2)}`, 15)),
  hints: () => [
    [ring([-3 + 1.1, 0], 0.35), ring([-3 + 0.2, 0], 0.35)],
    [note([0, -2.15], 'outer rings: bigger', 14)],
    [...[-3, 0, 3].map((x) => circ([x, 0], 1.3 * 0.71, 'hint', true))],
    [note([0, 2.25], 'half lies past 0.7', 13)],
  ],
  misconceptions: optMis(3, ({ kinds }, k) => [note([0, -2.15], kinds[k] === 'flat' ? 'average ρ is 1.5?' : kinds[k] === 'core' ? 'dense core: small' : 'dense rim: big', 14)]),
});

// ═════════════ calculus.quadratic-form-gradient ═════════════
const QF_AS: number[][][] = [[[1, 0], [0, 2]], [[2, 0], [0, 1]], [[1, 0.5], [0.5, 2]], [[2, -0.5], [-0.5, 1]], [[2, 0.5], [0.5, 1]], [[1.5, 0], [0, 0.5]]];
const qfLevel = (A: number[][], k: number) => (s: number): V2 => {
  const u: V2 = [Math.cos(s), Math.sin(s)], q = A[0]![0]! * u[0] ** 2 + 2 * A[0]![1]! * u[0] * u[1] + A[1]![1]! * u[1] ** 2, r = Math.sqrt((2 * k) / q);
  return [r * u[0], r * u[1]];
};
const qfBase = (A: number[][], h: number): El2[] => [
  GRID, ...[0.25, 1, 2.25, 4, 6.25, 9].map((k) => prm(qfLevel(A, k), 0, 2 * PI, 'fixed', 1.3, true)), pt([0, 0], 'fixed', undefined, 3),
  txt([-h + 1.4, h - 0.45], 'f = ½xᵀAx', 'given', 18), txt([h - 2.7, h - 0.6], 'A =', 'given', 16), { k: 'matrix', at: [h - 2.3, h - 0.15], rows: A, cell: 22 },
];
const qfRadial = (p: V2, q: V2, d: V2) => { const v = subV(q, p); return Math.hypot(...v) > 0.3 && angleDiff(ang(v), ang(d)) < 10 * DEG; };
/** Level ellipses of ½xᵀAx: draw the gradient at the marked point. */
const qfDraw = defineProbe<{ a: number; p: V2 }, V2>({
  id: 'calculus.quadratic-form-gradient/draw-gradient', concept: 'calculus.quadratic-form-gradient', pattern: 'place-vector', prompt: 'Draw the gradient at the point.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.int(0, QF_AS.length - 1), p = r.pick<V2>([[1, 0], [0, 1], [1, 1], [-1, 1], [1, -1], [-1, 0], [0, -1], [-1, -1], [1.5, 0], [0, 1.5]]);
      const g = mv(QF_AS[a]!, p), tip = addV(p, g);
      if (Math.abs(tip[0]) < 3.6 && Math.abs(tip[1]) < 3.6 && angleDiff(ang(g), ang(p)) > 12 * DEG) return { a, p };
    }
  },
  scene: ({ a, p }) => scene2([-4, -4, 4, 4], ...qfBase(QF_AS[a]!, 4), pt(p, 'accent', 'x', 7)),
  widget: ({ a, p }) => ({ k: 'vector', from: p, start: addV(p, sc(unit(perp(mv(QF_AS[a]!, p))), 0.9)), snap: 0.1 }),
  truth: ({ a, p }) => addV(p, mv(QF_AS[a]!, p)),
  tolerance: 0.3,
  reveal: ({ a, p }) => [truthArrow(p, addV(p, mv(QF_AS[a]!, p)), 'Ax')],
  hints: ({ a, p }) => {
    const A = QF_AS[a]!, g = mv(A, p), t = unit(perp(g));
    return [
      [ring(p, 0.35)],
      [note([0, -3.45], 'uphill, ⟂ the ellipse', 15)],
      [hseg(subV(p, sc(t, 1.6)), addV(p, sc(t, 1.6))), note(addV(p, sc(t, 1.9)), 'level line', 13)],
      [arr(p, addV(p, [g[0], 0]), 'hint', 3, `row 1·x = ${n(g[0])}`)],
    ];
  },
  misconceptions: [
    { test: (q, { a, p }) => dist2(q, subV(p, mv(QF_AS[a]!, p))) < 0.3, hint: () => [note([0, -3.45], 'uphill: away from 0', 15)] },
    { test: (q, { a, p }) => qfRadial(p, q, p) && !qfRadial(p, addV(p, mv(QF_AS[a]!, p)), p), hint: () => [note([0, -3.45], 'Ax, not x', 15)] },
  ],
});

/** Twice (or k times) as far out along the same line: the gradient there. */
const qfFar = defineProbe<{ a: number; p: V2; k: number }, V2>({
  id: 'calculus.quadratic-form-gradient/farther-out', concept: 'calculus.quadratic-form-gradient', pattern: 'place-vector', prompt: 'Draw the gradient at the far point.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.int(0, QF_AS.length - 1), p = r.pick<V2>([[0.5, 0], [0, 0.5], [0.5, 0.5], [-0.5, 0.5], [0.5, -0.5], [-0.5, 0]]), k = r.pick([2, 3, -1, -2]);
      const g = mv(QF_AS[a]!, p), tip = addV(sc(p, k), sc(g, k));
      if (Math.abs(tip[0]) < 4.6 && Math.abs(tip[1]) < 4.6 && Math.abs(k * k * g[0] + k * p[0]) < 9) return { a, p, k };
    }
  },
  scene: ({ a, p, k }) => {
    const A = QF_AS[a]!, g = mv(A, p);
    return scene2([-5, -5, 5, 5], ...qfBase(A, 5), seg(sc(p, -9), sc(p, 9), 'fixed', 1, true),
      pt(p, 'given', 'x', 6), arr(p, addV(p, g), 'given', 3, '∇f'), pt(sc(p, k), 'accent', `${n(k)}x`, 7));
  },
  widget: ({ a, p, k }) => ({ k: 'vector', from: sc(p, k), start: addV(sc(p, k), mv(QF_AS[a]!, p)), snap: 0.1 }),
  truth: ({ a, p, k }) => addV(sc(p, k), sc(mv(QF_AS[a]!, p), k)),
  tolerance: 0.3,
  reveal: ({ a, p, k }) => [truthArrow(sc(p, k), addV(sc(p, k), sc(mv(QF_AS[a]!, p), k)), `${n(k)}·Ax`)],
  hints: ({ a, p, k }) => {
    const g = mv(QF_AS[a]!, p), q = sc(p, k), d = unit(g);
    return [
      [ring(q, 0.4)],
      [note([0, -4.45], k < 0 ? 'other side: flipped' : 'same direction', 15)],
      [hseg(subV(q, sc(d, 4)), addV(q, sc(d, 4)))],
      [...[1, 2, 3].map((m) => mark(addV(q, sc(g, m * Math.sign(k))))), note([0, -3.9], 'A(kx) = k·Ax', 15)],
    ];
  },
  misconceptions: [
    { test: (q, { a, p, k }) => dist2(q, addV(sc(p, k), sc(mv(QF_AS[a]!, p), k * Math.abs(k)))) < 0.3 && Math.abs(k) !== 1, hint: () => [note([0, -4.45], 'linear, not squared', 15)] },
    { test: (q, { a, p, k }) => dist2(q, addV(sc(p, k), mv(QF_AS[a]!, p))) < 0.3, hint: () => [note([0, -4.45], 'farther → longer', 15)] },
  ],
});

// ═════════════ calculus.ftc ═════════════
type FtFam = 'flat' | 'up' | 'cross' | 'wave' | 'down';
const FT_G: Record<FtFam, (x: number) => number> = { flat: () => 1, up: (x) => x / 2, cross: (x) => 1 - x / 2, wave: (x) => Math.sin((PI * x) / 2), down: (x) => 1.5 - x / 2 };
const FT_N = 25;
const ftA = (f: FtFam) => (x: number) => simpson(FT_G[f], 0, x, 40);
const ftRange = (f: FtFam) => { const v = lin(0, 4, 41).flatMap((x) => [FT_G[f](x), ftA(f)(x)]); return [Math.floor(Math.min(0, ...v) * 2) / 2 - 0.5, Math.ceil(Math.max(...v) * 2) / 2 + 0.5] as const; };
/** A curve g and a sliding edge: sketch the running area A(x). */
const ftSketch = defineProbe<{ f: FtFam }, number[]>({
  id: 'calculus.ftc/running-area', concept: 'calculus.ftc', pattern: 'sketch-curve', prompt: 'Sketch the running area A(x).', difficulty: 2,
  generate: (r) => ({ f: r.pick(['flat', 'up', 'cross', 'wave', 'down'] as const) }),
  scene: ({ f }) => {
    const [lo, hi] = ftRange(f), g = FT_G[f];
    return scene2([-0.7, lo - 0.4, 4.7, hi + 0.5],
      ...shade(under(g, 0, 1), 'accent', 2), seg([1, 0], [1, g(1)], 'accent', 2.5), txt([1, lo + 0.15], 'edge x', 'accent', 13),
      ...axes(0, 4.3, lo, hi), ...xticks([1, 2, 3, 4], 0), ...yticks([-1, 1, 2, 3, 4].filter((y) => y > lo && y < hi), 0),
      crv(g, 0, 4, 'given', 2.5), txt([4.25, g(4) + 0.25], 'g', 'given', 16),
      txt([2.2, hi + 0.2], 'A(x) = area 0 → x', 'given', 16));
  },
  widget: ({ f }) => { const [lo, hi] = ftRange(f); return { k: 'sketch', from: 0, to: 4, samples: FT_N, yMin: lo, yMax: hi }; },
  truth: ({ f }) => lin(0, 4, FT_N).map(ftA(f)),
  reveal: ({ f }) => [crv(ftA(f), 0, 4, 'truth', 3), truthText([3.6, ftA(f)(4) + 0.35], 'A', 18)],
  hints: ({ f }) => {
    const g = FT_G[f], z = lin(0, 4, 81).find((x) => g(x) <= 0 && g(Math.max(0, x - 0.05)) > 0);
    return [
      [ring([0, 0], 0.3)],
      [note([2.2, ftRange(f)[1] - 0.35], 'slope of A = g', 15)],
      [z !== undefined ? mark([z, ftA(f)(z)], 'flat top') : mark([4, ftA(f)(4)], 'A(4)')],
      [crv(ftA(f), 0, 1.2, 'hint', 3)],
    ];
  },
  misconceptions: [{ test: (s, { f }) => f !== 'flat' && rmsOf(s, lin(0, 4, FT_N).map(FT_G[f])) < rmsOf(s, lin(0, 4, FT_N).map(ftA(f))), hint: ({ f }) => [note([2.2, ftRange(f)[1] - 0.35], 'area, not height', 15)] }],
});

/** The edge moves at speed ẋ where g has height h: how fast does the area grow? */
const ftG2 = (h: number, x0: number) => (x: number) => h + 0.4 * Math.sin(1.4 * (x - x0) + 0.5) - 0.4 * Math.sin(0.5);
const ftSpeed = defineProbe<{ x0: number; h: number; s: number }, number>({
  id: 'calculus.ftc/edge-speed', concept: 'calculus.ftc', pattern: 'set-value', prompt: 'How fast does the shaded area grow?', difficulty: 2,
  generate: (r) => ({ x0: r.pick([1.5, 2, 2.5, 3]), h: r.int(1, 3), s: r.pick([0.5, 2, 3]) }),
  scene: ({ x0, h, s }) => {
    const g = ftG2(h, x0);
    return scene2([-0.7, -1.2, 5.4, 4.4], GRID,
      ...shade(under(g, 0, x0), 'accent', 2), crv(g, 0, 5, 'given', 2.5), txt([5.1, g(5) + 0.3], 'g', 'given', 16),
      seg([x0, 0], [x0, h], 'accent', 3), arr([x0, -0.55], [x0 + 0.9, -0.55], 'accent', 3), txt([x0 + 0.45, -0.95], `ẋ = ${n(s)}`, 'accent', 16),
      txt([x0 / 2, h / 2], 'A', 'given', 20), ...xticks([1, 2, 3, 4, 5], 0, (x) => n(x), 12, 0.25), ...yticks([1, 2, 3, 4], 0));
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ h, s }) => h * s,
  reveal: ({ x0, h, s }) => [...shade(box(x0, 0, x0 + 0.25 * s, h), 'truth', 3), truthText([2.6, 3.95], `Ȧ = ${h} × ${n(s)} = ${n(h * s)}`, 20)],
  hints: ({ x0, h, s }) => [
    [ring([x0, h], 0.35)],
    [note([2.6, 3.95], 'new strip: g × ẋ', 16)],
    [...shade(box(x0, 0, x0 + 0.25 * s, h), 'hint', 2), note([x0 + 0.25 * s + 0.6, h + 0.35], 'in 0.25 s', 13)],
    [note([x0 - 0.65, h + 0.35], `g = ${h}`, 15)],
  ],
  misconceptions: [
    { test: (p, { h, s }) => p === h && s !== 1, hint: ({ s }) => [note([2.6, 3.45], `× speed ${n(s)}`, 15)] },
    { test: (p, { h, s }) => p === s && h !== 1, hint: ({ h }) => [note([2.6, 3.45], `× height ${h}`, 15)] },
    { test: (p, { x0, h, s }) => Math.abs(p - simpson(ftG2(h, x0), 0, x0)) < 0.3 && Math.abs(p - h * s) > 0.3, hint: () => [note([2.6, 3.45], 'rate, not area', 15)] },
    { test: (p, { h, s }) => p === h + s && h + s !== h * s, hint: () => [note([2.6, 3.45], 'multiply them', 15)] },
  ],
});

/** Where does the running area peak? Where g crosses from + to −. */
const ftPeakG = (a: number, b: number) => (x: number) => 1.5 * Math.sin((PI * (x - a)) / (b - a));
const ftPeak = defineProbe<{ a: number; b: number }, number>({
  id: 'calculus.ftc/area-peak', concept: 'calculus.ftc', pattern: 'place-point', prompt: 'Where is the running area largest?', difficulty: 2,
  generate: (r) => ({ a: r.pick([0.5, 1]), b: r.pick([3.5, 4, 4.5, 5]) }),
  scene: ({ a, b }) => scene2([-0.7, -2.4, 6.7, 2.6],
    { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' }, seg([0, -1.9], [0, 2.0], 'fixed', 1.4),
    crv(ftPeakG(a, b), 0, 6, 'given', 3), txt([6.25, ftPeakG(a, b)(6)], 'g', 'given', 16),
    txt([3, 2.3], 'A(x) = ∫₀ˣ g', 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, display: 'numberline', start: 0 }),
  truth: ({ b }) => b,
  reveal: ({ a, b }) => [...shade(under(ftPeakG(a, b), a, b), 'truth', 2), truthPoint([b, 0], 'A peaks')],
  hints: ({ a, b }) => [
    [ring([(a + b) / 2, 1.5], 0.4)],
    [note([3, -1.55], 'A grows while g > 0', 15)],
    [bracket(b - 1, Math.min(6, b + 1), -0.55)],
    [...shade(under(ftPeakG(a, b), a, b), 'hint', 2), ...shade(under(ftPeakG(a, b), b, 6), 'hint', 1), note([(a + b) / 2, 0.6], '+ adds', 14), note([(b + 6) / 2, -0.6], '− removes', 14)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => Math.abs(p - (a + b) / 2) < 0.3, hint: () => [note([3, -1.55], 'g’s peak ≠ A’s peak', 15)] },
    { test: (p, { a }) => Math.abs(p - a) < 0.3, hint: () => [note([3, -1.55], 'A’s lowest point', 15)] },
    { test: (p, { b }) => p > b + 0.5, hint: () => [note([3, -1.55], 'past it, A shrinks', 15)] },
  ],
});

// ═════════════ calculus.epsilon-delta ═════════════
const edD = (x0: number, e: number) => { const L = x0 * x0; return [Math.sqrt(L + e) - x0, x0 - Math.sqrt(Math.max(0, L - e))] as const; };
/** An ε band around L = x₀²: the widest symmetric δ window that keeps x² inside. */
const edWidest = defineProbe<{ x0: number; e: number }, number>({
  id: 'calculus.epsilon-delta/widest-delta', concept: 'calculus.epsilon-delta', pattern: 'set-value', prompt: 'How wide can δ be?', difficulty: 3,
  generate: (r) => ({ x0: r.pick([1, 1.5, 2]), e: r.pick([0.5, 0.75, 1]) }),
  scene: ({ x0, e }) => {
    const L = x0 * x0, x1 = x0 - 1.3, x2 = x0 + 1.3, yb = L - 2 * e - 0.3;
    return scene2([x1 - 0.2, yb - 0.7, x2 + 0.6, L + 2 * e + 0.6],
      ...shade(box(x1, L - e, x2, L + e), 'accent', 1), seg([x1, L + e], [x2, L + e], 'accent', 1.5, true), seg([x1, L - e], [x2, L - e], 'accent', 1.5, true),
      txt([x2 + 0.3, L + e], 'L + ε', 'accent', 14), txt([x2 + 0.3, L - e], 'L − ε', 'accent', 14),
      crv((x) => x * x, Math.max(x1, Math.sqrt(Math.max(0, yb))), Math.min(x2, Math.sqrt(L + 2 * e + 0.5)), 'given', 3),
      pt([x0, L], 'given', 'L', 6), seg([x0, yb], [x0, L], 'fixed', 1, true),
      seg([x1, yb], [x2, yb], 'fixed', 1.6), ...lin(Math.ceil(x1 * 10) / 10, Math.floor(x2 * 10) / 10, Math.round((Math.floor(x2 * 10) - Math.ceil(x1 * 10))) + 1).map((x) => seg([x, yb - 0.05], [x, yb + 0.05], 'fixed', 1)),
      ...xticks(lin(Math.ceil(x1 * 2) / 2, Math.floor(x2 * 2) / 2, Math.round(Math.floor(x2 * 2) - Math.ceil(x1 * 2)) + 1), yb, (x) => n(x), 12, 0.3),
      txt([x0 - 0.9, L + 2 * e + 0.25], `f = x², ε = ${n(e)}`, 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 1.2, step: 0.01, display: 'slider', start: 0 }),
  truth: ({ x0, e }) => Math.min(...edD(x0, e)),
  tolerance: 0.025,
  reveal: ({ x0, e }) => { const d = Math.min(...edD(x0, e)), yb = x0 * x0 - 2 * e - 0.3; return [{ k: 'interval', a: x0 - d, b: x0 + d, y: yb, role: 'truth' }, truthText([x0, yb + 0.4], `δ = ${n(d, 2)}`, 18)]; },
  hints: ({ x0, e }) => {
    const L = x0 * x0, [dR, dL] = edD(x0, e), yb = L - 2 * e - 0.3;
    return [
      [ring([x0, L], 0.35)],
      [note([x0 - 0.75, L + 1.35 * e], 'steep side pinches', 14)],
      [mark([x0 + dR, L + e]), mark([x0 - dL, L - e])],
      [hseg([x0 + dR, L + e], [x0 + dR, yb]), hseg([x0 - dL, L - e], [x0 - dL, yb]), note([x0 + 0.75, L - 1.35 * e], 'nearer one wins', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { x0, e }) => { const [a, b] = edD(x0, e); return Math.abs(p - Math.max(a, b)) < 0.025 && Math.abs(a - b) > 0.05; }, hint: ({ x0, e }) => [note([x0 + 0.75, x0 * x0 - 1.35 * e], 'both sides fit', 14)] },
    { test: (p, { x0, e }) => Math.abs(p - 2 * Math.min(...edD(x0, e))) < 0.025, hint: ({ x0, e }) => [note([x0 + 0.75, x0 * x0 - 1.35 * e], 'δ is a half-width', 14)] },
    { test: (p, { x0, e }) => Math.abs(p - e) < 0.025 && Math.abs(e - Math.min(...edD(x0, e))) > 0.05, hint: ({ x0, e }) => [note([x0 + 0.75, x0 * x0 - 1.35 * e], 'δ ≠ ε here', 14)] },
  ],
});

/** Shrink ε: sketch the best δ as a function of ε. */
interface EdF { lab: string; m: number; sq: boolean }
const ED_FS: EdF[] = [{ lab: 'f = 2x', m: 2, sq: false }, { lab: 'f = x/2', m: 0.5, sq: false }, { lab: 'f = 3x', m: 3, sq: false }, { lab: 'f = x², x₀ = 1', m: 2, sq: true }, { lab: 'f = 1.5x', m: 1.5, sq: false }];
const edDelta = (F: EdF) => (e: number) => (F.sq ? Math.sqrt(1 + e) - 1 : e / F.m);
const ED_N = 21;
const edSketch = defineProbe<{ f: number }, number[]>({
  id: 'calculus.epsilon-delta/delta-of-eps', concept: 'calculus.epsilon-delta', pattern: 'sketch-curve', prompt: 'Sketch the widest δ as ε shrinks.', difficulty: 3,
  generate: (r) => ({ f: r.int(0, ED_FS.length - 1) }),
  scene: ({ f }) => {
    const F = ED_FS[f]!, fx = (u: number) => (F.sq ? u * u : F.m * u), x0 = 1, C: V2 = [-2.1, 1.1], sx = 1.1, sy = 0.45;
    const T = (u: number, y: number): V2 => [C[0] + sx * (u - x0), C[1] + sy * (y - fx(x0))];
    const d5 = edDelta(F)(0.5);
    return scene2([-3.9, -0.6, 1.5, 2.6],
      ...shade([T(x0 - 1.2, fx(x0) - 0.5), T(x0 + 1.2, fx(x0) - 0.5), T(x0 + 1.2, fx(x0) + 0.5), T(x0 - 1.2, fx(x0) + 0.5)], 'accent', 1),
      prm((u) => T(u, fx(u)), x0 - Math.min(1.2, 2.4 / F.m), x0 + (F.sq ? 0.8 : Math.min(1.2, 2.4 / F.m)), 'given', 2.5),
      seg(T(x0 - d5, fx(x0) - 2.4), T(x0 + d5, fx(x0) - 2.4), 'accent', 4), txt([C[0], C[1] - 1.35], 'δ for ε = 0.5', 'accent', 12),
      txt([C[0], 2.35], F.lab, 'given', 16),
      ...axes(0, 1.15, 0, 2.3), ...xticks([0.5, 1], 0), ...yticks([0.5, 1, 1.5, 2], 0),
      txt([1.28, 0.05], 'ε', 'fixed', 16), txt([0.12, 2.42], 'δ', 'fixed', 16));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 1, samples: ED_N, yMin: 0, yMax: 2.2 }),
  truth: ({ f }) => lin(0, 1, ED_N).map(edDelta(ED_FS[f]!)),
  reveal: ({ f }) => [crv(edDelta(ED_FS[f]!), 0, 1, 'truth', 3), truthPoint([1, edDelta(ED_FS[f]!)(1)], `δ(1) = ${n(edDelta(ED_FS[f]!)(1), 2)}`)],
  hints: ({ f }) => [
    [ring([0, 0], 0.15)],
    [note([0.55, 2.1], 'steeper f, smaller δ', 13)],
    [mark([0.5, edDelta(ED_FS[f]!)(0.5)], 'like inset')],
    [crv(edDelta(ED_FS[f]!), 0, 0.35, 'hint', 3)],
  ],
  misconceptions: [{ test: (s, { f }) => rmsOf(s, lin(0, 1, ED_N)) < 0.12 && rmsOf(s, lin(0, 1, ED_N).map(edDelta(ED_FS[f]!))) > 0.12, hint: () => [note([0.55, 2.1], 'δ depends on slope', 13)] }],
});

/** Negate "for every ε there is a δ …": order the tiles. */
const ED_TILES = ['some ε > 0', 'every δ > 0', 'a start within δ', 'lands outside ε'];
const edNegate = defineProbe<{ shown: number[]; J: number }, number[]>({
  id: 'calculus.epsilon-delta/negate', concept: 'calculus.epsilon-delta', pattern: 'order-steps', prompt: 'Order the tiles to negate the promise.', difficulty: 3,
  generate: (r) => ({ shown: scramble(r, 4), J: r.pick([0.9, 1.2]) }),
  scene: ({ J }) => {
    const L = 1, f = (x: number) => (x < 0 ? L + 0.3 * x : L + J + 0.3 * x), e = 0.35;
    return scene2([-2.6, -0.7, 2.6, 3.2],
      ...shade(box(-2.3, L - e, 2.3, L + e), 'accent', 1), seg([-2.3, L + e], [2.3, L + e], 'accent', 1, true), seg([-2.3, L - e], [2.3, L - e], 'accent', 1, true),
      crv(f, -2.2, -0.001, 'given', 3), crv(f, 0, 2.2, 'given', 3), circ([0, L], 0.06, 'given'), pt([0, L + J], 'given', undefined, 5),
      seg([-2.3, 0], [2.3, 0], 'fixed', 1.4), seg([0, -0.1], [0, 0.1], 'fixed', 1.5), txt([0, -0.35], 'x₀', 'fixed', 14),
      ...[0.9, 0.5, 0.2].map((d, k): El2 => ({ k: 'interval', a: -d, b: d, y: 0.18 + k * 0.16, role: 'given', opacity: 0.3 + k * 0.25 })), txt([1.45, 0.34], 'δ windows', 'fixed', 12),
      pt([0.15, f(0.15)], 'accent', 'escapes', 6),
      txt([0, 2.9], 'not ( ∀ε ∃δ: stays )', 'given', 20), txt([-1.9, L + e + 0.25], 'ε band', 'accent', 13));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => ED_TILES[k]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: () => [truthText([0, 2.35], '∃ε ∀δ ∃x: escapes', 20)],
  hints: () => [
    [ring([-0.75, 2.9], 0.45)],
    [note([0, 2.35], '∀ ↔ ∃ swap', 16)],
    [note([1.6, 1.95], 'start: some ε', 15)],
    [note([1.6, 1.95], 'start: some ε', 15), note([1.6, 1.6], 'then every δ', 15)],
  ],
  misconceptions: [{ test: (p, { shown }) => shown[p[0]!] === 1, hint: () => [note([1.6, 1.95], 'ε is picked first', 15)] }],
});

// ═════════════ calculus.stationary-path ═════════════
const spJ = (L: number, h: number) => (e: number) => simpson((t) => Math.sqrt(1 + (e * h * (PI / L) * Math.cos((PI * t) / L)) ** 2), 0, L, 80);
const SP_N = 21;
/** Straight path plus ε × bump: sketch the length J(ε). */
const spLength = defineProbe<{ L: number; h: number }, number[]>({
  id: 'calculus.stationary-path/length-of-eps', concept: 'calculus.stationary-path', pattern: 'sketch-curve', prompt: 'Sketch the path length J(ε).', difficulty: 3,
  generate: (r) => ({ L: r.pick([2, 3]), h: r.pick([0.6, 0.8, 1]) }),
  scene: ({ L, h }) => {
    const J = spJ(L, h), X = (t: number) => -5.2 + (3.2 * t) / L, Y = (y: number) => 1.3 + 0.7 * y;
    return scene2([-5.6, -0.7, 1.5, 3.2],
      seg([X(0), Y(0)], [X(L), Y(0)], 'given', 3), prm((t) => [X(t), Y(h * Math.sin((PI * t) / L))], 0, L, 'accent', 2, true),
      prm((t) => [X(t), Y(-h * Math.sin((PI * t) / L))], 0, L, 'accent', 1.5, true),
      circ([X(0), Y(0)], 0.08, 'given'), circ([X(L), Y(0)], 0.08, 'given'),
      txt([X(L / 2), Y(h) + 0.35], 'ε = +1', 'accent', 13), txt([X(L / 2), Y(-h) - 0.3], 'ε = −1', 'accent', 13), txt([X(L / 2), 3.0], 'path + ε·bump', 'given', 15),
      ...axes(-1.1, 1.15, 0, 2.9), ...xticks([-1, 1], 0), txt([1.3, 0.05], 'ε', 'fixed', 15),
      txt([-0.28, 0], `${L}`, 'fixed', 12), seg([-0.06, 2.5], [0.06, 2.5], 'fixed', 1.5), txt([-0.38, 2.5], n(J(1), 2), 'fixed', 12), txt([0.25, 3.0], 'J', 'fixed', 15));
  },
  widget: () => ({ k: 'sketch', from: -1, to: 1, samples: SP_N, yMin: -0.2, yMax: 2.9 }),
  truth: ({ L, h }) => { const J = spJ(L, h), S = 2.5 / (J(1) - L); return lin(-1, 1, SP_N).map((e) => (J(e) - L) * S); },
  tolerance: 0.3,
  reveal: ({ L, h }) => { const J = spJ(L, h), S = 2.5 / (J(1) - L); return [crv((e) => (J(e) - L) * S, -1, 1, 'truth', 3), truthPoint([0, 0], 'least at 0')]; },
  hints: ({ L, h }) => {
    const J = spJ(L, h), S = 2.5 / (J(1) - L);
    return [
      [ring([0, 0], 0.2)],
      [note([0, 2.0], 'same for ±ε', 14)],
      [mark([-1, 2.5]), mark([1, 2.5])],
      [crv((e) => (J(e) - L) * S, -0.4, 0.4, 'hint', 3), note([0, 1.4], 'flat at ε = 0', 14)],
    ];
  },
  misconceptions: [{ test: (s) => rmsOf(s, lin(-1, 1, SP_N).map((e) => 2.5 * Math.abs(e))) < 0.15, hint: () => [note([0, 1.4], 'no corner at 0', 14)] }],
});

/** A curved path gets the same bump: which J(ε) graph belongs to it? */
const spG = (a: number) => simpson((t) => Math.sqrt(1 + (a * (PI / 2) * Math.cos((PI * t) / 2)) ** 2), 0, 2, 60);
const SP_G0 = spG(0), SP_G2 = spG(2.6);
const spShape = (e: number) => ((spG(e) - SP_G0) / (SP_G2 - SP_G0)) * 2.4 - 1.2;
interface SpOpt { m: number; inv: boolean }
const spPic = (o: SpOpt): El2[] => [
  seg([-2.1, -1.4], [2.1, -1.4], 'fixed', 1.4), seg([0, -1.5], [0, 1.4], 'fixed', 1.2, true), txt([0.45, -1.65], 'ε = 0', 'fixed', 12),
  crv((e) => (o.inv ? -1 : 1) * spShape(e - o.m) * 0.9 + (o.inv ? 0.2 : -0.1), -2, 2, 'given', 3),
];
const spCurved = defineProbe<{ c: number; opts: SpOpt[]; answer: number }, number>({
  id: 'calculus.stationary-path/curved-path', concept: 'calculus.stationary-path', pattern: 'pick-picture', prompt: 'Which graph is J(ε) for this path?', difficulty: 3,
  generate: (r) => {
    const c = r.pick([0, 0.6, -0.6, 1, -1]), m = -c;
    const others = r.shuffle([0, c, 0.9, -0.9, 0.5, -0.5].filter((x) => Math.abs(x - m) > 0.3)).slice(0, 2);
    const { options, answer } = shuffled<SpOpt>(r, { m, inv: false }, [{ m: others[0]!, inv: false }, { m: others[1]!, inv: false }, { m, inv: true }]);
    return { c, opts: options, answer };
  },
  scene: ({ c }) => scene2([-0.6, -1.9, 2.6, 1.9],
    prm((t) => [t, c * Math.sin((PI * t) / 2)], 0, 2, 'given', 3), prm((t) => [t, (c + 0.5) * Math.sin((PI * t) / 2)], 0, 2, 'accent', 1.6, true),
    circ([0, 0], 0.06, 'given'), circ([2, 0], 0.06, 'given'), txt([1, 1.65], 'path + ε·bump', 'given', 15), txt([2.25, (c + 0.5) * 0.3 + 0.1], 'ε = 0.5', 'accent', 12)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => optScene(spPic(o))) }),
  truth: ({ answer }) => answer,
  reveal: ({ c }) => [seg([0, 0], [2, 0], 'truth', 2.5, true), truthText([1, -1.55], `straight at ε = ${n(-c)}`, 16)],
  hints: ({ c }) => [
    [ring([1, c], 0.25)],
    [note([1, -1.2], 'which ε straightens it?', 14)],
    [hseg([0, 0], [2, 0]), note([1, -0.25], 'shortest', 13)],
    [note([1, -1.6], `c + ε = 0, c = ${n(c)}`, 14)],
  ],
  misconceptions: optMis(4, ({ c, opts }, k) => [note([1, -1.2], opts[k]!.inv ? 'J dips, never peaks' : Math.abs(opts[k]!.m) < 0.01 && c !== 0 ? 'curved: not stationary' : 'lowest when straight', 14)]),
});

/** Which wiggles are allowed: both ends must stay pinned. */
interface SpBump { f: (t: number) => number; ok: boolean }
const SP_OK: SpBump[] = [{ f: (t) => Math.sin(PI * t), ok: true }, { f: (t) => Math.sin(2 * PI * t), ok: true }, { f: (t) => 0.8 * Math.sin(3 * PI * t), ok: true }, { f: (t) => 6 * t * t * (1 - t), ok: true }];
const SP_BAD: SpBump[] = [{ f: (t) => Math.sin((PI * t) / 2), ok: false }, { f: (t) => 0.7 * (1 - t), ok: false }, { f: () => 0.6, ok: false }, { f: (t) => 0.7 * Math.cos(PI * t), ok: false }, { f: (t) => 0.8 * t * t, ok: false }];
const spBumpPic = (b: SpBump): El2[] => [
  seg([-2, 0], [2, 0], 'fixed', 1.5, true), crv((x) => 1.1 * b.f((x + 2) / 4), -2, 2, 'given', 3),
  circ([-2, 0], 0.1, 'fixed'), circ([2, 0], 0.1, 'fixed'),
];
const spAllowed = defineProbe<{ ids: number[]; answer: number }, number>({
  id: 'calculus.stationary-path/allowed-bump', concept: 'calculus.stationary-path', pattern: 'pick-picture', prompt: 'Which wiggle keeps both ends pinned?', difficulty: 1,
  generate: (r) => {
    const good = r.int(0, SP_OK.length - 1), bad = r.shuffle(SP_BAD.map((_, k) => 10 + k)).slice(0, 3);
    const { options, answer } = shuffled<number>(r, good, bad);
    return { ids: options, answer };
  },
  scene: () => scene2([-2.6, -1.6, 2.6, 1.6],
    seg([-2, 0], [2, 0], 'given', 3), circ([-2, 0], 0.12, 'given'), circ([2, 0], 0.12, 'given'),
    txt([-2, -0.45], 'pinned', 'fixed', 14), txt([2, -0.45], 'pinned', 'fixed', 14), txt([0, 1.2], 'path + ε·η', 'given', 20)),
  widget: ({ ids }) => ({ k: 'choice', options: ids.map((id) => optScene(spBumpPic(id >= 10 ? SP_BAD[id - 10]! : SP_OK[id]!))) }),
  truth: ({ answer }) => answer,
  reveal: ({ ids, answer }) => { const b = SP_OK[ids[answer]!]!; return [crv((x) => 1.1 * b.f((x + 2) / 4), -2, 2, 'truth', 3), truthText([0, -1.2], 'η = 0 at both ends', 16)]; },
  hints: () => [
    [ring([-2, 0], 0.3), ring([2, 0], 0.3)],
    [note([0, -0.45], 'η must vanish there', 15)],
    [note([0, -1.0], 'check t = 0 and t = 1', 15)],
    [crv((x) => 0.6 * Math.sin((PI * (x + 2)) / 2) ** 2 * Math.sin((PI * (x + 2)) / 4), -2, 2, 'hint', 2.5), note([0, 0.75], 'e.g. this one', 14)],
  ],
  misconceptions: optMis(2 + 2, ({ ids }, k) => {
    const id = ids[k]!, b = id >= 10 ? SP_BAD[id - 10]! : SP_OK[id]!, e0 = b.f(0), e1 = b.f(1);
    return [Math.abs(e0) > 0.01 ? ring([-2, 0], 0.3) : ring([2, 0], 0.3), note([0, -0.45], Math.abs(e0) > 0.01 && Math.abs(e1) > 0.01 ? 'both ends move' : 'an end moves', 15)];
  }),
});

// ═════════════ calculus.euler-lagrange ═════════════
type ElPath = 'line' | 'arc' | 'zig' | 'ess';
const elPathF = (k: ElPath, a: number, b: number, T: number) => (t: number) => {
  const base = a + ((b - a) * t) / T, u = t / T;
  switch (k) {
    case 'line': return base;
    case 'arc': return base + 1.4 * u * (1 - u) * (a + b > 3 ? -1 : 1) * 2;
    case 'zig': return base + 0.7 * (1 - Math.abs(((u * 4) % 2) - 1)) * (u < 0.5 ? 1 : -1);
    case 'ess': return base + 0.9 * Math.sin(2 * PI * u);
  }
};
const elPathPic = (k: ElPath, a: number, b: number): El2[] => [
  ...axes(0, 4.3, 0, 3.6), crv(elPathF(k, a, b, 4), 0, 4, 'given', 3), pt([0, a], 'given', undefined, 5), pt([4, b], 'given', undefined, 5),
];
const elLine = defineProbe<{ a: number; b: number; opts: ElPath[]; answer: number }, number>({
  id: 'calculus.euler-lagrange/cheapest-path', concept: 'calculus.euler-lagrange', pattern: 'pick-picture', prompt: 'Which path makes ∫ẋ² dt stationary?', difficulty: 2,
  generate: (r) => {
    const a = r.pick([0.5, 1, 1.5]), b = r.pick([1.5, 2, 2.5, 3]);
    const { options, answer } = shuffled<ElPath>(r, 'line', ['arc', 'zig', 'ess']);
    return { a, b, opts: options, answer };
  },
  scene: ({ a, b }) => scene2([-0.8, -0.7, 4.8, 4.0], ...axes(0, 4.4, 0, 3.6), ...xticks([1, 2, 3, 4], 0), txt([4.55, 0.1], 't', 'fixed', 14), txt([0.25, 3.75], 'x', 'fixed', 14),
    pt([0, a], 'given', 'start', 7), pt([4, b], 'given', 'end', 7), txt([2, 3.5], 'F = ẋ²', 'accent', 24)),
  widget: ({ a, b, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-0.4, -0.4, 4.4, 3.8], ...elPathPic(o, a, b))) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [seg([0, a], [4, b], 'truth', 3), truthText([2, 0.5], 'ẍ = 0: steady speed', 16)],
  hints: ({ a, b }) => [
    [ring([2, 3.5], 0.6)],
    [note([2, 2.95], 'd/dt (2ẋ) = 0', 16)],
    [note([2, 2.45], 'so ẋ stays constant', 15)],
    [mark([2, (a + b) / 2], 'half-way at t = 2')],
  ],
  misconceptions: optMis(4, ({ opts }, k) => [note([2, 2.45], opts[k] === 'zig' ? 'speed jumps: costlier' : 'speed varies: costlier', 15)]),
});

/** F = ½ẋ² + U(x): pick the Euler–Lagrange equation. */
interface ElU { U: string; d: string; f: (x: number) => number; Uf: (x: number) => number }
const EL_US: ElU[] = [
  { U: 'x²/2', d: 'x', f: (x) => x, Uf: (x) => (x * x) / 2 },
  { U: '−x²/2', d: '−x', f: (x) => -x, Uf: (x) => (-x * x) / 2 },
  { U: '3x', d: '3', f: () => 3, Uf: (x) => 3 * x },
  { U: 'x³/3', d: 'x²', f: (x) => x * x, Uf: (x) => (x ** 3) / 3 },
  { U: '−2x', d: '−2', f: () => -2, Uf: (x) => -2 * x },
  { U: '2x²', d: '4x', f: (x) => 4 * x, Uf: (x) => 2 * x * x },
];
const neg = (s: string) => (s.startsWith('−') ? s.slice(1) : `−${s}`);
type ElEq = { lab: string; order: 1 | 2; f: (x: number) => number; kind: 'good' | 'sign' | 'U' | 'first' };
/** x(t) from x(0) = 0.5 (ẋ(0) = 0 for second order), plotted small. */
function elTrace(q: ElEq): V2[] {
  let x = 0.5, v = 0; const out: V2[] = [];
  for (let k = 0; k <= 80; k++) {
    out.push([k / 40, Math.max(-1.6, Math.min(1.6, x))]);
    for (let j = 0; j < 10; j++) { const h = 1 / 400; if (q.order === 2) { v += q.f(x) * h; x += v * h; } else x += q.f(x) * h; }
    if (!Number.isFinite(x) || Math.abs(x) > 50) x = Math.sign(x || 1) * 50;
  }
  return out;
}
const elEqPic = (q: ElEq): El2[] => [
  txt([0, 1.15], q.lab, 'given', 24),
  seg([-2, -1.2], [2, -1.2], 'fixed', 1.2), seg([-2, -1.6], [-2, 0.4], 'fixed', 1.2),
  { k: 'polyline', pts: elTrace(q).map(([t, x]): V2 => [-2 + 2 * t, -1.2 + 0.5 * (x + 0.8)]), role: 'fixed', width: 2 },
];
const elPick = defineProbe<{ u: number; opts: ElEq[]; answer: number }, number>({
  id: 'calculus.euler-lagrange/pick-equation', concept: 'calculus.euler-lagrange', pattern: 'pick-picture', prompt: 'Which equation must the stationary path obey?', difficulty: 3,
  generate: (r) => {
    const u = r.int(0, EL_US.length - 1), E = EL_US[u]!;
    const good: ElEq = { lab: `ẍ = ${E.d}`, order: 2, f: E.f, kind: 'good' };
    const { options, answer } = shuffled<ElEq>(r, good, [
      { lab: `ẍ = ${neg(E.d)}`, order: 2, f: (x) => -E.f(x), kind: 'sign' },
      { lab: `ẍ = ${E.U}`, order: 2, f: E.Uf, kind: 'U' },
      { lab: `ẋ = ${E.d}`, order: 1, f: E.f, kind: 'first' },
    ]);
    return { u, opts: options, answer };
  },
  scene: ({ u }) => scene2([-4.2, -2.3, 4.2, 2.4],
    txt([0, 1.85], `F = ½ẋ² + ${EL_US[u]!.U}`, 'accent', 28),
    txt([0, 0.75], 'd/dt (∂F/∂ẋ) = ∂F/∂x', 'given', 22),
    txt([-2.2, -0.7], '∂F/∂ẋ = ?', 'fixed', 18), txt([2.2, -0.7], '∂F/∂x = ?', 'fixed', 18)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((q) => optScene(elEqPic(q))) }),
  truth: ({ answer }) => answer,
  reveal: ({ u }) => [truthText([0, -1.75], `ẍ = ${EL_US[u]!.d}`, 26)],
  hints: ({ u }) => [
    [ring([-2.2, -0.7], 1.0)],
    [note([-2.2, -1.3], '∂F/∂ẋ = ẋ', 16)],
    [note([-2.2, -1.85], 'd/dt of ẋ = ẍ', 16)],
    [note([2.2, -1.3], `∂F/∂x = (${EL_US[u]!.U})′`, 16)],
  ],
  misconceptions: optMis(4, ({ opts }, k) => {
    const q = opts[k]!;
    return [note([2.2, -1.85], q.kind === 'first' ? 'd/dt makes ẍ' : q.kind === 'U' ? 'differentiate U' : 'check the sign', 15)];
  }),
});

/** F = ẋ² + x² (or ẋ² alone): sketch the stationary path between pinned ends. */
const EL_T = 3, EL_N = 25;
const elSol = (sq: boolean, a: number, b: number) => (t: number) => (sq ? (a * Math.sinh(EL_T - t) + b * Math.sinh(t)) / Math.sinh(EL_T) : a + ((b - a) * t) / EL_T);
const elSketch = defineProbe<{ sq: boolean; a: number; b: number }, number[]>({
  id: 'calculus.euler-lagrange/sketch-path', concept: 'calculus.euler-lagrange', pattern: 'sketch-curve', prompt: 'Sketch the stationary path between the pins.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const sq = r() < 0.65, a = r.pick([1, 2]), b = r.pick([0, 1, 2]);
      if (!sq && a === b) continue;
      if (sq && rmsOf(lin(0, EL_T, EL_N).map(elSol(true, a, b)), lin(0, EL_T, EL_N).map(elSol(false, a, b))) < 0.28) continue;
      return { sq, a, b };
    }
  },
  scene: ({ sq, a, b }) => scene2([-0.7, -0.75, 3.6, 2.95],
    ...axes(0, 3.25, -0.3, 2.5), ...xticks([1, 2, 3], 0), ...yticks([1, 2], 0), txt([3.4, 0.05], 't', 'fixed', 14), txt([0.2, 2.65], 'x', 'fixed', 14),
    circ([0, a], 0.07, 'given'), pt([0, a], 'given', undefined, 5), circ([EL_T, b], 0.07, 'given'), pt([EL_T, b], 'given', undefined, 5),
    txt([1.6, 2.65], sq ? 'F = ẋ² + x²' : 'F = ẋ²', 'accent', 22)),
  widget: () => ({ k: 'sketch', from: 0, to: EL_T, samples: EL_N, yMin: -0.3, yMax: 2.5 }),
  truth: ({ sq, a, b }) => lin(0, EL_T, EL_N).map(elSol(sq, a, b)),
  tolerance: 0.18,
  reveal: ({ sq, a, b }) => [crv(elSol(sq, a, b), 0, EL_T, 'truth', 3), truthText([1.6, 2.2], sq ? 'ẍ = x' : 'ẍ = 0', 18)],
  hints: ({ sq, a, b }) => [
    [ring([0, a], 0.2), ring([EL_T, b], 0.2)],
    [note([1.6, 2.2], sq ? 'ẍ = x: sags to 0' : 'ẍ = 0: no bend', 15)],
    [mark([EL_T / 2, elSol(sq, a, b)(EL_T / 2)], 'midway')],
    [crv(elSol(sq, a, b), 0, 1, 'hint', 3)],
  ],
  misconceptions: [
    { test: (s, { sq, a, b }) => sq && rmsOf(s, lin(0, EL_T, EL_N).map(elSol(false, a, b))) < 0.15, hint: () => [note([1.6, 2.2], 'x² pulls it down', 15)] },
    { test: (s, { sq, a, b }) => !sq && rmsOf(s, lin(0, EL_T, EL_N).map(elSol(true, a, b))) < 0.15, hint: () => [note([1.6, 2.2], 'no x term: straight', 15)] },
  ],
});

// ═════════════ calculus.arc-length-param ═════════════
const ALP_S: readonly [number, string][] = [[PI / 2, 'π/2'], [PI, 'π'], [2, '2'], [3, '3'], [4, '4'], [5, '5']];
/** A circle traced at unit speed from (r, 0): where is the point at s? */
const alpCircle = defineProbe<{ R: number; s: number; lab: string }, V2>({
  id: 'calculus.arc-length-param/circle-at-s', concept: 'calculus.arc-length-param', pattern: 'place-point', prompt: 'Where is the point after distance s?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const R = r.pick([1.5, 2, 2.5]), [s, lab] = r.pick(ALP_S);
      const a = s / R;
      if (Math.abs(Math.sin(a / 2)) > 0.25 && dist2([R * Math.cos(a), R * Math.sin(a)], [R * Math.cos(s), R * Math.sin(s)]) > 0.6) return { R, s, lab };
    }
  },
  scene: ({ R, s, lab }) => scene2([-3.2, -3.2, 3.2, 3.2], { k: 'grid', step: 0.5, role: 'fixed' },
    circ([0, 0], R, 'given'), pt([0, 0], 'fixed', undefined, 3), seg([0, 0], [R, 0], 'fixed', 1.5), txt([R / 2, -0.25], `r = ${n(R)}`, 'fixed', 13),
    pt([R, 0], 'given', 's = 0', 6), { k: 'arc', c: [0, 0], r: R + 0.35, a0: 0.05, a1: 0.6, role: 'given' }, arr([(R + 0.35) * Math.cos(0.55), (R + 0.35) * Math.sin(0.55)], [(R + 0.35) * Math.cos(0.7), (R + 0.35) * Math.sin(0.7)], 'given', 2),
    txt([-2.3, 2.85], `s = ${lab}`, 'accent', 22), txt([2.2, 2.9], 'speed 1', 'fixed', 14)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ R, s }) => [R * Math.cos(s / R), R * Math.sin(s / R)],
  tolerance: 0.22,
  reveal: ({ R, s }) => [{ k: 'arc', c: [0, 0], r: R, a0: 0, a1: s / R, role: 'truth' }, truthPoint([R * Math.cos(s / R), R * Math.sin(s / R)], 'arc = s')],
  hints: ({ R, s }) => {
    const a = s / R;
    return [
      [ring([R, 0], 0.3)],
      [{ k: 'arc', c: [0, 0], r: R + 0.6, a0: 0.05, a1: 0.9, role: 'hint' }, note([R + 0.2, 1.5], 'counter-clockwise', 13)],
      [{ k: 'arc', c: [0, 0], r: R, a0: a - 0.35, a1: a + 0.35, wedge: true, role: 'hint' }],
      Array.from({ length: Math.floor(s) }, (_, j) => j + 1).map((u) => seg([(R - 0.15) * Math.cos(u / R), (R - 0.15) * Math.sin(u / R)], [(R + 0.15) * Math.cos(u / R), (R + 0.15) * Math.sin(u / R)], 'hint', 3)).concat([note([0, -0.6], 'ticks: 1 unit', 13)]),
    ];
  },
  misconceptions: [
    { test: (p, { R, s }) => dist2(p, [R * Math.cos(s), R * Math.sin(s)]) < 0.25, hint: ({ R }) => [note([0, -0.6], `angle = s ÷ ${n(R)}`, 15)] },
    { test: (p, { R, s }) => dist2(p, [R * Math.cos(s / R), -R * Math.sin(s / R)]) < 0.25, hint: () => [note([0, -0.6], 'counter-clockwise', 15)] },
  ],
});

/** Dots at equal time steps along a path: sketch the distance travelled. */
type AlpProf = 'up' | 'down' | 'mid' | 'flat';
const ALP_SOF: Record<AlpProf, (t: number) => number> = {
  up: (t) => 0.5 * t + 0.25 * t * t, down: (t) => 2.5 * t - 0.25 * t * t,
  mid: (t) => 1.6 * t - (4 / PI) * 1.1 * (1 - Math.cos((PI * t) / 4)), flat: (t) => 1.2 * t,
};
const ALP_N = 25, ALP_C: V2 = [-3.4, 3.6], ALP_R = 2.3;
const alpPos = (u: number): V2 => [ALP_C[0] + ALP_R * Math.cos(PI + 0.15 + u / ALP_R), ALP_C[1] + ALP_R * Math.sin(PI + 0.15 + u / ALP_R)];
const alpDist = defineProbe<{ prof: AlpProf }, number[]>({
  id: 'calculus.arc-length-param/distance-travelled', concept: 'calculus.arc-length-param', pattern: 'sketch-curve', prompt: 'Sketch distance travelled against time.', difficulty: 2,
  generate: (r) => ({ prof: r.pick(['up', 'down', 'mid', 'flat'] as const) }),
  scene: ({ prof }) => {
    const S = ALP_SOF[prof], tot = S(4);
    return scene2([-6.2, -0.8, 4.7, 7.0],
      prm(alpPos, 0, tot, 'fixed', 2), ...lin(0, 4, 9).map((t, k) => pt(alpPos(S(t)), k === 0 || k === 8 ? 'accent' : 'given', undefined, 6)),
      txt(addV(alpPos(0), [-0.5, 0.2]), 't = 0', 'accent', 13), txt(addV(alpPos(tot), [0.55, 0.15]), 't = 4', 'accent', 13), txt([-3.4, 6.5], 'a dot every 0.5 s', 'fixed', 13),
      ...axes(0, 4.3, 0, 6.5), ...xticks([1, 2, 3, 4], 0), ...yticks([1, 2, 3, 4, 5, 6], 0), txt([4.5, 0.1], 't', 'fixed', 14), txt([0.6, 6.7], 'distance', 'fixed', 13));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: ALP_N, yMin: 0, yMax: 6.5 }),
  truth: ({ prof }) => lin(0, 4, ALP_N).map(ALP_SOF[prof]),
  reveal: ({ prof }) => [crv(ALP_SOF[prof], 0, 4, 'truth', 3), truthPoint([4, ALP_SOF[prof](4)], `s = ${n(ALP_SOF[prof](4), 1)}`)],
  hints: ({ prof }) => [
    [ring(alpPos(ALP_SOF[prof](0.25)), 0.45)],
    [note([2.2, 6.1], 'close dots = slow', 14)],
    [mark([4, ALP_SOF[prof](4)], 'whole path')],
    [crv(ALP_SOF[prof], 0, 1, 'hint', 3)],
  ],
  misconceptions: [{ test: (s, { prof }) => prof !== 'flat' && rmsOf(s, lin(0, 4, ALP_N).map((t) => (ALP_SOF[prof](4) * t) / 4)) < 0.3, hint: () => [note([2.2, 6.1], 'spacing changes', 14)] }],
});

/** (R cos kt, R sin kt): how fast does the point move? */
const alpSpeed = defineProbe<{ R: number; k: number }, number>({
  id: 'calculus.arc-length-param/circle-speed', concept: 'calculus.arc-length-param', pattern: 'set-value', prompt: 'How fast does the point move?', difficulty: 2,
  generate: (r) => { for (;;) { const R = r.pick([1.5, 2, 3]), k = r.pick([0.5, 1, 2]); if (R * k <= 6 && R * k !== 1) return { R, k }; } },
  scene: ({ R, k }) => {
    const P = (t: number): V2 => [R * Math.cos(k * t), R * Math.sin(k * t)];
    return scene2([-3.8, -3.6, 3.8, 3.9], { k: 'grid', step: 1, role: 'fixed' },
      circ([0, 0], R, 'given'), pt([0, 0], 'fixed', undefined, 3),
      ...lin(0, 1, 5).map((t, j) => pt(P(t), j === 0 || j === 4 ? 'accent' : 'given', undefined, 6)),
      txt(addV(P(0), [0.45, -0.3]), 't = 0', 'accent', 13), txt(addV(P(1), sc(unit(P(1)), 0.5)), 't = 1', 'accent', 13),
      txt([0, 3.55], `(${n(R)} cos ${k === 1 ? '' : n(k)}t, ${n(R)} sin ${k === 1 ? '' : n(k)}t)`, 'given', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 7, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ R, k }) => R * k,
  reveal: ({ R, k }) => [{ k: 'arc', c: [0, 0], r: R, a0: 0, a1: k, role: 'truth' }, truthText([0, -0.5], `speed = ${n(R)} × ${n(k)} = ${n(R * k)}`, 18)],
  hints: ({ R, k }) => [
    [ring([R, 0], 0.35), ring([R * Math.cos(k), R * Math.sin(k)], 0.35)],
    [note([0, -0.5], 'arc per second', 15)],
    [note([0, -1.1], `between ${n(Math.floor(R * k * 0.5))} and ${n(Math.ceil(R * k * 1.5))}`, 15)],
    [{ k: 'arc', c: [0, 0], r: R, a0: 0, a1: k, role: 'hint', label: `${n(k)} rad` }, note([0, -1.6], 'arc = r × angle', 15)],
  ],
  misconceptions: [
    { test: (p, { R, k }) => p === R && k !== 1, hint: ({ k }) => [note([0, -1.6], `angle rate is ${n(k)}`, 15)] },
    { test: (p, { R, k }) => p === k && R !== 1, hint: ({ R }) => [note([0, -1.6], `times radius ${n(R)}`, 15)] },
  ],
});

// ═════════════ calculus.curve-curvature ═════════════
/** Curvature of a circle of radius r. */
const ccCircle = defineProbe<{ R: number }, number>({
  id: 'calculus.curve-curvature/circle', concept: 'calculus.curve-curvature', pattern: 'set-value', prompt: 'What is this circle’s curvature?', difficulty: 1,
  generate: (r) => ({ R: r.pick([0.5, 0.8, 1.25, 2, 2.5, 4]) }),
  scene: ({ R }) => {
    const h = Math.max(R, 1) * 1.2 + 0.4;
    return scene2([-h, -h, h, h], { k: 'grid', step: R >= 2 ? 1 : 0.5, role: 'fixed' },
      circ([0, 0], 1, 'fixed', true), txt([0.72, 0.85], 'κ = 1', 'fixed', 13),
      circ([0, 0], R, 'given'), seg([0, 0], [R * Math.cos(-0.5), R * Math.sin(-0.5)], 'accent', 2.5), pt([0, 0], 'given', undefined, 3),
      txt([R * 0.55 * Math.cos(-0.5) + 0.1, R * 0.55 * Math.sin(-0.5) - 0.3], `r = ${n(R)}`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.5, step: 0.05, display: 'slider', start: 0 }),
  truth: ({ R }) => 1 / R,
  reveal: ({ R }) => [truthText([0, 0.45], `κ = 1/${n(R)} = ${n(1 / R)}`, 20)],
  hints: ({ R }) => [
    [ring([R, 0], 0.3)],
    [note([0, 0.45], R > 1 ? 'bigger → flatter' : 'smaller → tighter', 15)],
    [note([0, -0.45], R > 1 ? 'less than 1' : 'more than 1', 15)],
    [note([0, -0.95], `turn 2π over 2π·${n(R)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { R }) => Math.abs(p - R) < 0.03, hint: () => [note([0, -0.45], 'κ = 1/r, not r', 15)] },
    { test: (p, { R }) => Math.abs(p - 1 / (R * R)) < 0.03 && Math.abs(1 / (R * R) - 1 / R) > 0.05, hint: () => [note([0, -0.45], 'κ = 1/r, not 1/r²', 15)] },
  ],
});

/** An ellipse traced once: sketch curvature against distance travelled. */
const CC_N = 40;
function ccTable(a: number, t0: number) {
  const M = 1200, th = lin(0, 2 * PI, M + 1), sp = (t: number) => Math.hypot(a * Math.sin(t + t0), Math.cos(t + t0));
  const s: number[] = [0];
  for (let k = 1; k <= M; k++) s.push(s[k - 1]! + ((sp(th[k - 1]!) + sp(th[k]!)) / 2) * (th[k]! - th[k - 1]!));
  const P = s[M]!, kap = (t: number) => a / (a * a * Math.sin(t + t0) ** 2 + Math.cos(t + t0) ** 2) ** 1.5;
  const at = (u: number) => { let j = 0; while (j < M && s[j + 1]! < u) j++; const f = (u - s[j]!) / (s[j + 1]! - s[j]! || 1); return kap(th[j]! + f * (th[j + 1]! - th[j]!)); };
  return { P, at };
}
const CC_X = 8, CC_Y = 1.3;
const ccEllipse = defineProbe<{ a: number; t0: number }, number[]>({
  id: 'calculus.curve-curvature/ellipse-trace', concept: 'calculus.curve-curvature', pattern: 'sketch-curve', prompt: 'Sketch curvature along one lap.', difficulty: 3,
  generate: (r) => ({ a: r.pick([2, 3]), t0: r.pick([0, PI / 2]) }),
  scene: ({ a, t0 }) => {
    const { P } = ccTable(a, t0), C: V2 = [-2.6, 2.6], E = (t: number): V2 => [C[0] + 0.6 * a * Math.cos(t), C[1] + 0.6 * Math.sin(t)];
    return scene2([-4.9, -0.9, 8.7, 4.9],
      prm(E, 0, 2 * PI, 'given', 2.5), pt(E(t0), 'accent', 'start', 6), arr(E(t0 + 0.25), E(t0 + 0.45), 'accent', 2.5),
      txt([C[0], 1.4], `axes ${a} and 1`, 'fixed', 13),
      ...axes(0, 8.3, 0, 4.4), ...xticks([0, CC_X / 2, CC_X], 0, (x) => n((x / CC_X) * P, 1), 12),
      ...yticks([1, 2, 3].map((k) => k * CC_Y), 0, (y) => n(y / CC_Y), 12),
      txt([8.5, 0.1], 's', 'fixed', 14), txt([0.25, 4.65], 'κ', 'fixed', 15));
  },
  widget: ({ a }) => ({ k: 'sketch', from: 0, to: CC_X, samples: CC_N, yMin: 0, yMax: (a + 0.3) * CC_Y }),
  truth: ({ a, t0 }) => { const { P, at } = ccTable(a, t0); return lin(0, P, CC_N).map((u) => at(u) * CC_Y); },
  reveal: ({ a, t0 }) => { const { P, at } = ccTable(a, t0); return [crv((x) => at((x / CC_X) * P) * CC_Y, 0, CC_X, 'truth', 3), truthText([CC_X / 2, (a + 0.1) * CC_Y], `peaks κ = ${a}`, 15)]; },
  hints: ({ a, t0 }) => {
    const C: V2 = [-2.6, 2.6], peaks = t0 === 0 ? [0, 0.5, 1] : [0.25, 0.75], tb = ccTable(a, t0);
    return [
      [ring([C[0] + 0.6 * a, C[1]], 0.35), ring([C[0] - 0.6 * a, C[1]], 0.35)],
      [note([C[0], 3.65], 'tight ends: big κ', 14)],
      peaks.map((f) => mark([f * CC_X, a * CC_Y], 'end')),
      [crv((x) => tb.at((x / CC_X) * tb.P) * CC_Y, 0, CC_X * 0.2, 'hint', 3)],
    ];
  },
  misconceptions: [{ test: (s, { a }) => Math.max(...s) - Math.min(...s) < 0.4 * a * CC_Y, hint: () => [note([-2.6, 3.65], 'ends bend more', 14)] }],
});

/** A wave's crest: where is the centre of the best-fitting circle? */
const ccOsc = defineProbe<{ A: number; k: number; s: 1 | -1 }, V2>({
  id: 'calculus.curve-curvature/best-circle', concept: 'calculus.curve-curvature', pattern: 'place-point', prompt: 'Where is the best-fitting circle’s centre?', difficulty: 3,
  generate: (r) => { for (;;) { const A = r.pick([0.5, 0.75, 1, 1.25]), k = r.pick([0.8, 1, 1.25]), R = 1 / (A * k * k); if (R >= 0.7 && R <= 2.4) return { A, k, s: r.sign() }; } },
  scene: ({ A, k, s }) => scene2([-4.5, -3.2, 4.5, 3.2], { k: 'grid', step: 0.5, role: 'fixed' },
    crv((x) => s * A * Math.cos(k * x), -4.5, 4.5, 'given', 3), pt([0, s * A], 'accent', 'P', 7),
    txt([-2.6, -2.75 * s], `y = ${s < 0 ? '−' : ''}${n(A)} cos ${k === 1 ? '' : n(k)}x`, 'given', 18)),
  widget: ({ A, s }) => ({ k: 'point', start: [2, s * A], snap: 0.05 }),
  truth: ({ A, k, s }) => [0, s * (A - 1 / (A * k * k))],
  judge: (p, { A, k, s }) => { const R = 1 / (A * k * k), e = dist2(p, [0, s * (A - R)]); return { ok: e <= 0.12 + 0.08 * R, err: e }; },
  reveal: ({ A, k, s }) => { const R = 1 / (A * k * k); return [circ([0, s * (A - R)], R, 'truth'), truthPoint([0, s * (A - R)], `R = ${n(R, 2)}`)]; },
  hints: ({ A, k, s }) => {
    const R = 1 / (A * k * k);
    return [
      [ring([0, s * A], 0.3)],
      [nudge([0.5, s * A], [0.5, s * (A - 0.9)], 'inside the bend')],
      [circ([0, s * (A - R * 0.5)], R * 0.5, 'hint', true), circ([0, s * (A - R * 2)], R * 2, 'hint', true), note([2.6, s * 2.6], 'between these', 14)],
      [note([-2.6, -2.25 * s], `κ = ${n(A)}·${n(k)}² = ${n(A * k * k, 3)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { A, k, s }) => dist2(p, [0, s * (A + 1 / (A * k * k))]) < 0.3, hint: () => [note([2.6, 0], 'centre is inside', 15)] },
    { test: (p, { A, k, s }) => dist2(p, [0, s * (A - A * k * k)]) < 0.2 && Math.abs(A * k * k - 1 / (A * k * k)) > 0.3, hint: () => [note([2.6, 0], 'radius = 1/κ', 15)] },
  ],
});

// (continued below)
export const probes = [
  mpSquare, mpField,
  ctSketch, ctPick, ctIvt,
  scSketch, scTerms, scOdd,
  meVel, meCommute, meScale,
  pcLinear, pcWalker, pcAdd,
  miPlate, miRunning, miDisk,
  qfDraw, qfFar,
  ftSketch, ftSpeed, ftPeak,
  edWidest, edSketch, edNegate,
  spLength, spCurved, spAllowed,
  elLine, elPick, elSketch,
  alpCircle, alpDist, alpSpeed,
  ccCircle, ccEllipse, ccOsc,
];
void dot; void norm; void wrap; void det; void rot2; void scene3; void ring3; void nudge3; void note3; void scramble;
export type { El3, V3 };
