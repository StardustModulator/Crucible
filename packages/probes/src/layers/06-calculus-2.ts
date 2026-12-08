// Calculus, part 2: mixed partials, continuity, series, path chain rule, integrals over regions,
// running totals, ε–δ, wiggled paths, Euler–Lagrange, arc length, curvature, level sets,
// implicit/inverse functions, open/compact sets, homeomorphisms, smoothness, tangent planes,
// directional derivatives and change of variables. Every probe is a picture: slopes, areas,
// tangent lines and sketched curves. Truths come from @crucible/math or the small numerics below.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, n, PI, DEG, shuffled,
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
const SHEET_VIEW = [-4.9, -3.9, 4.9, 4.7] as const;   // top strip (y > 3.9) holds notes that concern no single panel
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
/** Level curves of h over [x0, x1] × [y0, y1] (marching squares), each piece mapped by T. */
function contours(h: (p: V2) => number, levels: readonly number[], x0: number, y0: number, x1: number, y1: number, T: (p: V2) => V2, role: Role, N = 28, width = 1.6): El2[] {
  const out: El2[] = [], dx = (x1 - x0) / N, dy = (y1 - y0) / N;
  for (const L of levels) for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
    const P: V2[] = [[x0 + i * dx, y0 + j * dy], [x0 + (i + 1) * dx, y0 + j * dy], [x0 + (i + 1) * dx, y0 + (j + 1) * dy], [x0 + i * dx, y0 + (j + 1) * dy]];
    const v = P.map((p) => h(p) - L), cuts: V2[] = [];
    for (let e = 0; e < 4; e++) {
      const a = v[e]!, b = v[(e + 1) % 4]!;
      if ((a < 0) !== (b < 0)) { const t = a / (a - b), p = P[e]!, q = P[(e + 1) % 4]!; cuts.push([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]); }
    }
    for (let c = 0; c + 1 < cuts.length; c += 2) out.push(seg(T(cuts[c]!), T(cuts[c + 1]!), role, width));
  }
  return out;
}
/** An amber rectangle around text, centred on `at`. */
const hbox = (at: V2, w: number, h: number): El2 => ({ k: 'polyline', closed: true, role: 'hint', width: 2.5, pts: box(at[0] - w / 2, at[1] - h / 2, at[0] + w / 2, at[1] + h / 2) });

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
  // two different products, one box: a then b on the left, b then a on the right
  reveal: ({ a, b }) => [
    truthText([-3.5, -1.95], `${a} · ${b}`, 18), truthText([3.5, -1.95], `${b} · ${a}`, 18),
    truthText([0, -3.1], `${a * b} either way`, 20)],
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

/** Coefficient c and powers as text: '3x²y', 'x³' (c = 1 hidden). */
const mono = (c: number, a: number, b: number) => `${c === 1 && (a || b) ? '' : c}${pw('x', a)}${pw('y', b)}`;
/** f = c·xᵃyᵇ + xᵐ: the x-first path is filled in; pick what the y-first path gives. */
type MpOther = { c: number; a: number; b: number; m: number; opts: string[]; kinds: string[]; answer: number };
const mpOther = defineProbe<MpOther, number>({
  id: 'calculus.mixed-partials/other-order', concept: 'calculus.mixed-partials', pattern: 'pick-picture', prompt: 'What does the other order give?', difficulty: 2,
  generate: (r) => {
    const c = r.int(1, 3), [a, b] = r.shuffle([2, 3, 4]).slice(0, 2) as [number, number], m = r.int(2, 4), k = c * a * b;
    const same = mono(k, a - 1, b - 1);
    const wrong = [mono(k, b - 1, a - 1), '0', `${same} + ${mono(m * (m - 1), m - 2, 0)}`];
    const { options, answer } = shuffled(r, same, wrong);
    const kinds = options.map((o) => (o === same ? 'same' : o === '0' ? 'zero' : o === wrong[0] ? 'swap' : 'plus'));
    return { c, a, b, m, opts: options, kinds, answer };
  },
  scene: ({ c, a, b, m }) => scene2([-5.2, -3.4, 5.2, 3.4],
    txt([0, 2.75], `f = ${mono(c, a, b)} + ${pw('x', m)}`, 'given', 26),
    txt([-3.0, 0.25], `f_x = ${mono(c * a, a - 1, b)} + ${mono(m, m - 1, 0)}`, 'given', 18),
    txt([3.2, 0.25], 'f_y = …', 'fixed', 18),
    txt([-3.0, -2.55], `f_xy = ${mono(c * a * b, a - 1, b - 1)}`, 'given', 20),
    txt([3.2, -2.55], 'f_yx = ?', 'accent', 22),
    arr([-0.7, 2.3], [-2.7, 0.8], 'given'), txt([-2.1, 1.85], '∂x', 'fixed', 16),
    arr([0.7, 2.3], [2.7, 0.8], 'given'), txt([2.1, 1.85], '∂y', 'fixed', 16),
    arr([-3.0, -0.3], [-3.0, -2.05], 'given'), txt([-2.2, -1.2], 'then ∂y', 'fixed', 15),
    arr([3.2, -0.3], [3.2, -2.05], 'given'), txt([4.0, -1.2], 'then ∂x', 'fixed', 15)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => optScene([txt([0, 0], o, 'given', 26)])) }),
  truth: ({ answer }) => answer,
  reveal: ({ c, a, b }) => [
    truthText([3.2, -0.45], `f_y = ${mono(c * b, a, b - 1)}`, 16),
    truthText([3.2, -3.05], `= ${mono(c * a * b, a - 1, b - 1)}`, 18), truthText([0, -2.55], 'same box', 16)],
  hints: ({ c, a, b, m }) => [
    [hbox([-3.0, -2.55], 3.0, 0.7)],
    [nudge([4.7, 1.7], [3.9, 0.75]), note([4.8, 2.0], 'y first', 14)],
    [note([2.2, -0.55], `${pw('x', m)} → 0`, 16)],
    [note([2.2, -0.55], `${pw('x', m)} → 0`, 16), note([2.2, -1.75], `${c * b} · ${a}`, 16)],
  ],
  misconceptions: optMis<MpOther>(4, ({ kinds }, k) => [note([0, -1.3], kinds[k] === 'swap' ? 'powers stay with x, y' : kinds[k] === 'zero' ? 'only xᵐ dies' : 'xᵐ dies under ∂y', 15)]),
});

/** f = xᵃyᵇ + c·yᵐ: the y-first path drags an extra term; the x-first path kills it at once. */
const mpEasy = defineProbe<{ a: number; b: number; c: number; m: number }, number>({
  id: 'calculus.mixed-partials/easy-order', concept: 'calculus.mixed-partials', pattern: 'count', prompt: 'What number goes in the bottom box?', difficulty: 2,
  generate: (r) => ({ a: r.int(2, 4), b: r.int(2, 4), c: r.int(2, 4), m: r.int(2, 4) }),
  scene: ({ a, b, c, m }) => scene2([-5.2, -3.4, 5.2, 3.4],
    txt([0, 2.75], `f = ${mono(1, a, b)} + ${mono(c, 0, m)}`, 'given', 26),
    txt([-3.2, 0.25], 'f_x = …', 'fixed', 18),
    txt([2.55, 0.25], `f_y = ${mono(b, a, b - 1)}`, 'given', 18), txt([4.3, 0.25], `+ ${mono(c * m, 0, m - 1)}`, 'given', 18),
    txt([0, -2.55], `f_xy = ? · ${pw('x', a - 1)}${pw('y', b - 1)}`, 'accent', 24),
    arr([-0.7, 2.3], [-2.7, 0.8], 'fixed'), txt([-2.1, 1.85], '∂x', 'fixed', 16),
    arr([0.7, 2.3], [2.7, 0.8], 'given'), txt([2.1, 1.85], '∂y', 'fixed', 16),
    arr([-2.7, -0.3], [-0.9, -2.05], 'fixed'), txt([-2.2, -1.4], 'then ∂y', 'fixed', 15),
    arr([2.7, -0.3], [0.9, -2.05], 'given'), txt([2.2, -1.4], 'then ∂x', 'fixed', 15)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ a, b }) => a * b,
  reveal: ({ a, b }) => [
    truthText([-3.2, -0.35], `f_x = ${mono(a, a - 1, b)}`, 16),
    truthText([-3.5, -1.95], `${a} · ${b}`, 18), truthText([3.5, -1.95], `${b} · ${a}`, 18), truthText([0, -3.1], 'same box', 18)],
  hints: ({ c, m }) => [
    [ring([4.35, 0.25], 0.55)],
    [nudge([-4.6, 1.5], [-3.7, 0.7]), note([-4.7, 1.8], 'x first?', 14)],
    [note([-3.2, -0.45], `${mono(c, 0, m)} → 0`, 16)],
    [note([-3.2, -0.45], `${mono(c, 0, m)} → 0`, 16), note([0, -1.3], 'then ∂y as usual', 15)],
  ],
  misconceptions: [
    { test: (p, { a, b, c, m }) => p === a * b + c * m && c * m !== 0, hint: () => [note([4.0, -1.0], 'yᵐ term has no x', 15)] },
    { test: (p, { a, b }) => p === a + b && a + b !== a * b, hint: () => [note([0, -1.3], 'multiply, not add', 16)] },
    { test: (p, { a, b }) => p === b && b !== a * b, hint: ({ a }) => [note([4.0, -1.0], `∂x brings down ${a}`, 16)] },
  ],
});

/** Vector fields (a, b) with their cross partials; gradients carry their height h. */
type GF = { a: string; b: string; f: (p: V2) => V2; ay: string; bx: string; h?: string; hf?: (p: V2) => number };
const GRAD_F: GF[] = [
  { a: 'x', b: 'y', f: ([x, y]) => [x, y], ay: '0', bx: '0', h: '(x²+y²)/2', hf: ([x, y]) => (x * x + y * y) / 2 },
  { a: 'y', b: 'x', f: ([x, y]) => [y, x], ay: '1', bx: '1', h: 'xy', hf: ([x, y]) => x * y },
  { a: 'x + y', b: 'x − y', f: ([x, y]) => [x + y, x - y], ay: '1', bx: '1', h: 'x²/2+xy−y²/2', hf: ([x, y]) => x * x / 2 + x * y - y * y / 2 },
  { a: 'x', b: '−y', f: ([x, y]) => [x, -y], ay: '0', bx: '0', h: '(x²−y²)/2', hf: ([x, y]) => (x * x - y * y) / 2 },
  { a: '2x + y', b: 'x', f: ([x, y]) => [2 * x + y, x], ay: '1', bx: '1', h: 'x²+xy', hf: ([x, y]) => x * x + x * y },
  { a: '−y', b: '−x', f: ([x, y]) => [-y, -x], ay: '−1', bx: '−1', h: '−xy', hf: ([x, y]) => -x * y },
  { a: '2xy', b: 'x²', f: ([x, y]) => [2 * x * y, x * x], ay: '2x', bx: '2x', h: 'x²y', hf: ([x, y]) => x * x * y },
  { a: 'y²', b: '2xy', f: ([x, y]) => [y * y, 2 * x * y], ay: '2y', bx: '2y', h: 'xy²', hf: ([x, y]) => x * y * y },
];
const CURL_F: GF[] = [
  { a: '−y', b: 'x', f: ([x, y]) => [-y, x], ay: '−1', bx: '1' },
  { a: 'y', b: '0', f: ([, y]) => [y, 0], ay: '1', bx: '0' },
  { a: '0', b: 'x', f: ([x]) => [0, x], ay: '0', bx: '1' },
  { a: 'x − y', b: 'x + y', f: ([x, y]) => [x - y, x + y], ay: '−1', bx: '1' },
  { a: 'y', b: '−x', f: ([x, y]) => [y, -x], ay: '1', bx: '−1' },
  { a: 'x + y', b: 'y', f: ([x, y]) => [x + y, y], ay: '1', bx: '0' },
  { a: '2y', b: 'x', f: ([x, y]) => [2 * y, x], ay: '2', bx: '1' },
  { a: 'y²', b: 'x²', f: ([x, y]) => [y * y, x * x], ay: '2y', bx: '2x' },
  { a: 'xy', b: 'xy', f: ([x, y]) => [x * y, x * y], ay: 'x', bx: 'y' },
];
const fieldStr = (F: GF) => `(${F.a}, ${F.b})`;
/** One card: the field's arrows, longest ≈ 0.6, so relative speed shows. */
function fieldCard(F: GF): Scene2 {
  const st = 0.7, pts: V2[] = [];
  for (let x = -2.8; x <= 2.81; x += st) for (let y = -1.4; y <= 1.41; y += st) pts.push([x, y]);
  const mx = Math.max(...pts.map((p) => Math.hypot(...F.f(p)))) || 1;
  return scene2([-3.2, -1.8, 3.2, 1.8], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'field', f: F.f, step: st, scale: 0.6 / mx, region: [-2.85, -1.45, 2.85, 1.45], role: 'given' });
}
/** Climb along one counter-clockwise lap of the rectangle [0, 2] × [0, 1], as if (a, b) were ∇h. */
const lapClimb = (F: GF) =>
  simpson((x) => F.f([x, 0])[0], 0, 2, 40) + simpson((y) => F.f([2, y])[1], 0, 1, 40)
  - simpson((x) => F.f([x, 1])[0], 0, 2, 40) - simpson((y) => F.f([0, y])[1], 0, 1, 40);
const MP_ROW = (k: number) => 0.9 - k * 0.8;
const MP_LAP = (p: V2): V2 => [2.0 + 1.5 * p[0], -2.3 + 1.5 * p[1]];
/** The lap picture: rectangle, the field's arrows on its sides, and the total climb. */
function lapPic(F: GF): El2[] {
  const side: V2[] = [[0.5, 0], [1, 0], [1.5, 0], [2, 0.5], [1.5, 1], [1, 1], [0.5, 1], [0, 0.5]];
  const mx = Math.max(...side.map((p) => Math.hypot(...F.f(p)))) || 1;
  return [
    { k: 'polyline', pts: box(0, 0, 2, 1).map(MP_LAP), closed: true, role: 'hint', width: 2, dash: true },
    ...side.flatMap((p) => { const d = F.f(p), l = Math.hypot(d[0], d[1]); return l < 1e-9 ? [] : [arr(MP_LAP(p), addV(MP_LAP(p), sc(d, 0.55 / mx)), 'hint', 2)]; }),
    arr(MP_LAP([2.15, 0.2]), MP_LAP([2.15, 0.8]), 'fixed', 1.5),
    note([3.5, 0.05], `lap climb ${n(lapClimb(F), 1)}`, 14),
  ];
}
const mpField = defineProbe<{ opts: GF[]; answer: number }, number>({
  id: 'calculus.mixed-partials/gradient-field', concept: 'calculus.mixed-partials', pattern: 'pick-picture', prompt: 'Which field is the slope of a height?', difficulty: 3,
  generate: (r) => {
    const good = r.pick(GRAD_F), bad = r.shuffle([...CURL_F]).slice(0, 3);
    const { options, answer } = shuffled<GF>(r, good, bad);
    return { opts: options, answer };
  },
  scene: ({ opts }) => scene2([-5.8, -3.2, 5.8, 3.2],
    txt([0, 2.65], '(a, b) = ∇h only if', 'given', 18),
    txt([0, 1.95], '∂a/∂y = ∂b/∂x', 'accent', 24),
    ...opts.flatMap((F, k) => [txt([-5.2, MP_ROW(k)], `${LET[k]}:`, 'fixed', 18), txt([-3.4, MP_ROW(k)], fieldStr(F), 'given', 20)])),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(fieldCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => {
    const F = opts[answer]!, hf = F.hf!, C: V2 = [3.6, -0.9], T = (p: V2): V2 => [C[0] + p[0], C[1] + p[1]];
    const vals = lin(-1.5, 1.5, 9).flatMap((x) => lin(-1.5, 1.5, 9).map((y) => hf([x, y])));
    const lo = Math.min(...vals), hi = Math.max(...vals), levels = lin(lo, hi, 8).slice(1, -1).map((L) => L + 0.013);
    const arrows = lin(-1.2, 1.2, 4).flatMap((x) => lin(-1.2, 1.2, 4).map((y): El2 | null => {
      const d = F.f([x, y]); return Math.hypot(d[0], d[1]) < 1e-9 ? null : arr(T([x, y]), T(addV([x, y], sc(unit(d), 0.38))), 'truth', 1.8);
    })).filter((e): e is El2 => !!e);
    return [
      truthText([-0.9, MP_ROW(answer)], `${F.ay} = ${F.bx}`, 18),
      { k: 'polyline', pts: box(-1.5, -1.5, 1.5, 1.5).map(T), closed: true, role: 'fixed', width: 1 },
      ...contours(hf, levels, -1.5, -1.5, 1.5, 1.5, T, 'truth', 24, 1.4), ...arrows,
      truthText([3.6, 0.95], `h = ${F.h}`, 16),
      truthText([-2.6, -2.7], 'a_y = h_xy = h_yx = b_x', 16),
    ];
  },
  hints: ({ opts, answer }) => {
    const wrong = [0, 1, 2, 3].filter((k) => k !== answer);
    const qr = (k: number) => note([-0.9, MP_ROW(k)], `${opts[k]!.ay} ≠ ${opts[k]!.bx}`, 16);
    return [
      [hbox([0, 1.95], 3.4, 0.75)],
      [note([-3.0, -2.35], '∂a/∂y: vary y only', 14), note([-3.0, -2.85], '∂b/∂x: vary x only', 14)],
      [qr(wrong[0]!)],
      [qr(wrong[0]!), qr(wrong[1]!)],
    ];
  },
  misconceptions: optMis<{ opts: GF[]; answer: number }>(4, ({ opts }, k) => [
    note([-0.9, MP_ROW(k)], `${opts[k]!.ay} ≠ ${opts[k]!.bx}`, 16), ...lapPic(opts[k]!), note([3.5, 0.6], 'lap climbs: no height', 14)]),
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
  reveal: ({ s0 }) => [{ ...seg([0.42, s0], [0.58, -s0], 'fixed', 1.5, true), opacity: 0.5 }, { ...pt([0.5, 0], 'fixed', undefined, 5), opacity: 0.5 },
    seg([0, s0], [1, s0], 'truth', 3.5), truthText([0.5, s0 * 0.55], `f = ${s0 > 0 ? '+1' : '−1'} always`, 16)],
  hints: ({ s0 }) => [
    [ring([0, s0], 0.12)],
    [note([0.5, -s0 * 0.45], 'no jumps allowed', 15)],
    [...shade(box(0, s0 - 0.2, 0.35, s0 + 0.2), 'hint'), seg([0, s0], [0.35, s0], 'hint', 3)],
    [seg([0.42, s0], [0.58, -s0], 'hint', 2.5, true), pt([0.5, 0], 'hint', undefined, 7), note([0.72, 0.16 * s0], 'can’t be 0', 15)],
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
      [note([0, 4.25], 'pen never lifts', 16)],
      [...strike(wrong[0]!)],
      [ring(at(wrong[1]!), 0.5), ring(at(wrong[2]!), 0.5)],
    ];
  },
  misconceptions: optMis(4, ({ kinds, cs, as, x0s }, k) => {
    const b = addV(SHEET[k]!, ctBreak(kinds[k]!, cs[k]!, as[k]!, x0s[k]!));
    return [ring(b, 0.5), note([b[0], SHEET[k]![1] + (b[1] > SHEET[k]![1] ? -1.45 : 1.3)], kinds[k] === 'pole' ? 'it blows up' : 'pen lifts here', 16)];
  }),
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
/** Sketch a 2-, 3- or 4-term partial sum against the true wave, out to where it visibly breaks away;
 *  sometimes over [−L, L] so the odd (spin) or even (mirror) symmetry of the powers shows too. */
const SC_COMBOS: readonly ['sin' | 'cos', number, number][] = (['sin', 'cos'] as const).flatMap((fn) => [2, 3, 4].flatMap((N) => [2.5, 3, 3.5, 4]
  .filter((L) => Math.abs(tsum(fn, N)(L) - (fn === 'sin' ? Math.sin(L) : Math.cos(L))) >= 0.6).map((L): ['sin' | 'cos', number, number] => [fn, N, L])));
const scTol = (lo: number, hi: number) => Math.max(0.3, 0.05 * (hi - lo));
const scSketch = defineProbe<{ fn: 'sin' | 'cos'; N: number; L: number; from: number; lo: number; hi: number }, number[]>({
  id: 'calculus.sin-cos-series/partial-sum', concept: 'calculus.sin-cos-series', pattern: 'sketch-curve', prompt: 'Sketch the partial sum shown.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [fn, N, L] = r.pick(SC_COMBOS), from = r.pick([0, 0, -L]);
      const ys = lin(from, L, 80).map(tsum(fn, N)), lo = Math.floor(Math.min(-1.2, ...ys) * 2) / 2 - 0.3, hi = Math.ceil(Math.max(1.2, ...ys) * 2) / 2 + 0.3;
      // the true wave itself must fail clearly: the sketch has to show where the polynomial breaks away
      const xs = lin(from, L, SC_N);
      if (rmsOf(xs.map(tsum(fn, N)), xs.map(fn === 'sin' ? Math.sin : Math.cos)) > 1.5 * scTol(lo, hi)) return { fn, N, L, from, lo, hi };
    }
  },
  scene: ({ fn, N, L, from, lo, hi }) => {
    const ystep = hi - lo > 7 ? 2 : 1, yt = lin(Math.ceil(lo / ystep), Math.floor(hi / ystep), Math.floor(hi / ystep) - Math.ceil(lo / ystep) + 1).map((k) => k * ystep).filter((y) => y !== 0);
    return scene2([from - 0.7, lo - 0.3, L + 0.7, hi + 0.9],
      ...axes(from - 0.1, L + 0.3, lo, hi), ...xticks([-4, -3, -2, -1, 1, 2, 3, 4].filter((x) => x >= from - 1e-9 && x <= L + 1e-9), 0), ...yticks(yt, 0),
      crv(fn === 'sin' ? Math.sin : Math.cos, from, L, 'fixed', 2, true), txt([L - 0.35, scWave(fn)(L) + (scWave(fn)(L) > 0 ? 0.35 : -0.4)], `${fn} θ`, 'fixed', 14),
      txt([(from + L) / 2, hi + 0.5], tsumStr(fn, N), 'accent', 20));
  },
  widget: ({ L, from, lo, hi }) => ({ k: 'sketch', from, to: L, samples: SC_N, yMin: lo, yMax: hi }),
  truth: ({ fn, N, L, from }) => lin(from, L, SC_N).map(tsum(fn, N)),
  judge: (p, { fn, N, L, from, lo, hi }) => { const e = rmsOf(p, lin(from, L, SC_N).map(tsum(fn, N))); return { ok: e <= scTol(lo, hi), err: e }; },
  reveal: ({ fn, N, L, from }) => [crv(tsum(fn, N), from, L, 'truth', 3), truthPoint([L, tsum(fn, N)(L)], n(tsum(fn, N)(L), 1)),
    ...(from < 0 ? [truthText([from + 0.9, tsum(fn, N)(from) + (tsum(fn, N)(from) > 0 ? -0.5 : 0.5)], fn === 'sin' ? 'spun copy' : 'mirror copy', 14)] : [])],
  hints: ({ fn, N, L }) => {
    const p = tsum(fn, N), end = p(L), lastSign = (N - 1) % 2 ? -1 : 1;
    return [
      [ring([0, p(0)], 0.3)],
      [note([0.9, p(0.6) + 0.55], `hugs ${fn} early`, 14)],
      [nudge([L - 0.6, Math.max(-0.5, Math.min(0.5, end * 0.3))], [L - 0.6, Math.max(-0.5, Math.min(0.5, end * 0.3)) + lastSign * 1.0], lastSign > 0 ? 'last term: up' : 'last term: down')],
      [crv(p, 0, L * 0.6, 'hint', 3)],
    ];
  },
  misconceptions: [
    { test: (s, { fn, L, from, lo, hi }) => rmsOf(s, lin(from, L, SC_N).map(fn === 'sin' ? Math.sin : Math.cos)) < scTol(lo, hi), hint: () => [note([1.4, -0.6], 'a polynomial escapes', 15)] },
    { test: (s, { fn, N, L, from, lo, hi }) => from < 0 && rmsOf(s.slice(SC_N >> 1), lin(0, L, SC_N - (SC_N >> 1)).map(tsum(fn, N))) < scTol(lo, hi),
      hint: ({ fn }) => [note([-1.4, 0.8], fn === 'sin' ? 'odd powers: spin' : 'even powers: mirror', 15)] },
  ],
});

/** How many terms of the series until it is within 0.01? */
const SC_TH: readonly [number, string][] = [[1, '1'], [PI / 2, 'π/2'], [2, '2'], [3, '3'], [PI, 'π']];
const scTermsNeeded = (fn: 'sin' | 'cos', th: number) => { const t = fn === 'sin' ? Math.sin(th) : Math.cos(th); for (let N = 1; N < 12; N++) if (Math.abs(tsum(fn, N)(th) - t) <= 0.01) return N; return 12; };
/** Size of term j + 1 (j = 0, 1, …) of the sin/cos series at θ. */
const scTk = (fn: 'sin' | 'cos', th: number, j: number) => { const k = 2 * j + (fn === 'sin' ? 1 : 0); return th ** k / fact(k); };
/** Bar height for a term size on a log strip: 1 → 1.4, 0.01 → 0.7, 0.0001 → 0. */
const scLogH = (v: number) => Math.max(0.05, (Math.log10(v) + 4) * 0.35);
const scLims = (fn: 'sin' | 'cos', th: number) => {
  const S = [1, 2, 3].map((N) => tsum(fn, N)(th));
  return { S, lo: Math.min(-1.3, ...S) - 0.4, hi: Math.max(1.3, ...S) + 0.9 };
};
const scTerms = defineProbe<{ fn: 'sin' | 'cos'; th: number; lab: string }, number>({
  id: 'calculus.sin-cos-series/terms-needed', concept: 'calculus.sin-cos-series', pattern: 'count', prompt: 'How many terms until within 0.01?', difficulty: 3,
  generate: (r) => { const [th, lab] = r.pick(SC_TH); return { fn: r.pick(['sin', 'cos'] as const), th, lab }; },
  scene: ({ fn, th, lab }) => {
    const target = fn === 'sin' ? Math.sin(th) : Math.cos(th), { S, lo, hi } = scLims(fn, th), yb = lo - 2.7;
    return scene2([-0.9, yb - 0.45, 8.8, hi + 0.2],
      seg([0.4, lo - 0.1], [8.4, lo - 0.1], 'fixed', 1.4), ...xticks([1, 2, 3, 4, 5, 6, 7, 8], lo - 0.1, (x) => String(x), 13, 0.3),
      Math.abs(target) >= 0.3 && seg([0.4, 0], [8.4, 0], 'fixed', 1, true), Math.abs(target) >= 0.3 && txt([0.1, 0], '0', 'fixed', 12),
      txt([4.4, lo - 0.8], 'terms used', 'fixed', 13),
      seg([0.4, target], [8.4, target], 'accent', 2, true), txt([8.1, target + 0.3], `${fn} ${lab}`, 'accent', 14),
      ...S.map((y, k) => pt([k + 1, y], 'given', undefined, 7)),
      ...S.slice(1).map((y, k) => seg([k + 1, S[k]!], [k + 2, y], 'given', 1.5)),
      txt([4.4, hi - 0.3], `${fn} series at θ = ${lab}`, 'given', 18),
      // log strip of term sizes: the first three are given
      seg([0.4, yb], [8.4, yb], 'fixed', 1.2), seg([0.4, yb + scLogH(0.01)], [8.4, yb + scLogH(0.01)], 'fixed', 1.2, true), txt([-0.35, yb + scLogH(0.01)], '0.01', 'fixed', 12),
      txt([-0.35, yb + 1.45], 'size', 'fixed', 12),
      ...[0, 1, 2].map((j): El2 => ({ k: 'bar', x: j + 1, h: scLogH(scTk(fn, th, j)), w: 0.38, y0: yb, role: 'given' })));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ fn, th }) => scTermsNeeded(fn, th),
  reveal: ({ fn, th }) => {
    const N = scTermsNeeded(fn, th), { lo } = scLims(fn, th), yb = lo - 2.7;
    return [...Array.from({ length: N }, (_, k) => pt([k + 1, tsum(fn, k + 1)(th)], 'truth', undefined, 6)), truthText([N, tsum(fn, N)(th) - 0.5], `${N} terms`, 16),
      ...Array.from({ length: N + 1 }, (_, j): El2 => ({ k: 'bar', x: j + 1, h: scLogH(scTk(fn, th, j)), w: 0.38, y0: yb, role: 'truth', opacity: j === N ? 1 : 0.45 })),
      truthText([N + 1, yb + scLogH(scTk(fn, th, N)) + 0.3], n(scTk(fn, th, N), 3), 12)];
  },
  hints: ({ fn, th }) => {
    const target = fn === 'sin' ? Math.sin(th) : Math.cos(th), N = scTermsNeeded(fn, th), { lo, hi } = scLims(fn, th), yb = lo - 2.7;
    const bar = seg([0.4, yb + scLogH(0.01)], [8.4, yb + scLogH(0.01)], 'hint', 2, true);
    return [
      [ring([8, target], 0.4)],
      [note([5.5, target + 0.9], 'error ≈ next term', 15)],
      [note([5.5, target - 0.8], `between ${Math.max(1, N - 2)} and ${N + 2}`, 15), bar],
      [...[N - 1, N].map((j, q) => note([7.5, hi - 0.9 - q * 0.55], `term ${j + 1} ≈ ${n(scTk(fn, th, j), 4)}`, 14)), bar],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === scTermsNeeded(i.fn, i.th) - 1, hint: () => [note([5.5, -0.3], 'still off by > 0.01', 15)] },
    { test: (p, i) => p <= 3 && p !== scTermsNeeded(i.fn, i.th), hint: () => [note([5.5, -0.3], 'dots still swing', 15)] },
  ],
});

/** Odd powers make an odd graph: point-symmetric through the origin. Pick every card built from odd powers only. */
type ScKind = 'odd' | 'even' | 'mixed';
const SC_POOL: readonly { s: string; f: (t: number) => number; kind: ScKind }[] = [
  { s: 'θ − θ³/6', f: (t) => t - t ** 3 / 6, kind: 'odd' },
  { s: 'θ³/6 − θ', f: (t) => t ** 3 / 6 - t, kind: 'odd' },
  { s: 'θ − θ³/2', f: (t) => t - t ** 3 / 2, kind: 'odd' },
  { s: 'θ³/4', f: (t) => t ** 3 / 4, kind: 'odd' },
  { s: 'θ − θ⁵/20', f: (t) => t - t ** 5 / 20, kind: 'odd' },
  { s: '1 − θ²/2', f: (t) => 1 - t ** 2 / 2, kind: 'even' },
  { s: 'θ²/2 − θ⁴/12', f: (t) => t ** 2 / 2 - t ** 4 / 12, kind: 'even' },
  { s: 'θ²/3 − 1', f: (t) => t ** 2 / 3 - 1, kind: 'even' },
  { s: '1 − θ⁴/8', f: (t) => 1 - t ** 4 / 8, kind: 'even' },
  { s: 'θ + θ²/2', f: (t) => t + t ** 2 / 2, kind: 'mixed' },
  { s: '1 + θ − θ³/6', f: (t) => 1 + t - t ** 3 / 6, kind: 'mixed' },
  { s: 'θ − θ²/2', f: (t) => t - t ** 2 / 2, kind: 'mixed' },
  { s: 'θ³/6 + θ²/4', f: (t) => t ** 3 / 6 + t ** 2 / 4, kind: 'mixed' },
];
const scOddPic = (k: number): El2[] => [...axes(-2.1, 2.1, -1.6, 1.6), crv(clampF(SC_POOL[k]!.f, -1.7, 1.7), -2, 2, 'given', 3), pt([0, 0], 'fixed', undefined, 3)];
const SC_O: V2 = [-1.7, -0.1];
const scO = (p: V2): V2 => [SC_O[0] + p[0], SC_O[1] + p[1]];
const SC_ROW = (k: number) => 1.25 - k * 0.7;
const scOdd = defineProbe<{ cards: number[]; truth: number[] }, number[]>({
  id: 'calculus.sin-cos-series/odd-powers', concept: 'calculus.sin-cos-series', pattern: 'pick-picture', prompt: 'Which graphs use only odd powers?', difficulty: 2,
  generate: (r) => {
    const idx = (kind: ScKind) => SC_POOL.flatMap((e, k) => (e.kind === kind ? [k] : []));
    const nOdd = r.pick([1, 2]), odd = r.shuffle(idx('odd')).slice(0, nOdd);
    const others = [r.pick(idx('even')), r.pick(idx('mixed'))];
    const rest = r.shuffle([...idx('even'), ...idx('mixed')].filter((k) => !others.includes(k))).slice(0, 2 - nOdd);
    const cards = r.shuffle([...odd, ...others, ...rest]);
    return { cards, truth: cards.flatMap((c, k) => (SC_POOL[c]!.kind === 'odd' ? [k] : [])) };
  },
  scene: () => scene2([-4.2, -2.1, 4.2, 2.3],
    seg(scO([-2.4, 0]), scO([2.4, 0]), 'fixed', 1.6), seg(scO([0, -1.7]), scO([0, 1.7]), 'fixed', 1.6),
    pt(scO([1.3, 0.9]), 'given', '(θ, f)', 7), pt(scO([-1.3, -0.9]), 'given', '(−θ, ?)', 7),
    txt([2.4, 1.95], 'odd powers only?', 'given', 16)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => optScene(scOddPic(c))) }),
  truth: ({ truth }) => truth,
  reveal: ({ cards, truth }) => [
    seg(scO([1.3, 0.9]), scO([-1.3, -0.9]), 'truth', 2.5, true), truthText(scO([0.2, -1.55]), 'f(−θ) = −f(θ)', 16),
    ...cards.map((c, k) => (truth.includes(k) ? truthText([2.6, SC_ROW(k)], `${LET[k]}: ${SC_POOL[c]!.s}`, 16) : txt([2.6, SC_ROW(k)], `${LET[k]}: ${SC_POOL[c]!.s}`, 'fixed', 15)))],
  hints: ({ truth }) => [
    [ring(SC_O, 0.35)],
    [note([2.6, 0.9], '(−θ)³ = −θ³', 16)],
    [{ k: 'arc', c: SC_O, r: Math.hypot(1.3, 0.9), a0: Math.atan2(0.9, 1.3), a1: Math.atan2(0.9, 1.3) + PI, role: 'hint', width: 2.5 }, note([2.6, 0.2], 'spin 180° about 0', 14)],
    [note([2.6, -0.5], 'even powers: mirror', 14), note([2.6, -1.2], truth.length === 1 ? 'exactly one card' : 'exactly two cards', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => SC_POOL[cards[k]!]!.kind === 'even'), hint: () => [note([2.6, -1.75], 'mirror shape: even powers', 14)] },
    { test: (p, { cards }) => p.some((k) => SC_POOL[cards[k]!]!.f(0) !== 0 && SC_POOL[cards[k]!]!.kind === 'mixed'), hint: () => [note([2.6, -1.75], 'spins about (0, 1), not 0', 14)] },
    { test: (p, { cards }) => p.some((k) => SC_POOL[cards[k]!]!.kind === 'mixed'), hint: () => [note([2.6, -1.75], 'no spin about 0', 14)] },
    { test: (p, { truth }) => p.length < truth.length && p.every((k) => truth.includes(k)), hint: () => [note([2.6, -1.75], 'another one spins too', 14)] },
  ],
});

/** The series so far is drawn against the true wave: which term comes next? Each card shows one candidate
 *  term and its own graph; the gap between the wave and the sum so far shows which way and how far it must pull. */
type ScNext = 'right' | 'sign' | 'power' | 'fact';
const SC_L = 3.5;
/** Candidate term after N terms of the sin/cos series: the true one, flipped sign, one power too low, k instead of k!. */
function scTerm(fn: 'sin' | 'cos', N: number, kind: ScNext): { f: (t: number) => number; s: string } {
  const k0 = 2 * N + (fn === 'sin' ? 1 : 0), sg = N % 2 ? -1 : 1;
  const k = kind === 'power' ? k0 - 1 : k0, s = kind === 'sign' ? -sg : sg, d = kind === 'fact' ? k : fact(k);
  return { f: (t) => (s * t ** k) / d, s: `${s < 0 ? '−' : '+'} θ${sup(k)}/${k}${kind === 'fact' ? '' : '!'}` };
}
const scWave = (fn: 'sin' | 'cos') => (fn === 'sin' ? Math.sin : Math.cos);
const scNextCard = (fn: 'sin' | 'cos', N: number, kind: ScNext): El2[] => {
  const { f, s } = scTerm(fn, N, kind), X = (t: number) => -1.9 + (t * 3.8) / SC_L;
  return [seg([-1.95, 0], [1.95, 0], 'fixed', 1.4), seg([-1.9, -1.5], [-1.9, 1.5], 'fixed', 1.4),
    prm((t) => [X(t), Math.max(-1.5, Math.min(1.5, 0.4 * f(t)))], 0, SC_L, 'given', 3),
    txt([-0.6, f(SC_L) > 0 ? -0.9 : 0.9], s, 'accent', 22)];
};
const scNext = defineProbe<{ fn: 'sin' | 'cos'; N: number; opts: ScNext[]; answer: number }, number>({
  id: 'calculus.sin-cos-series/next-term', concept: 'calculus.sin-cos-series', pattern: 'pick-picture', prompt: 'Which term comes next?', difficulty: 2,
  generate: (r) => {
    const { options, answer } = shuffled<ScNext>(r, 'right', ['sign', 'power', 'fact']);
    return { fn: r.pick(['sin', 'cos'] as const), N: r.pick([2, 3]), opts: options, answer };
  },
  scene: ({ fn, N }) => {
    const w = scWave(fn), p = clampF(tsum(fn, N), -2.9, 2.9);
    return scene2([-0.7, -3.3, SC_L + 0.8, 3.6],
      ...shade([...lin(0, SC_L, 40).map((t): V2 => [t, w(t)]), ...lin(SC_L, 0, 40).map((t): V2 => [t, p(t)])], 'accent'),
      ...axes(-0.1, SC_L + 0.3, -3, 3), ...xticks([1, 2, 3], 0), ...yticks([-2, -1, 1, 2], 0),
      crv(w, 0, SC_L, 'fixed', 2, true), txt([SC_L + 0.42, w(SC_L)], `${fn} θ`, 'fixed', 14),
      crv(p, 0, SC_L, 'given', 3), txt([SC_L / 2, 3.25], `${fn} θ ≈ ${tsumStr(fn, N)} + ?`, 'accent', 20));
  },
  widget: ({ fn, N, opts }) => ({ k: 'choice', options: opts.map((o) => optScene(scNextCard(fn, N, o))) }),
  truth: ({ answer }) => answer,
  reveal: ({ fn, N }) => [crv(clampF(tsum(fn, N + 1), -2.9, 2.9), 0, SC_L, 'truth', 3),
    truthText([2.4, 2.45], `next: ${scTerm(fn, N, 'right').s}`, 18)],
  hints: ({ fn, N }) => {
    const w = scWave(fn), p = clampF(tsum(fn, N), -2.9, 2.9), tg = N === 2 ? 2.5 : 3.2;
    return [
      [nudge([tg, p(tg)], [tg, w(tg)], 'fill the gap')],
      [note([1.0, -2.2], fn === 'sin' ? 'odd powers only' : 'even powers only', 15)],
      [note([1.0, -2.75], 'signs take turns', 15)],
      [note([0.9, 2.55], 'divide by k!', 15), crv(clampF(tsum(fn, N + 1), -2.9, 2.9), 0, SC_L * 0.6, 'hint', 3)],
    ];
  },
  misconceptions: optMis(4, ({ fn, N, opts }, k) => {
    const o = opts[k]!, w = scTerm(fn, N, o), p = tsum(fn, N);
    return [crv(clampF((t) => p(t) + w.f(t), -2.9, 2.9), 0, SC_L, 'hint', 2.5, true),
      note([1.0, -1.6], o === 'sign' ? 'signs take turns' : o === 'power' ? (fn === 'sin' ? 'odd powers only' : 'even powers only') : 'divide by k!', 15)];
  }),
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
    { test: (p, i) => dist2(subV(p, meQ(i)), sc(mv(ME_AS[i.a]!.A, i.p0), i.w)) < 0.3 && dist2(subV(p, meQ(i)), meV(i)) > 0.3, hint: (i) => [ring(i.p0, 0.3), note([2.4, -3.4], 'use current point', 14)] },
    { test: (p, i) => i.w !== 1 && dist2(subV(p, meQ(i)), mv(ME_AS[i.a]!.A, meQ(i))) < 0.3 && dist2(subV(p, meQ(i)), meV(i)) > 0.3, hint: (i) => [note([2.4, -3.4], `don’t forget θ̇ = ${n(i.w)}`, 14)] },
    { test: (p, i) => dist2(subV(p, meQ(i)), sc(meV(i), -1)) < 0.3, hint: (i) => [note([2.4, -3.4], i.w < 0 ? 'θ̇ < 0: backwards' : 'θ̇ > 0: forwards', 14)] },
  ],
});

/** A e^(Aθ)p versus e^(Aθ)A p: which picture shows both? */
type MeOpt = 'same' | 'start' | 'flip' | 'quarter';
const meCommutePic = (i: MeI, kind: MeOpt, s = 1): El2[] => {
  const q = meQ(i), v = mv(ME_AS[i.a]!.A, q);
  const w: V2 = kind === 'same' ? v : kind === 'start' ? mv(ME_AS[i.a]!.A, i.p0) : kind === 'flip' ? sc(v, -1) : perp(v);
  return [GRID, mePath(i), pt(q, 'given', undefined, 6), arr(q, addV(q, v), 'given', 5), arr(q, addV(q, w), 'accent', 3)].map((e) => place(e, [0, 0], s));
};
/** A card zoomed onto q, so the two arrows are big enough to compare. */
const meCard = (i: MeI, kind: MeOpt): Scene2 => { const q = meQ(i); return scene2([q[0] - 3.2, q[1] - 2.1, q[0] + 3.2, q[1] + 2.1], ...meCommutePic(i, kind)); };
const meCommute = defineProbe<MeI & { opts: MeOpt[]; answer: number }, number>({
  id: 'calculus.matrix-exp-derivative/order-free', concept: 'calculus.matrix-exp-derivative', pattern: 'pick-picture', prompt: 'Which picture shows both velocity formulas?', difficulty: 3,
  generate: (r) => {
    let i = meGen(r); while (dist2(i.p0, meQ(i)) < 0.6 || i.a === 3) i = meGen(r);
    const { options, answer } = shuffled<MeOpt>(r, 'same', ['start', 'flip', 'quarter']);
    return { ...i, w: 1, opts: options, answer };
  },
  scene: (i) => scene2([-4, -4, 4, 4], ...meBase(i),
    arr([0.8, -3.0], [1.7, -3.0], 'given', 2.5), txt([2.8, -3.0], 'Ae^(Aθ)p', 'given', 15),
    arr([0.8, -3.55], [1.7, -3.55], 'accent', 2), txt([2.8, -3.55], 'e^(Aθ)Ap', 'accent', 15), txt([2.6, 3.5], 'θ̇ = 1', 'given', 18)),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => meCard(i, o)) }),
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
  // start across the old arrow, not on its labelled tip
  widget: (i) => { const q = meQ(i), v = meV(i); return { k: 'vector', from: q, start: addV(q, sc(unit(perp(v)), 1.0)), snap: 0.1 }; },
  truth: (i) => addV(meQ(i), sc(meV(i), i.k)),
  tolerance: 0.25,
  reveal: (i) => [truthArrow(meQ(i), addV(meQ(i), sc(meV(i), i.k)), `${n(i.k)} × v`)],
  hints: (i) => {
    const q = meQ(i), v = meV(i), d = unit(v);
    return [
      [ring(addV(q, v), 0.35)],
      [note([2.4, -3.4], i.k < 0 ? 'direction flips' : 'same direction', 15)],
      [hseg(subV(q, sc(d, 3.2)), addV(q, sc(d, 3.2)))],
      // marks every half of v, out past the answer, so ½v is marked too
      lin(0.5, Math.abs(i.k) + 1, 2 * Math.abs(i.k) + 2).map((m) => mark(addV(q, sc(v, m * Math.sign(i.k))))),
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(i.k) !== 1 && dist2(p, addV(meQ(i), sc(meV(i), i.k * Math.abs(i.k)))) < 0.25 && dist2(p, addV(meQ(i), sc(meV(i), i.k))) > 0.25, hint: () => [note([2.4, -3.4], 'linear in θ̇', 14)] },
    { test: (p, i) => dist2(p, addV(meQ(i), meV(i))) < 0.25, hint: (i) => [note([2.4, -3.4], `θ̇ is now ${n(i.k)}`, 15)] },
  ],
});

// ═════════════ calculus.path-chain-rule ═════════════
/** f = ax + by; x and y move at given rates: how fast does f change? Contours of f are numbered, so f at the
 *  arrow's tip (one second later) can be read off: f is linear, so that value is ḟ. */
type PcLin = { a: number; b: number; u: number; w: number };
/** Where to print the label of contour f = c: the point of that line farthest along it still inside the label box. */
const pcLabelAt = ({ a, b }: PcLin, c: number): V2 | null => {
  const g = unit([a, b]), t = perp(g), m = Math.hypot(a, b), base = sc(g, c / m);
  const inside = (p: V2) => Math.abs(p[0]) < 3.85 && p[1] > -2.95 && p[1] < 2.2;
  for (let s = 7; s >= -7; s -= 0.05) { const q = addV(base, sc(t, s)); if (inside(q)) return q; }
  return null;
};
const pcLevels = ({ a, b }: PcLin) => { const m = Math.hypot(a, b), every = 2 * Math.ceil((0.9 * m) / 2); return lin(-20, 20, 21).filter((c) => c !== 0 && c % every === 0); };
const pcLinear = defineProbe<PcLin, number>({
  id: 'calculus.path-chain-rule/two-rates', concept: 'calculus.path-chain-rule', pattern: 'set-value', prompt: 'How fast is f changing?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.sign() * r.int(1, 4), b = r.sign() * r.int(1, 4), u = r.sign() * r.int(1, 2), w = r.sign() * r.int(1, 2);
      if (a * u + b * w !== 0) return { a, b, u, w };
    }
  },
  scene: (i) => {
    const { a, b, u, w } = i, g = unit([a, b]), t = perp(g), m = Math.hypot(a, b);
    return scene2([-4.2, -3.2, 4.2, 3.2], GRID,
      ...pcLevels(i).map((c) => prm((s) => addV(sc(g, c / m), sc(t, s)), -7, 7, 'fixed', 1.2, true)),
      prm((s) => sc(t, s), -7, 7, 'fixed', 1.8),
      ...[0, ...pcLevels(i)].flatMap((c) => { const q = pcLabelAt(i, c); return q ? [txt(q, `f = ${n(c)}`, 'fixed', 11)] : []; }),
      pt([0, 0], 'given', undefined, 7),
      arr([0, 0], [u, w], 'accent', 3.5, `(ẋ, ẏ) = (${n(u)}, ${n(w)})`),
      txt([0, 2.75], `f = ${linStr(a, b)}`, 'given', 24));
  },
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b, u, w }) => a * u + b * w,
  reveal: ({ a, b, u, w }) => {
    const g = unit([a, b]), t = perp(g), m = Math.hypot(a, b), c = a * u + b * w;
    return [prm((s) => addV(sc(g, c / m), sc(t, s)), -7, 7, 'truth', 2.5), pt([u, w], 'truth', undefined, 8), truthText([u - 1.0 * Math.sign(u), w + 0.4 * Math.sign(w)], `f = ${n(c)}`, 16),
      truthText([0, -2.7], `${n(a)}·${n(u)} + ${n(b)}·${n(w)} = ${n(c)}`, 22)];
  },
  hints: ({ a, b, u, w }) => [
    [ring([u, w], 0.45)],
    [note([0, -2.0], 'ḟ = f_x·ẋ + f_y·ẏ', 18)],
    [note([0, -2.65], `f_x = ${n(a)}, f_y = ${n(b)}`, 16)],
    [arr([0, 0], [u, 0], 'hint', 3), note([u / 2, w > 0 ? -0.4 : 0.4], `${n(a)}·${n(u)}`, 15),
      arr([u, 0], [u, w], 'hint', 3), note([u + (u > 0 ? 0.65 : -0.65), w / 2], `${n(b)}·${n(w)}`, 15)],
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
/** Velocity of the tip per unit rate of each joint (the Jacobian's columns). */
const pcJs = (i: PcArm): [V2, V2] => { const [, e, tip] = pcPts(i); return [perp(tip), perp(subV(tip, e))]; };
const pcAdd = defineProbe<PcArm, V2>({
  id: 'calculus.path-chain-rule/add-velocities', concept: 'calculus.path-chain-rule', pattern: 'place-vector', prompt: 'Both joints turn: draw the tip velocity.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { t1: r.pick([20, 35, 50, 70]) * DEG, t2: r.pick([-70, -45, 45, 70, 90]) * DEG, w1: r.pick([-0.5, 0.5, 1.5]), w2: r.pick([-1, 0.5, 1.5]) };
      const tip = pcPts(i)[2], [v1, v2] = pcVs(i), [J1, J2] = pcJs(i), s = addV(v1, v2);
      const end = addV(tip, s), pts = [addV(tip, v1), addV(tip, v2), end, addV(tip, J1), addV(tip, J2)];
      if (Math.hypot(...s) > 0.6 && Math.hypot(...v1) > 0.5 && dist2(s, addV(J1, J2)) > 0.6 && pts.every((p) => p[0] > -3.1 && p[0] < 5.2 && p[1] > -0.8 && p[1] < 5.4)) return i;
    }
  },
  scene: (i) => {
    const [b, e, tip] = pcPts(i), [J1, J2] = pcJs(i);
    return scene2([-3.4, -1.0, 5.4, 5.6], GRID,
      { k: 'arm', pts: [b, e, tip], role: 'given' },
      { ...arr(tip, addV(tip, J1), 'x', 2.5, 'per θ̇₁ = 1'), opacity: 0.6 }, { ...arr(tip, addV(tip, J2), 'y', 2.5, 'per θ̇₂ = 1'), opacity: 0.6 },
      txt([-2.0, 5.1], `θ̇₁ = ${n(i.w1)}, θ̇₂ = ${n(i.w2)}`, 'accent', 15));
  },
  widget: (i) => { const tip = pcPts(i)[2]; return { k: 'vector', from: tip, start: [tip[0] + 0.5, tip[1] - 0.5], snap: 0.1 }; },
  truth: (i) => { const tip = pcPts(i)[2], [v1, v2] = pcVs(i); return addV(tip, addV(v1, v2)); },
  tolerance: 0.3,
  reveal: (i) => {
    const tip = pcPts(i)[2], [v1, v2] = pcVs(i), end = addV(tip, addV(v1, v2));
    return [seg(tip, addV(tip, v1), 'truth', 2, true), seg(addV(tip, v1), end, 'truth', 2, true), seg(tip, addV(tip, v2), 'truth', 2, true), seg(addV(tip, v2), end, 'truth', 2, true),
      truthArrow(tip, end, 'J θ̇')];
  },
  hints: (i) => {
    const tip = pcPts(i)[2], [v1, v2] = pcVs(i);
    return [
      [ring(tip, 0.4)],
      [note([-1.8, 4.5], 'scale, then add', 15)],
      [arr(tip, addV(tip, v1), 'hint', 2.5, `${n(i.w1)}× joint 1`)],
      [arr(tip, addV(tip, v1), 'hint', 2.5), arr(addV(tip, v1), addV(addV(tip, v1), v2), 'hint', 2.5, `${n(i.w2)}× joint 2`), note([-1.8, 4.0], 'tip-to-tail', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const tip = pcPts(i)[2], [J1, J2] = pcJs(i); return dist2(p, addV(tip, addV(J1, J2))) < 0.3; }, hint: () => [note([-1.8, 4.5], 'times each rate', 15)] },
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
    return scene2([-1.4, -1.6, L + 4.0, L + 1.3], GRID,
      ...Array.from({ length: N }, (_, k) => shade(box((k * L) / N, 0, ((k + 1) * L) / N, L), 'accent', 1 + (5 * (a + (b * (k + 0.5) * L) / N)) / top)).flat(),
      { k: 'polyline', pts: box(0, 0, L, L), closed: true, role: 'given', width: 2 },
      txt([0, -0.45], `ρ = ${a}`, 'given', 15), txt([L, -0.45], `ρ = ${top}`, 'given', 15),
      txt([L / 2, L + 0.65], `ρ = ${a ? `${a} + ` : ''}${b === 1 ? '' : b}x`, 'accent', 22),
      txt([-0.6, L / 2], `${L}`, 'fixed', 16), txt([L / 2, -1.35], `side ${L}`, 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ a, b, L }) => a * L * L + (b * L ** 3) / 2,
  // three slices of width L/3: ρ is linear, so ρ at each slice's middle × its area adds up to M exactly
  reveal: ({ a, b, L }) => {
    const w = L / 3, ms = [0, 1, 2].map((k) => (a + b * (k + 0.5) * w) * L * w);
    return [
      ...[0, 1, 2].flatMap((k) => [{ k: 'polyline', pts: box(k * w, 0, (k + 1) * w, L), closed: true, role: 'truth', width: 2.5 } as El2, truthText([(k + 0.5) * w, L * 0.25], n(ms[k]!, 2), 15)]),
      truthText([L + 2.2, L / 2 - 1.3], `sum: M = ${n(a * L * L + (b * L ** 3) / 2)}`, 18)];
  },
  hints: ({ a, b, L }) => [
    [ring([L - 0.2, L / 2], 0.5), ring([0.2, L / 2], 0.5)],
    [note([L + 2.2, L / 2 + 0.9], 'mass = ρ × area', 16)],
    [note([L + 2.2, L / 2 + 0.3], `${a * L * L} < M < ${(a + b * L) * L * L}`, 16)],
    [seg([L / 2, 0], [L / 2, L], 'hint', 3), note([L + 2.2, L / 2 - 0.3], `ρ at middle: ${n(a + (b * L) / 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { a, b, L }) => p === (a + b * L) * L * L, hint: ({ L }) => [note([L + 2.2, L / 2 - 0.9], 'left is lighter', 14)] },
    { test: (p, { a, b, L }) => p === a * L * L + b * L ** 3, hint: ({ L }) => [note([L + 2.2, L / 2 - 0.9], '∫x dx = x²/2', 14)] },
    { test: (p, { a, b, L }) => p === a * L + (b * L * L) / 2 && L !== 1, hint: ({ L }) => [note([L + 2.2, L / 2 - 0.9], `× height ${L}`, 14)] },
  ],
});

/** A triangle plate 0 ≤ y ≤ x ≤ L: the vertical strip at x has length x, so the mass is the sum of strips ρ·x·dx. */
type MiTri = { L: number; rho: 'x' | number };
const MI_TRIS: MiTri[] = [{ L: 2, rho: 1 }, { L: 3, rho: 1 }, { L: 4, rho: 1 }, { L: 3, rho: 'x' }, { L: 3, rho: 2 }, { L: 2, rho: 3 }];
const miRho = ({ rho }: MiTri) => (x: number) => (rho === 'x' ? x : rho);
const miTriMass = ({ L, rho }: MiTri) => (rho === 'x' ? L ** 3 / 3 : (rho * L * L) / 2);
const miTriPlate = defineProbe<MiTri, number>({
  id: 'calculus.multiple-integral/triangle-plate', concept: 'calculus.multiple-integral', pattern: 'set-value', prompt: 'What is the triangle’s total mass?', difficulty: 2,
  generate: (r) => ({ ...r.pick(MI_TRIS) }),
  scene: (i) => {
    const { L, rho } = i, Nc = 8, f = miRho(i), top = rho === 'x' ? L : rho;
    return scene2([-1.0, -1.3, L + 1.6, L + 1.3], GRID,
      ...Array.from({ length: Nc }, (_, k) => { const x0 = (k * L) / Nc, x1 = ((k + 1) * L) / Nc; return shade([[x0, 0], [x1, 0], [x1, x1], [x0, x0]], 'accent', 1 + (3 * f((x0 + x1) / 2)) / Math.max(1, top)); }).flat(),
      { k: 'polyline', pts: [[0, 0], [L, 0], [L, L]], closed: true, role: 'given', width: 2.5 },
      ...xticks(lin(1, L, L), 0), ...yticks(lin(1, L, L), 0), txt([L / 2 - 0.35, L / 2 + 0.3], 'y = x', 'given', 14),
      txt([L * 0.3, L + 0.65], `ρ = ${rho === 'x' ? 'x' : rho}`, 'accent', 22), txt([L + 0.3, -0.55], 'x', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 15, step: 0.5, display: 'slider', start: 0 }),
  truth: (i) => miTriMass(i),
  reveal: (i) => [truthText([i.L * 0.68, i.L * 0.28], `M = ${n(miTriMass(i))}`, 22)],
  hints: (i) => {
    const { L, rho } = i, f = miRho(i), xs = Math.round(0.6 * L * 4) / 4, dx = L / 4;
    const mids = [0, 1, 2, 3].map((k) => (k + 0.5) * dx), ms = mids.map((x) => f(x) * x * dx);
    return [
      [...shade(box(xs - 0.1, 0, xs + 0.1, xs), 'hint', 2), seg([xs, 0], [xs, xs], 'hint', 3), note([xs + 0.6, xs * 0.45], 'length x', 14)],
      [note([L * 0.3, L * 0.9], `strip mass ${rho === 'x' ? 'x·x' : rho === 1 ? 'x' : `${rho}·x`}·dx`, 15)],
      mids.flatMap((x, k) => [{ k: 'polyline', pts: box(x - dx / 2, 0, x + dx / 2, x), closed: true, role: 'hint', width: 2 } as El2, note([x, x + 0.28], n(ms[k]!, 2), 12)]),
      [note([L * 0.3, L * 0.9 - 0.5], `add strips: ≈ ${n(ms.reduce((s, m) => s + m, 0), 1)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { L, rho }) => p === (rho === 'x' ? L ** 3 / 2 : rho * L * L), hint: (i) => [note([i.L * 0.3, i.L * 0.9 - 1.0], 'half the square', 14)] },
    { test: (p, { L, rho }) => rho !== 1 && p === (L * L) / 2, hint: (i) => [note([i.L * 0.3, i.L * 0.9 - 1.0], i.rho === 'x' ? 'ρ grows with x' : `ρ is ${i.rho}`, 14)] },
    { test: (p, { L, rho }) => rho === 'x' && Math.abs(p - L ** 3 / 4) <= 0.25, hint: (i) => [note([i.L * 0.3, i.L * 0.9 - 1.0], 'dense end is wider', 14)] },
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
      seg([1.4, -2.15], [1.4, -0.75], 'accent', 3), txt([0.85, -0.68], 'cut x', 'accent', 13),
      ...axes(0, 4.3, 0, M), ...xticks([1, 2, 3, 4], 0), ...yticks([1, 2, 3, 4, 5].filter((y) => y < M), 0),
      txt([4.45, 0.15], 'x', 'fixed', 14), txt([0.5, M + 0.25], 'mass', 'fixed', 14), txt([2.9, -0.68], 'darker = denser', 'fixed', 12),
      ...(prof === 'bump' ? [0, 2, 4] : [0, 4]).map((x) => txt([x === 0 ? 0.25 : x === 4 ? 3.75 : x, -2.2], `ρ = ${n(MI_RHO[prof](x), 2)}`, 'given', 13)));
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

/** Three density maps on the same disk (radius 1): which holds the most (or least)? Mass = ∫ ρ(r)·2πr dr, so the
 *  outer rings count more, but a steep enough core can still win. Two sets, so no fixed rule passes. */
type MiDisk = 'rim' | 'flat' | 'core';
type MiDSet = { rho: Record<MiDisk, (r: number) => number>; lab: Record<MiDisk, string> };
const MI_DSETS: MiDSet[] = [
  { rho: { rim: (r) => 1 + r, flat: () => 1.5, core: (r) => 2 - r }, lab: { rim: 'ρ: 1 → 2', flat: 'ρ = 1.5', core: 'ρ: 2 → 1' } },
  { rho: { rim: (r) => 0.5 + r, flat: () => 1, core: (r) => 3 - 2.5 * r }, lab: { rim: 'ρ: 0.5 → 1.5', flat: 'ρ = 1', core: 'ρ: 3 → 0.5' } },
];
const miDMass = (set: number, k: MiDisk) => simpson((r) => MI_DSETS[set]!.rho[k](r) * 2 * PI * r, 0, 1, 60);
const miDRange = (set: number) => { const v = (['rim', 'flat', 'core'] as MiDisk[]).flatMap((k) => [MI_DSETS[set]!.rho[k](0), MI_DSETS[set]!.rho[k](1)]); return [Math.min(...v), Math.max(...v)] as const; };
const annulus = (r0: number, r1: number, c: V2 = [0, 0]): V2[] => [
  ...lin(0, 2 * PI, 40).map((t): V2 => [c[0] + r1 * Math.cos(t), c[1] + r1 * Math.sin(t)]),
  ...lin(2 * PI, 0, 40).map((t): V2 => [c[0] + r0 * Math.cos(t), c[1] + r0 * Math.sin(t)]),
];
/** Shade: 1 layer at the set's lowest ρ, 5 at its highest. */
const diskPic = (set: number, kind: MiDisk, c: V2 = [0, 0], R = 1.3): El2[] => {
  const [lo, hi] = miDRange(set);
  return [
    ...Array.from({ length: 6 }, (_, k) => shade(annulus((k * R) / 6, ((k + 1) * R) / 6, c), 'accent', 1 + (4 * (MI_DSETS[set]!.rho[kind]((k + 0.5) / 6) - lo)) / (hi - lo))).flat(),
    circ(c, R, 'given'),
  ];
};
type MiDiskI = { set: number; kinds: MiDisk[]; most: boolean; answer: number };
const miDisk = defineProbe<MiDiskI, number>({
  id: 'calculus.multiple-integral/heaviest-disk', concept: 'calculus.multiple-integral', pattern: 'pick-picture', prompt: 'Which disk answers the question?', difficulty: 3,
  generate: (r) => {
    const set = r.int(0, 1), most = r() < 0.5, all: MiDisk[] = ['rim', 'flat', 'core'];
    const ms = all.map((k) => miDMass(set, k)), good = all[ms.indexOf(most ? Math.max(...ms) : Math.min(...ms))]!;
    const { options, answer } = shuffled<MiDisk>(r, good, all.filter((k) => k !== good));
    return { set, kinds: options, most, answer };
  },
  scene: ({ set, kinds, most }) => scene2([-4.6, -2.3, 4.6, 2.4],
    ...kinds.flatMap((k, j) => [...diskPic(set, k, [(j - 1) * 3, 0]), txt([(j - 1) * 3 - 1.2, 1.4], LET[j]!, 'fixed', 15), txt([(j - 1) * 3 + 0.35, 1.55], MI_DSETS[set]!.lab[k], 'given', 13)]),
    txt([0, 2.15], `${most ? 'most' : 'least'} mass?`, 'accent', 20), txt([0, -1.85], 'centre → rim', 'fixed', 12), txt([0, -2.15], 'darker = denser', 'fixed', 12)),
  widget: ({ set, kinds }) => ({ k: 'choice', options: kinds.map((k) => scene2([-1.6, -1.5, 1.6, 1.8], ...diskPic(set, k), txt([0, 1.55], MI_DSETS[set]!.lab[k], 'given', 15))) }),
  truth: ({ answer }) => answer,
  reveal: ({ set, kinds }) => kinds.map((k, j) => truthText([(j - 1) * 3, -1.55], `M = ${n(miDMass(set, k), 2)}`, 15)),
  hints: () => [
    [ring([-3 + 1.1, 0], 0.35), ring([-3 + 0.2, 0], 0.35)],
    [note([-3, -1.85], 'outer rings: bigger', 13)],
    [...[-3, 0, 3].map((x) => circ([x, 0], 1.3 * 0.71, 'hint', true))],
    [note([3, -1.85], 'half lies past 0.7', 13)],
  ],
  misconceptions: optMis<MiDiskI>(3, ({ set, kinds, most }, k) => [note([0, -1.55],
    kinds[k] === 'flat' ? 'weigh ρ by ring area'
      : set === 0 ? (kinds[k] === 'rim' ? 'dense rim: big area' : 'dense core: small area')
        : kinds[k] === 'core' ? 'core ρ reaches 3' : most ? 'rim ρ stays low' : 'rim outweighs ρ = 1', 14)]),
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
  promptFor: ({ k }) => (k < 0 ? 'Draw the gradient at the mirrored point.' : 'Draw the gradient at the far point.'),
  generate: (r) => {
    for (;;) {
      const a = r.int(0, QF_AS.length - 1), p = r.pick<V2>([[1, 0], [0, 1], [-1, 0], [0, -1]]), k = r.pick([2, -1, -2]);
      const g = mv(QF_AS[a]!, p), tip = addV(sc(p, k), sc(g, k));
      if (Math.abs(tip[0]) < 4.6 && Math.abs(tip[1]) < 4.6 && Math.abs(k * k * g[0] + k * p[0]) < 9) return { a, p, k };
    }
  },
  scene: ({ a, p, k }) => {
    const A = QF_AS[a]!, g = mv(A, p);
    return scene2([-5, -5, 5, 5], ...qfBase(A, 5), seg(sc(p, -9), sc(p, 9), 'fixed', 1, true),
      pt(p, 'given', 'x', 6), arr(p, addV(p, g), 'given', 3, '∇f'), pt(sc(p, k), 'accent', `${k === -1 ? '−' : n(k)}x`, 7));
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
const ED_PAIRS: readonly [number, number][] = [[1, 0.5], [1, 0.75], [1, 1], [1.5, 1], [0.5, 0.2]];
/** An ε band around L = x₀²: the widest symmetric δ window that keeps x² inside. */
const edWidest = defineProbe<{ x0: number; e: number }, number>({
  id: 'calculus.epsilon-delta/widest-delta', concept: 'calculus.epsilon-delta', pattern: 'set-value', prompt: 'How wide can δ be?', difficulty: 3,
  // every pair keeps L − ε ≥ 0 (both exits are real crossings) and the two one-sided widths differ by ≥ 0.068
  generate: (r) => { const [x0, e] = r.pick(ED_PAIRS); return { x0, e }; },
  scene: ({ x0, e }) => {
    const L = x0 * x0, x1 = x0 - 1.3, x2 = x0 + 1.3, yb = L - 2 * e - 0.3, top = L + 2 * e + 0.5;
    return scene2([x1 - 0.2, yb - 0.7, x2 + 0.6, L + 2 * e + 0.6],
      ...shade(box(x1, L - e, x2, L + e), 'accent', 1), seg([x1, L + e], [x2, L + e], 'accent', 1.5, true), seg([x1, L - e], [x2, L - e], 'accent', 1.5, true),
      txt([x2 + 0.3, L + e], 'L + ε', 'accent', 14), txt([x2 + 0.3, L - e], 'L − ε', 'accent', 14),
      crv((x) => x * x, yb > 0 ? Math.max(x1, Math.sqrt(yb)) : Math.max(x1, -Math.sqrt(top)), Math.min(x2, Math.sqrt(top)), 'given', 3),
      pt([x0, L], 'given', 'L', 6), seg([x0, yb], [x0, L], 'fixed', 1, true),
      seg([x1, yb], [x2, yb], 'fixed', 1.6), ...lin(Math.ceil(x1 * 10) / 10, Math.floor(x2 * 10) / 10, Math.round((Math.floor(x2 * 10) - Math.ceil(x1 * 10))) + 1).map((x) => seg([x, yb - 0.05], [x, yb + 0.05], 'fixed', 1)),
      ...xticks(lin(Math.ceil(x1 * 2) / 2, Math.floor(x2 * 2) / 2, Math.round(Math.floor(x2 * 2) - Math.ceil(x1 * 2)) + 1), yb, (x) => n(x), 12, 0.3),
      txt([x0 - 0.9, L + 2 * e + 0.25], `f = x², ε = ${n(e)}`, 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 1.2, step: 0.01, display: 'slider', start: 0 }),
  truth: ({ x0, e }) => Math.min(...edD(x0, e)),
  tolerance: 0.025,
  // the learner's δ window on the axis, with the curve above it: its ends show whether f has left the band
  live: ({ x0, e }, d) => {
    if (!(d > 0.005)) return [];
    const yb = x0 * x0 - 2 * e - 0.3, a = x0 - d, b = x0 + d;
    return [{ k: 'interval', a, b, y: yb, role: 'pred' }, seg([a, yb], [a, a * a], 'pred', 1.5, true), seg([b, yb], [b, b * b], 'pred', 1.5, true),
      crv((x) => x * x, a, b, 'pred', 4), pt([a, a * a], 'pred', undefined, 5), pt([b, b * b], 'pred', undefined, 5)];
  },
  reveal: ({ x0, e }) => { const d = Math.min(...edD(x0, e)), yb = x0 * x0 - 2 * e - 0.3; return [{ k: 'interval', a: x0 - d, b: x0 + d, y: yb, role: 'truth' }, truthText([x0, yb + 0.4], `δ = ${n(d, 2)}`, 18)]; },
  hints: ({ x0, e }) => {
    const L = x0 * x0, [dR, dL] = edD(x0, e), yb = L - 2 * e - 0.3;
    return [
      [ring([x0, L], Math.min(0.35, 0.6 * e))],
      [note([x0 - 0.75, L + 1.35 * e], 'steep side pinches', 14)],
      [mark([x0 + dR, L + e]), mark([x0 - dL, L - e])],
      [hseg([x0 + dR, L + e], [x0 + dR, yb]), hseg([x0 - dL, L - e], [x0 - dL, yb]), note([x0 + 0.75, L - 1.35 * e], 'nearer one wins', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { x0, e }) => { const [a, b] = edD(x0, e); return Math.abs(p - Math.max(a, b)) < 0.025 && Math.abs(a - b) > 0.04; }, hint: ({ x0, e }) => [note([x0 + 0.75, x0 * x0 - 1.35 * e], 'both sides must fit', 14)] },
    { test: (p, { x0, e }) => Math.abs(p - 2 * Math.min(...edD(x0, e))) < 0.025, hint: ({ x0, e }) => [note([x0 + 0.75, x0 * x0 - 1.35 * e], 'δ is a half-width', 14)] },
    { test: (p, { x0, e }) => Math.abs(p - e) < 0.025 && Math.abs(e - Math.min(...edD(x0, e))) > 0.05, hint: ({ x0, e }) => [note([x0 + 0.75, x0 * x0 - 1.35 * e], 'δ ≠ ε here', 14)] },
  ],
});

/** Shrink ε: sketch the best δ as a function of ε. */
interface EdF { lab: string; m: number; sq: boolean }
const ED_FS: EdF[] = [{ lab: 'f = 2x', m: 2, sq: false }, { lab: 'f = x/2', m: 0.5, sq: false }, { lab: 'f = 3x', m: 3, sq: false }, { lab: 'f = x², x₀ = 1', m: 2, sq: true }, { lab: 'f = 4x', m: 4, sq: false }];
const edDelta = (F: EdF) => (e: number) => (F.sq ? Math.sqrt(1 + e) - 1 : e / F.m);
const ED_N = 21, ED_H = 2.2;
/** How far the best flat line stays from the truth (in δ units): the plot scale must make that a clear miss. */
const edFlat = (F: EdF) => { const t = lin(0, 1, ED_N).map(edDelta(F)), m = t.reduce((s, x) => s + x, 0) / t.length; return rmsOf(t, t.map(() => m)); };
/** Per-function δ-axis tops: δ(1) lands between 40% and 85% of the axis, and a flat or zero δ is always > tolerance off. */
const edYMaxes = (F: EdF) => [0.3, 0.4, 0.5, 0.6, 0.8, 1, 1.2, 2.5, 3, 4, 5].filter((y) => { const q = edDelta(F)(1) / y; return q >= 0.4 && q <= 0.85 && 0.1 * y < 0.85 * edFlat(F); });
const edStep = (y: number) => (y <= 0.5 ? 0.1 : y <= 1.2 ? 0.2 : y <= 3 ? 0.5 : 1);
/** δ(ε) in plot units (the δ axis is ED_H tall and reads 0 … yMax). */
const edPlot = (F: EdF, yMax: number) => (e: number) => (edDelta(F)(e) * ED_H) / yMax;
const edSketch = defineProbe<{ f: number; yMax: number }, number[]>({
  id: 'calculus.epsilon-delta/delta-of-eps', concept: 'calculus.epsilon-delta', pattern: 'sketch-curve', prompt: 'Sketch the widest δ as ε shrinks.', difficulty: 3,
  generate: (r) => { const f = r.int(0, ED_FS.length - 1); return { f, yMax: r.pick(edYMaxes(ED_FS[f]!)) }; },
  scene: ({ f, yMax }) => {
    const F = ED_FS[f]!, fx = (u: number) => (F.sq ? u * u : F.m * u), x0 = 1, C: V2 = [-2.1, 1.1], sx = 1.1, sy = 0.45;
    const T = (u: number, y: number): V2 => [C[0] + sx * (u - x0), C[1] + sy * (y - fx(x0))];
    const d5 = edDelta(F)(0.5), yb = fx(x0) - 2.4, exits = F.sq ? [Math.sqrt(0.5), Math.sqrt(1.5)] : [x0 - 0.5 / F.m, x0 + 0.5 / F.m];
    const st = edStep(yMax), ticks = Array.from({ length: Math.round(yMax / st) }, (_, k) => Number(((k + 1) * st).toFixed(6)));
    return scene2([-3.9, -0.6, 1.5, 2.6],
      ...shade([T(x0 - 1.2, fx(x0) - 0.5), T(x0 + 1.2, fx(x0) - 0.5), T(x0 + 1.2, fx(x0) + 0.5), T(x0 - 1.2, fx(x0) + 0.5)], 'accent', 1),
      txt(T(x0 - 0.85, fx(x0) + 1.0), 'ε = 0.5', 'accent', 12),
      prm((u) => T(u, fx(u)), x0 - Math.min(1.2, 2.4 / F.m), x0 + (F.sq ? 0.8 : Math.min(1.2, 2.4 / F.m)), 'given', 2.5),
      ...exits.map((u) => seg(T(u, fx(u)), T(u, yb), 'fixed', 1.2, true)),
      seg(T(x0 - d5, yb), T(x0 + d5, yb), 'accent', 4), txt(addV(T(x0 + d5 / 2, yb), [0, 0.22]), 'δ', 'accent', 14),
      seg(addV(T(x0, yb), [0, -0.1]), addV(T(x0, yb), [0, 0.1]), 'given', 1.5), txt(addV(T(x0, yb), [0, -0.27]), 'x₀', 'given', 13),
      txt([C[0], 2.35], F.lab, 'given', 16),
      ...axes(0, 1.15, 0, 2.3), ...xticks([0.5, 1], 0), ...yticks(ticks.map((v) => (v * ED_H) / yMax), 0, (y) => n((y * yMax) / ED_H)),
      txt([1.28, 0.05], 'ε', 'fixed', 16), txt([0.12, 2.42], 'δ', 'fixed', 16));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 1, samples: ED_N, yMin: 0, yMax: ED_H }),
  truth: ({ f, yMax }) => lin(0, 1, ED_N).map(edPlot(ED_FS[f]!, yMax)),
  tolerance: 0.1 * ED_H,
  reveal: ({ f, yMax }) => [crv(edPlot(ED_FS[f]!, yMax), 0, 1, 'truth', 3), truthPoint([1, edPlot(ED_FS[f]!, yMax)(1)], `δ(1) = ${n(edDelta(ED_FS[f]!)(1), 2)}`)],
  hints: ({ f, yMax }) => [
    [ring([0, 0], 0.15)],
    [note([0.55, 2.1], 'steeper f, smaller δ', 13)],
    [mark([0.5, edPlot(ED_FS[f]!, yMax)(0.5)], 'like inset')],
    [crv(edPlot(ED_FS[f]!, yMax), 0, 0.35, 'hint', 3)],
  ],
  misconceptions: [
    { test: (s, { f, yMax }) => Math.max(...s) - Math.min(...s) < 0.3 * edPlot(ED_FS[f]!, yMax)(1), hint: () => [note([0.55, 2.1], 'δ shrinks with ε', 13)] },
    { test: (s, { f, yMax }) => rmsOf(s, lin(0, 1, ED_N).map((e) => Math.min(ED_H, (e * ED_H) / yMax))) < 0.1 * ED_H && rmsOf(s, lin(0, 1, ED_N).map(edPlot(ED_FS[f]!, yMax))) > 0.1 * ED_H, hint: () => [note([0.55, 2.1], 'δ depends on slope', 13)] },
  ],
});

/** Negate a quantified statement: pick one tile from each of four pairs. Two directions: negate the promise
 *  "∀ε ∃δ ∀x: stays" (→ some ε, every δ, some start, lands outside) or the escape claim "∃ε ∀δ ∃x: escapes" (→ the reverse). */
const ED_TILES = ['some ε > 0', 'every ε > 0', 'some δ > 0', 'every δ > 0', 'a start within δ', 'every start within δ', 'lands outside ε', 'stays inside ε'];
/** Tiles of the negation: for the promise (neg = true) pick some ε, every δ, a start, outside; for the escape claim the other four. */
const edNegTiles = (promise: boolean) => (promise ? [0, 3, 4, 6] : [1, 2, 5, 7]);
const edNegCard = (k: number): Scene2 => scene2([-2.2, -0.75, 2.2, 0.75], txt([0, 0], ED_TILES[k]!, 'given', 20));
const edNegate = defineProbe<{ promise: boolean; shown: number[]; J: number }, number[]>({
  id: 'calculus.epsilon-delta/negate', concept: 'calculus.epsilon-delta', pattern: 'pick-picture', prompt: 'Pick the four tiles of the negation.', difficulty: 3,
  promptFor: ({ promise }) => (promise ? 'Pick the tiles that negate the promise.' : 'Pick the tiles that negate the escape claim.'),
  generate: (r) => ({ promise: r() < 0.5, shown: r.shuffle(ED_TILES.map((_, k) => k)), J: r.pick([0.9, 1.2]) }),
  scene: ({ promise, J }) => {
    const L = 1, e = 0.35, f = promise ? (x: number) => (x < 0 ? L + 0.3 * x : L + J + 0.3 * x) : (x: number) => L + 0.25 * Math.sin(1.6 * x) + 0.04 * x;
    return scene2([-2.6, -0.7, 2.6, 3.2],
      ...shade(box(-2.3, L - e, 2.3, L + e), 'accent', 1), seg([-2.3, L + e], [2.3, L + e], 'accent', 1, true), seg([-2.3, L - e], [2.3, L - e], 'accent', 1, true),
      ...(promise ? [crv(f, -2.2, -0.001, 'given', 3), crv(f, 0, 2.2, 'given', 3), circ([0, L], 0.06, 'given'), pt([0, L + J], 'given', undefined, 5), pt([0.15, f(0.15)], 'accent', 'escapes', 6)]
        : [crv(f, -2.2, 2.2, 'given', 3), pt([0.15, f(0.15)], 'accent', 'stays', 6)]),
      seg([-2.3, 0], [2.3, 0], 'fixed', 1.4), seg([0, -0.1], [0, 0.1], 'fixed', 1.5), txt([0, -0.35], 'x₀', 'fixed', 14),
      ...[0.9, 0.5, 0.2].map((d, k): El2 => ({ k: 'interval', a: -d, b: d, y: 0.18 + k * 0.16, role: 'given', opacity: 0.3 + k * 0.25 })), txt([1.45, 0.34], 'δ windows', 'fixed', 12),
      txt([0, 2.9], promise ? 'not ( ∀ε ∃δ ∀x: stays )' : 'not ( ∃ε ∀δ ∃x: escapes )', 'given', 20), txt([-1.9, L + e + 0.25], 'ε band', 'accent', 13));
  },
  widget: ({ shown }) => ({ k: 'pick', options: shown.map(edNegCard) }),
  truth: ({ promise, shown }) => edNegTiles(promise).map((k) => shown.indexOf(k)).sort((a, b) => a - b),
  reveal: ({ promise }) => [truthText([0, 2.35], promise ? '∃ε ∀δ ∃x: escapes' : '∀ε ∃δ ∀x: stays', 20)],
  hints: ({ promise }) => [
    [{ k: 'polyline', pts: box(-1.75, 2.66, 1.75, 3.14), closed: true, role: 'hint', width: 2.5 }],
    [note([0, 2.35], '∀ ↔ ∃ swap', 16)],
    [note([1.6, 1.95], promise ? 'start: some ε' : 'start: every ε', 15)],
    [note([1.6, 1.95], promise ? 'start: some ε' : 'start: every ε', 15), note([1.6, 1.6], promise ? 'then every δ' : 'then some δ', 15)],
  ],
  misconceptions: [
    // one tile from each pair: the pair index is ⌊k/2⌋, the swapped choice is the odd one out
    { test: (p, { shown }) => new Set(p.map((j) => Math.floor(shown[j]! / 2))).size < p.length, hint: () => [note([0, 2.35], 'one tile per pair', 15)] },
    { test: (p, { promise, shown }) => { const want = new Set(edNegTiles(promise)), got = p.map((j) => shown[j]!); return got.length === 4 && got.filter((k) => k < 6).every((k) => want.has(k)) && got.some((k) => k >= 6 && !want.has(k)); }, hint: () => [note([0, 2.35], 'flip the ending too', 15)] },
    { test: (p, { promise, shown }) => { const got = new Set(p.map((j) => shown[j]!)); return edNegTiles(!promise).filter((k) => k < 6).every((k) => got.has(k)); }, hint: () => [note([0, 2.35], 'every ↔ some swap', 15)] },
  ],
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
      txt([-0.3, 0.15], `${L}`, 'fixed', 12), seg([-0.06, 2.5], [0.06, 2.5], 'fixed', 1.5), txt([-0.38, 2.5], n(J(1), 2), 'fixed', 12), txt([0.25, 3.0], 'J', 'fixed', 15));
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
  seg([-2.1, -1.4], [2.1, -1.4], 'fixed', 1.4), seg([0, -1.5], [0, 1.4], 'fixed', 1.2, true),
  ...xticks([-2, -1, 0, 1, 2], -1.4, (x) => n(x), 12, 0.25), txt([2.15, -1.15], 'ε', 'fixed', 13),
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
  scene: ({ c }) => scene2([-0.6, -2.3, 2.6, 1.9],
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
  misconceptions: optMis(4, ({ c, opts }, k) => [note([1, -2.05], opts[k]!.inv ? 'J dips, never peaks' : Math.abs(opts[k]!.m) < 0.01 && c !== 0 ? 'curved: not stationary' : 'lowest when straight', 14)]),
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
type ElPath = 'line' | 'arc' | 'zig' | 'ess' | 'sag' | 'hump';
const elPathF = (k: ElPath, a: number, b: number, T: number) => (t: number) => {
  const base = a + ((b - a) * t) / T, u = t / T;
  switch (k) {
    case 'line': return base;
    case 'sag': return (a * Math.sinh(T - t) + b * Math.sinh(t)) / Math.sinh(T);   // ẍ = x through the pins
    case 'hump': return base + 3.2 * u * (1 - u);
    case 'arc': return base + 1.4 * u * (1 - u) * (a + b > 3 ? -1 : 1) * 2;
    case 'zig': return base + 0.7 * (1 - Math.abs(((u * 4) % 2) - 1)) * (u < 0.5 ? 1 : -1);
    case 'ess': return base + 0.9 * Math.sin(2 * PI * u);
  }
};
const elPathPic = (k: ElPath, a: number, b: number): El2[] => [
  ...axes(0, 4.3, 0, 3.6), crv(elPathF(k, a, b, 4), 0, 4, 'given', 3), pt([0, a], 'given', undefined, 5), pt([4, b], 'given', undefined, 5),
];
const elLine = defineProbe<{ sq: boolean; a: number; b: number; opts: ElPath[]; answer: number }, number>({
  id: 'calculus.euler-lagrange/cheapest-path', concept: 'calculus.euler-lagrange', pattern: 'pick-picture', prompt: 'Which path makes the cost stationary?', difficulty: 2,
  generate: (r) => {
    // F = ẋ² alone gives ẍ = 0 (a straight line); F = ẋ² + x² gives ẍ = x, which sags toward 0 between equal pins.
    const sq = r() < 0.4;
    if (sq) { const a = r.pick([1.5, 2, 2.5]); const { options, answer } = shuffled<ElPath>(r, 'sag', ['line', 'hump', 'zig']); return { sq, a, b: a, opts: options, answer }; }
    const a = r.pick([0.5, 1, 1.5]), b = r.pick([1.5, 2, 2.5, 3]);
    const { options, answer } = shuffled<ElPath>(r, 'line', ['arc', 'zig', 'ess']);
    return { sq, a, b, opts: options, answer };
  },
  scene: ({ sq, a, b }) => scene2([-0.8, -0.7, 4.8, 4.0], ...axes(0, 4.4, 0, 3.6), ...xticks([1, 2, 3, 4], 0), txt([4.55, 0.1], 't', 'fixed', 14), txt([0.25, 3.75], 'x', 'fixed', 14),
    pt([0, a], 'given', 'start', 7), pt([4, b], 'given', 'end', 7), txt([2, 3.5], sq ? 'F = ẋ² + x²' : 'F = ẋ²', 'accent', 24)),
  widget: ({ a, b, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-0.4, -0.4, 4.4, 3.8], ...elPathPic(o, a, b))) }),
  truth: ({ answer }) => answer,
  reveal: ({ sq, a, b }) => sq
    ? [crv(elPathF('sag', a, b, 4), 0, 4, 'truth', 3), truthText([2, 2.9], 'ẍ = x: sags toward 0', 16)]
    : [seg([0, a], [4, b], 'truth', 3), truthText([2, 0.5], 'ẍ = 0: steady speed', 16)],
  hints: ({ sq, a, b }) => sq
    ? [
      [{ k: 'polyline', pts: box(0.7, 3.2, 3.3, 3.82), closed: true, role: 'hint', width: 2.5 }],
      [note([2, 2.95], 'd/dt (2ẋ) = 2x', 16)],
      [note([2, 2.45], 'ẍ = x > 0: convex', 15)],
      [mark([2, elPathF('sag', a, b, 4)(2)], 'lowest at t = 2')],
    ]
    : [
      [ring([2, 3.5], 0.6)],
      [note([2, 2.95], 'd/dt (2ẋ) = 0', 16)],
      [note([2, 2.45], 'so ẋ stays constant', 15)],
      [mark([2, (a + b) / 2], 'half-way at t = 2')],
    ],
  misconceptions: optMis(4, ({ sq, opts }, k) => [note([2, 2.45], opts[k] === 'zig' ? 'speed jumps: costlier' : sq ? (opts[k] === 'line' ? 'x² pulls it down' : 'ẍ = x bends it down') : 'speed varies: costlier', 15)]),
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
const elEqPic = (q: ElEq): El2[] => [txt([0, 0], q.lab, 'given', 28)];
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
  mid: (t) => 0.3 * t + simpson((u) => 2.5 * Math.exp(-(((u - 2.4) / 0.6) ** 2)), 0, t, 40), flat: (t) => 1.2 * t,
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
      ...Array.from({ length: Math.floor(tot + 1e-9) }, (_, j) => { const u = j + 1, d = unit(subV(alpPos(u), ALP_C)); return seg(addV(alpPos(u), sc(d, -0.2)), addV(alpPos(u), sc(d, 0.2)), 'fixed', 2.5); }),
      txt(addV(alpPos(0), [-0.5, 0.2]), 't = 0', 'accent', 13), txt(addV(alpPos(tot), [0.55, 0.15]), 't = 4', 'accent', 13), txt([-3.4, 6.5], 'a dot every 0.5 s', 'fixed', 13),
      txt([-3.4, 6.0], 'ticks: 1 unit apart', 'fixed', 13),
      ...axes(0, 4.3, 0, 6.5), ...xticks([1, 2, 3, 4], 0), ...yticks([1, 2, 3, 4, 5, 6], 0), txt([4.5, 0.1], 't', 'fixed', 14), txt([0.6, 6.7], 'distance', 'fixed', 13));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: ALP_N, yMin: 0, yMax: 6.5 }),
  truth: ({ prof }) => lin(0, 4, ALP_N).map(ALP_SOF[prof]),
  tolerance: 0.35,
  reveal: ({ prof }) => [crv(ALP_SOF[prof], 0, 4, 'truth', 3), truthPoint([4, ALP_SOF[prof](4)], `s = ${n(ALP_SOF[prof](4), 1)}`)],
  hints: ({ prof }) => [
    [ring(alpPos(ALP_SOF[prof](0.25)), 0.45)],
    [note([2.2, 6.1], 'close dots = slow', 14)],
    [mark([4, ALP_SOF[prof](4)], 'whole path')],
    [crv(ALP_SOF[prof], 0, 1, 'hint', 3)],
  ],
  misconceptions: [{ test: (s, { prof }) => prof !== 'flat' && rmsOf(s, lin(0, 4, ALP_N).map(ALP_SOF[prof])) > 0.3 && rmsOf(s, lin(0, 4, ALP_N).map((t) => (ALP_SOF[prof](4) * t) / 4)) < 0.3, hint: () => [note([2.2, 6.1], 'spacing changes', 14)] }],
});

/** (R cos kt, R sin kt): how fast does the point move? */
/** Re-timing: the time t at which the point has travelled s is s ÷ (r·k). */
const alpTime = ({ R, k, s }: { R: number; k: number; s: number }) => s / (R * k);
const alpSpeed = defineProbe<{ R: number; k: number; ask: 'speed' | 'time'; s: number }, number>({
  id: 'calculus.arc-length-param/circle-speed', concept: 'calculus.arc-length-param', pattern: 'set-value', prompt: 'How fast does the point move?', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'time' ? 'When has it travelled distance s?' : 'How fast does the point move?'),
  generate: (r) => {
    const ask = r() < 0.5 ? 'speed' as const : 'time' as const;
    for (;;) {
      const R = r.pick([1.5, 2, 3]), k = r.pick([0.5, 1, 2]), s = r.pick([1.5, 2, 3, 4, 4.5, 6]), t = s / (R * k);
      if (R * k > 6 || R * k === 1) continue;
      if (ask === 'time' && (Math.abs(t * 4 - Math.round(t * 4)) > 1e-9 || t < 0.5 || t > 6 || t === s || t === R * k)) continue;
      return { R, k, ask, s };
    }
  },
  scene: ({ R, k, ask, s }) => {
    const P = (t: number): V2 => [R * Math.cos(k * t), R * Math.sin(k * t)];
    return scene2([-3.8, -3.6, 3.8, 3.9], { k: 'grid', step: 1, role: 'fixed' },
      circ([0, 0], R, 'given'), pt([0, 0], 'fixed', undefined, 3),
      ...lin(0, 1, 5).map((t, j) => pt(P(t), j === 0 || j === 4 ? 'accent' : 'given', undefined, 6)),
      txt(addV(P(0), [0.45, -0.3]), 't = 0', 'accent', 13), txt(addV(P(1), sc(unit(P(1)), 0.5)), 't = 1', 'accent', 13),
      txt([0, 3.55], `(${n(R)} cos ${k === 1 ? '' : n(k)}t, ${n(R)} sin ${k === 1 ? '' : n(k)}t)`, 'given', 20),
      ...(ask === 'time' ? [txt([-2.7, 2.95], `s = ${n(s)}`, 'accent', 22)] : []));
  },
  widget: () => ({ k: 'value', min: 0, max: 7, step: 0.25, display: 'slider', start: 0 }),
  truth: (i) => (i.ask === 'time' ? alpTime(i) : i.R * i.k),
  reveal: (i) => {
    const { R, k, ask, s } = i;
    return ask === 'time'
      ? [{ k: 'arc', c: [0, 0], r: R, a0: 0, a1: s / R, role: 'truth' }, truthText([0, -0.5], `t = ${n(s)} ÷ ${n(R * k)} = ${n(alpTime(i))}`, 18)]
      : [{ k: 'arc', c: [0, 0], r: R, a0: 0, a1: k, role: 'truth' }, truthText([0, -0.5], `speed = ${n(R)} × ${n(k)} = ${n(R * k)}`, 18)];
  },
  hints: ({ R, k, ask, s }) => [
    [ring([R, 0], 0.35), ring([R * Math.cos(k), R * Math.sin(k)], 0.35)],
    [note([0, -0.5], ask === 'time' ? 'first find speed' : 'arc per second', 15)],
    ask === 'time' ? [note([0, -1.1], `speed = ${n(R)} × ${n(k)}`, 15)] : [note([0, -1.1], `between ${n(Math.floor(R * k * 0.5))} and ${n(Math.ceil(R * k * 1.5))}`, 15)],
    ask === 'time' ? [note([0, -1.6], `time = ${n(s)} ÷ speed`, 15)]
      : [{ k: 'arc', c: [0, 0], r: R, a0: 0, a1: k, role: 'hint', label: `${n(k)} rad` }, note([0, -1.6], 'arc = r × angle', 15)],
  ],
  misconceptions: [
    { test: (p, { R, k, ask }) => ask === 'speed' && p === R && k !== 1, hint: ({ k }) => [note([0, -1.6], `angle rate is ${n(k)}`, 15)] },
    { test: (p, { R, k, ask }) => ask === 'speed' && p === k && R !== 1, hint: ({ R }) => [note([0, -1.6], `times radius ${n(R)}`, 15)] },
    { test: (p, { R, k, ask, s }) => ask === 'time' && Math.abs(p - s * R * k) < 0.13, hint: () => [note([0, -1.6], 'divide by the speed', 15)] },
    { test: (p, { R, k, ask, s }) => ask === 'time' && Math.abs(p - s / R) < 0.13 && k !== 1, hint: ({ k }) => [note([0, -1.6], `angle rate is ${n(k)}`, 15)] },
    { test: (p, { R, k, ask, s }) => ask === 'time' && Math.abs(p - s / k) < 0.13 && R !== 1, hint: ({ R }) => [note([0, -1.6], `times radius ${n(R)}`, 15)] },
    { test: (p, { R, k, ask, s }) => ask === 'time' && p === s && R * k !== 1, hint: () => [note([0, -1.6], 'speed is not 1', 15)] },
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
      [note([C[0], 4.3], 'tight ends: big κ', 14),
        circ([C[0] + 0.6 * a - 0.6 / a, C[1]], 0.6 / a, 'hint', true), note([C[0] + 0.6 * a - 0.25, C[1] - 0.5], `r = 1/${a}`, 13),
        prm((u) => [C[0] + 0.6 * a * a * Math.cos(u), C[1] + 0.6 - 0.6 * a * a + 0.6 * a * a * Math.sin(u)], PI / 2 - Math.asin(1 / a), PI / 2 + Math.asin(1 / a), 'hint', 2.5, true),
        note([C[0], C[1] + 0.95], `r = ${a}²`, 13)],
      peaks.map((f) => mark([f * CC_X, a * CC_Y], 'end')),
      [crv((x) => tb.at((x / CC_X) * tb.P) * CC_Y, 0, CC_X * 0.2, 'hint', 3)],
    ];
  },
  misconceptions: [{ test: (s, { a }) => Math.max(...s) - Math.min(...s) < 0.4 * a * CC_Y, hint: () => [note([-2.6, 0.85], 'ends bend more', 14)] }],
});

/** A wave's crest: where is the centre of the best-fitting circle? */
const ccOsc = defineProbe<{ A: number; k: number; s: 1 | -1 }, V2>({
  id: 'calculus.curve-curvature/best-circle', concept: 'calculus.curve-curvature', pattern: 'place-point', prompt: 'Where is the best-fitting circle’s centre?', difficulty: 3,
  generate: (r) => { for (;;) { const A = r.pick([0.5, 0.75, 1, 1.25]), k = r.pick([0.8, 1, 1.25]), R = 1 / (A * k * k); if (R >= 0.7 && R <= 2.4) return { A, k, s: r.sign() }; } },
  scene: ({ A, k, s }) => scene2([-4.5, -3.2, 4.5, 3.2], { k: 'grid', step: 0.5, role: 'fixed' },
    crv((x) => s * A * Math.cos(k * x), -4.5, 4.5, 'given', 3), pt([0, s * A], 'accent', 'P', 7),
    txt([-3.9, -2.75 * s], `y = ${s < 0 ? '−' : ''}${A === 1 ? '' : n(A)} cos ${k === 1 ? '' : n(k)}x`, 'given', 18)),
  widget: ({ A, s }) => ({ k: 'point', start: [2, s * A], snap: 0.05 }),
  truth: ({ A, k, s }) => [0, s * (A - 1 / (A * k * k))],
  judge: (p, { A, k, s }) => { const R = 1 / (A * k * k), e = dist2(p, [0, s * (A - R)]); return { ok: e <= 0.12 + 0.08 * R, err: e }; },
  live: ({ A, s }, p) => { const r = dist2(p, [0, s * A]); return r < 0.05 ? [] : [circ(p, r, 'pred', true), seg(p, [0, s * A], 'pred', 1.2, true)]; },
  reveal: ({ A, k, s }) => { const R = 1 / (A * k * k); return [circ([0, s * (A - R)], R, 'truth'), truthPoint([0, s * (A - R)], `R = ${n(R, 2)}`)]; },
  hints: ({ A, k, s }) => {
    const R = 1 / (A * k * k);
    return [
      [ring([0, s * A], 0.3)],
      [nudge([0.5, s * A], [0.5, s * (A - 0.9)], 'inside the bend')],
      [circ([0, s * (A - R * 0.5)], R * 0.5, 'hint', true), circ([0, s * (A - R * 2)], R * 2, 'hint', true), note([3.9, -2.75 * s], 'between these', 14)],
      [note([-3.9, -2.25 * s], `κ = ${n(A)}·${n(k)}² = ${n(A * k * k, 3)}`, 16), { ...circ([0, s * (A - R)], R, 'hint'), opacity: 0.45 }],
    ];
  },
  misconceptions: [
    { test: (p, { A, k, s }) => dist2(p, [0, s * (A + 1 / (A * k * k))]) < 0.3, hint: () => [note([2.6, 0], 'centre is inside', 15)] },
    { test: (p, { A, k, s }) => dist2(p, [0, s * (A - A * k * k)]) < 0.2 && Math.abs(A * k * k - 1 / (A * k * k)) > 0.3, hint: () => [note([2.6, 0], 'radius = 1/κ', 15)] },
  ],
});

// ═════════════ calculus.gradient-normal ═════════════
type GnKind = 'bowl' | 'hill' | 'saddle';
interface GnI { kind: GnKind; a: number; b: number; p: V2 }
const gnGrad = ({ kind, a, b }: GnI, p: V2): V2 => kind === 'saddle' ? [2 * p[0], -2 * p[1]] : sc([2 * a * p[0], 2 * b * p[1]], kind === 'hill' ? -1 : 1);
function gnContours(i: GnI): El2[] {
  if (i.kind === 'saddle') {
    return [-3, -1, 1, 3].flatMap((c) => {
      const r = Math.sqrt(Math.abs(c));
      const br = c > 0
        ? [prm((t) => [r * Math.cosh(t), r * Math.sinh(t)], -1.7, 1.7, 'fixed', 1.4, true), prm((t) => [-r * Math.cosh(t), r * Math.sinh(t)], -1.7, 1.7, 'fixed', 1.4, true)]
        : [prm((t) => [r * Math.sinh(t), r * Math.cosh(t)], -1.7, 1.7, 'fixed', 1.4, true), prm((t) => [r * Math.sinh(t), -r * Math.cosh(t)], -1.7, 1.7, 'fixed', 1.4, true)];
      return [...br, txt(c > 0 ? [r + 0.25, 0.25] : [0.3, r + 0.2], n(c), 'fixed', 13)];
    });
  }
  return [1, 2, 3, 4].flatMap((c) => [
    prm((t) => [Math.sqrt(c / i.a) * Math.cos(t), Math.sqrt(c / i.b) * Math.sin(t)], 0, 2 * PI, 'fixed', 1.4, true),
    txt([Math.sqrt(c / i.a) * Math.cos(0.75) + 0.15, Math.sqrt(c / i.b) * Math.sin(0.75) + 0.15], n(i.kind === 'hill' ? -c : c), 'fixed', 13),
  ]);
}
/** Contours of f with level labels: draw the uphill direction at the point. */
const gnContour = defineProbe<GnI, V2>({
  id: 'calculus.gradient-normal/uphill-arrow', concept: 'calculus.gradient-normal', pattern: 'place-vector', prompt: 'Draw the uphill direction at the point.', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['bowl', 'hill', 'saddle'] as const), a = r.pick([0.5, 1]), b = r.pick([0.5, 1]);
    if (kind === 'saddle') { const t = r.uniform(-1, 1), s = r.sign(), c = r.pick([1, -1]); const p: V2 = c > 0 ? [s * Math.cosh(t), Math.sinh(t)] : [Math.sinh(t), s * Math.cosh(t)]; return { kind, a, b, p }; }
    const t = r.pick([20, 50, 110, 150, 200, 240, 290, 330]) * DEG;
    return { kind, a, b, p: [Math.sqrt(2 / a) * Math.cos(t), Math.sqrt(2 / b) * Math.sin(t)] };
  },
  scene: (i) => scene2([-3.5, -3.5, 3.5, 3.5], GRID, ...gnContours(i), pt(i.p, 'accent', undefined, 7),
    txt([-2.2, 3.1], i.kind === 'saddle' ? 'f = x² − y²' : 'labels: f values', 'given', 15)),
  widget: (i) => ({ k: 'vector', from: i.p, start: addV(i.p, sc(unit(perp(gnGrad(i, i.p))), 0.9)), snap: 0.05 }),
  truth: (i) => addV(i.p, unit(gnGrad(i, i.p))),
  judge: (q, i) => dirJudge(i.p)(q, addV(i.p, unit(gnGrad(i, i.p)))),
  reveal: (i) => [truthArrow(i.p, addV(i.p, unit(gnGrad(i, i.p))), '∇f')],
  hints: (i) => {
    const g = unit(gnGrad(i, i.p)), t = perp(g);
    return [
      [ring(i.p, 0.35)],
      [note([0, -3.15], '⟂ to the contour', 15)],
      [hseg(subV(i.p, sc(t, 1.3)), addV(i.p, sc(t, 1.3)))],
      [nudge(addV(i.p, sc(t, 0.3)), addV(addV(i.p, sc(t, 0.3)), sc(g, 0.8)), 'toward bigger f')],
    ];
  },
  misconceptions: [
    { test: (q, i) => angleDiff(ang(subV(q, i.p)), ang(gnGrad(i, i.p)) + PI) < 15 * DEG, hint: () => [note([0, -3.15], 'uphill: bigger f', 15)] },
    { test: (q, i) => Math.abs(angleDiff(ang(subV(q, i.p)), ang(gnGrad(i, i.p))) - PI / 2) < 15 * DEG, hint: () => [note([0, -3.15], 'cross the contours', 15)] },
  ],
});

/** Normal to an ellipse at a point: not along the radius. */
const gnEllipse = defineProbe<{ a: number; b: number; t: number }, V2>({
  id: 'calculus.gradient-normal/ellipse-normal', concept: 'calculus.gradient-normal', pattern: 'place-vector', prompt: 'Draw the outward normal at the point.', difficulty: 2,
  generate: (r) => ({ a: r.pick([2, 3]), b: r.pick([1, 1.5]), t: r.pick([30, 45, 60, 120, 135, 150, 210, 225, 240, 300, 315, 330]) * DEG }),
  scene: ({ a, b, t }) => scene2([-3.6, -2.8, 3.6, 2.8], GRID,
    prm((s) => [a * Math.cos(s), b * Math.sin(s)], 0, 2 * PI, 'given', 2.5), pt([0, 0], 'fixed', undefined, 3),
    pt([a * Math.cos(t), b * Math.sin(t)], 'accent', undefined, 7),
    txt([0, 2.45], `x²/${a * a} + y²/${n(b * b)} = 1`, 'given', 18)),
  widget: ({ a, b, t }) => { const p: V2 = [a * Math.cos(t), b * Math.sin(t)]; return { k: 'vector', from: p, start: addV(p, sc(unit([-a * Math.sin(t), b * Math.cos(t)]), 0.9)), snap: 0.05 }; },
  truth: ({ a, b, t }) => addV([a * Math.cos(t), b * Math.sin(t)], unit([Math.cos(t) / a, Math.sin(t) / b])),
  judge: (q, { a, b, t }) => { const p: V2 = [a * Math.cos(t), b * Math.sin(t)]; return dirJudge(p)(q, addV(p, unit([Math.cos(t) / a, Math.sin(t) / b]))); },
  reveal: ({ a, b, t }) => { const p: V2 = [a * Math.cos(t), b * Math.sin(t)]; return [truthArrow(p, addV(p, unit([Math.cos(t) / a, Math.sin(t) / b])), '∇f')]; },
  hints: ({ a, b, t }) => {
    const p: V2 = [a * Math.cos(t), b * Math.sin(t)], tg = unit([-a * Math.sin(t), b * Math.cos(t)]);
    return [
      [ring(p, 0.35)],
      [nudge(p, addV(p, sc(unit(p), 0.8)), 'outward')],
      [hseg(subV(p, sc(tg, 1.3)), addV(p, sc(tg, 1.3))), note([0, -2.45], '⟂ to this line', 15)],
      [note([0, -2.0], `∇ = (2x/${a * a}, 2y/${n(b * b)})`, 15)],
    ];
  },
  misconceptions: [{ test: (q, { a, b, t }) => { const p: V2 = [a * Math.cos(t), b * Math.sin(t)]; return angleDiff(ang(subV(q, p)), ang(p)) < 8 * DEG; }, hint: () => [note([0, -2.45], 'not the radius', 15)] }],
});

/** ∇f is given: which way keeps f constant? */
const GN_GS: V2[] = [[1, 1], [2, 1], [1, -2], [0, 1], [-1, 2], [3, 1], [1, 0], [-2, -1], [1, 2]];
const gnLevel = defineProbe<{ g: V2 }, number>({
  id: 'calculus.gradient-normal/level-direction', concept: 'calculus.gradient-normal', pattern: 'set-angle', prompt: 'Which way keeps f constant?', difficulty: 2,
  generate: (r) => ({ g: r.pick(GN_GS) }),
  scene: ({ g }) => scene2([-3.3, -3.3, 3.3, 3.3], GRID, pt([0, 0], 'given', undefined, 6), arr([0, 0], g, 'accent', 3.5, '∇f'),
    txt([-1.9, 2.9], `∇f = (${n(g[0])}, ${n(g[1])})`, 'given', 18)),
  widget: ({ g }) => ({ k: 'angle', center: [0, 0], radius: 2, start: ang(g) }),
  live: (_i, p) => { const d: V2 = [Math.cos(p), Math.sin(p)]; return [seg(sc(d, -2.6), sc(d, 2.6), 'pred', 1.5, true)]; },
  truth: ({ g }) => wrap(ang(g) + PI / 2),
  judge: (p, { g }) => { const t = ang(g) + PI / 2, e = Math.min(angleDiff(p, t), angleDiff(p, t + PI)); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ g }) => { const d = unit(perp(g)); return [seg(sc(d, -2.6), sc(d, 2.6), 'truth', 3), truthText(addV(sc(d, 2.3), [0.3, 0.35]), 'level line', 15)]; },
  hints: ({ g }) => [
    [ring(g, 0.35)],
    [note([1.6, -2.9], '∇f · v = 0', 16)],
    [{ k: 'arc', c: [0, 0], r: 0.6, a0: ang(g), a1: ang(g) + PI / 2, wedge: true, role: 'hint' }, note(sc(unit(perp(g)), 0.95), '90°', 14)],
    [note([1.6, -2.45], 'swap, negate one', 15)],
  ],
  misconceptions: [{ test: (p, { g }) => Math.min(angleDiff(p, ang(g)), angleDiff(p, ang(g) + PI)) < 12 * DEG, hint: () => [note([1.6, -2.45], 'that changes f fastest', 14)] }],
});

// ═════════════ calculus.implicit-function-theorem ═════════════
type IfKind = 'circle' | 'ellipse' | 'cubic' | 'parab';
interface IfI { kind: IfKind; a: number; b: number }
const ifBad = ({ kind, a }: IfI): V2[] => kind === 'cubic' ? [[-2, 1], [2, -1]] : kind === 'parab' ? [[a, 0]] : [[a, 0], [-a, 0]];
const ifCurve = ({ kind, a, b }: IfI, role: Role = 'given'): El2 => kind === 'cubic' ? prm((y) => [y ** 3 - 3 * y, y], -2.1, 2.1, role, 3)
  : kind === 'parab' ? prm((y) => [y * y + a, y], -1.9, 1.9, role, 3) : prm((t) => [a * Math.cos(t), b * Math.sin(t)], 0, 2 * PI, role, 3);
const ifEq = ({ kind, a, b }: IfI) => kind === 'cubic' ? 'y³ − 3y = x' : kind === 'parab' ? `x = y²${a ? ` ${a > 0 ? '+' : '−'} ${Math.abs(a)}` : ''}` : kind === 'circle' ? `x² + y² = ${n(a * a)}` : `x²/${n(a * a)} + y²/${n(b * b)} = 1`;
const ifFy = ({ kind, b }: IfI) => kind === 'cubic' ? '3y² − 3 = 0' : kind === 'ellipse' ? `2y/${n(b * b)} = 0` : '2y = 0';
/** Where can y not be a smooth function of x? */
const ifBadPt = defineProbe<IfI, V2>({
  id: 'calculus.implicit-function-theorem/bad-points', concept: 'calculus.implicit-function-theorem', pattern: 'place-point', prompt: 'Tap a point where y(x) breaks down.', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['circle', 'ellipse', 'cubic', 'parab'] as const);
    return kind === 'circle' ? { kind, a: r.pick([1.5, 2, 2.5]), b: 0 } : kind === 'ellipse' ? { kind, a: r.pick([2, 2.5]), b: r.pick([1, 1.5]) } : kind === 'parab' ? { kind, a: r.pick([-1, 0, 1]), b: 0 } : { kind, a: 0, b: 0 };
  },
  scene: (i) => scene2([-3.3, -3.3, 3.3, 3.3], GRID, ifCurve({ ...i, b: i.kind === 'circle' ? i.a : i.b }), txt([0, 3.0], ifEq(i), 'given', 20)),
  widget: () => ({ k: 'point', start: [-2.6, 2.6], snap: 0.05 }),
  truth: (i) => ifBad(i)[0]!,
  judge: (p, i) => { const e = Math.min(...ifBad(i).map((q) => dist2(p, q))); return { ok: e <= 0.25, err: e }; },
  reveal: (i) => ifBad(i).flatMap((q) => [truthPoint(q, 'vertical'), seg([q[0], q[1] - 0.8], [q[0], q[1] + 0.8], 'truth', 2.5)]),
  hints: (i) => {
    // Local view: a small window (side 0.8) around a point. Near a good point one branch y(x) passes through;
    // near a bad point two branches merge, so nearby x has two (or no) nearby y.
    const win = (c: V2): El2 => ({ k: 'polyline', pts: box(c[0] - 0.4, c[1] - 0.4, c[0] + 0.4, c[1] + 0.4), closed: true, role: 'hint', width: 2.5 });
    const b = i.kind === 'circle' ? i.a : i.b, th = -50 * DEG;
    const good: V2 = i.kind === 'cubic' ? [0, 0] : i.kind === 'parab' ? [i.a + 1, 1] : [i.a * Math.cos(th), b * Math.sin(th)];
    const goodLab: V2 = i.kind === 'cubic' || i.kind === 'parab' ? addV(good, [0, 0.65]) : addV(good, [0.95, 0]);
    const bad = ifBad(i)[0]!, badLab = addV(bad, [i.kind === 'circle' || i.kind === 'ellipse' ? -1.0 : 1.0, 0]);
    return [
      [win(good), note(goodLab, 'one branch', 14)],
      [note([-1.6, -2.45], 'tangent turns vertical', 15)],
      [note([-1.6, -2.95], `∂F/∂y: ${ifFy(i)}`, 15)],
      [win(bad), note(badLab, 'two merge', 14)],
    ];
  },
  misconceptions: [{ test: (p, i) => (i.kind === 'circle' || i.kind === 'ellipse') && Math.min(dist2(p, [0, i.kind === 'circle' ? i.a : i.b]), dist2(p, [0, -(i.kind === 'circle' ? i.a : i.b)])) < 0.3, hint: () => [note([-1.6, -2.0], 'flat tangent: fine', 15)] }],
});

/** Follow the solution branch through P in the arrow's direction: where must it stop? */
const ifStop = defineProbe<{ a: number; b: number; s: 1 | -1; xp: number; dir: 1 | -1 }, V2>({
  id: 'calculus.implicit-function-theorem/branch-stop', concept: 'calculus.implicit-function-theorem', pattern: 'place-point', prompt: 'Where must P’s branch stop?', difficulty: 2,
  generate: (r) => ({ a: r.pick([2, 2.5]), b: r.pick([1.5, 2]), s: r.sign(), xp: r.pick([-1, -0.5, 0.5, 1]), dir: r.sign() }),
  scene: ({ a, b, s, xp, dir }) => {
    const y = (x: number) => s * b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a))), x2 = xp + dir * 0.55;
    return scene2([-3.3, -b - 1.0, 3.3, b + 1.1], GRID,
      prm((t) => [a * Math.cos(t), b * Math.sin(t)], 0, 2 * PI, 'fixed', 2, true),
      crv(y, Math.min(xp, x2), Math.max(xp, x2), 'accent', 3.5), arr([x2 - dir * 0.05, y(x2 - dir * 0.05)], [x2 + dir * 0.15, y(x2 + dir * 0.15)], 'accent', 3),
      pt([xp, y(xp)], 'accent', 'P', 7), txt([0, b + 0.75], `x²/${n(a * a)} + y²/${n(b * b)} = 1`, 'given', 18));
  },
  widget: ({ b, s }) => ({ k: 'point', start: [0, -s * b * 0.35], snap: 0.05 }),
  truth: ({ a, dir }) => [dir * a, 0],
  judge: (p, { a, dir }) => { const e = dist2(p, [dir * a, 0]); return { ok: e <= 0.25, err: e }; },
  reveal: ({ a, b, s, dir }) => [
    crv((x) => s * b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a))), dir > 0 ? 0 : -a, dir > 0 ? a : 0, 'truth', 3),
    truthPoint([dir * a, 0], 'tangent vertical'), seg([dir * a, -0.8], [dir * a, 0.8], 'truth', 2)],
  hints: ({ a, b, s, xp, dir }) => {
    const y = (x: number) => s * b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a))), x3 = xp + dir * 1.0;
    return [
      [ring([xp, y(xp)], 0.3)],
      [nudge([xp + dir * 0.4, y(xp + dir * 0.4) + s * 0.65], [x3, y(x3) + s * 0.65], 'keep going')],
      [note([0, -s * 0.45], 'tangent turns vertical', 15)],
      [note([0, -s * 0.95], `∂F/∂y = 2y/${n(b * b)} = 0`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { b, s }) => dist2(p, [0, s * b]) < 0.3 || dist2(p, [0, -s * b]) < 0.3, hint: ({ s }) => [note([0, -s * 0.95], 'flat tangent: keep going', 15)] },
    { test: (p, { a, dir }) => dist2(p, [-dir * a, 0]) < 0.3, hint: ({ s }) => [note([0, -s * 0.95], 'follow the arrow', 15)] },
  ],
});

/** Follow the solution through P: sketch y(x) on P's branch. */
const IF_N = 25;
const ifSketch = defineProbe<{ a: number; b: number; s: 1 | -1; xp: number }, number[]>({
  id: 'calculus.implicit-function-theorem/follow-branch', concept: 'calculus.implicit-function-theorem', pattern: 'sketch-curve', prompt: 'Sketch the solution y(x) through P.', difficulty: 2,
  generate: (r) => ({ a: r.pick([2, 2.5]), b: r.pick([1.5, 2]), s: r.sign(), xp: r.pick([-1, -0.5, 0.5, 1]) }),
  scene: ({ a, b, s, xp }) => {
    const y = (x: number) => s * b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a)));
    return scene2([-3.1, -b - 0.9, 3.1, b + 1.0],
      ...axes(-2.9, 2.9, -b - 0.5, b + 0.5), ...xticks([-2, -1, 1, 2], 0), ...yticks([-1, 1], 0),
      crv(y, xp - 0.35, xp + 0.35, 'accent', 3.5), pt([xp, y(xp)], 'accent', 'P', 7),
      txt([0, b + 0.75], `x²/${n(a * a)} + y²/${n(b * b)} = 1`, 'given', 18));
  },
  widget: ({ a, b }) => ({ k: 'sketch', from: -0.85 * a, to: 0.85 * a, samples: IF_N, yMin: -b - 0.4, yMax: b + 0.4 }),
  truth: ({ a, b, s }) => lin(-0.85 * a, 0.85 * a, IF_N).map((x) => s * b * Math.sqrt(1 - (x * x) / (a * a))),
  reveal: ({ a, b, s }) => [crv((x) => s * b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a))), -0.85 * a, 0.85 * a, 'truth', 3)],
  hints: ({ a, b, s, xp }) => [
    [ring([xp, s * b * Math.sqrt(1 - (xp * xp) / (a * a))], 0.3)],
    [note([0, -s * 0.5], s > 0 ? 'top half only' : 'bottom half only', 14)],
    [mark([0, s * b], 'x = 0')],
    [crv((x) => s * b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a))), xp - 0.9, xp + 0.9, 'hint', 3)],
  ],
  misconceptions: [{ test: (p, { a, b, s }) => rmsOf(p, lin(-0.85 * a, 0.85 * a, IF_N).map((x) => -s * b * Math.sqrt(1 - (x * x) / (a * a)))) < 0.4, hint: () => [note([0, 0.4], 'follow P’s branch', 15)] }],
});

/** At a fold, solutions of F(x, y) = 0 can merge and vanish, be born in pairs, or two can merge while another
 *  carries on. 'out': x leaves the circle; 'in': x enters it; 'cubic': x = y³ − 3y, which has a far third branch. */
type IfPast = 'merge' | 'split' | 'mergeOne' | 'cross' | 'one' | 'parallel';
type IfPastKind = 'out' | 'in' | 'cubic';
const IF_TRUTH: Record<IfPastKind, IfPast> = { out: 'merge', in: 'split', cubic: 'mergeOne' };
const IF_WRONG: Record<IfPastKind, IfPast[]> = { out: ['cross', 'one', 'parallel', 'split'], in: ['merge', 'cross', 'parallel', 'one'], cubic: ['merge', 'cross', 'parallel', 'one'] };
/** One card: y against x, x moving in direction `dir` (arrow), the fold at the dashed line. */
const ifPastPic = (k: IfPast, dir: 1 | -1): El2[] => {
  const X = (x: number) => dir * x, sq = (x: number) => Math.sqrt(Math.max(0, x * 0.55));
  const base: El2[] = [seg([-2.1, 0], [2.1, 0], 'fixed', 1.2), seg([0, -1.6], [0, 1.6], 'fixed', 1.2, true), arr([-dir * 0.45, 1.45], [dir * 0.45, 1.45], 'fixed', 2)];
  switch (k) {
    case 'merge': return [...base, prm((x) => [X(x), sq(-x)], -2, 0, 'given', 3), prm((x) => [X(x), -sq(-x)], -2, 0, 'given', 3)];
    case 'split': return [...base, prm((x) => [X(x), sq(x)], 0, 2, 'given', 3), prm((x) => [X(x), -sq(x)], 0, 2, 'given', 3)];
    case 'mergeOne': return [...base, prm((x) => [X(x), -dir * (0.5 + 0.8 * sq(-x))], -2, 0, 'given', 3), prm((x) => [X(x), -dir * (0.5 - 0.8 * sq(-x))], -2, 0, 'given', 3),
      prm((x) => [X(x), dir * (1.0 + 0.06 * x)], -2, 2, 'given', 3)];
    case 'cross': return [...base, prm((x) => [X(x), -0.55 * x], -2, 2, 'given', 3), prm((x) => [X(x), 0.55 * x], -2, 2, 'given', 3)];
    case 'one': return [...base, prm((x) => [X(x), 0.4 * Math.sin(x + 0.6)], -2, 2, 'given', 3)];
    case 'parallel': return [...base, prm((x) => [X(x), 0.7 + 0.1 * x], -2, 2, 'given', 3), prm((x) => [X(x), -0.7 - 0.1 * x], -2, 2, 'given', 3)];
  }
};
type IfPastI = { kind: IfPastKind; R: number; dir: 1 | -1; opts: IfPast[]; answer: number };
/** Where the vertical line x sits now, for each kind. */
const ifLineX = ({ kind, R, dir }: IfPastI) => (kind === 'out' ? dir * R * 0.75 : kind === 'in' ? -dir * R * 1.25 : dir * 1.3);
const ifCubicYs = (x: number) => { const ys: number[] = []; let prev = (-2.4) ** 3 + 3 * 2.4 - x; for (let y = -2.4 + 0.001; y <= 2.4; y += 0.001) { const v = y ** 3 - 3 * y - x; if ((v < 0) !== (prev < 0)) ys.push(y); prev = v; } return ys; };
const ifPast = defineProbe<IfPastI, number>({
  id: 'calculus.implicit-function-theorem/past-the-edge', concept: 'calculus.implicit-function-theorem', pattern: 'pick-picture', prompt: 'What happens to the two solutions?', difficulty: 2,
  promptFor: ({ kind }) => (kind === 'out' ? 'What happens to the two solutions?' : 'What happens to the solutions?'),
  generate: (r) => {
    const kind = r.pick<IfPastKind>(['out', 'in', 'cubic']);
    const { options, answer } = shuffled<IfPast>(r, IF_TRUTH[kind], r.shuffle([...IF_WRONG[kind]]).slice(0, 3));
    return { kind, R: r.pick([1.5, 2]), dir: r.sign() as 1 | -1, opts: options, answer };
  },
  scene: (i) => {
    const { kind, R, dir } = i, x = ifLineX(i);
    const ys = kind === 'cubic' ? ifCubicYs(x) : kind === 'out' ? [Math.sqrt(R * R - x * x), -Math.sqrt(R * R - x * x)] : [];
    return scene2(kind === 'cubic' ? [-4.6, -2.6, 4.6, 2.6] : [-3.2, -2.6, 3.2, 2.6], GRID,
      kind === 'cubic' ? prm((y) => [y ** 3 - 3 * y, y], -2.1, 2.1, 'given', 2.5) : circ([0, 0], R, 'given'),
      seg([x, -2.4], [x, 2.4], 'accent', 2), ...ys.map((y) => pt([x, y], 'accent', undefined, 6)),
      arr([x, 2.2], [x + dir * 0.9, 2.2], 'accent', 2.5), txt([x + dir * 0.45, 1.85], 'x moves', 'accent', 13),
      txt([(kind === 'in' ? dir : -dir) * 1.8, 2.3], kind === 'cubic' ? 'x = y³ − 3y' : `x² + y² = ${n(R * R)}`, 'given', 17));
  },
  widget: ({ opts, dir }) => ({ k: 'choice', options: opts.map((o) => optScene(ifPastPic(o, dir))) }),
  truth: ({ answer }) => answer,
  reveal: ({ kind, R, dir }) => kind === 'out' ? [truthPoint([dir * R, 0], 'they meet'), truthText([dir * (R + 0.2), -2.2], 'none beyond', 15)]
    : kind === 'in' ? [truthPoint([-dir * R, 0], 'two are born'), truthText([0, -2.2], 'two inside', 15)]
      : [truthPoint([dir * 2, -dir], 'two meet'), truthText([-dir * 0.4, dir * 1.95], 'one goes on', 15)],
  hints: (i) => {
    const { kind, R, dir } = i;
    if (kind === 'cubic') return [
      [ring([dir * 2, -dir], 0.35)],
      [note([-dir * 3.5, 0.25], 'count the crossings', 15)],
      [hseg([dir * 2, -2.4], [dir * 2, 2.4]), note([-dir * 3.5, -0.25], 'line just touches', 15)],
      [note([-dir * 3.5, -0.75], 'far branch: untouched', 15)],
    ];
    const edge = kind === 'out' ? dir * R : -dir * R, side = kind === 'in' ? dir : -dir;
    return [
      [ring([edge, 0], 0.35)],
      [note([side * 2.2, -2.25], 'y = ±√(r² − x²)', 15)],
      [note([side * 2.2, -1.8], kind === 'out' ? 'past r: r² − x² < 0' : 'outside: r² − x² < 0', 15)],
      [note([0, 1.0], kind === 'out' ? 'no real y' : 'inside: two y', 15)],
    ];
  },
  misconceptions: optMis<IfPastI>(4, ({ kind, dir, opts }, k) => {
    const o = opts[k]!, at: V2 = kind === 'cubic' ? [-dir * 3.5, 0.75] : [0, 1.0];
    const msg = kind === 'out' ? (o === 'cross' ? 'nothing past edge' : o === 'one' ? 'they merge, vanish' : o === 'split' ? 'x leaves the circle' : 'they meet, end')
      : kind === 'in' ? (o === 'merge' ? 'x enters the circle' : o === 'cross' ? 'nothing before the edge' : o === 'one' ? 'two y inside' : 'none outside the circle')
        : o === 'merge' ? 'far branch survives' : o === 'one' ? 'two of them meet' : o === 'cross' ? 'no crossing past fold' : 'two meet at fold';
    return [note(at, msg, 15)];
  }),
});

// ═════════════ calculus.log-series ═════════════
const lnS = (x: number, N: number) => { let s = 0; for (let k = 1; k <= N; k++) s += ((k % 2 ? 1 : -1) * x ** k) / k; return s; };
const LS_XS = [0.5, -0.5, 0.8, 1.5, 1.6];
/** Real range of S₁…S₈ and ln(1 + x), padded by 15%; the plot maps it onto display heights 0…4. */
const lsRange = (x: number) => {
  const v = [...lin(1, 8, 8).map((k) => lnS(x, k)), Math.log(1 + x)], mn = Math.min(...v), mx = Math.max(...v), pad = 0.15 * (mx - mn);
  return [mn - pad, mx + pad] as const;
};
const LS_H = 4;
const lsD = (x: number) => { const [lo, hi] = lsRange(x), g = LS_H / (hi - lo); return (y: number) => (y - lo) * g; };
const lsSpan = (x: number) => { const S = lin(1, 8, 8).map((k) => lnS(x, k)); return Math.max(...S) - Math.min(...S); };
const lsTicks = (x: number) => {
  const [lo, hi] = lsRange(x), st = [0.02, 0.05, 0.1, 0.2, 0.25, 0.5, 1, 2].find((q) => (hi - lo) / q <= 6) ?? 2;
  return lin(Math.ceil(lo / st), Math.floor(hi / st), Math.floor(hi / st) - Math.ceil(lo / st) + 1).map((k) => Number((k * st).toFixed(6)));
};
/** Add terms one at a time: sketch the partial sums Sₙ. The plot is scaled to the sums, so the zig-zag fills it. */
const lsSums = defineProbe<{ x: number }, number[]>({
  id: 'calculus.log-series/partial-sums', concept: 'calculus.log-series', pattern: 'sketch-curve', prompt: 'Sketch the partial sums S₁ to S₈.', difficulty: 3,
  generate: (r) => ({ x: r.pick(LS_XS) }),
  scene: ({ x }) => {
    const D = lsD(x), L = Math.log(1 + x);
    return scene2([-0.2, -0.9, 8.6, LS_H + 0.9],
      seg([0.6, 0], [8.4, 0], 'fixed', 1.4), seg([0.6, 0], [0.6, LS_H], 'fixed', 1.4), ...xticks([1, 2, 3, 4, 5, 6, 7, 8], 0, (k) => String(k), 12),
      ...yticks(lsTicks(x).map(D), 0.6, (y) => n(y / (LS_H / (lsRange(x)[1] - lsRange(x)[0])) + lsRange(x)[0], 2), 12, 0.42),
      seg([0.6, D(L)], [8.4, D(L)], 'fixed', 1.6, true), txt([7.9, D(L) + 0.22], `ln ${n(1 + x)}`, 'fixed', 13),
      pt([1, D(x)], 'accent', 'S₁ = x', 6),
      txt([4.5, LS_H + 0.55], `x − x²/2 + x³/3 − …,  x = ${n(x)}`, 'given', 17));
  },
  widget: () => ({ k: 'sketch', from: 1, to: 8, samples: 8, yMin: 0, yMax: LS_H }),
  truth: ({ x }) => lin(1, 8, 8).map((k) => lsD(x)(lnS(x, k))),
  // every Sₖ within 35% of the zig-zag's own height: a flat line at ln(1 + x) misses the first overshoot
  judge: (p, { x }) => {
    const D = lsD(x), g = D(1) - D(0), e = Math.max(...lin(1, 8, 8).map((k, j) => Math.abs(p[j]! - D(lnS(x, k)))));
    return { ok: e <= g * (0.35 * lsSpan(x) + 0.01), err: e / g };
  },
  reveal: ({ x }) => { const D = lsD(x); return [{ k: 'polyline', pts: lin(1, 8, 8).map((k): V2 => [k, D(lnS(x, k))]), role: 'truth', width: 3 }, ...lin(1, 8, 8).map((k) => pt([k, D(lnS(x, k))], 'truth', undefined, 5)),
    truthText([4.5, -0.65], Math.abs(x) < 1 ? 'settles' : 'swings wider', 16)]; },
  hints: ({ x }) => {
    const D = lsD(x);
    return [
      [ring([1, D(x)], 0.3)],
      [note([4.5, LS_H + 0.15], x > 0 ? 'down, up, down …' : 'every term negative', 14)],
      [mark([2, D(lnS(x, 2))], 'S₂')],
      [{ k: 'polyline', pts: [1, 2, 3].map((k): V2 => [k, D(lnS(x, k))]), role: 'hint', width: 3 }],
    ];
  },
  misconceptions: [
    { test: (s, { x }) => { const g = lsD(x)(1) - lsD(x)(0); return Math.abs(x) > 1 && Math.max(...s.slice(4)) - Math.min(...s.slice(4)) < 0.3 * g; }, hint: () => [note([4.5, LS_H + 0.15], 'xⁿ/n grows here', 14)] },
    { test: (s, { x }) => { const D = lsD(x), g = D(1) - D(0); return Math.abs(x) < 1 && Math.max(...s.map((v) => Math.abs(v - D(Math.log(1 + x))))) < 0.03 * g + 0.05; }, hint: () => [note([4.5, LS_H + 0.15], 'S₁ = x, then back', 14)] },
  ],
});

/** Where does the series settle on the true curve? Paint the interval. u = (x − h)/c, so the edges |u| = 1 sit at h ± c;
 *  S₄, S₈, S₁₆, S₃₂ pile onto ln(1 + u) inside and fan out beyond. */
const LS_PAIRS: readonly [number, number][] = [0.5, 1, 1.5, 2].flatMap((c) => [-1.5, -1, -0.5, 0, 0.5, 1].filter((h) => h - c >= -4 && h + c <= 4 && h - c > -3.9).map((h): [number, number] => [c, h]));
const lsUStr = (c: number, h: number) => {
  const inner = h === 0 ? 'x' : `x ${h > 0 ? '−' : '+'} ${n(Math.abs(h))}`;
  return c === 1 ? inner : c === 0.5 ? (h === 0 ? '2x' : `2(${inner})`) : h === 0 ? `x/${n(c)}` : `(${inner})/${n(c)}`;
};
const lsInterval = defineProbe<{ c: number; h: number }, [number, number]>({
  id: 'calculus.log-series/where-it-settles', concept: 'calculus.log-series', pattern: 'mark-interval', prompt: 'Where do the partial sums settle?', difficulty: 3,
  generate: (r) => { const [c, h] = r.pick(LS_PAIRS); return { c, h }; },
  scene: ({ c, h }) => {
    const u = (x: number) => (x - h) / c, cl = (f: (x: number) => number) => clampF(f, -6, 6);
    return scene2([-4.4, -3.6, 4.4, 3.6],
      { k: 'numberline', from: -4, to: 4, step: 0.5, role: 'fixed' },
      ...[4, 8, 16, 32].map((N, j) => ({ ...crv(cl((x) => lnS(u(x), N)), -4, 4, 'fixed', 1.6), opacity: 0.35 + 0.2 * j })),
      crv(cl((x) => Math.log(1 + u(x))), h - c + 0.02, 4, 'given', 3),
      ...[-1, 0, 1].flatMap((uu) => [seg([h + c * uu, -0.85], [h + c * uu, -0.65], 'accent', 1.5), txt([h + c * uu, -1.05], `u = ${n(uu)}`, 'accent', 12)]),
      txt([-2.0, 3.15], h === 0 && c === 1 ? 'ln(1 + x)' : `ln(1 + u), u = ${lsUStr(c, h)}`, 'given', 17),
      txt([2.6, 3.15], 'grey: S₄ … S₃₂', 'fixed', 13));
  },
  widget: () => ({ k: 'interval', min: -4, max: 4, step: 0.25 }),
  truth: ({ c, h }) => [h - c, h + c],
  reveal: ({ c, h }) => [{ k: 'interval', a: h - c, b: h + c, y: 0, role: 'truth', openA: true }, truthText([h, -1.5], '−1 < u ≤ 1', 16)],
  hints: ({ c, h }) => [
    [ring([h, 0], 0.3)],
    [note([h, -1.9], 'sums pile on', 14)],
    [bracket(Math.max(-4, h - c - 0.75), Math.min(4, h + c + 0.75), -0.4)],
    [ring([h - c, -0.95], 0.3), ring([h + c, -0.95], 0.3)],
  ],
  misconceptions: [
    { test: (p, { c, h }) => p[0] < h - c - 0.3 && p[1] > h + c + 0.3, hint: () => [note([0, -2.4], 'grey fans out there', 15)] },
    { test: (p, { c, h }) => p[0] > h - c + 0.3 && p[1] < h + c - 0.3, hint: () => [note([0, -2.4], 'it settles wider', 15)] },
  ],
});

/** Three terms of the series for ln(1 + x): place the estimate. */
const ls3 = (x: number) => x - (x * x) / 2 + (x ** 3) / 3;
const lsThree = defineProbe<{ x: number }, number>({
  id: 'calculus.log-series/three-terms', concept: 'calculus.log-series', pattern: 'place-point', prompt: 'Place the three-term estimate.', difficulty: 2,
  generate: (r) => ({ x: r.int(2, 7) / 10 }),
  scene: ({ x }) => scene2([-0.6, -1.6, 7.6, 2.4],
    { k: 'numberline', from: 0, to: 7, step: 0.5, role: 'fixed', labels: false }, ...lin(0, 7, 8).map((k) => txt([k, -0.35], n(k / 10), 'fixed', 12)),
    txt([3.5, 1.95], 'ln(1 + x) ≈ x − x²/2 + x³/3', 'given', 20), txt([3.5, 1.3], `x = ${n(x)}`, 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 7, step: 0.05, display: 'numberline', start: 0 }),
  truth: ({ x }) => 10 * ls3(x),
  tolerance: 0.06,
  // the estimate overshoots ln(1 + x) by about the next term, x⁴/4: label above, ln below, the gap between
  reveal: ({ x }) => {
    const e = 10 * ls3(x), l = 10 * Math.log(1 + x);
    return [truthPoint([e, 0]), truthText([e + 0.35, 0.6], n(ls3(x), 3), 16),
      pt([l, 0], 'fixed', undefined, 4), txt([l - 0.4, -0.75], `ln = ${n(Math.log(1 + x), 3)}`, 'fixed', 13),
      seg([l, 0.25], [e, 0.25], 'truth', 3), truthText([(l + e) / 2 - 0.2, 1.0], `gap ${n(ls3(x) - Math.log(1 + x), 3)}`, 14)];
  },
  hints: ({ x }) => [
    [ring([10 * x, 0], 0.3)],
    [nudge([10 * x, 0.7], [10 * (x - (x * x) / 2), 0.7], '−x²/2 back')],
    [bracket(10 * (x - (x * x) / 2), 10 * x, -0.9)],
    [...hopArc(0, 10 * x), ...hopArc(10 * x, 10 * (x - (x * x) / 2)), note([5.5, -1.3], `+x³/3 = ${n((x ** 3) / 3, 3)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { x }) => Math.abs(p - 10 * (x - (x * x) / 2)) < 0.06, hint: ({ x }) => [note([5.5, -1.3], `add x³/3 = ${n((x ** 3) / 3, 3)}`, 14)] },
    { test: (p, { x }) => Math.abs(p - 10 * (x + (x * x) / 2 + (x ** 3) / 3)) < 0.1, hint: () => [note([5.5, -1.3], 'signs alternate', 14)] },
  ],
});
function hopArc(a: number, b: number): El2[] {
  const H = 0.25 + Math.abs(b - a) * 0.08;
  return [prm((s) => [a + (b - a) * s, H * 4 * s * (1 - s)], 0, 0.95, 'hint', 2.5), arr([a + (b - a) * 0.95, H * 4 * 0.95 * 0.05], [b, 0.02], 'hint', 2.5)];
}

// ═════════════ calculus.open-sets ═════════════
type OsReg = 'disk' | 'square' | 'half';
interface OsI { reg: OsReg; R: number; p: V2 }
const osNear = ({ reg, R, p }: OsI): V2 => {
  if (reg === 'disk') return sc(unit(p), R);
  if (reg === 'half') return [p[0], -1.5];
  const dx = R - Math.abs(p[0]), dy = R - Math.abs(p[1]);
  return dx < dy ? [Math.sign(p[0]) * R, p[1]] : [p[0], Math.sign(p[1]) * R];
};
const osDist = (i: OsI) => dist2(i.p, osNear(i));
/** Largest disk around a point that still fits inside the open region. */
const osDisk = defineProbe<OsI, number>({
  id: 'calculus.open-sets/room-around', concept: 'calculus.open-sets', pattern: 'set-value', prompt: 'How big a disk fits around the point?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const reg = r.pick(['disk', 'square', 'half'] as const), R = reg === 'disk' ? r.pick([2.5, 3]) : 2.5;
      const p: V2 = [r.int(-4, 4) / 2, r.int(-4, 3) / 2], i = { reg, R, p };
      const inside = reg === 'disk' ? Math.hypot(...p) < R : reg === 'square' ? Math.max(Math.abs(p[0]), Math.abs(p[1])) < R : p[1] > -1.5;
      if (inside && Math.hypot(...p) > 0.4 && osDist(i) >= 0.4 && osDist(i) <= 2.8) return i;
    }
  },
  scene: (i) => scene2([-3.5, -3.5, 3.5, 3.5], { k: 'grid', step: 0.5, role: 'fixed' },
    ...(i.reg === 'disk' ? [...shade(lin(0, 2 * PI, 60).map((t): V2 => [i.R * Math.cos(t), i.R * Math.sin(t)]), 'accent', 2), circ([0, 0], i.R, 'accent', true)]
      : i.reg === 'square' ? [...shade(box(-i.R, -i.R, i.R, i.R), 'accent', 2), { k: 'polyline', pts: box(-i.R, -i.R, i.R, i.R), closed: true, role: 'accent', dash: true, width: 2 } as El2]
        : [...shade(box(-3.6, -1.5, 3.6, 3.6), 'accent', 2), seg([-3.6, -1.5], [3.6, -1.5], 'accent', 2, true)]),
    pt(i.p, 'given', undefined, 7), txt([-2.2, -3.1], 'dashed edge: excluded', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.05, display: 'slider', start: 0 }),
  truth: (i) => osDist(i),
  tolerance: 0.1,
  reveal: (i) => [circ(i.p, osDist(i), 'truth'), truthText(addV(i.p, [0, 0.35]), `r = ${n(osDist(i), 2)}`, 16)],
  hints: (i) => {
    const q = osNear(i), d = osDist(i);
    return [
      [ring(i.p, 0.3)],
      [nudge(i.p, addV(i.p, sc(unit(subV(q, i.p)), Math.min(0.9, d * 0.8))), 'nearest edge')],
      [note([2.0, 3.1], `between ${n(Math.floor(d * 2) / 2)} and ${n(Math.floor(d * 2) / 2 + 0.5)}`, 14)],
      [hseg(i.p, q)],
    ];
  },
  misconceptions: [
    { test: (v, i) => i.reg === 'disk' && Math.abs(v - Math.hypot(...i.p)) < 0.1 && Math.abs(v - osDist(i)) > 0.1, hint: () => [note([2.0, 3.1], 'rim, not centre', 14)] },
    { test: (v, i) => i.reg === 'square' && Math.abs(v - Math.max(i.R - Math.abs(i.p[0]), i.R - Math.abs(i.p[1]))) < 0.1 && Math.abs(i.p[0]) !== Math.abs(i.p[1]), hint: () => [note([2.0, 3.1], 'nearest side wins', 14)] },
  ],
});

/** Which region is open (every point has room around it)? */
type OsK = 'odisk' | 'ohalf' | 'osq' | 'oann' | 'plane' | 'punct' | 'cdisk' | 'point' | 'seg' | 'csq' | 'chalf' | 'mixed' | 'oslit';
const circPts = (r: number, c: V2 = [0, 0]): V2[] => lin(0, 2 * PI, 50).map((t): V2 => [c[0] + r * Math.cos(t), c[1] + r * Math.sin(t)]);
function osPic(k: OsK): El2[] {
  switch (k) {
    case 'odisk': return [...shade(circPts(1.2), 'accent', 2), circ([0, 0], 1.2, 'accent', true)];
    case 'cdisk': return [...shade(circPts(1.2), 'accent', 2), circ([0, 0], 1.2, 'accent')];
    case 'osq': return [...shade(box(-1.1, -1.1, 1.1, 1.1), 'accent', 2), { k: 'polyline', pts: box(-1.1, -1.1, 1.1, 1.1), closed: true, role: 'accent', dash: true, width: 2 }];
    case 'csq': return [...shade(box(-1.1, -1.1, 1.1, 1.1), 'accent', 2), { k: 'polyline', pts: box(-1.1, -1.1, 1.1, 1.1), closed: true, role: 'accent', width: 2.5 }];
    case 'ohalf': return [...shade(box(-2.3, -0.4, 2.3, 1.8), 'accent', 2), seg([-2.3, -0.4], [2.3, -0.4], 'accent', 2, true)];
    case 'chalf': return [...shade(box(-2.3, -0.4, 2.3, 1.8), 'accent', 2), seg([-2.3, -0.4], [2.3, -0.4], 'accent', 2.5)];
    case 'oann': return [...shade(annulus(0.6, 1.3), 'accent', 2), circ([0, 0], 1.3, 'accent', true), circ([0, 0], 0.6, 'accent', true)];
    case 'point': return [pt([0, 0], 'accent', undefined, 6)];
    case 'seg': return [seg([-1.3, 0], [1.3, 0], 'accent', 3), pt([-1.3, 0], 'accent', undefined, 5), pt([1.3, 0], 'accent', undefined, 5)];
    // no edge at all: the whole plane
    case 'plane': return [...shade(box(-2.3, -1.8, 2.3, 1.8), 'accent', 2)];
    // open disk with its centre removed
    case 'punct': return [...shade(annulus(0.14, 1.2), 'accent', 2), circ([0, 0], 1.2, 'accent', true), circ([0, 0], 0.14, 'accent', true)];
    // dashed on the left, solid on the right: the solid half spoils it
    case 'mixed': return [...shade(circPts(1.2), 'accent', 2), { k: 'arc', c: [0, 0], r: 1.2, a0: PI / 2, a1: (3 * PI) / 2, role: 'accent', dash: true, width: 2 }, { k: 'arc', c: [0, 0], r: 1.2, a0: -PI / 2, a1: PI / 2, role: 'accent', width: 2.5 }];
    // open disk with a solid whisker sticking out
    case 'oslit': return [...shade(circPts(1.2), 'accent', 2), circ([0, 0], 1.2, 'accent', true), seg([1.2, 0], [2.0, 0], 'accent', 3), pt([2.0, 0], 'accent', undefined, 4)];
  }
}
/** Where a small disk fits (open) or sticks out (not open), in the picture's own coordinates. */
const OS_TEST: Record<OsK, V2> = { odisk: [0.95, 0], osq: [0.85, 0], ohalf: [0, -0.15], oann: [0.95, 0], plane: [0, 0], punct: [0.32, 0],
  cdisk: [1.2, 0], csq: [1.1, 0], chalf: [0, -0.4], point: [0, 0], seg: [0, 0], mixed: [1.2, 0], oslit: [1.7, 0] };
const OS_OPEN: OsK[] = ['odisk', 'ohalf', 'osq', 'oann', 'plane', 'punct'], OS_NOT: OsK[] = ['cdisk', 'point', 'seg', 'csq', 'chalf', 'mixed', 'oslit'];
const OS_C: V2 = [0, 0.2], OS_S = 0.4;
/** The picked picture, small, in the middle of the stage, with a test disk at its weakest point. */
const osProbe = (k: OsK, role: 'hint' | 'truth'): El2[] => [
  ...placeAll(osPic(k), OS_C, OS_S), circ(addV(OS_C, sc(OS_TEST[k], OS_S)), 0.16, role), pt(addV(OS_C, sc(OS_TEST[k], OS_S)), role, undefined, 3)];
const osPick = defineProbe<{ opts: OsK[]; answer: number }, number>({
  id: 'calculus.open-sets/pick-open', concept: 'calculus.open-sets', pattern: 'pick-picture', prompt: 'Which region is open?', difficulty: 2,
  generate: (r) => {
    // at least one dashed impostor (mixed or whisker) among the wrong cards, so "pick the dashed one" fails
    const bad = [r.pick<OsK>(['mixed', 'oslit']), ...r.shuffle(OS_NOT.filter((k) => k !== 'mixed' && k !== 'oslit')).slice(0, 2)];
    const { options, answer } = shuffled<OsK>(r, r.pick(OS_OPEN), r.shuffle(bad));
    return { opts: options, answer };
  },
  scene: () => scene2([-4, -2.2, 4, 2.2],
    ...placeAll(osPic('odisk'), [-2.4, 0.2], 1), txt([-2.4, -1.65], 'dashed: rim excluded', 'fixed', 14),
    ...placeAll(osPic('cdisk'), [2.4, 0.2], 1), txt([2.4, -1.65], 'solid: rim kept', 'fixed', 14)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => optScene(osPic(o))) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => [...osProbe(opts[answer]!, 'truth'), truthText([0, -0.75], 'room everywhere', 14)],
  hints: () => [
    [ring([-2.4 + 1.2, 0.2], 0.35), ring([2.4 + 1.2, 0.2], 0.35)],
    [note([0, 1.85], 'disk fits everywhere?', 15)],
    [pt([3.6, 0.2], 'hint', undefined, 4), circ([3.6, 0.2], 0.3, 'hint'), note([3.3, 0.85], 'fails on rim', 13)],
    [note([0, -2.05], 'solid bits fail', 14)],
  ],
  misconceptions: optMis<{ opts: OsK[]; answer: number }>(4, ({ opts }, k) => [...osProbe(opts[k]!, 'hint'),
    note([0, 1.85], opts[k] === 'point' || opts[k] === 'seg' ? 'no room around' : opts[k] === 'mixed' ? 'solid half: sticks out' : opts[k] === 'oslit' ? 'whisker: no room' : 'rim points fail', 15)]),
});

// ═════════════ calculus.compact-sets ═════════════
// Each set is named by its formula and drawn to scale in a fixed window (|x| ≤ 2.1, |y| ≤ 1.6) with faint axes.
// Big bounded sets (a circle of radius 3) run off the window just like unbounded ones, and unbounded sets carry no
// arrowheads, so the window edge is no clue: boundedness has to be read from the formula and the shape.
const CS_W = [-2.1, -1.6, 2.1, 1.6] as const;
const csIn = (p: V2) => p[0] >= CS_W[0] - 1e-9 && p[0] <= CS_W[2] + 1e-9 && p[1] >= CS_W[1] - 1e-9 && p[1] <= CS_W[3] + 1e-9;
/** A parametric curve cut to the window: one polyline per visible run. */
function csCurve(f: (t: number) => V2, a: number, b: number, role: Role = 'accent', dash = false, N = 240): El2[] {
  const runs: V2[][] = []; let cur: V2[] = [];
  for (const t of lin(a, b, N)) { const q = f(t); if (csIn(q)) cur.push(q); else if (cur.length) { runs.push(cur); cur = []; } }
  if (cur.length) runs.push(cur);
  return runs.filter((r) => r.length > 1).map((pts): El2 => ({ k: 'polyline', pts, role, width: 2.5, ...(dash ? { dash } : {}) }));
}
/** A filled region (boundary points) squeezed into the window. */
const csFill = (pts: readonly V2[]): El2[] => shade(pts.map((q): V2 => [Math.max(CS_W[0], Math.min(CS_W[2], q[0])), Math.max(CS_W[1], Math.min(CS_W[3], q[1]))]), 'accent', 2);
const csRing = (r: number) => (t: number): V2 => [r * Math.cos(t), r * Math.sin(t)];
const csAxes: El2[] = [
  { ...seg([CS_W[0], 0], [CS_W[2], 0], 'fixed', 1), opacity: 0.6 }, { ...seg([0, CS_W[1]], [0, CS_W[3]], 'fixed', 1), opacity: 0.6 },
  ...[-2, -1, 1, 2].map((x) => seg([x, -0.06], [x, 0.06], 'fixed', 1.2)), ...[-1, 1].map((y) => seg([-0.06, y], [0.06, y], 'fixed', 1.2)),
  txt([1, -0.22], '1', 'fixed', 10), txt([2, -0.22], '2', 'fixed', 10), txt([-0.2, 1], '1', 'fixed', 10),
];
type CsK = 'parab' | 'hyper' | 'wave' | 'line' | 'ray' | 'upper' | 'bump' | 'circ1' | 'circ9' | 'ell' | 'diam' | 'parc' | 'disk4' | 'odisk' | 'oseg' | 'osq';
interface CsSet { lab: string; bounded: boolean; closed: boolean; R: number; big?: boolean; why: string; pic: () => El2[] }
const CS: Record<CsK, CsSet> = {
  parab: { lab: 'y = x²', bounded: false, closed: true, R: 0, why: 'y grows forever', pic: () => csCurve((x) => [x, x * x], -2.1, 2.1) },
  hyper: { lab: 'xy = 1', bounded: false, closed: true, R: 0, why: 'x grows forever', pic: () => [...csCurve((x) => [x, 1 / x], 0.3, 2.1), ...csCurve((x) => [x, 1 / x], -2.1, -0.3)] },
  wave: { lab: 'y = sin 2x', bounded: false, closed: true, R: 0, why: 'x runs forever', pic: () => csCurve((x) => [x, Math.sin(2 * x)], -2.1, 2.1) },
  line: { lab: 'y = x/2', bounded: false, closed: true, R: 0, why: 'a line never ends', pic: () => csCurve((x) => [x, x / 2], -2.1, 2.1) },
  ray: { lab: 'y = x/3, x ≥ −1', bounded: false, closed: true, R: 0, why: 'x runs forever', pic: () => [...csCurve((x) => [x, x / 3], -1, 2.1), pt([-1, -1 / 3], 'accent', undefined, 5)] },
  upper: { lab: 'y ≥ 1', bounded: false, closed: true, R: 0, why: 'x runs forever', pic: () => [...csFill([[-2.1, 1], [2.1, 1], [2.1, 1.6], [-2.1, 1.6]]), seg([-2.1, 1], [2.1, 1], 'accent', 2.5)] },
  bump: { lab: 'y = 1/(1 + x²)', bounded: false, closed: true, R: 0, why: 'x runs forever', pic: () => csCurve((x) => [x, 1 / (1 + x * x)], -2.1, 2.1) },
  circ1: { lab: 'x² + y² = 1', bounded: true, closed: true, R: 1, why: 'fits r = 1', pic: () => csCurve(csRing(1), 0, 2 * PI) },
  circ9: { lab: 'x² + y² = 9', bounded: true, closed: true, R: 3, big: true, why: 'circle, radius 3', pic: () => csCurve(csRing(3), 0, 2 * PI) },
  ell: { lab: 'x²/9 + y² = 1', bounded: true, closed: true, R: 3, big: true, why: 'fits r = 3', pic: () => csCurve((t) => [3 * Math.cos(t), Math.sin(t)], 0, 2 * PI) },
  diam: { lab: '|x| + |y| ≤ 1', bounded: true, closed: true, R: 1, why: 'fits r = 1', pic: () => { const D: V2[] = [[1, 0], [0, 1], [-1, 0], [0, -1]]; return [...csFill(D), { k: 'polyline', pts: D, closed: true, role: 'accent', width: 2.5 }]; } },
  parc: { lab: 'y = x², |x| ≤ 1', bounded: true, closed: true, R: 1.5, why: 'ends at x = ±1', pic: () => [...csCurve((x) => [x, x * x], -1, 1), pt([-1, 1], 'accent', undefined, 5), pt([1, 1], 'accent', undefined, 5)] },
  disk4: { lab: 'x² + y² ≤ 4', bounded: true, closed: true, R: 2, big: true, why: 'fits r = 2', pic: () => [...csFill(lin(0, 2 * PI, 80).map(csRing(2))), ...csCurve(csRing(2), 0, 2 * PI)] },
  odisk: { lab: 'x² + y² < 1', bounded: true, closed: false, R: 1, why: 'rim is missing', pic: () => [...csFill(lin(0, 2 * PI, 60).map(csRing(1))), ...csCurve(csRing(1), 0, 2 * PI, 'accent', true)] },
  oseg: { lab: 'y = 1, 0 < x ≤ 2', bounded: true, closed: false, R: 2.3, why: 'end x = 0 missing', pic: () => [seg([0.09, 1], [2, 1], 'accent', 3), circ([0, 1], 0.09, 'accent'), pt([2, 1], 'accent', undefined, 5)] },
  osq: { lab: 'max(|x|, |y|) < 1', bounded: true, closed: false, R: 1.5, why: 'edge is missing', pic: () => [...csFill(box(-1, -1, 1, 1)), { k: 'polyline', pts: box(-1, -1, 1, 1), closed: true, role: 'accent', width: 2, dash: true }] },
};
const csCard = (k: CsK): Scene2 => optScene([...csAxes, ...CS[k].pic()]);
const CS_UNB: CsK[] = ['parab', 'hyper', 'wave', 'line', 'ray', 'upper', 'bump'];
const CS_BIG: CsK[] = ['circ9', 'ell', 'disk4'], CS_SMALL: CsK[] = ['circ1', 'diam', 'parc', 'odisk', 'oseg', 'osq'];
/** The four formulas as a lettered list on the stage, with check columns; rows at y = 1.1 − 0.75k. */
const CS_ROW = (k: number) => 1.1 - 0.75 * k;
const csList = (opts: readonly CsK[], x = -0.4): El2[] => opts.flatMap((o, k) => [txt([x - 1.55, CS_ROW(k)], `${LET[k]}:`, 'fixed', 16), txt([x, CS_ROW(k)], CS[o].lab, 'given', 17)]);
/** Closed and bounded: which set is compact? */
const csPick = defineProbe<{ opts: CsK[]; answer: number }, number>({
  id: 'calculus.compact-sets/pick-compact', concept: 'calculus.compact-sets', pattern: 'pick-picture', prompt: 'Which set is compact?', difficulty: 2,
  generate: (r) => {
    const good = r.pick([...CS_BIG, 'circ1', 'diam', 'parc'] as CsK[]);
    const open = r.pick(['odisk', 'oseg', 'osq'] as CsK[]), unb = r.shuffle([...CS_UNB]).slice(0, 2);
    const { options, answer } = shuffled<CsK>(r, good, [open, ...unb]);
    return { opts: options, answer };
  },
  scene: ({ opts }) => scene2([-4.2, -2.4, 4.2, 2.6],
    txt([0, 2.25], 'compact = closed + bounded', 'given', 18),
    txt([2.3, 1.7], 'ball?', 'fixed', 14), txt([3.4, 1.7], 'edge?', 'fixed', 14), ...csList(opts),
    txt([0, -2.1], 'dashed, ○: edge missing', 'fixed', 13)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(csCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [truthText([2.3, CS_ROW(answer)], '✓', 20), truthText([3.4, CS_ROW(answer)], '✓', 20), { k: 'polyline', pts: box(-2.2, CS_ROW(answer) - 0.3, 3.8, CS_ROW(answer) + 0.3), closed: true, role: 'truth', width: 2.5 }],
  hints: ({ opts, answer }) => {
    const wrong = [0, 1, 2, 3].filter((k) => k !== answer);
    const fail = (k: number) => (CS[opts[k]!].bounded ? note([3.4, CS_ROW(k)], '✗', 20) : note([2.3, CS_ROW(k)], '✗', 20));
    return [
      [{ k: 'polyline', pts: box(-1.7, 1.97, 1.7, 2.53), closed: true, role: 'hint', width: 2.5 }],
      [note([0, -1.45], '< drops the edge', 15)],
      [fail(wrong[0]!)],
      [fail(wrong[1]!)],
    ];
  },
  misconceptions: optMis(4, ({ opts }, k) => [note([0, -1.75], CS[opts[k]!].why, 15), note(CS[opts[k]!].bounded ? [3.4, CS_ROW(k)] : [2.3, CS_ROW(k)], '✗', 20)]),
});

/** A walker on a set: on which can it walk off forever? */
const csWalk = defineProbe<{ opts: CsK[]; answer: number }, number>({
  id: 'calculus.compact-sets/walk-off', concept: 'calculus.compact-sets', pattern: 'pick-picture', prompt: 'On which set can it walk forever outward?', difficulty: 1,
  generate: (r) => {
    const big = r.pick(CS_BIG), small = r.shuffle([...CS_SMALL]).slice(0, 2);
    const { options, answer } = shuffled<CsK>(r, r.pick(CS_UNB), [big, ...small]);
    return { opts: options, answer };
  },
  scene: ({ opts }) => scene2([-4.6, -2.4, 4.2, 2.6],
    circ([-3.1, 0.2], 1.15, 'fixed', true), txt([-3.1, 1.6], 'any big ball', 'fixed', 13),
    pt([-3.3, 0.05], 'given', undefined, 7), arr([-3.3, 0.05], [-2.55, 0.55], 'accent', 3), txt([-2.35, 0.85], 'out?', 'accent', 15),
    txt([2.9, 1.7], 'in a ball?', 'fixed', 14), ...csList(opts, 0.5)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(csCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [truthText([2.9, CS_ROW(answer)], 'no: escapes', 16), { k: 'polyline', pts: box(-1.4, CS_ROW(answer) - 0.3, 4.0, CS_ROW(answer) + 0.3), closed: true, role: 'truth', width: 2.5 }],
  hints: ({ opts, answer }) => {
    const wrong = [0, 1, 2, 3].filter((k) => k !== answer);
    const fits = (k: number) => note([2.9, CS_ROW(k)], `fits r = ${n(CS[opts[k]!].R)}`, 14);
    return [
      [ring([-3.3, 0.05], 0.35)],
      [...[0.55, 1.15, 1.6].map((r) => circ([-3.1, 0.2], r, 'hint', true)), note([-3.1, -1.85], 'escape every ball?', 13)],
      [fits(wrong[0]!)],
      [fits(wrong[1]!)],
    ];
  },
  misconceptions: optMis(4, ({ opts }, k) => [note([2.9, CS_ROW(k)], `fits r = ${n(CS[opts[k]!].R)}`, 14), note([0.5, -1.95], CS[opts[k]!].big ? 'big, but it closes up' : CS[opts[k]!].closed ? 'stays in a ball' : 'open, but bounded', 14)]),
});

// ═════════════ calculus.homeomorphism ═════════════
type HmK = 'square' | 'tri' | 'blob' | 'oval' | 'annulus' | 'two' | 'loop' | 'seg';
function hmPic(k: HmK): El2[] {
  switch (k) {
    case 'square': return [...shade(box(-1, -1, 1, 1), 'accent', 3), { k: 'polyline', pts: box(-1, -1, 1, 1), closed: true, role: 'accent', width: 2 }];
    case 'tri': { const T: V2[] = [[-1.3, -1], [1.3, -1], [0, 1.2]]; return [...shade(T, 'accent', 3), { k: 'polyline', pts: T, closed: true, role: 'accent', width: 2 }]; }
    case 'blob': { const B = lin(0, 2 * PI, 60).map((t): V2 => [(1.1 + 0.3 * Math.sin(3 * t)) * Math.cos(t), (1 + 0.3 * Math.sin(3 * t)) * Math.sin(t)]); return [...shade(B, 'accent', 3), { k: 'polyline', pts: B, closed: true, role: 'accent', width: 2 }]; }
    case 'oval': { const B = lin(0, 2 * PI, 60).map((t): V2 => [1.7 * Math.cos(t), 0.8 * Math.sin(t)]); return [...shade(B, 'accent', 3), { k: 'polyline', pts: B, closed: true, role: 'accent', width: 2 }]; }
    case 'annulus': return [...shade(annulus(0.5, 1.2), 'accent', 3), circ([0, 0], 1.2, 'accent'), circ([0, 0], 0.5, 'accent')];
    case 'two': return [...shade(circPts(0.7, [-1, 0]), 'accent', 3), circ([-1, 0], 0.7, 'accent'), ...shade(circPts(0.7, [1, 0]), 'accent', 3), circ([1, 0], 0.7, 'accent')];
    case 'loop': return [circ([0, 0], 1.1, 'accent')];
    case 'seg': return [seg([-1.4, 0], [1.4, 0], 'accent', 3), pt([-1.4, 0], 'accent', undefined, 5), pt([1.4, 0], 'accent', undefined, 5)];
  }
}
/** Boundary of the four disk-like shapes (each star-shaped about the origin). */
const HM_TRI: V2[] = [[-1.3, -1], [1.3, -1], [0, 1.2]];
const hmOutline = (k: HmK): V2[] => k === 'square' ? box(-1, -1, 1, 1) : k === 'tri' ? HM_TRI
  : k === 'blob' ? lin(0, 2 * PI, 60).map((t): V2 => [(1.1 + 0.3 * Math.sin(3 * t)) * Math.cos(t), (1 + 0.3 * Math.sin(3 * t)) * Math.sin(t)])
    : lin(0, 2 * PI, 60).map((t): V2 => [1.7 * Math.cos(t), 0.8 * Math.sin(t)]);
/** Distance from the origin to a star-shaped polygon's edge in direction t. */
const rayPoly = (poly: readonly V2[]) => (t: number) => {
  const u: V2 = [Math.cos(t), Math.sin(t)]; let best = 0;
  poly.forEach((a, j) => {
    const b = poly[(j + 1) % poly.length]!, d = subV(b, a), D = d[0] * u[1] - u[0] * d[1];
    if (Math.abs(D) < 1e-12) return;
    const s = (d[0] * a[1] - a[0] * d[1]) / D, l = (u[0] * a[1] - u[1] * a[0]) / D;
    if (s > 0 && l >= -1e-9 && l <= 1 + 1e-9) best = Math.max(best, s);
  });
  return best;
};
/** Outlines that blend a circle of radius r0 (centre c, scale sc) into a polygon's outline: the stretch, step by step. */
const morph = (r0: number, poly: readonly V2[], ss: readonly number[], c: V2 = [0, 0], scl = 1): El2[] => {
  const R = rayPoly(poly);
  return ss.map((s): El2 => ({ k: 'polyline', closed: true, role: 'truth', width: s === 1 ? 3 : 1.5, opacity: s === 1 ? 1 : 0.6,
    pts: lin(0, 2 * PI, 120).map((t): V2 => { const r = (1 - s) * r0 + s * R(t); return [c[0] + scl * r * Math.cos(t), c[1] + scl * r * Math.sin(t)]; }) }));
};
const HM_WHY: Partial<Record<HmK, string>> = { annulus: 'a hole: torn', two: 'two pieces: torn', loop: 'outline: no inside', seg: 'squashing glues' };
const hmRubber = defineProbe<{ opts: HmK[]; answer: number }, number>({
  id: 'calculus.homeomorphism/rubber-disk', concept: 'calculus.homeomorphism', pattern: 'pick-picture', prompt: 'Which shape can the rubber disk become?', difficulty: 1,
  generate: (r) => { const { options, answer } = shuffled<HmK>(r, r.pick(['square', 'tri', 'blob', 'oval'] as HmK[]), r.shuffle(['annulus', 'two', 'loop', 'seg'] as HmK[]).slice(0, 3)); return { opts: options, answer }; },
  scene: () => scene2([-3, -2, 3, 2],
    ...shade(circPts(1.1), 'accent', 3), circ([0, 0], 1.1, 'accent'),
    arr([1.25, 0], [2.0, 0], 'given', 2.5), arr([-1.25, 0], [-2.0, 0], 'given', 2.5), arr([0, 1.25], [0, 1.7], 'given', 2.5),
    txt([-2.0, -1.6], 'no tearing', 'given', 15), txt([2.0, -1.6], 'no gluing', 'given', 15)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => optScene(hmPic(o))) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => [...morph(1.1, hmOutline(opts[answer]!), [1 / 3, 2 / 3, 1]), truthText([0, -1.85], 'stretch only', 16)],
  hints: () => [
    [ring([0, 0], 1.3)],
    [note([0, 1.85], 'count holes, pieces', 14)],
    [note([0, -1.6], 'disk: 1 piece, 0 holes', 14)],
    [note([0, -1.95], 'filled, not outline', 14)],
  ],
  misconceptions: optMis(4, ({ opts }, k) => [note([0, 1.85], HM_WHY[opts[k]!] ?? 'count holes, pieces', 15)]),
});

/** x ↦ x/(1 − x²) stretches (−1, 1) onto the whole line: place the image. */
const hmF = (x: number) => x / (1 - x * x);
const hmImage = defineProbe<{ x0: number }, number>({
  id: 'calculus.homeomorphism/stretch-image', concept: 'calculus.homeomorphism', pattern: 'place-point', prompt: 'Where does the marked point land?', difficulty: 2,
  generate: (r) => ({ x0: r.pick([0.6, 0.7, 0.75, 0.8, 0.85, 0.9, -0.6, -0.75, -0.8, -0.9]) }),
  scene: ({ x0 }) => scene2([-6, -1.4, 6, 3.4],
    { k: 'numberline', from: -5, to: 5, step: 0.5, role: 'fixed' },
    { k: 'interval', a: -5, b: 5, y: 2.2, role: 'fixed', openA: true, openB: true },
    ...[-1, -0.5, 0, 0.5, 1].map((u) => txt([5 * u, 2.65], n(u), 'fixed', 12)),
    ...[-0.5, 0, 0.5].map((u) => seg([5 * u, 2.1], [hmF(u), 0.12], 'fixed', 1.2, true)),
    pt([5 * x0, 2.2], 'accent', n(x0), 7), txt([-3.6, 3.15], 'x ↦ x/(1 − x²)', 'given', 18), txt([4.1, 3.15], '(−1, 1)', 'fixed', 14)),
  widget: () => ({ k: 'value', min: -5.5, max: 5.5, step: 0.05, display: 'numberline', start: 0 }),
  truth: ({ x0 }) => hmF(x0),
  tolerance: 0.12,
  reveal: ({ x0 }) => [seg([5 * x0, 2.1], [hmF(x0), 0.1], 'truth', 2.5), truthPoint([hmF(x0), 0], n(hmF(x0), 2))],
  hints: ({ x0 }) => [
    [ring([5 * x0, 2.2], 0.35)],
    [note([0, 1.4], 'near ±1: flung far', 14)],
    [bracket(hmF(x0) - 0.75, hmF(x0) + 0.75, -0.75)],
    [note([0, 1.0], `1 − x² = ${n(1 - x0 * x0, 4)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { x0 }) => Math.abs(p - 5 * x0) < 0.15 && Math.abs(5 * x0 - hmF(x0)) > 0.3, hint: () => [note([0, 1.4], 'not straight down', 14)] },
    { test: (p, { x0 }) => Math.abs(p - x0) < 0.15, hint: () => [note([0, 1.4], 'it stretches outward', 14)] },
    { test: (p, { x0 }) => Math.abs(p - x0 / (1 - Math.abs(x0))) < 0.15, hint: () => [note([0, 1.4], 'divide by 1 − x²', 14)] },
  ],
});

/** Which pair can be stretched into each other? */
type HmS = 'oint' | 'line' | 'circle' | 'sqo' | 'disk' | 'tri' | 'seg' | 'eight' | 'ann';
const HM_SC = 0.6;
function hmShape(k: HmS, c: V2): El2[] {
  const T = (els: El2[]) => placeAll(els, c, HM_SC);
  switch (k) {
    case 'oint': return T([seg([-0.9, 0], [0.9, 0], 'accent', 3), circ([-1.1, 0], 0.2, 'accent'), circ([1.1, 0], 0.2, 'accent')]);
    // the whole line: a solid stretch that fades into dashes at both ends (no arrowheads to confuse with the separator)
    case 'line': return T([seg([-1.0, 0], [1.0, 0], 'accent', 3), seg([1.0, 0], [1.6, 0], 'accent', 2, true), seg([-1.6, 0], [-1.0, 0], 'accent', 2, true)]);
    case 'circle': return T([circ([0, 0], 1.1, 'accent')]);
    case 'sqo': return T([{ k: 'polyline', pts: box(-1, -1, 1, 1), closed: true, role: 'accent', width: 2.5 }]);
    case 'disk': return T([...shade(circPts(1.1), 'accent', 3), circ([0, 0], 1.1, 'accent')]);
    case 'tri': return T(hmPic('tri'));
    case 'seg': return T([seg([-1.1, 0], [1.1, 0], 'accent', 3), pt([-1.1, 0], 'accent', undefined, 5), pt([1.1, 0], 'accent', undefined, 5)]);
    case 'eight': return T([prm((t) => [1.4 * Math.sin(t), 0.8 * Math.sin(2 * t)], 0, 2 * PI, 'accent', 2.5)]);
    case 'ann': return T(hmPic('annulus'));
  }
}
/** Where each shape's end points, loops, crossings and holes are (shape coordinates, before scaling). */
const HM_FEAT: Record<HmS, { ends?: V2[]; loops?: V2[]; cross?: V2[]; holes?: V2[] }> = {
  oint: {}, line: {}, disk: {}, tri: {},
  circle: { loops: [[0, 1.45]] }, sqo: { loops: [[0, 1.4]] }, seg: { ends: [[-1.1, 0], [1.1, 0]] },
  eight: { cross: [[0, 0]], loops: [[-0.9, 1.2], [0.9, 1.2]] }, ann: { holes: [[0, 0]] },
};
type HmPair = readonly [HmS, HmS, string];
const HM_GOOD: HmPair[] = [['oint', 'line', ''], ['circle', 'sqo', ''], ['disk', 'tri', '']];
const HM_BAD: HmPair[] = [['circle', 'line', 'loop vs none'], ['circle', 'seg', 'loop vs ends'], ['eight', 'circle', 'crossing point'], ['seg', 'line', 'ends vs none'], ['ann', 'disk', 'hole vs none']];
const HM_SIDE: V2[] = [[-1.25, 0], [1.25, 0]];
const hmPairPic = (p: HmPair): El2[] => [...hmShape(p[0], HM_SIDE[0]!), txt([0, 0], '⇄', 'given', 22), ...hmShape(p[1], HM_SIDE[1]!)];
/** A feature point of side j of the pair in panel k, in stage coordinates. */
const hmAt = (k: number, j: number, q: V2): V2 => addV(addV(SHEET[k]!, HM_SIDE[j]!), sc(q, HM_SC));
const hmFeat = (opts: readonly HmPair[], f: 'ends' | 'loops' | 'cross' | 'holes') =>
  opts.flatMap((p, k) => [0, 1].flatMap((j) => (HM_FEAT[j === 0 ? p[0] : p[1]][f] ?? []).map((q: V2) => hmAt(k, j, q))));
const hmPairP = defineProbe<{ opts: HmPair[]; answer: number }, number>({
  id: 'calculus.homeomorphism/matching-pair', concept: 'calculus.homeomorphism', pattern: 'pick-picture', prompt: 'Which pair can be stretched into each other?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<HmPair>(r, r.pick(HM_GOOD), r.shuffle([...HM_BAD]).slice(0, 3)); return { opts: options, answer }; },
  scene: ({ opts }) => scene2(SHEET_VIEW, ...sheet(opts.map(hmPairPic)), txt([-2.45, 4.45], 'bend, stretch: yes', 'given', 15), txt([2.45, 4.45], 'tear, glue: no', 'accent', 15)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((p) => optScene(hmPairPic(p))) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => {
    const [a] = opts[answer]!, c = addV(SHEET[answer]!, HM_SIDE[0]!);
    const morphs: El2[] = a === 'oint' ? [truthArrow(hmAt(answer, 0, [1.3, 0]), hmAt(answer, 0, [2.2, 0])), truthArrow(hmAt(answer, 0, [-1.3, 0]), hmAt(answer, 0, [-2.2, 0]))]
      : morph(1.1, a === 'circle' ? box(-1, -1, 1, 1) : HM_TRI, [0.5, 1], c, HM_SC);
    return [{ k: 'polyline', pts: box(SHEET[answer]![0] - 2.25, SHEET[answer]![1] - 1.75, SHEET[answer]![0] + 2.25, SHEET[answer]![1] + 1.75), closed: true, role: 'truth', width: 4 },
      ...morphs, truthText(addV(SHEET[answer]!, [0, -1.4]), 'same shape, stretched', 15)];
  },
  hints: ({ opts, answer }) => {
    const wrong = [0, 1, 2, 3].filter((k) => k !== answer);
    return [
      [note([-3.0, 4.0], 'count ends, loops', 14)],
      [...hmFeat(opts, 'ends').map((q) => mark(q)), note([0, 4.0], 'dots: end points', 13)],
      [...hmFeat(opts, 'loops').map((q) => note(q, 'loop', 12)), ...hmFeat(opts, 'cross').map((q) => ring(q, 0.22)), ...hmFeat(opts, 'holes').map((q) => ring(q, 0.4)),
        note([3.0, 4.0], 'must match', 14)],
      [...strike(wrong[0]!), ...strike(wrong[1]!), note(addV(SHEET[wrong[0]!]!, [0, -1.45]), opts[wrong[0]!]![2], 13), note(addV(SHEET[wrong[1]!]!, [0, -1.45]), opts[wrong[1]!]![2], 13)],
    ];
  },
  misconceptions: optMis(4, ({ opts }, k) => [{ k: 'polyline', pts: box(SHEET[k]![0] - 2.25, SHEET[k]![1] - 1.75, SHEET[k]![0] + 2.25, SHEET[k]![1] + 1.75), closed: true, role: 'hint', width: 3 },
    note(addV(SHEET[k]!, [0, -1.45]), opts[k]![2] || 'count ends, loops', 14)]),
});

// ═════════════ calculus.smooth-functions ═════════════
interface SfF { lab: string; f: (x: number) => number; d: (x: number) => number; why: string }
const SF_FS: SfF[] = [
  { lab: 'f = x|x|', f: (x) => x * Math.abs(x), d: (x) => 2 * Math.abs(x), why: 'slope never negative' },
  { lab: 'f = −x|x|', f: (x) => -x * Math.abs(x), d: (x) => -2 * Math.abs(x), why: 'slope never positive' },
  { lab: 'f = x² if x > 0, else 0', f: (x) => Math.max(x, 0) ** 2, d: (x) => 2 * Math.max(x, 0), why: 'flat for x < 0' },
];
const SF_N = 25;
const sfDeriv = defineProbe<{ k: number }, number[]>({
  id: 'calculus.smooth-functions/sketch-slope', concept: 'calculus.smooth-functions', pattern: 'sketch-curve', prompt: 'Sketch the slope f′(x).', difficulty: 2,
  generate: (r) => ({ k: r.int(0, SF_FS.length - 1) }),
  scene: ({ k }) => scene2([-2.5, -4.8, 2.5, 5.1],
    ...axes(-2.2, 2.2, -4.6, 4.6), ...xticks([-2, -1, 1, 2], 0), ...yticks([-4, -2, 2, 4], 0),
    crv(SF_FS[k]!.f, -2, 2, 'fixed', 2.5, true), txt([1.85, SF_FS[k]!.f(1.85) + (SF_FS[k]!.f(1.85) >= 0 ? -0.5 : 0.5)], 'f', 'fixed', 16),
    txt([0, 4.85], SF_FS[k]!.lab, 'given', 18)),
  widget: () => ({ k: 'sketch', from: -2, to: 2, samples: SF_N, yMin: -4.5, yMax: 4.5 }),
  truth: ({ k }) => lin(-2, 2, SF_N).map(SF_FS[k]!.d),
  tolerance: 0.5,
  reveal: ({ k }) => [crv(SF_FS[k]!.d, -2, 2, 'truth', 3), truthPoint([0, 0], 'corner here')],
  hints: ({ k }) => [
    [ring([0, 0], 0.35)],
    [note([-1.1, 3.8], SF_FS[k]!.why, 14)],
    [mark([-1, SF_FS[k]!.d(-1)]), mark([1, SF_FS[k]!.d(1)])],
    [crv(SF_FS[k]!.d, 0, 2, 'hint', 3)],
  ],
  misconceptions: [
    { test: (s, { k }) => rmsOf(s, lin(-2, 2, SF_N).map((x) => 2 * x * Math.sign(SF_FS[k]!.d(1)))) < 0.6 && k < 2, hint: () => [note([-1.1, 3.2], 'left side: sign?', 14)] },
    { test: (s, { k }) => rmsOf(s, lin(-2, 2, SF_N).map(SF_FS[k]!.f)) < 0.5, hint: () => [note([-1.1, 3.2], 'slope, not height', 14)] },
  ],
});

/** f = ±xᵐ|x|: each derivative lowers the power by one, so the m-th is still a smooth-looking |x| shape and the
 *  (m+1)-th jumps. Count the derivatives that stay continuous: |x| → 0, x|x| → 1, x²|x| → 2, x³|x| → 3. */
const SF_PANEL: V2[] = [[-2.3, 1.4], [2.3, 1.4], [-2.3, -1.9], [2.3, -1.9]];
const SF_PRIME = ['f', 'f′', 'f″', 'f‴', 'f⁗'];
/** j-th derivative of ±xᵐ|x| away from 0: c·x^(m−j)|x| for j ≤ m, c·sign x for j = m + 1, 0 beyond. */
function sfDer(m: number, a: number, j: number): { f: (x: number) => number; s: string } {
  const c = a * fact(m + 1) / fact(m + 1 - Math.min(j, m + 1)), cs = (c < 0 ? '−' : '') + (Math.abs(c) === 1 ? '' : String(Math.abs(c)));
  if (j <= m) { const q = m - j; return { f: (x) => c * x ** q * Math.abs(x), s: `${cs}${pw('x', q)}|x|` }; }
  if (j === m + 1) return { f: (x) => c * Math.sign(x), s: `${cs}${Math.abs(c) === 1 ? '' : '·'}sign x` };
  return { f: () => 0, s: 'none at 0' };
}
/** One derivative in its own small panel: self-scaled to fit, split at 0 so a jump shows as a gap. */
function sfPanel(m: number, a: number, j: number, role: Role): El2[] {
  const [cx, cy] = SF_PANEL[j]!, d = sfDer(m, a, j), top = Math.max(1e-9, ...lin(-1.5, 1.5, 31).map((x) => Math.abs(d.f(x))));
  const P = (x: number): V2 => [cx + x * 1.1, cy + (0.9 * d.f(x)) / top];
  const jump = j === m + 1, dead = j > m + 1;
  return [
    prm(P, -1.5, jump || dead ? -0.02 : 1.5, role, 3), ...(jump || dead ? [prm(P, 0.02, 1.5, role, 3)] : []),
    ...(jump ? [circ(P(-0.02), 0.07, role), circ(P(0.02), 0.07, role)] : dead ? [circ([cx, cy], 0.09, role)] : []),
    txt([cx + 0.3, cy + 1.08], `= ${d.s}`, role, 15),
  ];
}
const sfFrame = (j: number): El2[] => { const [cx, cy] = SF_PANEL[j]!; return [{ k: 'polyline', pts: box(cx - 2.0, cy - 1.3, cx + 2.0, cy + 1.35), closed: true, role: 'fixed', width: 1 }, seg([cx - 1.8, cy], [cx + 1.8, cy], 'fixed', 1), seg([cx, cy - 1.15], [cx, cy + 0.85], 'fixed', 1), txt([cx - 1.65, cy + 1.08], SF_PRIME[j]!, 'fixed', 16)]; };
const sfHow = defineProbe<{ m: number; a: number }, number>({
  id: 'calculus.smooth-functions/how-many-derivatives', concept: 'calculus.smooth-functions', pattern: 'count', prompt: 'How many derivatives stay continuous?', difficulty: 2,
  generate: (r) => ({ m: r.int(0, 3), a: r.sign() }),
  scene: ({ m, a }) => scene2([-4.5, -3.6, 4.5, 3.4], ...[0, 1, 2, 3].flatMap(sfFrame), ...sfPanel(m, a, 0, 'given'),
    txt([-2.3, 3.1], 'count unbroken ones', 'fixed', 14)),
  widget: () => ({ k: 'count', max: 4, start: 4 }),
  truth: ({ m }) => m,
  reveal: ({ m, a }) => [...[1, 2, 3].flatMap((j) => sfPanel(m, a, j, j === m + 1 ? 'truth' : 'fixed')),
    truthText([0, -3.4], m === 3 ? 'f⁗ jumps: 3' : `${SF_PRIME[m + 1]} breaks: ${m}`, 17)],
  hints: ({ m, a }) => [
    sfPanel(m, a, 1, 'hint'),
    sfPanel(m, a, 2, 'hint'),
    sfPanel(m, a, 3, 'hint'),
    [m < 3 ? ring(SF_PANEL[m + 1]!, 0.4) : note([0, -3.4], `f⁗ = ${sfDer(m, a, 4).s}`, 15), note([2.3, 3.1], 'stop at a break', 14)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === m + 1, hint: ({ m }) => [note([0, -3.4], m < 3 ? `${SF_PRIME[m + 1]} is broken` : 'f⁗ is broken', 14)] },
    { test: (p, { m }) => p === 4 && m < 3, hint: () => [note([0, -3.4], 'look at x = 0', 14)] },
    { test: (p, { m }) => p === 0 && m > 0, hint: () => [note([0, -3.4], 'f′ has no jump', 14)] },
  ],
});

/** Which graph is smooth everywhere? The four graphs are also drawn on the stage, where the hints lay f′ and then
 *  f″ over each: a corner shows as a jump in f′, x|x| only as a jump in f″. */
type SfK = 'cube' | 'sine' | 'para' | 'cubic2' | 'abs' | 'xabs' | 'cusp' | 'jump' | 'kink';
type SfG = { f: (x: number) => number; d1: (x: number) => number; d2: (x: number) => number; brk: number | null; lab: string; why: string };
const sgn = (x: number) => (x < 0 ? -1 : 1);
const SF_G: Record<SfK, SfG> = {
  cube: { f: (x) => 0.25 * x ** 3, d1: (x) => 0.75 * x * x, d2: (x) => 1.5 * x, brk: null, lab: 'x³/4', why: '' },
  sine: { f: (x) => Math.sin(1.5 * x), d1: (x) => 1.5 * Math.cos(1.5 * x), d2: (x) => -2.25 * Math.sin(1.5 * x), brk: null, lab: 'sin 1.5x', why: '' },
  para: { f: (x) => 0.4 * x * x - 0.8, d1: (x) => 0.8 * x, d2: () => 0.8, brk: null, lab: '0.4x² − 0.8', why: '' },
  cubic2: { f: (x) => 0.3 * (x ** 3 - 3 * x), d1: (x) => 0.9 * x * x - 0.9, d2: (x) => 1.8 * x, brk: null, lab: '0.3(x³ − 3x)', why: '' },
  abs: { f: (x) => 0.7 * Math.abs(x) - 0.6, d1: (x) => 0.7 * sgn(x), d2: () => 0, brk: 0, lab: '0.7|x| − 0.6', why: 'f′ jumps at 0' },
  xabs: { f: (x) => 0.35 * x * Math.abs(x), d1: (x) => 0.7 * Math.abs(x), d2: (x) => 0.7 * sgn(x), brk: 0, lab: '0.35·x|x|', why: 'f″ jumps at 0' },
  cusp: { f: (x) => Math.sqrt(Math.abs(x)) - 0.6, d1: (x) => sgn(x) / (2 * Math.sqrt(Math.abs(x) + 1e-9)), d2: (x) => -1 / (4 * Math.abs(x) ** 1.5 + 1e-9), brk: 0, lab: '√|x| − 0.6', why: 'f′ blows up at 0' },
  jump: { f: (x) => (x < 0.3 ? -0.5 : 0.6) + 0.2 * x, d1: () => 0.2, d2: () => 0, brk: 0.3, lab: 'step', why: 'f itself jumps' },
  kink: { f: (x) => (x < -0.4 ? 0.5 * (x + 0.4) : -0.9 * (x + 0.4)) + 0.6, d1: (x) => (x < -0.4 ? 0.5 : -0.9), d2: () => 0, brk: -0.4, lab: 'bent line', why: 'f′ jumps: corner' },
};
/** A function drawn in pieces split at its break (so a jump shows as a gap, not a wall), clamped to the panel. */
const sfCurve = (g: SfG, f: (x: number) => number, role: Role, width = 3, dash = false): El2[] => {
  const F = clampF(f, -1.6, 1.6);
  return g.brk === null ? [crv(F, -2, 2, role, width, dash)] : [crv(F, -2, g.brk - 0.02, role, width, dash), crv(F, g.brk + 0.02, 2, role, width, dash)];
};
const sfPic = (k: SfK): El2[] => [...axes(-2.1, 2.1, -1.6, 1.6), ...sfCurve(SF_G[k], SF_G[k].f, 'given'), txt([-1.0, 1.45], SF_G[k].lab, 'fixed', 14)];
type SfPickI = { opts: SfK[]; answer: number };
const sfPick = defineProbe<SfPickI, number>({
  id: 'calculus.smooth-functions/pick-smooth', concept: 'calculus.smooth-functions', pattern: 'pick-picture', prompt: 'Which one is smooth everywhere?', difficulty: 2,
  generate: (r) => { const { options, answer } = shuffled<SfK>(r, r.pick(['cube', 'sine', 'para', 'cubic2'] as SfK[]), r.shuffle(['abs', 'xabs', 'cusp', 'jump', 'kink'] as SfK[]).slice(0, 3)); return { opts: options, answer }; },
  scene: ({ opts }) => scene2(SHEET_VIEW, ...sheet(opts.map(sfPic)), txt([-2.6, 4.48], 'smooth: f, f′, f″ … unbroken', 'given', 15)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => optScene(sfPic(o))) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => {
    const g = SF_G[opts[answer]!]!, c = SHEET[answer]!;
    return [...placeAll([...sfCurve(g, g.f, 'truth', 3.5), ...sfCurve(g, g.d1, 'truth', 2), ...sfCurve(g, g.d2, 'truth', 1.6, true)], c, 1), truthText([c[0] + 1.2, c[1] - 1.45], 'f, f′, f″ unbroken', 13)];
  },
  hints: ({ opts, answer }) => {
    const over = (pick: (g: SfG) => (x: number) => number, w: number, dash: boolean) => opts.flatMap((k, j) => placeAll(sfCurve(SF_G[k], pick(SF_G[k]), 'hint', w, dash), SHEET[j]!, 1));
    const wrong = [0, 1, 2, 3].filter((j) => j !== answer).sort((x, y) => Number(opts[x] === 'xabs') - Number(opts[y] === 'xabs')).slice(0, 2);
    return [
      [...SHEET.map((c) => ring(c, 0.3)), note([2.4, 4.48], 'look at x = 0', 13)],
      [...over((g) => g.d1, 2, false), note([1.3, 4.1], 'amber: slope f′', 13)],
      [...over((g) => g.d2, 1.6, true), note([3.7, 4.1], 'dashed: f″', 13)],
      [...wrong.flatMap(strike)],
    ];
  },
  misconceptions: optMis<SfPickI>(4, ({ opts }, k) => [ring(SHEET[k]!, 0.35), note([-2.6, 4.1], SF_G[opts[k]!].why || 'look at x = 0', 13)]),
});

// ═════════════ calculus.tangent-plane ═════════════
interface TpI { a: number; b: number; x0: number; y0: number; dx: number; dy: number }
const tpF = ({ a, b }: TpI) => (x: number, y: number) => a * x * x + b * y * y;
const tpZ = (i: TpI) => tpF(i)(i.x0, i.y0) + 2 * i.a * i.x0 * i.dx + 2 * i.b * i.y0 * i.dy;
/** Lift Q onto the tangent plane of the bowl at P. */
const tpLift = defineProbe<TpI, V3>({
  id: 'calculus.tangent-plane/lift-onto-plane', concept: 'calculus.tangent-plane', pattern: 'place-point', prompt: 'Lift Q onto the tangent plane at P.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: TpI = { a: r.pick([0.5, 1]), b: r.pick([0.5, 1]), x0: r.pick([-1, -0.5, 0.5, 1]), y0: r.pick([-1, -0.5, 0.5, 1]), ...r.pick([{ dx: 0.5, dy: 0 }, { dx: 0, dy: 0.5 }, { dx: -0.5, dy: 0 }, { dx: 0, dy: -0.5 }, { dx: 0.5, dy: 0.5 }]) };
      const z = tpZ(i), zq = tpF(i)(i.x0 + i.dx, i.y0 + i.dy);
      if (Math.abs(z) >= 0.4 && Math.abs(zq - z) >= 0.25) return i;
    }
  },
  scene: (i) => {
    const f = tpF(i), g = lin(-1.5, 1.5, 7), Q: V3 = [i.x0 + i.dx, i.y0 + i.dy, 0];
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      ...g.map((x): El3 => ({ k: 'path3', pts: lin(-1.5, 1.5, 41).map((y): V3 => [x, y, f(x, y)]).filter((q) => q[2] <= 2.6), role: 'fixed' })),
      ...g.map((y): El3 => ({ k: 'path3', pts: lin(-1.5, 1.5, 41).map((x): V3 => [x, y, f(x, y)]).filter((q) => q[2] <= 2.6), role: 'fixed' })),
      { k: 'point3', at: [i.x0, i.y0, f(i.x0, i.y0)], role: 'accent', size: 0.08, label: 'P' },
      { k: 'segment3', a: [i.x0, i.y0, 0], b: [i.x0, i.y0, f(i.x0, i.y0)], role: 'fixed', dash: true },
      { k: 'point3', at: Q, role: 'given', size: 0.06 },
      { k: 'text3', at: [Q[0] + 0.4, Q[1] - 0.4, 0.1], text: 'Q' },
      { k: 'segment3', a: Q, b: [Q[0], Q[1], 3], role: 'fixed', dash: true },
      { k: 'text3', at: [-1.8, -1.8, 3.2], text: `z = ${i.a === 1 ? '' : '½'}x² + ${i.b === 1 ? '' : '½'}y²` },
    ], { distance: 7.5, target: [0, 0, 0.9] });
  },
  widget: (i) => ({ k: 'point3', start: [i.x0 + i.dx, i.y0 + i.dy, 0] }),
  truth: (i) => [i.x0 + i.dx, i.y0 + i.dy, tpZ(i)],
  tolerance: 0.2,
  reveal: (i) => {
    const f = tpF(i), P: V3 = [i.x0, i.y0, f(i.x0, i.y0)], fx = 2 * i.a * i.x0, fy = 2 * i.b * i.y0;
    return [{ k: 'plane3', point: P, normal: [-fx, -fy, 1], size: 1.6, role: 'truth', opacity: 0.35 }, { k: 'point3', at: [i.x0 + i.dx, i.y0 + i.dy, tpZ(i)], role: 'truth', size: 0.08, label: `z = ${n(tpZ(i), 2)}` }];
  },
  hints: (i) => {
    const f = tpF(i), P: V3 = [i.x0, i.y0, f(i.x0, i.y0)], fx = 2 * i.a * i.x0, fy = 2 * i.b * i.y0, rise = fx * i.dx + fy * i.dy;
    const dirV: V3 = [i.dx, i.dy, rise];
    return [
      [ring3(P, 0.25)],
      [nudge3(P, [P[0] + dirV[0] * 0.6, P[1] + dirV[1] * 0.6, P[2] + dirV[2] * 0.6], 'tangent slope')],
      [note3([P[0], P[1], P[2] + 1.3], `x-slope ${n(fx)}, y-slope ${n(fy)}`)],
      [{ k: 'segment3', a: [P[0] - dirV[0] * 0.8, P[1] - dirV[1] * 0.8, P[2] - dirV[2] * 0.8], b: [P[0] + dirV[0] * 0.6, P[1] + dirV[1] * 0.6, P[2] + dirV[2] * 0.6], role: 'hint' }, note3([P[0], P[1], P[2] + 1.8], 'rise = slope × step')],
    ];
  },
  misconceptions: [{ test: (p, i) => Math.abs(p[2] - tpF(i)(i.x0 + i.dx, i.y0 + i.dy)) < 0.15 && Math.hypot(p[0] - i.x0 - i.dx, p[1] - i.y0 - i.dy) < 0.2, hint: (i) => [note3([i.x0, i.y0, 3], 'plane, not bowl')] }],
});

/** Zoom far in at P: what do the contours look like? */
type TpZ = 'lines' | 'rings' | 'turned' | 'blank';
const tpLens = (k: TpZ, g: V2): El2[] => {
  const u = unit(g), t = perp(u), Rl = 1.5;
  const chord = (c: number, d: V2, nrm: V2): El2 => { const h = Math.sqrt(Math.max(0, Rl * Rl - c * c)); return seg(addV(sc(nrm, c), sc(d, -h)), addV(sc(nrm, c), sc(d, h)), 'given', 2); };
  const body: El2[] = k === 'lines' ? [-1.2, -0.6, 0, 0.6, 1.2].map((c) => chord(c, t, u))
    : k === 'turned' ? [-1.2, -0.6, 0, 0.6, 1.2].map((c) => chord(c, u, t))
      : k === 'rings' ? [0.4, 0.8, 1.2].map((r) => circ([0, 0], r, 'given')) : [txt([0, -0.6], '', 'fixed', 12)];
  return [circ([0, 0], Rl, 'fixed'), ...body, pt([0, 0], 'accent', undefined, 5)];
};
const tpZoom = defineProbe<{ a: number; b: number; p: V2; opts: TpZ[]; answer: number }, number>({
  id: 'calculus.tangent-plane/zoom-in', concept: 'calculus.tangent-plane', pattern: 'pick-picture', prompt: 'Zoom far in at P: which view?', difficulty: 2,
  generate: (r) => {
    const { options, answer } = shuffled<TpZ>(r, 'lines', ['rings', 'turned', 'blank']);
    return { a: r.pick([0.5, 1]), b: r.pick([1, 2]), p: r.pick<V2>([[1, 0.5], [-1, 0.5], [1.2, -0.4], [-0.5, -0.9], [0.4, 1], [1.5, 0]]), opts: options, answer };
  },
  scene: ({ a, b, p }) => scene2([-3.3, -2.6, 3.3, 2.6], GRID,
    ...[0.5, 1, 2, 3, 4.5].map((c) => prm((t) => [Math.sqrt(c / a) * Math.cos(t), Math.sqrt(c / b) * Math.sin(t)], 0, 2 * PI, 'fixed', 1.4, true)),
    pt(p, 'accent', 'P', 6), circ(p, 0.3, 'accent'), txt([-2.2, 2.25], 'contours of f', 'given', 15), txt([2.2, 2.25], 'zoom ×100', 'accent', 15)),
  widget: ({ a, b, p, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-1.8, -1.7, 1.8, 1.7], ...tpLens(o, [2 * a * p[0], 2 * b * p[1]]))) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b, p }) => { const g = unit([2 * a * p[0], 2 * b * p[1]]), t = perp(g); return [seg(subV(p, sc(t, 0.8)), addV(p, sc(t, 0.8)), 'truth', 3), truthText([0, -2.3], 'straight, parallel lines', 15)]; },
  hints: ({ a, b, p }) => [
    [ring(p, 0.45)],
    [note([0, -2.3], 'tiny piece ≈ a plane', 15)],
    [note([0, -1.85], 'plane: straight contours', 15)],
    [arr(p, addV(p, sc(unit([2 * a * p[0], 2 * b * p[1]]), 0.9)), 'hint', 3, '∇f')],
  ],
  misconceptions: optMis(4, ({ opts }, k) => [note([0, -1.85], opts[k] === 'rings' ? 'zoom flattens bends' : opts[k] === 'turned' ? 'contours ⟂ ∇f' : 'still tilted here', 15)]),
});

// ═════════════ calculus.directional-derivative ═════════════
/** Level lines f = c of the linear f = g·x for every integer c, at distance c/|g| along ∇f (so a steeper f has
 *  closer lines), labelled with their level. An arrow v from the origin ends on the level g·v. */
function ddLevels(g: V2, R = 3.1): El2[] {
  const m = Math.hypot(...g), u = unit(g), t = perp(u), every = 1 / m >= 0.45 ? 1 : 2, out: El2[] = [];
  for (let c = -12; c <= 12; c++) {
    if (Math.abs(c / m) > 4.7) continue;
    out.push(prm((s) => addV(sc(u, c / m), sc(t, s)), -6, 6, 'fixed', c === 0 ? 1.6 : 1.0, c !== 0));
    if (c % every) continue;
    const at = [2.75, -2.75].map((s) => addV(sc(u, c / m), sc(t, s))).find((q) => Math.abs(q[0]) <= R && Math.abs(q[1]) <= R);
    if (at) out.push(txt(at, c === 0 ? 'f = 0' : n(c), 'fixed', 11));
  }
  return out;
}
/** ∇f and a velocity arrow over the level lines of f: rate of climb. */
const ddRate = defineProbe<{ g: V2; v: V2 }, number>({
  id: 'calculus.directional-derivative/climb-rate', concept: 'calculus.directional-derivative', pattern: 'set-value', prompt: 'How fast does the walker climb?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const g: V2 = [r.int(-2, 2), r.int(-2, 2)], v: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (Math.hypot(...g) > 0.9 && Math.hypot(...v) > 0.9 && g[0] * v[0] + g[1] * v[1] !== 0 && Math.abs(g[0] * v[0] + g[1] * v[1]) !== Math.round(Math.hypot(...g) * Math.hypot(...v))) return { g, v };
    }
  },
  scene: ({ g, v }) => scene2([-3.3, -3.3, 3.3, 3.3], GRID, ...ddLevels(g),
    pt([0, 0], 'given', undefined, 7), arr([0, 0], g, 'accent', 3.5, '∇f'), arr([0, 0], v, 'given', 3.5, 'v'),
    txt([-2.3, 3.05], 'lines: levels of f', 'fixed', 13), txt([2.3, 3.05], 'v: move in 1 s', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ g, v }) => g[0] * v[0] + g[1] * v[1],
  reveal: ({ g, v }) => {
    const u = unit(g), pr = sc(u, (g[0] * v[0] + g[1] * v[1]) / Math.hypot(...g));
    return [seg(v, pr, 'truth', 1.5, true), truthArrow([0, 0], pr), truthText([1.6, -2.9], `${n(g[0])}·${n(v[0])} + ${n(g[1])}·${n(v[1])} = ${n(g[0] * v[0] + g[1] * v[1])}`, 18)];
  },
  hints: ({ g, v }) => [
    [ring(g, 0.35), ring(v, 0.35)],
    [note([1.6, -2.9], 'rate = ∇f · v', 16)],
    [note([1.6, -2.45], g[0] * v[0] + g[1] * v[1] > 0 ? 'v goes uphill: +' : 'v goes downhill: −', 14), note([-1.6, -2.45], 'count lines crossed', 14)],
    [note([1.6, -2.0], `${n(g[0])}·${n(v[0])} + …`, 15)],
  ],
  misconceptions: [
    { test: (p, { g, v }) => p === Math.round(Math.hypot(...g) * Math.hypot(...v)), hint: () => [note([1.6, -2.45], 'only uphill part', 14)] },
    { test: (p, { g, v }) => p === -(g[0] * v[0] + g[1] * v[1]), hint: () => [note([1.6, -2.45], 'check the sign', 14)] },
    { test: (p, { g, v }) => p === g[0] * v[0] && g[1] * v[1] !== 0, hint: () => [note([1.6, -2.45], 'add the y part', 14)] },
  ],
});

/** Rates along two arrows are known: the rate along a mix of them (∇f · v is linear in v). */
const ddCo = (a: number) => (a === 1 ? '' : a === -1 ? '−' : n(a));
const ddMix = (a: number, b: number) => `w = ${ddCo(a)}v₁ ${b < 0 ? '−' : '+'} ${ddCo(Math.abs(b))}v₂`;
const DD_VS: V2[] = [[1, 0], [0, 1], [1, 1], [-1, 1], [1, -1], [2, 0], [0, -1], [-1, 0], [2, 1], [1, 2]];
const ddCombine = defineProbe<{ g: V2; v1: V2; v2: V2; a: number; b: number }, number>({
  id: 'calculus.directional-derivative/combine-arrows', concept: 'calculus.directional-derivative', pattern: 'set-value', prompt: 'How fast does f change along w?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const g: V2 = [r.int(-2, 2), r.int(-2, 2)], [v1, v2] = r.shuffle([...DD_VS]).slice(0, 2) as [V2, V2], a = r.pick([-1, 1, 2]), b = r.pick([-1, 1, 2]);
      const r1 = dot(g, v1), r2 = dot(g, v2), t = a * r1 + b * r2, w = addV(sc(v1, a), sc(v2, b));
      if (Math.abs(v1[0] * v2[1] - v1[1] * v2[0]) < 0.5 || r1 === 0 || r2 === 0 || r1 === r2 || t === 0 || t === r1 + r2 || Math.abs(t) > 12) continue;
      if (Math.hypot(...w) < 0.9 || [w, sc(v1, a)].some((q) => Math.abs(q[0]) > 3.1 || Math.abs(q[1]) > 2.9)) continue;
      return { g, v1, v2, a, b };
    }
  },
  scene: ({ g, v1, v2, a, b }) => scene2([-3.6, -3.4, 3.6, 3.4], GRID, pt([0, 0], 'given', undefined, 7),
    arr([0, 0], v1, 'given', 3, 'v₁'), arr([0, 0], v2, 'given', 3, 'v₂'), arr([0, 0], addV(sc(v1, a), sc(v2, b)), 'accent', 3.5, 'w'),
    txt([-2.2, 3.05], `along v₁: ḟ = ${n(dot(g, v1))}`, 'given', 15), txt([-2.2, 2.55], `along v₂: ḟ = ${n(dot(g, v2))}`, 'given', 15),
    txt([2.2, 3.05], ddMix(a, b), 'accent', 17)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, display: 'slider', start: 0 }),
  truth: ({ g, v1, v2, a, b }) => a * dot(g, v1) + b * dot(g, v2),
  reveal: ({ g, v1, v2, a, b }) => {
    const p1 = sc(v1, a), w = addV(p1, sc(v2, b));
    return [truthArrow([0, 0], p1, `${ddCo(a) || '1'}v₁`), truthArrow(p1, w, `${b < 0 ? '−' : ''}${ddCo(Math.abs(b))}v₂`),
      truthText([2.2, -3.0], `${n(a)}·${n(dot(g, v1))} + ${n(b)}·${n(dot(g, v2))} = ${n(a * dot(g, v1) + b * dot(g, v2))}`, 18)];
  },
  hints: ({ g, v1, v2, a, b }) => {
    const p1 = sc(v1, a), w = addV(p1, sc(v2, b));
    return [
      [{ k: 'polyline', pts: box(1.0, 2.78, 3.4, 3.32), closed: true, role: 'hint', width: 2.5 }],
      [note([2.2, -2.45], 'ḟ is linear in v', 15)],
      [arr([0, 0], p1, 'hint', 2.5, `${ddCo(a) || '1'}v₁`), arr(p1, w, 'hint', 2.5, `${b < 0 ? '−' : ''}${ddCo(Math.abs(b))}v₂`)],
      [note([2.2, -3.0], `${n(a)}·(${n(dot(g, v1))}) + …`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { g, v1, v2 }) => p === dot(g, v1) + dot(g, v2), hint: () => [note([2.2, -2.45], 'scale each rate', 15)] },
    { test: (p, { g, v1, v2, a, b }) => p === a * dot(g, v1) - b * dot(g, v2) && b * dot(g, v2) !== 0, hint: () => [note([2.2, -2.45], 'keep the signs', 15)] },
    { test: (p, { g, v1, v2, a, b }) => p === a * dot(g, v2) + b * dot(g, v1) && a !== b, hint: () => [note([2.2, -2.45], 'v₁ goes with its rate', 15)] },
  ],
});

/** Turn the unit arrow full circle: sketch the climb rate against its angle. */
const DD_N = 31;
const ddTurn = defineProbe<{ m: number; pg: number }, number[]>({
  id: 'calculus.directional-derivative/turn-arrow', concept: 'calculus.directional-derivative', pattern: 'sketch-curve', prompt: 'Sketch climb rate against arrow angle.', difficulty: 2,
  generate: (r) => ({ m: r.pick([1, 1.5, 2]), pg: r.int(1, 11) * 30 * DEG }),
  scene: ({ m, pg }) => {
    const C: V2 = [-2.5, 0];
    return scene2([-4.1, -2.8, 6.9, 2.8],
      circ(C, 1, 'fixed', true), pt(C, 'given', undefined, 5), arr(C, addV(C, [m * 0.7 * Math.cos(pg), m * 0.7 * Math.sin(pg)]), 'accent', 3.5, `|∇f| = ${n(m)}`),
      arr(C, addV(C, [1, 0]), 'given', 2), txt(addV(C, [1.55, 0]), 'φ = 0', 'given', 13), { k: 'arc', c: C, r: 0.4, a0: 0, a1: pg, role: 'fixed', label: 'φ of ∇f' },
      ...axes(0, 6.6, -2.4, 2.4), ...xticks([PI, 2 * PI], 0, (x) => (x < 4 ? 'π' : '2π'), 13), ...yticks([-2, -1, 1, 2], 0),
      txt([6.75, 0.15], 'φ', 'fixed', 15), txt([0.6, 2.6], 'rate', 'fixed', 13));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: DD_N, yMin: -2.4, yMax: 2.4 }),
  truth: ({ m, pg }) => lin(0, 2 * PI, DD_N).map((p) => m * Math.cos(p - pg)),
  reveal: ({ m, pg }) => [crv((p) => m * Math.cos(p - pg), 0, 2 * PI, 'truth', 3), truthPoint([pg, m], 'along ∇f')],
  hints: ({ m, pg }) => [
    [ring(addV([-2.5, 0], [m * 0.7 * Math.cos(pg), m * 0.7 * Math.sin(pg)]), 0.3)],
    [note([3.2, 2.55], 'max along ∇f', 14)],
    [mark([pg, m], 'peak'), mark([(pg + PI) % (2 * PI), -m], 'dip')],
    [crv((p) => m * Math.cos(p - pg), Math.max(0, pg - 0.6), Math.min(2 * PI, pg + 0.6), 'hint', 3)],
  ],
  misconceptions: [{ test: (s, { m, pg }) => rmsOf(s, lin(0, 2 * PI, DD_N).map((p) => m * Math.sin(p - pg))) < 0.4, hint: () => [note([3.2, 2.55], 'peak points along ∇f', 14)] }],
});

// ═════════════ calculus.inverse-function-theorem ═════════════
type IfnMap = 'polar' | 'fold' | 'cubic' | 'foldy';
/** The maps carry a small shear so the two folded sheets land side by side instead of exactly on top (det J unchanged).
 *  `cut`: where lines are split into sheets ('u' or 'v' values); `far`: which side is drawn faint; `pair`: two domain
 *  points with the same image, one on each side of the fold. */
type IfnM = { f: (u: number, v: number) => V2; img: (p: V2) => V2; fail: (u: number, v: number) => number; truth: V2; det: string; lab: string;
  cut: { along: 'u' | 'v'; at: number[] }; far: (u: number, v: number) => boolean; pair: [V2, V2] };
const ifnCubicPair = (): [V2, V2] => {
  const g = (u: number) => u ** 3 - 3 * u, t = g(0.6); let a = 1, b = 2;
  for (let k = 0; k < 50; k++) { const m = (a + b) / 2; if (g(m) < t) a = m; else b = m; }
  const u2 = (a + b) / 2; return [[0.6, 0.5], [u2, 0.5 + 0.3 * (0.6 - u2)]];
};
const IFN: Record<IfnMap, IfnM> = {
  polar: { f: (u, v) => [u * Math.cos(v), u * Math.sin(v)], img: (p) => [3.2 + 0.75 * p[0], 0.75 * p[1]], fail: (u) => Math.abs(u), truth: [0, 0.5], det: 'det J = u', lab: '(u cos v, u sin v)',
    cut: { along: 'u', at: [0] }, far: (u) => u > 0, pair: [[0, -0.8], [0, 0.8]] },
  fold: { f: (u, v) => [u * u, v + 0.35 * u], img: (p) => [3.2 + 0.75 * (p[0] - 2), 0.75 * p[1]], fail: (u) => Math.abs(u), truth: [0, 0.5], det: 'det J = 2u', lab: '(u², v + 0.35u)',
    cut: { along: 'u', at: [0] }, far: (u) => u > 0, pair: [[0.8, 0.2], [-0.8, 0.76]] },
  cubic: { f: (u, v) => [u ** 3 - 3 * u, v + 0.3 * u], img: (p) => [3.2 + 0.75 * p[0], 0.75 * p[1]], fail: (u) => Math.min(Math.abs(u - 1), Math.abs(u + 1)), truth: [1, 0.5], det: 'det J = 3u² − 3', lab: '(u³ − 3u, v + 0.3u)',
    cut: { along: 'u', at: [-1, 1] }, far: (u) => Math.abs(u) < 1, pair: ifnCubicPair() },
  foldy: { f: (u, v) => [u + 0.35 * v, v * v], img: (p) => [3.2 + 0.75 * p[0], 0.9 * (p[1] - 1.1)], fail: (_u, v) => Math.abs(v), truth: [0.8, 0], det: 'det J = 2v', lab: '(u + 0.35v, v²)',
    cut: { along: 'v', at: [0] }, far: (_u, v) => v > 0, pair: [[0.2, -0.8], [-0.36, 0.8]] },
};
const IFN_C: V2 = [-3, 0];
/** Image of one grid line, split into sheets at the fold, the far sheet faint. */
const ifnImgLine = (M: IfnM, path: (s: number) => [number, number], s0: number, s1: number, role: Role): El2[] => {
  const cuts = [s0, ...lin(s0, s1, 400).filter((s, k, all) => k > 0 && M.far(...path(all[k - 1]!)) !== M.far(...path(s))), s1];
  return cuts.slice(1).map((e, k) => { const a = cuts[k]!, mid = path((a + e) / 2); return { ...prm((s) => M.img(M.f(...path(s))), a, e, role, 1.3), opacity: M.far(...mid) ? 0.4 : 1 }; });
};
const ifnGrid = (m: IfnMap): El2[] => {
  const M = IFN[m];
  return [
    ...lin(-2, 2, 9).flatMap((u) => [seg(addV(IFN_C, [u, -1.5]), addV(IFN_C, [u, 1.5]), 'x', 1.3), ...ifnImgLine(M, (v) => [u, v], -1.5, 1.5, 'x')]),
    ...lin(-1.5, 1.5, 7).flatMap((v) => [seg(addV(IFN_C, [-2, v]), addV(IFN_C, [2, v]), 'y', 1.3), ...ifnImgLine(M, (u) => [u, v], -2, 2, 'y')]),
  ];
};
const ifnFail = defineProbe<{ m: IfnMap }, V2>({
  id: 'calculus.inverse-function-theorem/where-it-folds', concept: 'calculus.inverse-function-theorem', pattern: 'place-point', prompt: 'Tap where the map can’t be undone locally.', difficulty: 3,
  generate: (r) => ({ m: r.pick(['polar', 'fold', 'cubic', 'foldy'] as const) }),
  scene: ({ m }) => scene2([-5.3, -2.3, 5.5, 2.4], ...ifnGrid(m),
    txt([-3, 2.05], '(u, v)', 'given', 16), txt([3.2, 2.05], 'image', 'given', 16), arr([-0.6, 0], [0.4, 0], 'given', 2.5),
    txt([0, -2.05], IFN[m].lab, 'accent', 16)),
  widget: () => ({ k: 'point', start: [-1.4, -1.2], snap: 0.05 }),
  truth: ({ m }) => addV(IFN_C, IFN[m].truth),
  judge: (p, { m }) => { const u = p[0] - IFN_C[0], v = p[1] - IFN_C[1], inside = Math.abs(u) <= 2.1 && Math.abs(v) <= 1.6, e = inside ? IFN[m].fail(u, v) : 9; return { ok: e <= 0.2, err: e }; },
  reveal: ({ m }) => m === 'foldy' ? [seg(addV(IFN_C, [-2, 0]), addV(IFN_C, [2, 0]), 'truth', 4), truthText([-3, -1.75], 'v = 0', 15)]
    : m === 'cubic' ? [seg(addV(IFN_C, [1, -1.5]), addV(IFN_C, [1, 1.5]), 'truth', 4), seg(addV(IFN_C, [-1, -1.5]), addV(IFN_C, [-1, 1.5]), 'truth', 4), truthText([-3, -1.75], 'u = ±1', 15)]
      : [seg(addV(IFN_C, [0, -1.5]), addV(IFN_C, [0, 1.5]), 'truth', 4), truthText([-3, -1.75], 'u = 0', 15)],
  hints: ({ m }) => {
    const M = IFN[m], T = M.truth, [P1, P2] = M.pair, Q = M.img(M.f(...P1));
    return [
      [ring(M.img(M.f(T[0], T[1])), 0.5), note([3.2, -1.65], 'find the fold', 14)],
      [mark(addV(IFN_C, P1)), mark(addV(IFN_C, P2)), mark(Q, 'same image'), note([0, 1.6], 'two points → one', 15)],
      [note([0, 1.15], M.det, 15)],
      [m === 'foldy' ? prm((u) => M.img(M.f(u, 0)), -2, 2, 'hint', 4) : m === 'cubic' ? prm((v) => M.img(M.f(1, v)), -1.5, 1.5, 'hint', 4) : prm((v) => M.img(M.f(0, v)), -1.5, 1.5, 'hint', 4)],
    ];
  },
  misconceptions: [{ test: (p, { m }) => m === 'polar' && Math.abs(p[1] - IFN_C[1]) < 0.15 && Math.abs(p[0] - IFN_C[0]) > 0.3, hint: () => [note([0, 1.6], 'v = 0 is fine here', 14)] }],
});

/** The largest window around a where f can be undone. */
type IfnW = 'sq' | 'sin' | 'cub';
const IFN_W: Record<IfnW, { f: (x: number) => number; s: number; lo: number; hi: number; turns: number[]; lab: string }> = {
  sq: { f: (x) => x * x, s: 1 / 3, lo: -3, hi: 3, turns: [0], lab: 'f = x²' },
  sin: { f: Math.sin, s: 1.5, lo: -5, hi: 5, turns: [-1.5 * PI, -PI / 2, PI / 2, 1.5 * PI], lab: 'f = sin x' },
  cub: { f: (x) => x ** 3 - 3 * x, s: 1 / 6, lo: -3, hi: 3, turns: [-1, 1], lab: 'f = x³ − 3x' },
};
const ifnWin = (w: IfnW, a: number): [number, number] => { const W = IFN_W[w], ts = [W.lo, ...W.turns, W.hi]; let k = 0; while (ts[k + 1]! < a) k++; return [ts[k]!, ts[k + 1]!]; };
const ifnWindow = defineProbe<{ w: IfnW; a: number }, [number, number]>({
  id: 'calculus.inverse-function-theorem/undo-window', concept: 'calculus.inverse-function-theorem', pattern: 'mark-interval', prompt: 'Paint the widest window where f is undoable.', difficulty: 2,
  generate: (r) => { const w = r.pick(['sq', 'sin', 'cub'] as const); return { w, a: w === 'sq' ? r.pick([1, 2, -1, -2]) : w === 'sin' ? r.pick([0.5, 2, -2]) : r.pick([0, 2, -2]) }; },
  scene: ({ w, a }) => {
    const W = IFN_W[w], g = (x: number) => W.f(x) * W.s;
    return scene2([W.lo - 0.6, -3.1, W.hi + 0.6, 3.4],
      { k: 'numberline', from: W.lo, to: W.hi, step: 0.5, role: 'fixed' }, crv(g, W.lo, W.hi, 'given', 3),
      seg([a, 0], [a, g(a)], 'accent', 1.5, true), pt([a, g(a)], 'accent', undefined, 7), pt([a, 0], 'accent', `a = ${n(a)}`, 5),
      txt([W.lo + 1.2, 3.0], W.lab, 'given', 18));
  },
  widget: ({ w }) => ({ k: 'interval', min: IFN_W[w].lo, max: IFN_W[w].hi, step: 0.05 }),
  truth: ({ w, a }) => ifnWin(w, a),
  tolerance: 0.1,
  reveal: ({ w, a }) => { const [l, h] = ifnWin(w, a), W = IFN_W[w]; return [{ k: 'interval', a: l, b: h, y: 0, role: 'truth' }, crv((x) => W.f(x) * W.s, l, h, 'truth', 4)]; },
  hints: ({ w, a }) => {
    const W = IFN_W[w], g = (x: number) => W.f(x) * W.s, ga = g(a);
    const hits = lin(W.lo, W.hi, 601).filter((x, k, xs) => k > 0 && (g(xs[k - 1]!) - ga) * (g(x) - ga) <= 0).filter((x) => Math.abs(x - a) > 0.15);
    return [
      [ring([a, ga], 0.35)],
      [note([0, -2.7], 'stop at turns', 15)],
      W.turns.map((t) => mark([t, g(t)], 'turn')),
      [hseg([W.lo, ga], [W.hi, ga]), ...hits.map((x) => mark([x, ga])), note([W.hi - 1.2, ga + 0.35], 'same height', 13)],
    ];
  },
  misconceptions: [{ test: (p, { w, a }) => { const [l, h] = ifnWin(w, a); return p[0] < l - 0.2 || p[1] > h + 0.2; }, hint: () => [note([0, -2.7], 'it turns inside', 15)] }],
});

// ═════════════ calculus.change-of-variables ═════════════
/** A matrix entry inside a product: negatives get parentheses, so 2·1 − (−1)·1 never reads as a double minus. */
const covPar = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
/** A grid cell goes through a linear map J: its new area. */
const covCell = defineProbe<{ J: number[][]; h: number }, number>({
  id: 'calculus.change-of-variables/cell-area', concept: 'calculus.change-of-variables', pattern: 'set-value', prompt: 'What is the cell’s new area?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const J = [[r.int(-2, 2), r.int(-2, 2)], [r.int(-2, 2), r.int(-2, 2)]], d = Math.abs(det(J));
      if (d >= 1 && d <= 6 && J[0]![1]! * J[1]![0]! !== 0 && J[0]![0]! !== 0) return { J, h: r.pick([1, 0.5]) };
    }
  },
  scene: ({ J, h }) => {
    const c1 = sc([J[0]![0]!, J[1]![0]!], h), c2 = sc([J[0]![1]!, J[1]![1]!], h);
    return scene2([-4.6, -4.6, 4.6, 4.6], GRID,
      ...shade(box(0, 0, h, h), 'fixed', 3), { k: 'polyline', pts: box(0, 0, h, h), closed: true, role: 'given', width: 2 },
      arr([0, 0], c1, 'x', 3), arr([0, 0], c2, 'y', 3),
      { k: 'polyline', pts: [[0, 0], c1, addV(c1, c2), c2], closed: true, role: 'accent', dash: true, width: 1.5 },
      txt([-3.3, 4.1], 'J =', 'given', 16), { k: 'matrix', at: [-2.9, 4.4], rows: J, cell: 22 },
      txt([2.6, -4.1], `cell: ${n(h)} × ${n(h)}`, 'given', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ J, h }) => Math.abs(det(J)) * h * h,
  reveal: ({ J, h }) => { const c1 = sc([J[0]![0]!, J[1]![0]!], h), c2 = sc([J[0]![1]!, J[1]![1]!], h); return [...shade([[0, 0], c1, addV(c1, c2), c2], 'truth', 2), truthText([2.6, -3.55], `|det J|·${n(h * h)} = ${n(Math.abs(det(J)) * h * h)}`, 17)]; },
  hints: ({ J, h }) => [
    [ring([h / 2, h / 2], 0.6 * h + 0.1)],
    [note([2.6, -3.55], 'area × |det J|', 16)],
    [note([2.6, -3.0], `area ${n(h * h)} before`, 15)],
    [note([2.6, -2.45], `det = ${[J[0]![0]!, J[1]![1]!].map(covPar).join('·')} − ${[J[0]![1]!, J[1]![0]!].map(covPar).join('·')}`, 15)],
  ],
  misconceptions: [
    { test: (p, { J, h }) => p === Math.abs(J[0]![0]! * J[1]![1]!) * h * h && p !== Math.abs(det(J)) * h * h, hint: () => [note([2.6, -3.0], 'subtract bc', 14)] },
    { test: (p, { J, h }) => h !== 1 && p === Math.abs(det(J)), hint: ({ h }) => [note([2.6, -3.0], `cell was ${n(h * h)}`, 14)] },
  ],
});

/** Polar grid cells: sketch how their area grows with r. */
const CV_N = 25;
const covPolar = defineProbe<{ k: number }, number[]>({
  id: 'calculus.change-of-variables/polar-cells', concept: 'calculus.change-of-variables', pattern: 'sketch-curve', prompt: 'Sketch polar cell area against r.', difficulty: 2,
  generate: (r) => ({ k: r.pick([6, 4, 3]) }),
  scene: ({ k }) => {
    const dt = PI / k, C: V2 = [-4.4, 0.05], s = 0.7, P = (rr: number, t: number): V2 => [C[0] + s * rr * Math.cos(t), C[1] + s * rr * Math.sin(t)];
    const cell = (r0: number, j: number) => [...lin(j * dt, (j + 1) * dt, 10).map((t) => P(r0, t)), ...lin((j + 1) * dt, j * dt, 10).map((t) => P(r0 + 0.5, t))];
    const nt = Math.round((PI / 2) / dt);
    return scene2([-4.8, -0.7, 3.5, 2.5],
      ...lin(0.5, 3, 6).map((rr) => prm((t) => P(rr, t), 0, PI / 2, 'fixed', 1.2)), ...Array.from({ length: nt + 1 }, (_, j) => seg(C, P(3, j * dt), 'fixed', 1.2)),
      ...shade(cell(0.5, 0), 'accent', 3), ...shade(cell(2.5, 0), 'accent', 3),
      txt([-3.0, 2.3], `Δr = 0.5, Δθ = π/${k}`, 'given', 14),
      ...axes(0, 3.2, 0, 1.9), ...xticks([1, 2, 3], 0), ...yticks([0.5, 1, 1.5], 0), txt([3.35, 0.05], 'r', 'fixed', 14), txt([0.7, 2.1], 'cell area', 'fixed', 13),
      ...[0.75, 2.75].map((rm) => seg([rm, -0.1], [rm, 0.1], 'accent', 2.5)), txt([1.75, -0.55], 'r: cell middle', 'accent', 12));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 3, samples: CV_N, yMin: 0, yMax: 1.8 }),
  truth: ({ k }) => lin(0, 3, CV_N).map((r) => r * 0.5 * (PI / k)),
  reveal: ({ k }) => [crv((r) => r * 0.5 * (PI / k), 0, 3, 'truth', 3), truthText([1.6, 1.75], 'r·Δr·Δθ', 16)],
  hints: ({ k }) => [
    [ring([-4.4 + 0.7 * 0.75, 0.25], 0.3), ring([-4.4 + 0.7 * 2.75, 0.6], 0.5)],
    [note([1.6, 1.75], 'outer cells bigger', 14)],
    [mark([2, 2 * 0.5 * (PI / k)], 'at r = 2')],
    [crv((r) => r * 0.5 * (PI / k), 0, 0.8, 'hint', 3)],
  ],
  misconceptions: [
    { test: (s) => Math.max(...s) - Math.min(...s) < 0.2, hint: () => [note([1.6, 1.75], 'it grows with r', 14)] },
    { test: (s, { k }) => rmsOf(s, lin(0, 3, CV_N).map((r) => (r * r * 0.5 * (PI / k)) / 3)) < 0.1, hint: () => [note([1.6, 1.75], 'linear in r', 14)] },
  ],
});

export const probes = [
  mpSquare, mpField, mpOther, mpEasy,
  ctSketch, ctPick, ctIvt,
  scSketch, scTerms, scOdd, scNext,
  meVel, meCommute, meScale,
  pcLinear, pcWalker, pcAdd,
  miPlate, miRunning, miDisk, miTriPlate,
  qfDraw, qfFar,
  ftSketch, ftSpeed, ftPeak,
  edWidest, edSketch, edNegate,
  spLength, spCurved, spAllowed,
  elLine, elPick, elSketch,
  alpCircle, alpDist, alpSpeed,
  ccCircle, ccEllipse, ccOsc,
  gnContour, gnEllipse, gnLevel,
  ifBadPt, ifSketch, ifPast, ifStop,
  lsSums, lsInterval, lsThree,
  osDisk, osPick,
  csPick, csWalk,
  hmRubber, hmImage, hmPairP,
  sfDeriv, sfPick, sfHow,
  tpLift, tpZoom,
  ddRate, ddTurn, ddCombine,
  ifnFail, ifnWindow,
  covCell, covPolar,
];
void dot; void norm; void rot2;
