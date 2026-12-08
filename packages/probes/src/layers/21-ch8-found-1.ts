// Chapter-8 foundations, part 1: counting pairs, factorials, products of waves, Lissajous
// figures, great circles, period averages, Fourier series, orthonormal functions, line integrals,
// Green's theorem, area on a sphere, penalties, constrained variations, BCH and conjugation series,
// optimal control (bang-bang, costate, Hamilton's equations), skew flows, first integrals and
// elliptic integrals. Every probe is a picture; truths come from @crucible/math or the small
// numerics below.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, box, ring3, nudge3, note3,
  truthPoint, truthText, n, PI, DEG, shuffled,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Rng,
} from '../kit.ts';
import { rk4, mul, addM, subM, scaleM, identity, frob, norm, dot, cross, normalize, rot2, mulV, type Mat } from '@crucible/math';

// ───────────── helpers ─────────────
type Box4 = readonly [number, number, number, number];
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, dash = false, closed = false): El2 => ({ k: 'polyline', pts, role, width, closed, ...(dash ? { dash } : {}) });
const fillP = (pts: readonly V2[], role: Role = 'accent', opacity?: number): El2 => ({ k: 'polyline', pts, closed: true, fill: true, role, width: 0, ...(opacity !== undefined ? { opacity } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = false, width = 2): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill, role, width });
const prm = (f: (s: number) => V2, from = 0, to = 1, role: Role = 'given', width = 2.5, dash = false): El2 => ({ k: 'param', f, from, to, role, width, ...(dash ? { dash } : {}) });
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: number) => (p: number[], i: I) => { const e = rms(p, truth(i)); return { ok: e <= tol, err: e }; };
/** Simpson's rule on [a, b] with m (even) panels. */
function simpson(f: (x: number) => number, a: number, b: number, m = 200): number {
  const h = (b - a) / m; let s = f(a) + f(b);
  for (let k = 1; k < m; k++) s += (k % 2 ? 4 : 2) * f(a + k * h);
  return (s * h) / 3;
}
/** Polygon between y = f(x) and y = y0 on [a, b]. */
const under = (f: (x: number) => number, a: number, b: number, y0 = 0, N = 60): V2[] =>
  [[a, y0], ...xsOf(a, b, N).map((x): V2 => [x, f(x)]), [b, y0]];
const fact = (k: number): number => (k <= 1 ? 1 : k * fact(k - 1));
const v3s = (p: V3, s: number): V3 => [p[0] * s, p[1] * s, p[2] * s];
const sgn = (x: number) => (x < 0 ? `− ${n(-x)}` : `+ ${n(x)}`);
/** Matrix exponential by scaling and squaring a Taylor series (small matrices only). */
function expm(A: Mat): Mat {
  const s = Math.max(0, Math.ceil(Math.log2(Math.max(1e-12, frob(A))) + 1));
  const B = scaleM(A, 1 / 2 ** s);
  let term: Mat = identity(A.length), sum: Mat = identity(A.length);
  for (let k = 1; k < 18; k++) { term = scaleM(mul(term, B), 1 / k); sum = addM(sum, term); }
  for (let k = 0; k < s; k++) sum = mul(sum, sum);
  return sum;
}
const brk = (A: Mat, B: Mat): Mat => subM(mul(A, B), mul(B, A));
const isZero = (A: Mat) => frob(A) < 1e-9;
const roundM = (A: Mat) => A.map((r) => r.map((x) => (Math.abs(x) < 1e-9 ? 0 : Number(x.toFixed(3)))));
/** One targeted note per wrong card. */
function optMis<I extends { answer: number }>(count: number, hint: (i: I, k: number) => El2[]) {
  return Array.from({ length: count }, (_, k) => ({ test: (p: number, i: I) => p === k && k !== i.answer, hint: (i: I) => hint(i, k) }));
}
/** Time axis (t along y = 0, world X = S·t) with value axis at X = 0. */
function tAxes(S: number, T: number, y0: number, y1: number, tl = 't', yl = '', ticks: number[] = [], tickLab: (t: number) => string = (t) => n(t)): El2[] {
  return [
    arr([0, 0], [S * T + 0.5, 0], 'fixed', 1.6), seg([0, y0], [0, y1], 'fixed', 1.6),
    txt([S * T + 0.5, -0.4], tl, 15, 'fixed'), ...(yl ? [txt([-0.1, y1 + 0.3], yl, 15, 'fixed')] : []),
    ...ticks.flatMap((t): El2[] => [seg([S * t, -0.1], [S * t, 0.1], 'fixed', 1.5), txt([S * t, -0.42], tickLab(t), 13, 'fixed')]),
  ];
}
const yTicks = (ys: readonly number[], Y: (y: number) => number, x = 0, lab: (y: number) => string = (y) => n(y)): El2[] =>
  ys.flatMap((y): El2[] => [seg([x - 0.1, Y(y)], [x + 0.1, Y(y)], 'fixed', 1.5), txt([x - 0.45, Y(y)], lab(y), 12, 'fixed')]);

// ═════════════════════════ algebra.counting-pairs ═════════════════════════
const PAIR_ROLE: Role = 'accent';
const staircase = (m: number): V2[] => {
  const out: V2[] = [[0, 0]];
  for (let i = m; i >= 2; i--) out.push([i - 1, m - i], [i - 1, m - i + 1]);
  out.push([0, m - 1]);
  return out;
};
/** Outline of the diagonal cells (an item paired with itself). */
const diagBand = (m: number): V2[] => {
  const up: V2[] = [], down: V2[] = [];
  for (let k = 0; k < m; k++) up.push([k, m - k], [k + 1, m - k]);
  for (let k = m - 1; k >= 0; k--) down.push([k + 1, m - k - 1], [k, m - k - 1]);
  return [...up, ...down];
};
const pairsGrid = defineProbe<{ m: number }, number>({
  id: 'algebra.counting-pairs/grid-triangle', concept: 'algebra.counting-pairs', pattern: 'count', prompt: 'How many cells lie below the diagonal?', difficulty: 2,
  generate: (r) => ({ m: r.int(4, 8) }),
  scene: ({ m }) => scene2([-1.3, -1.0, m + 1.3, m + 1.6],
    ...Array.from({ length: m * m }, (_, k): El2 => { const i = Math.floor(k / m) + 1, j = (k % m) + 1; return rect(j - 1, m - i, j, m - i + 1, i === j ? 'fixed' : 'fixed', i === j, 1.2); }),
    ...Array.from({ length: m }, (_, k): El2 => txt([k + 0.5, m + 0.4], String(k + 1), 14, 'fixed')),
    ...Array.from({ length: m }, (_, k): El2 => txt([-0.45, m - k - 0.5], String(k + 1), 14, 'fixed')),
    poly(staircase(m), PAIR_ROLE, 3, false, true),
    txt([m / 2, m + 1.1], `${m} items: pairs i > j`, 18)),
  widget: () => ({ k: 'count', max: 30, start: 0 }),
  truth: ({ m }) => (m * (m - 1)) / 2,
  reveal: ({ m }) => [fillP(staircase(m), 'truth'), truthText([m / 2, -0.55], `${m}·${m - 1} ÷ 2 = ${(m * (m - 1)) / 2}`, 20)],
  hints: ({ m }) => {
    return [
      [poly(diagBand(m), 'hint', 3, false, true), note([m + 0.9, 0.5], 'not pairs', 14)],
      [note([m * 0.78, m * 0.86], 'half the rest', 16), nudge([m * 0.72, m * 0.6], [m * 0.32, m * 0.22])],
      [note([m / 2, -0.55], `${m * m} − ${m} = ${m * m - m}`, 16)],
      Array.from({ length: m - 1 }, (_, k): El2 => note([k + 0.5, m - k - 1.5], `${k + 1}`, 15)),
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === m * m, hint: ({ m }) => [note([m / 2, -0.55], 'drop the diagonal')] },
    { test: (p, { m }) => p === m * (m - 1), hint: ({ m }) => [note([m / 2, -0.55], 'each pair counted twice')] },
    { test: (p, { m }) => p === (m * (m + 1)) / 2, hint: ({ m }) => [note([m / 2, -0.55], 'i = j is no pair')] },
  ],
});

const ngonPt = (m: number, k: number, R = 2.4): V2 => [R * Math.cos(PI / 2 + (2 * PI * k) / m), R * Math.sin(PI / 2 + (2 * PI * k) / m)];
const pairsLines = defineProbe<{ m: number }, number>({
  id: 'algebra.counting-pairs/handshake-lines', concept: 'algebra.counting-pairs', pattern: 'set-value', prompt: 'How many lines join every pair?', difficulty: 2,
  generate: (r) => ({ m: r.int(4, 7) }),
  scene: ({ m }) => scene2([-4.3, -3.7, 4.3, 3.9],
    ...Array.from({ length: m - 1 }, (_, k): El2 => seg(ngonPt(m, 0), ngonPt(m, k + 1), 'accent', 2)),
    ...Array.from({ length: m }, (_, k): El2 => pt(ngonPt(m, k), 'given', 8)),
    ...Array.from({ length: m }, (_, k): El2 => txt(ngonPt(m, k, 2.95), String(k + 1), 15, 'fixed')),
    txt([-3.0, 3.0], `${m} points`, 18)),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, start: 0, display: 'slider' }),
  truth: ({ m }) => (m * (m - 1)) / 2,
  reveal: ({ m }) => {
    const out: El2[] = [];
    for (let i = 0; i < m; i++) for (let j = i + 1; j < m; j++) out.push(seg(ngonPt(m, i), ngonPt(m, j), 'truth', 1.8));
    return [...out, truthText([3.0, -3.3], `${m}·${m - 1}/2 = ${(m * (m - 1)) / 2}`, 18)];
  },
  hints: ({ m }) => [
    [ring(ngonPt(m, 0), 0.4), note([1.4, 3.05], `${m - 1} lines`, 15)],
    [...Array.from({ length: m - 2 }, (_, k): El2 => seg(ngonPt(m, 1), ngonPt(m, k + 2), 'hint', 2, true)), note([ngonPt(m, 1)[0] - 1.0, ngonPt(m, 1)[1] - 0.7], `${m - 2} new`, 14)],
    [note([3.0, -3.3], `${m} × ${m - 1} counts twice`, 14)],
    Array.from({ length: m }, (_, k): El2 => note(ngonPt(m, k, 3.5), `+${m - 1 - k}`, 14)),
  ],
  misconceptions: [
    { test: (p, { m }) => p === m * (m - 1), hint: () => [note([0, -3.05], 'each line counted twice')] },
    { test: (p, { m }) => p === m - 1, hint: () => [note([0, -3.05], 'every point has lines')] },
    { test: (p, { m }) => p === m, hint: () => [note([0, -3.05], 'diagonals count too')] },
  ],
});

// ═════════════════════════ algebra.factorial ═════════════════════════
const factBars = (a: number) => { const t = Array.from({ length: 10 }, (_, k) => a ** k / fact(k)); const mx = Math.max(...t); return t.map((x) => (4 * x) / mx); };
const factPeak = defineProbe<{ a: number }, number>({
  id: 'algebra.factorial/peak-bar', concept: 'algebra.factorial', pattern: 'place-point', prompt: 'Which bar is the tallest?', difficulty: 3,
  generate: (r) => ({ a: r.pick([1.5, 2.5, 3.5, 4.5, 5.5]) }),
  scene: ({ a }) => {
    const h = factBars(a);
    return scene2([-0.9, -1.5, 9.9, 5.6],
      { k: 'numberline', from: 0, to: 9, step: 1, role: 'fixed' },
      { k: 'bar', x: 0, h: h[0]!, w: 0.55, role: 'given' }, { k: 'bar', x: 1, h: h[1]!, w: 0.55, role: 'given' },
      ...Array.from({ length: 8 }, (_, k): El2 => ({ k: 'bar', x: k + 2, h: 0.25, w: 0.55, role: 'fixed', dash: true })),
      txt([6.2, 4.9], `${n(a)}^k / k!`, 28), txt([9.6, -0.5], 'k', 16, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 9, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a }) => Math.floor(a),
  reveal: ({ a }) => { const h = factBars(a); return [...h.map((y, k): El2 => ({ k: 'bar', x: k, h: y, w: 0.55, role: 'truth' })), truthPoint([Math.floor(a), 4], 'peak')]; },
  hints: ({ a }) => {
    const h = factBars(a), f = Math.floor(a);
    return [
      [box([6.2, 4.9], 3.2, 0.9)],
      [note([6.2, 3.9], `next = × ${n(a)}/k`, 16)],
      [bracket(Math.max(0, f - 1), Math.min(9, f + 1), -0.9)],
      [2, 3].flatMap((k): El2[] => [{ k: 'bar', x: k, h: h[k]!, w: 0.55, role: 'hint' }, note([k, h[k]! + 0.4], `×${n(a)}/${k}`, 13)]),
    ];
  },
  misconceptions: [
    { test: (p, { a }) => p === Math.ceil(a), hint: ({ a }) => [note([6.2, 3.2], `× ${n(a)}/${Math.ceil(a)} < 1 shrinks`)] },
    { test: (p) => p >= 7, hint: () => [note([6.2, 3.2], 'k! wins long before')] },
    { test: (p, { a }) => p < Math.floor(a), hint: ({ a }) => [note([6.2, 3.2], `still × ${n(a)}/k > 1`)] },
  ],
});

const firstWin = (a: number) => { let nn = 1; while (fact(nn) <= a ** nn && nn < 30) nn++; return nn; };
const factRace = defineProbe<{ a: number }, number>({
  id: 'algebra.factorial/race-power', concept: 'algebra.factorial', pattern: 'place-point', prompt: 'From which n is n! bigger?', difficulty: 3,
  generate: (r) => ({ a: r.int(2, 6) }),
  scene: ({ a }) => scene2([-1.6, -1.5, 15.8, 4.4],
    { k: 'numberline', from: 1, to: 15, step: 1, role: 'fixed' },
    txt([-0.7, 2.7], 'n!', 17), txt([-0.7, 1.6], `${a}^n`, 17),
    ...Array.from({ length: 15 }, (_, k): El2[] => [txt([k + 1, 2.7], String(k + 1), 15), txt([k + 1, 1.6], String(a), 15, 'accent')]).flat(),
    seg([0.5, 2.15], [15.5, 2.15], 'fixed', 1),
    txt([7.5, 3.95], `n! > ${a}^n ?`, 26), txt([15.4, -0.9], 'n', 16, 'fixed')),
  widget: () => ({ k: 'value', min: 1, max: 15, step: 1, start: 1, display: 'numberline' }),
  truth: ({ a }) => firstWin(a),
  reveal: ({ a }) => { const w = firstWin(a); return [truthPoint([w, 0], String(w)), truthText([w, 3.45], `${w}! > ${a}^${w}`, 18)]; },
  hints: ({ a }) => {
    const w = firstWin(a);
    return [
      [ring([a, 2.15], 0.75), note([a, 3.4], 'equal factors', 14)],
      [nudge([a + 0.9, 3.4], [a + 3.9, 3.4], 'n! gains')],
      [bracket(Math.max(1, w - 2), Math.min(15, w + 1), -0.9)],
      Array.from({ length: a + 1 }, (_, k): El2 => note([k + 1, 0.75], n(fact(k + 1) / a ** (k + 1), 2), 12)).concat([note([-0.7, 0.75], 'n!/aⁿ', 12)]),
    ];
  },
  misconceptions: [
    { test: (p, { a }) => p === a, hint: () => [note([7.5, -1.2], 'still behind at n = a')] },
    { test: (p, { a }) => p < a, hint: () => [note([7.5, -1.2], 'small factors lose early')] },
    { test: (p, { a }) => p > firstWin(a), hint: () => [note([7.5, -1.2], 'it wins sooner')] },
  ],
});

// ═════════════════════════ trig.product-to-sum ═════════════════════════
const W = 10; // world width of one second
const waveCard = (f: number): Scene2 => scene2([-0.4, -1.5, 5.4, 1.9],
  seg([0, 0], [5, 0], 'fixed', 1.2), prm((s) => [5 * s, Math.cos(2 * PI * f * s)], 0, 1, 'given', 2.2), txt([2.5, 1.55], `${f} Hz`, 17));
interface PtsI { a: number; b: number; opts: number[] }
const ptsTruth = ({ a, b, opts }: PtsI) => opts.map((f, k) => (f === a + b || f === b - a ? k : -1)).filter((k) => k >= 0);
const prodFreq = defineProbe<PtsI, number[]>({
  id: 'trig.product-to-sum/pick-frequencies', concept: 'trig.product-to-sum', pattern: 'pick-picture', prompt: 'Which frequencies make up the product?', difficulty: 3,
  generate: (r) => {
    let a = 2, b = 5;
    for (let t = 0; t < 40; t++) { a = r.int(2, 4); b = r.int(a + 1, 7); if (b !== 2 * a) break; }
    if (b === 2 * a) { a = 2; b = 5; }
    return { a, b, opts: r.shuffle([a, b, a + b, b - a]) };
  },
  scene: ({ a, b }) => scene2([-3.6, -2.3, 10.6, 6.3],
    seg([0, 5.2], [W, 5.2], 'fixed', 1), prm((s) => [W * s, 5.2 + 0.75 * Math.sin(2 * PI * a * s)], 0, 1, 'given', 2),
    seg([0, 3.1], [W, 3.1], 'fixed', 1), prm((s) => [W * s, 3.1 + 0.75 * Math.sin(2 * PI * b * s)], 0, 1, 'given', 2),
    seg([0, 0], [W, 0], 'fixed', 1.2), prm((s) => [W * s, 1.4 * Math.sin(2 * PI * a * s) * Math.sin(2 * PI * b * s)], 0, 1, 'accent', 2.6),
    txt([-1.8, 5.2], `sin(2π·${a}t)`, 15), txt([-1.8, 3.1], `sin(2π·${b}t)`, 15), txt([-1.8, 0], 'product', 16, 'accent'),
    txt([-1.8, 4.15], '×', 22), txt([0, -1.75], '0', 13, 'fixed'), txt([W, -1.75], '1 s', 13, 'fixed')),
  widget: ({ opts }) => ({ k: 'pick', options: opts.map(waveCard) }),
  truth: ptsTruth,
  reveal: ({ a, b }) => [prm((s) => [W * s, 0.7 * Math.cos(2 * PI * (b - a) * s)], 0, 1, 'truth', 2.5, true), truthText([W / 2, -2.05], `${b - a} Hz + ${a + b} Hz`, 18)],
  hints: ({ a, b }) => [
    [box([W / 2, 0], W + 0.6, 3.1)],
    [note([W / 2, 1.95], 'slow + fast parts', 15)],
    [prm((s) => [W * s, 0.7 * Math.cos(2 * PI * (b - a) * s)], 0, 1, 'hint', 2.5, true), note([W + 0.2, 1.0], 'slow', 14)],
    [note([W / 2, -2.05], '½[cos(A−B) − cos(A+B)]', 16)],
  ],
  misconceptions: [
    { test: (p, { a, b, opts }) => p.some((k) => opts[k] === a || opts[k] === b), hint: () => [note([W / 2, 1.95], 'the inputs are gone')] },
    { test: (p, { a, b, opts }) => p.length === 1 && (opts[p[0]!] === a + b || opts[p[0]!] === b - a), hint: () => [note([W / 2, 1.95], 'two new waves')] },
  ],
});

interface AvgI { A: number; B: number; f: number; ph: number }
const AV_Y = 1.2, AV_TOP = 4.3;
const avgTruth = ({ A, B, ph }: AvgI) => Number(((A * B * Math.cos(ph * DEG)) / 2).toFixed(4));
const prodAvg = defineProbe<AvgI, number>({
  id: 'trig.product-to-sum/average-height', concept: 'trig.product-to-sum', pattern: 'set-value', prompt: 'How high is the product on average?', difficulty: 3,
  generate: (r) => { const AB = r.pick([[1, 1], [1, 2], [2, 1]]); return { A: AB[0]!, B: AB[1]!, f: r.pick([1, 2]), ph: r.pick([0, 60, 90, 120, 180]) }; },
  scene: ({ A, B, f, ph }) => {
    const p = (s: number) => A * B * Math.sin(2 * PI * f * s) * Math.sin(2 * PI * f * s + ph * DEG);
    return scene2([-3.2, -3.2, 11, 5.9],
      seg([0, AV_TOP], [W, AV_TOP], 'fixed', 1),
      prm((s) => [W * s, AV_TOP + 0.55 * A * Math.sin(2 * PI * f * s)], 0, 1, 'given', 2),
      prm((s) => [W * s, AV_TOP + 0.55 * B * Math.sin(2 * PI * f * s + ph * DEG)], 0, 1, 'accent', 2),
      txt([-1.6, AV_TOP + 0.55], `${A === 1 ? '' : A}sin(${2 * f}πt)`, 14), txt([-1.6, AV_TOP - 0.55], `${B === 1 ? '' : B}sin(${2 * f}πt + ${ph}°)`, 14, 'accent'),
      ...tAxes(W, 1, -2.7, 2.7, 't', '', [0.5, 1]),
      ...yTicks([-2, -1, 1, 2], (y) => AV_Y * y),
      prm((s) => [W * s, AV_Y * p(s)], 0, 1, 'given', 2.8), txt([-1.6, 1.8], 'product', 15));
  },
  widget: () => ({ k: 'value', min: -1.2, max: 1.2, step: 0.05, start: 1.2, display: 'slider' }),
  truth: avgTruth,
  tolerance: 0.051,
  live: (_i, p) => [seg([0, AV_Y * p], [W, AV_Y * p], 'pred', 2, true), txt([W + 0.55, AV_Y * p], 'avg?', 13, 'pred')],
  reveal: (i) => [seg([0, AV_Y * avgTruth(i)], [W, AV_Y * avgTruth(i)], 'truth', 3), truthText([W + 0.6, AV_Y * avgTruth(i) + 0.35], n(avgTruth(i)), 16)],
  hints: (i) => {
    const { A, B } = i, hi = (A * B * (Math.cos(i.ph * DEG) + 1)) / 2, lo = (A * B * (Math.cos(i.ph * DEG) - 1)) / 2;
    return [
      [box([W / 2, 0], W + 0.4, 5.4)],
      [note([W / 2, -2.85], 'fast part → 0', 15)],
      [seg([0, AV_Y * hi], [W, AV_Y * hi], 'hint', 2, true), seg([0, AV_Y * lo], [W, AV_Y * lo], 'hint', 2, true)],
      [note([W + 0.2, AV_Y * hi + 0.35], 'top', 13), note([W + 0.2, AV_Y * lo - 0.35], 'bottom', 13), note([W / 2, 2.95], 'average = midway', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p) < 0.03 && Math.abs(avgTruth(i)) > 0.1, hint: () => [note([W / 2, -2.85], 'not a full cancel')] },
    { test: (p, i) => Math.abs(p - i.A * i.B) < 0.03 && i.ph === 0, hint: () => [note([W / 2, -2.85], 'average, not the top')] },
    { test: (p, i) => Math.abs(p - (i.A * i.B) / 2) < 0.03 && i.ph !== 0, hint: () => [note([W / 2, -2.85], 'the phase shifts it')] },
  ],
});

// ═════════════════════════ trig.lissajous ═════════════════════════
const LPAIRS: [number, number][] = [[1, 2], [2, 1], [2, 3], [3, 2], [1, 4], [4, 1], [3, 4], [4, 3]];
const liss = (a: number, b: number) => (s: number): V2 => [Math.sin(2 * PI * a * s), Math.sin(2 * PI * b * s)];
const topTouches = (a: number, b: number): V2[] => Array.from({ length: b }, (_, j) => [Math.sin((2 * PI * a * (0.25 + j)) / b), 1] as V2);
const sideTouches = (a: number, b: number): V2[] => Array.from({ length: a }, (_, j) => [1, Math.sin((2 * PI * b * (0.25 + j)) / a)] as V2);
const lissCard = (a: number, b: number): Scene2 => scene2([-1.35, -1.35, 1.35, 1.35], rect(-1, -1, 1, 1, 'fixed', false, 1.2), prm(liss(a, b), 0, 1, 'given', 2.2));
interface LisI { a: number; b: number; opts: [number, number][]; answer: number }
const lissPick = defineProbe<LisI, number>({
  id: 'trig.lissajous/pick-curve', concept: 'trig.lissajous', pattern: 'pick-picture', prompt: 'Which curve do these two waves trace?', difficulty: 3,
  generate: (r) => {
    const [a, b] = r.pick(LPAIRS);
    const others = r.shuffle(LPAIRS.filter(([p, q]) => !(p === a && q === b) && !(p === b && q === a) && p * b !== q * a)).slice(0, 2);
    const { options, answer } = shuffled<[number, number]>(r, [a, b], [[b, a], ...others]);
    return { a, b, opts: options, answer };
  },
  scene: ({ a, b }) => scene2([-3.5, -3.8, 2.5, 1.6],
    rect(-1, -1, 1, 1, 'fixed', false, 1.5),
    prm((s) => [Math.sin(2 * PI * a * s), -1.25 - 1.8 * s], 0, 1, 'given', 2), prm((s) => [-1.25 - 1.8 * s, Math.sin(2 * PI * b * s)], 0, 1, 'accent', 2),
    txt([0, -3.45], `x = sin(2π·${a}t)`, 14), txt([-2.2, 1.35], `y = sin(2π·${b}t)`, 14, 'accent'),
    txt([0, 0], '?', 30, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(([p, q]) => lissCard(p, q)) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [prm(liss(a, b), 0, 1, 'truth', 2.6)],
  hints: ({ a, b }) => [
    [seg([-1, 1], [1, 1], 'hint', 5)],
    [note([0, 1.3], 'count top touches', 14)],
    [...sideTouches(a, b).map((p) => mark(p)), note([1.75, 0], `${a} on side`, 14)],
    topTouches(a, b).map((p) => mark(p)),
  ],
  misconceptions: optMis<LisI>(4, (i, k) => [note([-1.0, -2.0], i.opts[k]![0] === i.b && i.opts[k]![1] === i.a ? 'x sets side touches' : 'count each wave’s peaks')]),
});

const lissCount = defineProbe<{ a: number; b: number }, number>({
  id: 'trig.lissajous/count-ratio', concept: 'trig.lissajous', pattern: 'count', prompt: 'How fast is the y wave?', difficulty: 3,
  generate: (r) => { const [a, b] = r.pick(LPAIRS); return { a, b }; },
  scene: ({ a, b }) => scene2([-2.2, -2.0, 2.2, 1.9],
    rect(-1, -1, 1, 1, 'fixed', false, 1.5), prm(liss(a, b), 0, 1, 'given', 2.6),
    txt([0, -1.45], `x = sin(2π·${a}t)`, 16), txt([0, 1.5], 'y = sin(2π·? t)', 16, 'accent')),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ b }) => b,
  reveal: ({ a, b }) => [...topTouches(a, b).map((p) => truthPoint(p)), truthText([1.6, 1.5], `? = ${b}`, 18)],
  hints: ({ a, b }) => [
    [seg([-1, 1], [1, 1], 'hint', 5)],
    [note([-1.65, 0.5], 'count top touches', 13)],
    [...sideTouches(a, b).map((p) => mark(p)), note([1.6, 0], `x: ${a} touches`, 13)],
    [mark(topTouches(a, b)[0]!, '1')],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === a && a !== b, hint: () => [note([0, -1.8], 'that is the x speed')] },
    { test: (p, { b }) => p !== b, hint: () => [note([0, -1.8], 'top touches = y speed')] },
  ],
});

// ═════════════════════════ geometry.great-circle ═════════════════════════
const sph = (lat: number, lon: number): V3 => [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
const slerp = (A: V3, B: V3, s: number): V3 => {
  const om = Math.acos(Math.max(-1, Math.min(1, dot(A, B)))), d = Math.sin(om);
  const a = Math.sin((1 - s) * om) / d, b = Math.sin(s * om) / d;
  return [a * A[0] + b * B[0], a * A[1] + b * B[1], a * A[2] + b * B[2]];
};
const pathLen = (pts: readonly V3[]) => pts.slice(1).reduce((s, p, k) => s + Math.hypot(p[0] - pts[k]![0], p[1] - pts[k]![1], p[2] - pts[k]![2]), 0);
const samples3 = (f: (s: number) => V3, N = 48): V3[] => Array.from({ length: N + 1 }, (_, k) => f(k / N));
const latCircle = (lat: number, N = 64): V3[] => Array.from({ length: N }, (_, k) => sph(lat, (2 * PI * k) / N));
type GcKind = 'great' | 'lat' | 'equ' | 'pole';
interface GcI { phi: number; dl: number; opts: GcKind[]; answer: number }
const gcEnds = ({ phi, dl }: GcI): [V3, V3] => [sph(phi * DEG, (-dl / 2) * DEG), sph(phi * DEG, (dl / 2) * DEG)];
function gcPath(i: GcI, kind: GcKind): V3[] {
  const [A, B] = gcEnds(i), f = i.phi * DEG, h = (i.dl / 2) * DEG;
  switch (kind) {
    case 'great': return samples3((s) => slerp(A, B, s));
    case 'lat': return samples3((s) => sph(f, -h + 2 * h * s));
    case 'equ': return samples3((s) => { const g = slerp(A, B, s); return sph(2 * f - Math.asin(g[2]), Math.atan2(g[1], g[0])); });
    case 'pole': return samples3((s) => (s < 0.5 ? sph(f + (PI / 2 - f) * 2 * s, -h) : sph(PI / 2 - (PI / 2 - f) * (2 * s - 1), h)));
  }
}
const GC_VIEW = { distance: 3.3, target: [0.35, 0, 0.4] as V3, yaw: 0, pitch: 0.6 };
const globe = (i: GcI): El3[] => {
  const [A, B] = gcEnds(i);
  return [
    { k: 'sphere3', c: [0, 0, 0], r: 1, role: 'fixed', opacity: 0.13 },
    { k: 'path3', pts: latCircle(0), closed: true, role: 'fixed', width: 1.2 },
    { k: 'point3', at: [0, 0, 1], role: 'fixed', size: 0.035 },
    { k: 'point3', at: A, role: 'given', size: 0.05, label: 'A' }, { k: 'point3', at: B, role: 'given', size: 0.05, label: 'B' },
  ];
};
const gcShortest = defineProbe<GcI, number>({
  id: 'geometry.great-circle/shortest-path', concept: 'geometry.great-circle', pattern: 'pick-picture', prompt: 'Which path from A to B is shortest?', difficulty: 3,
  generate: (r) => {
    const base = { phi: r.pick([40, 50]), dl: r.pick([120, 140]) };
    const { options, answer } = shuffled(r, 'great' as GcKind, ['lat', 'equ', 'pole'] as GcKind[]);
    return { ...base, opts: options, answer };
  },
  scene: (i) => scene3([...globe(i), { k: 'text3', at: [0, 0, 1.18], text: 'N', size: 14, role: 'fixed' }], { ...GC_VIEW, distance: 3.6 }),
  widget: (i) => ({ k: 'choice', options: i.opts.map((kd) => scene3([...globe(i), { k: 'path3', pts: gcPath(i, kd), role: 'accent', width: 4 }], GC_VIEW)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [{ k: 'path3', pts: gcPath(i, 'great'), role: 'truth', width: 4.5 }, { k: 'text3', at: [0.95, 0, 1.05], text: `length ${n(pathLen(gcPath(i, 'great')))}`, role: 'truth', size: 15 }],
  hints: (i) => {
    const [A, B] = gcEnds(i), nrm = normalize(cross(A, B));
    return [
      [ring3([0, 0, 0], 0.12), note3([0, 0, -0.25], 'centre O')],
      [note3([0.2, 0, -0.55], 'cut through O')],
      [{ k: 'plane3', point: [0, 0, 0], normal: [nrm[0]!, nrm[1]!, nrm[2]!], size: 2.2, role: 'hint', opacity: 0.25 }],
      [{ k: 'path3', pts: latCircle(i.phi * DEG), closed: true, role: 'hint', width: 2, dash: true }, note3(sph(i.phi * DEG, PI), 'small circle')],
    ];
  },
  misconceptions: (['lat', 'equ', 'pole'] as GcKind[]).map((kd) => ({
    test: (p: number, i: GcI) => i.opts[p] === kd,
    hint: (i: GcI): El3[] => [{ k: 'text3', at: [0, 0, -1.35], role: 'hint', size: 15, text: kd === 'lat' ? `latitude path: ${n(pathLen(gcPath(i, 'lat')))}` : kd === 'pole' ? `via pole: ${n(pathLen(gcPath(i, 'pole')))}` : 'bends the wrong way' }],
  })),
});

const gcPole = defineProbe<{ phi: number }, number>({
  id: 'geometry.great-circle/pole-arc', concept: 'geometry.great-circle', pattern: 'set-value', prompt: 'How long is the arc from N?', difficulty: 2,
  generate: (r) => ({ phi: r.pick([0, 30, 45, 60, -30, -45, -60]) }),
  scene: ({ phi }) => {
    const P = sph(phi * DEG, 0);
    return scene3([
      { k: 'sphere3', c: [0, 0, 0], r: 1, role: 'fixed', opacity: 0.13 },
      { k: 'path3', pts: latCircle(0), closed: true, role: 'fixed', width: 1.2 },
      { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 2.8, role: 'fixed' },
      { k: 'path3', pts: samples3((s) => sph(PI / 2 - (PI / 2 - phi * DEG) * s, 0)), role: 'accent', width: 4.5 },
      { k: 'point3', at: [0, 0, 1], role: 'given', size: 0.05, label: 'N' }, { k: 'point3', at: P, role: 'given', size: 0.05, label: 'P' },
      { k: 'text3', at: [P[0] + 0.25, P[1], P[2] - 0.12], text: `lat ${n(phi)}°`, size: 15 },
      { k: 'text3', at: [-0.3, -0.6, 1.0], text: 'radius 1', size: 13, role: 'fixed' },
    ], { distance: 3.6, target: [0.1, 0, 0.1], yaw: -1.4, pitch: 0.25 });
  },
  widget: () => ({ k: 'value', min: 0, max: 3.2, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ phi }) => (90 - phi) * DEG,
  tolerance: 0.04,
  reveal: ({ phi }) => [{ k: 'path3', pts: samples3((s) => sph(PI / 2 - (PI / 2 - phi * DEG) * s, 0)), role: 'truth', width: 5 }, { k: 'text3', at: [0.6, 0, 1.15], text: `${90 - phi}° = ${n((90 - phi) * DEG)}`, role: 'truth', size: 16 }],
  hints: ({ phi }) => {
    const P = sph(phi * DEG, 0);
    return [
      [ring3([0, 0, 0], 0.1)],
      [{ k: 'segment3', a: [0, 0, 0], b: [0, 0, 1], role: 'hint', width: 3 }, { k: 'segment3', a: [0, 0, 0], b: P, role: 'hint', width: 3 }, note3([0.15, 0, -0.2], 'arc = angle')],
      [note3([0.3, 0, 0.35], `${90 - phi}° at O`)],
      [note3([0, 0, -1.3], '180° = π ≈ 3.14')],
    ];
  },
  misconceptions: [
    { test: (p, { phi }) => Math.abs(p - 2 * Math.sin(((90 - phi) * DEG) / 2)) < 0.04 && phi !== 90, hint: () => [note3([0, 0, -1.55], 'along the surface')] },
    { test: (p, { phi }) => Math.abs(p - Math.abs(phi) * DEG) < 0.04 && phi !== 45, hint: () => [note3([0, 0, -1.55], 'measure from N')] },
    { test: (p, { phi }) => Math.abs(p - (90 + phi) * DEG) < 0.04 && phi !== 0, hint: () => [note3([0, 0, -1.55], 'from N, not S')] },
  ],
});

// ═════════════════════════ calculus.period-average ═════════════════════════
interface NetI { c: number; A: number; B: number; k: number }
const netRate = ({ c, A, B, k }: NetI) => (t: number) => c + A * Math.sin(2 * PI * t) + B * Math.cos(2 * PI * k * t);
const coefT = (a: number, f: string, first = false) => `${first ? (a < 0 ? '−' : '') : a < 0 ? '− ' : '+ '}${Math.abs(a) === 1 ? '' : n(Math.abs(a)) + ' '}${f}`;
const netChange = defineProbe<NetI, number>({
  id: 'calculus.period-average/net-change', concept: 'calculus.period-average', pattern: 'set-value', prompt: 'How much does x change in one second?', difficulty: 3,
  generate: (r) => ({ c: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), A: r.pick([1, 1.5, -1]), B: r.pick([0.5, 1, -1]), k: r.pick([2, 3]) }),
  scene: (i) => {
    const f = netRate(i);
    return scene2([-2.2, -4.6, 12.2, 5.4],
      ...tAxes(W, 1, -4.2, 4.2, 't', 'ẋ', [0.5, 1]), ...yTicks([-3, -2, -1, 1, 2, 3], (y) => y),
      fillP(under((x) => Math.max(0, f(x / W)), 0, W, 0, 120), 'accent', 0.5), fillP(under((x) => Math.min(0, f(x / W)), 0, W, 0, 120), 'fixed', 0.6),
      prm((s) => [W * s, f(s)], 0, 1, 'given', 2.6),
      txt([1.5, 4.75], 'ẋ =', 20), txt([2.4, 4.75], n(i.c), 22, 'accent'), txt([5.3, 4.75], `${coefT(i.A, 'sin(2πt)')} ${coefT(i.B, `cos(${2 * i.k}πt)`)}`, 20));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ c }) => c,
  live: (_i, p) => [poly([[0, 0], [0, p], [W, p], [W, 0]], 'pred', 2, true), txt([W + 0.9, p], `${n(p)} × 1`, 13, 'pred')],
  reveal: ({ c }) => [rect(0, Math.min(0, c), W, Math.max(0, c), 'truth', true, 2.5), truthText([W + 0.9, c + 0.4 * Math.sign(c)], `Δx = ${n(c)}`, 16)],
  hints: (i) => [
    [box([2.4, 4.75], 1.1, 0.8)],
    [note([W / 2, -3.9], 'wave areas cancel', 15)],
    [seg([-1.1, i.c - 0.5], [-1.1, i.c + 0.5], 'hint', 6), note([-1.1, i.c + (i.c > 0 ? 0.85 : -0.85)], 'about here', 13)],
    [prm((s) => [W * s, i.A * Math.sin(2 * PI * s)], 0, 1, 'hint', 2, true), prm((s) => [W * s, i.B * Math.cos(2 * PI * i.k * s)], 0, 1, 'hint', 2, true)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.c + i.B)) < 0.05, hint: () => [note([W / 2, 3.6], 'total, not starting rate')] },
    { test: (p) => Math.abs(p) < 0.05, hint: () => [note([W / 2, 3.6], 'the constant survives')] },
    { test: (p, i) => Math.abs(p - (i.c + i.A)) < 0.05 || Math.abs(p - (i.c + i.A + i.B)) < 0.05, hint: () => [note([W / 2, 3.6], 'whole waves add 0')] },
  ],
});

interface NzCard { t: string; f: (t: number) => number; nz: boolean }
const NZ_ZERO: NzCard[] = [
  { t: 'sin(2πt)', f: (t) => Math.sin(2 * PI * t), nz: false }, { t: 'cos(2πt)', f: (t) => Math.cos(2 * PI * t), nz: false },
  { t: 'sin(4πt)', f: (t) => Math.sin(4 * PI * t), nz: false }, { t: '−cos(6πt)', f: (t) => -Math.cos(6 * PI * t), nz: false },
  { t: 'cos(πt)', f: (t) => Math.cos(PI * t), nz: false },
];
const NZ_SOME: NzCard[] = [
  { t: 'sin(πt)', f: (t) => Math.sin(PI * t), nz: true }, { t: '0.5 + cos(2πt)', f: (t) => 0.5 + Math.cos(2 * PI * t), nz: true },
  { t: 'sin²(2πt)', f: (t) => Math.sin(2 * PI * t) ** 2, nz: true }, { t: '−0.5 + sin(4πt)', f: (t) => -0.5 + Math.sin(4 * PI * t), nz: true },
];
const areaCard = (c: NzCard): Scene2 => scene2([-0.4, -1.7, 5.4, 2.2],
  seg([0, 0], [5, 0], 'fixed', 1.2), seg([0, -1.5], [0, 1.6], 'fixed', 1), seg([5, -0.1], [5, 0.1], 'fixed', 1.2),
  fillP(under((x) => Math.max(0, c.f(x / 5)), 0, 5, 0, 50), 'accent', 0.55), fillP(under((x) => Math.min(0, c.f(x / 5)), 0, 5, 0, 50), 'fixed', 0.6),
  prm((s) => [5 * s, c.f(s)], 0, 1, 'given', 2.2), txt([2.5, 1.85], c.t, 16));
const nzPick = defineProbe<{ ids: number[] }, number[]>({
  id: 'calculus.period-average/pick-nonzero', concept: 'calculus.period-average', pattern: 'pick-picture', prompt: 'Which waves have non-zero area on [0, 1]?', difficulty: 2,
  generate: (r) => {
    const kNz = r.pick([1, 2, 2, 3]);
    const z = r.shuffle(NZ_ZERO.map((_, k) => k)).slice(0, 4 - kNz), s = r.shuffle(NZ_SOME.map((_, k) => k)).slice(0, kNz);
    return { ids: r.shuffle([...z, ...s.map((k) => k + 100)]) };
  },
  scene: () => scene2([-1.2, -2.3, 11.6, 2.6],
    ...tAxes(W, 1, -1.6, 1.6, 't', '', [0.5, 1]),
    fillP(under((x) => Math.max(0, Math.sin((2 * PI * x) / W)), 0, W, 0, 60), 'accent', 0.5), fillP(under((x) => Math.min(0, Math.sin((2 * PI * x) / W)), 0, W, 0, 60), 'fixed', 0.6),
    prm((s) => [W * s, Math.sin(2 * PI * s)], 0, 1, 'given', 2.4), txt([2.5, 0.45], '+', 22, 'accent'), txt([7.5, -0.45], '−', 22),
    txt([W / 2, 2.15], '∫₀¹ f dt ≠ 0 ?', 22)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => areaCard(k >= 100 ? NZ_SOME[k - 100]! : NZ_ZERO[k]!)) }),
  truth: ({ ids }) => ids.map((k, j) => (k >= 100 ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([W / 2, -1.95], 'whole waves → 0', 18)],
  hints: () => [
    [ring([2.5, 0.5], 0.9), ring([7.5, -0.5], 0.9)],
    [note([W / 2, -1.95], 'equal lobes cancel', 15)],
    [note([2.5, -0.85], 'one period', 14), bracket(0, W, -1.4)],
    [note([W / 2, 1.45], 'offsets survive', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((j) => ids[j]! < 100), hint: () => [note([W / 2, -1.95], 'whole waves cancel out')] },
    { test: (p, { ids }) => ids.some((k, j) => k >= 100 && !p.includes(j)), hint: () => [note([W / 2, -1.95], 'offsets and half waves stay')] },
  ],
});

// ═════════════════════════ calculus.fourier-series ═════════════════════════
const WAVES: { name: string; f: (t: number) => number }[] = [
  { name: 'square', f: (t) => (t < 0.5 ? 1 : -1) },
  { name: 'flipped', f: (t) => (t < 0.5 ? -1 : 1) },
  { name: 'middle', f: (t) => (t >= 0.25 && t < 0.75 ? 1 : -1) },
  { name: 'ramp up', f: (t) => 2 * t - 1 },
  { name: 'ramp down', f: (t) => 1 - 2 * t },
  { name: 'tent', f: (t) => 1 - 4 * Math.abs(t - 0.5) },
  { name: 'early', f: (t) => (t < 0.25 ? 1.2 : -0.4) },
];
const b1Of = (w: number) => { const f = WAVES[w]!.f; return 2 * simpson((t) => f(t) * Math.sin(2 * PI * t), 0, 1, 800); };
const signOf = (x: number) => (Math.abs(x) < 1e-3 ? 0 : Math.sign(x));
const FY = 1.6; // world height per unit of f
const waveEl = (w: number, role: Role = 'given', S = W, Y = FY, width = 2.8): El2 => prm((s) => [S * s, Y * WAVES[w]!.f(s)], 0, 1, role, width);
interface SgnI { w: number; opts: number[]; answer: number }
const fitCard = (w: number, sgnK: number): Scene2 => {
  const amp = Math.max(0.55, Math.abs(b1Of(w)));
  return scene2([-0.4, -2.3, 5.4, 2.5], seg([0, 0], [5, 0], 'fixed', 1.2), waveEl(w, 'fixed', 5, 1.3, 1.8),
    prm((s) => [5 * s, 1.3 * sgnK * amp * Math.sin(2 * PI * s)], 0, 1, 'accent', 2.6),
    txt([2.5, 2.05], sgnK > 0 ? 'b > 0' : sgnK < 0 ? 'b < 0' : 'b = 0', 17, 'accent'));
};
const fourierSign = defineProbe<SgnI, number>({
  id: 'calculus.fourier-series/sign-of-sine', concept: 'calculus.fourier-series', pattern: 'pick-picture', prompt: 'Which sine part fits this wave?', difficulty: 3,
  generate: (r) => { const w = r.int(0, WAVES.length - 1); const { options, answer } = shuffled(r, signOf(b1Of(w)), [-1, 0, 1].filter((s) => s !== signOf(b1Of(w)))); return { w, opts: options, answer }; },
  scene: ({ w }) => scene2([-1.6, -2.9, 11.8, 3.1],
    ...tAxes(W, 1, -2.2, 2.2, 't', 'f', [0.5, 1]), ...yTicks([-1, 1], (y) => FY * y),
    waveEl(w), txt([W / 2, 2.65], 'f ≈ c + b·sin(2πt) + …', 18)),
  widget: ({ w, opts }) => ({ k: 'choice', options: opts.map((s) => fitCard(w, s)) }),
  truth: ({ answer }) => answer,
  reveal: ({ w }) => [prm((s) => [W * s, FY * b1Of(w) * Math.sin(2 * PI * s)], 0, 1, 'truth', 3), truthText([W + 0.9, 1.2], `b = ${n(b1Of(w))}`, 16)],
  hints: ({ w }) => {
    const f = WAVES[w]!.f, prod = (s: number) => f(s) * Math.sin(2 * PI * s);
    return [
      [rect(0, -2.0, W / 2, 2.0, 'hint', false, 2.5)],
      [prm((s) => [W * s, FY * Math.sin(2 * PI * s)], 0, 1, 'hint', 2, true), note([W * 0.25, FY + 0.35], 'sin(2πt)', 14)],
      [fillP(under((x) => FY * prod(x / W), 0, W, 0, 160), 'hint', 0.45), note([W / 2, -2.55], 'shade f·sin', 14)],
      [note([W + 0.6, 2.0], 'b = 2·avg', 14), ...[0.25, 0.75].map((t) => note([W * t, prod(t) >= 0 ? -0.5 : 0.5], prod(t) > 0 ? '+' : prod(t) < 0 ? '−' : '0', 24))],
    ];
  },
  misconceptions: optMis<SgnI>(3, (i, k) => [note([W / 2, -2.55], i.opts[k] === 0 ? 'halves do not cancel' : i.opts[i.answer] === 0 ? 'the halves cancel' : 'compare with sin(2πt)')]),
});

interface AddI { fam: 'sq' | 'saw'; N: number }
const termOf = (fam: AddI['fam'], j: number) => (t: number) => (fam === 'sq' ? (4 / (PI * (2 * j - 1))) * Math.sin(2 * PI * (2 * j - 1) * t) : (2 / (PI * j)) * Math.sin(2 * PI * j * t));
const partial = (fam: AddI['fam'], N: number) => (t: number) => { let s = 0; for (let j = 1; j <= N; j++) s += termOf(fam, j)(t); return s; };
const AY = 2.6, AS = 12; // world units per unit of f, per second
const addTruth = ({ fam, N }: AddI) => xsOf(0, AS, 31).map((X) => AY * partial(fam, N)(X / AS));
const fourierAdd = defineProbe<AddI, number[]>({
  id: 'calculus.fourier-series/add-term', concept: 'calculus.fourier-series', pattern: 'sketch-curve', prompt: 'Sketch the sum with the new term.', difficulty: 3,
  generate: (r) => (r() < 0.6 ? { fam: 'sq', N: r.pick([2, 3]) } : { fam: 'saw', N: 2 }),
  scene: ({ fam, N }) => scene2([-1.6, -4.4, 15.2, 4.6],
    ...tAxes(AS, 1, -3.9, 3.9, 't', '', [0.5, 1]), ...yTicks([-1, 1], (y) => AY * y),
    prm((s) => [AS * s, AY * (fam === 'sq' ? (s < 0.5 ? 1 : -1) : 1 - 2 * s)], 0, 1, 'fixed', 1.6, true),
    prm((s) => [AS * s, AY * partial(fam, N - 1)(s)], 0, 1, 'given', 2.6),
    prm((s) => [AS * s, AY * termOf(fam, N)(s)], 0, 1, 'accent', 2),
    txt([AS + 1.4, AY * partial(fam, N - 1)(0.97)], 'sum so far', 14), txt([AS + 1.4, -0.9], 'new term', 14, 'accent'),
    txt([AS / 2, 4.2], fam === 'sq' ? 'square wave' : 'sawtooth', 16, 'fixed')),
  widget: () => ({ k: 'sketch', from: 0, to: AS, samples: 31, yMin: -4.2, yMax: 4.2 }),
  truth: addTruth,
  judge: sketchJudge(addTruth, 0.4),
  reveal: ({ fam, N }) => [prm((s) => [AS * s, AY * partial(fam, N)(s)], 0, 1, 'truth', 3)],
  hints: ({ fam, N }) => {
    const S = partial(fam, N - 1), T = termOf(fam, N), S2 = partial(fam, N);
    const tp = fam === 'sq' ? 1 / (4 * (2 * N - 1)) : 1 / (4 * N);
    return [
      [ring([AS * tp, AY * T(tp)], 0.45)],
      [nudge([AS * tp, AY * S(tp)], [AS * tp, AY * S2(tp)], 'add heights')],
      [0.25, 0.75].map((t) => mark([AS * t, AY * S2(t)])),
      xsOf(0.05, 0.95, 10).map((t) => mark([AS * t, AY * S2(t)])),
    ];
  },
  misconceptions: [
    { test: (p, { fam, N }) => rms(p, xsOf(0, AS, 31).map((X) => AY * partial(fam, N - 1)(X / AS))) < 0.4, hint: () => [note([AS / 2, -4.1], 'add the new term')] },
    { test: (p, { fam, N }) => rms(p, xsOf(0, AS, 31).map((X) => AY * (partial(fam, N - 1)(X / AS) - termOf(fam, N)(X / AS)))) < 0.45, hint: () => [note([AS / 2, -4.1], 'add, do not subtract')] },
  ],
});

// ═════════════════════════ calculus.orthonormal-functions ═════════════════════════
interface IpI { a: number; b: number; f: [0 | 1, number]; g: [0 | 1, number] }
const basis = ([kind, k]: [0 | 1, number]) => (t: number) => Math.SQRT2 * (kind === 0 ? Math.sin(2 * PI * k * t) : Math.cos(2 * PI * k * t));
const basisT = (a: number, [kind, k]: [0 | 1, number]) => `${a < 0 ? '−' : ''}${Math.abs(a) === 1 ? '' : Math.abs(a) + '·'}√2 ${kind === 0 ? 'sin' : 'cos'}(${2 * k}πt)`;
const ipTruth = ({ a, b, f, g }: IpI) => (f[0] === g[0] && f[1] === g[1] ? a * b : 0);
const IP_Y = 0.8, IP_TOP = 4.7;
const innerProd = defineProbe<IpI, number>({
  id: 'calculus.orthonormal-functions/inner-product', concept: 'calculus.orthonormal-functions', pattern: 'set-value', prompt: 'What is the integral of f times g?', difficulty: 3,
  generate: (r) => {
    const ab = r.pick([[1, 1], [1, 2], [2, 1], [-1, 1], [1, -1], [-1, 2], [2, -1]]);
    const f: [0 | 1, number] = [r.pick([0, 1] as const), r.pick([1, 2])];
    const g: [0 | 1, number] = r() < 0.5 ? [f[0], f[1]] : r.pick(([[0, 1], [1, 1], [0, 2], [1, 2]] as [0 | 1, number][]).filter((x) => x[0] !== f[0] || x[1] !== f[1]));
    return { a: ab[0]!, b: ab[1]!, f, g };
  },
  scene: (i) => {
    const F = basis(i.f), G = basis(i.g);
    return scene2([-3.4, -3.9, 12, 6.6],
      seg([0, IP_TOP], [W, IP_TOP], 'fixed', 1),
      prm((s) => [W * s, IP_TOP + 0.42 * i.a * F(s)], 0, 1, 'given', 2), prm((s) => [W * s, IP_TOP + 0.42 * i.b * G(s)], 0, 1, 'accent', 2),
      txt([-1.8, IP_TOP + 0.6], `f = ${basisT(i.a, i.f)}`, 14), txt([-1.8, IP_TOP - 0.6], `g = ${basisT(i.b, i.g)}`, 14, 'accent'),
      ...tAxes(W, 1, -3.4, 3.4, 't', '', [0.5, 1]), ...yTicks([-4, -2, 2, 4], (y) => IP_Y * y),
      fillP(under((x) => Math.max(0, IP_Y * i.a * i.b * F(x / W) * G(x / W)), 0, W, 0, 120), 'accent', 0.45),
      fillP(under((x) => Math.min(0, IP_Y * i.a * i.b * F(x / W) * G(x / W)), 0, W, 0, 120), 'fixed', 0.6),
      prm((s) => [W * s, IP_Y * i.a * i.b * F(s) * G(s)], 0, 1, 'given', 2.6), txt([-1.8, 1.2], 'f·g', 18),
      txt([W / 2, 6.25], '∫₀¹ f·g dt = ?', 20));
  },
  widget: () => ({ k: 'value', min: -2.5, max: 2.5, step: 0.5, start: 2.5, display: 'slider' }),
  truth: ipTruth,
  live: (_i, p) => [seg([0, IP_Y * p], [W, IP_Y * p], 'pred', 2, true), txt([W + 0.7, IP_Y * p], 'avg?', 13, 'pred')],
  reveal: (i) => [seg([0, IP_Y * ipTruth(i)], [W, IP_Y * ipTruth(i)], 'truth', 3), truthText([W + 0.8, IP_Y * ipTruth(i) + 0.35], n(ipTruth(i)), 16)],
  hints: (i) => {
    const F = basis(i.f), G = basis(i.g), ys = xsOf(0, 1, 201).map((t) => i.a * i.b * F(t) * G(t)), hi = Math.max(...ys), lo = Math.min(...ys);
    return [
      [box([W / 2, 0], W + 0.4, 6.8)],
      [note([W / 2, -3.65], '∫₀¹ = average height', 15)],
      [seg([0, IP_Y * hi], [W, IP_Y * hi], 'hint', 2, true), seg([0, IP_Y * lo], [W, IP_Y * lo], 'hint', 2, true)],
      [note([W + 1.4, IP_Y * (hi + lo) / 2 + 0.3], 'midway', 13), note([W / 2, 3.65], '√2·√2 = 2', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => ipTruth(i) !== 0 && Math.abs(p - 2 * ipTruth(i)) < 0.01, hint: () => [note([W / 2, -3.65], 'sin² averages ½')] },
    { test: (p, i) => ipTruth(i) === 0 && Math.abs(p - i.a * i.b) < 0.01, hint: () => [note([W / 2, -3.65], 'different waves cancel')] },
    { test: (p, i) => ipTruth(i) !== 0 && Math.abs(p) < 0.01, hint: () => [note([W / 2, -3.65], 'same wave: no cancel')] },
  ],
});

interface LenI { c: [number, number, number] }
const lenTruth = ({ c }: LenI) => c[0] ** 2 + c[1] ** 2 + c[2] ** 2;
const uOf = ({ c }: LenI) => (t: number) => c[0] + c[1] * Math.SQRT2 * Math.cos(2 * PI * t) + c[2] * Math.SQRT2 * Math.sin(2 * PI * t);
const LY = 0.9, BX = [13.2, 14.8, 16.4];
const lenSq = defineProbe<LenI, number>({
  id: 'calculus.orthonormal-functions/length-squared', concept: 'calculus.orthonormal-functions', pattern: 'set-value', prompt: 'How big is the integral of u squared?', difficulty: 3,
  generate: (r) => {
    const V = [-1.5, -1, -0.5, 0, 0.5, 1, 1.5];
    for (let t = 0; t < 200; t++) {
      const c: [number, number, number] = [r.pick(V), r.pick(V), r.pick(V)];
      const s = c[0] ** 2 + c[1] ** 2 + c[2] ** 2;
      if (s >= 0.75 && s <= 3 && c.filter((x) => x !== 0).length >= 2) return { c };
    }
    return { c: [1, 0.5, -1] };
  },
  scene: (i) => {
    const u = uOf(i);
    return scene2([-1.6, -4.4, 17.6, 4.8],
      ...tAxes(W, 1, -4, 4, 't', 'u', [0.5, 1]), ...yTicks([-4, -2, 2, 4], (y) => LY * y),
      prm((s) => [W * s, LY * u(s)], 0, 1, 'given', 2.8),
      seg([12.4, 0], [17.2, 0], 'fixed', 1.2),
      ...i.c.map((c, k): El2 => ({ k: 'bar', x: BX[k]!, h: 1.2 * c, w: 0.8, role: 'accent', label: n(c) })),
      txt([BX[0]!, -3.3], '1', 14), txt([BX[1]!, -3.3], '√2 cos', 14), txt([BX[2]!, -3.3], '√2 sin', 14),
      txt([14.8, -3.95], 'coefficients', 15, 'accent'), txt([W / 2, 4.35], '∫₀¹ u² dt = ?', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: lenTruth,
  reveal: (i) => [truthText([14.8, 4.45], `${i.c.map((c) => `${n(c * c)}`).join(' + ')} = ${n(lenTruth(i))}`, 16)],
  hints: (i) => [
    [box([14.8, 0], 4.8, 5.0)],
    [note([14.8, 4.45], 'like a length²', 14)],
    [note([W / 2, -4.05], 'cross terms average 0', 14)],
    i.c.flatMap((c, k): El2[] => c === 0 ? [] : [rect(BX[k]! - 0.45 * Math.abs(c), 2.6, BX[k]! + 0.45 * Math.abs(c), 2.6 + 0.9 * Math.abs(c), 'hint', true, 2), note([BX[k]!, 2.35], `${n(c * c)}`, 13)]),
  ],
  misconceptions: [
    { test: (p, { c }) => Math.abs(p - (Math.abs(c[0]) + Math.abs(c[1]) + Math.abs(c[2]))) < 0.01, hint: () => [note([W / 2, -4.05], 'square each coefficient')] },
    { test: (p, { c }) => Math.abs(p - (c[0] + c[1] + c[2]) ** 2) < 0.01, hint: () => [note([W / 2, -4.05], 'square, then add')] },
    { test: (p, { c }) => Math.abs(p - (c[0] ** 2 + 2 * (c[1] ** 2 + c[2] ** 2))) < 0.01, hint: () => [note([W / 2, -4.05], '√2 makes them unit')] },
  ],
});

// ═════════════════════════ calculus.line-integral ═════════════════════════
const shoelace = (pts: readonly V2[]) => pts.reduce((s, p, k) => { const q = pts[(k + 1) % pts.length]!; return s + p[0] * q[1] - q[0] * p[1]; }, 0) / 2;
const perimeter = (pts: readonly V2[]) => pts.reduce((s, p, k) => { const q = pts[(k + 1) % pts.length]!; return s + Math.hypot(q[0] - p[0], q[1] - p[1]); }, 0);
const loopArrows = (pts: readonly V2[], role: Role = 'accent', width = 2.8): El2[] => pts.map((p, k) => arr(p, pts[(k + 1) % pts.length]!, role, width));
interface LoopI { pts: V2[] }
const signedArea = defineProbe<LoopI, number>({
  id: 'calculus.line-integral/signed-area', concept: 'calculus.line-integral', pattern: 'set-value', prompt: 'What does the loop integral give?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['rect', 'tri', 'L'] as const);
    let pts: V2[];
    if (kind === 'rect') { const w = r.int(2, 4), h = r.int(1, 3), x0 = r.int(0, 5 - w); pts = [[x0, 0], [x0 + w, 0], [x0 + w, h], [x0, h]]; }
    else if (kind === 'tri') { const a = r.int(2, 5), b = r.int(2, 3), x0 = r.int(0, 5 - a); pts = [[x0, 0], [x0 + a, 0], [x0, b]]; }
    else { const x0 = r.int(0, 2); pts = [[x0, 0], [x0 + 3, 0], [x0 + 3, 1], [x0 + 1, 1], [x0 + 1, 3], [x0, 3]]; }
    const y0 = r.int(0, 1); pts = pts.map(([x, y]) => [x, y + y0] as V2);
    return { pts: r() < 0.5 ? pts : [...pts].reverse() };
  },
  scene: ({ pts }) => scene2([-0.9, -0.9, 6.9, 5.4],
    { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    ...loopArrows(pts), ...pts.map((p) => pt(p, 'accent', 4)),
    txt([3, 4.85], '½∮(x dy − y dx)', 22)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ pts }) => shoelace(pts),
  reveal: ({ pts }) => [fillP(pts, 'truth'), truthText([3, 4.2], `= ${n(shoelace(pts))}`, 20)],
  hints: ({ pts }) => [
    [ring([(pts[0]![0] + pts[1]![0]) / 2, (pts[0]![1] + pts[1]![1]) / 2], 0.4)],
    [note([5.6, 4.2], '↺ +   ↻ −', 18)],
    [note([1.0, 4.2], '|value| = area', 15)],
    [fillP(pts, 'hint', 0.6), note([5.9, 0.4], 'count squares', 14)],
  ],
  misconceptions: [
    { test: (p, { pts }) => Math.abs(p + shoelace(pts)) < 0.01, hint: ({ pts }) => [note([3, 4.2], shoelace(pts) < 0 ? 'clockwise gives −' : 'counter-clockwise gives +')] },
    { test: (p, { pts }) => Math.abs(Math.abs(p) - 2 * Math.abs(shoelace(pts))) < 0.01, hint: () => [note([3, 4.2], 'the ½ halves it')] },
    { test: (p, { pts }) => Math.abs(Math.abs(p) - perimeter(pts)) < 0.3, hint: () => [note([3, 4.2], 'area, not perimeter')] },
  ],
});

interface WorkI { F: V2; A: V2; B: V2; sgn: number }
const workPath = ({ A, B, sgn }: WorkI) => { const d: V2 = [B[0] - A[0], B[1] - A[1]], L = Math.hypot(d[0], d[1]), nn: V2 = [-d[1] / L, d[0] / L]; return (s: number): V2 => [A[0] + s * d[0] + sgn * 0.8 * Math.sin(3 * PI * s) * nn[0], A[1] + s * d[1] + sgn * 0.8 * Math.sin(3 * PI * s) * nn[1]]; };
const workTruth = ({ F, A, B }: WorkI) => F[0] * (B[0] - A[0]) + F[1] * (B[1] - A[1]);
const workField = defineProbe<WorkI, number>({
  id: 'calculus.line-integral/work-constant-field', concept: 'calculus.line-integral', pattern: 'set-value', prompt: 'How much work does F do along the path?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const F: V2 = [r.int(-2, 2), r.int(-2, 2)];
      let A: V2 = [r.int(-4, -1), r.int(-2, 2)], B: V2 = [r.int(1, 4), r.int(-2, 2)];
      if (r() < 0.5) [A, B] = [B, A];
      const i = { F, A, B, sgn: r.sign() }, w = workTruth(i);
      if ((F[0] !== 0 || F[1] !== 0) && w !== 0 && Math.abs(w) <= 12 && Math.hypot(B[0] - A[0], B[1] - A[1]) >= 3) return i;
    }
    return { F: [1, 1], A: [-3, -1], B: [2, 1], sgn: 1 };
  },
  scene: (i) => {
    const path = workPath(i);
    return scene2([-5, -3.4, 5, 4.2],
      { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      { k: 'field', f: () => i.F, step: 2, scale: 0.35, role: 'accent', region: [-4.5, -3, 4.5, 2.6] },
      prm(path, 0, 0.96, 'given', 2.8), arr(path(0.96), path(1), 'given', 2.8),
      pt(i.A, 'given', 7, 'A'), pt(i.B, 'given', 7, 'B'),
      txt([-3.2, 3.6], `F = (${n(i.F[0])}, ${n(i.F[1])})`, 18, 'accent'), txt([2.6, 3.6], '∫ F·dr = ?', 20));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: workTruth,
  reveal: (i) => [{ k: 'segment', a: i.A, b: i.B, role: 'truth', width: 3, dash: true }, truthText([0, -3.0], `F·(B − A) = ${n(workTruth(i))}`, 18)],
  hints: (i) => {
    const dx = i.B[0] - i.A[0], dy = i.B[1] - i.A[1];
    return [
      [ring(i.A, 0.4), ring(i.B, 0.4)],
      [seg(i.A, i.B, 'hint', 2.5, true), note([(i.A[0] + i.B[0]) / 2, (i.A[1] + i.B[1]) / 2 + 0.5], 'same as straight', 14)],
      [arr(i.A, [i.B[0], i.A[1]], 'hint', 2.5, `Δx = ${n(dx)}`), arr([i.B[0], i.A[1]], i.B, 'hint', 2.5, `Δy = ${n(dy)}`)],
      [note([0, -3.0], `${n(i.F[0])}·${n(dx)} + …`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -workTruth(i), hint: () => [note([0, -3.0], 'the path runs A → B')] },
    { test: (p, i) => p !== workTruth(i) && p === Math.round(Math.hypot(...i.F) * Math.hypot(i.B[0] - i.A[0], i.B[1] - i.A[1])), hint: () => [note([0, -3.0], 'only the part along F')] },
    { test: (p, i) => p !== workTruth(i) && p === i.F[0] * (i.B[1] - i.A[1]) + i.F[1] * (i.B[0] - i.A[0]), hint: () => [note([0, -3.0], 'pair x with x')] },
  ],
});

// ═════════════════════════ calculus.greens-theorem ═════════════════════════
const linStr = (a: number, x: string, b: number, y: string) => {
  const parts: string[] = [];
  for (const [c, v] of [[a, x], [b, y]] as [number, string][]) {
    if (c === 0) continue;
    const mag = Math.abs(c) === 1 ? v : `${Math.abs(c)}${v}`;
    parts.push(parts.length === 0 ? (c < 0 ? `−${mag}` : mag) : (c < 0 ? `− ${mag}` : `+ ${mag}`));
  }
  return parts.length ? parts.join(' ') : '0';
};
interface GreenI { al: number; be: number; ga: number; de: number; pts: V2[] }
const greenTruth = ({ be, ga, pts }: GreenI) => (ga - be) * shoelace(pts);
const greenArea = defineProbe<GreenI, number>({
  id: 'calculus.greens-theorem/curl-times-area', concept: 'calculus.greens-theorem', pattern: 'set-value', prompt: 'What is the loop integral around the region?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const be = r.int(-2, 2), ga = r.int(-2, 2), al = r.int(-1, 1), de = r.int(-1, 1);
      let pts: V2[];
      if (r() < 0.6) { const w = r.int(1, 3), h = r.int(1, 2), x0 = -Math.floor(w / 2) - r.int(0, 1), y0 = -Math.floor(h / 2); pts = [[x0, y0], [x0 + w, y0], [x0 + w, y0 + h], [x0, y0 + h]]; }
      else { const [a, b] = r.pick([[2, 2], [2, 3], [3, 2], [4, 2], [2, 1]]); pts = [[-1, -1], [-1 + a!, -1], [-1, -1 + b!]]; }
      const i = { al, be, ga, de, pts }, v = greenTruth(i);
      if (ga !== be && Math.abs(ga - be) <= 3 && v !== 0 && Math.abs(v) <= 12 && (be !== 0 || ga !== 0)) return i;
    }
    return { al: 0, be: -1, ga: 1, de: 0, pts: [[-1, -1], [1, -1], [1, 1], [-1, 1]] };
  },
  scene: (i) => scene2([-4.2, -3.5, 4.2, 4.6],
    { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    { k: 'field', f: ([x, y]) => [i.al * x + i.be * y, i.ga * x + i.de * y], step: 1, scale: 0.2, role: 'fixed', region: [-3.5, -2.5, 3.5, 2.6] },
    fillP(i.pts, 'accent', 0.45), ...loopArrows(i.pts, 'accent', 3),
    txt([-2.3, 3.75], `P = ${linStr(i.al, 'x', i.be, 'y')}`, 18), txt([2.3, 3.75], `Q = ${linStr(i.ga, 'x', i.de, 'y')}`, 18),
    txt([0, 3.1], '∮ P dx + Q dy = ?', 17)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: greenTruth,
  reveal: (i) => [fillP(i.pts, 'truth'), truthText([0, -3.1], `(${n(i.ga)} − ${i.be < 0 ? `(${n(i.be)})` : n(i.be)})·${n(shoelace(i.pts))} = ${n(greenTruth(i))}`, 18)],
  hints: (i) => [
    [box([0, 3.75], 8.0, 0.8)],
    [note([0, -3.1], '∬ (∂Q/∂x − ∂P/∂y) dA', 16)],
    [note([2.3, 4.35], `∂Q/∂x = ${n(i.ga)}`, 14), note([-2.3, 4.35], `∂P/∂y = ${n(i.be)}`, 14)],
    [fillP(i.pts, 'hint', 0.6), note([3.2, -2.4], `area ${n(shoelace(i.pts))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => p !== greenTruth(i) && p === (i.ga + i.be) * shoelace(i.pts), hint: () => [note([0, -2.5], 'subtract ∂P/∂y')] },
    { test: (p, i) => p === -greenTruth(i), hint: () => [note([0, -2.5], '∂Q/∂x − ∂P/∂y, this order')] },
    { test: (p, i) => p !== greenTruth(i) && p === i.ga - i.be, hint: () => [note([0, -2.5], 'times the area')] },
  ],
});

interface GsI { p: number; q: number }
const GS_C: V2 = [-4.6, 0], GS_X = 2.5, GS_Y = 0.5;
const gsTruth = ({ p, q }: GsI) => xsOf(0, 10, 21).map((X) => GS_Y * (p + q) * (X / GS_X));
const greenSketch = defineProbe<GsI, number[]>({
  id: 'calculus.greens-theorem/sketch-vs-area', concept: 'calculus.greens-theorem', pattern: 'sketch-curve', prompt: 'Sketch the loop integral against the area.', difficulty: 3,
  generate: (r) => { const [p, q] = r.pick([[1, 1], [0, 1], [1, 0], [0, -1], [-1, 0], [-1, -1], [2, 0], [0, 2]]); return { p: p!, q: q! }; },
  scene: ({ p, q }) => scene2([-8, -4.9, 11.4, 4.7],
    { k: 'field', f: ([x, y]) => [-p * y, q * (x - GS_C[0])], step: 0.8, scale: 0.3, role: 'fixed', region: [-7.4, -2.6, -1.8, 2.6] },
    ...[0.7, 1.3, 1.9].map((rr): El2 => ({ k: 'circle', c: GS_C, r: rr, role: 'accent', dash: true, width: 1.6 })),
    txt([-6.0, 3.7], `P = ${linStr(0, 'x', -p, 'y')}`, 17), txt([-3.1, 3.7], `Q = ${linStr(q, 'x', 0, 'y')}`, 17),
    ...tAxes(GS_X, 4, -4.4, 4.0, 'area', '∮', [1, 2, 3, 4]), ...yTicks([-8, -4, 4, 8], (y) => GS_Y * y)),
  widget: () => ({ k: 'sketch', from: 0, to: 10, samples: 21, yMin: -4.4, yMax: 4.4 }),
  truth: gsTruth,
  judge: sketchJudge(gsTruth, 0.45),
  reveal: ({ p, q }) => [seg([0, 0], [10, GS_Y * (p + q) * 4], 'truth', 3), truthText([7.5, GS_Y * (p + q) * 3 + (p + q > 0 ? -0.7 : 0.7)], `slope ${n(p + q)}`, 16)],
  hints: ({ p, q }) => [
    [box([-4.55, 3.7], 6.3, 0.8)],
    [note([-4.6, -3.6], '∮ = ∬(Q_x − P_y)', 15)],
    [mark([GS_X, GS_Y * (p + q)], 'A = 1')],
    [mark([2 * GS_X, 2 * GS_Y * (p + q)]), mark([4 * GS_X, 4 * GS_Y * (p + q)])],
  ],
  misconceptions: [
    { test: (pr, i) => rms(pr, gsTruth(i).map((y) => -y)) < 0.6, hint: () => [note([-4.6, -4.4], 'check the sign of Q_x − P_y')] },
    { test: (pr) => rms(pr, pr.map(() => 0)) < 0.5, hint: () => [note([-4.6, -4.4], 'more area, more ∮')] },
  ],
});

// ═════════════════════════ calculus.sphere-area-element ═════════════════════════
const patchPts = (u0: number, u1: number, v0: number, v1: number, N = 12): V3[] => [
  ...xsOf(v0, v1, N).map((v) => sph(u0, v)), ...xsOf(u0, u1, N).map((u) => sph(u, v1)),
  ...xsOf(v1, v0, N).map((v) => sph(u1, v)), ...xsOf(u1, u0, N).map((u) => sph(u, v0)),
];
const patchEls = (u0: number, u1: number, v0: number, v1: number, role: Role): El3[] => [
  { k: 'path3', pts: patchPts(u0, u1, v0, v1), closed: true, role, width: 3.5 },
  ...[1, 2, 3].map((j): El3 => ({ k: 'path3', pts: xsOf(u0, u1, 6).map((u) => sph(u, v0 + ((v1 - v0) * j) / 4)), role, width: 1.2 })),
  { k: 'path3', pts: xsOf(v0, v1, 8).map((v) => sph((u0 + u1) / 2, v)), role, width: 1.2 },
];
const DU = 10 * DEG, DV = 40 * DEG;
const ratioTruth = (u: number) => Number(((Math.sin((u + 10) * DEG) - Math.sin(u * DEG)) / Math.sin(DU)).toFixed(3));
const patchRatio = defineProbe<{ u: number }, number>({
  id: 'calculus.sphere-area-element/patch-ratio', concept: 'calculus.sphere-area-element', pattern: 'set-value', prompt: 'How big is the upper patch?', difficulty: 3,
  generate: (r) => ({ u: r.pick([30, 40, 50, 60, 70]) }),
  scene: ({ u }) => scene3([
    { k: 'sphere3', c: [0, 0, 0], r: 1, role: 'fixed', opacity: 0.12 },
    { k: 'path3', pts: latCircle(0), closed: true, role: 'fixed', width: 1.2 },
    { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 2.8, role: 'fixed' },
    ...patchEls(0, DU, -DV / 2, DV / 2, 'given'), ...patchEls(u * DEG, u * DEG + DU, -DV / 2, DV / 2, 'accent'),
    { k: 'text3', at: v3s(sph(5 * DEG, 0), 1.25), text: 'area 1', size: 15 },
    { k: 'text3', at: v3s(sph((u + 5) * DEG, 0), 1.25), text: '?', size: 18, role: 'accent' },
    { k: 'text3', at: v3s(sph((u + 5) * DEG, -DV / 2 - 0.25), 1.12), text: `lat ${u}°`, size: 13, role: 'fixed' },
    { k: 'text3', at: [0, 0, -1.3], text: '10° × 40° each', size: 13, role: 'fixed' },
  ], { distance: 3.9, target: [0.3, 0, 0.3], yaw: -0.25, pitch: ((u + 5) / 2) * DEG }),
  widget: () => ({ k: 'value', min: 0, max: 1.2, step: 0.05, start: 1.2, display: 'slider' }),
  truth: ({ u }) => ratioTruth(u),
  tolerance: 0.05,
  reveal: ({ u }) => [{ k: 'text3', at: v3s(sph((u + 5) * DEG, DV / 2 + 0.3), 1.15), text: `≈ cos ${u + 5}° = ${n(ratioTruth(u))}`, size: 15, role: 'truth' }, { k: 'path3', pts: patchPts(u * DEG, u * DEG + DU, -DV / 2, DV / 2), closed: true, role: 'truth', width: 4 }],
  hints: ({ u }) => {
    const L = (u + 5) * DEG;
    return [
      [ring3(v3s(sph(L, 0), 1.02), 0.12)],
      [note3(v3s(sph(L, DV / 2 + 0.35), 1.1), 'narrower up here')],
      [{ k: 'path3', pts: latCircle(L), closed: true, role: 'hint', width: 2 }, { k: 'segment3', a: [0, 0, Math.sin(L)], b: sph(L, 0), role: 'hint', width: 3 }, note3([Math.cos(L) / 2, 0, Math.sin(L) + 0.12], `r = cos ${u + 5}°`)],
      [note3([0, 0, 1.3], 'width × cos(lat)')],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(p - 1) < 0.03, hint: () => [note3([0, 0, -1.55], 'rings shrink near the pole')] },
    { test: (p, { u }) => Math.abs(p - Math.sin((u + 5) * DEG)) < 0.04, hint: () => [note3([0, 0, -1.55], 'cos, not sin')] },
    { test: (p, { u }) => Math.abs(p - (90 - u - 5) / 90) < 0.03 && Math.abs((90 - u - 5) / 90 - ratioTruth(u)) > 0.06, hint: () => [note3([0, 0, -1.55], 'not linear in latitude')] },
  ],
});

const capTruth = (u0: number) => 2 * PI * (1 - Math.sin(u0 * DEG));
const capArea = defineProbe<{ u0: number }, number>({
  id: 'calculus.sphere-area-element/cap-area', concept: 'calculus.sphere-area-element', pattern: 'set-value', prompt: 'How much area is in the cap?', difficulty: 3,
  generate: (r) => ({ u0: r.pick([-30, 0, 30, 45, 60]) }),
  scene: ({ u0 }) => {
    const U = u0 * DEG;
    return scene3([
      { k: 'sphere3', c: [0, 0, 0], r: 1, role: 'fixed', opacity: 0.12 },
      { k: 'path3', pts: latCircle(0), closed: true, role: 'fixed', width: 1.2 },
      { k: 'path3', pts: latCircle(U), closed: true, role: 'accent', width: 4 },
      ...[1, 2, 3].map((j): El3 => ({ k: 'path3', pts: latCircle(U + ((PI / 2 - U) * j) / 4, 48), closed: true, role: 'accent', width: 1.2 })),
      ...[0, 1, 2, 3, 4, 5, 6, 7].map((j): El3 => ({ k: 'path3', pts: xsOf(U, PI / 2, 10).map((u) => sph(u, (j * PI) / 4)), role: 'accent', width: 1.2 })),
      { k: 'text3', at: v3s(sph(U, 1.0), 1.3), text: `lat ${n(u0)}°`, size: 15, role: 'accent' },
      { k: 'text3', at: [0, 0, -1.35], text: 'unit sphere', size: 13, role: 'fixed' },
    ], { distance: 4.7, target: [0, 0, 0], yaw: -0.8, pitch: 0.35 });
  },
  widget: () => ({ k: 'value', min: 0, max: 13, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ u0 }) => capTruth(u0),
  tolerance: 0.11,
  reveal: ({ u0 }) => [{ k: 'text3', at: [0, 0, 1.4], text: `2π(1 − sin ${u0}°) = ${n(capTruth(u0))}`, size: 16, role: 'truth' }, { k: 'path3', pts: latCircle(u0 * DEG), closed: true, role: 'truth', width: 5 }],
  hints: ({ u0 }) => {
    const s = Math.sin(u0 * DEG);
    return [
      [ring3([0, 0, 1], 0.15)],
      [note3([0, 0, 1.45], 'whole sphere 4π')],
      [note3([0, 0, -1.55], '∫ cos u du dv')],
      [{ k: 'segment3', a: [0, 0, s], b: [0, 0, 1], role: 'hint', width: 4 }, note3([0.1, 0, (s + 1) / 2], `height ${n(1 - s)}`), note3([0, 0, -1.75], 'area ∝ height')],
    ];
  },
  misconceptions: [
    { test: (p, { u0 }) => Math.abs(p - PI * Math.cos(u0 * DEG) ** 2) < 0.12, hint: () => [note3([0, 0, -1.95], 'curved cap, not flat disc')] },
    { test: (p, { u0 }) => Math.abs(p - 2 * capTruth(u0)) < 0.12, hint: () => [note3([0, 0, -1.95], 'whole sphere is 4π')] },
    { test: (p, { u0 }) => u0 !== 45 && u0 !== 0 && Math.abs(p - 2 * PI * (1 - Math.cos(u0 * DEG))) < 0.12, hint: () => [note3([0, 0, -1.95], 'height uses sin(lat)')] },
  ],
});

// ═════════════════════════ calculus.penalty-method ═════════════════════════
interface PenI { S: number; T: number }
const penBest = ({ S, T }: PenI, g: number) => (S + g * T) / (1 + g);
const penTruth = (i: PenI) => xsOf(0, 10, 21).map((g) => penBest(i, g));
const costT = ({ S, T }: PenI, g = 'γ') => `${S === 0 ? 'a²' : `(a − ${S})²`} + ${g}(a − ${T})²`;
const penSketch = defineProbe<PenI, number[]>({
  id: 'calculus.penalty-method/sketch-best-a', concept: 'calculus.penalty-method', pattern: 'sketch-curve', prompt: 'Sketch the best a as γ grows.', difficulty: 3,
  generate: (r) => { const [S, T] = r.pick([[0, 2], [0, 3], [1, 3]]); return { S: S!, T: T! }; },
  scene: (i) => scene2([-1.6, -1.1, 12.6, 4.5],
    ...tAxes(1, 10, -0.4, 3.6, 'γ', 'best a', [2, 4, 6, 8, 10]), ...yTicks([1, 2, 3], (y) => y),
    seg([0, i.T], [10, i.T], 'accent', 1.8, true), txt([11.3, i.T], 'target', 14, 'accent'),
    ...(i.S !== 0 ? [seg([0, i.S], [10, i.S], 'fixed', 1.5, true)] : []), txt([11.3, i.S + 0.2], i.S === 0 ? 'a² pull' : '(a − 1)² pull', 13, 'fixed'),
    txt([5, 4.1], `cost = ${costT(i)}`, 18)),
  widget: () => ({ k: 'sketch', from: 0, to: 10, samples: 21, yMin: -0.4, yMax: 3.8 }),
  truth: penTruth,
  judge: sketchJudge(penTruth, 0.25),
  reveal: (i) => [prm((s) => [10 * s, penBest(i, 10 * s)], 0, 1, 'truth', 3)],
  hints: (i) => [
    [ring([0, i.S], 0.35), note([1.3, i.S + 0.55], 'γ = 0', 14)],
    [nudge([2, i.S + 0.2], [2, i.T - 0.2], 'pulled up')],
    [mark([1, penBest(i, 1)], 'γ = 1: halfway')],
    [mark([3, penBest(i, 3)]), mark([9, penBest(i, 9)])],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, p.map(() => i.T)) < 0.3, hint: () => [note([5, 1.4], 'soft: never quite T')] },
    { test: (p, i) => rms(p, xsOf(0, 10, 21).map((g) => i.S + ((i.T - i.S) * g) / 10)) < 0.3, hint: () => [note([5, 1.4], 'big moves early on')] },
  ],
});

interface PbI { g: number; T: number }
const gStr = (g: number) => (g === 1 ? '' : g === 1 / 3 ? '⅓' : String(g));
const PB_Y = 0.5;
/** y = f(a)·PB_Y on [lo, hi], keeping only the part below `cap`. */
const capped = (f: (a: number) => number, lo: number, hi: number, cap: number, role: Role, width = 2.4, dash = false): El2 => {
  const pts = xsOf(lo, hi, 80).map((a): V2 => [a, PB_Y * f(a)]).filter((p) => p[1] <= cap);
  return poly(pts, role, width, dash);
};
const penBestA = defineProbe<PbI, number>({
  id: 'calculus.penalty-method/best-a', concept: 'calculus.penalty-method', pattern: 'place-point', prompt: 'Where is the total cost smallest?', difficulty: 3,
  generate: (r) => ({ g: r.pick([1, 3, 1 / 3]), T: r.pick([1, 2, 3, 4]) }),
  scene: ({ g, T }) => scene2([-1.6, -1.7, 5.3, 4.5],
    { k: 'numberline', from: -1, to: 4.5, step: 0.5, role: 'fixed' },
    capped((a) => a * a, -1, 4.5, 3.6, 'given'), capped((a) => g * (a - T) ** 2, -1, 4.5, 3.6, 'accent'),
    txt([-0.9, 3.3], 'a²', 16), txt([Math.min(4.6, T + 0.9), 3.3], `${gStr(g)}(a − ${T})²`, 15, 'accent'),
    pt([T, 0], 'accent', 6, 'target'),
    txt([1.8, 4.1], `total = a² + ${gStr(g)}(a − ${T})²`, 18), txt([4.6, -0.6], 'a', 15, 'fixed')),
  widget: () => ({ k: 'value', min: -1, max: 4.5, step: 0.25, start: -0.75, display: 'numberline' }),
  truth: ({ g, T }) => (g * T) / (1 + g),
  reveal: ({ g, T }) => [capped((a) => a * a + g * (a - T) ** 2, -1, 4.5, 3.9, 'truth', 2.6, true), truthPoint([(g * T) / (1 + g), 0], n((g * T) / (1 + g)))],
  hints: ({ g, T }) => [
    [ring([0, 0], 0.3), ring([T, 0], 0.3)],
    [note([1.8, -1.3], g > 1 ? 'target pulls harder' : g < 1 ? 'a² pulls harder' : 'equal pulls', 15)],
    [bracket(g > 1 ? T / 2 : g < 1 ? 0 : T / 4, g > 1 ? T : g < 1 ? T / 2 : (3 * T) / 4, -0.8)],
    [note([1.8, 3.6], `slopes cancel: 2a = ${g === 1 ? '' : gStr(g) + '·'}2(${T} − a)`, 14)],
  ],
  misconceptions: [
    { test: (p, { g, T }) => g !== 1 && Math.abs(p - T / 2) < 0.01, hint: () => [note([1.8, -1.3], 'the weight γ matters')] },
    { test: (p, { T }) => Math.abs(p - T) < 0.01, hint: () => [note([1.8, -1.3], 'soft, not a hard rule')] },
    { test: (p, { g, T }) => g !== 1 && Math.abs(p - T / (1 + g)) < 0.01, hint: () => [note([1.8, -1.3], 'closer to the heavier pull')] },
  ],
});

// ═════════════════════════ calculus.constrained-variations ═════════════════════════
interface PushI { A: number; x: number }
const PW = 0.8;
const trackY = (A: number) => (x: number) => A * Math.sin(PW * x);
const pushGeo = ({ A, x }: PushI) => {
  const h1 = A * PW * Math.cos(PW * x), h2 = -A * PW * PW * Math.sin(PW * x);
  const t = normalize([1, h1]), nn = normalize([-h1, 1]).map((c) => c * Math.sign(h2));
  const kappa = Math.abs(h2) / (1 + h1 * h1) ** 1.5;
  return { P: [x, trackY(A)(x)] as V2, t: [t[0]!, t[1]!] as V2, nn: [nn[0]!, nn[1]!] as V2, R: 1 / kappa };
};
const angTo = (v: V2, d: V2) => Math.acos(Math.max(-1, Math.min(1, (v[0] * d[0] + v[1] * d[1]) / (Math.hypot(v[0], v[1]) * Math.hypot(d[0], d[1]) || 1))));
const pushDir = defineProbe<PushI, V2>({
  id: 'calculus.constrained-variations/push-direction', concept: 'calculus.constrained-variations', pattern: 'place-vector', prompt: 'Which way does the λ term push here?', difficulty: 4,
  generate: (r) => ({ A: r.pick([1, 1.3]), x: r.pick([-3, -1.2, 1.2, 3]) }),
  scene: (i) => {
    const { P, t } = pushGeo(i);
    return scene2([-5, -3.4, 5, 3.6],
      seg([-4.8, 0], [4.8, 0], 'fixed', 1),
      prm((s) => [s, trackY(i.A)(s)], -4.7, 4.7, 'given', 3.5),
      pt(P, 'accent', 8, 'q(t)'), arr([P[0] - 0.9 * t[0], P[1] - 0.9 * t[1]], [P[0] - 0.35 * t[0], P[1] - 0.35 * t[1]], 'fixed', 2),
      txt([-2.6, 3.1], 'min ∫|q̇|² dt', 17), txt([1.4, 3.1], '+ λ(t)·C(q)', 17, 'accent'),
      txt([3.4, -2.9], 'C = 0: the track', 14, 'fixed'));
  },
  widget: (i) => { const { P, t } = pushGeo(i); return { k: 'vector', from: P, start: [P[0] + 1.4 * t[0], P[1] + 1.4 * t[1]], snap: 0.1 }; },
  truth: (i) => { const { P, nn } = pushGeo(i); return [P[0] + 1.4 * nn[0], P[1] + 1.4 * nn[1]]; },
  judge: (p, i) => { const { P, nn } = pushGeo(i), v: V2 = [p[0] - P[0], p[1] - P[1]], e = angTo(v, nn); const L = Math.hypot(v[0], v[1]); return { ok: e <= 20 * DEG && L >= 0.4 && L <= 2.8, err: e }; },
  reveal: (i) => { const { P, nn } = pushGeo(i); return [arr(P, [P[0] + 1.4 * nn[0], P[1] + 1.4 * nn[1]], 'truth', 3.5, 'λ∇C')]; },
  hints: (i) => {
    const { P, t, nn, R } = pushGeo(i);
    return [
      [ring(P, 0.45)],
      [seg([P[0] - 1.6 * t[0], P[1] - 1.6 * t[1]], [P[0] + 1.6 * t[0], P[1] + 1.6 * t[1]], 'hint', 2, true), note([P[0], P[1] + (nn[1] > 0 ? -0.9 : 0.9)], '∇C ⟂ track', 14)],
      [seg([P[0] - 1.6 * nn[0], P[1] - 1.6 * nn[1]], [P[0] + 1.6 * nn[0], P[1] + 1.6 * nn[1]], 'hint', 2.5, true)],
      (() => { const C: V2 = [P[0] + R * nn[0], P[1] + R * nn[1]], a = Math.atan2(P[1] - C[1], P[0] - C[0]), da = Math.min(1.2, 2.2 / R); return [{ k: 'arc', c: C, r: R, a0: a - da, a1: a + da, role: 'hint', dash: true } as El2, note([P[0] + 2.2 * t[0], P[1] + 2.2 * t[1] + (nn[1] > 0 ? 0.5 : -0.5)], 'bending circle', 13)]; })(),
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { P, t } = pushGeo(i), v: V2 = [p[0] - P[0], p[1] - P[1]]; return Math.min(angTo(v, t), angTo(v, [-t[0], -t[1]])) < 30 * DEG; }, hint: () => [note([0, -3.0], 'λ∇C is ⟂ the track')] },
    { test: (p, i) => { const { P, nn } = pushGeo(i); return angTo([p[0] - P[0], p[1] - P[1]], [-nn[0], -nn[1]]) < 30 * DEG; }, hint: () => [note([0, -3.0], 'it pulls into the bend')] },
  ],
});

interface XtI { kind: 0 | 1 | 2; k: number; opts: number[]; answer: number }
const kS = (k: number) => (k === 1 ? '' : String(k));
const XT_C = (kind: number, k: number) => [`ẏ − ${kS(k)}xẋ`, `ẏ − ${kS(k)}x`, `ẏ − ${kS(k)}ẋ`][kind]!;
const XT_EQ = (j: number, k: number) => [`2ẍ = ${kS(k)}λ̇x`, `2ẍ = −${kS(k)}λ`, `2ẍ = ${kS(k)}λ̇`, '2ẍ = 0'][j]!;
const extraTerm = defineProbe<XtI, number>({
  id: 'calculus.constrained-variations/extra-term', concept: 'calculus.constrained-variations', pattern: 'pick-picture', prompt: 'Which x-equation comes out?', difficulty: 4,
  generate: (r) => { const kind = r.pick([0, 1, 2] as const), k = r.pick([1, 2, 3]), opts = r.shuffle([0, 1, 2, 3]); return { kind, k, opts, answer: opts.indexOf(kind) }; },
  scene: ({ kind, k }) => scene2([-4.4, -2.4, 4.4, 2.8],
    txt([0, 2.1], 'L = ẋ² + ẏ² + λ(t)·C', 24), txt([0, 1.0], `C = ${XT_C(kind, k)}`, 24, 'accent'),
    txt([0, -0.3], 'd/dt (∂L/∂ẋ) = ∂L/∂x', 18, 'fixed'), txt([0, -1.5], 'x-equation = ?', 18)),
  widget: ({ k, opts }) => ({ k: 'choice', options: opts.map((j) => scene2([-2, -0.9, 2, 0.9], txt([0, 0], XT_EQ(j, k), 26))) }),
  truth: ({ answer }) => answer,
  reveal: ({ kind, k }) => [truthText([0, -2.05], XT_EQ(kind, k), 22)],
  hints: ({ kind, k }) => [
    [box([0, 1.0], 4.2, 0.8)],
    [note([0, -2.05], '∂L/∂ẋ = 2ẋ + λ·∂C/∂ẋ', 15)],
    [note([-2.6, 0.45], `∂C/∂ẋ = ${['−' + kS(k) + 'x', '0', '−' + (k === 1 ? '1' : String(k))][kind]}`, 14), note([2.6, 0.45], `∂C/∂x = ${['−' + kS(k) + 'ẋ', '−' + (k === 1 ? '1' : String(k)), '0'][kind]}`, 14)],
    [note([0, 2.65], '∂L/∂x = λ·∂C/∂x', 15), note([0, -0.9], kind === 2 ? 'λ̇ appears' : kind === 0 ? 'product rule' : 'only ∂L/∂x moves', 14)],
  ],
  misconceptions: optMis<XtI>(4, (i, j) => [note([0, -2.05], i.opts[j] === 3 ? 'λ·C adds a term' : 'differentiate λ(t) too')]),
});

// ═════════════════════════ linalg.bch-formula ═════════════════════════
interface BchI { A: number[][]; B: number[][]; v: 0 | 1 }
const bchGap = ({ A, B, v }: BchI, e: number) => {
  const left = mul(expm(scaleM(A, e)), expm(scaleM(B, e)));
  const X = addM(scaleM(addM(A, B), e), v === 1 ? scaleM(brk(A, B), (e * e) / 2) : scaleM(A, 0));
  return frob(subM(left, expm(X)));
};
const BCH_E = 0.4;
const bchTruth = (i: BchI) => Number(((4 * bchGap(i, BCH_E / 2)) / bchGap(i, BCH_E)).toFixed(3));
const m2 = (r: Rng) => [[r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1)]];
const bchHalve = defineProbe<BchI, number>({
  id: 'linalg.bch-formula/halve-epsilon', concept: 'linalg.bch-formula', pattern: 'set-value', prompt: 'Halve ε: how tall is the new gap?', difficulty: 4,
  generate: (r) => {
    const v = r.pick([0, 1] as const);
    for (let t = 0; t < 200; t++) {
      const A = m2(r), B = m2(r), C = brk(A, B), D = subM(brk(A, C), brk(B, C));
      if (frob(C) >= 1 && (v === 0 || frob(D) >= 1)) return { A, B, v };
    }
    return { A: [[0, 1], [0, 0]], B: [[0, 0], [1, 0]], v };
  },
  scene: (i) => scene2([-6.4, -1.4, 6.2, 6.2],
    txt([-5.6, 4.0], 'A =', 18), { k: 'matrix', at: [-5.0, 4.45], rows: i.A, role: 'given' },
    txt([-5.6, 2.2], 'B =', 18), { k: 'matrix', at: [-5.0, 2.65], rows: i.B, role: 'given' },
    txt([1.3, 5.6], i.v === 0 ? 'gap = ‖e^{εA}e^{εB} − e^{ε(A+B)}‖' : 'gap = ‖e^{εA}e^{εB} − e^{ε(A+B) + ½ε²[A,B]}‖', 18),
    seg([-1, 0], [4.6, 0], 'fixed', 1.5),
    { k: 'bar', x: 0.6, h: 4, w: 1.1, role: 'given' }, txt([0.6, -0.55], 'ε = 0.4', 15),
    { k: 'bar', x: 3.0, h: 4, w: 1.1, role: 'fixed', dash: true, opacity: 0.35 }, txt([3.0, -0.55], 'ε = 0.2', 15),
    txt([3.0, 4.5], '?', 22, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 4, display: 'slider' }),
  truth: bchTruth,
  tolerance: 0.15,
  live: (_i, p) => [{ k: 'bar', x: 3.0, h: p, w: 1.1, role: 'pred' }],
  reveal: (i) => [{ k: 'bar', x: 3.0, h: bchTruth(i), w: 1.1, role: 'truth' }, truthText([4.6, bchTruth(i) + 0.4], i.v === 0 ? '≈ ¼' : '≈ ⅛', 18)],
  hints: (i) => [
    [ring([0.6, 4], 0.5)],
    [note([1.3, 4.9], 'first missing term?', 15)],
    [note([-4.4, 0.6], i.v === 0 ? 'left: ½ε²[A,B]' : 'left: ε³ terms', 16)],
    [note([-4.4, -0.3], i.v === 0 ? '(½)² = ¼' : '(½)³ = ⅛', 16)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p - 2) < 0.2, hint: () => [note([1.3, 4.9], 'it shrinks faster than ε')] },
    { test: (p, i) => i.v === 0 && Math.abs(p - 0.5) < 0.15, hint: () => [note([1.3, 4.9], 'an ε² term is left')] },
    { test: (p, i) => i.v === 1 && Math.abs(p - 1) < 0.15, hint: () => [note([1.3, 4.9], '½ε²[A,B] is matched')] },
  ],
});

type BchCase = 'comm' | 'heis' | 'rot';
interface StopI { cs: BchCase; A: number[][]; B: number[][]; opts: number[]; answer: number }
const STOP_T = ['A + B', 'A + B + ½[A,B]', 'A + B + ½[A,B] + ⋯', 'A + B + [A,B]'];
const nz = (r: Rng) => r.pick([1, 2, -1]);
const bchStops = defineProbe<StopI, number>({
  id: 'linalg.bch-formula/series-stops', concept: 'linalg.bch-formula', pattern: 'pick-picture', prompt: 'Which exponent makes e^A e^B exact?', difficulty: 4,
  generate: (r) => {
    const cs = r.pick(['comm', 'heis', 'rot'] as const);
    let A: number[][], B: number[][];
    if (cs === 'comm') { A = [[nz(r), 0], [0, nz(r)]]; B = [[nz(r), 0], [0, nz(r)]]; }
    else if (cs === 'heis') { A = [[0, nz(r), r.int(0, 1)], [0, 0, 0], [0, 0, 0]]; B = [[0, 0, r.int(0, 1)], [0, 0, nz(r)], [0, 0, 0]]; }
    else { const a = nz(r), b = nz(r); A = [[0, -a], [a, 0]]; B = [[b, 0], [0, -b]]; }
    const opts = r.shuffle([0, 1, 2, 3]);
    return { cs, A, B, opts, answer: opts.indexOf(cs === 'comm' ? 0 : cs === 'heis' ? 1 : 2) };
  },
  scene: ({ A, B }) => {
    const C = roundM(brk(A, B)), w = A.length === 3 ? 2.4 : 1.9;
    return scene2([-4.6, -3.6, 5.6, 2.8],
      txt([-4.0 + w / 2, 1.75], 'A', 18), { k: 'matrix', at: [-4.0, 1.3], rows: A },
      txt([-0.6 + w / 2, 1.75], 'B', 18), { k: 'matrix', at: [-0.6, 1.3], rows: B },
      txt([2.8 + w / 2, 1.75], '[A,B] = AB − BA', 16, 'accent'), { k: 'matrix', at: [2.8, 1.3], rows: C, role: 'accent' },
      txt([0.5, 2.45], 'e^A e^B = e^{?}', 20));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((j) => scene2([-2.4, -0.8, 2.4, 0.8], txt([0, 0], STOP_T[j]!, 21))) }),
  truth: ({ answer }) => answer,
  reveal: ({ cs }) => [truthText([0.5, -3.2], STOP_T[cs === 'comm' ? 0 : cs === 'heis' ? 1 : 2]!, 20)],
  hints: ({ A, B }) => {
    const C = brk(A, B), w = A.length === 3 ? 2.4 : 1.9;
    return [
      [box([2.8 + w / 2, 0.75 - (w > 2 ? 0.1 : 0.05)], w + 0.6, w > 2 ? 1.75 : 1.4)],
      [note([0.5, -0.9], 'zero bracket ends', 15)],
      [txt([-3.0, -1.5], '[A,[A,B]]', 14, 'hint'), { k: 'matrix', at: [-3.0 - w / 2, -1.8], rows: roundM(brk(A, C)), role: 'hint' }],
      [txt([2.0, -1.5], '[B,[A,B]]', 14, 'hint'), { k: 'matrix', at: [2.0 - w / 2, -1.8], rows: roundM(brk(B, C)), role: 'hint' }],
    ];
  },
  misconceptions: optMis<StopI>(4, (i, j) => [note([0.5, -3.2], i.opts[j] === 3 ? 'the bracket gets ½' : i.cs === 'comm' ? '[A,B] = 0: nothing extra' : i.cs === 'rot' ? '[A,[A,B]] ≠ 0: it continues' : '[A,B] ≠ 0 adds a term')]),
});

// ═════════════════════════ linalg.conjugation-series ═════════════════════════
const N3: number[][] = [[0, 1, 0], [0, 0, 1], [0, 0, 0]];
const adDepth = (A: Mat, B: Mat) => { let C = B, d = 0; for (let k = 0; k < 8; k++) { C = brk(A, C); if (isZero(C)) break; d++; } return d; };
const E = (i: number, j: number, v = 1): number[][] => Array.from({ length: 3 }, (_, a) => Array.from({ length: 3 }, (_, b) => (a === i && b === j ? v : 0)));
const conjDegree = defineProbe<{ B: number[][] }, number>({
  id: 'linalg.conjugation-series/degree', concept: 'linalg.conjugation-series', pattern: 'count', prompt: 'What is the highest power of h?', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const B = addM(E(r.int(0, 2), r.int(0, 2), r.pick([1, 2])), r() < 0.4 ? E(r.int(0, 2), r.int(0, 2), r.pick([1, -1])) : E(0, 0, 0)) as number[][];
      if (adDepth(N3, B) >= 1) return { B };
    }
    return { B: E(2, 0) };
  },
  scene: ({ B }) => scene2([-5.4, -3.6, 5.4, 2.9],
    txt([-3.3, 1.6], 'A', 18), { k: 'matrix', at: [-4.5, 1.2], rows: N3 },
    txt([1.0, 1.6], 'B', 18), { k: 'matrix', at: [-0.2, 1.2], rows: B, role: 'accent' },
    txt([0, 2.45], 'e^{−hA} B e^{hA} = B − h[A,B] + (h²/2)[A,[A,B]] − ⋯', 17),
    txt([4.2, 0.6], 'power?', 16, 'fixed')),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ B }) => adDepth(N3, B),
  reveal: ({ B }) => [truthText([0, -3.25], `degree ${adDepth(N3, B)}`, 20)],
  hints: ({ B }) => {
    const C1 = brk(N3, B), C2 = brk(N3, C1), C3 = brk(N3, C2);
    return [
      [note([0, -0.6], 'zero bracket: stop', 15)],
      [txt([-3.6, -1.1], '[A,B]', 14, 'hint'), { k: 'matrix', at: [-4.8, -1.4], rows: roundM(C1), role: 'hint', cell: 26 }],
      [txt([0, -1.1], '[A,[A,B]]', 14, 'hint'), { k: 'matrix', at: [-1.2, -1.4], rows: roundM(C2), role: 'hint', cell: 26 }],
      [txt([3.6, -1.1], 'next bracket', 14, 'hint'), { k: 'matrix', at: [2.4, -1.4], rows: roundM(C3), role: 'hint', cell: 26 }],
    ];
  },
  misconceptions: [
    { test: (p, { B }) => p === adDepth(N3, B) + 1, hint: () => [note([0, -3.25], 'hᵏ goes with the k-th bracket')] },
    { test: (p, { B }) => p === adDepth(N3, B) - 1, hint: () => [note([0, -3.25], 'one more bracket is non-zero')] },
  ],
});

interface CeI { B: number[][]; r: number; c: number }
const conjEntry = ({ B, r, c }: CeI) => (h: number) => mul(mul(expm(scaleM(N3, -h)), B), expm(scaleM(N3, h)))[r]![c]!;
const CE_X = 2.4;
const ceTruth = (i: CeI) => xsOf(-2 * CE_X, 2 * CE_X, 25).map((X) => conjEntry(i)(X / CE_X));
const conjSketch = defineProbe<CeI, number[]>({
  id: 'linalg.conjugation-series/sketch-entry', concept: 'linalg.conjugation-series', pattern: 'sketch-curve', prompt: 'Sketch this entry as h changes.', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 300; t++) {
      const B = [[r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)]];
      const i = { B, r: r.int(0, 2), c: r.int(0, 2) }, ys = xsOf(-2, 2, 21).map(conjEntry(i));
      const span = Math.max(...ys) - Math.min(...ys);
      if (span > 1.5 && Math.max(...ys.map(Math.abs)) <= 4.4) return i;
    }
    return { B: [[0, 0, 0], [1, 0, 0], [0, 1, 0]], r: 0, c: 0 };
  },
  scene: (i) => scene2([-10.6, -4.9, 5.8, 4.9],
    seg([-2 * CE_X, 0], [2 * CE_X + 0.3, 0], 'fixed', 1.6), seg([0, -4.6], [0, 4.6], 'fixed', 1.6), txt([2 * CE_X + 0.6, -0.35], 'h', 15, 'fixed'),
    ...[-2, -1, 1, 2].flatMap((h): El2[] => [seg([h * CE_X, -0.1], [h * CE_X, 0.1], 'fixed', 1.5), txt([h * CE_X, -0.42], n(h), 12, 'fixed')]),
    ...yTicks([-4, -2, 2, 4], (y) => y),
    txt([-9.2, 3.9], 'A', 16), { k: 'matrix', at: [-9.9, 3.5], rows: N3, cell: 28 },
    txt([-9.2, 1.0], 'B', 16), { k: 'matrix', at: [-9.9, 0.6], rows: i.B, cell: 28, role: 'accent' },
    txt([-7.6, -2.4], `entry (${i.r + 1}, ${i.c + 1}) of`, 15), txt([-7.6, -3.2], 'e^{−hA} B e^{hA}', 16),
    pt([0, i.B[i.r]![i.c]!], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: -2 * CE_X, to: 2 * CE_X, samples: 25, yMin: -4.6, yMax: 4.6 }),
  truth: ceTruth,
  judge: sketchJudge(ceTruth, 0.45),
  reveal: (i) => [prm((s) => [s, conjEntry(i)(s / CE_X)], -2 * CE_X, 2 * CE_X, 'truth', 3)],
  hints: (i) => {
    const f = conjEntry(i), b0 = f(0), sl = -brk(N3, i.B)[i.r]![i.c]!;
    return [
      [ring([0, b0], 0.4), note([sl >= 0 ? -1.9 : 1.9, b0 + 0.75], 'h = 0: B', 14)],
      [seg([-1.2 * CE_X, b0 - 1.2 * sl], [1.2 * CE_X, b0 + 1.2 * sl], 'hint', 2.5, true), note([1.2 * CE_X + 1.1, b0 + 1.2 * sl], 'slope −[A,B]', 13)],
      [-1, 1].map((h) => mark([h * CE_X, f(h)])),
      [-2, 2].map((h) => mark([h * CE_X, f(h)])),
    ];
  },
  misconceptions: [
    { test: (p, i) => { const f = conjEntry(i), b0 = f(0), sl = -brk(N3, i.B)[i.r]![i.c]!; return Math.abs(brk(N3, brk(N3, i.B))[i.r]![i.c]!) > 0 && rms(p, xsOf(-2, 2, 25).map((h) => b0 + sl * h)) < 0.5; }, hint: () => [note([2.5, -4.3], 'an h² term bends it')] },
    { test: (p, i) => rms(p, xsOf(-2, 2, 25).map((h) => conjEntry(i)(-h))) < 0.45 && rms(p, ceTruth(i)) > 0.45, hint: () => [note([2.5, -4.3], 'e^{−hA} is on the left')] },
  ],
});

// ═════════════════════════ ode.optimal-control-problem ═════════════════════════
type UKind = 'flat' | 'ramp' | 'burst' | 'late' | 'tent' | 'wave';
const UF: Record<UKind, (D: number) => (t: number) => number> = {
  flat: (D) => () => D, ramp: (D) => (t) => 2 * D * t, burst: (D) => (t) => (t < 0.5 ? 2 * D : 0), late: (D) => (t) => (t < 0.5 ? 0 : 2 * D),
  tent: (D) => (t) => (t < 0.5 ? 4 * D * t : 4 * D * (1 - t)), wave: (D) => (t) => D * (1 + Math.sin(2 * PI * t)),
};
const uCost = (k: UKind, D: number) => simpson((t) => UF[k](D)(t) ** 2, 0, 1, 400);
interface CheapI { D: number; opts: UKind[]; answer: number }
const uCard = (k: UKind, D: number): Scene2 => {
  const f = UF[k](D), Y = 3.4 / (2 * D);
  return scene2([-0.5, -0.6, 5.5, 4.1], seg([0, 0], [5.1, 0], 'fixed', 1.2), seg([0, 0], [0, 3.8], 'fixed', 1.2),
    fillP(under((x) => Y * f(x / 5), 0, 5, 0, 60), 'accent', 0.45), prm((s) => [5 * s, Y * f(s)], 0, 1, 'given', 2.4), txt([-0.3, 3.8], 'u', 14, 'fixed'));
};
const cheapest = defineProbe<CheapI, number>({
  id: 'ode.optimal-control-problem/cheapest-input', concept: 'ode.optimal-control-problem', pattern: 'pick-picture', prompt: 'Which input costs the least?', difficulty: 2,
  generate: (r) => {
    const D = r.pick([1, 1.5, 2]);
    const { options, answer } = shuffled<UKind>(r, 'flat', r.shuffle(['ramp', 'burst', 'late', 'tent', 'wave'] as UKind[]).slice(0, 3));
    return { D, opts: options, answer };
  },
  scene: ({ D }) => scene2([-1, -2.2, 9, 2.8],
    seg([0, 0], [8, 0], 'fixed', 2), pt([0, 0], 'given', 8, 'x = 0'), pt([8, 0], 'accent', 8, `x = ${n(D)}`),
    arr([0.6, 0.6], [7.4, 0.6], 'fixed', 1.8),
    txt([1.6, 2.2], 'ẋ = u', 22), txt([4.6, 2.2], 'in 1 s', 18), txt([4, -1.2], 'cost = ∫₀¹ u² dt', 20)),
  widget: ({ D, opts }) => ({ k: 'choice', options: opts.map((k) => uCard(k, D)) }),
  truth: ({ answer }) => answer,
  reveal: ({ D }) => [truthText([4, -1.85], `flat: ${n(D * D)}`, 18)],
  hints: ({ D }) => [
    [note([4, 1.35], `every area = ${n(D)}`, 15)],
    [note([4, -1.85], 'squares punish peaks', 15)],
    [note([1.4, -0.55], `steady ${n(D)}: ${n(D)}²·1`, 14), note([6.6, -0.55], `burst ${n(2 * D)}: ${n(2 * D)}²·½`, 14)],
    [note([7.6, 2.2], 'spread it out', 14)],
  ],
  misconceptions: optMis<CheapI>(4, (i, k) => [note([4, -1.85], `that one costs ${n(uCost(i.opts[k]!, i.D))}`)]),
});

interface OcI { b: number; T: number; u: number; x0: number }
const OC_Y = 1.6;
const ocTruth = ({ u }: OcI) => xsOf(0, 10, 21).map(() => OC_Y * u);
const ocSketch = defineProbe<OcI, number[]>({
  id: 'ode.optimal-control-problem/sketch-input', concept: 'ode.optimal-control-problem', pattern: 'sketch-curve', prompt: 'Sketch the cheapest input u(t).', difficulty: 2,
  generate: (r) => ({ b: r.pick([1, 2]), T: r.pick([2, 4]), u: r.pick([1, 1.5, 2, -1, -1.5]), x0: r.pick([0, 1]) }),
  scene: (i) => {
    const xf = i.x0 + i.u * i.b * i.T, S = 10 / i.T;
    return scene2([-1.6, -4.3, 13.6, 4.5],
      ...tAxes(S, i.T, -3.6, 3.6, 't', 'u', xsOf(1, i.T, i.T)), ...yTicks([-2, -1, 1, 2], (y) => OC_Y * y),
      txt([11.8, 3.6], i.b === 1 ? 'ẋ = u' : `ẋ = ${i.b}u`, 20), txt([11.8, 2.7], `x: ${n(i.x0)} → ${n(xf)}`, 17), txt([11.8, 1.8], `in ${i.T} s`, 17),
      txt([11.8, -2.6], 'min ∫u² dt', 17));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 10, samples: 21, yMin: -3.6, yMax: 3.6 }),
  truth: ocTruth,
  judge: sketchJudge(ocTruth, 0.4),
  reveal: (i) => [seg([0, OC_Y * i.u], [10, OC_Y * i.u], 'truth', 3), truthText([5, OC_Y * i.u + (i.u > 0 ? 0.5 : -0.5)], `u = ${n(i.u)}`, 16)],
  hints: (i) => [
    [box([11.8, -2.6], 2.6, 0.75)],
    [note([5, i.u > 0 ? -1.2 : 1.2], 'peaks cost extra', 15)],
    [note([11.8, -1.3], `∫u dt = ${n(i.u * i.T)}`, 15)],
    [note([11.8, -0.4], `u·${i.T} = ${n(i.u * i.T)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.b !== 1 && rms(p, p.map(() => OC_Y * i.u * i.b)) < 0.4, hint: () => [note([5, -3.9], 'the gain b helps')] },
    { test: (p, i) => rms(p, p.map(() => -OC_Y * i.u)) < 0.5, hint: () => [note([5, -3.9], 'wrong direction')] },
    { test: (p, i) => rms(p, xsOf(0, 10, 21).map((X) => OC_Y * 2 * i.u * (X / 10))) < 0.5, hint: () => [note([5, -3.9], 'a flat input is cheaper')] },
  ],
});

// ═════════════════════════ ode.bang-bang ═════════════════════════
interface SwI { U: number; ts: number }
const swD = ({ U, ts }: SwI) => U * ts * ts;
const switchTime = defineProbe<SwI, number>({
  id: 'ode.bang-bang/switch-time', concept: 'ode.bang-bang', pattern: 'place-point', prompt: 'When should it switch to braking?', difficulty: 3,
  generate: (r) => ({ U: r.pick([1, 2]), ts: r.pick([1, 1.5, 2, 2.5]) }),
  scene: (i) => {
    const D = swD(i);
    return scene2([-1.2, -2.4, 6.9, 5.0],
      { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' }, txt([6.5, -0.45], 't', 15, 'fixed'),
      seg([0, 1], [6, 1], 'fixed', 1.2, true), seg([0, -1], [6, -1], 'fixed', 1.2, true),
      txt([-0.6, 1], `+${i.U}`, 14, 'fixed'), txt([-0.6, -1], `−${i.U}`, 14, 'fixed'), txt([-0.6, 0.35], 'u', 14, 'fixed'),
      seg([0, 3.4], [6, 3.4], 'given', 2.5), rect(-0.25, 3.5, 0.25, 3.8, 'given', true, 1.5), pt([6, 3.4], 'accent', 7),
      seg([6, 3.4], [6, 4.2], 'accent', 2), txt([6, 4.5], `x = ${n(D)}`, 15, 'accent'),
      txt([2.2, 4.5], `|u| ≤ ${i.U}, ẍ = u`, 17), txt([3, 2.6], 'rest → rest', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'numberline' }),
  truth: ({ ts }) => ts,
  live: (_i, p) => p <= 0 ? [] : [poly([[0, 1], [p, 1], [p, -1], [Math.min(6, 2 * p), -1]], 'pred', 2.2, true)],
  reveal: (i) => [poly([[0, 1], [i.ts, 1], [i.ts, -1], [2 * i.ts, -1]], 'truth', 3), truthPoint([i.ts, 0], `t = ${n(i.ts)}`)],
  hints: (i) => [
    [ring([6, 3.4], 0.4)],
    [note([3, 1.6], 'gas, then brake', 14)],
    [mark([3, 3.4], 'switch at halfway')],
    [note([3, -1.8], `½·${i.U}·t² = ${n(swD(i) / 2)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - 2 * i.ts) < 0.01, hint: () => [note([3, -1.8], 'that is the stop time')] },
    { test: (p, i) => Math.abs(p - swD(i) / i.U) < 0.01 && swD(i) / i.U !== i.ts, hint: () => [note([3, -1.8], 'x grows like t²')] },
    { test: (p, i) => Math.abs(p - Math.sqrt((2 * swD(i)) / i.U)) < 0.13, hint: () => [note([3, -1.8], 'switch at half the distance')] },
  ],
});

interface StI { U: number; ts: number; D: number }
const stopAt = ({ U, ts }: StI) => U * ts * ts;
const BB_Y = 2.9, BB_S = 1.15;
const whereStops = defineProbe<StI, number>({
  id: 'ode.bang-bang/where-stops', concept: 'ode.bang-bang', pattern: 'place-point', prompt: 'Where does the cart come to rest?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const U = r.pick([0.5, 1, 2]), ts = r.pick([1, 1.5, 2, 2.5, 3]), x = U * ts * ts;
      if (x >= 1.5 && x <= 9.5) { const D = Math.max(1, Math.min(9.5, x + r.pick([-2, -1.5, 1.5, 2]))); return { U, ts, D }; }
    }
    return { U: 1, ts: 2, D: 6 };
  },
  scene: (i) => scene2([-1.2, -1.8, 10.8, 5.7],
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' }, txt([10.4, -0.45], 'x', 15, 'fixed'),
    rect(-0.3, 0.12, 0.3, 0.5, 'given', true, 1.5), seg([i.D, 0], [i.D, 0.9], 'accent', 2), txt([i.D, 1.15], 'goal', 13, 'accent'),
    seg([0, BB_Y], [2 * i.ts * BB_S + 0.4, BB_Y], 'fixed', 1.2), txt([2 * i.ts * BB_S + 0.7, BB_Y - 0.3], 't', 13, 'fixed'),
    poly([[0, BB_Y + 0.6], [i.ts * BB_S, BB_Y + 0.6], [i.ts * BB_S, BB_Y - 0.6], [2 * i.ts * BB_S, BB_Y - 0.6]], 'accent', 2.5),
    txt([-0.6, BB_Y + 0.6], `+${n(i.U)}`, 13, 'accent'), txt([-0.6, BB_Y - 0.6], `−${n(i.U)}`, 13, 'accent'),
    seg([i.ts * BB_S, BB_Y - 0.1], [i.ts * BB_S, BB_Y + 0.1], 'fixed', 1.5), txt([i.ts * BB_S - 1.0, BB_Y - 0.6], `switch t = ${n(i.ts)}`, 13),
    txt([8.9, 4.4], 'u: gas, then brake', 15), txt([8.9, 3.7], 'start at rest', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 0, display: 'numberline' }),
  truth: stopAt,
  reveal: (i) => [truthPoint([stopAt(i), 0], n(stopAt(i)))],
  hints: (i) => {
    const vp = i.U * i.ts, VY = 1.2 / vp;
    return [
      [ring([i.ts * BB_S, BB_Y], 0.4)],
      [note([8.9, 2.0], 'brakes equally long', 14)],
      [poly([[0, BB_Y + 0.95], [i.ts * BB_S, BB_Y + 0.95 + vp * VY], [2 * i.ts * BB_S, BB_Y + 0.95]], 'hint', 2.5), note([i.ts * BB_S, BB_Y + 2.5], `v max ${n(vp)}`, 13)],
      [note([8.9, 1.3], `area = ½·${n(2 * i.ts)}·${n(vp)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - stopAt(i) / 2) < 0.13, hint: () => [note([5, -1.4], 'braking still moves it')] },
    { test: (p, i) => Math.abs(p - 2 * stopAt(i)) < 0.13, hint: () => [note([5, -1.4], 'triangle: half base × height')] },
    { test: (p, i) => Math.abs(p - i.D) < 0.13, hint: () => [note([5, -1.4], 'the plan ignores the goal')] },
  ],
});

// ═════════════════════════ ode.costate-conditions ═════════════════════════
interface CsI { cs: 0 | 1 | 2 | 3; c: number; opts: number[]; answer: number }
const CS_CARD: ((t: number) => number)[] = [() => 0.4, (t) => 1.4 - 2.6 * t, (t) => 1.6 * Math.exp(-2.2 * t) - 0.5, (t) => 1.2 * Math.cos(2 * PI * t)];
const CS_NAME = ['constant', 'linear', 'exponential', 'oscillating'];
const csCard = (j: number): Scene2 => scene2([-0.5, -1.9, 5.5, 2.1], seg([0, 0], [5.2, 0], 'fixed', 1.2), seg([0, -1.6], [0, 1.7], 'fixed', 1.2),
  prm((s) => [5 * s, CS_CARD[j]!(s)], 0, 1, 'accent', 2.6), txt([-0.25, 1.75], 'p', 14, 'fixed'), txt([2.6, -1.6], CS_NAME[j]!, 14, 'fixed'));
const csText = ({ cs, c }: CsI) => [
  ['ẋ = u', 'L = ½u²'], ['ẋ = u', `L = ½u² + ${kS(c)}x`], [`ẋ = ${kS(c)}x + u`, 'L = ½u²'], ['ẋ = u', 'L = ½u² − ½x²'],
][cs]!;
const costateShape = defineProbe<CsI, number>({
  id: 'ode.costate-conditions/costate-shape', concept: 'ode.costate-conditions', pattern: 'pick-picture', prompt: 'What shape is the costate p(t)?', difficulty: 4,
  generate: (r) => { const cs = r.pick([0, 1, 2, 3] as const), opts = r.shuffle([0, 1, 2, 3]); return { cs, c: r.pick([1, 2]), opts, answer: opts.indexOf(cs) }; },
  scene: (i) => { const [f, L] = csText(i); return scene2([-4, -2.4, 4, 2.6], txt([-1.6, 1.6], f!, 24), txt([1.8, 1.6], L!, 24), txt([0, 0.2], 'H = L + p·f', 22, 'accent'), txt([0, -1.2], 'p(t) = ?', 20)); },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(csCard) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText([0, -2.0], CS_NAME[i.cs]!, 20)],
  hints: (i) => [
    [box([0, 0.2], 3.6, 0.8)],
    [note([0, -0.55], 'ṗ = −∂H/∂x', 17)],
    [note([0, 2.3], ['∂H/∂x = 0', `∂H/∂x = ${kS(i.c) || '1'}`, `∂H/∂x = ${kS(i.c)}p`, '∂H/∂x = −x'][i.cs]!, 16)],
    [note([0, -2.0], ['ṗ = 0', `ṗ = −${kS(i.c) || '1'}`, `ṗ = −${kS(i.c)}p`, 'ṗ = x, ẋ = −p'][i.cs]!, 16)],
  ],
  misconceptions: optMis<CsI>(4, (_i, j) => [note([0, -2.0], ['then ṗ would be 0', 'then ṗ would be constant', 'then ṗ ∝ p', 'then p̈ ∝ −p'][_i.opts[j]!]!)]),
});

interface UpI { r: number; b: number; p0: number; s: number }
const UP_S = 2.5;
const upTruth = ({ r, b, p0, s }: UpI) => xsOf(0, 10, 21).map((X) => (-b * (p0 + (s * X) / UP_S)) / r);
const hStr = ({ r, b }: UpI) => `H = ${r === 1 ? '½u²' : 'u²'} ${b < 0 ? '−' : '+'} ${Math.abs(b) === 1 ? '' : Math.abs(b)}pu`;
const uFromP = defineProbe<UpI, number[]>({
  id: 'ode.costate-conditions/sketch-u-from-p', concept: 'ode.costate-conditions', pattern: 'sketch-curve', prompt: 'Sketch the best u(t) from p(t).', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const i = { r: r.pick([1, 2]), b: r.pick([1, 2, -1]), p0: r.int(-2, 2), s: r.pick([-1, -0.5, 0.5, 1]) };
      const u = upTruth(i), p = xsOf(0, 4, 5).map((tt) => i.p0 + i.s * tt);
      if (Math.max(...u.map(Math.abs)) <= 3.8 && Math.max(...p.map(Math.abs)) <= 4 && Math.max(...u) - Math.min(...u) > 0.9) return i;
    }
    return { r: 1, b: 1, p0: 2, s: -1 };
  },
  scene: (i) => scene2([-1.6, -4.7, 13.4, 5.4],
    ...tAxes(UP_S, 4, -4.3, 4.3, 't', '', [1, 2, 3, 4]), ...yTicks([-4, -2, 2, 4], (y) => y),
    prm((s) => [10 * s, i.p0 + i.s * 4 * s], 0, 1, 'accent', 2.6), txt([10.9, i.p0 + i.s * 4], 'p(t)', 15, 'accent'),
    txt([5, 4.4], hStr(i), 20)),
  widget: () => ({ k: 'sketch', from: 0, to: 10, samples: 21, yMin: -4.3, yMax: 4.3 }),
  truth: upTruth,
  judge: sketchJudge(upTruth, 0.4),
  reveal: (i) => [prm((s) => [10 * s, (-i.b * (i.p0 + i.s * 4 * s)) / i.r], 0, 1, 'truth', 3)],
  hints: (i) => [
    [box([5, 4.4], 4.6, 0.8)],
    [note([11.8, 3.4], '∂H/∂u = 0', 15)],
    [note([11.8, 2.6], `${i.r === 1 ? '' : '2'}u ${i.b < 0 ? '−' : '+'} ${Math.abs(i.b) === 1 ? '' : Math.abs(i.b)}p = 0`, 15)],
    [mark([0, (-i.b * i.p0) / i.r], 'u(0)')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, upTruth(i).map((y) => -y)) < 0.45, hint: () => [note([5, -4.3], 'mind the minus sign')] },
    { test: (p, i) => (i.b !== 1 || i.r !== 1) && rms(p, xsOf(0, 10, 21).map((X) => -(i.p0 + (i.s * X) / UP_S))) < 0.45, hint: () => [note([5, -4.3], 'scale by b and r')] },
  ],
});

// ═════════════════════════ ode.hamilton-equations ═════════════════════════
interface HqI { a: number; q0: number; p0: number }
const hqQ = ({ a, q0, p0 }: HqI) => (t: number) => q0 - p0 * t + 0.5 * a * t * t;
const HQ_S = 5;
const hqTruth = (i: HqI) => xsOf(0, 10, 21).map((X) => hqQ(i)(X / HQ_S));
const hamSketch = defineProbe<HqI, number[]>({
  id: 'ode.hamilton-equations/sketch-q', concept: 'ode.hamilton-equations', pattern: 'sketch-curve', prompt: 'Sketch q(t) from the start.', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const i = { a: r.pick([0, 1, -1, 2, -2]), q0: r.int(-1, 1), p0: r.pick([-2, -1, 1, 2]) };
      const ys = xsOf(0, 2, 21).map(hqQ(i));
      if (Math.max(...ys.map(Math.abs)) <= 4.2) return i;
    }
    return { a: 0, q0: 0, p0: 1 };
  },
  scene: (i) => scene2([-1.6, -4.9, 14.2, 5.0],
    ...tAxes(HQ_S, 2, -4.4, 4.4, 't', 'q', [1, 2]), ...yTicks([-4, -2, 2, 4], (y) => y),
    pt([0, i.q0], 'accent', 8),
    txt([12.2, 3.6], i.a === 0 ? 'H* = −½p²' : `H* = −½p² ${i.a < 0 ? '−' : '+'} ${kS(Math.abs(i.a))}q`, 19),
    txt([12.2, 2.6], `q(0) = ${n(i.q0)}`, 16), txt([12.2, 1.8], `p(0) = ${n(i.p0)}`, 16)),
  widget: () => ({ k: 'sketch', from: 0, to: 10, samples: 21, yMin: -4.4, yMax: 4.4 }),
  truth: hqTruth,
  judge: sketchJudge(hqTruth, 0.45),
  reveal: (i) => [prm((s) => [10 * s, hqQ(i)(2 * s)], 0, 1, 'truth', 3)],
  hints: (i) => [
    [box([12.2, 3.6], 3.4, 0.8)],
    [note([12.2, -0.4], 'q̇ = ∂H*/∂p = −p', 14)],
    [seg([0, i.q0], [2.5, i.q0 - (i.p0 * 2.5) / HQ_S], 'hint', 3, true), note([2.8, i.q0 - (i.p0 * 2.5) / HQ_S + 0.5], `slope ${n(-i.p0)}`, 13)],
    [prm((s) => [10 * s, i.p0 - i.a * 2 * s], 0, 1, 'hint', 2, true), note([10.6, i.p0 - 2 * i.a], 'p(t)', 13), note([12.2, -1.2], 'ṗ = −∂H*/∂q', 14)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, 10, 21).map((X) => i.q0 + i.p0 * (X / HQ_S) - 0.5 * i.a * (X / HQ_S) ** 2)) < 0.5, hint: () => [note([5, -4.4], 'here q̇ = −p')] },
    { test: (p, i) => i.a !== 0 && rms(p, xsOf(0, 10, 21).map((X) => i.q0 - i.p0 * (X / HQ_S))) < 0.5, hint: () => [note([5, -4.4], 'p drifts: ṗ = −∂H*/∂q')] },
  ],
});

interface ShI { c: number; q0: number; qf: number }
const shootP = ({ c, q0, qf }: ShI) => (q0 - qf) / c;
const shootP0 = defineProbe<ShI, number>({
  id: 'ode.hamilton-equations/shoot-p0', concept: 'ode.hamilton-equations', pattern: 'set-value', prompt: 'Which p(0) reaches the goal at t = 1?', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const c = r.pick([1, 2]), q0 = r.int(-3, 3), qf = r.int(-3, 3), p = (q0 - qf) / c;
      if (p !== 0 && Math.abs(p) <= 3) return { c, q0, qf };
    }
    return { c: 1, q0: -2, qf: 1 };
  },
  scene: (i) => scene2([-4.8, -3.9, 7.8, 4.3],
    seg([-4.2, 0], [4.2, 0], 'fixed', 1.4), seg([0, -3.4], [0, 3.4], 'fixed', 1.4), txt([4.35, -0.35], 'q', 15, 'fixed'), txt([0.3, 3.55], 'p', 15, 'fixed'),
    ...[-3, -2, -1, 1, 2, 3].flatMap((k): El2[] => [txt([k, -0.35], n(k), 12, 'fixed'), txt([-4.45, k], n(k), 12, 'fixed')]),
    { k: 'field', f: ([, p]) => [-i.c * p, 0], step: 1, scale: 0.15, role: 'fixed', region: [-3, -3, 4, 3] },
    seg([i.q0, -3.4], [i.q0, 3.4], 'given', 2, true), txt([i.q0, 3.75], 'start', 14),
    seg([i.qf, -3.4], [i.qf, 3.4], 'accent', 2.5), txt([i.qf, -3.65], 'goal at t = 1', 14, 'accent'),
    txt([6.2, 2.6], i.c === 1 ? 'H* = −½p²' : 'H* = −p²', 20)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: shootP,
  live: (i, p) => [pt([i.q0, p], 'pred', 7)],
  reveal: (i) => [arr([i.q0, shootP(i)], [i.qf, shootP(i)], 'truth', 3.5), truthPoint([i.q0, shootP(i)], `p(0) = ${n(shootP(i))}`)],
  hints: (i) => [
    [seg([i.qf, -3.4], [i.qf, 3.4], 'hint', 5)],
    [note([6.2, 1.6], 'ṗ = 0: p stays', 15)],
    [note([6.2, 0.7], i.c === 1 ? 'q̇ = −p' : 'q̇ = −2p', 16)],
    [arr([i.q0, -2.4], [i.qf, -2.4], 'hint', 2.5, `Δq = ${n(i.qf - i.q0)}`)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p + shootP(i)) < 0.01, hint: () => [note([6.2, -0.4], 'p > 0 moves q left')] },
    { test: (p, i) => i.c !== 1 && Math.abs(p - (i.q0 - i.qf)) < 0.01, hint: () => [note([6.2, -0.4], 'speed is 2|p|')] },
  ],
});

// ═════════════════════════ ode.skew-flow-preserves-norm ═════════════════════════
interface TipI { r0: number; th0: number; w: number[] }
const tipEnd = ({ r0, th0, w }: TipI): V2 => { const a = (th0 + w.reduce((s, x) => s + x, 0)) * DEG; return [r0 * Math.cos(a), r0 * Math.sin(a)]; };
const skewTip = defineProbe<TipI, V2>({
  id: 'ode.skew-flow-preserves-norm/tip-lands', concept: 'ode.skew-flow-preserves-norm', pattern: 'place-point', prompt: 'Where is the arrow tip after 3 s?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const w = [r.pick([-60, -30, 30, 60, 90]), r.pick([-60, -30, 30, 60, 90]), r.pick([-60, -30, 0, 30, 60])], S = w[0]! + w[1]! + w[2]!;
      if (S !== 0 && Math.abs(S) <= 180) return { r0: r.pick([2, 2.5, 3]), th0: r.pick([0, 30, 60, 90, 120, 180, 210, 270, 300]), w };
    }
    return { r0: 2, th0: 0, w: [30, 60, 0] };
  },
  scene: (i) => {
    const u0: V2 = [i.r0 * Math.cos(i.th0 * DEG), i.r0 * Math.sin(i.th0 * DEG)];
    return scene2([-4, -3.9, 9.6, 3.9],
      { k: 'grid', step: 1, role: 'fixed' },
      arr([0, 0], u0, 'given', 3, 'u(0)'),
      rect(4.6, -2.6, 9.2, 2.6, 'fixed', false, 1), seg([5.0, 0], [8.9, 0], 'fixed', 1.4),
      ...i.w.map((x, k): El2 => ({ k: 'bar', x: 5.6 + 1.2 * k, h: x / 50, w: 0.9, role: 'accent', label: `${x}°` })),
      ...[0, 1, 2, 3].map((k): El2 => txt([5.0 + 1.2 * k, -0.35], String(k), 12, 'fixed')),
      txt([6.9, 2.25], 'ω(t) in °/s', 14, 'accent'), txt([6.9, -2.25], 'u̇ = ω(t) J u', 15));
  },
  widget: (i) => ({ k: 'point', start: [i.r0 * Math.cos(i.th0 * DEG), i.r0 * Math.sin(i.th0 * DEG)], snap: 0.1 }),
  truth: tipEnd,
  tolerance: 0.3,
  live: (_i, p) => [arr([0, 0], p, 'pred', 2.2)],
  reveal: (i) => [arr([0, 0], tipEnd(i), 'truth', 3.2, 'u(3)')],
  hints: (i) => {
    const S = i.w[0]! + i.w[1]! + i.w[2]!, a0 = i.th0 * DEG, a1 = a0 + i.w[0]! * DEG;
    return [
      [ring([i.r0 * Math.cos(a0), i.r0 * Math.sin(a0)], 0.35)],
      [{ k: 'arc', c: [0, 0], r: i.r0 + 0.45, a0, a1: a0 + Math.sign(S) * 0.6, role: 'hint' }, note([0, -3.5], S > 0 ? 'net turn ↺' : 'net turn ↻', 15)],
      [{ k: 'circle', c: [0, 0], r: i.r0, role: 'hint', dash: true, width: 2 }, note([-2.6, 3.5], `length stays ${n(i.r0)}`, 14)],
      [{ k: 'arc', c: [0, 0], r: i.r0, a0, a1, role: 'hint' }, mark([i.r0 * Math.cos(a1), i.r0 * Math.sin(a1)], 't = 1')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(Math.hypot(p[0], p[1]) - i.r0) > 0.5, hint: () => [note([0, -3.5], 'the length never changes')] },
    { test: (p, i) => { const a = (i.th0 - (i.w[0]! + i.w[1]! + i.w[2]!)) * DEG; return Math.hypot(p[0] - i.r0 * Math.cos(a), p[1] - i.r0 * Math.sin(a)) < 0.3; }, hint: () => [note([0, -3.5], 'ω > 0 turns ↺')] },
  ],
});

interface NormI { u0: number[]; ph: number }
const QUADS = [[1, 2, 2], [2, 1, 2], [2, 2, 1], [0, 3, 4], [3, 0, 4], [4, 4, 2], [2, 4, 4], [2, 3, 6], [3, 6, 2]];
const omegaAt = (ph: number, t: number): number[][] => {
  const a = 1.2 * Math.sin(t + ph) + 0.5, b = 0.9 * Math.cos(1.7 * t + 2 * ph), c = 0.7 * Math.sin(2.3 * t + 1 - ph);
  return [[0, -a, b], [a, 0, -c], [-b, c, 0]];
};
const skewPath = ({ u0, ph }: NormI): number[][] => {
  const out = [u0]; let x = [...u0];
  for (let k = 0; k < 125; k++) { x = rk4((t, y) => mulV(omegaAt(ph, t), y), k * 0.04, x, 0.04); out.push(x); }
  return out;
};
const NM_Y = 0.55, NM_S = 2;
const normLater = defineProbe<NormI, number>({
  id: 'ode.skew-flow-preserves-norm/norm-later', concept: 'ode.skew-flow-preserves-norm', pattern: 'set-value', prompt: 'How long is u at t = 5?', difficulty: 3,
  generate: (r) => ({ u0: r.pick(QUADS).map((x) => x * r.sign()), ph: r.pick([0, 0.7, 1.4, 2.1, 2.8]) }),
  scene: (i) => {
    const path = skewPath(i), roles: Role[] = ['x', 'y', 'z'];
    return scene2([-1.6, -4.6, 17.4, 4.8],
      ...tAxes(NM_S, 5, -4.2, 4.2, 't', '', [1, 2, 3, 4, 5]), ...yTicks([-6, -3, 3, 6], (y) => NM_Y * y),
      ...[0, 1, 2].map((c): El2 => poly(path.map((x, k): V2 => [NM_S * k * 0.04, NM_Y * x[c]!]), roles[c]!, 2.4)),
      ...[0, 1, 2].map((c): El2 => txt([-0.9, NM_Y * i.u0[c]! + (c - 1) * 0.0], `u_${c + 1}`, 13, roles[c]!)),
      txt([14, 3.9], 'u̇ = Ω(t) u', 18), { k: 'matrix', at: [12.2, 3.3], rows: [['0', '−a', 'b'], ['a', '0', '−c'], ['−b', 'c', '0']], cell: 30 },
      txt([14, 0.4], 'a, b, c wiggle', 14, 'fixed'),
      txt([14, -1.0], 'u(0)', 16), { k: 'matrix', at: [13.4, -1.4], rows: i.u0.map((x) => [x]), cell: 28 },
      txt([14, -4.1], '‖u(5)‖ = ?', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ u0 }) => norm(u0),
  reveal: ({ u0 }) => [truthText([5, 4.4], `‖u(t)‖ = ${n(norm(u0))} always`, 18)],
  hints: ({ u0 }) => [
    [box([14, 2.6], 3.8, 1.9), note([16.6, 2.6], 'Ωᵀ = −Ω', 14)],
    [note([5, 4.4], 'd‖u‖²/dt = 2uᵀΩu', 16)],
    [note([14, -3.45], 'uᵀΩu = 0', 15)],
    [note([5, -4.4], `‖u(0)‖² = ${u0.map((x) => x * x).join(' + ')}`, 15)],
  ],
  misconceptions: [
    { test: (p, { u0 }) => Math.abs(p - u0.reduce((s, x) => s + Math.abs(x), 0)) < 0.01, hint: () => [note([5, -4.4], 'length, not the sum')] },
    { test: (p, { u0 }) => Math.abs(p - norm(u0)) >= 0.5, hint: () => [note([5, -4.4], 'Ω only turns u')] },
  ],
});

// ═════════════════════════ ode.first-integral ═════════════════════════
interface SpI { kind: 'spring' | 'pend'; k: number; x0: number; x1: number }
const spF = ({ kind, k }: SpI) => (x: number) => (kind === 'spring' ? -k * x : -Math.sin(x));
const spArea = (i: SpI) => simpson(spF(i), i.x0, i.x1, 200); // ∫ from x0 to x1 of f dx (> 0 here)
const spTruth = (i: SpI) => Number(Math.sqrt(2 * spArea(i)).toFixed(4));
const SP_X = 3;
const speedAt = defineProbe<SpI, number>({
  id: 'ode.first-integral/speed-at', concept: 'ode.first-integral', pattern: 'set-value', prompt: 'How fast is it moving at the mark?', difficulty: 3,
  generate: (r) => r.pick<SpI>([
    { kind: 'spring', k: 1, x0: 2, x1: 0 }, { kind: 'spring', k: 1, x0: 2.5, x1: 0 }, { kind: 'spring', k: 4, x0: 1, x1: 0 }, { kind: 'spring', k: 4, x0: 1.5, x1: 0 },
    { kind: 'spring', k: 1, x0: 2.5, x1: 1.5 }, { kind: 'spring', k: 4, x0: 1.25, x1: 0.75 },
    { kind: 'pend', k: 1, x0: PI / 3, x1: 0 }, { kind: 'pend', k: 1, x0: PI / 2, x1: 0 }, { kind: 'pend', k: 1, x0: (2 * PI) / 3, x1: 0 },
  ]),
  scene: (i) => {
    const f = spF(i), fm = Math.max(...xsOf(0, i.x0 + 0.4, 30).map((x) => Math.abs(f(x)))), Y = 3.2 / fm;
    return scene2([-1.4, -4.4, 10.4, 2.8],
      seg([-0.6, 0], [SP_X * (i.x0 + 0.6), 0], 'fixed', 1.6), seg([0, -3.8], [0, 1.4], 'fixed', 1.6), txt([SP_X * (i.x0 + 0.6) + 0.3, -0.35], 'x', 15, 'fixed'), txt([0.4, 1.5], 'f(x)', 14, 'fixed'),
      ...yTicks([-fm / 2, -fm], (y) => Y * y, 0, (y) => n(Number(y.toFixed(1)))),
      fillP(under((X) => Y * f(X / SP_X), SP_X * i.x1, SP_X * i.x0, 0, 60), 'accent', 0.45),
      prm((s) => [s, Y * f(s / SP_X)], -0.3, SP_X * (i.x0 + 0.5), 'given', 2.6),
      pt([SP_X * i.x0, 0], 'given', 8), txt([SP_X * i.x0, 0.6], `start ${n(Number(i.x0.toFixed(2)))}`, 13),
      pt([SP_X * i.x1, 0], 'accent', 8), txt([SP_X * i.x1 + (i.x1 === 0 ? 0.6 : 0), 0.6], 'mark', 13, 'accent'),
      txt([6.5, 2.2], i.kind === 'spring' ? `ẍ = −${kS(i.k)}x` : 'ẍ = −sin x', 22), txt([6.5, 1.3], 'from rest', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 3.2, step: 0.05, start: 0, display: 'slider' }),
  truth: spTruth,
  tolerance: 0.06,
  reveal: (i) => [truthText([6.5, -3.9], `ẋ = √(2·${n(spArea(i))}) = ${n(spTruth(i))}`, 18)],
  hints: (i) => [
    [ring([SP_X * (i.x0 + i.x1) / 2, -0.8], 0.8)],
    [note([6.5, -3.0], 'ẋ² = 2 ∫ f dx', 16)],
    [note([6.5, -3.9], i.kind === 'spring' ? `trapezoid ${n(i.x0 - i.x1)} wide` : 'area = cos m − cos s', 15)],
    [note([2.5, -3.9], `shaded area = ${n(spArea(i))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - Math.sqrt(spArea(i))) < 0.06, hint: () => [note([6.5, -2.2], 'twice the area')] },
    { test: (p, i) => Math.abs(p - 2 * spArea(i)) < 0.06 && Math.abs(2 * spArea(i) - spTruth(i)) > 0.1, hint: () => [note([6.5, -2.2], 'that is ẋ²: take the root')] },
    { test: (p, i) => Math.abs(p - spArea(i)) < 0.06 && Math.abs(spArea(i) - spTruth(i)) > 0.1, hint: () => [note([6.5, -2.2], 'area = ẋ²/2')] },
  ],
});

interface V2I { c: number; v0: number }
const V2_X = 2, V2_Y = 0.6;
const v2Of = ({ c, v0 }: V2I) => (x: number) => v0 * v0 + 2 * c * (1 - Math.cos(x));
const v2Truth = (i: V2I) => xsOf(-PI * V2_X, PI * V2_X, 25).map((X) => V2_Y * v2Of(i)(X / V2_X));
const sketchV2 = defineProbe<V2I, number[]>({
  id: 'ode.first-integral/sketch-speed-squared', concept: 'ode.first-integral', pattern: 'sketch-curve', prompt: 'Sketch ẋ² against x.', difficulty: 3,
  generate: (r) => ({ c: r.pick([1, -1, 0.5, -0.5]), v0: r.pick([1.5, 2, 2.5]) }),
  scene: (i) => scene2([-7.6, -2.8, 8.2, 7.4],
    seg([-PI * V2_X - 0.3, 0], [PI * V2_X + 0.4, 0], 'fixed', 1.6), seg([0, -2.3], [0, 6.9], 'fixed', 1.6),
    txt([PI * V2_X + 0.7, -0.35], 'x', 15, 'fixed'), txt([0.5, 7.0], 'ẋ²', 15, 'fixed'),
    ...[-PI, -PI / 2, PI / 2, PI].flatMap((x): El2[] => [seg([x * V2_X, -0.1], [x * V2_X, 0.1], 'fixed', 1.5), txt([x * V2_X, -0.42], ['−π', '−π/2', 'π/2', 'π'][[-PI, -PI / 2, PI / 2, PI].indexOf(x)]!, 12, 'fixed')]),
    ...yTicks([2, 4, 6, 8, 10], (y) => V2_Y * y),
    prm((s) => [s, 0.8 * i.c * Math.sin(s / V2_X)], -PI * V2_X, PI * V2_X, 'accent', 1.6, true), txt([PI * V2_X * 0.5, 0.8 * i.c + (i.c > 0 ? 0.35 : -0.35)], 'f(x)', 13, 'accent'),
    pt([0, V2_Y * i.v0 * i.v0], 'accent', 8),
    txt([-4.0, 6.6], `ẍ = ${i.c < 0 ? '−' : ''}${Math.abs(i.c) === 1 ? '' : n(Math.abs(i.c)) + ' '}sin x`, 20), txt([-4.0, 5.7], `ẋ = ${n(i.v0)} at x = 0`, 15)),
  widget: () => ({ k: 'sketch', from: -PI * V2_X, to: PI * V2_X, samples: 25, yMin: -2.3, yMax: 6.9 }),
  truth: v2Truth,
  judge: sketchJudge(v2Truth, 0.45),
  reveal: (i) => [prm((s) => [s, V2_Y * v2Of(i)(s / V2_X)], -PI * V2_X, PI * V2_X, 'truth', 3)],
  hints: (i) => [
    [ring([0, V2_Y * i.v0 * i.v0], 0.4)],
    [nudge([1.2, V2_Y * i.v0 * i.v0], [2.6, V2_Y * i.v0 * i.v0 + (i.c > 0 ? 1 : -1)], i.c > 0 ? 'speeds up' : 'slows down')],
    [-PI, PI].map((x) => mark([x * V2_X, V2_Y * v2Of(i)(x)])),
    [-PI / 2, PI / 2].map((x) => mark([x * V2_X, V2_Y * v2Of(i)(x)])).concat([note([4.5, 6.6], 'ẋ² = v₀² + 2∫f dx', 14)]),
  ],
  misconceptions: [
    { test: (p, i) => rms(p, v2Truth({ c: -i.c, v0: i.v0 })) < 0.5, hint: () => [note([-4.0, 4.9], 'f > 0 adds speed')] },
    { test: (p, i) => rms(p, p.map(() => V2_Y * i.v0 * i.v0)) < 0.45, hint: () => [note([-4.0, 4.9], 'the force does work')] },
  ],
});

// ═════════════════════════ ode.elliptic-integral ═════════════════════════
const agm = (a: number, b: number) => { for (let k = 0; k < 30; k++) { const m = (a + b) / 2, g = Math.sqrt(a * b); a = m; b = g; } return a; };
const ellK = (k: number) => PI / (2 * agm(1, Math.sqrt(1 - k * k)));
type Sys = 'pend' | 'lin' | 'hard';
const periodRatio = (s: Sys, A: number) => s === 'lin' ? 1 : s === 'pend' ? (2 * ellK(Math.sin(A / 2))) / PI
  : (2 / PI) * simpson((sg) => 1 / Math.sqrt(1 + (A * A * (1 + Math.sin(sg) ** 2)) / 2), 0, PI / 2, 40);
const SHAPE: Record<string, (A: number) => number> = {
  rise: (A) => Math.min(3.2, periodRatio('pend', A)), flat: () => 1, fall: (A) => periodRatio('hard', A), hump: (A) => 1 + 0.7 * Math.sin((PI * A) / 3),
};
const SYS_SHAPE: Record<Sys, string> = { pend: 'rise', lin: 'flat', hard: 'fall' };
const SYS_F: Record<Sys, (x: number) => number> = { pend: (x) => -Math.sin(x), lin: (x) => -x, hard: (x) => -x - x ** 3 };
const SYS_T: Record<Sys, string> = { pend: 'ẍ = −sin x', lin: 'ẍ = −x', hard: 'ẍ = −x − x³' };
interface PtI { sys: Sys; opts: string[]; answer: number }
const shapeCard = (k: string): Scene2 => scene2([-0.5, -0.5, 3.4, 3.5], seg([0, 0], [3.2, 0], 'fixed', 1.2), seg([0, 0], [0, 3.3], 'fixed', 1.2),
  seg([0, 1], [3.1, 1], 'fixed', 1, true), prm((s) => [3 * s, SHAPE[k]!(Math.max(0.02, 3 * s))], 0, 0.995, 'accent', 2.6),
  txt([-0.25, 3.25], 'T', 13, 'fixed'), txt([2.6, -0.3], 'swing', 12, 'fixed'));
const periodTrend = defineProbe<PtI, number>({
  id: 'ode.elliptic-integral/period-trend', concept: 'ode.elliptic-integral', pattern: 'pick-picture', prompt: 'How does the period change with swing size?', difficulty: 3,
  generate: (r) => { const sys = r.pick(['pend', 'pend', 'lin', 'hard'] as const), opts = r.shuffle(['rise', 'flat', 'fall', 'hump']); return { sys, opts, answer: opts.indexOf(SYS_SHAPE[sys]) }; },
  scene: ({ sys }) => scene2([-3.8, -3.2, 3.8, 3.4],
    seg([-3.3, 0], [3.3, 0], 'fixed', 1.4), seg([0, -2.9], [0, 2.9], 'fixed', 1.4), txt([3.5, -0.3], 'x', 14, 'fixed'), txt([0.35, 3.0], 'force', 13, 'fixed'),
    { k: 'curve', f: (x) => Math.max(-2.9, Math.min(2.9, SYS_F[sys](x))), from: sys === 'hard' ? -1.35 : -2.9, to: sys === 'hard' ? 1.35 : 2.9, role: 'given', width: 2.8 },
    txt([2.0, 2.6], SYS_T[sys], 20)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(shapeCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ sys }) => [truthText([2.0, 1.2], sys === 'pend' ? 'T grows' : sys === 'lin' ? 'T fixed' : 'T shrinks', 18)],
  hints: ({ sys }) => [
    [box([1.8, -1.6], 2.6, 2.0)],
    [{ k: 'curve', f: (x) => -x, from: -2.9, to: 2.9, role: 'hint', width: 2, dash: true }, note([2.6, -2.9], 'spring −x', 13)],
    [note([2.0, 1.9], sys === 'pend' ? 'weaker far out' : sys === 'hard' ? 'stronger far out' : 'same pull', 14)],
    [note([-2.0, -2.6], 'weak pull → slow', 14)],
  ],
  misconceptions: optMis<PtI>(4, (i) => [note([-2.0, -1.9], i.sys === 'lin' ? 'linear: same period' : i.sys === 'pend' ? 'sin x < x: weaker' : 'x + x³ > x: stronger')]),
});

const KS_X = 4, KS_Y = 1.6;
const kG = (k: number) => (s: number) => 1 / Math.sqrt(1 - k * k * Math.sin(s) ** 2);
const ellArea = defineProbe<{ k: number }, number>({
  id: 'ode.elliptic-integral/area-under', concept: 'ode.elliptic-integral', pattern: 'set-value', prompt: 'How big is the shaded area?', difficulty: 3,
  generate: (r) => ({ k: r.pick([0, 0.5, 0.7, 0.9]) }),
  scene: ({ k }) => scene2([-1.6, -1.0, 9.8, 5.2],
    seg([0, 0], [KS_X * PI / 2 + 0.6, 0], 'fixed', 1.6), seg([0, 0], [0, 4.2], 'fixed', 1.6), txt([KS_X * PI / 2 + 0.9, -0.3], 'σ', 15, 'fixed'),
    ...[[PI / 4, 'π/4'], [PI / 2, 'π/2']].flatMap(([x, l]): El2[] => [seg([KS_X * (x as number), -0.1], [KS_X * (x as number), 0.1], 'fixed', 1.5), txt([KS_X * (x as number), -0.42], l as string, 13, 'fixed')]),
    ...yTicks([1, 2], (y) => KS_Y * y),
    seg([0, KS_Y], [KS_X * PI / 2, KS_Y], 'fixed', 1, true),
    fillP(under((X) => KS_Y * kG(k)(X / KS_X), 0, KS_X * PI / 2, 0, 50), 'accent', 0.45),
    prm((s) => [s, KS_Y * kG(k)(s / KS_X)], 0, KS_X * PI / 2, 'given', 2.6),
    txt([4.2, 4.5], '∫₀^{π/2} dσ / √(1 − k² sin²σ)', 18), txt([8.4, 3.4], `k = ${n(k)}`, 18, 'accent')),
  widget: () => ({ k: 'value', min: 1, max: 3, step: 0.05, start: 3, display: 'slider' }),
  truth: ({ k }) => Number(ellK(k).toFixed(4)),
  tolerance: 0.07,
  live: (_i, p) => [poly([[0, 0], [0, (KS_Y * p) / (PI / 2)], [KS_X * PI / 2, (KS_Y * p) / (PI / 2)], [KS_X * PI / 2, 0]], 'pred', 2, true), txt([KS_X * PI / 2 + 2.3, (KS_Y * p) / (PI / 2)], 'same area?', 12, 'pred')],
  reveal: ({ k }) => [truthText([8.4, 2.5], `= ${n(ellK(k))}`, 20)],
  hints: ({ k }) => {
    const gm = kG(k)(PI / 2);
    return [
      [box([4.2, 4.5], 6.0, 0.75)],
      [note([3.1, 0.55], 'width π/2 ≈ 1.57', 14)],
      [seg([0, KS_Y * gm], [KS_X * PI / 2, KS_Y * gm], 'hint', 2, true), note([KS_X * PI / 2 + 1.0, KS_Y * gm + 0.3], `≤ ${n((PI / 2) * gm)}`, 13), note([KS_X * PI / 2 + 1.0, KS_Y - 0.3], '≥ 1.57', 13)],
      [mark([KS_X * PI / 4, KS_Y * kG(k)(PI / 4)], `${n(kG(k)(PI / 4))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => k > 0 && Math.abs(p - PI / 2) < 0.06, hint: () => [note([3.1, 3.6], 'the curve rises above 1')] },
    { test: (p, { k }) => k > 0 && Math.abs(p - (PI / 2) * kG(k)(PI / 2)) < 0.06, hint: () => [note([3.1, 3.6], 'it starts at height 1')] },
  ],
});

export const probes = [
  pairsGrid, pairsLines, factPeak, factRace, prodFreq, prodAvg, lissPick, lissCount, gcShortest, gcPole, netChange, nzPick,
  fourierSign, fourierAdd, innerProd, lenSq, signedArea, workField, greenArea, greenSketch, patchRatio, capArea,
  penSketch, penBestA, pushDir, extraTerm, bchHalve, bchStops, conjDegree, conjSketch,
  cheapest, ocSketch, switchTime, whereStops, costateShape, uFromP, hamSketch, shootP0, skewTip, normLater, speedAt, sketchV2, periodTrend, ellArea,
];
export type { El3, V3, Rng };
void [scene3, ring3, nudge3, note3, rk4, cross, normalize, rot2, mulV, dot, norm, simpson, under, sgn, expm, brk, isZero, roundM, sketchJudge, xsOf, mark];
