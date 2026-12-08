// Nonholonomic systems, part 4: growth vectors and their relatives (r, σ, irregular points, maximum
// growth), the growth of the classic examples (hopper, space robot, rolling disk, car, rolling ball,
// car with trailers), Lie-product length, nilpotency and Philip Hall bases, and the exercises' systems
// (ball on ball, trailers, firetruck, satellite rotors, falling cat, drift, redundant arms).
// Pictures: given rates / brackets / inputs are violet (accent); the learner's guess is red.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, n, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type ProbeDef, type Rng,
} from '../kit.ts';
import { clamp, cross, normalize, dot, norm, homog, rotZ, rotX, rotY, mul, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box4 = readonly [number, number, number, number];
const D = DEG;
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const rotP = (a: V2, rad: number): V2 => { const c = Math.cos(rad), s = Math.sin(rad); return [c * a[0] - s * a[1], s * a[0] + c * a[1]]; };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const sum = (xs: readonly number[]) => xs.reduce((s, x) => s + x, 0);
const cum = (xs: readonly number[]) => xs.map((_, k) => sum(xs.slice(0, k + 1)));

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
const card = (view: Box4, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 24, role: Role = 'given'): Scene2 => card([-2.2, -1, 2.2, 1], txt([0, 0], s, role, size));
/** A curved arrow on a circle about c from a0 to a1 (degrees), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string, width = 2.5): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role),
    { k: 'arrow', from: addP(c, mulP(u(back), r)), to: addP(c, mulP(u(a1), r)), role, width, ...(label ? { label } : {}) }];
};
/** A turn about c: counter-clockwise for w > 0 (an arc over the top). */
const spin = (c: V2, w: number, role: Role = 'accent', r = 0.5, label?: string): El2[] =>
  Math.abs(w) < 1e-9 ? [] : w > 0 ? curl(c, r, 20, 160, role, label) : curl(c, r, 160, 20, role, label);
/** Index of `kind` in a shuffled option order. */
const at = <T,>(order: readonly T[], kind: T) => order.indexOf(kind);
function perm<T>(r: Rng, xs: readonly T[]): T[] { return r.shuffle([...xs]); }
function memo<I, R>(fn: (i: I) => R): (i: I) => R {
  const m = new Map<string, R>();
  return (i) => { const k = JSON.stringify(i); let v = m.get(k); if (v === undefined) { if (m.size > 300) m.clear(); v = fn(i); m.set(k, v); } return v; };
}
const SUP = '⁰¹²³⁴⁵⁶⁷⁸⁹', SUB = '₀₁₂₃₄₅₆₇₈₉';
const sup = (k: number) => String(k).split('').map((c) => SUP[Number(c)]).join('');
const sub = (k: number) => String(k).split('').map((c) => SUB[Number(c)]).join('');
const tuple = (xs: readonly (number | string)[]) => `(${xs.join(', ')})`;

// ── growth staircases: bar k (level k + 1) is a stack of unit cells ──
interface Stair { o: V2; c: number; gap: number }
const barX = (s: Stair, k: number) => s.o[0] + k * s.gap;
/** One bar of `h` cells at level index k; cells from `from` (default 0). */
function barCells(s: Stair, k: number, h: number, role: Role = 'given', from = 0, fill = true, dash = false): El2[] {
  const x = barX(s, k), out: El2[] = [];
  for (let j = from; j < h; j++) out.push(rect(x - s.c / 2, s.o[1] + j * s.c, x + s.c / 2, s.o[1] + (j + 1) * s.c, role, fill, 1.6, dash));
  return out;
}
const barTop = (s: Stair, k: number, h: number): V2 => [barX(s, k), s.o[1] + h * s.c];
function stairAxis(s: Stair, levels: number, label = 'level'): El2[] {
  const x0 = s.o[0] - s.gap * 0.6, x1 = barX(s, levels - 1) + s.gap * 0.6;
  return [seg([x0, s.o[1]], [x1, s.o[1]], 'fixed', 1.8),
    ...Array.from({ length: levels }, (_, k) => txt([barX(s, k), s.o[1] - 0.35], String(k + 1), 'fixed', 14)),
    txt([(x0 + x1) / 2, s.o[1] - 0.8], label, 'fixed', 13)];
}

// ── time plots (for sketches): t ∈ [x0, x1] → X ∈ [ox, ox + W]; value v → Y ──
interface Plot { x0: number; x1: number; lo: number; hi: number; W: number; X: (t: number) => number; Y: (v: number) => number; P: (t: number, v: number) => V2; view: Box4 }
function mkPlot(x0: number, x1: number, lo: number, hi: number, H = 6, W = 10, ox = 0, oy = 0): Plot {
  const base = lo <= 0 && hi >= 0 ? 0 : lo, sy = H / (hi - lo);
  const X = (t: number) => ox + ((t - x0) / (x1 - x0)) * W, Y = (v: number) => oy + (v - base) * sy;
  return { x0, x1, lo, hi, W, X, Y, P: (t, v) => [X(t), Y(v)], view: [ox - 1.7, Y(lo) - 0.9, ox + W + 1.0, Y(hi) + 0.9] };
}
function axesP(p: Plot, xl: string, yl: string, yt: readonly number[] = [], xt: readonly number[] = [], fx: (v: number) => string = n, fy: (v: number) => string = n): El2[] {
  const y0 = p.Y(p.lo <= 0 && p.hi >= 0 ? 0 : p.lo), ox = p.X(p.x0);
  return [
    arr([ox, y0], [ox + p.W + 0.5, y0], 'fixed', undefined, 1.8), arr([ox, p.Y(p.lo) - 0.15], [ox, p.Y(p.hi) + 0.45], 'fixed', undefined, 1.8),
    txt([ox + p.W + 0.55, y0 - 0.42], xl, 'fixed', 15), txt([ox + 0.05, p.Y(p.hi) + 0.75], yl, 'fixed', 15),
    ...xt.flatMap((t): El2[] => [seg([p.X(t), y0 - 0.1], [p.X(t), y0 + 0.1], 'fixed', 1.5), txt([p.X(t), y0 - 0.42], fx(t), 'fixed', 13)]),
    ...yt.flatMap((v): El2[] => [seg([ox - 0.1, p.Y(v)], [ox + 0.1, p.Y(v)], 'fixed', 1.5), txt([ox - 0.62, p.Y(v)], fy(v), 'fixed', 13)]),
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
const skV = (p: Plot, ys: readonly number[], k: number) => ((ys[k]! - p.Y(p.lo)) / (p.Y(p.hi) - p.Y(p.lo))) * (p.hi - p.lo) + p.lo;
const skRms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);

// ── vehicles (top view). A pose is the rear-axle midpoint and heading. ──
interface Pz { x: number; y: number; t: number }
const wpt = (p: Pz, q: V2): V2 => addP([p.x, p.y], rotP(q, p.t));
const WHEEL: V2[] = rectPts(-0.24, -0.08, 0.24, 0.08);
function wheel(p: Pz, q: V2, steer = 0, role: Role = 'given'): El2 {
  const c = wpt(p, q);
  return { k: 'body', pose: { t: p.t + steer, x: c[0], y: c[1] }, shape: WHEEL, role };
}
/** A car: wheelbase l, rear axle at the pose, front wheels steered by phi (rad). */
function carEls(p: Pz, phi: number, role: Role = 'given', l = 1.4, s = 1): El2[] {
  const w = 0.42 * s;
  return [
    { k: 'body', pose: { t: p.t, x: p.x, y: p.y }, shape: rectPts(-0.42 * s, -0.3 * s, l + 0.42 * s, 0.3 * s), role, opacity: 0.55 },
    wheel(p, [0, w], 0, role), wheel(p, [0, -w], 0, role), wheel(p, [l, w], phi, role), wheel(p, [l, -w], phi, role),
    seg(wpt(p, [0, -w]), wpt(p, [0, w]), role, 1.5),
  ];
}
/** A trailer whose rear axle sits at p; its tongue reaches the hitch at distance d ahead. */
function trailerEls(p: Pz, d: number, role: Role = 'given', rearSteer = 0): El2[] {
  const w = 0.4;
  return [
    { k: 'body', pose: { t: p.t, x: p.x, y: p.y }, shape: rectPts(-0.4, -0.32, Math.max(0.5, d - 0.65), 0.32), role, opacity: 0.4 },
    seg(wpt(p, [Math.max(0.5, d - 0.65), 0]), wpt(p, [d, 0]), role, 2),
    wheel(p, [0, w], rearSteer, role), wheel(p, [0, -w], rearSteer, role), seg(wpt(p, [0, -w]), wpt(p, [0, w]), role, 1.5),
    pt(wpt(p, [d, 0]), role, undefined, 4),
  ];
}
/** Rear-axle poses of a car (pose p0) and trailers with headings ths, each hitched at the previous rear axle. */
function trainPoses(p0: Pz, ths: readonly number[], d: number): Pz[] {
  const out: Pz[] = [p0];
  for (const t of ths) { const prev = out[out.length - 1]!; out.push({ x: prev.x - d * Math.cos(t), y: prev.y - d * Math.sin(t), t }); }
  return out;
}

// ═════════════ nonholonomic.growth-vector ═════════════
// Table of brackets level by level, each marked ✓ (new direction) or ✗ (already spanned).
const GV_NAMES: Record<number, string[][]> = {
  2: [['g₁', 'g₂'], ['[g₁, g₂]'], ['[g₁, [g₁, g₂]]', '[g₂, [g₁, g₂]]']],
  3: [['g₁', 'g₂', 'g₃'], ['[g₁, g₂]', '[g₁, g₃]', '[g₂, g₃]'], ['[g₁, [g₁, g₂]]', '[g₂, [g₁, g₂]]', '[g₃, [g₁, g₃]]']],
};
interface GvI { m: number; marks: boolean[][]; k: number }
const GV_X = (j: number) => j * 5.2;
const GV_Y = (i: number) => 1.9 - i * 1.0;
P.push(defineProbe<GvI, number>({
  id: 'nonholonomic.growth-vector/table-rank', concept: 'nonholonomic.growth-vector', pattern: 'count', prompt: 'Read the table. What is this rank?', difficulty: 2,
  promptFor: ({ k }) => `Read the table. What is r${sub(k)}?`,
  generate: (r) => {
    for (let tries = 0; tries < 40; tries++) {
      const m = r.pick([2, 3]), names = GV_NAMES[m]!;
      const marks = names.map((lv, j) => lv.map(() => (j === 0 ? true : r() < 0.55)));
      const k = r.pick([2, 3]);
      const sig = marks.map((lv) => lv.filter(Boolean).length), rk = sum(sig.slice(0, k)), tiles = sum(marks.slice(0, k).map((lv) => lv.length));
      if (sig[k - 1]! === 0 || rk === tiles) continue;
      return { m, marks, k };
    }
    return { m: 2, marks: [[true, true], [true], [true, false]], k: 3 };
  },
  scene: ({ m, marks }) => {
    const names = GV_NAMES[m]!;
    return scene2([-2.6, -2.9, 13.2, 3.3],
      ...names.flatMap((lv, j): El2[] => [
        txt([GV_X(j), 2.85], `level ${j + 1}`, 'fixed', 15),
        ...lv.flatMap((s, i): El2[] => [
          txt([GV_X(j) - 0.4, GV_Y(i)], s, 'given', 20),
          txt([GV_X(j) + 1.85, GV_Y(i)], marks[j]![i] ? '✓' : '✗', marks[j]![i] ? 'accent' : 'fixed', 20),
        ]),
      ]),
      seg([GV_X(0) + 2.4, 2.6], [GV_X(0) + 2.4, -1.4], 'fixed', 1), seg([GV_X(1) + 2.4, 2.6], [GV_X(1) + 2.4, -1.4], 'fixed', 1),
      txt([1.0, -2.2], '✓ new direction', 'accent', 14), txt([7.0, -2.2], '✗ already spanned', 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ marks, k }) => sum(marks.slice(0, k).map((lv) => lv.filter(Boolean).length)),
  reveal: ({ marks, k }) => {
    let c = 0;
    const els: El2[] = [];
    marks.slice(0, k).forEach((lv, j) => lv.forEach((ok, i) => { if (ok) { c++; els.push(txt([GV_X(j) + 2.45, GV_Y(i)], String(c), 'truth', 15)); } }));
    return [...els, truthText([GV_X(2) + 2.6, -2.2], `r${sub(k)} = ${c}`, 22)];
  },
  hints: ({ m, marks, k }) => {
    const tiles = sum(marks.slice(1, k).map((lv) => lv.length));
    return [
      [box([(GV_X(0) + GV_X(k - 1)) / 2 + 0.3, 0.55], GV_X(k - 1) - GV_X(0) + 4.6, 4.9)],
      [note([GV_X(2) + 0.3, -1.5], `levels 1 … ${k}`, 14), note([GV_X(2) + 0.3, -1.05], 'count every ✓', 14)],
      [note([GV_X(1), -2.75], `${m} ≤ r${sub(k)} ≤ ${m + tiles}`, 15)],
      [...marks[0]!.map((_, i) => mark([GV_X(0) + 1.85, GV_Y(i) - 0.35])), note([GV_X(0), -1.5], `level 1: ${m}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { marks, k }) => p === marks[k - 1]!.filter(Boolean).length && p !== sum(marks.slice(0, k).map((lv) => lv.filter(Boolean).length)), hint: () => [note([5, 3.25], 'r adds up all levels', 15)] },
    { test: (p, { marks, k }) => p === sum(marks.slice(0, k).map((lv) => lv.length)), hint: () => [note([5, 3.25], '✗ adds no direction', 15)] },
  ],
}));

// Completely nonholonomic: the last entry of r fills the whole state space.
interface GlI { n: number; sig: number[] }
const GL_S: Stair = { o: [0, -2.4], c: 0.55, gap: 1.6 };
P.push(defineProbe<GlI, number>({
  id: 'nonholonomic.growth-vector/last-entry', concept: 'nonholonomic.growth-vector', pattern: 'set-value', prompt: 'Completely nonholonomic. Set the last rank.', difficulty: 2,
  generate: (r) => {
    for (let tries = 0; tries < 40; tries++) {
      const m = r.pick([2, 3]), K = r.int(3, 4), sig = [m];
      for (let k = 1; k < K; k++) sig.push(k === K - 1 ? r.pick([1, 2, 2, 3]) : r.pick([1, 1, 2]));
      const nn = sum(sig);
      if (nn > 9 || nn < 5) continue;
      return { n: nn, sig };
    }
    return { n: 6, sig: [2, 1, 1, 2] };
  },
  scene: ({ n: N, sig }) => {
    const r = cum(sig), K = sig.length;
    return scene2([-1.8, -3.6, 8.6, 3.6],
      ...stairAxis(GL_S, K),
      ...r.slice(0, K - 1).flatMap((h, k) => [...barCells(GL_S, k, h), txt(addP(barTop(GL_S, k, h), [0, 0.3]), String(h), 'given', 15)]),
      rect(barX(GL_S, K - 1) - GL_S.c / 2, GL_S.o[1], barX(GL_S, K - 1) + GL_S.c / 2, GL_S.o[1] + 1.2, 'ghost', false, 1.6, true),
      txt([barX(GL_S, K - 1), GL_S.o[1] + 1.6], '?', 'ghost', 22),
      txt([6.6, 2.5], `q ∈ ℝ${sup(N)}`, 'accent', 24),
      txt([6.6, 1.9], 'all brackets', 'fixed', 14), txt([6.6, 1.45], 'reach everywhere', 'fixed', 14),
      txt([6.6, 3.3], `r = ${tuple([...r.slice(0, K - 1), '?'])}`, 'given', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ n: N }) => N,
  live: ({ sig }, p) => (p > 0 ? barCells(GL_S, sig.length - 1, Math.round(p), 'pred', 0, false) : []),
  reveal: ({ n: N, sig }) => [...barCells(GL_S, sig.length - 1, N, 'truth', 0, false), truthText(addP(barTop(GL_S, sig.length - 1, N), [0, 0.35]), String(N), 18)],
  hints: ({ n: N, sig }) => {
    const r = cum(sig), K = sig.length;
    return [
      [box([6.6, 2.5], 2.4, 0.8)],
      [note([6.6, 0.8], 'rank ↑ until full', 14)],
      [note([6.6, 0.2], `between ${r[K - 2]! + 1} and 10`, 14), nudge(barTop(GL_S, K - 2, r[K - 2]!), addP(barTop(GL_S, K - 1, r[K - 2]!), [0, 0.8]))],
      [seg([GL_S.o[0] - 0.8, GL_S.o[1] + N * GL_S.c], [barX(GL_S, K - 1) + 0.8, GL_S.o[1] + N * GL_S.c], 'hint', 2, true), note([barX(GL_S, K - 1) + 1.6, GL_S.o[1] + N * GL_S.c], `dim ℝ${sup(N)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { n: N, sig }) => p === cum(sig)[sig.length - 2]! + 1 && p !== N, hint: () => [note([3, -3.35], 'last jump can be bigger', 14)] },
    { test: (p, { sig }) => p === sig.length, hint: () => [note([3, -3.35], 'a rank, not a level count', 14)] },
    { test: (p, { n: N }) => p > N, hint: () => [note([3, -3.35], 'rank cannot pass the dimension', 14)] },
  ],
}));

// ═════════════ nonholonomic.relative-growth-vector ═════════════
interface RgI { sig: number[]; k: number }
const RG_S: Stair = { o: [0, -2.6], c: 0.55, gap: 1.7 };
P.push(defineProbe<RgI, number>({
  id: 'nonholonomic.relative-growth-vector/new-at-level', concept: 'nonholonomic.relative-growth-vector', pattern: 'count', prompt: 'How many new directions at this level?', difficulty: 2,
  promptFor: ({ k }) => `How many new directions: σ${sub(k)}?`,
  generate: (r) => {
    const m = r.pick([2, 3]), K = r.int(3, 4), sig = [m];
    for (let k = 1; k < K; k++) sig.push(r.pick([1, 1, 2, 3]));
    let k = r.int(2, K);
    if (sig[k - 1]! === cum(sig)[k - 1]!) k = 2;
    return { sig, k };
  },
  scene: ({ sig, k }) => {
    const r = cum(sig), K = sig.length;
    return scene2([-1.8, -3.8, 8.6, 4.2],
      ...stairAxis(RG_S, K),
      ...r.flatMap((h, j) => [...barCells(RG_S, j, h, j === k - 1 ? 'accent' : 'given'), txt(addP(barTop(RG_S, j, h), [0, 0.3]), String(h), j === k - 1 ? 'accent' : 'given', 15)]),
      txt([3, 3.7], `r = ${tuple(r)}`, 'given', 20),
      txt([7.2, 1.2], `σ${sub(k)} = ?`, 'accent', 24));
  },
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ sig, k }) => sig[k - 1]!,
  reveal: ({ sig, k }) => {
    const r = cum(sig), lo = k > 1 ? r[k - 2]! : 0;
    return [...barCells(RG_S, k - 1, r[k - 1]!, 'truth', lo, false), truthText([7.2, 0.3], `${r[k - 1]} − ${lo} = ${sig[k - 1]}`, 20)];
  },
  hints: ({ sig, k }) => {
    const r = cum(sig), lo = k > 1 ? r[k - 2]! : 0;
    return [
      [ring(barTop(RG_S, k - 1, r[k - 1]!), 0.45)],
      [nudge(addP(barTop(RG_S, k - 2, lo), [0, 0.6]), addP(barTop(RG_S, k - 1, r[k - 1]!), [-0.2, 0.6]), 'the rise')],
      [seg([barX(RG_S, k - 2) - 0.4, RG_S.o[1] + lo * RG_S.c], [barX(RG_S, k - 1) + 0.5, RG_S.o[1] + lo * RG_S.c], 'hint', 2, true)],
      [note([7.2, -0.5], `r${sub(k - 1)} = ${lo}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { sig, k }) => p === cum(sig)[k - 1]! && p !== sig[k - 1]!, hint: () => [note([3, -3.55], 'only the new ones', 15)] },
  ],
}));

interface RsI { sig: number[] }
const RS_X = (k: number) => k * 1.6;
P.push(defineProbe<RsI, number>({
  id: 'nonholonomic.relative-growth-vector/stack-sigma', concept: 'nonholonomic.relative-growth-vector', pattern: 'count', prompt: 'Given σ, what dimension is reached?', difficulty: 2,
  generate: (r) => {
    const m = r.pick([2, 2, 3]), K = r.int(3, 4), sig = [m];
    for (let k = 1; k < K; k++) sig.push(r.pick([1, 1, 2]));
    return { sig };
  },
  scene: ({ sig }) => scene2([-1.4, -3.4, 10.4, 3.6],
    ...sig.flatMap((s, k) => [
      ...Array.from({ length: s }, (_, j) => rect(RS_X(k) - 0.28, -1.8 + j * 0.5, RS_X(k) + 0.28, -1.8 + (j + 1) * 0.5, 'accent', true, 1.6)),
      txt([RS_X(k), -2.3], `σ${sub(k + 1)}`, 'accent', 18),
    ]),
    txt([2.4, 3.0], `σ = ${tuple(sig)}`, 'accent', 22),
    rect(8.2 - 0.3, -1.8, 8.2 + 0.3, -1.8 + 9 * 0.5, 'fixed', false, 1.2, true),
    txt([8.2, -2.25], `r${sub(sig.length)}`, 'given', 15), txt([8.2, -2.75], 'stack', 'fixed', 13)),
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ sig }) => sum(sig),
  live: (_i, p) => Array.from({ length: Math.min(9, Math.max(0, Math.round(p))) }, (_, j) => rect(8.2 - 0.28, -1.8 + j * 0.5, 8.2 + 0.28, -1.8 + (j + 1) * 0.5, 'pred', false, 1.6)),
  reveal: ({ sig }) => [
    ...Array.from({ length: sum(sig) }, (_, j) => rect(8.2 - 0.28, -1.8 + j * 0.5, 8.2 + 0.28, -1.8 + (j + 1) * 0.5, 'truth', false, 2)),
    truthText([4.5, -3.0], `${sig.join(' + ')} = ${sum(sig)}`, 20),
  ],
  hints: ({ sig }) => [
    [box([RS_X(sig.length - 1) / 2, -1.8 + Math.max(...sig) * 0.25], RS_X(sig.length - 1) + 1.2, Math.max(...sig) * 0.5 + 0.4)],
    [nudge([RS_X(sig.length - 1) + 0.6, -0.6], [7.6, -0.6], 'stack up')],
    [note([4.5, -3.0], `more than ${Math.max(...sig) + sig.length - 1}`, 14)],
    [...Array.from({ length: sig[0]! }, (_, j) => rect(8.2 - 0.28, -1.8 + j * 0.5, 8.2 + 0.28, -1.8 + (j + 1) * 0.5, 'hint', false, 2)), note([9.3, -1.8 + sig[0]! * 0.25], `${sig[0]}`, 15)],
  ],
  misconceptions: [
    { test: (p, { sig }) => p === sig.length, hint: () => [note([4.5, 3.6], 'add the sizes, not levels', 14)] },
    { test: (p, { sig }) => p === sig[sig.length - 1]!, hint: () => [note([4.5, 3.6], 'every level adds on', 14)] },
  ],
}));
