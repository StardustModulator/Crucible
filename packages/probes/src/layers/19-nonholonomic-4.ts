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
    xl.length > 3 ? txt([ox + p.W / 2, y0 - 0.95], xl, 'fixed', 15) : txt([ox + p.W + 0.55, y0 - 0.42], xl, 'fixed', 15), txt([ox + 0.05, p.Y(p.hi) + 0.75], yl, 'fixed', 15),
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
    seg(wpt(p, [0, -w]), wpt(p, [0, w]), role, 1.5), seg(wpt(p, [l, -w]), wpt(p, [l, w]), role, 1.5),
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

// ═════════════ nonholonomic.irregular-filtration ═════════════
// g₁ = (1, 0, 0), g₂ = (0, 1, c xᵏ): each bracket with g₁ differentiates the z-entry once.
interface IfI { k: number; c: number }
const IF_P = mkPlot(-1.5, 1.5, -4, 4, 5.2, 6, 4.6, 0);
const ifZ = (c: number, k: number, j: number) => (x: number) => { let co = c; for (let i = 0; i < j; i++) co *= k - i; return k - j < 0 ? 0 : co * x ** (k - j); };
const poww = (c: number, k: number) => `${c === 1 ? '' : c}x${k === 1 ? '' : sup(k)}`;
P.push(defineProbe<IfI, number>({
  id: 'nonholonomic.irregular-filtration/first-level', concept: 'nonholonomic.irregular-filtration', pattern: 'count', prompt: 'At x = 0, which level first moves z?', difficulty: 3,
  generate: (r) => ({ k: r.pick([2, 3, 4]), c: r.pick([1, 2]) }),
  scene: ({ k, c }) => scene2([-3.6, -3.4, 11.6, 3.6],
    txt([-0.6, 2.4], 'g₁ = (1, 0, 0)', 'given', 22), txt([-0.6, 1.4], `g₂ = (0, 1, ${poww(c, k)})`, 'given', 22),
    txt([-0.6, -0.2], 'level 2:', 'fixed', 15), txt([-0.6, -0.9], `[g₁, g₂] = (0, 0, ${poww(c * k, k - 1)})`, 'accent', 19),
    ...axesP(IF_P, 'x', '[g₁, g₂]_z', [], [-1, 1]),
    ...curveP(IF_P, ifZ(c, k, 1), -1.5, 1.5, 'accent', 3, false, 50),
    pt(IF_P.P(0, 0), 'accent', undefined, 7), txt(addP(IF_P.P(0, 0), [1.3, -0.5]), 'zero at x = 0', 'accent', 13)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k }) => k + 1,
  reveal: ({ k, c }) => [
    truthText([-0.6, -2.0], `level ${k + 1}: z = ${ifZ(c, k, k)(1)}`, 20),
    ...curveP(IF_P, ifZ(c, k, k), -1.5, 1.5, 'truth', 3, false, 4),
  ],
  hints: ({ k, c }) => [
    [ring(IF_P.P(0, 0), 0.45)],
    [note([-0.6, -1.7], 'bracket with g₁ again', 14)],
    [note([-0.6, -2.4], '[g₁, ·]: z ↦ d/dx', 15)],
    [...curveP(IF_P, ifZ(c, k, 2), -1.5, 1.5, 'hint', 2.5, true, 50), note([-0.6, -3.1], `level 3: ${poww(c * k * (k - 1), k - 2)}`, 15)],
  ],
  misconceptions: [
    { test: (p) => p === 2, hint: () => [note([3.5, 3.3], 'level 2 vanishes at x = 0', 14)] },
    { test: (p) => p <= 1, hint: () => [note([3.5, 3.3], 'g₁, g₂ have no z there', 14)] },
    { test: (p, { k }) => p > k + 1, hint: () => [note([3.5, 3.3], 'z appears sooner', 14)] },
  ],
}));

type RankKind = 'regular' | 'fills' | 'dipall' | 'low';
const RK_ALL: RankKind[] = ['regular', 'fills', 'dipall', 'low'];
const notch = (h: number, dip: boolean, dy = 0): V2[] => dip ? [[-2, h + dy], [-0.4, h + dy], [0, h - 1 + dy], [0.4, h + dy], [2, h + dy]] : [[-2, h + dy], [2, h + dy]];
function rankEls(kind: RankKind, big = false): El2[] {
  const h2 = kind === 'low' ? 2 : 3, dip2 = kind === 'fills' || kind === 'dipall', hA = h2, dipA = kind === 'dipall';
  const fs = big ? 15 : 14;
  return [
    seg([-2.1, 0], [2.2, 0], 'fixed', 1.5), seg([-2, 0], [-2, 3.4], 'fixed', 1.5),
    ...[1, 2, 3].flatMap((y): El2[] => [seg([-2, y], [2, y], 'fixed', 0.6, true), txt([-2.35, y], String(y), 'fixed', 12)]),
    seg([0, -0.1], [0, 0.1], 'fixed', 1.5), txt([0, -0.35], 'x = 0', 'fixed', 12),
    poly(notch(2, false, -0.08), 'fixed', 2.5, true), txt([2.45, 1.5], 'Δ¹', 'fixed', fs),
    poly(notch(h2, dip2, -0.06), 'given', 2.5), txt([2.45, h2 === 2 ? 2.0 : 2.65], 'Δ²', 'given', fs),
    poly(notch(hA, dipA, 0.07), 'accent', 2.5), txt([2.5, hA + 0.35], 'all', 'accent', fs),
  ];
}
interface IpI { order: RankKind[] }
P.push(defineProbe<IpI, number[]>({
  id: 'nonholonomic.irregular-filtration/pick-controllable', concept: 'nonholonomic.irregular-filtration', pattern: 'pick-picture', prompt: 'Pick every system controllable near x = 0.', difficulty: 3,
  generate: (r) => ({ order: perm(r, RK_ALL) }),
  scene: () => scene2([-3.2, -1.6, 9.6, 4.2],
    ...rankEls('fills', true),
    txt([0, 3.85], 'example: rank vs x', 'fixed', 14),
    txt([6.6, 3.3], 'q ∈ ℝ³', 'given', 22),
    txt([6.6, 2.3], 'Δ¹: inputs', 'fixed', 15), txt([6.6, 1.6], 'Δ²: + brackets', 'given', 15), txt([6.6, 0.9], 'all: every level', 'accent', 15),
    txt([6.6, -0.4], 'dips: irregular', 'fixed', 14)),
  widget: ({ order }) => ({ k: 'pick', options: order.map((kd) => card([-2.8, -0.75, 3.0, 3.7], ...rankEls(kd))) }),
  truth: ({ order }) => [at(order, 'regular'), at(order, 'fills')].sort((a, b) => a - b),
  reveal: () => [truthText([6.6, -1.1], 'all = 3 at x = 0', 18), ring([0, 3], 0.3), { ...pt([0, 3.07], 'truth', undefined, 7) }],
  hints: () => [
    [ring([0, 2], 0.45)],
    [note([3.2, 3.85], 'read the top', 14)],
    [note([3.2, -1.2], 'need rank 3 at x = 0', 14)],
    [nudge([0.9, 1.3], [0.1, 1.9]), note([1.6, 1.0], 'Δ² dips…', 13), nudge([0.9, 3.6], [0.15, 3.1]), note([1.6, 3.85], '…all fills', 13)],
  ],
  misconceptions: [
    { test: (p, { order }) => !p.includes(at(order, 'fills')), hint: () => [note([3.2, -1.2], 'higher brackets can fill in', 14)] },
    { test: (p, { order }) => p.includes(at(order, 'dipall')) || p.includes(at(order, 'low')), hint: () => [note([3.2, -1.2], 'top line must reach 3', 14)] },
  ],
}));

// ═════════════ nonholonomic.hopper-growth ═════════════
// Hopper in flight: θ̇ = −a(l) ψ̇ with a(l) = m(l + d)² / (I + m(l + d)²); a grows with l.
const HOP = { m: 1, I: 1, d: 0.5 };
const hopA = (l: number) => (HOP.m * (l + HOP.d) ** 2) / (HOP.I + HOP.m * (l + HOP.d) ** 2);
/** A hopper drawn with body angle th (rad), leg angle psi (rad, from straight down), leg length l. */
function hopperEls(c: V2, th: number, psi: number, l: number, role: Role = 'given', s = 1): El2[] {
  const dir = u(-90 + (th + psi) / D), foot = addP(c, mulP(dir, (l + HOP.d) * s));
  return [
    { k: 'body', pose: { t: th, x: c[0], y: c[1] }, shape: rectPts(-0.7 * s, -0.4 * s, 0.7 * s, 0.4 * s), role, opacity: 0.6 },
    seg(c, foot, role, 4), pt(foot, role, undefined, 6), pt(c, role, undefined, 3),
  ];
}
type HopStep = 'swing' | 'extend' | 'back' | 'retract';
type HopCard = 'ccw' | 'cw' | 'none' | 'longer';
interface HlI { first: 'swing' | 'extend'; s: number; order: HopCard[] }
const HL_SW = 35 * D, HL_S = 0.5, HL_L = 1.6;
function hopSeq({ first, s }: HlI): { step: HopStep; psi: number; l: number }[] {
  const seq: HopStep[] = first === 'swing' ? ['swing', 'extend', 'back', 'retract'] : ['extend', 'swing', 'retract', 'back'];
  let psi = 0, l = HL_S;
  return seq.map((step) => { if (step === 'swing') psi = s * HL_SW; if (step === 'back') psi = 0; if (step === 'extend') l = HL_L; if (step === 'retract') l = HL_S; return { step, psi, l }; });
}
function hopNet(i: HlI): number {
  let psi = 0, l = HL_S, th = 0;
  for (const st of hopSeq(i)) { if (st.psi !== psi) th += -hopA(l) * (st.psi - psi); psi = st.psi; l = st.l; }
  return th;
}
const HL_X = (k: number) => -6.3 + k * 4.2;
const HOP_TXT: Record<HopStep, string> = { swing: 'swing', extend: 'extend', back: 'swing back', retract: 'retract' };
function hopCard(kind: HopCard): Scene2 {
  return card([-2.4, -2.9, 2.4, 1.9], ...hopperEls([0, 0.6], 0, 0, kind === 'longer' ? HL_L : HL_S, 'given', 0.8),
    ...(kind === 'ccw' ? curl([0, 0.6], 1.05, 15, 165, 'accent') : kind === 'cw' ? curl([0, 0.6], 1.05, 165, 15, 'accent') : []),
    txt([0, -2.45], kind === 'ccw' ? 'body turns ↺' : kind === 'cw' ? 'body turns ↻' : kind === 'none' ? 'no net turn' : 'leg ends longer', 'given', 20));
}
P.push(defineProbe<HlI, number>({
  id: 'nonholonomic.hopper-growth/leg-loop', concept: 'nonholonomic.hopper-growth', pattern: 'pick-picture', prompt: 'After this leg loop, the body?', difficulty: 3,
  generate: (r) => ({ first: r.pick(['swing', 'extend'] as const), s: r.sign(), order: perm(r, ['ccw', 'cw', 'none', 'longer'] as HopCard[]) }),
  scene: (i) => {
    const seq = hopSeq(i);
    let prev = { psi: 0, l: HL_S };
    return scene2([-8.6, -2.3, 8.6, 2.5],
      ...seq.flatMap((st, k): El2[] => {
        const c: V2 = [HL_X(k), 1.0], before = prev; prev = st;
        const footB = addP(c, mulP(u(-90 + before.psi / D), before.l + HOP.d)), footA = addP(c, mulP(u(-90 + st.psi / D), st.l + HOP.d));
        const mv: El2[] = st.step === 'swing' || st.step === 'back'
          ? curl(c, (st.l + HOP.d) * 0.85, -90 + before.psi / D, -90 + st.psi / D, 'accent')
          : [arr(footB, addP(footA, mulP(subP(footA, footB), -0.05)), 'accent')];
        return [
          ...hopperEls(c, 0, before.psi, before.l, 'fixed'), ...hopperEls(c, 0, st.psi, st.l, 'given'), ...mv,
          txt([HL_X(k), 2.1], `${k + 1}. ${HOP_TXT[st.step]}`, 'given', 16),
        ];
      }),
      txt([0, -1.95], 'free flight', 'fixed', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(hopCard) }),
  truth: (i) => at(i.order, hopNet(i) > 0 ? 'ccw' : 'cw'),
  reveal: (i) => {
    const th = hopNet(i);
    return [...spin([HL_X(3), 1.0], th, 'truth', 0.75), truthText([HL_X(3), -1.4], `net ${th > 0 ? '↺' : '↻'} ${n(Math.abs(th) / D, 0)}°`, 20)];
  },
  hints: (i) => {
    const seq = hopSeq(i), swings = seq.map((st, k) => ({ st, k })).filter(({ st }) => st.step === 'swing' || st.step === 'back');
    const first = swings[0]!, firstL = first.k === 0 ? HL_S : seq[first.k - 1]!.l, dPsi = first.st.psi;
    return [
      swings.map(({ k }) => ring([HL_X(k), 1.0], 1.3)),
      [note([-3, -1.95], 'turns against swing', 14)],
      [note([3, -1.95], 'long ℓ: bigger turn', 14)],
      [...curl([HL_X(first.k), 1.0], 0.9, dPsi > 0 ? 120 : 60, dPsi > 0 ? 60 : 120, 'hint'), note([HL_X(first.k), -1.2], firstL > 1 ? 'big turn' : 'small turn', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'none', hint: () => [note([0, -1.45], 'the swings do not cancel', 14)] },
    { test: (p, { order }) => order[p] === 'longer', hint: () => [note([0, -1.45], 'step 4 returns the leg', 14)] },
    { test: (p, i) => i.order[p] === (hopNet(i) > 0 ? 'cw' : 'ccw'), hint: () => [note([0, -1.45], 'the long-leg swing wins', 14)] },
  ],
}));

// Bracket size 2Im s / (I + m s²)², s = l + d: largest where 3 m s² = I.
interface HpI { m: number; sStar: number; d: number }
const hpI = ({ m, sStar }: HpI) => 3 * m * sStar * sStar;
const hpF = (i: HpI, l: number) => { const s = l + i.d, I = hpI(i); return (2 * I * i.m * s) / (I + i.m * s * s) ** 2; };
P.push(defineProbe<HpI, number>({
  id: 'nonholonomic.hopper-growth/peak-leg', concept: 'nonholonomic.hopper-growth', pattern: 'place-point', prompt: 'Where is the bracket largest? Set ℓ.', difficulty: 4,
  generate: (r) => ({ m: r.pick([1, 2]), sStar: r.pick([1, 1.5, 2]), d: r.pick([0.3, 0.5]) }),
  scene: (i) => scene2([-1.3, -0.75, 3.5, 1.5],
    { k: 'numberline', from: 0, to: 3, step: 0.5, role: 'fixed' },
    txt([1.1, 1.3], '|[g₁, g₂]| = 2 I m s / (I + m s²)²', 'accent', 22),
    txt([0.1, 1.0], 's = ℓ + d', 'given', 17), txt([1.0, 1.0], `I = ${n(hpI(i))}`, 'given', 17), txt([1.8, 1.0], `m = ${i.m}`, 'given', 17), txt([2.6, 1.0], `d = ${i.d}`, 'given', 17),
    circ([-i.d, 0.45], 0.14, 'given', true), txt([-i.d, 0.68], 'body', 'fixed', 12),
    seg([-i.d, 0.45], [0, 0.45], 'given', 3), txt([1.5, -0.5], 'leg length ℓ', 'fixed', 14)),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.1, start: 3, display: 'numberline' }),
  truth: (i) => cl(i.sStar - i.d),
  tolerance: 0.15,
  live: (i, p) => [seg([-i.d, 0.45], [p, 0.45], 'pred', 4), pt([p, 0.45], 'pred', undefined, 7), seg([p, 0.45], [p, 0.06], 'pred', 1, true)],
  reveal: (i) => [truthPoint([cl(i.sStar - i.d), 0], `ℓ = ${n(i.sStar - i.d)}`), truthText([2.6, 0.65], `s = ${n(i.sStar)}`, 18)],
  hints: (i) => {
    const t = i.sStar - i.d, lo = Math.max(0, t - 0.4), hi = Math.min(3, t + 0.4);
    return [
      [box([1.1, 1.3], 2.6, 0.22)],
      [note([2.6, 0.65], 'rises, then falls', 15)],
      [{ k: 'interval', a: cl(lo), b: cl(hi), y: 0, role: 'hint' }],
      [note([2.6, 0.35], 'peak: 3m s² = I', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p > i.sStar - i.d + 0.6, hint: () => [note([1.1, -0.3], 'too long: the bottom wins', 14)] },
    { test: (p, i) => p < i.sStar - i.d - 0.6, hint: () => [note([1.1, -0.3], 'too short: s is tiny', 14)] },
  ],
}));

// ═════════════ nonholonomic.space-robot-growth ═════════════
// Two arms hinged on opposite sides of a floating body. Toy coupling θ̇ = −(c + k cos(ψ₁ − ψ₂))(ψ̇₁ + ψ̇₂):
// the bracket only moves θ and is ∝ sin(ψ₁ − ψ₂), so it vanishes when ψ₁ = ψ₂.
const SPC = { c: 0.4, k: 0.3 };
function robotEls(o: V2, th: number, p1: number, p2: number, role: Role = 'given', s = 1, labels = false): El2[] {
  const b = (q: V2): V2 => addP(o, rotP(mulP(q, s), th));
  const mL = b([-0.6, 0]), mR = b([0.6, 0]);
  const eL = addP(mL, mulP(u(180 + (th + p1) / D), 1.3 * s)), eR = addP(mR, mulP(u((th + p2) / D), 1.3 * s));
  return [
    { k: 'body', pose: { t: th, x: o[0], y: o[1] }, shape: rectPts(-0.6 * s, -0.5 * s, 0.6 * s, 0.5 * s), role, opacity: 0.6 },
    seg(mL, eL, role, 5), seg(mR, eR, role, 5), pt(mL, role, undefined, 4), pt(mR, role, undefined, 4),
    seg(mL, addP(mL, mulP(u(180 + th / D), 0.7 * s)), 'fixed', 1, true), seg(mR, addP(mR, mulP(u(th / D), 0.7 * s)), 'fixed', 1, true),
    ...(labels ? [txt(addP(eL, [0, 0.35 * s]), 'ψ₁', role, 15), txt(addP(eR, [0, 0.35 * s]), 'ψ₂', role, 15)] : []),
  ];
}
interface SzI { poses: [number, number][] }
const angTxt = (a: number) => `${a < 0 ? '−' : ''}${Math.abs(a)}°`;
P.push(defineProbe<SzI, number[]>({
  id: 'nonholonomic.space-robot-growth/pick-zero', concept: 'nonholonomic.space-robot-growth', pattern: 'pick-picture', prompt: 'Pick every pose where [g₁, g₂] = 0.', difficulty: 2,
  generate: (r) => {
    const vals = [-60, -30, 0, 30, 60], e = r.pick([1, 1, 2]);
    const eq = r.shuffle([...vals]).slice(0, e).map((v): [number, number] => [v, v]);
    const ne: [number, number][] = [];
    for (let tries = 0; ne.length < 4 - e && tries < 50; tries++) {
      const a = r.pick(vals), b = r.pick(vals);
      if (a !== b && !ne.some(([x, y]) => x === a && y === b)) ne.push([a, b]);
    }
    while (ne.length < 4 - e) ne.push([60, -60]);
    return { poses: r.shuffle([...eq, ...ne]) };
  },
  scene: () => scene2([-4.6, -2.6, 6.6, 2.6],
    ...robotEls([0, 0], 0, 25 * D, -40 * D, 'given', 1.2, true),
    ...arcAngle([0.72, 0], 0, -40, 0.75), ...arcAngle([-0.72, 0], 180, 205, 0.75),
    ...spin([0, 0], 1, 'accent', 0.45, 'θ'),
    txt([4.8, 1.4], '[g₁, g₂]', 'accent', 22), txt([4.8, 0.7], 'turns θ only', 'fixed', 14),
    txt([4.8, -0.6], 'ψ from the dash', 'fixed', 13), txt([4.8, -1.1], 'counter-clockwise +', 'fixed', 13)),
  widget: ({ poses }) => ({ k: 'pick', options: poses.map(([a, b]) => card([-3.1, -1.75, 3.1, 2.15], ...robotEls([0, 0], 0, a * D, b * D, 'given', 1.05),
    txt([-1.9, 1.85], `ψ₁ = ${angTxt(a)}`, 'given', 15), txt([1.9, 1.85], `ψ₂ = ${angTxt(b)}`, 'given', 15))) }),
  truth: ({ poses }) => poses.map(([a, b], k) => (a === b ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([4.8, -1.9], 'ψ₁ = ψ₂', 22)],
  hints: () => [
    [ring([-1.5, 0.6], 0.5), ring([1.6, -0.9], 0.5)],
    [note([4.8, 2.3], 'compare ψ₁ and ψ₂', 14)],
    [note([0, -2.3], 'equal arm angles?', 14)],
    [note([4.8, -1.9], 'half-turn symmetric', 14)],
  ],
  misconceptions: [
    { test: (p, { poses }) => p.some((k) => poses[k]![0] === -poses[k]![1] && poses[k]![0] !== 0), hint: () => [note([0, 2.35], 'mirror pose is not ψ₁ = ψ₂', 14)] },
    { test: (p, { poses }) => poses.some(([a, b], k) => a === b && !p.includes(k)), hint: () => [note([0, 2.35], 'equal angles cancel the bracket', 14)] },
  ],
}));
function arcAngle(c: V2, a0: number, a1: number, r: number): El2[] { return [arcE(c, r, Math.min(a0, a1), Math.max(a0, a1), 'fixed')]; }

type Lag = 0 | 45 | 90 | 135 | 180;
interface SwI { lags: Lag[] }
const SW_C: [number, number] = [40 * D, -40 * D], SW_A = 25 * D;
const swNet = memo((lag: number) => {
  const N = 240; let th = 0;
  const at2 = (t: number): [number, number] => [SW_C[0] + SW_A * Math.sin(t), SW_C[1] + SW_A * Math.sin(t - lag * D)];
  for (let k = 0; k < N; k++) {
    const t0 = (2 * Math.PI * k) / N, t1 = (2 * Math.PI * (k + 1)) / N, a = at2(t0), b = at2(t1), m = at2((t0 + t1) / 2);
    th += -(SPC.c + SPC.k * Math.cos(m[0] - m[1])) * (b[0] - a[0] + b[1] - a[1]);
  }
  return th;
});
const lagLoop = (lag: number, s = 1, N = 36): V2[] => Array.from({ length: N + 1 }, (_, k) => { const t = (2 * Math.PI * k) / N; return [cl(s * Math.sin(t)), cl(s * Math.sin(t - lag * D))]; });
function lagCard(lag: Lag): Scene2 {
  const L = lagLoop(lag, 1.0), mid = L[6]!, nx = L[7]!;
  return card([-2.2, -2.2, 2.2, 1.6],
    seg([-1.6, 0], [1.6, 0], 'fixed', 1), seg([0, -1.5], [0, 1.5], 'fixed', 1), txt([1.85, -0.25], 'ψ₁', 'fixed', 13), txt([0.3, 1.5], 'ψ₂', 'fixed', 13),
    poly(L, 'accent', 2.5), ...(lag === 0 || lag === 180 ? [] : [arr(mid, nx, 'accent', undefined, 2.5)]),
    txt([0, -1.85], `lag ${lag}°`, 'given', 18));
}
P.push(defineProbe<SwI, number>({
  id: 'nonholonomic.space-robot-growth/wiggle-loops', concept: 'nonholonomic.space-robot-growth', pattern: 'pick-picture', prompt: 'Which arm wiggle turns the body most?', difficulty: 3,
  generate: (r) => ({ lags: perm(r, [90, 0, 180, r.pick([45, 135])] as Lag[]) }),
  scene: () => scene2([-4.4, -2.6, 7.0, 2.6],
    ...robotEls([0, 0], 0, SW_C[0], SW_C[1], 'given', 1.2, true),
    ...curl([-0.72, 0], 1.7, 195, 235, 'accent'), ...curl([0.72, 0], 1.7, -55, -15, 'accent'),
    txt([4.6, 1.6], 'ψ₁ = 40° + 25° sin t', 'given', 14), txt([4.6, 0.95], 'ψ₂ = −40° + 25° sin(t − lag)', 'given', 14),
    txt([4.6, -0.3], 'wiggle both arms', 'fixed', 14), txt([4.6, -0.85], 'one full cycle', 'fixed', 14)),
  widget: ({ lags }) => ({ k: 'choice', options: lags.map(lagCard) }),
  truth: ({ lags }) => { let best = 0; lags.forEach((l, k) => { if (Math.abs(swNet(l)) > Math.abs(swNet(lags[best]!)) + 1e-9) best = k; }); return best; },
  reveal: () => [truthText([4.6, -1.9], `lag 90°: ${n(Math.abs(swNet(90)) / D, 1)}°`, 18), ...spin([0, 0], -1, 'truth', 0.45)],
  hints: () => [
    [ring([0, 0], 0.9)],
    [note([4.6, 2.3], 'turn ∝ loop area', 14)],
    [note([4.6, -1.5], 'back-and-forth: zero', 14)],
    [poly(lagLoop(90, 0.7).map((p) => addP(p, [-2.8, -1.6])), 'hint', 2, false, true, true), note([-2.8, -0.6], 'area', 13)],
  ],
  misconceptions: [
    { test: (p, { lags }) => lags[p] === 0 || lags[p] === 180, hint: () => [note([1.2, 2.35], 'a line encloses no area', 14)] },
    { test: (p, { lags }) => lags[p] === 45 || lags[p] === 135, hint: () => [note([1.2, 2.35], 'a rounder loop holds more', 14)] },
  ],
}));

// ═════════════ nonholonomic.disk-growth ═════════════
// g_roll = (cos θ, sin θ, 0, 1), g_turn = (0, 0, 1, 0): [g_roll, g_turn] = (sin θ, −cos θ, 0, 0), a sideways slide.
const diskEls = (c: V2, th: number, role: Role = 'given', s = 1): El2[] => [
  { k: 'body', pose: { t: th, x: c[0], y: c[1] }, shape: rectPts(-0.8 * s, -0.13 * s, 0.8 * s, 0.13 * s), role },
  pt(c, role, undefined, 4),
];
interface DdI { th: number }
const ddTruth = ({ th }: DdI): V2 => clP(mulP([Math.sin(th * D), -Math.cos(th * D)], 1.6));
const angOf = (v: V2) => Math.atan2(v[1], v[0]);
const angGap = (a: number, b: number) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
P.push(defineProbe<DdI, V2>({
  id: 'nonholonomic.disk-growth/bracket-direction', concept: 'nonholonomic.disk-growth', pattern: 'place-vector', prompt: 'Draw the direction of [g_roll, g_turn].', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330]) }),
  scene: ({ th }) => scene2([-4.6, -3.6, 4.6, 3.6],
    { k: 'grid', step: 1, role: 'fixed' },
    ...diskEls([0, 0], th * D, 'given', 1.1),
    arr([0, 0], mulP(u(th), 2.0), 'given', 'roll', 2.5),
    ...curl([0, 0], 1.25, th + 60, th + 150, 'accent', 'turn'),
    txt([-2.9, 3.1], '[g_roll, g_turn]', 'accent', 20), txt([2.9, 3.1], 'top view', 'fixed', 14)),
  widget: ({ th }) => ({ k: 'vector', from: [0, 0], start: clP(mulP(u(th + 180), 1.5)), snap: 0.1 }),
  truth: ddTruth,
  judge: (p, i) => { const e = angGap(angOf(p), angOf(ddTruth(i))); return { ok: lenP(p) > 0.4 && lenP(p) < 3.4 && e <= 20 * D, err: e }; },
  reveal: (i) => [truthArrow([0, 0], ddTruth(i), 'slide')],
  hints: ({ th }) => {
    const t = th - 90, e = 0.55, L = 2.0, A = mulP(u(th), L), B = subP(A, mulP(u(th + e / D), L));
    return [
      [ring([0, 0], 1.0)],
      [note([2.9, -3.1], 'a new direction', 14)],
      [{ k: 'arc', c: [0, 0], r: 2.6, a0: (t - 45) * D, a1: (t + 45) * D, wedge: true, role: 'hint' }],
      [arr([0, 0], A, 'hint', '1 roll', 2), ...curl(A, 0.4, th - 20, th + 40, 'hint'), arr(A, B, 'hint', '3 back', 2), mark(B)],
    ];
  },
  misconceptions: [
    { test: (p, { th }) => angGap(angOf(p), th * D) < 25 * D || angGap(angOf(p), th * D + Math.PI) < 25 * D, hint: () => [note([0, -3.2], 'rolling alone gives that', 14)] },
    { test: (p, i) => angGap(angOf(p), angOf(ddTruth(i)) + Math.PI) < 25 * D, hint: () => [note([0, -3.2], 'roll first, then turn', 14)] },
  ],
}));

interface DrI { th: number; k: number }
const DR_ROWS = ['g_roll', 'g_turn', '[roll, turn]', '[turn, [roll, turn]]', '[roll, [roll, turn]]'];
const DR_LV = [1, 1, 2, 3, 3];
const drRows = (th: number): number[][] => {
  const c = cl(Math.cos(th * D)), s = cl(Math.sin(th * D));
  return [[c, s, 0, 1], [0, 0, 1, 0], [s, cl(-c), 0, 0], [c, s, 0, 0], [0, 0, 0, 0]];
};
const DR_Y = (j: number) => 2.0 - j * 0.9;
const DR_X = (c: number) => 2.4 + c * 1.3;
const numTxt = (v: number) => (v === 0 ? '0' : v < 0 ? `−${n(-v)}` : n(v));
P.push(defineProbe<DrI, number>({
  id: 'nonholonomic.disk-growth/rank-table', concept: 'nonholonomic.disk-growth', pattern: 'count', prompt: 'How many independent rows up to this level?', difficulty: 3,
  promptFor: ({ k }) => `Rank of all rows up to level ${k}?`,
  generate: (r) => ({ th: r.pick([0, 90, 180, 270]), k: r.pick([2, 3, 3]) }),
  scene: ({ th }) => scene2([-4.6, -3.4, 8.4, 3.4],
    ...['x', 'y', 'θ', 'φ'].map((h, c) => txt([DR_X(c), 2.85], h, 'fixed', 18)),
    ...drRows(th).flatMap((row, j): El2[] => [
      txt([-1.4, DR_Y(j)], DR_ROWS[j]!, j < 2 ? 'given' : 'accent', 17), txt([-4.1, DR_Y(j)], `level ${DR_LV[j]}`, 'fixed', 13),
      ...row.map((v, c) => txt([DR_X(c), DR_Y(j)], numTxt(v), 'given', 19)),
    ]),
    seg([1.6, 2.5], [1.6, -1.95], 'fixed', 1), seg([-4.5, 0.55], [7.6, 0.55], 'fixed', 0.8, true), seg([-4.5, -0.35], [7.6, -0.35], 'fixed', 0.8, true),
    txt([4.4, -2.7], `heading θ = ${th}°`, 'fixed', 14)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ k }) => (k === 1 ? 2 : k === 2 ? 3 : 4),
  reveal: ({ k }) => [truthText([-1.4, -2.7], `r${sub(k)} = ${k === 1 ? 2 : k === 2 ? 3 : 4}`, 22), ...(k === 3 ? [truthText([DR_X(4) - 0.4, DR_Y(4)], '= 0', 16)] : [])],
  hints: ({ k }) => {
    const last = DR_LV.lastIndexOf(k);
    return [
      [box([1.6, (DR_Y(0) + DR_Y(last)) / 2], 12.4, DR_Y(0) - DR_Y(last) + 0.8)],
      [note([4.4, -3.15], 'count new directions', 14)],
      [note([-1.4, -3.15], `at most ${Math.min(4, last + 1)}`, 14)],
      k === 3 ? [ring([DR_X(1.5), DR_Y(4)], 0.6), note([DR_X(4) - 0.4, DR_Y(4)], 'zero row', 13)] : [ring([DR_X(0.5), DR_Y(2)], 0.6), note([DR_X(4) - 0.2, DR_Y(2)], 'new: sideways', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => k === 3 && p === 5, hint: () => [note([4.4, 3.3], 'a zero row adds nothing', 14)] },
    { test: (p, { k }) => k === 3 && p === 3, hint: () => [note([4.4, 3.3], 'row 4 has no φ: new', 14)] },
  ],
}));

// ═════════════ nonholonomic.car-growth ═════════════
// Car on (x, y, θ, φ): drive g₁ = (cos θ, sin θ, tan φ / l, 0), steer g₂ = (0, 0, 0, 1).
type CarCard = 'left' | 'right' | 'slide' | 'steer';
interface CbI { first: 'drive' | 'steer'; dir: number; phi0: number; order: CarCard[] }
const CB_L = 1.4, CB_E = 0.3;
function cbSteps({ first, dir }: CbI): { kind: 'drive' | 'steer'; amt: number }[] {
  return first === 'drive'
    ? [{ kind: 'drive', amt: dir * CB_E }, { kind: 'steer', amt: CB_E }, { kind: 'drive', amt: -dir * CB_E }, { kind: 'steer', amt: -CB_E }]
    : [{ kind: 'steer', amt: CB_E }, { kind: 'drive', amt: dir * CB_E }, { kind: 'steer', amt: -CB_E }, { kind: 'drive', amt: -dir * CB_E }];
}
function cbRun(i: CbI): { th: number; at: number[] } {
  let phi = i.phi0 * D, th = 0; const at: number[] = [];
  for (const s of cbSteps(i)) { at.push(phi); if (s.kind === 'drive') th += (s.amt * Math.tan(phi)) / CB_L; else phi += s.amt; }
  return { th, at };
}
const cbTxt = (s: { kind: 'drive' | 'steer'; amt: number }) => (s.kind === 'drive' ? (s.amt > 0 ? 'drive forward' : 'drive back') : s.amt > 0 ? 'steer left' : 'steer right');
const CB_POSE: Pz = { x: -4.2, y: -0.7, t: 0 };
function carCard(kind: CarCard): Scene2 {
  const p: Pz = { x: -0.7, y: 0.3, t: 0 };
  return card([-2.4, -2.2, 2.4, 1.9], ...carEls(p, kind === 'steer' ? 40 * D : 15 * D, 'given', 1.4, 1),
    ...(kind === 'left' ? curl([0, 0.3], 1.3, 30, 150, 'accent') : kind === 'right' ? curl([0, 0.3], 1.3, 150, 30, 'accent') : []),
    ...(kind === 'slide' ? [arr([0, 0.75], [0, 1.65], 'accent')] : []),
    txt([0, -1.6], kind === 'left' ? 'heading turns ↺' : kind === 'right' ? 'heading turns ↻' : kind === 'slide' ? 'slides sideways' : 'steers more', 'given', 19));
}
P.push(defineProbe<CbI, number>({
  id: 'nonholonomic.car-growth/bracket-turns', concept: 'nonholonomic.car-growth', pattern: 'pick-picture', prompt: 'After this tiny loop, what changed?', difficulty: 3,
  generate: (r) => ({ first: r.pick(['drive', 'steer'] as const), dir: r.sign(), phi0: r.pick([0, 10, 20]), order: perm(r, ['left', 'right', 'slide', 'steer'] as CarCard[]) }),
  scene: (i) => scene2([-7.2, -2.6, 7.2, 2.8],
    ...carEls(CB_POSE, i.phi0 * D, 'given', 2.0, 1.4),
    arr([CB_POSE.x + 3.4, CB_POSE.y], [CB_POSE.x + 4.4, CB_POSE.y], 'given', 'heading', 2),
    txt([CB_POSE.x + 1.0, CB_POSE.y - 1.7], `steer φ = ${i.phi0}°`, 'fixed', 14),
    ...cbSteps(i).map((s, k) => txt([4.0, 2.0 - k * 0.85], `${k + 1}. ${cbTxt(s)}`, s.kind === 'drive' ? 'given' : 'accent', 18)),
    txt([4.0, -1.6], 'each step tiny', 'fixed', 13)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(carCard) }),
  truth: (i) => at(i.order, cbRun(i).th > 0 ? 'left' : 'right'),
  reveal: (i) => [...spin([CB_POSE.x + 1.4, CB_POSE.y], cbRun(i).th, 'truth', 1.6), truthText([4.0, -2.2], cbRun(i).th > 0 ? 'heading ↺' : 'heading ↻', 20)],
  hints: (i) => {
    const { at: phis } = cbRun(i), steps = cbSteps(i);
    const drives = steps.map((s, k) => ({ s, k, phi: phis[k]! })).filter((d) => d.s.kind === 'drive');
    const big = drives.reduce((a, b) => (Math.abs(b.phi) > Math.abs(a.phi) ? b : a));
    return [
      [ring([CB_POSE.x + 1.4, CB_POSE.y], 1.2)],
      [note([CB_POSE.x + 1.4, 1.9], 'only θ changes', 15)],
      drives.map((d) => note([6.6, 2.0 - d.k * 0.85], `at ${n(d.phi / D, 0)}°`, 14)),
      [...spin([CB_POSE.x + 1.4, CB_POSE.y], big.s.amt * Math.tan(big.phi), 'hint', 1.3), note([CB_POSE.x + 1.4, 2.4], `step ${big.k + 1} wins`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'slide', hint: () => [note([0, 2.5], 'sliding needs a deeper bracket', 14)] },
    { test: (p, { order }) => order[p] === 'steer', hint: () => [note([0, 2.5], 'the steering came back', 14)] },
    { test: (p, i) => i.order[p] === (cbRun(i).th > 0 ? 'right' : 'left'), hint: () => [note([0, 2.5], 'sharper steer step wins', 14)] },
  ],
}));

// |[g₁, [g₁, g₂]]| = 1 / (l cos² φ): sideways slide rate blows up as φ → 90°.
interface CsI { l: number }
const CS_P = mkPlot(0, 80, 0, 8, 6, 9, 0, 0);
const csF = (l: number) => (deg: number) => 1 / (l * Math.cos(deg * D) ** 2);
P.push(defineProbe<CsI, number[]>({
  id: 'nonholonomic.car-growth/slide-rate', concept: 'nonholonomic.car-growth', pattern: 'sketch-curve', prompt: 'Sketch the sideways bracket as steering grows.', difficulty: 3,
  generate: (r) => ({ l: r.pick([0.5, 1, 2]) }),
  scene: ({ l }) => scene2([-8.6, -1.6, 10.4, 7.6],
    ...carEls({ x: -7.2, y: 2.4, t: 0 }, 60 * D, 'given', 2.4, 1.3), txt([-6.0, 1.2], `ℓ = ${n(l)}`, 'given', 18),
    arr([-3.9, 3.0], [-3.9, 4.3], 'accent', 'slide', 2.5),
    txt([-5.0, 6.4], '|[g₁, [g₁, g₂]]|', 'accent', 20), txt([-5.0, 5.6], '= 1 / (ℓ cos²φ)', 'accent', 20),
    ...axesP(CS_P, 'φ', 'rate', [2, 4, 6, 8], [0, 30, 60, 80], (v) => `${v}°`)),
  widget: () => skW(CS_P),
  truth: ({ l }) => skT(CS_P, csF(l)),
  reveal: ({ l }) => [...curveP(CS_P, csF(l), 0, 80, 'truth', 3, false, 60)],
  hints: ({ l }) => [
    [ring(CS_P.P(0, 1 / l), 0.5)],
    [note([4.5, 7.3], 'cos φ → 0 near 90°', 14)],
    [mark(CS_P.P(0, 1 / l), n(1 / l)), mark(CS_P.P(45, 2 / l), n(2 / l))],
    [mark(CS_P.P(60, Math.min(8, 4 / l)), n(4 / l))],
  ],
  misconceptions: [
    { test: (p) => p[p.length - 1]! < p[0]! + 1, hint: () => [note([4.5, 6.7], 'it grows without bound', 14)] },
  ],
}));

// ═════════════ nonholonomic.sphere-growth ═════════════
// Ball on a plate: r = (2, 3, 5), σ = (2, 1, 2).
interface SgI { k: number }
const SG_R = [2, 3, 5], SG_SIG = [2, 1, 2];
const SG_S: Stair = { o: [3.0, -2.4], c: 0.6, gap: 1.8 };
P.push(defineProbe<SgI, number>({
  id: 'nonholonomic.sphere-growth/new-at-level', concept: 'nonholonomic.sphere-growth', pattern: 'count', prompt: 'Rolling ball: how many new directions here?', difficulty: 3,
  promptFor: ({ k }) => `Rolling ball: how many new at level ${k}?`,
  generate: (r) => ({ k: r.pick([2, 3, 3, 3]) }),
  scene: ({ k }) => scene2([-4.6, -3.4, 9.6, 3.6],
    seg([-4.2, -1.0], [0.8, -1.0], 'fixed', 3), circ([-1.7, 0.2], 1.2, 'given', true), seg([-1.7, 0.2], [-1.0, 1.0], 'given', 1.5), pt([-1.7, -1.0], 'accent', undefined, 6),
    txt([-1.7, -1.6], 'x, y + 3 angles', 'fixed', 14), txt([-1.7, 2.6], 'q ∈ ℝ⁵', 'accent', 22),
    ...stairAxis(SG_S, 3),
    ...[0, 1, 2].flatMap((j) => j < k - 1 ? [...barCells(SG_S, j, SG_R[j]!), txt(addP(barTop(SG_S, j, SG_R[j]!), [0, 0.3]), String(SG_R[j]), 'given', 15)] : j === k - 1 ? [...barCells(SG_S, j, j > 0 ? SG_R[j - 1]! : 0), txt(addP(barTop(SG_S, j, j > 0 ? SG_R[j - 1]! : 0), [0, 0.4]), '+ ?', 'ghost', 20)] : []),
    rect(barX(SG_S, 2) + 0.9, SG_S.o[1], barX(SG_S, 2) + 1.3, SG_S.o[1] + 5 * SG_S.c, 'fixed', false, 1, true), txt([barX(SG_S, 2) + 1.1, SG_S.o[1] + 5 * SG_S.c + 0.3], '5', 'fixed', 13)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ k }) => SG_SIG[k - 1]!,
  reveal: ({ k }) => [...barCells(SG_S, k - 1, SG_R[k - 1]!, 'truth', k > 1 ? SG_R[k - 2]! : 0, false), truthText([6.5, 3.2], `σ = (2, 1, 2)`, 20)],
  hints: ({ k }) => {
    const prev = k > 1 ? SG_R[k - 2]! : 0;
    return [
      [ring(barTop(SG_S, k - 1, prev), 0.5)],
      [note([6.5, 3.2], k === 3 ? '[g₁,[g₁,g₂]], [g₂,[g₁,g₂]]' : '[g₁, g₂] only', 14)],
      [note([6.5, 2.6], `at most ${5 - prev} left`, 14)],
      [note([6.5, 2.0], k === 3 ? 'κ = 3: full at 3' : 'one bracket: new', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => k === 3 && p === 1, hint: () => [note([2, 3.35], 'both level-3 brackets are new', 14)] },
    { test: (p, { k }) => p === SG_R[k - 1]!, hint: () => [note([2, 3.35], 'new ones, not the total', 14)] },
  ],
}));

type SysK = 'disk' | 'ball' | 'car' | 'hopper';
const SYS_R: Record<SysK, number[]> = { disk: [2, 3, 4], ball: [2, 3, 5], car: [2, 3, 4], hopper: [2, 3, 3] };
function sysIcon(k: SysK, c: V2, s = 1, role: Role = 'given'): El2[] {
  switch (k) {
    case 'disk': return [seg(addP(c, [-0.9 * s, -0.75 * s]), addP(c, [0.9 * s, -0.75 * s]), 'fixed', 2), { k: 'polyline', pts: Array.from({ length: 25 }, (_, j) => addP(c, [0.22 * s * Math.cos((j / 24) * 2 * Math.PI), 0.75 * s * Math.sin((j / 24) * 2 * Math.PI)])), closed: true, fill: true, role, width: 2 }];
    case 'ball': return [seg(addP(c, [-0.9 * s, -0.75 * s]), addP(c, [0.9 * s, -0.75 * s]), 'fixed', 2), circ(c, 0.72 * s, role, true)];
    case 'car': return carEls({ x: c[0] - 0.5 * s, y: c[1], t: 0 }, 20 * D, role, 1.0 * s, 0.9 * s);
    case 'hopper': return hopperEls(addP(c, [0, 0.35 * s]), 0, 15 * D, 0.4, role, 0.6 * s);
  }
}
interface ScI { a: SysK; b: SysK; order: ('a' | 'b' | 'same')[] }
const scGain = (k: SysK) => SYS_R[k][2]! - SYS_R[k][1]!;
const SC_SA: Stair = { o: [-5.6, -2.6], c: 0.5, gap: 1.2 }, SC_SB: Stair = { o: [2.4, -2.6], c: 0.5, gap: 1.2 };
P.push(defineProbe<ScI, number>({
  id: 'nonholonomic.sphere-growth/compare-level-3', concept: 'nonholonomic.sphere-growth', pattern: 'pick-picture', prompt: 'Which gains more new directions at level 3?', difficulty: 3,
  generate: (r) => {
    const pairs: [SysK, SysK][] = [['disk', 'ball'], ['ball', 'car'], ['ball', 'hopper'], ['ball', 'disk'], ['car', 'ball'], ['disk', 'car'], ['car', 'hopper'], ['disk', 'hopper']];
    const [a, b] = r.pick(pairs);
    return { a, b, order: perm(r, ['a', 'b', 'same'] as const) };
  },
  scene: ({ a, b }) => scene2([-7.4, -3.8, 7.4, 3.4],
    ...sysIcon(a, [-6.2, 2.1], 1.0), txt([-4.6, 2.1], a, 'given', 18),
    ...sysIcon(b, [1.8, 2.1], 1.0), txt([3.4, 2.1], b, 'given', 18),
    ...stairAxis(SC_SA, 3), ...stairAxis(SC_SB, 3),
    ...SYS_R[a].flatMap((h, j) => [...barCells(SC_SA, j, h), txt(addP(barTop(SC_SA, j, h), [0, 0.28]), String(h), 'given', 14)]),
    ...SYS_R[b].flatMap((h, j) => [...barCells(SC_SB, j, h), txt(addP(barTop(SC_SB, j, h), [0, 0.28]), String(h), 'given', 14)])),
  widget: ({ a, b, order }) => ({ k: 'choice', options: order.map((o) => o === 'same' ? textCard('same gain', 22) : card([-2.2, -1.2, 2.2, 1.6], ...sysIcon(o === 'a' ? a : b, [0, 0.4], 1.1), txt([0, -0.9], o === 'a' ? a : b, 'given', 20))) }),
  truth: ({ a, b, order }) => at(order, scGain(a) > scGain(b) ? 'a' : scGain(b) > scGain(a) ? 'b' : 'same'),
  reveal: ({ a, b }) => [
    ...barCells(SC_SA, 2, SYS_R[a][2]!, 'truth', SYS_R[a][1]!, false), ...barCells(SC_SB, 2, SYS_R[b][2]!, 'truth', SYS_R[b][1]!, false),
    truthText([-3.4, 3.1], `σ₃ = ${scGain(a)}`, 18), truthText([4.6, 3.1], `σ₃ = ${scGain(b)}`, 18),
  ],
  hints: ({ a, b }) => [
    [ring(barTop(SC_SA, 2, SYS_R[a][2]!), 0.4), ring(barTop(SC_SB, 2, SYS_R[b][2]!), 0.4)],
    [note([0, -3.5], 'σ₃ = r₃ − r₂', 15)],
    [seg([barX(SC_SA, 1) - 0.3, SC_SA.o[1] + SYS_R[a][1]! * 0.5], [barX(SC_SA, 2) + 0.4, SC_SA.o[1] + SYS_R[a][1]! * 0.5], 'hint', 2, true), seg([barX(SC_SB, 1) - 0.3, SC_SB.o[1] + SYS_R[b][1]! * 0.5], [barX(SC_SB, 2) + 0.4, SC_SB.o[1] + SYS_R[b][1]! * 0.5], 'hint', 2, true)],
    [note([-3.4, -3.5], `${a}: ${SYS_R[a][2]} − ${SYS_R[a][1]}`, 14)],
  ],
  misconceptions: [
    { test: (p, { a, b, order }) => order[p] === 'same' && scGain(a) !== scGain(b), hint: () => [note([0, 3.2], 'compare the level-3 rises', 14)] },
    { test: (p, { a, b, order }) => order[p] !== 'same' && scGain(a) === scGain(b), hint: () => [note([0, 3.2], 'both rise by the same', 14)] },
  ],
}));

// ═════════════ Lie products as trees ═════════════
type Tree = number | [Tree, Tree];
const tLen = (t: Tree): number => (typeof t === 'number' ? 1 : tLen(t[0]) + tLen(t[1]));
const tDepth = (t: Tree): number => (typeof t === 'number' ? 0 : 1 + Math.max(tDepth(t[0]), tDepth(t[1])));
const tStr = (t: Tree): string => (typeof t === 'number' ? `g${sub(t)}` : `[${tStr(t[0])}, ${tStr(t[1])}]`);
function tRand(r: Rng, L: number, m = 2): Tree {
  if (L === 1) return r.int(1, m);
  if (L === 2) { const a = r.int(1, m); let b = r.int(1, m); if (b === a) b = (a % m) + 1; return r() < 0.7 ? [Math.min(a, b), Math.max(a, b)] : [a, b]; }
  const a = r() < 0.6 ? 1 : r.int(1, L - 1);
  return [tRand(r, a, m), tRand(r, L - a, m)];
}
/** A tree drawing: leaves on y0 spaced dx from x0; each node at its height. */
function treeEls(t: Tree, x0: number, y0: number, dx = 1.4, dy = 0.8, role: Role = 'hint'): El2[] {
  const out: El2[] = []; let leaf = 0;
  const go = (s: Tree): { p: V2; h: number } => {
    if (typeof s === 'number') { const p: V2 = [x0 + leaf++ * dx, y0]; out.push(txt(addP(p, [0, -0.35]), `g${sub(s)}`, role, 16), pt(p, role, undefined, 5)); return { p, h: 0 }; }
    const a = go(s[0]), b = go(s[1]), h = Math.max(a.h, b.h) + 1, p: V2 = [(a.p[0] + b.p[0]) / 2, y0 + h * dy];
    out.push(seg(p, a.p, role, 2), seg(p, b.p, role, 2), pt(p, role, undefined, 4));
    return { p, h };
  };
  go(t);
  return out;
}

// ═════════════ nonholonomic.lie-product-length ═════════════
interface LlI { t: Tree }
P.push(defineProbe<LlI, number>({
  id: 'nonholonomic.lie-product-length/count-length', concept: 'nonholonomic.lie-product-length', pattern: 'count', prompt: 'What is the length of this product?', difficulty: 1,
  generate: (r) => {
    for (let tries = 0; tries < 30; tries++) { const t = tRand(r, r.int(3, 6)); if (tDepth(t) !== tLen(t) - 1 || r() < 0.5) return { t }; }
    return { t: [1, [2, [1, 2]]] };
  },
  scene: ({ t }) => scene2([-1.2, -4.0, 9.6, 3.2], txt([4.2, 2.3], tStr(t), 'given', 30), txt([4.2, 1.2], `ℓ = ?`, 'accent', 22)),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ t }) => tLen(t),
  reveal: ({ t }) => [...treeEls(t, 4.2 - ((tLen(t) - 1) * 1.4) / 2, -3.3, 1.4, 0.7, 'truth'), truthText([7.8, 1.2], `ℓ = ${tLen(t)}`, 22)],
  hints: ({ t }) => [
    [box([4.2, 2.3], Math.min(10, tStr(t).length * 0.27 + 0.6), 0.9)],
    [note([0.6, 1.2], 'ℓ(gᵢ) = 1', 16)],
    [note([0.6, 0.5], 'ℓ([A, B]) = ℓ(A) + ℓ(B)', 15)],
    [...treeEls(t, 4.2 - ((tLen(t) - 1) * 1.4) / 2, -3.3, 1.4, 0.7, 'hint').filter((e) => e.k !== 'text')],
  ],
  misconceptions: [
    { test: (p, { t }) => p === tLen(t) - 1, hint: () => [note([4.2, -0.2], 'count the g’s, not brackets', 14)] },
    { test: (p, { t }) => p === tDepth(t) && tDepth(t) !== tLen(t) - 1, hint: () => [note([4.2, -0.2], 'both sides add up', 14)] },
  ],
}));

interface LpI { T: number; ts: Tree[] }
P.push(defineProbe<LpI, number[]>({
  id: 'nonholonomic.lie-product-length/pick-length', concept: 'nonholonomic.lie-product-length', pattern: 'pick-picture', prompt: 'Pick every product of this length.', difficulty: 2,
  promptFor: ({ T }) => `Pick every product of length ${T}.`,
  generate: (r) => {
    const T = r.pick([3, 4]), hits = r.int(1, 2), ts: Tree[] = [];
    const others = T === 3 ? [2, 4, 5] : [2, 3, 5];
    for (let k = 0; k < hits; k++) ts.push(tRand(r, T));
    while (ts.length < 4) ts.push(tRand(r, r.pick(others)));
    return { T, ts: r.shuffle(ts) };
  },
  scene: ({ T }) => scene2([-5, -2.6, 5, 2.6],
    txt([0, 1.4], `length ${T}`, 'accent', 30),
    ...treeEls([1, 2], -0.7, -1.5, 1.4, 0.9, 'fixed'), txt([0, -2.3], '[g₁, g₂]: two leaves', 'fixed', 14)),
  widget: ({ ts }) => ({ k: 'pick', options: ts.map((t) => textCard(tStr(t), tLen(t) >= 5 ? 19 : 23)) }),
  truth: ({ T, ts }) => ts.map((t, k) => (tLen(t) === T ? k : -1)).filter((k) => k >= 0),
  reveal: ({ T }) => [truthText([0, 0.5], `${T} generators`, 20)],
  hints: ({ T }) => [
    [box([0, 1.4], 3.6, 1.0)],
    [note([3.0, 0.4], 'count the g’s', 15)],
    [note([-3.0, 0.4], 'ignore the brackets', 15)],
    [...treeEls(T === 3 ? [1, [1, 2]] : [2, [1, [1, 2]]], 2.0, -1.8, 0.7, 0.45, 'hint').filter((e) => e.k !== 'text'), note([3.2, 0.9], `${T} leaves`, 14)],
  ],
  misconceptions: [
    { test: (p, { T, ts }) => p.some((k) => tDepth(ts[k]!) === T - 1 && tLen(ts[k]!) !== T), hint: () => [note([0, 2.35], 'depth is not length', 14)] },
    { test: (p, { T, ts }) => p.some((k) => tLen(ts[k]!) === T + 1), hint: () => [note([0, 2.35], 'one generator too many', 14)] },
  ],
}));

// ═════════════ nonholonomic.nilpotent-lie-algebra ═════════════
// g₁ = (1, 0, 0) = ∂ₓ, g₂ = (0, 1, c xᵏ): ad_{g₁}^j g₂ = (0, 0, c k!/(k−j)! x^{k−j}); [g₂, ·] = 0 on these.
interface NoI { k: number; c: number }
P.push(defineProbe<NoI, number>({
  id: 'nonholonomic.nilpotent-lie-algebra/order', concept: 'nonholonomic.nilpotent-lie-algebra', pattern: 'count', prompt: 'How long is the longest nonzero bracket?', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 2, 3]), c: r.pick([1, 2, 3]) }),
  scene: ({ k, c }) => scene2([-5.2, -3.4, 5.2, 3.0],
    txt([-2.4, 2.2], 'g₁ = (1, 0, 0)', 'given', 24), txt([2.4, 2.2], `g₂ = (0, 1, ${poww(c, k)})`, 'given', 24),
    ...['g₂', '[g₁, g₂]', '[g₁, [g₁, g₂]]', '…'].map((s0, j) => txt([-3.9 + j * 2.6, 0.6], s0, 'fixed', 16)),
    ...[0, 1, 2].map((j) => arr([-3.4 + j * 2.6 + (j === 0 ? 0 : 0.6), 0.6], [-2.6 + j * 2.6 + (j === 2 ? 0.2 : 0), 0.6], 'fixed', undefined, 1.5))),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k }) => k + 1,
  reveal: ({ k, c }) => [truthText([0, -2.4], `ℓ = ${k + 1}: z = ${ifZ(c, k, k)(1)}, then 0`, 20)],
  hints: ({ k, c }) => [
    [box([2.4, 2.2], 4.4, 0.9)],
    [note([0, -1.3], '[g₁, ·]: z ↦ d/dx', 15)],
    [note([0, -1.9], '[g₂, ·] = 0 here', 15)],
    [note([-3.9, -0.1], poww(c, k), 16), note([-1.3, -0.1], k === 1 ? String(c) : poww(c * k, k - 1), 16)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([0, -2.9], 'count g₂ in the length too', 14)] },
    { test: (p, { k }) => p === k + 2, hint: () => [note([0, -2.9], 'a constant z: next one is 0', 14)] },
  ],
}));

interface NpI { ids: number[] }
const NP_POOL: { g1: string; g2: string; nil: boolean }[] = [
  { g1: '(1, 0, 0)', g2: '(0, 1, x)', nil: true },
  { g1: '(1, 0, 0)', g2: '(0, 1, x²)', nil: true },
  { g1: '(1, 0, 0)', g2: '(0, 1, x³)', nil: true },
  { g1: '(1, 0, 0)', g2: '(0, x, 0)', nil: true },
  { g1: '(1, 0, 0)', g2: '(0, 1, eˣ)', nil: false },
  { g1: '(1, 0, 0)', g2: '(0, 1, sin x)', nil: false },
  { g1: '(cos θ, sin θ, 0)', g2: '(0, 0, 1)', nil: false },
  { g1: '(1, 0, 0)', g2: '(0, cos x, sin x)', nil: false },
];
P.push(defineProbe<NpI, number[]>({
  id: 'nonholonomic.nilpotent-lie-algebra/pick-nilpotent', concept: 'nonholonomic.nilpotent-lie-algebra', pattern: 'pick-picture', prompt: 'Pick every pair that generates a nilpotent algebra.', difficulty: 3,
  generate: (r) => {
    const yes = r.int(1, 3), nil = r.shuffle([0, 1, 2, 3]).slice(0, yes), no = r.shuffle([4, 5, 6, 7]).slice(0, 4 - yes);
    return { ids: r.shuffle([...nil, ...no]) };
  },
  scene: () => scene2([-5, -2.6, 5, 2.6],
    txt([0, 1.8], '[g₁, [g₁, … [g₁, g₂]]]', 'given', 24), arr([0, 1.2], [0, 0.3], 'fixed', undefined, 2), txt([0, -0.2], '0 eventually?', 'accent', 22),
    txt([0, -1.5], 'nilpotent: every long', 'fixed', 14), txt([0, -2.0], 'product vanishes', 'fixed', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card([-2.4, -1.2, 2.4, 1.2], txt([0, 0.45], `g₁ = ${NP_POOL[j]!.g1}`, 'given', 17), txt([0, -0.45], `g₂ = ${NP_POOL[j]!.g2}`, 'given', 17))) }),
  truth: ({ ids }) => ids.map((j, k) => (NP_POOL[j]!.nil ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([3.4, 0.6], 'polynomials die out', 16)],
  hints: () => [
    [box([0, 1.8], 6.2, 0.9)],
    [note([-3.4, 0.6], 'with ∂ₓ: z ↦ d/dx', 14)],
    [note([3.4, 0.6], 'x³ → 3x² → 6x → 6 → 0', 14)],
    [note([3.4, -0.6], 'eˣ, sin x: never 0', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !NP_POOL[ids[k]!]!.nil), hint: () => [note([0, 2.45], 'eˣ, sin, cos never die out', 14)] },
    { test: (p, { ids }) => ids.some((j, k) => NP_POOL[j]!.nil && !p.includes(k)), hint: () => [note([0, 2.45], 'xᵏ dies after k steps', 14)] },
  ],
}));

// ═════════════ nonholonomic.philip-hall-basis ═════════════
interface PbI { pairs: [number, number][] }
P.push(defineProbe<PbI, number[]>({
  id: 'nonholonomic.philip-hall-basis/pick-length-2', concept: 'nonholonomic.philip-hall-basis', pattern: 'pick-picture', prompt: 'Pick every product a Hall basis keeps.', difficulty: 2,
  generate: (r) => {
    const all: [number, number][] = [];
    for (let i = 1; i <= 3; i++) for (let j = 1; j <= 3; j++) all.push([i, j]);
    for (let tries = 0; tries < 40; tries++) {
      const pick = r.shuffle([...all]).slice(0, 4), good = pick.filter(([i, j]) => i < j).length;
      if (good >= 1 && good <= 3 && (pick.some(([i, j]) => i === j) || r() < 0.4)) return { pairs: pick };
    }
    return { pairs: [[1, 2], [2, 1], [1, 1], [2, 3]] };
  },
  scene: () => scene2([-5, -2.4, 5, 2.4],
    txt([0, 1.3], 'g₁ < g₂ < g₃', 'given', 32), txt([0, 0.2], 'generators, in order', 'fixed', 15), txt([0, -1.2], 'length 2: [A, B]', 'accent', 20)),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([i, j]) => textCard(`[g${sub(i)}, g${sub(j)}]`, 26)) }),
  truth: ({ pairs }) => pairs.map(([i, j], k) => (i < j ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -2.0], 'keep A < B', 20)],
  hints: () => [
    [box([0, 1.3], 5.0, 1.0)],
    [note([-3.2, -2.0], '[A, A] = 0', 16)],
    [note([3.2, -2.0], '[B, A] = −[A, B]', 16)],
    [note([0, -2.0], 'one per pair', 15)],
  ],
  misconceptions: [
    { test: (p, { pairs }) => p.some((k) => pairs[k]![0] === pairs[k]![1]), hint: () => [note([0, 2.2], '[A, A] = 0: drop it', 14)] },
    { test: (p, { pairs }) => p.some((k) => pairs[k]![0] > pairs[k]![1]), hint: () => [note([0, 2.2], '[g₂, g₁] repeats [g₁, g₂]', 14)] },
  ],
}));

type Verdict = 'pass' | 'order' | 'left' | 'inner';
const V_TXT: Record<Verdict, string> = { pass: 'passes ✓', order: 'order fails', left: 'left factor fails', inner: 'inner not Hall' };
interface PvI { v: Verdict; t: Tree; order: Verdict[] }
function hallCand(r: Rng, v: Verdict): Tree {
  switch (v) {
    case 'pass': return r.pick<Tree>([[1, [1, 2]], [2, [1, 2]], [3, [1, 2]], [1, [1, 3]], [2, [1, 3]], [3, [1, 3]], [2, [2, 3]], [3, [2, 3]]]);
    case 'left': return [1, [2, 3]];
    case 'order': return r.pick<Tree>([[[1, 2], 1], [[1, 2], 2], [[1, 3], 2], [[2, 3], 1], [[1, 2], 3]]);
    case 'inner': return r.pick<Tree>([[1, [2, 1]], [3, [2, 1]], [2, [3, 1]], [1, [3, 2]]]);
  }
}
const HALL_LIST = ['g₁', 'g₂', 'g₃', '[g₁, g₂]', '[g₁, g₃]', '[g₂, g₃]'];
P.push(defineProbe<PvI, number>({
  id: 'nonholonomic.philip-hall-basis/verdict', concept: 'nonholonomic.philip-hall-basis', pattern: 'pick-picture', prompt: 'Does this product pass the Hall rules?', difficulty: 3,
  generate: (r) => { const v = r.pick(['pass', 'pass', 'order', 'left', 'inner'] as Verdict[]); return { v, t: hallCand(r, v), order: perm(r, ['pass', 'order', 'left', 'inner'] as Verdict[]) }; },
  scene: ({ t }) => {
    const [X, Y] = t as [Tree, Tree];
    return scene2([-6.4, -3.2, 6.4, 3.0],
      ...HALL_LIST.flatMap((s, k): El2[] => [txt([-5.2 + k * 2.1, 2.4], s, 'given', 18), ...(k < 5 ? [txt([-4.15 + k * 2.1, 2.4], '<', 'fixed', 18)] : [])]),
      txt([0, 1.6], 'ordered basis', 'fixed', 13),
      txt([0, 0.3], tStr(t), 'given', 34),
      txt([-2.2, -1.4], `X = ${tStr(X)}`, 'accent', 18), txt([2.2, -1.4], `Y = ${tStr(Y)}`, 'accent', 18),
      txt([0, -2.4], '[X, Y]', 'fixed', 15));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((v) => textCard(V_TXT[v], 22)) }),
  truth: ({ v, order }) => at(order, v),
  reveal: ({ v }) => [truthText([0, -2.9], V_TXT[v], 20)],
  hints: ({ t }) => [
    [box([0, 0.3], tStr(t).length * 0.3 + 0.6, 1.0)],
    [note([-4.4, -2.4], 'Y in list?', 15)],
    [note([4.4, -2.4], 'X < Y?', 15)],
    [note([4.4, -2.9], 'left of Y ≤ X?', 15)],
  ],
  misconceptions: [
    { test: (p, { v, order }) => order[p] === 'pass' && v !== 'pass', hint: () => [note([0, -2.9], 'check all three rules', 14)] },
    { test: (p, { v, order }) => v === 'pass' && order[p] === 'left', hint: () => [note([0, -2.9], 'left of Y ≤ X: fine', 14)] },
  ],
}));

// ═════════════ nonholonomic.philip-hall-construction ═════════════
interface PcI { m: number }
const pcAt = (m: number, i: number): V2 => mulP(u(90 - (360 * i) / m), 2.0);
P.push(defineProbe<PcI, number>({
  id: 'nonholonomic.philip-hall-construction/length-2-count', concept: 'nonholonomic.philip-hall-construction', pattern: 'count', prompt: 'How many length-2 Hall elements?', difficulty: 2,
  promptFor: ({ m }) => `${m} generators: how many length-2 elements?`,
  generate: (r) => ({ m: r.pick([3, 3, 4, 5]) }),
  scene: ({ m }) => scene2([-5.2, -3.0, 5.2, 3.0],
    circ([0, 0], 2.0, 'fixed', false, true, 1),
    ...Array.from({ length: m }, (_, i) => [pt(pcAt(m, i), 'given', undefined, 9), txt(mulP(pcAt(m, i), 1.25), `g${sub(i + 1)}`, 'given', 20)]).flat(),
    txt([3.9, 2.4], '[gᵢ, gⱼ] ?', 'accent', 20)),
  widget: () => ({ k: 'count', max: 25, start: 0 }),
  truth: ({ m }) => (m * (m - 1)) / 2,
  reveal: ({ m }) => {
    const out: El2[] = [];
    for (let i = 0; i < m; i++) for (let j = i + 1; j < m; j++) out.push(seg(pcAt(m, i), pcAt(m, j), 'truth', 2.5));
    return [...out, truthText([3.9, -2.4], `${m}·${m - 1}/2 = ${(m * (m - 1)) / 2}`, 20)];
  },
  hints: ({ m }) => [
    Array.from({ length: m }, (_, i) => ring(pcAt(m, i), 0.4)),
    [note([-3.9, 2.4], 'pairs: i < j', 15)],
    [note([-3.9, -2.4], `fewer than ${m * m}`, 15)],
    [...Array.from({ length: m - 1 }, (_, j) => seg(pcAt(m, 0), pcAt(m, j + 1), 'hint', 2)), note([3.9, -2.4], `from g₁: ${m - 1}`, 15)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === m * m, hint: () => [note([0, 2.8], '[gᵢ, gᵢ] = 0, and order', 14)] },
    { test: (p, { m }) => p === m * (m - 1), hint: () => [note([0, 2.8], '[gⱼ, gᵢ] = −[gᵢ, gⱼ]', 14)] },
    { test: (p, { m }) => p === m, hint: () => [note([0, 2.8], 'pairs, not single generators', 14)] },
  ],
}));

interface PgI { m: number }
const pgCols = (m: number): [number, number][] => { const o: [number, number][] = []; for (let i = 1; i <= m; i++) for (let j = i + 1; j <= m; j++) o.push([i, j]); return o; };
const PG_X = (c: number) => -3.2 + c * 1.9, PG_Y = (k: number) => 1.2 - k * 1.0;
P.push(defineProbe<PgI, number>({
  id: 'nonholonomic.philip-hall-construction/length-3-grid', concept: 'nonholonomic.philip-hall-construction', pattern: 'count', prompt: 'How many length-3 Hall elements?', difficulty: 3,
  promptFor: ({ m }) => `${m} generators: how many of length 3?`,
  generate: (r) => ({ m: r.pick([2, 3, 3, 4]) }),
  scene: ({ m }) => {
    const cols = pgCols(m);
    return scene2([-6.6, -3.4, 8.4, 3.2],
      txt([0.5, 2.8], '[g_k, [gᵢ, gⱼ]]', 'accent', 22),
      ...cols.map(([i, j], c) => txt([PG_X(c), 2.0], `[g${sub(i)}, g${sub(j)}]`, 'given', 16)),
      ...Array.from({ length: m }, (_, k) => txt([-5.0, PG_Y(k)], `g${sub(k + 1)}`, 'given', 18)),
      ...cols.flatMap((_, c) => Array.from({ length: m }, (__, k) => rect(PG_X(c) - 0.8, PG_Y(k) - 0.4, PG_X(c) + 0.8, PG_Y(k) + 0.4, 'fixed', false, 1.2))));
  },
  widget: () => ({ k: 'count', max: 24, start: 0 }),
  truth: ({ m }) => (m ** 3 - m) / 3,
  reveal: ({ m }) => [...pgCols(m).flatMap(([i], c) => Array.from({ length: m }, (_, k) => k + 1 >= i ? [txt([PG_X(c), PG_Y(k)], '✓', 'truth', 20)] : []).flat()), truthText([6.6, -2.6], `= ${(m ** 3 - m) / 3}`, 22)],
  hints: ({ m }) => {
    const cols = pgCols(m);
    return [
      [box([PG_X((cols.length - 1) / 2), PG_Y((m - 1) / 2)], cols.length * 1.9 + 0.3, m * 1.0 + 0.3)],
      [note([6.6, 1.6], 'keep if gᵢ ≤ g_k', 15)],
      [note([6.6, 0.9], `row g${sub(m)}: all ${cols.length}`, 15)],
      cols.map(([i], c) => note([PG_X(c), PG_Y(0)], i <= 1 ? '✓' : '✗', 26)),
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === m * pgCols(m).length && m > 2, hint: () => [note([6.6, -1.2], 'Jacobi drops some', 14)] },
    { test: (p, { m }) => p === pgCols(m).reduce((s, [i]) => s + (m - i), 0), hint: () => [note([6.6, -1.2], 'gᵢ = g_k is kept', 14)] },
  ],
}));

// ═════════════ nonholonomic.sphere-on-sphere ═════════════
const INF = 99;
function ballPair(rho: number, c: V2, s: number, role: Role = 'given', labels = true): El2[] {
  const top: V2 = addP(c, [0, rho >= INF ? s : (rho + 1) * s]);
  return [
    ...(rho >= INF ? [seg(addP(c, [-2.2 * s, 0]), addP(c, [2.2 * s, 0]), 'fixed', 3)] : [circ(c, rho * s, 'fixed', true)]),
    circ(top, s, role, true), pt(addP(c, [0, rho >= INF ? 0 : rho * s]), 'accent', undefined, 5),
    ...(labels ? [txt(addP(top, [0, 0]), '1', role, 14)] : []),
  ];
}
interface SpI { rhos: number[] }
const rhoTxt = (r: number) => (r >= INF ? 'plane' : `ρ = ${n(r)}`);
P.push(defineProbe<SpI, number[]>({
  id: 'nonholonomic.sphere-on-sphere/pick-controllable', concept: 'nonholonomic.sphere-on-sphere', pattern: 'pick-picture', prompt: 'Pick every pair that is controllable.', difficulty: 3,
  generate: (r) => {
    const others = r.shuffle([0.5, 1.5, 2, 3, INF]);
    const rhos = r() < 0.75 ? [1, ...others.slice(0, 3)] : others.slice(0, 4);
    return { rhos: r.shuffle(rhos) };
  },
  scene: () => scene2([-5, -3.4, 5, 3.4],
    ...ballPair(1.6, [-1.5, -1.6], 1.0, 'given', false), txt([-1.5, -1.6], 'radius ρ', 'fixed', 15), txt([-1.5, 1.0], 'unit ball', 'given', 14),
    txt([2.9, 1.6], 'rolls on it:', 'fixed', 14), txt([2.9, 1.0], 'no slip/spin', 'fixed', 14), txt([2.9, -0.2], '5 states', 'accent', 18)),
  widget: ({ rhos }) => ({ k: 'pick', options: rhos.map((rho) => {
    const s = rho >= INF ? 0.9 : Math.min(0.9, 3.5 / (2 * rho + 2));
    const base: V2 = [0, rho >= INF ? -1.1 : -1.55 + rho * s];
    return card([-2.6, -2.3, 2.6, 2.2], ...ballPair(rho, base, s), txt([0, -1.95], rhoTxt(rho), 'given', 18));
  }) }),
  truth: ({ rhos }) => rhos.map((r0, k) => (r0 === 1 ? -1 : k)).filter((k) => k >= 0),
  reveal: () => [truthText([2.9, -1.2], 'all but ρ = 1', 20)],
  hints: () => [
    [ring([-1.5, 0], 0.35)],
    [note([2.9, -0.8], 'compare the radii', 15)],
    [note([2.9, -1.4], 'one ratio fails', 15)],
    [note([2.9, -2.0], 'equal: mirror paths', 15)],
  ],
  misconceptions: [
    { test: (p, { rhos }) => p.some((k) => rhos[k] === 1), hint: () => [note([0, 3.1], 'equal radii lose a direction', 14)] },
    { test: (p, { rhos }) => rhos.some((r0, k) => r0 !== 1 && !p.includes(k)), hint: () => [note([0, 3.1], 'unequal radii all work', 14)] },
  ],
}));

interface SrI { start: number }
P.push(defineProbe<SrI, number>({
  id: 'nonholonomic.sphere-on-sphere/slide-rho', concept: 'nonholonomic.sphere-on-sphere', pattern: 'place-point', prompt: 'Slide ρ to where controllability fails.', difficulty: 2,
  generate: (r) => ({ start: r.pick([0.2, 3]) }),
  scene: () => scene2([-0.5, -0.9, 6.4, 3.4],
    { k: 'numberline', from: 0, to: 3, step: 0.5, role: 'fixed' }, txt([1.5, -0.6], 'radius ratio ρ', 'fixed', 14),
    txt([1.5, 3.0], 'ball on ball', 'given', 16), txt([1.5, 2.4], 'rank of brackets?', 'fixed', 14)),
  widget: ({ start }) => ({ k: 'value', min: 0.2, max: 3, step: 0.1, start, display: 'numberline' }),
  truth: () => 1,
  live: (_i, p) => ballPair(p, [4.8, 0.4], 0.38, 'pred', false),
  reveal: () => [truthPoint([1, 0], 'ρ = 1'), ...ballPair(1, [4.8, 0.4], 0.38, 'truth', false)],
  hints: () => [
    [ring([4.8, 1.2], 0.5)],
    [note([1.5, 1.8], 'compare the radii', 15)],
    [{ k: 'interval', a: 0.6, b: 1.4, y: 0, role: 'hint' }],
    [note([1.5, 1.2], 'equal: mirror paths', 15)],
  ],
  misconceptions: [
    { test: (p) => p >= 2.5, hint: () => [note([1.5, 1.2], 'big ball ≈ plane: fine', 14)] },
    { test: (p) => p <= 0.5, hint: () => [note([1.5, 1.2], 'small bottom ball still works', 14)] },
  ],
}));

// ═════════════ nonholonomic.car-trailers ═════════════
// Car driving straight: hitch angle α obeys α' = ∓ sin α / d per unit distance (− forward, + backing up).
interface HtI { a0: number; d: number; fwd: boolean; side: number }
const HT_P = mkPlot(0, 6, 0, 180, 5.4, 8, 0, 0);
const htA = ({ a0, d, fwd }: HtI) => (s: number) => (2 * Math.atan(Math.tan((a0 * D) / 2) * Math.exp((fwd ? -1 : 1) * s / d))) / D;
const HT_CAR: Pz = { x: -6.0, y: 3.0, t: 0 };
P.push(defineProbe<HtI, number[]>({
  id: 'nonholonomic.car-trailers/hitch-angle', concept: 'nonholonomic.car-trailers', pattern: 'sketch-curve', prompt: 'Car drives straight. Sketch the hitch angle.', difficulty: 3,
  promptFor: ({ fwd }) => (fwd ? 'Car pulls straight ahead. Sketch the hitch angle.' : 'Car backs straight up. Sketch the hitch angle.'),
  generate: (r) => ({ a0: r.pick([40, 50, 60, 70]), d: r.pick([1, 1.5]), fwd: r() < 0.55, side: r.sign() }),
  scene: (i) => {
    const [car, tr] = trainPoses(HT_CAR, [-i.side * i.a0 * D], 1.3 * i.d);
    return scene2([-10.2, -1.4, 9.4, 6.6],
      ...carEls(car!, 0, 'given', 1.4, 1), ...trailerEls(tr!, 1.3 * i.d, 'given'),
      arcE([car!.x, car!.y], 0.9, Math.min(180, 180 - i.side * i.a0), Math.max(180, 180 - i.side * i.a0), 'accent', 'α'),
      i.fwd ? arr([car!.x + 2.1, car!.y], [car!.x + 3.4, car!.y], 'accent', 'pull', 2.5) : arr([car!.x + 2.1, car!.y + 1.0], [car!.x + 0.8, car!.y + 1.0], 'accent', 'back up', 2.5),
      txt([-6.4, 0.2], `trailer d = ${n(i.d)}`, 'fixed', 14),
      ...axesP(HT_P, 'distance', 'α', [0, 90, 180], [0, 2, 4, 6], n, (v) => `${v}°`));
  },
  widget: () => skW(HT_P),
  truth: (i) => skT(HT_P, htA(i)),
  reveal: (i) => curveP(HT_P, htA(i), 0, 6, 'truth', 3, false, 50),
  hints: (i) => {
    const [car] = trainPoses(HT_CAR, [-i.side * i.a0 * D], 1.3 * i.d), f = htA(i);
    return [
      [ring([car!.x, car!.y], 0.5)],
      [note([-6.0, 5.6], i.fwd ? 'swings into line' : 'folds further', 14)],
      [mark(HT_P.P(0, i.a0), `${i.a0}°`), note(addP(HT_P.P(6, i.fwd ? 0 : 180), [-0.6, i.fwd ? 0.5 : -0.5]), i.fwd ? 'toward 0°' : 'toward 180°', 13)],
      [mark(HT_P.P(i.d, f(i.d)), `${n(f(i.d), 0)}°`)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(skV(HT_P, p, p.length - 1) - skV(HT_P, p, 0)) < 15, hint: () => [note([4, 6.3], 'the hitch angle changes', 14)] },
    { test: (p, { fwd }) => (fwd ? skV(HT_P, p, p.length - 1) > skV(HT_P, p, 0) + 15 : skV(HT_P, p, p.length - 1) < skV(HT_P, p, 0) - 15), hint: ({ fwd }) => [note([4, 6.3], fwd ? 'pulling straightens it' : 'backing up folds it', 14)] },
  ],
}));

interface CnI { N: number; ths: number[] }
P.push(defineProbe<CnI, number>({
  id: 'nonholonomic.car-trailers/state-count', concept: 'nonholonomic.car-trailers', pattern: 'count', prompt: 'How many states does this train have?', difficulty: 2,
  promptFor: ({ N }) => `Car with ${N} trailer${N > 1 ? 's' : ''}: how many states?`,
  generate: (r) => {
    const N = r.int(1, 4), ths: number[] = [];
    let t = 0;
    for (let k = 0; k < N; k++) { t += r.sign() * r.pick([10, 20, 25]) * D; ths.push(t); }
    return { N, ths };
  },
  scene: ({ N, ths }) => {
    const ps = trainPoses({ x: 6.0, y: 0, t: 0 }, ths, 1.7);
    return scene2([3.6 - 1.7 * N, -2.6, 8.8, 2.6], ...carEls(ps[0]!, 15 * D, 'given', 1.4, 1), ...ps.slice(1).flatMap((p) => trailerEls(p, 1.7)));
  },
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ N }) => N + 4,
  reveal: ({ N, ths }) => {
    const ps = trainPoses({ x: 6.0, y: 0, t: 0 }, ths, 1.7);
    return [truthText([6.7, 1.5], 'x, y, θ₀, φ', 16), ...ps.slice(1).map((p, k) => truthText([p.x + 0.4, p.y + 0.9], `θ${sub(k + 1)}`, 16)), truthText([6.2 - 0.85 * N, -2.2], `4 + ${N} = ${N + 4}`, 20)];
  },
  hints: ({ N, ths }) => {
    const ps = trainPoses({ x: 6.0, y: 0, t: 0 }, ths, 1.7);
    return [
      [ring([ps[0]!.x + 0.7, 0], 1.2)],
      [note([6.7, 1.6], 'car: x, y, θ, φ', 14)],
      [note([6.2 - 0.85 * N, -2.2], 'more than 4', 14)],
      [note([ps[1]!.x + 0.4, ps[1]!.y + 0.9], 'θ₁: its heading', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { N }) => p === N + 3, hint: ({ N }) => [note([6.2 - 0.85 * N, 2.2], 'the steering angle counts', 14)] },
    { test: (p, { N }) => p === 3 * (N + 1), hint: ({ N }) => [note([6.2 - 0.85 * N, 2.2], 'hitches fix each x, y', 14)] },
    { test: (p) => p === 2, hint: ({ N }) => [note([6.2 - 0.85 * N, 2.2], 'two inputs, but more states', 14)] },
  ],
}));

// ═════════════ nonholonomic.trailer-growth ═════════════
// σ = (2, 1, 1, …, 1): r_k = k + 1 until it reaches n = N + 4, so κ = N + 3.
interface TkI { N: number }
const TK_S: Stair = { o: [0.6, -2.8], c: 0.42, gap: 0.85 };
const tkR = (n0: number, k: number) => Math.min(k + 2, n0);
P.push(defineProbe<TkI, number>({
  id: 'nonholonomic.trailer-growth/kappa', concept: 'nonholonomic.trailer-growth', pattern: 'set-value', prompt: 'How many bracket levels fill every direction?', difficulty: 3,
  promptFor: ({ N }) => `${N} trailer${N === 1 ? '' : 's'}: how many levels, κ?`,
  generate: (r) => ({ N: r.int(0, 4) }),
  scene: ({ N }) => {
    const nn = N + 4, ps = trainPoses({ x: -2.6, y: 2.3, t: 0 }, Array(N).fill(0).map((_, k) => (k % 2 ? 12 : -12) * D), 1.3);
    return scene2([-7.6, -4.0, 9.0, 3.2],
      ...carEls(ps[0]!, 10 * D, 'given', 1.1, 0.8), ...ps.slice(1).flatMap((p) => trailerEls(p, 1.3)),
      txt([5.8, 2.6], `n = ${N} + 4 = ${nn}`, 'given', 18), txt([5.8, 1.9], 'σ = (2, 1, 1, …)', 'accent', 18),
      seg([TK_S.o[0] - 0.6, TK_S.o[1] + nn * TK_S.c], [barX(TK_S, 8) + 0.6, TK_S.o[1] + nn * TK_S.c], 'fixed', 1.5, true),
      txt([barX(TK_S, 8) + 1.3, TK_S.o[1] + nn * TK_S.c], `n = ${nn}`, 'fixed', 13),
      ...stairAxis(TK_S, 9));
  },
  widget: () => ({ k: 'value', min: 1, max: 9, step: 1, start: 1, display: 'slider' }),
  truth: ({ N }) => N + 3,
  live: ({ N }, p) => Array.from({ length: Math.round(p) }, (_, k) => barCells(TK_S, k, tkR(N + 4, k), 'pred', 0, false)).flat(),
  reveal: ({ N }) => [...Array.from({ length: N + 3 }, (_, k) => barCells(TK_S, k, tkR(N + 4, k), 'truth', 0, false)).flat(), truthText([5.8, 0.9], `κ = ${N + 3}`, 22)],
  hints: ({ N }) => [
    [box([5.8, 1.9], 3.6, 0.6)],
    [note([5.8, 1.2], '+1 per level', 15)],
    [note([5.8, 0.5], `between ${N + 1} and ${N + 4}`, 15)],
    [...barCells(TK_S, 0, 2, 'hint', 0, false), ...barCells(TK_S, 1, 3, 'hint', 0, false)],
  ],
  misconceptions: [
    { test: (p, { N }) => p === N + 4, hint: () => [note([2, -3.75], 'levels, not the rank', 14)] },
    { test: (p, { N }) => p > N + 4, hint: () => [note([2, -3.75], 'full rank stops the count', 14)] },
    { test: (p, { N }) => p === N + 2, hint: () => [note([2, -3.75], 'level 1 already gives 2', 14)] },
  ],
}));

type StairKind = 'right' | 'fast' | 'short' | 'over';
const stairOf = (kind: StairKind, n0: number): number[] => {
  const up = (to: number) => Array.from({ length: to - 1 }, (_, k) => k + 2);
  if (kind === 'right') return up(n0);
  if (kind === 'fast') { const o: number[] = []; for (let h = 2; h < n0; h += 2) o.push(h); o.push(n0); return o; }
  if (kind === 'short') return [...up(n0 - 1), n0 - 1];
  return up(n0 + 1);
};
function stairCard(r0: number[], n0: number): Scene2 {
  const S: Stair = { o: [0, 0], c: 0.3, gap: 0.55 };
  return card([-0.7, -0.6, 4.5, 2.9],
    seg([-0.4, 0], [barX(S, 6) + 0.3, 0], 'fixed', 1.5), seg([-0.4, n0 * S.c], [barX(S, 6) + 0.3, n0 * S.c], 'fixed', 1.2, true), txt([-0.45, n0 * S.c + 0.25], 'n', 'fixed', 13),
    ...r0.flatMap((h, k) => barCells(S, k, h, 'given', 0, true)),
    txt([1.9, -0.35], `r = ${tuple(r0)}`, 'given', 14));
}
interface TsI { N: number; order: StairKind[] }
P.push(defineProbe<TsI, number>({
  id: 'nonholonomic.trailer-growth/pick-staircase', concept: 'nonholonomic.trailer-growth', pattern: 'pick-picture', prompt: 'Which growth staircase fits this train?', difficulty: 3,
  generate: (r) => ({ N: r.int(1, 3), order: perm(r, ['right', 'fast', 'short', 'over'] as StairKind[]) }),
  scene: ({ N }) => {
    const ps = trainPoses({ x: 2.0, y: 0.6, t: 0 }, Array(N).fill(0).map((_, k) => (k % 2 ? 15 : -15) * D), 1.5);
    return scene2([-6.8, -2.4, 6.8, 2.4], ...carEls(ps[0]!, 12 * D, 'given', 1.2, 0.9), ...ps.slice(1).flatMap((p) => trailerEls(p, 1.5)),
      txt([-3.5, -1.6], `${N} trailer${N > 1 ? 's' : ''}`, 'given', 18), txt([3.0, -1.6], 'two inputs', 'fixed', 15));
  },
  widget: ({ N, order }) => ({ k: 'choice', options: order.map((kd) => stairCard(stairOf(kd, N + 4), N + 4)) }),
  truth: ({ order }) => at(order, 'right'),
  reveal: ({ N }) => [truthText([0, 1.9], `r = ${tuple(stairOf('right', N + 4))}`, 20)],
  hints: ({ N }) => [
    [ring([-3.5, -1.6], 1.1)],
    [note([0, 2.0], `n = ${N} + 4 states`, 15)],
    [note([0, -2.15], 'σ = (2, 1, 1, …)', 15)],
    [note([3.0, 2.0], 'must reach n', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'fast', hint: () => [note([0, 2.0], 'only one new per level', 14)] },
    { test: (p, { order }) => order[p] === 'short', hint: () => [note([0, 2.0], 'controllable: it reaches n', 14)] },
    { test: (p, { order }) => order[p] === 'over', hint: () => [note([0, 2.0], 'rank cannot pass n', 14)] },
  ],
}));

// ═════════════ nonholonomic.firetruck ═════════════
const FT_L1 = 2.2, FT_L0 = 1.2;
function fireEls(cab: Pz, th1: number, phi0: number, phi1: number, role: Role = 'given'): El2[] {
  const rear: Pz = { x: cab.x - FT_L1 * Math.cos(th1), y: cab.y - FT_L1 * Math.sin(th1), t: th1 };
  return [...carEls(cab, phi0, role, FT_L0, 0.9), ...trailerEls(rear, FT_L1, role, phi1)];
}
interface FcI { ask: 'inputs' | 'states'; th1: number; phi1: number }
P.push(defineProbe<FcI, number>({
  id: 'nonholonomic.firetruck/count', concept: 'nonholonomic.firetruck', pattern: 'count', prompt: 'Count the firetruck’s inputs or states.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'inputs' ? 'How many inputs does the firetruck have?' : 'How many states does the firetruck have?'),
  generate: (r) => ({ ask: r.pick(['inputs', 'states'] as const), th1: r.sign() * r.pick([10, 20]) * D, phi1: r.sign() * r.pick([20, 30]) * D }),
  scene: ({ th1, phi1 }) => {
    const rx = 0.8 - FT_L1 * Math.cos(th1), ry = -FT_L1 * Math.sin(th1), s = ry >= 0 ? 1 : -1;
    return scene2([-4.6, -2.4, 4.0, 2.4],
      ...fireEls({ x: 0.8, y: 0, t: 0 }, th1, 20 * D, phi1),
      txt([1.6, -1.6], 'cab', 'fixed', 14), txt([rx, ry + 1.2 * s], 'ladder trailer', 'fixed', 14), txt([rx, ry - 1.2 * s], 'steerable rear', 'accent', 14));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ ask }) => (ask === 'inputs' ? 3 : 6),
  reveal: ({ ask }) => [truthText([0, -2.0], ask === 'inputs' ? 'drive + 2 steers' : 'x, y, θ₀, φ₀, θ₁, φ₁', 18)],
  hints: ({ ask, th1 }) => {
    const rear: V2 = [0.8 - FT_L1 * Math.cos(th1), -FT_L1 * Math.sin(th1)];
    return ask === 'inputs' ? [
      [ring([0.8 + FT_L0, 0], 0.7)],
      [note([2.6, 1.9], 'car: drive, steer', 14)],
      [ring(rear, 0.7)],
      [note([-3.2, 1.9], 'rear steers too', 14)],
    ] : [
      [ring([1.4, 0], 1.3)],
      [note([2.6, 1.9], 'car: x, y, θ, φ', 14)],
      [note([-3.5, 0.35], 'θ₁: trailer heading', 13)],
      [ring(rear, 0.7), note([-3.5, -0.35], '+ rear angle', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { ask }) => ask === 'inputs' && p === 2, hint: () => [note([0, 2.3], 'the rear wheels steer too', 14)] },
    { test: (p, { ask }) => ask === 'states' && p === 5, hint: () => [note([0, 2.3], 'add the rear steer angle', 14)] },
    { test: (p, { ask }) => ask === 'states' && p === 3, hint: () => [note([0, 2.3], 'inputs are not states', 14)] },
  ],
}));

type FtMode = 'none' | 'same' | 'opp';
/** Corner: cab drives 2 straight, a quarter turn at steer φs, then straight; trailer rear steer as per mode. */
const ftSim = memo((mode: FtMode) => {
  const phiS = 0.6, ds = 0.04, turnLen = (Math.PI / 2) * FT_L0 / Math.tan(phiS);
  let x = 0, y = 0, th0 = 0, th1 = 0, s = 0;
  const cab: V2[] = [], tr: V2[] = [];
  for (let k = 0; s < 9; k++) {
    const turning = s > 2 && s < 2 + turnLen, phi0 = turning ? phiS : 0, phi1 = turning ? (mode === 'none' ? 0 : mode === 'same' ? phiS : -phiS) : 0;
    const dth1 = Math.sin(th0 - th1 - phi1) / (FT_L1 * Math.cos(phi1));
    x += Math.cos(th0) * ds; y += Math.sin(th0) * ds; th0 += (Math.tan(phi0) / FT_L0) * ds; th1 += dth1 * ds; s += ds;
    if (k % 5 === 0) { cab.push(clP([x, y])); tr.push(clP([x - FT_L1 * Math.cos(th1), y - FT_L1 * Math.sin(th1)])); }
  }
  return { cab, tr };
});
interface FpI { mode: FtMode; order: FtMode[] }
function ftCard(mode: FtMode): Scene2 {
  const { cab, tr } = ftSim(mode);
  return card([-2.6, -1.6, 5.6, 5.4], poly(cab, 'fixed', 2.5, true), poly(tr, 'given', 3.5), pt(cab[0]!, 'fixed', undefined, 4), txt([-1.0, 4.6], 'cab path', 'fixed', 13), txt([4.3, -1.1], 'trailer tail', 'given', 13));
}
const FT_TXT: Record<FtMode, string> = { none: 'rear: straight', same: 'rear: same way', opp: 'rear: opposite' };
P.push(defineProbe<FpI, number>({
  id: 'nonholonomic.firetruck/corner-path', concept: 'nonholonomic.firetruck', pattern: 'pick-picture', prompt: 'Left turn, rear steered as shown. Tail path?', difficulty: 3,
  generate: (r) => ({ mode: r.pick(['opp', 'opp', 'none', 'same'] as FtMode[]), order: perm(r, ['none', 'same', 'opp'] as FtMode[]) }),
  scene: ({ mode }) => {
    const ph1 = mode === 'none' ? 0 : mode === 'same' ? 0.6 : -0.6;
    return scene2([-5.2, -2.0, 4.6, 2.2],
      ...fireEls({ x: 0.6, y: 0, t: 0 }, 0, 0.6, ph1),
      ...curl([0.6 + FT_L0, 0], 0.8, -30, 40, 'accent', 'cab steer'),
      txt([-1.6, -1.4], FT_TXT[mode], 'accent', 18), txt([2.6, 1.6], 'turning left', 'fixed', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(ftCard), tall: true }),
  truth: ({ mode, order }) => at(order, mode),
  reveal: ({ mode }) => [truthText([-1.6, 1.6], mode === 'opp' ? 'tail swings out' : mode === 'same' ? 'cuts in more' : 'cuts inside', 18)],
  hints: ({ mode }) => {
    const ph1 = mode === 'none' ? 0 : mode === 'same' ? 0.6 : -0.6, rear: V2 = [0.6 - FT_L1, 0];
    return [
      [ring(rear, 0.7)],
      [note([-1.6, 1.6], 'rear pushes tail', 14)],
      [note([2.6, -1.6], 'unsteered: cuts in', 14)],
      [nudge(rear, addP(rear, mulP(u(ph1 / D), 1.3)), 'tail goes')],
    ];
  },
  misconceptions: [
    { test: (p, { mode, order }) => order[p] === 'none' && mode !== 'none', hint: () => [note([0, 2.0], 'steered rear moves the tail', 14)] },
    { test: (p, { mode, order }) => mode === 'opp' && order[p] === 'same', hint: () => [note([0, 2.0], 'rear out: tail swings out', 14)] },
  ],
}));

// ═════════════ nonholonomic.satellite-rotors ═════════════
// Ṙ = R(b̂₁u₁ + b̂₂u₂): the loop +b₁, +b₂, −b₁, −b₂ turns the body about b₁ × b₂.
const AXV: Record<string, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
interface SaI { b1: V3; b2: V3 }
const saTruth = ({ b1, b2 }: SaI): V3 => { const c = normalize(cross(b1, b2)); return [cl(c[0]! * 1.4), cl(c[1]! * 1.4), cl(c[2]! * 1.4)]; };
const ang3 = (a: readonly number[], b: readonly number[]) => Math.acos(clamp(dot(a, b) / ((norm(a) || 1) * (norm(b) || 1)), -1, 1));
const v3s = (v: V3, s: number): V3 => [v[0] * s, v[1] * s, v[2] * s];
const axName = (v: V3) => `${v[0] + v[1] + v[2] < 0 ? '−' : '+'}${Math.abs(v[0]) > 0.5 ? 'x' : Math.abs(v[1]) > 0.5 ? 'y' : 'z'}`;
function rotorEls(b: V3, label: string): El3[] {
  const tip = v3s(b, 1.4), e1 = normalize(cross(b, Math.abs(b[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1])), e2 = cross(b, e1);
  const ring0: V3[] = Array.from({ length: 21 }, (_, k) => { const t = (2 * Math.PI * k) / 20; return [tip[0] * 0.75 + 0.3 * (Math.cos(t) * e1[0]! + Math.sin(t) * e2[0]), tip[1] * 0.75 + 0.3 * (Math.cos(t) * e1[1]! + Math.sin(t) * e2[1]), tip[2] * 0.75 + 0.3 * (Math.cos(t) * e1[2]! + Math.sin(t) * e2[2])]; });
  return [{ k: 'arrow3', from: [0, 0, 0], to: tip, role: 'accent', width: 3 }, { k: 'path3', pts: ring0, role: 'accent', width: 2 }, { k: 'text3', at: v3s(b, 1.65), text: label, role: 'accent', size: 16 }];
}
P.push(defineProbe<SaI, V3>({
  id: 'nonholonomic.satellite-rotors/net-axis', concept: 'nonholonomic.satellite-rotors', pattern: 'place-point', prompt: 'Place the tip of the net rotation axis.', difficulty: 3,
  generate: (r) => {
    const names = r.shuffle(['x', 'y', 'z']);
    return { b1: v3s(AXV[names[0]!]!, r.sign()), b2: v3s(AXV[names[1]!]!, r.sign()) };
  },
  scene: ({ b1, b2 }) => scene3([
    { k: 'box3', g: homog(rotZ(0), [0, 0, 0]), half: [0.45, 0.45, 0.45], role: 'given', opacity: 0.25 },
    { k: 'frame3', g: homog(rotZ(0), [0, 0, 0]), len: 0.8, role: 'fixed' },
    ...rotorEls(b1, 'b₁'), ...rotorEls(b2, 'b₂'),
    { k: 'text3', at: [0, 0, 2.3], text: '1. +b₁   2. +b₂   3. −b₁   4. −b₂', role: 'given', size: 16 },
  ], { distance: 6.5, target: [0, 0, 0.3], yaw: 0.6, pitch: 0.35 }),
  widget: () => ({ k: 'point3', start: [0.7, 0.7, 0.7], snap: 0.05 }),
  truth: saTruth,
  judge: (p, i) => { const e = ang3(p, saTruth(i)); return { ok: norm(p) > 0.3 && e <= 20 * D, err: e }; },
  live: (_i, p) => (norm(p) > 0.05 ? [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred', width: 3 }] : []),
  reveal: (i) => [{ k: 'arrow3', from: [0, 0, 0], to: saTruth(i), role: 'truth', width: 4, label: 'b₁ × b₂' }],
  hints: (i) => {
    const t = saTruth(i);
    return [
      [ring3([0, 0, 0], 0.6)],
      [note3([0, 0, -1.4], '⊥ to b₁ and b₂')],
      [{ k: 'axis3', point: [0, 0, 0], dir: normalize(t) as unknown as V3, length: 4, role: 'hint' }],
      [nudge3(v3s(i.b1, 1.1), v3s(i.b2, 1.1), 'curl b₁ → b₂'), note3([0, 0, -1.9], 'right hand: thumb')],
    ];
  },
  misconceptions: [
    { test: (p, i) => ang3(p, saTruth(i)) > 160 * D, hint: () => [note3([0, 0, 2.8], 'order matters: b₁ then b₂')] },
    { test: (p, i) => ang3(p, i.b1) < 25 * D || ang3(p, i.b2) < 25 * D || ang3(p, v3s(i.b1, -1)) < 25 * D || ang3(p, v3s(i.b2, -1)) < 25 * D, hint: () => [note3([0, 0, 2.8], 'the net axis is ⊥ both')] },
  ],
}));
void axName; void rotX; void rotY; void mul;

interface SpaI { pairs: [number, number][] }
function satCard(a1: number, a2: number, s = 1): El2[] {
  return [rect(-0.7 * s, -0.7 * s, 0.7 * s, 0.7 * s, 'given', true), arr([0, 0], mulP(u(a1), 1.6 * s), 'accent', 'b₁', 2.5), arr([0, 0], mulP(u(a2), 1.6 * s), 'accent', 'b₂', 2.5),
    circ(mulP(u(a1), 1.1 * s), 0.2 * s, 'accent', false), circ(mulP(u(a2), 1.1 * s), 0.2 * s, 'accent', false)];
}
const parallel = (a: number, b: number) => (((a - b) % 180) + 180) % 180 === 0;
P.push(defineProbe<SpaI, number[]>({
  id: 'nonholonomic.satellite-rotors/pick-reachable', concept: 'nonholonomic.satellite-rotors', pattern: 'pick-picture', prompt: 'Pick every satellite that reaches any orientation.', difficulty: 2,
  generate: (r) => {
    const ok = r.int(1, 3), pairs: [number, number][] = [];
    for (let k = 0; k < 4; k++) {
      const a = r.pick([0, 45, 90, 135, 180, 225, 270, 315]);
      pairs.push(k < ok ? [a, a + r.pick([45, 90, 135, -45, -90])] : [a, a + r.pick([0, 180])]);
    }
    return { pairs: r.shuffle(pairs) };
  },
  scene: () => scene2([-4.6, -2.4, 6.0, 2.4], ...satCard(20, 110, 1.3),
    txt([3.6, 1.2], 'ω = b₁u₁ + b₂u₂', 'given', 20), txt([3.6, 0.3], 'two rotors', 'fixed', 14), txt([3.6, -0.3], 'zero momentum', 'fixed', 14)),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([a, b]) => card([-2.3, -2.0, 2.3, 2.0], ...satCard(a, b))) }),
  truth: ({ pairs }) => pairs.map(([a, b], k) => (parallel(a, b) ? -1 : k)).filter((k) => k >= 0),
  reveal: () => [truthText([3.6, -1.5], 'b₁ × b₂ ≠ 0', 20)],
  hints: () => [
    [ring(mulP(u(20), 1.4), 0.45), ring(mulP(u(110), 1.4), 0.45)],
    [note([3.6, -1.0], '[b̂₁, b̂₂] = (b₁ × b₂)^', 14)],
    [note([3.6, -1.6], 'parallel: b₁ × b₂ = 0', 14)],
    [note([3.6, -2.15], 'then one axis', 14)],
  ],
  misconceptions: [
    { test: (p, { pairs }) => p.some((k) => parallel(pairs[k]![0], pairs[k]![1])), hint: () => [note([0, 2.2], 'parallel rotors: one axis only', 14)] },
    { test: (p, { pairs }) => pairs.some(([a, b], k) => !parallel(a, b) && !p.includes(k)), hint: () => [note([0, 2.2], 'any two directions are enough', 14)] },
  ],
}));

// ═════════════ nonholonomic.falling-cat ═════════════
type CatLoop = 'circle' | 'square' | 'line' | 'retrace' | 'still';
const LOOP_AREA: Record<CatLoop, boolean> = { circle: true, square: true, line: false, retrace: false, still: false };
function loopCard(kind: CatLoop): Scene2 {
  const ax = [seg([-1.6, -1.3], [1.6, -1.3], 'fixed', 1.2), seg([-1.6, -1.3], [-1.6, 1.4], 'fixed', 1.2), txt([1.2, -1.65], 'bend', 'fixed', 13), txt([-1.6, 1.65], 'twist', 'fixed', 13)];
  let els: El2[] = [];
  if (kind === 'circle') { const L = Array.from({ length: 33 }, (_, k): V2 => clP([0.9 * Math.cos((k / 32) * 2 * Math.PI), 0.9 * Math.sin((k / 32) * 2 * Math.PI)])); els = [poly(L, 'accent', 2.5), arr(L[7]!, L[9]!, 'accent')]; }
  if (kind === 'square') els = [poly([[-0.8, -0.8], [-0.8, 0.8], [0.8, 0.8], [0.8, -0.8]], 'accent', 2.5, false, true), arr([-0.8, -0.2], [-0.8, 0.3], 'accent'), arr([0.8, 0.2], [0.8, -0.3], 'accent')];
  if (kind === 'line') els = [seg([-0.9, -0.6], [0.9, 0.6], 'accent', 2.5), arr([0.2, 0.13], [0.9, 0.6], 'accent'), arr([-0.2, -0.13], [-0.9, -0.6], 'accent')];
  if (kind === 'retrace') { const L = Array.from({ length: 17 }, (_, k): V2 => clP([-0.9 + 1.8 * (k / 16), 0.9 * Math.sin((k / 16) * Math.PI) - 0.3])); els = [poly(L, 'accent', 2.5), arr(L[14]!, L[16]!, 'accent'), arr(L[2]!, L[0]!, 'accent'), txt([0, 0.95], 'out and back', 'accent', 12)]; }
  if (kind === 'still') els = [pt([0, 0], 'accent', undefined, 8), txt([0, 0.5], 'no change', 'accent', 13)];
  return card([-2.2, -2.0, 2.2, 2.0], ...ax, ...els);
}
interface ClI { loops: CatLoop[] }
function catEls(c: V2, bend: number, role: Role = 'given', s = 1): El2[] {
  const j = c, a = addP(j, mulP(u(180 - bend), 1.3 * s)), b = addP(j, mulP(u(bend), 1.3 * s));
  return [
    { k: 'body', pose: { t: (180 - bend) * D, x: (j[0] + a[0]) / 2, y: (j[1] + a[1]) / 2 }, shape: rectPts(-0.7 * s, -0.35 * s, 0.7 * s, 0.35 * s), role },
    { k: 'body', pose: { t: bend * D, x: (j[0] + b[0]) / 2, y: (j[1] + b[1]) / 2 }, shape: rectPts(-0.7 * s, -0.35 * s, 0.7 * s, 0.35 * s), role },
    pt(j, 'accent', undefined, 7),
  ];
}
P.push(defineProbe<ClI, number[]>({
  id: 'nonholonomic.falling-cat/pick-loops', concept: 'nonholonomic.falling-cat', pattern: 'pick-picture', prompt: 'Pick every shape cycle that turns the cat.', difficulty: 3,
  generate: (r) => {
    for (let tries = 0; tries < 30; tries++) {
      const loops = r.shuffle(['circle', 'square', 'line', 'retrace', 'still'] as CatLoop[]).slice(0, 4);
      if (loops.some((l) => LOOP_AREA[l]) && loops.some((l) => !LOOP_AREA[l])) return { loops };
    }
    return { loops: ['circle', 'line', 'retrace', 'square'] };
  },
  scene: () => scene2([-4.6, -2.4, 6.0, 2.4],
    ...catEls([-1.0, 0.2], 20, 'given', 1.1), txt([-1.0, -1.2], 'front + back half', 'fixed', 13), arr([-1.0, 2.1], [-1.0, 1.3], 'fixed', 'falling', 2),
    txt([3.6, 1.2], 'L = 0', 'accent', 24), txt([3.6, 0.3], 'starts unspun', 'fixed', 14), txt([3.6, -0.4], 'shape: bend, twist', 'fixed', 14)),
  widget: ({ loops }) => ({ k: 'pick', options: loops.map(loopCard) }),
  truth: ({ loops }) => loops.map((l, k) => (LOOP_AREA[l] ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([3.6, -1.4], 'loops with area', 20)],
  hints: () => [
    [ring([-1.0, 0.2], 0.45)],
    [note([3.6, -1.1], 'shape loop → turn', 14)],
    [note([3.6, -1.7], 'needs enclosed area', 14)],
    [note([3.6, -2.2], 'retraced path: zero', 14)],
  ],
  misconceptions: [
    { test: (p, { loops }) => p.some((k) => loops[k] === 'retrace' || loops[k] === 'line'), hint: () => [note([0, 2.2], 'going back undoes the turn', 14)] },
    { test: (p, { loops }) => loops.some((l, k) => LOOP_AREA[l] && !p.includes(k)), hint: () => [note([0, 2.2], 'closed loops leave a net turn', 14)] },
  ],
}));

interface CdI { ask: 'dim' | 'cons' }
function sphereIcon(c: V2, r0: number, dir: number): El2[] {
  return [circ(c, r0, 'given', true), { k: 'polyline', pts: Array.from({ length: 25 }, (_, k): V2 => clP(addP(c, [r0 * Math.cos((k / 24) * 2 * Math.PI), 0.3 * r0 * Math.sin((k / 24) * 2 * Math.PI)]))), role: 'fixed', width: 1, dash: true },
    pt(addP(c, mulP(u(dir), r0 * 0.8)), 'accent', undefined, 7), seg(c, addP(c, mulP(u(dir), r0 * 0.8)), 'accent', 1.5)];
}
P.push(defineProbe<CdI, number>({
  id: 'nonholonomic.falling-cat/count-dimensions', concept: 'nonholonomic.falling-cat', pattern: 'count', prompt: 'Count the shape dimensions or the constraints.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'dim' ? 'What is the dimension of S² × S²?' : 'How many momentum constraints does L = 0 give?'),
  generate: (r) => ({ ask: r.pick(['dim', 'cons'] as const) }),
  scene: () => scene2([-5.2, -2.6, 5.2, 2.6],
    ...sphereIcon([-3.4, 0.3], 1.2, 60), txt([-3.4, -1.4], 'front axis', 'fixed', 14),
    txt([-1.7, 0.3], '×', 'given', 28),
    ...sphereIcon([0, 0.3], 1.2, 130), txt([0, -1.4], 'back axis', 'fixed', 14),
    txt([3.6, 1.3], 'S² × S²', 'given', 26), txt([3.6, 0.2], 'L = 0', 'accent', 26)),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ ask }) => (ask === 'dim' ? 4 : 3),
  reveal: ({ ask }) => [truthText([3.6, -1.2], ask === 'dim' ? '2 + 2 = 4' : 'L_x, L_y, L_z', 22)],
  hints: ({ ask }) => {
    const tang = (c: V2, dir: number): El2[] => { const p = addP(c, mulP(u(dir), 0.96)); return [nudge(p, addP(p, mulP(u(dir + 90), 0.8))), nudge(p, addP(p, [0.35, -0.55]))]; };
    return ask === 'dim' ? [
      [ring([-3.4, 0.3], 1.35)],
      [note([-3.4, 2.1], 'a surface', 14)],
      tang([-3.4, 0.3], 60),
      tang([0, 0.3], 130),
    ] : [
      [box([3.6, 0.2], 2.0, 0.8)],
      [note([3.6, -0.6], 'L is a vector', 14)],
      [nudge([2.6, -1.8], [3.6, -1.8], 'x'), nudge([2.6, -1.8], [2.6, -0.9], 'y')],
      [nudge([2.6, -1.8], [3.2, -1.3], 'z')],
    ];
  },
  misconceptions: [
    { test: (p, { ask }) => ask === 'dim' && p === 6, hint: () => [note([0, 2.35], 'a sphere surface is 2D', 14)] },
    { test: (p, { ask }) => ask === 'dim' && p === 2, hint: () => [note([0, 2.35], 'two spheres: add them', 14)] },
    { test: (p, { ask }) => ask === 'cons' && p === 1, hint: () => [note([0, 2.35], 'L has three parts', 14)] },
  ],
}));

// ═════════════ nonholonomic.drift-from-constants ═════════════
interface DsI { c: number; J: number; th0: number }
const DS_P = mkPlot(0, 4, -4.5, 4.5, 6, 8, 0, 0);
const dsF = ({ c, J, th0 }: DsI) => (t: number) => th0 + (c / J) * t;
P.push(defineProbe<DsI, number[]>({
  id: 'nonholonomic.drift-from-constants/frozen-arms', concept: 'nonholonomic.drift-from-constants', pattern: 'sketch-curve', prompt: 'Arms frozen. Sketch the body angle.', difficulty: 2,
  generate: (r) => ({ c: r.pick([-2, -1.5, 0, 1.5, 2]), J: 2, th0: r.pick([-0.5, 0, 0.5]) }),
  scene: (i) => scene2([-8.6, -3.8, 9.4, 3.8],
    ...robotEls([-5.4, 0.6], 0.3, 30 * D, -30 * D, 'given', 1.0), txt([-5.4, -1.0], 'arms locked', 'fixed', 14),
    ...(i.c !== 0 ? spin([-5.4, 0.6], i.c, 'accent', 0.9) : []),
    txt([-5.4, 2.6], `momentum c = ${n(i.c)}`, 'accent', 18), txt([-5.4, -1.8], `inertia J = ${i.J}`, 'given', 16),
    ...axesP(DS_P, 't', 'θ', [-4, -2, 2, 4], [1, 2, 3, 4])),
  widget: () => skW(DS_P),
  truth: (i) => skT(DS_P, dsF(i)),
  reveal: (i) => curveP(DS_P, dsF(i), 0, 4, 'truth', 3, false, 8),
  hints: (i) => [
    [ring([-5.4, 0.6], 1.1)],
    [note([-5.4, -2.6], 'θ̇ = c / J', 16)],
    [mark(DS_P.P(0, i.th0), `θ₀ = ${n(i.th0)}`)],
    [mark(DS_P.P(1, dsF(i)(1)), n(dsF(i)(1)))],
  ],
  misconceptions: [
    { test: (p, i) => i.c !== 0 && Math.abs(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0)) < 1, hint: () => [note([4, 3.5], 'momentum keeps it turning', 14)] },
    { test: (p, i) => i.c !== 0 && Math.sign(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0)) === -Math.sign(i.c), hint: () => [note([4, 3.5], 'it turns with c’s sign', 14)] },
    { test: (p, i) => i.c === 0 && Math.abs(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0)) > 1, hint: () => [note([4, 3.5], 'c = 0: no drift', 14)] },
  ],
}));

interface DbI { S: V2; f: V2; g: V2 }
P.push(defineProbe<DbI, V2>({
  id: 'nonholonomic.drift-from-constants/replay-negated', concept: 'nonholonomic.drift-from-constants', pattern: 'place-point', prompt: 'Input replayed negated. Where does it end?', difficulty: 2,
  generate: (r) => {
    for (let tries = 0; tries < 60; tries++) {
      const f = r.pick<V2>([[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [-1, 1]]), g = r.pick<V2>([[0, 2], [0, -2], [2, 0], [-2, 0]]);
      if (Math.abs(f[0] * g[1] - f[1] * g[0]) < 1e-9) continue;
      const S: V2 = [r.int(-3, 3), r.int(-3, 3)], P1 = addP(S, addP(f, g)), P2 = addP(S, mulP(f, 2));
      if ([S, P1, P2].every((q) => Math.abs(q[0]) <= 3.5 && Math.abs(q[1]) <= 3.5)) return { S, f, g };
    }
    return { S: [-2, -1], f: [1, 0], g: [0, 2] };
  },
  scene: ({ S, f, g }) => {
    const P1 = addP(S, addP(f, g));
    return scene2([-4.6, -4.6, 7.4, 4.6],
      { k: 'grid', step: 1, role: 'fixed' },
      { k: 'field', f: () => mulP(f, 0.6 / lenP(f)), step: 2, role: 'accent', region: [-4.5, -4.5, 4.5, 4.5] },
      pt(S, 'given', 'start', 7), arr(S, P1, 'given', 'u = +1', 2.5),
      txt([6.0, 3.6], 'current f', 'accent', 15), txt([6.0, 2.6], 'q̇ = f + g u', 'given', 17),
      txt([6.0, 1.4], 'then u = −1', 'given', 15), txt([6.0, 0.9], 'same time', 'given', 15));
  },
  widget: ({ S, f, g }) => ({ k: 'point', start: addP(S, addP(f, g)), snap: 0.5 }),
  truth: ({ S, f }) => addP(S, mulP(f, 2)),
  tolerance: 0.3,
  reveal: ({ S, f, g }) => { const P1 = addP(S, addP(f, g)), P2 = addP(S, mulP(f, 2)); return [truthArrow(P1, P2, 'u = −1'), truthPoint(P2, 'end')]; },
  hints: ({ S, f, g }) => {
    const P1 = addP(S, addP(f, g)), P2 = addP(S, mulP(f, 2));
    return [
      [ring(addP(S, mulP(f, 0.5)), 0.5), note([6.0, -0.2], 'f never flips', 14)],
      [note([6.0, -0.9], 'leg 2: f − g', 15)],
      [{ k: 'circle', c: P2, r: 1.2, role: 'hint', dash: true }],
      [arr(P1, subP(P1, g), 'hint', 'undo g', 2)],
    ];
  },
  misconceptions: [
    { test: (p, { S }) => Math.hypot(p[0] - S[0], p[1] - S[1]) < 0.3, hint: () => [note([6.0, -2.0], 'drift keeps pushing', 14)] },
    { test: (p, { S, f, g }) => Math.hypot(p[0] - S[0] - 2 * f[0] - 2 * g[0], p[1] - S[1] - 2 * f[1] - 2 * g[1]) < 0.3, hint: () => [note([6.0, -2.0], 'u = −1 flips g', 14)] },
  ],
}));

// ═════════════ nonholonomic.maximum-growth ═════════════
const WITT: Record<number, number[]> = { 2: [2, 1, 2, 3, 6], 3: [3, 3, 8, 18] };
const words = (m: number, i: number): string[] => { let w = ['']; for (let k = 0; k < i; k++) w = w.flatMap((s) => Array.from({ length: m }, (_, a) => s + String(a + 1))); return w; };
const periodic = (w: string) => { const i = w.length; for (let j = 1; j < i; j++) if (i % j === 0 && w.slice(0, j).repeat(i / j) === w) return true; return false; };
interface MgI { m: number; i: number }
const MG_COLS = (m: number, i: number) => (m ** i > 9 ? (m ** i === 16 ? 8 : 9) : m ** i);
const mgAt = (m: number, i: number, k: number): V2 => { const c = MG_COLS(m, i); return [-((c - 1) * 1.2) / 2 + (k % c) * 1.2, -0.3 - Math.floor(k / c) * 0.9]; };
const mgLow = (m: number, i: number) => -0.3 - Math.floor((m ** i - 1) / MG_COLS(m, i)) * 0.9 - 0.8;
P.push(defineProbe<MgI, number>({
  id: 'nonholonomic.maximum-growth/max-new', concept: 'nonholonomic.maximum-growth', pattern: 'count', prompt: 'At most how many new directions here?', difficulty: 4,
  promptFor: ({ m, i }) => `m = ${m} inputs: most new at level ${i}?`,
  generate: (r) => { const m = r.pick([2, 2, 3]); return { m, i: m === 2 ? r.pick([2, 3, 4]) : r.pick([2, 3]) }; },
  scene: ({ m, i }) => scene2([-5.8, -3.8, 5.8, 3.3],
    txt([0, 2.5], 'dᵢ = (mⁱ − Σ j dⱼ) / i', 'accent', 22), txt([0, 1.85], 'sum over j | i, j < i', 'fixed', 13),
    txt([0, 1.1], `known: ${WITT[m]!.slice(0, i - 1).map((v, k) => `d${sub(k + 1)} = ${v}`).join(', ')}`, 'given', 16),
    ...words(m, i).map((w, k) => txt(mgAt(m, i, k), w, 'given', 16)),
    txt([3.0, mgLow(m, i)], `${m}${sup(i)} words`, 'fixed', 13)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m, i }) => WITT[m]![i - 1]!,
  reveal: ({ m, i }) => {
    const per = words(m, i).filter(periodic).length;
    return [truthText([0, -3.4], `(${m ** i} − ${per}) / ${i} = ${WITT[m]![i - 1]}`, 20)];
  },
  hints: ({ m, i }) => {
    const ws = words(m, i), firstA = ws.findIndex((w) => !periodic(w)), rot = new Set(Array.from({ length: i }, (_, s) => ws[firstA]!.slice(s) + ws[firstA]!.slice(0, s)));
    return [
      [box([0, 2.5], 5.6, 0.75)],
      [note([-4.2, 1.85], 'drop repeats', 14), note([4.2, 1.85], 'then ÷ i', 14)],
      ws.map((w, k) => (periodic(w) ? ring(mgAt(m, i, k), 0.4) : null)).filter((e): e is El2 => e !== null),
      [...ws.map((w, k) => (rot.has(w) ? mark(addP(mgAt(m, i, k), [0, -0.35])) : null)).filter((e): e is El2 => e !== null), note([-3.0, mgLow(m, i)], 'one turn class', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { m, i }) => p === m ** i, hint: () => [note([0, 0.5], 'repeats and rotations go', 14)] },
    { test: (p, { m, i }) => p === m ** i - words(m, i).filter(periodic).length, hint: () => [note([0, 0.5], 'divide by i: rotations', 14)] },
  ],
}));

interface MpI { ids: number[] }
const MP_POOL: { s: number[]; name: string }[] = [
  { s: [2, 1, 2], name: 'ball' }, { s: [2, 1], name: 'hopper' }, { s: [2, 1, 1], name: 'disk' }, { s: [2, 1, 1, 1], name: 'one trailer' },
  { s: [2, 1, 2, 3], name: '' }, { s: [2, 1, 2, 2], name: '' }, { s: [2, 1, 2, 1], name: '' },
];
const isMax = (s: readonly number[]) => s.every((v, k) => v === WITT[2]![k]);
function sigCard(s: readonly number[], name: string): Scene2 {
  const S: Stair = { o: [0, 0], c: 0.32, gap: 0.7 };
  return card([-0.7, -0.75, 3.2, 2.4], seg([-0.4, 0], [barX(S, 3) + 0.4, 0], 'fixed', 1.5),
    ...s.flatMap((v, k) => [...barCells(S, k, v, 'given'), txt(addP(barTop(S, k, v), [0, 0.22]), String(v), 'given', 13)]),
    txt([1.25, -0.45], name ? `${name}: σ` : 'σ', 'given', 14));
}
P.push(defineProbe<MpI, number[]>({
  id: 'nonholonomic.maximum-growth/pick-maximal', concept: 'nonholonomic.maximum-growth', pattern: 'pick-picture', prompt: 'Pick every σ with maximum growth.', difficulty: 3,
  generate: (r) => {
    const yes = r.shuffle([0, 1, 4]).slice(0, r.int(1, 2)), no = r.shuffle([2, 3, 5, 6]).slice(0, 4 - yes.length);
    return { ids: r.shuffle([...yes, ...no]) };
  },
  scene: () => {
    const S: Stair = { o: [-3.6, -2.0], c: 0.45, gap: 1.2 };
    return scene2([-5.4, -3.0, 5.4, 2.8], seg([-4.3, -2.0], [barX(S, 4) + 0.6, -2.0], 'fixed', 1.5),
      ...WITT[2]!.slice(0, 4).flatMap((v, k) => [...barCells(S, k, v, 'fixed', 0, false, true), txt(addP(barTop(S, k, v), [0, 0.3]), String(v), 'fixed', 15), txt([barX(S, k), -2.35], String(k + 1), 'fixed', 13)]),
      txt([2.9, 1.6], 'most possible', 'fixed', 15), txt([2.9, 1.0], 'm = 2: (2, 1, 2, 3)', 'given', 16));
  },
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => sigCard(MP_POOL[j]!.s, MP_POOL[j]!.name)) }),
  truth: ({ ids }) => ids.map((j, k) => (isMax(MP_POOL[j]!.s) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([2.9, -0.6], 'matches the max', 17)],
  hints: () => [
    [box([-1.8, -0.6], 5.2, 3.2)],
    [note([2.9, 0.3], 'level by level', 14)],
    [note([2.9, -0.3], 'every level at max', 14)],
    [note([2.9, -1.0], 'disk: σ₃ = 1 < 2', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !isMax(MP_POOL[ids[k]!]!.s)), hint: () => [note([0, 2.5], 'one level short: not maximal', 14)] },
    { test: (p, { ids }) => ids.some((j, k) => isMax(MP_POOL[j]!.s) && !p.includes(k)), hint: () => [note([0, 2.5], 'short σ can still be maximal', 14)] },
  ],
}));

// ═════════════ nonholonomic.redundant-arm-cyclicity ═════════════
// 3-link planar arm (unit links) whose tool laps a circle under minimum-norm rates θ̇ = J⁺ẋ.
const ARM_SC: { q0: [number, number, number]; R: number; ca: number; dir: number }[] = [
  { q0: [0.4, 1, 1], R: 0.8, ca: Math.PI / 2, dir: 1 }, { q0: [0.2, 1.2, 0.8], R: 0.8, ca: Math.PI / 2, dir: -1 },
  { q0: [-0.2, 1.4, 1], R: 1, ca: 0, dir: 1 }, { q0: [-0.2, 1.4, 1], R: 1, ca: 0, dir: -1 }, { q0: [0.6, 0.9, 1.2], R: 0.8, ca: Math.PI / 2, dir: -1 },
  { q0: [0, 1.3, 1.3], R: 1, ca: 0, dir: -1 }, { q0: [0.3, 0.8, 1.5], R: 0.8, ca: Math.PI / 2, dir: -1 }, { q0: [-0.2, 1.4, 1], R: 0.8, ca: Math.PI / 2, dir: -1 },
];
const fk3 = (q: readonly number[]): V2[] => { let a = 0, x = 0, y = 0; const o: V2[] = [[0, 0]]; for (let k = 0; k < 3; k++) { a += q[k]!; x += Math.cos(a); y += Math.sin(a); o.push(clP([x, y])); } return o; };
function minNormRate(q: readonly number[], v: V2): number[] {
  const a = [q[0]!, q[0]! + q[1]!, q[0]! + q[1]! + q[2]!], J = [[0, 0, 0], [0, 0, 0]];
  for (let j = 0; j < 3; j++) for (let i = j; i < 3; i++) { J[0]![j]! -= Math.sin(a[i]!); J[1]![j]! += Math.cos(a[i]!); }
  const M = [[0, 0], [0, 0]];
  for (let i = 0; i < 2; i++) for (let k = 0; k < 2; k++) for (let j = 0; j < 3; j++) M[i]![k]! += J[i]![j]! * J[k]![j]!;
  const d = M[0]![0]! * M[1]![1]! - M[0]![1]! * M[1]![0]!, w = [(M[1]![1]! * v[0] - M[0]![1]! * v[1]) / d, (-M[1]![0]! * v[0] + M[0]![0]! * v[1]) / d];
  return [0, 1, 2].map((j) => J[0]![j]! * w[0]! + J[1]![j]! * w[1]!);
}
const armLap = memo((k: number) => {
  const sc = ARM_SC[k]!, N = 600, h = (2 * Math.PI) / N, tip0 = fk3(sc.q0)[3]!;
  const c: V2 = [tip0[0] - sc.R * Math.cos(sc.ca), tip0[1] - sc.R * Math.sin(sc.ca)];
  const vel = (t: number): V2 => [-sc.R * sc.dir * Math.sin(sc.ca + sc.dir * t), sc.R * sc.dir * Math.cos(sc.ca + sc.dir * t)];
  let q = [...sc.q0];
  for (let s = 0; s < N; s++) {
    const t = s * h, k1 = minNormRate(q, vel(t)), qm = q.map((x, j) => x + (h / 2) * k1[j]!), k2 = minNormRate(qm, vel(t + h / 2));
    q = q.map((x, j) => x + h * k2[j]!);
    const e = fk3(q)[3]!, want: V2 = [c[0] + sc.R * Math.cos(sc.ca + sc.dir * (t + h)), c[1] + sc.R * Math.sin(sc.ca + sc.dir * (t + h))], cr = minNormRate(q, subP(want, e));
    q = q.map((x, j) => x + cr[j]!);
  }
  return { c, q1: q.map(cl) as [number, number, number] };
});
type ArmCard = 'same' | 'drift' | 'off';
interface AlI { sc: number; rule: 'rate' | 'map'; order: ArmCard[] }
function armPose(i: AlI, kind: ArmCard): number[] {
  const sc = ARM_SC[i.sc]!;
  return kind === 'same' ? sc.q0 : kind === 'drift' ? armLap(i.sc).q1 : [sc.q0[0] + 0.45, sc.q0[1], sc.q0[2]];
}
function armCard(i: AlI, kind: ArmCard): Scene2 {
  const sc = ARM_SC[i.sc]!, { c } = armLap(i.sc);
  return card([-1.4, -1.3, 3.2, 3.6], circ(c, sc.R, 'accent', false, true, 1.5),
    { k: 'arm', pts: fk3(sc.q0), role: 'fixed', opacity: 0.35, width: 8 }, { k: 'arm', pts: fk3(armPose(i, kind)), role: 'given', width: 9 },
    txt([0.9, -1.0], kind === 'same' ? 'same pose' : kind === 'drift' ? 'new pose' : 'tip moved', 'given', 18));
}
P.push(defineProbe<AlI, number>({
  id: 'nonholonomic.redundant-arm-cyclicity/after-one-lap', concept: 'nonholonomic.redundant-arm-cyclicity', pattern: 'pick-picture', prompt: 'Tool laps the circle once. Final pose?', difficulty: 3,
  generate: (r) => ({ sc: r.int(0, ARM_SC.length - 1), rule: r() < 0.6 ? 'rate' : 'map', order: perm(r, ['same', 'drift', 'off'] as ArmCard[]) }),
  scene: (i) => {
    const sc = ARM_SC[i.sc]!, { c } = armLap(i.sc), tip = fk3(sc.q0)[3]!, ahead: V2 = addP(c, mulP(u((sc.ca + sc.dir * 0.5) / D), sc.R));
    return scene2([-2.2, -1.6, 7.8, 3.6],
      circ(c, sc.R, 'accent', false, true, 2), arr(tip, ahead, 'accent', undefined, 2.5),
      { k: 'arm', pts: fk3(sc.q0), role: 'given', width: 12 }, txt([tip[0], tip[1] + 0.4], 'tool', 'fixed', 13),
      txt([5.6, 2.4], i.rule === 'rate' ? 'θ̇ = J⁺ ẋ' : 'θ = G(x)', 'given', 26), txt([5.6, 1.6], i.rule === 'rate' ? 'min-norm rates' : 'fixed IK map', 'fixed', 15),
      txt([5.6, 0.4], 'one full lap', 'fixed', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((kd) => armCard(i, kd)), tall: true }),
  truth: (i) => at(i.order, i.rule === 'rate' ? 'drift' : 'same'),
  reveal: (i) => [{ k: 'arm', pts: fk3(armPose(i, i.rule === 'rate' ? 'drift' : 'same')), role: 'truth', width: 6, opacity: 0.8 }, truthText([5.6, -0.4], i.rule === 'rate' ? 'joints drifted' : 'joints repeat', 18)],
  hints: (i) => [
    [box([5.6, 2.4], 2.8, 0.8)],
    [note([5.6, -0.6], 'tip returns anyway', 14)],
    [note([5.6, -1.1], 'map: θ fixed by x', 14)],
    [note([5.6, 3.3], i.rule === 'rate' ? 'rates can drift' : 'same x, same θ', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'off', hint: () => [note([2.5, 3.4], 'the tool tracks the circle', 14)] },
    { test: (p, { rule, order }) => rule === 'rate' && order[p] === 'same', hint: () => [note([2.5, 3.4], 'rate rules can drift', 14)] },
    { test: (p, { rule, order }) => rule === 'map' && order[p] === 'drift', hint: () => [note([2.5, 3.4], 'a map gives one pose per x', 14)] },
  ],
}));

interface ArI { ids: number[] }
const AR_POOL: { f: string; name: string; closes: boolean }[] = [
  { f: 'θ = G(x)', name: 'fixed IK map', closes: true },
  { f: 'elbow-up IK', name: 'closed form', closes: true },
  { f: 'θ = table[x]', name: 'lookup table', closes: true },
  { f: 'θ̇ = J⁺ ẋ', name: 'min-norm rates', closes: false },
  { f: 'θ̇ = Jᵀ ẋ', name: 'transpose rates', closes: false },
  { f: 'θ̇ = J⁺ẋ + N z', name: 'null-space rates', closes: false },
];
P.push(defineProbe<ArI, number[]>({
  id: 'nonholonomic.redundant-arm-cyclicity/pick-rules', concept: 'nonholonomic.redundant-arm-cyclicity', pattern: 'pick-picture', prompt: 'Pick every rule that always closes joint loops.', difficulty: 2,
  generate: (r) => {
    const yes = r.shuffle([0, 1, 2]).slice(0, r.int(1, 2)), no = r.shuffle([3, 4, 5]).slice(0, 4 - yes.length);
    return { ids: r.shuffle([...yes, ...no]) };
  },
  scene: () => {
    const sc = ARM_SC[0]!, { c } = armLap(0);
    return scene2([-2.2, -1.6, 7.8, 3.6], circ(c, sc.R, 'accent', false, true, 2), { k: 'arm', pts: fk3(sc.q0), role: 'given', width: 12 },
      txt([5.4, 2.2], 'tool loop closes', 'accent', 18), txt([5.4, 1.3], 'joints too?', 'given', 18));
  },
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card([-2.2, -1.1, 2.2, 1.2], txt([0, 0.35], AR_POOL[j]!.f, 'given', 22), txt([0, -0.55], AR_POOL[j]!.name, 'fixed', 15))) }),
  truth: ({ ids }) => ids.map((j, k) => (AR_POOL[j]!.closes ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5.4, 0.2], 'maps of x', 20)],
  hints: () => [
    [ring([2.2, 2.0], 0.9)],
    [note([5.4, 0.3], 'rates must integrate', 14)],
    [note([5.4, -0.3], 'a map: θ from x', 14)],
    [note([5.4, -0.9], 'rates: path dependent', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !AR_POOL[ids[k]!]!.closes), hint: () => [note([2.5, 3.4], 'rate rules may drift', 14)] },
    { test: (p, { ids }) => ids.some((j, k) => AR_POOL[j]!.closes && !p.includes(k)), hint: () => [note([2.5, 3.4], 'a map returns θ with x', 14)] },
  ],
}));
