// Nonholonomic systems, part 4: growth vectors and their relatives (r, σ, irregular points, maximum
// growth), the growth of the classic examples (hopper, space robot, rolling disk, car, rolling ball,
// car with trailers), Lie-product length, nilpotency and Philip Hall bases, and the exercises' systems
// (ball on ball, trailers, firetruck, satellite rotors, falling cat, drift, redundant arms).
// Pictures: given rates / brackets / inputs are violet (accent); the learner's guess is red.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, n, DEG, v3,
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
// Table of brackets level by level, each marked ✓ (new direction) or ✗ (already spanned). Marks are
// consistent: a level-3 product can be new only if its inner bracket was new, and once a level adds
// nothing (Δ² = Δ¹) every later level adds nothing either. With m = 3 only levels 1–2 are listed (the
// full level 3 has 8 products), so r₂ is asked.
const GV_NAMES: Record<number, string[][]> = {
  2: [['g₁', 'g₂'], ['[g₁, g₂]'], ['[g₁, [g₁, g₂]]', '[g₂, [g₁, g₂]]']],
  3: [['g₁', 'g₂', 'g₃'], ['[g₁, g₂]', '[g₁, g₃]', '[g₂, g₃]']],
};
interface GvI { m: number; marks: boolean[][]; k: number }
const GV_X = (j: number) => j * 5.2;
const GV_Y = (i: number) => 1.9 - i * 1.0;
/** Every ✓ at level 3 sits on a new inner bracket, and no level adds after a stall. */
const gvOk = (m: number, marks: boolean[][]) => {
  if (m === 2 && marks.length > 2 && !marks[1]![0] && marks[2]!.some(Boolean)) return false;
  for (let j = 1; j + 1 < marks.length; j++) if (!marks[j]!.some(Boolean) && marks[j + 1]!.some(Boolean)) return false;
  return true;
};
P.push(defineProbe<GvI, number>({
  id: 'nonholonomic.growth-vector/table-rank', concept: 'nonholonomic.growth-vector', pattern: 'count', prompt: 'Read the table. What is this rank?', difficulty: 2,
  promptFor: ({ k }) => `Read the table. What is r${sub(k)}?`,
  generate: (r) => {
    for (let tries = 0; tries < 60; tries++) {
      const m = r.pick([2, 2, 3]), names = GV_NAMES[m]!;
      const marks = names.map((lv, j) => lv.map(() => (j === 0 ? true : r() < (m === 2 && j === 1 ? 0.85 : 0.55))));
      if (m === 2 && !marks[1]![0]) marks[2] = marks[2]!.map(() => false);
      const k = m === 2 ? r.pick([2, 3, 3]) : 2;
      if (!gvOk(m, marks)) continue;
      const rk = sum(marks.slice(0, k).map((lv) => lv.filter(Boolean).length)), tiles = sum(marks.slice(0, k).map((lv) => lv.length));
      // a full table (every ✓) is allowed only now and then, so 'count every tile' is rarely right.
      if (rk === tiles && r() < 0.7) continue;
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
      ...names.slice(0, -1).map((_, j) => seg([GV_X(j) + 2.85, 2.6], [GV_X(j) + 2.85, -1.4], 'fixed', 1)),
      txt([1.0, -2.2], '✓ new direction', 'accent', 14), txt([7.0, -2.2], '✗ already spanned', 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ marks, k }) => sum(marks.slice(0, k).map((lv) => lv.filter(Boolean).length)),
  reveal: ({ marks, k }) => {
    let c = 0;
    const els: El2[] = [];
    marks.slice(0, k).forEach((lv, j) => lv.forEach((ok, i) => { if (ok) { c++; els.push(txt([GV_X(j) + 2.45, GV_Y(i)], String(c), 'truth', 15)); } }));
    return [...els, truthText([GV_X(2) + 1.0, -2.2], `r${sub(k)} = ${c}`, 22)];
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
    { test: (p, { marks, k }) => p === sum(marks.slice(0, k).map((lv) => lv.length)) && p !== sum(marks.slice(0, k).map((lv) => lv.filter(Boolean).length)), hint: () => [note([5, 3.25], '✗ adds no direction', 15)] },
  ],
}));

// Completely nonholonomic: the last entry of r fills the whole state space.
interface GlI { n: number; sig: number[] }
const GL_S: Stair = { o: [0, -2.4], c: 0.55, gap: 1.6 };
P.push(defineProbe<GlI, number>({
  id: 'nonholonomic.growth-vector/last-entry', concept: 'nonholonomic.growth-vector', pattern: 'set-value', prompt: 'Completely nonholonomic. Set the last rank.', difficulty: 2,
  generate: (r) => {
    for (let tries = 0; tries < 40; tries++) {
      // σₖ can never pass the number of new brackets of length k (m = 2: 1, 2, 3; m = 3: kept ≤ 3).
      const m = r.pick([2, 3]), K = r.int(3, 4), sig = [m], cap = m === 2 ? [2, 1, 2, 3] : [3, 3, 3, 3];
      for (let k = 1; k < K; k++) { const hi = Math.min(cap[k]!, m * sig[k - 1]!); sig.push(k === K - 1 ? r.int(Math.min(2, hi), hi) : r.int(1, hi)); }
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
/** A σ some real system can have: σ₁ = m, then each σₖ ≥ 1 is at most the number of new brackets of
 *  length k (m = 2: 1, 2, 3; m = 3: 3, 8, 18, kept ≤ 3 for the picture) and at most m·σₖ₋₁. */
function sigDraw(r: Rng, m: number, K: number): number[] {
  const cap = m === 2 ? [2, 1, 2, 3] : [3, 3, 3, 3], sig = [m];
  for (let k = 1; k < K; k++) sig.push(r.int(1, Math.min(cap[k]!, m * sig[k - 1]!)));
  return sig;
}
interface RgI { sig: number[]; k: number }
const RG_S: Stair = { o: [0, -2.6], c: 0.55, gap: 1.7 };
P.push(defineProbe<RgI, number>({
  id: 'nonholonomic.relative-growth-vector/new-at-level', concept: 'nonholonomic.relative-growth-vector', pattern: 'count', prompt: 'How many new directions at this level?', difficulty: 2,
  promptFor: ({ k }) => `How many new directions: σ${sub(k)}?`,
  generate: (r) => {
    const sig = sigDraw(r, r.pick([2, 3]), r.int(3, 4));
    return { sig, k: r.int(2, sig.length) };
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
    { test: (p, { sig, k }) => p === cum(sig)[k - 2]! && p !== sig[k - 1]!, hint: () => [note([3, -3.55], 'the rise, not the start', 15)] },
  ],
}));

interface RsI { sig: number[] }
const RS_X = (k: number) => k * 1.6;
P.push(defineProbe<RsI, number>({
  id: 'nonholonomic.relative-growth-vector/stack-sigma', concept: 'nonholonomic.relative-growth-vector', pattern: 'count', prompt: 'Given σ, what dimension is reached?', difficulty: 2,
  generate: (r) => {
    // the stack column holds 9 cells
    for (let tries = 0; tries < 40; tries++) { const sig = sigDraw(r, r.pick([2, 2, 3]), r.int(3, 4)); if (sum(sig) <= 9) return { sig }; }
    return { sig: [2, 1, 2] };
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
    [nudge([RS_X(sig.length - 1) + 0.6, -0.6], [7.6, -0.6]), note([(RS_X(sig.length - 1) + 8.2) / 2, -0.25], 'stack up', 14)],
    [...Array.from({ length: sig[0]! }, (_, j) => rect(8.2 - 0.28, -1.8 + j * 0.5, 8.2 + 0.28, -1.8 + (j + 1) * 0.5, 'hint', false, 2)), note([9.3, -1.8 + sig[0]! * 0.25], `σ₁: ${sig[0]}`, 15)],
    [...Array.from({ length: sig[1]! }, (_, j) => rect(8.2 - 0.28, -1.8 + (sig[0]! + j) * 0.5, 8.2 + 0.28, -1.8 + (sig[0]! + j + 1) * 0.5, 'hint', false, 2, true)),
      note([9.3, -1.8 + (sig[0]! + sig[1]! / 2) * 0.5], `+ σ₂: ${sig[0]! + sig[1]!}`, 15), note([4.5, -3.0], sig.length === 3 ? 'then + σ₃' : 'then + σ₃ + σ₄', 15)],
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
  reveal: ({ k, c }) => {
    // The chain: each further bracket with g₁ takes d/dx of the z-entry; at x = 0 every power of x is 0
    // until the constant c·k! is reached at level k + 1.
    const coef = (j: number) => { let co = c; for (let i = 0; i < j - 1; i++) co *= k - i; return co; };
    const lines: El2[] = [];
    for (let j = 3; j <= k + 1; j++) {
      const y = -1.6 - (j - 3) * 0.62, last = j === k + 1;
      lines.push(last ? truthText([-0.6, y], `level ${j}: ${coef(j)} ≠ 0`, 19) : txt([-0.6, y], `level ${j}: ${poww(coef(j), k - j + 1)}, 0 at 0`, 'truth', 16));
    }
    const top = IF_P.Y(IF_P.hi), val = ifZ(c, k, k)(1), inPlot = val <= IF_P.hi;
    return [
      ...lines,
      ...Array.from({ length: k - 2 }, (_, s0) => curveP(IF_P, ifZ(c, k, s0 + 2), -1.5, 1.5, 'truth', 1.5, true, 50)).flat(),
      ...(inPlot ? curveP(IF_P, ifZ(c, k, k), -1.5, 1.5, 'truth', 3, false, 4) : [truthArrow([IF_P.X(0), top - 0.5], [IF_P.X(0), top + 0.3], `z = ${val}`)]),
      truthPoint(inPlot ? IF_P.P(0, val) : [IF_P.X(0), top + 0.3]),
    ];
  },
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

// A rank-vs-x card: Δ¹ (rank 2) dashed, then Δ², Δ³ … and the top line 'all' (every level). A level
// marked d dips by one at x = 0. Controllable near 0 exactly when the top line reaches n there.
interface RkLv { h: number; d?: boolean }
const RK_POOL: Record<number, Record<string, RkLv[]>> = {
  3: {
    regular: [{ h: 3 }, { h: 3 }], fills: [{ h: 3, d: true }, { h: 3 }], fills3: [{ h: 3, d: true }, { h: 3, d: true }, { h: 3 }],
    dipall: [{ h: 3, d: true }, { h: 3, d: true }], low: [{ h: 2 }, { h: 2 }],
  },
  4: {
    regular: [{ h: 3 }, { h: 4 }, { h: 4 }], fills2: [{ h: 3, d: true }, { h: 4 }, { h: 4 }], fills3: [{ h: 3, d: true }, { h: 4, d: true }, { h: 4 }],
    dip3: [{ h: 3 }, { h: 4, d: true }, { h: 4, d: true }], dipall: [{ h: 3, d: true }, { h: 4, d: true }, { h: 4, d: true }], low: [{ h: 3 }, { h: 3 }, { h: 3 }],
  },
};
const rkOk = (n: number, lv: readonly RkLv[]) => { const top = lv[lv.length - 1]!; return top.h === n && !top.d; };
const rkSy = (n: number) => 3 / n;
const notch = (y: number, dip: boolean, dd: number): V2[] => dip ? [[-2, y], [-0.4, y], [0, y - dd], [0.4, y], [2, y]] : [[-2, y], [2, y]];
/** Rank lines for state dimension n; `all` false leaves out the top line (the scene's neutral example). */
function rankEls(n: number, lv: readonly RkLv[], big = false, all = true): El2[] {
  const sy = rkSy(n), fs = big ? 15 : 14, rows: RkLv[] = [{ h: 2 }, ...lv], N = rows.length;
  const off = (k: number) => (N === 1 ? 0 : -0.12 + (0.24 * k) / (N - 1));
  const role = (k: number): Role => (k === 0 ? 'fixed' : k === N - 1 && all ? 'accent' : 'given');
  // one label per height: lines at the same rank share it ('Δ³, all')
  const labs = [...new Set(rows.map((r0) => r0.h))].map((h) => {
    const ks = rows.map((r0, k) => (r0.h === h ? k : -1)).filter((k) => k >= 0);
    return { y: h * sy, s: ks.map((k) => (k === N - 1 && all ? 'all' : `Δ${sup(k + 1)}`)).join(', '), role: role(ks[ks.length - 1]!) };
  });
  return [
    seg([-2.1, 0], [2.2, 0], 'fixed', 1.5), seg([-2, 0], [-2, n * sy + 0.4], 'fixed', 1.5),
    ...Array.from({ length: n }, (_, j) => j + 1).flatMap((y): El2[] => [seg([-2, y * sy], [2, y * sy], 'fixed', 0.6, true), txt([-2.35, y * sy], String(y), 'fixed', 12)]),
    seg([0, -0.1], [0, 0.1], 'fixed', 1.5), txt([0, -0.35], 'x = 0', 'fixed', 12),
    ...rows.map((row, k) => poly(notch(row.h * sy + off(k), !!row.d, sy), role(k), k === N - 1 && all ? 3.2 : 2.5, k === 0)),
    ...labs.map((l) => txt([2.2 + 0.11 * l.s.length, l.y], l.s, l.role, fs)),
  ];
}
interface IpI { n: number; kinds: string[] }
P.push(defineProbe<IpI, number[]>({
  id: 'nonholonomic.irregular-filtration/pick-controllable', concept: 'nonholonomic.irregular-filtration', pattern: 'pick-picture', prompt: 'Pick every system controllable near x = 0.', difficulty: 3,
  generate: (r) => {
    const n = r.pick([3, 4]), pool = RK_POOL[n]!, names = Object.keys(pool);
    for (let tries = 0; tries < 40; tries++) {
      const kinds = r.shuffle([...names]).slice(0, 4), yes = kinds.filter((k) => rkOk(n, pool[k]!)).length;
      if (yes >= 1 && yes <= 3) return { n, kinds };
    }
    return { n: 3, kinds: ['fills', 'regular', 'dipall', 'low'] };
  },
  scene: ({ n }) => scene2([-3.2, -1.6, 9.6, 4.2],
    ...rankEls(n, [{ h: 3, d: true }], true, false),
    txt([0, 3.85], 'example: rank vs x', 'fixed', 14),
    txt([6.6, 3.3], `q ∈ ℝ${sup(n)}`, 'given', 22),
    txt([6.6, 2.3], 'Δ¹: inputs', 'fixed', 15), txt([6.6, 1.6], 'Δⁱ: level i', 'given', 15), txt([6.6, 0.9], 'all: every level', 'accent', 15),
    txt([6.6, -0.4], 'dips: irregular', 'fixed', 14)),
  widget: ({ n, kinds }) => ({ k: 'pick', options: kinds.map((kd) => card([-2.8, -0.75, 3.9, 3.7], ...rankEls(n, RK_POOL[n]![kd]!))) }),
  truth: ({ n, kinds }) => kinds.map((kd, k) => (rkOk(n, RK_POOL[n]![kd]!) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ n }) => [truthText([6.6, -1.1], `all = ${n} at x = 0`, 18), seg([-2, 3], [2, 3], 'truth', 2.5), truthPoint([0, 3])],
  hints: ({ n }) => [
    [ring([0, 2 * rkSy(n)], 0.45)],
    [note([3.2, 3.85], 'read the top', 14)],
    [seg([-2, 3], [2, 3], 'hint', 2.5, true), note([3.2, -1.2], `need ${n} at x = 0`, 14)],
    [nudge([0.9, 2 * rkSy(n) - 0.4], [0.1, 2 * rkSy(n) - 0.05]), note([1.7, 1.2 * rkSy(n)], 'a dip…', 13), nudge([0.9, 3.55], [0.15, 3.1]), note([1.7, 3.85], '…can refill', 13)],
  ],
  misconceptions: [
    { test: (p, { n, kinds }) => kinds.some((kd, k) => rkOk(n, RK_POOL[n]![kd]!) && RK_POOL[n]![kd]!.some((l) => l.d) && !p.includes(k)), hint: () => [note([3.2, -1.2], 'higher brackets can fill in', 14)] },
    { test: (p, { n, kinds }) => p.some((k) => !rkOk(n, RK_POOL[n]![kinds[k]!]!)), hint: () => [note([3.2, -1.2], 'top line must reach n', 14)] },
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

// Bracket size 2Jm s / (J + m s²)², s = ℓ + d (J: body inertia, m: leg mass): largest where 3 m s² = J.
// The curve of this size over ℓ is drawn above the number line (base HP_B, peak height HP_H).
interface HpI { m: number; sStar: number; d: number }
const hpJ = ({ m, sStar }: HpI) => 3 * m * sStar * sStar;
const hpF = (i: HpI, l: number) => { const s = l + i.d, J = hpJ(i); return (2 * J * i.m * s) / (J + i.m * s * s) ** 2; };
const HP_B = 0.85, HP_H = 0.95;
const hpY = (i: HpI, l: number) => HP_B + (HP_H * hpF(i, l)) / hpF(i, i.sStar - i.d);
const hpCurve = (i: HpI, role: Role, dash: boolean, width = 2.5): El2 => poly(Array.from({ length: 61 }, (_, k) => clP([k * 0.05, hpY(i, k * 0.05)])), role, width, dash);
P.push(defineProbe<HpI, number>({
  id: 'nonholonomic.hopper-growth/peak-leg', concept: 'nonholonomic.hopper-growth', pattern: 'place-point', prompt: 'Where is the bracket largest? Set ℓ.', difficulty: 4,
  generate: (r) => ({ m: r.pick([1, 2]), sStar: r.pick([1, 1.5, 2]), d: r.pick([0.3, 0.5]) }),
  scene: (i) => scene2([-1.3, -0.75, 4.7, 2.75],
    { k: 'numberline', from: 0, to: 3, step: 0.5, role: 'fixed' },
    txt([1.7, 2.5], '|[g₁, g₂]| = 2 J m s / (J + m s²)²', 'accent', 22),
    txt([0.3, 2.12], 's = ℓ + d', 'given', 17), txt([1.3, 2.12], `J = ${n(hpJ(i))}`, 'given', 17), txt([2.2, 2.12], `m = ${i.m}`, 'given', 17), txt([3.1, 2.12], `d = ${i.d}`, 'given', 17),
    seg([0, HP_B], [3, HP_B], 'fixed', 1, true), txt([3.75, HP_B], 'size 0', 'fixed', 12),
    circ([-i.d, 0.45], 0.14, 'given', true), txt([-i.d, 0.68], 'body', 'fixed', 12),
    seg([-i.d, 0.45], [0, 0.45], 'given', 3), txt([1.5, -0.5], 'leg length ℓ', 'fixed', 14)),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.1, start: 3, display: 'numberline' }),
  truth: (i) => cl(i.sStar - i.d),
  tolerance: 0.15,
  live: (i, p) => [seg([-i.d, 0.45], [p, 0.45], 'pred', 4), pt([p, 0.45], 'pred', undefined, 7), seg([p, 0.45], [p, 0.06], 'pred', 1, true)],
  reveal: (i) => {
    const t = cl(i.sStar - i.d);
    return [hpCurve(i, 'truth', false, 3), truthPoint([t, cl(HP_B + HP_H)]), seg([t, HP_B + HP_H], [t, 0], 'truth', 1.5, true),
      truthPoint([t, 0], `ℓ = ${n(t)}`), truthText([3.85, 1.35], `s = ${n(i.sStar)}`, 18), txt([3.85, 1.15], `3·${i.m}·${n(i.sStar)}² = ${n(hpJ(i))}`, 'truth', 14)];
  },
  hints: (i) => {
    const t = i.sStar - i.d, lo = Math.max(0, t - 0.4), hi = Math.min(3, t + 0.4);
    return [
      [box([1.7, 2.5], 3.4, 0.3)],
      [...[0, 1, 2, 3].map((l) => mark(clP([l, hpY(i, l)]))), note([3.85, 1.75], 'rises, then falls', 14)],
      [{ k: 'interval', a: cl(lo), b: cl(hi), y: 0, role: 'hint' }],
      [hpCurve(i, 'hint', true), note([3.85, 1.4], 'peak: 3m s² = J', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p > i.sStar - i.d + 0.6, hint: () => [note([1.5, -0.25], 'too long: the bottom wins', 14)] },
    { test: (p, i) => p < i.sStar - i.d - 0.6, hint: () => [note([1.5, -0.25], 'too short: s is tiny', 14)] },
  ],
}));

// States (ψ, ℓ, θ): g₁ = (1, 0, −a(ℓ)) swings the leg, g₂ = (0, 1, 0) extends it, [g₁, g₂] = −∂g₁/∂ℓ = (0, 0, a′(ℓ))
// points straight along θ, out of the plane of g₁, g₂: r = (2, 3), κ = 2.
interface HsI { l: number; ask: 'r1' | 'r2' }
const hsG1 = (l: number): V3 => [1.5, 0, cl(-1.5 * hopA(l))];
const HS_G2: V3 = [0, 1.5, 0], HS_B: V3 = [0, 0, 1.4];
P.push(defineProbe<HsI, number>({
  id: 'nonholonomic.hopper-growth/span', concept: 'nonholonomic.hopper-growth', pattern: 'count', prompt: 'How many independent directions here?', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'r1' ? 'Inputs only: how many independent directions?' : 'Inputs plus bracket: how many independent directions?'),
  generate: (r) => ({ l: r.pick([0.5, 1, 1.5]), ask: r.pick(['r1', 'r2', 'r2'] as const) }),
  scene: ({ l }) => scene3([
    { k: 'arrow3', from: [0, 0, 0], to: [2.3, 0, 0], role: 'fixed', width: 1.5, label: 'ψ' },
    { k: 'arrow3', from: [0, 0, 0], to: [0, 2.3, 0], role: 'fixed', width: 1.5, label: 'ℓ' },
    { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 2.3], role: 'fixed', width: 1.5, label: 'θ' },
    { k: 'arrow3', from: [0, 0, 0], to: hsG1(l), role: 'accent', width: 3.5, label: 'g₁ swing' },
    { k: 'arrow3', from: [0, 0, 0], to: HS_G2, role: 'accent', width: 3.5, label: 'g₂ extend' },
    { k: 'arrow3', from: [0, 0, 0], to: HS_B, role: 'given', width: 3.5, label: '[g₁, g₂]' },
    { k: 'text3', at: [0, 0, -1.6], text: `leg ℓ = ${n(l)}`, role: 'given', size: 15 },
    { k: 'text3', at: [0, 0, -2.0], text: 'q = (ψ, ℓ, θ)', role: 'fixed', size: 14 },
  ], { distance: 7.5, target: [0.4, 0.4, 0], yaw: 0.75, pitch: 0.4 }),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ ask }) => (ask === 'r1' ? 2 : 3),
  reveal: ({ l, ask }) => [
    { k: 'plane3', point: [0, 0, 0], normal: v3(normalize([hopA(l), 0, 1])), size: 2.6, role: 'truth', opacity: 0.25 },
    { k: 'text3', at: [0, 0, 2.9], text: ask === 'r1' ? 'r₁ = 2: a plane' : 'r = (2, 3), κ = 2', role: 'truth', size: 17 },
  ],
  hints: ({ l, ask }) => ask === 'r1' ? [
    [ring3(hsG1(l), 0.3), ring3(HS_G2, 0.3)],
    [note3([0, 0, -2.4], 'level 1: inputs only')],
    [note3([0, 0, 2.9], 'not the bracket')],
    [{ k: 'plane3', point: [0, 0, 0], normal: v3(normalize([hopA(l), 0, 1])), size: 2.6, role: 'hint', opacity: 0.2 }],
  ] : [
    [ring3([0, 0, 0], 0.35)],
    [note3([0, 0, -2.4], 'g₁, g₂ make a plane')],
    [{ k: 'plane3', point: [0, 0, 0], normal: v3(normalize([hopA(l), 0, 1])), size: 2.6, role: 'hint', opacity: 0.2 }],
    [ring3(HS_B, 0.3), note3([0, 0, 2.9], 'bracket leaves it?')],
  ],
  misconceptions: [
    { test: (p, { ask }) => ask === 'r2' && p === 2, hint: () => [note3([0, 0, 3.3], 'θ is off the plane')] },
    { test: (p, { ask }) => ask === 'r2' && p > 3, hint: () => [note3([0, 0, 3.3], 'only 3 states')] },
    { test: (p, { ask }) => ask === 'r1' && p === 3, hint: () => [note3([0, 0, 3.3], 'brackets are level 2')] },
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

// Rank of Δ², Δ³ at a pose. [g₁, g₂] = 2k sin(ψ₁ − ψ₂) ∂θ vanishes when ψ₁ = ψ₂ (irregular there), but
// [g₁, [g₁, g₂]] = 2k cos(ψ₁ − ψ₂) ∂θ does not: rank 3 with level 3 everywhere, so still controllable.
interface SkI { p1: number; p2: number; ask: 2 | 3 }
const SK_S: Stair = { o: [3.4, -2.5], c: 0.45, gap: 1.2 };
const skRank = ({ p1, p2, ask }: SkI) => (ask === 3 || p1 !== p2 ? 3 : 2);
P.push(defineProbe<SkI, number>({
  id: 'nonholonomic.space-robot-growth/rank-at-pose', concept: 'nonholonomic.space-robot-growth', pattern: 'count', prompt: 'What is the rank at this pose?', difficulty: 3,
  promptFor: ({ ask }) => (ask === 2 ? 'Rank up to level 2 at this pose?' : 'Rank up to level 3 at this pose?'),
  generate: (r) => {
    const eq = r() < 0.6, [p1, p2] = eq ? r.pick<[number, number]>([[0, 0], [30, 30], [-30, -30]]) : r.pick<[number, number]>([[30, -30], [0, 45], [-45, 20], [60, 0]]);
    return { p1, p2, ask: eq ? r.pick<2 | 3>([2, 2, 3]) : r.pick<2 | 3>([2, 3]) };
  },
  scene: (i) => scene2([-4.6, -3.4, 8.6, 3.2],
    ...robotEls([-1.8, 0.4], 0, i.p1 * D, i.p2 * D, 'given', 1.1, true),
    txt([-1.8, -1.6], `ψ₁ = ${angTxt(i.p1)}, ψ₂ = ${angTxt(i.p2)}`, 'given', 16),
    txt([4.6, 2.7], 'q = (ψ₁, ψ₂, θ)', 'given', 16),
    txt([4.6, 2.0], '[g₁, g₂] ∝ sin(ψ₁ − ψ₂) ∂_θ', 'accent', 15),
    txt([4.6, 1.3], '[g₁, [g₁, g₂]] ∝ cos(ψ₁ − ψ₂) ∂_θ', 'accent', 15),
    txt([4.6, 0.6], 'g₁, g₂: arms (+ θ)', 'fixed', 13),
    ...stairAxis(SK_S, 3), ...barCells(SK_S, 0, 2), txt(addP(barTop(SK_S, 0, 2), [0, 0.3]), '2', 'given', 14),
    seg([SK_S.o[0] - 0.6, SK_S.o[1] + 3 * SK_S.c], [barX(SK_S, 2) + 0.6, SK_S.o[1] + 3 * SK_S.c], 'fixed', 1.2, true),
    txt([barX(SK_S, 2) + 1.0, SK_S.o[1] + 3 * SK_S.c], 'n = 3', 'fixed', 12),
    txt(addP(barTop(SK_S, i.ask - 1, 3), [0, 0.4]), '?', 'ghost', 22)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: skRank,
  reveal: (i) => {
    const eq = i.p1 === i.p2, h = [2, eq ? 2 : 3, 3];
    return [...h.slice(0, i.ask).flatMap((hh, k) => [...barCells(SK_S, k, hh, 'truth', 0, false)]),
      truthText([4.6, -0.2], i.ask === 2 && eq ? 'irregular here' : i.ask === 3 ? 'controllable' : 'regular here', 17)];
  },
  hints: (i) => {
    const d = i.p1 - i.p2, v = i.ask === 2 ? Math.sin(d * D) : Math.cos(d * D);
    return [
      [box([4.6, 1.65], 5.6, 1.5)],
      [note([-1.8, -2.2], `ψ₁ − ψ₂ = ${angTxt(d)}`, 14)],
      [note([4.6, -0.8], 'between 2 and 3', 14)],
      [note([4.6, -1.35], `${i.ask === 2 ? 'sin' : 'cos'}(${angTxt(d)}) = ${n(v)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ask === 2 && i.p1 === i.p2 && p === 3, hint: () => [note([1.5, 3.0], 'sin 0 = 0: nothing new', 14)] },
    { test: (p, i) => i.ask === 2 && i.p1 !== i.p2 && p === 2, hint: () => [note([1.5, 3.0], 'sin ≠ 0 here: new', 14)] },
    { test: (p, i) => i.ask === 3 && p === 2, hint: () => [note([1.5, 3.0], 'cos part is never 0', 14)] },
    { test: (p) => p > 3, hint: () => [note([1.5, 3.0], 'only 3 states', 14)] },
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
  scene: ({ th }) => scene2([-4.6, -3.4, 9.6, 3.4],
    ...['x', 'y', 'θ', 'φ'].map((h, c) => txt([DR_X(c), 2.85], h, 'fixed', 18)),
    ...drRows(th).flatMap((row, j): El2[] => [
      txt([-1.4, DR_Y(j)], DR_ROWS[j]!, j < 2 ? 'given' : 'accent', 17), txt([-4.1, DR_Y(j)], `level ${DR_LV[j]}`, 'fixed', 13),
      ...row.map((v, c) => txt([DR_X(c), DR_Y(j)], j < 3 ? numTxt(v) : '?', j < 3 ? 'given' : 'ghost', 19)),
    ]),
    seg([1.6, 2.5], [1.6, -1.95], 'fixed', 1), seg([-4.5, 0.55], [7.6, 0.55], 'fixed', 0.8, true), seg([-4.5, -0.35], [7.6, -0.35], 'fixed', 0.8, true),
    txt([4.4, -2.7], `heading θ = ${th}°`, 'fixed', 14)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ k }) => (k === 1 ? 2 : k === 2 ? 3 : 4),
  reveal: ({ th, k }) => [truthText([-1.4, -2.7], `r${sub(k)} = ${k === 1 ? 2 : k === 2 ? 3 : 4}`, 22),
    ...drRows(th).slice(3).map((row, jj) => truthText([DR_X(4) + 0.6, DR_Y(jj + 3)], `= ${tuple(row.map(numTxt))}`, 16))],
  hints: ({ k }) => {
    const last = DR_LV.lastIndexOf(k);
    return [
      [box([1.6, (DR_Y(0) + DR_Y(last)) / 2], 12.4, DR_Y(0) - DR_Y(last) + 0.8)],
      [note([4.4, -3.15], 'count new directions', 14)],
      [note([-1.4, -3.15], `at most ${Math.min(4, last + 1)}`, 14)],
      k === 3 ? [box([DR_X(1.5), DR_Y(3)], 5.6, 0.7), note([DR_X(4) + 0.4, DR_Y(3)], '∂(row 3)/∂θ', 13), note([DR_X(4) + 0.4, DR_Y(4)], 'roll: no θ̇ → 0', 13)]
        : [box([DR_X(1.5), DR_Y(2)], 5.6, 0.7), note([DR_X(4) + 0.4, DR_Y(2)], 'new: sideways', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => k === 3 && p === 5, hint: () => [note([4.4, 3.3], 'a zero row adds nothing', 14)] },
    { test: (p, { k }) => k === 3 && p === 3, hint: () => [note([4.4, 3.3], 'row 4 has no φ: new', 14)] },
  ],
}));

// Level 3: [g_turn, [g_roll, g_turn]] = ∂/∂θ (sin θ, −cos θ) = (cos θ, sin θ): back along the heading.
const dhTruth = ({ th }: DdI): V2 => clP(mulP(u(th), 1.6));
P.push(defineProbe<DdI, V2>({
  id: 'nonholonomic.disk-growth/heading-bracket', concept: 'nonholonomic.disk-growth', pattern: 'place-vector', prompt: 'Draw the bracket of turn with v.', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330]) }),
  scene: (i) => scene2([-4.6, -3.6, 4.6, 3.6],
    { k: 'grid', step: 1, role: 'fixed' },
    ...diskEls([0, 0], i.th * D, 'given', 1.1),
    seg([0, 0], mulP(u(i.th), 2.4), 'fixed', 1.2, true), txt(mulP(u(i.th), 2.85), 'θ', 'fixed', 15),
    arr([0, 0], ddTruth(i), 'accent', 'v', 2.5),
    txt([-2.6, 3.1], 'v = [g_roll, g_turn]', 'accent', 17), txt([2.6, 3.1], 'draw [g_turn, v]', 'given', 17)),
  widget: ({ th }) => ({ k: 'vector', from: [0, 0], start: clP(mulP(u(th + 135), 1.5)), snap: 0.1 }),
  truth: dhTruth,
  judge: (p, i) => { const e = angGap(angOf(p), angOf(dhTruth(i))); return { ok: lenP(p) > 0.4 && lenP(p) < 3.4 && e <= 20 * D, err: e }; },
  reveal: (i) => [truthArrow([0, 0], dhTruth(i), 'along θ'), truthText([2.6, -3.1], 'r = (2, 3, 4)', 18)],
  hints: (i) => {
    const v = ddTruth(i), v2 = clP(mulP(u(i.th - 90 + 30), 1.6)), dv = subP(v2, v), tip = addP(v, mulP(dv, 1.3 / lenP(dv)));
    return [
      [ring(mulP(v, 0.6), 0.6)],
      [note([2.6, -2.3], '[g_turn, v] = ∂v/∂θ', 14)],
      [arr([0, 0], v2, 'hint', 'θ + 30°', 2), note([-2.6, -3.1], 'v as θ grows', 14)],
      [seg(v, v2, 'hint', 1.5, true), arr(v, tip, 'hint', 'change', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angGap(angOf(p), angOf(ddTruth(i))) < 25 * D || angGap(angOf(p), angOf(ddTruth(i)) + Math.PI) < 25 * D, hint: () => [note([0, -3.3], 'sideways was level 2', 14)] },
    { test: (p, i) => angGap(angOf(p), angOf(dhTruth(i)) + Math.PI) < 25 * D, hint: () => [note([0, -3.3], 'v turns with θ', 14)] },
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

// [g₁, [g₁, g₂]] = (−sin θ, cos θ, 0, 0) / (l cos² φ): drive, then the heading turn [g₁, g₂] = −∂θ / (l cos² φ),
// bracketed with drive again: −(∂g₁/∂θ)(−1 / (l cos² φ)), a slide to the car's left.
interface CdirI { th: number; phi: number }
const cdTruth = ({ th }: CdirI): V2 => clP(mulP(u(th + 90), 1.8));
P.push(defineProbe<CdirI, V2>({
  id: 'nonholonomic.car-growth/slide-direction', concept: 'nonholonomic.car-growth', pattern: 'place-vector', prompt: 'Draw the bracket of drive with this turn.', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330]), phi: r.pick([10, 20, 30]) }),
  scene: (i) => {
    const p: Pz = { x: 0, y: 0, t: i.th * D };
    return scene2([-4.6, -3.6, 4.6, 3.6],
      { k: 'grid', step: 1, role: 'fixed' },
      ...carEls(p, i.phi * D, 'given', 1.0, 0.8),
      arr([0, 0], mulP(u(i.th), 2.4), 'given', 'g₁ drive', 2.5),
      ...curl([0, 0], 0.75, i.th + 150, i.th + 60, 'accent'),
      txt([-2.6, 3.1], '[g₁, g₂]: turn ↻', 'accent', 16), txt([2.6, 3.1], `steer φ = ${i.phi}°`, 'fixed', 15),
      txt([2.6, -3.1], 'draw [g₁, [g₁, g₂]]', 'given', 16));
  },
  widget: ({ th }) => ({ k: 'vector', from: [0, 0], start: clP(mulP(u(th + 200), 1.5)), snap: 0.1 }),
  truth: cdTruth,
  judge: (p, i) => { const e = angGap(angOf(p), angOf(cdTruth(i))); return { ok: lenP(p) > 0.4 && lenP(p) < 3.4 && e <= 20 * D, err: e }; },
  reveal: (i) => [truthArrow([0, 0], cdTruth(i), 'slide'), truthText([-2.6, -3.1], 'r = (2, 3, 4)', 18)],
  hints: (i) => {
    const g = mulP(u(i.th), 2.4), g2 = mulP(u(i.th - 30), 2.4), dg = subP(g2, g), tip = addP(g, mulP(dg, 1.3 / lenP(dg)));
    return [
      [ring(mulP(u(i.th), 2.0), 0.5)],
      [note([-2.6, 2.4], '= −(∂g₁/∂θ) · turn', 13)],
      [arr([0, 0], g2, 'hint', 'turned ↻', 2), note([-2.6, -2.4], 'drive as θ drops', 13)],
      [seg(g, g2, 'hint', 1.5, true), arr(g, tip, 'hint', 'change', 3), note([2.6, 2.4], 'bracket: minus that', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { th }) => angGap(angOf(p), th * D) < 25 * D || angGap(angOf(p), th * D + Math.PI) < 25 * D, hint: () => [note([0, -2.4], 'not along the drive', 14)] },
    { test: (p, i) => angGap(angOf(p), angOf(cdTruth(i)) + Math.PI) < 25 * D, hint: () => [note([0, -2.4], 'sign: minus the change', 14)] },
  ],
}));

// |[g₁, [g₁, g₂]]| = 1 / (l cos² φ): sideways slide rate blows up as φ → 90°. The φ axis stops where the
// rate reaches the top of the plot (1 / (l cos² φmax) = 8), so the target curve is never clipped flat.
interface CsI { l: number }
const csP = memo((l: number) => mkPlot(0, Math.acos(Math.sqrt(1 / (8 * l))) / D, 0, 8, 6, 9, 0, 0));
const csF = (l: number) => (deg: number) => 1 / (l * Math.cos(deg * D) ** 2);
P.push(defineProbe<CsI, number[]>({
  id: 'nonholonomic.car-growth/slide-rate', concept: 'nonholonomic.car-growth', pattern: 'sketch-curve', prompt: 'Sketch the sideways bracket as steering grows.', difficulty: 3,
  generate: (r) => ({ l: r.pick([0.5, 1, 2]) }),
  scene: ({ l }) => scene2([-8.6, -1.6, 10.4, 7.6],
    ...carEls({ x: -7.2, y: 2.4, t: 0 }, 60 * D, 'given', 2.4, 1.3), txt([-6.0, 1.2], `ℓ = ${n(l)}`, 'given', 18),
    arr([-3.9, 3.0], [-3.9, 4.3], 'accent', 'slide', 2.5),
    txt([-5.0, 6.4], '|[g₁, [g₁, g₂]]|', 'accent', 20), txt([-5.0, 5.6], '= 1 / (ℓ cos²φ)', 'accent', 20),
    ...axesP(csP(l), 'φ', 'rate', [2, 4, 6, 8], [0, 30, 60, ...(csP(l).x1 > 66 ? [csP(l).x1] : [])], (v) => `${n(v, 0)}°`)),
  widget: ({ l }) => skW(csP(l)),
  truth: ({ l }) => skT(csP(l), csF(l)),
  reveal: ({ l }) => [...curveP(csP(l), csF(l), 0, csP(l).x1, 'truth', 3, false, 60), truthText(addP(csP(l).P(csP(l).x1, 8), [-0.6, 0.45]), '→ ∞ at 90°', 14)],
  hints: ({ l }) => {
    const p = csP(l);
    return [
      [ring(p.P(0, 1 / l), 0.5)],
      [note([4.5, 7.3], 'cos φ → 0 near 90°', 14)],
      [mark(p.P(0, 1 / l), n(1 / l)), mark(p.P(45, 2 / l), n(2 / l))],
      [mark(p.P(60, 4 / l), n(4 / l))],
    ];
  },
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
  reveal: ({ t }) => [...treeEls(t, 4.2 - ((tLen(t) - 1) * 1.4) / 2, -3.3, 1.4, 0.7, 'truth'), truthText([7.8, 1.2], `ℓ = ${tLen(t)}`, 22), truthText([7.8, 0.5], `lives in Δ${sup(tLen(t))}`, 18)],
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
    // four different products: retry a draw that repeats a card already shown
    const add = (L: number) => { for (let tries = 0; tries < 30; tries++) { const t = tRand(r, L); if (!ts.some((o) => tStr(o) === tStr(t))) { ts.push(t); return; } } };
    for (let k = 0; k < hits; k++) add(T);
    while (ts.length < 4) add(r.pick(others));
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
    ...[0, 1, 2].map((j) => arr([-2.9 + j * 2.6, 0.6], [-2.3 + j * 2.6, 0.6], 'fixed', undefined, 1.5))),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k }) => k + 1,
  reveal: ({ k, c }) => {
    // the z-entry of each product in the chain, length 1 … k + 2: c xᵏ → … → c·k! → 0
    const N = k + 2, X = (j: number) => -4.0 + (j * 8) / (N - 1);
    const coef = (j: number) => { let co = c; for (let i = 0; i < j; i++) co *= k - i; return co; };
    const z = (j: number) => (j > k ? '0' : j === k ? String(coef(j)) : poww(coef(j), k - j));
    return [
      ...Array.from({ length: N }, (_, j): El2[] => [
        txt([X(j), -0.65], z(j), 'truth', 18), txt([X(j), -1.15], `ℓ = ${j + 1}`, 'truth', 12),
        ...(j < N - 1 ? [arr([X(j) + 0.55, -0.65], [X(j + 1) - 0.55, -0.65], 'truth', undefined, 1.5)] : []),
      ]).flat(),
      rect(X(k) - 0.45, -0.95, X(k) + 0.45, -0.35, 'truth', false, 2),
      seg([X(N - 1) - 0.25, -0.9], [X(N - 1) + 0.25, -0.4], 'truth', 2),
      truthText([0, -2.4], `longest: ℓ = ${k + 1}`, 20),
    ];
  },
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
  { g1: '(cos z, sin z, 0)', g2: '(0, 0, 1)', nil: false },
  { g1: '(1, 0, 0)', g2: '(0, cos x, sin x)', nil: false },
];
P.push(defineProbe<NpI, number[]>({
  id: 'nonholonomic.nilpotent-lie-algebra/pick-nilpotent', concept: 'nonholonomic.nilpotent-lie-algebra', pattern: 'pick-picture', prompt: 'Pick every pair that generates a nilpotent algebra.', difficulty: 3,
  generate: (r) => {
    const yes = r.int(1, 3), nil = r.shuffle([0, 1, 2, 3]).slice(0, yes), no = r.shuffle([4, 5, 6, 7]).slice(0, 4 - yes);
    return { ids: r.shuffle([...nil, ...no]) };
  },
  scene: () => scene2([-5, -2.6, 5, 2.6],
    txt([0, 2.0], '[g₁, [g₁, … [g₁, g₂]]]', 'given', 22), txt([0, 1.3], '[g₂, [g₁, g₂]], [g₂, [g₂, [g₁, g₂]]], …', 'given', 18),
    arr([0, 0.85], [0, 0.2], 'fixed', undefined, 2), txt([0, -0.2], 'every product → 0?', 'accent', 22),
    txt([0, -1.5], 'nilpotent: every long', 'fixed', 14), txt([0, -2.0], 'product vanishes', 'fixed', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card([-2.4, -1.2, 2.4, 1.2], txt([0, 0.45], `g₁ = ${NP_POOL[j]!.g1}`, 'given', 17), txt([0, -0.45], `g₂ = ${NP_POOL[j]!.g2}`, 'given', 17))) }),
  truth: ({ ids }) => ids.map((j, k) => (NP_POOL[j]!.nil ? k : -1)).filter((k) => k >= 0),
  reveal: ({ ids }) => [truthText([3.4, 0.6], 'polynomials die out', 16),
    ...(ids.includes(6) ? [truthText([-3.0, -0.75], '[g₂, [g₁, g₂]] = g₁', 16), ...curl([-3.0, -1.35], 0.3, 200, -20, 'truth'), truthText([-3.0, -2.0], 'never dies', 14)] : [])],
  hints: () => [
    [box([0, 1.65], 6.6, 1.45)],
    [note([-3.4, 0.6], 'with ∂ₓ: z ↦ d/dx', 14)],
    [note([3.4, 0.6], 'x³ → 3x² → 6x → 6 → 0', 14)],
    [note([3.4, -0.6], 'eˣ, sin x: never 0', 14), note([-3.4, -0.6], 'try [g₂, ·] too', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => ids[k] === 6), hint: () => [note([0, 2.45], '[g₂, [g₁, g₂]] = g₁ again', 14)] },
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
  reveal: ({ pairs }) => {
    const rev = pairs.find(([i, j]) => i > j);
    return [truthText([0, -2.0], 'keep A < B', 20),
      ...(rev ? [truthText([0, -0.5], `[g${sub(rev[0])}, g${sub(rev[1])}] = −[g${sub(rev[1])}, g${sub(rev[0])}]: same direction`, 16)] : [])];
  },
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
interface PvI { m: number; v: Verdict; t: Tree; order: Verdict[] }
/** The Hall rules that a length-3 product [X, Y] of generators breaks: Y must be a Hall element
 *  ('inner'), X < Y in the ordered basis ('order'), and if Y = [P, Q] then P ≤ X ('left'). */
function hallFails(t: Tree): Verdict[] {
  const [X, Y] = t as [Tree, Tree], out: Verdict[] = [];
  if (typeof Y !== 'number' && !((Y[0] as number) < (Y[1] as number))) out.push('inner');
  if (typeof X !== 'number' && typeof Y === 'number') out.push('order');
  if (typeof Y !== 'number' && typeof X === 'number' && (Y[0] as number) > X) out.push('left');
  return out;
}
/** A product that breaks exactly the rule v (or none, for 'pass'), with generators 1 … m. */
function hallCand(r: Rng, v: Verdict, m: number): Tree {
  for (let tries = 0; tries < 200; tries++) {
    const a = r.int(1, m), b = r.int(1, m), c = r.int(1, m);
    if (b === c) continue;
    const t: Tree = v === 'order' ? [[Math.min(b, c), Math.max(b, c)], a] : [a, [b, c]], f = hallFails(t);
    if (v === 'pass' ? f.length === 0 : f.length === 1 && f[0] === v) return t;
  }
  return v === 'pass' ? [1, [1, 2]] : v === 'order' ? [[1, 2], 1] : v === 'left' ? [1, [2, 3]] : [3, [2, 1]];
}
const hallGens = (m: number) => Array.from({ length: m }, (_, k) => `g${sub(k + 1)}`);
const hallPairs = (m: number) => pgCols(m).map(([i, j]) => `[g${sub(i)}, g${sub(j)}]`);
P.push(defineProbe<PvI, number>({
  id: 'nonholonomic.philip-hall-basis/verdict', concept: 'nonholonomic.philip-hall-basis', pattern: 'pick-picture', prompt: 'Does this product pass the Hall rules?', difficulty: 3,
  generate: (r) => {
    const v = r.pick(['pass', 'pass', 'order', 'left', 'inner'] as Verdict[]), m = r.pick([3, 4]);
    return { m, v, t: hallCand(r, v, m), order: perm(r, ['pass', 'order', 'left', 'inner'] as Verdict[]) };
  },
  scene: ({ m, t }) => {
    const [X, Y] = t as [Tree, Tree], gs = hallGens(m), ps = hallPairs(m), gx = (k: number) => (k - (m - 1) / 2) * 1.2, px = (k: number) => (k - (ps.length - 1) / 2) * 1.95;
    return scene2([-6.4, -3.2, 6.4, 3.0],
      ...gs.flatMap((s0, k): El2[] => [txt([gx(k), 2.6], s0, 'given', 17), txt([gx(k) + 0.6, 2.6], '<', 'fixed', 17)]),
      ...ps.flatMap((s0, k): El2[] => [txt([px(k), 2.0], s0, 'given', 16), ...(k < ps.length - 1 ? [txt([px(k) + 0.975, 2.0], '<', 'fixed', 16)] : [])]),
      txt([0, 1.45], 'ordered basis', 'fixed', 13),
      txt([0, 0.3], tStr(t), 'given', 34),
      txt([-2.2, -1.4], `X = ${tStr(X)}`, 'accent', 18), txt([2.2, -1.4], `Y = ${tStr(Y)}`, 'accent', 18),
      txt([0, -2.4], '[X, Y]', 'fixed', 15));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((v) => textCard(V_TXT[v], 22)) }),
  truth: ({ v, order }) => at(order, v),
  reveal: ({ v, t }) => {
    const [X, Y] = t as [Tree, Tree], why = v === 'pass' ? 'all three hold'
      : v === 'order' ? `${tStr(X)} > ${tStr(Y)}`
      : v === 'inner' ? `${tStr(Y)}: not Hall`
      : `left of Y: ${tStr((Y as [Tree, Tree])[0])} > ${tStr(X)}`;
    return [rect(-3.5, -1.75, -0.9, -1.05, 'truth', false, 2), rect(0.7, -1.75, 3.7, -1.05, 'truth', false, 2),
      truthText([0, -0.75], why, 17), truthText([0, -2.9], V_TXT[v], 20)];
  },
  hints: ({ t }) => [
    [box([0, 0.3], tStr(t).length * 0.3 + 0.6, 1.0)],
    [note([-4.4, -2.4], 'Y in list?', 15)],
    [note([4.4, -2.4], 'X < Y?', 15)],
    [note([4.4, -2.9], 'left of Y ≤ X?', 15)],
  ],
  misconceptions: [
    { test: (p, { v, order }) => order[p] === 'pass' && v !== 'pass', hint: () => [note([0, -2.9], 'check all three rules', 14)] },
    { test: (p, { v, order }) => v === 'pass' && order[p] === 'left', hint: () => [note([0, -2.9], 'left of Y ≤ X: fine', 14)] },
    { test: (p, { v, order }) => v === 'inner' && order[p] === 'left', hint: () => [note([0, -2.9], 'is Y itself Hall?', 14)] },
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
  reveal: ({ m }) => {
    const cols = pgCols(m), cell = (k: number, i: number, j: number): V2 => [PG_X(cols.findIndex(([a, b]) => a === i && b === j)), PG_Y(k - 1)];
    // Jacobi: [g₁,[g₂,g₃]] + [g₂,[g₃,g₁]] + [g₃,[g₁,g₂]] = 0, so the dropped cell is fixed by the two kept ones.
    const jac = m >= 3 ? [cell(1, 2, 3), cell(2, 1, 3), cell(3, 1, 2)] : [];
    return [
      ...cols.flatMap(([i], c) => Array.from({ length: m }, (_, k): El2 => txt([PG_X(c), PG_Y(k)], k + 1 >= i ? '✓' : '✗', k + 1 >= i ? 'truth' : 'fixed', 20))),
      ...(m >= 3 ? [poly(jac.map((q) => addP(q, [0.45, 0.2])), 'truth', 2, true), truthText([6.6, -1.6], 'Jacobi: sum 0', 15)] : []),
      truthText([6.6, -2.6], `= ${(m ** 3 - m) / 3}`, 22),
    ];
  },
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

// The Hall basis for two generators built up to length 5. Elements are ordered by length, then by the
// order they were made; [A, B] is kept when A, B are kept, A < B, and, if B = [C, D], C ≤ A.
const hallBasis2 = memo((L: number): Tree[] => {
  const H: Tree[] = [1, 2], key = (t: Tree) => tStr(t);
  for (let len = 2; len <= L; len++) {
    const idx = new Map(H.map((t, k) => [key(t), k]));
    const add: Tree[] = [];
    for (const A of H) for (const B of H) {
      if (tLen(A) + tLen(B) !== len || idx.get(key(A))! >= idx.get(key(B))!) continue;
      if (typeof B !== 'number' && idx.get(key(B[0]))! > idx.get(key(A))!) continue;
      add.push([A, B]);
    }
    H.push(...add);
  }
  return H;
});
const isHall2 = (t: Tree) => hallBasis2(5).some((h) => tStr(h) === tStr(t));
/** Why a two-generator product of length 5 is not a Hall element (or '✓'). */
function hall5Why(t: Tree): string {
  if (isHall2(t)) return '✓';
  const [X, Y] = t as [Tree, Tree];
  if (!isHall2(Y) || !isHall2(X)) return 'inner not Hall';
  if (tLen(X) > tLen(Y)) return 'X > Y';
  return 'left of Y > X';
}
const H5_YES: Tree[] = [[1, [1, [1, [1, 2]]]], [2, [1, [1, [1, 2]]]], [2, [2, [1, [1, 2]]]], [2, [2, [2, [1, 2]]]], [[1, 2], [1, [1, 2]]], [[1, 2], [2, [1, 2]]]];
const H5_NO: Tree[] = [[1, [2, [1, [1, 2]]]], [1, [2, [2, [1, 2]]]], [[1, [1, 2]], [1, 2]], [[2, [1, 2]], [1, 2]], [2, [1, [2, [1, 2]]]], [1, [1, [2, [1, 2]]]]];
interface H5I { ts: Tree[] }
P.push(defineProbe<H5I, number[]>({
  id: 'nonholonomic.philip-hall-construction/length-5-pick', concept: 'nonholonomic.philip-hall-construction', pattern: 'pick-picture', prompt: 'Pick every Hall element of length 5.', difficulty: 4,
  generate: (r) => {
    const yes = r.int(1, 3), ts = [...r.shuffle([...H5_YES]).slice(0, yes), ...r.shuffle([...H5_NO]).slice(0, 4 - yes)];
    // compound-compound products ([g₁, g₂] on the left) are the new case: show one most of the time
    if (!ts.some((t) => typeof (t as [Tree, Tree])[0] !== 'number') && r() < 0.7) ts[0] = r.pick(H5_YES.slice(4));
    return { ts: r.shuffle(ts) };
  },
  scene: () => {
    const B = hallBasis2(4), row1 = B.slice(0, 5), row2 = B.slice(5);
    const lay = (row: Tree[], y: number, first: boolean): El2[] => {
      const ws = row.map((t) => tStr(t).length * 0.105 + 0.3), tot = sum(ws) + 0.45 * (row.length - (first ? 1 : 0));
      let x = -tot / 2; const out: El2[] = [];
      row.forEach((t, k) => {
        if (k > 0 || !first) { out.push(txt([x + 0.2, y], '<', 'fixed', 15)); x += 0.45; }
        out.push(txt([x + ws[k]! / 2, y], tStr(t), 'given', 15)); x += ws[k]!;
      });
      return out;
    };
    return scene2([-6.6, -3.0, 6.6, 3.0],
      ...lay(row1, 2.5, true), ...lay(row2, 1.85, false),
      txt([0, 1.25], 'Hall basis, ℓ ≤ 4', 'fixed', 13),
      txt([0, 0.1], 'length 5: [X, Y]', 'accent', 24),
      txt([0, -0.7], 'X, Y from the list', 'fixed', 13));
  },
  widget: ({ ts }) => ({ k: 'pick', options: ts.map((t) => textCard(tStr(t), 17)) }),
  truth: ({ ts }) => ts.map((t, k) => (isHall2(t) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ ts }) => ts.map((t, k) => truthText([-4.5 + k * 3.0, -2.2], `${String.fromCharCode(65 + k)}: ${hall5Why(t)}`, 15)),
  hints: ({ ts }) => [
    [box([0, 2.18], 12.6, 1.35)],
    [note([0, -1.3], 'split each into [X, Y]', 14)],
    [note([-4.0, -2.3], 'Y in list?', 14), note([0, -2.3], 'X < Y?', 14)],
    [note([4.0, -2.3], 'left of Y ≤ X?', 14), ...(ts.some((t) => typeof (t as [Tree, Tree])[0] !== 'number') ? [note([0, -2.8], '[g₁, g₂] < any length 3', 13)] : [])],
  ],
  misconceptions: [
    { test: (p, { ts }) => ts.some((t, k) => isHall2(t) && typeof (t as [Tree, Tree])[0] !== 'number' && !p.includes(k)), hint: () => [note([0, -1.3], 'X may be a bracket', 14)] },
    { test: (p, { ts }) => p.some((k) => hall5Why(ts[k]!) === 'left of Y > X'), hint: () => [note([0, -1.3], 'left of Y must be ≤ X', 14)] },
    { test: (p, { ts }) => p.some((k) => hall5Why(ts[k]!) === 'X > Y'), hint: () => [note([0, -1.3], 'longer comes later: X < Y', 14)] },
    { test: (p, { ts }) => p.some((k) => hall5Why(ts[k]!) === 'inner not Hall'), hint: () => [note([0, -1.3], 'Y must be in the list', 14)] },
  ],
}));

// Example: the dropped [g₁, [g₂, g₃]] in terms of the kept K₁ = [g₂, [g₁, g₃]] and K₂ = [g₃, [g₁, g₂]].
// Jacobi: [g₁,[g₂,g₃]] + [g₂,[g₃,g₁]] + [g₃,[g₁,g₂]] = 0 and [g₃, g₁] = −[g₁, g₃], so it equals K₁ − K₂.
interface JrI { K1: V2; K2: V2 }
const jrT = ({ K1, K2 }: JrI): V2 => clP(subP(K1, K2));
const near = (a: readonly number[], b: readonly number[], tol = 0.3) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!) < tol;
P.push(defineProbe<JrI, V2>({
  id: 'nonholonomic.philip-hall-construction/jacobi-rewrite', concept: 'nonholonomic.philip-hall-construction', pattern: 'place-vector', prompt: 'Draw the dropped product from the kept two.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 400; k++) {
      const K1: V2 = [r.int(-2, 2), r.int(-2, 2)], K2: V2 = [r.int(-2, 2), r.int(-2, 2)], T = subP(K1, K2);
      if (lenP(K1) >= 1 && lenP(K1) <= 2.3 && lenP(K2) >= 1 && lenP(K2) <= 2.3 && lenP(T) >= 1 && lenP(T) <= 3.2 && Math.abs(K1[0] * K2[1] - K1[1] * K2[0]) >= 1) return { K1, K2 };
    }
    return { K1: [2, 0], K2: [0, 1] };
  },
  scene: ({ K1, K2 }) => scene2([-6.5, -3.6, 6.5, 3.6], { k: 'grid', step: 1, role: 'fixed' },
    arr([0, 0], K1, 'accent', 'K₁', 3), arr([0, 0], K2, 'accent', 'K₂', 3), pt([0, 0], 'given', 'q', 7),
    txt([-4.6, 3.1], 'K₁ = [g₂, [g₁, g₃]]', 'accent', 16), txt([-4.6, 2.5], 'K₂ = [g₃, [g₁, g₂]]', 'accent', 16),
    txt([4.5, 3.1], '[g₁, [g₂, g₃]] = ?', 'given', 18), txt([4.5, 2.5], 'dropped by Hall', 'fixed', 13)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: (i) => jrT(i),
  reveal: (i) => {
    const T = jrT(i);
    const mid = mulP(addP(i.K1, T), 0.5), nrm = mulP(rotP(subP(T, i.K1), Math.PI / 2), -0.35 / Math.max(0.5, lenP(subP(T, i.K1))));
    return [arr(i.K1, T, 'truth', undefined, 2), txt(addP(mid, nrm), '−K₂', 'truth', 14), truthArrow([0, 0], T), truthText([4.5, -2.4], '[g₁, [g₂, g₃]]', 16), truthText([4.5, -3.1], '= K₁ − K₂', 20)];
  },
  hints: ({ K1, K2 }) => [
    [ring(K1, 0.4), ring(K2, 0.4)],
    [note([0, -3.1], '[g₁,[g₂,g₃]] + [g₂,[g₃,g₁]] + [g₃,[g₁,g₂]] = 0', 13)],
    [arr([0, 0], clP(mulP(K1, -1)), 'hint', '[g₂, [g₃, g₁]]', 2.5), note([-4.6, 1.9], '[g₃, g₁] = −[g₁, g₃]', 13)],
    [arr(clP(mulP(K1, -1)), clP(subP(K2, K1)), 'hint', 'K₂', 2), mark(clP(subP(K2, K1)), 'other two')],
  ],
  misconceptions: [
    { test: (p, { K1, K2 }) => near(p, mulP(addP(K1, K2), -1)), hint: () => [note([4.5, 1.9], '[g₃, g₁] = −[g₁, g₃]', 14)] },
    { test: (p, { K1, K2 }) => near(p, subP(K2, K1)), hint: () => [note([4.5, 1.9], 'moving across flips sign', 14)] },
    { test: (p, { K1, K2 }) => near(p, addP(K1, K2)), hint: () => [note([4.5, 1.9], 'two sign slips', 14)] },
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
  // RMS alone passes a flat line or a straight ramp: also pin the start and the curve at d and 3d.
  judge: (p, i) => {
    const f = htA(i), t = skT(HT_P, f), N = p.length, ix = (s: number) => Math.round((s / 6) * (N - 1));
    // the allowance grows with how far the angle has moved by then, so a fair freehand curve passes
    const rms = skRms(p, t), near = (s: number, tol: number) => Math.abs(skV(HT_P, p, ix(s)) - f(s)) <= Math.max(tol, 0.4 * Math.abs(f(s) - i.a0));
    const s3 = Math.min(3 * i.d, 6);
    return { ok: rms <= 0.12 * (HT_P.Y(HT_P.hi) - HT_P.Y(HT_P.lo)) && near(0, 10) && near(i.d, 10) && near(s3, 10), err: rms };
  },
  reveal: (i) => {
    const [car] = trainPoses(HT_CAR, [-i.side * i.a0 * D], 1.3 * i.d), f = htA(i), ss = [0, i.d, Math.min(3 * i.d, 6)];
    return [
      ...curveP(HT_P, f, 0, 6, 'truth', 3, false, 50),
      ...ss.flatMap((s, k): El2[] => {
        const th = -i.side * f(s) * D, tr: Pz = { x: car!.x - 1.3 * i.d * Math.cos(th), y: car!.y - 1.3 * i.d * Math.sin(th), t: th };
        return [
          // s = 0 is the given trailer; ghosts show where it has swung at d and 3d
          ...(k === 0 ? [] : trailerEls(tr, 1.3 * i.d, 'truth').map((e) => ({ ...e, opacity: k === 1 ? 0.45 : 0.3 }))),
          ...(k === 0 ? [] : [txt(wpt(tr, [-0.95, 0]), `${n(f(s), 0)}°`, 'truth', 13)]),
          { ...pt(HT_P.P(s, f(s)), 'truth', k === 0 ? 's = 0' : k === 1 ? 's = d' : `s = ${n(ss[2]! / i.d)}d`, 6) },
        ];
      }),
    ];
  },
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
    { test: (p, i) => Math.abs(skV(HT_P, p, 0) - i.a0) > 15, hint: ({ a0 }) => [note([4, 6.3], `it starts at ${a0}°`, 14)] },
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

// Speed handed down the chain: trailer j's axle moves at (hitch speed)·cos(θ_{j−1} − θ_j) along its own heading, so
// trailer k's axle speed is u₁ ∏_{j ≤ k} cos(θ_{j−1} − θ_j): the cosine product in θ̇ᵢ.
interface AxI { ang: number[]; sg: number[]; k: number }
const AX_D = 1.9, AX_CAR: Pz = { x: 2.6, y: 0.3, t: 0 };
const axTruth = ({ ang, k }: AxI) => cl(ang.slice(0, k).reduce((pp, a) => pp * Math.cos(a * D), 1));
const axPoses = ({ ang, sg }: AxI) => { const ths: number[] = []; let t = 0; ang.forEach((a, j) => { t -= sg[j]! * a * D; ths.push(t); }); return trainPoses(AX_CAR, ths, AX_D); };
P.push(defineProbe<AxI, number>({
  id: 'nonholonomic.car-trailers/axle-speed', concept: 'nonholonomic.car-trailers', pattern: 'set-value', prompt: 'Forward speed of the marked trailer’s axle?', difficulty: 3,
  generate: (r) => {
    for (let tries = 0; tries < 40; tries++) {
      const N = r.pick([2, 3]), ang = Array.from({ length: N }, () => r.pick([0, 30, 45, 60])), sg = ang.map((_, j) => (j % 2 ? -1 : 1) * (r() < 0.8 ? 1 : -1));
      const k = r.int(2, N), i = { ang, sg, k };
      if (axTruth(i) <= 0.9 && ang.slice(0, k).filter((a) => a > 0).length >= 1) return i;
    }
    return { ang: [30, 45], sg: [1, -1], k: 2 };
  },
  scene: (i) => {
    const ps = axPoses(i);
    return scene2([-7.4, -3.4, 6.4, 3.4],
      ...carEls(ps[0]!, 0, 'given', 1.2, 0.85), ...ps.slice(1).flatMap((pp, j) => trailerEls(pp, AX_D, j + 1 === i.k ? 'accent' : 'given')),
      ...ps.slice(0, -1).flatMap((pp, j): El2[] => {
        const a0 = pp.t / D + 180, a1 = ps[j + 1]!.t / D + 180;
        return [seg([pp.x, pp.y], addP([pp.x, pp.y], mulP(u(a0), 0.9)), 'fixed', 1, true),
          ...(Math.abs(a1 - a0) > 1 ? [arcE([pp.x, pp.y], 0.65, Math.min(a0, a1), Math.max(a0, a1), 'fixed')] : []),
          txt(addP([pp.x, pp.y], mulP(u((a0 + a1) / 2 + (i.sg[j]! > 0 ? 25 : -25)), 1.25)), `${i.ang[j]}°`, 'given', 14)];
      }),
      arr([ps[0]!.x, ps[0]!.y], addP([ps[0]!.x, ps[0]!.y], [1.5, 0]), 'accent', undefined, 3), txt(addP([ps[0]!.x, ps[0]!.y], [0.8, -0.75]), 'u₁ = 1', 'accent', 15),
      txt(addP([ps[i.k]!.x, ps[i.k]!.y], [0.6, 1.0]), `trailer ${i.k}`, 'accent', 15),
      txt([-4.5, 2.9], 'axle speed?', 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.05, start: 1, display: 'slider' }),
  truth: axTruth,
  tolerance: 0.05,
  live: (i, p) => { const q = axPoses(i)[i.k]!; return p > 0.01 ? [arr([q.x, q.y], addP([q.x, q.y], mulP(u(q.t / D), 1.5 * p)), 'pred', undefined, 3)] : []; },
  reveal: (i) => {
    const q = axPoses(i)[i.k]!;
    return [truthArrow([q.x, q.y], addP([q.x, q.y], mulP(u(q.t / D), 1.5 * axTruth(i)))),
      truthText([2.2, -2.9], `${i.ang.slice(0, i.k).map((a) => `cos ${a}°`).join(' · ')} = ${n(axTruth(i))}`, 15)];
  },
  hints: (i) => {
    const ps = axPoses(i), H: V2 = [ps[0]!.x, ps[0]!.y], t1 = ps[1]!.t, along = Math.cos(i.ang[0]! * D) * 1.5;
    const foot = addP(H, mulP(u(t1 / D), along));
    const H2: V2 = [ps[1]!.x, ps[1]!.y], t2 = ps[2]!.t;
    return [
      [ring(H, 0.5)],
      [arr(H, addP(H, [1.5, 0]), 'hint', undefined, 2), arr(H, foot, 'hint', 'along', 2.5), seg(addP(H, [1.5, 0]), foot, 'hint', 1.5, true), note([-4.5, 2.3], 'along part pulls', 13)],
      [ring(H2, 0.5), seg(H2, addP(H2, mulP(u(t2 / D), 1.2)), 'hint', 2, true), note([-4.5, 1.7], 'repeat next hitch', 13)],
      [note([2.2, -2.3], i.ang.slice(0, i.k).map((a) => `cos ${a}°`).join(' · '), 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p >= 0.95, hint: () => [note([0, 3.0], 'bent hitches lose speed', 14)] },
    { test: (p, i) => Math.abs(p - Math.cos(i.ang[i.k - 1]! * D)) < 0.03 && Math.abs(p - axTruth(i)) > 0.05, hint: () => [note([0, 3.0], 'multiply every hitch ahead', 14)] },
    { test: (p, i) => i.k < i.ang.length && Math.abs(p - axTruth({ ...i, k: i.ang.length })) < 0.03 && Math.abs(p - axTruth(i)) > 0.05, hint: () => [note([0, 3.0], 'hitches behind do not count', 14)] },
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
// Cab = car (rear axle, heading θ₀, steer φ₀, wheelbase l₀); the ladder trailer hitches at the cab's rear axle, its
// steerable rear axle sits l₁ behind at heading θ₁ with wheels at θ₁ + φ₁. No slip there: θ̇₁ = u₁ sin(θ₀ − θ₁ − φ₁)/(l₁ cos φ₁).
const FT_L1 = 2.2, FT_L0 = 1.2;
const ftRear = (cab: Pz, th1: number): Pz => ({ x: cab.x - FT_L1 * Math.cos(th1), y: cab.y - FT_L1 * Math.sin(th1), t: th1 });
function fireEls(cab: Pz, th1: number, phi0: number, phi1: number, role: Role = 'given'): El2[] {
  return [...carEls(cab, phi0, role, FT_L0, 0.9), ...trailerEls(ftRear(cab, th1), FT_L1, role, phi1)];
}
interface FcI { ask: 'inputs' | 'states' | 'brackets'; th1: number; phi1: number }
const FC_CAB: Pz = { x: 0.8, y: 0, t: 0 };
P.push(defineProbe<FcI, number>({
  id: 'nonholonomic.firetruck/count', concept: 'nonholonomic.firetruck', pattern: 'count', prompt: 'Count the firetruck’s inputs or states.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'inputs' ? 'How many inputs does the firetruck have?' : ask === 'states' ? 'How many states does the firetruck have?' : 'How many directions must brackets add?'),
  generate: (r) => ({ ask: r.pick(['inputs', 'states', 'brackets'] as const), th1: r.sign() * r.pick([10, 20]) * D, phi1: r.sign() * r.pick([20, 30]) * D }),
  scene: ({ th1, phi1 }) => {
    const rear = ftRear(FC_CAB, th1), s = rear.y >= 0 ? 1 : -1;
    return scene2([-4.8, -2.4, 4.0, 2.4],
      ...fireEls(FC_CAB, th1, 20 * D, phi1),
      txt([1.6, -0.85], 'cab', 'fixed', 14), txt([rear.x + 1.0, rear.y + 1.0 * s], 'ladder trailer', 'fixed', 14),
      txt(wpt(rear, [-1.25, 0]), 'steerable rear', 'accent', 14));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ ask }) => (ask === 'inputs' ? 3 : ask === 'states' ? 6 : 3),
  reveal: ({ ask }) => ask === 'brackets'
    ? [...Array.from({ length: 6 }, (_, k): El2 => rect(-1.95 + k * 0.6, -2.25, -1.45 + k * 0.6, -1.75, k < 3 ? 'given' : 'truth', k >= 3)),
      truthText([2.6, -2.0], '6 − 3 = 3', 18), truthText([0, 2.05], 'reaches all 6', 16)]
    : [truthText([0, -2.0], ask === 'inputs' ? 'drive + 2 steers' : 'x, y, θ₀, φ₀, θ₁, φ₁', 18)],
  hints: ({ ask, th1 }) => {
    const rear: V2 = [ftRear(FC_CAB, th1).x, ftRear(FC_CAB, th1).y];
    return ask === 'inputs' ? [
      [ring([0.8 + FT_L0, 0], 0.7)],
      [note([2.6, 1.9], 'car: drive, steer', 14)],
      [ring(rear, 0.7)],
      [note([-3.2, 1.9], 'rear steers too', 14)],
    ] : ask === 'states' ? [
      [ring([1.4, 0], 1.3)],
      [note([2.6, 1.9], 'car: x, y, θ, φ', 14)],
      [note([-3.5, 0.35], 'θ₁: trailer heading', 13)],
      [ring(rear, 0.7), note([-3.5, -0.35], '+ rear angle', 13)],
    ] : [
      [ring([0.8 + FT_L0, 0], 0.7), ring(rear, 0.7)],
      [note([2.6, 1.9], 'inputs: 3 directions', 14)],
      [note([-3.2, 1.9], 'controllable: reach all', 14)],
      [note([0, 2.05], 'states − inputs', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ask }) => ask === 'inputs' && p === 2, hint: () => [note([0, 2.3], 'the rear wheels steer too', 14)] },
    { test: (p, { ask }) => ask === 'states' && p === 5, hint: () => [note([0, 2.3], 'add the rear steer angle', 14)] },
    { test: (p, { ask }) => ask === 'states' && p === 3, hint: () => [note([0, 2.3], 'inputs are not states', 14)] },
    { test: (p, { ask }) => ask === 'brackets' && p === 6, hint: () => [note([0, 2.3], 'inputs already give 3', 14)] },
    { test: (p, { ask }) => ask === 'brackets' && p === 0, hint: () => [note([0, 2.3], '3 inputs, 6 states', 14)] },
  ],
}));

// Growth vector: level 1 = drive, cab steer, rear steer; level 2 adds [drive, cab steer] (cab turns) and
// [drive, rear steer] (trailer turns); the two steers commute. With the rear locked it is a car + 1 trailer.
type FgKind = 'fire' | 'locked';
interface FgI { kind: FgKind; order: number[] }
const FG_CARDS: Record<FgKind, { n: number; r: number[][]; why: string[] }> = {
  fire: { n: 6, r: [[3, 5, 6], [3, 4, 5, 6], [3, 6], [3, 5, 5]], why: ['', 'two new at level 2', 'one level at a time', 'controllable: reaches 6'] },
  locked: { n: 5, r: [[2, 3, 4, 5], [2, 4, 5], [3, 5, 6], [2, 3, 4, 4]], why: ['', 'one new per level', 'rear locked: 2 inputs', 'controllable: reaches 5'] },
};
const FG_CAB: Pz = { x: 1.6, y: 0.2, t: 0 }, FG_TH1 = -12 * D;
P.push(defineProbe<FgI, number>({
  id: 'nonholonomic.firetruck/growth', concept: 'nonholonomic.firetruck', pattern: 'pick-picture', prompt: 'Which growth staircase fits this truck?', difficulty: 3,
  generate: (r) => ({ kind: r.pick(['fire', 'fire', 'locked'] as FgKind[]), order: perm(r, [0, 1, 2, 3]) }),
  scene: ({ kind }) => {
    const rear = ftRear(FG_CAB, FG_TH1), rw = wpt(rear, [0, 0]);
    return scene2([-4.4, -2.6, 5.2, 2.6],
      ...fireEls(FG_CAB, FG_TH1, 20 * D, kind === 'fire' ? 25 * D : 0),
      arr([FG_CAB.x + 1.9, FG_CAB.y], [FG_CAB.x + 3.0, FG_CAB.y], 'accent', 'drive', 2.5),
      ...curl([FG_CAB.x + FT_L0, FG_CAB.y], 0.55, -40, 40, 'accent', 'steer'),
      ...(kind === 'fire' ? curl(rw, 1.0, 150, 215, 'accent', 'steer') : [txt(addP(rw, [-1.1, 0]), 'locked', 'fixed', 14)]),
      txt([-1.4, 2.1], kind === 'fire' ? 'rear steers' : 'rear locked straight', kind === 'fire' ? 'accent' : 'given', 17));
  },
  widget: ({ kind, order }) => ({ k: 'choice', options: order.map((j) => stairCard(FG_CARDS[kind].r[j]!, FG_CARDS[kind].n)) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ kind }) => [truthText([0.4, -2.1], `r = ${tuple(FG_CARDS[kind].r[0]!)}`, 20)],
  hints: ({ kind }) => {
    const rear = ftRear(FG_CAB, FG_TH1), m = kind === 'fire' ? 3 : 2, nn = FG_CARDS[kind].n;
    return [
      [ring([FG_CAB.x + 2.4, FG_CAB.y], 0.55), ring([FG_CAB.x + FT_L0, FG_CAB.y], 0.6), ...(kind === 'fire' ? [ring([rear.x, rear.y], 0.6)] : []), note([3.6, -1.6], `level 1: ${m}`, 15)],
      [note([3.6, 2.1], `n = ${nn} states`, 15)],
      [kind === 'fire' ? note([-1.4, -1.6], '[steer, steer] = 0', 14) : note([-1.4, -1.6], '+1 per level', 14)],
      [kind === 'fire' ? note([-1.4, -2.2], 'drive × each steer', 14) : note([-1.4, -2.2], 'must reach 5', 14)],
    ];
  },
  misconceptions: [1, 2, 3].map((j) => ({
    test: (p: number, i: FgI) => i.order[p] === j,
    hint: (i: FgI) => [note([0.4, -2.1], FG_CARDS[i.kind].why[j]!, 14)],
  })),
}));

// Steer the rear wheels along the hitch's velocity and the trailer stops turning: φ₁ = θ₀ − θ₁.
interface FsI { th0: number; dl: number }
const fsRate = (i: FsI, wheel: number) => { const ph1 = wheel - (i.th0 - i.dl) * D; return Math.sin(i.th0 * D - (i.th0 - i.dl) * D - ph1) / (FT_L1 * Math.max(0.2, Math.cos(ph1))); };
const fsCab = (i: FsI): Pz => ({ x: 1.6, y: 0, t: i.th0 * D });
P.push(defineProbe<FsI, number>({
  id: 'nonholonomic.firetruck/stop-trailer-turn', concept: 'nonholonomic.firetruck', pattern: 'set-angle', prompt: 'Steer the rear so the trailer stops turning.', difficulty: 3,
  generate: (r) => ({ th0: r.pick([-15, 0, 15]), dl: r.sign() * r.pick([20, 35]) }),
  scene: (i) => {
    const cab = fsCab(i), rear = ftRear(cab, (i.th0 - i.dl) * D);
    return scene2([-4.4, -3.0, 5.6, 3.0],
      ...carEls(cab, 0, 'given', FT_L0, 0.9), ...trailerEls(rear, FT_L1, 'given').filter((e) => e.k !== 'body' || e.opacity !== undefined), // wheels: live
      arr([cab.x, cab.y], addP([cab.x, cab.y], mulP(u(i.th0), 1.3)), 'accent', 'hitch v', 2.5),
      seg([rear.x, rear.y], addP([rear.x, rear.y], mulP(u(i.th0 - i.dl), 1.2)), 'fixed', 1, true),
      txt([3.6, -2.5], 'cab drives on', 'fixed', 14));
  },
  widget: (i) => { const rr = ftRear(fsCab(i), (i.th0 - i.dl) * D); return { k: 'angle', center: [rr.x, rr.y], start: (i.th0 - i.dl + 180) * D, radius: 1.3, snap: 1 * D }; },
  truth: (i) => i.th0 * D,
  // A wheel has no front or back: θ₀ and θ₀ + 180° are the same wheel line.
  judge: (p, i) => { const e = Math.min(angGap(p, i.th0 * D), angGap(p, i.th0 * D + Math.PI)); return { ok: e <= 6 * D, err: e }; },
  live: (i, p) => {
    const rear = ftRear(fsCab(i), (i.th0 - i.dl) * D), w = fsRate(i, p), c: V2 = addP([rear.x, rear.y], mulP(u(i.th0 - i.dl), 1.1));
    return [wheel(rear, [0, 0.4], p - rear.t, 'pred'), wheel(rear, [0, -0.4], p - rear.t, 'pred'),
      ...(Math.abs(w) < 0.02 ? [txt(addP(c, [0, 0.9]), 'no turn', 'pred', 13)] : spin(c, w, 'pred', 0.3 + Math.min(0.5, Math.abs(w)), undefined))];
  },
  reveal: (i) => {
    const rear = ftRear(fsCab(i), (i.th0 - i.dl) * D);
    return [wheel(rear, [0, 0.4], i.dl * D, 'truth'), wheel(rear, [0, -0.4], i.dl * D, 'truth'),
      truthArrow([rear.x, rear.y], addP([rear.x, rear.y], mulP(u(i.th0), 1.3)), '∥ hitch v'), truthText([-2.2, -2.5], 'φ₁ = θ₀ − θ₁', 17)];
  },
  hints: (i) => {
    const cab = fsCab(i), rear = ftRear(cab, (i.th0 - i.dl) * D), R: V2 = [rear.x, rear.y];
    return [
      [ring([cab.x, cab.y], 0.5)],
      [note([-2.2, 2.6], 'rear follows wheels', 14)],
      [{ k: 'arc', c: R, r: 1.5, a0: (i.th0 - 30) * D, a1: (i.th0 + 30) * D, wedge: true, role: 'hint' }, note([-2.2, 2.0], 'match hitch velocity', 13)],
      [seg(addP(R, mulP(u(i.th0), -1.6)), addP(R, mulP(u(i.th0), 1.6)), 'hint', 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.min(angGap(p, (i.th0 - i.dl) * D), angGap(p, (i.th0 - i.dl) * D + Math.PI)) < 6 * D, hint: () => [note([1, -2.5], 'straight wheels: still turns', 14)] },
    { test: (p, i) => Math.min(angGap(p, (i.th0 - 2 * i.dl) * D), angGap(p, (i.th0 - 2 * i.dl) * D + Math.PI)) < 8 * D, hint: () => [note([1, -2.5], 'wrong side of the trailer', 14)] },
  ],
}));

// Corner: cab drives 2 straight, a quarter turn at steer φs, then straight; the rear steers as per mode, by φr.
type FtMode = 'none' | 'same' | 'opp';
interface FtSim { cab: V2[]; tr: V2[]; th1: number[] }
const ftSim = memo(({ mode, phiS, phiR }: { mode: FtMode; phiS: number; phiR: number }): FtSim => {
  const ds = 0.04, turnLen = (Math.PI / 2) * FT_L0 / Math.tan(phiS);
  let x = 0, y = 0, th0 = 0, th1 = 0, s = 0;
  const cab: V2[] = [], tr: V2[] = [], ths: number[] = [];
  for (let k = 0; s < 8; k++) {
    const turning = s > 2 && s < 2 + turnLen, phi0 = turning ? phiS : 0, phi1 = turning ? (mode === 'none' ? 0 : mode === 'same' ? phiR : -phiR) : 0;
    const dth1 = Math.sin(th0 - th1 - phi1) / (FT_L1 * Math.cos(phi1));
    x += Math.cos(th0) * ds; y += Math.sin(th0) * ds; th0 += (Math.tan(phi0) / FT_L0) * ds; th1 += dth1 * ds; s += ds;
    if (k % 5 === 0) { cab.push(clP([x, y])); tr.push(clP([x - FT_L1 * Math.cos(th1), y - FT_L1 * Math.sin(th1)])); ths.push(cl(th1)); }
  }
  return { cab, tr, th1: ths };
});
interface FpI { mode: FtMode; order: FtMode[]; side: number; phiS: number; phiR: number }
const flipY = (p: V2, side: number): V2 => [p[0], side * p[1]];
function ftCard(i: FpI, mode: FtMode): Scene2 {
  const sims = (['none', 'same', 'opp'] as FtMode[]).map((m) => ftSim({ mode: m, phiS: i.phiS, phiR: i.phiR }));
  const all = sims.flatMap((q) => [...q.cab, ...q.tr]), ys = all.map((q) => q[1]), xs = all.map((q) => q[0]);
  const y0 = Math.min(...ys) - 0.9, y1 = Math.max(...ys) + 0.9, x0 = Math.min(...xs) - 0.9, x1 = Math.max(...xs) + 0.9;
  const view: Box4 = i.side > 0 ? [x0, y0, x1, y1] : [x0, -y1, x1, -y0];
  const { cab, tr, th1 } = ftSim({ mode, phiS: i.phiS, phiR: i.phiR }), K = tr.length;
  const ghosts = [Math.round(K * 0.3), Math.round(K * 0.5), Math.round(K * 0.7)].flatMap((k): El2[] => {
    const t = i.side * th1[k]!, p = flipY(tr[k]!, i.side);
    return [{ k: 'body', pose: { t, x: p[0], y: p[1] }, shape: rectPts(-0.3, -0.28, FT_L1 - 0.5, 0.28), role: 'given', opacity: 0.25 }];
  });
  return card(view, poly(cab.map((q) => flipY(q, i.side)), 'fixed', 2.5, true), ...ghosts, poly(tr.map((q) => flipY(q, i.side)), 'given', 3.5), pt(flipY(cab[0]!, i.side), 'fixed', undefined, 4),
    txt(addP(flipY(cab[cab.length - 1]!, i.side), [-1.3, 0]), 'cab path', 'fixed', 13), txt(addP(flipY(tr[Math.round(K * 0.15)]!, i.side), [0, -0.6 * i.side]), 'trailer tail', 'given', 13));
}
const FT_TXT: Record<FtMode, string> = { none: 'rear: straight', same: 'rear: same way', opp: 'rear: opposite' };
const ftPh1 = ({ mode, side, phiR }: FpI) => side * (mode === 'none' ? 0 : mode === 'same' ? phiR : -phiR);
P.push(defineProbe<FpI, number>({
  id: 'nonholonomic.firetruck/corner-path', concept: 'nonholonomic.firetruck', pattern: 'pick-picture', prompt: 'Left turn, rear steered as shown. Tail path?', difficulty: 3,
  promptFor: ({ side }) => `${side > 0 ? 'Left' : 'Right'} turn, rear steered as shown. Tail path?`,
  generate: (r) => ({ mode: r.pick(['opp', 'opp', 'none', 'same'] as FtMode[]), order: perm(r, ['none', 'same', 'opp'] as FtMode[]), side: r.sign(), phiS: r.pick([0.4, 0.6]), phiR: r.pick([0.3, 0.6]) }),
  scene: (i) => scene2([-5.2, -2.2, 4.6, 2.2],
    ...fireEls({ x: 0.6, y: 0, t: 0 }, 0, i.side * i.phiS, ftPh1(i)),
    ...curl([0.6 + FT_L0, 0], 0.8, i.side > 0 ? -30 : 30, i.side > 0 ? 40 : -40, 'accent', 'cab steer'),
    txt([-1.6, -1.6 * i.side], FT_TXT[i.mode], 'accent', 18), txt([2.6, 1.7 * i.side], i.side > 0 ? 'turning left' : 'turning right', 'fixed', 14)),
  widget: (i) => ({ k: 'choice', options: i.order.map((m) => ftCard(i, m)), tall: true }),
  truth: ({ mode, order }) => at(order, mode),
  reveal: ({ mode, side }) => [truthText([-1.6, 1.6 * side], mode === 'opp' ? 'tail swings out' : mode === 'same' ? 'cuts in more' : 'cuts inside', 18)],
  hints: (i) => {
    const rear: V2 = [0.6 - FT_L1, 0];
    return [
      [ring(rear, 0.7)],
      [note([-1.6, 1.6 * i.side], 'rear pushes tail', 14)],
      [note([2.6, -1.7 * i.side], 'unsteered: cuts in', 14)],
      [nudge(rear, addP(rear, mulP(u(ftPh1(i) / D), 1.3)), 'tail goes')],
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

// Zero total momentum: I ω + J (a₁u₁ + a₂u₂) = 0, so ω = −(J/I)(a₁u₁ + a₂u₂) = b₁u₁ + b₂u₂ with constant b's.
interface SbI { a1: V3; a2: V3; u1: number; u2: number; k: number }
const sbSum = ({ a1, a2, u1, u2 }: SbI): V3 => [a1[0] * u1 + a2[0] * u2, a1[1] * u1 + a2[1] * u2, a1[2] * u1 + a2[2] * u2];
const sbTruth = (i: SbI): V3 => { const s0 = sbSum(i); return [cl(-i.k * s0[0]), cl(-i.k * s0[1]), cl(-i.k * s0[2])]; };
const uTxt = (x: number) => (x < 0 ? `−${-x}` : String(x));
function rotorAxisEls(a: V3, uu: number, name: string): El3[] {
  const tip = v3s(a, 1.5), e1 = normalize(cross(a, Math.abs(a[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1])), e2 = cross(a, e1);
  const rr: V3[] = Array.from({ length: 21 }, (_, k) => { const t = (2 * Math.PI * k) / 20; return [tip[0] * 0.7 + 0.28 * (Math.cos(t) * e1[0]! + Math.sin(t) * e2[0]!), tip[1] * 0.7 + 0.28 * (Math.cos(t) * e1[1]! + Math.sin(t) * e2[1]!), tip[2] * 0.7 + 0.28 * (Math.cos(t) * e1[2]! + Math.sin(t) * e2[2]!)]; });
  return [{ k: 'segment3', a: [0, 0, 0], b: tip, role: 'accent', width: 3 }, { k: 'path3', pts: rr, role: 'accent', width: 2 },
    { k: 'text3', at: v3s(a, 1.85), text: `${name}: u = ${uTxt(uu)}`, role: 'accent', size: 15 }];
}
P.push(defineProbe<SbI, V3>({
  id: 'nonholonomic.satellite-rotors/body-spin', concept: 'nonholonomic.satellite-rotors', pattern: 'place-point', prompt: 'Place the tip of the body’s spin vector.', difficulty: 3,
  generate: (r) => {
    const names = r.shuffle(['x', 'y', 'z']);
    return { a1: v3s(AXV[names[0]!]!, r.sign()), a2: v3s(AXV[names[1]!]!, r.sign()), u1: r.sign() * r.pick([2, 3]), u2: r.sign() * r.pick([2, 3]), k: r.pick([0.25, 0.5]) };
  },
  scene: (i) => scene3([
    { k: 'box3', g: homog(rotZ(0), [0, 0, 0]), half: [0.45, 0.45, 0.45], role: 'given', opacity: 0.25 },
    { k: 'frame3', g: homog(rotZ(0), [0, 0, 0]), len: 0.8, role: 'fixed' },
    ...rotorAxisEls(i.a1, i.u1, 'a₁'), ...rotorAxisEls(i.a2, i.u2, 'a₂'),
    { k: 'text3', at: [0, 0, 2.6], text: `rotor J / body I = ${i.k === 0.25 ? '1/4' : '1/2'}`, role: 'given', size: 16 },
    { k: 'text3', at: [0, 0, 2.2], text: 'total L = 0', role: 'fixed', size: 14 },
  ], { distance: 7, target: [0, 0, 0.3], yaw: 0.6, pitch: 0.35 }),
  widget: () => ({ k: 'point3', start: [0.7, 0.7, 0.7], snap: 0.05 }),
  truth: sbTruth,
  judge: (p, i) => { const t = sbTruth(i), e = ang3(p, t); return { ok: e <= 15 * D && Math.abs(norm(p) - norm(t)) <= 0.25 * norm(t), err: e }; },
  live: (_i, p) => (norm(p) > 0.05 ? [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred', width: 3, label: 'ω' }] : []),
  reveal: (i) => [{ k: 'arrow3', from: [0, 0, 0], to: sbTruth(i), role: 'truth', width: 4, label: `ω = −${i.k === 0.25 ? '¼' : '½'} Σ aᵢuᵢ` }],
  hints: (i) => {
    const s0 = sbSum(i), q1 = v3s(i.a1, i.u1), q2 = v3s(i.a2, i.u2);
    return [
      [ring3([0, 0, 0], 0.6), note3([0, 0, -1.4], 'body + rotors: L = 0')],
      [nudge3([0, 0, 0], q1, 'u₁a₁'), nudge3([0, 0, 0], q2, 'u₂a₂')],
      [nudge3(q1, s0), nudge3([0, 0, 0], s0, 'rotors’ sum')],
      [{ k: 'axis3', point: [0, 0, 0], dir: v3s(normalize(s0) as unknown as V3, -1), length: 5, role: 'hint', arrow: true, label: 'opposite' }, note3([0, 0, -1.9], `then × ${i.k === 0.25 ? '1/4' : '1/2'}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => ang3(p, sbSum(i)) < 30 * D, hint: () => [note3([0, 0, 3.0], 'body turns against rotors')] },
    { test: (p, i) => ang3(p, sbTruth(i)) < 15 * D && Math.abs(norm(p) - norm(sbSum(i))) < 0.25 * norm(sbSum(i)), hint: () => [note3([0, 0, 3.0], 'heavier body: smaller spin')] },
  ],
}));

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
// The simple cat: two point masses m on rods of length d, both hung from one ball joint (held fixed), Q = S² × S².
// L = m d² (n₁ × ṅ₁ + n₂ × ṅ₂): n₁ × ṅ₁ fills the plane ⟂ n₁, n₂ × ṅ₂ the plane ⟂ n₂, together all of ℝ³, so L = 0
// is 3 independent constraints and leaves 4 − 3 = 1 motion: the rods scissor in their plane with α̇₁ = −α̇₂.
// One allowed direction is always involutive, so this model cannot reorient: it is not controllable.
/** The pendulum pair: pivot c (hatched support), rod angles a1, a2 (degrees from straight down, + = counter-clockwise). */
function pendEls(c: V2, a1: number, a2: number, s = 1, role: Role = 'given', labels = false): El2[] {
  const tip = (a: number): V2 => addP(c, mulP([Math.sin(a * D), -Math.cos(a * D)], 1.6 * s));
  const t1 = tip(a1), t2 = tip(a2);
  return [
    seg(addP(c, [-0.7 * s, 0]), addP(c, [0.7 * s, 0]), 'fixed', 2.5),
    ...[-0.6, -0.3, 0, 0.3, 0.6].map((x) => seg(addP(c, [x * s, 0]), addP(c, [(x + 0.2) * s, 0.22 * s]), 'fixed', 1.2)),
    seg(c, t1, role, 2.5), seg(c, t2, role, 2.5), circ(t1, 0.2 * s, role, true), circ(t2, 0.2 * s, role, true), pt(c, 'accent', undefined, 6),
    ...(labels ? [txt(addP(t1, [-0.45 * s, -0.25 * s]), 'm', role, 15), txt(addP(t2, [0.45 * s, -0.25 * s]), 'm', role, 15),
      txt(addP(mulP(addP(c, t2), 0.5), [0.3 * s, 0.1 * s]), 'd', role, 15)] : []),
  ];
}
/** Velocity arrow at a rod tip for angular rate w (rad per unit, + = counter-clockwise). */
const pendVel = (c: V2, a: number, w: number, s = 1, role: Role = 'accent'): El2[] => {
  if (Math.abs(w) < 1e-9) return [];
  const t = addP(c, mulP([Math.sin(a * D), -Math.cos(a * D)], 1.6 * s));
  return [arr(t, addP(t, mulP([Math.cos(a * D), Math.sin(a * D)], 0.7 * w * s)), role, undefined, 2.5)];
};
type CatMove = 'close' | 'open' | 'same' | 'one' | 'unequal' | 'spin';
const CAT_OK: Record<CatMove, boolean> = { close: true, open: true, same: false, one: false, unequal: false, spin: false };
const CAT_W: Record<CatMove, [number, number]> = { close: [1, -1], open: [-1, 1], same: [1, 1], one: [1, 0], unequal: [1, -2], spin: [0, 0] };
const CAT_TXT: Record<CatMove, string> = { close: 'both close', open: 'both open', same: 'swing together', one: 'one rod only', unequal: 'close, unequal', spin: 'spin about vertical' };
interface CwI { a1: number; a2: number; moves: CatMove[] }
const CAT_C: V2 = [-2.2, 1.4];
function moveCard(i: CwI, mv: CatMove): Scene2 {
  const c: V2 = [0, 1.3], [w1, w2] = CAT_W[mv];
  return card([-2.3, -1.6, 2.3, 1.9], ...pendEls(c, -i.a1, i.a2, 0.95, 'given'),
    ...pendVel(c, -i.a1, w1, 0.95), ...pendVel(c, i.a2, w2, 0.95),
    ...(mv === 'spin' ? [seg(c, addP(c, [0, -1.9]), 'fixed', 1, true), { k: 'arc', c: [0, -0.15], r: 0.55, a0: 200 * D, a1: 330 * D, role: 'accent', width: 2.5 } as El2,
      arr(addP([0, -0.15], mulP(u(320), 0.55)), addP([0, -0.15], mulP(u(345), 0.57)), 'accent')] : []),
    txt([0, -1.3], CAT_TXT[mv], 'given', 15));
}
P.push(defineProbe<CwI, number[]>({
  id: 'nonholonomic.falling-cat/which-motion', concept: 'nonholonomic.falling-cat', pattern: 'pick-picture', prompt: 'Pick every motion that keeps L zero.', difficulty: 3,
  generate: (r) => {
    const a1 = r.pick([20, 35, 50]), a2 = r.pick([20, 35, 50]);
    for (let tries = 0; tries < 30; tries++) {
      const moves = r.shuffle(['close', 'open', 'same', 'one', 'unequal', 'spin'] as CatMove[]).slice(0, 4);
      if (moves.some((m) => CAT_OK[m]) && moves.some((m) => !CAT_OK[m])) return { a1, a2, moves };
    }
    return { a1, a2, moves: ['same', 'close', 'unequal', 'spin'] };
  },
  scene: (i) => scene2([-4.8, -1.4, 5.4, 2.4],
    ...pendEls(CAT_C, -i.a1, i.a2, 1.1, 'given', true), txt([CAT_C[0], 2.05], 'joint held fixed', 'fixed', 13),
    txt([3.3, 1.5], 'L = 0', 'accent', 24), txt([3.3, 0.7], 'starts at rest', 'fixed', 14), txt([3.3, 0.1], 'equal m, d', 'fixed', 14)),
  widget: (i) => ({ k: 'pick', options: i.moves.map((m) => moveCard(i, m)) }),
  truth: ({ moves }) => moves.map((m, k) => (CAT_OK[m] ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => [...pendVel(CAT_C, -i.a1, 1, 1.1, 'truth'), ...pendVel(CAT_C, i.a2, -1, 1.1, 'truth'), truthText([3.3, -0.6], 'α̇₁ = −α̇₂', 18), truthText([3.3, -1.1], '4 − 3 = 1 motion', 15)],
  hints: (i) => [
    [ring(CAT_C, 0.4)],
    [note([3.3, -0.6], 'L = m d²(α̇₁ + α̇₂)', 13)],
    [note([3.3, -1.1], 'rates must cancel', 14)],
    [...pendVel(CAT_C, -i.a1, 1, 1.1, 'hint'), ...pendVel(CAT_C, i.a2, -1, 1.1, 'hint'), note([CAT_C[0], -1.15], 'equal, opposite', 13)],
  ],
  misconceptions: [
    { test: (p, { moves }) => p.some((k) => moves[k] === 'same'), hint: () => [note([0.5, 2.2], 'their momenta add up', 14)] },
    { test: (p, { moves }) => p.some((k) => moves[k] === 'spin'), hint: () => [note([0.5, 2.2], 'turning about vertical: L ≠ 0', 14)] },
    { test: (p, { moves }) => p.some((k) => moves[k] === 'one'), hint: () => [note([0.5, 2.2], 'one moving rod has L', 14)] },
    { test: (p, { moves }) => p.some((k) => moves[k] === 'unequal'), hint: () => [note([0.5, 2.2], 'the rates must match', 14)] },
    { test: (p, { moves }) => moves.some((m, k) => CAT_OK[m] && !p.includes(k)), hint: () => [note([0.5, 2.2], 'opening works as well', 14)] },
  ],
}));

interface CdI { ask: 'dim' | 'cons' | 'free' }
function sphereIcon(c: V2, r0: number, dir: number): El2[] {
  return [circ(c, r0, 'given', true), { k: 'polyline', pts: Array.from({ length: 25 }, (_, k): V2 => clP(addP(c, [r0 * Math.cos((k / 24) * 2 * Math.PI), 0.3 * r0 * Math.sin((k / 24) * 2 * Math.PI)]))), role: 'fixed', width: 1, dash: true },
    pt(addP(c, mulP(u(dir), r0 * 0.8)), 'accent', undefined, 7), seg(c, addP(c, mulP(u(dir), r0 * 0.8)), 'accent', 1.5)];
}
const CD_C: V2 = [-7.3, 1.5];
const CD_ROD = (a: number): V2 => addP(CD_C, mulP([Math.sin(a * D), -Math.cos(a * D)], 1.6));
/** A thin ellipse standing for the plane ⟂ a rod, drawn at the rod's middle. */
const perpDisc = (a: number, role: Role): El2 => {
  const m = mulP(addP(CD_C, CD_ROD(a)), 0.5), e1 = u(a), e2 = [Math.sin(a * D), -Math.cos(a * D)] as V2;
  return { k: 'polyline', closed: true, role, width: 2, pts: Array.from({ length: 24 }, (_, k): V2 => { const t = (2 * Math.PI * k) / 24; return clP(addP(m, addP(mulP(e1, 0.75 * Math.cos(t)), mulP(e2, 0.22 * Math.sin(t))))); }) };
};
P.push(defineProbe<CdI, number>({
  id: 'nonholonomic.falling-cat/count-dimensions', concept: 'nonholonomic.falling-cat', pattern: 'count', prompt: 'Count the shape dimensions or the constraints.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'dim' ? 'What is the dimension of S² × S²?' : ask === 'cons' ? 'How many independent constraints does L = 0 give?' : 'How many free directions does L = 0 leave?'),
  generate: (r) => ({ ask: r.pick(['dim', 'cons', 'free'] as const) }),
  scene: () => scene2([-9.6, -2.8, 5.4, 2.8],
    ...pendEls(CD_C, -35, 30, 1, 'given', true), txt([CD_C[0], 2.25], 'joint held fixed', 'fixed', 13),
    ...sphereIcon([-3.4, 0.3], 1.2, 235), txt([-3.4, -1.4], 'rod 1 axis', 'fixed', 14),
    txt([-1.7, 0.3], '×', 'given', 28),
    ...sphereIcon([0, 0.3], 1.2, 300), txt([0, -1.4], 'rod 2 axis', 'fixed', 14),
    txt([3.6, 1.3], 'S² × S²', 'given', 26), txt([3.6, 0.2], 'L = 0', 'accent', 26)),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ ask }) => (ask === 'dim' ? 4 : ask === 'cons' ? 3 : 1),
  reveal: ({ ask }) => ask === 'dim' ? [truthText([3.6, -1.2], '2 + 2 = 4', 22)]
    : ask === 'cons' ? [perpDisc(-35, 'truth'), perpDisc(30, 'truth'), truthText([3.6, -1.2], 'rank 3', 22)]
    : [...[0, 1, 2, 3].flatMap((k): El2[] => [rect(2.1 + k * 0.8, -1.55, 2.6 + k * 0.8, -1.05, k < 3 ? 'truth' : 'given', k === 3), ...(k < 3 ? [seg([2.1 + k * 0.8, -1.55], [2.6 + k * 0.8, -1.05], 'truth', 2)] : [])]),
      ...pendVel(CD_C, -35, 1, 1, 'truth'), ...pendVel(CD_C, 30, -1, 1, 'truth'), truthText([3.6, -2.2], '4 − 3 = 1', 20)],
  hints: ({ ask }) => {
    const tang = (c: V2, dir: number): El2[] => { const p = addP(c, mulP(u(dir), 0.96)); return [nudge(p, addP(p, mulP(u(dir + 90), 0.8))), nudge(p, addP(p, [0.35, -0.55]))]; };
    return ask === 'dim' ? [
      [ring([-3.4, 0.3], 1.35)],
      [note([-3.4, 2.1], 'a surface', 14)],
      tang([-3.4, 0.3], 235),
      tang([0, 0.3], 300),
    ] : ask === 'cons' ? [
      [box([3.6, 0.2], 2.0, 0.8)],
      [note([3.6, -0.6], 'L ⟂ its rod', 14)],
      [perpDisc(-35, 'hint'), perpDisc(30, 'hint')],
      [note([3.6, -1.2], 'two planes span 3D', 14)],
    ] : [
      [ring([-1.7, 0.3], 1.9)],
      [note([-1.7, 2.3], 'dims minus constraints', 14)],
      [note([3.6, -0.6], 'L: one per axis', 14)],
      [note([3.6, -1.2], '4 dims, 3 rules', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ask }) => ask === 'dim' && p === 6, hint: () => [note([0, 2.35], 'a sphere surface is 2D', 14)] },
    { test: (p, { ask }) => ask === 'dim' && p === 2, hint: () => [note([0, 2.35], 'two spheres: add them', 14)] },
    { test: (p, { ask }) => ask === 'cons' && p === 1, hint: () => [note([0, 2.35], 'L has three parts', 14)] },
    { test: (p, { ask }) => ask === 'cons' && p === 2, hint: () => [note([0, 2.35], 'joint fixed: rank 3', 14)] },
    { test: (p, { ask }) => ask === 'free' && p === 3, hint: () => [note([0, 2.35], 'that counts the constraints', 14)] },
    { test: (p, { ask }) => ask === 'free' && p === 4, hint: () => [note([0, 2.35], 'L = 0 removes some', 14)] },
  ],
}));

// ═════════════ nonholonomic.drift-from-constants ═════════════
// Arms frozen at a pose ψ: the locked inertia J(ψ) is larger with the arms stretched out, so the drift θ̇ = c / J(ψ)
// depends on where the arms are frozen.
interface DsI { c: number; pose: 'out' | 'in'; th0: number }
const DS_J = { out: 4, in: 2 } as const;
const DS_ARMS = { out: [0, 0], in: [-100, 100] } as const;
const DS_P = mkPlot(0, 4, -4.5, 4.5, 6, 8, 0, 0);
const dsF = ({ c, pose, th0 }: DsI) => (t: number) => th0 + (c / DS_J[pose]) * t;
const DS_O: V2 = [-5.4, 0.6];
P.push(defineProbe<DsI, number[]>({
  id: 'nonholonomic.drift-from-constants/frozen-arms', concept: 'nonholonomic.drift-from-constants', pattern: 'sketch-curve', prompt: 'Arms frozen. Sketch the body angle.', difficulty: 2,
  generate: (r) => ({ c: r.pick([-2, -1.5, 0, 1.5, 2]), pose: r.pick(['out', 'in'] as const), th0: r.pick([-0.5, 0, 0.5]) }),
  scene: (i) => scene2([-8.6, -3.8, 9.4, 3.8],
    ...robotEls(DS_O, i.th0, DS_ARMS[i.pose][0] * D, DS_ARMS[i.pose][1] * D, 'given', 1.0),
    seg(DS_O, addP(DS_O, [2.3, 0]), 'fixed', 1, true),
    ...(i.th0 !== 0 ? [arcE(DS_O, 1.9, Math.min(0, i.th0 / D), Math.max(0, i.th0 / D), 'fixed'), txt(addP(DS_O, mulP(u(i.th0 / D / 2), 2.35)), 'θ₀', 'fixed', 15)] : [txt(addP(DS_O, [2.55, 0.05]), 'θ₀', 'fixed', 15)]),
    txt([-5.4, -1.0], i.pose === 'out' ? 'arms out, locked' : 'arms in, locked', 'fixed', 14),
    ...(i.c !== 0 ? spin(DS_O, i.c, 'accent', 0.9) : []),
    txt([-5.4, 2.6], `momentum c = ${n(i.c)}`, 'accent', 18), txt([-5.4, -1.8], `inertia J = ${DS_J[i.pose]}`, 'given', 16),
    ...axesP(DS_P, 't', 'θ', [-4, -2, 2, 4], [1, 2, 3, 4])),
  widget: () => skW(DS_P),
  truth: (i) => skT(DS_P, dsF(i)),
  reveal: (i) => [...curveP(DS_P, dsF(i), 0, 4, 'truth', 3, false, 8), truthText(addP(DS_P.P(4, dsF(i)(4)), [-0.9, i.c >= 0 ? 0.45 : -0.45]), `slope ${n(i.c / DS_J[i.pose])}`, 14)],
  hints: (i) => [
    [ring(DS_O, 1.1)],
    [note([-5.4, -2.6], 'θ̇ = c / J', 16)],
    [mark(DS_P.P(0, i.th0), `θ₀ = ${n(i.th0)}`)],
    [mark(DS_P.P(1, dsF(i)(1)), n(dsF(i)(1)))],
  ],
  misconceptions: [
    { test: (p, i) => i.c !== 0 && Math.abs(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0)) < 1, hint: () => [note([4, 3.5], 'momentum keeps it turning', 14)] },
    { test: (p, i) => i.c !== 0 && Math.sign(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0)) === -Math.sign(i.c), hint: () => [note([4, 3.5], 'it turns with c’s sign', 14)] },
    { test: (p, i) => i.c === 0 && Math.abs(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0)) > 1, hint: () => [note([4, 3.5], 'c = 0: no drift', 14)] },
    { test: (p, i) => i.c !== 0 && Math.abs(skV(DS_P, p, p.length - 1) - skV(DS_P, p, 0) - 4 * i.c) < 0.8, hint: () => [note([4, 3.5], 'divide by J', 14)] },
  ],
}));

// One constraint ω·q̇ = c: the drift f is any velocity on that line; the shortest one is ω c / |ω|².
interface DpI { w: V2; c: number }
const dpTruth = ({ w, c }: DpI): V2 => clP(mulP(w, c / (w[0] ** 2 + w[1] ** 2)));
/** The line ω·v = c, clipped to the view. */
const dpLine = (w: V2, c: number, L = 9): [V2, V2] => { const f = mulP(w, c / (w[0] ** 2 + w[1] ** 2)), g = mulP([-w[1], w[0]], 1 / lenP(w)); return [addP(f, mulP(g, -L)), addP(f, mulP(g, L))]; };
P.push(defineProbe<DpI, V2>({
  id: 'nonholonomic.drift-from-constants/place-drift', concept: 'nonholonomic.drift-from-constants', pattern: 'place-point', prompt: 'Place the shortest allowed velocity f.', difficulty: 3,
  generate: (r) => ({ w: r.pick<V2>([[1, 1], [1, 2], [2, 1], [1, 0], [0, 1], [-1, 2], [2, -1], [1, -1]]), c: r.sign() * r.pick([2, 3, 4]) }),
  scene: ({ w, c }) => {
    const [a, b] = dpLine(w, c), [a0, b0] = dpLine(w, 0), wn = mulP(w, 1 / lenP(w)), lab = addP(dpTruth({ w, c }), mulP([-w[1], w[0]], 2.6 / lenP(w)));
    return scene2([-5, -5, 5, 5],
      { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      seg(a, b, 'given', 2.5), seg(a0, b0, 'fixed', 1.5, true),
      arr([0, 0], mulP(wn, 1.4), 'accent', 'ω', 2.5),
      txt(addP(lab, mulP(wn, 0.5 * Math.sign(c))), `ω·q̇ = ${n(c)}`, 'given', 15),
      txt(addP(mulP([-w[1], w[0]], -2.8 / lenP(w)), mulP(wn, -0.45)), 'ω·q̇ = 0', 'fixed', 14),
      txt([-3.3, 4.5], `ω = (${n(w[0])}, ${n(w[1])})`, 'accent', 16));
  },
  widget: ({ w, c }) => ({ k: 'point', start: clP(mulP([-w[1], w[0]], (c > 0 ? 2 : -2) / lenP(w))), snap: 0.1 }),
  truth: dpTruth,
  tolerance: 0.25,
  live: ({ w }, p) => { const g = mulP([-w[1], w[0]], 1 / lenP(w)); return [seg(addP(p, mulP(g, -9)), addP(p, mulP(g, 9)), 'pred', 1.2, true)]; },
  reveal: (i) => [seg([0, 0], dpTruth(i), 'truth', 2, true), truthPoint(dpTruth(i), 'f'), truthText([3.0, -4.5], `f = ${n(i.c)}ω/${i.w[0] ** 2 + i.w[1] ** 2}`, 16)],
  hints: (i) => {
    const t = dpTruth(i), g = mulP([-i.w[1], i.w[0]], 1 / lenP(i.w));
    return [
      [ring([0, 0], 0.45), note([-3.3, -4.5], 'c = 0 passes 0', 14)],
      [nudge([0, 0], mulP(i.w, 2.0 / lenP(i.w)), 'ω'), note([-3.3, 3.8], 'f on the line', 13)],
      [seg(addP(t, mulP(g, -1.2)), addP(t, mulP(g, 1.2)), 'hint', 5)],
      [seg([0, 0], mulP(t, 1.3), 'hint', 2, true), note([3.0, 4.5], 'shortest: along ω', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { w, c }) => Math.abs(p[0] * w[0] + p[1] * w[1] - c) > 0.3 * lenP(w), hint: () => [note([0, -4.4], 'must lie on ω·f = c', 14)] },
    { test: (p, i) => Math.abs(p[0] * i.w[0] + p[1] * i.w[1] - i.c) <= 0.3 * lenP(i.w) && lenP(subP(p, dpTruth(i))) > 0.25, hint: () => [note([0, -4.4], 'shortest: perpendicular', 14)] },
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
  widget: ({ S, f, g }) => ({ k: 'point', start: addP(S, addP(f, mulP(g, 1.5))), snap: 0.5 }),
  truth: ({ S, f }) => addP(S, mulP(f, 2)),
  tolerance: 0.3,
  // Leg 2 = f − g: drawn as the drift f (violet) then −g (blue), so the end is S + 2f.
  reveal: ({ S, f, g }) => {
    const P1 = addP(S, addP(f, g)), Q = addP(P1, f), P2 = addP(S, mulP(f, 2)), side = mulP([-g[1], g[0]], 0.25 / lenP(g));
    return [arr(P1, Q, 'accent', undefined, 2.5), txt(addP(mulP(addP(P1, Q), 0.5), mulP(rotP(f, Math.PI / 2), 0.4 / lenP(f))), 'f', 'accent', 15),
      truthArrow(Q, P2), truthText(addP(mulP(addP(Q, P2), 0.5), addP(side, mulP(side, 0.6))), '−g', 15), truthPoint(P2), truthText([6.0, -2.8], 'S + 2f', 18)];
  },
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
/** The bracket of a Lyndon word: split off its longest proper Lyndon suffix and bracket both parts. */
const isLyndon = (w: string) => Array.from({ length: w.length - 1 }, (_, s0) => w.slice(s0 + 1) + w.slice(0, s0 + 1)).every((v) => w < v);
function lyndon(w: string): Tree {
  if (w.length === 1) return Number(w);
  for (let s0 = 1; s0 < w.length; s0++) { const v = w.slice(s0); if (isLyndon(v)) return [lyndon(w.slice(0, s0)), lyndon(v)]; }
  return Number(w[0]);
}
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
    // Cross out the repeats; number the turn classes of the rest: each class is one new bracket.
    const ws = words(m, i), per = ws.filter(periodic).length, cls = new Map<string, number>();
    const rep = (w: string) => Array.from({ length: w.length }, (_, s0) => w.slice(s0) + w.slice(0, s0)).sort()[0]!;
    ws.forEach((w) => { if (!periodic(w) && !cls.has(rep(w))) cls.set(rep(w), cls.size + 1); });
    const els: El2[] = ws.flatMap((w, k): El2[] => periodic(w)
      ? [seg(addP(mgAt(m, i, k), [-0.4, -0.12]), addP(mgAt(m, i, k), [0.4, 0.12]), 'fixed', 2)]
      : [txt(addP(mgAt(m, i, k), [0, -0.36]), String(cls.get(rep(w))), 'truth', 11)]);
    const reps = [...cls.keys()], y = mgLow(m, i) - 0.6;
    if (reps.length <= 3) reps.forEach((w, k) => els.push(txt([(k - (reps.length - 1) / 2) * 3.6, y], `${k + 1}: ${tStr(lyndon(w))}`, 'truth', 13)));
    return [...els, truthText([0, -3.4], `(${m ** i} − ${per}) / ${i} = ${WITT[m]![i - 1]} classes`, 20)];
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
const MP_S: Stair = { o: [-3.6, -2.0], c: 0.45, gap: 1.2 };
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
  scene: () => scene2([-5.4, -3.0, 5.4, 2.8], seg([-4.3, -2.0], [barX(MP_S, 3) + 0.6, -2.0], 'fixed', 1.5),
    ...[0, 1, 2, 3].map((k) => txt([barX(MP_S, k), -2.35], String(k + 1), 'fixed', 13)), txt([-1.8, -2.75], 'level', 'fixed', 13),
    txt([2.9, 1.6], 'm = 2 inputs', 'given', 18), txt([2.9, 1.0], 'σ at most?', 'accent', 16)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => sigCard(MP_POOL[j]!.s, MP_POOL[j]!.name)) }),
  truth: ({ ids }) => ids.map((j, k) => (isMax(MP_POOL[j]!.s) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [...WITT[2]!.slice(0, 4).flatMap((v, k) => [...barCells(MP_S, k, v, 'truth', 0, false, true), txt(addP(barTop(MP_S, k, v), [0, 0.3]), String(v), 'truth', 15)]),
    truthText([2.9, -0.6], 'max: (2, 1, 2, 3)', 17), truthText([2.9, -1.2], 'every level full', 15)],
  hints: ({ ids }) => {
    const k0 = ids.findIndex((j) => !isMax(MP_POOL[j]!.s)), s0 = MP_POOL[ids[k0]!]!.s, lv = s0.findIndex((v, k) => v !== WITT[2]![k]);
    return [
      [box([2.9, 1.3], 3.4, 1.2)],
      [...WITT[2]!.slice(0, 4).flatMap((v, k) => [...barCells(MP_S, k, v, 'hint', 0, false, true), note(addP(barTop(MP_S, k, v), [0, 0.3]), String(v), 15)]), note([2.9, 0.3], 'most possible', 14)],
      [note([2.9, -0.3], 'every level at max', 14)],
      [note([2.9, -1.0], `${String.fromCharCode(65 + k0)}: σ${sub(lv + 1)} = ${s0[lv]} < ${WITT[2]![lv]}`, 14)],
    ];
  },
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
  const path1: V2[] = [fk3(q)[1]!], path2: V2[] = [fk3(q)[2]!];
  for (let s = 0; s < N; s++) {
    const t = s * h, k1 = minNormRate(q, vel(t)), qm = q.map((x, j) => x + (h / 2) * k1[j]!), k2 = minNormRate(qm, vel(t + h / 2));
    q = q.map((x, j) => x + h * k2[j]!);
    const e = fk3(q)[3]!, want: V2 = [c[0] + sc.R * Math.cos(sc.ca + sc.dir * (t + h)), c[1] + sc.R * Math.sin(sc.ca + sc.dir * (t + h))], cr = minNormRate(q, subP(want, e));
    q = q.map((x, j) => x + cr[j]!);
    if ((s + 1) % 20 === 0) { const f = fk3(q); path1.push(f[1]!); path2.push(f[2]!); }
  }
  return { c, q1: q.map(cl) as [number, number, number], path1, path2 };
});
// Non-redundant 2-link arm (links A2_L): θ̇ = J⁻¹ẋ stays on one elbow branch, so it is the inverse
// kinematics map of x and the joints come back after a lap. Circles keep |sin θ₂| > 0.3.
const A2_L = 1.5;
const ARM2_SC: { q0: [number, number]; R: number; ca: number; dir: number }[] = [
  { q0: [0.3, 1.4], R: 0.6, ca: Math.PI / 2, dir: 1 }, { q0: [0.1, 1.6], R: 0.6, ca: Math.PI / 2, dir: -1 },
  { q0: [0.5, 1.2], R: 0.7, ca: 0.3 * Math.PI, dir: 1 }, { q0: [-0.1, 1.8], R: 0.6, ca: 0, dir: -1 },
];
const fk2 = (q: readonly number[]): V2[] => [[0, 0], clP([A2_L * Math.cos(q[0]!), A2_L * Math.sin(q[0]!)]), clP([A2_L * (Math.cos(q[0]!) + Math.cos(q[0]! + q[1]!)), A2_L * (Math.sin(q[0]!) + Math.sin(q[0]! + q[1]!))])];
/** Inverse kinematics of the 2-link arm on the branch with sign(θ₂) = br. */
function ik2(p: V2, br: number): [number, number] {
  const c2 = clamp((p[0] ** 2 + p[1] ** 2 - 2 * A2_L * A2_L) / (2 * A2_L * A2_L), -1, 1), q2 = br * Math.acos(c2);
  return [Math.atan2(p[1], p[0]) - Math.atan2(A2_L * Math.sin(q2), A2_L + A2_L * Math.cos(q2)), q2];
}
const arm2Lap = memo((k: number) => {
  const sc = ARM2_SC[k]!, tip0 = fk2(sc.q0)[2]!, c: V2 = [tip0[0] - sc.R * Math.cos(sc.ca), tip0[1] - sc.R * Math.sin(sc.ca)], br = Math.sign(sc.q0[1]);
  const path: V2[] = Array.from({ length: 31 }, (_, s) => { const a = sc.ca + sc.dir * (2 * Math.PI * s) / 30; return fk2(ik2([c[0] + sc.R * Math.cos(a), c[1] + sc.R * Math.sin(a)], br))[1]!; });
  return { c, flip: ik2(tip0, -br), path };
});
type ArmCard = 'same' | 'drift' | 'off';
type ArmRule = 'rate' | 'map' | 'rate2';
interface AlI { sc: number; rule: ArmRule; order: ArmCard[] }
const alSc = (i: AlI) => (i.rule === 'rate2' ? ARM2_SC[i.sc]! : ARM_SC[i.sc]!);
const alC = (i: AlI) => (i.rule === 'rate2' ? arm2Lap(i.sc).c : armLap(i.sc).c);
const alFk = (i: AlI, q: readonly number[]) => (i.rule === 'rate2' ? fk2(q) : fk3(q));
/** The pose a card shows: the start pose, the other pose with the same tip (drifted, or for 2 links the
 *  flipped elbow), or a pose whose tip left the circle. */
function armPose(i: AlI, kind: ArmCard): number[] {
  const q0 = alSc(i).q0;
  if (kind === 'same') return [...q0];
  if (kind === 'off') return [q0[0]! + 0.45, ...q0.slice(1)];
  return i.rule === 'rate2' ? arm2Lap(i.sc).flip : armLap(i.sc).q1;
}
function armCard(i: AlI, kind: ArmCard): Scene2 {
  const sc = alSc(i);
  return card([-1.4, -1.0, 3.2, 3.6], circ(alC(i), sc.R, 'accent', false, true, 1.5),
    { k: 'arm', pts: alFk(i, sc.q0), role: 'fixed', opacity: 0.35, width: 8 }, { k: 'arm', pts: alFk(i, armPose(i, kind)), role: 'given', width: 9 });
}
const AL_RULE: Record<ArmRule, [string, string]> = { rate: ['θ̇ = J⁺ ẋ', 'min-norm rates'], map: ['θ = G(x)', 'fixed IK map'], rate2: ['θ̇ = J⁻¹ ẋ', 'inverse rates'] };
const alTruth = (i: AlI): ArmCard => (i.rule === 'rate' ? 'drift' : 'same');
P.push(defineProbe<AlI, number>({
  id: 'nonholonomic.redundant-arm-cyclicity/after-one-lap', concept: 'nonholonomic.redundant-arm-cyclicity', pattern: 'pick-picture', prompt: 'Tool laps the circle once. Final pose?', difficulty: 3,
  generate: (r) => {
    const rule: ArmRule = r.pick(['rate', 'rate', 'map', 'rate2']);
    return { sc: r.int(0, (rule === 'rate2' ? ARM2_SC : ARM_SC).length - 1), rule, order: perm(r, ['same', 'drift', 'off'] as ArmCard[]) };
  },
  scene: (i) => {
    const sc = alSc(i), c = alC(i), pts = alFk(i, sc.q0), tip = pts[pts.length - 1]!, ahead: V2 = addP(c, mulP(u((sc.ca + sc.dir * 0.5) / D), sc.R));
    return scene2([-2.2, -1.6, 7.8, 3.6],
      circ(c, sc.R, 'accent', false, true, 2), arr(tip, ahead, 'accent', undefined, 2.5),
      { k: 'arm', pts, role: 'given', width: 12 }, txt([tip[0], tip[1] + 0.4], 'tool', 'fixed', 13),
      txt([5.6, 2.4], AL_RULE[i.rule][0], 'given', 26), txt([5.6, 1.6], AL_RULE[i.rule][1], 'fixed', 15),
      txt([5.6, 1.0], `${pts.length - 1} joints`, 'given', 15), txt([5.6, 0.4], 'one full lap', 'fixed', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((kd) => armCard(i, kd)), tall: true }),
  truth: (i) => at(i.order, alTruth(i)),
  reveal: (i) => {
    const end = alFk(i, armPose(i, alTruth(i)));
    const paths: El2[] = i.rule === 'rate' ? [poly(armLap(i.sc).path1, 'truth', 2), poly(armLap(i.sc).path2, 'truth', 2), pt(armLap(i.sc).path2[0]!, 'fixed', 'start', 5)]
      : i.rule === 'rate2' ? [poly(arm2Lap(i.sc).path, 'truth', 2, false, true)] : [];
    return [...paths, { k: 'arm', pts: end, role: 'truth', width: 6, opacity: 0.8 },
      truthText([5.6, -0.4], i.rule === 'rate' ? 'joints drifted' : 'joints repeat', 18), truthText([5.6, -1.0], i.rule === 'rate' ? 'elbow path open' : i.rule === 'rate2' ? 'elbow swings back' : 'elbow path closed', 14)];
  },
  hints: (i) => [
    [box([5.6, 2.4], 2.8, 0.8)],
    [note([5.6, -0.6], 'tip returns anyway', 14)],
    [note([5.6, -1.1], i.rule === 'rate2' ? '2 joints, 2 tip coords' : '3 joints, 2 tip coords', 14)],
    [note([5.6, 3.3], i.rule === 'rate' ? 'spare joint wanders' : i.rule === 'map' ? 'same x, same θ' : 'one pose per x', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'off', hint: () => [note([2.5, 3.4], 'the tool tracks the circle', 14)] },
    { test: (p, { rule, order }) => rule === 'rate' && order[p] === 'same', hint: () => [note([2.5, 3.4], 'rate rules can drift', 14)] },
    { test: (p, { rule, order }) => rule === 'map' && order[p] === 'drift', hint: () => [note([2.5, 3.4], 'a map gives one pose per x', 14)] },
    { test: (p, { rule, order }) => rule === 'rate2' && order[p] === 'drift', hint: () => [note([2.5, 3.4], 'no spare joint: no drift', 14)] },
  ],
}));

interface ArI { ids: number[] }
const AR_POOL: { f: string; name: string; closes: boolean; links: 2 | 3 }[] = [
  { f: 'θ = G(x)', name: 'fixed IK map', closes: true, links: 3 },
  { f: 'elbow-up IK', name: 'closed form', closes: true, links: 2 },
  { f: 'θ = table[x]', name: 'lookup table', closes: true, links: 3 },
  { f: 'θ̇ = J⁺ ẋ', name: 'min-norm rates', closes: false, links: 3 },
  { f: 'θ̇ = J⁺ẋ + N z', name: 'null-space rates', closes: false, links: 3 },
  { f: 'θ̇ = J⁻¹ ẋ', name: '2-link rates', closes: true, links: 2 },
  { f: 'θ̇ = (dG/dx) ẋ', name: 'map rates', closes: true, links: 3 },
  { f: 'θ̇ = J_W⁺ ẋ', name: 'weighted rates', closes: false, links: 3 },
];
const arIcon = (links: 2 | 3): El2 => {
  const qs = links === 2 ? [0.5, 1.3] : [0.5, 0.9, 0.9], L = links === 2 ? 0.55 : 0.4, o: V2[] = [[-1.95, -0.85]];
  let a = 0; for (const q of qs) { a += q; const prev = o[o.length - 1]!; o.push(clP([prev[0] + L * Math.cos(a), prev[1] + L * Math.sin(a)])); }
  return { k: 'arm', pts: o, role: 'fixed', width: 5 };
};
P.push(defineProbe<ArI, number[]>({
  id: 'nonholonomic.redundant-arm-cyclicity/pick-rules', concept: 'nonholonomic.redundant-arm-cyclicity', pattern: 'pick-picture', prompt: 'Pick every rule that always closes joint loops.', difficulty: 2,
  generate: (r) => {
    const yes = r.shuffle([0, 1, 2, 5, 6]).slice(0, r.int(1, 2)), no = r.shuffle([3, 4, 7]).slice(0, 4 - yes.length);
    return { ids: r.shuffle([...yes, ...no]) };
  },
  scene: () => {
    const sc = ARM_SC[0]!, { c } = armLap(0);
    return scene2([-2.2, -1.6, 7.8, 3.6], circ(c, sc.R, 'accent', false, true, 2), { k: 'arm', pts: fk3(sc.q0), role: 'given', width: 12 },
      txt([5.4, 2.2], 'tool loop closes', 'accent', 18), txt([5.4, 1.3], 'joints too?', 'given', 18));
  },
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card([-2.2, -1.1, 2.2, 1.2], arIcon(AR_POOL[j]!.links), txt([0.35, 0.35], AR_POOL[j]!.f, 'given', 21), txt([0.35, -0.55], AR_POOL[j]!.name, 'fixed', 15))) }),
  truth: ({ ids }) => ids.map((j, k) => (AR_POOL[j]!.closes ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5.4, 0.2], 'θ a function of x', 18)],
  hints: () => [
    [ring(fk3(ARM_SC[0]!.q0)[1]!, 0.35), ring(fk3(ARM_SC[0]!.q0)[2]!, 0.35)],
    [note([5.4, 0.3], 'rates must integrate', 14)],
    [note([5.4, -0.3], 'a map: θ from x', 14)],
    [note([5.4, -0.9], 'spare joint wanders', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !AR_POOL[ids[k]!]!.closes), hint: () => [note([2.5, 3.4], 'spare joint lets rates drift', 14)] },
    { test: (p, { ids }) => ids.some((j, k) => AR_POOL[j]!.closes && j >= 5 && !p.includes(k)), hint: () => [note([2.5, 3.4], 'these rates follow a map', 14)] },
    { test: (p, { ids }) => ids.some((j, k) => AR_POOL[j]!.closes && !p.includes(k)), hint: () => [note([2.5, 3.4], 'a map returns θ with x', 14)] },
  ],
}));
