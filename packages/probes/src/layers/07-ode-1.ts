// Differential equations, part 1: rules of change, stepping, growth/decay, fields, flows,
// linear systems, rest points, phase pictures, springs, damping, uniqueness and escape.
// Every probe is a picture: x(t) curves you sketch, arrows you draw, states you place.
import {
  defineProbe, scene2, ring, nudge, bracket, note, mark,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, PI, DEG,
  type El2, type V2, type Role, type Scene2,
} from '../kit.ts';
import { rk4, clamp, angleDiff, normalize, eig2, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type Box = readonly [number, number, number, number];
interface Ex { dash?: boolean; opacity?: number }
const P2 = (x: number, y: number): V2 => [x, y];
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const inBox = (p: V2, b: Box) => p[0] >= b[0] - 1e-9 && p[0] <= b[2] + 1e-9 && p[1] >= b[1] - 1e-9 && p[1] <= b[3] + 1e-9;
/** Split a polyline into the pieces that stay inside the box. */
function clipPts(pts: readonly V2[], b: Box, role: Role = 'given', width = 2.5, ex: Ex = {}): El2[] {
  const out: El2[] = [];
  let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, ex)); cur = []; };
  for (const p of pts) { if (Number.isFinite(p[0]) && Number.isFinite(p[1]) && inBox(p, b)) cur.push(p); else flush(); }
  flush();
  return out;
}
/** The part of segment a–b inside the box (Liang–Barsky), or nothing. */
function segIn(a: V2, b: V2, B: Box, role: Role = 'given', width = 2, ex: Ex = {}): El2[] {
  let t0 = 0, t1 = 1;
  const d: V2 = [b[0] - a[0], b[1] - a[1]];
  for (const [p, q] of [[-d[0], a[0] - B[0]], [d[0], B[2] - a[0]], [-d[1], a[1] - B[1]], [d[1], B[3] - a[1]]] as [number, number][]) {
    if (Math.abs(p) < 1e-12) { if (q < 0) return []; continue; }
    const r = q / p;
    if (p < 0) t0 = Math.max(t0, r); else t1 = Math.min(t1, r);
  }
  return t1 > t0 ? [seg([a[0] + d[0] * t0, a[1] + d[1] * t0], [a[0] + d[0] * t1, a[1] + d[1] * t1], role, width, ex)] : [];
}
/** y = f(x) on [x0, x1], clipped to the box. */
const plot = (f: (x: number) => number, x0: number, x1: number, b: Box, role: Role = 'given', width = 2.5, ex: Ex = {}, N = 160) =>
  clipPts(Array.from({ length: N + 1 }, (_, k) => { const x = x0 + ((x1 - x0) * k) / N; return P2(x, f(x)); }), b, role, width, ex);
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: number) => (p: number[], i: I) => { const e = rms(p, truth(i)); return { ok: e <= tol, err: e }; };
/** Solve the scalar ODE ẋ = g(t, x) on [0, T] (RK4) and return x(t) by interpolation. */
function solve1(g: (t: number, x: number) => number, x0: number, T: number, N = 600): (t: number) => number {
  const h = T / N, xs = [x0]; let x = [x0];
  for (let k = 0; k < N; k++) { x = rk4((t, y) => [g(t, y[0]!)], k * h, x, h); xs.push(x[0]!); }
  return (t) => { const u = clamp(t / h, 0, N), i = Math.min(Math.floor(u), N - 1), f = u - i; return xs[i]! * (1 - f) + xs[i + 1]! * f; };
}
/** Follow a planar field F(p, t) from p0 for time T (signed) and return the path. */
function flowPath(F: (p: V2, t: number) => V2, p0: V2, T: number, N = 200): V2[] {
  const h = T / N, out: V2[] = [p0]; let x = [p0[0], p0[1]];
  for (let k = 0; k < N; k++) { x = rk4((t, y) => { const d = F([y[0]!, y[1]!], t); return [d[0], d[1]]; }, k * h, x, h); out.push([x[0]!, x[1]!]); }
  return out;
}
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
/** Time-plot axes: t along y = 0 from 0 (world X = S·t), value axis at X = 0. */
function tAxes(Xmax: number, y0: number, y1: number, tl = 't', yl = 'x', ticks: { at: number; label: string }[] = []): El2[] {
  return [
    arr([0, 0], [Xmax + 0.6, 0], 'fixed', 1.8), arr([0, y0], [0, y1], 'fixed', 1.8),
    txt([Xmax + 0.6, -0.45], tl, 15, 'fixed'), txt([-0.45, y1 - 0.1], yl, 15, 'fixed'),
    ...ticks.flatMap((k): El2[] => [seg([k.at, -0.1], [k.at, 0.1], 'fixed', 1.5), txt([k.at, -0.45], k.label, 13, 'fixed')]),
  ];
}
const intTicks = (T: number, S: number, every = 1) => Array.from({ length: Math.floor(T / every) }, (_, k) => ({ at: (k + 1) * every * S, label: n((k + 1) * every) }));
/** A slope segment of (world) slope m through p, total length 2L. */
const slopeSeg = (p: V2, m: number, L: number, role: Role = 'given', width = 2.5, ex: Ex = {}): El2 => {
  const d = normalize([1, m]);
  return seg([p[0] - d[0]! * L, p[1] - d[1]! * L], [p[0] + d[0]! * L, p[1] + d[1]! * L], role, width, ex);
};
const lineErr = (p: number, ang: number) => Math.min(angleDiff(p, ang), angleDiff(p, ang + PI));
const sgnS = (x: number) => (x < 0 ? `− ${n(-x)}` : `+ ${n(x)}`);
/** Arrows of a field at chosen points, length ∝ magnitude (max `L`). */
function arrowsAt(F: (p: V2) => V2, pts: readonly V2[], role: Role, L = 0.45, maxMag = 1): El2[] {
  return pts.flatMap((p): El2[] => {
    const d = F(p), m = Math.hypot(d[0], d[1]);
    if (m < 1e-9) return [pt(p, role, 3)];
    const s = (L * Math.min(1, m / maxMag)) / m;
    return [arr(p, [p[0] + d[0] * s, p[1] + d[1] * s], role, 1.8)];
  });
}
const unitV = (d: V2): V2 => { const m = Math.hypot(d[0], d[1]) || 1; return [d[0] / m, d[1] / m]; };
const gridPts = (xs: readonly number[], ys: readonly number[]): V2[] => xs.flatMap((x) => ys.map((y) => P2(x, y)));

// ═════════════════════════ ode.equations ═════════════════════════
// x(t) for ẋ = −k x: world X = 3t.
interface DecI { x0: number; k: number }
const DEC_S = 3, DEC_T = 5, DEC_VIEW: Box = [-1.4, -5, 16.4, 5];
const decTruth = ({ x0, k }: DecI) => xsOf(0, DEC_S * DEC_T, 31).map((X) => x0 * Math.exp((-k * X) / DEC_S));
const decSketch = defineProbe<DecI, number[]>({
  id: 'ode.equations/sketch-decay', concept: 'ode.equations', pattern: 'sketch-curve', prompt: 'Sketch x(t) from the start.', difficulty: 2,
  generate: (r) => ({ x0: r.pick([-4, -3, 3, 4, 2.5, -2.5]), k: r.pick([0.5, 1]) }),
  scene: ({ x0, k }) => scene2(DEC_VIEW,
    ...tAxes(DEC_S * DEC_T, -4.6, 4.6, 't', 'x', intTicks(DEC_T, DEC_S)),
    ...[-4, -2, 2, 4].flatMap((y): El2[] => [seg([-0.1, y], [0.1, y], 'fixed', 1.5), txt([-0.55, y], n(y), 12, 'fixed')]),
    pt([0, x0], 'accent', 8),
    txt([10, 4.2], k === 1 ? 'ẋ = −x' : 'ẋ = −x/2', 28)),
  widget: () => ({ k: 'sketch', from: 0, to: DEC_S * DEC_T, samples: 31, yMin: -4.5, yMax: 4.5 }),
  truth: decTruth,
  // RMS alone lets a straight line that hits 0 at t = 2 through: also check the shape at t = 1/k and 2/k
  // (one e-fold apart: the ratio must be near e^(−1) ≈ 0.37 and the curve must not have reached 0).
  judge: (p, i) => {
    const e = rms(p, decTruth(i)), s1 = p[Math.round(6 / i.k)]!, s2 = p[Math.round(12 / i.k)]!, sg = Math.sign(i.x0);
    const shape = Math.sign(s1) === sg && Math.sign(s2) === sg && Math.abs(s2) >= 0.1 && s2 / s1 >= 0.12 && s2 / s1 <= 0.7;
    return { ok: e <= 0.7 && shape, err: shape ? e : Math.max(e, 0.71) };
  },
  reveal: ({ x0, k }) => [...plot((X) => x0 * Math.exp((-k * X) / DEC_S), 0, DEC_S * DEC_T, DEC_VIEW, 'truth', 3),
    // tangent arrows at t = 0, 1, 2, 3: the slope ẋ = −k·x shrinks as x does
    ...[0, 1, 2, 3].map((t) => { const x = x0 * Math.exp(-k * t), d = normalize([1, (-k * x) / DEC_S]); return truthArrow([DEC_S * t, x], [DEC_S * t + d[0]! * 2, x + d[1]! * 2]); }),
    truthText([12, x0 > 0 ? 1.4 : -1.4], 'creeps to 0', 16)],
  hints: ({ x0, k }) => {
    const m = (-k * x0) / DEC_S, d = normalize([1, m]), th = Math.log(2) / k;
    return [
      [ring([0, x0], 0.55), note([1.9, x0 + 0.1], 'start here', 14)],
      [nudge([0, x0], [d[0]! * 2.2, x0 + d[1]! * 2.2], x0 > 0 ? 'falls' : 'rises')],
      [seg([0, 0], [DEC_S * DEC_T, 0], 'hint', 3, { dash: true }), note([8, x0 > 0 ? -0.6 : 0.6], 'never crosses 0', 14)],
      [mark([DEC_S * th, x0 / 2], 'half'), mark([2 * DEC_S * th, x0 / 4], 'quarter')],
    ];
  },
  misconceptions: [
    { test: (p, { x0, k }) => rms(p, xsOf(0, DEC_S * DEC_T, 31).map((X) => clamp(x0 * (1 - (k * X) / DEC_S), -4.5, 4.5))) < 0.8, hint: () => [note([10, -3.4], 'slows near 0')] },
    { test: (p, { x0 }) => Math.abs(last(p)) > Math.abs(x0), hint: () => [note([10, -3.4], 'ẋ opposes x')] },
    { test: (p, { x0, k }) => Math.abs(x0) * Math.exp(-2) > 0.3 && p.slice(Math.round(12 / k)).every((y) => Math.abs(y) < 0.05), hint: () => [note([10, -3.4], 'slows, never stops')] },
  ],
});

// Turn the tangent at a dot to match the rule ẋ = g(x).
const RULES1: { t: string; g: (x: number) => number }[] = [
  { t: 'ẋ = 2 − x', g: (x) => 2 - x }, { t: 'ẋ = x − 1', g: (x) => x - 1 }, { t: 'ẋ = x/2', g: (x) => x / 2 },
  { t: 'ẋ = 3 − x', g: (x) => 3 - x }, { t: 'ẋ = −x/2', g: (x) => -x / 2 },
];
const SLOPES_OK = [-2, -1, -0.5, 0, 0.5, 1, 2];
interface TanI { rule: number; t0: number; x0: number }
const TAN_VIEW: Box = [-1.5, -3.6, 14, 6.4];
const tanSlope = ({ rule, x0 }: TanI) => RULES1[rule]!.g(x0);
const turnTangent = defineProbe<TanI, number>({
  id: 'ode.equations/turn-tangent', concept: 'ode.equations', pattern: 'set-angle', prompt: 'Turn the line to the rule’s slope.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const rule = r.int(0, RULES1.length - 1), x0 = r.int(-2, 3), s = RULES1[rule]!.g(x0);
      if (SLOPES_OK.includes(s) && !(s === 0 && r() < 0.6)) return { rule, t0: r.pick([2, 4, 6]), x0 };
    }
  },
  scene: ({ rule, t0, x0 }) => scene2(TAN_VIEW,
    { k: 'grid', step: 1, role: 'fixed' },
    txt([13.3, -0.45], 't', 15, 'fixed'), txt([-0.5, 6.0], 'x', 15, 'fixed'),
    pt([t0, x0], 'accent', 8), txt([t0, x0 - 0.65], `x = ${n(x0)}`, 15, 'accent'),
    txt([11.5, 5.6], RULES1[rule]!.t, 28)),
  widget: ({ t0, x0 }) => ({ k: 'angle', center: [t0, x0], start: PI / 2, radius: 2.2 }),
  truth: (i) => Math.atan(tanSlope(i)),
  judge: (p, i) => { const e = lineErr(p, Math.atan(tanSlope(i))); return { ok: e <= 6 * DEG, err: e }; },
  reveal: (i) => [slopeSeg([i.t0, i.x0], tanSlope(i), 2.4, 'truth', 3), truthText([i.t0, i.x0 + 1.3], `slope ${n(tanSlope(i))}`, 16)],
  hints: (i) => {
    const s = tanSlope(i), P: V2 = [i.t0, i.x0];
    return [
      [ring(P, 0.5), note([i.t0 + 1.8, i.x0 + 0.9], 'slope = ẋ', 15)],
      [note([11.5, 4.6], s > 0 ? 'ẋ > 0 here' : s < 0 ? 'ẋ < 0 here' : 'ẋ = 0 here', 15)],
      [poly([P, [P[0] + 1, P[1]]], 'hint', 3), note([P[0] + 0.5, P[1] - 0.45], 'run 1', 13)],
      [note([11.5, 3.8], `${RULES1[i.rule]!.t.split('=')[1]!.trim().replace('x', `(${n(i.x0)})`)} = ?`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => tanSlope(i) !== 0 && lineErr(p, Math.atan(-tanSlope(i))) < 6 * DEG, hint: () => [note([11.5, 3.0], 'check the sign')] },
    { test: (p, i) => i.x0 !== tanSlope(i) && lineErr(p, Math.atan(i.x0)) < 6 * DEG, hint: () => [note([11.5, 3.0], 'slope is ẋ, not x')] },
  ],
});

// ═════════════════════════ ode.euler-steps ═════════════════════════
interface EuCase { t: string; g: (x: number) => number; h: number; hs: string; x0s: number[] }
const EU_CASES: EuCase[] = [
  { t: 'ẋ = x', g: (x) => x, h: 1, hs: '1', x0s: [1] },
  { t: 'ẋ = x/2', g: (x) => x / 2, h: 1, hs: '1', x0s: [2] },
  { t: 'ẋ = −x', g: (x) => -x, h: 0.5, hs: '½', x0s: [8, 6] },
  { t: 'ẋ = 4 − x', g: (x) => 4 - x, h: 0.5, hs: '½', x0s: [0, 8] },
  { t: 'ẋ = 6 − x', g: (x) => 6 - x, h: 0.5, hs: '½', x0s: [2, 10] },
  { t: 'ẋ = 5 − x', g: (x) => 5 - x, h: 0.5, hs: '½', x0s: [1, 9] },
];
const EU_DX = 4, EU_VIEW: Box = [-2, -1.2, 15.5, 10.6];
interface EuI { c: number; x0: number; j: number }
const euPts = ({ c, x0 }: EuI) => { const C = EU_CASES[c]!, xs = [x0]; for (let k = 0; k < 3; k++) xs.push(xs[k]! + C.h * C.g(xs[k]!)); return xs; };
const eulerThree = defineProbe<EuI, V2>({
  id: 'ode.euler-steps/three-steps', concept: 'ode.euler-steps', pattern: 'place-point', prompt: 'Take the next step. Where does it land?', difficulty: 2,
  generate: (r) => { const c = r.int(0, EU_CASES.length - 1); return { c, x0: r.pick(EU_CASES[c]!.x0s), j: r.int(1, 3) }; },
  scene: (i) => {
    const C = EU_CASES[i.c]!, xs = euPts(i);
    return scene2(EU_VIEW,
      ...[0, 2, 4, 6, 8, 10].map((y) => seg([0, y], [3 * EU_DX + 0.5, y], 'fixed', 0.8, { opacity: 0.5 })),
      ...[0, 2, 4, 6, 8, 10].map((y) => txt([-0.55, y], String(y), 12, 'fixed')),
      arr([0, 0], [3 * EU_DX + 1.2, 0], 'fixed', 1.8), txt([3 * EU_DX + 1.2, -0.6], 't', 15, 'fixed'), txt([-1.3, 10.2], 'x', 15, 'fixed'),
      ...[0, 1, 2, 3].map((k) => txt([k * EU_DX, -0.6], n(k * C.h), 13, 'fixed')),
      ...[1, 2, 3].map((k) => seg([k * EU_DX, 0], [k * EU_DX, 10.2], 'fixed', 0.8, { dash: true, opacity: 0.6 })),
      ...Array.from({ length: i.j - 1 }, (_, k) => arr([k * EU_DX, xs[k]!], [(k + 1) * EU_DX, xs[k + 1]!], 'given', 2.2)),
      ...Array.from({ length: i.j }, (_, k) => pt([k * EU_DX, xs[k]!], 'given', 7)),
      txt([i.j * EU_DX - EU_DX + 1.1, xs[i.j - 1]! - 0.45], `x = ${n(xs[i.j - 1]!)}`, 14, 'accent'),
      txt([13.6, 10.1], C.t, 22), txt([13.6, 9.1], `h = ${C.hs}`, 18));
  },
  widget: (i) => ({ k: 'point', start: [i.j * EU_DX, euPts(i)[i.j - 1]!], snap: 0.25 }),
  truth: (i) => [i.j * EU_DX, euPts(i)[i.j]!],
  reveal: (i) => { const xs = euPts(i); return [truthArrow([(i.j - 1) * EU_DX, xs[i.j - 1]!], [i.j * EU_DX, xs[i.j]!]), truthPoint([i.j * EU_DX, xs[i.j]!], `x = ${n(xs[i.j]!)}`)]; },
  hints: (i) => {
    const C = EU_CASES[i.c]!, xs = euPts(i), a = xs[i.j - 1]!, g = C.g(a), X = (i.j - 1) * EU_DX, b = a + C.h * g;
    const lo = Math.min(a, b) - 0.75, hi = Math.max(a, b) + 0.75;
    return [
      [ring([X, a], 0.5)],
      [nudge([X, a], [X + 1.4, a + Math.sign(g) * 1.2], g > 0 ? 'ẋ > 0: up' : 'ẋ < 0: down')],
      [seg([i.j * EU_DX, clamp(lo, -1, 10.4)], [i.j * EU_DX, clamp(hi, -1, 10.4)], 'hint', 6, { opacity: 0.6 })],
      [note([X + EU_DX / 2, Math.max(a, b) + 1.3], `${C.hs} × (${n(g)})`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const C = EU_CASES[i.c]!, a = euPts(i)[i.j - 1]!; return C.h !== 1 && Math.abs(p[1] - (a + C.g(a))) < 0.2; }, hint: () => [note([13.6, 7.8], 'times h first')] },
    { test: (p, i) => Math.abs(p[1] - euPts(i)[i.j - 1]!) < 0.2, hint: () => [note([13.6, 7.8], 'move by h·ẋ')] },
  ],
});

// Order the endings at t = 2: Euler with h = 1, h = ½ and the exact curve.
interface OrdCase { t: string; g: (x: number) => number; x0: number; exact: (t: number) => number }
const ORD_CASES: OrdCase[] = [
  { t: 'ẋ = x', g: (x) => x, x0: 1, exact: (t) => Math.exp(t) },
  { t: 'ẋ = −x', g: (x) => -x, x0: 6, exact: (t) => 6 * Math.exp(-t) },
  { t: 'ẋ = 4 − x', g: (x) => 4 - x, x0: 0, exact: (t) => 4 - 4 * Math.exp(-t) },
  { t: 'ẋ = 1 − x', g: (x) => 1 - x, x0: 6, exact: (t) => 1 + 5 * Math.exp(-t) },
  { t: 'ẋ = 6 − x', g: (x) => 6 - x, x0: 1, exact: (t) => 6 - 5 * Math.exp(-t) },
  // a big first step overshoots the rest value: h = ½ ends above the exact curve, h = 1 below it
  { t: 'ẋ = 1.5(2 − x)', g: (x) => 1.5 * (2 - x), x0: 0, exact: (t) => 2 - 2 * Math.exp(-3 * t) },
];
/** The curve bends the other way after a big Euler step jumps past the rest value. */
const ordOvershoot = (C: OrdCase) => (euEnd(C, 1) - C.exact(2)) * (euEnd(C, 0.5) - C.exact(2)) < 0;
const euEnd = (c: OrdCase, h: number) => { let x = c.x0; for (let k = 0; k < Math.round(2 / h); k++) x += h * c.g(x); return x; };
const euPath = (c: OrdCase, h: number, S: number): V2[] => { const out: V2[] = [[0, c.x0]]; let x = c.x0; for (let k = 1; k <= Math.round(2 / h); k++) { x += h * c.g(x); out.push([k * h * S, x]); } return out; };
interface OrdI { c: number; shown: number[] }
const ORD_S = 5, ORD_VIEW: Box = [-1.6, -1.2, 15.5, 8.6], ORD_LX = 11.4;
/** Label heights at t = 2 for [h = 1, h = ½, exact]: the exact label stays at its curve, the others move ≥ 0.6 away. */
function ordLabelYs(C: OrdCase): number[] {
  const v = [euEnd(C, 1), euEnd(C, 0.5), C.exact(2)].map((y) => clamp(y, 0.3, 7.9)), ys = [...v];
  const up = [0, 1].filter((k) => v[k]! >= v[2]!).sort((a, b) => v[a]! - v[b]!), dn = [0, 1].filter((k) => v[k]! < v[2]!).sort((a, b) => v[b]! - v[a]!);
  let y = ys[2]!; for (const k of up) { y = Math.max(v[k]!, y + 0.6); ys[k] = y; }
  y = ys[2]!; for (const k of dn) { y = Math.min(v[k]!, y - 0.6); ys[k] = y; }
  return ys;
}
const ordVals = ({ c }: OrdI) => { const C = ORD_CASES[c]!; return [euEnd(C, 1), euEnd(C, 0.5), C.exact(2)]; };
const ordTruth = (i: OrdI) => [0, 1, 2].sort((a, b) => ordVals(i)[i.shown[a]!]! - ordVals(i)[i.shown[b]!]!);
const ORD_TILES = ['h = 1', 'h = ½', 'exact'];
const eulerOrder = defineProbe<OrdI, number[]>({
  id: 'ode.euler-steps/order-endings', concept: 'ode.euler-steps', pattern: 'order-steps', prompt: 'Order the endings at t = 2.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { c: r.int(0, ORD_CASES.length - 1), shown: scramble(r, 3) };
      if (ordTruth(i).some((x, k) => x !== k)) return i;
    }
  },
  scene: ({ c }) => {
    const C = ORD_CASES[c]!;
    return scene2(ORD_VIEW,
      ...tAxes(2 * ORD_S, -0.2, 8.2, 't', 'x', [{ at: ORD_S, label: '1' }, { at: 2 * ORD_S, label: '2' }]),
      ...[2, 4, 6].map((y) => txt([-0.6, y], String(y), 12, 'fixed')),
      ...plot((X) => C.exact(X / ORD_S), 0, 2 * ORD_S, ORD_VIEW, 'given', 3),
      seg([2 * ORD_S, -0.2], [2 * ORD_S, 8.2], 'fixed', 1, { dash: true }),
      pt([0, C.x0], 'accent', 7), txt([ORD_LX, ordLabelYs(C)[2]!], 'exact', 15),
      txt([13.5, 7.9], C.t, 24), txt([13.5, 6.9], 'x(0) = ' + n(C.x0), 16), txt([13.5, 5.9], 'lowest first', 15, 'accent'));
  },
  widget: (i) => ({ k: 'order', tiles: i.shown.map((k) => ORD_TILES[k]!) }),
  truth: ordTruth,
  reveal: ({ c }) => {
    const C = ORD_CASES[c]!;
    const ys = ordLabelYs(C);
    return [poly(euPath(C, 1, ORD_S), 'truth', 2.5), poly(euPath(C, 0.5, ORD_S), 'truth', 1.8, { dash: true }),
      truthText([ORD_LX, ys[0]!], 'h = 1', 14), truthText([ORD_LX, ys[1]!], 'h = ½', 14)];
  },
  hints: ({ c }) => {
    const C = ORD_CASES[c]!, m = C.g(C.x0) / ORD_S, d = normalize([1, m]);
    const up = C.exact(1) > (C.x0 + C.exact(2)) / 2;     // concave (bends down) if the midpoint lies above the chord
    return [
      [ring([0, C.x0], 0.5), seg([0, C.x0], [d[0]! * 4, C.x0 + d[1]! * 4], 'hint', 2.5, { dash: true })],
      [note([8, 7.6], 'steps follow tangents', 15)],
      [note([8, 6.8], ordOvershoot(C) ? 'big step overshoots' : up ? 'curve bends down' : 'curve bends up', 15)],
      [poly(euPath(C, 1, ORD_S).slice(0, 2), 'hint', 2.5), mark(euPath(C, 1, ORD_S)[1]!, 'h = 1')],
    ];
  },
  misconceptions: [{
    test: (p, i) => p.map((k) => i.shown[k]!)[1] === 2 && ordTruth(i).map((k) => i.shown[k]!)[1] !== 2,
    hint: (i) => [note([8, 5.9], ordOvershoot(ORD_CASES[i.c]!) ? 'h = 1 overshoots' : 'small h hugs')],
  }],
});

// ═════════════════════════ ode.exponential ═════════════════════════
type Fate = 'grow' | 'stay' | 'decay' | 'line';
interface FateI { a: number; order: Fate[] }
const fateOf = (a: number): Fate => (a > 0 ? 'grow' : a < 0 ? 'decay' : 'stay');
const FATE_MINI: Box = [-0.6, -0.6, 4.6, 3.4];
const fateCurve = (f: Fate, a: number) => (t: number) => f === 'grow' ? Math.exp(Math.max(Math.abs(a), 0.5) * 0.8 * t) : f === 'decay' ? Math.exp(-Math.max(Math.abs(a), 0.5) * t) : f === 'stay' ? 1 : 1 + (a === 0 ? -0.5 : a) * t;
const fatePick = defineProbe<FateI, number>({
  id: 'ode.exponential/pick-fate', concept: 'ode.exponential', pattern: 'pick-picture', prompt: 'Which graph does x(t) follow?', difficulty: 1,
  generate: (r) => ({ a: r.pick([-1, -0.5, 0, 0.5, 1, -1.5, 1.5]), order: r.shuffle(['grow', 'stay', 'decay', 'line'] as Fate[]) }),
  scene: ({ a }) => scene2([-2.8, -2.6, 9, 3.8],
    { k: 'numberline', from: -2, to: 2, step: 0.5, y: 0, role: 'fixed', labels: false },
    ...[-2, -1, 0, 1, 2].map((v) => txt([v, -0.5], n(v), 13, 'fixed')),
    pt([a, 0], 'accent', 9), txt([a, 0.6], `a = ${n(a)}`, 18, 'accent'), txt([0, 2.9], 'ẋ = a x', 28), txt([0, 2.0], 'x(0) = 1', 16),
    ...tAxes(4.5, -0.3, 3.2, 't', 'x').map((e) => shift(e, 3.4, -1.6)),
    pt([3.4, -0.6], 'given', 6)),
  widget: ({ a, order }) => ({ k: 'choice', options: order.map((f) => scene2(FATE_MINI, ...tAxes(4, -0.3, 3.1, 't', 'x'), ...plot(fateCurve(f, a), 0, 4, FATE_MINI, 'given', 3))) }),
  truth: ({ a, order }) => order.indexOf(fateOf(a)),
  // the true x(t) = e^(at) in the inset (origin at (3.4, −1.6), one unit per unit), with slope ticks ẋ = a·x
  reveal: ({ a }) => {
    // tangent arrows at points along the curve at least 0.9 apart (still low enough to fit)
    const O: V2 = [3.4, -1.6], at: V2[] = [];
    for (let t = 0; t <= 3.6; t += 0.1) { const p: V2 = [t, Math.exp(a * t)]; if (p[1] <= 2.4 && (!at.length || Math.hypot(p[0] - last(at)[0], p[1] - last(at)[1]) >= 0.9)) at.push(p); }
    return [
      ...plot((t) => Math.exp(a * t), 0, 4.5, [0, -0.3, 4.6, 3.1], 'truth', 3).map((e) => shift(e, O[0], O[1])),
      // forward tangent arrows: the slope is a·x, so it steepens as x grows (or flattens as x shrinks)
      ...at.slice(0, 3).map(([t, x]) => { const d = normalize([1, a * x]); return shift(truthArrow([t, x], [t + d[0]! * 0.6, x + d[1]! * 0.6]), O[0], O[1]); }),
      truthText([O[0] + 3.4, O[1] + 3.0], 'slope = a·x', 15),
      truthText([0, -1.9], fateOf(a) === 'grow' ? 'blows up' : fateOf(a) === 'decay' ? 'dies out' : 'stays put', 20),
    ];
  },
  hints: ({ a }) => [
    [ring([a, 0], 0.45)],
    [note([0, -1.3], 'sign of a decides', 15)],
    [nudge([3.4, -0.6], [4.6, -0.6 + a * 1.2], `ẋ = ${n(a)} at start`)],
    [note([6.5, 3.3], 'rate ∝ x', 15), note([6.5, 2.6], a === 0 ? 'ẋ = 0 always' : a > 0 ? 'bigger x, faster' : 'smaller x, slower', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'line', hint: () => [note([0, -2.1], 'rate ∝ x')] },
    { test: (p, i) => i.order[p] === 'stay' && i.a !== 0, hint: () => [note([0, -2.1], 'a ≠ 0: it moves')] },
    { test: (p, i) => (i.order[p] === 'grow' && i.a < 0) || (i.order[p] === 'decay' && i.a > 0), hint: () => [note([0, -2.1], 'check sign of a')] },
  ],
});
/** Move an element by (dx, dy) — for insets. */
function shift(e: El2, dx: number, dy: number): El2 {
  const m = (p: V2): V2 => [p[0] + dx, p[1] + dy];
  switch (e.k) {
    case 'segment': return { ...e, a: m(e.a), b: m(e.b) };
    case 'arrow': return { ...e, from: m(e.from), to: m(e.to) };
    case 'text': return { ...e, at: m(e.at) };
    case 'point': return { ...e, at: m(e.at) };
    case 'polyline': return { ...e, pts: e.pts.map(m) };
    case 'circle': return { ...e, c: m(e.c) };
    default: return e;
  }
}

// Read the rate a from the curve x(0)·e^(at): world X = 2t.
interface RateI { a: number; x0: number }
const RATE_S = 2, RATE_VIEW: Box = [-1.4, -1.2, 12.6, 6.8];
const readRate = defineProbe<RateI, number>({
  id: 'ode.exponential/read-rate', concept: 'ode.exponential', pattern: 'set-value', prompt: 'Read a from the curve.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([-1, -0.5, 0.5, 1, -1.5, 1.5, -2]), x0 = a < 0 ? r.pick([3, 4, 5]) : r.pick([1, 2, 3]);
      if (a > 0 && Math.log(6 / x0) / a < 1.2) continue;
      if (Math.abs(a * x0) > 8) continue;
      return { a, x0 };
    }
  },
  scene: ({ a, x0 }) => scene2(RATE_VIEW,
    { k: 'grid', step: 1, role: 'fixed' },
    ...tAxes(10, -0.2, 6.4, 't', 'x', intTicks(5, RATE_S)),
    ...plot((X) => x0 * Math.exp((a * X) / RATE_S), 0, 10, RATE_VIEW, 'given', 3),
    pt([0, x0], 'accent', 7, `x(0) = ${x0}`), txt([9.5, 6.2], 'x = x(0)·e^(at)', 18)),
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ a }) => a,
  // the tangent at t = 0 as the same rise/run triangle as hint 4, and the division that gives a
  reveal: ({ a, x0 }) => {
    const dt = Math.abs(a) >= 1 ? 0.5 : 1, end: V2 = [RATE_S * dt, x0 + a * x0 * dt];
    return [seg([0, x0], end, 'truth', 3), poly([[0, x0], [end[0], x0], end], 'truth', 1.5, { dash: true }),
      truthText([5, 5.2], `a = ${n(a)}`, 22), truthText([5, 4.4], `ẋ(0) ÷ x(0) = ${n(a * x0)} ÷ ${n(x0)}`, 16)];
  },
  // a dashed tangent from x(0) with the slope a·x(0) of the current guess: line it up with the curve
  live: ({ x0 }, p) => { const d = normalize([RATE_S, p * x0]); return [seg([0, x0], [d[0]! * 3.2, x0 + d[1]! * 3.2], 'given', 1.8, { dash: true })]; },
  hints: ({ a, x0 }) => {
    const dt = Math.abs(a) >= 1 ? 0.5 : 1, rise = a * x0 * dt, end: V2 = [RATE_S * dt, x0 + rise];
    return [
      [ring([0, x0], 0.55)],
      [note([5, 5.2], a > 0 ? 'rising: a > 0' : 'falling: a < 0', 16)],
      [note([5, 4.4], 'a = ẋ ÷ x at t = 0', 15)],
      [seg([0, x0], end, 'hint', 2.5, { dash: true }), poly([[0, x0], [end[0], x0], end], 'hint', 2), note([end[0] + 1.3, (x0 + end[1]) / 2], `rise ${n(rise)}`, 14), note([end[0] / 2, x0 + (a > 0 ? -0.4 : 0.4)], `run ${n(dt)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { a, x0 }) => x0 !== 1 && Math.abs(p - a * x0) < 0.13, hint: () => [note([5, 3.6], 'divide by x(0)')] },
    { test: (p, { a }) => Math.abs(p + a) < 0.13, hint: () => [note([5, 3.6], 'check the sign')] },
  ],
});

// ═════════════════════════ ode.vector-fields ═════════════════════════
// A leaf drifts with the wind F = (1, g(x, y)); its path is a graph y(x).
const LEAF: { t: string; g: (x: number, y: number) => number; y0s: number[]; flat?: (x: number) => V2[] }[] = [
  { t: 'F = (1, −y/2)', g: (_x, y) => -y / 2, y0s: [3, -3, 2.5, -2.5] },
  { t: 'F = (1, y/6)', g: (_x, y) => y / 6, y0s: [0.5, -0.5] },
  { t: 'F = (1, x/4)', g: (x) => x / 4, y0s: [1, 1.5] },
  { t: 'F = (1, −x/4)', g: (x) => -x / 4, y0s: [-1, -1.5] },
  { t: 'F = (1, (1 − y)/2)', g: (_x, y) => (1 - y) / 2, y0s: [-3, 4] },
];
const LEAF_VIEW: Box = [-6.8, -4.6, 6.8, 4.9];
interface LeafI { f: number; y0: number }
const leafSol = ({ f, y0 }: LeafI) => solve1((s, y) => LEAF[f]!.g(s - 6, y), y0, 12);
const leafTruth = (i: LeafI) => { const s = leafSol(i); return xsOf(-6, 6, 37).map((x) => clamp(s(x + 6), -4.5, 4.5)); };
const leafPath = defineProbe<LeafI, number[]>({
  id: 'ode.vector-fields/leaf-path', concept: 'ode.vector-fields', pattern: 'sketch-curve', prompt: 'Sketch the leaf’s path in the wind.', difficulty: 2,
  generate: (r) => { const f = r.int(0, LEAF.length - 1); return { f, y0: r.pick(LEAF[f]!.y0s) }; },
  scene: ({ f, y0 }) => scene2(LEAF_VIEW,
    { k: 'field', f: ([x, y]) => [1, LEAF[f]!.g(x, y)], step: 1, role: 'fixed' },
    pt([-6, y0], 'accent', 9, 'leaf'), txt([3.6, 4.45], LEAF[f]!.t, 20)),
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 37, yMin: -4.5, yMax: 4.5 }),
  truth: leafTruth,
  judge: sketchJudge(leafTruth, 0.6),
  reveal: (i) => { const s = leafSol(i); return plot((x) => s(x + 6), -6, 6, LEAF_VIEW, 'truth', 3); },
  hints: (i) => {
    const s = leafSol(i), g0 = LEAF[i.f]!.g(-6, i.y0), d = normalize([1, g0]);
    const flat: El2[] = i.f === 0 ? [seg([-6.5, 0], [6.5, 0], 'hint', 2.5, { dash: true })] : i.f === 4 ? [seg([-6.5, 1], [6.5, 1], 'hint', 2.5, { dash: true })]
      : i.f === 1 ? [seg([-6.5, 0], [6.5, 0], 'hint', 2.5, { dash: true })] : [seg([0, -4.5], [0, 4.5], 'hint', 2.5, { dash: true })];
    return [
      [ring([-6, i.y0], 0.5)],
      [nudge([-6, i.y0], [-6 + d[0]! * 1.6, i.y0 + d[1]! * 1.6], 'follow arrows')],
      [...flat, note([i.f === 2 || i.f === 3 ? 1.4 : 4.6, i.f === 4 ? 1.5 : i.f === 2 || i.f === 3 ? -4.1 : 0.5], 'flat arrows', 14)],
      plot((x) => s(x + 6), -6, -2, LEAF_VIEW, 'hint', 3),
    ];
  },
  misconceptions: [{
    test: (p, i) => { const g0 = LEAF[i.f]!.g(-6, i.y0); return Math.abs(g0) > 0.05 && rms(p, xsOf(-6, 6, 37).map((x) => clamp(i.y0 + g0 * (x + 6), -4.5, 4.5))) < 0.6; },
    hint: () => [note([3.6, 3.6], 'arrows turn')],
  }],
});

// Draw the field's arrow at a dot from its formula.
const FV: { t: string; f: (p: V2) => V2 }[] = [
  { t: 'F = (−y, x)', f: ([x, y]) => [-y, x] }, { t: 'F = (y, x)', f: ([x, y]) => [y, x] },
  { t: 'F = (x, −y)', f: ([x, y]) => [x, -y] }, { t: 'F = (1, x)', f: ([x]) => [1, x] },
  { t: 'F = (y, 1)', f: ([, y]) => [y, 1] }, { t: 'F = (x − y, 1)', f: ([x, y]) => [x - y, 1] },
];
const FV_VIEW: Box = [-7, -4.5, 7, 4.5];
interface FvI { f: number; p: V2 }
const fvTip = ({ f, p }: FvI): V2 => { const d = FV[f]!.f(p); return [p[0] + d[0], p[1] + d[1]]; };
const drawArrow = defineProbe<FvI, V2>({
  id: 'ode.vector-fields/draw-arrow', concept: 'ode.vector-fields', pattern: 'place-vector', prompt: 'Draw the field’s arrow at the dot.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const f = r.int(0, FV.length - 1), p: V2 = [r.int(-3, 3), r.int(-2, 2)], d = FV[f]!.f(p), t = fvTip({ f, p });
      if (Math.hypot(d[0], d[1]) < 1 || Math.abs(d[0]) > 3 || Math.abs(d[1]) > 3 || Math.abs(t[0]) > 6 || Math.abs(t[1]) > 3.8) continue;
      if (d[0] === 1 && d[1] === 0) continue;
      return { f, p };
    }
  },
  scene: ({ f, p }) => scene2(FV_VIEW, { k: 'grid', step: 1, role: 'fixed' },
    pt(p, 'accent', 8, `(${n(p[0])}, ${n(p[1])})`), txt([-4.6, 4.0], FV[f]!.t, 22)),
  widget: ({ p }) => ({ k: 'vector', from: p, start: [p[0] + 0.5, p[1] + 1], snap: 0.5 }),
  truth: fvTip,
  reveal: (i) => [truthArrow(i.p, fvTip(i), `(${n(fvTip(i)[0] - i.p[0])}, ${n(fvTip(i)[1] - i.p[1])})`)],
  hints: (i) => {
    const d = FV[i.f]!.f(i.p), sx = Math.sign(d[0]) || 1, sy = Math.sign(d[1]) || 1;
    return [
      [ring(i.p, 0.5), note([-4.6, 3.2], `x = ${n(i.p[0])}, y = ${n(i.p[1])}`, 15)],
      [note([-4.6, 2.4], 'first → across', 15)],
      [poly([i.p, [i.p[0] + sx * 3.2, i.p[1]], [i.p[0] + sx * 3.2, i.p[1] + sy * 3.2], [i.p[0], i.p[1] + sy * 3.2]], 'hint', 1.5, { closed: true, fill: true, opacity: 0.35 })],
      d[0] !== 0 ? [arr(i.p, [i.p[0] + d[0], i.p[1]], 'hint', 2.5), note([i.p[0] + d[0] / 2, i.p[1] - 0.45], `across ${n(d[0])}`, 13)]
        : [note([i.p[0], i.p[1] - 0.6], 'across 0', 13)],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const d = FV[i.f]!.f(i.p); return d[0] !== d[1] && Math.hypot(q[0] - i.p[0] - d[1], q[1] - i.p[1] - d[0]) < 0.2; }, hint: () => [note([-4.6, 1.6], 'components swapped')] },
    { test: (q, i) => { const d = FV[i.f]!.f(i.p); return Math.hypot(q[0] - d[0], q[1] - d[1]) < 0.2 && Math.hypot(i.p[0], i.p[1]) > 0.5; }, hint: () => [note([-4.6, 1.6], 'start at dot')] },
    { test: (q, i) => { const d = FV[i.f]!.f(i.p); return Math.hypot(q[0] - i.p[0] + d[0], q[1] - i.p[1] + d[1]) < 0.2; }, hint: () => [note([-4.6, 1.6], 'check the signs')] },
  ],
});

// ═════════════════════════ ode.flows ═════════════════════════
type MapK = 'rot' | 'rotBack' | 'stretch' | 'squeeze' | 'shear' | 'shearY';
const FLOWMAP: Record<MapK, { t: string; tt: string; F: (p: V2) => V2; M: Mat; opp: MapK }> = {
  rot: { t: 'F = (−y, x)', tt: 't = π/2', F: ([x, y]) => [-y, x], M: [[0, -1], [1, 0]], opp: 'rotBack' },
  rotBack: { t: 'F = (y, −x)', tt: 't = π/2', F: ([x, y]) => [y, -x], M: [[0, 1], [-1, 0]], opp: 'rot' },
  stretch: { t: 'F = (x, −y)', tt: 't ≈ 0.7', F: ([x, y]) => [x, -y], M: [[2, 0], [0, 0.5]], opp: 'squeeze' },
  squeeze: { t: 'F = (−x, y)', tt: 't ≈ 0.7', F: ([x, y]) => [-x, y], M: [[0.5, 0], [0, 2]], opp: 'stretch' },
  shear: { t: 'F = (y, 0)', tt: 't = 1', F: ([, y]) => [y, 0], M: [[1, 1], [0, 1]], opp: 'shearY' },
  shearY: { t: 'F = (0, x)', tt: 't = 1', F: ([x]) => [0, x], M: [[1, 0], [1, 1]], opp: 'shear' },
};
const MAPKS = Object.keys(FLOWMAP) as MapK[];
const applyM = (M: Mat, p: V2): V2 => [M[0]![0]! * p[0] + M[0]![1]! * p[1], M[1]![0]! * p[0] + M[1]![1]! * p[1]];
const FLAG: V2[] = [[0, 0], [1, 0], [1, 0.5], [0.4, 0.5], [0.4, 1], [0, 1]];   // an L-shaped blob, orientation visible
interface BlobI { m: MapK; c: V2; opts: MapK[] }
const blobPts = (c: V2) => FLAG.map((q): V2 => [1.4 * q[0] + c[0], 1.4 * q[1] + c[1]]);
const blobFlow = defineProbe<BlobI, number>({
  id: 'ode.flows/blob-shape', concept: 'ode.flows', pattern: 'pick-picture', prompt: 'What does the blob look like after?', difficulty: 3,
  generate: (r) => {
    const m = r.pick(MAPKS), others = r.shuffle(MAPKS.filter((k) => k !== m && k !== FLOWMAP[m].opp)).slice(0, 2);
    return { m, c: r.pick([[0.3, 0.2], [0.2, 0.3], [-1.6, 0.2], [0.2, -1.6]] as V2[]), opts: r.shuffle([m, FLOWMAP[m].opp, ...others]) };
  },
  scene: ({ m, c }) => scene2([-6.6, -3.4, 6.6, 3.4],
    { k: 'field', f: FLOWMAP[m].F, step: 1, role: 'fixed', opacity: 0.55 },
    poly(blobPts(c), 'accent', 2.5, { closed: true, fill: true }),
    txt([-4.3, 2.9], FLOWMAP[m].t, 20), txt([4.6, 2.9], `flow for ${FLOWMAP[m].tt}`, 17)),
  widget: ({ c, opts }) => ({ k: 'choice', tall: true, options: opts.map((k) => scene2([-3.8, -3.6, 3.8, 3.6],
    seg([-3.6, 0], [3.6, 0], 'fixed', 1), seg([0, -3.5], [0, 3.5], 'fixed', 1),
    poly(blobPts(c), 'fixed', 1.5, { closed: true, dash: true }),
    poly(blobPts(c).map((p) => applyM(FLOWMAP[k].M, p)), 'given', 3, { closed: true, fill: true }))) }),
  truth: ({ m, opts }) => opts.indexOf(m),
  reveal: ({ m, c }) => [poly(blobPts(c).map((p) => applyM(FLOWMAP[m].M, p)), 'truth', 3, { closed: true, fill: true })],
  hints: ({ m, c }) => {
    const ctr: V2 = [c[0] + 0.55, c[1] + 0.55], F = FLOWMAP[m].F, path = flowPath((p) => F(p), ctr, m === 'rot' || m === 'rotBack' ? PI / 2 : m === 'shear' || m === 'shearY' ? 1 : Math.log(2), 60);
    return [
      [ring(ctr, 1)],
      [...arrowsAt(F, blobPts(c).slice(0, 3), 'hint', 0.7, 0.8), note([4.6, 2.1], 'corners ride arrows', 14)],
      [poly(path, 'hint', 2.5, { dash: true })],
      [mark(last(path), 'centre lands'), ...(m === 'stretch' ? [note([4.6, 1.3], 'x doubles, y halves', 14)] : m === 'squeeze' ? [note([4.6, 1.3], 'x halves, y doubles', 14)] : [])],
    ];
  },
  misconceptions: [{ test: (p, i) => i.opts[p] === FLOWMAP[i.m].opp, hint: () => [note([4.6, 0.5], 'check arrow direction', 14)] }],
});

// Carry one point along the flow for time t.
type CarryK = 'rot' | 'rot2' | 'uniform' | 'shear' | 'shearY';
const CARRY: Record<CarryK, { t: string; tt: string; F: (p: V2) => V2; T: number; go: (p: V2) => V2 }> = {
  rot: { t: 'F = (−y, x)', tt: 't = π/2', F: ([x, y]) => [-y, x], T: PI / 2, go: ([x, y]) => [-y, x] },
  rot2: { t: 'F = (−y, x)', tt: 't = π', F: ([x, y]) => [-y, x], T: PI, go: ([x, y]) => [-x, -y] },
  uniform: { t: 'F = (1, ½)', tt: 't = 2', F: () => [1, 0.5], T: 2, go: ([x, y]) => [x + 2, y + 1] },
  shear: { t: 'F = (y, 0)', tt: 't = 2', F: ([, y]) => [y, 0], T: 2, go: ([x, y]) => [x + 2 * y, y] },
  shearY: { t: 'F = (0, x)', tt: 't = 1', F: ([x]) => [0, x], T: 1, go: ([x, y]) => [x, y + x] },
};
const CARRY_VIEW: Box = [-7, -3.8, 7, 3.8];
interface CarryI { k: CarryK; p: V2 }
const carryPoint = defineProbe<CarryI, V2>({
  id: 'ode.flows/carry-point', concept: 'ode.flows', pattern: 'place-point', prompt: 'Where is the point after time t?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const k = r.pick(Object.keys(CARRY) as CarryK[]), p: V2 = [r.int(-3, 3), r.int(-3, 3)], q = CARRY[k].go(p);
      if (Math.hypot(q[0] - p[0], q[1] - p[1]) < 1 || Math.abs(q[0]) > 6 || Math.abs(q[1]) > 3.3 || Math.abs(p[0]) > 6) continue;
      return { k, p };
    }
  },
  scene: ({ k, p }) => scene2(CARRY_VIEW, { k: 'grid', step: 1, role: 'fixed' },
    { k: 'field', f: CARRY[k].F, step: 1, role: 'fixed', opacity: 0.55 },
    pt(p, 'accent', 8, 'start'), txt([-4.9, 3.35], CARRY[k].t, 20), txt([4.9, 3.35], CARRY[k].tt, 20)),
  widget: ({ p }) => ({ k: 'point', start: [p[0] + 0.5, p[1] + 0.5], snap: 0.5 }),
  truth: ({ k, p }) => CARRY[k].go(p),
  tolerance: 0.2,
  reveal: ({ k, p }) => [...clipPts(flowPath((x) => CARRY[k].F(x), p, CARRY[k].T, 80), CARRY_VIEW, 'truth', 2.5), truthPoint(CARRY[k].go(p))],
  hints: ({ k, p }) => {
    const C = CARRY[k], d = C.F(p), m = Math.hypot(d[0], d[1]) || 1, full = flowPath((x) => C.F(x), p, C.T, 80);
    // straight fields: the ray from p along the arrow, cut where it leaves the view
    const u: V2 = [d[0] / m, d[1] / m], B = CARRY_VIEW;
    const exit = Math.min(...[0, 1].map((j) => (u[j]! > 1e-9 ? (B[j + 2]! - p[j]!) / u[j]! : u[j]! < -1e-9 ? (B[j]! - p[j]!) / u[j]! : Infinity)));
    const path: El2[] = k === 'rot' || k === 'rot2' ? [{ k: 'circle', c: [0, 0], r: Math.hypot(p[0], p[1]), role: 'hint', dash: true }]
      : [seg(p, [p[0] + u[0] * exit, p[1] + u[1] * exit], 'hint', 6, { opacity: 0.45 })];
    return [
      [ring(p, 0.5)],
      [nudge(p, [p[0] + u[0] * 1.3, p[1] + u[1] * 1.3]), note([4.9, 2.9], 'follow arrows', 14)],
      [...path, note([4.9, 2.2], 'stays on this', 14)],
      [mark(full[40]!), note([full[40]![0], full[40]![1] - 0.55], 'halfway', 14)],
    ];
  },
  misconceptions: [
    { test: (q, { k, p }) => k === 'rot' && Math.hypot(q[0] - p[1], q[1] + p[0]) < 0.2, hint: () => [note([4.9, 1.7], 'arrows turn left', 14)] },
    { test: (q, { k, p }) => k === 'uniform' && Math.hypot(q[0] - p[0] - 1, q[1] - p[1] - 0.5) < 0.2, hint: () => [note([4.9, 1.7], 'for the whole t', 14)] },
  ],
});

// ═════════════════════════ ode.linear-systems ═════════════════════════
type Kind = 'sink' | 'source' | 'saddle' | 'center' | 'spiralIn' | 'spiralOut';
const KINDS: Record<Kind, { As: Mat[]; name: string }> = {
  sink: { As: [[[-2, 0], [0, -1]], [[-1, 1], [0, -2]], [[-3, 1], [1, -3]]], name: 'all in' },
  source: { As: [[[1, 0], [0, 2]], [[2, 1], [0, 1]], [[3, 1], [1, 3]]], name: 'all out' },
  saddle: { As: [[[1, 0], [0, -1]], [[0, 1], [1, 0]], [[1, 2], [2, 1]]], name: 'in and out' },
  center: { As: [[[0, -1], [1, 0]], [[0, 1], [-2, 0]], [[0, 2], [-1, 0]]], name: 'closed loops' },
  spiralIn: { As: [[[-1, -2], [2, -1]], [[-0.5, 1], [-1, -0.5]], [[-1, 3], [-3, -1]]], name: 'spiral in' },
  spiralOut: { As: [[[0.5, -1], [1, 0.5]], [[1, 2], [-2, 1]], [[0.4, 2], [-2, 0.4]]], name: 'spiral out' },
};
const KIND_KEYS = Object.keys(KINDS) as Kind[];
const mulA = (A: Mat, p: V2): V2 => applyM(A, p);
const MINI: Box = [-3, -3, 3, 3];
function portrait(A: Mat, role: Role = 'given'): El2[] {
  const starts: V2[] = [[2.6, 0.9], [-2.6, -0.9], [0.9, -2.6], [-0.9, 2.6], [2.2, -2.2], [-2.2, 2.2], [0.4, 0.15], [-0.4, -0.15]];
  const ev = eig2(A), sp = Math.max(...ev.map((e) => Math.hypot(e.re, e.im)));
  // sources and outward spirals: run the edge starts backward so the curves grow out of the centre
  const out = Math.min(...ev.map((e) => e.re)) > 0;
  return [
    { k: 'field', f: (p) => mulA(A, p), step: 1, role: 'fixed', opacity: 0.6 },
    ...starts.flatMap((s) => {
      const edge = Math.hypot(s[0], s[1]) > 1;
      const fw = out && edge ? flowPath((p) => mulA(A, p), s, -3.5 / sp, 140).reverse() : flowPath((p) => mulA(A, p), s, 3.5 / sp, 140);
      const cut = fw.findIndex((p) => !inBox(p, MINI));
      const pts = cut < 0 ? fw : fw.slice(0, cut);
      if (pts.length < 3) return [];
      const a = pts[Math.floor(pts.length * 0.55)]!, b = pts[Math.floor(pts.length * 0.55) + 1]!;
      return [...clipPts(pts, MINI, role, 2), arr(a, [a[0] + (b[0] - a[0]) * 0.01, a[1] + (b[1] - a[1]) * 0.01], role, 2)];
    }),
  ];
}
interface PortI { k: Kind; a: number; opts: Kind[] }
const portA = ({ k, a }: PortI) => KINDS[k].As[a]!;
/** Hint 4: 40% of one true trajectory, drawn in the empty axes at the right (centre (3.5, 0), scale 0.9). */
function portTrail(A: Mat): El2[] {
  const ev = eig2(A), sp = Math.max(...ev.map((e) => Math.hypot(e.re, e.im))), out = Math.min(...ev.map((e) => e.re)) > 0;
  const path = flowPath((p) => mulA(A, p), out ? [0.35, 0.12] : [2.6, 0.9], (out ? 2.1 : 1.4) / sp, 80).map((p): V2 => [3.5 + 0.9 * p[0], 0.9 * p[1]]);
  const pts = clipPts(path, [0.8, -2.7, 6.2, 2.7], 'hint', 2.5);
  const inPts = path.filter((p) => inBox(p, [0.8, -2.7, 6.2, 2.7]));
  const a = inPts[Math.max(0, inPts.length - 3)]!, b = last(inPts);
  return [...pts, pt(path[0]!, 'hint', 4), arr(a, b, 'hint', 2.5)];
}
const eigText = (A: Mat) => { const e = eig2(A); return e[0]!.im === 0 ? `λ = ${n(e[0]!.re)}, ${n(e[1]!.re)}` : `λ = ${n(e[0]!.re)} ± ${n(Math.abs(e[0]!.im))}i`; };
const pickPortrait = defineProbe<PortI, number>({
  id: 'ode.linear-systems/pick-portrait', concept: 'ode.linear-systems', pattern: 'pick-picture', prompt: 'Which phase picture does A make?', difficulty: 3,
  generate: (r) => { const k = r.pick(KIND_KEYS); return { k, a: r.int(0, 2), opts: r.shuffle([k, ...r.shuffle(KIND_KEYS.filter((x) => x !== k)).slice(0, 3)]) }; },
  scene: (i) => scene2([-7, -3.5, 7, 3.5],
    txt([-4.2, 2.6], 'ẋ = A x', 26), txt([-5.9, 0.2], 'A =', 22),
    { k: 'matrix', at: [-5.2, 1.0], rows: portA(i), cell: 40 },
    seg([0.8, 0], [6.2, 0], 'fixed', 1.2), seg([3.5, -2.7], [3.5, 2.7], 'fixed', 1.2), txt([6.4, -0.35], 'x₁', 14, 'fixed'), txt([3.85, 2.8], 'x₂', 14, 'fixed')),
  widget: ({ k, a, opts }) => ({ k: 'choice', options: opts.map((o) => scene2(MINI, seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1), ...portrait(KINDS[o].As[o === k ? a : 0]!))) }),
  truth: ({ k, opts }) => opts.indexOf(k),
  reveal: (i) => [truthText([3.5, -3.05], KINDS[i.k].name, 18), truthText([-4.2, -2.6], eigText(portA(i)), 18)],
  hints: (i) => {
    const A = portA(i), e1 = mulA(A, [1, 0]), e2 = mulA(A, [0, 1]), s = 0.55;
    return [
      [ring([-3.9, 0.2], 1.45)],
      [arr([4.7, 0], [4.7 + e1[0] * s, e1[1] * s], 'hint', 2.5, 'A·e₁'), arr([3.5, 1.2], [3.5 + e2[0] * s, 1.2 + e2[1] * s], 'hint', 2.5, 'A·e₂'), pt([4.7, 0], 'hint', 4), pt([3.5, 1.2], 'hint', 4)],
      [note([-4.2, -1.8], eig2(A)[0]!.im === 0 ? 'real λ: no spin' : 'complex λ: spins', 15)],
      portTrail(A),
    ];
  },
  misconceptions: [
    { test: (p, i) => (i.opts[p] === 'center') !== (i.k === 'center') && (i.k === 'spiralIn' || i.k === 'spiralOut' || i.opts[p] === 'spiralIn' || i.opts[p] === 'spiralOut'), hint: () => [note([-0.6, 3.0], 'Re λ = 0 ⇒ loops', 15)] },
    { test: (p, i) => (i.k === 'sink' && i.opts[p] === 'source') || (i.k === 'source' && i.opts[p] === 'sink') || (i.k === 'spiralIn' && i.opts[p] === 'spiralOut') || (i.k === 'spiralOut' && i.opts[p] === 'spiralIn'), hint: () => [note([-0.6, 3.0], 'λ < 0 pulls in', 15)] },
    { test: (p, i) => i.k === 'saddle' && i.opts[p] !== 'saddle', hint: () => [note([-0.6, 3.0], 'λ signs differ', 15)] },
  ],
});

// Flow a point by e^(At) for a few simple A.
type ExpK = 'diag' | 'rot' | 'shear';
interface ExpI { k: ExpK; a: number; b: number; t: number; p: V2 }
const LN2 = Math.log(2);
const lnText = (c: number) => (c === 0 ? '0' : c > 0 ? 'ln 2' : '−ln 2');
const expM = (i: ExpI): Mat => i.k === 'diag' ? [[2 ** (i.a * i.t), 0], [0, 2 ** (i.b * i.t)]] : i.k === 'rot' ? [[0, -1], [1, 0]] : [[1, i.t], [0, 1]];
const expA = (i: ExpI): Mat => i.k === 'diag' ? [[i.a * LN2, 0], [0, i.b * LN2]] : i.k === 'rot' ? [[0, -1], [1, 0]] : [[0, 1], [0, 0]];
const EXP_VIEW: Box = [-9.4, -4, 7.4, 4];
const placeFlow = defineProbe<ExpI, V2>({
  id: 'ode.linear-systems/place-flow', concept: 'ode.linear-systems', pattern: 'place-point', prompt: 'Where is x(t) = e^(At) x(0)?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.pick(['diag', 'diag', 'rot', 'shear'] as ExpK[]);
      const a = r.pick([1, -1, 0]), b = r.pick([1, -1]), t = k === 'rot' ? PI / 2 : k === 'shear' ? r.pick([1, 2]) : 1;
      const p: V2 = [r.int(-3, 5), r.int(-3, 3)], i = { k, a, b, t, p }, q = applyM(expM(i), p);
      if (q[0] < -3.8 || q[0] > 6.8 || Math.abs(q[1]) > 3.6 || Math.hypot(q[0] - p[0], q[1] - p[1]) < 1) continue;
      if (k === 'diag' && a === 0 && p[1] === 0) continue;
      return i;
    }
  },
  scene: (i) => scene2(EXP_VIEW,
    ...[-3, -2, -1, 1, 2, 3].map((y) => seg([-4, y], [7, y], 'fixed', 0.7, { opacity: 0.5 })),
    ...[-3, -2, -1, 1, 2, 3, 4, 5, 6].map((x) => seg([x, -3.8], [x, 3.8], 'fixed', 0.7, { opacity: 0.5 })),
    seg([-4, 0], [7, 0], 'fixed', 1.6), seg([0, -3.8], [0, 3.8], 'fixed', 1.6),
    pt(i.p, 'accent', 8, 'x(0)'),
    txt([-8.3, 2.8], 'A =', 20),
    { k: 'matrix', at: [-7.6, 3.3], rows: i.k === 'diag' ? [[lnText(i.a), 0], [0, lnText(i.b)]] : expA(i), cell: 44 },
    ...[-3, -2, -1, 1, 2, 3, 4, 5, 6].map((x) => txt([x, -0.3], String(x), 11, 'fixed')),
    ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.3, y], String(y), 11, 'fixed')),
    txt([-6.6, -1.0], i.k === 'rot' ? 't = π/2' : `t = ${n(i.t)}`, 20)),
  widget: (i) => ({ k: 'point', start: [i.p[0] + 0.5, i.p[1] + 0.5], snap: 0.5 }),
  truth: (i) => applyM(expM(i), i.p),
  tolerance: 0.2,
  reveal: (i) => [...clipPts(flowPath((x) => mulA(expA(i), x), i.p, i.t, 80), EXP_VIEW, 'truth', 2.5), truthPoint(applyM(expM(i), i.p), 'x(t)'),
    truthText([-6.6, -3.4], i.k === 'diag' ? `x₁ ${i.a > 0 ? '×2' : i.a < 0 ? '÷2' : 'stays'}, x₂ ${i.b > 0 ? '×2' : '÷2'}` : i.k === 'rot' ? '¼ turn left' : `x₁ + ${n(i.t)}·x₂`, 15)],
  hints: (i) => {
    const path = flowPath((x) => mulA(expA(i), x), i.p, i.t / 2, 60), half = last(path);
    const Ap = mulA(expA(i), i.p), m = Math.hypot(Ap[0], Ap[1]) || 1;
    return [
      [ring(i.p, 0.5)],
      [nudge(i.p, [i.p[0] + (Ap[0] / m) * 1.3, i.p[1] + (Ap[1] / m) * 1.3]), note([-6.6, -1.9], 'starts along A x', 15)],
      [note([-7.3, -2.6], 'e^(At) =', 15), { k: 'matrix', at: [-5.6, -2.3], rows: expM(i).map((r) => r.map((v) => Number(v.toFixed(2)))), cell: 26, role: 'hint' }],
      [...clipPts(path, EXP_VIEW, 'hint', 2, { dash: true }), mark(half, 'halfway')],
    ];
  },
  misconceptions: [{
    test: (q, i) => { const Ap = mulA(expA(i), i.p); return Math.hypot(q[0] - Ap[0], q[1] - Ap[1]) < 0.3 || Math.hypot(q[0] - i.p[0] - Ap[0], q[1] - i.p[1] - Ap[1]) < 0.3; },
    hint: () => [note([2, 3.5], 'flow with e^(At), not A', 14)],
  }],
});

// Start on an eigenvector: the state slides along its line, x(t) = e^(λt)·x(0).
interface ElI { s: 1 | -1; p: V2; t: number }
/** λ for the direction of x(0): A = s·ln 2·[0 1; 1 0] has λ = s·ln 2 on (1, 1) and −s·ln 2 on (1, −1). */
const elLam = ({ s, p }: ElI) => (p[0] * p[1] > 0 ? s : -s) * LN2;
const elAt = (i: ElI, t: number): V2 => { const g = Math.exp(elLam(i) * t); return [i.p[0] * g, i.p[1] * g]; };
const EL_STARTS: V2[] = [[1, 1], [-1, -1], [0.5, 0.5], [1.5, 1.5], [-1.5, -1.5], [2, -2], [-2, 2], [1, -1], [-1, 1], [3, -3], [-3, 3], [2, 2]];
const eigenLine = defineProbe<ElI, V2>({
  id: 'ode.linear-systems/eigen-line', concept: 'ode.linear-systems', pattern: 'place-point', prompt: 'Where is x(t) = e^(At) x(0)?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: ElI = { s: r.sign() as 1 | -1, p: r.pick(EL_STARTS), t: r.pick([1, 2]) }, q = elAt(i, i.t);
      if (q[0] < -3.8 || q[0] > 6.8 || Math.abs(q[1]) > 3.6) continue;
      return i;
    }
  },
  scene: (i) => scene2(EXP_VIEW,
    ...[-3, -2, -1, 1, 2, 3].map((y) => seg([-4, y], [7, y], 'fixed', 0.7, { opacity: 0.5 })),
    ...[-3, -2, -1, 1, 2, 3, 4, 5, 6].map((x) => seg([x, -3.8], [x, 3.8], 'fixed', 0.7, { opacity: 0.5 })),
    seg([-4, 0], [7, 0], 'fixed', 1.6), seg([0, -3.8], [0, 3.8], 'fixed', 1.6),
    ...[-3, -2, -1, 1, 2, 3, 4, 5, 6].map((x) => txt([x, -0.3], String(x), 11, 'fixed')),
    ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.3, y], String(y), 11, 'fixed')),
    pt(i.p, 'accent', 8, 'x(0)'),
    txt([-8.3, 2.8], 'A =', 20),
    { k: 'matrix', at: [-7.6, 3.3], rows: [[0, lnText(i.s)], [lnText(i.s), 0]], cell: 44 },
    txt([-6.6, -1.0], `t = ${i.t}`, 20)),
  widget: () => ({ k: 'point', start: [5.5, -3], snap: 0.25 }),
  truth: (i) => elAt(i, i.t),
  tolerance: 0.2,
  reveal: (i) => {
    const q = elAt(i, i.t), lam = elLam(i);
    const u = normalize(i.p);
    return [...segIn([-u[0]! * 9, -u[1]! * 9], [u[0]! * 9, u[1]! * 9], [-4, -3.8, 7, 3.8], 'truth', 1.2, { dash: true, opacity: 0.6 }), seg(i.p, q, 'truth', 4), truthPoint(q, 'x(t)'), truthText([-6.6, -1.9], 'e^(λt)·x(0)', 16),
      truthText([-6.6, -2.7], `λ = ${lam > 0 ? '' : '−'}ln 2: ${lam > 0 ? '×' : '÷'}${2 ** i.t}`, 15)];
  },
  hints: (i) => {
    const u = normalize(i.p), L = 9, Ap = mulA([[0, i.s * LN2], [i.s * LN2, 0]], i.p), grow = elLam(i) > 0;
    const far: V2 = [u[0]! * L, u[1]! * L], ln = segIn([-far[0], -far[1]], far, [-4, -3.8, 7, 3.8], 'hint', 2, { dash: true });
    const side: V2 = grow ? [u[0]! * L, u[1]! * L] : [0, 0];
    return [
      [ring(i.p, 0.5), ...ln],
      [arr(i.p, [i.p[0] + Ap[0], i.p[1] + Ap[1]], 'hint', 3, 'A x'), note([-6.6, -1.9], 'A x ∥ x', 15)],
      [...segIn(i.p, side, [-4, -3.8, 7, 3.8], 'hint', 7, { opacity: 0.4 }), note([-6.6, -2.6], 'stays on line', 15)],
      [mark(elAt(i, i.t / 2), `t = ${n(i.t / 2)}`)],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const w = elAt({ ...i, s: (-i.s) as 1 | -1 }, i.t); return Math.hypot(q[0] - w[0], q[1] - w[1]) < 0.3; }, hint: (i) => [note([2, 3.4], elLam(i) > 0 ? 'A x points outward' : 'A x points inward', 14)] },
    { test: (q, i) => Math.abs(q[0] * i.p[1] - q[1] * i.p[0]) > 0.5 * Math.hypot(...i.p), hint: () => [note([2, 3.4], 'it stays on this line', 14)] },
    { test: (q, i) => i.t === 2 && (() => { const w = elAt(i, 1); return Math.hypot(q[0] - w[0], q[1] - w[1]) < 0.3; })(), hint: () => [note([2, 3.4], 'that is only t = 1', 14)] },
  ],
});

// ═════════════════════════ ode.equilibrium ═════════════════════════
type EqK = 'sink' | 'source' | 'spin' | 'saddle' | 'spiral';
const EQF: Record<EqK, (d: V2) => V2> = {
  sink: ([x, y]) => [-x, -y], source: ([x, y]) => [x, y], spin: ([x, y]) => [-y, x], saddle: ([x, y]) => [x, -y], spiral: ([x, y]) => [-x - y, x - y],
};
interface EqI { k: EqK; e: V2; off: V2 }
const EQ_VIEW: Box = [-7, -3.6, 7, 3.6];
const eqField = ({ k, e }: EqI) => (p: V2) => EQF[k]([(p[0] - e[0]) * 0.6, (p[1] - e[1]) * 0.6]);
const findRest = defineProbe<EqI, V2>({
  id: 'ode.equilibrium/find-rest', concept: 'ode.equilibrium', pattern: 'place-point', prompt: 'Where does the field rest?', difficulty: 2,
  generate: (r) => ({ k: r.pick(Object.keys(EQF) as EqK[]), e: [r.pick([-4.5, -3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5, 4.5]), r.pick([-2.5, -1.5, -0.5, 0.5, 1.5, 2.5])], off: [r.sign() * 0.5, r.sign() * 0.5] }),
  scene: (i) => scene2(EQ_VIEW, { k: 'grid', step: 1, role: 'fixed' }, { k: 'field', f: eqField(i), step: 1, role: 'given' }),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ e }) => e,
  tolerance: 0.2,
  reveal: ({ e }) => [truthPoint(e, 'ẋ = 0'), { k: 'circle', c: e, r: 0.3, role: 'truth' }],
  hints: (i) => {
    const { k, e } = i, c: V2 = [e[0] + i.off[0], e[1] + i.off[1]];
    // ẋ = 0 line, then ẏ = 0 line
    const nx: El2 = k === 'spin' ? seg([-7, e[1]], [7, e[1]], 'hint', 2.5, { dash: true }) : k === 'spiral' ? seg([e[0] - 3.6, e[1] + 3.6], [e[0] + 3.6, e[1] - 3.6], 'hint', 2.5, { dash: true }) : seg([e[0], -3.6], [e[0], 3.6], 'hint', 2.5, { dash: true });
    const ny: El2 = k === 'spin' ? seg([e[0], -3.6], [e[0], 3.6], 'hint', 2.5, { dash: true }) : k === 'spiral' ? seg([e[0] - 3.6, e[1] - 3.6], [e[0] + 3.6, e[1] + 3.6], 'hint', 2.5, { dash: true }) : seg([-7, e[1]], [7, e[1]], 'hint', 2.5, { dash: true });
    const lx: V2 = k === 'spin' ? [-6, e[1] + 0.35] : k === 'spiral' ? [e[0] - 2.6, clamp(e[1] + 3.1, -3.3, 3.3)] : [e[0] + 0.6, 3.2];
    const ly: V2 = k === 'spin' ? [e[0] + 0.6, 3.2] : k === 'spiral' ? [e[0] + 2.6, clamp(e[1] + 3.1, -3.3, 3.3)] : [-6, e[1] + 0.35];
    return [
      [ring(c, 1.6)],
      [note([c[0], c[1] + (c[1] > 0 ? -2.0 : 2.0)], 'arrows shrink to 0', 14)],
      [nx, note(lx, 'ẋ = 0', 14)],
      [ny, note(ly, 'ẏ = 0', 14)],
    ];
  },
  misconceptions: [{ test: (q, { e }) => Math.hypot(q[0], q[1]) < 0.3 && Math.hypot(e[0], e[1]) > 0.6, hint: () => [note([0, -3.1], 'rest ≠ origin')] }],
});

// Count resting points of ẋ = f(x) on a graph of f.
interface CntI { roots: number[]; dbl: number; s: 1 | -1 }
const cntF = ({ roots, dbl, s }: CntI) => (x: number) => 2.4 * s * roots.reduce((acc, r, k) => acc * Math.tanh(x - r) ** (k === dbl ? 2 : 1), 1);
const CNT_VIEW: Box = [-6, -3.2, 6, 3.2];
/** Where the 'ẋ = 0 line' note fits: under the axis where the curve is well above it (else above where it is well below). */
function cntNoteAt(i: CntI): V2 {
  const f = cntF(i), span = (X: number) => xsOf(X - 0.8, X + 0.8, 9).map(f);
  for (const X of [3, -3, 1, -1, 5, -5]) {
    if (span(X).every((y) => y > 0.9)) return [X, -0.45];
    if (span(X).every((y) => y < -0.9)) return [X, 0.45];
  }
  return [3.6, -2.85];
}
const countRest = defineProbe<CntI, number>({
  id: 'ode.equilibrium/count-rest', concept: 'ode.equilibrium', pattern: 'count', prompt: 'How many resting points?', difficulty: 2,
  generate: (r) => {
    const k = r.int(1, 4), roots = r.shuffle([-4, -2, 0, 2, 4]).slice(0, k).sort((a, b) => a - b);
    return { roots, dbl: k >= 2 && r() < 0.6 ? r.int(0, k - 1) : -1, s: r.sign() };
  },
  scene: (i) => scene2(CNT_VIEW,
    arr([-5.6, 0], [5.6, 0], 'fixed', 1.6), arr([0, -3], [0, 3], 'fixed', 1.6), txt([5.6, -0.4], 'x', 15, 'fixed'), txt([-0.4, 2.9], 'ẋ', 15, 'fixed'),
    ...plot(cntF(i), -5.5, 5.5, CNT_VIEW, 'given', 3), txt([-3.8, 2.7], 'ẋ = f(x)', 22)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ roots }) => roots.length,
  reveal: ({ roots }) => [...roots.map((r) => truthPoint([r, 0])), truthText([3.6, 2.7], `${roots.length} rest points`, 18)],
  hints: (i) => [
    [seg([-5.6, 0], [5.6, 0], 'hint', 4, { opacity: 0.6 }), note(cntNoteAt(i), 'ẋ = 0 line', 14)],
    [note([3.6, 2.7], 'rest where ẋ = 0', 15)],
    [mark([i.roots[0]!, 0], 'one')],
    i.dbl >= 0 ? [ring([i.roots[i.dbl]!, 0], 0.5), note([i.roots[i.dbl]!, -0.9], 'touching counts', 13)]
      : i.roots.length > 1 ? [mark([i.roots[1]!, 0], 'two')] : [note([0, -2.6], 'count each crossing', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.dbl >= 0 && p === i.roots.length - 1, hint: (i) => [note([i.roots[i.dbl]!, 1.1], 'touching counts too', 14)] },
    { test: (p, i) => p > i.roots.length, hint: () => [note([3.6, 1.9], 'zeros, not bumps', 14)] },
  ],
});

// Start a state exactly on a rest point (or just beside it) and sketch x(t).
// Left: ẋ = f(x) drawn sideways (x up, ẋ to the right, centre X = SH_FX); right: t–x axes, world X = 2t.
interface ShI { roots: number[]; s: 1 | -1; r: number; d: number }
const SH_S = 2, SH_T = 6, SH_FX = -3.6, SH_VIEW: Box = [-6.4, -3.8, 13.4, 4.4];
const shF = ({ roots, s }: ShI) => (x: number) => 1.5 * s * roots.reduce((acc, r) => acc * Math.tanh(x - r), 1);
const shX0 = (i: ShI) => i.roots[i.r]! + i.d;
const shSol = (i: ShI, x0 = shX0(i)) => solve1((_t, x) => shF(i)(x), x0, SH_T);
const shTruth = (i: ShI) => { const f = shSol(i); return xsOf(0, SH_S * SH_T, 31).map((X) => clamp(f(X / SH_S), -3.3, 3.3)); };
const SH_ROOTS = [[0], [-2, 2], [-2, 0, 2], [-1.5, 1.5], [-2, 1], [-1, 2]];
const startHere = defineProbe<ShI, number[]>({
  id: 'ode.equilibrium/start-here', concept: 'ode.equilibrium', pattern: 'sketch-curve', prompt: 'Sketch x(t) from the marked dot.', difficulty: 2,
  generate: (r) => { const roots = r.pick(SH_ROOTS); return { roots, s: r.sign() as 1 | -1, r: r.int(0, roots.length - 1), d: r.pick([0, 0, 0.5, -0.5]) }; },
  scene: (i) => {
    const f = shF(i), x0 = shX0(i), others = [-0.5, 0, 0.5].map((d) => i.roots[i.r]! + d).filter((x) => Math.abs(x - x0) > 0.1);
    return scene2(SH_VIEW,
      arr([SH_FX, -3.5], [SH_FX, 3.7], 'fixed', 1.6), txt([SH_FX - 0.35, 3.6], 'x', 15, 'fixed'),
      txt([SH_FX + 1.5, -3.5], 'ẋ > 0', 12, 'fixed'), txt([SH_FX - 1.5, -3.5], 'ẋ < 0', 12, 'fixed'),
      ...clipPts(xsOf(-3.4, 3.4, 140).map((y): V2 => [SH_FX + 0.9 * f(y), y]), SH_VIEW, 'given', 2.5),
      txt([SH_FX, 4.1], 'ẋ = f(x)', 20),
      ...tAxes(SH_S * SH_T, -3.5, 3.7, 't', 'x', intTicks(SH_T, SH_S)),
      ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.45, y], n(y), 11, 'fixed')),
      ...others.map((x) => pt([0, x], 'fixed', 5)),
      pt([0, x0], 'accent', 9));
  },
  widget: () => ({ k: 'sketch', from: 0, to: SH_S * SH_T, samples: 31, yMin: -3.4, yMax: 3.4 }),
  truth: shTruth,
  judge: (p, i) => { const e = rms(p, shTruth(i)), e0 = Math.abs(p[0]! - shX0(i)); return { ok: e <= 0.45 && e0 <= 0.35, err: Math.max(e, e0) }; },
  reveal: (i) => {
    const x0 = shX0(i);
    return [...[-0.5, 0, 0.5].flatMap((d) => { const g = shSol(i, i.roots[i.r]! + d), w = Math.abs(i.roots[i.r]! + d - x0) < 0.1 ? 3 : 1.5;
      return plot((X) => clamp(g(X / SH_S), -3.6, 3.6), 0, SH_S * SH_T, [0, -3.5, 12.5, 3.5], 'truth', w, w < 2 ? { dash: true } : {}); }),
    truthText([SH_S * SH_T - 1.5, 4.0], i.d === 0 ? 'rests forever' : shF(i)(x0) * i.d < 0 ? 'settles back' : 'runs away', 15)];
  },
  hints: (i) => {
    const f = shF(i), x0 = shX0(i), g = f(x0), path = shSol(i);
    const restLines = i.roots.map((r) => seg([0, r], [SH_S * SH_T, r], 'hint', 2, { dash: true }));
    return [
      [ring([SH_FX + 0.9 * g, x0], 0.45), seg([SH_FX + 0.9 * g, x0], [0, x0], 'hint', 1.5, { dash: true })],
      i.d === 0 ? [note([SH_FX + 1.6, x0 + 0.5], 'ẋ = 0 here', 14)]
        : [nudge([0, x0], [1.2, x0 + Math.sign(g) * 0.9], g > 0 ? 'ẋ > 0: up' : 'ẋ < 0: down')],
      i.d === 0 ? [note([6, 4.0], 'nothing pushes it', 14)] : [...restLines, note([6, 4.0], 'rest lines block', 14)],
      plot((X) => clamp(path(X / SH_S), -3.4, 3.4), 0, SH_S * 1.5, [0, -3.5, 12.5, 3.5], 'hint', 3),
    ];
  },
  misconceptions: [
    { test: (p, i) => i.d === 0 && Math.max(...p) - Math.min(...p) > 0.6, hint: () => [note([6, 3.3], 'ẋ = 0: it never moves', 14)] },
    { test: (p, i) => i.d !== 0 && (last(p) - shX0(i)) * shF(i)(shX0(i)) < 0 && Math.abs(last(p) - shX0(i)) > 0.3, hint: () => [note([6, 3.3], 'sign of f: which way', 14)] },
    { test: (p, i) => i.d !== 0 && i.roots.some((r) => (shX0(i) - r) * (last(p) - r) < 0 && Math.abs(last(p) - r) > 0.3), hint: () => [note([6, 3.3], 'it can’t cross rest', 14)] },
  ],
});

// ═════════════════════════ ode.phase-portraits ═════════════════════════
// Pendulum θ̈ = −sin θ released at rest at θ = −θ₀: sketch ω(θ) on the way right.
interface PendI { th0: number }
const PEND_VIEW: Box = [-7.6, -2.6, 3.6, 2.9];
const omegaOf = (th0: number) => (th: number) => Math.sqrt(Math.max(0, 2 * (Math.cos(th) - Math.cos(th0))));
const pendTruth = ({ th0 }: PendI) => xsOf(-th0, th0, 25).map(omegaOf(th0));
function pendulumPic(th0: number): El2[] {
  const piv: V2 = [-5.6, 2.2], L = 1.6, bob = (t: number): V2 => [piv[0] + L * Math.sin(t), piv[1] - L * Math.cos(t)];
  return [
    seg([piv[0] - 0.6, piv[1]], [piv[0] + 0.6, piv[1]], 'fixed', 3),
    seg(piv, [piv[0], piv[1] - L - 0.3], 'fixed', 1, { dash: true }),
    { k: 'arc', c: piv, r: L, a0: -PI / 2 - th0, a1: -PI / 2 + th0, role: 'fixed', dash: true },
    seg(piv, bob(-th0), 'given', 2.5), { k: 'circle', c: bob(-th0), r: 0.18, role: 'given', fill: true },
    arr([bob(-th0)[0] + 0.1, bob(-th0)[1] - 0.35], [bob(-th0 + 0.5)[0] + 0.1, bob(-th0 + 0.5)[1] - 0.35], 'accent', 2),
    txt([-5.6, -0.1], 'from rest', 14),
  ];
}
const pendArc = defineProbe<PendI, number[]>({
  id: 'ode.phase-portraits/pendulum-arc', concept: 'ode.phase-portraits', pattern: 'sketch-curve', prompt: 'Sketch ω against θ as it swings right.', difficulty: 3,
  generate: (r) => ({ th0: r.pick([0.8, 1.2, 1.6, 2.0]) }),
  scene: ({ th0 }) => scene2(PEND_VIEW, ...pendulumPic(th0),
    arr([-3, 0], [3.2, 0], 'fixed', 1.6), arr([0, -2.3], [0, 2.5], 'fixed', 1.6), txt([3.25, -0.35], 'θ', 16, 'fixed'), txt([-0.35, 2.5], 'ω', 16, 'fixed'),
    pt([-th0, 0], 'accent', 7, `−${n(th0)}`), seg([th0, -0.12], [th0, 0.12], 'fixed', 2), txt([th0, -0.4], n(th0), 13, 'fixed')),
  widget: ({ th0 }) => ({ k: 'sketch', from: -th0, to: th0, samples: 25, yMin: -2.2, yMax: 2.2 }),
  truth: pendTruth,
  judge: sketchJudge(pendTruth, 0.3),
  reveal: ({ th0 }) => [...plot(omegaOf(th0), -th0, th0, PEND_VIEW, 'truth', 3), ...plot((t) => -omegaOf(th0)(t), -th0, th0, PEND_VIEW, 'truth', 1.5, { dash: true })],
  hints: ({ th0 }) => {
    const w = omegaOf(th0)(0);
    return [
      [ring([-th0, 0], 0.35), ring([th0, 0], 0.35), note([0, -1.6], 'ω = 0 at both ends', 14)],
      [nudge([0, 0.1], [0, 1.0], 'fastest at bottom')],
      [seg([0, w * 0.75], [0, w * 1.25], 'hint', 7, { opacity: 0.6 })],
      [mark([-th0 / 2, omegaOf(th0)(th0 / 2)]), mark([th0 / 2, omegaOf(th0)(th0 / 2)])],
    ];
  },
  misconceptions: [
    { test: (p) => p.reduce((s, x) => s + x, 0) < 0, hint: () => [note([0, -2.1], 'moving right: ω > 0', 14)] },
    { test: (p, { th0 }) => rms(p, xsOf(-th0, th0, 25).map((t) => omegaOf(th0)(0) * (1 - Math.abs(t) / th0))) < 0.15, hint: () => [note([0, -2.1], 'rounded, no tent', 14)] },
  ],
});

// In the pendulum's phase plane, where is the state when it next stops (ω = 0)?
interface StopI { th0: number; w0: number }
const STOP_VIEW: Box = [-4.8, -2.7, 4.8, 2.7];
const pendF = ([t, w]: V2): V2 => [w, -Math.sin(t)];
/** Next stop: the energy curve ½ω² − cos θ = const meets ω = 0 on the side the state is moving to. */
const stopTh = ({ th0, w0 }: StopI) => (w0 === 0 ? -th0 : Math.sign(w0) * Math.acos(Math.cos(th0) - (w0 * w0) / 2));
/** The flow from the start up to the next stop (first change of sign of ω after it starts moving). */
function stopPath(i: StopI): V2[] {
  const path = flowPath(pendF, [i.th0, i.w0], 12, 1200), s0 = Math.sign(path[1]![1]);
  const k = path.findIndex((p, j) => j > 1 && Math.sign(p[1]) !== s0);
  return path.slice(0, k < 0 ? path.length : k + 1);
}
const nextStop = defineProbe<StopI, V2>({
  id: 'ode.phase-portraits/next-stop', concept: 'ode.phase-portraits', pattern: 'place-point', prompt: 'Where is the state when it next stops?', difficulty: 3,
  generate: (r) => r() < 0.25 ? { th0: r.sign() * r.pick([1, 1.5, 2, 2.5]), w0: 0 } : { th0: r.pick([0, 0.5, -0.5, 1, -1]), w0: r.sign() * r.pick([0.8, 1.2]) },
  scene: ({ th0, w0 }) => scene2(STOP_VIEW,
    { k: 'field', f: pendF, step: 0.5, role: 'fixed' },
    arr([-4.6, 0], [4.6, 0], 'fixed', 1.6), arr([0, -2.6], [0, 2.6], 'fixed', 1.6), txt([4.6, -0.3], 'θ', 16, 'fixed'), txt([-0.3, 2.5], 'ω', 16, 'fixed'),
    ...[-3, -2, -1, 1, 2, 3].flatMap((x): El2[] => [seg([x, -0.08], [x, 0.08], 'fixed', 1.5), txt([x, -0.3], String(x), 11, 'fixed')]),
    ...[-2, -1, 1, 2].flatMap((y): El2[] => [seg([-0.08, y], [0.08, y], 'fixed', 1.5), txt([-0.3, y], String(y), 11, 'fixed')]),
    pt([th0, w0], 'accent', 8, 'start'), txt([-3.2, 2.3], 'θ̇ = ω, ω̇ = −sin θ', 15)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: (i) => [stopTh(i), 0],
  tolerance: 0.2,
  reveal: (i) => [...clipPts(flowPath(pendF, [i.th0, i.w0], 30, 900), STOP_VIEW, 'truth', 2), truthPoint([stopTh(i), 0], 'stops')],
  hints: (i) => {
    const { th0, w0 } = i, d = pendF([th0, w0]), m = Math.hypot(d[0], d[1]) || 1, path = stopPath(i);
    return [
      [ring([th0, w0], 0.4), note([th0, w0 + (w0 < 0 ? -0.6 : 0.6)], `ω = ${n(w0)}`, 14)],
      [nudge([th0, w0], [th0 + (d[0] / m) * 0.9, w0 + (d[1] / m) * 0.9], w0 === 0 ? 'falls back' : 'follow arrows')],
      [poly(path.slice(0, Math.max(2, Math.round(path.length * 0.3))), 'hint', 2.5, { dash: true })],
      [poly(path.slice(0, Math.max(2, Math.round(path.length * 0.85))), 'hint', 2.5)],
    ];
  },
  misconceptions: [
    { test: (q) => Math.abs(q[1]) > 0.5, hint: () => [note([0, -2.3], 'stopped means ω = 0', 14)] },
    { test: (q, i) => Math.hypot(q[0] + stopTh(i), q[1]) < 0.2 && Math.abs(stopTh(i)) > 0.3, hint: (i) => [note([0, -2.3], i.w0 === 0 ? 'it swings across' : 'it goes the way ω says', 14)] },
    { test: (q, i) => i.w0 !== 0 && Math.hypot(q[0] - i.th0, q[1]) < 0.2, hint: () => [note([0, -2.3], 'ω ≠ 0: it moves', 14)] },
  ],
});

// ═════════════════════════ ode.second-order ═════════════════════════
// A mass on a spring, released at rest: which loop does (x, v) trace?
type LoopK = 'right' | 'ccw' | 'swap' | 'spiral';
interface SpringI { k: number; x0: number; order: LoopK[] }
const LOOP_MINI: Box = [-4.6, -4.4, 4.6, 4.4];
function loopEls(kind: LoopK, k: number, x0: number): El2[] {
  const w = Math.sqrt(k), a = kind === 'swap' ? w * x0 : x0, b = kind === 'swap' ? x0 : w * x0;
  const decay = kind === 'spiral' ? 0.12 : 0, dir = kind === 'ccw' ? -1 : 1;
  const N = 160, T = kind === 'spiral' ? 6 * PI : 2 * PI;
  const pts = Array.from({ length: N + 1 }, (_, j): V2 => { const s = (T * j) / N, e = Math.exp(-decay * s); return [a * e * Math.cos(s), -dir * b * e * Math.sin(s)]; });
  // a direction arrow at the top of the loop: clockwise ⇒ moving right where v > 0
  const top: V2 = [0, b * (kind === 'spiral' ? Math.exp(-decay * 1.5 * PI) : 1)];
  const goRight = dir === 1;
  return [seg([-4.4, 0], [4.4, 0], 'fixed', 1), seg([0, -4.2], [0, 4.2], 'fixed', 1), txt([4.2, -0.5], 'x', 13, 'fixed'), txt([0.4, 4.0], 'v', 13, 'fixed'),
    poly(pts, 'given', 2.5), arr([top[0] - (goRight ? 0.5 : -0.5), top[1]], [top[0] + (goRight ? 0.5 : -0.5), top[1]], 'given', 2.5)];
}
const springLoop = defineProbe<SpringI, number>({
  id: 'ode.second-order/spring-loop', concept: 'ode.second-order', pattern: 'pick-picture', prompt: 'Which loop does (x, v) trace?', difficulty: 3,
  generate: (r) => ({ k: r.pick([4, 0.25]), x0: r.pick([1, 1.5, 2]), order: r.shuffle(['right', 'ccw', 'swap', 'spiral'] as LoopK[]) }),
  scene: ({ k, x0 }) => {
    const zig = Array.from({ length: 13 }, (_, j): V2 => [-6 + ((x0 + 5.4) * j) / 12, j === 0 || j === 12 ? 0 : (j % 2 ? 0.35 : -0.35)]);
    return scene2([-7, -2.6, 7, 3.4],
      seg([-6, -1], [-6, 1], 'fixed', 5), poly(zig.map((p) => [p[0], p[1]] as V2), 'given', 2),
      { k: 'polyline', pts: [[x0 - 0.6, -0.6], [x0 + 0.6, -0.6], [x0 + 0.6, 0.6], [x0 - 0.6, 0.6]], closed: true, fill: true, role: 'accent', width: 2 },
      seg([-6.5, -0.65], [6.5, -0.65], 'fixed', 2),
      seg([0, -1.0], [0, -0.7], 'fixed', 2), txt([0, -1.3], 'x = 0', 13, 'fixed'), txt([x0, -1.3], `x = ${n(x0)}`, 13, 'accent'),
      txt([-3, 2.6], 'ẍ = −k x', 26), txt([2.6, 2.6], `k = ${n(k)}`, 22), txt([x0, 1.05], 'v = 0', 14, 'accent'));
  },
  widget: ({ k, x0, order }) => ({ k: 'choice', options: order.map((o) => scene2(LOOP_MINI, ...loopEls(o, k, x0))) }),
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ k, x0 }) => [truthText([0, -2.2], `widest ${n(x0)}, tallest ${n(Math.sqrt(k) * x0)}`, 18)],
  hints: ({ k, x0 }) => [
    [ring([x0, 0], 0.95)],
    [nudge([x0 - 0.7, 0.2], [x0 - 2.2, 0.2], 'pulled back'), note([-3, 1.7], 'ẋ = v, v̇ = −k x', 15)],
    [note([2.6, 1.7], `|x| ≤ ${n(x0)}`, 15)],
    [note([0, -2.2], `top speed √k·${n(x0)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'ccw', hint: () => [note([4.6, 1.0], 'v > 0 ⇒ x grows', 14)] },
    { test: (p, i) => i.order[p] === 'spiral', hint: () => [note([4.6, 1.0], 'no friction: closes', 14)] },
    { test: (p, i) => i.order[p] === 'swap', hint: (i) => [note([4.6, 1.0], `widest at x = ${n(i.x0)}`, 14)] },
  ],
});

// Draw the phase arrow (ẋ, v̇) = (v, ẍ) at a state.
const SO_RULES: { t: string; k: number; c: number }[] = [
  { t: 'ẍ = −x', k: 1, c: 0 }, { t: 'ẍ = −2x', k: 2, c: 0 }, { t: 'ẍ = −x − ẋ', k: 1, c: 1 }, { t: 'ẍ = −2x − ẋ', k: 2, c: 1 }, { t: 'ẍ = −x − 2ẋ', k: 1, c: 2 },
];
interface PaI { r: number; s: V2 }
const paVec = ({ r, s }: PaI): V2 => { const R = SO_RULES[r]!; return [s[1], -R.k * s[0] - R.c * s[1]]; };
const PA_VIEW: Box = [-7, -4.5, 7, 4.5];
const phaseArrow = defineProbe<PaI, V2>({
  id: 'ode.second-order/phase-arrow', concept: 'ode.second-order', pattern: 'place-vector', prompt: 'Draw the state’s arrow (ẋ, v̇).', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { r: r.int(0, SO_RULES.length - 1), s: [r.int(-2, 2), r.int(-2, 2)] as V2 }, d = paVec(i);
      if (Math.hypot(d[0], d[1]) < 1 || Math.abs(d[0]) > 3 || Math.abs(d[1]) > 3.4) continue;
      if (Math.abs(i.s[1] + d[1]) > 4 || Math.abs(i.s[0] + d[0]) > 6) continue;
      return i;
    }
  },
  scene: (i) => scene2(PA_VIEW, { k: 'grid', step: 1, role: 'fixed' },
    txt([6.6, -0.35], 'x', 15, 'fixed'), txt([-0.35, 4.2], 'v', 15, 'fixed'),
    pt(i.s, 'accent', 8, `(${n(i.s[0])}, ${n(i.s[1])})`), txt([-4.6, 4.0], SO_RULES[i.r]!.t, 24)),
  widget: (i) => ({ k: 'vector', from: i.s, start: [i.s[0] + 1, i.s[1] + 1], snap: 0.5 }),
  truth: (i) => { const d = paVec(i); return [i.s[0] + d[0], i.s[1] + d[1]]; },
  reveal: (i) => { const d = paVec(i); return [truthArrow(i.s, [i.s[0] + d[0], i.s[1] + d[1]], `(${n(d[0])}, ${n(d[1])})`)]; },
  hints: (i) => {
    const d = paVec(i), R = SO_RULES[i.r]!;
    return [
      [ring(i.s, 0.5), note([-4.6, 3.2], `x = ${n(i.s[0])}, v = ${n(i.s[1])}`, 15)],
      [note([-4.6, 2.4], 'ẋ = v, v̇ = ẍ', 15)],
      d[0] !== 0 ? [arr(i.s, [i.s[0] + d[0], i.s[1]], 'hint', 2.5), note([i.s[0] + d[0] / 2, i.s[1] - 0.45], `ẋ = ${n(d[0])}`, 13)] : [note([i.s[0], i.s[1] - 0.6], 'ẋ = 0', 13)],
      [note([-4.6, 1.6], `v̇ = −${R.k === 1 ? '' : R.k}(${n(i.s[0])})${R.c ? ` − ${R.c === 1 ? '' : R.c}(${n(i.s[1])})` : ''}`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const d = paVec(i); return d[0] !== d[1] && Math.hypot(q[0] - i.s[0] - d[1], q[1] - i.s[1] - d[0]) < 0.2; }, hint: () => [note([-4.6, 0.8], 'across = ẋ = v', 14)] },
    { test: (q, i) => Math.hypot(q[0] - 2 * i.s[0], q[1] - 2 * i.s[1]) < 0.2 && Math.hypot(...i.s) > 0, hint: () => [note([-4.6, 0.8], 'arrow = change', 14)] },
  ],
});

// ═════════════════════════ ode.oscillation ═════════════════════════
interface PerI { T0: number; f: number }
const PER_COMBOS: [number, number][] = [[2, 4], [3, 4], [4, 4], [6, 4], [2, 0.25], [3, 0.25], [4, 0.25], [6, 0.25], [3, 9], [6, 9], [2, 1 / 9], [4, 1 / 9]];
const fText = (f: number) => (f === 4 ? '4k' : f === 9 ? '9k' : f === 0.25 ? 'k/4' : 'k/9');
const newPeriod = defineProbe<PerI, number>({
  id: 'ode.oscillation/new-period', concept: 'ode.oscillation', pattern: 'place-point', prompt: 'Mark one full period after the change.', difficulty: 3,
  generate: (r) => { const [T0, f] = r.pick(PER_COMBOS); return { T0, f }; },
  scene: ({ T0, f }) => scene2([-0.9, -2.5, 12.9, 3.5],
    { k: 'numberline', from: 0, to: 12, step: 0.5, role: 'fixed' },
    { k: 'curve', f: (t) => 1.5 * Math.cos((2 * PI * t) / T0), from: 0, to: 12, role: 'fixed', width: 2 },
    { k: 'interval', a: 0, b: T0, y: 1.95, role: 'given' }, txt([T0 / 2, 2.4], `T = ${n(T0)}`, 15),
    txt([9.3, 3.0], `ẍ = −k x,  k → ${fText(f)}`, 22), txt([12.5, -0.6], 't', 15, 'fixed')),
  widget: ({ T0 }) => ({ k: 'value', min: 0, max: 12, step: 0.5, start: T0, display: 'numberline' }),
  truth: ({ T0, f }) => T0 / Math.sqrt(f),
  reveal: ({ T0, f }) => { const T = T0 / Math.sqrt(f); return [{ k: 'curve', f: (t) => 1.5 * Math.cos((2 * PI * t) / T), from: 0, to: 12, role: 'truth', width: 2.5 }, truthPoint([T, 0], `T = ${n(T)}`)]; },
  hints: ({ T0, f }) => {
    const T = T0 / Math.sqrt(f);
    return [
      [ring([T0, 0], 0.5)],
      [nudge([T0, -1.1], [T0 + (f > 1 ? -1.6 : 1.6), -1.1], f > 1 ? 'stiffer → faster' : 'softer → slower')],
      [bracket(Math.min(T0, clamp(T0 / f, 0, 12)), Math.max(T0, clamp(T0 / f, 0, 12)), -1.75)],
      [note([T / 2 + 0.2, -2.25], `speed × √${f >= 1 ? n(f) : `(1/${n(1 / f)})`}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { T0, f }) => Math.abs(p - T0 / f) < 0.3 || Math.abs(p - T0 * f) < 0.3, hint: () => [note([9.3, 2.2], 'period ∝ 1/√k', 15)] },
    { test: (p, { T0, f }) => Math.abs(p - T0 * Math.sqrt(f)) < 0.3, hint: () => [note([9.3, 2.2], 'stiffer is faster', 15)] },
  ],
});

// Sketch x(t) for ẍ = −k x from a start: world X = 2t.
interface WaveI { k: number; x0: number; v0: number }
const W_S = 2, W_T = 2 * PI, W_VIEW: Box = [-1.6, -4.2, 14.2, 4.4];
const wavePiTicks = [1, 2, 3, 4].map((j) => ({ at: (j * PI * W_S) / 2, label: ['π/2', 'π', '3π/2', '2π'][j - 1]! }));
const waveX = ({ k, x0, v0 }: WaveI) => (t: number) => x0 * Math.cos(Math.sqrt(k) * t) + (v0 / Math.sqrt(k)) * Math.sin(Math.sqrt(k) * t);
const waveTruth = (i: WaveI) => xsOf(0, W_S * W_T, 41).map((X) => waveX(i)(X / W_S));
const sketchWave = defineProbe<WaveI, number[]>({
  id: 'ode.oscillation/sketch-wave', concept: 'ode.oscillation', pattern: 'sketch-curve', prompt: 'Sketch x(t) for the spring.', difficulty: 3,
  generate: (r) => {
    const k = r.pick([1, 4]), amp = r.sign() * r.pick([2, 3]);
    return r() < 0.5 ? { k, x0: amp, v0: 0 } : { k, x0: 0, v0: amp * Math.sqrt(k) };
  },
  scene: (i) => scene2(W_VIEW, ...tAxes(W_S * W_T, -3.9, 3.9, 't', 'x', wavePiTicks),
    ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.45, y], n(y), 11, 'fixed')),
    pt([0, i.x0], 'accent', 7), txt([7.6, 4.05], `ẍ = −${i.k === 1 ? '' : i.k}x`, 22), txt([11.9, 4.05], `x(0) = ${n(i.x0)}, ẋ(0) = ${n(i.v0)}`, 15)),
  widget: () => ({ k: 'sketch', from: 0, to: W_S * W_T, samples: 41, yMin: -3.8, yMax: 3.8 }),
  truth: waveTruth,
  judge: sketchJudge(waveTruth, 0.6),
  reveal: (i) => plot((X) => waveX(i)(X / W_S), 0, W_S * W_T, W_VIEW, 'truth', 3),
  hints: (i) => {
    const amp = Math.hypot(i.x0, i.v0 / Math.sqrt(i.k)), tq = PI / (2 * Math.sqrt(i.k));
    const first = waveX(i)(tq / 2);
    return [
      [ring([0, i.x0], 0.5)],
      [nudge([0, i.x0], [1.3, i.v0 !== 0 ? i.x0 + Math.sign(i.v0) * 1.2 : i.x0 - Math.sign(i.x0) * 0.6], i.v0 !== 0 ? (i.v0 > 0 ? 'rises first' : 'falls first') : 'flat, then back')],
      [seg([0, amp], [W_S * W_T, amp], 'hint', 1.5, { dash: true }), seg([0, -amp], [W_S * W_T, -amp], 'hint', 1.5, { dash: true }), note([W_S * W_T - 1, amp + 0.35], `±${n(amp)}`, 13)],
      [mark([W_S * tq, waveX(i)(tq)], 'quarter swing'), mark([W_S * tq / 2, first])],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.k !== 1 && rms(p, xsOf(0, W_S * W_T, 41).map((X) => waveX({ k: 1, x0: i.x0, v0: i.v0 / Math.sqrt(i.k) })(X / W_S))) < 0.8, hint: () => [note([7.6, 3.5], '√k sets speed', 14)] },
    { test: (p, i) => rms(p, waveTruth(i).map((y) => -y)) < 0.8, hint: () => [note([7.6, 3.5], 'check first direction', 14)] },
  ],
});

// ═════════════════════════ ode.damping ═════════════════════════
interface DampI { c: number; x0: number }
const dampSol = ({ c, x0 }: DampI) => { const path = flowPath(([x, v]) => [v, -4 * x - c * v], [x0, 0], W_T, 600); return (t: number) => { const u = clamp((t / W_T) * 600, 0, 600), j = Math.min(Math.floor(u), 599), f = u - j; return path[j]![0] * (1 - f) + path[j + 1]![0] * f; }; };
const dampTruth = (i: DampI) => { const s = dampSol(i); return xsOf(0, W_S * W_T, 41).map((X) => s(X / W_S)); };
const sketchDamp = defineProbe<DampI, number[]>({
  id: 'ode.damping/sketch-decay', concept: 'ode.damping', pattern: 'sketch-curve', prompt: 'Add friction. Sketch the new x(t).', difficulty: 3,
  generate: (r) => ({ c: r.pick([0.4, 0.6, 0.8]), x0: r.pick([2, 3, -3, -2.5]) }),
  scene: (i) => scene2(W_VIEW, ...tAxes(W_S * W_T, -3.9, 3.9, 't', 'x', wavePiTicks),
    ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.45, y], n(y), 11, 'fixed')),
    { k: 'curve', f: (X) => i.x0 * Math.cos(X), from: 0, to: W_S * W_T, role: 'fixed', width: 1.5, dash: true }, txt([W_S * W_T + 0.6, i.x0 + 0.3], 'c = 0', 13, 'fixed'),
    pt([0, i.x0], 'accent', 7), txt([10.2, 3.9], 'ẍ = −4x − c ẋ', 22), txt([10.2, 3.1], `now c = ${n(i.c)}`, 16, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: W_S * W_T, samples: 41, yMin: -3.8, yMax: 3.8 }),
  truth: dampTruth,
  judge: sketchJudge(dampTruth, 0.5),
  reveal: (i) => {
    const s = dampSol(i), env = (X: number) => Math.abs(i.x0) * Math.exp((-i.c * X) / (2 * W_S));
    return [...plot((X) => s(X / W_S), 0, W_S * W_T, W_VIEW, 'truth', 3),
      ...plot(env, 0, W_S * W_T, W_VIEW, 'truth', 1.5, { dash: true }), ...plot((X) => -env(X), 0, W_S * W_T, W_VIEW, 'truth', 1.5, { dash: true }),
      truthText([W_S * W_T - 0.8, env(W_S * W_T) + 0.45], `e^(−${n(i.c)}t/2)`, 13)];
  },
  hints: (i) => {
    const s = dampSol(i), env = (X: number) => Math.abs(i.x0) * Math.exp((-i.c * X) / (2 * W_S)), wd = Math.sqrt(4 - (i.c * i.c) / 4), tr = PI / wd;
    return [
      [ring([0, i.x0], 0.5)],
      [note([10.2, 2.3], 'swings shrink', 15)],
      [...plot(env, 0, W_S * W_T, W_VIEW, 'hint', 1.8, { dash: true }), ...plot((X) => -env(X), 0, W_S * W_T, W_VIEW, 'hint', 1.8, { dash: true })],
      [mark([W_S * tr, s(tr)], 'first swing back')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, W_S * W_T, 41).map((X) => i.x0 * Math.cos(X))) < 0.5, hint: () => [note([10.2, 1.5], 'friction drains it', 14)] },
    { test: (p, i) => p.every((y) => Math.sign(y) === Math.sign(i.x0) || Math.abs(y) < 0.3), hint: () => [note([10.2, 1.5], 'it still swings', 14)] },
  ],
});

// Four damping levels: which x(t) belongs to the given c? The spring k varies, so the same c can mean
// light or heavy friction: compare c with the no-swing value c* = 2√k.
const DAMP_LV = [0, 0.25, 1, 2.5];          // c as a multiple of c*
interface DcI { k: number; lv: number; order: number[] }
const dcStar = (k: number) => 2 * Math.sqrt(k);
const dcC = (k: number, lv: number) => DAMP_LV[lv]! * dcStar(k);
const dampCurve = (k: number, c: number) => { const path = flowPath(([x, v]) => [v, -k * x - c * v], [2, 0], 8, 400); return (t: number) => path[clamp(Math.round((t / 8) * 400), 0, 400)]![0]; };
const DC_MINI: Box = [-0.6, -2.6, 8.6, 2.6];
const kEq = (k: number) => `ẍ = −${k === 1 ? '' : k}x − c ẋ`;
const pickDamp = defineProbe<DcI, number>({
  id: 'ode.damping/pick-curve', concept: 'ode.damping', pattern: 'pick-picture', prompt: 'Which x(t) has this much friction?', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 4, 9]), lv: r.int(0, 3), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ k, lv }) => { const c = dcC(k, lv); return scene2([-1.2, -2.2, 16.2, 3.2],
    { k: 'numberline', from: 0, to: 15, step: 1, role: 'fixed' },
    pt([c, 0], 'accent', 9), txt([c, 0.6], `c = ${n(c)}`, 20, 'accent'),
    txt([7.5, 2.5], kEq(k), 26), txt([7.5, 1.6], 'x(0) = 2, at rest', 15)); },
  widget: ({ k, order }) => ({ k: 'choice', options: order.map((j) => scene2(DC_MINI, ...tAxes(8, -2.4, 2.4, 't', 'x'), ...plot(dampCurve(k, dcC(k, j)), 0, 8, DC_MINI, 'given', 2.5))) }),
  truth: ({ lv, order }) => order.indexOf(lv),
  reveal: ({ k, lv }) => [truthText([7.5, -1.6], lv === 0 ? 'swings forever' : lv === 1 ? 'shrinking swings' : lv === 2 ? 'fastest, no swing' : 'slow creep back', 20),
    truthText([dcStar(k), -0.95], `c* = ${n(dcStar(k))}`, 15)],
  hints: ({ k, lv }) => { const c = dcC(k, lv), cs = dcStar(k); return [
    [ring([c, 0], 0.5)],
    [note([7.5, -1.0], 'more c, fewer swings', 15)],
    [mark([cs, 0]), note([cs, 1.25], '2√k: no swing', 13)],
    [note([7.5, -1.6], lv === 0 ? 'no friction' : c > cs ? 'past 2√k: slower' : c === cs ? 'just enough' : 'below 2√k: swings', 15)],
  ]; },
  misconceptions: [
    { test: (p, i) => (i.lv === 3 && i.order[p] === 2) || (i.lv === 2 && i.order[p] === 3), hint: () => [note([13, 1.6], 'too much c: slow', 14)] },
    { test: (p, i) => i.lv >= 2 && i.order[p]! < 2, hint: () => [note([13, 1.6], 'c ≥ 2√k: no swing', 14)] },
    { test: (p, i) => i.lv === 1 && i.order[p]! >= 2, hint: () => [note([13, 1.6], 'c < 2√k: it swings', 14)] },
    { test: (p, i) => i.lv === 0 && i.order[p] !== 0, hint: () => [note([13, 1.6], 'c = 0: no loss', 14)] },
  ],
});

// ═════════════════════════ ode.existence ═════════════════════════
type PairK = 'real' | 'cross' | 'merge' | 'split';
const EX_FIELDS: { t: string; F: (p: V2) => V2; T: number; A: V2; B: V2 }[] = [
  { t: 'spiral', F: ([x, y]) => [-0.3 * x - y, x - 0.3 * y], T: 3.2, A: [2.4, 0.4], B: [2.4, -0.6] },
  { t: 'saddle', F: ([x, y]) => [x, -y], T: 1.6, A: [0.3, 2.6], B: [-0.3, 2.6] },
  { t: 'shear', F: ([, y]) => [1, -0.3 * y], T: 4.4, A: [-2.4, 2.2], B: [-2.4, -1.4] },
  { t: 'swirl', F: ([x, y]) => [-y, x], T: 2.4, A: [2.2, 0], B: [1.2, 0] },
];
interface PairI { f: number; order: PairK[] }
const MINI3: Box = [-3, -3, 3, 3];
function pairPaths(f: number, kind: PairK): V2[][] {
  const E = EX_FIELDS[f]!, N = 120, A = flowPath(E.F, E.A, E.T, N), B = flowPath(E.F, E.B, E.T, N);
  const mix = (w: (s: number) => number) => A.map((a, k): V2 => { const b = B[k]!, s = w(k / N); return [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s]; });
  if (kind === 'real') return [A, B];
  if (kind === 'cross') return [A, mix((s) => 1 - 2 * s)];
  if (kind === 'merge') return [A, mix((s) => Math.max(0, 1 - 2 * s))];
  return [A, mix((s) => Math.min(1, 2 * s))];
}
const pathEls = (ps: V2[][], role: Role): El2[] => ps.flatMap((p) => [...clipPts(p, MINI3, role, 2.5), pt(p[0]!, role, 5), arr(p[p.length - 3]!, p[p.length - 1]!, role, 2.5)]);
const pairPick = defineProbe<PairI, number>({
  id: 'ode.existence/pick-pair', concept: 'ode.existence', pattern: 'pick-picture', prompt: 'Which pair of paths can this field make?', difficulty: 3,
  generate: (r) => ({ f: r.int(0, EX_FIELDS.length - 1), order: r.shuffle(['real', 'cross', 'merge', 'split'] as PairK[]) }),
  scene: ({ f }) => scene2([-6.5, -3.2, 6.5, 3.2],
    { k: 'field', f: EX_FIELDS[f]!.F, step: 0.75, role: 'fixed' },
    pt(EX_FIELDS[f]!.A, 'accent', 7, 'A'), pt(EX_FIELDS[f]!.B, 'accent', 7, 'B')),
  widget: ({ f, order }) => ({ k: 'choice', options: order.map((o) => scene2(MINI3, { k: 'field', f: EX_FIELDS[f]!.F, step: 1, role: 'fixed', opacity: 0.45 }, ...pathEls(pairPaths(f, o), 'given'))) }),
  truth: ({ order }) => order.indexOf('real'),
  reveal: ({ f }) => pathEls(pairPaths(f, 'real'), 'truth'),
  hints: ({ f }) => {
    const E = EX_FIELDS[f]!, cr = pairPaths(f, 'cross'), A = cr[0]!, B = cr[1]!, k = 60, q = A[k]!;
    const tA = unitV([A[k + 1]![0] - A[k - 1]![0], A[k + 1]![1] - A[k - 1]![1]]), tB = unitV([B[k + 1]![0] - B[k - 1]![0], B[k + 1]![1] - B[k - 1]![1]]);
    return [
      [ring(q, 0.6), arr(q, [q[0] + tA[0] * 0.9, q[1] + tA[1] * 0.9], 'hint', 3)],
      [arr(q, [q[0] + tB[0] * 0.9, q[1] + tB[1] * 0.9], 'hint', 2), note([-4.6, 2.7], 'one arrow each', 15), note([-4.6, 1.9], 'only one fits', 15)],
      clipPts(flowPath(E.F, E.B, E.T, 120), MINI3, 'hint', 2.5, { dash: true }),
      clipPts(flowPath(E.F, E.A, E.T, 120), MINI3, 'hint', 2.5),
    ];
  },
  misconceptions: [
    { test: (p, i) => i.order[p] === 'cross', hint: (i) => [ring(pairPaths(i.f, 'cross')[0]![60]!, 0.4), note([4.4, -2.7], 'crossing: two arrows?', 14)] },
    { test: (p, i) => i.order[p] === 'merge', hint: (i) => [ring(pairPaths(i.f, 'merge')[0]![60]!, 0.4), note([4.4, -2.7], 'run it backward', 14)] },
    { test: (p, i) => i.order[p] === 'split', hint: (i) => [ring(pairPaths(i.f, 'split')[0]![0]!, 0.4), note([4.4, -2.7], 'one future only', 14)] },
  ],
});

// Rest lines are solutions too: sketch x(t) without crossing them.
interface BarI { a: number; b: number; s: 1 | -1; x0: number }
const BAR_S = 2, BAR_T = 6, BAR_VIEW: Box = [-1.6, -3.9, 14.2, 3.9];
const barG = ({ a, b, s }: BarI) => (_t: number, x: number) => 0.7 * s * (x - a) * (b - x);
const barSol = (i: BarI) => solve1(barG(i), i.x0, BAR_T);
const barTruth = (i: BarI) => { const f = barSol(i); return xsOf(0, BAR_S * BAR_T, 31).map((X) => f(X / BAR_S)); };
const barrier = defineProbe<BarI, number[]>({
  id: 'ode.existence/barrier', concept: 'ode.existence', pattern: 'sketch-curve', prompt: 'Sketch x(t). Rest lines are paths too.', difficulty: 3,
  generate: (r) => {
    const a = r.pick([-2, -1]), b = r.pick([1, 2]), s = r.sign();
    const opts = s > 0 ? [a + 0.5, (a + b) / 2, b + 1, b + 1.5] : [a - 1, a - 1.5, (a + b) / 2, b - 0.5];
    return { a, b, s, x0: r.pick(opts.filter((x) => Math.abs(x) <= 3.4)) };
  },
  scene: (i) => scene2(BAR_VIEW, ...tAxes(BAR_S * BAR_T, -3.6, 3.6, 't', 'x', intTicks(BAR_T, BAR_S)),
    ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.45, y], n(y), 11, 'fixed')),
    seg([0, i.a], [BAR_S * BAR_T, i.a], 'given', 2.5), seg([0, i.b], [BAR_S * BAR_T, i.b], 'given', 2.5),
    txt([BAR_S * BAR_T + 0.9, i.a], 'rest', 13), txt([BAR_S * BAR_T + 0.9, i.b], 'rest', 13),
    pt([0, i.x0], 'accent', 8), txt([6, 3.5], `ẋ = ${i.s > 0 ? '' : '−'}0.7(x ${sgnS(-i.a)})(${n(i.b)} − x)`, 18)),
  widget: () => ({ k: 'sketch', from: 0, to: BAR_S * BAR_T, samples: 31, yMin: -3.6, yMax: 3.6 }),
  truth: barTruth,
  judge: sketchJudge(barTruth, 0.5),
  reveal: (i) => { const f = barSol(i); return plot((X) => f(X / BAR_S), 0, BAR_S * BAR_T, BAR_VIEW, 'truth', 3); },
  hints: (i) => {
    const g = barG(i)(0, i.x0), target = g > 0 ? Math.min(...[i.a, i.b].filter((y) => y > i.x0)) : Math.max(...[i.a, i.b].filter((y) => y < i.x0));
    const lo = Math.min(i.x0, target), hi = Math.max(i.x0, target), f = barSol(i);
    return [
      [seg([0, target], [BAR_S * BAR_T, target], 'hint', 5, { opacity: 0.5 })],
      [nudge([0, i.x0], [1.5, i.x0 + Math.sign(g) * 0.9], g > 0 ? 'ẋ > 0' : 'ẋ < 0')],
      [poly([[0, lo], [BAR_S * BAR_T, lo], [BAR_S * BAR_T, hi], [0, hi]], 'hint', 1, { closed: true, fill: true, opacity: 0.3 }), note([9, (lo + hi) / 2], 'stays in here', 14)],
      plot((X) => f(X / BAR_S), 0, BAR_S * 1, BAR_VIEW, 'hint', 3),
    ];
  },
  misconceptions: [{
    test: (p, i) => { const g = barG(i)(0, i.x0), target = g > 0 ? Math.min(...[i.a, i.b].filter((y) => y > i.x0)) : Math.max(...[i.a, i.b].filter((y) => y < i.x0)); return g > 0 ? Math.max(...p) > target + 0.4 : Math.min(...p) < target - 0.4; },
    hint: () => [note([6, -3.3], 'paths never cross', 15)],
  }],
});

// ═════════════════════════ ode.time-varying ═════════════════════════
type TgtK = 'step' | 'ramp' | 'wave';
interface ChI { tg: TgtK; k: number }
const CH_S = 2, CH_T = 6, CH_VIEW: Box = [-1.6, -3.9, 14.2, 3.9];
const target = (tg: TgtK) => (t: number) => tg === 'step' ? (t < 2 ? -1 : 2.5) : tg === 'ramp' ? -2 + 0.8 * t : 2.4 * Math.sin(0.9 * t);
const chSol = ({ tg, k }: ChI) => solve1((t, x) => k * (target(tg)(t) - x), tg === 'wave' ? -2 : tg === 'step' ? -1 : 1, CH_T, 1200);
const chTruth = (i: ChI) => { const f = chSol(i); return xsOf(0, CH_S * CH_T, 31).map((X) => f(X / CH_S)); };
const chaser = defineProbe<ChI, number[]>({
  id: 'ode.time-varying/chaser', concept: 'ode.time-varying', pattern: 'sketch-curve', prompt: 'The target moves. Sketch the chaser x(t).', difficulty: 3,
  generate: (r) => ({ tg: r.pick(['step', 'ramp', 'wave'] as TgtK[]), k: r.pick([1, 2]) }),
  scene: (i) => scene2(CH_VIEW, ...tAxes(CH_S * CH_T, -3.6, 3.6, 't', 'x', intTicks(CH_T, CH_S)),
    ...[-3, -2, -1, 1, 2, 3].map((y) => txt([-0.45, y], n(y), 11, 'fixed')),
    ...plot((X) => target(i.tg)(X / CH_S), 0, CH_S * CH_T, CH_VIEW, 'accent', 2, { dash: true }, 300), txt([CH_S * CH_T + 0.7, target(i.tg)(CH_T) + 0.4], 'r(t)', 14, 'accent'),
    pt([0, chSol(i)(0)], 'given', 8, 'chaser'), txt([5, 3.5], `ẋ = ${i.k === 1 ? '' : i.k}(r(t) − x)`, 20)),
  widget: () => ({ k: 'sketch', from: 0, to: CH_S * CH_T, samples: 31, yMin: -3.6, yMax: 3.6 }),
  truth: chTruth,
  judge: sketchJudge(chTruth, 0.45),
  reveal: (i) => { const f = chSol(i); return plot((X) => f(X / CH_S), 0, CH_S * CH_T, CH_VIEW, 'truth', 3); },
  hints: (i) => {
    const f = chSol(i), x0 = f(0), r0 = target(i.tg)(0);
    return [
      [ring([0, x0], 0.5), seg([0.15, x0], [0.15, r0], 'hint', 2.5)],
      [nudge([0, x0], [1.4, x0 + Math.sign(r0 - x0 || 1) * 0.9], 'toward target')],
      [note([9, -3.0], i.k === 1 ? 'lags behind' : 'lags less', 15)],
      plot((X) => f(X / CH_S), 0, CH_S * 1.5, CH_VIEW, 'hint', 3),
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, CH_S * CH_T, 31).map((X) => target(i.tg)(X / CH_S))) < 0.45, hint: () => [note([5, 2.7], 'it can’t jump', 15)] },
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.5, hint: () => [note([5, 2.7], 'it follows r(t)', 15)] },
  ],
});

// Start the same state later: the rule's clock matters.
type LaterK = 'right' | 'shifted' | 'early' | 'never';
interface LtI { x0: number; U: number; tau: number; s: number; order: LaterK[] }
const ltU = (i: LtI) => (t: number) => (t >= i.tau ? i.U : 0);
const ltPath = (i: LtI, kind: LaterK, t0: number): V2[] => {
  const u = ltU(i), T = 8 - t0;
  // 'shifted' is the t = 0 path slid right (as if the rule had no clock); the others follow a rule from t0.
  const rule = kind === 'early' ? () => i.U : kind === 'never' ? () => 0 : kind === 'shifted' ? (t: number) => u(t - t0) : u;
  const f = solve1((t, x) => rule(t0 + t) - x, i.x0, T, 400);
  return Array.from({ length: 81 }, (_, k): V2 => { const t = t0 + (T * k) / 80; return [t, f(t - t0)]; });
};
const LT_MINI: Box = [-0.6, -0.8, 8.6, 4.8];
const laterStart = defineProbe<LtI, number>({
  id: 'ode.time-varying/later-start', concept: 'ode.time-varying', pattern: 'pick-picture', prompt: 'Same start, but later. Which path?', difficulty: 3,
  generate: (r) => ({ x0: r.pick([1.5, 2]), U: r.pick([3.5, 4]), tau: r.pick([3, 4]), s: r.pick([1, 2]), order: r.shuffle(['right', 'shifted', 'early', 'never'] as LaterK[]) }),
  scene: (i) => scene2([-1, -1.3, 13, 5.2],
    ...tAxes(8, -0.2, 4.8, 't', 'x', intTicks(8, 1)),
    { k: 'polyline', pts: [[i.tau, -1.05], [8, -1.05], [8, -0.75], [i.tau, -0.75]], closed: true, fill: true, role: 'accent', width: 1 }, txt([i.tau - 0.9, -0.9], 'heat on', 13, 'accent'),
    poly(ltPath(i, 'right', 0), 'given', 2.5), pt([0, i.x0], 'given', 6),
    pt([i.s, i.x0], 'accent', 8, 'new start'), seg([i.s, 0], [i.s, i.x0], 'accent', 1.2, { dash: true }),
    txt([10.8, 4.4], 'ẋ = u(t) − x', 20), txt([10.8, 3.6], `u = ${i.U} from t = ${i.tau}`, 15)),
  widget: (i) => ({ k: 'choice', options: i.order.map((o) => scene2(LT_MINI, ...tAxes(8, -0.2, 4.6, 't', 'x'),
    { k: 'polyline', pts: [[i.tau, -0.6], [8, -0.6], [8, -0.35], [i.tau, -0.35]], closed: true, fill: true, role: 'accent', width: 1 },
    poly(ltPath(i, 'right', 0), 'fixed', 1.5, { dash: true }), ...clipPts(ltPath(i, o, i.s), LT_MINI, 'given', 2.5), pt([i.s, i.x0], 'given', 5))) }),
  truth: ({ order }) => order.indexOf('right'),
  reveal: (i) => [poly(ltPath(i, 'right', i.s), 'truth', 3)],
  hints: (i) => [
    [ring([i.tau, -0.9], 0.4), note([i.tau + 1.6, 0.4], 'rule changes here', 13)],
    [note([10.8, 2.7], 'one shared clock', 14)],
    [seg([i.tau, -0.2], [i.tau, 4.8], 'hint', 2, { dash: true }), note([10.8, 1.9], `turns at t = ${i.tau}`, 14)],
    [poly(ltPath(i, 'right', i.s).filter((p) => p[0] <= i.tau + 0.05), 'hint', 3)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'shifted', hint: () => [note([10.8, 1.1], 'rule follows clock', 14)] },
    { test: (p, i) => i.order[p] === 'early', hint: (i) => [note([10.8, 1.1], `heat waits for t = ${i.tau}`, 14)] },
    { test: (p, i) => i.order[p] === 'never', hint: () => [note([10.8, 1.1], 'heat comes on', 14)] },
  ],
});

// ═════════════════════════ ode.eigenvalue-decay ═════════════════════════
interface EdI { sg: number; w: number }
const ED_S = 2, ED_T = 6, ED_VIEW: Box = [-10.4, -4.4, 13.6, 4.4], ED_C: V2 = [-7.2, 0], ED_K = 1.3;
const edX = ({ sg, w }: EdI) => (t: number) => 2 * Math.exp(sg * t) * Math.cos(w * t);
const edTruth = (i: EdI) => xsOf(0, ED_S * ED_T, 41).map((X) => edX(i)(X / ED_S));
const cPlane = (): El2[] => [
  arr([ED_C[0] - 2.8, 0], [ED_C[0] + 1.8, 0], 'fixed', 1.4), arr([ED_C[0], -3.4], [ED_C[0], 3.4], 'fixed', 1.4),
  txt([ED_C[0] + 1.9, -0.4], 'Re', 13, 'fixed'), txt([ED_C[0] + 0.5, 3.4], 'Im', 13, 'fixed'),
  ...[-2, -1, 1].map((v) => txt([ED_C[0] + v * ED_K, -0.4], n(v), 11, 'fixed')),
];
const eigDecaySketch = defineProbe<EdI, number[]>({
  id: 'ode.eigenvalue-decay/sketch-x1', concept: 'ode.eigenvalue-decay', pattern: 'sketch-curve', prompt: 'Sketch x₁(t) from these eigenvalues.', difficulty: 4,
  generate: (r) => ({ sg: r.pick([-0.6, -0.3, 0, 0.1]), w: r.pick([1, 2]) }),
  scene: (i) => scene2(ED_VIEW, ...cPlane(),
    pt([ED_C[0] + i.sg * ED_K, i.w * ED_K], 'accent', 7, `${n(i.sg)} + ${i.w}i`), pt([ED_C[0] + i.sg * ED_K, -i.w * ED_K], 'accent', 7),
    ...tAxes(ED_S * ED_T, -4, 4, 't', 'x₁', intTicks(ED_T, ED_S)),
    ...[-2, 2].map((y) => txt([-0.45, y], n(y), 11, 'fixed')),
    pt([0, 2], 'accent', 7), txt([9, 3.9], 'A = [σ −ω; ω σ]', 16), txt([9, 3.2], 'x(0) = (2, 0)', 15)),
  widget: () => ({ k: 'sketch', from: 0, to: ED_S * ED_T, samples: 41, yMin: -4, yMax: 4 }),
  truth: edTruth,
  judge: sketchJudge(edTruth, 0.55),
  reveal: (i) => plot((X) => edX(i)(X / ED_S), 0, ED_S * ED_T, ED_VIEW, 'truth', 3),
  hints: (i) => {
    const env = (X: number) => 2 * Math.exp((i.sg * X) / ED_S);
    return [
      [ring([ED_C[0] + i.sg * ED_K, 0], 0.5), note([ED_C[0] - 1.4, -1.4], `Re = ${n(i.sg)}`, 14)],
      [note([9, 2.4], i.sg < 0 ? 'Re < 0: shrinks' : i.sg > 0 ? 'Re > 0: grows' : 'Re = 0: steady', 15)],
      [...plot(env, 0, ED_S * ED_T, ED_VIEW, 'hint', 1.8, { dash: true }), ...plot((X) => -env(X), 0, ED_S * ED_T, ED_VIEW, 'hint', 1.8, { dash: true })],
      [mark([(ED_S * PI) / (2 * i.w), 0], 'first zero'), note([9, 1.6], `Im = ${i.w}: speed`, 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p.every((y, k) => k === 0 || y <= p[k - 1]! + 0.05), hint: () => [note([9, 0.8], 'Im ≠ 0 ⇒ swings', 14)] },
    { test: (p, i) => i.sg < 0 && rms(p, xsOf(0, ED_S * ED_T, 41).map((X) => 2 * Math.cos((i.w * X) / ED_S))) < 0.55, hint: () => [note([9, 0.8], 'Re < 0 ⇒ shrinks', 14)] },
  ],
});

// Mark the real parts that give decay.
interface RgI { L: number }
const decayRegion = defineProbe<RgI, [number, number]>({
  id: 'ode.eigenvalue-decay/mark-region', concept: 'ode.eigenvalue-decay', pattern: 'mark-interval', prompt: 'Mark the real parts that make x decay.', difficulty: 2,
  generate: (r) => ({ L: r.pick([3, 4, 5]) }),
  scene: ({ L }) => scene2([-L - 0.9, -3, L + 0.9, 3.2],
    { k: 'numberline', from: -L, to: L, step: 1, role: 'fixed' },
    arr([0, -2.6], [0, 2.8], 'fixed', 1.5), txt([0.45, 2.75], 'Im', 14, 'fixed'), txt([L + 0.5, 0.35], 'Re', 14, 'fixed'),
    txt([-L / 2, 2.6], 'ẋ = A x, λ ∈ ℂ', 18)),
  widget: ({ L }) => ({ k: 'interval', min: -L, max: L, step: 0.5 }),
  truth: ({ L }) => [-L, 0],
  judge: ([lo, hi], { L }) => { const e = Math.max(Math.abs(lo + L), hi > 0 ? hi : hi < -0.5 ? -0.5 - hi : 0); return { ok: e <= 0.25, err: e }; },
  reveal: ({ L }) => [{ k: 'interval', a: -L, b: 0, y: 0, role: 'truth', openB: true }, truthText([-L / 2, 0.8], 'Re λ < 0', 18)],
  hints: ({ L }) => {
    const mini = (c: V2, f: (s: number) => number): El2 => ({ k: 'param', f: (s) => [c[0] + s * 1.2, c[1] + f(s)], from: 0, to: 1, role: 'hint', width: 2 });
    return [
      [seg([0, -2.6], [0, 2.6], 'hint', 4, { opacity: 0.5 }), note([1.4, -2.2], 'Re λ = 0', 14)],
      [mark([-1, 0], 'λ = −1'), mini([-1.6, 0.4], (s) => 0.8 * Math.exp(-3 * s)), note([-L + 0.8, -1.5], 'e^(λt)', 14)],
      [mark([1, 0], 'λ = 1'), mini([1.2, 0.35], (s) => 0.2 * Math.exp(1.6 * s))],
      [mark([0, 1.5], '±1.5i'), mini([-1.5, 2.1], (s) => 0.2 * Math.sin(12 * s))],
    ];
  },
  misconceptions: [
    { test: ([lo, hi]) => Math.abs(lo + 1) <= 0.5 && Math.abs(hi - 1) <= 0.5, hint: ({ L }) => [note([L / 2, -2.4], 'sign, not size', 15)] },
    { test: ([lo, hi], { L }) => Math.abs(lo) <= 0.5 && Math.abs(hi - L) <= 0.5, hint: ({ L }) => [note([L / 2, -2.4], 'e^(+t) grows', 15)] },
  ],
});

// Move one eigenvalue so the response settles twice as slowly.
interface SlI { s1: number; s2: number; w1: number; w2: number }
const slowTwice = defineProbe<SlI, number>({
  id: 'ode.eigenvalue-decay/slow-twice', concept: 'ode.eigenvalue-decay', pattern: 'place-point', prompt: 'Drag one eigenvalue: settle twice as slowly.', difficulty: 3,
  generate: (r) => { const s1 = r.pick([-2, -3, -4]), s2 = s1 - r.pick([2, 3]); return { s1, s2: Math.max(s2, -7), w1: r.pick([0, 0, 1.5]), w2: r.pick([0, 2]) }; },
  scene: (i) => scene2([-8.6, -3.2, 1.6, 3.2],
    { k: 'numberline', from: -8, to: 1, step: 1, role: 'fixed' },
    arr([0, -2.8], [0, 2.9], 'fixed', 1.5), txt([0.5, 2.8], 'Im', 14, 'fixed'), txt([1.3, 0.35], 'Re', 14, 'fixed'),
    ...[1, -1].flatMap((sg): El2[] => [pt([i.s1, sg * i.w1], 'given', 8), pt([i.s2, sg * i.w2], 'given', 8)]),
    txt([-4, 2.7], 'eigenvalues of A', 16)),
  widget: (i) => ({ k: 'value', min: -8, max: 1, step: 0.5, start: i.s1, display: 'numberline' }),
  truth: (i) => i.s1 / 2,
  reveal: (i) => [...[1, -1].map((sg) => truthPoint([i.s1 / 2, sg * i.w1])), truthText([i.s1 / 2, -1.3], `Re = ${n(i.s1 / 2)}`, 16)],
  hints: (i) => [
    [ring([i.s1, 0], 0.55), note([i.s1, 1.0 + i.w1], 'slowest one', 14)],
    [nudge([i.s1, -2.2], [i.s1 + 1.4, -2.2], 'slower = nearer 0')],
    [bracket(i.s1, 0, -1.7)],
    [note([-4, 2.0], 'settle time ∝ 1/|Re|', 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - 2 * i.s1) < 0.3, hint: () => [note([-4, -2.7], 'left = faster', 14)] },
    { test: (p, i) => Math.abs(p - i.s2 / 2) < 0.3 && i.s2 / 2 < i.s1, hint: () => [note([-4, -2.7], 'slowest sets pace', 14)] },
  ],
});

// ═════════════════════════ ode.lipschitz ═════════════════════════
type ConeK = 'sinIn' | 'lineIn' | 'waveIn' | 'sqrt' | 'steep' | 'square' | 'cubic';
const CONE_F: Record<ConeK, (L: number) => (x: number) => number> = {
  sinIn: (L) => (x) => 0.8 * L * Math.sin(x), lineIn: (L) => (x) => -0.5 * L * x, waveIn: (L) => (x) => 0.5 * L * x + 0.3 * L * Math.sin(x),   // slope ≤ 0.8 L everywhere
  sqrt: (L) => (x) => Math.sign(x) * Math.sqrt(Math.abs(x)) * Math.max(1.2, L), steep: (L) => (x) => 1.7 * L * x,
  square: (L) => (x) => 0.7 * L * x * x, cubic: (L) => (x) => -0.3 * L * x ** 3,
};
const CONE_IN: ConeK[] = ['sinIn', 'lineIn', 'waveIn'], CONE_OUT: ConeK[] = ['sqrt', 'steep', 'square', 'cubic'];
/** The double cone |y| ≤ L|x| around the origin, cut to a square of half-size R. */
const conePts = (L: number, R: number, side: 1 | -1): V2[] => L <= 1
  ? [[0, 0], [side * R, R * L], [side * R, -R * L]]
  : [[0, 0], [(side * R) / L, R], [side * R, R], [side * R, -R], [(side * R) / L, -R]];
const coneEls = (L: number, R: number, c: V2 = [0, 0]): El2[] => ([1, -1] as const).map((sd) => poly(conePts(L, R, sd).map((p) => P2(p[0] + c[0], p[1] + c[1])), 'fixed', 1, { closed: true, fill: true, opacity: 0.5 }));
interface ConeI { L: number; good: ConeK; opts: ConeK[] }
const CONE_MINI: Box = [-2.6, -2.6, 2.6, 2.6];
const coneStay = defineProbe<ConeI, number>({
  id: 'ode.lipschitz/cone', concept: 'ode.lipschitz', pattern: 'pick-picture', prompt: 'Which graph stays inside the cone?', difficulty: 3,
  generate: (r) => { const good = r.pick(CONE_IN); return { L: r.pick([1, 1.5]), good, opts: r.shuffle([good, ...r.shuffle([...CONE_OUT]).slice(0, 3)]) }; },
  scene: ({ L }) => scene2([-6.5, -3, 6.5, 3],
    ...coneEls(L, 2.8), seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1),
    seg([0, 0], [2.8 / Math.max(L, 1), 2.8 * Math.min(L, 1)], 'given', 2), pt([0, 0], 'accent', 7),
    txt([-4.6, 2.2], `slope ±${n(L)}`, 20), txt([4.6, 2.2], '|f(x) − f(0)| ≤ L|x|', 17)),
  widget: ({ L, opts }) => ({ k: 'choice', options: opts.map((o) => scene2(CONE_MINI, ...coneEls(L, 2.6), seg([-2.6, 0], [2.6, 0], 'fixed', 1), ...plot(CONE_F[o](L), -2.6, 2.6, CONE_MINI, 'given', 2.5))) }),
  truth: ({ good, opts }) => opts.indexOf(good),
  // a second cone with its apex on the graph at x = 1.5: the bound holds from every point
  reveal: ({ L, good }) => {
    const f = CONE_F[good](L), c: V2 = [1.5, f(1.5)];
    return [...plot(f, -2.8, 2.8, [-2.8, -3, 2.8, 3], 'truth', 3),
      ...([1, -1] as const).map((sd) => poly(conePts(L, 1.1, sd).map((p) => P2(p[0] + c[0], p[1] + c[1])), 'truth', 1, { closed: true, fill: true, opacity: 0.25 })),
      pt(c, 'truth', 5), truthText([4.6, -2.2], 'never leaves', 18)];
  },
  hints: ({ L }) => [
    [ring([0, 0], 0.6), note([1.6, -0.6], 'look near 0', 14)],
    [note([4.6, 1.4], `steeper than ${n(L)} leaves`, 14)],
    [ring([2.4, 0], 0.5), ring([-2.4, 0], 0.5), note([4.6, 0.6], 'check the ends', 14)],
    [seg([0, 0], [1, L], 'hint', 3), note([1.6, L + 0.3], `rise ${n(L)} per 1`, 13)],
  ],
  misconceptions: [
    { test: (p, i) => i.opts[p] === 'sqrt', hint: () => [note([-4.6, -2.2], '√ starts vertical', 15)] },
    { test: (p, i) => i.opts[p] === 'square' || i.opts[p] === 'cubic', hint: () => [note([-4.6, -2.2], 'escapes far out', 15)] },
    { test: (p, i) => i.opts[p] === 'steep', hint: () => [note([-4.6, -2.2], 'steeper than L', 15)] },
  ],
});

// ẋ = √|x| from 0: a solution may rest, then leave. Sketch the one that leaves at τ.
interface LateI { tau: number }
const LT_S = 2, LT_T = 6, LATE_VIEW: Box = [-1.4, -1.1, 14.4, 5.6];
const lateX = (tau: number) => (t: number) => (t <= tau ? 0 : ((t - tau) / 2) ** 2);
const lateTruth = ({ tau }: LateI) => xsOf(0, LT_S * LT_T, 37).map((X) => Math.min(5, lateX(tau)(X / LT_S)));
const lateLeave = defineProbe<LateI, number[]>({
  id: 'ode.lipschitz/late-leave', concept: 'ode.lipschitz', pattern: 'sketch-curve', prompt: 'Sketch the solution that waits, then leaves.', difficulty: 4,
  generate: (r) => ({ tau: r.pick([1, 2, 3, 1.5, 2.5]) }),
  scene: ({ tau }) => scene2(LATE_VIEW, ...tAxes(LT_S * LT_T, -0.6, 5.3, 't', 'x', intTicks(LT_T, LT_S)),
    ...[1, 2, 3, 4, 5].map((y) => txt([-0.45, y], String(y), 11, 'fixed')),
    ...plot((X) => lateX(0)(X / LT_S), 0, LT_S * LT_T, [0, -1, 14, 5.2], 'fixed', 2), txt([4.6, 4.6], 'leaves at once', 13, 'fixed'),
    pt([0, 0], 'accent', 7), seg([LT_S * tau, -0.25], [LT_S * tau, 0.25], 'accent', 3), txt([LT_S * tau, 0.65], `leaves at t = ${n(tau)}`, 14, 'accent'),
    txt([11, 5.0], 'ẋ = √|x|, x(0) = 0', 18)),
  widget: () => ({ k: 'sketch', from: 0, to: LT_S * LT_T, samples: 37, yMin: -0.5, yMax: 5 }),
  truth: lateTruth,
  judge: sketchJudge(lateTruth, 0.4),
  reveal: ({ tau }) => [seg([0, 0], [LT_S * tau, 0], 'truth', 4), ...plot((X) => lateX(tau)(X / LT_S), LT_S * tau, LT_S * LT_T, [0, -1, 14, 5.2], 'truth', 3)],
  hints: ({ tau }) => [
    [seg([0, 0], [LT_S * tau, 0], 'hint', 6, { opacity: 0.6 }), note([LT_S * tau / 2, -0.55], 'ẋ = 0 at 0', 13)],
    [note([11, 4.2], 'resting is allowed', 15)],
    [mark([LT_S * tau, 0])],
    plot((X) => lateX(tau)(X / LT_S), LT_S * tau, LT_S * (tau + 1.5), [0, -1, 14, 5.2], 'hint', 3),
  ],
  misconceptions: [
    { test: (p) => rms(p, lateTruth({ tau: 0 })) < 0.5, hint: () => [note([11, 3.4], 'wait first', 15)] },
    { test: (p) => Math.max(...p) < 0.5, hint: () => [note([11, 3.4], 'then it leaves', 15)] },
  ],
});

// Which right-hand side is NOT Lipschitz near 0?
const LIP_OK: { t: string; f: (x: number) => number }[] = [
  { t: 'x²', f: (x) => x * x }, { t: '|x|', f: (x) => Math.abs(x) }, { t: 'sin x', f: Math.sin }, { t: '−x/2', f: (x) => -x / 2 }, { t: 'x³/3', f: (x) => x ** 3 / 3 },
];
const LIP_BAD: { t: string; f: (x: number) => number }[] = [
  { t: '√|x|', f: (x) => Math.sqrt(Math.abs(x)) }, { t: '∛x', f: Math.cbrt }, { t: '−√|x|', f: (x) => -Math.sqrt(Math.abs(x)) },
];
interface NlI { ok: number[]; bad: number; order: number[] }
const NL_MINI: Box = [-2.2, -2.2, 2.2, 2.2];
const nlOpt = (i: NlI, k: number) => (k < 3 ? LIP_OK[i.ok[k]!]! : LIP_BAD[i.bad]!);
const notLip = defineProbe<NlI, number>({
  id: 'ode.lipschitz/not-lipschitz', concept: 'ode.lipschitz', pattern: 'pick-picture', prompt: 'Which one is NOT Lipschitz near 0?', difficulty: 3,
  generate: (r) => ({ ok: r.shuffle([0, 1, 2, 3, 4]).slice(0, 3), bad: r.int(0, LIP_BAD.length - 1), order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-6.5, -3, 6.5, 3],
    ...coneEls(1.5, 2.6), seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1), pt([0, 0], 'accent', 7),
    txt([-4.6, 2.2], 'bounded slope', 18), txt([4.6, 2.2], '|f(x) − f(y)| ≤ L|x − y|', 16)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => { const o = nlOpt(i, k); return scene2(NL_MINI, seg([-2.2, 0], [2.2, 0], 'fixed', 1), seg([0, -2.2], [0, 2.2], 'fixed', 1), ...plot(o.f, -2, 2, NL_MINI, 'given', 2.5, {}, 400), txt([-1.3, 1.8], o.t, 18)); }) }),
  truth: ({ order }) => order.indexOf(3),
  reveal: (i) => [truthText([4.6, -2.2], `${LIP_BAD[i.bad]!.t}: vertical at 0`, 17)],
  hints: () => [
    [ring([0, 0], 0.6), note([-4.6, 1.4], 'zoom in at 0', 15)],
    [note([4.6, 1.4], 'finite slope needed', 14)],
    [note([4.6, 0.6], 'a corner is fine', 14)],
    [seg([0, -2.8], [0, 2.8], 'hint', 3, { dash: true }), note([-1.3, -2.5], 'vertical start?', 14)],
  ],
  misconceptions: [
    { test: (p, i) => nlOpt(i, i.order[p]!).t === '|x|', hint: () => [note([-4.6, -2.2], 'a kink is fine', 15)] },
    { test: (p, i) => i.order[p]! < 3 && nlOpt(i, i.order[p]!).t !== '|x|', hint: () => [note([-4.6, -2.2], 'finite slope there', 15)] },
  ],
});

// ═════════════════════════ ode.decay-comparison ═════════════════════════
interface EnvI { c: number; v0: number }
const ENV_S = 2.4, ENV_T = 5, ENV_VIEW: Box = [-1.4, -0.9, 14.2, 4.9];
const envTruth = ({ c, v0 }: EnvI) => xsOf(0, ENV_S * ENV_T, 31).map((X) => v0 * Math.exp((-c * X) / ENV_S));
const envelope = defineProbe<EnvI, number[]>({
  id: 'ode.decay-comparison/envelope', concept: 'ode.decay-comparison', pattern: 'sketch-curve', prompt: 'Sketch the highest curve v(t) can follow.', difficulty: 3,
  generate: (r) => ({ c: r.pick([0.5, 1, 0.75]), v0: r.pick([2, 3, 4]) }),
  scene: ({ c, v0 }) => scene2(ENV_VIEW, ...tAxes(ENV_S * ENV_T, -0.3, 4.6, 't', 'v', intTicks(ENV_T, ENV_S)),
    ...[1, 2, 3, 4].map((y) => txt([-0.45, y], String(y), 11, 'fixed')),
    ...plot((X) => v0 * Math.exp((-1.8 * c * X) / ENV_S) * (1 + 0.15 * Math.sin(X)), 0, ENV_S * ENV_T, ENV_VIEW, 'fixed', 2), txt([3.4, 0.9], 'one allowed v', 13, 'fixed'),
    pt([0, v0], 'accent', 7), txt([10, 4.3], c === 1 ? 'v̇ ≤ −v' : `v̇ ≤ −${n(c)} v`, 24), txt([10, 3.5], `v(0) = ${v0}`, 16)),
  widget: () => ({ k: 'sketch', from: 0, to: ENV_S * ENV_T, samples: 31, yMin: -0.3, yMax: 4.5 }),
  truth: envTruth,
  judge: sketchJudge(envTruth, 0.3),
  reveal: ({ c, v0 }) => [...plot((X) => v0 * Math.exp((-c * X) / ENV_S), 0, ENV_S * ENV_T, ENV_VIEW, 'truth', 3), truthText([10, 2.6], `${v0}·e^(−${n(c)}t)`, 18)],
  hints: ({ c, v0 }) => {
    const th = Math.log(2) / c;
    return [
      [ring([0, v0], 0.5)],
      [nudge([0, v0], [1.2, v0 - (c * v0 * 1.2) / ENV_S]), note([10, 2.6], 'falls at least…', 14)],
      [seg([0, v0], [ENV_S * 0.8, v0 * (1 - c * 0.8)], 'hint', 2.5, { dash: true }), note([10, 1.9], `start slope −${n(c * v0)}`, 14)],
      [mark([ENV_S * th, v0 / 2], 'half'), mark([2 * ENV_S * th, v0 / 4], 'quarter')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, ENV_S * ENV_T, 31).map((X) => Math.max(-0.3, i.v0 * (1 - (i.c * X) / ENV_S)))) < 0.35, hint: () => [note([10, 1.0], 'rate ∝ v', 14)] },
    { test: (p, i) => rms(p, xsOf(0, ENV_S * ENV_T, 31).map((X) => i.v0 * Math.exp((-1.8 * i.c * X) / ENV_S) * (1 + 0.15 * Math.sin(X)))) < 0.3, hint: () => [note([10, 1.0], 'the highest one', 14)] },
  ],
});

// V ≈ ‖x‖² decays at rate c: set the rate of ‖x‖.
interface RtI { c: number }
const RT_S = 5, RT_VIEW: Box = [-1.4, -0.9, 13.6, 4.9];
const rootRate = defineProbe<RtI, number>({
  id: 'ode.decay-comparison/root-rate', concept: 'ode.decay-comparison', pattern: 'set-value', prompt: 'At what rate does ‖x‖ decay?', difficulty: 3,
  generate: (r) => ({ c: r.pick([2, 3, 4, 6, 8, 1]) }),
  scene: ({ c }) => scene2(RT_VIEW, ...tAxes(2 * RT_S, -0.3, 4.6, 't', '', intTicks(2, RT_S)),
    ...[1, 2, 3, 4].map((y) => txt([-0.45, y], String(y), 11, 'fixed')),
    ...plot((X) => 4 * Math.exp((-c * X) / RT_S), 0, 2 * RT_S, RT_VIEW, 'given', 3), txt([1.4, 3.9], 'V(t)', 15),
    txt([9.5, 4.3], 'V = ‖x‖²', 22), txt([9.5, 3.4], `V = 4·e^(−${c}t)`, 18)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ c }) => c / 2,
  reveal: ({ c }) => [...plot((X) => 2 * Math.exp((-c * X) / (2 * RT_S)), 0, 2 * RT_S, RT_VIEW, 'truth', 3), truthText([9.5, 2.4], `‖x‖ = 2·e^(−${n(c / 2)}t)`, 18)],
  hints: ({ c }) => {
    const tq = Math.log(4) / c;
    return [
      [ring([0, 4], 0.4), note([1.4, 4.4], '‖x‖(0) = 2', 14), note([9.5, 2.6], '‖x‖ = √V', 15)],
      [note([9.5, 1.9], '√ slows the decay', 14)],
      [note([9.5, 1.2], `less than ${c}`, 14)],
      [mark([RT_S * tq, 1], 'V ÷ 4'), seg([RT_S * tq, 0], [RT_S * tq, 4], 'hint', 1.5, { dash: true }), note([RT_S * tq + 1.4, 2.0], '‖x‖ ÷ 2', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { c }) => Math.abs(p - c) < 0.25, hint: () => [note([4.8, 4.3], '√ halves the rate', 14)] },
    { test: (p, { c }) => Math.abs(p - 2 * c) < 0.25, hint: () => [note([4.8, 4.3], 'slower, not faster', 14)] },
    { test: (p, { c }) => c !== 4 && Math.abs(p - Math.sqrt(c)) < 0.25, hint: () => [note([4.8, 4.3], 'rate halves, no √', 14)] },
  ],
});

// Which curve breaks v̇ ≤ −v?
type BrK = 'e1' | 'e15' | 'e2' | 'mix' | 'bump' | 'slow' | 'plateau';
const BR_F: Record<BrK, (t: number) => number> = {
  e1: (t) => 3 * Math.exp(-t), e15: (t) => 3 * Math.exp(-1.5 * t), e2: (t) => 3 * Math.exp(-2 * t),
  mix: (t) => 3 * Math.exp(-t) * (1 - 0.5 * (1 - Math.exp(-t))),
  bump: (t) => 3 * Math.exp(-1.5 * t) + 0.9 * Math.exp(-(((t - 1.6) / 0.3) ** 2)),
  slow: (t) => 3 * Math.exp(-0.45 * t), plateau: (t) => 3 * Math.exp(-2 * Math.min(t, 0.8)),
};
interface BrI { good: BrK[]; bad: BrK; order: number[] }
const BR_MINI: Box = [-0.6, -0.5, 8.6, 3.5];
const brOpt = (i: BrI, k: number): BrK => (k < 3 ? i.good[k]! : i.bad);
const breaksRule = defineProbe<BrI, number>({
  id: 'ode.decay-comparison/breaks-rule', concept: 'ode.decay-comparison', pattern: 'pick-picture', prompt: 'Which curve breaks v̇ ≤ −v?', difficulty: 3,
  generate: (r) => ({ good: r.shuffle(['e1', 'e15', 'e2', 'mix'] as BrK[]).slice(0, 3), bad: r.pick(['bump', 'slow', 'plateau'] as BrK[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-1.2, -1, 12, 3.8], ...tAxes(10, -0.3, 3.5, 't', 'v', intTicks(4, 2.5)),
    ...plot((X) => 3 * Math.exp(-X / 2.5), 0, 10, [-1, -1, 12, 3.6], 'fixed', 2, { dash: true }), txt([3.6, 1.6], '3e^(−t)', 15, 'fixed'),
    txt([8, 3.2], 'v̇ ≤ −v', 26), txt([8, 2.4], 'v(0) = 3', 16)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(BR_MINI, ...tAxes(8, -0.3, 3.3, 't', 'v'),
    ...plot((X) => 3 * Math.exp(-X / 2), 0, 8, BR_MINI, 'fixed', 1.5, { dash: true }), ...plot((X) => BR_F[brOpt(i, k)](X / 2), 0, 8, BR_MINI, 'given', 2.5, {}, 300))) }),
  truth: ({ order }) => order.indexOf(3),
  reveal: (i) => [truthText([8, 1.4], i.bad === 'bump' ? 'it rises' : i.bad === 'slow' ? 'too slow' : 'flat part', 20)],
  hints: () => [
    [note([8, 1.6], 'v̇ < 0 always', 15)],
    [note([8, 1.0], 'never rises', 15)],
    [note([8, 0.4], 'never flat', 15)],
    [note([3.6, 2.4], 'this fast, minimum', 14), nudge([3.6, 2.1], [3.6, 1.8])],
  ],
  misconceptions: [
    { test: (p, i) => brOpt(i, i.order[p]!) === 'e1', hint: () => [note([8, -0.6], 'equal is allowed', 14)] },
    { test: (p, i) => i.order[p]! < 3 && brOpt(i, i.order[p]!) !== 'e1', hint: () => [note([8, -0.6], 'that one’s fine', 14)] },
  ],
});

// ═════════════════════════ ode.finite-escape ═════════════════════════
interface BlI { x0: number }
const BL_S = 3, BL_T = 3, BL_VIEW: Box = [-1.3, -0.9, 11.4, 6.6];
const blX = (x0: number) => (t: number) => (t < 1 / x0 ? Math.min(6, x0 / (1 - x0 * t)) : 6);
const blTruth = ({ x0 }: BlI) => xsOf(0, BL_S * BL_T, 31).map((X) => blX(x0)(X / BL_S));
/** The exponential look-alike x(0)·e^(x(0)t) (same start and start slope), capped at the chart top. */
/** Keep only the samples before the escape (plus one step). */
const blPick = (x0: number) => (ys: readonly number[]) => ys.filter((_, k) => (k * BL_T) / 30 < 1 / x0 + 0.1);
const blExp = (x0: number) => xsOf(0, BL_S * BL_T, 31).map((X) => Math.min(6, x0 * Math.exp((x0 * X) / BL_S)));
const blowUp = defineProbe<BlI, number[]>({
  id: 'ode.finite-escape/sketch-blowup', concept: 'ode.finite-escape', pattern: 'sketch-curve', prompt: 'Sketch x(t) for ẋ = x².', difficulty: 3,
  generate: (r) => ({ x0: r.pick([0.4, 0.5, 0.75, 1]) }),
  scene: ({ x0 }) => scene2(BL_VIEW, ...tAxes(BL_S * BL_T, -0.3, 6.3, 't', 'x', intTicks(BL_T, BL_S)),
    ...[1, 2, 3, 4, 5].map((y) => txt([-0.45, y], String(y), 11, 'fixed')),
    seg([0, 6], [BL_S * BL_T, 6], 'fixed', 1.2, { dash: true }), txt([BL_S * BL_T + 1.0, 6], 'off chart', 13, 'fixed'),
    pt([0, x0], 'accent', 7), txt([1.0, x0 - 0.35], `x(0) = ${n(x0)}`, 13, 'accent'), txt([7, 4.6], 'ẋ = x²', 28)),
  widget: () => ({ k: 'sketch', from: 0, to: BL_S * BL_T, samples: 31, yMin: 0, yMax: 6 }),
  truth: blTruth,
  // Past the escape time there is no solution, so only the samples before it are judged; the sketch must also
  // reach the top by then, and must be nearer the escaping curve than the exponential x(0)·e^(x(0)t).
  judge: (p, i) => {
    const T = 1 / i.x0, ts = xsOf(0, BL_T, 31), pick = blPick(i.x0);
    const e = rms(pick(p), pick(blTruth(i))), eExp = rms(pick(p), pick(blExp(i.x0)));
    const top = Math.max(...p.filter((_, k) => ts[k]! <= T + 0.15)) >= 5.5;
    return { ok: e <= 0.6 && top && e < eExp, err: e };
  },
  reveal: ({ x0 }) => [...plot((X) => x0 / (1 - (x0 * X) / BL_S), 0, BL_S / x0 - 0.01, [0, 0, 10, 6.2], 'truth', 3, {}, 400), seg([BL_S / x0, 0], [BL_S / x0, 6.2], 'truth', 1.5, { dash: true }),
    poly([[BL_S / x0, 0], [BL_S * BL_T, 0], [BL_S * BL_T, 6.2], [BL_S / x0, 6.2]], 'fixed', 1, { closed: true, fill: true, opacity: 0.45 }),
    txt([(BL_S / x0 + BL_S * BL_T) / 2, 3.2], 'no solution', 13, 'fixed'),
    truthText([BL_S / x0 + 0.2, -0.55], `gone at t = ${n(1 / x0)}`, 14)],
  hints: ({ x0 }) => {
    const T = 1 / x0;
    return [
      [ring([0, x0], 0.5)],
      [note([7, 3.8], 'bigger x, faster', 15)],
      [mark([(BL_S * T) / 2, 2 * x0], 'doubled'), ...(4 * x0 <= 6 ? [mark([(BL_S * 3 * T) / 4, 4 * x0], '×4')] : [])],
      [seg([BL_S * T, 0], [BL_S * T, 6], 'hint', 2, { dash: true }), note([BL_S * T + 0.9, 3], 'wall', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { x0 }) => { const k = blPick(x0); return rms(k(p), k(blExp(x0))) < rms(k(p), k(blTruth({ x0 }))); }, hint: () => [note([7, 3.0], 'x² beats e^t', 15)] },
    { test: (p, { x0 }) => rms(p, xsOf(0, BL_S * BL_T, 31).map((X) => Math.min(6, x0 + x0 * x0 * (X / BL_S)))) < 0.6, hint: () => [note([7, 3.0], 'rate ∝ x²', 15)] },
  ],
});

// Set the escape time T = 1/(k x(0)).
const ESC_PAIRS: [number, number][] = [[1, 2], [1, 1], [1, 0.5], [0.5, 1], [0.5, 2], [1, 0.25], [0.5, 0.5], [2, 1], [2, 0.25], [0.25, 1]];
const kText = (k: number) => (k === 1 ? 'ẋ = x²' : k === 2 ? 'ẋ = 2x²' : k === 0.5 ? 'ẋ = x²/2' : 'ẋ = x²/4');
interface EscI { k: number; x0: number }
const ESC_VIEW: Box = [-0.7, -1.3, 5.7, 3.6];
const escTime = defineProbe<EscI, number>({
  id: 'ode.finite-escape/escape-time', concept: 'ode.finite-escape', pattern: 'place-point', prompt: 'When does the solution escape?', difficulty: 3,
  generate: (r) => { const [k, x0] = r.pick(ESC_PAIRS); return { k, x0 }; },
  scene: ({ k, x0 }) => {
    const T = 1 / (k * x0), sg = 0.5 / x0;
    return scene2(ESC_VIEW, { k: 'numberline', from: 0, to: 5, step: 0.25, role: 'fixed' }, arr([0, 0], [0, 3.2], 'fixed', 1.5), txt([5.5, 0.25], 't', 15, 'fixed'), txt([-0.35, 3.1], 'x', 15, 'fixed'),
      ...plot((t) => sg * x0 / (1 - k * x0 * t), 0, T / 3, ESC_VIEW, 'given', 3), pt([0, 0.5], 'accent', 7), txt([0.55, 0.22], `x(0) = ${n(x0)}`, 13, 'accent'),
      txt([4.5, 3.0], kText(k), 24), txt([4.5, 2.3], 'so far', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.25, start: 0, display: 'numberline' }),
  truth: ({ k, x0 }) => 1 / (k * x0),
  reveal: ({ k, x0 }) => { const T = 1 / (k * x0), sg = 0.5 / x0; return [...plot((t) => sg * x0 / (1 - k * x0 * t), 0, T * 0.995, [0, 0, 5, 3.4], 'truth', 3, {}, 400), seg([T, 0], [T, 3.4], 'truth', 1.5, { dash: true }), truthPoint([T, 0], `T = ${n(T)}`)]; },
  hints: ({ k, x0 }) => {
    const T = 1 / (k * x0), T1 = 1 / x0, sg = 0.5 / x0;
    // hint 2: beside this curve, the ẋ = x² curve from the same start (k = 1): the k-times-faster field
    // reaches each height in 1/k of the time
    const base: El2[] = k === 1 ? [] : [...plot((t) => sg * x0 / (1 - x0 * t), 0, Math.min(T1 / 3, 5), ESC_VIEW, 'hint', 2, { dash: true }),
      note([Math.min(T1 / 3, 4.6) + 0.55, sg * x0 / (1 - x0 * Math.min(T1 / 3, 4.6)) - 0.12], 'ẋ = x²', 13)];
    return [
      [ring([0, 0.5], 0.35)],
      [...base, note([4.5, 1.6], k === 1 ? 'each doubling quicker' : k > 1 ? `${n(k)}× as fast` : `${n(1 / k)}× slower`, 13)],
      [mark([T / 2, 1], 'x doubled')],
      [mark([(3 * T) / 4, 2], '×4'), ...(7 * T / 8 <= 5 ? [arr([(7 * T) / 8, 2.6], [(7 * T) / 8, 3.15], 'hint', 2.5, '×8 ↑')] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { k, x0 }) => Math.abs(p - x0) < 0.13 && Math.abs(x0 - 1 / (k * x0)) > 0.2, hint: () => [note([4.5, 0.9], 'T = 1/(k·x(0))', 14)] },
    { test: (p) => p >= 4.9, hint: () => [note([4.5, 0.9], 'it does escape', 14)] },
  ],
});

// The stepping stone to the escape time: for ẋ = x², each doubling of x takes half as long as the one before
// (twice as far to go at four times the speed). Given the first doubling, when is x at 4 or 8 times its start?
interface DbI { x0: number; m: 4 | 8 }
const DB_VIEW: Box = [-0.5, -1.3, 5.2, 3.9], DB_SG = 0.4;   // x is drawn at height DB_SG·x/x(0)
const dbTime = ({ x0, m }: DbI) => (1 - 1 / m) / x0;        // x0/(1 − x0 t) = m·x0
const doublingTimes = defineProbe<DbI, number>({
  id: 'ode.finite-escape/doubling-times', concept: 'ode.finite-escape', pattern: 'place-point', prompt: 'When does x reach the marked height?', difficulty: 2,
  generate: (r) => ({ x0: r.pick([0.25, 0.5, 1]), m: r.pick([4, 8] as const) }),
  scene: ({ x0, m }) => {
    const d = 1 / (2 * x0), h = (q: number) => DB_SG * q;
    return scene2(DB_VIEW, { k: 'numberline', from: 0, to: 4.5, step: 0.25, role: 'fixed' }, arr([0, 0], [0, 3.6], 'fixed', 1.5),
      txt([4.75, 0.3], 't', 15, 'fixed'), txt([-0.3, 3.5], 'x', 15, 'fixed'),
      ...plot((t) => h(1 / (1 - x0 * t)), 0, d, DB_VIEW, 'given', 3), pt([0, h(1)], 'accent', 7), txt([0.75, h(1) - 0.3], `x(0) = ${n(x0)}`, 13, 'accent'),
      seg([0, h(2)], [d, h(2)], 'fixed', 1, { dash: true }), seg([d, 0], [d, h(2)], 'fixed', 1, { dash: true }), pt([d, h(2)], 'given', 6), txt([-0.3, h(2)], '×2', 13),
      { k: 'interval', a: 0, b: d, y: -0.85, role: 'given' }, txt([d / 2, -0.55], n(d), 13),
      seg([0, h(m)], [4.5, h(m)], 'accent', 2, { dash: true }), txt([4.2, h(m) + 0.3], `x = ${n(m * x0)}`, 15, 'accent'),
      txt([3.4, 3.6], 'ẋ = x²', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 4.5, step: 0.125, start: 0, display: 'numberline' }),
  truth: dbTime,
  tolerance: 0.07,
  reveal: (i) => {
    const T = 1 / i.x0, h = (q: number) => DB_SG * q;
    const bars = Array.from({ length: 5 }, (_, j) => { const a = T * (1 - 2 ** -j), b = T * (1 - 2 ** -(j + 1)); const y = -0.85 + (j % 2) * 0.16; return seg([a, y], [b, y], 'truth', 6 - j); });
    return [...plot((t) => h(1 / (1 - i.x0 * t)), 0, Math.min(dbTime(i) + 0.02, 4.5), DB_VIEW, 'truth', 3), ...bars,
      seg([T, 0], [T, 3.6], 'truth', 1.5, { dash: true }), truthText([Math.min(T, 4.4), 3.75], 'wall', 13),
      truthPoint([dbTime(i), 0], `t = ${n(dbTime(i))}`), truthText([i.x0 === 0.25 ? 1.2 : 3.5, 2.8], 'halves each time', 15)];
  },
  hints: (i) => {
    const d = 1 / (2 * i.x0), h = (q: number) => DB_SG * q;
    return [
      [ring([d / 2, -0.85], 0.5), note([d / 2, -1.15], 'first doubling', 13)],
      [arr([0, h(1)], [0.35, h(1) + 0.35 * DB_SG * i.x0 * 1], 'hint', 2.5), arr([d, h(2)], [d + 0.35, h(2) + 0.35 * 4 * DB_SG * i.x0], 'hint', 2.5), note([2.4, 2.6], 'speed ×4, way ×2', 14)],
      [bracket(d, 2 * d, -0.85)],
      [{ k: 'interval', a: d, b: d + d / 2, y: -0.85, role: 'hint' }, note([d * 1.25, -1.15], `${n(d)} ÷ 2`, 13), ...(i.m === 8 ? [mark([d * 1.5, h(4)], '×4')] : [])],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.m === 4 ? 2 : 3) / (2 * i.x0)) < 0.07, hint: () => [note([2.4, 2.0], 'each doubling is quicker', 14)] },
    { test: (p, i) => Math.abs(p - 1 / i.x0) < 0.07, hint: () => [note([2.4, 2.0], 'that is the wall', 14)] },
  ],
});

// ═════════════════════════ ode.flow-composition ═════════════════════════
const FC_FIELDS: { F: (p: V2) => V2; p: V2 }[] = [
  { F: ([x, y]) => [-0.5 * y, 0.5 * x], p: [2.5, -1] },
  { F: ([x]) => [1, 0.5 * x], p: [-4, 1] },
  { F: ([x, y]) => [-0.25 * x - 0.6 * y, 0.6 * x - 0.25 * y], p: [3.4, 0] },
  { F: ([, y]) => [0.5 + 0.35 * y, -0.5], p: [-4, 2] },
];
// sums 0–4: most land on an unlabelled 1 s tick, so the learner has to walk the ticks along the path
const FC_TASKS: [number, number][] = [[1, 2], [2, 1], [3, -3], [1, -1], [1, 1], [2, 2], [3, 1], [-1, 3], [4, -1], [-1, 2]];
interface FcI { f: number; task: number }
const FC_VIEW: Box = [-7, -3.8, 7, 3.8];
const fcAt = (f: number, T: number): V2 => (T === 0 ? FC_FIELDS[f]!.p : last(flowPath(FC_FIELDS[f]!.F, FC_FIELDS[f]!.p, T, 200)));
const oneThenTwo = defineProbe<FcI, V2>({
  id: 'ode.flow-composition/one-then-two', concept: 'ode.flow-composition', pattern: 'place-point', prompt: 'Where does the point end up?', difficulty: 2,
  generate: (r) => ({ f: r.int(0, FC_FIELDS.length - 1), task: r.int(0, FC_TASKS.length - 1) }),
  scene: ({ f, task }) => {
    const [a, b] = FC_TASKS[task]!;
    return scene2(FC_VIEW, { k: 'field', f: FC_FIELDS[f]!.F, step: 1, role: 'fixed', opacity: 0.5 },
      poly(flowPath(FC_FIELDS[f]!.F, FC_FIELDS[f]!.p, 4, 200), 'fixed', 1.5, { dash: true }),
      ...[2, 3, 4].map((T) => pt(fcAt(f, T), 'fixed', 5)),
      pt(fcAt(f, 0), 'given', 7, '0 s'), pt(fcAt(f, 1), 'given', 7, '1 s'),
      txt([-4.6, 3.3], `flow ${n(a)} s, then ${n(b)} s`, 20, 'accent'));
  },
  widget: () => ({ k: 'point', start: [5.5, -3], snap: 0.1 }),
  truth: ({ f, task }) => { const [a, b] = FC_TASKS[task]!; return fcAt(f, a + b); },
  tolerance: 0.3,
  reveal: ({ f, task }) => { const [a, b] = FC_TASKS[task]!; return [...clipPts(flowPath(FC_FIELDS[f]!.F, fcAt(f, a), b, 100), FC_VIEW, 'truth', 3), truthPoint(fcAt(f, a + b), `${n(a + b)} s`)]; },
  hints: ({ f, task }) => {
    const [a, b] = FC_TASKS[task]!, A = fcAt(f, a), path = flowPath(FC_FIELDS[f]!.F, FC_FIELDS[f]!.p, a, 100);
    return [
      [ring(fcAt(f, 0), 0.5), note([-4.6, 2.6], 'start at 0 s', 14)],
      [...clipPts(path, FC_VIEW, 'hint', 3), mark(A, `after ${n(a)} s`)],
      [note([-4.6, 1.9], `then ${n(b)} s more`, 14)],
      [note([-4.6, 1.2], `${n(a)} + ${n(b)} = ?`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { f, task }) => { const [a, b] = FC_TASKS[task]!; const q = fcAt(f, b); return b !== a + b && Math.hypot(p[0] - q[0], p[1] - q[1]) < 0.3; }, hint: () => [note([4.6, 3.3], 'continue from there', 14)] },
    { test: (p, { f, task }) => { const [a, b] = FC_TASKS[task]!; const q = fcAt(f, a); return Math.abs(b) > 0 && Math.hypot(p[0] - q[0], p[1] - q[1]) < 0.3; }, hint: () => [note([4.6, 3.3], 'times add', 14)] },
  ],
});

// Which point flows onto q in 1 s?
type BkK = 'rot' | 'shear' | 'uniform' | 'xdouble' | 'shrink';
const BK: Record<BkK, { t: string; F: (p: V2) => V2; fwd: (p: V2) => V2; back: (p: V2) => V2 }> = {
  rot: { t: '¼ turn per s', F: ([x, y]) => [(-PI / 2) * y, (PI / 2) * x], fwd: ([x, y]) => [-y, x], back: ([x, y]) => [y, -x] },
  shear: { t: 'F = (y, 0)', F: ([, y]) => [y, 0], fwd: ([x, y]) => [x + y, y], back: ([x, y]) => [x - y, y] },
  uniform: { t: 'F = (2, 1)', F: () => [2, 1], fwd: ([x, y]) => [x + 2, y + 1], back: ([x, y]) => [x - 2, y - 1] },
  xdouble: { t: 'x doubles per s', F: ([x]) => [LN2 * x, 0], fwd: ([x, y]) => [2 * x, y], back: ([x, y]) => [x / 2, y] },
  shrink: { t: 'halves per s', F: ([x, y]) => [-LN2 * x, -LN2 * y], fwd: ([x, y]) => [x / 2, y / 2], back: ([x, y]) => [2 * x, 2 * y] },
};
interface BkI { k: BkK; q: V2; r: V2 }
const BK_VIEW: Box = [-7, -3.8, 7, 3.8];
/** The 1 s flow path from p (an arc for the turn, a straight run for the others), with an arrowhead. */
const bkTrail = (k: BkK, p: V2, role: Role, w: number): El2[] => { const P = flowPath(BK[k].F, p, 1, 60); return [poly(P.slice(0, 58), role, w), arr(P[56]!, P[60]!, role, w)]; };
/** Where the '1 s' label of the example path sits: beside its middle, off the path. */
const bkLabelAt = (k: BkK, p: V2): V2 => { const P = flowPath(BK[k].F, p, 1, 60), m = P[30]!, d = unitV([P[32]![0] - P[28]![0], P[32]![1] - P[28]![1]]); return [m[0] - d[1] * 0.45, m[1] + d[0] * 0.45]; };
const okIn = (p: V2) => Math.abs(p[0]) <= 6.2 && Math.abs(p[1]) <= 3.3;
const backOne = defineProbe<BkI, V2>({
  id: 'ode.flow-composition/back-one', concept: 'ode.flow-composition', pattern: 'place-point', prompt: 'Which point lands here after 1 s?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.pick(Object.keys(BK) as BkK[]), q: V2 = [r.int(-4, 4), r.int(-3, 3)], p = BK[k].back(q);
      const rr: V2 = [r.int(-5, 5), r.int(-3, 3)], rf = BK[k].fwd(rr);
      if (!okIn(p) || !okIn(rf) || Math.hypot(p[0] - q[0], p[1] - q[1]) < 1 || Math.hypot(rr[0] - rf[0], rr[1] - rf[1]) < 1) continue;
      if (Math.hypot(rr[0] - q[0], rr[1] - q[1]) < 1.5 || Math.hypot(rf[0] - q[0], rf[1] - q[1]) < 1.5 || Math.hypot(rr[0] - p[0], rr[1] - p[1]) < 1 || Math.hypot(rf[0] - p[0], rf[1] - p[1]) < 1) continue;
      return { k, q, r: rr };
    }
  },
  scene: ({ k, q, r }) => scene2(BK_VIEW, { k: 'grid', step: 1, role: 'fixed' }, { k: 'field', f: BK[k].F, step: 1, role: 'fixed', opacity: 0.45 },
    pt(r, 'fixed', 6), ...bkTrail(k, r, 'fixed', 2), txt(bkLabelAt(k, r), '1 s', 14, 'fixed'),
    pt(q, 'accent', 8, 'lands here'), txt([-4.8, 3.35], BK[k].t, 20)),
  widget: ({ q }) => ({ k: 'point', start: [q[0] + 0.5, q[1] + 0.5], snap: 0.5 }),
  truth: ({ k, q }) => BK[k].back(q),
  tolerance: 0.2,
  reveal: ({ k, q }) => [truthPoint(BK[k].back(q), 'start'), ...bkTrail(k, BK[k].back(q), 'truth', 3)],
  hints: ({ k, q }) => {
    const C = BK[k], d = C.F(q), m = Math.hypot(d[0], d[1]) || 1, half = last(flowPath(C.F, q, -0.5, 80));
    return [
      [ring(q, 0.5)],
      [nudge(q, [q[0] - (d[0] / m) * 1.3, q[1] - (d[1] / m) * 1.3]), note([-4.8, 2.6], 'run arrows backward', 14)],
      [note([-4.8, 1.9], 'undo the 1 s move', 14)],
      [mark(half), note([half[0], half[1] - 0.5], '−½ s', 13)],
    ];
  },
  misconceptions: [{ test: (p, { k, q }) => { const f = BK[k].fwd(q); return Math.hypot(p[0] - f[0], p[1] - f[1]) < 0.2; }, hint: () => [note([4.8, 3.35], 'backward, not forward', 14)] }],
});

// ═════════════════════════ ode.flow-loop-gap ═════════════════════════
type Leg = 'dx' | 'xdy' | 'ydx' | 'dy';
const LEG: Record<Leg, { t: string; F: (p: V2) => V2; go: (p: V2, s: number) => V2 }> = {
  dx: { t: '(1, 0)', F: () => [1, 0], go: ([x, y], s) => [x + s, y] },
  xdy: { t: '(0, x)', F: ([x]) => [0, x], go: ([x, y], s) => [x, y + x * s] },
  ydx: { t: '(y, 0)', F: ([, y]) => [y, 0], go: ([x, y], s) => [x + y * s, y] },
  dy: { t: '(0, 1)', F: () => [0, 1], go: ([x, y], s) => [x, y + s] },
};
const LOOP_CASES: { X: Leg; Y: Leg; first: 'X' | 'Y' }[] = [
  { X: 'dx', Y: 'xdy', first: 'X' }, { X: 'dx', Y: 'xdy', first: 'Y' }, { X: 'ydx', Y: 'dy', first: 'X' }, { X: 'ydx', Y: 'dy', first: 'Y' },
];
interface FlI { c: number; t: number; p: V2 }
const loopPts = ({ c, t, p }: FlI): V2[] => {
  const C = LOOP_CASES[c]!, A = C.first === 'X' ? C.X : C.Y, B = C.first === 'X' ? C.Y : C.X;
  const out: V2[] = [p];
  ([[A, t], [B, t], [A, -t], [B, -t]] as [Leg, number][]).forEach(([L, s]) => out.push(LEG[L].go(last(out), s)));
  return out;
};
const FL_VIEW: Box = [-7, -3.8, 7, 3.8];
const fourLegs = defineProbe<FlI, V2>({
  id: 'ode.flow-loop-gap/four-legs', concept: 'ode.flow-loop-gap', pattern: 'place-point', prompt: 'Where does the four-leg loop end?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i = { c: r.int(0, 3), t: r.pick([1, 1.5]), p: [r.int(-3, 3), r.int(-2, 2)] as V2 };
      if (loopPts(i).every((q) => Math.abs(q[0]) <= 4.2 && Math.abs(q[1]) <= 3.3) && Math.abs(i.p[0]) + Math.abs(i.p[1]) > 0) return i;
    }
  },
  scene: (i) => {
    const C = LOOP_CASES[i.c]!, P = loopPts(i), first = C.first === 'X' ? 'X' : 'Y';
    return scene2(FL_VIEW, { k: 'grid', step: 1, role: 'fixed' },
      ...arrowsAt(LEG[C.X].F, gridPts([-6.5, -5.5], [-3, -2, -1, 0, 1, 2, 3]), 'x', 0.4, 2),
      ...arrowsAt(LEG[C.Y].F, gridPts([5.5, 6.5], [-3, -2, -1, 0, 1, 2, 3]), 'y', 0.4, 2),
      arr(P[0]!, P[1]!, 'given', 2.5), pt(P[0]!, 'accent', 8, 'start'),
      txt([-4.6, 3.4], `X = ${LEG[C.X].t}`, 17, 'x'), txt([4.6, 3.4], `Y = ${LEG[C.Y].t}`, 17, 'y'),
      txt([0, 3.4], `${first}, ${first === 'X' ? 'Y' : 'X'}, −${first}, −${first === 'X' ? 'Y' : 'X'}; t = ${n(i.t)}`, 17));
  },
  widget: (i) => ({ k: 'point', start: i.p, snap: 0.25 }),
  truth: (i) => last(loopPts(i)),
  tolerance: 0.2,
  reveal: (i) => { const P = loopPts(i); return [poly(P, 'truth', 2.5), truthPoint(last(P), 'end'), truthArrow(P[0]!, last(P), 'gap')]; },
  hints: (i) => {
    const P = loopPts(i);
    return [
      [ring(P[0]!, 0.5)],
      [arr(P[1]!, P[2]!, 'hint', 2.5), note([-2.6, -3.4], 'leg 2', 14)],
      [arr(P[2]!, P[3]!, 'hint', 2.5), note([2.6, -3.4], 'leg 3', 14)],
      [nudge(P[3]!, [P[3]![0] + (P[4]![0] - P[3]![0]) * 0.5, P[3]![1] + (P[4]![1] - P[3]![1]) * 0.5]), note([0, -3.4], 'leg 4 next', 14)],
    ];
  },
  misconceptions: [
    { test: (q, i) => Math.hypot(q[0] - i.p[0], q[1] - i.p[1]) < 0.2, hint: () => [note([0, 2.7], 'loop stays open', 14)] },
    { test: (q, i) => { const e = last(loopPts(i)); return Math.hypot(q[0] - (2 * i.p[0] - e[0]), q[1] - (2 * i.p[1] - e[1])) < 0.2; }, hint: () => [note([0, 2.7], 'mind each sign', 14)] },
  ],
});

// Shrink t by k: by how much does the gap shrink? Only the small loop's first leg is shown (it scales like t);
// the learner predicts the gap, which scales like t².
interface HtI { t: number; k: number }
const htLoop = (t: number): V2[] => loopPts({ c: 0, t, p: [-t / 2, 0] });
const HT_BIG: V2 = [-3.4, -1.9], HT_SM: V2 = [3.0, -1.9];
const htPlace = (t: number, sg: number, o: V2) => htLoop(t).map((p): V2 => [p[0] * sg + o[0], p[1] * sg + o[1]]);
const halveT = defineProbe<HtI, number>({
  id: 'ode.flow-loop-gap/halve-t', concept: 'ode.flow-loop-gap', pattern: 'count', prompt: 'How many times smaller is the new gap?', difficulty: 3,
  generate: (r) => ({ t: r.pick([2, 3]), k: r.pick([2, 3]) }),
  scene: ({ t, k }) => {
    const sg = 3.4 / (t * t), big = htPlace(t, sg, HT_BIG), sm = htPlace(t / k, sg, HT_SM);
    return scene2([-7, -2.6, 7, 2.6],
      poly(big, 'given', 2.5), pt(big[0]!, 'given', 6), seg([big[0]![0] - 0.35, big[0]![1]], [big[0]![0] - 0.35, last(big)[1]], 'accent', 4), txt([big[0]![0] - 1.0, (big[0]![1] + last(big)[1]) / 2], 'gap', 14, 'accent'),
      arr(sm[0]!, sm[1]!, 'given', 2.5), pt(sm[0]!, 'given', 6), txt([sm[0]![0] - 0.5, sm[0]![1] + 0.5], '?', 18, 'accent'),
      txt([HT_BIG[0], -2.35], `t = ${n(t)}`, 18), txt([HT_SM[0], -2.35], `t = ${t % k === 0 ? n(t / k) : `${t}/${k}`}`, 18),
      // the two fields sampled on the big loop (its own x, y): X = (1, 0) everywhere, Y = (0, x) grows with x
      ...[-0.5, 0, 0.5].flatMap((u): El2[] => { const xl = u * t, P: V2 = [HT_BIG[0] + sg * xl * 0.8, HT_BIG[1] + 1.7];
        return Math.abs(xl) < 1e-9 ? [pt(P, 'y', 3)] : [arr(P, [P[0], P[1] + 0.6 * Math.sign(xl)], 'y', 1.8)]; }),
      ...[0.3, 0.7].map((v) => { const P: V2 = [HT_BIG[0] + sg * t / 2 + 0.5, HT_BIG[1] + sg * v * t * t]; return arr(P, [P[0] + 0.55, P[1]], 'x', 1.8); }),
      txt([HT_BIG[0] + sg * t / 2 + 0.8, HT_BIG[1] + sg * 0.5 * t * t], 'X', 13, 'x'), txt([HT_BIG[0] + 0.28, HT_BIG[1] + 1.45], 'Y', 13, 'y'),
      txt([0, 2.25], 'X = (1, 0),  Y = (0, x)', 16));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ k }) => k * k,
  reveal: ({ t, k }) => {
    const sg = 3.4 / (t * t), sm = htPlace(t / k, sg, HT_SM), big = htPlace(t, sg, HT_BIG), g = last(big)[1] - big[0]![1], X = HT_SM[0] + 2.2;
    return [poly(sm, 'truth', 2.5), seg([sm[0]![0] - 0.25, sm[0]![1]], [sm[0]![0] - 0.25, last(sm)[1]], 'truth', 4),
      // the big gap beside it, cut into k² equal pieces: one piece is the new gap
      seg([X, big[0]![1]], [X, big[0]![1] + g], 'truth', 3),
      ...Array.from({ length: k * k + 1 }, (_, j) => seg([X - 0.15, big[0]![1] + (g * j) / (k * k)], [X + 0.15, big[0]![1] + (g * j) / (k * k)], 'truth', 2)),
      truthText([0, 1.4], `${k}² = ${k * k} times`, 20)];
  },
  hints: ({ t, k }) => {
    const sg = 3.4 / (t * t), sm = htPlace(t / k, sg, HT_SM);
    return [
      [ring([sm[0]![0] - 0.25, sm[0]![1] + 0.3], 0.6)],
      [note([0, 1.4], 'shrinks faster than t', 15)],
      [note([0, 0.7], `more than ${k}`, 15)],
      [arr(sm[1]!, sm[2]!, 'hint', 2.5), note([0, 0.0], 'gap ≈ t × t', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([0, -0.7], 'both legs shrink', 14)] },
    { test: (p, { k }) => p === k * k * k, hint: () => [note([0, -0.7], 'only t², not t³', 14)] },
  ],
});

// Which pair of fields gives a closed loop?
const PAIRS_OK: { X: string; Y: string; FX: (p: V2) => V2; FY: (p: V2) => V2 }[] = [
  { X: '(1, 0)', Y: '(0, 1)', FX: () => [1, 0], FY: () => [0, 1] },
  { X: '(1, 0)', Y: '(0, y)', FX: () => [1, 0], FY: ([, y]) => [0, y] },
  { X: '(x, 0)', Y: '(0, y)', FX: ([x]) => [x, 0], FY: ([, y]) => [0, y] },
  { X: '(0, 1)', Y: '(x, 0)', FX: () => [0, 1], FY: ([x]) => [x, 0] },
];
const PAIRS_NO: typeof PAIRS_OK = [
  { X: '(1, 0)', Y: '(0, x)', FX: () => [1, 0], FY: ([x]) => [0, x] },
  { X: '(y, 0)', Y: '(0, 1)', FX: ([, y]) => [y, 0], FY: () => [0, 1] },
  { X: '(0, 1)', Y: '(0, y)', FX: () => [0, 1], FY: ([, y]) => [0, y] },
  { X: '(x, 0)', Y: '(1, 0)', FX: ([x]) => [x, 0], FY: () => [1, 0] },
  { X: '(−y, x)', Y: '(1, 0)', FX: ([x, y]) => [-y, x], FY: () => [1, 0] },
];
interface CpI { ok: number; no: number[]; order: number[] }
const cpPair = (i: CpI, k: number) => (k === 0 ? PAIRS_OK[i.ok]! : PAIRS_NO[i.no[k - 1]!]!);
const CP_MINI: Box = [-2.4, -2.1, 2.4, 2.7];
const commutePick = defineProbe<CpI, number>({
  id: 'ode.flow-loop-gap/commuting-pair', concept: 'ode.flow-loop-gap', pattern: 'pick-picture', prompt: 'Which pair of fields gives a closed loop?', difficulty: 4,
  generate: (r) => ({ ok: r.int(0, PAIRS_OK.length - 1), no: r.shuffle([0, 1, 2, 3, 4]).slice(0, 3), order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => {
    const P: V2[] = [[-2, -1.6], [1, -1.6], [1, 1.2], [-2, 1.2], [-2, -0.9]];
    return scene2([-6.5, -2.6, 6.5, 2.6],
      arr(P[0]!, P[1]!, 'x', 2.5, 'X'), arr(P[1]!, P[2]!, 'y', 2.5, 'Y'), arr(P[2]!, P[3]!, 'x', 2.5, '−X'), arr(P[3]!, P[4]!, 'y', 2.5, '−Y'),
      pt(P[0]!, 'accent', 7), seg(P[0]!, P[4]!, 'accent', 3, { dash: true }), txt([-2.7, -1.25], 'gap?', 15, 'accent'),
      txt([4.2, 1.2], 'X, Y, −X, −Y', 18), txt([4.2, 0.3], 'closed when gap = 0', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => { const pr = cpPair(i, k), pts = gridPts([-1.6, 0, 1.6], [-1.5, 0, 1.5]);
    return scene2(CP_MINI, ...arrowsAt(pr.FX, pts.map((p): V2 => [p[0] - 0.3, p[1]]), 'x', 0.55, 1.6), ...arrowsAt(pr.FY, pts.map((p): V2 => [p[0] + 0.3, p[1]]), 'y', 0.55, 1.6),
      txt([-1.2, 2.35], `X = ${pr.X}`, 13, 'x'), txt([1.35, 2.35], `Y = ${pr.Y}`, 13, 'y')); }) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: (i) => [truthText([4.2, -1.0], `${PAIRS_OK[i.ok]!.X} & ${PAIRS_OK[i.ok]!.Y}`, 17)],
  hints: () => [
    [note([4.2, -0.5], 'slide along X', 15)],
    [note([4.2, -1.1], 'do Y arrows change?', 15)],
    [note([4.2, -1.7], 'and X along Y?', 15)],
    [note([4.2, -2.3], 'no change ⇒ closed', 15)],
  ],
  // which field changes as you slide along the other one, for the card actually picked
  misconceptions: [{ test: (p, i) => i.order[p]! > 0, hint: (i, p) => {
    const pr = cpPair(i, i.order[(p as number) ?? 0]!), pts = gridPts([-1, 0, 1.5], [-1, 0.5, 1]);
    const moves = (A: (q: V2) => V2, B: (q: V2) => V2) => pts.some((q) => { const a = A(q), b = B([q[0] + 0.5 * a[0], q[1] + 0.5 * a[1]]), b0 = B(q); return Math.hypot(b[0] - b0[0], b[1] - b0[1]) > 1e-6; });
    return [note([-4.4, 2.0], moves(pr.FX, pr.FY) ? 'Y changes along X' : 'X changes along Y', 14)];
  } }],
});

export const probes = [decSketch, turnTangent, eulerThree, eulerOrder, fatePick, readRate, leafPath, drawArrow, blobFlow, carryPoint, pickPortrait, placeFlow, eigenLine, findRest, countRest, startHere, pendArc, nextStop,
  springLoop, phaseArrow, newPeriod, sketchWave, sketchDamp, pickDamp, pairPick, barrier, chaser, laterStart, eigDecaySketch, decayRegion, slowTwice,
  coneStay, lateLeave, notLip, envelope, rootRate, breaksRule, blowUp, doublingTimes, escTime, oneThenTwo, backOne, fourLegs, halveT, commutePick];
