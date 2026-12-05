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
  judge: sketchJudge(decTruth, 0.7),
  reveal: ({ x0, k }) => [...plot((X) => x0 * Math.exp((-k * X) / DEC_S), 0, DEC_S * DEC_T, DEC_VIEW, 'truth', 3), truthText([12, x0 > 0 ? 1.4 : -1.4], 'creeps to 0', 16)],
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
];
const euEnd = (c: OrdCase, h: number) => { let x = c.x0; for (let k = 0; k < Math.round(2 / h); k++) x += h * c.g(x); return x; };
const euPath = (c: OrdCase, h: number, S: number): V2[] => { const out: V2[] = [[0, c.x0]]; let x = c.x0; for (let k = 1; k <= Math.round(2 / h); k++) { x += h * c.g(x); out.push([k * h * S, x]); } return out; };
interface OrdI { c: number; shown: number[] }
const ORD_S = 5, ORD_VIEW: Box = [-1.6, -1.2, 15.5, 8.6];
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
      pt([0, C.x0], 'accent', 7), txt([2 * ORD_S + 0.9, Math.min(7.6, C.exact(2) + 0.5)], 'exact', 15),
      txt([13.5, 7.9], C.t, 24), txt([13.5, 6.9], 'x(0) = ' + n(C.x0), 16), txt([13.5, 5.9], 'lowest first', 15, 'accent'));
  },
  widget: (i) => ({ k: 'order', tiles: i.shown.map((k) => ORD_TILES[k]!) }),
  truth: ordTruth,
  reveal: ({ c }) => {
    const C = ORD_CASES[c]!;
    return [poly(euPath(C, 1, ORD_S), 'truth', 2.5), poly(euPath(C, 0.5, ORD_S), 'truth', 1.8, { dash: true }),
      truthText([2 * ORD_S + 1.3, clamp(euEnd(C, 1), 0.3, 8)], 'h = 1', 14), truthText([2 * ORD_S + 1.3, clamp(euEnd(C, 0.5), 0.3, 8) + (euEnd(C, 0.5) > euEnd(C, 1) ? 0.5 : -0.5)], 'h = ½', 14)];
  },
  hints: ({ c }) => {
    const C = ORD_CASES[c]!, m = C.g(C.x0) / ORD_S, d = normalize([1, m]);
    const up = C.exact(1) > (C.x0 + C.exact(2)) / 2;     // concave (bends down) if the midpoint lies above the chord
    return [
      [ring([0, C.x0], 0.5), seg([0, C.x0], [d[0]! * 4, C.x0 + d[1]! * 4], 'hint', 2.5, { dash: true })],
      [note([8, 7.6], 'steps follow tangents', 15)],
      [note([8, 6.8], up ? 'curve bends down' : 'curve bends up', 15)],
      [poly(euPath(C, 1, ORD_S).slice(0, 2), 'hint', 2.5), mark(euPath(C, 1, ORD_S)[1]!, 'h = 1')],
    ];
  },
  misconceptions: [{
    test: (p, i) => p.map((k) => i.shown[k]!)[1] === 2 && ordTruth(i).map((k) => i.shown[k]!)[1] !== 2,
    hint: () => [note([8, 5.9], 'smaller h hugs curve')],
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
  reveal: ({ a }) => [truthText([0, -1.9], fateOf(a) === 'grow' ? 'blows up' : fateOf(a) === 'decay' ? 'dies out' : 'stays put', 20)],
  hints: ({ a }) => [
    [ring([a, 0], 0.45)],
    [note([0, -1.3], 'sign of a decides', 15)],
    [nudge([3.4, -0.6], [4.6, -0.6 + a * 1.2], `ẋ = ${n(a)} at start`)],
    [note([6.5, 3.3], 'rate ∝ x', 15), note([6.5, 2.6], a === 0 ? 'ẋ = 0 always' : a > 0 ? 'bigger x, faster' : 'smaller x, slower', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'line', hint: () => [note([0, -2.1], 'rate shrinks with x')] },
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
  reveal: ({ a, x0 }) => [slopeSeg([0.9, x0 + (a * x0 * 0.9) / RATE_S], (a * x0) / RATE_S, 1.3, 'truth', 3), truthText([5, 5.2], `a = ${n(a)}`, 22)],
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
    { test: (q, i) => { const d = FV[i.f]!.f(i.p); return Math.hypot(q[0] - d[0], q[1] - d[1]) < 0.2 && Math.hypot(i.p[0], i.p[1]) > 0.5; }, hint: () => [note([-4.6, 1.6], 'start at the dot')] },
    { test: (q, i) => { const d = FV[i.f]!.f(i.p); return Math.hypot(q[0] - i.p[0] + d[0], q[1] - i.p[1] + d[1]) < 0.2; }, hint: () => [note([-4.6, 1.6], 'check the signs')] },
  ],
});

// ═════════════════════════ ode.flows ═════════════════════════
type MapK = 'rot' | 'rotBack' | 'stretch' | 'squeeze' | 'shear' | 'shearY';
const FLOWMAP: Record<MapK, { t: string; tt: string; F: (p: V2) => V2; M: Mat; opp: MapK }> = {
  rot: { t: 'F = (−y, x)', tt: 't = π/2', F: ([x, y]) => [-y, x], M: [[0, -1], [1, 0]], opp: 'rotBack' },
  rotBack: { t: 'F = (y, −x)', tt: 't = π/2', F: ([x, y]) => [y, -x], M: [[0, 1], [-1, 0]], opp: 'rot' },
  stretch: { t: 'F = (x, −y)', tt: 't = ln 2', F: ([x, y]) => [x, -y], M: [[2, 0], [0, 0.5]], opp: 'squeeze' },
  squeeze: { t: 'F = (−x, y)', tt: 't = ln 2', F: ([x, y]) => [-x, y], M: [[0.5, 0], [0, 2]], opp: 'stretch' },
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
  widget: ({ c, opts }) => ({ k: 'choice', options: opts.map((k) => scene2([-3.8, -3.6, 3.8, 3.6],
    seg([-3.6, 0], [3.6, 0], 'fixed', 1), seg([0, -3.5], [0, 3.5], 'fixed', 1),
    poly(blobPts(c), 'fixed', 1.5, { closed: true, dash: true }),
    poly(blobPts(c).map((p) => applyM(FLOWMAP[k].M, p)), 'given', 2.5, { closed: true, fill: true }))) }),
  truth: ({ m, opts }) => opts.indexOf(m),
  reveal: ({ m, c }) => [poly(blobPts(c).map((p) => applyM(FLOWMAP[m].M, p)), 'truth', 3, { closed: true, fill: true })],
  hints: ({ m, c }) => {
    const ctr: V2 = [c[0] + 0.55, c[1] + 0.55], F = FLOWMAP[m].F, path = flowPath((p) => F(p), ctr, m === 'rot' || m === 'rotBack' ? PI / 2 : m === 'shear' || m === 'shearY' ? 1 : Math.log(2), 60);
    return [
      [ring(ctr, 1)],
      [...arrowsAt(F, blobPts(c).slice(0, 3), 'hint', 0.7, 0.8), note([4.6, 2.1], 'corners ride arrows', 14)],
      [poly(path, 'hint', 2.5, { dash: true })],
      [mark(last(path), 'centre lands')],
    ];
  },
  misconceptions: [{ test: (p, i) => i.opts[p] === FLOWMAP[i.m].opp, hint: () => [note([4.6, 1.3], 'check arrow direction', 14)] }],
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
  widget: ({ p }) => ({ k: 'point', start: p, snap: 0.5 }),
  truth: ({ k, p }) => CARRY[k].go(p),
  tolerance: 0.2,
  reveal: ({ k, p }) => [...clipPts(flowPath((x) => CARRY[k].F(x), p, CARRY[k].T, 80), CARRY_VIEW, 'truth', 2.5), truthPoint(CARRY[k].go(p))],
  hints: ({ k, p }) => {
    const C = CARRY[k], d = C.F(p), m = Math.hypot(d[0], d[1]) || 1, full = flowPath((x) => C.F(x), p, C.T, 80);
    const path: El2[] = k === 'rot' || k === 'rot2' ? [{ k: 'circle', c: [0, 0], r: Math.hypot(p[0], p[1]), role: 'hint', dash: true }]
      : [seg(p, [p[0] + (d[0] / m) * 8, p[1] + (d[1] / m) * 8], 'hint', 6, { opacity: 0.45 })];
    return [
      [ring(p, 0.5)],
      [nudge(p, [p[0] + (d[0] / m) * 1.3, p[1] + (d[1] / m) * 1.3]), note([4.9, 2.5 + 0.75], 'follow arrows', 14)],
      [...path.flatMap((e) => (e.k === 'segment' ? clipPts([e.a, e.b], CARRY_VIEW, 'hint', 6, { opacity: 0.45 }) : [e])), note([4.9, 2.5], 'stays on this', 14)],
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
  const sp = Math.max(...eig2(A).map((e) => Math.hypot(e.re, e.im)));
  return [
    { k: 'field', f: (p) => mulA(A, p), step: 1, role: 'fixed', opacity: 0.6 },
    ...starts.flatMap((s) => {
      const fw = flowPath((p) => mulA(A, p), s, 3.5 / sp, 140);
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
      [note([-4.2, -2.6], eigText(A), 16)],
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
  widget: (i) => ({ k: 'point', start: i.p, snap: 0.5 }),
  truth: (i) => applyM(expM(i), i.p),
  tolerance: 0.2,
  reveal: (i) => [...clipPts(flowPath((x) => mulA(expA(i), x), i.p, i.t, 80), EXP_VIEW, 'truth', 2.5), truthPoint(applyM(expM(i), i.p), 'x(t)')],
  hints: (i) => {
    const half = last(flowPath((x) => mulA(expA(i), x), i.p, i.t / 2, 60));
    const dir: El2[] = i.k === 'diag'
      ? [note([-6.6, -1.9], `x₁ ${i.a > 0 ? '×2' : i.a < 0 ? '÷2' : 'stays'}, x₂ ${i.b > 0 ? '×2' : '÷2'}`.replace('×2', i.t === 1 ? '×2' : '×4'), 15)]
      : i.k === 'rot' ? [note([-6.6, -1.9], 'turns left', 15)] : [note([-6.6, -1.9], 'slides along x₁', 15)];
    return [
      [ring(i.p, 0.5)],
      dir,
      [note([-7.3, -2.6], 'e^(At) =', 15), { k: 'matrix', at: [-5.6, -2.3], rows: expM(i).map((r) => r.map((v) => Number(v.toFixed(2)))), cell: 26, role: 'hint' }],
      [mark(half, 'halfway')],
    ];
  },
  misconceptions: [{
    test: (q, i) => { const Ap = mulA(expA(i), i.p); return Math.hypot(q[0] - Ap[0], q[1] - Ap[1]) < 0.3 || Math.hypot(q[0] - i.p[0] - Ap[0], q[1] - i.p[1] - Ap[1]) < 0.3; },
    hint: () => [note([2, 3.5], 'flow with e^(At), not A', 14)],
  }],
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
    [seg([-5.6, 0], [5.6, 0], 'hint', 4, { opacity: 0.6 }), note([3.6, -0.45], 'ẋ = 0 line', 14)],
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
    { test: (p, { th0 }) => rms(p, xsOf(-th0, th0, 25).map((t) => omegaOf(th0)(0) * (1 - Math.abs(t) / th0))) < 0.15, hint: () => [note([0, -2.1], 'rounded, not a tent', 14)] },
  ],
});

// In the pendulum's phase plane, where is the state when it next stops?
interface StopI { th0: number }
const STOP_VIEW: Box = [-4.8, -2.7, 4.8, 2.7];
const nextStop = defineProbe<StopI, V2>({
  id: 'ode.phase-portraits/next-stop', concept: 'ode.phase-portraits', pattern: 'place-point', prompt: 'Where is the state when it next stops?', difficulty: 3,
  generate: (r) => ({ th0: r.sign() * r.pick([1, 1.5, 2, 2.5]) }),
  scene: ({ th0 }) => scene2(STOP_VIEW,
    { k: 'field', f: ([t, w]) => [w, -Math.sin(t)], step: 0.5, role: 'fixed' },
    arr([-4.6, 0], [4.6, 0], 'fixed', 1.6), arr([0, -2.6], [0, 2.6], 'fixed', 1.6), txt([4.6, -0.3], 'θ', 16, 'fixed'), txt([-0.3, 2.5], 'ω', 16, 'fixed'),
    pt([th0, 0], 'accent', 8, 'released'), txt([-3.2, 2.3], 'θ̇ = ω, ω̇ = −sin θ', 15)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: ({ th0 }) => [-th0, 0],
  tolerance: 0.2,
  reveal: ({ th0 }) => [...clipPts(flowPath(([t, w]) => [w, -Math.sin(t)], [th0, 0], 30, 900).slice(0, 900), STOP_VIEW, 'truth', 2), truthPoint([-th0, 0], 'stops')],
  hints: ({ th0 }) => {
    const path = flowPath(([t, w]) => [w, -Math.sin(t)], [th0, 0], 12, 600);
    const k0 = path.findIndex((p, k) => k > 0 && Math.sign(p[0]) !== Math.sign(th0));
    return [
      [ring([th0, 0], 0.4), note([th0, 0.6], 'ω = 0', 14)],
      [nudge([th0, 0], [th0 * 0.85, -Math.sign(th0) * 0.8], 'falls back')],
      [seg([0, -2.6], [0, 2.6], 'hint', 2, { dash: true }), note([1.6 * -Math.sign(th0), 2.3], 'mirror side', 14)],
      [poly(path.slice(0, Math.max(2, k0)), 'hint', 2.5)],
    ];
  },
  misconceptions: [
    { test: (q, { th0 }) => Math.abs(q[0]) < 0.3 && Math.abs(q[1]) > 0.5 && Math.abs(th0) > 0, hint: () => [note([0, -2.3], 'stopped means ω = 0', 14)] },
    { test: (q, { th0 }) => Math.hypot(q[0] - th0, q[1]) < 0.2, hint: () => [note([0, -2.3], 'swing to the far side', 14)] },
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
    { test: (q, i) => Math.hypot(q[0] - 2 * i.s[0], q[1] - 2 * i.s[1]) < 0.2 && Math.hypot(...i.s) > 0, hint: () => [note([-4.6, 0.8], 'arrow is the change', 14)] },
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
  reveal: (i) => { const s = dampSol(i); return plot((X) => s(X / W_S), 0, W_S * W_T, W_VIEW, 'truth', 3); },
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

// Four damping levels: which x(t) belongs to the given c?
const DAMP_CS = [0, 1, 4, 10];
interface DcI { c: number; order: number[] }
const dampCurve = (c: number) => { const path = flowPath(([x, v]) => [v, -4 * x - c * v], [2, 0], 8, 400); return (t: number) => path[clamp(Math.round((t / 8) * 400), 0, 400)]![0]; };
const DC_MINI: Box = [-0.6, -2.6, 8.6, 2.6];
const pickDamp = defineProbe<DcI, number>({
  id: 'ode.damping/pick-curve', concept: 'ode.damping', pattern: 'pick-picture', prompt: 'Which x(t) has this much friction?', difficulty: 3,
  generate: (r) => ({ c: r.pick(DAMP_CS), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ c }) => scene2([-1.2, -2, 11.2, 3.2],
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
    pt([c, 0], 'accent', 9), txt([c, 0.6], `c = ${c}`, 20, 'accent'),
    txt([5, 2.5], 'ẍ = −4x − c ẋ', 26), txt([5, 1.6], 'x(0) = 2, at rest', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((j) => scene2(DC_MINI, ...tAxes(8, -2.4, 2.4, 't', 'x'), ...plot(dampCurve(DAMP_CS[j]!), 0, 8, DC_MINI, 'given', 2.5))) }),
  truth: ({ c, order }) => order.indexOf(DAMP_CS.indexOf(c)),
  reveal: ({ c }) => [truthText([5, -1.5], c === 0 ? 'swings forever' : c < 4 ? 'shrinking swings' : c === 4 ? 'fastest, no swing' : 'slow creep back', 20)],
  hints: ({ c }) => [
    [ring([c, 0], 0.5)],
    [note([5, -1.0], 'more c, fewer swings', 15)],
    [mark([4, 0]), note([4, -0.75], 'c = 4: no swing', 13)],
    [note([5, -1.6], c > 4 ? 'past 4: slower' : c === 4 ? 'just enough' : 'below 4: swings', 15)],
  ],
  misconceptions: [
    { test: (p, i) => (i.c === 10 && DAMP_CS[i.order[p]!] === 4) || (i.c === 4 && DAMP_CS[i.order[p]!] === 10), hint: () => [note([8.5, 1.6], 'too much c is slow', 14)] },
    { test: (p, i) => i.c >= 4 && DAMP_CS[i.order[p]!]! < 4, hint: () => [note([8.5, 1.6], 'c ≥ 4: no swing', 14)] },
    { test: (p, i) => i.c === 0 && DAMP_CS[i.order[p]!] !== 0, hint: () => [note([8.5, 1.6], 'c = 0: no loss', 14)] },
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
    const E = EX_FIELDS[f]!, q: V2 = [-1.5, -1.5], d = E.F(q), m = Math.hypot(d[0], d[1]) || 1;
    return [
      [ring(q, 0.6), arr(q, [q[0] + (d[0] / m) * 0.9, q[1] + (d[1] / m) * 0.9], 'hint', 3)],
      [note([-4.6, 2.7], 'one arrow each', 15)],
      [note([-4.6, 1.9], 'meeting = same future', 15)],
      clipPts(flowPath(E.F, E.A, E.T, 120), MINI3, 'hint', 2.5),
    ];
  },
  misconceptions: [
    { test: (p, i) => i.order[p] === 'cross', hint: () => [note([4.4, -2.7], 'crossing: two arrows?', 14)] },
    { test: (p, i) => i.order[p] === 'merge', hint: () => [note([4.4, -2.7], 'run it backward', 14)] },
    { test: (p, i) => i.order[p] === 'split', hint: () => [note([4.4, -2.7], 'one start, one future', 14)] },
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
    { test: (p, i) => i.order[p] === 'never', hint: () => [note([10.8, 1.1], 'heat does come on', 14)] },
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
    { test: (p, i) => Math.abs(p - i.s2 / 2) < 0.3 && i.s2 / 2 < i.s1, hint: () => [note([-4, -2.7], 'slowest sets the pace', 14)] },
  ],
});

export const probes = [decSketch, turnTangent, eulerThree, eulerOrder, fatePick, readRate, leafPath, drawArrow, blobFlow, carryPoint, pickPortrait, placeFlow, findRest, countRest, pendArc, nextStop,
  springLoop, phaseArrow, newPeriod, sketchWave, sketchDamp, pickDamp, pairPick, barrier, chaser, laterStart, eigDecaySketch, decayRegion, slowTwice];
