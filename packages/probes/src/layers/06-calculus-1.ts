// Calculus, part 1: rates, limits, derivatives, integrals, many-input functions and best points.
// Every probe is a picture: slopes you turn, areas you weigh, curves you sketch, arrows you place.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, scramble, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2,
} from '../kit.ts';
import { angleDiff, clamp, normalize, dot, norm, dist, mulV, transpose, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type Box = readonly [number, number, number, number];
interface Ex { dash?: boolean; opacity?: number }
const P2 = (x: number, y: number): V2 => [x, y];
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const gridEl = (step = 1): El2 => ({ k: 'grid', step, role: 'fixed' });
const inBox = (p: V2, b: Box) => p[0] >= b[0] - 1e-9 && p[0] <= b[2] + 1e-9 && p[1] >= b[1] - 1e-9 && p[1] <= b[3] + 1e-9;
const clampV = (p: V2, b: Box, m = 0.5): V2 => [clamp(p[0], b[0] + m, b[2] - m), clamp(p[1], b[1] + m, b[3] - m)];
/** Split a polyline into the pieces that stay inside the box. */
function clipPts(pts: readonly V2[], b: Box, role: Role = 'given', width = 2.5, ex: Ex = {}): El2[] {
  const out: El2[] = [];
  let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, ex)); cur = []; };
  for (const p of pts) { if (Number.isFinite(p[0]) && Number.isFinite(p[1]) && inBox(p, b)) cur.push(p); else flush(); }
  flush();
  return out;
}
const sampleF = (f: (x: number) => number, x0: number, x1: number, N = 160): V2[] => Array.from({ length: N + 1 }, (_, k) => { const x = x0 + ((x1 - x0) * k) / N; return P2(x, f(x)); });
/** y = f(x) on [x0, x1], clipped to the box. */
const plot = (f: (x: number) => number, x0: number, x1: number, b: Box, role: Role = 'given', width = 2.5, ex: Ex = {}) => clipPts(sampleF(f, x0, x1), b, role, width, ex);
/** A parametric curve s ↦ f(s), clipped to the box. */
const plotP = (f: (s: number) => V2, s0: number, s1: number, b: Box, role: Role = 'given', width = 2, ex: Ex = {}, N = 120) =>
  clipPts(Array.from({ length: N + 1 }, (_, k) => f(s0 + ((s1 - s0) * k) / N)), b, role, width, ex);
/** A segment of slope m through p with total length 2L. */
const slopeSeg = (p: V2, m: number, L: number, role: Role = 'given', width = 2.5, ex: Ex = {}): El2 => {
  const d = normalize([1, m]);
  return seg([p[0] - d[0]! * L, p[1] - d[1]! * L], [p[0] + d[0]! * L, p[1] + d[1]! * L], role, width, ex);
};
/** Angle error between two undirected lines. */
const lineErr = (p: number, ang: number) => Math.min(angleDiff(p, ang), angleDiff(p, ang + PI));
/** Judge for the angle widget used as "turn a line": direction does not matter. */
const lineJudge = <I,>(slope: (i: I) => number, tol = 5 * DEG) => (p: number, i: I) => {
  const e = lineErr(p, Math.atan(slope(i)));
  return { ok: e <= tol, err: e };
};
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const sameOrder = (a: readonly number[], b: readonly number[]) => a.length === b.length && a.every((x, k) => x === b[k]);
/** Numeric derivative (central difference) — used only for hint drawing. */
const dnum = (f: (x: number) => number, x: number, h = 1e-4) => (f(x + h) - f(x - h)) / (2 * h);
/** Zeros of f on [a, b] by sign changes on a fine scan. */
function zerosOf(f: (x: number) => number, a: number, b: number, N = 600): number[] {
  const out: number[] = [];
  let px = a, pv = f(a);
  for (let k = 1; k <= N; k++) {
    const x = a + ((b - a) * k) / N, v = f(x);
    if (pv === 0) out.push(px); else if (pv * v < 0) out.push(px + ((x - px) * pv) / (pv - v));
    px = x; pv = v;
  }
  return out;
}
/** Simpson's rule. */
function simpson(f: (x: number) => number, a: number, b: number, N = 200): number {
  const h = (b - a) / N;
  let s = f(a) + f(b);
  for (let k = 1; k < N; k++) s += (k % 2 ? 4 : 2) * f(a + k * h);
  return (s * h) / 3;
}
const sgnWord = (x: number, pos: string, neg: string) => (x > 0 ? pos : neg);
/** Mini plot frame for picture-choice cards. */
const miniAxes = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string): El2[] => [
  arr([x0, y0], [x1, y0], 'fixed', 2), arr([x0, y0], [x0, y1], 'fixed', 2),
  txt([x1 - 0.2, y0 - 0.45], xl, 15, 'fixed'), txt([x0 - 0.45, y1 - 0.2], yl, 15, 'fixed'),
];

// ═════════════════════════ calculus.rate ═════════════════════════
interface CarI { knots: number[]; xs: number[]; slopes: number[]; j: number; tm: number }
const carPos = (i: CarI, t: number) => {
  for (let k = 0; k < 3; k++) if (t <= i.knots[k + 1]! + 1e-9) return i.xs[k]! + i.slopes[k]! * (t - i.knots[k]!);
  return i.xs[3]!;
};
const CAR_VIEW: Box = [-1.3, -1.3, 10.8, 7.2];
const carSpeed = defineProbe<CarI, number>({
  id: 'calculus.rate/car-speed', concept: 'calculus.rate', pattern: 'set-value', prompt: 'How fast is x changing at the mark?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const knots = [0, r.int(2, 4), r.int(6, 8), 10];
      const slopes = [0, 1, 2].map(() => r.pick([-1, -0.5, 0, 0.5, 1, 1.5]));
      const xs = [r.pick([0.5, 1, 1.5, 2, 3, 4])];
      for (let k = 0; k < 3; k++) xs.push(xs[k]! + slopes[k]! * (knots[k + 1]! - knots[k]!));
      const j = r.int(0, 2);
      if (xs.some((x) => x < 0.3 || x > 6.4) || slopes[j] === 0) continue;
      const len = knots[j + 1]! - knots[j]!;
      return { knots, xs, slopes, j, tm: knots[j]! + r.int(1, 2 * len - 1) / 2 };
    }
  },
  scene: (i) => {
    const P = P2(i.tm, carPos(i, i.tm));
    return scene2(CAR_VIEW, gridEl(),
      poly(i.knots.map((t, k) => P2(t, i.xs[k]!)), 'given', 3),
      seg([i.tm, 0], P, 'accent', 1.5, { dash: true }), pt(P, 'accent', 7),
      txt([i.tm, -0.8], `t = ${n(i.tm)}`, 15, 'accent'),
      txt([10.35, 0.4], 't (s)', 14, 'fixed'), txt([-0.6, 6.85], 'x (m)', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => i.slopes[i.j]!,
  reveal: (i) => {
    const P = P2(i.tm, carPos(i, i.tm)), s = i.slopes[i.j]!;
    return [slopeSeg(P, s, 2.4, 'truth', 3), truthText(clampV([P[0], P[1] + 1.1], CAR_VIEW), `slope ${n(s)} m/s`)];
  },
  hints: (i) => {
    const s = i.slopes[i.j]!, P = P2(i.tm, carPos(i, i.tm)), d = normalize([1, s]);
    const a = P2(i.knots[i.j]!, i.xs[i.j]!), b = P2(i.knots[i.j + 1]!, i.xs[i.j + 1]!);
    const off = s > 0 ? -0.55 : 0.55;
    return [
      [ring(P, 0.55)],
      [nudge(P, [P[0] + d[0]! * 1.7, P[1] + d[1]! * 1.7], s > 0 ? 'rising' : 'falling')],
      [poly([a, [b[0], a[1]], b], 'hint', 2.5), note(clampV([(a[0] + b[0]) / 2, a[1] + off], CAR_VIEW, 0.3), 'rise ÷ run', 14)],
      [note(clampV([(a[0] + b[0]) / 2, a[1] + 2.1 * off], CAR_VIEW, 0.3), `run ${n(b[0] - a[0])}`, 14),
        note(clampV([b[0] + 0.75, (a[1] + b[1]) / 2], CAR_VIEW, 0.6), `rise ${n(b[1] - a[1])}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.slopes[i.j]!) > 0.1 && Math.abs(p - carPos(i, i.tm)) < 0.26,
      hint: (i) => [note(clampV([i.tm, carPos(i, i.tm) + 1.6], CAR_VIEW), 'slope, not height')] },
    { test: (p, i) => Math.abs(p + i.slopes[i.j]!) < 0.1,
      hint: (i) => [note(clampV([i.tm, carPos(i, i.tm) + 1.6], CAR_VIEW), i.slopes[i.j]! > 0 ? 'rising → +' : 'falling → −')] },
  ],
});

interface SegsI { lens: number[]; slopes: number[]; shown: number[] }
const segsKnots = (i: SegsI) => {
  const ts = [0], xs = [0.5];
  i.lens.forEach((L, k) => { ts.push(ts[k]! + L); xs.push(xs[k]! + L * i.slopes[k]!); });
  return ts.map((t, k) => P2(t, xs[k]!));
};
const SEGS_VIEW: Box = [-1.2, -1.2, 10.2, 10.2];
const segsTruth = (i: SegsI) => [0, 1, 2].sort((a, b) => i.slopes[i.shown[a]!]! - i.slopes[i.shown[b]!]!);
const segsByRise = (i: SegsI) => [0, 1, 2].sort((a, b) => i.lens[i.shown[a]!]! * i.slopes[i.shown[a]!]! - i.lens[i.shown[b]!]! * i.slopes[i.shown[b]!]!);
const orderSegs = defineProbe<SegsI, number[]>({
  id: 'calculus.rate/order-parts', concept: 'calculus.rate', pattern: 'order-steps', prompt: 'Order the parts: slowest to fastest.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const lens = r.shuffle([2, 3, 4]), slopes = r.shuffle([0, 0.5, 1, 1.5]).slice(0, 3);
      if (0.5 + lens.reduce((s, L, k) => s + L * slopes[k]!, 0) > 9.3) continue;
      const shown = scramble(r, 3), i = { lens, slopes, shown };
      if (sameOrder(segsTruth(i), [0, 1, 2])) continue;
      return i;
    }
  },
  scene: (i) => {
    const K = segsKnots(i);
    return scene2(SEGS_VIEW, gridEl(), poly(K, 'given', 3),
      ...K.slice(1).map((b, k): El2 => {
        const a = K[k]!, nrm = normalize([-i.slopes[k]!, 1]);
        return txt([(a[0] + b[0]) / 2 + nrm[0]! * 0.6, (a[1] + b[1]) / 2 + nrm[1]! * 0.6], 'ABC'[k]!, 20, 'accent');
      }),
      txt([9.8, 0.4], 't (s)', 14, 'fixed'), txt([-0.6, 9.85], 'x (m)', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'order', tiles: i.shown.map((k) => 'ABC'[k]!) }),
  truth: segsTruth,
  reveal: (i) => {
    const K = segsKnots(i);
    return K.slice(1).map((b, k) => {
      const a = K[k]!, nrm = normalize([-i.slopes[k]!, 1]);
      return truthText([(a[0] + b[0]) / 2 - nrm[0]! * 0.75, (a[1] + b[1]) / 2 - nrm[1]! * 0.75], `slope ${n(i.slopes[k]!)}`, 15);
    });
  },
  hints: (i) => {
    const K = segsKnots(i), flat = i.slopes.indexOf(Math.min(...i.slopes));
    return [
      K.slice(1).map((b, k) => ring([(K[k]![0] + b[0]) / 2, (K[k]![1] + b[1]) / 2], 0.7)),
      [note([2.6, 9.4], 'steeper = faster')],
      [seg(K[flat]!, K[flat + 1]!, 'hint', 6), note([(K[flat]![0] + K[flat + 1]![0]) / 2, K[flat]![1] - 0.7], 'slowest', 14)],
      K.slice(1).map((b, k) => poly([K[k]!, [b[0], K[k]![1]], b], 'hint', 2)),
    ];
  },
  misconceptions: [{
    test: (p, i) => sameOrder(p, segsByRise(i)) && !sameOrder(segsByRise(i), segsTruth(i)),
    hint: () => [note([2.6, 8.6], 'steepness, not rise')],
  }],
});

// ═════════════════════════ calculus.limits ═════════════════════════
interface SecI { a: number; sg: number }
const SEC_Y0 = 1.6, SEC_K = 0.75;
const secY = (x: number) => SEC_Y0 + SEC_K * x * x;
const SEC_VIEW: Box = [-4.8, -1.7, 4.8, 7.2];
const SEC_BOX: Box = [-2.8, SEC_Y0 - 0.05, 2.8, 7.15];
const SEC_HS = [1, 0.5, 0.25];
/** A secant of f = x² from a to a + h, drawn in the plot (vertically scaled) and extended a little. */
const secant = (a: number, h: number, role: Role, width: number, ex: Ex = {}): El2 => {
  const p = P2(a, secY(a)), q = P2(a + h, secY(a + h)), d = normalize([q[0] - p[0], q[1] - p[1]]);
  const lo = h > 0 ? p : q, hi = h > 0 ? q : p, s = h > 0 ? 1 : -1;
  return seg([lo[0] - s * d[0]! * 0.6, lo[1] - s * d[1]! * 0.6], [hi[0] + s * d[0]! * 0.6, hi[1] + s * d[1]! * 0.6], role, width, ex);
};
const secantLimit = defineProbe<SecI, number>({
  id: 'calculus.limits/secant-settles', concept: 'calculus.limits', pattern: 'place-point', prompt: 'Where do the secant slopes settle?', difficulty: 2,
  generate: (r) => ({ a: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), sg: r.sign() }),
  scene: ({ a, sg }) => scene2(SEC_VIEW,
    seg([-2.8, SEC_Y0], [2.8, SEC_Y0], 'fixed', 1.5), seg([0, SEC_Y0], [0, 7.1], 'fixed', 1.5),
    ...plot(secY, -2.7, 2.7, SEC_BOX, 'given', 2.5), txt([-2.1, 6.6], 'f = x²', 18),
    ...SEC_HS.map((h, k) => secant(a, sg * h, 'given', 1.6, { opacity: [0.4, 0.65, 1][k]! })),
    ...SEC_HS.map((h) => pt([a + sg * h, secY(a + sg * h)], 'given', 4)),
    pt([a, secY(a)], 'accent', 7, 'P'),
    { k: 'numberline', from: -4, to: 4, step: 0.5, role: 'fixed' },
    ...SEC_HS.map((h, k): El2 => ({ k: 'point', at: [2 * a + sg * h, 0], role: 'given', size: 6, opacity: [0.4, 0.65, 1][k]! })),
    txt([2 * a + sg, 0.6], 'h = 1', 13), txt([2 * a + sg * 0.5, 1.05], 'h = ½', 13), txt([2 * a + sg * 0.25, 0.6], 'h = ¼', 13),
    txt([0, -1.3], 'secant slopes', 15, 'fixed')),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'numberline' }),
  truth: ({ a }) => 2 * a,
  reveal: ({ a }) => [slopeSeg([a, secY(a)], SEC_K * 2 * a, 1.8, 'truth', 3), truthPoint([2 * a, 0], 'limit')],
  hints: ({ a, sg }) => [
    [ring([a, secY(a)], 0.4)],
    [nudge([2 * a + sg * 1.2, 1.6], [2 * a + sg * 0.15, 1.6], 'h → 0')],
    [bracket(Math.min(2 * a + 0.2 * sg, 2 * a - 0.55 * sg), Math.max(2 * a + 0.2 * sg, 2 * a - 0.55 * sg), -0.85)],
    [secant(a, sg * 0.125, 'hint', 2), mark([2 * a + sg * 0.125, 0])],
  ],
  misconceptions: [
    { test: (p, { a, sg }) => Math.abs(p - (2 * a + 0.25 * sg)) < 0.13, hint: ({ a }) => [note([2 * a, 2.2], 'keep shrinking h')] },
    { test: (p, { a }) => Math.abs(p - a * a) < 0.13 && Math.abs(a * a - 2 * a) > 0.3, hint: ({ a }) => [note([2 * a, 2.2], 'slope, not height')] },
  ],
});

interface HoleI { a: number; L: number; c: number; m: number; d: number }
const holeF = (i: HoleI, x: number) => i.c * (x - i.a) ** 2 + i.m * (x - i.a) + i.L;
const HOLE_VIEW: Box = [-0.6, -1.0, 8.6, 6.9];
const HOLE_BOX: Box = [0, 0.1, 8, 6.7];
const HOLE_U = [-2, -1, -0.5, -0.25, 0.25, 0.5, 1, 2];
const holeLimit = defineProbe<HoleI, V2>({
  id: 'calculus.limits/hole', concept: 'calculus.limits', pattern: 'place-point', prompt: 'What height do the dots approach?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { a: r.pick([3, 3.5, 4, 4.5, 5]), L: r.pick([2, 2.5, 3, 3.5, 4]), c: r.pick([0.15, -0.15, 0.2, -0.2]), m: r.pick([-0.6, -0.3, 0.3, 0.6]), d: r.pick([-2, -1.5, 1.5, 2]) };
      if (i.L + i.d < 0.6 || i.L + i.d > 6) continue;
      if ([-2, 2].some((u) => holeF(i, i.a + u) < 0.4 || holeF(i, i.a + u) > 6.3)) continue;
      return i;
    }
  },
  scene: (i) => scene2(HOLE_VIEW, gridEl(),
    seg([i.a, 0], [i.a, 6.7], 'fixed', 1.2, { dash: true }), txt([i.a, -0.6], `x = ${n(i.a)}`, 14),
    ...plot((x) => holeF(i, x), 0, i.a - 0.12, HOLE_BOX), ...plot((x) => holeF(i, x), i.a + 0.12, 8, HOLE_BOX),
    { k: 'circle', c: [i.a, i.L], r: 0.12, role: 'given' },
    pt([i.a, i.L + i.d], 'given', 6, 'f(a)'),
    ...HOLE_U.map((u) => pt([i.a + u, holeF(i, i.a + u)], 'accent', Math.abs(u) > 0.6 ? 6 : 5))),
  widget: () => ({ k: 'point', start: [7.3, 6.2], snap: 0.25 }),
  truth: (i) => [i.a, i.L],
  judge: (p, i) => { const e = Math.max(Math.abs(p[0] - i.a), Math.abs(p[1] - i.L)); return { ok: e <= 0.3, err: e }; },
  reveal: (i) => [truthPoint([i.a, i.L], `limit ${n(i.L)}`)],
  hints: (i) => [
    [ring([i.a - 0.25, holeF(i, i.a - 0.25)], 0.3), ring([i.a + 0.25, holeF(i, i.a + 0.25)], 0.3)],
    [nudge([i.a - 1.6, holeF(i, i.a - 1.6) + 0.55], [i.a - 0.35, holeF(i, i.a - 0.35) + 0.55]),
      nudge([i.a + 1.6, holeF(i, i.a + 1.6) + 0.55], [i.a + 0.35, holeF(i, i.a + 0.35) + 0.55]), note(clampV([i.a, 6.4], HOLE_VIEW, 0.3), 'follow the dots')],
    [seg([i.a + 0.6, i.L - 0.8], [i.a + 0.6, i.L + 0.45], 'hint', 6)],
    [-0.125, -0.06, 0.06, 0.125].map((u) => mark([i.a + u, holeF(i, i.a + u)])),
  ],
  misconceptions: [{
    test: (p, i) => Math.abs(p[0] - i.a) <= 0.3 && Math.abs(p[1] - (i.L + i.d)) <= 0.3,
    hint: (i) => [note(clampV([i.a + 1.4, i.L + i.d + 0.5], HOLE_VIEW), 'approached, not f(a)')],
  }],
});

// ═════════════════════════ calculus.derivative ═════════════════════════
interface TanI { x0: number; y0: number; s: number; c2: number; c3: number }
const tanF = (i: TanI, x: number) => { const u = x - i.x0; return i.y0 + i.s * u + i.c2 * u * u + i.c3 * u * u * u; };
const TAN_VIEW: Box = [-4.5, -3.6, 4.5, 3.6];
const TAN_BOX: Box = [-4.4, -3.5, 4.4, 3.5];
const tangentLine = defineProbe<TanI, number>({
  id: 'calculus.derivative/tangent-line', concept: 'calculus.derivative', pattern: 'set-angle', prompt: 'Turn the line to just touch at P.', difficulty: 2,
  generate: (r) => ({ x0: r.pick([-1, 0, 1]), y0: r.pick([-0.5, 0, 0.5, 1]), s: r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), c2: r.pick([0.3, -0.3, 0.4, -0.4]), c3: r.pick([0, 0.08, -0.08]) }),
  scene: (i) => scene2(TAN_VIEW, gridEl(), ...plot((x) => tanF(i, x), -4.4, 4.4, TAN_BOX, 'given', 2.5), pt([i.x0, i.y0], 'accent', 7, 'P')),
  widget: (i) => ({ k: 'angle', center: [i.x0, i.y0], radius: 1.8, start: PI / 2 }),
  truth: (i) => Math.atan(i.s),
  judge: lineJudge((i: TanI) => i.s),
  reveal: (i) => [slopeSeg([i.x0, i.y0], i.s, 2.6, 'truth', 3), truthText(clampV([i.x0 + 1.4, i.y0 - 1.3 * Math.sign(i.s)], TAN_VIEW), `slope ${n(i.s)}`)],
  hints: (i) => {
    const P = P2(i.x0, i.y0), f = (x: number) => tanF(i, x);
    const mL = (i.y0 - f(i.x0 - 1.5)) / 1.5, mR = (f(i.x0 + 1.5) - i.y0) / 1.5, mS = (f(i.x0 + 0.3) - i.y0) / 0.3;
    return [
      [ring(P, 0.4)],
      [nudge(P, [i.x0 + 1.1, f(i.x0 + 1.1)], i.s > 0 ? 'uphill' : 'downhill')],
      [slopeSeg(P, mL, 2.2, 'hint', 2, { dash: true }), slopeSeg(P, mR, 2.2, 'hint', 2, { dash: true }), note(clampV([i.x0 - 2, i.y0 + 2.2], TAN_VIEW), 'between these')],
      [slopeSeg(P, mS, 2.6, 'hint', 2.5), note(clampV([i.x0 + 2.2, i.y0 + 1.5 * Math.sign(i.s) + 0.3], TAN_VIEW), 'h small')],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, Math.atan(i.s) + PI / 2) < 10 * DEG, hint: (i) => [note(clampV([i.x0, i.y0 + 2.4], TAN_VIEW), 'along the curve')] },
    { test: (p, i) => Math.abs(i.s) >= 1 && lineErr(p, 0) < 6 * DEG, hint: (i) => [note(clampV([i.x0, i.y0 + 2.4], TAN_VIEW), 'it tilts here')] },
  ],
});

interface MatchI { c: number; h: number; k: number; m: number }
const matchF = (i: MatchI, x: number) => i.c * (x - i.h) ** 2 + i.k;
const matchX = (i: MatchI) => i.h + i.m / (2 * i.c);
const MATCH_VIEW: Box = [-0.6, -1.3, 10.9, 6.9];
const MATCH_BOX: Box = [0, 0.15, 8, 6.75];
const matchSlope = defineProbe<MatchI, number>({
  id: 'calculus.derivative/match-slope', concept: 'calculus.derivative', pattern: 'place-point', prompt: 'Where does the curve have this slope?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const c = r.pick([0.25, 0.5, -0.25, -0.5]);
      const i = { c, h: r.pick([3, 3.5, 4, 4.5, 5]), k: c > 0 ? r.pick([0.5, 1, 1.5]) : r.pick([5, 5.5, 6]), m: r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]) };
      const x = matchX(i), y = matchF(i, x);
      if (x < 0.75 || x > 7.25 || y < 0.4 || y > 6.4) continue;
      return i;
    }
  },
  scene: (i) => scene2(MATCH_VIEW, gridEl(),
    { k: 'numberline', from: 0, to: 8, step: 0.5, role: 'fixed' },
    ...plot((x) => matchF(i, x), 0, 8, MATCH_BOX, 'given', 2.5),
    poly(rectPts(8.6, 4.3, 10.6, 6.6), 'fixed', 1.5, { closed: true }),
    slopeSeg([9.6, 5.65], i.m, 0.7, 'accent', 3), txt([9.6, 4.65], `slope ${n(i.m)}`, 15, 'accent')),
  widget: (i) => ({ k: 'value', min: 0, max: 8, step: 0.25, start: i.h, display: 'numberline' }),
  truth: matchX,
  reveal: (i) => { const x = matchX(i), y = matchF(i, x); return [slopeSeg([x, y], i.m, 1.6, 'truth', 3), seg([x, 0], [x, y], 'truth', 1.5, { dash: true }), truthPoint([x, 0], n(x))]; },
  hints: (i) => {
    const x = matchX(i), side = Math.sign(x - i.h), x1 = x - side, dx1 = 2 * i.c * (x1 - i.h);
    return [
      [ring([9.6, 5.5], 1.1)],
      [nudge([i.h, matchF(i, i.h) + (i.c > 0 ? -0.5 : 0.5)], [i.h + side * 1.6, matchF(i, i.h) + (i.c > 0 ? -0.5 : 0.5)], 'this side')],
      [bracket(side > 0 ? x - 0.75 : x - 0.5, side > 0 ? x + 0.5 : x + 0.75, 0.45)],
      [slopeSeg([x1, matchF(i, x1)], dx1, 0.9, 'hint', 2.5), note(clampV([x1, matchF(i, x1) + (i.c > 0 ? 0.8 : -0.8)], MATCH_VIEW), `slope ${n(dx1)}`, 14)],
    ];
  },
  misconceptions: [{
    test: (p, i) => Math.abs(p - (i.h - i.m / (2 * i.c))) < 0.13,
    hint: (i) => [note([i.h, i.c > 0 ? 6.2 : 0.8], i.m > 0 ? 'uphill side' : 'downhill side')],
  }],
});

// ═════════════════════════ calculus.derivative-rules ═════════════════════════
const POLYS: { f: (x: number) => number; d: (x: number) => number; name: string; x0: number; x1: number }[] = [
  { f: (x) => (x * x) / 2, d: (x) => x, name: 'f = x²/2', x0: -3, x1: 3 },
  { f: (x) => (x * x) / 2 - x, d: (x) => x - 1, name: 'f = x²/2 − x', x0: -2, x1: 4 },
  { f: (x) => 2 - (x * x) / 2, d: (x) => -x, name: 'f = 2 − x²/2', x0: -3, x1: 3 },
  { f: (x) => (x * x * x) / 6 - x, d: (x) => (x * x) / 2 - 1, name: 'f = x³/6 − x', x0: -3, x1: 3 },
  { f: (x) => (x * x) / 4 + x / 2, d: (x) => x / 2 + 0.5, name: 'f = x²/4 + x/2', x0: -3, x1: 3 },
];
const SK_N = 25;
const polyView = (k: number): Box => [POLYS[k]!.x0 - 0.7, -3.8, POLYS[k]!.x1 + 0.7, 5.1];
const sketchDerivative = defineProbe<{ k: number }, number[]>({
  id: 'calculus.derivative-rules/sketch-slope', concept: 'calculus.derivative-rules', pattern: 'sketch-curve', prompt: 'Sketch the slope graph of f.', difficulty: 2,
  generate: (r) => ({ k: r.int(0, POLYS.length - 1) }),
  scene: ({ k }) => {
    const F = POLYS[k]!, V = polyView(k);
    return scene2(V, gridEl(), ...plot(F.f, F.x0, F.x1, [V[0], -3.7, V[2], 5], 'given', 3), txt([(F.x0 + F.x1) / 2, 4.6], F.name, 18));
  },
  widget: ({ k }) => ({ k: 'sketch', from: POLYS[k]!.x0, to: POLYS[k]!.x1, samples: SK_N, yMin: -3.5, yMax: 4.5 }),
  truth: ({ k }) => xsOf(POLYS[k]!.x0, POLYS[k]!.x1, SK_N).map(POLYS[k]!.d),
  tolerance: 0.8,
  reveal: ({ k }) => { const F = POLYS[k]!; return [...plot(F.d, F.x0, F.x1, [F.x0 - 1, -3.7, F.x1 + 1, 5], 'truth', 3), truthText([F.x1 - 0.4, F.d(F.x1 - 0.4) + 0.5 > 4.5 ? 3.9 : F.d(F.x1 - 0.4) + 0.5], 'f′')]; },
  hints: ({ k }) => {
    const F = POLYS[k]!, V = polyView(k), z = zerosOf(F.d, F.x0, F.x1), xl = F.x0 + 1, xr = F.x1 - 1;
    const stub = (x: number) => slopeSeg([x, F.f(x)], F.d(x), 0.7, 'hint', 3);
    return [
      [...z.map((x) => ring([x, F.f(x)], 0.4)), note(clampV([z[0] ?? 0, F.f(z[0] ?? 0) + 0.9], V), 'flat: slope 0', 14)],
      [stub(xl), stub(xr), note(clampV([xl, F.f(xl) + 0.8], V), F.d(xl) < 0 ? 'f′ < 0' : 'f′ > 0', 14), note(clampV([xr, F.f(xr) + 0.8], V), F.d(xr) < 0 ? 'f′ < 0' : 'f′ > 0', 14)],
      z.map((x) => mark([x, 0], 'f′ = 0')),
      [note(clampV([xl, F.f(xl) - 0.8], V), `slope ${n(F.d(xl))}`, 14), note(clampV([xr, F.f(xr) - 0.8], V), `slope ${n(F.d(xr))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => rms(p, xsOf(POLYS[k]!.x0, POLYS[k]!.x1, SK_N).map(POLYS[k]!.f)) <= 0.8, hint: ({ k }) => [note([(POLYS[k]!.x0 + POLYS[k]!.x1) / 2, 3.9], 'slope, not height')] },
    { test: (p, { k }) => rms(p, xsOf(POLYS[k]!.x0, POLYS[k]!.x1, SK_N).map((x) => -POLYS[k]!.d(x))) <= 0.8, hint: ({ k }) => [note([(POLYS[k]!.x0 + POLYS[k]!.x1) / 2, 3.9], 'uphill → positive')] },
  ],
});

interface SumI { x0: number; m: number; c: number }
const SUM_VIEW: Box = [-3.8, -3.8, 3.8, 5];
const SUM_BOX: Box = [-3.7, -3.7, 3.7, 4.9];
const sumF = (x: number) => (x * x) / 2;
/** Where a curve can carry its name: the first x (from the right) whose point is well inside the box. */
const labelSpot = (f: (x: number) => number, xs: number[], b: Box): V2 => {
  for (const x of xs) { const y = f(x); if (y > b[1] + 0.5 && y < b[3] - 0.5) return [x, y]; }
  return [xs[0]!, clamp(f(xs[0]!), b[1] + 0.5, b[3] - 0.5)];
};
const sumRule = defineProbe<SumI, number>({
  id: 'calculus.derivative-rules/sum-slopes', concept: 'calculus.derivative-rules', pattern: 'set-angle', prompt: 'Turn the line to touch f + g.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const x0 = r.pick([-2, -1, 1, 2]), m = r.pick([-2, -1.5, -1, 1, 1.5, 2]), c = r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]);
      const s = x0 + m, F = sumF(x0), G = m * x0 + c, H = F + G;
      if (Math.abs(s) > 2.5 || Math.abs(G) < 1.2 || H < -2.5 || H > 3.8 || G < -3 || G > 3.8) continue;
      if (Math.abs(H - F) < 1 || Math.abs(H - G) < 1 || Math.abs(F - G) < 1) continue;
      if (lineErr(Math.atan(s), Math.atan(x0 * m)) < 12 * DEG) continue;
      return { x0, m, c };
    }
  },
  scene: ({ x0, m, c }) => {
    const g = (x: number) => m * x + c, h = (x: number) => sumF(x) + g(x);
    const lf = labelSpot(sumF, [3.4, 3, 2.6, -3.4], SUM_BOX), lg = labelSpot(g, [-3.4, -3, 3.4], SUM_BOX), lh = labelSpot(h, [3.3, 2.9, -3.3, -2.9], SUM_BOX);
    return scene2(SUM_VIEW, gridEl(),
      ...plot(sumF, -3.7, 3.7, SUM_BOX, 'given', 2.5), ...plot(g, -3.7, 3.7, SUM_BOX, 'y', 2.5), ...plot(h, -3.7, 3.7, SUM_BOX, 'accent', 3),
      txt([lf[0] + 0.25, lf[1] + 0.35], 'f', 18), txt([lg[0] + 0.3, lg[1] + 0.4], 'g', 18, 'y'), txt([lh[0] - 0.4, lh[1] + 0.35], 'f + g', 18, 'accent'),
      slopeSeg([x0, sumF(x0)], x0, 0.8, 'given', 4), txt([x0 + 1.25, sumF(x0) - 0.15], `slope ${n(x0)}`, 13),
      slopeSeg([x0, g(x0)], m, 0.8, 'y', 4), txt([x0 + 1.25, g(x0) - 0.15], `slope ${n(m)}`, 13, 'y'),
      pt([x0, h(x0)], 'accent', 7));
  },
  widget: ({ x0, m, c }) => ({ k: 'angle', center: [x0, sumF(x0) + m * x0 + c], radius: 1.5, start: PI / 2 }),
  truth: ({ x0, m }) => Math.atan(x0 + m),
  judge: lineJudge((i: SumI) => i.x0 + i.m),
  reveal: ({ x0, m, c }) => { const Q = P2(x0, sumF(x0) + m * x0 + c); return [slopeSeg(Q, x0 + m, 2, 'truth', 3), truthText(clampV([Q[0] - 1.3, Q[1] + 0.9], SUM_VIEW), `${n(x0)} + ${n(m)} = ${n(x0 + m)}`, 16)]; },
  hints: ({ x0, m, c }) => {
    const Q = P2(x0, sumF(x0) + m * x0 + c), s = x0 + m;
    return [
      [ring([x0, sumF(x0)], 0.5), ring([x0, m * x0 + c], 0.5)],
      [note(clampV([Q[0] - 1.3, Q[1] + 0.9], SUM_VIEW), 'slopes add')],
      [slopeSeg(Q, s - 0.75, 1.6, 'hint', 2, { dash: true }), slopeSeg(Q, s + 0.5, 1.6, 'hint', 2, { dash: true })],
      [slopeSeg(Q, x0, 1.3, 'hint', 2.5), note(clampV([Q[0] + 1.6, Q[1] - 0.6], SUM_VIEW), `then tilt ${n(m)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, Math.atan(i.x0 * i.m)) < 6 * DEG, hint: (i) => [note(clampV([i.x0, 4.4], SUM_VIEW), 'add, don’t multiply')] },
    { test: (p, i) => lineErr(p, Math.atan(i.x0)) < 5 * DEG || lineErr(p, Math.atan(i.m)) < 5 * DEG, hint: (i) => [note(clampV([i.x0, 4.4], SUM_VIEW), 'both slopes count')] },
  ],
});

// ═════════════════════════ calculus.chain-rule ═════════════════════════
interface GearI { w: number; r1: number; r2: number }
const GEAR_COMBOS: [number, number][] = [[2, 1.5], [1.5, 2], [2, 0.5], [0.5, 2], [0.5, 3], [3, 0.5], [2, 2]];
function gearLayout({ r1, r2 }: GearI) {
  const rel = [1, 1 / r1, 1 / (r1 * r2)], k = 2.2 / Math.max(...rel), R = rel.map((x) => x * k);
  const xs = [0, R[0]! + R[1]!, R[0]! + 2 * R[1]! + R[2]!], mid = (xs[2]! + R[2]! - R[0]!) / 2;
  return { R, xs: xs.map((x) => x - mid) };
}
function gear(c: V2, R: number, phase: number, role: Role): El2[] {
  const N = Math.max(8, Math.round(R * 9));
  const teeth = Array.from({ length: N }, (_, k): El2 => {
    const a = phase + (2 * PI * k) / N;
    return seg([c[0] + (R - 0.05) * Math.cos(a), c[1] + (R - 0.05) * Math.sin(a)], [c[0] + (R + 0.13) * Math.cos(a), c[1] + (R + 0.13) * Math.sin(a)], role, 4);
  });
  const spokes = [0, 1, 2].map((k): El2 => { const a = phase + (2 * PI * k) / 3; return seg(c, [c[0] + 0.75 * R * Math.cos(a), c[1] + 0.75 * R * Math.sin(a)], role, 3); });
  return [{ k: 'circle', c, r: R - 0.05, role }, ...teeth, ...spokes, pt(c, role, 4)];
}
const GEAR_VIEW: Box = [-6.3, -3.7, 6.3, 3.4];
const gearChain = defineProbe<GearI, number>({
  id: 'calculus.chain-rule/gears', concept: 'calculus.chain-rule', pattern: 'set-value', prompt: 'How fast does gear C spin?', difficulty: 2,
  cause: 2.5,
  generate: (r) => { const [r1, r2] = r.pick(GEAR_COMBOS); return { w: r.pick([1, 2, 3]), r1, r2 }; },
  scene: (i, t) => {
    const { R, xs } = gearLayout(i), sp = [i.w, i.w * i.r1, i.w * i.r1 * i.r2], top = Math.max(...R) + 0.6;
    return scene2(GEAR_VIEW,
      ...[0, 1, 2].flatMap((k) => gear([xs[k]!, 0], R[k]!, (k % 2 ? -1 : 1) * sp[k]! * t * 1.6 + k * 0.3, k === 2 ? 'accent' : 'given')),
      ...[0, 1, 2].map((k) => txt([xs[k]!, -R[k]! - 0.5], 'ABC'[k]!, 18, k === 2 ? 'accent' : 'given')),
      txt([xs[0]!, -R[0]! - 1.05], `${i.w} turn/s`, 15), txt([xs[2]!, -R[2]! - 1.05], '? turn/s', 15, 'accent'),
      txt([xs[0]! + R[0]!, top], `×${n(i.r1)}`, 18, 'fixed'), txt([xs[1]! + R[1]!, top], `×${n(i.r2)}`, 18, 'fixed'),
      seg([xs[0]! + R[0]!, top - 0.3], [xs[0]! + R[0]!, 0.25], 'fixed', 1, { dash: true }), seg([xs[1]! + R[1]!, top - 0.3], [xs[1]! + R[1]!, 0.25], 'fixed', 1, { dash: true }));
  },
  widget: () => ({ k: 'value', min: 0, max: 15, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ w, r1, r2 }) => w * r1 * r2,
  reveal: (i) => { const { R, xs } = gearLayout(i); return [truthText([xs[2]!, -R[2]! - 1.6 < -3.5 ? -3.4 : -R[2]! - 1.6], `${i.w} × ${n(i.r1)} × ${n(i.r2)} = ${n(i.w * i.r1 * i.r2)}`, 17)]; },
  hints: (i) => {
    const { R, xs } = gearLayout(i), t = i.w * i.r1 * i.r2, lo = Math.max(0, t - 1.5), hi = t + 1;
    return [
      [ring([xs[2]!, 0], R[2]! + 0.35)],
      [note([0, -3.35], 'each mesh multiplies')],
      [note([0, 3.0], `between ${n(lo)} and ${n(hi)}`)],
      [note([xs[1]!, -R[1]! - 1.05], `B: ${n(i.w * i.r1)} turn/s`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { w, r1, r2 }) => p !== w * r1 * r2 && (p === w + r1 + r2 || p === w * (r1 + r2) || p === r1 + r2), hint: () => [note([0, 3.0], 'rates multiply')] },
    { test: (p, { w, r1, r2 }) => p !== w * r1 * r2 && p === w * r1, hint: () => [note([0, 3.0], 'one more mesh')] },
  ],
});

interface StretchI { x0: number; g1: number; f1: number; u0: number; y0: number }
const ST_VIEW: Box = [-9.6, -1.5, 9.6, 6.1];
const stretchChain = defineProbe<StretchI, number>({
  id: 'calculus.chain-rule/stretch-lines', concept: 'calculus.chain-rule', pattern: 'place-point', prompt: 'Where does the step end on y?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const g1 = r.pick([2, 3, 0.5, -2]), f1 = r.pick([2, 1.5, -1, -2, 0.5, 3]), p = g1 * f1;
      if (Math.abs(p) < 1 || Math.abs(p) > 6 || !Number.isInteger(p * 2)) continue;
      const x0 = r.int(-4, 3), u0 = r.int(-3, 3);
      if (u0 + g1 < -7 || u0 + g1 > 7) continue;
      const y0 = r.int(Math.max(-6, Math.ceil(-7 - p)), Math.min(6, Math.floor(7 - p)));
      return { x0, g1, f1, u0, y0 };
    }
  },
  scene: ({ x0, g1, f1, u0, y0 }) => scene2(ST_VIEW,
    { k: 'numberline', from: -8, to: 8, step: 1, y: 5, role: 'fixed' }, { k: 'numberline', from: -8, to: 8, step: 1, y: 2.6, role: 'fixed' }, { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' },
    txt([-9.1, 5], 'x', 20), txt([-9.1, 2.6], 'u', 20), txt([-9.1, 0], 'y', 20),
    txt([-6.4, 5.65], 'x', 14, 'fixed'), txt([-6.4, 3.25], 'u = g(x)', 14, 'fixed'), txt([-6.4, 0.65], 'y = f(u)', 14, 'fixed'),
    { k: 'interval', a: x0, b: x0 + 1, y: 5, role: 'accent' },
    { k: 'interval', a: Math.min(u0, u0 + g1), b: Math.max(u0, u0 + g1), y: 2.6, role: 'given' },
    seg([x0, 5], [u0, 2.6], 'fixed', 1.2, { dash: true }), seg([x0 + 1, 5], [u0 + g1, 2.6], 'fixed', 1.2, { dash: true }),
    seg([u0, 2.6], [y0, 0], 'fixed', 1.2, { dash: true }), pt([y0, 0], 'given', 7),
    txt([8.7, 3.8], `×${n(g1)}`, 18, 'accent'), txt([8.7, 1.3], `×${n(f1)}`, 18, 'accent')),
  widget: ({ y0 }) => ({ k: 'value', min: -8, max: 8, step: 0.5, start: y0, display: 'numberline' }),
  truth: ({ y0, g1, f1 }) => y0 + g1 * f1,
  reveal: ({ u0, g1, f1, y0 }) => [{ k: 'interval', a: Math.min(y0, y0 + g1 * f1), b: Math.max(y0, y0 + g1 * f1), y: 0, role: 'truth' }, seg([u0 + g1, 2.6], [y0 + g1 * f1, 0], 'truth', 1.5, { dash: true }), truthPoint([y0 + g1 * f1, 0], `×${n(g1 * f1)}`)],
  hints: ({ u0, g1, f1, y0 }) => {
    const t = y0 + g1 * f1, dir = Math.sign(g1 * f1);
    return [
      [ring([u0 + g1 / 2, 2.6], Math.abs(g1) / 2 + 0.4)],
      [nudge([y0, 1.1], [y0 + dir * 2, 1.1], dir > 0 ? 'right' : 'left')],
      [bracket(dir > 0 ? t - 1.5 : t - 0.5, dir > 0 ? t + 0.5 : t + 1.5, -0.8)],
      Number.isInteger(g1) && g1 > 0 ? hopsHint(y0, f1, g1) : [note([y0, 1.6], `${n(g1)} × ${n(f1)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { y0, g1, f1 }) => p !== y0 + g1 * f1 && p === y0 + g1 + f1, hint: ({ y0 }) => [note([y0, 1.7], 'stretches multiply')] },
    { test: (p, { y0, g1, f1 }) => p !== y0 + g1 * f1 && p === y0 + f1, hint: ({ y0, g1 }) => [note([y0, 1.7], `u moved ${n(g1)}`)] },
    { test: (p, { y0, g1, f1 }) => p === y0 - g1 * f1, hint: ({ y0 }) => [note([y0, 1.7], 'watch the flip')] },
  ],
});
/** k hops of size `step` from a along y = 0, in amber. */
function hopsHint(a: number, step: number, k: number): El2[] {
  return Array.from({ length: k }, (_, j): El2 => ({
    k: 'param', role: 'hint', width: 2.5, from: 0, to: 1,
    f: (s) => [a + step * (j + s), 0.7 * 4 * s * (1 - s) + 0.05],
  }));
}

// ═════════════════════════ calculus.trig-derivatives ═════════════════════════
interface CircI { k: number; w: number }
const CIRC_VIEW: Box = [-4.2, -3.6, 4.2, 3.6];
const circP = ({ k }: CircI): V2 => [2 * Math.cos(k * 30 * DEG), 2 * Math.sin(k * 30 * DEG)];
const circV = ({ k, w }: CircI): V2 => [-2 * w * Math.sin(k * 30 * DEG), 2 * w * Math.cos(k * 30 * DEG)];
const circleVelocity = defineProbe<CircI, V2>({
  id: 'calculus.trig-derivatives/circle-velocity', concept: 'calculus.trig-derivatives', pattern: 'place-vector', prompt: 'Draw the point’s velocity arrow.', difficulty: 2,
  generate: (r) => ({ k: r.pick([1, 2, 4, 5, 7, 8, 10, 11]), w: r.sign() }),
  scene: (i) => {
    const th = i.k * 30 * DEG, a0 = th + i.w * 0.25, a1 = th + i.w * 0.85, R2 = 2.55;
    return scene2(CIRC_VIEW, gridEl(), { k: 'circle', c: [0, 0], r: 2, role: 'fixed' }, pt([0, 0], 'fixed', 4),
      { k: 'arc', c: [0, 0], r: R2, a0, a1, role: 'given' },
      arr([R2 * Math.cos(a1 - i.w * 0.05), R2 * Math.sin(a1 - i.w * 0.05)], [R2 * Math.cos(a1 + i.w * 0.04), R2 * Math.sin(a1 + i.w * 0.04)], 'given', 2.5),
      txt([3.15 * Math.cos(a1), 3.15 * Math.sin(a1)], i.w > 0 ? '1 rad/s ↺' : '1 rad/s ↻', 15),
      txt([0, -2.35], 'R = 2', 14, 'fixed'), pt(circP(i), 'accent', 7, `θ = ${i.k * 30}°`));
  },
  widget: (i) => { const P = circP(i); return { k: 'vector', from: P, start: [P[0] * 0.75, P[1] * 0.75], snap: 0.1 }; },
  truth: (i) => { const P = circP(i), v = circV(i); return [P[0] + v[0], P[1] + v[1]]; },
  tolerance: 0.3,
  reveal: (i) => { const P = circP(i), v = circV(i); return [truthArrow(P, [P[0] + v[0], P[1] + v[1]], 'v')]; },
  hints: (i) => {
    const P = circP(i), v = circV(i), th = i.k * 30 * DEG;
    return [
      [ring(P, 0.45)],
      [nudge(P, [2 * Math.cos(th + i.w * 0.55), 2 * Math.sin(th + i.w * 0.55)], i.w > 0 ? 'counter-clockwise' : 'clockwise')],
      [seg([0, 0], P, 'hint', 2.5), note([P[0] * 0.5 - 0.5 * Math.sin(th), P[1] * 0.5 + 0.5 * Math.cos(th)], '⊥ radius', 14)],
      [arr(P, [P[0] + v[0], P[1]], 'hint', 2.5, `x′ = ${n(v[0])}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const P = circP(i); return dist(p, [P[0] * 2, P[1] * 2]) < 0.45; }, hint: () => [note([0, 3.2], 'along the path')] },
    { test: (p, i) => { const P = circP(i), v = circV(i); return dist(p, [P[0] - v[0], P[1] - v[1]]) < 0.45; }, hint: (i) => [note([0, 3.2], i.w > 0 ? 'turns counter-clockwise' : 'turns clockwise')] },
    { test: (p, i) => { const P = circP(i), v = circV(i); return dist(p, [P[0] + v[0] / 2, P[1] + v[1] / 2]) < 0.3; }, hint: () => [note([0, 3.2], 'speed = R·ω')] },
  ],
});

interface WaveI { cosine: boolean; A: number }
const waveF = ({ cosine, A }: WaveI) => (t: number) => A * (cosine ? Math.cos(t) : Math.sin(t));
const waveD = ({ cosine, A }: WaveI) => (t: number) => A * (cosine ? -Math.sin(t) : Math.cos(t));
const WAVE_VIEW: Box = [-0.55, -2.55, 6.85, 2.65];
const WAVE_N = 25;
const sketchWaveSlope = defineProbe<WaveI, number[]>({
  id: 'calculus.trig-derivatives/sketch-slope', concept: 'calculus.trig-derivatives', pattern: 'sketch-curve', prompt: 'Sketch the slope of this wave.', difficulty: 2,
  generate: (r) => ({ cosine: r.int(0, 1) === 1, A: r.pick([1, 1.5]) }),
  scene: (i) => scene2(WAVE_VIEW,
    ...[-2, -1, 1, 2].map((y) => seg([0, y], [2 * PI, y], 'fixed', 1, { opacity: 0.35 })),
    ...[1, 2, 3, 4].map((k) => seg([(k * PI) / 2, -2.2], [(k * PI) / 2, 2.2], 'fixed', 1, { opacity: 0.35 })),
    arr([0, 0], [2 * PI + 0.35, 0], 'fixed', 1.5), arr([0, -2.3], [0, 2.4], 'fixed', 1.5),
    ...['π/2', 'π', '3π/2', '2π'].map((s, k) => txt([((k + 1) * PI) / 2, -0.3], s, 13, 'fixed')),
    ...[-2, -1, 1, 2].map((y) => txt([-0.28, y], n(y), 12, 'fixed')),
    ...plot(waveF(i), 0, 2 * PI, [-1, -2.5, 7, 2.5], 'given', 3),
    txt([1.1, 2.3], `f = ${i.A === 1 ? '' : n(i.A) + ' '}${i.cosine ? 'cos' : 'sin'} t`, 16)),
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: WAVE_N, yMin: -2.2, yMax: 2.2 }),
  truth: (i) => xsOf(0, 2 * PI, WAVE_N).map(waveD(i)),
  reveal: (i) => [...plot(waveD(i), 0, 2 * PI, [-1, -2.5, 7, 2.5], 'truth', 3), truthText([2 * PI + 0.3, waveD(i)(2 * PI) + 0.4], 'f′')],
  hints: (i) => {
    const flat = i.cosine ? [0, PI, 2 * PI] : [PI / 2, (3 * PI) / 2], steep = i.cosine ? [PI / 2, (3 * PI) / 2] : [0, PI, 2 * PI], f = waveF(i), d = waveD(i);
    return [
      [...flat.map((t) => ring([t, f(t)], 0.35)), note([flat[0]! + 0.5, f(flat[0]!) > 0 ? 1.95 : -1.95], 'slope 0', 13)],
      steep.map((t) => nudge([t - 0.35, f(t) - 0.35 * d(t)], [t + 0.35, f(t) + 0.35 * d(t)], d(t) > 0 ? 'steep up' : 'steep down')),
      flat.map((t) => mark([t, 0])),
      steep.map((t) => mark([t, d(t)])),
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, 2 * PI, WAVE_N).map(waveF(i))) <= 0.5, hint: () => [note([PI, 2.35], 'slope, not height')] },
    { test: (p, i) => rms(p, xsOf(0, 2 * PI, WAVE_N).map((t) => -waveD(i)(t))) <= 0.5, hint: () => [note([PI, 2.35], 'rising → positive')] },
  ],
});
