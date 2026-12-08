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
/** Small tick numbers along the axes (the grid itself carries none). */
const axisNums = (xs: number[], ys: number[], size = 12): El2[] => [
  ...xs.map((x) => txt([x, -0.32], n(x), size, 'fixed')), ...ys.map((y) => txt([-0.3, y], n(y), size, 'fixed')),
];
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
/** The learner's line through P at angle ang, drawn both ways (an angle widget only shows a ray). */
const liveLine = (P: V2, ang: number, L = 2.5): El2 => seg([P[0] - L * Math.cos(ang), P[1] - L * Math.sin(ang)], [P[0] + L * Math.cos(ang), P[1] + L * Math.sin(ang)], 'accent', 2);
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
    return scene2(CAR_VIEW, gridEl(), ...axisNums([2, 4, 6, 8, 10], [1, 2, 3, 4, 5, 6]),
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
  return seg([lo[0] - s * d[0]! * 0.5, lo[1] - s * d[1]! * 0.5], [hi[0] + s * d[0]! * 1.4, hi[1] + s * d[1]! * 1.4], role, width, ex);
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
    ...(['h = 1', '½', '¼'] as const).map((s, k) => txt([2 * a + sg * ([1.35, 0.56, 0.2] as const)[k]!, 0.55], sg < 0 ? s.replace(/([1½¼])/, '−$1') : s, 13)),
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

/** fa: where the filled f(a) dot sits — 0 above/below the limit by d, 1 on the limit (continuous), 2 no dot (f(a) undefined). */
interface HoleI { a: number; L: number; c: number; m: number; d: number; fa: number }
const holeF = (i: HoleI, x: number) => i.c * (x - i.a) ** 2 + i.m * (x - i.a) + i.L;
const HOLE_VIEW: Box = [-0.75, -1.0, 8.6, 6.9];
const HOLE_BOX: Box = [0, 0.1, 8, 6.7];
const HOLE_U = [-2, -1, -0.5, -0.25, 0.25, 0.5, 1, 2];
const HOLE_GAP = 0.6;
const holeDot = (i: HoleI): V2 | null => (i.fa === 2 ? null : [i.a, i.fa === 1 ? i.L : i.L + i.d]);
const holeLimit = defineProbe<HoleI, V2>({
  id: 'calculus.limits/hole', concept: 'calculus.limits', pattern: 'place-point', prompt: 'What height do the dots approach?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const k = r.int(0, 5), fa = k < 4 ? 0 : k - 3;
      const i = { a: r.pick([3, 3.5, 4, 4.5, 5]), L: r.pick([2, 2.5, 3, 3.5, 4]), c: r.pick([0.15, -0.15, 0.2, -0.2]), m: r.pick([-0.6, -0.3, 0.3, 0.6]), d: fa === 0 ? r.pick([-2, -1.5, 1.5, 2]) : 0, fa };
      if (i.L + i.d < 0.6 || i.L + i.d > 6) continue;
      if ([-2, 2].some((u) => holeF(i, i.a + u) < 0.4 || holeF(i, i.a + u) > 6.3)) continue;
      return i;
    }
  },
  scene: (i) => {
    const dot = holeDot(i);
    return scene2(HOLE_VIEW, gridEl(), ...[1, 2, 3, 4, 5, 6].map((y) => txt([-0.38, y], String(y), 12, 'fixed')),
      seg([i.a, 0], [i.a, 6.7], 'fixed', 1.2, { dash: true }), txt([i.a, -0.6], `x = ${n(i.a)}`, 14),
      ...plot((x) => holeF(i, x), 0, i.a - HOLE_GAP, HOLE_BOX), ...plot((x) => holeF(i, x), i.a + HOLE_GAP, 8, HOLE_BOX),
      dot && pt(dot, 'given', 6), dot && txt([i.a - 0.7, dot[1] + (holeF(i, i.a - 0.7) > dot[1] ? -0.4 : 0.4)], 'f(a)', 13),
      ...HOLE_U.map((u) => pt([i.a + u, holeF(i, i.a + u)], 'accent', Math.abs(u) > 0.6 ? 6 : 5)));
  },
  widget: () => ({ k: 'point', start: [7.3, 6.2], snap: 0.25 }),
  truth: (i) => [i.a, i.L],
  judge: (p, i) => { const e = Math.max(Math.abs(p[0] - i.a), Math.abs(p[1] - i.L)); return { ok: e <= 0.3, err: e }; },
  reveal: (i) => [
    ...plot((x) => holeF(i, x), i.a - HOLE_GAP, i.a + HOLE_GAP, HOLE_BOX, 'truth', 2.5),
    i.fa === 1 ? truthPoint([i.a, i.L]) : { k: 'circle', c: [i.a, i.L], r: 0.13, role: 'truth', width: 2.5 },
    truthText(clampV([i.a + 1.5, i.L + (i.fa === 0 && i.d > 0 ? -0.7 : 0.75)], HOLE_VIEW, 0.4), `limit ${n(i.L)}`, 16),
  ],
  hints: (i) => [
    [ring([i.a - 0.25, holeF(i, i.a - 0.25)], 0.3), ring([i.a + 0.25, holeF(i, i.a + 0.25)], 0.3)],
    [nudge([i.a - 1.6, holeF(i, i.a - 1.6) + 0.55], [i.a - 0.35, holeF(i, i.a - 0.35) + 0.55]),
      nudge([i.a + 1.6, holeF(i, i.a + 1.6) + 0.55], [i.a + 0.35, holeF(i, i.a + 0.35) + 0.55]), note(clampV([i.a, 6.4], HOLE_VIEW, 0.3), 'follow the dots')],
    [seg([i.a + 0.6, i.L - 0.8], [i.a + 0.6, i.L + 0.45], 'hint', 6)],
    [-0.125, -0.06, 0.06, 0.125].map((u) => mark([i.a + u, holeF(i, i.a + u)])),
  ],
  misconceptions: [{
    test: (p, i) => i.fa === 0 && Math.abs(p[0] - i.a) <= 0.3 && Math.abs(p[1] - (i.L + i.d)) <= 0.3,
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
  live: (i, p) => [liveLine([i.x0, i.y0], p, 3)],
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
  tolerance: 0.25,
  live: (i, p) => [slopeSeg([p, matchF(i, p)], 2 * i.c * (p - i.h), 0.9, 'accent', 2.5)],
  reveal: (i) => { const x = matchX(i), y = matchF(i, x); return [slopeSeg([x, y], i.m, 1.6, 'truth', 3), seg([x, 0], [x, y], 'truth', 1.5, { dash: true }), truthPoint([x, 0], n(x))]; },
  hints: (i) => {
    const x = matchX(i), side = Math.sign(x - i.h), up = i.c > 0 ? 0.75 : -0.75;
    const stub = (xx: number): El2[] => { const m = 2 * i.c * (xx - i.h); return [slopeSeg([xx, matchF(i, xx)], m, 0.6, 'hint', 2.5), note(clampV([xx, matchF(i, xx) + up], MATCH_VIEW, 0.3), `slope ${n(m)}`, 13)]; };
    return [
      [ring([9.6, 5.5], 1.1)],
      [nudge([i.h, matchF(i, i.h) + (i.c > 0 ? -0.5 : 0.5)], [i.h + side * 1.6, matchF(i, i.h) + (i.c > 0 ? -0.5 : 0.5)], 'this side')],
      [bracket(side > 0 ? x - 0.75 : x - 0.5, side > 0 ? x + 0.5 : x + 0.75, 0.45)],
      [...stub(x - (x >= 1 ? 1 : 0.75)), ...stub(x + (x <= 7 ? 1 : 0.75))],
    ];
  },
  misconceptions: [{
    test: (p, i) => Math.abs(p - (i.h - i.m / (2 * i.c))) < 0.13,
    hint: (i) => [note([i.h, i.c > 0 ? 6.2 : 0.8], i.m > 0 ? 'uphill side' : 'downhill side')],
  }],
});

// ═════════════════════════ calculus.derivative-rules ═════════════════════════
/** f = p·x²/2 + q·x + r (cubic: false) or f = p·x³/6 + q·x + r (cubic: true), on [x0, x0 + 6]. */
interface SkI { cubic: boolean; p: number; q: number; r: number; x0: number }
const coefTxt = (c: number, body: string, first: boolean) => {
  const a = Math.abs(c), s = c < 0 ? (first ? '−' : ' − ') : first ? '' : ' + ';
  return s + (a === 1 && body ? body : `${n(a)}${body}`);
};
const skFn = (i: SkI) => {
  const f = (x: number) => (i.cubic ? (i.p * x ** 3) / 6 : (i.p * x * x) / 2) + i.q * x + i.r;
  const d = (x: number) => (i.cubic ? (i.p * x * x) / 2 : i.p * x) + i.q;
  const lead = i.cubic ? (Math.abs(i.p) === 1 ? `${i.p < 0 ? '−' : ''}x³/6` : `${i.p < 0 ? '−' : ''}x³/12`) : Math.abs(i.p) === 1 ? `${i.p < 0 ? '−' : ''}x²/2` : `${i.p < 0 ? '−' : ''}x²/4`;
  const name = `f = ${lead}${coefTxt(i.q, 'x', false)}${i.r === 0 ? '' : coefTxt(i.r, '', false)}`;
  return { f, d, name, x0: i.x0, x1: i.x0 + 6 };
};
const SK_N = 25;
const skXs = (i: SkI) => xsOf(i.x0, i.x0 + 6, SK_N);
const polyView = (i: SkI): Box => [i.x0 - 0.7, -3.8, i.x0 + 6.7, 5.1];
const sketchDerivative = defineProbe<SkI, number[]>({
  id: 'calculus.derivative-rules/sketch-slope', concept: 'calculus.derivative-rules', pattern: 'sketch-curve', prompt: 'Sketch the slope graph of f.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const cubic = r.int(0, 2) === 0;
      const i: SkI = { cubic, p: cubic ? r.pick([1, -1, 0.5, -0.5]) : r.pick([0.5, -0.5, 1, -1]), q: r.pick([-1, -0.5, 0.5, 1]), r: r.int(-2, 2), x0: cubic ? -3 : r.pick([-3, -2]) };
      if (cubic && i.p * i.q >= 0) continue;
      const F = skFn(i), xs = skXs(i), fv = xs.map(F.f), dv = xs.map(F.d), z = zerosOf(F.d, F.x0 + 0.5, F.x1 - 0.5);
      if (!z.length || fv.some((y) => y < -3.4 || y > 4.1) || dv.some((y) => y < -3.4 || y > 4.4)) continue;
      if (rms(fv, dv) <= 1.6 || rms(dv, dv.map((y) => -y)) <= 1.6) continue;
      return i;
    }
  },
  scene: (i) => {
    const F = skFn(i), V = polyView(i);
    return scene2(V, gridEl(), ...axisNums([-3, -2, -1, 1, 2, 3, 4].filter((x) => x > V[0] + 0.4 && x < V[2] - 0.4), [-3, -2, -1, 1, 2, 3, 4]), ...plot(F.f, F.x0, F.x1, [V[0], -3.7, V[2], 5], 'given', 3), txt([(F.x0 + F.x1) / 2, 4.6], F.name, 18));
  },
  widget: (i) => ({ k: 'sketch', from: i.x0, to: i.x0 + 6, samples: SK_N, yMin: -3.5, yMax: 4.5 }),
  truth: (i) => skXs(i).map(skFn(i).d),
  // Accepted only when close to f′ AND clearly nearer f′ than f itself (tracing the height curve never passes).
  judge: (p, i) => { const F = skFn(i), xs = skXs(i), e = rms(p, xs.map(F.d)); return { ok: e <= 0.8 && e < 0.6 * rms(p, xs.map(F.f)), err: e }; },
  reveal: (i) => { const F = skFn(i), xe = F.x1 - 0.4, ye = F.d(xe); return [...plot(F.d, F.x0, F.x1, [F.x0 - 1, -3.7, F.x1 + 1, 5], 'truth', 3), truthText([xe, ye + 0.5 > 4.5 ? ye - 0.5 : ye + 0.5], 'f′')]; },
  hints: (i) => {
    const F = skFn(i), V = polyView(i), z = zerosOf(F.d, F.x0, F.x1);
    // probe points on each side, kept away from the flat points so their stubs visibly tilt
    const away = (xs: number[]) => xs.find((x) => z.every((q) => Math.abs(x - q) >= 1.1)) ?? xs[0]!;
    const xl = away([0.75, 1.25, 1.75, 0.5].map((u) => F.x0 + u)), xr = away([0.75, 1.25, 1.75, 0.5].map((u) => F.x1 - u));
    const stub = (x: number) => slopeSeg([x, F.f(x)], F.d(x), 0.7, 'hint', 3);
    return [
      [...z.map((x) => ring([x, F.f(x)], 0.4)), note(clampV([z[0]!, F.f(z[0]!) + 0.9], V), 'flat: slope 0', 14)],
      [stub(xl), stub(xr), note(clampV([xl, F.f(xl) + 0.8], V), F.d(xl) < 0 ? 'f′ < 0' : 'f′ > 0', 14), note(clampV([xr, F.f(xr) + 0.8], V), F.d(xr) < 0 ? 'f′ < 0' : 'f′ > 0', 14)],
      [...z.map((x) => mark([x, 0])), note(clampV([z[0]!, -0.7], V), 'f′ = 0 here', 13)],
      [note(clampV([xl, F.f(xl) - 0.8], V), `slope ${n(F.d(xl))}`, 14), note(clampV([xr, F.f(xr) - 0.8], V), `slope ${n(F.d(xr))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, skXs(i).map(skFn(i).f)) <= 0.8, hint: (i) => [note([i.x0 + 3, 3.9], 'slope, not height')] },
    { test: (p, i) => rms(p, skXs(i).map((x) => -skFn(i).d(x))) <= 0.8, hint: (i) => [note([i.x0 + 3, 3.9], 'uphill → positive')] },
  ],
});

interface SumI { x0: number; m: number; c: number }
const SUM_VIEW: Box = [-3.8, -3.8, 3.8, 5];
const SUM_BOX: Box = [-3.7, -3.7, 3.7, 4.9];
const sumF = (x: number) => (x * x) / 2;
/** Where a curve can carry its name: the first x (from the right) whose point is well inside the box. */
const labelSpot = (f: (x: number) => number, xs: number[], b: Box, avoid: ((x: number) => number)[] = []): V2 => {
  for (const x of xs) { const y = f(x); if (y > b[1] + 0.5 && y < b[3] - 0.5 && avoid.every((g) => Math.abs(g(x) - y) >= 0.6 && Math.abs(g(x + 0.3) - y - 0.4) >= 0.6)) return [x, y]; }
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
    const scan = Array.from({ length: 17 }, (_, k) => -3.2 + 0.4 * k).sort((p, q) => Math.abs(q - x0) - Math.abs(p - x0));
    const lf = labelSpot(sumF, [3.4, 3, 2.6, -3.4], SUM_BOX), lg = labelSpot(g, scan, SUM_BOX, [sumF, h]), lh = labelSpot(h, scan, SUM_BOX);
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
  live: ({ x0, m, c }, p) => [liveLine([x0, sumF(x0) + m * x0 + c], p)],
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
      [note([-4.3, 2.4], 'each mesh multiplies')],
      [note([-4.3, 3.1], `between ${n(lo)} and ${n(hi)}`)],
      [note([xs[1]!, -R[1]! - 1.05], `B: ${n(i.w * i.r1)} turn/s`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { w, r1, r2 }) => p !== w * r1 * r2 && (p === w + r1 + r2 || p === w * (r1 + r2) || p === r1 + r2), hint: () => [note([-4.3, 3.1], 'rates multiply')] },
    { test: (p, { w, r1, r2 }) => p !== w * r1 * r2 && p === w * r1, hint: () => [note([-4.3, 3.1], 'one more mesh')] },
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
    txt([-6.4, 3.25], 'u = g(x)', 14, 'fixed'), txt([-6.4, 0.65], 'y = f(u)', 14, 'fixed'),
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
/** Inner u = g(x) = k·x + b (left panel), outer y = f(u) = c·u²/2 + d (right panel) with its slope printed at u = 0…4. */
interface OuterI { k: number; b: number; c: number; x0: number }
const OI_R: V2 = [7, 0];
const OI_VIEW: Box = [-1.2, -1.5, 12.4, 6.6];
const oiD = (i: OuterI) => (i.c > 0 ? 1 : 5);
const oiF = (i: OuterI) => (u: number) => (i.c * u * u) / 2 + oiD(i);
const oiU0 = (i: OuterI) => i.k * i.x0 + i.b;
const oiTruth = (i: OuterI) => i.c * oiU0(i) * i.k;
const oiPanel = (o: V2, xl: string, yl: string): El2[] => [
  ...[1, 2, 3, 4].map((x) => seg([o[0] + x, o[1]], [o[0] + x, o[1] + 5.2], 'fixed', 1, { opacity: 0.35 })),
  ...[1, 2, 3, 4, 5].map((y) => seg([o[0], o[1] + y], [o[0] + 4.4, o[1] + y], 'fixed', 1, { opacity: 0.35 })),
  arr([o[0], o[1]], [o[0] + 4.7, o[1]], 'fixed', 1.5), arr([o[0], o[1]], [o[0], o[1] + 5.5], 'fixed', 1.5),
  ...[0, 1, 2, 3, 4].map((x) => txt([o[0] + x, o[1] - 0.35], String(x), 12, 'fixed')), ...[1, 2, 3, 4, 5].map((y) => txt([o[0] - 0.32, o[1] + y], String(y), 12, 'fixed')),
  txt([o[0] + 4.95, o[1] - 0.05], xl, 16, 'fixed'), txt([o[0] - 0.05, o[1] + 5.85], yl, 16, 'fixed'),
];
const outerAtInner = defineProbe<OuterI, number>({
  id: 'calculus.chain-rule/outer-at-inner', concept: 'calculus.chain-rule', pattern: 'set-value', prompt: 'How fast does y change as x moves?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.pick([2, 0.5, -1, 1.5]), c = r.pick([0.5, -0.5]), x0 = r.int(0, 4), u0 = r.int(1, 4);
      const i = { k, b: u0 - k * x0, c, x0 };
      if (u0 === x0 || Math.abs(i.b) > 6) continue;
      // the line must show a stretch of at least 1.2 around x0 inside the panel
      if (Math.abs(k) * 0.6 + u0 > 5.3 && k > 0) continue;
      return i;
    }
  },
  scene: (i) => {
    const f = oiF(i), g = (x: number) => i.k * x + i.b;
    return scene2(OI_VIEW, ...oiPanel([0, 0], 'x', 'u'), ...oiPanel(OI_R, 'u', 'y'),
      ...plot(g, 0, 4.4, [0, 0, 4.4, 5.3], 'given', 3), txt([2.2, 6.25], 'u = g(x)', 16),
      ...plot((u) => f(u - OI_R[0]), OI_R[0], OI_R[0] + 4.4, [OI_R[0], 0, OI_R[0] + 4.4, 5.3], 'given', 3), txt([OI_R[0] + 2.2, 6.25], 'y = f(u)', 16),
      ...[0, 1, 2, 3, 4].flatMap((u): El2[] => {
        const P = P2(OI_R[0] + u, f(u)), m = i.c * u, off = i.c > 0 ? -0.42 : 0.42;
        return [slopeSeg(P, m, 0.45, 'accent', 4), txt([P[0] + 0.3, P[1] + off], n(m), 14, 'accent')];
      }),
      txt([OI_R[0] + 2.2, -1.05], 'slope of f', 13, 'accent'),
      pt([i.x0, 0], 'accent', 7), txt([i.x0, -0.85], 'x₀', 15, 'accent'));
  },
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.25, start: 0, display: 'slider' }),
  truth: oiTruth,
  reveal: (i) => {
    const u0 = oiU0(i), F = P2(OI_R[0] + u0, oiF(i)(u0));
    return [slopeSeg([i.x0, u0], i.k, 0.8, 'truth', 3.5), slopeSeg(F, i.c * u0, 0.8, 'truth', 3.5),
      truthText([5.6, 6.0], `${n(i.c * u0)} × ${n(i.k)} = ${n(oiTruth(i))}`, 16)];
  },
  hints: (i) => {
    const u0 = oiU0(i), F = P2(OI_R[0] + u0, oiF(i)(u0));
    return [
      [ring([i.x0, 0], 0.35), ring([i.x0, u0], 0.35)],
      [poly([[i.x0, 0], [i.x0, u0], [0, u0]], 'hint', 2.5, { dash: true }), note([0.7, u0 + 0.35], `u₀ = ${u0}`, 14)],
      [seg([OI_R[0] + u0, 0], F, 'hint', 2.5, { dash: true }), ring(F, 0.45), note([OI_R[0] + u0, -0.75], 'outer slope here', 13)],
      [poly([[i.x0, u0], [i.x0 + 1, u0], [i.x0 + 1, u0 + i.k]], 'hint', 2.5), note(clampV([i.x0 + 1.55, u0 + i.k / 2], [0, 0, 4.6, 5.4], 0.2), `× ${n(i.k)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p !== oiTruth(i) && p === i.c * i.x0 * i.k, hint: () => [note([5.6, 5.4], 'f′ at u₀, not x₀', 14)] },
    { test: (p, i) => p !== oiTruth(i) && p === i.c * oiU0(i), hint: () => [note([5.6, 5.4], 'times the inner rate', 14)] },
    { test: (p, i) => p !== oiTruth(i) && p === i.k, hint: () => [note([5.6, 5.4], 'times the outer rate', 14)] },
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

// ═════════════════════════ calculus.exp-derivative ═════════════════════════
const EXP_VIEW: Box = [-3.3, -0.8, 2.3, 4.4];
const EXP_BOX: Box = [-3.25, -0.75, 2.25, 4.35];
const expSlope = defineProbe<{ t0: number }, number>({
  id: 'calculus.exp-derivative/slope-from-height', concept: 'calculus.exp-derivative', pattern: 'set-angle', prompt: 'Turn the line to touch eᵗ at P.', difficulty: 2,
  generate: (r) => ({ t0: r.pick([-1.5, -1, -0.5, 0.5, 1]) }),
  scene: ({ t0 }) => {
    const h = Math.exp(t0);
    // the curve stops short of P and resumes faintly after it: the slope must come from the height, not from eyeing a tangent
    return scene2(EXP_VIEW, gridEl(), ...plot(Math.exp, -3.25, t0 - 0.6, EXP_BOX, 'given', 3), ...plot(Math.exp, t0 + 0.6, 1.47, EXP_BOX, 'given', 2, { dash: true, opacity: 0.35 }),
      txt([-2.3, 0.75], 'y = eᵗ', 17),
      seg([t0, 0], [t0, h], 'accent', 2, { dash: true }), txt(clampV([t0 + 0.8, h / 2], EXP_VIEW, 0.75), `height ${n(h)}`, 14, 'accent'),
      pt([t0, h], 'accent', 7, 'P'));
  },
  widget: ({ t0 }) => ({ k: 'angle', center: [t0, Math.exp(t0)], radius: 1.2, start: PI / 2 }),
  truth: ({ t0 }) => Math.atan(Math.exp(t0)),
  judge: lineJudge((i: { t0: number }) => Math.exp(i.t0)),
  live: ({ t0 }, p) => [liveLine([t0, Math.exp(t0)], p, 1.8)],
  reveal: ({ t0 }) => { const h = Math.exp(t0); return [...plot(Math.exp, t0 - 0.6, t0 + 0.6, EXP_BOX, 'truth', 2), slopeSeg([t0, h], h, 1.8, 'truth', 3), truthText(clampV([t0 - 1.2, h + 0.7], EXP_VIEW, 0.6), `slope ${n(h)}`)]; },
  hints: ({ t0 }) => {
    const h = Math.exp(t0), P = P2(t0, h);
    return [
      [ring(P, 0.35), ring([t0, h / 2], 0.3)],
      [note([-1.7, 3.9], 'slope = height')],
      [slopeSeg(P, 0.6 * h, 1.4, 'hint', 2, { dash: true }), slopeSeg(P, 1.5 * h, 1.4, 'hint', 2, { dash: true })],
      [slopeSeg([0, 1], 1, 0.9, 'hint', 2.5), note([-1.1, 1.55], 'at 0: slope 1', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { t0 }) => Math.abs(Math.exp(t0) - 1) > 0.3 && lineErr(p, PI / 4) < 5 * DEG, hint: () => [note([-1.7, 3.3], 'slope = height here')] },
    { test: (p, { t0 }) => lineErr(p, Math.atan(Math.exp(t0)) + PI / 2) < 10 * DEG, hint: () => [note([-1.7, 3.3], 'touch, don’t cross')] },
  ],
});

const WHERE_VIEW: Box = [-3.4, -1.3, 2.5, 4.75];
const WHERE_BOX: Box = [-3.3, 0.02, 2.45, 4.7];
const expWhere = defineProbe<{ s: number }, number>({
  id: 'calculus.exp-derivative/where-slope', concept: 'calculus.exp-derivative', pattern: 'place-point', prompt: 'Where does eᵗ have this slope?', difficulty: 2,
  generate: (r) => ({ s: r.pick([0.5, 1.5, 2, 2.5, 3, 4]) }),
  scene: ({ s }) => scene2(WHERE_VIEW, gridEl(), { k: 'numberline', from: -3, to: 2, step: 0.5, role: 'fixed' },
    ...[1, 2, 3, 4].map((y) => txt([-3.2, y], String(y), 12, 'fixed')),
    ...plot(Math.exp, -3.3, 1.54, WHERE_BOX, 'given', 3), txt([-0.85, 1.05], 'y = eᵗ', 16),
    poly(rectPts(-2.95, 2.85, -1.05, 4.65), 'fixed', 1.5, { closed: true }),
    slopeSeg([-2.0, 3.9], s, 0.55, 'accent', 3), txt([-2.0, 3.12], `slope ${n(s)}`, 14, 'accent')),
  widget: () => ({ k: 'value', min: -3, max: 2, step: 0.05, start: 0, display: 'numberline' }),
  truth: ({ s }) => Math.log(s),
  tolerance: 0.08,
  reveal: ({ s }) => { const t = Math.log(s); return [slopeSeg([t, s], s, 0.9, 'truth', 3), seg([t, 0], [t, s], 'truth', 1.5, { dash: true }), truthPoint([t, 0], `t = ${n(t)}`)]; },
  hints: ({ s }) => {
    const t = Math.log(s);
    return [
      [ring([-2.0, 3.75], 1.0)],
      [note([0.4, 4.4], 'slope = height')],
      [bracket(t - 0.35, t + 0.2, 0.35)],
      [seg([-3.3, s], [2.4, s], 'hint', 2, { dash: true }), note([t - 1.3, s + 0.3], `height ${n(s)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => Math.abs(p - s) < 0.1, hint: ({ s }) => [note([0.4, 3.8], `find height ${n(s)}`)] },
    { test: (p, { s }) => Math.abs(p + Math.log(s)) < 0.1, hint: () => [note([0.4, 3.8], 'height = slope')] },
  ],
});

/** y = e^(a·t): the slope at P is a × height. */
interface ScExpI { a: number; t0: number }
const SCX_VIEW: Box = [-2.9, -0.9, 2.9, 4.1];
const SCX_BOX: Box = [-2.85, -0.85, 2.85, 4.05];
const scxH = (i: ScExpI) => Math.exp(i.a * i.t0);
const scxName = (a: number) => (a === 2 ? 'y = e^(2t)' : a === 0.5 ? 'y = e^(t/2)' : 'y = e^(−t)');
const scaledExp = defineProbe<ScExpI, number>({
  id: 'calculus.exp-derivative/scaled-exp', concept: 'calculus.exp-derivative', pattern: 'set-angle', prompt: 'Turn the line to touch the curve at P.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([0.5, 2, -1]), t0 = r.pick(a === 2 ? [-1, -0.5, 0, 0.25] : a === 0.5 ? [-2, -1, 0, 1, 2] : [-1, -0.5, 0, 0.5, 1]), i = { a, t0 }, h = scxH(i);
      if (lineErr(Math.atan(a * h), Math.atan(h)) < 10 * DEG) continue;
      return i;
    }
  },
  scene: (i) => {
    const h = scxH(i), f = (t: number) => Math.exp(i.a * t);
    return scene2(SCX_VIEW, gridEl(), ...plot(f, -2.85, i.t0 - 0.6, SCX_BOX, 'given', 3), ...plot(f, i.t0 + 0.6, 2.85, SCX_BOX, 'given', 2, { dash: true, opacity: 0.35 }),
      txt([i.a > 0 ? -1.7 : 1.7, 3.6], scxName(i.a), 17),
      seg([i.t0, 0], [i.t0, h], 'accent', 2, { dash: true }), txt(clampV([i.t0 + (i.a > 0 ? 0.85 : -0.85), h / 2], SCX_VIEW, 0.75), `height ${n(h)}`, 14, 'accent'),
      pt([i.t0, h], 'accent', 7, 'P'));
  },
  widget: (i) => ({ k: 'angle', center: [i.t0, scxH(i)], radius: 1.2, start: PI / 2 }),
  truth: (i) => Math.atan(i.a * scxH(i)),
  judge: lineJudge((i: ScExpI) => i.a * scxH(i)),
  live: (i, p) => [liveLine([i.t0, scxH(i)], p, 1.8)],
  reveal: (i) => {
    const h = scxH(i), f = (t: number) => Math.exp(i.a * t);
    return [...plot(f, i.t0 - 0.6, i.t0 + 0.6, SCX_BOX, 'truth', 2), slopeSeg([i.t0, h], i.a * h, 1.8, 'truth', 3),
      truthText(clampV([i.t0 + (i.a > 0 ? -1.3 : 1.3), h + 0.8], SCX_VIEW, 0.6), `${n(i.a)} × ${n(h)} = ${n(i.a * h)}`, 16)];
  },
  hints: (i) => {
    const h = scxH(i), P = P2(i.t0, h), s = i.a * h, tx = i.a > 0 ? -1.7 : 1.7;
    return [
      [ring(P, 0.35), ring([i.t0, h / 2], 0.3)],
      [nudge(P, [P[0] + 0.9, P[1] + 0.9 * Math.sign(i.a) * 0.6], i.a > 0 ? 'rising' : 'falling')],
      [note([tx, 3.0], `slope = ${n(i.a)} × height`, 14)],
      [slopeSeg(P, s * 0.7, 1.3, 'hint', 2, { dash: true }), slopeSeg(P, s * 1.35, 1.3, 'hint', 2, { dash: true }), note([tx, 2.5], `${n(i.a)} × ${n(h)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, Math.atan(scxH(i))) < 5 * DEG, hint: (i) => [note([i.a > 0 ? -1.7 : 1.7, 2.0], `times ${n(i.a)}`, 15)] },
    { test: (p, i) => Math.abs(scxH(i) - 1) > 0.3 && lineErr(p, Math.atan(i.a)) < 5 * DEG, hint: (i) => [note([i.a > 0 ? -1.7 : 1.7, 2.0], 'times the height', 15)] },
  ],
});

// ═════════════════════════ calculus.second-derivative ═════════════════════════
interface BendI { quartic: boolean; A: number; B: number; p: number; S: number; m: number; u0: number; up: boolean }
const bendF = (i: BendI) => (x: number) => {
  if (!i.quartic) { const u = x - i.p; return i.A * u ** 3 - i.B * u + 3.2; }
  const W2 = 3 * i.u0 ** 2, K = 2 / (W2 * W2), u = x - i.m;
  return i.S * K * (u * u - W2) ** 2 + (i.S > 0 ? 1 : 5);
};
const bendTruth = (i: BendI): [number, number] => (i.quartic ? [i.m - i.u0, i.m + i.u0] : (i.A > 0) === i.up ? [i.p, 8] : [0, i.p]);
const BEND_VIEW: Box = [-0.6, -1.4, 10.7, 6.9];
const BEND_BOX: Box = [0, 0.15, 8, 6.8];
const bendWhere = defineProbe<BendI, [number, number]>({
  id: 'calculus.second-derivative/bend-zone', concept: 'calculus.second-derivative', pattern: 'mark-interval', prompt: 'Mark where the curve bends like this.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const quartic = r.int(0, 1) === 1, S = r.sign();
      const i: BendI = quartic
        ? { quartic, A: 0, B: 0, p: 4, S, m: r.pick([3.5, 4, 4.5]), u0: r.pick([1, 1.25, 1.5]), up: S < 0 }
        : { quartic, A: r.pick([0.04, -0.04, 0.06, -0.06]), B: r.pick([0.3, 0.6]), p: r.pick([3, 3.5, 4, 4.5, 5]), S: 1, m: 4, u0: 1, up: r.int(0, 1) === 1 };
      const [a, b] = bendTruth(i);
      if (Math.abs(a - 2.4) <= 0.6 && Math.abs(b - 4.8) <= 0.6) continue;
      return i;
    }
  },
  scene: (i) => scene2(BEND_VIEW, gridEl(), { k: 'numberline', from: 0, to: 8, step: 0.5, role: 'fixed' },
    ...plot(bendF(i), 0, 8, BEND_BOX, 'given', 3),
    poly(rectPts(8.55, 4.15, 10.45, 6.6), 'fixed', 1.5, { closed: true }),
    ...plotP((s) => [9.5 + s, i.up ? 4.95 + 0.9 * s * s : 6.0 - 0.9 * s * s], -0.8, 0.8, BEND_VIEW, 'accent', 3.5),
    txt([9.5, 4.5], i.up ? 'bends up' : 'bends down', 14, 'accent')),
  widget: () => ({ k: 'interval', min: 0, max: 8, step: 0.25 }),
  truth: bendTruth,
  tolerance: 0.35,
  reveal: (i) => { const [a, b] = bendTruth(i); return [{ k: 'interval', a, b, y: -0.75, role: 'truth' }, ...plot(bendF(i), a, b, BEND_BOX, 'truth', 4.5)]; },
  hints: (i) => {
    const [a, b] = bendTruth(i), f = bendF(i), mid = (a + b) / 2, xs = [0.2, 0.5, 0.8].map((u) => a + (b - a) * u);
    const flips = i.quartic ? [i.m - i.u0, i.m + i.u0] : [i.p];
    return [
      [ring([9.5, 5.35], 0.95), ring([mid, f(mid)], 0.6)],
      [...xs.map((x) => slopeSeg([x, f(x)], dnum(f, x), 0.55, 'hint', 3)), note(clampV([mid, f(mid) + (i.up ? -1.0 : 1.0)], BEND_BOX, 0.4), i.up ? 'slope rising' : 'slope falling', 14)],
      [bracket(Math.max(0, a - 0.5), Math.min(8, b + 0.5), -0.75)],
      flips.map((x) => mark([x, f(x)], 'bend flips')),
    ];
  },
  misconceptions: [{
    test: (p, i) => { if (i.quartic) return false; const [a, b] = bendTruth(i), [c, d] = a === 0 ? [i.p, 8] : [0, i.p]; return Math.abs(p[0] - c) <= 0.4 && Math.abs(p[1] - d) <= 0.4 && !(c === a && d === b); },
    hint: (i) => [note([9.5, 3.7], i.up ? '∪ holds water' : '∩ spills water', 14)],
  }],
});

const STROBE_GAPS = [[0.4, 0.6, 0.8, 1, 1.2, 1.4], [0.9, 0.9, 0.9, 0.9, 0.9, 0.9], [1.4, 1.2, 1, 0.8, 0.6, 0.4]];
const STROBE_X = (kind: number) => STROBE_GAPS[kind]!.reduce((xs, g) => [...xs, xs[xs.length - 1]! + g], [0.6]);
const STROBE_CURVES: ((t: number) => number)[] = [(t) => 0.15 * t * t, (t) => 0.9 * t, (t) => 1.8 * t - 0.15 * t * t];
const STROBE_WORDS = [['gaps grow', 'speed rising', 'speeding up'], ['gaps equal', 'steady speed', 'steady speed'], ['gaps shrink', 'speed falling', 'slowing down']];
const STROBE_VIEW: Box = [-0.2, -1.95, 7.2, 2.3];
const strobeOption = (kind: number): Scene2 => scene2([-0.9, -0.9, 6.9, 6.3], ...miniAxes(0, 6.6, 0, 6, 't', 'x'), ...plot(STROBE_CURVES[kind]!, 0, 6, [0, 0, 6.5, 6], 'accent', 3.5));
const strobeChoice = defineProbe<{ kind: number; perm: number[] }, number>({
  id: 'calculus.second-derivative/strobe-graph', concept: 'calculus.second-derivative', pattern: 'pick-picture', prompt: 'Which position graph matches the car?', difficulty: 2,
  generate: (r) => ({ kind: r.int(0, 2), perm: r.shuffle([0, 1, 2]) }),
  scene: ({ kind }) => {
    const xs = STROBE_X(kind);
    return scene2(STROBE_VIEW, seg([0.2, 0], [7, 0], 'fixed', 3), arr([6.4, -0.5], [7.0, -0.5], 'fixed', 2),
      ...xs.map((x) => pt([x, 0.3], 'accent', 7)), ...xs.map((x, k) => txt([x, 0.85], `${k}`, 13, 'fixed')),
      txt([1.3, 1.75], '1 s apart', 15));
  },
  widget: ({ perm }) => ({ k: 'choice', options: perm.map(strobeOption) }),
  truth: ({ kind, perm }) => perm.indexOf(kind),
  reveal: ({ kind }) => {
    const xs = STROBE_X(kind);
    return [...STROBE_GAPS[kind]!.map((g, k): El2 => ({ k: 'bar', x: (xs[k]! + xs[k + 1]!) / 2, y0: -0.25, h: -g * 1.1, w: 0.3, role: 'truth' })), truthText([5, 1.75], STROBE_WORDS[kind]![2]!, 16)];
  },
  hints: ({ kind }) => {
    const xs = STROBE_X(kind);
    return [
      [ring([(xs[0]! + xs[1]!) / 2, 0.3], 0.5), ring([(xs[5]! + xs[6]!) / 2, 0.3], 0.5)],
      [note([5, 1.75], STROBE_WORDS[kind]![0]!)],
      [note([5, 1.3], STROBE_WORDS[kind]![1]!)],
      STROBE_GAPS[kind]!.map((g, k): El2 => ({ k: 'bar', x: (xs[k]! + xs[k + 1]!) / 2, y0: -0.25, h: -g * 1.1, w: 0.3, role: 'hint' })),
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind !== 1 && i.perm[p] === 1, hint: () => [note([3.5, -1.6], 'speed changes')] },
    { test: (p, i) => i.kind !== 1 && i.perm[p] !== 1 && i.perm[p] !== i.kind, hint: (i) => [note([3.5, -1.6], i.kind === 0 ? 'faster: steeper later' : 'slower: flatter later')] },
    { test: (p, i) => i.kind === 1 && i.perm[p] !== 1, hint: () => [note([3.5, -1.6], 'equal gaps: straight')] },
  ],
});

/** f = c·x²/2 + b·x + d with its slope printed at x = 0, s, 2s: the slope grows by c per unit of x, so f″ = c. */
interface SlopeChI { c: number; b: number; d: number; s: number; xa: number }
const SCH_VIEW: Box = [-1.0, -4.1, 5.4, 5.1];
const SCH_BOX: Box = [-0.6, -3.9, 4.6, 4.9];
const schF = (i: SlopeChI) => (x: number) => (i.c * x * x) / 2 + i.b * x + i.d;
const schXs = (i: SlopeChI) => [i.xa, i.xa + i.s, i.xa + 2 * i.s];
const schM = (i: SlopeChI, x: number) => i.c * x + i.b;
const slopeChange = defineProbe<SlopeChI, number>({
  id: 'calculus.second-derivative/slope-change', concept: 'calculus.second-derivative', pattern: 'set-value', prompt: 'How fast is the slope changing?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const c = r.pick([-1, -0.5, 0.5, 1, 1.5]), s = r.pick([1, 2]), b = r.int(-8, 6) / 2;
      const g = (x: number) => (c * x * x) / 2 + b * x, ys = xsOf(-0.5, 4.5, 41).map(g), lo = Math.min(...ys), hi = Math.max(...ys);
      if (hi - lo > 7.8) continue;
      const i = { c, b, s, d: Math.round(0.5 - (lo + hi) / 2), xa: s === 1 ? r.int(0, 2) : 0 };
      const ms = schXs(i).map((x) => schM(i, x));
      if (ms.some((m) => m === c || Math.abs(m) > 6) || (s === 2 && Math.abs(c * s) > 2)) continue;
      if (xsOf(-0.5, 4.5, 41).some((x) => schF(i)(x) < -3.7 || schF(i)(x) > 4.3)) continue;
      return i;
    }
  },
  scene: (i) => {
    const f = schF(i), off = i.c > 0 ? -0.6 : 0.6;
    return scene2(SCH_VIEW, gridEl(), ...axisNums([1, 2, 3, 4], [-3, -2, -1, 1, 2, 3, 4]), ...plot(f, -0.6, 4.6, SCH_BOX, 'given', 3),
      ...schXs(i).flatMap((x): El2[] => { const m = schM(i, x); return [slopeSeg([x, f(x)], m, 0.55, 'accent', 3.5), txt(clampV([x + 0.75, f(x) + off], SCH_VIEW, 0.3), `slope ${n(m)}`, 14, 'accent')]; }));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => i.c,
  reveal: (i) => {
    const f = schF(i);
    return [...schXs(i).map((x) => slopeSeg([x, f(x)], schM(i, x), 0.8, 'truth', 3)),
      truthText([2.2, 4.7], `${i.c > 0 ? '+' : '−'}${n(Math.abs(i.c * i.s))} per ${i.s}: f″ = ${n(i.c)}`, 15)];
  },
  hints: (i) => {
    const f = schF(i), [x0, x1] = schXs(i) as [number, number], m0 = schM(i, x0), m1 = schM(i, x1);
    return [
      [ring([x0, f(x0)], 0.5), ring([x1, f(x1)], 0.5)],
      [note([2.2, 4.7], i.c > 0 ? 'slope rising' : 'slope falling', 15)],
      [{ k: 'interval', a: x0, b: x1, y: -3.6, role: 'hint' }, note([(x0 + x1) / 2, -3.2], `run ${i.s}`, 13)],
      [note([2.2, 4.2], `${n(m1)} − ${m0 < 0 ? `(${n(m0)})` : n(m0)} = ${n(m1 - m0)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p !== i.c && schXs(i).some((x) => schM(i, x) === p), hint: () => [note([2.2, 3.7], 'change, not slope', 14)] },
    { test: (p, i) => i.s === 2 && p === i.c * i.s, hint: () => [note([2.2, 3.7], 'per 1 unit of x', 14)] },
  ],
});

// ═════════════════════════ calculus.multivariable ═════════════════════════
interface MapI { a: number; b: number; c: number; X: number; Y: number }
const MS = 1.5;
const mapW = (x: number, y: number): V2 => [x * MS, y * MS];
const mapF = (i: { a: number; b: number; c: number }, x: number, y: number) => i.a * x + i.b * y + i.c;
const MAP_VIEW: Box = [-1.5, -1.4, 7.4, 7.6];
const mapLines = (): El2[] => [0, 1, 2, 3, 4].flatMap((k) => [seg(mapW(k, 0), mapW(k, 4), 'fixed', 1, { opacity: 0.4 }), seg(mapW(0, k), mapW(4, k), 'fixed', 1, { opacity: 0.4 })]);
const valueMap = defineProbe<MapI, number>({
  id: 'calculus.multivariable/value-map', concept: 'calculus.multivariable', pattern: 'set-value', prompt: 'What is f at the ? spot?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { a: r.pick([1, 2, 3, -1, -2]), b: r.pick([1, 2, 3, -1, -2]), c: r.int(-3, 5), X: r.int(2, 4), Y: r.int(2, 4) };
      const t = mapF(i, i.X, i.Y);
      if (i.a === i.b || t === 0 || Math.abs(t) > 20) continue;
      return i;
    }
  },
  scene: (i) => {
    // known values sit in discs shaded by value (a one-colour heat map), so they never read as axis ticks
    const shown = (x: number, y: number) => !(x === i.X && y === i.Y) && (x === 0 || y === 0 || (x === 1 && y === 1));
    const vals = [0, 1, 2, 3, 4].flatMap((x) => [0, 1, 2, 3, 4].map((y) => mapF(i, x, y))), lo = Math.min(...vals), hi = Math.max(...vals);
    return scene2(MAP_VIEW, ...mapLines(),
      ...[0, 1, 2, 3, 4].flatMap((k) => [txt([k * MS, -0.95], String(k), 12, 'fixed'), txt([-0.95, k * MS], String(k), 12, 'fixed')]),
      ...[0, 1, 2, 3, 4].flatMap((x) => [0, 1, 2, 3, 4].flatMap((y): El2[] =>
        x === i.X && y === i.Y ? [txt(mapW(x, y), '?', 26, 'accent')]
          : shown(x, y) ? [{ k: 'circle', c: mapW(x, y), r: 0.52, role: 'accent', fill: true, opacity: 0.12 + (0.5 * (mapF(i, x, y) - lo)) / (hi - lo) }, txt(mapW(x, y), n(mapF(i, x, y)), 18)]
            : [pt(mapW(x, y), 'fixed', 3)])),
      txt([6.85, -0.95], 'x →', 15, 'fixed'), txt([-0.85, 6.85], 'y ↑', 15, 'fixed'), txt([3, 7.15], 'f(x, y) values', 15, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -20, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: (i) => mapF(i, i.X, i.Y),
  reveal: (i) => [
    ...[1, 2, 3, 4].flatMap((x) => [1, 2, 3, 4].filter((y) => !(x === i.X && y === i.Y)).map((y) => truthText(mapW(x, y), n(mapF(i, x, y)), 13))),
    truthText(mapW(i.X, i.Y), n(mapF(i, i.X, i.Y)), 24),
  ],
  hints: (i) => [
    [ring(mapW(i.X, i.Y), 0.55), ring(mapW(i.X, 0), 0.45), ring(mapW(0, i.Y), 0.45)],
    [nudge([i.X * MS + 0.45, 0.35], [i.X * MS + 0.45, i.Y * MS - 0.35], 'go up')],
    [note([5.3, 7.1], 'x part + y part')],
    Array.from({ length: i.Y }, (_, k) => note([i.X * MS - 0.5, (k + 0.5) * MS], `${i.b > 0 ? '+' : ''}${n(i.b)}`, 13)),
  ],
  misconceptions: [
    { test: (p, i) => i.c !== 0 && p === mapF(i, i.X, 0) + mapF(i, 0, i.Y), hint: () => [note([5.3, 6.5], 'start counted twice')] },
    { test: (p, i) => p === mapF(i, i.X, 0) && i.b * i.Y !== 0, hint: () => [note([5.3, 6.5], 'climb up too')] },
  ],
});

interface PostI { a: number; b: number; q: number; c: number; x0: number; y0: number }
const postF = (i: PostI) => (x: number, y: number) => i.c + i.a * x + i.b * y + i.q * x * y;
const wireX = (f: (x: number, y: number) => number, x: number, role: Role = 'given', lo = -2, hi = 2): El3 =>
  ({ k: 'path3', pts: Array.from({ length: 17 }, (_, k): V3 => { const y = lo + ((hi - lo) * k) / 16; return [x, y, f(x, y)]; }), role });
const wireY = (f: (x: number, y: number) => number, y: number, role: Role = 'given', lo = -2, hi = 2): El3 =>
  ({ k: 'path3', pts: Array.from({ length: 17 }, (_, k): V3 => { const x = lo + ((hi - lo) * k) / 16; return [x, y, f(x, y)]; }), role });
const mesh = (f: (x: number, y: number) => number, role: Role = 'fixed', ks = [-2, -1, 0, 1, 2]): El3[] => ks.flatMap((k) => [wireX(f, k, role), wireY(f, k, role)]);
const axes3 = (): El3[] => [
  { k: 'arrow3', from: [-2.6, -2.6, 0], to: [-1.3, -2.6, 0], role: 'x', label: 'x' },
  { k: 'arrow3', from: [-2.6, -2.6, 0], to: [-2.6, -1.3, 0], role: 'y', label: 'y' },
];
const surfacePost = defineProbe<PostI, V3>({
  id: 'calculus.multivariable/surface-post', concept: 'calculus.multivariable', pattern: 'place-point', prompt: 'Where does the post meet the surface?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { a: r.pick([-0.3, -0.2, 0, 0.2, 0.3]), b: r.pick([-0.3, -0.2, 0, 0.2, 0.3]), q: r.pick([-0.15, -0.1, 0.1, 0.15]), c: r.pick([1.2, 1.5]), x0: r.int(-1, 1), y0: r.int(-1, 1) };
      const f = postF(i), zs = [-2, -1, 0, 1, 2].flatMap((x) => [-2, -1, 0, 1, 2].map((y) => f(x, y)));
      if (Math.min(...zs) < 0.2 || Math.max(...zs) > 2.8 || f(i.x0, i.y0) < 0.6) continue;
      return i;
    }
  },
  scene: (i) => scene3([
    { k: 'floor', size: 5, step: 0.5 }, ...axes3(), ...mesh(postF(i), 'given'),
    { k: 'point3', at: [i.x0, i.y0, 0], role: 'accent', size: 0.07, label: `(${i.x0}, ${i.y0})` },
    { k: 'segment3', a: [i.x0, i.y0, 0], b: [i.x0, i.y0, 3.2], role: 'accent', dash: true },
    { k: 'text3', at: [1.6, 2.2, 3.0], text: 'z = f(x, y)' },
  ], { distance: 8.5, target: [0, 0, 1] }),
  widget: (i) => ({ k: 'point3', start: [i.x0, i.y0, 0] }),
  truth: (i) => [i.x0, i.y0, postF(i)(i.x0, i.y0)],
  tolerance: 0.25,
  reveal: (i) => [{ k: 'point3', at: [i.x0, i.y0, postF(i)(i.x0, i.y0)], role: 'truth', size: 0.1, label: `z = ${n(postF(i)(i.x0, i.y0))}` }],
  hints: (i) => [
    [ring3([i.x0, i.y0, 0], 0.25)],
    [nudge3([i.x0, i.y0, 0.05], [i.x0, i.y0, 1.1], 'straight up')],
    [{ ...wireY(postF(i), i.y0, 'hint') }, note3([2.3, i.y0, postF(i)(2, i.y0) + 0.3], 'this wire')],
    [{ ...wireX(postF(i), i.x0, 'hint') }, note3([i.x0, -2.3, postF(i)(i.x0, -2) + 0.3], 'and this')],
  ],
  misconceptions: [{
    test: (p, i) => Math.abs(p[2] - postF(i)(i.x0, i.y0)) < 0.25 && Math.hypot(p[0] - i.x0, p[1] - i.y0) > 0.3,
    hint: (i) => [note3([i.x0, i.y0, 3.4], 'stay on the post')],
  }],
});

// ═════════════════════════ calculus.partial ═════════════════════════
type Shape = 'cup' | 'cap' | 'up' | 'down';
const shapeOf = (quad: number, lin: number): Shape => (quad > 0 ? 'cup' : quad < 0 ? 'cap' : lin > 0 ? 'up' : 'down');
interface SliceI { a: number; b: number; p: number; q: number; x0: number; y0: number; opts: Shape[] }
const sliceF = (i: SliceI) => (x: number, y: number) => 1.5 + i.a * x * x + i.b * y * y + i.p * x + i.q * y;
const SHAPE_F: Record<Shape, (u: number) => number> = { cup: (u) => -1.1 + 0.5 * u * u, cap: (u) => 1.0 - 0.5 * u * u, up: (u) => 0.5 * u - 0.1, down: (u) => -0.5 * u - 0.1 };
const shapeOption = (s: Shape): Scene2 => scene2([-3, -2.3, 3, 2.4], arr([-2.7, -1.8], [2.8, -1.8], 'fixed', 2), arr([-2.7, -1.8], [-2.7, 2.2], 'fixed', 2),
  txt([2.2, -2.15], 'east', 14, 'fixed'), txt([-2.35, 2.05], 'z', 14, 'fixed'), ...plot(SHAPE_F[s], -2.2, 2.2, [-3, -2.3, 3, 2.4], 'accent', 3.5));
const eastSlice = defineProbe<SliceI, number>({
  id: 'calculus.partial/east-slice', concept: 'calculus.partial', pattern: 'pick-picture', prompt: 'Which slice do you see walking east?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick([0.2, -0.2, 0]), b = r.pick([0.2, -0.2, 0]), p = r.pick([0.3, -0.3, 0]), q = r.pick([0.3, -0.3, 0]);
      if ((a === 0 && p === 0) || (b === 0 && q === 0)) continue;
      const east = shapeOf(a, p), north = shapeOf(b, q);
      if (east === north) continue;
      const base = { a, b, p, q, x0: r.int(-1, 1), y0: r.int(-1, 1), opts: [] as Shape[] };
      const f = sliceF(base), zs = [-2, -1, 0, 1, 2].flatMap((x) => [-2, -1, 0, 1, 2].map((y) => f(x, y)));
      if (Math.min(...zs) < 0 || Math.max(...zs) > 3.2) continue;
      const third = r.pick((['cup', 'cap', 'up', 'down'] as Shape[]).filter((s) => s !== east && s !== north));
      return { ...base, opts: r.shuffle([east, north, third]) };
    }
  },
  scene: (i) => {
    const f = sliceF(i), P: V3 = [i.x0, i.y0, f(i.x0, i.y0)];
    return scene3([{ k: 'floor', size: 5, step: 0.5 }, ...axes3(), ...mesh(f, 'given'),
      { k: 'point3', at: P, role: 'accent', size: 0.09, label: 'P' },
      { k: 'arrow3', from: P, to: [P[0] + 1.3, P[1], P[2]], role: 'x', label: 'east' }], { distance: 8.5, target: [0, 0, 1] });
  },
  widget: (i) => ({ k: 'choice', options: i.opts.map(shapeOption) }),
  truth: (i) => i.opts.indexOf(shapeOf(i.a, i.p)),
  reveal: (i) => [wireY(sliceF(i), i.y0, 'truth')],
  hints: (i) => {
    const f = sliceF(i), P: V3 = [i.x0, i.y0, f(i.x0, i.y0)];
    return [
      [ring3(P, 0.25)],
      [nudge3([P[0], P[1], P[2] + 0.35], [P[0] + 1.2, P[1], P[2] + 0.35], 'east only')],
      [{ k: 'plane3', point: [0, i.y0, 1.5], normal: [0, 1, 0], size: 4.4, role: 'hint', opacity: 0.18 }, note3([2.4, i.y0, 3.2], 'cut here')],
      [wireY(f, i.y0, 'hint')],
    ];
  },
  misconceptions: [{ test: (p, i) => i.opts[p] === shapeOf(i.b, i.q), hint: () => [note3([0, 0, 3.5], 'east, not north')] }],
});

interface EastI { a: number; b: number; q: number; c: number; X: number; Y: number }
const eastF = (i: EastI, x: number, y: number) => i.c + i.a * x + i.b * y + i.q * x * y;
const EAST_VIEW: Box = [-1.4, -1.3, 8.8, 7.3];
const slopeEast = defineProbe<EastI, number>({
  id: 'calculus.partial/slope-east', concept: 'calculus.partial', pattern: 'set-value', prompt: 'How much does f change per step east?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { a: r.pick([-2, -1, 1, 2, 3]), b: r.pick([-2, -1, 1, 2]), q: r.pick([0.5, -0.5, 1, -1]), c: r.int(0, 6), X: r.int(1, 3), Y: r.int(1, 3) };
      const se = i.a + i.q * i.Y, sn = i.b + i.q * i.X;
      if (se === 0 || Math.abs(se) > 4.5 || se === sn || se === eastF(i, i.X + 1, i.Y)) continue;
      return i;
    }
  },
  scene: (i) => scene2(EAST_VIEW, ...mapLines(),
    ...[0, 1, 2, 3, 4].flatMap((x) => [0, 1, 2, 3, 4].map((y) => txt(mapW(x, y), n(eastF(i, x, y)), 17))),
    { k: 'circle', c: mapW(i.X, i.Y), r: 0.45, role: 'accent' }, txt([i.X * MS - 0.55, i.Y * MS + 0.5], 'P', 15, 'accent'),
    arr([7.0, 5.4], [8.2, 5.4], 'given', 2.5), txt([7.6, 5.05], 'east', 14), arr([7.0, 5.4], [7.0, 6.6], 'fixed', 2), txt([7.0, 6.95], 'north', 13, 'fixed')),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => i.a + i.q * i.Y,
  reveal: (i) => {
    const se = i.a + i.q * i.Y, A = mapW(i.X, i.Y), B = mapW(i.X + 1, i.Y);
    return [truthArrow([A[0] + 0.45, A[1] + 0.35], [B[0] - 0.45, B[1] + 0.35]), truthText([(A[0] + B[0]) / 2, A[1] + 0.7], `${se > 0 ? '+' : ''}${n(se)} per step`, 14)];
  },
  hints: (i) => {
    const A = mapW(i.X, i.Y), B = mapW(i.X + 1, i.Y);
    return [
      [ring(A, 0.5), ring(B, 0.5)],
      [nudge([A[0] + 0.4, A[1] - 0.45], [B[0] - 0.4, B[1] - 0.45], 'east only')],
      [poly(rectPts(-0.6, A[1] - 0.42, 6.6, A[1] + 0.42), 'hint', 2, { closed: true }), note([3, A[1] + 0.75], 'y stays fixed', 14)],
      [note([(A[0] + B[0]) / 2, A[1] - 0.85], 'f(E) − f(P)', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === i.b + i.q * i.X, hint: (i) => [note([3, i.Y * MS + 0.75], 'east, not north')] },
    { test: (p, i) => p === eastF(i, i.X + 1, i.Y), hint: (i) => [note([3, i.Y * MS + 0.75], 'change, not value')] },
  ],
});

// ═════════════════════════ calculus.gradient ═════════════════════════
/** The part of the line a·x + b·y = d inside the box, or null. */
function lineInBox(a: number, b: number, d: number, bx: Box): [V2, V2] | null {
  const pts: V2[] = [];
  if (Math.abs(b) > 1e-9) for (const x of [bx[0], bx[2]]) { const y = (d - a * x) / b; if (y >= bx[1] - 1e-9 && y <= bx[3] + 1e-9) pts.push([x, y]); }
  if (Math.abs(a) > 1e-9) for (const y of [bx[1], bx[3]]) { const x = (d - b * y) / a; if (x >= bx[0] - 1e-9 && x <= bx[2] + 1e-9) pts.push([x, y]); }
  if (pts.length < 2) return null;
  let best: [V2, V2] = [pts[0]!, pts[1]!], bd = -1;
  for (const p of pts) for (const q of pts) { const dd = dist(p, q); if (dd > bd) { bd = dd; best = [p, q]; } }
  return bd > 1e-6 ? best : null;
}
interface PlaneI { a: number; b: number; c: number; px: number; py: number }
const PL_VIEW: Box = [-4.4, -3.6, 4.4, 3.6];
const PL_BOX: Box = [-4.3, -3.5, 4.3, 3.5];
const planeContours = (i: PlaneI, role: Role = 'fixed', width = 1.5, labels = true): El2[] => {
  const corners: V2[] = [[PL_BOX[0], PL_BOX[1]], [PL_BOX[2], PL_BOX[1]], [PL_BOX[0], PL_BOX[3]], [PL_BOX[2], PL_BOX[3]]];
  const vals = corners.map(([x, y]) => i.a * x + i.b * y + i.c), g2 = i.a * i.a + i.b * i.b, g = Math.sqrt(g2);
  const out: El2[] = [];
  for (let k = Math.ceil(Math.min(...vals)); k <= Math.floor(Math.max(...vals)); k++) {
    const L = lineInBox(i.a, i.b, k - i.c, PL_BOX);
    if (!L) continue;
    out.push(seg(L[0], L[1], role, width));
    if (!labels) continue;
    for (const sgn of [1, -1]) {
      const Q: V2 = [i.px + (sgn * 3 * i.b) / g, i.py - (sgn * 3 * i.a) / g], t = (k - i.c - (i.a * Q[0] + i.b * Q[1])) / g2, at: V2 = [Q[0] + t * i.a, Q[1] + t * i.b];
      if (inBox(at, [PL_BOX[0] + 0.3, PL_BOX[1] + 0.3, PL_BOX[2] - 0.3, PL_BOX[3] - 0.3])) { out.push(txt(at, n(k), 13, 'fixed')); break; }
    }
  }
  return out;
};
const gradPlane = defineProbe<PlaneI, V2>({
  id: 'calculus.gradient/steepest-arrow', concept: 'calculus.gradient', pattern: 'place-vector', prompt: 'Draw the steepest-uphill arrow at P.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const vals = [-2, -1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2], a = r.pick(vals), b = r.pick(vals), g = Math.hypot(a, b);
      if (g < 1 || g > 2.1 || a === b) continue;
      return { a, b, c: r.int(-2, 2), px: r.int(-1, 1), py: r.int(-1, 1) };
    }
  },
  scene: (i) => scene2(PL_VIEW, gridEl(), ...planeContours(i), pt([i.px, i.py], 'accent', 7, 'P')),
  widget: (i) => ({ k: 'vector', from: [i.px, i.py], start: [i.px - 0.5, i.py - 0.5], snap: 0.5 }),
  truth: (i) => [i.px + i.a, i.py + i.b],
  tolerance: 0.35,
  reveal: (i) => [truthArrow([i.px, i.py], [i.px + i.a, i.py + i.b], '∇f')],
  hints: (i) => {
    const P = P2(i.px, i.py), g = Math.hypot(i.a, i.b);
    return [
      [ring(P, 0.4)],
      [nudge(P, [P[0] + (0.8 * i.a) / g, P[1] + (0.8 * i.b) / g], '⊥ contours')],
      [arr(P, [P[0] + 1, P[1]], 'hint', 2.5), note([P[0] + 0.5, P[1] - 0.45], `east: f ${i.a >= 0 ? '+' : '−'} ${n(Math.abs(i.a))}`, 14)],
      [arr(P, [P[0], P[1] + 1], 'hint', 2.5), note([P[0] - 1.25, P[1] + 0.6], `north: f ${i.b >= 0 ? '+' : '−'} ${n(Math.abs(i.b))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist(p, [i.px - i.a, i.py - i.b]) < 0.35, hint: (i) => [note(clampV([i.px, i.py + 1.6], PL_VIEW), 'uphill: f grows')] },
    { test: (p, i) => dist(p, [i.px + i.b, i.py + i.a]) < 0.35, hint: (i) => [note(clampV([i.px, i.py + 1.6], PL_VIEW), 'x part = ∂f/∂x')] },
    { test: (p, i) => dist(p, [i.px - i.b, i.py + i.a]) < 0.35 || dist(p, [i.px + i.b, i.py - i.a]) < 0.35, hint: (i) => [note(clampV([i.px, i.py + 1.6], PL_VIEW), 'cross the contours')] },
  ],
});

interface EllI { A: number; B: number; px: number; py: number }
const ellGrad = (i: EllI): V2 => [(-2 * i.px) / i.A, (-2 * i.py) / i.B];
const ELL_VIEW: Box = [-4.4, -3.4, 4.4, 3.4];
const ELL_BOX: Box = [-4.3, -3.3, 4.3, 3.3];
const ellipse = (i: { A: number; B: number }, r: number, c: V2 = [0, 0]) => (s: number): V2 => [c[0] + r * Math.sqrt(i.A) * Math.cos(s), c[1] + r * Math.sqrt(i.B) * Math.sin(s)];
const gradEllipse = defineProbe<EllI, number>({
  id: 'calculus.gradient/uphill-direction', concept: 'calculus.gradient', pattern: 'set-angle', prompt: 'Point the steepest way uphill from P.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [A, B] = r.pick([[4, 1], [1, 4], [6, 1.5], [1.5, 6]] as [number, number][]);
      const i = { A, B, px: r.pick([-2.5, -2, -1.5, -1, 1, 1.5, 2, 2.5]), py: r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]) };
      const rp = Math.sqrt(i.px ** 2 / A + i.py ** 2 / B), g = ellGrad(i);
      if (rp < 0.6 || rp > 2.2 || angleDiff(Math.atan2(g[1], g[0]), Math.atan2(-i.py, -i.px)) < 20 * DEG) continue;
      return i;
    }
  },
  scene: (i) => scene2(ELL_VIEW, gridEl(), ...[0.5, 1, 1.5, 2, 2.5, 3].flatMap((rr) => plotP(ellipse(i, rr), 0, 2 * PI, ELL_BOX, 'fixed', 1.5)),
    pt([0, 0], 'given', 5, 'peak'), pt([i.px, i.py], 'accent', 7, 'P'),
    ...([[1, '−1'], [1.5, '−2.25'], [2, '−4']] as const).map(([rr, lab]): El2 => {
      const at: V2 = i.A > i.B ? [0.35, (i.py > 0 ? -1 : 1) * rr * Math.sqrt(i.B)] : [(i.px > 0 ? -1 : 1) * rr * Math.sqrt(i.A), 0.3];
      return { k: 'text', at, text: lab, role: 'fixed', size: 12 };
    })),
  widget: (i) => ({ k: 'angle', center: [i.px, i.py], radius: 1.3, start: Math.atan2(i.py, i.px) }),
  truth: (i) => { const g = ellGrad(i); return Math.atan2(g[1], g[0]); },
  reveal: (i) => { const g = normalize(ellGrad(i)); return [truthArrow([i.px, i.py], [i.px + 1.3 * g[0]!, i.py + 1.3 * g[1]!], '∇f')]; },
  hints: (i) => {
    const P = P2(i.px, i.py), rp = Math.sqrt(i.px ** 2 / i.A + i.py ** 2 / i.B), t = normalize([-i.py / i.B, i.px / i.A]), g = ellGrad(i);
    return [
      [ring(P, 0.35), ...plotP(ellipse(i, rp), 0, 2 * PI, ELL_BOX, 'hint', 2.5)],
      [...plotP(ellipse(i, Math.max(0.3, rp - 0.5)), 0, 2 * PI, ELL_BOX, 'hint', 2, { dash: true }), note(clampV([P[0], P[1] + (P[1] > 0 ? 0.75 : -0.75)], ELL_VIEW), 'next one up', 14)],
      [seg([P[0] - t[0]! * 1.4, P[1] - t[1]! * 1.4], [P[0] + t[0]! * 1.4, P[1] + t[1]! * 1.4], 'hint', 2.5), note(clampV([P[0] + t[0]! * 1.6, P[1] + t[1]! * 1.6 + 0.3], ELL_VIEW), '⊥ to this', 14)],
      [arr(P, [P[0] + g[0] * 0.6, P[1]], 'hint', 2.5), arr(P, [P[0], P[1] + g[1] * 0.6], 'hint', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, Math.atan2(-i.py, -i.px)) < 8 * DEG, hint: (i) => [note(clampV([i.px, i.py - 1.1], ELL_VIEW), '⊥ contour, not peak')] },
    { test: (p, i) => { const g = ellGrad(i); return angleDiff(p, Math.atan2(g[1], g[0]) + PI) < 20 * DEG; }, hint: (i) => [note(clampV([i.px, i.py - 1.1], ELL_VIEW), 'uphill, not down')] },
  ],
});

// ═════════════════════════ calculus.jacobian-matrix ═════════════════════════
interface WarpI { al: number; be: number; x0: number; y0: number; e: number }
const warpF = (i: { al: number; be: number }) => (x: number, y: number): V2 => [x + (i.al * y * y) / 4, y + (i.be * x * x) / 4];
const warpJ = (i: WarpI): number[][] => [[1, (i.al * i.y0) / 2], [(i.be * i.x0) / 2, 1]];
const colOf = (J: number[][], k: number): V2 => [J[0]![k]!, J[1]![k]!];
const OL: V2 = [-4.1, 0], OR: V2 = [3.9, 0];
const at = (o: V2, p: V2): V2 => [o[0] + p[0], o[1] + p[1]];
const WARP_VIEW: Box = [-7.7, -3.6, 7.7, 3.85];
const domainGrid = (): El2[] => [-2, -1, 0, 1, 2].flatMap((k) => [seg(at(OL, [k, -2]), at(OL, [k, 2]), 'fixed', 1.2), seg(at(OL, [-2, k]), at(OL, [2, k]), 'fixed', 1.2)]);
const imageGrid = (F: (x: number, y: number) => V2, role: Role = 'fixed', width = 1.3): El2[] => [-2, -1, 0, 1, 2].flatMap((k) => [
  ...plotP((s) => at(OR, F(k, s)), -2, 2, WARP_VIEW, role, width, {}, 40), ...plotP((s) => at(OR, F(s, k)), -2, 2, WARP_VIEW, role, width, {}, 40)]);
/** The marked cell has side 0.5, small enough that the straight (Jacobian) image of its edge nearly matches the curved one. */
const WE_H = 0.5;
const weEnd = (i: WarpI): V2 => { const f = at(OR, warpF(i)(i.x0, i.y0)), c = colOf(warpJ(i), i.e); return [f[0] + WE_H * c[0], f[1] + WE_H * c[1]]; };
const warpEdge = defineProbe<WarpI, V2>({
  id: 'calculus.jacobian-matrix/edge-image', concept: 'calculus.jacobian-matrix', pattern: 'place-vector', prompt: 'Draw the edge’s straight-line image.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { al: r.pick([1, -1]), be: r.pick([1, -1]), x0: r.int(-2, 1), y0: r.int(-2, 1), e: r.int(0, 1) };
      if ((i.e === 0 ? i.x0 : i.y0) === 0 || Math.abs(i.be * i.x0 - i.al * i.y0) < 1) continue;
      return i;
    }
  },
  scene: (i) => {
    const F = warpF(i), p = P2(i.x0, i.y0), e: V2 = i.e === 0 ? [WE_H, 0] : [0, WE_H], o: V2 = i.e === 0 ? [0, WE_H] : [WE_H, 0];
    return scene2(WARP_VIEW, ...domainGrid(), ...imageGrid(F),
      poly(rectPts(i.x0, i.y0, i.x0 + WE_H, i.y0 + WE_H).map((q) => at(OL, q)), 'accent', 1.5, { closed: true, fill: true }),
      arr(at(OL, p), at(OL, [p[0] + e[0], p[1] + e[1]]), 'accent', 4), arr(at(OL, p), at(OL, [p[0] + o[0], p[1] + o[1]]), 'given', 2),
      pt(at(OR, F(i.x0, i.y0)), 'accent', 7),
      txt([OL[0], 3.4], 'before', 16, 'fixed'), txt([OR[0], 3.4], 'after the map', 16, 'fixed'), arr([-0.75, 0], [0.45, 0], 'fixed', 2), txt([-0.15, 0.45], 'F', 18, 'fixed'),
      txt([OL[0], -2.75], 'edge ½ long', 14, 'accent'));
  },
  widget: (i) => { const f = at(OR, warpF(i)(i.x0, i.y0)); return { k: 'vector', from: f, start: [f[0] - 0.5, f[1] - 0.6], snap: 0.05 }; },
  truth: weEnd,
  tolerance: 0.15,
  reveal: (i) => {
    const F = warpF(i), f = at(OR, F(i.x0, i.y0)), J = warpJ(i), c1 = colOf(J, 0), c2 = colOf(J, 1), h = WE_H;
    const cell = [...Array.from({ length: 9 }, (_, k): V2 => [i.x0 + (h * k) / 8, i.y0]), ...Array.from({ length: 9 }, (_, k): V2 => [i.x0 + h, i.y0 + (h * k) / 8]),
      ...Array.from({ length: 9 }, (_, k): V2 => [i.x0 + h - (h * k) / 8, i.y0 + h]), ...Array.from({ length: 9 }, (_, k): V2 => [i.x0, i.y0 + h - (h * k) / 8])].map(([x, y]) => at(OR, F(x, y)));
    return [poly(cell, 'hint', 2, { closed: true }),
      poly([f, [f[0] + h * c1[0], f[1] + h * c1[1]], [f[0] + h * (c1[0] + c2[0]), f[1] + h * (c1[1] + c2[1])], [f[0] + h * c2[0], f[1] + h * c2[1]]], 'truth', 2.5, { closed: true }),
      truthArrow(f, weEnd(i), '½ J·edge'), truthText([OR[0], -3.3], '≈ warped cell', 14)];
  },
  hints: (i) => {
    const F = warpF(i), f = at(OR, F(i.x0, i.y0)), c = normalize(colOf(warpJ(i), i.e)), end = at(OR, i.e === 0 ? F(i.x0 + WE_H, i.y0) : F(i.x0, i.y0 + WE_H));
    const line = i.e === 0 ? plotP((s) => at(OR, F(s, i.y0)), -2, 2, WARP_VIEW, 'hint', 2.5, {}, 40) : plotP((s) => at(OR, F(i.x0, s)), -2, 2, WARP_VIEW, 'hint', 2.5, {}, 40);
    return [
      [ring(at(OL, [i.x0 + WE_H / 2, i.y0 + WE_H / 2]), 0.6), ring(f, 0.4)],
      [...line, note([OR[0], -3.3], 'follow this line', 14)],
      [seg([f[0] - c[0]! * 1.6, f[1] - c[1]! * 1.6], [f[0] + c[0]! * 1.6, f[1] + c[1]! * 1.6], 'hint', 2, { dash: true }), note(clampV([f[0] + c[0]! * 1.9, f[1] + c[1]! * 1.9 + 0.3], WARP_VIEW), 'tangent', 14)],
      [mark(end, 'edge end')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const f = at(OR, warpF(i)(i.x0, i.y0)), c = colOf(warpJ(i), i.e); return dist(p, [f[0] + c[0], f[1] + c[1]]) < 0.15; }, hint: () => [note([OR[0], -3.3], 'half-size edge', 14)] },
    { test: (p, i) => { const f = at(OR, warpF(i)(i.x0, i.y0)), c = colOf(warpJ(i), 1 - i.e); return dist(p, [f[0] + WE_H * c[0], f[1] + WE_H * c[1]]) < 0.15; }, hint: () => [note([OR[0], -3.3], 'the other edge', 14)] },
    { test: (p, i) => { const f = at(OR, warpF(i)(i.x0, i.y0)), c = colOf(transpose(warpJ(i)), i.e); return dist(p, [f[0] + WE_H * c[0], f[1] + WE_H * c[1]]) < 0.12; }, hint: () => [note([OR[0], -3.3], 'column, not row', 14)] },
  ],
});

/** J is not printed: two value tables give f₁ and f₂ at P, one step east and one step north, so J's entries are the changes. */
interface JchI { J: number[]; perm: number[]; v1: number; v2: number }
const jOpt = (J: number[], k: number): number[] => (k === 0 ? J : k === 1 ? [J[0]!, J[2]!, J[1]!, J[3]!] : [J[0]!, -J[1]!, -J[2]!, J[3]!]);
const paraEls = (M: number[], role: Role, fill = true): El2[] => {
  const c1: V2 = [M[0]!, M[2]!], c2: V2 = [M[1]!, M[3]!];
  return [poly([[0, 0], c1, [c1[0] + c2[0], c1[1] + c2[1]], c2], role, 2, { closed: true, fill }), arr([0, 0], c1, role === 'truth' ? 'truth' : 'x', 3), arr([0, 0], c2, role === 'truth' ? 'truth' : 'y', 3)];
};
const jchView = (J: number[]): Box => {
  const xs = [0], ys = [0];
  for (let k = 0; k < 3; k++) { const M = jOpt(J, k); xs.push(M[0]!, M[1]!, M[0]! + M[1]!); ys.push(M[2]!, M[3]!, M[2]! + M[3]!); }
  const x0 = Math.min(...xs) - 0.45, x1 = Math.max(...xs) + 0.45, y0 = Math.min(...ys) - 0.35, y1 = Math.max(...ys) + 0.35;
  return [x0, y0, x1, y1];
};
const JCH_VIEW: Box = [-1.3, -1.6, 7.6, 3.2];
const JT: [V2, V2] = [[3.0, 0.2], [5.6, 0.2]];
const JSTEP = 1.25;
/** One value table: f at P (corner), at P + east (right) and at P + north (up), joined in the square's colours. */
const valueTable = (o: V2, name: string, vP: number, vE: number, vN: number): El2[] => [
  seg([o[0] + 0.3, o[1]], [o[0] + JSTEP - 0.35, o[1]], 'x', 2.5), seg([o[0], o[1] + 0.25], [o[0], o[1] + JSTEP - 0.25], 'y', 2.5),
  txt(o, n(vP), 16), txt([o[0] + JSTEP, o[1]], n(vE), 16), txt([o[0], o[1] + JSTEP], n(vN), 16),
  txt([o[0] + 0.75, o[1] + 1.95], name, 18, 'accent'),
];
const jacobianPick = defineProbe<JchI, number>({
  id: 'calculus.jacobian-matrix/pick-shape', concept: 'calculus.jacobian-matrix', pattern: 'pick-picture', prompt: 'Which shape does the small square become?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const J = [r.pick([0.5, 1, 1.5, 2]), r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([0.5, 1, 1.5, 2])];
      if (J[1] === J[2] || J[2] === -J[1]! || J[0]! * J[3]! - J[1]! * J[2]! < 0.5) continue;
      return { J, perm: r.shuffle([0, 1, 2]), v1: r.int(1, 5), v2: r.int(1, 5) };
    }
  },
  scene: ({ J, v1, v2 }) => scene2(JCH_VIEW, gridEl(),
    poly(rectPts(0, 0, 1, 1), 'given', 2, { closed: true, fill: true }),
    arr([0, 0], [1, 0], 'x', 3.5), arr([0, 0], [0, 1], 'y', 3.5), txt([1.05, -0.4], 'east', 14, 'x'), txt([-0.55, 1.05], 'north', 14, 'y'), txt([-0.3, -0.3], 'P', 15),
    ...valueTable(JT[0], 'f₁', v1, v1 + J[0]!, v1 + J[1]!), ...valueTable(JT[1], 'f₂', v2, v2 + J[2]!, v2 + J[3]!),
    txt([4.3, -1.05], 'F = (f₁, f₂)', 15, 'fixed')),
  widget: ({ J, perm }) => ({ k: 'choice', options: perm.map((k) => scene2(jchView(J), gridEl(), ...paraEls(jOpt(J, k), 'accent'))) }),
  truth: ({ perm }) => perm.indexOf(0),
  reveal: ({ J }) => [...paraEls(J, 'truth', false), { k: 'matrix', at: [1.9, 2.55], rows: [[J[0]!, J[1]!], [J[2]!, J[3]!]], role: 'truth' }],
  hints: ({ J }) => [
    [ring([JT[0][0] + JSTEP / 2, JT[0][1]], 0.85), ring([JT[1][0] + JSTEP / 2, JT[1][1]], 0.85)],
    [note([1.2, -1.15], 'east changes: column 1', 14)],
    [arr([0, 0], [J[0]!, J[2]!], 'hint', 3, `east: (${n(J[0]!)}, ${n(J[2]!)})`)],
    [arr([0, 0], [J[1]!, J[3]!], 'hint', 3, `north: (${n(J[1]!)}, ${n(J[3]!)})`)],
  ],
  misconceptions: [
    { test: (p, i) => i.perm[p] === 1, hint: () => [note([4.3, 2.75], 'columns, not rows')] },
    { test: (p, i) => i.perm[p] === 2, hint: () => [note([4.3, 2.75], 'check the signs')] },
  ],
});

// ═════════════════════════ calculus.vector-derivative ═════════════════════════
interface ProjI { vx: number; vy: number; g: number; t0: number }
const projP = (i: ProjI, t: number): V2 => [0.5 + i.vx * t, i.vy * t - (i.g * t * t) / 2];
const projV = (i: ProjI): V2 => [i.vx, i.vy - i.g * i.t0];
const PROJ_VIEW: Box = [-0.6, -1.1, 8.6, 5.7];
const pathVelocity = defineProbe<ProjI, V2>({
  id: 'calculus.vector-derivative/path-velocity', concept: 'calculus.vector-derivative', pattern: 'place-vector', prompt: 'Draw the velocity at the marked time.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [vy, g] = r.pick([[2, 1], [3, 2], [4, 2], [3, 1], [2, 2]] as [number, number][]), vx = r.pick([1, 1.5, 2]), T = (2 * vy) / g;
      if (0.5 + vx * T > 7.8) continue;
      const i = { vx, vy, g, t0: r.int(1, 2 * T - 1) / 2 }, P = projP(i, i.t0), v = projV(i), tip: V2 = [P[0] + v[0], P[1] + v[1]];
      if (!inBox(tip, [-0.3, -0.8, 8.3, 5.4])) continue;
      return i;
    }
  },
  scene: (i) => {
    const T = (2 * i.vy) / i.g, ks = Array.from({ length: 2 * T + 1 }, (_, k) => k / 2);
    return scene2(PROJ_VIEW, gridEl(), ...plotP((t) => projP(i, t), 0, T, PROJ_VIEW, 'fixed', 1.5),
      ...ks.map((t) => pt(projP(i, t), 'given', 4)),
      ...ks.filter((t) => Number.isInteger(t)).map((t) => txt([projP(i, t)[0], projP(i, t)[1] - 0.4], `${t} s`, 12, 'fixed')),
      pt(projP(i, i.t0), 'accent', 7, `t = ${n(i.t0)}`));
  },
  widget: (i) => { const P = projP(i, i.t0); return { k: 'vector', from: P, start: [P[0] + 0.4, P[1] - 0.9], snap: 0.1 }; },
  truth: (i) => { const P = projP(i, i.t0), v = projV(i); return [P[0] + v[0], P[1] + v[1]]; },
  tolerance: 0.3,
  reveal: (i) => { const P = projP(i, i.t0), v = projV(i); return [truthArrow(P, [P[0] + v[0], P[1] + v[1]], 'v')]; },
  hints: (i) => {
    const P = projP(i, i.t0), v = normalize(projV(i)), A = projP(i, i.t0 - 0.5), B = projP(i, i.t0 + 0.5);
    return [
      [ring(P, 0.4)],
      [nudge(P, [P[0] + v[0]! * 0.8, P[1] + v[1]! * 0.8], 'along path')],
      [ring(A, 0.25), ring(B, 0.25), note(clampV([P[0], P[1] + 1.3], PROJ_VIEW), 'dots: ½ s apart', 14)],
      [arr(A, B, 'hint', 2.5), note(clampV([(A[0] + B[0]) / 2 + 0.3, (A[1] + B[1]) / 2 - 0.6], PROJ_VIEW), 'covers 1 s', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const P = projP(i, i.t0), v = projV(i); return dist(p, [P[0] + v[0] / 2, P[1] + v[1] / 2]) < 0.3; }, hint: (i) => [note(clampV([projP(i, i.t0)[0], projP(i, i.t0)[1] + 1.9], PROJ_VIEW), 'per 1 second', 14)] },
    { test: (p, i) => { const P = projP(i, i.t0), v = projV(i); return dist(p, [P[0] - v[0], P[1] - v[1]]) < 0.35; }, hint: (i) => [note(clampV([projP(i, i.t0)[0], projP(i, i.t0)[1] + 1.9], PROJ_VIEW), 'forward in time', 14)] },
  ],
});

interface CompI { vx: number; m: number; k: number; t0: number; X0: number; Y0: number }
const compX = (i: CompI, t: number) => i.X0 + i.vx * (t - i.t0);
const compY = (i: CompI, t: number) => i.Y0 + i.m * (t - i.t0) + i.k * (t - i.t0) ** 2;
const CO: V2 = [3.2, 0];
const COMP_VIEW: Box = [-10.3, -5.25, 6.6, 5.4];
const compPanel = (cy: number, f: (t: number) => number, role: Role): El2[] => [
  ...[0, 1, 2, 3, 4].map((t) => seg([-9 + t, cy - 2.2], [-9 + t, cy + 2.2], 'fixed', 1, { opacity: 0.4 })),
  ...[-2, -1, 1, 2].map((v) => seg([-9, cy + v], [-5, cy + v], 'fixed', 1, { opacity: 0.4 })),
  arr([-9, cy], [-4.6, cy], 'fixed', 1.5), seg([-9, cy - 2.2], [-9, cy + 2.2], 'fixed', 1.5),
  txt([-4.55, cy - 0.35], 't', 14, 'fixed'),
  ...plot((t) => cy + f(t), -9, -5, [-9, cy - 2.2, -5, cy + 2.2], role, 2.5),
];
const componentVelocity = defineProbe<CompI, V2>({
  id: 'calculus.vector-derivative/component-graphs', concept: 'calculus.vector-derivative', pattern: 'place-vector', prompt: 'Draw the velocity from the two graphs.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { vx: r.pick([-1, -0.5, 0.5, 1]), m: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), k: r.pick([0.25, -0.25]), t0: r.pick([1, 1.5, 2, 2.5, 3]), X0: r.pick([-1, -0.5, 0, 0.5, 1]), Y0: r.pick([-1, -0.5, 0, 0.5, 1]) };
      if (i.vx === i.m || [0, 1, 2, 3, 4].some((t) => Math.abs(compX(i, t)) > 2.3 || Math.abs(compY(i, t)) > 2.3)) continue;
      return i;
    }
  },
  scene: (i) => scene2(COMP_VIEW,
    ...compPanel(2.6, (t) => compX(i, t + 9), 'x'), ...compPanel(-2.6, (t) => compY(i, t + 9), 'y'),
    txt([-9.75, 2.6], 'x', 20, 'x'), txt([-9.75, -2.6], 'y', 20, 'y'),
    seg([-9 + i.t0, 0.3], [-9 + i.t0, 4.9], 'accent', 1.2, { dash: true }), seg([-9 + i.t0, -4.9], [-9 + i.t0, -0.3], 'accent', 1.2, { dash: true }),
    txt([-9 + i.t0, 5.15], 't₀', 15, 'accent'),
    pt([-9 + i.t0, 2.6 + i.X0], 'accent', 5), pt([-9 + i.t0, -2.6 + i.Y0], 'accent', 5),
    ...[-3, -2, -1, 0, 1, 2, 3].flatMap((k) => [seg(at(CO, [k, -3]), at(CO, [k, 3]), 'fixed', k === 0 ? 1.5 : 1, { opacity: k === 0 ? 1 : 0.4 }), seg(at(CO, [-3, k]), at(CO, [3, k]), 'fixed', k === 0 ? 1.5 : 1, { opacity: k === 0 ? 1 : 0.4 })]),
    txt(at(CO, [3.3, -0.3]), 'x', 15, 'x'), txt(at(CO, [0.3, 3.3]), 'y', 15, 'y'),
    ...plotP((t) => at(CO, [compX(i, t), compY(i, t)]), 0, 4, [CO[0] - 3, -3, CO[0] + 3, 3], 'given', 2.5),
    pt(at(CO, [i.X0, i.Y0]), 'accent', 7, 't₀')),
  widget: (i) => { const P = at(CO, [i.X0, i.Y0]); return { k: 'vector', from: P, start: [P[0] + 0.3, P[1] - 2], snap: 0.1 }; },
  truth: (i) => { const P = at(CO, [i.X0, i.Y0]); return [P[0] + i.vx, P[1] + i.m]; },
  tolerance: 0.3,
  reveal: (i) => { const P = at(CO, [i.X0, i.Y0]); return [truthArrow(P, [P[0] + i.vx, P[1] + i.m], 'v')]; },
  hints: (i) => {
    const P = at(CO, [i.X0, i.Y0]);
    return [
      [ring([-9 + i.t0, 2.6 + i.X0], 0.4), ring([-9 + i.t0, -2.6 + i.Y0], 0.4)],
      [note([-7, 5.05], 'x′ = slope of x', 14), note([-7, 0], 'y′ = slope of y', 14)],
      [slopeSeg([-9 + i.t0, 2.6 + i.X0], i.vx, 0.8, 'hint', 3), slopeSeg([-9 + i.t0, -2.6 + i.Y0], i.m, 0.8, 'hint', 3)],
      [arr(P, [P[0] + i.vx, P[1]], 'hint', 2.5, 'x′')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const P = at(CO, [i.X0, i.Y0]); return dist(p, [P[0] + i.m, P[1] + i.vx]) < 0.3; }, hint: () => [note(at(CO, [0, -3.6]), 'x′ goes sideways', 14)] },
    { test: (p, i) => { const P = at(CO, [i.X0, i.Y0]); return Math.hypot(i.X0 - i.vx, i.Y0 - i.m) > 0.5 && dist(p, [P[0] + i.X0, P[1] + i.Y0]) < 0.3; }, hint: () => [note(at(CO, [0, -3.6]), 'slopes, not values', 14)] },
  ],
});

// ═════════════════════════ calculus.matrix-derivative ═════════════════════════
interface SpinI { th: number; w: number }
const SPIN_L = 2;
const SPIN_VIEW: Box = [-3.6, -3.4, 6.8, 3.4];
const spinProbe = (axis: 0 | 1) => {
  const dirOf = (th: number): V2 => (axis === 0 ? [Math.cos(th * DEG), Math.sin(th * DEG)] : [-Math.sin(th * DEG), Math.cos(th * DEG)]);
  const tipOf = (i: SpinI): V2 => { const d = dirOf(i.th); return [SPIN_L * d[0], SPIN_L * d[1]]; };
  const velOf = (i: SpinI): V2 => { const d = dirOf(i.th); return [-i.w * SPIN_L * d[1], i.w * SPIN_L * d[0]]; };
  const name = axis === 0 ? 'x tip' : 'y tip';
  return defineProbe<SpinI, V2>({
    id: `calculus.matrix-derivative/${axis === 0 ? 'x' : 'y'}-tip-velocity`, concept: 'calculus.matrix-derivative', pattern: 'place-vector',
    prompt: `Draw the velocity of the ${axis === 0 ? 'x' : 'y'}-axis tip.`, difficulty: axis === 0 ? 2 : 3,
    generate: (r) => ({ th: r.pick(Array.from({ length: 24 }, (_, k) => k * 15).filter((d) => d % 90 !== 0)), w: r.pick([1, -1, 0.5, -0.5]) }),
    scene: (i) => {
      const c = Math.cos(i.th * DEG), s = Math.sin(i.th * DEG), a0 = i.th * DEG + (axis === 0 ? 0.35 : PI / 2 + 0.35), a1 = a0 + i.w * 1.1;
      return scene2(SPIN_VIEW, gridEl(), { k: 'frame', pose: { t: i.th * DEG, x: 0, y: 0 }, len: SPIN_L, role: 'given' },
        { k: 'arc', c: [0, 0], r: 0.75, a0, a1, role: 'given' },
        arr([0.75 * Math.cos(a1 - i.w * 0.1), 0.75 * Math.sin(a1 - i.w * 0.1)], [0.75 * Math.cos(a1 + i.w * 0.05), 0.75 * Math.sin(a1 + i.w * 0.05)], 'given', 2),
        txt([4.8, 2.95], `ω = ${n(i.w)} rad/s`, 16), txt([3.9, 1.75], 'R =', 18), { k: 'matrix', at: [4.35, 2.3], rows: [[c, -s], [s, c]].map((r) => r.map((v) => Math.round(v * 10) / 10)) },
        txt([4.8, -2.9], 'axis length 2', 14, 'fixed'),
        pt(tipOf(i), 'accent', 7, name));
    },
    widget: (i) => { const T = tipOf(i), d = dirOf(i.th); return { k: 'vector', from: T, start: [T[0] - 0.5 * d[0], T[1] - 0.5 * d[1]], snap: 0.1 }; },
    truth: (i) => { const T = tipOf(i), v = velOf(i); return [T[0] + v[0], T[1] + v[1]]; },
    tolerance: 0.3,
    reveal: (i) => {
      const T = tipOf(i), v = velOf(i), c = Math.cos(i.th * DEG), s = Math.sin(i.th * DEG);
      // column `axis` of Ṙ is the tip velocity of a unit axis: the length-2 tip moves twice as fast
      const col: V2 = [v[0] / SPIN_L, v[1] / SPIN_L];
      return [truthArrow([0, 0], col, `Ṙ column ${axis + 1}`), seg(T, [T[0] + col[0], T[1] + col[1]], 'truth', 2, { dash: true }),
        truthArrow(T, [T[0] + v[0], T[1] + v[1]], 'v = 2 × column'), truthText([3.9, -0.5], 'Ṙ =', 18), { k: 'matrix', at: [4.35, 0.05], rows: [[-i.w * s, -i.w * c], [i.w * c, -i.w * s]].map((r) => r.map((v) => Math.round(v * 10) / 10)), role: 'truth' }];
    },
    hints: (i) => {
      const T = tipOf(i), v = normalize(velOf(i));
      return [
        [ring(T, 0.4)],
        [nudge(T, [T[0] + v[0]! * 0.9, T[1] + v[1]! * 0.9], i.w > 0 ? 'turning ↺' : 'turning ↻')],
        [seg([0, 0], T, 'hint', 3), note(clampV([T[0] * 0.5 - v[0]! * 0.5, T[1] * 0.5 - v[1]! * 0.5], SPIN_VIEW), '⊥ the axis', 14)],
        [note([4.8, -2.4], `speed ${n(Math.abs(i.w))} × 2 = ${n(Math.abs(i.w) * SPIN_L)}`, 14)],
      ];
    },
    misconceptions: [
      { test: (p, i) => { const T = tipOf(i), d = dirOf(i.th), L = Math.abs(i.w) * SPIN_L; return dist(p, [T[0] + L * d[0], T[1] + L * d[1]]) < 0.35; }, hint: () => [note([4.8, -1.9], 'tips go round', 14)] },
      { test: (p, i) => { const T = tipOf(i), v = velOf(i); return dist(p, [T[0] - v[0], T[1] - v[1]]) < 0.35; }, hint: () => [note([4.8, -1.9], 'check ω’s sign', 14)] },
      { test: (p, i) => { const T = tipOf(i), v = velOf(i); return dist(p, [T[0] + v[0] / SPIN_L, T[1] + v[1] / SPIN_L]) < 0.3; }, hint: () => [note([4.8, -1.9], 'speed = ω × 2', 14)] },
    ],
  });
};
const xTip = spinProbe(0), yTip = spinProbe(1);

/** A(t) with polynomial entries a_rc(t) = v + m·(t − t₀) + q·(t − t₀)², each drawn as a mini graph; Ȧ(t₀) has entries m. */
interface ColVI { v: number[]; m: number[]; q: number[]; k: number }
const CV_VIEW: Box = [-10.4, -4.4, 5.6, 4.3];
const CV_O: V2 = [2.6, 0];
const cvCell = (r: number, c: number): V2 => [-7.6 + c * 3.1, 1.75 - r * 3.4];
const cvEntry = (i: ColVI, j: number) => (u: number) => i.v[j]! + i.m[j]! * u + i.q[j]! * u * u;
const cvCol = (i: ColVI, k: number, u = 0): V2 => [cvEntry(i, k)(u), cvEntry(i, 2 + k)(u)];
const cvDot = (i: ColVI, k: number): V2 => [i.m[k]!, i.m[2 + k]!];
const CV_NAMES = ['a₁₁', 'a₁₂', 'a₂₁', 'a₂₂'];
/** Mini graph of entry j over t₀ ± 1 (1 world unit per unit of t and of value), centred on its value at t₀. */
const cvMini = (i: ColVI, j: number, role: Role): El2[] => {
  const C = cvCell(Math.floor(j / 2), j % 2), f = cvEntry(i, j);
  return [
    ...[-1, -0.5, 0, 0.5, 1].map((u) => seg([C[0] + u, C[1] - 1.2], [C[0] + u, C[1] + 1.2], 'fixed', 1, { opacity: u === 0 ? 0.7 : 0.3 })),
    ...[-1, -0.5, 0, 0.5, 1].map((w) => seg([C[0] - 1.1, C[1] + w], [C[0] + 1.1, C[1] + w], 'fixed', 1, { opacity: 0.3 })),
    ...plot((x) => C[1] + f(x - C[0]) - i.v[j]!, C[0] - 1.1, C[0] + 1.1, [C[0] - 1.15, C[1] - 1.25, C[0] + 1.15, C[1] + 1.25], role, 2.5),
    pt(C, role, 5), txt([C[0] - 0.75, C[1] + 1.45], CV_NAMES[j]!, 14, j % 2 === 0 ? 'x' : 'y'), txt([C[0] + 0.55, C[1] + 1.45], `= ${n(i.v[j]!)}`, 13, 'fixed'),
  ];
};
const columnVelocity = defineProbe<ColVI, V2>({
  id: 'calculus.matrix-derivative/column-velocity', concept: 'calculus.matrix-derivative', pattern: 'place-vector', prompt: 'Draw how fast this column’s tip moves.', difficulty: 3,
  promptFor: (i) => `Draw how fast column ${i.k + 1}’s tip moves.`,
  generate: (r) => {
    for (;;) {
      const v = [0, 1, 2, 3].map(() => r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2])), m = [0, 1, 2, 3].map(() => r.pick([-1, -0.5, 0, 0.5, 1])), q = [0, 1, 2, 3].map(() => r.pick([-0.25, 0, 0.25]));
      const i = { v, m, q, k: r.int(0, 1) }, c = cvCol(i, i.k), d = cvDot(i, i.k), row: V2 = [m[2 * i.k]!, m[2 * i.k + 1]!];
      if (Math.hypot(d[0], d[1]) < 0.7 || Math.hypot(c[0], c[1]) < 1 || dist(d, row) < 0.5 || dist(d, c) < 0.5) continue;
      if ([-0.5, 0, 0.5].some((u) => { const g = cvCol(i, i.k, u), h = cvCol(i, 1 - i.k, u); return Math.max(Math.abs(g[0]), Math.abs(g[1]), Math.abs(h[0]), Math.abs(h[1])) > 2.4; })) continue;
      if (Math.abs(c[0] + d[0]) > 2.7 || Math.abs(c[1] + d[1]) > 3.4 || dist(d, [c[0] > 0 ? -0.4 : 0.4, -0.9]) < 0.6) continue;
      return i;
    }
  },
  scene: (i) => {
    const ghost = (k: number, u: number): El2 => ({ k: 'arrow', from: at(CV_O, [0, 0]), to: at(CV_O, cvCol(i, k, u)), role: k === 0 ? 'x' : 'y', width: 1.5, opacity: 0.3 });
    return scene2(CV_VIEW,
      ...[0, 1, 2, 3].flatMap((j) => cvMini(i, j, 'given')), txt([-9.85, 0.05], 'A(t)', 17),
      txt([-7.6, -3.95], 'each graph: t₀ ± 1', 13, 'fixed'),
      ...[-3, -2, -1, 0, 1, 2, 3].flatMap((k) => [seg(at(CV_O, [k, -3.5]), at(CV_O, [k, 3.5]), 'fixed', k === 0 ? 1.5 : 1, { opacity: k === 0 ? 1 : 0.35 }), seg(at(CV_O, [-3, k]), at(CV_O, [3, k]), 'fixed', k === 0 ? 1.5 : 1, { opacity: k === 0 ? 1 : 0.35 })]),
      ghost(0, -0.5), ghost(0, 0.5), ghost(1, -0.5), ghost(1, 0.5),
      arr(CV_O, at(CV_O, cvCol(i, 0)), 'x', 3.5, 'col 1'), arr(CV_O, at(CV_O, cvCol(i, 1)), 'y', 3.5, 'col 2'),
      txt([CV_O[0], 3.95], 'faint: t₀ ± ½', 13, 'fixed'));
  },
  widget: (i) => { const T = at(CV_O, cvCol(i, i.k)); return { k: 'vector', from: T, start: [T[0] + (T[0] > CV_O[0] ? -0.4 : 0.4), T[1] - 0.9], snap: 0.1 }; },
  truth: (i) => { const T = at(CV_O, cvCol(i, i.k)), d = cvDot(i, i.k); return [T[0] + d[0], T[1] + d[1]]; },
  tolerance: 0.3,
  reveal: (i) => {
    const T = at(CV_O, cvCol(i, i.k)), d = cvDot(i, i.k);
    return [arr(T, [T[0] + d[0], T[1]], 'truth', 2, `${n(d[0])}`), arr([T[0] + d[0], T[1]], [T[0] + d[0], T[1] + d[1]], 'truth', 2, `${n(d[1])}`),
      truthArrow(T, [T[0] + d[0], T[1] + d[1]], `Ȧ column ${i.k + 1}`)];
  },
  hints: (i) => {
    const T = at(CV_O, cvCol(i, i.k)), d = cvDot(i, i.k), js = [i.k, 2 + i.k];
    return [
      js.map((j) => ring(cvCell(Math.floor(j / 2), j % 2), 1.35)),
      js.map((j) => slopeSeg(cvCell(Math.floor(j / 2), j % 2), i.m[j]!, 0.8, 'hint', 3)),
      [arr(T, [T[0] + d[0], T[1]], 'hint', 2.5, 'top slope')],
      [arr([T[0] + d[0], T[1]], [T[0] + d[0], T[1] + d[1]], 'hint', 2.5, 'bottom slope')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const T = at(CV_O, cvCol(i, i.k)), c = cvCol(i, i.k); return dist(p, [T[0] + c[0], T[1] + c[1]]) < 0.3; }, hint: () => [note([CV_O[0], -3.95], 'derivative, not value', 14)] },
    { test: (p, i) => { const T = at(CV_O, cvCol(i, i.k)); return dist(p, [T[0] + i.m[2 * i.k]!, T[1] + i.m[2 * i.k + 1]!]) < 0.3; }, hint: () => [note([CV_O[0], -3.95], 'columns, not rows', 14)] },
  ],
});

// ═════════════════════════ calculus.product-rule ═════════════════════════
interface RectI { a: number; b: number; da: number; db: number }
const rgView = ({ a, b, da, db }: RectI): Box => [-1.6, -1.4, a + 0.35 * da + 3.4, b + 0.35 * db + 1.5];
const growRect = defineProbe<RectI, number>({
  id: 'calculus.product-rule/growing-rectangle', concept: 'calculus.product-rule', pattern: 'set-value', prompt: 'How fast is the area growing?', difficulty: 2,
  generate: (r) => ({ a: r.int(2, 5), b: r.int(2, 5), da: r.pick([0.5, 1, 1.5, 2]), db: r.pick([0.5, 1, 1.5, 2]) }),
  scene: ({ a, b, da, db }) => {
    const ra = a + 0.35 * da, tb = b + 0.35 * db;
    return scene2(rgView({ a, b, da, db }),
      poly(rectPts(0, 0, a, b), 'given', 2.5, { closed: true, fill: true }), txt([a / 2, b / 2], `A = ${a * b}`, 18),
      poly(rectPts(a, 0, ra, b), 'accent', 1.5, { closed: true, fill: true, dash: true }), poly(rectPts(0, b, a, tb), 'accent', 1.5, { closed: true, fill: true, dash: true }),
      poly(rectPts(a, b, ra, tb), 'fixed', 1, { closed: true, fill: true }),
      txt([a / 2, -0.55], `a = ${a}`, 16), txt([-0.85, b / 2], `b = ${b}`, 16),
      arr([ra + 0.15, b / 2], [ra + 1.0, b / 2], 'accent', 2.5), txt([ra + 0.95, b / 2 + 0.5], `a′ = ${n(da)} /s`, 15, 'accent'),
      arr([a / 2, tb + 0.15], [a / 2, tb + 0.95], 'accent', 2.5), txt([a / 2 + 1.5, tb + 0.6], `b′ = ${n(db)} /s`, 15, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ a, b, da, db }) => da * b + a * db,
  reveal: ({ a, b, da, db }) => [truthText([a / 2 + 1, -1.15], `${n(da)}·${b} + ${a}·${n(db)} = ${n(da * b + a * db)}`, 17)],
  hints: ({ a, b, da, db }) => {
    const t = da * b + a * db;
    return [
      [ring([a + 0.175 * da, b / 2], 0.7), ring([a / 2, b + 0.175 * db], 0.7)],
      [note([a / 2, b / 2 - 0.65], 'two strips grow', 14)],
      [note([a + 0.35 * da + 1.7, -0.95], `between ${n(t - 2)} and ${n(t + 1.5)}`, 14)],
      [note([a + 0.35 * da + 1.0, b / 2 - 0.55], `a′·b = ${n(da * b)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, da, db }) => p !== da * b + a * db && p === da * db, hint: ({ a, b }) => [note([a / 2, b / 2 + 0.65], 'strips, not corner', 14)] },
    { test: (p, { a, b, da, db }) => p !== da * b + a * db && (p === da * b || p === a * db), hint: ({ a, b }) => [note([a / 2, b / 2 + 0.65], 'both strips grow', 14)] },
  ],
});

interface ProdI { m1: number; F: number; m2: number; G: number; x0: number }
const PROD_VIEW: Box = [-3.6, -3.4, 3.6, 4.2];
const PROD_BOX: Box = [-3.5, -3.3, 3.5, 4.1];
const prodFns = (i: ProdI) => {
  const f = (x: number) => i.F + i.m1 * (x - i.x0), g = (x: number) => i.G + i.m2 * (x - i.x0);
  return { f, g, h: (x: number) => f(x) * g(x), s: i.m1 * i.G + i.F * i.m2 };
};
const productTangent = defineProbe<ProdI, number>({
  id: 'calculus.product-rule/product-slope', concept: 'calculus.product-rule', pattern: 'set-angle', prompt: 'Turn the line to touch f·g.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { m1: r.pick([-1, -0.5, 0.5, 1]), m2: r.pick([-1, -0.5, 0.5, 1]), F: r.pick([-1, 0.5, 1, 1.5, 2]), G: r.pick([-1, 0.5, 1, 1.5, 2]), x0: r.int(-1, 1) };
      const s = i.m1 * i.G + i.F * i.m2, H = i.F * i.G;
      if (Math.abs(s) > 2.5 || Math.abs(i.F - i.G) < 0.8 || Math.abs(H - i.F) < 0.8 || Math.abs(H - i.G) < 0.8 || H < -2.5 || H > 3.5) continue;
      if (lineErr(Math.atan(s), Math.atan(i.m1 * i.m2)) < 12 * DEG || lineErr(Math.atan(s), Math.atan(i.m1 * i.G)) < 8 * DEG || lineErr(Math.atan(s), Math.atan(i.F * i.m2)) < 8 * DEG) continue;
      return i;
    }
  },
  scene: (i) => {
    const { f, g, h } = prodFns(i), H = i.F * i.G;
    const lf = labelSpot(f, [3.2, -3.2], PROD_BOX), lg = labelSpot(g, [-3.2, 3.2], PROD_BOX), lh = labelSpot(h, [2.8, -2.8, 2.2, -2.2], PROD_BOX);
    return scene2(PROD_VIEW, gridEl(),
      ...plot(f, -3.5, 3.5, PROD_BOX, 'given', 2.5), ...plot(g, -3.5, 3.5, PROD_BOX, 'y', 2.5), ...plot(h, -3.5, 3.5, PROD_BOX, 'accent', 3),
      txt([lf[0], lf[1] + 0.4], 'f', 18), txt([lg[0], lg[1] + 0.4], 'g', 18, 'y'), txt([lh[0] + 0.2, lh[1] + 0.45], 'f·g', 18, 'accent'),
      pt([i.x0, i.F], 'given', 5, `f = ${n(i.F)}`), pt([i.x0, i.G], 'y', 5, `g = ${n(i.G)}`), pt([i.x0, H], 'accent', 7));
  },
  widget: (i) => ({ k: 'angle', center: [i.x0, i.F * i.G], radius: 1.4, start: PI / 2 }),
  truth: (i) => Math.atan(prodFns(i).s),
  judge: lineJudge((i: ProdI) => prodFns(i).s),
  reveal: (i) => { const s = prodFns(i).s, Q = P2(i.x0, i.F * i.G); return [slopeSeg(Q, s, 2, 'truth', 3), truthText(clampV([Q[0], Q[1] - 1.2], PROD_VIEW), `${n(i.m1)}·${n(i.G)} + ${n(i.F)}·${n(i.m2)} = ${n(s)}`, 15)]; },
  hints: (i) => {
    const { s } = prodFns(i), Q = P2(i.x0, i.F * i.G);
    return [
      [ring([i.x0, i.F], 0.4), ring([i.x0, i.G], 0.4)],
      [note(clampV([Q[0] + 1.6, Q[1] + 1.1], PROD_VIEW), 'f′g + fg′', 15)],
      [slopeSeg(Q, s - 0.6, 1.5, 'hint', 2, { dash: true }), slopeSeg(Q, s + 0.45, 1.5, 'hint', 2, { dash: true })],
      [note(clampV([Q[0] + 1.6, Q[1] + 0.55], PROD_VIEW), `f′·g = ${n(i.m1 * i.G)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, Math.atan(i.m1 * i.m2)) < 5 * DEG, hint: (i) => [note(clampV([i.x0, 3.7], PROD_VIEW), 'not f′·g′')] },
    { test: (p, i) => lineErr(p, Math.atan(i.m1 * i.G)) < 4 * DEG || lineErr(p, Math.atan(i.F * i.m2)) < 4 * DEG, hint: (i) => [note(clampV([i.x0, 3.7], PROD_VIEW), 'both factors change')] },
  ],
});

// ═════════════════════════ calculus.path-cost ═════════════════════════
interface MudI { sy: number; ey: number; hs: number[]; mud: number[]; perm: number[] }
const MUD_VIEW: Box = [-0.9, -1.5, 8.9, 6.3];
const MUD_ROLES: Role[] = ['given', 'x', 'y'];
const mudPath = (i: MudI, k: number): V2[] => { const c1 = 1 + k, c2 = 7 - k, h = i.hs[k]!; return [[0, i.sy], [c1, i.sy], [c1, h], [c2, h], [c2, i.ey], [8, i.ey]]; };
function mudCost(i: MudI, k: number): { len: number; cost: number } {
  const pts = mudPath(i, k), [x0, y0, x1, y1] = i.mud as [number, number, number, number];
  let len = 0, inMud = 0;
  for (let j = 0; j + 1 < pts.length; j++) {
    const a = pts[j]!, b = pts[j + 1]!;
    len += Math.abs(b[0] - a[0]) + Math.abs(b[1] - a[1]);
    if (a[1] === b[1] && a[1] > y0 && a[1] < y1) inMud += Math.max(0, Math.min(Math.max(a[0], b[0]), x1) - Math.max(Math.min(a[0], b[0]), x0));
    if (a[0] === b[0] && a[0] > x0 && a[0] < x1) inMud += Math.max(0, Math.min(Math.max(a[1], b[1]), y1) - Math.max(Math.min(a[1], b[1]), y0));
  }
  return { len, cost: len + 2 * inMud };
}
const mudBase = (i: MudI): El2[] => {
  const [x0, y0, x1, y1] = i.mud as [number, number, number, number];
  return [gridEl(), ...[0, 1, 2].map(() => poly(rectPts(x0, y0, x1, y1), 'fixed', 1.5, { closed: true, fill: true })),
    pt([0, i.sy], 'given', 7, 'start'), pt([8, i.ey], 'given', 7, 'end')];
};
const drawMud = (i: MudI, k: number, role: Role, width: number): El2[] => {
  const off = (k - 1) * 0.07, pts = mudPath(i, k).map(([x, y]): V2 => [x + off, y + off]), h = i.hs[k]!;
  return [poly(pts, role, width), txt([4 + (k - 1) * 0.9, h + 0.35], `${k + 1}`, 17, role)];
};
const cheapestPath = defineProbe<MudI, number>({
  id: 'calculus.path-cost/cheapest-path', concept: 'calculus.path-cost', pattern: 'pick-picture', prompt: 'Which path collects the smallest total cost?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const x0 = r.int(1, 5) + 0.5, y0 = r.int(-1, 3) + 0.5;
      const i: MudI = { sy: r.int(1, 4), ey: r.int(1, 4), hs: r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 3), mud: [x0, y0, Math.min(7.5, x0 + r.int(1, 3)), Math.min(5.5, y0 + r.int(1, 2))], perm: r.shuffle([0, 1, 2]) };
      const cs = [0, 1, 2].map((k) => mudCost(i, k)), costs = cs.map((c) => c.cost), sorted = [...costs].sort((a, b) => a - b);
      if (sorted[1]! - sorted[0]! < 2) continue;
      const best = costs.indexOf(sorted[0]!), lens = cs.map((c) => c.len), minLen = Math.min(...lens);
      if (costs.every((c, k) => c === lens[k])) continue;
      if (r() < 0.7 && (lens.filter((l) => l === minLen).length > 1 || lens[best] === minLen)) continue;
      return i;
    }
  },
  scene: (i) => scene2(MUD_VIEW, ...mudBase(i), ...[0, 1, 2].flatMap((k) => drawMud(i, k, MUD_ROLES[k]!, 3)), txt([1.8, 5.95], 'grey mud: cost 3', 14), txt([6.2, 5.95], 'elsewhere: cost 1', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.perm.map((k) => scene2(MUD_VIEW, ...mudBase(i), ...drawMud(i, k, 'accent', 4))) }),
  truth: (i) => { const costs = [0, 1, 2].map((k) => mudCost(i, k).cost); return i.perm.indexOf(costs.indexOf(Math.min(...costs))); },
  reveal: (i) => [0, 1, 2].map((k) => truthText([4 + (k - 1) * 0.9 + 0.55, i.hs[k]! - 0.35], `${mudCost(i, k).cost}`, 15)),
  hints: (i) => {
    const [x0, y0, x1, y1] = i.mud as [number, number, number, number], lens = [0, 1, 2].map((k) => mudCost(i, k).len), sh = lens.indexOf(Math.min(...lens));
    return [
      [ring([(x0 + x1) / 2, (y0 + y1) / 2], Math.max(x1 - x0, y1 - y0) / 2 + 0.4)],
      [note([1.6, -0.8], 'mud: 3 per step', 14)],
      [0, 1, 2].map((k) => note([4 + (k - 1) * 0.9 - 0.15, i.hs[k]! - 0.35], `${lens[k]} long`, 12)),
      [note([6.4, -0.8], `${sh + 1}: costs ${mudCost(i, sh).cost}`, 14)],
    ];
  },
  misconceptions: [{
    test: (p, i) => { const cs = [0, 1, 2].map((k) => mudCost(i, k)), k = i.perm[p]!, minLen = Math.min(...cs.map((c) => c.len)); return cs[k]!.len === minLen && cs[k]!.cost !== Math.min(...cs.map((c) => c.cost)); },
    hint: () => [note([4, -1.25], 'mud triples cost', 14)],
  }],
});

interface StretchPI { L: number; c: number; h: number; x1: number; span: number; straighten: boolean }
const SP_Y = 3.4;
const spBump = (i: StretchPI): V2[] => [[2, SP_Y], [i.x1, SP_Y], [i.x1, SP_Y + i.h], [i.x1 + i.span, SP_Y + i.h], [i.x1 + i.span, SP_Y], [2 + i.L, SP_Y]];
const spStraight = (i: StretchPI): V2[] => [[2, SP_Y], [2 + i.L, SP_Y]];
const spScores = (i: StretchPI) => { const s = i.c * i.L, b = i.c * (i.L + 2 * i.h); return i.straighten ? { old: b, neu: s } : { old: s, neu: b }; };
const SP_VIEW: Box = [-0.8, -1.6, 24.8, 7.6];
const stretchScore = defineProbe<StretchPI, number>({
  id: 'calculus.path-cost/stretch-score', concept: 'calculus.path-cost', pattern: 'place-point', prompt: 'Where does the new path’s score land?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const L = r.pick([6, 8, 10]), span = r.pick([2, 3, 4]), i = { L, c: r.pick([1, 2]), h: r.pick([1, 2, 3]), span, x1: 2 + r.int(1, L - span - 1), straighten: r.int(0, 1) === 1 };
      if (i.c * (L + 2 * i.h) > 24) continue;
      return i;
    }
  },
  scene: (i) => {
    const { old } = spScores(i), oldPts = i.straighten ? spBump(i) : spStraight(i), newPts = i.straighten ? spStraight(i) : spBump(i);
    const top: V2 = [i.x1 + i.span / 2, SP_Y + i.h + 0.4], low: V2 = [2 + i.L / 2 + (i.x1 + i.span / 2 > 2 + i.L / 2 ? -2 : 2), SP_Y - 0.45];
    return scene2(SP_VIEW, { k: 'numberline', from: 0, to: 24, step: 1, role: 'fixed' },
      poly(oldPts, 'fixed', 5, { dash: true }), poly(newPts, 'accent', 3),
      txt(i.straighten ? top : low, 'old', 15, 'fixed'), txt(i.straighten ? low : top, 'new', 15, 'accent'),
      pt([2, SP_Y], 'given', 6, 'A'), pt([2 + i.L, SP_Y], 'given', 6, 'B'),
      txt([18.5, 6.4], `cost ${i.c} per unit`, 16), txt([18.5, 5.6], 'score = total cost', 14, 'fixed'),
      pt([old, 0], 'fixed', 7), txt([old, 0.6], `old ${old}`, 14, 'fixed'), txt([12, -1.25], 'score', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'value', min: 0, max: 24, step: 1, start: spScores(i).old, display: 'numberline' }),
  truth: (i) => spScores(i).neu,
  reveal: (i) => [truthPoint([spScores(i).neu, 0], `new ${spScores(i).neu}`)],
  hints: (i) => {
    const { old, neu } = spScores(i), d = Math.sign(neu - old);
    return [
      [ring([i.x1 + i.span / 2, SP_Y + i.h / 2], Math.max(i.span, i.h) / 2 + 0.5)],
      [nudge([old, 1.3], [old + d * 3, 1.3], d > 0 ? 'longer → more' : 'shorter → less')],
      [bracket(d > 0 ? neu - 2 : neu - 1, d > 0 ? neu + 1 : neu + 2, -0.85)],
      [note([i.x1 + i.span / 2, SP_Y + i.h + 1.1], `${i.straighten ? '−' : '+'}${2 * i.h} length`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { old, neu } = spScores(i); return p !== neu && p === old + Math.sign(neu - old) * i.c * i.h; }, hint: (i) => [note([i.x1 + i.span / 2, SP_Y + i.h + 1.7], 'up and back', 14)] },
    { test: (p, i) => { const { old, neu } = spScores(i); return i.c === 2 && p !== neu && p === old + Math.sign(neu - old) * 2 * i.h; }, hint: (i) => [note([i.x1 + i.span / 2, SP_Y + i.h + 1.7], `× ${i.c} per unit`, 14)] },
  ],
});

// ═════════════════════════ calculus.integration-by-parts ═════════════════════════
interface IbpI { ga: number; fa: number; W: number; H: number; p: number }
const ibpCurve = (i: IbpI) => (g: number) => i.fa + i.H * Math.max(0, (g - i.ga) / i.W) ** i.p;
const ibpNums = (i: IbpI) => {
  const gb = i.ga + i.W, fb = i.fa + i.H, under = i.W * i.fa + (i.W * i.H) / (i.p + 1), tot = gb * fb - i.ga * i.fa;
  return { gb, fb, under, tot, other: tot - under };
};
const curvePts = (i: IbpI, N = 40) => Array.from({ length: N + 1 }, (_, k): V2 => { const g = i.ga + (i.W * k) / N; return [g, ibpCurve(i)(g)]; });
const underPoly = (i: IbpI): V2[] => [[i.ga, 0], ...curvePts(i), [i.ga + i.W, 0]];
const leftPoly = (i: IbpI): V2[] => [[0, i.fa], ...curvePts(i), [0, i.fa + i.H]];
function centroid(pts: readonly V2[]): V2 {
  let A = 0, cx = 0, cy = 0;
  for (let k = 0; k < pts.length; k++) {
    const a = pts[k]!, b = pts[(k + 1) % pts.length]!, cr = a[0] * b[1] - b[0] * a[1];
    A += cr; cx += (a[0] + b[0]) * cr; cy += (a[1] + b[1]) * cr;
  }
  return Math.abs(A) < 1e-9 ? pts[0]! : [cx / (3 * A), cy / (3 * A)];
}
const IBP_VIEW: Box = [-0.9, -1.0, 8.3, 6.1];
const ibpAxes = (): El2[] => [gridEl(), txt([7.9, -0.45], 'g', 17, 'fixed'), txt([-0.5, 5.75], 'f', 17, 'fixed')];
const areaSwap = defineProbe<IbpI, number>({
  id: 'calculus.integration-by-parts/area-swap', concept: 'calculus.integration-by-parts', pattern: 'set-value', prompt: 'How big is the area marked ?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { ga: r.int(0, 1), fa: r.int(0, 1), W: r.pick([3, 6]), H: r.pick([3, 4]), p: r.pick([2, 0.5]) };
      if (i.ga + i.W > 7 || i.fa + i.H > 5) continue;
      const nn = ibpNums(i);
      if (Math.abs(nn.under - nn.other) < 1) continue;
      return i;
    }
  },
  scene: (i) => {
    const { gb, fb, other } = ibpNums(i), cu = centroid(underPoly(i)), cl = centroid(leftPoly(i));
    return scene2(IBP_VIEW, ...ibpAxes(),
      poly(underPoly(i), 'accent', 1, { closed: true, fill: true }), poly(leftPoly(i), 'y', 1, { closed: true, fill: true }),
      poly(curvePts(i), 'given', 3),
      txt(cu, '?', 28, 'accent'), txt(cl, `∫ g df = ${n(other)}`, 15, 'y'),
      pt([i.ga, i.fa], 'given', 6, `(${i.ga}, ${i.fa})`), pt([gb, fb], 'given', 6, `(${gb}, ${fb})`));
  },
  widget: () => ({ k: 'value', min: 0, max: 40, step: 1, start: 0, display: 'slider' }),
  truth: (i) => ibpNums(i).under,
  reveal: (i) => { const { tot, other, under } = ibpNums(i); return [truthText([(i.ga + i.W) / 2 + 0.3, -0.6], `∫ f dg = ${n(tot)} − ${n(other)} = ${n(under)}`, 16)]; },
  hints: (i) => {
    const { gb, fb, tot } = ibpNums(i);
    return [
      [ring(centroid(underPoly(i)), 0.6), ring(centroid(leftPoly(i)), 0.6)],
      [poly([[i.ga, 0], [gb, 0], [gb, fb], [0, fb], [0, i.fa], [i.ga, i.fa]], 'hint', 3, { closed: true }), note([gb / 2, fb + 0.45], 'together: the box', 14)],
      [note([gb / 2, fb + 0.9], `less than ${gb * fb}`, 14)],
      [note([gb / 2, fb + 1.35], `${gb}·${fb} − ${i.ga}·${i.fa} = ${n(tot)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === ibpNums(i).tot, hint: (i) => [note([(i.ga + i.W) / 2, -0.6], 'minus the other', 14)] },
    { test: (p, i) => i.ga * i.fa !== 0 && p === (i.ga + i.W) * (i.fa + i.H) - ibpNums(i).other, hint: (i) => [note([(i.ga + i.W) / 2, -0.6], 'minus the corner', 14)] },
    { test: (p, i) => p === ibpNums(i).other, hint: (i) => [note([(i.ga + i.W) / 2, -0.6], 'the other piece', 14)] },
  ],
});

/** Cards: 0 correct, 1 '+' sign, 2 derivative not moved, 3 (only when the start corner f(a)g(a) ≠ 0) forgets the corner. */
const PARTS_TXT = [
  ['[fg] − ∫ f′g', '[fg] + ∫ f′g', '[fg] − ∫ f g′', 'f(b)g(b) − ∫ f′g'],
  ['[fg] − ∫ f g′', '[fg] + ∫ f g′', '[fg] − ∫ f′g', 'f(b)g(b) − ∫ f g′'],
];
const PARTS_TARGET = ['∫ f g′ dx', '∫ f′ g dx'];
interface PartsI { I: IbpI; which: number; perm: number[] }
const PARTS_VIEW: Box = [-0.9, -1.4, 8.3, 6.9];
const hasCorner = (I: IbpI) => I.ga * I.fa > 0;
/** The boundary term's region: the box up to (g(b), f(b)) minus the start corner (g(a), f(a)). */
const boundaryPts = (I: IbpI, keepCorner = false): V2[] => {
  const { gb, fb } = ibpNums(I);
  return hasCorner(I) && !keepCorner ? [[I.ga, 0], [gb, 0], [gb, fb], [0, fb], [0, I.fa], [I.ga, I.fa]] : rectPts(0, 0, gb, fb);
};
const partsOption = (i: PartsI, k: number): Scene2 => {
  const I = i.I, target = i.which === 0 ? underPoly(I) : leftPoly(I), other = i.which === 0 ? leftPoly(I) : underPoly(I);
  const shade = k === 2 ? target : other, sign = k === 1 ? '+' : '−';
  return scene2([-0.6, -0.7, 7.2, 7.0], poly(boundaryPts(I, k === 3), 'given', 2.5, { closed: true }),
    hasCorner(I) && k !== 3 && poly(rectPts(0, 0, I.ga, I.fa), 'fixed', 1, { closed: true, dash: true }),
    poly(shade, 'accent', 1.5, { closed: true, fill: true }),
    poly(curvePts(I), 'given', 2), txt(centroid(shade), sign, 34, 'accent'), txt([3.3, 6.3], PARTS_TXT[i.which]![k]!, 20));
};
const partsPick = defineProbe<PartsI, number>({
  id: 'calculus.integration-by-parts/move-derivative', concept: 'calculus.integration-by-parts', pattern: 'pick-picture', prompt: 'Which rewrite moves the derivative correctly?', difficulty: 3,
  generate: (r) => {
    const I: IbpI = { ga: r.int(0, 1), fa: r.int(0, 1), W: r.pick([3, 4, 5]), H: r.pick([3, 4]), p: r.pick([0.5, 2]) };
    return { I, which: r.int(0, 1), perm: r.shuffle(hasCorner(I) ? [0, 1, 2, 3] : [0, 1, 2]) };
  },
  scene: ({ I, which }) => {
    const { gb, fb } = ibpNums(I), target = which === 0 ? underPoly(I) : leftPoly(I);
    return scene2(PARTS_VIEW, ...ibpAxes(), poly(rectPts(0, 0, gb, fb), 'fixed', 1.5, { closed: true, dash: true }),
      hasCorner(I) && poly(rectPts(0, 0, I.ga, I.fa), 'fixed', 1, { closed: true, fill: true }),
      hasCorner(I) && txt([I.ga / 2 + 0.2, -0.55], 'minus corner', 12, 'fixed'),
      poly(target, 'accent', 1, { closed: true, fill: true }), poly(curvePts(I), 'given', 3),
      pt([I.ga, I.fa], 'given', 5), pt([gb, fb], 'given', 5),
      txt(centroid(target), `${PARTS_TARGET[which]} = ?`, 17, 'accent'), txt([gb, fb + 0.45], 'f·g at end', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.perm.map((k) => partsOption(i, k)) }),
  truth: ({ perm }) => perm.indexOf(0),
  reveal: ({ which }) => [truthText([3.5, 6.45], `${PARTS_TARGET[which]} = ${PARTS_TXT[which]![0]}`, 18)],
  hints: ({ I, which }) => {
    const target = which === 0 ? underPoly(I) : leftPoly(I), other = which === 0 ? leftPoly(I) : underPoly(I);
    return [
      [ring(centroid(target), 0.8)],
      [poly(boundaryPts(I), 'hint', 3, { closed: true }), note([4.2, -0.75], 'box minus other', 14)],
      [poly(other, 'hint', 2, { closed: true, fill: true }), note(centroid(other), 'other piece', 14)],
      [note([4.2, -1.15], 'derivative moves over', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.perm[p] === 1, hint: () => [note([3.5, 6.45], 'pieces subtract', 15)] },
    { test: (p, i) => i.perm[p] === 2, hint: () => [note([3.5, 6.45], 'move the ′', 15)] },
    { test: (p, i) => i.perm[p] === 3, hint: () => [note([3.5, 6.45], '[fg] subtracts the corner', 15)] },
  ],
});

// ═════════════════════════ calculus.integral ═════════════════════════
interface SpeedI { knots: number[]; v: number[] }
const speedArea = (i: SpeedI) => i.knots.slice(1).reduce((s, t, k) => s + ((i.v[k]! + i.v[k + 1]!) / 2) * (t - i.knots[k]!), 0);
const SPD_VIEW: Box = [-1.3, -1.3, 9.3, 5.7];
const speedDistance = defineProbe<SpeedI, number>({
  id: 'calculus.integral/speed-distance', concept: 'calculus.integral', pattern: 'set-value', prompt: 'How far did the car go?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { knots: [0, r.int(2, 3), r.int(5, 6), 8], v: [r.int(0, 2), r.int(1, 4), r.int(0, 4), r.int(0, 4)] };
      if (new Set(i.v).size < 3 || speedArea(i) > 30) continue;
      return i;
    }
  },
  scene: (i) => scene2(SPD_VIEW, gridEl(), ...axisNums([2, 4, 6, 8], [1, 2, 3, 4]), poly(i.knots.map((t, k) => P2(t, i.v[k]!)), 'given', 3),
    txt([8.85, 0.4], 't (s)', 14, 'fixed'), txt([-0.55, 5.35], 'v (m/s)', 14, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 32, step: 0.5, start: 0, display: 'slider' }),
  truth: speedArea,
  reveal: (i) => [poly([[0, 0], ...i.knots.map((t, k) => P2(t, i.v[k]!)), [8, 0]], 'truth', 2, { closed: true, fill: true }), truthText([4, 5.2], `${n(speedArea(i))} m`, 20)],
  hints: (i) => {
    const A = speedArea(i), a0 = ((i.v[0]! + i.v[1]!) / 2) * i.knots[1]!;
    return [
      [poly([[0, 0], ...i.knots.map((t, k) => P2(t, i.v[k]!)), [8, 0]], 'hint', 1.5, { closed: true, fill: true })],
      [note([2.5, 5.25], 'area = distance', 15)],
      [note([6.2, 5.25], `between ${Math.floor(A) - 2} and ${Math.ceil(A) + 1}`, 15)],
      [...i.knots.slice(1, 3).map((t, k) => seg([t, 0], [t, i.v[k + 1]!], 'hint', 2)), note([i.knots[1]! / 2, Math.max(0.35, Math.min(i.v[0]!, i.v[1]!) / 2)], n(a0), 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p !== speedArea(i) && (p === i.v[3]! * 8 || p === Math.max(...i.v) * 8), hint: () => [note([4, 4.7], 'area, not a box', 15)] },
    { test: (p, i) => p !== speedArea(i) && p === i.v[3]!, hint: () => [note([4, 4.7], 'add it all up', 15)] },
  ],
});

interface RateI { rs: number[] }
const rateA = (i: RateI) => (t: number) => { let s = 0; for (let k = 0; k < 3; k++) s += i.rs[k]! * clamp(t - 2 * k, 0, 2); return s; };
const rateR = (i: RateI) => (t: number) => i.rs[Math.min(2, Math.floor(t / 2))]!;
const RT_N = 25, RT_DX = -8.6;
const RT_VIEW: Box = [-9.5, -3.4, 6.8, 4.6];
const panelGrid = (dx: number): El2[] => [
  ...[0, 1, 2, 3, 4, 5, 6].map((t) => seg([dx + t, -2.5], [dx + t, 3.5], 'fixed', 1, { opacity: 0.35 })),
  ...[-2, -1, 1, 2, 3].map((y) => seg([dx, y], [dx + 6, y], 'fixed', 1, { opacity: 0.35 })),
  arr([dx, 0], [dx + 6.45, 0], 'fixed', 1.5), seg([dx, -2.6], [dx, 3.6], 'fixed', 1.5),
  ...[2, 4, 6].map((t) => txt([dx + t, -0.3], `${t}`, 12, 'fixed')), txt([dx + 6.55, -0.35], 't', 13, 'fixed'),
  ...[-2, -1, 1, 2, 3].map((y) => txt([dx - 0.3, y], n(y), 12, 'fixed')),
];
const sketchTotal = defineProbe<RateI, number[]>({
  id: 'calculus.integral/sketch-total', concept: 'calculus.integral', pattern: 'sketch-curve', prompt: 'Sketch the total so far.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { rs: [0, 1, 2].map(() => r.pick([-1, -0.5, 0, 0.5, 1])) }, A = rateA(i), xs = xsOf(0, 6, RT_N);
      const sums = [2, 4, 6].map(A);
      if (new Set(i.rs).size < 2 || sums.some((s) => s < -2.5 || s > 3.5) || Math.max(...sums.map(Math.abs)) < 1) continue;
      if (rms(xs.map(A), xs.map(rateR(i))) < 1) continue;
      return i;
    }
  },
  scene: (i) => scene2(RT_VIEW, ...panelGrid(RT_DX), ...panelGrid(0),
    ...i.rs.map((rr, k) => poly(rectPts(RT_DX + 2 * k, 0, RT_DX + 2 * k + 2, rr), 'accent', 1, { closed: true, fill: true })),
    poly([0, 1, 2].flatMap((k): V2[] => [[RT_DX + 2 * k, i.rs[k]!], [RT_DX + 2 * k + 2, i.rs[k]!]]), 'given', 3),
    txt([RT_DX + 3, 4.15], 'rate', 17), txt([3, 4.15], 'total so far', 17, 'accent'), pt([0, 0], 'accent', 6)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: RT_N, yMin: -3, yMax: 4 }),
  truth: (i) => xsOf(0, 6, RT_N).map(rateA(i)),
  tolerance: 0.5,
  reveal: (i) => plot(rateA(i), 0, 6, [-0.1, -3.2, 6.1, 4.2], 'truth', 3.5),
  hints: (i) => {
    const A = rateA(i);
    return [
      [ring([RT_DX + 1, i.rs[0]! / 2], 1.0)],
      i.rs.map((rr, k) => nudge([2 * k + 0.4, A(2 * k) + 0.35], [2 * k + 1.6, A(2 * k) + 0.35 + 1.2 * rr])),
      i.rs.map((rr, k) => note([RT_DX + 2 * k + 1, rr >= 0 ? rr + 0.35 : rr - 0.35], `${rr > 0 ? '+' : rr < 0 ? '−' : ''}${n(Math.abs(2 * rr))}`, 15)),
      [mark([2, A(2)]), mark([4, A(4)])],
    ];
  },
  misconceptions: [{ test: (p, i) => rms(p, xsOf(0, 6, RT_N).map(rateR(i))) <= 0.5, hint: () => [note([3, 3.6], 'add up the area', 14)] }],
});

// ═════════════════════════ calculus.taylor ═════════════════════════
const TAY_VIEW: Box = [-4.4, -3.4, 7.6, 3.4];
const TAY_BOX: Box = [-4.3, -3.3, 3.2, 3.3];
const INSET: Box = [3.75, -1.55, 7.45, 2.15];
const IC: V2 = [5.6, 0.3], ZOOM = 6;
const bestLine = defineProbe<TanI, number>({
  id: 'calculus.taylor/best-line', concept: 'calculus.taylor', pattern: 'set-angle', prompt: 'Turn the line that best matches near P.', difficulty: 2,
  generate: (r) => ({ x0: r.pick([-1, 0]), y0: r.pick([-0.5, 0, 0.5]), s: r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), c2: r.pick([0.3, -0.3, 0.45, -0.45]), c3: r.pick([0, 0.06, -0.06]) }),
  scene: (i) => scene2(TAY_VIEW,
    ...[-4, -3, -2, -1, 0, 1, 2, 3].map((x) => seg([x, -3.3], [x, 3.3], 'fixed', 1, { opacity: x === 0 ? 0.9 : 0.35 })),
    ...[-3, -2, -1, 0, 1, 2, 3].map((y) => seg([-4.3, y], [3.2, y], 'fixed', 1, { opacity: y === 0 ? 0.9 : 0.35 })),
    ...plot((x) => tanF(i, x), -4.3, 3.2, TAY_BOX, 'given', 2.5),
    { k: 'circle', c: [i.x0, i.y0], r: 0.35, role: 'fixed', dash: true }, seg([i.x0 + 0.35, i.y0], [INSET[0], IC[1]], 'fixed', 1, { dash: true }),
    poly(rectPts(INSET[0], INSET[1], INSET[2], INSET[3]), 'fixed', 1.5, { closed: true }),
    ...plotP((u) => [IC[0] + ZOOM * u, IC[1] + ZOOM * (tanF(i, i.x0 + u) - i.y0)], -0.3, 0.3, INSET, 'given', 3),
    pt(IC, 'accent', 5), txt([IC[0], INSET[3] + 0.4], 'zoom ×6', 15, 'fixed'),
    pt([i.x0, i.y0], 'accent', 7, 'P')),
  widget: (i) => ({ k: 'angle', center: [i.x0, i.y0], radius: 1.6, start: PI / 2 }),
  truth: (i) => Math.atan(i.s),
  judge: lineJudge((i: TanI) => i.s),
  reveal: (i) => [slopeSeg([i.x0, i.y0], i.s, 2.4, 'truth', 3), slopeSeg(IC, i.s, 1.6, 'truth', 2.5), truthText([IC[0], INSET[1] - 0.45], `slope ${n(i.s)}`, 15)],
  hints: (i) => {
    const P = P2(i.x0, i.y0), mS = (tanF(i, i.x0 + 0.25) - i.y0) / 0.25;
    return [
      [ring(P, 0.45)],
      [ring(IC, 1.6), note([IC[0], INSET[1] - 0.45], 'looks straight', 14)],
      [slopeSeg(P, i.s - 0.55, 2, 'hint', 2, { dash: true }), slopeSeg(P, i.s + 0.4, 2, 'hint', 2, { dash: true })],
      [slopeSeg(P, mS, 2.4, 'hint', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, Math.atan(i.s) + PI / 2) < 10 * DEG, hint: (i) => [note(clampV([i.x0, i.y0 + 2.4], TAY_BOX), 'along the curve')] },
    { test: (p, i) => { const far = Math.atan((tanF(i, i.x0 + 2.5) - i.y0) / 2.5); return lineErr(far, Math.atan(i.s)) > 8 * DEG && lineErr(p, far) < 4 * DEG; }, hint: (i) => [note(clampV([i.x0, i.y0 + 2.4], TAY_BOX), 'near P only')] },
  ],
});

interface ParI { s: number; c2: number; c3: number; dk: number; perm: number[] }
const PAR_VIEW: Box = [-3.2, -2.6, 3.2, 2.6];
const parF = (i: ParI) => (u: number) => i.s * u + i.c2 * u * u + i.c3 * u ** 3;
const parQ = (i: ParI, k: number) => (u: number) => (k === 2 ? (i.s + i.dk) * u : i.s * u) + (k === 1 ? -i.c2 : i.c2) * u * u;
const bestParabola = defineProbe<ParI, number>({
  id: 'calculus.taylor/best-parabola', concept: 'calculus.taylor', pattern: 'pick-picture', prompt: 'Which parabola hugs the curve best near P?', difficulty: 3,
  generate: (r) => ({ s: r.pick([-1, -0.5, 0, 0.5, 1]), c2: r.pick([0.4, -0.4, 0.6, -0.6]), c3: r.pick([0.12, -0.12]), dk: r.pick([0.8, -0.8]), perm: r.shuffle([0, 1, 2]) }),
  scene: (i) => scene2(PAR_VIEW, gridEl(), ...plot(parF(i), -3.1, 3.1, PAR_VIEW, 'given', 3), pt([0, 0], 'accent', 7, 'P')),
  widget: (i) => ({ k: 'choice', options: i.perm.map((k) => scene2(PAR_VIEW, gridEl(), ...plot(parF(i), -3.1, 3.1, PAR_VIEW, 'given', 2.5), ...plot(parQ(i, k), -3.1, 3.1, PAR_VIEW, 'accent', 3.5), pt([0, 0], 'accent', 6))) }),
  truth: (i) => i.perm.indexOf(0),
  reveal: (i) => plot(parQ(i, 0), -3.1, 3.1, PAR_VIEW, 'truth', 3),
  hints: (i) => [
    [ring([0, 0], 0.45)],
    [note([-1.6, 2.2], 'match slope, bend', 15)],
    [slopeSeg([0, 0], i.s, 2.4, 'hint', 2, { dash: true })],
    [...plot(parQ(i, 0), -0.6, 0.6, PAR_VIEW, 'hint', 3.5), note([1.6, -2.2], i.c2 > 0 ? 'bends up' : 'bends down', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.perm[p] === 1, hint: () => [note([1.6, 2.2], 'match the bend', 15)] },
    { test: (p, i) => i.perm[p] === 2, hint: () => [note([1.6, 2.2], 'touch the tangent', 15)] },
  ],
});

// ═════════════════════════ calculus.linearization ═════════════════════════
interface ZoomI { al: number; be: number; x0: number; y0: number; perm: number[] }
const zJ = (i: ZoomI): number[][] => [[1, (i.al * i.y0) / 2], [(i.be * i.x0) / 2, 1]];
const zOpt = (J: number[][], k: number): number[][] => (k === 0 ? J : k === 1 ? transpose(J) : [[J[0]![0]!, -J[0]![1]!], [-J[1]![0]!, J[1]![1]!]]);
const ZG_VIEW: Box = [-3.7, -3.7, 3.7, 3.7];
const clipCircle = (pts: readonly V2[], c: V2, R: number, role: Role, width: number): El2[] => {
  const out: El2[] = [];
  let cur: V2[] = [];
  for (const p of pts) { if (Math.hypot(p[0] - c[0], p[1] - c[1]) <= R) cur.push(p); else { if (cur.length > 1) out.push(poly(cur, role, width)); cur = []; } }
  if (cur.length > 1) out.push(poly(cur, role, width));
  return out;
};
const lattice = (J: number[][], R = 2.2): El2[] => {
  const c1 = colOf(J, 0), c2 = colOf(J, 1), out: El2[] = [{ k: 'circle', c: [0, 0], r: R, role: 'fixed' }];
  for (let k = -4; k <= 4; k++) {
    const l1 = Array.from({ length: 61 }, (_, j): V2 => { const s = -4 + (8 * j) / 60; return [s * c1[0] + k * 0.6 * c2[0], s * c1[1] + k * 0.6 * c2[1]]; });
    const l2 = Array.from({ length: 61 }, (_, j): V2 => { const s = -4 + (8 * j) / 60; return [s * c2[0] + k * 0.6 * c1[0], s * c2[1] + k * 0.6 * c1[1]]; });
    out.push(...clipCircle(l1, [0, 0], R, k === 0 ? 'x' : 'fixed', k === 0 ? 3 : 1.3), ...clipCircle(l2, [0, 0], R, k === 0 ? 'y' : 'fixed', k === 0 ? 3 : 1.3));
  }
  return out;
};
const warpedGrid = (i: { al: number; be: number }, x0: number, y0: number): El2[] => {
  const F = warpF(i), ks = Array.from({ length: 11 }, (_, k) => -2.5 + k * 0.5);
  return [
    ...ks.flatMap((k) => [...plotP((s) => F(k, s), -2.5, 2.5, ZG_VIEW, 'fixed', 1.2, {}, 50), ...plotP((s) => F(s, k), -2.5, 2.5, ZG_VIEW, 'fixed', 1.2, {}, 50)]),
    ...plotP((s) => F(s, y0), -2.5, 2.5, ZG_VIEW, 'x', 3, {}, 50), ...plotP((s) => F(x0, s), -2.5, 2.5, ZG_VIEW, 'y', 3, {}, 50),
  ];
};
const zoomGrid = defineProbe<ZoomI, number>({
  id: 'calculus.linearization/zoom-grid', concept: 'calculus.linearization', pattern: 'pick-picture', prompt: 'Zoomed in, which grid does it look like?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { al: r.pick([1, -1]), be: r.pick([1, -1]), x0: r.pick([-2, -1, 1, 2]), y0: r.pick([-2, -1, 1, 2]), perm: r.shuffle([0, 1, 2]) };
      const J = zJ(i), a = J[0]![1]!, b = J[1]![0]!;
      if (a === b || a === -b) continue;
      return i;
    }
  },
  scene: (i) => { const f = warpF(i)(i.x0, i.y0); return scene2(ZG_VIEW, ...warpedGrid(i, i.x0, i.y0), { k: 'circle', c: f, r: 0.55, role: 'accent' }, txt([f[0], f[1] + 0.85], 'zoom', 15, 'accent')); },
  widget: (i) => ({ k: 'choice', options: i.perm.map((k) => scene2([-2.5, -2.5, 2.5, 2.5], ...lattice(zOpt(zJ(i), k)))) }),
  truth: (i) => i.perm.indexOf(0),
  reveal: (i) => {
    const f = warpF(i)(i.x0, i.y0), J = zJ(i), c1 = normalize(colOf(J, 0)), c2 = normalize(colOf(J, 1));
    const line = (c: number[], role: Role, w: number) => seg([f[0] - c[0]! * 1.5, f[1] - c[1]! * 1.5], [f[0] + c[0]! * 1.5, f[1] + c[1]! * 1.5], role, w);
    return [line(c1, 'truth', 7), line(c2, 'truth', 7), line(c1, 'x', 3), line(c2, 'y', 3), truthText(clampV([f[0] + 0.9, f[1] - 1.1], ZG_VIEW, 0.6), 'columns of J', 15)];
  },
  hints: (i) => {
    const f = warpF(i)(i.x0, i.y0), J = zJ(i), c1 = normalize(colOf(J, 0)), c2 = normalize(colOf(J, 1)), F = warpF(i);
    // an inset in the corner away from the zoom spot: the red and green curves near the spot, magnified ×3
    const C: V2 = [f[0] > 0 ? -2.45 : 2.45, f[1] > 0 ? -2.45 : 2.45], Z = 3, R = 1.05;
    const mag = (q: V2): V2 => [C[0] + Z * (q[0] - f[0]), C[1] + Z * (q[1] - f[1])];
    const piece = (g: (s: number) => V2, role: Role): El2[] => clipCircle(Array.from({ length: 41 }, (_, k) => mag(g(-0.4 + (0.8 * k) / 40))), C, R, role, 3);
    return [
      [ring(f, 0.8)],
      [{ k: 'circle', c: C, r: R + 0.05, role: 'hint', fill: true, opacity: 0.85 },
        ...piece((s) => F(i.x0 + s, i.y0), 'x'), ...piece((s) => F(i.x0, i.y0 + s), 'y'), note([C[0], C[1] + (C[1] > 0 ? -1.35 : 1.35)], 'zoom ×3', 13)],
      [note(clampV([f[0], f[1] - 1.0], ZG_VIEW), 'curves straighten', 14)],
      [nudge(f, [f[0] + c1[0]! * 0.9, f[1] + c1[1]! * 0.9]), nudge(f, [f[0] + c2[0]! * 0.9, f[1] + c2[1]! * 0.9]),
        seg([f[0] - c1[0]! * 1.8, f[1] - c1[1]! * 1.8], [f[0] + c1[0]! * 1.8, f[1] + c1[1]! * 1.8], 'hint', 2, { dash: true }), seg([f[0] - c2[0]! * 1.8, f[1] - c2[1]! * 1.8], [f[0] + c2[0]! * 1.8, f[1] + c2[1]! * 1.8], 'hint', 2, { dash: true })],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.perm[p] === 1, hint: (i) => { const f = warpF(i)(i.x0, i.y0); return [note(clampV([f[0], f[1] - 1.5], ZG_VIEW), 'red follows red', 14)]; } },
    { test: (p, i) => i.perm[p] === 2, hint: (i) => { const f = warpF(i)(i.x0, i.y0); return [note(clampV([f[0], f[1] - 1.5], ZG_VIEW), 'check the tilts', 14)]; } },
  ],
});

interface NudgeI { al: number; be: number; x0: number; y0: number; dx: number; dy: number }
const nJ = (i: NudgeI) => warpJ({ al: i.al, be: i.be, x0: i.x0, y0: i.y0, e: 0 });
const NUDGE_VIEW: Box = [-7.7, -3.6, 9.6, 3.85];
const nudgeTruth = (i: NudgeI): V2 => { const f = at(OR, warpF(i)(i.x0, i.y0)), d = mulV(nJ(i), [i.dx, i.dy]); return [f[0] + d[0]!, f[1] + d[1]!]; };
const NUDGES: [number, number][] = [[1, 0.5], [0.5, 1], [-0.5, 1], [-1, 0.5], [1, -0.5], [0.5, -1], [-1, -0.5], [-0.5, -1]];
/** Only the two image lines through F(p) are drawn (no warped grid), so the landing must come from J·δ, not from reading the grid. */
const nudgeLands = defineProbe<NudgeI, V2>({
  id: 'calculus.linearization/nudge-lands', concept: 'calculus.linearization', pattern: 'place-point', prompt: 'Where does J send the nudge?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [dx, dy] = r.pick(NUDGES);
      const i = { al: r.pick([1, -1]), be: r.pick([1, -1]), x0: r.int(-1, 1), y0: r.int(-1, 1), dx, dy };
      const J = nJ(i), Jd = mulV(J, [dx, dy]), Jtd = mulV(transpose(J), [dx, dy]), t = nudgeTruth(i);
      if (dist(Jd, [dx, dy]) < 0.35 || dist(Jd, Jtd) < 0.3 || Math.abs(i.x0 + dx) > 2 || Math.abs(i.y0 + dy) > 2) continue;
      if (dist(t, at(OR, [2.6, -2.6])) < 1 || Math.abs(t[0] - OR[0]) > 2.8 || Math.abs(t[1]) > 2.8) continue;
      return i;
    }
  },
  scene: (i) => {
    const p = P2(i.x0, i.y0), J = nJ(i), F = warpF(i);
    return scene2(NUDGE_VIEW, ...domainGrid(),
      seg(at(OL, [-2, i.y0]), at(OL, [2, i.y0]), 'x', 2.5), seg(at(OL, [i.x0, -2]), at(OL, [i.x0, 2]), 'y', 2.5),
      ...[-3, -2, -1, 0, 1, 2, 3].flatMap((k) => [seg(at(OR, [k, -3]), at(OR, [k, 3]), 'fixed', 1, { opacity: 0.3 }), seg(at(OR, [-3, k]), at(OR, [3, k]), 'fixed', 1, { opacity: 0.3 })]),
      ...plotP((s) => at(OR, F(s, i.y0)), i.x0 - 1.3, i.x0 + 1.3, NUDGE_VIEW, 'x', 2.5, {}, 40), ...plotP((s) => at(OR, F(i.x0, s)), i.y0 - 1.3, i.y0 + 1.3, NUDGE_VIEW, 'y', 2.5, {}, 40),
      pt(at(OL, p), 'given', 6, 'p'), arr(at(OL, p), at(OL, [p[0] + i.dx, p[1] + i.dy]), 'accent', 3.5), pt(at(OL, [p[0] + i.dx, p[1] + i.dy]), 'accent', 5),
      txt(at(OL, [0, -2.55]), `δ = (${n(i.dx)}, ${n(i.dy)})`, 15, 'accent'),
      pt(at(OR, F(i.x0, i.y0)), 'given', 7, 'F(p)'),
      txt([OL[0], 3.4], 'before', 16, 'fixed'), txt([OR[0], 3.4], 'after the map', 16, 'fixed'), arr([-0.75, 0], [0.45, 0], 'fixed', 2), txt([-0.15, 0.45], 'F', 18, 'fixed'),
      txt([8.4, 1.6], 'J at p', 15), { k: 'matrix', at: [8.4, 0.85], rows: J });
  },
  widget: () => ({ k: 'point', start: at(OR, [2.6, -2.6]), snap: 0.05 }),
  truth: nudgeTruth,
  tolerance: 0.2,
  reveal: (i) => {
    const t = nudgeTruth(i), real = at(OR, warpF(i)(i.x0 + i.dx, i.y0 + i.dy));
    return [truthArrow(at(OR, warpF(i)(i.x0, i.y0)), t), truthPoint(t, 'F(p) + J·δ'),
      seg(t, real, 'fixed', 1.5, { dash: true }), pt(real, 'fixed', 6), txt([(t[0] + real[0]) / 2 + 0.3, (t[1] + real[1]) / 2 + 0.25], '≈', 16, 'fixed')];
  },
  hints: (i) => {
    const f = at(OR, warpF(i)(i.x0, i.y0)), t = nudgeTruth(i), J = nJ(i), c = colOf(J, 0);
    return [
      [ring(f, 0.4)],
      [note([8.4, -0.6], 'J × nudge', 15)],
      [{ k: 'circle', c: [t[0] + 0.25, t[1] - 0.2], r: 0.75, role: 'hint' }],
      [arr(f, [f[0] + i.dx * c[0], f[1] + i.dx * c[1]], 'hint', 2.5, `${n(i.dx)}·col 1`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const f = at(OR, warpF(i)(i.x0, i.y0)); return dist(p, [f[0] + i.dx, f[1] + i.dy]) < 0.2; }, hint: () => [note([8.4, -1.2], 'warp it with J', 14)] },
    { test: (p, i) => { const f = at(OR, warpF(i)(i.x0, i.y0)), d = mulV(transpose(nJ(i)), [i.dx, i.dy]); return dist(p, [f[0] + d[0]!, f[1] + d[1]!]) < 0.2; }, hint: () => [note([8.4, -1.2], 'columns of J', 14)] },
  ],
});

// ═════════════════════════ calculus.extrema ═════════════════════════
interface BallI { p1: number; p2: number; p3: number; xs: number }
const ballF = ({ p1, p2, p3 }: BallI) => {
  const S1 = p1 + p2 + p3, S2 = p1 * p2 + p1 * p3 + p2 * p3, S3 = p1 * p2 * p3;
  const F0 = (x: number) => x ** 4 / 4 - (S1 * x ** 3) / 3 + (S2 * x * x) / 2 - S3 * x;
  const lo = Math.min(F0(p1), F0(p3)), k = 1.8 / (F0(p2) - Math.max(F0(p1), F0(p3)));
  return (x: number) => k * (F0(x) - lo) + 0.7;
};
const ballTruth = (i: BallI) => (i.xs < i.p2 ? i.p1 : i.p3);
const BALL_VIEW: Box = [-0.6, -1.3, 8.6, 6.9];
const BALL_BOX: Box = [0, 0.1, 8, 6.8];
const ballAt = (f: (x: number) => number, x: number, R = 0.25): V2 => { const nrm = normalize([-dnum(f, x), 1]); return [x + nrm[0]! * (R + 0.04), f(x) + nrm[1]! * (R + 0.04)]; };
const ballRoll = defineProbe<BallI, number>({
  id: 'calculus.extrema/ball-rest', concept: 'calculus.extrema', pattern: 'place-point', prompt: 'Where does the dropped ball come to rest?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const p1 = r.pick([1, 1.5, 2]), p2 = p1 + r.pick([2, 2.5, 3]), p3 = p2 + r.pick([2, 2.5]);
      if (p3 > 7.5) continue;
      const f = ballF({ p1, p2, p3, xs: 0 });
      // start below the hump top (a slowly released ball cannot cross it) and on a moderate slope
      const cands = Array.from({ length: 31 }, (_, k) => 0.25 + k * 0.25).filter((x) => Math.min(Math.abs(x - p1), Math.abs(x - p2), Math.abs(x - p3)) >= 0.5 && f(x) < f(p2) - 0.3 && Math.abs(dnum(f, x)) < 3);
      if (!cands.length) continue;
      return { p1, p2, p3, xs: r.pick(cands) };
    }
  },
  scene: (i) => { const f = ballF(i), B = ballAt(f, i.xs); return scene2(BALL_VIEW, gridEl(), { k: 'numberline', from: 0, to: 8, step: 0.5, role: 'fixed' }, ...plot(f, 0, 8, BALL_BOX, 'given', 3), { k: 'circle', c: B, r: 0.25, role: 'accent', fill: true }, txt([B[0], B[1] + 0.65], 'ball', 14, 'accent')); },
  widget: (i) => ({ k: 'value', min: 0, max: 8, step: 0.25, start: i.xs, display: 'numberline' }),
  truth: ballTruth,
  reveal: (i) => { const f = ballF(i), t = ballTruth(i); return [{ k: 'circle', c: ballAt(f, t), r: 0.25, role: 'truth', fill: true }, truthPoint([t, 0], 'slope 0')]; },
  hints: (i) => {
    const f = ballF(i), t = ballTruth(i), B = ballAt(f, i.xs), dir = -Math.sign(dnum(f, i.xs));
    return [
      [ring(B, 0.5)],
      [nudge([B[0], B[1] + 1.0], [B[0] + dir * 1.4, B[1] + 1.0], 'downhill')],
      [bracket(t < i.xs ? t - 0.5 : t - 0.75, t < i.xs ? t + 0.75 : t + 0.5, 0.45)],
      [i.p1, i.p2, i.p3].map((x) => mark([x, f(x)], 'flat')),
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - (ballTruth(i) === i.p1 ? i.p3 : i.p1)) <= 0.25, hint: (i) => [note([i.p2, Math.min(6.4, ballF(i)(i.p2) + 0.7)], 'the hump blocks it', 14)] },
    { test: (p, i) => Math.abs(p - i.p2) <= 0.25, hint: (i) => [note([i.p2, Math.min(6.4, ballF(i)(i.p2) + 0.7)], 'it rolls off peaks', 14)] },
  ],
});

interface FieldI { cx: number; cy: number; h1: number; h2: number; h12: number }
const fieldG = (i: FieldI) => (p: V2): V2 => [i.h1 * (p[0] - i.cx) + i.h12 * (p[1] - i.cy), i.h12 * (p[0] - i.cx) + i.h2 * (p[1] - i.cy)];
const FIELD_VIEW: Box = [-4, -3.45, 4, 3.45];
const fieldStart = (i: FieldI): V2 => [i.cx >= 0 ? -3.5 : 3.5, i.cy >= 0 ? -2.5 : 2.5];
const fieldRest = defineProbe<FieldI, V2>({
  id: 'calculus.extrema/field-rest', concept: 'calculus.extrema', pattern: 'place-point', prompt: 'Where is the lowest point?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { cx: r.int(-9, 9) / 4, cy: r.int(-7, 7) / 4, h1: r.pick([0.6, 1, 1.4]), h2: r.pick([0.6, 1, 1.4]), h12: r.pick([-0.4, 0, 0.4]) };
      if (Number.isInteger(i.cx) && Number.isInteger(i.cy)) continue;
      return i;
    }
  },
  scene: (i) => scene2(FIELD_VIEW, gridEl(), { k: 'field', f: fieldG(i), step: 1, role: 'given' }, txt([-2.3, 3.2], 'arrows point uphill', 15, 'accent')),
  widget: (i) => ({ k: 'point', start: fieldStart(i), snap: 0.25 }),
  truth: (i) => [i.cx, i.cy],
  tolerance: 0.35,
  reveal: (i) => [truthPoint([i.cx, i.cy], 'lowest')],
  hints: (i) => {
    const c = P2(i.cx, i.cy), Q = fieldStart(i), g = normalize(fieldG(i)(Q)), gl = normalize(fieldG(i)([i.cx - 0.75, i.cy])), gr = normalize(fieldG(i)([i.cx + 0.75, i.cy]));
    return [
      [ring([c[0] + 0.5, c[1] - 0.4], 1.3)],
      [nudge([Q[0] - g[0]! * 0.2, Q[1] - g[1]! * 0.2], [Q[0] - g[0]! * 1.4, Q[1] - g[1]! * 1.4], 'go against')],
      [poly(rectPts(c[0] - 0.5, c[1] - 1.0, c[0] + 1.0, c[1] + 0.5), 'hint', 2.5, { closed: true })],
      [arr([c[0] - 0.75, c[1]], [c[0] - 0.75 + gl[0]! * 0.6, c[1] + gl[1]! * 0.6], 'hint', 2.5), arr([c[0] + 0.75, c[1]], [c[0] + 0.75 + gr[0]! * 0.6, c[1] + gr[1]! * 0.6], 'hint', 2.5), note([c[0], c[1] - 1.35], 'flips between', 14)],
    ];
  },
  misconceptions: [{ test: (p, i) => dist(p, [i.cx, i.cy]) > 1.5, hint: () => [note([2.3, 3.2], 'where arrows shrink', 15)] }],
});

/** f = l1·u² + l2·v² in axes turned by phi about the flat point: valley (+,+), peak (−,−) or saddle (+,−). */
interface FlatI { kind: number; l1: number; l2: number; phi: number; cx: number; cy: number; perm: number[] }
const FK_VIEW: Box = [-4.4, -3.4, 4.4, 3.4];
const FK_WORDS = ['valley', 'peak', 'saddle'];
const fkUV = (i: FlatI, p: V2): V2 => { const c = Math.cos(i.phi * DEG), s = Math.sin(i.phi * DEG), x = p[0] - i.cx, y = p[1] - i.cy; return [c * x + s * y, -s * x + c * y]; };
const fkXY = (i: FlatI, u: number, v: number): V2 => { const c = Math.cos(i.phi * DEG), s = Math.sin(i.phi * DEG); return [i.cx + c * u - s * v, i.cy + s * u + c * v]; };
const fkGrad = (i: FlatI) => (p: V2): V2 => { const [u, v] = fkUV(i, p), c = Math.cos(i.phi * DEG), s = Math.sin(i.phi * DEG), gu = 2 * i.l1 * u, gv = 2 * i.l2 * v; return [c * gu - s * gv, s * gu + c * gv]; };
/** Contour f = k as polylines (ellipses, or the two branches of a hyperbola) plus a spot for its label. */
const fkContour = (i: FlatI, k: number): { pts: V2[][]; at: V2 } => {
  if (i.l1 * i.l2 > 0) { const a = Math.sqrt(k / i.l1), b = Math.sqrt(k / i.l2); return { pts: [Array.from({ length: 73 }, (_, j) => fkXY(i, a * Math.cos((2 * PI * j) / 72), b * Math.sin((2 * PI * j) / 72)))], at: fkXY(i, a, 0) }; }
  const pos = i.l1 > 0 ? k > 0 : k < 0, lA = pos ? i.l1 : i.l2, lB = pos ? i.l2 : i.l1, w = (t: number) => Math.sqrt((k - lB * t * t) / lA);
  const branch = (sg: number) => Array.from({ length: 81 }, (_, j) => { const t = -5 + (10 * j) / 80; return pos ? fkXY(i, sg * w(t), t) : fkXY(i, t, sg * w(t)); });
  return { pts: [branch(1), branch(-1)], at: pos ? fkXY(i, w(0), 0) : fkXY(i, 0, w(0)) };
};
const fkLevels = (i: FlatI) => (i.kind === 0 ? [0.5, 1.5, 3] : i.kind === 1 ? [-0.5, -1.5, -3] : [-1.5, -0.5, 0.5, 1.5]);
const fkCard = (kind: number): Scene2 => {
  const V: Box = [-2.2, -1.5, 2.2, 2.3], bowl = (x: number) => 0.45 * x * x - 0.6, dome = (x: number) => 0.9 - 0.45 * x * x;
  return scene2(V,
    ...(kind === 0 ? plot(bowl, -1.9, 1.9, V, 'accent', 3.5) : kind === 1 ? plot(dome, -1.9, 1.9, V, 'accent', 3.5) : [...plot((x) => 0.3 * x * x + 0.15, -1.9, 1.9, V, 'x', 3.5), ...plot((x) => 0.15 - 0.3 * x * x, -1.9, 1.9, V, 'y', 3.5)]),
    { k: 'circle', c: [0, kind === 0 ? -0.35 : kind === 1 ? 1.15 : 0.4], r: 0.24, role: 'given', fill: true },
    txt([0, 2.0], FK_WORDS[kind]!, 17));
};
const flatKind = defineProbe<FlatI, number>({
  id: 'calculus.extrema/flat-kind', concept: 'calculus.extrema', pattern: 'pick-picture', prompt: 'What kind of flat point is this?', difficulty: 3,
  generate: (r) => {
    const kind = r.int(0, 2), a = r.pick([0.3, 0.5, 0.7]), b = r.pick([0.3, 0.5, 0.7]), sg = kind === 2 ? r.sign() : 1;
    const l1 = kind === 1 ? -a : kind === 0 ? a : sg * a, l2 = kind === 1 ? -b : kind === 0 ? b : -sg * b;
    return { kind, l1, l2, phi: r.pick([0, 20, 35, 50, 70, 110, 135, 160]), cx: r.int(-2, 2) / 2, cy: r.int(-2, 2) / 2, perm: r.shuffle([0, 1, 2]) };
  },
  scene: (i) => scene2(FK_VIEW, { k: 'field', f: fkGrad(i), step: 1, scale: 0.28, role: 'fixed' },
    ...fkLevels(i).flatMap((k): El2[] => { const c = fkContour(i, k); return [...c.pts.flatMap((ps) => clipPts(ps, FK_VIEW, 'given', 1.8)), ...(inBox(c.at, [-4.1, -3.1, 4.1, 3.1]) ? [txt([c.at[0] + 0.25, c.at[1] + 0.22], n(k), 13, 'accent')] : [])]; }),
    pt([i.cx, i.cy], 'accent', 8, 'flat'), txt([-2.5, 3.15], 'arrows: uphill', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.perm.map(fkCard) }),
  truth: (i) => i.perm.indexOf(i.kind),
  reveal: (i) => {
    const line = (du: number, dv: number, role: Role) => seg(fkXY(i, -2.4 * du, -2.4 * dv), fkXY(i, 2.4 * du, 2.4 * dv), role, 2.5, { dash: true });
    return [line(1, 0, 'x'), line(0, 1, 'y'), truthPoint([i.cx, i.cy]), truthText([2.6, 3.15], FK_WORDS[i.kind]!, 17)];
  },
  hints: (i) => {
    const C = P2(i.cx, i.cy), box: V2 = [i.cx > 0 ? -3.2 : 3.2, i.cy > 0 ? -2.2 : 2.2];
    const slice = (l: number, role: Role): El2[] => plot((x) => box[1] - 0.55 + 0.9 * l * (x - box[0]) ** 2 + (l < 0 ? 1.1 : 0), box[0] - 0.95, box[0] + 0.95, [box[0] - 1.05, box[1] - 0.8, box[0] + 1.05, box[1] + 0.8], role, 3);
    return [
      [ring(C, 0.5)],
      [seg(fkXY(i, -3, 0), fkXY(i, 3, 0), 'x', 2, { dash: true }), seg(fkXY(i, 0, -3), fkXY(i, 0, 3), 'y', 2, { dash: true }), note(clampV([C[0], C[1] - 0.8], FK_VIEW, 0.4), 'two slices', 14)],
      [poly(rectPts(box[0] - 1.1, box[1] - 0.85, box[0] + 1.1, box[1] + 0.85), 'hint', 2, { closed: true, fill: true }), ...slice(i.l1, 'x'), ...slice(i.l2, 'y')],
      [note(clampV([C[0], C[1] + 0.85], FK_VIEW, 0.4), i.kind === 0 ? 'all point out' : i.kind === 1 ? 'all point in' : 'out and in', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind < 2 && i.perm[p] === 1 - i.kind, hint: () => [note([0, -3.1], 'arrows point uphill', 15)] },
    { test: (p, i) => i.kind === 2 && i.perm[p] !== 2, hint: () => [note([0, -3.1], 'check both slices', 15)] },
    { test: (p, i) => i.kind < 2 && i.perm[p] === 2, hint: (i) => [note([0, -3.1], i.kind === 0 ? 'every way goes up' : 'every way goes down', 15)] },
  ],
});

/** f′ = K·(x − a)(x − b)(x − c)²·(a positive damping bump): a minimum, a maximum and a flat point that is neither (c). Five marked points; two are on slopes. */
interface FlatPtsI { a: number; b: number; c: number; K: number; slope: number[] }
const FP_N = 800;
const fpCurve = (i: FlatPtsI) => {
  const d = (x: number) => i.K * (x - i.a) * (x - i.b) * (x - i.c) ** 2 * Math.exp(-((x - 4) ** 2) / 4), F = [0];
  for (let k = 1; k <= FP_N; k++) { const x0 = (8 * (k - 1)) / FP_N, x1 = (8 * k) / FP_N; F.push(F[k - 1]! + ((d(x0) + d(x1)) / 2) * (x1 - x0)); }
  const lo = Math.min(...F), hi = Math.max(...F), sc = 5.4 / (hi - lo);
  const f = (x: number) => { const t = clamp((x / 8) * FP_N, 0, FP_N), k = Math.min(FP_N - 1, Math.floor(t)), w = t - k; return 0.8 + sc * ((1 - w) * F[k]! + w * F[k + 1]! - lo); };
  return { f, d: (x: number) => sc * d(x) };
};
const fpPoints = (i: FlatPtsI) => [i.a, i.b, i.c, ...i.slope].sort((p, q) => p - q);
const fpTruth = (i: FlatPtsI) => fpPoints(i).flatMap((x, k) => ([i.a, i.b, i.c].includes(x) ? [k] : []));
const FP_VIEW: Box = [-0.4, -0.6, 8.4, 7.0];
const fpScene = (i: FlatPtsI, only: number | null, role: Role = 'accent'): El2[] => {
  const { f } = fpCurve(i), xs = fpPoints(i);
  return [...plot(f, 0, 8, [0, 0, 8, 6.9], 'given', 3),
    ...xs.flatMap((x, k): El2[] => (only === null || only === k ? [pt([x, f(x)], role, only === null ? 7 : 10), txt([x, f(x) + 0.6], 'ABCDE'[k]!, only === null ? 16 : 22, role)] : []))];
};
const flatPoints = defineProbe<FlatPtsI, number[]>({
  id: 'calculus.extrema/flat-points', concept: 'calculus.extrema', pattern: 'pick-picture', prompt: 'Pick every point where the curve is flat.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [a, b, c] = r.shuffle([r.pick([1.5, 2]), r.pick([3.5, 4]), r.pick([5.5, 6])]) as [number, number, number];
      const i0 = { a, b, c, K: r.sign(), slope: [] as number[] }, { f, d } = fpCurve(i0);
      const ext = [a, b].map(f), ends = [0.3, 7.7].map(f);
      if (Math.abs(ext[0]! - ext[1]!) < 1 || f(c) < 1.2 || f(c) > 6 || ends.some((y) => y > 6.4)) continue;
      const cands = Array.from({ length: 29 }, (_, k) => 0.5 + k * 0.25).filter((x) => [a, b, c].every((z) => Math.abs(x - z) >= 0.9) && Math.abs(d(x)) >= 0.7 && f(x) < 6.1);
      if (cands.length < 2) continue;
      const s1 = r.pick(cands), rest = cands.filter((x) => Math.abs(x - s1) >= 1.2);
      if (!rest.length) continue;
      return { ...i0, slope: [s1, r.pick(rest)].sort((p, q) => p - q) };
    }
  },
  scene: (i) => scene2(FP_VIEW, gridEl(), ...fpScene(i, null)),
  widget: (i) => ({ k: 'pick', options: [0, 1, 2, 3, 4].map((k) => scene2(FP_VIEW, ...fpScene(i, k))) }),
  truth: fpTruth,
  reveal: (i) => { const { f } = fpCurve(i); return [i.a, i.b, i.c].map((x) => slopeSeg([x, f(x)], 0, 0.8, 'truth', 3.5)); },
  hints: (i) => {
    const { f, d } = fpCurve(i), xs = fpPoints(i), stub = (x: number) => slopeSeg([x, f(x)], d(x), 0.6, 'hint', 3);
    const [mn, mx] = [i.a, i.b];
    return [
      [...xs.map((x) => ring([x, f(x)], 0.35)), note([4, 6.65], 'flat = slope 0', 14)],
      i.slope.map(stub),
      [stub(mn), stub(mx)],
      [ring([i.c, f(i.c)], 0.6), note(clampV([i.c, f(i.c) - 0.75], FP_VIEW, 0.4), 'look closely', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const t = fpTruth(i), xs = fpPoints(i), ic = xs.indexOf(i.c); return !p.includes(ic) && t.filter((k) => k !== ic).every((k) => p.includes(k)); }, hint: () => [note([4, 6.25], 'flat, yet no turn', 14)] },
    { test: (p, i) => { const xs = fpPoints(i); return p.some((k) => i.slope.includes(xs[k]!)); }, hint: () => [note([4, 6.25], 'that one tilts', 14)] },
  ],
});

// ═════════════════════════ calculus.level-sets ═════════════════════════
/** f(x, y) = y·(1 + s·x) − q(x): contours change shape from level to level (not one curve shifted), so each must be read from the numbers. */
interface ContI { c: number; h: number; m: number; k: number; s: number; ref: number }
const contQ = (i: ContI) => (x: number) => i.c * (x - i.h) ** 2 + i.m * x;
const contF = (i: ContI) => (x: number, y: number) => y * (1 + i.s * x) - contQ(i)(x);
const contY = (i: ContI, k: number) => (x: number) => (k + contQ(i)(x)) / (1 + i.s * x);
const CONT_VIEW: Box = [-3.65, -3.6, 3.65, 4.3];
const CONT_N = 25;
const contSamples = (i: ContI, k: number) => xsOf(-3, 3, CONT_N).map(contY(i, k));
const sketchContour = defineProbe<ContI, number[]>({
  id: 'calculus.level-sets/sketch-contour', concept: 'calculus.level-sets', pattern: 'sketch-curve', prompt: 'Sketch the contour line for this value.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { c: r.pick([0.25, -0.25]), h: r.int(-1, 1), m: r.pick([-0.5, 0, 0.5]), k: r.int(-1, 1), s: r.pick([0.2, -0.2]), ref: r.pick([-2, -1, 1, 2]) };
      const t = contSamples(i, i.k), rf = contSamples(i, i.k + i.ref);
      if (t.some((y) => Math.abs(y) > 3.1) || rf.filter((y) => Math.abs(y) < 3.3).length < 12) continue;
      if (rms(t, rf) <= 0.7 || [i.k - 1, i.k + 1].some((k) => rms(t, contSamples(i, k)) <= 0.6)) continue;
      return i;
    }
  },
  scene: (i) => {
    const f = contF(i), rk = i.k + i.ref, ref = contY(i, rk), lx = [2.6, -2.6, 1.8, -1.8, 1, -1].find((x) => Math.abs(ref(x)) < 3) ?? 0;
    return scene2(CONT_VIEW,
      ...[-3, -2, -1, 0, 1, 2, 3].flatMap((x) => [-3, -2, -1, 0, 1, 2, 3].map((y): El2 => ({ k: 'text', at: [x, y], text: n(f(x, y), 1), size: 12, role: 'given', opacity: 0.75 }))),
      ...plot(ref, -3.2, 3.2, [-3.4, -3.4, 3.4, 3.4], 'fixed', 2, { dash: true }), txt([lx, ref(lx) - 0.3], `f = ${rk}`, 13, 'fixed'),
      txt([0, 3.95], `sketch f = ${i.k}`, 18, 'accent'));
  },
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: CONT_N, yMin: -3.5, yMax: 3.5 }),
  truth: (i) => contSamples(i, i.k),
  tolerance: 0.5,
  reveal: (i) => [...plot(contY(i, i.k), -3, 3, [-3.5, -3.5, 3.5, 3.5], 'truth', 3.5)],
  hints: (i) => {
    const f = contF(i), y = contY(i, i.k), cells: [number, V2][] = [];
    for (let x = -3; x <= 3; x++) for (let yy = -3; yy <= 3; yy++) cells.push([Math.abs(f(x, yy) - i.k), [x, yy]]);
    cells.sort((p, q) => p[0] - q[0]);
    const near = cells.filter((c) => c[0] <= 0.3).slice(0, 4), focus = (near.length ? near : cells.slice(0, 1)).map((c) => c[1]);
    return [
      [nudge([3.35, -1.5], [3.35, 1.5], 'f grows')],
      focus.map((p) => ring(p, 0.35)),
      [i.h - 2, i.h, i.h + 2].filter((x) => x >= -3 && x <= 3).map((x) => mark([x, y(x)])),
      [-3, -2, -1, 0, 1, 2, 3].map((x) => mark([x, y(x)])),
    ];
  },
  misconceptions: [{
    test: (p, i) => [i.k - 1, i.k + 1, i.k + i.ref].some((k) => rms(p, contSamples(i, k)) <= 0.5),
    hint: (i) => [note([0, 3.45], `f = ${i.k} exactly`, 15)],
  }],
});

interface HillI { longX: boolean; H: number; perm: number[] }
const hillL = (longX: boolean): [number, number] => (longX ? [2, 1] : [1, 2]);
const hillF = (i: HillI) => { const [Lx, Ly] = hillL(i.longX); return (x: number, y: number) => i.H * Math.exp(-((x * x) / (Lx * Lx) + (y * y) / (Ly * Ly))); };
const HILL_LEVELS = [0.15, 0.35, 0.6, 0.85];
const hillOption = (L: [number, number]): Scene2 => scene2([-3, -3, 3, 3],
  ...HILL_LEVELS.flatMap((z) => { const rho = Math.sqrt(-Math.log(z)); return plotP((s) => [L[0] * rho * Math.cos(s), L[1] * rho * Math.sin(s)], 0, 2 * PI, [-2.95, -2.95, 2.95, 2.95], 'accent', 2.5); }),
  arr([-2.8, -2.8], [-1.6, -2.8], 'x', 2.5), arr([-2.8, -2.8], [-2.8, -1.6], 'y', 2.5), txt([-1.35, -2.8], 'x', 14, 'x'), txt([-2.8, -1.35], 'y', 14, 'y'), pt([0, 0], 'given', 4));
const HILL_OPTS: ((i: HillI) => [number, number])[] = [(i) => hillL(i.longX), (i) => hillL(!i.longX), () => [1.4, 1.4]];
const hillMap = defineProbe<HillI, number>({
  id: 'calculus.level-sets/match-map', concept: 'calculus.level-sets', pattern: 'pick-picture', prompt: 'Which contour map shows this hill?', difficulty: 2,
  generate: (r) => ({ longX: r.int(0, 1) === 1, H: r.pick([1.6, 2]), perm: r.shuffle([0, 1, 2]) }),
  scene: (i) => {
    const f = hillF(i), ks = Array.from({ length: 11 }, (_, k) => -2.5 + k * 0.5);
    return scene3([{ k: 'floor', size: 6, step: 0.5 }, ...axes3().map((e) => ({ ...e, from: [-3, -3, 0] as V3, to: (e.k === 'arrow3' && e.role === 'x' ? [-1.6, -3, 0] : [-3, -1.6, 0]) as V3 }) as El3),
      ...ks.flatMap((k) => [{ ...wireX(f, k, 'given', -2.5, 2.5), opacity: 0.6 }, { ...wireY(f, k, 'given', -2.5, 2.5), opacity: 0.6 }])], { distance: 8.5, target: [0, 0, 0.7], yaw: -PI / 4, pitch: 0.62 });
  },
  widget: (i) => ({ k: 'choice', options: i.perm.map((k) => hillOption(HILL_OPTS[k]!(i))) }),
  truth: (i) => i.perm.indexOf(0),
  reveal: (i) => { const [Lx, Ly] = hillL(i.longX), rho = Math.sqrt(Math.log(2)); return [{ k: 'path3', pts: Array.from({ length: 49 }, (_, k): V3 => [Lx * rho * Math.cos((2 * PI * k) / 48), Ly * rho * Math.sin((2 * PI * k) / 48), i.H / 2]), role: 'truth' }]; },
  hints: (i) => {
    const [Lx, Ly] = hillL(i.longX), rho = Math.sqrt(Math.log(2));
    return [
      [ring3([0, 0, i.H], 0.3)],
      [nudge3([0, 0, 0.05], i.longX ? [2.3, 0, 0.05] : [0, 2.3, 0.05], 'long way')],
      [note3([0, 0, i.H + 0.6], 'contour: equal height')],
      [{ k: 'path3', pts: Array.from({ length: 49 }, (_, k): V3 => [Lx * rho * Math.cos((2 * PI * k) / 48), Ly * rho * Math.sin((2 * PI * k) / 48), i.H / 2]), role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.perm[p] === 1, hint: (i) => [note3([0, 0, i.H + 1.0], i.longX ? 'long along x' : 'long along y')] },
    { test: (p, i) => i.perm[p] === 2, hint: (i) => [note3([0, 0, i.H + 1.0], 'it is stretched')] },
  ],
});

// ═════════════════════════ calculus.lagrange-multipliers ═════════════════════════
interface LagI { cx: number; cy: number; A: number; B: number }
const lagF = (i: LagI) => (x: number, y: number) => -(((x - i.cx) ** 2) / i.A + ((y - i.cy) ** 2) / i.B);
const onCircle = (i: LagI, sgn: 1 | -1) => {
  const f = lagF(i);
  let best = 0, bv = -Infinity;
  for (let k = 0; k < 3600; k++) { const t = (2 * PI * k) / 3600, v = sgn * f(2 * Math.cos(t), 2 * Math.sin(t)); if (v > bv) { bv = v; best = t; } }
  return best;
};
const LAG_VIEW: Box = [-4.4, -3.4, 4.4, 3.4];
const LAG_BOX: Box = [-4.3, -3.3, 4.3, 3.3];
const lagContours = (i: LagI, role: Role = 'fixed'): El2[] => [0.5, 1, 1.5, 2, 2.5, 3, 3.5, 4].flatMap((rr) => plotP(ellipse(i, rr, [i.cx, i.cy]), 0, 2 * PI, LAG_BOX, role, 1.4));
const circleMax = defineProbe<LagI, number>({
  id: 'calculus.lagrange-multipliers/circle-max', concept: 'calculus.lagrange-multipliers', pattern: 'set-angle', prompt: 'Slide along the circle: where is f largest?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [A, B] = r.pick([[4, 1], [1, 4], [6, 1.5], [1.5, 6]] as [number, number][]);
      const i = { cx: r.int(-7, 7) / 2, cy: r.int(-5, 5) / 2, A, B }, d = Math.hypot(i.cx, i.cy);
      if (d < 2.6 || d > 3.8) continue;
      const th = onCircle(i, 1), f = lagF(i), v = (t: number) => f(2 * Math.cos(t), 2 * Math.sin(t));
      if (angleDiff(th, Math.atan2(i.cy, i.cx)) < 15 * DEG || v(th) - v(th + 12 * DEG) < 0.03 || v(th) - v(th - 12 * DEG) < 0.03) continue;
      return i;
    }
  },
  scene: (i) => scene2(LAG_VIEW, gridEl(), ...lagContours(i), pt([i.cx, i.cy], 'given', 5, 'peak'),
    { k: 'circle', c: [0, 0], r: 2, role: 'accent' }, pt([0, 0], 'accent', 4), txt([0, -2.45], 'stay on circle', 14, 'accent')),
  widget: (i) => ({ k: 'angle', center: [0, 0], radius: 2, start: Math.atan2(i.cy, i.cx) + PI }),
  truth: (i) => onCircle(i, 1),
  // while sliding: ∇f at the current spot and its part along the circle, which shrinks to nothing at the best spot
  live: (i, p) => {
    const P = P2(2 * Math.cos(p), 2 * Math.sin(p)), g = normalize([-(2 * (P[0] - i.cx)) / i.A, -(2 * (P[1] - i.cy)) / i.B]), t: V2 = [-Math.sin(p), Math.cos(p)], gt = g[0]! * t[0] + g[1]! * t[1];
    return [arr(P, [P[0] + g[0]!, P[1] + g[1]!], 'accent', 2, '∇f'), ...(Math.abs(gt) > 0.06 ? [arr(P, [P[0] + gt * t[0], P[1] + gt * t[1]], 'hint', 3)] : [])];
  },
  reveal: (i) => {
    const t = onCircle(i, 1), P = P2(2 * Math.cos(t), 2 * Math.sin(t)), f = lagF(i), rr = Math.sqrt(-f(P[0], P[1])), g = normalize([-(2 * (P[0] - i.cx)) / i.A, -(2 * (P[1] - i.cy)) / i.B]);
    return [...plotP(ellipse(i, rr, [i.cx, i.cy]), 0, 2 * PI, LAG_BOX, 'truth', 2.5), truthPoint(P, 'best'), truthArrow(P, [P[0] + g[0]!, P[1] + g[1]!], '∇f')];
  },
  hints: (i) => {
    const t = onCircle(i, 1), f = lagF(i), v = (a: number) => f(2 * Math.cos(a), 2 * Math.sin(a)), lvl = (v(t + 22 * DEG) + v(t - 22 * DEG)) / 2;
    const cross = [-1, 1].map((sg) => { let a = t; for (let k = 0; k < 900 && v(a) > lvl; k++) a += sg * 0.2 * DEG; return a; });
    const s = Math.sign(Math.sin(t - Math.atan2(i.cy, i.cx))) || 1, cn = normalize([i.cx, i.cy]);
    return [
      [{ k: 'circle', c: [0, 0], r: 2, role: 'hint' }],
      [nudge([0, 0], [cn[0]! * 1.3, cn[1]! * 1.3], 'uphill')],
      [{ k: 'arc', c: [0, 0], r: 2.25, a0: t - s * 25 * DEG, a1: t + s * 12 * DEG, role: 'hint' }],
      [...plotP(ellipse(i, Math.sqrt(-lvl), [i.cx, i.cy]), 0, 2 * PI, LAG_BOX, 'hint', 2, { dash: true }), ...cross.map((a) => mark([2 * Math.cos(a), 2 * Math.sin(a)], 'same f'))],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, Math.atan2(i.cy, i.cx)) < 8 * DEG, hint: () => [note([0, 2.9], 'touch, don’t aim', 15)] },
    { test: (p, i) => angleDiff(p, onCircle(i, -1)) < 12 * DEG, hint: () => [note([0, 2.9], 'largest, not smallest', 15)] },
  ],
});

interface LineI { cx: number; cy: number; A: number; B: number; ox: number; oy: number; phi: number }
const lineDir = (i: LineI): V2 => [Math.cos(i.phi * DEG), Math.sin(i.phi * DEG)];
const lineBest = (i: LineI): V2 => {
  const d = lineDir(i), w = [1 / i.A, 1 / i.B], oc = [i.ox - i.cx, i.oy - i.cy];
  const s = -(oc[0]! * w[0]! * d[0] + oc[1]! * w[1]! * d[1]) / (d[0] * d[0] * w[0]! + d[1] * d[1] * w[1]!);
  return [i.ox + s * d[0], i.oy + s * d[1]];
};
const lineFoot = (i: LineI): V2 => { const d = lineDir(i), s = -((i.ox - i.cx) * d[0] + (i.oy - i.cy) * d[1]); return [i.ox + s * d[0], i.oy + s * d[1]]; };
const lineStart = (i: LineI): V2 => { const t = lineBest(i); return ([[-3.8, 2.8], [3.8, 2.8], [-3.8, -2.8], [3.8, -2.8]] as V2[]).reduce((a, b) => (dist(b, t) > dist(a, t) ? b : a)); };
const lineGrad = (i: LineI, p: V2): V2 => [-(2 * (p[0] - i.cx)) / i.A, -(2 * (p[1] - i.cy)) / i.B];
const lineConstrained = defineProbe<LineI, V2>({
  id: 'calculus.lagrange-multipliers/best-on-line', concept: 'calculus.lagrange-multipliers', pattern: 'place-point', prompt: 'Where on the line is f largest?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [A, B] = r.pick([[4, 1], [1, 4], [5, 1.25], [1.25, 5]] as [number, number][]);
      const phi = r.pick([-60, -45, -30, 0, 30, 45, 60, 90]), cx = r.int(-6, 6) / 4, cy = r.int(-4, 4) / 4;
      const d: V2 = [Math.cos(phi * DEG), Math.sin(phi * DEG)], off = r.sign() * r.pick([1.5, 2, 2.5]), slide = r.pick([-1, -0.5, 0.5, 1]);
      const i = { cx, cy, A, B, phi, ox: cx - d[1] * off + d[0] * slide, oy: cy + d[0] * off + d[1] * slide };
      const t = lineBest(i), e = lineFoot(i);
      if (dist(t, e) < 0.7 || !inBox(t, [-3.6, -2.7, 3.6, 2.7]) || !inBox(e, [-4, -3, 4, 3])) continue;
      return i;
    }
  },
  scene: (i) => {
    const d = lineDir(i), L = lineInBox(-d[1], d[0], -d[1] * i.ox + d[0] * i.oy, LAG_BOX)!;
    return scene2(LAG_VIEW, gridEl(), ...lagContours(i), pt([i.cx, i.cy], 'given', 5, 'peak'), seg(L[0], L[1], 'accent', 3.5), txt([L[0][0] + (L[1][0] - L[0][0]) * 0.1 - d[1] * 0.4, L[0][1] + (L[1][1] - L[0][1]) * 0.1 + d[0] * 0.4], 'path', 15, 'accent'));
  },
  widget: (i) => ({ k: 'point', start: lineStart(i), snap: 0.1 }),
  truth: lineBest,
  tolerance: 0.3,
  reveal: (i) => {
    const t = lineBest(i), rr = Math.sqrt(-lagF(i)(t[0], t[1])), g = normalize(lineGrad(i, t));
    return [...plotP(ellipse(i, rr, [i.cx, i.cy]), 0, 2 * PI, LAG_BOX, 'truth', 2.5), truthPoint(t, 'best'), truthArrow(t, [t[0] + g[0]!, t[1] + g[1]!], '∇f ⊥ path')];
  },
  hints: (i) => {
    const t = lineBest(i), d = lineDir(i), e = lineFoot(i), c = P2(i.cx, i.cy), u = normalize([c[0] - e[0], c[1] - e[1]]);
    const gArr = (s: number): El2 => { const p = P2(t[0] + s * d[0], t[1] + s * d[1]), g = normalize(lineGrad(i, p)); return arr(p, [p[0] + g[0]! * 0.9, p[1] + g[1]! * 0.9], 'hint', 2.5); };
    return [
      [seg([t[0] - 6 * d[0], t[1] - 6 * d[1]], [t[0] + 6 * d[0], t[1] + 6 * d[1]], 'hint', 2)],
      [nudge(e, [e[0] + u[0]! * 1.0, e[1] + u[1]! * 1.0], 'uphill')],
      (() => {
        // the stretch where the best spot lies: a translucent band with end ticks (a plain thick stroke would vanish under the hint-1 line)
        const A = P2(t[0] - 1.0 * d[0], t[1] - 1.0 * d[1]), B = P2(t[0] + 0.6 * d[0], t[1] + 0.6 * d[1]), nn: V2 = [-d[1] * 0.28, d[0] * 0.28];
        return [poly([[A[0] + nn[0], A[1] + nn[1]], [B[0] + nn[0], B[1] + nn[1]], [B[0] - nn[0], B[1] - nn[1]], [A[0] - nn[0], A[1] - nn[1]]], 'hint', 1.5, { closed: true, fill: true }),
          seg([A[0] + 1.6 * nn[0], A[1] + 1.6 * nn[1]], [A[0] - 1.6 * nn[0], A[1] - 1.6 * nn[1]], 'hint', 3), seg([B[0] + 1.6 * nn[0], B[1] + 1.6 * nn[1]], [B[0] - 1.6 * nn[0], B[1] - 1.6 * nn[1]], 'hint', 3)];
      })(),
      [gArr(-1.3), gArr(1.3), note(clampV([t[0] - d[1] * 1.2, t[1] + d[0] * 1.2], LAG_VIEW), '⊥ at best', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist(p, lineFoot(i)) < 0.3, hint: () => [note([0, 3.0], 'touch a contour', 15)] },
    { test: (p, i) => dist(p, [i.cx, i.cy]) < 0.4, hint: () => [note([0, 3.0], 'stay on the path', 15)] },
  ],
});

// ═════════════════════════ calculus.variations ═════════════════════════
interface BandI { cb: number[]; W: number; hs: number[]; shown: number[] }
const bandCost = (i: BandI, h: number) => { let v = 0.5 * i.cb[h]!; for (let j = 0; j < h; j++) v += i.cb[j]!; return { climb: 2 * v, run: i.W * i.cb[h]!, total: 2 * v + i.W * i.cb[h]! }; };
const bandTruth = (i: BandI) => [0, 1, 2].sort((a, b) => bandCost(i, i.hs[i.shown[a]!]!).total - bandCost(i, i.hs[i.shown[b]!]!).total);
const bandByLen = (i: BandI) => [0, 1, 2].sort((a, b) => i.hs[i.shown[a]!]! - i.hs[i.shown[b]!]!);
const BAND_ROLES: Role[] = ['given', 'x', 'y'];
const bandView = (i: BandI): Box => [-1.0, -0.8, i.W + 1.9, 4.8];
const orderPaths = defineProbe<BandI, number[]>({
  id: 'calculus.variations/order-paths', concept: 'calculus.variations', pattern: 'order-steps', prompt: 'Order paths from cheapest to costliest.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { cb: r.pick([[4, 3, 2, 1], [4, 2, 1, 1], [3, 3, 1, 1], [5, 3, 2, 1], [4, 3, 1, 1]]), W: r.pick([6, 8, 10]), hs: r.shuffle([0, 1, 2, 3]).slice(0, 3), shown: scramble(r, 3) };
      const ts = i.hs.map((h) => bandCost(i, h).total).sort((a, b) => a - b);
      if (ts[1]! - ts[0]! < 2 || ts[2]! - ts[1]! < 2 || sameOrder(bandTruth(i), [0, 1, 2])) continue;
      return i;
    }
  },
  scene: (i) => scene2(bandView(i),
    ...[0, 1, 2, 3].flatMap((j) => [...Array.from({ length: i.cb[j]! }, () => poly(rectPts(0, j, i.W, j + 1), 'fixed', 0.5, { closed: true, fill: true })), txt([i.W + 0.95, j + 0.5], `cost ${i.cb[j]}`, 13, 'fixed')]),
    ...i.hs.flatMap((h, k) => { const o = (k - 1) * 0.12, y = h + 0.5; return [poly([[0 + o + 0.12, 0], [0 + o + 0.12, y], [i.W - o - 0.12, y], [i.W - o - 0.12, 0]], BAND_ROLES[k]!, 3), txt([i.W / 2 + (k - 1) * 0.9, y + 0.28], `${k + 1}`, 17, BAND_ROLES[k]!)]; }),
    pt([0, 0], 'given', 6, 'A'), pt([i.W, 0], 'given', 6, 'B')),
  widget: (i) => ({ k: 'order', tiles: i.shown.map((k) => `path ${k + 1}`) }),
  truth: bandTruth,
  reveal: (i) => i.hs.map((h, k) => truthText([i.W / 2 + (k - 1) * 0.9 + 0.9, h + 0.78], `${bandCost(i, h).total}`, 15)),
  hints: (i) => [
    i.hs.map((h, k) => ring([i.W / 2 + (k - 1) * 0.9, h + 0.5], 0.45)),
    [note([i.W / 2, 4.45], 'cheap up high', 15)],
    i.hs.map((h, k) => note([1.6 + k * 0.05, h + 0.75], `run ${bandCost(i, h).run}`, 12)),
    i.hs.map((h) => note([i.W - 1.6, h + 0.75], `climb ${bandCost(i, h).climb}`, 12)),
  ],
  misconceptions: [{ test: (p, i) => sameOrder(p, bandByLen(i)) && !sameOrder(bandByLen(i), bandTruth(i)), hint: (i) => [note([i.W / 2, 4.45], 'cost, not length', 15)] }],
});

const BOW = [0, -1.2, 1.2];
const bowLen = (beta: number) => simpson((x) => Math.sqrt(1 + ((beta * PI) / 8) ** 2 * Math.cos((PI * x) / 8) ** 2), 0, 8, 80);
const BOW_VIEW: Box = [-0.8, -2.6, 8.8, 2.7];
const bowOption = (k: number): Scene2 => {
  const sc = 3.2 / (bowLen(3.2) - 8), f = (e: number) => (bowLen(BOW[k]! + e) - 8) * sc;
  return scene2([-3.4, -1.1, 3.4, 4.3], arr([-3.1, -0.3], [3.2, -0.3], 'fixed', 2), arr([-3.1, -0.3], [-3.1, 4.0], 'fixed', 2),
    seg([0, -0.45], [0, -0.15], 'fixed', 2), txt([0, -0.75], '0', 14, 'fixed'), txt([2.95, -0.7], 'ε', 16, 'fixed'), txt([-2.4, 3.8], 'cost', 14, 'fixed'),
    ...plotP((u) => [u * 1.4, f(u) - 0.3 + 0.35], -2, 2, [-3.4, -1.1, 3.4, 4.3], 'accent', 3.5));
};
const firstOrder = defineProbe<{ kind: number; perm: number[] }, number>({
  id: 'calculus.variations/bend-test', concept: 'calculus.variations', pattern: 'pick-picture', prompt: 'How does total cost change as it bends?', difficulty: 3,
  generate: (r) => ({ kind: r.int(0, 2), perm: r.shuffle([0, 1, 2]) }),
  scene: ({ kind }) => {
    const b = BOW[kind]!, y = (beta: number) => (x: number) => beta * Math.sin((PI * x) / 8);
    return scene2(BOW_VIEW,
      ...plot(y(b + 0.8), 0, 8, BOW_VIEW, 'fixed', 1.8, { dash: true }), ...plot(y(b - 0.8), 0, 8, BOW_VIEW, 'fixed', 1.8, { dash: true }),
      ...plot(y(b), 0, 8, BOW_VIEW, 'accent', 3.5),
      txt([4, b + 0.8 + 0.3], 'ε > 0', 14, 'fixed'), txt([4, b - 0.8 - 0.3], 'ε < 0', 14, 'fixed'),
      pt([0, 0], 'given', 6, 'A'), pt([8, 0], 'given', 6, 'B'), txt([1.0, 2.4], 'cost = length', 14));
  },
  widget: ({ perm }) => ({ k: 'choice', options: perm.map(bowOption) }),
  truth: ({ kind, perm }) => perm.indexOf(kind),
  reveal: ({ kind }) => [truthText([6.6, 2.4], kind === 0 ? 'flat at ε = 0' : 'slope at 0 ≠ 0', 15)],
  hints: ({ kind }) => {
    const b = BOW[kind]!;
    return [
      [ring([4, b], 0.6)],
      [note([6.6, -1.95], 'straight = shortest', 14)],
      [note([6.6, -2.4], kind === 0 ? 'both ways longer' : kind === 1 ? 'ε > 0 straightens' : 'ε < 0 straightens', 14)],
      [note([6.4, b + 0.8 + 0.3], `L = ${n(bowLen(b + 0.8))}`, 13), note([6.4, b - 0.8 - 0.3], `L = ${n(bowLen(b - 0.8))}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind === 0 && i.perm[p] !== 0, hint: () => [note([1.0, -2.4], 'best: flat at 0', 14)] },
    { test: (p, i) => i.kind !== 0 && i.perm[p] === 0, hint: () => [note([1.0, -2.4], 'not straight yet', 14)] },
    { test: (p, i) => i.kind !== 0 && i.perm[p] !== 0 && i.perm[p] !== i.kind, hint: () => [note([1.0, -2.4], 'which way straightens?', 14)] },
  ],
});

interface SnellI { yA: number; yB: number; xB: number; ratio: number; fastTop: boolean }
const snellX = (i: SnellI) => {
  const vT = i.fastTop ? i.ratio : 1, vB = i.fastTop ? 1 : i.ratio, T = (x: number) => Math.hypot(x, i.yA) / vT + Math.hypot(i.xB - x, i.yB) / vB;
  let best = 0, bv = Infinity;
  for (let k = 0; k <= 4000; k++) { const x = (i.xB * k) / 4000, v = T(x); if (v < bv) { bv = v; best = x; } }
  return best;
};
const snellStraight = (i: SnellI) => (i.xB * i.yA) / (i.yA + i.yB);
const SN_N = 29;
const snellPath = (i: SnellI, xc: number) => (x: number) => (x <= xc ? i.yA * (1 - x / xc) : (-i.yB * (x - xc)) / (i.xB - xc));
const crossingOf = (p: readonly number[], xs: readonly number[]) => {
  for (let k = 0; k + 1 < p.length; k++) if (p[k]! > 0 && p[k + 1]! <= 0) return xs[k]! + ((xs[k + 1]! - xs[k]!) * p[k]!) / (p[k]! - p[k + 1]!);
  return NaN;
};
const snellSketch = defineProbe<SnellI, number[]>({
  id: 'calculus.variations/quickest-light', concept: 'calculus.variations', pattern: 'sketch-curve', prompt: 'Sketch the quickest path from A to B.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { yA: r.pick([2, 3]), yB: r.pick([2, 3]), xB: r.pick([7, 8]), ratio: r.pick([2, 3]), fastTop: r.int(0, 1) === 1 };
      if (Math.abs(snellX(i) - snellStraight(i)) < 1.2) continue;
      return i;
    }
  },
  scene: (i) => {
    const V: Box = [-0.7, -3.8, i.xB + 0.7, 3.8], vT = i.fastTop ? i.ratio : 1, vB = i.fastTop ? 1 : i.ratio;
    return scene2(V, ...[0, 1, 2].map(() => poly(i.fastTop ? rectPts(-0.5, -3.6, i.xB + 0.5, 0) : rectPts(-0.5, 0, i.xB + 0.5, 3.6), 'fixed', 0.5, { closed: true, fill: true })),
      seg([-0.5, 0], [i.xB + 0.5, 0], 'given', 2),
      txt([i.xB - 1.3, 3.2], `speed ${vT} · ${i.fastTop ? 'fast' : 'slow'}`, 15), txt([1.3, -3.25], `speed ${vB} · ${i.fastTop ? 'slow' : 'fast'}`, 15),
      pt([0, i.yA], 'accent', 7, 'A'), pt([i.xB, -i.yB], 'accent', 7, 'B'));
  },
  widget: (i) => ({ k: 'sketch', from: 0, to: i.xB, samples: SN_N, yMin: -3.4, yMax: 3.4 }),
  truth: (i) => xsOf(0, i.xB, SN_N).map(snellPath(i, snellX(i))),
  judge: (p, i) => {
    const xs = xsOf(0, i.xB, SN_N), e = rms(p, xs.map(snellPath(i, snellX(i)))), cx = crossingOf(p, xs), ce = Number.isFinite(cx) ? Math.abs(cx - snellX(i)) : 99;
    const ends = Math.abs(p[0]! - i.yA) <= 0.7 && Math.abs(p[p.length - 1]! + i.yB) <= 0.7;
    return { ok: e <= 0.8 && ce <= 0.6 && ends, err: e + ce };
  },
  reveal: (i) => { const x = snellX(i); return [poly([[0, i.yA], [x, 0], [i.xB, -i.yB]], 'truth', 3.5), truthPoint([x, 0], 'bend here')]; },
  hints: (i) => {
    const x = snellX(i), xs = snellStraight(i), d = Math.sign(x - xs);
    return [
      [ring([0, i.yA], 0.4), ring([i.xB, -i.yB], 0.4)],
      [nudge([xs, 0.45], [xs + d * 1.4, 0.45], 'more in fast')],
      [bracket(d > 0 ? x - 0.8 : x - 0.5, d > 0 ? x + 0.5 : x + 0.8, 0)],
      [seg([0, i.yA], [i.xB, -i.yB], 'hint', 2, { dash: true }), note([xs - d * 1.2, -0.5], 'not straight', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const cx = crossingOf(p, xsOf(0, i.xB, SN_N)); return Math.abs(cx - snellStraight(i)) < 0.6; }, hint: (i) => [note([i.xB / 2, i.fastTop ? 2.4 : -2.4], 'fast side: go longer', 14)] },
    { test: (p, i) => { const cx = crossingOf(p, xsOf(0, i.xB, SN_N)), xs = snellStraight(i); return Math.abs(cx - xs) >= 0.6 && Math.sign(cx - xs) !== Math.sign(snellX(i) - xs); }, hint: (i) => [note([i.xB / 2, i.fastTop ? 2.4 : -2.4], 'less time in slow', 14)] },
  ],
});

export const probes = [
  carSpeed, orderSegs, secantLimit, holeLimit, tangentLine, matchSlope, sketchDerivative, sumRule, gearChain, stretchChain, outerAtInner,
  circleVelocity, sketchWaveSlope, expSlope, expWhere, scaledExp, bendWhere, strobeChoice, slopeChange, valueMap, surfacePost, eastSlice, slopeEast,
  gradPlane, gradEllipse, warpEdge, jacobianPick, pathVelocity, componentVelocity, xTip, yTip, growRect, productTangent, columnVelocity,
  cheapestPath, stretchScore, areaSwap, partsPick, speedDistance, sketchTotal, bestLine, bestParabola, zoomGrid, nudgeLands,
  ballRoll, fieldRest, flatKind, flatPoints, sketchContour, hillMap, circleMax, lineConstrained, orderPaths, firstOrder, snellSketch,
];
void dot; void norm; void mark;
