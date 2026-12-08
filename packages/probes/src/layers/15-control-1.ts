// Control, part 1: tracking, open loop vs feedback, computed torque, gains, PD and integral
// action, augmented PD, model errors, workspace (tool-coordinate) control and constrained
// motion (walls and slots). Almost every probe is a picture of a closed loop: you sketch the
// error curve, place an eigenvalue or an elbow, or pick the plot that the law produces.
// Every truth is simulated (RK4) or computed with @crucible/math.
import {
  defineProbe, scene2, ring, nudge, note, box, mark,
  truthPoint, truthArrow, truthText, shuffled, scramble, snapTo, n, PI, DEG,
  type El2, type V2, type Role, type Scene2, type ProbeDef,
} from '../kit.ts';
import { rk4, clamp, angleDiff, twoLinkM, twoLinkN, twoLinkAccel, twoLinkDefault, inv, mul, transpose, symEig, planarJacobian, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box = readonly [number, number, number, number];
const D = DEG;
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const perpP = (a: V2): V2 => [-a[1], a[0]];
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
const lineDiff = (a: number, b: number) => { const d = Math.abs(wrapD(a - b)); return Math.min(d, 180 - d); };
const sgn = (x: number) => (x < 0 ? '−' : '+');
const dg = (d: number) => `${n(d)}°`;

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2.5, dash = false, closed = false, fill = false): El2 => ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}), ...(closed ? { closed } : {}), ...(fill ? { fill } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', dash = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
const armE = (pts: readonly V2[], role: Role = 'given', extra: { opacity?: number; dash?: boolean; width?: number } = {}): El2 => ({ k: 'arm', pts, role, ...extra });
const grid = (step = 1, labels?: number): El2 => ({ k: 'grid', step, role: 'fixed', ...(labels ? { labels } : {}) });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 26): El2 => ({ k: 'matrix', at, rows, role, cell });
const textCard = (s: string, size = 26): Scene2 => scene2([-2.2, -1, 2.2, 1], txt([0, 0], s, 'given', size));
/** A curved arrow from angle a0 to a1 (deg) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(14, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(addP(c, mulP(u(back), r)), addP(c, mulP(u(a1), r)), role, label)];
};
/** A joint torque curl at c: counter-clockwise for w > 0. */
const torqueCurl = (c: V2, w: number, role: Role = 'accent', r = 0.45): El2[] => {
  if (Math.abs(w) < 1e-9) return [];
  const span = 60 + 50 * Math.min(Math.abs(w), 2) / 2, a0 = 90 - span / 2, a1 = 90 + span / 2;
  return curl(c, r, w > 0 ? a0 : a1, w > 0 ? a1 : a0, role);
};
/** A hatched wall line from a to b, hatch on the side `side` (unit normal pointing into the wall). */
const wall = (a: V2, b: V2, side: V2, role: Role = 'fixed', dash = false): El2[] => {
  const out: El2[] = [seg(a, b, role, 3, dash)], L = dst(a, b), d = unitP(subP(b, a)), k = Math.max(2, Math.floor(L / 0.35));
  for (let i = 0; i <= k; i++) { const p = addP(a, mulP(d, (L * i) / k)); out.push(seg(p, addP(p, addP(mulP(side, 0.22), mulP(d, -0.15))), role, 1.2, dash)); }
  return out;
};

/** Cache per instance (scenes are re-rendered often). */
function memo<I, R>(fn: (i: I) => R): (i: I) => R {
  const m = new Map<string, R>();
  return (i) => { const k = JSON.stringify(i); let v = m.get(k); if (v === undefined) { if (m.size > 300) m.clear(); v = fn(i); m.set(k, v); } return v; };
}
/** RK4 on [0, T]; returns the state at any t (linear interpolation). */
function sim(f: (t: number, x: number[]) => number[], x0: number[], T: number, N = 400): (t: number) => number[] {
  const h = T / N, xs: number[][] = [x0]; let x = x0;
  for (let k = 0; k < N; k++) { x = rk4(f, k * h, x, h); xs.push(x); }
  return (t) => { const s = clamp(t / h, 0, N), i = Math.min(Math.floor(s), N - 1), r = s - i; return xs[i]!.map((v, j) => v * (1 - r) + xs[i + 1]![j]! * r); };
}
/** e(t) of ë + b ė + c e = f(t). */
const so2 = (b: number, c: number, e0: number, v0: number, T: number, f: (t: number) => number = () => 0) =>
  sim((t, [e, v]) => [v!, f(t) - b * v! - c * e!], [e0, v0], T);

// ── time plots: x ∈ [x0, x1] → X ∈ [0, W]; value v → Y (time axis at Y = 0 when 0 is in range) ──
interface Plot { x0: number; x1: number; lo: number; hi: number; W: number; oy: number; X: (t: number) => number; Y: (v: number) => number; P: (t: number, v: number) => V2; view: Box }
function mkPlot(x0: number, x1: number, lo: number, hi: number, H = 6, W = 10, oy = 0): Plot {
  const base = lo <= 0 && hi >= 0 ? 0 : lo, sy = H / (hi - lo);
  const X = (t: number) => ((t - x0) / (x1 - x0)) * W, Y = (v: number) => oy + (v - base) * sy;
  return { x0, x1, lo, hi, W, oy, X, Y, P: (t, v) => [X(t), Y(v)], view: [-1.7, Y(lo) - 0.9, W + 1.0, Y(hi) + 0.9] };
}
const fmtTick = (v: number) => n(v);
function axesP(p: Plot, xl: string, yl: string, yt: readonly number[] = [], xt: readonly number[] = [], fy: (v: number) => string = fmtTick, fx: (v: number) => string = fmtTick): El2[] {
  const y0 = p.Y(p.lo <= 0 && p.hi >= 0 ? 0 : p.lo);
  return [
    arr([0, y0], [p.W + 0.5, y0], 'fixed', undefined, 1.8), arr([0, p.Y(p.lo) - 0.15], [0, p.Y(p.hi) + 0.45], 'fixed', undefined, 1.8),
    txt([p.W + 0.55, y0 - 0.42], xl, 'fixed', 15), txt([0.05, p.Y(p.hi) + 0.75], yl, 'fixed', 15),
    ...xt.flatMap((t): El2[] => [seg([p.X(t), y0 - 0.1], [p.X(t), y0 + 0.1], 'fixed', 1.5), txt([p.X(t), y0 - 0.42], fx(t), 'fixed', 13)]),
    ...yt.flatMap((v): El2[] => [seg([-0.1, p.Y(v)], [0.1, p.Y(v)], 'fixed', 1.5), txt([-0.62, p.Y(v)], fy(v), 'fixed', 13)]),
  ];
}
/** A curve v = f(t) on [t0, t1], clipped to the plot's value range. */
function curveP(p: Plot, f: (t: number) => number, t0: number, t1: number, role: Role = 'given', width = 2.5, dash = false, N = 90): El2[] {
  const out: El2[] = []; let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, dash)); cur = []; };
  for (let k = 0; k <= N; k++) {
    const t = t0 + ((t1 - t0) * k) / N, v = f(t);
    if (Number.isFinite(v) && v >= p.lo - 1e-9 && v <= p.hi + 1e-9) cur.push(clP(p.P(t, v))); else flush();
  }
  flush();
  return out;
}
const skW = (p: Plot, t0 = p.x0, t1 = p.x1, N = 31) => ({ k: 'sketch' as const, from: p.X(t0), to: p.X(t1), samples: N, yMin: p.Y(p.lo), yMax: p.Y(p.hi) });
const skT = (p: Plot, f: (t: number) => number, t0 = p.x0, t1 = p.x1, N = 31) =>
  Array.from({ length: N }, (_, k) => cl(clamp(p.Y(f(t0 + ((t1 - t0) * k) / (N - 1))), p.Y(p.lo), p.Y(p.hi))));
const rmsA = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
/** Least-squares line through (t, y): slope and the rms of the residuals. */
const lineFit = (t: readonly number[], y: readonly number[]) => {
  const N = t.length, mt = t.reduce((a, b) => a + b, 0) / N, my = y.reduce((a, b) => a + b, 0) / N;
  const slope = t.reduce((a, x, k) => a + (x - mt) * (y[k]! - my), 0) / (t.reduce((a, x) => a + (x - mt) ** 2, 0) || 1);
  return { slope, res: Math.sqrt(t.reduce((a, x, k) => a + (y[k]! - my - slope * (x - mt)) ** 2, 0) / N) };
};
/** The value (in plot units) of sketch sample k. */
const skV = (p: Plot, ys: readonly number[], k: number) => (ys[k]! - p.Y(p.lo)) / (p.Y(p.hi) - p.Y(p.lo)) * (p.hi - p.lo) + p.lo;
/** The sketch's value (plot units) at time t, interpolated between samples (sketch spans [t0, t1]). */
const skAt = (p: Plot, ys: readonly number[], t: number, t0 = p.x0, t1 = p.x1) => {
  const s = clamp(((t - t0) / (t1 - t0)) * (ys.length - 1), 0, ys.length - 1), k = Math.min(Math.floor(s), ys.length - 2), r = s - k;
  return skV(p, ys, k) * (1 - r) + skV(p, ys, k + 1) * r;
};
/** A small plot card for choice/pick widgets. */
function plotCard(p: Plot, xl: string, yl: string, curves: { f: (t: number) => number; role?: Role; dash?: boolean; t0?: number; t1?: number }[], extra: El2[] = []): Scene2 {
  return scene2(p.view, ...axesP(p, xl, yl), ...curves.flatMap((c) => curveP(p, c.f, c.t0 ?? p.x0, c.t1 ?? p.x1, c.role ?? 'given', 3, c.dash ?? false, 40)), ...extra);
}
const intTicks = (a: number, b: number, step = 1) => { const out: number[] = []; for (let t = Math.ceil(a / step) * step; t <= b + 1e-9; t += step) if (Math.abs(t) > 1e-9) out.push(cl(t)); return out; };

// ── planar arms ──
/** Planar serial chain: q relative joint angles (deg). */
function fk(L: readonly number[], q: readonly number[], base: V2 = [0, 0]) {
  const pts: V2[] = [base]; let a = 0, p = base;
  L.forEach((l, i) => { a += q[i]!; p = addP(p, mulP(u(a), l)); pts.push(clP(p)); });
  return { pts, tip: pts[pts.length - 1]! };
}
/** Tip-velocity columns of a chain given its points: joint-to-tip arrow turned 90°. */
const colsOf = (pts: readonly V2[]) => { const tip = pts[pts.length - 1]!; return pts.slice(0, -1).map((p) => perpP(subP(tip, p))); };
/** Both elbows of a two-link arm reaching tip p (null when out of reach). [right of base→tip, left]. */
function elbows(l1: number, l2: number, p: V2): [V2, V2] | null {
  const d = lenP(p); if (d > l1 + l2 - 1e-9 || d < Math.abs(l1 - l2) + 1e-9) return null;
  const a = (l1 * l1 - l2 * l2 + d * d) / (2 * d), h = Math.sqrt(Math.max(0, l1 * l1 - a * a)), e = unitP(p), m = mulP(e, a), pp = perpP(e);
  return [clP(addP(m, mulP(pp, -h))), clP(addP(m, mulP(pp, h)))];
}
const TL = { ...twoLinkDefault, g: 0 };
/** Two-link inertia (book defaults, l = 1) at relative angles q (rad). */
const M2 = (q: readonly number[]) => twoLinkM(TL, q);
const sym2Eig = (A: Mat) => { const { values, vectors } = symEig(A); const i = values[0]! >= values[1]! ? 0 : 1, j = 1 - i; return { big: values[i]!, small: values[j]!, vBig: [vectors[0]![i]!, vectors[1]![i]!] as V2, vSmall: [vectors[0]![j]!, vectors[1]![j]!] as V2 }; };
/** An ellipse with semi-axes A along unit direction d and B across it. */
const ellPts = (c: V2, A: number, B: number, d: V2, N = 40): V2[] => Array.from({ length: N }, (_, i) => { const s = (2 * PI * i) / N, e = unitP(d), f = perpP(e); return clP(addP(c, addP(mulP(e, A * Math.cos(s)), mulP(f, B * Math.sin(s))))); });

const push = (...ps: ProbeDef<any, any>[]) => { P.push(...ps); };

// ═════════════ control.tracking-problem ═════════════
interface TrI { A: number; w: number; ph: number; d: number }
const TR_P = mkPlot(0, 6, -2.2, 2.2);
const thD = ({ A, w, ph }: TrI) => (t: number) => A * Math.sin(w * t + ph);
const trTrack = (i: TrI) => (t: number) => thD(i)(t) + i.d * (1 + 2 * t) * Math.exp(-2 * t);
const trGen = (r: { pick: <T>(x: readonly T[]) => T; sign: () => 1 | -1 }): TrI => {
  for (;;) {
    const A = r.pick([0.8, 1, 1.2]), w = r.pick([1, 1.2, 1.5]), ph = r.pick([0, 0.5, 1, 2, 3, 4]), d = r.sign() * r.pick([0.8, 1]);
    const s = A * Math.sin(ph) + d; if (Math.abs(s) >= 0.5 && Math.abs(s) <= 2) return { A, w, ph, d };
  }
};
const trackSketch = defineProbe<TrI, number[]>({
  id: 'control.tracking-problem/sketch-tracking', concept: 'control.tracking-problem', pattern: 'sketch-curve', prompt: 'Sketch θ(t) for good tracking.', difficulty: 2,
  generate: (r) => trGen(r),
  scene: (i) => scene2(TR_P.view, ...axesP(TR_P, 't', 'θ', [-2, -1, 1, 2], intTicks(0, 6)),
    ...curveP(TR_P, thD(i), 0, 6, 'given', 2.5, true), txt(TR_P.P(5.4, thD(i)(5.4) + 0.45), 'θ_d(t)', 'given', 16),
    pt(TR_P.P(0, thD(i)(0) + i.d), 'accent', 'θ(0)', 8)),
  widget: () => skW(TR_P),
  truth: (i) => skT(TR_P, trTrack(i)),
  judge: (p, i) => {
    const start = Math.abs(p[0]! - TR_P.Y(thD(i)(0) + i.d)), dS = skT(TR_P, thD(i));
    const tail = rmsA(p.slice(13), dS.slice(13)), wild = Math.max(...p.map((y, k) => Math.abs(y - dS[k]!)));
    const ok = start <= 0.75 && tail <= 0.5 && wild <= Math.abs(TR_P.Y(i.d)) + 0.9;
    return { ok, err: start + tail };
  },
  reveal: (i) => [...curveP(TR_P, trTrack(i), 0, 6, 'truth', 3), truthText(TR_P.P(4, thD(i)(4) - 0.6), 'locks on', 15)],
  hints: (i) => {
    const s = TR_P.P(0, thD(i)(0) + i.d), d1 = TR_P.P(0, thD(i)(0));
    return [
      [ring(s, 0.45), note(addP(s, [1.3, 0.5]), 'start here', 14)],
      [nudge(s, [s[0] + 0.1, d1[1] + (s[1] - d1[1]) * 0.25], 'close the gap')],
      [...curveP(TR_P, (t) => thD(i)(t) + 0.25, 2, 6, 'hint', 1.5, true), ...curveP(TR_P, (t) => thD(i)(t) - 0.25, 2, 6, 'hint', 1.5, true), note(TR_P.P(3, i.A + 1.3 > 2 ? -1.9 : i.A + 0.9), 'then ride θ_d', 14)],
      [mark(TR_P.P(0.5, trTrack(i)(0.5))), mark(TR_P.P(1, trTrack(i)(1)))],
    ];
  },
  misconceptions: [
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.4, hint: () => [note([5, 3.0], 'the target keeps moving')] },
    { test: (p, i) => Math.abs(p[0]! - TR_P.Y(thD(i)(0))) < 0.4, hint: () => [note([5, 3.0], 'it starts off the path')] },
  ],
});

type TrKind = 'track' | 'settle' | 'lag' | 'grow';
const trKindF = (i: TrI, k: TrKind) => (t: number) => {
  const d = thD(i)(t);
  if (k === 'track') return trTrack(i)(t);
  if (k === 'settle') return thD(i)(0) + i.d * (1 + 2 * t) * Math.exp(-2 * t);
  if (k === 'lag') return d + i.d * 0.7;
  return d + i.d * 0.4 * Math.exp(0.35 * t) * Math.cos(2.2 * t);
};
const TR_C = mkPlot(0, 6, -3.2, 3.2);
const trackPick = defineProbe<TrI & { kinds: TrKind[]; answer: number }, number>({
  id: 'control.tracking-problem/pick-tracking', concept: 'control.tracking-problem', pattern: 'pick-picture', prompt: 'Which plot shows the arm tracking?', difficulty: 1,
  generate: (r) => { const i = trGen(r); const s = shuffled<TrKind>(r, 'track', ['settle', 'lag', 'grow']); return { ...i, kinds: s.options, answer: s.answer }; },
  scene: (i) => scene2(TR_P.view, ...axesP(TR_P, 't', 'θ', [-2, -1, 1, 2], intTicks(0, 6)),
    ...curveP(TR_P, thD(i), 0, 6, 'given', 2.5, true), txt(TR_P.P(5.4, thD(i)(5.4) + 0.45), 'θ_d(t)', 'given', 16),
    pt(TR_P.P(0, thD(i)(0) + i.d), 'accent', 'θ(0)', 8), txt([5, TR_P.Y(2.2) + 0.3], 'dashed: target', 'given', 15)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => plotCard(TR_C, 't', 'θ', [{ f: thD(i), dash: true }, { f: trKindF(i, k), role: 'accent' }])) }),
  truth: (i) => i.answer,
  reveal: (i) => [...curveP(TR_P, trTrack(i), 0, 6, 'truth', 3)],
  hints: (i) => [
    [ring(TR_P.P(0, thD(i)(0) + i.d), 0.45), note([5, -3.0], 'watch the gap', 15)],
    [note([2.5, 3.0], 'gap must shrink', 15)],
    [note([7.5, 3.0], 'and stay small', 15)],
    [...curveP(TR_P, thD(i), 2, 6, 'hint', 4), note([5, -3.0], 'end on θ_d', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'settle', hint: () => [note([5, -2.4], 'the target keeps moving')] },
    { test: (p, i) => i.kinds[p] === 'lag', hint: () => [note([5, -2.4], 'that gap never closes')] },
    { test: (p, i) => i.kinds[p] === 'grow', hint: () => [note([5, -2.4], 'that error grows')] },
  ],
});
push(trackSketch, trackPick);

// ═════════════ control.open-loop-torque ═════════════
interface OlI { A: number; w: number; ph: number; d: number }
const olGen = (r: { pick: <T>(x: readonly T[]) => T; sign: () => 1 | -1 }): OlI => {
  for (;;) {
    const A = r.pick([0.8, 1, 1.2]), w = r.pick([1, 1.2, 1.5]), ph = r.pick([0, 0.5, 1, 2, 3, 4]), d = r.sign() * r.pick([0.5, 0.6, 0.7]);
    if (Math.abs(A * Math.sin(ph) + d) <= 1.9) return { A, w, ph, d };
  }
};
/** The start-speed arrow at θ(0): parallel to θ_d, since θ̇(0) = θ̇_d(0) (so ė(0) = 0). */
const olSpeed = (i: OlI, role: Role): El2[] => {
  const s = TR_P.P(0, thD(i)(0) + i.d), dir = unitP([TR_P.X(1) - TR_P.X(0), TR_P.Y(i.A * i.w * Math.cos(i.ph)) - TR_P.Y(0)]);
  return [arr(s, addP(s, mulP(dir, 1.3)), role, undefined, 3)];
};
const olSketch = defineProbe<OlI, number[]>({
  id: 'control.open-loop-torque/sketch-offset', concept: 'control.open-loop-torque', pattern: 'sketch-curve', prompt: 'Replay the model torque: sketch θ(t).', difficulty: 2,
  generate: (r) => olGen(r),
  scene: (i) => scene2(TR_P.view, ...axesP(TR_P, 't', 'θ', [-2, -1, 1, 2], intTicks(0, 6)),
    ...curveP(TR_P, thD(i), 0, 6, 'given', 2.5, true), txt(TR_P.P(5.4, thD(i)(5.4) + 0.45), 'θ_d(t)', 'given', 16),
    pt(TR_P.P(0, thD(i)(0) + i.d), 'accent', 'θ(0)', 8), ...olSpeed(i, 'accent'),
    txt([2.6, 3.45], 'τ = M θ̈_d', 'accent', 22), txt([7.4, 3.6], 'one joint, M fixed', 'given', 14), txt([7.4, 3.0], 'no gravity', 'given', 14),
    txt([7.4, 2.4], 'ė(0) = 0: same slope', 'accent', 14)),
  widget: () => skW(TR_P),
  truth: (i) => skT(TR_P, (t) => thD(i)(t) + i.d),
  // the gap must stay the start gap: rejects θ_d itself, a gap that closes and half the gap
  judge: (p, i) => {
    const g = p.map((_, k) => skV(TR_P, p, k) - thD(i)((6 * k) / 30)), late = g.slice(8), mean = late.reduce((a, b) => a + b, 0) / late.length;
    const ok = Math.abs(g[0]! - i.d) <= 0.25 && Math.abs(mean - i.d) <= 0.3 * Math.abs(i.d)
      && late.every((x) => Math.sign(x) === Math.sign(i.d) && Math.abs(x - i.d) <= 0.55 * Math.abs(i.d)) && rmsA(p, skT(TR_P, (t) => thD(i)(t) + i.d)) <= 0.42;
    return { ok, err: Math.abs(mean - i.d) };
  },
  reveal: (i) => [...curveP(TR_P, (t) => thD(i)(t) + i.d, 0, 6, 'truth', 3), truthText([5, -3.0], 'same gap forever', 15)],
  hints: (i) => {
    const s = TR_P.P(0, thD(i)(0) + i.d), d0 = TR_P.P(0, thD(i)(0));
    return [
      [ring(s, 0.45), seg(s, d0, 'hint', 3), note([8.2, -3.0], 'gap at start', 15), ...olSpeed(i, 'hint')],
      [note([5, -3.0], 'M ë = 0: no push', 15)],
      [note([2, -3.0], 'same shape as θ_d', 15)],
      [seg(TR_P.P(3, thD(i)(3)), TR_P.P(3, thD(i)(3) + i.d), 'hint', 3), mark(TR_P.P(3, thD(i)(3) + i.d))],
    ];
  },
  misconceptions: [
    { test: (p, i) => rmsA(p.slice(15), skT(TR_P, thD(i)).slice(15)) < 0.35, hint: () => [note([5, 2.0], 'nothing measures the error')] },
  ],
});

interface OlFI { d: number; v: number; kinds: string[]; answer: number }
const OL_P = mkPlot(0, 6, -2.2, 2.2);
const olFate = (k: string, d: number, v: number) => (t: number) =>
  k === 'const' ? d : k === 'ramp' ? d + v * t : k === 'decay' ? d * (1 + 1.5 * t) * Math.exp(-1.5 * t) : d * Math.exp(-0.35 * t) * Math.cos(2 * t);
const olPick = defineProbe<OlFI, number>({
  id: 'control.open-loop-torque/pick-error-fate', concept: 'control.open-loop-torque', pattern: 'pick-picture', prompt: 'What does the start error do?', difficulty: 2,
  generate: (r) => {
    const d = r.sign() * r.pick([0.5, 0.6]), moving = r() < 0.5, v = moving ? Math.sign(d) * r.pick([0.2, 0.25]) : 0;
    const right = moving ? 'ramp' : 'const', s = shuffled(r, right, [moving ? 'const' : 'ramp', 'decay', 'wobble']);
    return { d, v: moving ? v : Math.sign(d) * 0.22, kinds: s.options, answer: s.answer };
  },
  scene: (i) => {
    const moving = i.kinds[i.answer] === 'ramp', s = OL_P.P(0, i.d);
    return scene2(OL_P.view, ...axesP(OL_P, 't', 'e', [-2, -1, 1, 2], intTicks(0, 6)),
      pt(s, 'accent', 'e(0)', 8),
      moving ? arr(s, addP(s, mulP(unitP([OL_P.X(1), OL_P.Y(i.v) ]), 1.4)), 'accent', 'ė(0)') : seg(addP(s, [-0.1, 0]), addP(s, [1.2, 0]), 'accent', 3),
      !moving && txt(addP(s, [2.0, 0.35]), 'ė(0) = 0', 'accent', 14),
      txt([2.6, 3.45], 'τ = M θ̈_d', 'given', 22), txt([7.4, 3.6], 'one joint, M fixed', 'given', 14), txt([7.4, 3.0], 'no gravity', 'given', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => plotCard(OL_P, 't', 'e', [{ f: olFate(k, i.d, i.v), role: 'accent' }])) }),
  truth: (i) => i.answer,
  reveal: (i) => curveP(OL_P, olFate(i.kinds[i.answer]!, i.d, i.v), 0, 6, 'truth', 3),
  hints: (i) => [
    [ring(OL_P.P(0, i.d), 0.45), note(addP(OL_P.P(0, i.d), [0.2, 0.75 * Math.sign(i.d)]), 'start error', 15)],
    [note([5, -2.3], 'M θ̈ = M θ̈_d: ë = 0', 15)],
    [note([5, -2.9], 'ë = 0: e is a line', 15)],
    [note([5, -3.5], 'slope stays ė(0)', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'decay' || i.kinds[p] === 'wobble', hint: (i) => [note([6, -1.6 * Math.sign(i.d)], 'no feedback, no correction')] },
  ],
});
/** Plan torque replayed on a pendulum with gravity (ml² = 1, mgl = k): τ_d(t) = θ̈_d + k sin θ_d, θ_d = A sin t. */
interface OdI { A: number; e0: number; k: number }
const OD_P = mkPlot(0, 6, -0.6, 0.6, 5);
const odS = memo(({ A, e0, k }: OdI) => sim((t, [th, om]) => [om!, -A * Math.sin(t) + k * Math.sin(A * Math.sin(t)) - k * Math.sin(th!)], [e0, A], 6.5, 650));
const odE = (i: OdI) => (t: number) => odS(i)(t)[0]! - i.A * Math.sin(t);
const odTrough = (i: OdI) => PI / Math.sqrt(i.k);
const odDrift = defineProbe<OdI, number[]>({
  id: 'control.open-loop-torque/sketch-pendulum-drift', concept: 'control.open-loop-torque', pattern: 'sketch-curve', prompt: 'Replay the plan torque: sketch e(t).', difficulty: 3,
  generate: (r) => ({ A: r.pick([0.4, 0.5, 0.6]), e0: r.sign() * r.pick([0.2, 0.3, 0.4]), k: r.pick([1, 4, 9]) }),
  scene: (i) => {
    const c: V2 = [13.4, 3.2], dn = (a: number) => addP(c, mulP(u(-90 + a / D), 2));
    return scene2([-1.7, -4.0, 16.4, 4.6], ...axesP(OD_P, 't', 'e', [-0.4, -0.2, 0.2, 0.4], intTicks(0, 6)),
      pt(OD_P.P(0, i.e0), 'accent', 'e(0)', 8), txt(addP(OD_P.P(0, i.e0), [1.7, 0.4 * Math.sign(i.e0)]), 'ė(0) = 0', 'accent', 14),
      seg(c, dn(0), 'fixed', 1.5, true), txt(addP(dn(0), [0.3, -0.4]), 'θ_d(0)', 'fixed', 13), armE([c, dn(i.e0)]), txt(addP(dn(i.e0), [0.2 * Math.sign(i.e0), -0.45]), 'θ(0)', 'given', 14),
      arr([15.6, 2.6], [15.6, 1.6], 'fixed', 'g'),
      txt([13.4, 0.2], 'τ = τ_d(t)', 'accent', 18), txt([13.4, -0.5], 'worked out on θ_d', 'given', 14),
      txt([13.4, -1.2], `mgl = ${i.k}, ml² = 1`, 'given', 14), txt([13.4, -1.9], 'nothing measured', 'given', 14));
  },
  widget: () => skW(OD_P),
  truth: (i) => skT(OD_P, odE(i)),
  // the start error must swing (gravity at θ differs from gravity at θ_d) and keep swinging
  judge: (p, i) => {
    const tr = Array.from({ length: 31 }, (_, k) => odE(i)((6 * k) / 30)), v = p.map((_, k) => skV(OD_P, p, k));
    const mv = v.reduce((a, b) => a + b, 0) / 31, mt = tr.reduce((a, b) => a + b, 0) / 31;
    const cov = v.reduce((a, x, k) => a + (x - mv) * (tr[k]! - mt), 0), sv = Math.sqrt(v.reduce((a, x) => a + (x - mv) ** 2, 0)), st = Math.sqrt(tr.reduce((a, x) => a + (x - mt) ** 2, 0));
    const corr = sv > 1e-9 ? cov / (sv * st) : 0, rms = rmsA(v, tr), late = Math.max(...v.slice(15).map(Math.abs));
    return { ok: corr >= 0.7 && rms <= 0.45 * Math.abs(i.e0) && late >= 0.5 * Math.abs(i.e0), err: rms };
  },
  reveal: (i) => [...curveP(OD_P, odE(i), 0, 6, 'truth', 3), truthText([5, -3.5], 'swings, never fades', 15)],
  hints: (i) => {
    const s = OD_P.P(0, i.e0), tq = odTrough(i);
    return [
      [ring(s, 0.4), box([13.4, -0.15], 4.2, 1.4)],
      [note([5, 3.7], 'gravity at θ, not θ_d', 14), nudge(addP(s, [0.25, 0]), OD_P.P(0.8 * tq, 0), 'pulled back')],
      [seg(OD_P.P(0, -Math.abs(i.e0)), OD_P.P(6, -Math.abs(i.e0)), 'hint', 1.5, true), seg(OD_P.P(0, Math.abs(i.e0)), OD_P.P(6, Math.abs(i.e0)), 'hint', 1.5, true), note([5, -3.5], 'no damping', 14)],
      [mark(OD_P.P(tq, odE(i)(tq)), `ω ≈ √${i.k}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.slice(10).every((_, k) => Math.abs(skV(OD_P, p, k + 10) - i.e0) < 0.5 * Math.abs(i.e0)), hint: () => [note([5, 2.9], 'gravity differs off the path')] },
    { test: (p, i) => Math.max(...p.slice(18).map((_, k) => Math.abs(skV(OD_P, p, k + 18)))) < 0.3 * Math.abs(i.e0), hint: () => [note([5, 2.9], 'nothing damps the swing')] },
  ],
});
push(olSketch, olPick, odDrift);

// ═════════════ control.feedback-idea ═════════════
interface GuI { g: number; h: number }
const GU_P = mkPlot(0, 6, -2.2, 2.2);
const guF = ({ g, h }: GuI) => (t: number) => (t < 1 - 1e-9 ? 0 : g * 0.5 ** ((t - 1) / h));
const gustSketch = defineProbe<GuI, number[]>({
  id: 'control.feedback-idea/sketch-gust', concept: 'control.feedback-idea', pattern: 'sketch-curve', prompt: 'Sketch the error with feedback on.', difficulty: 2,
  generate: (r) => ({ g: r.sign() * r.pick([1.2, 1.5, 1.8]), h: r.pick([0.5, 0.75, 1]) }),
  // only the first stretch of the feedback response is drawn: the learner must see that the error
  // shrinks by the same fraction in every equal time step and carry that on
  scene: (i) => scene2(GU_P.view, ...axesP(GU_P, 't', 'e', [-2, -1, 1, 2], intTicks(0, 6)),
    seg(GU_P.P(0, 0), GU_P.P(1, 0), 'accent', 3), arr(GU_P.P(1, 0), GU_P.P(1, i.g), 'accent', 'gust'),
    ...curveP(GU_P, () => i.g, 1, 6, 'given', 2, true), txt(GU_P.P(5, i.g + (i.g > 0 ? 0.35 : -0.35)), 'no feedback', 'given', 14),
    ...curveP(GU_P, guF(i), 1, 1 + i.h, 'accent', 3.5), txt(GU_P.P(1 + i.h + 1.1, 0.8 * i.g), 'feedback on', 'accent', 14),
    pt(GU_P.P(1 + i.h, i.g / 2), 'accent', undefined, 6)),
  widget: () => skW(GU_P),
  truth: (i) => skT(GU_P, guF(i)),
  // keeps halving: rejects an instant drop to 0, a straight ramp and a wrong halving time
  judge: (p, i) => {
    const at = (t: number) => skAt(GU_P, p, t), s = Math.sign(i.g), rms = rmsA(p, skT(GU_P, guF(i)));
    const ok = Math.abs(at(0.5)) <= 0.2 && Math.abs(at(1 + 2 * i.h) - i.g / 4) <= 0.3 * Math.abs(i.g / 4) + 0.1
      && Math.abs(at(1 + 3 * i.h) - i.g / 8) <= 0.15 && p.every((_, k) => k * 0.2 < 1.1 || s * skV(GU_P, p, k) >= -0.1)
      && Math.abs(at(6)) <= 0.15 && rms <= 0.6;
    return { ok, err: rms };
  },
  reveal: (i) => [...curveP(GU_P, guF(i), 1, 6, 'truth', 3), ...[1, 2, 3].map((k) => truthPoint(GU_P.P(1 + k * i.h, i.g / 2 ** k))),
    truthText(GU_P.P(4.2, i.g * 0.55), `halves every ${n(i.h)} s`, 15)],
  hints: (i) => [
    [ring(GU_P.P(1 + i.h, i.g / 2), 0.45), note(GU_P.P(4, -0.8 * Math.sign(i.g)), `half in ${n(i.h)} s`, 15)],
    [nudge(GU_P.P(1 + i.h + 0.1, i.g / 2), GU_P.P(1 + 1.8 * i.h, i.g * 0.3)), note(GU_P.P(4, -1.3 * Math.sign(i.g)), 'same ratio again', 15)],
    [mark(GU_P.P(1 + 2 * i.h, i.g / 4), 'half again')],
    [mark(GU_P.P(1 + 3 * i.h, i.g / 8))],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(GU_P, p, 30) - i.g) < 0.5, hint: () => [note([5, -3.0], 'feedback fights the error')] },
    { test: (p) => Math.abs(skV(GU_P, p, 2)) > 0.5, hint: () => [note([5, -3.0], 'no error before the gust')] },
    { test: (p, i) => Math.abs(skAt(GU_P, p, 1 + 2 * i.h)) < 0.1, hint: () => [note([5, -3.0], 'each step only halves')] },
    { test: (p, i) => Math.abs(skAt(GU_P, p, 1 + 2 * i.h) - i.g / 2) < 0.2 * Math.abs(i.g), hint: () => [note([5, -3.0], 'keeps shrinking at that rate')] },
  ],
});

const LOOP_TILES = ['measure θ', 'compare with θ_d', 'compute torque', 'apply torque'];
const LOOP_START = ['measuring', 'comparing', 'computing torque', 'applying torque'];
const LOOP_SLOTS: V2[] = [[0, 2.2], [2.6, 0], [0, -2.2], [-2.6, 0]];
/** The loop read from step `start`: tile ids in slot order. */
const loopCycle = (start: number) => [0, 1, 2, 3].map((k) => (start + k) % 4);
const loopOrder = defineProbe<{ shown: number[]; q: number; start: number }, number[]>({
  id: 'control.feedback-idea/order-loop', concept: 'control.feedback-idea', pattern: 'order-steps', prompt: 'Order the feedback loop from a given step.', difficulty: 1,
  promptFor: ({ start }) => `Order the loop, starting with ${LOOP_START[start]}.`,
  generate: (r) => {
    const start = r.int(0, 3), q = r.pick([30, 45, 60, 120, 135]);
    for (;;) { const shown = scramble(r, 4); if (shown.some((x, k) => x !== loopCycle(start)[k])) return { shown, q, start }; }
  },
  scene: ({ q }) => {
    const base: V2 = [-7, -1.5], tip = addP(base, mulP(u(q), 2.4)), tgt = addP(base, mulP(u(q + 25), 2.4));
    return scene2([-10.5, -3.4, 4.2, 3.4],
      ...LOOP_SLOTS.map((s): El2 => poly([[s[0] - 1.25, s[1] - 0.4], [s[0] + 1.25, s[1] - 0.4], [s[0] + 1.25, s[1] + 0.4], [s[0] - 1.25, s[1] + 0.4]], 'fixed', 2, true, true)),
      ...LOOP_SLOTS.map((s, k): El2 => txt(s, String(k + 1), 'fixed', 18)),
      ...curl([0, 0], 1.6, 80, -170, 'fixed'),
      armE([base, tip]), seg(base, tgt, 'accent', 2, true), txt(addP(tgt, mulP(u(q + 25), 0.5)), 'θ_d', 'accent', 15), txt(addP(tip, mulP(u(q), 0.45)), 'θ', 'given', 15),
      pt(base, 'accent', undefined, 5), txt([-7, -2.6], 'sensor at joint', 'given', 14));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => LOOP_TILES[k]!) }),
  truth: ({ shown, start }) => loopCycle(start).map((k) => shown.indexOf(k)),
  reveal: ({ start }) => loopCycle(start).map((t, k): El2 => truthText(addP(LOOP_SLOTS[k]!, [0, -0.75]), LOOP_TILES[t]!, 13)),
  hints: ({ start }) => [
    [ring([-7, -1.5], 0.5), note([-7, 2.6], 'it’s a cycle', 14)],
    [note([-7, -3.1], 'measure, then compare', 14)],
    [note([-3.4, 3.0], 'apply, then measure', 14)],
    [1, 2].map((k): El2 => note(addP(LOOP_SLOTS[k]!, [0, -0.75]), LOOP_TILES[loopCycle(start)[k]!]!, 13)),
  ],
  misconceptions: [
    { test: (p, { shown, start }) => shown[p[0]!] !== start, hint: () => [note([-3.6, -3.0], 'start where you’re told')] },
    { test: (p, { shown, start }) => p.every((x, k) => shown[x] === (start - k + 4) % 4), hint: () => [note([-3.6, -3.0], 'the loop runs forward')] },
  ],
});
push(gustSketch, loopOrder);

// ═════════════ control.computed-torque ═════════════
interface CtI { e0: number; kp: number; kv: number }
const CT_GAINS: [number, number][] = [[4, 4], [4, 2], [9, 3], [9, 6], [4, 1.6], [1, 2]];
/** Plot scaled to the start error, so a 16 % overshoot is still a visible dip. */
const ctPlot = memo(({ e0 }: { e0: number }) => mkPlot(0, 5, -1.3 * Math.abs(e0), 1.3 * Math.abs(e0)));
const ctP = (i: CtI) => ctPlot({ e0: i.e0 });
const ctE = memo(({ e0, kp, kv }: CtI) => so2(kv, kp, e0, 0, 6));
const ctZ = (i: CtI) => i.kv / (2 * Math.sqrt(i.kp));
/** Overshoot past 0, as a fraction of |e(0)| (0 when ζ ≥ 1). */
const ctOver = (i: CtI) => { const z = ctZ(i); return z >= 1 ? 0 : Math.exp((-PI * z) / Math.sqrt(1 - z * z)); };
const ctSketch = defineProbe<CtI, number[]>({
  id: 'control.computed-torque/sketch-error', concept: 'control.computed-torque', pattern: 'sketch-curve', prompt: 'Sketch the error e(t).', difficulty: 2,
  generate: (r) => { const [kp, kv] = r.pick(CT_GAINS); return { e0: r.sign() * r.pick([0.5, 0.8, 1]), kp, kv }; },
  scene: (i) => { const P = ctP(i), a = Math.abs(i.e0); return scene2(P.view, ...axesP(P, 't', 'e', [-a, -a / 2, a / 2, a], intTicks(0, 5)),
    pt(P.P(0, i.e0), 'accent', 'e(0)', 8), txt(addP(P.P(0, i.e0), [1.6, -0.45 * Math.sign(i.e0)]), 'ė(0) = 0', 'accent', 14),
    txt([5.6, 3.35], `ë + ${n(i.kv)} ė + ${n(i.kp)} e = 0`, 'given', 22)); },
  widget: (i) => skW(ctP(i)),
  truth: (i) => skT(ctP(i), (t) => ctE(i)(t)[0]!),
  // shape, not just closeness: with ζ < 1 the curve must dip past 0 by a good part of the real overshoot
  judge: (p, i) => {
    const P = ctP(i), rms = rmsA(p, skT(P, (t) => ctE(i)(t)[0]!)), dip = Math.min(...p.map((_, k) => skV(P, p, k) * Math.sign(i.e0)));
    const needDip = ctZ(i) < 0.9 ? -0.4 * Math.abs(i.e0) * ctOver(i) : Infinity;
    return { ok: rms <= 0.06 * 6 && dip <= needDip, err: rms };
  },
  reveal: (i) => curveP(ctP(i), (t) => ctE(i)(t)[0]!, 0, 5, 'truth', 3),
  hints: (i) => {
    const P = ctP(i), z = ctZ(i), s = P.P(0, i.e0);
    return [
      [ring(s, 0.4), box([5.6, 3.35], 6.4, 0.8)],
      [nudge(addP(s, [0.3, 0]), P.P(0.9, i.e0 * 0.35), 'pulled to 0')],
      [note([5.6, -3.4], z >= 1 ? 'ζ ≥ 1: no overshoot' : `ζ = ${n(z)}: overshoots`, 15)],
      [mark(P.P(1, ctE(i)(1)[0]!), 't = 1')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(skV(ctP(i), p, 30)) > 0.3 * Math.abs(i.e0), hint: () => [note([5.6, -2.8], 'the error dies out')] },
    { test: (p, i) => ctZ(i) < 0.9 && p.every((_, k) => skV(ctP(i), p, k) * Math.sign(i.e0) >= -0.4 * Math.abs(i.e0) * ctOver(i)), hint: () => [note([5.6, -2.8], 'light damping: it overshoots')] },
  ],
});

interface NoMI { kp: number; kv: number; t2f: number; kinds: string[]; answer: number }
const NM_P = mkPlot(0, 4, -0.6, 1.15, 5);
/** The small e(t) plot in the scene (filled on reveal). */
const NM_S = mkPlot(0, 4, -0.6, 1.15, 2.8, 5.6, -1.6);
const m11 = (t2: number) => M2([0, t2 * D])[0]![0]!;
const nmCurve = memo(({ kp, kv, m }: { kp: number; kv: number; m: number }) => so2(kv / m, kp / m, 1, 0, 4.5));
const nmPair = (i: NoMI, k: string): [number, number] => {
  const mf = m11(i.t2f), ms = m11(0);
  return k === 'right' ? [mf, ms] : k === 'same' ? [1, 1] : [ms, mf];
};
const nmF = (i: NoMI, m: number) => (t: number) => nmCurve({ kp: i.kp, kv: i.kv, m })(t)[0]!;
const noMPick = defineProbe<NoMI, number>({
  id: 'control.computed-torque/pick-no-m', concept: 'control.computed-torque', pattern: 'pick-picture', prompt: 'Drop M(θ): which plot shows the error?', difficulty: 3,
  generate: (r) => { const [kp, kv] = r.pick([[9, 4], [9, 5], [9, 3.6]] as [number, number][]); const s = shuffled(r, 'right', ['same', 'swap']); return { kp, kv, t2f: r.pick([140, 150, 160]), kinds: s.options, answer: s.answer }; },
  scene: (i) => {
    const fold = fk([1.4, 1.4], [20, i.t2f], [-7.6, -1.9]).pts, str = fk([1.4, 1.4], [20, 0], [-4.6, -1.9]).pts;
    return scene2([-8.6, -3.2, 7.4, 3.4],
      txt([-0.6, 2.85], `τ = (θ̈_d − ${n(i.kv)}ė − ${n(i.kp)}e) + Cθ̇ + N`, 'given', 20), txt([-0.6, 2.2], 'M(θ) factor removed', 'accent', 15),
      txt([-0.6, 1.65], 'joint 1, θ_d fixed', 'given', 14),
      armE(fold), txt([-7.2, -2.75], `folded: M₁₁ = ${n(m11(i.t2f), 1)}`, 'given', 14),
      armE(str), txt([-3.4, -2.75], `stretched: M₁₁ = ${n(m11(0), 1)}`, 'given', 14),
      ...axesP(NM_S, 't', 'e', [1], [1, 2, 3, 4]), pt(NM_S.P(0, 1), 'accent', 'e(0)', 6));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => { const [a, b] = nmPair(i, k); return plotCard(NM_P, 't', 'e', [{ f: nmF(i, a), role: 'given' }, { f: nmF(i, b), role: 'accent' }], [txt([7.6, 2.9], 'folded', 'given', 14), txt([7.6, 2.2], 'stretched', 'accent', 14)]); }) }),
  truth: (i) => i.answer,
  // the answer's two curves, plus the one curve both postures share when M(θ) stays in the law
  reveal: (i) => [
    ...curveP(NM_S, nmF(i, 1), 0, 4, 'fixed', 2.5, true), txt(NM_S.P(2.9, 0.75), 'with M: same', 'fixed', 13),
    ...curveP(NM_S, nmF(i, m11(i.t2f)), 0, 4, 'truth', 2.5), ...curveP(NM_S, nmF(i, m11(0)), 0, 4, 'truth', 3.5),
    truthText(NM_S.P(2.9, -0.45), 'heavy: slow, bouncy', 13)],
  hints: (i) => [
    [box([-0.6, 2.85], 11, 0.8)],
    [note([-4.6, 0.95], `M₁₁ ë + ${n(i.kv)}ė + ${n(i.kp)}e = 0`, 15)],
    [note([-4.6, 0.35], 'bigger M₁₁: slower', 14)],
    [note([-4.6, -0.25], `stretched: ω = √(${n(i.kp)}/${n(m11(0), 1)})`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'same', hint: () => [note([-4.6, 0.35], 'without M, posture matters')] },
    { test: (p, i) => i.kinds[p] === 'swap', hint: () => [note([-4.6, 0.35], 'heavier pose responds slower')] },
  ],
});

const KP_W = [1, 1.5, 2, 2.5, 3];
const KP_P = mkPlot(0, 6, -1.3, 1.3);
const kpSet = defineProbe<{ w: number }, number>({
  id: 'control.computed-torque/set-kp', concept: 'control.computed-torque', pattern: 'set-value', prompt: 'Set K_p for this error frequency.', difficulty: 2,
  generate: (r) => ({ w: r.pick(KP_W) }),
  // the formula and every note sit in a column right of the plot, clear of the curve
  scene: ({ w }) => scene2([KP_P.view[0], KP_P.view[1], 16.2, KP_P.view[3]], ...axesP(KP_P, 't', 'e', [-1, 1], intTicks(0, 6)),
    ...curveP(KP_P, (t) => Math.cos(w * t), 0, 6, 'given', 2.5, true),
    txt([13.4, 3.0], 'ë + K_p e = 0', 'given', 20), txt([13.4, 2.2], `want ω = ${n(w)} rad/s`, 'accent', 17)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, display: 'slider' }),
  truth: ({ w }) => w * w,
  reveal: ({ w }) => [truthText([13.4, -2.4], `K_p = ${n(w * w)}`, 22)],
  hints: ({ w }) => [
    [box([13.4, 2.2], 5.0, 0.7)],
    [note([13.4, 1.3], 'e = cos(√K_p t)', 16)],
    [note([13.4, 0.5], `K_p between ${n(Math.floor(w * w))} and ${n(Math.ceil(w * w + 0.01))}`, 15)],
    [note([13.4, -0.3], `√K_p = ${n(w)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { w }) => Math.abs(p - w) < 0.13 && w !== 1, hint: () => [note([13.4, -1.2], 'K_p is ω squared')] },
    { test: (p, { w }) => Math.abs(p - 2 * w) < 0.13 && w !== 2, hint: () => [note([13.4, -1.2], 'ω = √K_p, not K_p/2')] },
  ],
});
/** Error convention: conv 0 → e = θ − θ_d (law −K_v ė − K_p e); conv 1 → e = θ_d − θ (law +K_v ė + K_p e). */
interface EsI { conv: 0 | 1; q: number; de: number; order: number[]; answer: number }
const ES_LAW = ['v = θ̈_d − K_v ė − K_p e', 'v = θ̈_d + K_v ė + K_p e', 'v = θ̈_d − K_v ė + K_p e', 'v = θ̈_d + K_v ė − K_p e'];
const ES_C: V2 = [-3.4, -1.6], ES_R = 2.6;
const esE = ({ conv, de }: EsI) => (conv ? -de : de);
const errSign = defineProbe<EsI, number>({
  id: 'control.computed-torque/error-sign', concept: 'control.computed-torque', pattern: 'pick-picture', prompt: 'Which law drives this error to zero?', difficulty: 2,
  generate: (r) => { const conv = r() < 0.5 ? 0 : 1, order = r.shuffle([0, 1, 2, 3]); return { conv, q: r.pick([70, 90, 110]), de: r.sign() * r.pick([20, 25, 30]), order, answer: order.indexOf(conv) }; },
  scene: (i) => {
    const th = i.q + i.de, tip = addP(ES_C, mulP(u(th), ES_R)), tg = addP(ES_C, mulP(u(i.q), ES_R));
    return scene2([-6.6, -2.4, 6.6, 3.4], seg(ES_C, tg, 'accent', 2, true), txt(addP(ES_C, mulP(u(i.q), ES_R + 0.4)), 'θ_d', 'accent', 15),
      armE([ES_C, tip]), txt(addP(ES_C, mulP(u(th), ES_R + 0.4)), 'θ', 'given', 15), arcE(ES_C, 1.3, Math.min(i.q, th), Math.max(i.q, th), 'given'),
      txt([2.8, 2.6], i.conv ? 'e = θ_d − θ' : 'e = θ − θ_d', 'accent', 22), txt([2.8, 1.7], 'τ = M v + C θ̇ + N', 'given', 17), txt([2.8, 1.0], 'pick the v', 'given', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(ES_LAW[k]!, 17)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText([2.8, -1.8], ES_LAW[i.conv]!, 17)],
  hints: (i) => {
    const th = i.q + i.de;
    return [
      [box([2.8, 2.6], 3.2, 0.75)],
      [note(addP(ES_C, mulP(u((i.q + th) / 2), 1.75)), `e = ${n(esE(i))}°`, 15)],
      [...curl(ES_C, 0.9, th, i.q, 'hint', 'restore')],
      [note([2.8, 0.1], i.conv ? 'e > 0 → push +' : 'e > 0 → push −', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.order[p] === 1 - i.conv, hint: () => [note([2.8, -0.6], 'check how e is defined')] },
    { test: (p, i) => i.order[p]! >= 2, hint: () => [note([2.8, -0.6], 'ė and e share a sign')] },
  ],
});
push(ctSketch, noMPick, kpSet, errSign);

// ═════════════ control.feedforward-feedback ═════════════
interface FbI { m: number; kp: number; kv: number; e: number; ed: number; tt: number }
const FB_P = mkPlot(0, 6, -2.2, 2.2, 5);
const fbT = ({ m, kp, kv, e, ed }: FbI) => cl(m * (-kv * ed - kp * e));
const fbSize = defineProbe<FbI, number>({
  id: 'control.feedforward-feedback/feedback-size', concept: 'control.feedforward-feedback', pattern: 'set-value', prompt: 'Set the feedback torque τ_fb now.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const on = r() < 0.34, m = r.pick([1, 2]), kp = r.pick([2, 4]), kv = r.pick([2, 3]);
      const e = on ? 0 : r.pick([0, 0.5, -0.5, 1, -1]), ed = on ? 0 : r.pick([0, 0.5, -0.5]);
      const i = { m, kp, kv, e, ed, tt: r.pick([2, 3, 4]) };
      if (Math.abs(fbT(i)) <= 9.5 && (on || e !== 0 || ed !== 0)) return i;
    }
  },
  scene: (i) => {
    const th = (t: number) => Math.sin(0.8 * t) * 1.2, at = FB_P.P(i.tt, th(i.tt) + i.e);
    return scene2([-1.7, -3.6, 18.5, 3.8], ...axesP(FB_P, 't', 'θ', [-1, 1], intTicks(0, 6)),
      ...curveP(FB_P, th, 0, 6, 'given', 2.5, true), txt(FB_P.P(5.6, th(5.6) + 0.5), 'θ_d', 'given', 15),
      pt(at, 'accent', 'θ', 8), i.e !== 0 && seg(FB_P.P(i.tt, th(i.tt)), at, 'accent', 2),
      txt([14.5, 3.0], 'τ_fb = M(−K_v ė − K_p e)', 'given', 18),
      txt([14.5, 1.8], `M = ${n(i.m)}`, 'given', 17), txt([14.5, 1.0], `K_p = ${n(i.kp)}, K_v = ${n(i.kv)}`, 'given', 17),
      txt([14.5, -0.4], `e = ${n(i.e)}`, 'accent', 19), txt([14.5, -1.3], `ė = ${n(i.ed)}`, 'accent', 19));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 0.5, display: 'slider' }),
  truth: (i) => fbT(i),
  reveal: (i) => [truthText([14.5, -2.6], `τ_fb = ${n(fbT(i))}`, 20)],
  hints: (i) => [
    [box([14.5, -0.85], 3.4, 1.9)],
    [note([14.5, -2.6], i.e === 0 && i.ed === 0 ? 'on the path?' : 'pushes against e', 15)],
    [note([14.5, -3.2], `−K_p e = ${n(-i.kp * i.e)}`, 15)],
    [note([14.5, 2.4], `−K_v ė = ${n(-i.kv * i.ed)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => fbT(i) !== 0 && Math.abs(p + fbT(i)) < 0.3, hint: () => [note([5, -3.2], 'feedback opposes the error')] },
    { test: (p, i) => i.m !== 1 && fbT(i) !== 0 && Math.abs(p - fbT(i) / i.m) < 0.3, hint: () => [note([5, -3.2], 'multiply by M')] },
  ],
});

interface TfI { w: number; e0: number; A: number }
/** Plot scaled to the start kick K_p|e(0)|, so the sign change at t = 1/ω stays visible. */
const tfP = memo(({ w, e0 }: TfI) => { const R = 1.3 * w * w * Math.abs(e0); return mkPlot(0, 4, -R, R); });
const tfb = ({ w, e0 }: TfI) => (t: number) => e0 * w * w * Math.exp(-w * t) * (w * t - 1);
const tfbSketch = defineProbe<TfI, number[]>({
  id: 'control.feedforward-feedback/sketch-feedback', concept: 'control.feedforward-feedback', pattern: 'sketch-curve', prompt: 'Sketch the feedback torque τ_fb(t).', difficulty: 3,
  generate: (r) => { const w = r.pick([2, 3]), e0 = r.sign() * r.pick([0.4, 0.5]); return { w, e0, A: snapTo(r.pick([0.5, 0.8]) * w * w * Math.abs(e0), 0.1) }; },
  scene: (i) => { const P = tfP(i), a = i.w * i.w * Math.abs(i.e0); return scene2(P.view, ...axesP(P, 't', 'τ', [-a, -a / 2, a / 2, a], intTicks(0, 4)),
    ...curveP(P, (t) => -i.A * Math.sin(2 * t), 0, 4, 'given', 2, true), txt(P.P(3.6, -i.A * Math.sin(7.2) - 0.2 * a), 'τ_ff', 'given', 15),
    txt([5, 3.5], `K_p = ${n(i.w * i.w)}, K_v = ${n(2 * i.w)}, M = 1`, 'given', 17), txt([5, -3.5], `e(0) = ${n(i.e0)}, ė(0) = 0`, 'accent', 17)); },
  widget: (i) => skW(tfP(i)),
  truth: (i) => skT(tfP(i), tfb(i)),
  // starts against e(0) with the full K_p kick, then changes sign near t = 1/ω (the damping term takes over)
  judge: (p, i) => {
    const P = tfP(i), a = i.w * i.w * Math.abs(i.e0), sg = -Math.sign(i.e0), v = p.map((_, k) => skV(P, p, k)), rms = rmsA(p, skT(P, tfb(i)));
    let cross = -1;
    for (let k = 1; k < v.length && cross < 0; k++) if (sg * v[k]! < 0 && sg * v[k - 1]! >= 0) cross = (4 * (k - 1 + v[k - 1]! / (v[k - 1]! - v[k]!))) / 30;
    const ok = sg * v[0]! >= 0.6 * a && cross >= 0.65 / i.w && cross <= 1.4 / i.w && rms <= 0.07 * 6;
    return { ok, err: rms };
  },
  reveal: (i) => { const P = tfP(i); return [...curveP(P, tfb(i), 0, 4, 'truth', 3), truthText(P.P(2.6, 0.45 * Math.sign(i.e0) * i.w * i.w * Math.abs(i.e0)), 'kick, then brake', 15)]; },
  // the notes sit where the dashed τ_ff = −A sin 2t is on the other side of the axis
  hints: (i) => { const P = tfP(i), a = i.w * i.w * Math.abs(i.e0), sg = -Math.sign(i.e0), tn = sg > 0 ? 1.1 : 2.4; return [
    [ring(P.P(0, sg * a), 0.4), note(P.P(tn, sg * 0.85 * a), 'e(0) ≠ 0, ė(0) = 0', 14)],
    [nudge(P.P(0.3 / i.w, sg * a * 0.3), P.P(0.3 / i.w, sg * a * 0.85)), note(P.P(tn, sg * 0.62 * a), 'starts at −K_p e(0)', 14)],
    [mark(P.P(1 / i.w, 0), 'K_v ė wins'), note(P.P(sg > 0 ? 2.6 : 1.1, -sg * a * 0.6), 'fades as e → 0', 15)],
    [mark(P.P(0, sg * a), n(sg * a)), mark(P.P(2 / i.w, tfb(i)(2 / i.w)))],
  ]; },
  misconceptions: [
    { test: (p, i) => Math.sign(skV(tfP(i), p, 0)) === Math.sign(i.e0) && Math.abs(skV(tfP(i), p, 0)) > 0.3 * i.w * i.w * Math.abs(i.e0), hint: () => [note([5, 2.6], 'it pushes against e(0)')] },
    { test: (p, i) => rmsA(p, skT(tfP(i), (t) => -i.A * Math.sin(2 * t))) < 0.5, hint: () => [note([5, 2.6], 'that is τ_ff, not τ_fb')] },
    { test: (p, i) => p.every((_, k) => -Math.sign(i.e0) * skV(tfP(i), p, k) >= -0.02 * i.w * i.w), hint: () => [note([5, 2.6], 'e moves fast: braking wins')] },
  ],
});
push(fbSize, tfbSketch);

// ═════════════ control.computed-torque-stability ═════════════
const EIG_V: Box = [-4.5, -3.2, 2.5, 3.2];
const eigPlane = (): El2[] => [grid(0.5), { k: 'grid', step: 1, role: 'fixed', labels: 1 }, txt([2.2, -0.35], 'Re', 'fixed', 14), txt([0.35, 3.0], 'Im', 'fixed', 14)];
const eigPlace = defineProbe<{ a: number; b: number }, V2>({
  id: 'control.computed-torque-stability/place-eigenvalue', concept: 'control.computed-torque-stability', pattern: 'place-point', prompt: 'Place the upper root λ.', difficulty: 2,
  generate: (r) => ({ a: r.pick([0.5, 1, 1.5, 2]), b: r.pick([1, 1.5, 2, 2.5]) }),
  scene: ({ a, b }) => scene2(EIG_V, ...eigPlane(), txt([-2.2, 2.75], `λ² + ${n(2 * a)}λ + ${n(a * a + b * b)} = 0`, 'given', 22), txt([-2.2, 2.15], `K_v = ${n(2 * a)}, K_p = ${n(a * a + b * b)}`, 'accent', 15)),
  widget: () => ({ k: 'point', start: [1, 0.5], snap: 0.5 }),
  truth: ({ a, b }) => [-a, b],
  reveal: ({ a, b }) => [truthPoint([-a, b], 'λ₁'), truthPoint([-a, -b], 'λ₂')],
  hints: ({ a, b }) => [
    [box([-2.2, 2.75], 4.4, 0.7)],
    [nudge([0.6, -1.2], [-1.4, -1.2], 'left half')],
    [seg([-a, -3.1], [-a, 3.1], 'hint', 2, true), note([-a, -2.8], 'Re = −K_v/2', 14)],
    [note([1.2, 2.0], `Im² = ${n(a * a + b * b)} − ${n(a * a)}`, 15)],
  ],
  misconceptions: [
    { test: (p) => p[0] > 0.1, hint: () => [note([1.2, 1.4], 'positive gains: Re < 0')] },
    { test: (p, { a, b }) => Math.hypot(p[0] + a, p[1] + b) < 0.3, hint: () => [note([1.2, 1.4], 'that’s the lower root')] },
  ],
});

/** Roots of a monic polynomial zⁿ + c₀zⁿ⁻¹ + … + c_{n−1} (Durand–Kerner), as [re, im]. */
const polyRoots = (c: readonly number[]): V2[] => {
  let z: V2[] = c.map((_, k) => [1.3 * Math.cos(0.4 + 0.9 * k), 1.3 * Math.sin(0.4 + 0.9 * k)]);
  const ev = ([x, y]: V2): V2 => { let re = 1, im = 0; for (const ck of c) [re, im] = [re * x - im * y + ck, re * y + im * x]; return [re, im]; };
  for (let it = 0; it < 600; it++) {
    z = z.map((zi, i) => {
      let dr = 1, di = 0;
      z.forEach((zj, j) => { if (j !== i) { const a = zi[0] - zj[0], b = zi[1] - zj[1]; [dr, di] = [dr * a - di * b, dr * b + di * a]; } });
      const [pr, pi] = ev(zi), den = dr * dr + di * di || 1e-12;
      return [zi[0] - (pr * dr + pi * di) / den, zi[1] - (pi * dr - pr * di) / den];
    });
  }
  return z;
};
/** det(λ²I + λK_v + K_p) for symmetric 2×2 gains, as monic quartic coefficients. */
type G2 = readonly [number, number, number];   // [k11, k12, k22]
const charQ = (P: G2, V: G2) => [V[0] + V[2], P[0] + P[2] + V[0] * V[2] - V[1] * V[1], V[0] * P[2] + V[2] * P[0] - 2 * V[1] * P[1], P[0] * P[2] - P[1] * P[1]];
/** Routh–Hurwitz for the quartic: every root strictly left of the imaginary axis. */
const hurwitz = ([a3, a2, a1, a0]: readonly number[]) => a3! > 1e-9 && a1! > 1e-9 && a0! > 1e-9 && a3! * a2! - a1! > 1e-9 && a3! * a2! * a1! - a1! * a1! - a3! * a3! * a0! > 1e-9;
const pdG = (K: G2) => K[0] > 0 && K[0] * K[2] - K[1] * K[1] > 0;
type GsKind = 'pd' | 'pdneg' | 'posind' | 'negdiag';
interface GsCard { kind: GsKind; P: G2; V: G2 }
interface GsI { cards: GsCard[] }
const gsOk = (c: GsCard) => hurwitz(charQ(c.P, c.V));
const gsCard = (r: { pick: <T>(x: readonly T[]) => T }, kind: GsKind): GsCard => {
  const V: G2 = [r.pick([1, 2, 3]), 0, r.pick([1, 2, 3])];
  for (;;) {
    if (kind === 'pd') { const P: G2 = [r.pick([2, 3, 4]), r.pick([0, 1]), r.pick([2, 3, 4])]; if (P[0] * P[2] - P[1] ** 2 >= 1) return { kind, P, V }; }
    if (kind === 'pdneg') { const P: G2 = [r.pick([2, 3]), r.pick([-1, -1.5]), r.pick([2, 3])]; if (P[0] * P[2] - P[1] ** 2 >= 0.75) return { kind, P, V }; }
    if (kind === 'posind') { const P: G2 = [r.pick([1, 2]), r.pick([2, 3]), r.pick([1, 2])]; if (P[0] * P[2] - P[1] ** 2 <= -1) return { kind, P, V }; }
    if (kind === 'negdiag') {
      const bad = r.pick([0, -1]), where = r.pick([0, 1, 2, 3]), P: number[] = [r.pick([2, 3]), 0, r.pick([2, 3])], W: number[] = [...V];
      if (where < 2) P[where * 2] = bad; else W[(where - 2) * 2] = bad;
      return { kind, P: P as unknown as G2, V: W as unknown as G2 };
    }
  }
};
const gsHasZero = (c: GsCard) => [c.P[0], c.P[2], c.V[0], c.V[2]].some((x) => x === 0);
const gsHasNeg = (c: GsCard) => [c.P[0], c.P[2], c.V[0], c.V[2]].some((x) => x < 0);
const GS_Y = (k: number) => 0.7 - 0.9 * k, GS_X = (re: number) => 0.6 + 0.95 * clamp(re, -4.2, 2.2);
const gainCard = (c: GsCard): Scene2 => scene2([-2.2, -1.5, 2.2, 1.5],
  txt([-1.55, 0.45], 'K_p =', 'given', 15), mat([-0.95, 0.95], [[c.P[0], c.P[1]], [c.P[1], c.P[2]]], 'given', 24),
  txt([0, -1.05], `K_v = diag(${n(c.V[0])}, ${n(c.V[2])})`, 'accent', 15));
const gainPick = defineProbe<GsI, number[]>({
  id: 'control.computed-torque-stability/pick-stable-gains', concept: 'control.computed-torque-stability', pattern: 'pick-picture', prompt: 'Pick every gain set that converges.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const kinds: GsKind[] = [r.pick(['pd', 'pdneg'] as const), r() < 0.8 ? 'posind' : 'negdiag', r.pick(['pd', 'pdneg', 'posind', 'negdiag'] as const), r.pick(['pd', 'pdneg', 'posind', 'negdiag'] as const)];
      const cards = r.shuffle(kinds.map((k) => gsCard(r, k)));
      // keep the instance only where the eigenvalue truth agrees with "both gains positive definite"
      const k = cards.filter(gsOk).length;
      if (k >= 1 && k <= 3 && cards.every((c) => gsOk(c) === (pdG(c.P) && pdG(c.V)))) return { cards };
    }
  },
  scene: () => scene2([-5.4, -4.0, 7.4, 3.0], txt([1, 2.45], 'ë + K_v ė + K_p e = 0', 'given', 20), txt([1, 1.8], 'K_p, K_v symmetric', 'given', 15),
    txt([-4.4, 1.25], 'Re of roots', 'fixed', 13),
    ...[0, 1, 2, 3].flatMap((k): El2[] => [txt([-4.4, GS_Y(k)], `card ${k + 1}`, 'fixed', 13), seg([GS_X(-4.2), GS_Y(k)], [GS_X(2.2), GS_Y(k)], 'fixed', 1.5)]),
    seg([GS_X(0), 1.05], [GS_X(0), -2.35], 'fixed', 1.5, true), txt([GS_X(0), -2.7], 'Re = 0', 'fixed', 13)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(gainCard) }),
  truth: ({ cards }) => cards.map((c, k) => (gsOk(c) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ cards }) => [
    ...cards.flatMap((c, k): El2[] => [{ k: 'dots', pts: polyRoots(charQ(c.P, c.V)).map(([re]) => clP([GS_X(re), GS_Y(k)])), role: 'truth', size: 6 },
      txt([GS_X(2.2) + 0.7, GS_Y(k)], gsOk(c) ? 'all left' : 'not all', gsOk(c) ? 'truth' : 'fixed', 13)]),
    truthText([5.4, -2.6], `${cards.filter(gsOk).length} converge`, 17)],
  hints: () => [
    [box([1, 2.45], 6.2, 0.75)],
    [nudge([GS_X(0) - 0.2, -3.4], [GS_X(-3), -3.4], 'roots go left')],
    [note([5.4, 0.5], 'both positive definite?', 14)],
    [note([5.4, -0.3], 'a > 0 and det > 0', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((k) => cards[k]!.kind === 'posind'), hint: () => [note([5.4, -1.3], 'positive entries aren’t enough')] },
    { test: (p, { cards }) => cards.some((c, k) => c.kind === 'pdneg' && !p.includes(k)), hint: () => [note([5.4, -1.3], 'negative off-diagonal can be fine')] },
    { test: (p, { cards }) => p.some((k) => gsHasZero(cards[k]!)), hint: () => [note([5.4, -1.9], 'zero gain never converges')] },
    { test: (p, { cards }) => p.some((k) => gsHasNeg(cards[k]!)), hint: () => [note([5.4, -1.9], 'negative gain pushes away')] },
  ],
});

/** K = s₁ v vᵀ + s₂ w wᵀ with w ⟂ v: v is an eigenvector of K with eigenvalue s₁. */
const eigM = (v: readonly [number, number], s1: number, s2: number): [[number, number], [number, number]] => {
  const w = [-v[1], v[0]] as const, e = (i: 0 | 1, j: 0 | 1) => cl(s1 * v[i] * v[j] + s2 * w[i] * w[j]);
  return [[e(0, 0), e(0, 1)], [e(1, 0), e(1, 1)]];
};
interface HfI { v: [number, number]; m1: number; m2: number; b1: number; b2: number }
const hfKp = (i: HfI) => eigM(i.v, i.m1, i.m2), hfKv = (i: HfI) => eigM(i.v, i.b1, i.b2);
const qform = (K: readonly (readonly number[])[], v: readonly number[]) => cl(v[0]! * (K[0]![0]! * v[0]! + K[0]![1]! * v[1]!) + v[1]! * (K[1]![0]! * v[0]! + K[1]![1]! * v[1]!));
/** α = v₁ᵀK_p v₁ and β = v₁ᵀK_v v₁, read off the matrices as shown. */
const hfAB = (i: HfI) => ({ al: qform(hfKp(i), i.v), be: qform(hfKv(i), i.v) });
const hfRoot = (i: HfI): V2 => { const { al, be } = hfAB(i); return [cl(-be / 2), cl(Math.sqrt(Math.max(0, al - (be * be) / 4)))]; };
/** The roots of λ² + bλ + m = 0 (complex pair or two reals). */
const quadRoots = (b: number, m: number): V2[] => { const d = (b * b) / 4 - m; return d >= 0 ? [[-b / 2 + Math.sqrt(d), 0], [-b / 2 - Math.sqrt(d), 0]] : [[-b / 2, Math.sqrt(-d)], [-b / 2, -Math.sqrt(-d)]]; };
const hfPlace = defineProbe<HfI, V2>({
  id: 'control.computed-torque-stability/eigvec-root', concept: 'control.computed-torque-stability', pattern: 'place-point', prompt: 'Place the upper root λ.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const [m1, m2] = r.shuffle([2, 3, 4, 5]).slice(0, 2) as [number, number];
      const i: HfI = { v: r.pick([[1, 0], [0, 1], [0.6, 0.8], [0.8, 0.6], [0.8, -0.6], [0.6, -0.8]] as [number, number][]), m1, m2, b1: r.pick([1, 2, 3]), b2: r.pick([1, 2, 3]) };
      const { al, be } = hfAB(i); if (al - be * be / 4 >= 0.8 && Math.sqrt(al - be ** 2 / 4) <= 2.8) return i;
    }
  },
  scene: (i) => scene2([-6.5, -3.7, 2.5, 3.2], ...eigPlane(),
    txt([-5.2, 2.6], 'K_p =', 'given', 16), mat([-4.6, 3.05], hfKp(i), 'given', 26),
    txt([-5.2, 1.0], 'K_v =', 'given', 16), mat([-4.6, 1.45], hfKv(i), 'given', 26),
    txt([-5.2, -0.6], 'v₁ =', 'accent', 16), mat([-4.6, -0.15], [[i.v[0]], [i.v[1]]], 'accent', 26),
    txt([-4.4, -2.0], 'α = v₁ᵀK_p v₁', 'given', 15), txt([-4.4, -2.6], 'β = v₁ᵀK_v v₁', 'given', 15), txt([-4.4, -3.25], 'λ² + βλ + α = 0', 'accent', 16)),
  widget: () => ({ k: 'point', start: [1, 1], snap: 0.1 }),
  truth: (i) => hfRoot(i),
  tolerance: 0.25,
  reveal: (i) => { const [x, y] = hfRoot(i); return [
    ...quadRoots(i.b2, i.m2).map((z): El2 => pt(clP(z), 'truth', undefined, 4)), txt(addP(clP(quadRoots(i.b2, i.m2)[0]!), [0.75, 0.3]), 'other v', 'truth', 12),
    truthPoint([x, y], 'λ'), truthPoint([x, -y]), truthText([-1.5, -2.8], 'left half-plane', 15)]; },
  hints: (i) => {
    const { al, be } = hfAB(i);
    return [
      [box([-4.4, -2.6], 3.8, 1.9)],
      [nudge([0.8, -1.4], [-1.0, -1.4], 'Re = −β/2 < 0')],
      [seg([-be / 2, -3.6], [-be / 2, 3.1], 'hint', 2, true), note([-0.6, 2.75], `K_p v₁ = ${n(i.m1)} v₁`, 14), note([-0.6, 2.25], `K_v v₁ = ${n(i.b1)} v₁`, 14)],
      [note([-0.6, -2.3], `Im² = ${n(al)} − ${n((be * be) / 4)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p[0] > 0.1, hint: () => [note([0.9, 2.0], 'β > 0: real part negative')] },
    { test: (p, i) => Math.hypot(p[0] - hfRoot(i)[0], p[1] + hfRoot(i)[1]) < 0.25, hint: () => [note([0.9, 2.0], 'the upper one, Im > 0')] },
    { test: (p, i) => { const { al, be } = hfAB(i); return Math.abs(al - be) > 0.6 && Math.abs(p[0] + al / 2) < 0.2; }, hint: () => [note([0.9, 2.0], 'Re = −β/2, not −α/2')] },
    { test: (p, i) => { const { al, be } = hfAB(i), y = al - (be * be) / 4; return Math.abs(y - Math.sqrt(y)) > 0.4 && Math.abs(p[1] - y) < 0.2; }, hint: () => [note([0.9, 2.0], 'Im is a square root')] },
  ],
});
push(eigPlace, gainPick, hfPlace);

// ═════════════ control.gain-choice ═════════════
const CK_KP = [1, 2.25, 4, 6.25, 9, 16];
const CK_P = mkPlot(0, 8, -1.1, 1.3);
const ckE = memo(({ kp }: { kp: number }) => so2(1, kp, 1, 0, 8.5));
const critKv = defineProbe<{ kp: number }, number>({
  id: 'control.gain-choice/critical-kv', concept: 'control.gain-choice', pattern: 'set-value', prompt: 'Set K_v so it just stops overshooting.', difficulty: 2,
  generate: (r) => ({ kp: r.pick(CK_KP) }),
  scene: ({ kp }) => scene2(CK_P.view, ...axesP(CK_P, 't', 'e', [-1, 1], intTicks(0, 8)),
    ...curveP(CK_P, (t) => ckE({ kp })(t)[0]!, 0, 8, 'given', 2.5, true), txt(CK_P.P(6.2, 0.75), 'K_v = 1 bounces', 'given', 15),
    txt([5, 3.6], `ë + K_v ė + ${n(kp)} e = 0`, 'given', 22)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, display: 'slider' }),
  truth: ({ kp }) => 2 * Math.sqrt(kp),
  reveal: ({ kp }) => [...curveP(CK_P, (t) => (1 + Math.sqrt(kp) * t) * Math.exp(-Math.sqrt(kp) * t), 0, 8, 'truth', 3), truthText(CK_P.P(6.2, -0.6), `K_v = ${n(2 * Math.sqrt(kp))}`, 18)],
  hints: ({ kp }) => [
    [box([5, 3.6], 6, 0.8)],
    [note(CK_P.P(4, -0.75), 'more K_v: less bounce', 15)],
    [note(CK_P.P(4, -0.95 + 0.0), `K_v between ${n(2 * Math.sqrt(kp) - 1)} and ${n(2 * Math.sqrt(kp) + 1)}`, 14)],
    [note([5, 2.8], 'ζ = K_v/(2√K_p) = 1', 16)],
  ],
  misconceptions: [
    { test: (p, { kp }) => Math.abs(p - Math.sqrt(kp)) < 0.3 && kp !== 4 * 0 + 0, hint: () => [note([5, 2.1], 'twice √K_p')] },
    { test: (p, { kp }) => p > 2 * Math.sqrt(kp) + 0.75, hint: () => [note([5, 2.1], 'too much: sluggish crawl')] },
  ],
});

/** K_v changed by factor f from the critical 2√K_p: ζ goes from 1 to f. */
interface HkI { kp: number; f: number }
const HK_P = mkPlot(0, 8, -0.6, 1.2);
const HK_WORD: Record<number, string> = { 0.5: 'Halve K_v', 0.25: 'Quarter K_v', 1.5: 'K_v × 1.5' };
const hkE = memo(({ kp, f }: HkI) => so2(2 * f * Math.sqrt(kp), kp, 1, 0, 8.5));
const hkF = (i: HkI) => (t: number) => hkE(i)(t)[0]!;
const hkCrit = (i: HkI) => (t: number) => { const w = Math.sqrt(i.kp); return (1 + w * t) * Math.exp(-w * t); };
/** First zero of e for ζ < 1 (e(0) = 1, ė(0) = 0). */
const hkZero = ({ kp, f }: HkI) => { const w = Math.sqrt(kp), wd = Math.sqrt(1 - f * f); return (PI - Math.atan(wd / f)) / (w * wd); };
/** Where the critical curve has fallen to ½. */
const hkHalf = (i: HkI) => 1.678 / Math.sqrt(i.kp);
const halveKv = defineProbe<HkI, number[]>({
  id: 'control.gain-choice/halve-kv', concept: 'control.gain-choice', pattern: 'sketch-curve', prompt: 'Halve K_v: sketch the new error.', difficulty: 2,
  promptFor: (i) => `${HK_WORD[i.f]}: sketch the new error.`,
  generate: (r) => ({ kp: r.pick([1, 2.25, 4]), f: r.pick([0.5, 0.5, 0.25, 1.5]) }),
  scene: (i) => { const w = Math.sqrt(i.kp); return scene2(HK_P.view, ...axesP(HK_P, 't', 'e', [-0.5, 0.5, 1], intTicks(0, 8)),
    ...curveP(HK_P, hkCrit(i), 0, 8, 'given', 2.5, true), txt(HK_P.P(1.3 / w + 0.8, 0.7), `K_v = ${n(2 * w)}`, 'given', 15),
    pt(HK_P.P(0, 1), 'accent', 'e(0)', 7), txt([5.4, 3.6], `K_p = ${n(i.kp)}: K_v ${n(2 * w)} → ${n(2 * w * i.f)}`, 'given', 20)); },
  widget: () => skW(HK_P),
  truth: (i) => skT(HK_P, hkF(i)),
  // under-damped: must dip by a good part of the overshoot and cross 0 near the right time;
  // over-damped: no dip, and slower than the dashed critical curve
  judge: (p, i) => {
    const rms = rmsA(p, skT(HK_P, hkF(i))), v = p.map((_, k) => skV(HK_P, p, k)), lo = Math.min(...v);
    if (i.f > 1) return { ok: rms <= 0.36 && lo > -0.03 && skAt(HK_P, p, hkHalf(i)) >= hkF(i)(hkHalf(i)) - 0.06, err: rms };
    const over = Math.exp((-PI * i.f) / Math.sqrt(1 - i.f * i.f)), tz = hkZero(i);
    let cross = -1;
    for (let k = 1; k < v.length && cross < 0; k++) if (v[k]! < 0 && v[k - 1]! >= 0) cross = (8 * (k - 1 + v[k - 1]! / (v[k - 1]! - v[k]!))) / 30;
    return { ok: rms <= 0.36 && lo <= -0.5 * over && Math.abs(cross - tz) <= 0.25 * tz, err: rms };
  },
  reveal: (i) => [...curveP(HK_P, hkF(i), 0, 8, 'truth', 3), truthText(HK_P.P(5.6, -0.45), i.f > 1 ? 'slower, no dip' : `ζ = ${n(i.f)}: dips`, 15)],
  hints: (i) => {
    const over = i.f < 1 ? Math.exp((-PI * i.f) / Math.sqrt(1 - i.f * i.f)) : 0, w = Math.sqrt(i.kp);
    return i.f < 1 ? [
      [ring(HK_P.P(0, 1), 0.4), note([5.4, 2.9], `ζ: 1 → ${n(i.f)}`, 16)],
      [nudge(HK_P.P(hkZero(i) * 0.75, 0.3), HK_P.P(hkZero(i) * 1.1, -0.12)), note([5.4, 2.3], 'dips below 0', 15)],
      [seg(HK_P.P(0, -over), HK_P.P(8, -over), 'hint', 1.5, true), note(HK_P.P(6.6, -over - 0.12), `dip ≈ ${Math.round(over * 100)}%`, 14)],
      [mark(HK_P.P(hkZero(i), 0), 'crosses 0')],
    ] : [
      [ring(HK_P.P(0, 1), 0.4), note([5.4, 2.9], 'ζ: 1 → 1.5', 16)],
      [nudge(HK_P.P(1.2 / w, 0.75), HK_P.P(2.6 / w, 0.7)), note([5.4, 2.3], 'more drag: slower', 15)],
      [seg(HK_P.P(0, 0), HK_P.P(8, 0), 'hint', 1.5, true), note(HK_P.P(6.6, 0.15), 'never below 0', 14)],
      [mark(HK_P.P(hkHalf(i), hkF(i)(hkHalf(i))))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.f < 1 && Math.min(...p.map((_, k) => skV(HK_P, p, k))) > -0.04, hint: () => [note([5.4, -2.4], 'ζ < 1 means overshoot')] },
    { test: (p, i) => i.f > 1 && Math.min(...p.map((_, k) => skV(HK_P, p, k))) < -0.05, hint: () => [note([5.4, -2.4], 'ζ > 1: no overshoot')] },
    { test: (p, i) => rmsA(p, skT(HK_P, hkCrit(i))) < 0.2, hint: () => [note([5.4, -2.4], 'K_v changed: ζ changed')] },
  ],
});

const GP: { kp: number; kv: number }[] = [{ kp: 4, kv: 4 }, { kp: 4, kv: 1 }, { kp: 1, kv: 0.5 }, { kp: 1, kv: 5 }, { kp: 9, kv: 6 }, { kp: 1, kv: 2 }, { kp: 9, kv: 1.5 }];
const GM_P = mkPlot(0, 6, -1, 1.2, 5);
const gmE = memo(({ kp, kv }: { kp: number; kv: number }) => so2(kv, kp, 1, 0, 6.5));
const gmF = (k: number) => (t: number) => gmE(GP[k]!)(t)[0]!;
/** Largest gap between two cards' curves on [0, 6]. */
const gmGap = (a: number, b: number) => Math.max(...Array.from({ length: 61 }, (_, j) => Math.abs(gmF(a)(j / 10) - gmF(b)(j / 10))));
const gmZ = (g: { kp: number; kv: number }) => g.kv / (2 * Math.sqrt(g.kp));
/** Reveal plot, in the scene right of the gains. */
const GM_R = mkPlot(0, 6, -1, 1.2, 4.4, 7, -0.4);
const matchPair = defineProbe<{ ids: number[]; answer: number }, number>({
  id: 'control.gain-choice/match-response', concept: 'control.gain-choice', pattern: 'pick-picture', prompt: 'Which step response has these gains?', difficulty: 3,
  // every pair of cards must look clearly different
  generate: (r) => { for (;;) { const ids = r.shuffle(GP.map((_, k) => k)).slice(0, 4), answer = r.int(0, 3); if (ids.every((a, x) => ids.every((b, y) => y <= x || gmGap(a, b) >= 0.25))) return { ids, answer }; } },
  scene: ({ ids, answer }) => { const g = GP[ids[answer]!]!; return scene2([-6.2, -3.4, 8.2, 3.4], txt([-3, 1.4], `K_p = ${n(g.kp)}`, 'accent', 30), txt([-3, -0.2], `K_v = ${n(g.kv)}`, 'accent', 30), txt([-3, -1.9], 'ë + K_v ė + K_p e = 0', 'given', 18)); },
  widget: ({ ids }) => ({ k: 'choice', options: ids.map((k) => plotCard(GM_P, 't', 'e', [{ f: gmF(k), role: 'accent' }])) }),
  truth: ({ answer }) => answer,
  reveal: ({ ids, answer }) => {
    const k = ids[answer]!, g = GP[k]!, w = Math.sqrt(g.kp), z = gmZ(g);
    const env = z < 1 ? (t: number) => Math.exp(-z * w * t) / Math.sqrt(1 - z * z) : z > 1 ? (t: number) => Math.exp(-(z - Math.sqrt(z * z - 1)) * w * t) : null;
    return [...axesP(GM_R, 't', 'e', [], [2, 4, 6]), ...curveP(GM_R, gmF(k), 0, 6, 'truth', 3),
      ...(env ? curveP(GM_R, env, 0, 6, 'truth', 1.5, true) : []),
      truthText(GM_R.P(4.2, 1.05), z < 1 ? `ζ = ${n(z, 2)}: bounces` : z > 1 ? `ζ = ${n(z, 2)}: crawls` : 'ζ = 1: critical', 15)];
  },
  hints: ({ ids, answer }) => { const g = GP[ids[answer]!]!, w = Math.sqrt(g.kp), z = gmZ(g); return [
    [box([-3, 0.6], 4.4, 3.2)],
    [note([-3, 2.75], 'ω sets speed if ζ ≤ 1', 15)],
    [note([-3, -2.6], 'ζ = K_v/(2√K_p)', 15)],
    [note([-3, -3.15], `ω = ${n(w)}, ζ = ${n(z)}`, 16)],
  ]; },
  misconceptions: [
    { test: (p, { ids, answer }) => (gmZ(GP[ids[answer]!]!) < 1) !== (gmZ(GP[ids[p]!]!) < 1), hint: () => [note([3, -2.9], 'check ζ: bounce or not')] },
    { test: (p, { ids, answer }) => gmZ(GP[ids[answer]!]!) > 1 || gmZ(GP[ids[p]!]!) > 1, hint: () => [note([3, -2.9], 'big ζ: slow crawl')] },
    { test: () => true, hint: () => [note([3, -2.9], 'check ω: fast or slow')] },
  ],
});
push(critKv, halveKv, matchPair);

// ═════════════ control.feedback-linearization ═════════════
interface PeI { th1: number; kp: number; kv: number }
const PE_P = mkPlot(0, 5, -20, 160, 6);
const peE = memo(({ kp, kv }: { kp: number; kv: number }) => so2(kv, kp, 1, 0, 5.5));
const pendStep = defineProbe<PeI, number[]>({
  id: 'control.feedback-linearization/pendulum-step', concept: 'control.feedback-linearization', pattern: 'sketch-curve', prompt: 'Sketch θ(t) after the step.', difficulty: 3,
  generate: (r) => { const [kp, kv] = r.pick([[4, 4], [4, 2], [9, 6], [9, 3]] as [number, number][]); return { th1: r.pick([60, 90, 120, 135]), kp, kv }; },
  scene: (i) => {
    const c: V2 = [13.6, 2.2], b = addP(c, mulP(u(-90 + i.th1), 1.8));
    return scene2([-1.7, -1.6, 16.2, 5.4], ...axesP(PE_P, 't', 'θ', [45, 90, 135], intTicks(0, 5), (v) => `${n(v)}°`),
      seg(PE_P.P(0, i.th1), PE_P.P(5, i.th1), 'accent', 2, true), txt(PE_P.P(4.4, i.th1 + 12), 'target', 'accent', 14),
      pt(PE_P.P(0, 0), 'accent', 'θ(0) = 0', 7),
      seg(c, addP(c, [0, -1.8]), 'fixed', 1.5, true), armE([c, b]), txt([13.6, -0.3], 'gravity on', 'given', 14),
      txt([13.6, 4.9], 'τ = ml²v + mgl sin θ', 'given', 16), txt([13.6, 4.2], `v = −${n(i.kv)}θ̇ − ${n(i.kp)}e`, 'given', 16));
  },
  widget: () => skW(PE_P),
  truth: (i) => skT(PE_P, (t) => i.th1 * (1 - peE(i)(t)[0]!)),
  // the designed response, including its overshoot when the design is under-damped
  judge: (p, i) => {
    const rms = rmsA(p, skT(PE_P, (t) => i.th1 * (1 - peE(i)(t)[0]!))), top = Math.max(...p.map((_, k) => skV(PE_P, p, k)));
    return { ok: rms <= 0.12 * 6 && (i.kv / (2 * Math.sqrt(i.kp)) >= 0.9 || top >= 1.06 * i.th1), err: rms };
  },
  reveal: (i) => [...curveP(PE_P, (t) => i.th1 * (1 - peE(i)(t)[0]!), 0, 5, 'truth', 3), truthText(PE_P.P(3.5, 20), 'gravity cancelled', 15)],
  hints: (i) => [
    [box([13.6, 4.9], 4.4, 0.6), note([13.6, 3.5], 'sin θ cancels', 14)],
    [note([13.6, -1.0], 'θ̈ = v: linear', 15)],
    [note(PE_P.P(2.5, 150), `ë + ${n(i.kv)}ė + ${n(i.kp)}e = 0`, 15)],
    [mark(PE_P.P(1, i.th1 * (1 - peE(i)(1)[0]!)), 't = 1')],
  ],
  misconceptions: [
    { test: (p, i) => skV(PE_P, p, 30) < i.th1 - 15, hint: () => [note(PE_P.P(2.5, 110), 'no sag: gravity is cancelled')] },
    { test: (p, i) => i.kv / (2 * Math.sqrt(i.kp)) < 0.9 && Math.max(...p.map((_, k) => skV(PE_P, p, k))) < 1.06 * i.th1, hint: () => [note(PE_P.P(2.5, 110), 'ζ < 1: it overshoots')] },
  ],
});

/** The torque the cancelling law spends: τ = ml² v + mgl sin θ with ml² = 1, v = θ̈. */
interface PtI { th1: number; kp: number; kv: number; mgl: number }
const ptTau = (i: PtI) => (t: number) => { const th1 = i.th1 * D, e = peE(i)(t), th = th1 * (1 - e[0]!), v = -th1 * (-i.kv * e[1]! - i.kp * e[0]!); return v + i.mgl * Math.sin(th); };
const ptP = memo((i: PtI) => { const hi = 1.2 * Math.max(i.kp * i.th1 * D, i.mgl + 1); return mkPlot(0, 5, -0.3 * hi, hi, 6); });
const PT_N = 41;
const pendTorque = defineProbe<PtI, number[]>({
  id: 'control.feedback-linearization/sketch-torque', concept: 'control.feedback-linearization', pattern: 'sketch-curve', prompt: 'Sketch the torque τ(t) the law spends.', difficulty: 3,
  // the kick must stand clearly above the holding torque
  generate: (r) => { for (;;) { const [kp, kv] = r.pick([[4, 4], [4, 2], [9, 6], [9, 3]] as [number, number][]), i = { th1: r.pick([60, 90, 135]), kp, kv, mgl: r.pick([3, 5, 10]) }; if (kp * i.th1 * D >= 1.6 * i.mgl * Math.sin(i.th1 * D)) return i; } },
  scene: (i) => {
    const P = ptP(i), c: V2 = [13.6, 2.2], b = addP(c, mulP(u(-90 + i.th1), 1.8)), st = P.hi > 18 ? 10 : P.hi > 9 ? 5 : 2;
    return scene2([-1.7, P.view[1], 16.4, Math.max(P.view[3], 5.4)], ...axesP(P, 't', 'τ', intTicks(P.lo, P.hi, st), intTicks(0, 5)),
      seg(c, addP(c, [0, -1.8]), 'fixed', 1.5, true), armE([c, addP(c, [0, -1.8])], 'given', { opacity: 0.35 }), armE([c, b]), txt([13.6, -0.3], `0° → ${i.th1}°`, 'given', 15),
      txt([13.6, 4.9], 'τ = ml²v + mgl sin θ', 'given', 16), txt([13.6, 4.2], `v = −${n(i.kv)}θ̇ − ${n(i.kp)}e`, 'given', 16),
      txt([13.6, -1.0], `ml² = 1, mgl = ${i.mgl}`, 'accent', 15));
  },
  widget: (i) => skW(ptP(i), 0, 5, PT_N),
  truth: (i) => skT(ptP(i), ptTau(i), 0, 5, PT_N),
  // a kick of K_p θ₁ at t = 0, then it settles on the torque that holds the arm against gravity
  judge: (p, i) => {
    const P = ptP(i), kick = i.kp * i.th1 * D, hold = i.mgl * Math.sin(i.th1 * D), rms = rmsA(p, skT(P, ptTau(i), 0, 5, PT_N));
    const tail = p.slice(32).map((_, k) => skV(P, p, k + 32)), mt = tail.reduce((a, b) => a + b, 0) / tail.length;
    return { ok: Math.abs(skV(P, p, 0) - kick) <= 0.25 * kick && Math.abs(mt - hold) <= 0.15 * hold + 0.3 && rms <= 0.1 * 6, err: rms };
  },
  reveal: (i) => { const P = ptP(i); return [...curveP(P, ptTau(i), 0, 5, 'truth', 3, false, 200), truthText(P.P(3.2, 0.82 * P.hi), 'kick, then hold', 15)]; },
  hints: (i) => {
    const P = ptP(i), kick = i.kp * i.th1 * D, hold = i.mgl * Math.sin(i.th1 * D);
    return [
      [box([13.6, 4.2], 4.0, 0.6), note([13.6, 3.55], `e(0) = −${n(i.th1 * D, 2)} rad`, 14)],
      [nudge(P.P(0.25, 0.3 * kick), P.P(0.25, 0.85 * kick), 'K_p e(0) kick')],
      [seg(P.P(0, hold), P.P(5, hold), 'hint', 1.5, true), note(P.P(3.6, hold + 0.09 * P.hi), 'holding torque', 14)],
      [mark(P.P(1, ptTau(i)(1)))],
    ];
  },
  misconceptions: [
    { test: (p, i) => skV(ptP(i), p, 0) < 0.6 * i.kp * i.th1 * D, hint: () => [note([13.6, -1.8], 'big error: big first push')] },
    { test: (p, i) => Math.abs(skV(ptP(i), p, PT_N - 1)) < 0.4 * i.mgl * Math.sin(i.th1 * D), hint: () => [note([13.6, -1.8], 'gravity still needs holding')] },
  ],
});

interface PsI { kinds: string[]; answer: number }
const PS_P = mkPlot(0, 5, -2.2, 1.7, 5);
const psStarts = [0, 50, 100];
const psPD = memo(({ s }: { s: number }) => sim((_t, [th, om]) => [om!, -9.81 * Math.sin(th!) - 4 * om! - 4 * (th! - (s + 40) * D)], [s * D, 0], 5.5));
const psFs = (k: string): ((t: number) => number)[] => k === 'right' ? psStarts.map(() => (t: number) => 1 - peE({ kp: 4, kv: 4 })(t)[0]!)
  : k === 'pd' ? psStarts.map((s) => (t: number) => (psPD({ s })(t)[0]! / D - s) / 40)
  : k === 'bouncy' ? psStarts.map(() => (t: number) => 1 - peE({ kp: 4, kv: 1 })(t)[0]!)
  : psStarts.map((_, j) => (t: number) => (0.55 + 0.15 * j) * (1 - peE({ kp: 4, kv: 4 })(t)[0]!));
const pendSame = defineProbe<PsI, number>({
  id: 'control.feedback-linearization/pick-same-response', concept: 'control.feedback-linearization', pattern: 'pick-picture', prompt: 'Cancelled pendulum: which plot of three steps?', difficulty: 3,
  generate: (r) => { const s = shuffled(r, 'right', ['pd', 'bouncy', 'sag']); return { kinds: s.options, answer: s.answer }; },
  scene: () => {
    const c: V2 = [-4.4, 0.6];
    return scene2([-7, -3, 9, 3.6], ...psStarts.map((s, j) => armE([c, addP(c, mulP(u(-90 + s), 1.6))], 'given', { opacity: 0.4 + 0.3 * j })),
      txt([-4.4, -1.6], 'steps of +40°', 'given', 15), txt([-4.4, -2.3], 'from 0°, 50°, 100°', 'given', 14),
      txt([4.2, 2.6], 'v = −4θ̇ − 4e', 'given', 18), txt([4.2, 1.8], 'cancel sin θ', 'accent', 16),
      seg([1.6, -2.2], [6.8, -2.2], 'fixed', 1.5), poly(Array.from({ length: 41 }, (_, k): V2 => clP([1.6 + k / 8, -2.2 + (1 - peE({ kp: 4, kv: 4 })(k / 8)[0]!) * 2.2])), 'given', 2.5, true),
      txt([7.4, -1.6], 'design', 'given', 13));
  },
  widget: ({ kinds }) => ({ k: 'choice', options: kinds.map((k) => plotCard(PS_P, 't', 'Δθ/40°', psFs(k).map((f, j) => ({ f, role: (['given', 'accent', 'fixed'] as Role[])[j]! })))) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([4.2, 0.9], 'all match design', 16)],
  hints: () => [
    [box([4.2, 1.8], 3.4, 0.6)],
    [note([4.2, 0.9], 'posture drops out', 15)],
    [note([4.2, 0.2], 'three curves coincide', 15)],
    [note([4.2, -0.5], 'match the design', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => kinds[p] === 'pd' || kinds[p] === 'sag', hint: () => [note([4.2, 0.2], 'cancelled: posture can’t matter')] },
    { test: (p, { kinds }) => kinds[p] === 'bouncy', hint: () => [note([4.2, 0.2], 'compare with the design')] },
  ],
});
push(pendStep, pendSame, pendTorque);

// ═════════════ control.pd-control ═════════════
interface PrI { kind: 'ramp' | 'speed'; r: number; kp: number }
const PR_P = mkPlot(0, 6, -0.8, 0.4);
const prE = memo(({ kind, r, kp }: PrI) => { const kv = 2 * Math.sqrt(kp); return kind === 'ramp' ? so2(kv, kp, 0, -r, 6.5) : so2(kv, kp, 0, 0, 6.5, () => -r); });
const pdRamp = defineProbe<PrI, number[]>({
  id: 'control.pd-control/sketch-chase-error', concept: 'control.pd-control', pattern: 'sketch-curve', prompt: 'Sketch the error e = θ − θ_d.', difficulty: 3,
  generate: (r) => { const kind = r.pick(['ramp', 'speed'] as const); return { kind, r: kind === 'ramp' ? r.pick([1, 1.5, 2]) : r.pick([1, 2]), kp: r.pick([4, 9]) }; },
  scene: (i) => scene2(PR_P.view, ...axesP(PR_P, 't', 'e', [-0.6, -0.4, -0.2, 0.2], intTicks(0, 6)),
    pt(PR_P.P(0, 0), 'accent', 'e(0) = 0', 7),
    txt([5.5, 3.1], i.kind === 'ramp' ? `θ_d = ${n(i.r)}t` : `θ_d = ${n(i.r / 2)}t²`, 'accent', 22),
    txt([5.5, 2.45], `τ = −${n(2 * Math.sqrt(i.kp))}ė − ${n(i.kp)}e, M = 1`, 'given', 16), txt([5.5, 1.85], 'starts at rest', 'given', 14)),
  widget: () => skW(PR_P),
  truth: (i) => skT(PR_P, (t) => prE(i)(t)[0]!),
  reveal: (i) => [...curveP(PR_P, (t) => prE(i)(t)[0]!, 0, 6, 'truth', 3), truthText([5.5, -3.6], i.kind === 'ramp' ? 'lags, catches up' : 'steady lag', 15)],
  hints: (i) => [
    [ring(PR_P.P(0, 0), 0.4), note([2.2, 1.2], 'θ_d runs off', 14)],
    [nudge(PR_P.P(0.1, 0), PR_P.P(0.5, -0.25), 'falls behind')],
    [note([5.5, -3.6], i.kind === 'ramp' ? 'ë = −K_v ė − K_p e' : 'ë = −θ̈_d − K_v ė − K_p e', 14)],
    [i.kind === 'ramp' ? mark(PR_P.P(5, 0), 'back to 0') : mark(PR_P.P(5, -i.r / i.kp), `−${n(i.r)}/${n(i.kp)}`)],
  ],
  misconceptions: [
    { test: (p) => Math.max(...p) > PR_P.Y(0.12), hint: () => [note([5.5, 1.2], 'the arm lags behind')] },
    { test: (p, i) => i.kind === 'speed' && Math.abs(skV(PR_P, p, 30)) < 0.04, hint: () => [note([5.5, 1.2], 'speeding target: lag stays')] },
  ],
});

interface SpI { e: number; kp: number; q: number }
const springTau = defineProbe<SpI, number>({
  id: 'control.pd-control/spring-torque', concept: 'control.pd-control', pattern: 'set-value', prompt: 'Set the virtual spring torque.', difficulty: 2,
  generate: (r) => ({ e: r.sign() * r.pick([0.5, 1]), kp: r.pick([2, 3, 4]), q: r.pick([75, 90, 105]) }),
  scene: ({ e, kp, q }) => {
    const c: V2 = [0, 1.4], th = q + e / D, tip = addP(c, mulP(u(th), 3)), tg = addP(c, mulP(u(q), 3));
    return scene2([-7, -2.2, 7, 5.2], { k: 'numberline', from: -6, to: 6, step: 1, role: 'fixed' }, txt([6.6, 0.45], 'τ', 'fixed', 16),
      txt([-5, -1.5], '↻ clockwise', 'fixed', 13), txt([5, -1.5], '↺ counter-cw', 'fixed', 13),
      seg(c, tg, 'accent', 2, true), txt(addP(c, mulP(u(q), 3.45)), 'θ_d', 'accent', 15), armE([c, tip]), txt(addP(c, mulP(u(th), 3.45)), 'θ', 'given', 15),
      arcE(c, 1.4, Math.min(q, th), Math.max(q, th), 'given', `e = ${n(e)}`),
      txt([-4.6, 4.5], `K_p = ${n(kp)}`, 'given', 20), txt([-4.6, 3.8], 'τ = −K_p e', 'given', 16));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ e, kp }) => -kp * e,
  reveal: ({ e, kp, q }) => [truthPoint([-kp * e, 0], n(-kp * e)), ...torqueCurl([0, 1.4], -kp * e, 'truth', 0.7)],
  hints: ({ e, q }) => {
    const c: V2 = [0, 1.4];
    return [
      [ring(c, 0.5), note([4.4, 4.5], 'spring to θ_d', 14)],
      [...curl(c, 0.9, q + e / D, q + e / D - Math.sign(e) * 25, 'hint', 'pulls back')],
      [note([4.4, 3.8], e > 0 ? 'θ ahead: τ < 0' : 'θ behind: τ > 0', 14)],
      [note([4.4, 3.1], `|τ| = K_p × ${n(Math.abs(e))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { e, kp }) => Math.abs(p - kp * e) < 0.25, hint: () => [note([0, -1.5], 'it pulls back, not on')] },
    { test: (p, { e }) => Math.abs(p + e) < 0.25, hint: () => [note([0, -1.5], 'multiply by K_p')] },
  ],
});
push(pdRamp, springTau);

// ═════════════ control.integral-action ═════════════
interface IaI { d: number; ki: number }
const IA_P = mkPlot(0, 10, -0.7, 0.35);
const iaE = memo(({ d, ki }: IaI) => sim((_t, [e, v, z]) => [v!, -4 * v! - 4 * e! - ki * z! - d, e!], [-d / 4, 0, 0], 8.2));
const iaF = (i: IaI) => (t: number) => (t < 2 ? -i.d / 4 : iaE(i)(t - 2)[0]!);
const sagFix = defineProbe<IaI, number[]>({
  id: 'control.integral-action/sketch-sag-removal', concept: 'control.integral-action', pattern: 'sketch-curve', prompt: 'Integral on at t = 2: sketch e.', difficulty: 3,
  generate: (r) => ({ d: r.pick([1, 1.5, 2]), ki: r.pick([2, 4]) }),
  scene: (i) => scene2(IA_P.view, ...axesP(IA_P, 't', 'e', [-0.5, -0.25, 0.25], intTicks(0, 10)),
    ...curveP(IA_P, () => -i.d / 4, 0, 2, 'given', 3), seg(IA_P.P(2, -0.65), IA_P.P(2, 0.3), 'accent', 1.5, true), txt(addP(IA_P.P(2, 0.3), [0.9, 0.05]), 'K_i on', 'accent', 15),
    txt([6, 2.4], `PD sags: load ${n(i.d)}`, 'given', 15), txt([6, 1.8], `K_p = 4, K_v = 4, K_i = ${n(i.ki)}`, 'given', 15)),
  widget: () => skW(IA_P, 2, 10, 25),
  truth: (i) => skT(IA_P, iaF(i), 2, 10, 25),
  reveal: (i) => [...curveP(IA_P, iaF(i), 2, 10, 'truth', 3), truthText([7, -3.0], 'offset gone', 15)],
  hints: (i) => [
    [ring(IA_P.P(2, -i.d / 4), 0.4), note(IA_P.P(3.4, -i.d / 4 - 0.12), 'steady sag', 14)],
    [nudge(IA_P.P(2.3, -i.d / 4 - 0.03), IA_P.P(2.9, -i.d / 8 - 0.03)), note(IA_P.P(5.6, -i.d / 4 - 0.08), '∫e keeps pushing', 14)],
    [seg(IA_P.P(2, 0), IA_P.P(10, 0), 'hint', 3, true), note(IA_P.P(8, 0.12), 'ends at 0', 14)],
    [mark(IA_P.P(4, iaF(i)(4)), 't = 4')],
  ],
  misconceptions: [
    { test: (p) => Math.abs(skV(IA_P, p, 24)) > 0.07, hint: () => [note([6, -3.0], 'any offset keeps ∫e growing')] },
  ],
});

/** Step of A with |τ| ≤ 1 (lim) or no limit; e = θ − θ_d, z = ∫e, τ = −3e − 3θ̇ − 1.5z. */
interface WuI { A: number }
const WU_P = mkPlot(0, 9, -3.8, 2.2);
const wuS = memo(({ A, lim }: WuI & { lim: boolean }) => sim((_t, [th, om, z]) => { const e = th! - A, u0 = -3 * e - 3 * om! - 1.5 * z!; return [om!, lim ? clamp(u0, -1, 1) : u0, e]; }, [0, 0, 0], 9.5, 900));
const wuE = (i: WuI, lim = true) => (t: number) => wuS({ ...i, lim })(t)[0]! - i.A;
const wuZ = (i: WuI, lim = true) => (t: number) => wuS({ ...i, lim })(t)[2]!;
/** End of the first stretch at the torque limit. */
const wuSat = memo(({ A }: WuI) => { for (let t = 0.05; t < 9; t += 0.01) { const [th, om, z] = wuS({ A, lim: true })(t); if (Math.abs(-3 * (th! - A) - 3 * om! - 1.5 * z!) < 1) return cl(t); } return 9; });
/** First time e reaches 0 (z turns). */
const wuTurn = memo(({ A }: WuI) => { for (let t = 0; t < 9; t += 0.01) if (wuE({ A })(t) >= 0) return cl(t); return 9; });
const windup = defineProbe<WuI, number[]>({
  id: 'control.integral-action/sketch-windup', concept: 'control.integral-action', pattern: 'sketch-curve', prompt: 'Sketch the integrator state z = ∫e.', difficulty: 3,
  generate: (r) => ({ A: r.pick([1.6, 2, 2.4]) }),
  // e is shown only while the torque sits at its limit; what z does after that is the prediction
  scene: (i) => { const ts = wuSat(i); return scene2(WU_P.view, ...axesP(WU_P, 't', 'e, z', [-3, -2, -1, 1, 2], intTicks(0, 9)),
    poly([WU_P.P(0, -3.8), WU_P.P(ts, -3.8), WU_P.P(ts, 2.2), WU_P.P(0, 2.2)], 'fixed', 1, false, true, true), txt(WU_P.P(ts / 2, 1.75), '|τ| = 1', 'given', 14),
    ...curveP(WU_P, wuE(i), 0, ts, 'accent', 2.5), txt(addP(WU_P.P(0, -i.A), [1.4, -0.35]), 'e = θ − θ_d', 'accent', 15),
    txt([7.6, -1.6], `step of ${n(i.A)}, |τ| ≤ 1`, 'given', 16), txt([7.6, -2.2], 'τ = −3e − 3θ̇ − 1.5z', 'given', 15), txt([7.6, -2.8], 'z = ∫e from 0', 'given', 15)); },
  widget: () => skW(WU_P),
  truth: (i) => skT(WU_P, wuZ(i)),
  // the wound-up depth of z must be there: rejects the curve of a loop without a torque limit
  judge: (p, i) => {
    const rms = rmsA(p, skT(WU_P, wuZ(i))), lo = Math.min(...p.map((_, k) => skV(WU_P, p, k))), tlo = wuZ(i)(wuTurn(i));
    return { ok: rms <= 0.09 * 6 && Math.abs(lo - tlo) <= 0.2 * Math.abs(tlo), err: rms };
  },
  reveal: (i) => [...curveP(WU_P, wuE(i), wuSat(i), 9, 'accent', 1.5, true), ...curveP(WU_P, wuZ(i, false), 0, 9, 'fixed', 2, true),
    txt(WU_P.P(wuTurn(i), wuZ(i, false)(wuTurn(i)) + 0.45), 'no limit', 'fixed', 13),
    ...curveP(WU_P, wuZ(i), 0, 9, 'truth', 3), truthText(WU_P.P(wuTurn(i) + 1.6, wuZ(i)(wuTurn(i)) - 0.15), 'wound up', 15)],
  hints: (i) => {
    const ts = wuSat(i), tz = wuTurn(i);
    return [
      [ring(WU_P.P(0, 0), 0.4), note(WU_P.P(1.4, 0.5), 'starts at 0', 14)],
      [nudge(WU_P.P(0.3, -0.2), WU_P.P(1.2, -1.2)), note(WU_P.P(3.8, -1.0), 'e < 0: z falls', 14)],
      [seg(WU_P.P(tz, -3.7), WU_P.P(tz, 2.1), 'hint', 2, true), note(WU_P.P(tz + 1.4, 1.75), 'z turns: e = 0', 14), note(WU_P.P(ts / 2, -3.4), 'slow: area piles', 14)],
      [mark(WU_P.P(ts, wuZ(i)(ts))), mark(WU_P.P(tz, wuZ(i)(tz)))],
    ];
  },
  misconceptions: [
    { test: (p, i) => rmsA(p, skT(WU_P, wuE(i))) < 0.8, hint: () => [note([7.6, -3.6], 'z adds up e')] },
    { test: (p, i) => Math.min(...p.map((_, k) => skV(WU_P, p, k))) > 0.75 * wuZ(i)(wuTurn(i)), hint: () => [note([7.6, -3.6], 'stuck torque: area piles up')] },
  ],
});
type KiKind = 'smooth' | 'ring' | 'grow' | 'flat';
interface PkI { d: number; ki: number; kinds: KiKind[]; answer: number }
const KI_OF: Record<Exclude<KiKind, 'flat'>, number[]> = { smooth: [2, 2.5], ring: [8, 10, 12], grow: [20, 24, 30] };
const KI_REP: Record<KiKind, number> = { smooth: 2, ring: 10, grow: 24, flat: 0 };
/** e(t) after integral action switches on at t = 0, from the PD sag −d/4 (K_p = K_v = 4). */
const pkE = memo(({ d, ki }: { d: number; ki: number }) => sim((_t, [e, v, z]) => [v!, -4 * v! - 4 * e! - ki * z! - d, e!], [-d / 4, 0, 0], 8.2, 500));
const pkF = (d: number, ki: number) => (t: number) => (ki === 0 ? -d / 4 : pkE({ d, ki })(t)[0]!);
const pkPlot = memo(({ d }: { d: number }) => mkPlot(0, 10, -2.4 * (d / 4), 2.4 * (d / 4)));
const PK_C = mkPlot(0, 8, -2.4, 2.4, 5);
const pkKi = (i: PkI, k: KiKind) => (k === i.kinds[i.answer] ? i.ki : KI_REP[k]);
const pickKi = defineProbe<PkI, number>({
  id: 'control.integral-action/pick-ki', concept: 'control.integral-action', pattern: 'pick-picture', prompt: 'Integral switched on: which error curve follows?', difficulty: 3,
  generate: (r) => {
    const right = r.pick(['smooth', 'ring', 'grow'] as const), s = shuffled<KiKind>(r, right, (['smooth', 'ring', 'grow', 'flat'] as KiKind[]).filter((k) => k !== right));
    return { d: r.pick([1, 1.5, 2]), ki: r.pick(KI_OF[right]), kinds: s.options, answer: s.answer };
  },
  scene: (i) => { const P = pkPlot(i), sag = i.d / 4; return scene2([P.view[0], P.view[1], P.view[2], P.view[3] + 0.6], ...axesP(P, 't', 'e', [-2 * sag, -sag, sag, 2 * sag], intTicks(0, 10)),
    ...curveP(P, () => -sag, 0, 2, 'given', 3), arr(P.P(2, sag * 0.9), P.P(2, 0.1 * sag), 'accent', '+ K_i ∫e'),
    txt([6, P.view[3] + 0.15], `PD sags: load ${n(i.d)}`, 'given', 15), txt([6, P.view[3] - 0.5], `K_p = 4, K_v = 4, K_i = ${n(i.ki)}`, 'accent', 16)); },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => plotCard(PK_C, 't', 'e', [{ f: () => -1, role: 'fixed', dash: true }, { f: (t) => pkF(i.d, pkKi(i, k))(t) / (i.d / 4), role: 'accent' }])) }),
  truth: (i) => i.answer,
  reveal: (i) => { const P = pkPlot(i), k = i.kinds[i.answer]!; return [...curveP(P, (t) => pkF(i.d, i.ki)(t - 2), 2, 10, 'truth', 3),
    truthText(P.P(6, -2.05 * (i.d / 4)), k === 'grow' ? 'K_i > 16: grows' : k === 'ring' ? 'rings, then settles' : 'settles gently', 15)]; },
  hints: (i) => { const P = pkPlot(i); return [
    [box([6, P.view[3] - 0.5], 5.6, 0.65)],
    [note(P.P(6, 1.6 * (i.d / 4)), 'more K_i: harder push', 14)],
    [note(P.P(6, 1.1 * (i.d / 4)), 'too hard: overshoots', 14)],
    [note(P.P(6, -1.5 * (i.d / 4)), 'K_p K_v = 16: limit', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'flat', hint: () => [note([6, -3.6], 'the integral keeps adding')] },
    { test: (p, i) => i.kinds[i.answer] === 'grow' && i.kinds[p] !== 'grow', hint: () => [note([6, -3.6], 'K_i above K_p K_v: unstable')] },
    { test: (p, i) => i.kinds[i.answer] !== 'grow' && i.kinds[p] === 'grow', hint: () => [note([6, -3.6], 'K_i below K_p K_v: settles')] },
    { test: (p, i) => i.kinds[i.answer] === 'ring' && i.kinds[p] === 'smooth', hint: () => [note([6, -3.6], 'that much K_i overshoots')] },
  ],
});
push(sagFix, windup, pickKi);

// ═════════════ control.pd-setpoint ═════════════
interface VsI { kp: number; kv: number }
const VS_TOP = mkPlot(0, 6, -1.1, 1.1, 2.4, 10, 6.1), VS_P = mkPlot(0, 6, 0, 2.4, 3.6);
const vsS = memo(({ kp, kv }: VsI) => sim((_t, [e, v]) => [v!, -kv * v! - kp * e!], [Math.sqrt(4 / kp), 0], 6.5));
const vsV = (i: VsI) => (t: number) => { const [e, v] = vsS(i)(t); return 0.5 * v! * v! + 0.5 * i.kp * e! * e!; };
const vSketch = defineProbe<VsI, number[]>({
  id: 'control.pd-setpoint/sketch-energy', concept: 'control.pd-setpoint', pattern: 'sketch-curve', prompt: 'Sketch V(t) along the motion.', difficulty: 3,
  generate: (r) => ({ kp: r.pick([4, 9]), kv: r.pick([0.8, 1.2]) }),
  scene: (i) => scene2([-1.7, -0.9, 11, 9.1], ...axesP(VS_TOP, 't', 'e', [], intTicks(0, 6)), ...curveP(VS_TOP, (t) => vsS(i)(t)[0]!, 0, 6, 'accent', 2.5),
    ...axesP(VS_P, 't', 'V', [1, 2], intTicks(0, 6)), pt(VS_P.P(0, 2), 'given', 'V(0)', 7),
    txt([7.2, 8.75], 'V = ½θ̇² + ½K_p e²', 'given', 16), txt(VS_P.P(4.2, 2.3), `V̇ = −${n(i.kv)}θ̇²`, 'given', 16)),
  widget: () => skW(VS_P),
  truth: (i) => skT(VS_P, vsV(i)),
  reveal: (i) => [...curveP(VS_P, vsV(i), 0, 6, 'truth', 3)],
  hints: (i) => {
    const stops = [1, 2, 3, 4].map((k) => (k * PI) / Math.sqrt(i.kp - (i.kv * i.kv) / 4)).filter((t) => t < 6);
    return [
      [ring(VS_P.P(0, 2), 0.4), box(VS_P.P(4.2, 2.3), 3.4, 0.6)],
      [nudge(VS_P.P(0.3, 2), VS_P.P(1.2, 1.4), 'never rises')],
      [...stops.map((t) => seg(VS_TOP.P(t, -1.05), VS_P.P(t, 0), 'hint', 1.5, true)), note(VS_P.P(4.2, 1.75), 'flat where θ̇ = 0', 14)],
      [mark(VS_P.P(stops[0]!, vsV(i)(stops[0]!)), 'first stop')],
    ];
  },
  misconceptions: [
    { test: (p) => p.some((y, k) => k > 0 && y > p[k - 1]! + 0.25), hint: () => [note(VS_P.P(4.2, 1.2), 'V̇ ≤ 0: never up')] },
  ],
});

const IS_KINDS = ['origin', 'axis', 'circle', 'vaxis'];
const isCard = (k: string): Scene2 => scene2([-2.6, -2.2, 2.6, 2.2], seg([-2.4, 0], [2.4, 0], 'fixed', 1.5), seg([0, -2], [0, 2], 'fixed', 1.5),
  txt([2.3, -0.35], 'e', 'fixed', 14), txt([0.35, 2.0], 'θ̇', 'fixed', 14),
  k === 'origin' ? pt([0, 0], 'accent', undefined, 9) : k === 'axis' ? seg([-2.2, 0], [2.2, 0], 'accent', 6) : k === 'circle' ? circ([0, 0], 1.2, 'accent') : seg([0, -1.8], [0, 1.8], 'accent', 6));
const invSet = defineProbe<{ kp: number; kv: number; order: number[]; answer: number }, number>({
  id: 'control.pd-setpoint/invariant-set', concept: 'control.pd-setpoint', pattern: 'pick-picture', prompt: 'Largest invariant set inside V̇ = 0?', difficulty: 3,
  generate: (r) => { const order = r.shuffle([0, 1, 2, 3]); return { kp: r.pick([1, 2]), kv: r.pick([0.5, 1]), order, answer: order.indexOf(0) }; },
  scene: ({ kp, kv }) => scene2([-4.6, -3, 4.6, 3], { k: 'field', f: ([e, v]) => [v, -kv * v - kp * e], step: 0.6, scale: 0.25, role: 'fixed', region: [-4, -2.6, 4, 2.6] },
    seg([-4.4, 0], [4.4, 0], 'accent', 4), txt([3.6, 0.4], 'V̇ = 0', 'accent', 16), txt([4.3, -0.4], 'e', 'fixed', 15), txt([0.35, 2.8], 'θ̇', 'fixed', 15),
    txt([-2.8, 2.6], `ë = −${n(kv)}θ̇ − ${n(kp)}e`, 'given', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => isCard(IS_KINDS[k]!)) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthPoint([0, 0], 'target')],
  hints: ({ kp }) => [
    [box([0, 0], 8.8, 0.5)],
    [nudge([2, 0], [2, -0.9], 'flow leaves here')],
    [note([2.4, -1.6], `θ̇ = 0 but ë = −${n(kp)}e`, 14)],
    [note([2.4, -2.2], 'stays only if e = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([-2.4, -2.2], 'off e = 0 it moves')] },
  ],
});

interface TjI { q0: [number, number]; qd: [number, number] }
const TJ_P = mkPlot(0, 4, -40, 140, 6);
const tjS = memo(({ q0, qd }: TjI) => sim((_t, [a, b, va, vb]) => {
  const tau = [-12 * (a! - qd[0] * D) - 6 * va!, -6 * (b! - qd[1] * D) - 3 * vb!];
  return [va!, vb!, ...twoLinkAccel(TL, [a!, b!], [va!, vb!], tau)];
}, [q0[0] * D, q0[1] * D, 0, 0], 4.5, 450));
const twoJoints = defineProbe<TjI, number[]>({
  id: 'control.pd-setpoint/two-joints-settle', concept: 'control.pd-setpoint', pattern: 'sketch-curve', prompt: 'θ₂ is drawn; sketch θ₁(t).', difficulty: 3,
  generate: (r) => ({ q0: [r.pick([0, 10, 20]), r.pick([100, 120])], qd: [r.pick([90, 110, 120]), r.pick([0, 20, -20])] }),
  scene: (i) => {
    const pA = fk([1.3, 1.3], i.q0, [13.5, 0.5]).pts, pB = fk([1.3, 1.3], i.qd, [13.5, 0.5]).pts;
    return scene2([-1.7, -3.6, 16.5, 7.2], ...axesP(TJ_P, 't', 'θ', [-30, 30, 60, 90, 120], intTicks(0, 4), (v) => `${n(v)}°`),
      ...curveP(TJ_P, (t) => tjS(i)(t)[1]! / D, 0, 4, 'given', 2.5), txt(TJ_P.P(3.6, i.qd[1] + 12), 'θ₂', 'given', 15),
      seg(TJ_P.P(0, i.qd[0]), TJ_P.P(4, i.qd[0]), 'accent', 1.5, true), txt(TJ_P.P(3.6, i.qd[0] + 10), 'θ₁ target', 'accent', 14),
      pt(TJ_P.P(0, i.q0[0]), 'accent', 'θ₁(0)', 7),
      armE(pA, 'given', { opacity: 0.45 }), armE(pB, 'accent', { opacity: 0.6, dash: true }), txt([13.6, -0.5], 'start → target', 'given', 14),
      txt([13.6, 6.4], 'PD, no gravity', 'given', 15), txt([13.6, 5.7], 'K_p = 12, K_v = 6', 'given', 14));
  },
  widget: () => skW(TJ_P),
  truth: (i) => skT(TJ_P, (t) => tjS(i)(t)[0]! / D),
  reveal: (i) => [...curveP(TJ_P, (t) => tjS(i)(t)[0]! / D, 0, 4, 'truth', 3)],
  hints: (i) => [
    [ring(TJ_P.P(0, i.q0[0]), 0.4), note(TJ_P.P(1, i.q0[0] - 15), 'start here', 14)],
    [nudge(TJ_P.P(0.2, i.q0[0]), TJ_P.P(0.8, (i.q0[0] + i.qd[0]) / 2), 'heads to target')],
    [note(TJ_P.P(2.5, i.qd[0] + 28), 'stops right there', 14)],
    [mark(TJ_P.P(1, tjS(i)(1)[0]! / D), 't = 1')],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(TJ_P, p, 30) - i.qd[0]) > 15, hint: () => [note([5, 6.2], 'PD ends exactly on target')] },
  ],
});
push(vSketch, invSet, twoJoints);

// ═════════════ control.augmented-pd ═════════════
const COR_OPTS = ['C(θ, θ̇)θ̇_d', 'C(θ, θ̇)θ̇', 'C(θ_d, θ̇_d)θ̇', '−C(θ, θ̇)ė'];
// reverse variant: the box is filled, pick the error equation it leaves
const COR_BOX = ['C θ̇_d', 'C θ̇', '0'];
const COR_EQ = ['M ë + C ė + K_v ė + K_p e = 0', 'M ë + K_v ė + K_p e = 0', 'M ë + C ė + K_v ė + K_p e = −C θ̇_d', 'M ë + C ė + K_v ė + K_p e = C θ̇_d'];
interface CorI { rev: boolean; box: number; order: number[]; answer: number }
const corPick = defineProbe<CorI, number>({
  id: 'control.augmented-pd/coriolis-term', concept: 'control.augmented-pd', pattern: 'pick-picture', prompt: 'Which Coriolis term goes in the box?', difficulty: 3,
  promptFor: (i) => (i.rev ? 'Which error equation does this law leave?' : 'Which Coriolis term goes in the box?'),
  generate: (r) => { const rev = r() < 0.5, box = rev ? r.int(0, 2) : 0, order = r.shuffle([0, 1, 2, 3]); return { rev, box, order, answer: order.indexOf(box) }; },
  scene: (i) => scene2([-6, -3, 6, 3],
    txt([0, 2.3], 'arm:  M θ̈ + C θ̇ + N = τ', 'given', 20),
    txt([-2.75, 0.9], 'τ = M θ̈_d +', 'given', 20), poly([[-1.75, 0.5], [-0.45, 0.5], [-0.45, 1.3], [-1.75, 1.3]], 'accent', 2.5, false, true),
    txt([-1.1, 0.9], i.rev ? COR_BOX[i.box]! : '?', 'accent', i.rev ? 18 : 22), txt([1.45, 0.9], '+ N − K_v ė − K_p e', 'given', 20),
    i.rev ? txt([0, -0.7], 'error equation:  ?', 'accent', 20) : txt([0, -0.7], 'want:  M ë + C ė + K_v ė + K_p e = 0', 'accent', 20),
    txt([0, -1.8], 'e = θ − θ_d, C = C(θ, θ̇)', 'given', 16)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => (i.rev ? textCard(COR_EQ[k]!, 15) : textCard(COR_OPTS[k]!, 24))) }),
  truth: (i) => i.answer,
  reveal: (i) => [i.rev ? truthText([0, -1.25], COR_EQ[i.box]!, 17) : truthText([-1.1, 0.2], 'C θ̇_d', 18)],
  hints: (i) => (i.rev ? [
    [box([-0.4, 0.9], 9.6, 0.75)],
    [note([0, -2.5], 'set arm = law', 15)],
    [note([-4.2, -2.35], 'ë = θ̈ − θ̈_d', 14), note([-4.2, -2.8], 'ė = θ̇ − θ̇_d', 14)],
    [note([3.6, -2.5], `C θ̇ − ${COR_BOX[i.box]}: what’s left?`, 15)],
  ] : [
    [box([0, -0.7], 10.2, 0.7)],
    [note([0, -2.5], 'ė = θ̇ − θ̇_d', 16)],
    [note([3.8, -1.8 - 0.6], 'C θ̇ − ? = C ė', 16)],
    [note([-3.8, -1.8 - 0.6], 'subtract both sides', 15)],
  ]),
  misconceptions: [
    { test: (p, i) => !i.rev && i.order[p] === 1, hint: () => [note([0, 1.7], 'that cancels all of Cθ̇')] },
    { test: (p, i) => !i.rev && i.order[p] === 2, hint: () => [note([0, 1.7], 'the arm uses C(θ, θ̇)')] },
    { test: (p, i) => i.rev && i.order[p] === 3, hint: () => [note([0, 1.7], 'moved across: the sign flips')] },
    { test: (p, i) => i.rev && i.box === 2 && i.order[p] === 0, hint: () => [note([0, 1.7], 'nothing cancels C θ̇_d')] },
    { test: (p, i) => i.rev && i.order[p] !== i.box && i.order[p] !== 3 && !(i.box === 2 && i.order[p] === 0), hint: () => [note([0, 1.7], 'compare C θ̇ with the box')] },
  ],
});

interface ApI { w: number; e0: number }
const AP_P = mkPlot(0, 6, -1.1, 1.1);
const apPlain = memo(({ w, e0 }: ApI) => so2(4, 4, e0, 0, 6.5, (t) => w * w * Math.sin(w * t)));
const apAug = memo(({ e0 }: ApI) => so2(4, 4, e0, 0, 6.5));
const augSketch = defineProbe<ApI, number[]>({
  id: 'control.augmented-pd/sketch-tracking-error', concept: 'control.augmented-pd', pattern: 'sketch-curve', prompt: 'Sketch the error with augmented PD.', difficulty: 3,
  generate: (r) => ({ w: r.pick([1.5, 2]), e0: r.sign() * r.pick([0.6, 0.8]) }),
  scene: (i) => scene2(AP_P.view, ...axesP(AP_P, 't', 'e', [-1, -0.5, 0.5, 1], intTicks(0, 6)),
    ...curveP(AP_P, (t) => apPlain(i)(t)[0]!, 0, 6, 'given', 2.5, true), txt(AP_P.P(5.3, -1.0), 'plain PD', 'given', 14),
    pt(AP_P.P(0, i.e0), 'accent', 'e(0)', 7), txt([5, 3.35], `θ_d = sin ${n(i.w)}t, K_p = K_v = 4`, 'given', 17)),
  widget: () => skW(AP_P),
  truth: (i) => skT(AP_P, (t) => apAug(i)(t)[0]!),
  // close to the truth AND no wobble left once the start error has died (t ≥ 3: truth < 0.02, plain PD ≈ 0.4)
  judge: (p, i) => {
    const rms = rmsA(p, skT(AP_P, (t) => apAug(i)(t)[0]!)), tail = Math.max(...p.slice(15).map((_, k) => Math.abs(skV(AP_P, p, k + 15))));
    return { ok: rms <= 0.06 * 6 && tail <= 0.12, err: rms + tail };
  },
  reveal: (i) => [...curveP(AP_P, (t) => apAug(i)(t)[0]!, 0, 6, 'truth', 3), truthText(AP_P.P(4.5, 0.25), 'goes to 0', 15)],
  hints: (i) => [
    [ring(AP_P.P(0, i.e0), 0.4), note([5, -3.4], 'feedforward added', 15)],
    [note([2, -3.4], 'no θ̈_d push left', 14)],
    [note([8, -3.4], 'M ë + … + K_p e = 0', 14)],
    [mark(AP_P.P(1, apAug(i)(1)[0]!), 't = 1')],
  ],
  misconceptions: [
    { test: (p) => Math.abs(skV(AP_P, p, 25)) + Math.abs(skV(AP_P, p, 28)) > 0.25, hint: () => [note([5, 2.6], 'feedforward removes the wobble')] },
  ],
});
push(corPick, augSketch);

// ═════════════ control.augmented-pd-stability ═════════════
// LaSalle needs ẋ = f(x): with a moving θ_d, M(θ) = M(θ_d(t) + e) puts t in the error system; with θ_d fixed it does not
const LA_OPTS = ['no: time-varying', 'yes, it applies', 'no: V̇ can be > 0', 'no: M not symmetric'];
interface LaI { moving: boolean; order: number[]; answer: number }
const LA_P = mkPlot(0, 8, -1, 1, 1.4, 8, -0.1);
const laPick = defineProbe<LaI, number>({
  id: 'control.augmented-pd-stability/why-not-lasalle', concept: 'control.augmented-pd-stability', pattern: 'pick-picture', prompt: 'Can LaSalle’s principle be used here?', difficulty: 3,
  generate: (r) => { const moving = r() < 0.6, order = r.shuffle([0, 1, 2, 3]); return { moving, order, answer: order.indexOf(moving ? 0 : 1) }; },
  scene: (i) => {
    const thd = (t: number) => (i.moving ? 0.8 * Math.sin(1.3 * t) : 0.45);
    return scene2([-6, -3.4, 9.6, 3.2], txt([0, 2.5], 'M(θ) ë + C ė + K_v ė + K_p e = 0', 'given', 20),
      txt([0, 1.75], 'θ = θ_d(t) + e', 'accent', 18),
      ...curveP({ ...LA_P, P: (t, v) => [LA_P.X(t) - 4, LA_P.Y(v)] } as Plot, thd, 0, 8, 'accent', 2.5),
      seg([-4, -0.1], [4.3, -0.1], 'fixed', 1.5), seg([-4, -1.0], [-4, 0.95], 'fixed', 1.5), txt([4.6, -0.1], 't', 'fixed', 14), txt([-4.7, 0.55], 'θ_d', 'accent', 15),
      txt([0, -1.7], 'V = ½ėᵀMė + ½eᵀK_p e', 'given', 16), txt([0, -2.4], 'V̇ = −ėᵀK_v ė ≤ 0', 'given', 16));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(LA_OPTS[k]!, 22)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText([7.2, -1.6], i.moving ? 'M changes with t' : 'no t: autonomous', 16)],
  hints: (i) => [
    [box([0, 1.75], 4.0, 0.65)],
    [note([7.2, 1.2], 'M depends on θ', 14)],
    [note([7.2, 0.5], 'LaSalle: ẋ = f(x)', 14)],
    [note([7.2, -0.2], i.moving ? 'θ_d(t) moves: t enters' : 'θ_d fixed: M(e) only', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 2 || order[p] === 3, hint: () => [note([7.2, -2.5], 'V and M are fine')] },
    { test: (p, i) => i.moving && i.order[p] === 1, hint: () => [note([7.2, -2.5], 'moving θ_d puts t in')] },
    { test: (p, i) => !i.moving && i.order[p] === 0, hint: () => [note([7.2, -2.5], 'θ_d fixed: M(e) only')] },
  ],
});

interface LgI { kv: number }
const LG_P = mkPlot(0, 6, -3.2, 0.3, 6.5);
const lgS = memo(({ kv }: LgI) => { const sl = (kv - Math.sqrt(kv * kv - 16)) / 2; return sim((t, [e, v]) => { const m = 1 + 0.35 * Math.sin(2 * t); return [v!, (-kv * v! - 4 * e!) / m]; }, [1, -sl], 6.5); });
const lgF = (i: LgI) => (t: number) => Math.log10(Math.max(1e-4, Math.abs(lgS(i)(t)[0]!)));
const logErr = defineProbe<LgI, number[]>({
  id: 'control.augmented-pd-stability/log-error', concept: 'control.augmented-pd-stability', pattern: 'sketch-curve', prompt: 'Continue ‖e(t)‖ on the log scale.', difficulty: 3,
  generate: (r) => ({ kv: r.pick([5, 6, 8]) }),
  scene: (i) => scene2(LG_P.view, ...axesP(LG_P, 't', '‖e‖', [-3, -2, -1], intTicks(0, 6), (v) => String(10 ** v)),
    txt([-0.6, 0], '1', 'fixed', 13), ...curveP(LG_P, lgF(i), 0, 1, 'accent', 3), pt(LG_P.P(1, lgF(i)(1)), 'accent', undefined, 6),
    txt([6.5, 0.7], `M(t) wobbles, K_v = ${n(i.kv)}`, 'given', 15)),
  widget: () => skW(LG_P, 1, 6, 26),
  truth: (i) => skT(LG_P, lgF(i), 1, 6, 26),
  // exponential decay = a straight falling line in log units: near the truth, straight, the right slope, and no stall
  judge: (p, i) => {
    const t = p.map((_, k) => 1 + (5 * k) / 25), y = p.map((_, k) => skV(LG_P, p, k)), tr = skT(LG_P, lgF(i), 1, 6, 26), ty = tr.map((_, k) => skV(LG_P, tr, k));
    const f = lineFit(t, y), g = lineFit(t, ty), s1 = lineFit(t.slice(0, 13), y.slice(0, 13)).slope, s2 = lineFit(t.slice(13), y.slice(13)).slope;
    // the second half must fall about as fast as the first: a slowing (concave) or stalling curve is not exponential
    const steady = s2 <= 0.7 * s1 && s2 >= s1 / 0.7 && s2 <= -0.6 * Math.abs(g.slope);
    const ok = rmsA(p, tr) <= 0.12 * 6.5 && f.res <= 0.12 && Math.abs(f.slope - g.slope) <= 0.3 * Math.abs(g.slope) && steady;
    return { ok, err: rmsA(p, tr) + f.res };
  },
  reveal: (i) => [...curveP(LG_P, lgF(i), 1, 6, 'truth', 3), truthText(LG_P.P(4.5, -0.6), 'straight line down', 15)],
  hints: (i) => {
    const s = lgF(i)(1) - lgF(i)(0);
    return [
      [ring(LG_P.P(1, lgF(i)(1)), 0.4), note(LG_P.P(2.4, lgF(i)(1) + 0.35), 'slope so far', 14)],
      [nudge(LG_P.P(1.1, lgF(i)(1)), LG_P.P(2, lgF(i)(1) + s * 0.9), 'keeps falling')],
      [seg(LG_P.P(1, lgF(i)(1)), LG_P.P(6, Math.max(-3.2, lgF(i)(1) + 5 * s * 0.8)), 'hint', 1.5, true), seg(LG_P.P(1, lgF(i)(1)), LG_P.P(6, Math.max(-3.2, lgF(i)(1) + 5 * s * 1.2)), 'hint', 1.5, true)],
      [mark(LG_P.P(2, lgF(i)(2)), 't = 2')],
    ];
  },
  misconceptions: [
    { test: (p) => p[25]! > LG_P.Y(-1), hint: () => [note([6.5, -3.6], 'exponential = straight on log')] },
  ],
});
push(laPick, logErr);

// ═════════════ control.model-error ═════════════
interface MeI { w: number; A: number }
const meE = memo(({ w, A }: MeI) => so2(0.8 * 6, 0.8 * 9, 0, 0, 6.5, (t) => 0.2 * A * w * w * Math.sin(w * t)));
const meF = (i: MeI) => (t: number) => meE(i)(t)[0]!;
const meMax = memo((i: MeI) => Math.max(...Array.from({ length: 121 }, (_, k) => Math.abs(meF(i)((6 * k) / 120)))));
/** Plot scaled per instance so the small residual error fills the canvas. */
const meP = memo((i: MeI) => { const R = 1.6 * meMax(i); return mkPlot(0, 6, -R, R); });
/** Steady swing size: 0.2Aω² / |0.8K_p − ω² + j 0.8K_v ω|. */
const meAmp = ({ w, A }: MeI) => (0.2 * A * w * w) / Math.hypot(0.8 * 9 - w * w, 0.8 * 6 * w);
const meSketch = defineProbe<MeI, number[]>({
  id: 'control.model-error/sketch-mass-error', concept: 'control.model-error', pattern: 'sketch-curve', prompt: 'Mass model 20% low: sketch the error.', difficulty: 3,
  generate: (r) => ({ w: r.pick([1.5, 2, 2.5]), A: r.pick([0.8, 1]) }),
  scene: (i) => { const P = meP(i), m = snapTo(meMax(i), 0.01); return scene2(P.view, ...axesP(P, 't', 'e', [-m, m], intTicks(0, 6)),
    pt(P.P(0, 0), 'accent', 'e(0) = 0', 7),
    txt([3, 3.4], `θ_d = ${n(i.A)} sin ${n(i.w)}t`, 'given', 17), txt([8, 3.4], 'M̂ = 0.8 M', 'accent', 18), txt([8, 2.7], 'K_p = 9, K_v = 6', 'given', 14)); },
  widget: (i) => skW(meP(i)),
  truth: (i) => skT(meP(i), meF(i)),
  // a real, ongoing wobble with the truth's timing: rejects e ≡ 0 and a wrong phase
  judge: (p, i) => {
    const P = meP(i), v = p.map((_, k) => skV(P, p, k)), tr = Array.from({ length: 31 }, (_, k) => meF(i)((6 * k) / 30)), M = meMax(i);
    const mv = v.reduce((a, b) => a + b, 0) / 31, mt = tr.reduce((a, b) => a + b, 0) / 31;
    const sv = Math.sqrt(v.reduce((a, x) => a + (x - mv) ** 2, 0)), st = Math.sqrt(tr.reduce((a, x) => a + (x - mt) ** 2, 0));
    const corr = sv > 1e-12 ? v.reduce((a, x, k) => a + (x - mv) * (tr[k]! - mt), 0) / (sv * st) : 0, rms = rmsA(v, tr);
    return { ok: Math.max(...v.map(Math.abs)) >= 0.5 * M && rms <= 0.35 * M && corr >= 0.6, err: rms / M };
  },
  reveal: (i) => { const P = meP(i); return [...curveP(P, meF(i), 0, 6, 'truth', 3), truthText([5, -3.5], 'small, never zero', 15)]; },
  hints: (i) => {
    const P = meP(i), a = meAmp(i);
    let tp = 0.05; while (tp < 5.9 && !(Math.abs(meF(i)(tp)) >= 0.5 * a && Math.abs(meF(i)(tp + 0.01)) < Math.abs(meF(i)(tp)))) tp += 0.01;
    return [
      [box([8, 3.4], 2.6, 0.6)],
      [nudge(P.P(0.15, 0), P.P(0.9, 0.5 * a), 'too little push'), note([5, -3.5], 'needs θ̈_d, gets 0.8 θ̈_d', 14)],
      [seg(P.P(0, a), P.P(6, a), 'hint', 1.5, true), seg(P.P(0, -a), P.P(6, -a), 'hint', 1.5, true), note([5, -2.9], `wobbles at ω = ${n(i.w)}`, 14)],
      [mark(P.P(tp, meF(i)(tp)))],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.max(...p.map((_, k) => Math.abs(skV(meP(i), p, k)))) < 0.3 * meMax(i), hint: () => [note([5, 2.6], 'wrong model leaves an error')] },
  ],
});

interface RkI { w: number; kinds: string[]; answer: number }
const RK_P = mkPlot(0, 6, -0.2, 0.2, 5);
const rkE = memo(({ w, k }: { w: number; k: number }) => so2(0.8 * 6 * Math.sqrt(k), 0.8 * 9 * k, 0, 0, 6.5, (t) => 0.2 * w * w * Math.sin(w * t)));
const rkF = (i: RkI, kind: string) => kind === 'zero' ? () => 0 : kind === 'smaller' ? (t: number) => rkE({ w: i.w, k: 4 })(t)[0]! : kind === 'same' ? (t: number) => rkE({ w: i.w, k: 1 })(t)[0]! : (t: number) => 1.8 * rkE({ w: i.w, k: 1 })(t)[0]!;
/** The first peak of the current ('same') error curve. */
const rkPeak = (i: RkI): V2 => { const f = rkF(i, 'same'); let t = 0.05; while (t < 5.9 && Math.abs(f(t + 0.02)) >= Math.abs(f(t))) t += 0.02; return RK_P.P(t, f(t)); };
const raiseKp = defineProbe<RkI, number>({
  id: 'control.model-error/raise-kp', concept: 'control.model-error', pattern: 'pick-picture', prompt: 'K_p × 4: which error plot now?', difficulty: 2,
  generate: (r) => { const s = shuffled(r, 'smaller', ['zero', 'same', 'bigger']); return { w: r.pick([1.5, 2]), kinds: s.options, answer: s.answer }; },
  scene: (i) => scene2(RK_P.view, ...axesP(RK_P, 't', 'e', [-0.1, 0.1], intTicks(0, 6)), ...curveP(RK_P, rkF(i, 'same'), 0, 6, 'accent', 3),
    txt([5, 3.1], 'now: K_p = 9, K_v = 6', 'given', 16), txt([9.2, 2.5], 'M̂ = 0.8 M', 'given', 15), txt([5, -2.9], 'next: K_p = 36, K_v = 12', 'accent', 16)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => plotCard(RK_P, 't', 'e', [{ f: rkF(i, 'same'), role: 'fixed', dash: true }, { f: rkF(i, k), role: 'accent' }])) }),
  truth: (i) => i.answer,
  reveal: (i) => curveP(RK_P, rkF(i, 'smaller'), 0, 6, 'truth', 3),
  hints: (i) => [
    [ring(rkPeak(i), 0.5), note([5, 2.4], 'model error stays', 14)],
    [note([2.5, -2.3], 'stiffer: less sag', 14)],
    [note([7.5, -2.3], 'smaller, not zero', 14)],
    [note([5, -1.7], 'error ≈ push/K_p', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'zero', hint: () => [note([5, 1.8], 'gain can’t fix the model')] },
    { test: (p, i) => i.kinds[p] === 'same' || i.kinds[p] === 'bigger', hint: () => [note([5, 1.8], 'higher K_p resists more')] },
  ],
});
push(meSketch, raiseKp);

// ═════════════ control.gains-from-linearization ═════════════
interface GlI { w: number; t2f: number }
const glP = memo(({ w }: { w: number }) => mkPlot(0, w === 2 ? 6 : 4, -0.5, 1.2));
const glE = memo(({ w, t2f }: GlI) => { const mf = m11(t2f), ms = m11(0); return so2((2 * mf * w) / ms, (mf * w * w) / ms, 1, 0, 6.5); });
const glSketch = defineProbe<GlI, number[]>({
  id: 'control.gains-from-linearization/stretched-step', concept: 'control.gains-from-linearization', pattern: 'sketch-curve', prompt: 'Gains tuned folded: sketch e when stretched.', difficulty: 3,
  generate: (r) => ({ w: r.pick([2, 3]), t2f: r.pick([140, 150, 160]) }),
  scene: (i) => {
    const p = glP(i), w = i.w;
    return scene2([-1.7, -1.8, 15.5, 6.2], ...axesP(p, 't', 'e', [-0.5, 0.5, 1], intTicks(0, p.x1)),
      ...curveP(p, (t) => (1 + w * t) * Math.exp(-w * t), 0, p.x1, 'given', 2.5, true), txt(p.P(p.x1 * 0.32, 0.75), 'folded (tuned)', 'given', 14),
      pt(p.P(0, 1), 'accent', 'e(0)', 7),
      armE(fk([1.3, 1.3], [30, i.t2f], [12.2, 3.4]).pts), txt([12.4, 2.6], `M₁₁ = ${n(m11(i.t2f), 2)}`, 'given', 15),
      armE(fk([1.3, 1.3], [10, 0], [11.4, 0]).pts, 'accent'), txt([12.6, -0.8], `M₁₁ = ${n(m11(0), 2)}`, 'accent', 15), txt([12.6, -1.45], 'joint 1 only', 'given', 13));
  },
  widget: (i) => skW(glP(i)),
  truth: (i) => skT(glP(i), (t) => glE(i)(t)[0]!),
  // slower and under-damped: must dip below 0, and must not be the tuned (dashed) curve
  judge: (p, i) => {
    const P = glP(i), rms = rmsA(p, skT(P, (t) => glE(i)(t)[0]!)), lo = Math.min(...p.map((_, k) => skV(P, p, k)));
    return { ok: rms <= 0.05 * 6 && lo <= -0.05 && rms < rmsA(p, skT(P, (t) => (1 + i.w * t) * Math.exp(-i.w * t))), err: rms };
  },
  reveal: (i) => [...curveP(glP(i), (t) => glE(i)(t)[0]!, 0, glP(i).x1, 'truth', 3)],
  hints: (i) => {
    const p = glP(i), z = Math.sqrt(m11(i.t2f) / m11(0)), ws = i.w * z, td = PI / (ws * Math.sqrt(1 - z * z));
    return [
      [ring([11.4, 0], 0.5), note([13.4, 1.2], '3× heavier', 14)],
      [note(p.P(p.x1 * 0.6, 0.95), 'heavier: slower, bouncier', 14)],
      [note(p.P(p.x1 * 0.6, -0.35), `ζ = ${n(z)}`, 15)],
      [mark(p.P(td, glE(i)(td)[0]!), 'dip')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rmsA(p, skT(glP(i), (t) => (1 + i.w * t) * Math.exp(-i.w * t))) < 0.4, hint: () => [note([7, 5.2], 'M changed, gains did not')] },
    { test: (p, i) => Math.min(...p.map((_, k) => skV(glP(i), p, k))) > -0.03, hint: () => [note([7, 5.2], 'ζ < 1 now: overshoot')] },
  ],
});

/** Workspace θ₂ ranges, the posture outside each, and the M₁₁ plot. */
const GLP_R: [number, number, number][] = [[0, 120, 165], [60, 180, 15], [0, 90, 150], [90, 180, 30]];
const GLP_P = mkPlot(0, 180, 0, 3, 5);
const GLP_V = [-1.2, -1, 2.6, 2.4] as const;
/** The posture whose M₁₁ is the middle of M₁₁ over the range (snapped to 5°). */
const glMid = (a: number, b: number) => { const m = (m11(a) + m11(b)) / 2; let best = a; for (let t = a; t <= b; t += 5) if (Math.abs(m11(t) - m) < Math.abs(m11(best) - m)) best = t; return best; };
interface GlpI { r: number; q1: number; t2s: number[]; kinds: string[]; answer: number }
const glPick = defineProbe<GlpI, number>({
  id: 'control.gains-from-linearization/pick-posture', concept: 'control.gains-from-linearization', pattern: 'pick-picture', prompt: 'Best single tuning posture for the workspace?', difficulty: 2,
  generate: (r) => {
    const k = r.int(0, 3), [a, b, out] = GLP_R[k]!, end = r.pick([a, b]);
    const s = shuffled(r, 'mid-m', ['mid-angle', 'end', 'outside']), of: Record<string, number> = { 'mid-m': glMid(a, b), 'mid-angle': (a + b) / 2, end, outside: out };
    return { r: k, q1: r.pick([10, 20, 30]), t2s: s.options.map((x) => of[x]!), kinds: s.options, answer: s.answer };
  },
  scene: ({ r }) => {
    const [a, b] = GLP_R[r]!, p = GLP_P;
    return scene2(p.view, ...axesP(p, 'θ₂', 'M₁₁', [1, 2, 3], [45, 90, 135, 180], n, (v) => `${n(v)}°`),
      poly([p.P(a, 0), p.P(b, 0), p.P(b, 3), p.P(a, 3)], 'fixed', 1, false, true, true), txt(p.P((a + b) / 2, 2.75), 'used θ₂', 'given', 15),
      ...curveP(p, (t) => m11(t), 0, 180, 'accent', 3),
      txt(p.P(14, 0.5), 'stretched', 'given', 13), txt(p.P(166, 0.5), 'folded', 'given', 13));
  },
  widget: ({ t2s, q1 }) => ({ k: 'choice', options: t2s.map((t2) => scene2(GLP_V, armE(fk([1, 1], [q1, t2]).pts), txt([0.7, 2.1], `θ₂ = ${t2}°`, 'accent', 18))) }),
  truth: ({ answer }) => answer,
  reveal: ({ r }) => { const [a, b] = GLP_R[r]!, m = glMid(a, b), p = GLP_P; return [truthPoint(p.P(m, m11(m)), `θ₂ = ${m}°`), truthText(p.P(90, 3.35), 'middle of M₁₁ range', 15)]; },
  hints: ({ r }) => {
    const [a, b] = GLP_R[r]!, p = GLP_P, mm = (m11(a) + m11(b)) / 2;
    return [
      [ring(p.P(a, m11(a)), 0.4), ring(p.P(b, m11(b)), 0.4)],
      [note(p.P(90, 3.35), 'M spans a range', 14)],
      [seg(p.P(0, mm), p.P(180, mm), 'hint', 1.5, true), note(p.P(b > 150 ? 30 : 150, mm + 0.25), 'mid M₁₁', 14)],
      [mark(p.P(glMid(a, b), m11(glMid(a, b))))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'mid-angle', hint: () => [note([5, 4.0], 'mid M₁₁, not mid angle')] },
    { test: (p, i) => i.kinds[p] === 'end', hint: () => [note([5, 4.0], 'an extreme fails elsewhere')] },
    { test: (p, i) => i.kinds[p] === 'outside', hint: () => [note([5, 4.0], 'never used there')] },
  ],
});
push(glSketch, glPick);

// ═════════════ control.velocity-reference-law ═════════════
interface VlI { l1: number; l2: number }
const VL_P = mkPlot(0, 6, -0.6, 1.1);
const vlE = memo(({ l }: { l: number }) => so2(1 + l, 2 + l, 1, 0, 6.5));
const vlSketch = defineProbe<VlI, number[]>({
  id: 'control.velocity-reference-law/raise-lambda', concept: 'control.velocity-reference-law', pattern: 'sketch-curve', prompt: 'Raise λ: sketch the new error.', difficulty: 3,
  generate: (r) => { const [l1, l2] = r.pick([[0, 2], [0.5, 3], [1, 3], [0, 3]] as [number, number][]); return { l1, l2 }; },
  scene: (i) => scene2(VL_P.view, ...axesP(VL_P, 't', 'e', [-0.5, 0.5, 1], intTicks(0, 6)),
    ...curveP(VL_P, (t) => vlE({ l: i.l1 })(t)[0]!, 0, 6, 'given', 2.5, true), txt(VL_P.P(5.4, 0.3), `λ = ${n(i.l1)}`, 'given', 15),
    pt(VL_P.P(0, 1), 'accent', 'e(0)', 7), txt([5.2, 3.3], 'ë + (K_v+λ)ė + (K_p+λK_v)e = 0', 'given', 16), txt([5.2, 2.6], `K_p = 2, K_v = 1, λ → ${n(i.l2)}`, 'accent', 15)),
  widget: () => skW(VL_P),
  truth: (i) => skT(VL_P, (t) => vlE({ l: i.l2 })(t)[0]!),
  reveal: (i) => curveP(VL_P, (t) => vlE({ l: i.l2 })(t)[0]!, 0, 6, 'truth', 3),
  hints: (i) => [
    [box([5.2, 3.3], 9, 0.6)],
    [note(VL_P.P(3, 0.75), 'more damping, stiffer', 14)],
    [note(VL_P.P(3, 0.55), `ë + ${n(1 + i.l2)}ė + ${n(2 + i.l2)}e = 0`, 14)],
    [mark(VL_P.P(1, vlE({ l: i.l2 })(1)[0]!), 't = 1')],
  ],
  misconceptions: [
    { test: (p, i) => rmsA(p, skT(VL_P, (t) => vlE({ l: i.l1 })(t)[0]!)) < 0.3, hint: () => [note([5.2, -2.4], 'λ adds damping and stiffness')] },
  ],
});

interface RvI { vd: number; lam: number; e: number }
const rvT = ({ vd, lam, e }: RvI) => vd + lam * e;
const refVel = defineProbe<RvI, number>({
  id: 'control.velocity-reference-law/set-reference-velocity', concept: 'control.velocity-reference-law', pattern: 'set-value', prompt: 'Set the reference velocity θ̇_d + λe.', difficulty: 2,
  generate: (r) => ({ vd: r.pick([0.5, 1, 1.5]), lam: r.pick([1, 2]), e: r.sign() * r.pick([0.5, 1]) }),
  scene: ({ vd, lam, e }) => {
    const xd = 0.5, x = xd - e * 2;
    return scene2([-3.4, -2.2, 5.4, 4.6], { k: 'numberline', from: -2, to: 4, step: 0.5, role: 'fixed' }, txt([4.6, 0.4], 'θ̇_r', 'fixed', 15),
      seg([-3, 2.6], [5, 2.6], 'fixed', 1.5), pt([xd, 2.6], 'accent', 'θ_d', 8), pt([x, 2.6], 'given', 'θ', 8),
      arr([xd, 3.2], [xd + vd, 3.2], 'accent', `θ̇_d = ${n(vd)}`), seg([x, 2.15], [xd, 2.15], 'given', 2), txt([(x + xd) / 2, 1.75], `e = θ_d − θ = ${n(e)}`, 'given', 14),
      txt([-1.8, 4.2], `λ = ${n(lam)}`, 'given', 20));
  },
  widget: () => ({ k: 'value', min: -2, max: 4, step: 0.5, start: -2, display: 'numberline' }),
  truth: (i) => rvT(i),
  reveal: (i) => [truthPoint([rvT(i), 0], n(rvT(i)))],
  hints: (i) => [
    [ring([i.vd, 0], 0.3), note([i.vd, -1.2], 'θ̇_d here', 14)],
    [nudge([i.vd, 0.6], [i.vd + Math.sign(i.e) * 0.9, 0.6], i.e > 0 ? 'behind: faster' : 'ahead: slower')],
    [note([3, 4.2], `λe = ${n(i.lam)} × ${n(i.e)}`, 15)],
    [note([3, 3.6], `= ${n(i.lam * i.e)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.vd - i.lam * i.e)) < 0.2, hint: () => [note([1, -1.8], 'e = θ_d − θ: sign')] },
    { test: (p, i) => Math.abs(p - (i.vd + i.e)) < 0.2 && i.lam !== 1, hint: () => [note([1, -1.8], 'multiply e by λ')] },
  ],
});
push(vlSketch, refVel);

// ═════════════ control.joint-space-curved-path ═════════════
interface JsI { q0: [number, number]; q1: [number, number] }
const JS_L = [2, 1.5];
const JS_V: Box = [-3.2, -1.2, 4.2, 4.2];
const jsTip = (q: readonly number[]) => fk(JS_L, q).tip;
const jsMid = ({ q0, q1 }: JsI) => jsTip([(q0[0] + q1[0]) / 2, (q0[1] + q1[1]) / 2]);
const jsPath = ({ q0, q1 }: JsI, N = 30): V2[] => Array.from({ length: N + 1 }, (_, k) => jsTip([q0[0] + ((q1[0] - q0[0]) * k) / N, q0[1] + ((q1[1] - q0[1]) * k) / N]));
const jsGen = (r: { pick: <T>(x: readonly T[]) => T }): JsI => {
  for (;;) {
    const q0: [number, number] = [r.pick([0, 10, 20, 30]), r.pick([90, 110, 130])], q1: [number, number] = [r.pick([60, 80, 100]), r.pick([10, 20, 30, 140])];
    const a = jsTip(q0), b = jsTip(q1), m = jsMid({ q0, q1 }), s: V2 = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
    if (dst(m, s) >= 0.5 && dst(a, b) >= 1.5 && [a, b, m].every((p) => p[0] > JS_V[0] + 0.3 && p[0] < JS_V[2] - 0.3 && p[1] > JS_V[1] + 0.3 && p[1] < JS_V[3] - 0.3)) return { q0, q1 };
  }
};
const jsHalf = defineProbe<JsI, V2>({
  id: 'control.joint-space-curved-path/halfway-tool', concept: 'control.joint-space-curved-path', pattern: 'place-point', prompt: 'Where is the tool halfway through?', difficulty: 3,
  generate: (r) => jsGen(r),
  scene: (i) => scene2(JS_V, grid(1, 1), armE(fk(JS_L, i.q0).pts), armE(fk(JS_L, i.q1).pts, 'accent', { opacity: 0.45, dash: true }),
    pt(jsTip(i.q1), 'accent', 'goal', 7), txt([1.6, 3.85], `θ: (${i.q0[0]}°, ${i.q0[1]}°) → (${i.q1[0]}°, ${i.q1[1]}°)`, 'given', 15), txt([-1.8, 3.3], 'joints: equal gains', 'given', 14)),
  widget: (i) => ({ k: 'point', start: jsTip(i.q0), snap: 0.1 }),
  truth: (i) => jsMid(i),
  tolerance: 0.2,
  reveal: (i) => [poly(jsPath(i), 'truth', 2.5, true), truthPoint(jsMid(i), 'halfway'), armE(fk(JS_L, [(i.q0[0] + i.q1[0]) / 2, (i.q0[1] + i.q1[1]) / 2]).pts, 'truth', { opacity: 0.5 })],
  hints: (i) => {
    const qm: [number, number] = [(i.q0[0] + i.q1[0]) / 2, (i.q0[1] + i.q1[1]) / 2], e = fk(JS_L, qm).pts[1]!;
    return [
      [ring([0, 0], 0.4), ring(fk(JS_L, i.q0).pts[1]!, 0.4)],
      [note([1.6, 3.3], 'half each angle', 14)],
      [arcE([0, 0], 0.9, Math.min(i.q0[0], i.q1[0]), Math.max(i.q0[0], i.q1[0]), 'hint', `θ₁ = ${n(qm[0])}°`)],
      [seg([0, 0], e, 'hint', 3), mark(e, 'elbow')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const a = jsTip(i.q0), b = jsTip(i.q1); return dst(p, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]) < 0.25; }, hint: () => [note([1.6, -0.7], 'joints move evenly, not tool')] },
  ],
});

const jsPick = defineProbe<JsI & { order: number[]; answer: number }, number>({
  id: 'control.joint-space-curved-path/pick-path', concept: 'control.joint-space-curved-path', pattern: 'pick-picture', prompt: 'Which tool path came from joint control?', difficulty: 2,
  generate: (r) => { const i = jsGen(r), order = r.shuffle([0, 1, 2]); return { ...i, order, answer: order.indexOf(0) }; },
  scene: (i) => scene2(JS_V, grid(1, 1), armE(fk(JS_L, i.q0).pts), armE(fk(JS_L, i.q1).pts, 'accent', { opacity: 0.45, dash: true }),
    pt(jsTip(i.q1), 'accent', 'goal', 7), txt([1.6, 3.85], `θ: (${i.q0[0]}°, ${i.q0[1]}°) → (${i.q1[0]}°, ${i.q1[1]}°)`, 'given', 15), txt([-1.8, 3.3], 'joint-space step', 'given', 14)),
  widget: (i) => {
    const a = jsTip(i.q0), b = jsTip(i.q1), arc = jsPath(i, 24), d = unitP(subP(b, a));
    const mirror = arc.map((p): V2 => { const v = subP(p, a), along = mulP(d, dotP(v, d)); return clP(addP(a, subP(mulP(along, 2), v))); });
    const paths = [arc, [a, b], mirror];
    return { k: 'choice', options: i.order.map((k) => scene2(JS_V, grid(1), armE(fk(JS_L, i.q0).pts, 'given', { opacity: 0.35 }), poly(paths[k]!, 'accent', 3), pt(a, 'given'), pt(b, 'accent'))) };
  },
  truth: (i) => i.answer,
  reveal: (i) => [poly(jsPath(i), 'truth', 3)],
  hints: (i) => [
    [ring([0, 0], 0.4), note([1.6, 3.3], 'joints turn evenly', 14)],
    [note([1.6, 2.8], 'tool sweeps arcs', 14)],
    [note([1.6, 2.3], 'check the halfway', 14)],
    [mark(jsMid(i), 'halfway')],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 1, hint: () => [note([1.6, -0.7], 'straight θ, curved tool')] },
    { test: (p, i) => i.order[p] === 2, hint: () => [note([1.6, -0.7], 'bulges the other way')] },
  ],
});
push(jsHalf, jsPick);

// ═════════════ control.workspace-coordinates ═════════════
const SC_OPTS = ['(x, y, z, yaw)', '(x, y, z)', '(x, y, z, roll, pitch, yaw)', '(x, y, roll, yaw)'];
const scara = (): El2[] => [
  seg([-4, -2.4], [-1, -2.4], 'fixed', 3), poly([[-3.1, -2.4], [-2.9, -2.4], [-2.9, 1.2], [-3.1, 1.2]], 'given', 2, false, true, true),
  armE([[-3, 1.2], [-0.6, 1.2], [1.6, 1.2]]), seg([1.6, 1.6], [1.6, -1.2], 'given', 6), pt([1.6, -1.2], 'given', undefined, 6),
  ...curl([-3, 1.2], 0.45, 20, 160, 'accent'), ...curl([-0.6, 1.2], 0.45, 20, 160, 'accent'),
  arr([2.1, 0.8], [2.1, -0.6], 'accent'), ...curl([1.6, -1.2], 0.4, 200, 340, 'accent'),
  txt([-3, 2.1], '1', 'accent', 15), txt([-0.6, 2.1], '2', 'accent', 15), txt([2.5, 0.1], '3', 'accent', 15), txt([1.6, -2.0], '4', 'accent', 15),
];
const scaraPick = defineProbe<{ order: number[]; answer: number }, number>({
  id: 'control.workspace-coordinates/scara-coordinates', concept: 'control.workspace-coordinates', pattern: 'pick-picture', prompt: 'Valid workspace coordinates for this SCARA?', difficulty: 2,
  generate: (r) => { const order = r.shuffle([0, 1, 2, 3]); return { order, answer: order.indexOf(0) }; },
  scene: () => scene2([-5, -3, 6, 3], ...scara(), txt([4.4, 2.2], '4 joints', 'given', 18), txt([4.4, 1.5], 'side view', 'given', 14)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(SC_OPTS[k]!, k === 2 ? 18 : 22)) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([4.4, -1.2], 'x, y, z, yaw', 18)],
  hints: () => [
    [ring([-3, 1.2], 0.5), ring([-0.6, 1.2], 0.5), ring([1.6, -1.2], 0.5)],
    [note([4.4, 0.6], '4 joints → 4 numbers', 14)],
    [note([4.4, 0], 'tool never tilts', 14)],
    [note([4.4, -0.6], 'position + one turn', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([4.4, -1.9], 'one joint left over')] },
    { test: (p, { order }) => order[p] === 2 || order[p] === 3, hint: () => [note([4.4, -1.9], 'roll can’t be reached')] },
  ],
});

interface TvI { e: [number, number]; d: [number, number]; w: [number, number] }
const TV_V: Box = [-1.5, -3.5, 7.5, 4.5];
const tvJ = ({ e, d }: TvI) => { const tip = addP(e, d); return [perpP(tip), perpP(d)] as [V2, V2]; };
const tvX = (i: TvI): V2 => { const [c1, c2] = tvJ(i); return clP(addP(mulP(c1, i.w[0]), mulP(c2, i.w[1]))); };
const toolVel = defineProbe<TvI, V2>({
  id: 'control.workspace-coordinates/tool-velocity', concept: 'control.workspace-coordinates', pattern: 'place-vector', prompt: 'Draw the tool velocity ẋ = Jθ̇.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const e = r.pick([[2, 0], [2, 1], [1, 2], [2, -1]] as [number, number][]), d = r.pick([[1, 1], [0, 2], [1, -1], [2, 0], [1, 2], [-1, 1]] as [number, number][]);
      const w: [number, number] = [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1])], i = { e, d, w }, tip = addP(e, d), x = addP(tip, tvX(i));
      if (lenP(tvX(i)) >= 1 && lenP(tvX(i)) <= 3.5 && x[0] > TV_V[0] + 0.4 && x[0] < 4.2 && x[1] > TV_V[1] + 0.4 && x[1] < TV_V[3] - 0.4 && tip[0] > 0.5) return i;
    }
  },
  scene: (i) => { const tip = addP(i.e, i.d), [c1, c2] = tvJ(i); return scene2(TV_V, grid(1, 1), armE([[0, 0], i.e, tip]),
    txt([6, 3.9], 'J =', 'given', 18), mat([6.5, 4.3], [[c1[0], c2[0]], [c1[1], c2[1]]], 'given', 30),
    txt([6, 1.6], 'θ̇ =', 'accent', 18), mat([6.5, 2.0], [[i.w[0]], [i.w[1]]], 'accent', 30)); },
  widget: (i) => ({ k: 'vector', from: addP(i.e, i.d), snap: 0.5 }),
  truth: (i) => addP(addP(i.e, i.d), tvX(i)),
  reveal: (i) => [truthArrow(addP(i.e, i.d), addP(addP(i.e, i.d), tvX(i)), 'ẋ')],
  hints: (i) => {
    const tip = addP(i.e, i.d), [c1, c2] = tvJ(i);
    return [
      [box([7.4, 3.6], 2.4, 1.6), ring(tip, 0.35)],
      [arr(tip, addP(tip, c1), 'hint', 'col 1'), arr(tip, addP(tip, c2), 'hint', 'col 2')],
      [arr(tip, addP(tip, mulP(c1, i.w[0])), 'hint', `${n(i.w[0])} × col 1`)],
      [arr(tip, addP(tip, mulP(c2, i.w[1])), 'hint', `${n(i.w[1])} × col 2`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const tip = addP(i.e, i.d), [c1, c2] = tvJ(i), x = addP(tip, [c1[0] * i.w[0] + c1[1] * i.w[1], c2[0] * i.w[0] + c2[1] * i.w[1]]); return dst(p, x) < 0.3; }, hint: (i) => [note([6, -2.8], 'use columns, not rows')] },
  ],
});
push(scaraPick, toolVel);

// ═════════════ control.workspace-dynamics ═════════════
/** Tool acceleration per unit force, J M⁻¹ Jᵀ, for the book's two-link arm (l = 1) at q (deg). */
const accA = (q1: number, q2: number) => { const J = planarJacobian([1, 1], [q1 * D, q2 * D]); return mul(mul(J, inv(M2([q1 * D, q2 * D]))!), transpose(J)); };
const WD_V: Box = [-1.0, -1.1, 3.0, 2.6];
interface AeI { q1: number; q2: number; kinds: string[]; answer: number }
const aeEll = (i: AeI, k: string): V2[] => {
  const { big, small, vBig } = sym2Eig(accA(i.q1, i.q2)), tip = fk([1, 1], [i.q1, i.q2]).tip, A = 0.9, B = Math.max(0.1, (A * small) / big);
  return k === 'right' ? ellPts(tip, A, B, vBig) : k === 'turned' ? ellPts(tip, A, B, perpP(vBig)) : k === 'tilted' ? ellPts(tip, A, B, addP(vBig, perpP(vBig))) : ellPts(tip, 0.55, 0.55, [1, 0]);
};
const accEll = defineProbe<AeI, number>({
  id: 'control.workspace-dynamics/accel-ellipse', concept: 'control.workspace-dynamics', pattern: 'pick-picture', prompt: 'Which ellipse shows the tool accelerations?', difficulty: 3,
  generate: (r) => { const s = shuffled(r, 'right', ['turned', 'tilted', 'circle']); return { q1: r.pick([0, 20, 40]), q2: r.pick([35, 50, 120, 135]), kinds: s.options, answer: s.answer }; },
  scene: (i) => { const { pts, tip } = fk([1, 1], [i.q1, i.q2]); return scene2(WD_V, grid(0.5), armE(pts),
    ...[0, 45, 90, 135, 180, 225, 270, 315].map((a) => arr(tip, addP(tip, mulP(u(a), 0.4)), 'accent', undefined, 1.8)),
    txt([1.9, 2.35], '|F| = 1 all ways', 'accent', 15), txt([1.9, -0.8], 'ẍ = J M⁻¹ Jᵀ F', 'given', 16), txt([-0.3, -0.8], 'arm at rest', 'fixed', 13)); },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2(WD_V, grid(0.5), armE(fk([1, 1], [i.q1, i.q2]).pts), poly(aeEll(i, k), 'accent', 2.5, false, true))) }),
  truth: (i) => i.answer,
  reveal: (i) => [poly(aeEll(i, 'right'), 'truth', 3, false, true)],
  hints: (i) => {
    const { pts, tip } = fk([1, 1], [i.q1, i.q2]), A = accA(i.q1, i.q2), rad = unitP(tip), a = [A[0]![0]! * rad[0] + A[0]![1]! * rad[1], A[1]![0]! * rad[0] + A[1]![1]! * rad[1]] as V2;
    const tn = perpP(rad), b = [A[0]![0]! * tn[0] + A[0]![1]! * tn[1], A[1]![0]! * tn[0] + A[1]![1]! * tn[1]] as V2, s = 0.5 / Math.max(lenP(a), lenP(b));
    void pts;
    return [
      [ring(tip, 0.3), note([1.9, -0.25], 'push the tip', 14)],
      [note([1.9, 0.3], 'radial: hard', 14)],
      [arr(tip, addP(tip, mulP(a, s)), 'hint', 'F radial'), arr(tip, addP(tip, mulP(b, s)), 'hint', 'F across')],
      [seg([0, 0], mulP(tip, 1.2), 'hint', 1.5, true), note([0.4, 1.9], 'long axis across', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'circle', hint: () => [note([1.9, 0.9], 'the arm isn’t equally heavy')] },
    { test: (p, i) => i.kinds[p] === 'turned', hint: () => [note([1.9, 0.9], 'radial pushes move little')] },
  ],
});

interface HdI { q1: number; q2: number }
const hdTruth = ({ q1, q2 }: HdI) => angOf(sym2Eig(accA(q1, q2)).vSmall);
const heavyDir = defineProbe<HdI, number>({
  id: 'control.workspace-dynamics/heaviest-direction', concept: 'control.workspace-dynamics', pattern: 'set-angle', prompt: 'Turn the line to the heaviest direction.', difficulty: 3,
  generate: (r) => ({ q1: r.pick([0, 20, 40, 60]), q2: r.pick([25, 35, 45, 60]) }),
  scene: (i) => { const { pts } = fk([1, 1], [i.q1, i.q2]); return scene2(WD_V, grid(0.5), armE(pts), txt([1.9, 2.35], 'heavy: least ẍ per F', 'given', 15), txt([1.9, -0.8], 'ẍ = J M⁻¹ Jᵀ F', 'given', 16), txt([-0.3, -0.8], 'arm at rest', 'fixed', 13)); },
  widget: (i) => ({ k: 'angle', center: fk([1, 1], [i.q1, i.q2]).tip, radius: 0.8, start: angOf(sym2Eig(accA(i.q1, i.q2)).vBig) * D }),
  truth: (i) => hdTruth(i) * D,
  judge: (p, i) => { const e = lineDiff(p / D, hdTruth(i)); return { ok: e <= 15, err: e * D }; },
  reveal: (i) => { const tip = fk([1, 1], [i.q1, i.q2]).tip, d = u(hdTruth(i)); return [seg(addP(tip, mulP(d, -0.9)), addP(tip, mulP(d, 0.9)), 'truth', 4), truthText(addP(tip, mulP(d, 1.15)), 'heaviest', 14)]; },
  hints: (i) => {
    const tip = fk([1, 1], [i.q1, i.q2]).tip, A = accA(i.q1, i.q2), t = hdTruth(i);
    const resp = (a: number): V2 => { const f = u(a); return [A[0]![0]! * f[0] + A[0]![1]! * f[1], A[1]![0]! * f[0] + A[1]![1]! * f[1]]; };
    const mx = Math.max(...[0, 45, 90, 135].map((a) => lenP(resp(a))));
    return [
      [ring(tip, 0.3)],
      [note([1.9, 1.8], 'stretched arm: radial', 14)],
      [arcE(tip, 0.6, t - 30, t + 30, 'hint'), arcE(tip, 0.6, t + 150, t + 210, 'hint')],
      [0, 45, 90, 135].map((a): El2 => arr(tip, addP(tip, mulP(resp(a), 0.7 / mx)), 'hint')),
    ];
  },
  misconceptions: [
    { test: (p, i) => lineDiff(p / D, hdTruth(i) + 90) < 20, hint: () => [note([1.9, 1.3], 'that way is lightest')] },
  ],
});
// Joint torques → the one tool force with the same effect: Jᵀ F = τ, so F = J⁻ᵀ τ (Ñ = J⁻ᵀ N for gravity).
interface TgI { q1: number; q2: number; grav: boolean; t: [number, number] }
const TG_S = 1.5, TG_V: Box = [-3.4, -2.6, 9.4, 5.2];
const tgPts = (i: TgI) => fk([1, 1], [i.q1, i.q2]).pts;
const tgDraw = (i: TgI) => tgPts(i).map((p) => mulP(p, TG_S) as V2);
/** Columns of J (l = 1): moment arm of a tip force about each joint, turned 90°. */
const tgCols = (i: TgI) => colsOf(tgPts(i)) as [V2, V2];
const tgF = (i: TgI): V2 => { const [c1, c2] = tgCols(i), det = c1[0] * c2[1] - c1[1] * c2[0]; return clP([(i.t[0] * c2[1] - i.t[1] * c1[1]) / det, (c1[0] * i.t[1] - c2[0] * i.t[0]) / det]); };
const tgTip = (i: TgI) => tgDraw(i)[2]!;
const tgSym = (i: TgI) => (i.grav ? 'N' : 'τ');
/** The F's with col·F = τ: a line through the F-plane drawn from the tip. */
const tgLine = (i: TgI, k: 0 | 1, role: Role, dash = true): El2 => {
  const c = tgCols(i)[k]!, L2 = dotP(c, c), base = addP(tgTip(i), mulP(c, i.t[k] / L2)), d = unitP(perpP(c));
  return seg(clP(addP(base, mulP(d, -3.2))), clP(addP(base, mulP(d, 3.2))), role, 1.5, dash);
};
const toolGravity = defineProbe<TgI, V2>({
  id: 'control.workspace-dynamics/tool-gravity', concept: 'control.workspace-dynamics', pattern: 'place-vector', prompt: 'Draw the tool force for these joint torques.', difficulty: 3,
  promptFor: (i) => (i.grav ? 'Draw the tool force that holds the arm.' : 'Draw the tool force equal to these torques.'),
  generate: (r) => {
    for (;;) {
      const q1 = r.pick([20, 30, 45, 60]), q2 = r.pick([60, 75, 90, 105, 120]), grav = r() < 0.5;
      const N = twoLinkN({ ...twoLinkDefault, g: 1 }, [q1 * D, q2 * D]);
      const t: [number, number] = grav ? [Math.round(N[0]! * 10) / 10, Math.round(N[1]! * 10) / 10] : [r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), r.pick([-1, -0.5, 0.5, 1])];
      const i: TgI = { q1, q2, grav, t }, F = tgF(i), end = addP(tgTip(i), F);
      if (t.some((x) => x === 0) || lenP(F) < 0.8 || lenP(F) > 2.8) continue;
      if (end[0] < TG_V[0] + 0.5 || end[0] > 6 || end[1] < TG_V[1] + 0.5 || end[1] > TG_V[3] - 0.5) continue;
      return i;
    }
  },
  scene: (i) => { const [b, e, tip] = tgDraw(i); return scene2(TG_V, grid(1, 1), armE([b!, e!, tip!]),
    ...torqueCurl(b!, i.t[0], 'accent', 0.5), txt(addP(b!, [0, -0.85]), `${tgSym(i)}₁ = ${n(i.t[0])}`, 'accent', 15),
    ...torqueCurl(e!, i.t[1], 'accent', 0.45), txt(addP(e!, [0, 0.8]), `${tgSym(i)}₂ = ${n(i.t[1])}`, 'accent', 15),
    txt([7.8, 4.6], i.grav ? 'gravity torques' : 'motor torques', 'given', 15), txt([7.8, 3.95], `${tgSym(i)} = Jᵀ F`, 'given', 17),
    txt([7.8, 3.3], 'l₁ = l₂ = 1', 'given', 14)); },
  widget: (i) => ({ k: 'vector', from: tgTip(i), start: addP(tgTip(i), [0.6, -0.9]), snap: 0.1 }),
  truth: (i) => clP(addP(tgTip(i), tgF(i))),
  tolerance: 0.2,
  // the joint moments of the dragged force, beside the torques it must equal
  live: (i, p) => { const F = subP(p, tgTip(i)), [c1, c2] = tgCols(i); return [txt([7.8, 2.2], `F gives (${n(dotP(c1, F), 1)}, ${n(dotP(c2, F), 1)})`, 'pred', 14), txt([7.8, 1.6], `need (${n(i.t[0])}, ${n(i.t[1])})`, 'given', 14)]; },
  reveal: (i) => [truthArrow(tgTip(i), addP(tgTip(i), tgF(i)), i.grav ? 'Ñ' : 'F'), tgLine(i, 0, 'fixed'), tgLine(i, 1, 'fixed'), truthText([7.8, 0.6], `F = J⁻ᵀ${tgSym(i)}`, 17)],
  hints: (i) => { const [b, e, tip] = tgDraw(i), [c1, c2] = tgCols(i); return [
    [ring(b!, 0.4), ring(e!, 0.4)],
    [note([7.8, -0.4], `${tgSym(i)} = Jᵀ F: solve F`, 14)],
    [arr(tip!, addP(tip!, c1), 'hint', 'col 1'), arr(tip!, addP(tip!, c2), 'hint', 'col 2'), note([7.8, -1.0], 'colᵢ · F = torque', 14)],
    [tgLine(i, 0, 'hint'), tgLine(i, 1, 'hint'), note([7.8, -1.6], 'lines cross at F', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => { const [c1, c2] = tgCols(i), F = subP(p, tgTip(i)); return dst(F, [c1[0] * i.t[0] + c2[0] * i.t[1], c1[1] * i.t[0] + c2[1] * i.t[1]]) < 0.25 || dst(F, [c1[0] * i.t[0] + c1[1] * i.t[1], c2[0] * i.t[0] + c2[1] * i.t[1]]) < 0.25; }, hint: () => [note([7.8, -2.3], 'invert Jᵀ, don’t multiply')] },
  ],
});
push(accEll, heavyDir, toolGravity);

// ═════════════ control.workspace-structure ═════════════
const WS_TRUE = ['M̃ = M̃ᵀ', 'M̃ positive definite', 'dM̃/dt − 2C̃ skew'], WS_FALSE = ['M̃ diagonal', 'M̃ constant', 'M̃ = M', 'C̃ = 0'];
const wsPick = defineProbe<{ cards: string[]; good: number[] }, number[]>({
  id: 'control.workspace-structure/pick-properties', concept: 'control.workspace-structure', pattern: 'pick-picture', prompt: 'Pick every property M̃ and C̃ keep.', difficulty: 3,
  generate: (r) => {
    const k = r.int(1, 3), t = r.shuffle([...WS_TRUE]).slice(0, k), f = r.shuffle([...WS_FALSE]).slice(0, 4 - k), cards = r.shuffle([...t, ...f]);
    return { cards, good: cards.map((c, j) => (WS_TRUE.includes(c) ? j : -1)).filter((j) => j >= 0) };
  },
  scene: () => scene2([-5, -3, 5, 3], txt([0, 2.2], 'M̃ = J⁻ᵀ M J⁻¹', 'accent', 24), txt([0, 1.0], 'joint space:', 'given', 16),
    txt([0, 0.2], 'M = Mᵀ > 0', 'given', 18), txt([0, -0.6], 'Ṁ − 2C skew', 'given', 18), txt([0, -1.9], 'ẋ = J θ̇', 'given', 16)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(c, 22)) }),
  truth: ({ good }) => good,
  reveal: ({ good }) => [truthText([0, -2.6], `${good.length} survive`, 18)],
  hints: () => [
    [box([0, 2.2], 4.4, 0.8)],
    [note([3.6, 1.2], '(AᵀMA)ᵀ = AᵀMA', 14)],
    [note([3.6, 0.2], 'ẋᵀM̃ẋ = θ̇ᵀMθ̇ > 0', 14)],
    [note([-3.6, 0.2], 'M̃ moves with θ', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => WS_FALSE.includes(cards[j]!)), hint: () => [note([-3.4, -1.2], 'J changes it a lot')] },
  ],
});

interface XeI { a: number; b: number; c: number; w: [number, number]; e: [number, number]; d: [number, number] }
const xeE = ({ a, b, c, w }: XeI) => cl(0.5 * (a * w[0] * w[0] + 2 * c * w[0] * w[1] + b * w[1] * w[1]));
const xEnergy = defineProbe<XeI, number>({
  id: 'control.workspace-structure/x-energy', concept: 'control.workspace-structure', pattern: 'set-value', prompt: 'Set the tool-space energy ½ẋᵀM̃ẋ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: XeI = { a: r.pick([2, 3, 4]), b: r.pick([1, 2]), c: r.pick([0, 1]), w: [r.pick([-1, 1, 2]), r.pick([-1, 1, 2])], e: r.pick([[2, 0], [2, 1], [1, 2]] as [number, number][]), d: r.pick([[1, 1], [0, 2], [1, -1]] as [number, number][]) };
      const x = tvX({ e: i.e, d: i.d, w: i.w }), tip = addP(i.e, i.d), z = addP(tip, x);
      if (xeE(i) > 0 && xeE(i) <= 10 && lenP(x) <= 3.5 && z[0] > -1.2 && z[0] < 4.5 && z[1] > -3.2 && z[1] < 4.2) return i;
    }
  },
  scene: (i) => { const tip = addP(i.e, i.d), x = tvX({ e: i.e, d: i.d, w: i.w }); return scene2([-1.5, -3.5, 8, 4.5], grid(1, 1), armE([[0, 0], i.e, tip]), arr(tip, addP(tip, x), 'accent', 'ẋ'),
    txt([6.2, 3.9], 'M =', 'given', 18), mat([6.7, 4.3], [[i.a, i.c], [i.c, i.b]], 'given', 30),
    txt([6.2, 1.6], 'θ̇ =', 'accent', 18), mat([6.7, 2.0], [[i.w[0]], [i.w[1]]], 'accent', 30), txt([6.6, -0.6], 'ẋ = J θ̇', 'given', 16)); },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, display: 'slider' }),
  truth: (i) => xeE(i),
  reveal: (i) => [truthText([6.6, -1.6], `½θ̇ᵀMθ̇ = ${n(xeE(i))}`, 17)],
  hints: (i) => [
    [box([7.3, 3.3], 2.6, 1.8), box([7.0, 1.4], 2.0, 1.4)],
    [note([6.6, -1.6], 'same motion, energy', 14)],
    [note([6.6, -2.3], '½ẋᵀM̃ẋ = ½θ̇ᵀMθ̇', 14)],
    [note([6.6, -3.0], `Mθ̇ = (${n(i.a * i.w[0] + i.c * i.w[1])}, ${n(i.c * i.w[0] + i.b * i.w[1])})`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => { const x = tvX({ e: i.e, d: i.d, w: i.w }); return Math.abs(p - 0.5 * dotP(x, x)) < 0.3 && Math.abs(xeE(i) - 0.5 * dotP(x, x)) > 0.6; }, hint: () => [note([3, -2.8], 'M̃ isn’t the identity')] },
    { test: (p, i) => Math.abs(p - 2 * xeE(i)) < 0.3, hint: () => [note([3, -2.8], 'don’t forget the ½')] },
  ],
});
push(wsPick, xEnergy);

// ═════════════ control.workspace-computed-torque ═════════════
const segDist0 = (a: V2, b: V2) => { const d = subP(b, a), t = clamp(-dotP(a, d) / dotP(d, d), 0, 1); return lenP(addP(a, mulP(d, t))); };
const wcGen = (r: { pick: <T>(x: readonly T[]) => T }): JsI => { for (;;) { const i = jsGen(r); if (segDist0(jsTip(i.q0), jsTip(i.q1)) >= 0.7) return i; } };
const wcHalf = defineProbe<JsI, V2>({
  id: 'control.workspace-computed-torque/halfway-tool', concept: 'control.workspace-computed-torque', pattern: 'place-point', prompt: 'Workspace control: where is the tool halfway?', difficulty: 2,
  generate: (r) => wcGen(r),
  scene: (i) => scene2(JS_V, grid(1, 1), armE(fk(JS_L, i.q0).pts), pt(jsTip(i.q1), 'accent', 'goal', 8),
    txt([1.4, 3.85], 'ë + K_v ė + K_p e = 0', 'given', 17), txt([1.4, 3.3], 'e = x − x_d (vector)', 'given', 14), txt([-2.0, 3.85], 'tool: equal gains', 'given', 13)),
  widget: (i) => ({ k: 'point', start: jsTip(i.q0), snap: 0.1 }),
  truth: (i) => { const a = jsTip(i.q0), b = jsTip(i.q1); return clP([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]); },
  tolerance: 0.2,
  reveal: (i) => { const a = jsTip(i.q0), b = jsTip(i.q1); return [seg(a, b, 'truth', 2.5, true), truthPoint(clP([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]), 'halfway')]; },
  hints: (i) => { const a = jsTip(i.q0), b = jsTip(i.q1); return [
    [ring(a, 0.35), ring(b, 0.35)],
    [nudge(a, addP(a, mulP(unitP(subP(b, a)), 0.9)), 'e shrinks along itself')],
    [seg(a, b, 'hint', 1.5, true)],
    [note([1.4, -0.7], 'half of e left', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => dst(p, jsMid(i)) < 0.25, hint: () => [note([1.4, -0.7], 'that’s joint-space control')] },
  ],
});

interface JpI extends JsI { lo: number; hi: number }
const jpPath = memo(({ q0, q1 }: JsI) => { const a = jsTip(q0), b = jsTip(q1); return Array.from({ length: 81 }, (_, k) => { const p = addP(a, mulP(subP(b, a), k / 80)); const q = elbows(JS_L[0]!, JS_L[1]!, p)!; const e = q[0]!; const t1 = angOf(e), t2 = wrapD(angOf(subP(p, e)) - t1); return [t1, t2] as V2; }); });
const jpAt = (i: JsI) => (t1: number) => { const ps = [...jpPath(i)].sort((x, y) => x[0] - y[0]); for (let k = 0; k < ps.length - 1; k++) if (t1 <= ps[k + 1]![0]) { const [a, b] = [ps[k]!, ps[k + 1]!], s = (t1 - a[0]) / (b[0] - a[0] || 1); return a[1] + (b[1] - a[1]) * s; } return ps[ps.length - 1]![1]; };
const jpPlot = memo((i: JpI) => mkPlot(Math.min(i.q0[0], i.q1[0]), Math.max(i.q0[0], i.q1[0]), i.lo, i.hi, 6));
const jointPath = defineProbe<JpI, number[]>({
  id: 'control.workspace-computed-torque/joint-path', concept: 'control.workspace-computed-torque', pattern: 'sketch-curve', prompt: 'Straight tool step: sketch θ₂ against θ₁.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i = wcGen(r), ps = jpPath(i), mono = ps.every((p, k) => k === 0 || Math.sign(p[0] - ps[k - 1]![0]) === Math.sign(i.q1[0] - i.q0[0]));
      const ys = ps.map((p) => p[1]), lo = Math.floor((Math.min(...ys) - 15) / 15) * 15, hi = Math.ceil((Math.max(...ys) + 15) / 15) * 15;
      if (mono && Math.abs(i.q1[0] - i.q0[0]) >= 30 && ps.every((p) => p[1] > 0)) return { ...i, lo, hi };
    }
  },
  scene: (i) => {
    const p = jpPlot(i), base: V2 = [14, 1.0], s = 0.75, A = jsTip(i.q0), B = jsTip(i.q1);
    return scene2([-1.7, -1.6, 17.5, 7.2], ...axesP(p, 'θ₁', 'θ₂', intTicks(i.lo, i.hi, 30).filter((v) => v > i.lo), intTicks(p.x0, p.x1, 15), (v) => `${n(v)}°`, (v) => `${n(v)}°`),
      pt(p.P(i.q0[0], i.q0[1]), 'given', 'start', 8), pt(p.P(i.q1[0], i.q1[1]), 'accent', 'goal', 8),
      armE(fk(JS_L.map((l) => l * s), i.q0, base).pts, 'given', { opacity: 0.6 }), seg(addP(base, mulP(A, s)), addP(base, mulP(B, s)), 'accent', 2.5, true),
      txt([14.4, 4.6], 'tool: straight', 'accent', 15), txt([14.4, 5.2], 'tool: equal gains', 'given', 14));
  },
  widget: (i) => skW(jpPlot(i), jpPlot(i).x0, jpPlot(i).x1, 25),
  truth: (i) => skT(jpPlot(i), jpAt(i), jpPlot(i).x0, jpPlot(i).x1, 25),
  reveal: (i) => curveP(jpPlot(i), jpAt(i), jpPlot(i).x0, jpPlot(i).x1, 'truth', 3),
  hints: (i) => {
    const p = jpPlot(i), mid = jpPath(i)[40]!;
    return [
      [ring(p.P(i.q0[0], i.q0[1]), 0.4), ring(p.P(i.q1[0], i.q1[1]), 0.4)],
      [seg(p.P(i.q0[0], i.q0[1]), p.P(i.q1[0], i.q1[1]), 'hint', 1.5, true), note(p.P((i.q0[0] + i.q1[0]) / 2, (i.q0[1] + i.q1[1]) / 2 + (i.hi - i.lo) * 0.12), 'not this line', 14)],
      [note([5, 6.6], 'IK along line', 14)],
      [mark(p.P(mid[0], mid[1]), 'tool halfway')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rmsA(p, skT(jpPlot(i), (t) => i.q0[1] + ((i.q1[1] - i.q0[1]) * (t - i.q0[0])) / (i.q1[0] - i.q0[0]), jpPlot(i).x0, jpPlot(i).x1, 25)) < 0.3, hint: () => [note([5, 6.0], 'straight tool, curved joints')] },
  ],
});

const KS = [{ ts: 1, l: '1 s' }, { ts: 2, l: '2 s' }, { ts: 0.8, l: '0.8 s' }, { ts: 4 / 3, l: '1⅓ s' }];
const KS_P = mkPlot(0, 3, -0.2, 1.2);
const kpSettle = defineProbe<{ k: number }, number>({
  id: 'control.workspace-computed-torque/settle-gain', concept: 'control.workspace-computed-torque', pattern: 'set-value', prompt: 'Set K_p so the tool settles in time.', difficulty: 2,
  generate: (r) => ({ k: r.int(0, 3) }),
  scene: ({ k }) => { const { ts, l } = KS[k]!, w = 4 / ts; return scene2(KS_P.view, ...axesP(KS_P, 't', '‖e‖', [1], [0.5, 1, 1.5, 2, 2.5, 3]),
    ...curveP(KS_P, (t) => (1 + w * t) * Math.exp(-w * t), 0, 3, 'given', 2.5, true), seg(KS_P.P(ts, -0.15), KS_P.P(ts, 1.1), 'accent', 2, true),
    txt(KS_P.P(ts + 0.1, 1.15), `settle in ${l}`, 'accent', 16),
    txt([7.2, 3.4], 'K_v = 2√K_p', 'given', 16), txt([7.2, 2.8], 'settle ≈ 4/ω_n', 'given', 16)); },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, display: 'slider' }),
  truth: ({ k }) => Math.round(16 / KS[k]!.ts ** 2),
  reveal: ({ k }) => [truthText([7.2, 1.6], `K_p = ${Math.round(16 / KS[k]!.ts ** 2)}`, 20)],
  hints: ({ k }) => [
    [box([7.2, 3.1], 3.4, 1.3)],
    [note([7.2, 1.6], 'ω_n = √K_p', 15)],
    [note([7.2, 1.0], `ω_n = 4/${n(KS[k]!.ts)}`, 15)],
    [note([7.2, 0.4], `ω_n = ${n(4 / KS[k]!.ts)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => Math.abs(p - 4 / KS[k]!.ts) < 0.6, hint: () => [note([3, 2.0], 'K_p is ω_n squared')] },
  ],
});
// Underdamped workspace step: e(t) = s(t)·e(0) keeps its direction, so the tool overshoots along the same line.
type OvKind = 'over' | 'stop' | 'curved' | 'side';
interface OvI extends JsI { kp: number; kv: number; kinds: OvKind[]; answer: number }
/** A card view fitted around the points (with padding), widened to a card's aspect so small overshoots stay visible. */
const fitBox = (pts: readonly V2[], pad = 0.35, asp = 1.85): Box => {
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  let x0 = Math.min(...xs) - pad, x1 = Math.max(...xs) + pad, y0 = Math.min(...ys) - pad, y1 = Math.max(...ys) + pad;
  const w = x1 - x0, h = y1 - y0;
  if (w / h < asp) { const d = (h * asp - w) / 2; x0 -= d; x1 += d; } else { const d = (w / asp - h) / 2; y0 -= d; y1 += d; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
};
/** The deepest overshoot point, its label pushed away from the goal. */
const ovMark = (p: V2, goal: V2): El2[] => { const d = subP(p, goal), k = lenP(d) > 1e-6 ? mulP(unitP(d), 0.55) : [0, -0.4] as V2; return [truthPoint(p), truthText(addP(p, k), 'overshoot', 14)]; };
const OV_GAINS: [number, number][] = [[4, 1.2], [9, 1.8], [4, 1.6], [9, 3], [4, 4], [9, 6], [1, 2]];
const ovZ = (i: { kp: number; kv: number }) => i.kv / (2 * Math.sqrt(i.kp));
const ovS = memo(({ kp, kv }: { kp: number; kv: number }) => so2(kv, kp, 1, 0, 12 / Math.sqrt(kp) + 0.5));
/** s(t) for the card: the instance's own when its damping matches the card, else the same K_p with the other damping. */
const ovSf = (i: OvI, under: boolean) => { const own = ovZ(i) < 1; const kv = own === under ? i.kv : under ? 0.6 * Math.sqrt(i.kp) : 2 * Math.sqrt(i.kp); const f = ovS({ kp: i.kp, kv }); return (t: number) => f(t)[0]!; };
const ovPath = (i: OvI, k: OvKind): V2[] => {
  const a = jsTip(i.q0), b = jsTip(i.q1), e0 = subP(a, b), nn = mulP(unitP(perpP(e0)), lenP(e0)), s = ovSf(i, k !== 'stop'), T = 12 / Math.sqrt(i.kp);
  return Array.from({ length: 81 }, (_, j) => {
    const v = s((T * j) / 80);
    if (k === 'curved') return clP(addP(addP(b, mulP(e0, v)), mulP(nn, 1.2 * v * (1 - v))));
    if (k === 'side') return clP(addP(addP(b, mulP(e0, Math.max(v, 0))), mulP(nn, -Math.min(v, 0))));
    return clP(addP(b, mulP(e0, v)));
  });
};
const ovMin = (i: OvI) => { const s = ovSf(i, true), T = 12 / Math.sqrt(i.kp); return Math.min(...Array.from({ length: 161 }, (_, j) => s((T * j) / 160))); };
const overshootPath = defineProbe<OvI, number>({
  id: 'control.workspace-computed-torque/overshoot-path', concept: 'control.workspace-computed-torque', pattern: 'pick-picture', prompt: 'Workspace control step: which tool path?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const g = wcGen(r), [kp, kv] = r.pick(OV_GAINS), s = shuffled<OvKind>(r, 'over', ['stop', 'curved', 'side']);
      const i: OvI = { ...g, kp, kv, kinds: s.options, answer: 0 };
      i.answer = i.kinds.indexOf(ovZ(i) < 1 ? 'over' : 'stop');
      const pts = (['over', 'curved', 'side'] as OvKind[]).flatMap((k) => ovPath(i, k));
      if (pts.every((p) => p[0] > JS_V[0] + 0.2 && p[0] < JS_V[2] - 0.2 && p[1] > JS_V[1] + 0.2 && p[1] < JS_V[3] - 0.2)) return i;
    }
  },
  scene: (i) => scene2(JS_V, grid(1, 1), armE(fk(JS_L, i.q0).pts), pt(jsTip(i.q0), 'given', 'start', 7), pt(jsTip(i.q1), 'accent', 'goal', 8),
    txt([1.4, 3.85], 'ë + K_v ė + K_p e = 0', 'given', 17), txt([1.4, 3.3], `K_p = ${n(i.kp)}, K_v = ${n(i.kv)}`, 'accent', 15), txt([-2.0, 3.85], 'tool: equal gains', 'given', 13)),
  widget: (i) => { const v = fitBox([...i.kinds.flatMap((k) => ovPath(i, k)), jsTip(i.q0), jsTip(i.q1)]); return { k: 'choice', options: i.kinds.map((k) => scene2(v, grid(1), circ(jsTip(i.q1), 0.12, 'fixed'), pt(jsTip(i.q0), 'given', undefined, 6), poly(ovPath(i, k), 'accent', 3), pt(jsTip(i.q1), 'given', undefined, 5))) }; },
  truth: (i) => i.answer,
  reveal: (i) => { const a = jsTip(i.q0), b = jsTip(i.q1), m = ovMin(i), under = ovZ(i) < 1; return [poly(ovPath(i, under ? 'over' : 'stop'), 'truth', 3),
    ...(under ? ovMark(clP(addP(b, mulP(subP(a, b), m))), b) : [truthText([1.4, -0.5], 'stops on goal', 15)])]; },
  hints: (i) => { const a = jsTip(i.q0), b = jsTip(i.q1), d = unitP(subP(b, a)); return [
    [ring(b, 0.35), box([1.4, 3.3], 4.2, 0.6)],
    [nudge(a, addP(a, mulP(d, 0.9)), 'e shrinks along itself')],
    [seg(addP(a, mulP(d, -0.3)), addP(b, mulP(d, 1.6)), 'hint', 1.5, true)],
    [note([1.4, -0.85], ovZ(i) < 1 ? `ζ = ${n(ovZ(i))}: overshoots` : `ζ = ${n(ovZ(i))}: no overshoot`, 15)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'curved', hint: () => [note([1.4, 2.7], 'error stays along e(0)')] },
    { test: (p, i) => i.kinds[p] === 'side', hint: () => [note([1.4, 2.7], 'overshoot stays on the line')] },
    { test: (p, i) => ovZ(i) < 1 && i.kinds[p] === 'stop', hint: () => [note([1.4, 2.7], 'light damping overshoots')] },
    { test: (p, i) => ovZ(i) >= 1 && i.kinds[p] === 'over', hint: () => [note([1.4, 2.7], 'ζ ≥ 1: no overshoot')] },
  ],
});

// Which pieces does each route need? Workspace control never inverts f; joint control must, at every instant.
const NB_BLOCKS = ['x = f(θ)', 'τ = JᵀF', 'θ_d = f⁻¹(x_d)', 'e = θ − θ_d', 'e = x − x_d'];
const NB_NEED = { ws: [0, 1, 4], joint: [2, 3] } as const;
interface NbI { ws: boolean; order: number[]; q: [number, number] }
const nbCard = (s: string): Scene2 => scene2([-2.2, -1, 2.2, 1], poly([[-1.9, -0.6], [1.9, -0.6], [1.9, 0.6], [-1.9, 0.6]], 'fixed', 2, false, true), txt([0, 0], s, 'given', 20));
const neededBlocks = defineProbe<NbI, number[]>({
  id: 'control.workspace-computed-torque/needed-blocks', concept: 'control.workspace-computed-torque', pattern: 'pick-picture', prompt: 'Pick every block this controller needs.', difficulty: 3,
  generate: (r) => ({ ws: r() < 0.55, order: r.shuffle([0, 1, 2, 3, 4]), q: [r.pick([20, 30, 40]), r.pick([70, 90, 110])] }),
  scene: (i) => {
    const pts = fk([1.6, 1.4], i.q).pts, tip = pts[2]!, end = addP(tip, [1.6, 0.9]);
    return scene2([-1.4, -1.4, 10.4, 4.4], grid(1), armE(pts), seg(tip, end, 'accent', 2.5, true), pt(end, 'accent', 'x_d(t)', 6),
      txt([7.4, 3.8], i.ws ? 'workspace control' : 'joint-space control', 'accent', 18),
      txt([7.4, 3.0], i.ws ? 'F = M̃(ẍ_d − K_v ė − K_p e) + C̃ẋ + Ñ' : 'τ = M(θ̈_d − K_v ė − K_p e) + Cθ̇ + N', 'given', 14),
      txt([7.4, 2.1], 'task: tool path', 'given', 15), txt([7.4, 1.5], 'sensors read θ', 'given', 15), txt([7.4, 0.9], 'motors take τ', 'given', 15));
  },
  widget: (i) => ({ k: 'pick', options: i.order.map((k) => nbCard(NB_BLOCKS[k]!)) }),
  truth: (i) => i.order.map((k, j) => ((NB_NEED[i.ws ? 'ws' : 'joint'] as readonly number[]).includes(k) ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => [truthText([7.4, -0.2], i.ws ? 'no f⁻¹ anywhere' : 'IK each instant', 17)],
  hints: (i) => { const tip = fk([1.6, 1.4], i.q).tip; return [
    [ring(addP(tip, [1.6, 0.9]), 0.35), box([7.4, 3.0], 6.4, 0.55)],
    [note([7.4, 0.2], 'e in x or θ?', 15)],
    [note([7.4, -0.4], i.ws ? 'θ → x needs f' : 'θ_d from x_d?', 15)],
    [note([7.4, -1.0], i.ws ? 'F → τ by Jᵀ' : 'IK each instant', 15)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.ws && p.some((j) => i.order[j] === 2), hint: () => [note([2.6, -0.9], 'no inverse kinematics needed')] },
    { test: (p, i) => i.ws && p.some((j) => i.order[j] === 3), hint: () => [note([2.6, -0.9], 'the error lives in x')] },
    { test: (p, i) => !i.ws && p.some((j) => i.order[j] === 1), hint: () => [note([2.6, -0.9], 'this law gives τ directly')] },
    { test: (p, i) => !i.ws && !p.some((j) => i.order[j] === 2), hint: () => [note([2.6, -0.9], 'θ_d must come from x_d')] },
  ],
});
push(wcHalf, jointPath, kpSettle, overshootPath, neededBlocks);

// joint-space twin of overshoot-path (control.joint-space-curved-path): the joints overshoot, so the tool overshoots along its arc
type JoKind = 'arc' | 'stop' | 'line' | 'mirror';
interface JoI extends JsI { kp: number; kv: number; kinds: JoKind[]; answer: number }
const joS = (i: JoI, under: boolean) => { const own = ovZ(i) < 1, kv = own === under ? i.kv : under ? 0.6 * Math.sqrt(i.kp) : 2 * Math.sqrt(i.kp), f = ovS({ kp: i.kp, kv }); return (t: number) => f(t)[0]!; };
const joQ = (i: JsI, v: number): [number, number] => [i.q1[0] + (i.q0[0] - i.q1[0]) * v, i.q1[1] + (i.q0[1] - i.q1[1]) * v];
const joPath = (i: JoI, k: JoKind): V2[] => {
  const a = jsTip(i.q0), b = jsTip(i.q1), d = unitP(subP(b, a)), s = joS(i, k !== 'stop'), T = 12 / Math.sqrt(i.kp);
  return Array.from({ length: 81 }, (_, j) => {
    const v = s((T * j) / 80), p = jsTip(joQ(i, v));
    if (k === 'line') return clP(addP(b, mulP(subP(a, b), v)));
    if (k === 'mirror') { const w = subP(p, a), along = mulP(d, dotP(w, d)); return clP(addP(a, subP(mulP(along, 2), w))); }
    return clP(p);
  });
};
const joMin = (i: JoI) => { const s = joS(i, true), T = 12 / Math.sqrt(i.kp); return Math.min(...Array.from({ length: 161 }, (_, j) => s((T * j) / 160))); };
const jointOvershoot = defineProbe<JoI, number>({
  id: 'control.joint-space-curved-path/overshoot-arc', concept: 'control.joint-space-curved-path', pattern: 'pick-picture', prompt: 'Joint-space step: which tool path?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const g = jsGen(r), [kp, kv] = r.pick(OV_GAINS), s = shuffled<JoKind>(r, 'arc', ['stop', 'line', 'mirror']);
      const i: JoI = { ...g, kp, kv, kinds: s.options, answer: 0 };
      i.answer = i.kinds.indexOf(ovZ(i) < 1 ? 'arc' : 'stop');
      const pts = (['arc', 'line', 'mirror'] as JoKind[]).flatMap((k) => joPath(i, k));
      if (pts.every((p) => p[0] > JS_V[0] + 0.2 && p[0] < JS_V[2] - 0.2 && p[1] > JS_V[1] + 0.2 && p[1] < JS_V[3] - 0.2)) return i;
    }
  },
  scene: (i) => scene2(JS_V, grid(1, 1), armE(fk(JS_L, i.q0).pts), armE(fk(JS_L, i.q1).pts, 'accent', { opacity: 0.45, dash: true }), pt(jsTip(i.q0), 'given', 'start', 7), pt(jsTip(i.q1), 'accent', 'goal', 8),
    txt([1.4, 3.85], 'joint error: ë + K_v ė + K_p e = 0', 'given', 15), txt([1.4, 3.3], `K_p = ${n(i.kp)}, K_v = ${n(i.kv)}`, 'accent', 15), txt([-2.0, 3.3], 'joints: equal gains', 'given', 13)),
  widget: (i) => { const v = fitBox([...i.kinds.flatMap((k) => joPath(i, k)), jsTip(i.q0), jsTip(i.q1)]); return { k: 'choice', options: i.kinds.map((k) => scene2(v, grid(1), circ(jsTip(i.q1), 0.12, 'fixed'), pt(jsTip(i.q0), 'given', undefined, 6), poly(joPath(i, k), 'accent', 3), pt(jsTip(i.q1), 'given', undefined, 5))) }; },
  truth: (i) => i.answer,
  reveal: (i) => { const m = joMin(i), under = ovZ(i) < 1; return [poly(joPath(i, under ? 'arc' : 'stop'), 'truth', 3),
    ...(under ? ovMark(jsTip(joQ(i, m)), jsTip(i.q1)) : [truthText([1.4, -0.5], 'stops on goal', 15)])]; },
  hints: (i) => [
    [ring(jsTip(i.q1), 0.35), box([1.4, 3.3], 4.2, 0.6)],
    [note([-2.0, 2.75], `ζ = ${n(ovZ(i))}`, 15)],
    [poly(Array.from({ length: 31 }, (_, j) => jsTip(joQ(i, 1.1 - (1.6 * j) / 30))), 'hint', 1.5, true), note([-2.0, 2.25], 'θ moves on a line', 14)],
    [note([1.4, -0.85], ovZ(i) < 1 ? 'overshoots along arc' : 'no overshoot', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'line', hint: () => [note([1.4, 2.7], 'joints step evenly: arc')] },
    { test: (p, i) => i.kinds[p] === 'mirror', hint: () => [note([1.4, 2.7], 'bulges the other way')] },
    { test: (p, i) => ovZ(i) < 1 && i.kinds[p] === 'stop', hint: () => [note([1.4, 2.7], 'light damping overshoots')] },
    { test: (p, i) => ovZ(i) >= 1 && i.kinds[p] === 'arc', hint: () => [note([1.4, 2.7], 'ζ ≥ 1: no overshoot')] },
  ],
});
push(jointOvershoot);

// ═════════════ control.workspace-singular-inertia ═════════════
const mr = (t2: number) => { const tip = fk([1, 1], [0, t2]).tip, A = accA(0, t2), r = unitP(tip); return 1 / (r[0] * (A[0]![0]! * r[0] + A[0]![1]! * r[1]) + r[1] * (A[1]![0]! * r[0] + A[1]![1]! * r[1])); };
const MR_P = mkPlot(4, 90, 0, 6, 6);
const radialMass = defineProbe<{ s: number }, number[]>({
  id: 'control.workspace-singular-inertia/radial-mass', concept: 'control.workspace-singular-inertia', pattern: 'sketch-curve', prompt: 'Sketch the radial effective mass vs θ₂.', difficulty: 3,
  generate: (r) => ({ s: r.int(0, 2) }),
  scene: ({ s }) => scene2([-1.7, -1.6, 11.2, 9.0], ...axesP(MR_P, 'θ₂', 'm_r', [1, 2, 3, 4, 5], [10, 30, 50, 70, 90], n, (v) => `${n(v)}°`),
    pt(MR_P.P(90, mr(90 * D)), 'accent', `m_r = ${n(mr(90 * D))}`, 7),
    armE(fk([0.7, 0.7], [0, 90], [MR_P.X(82), 7.3]).pts, 'given', { opacity: 0.7 }), armE(fk([0.7, 0.7], [0, 8], [MR_P.X(10), 7.3]).pts, 'given', { opacity: 0.7 }),
    arr([MR_P.X(68), 7.6], [MR_P.X(36), 7.6], 'fixed', 'stretching'), txt([5, 8.6], ['m_r = F/ẍ', 'radial push F', 'radial push: F/ẍ'][s]!, 'given', 15)),
  widget: () => skW(MR_P, 4, 90, 30),
  truth: () => skT(MR_P, (t) => mr(t * D), 4, 90, 30),
  reveal: () => [...curveP(MR_P, (t) => mr(t * D), 4, 90, 'truth', 3), truthText(MR_P.P(30, 5.5), 'blows up', 15)],
  hints: () => [
    [ring(MR_P.P(4, 0), 0.4), note(MR_P.P(16, 0.5), 'straight arm', 14)],
    [nudge(MR_P.P(30, 1.5), MR_P.P(12, 4.5), 'rises steeply')],
    [seg(MR_P.P(4, 0), MR_P.P(4, 6), 'hint', 2, true), note(MR_P.P(22, 3.2), 'singular at 0°', 14)],
    [mark(MR_P.P(30, mr(30 * D)), '30°'), mark(MR_P.P(60, mr(60 * D)), '60°')],
  ],
  misconceptions: [
    { test: (p) => p[0]! < MR_P.Y(2.5), hint: () => [note([5, 3.5], 'near straight: huge mass')] },
  ],
});

interface SiI { q1: number; q2: number; kinds: string[]; answer: number }
const siEll = (i: SiI, k: string): V2[] => {
  const Mt = inv(accA(i.q1, i.q2))!, { big, small, vBig } = sym2Eig(Mt), tip = fk([1, 1], [i.q1, i.q2]).tip, A = 0.85, B = Math.max(0.1, A * Math.sqrt(small / big));
  return k === 'right' ? ellPts(tip, A, B, vBig) : k === 'turned' ? ellPts(tip, A, B, perpP(vBig)) : k === 'tilted' ? ellPts(tip, A, B, addP(vBig, perpP(vBig))) : ellPts(tip, 0.5, 0.5, [1, 0]);
};
const SI_V: Box = [-1.0, -1.0, 3.2, 2.0];
const singEll = defineProbe<SiI, number>({
  id: 'control.workspace-singular-inertia/inertia-ellipse', concept: 'control.workspace-singular-inertia', pattern: 'pick-picture', prompt: 'Nearly straight: which shape is M̃?', difficulty: 3,
  generate: (r) => { const s = shuffled(r, 'right', ['turned', 'tilted', 'circle']); return { q1: r.pick([0, 15, 30]), q2: r.pick([8, 12, 16]), kinds: s.options, answer: s.answer }; },
  scene: (i) => scene2(SI_V, grid(0.5), armE(fk([1, 1], [i.q1, i.q2]).pts), txt([1.1, 1.75], `θ₂ = ${i.q2}°`, 'accent', 18), txt([2.2, -0.75], 'M̃ = J⁻ᵀ M J⁻¹', 'given', 16)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2(SI_V, grid(0.5), armE(fk([1, 1], [i.q1, i.q2]).pts), poly(siEll(i, k), 'accent', 2.5, false, true))) }),
  truth: (i) => i.answer,
  reveal: (i) => [poly(siEll(i, 'right'), 'truth', 3, false, true)],
  hints: (i) => { const tip = fk([1, 1], [i.q1, i.q2]).tip; return [
    [ring(tip, 0.25)],
    [nudge(tip, addP(tip, mulP(unitP(tip), 0.6)), 'reach out?')],
    [note([1.1, 1.3], 'radial: J nearly zero', 14)],
    [note([1.1, 0.95], 'J⁻¹ huge radially', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'turned', hint: () => [note([1.1, -0.35], 'sideways moves easily')] },
    { test: (p, i) => i.kinds[p] === 'circle', hint: () => [note([1.1, -0.35], 'one direction gets huge')] },
  ],
});
// M̃ = J_c⁻ᵀ M J_c⁻¹ blows up only where the chosen chart's Jacobian J_c loses rank: a property of the coordinates.
type ChId = 'xy' | 'polar' | 'joint' | 'dir' | 'abs';
const CH_LBL: Record<ChId, string> = { xy: 'tip (x, y)', polar: 'polar (r, φ)', joint: 'joints (θ₁, θ₂)', dir: '(φ, θ₂)', abs: '(θ₁, θ₁ + θ₂)' };
const chOf = (c: ChId, a: number, b: number): V2 => {
  const tip = fk([1, 1], [a / D, b / D]).tip;
  return c === 'xy' ? tip : c === 'polar' ? [lenP(tip), Math.atan2(tip[1], tip[0])] : c === 'joint' ? [a, b] : c === 'dir' ? [Math.atan2(tip[1], tip[0]), b] : [a, a + b];
};
/** det of the chart Jacobian ∂(chart)/∂θ at the straight arm θ₂ = 0 (central differences, radians). */
const chDet0 = (c: ChId, q1: number) => {
  const h = 1e-5, a = q1 * D, d1 = subP(chOf(c, a + h, 0), chOf(c, a - h, 0)), d2 = subP(chOf(c, a, h), chOf(c, a, -h));
  return (d1[0] * d2[1] - d1[1] * d2[0]) / (4 * h * h);
};
const chSing = (c: ChId, q1: number) => Math.abs(chDet0(c, q1)) < 1e-3;
interface WbI { q1: number; q2: number; charts: ChId[] }
const WB_S = 1.6;
const wbCard = (i: WbI, c: ChId): Scene2 => {
  const pts = fk([WB_S, WB_S], [i.q1, i.q2]).pts, [b, e, tip] = [pts[0]!, pts[1]!, pts[2]!], R = lenP(tip), ph = angOf(tip);
  const deco: El2[] = c === 'xy' ? [arr(tip, addP(tip, [0.75, 0]), 'accent', 'x'), arr(tip, addP(tip, [0, 0.75]), 'accent', 'y')]
    : c === 'polar' ? [arr(tip, addP(tip, mulP(unitP(tip), 0.75)), 'accent', 'r'), arcE(b, R, ph - 14, ph + 14, 'accent', 'φ')]
    : c === 'joint' ? [arcE(b, 0.55, i.q1 - 40, i.q1 + 40, 'accent', 'θ₁'), arcE(e, 0.45, i.q1 + i.q2 - 40, i.q1 + i.q2 + 40, 'accent', 'θ₂')]
    : c === 'dir' ? [arcE(b, R, ph - 14, ph + 14, 'accent', 'φ'), arcE(e, 0.45, i.q1 + i.q2 - 40, i.q1 + i.q2 + 40, 'accent', 'θ₂')]
    : [arcE(b, 0.55, i.q1 - 40, i.q1 + 40, 'accent', 'θ₁'), seg(e, addP(e, [0.8, 0]), 'fixed', 1.2, true), arcE(e, 0.6, 0, i.q1 + i.q2, 'accent', 'θ₁+θ₂')];
  return scene2([-0.9, -1.2, 4.3, 2.8], armE(pts), ...deco, txt([1.7, 2.45], CH_LBL[c], 'accent', 17));
};
const whichBlows = defineProbe<WbI, number[]>({
  id: 'control.workspace-singular-inertia/which-blows-up', concept: 'control.workspace-singular-inertia', pattern: 'pick-picture', prompt: 'Arm straightens: pick every chart whose inertia explodes.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q1 = r.pick([0, 20, 35]), charts = r.shuffle<ChId>(['xy', 'polar', 'joint', 'dir', 'abs']).slice(0, 4), k = charts.filter((c) => chSing(c, q1)).length;
      if (k >= 1 && k <= 3) return { q1, q2: r.pick([8, 12, 16]), charts };
    }
  },
  scene: (i) => { const pts = fk([2, 2], [i.q1, i.q2]).pts, tip = pts[2]!; return scene2([-1.2, -1.6, 9.6, 3.6], grid(1), armE(pts),
    ...curl(pts[1]!, 0.55, i.q1 + i.q2 + 30, i.q1 + 4, 'accent', 'θ₂ → 0'), txt([7.4, 3.1], 'M̃ = J_c⁻ᵀ M J_c⁻¹', 'given', 17), txt([7.4, 2.4], 'J_c = ∂(chart)/∂θ', 'given', 15),
    txt([7.4, 1.7], `θ₂ = ${i.q2}° now`, 'accent', 15), pt(tip, 'given', undefined, 6)); },
  widget: (i) => ({ k: 'pick', options: i.charts.map((c) => wbCard(i, c)) }),
  truth: (i) => i.charts.map((c, k) => (chSing(c, i.q1) ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => { const tip = fk([2, 2], [i.q1, 0]).tip; return [truthArrow(tip, addP(tip, mulP(perpP(unitP(tip)), 1.1)), 'only sideways'),
    truthText([7.4, -0.9], `${i.charts.filter((c) => chSing(c, i.q1)).length} explode`, 17)]; },
  hints: (i) => { const tip = fk([2, 2], [i.q1, i.q2]).tip; return [
    [ring(tip, 0.4)],
    [nudge(tip, addP(tip, mulP(unitP(tip), 1.0)), 'reach further?')],
    [note([7.4, 0.9], 'tip charts break', 15)],
    [note([7.4, 0.3], 'angle charts: fine', 15)],
  ]; },
  misconceptions: [
    { test: (p, i) => p.some((k) => i.charts[k] === 'joint'), hint: () => [note([7.4, -0.5], 'M itself never blows up')] },
    { test: (p, i) => i.charts.some((c, k) => c === 'polar' && !p.includes(k)), hint: () => [note([7.4, -0.5], 'r can’t grow here')] },
    { test: (p, i) => p.some((k) => i.charts[k] === 'dir' || i.charts[k] === 'abs'), hint: () => [note([7.4, -0.5], 'angles still move freely')] },
  ],
});
push(radialMass, singEll, whichBlows);

// ═════════════ control.workspace-pd ═════════════
interface CtrI { x0: [number, number]; kinds: string[]; answer: number }
const CR_R = 1.5, CR_V: Box = [-3, -3, 3, 3];
const crE = memo(({ x0 }: { x0: [number, number] }) => [so2(4, 4, x0[0] - CR_R, 0, 6.6), so2(4, 4, x0[1], -CR_R, 6.6)]);
const crPath = (i: CtrI, k: string): V2[] => Array.from({ length: 51 }, (_, j) => {
  const t = (j / 50) * 2 * PI, xd: V2 = [CR_R * Math.cos(t), CR_R * Math.sin(t)], e0: V2 = [i.x0[0] - CR_R, i.x0[1]];
  if (k === 'right') { const [ex, ey] = crE({ x0: i.x0 }); return clP([xd[0] + ex!(t)[0]!, xd[1] + ey!(t)[0]!]); }
  if (k === 'offset') return clP(addP(xd, e0));
  if (k === 'center') { const s = 1 - Math.exp(-1.5 * t); return clP([i.x0[0] * (1 - s), i.x0[1] * (1 - s)]); }
  const g = 1 + 0.12 * t; return clP([i.x0[0] + (xd[0] * g - CR_R) * 0.9, i.x0[1] + xd[1] * g * 0.9]);
});
const circleTrack = defineProbe<CtrI, number>({
  id: 'control.workspace-pd/circle-track', concept: 'control.workspace-pd', pattern: 'pick-picture', prompt: 'Which path does the tool trace?', difficulty: 3,
  generate: (r) => { const s = shuffled(r, 'right', ['offset', 'center', 'spiral']); return { x0: r.pick([[0, 0], [2.5, 0], [0.5, -1.2], [2.4, 1]] as [number, number][]), kinds: s.options, answer: s.answer }; },
  scene: (i) => scene2(CR_V, grid(1), circ([0, 0], CR_R, 'given', true), ...curl([0, 0], CR_R, 20, 70, 'accent'), pt([CR_R, 0], 'accent', 'x_d(0)', 7), pt(i.x0, 'given', 'tool', 8),
    txt([-1.6, 2.6], 'workspace PD + ff', 'given', 15), txt([1.9, -2.5], 'K_p = K_v = 4', 'given', 14)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2(CR_V, grid(1), circ([0, 0], CR_R, 'fixed', true), pt(i.x0, 'given', undefined, 6), poly(crPath(i, k), 'accent', 3))) }),
  truth: (i) => i.answer,
  reveal: (i) => [poly(crPath(i, 'right'), 'truth', 3)],
  hints: (i) => [
    [ring(i.x0, 0.35), ring([CR_R, 0], 0.35)],
    [note([-1.6, 2.1], 'error decays to 0', 14)],
    [note([-1.6, -2.1], 'then rides circle', 14)],
    [mark(addP([CR_R * Math.cos(1), CR_R * Math.sin(1)], [crE({ x0: i.x0 })[0]!(1)[0]!, crE({ x0: i.x0 })[1]!(1)[0]!]), 't = 1')],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'offset', hint: () => [note([1.6, 2.6], 'feedback closes the gap')] },
    { test: (p, i) => i.kinds[p] === 'center' || i.kinds[p] === 'spiral', hint: () => [note([1.6, 2.6], 'it must join the circle')] },
  ],
});

const TM_OPTS = ['τ = JᵀF', 'τ = J⁻¹F', 'τ = J F', 'τ = J⁻ᵀF'];
const torqueMap = defineProbe<{ order: number[]; answer: number; q: [number, number] }, number>({
  id: 'control.workspace-pd/torque-map', concept: 'control.workspace-pd', pattern: 'pick-picture', prompt: 'How does tool force F become torques?', difficulty: 2,
  generate: (r) => { const order = r.shuffle([0, 1, 2, 3]); return { order, answer: order.indexOf(0), q: [r.pick([20, 40]), r.pick([60, 90])] }; },
  scene: ({ q }) => { const { pts, tip } = fk([1.6, 1.4], q); return scene2([-1.5, -1, 5.5, 3.4], grid(1), armE(pts), arr(tip, addP(tip, [1, -0.4]), 'accent', 'F'),
    ...pts.slice(0, 2).flatMap((p) => torqueCurl(p, 1, 'given', 0.4)), txt([0.2, 0.7], 'τ₁ ?', 'given', 15), txt(addP(pts[1]!, [0.2, 0.75]), 'τ₂ ?', 'given', 15), txt([4.2, 3.0], 'power in = out', 'given', 15)); },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(TM_OPTS[k]!, 28)) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([4.2, -0.5], 'τ = JᵀF', 20)],
  hints: ({ q }) => [
    [ring(fk([1.6, 1.4], q).tip, 0.35)],
    [note([4.2, 2.4], 'τᵀθ̇ = Fᵀẋ', 15)],
    [note([4.2, 1.8], 'ẋ = J θ̇', 15)],
    [note([4.2, 1.2], 'Fᵀ(J θ̇) = (?)ᵀθ̇', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([4.2, 0.4], 'J⁻¹ maps velocities back')] },
  ],
});
push(circleTrack, torqueMap);

// ═════════════ control.constraint-surface ═════════════
/** Wall x = c (θ₁ around 0) or y = c (θ₁ around 90°); br picks the elbow branch (forearm up/left or down/right). */
interface WcI { c: number; w: 'x' | 'y'; br: 1 | -1 }
const wcC = ({ w }: WcI) => (w === 'x' ? 0 : 90);
const wcP = memo((i: WcI) => mkPlot(wcC(i) - 70, wcC(i) + 70, i.br > 0 ? -60 : -150, i.br > 0 ? 150 : 60, 6.5));
const wcT2 = ({ c, w, br }: WcI) => (t1: number) => w === 'x'
  ? br * Math.acos(clamp(c - Math.cos(t1 * D), -1, 1)) / D - t1
  : (br > 0 ? 180 - Math.asin(clamp(c - Math.sin(t1 * D), -1, 1)) / D : Math.asin(clamp(c - Math.sin(t1 * D), -1, 1)) / D) - t1;
/** A layout point mirrored with the branch (the two branches are point reflections of each other). */
const wcM = (i: WcI, d: number, v: number) => wcP(i).P(wcC(i) + i.br * d, i.br * v);
const WC_S = 1.5;
const wcBase = (i: WcI): V2 => (i.w === 'x' ? [12.6, 1.6 * i.br] : [13.8, i.br > 0 ? 1.0 : -3.0]);
const wcArm = (i: WcI, t1: number, role: Role = 'given', o: { opacity?: number } = {}) => armE(fk([WC_S, WC_S], [t1, wcT2(i)(t1)], wcBase(i)).pts, role, o);
const wcScene = (i: WcI): El2[] => {
  const b = wcBase(i), s = Math.sign(i.c - 1);
  if (i.w === 'x') {
    const wx = b[0] + i.c * WC_S;
    return [...wall([wx, b[1] + i.br * 0.35], [wx, b[1] + i.br * 3.2], [s, 0]), txt([wx, b[1] + i.br * 3.6], `wall x = ${n(i.c)}`, 'accent', 14),
      txt([b[0] + 0.75, b[1] - 0.9], 'l₁ = l₂ = 1', 'given', 14)];
  }
  const wy = b[1] + i.c * WC_S;
  return [...wall([b[0] - i.br * 0.35, wy], [b[0] - i.br * 2.6, wy], [0, s]), txt([b[0] - i.br * 2.2, wy - s * 0.45], `wall y = ${n(i.c)}`, 'accent', 14),
    txt([b[0] + i.br * 1.4, b[1] + 0.4], 'l₁ = l₂ = 1', 'given', 14)];
};
const wallCurve = defineProbe<WcI, number[]>({
  id: 'control.constraint-surface/wall-curve', concept: 'control.constraint-surface', pattern: 'sketch-curve', prompt: 'Tip on the wall: sketch allowed (θ₁, θ₂).', difficulty: 4,
  generate: (r) => ({ c: r.pick([0.6, 0.8, 1.2, 1.3]), w: r.pick(['x', 'y'] as const), br: r.sign() }),
  scene: (i) => {
    const p = wcP(i), t0 = wcT2(i)(wcC(i));
    const yt = i.br > 0 ? [-45, 45, 90, 135] : [-135, -90, -45, 45], xt = i.w === 'x' ? [-60, -30, 30, 60] : [30, 60, 90, 120, 150];
    return scene2([-1.7, i.br > 0 ? -3.2 : -7.6, 17, i.br > 0 ? 7.6 : 3.2], ...axesP(p, 'θ₁', 'θ₂', yt, xt, (v) => `${n(v)}°`, (v) => `${n(v)}°`),
      ...wcScene(i), wcArm(i, wcC(i)), pt(p.P(wcC(i), t0), 'accent', 'this pose', 7));
  },
  widget: (i) => skW(wcP(i), wcC(i) - 70, wcC(i) + 70, 29),
  truth: (i) => skT(wcP(i), wcT2(i), wcC(i) - 70, wcC(i) + 70, 29),
  reveal: (i) => [...curveP(wcP(i), wcT2(i), wcC(i) - 70, wcC(i) + 70, 'truth', 3), truthText(wcM(i, 40, 120), 'a 1-D curve', 15)],
  hints: (i) => {
    const p = wcP(i), tc = wcC(i), t1 = tc + 40, f = wcT2(i), b = wcBase(i);
    return [
      [ring(p.P(tc, f(tc)), 0.4), note(wcM(i, -42, -30), 'each point = a pose', 14)],
      [wcArm(i, t1, 'hint', { opacity: 0.6 }), note(i.w === 'x' ? [b[0], b[1] - i.br * 1.6] : [b[0], b[1] - 0.7], 'raise θ₁ …', 14)],
      [nudge(p.P(tc + 5, f(tc)), p.P(tc + 30, f(tc + 30))), note(p.P(tc + 25, i.br > 0 ? 140 : -50), 'θ₂ must drop', 14)],
      [t1, tc - 40].flatMap((t): El2[] => i.br > 0 ? [mark(p.P(t, f(t)), `θ₁ = ${n(t)}°`)] : [mark(p.P(t, f(t))), note(addP(p.P(t, f(t)), [0, -0.45]), `θ₁ = ${n(t)}°`, 14)]),
    ];
  },
  misconceptions: [
    { test: (p) => p[28]! > p[0]!, hint: (i) => [note([5, -2.6 * i.br], 'raising θ₁ needs less θ₂')] },
  ],
});

interface FcI { nj: number; kind: 'line' | 'pin'; q: number[]; a: number }
const freeCoords = defineProbe<FcI, number>({
  id: 'control.constraint-surface/free-coordinates', concept: 'control.constraint-surface', pattern: 'count', prompt: 'How many free coordinates remain?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const nj = r.pick([2, 3, 4]), kind = r.pick(['line', 'pin'] as const);
      if (nj - (kind === 'line' ? 1 : 2) >= 1) return { nj, kind, q: Array.from({ length: nj }, (_, k) => (k === 0 ? r.pick([30, 50, 70]) : r.pick([-50, -30, 30, 50]))), a: r.pick([0, 30, -30, 90]) };
    }
  },
  scene: (i) => {
    const L = Array.from({ length: i.nj }, () => 3.2 / i.nj + 0.4), { pts, tip } = fk(L, i.q), d = u(i.a);
    return scene2([-2.5, -2.5, 5.5, 4.5], grid(1), armE(pts),
      i.kind === 'line' ? seg(addP(tip, mulP(d, -2.2)), addP(tip, mulP(d, 2.2)), 'accent', 3) : poly([tip, addP(tip, [-0.3, -0.45]), addP(tip, [0.3, -0.45])], 'accent', 2, false, true, true),
      txt([3.5, 4.0], i.kind === 'line' ? 'tip on line' : 'tip pinned here', 'accent', 16), txt([-1.2, 4.0], `${i.nj} joints`, 'given', 18));
  },
  widget: () => ({ k: 'count', max: 6 }),
  truth: (i) => i.nj - (i.kind === 'line' ? 1 : 2),
  reveal: (i) => [truthText([1.5, -2.0], `${i.nj} − ${i.kind === 'line' ? 1 : 2} = ${i.nj - (i.kind === 'line' ? 1 : 2)}`, 20)],
  hints: (i) => {
    const L = Array.from({ length: i.nj }, () => 3.2 / i.nj + 0.4), { pts, tip } = fk(L, i.q);
    return [
      pts.slice(0, -1).map((p) => ring(p, 0.3)),
      [note([-1.2, 3.3], 'one number each', 14)],
      [ring(tip, 0.4), note([3.5, 3.3], i.kind === 'line' ? 'fixes 1 number' : 'fixes x and y', 14)],
      [note([1.5, -2.0], 'n − k', 18)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === i.nj, hint: () => [note([1.5, -1.4], 'the contact removes some')] },
  ],
});
push(wallCurve, freeCoords);

// ═════════════ control.normal-torques ═════════════
interface NtI { e: [number, number]; d: [number, number] }
const NT_O: V2 = [8, 0.5];
const ntTip = ({ e, d }: NtI) => addP(e, d);
/** ∇h for the wall x = tip_x: Jᵀ(1, 0) = (−y_tip, −(y_tip − y_elbow)). */
const ntG = (i: NtI): V2 => [-ntTip(i)[1], -i.d[1]];
const angBetween = (a: V2, b: V2) => Math.abs(wrapD(angOf(a) - angOf(b)));
const ntArm = (i: NtI, role: Role = 'given'): El2[] => { const tip = ntTip(i); return [...wall([tip[0], tip[1] - 1.6], [tip[0], tip[1] + 1.6], [1, 0]), armE([[0, 0], i.e, tip], role)]; };
/** The joint-torque plane as a framed inset with its own light grid and no workspace numbers. */
const tauPlane = (o: V2, r = 2.4): El2[] => [
  poly([addP(o, [-r - 0.2, -r - 0.2]), addP(o, [r + 0.4, -r - 0.2]), addP(o, [r + 0.4, r + 0.5]), addP(o, [-r - 0.2, r + 0.5])], 'fixed', 1.5, false, true),
  ...[-2, -1, 1, 2].flatMap((k): El2[] => [seg(addP(o, [k, -r]), addP(o, [k, r]), 'fixed', 0.5), seg(addP(o, [-r, k]), addP(o, [r, k]), 'fixed', 0.5)]),
  arr(addP(o, [-r, 0]), addP(o, [r, 0]), 'fixed', undefined, 1.5), arr(addP(o, [0, -r]), addP(o, [0, r]), 'fixed', undefined, 1.5),
  txt(addP(o, [r + 0.1, -0.35]), 'τ₁', 'fixed', 15), txt(addP(o, [0.35, r + 0.1]), 'τ₂', 'fixed', 15)];
/** A light metre grid over the workspace part of the scene only, numbered on the axes. */
const wsGrid = (x0: number, x1: number, y0: number, y1: number): El2[] => [
  ...Array.from({ length: x1 - x0 + 1 }, (_, k) => seg([x0 + k, y0], [x0 + k, y1], 'fixed', 0.5)),
  ...Array.from({ length: y1 - y0 + 1 }, (_, k) => seg([x0, y0 + k], [x1, y0 + k], 'fixed', 0.5)),
  seg([x0, 0], [x1, 0], 'fixed', 1.2), seg([0, y0], [0, y1], 'fixed', 1.2),
  ...Array.from({ length: x1 }, (_, k) => txt([k + 1, -0.3], String(k + 1), 'fixed', 11)),
  ...Array.from({ length: y1 - y0 + 1 }, (_, k) => y0 + k).filter((y) => y !== 0).map((y) => txt([-0.3, y], n(y), 'fixed', 11)),
];
const NT_E: [number, number][] = [[2, 0], [2, 1], [1, 2], [2, -1], [1, -2]], NT_D: [number, number][] = [[1, 1], [0, 2], [1, -1], [1, 2], [1, -2], [0, -2], [2, 1], [2, -1]];
const ntGen = (r: { pick: <T>(x: readonly T[]) => T }): NtI => {
  for (;;) {
    const i = { e: r.pick(NT_E), d: r.pick(NT_D) }, tip = ntTip(i), g = ntG(i);
    if (tip[0] < 1 || tip[0] > 4 || Math.abs(tip[1]) > 2.6 || lenP(g) < 0.5) continue;
    const t = addP(NT_O, mulP(unitP(g), 2)), w = addP(t, [1.5, -1.5]);
    if (angBetween(subP(w, NT_O), g) < 18 || angBetween([1, 0.5], g) < 18) continue;
    return i;
  }
};
/** The allowed joint velocities θ' (along the wall) as a line ⊥ ∇h through the τ-plane origin, with a right-angle mark. */
const ntAllowed = (i: NtI, role: Role): El2[] => {
  const g = unitP(ntG(i)), t: V2 = [-g[1], g[0]], q = 0.3;
  return [seg(addP(NT_O, mulP(t, -2.2)), addP(NT_O, mulP(t, 2.2)), role, 2, true), txt(addP(NT_O, mulP(t, 2.55)), "θ' allowed", role, 13),
    poly([addP(NT_O, mulP(t, q)), addP(NT_O, addP(mulP(t, q), mulP(g, q))), addP(NT_O, mulP(g, q))], role, 1.5)];
};
const pressDir = defineProbe<NtI, V2>({
  id: 'control.normal-torques/press-direction', concept: 'control.normal-torques', pattern: 'place-vector', prompt: 'Draw the torque that only presses the wall.', difficulty: 3,
  generate: (r) => ntGen(r),
  scene: (i) => scene2([-1.5, -3.5, 11, 4.5], ...wsGrid(-1, 5, -3, 4), ...ntArm(i), ...tauPlane(NT_O), txt([NT_O[0], 3.9], 'joint torques', 'given', 15)),
  widget: () => ({ k: 'vector', from: NT_O }),
  truth: (i) => clP(addP(NT_O, mulP(unitP(ntG(i)), 2))),
  judge: (p, i) => { const v = subP(p, NT_O), e = angBetween(v, ntG(i)); return { ok: lenP(v) >= 0.4 && e <= 12, err: e * D }; },
  reveal: (i) => [truthArrow(NT_O, addP(NT_O, mulP(unitP(ntG(i)), 2)), '∇h'), arr(ntTip(i), addP(ntTip(i), [0.9, 0]), 'truth', 'F'), ...ntAllowed(i, 'truth')],
  hints: (i) => {
    const tip = ntTip(i), g = unitP(ntG(i));
    return [
      [ring(tip, 0.35), note(addP(tip, [-0.9, 0.6]), 'push into wall', 14)],
      [arr(tip, addP(tip, [1, 0]), 'hint', 'F = (f, 0)')],
      [note([NT_O[0], -3.1], 'τ = Jᵀ F', 16), ...ntAllowed(i, 'hint'), note([NT_O[0] + 2.2, 3.4], "τ·θ' = 0", 14)],
      [seg([0, 0], [0, tip[1]], 'hint', 2, true), seg(i.e, [i.e[0], tip[1]], 'hint', 2, true), seg([Math.min(0, i.e[0]) - 0.3, tip[1]], [tip[0], tip[1]], 'hint', 1, true),
        seg(NT_O, addP(NT_O, [2 * g[0], 0]), 'hint', 4), seg(NT_O, addP(NT_O, [0, 2 * g[1]]), 'hint', 4),
        note(addP(NT_O, [-1.3, -1.5]), `τ₁ ∝ ${n(-tip[1])}`, 13), note(addP(NT_O, [1.3, -1.5]), `τ₂ ∝ ${n(-i.d[1])}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angBetween(subP(p, NT_O), mulP(ntG(i), -1)) < 20, hint: () => [note([NT_O[0], -2.5], 'that pulls off the wall')] },
    { test: (p, i) => { const tip = ntTip(i); return angBetween(subP(p, NT_O), [tip[0], i.d[0]]) < 20; }, hint: () => [note([NT_O[0], -2.5], 'that slides along it')] },
  ],
});

const NT_KINDS = ['press', 'up', 'down', 'away'], NT_LBL: Record<string, string> = { press: 'stays, presses', up: 'slides up', down: 'slides down', away: 'pulls away' };
/** push: λ > 0 on a one-sided wall; pull: λ < 0 on a one-sided wall; slot: λ < 0 with the tip in a slot. */
type NtCase = 'push' | 'pull' | 'slot';
interface NtwI extends NtI { c: NtCase; order: number[]; answer: number }
const ntLam = (i: NtwI) => (i.c === 'push' ? 1 : -1);
/** The arm on its wall; in a slot a second rail sits just left of the tip. */
const ntArmC = (i: NtwI): El2[] => { const tip = ntTip(i); return [...ntArm(i), ...(i.c === 'slot' ? [seg([tip[0] - 0.3, tip[1] - 1.0], [tip[0] - 0.3, tip[1] + 1.0], 'fixed', 4.5)] : [])]; };
const ntCard = (i: NtwI, k: string): Scene2 => {
  const tip = ntTip(i), dir: V2 = k === 'press' ? [0.9 * ntLam(i), 0] : k === 'up' ? [0, 1] : k === 'down' ? [0, -1] : [-1, 0];
  return scene2([-1.5, -3.2, 5.5, 3.6], ...ntArmC(i), arr(tip, addP(tip, dir), 'accent', undefined, 3), txt([2, 3.0], NT_LBL[k]!, 'accent', 20));
};
const ntWhat = defineProbe<NtwI, number>({
  id: 'control.normal-torques/apply-normal-torque', concept: 'control.normal-torques', pattern: 'pick-picture', prompt: 'Apply τ_N on the wall: what happens?', difficulty: 2,
  generate: (r) => { const i = ntGen(r), c = r.pick(['push', 'push', 'pull', 'slot'] as NtCase[]), order = r.shuffle([0, 1, 2, 3]); return { ...i, c, order, answer: order.indexOf(c === 'pull' ? 3 : 0) }; },
  scene: (i) => { const g = mulP(ntG(i), ntLam(i)); return scene2([-1.5, -3.5, 9, 4], grid(1), ...ntArmC(i), ...torqueCurl([0, 0], g[0], 'accent', 0.5), ...torqueCurl(i.e, g[1], 'accent', 0.45),
    txt([6.8, 2.6], 'τ_N = λ∇h', 'accent', 20), txt([6.8, 1.8], i.c === 'push' ? 'λ > 0' : 'λ < 0', 'given', 17), txt([6.8, 1.0], i.c === 'slot' ? 'tip in a slot' : 'one-sided wall', 'given', 15)); },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => ntCard(i, NT_KINDS[k]!)) }),
  truth: (i) => i.answer,
  reveal: (i) => i.c === 'pull'
    ? [arr(ntTip(i), addP(ntTip(i), [-0.9, 0]), 'truth', 'pulls'), truthText([6.8, -0.5], 'leaves the wall', 18)]
    : [arr(ntTip(i), addP(ntTip(i), [0.9 * ntLam(i), 0]), 'truth', 'presses'), truthText([6.8, -0.5], 'no motion', 18)],
  hints: (i) => [
    [ring(ntTip(i), 0.35)],
    [note([6.8, 0.2], 'τ_N ⟂ allowed θ̇', 14)],
    [note([6.8, -0.5], 'sign of λ matters', 14)],
    [arr(ntTip(i), addP(ntTip(i), [0.9 * ntLam(i), 0]), 'hint', 'F'), note([6.8, -1.2], i.c === 'push' ? 'τ_N · θ̇ = 0' : i.c === 'pull' ? 'nothing holds it' : 'other rail holds', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.c !== 'pull' && NT_KINDS[i.order[p]!] === 'away', hint: (i) => [note([6.8, -1.9], i.c === 'push' ? 'λ > 0 pushes in' : 'the slot holds it')] },
    { test: (p, i) => i.c === 'pull' && NT_KINDS[i.order[p]!] === 'press', hint: () => [note([6.8, -1.9], 'a wall can’t pull back')] },
    { test: (p, i) => ['up', 'down'].includes(NT_KINDS[i.order[p]!]!), hint: () => [note([6.8, -1.9], 'normal torque does no work')] },
  ],
});
push(pressDir, ntWhat);

// ═════════════ control.constrained-dynamics ═════════════
interface SmI { c: number; fx: number; fy: number }
const SM_X0 = 0.3, SM_T = 2, SM_B: V2 = [13.2, -0.6], SM_S = 1.6, SM_K = 2;
const slotQ = (x: number, c: number): [number, number] => { const r = Math.hypot(x, c), k = r > 1.97 ? 1.97 / r : 1, e = elbows(1, 1, [x * k, c * k])![0]!; x *= k; c *= k; const t1 = angOf(e); return [t1 * D, wrapD(angOf(subP([x, c], e)) - t1) * D]; };
const mtil = (x: number, c: number) => { const h = 1e-4, a = slotQ(x + h, c), b = slotQ(x - h, c), d = [(a[0] - b[0]) / (2 * h), (a[1] - b[1]) / (2 * h)], M = M2(slotQ(x, c)); return d[0]! * (M[0]![0]! * d[0]! + M[0]![1]! * d[1]!) + d[1]! * (M[1]![0]! * d[0]! + M[1]![1]! * d[1]!); };
const smS = memo(({ c, fx }: SmI) => sim((_t, [x, v]) => { const m = mtil(x!, c), mp = (mtil(x! + 1e-3, c) - mtil(x! - 1e-3, c)) / 2e-3; return [v!, (fx - 0.5 * mp * v! * v!) / m]; }, [SM_X0, 0], SM_T + 0.1, 200));
const SM_P = mkPlot(0, SM_T, -1.2, 1.2);
const smTip = ({ c }: SmI) => addP(SM_B, mulP([SM_X0, c], SM_S));
const slotMotion = defineProbe<SmI, number[]>({
  id: 'control.constrained-dynamics/slot-motion', concept: 'control.constrained-dynamics', pattern: 'sketch-curve', prompt: 'Constant tool force: sketch s(t) along the slot.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { c: r.pick([0.6, 0.9]), fx: r.sign() * r.pick([0.2, 0.3, 0.4]), fy: r.pick([-1, 0, 1]) }, xs = [0.5, 1, 1.5, 2].map((t) => smS(i)(t)[0]!), x = xs[3]!;
      if (Math.abs(x - SM_X0) <= 1.1 && Math.abs(x - SM_X0) >= 0.3 && xs.every((v) => v * v + i.c * i.c <= 3.4 && v * v + i.c * i.c >= 0.2)) return i;
    }
  },
  scene: (i) => {
    const b = SM_B, s = SM_S, tip = smTip(i), F: V2 = [i.fx, i.fy], ys = i.c * s;
    return scene2([-1.7, -3.4, 17.6, 4.2], ...axesP(SM_P, 't', 's', [-1, -0.5, 0.5, 1], [0.5, 1, 1.5, 2]),
      pt(SM_P.P(0, 0), 'accent', 's(0) = 0', 7),
      seg(addP(b, [-1.6, ys]), addP(b, [3.2, ys]), 'fixed', 5), arr(addP(b, [1.9, ys + 0.4]), addP(b, [3.0, ys + 0.4]), 'fixed', '+s'),
      armE(fk([s, s], slotQ(SM_X0, i.c).map((q) => q / D), b).pts),
      arr(tip, addP(tip, mulP(F, SM_K)), 'accent', 'F'), txt([14.4, 3.4], `F = (${n(i.fx)}, ${n(i.fy)})`, 'accent', 16),
      txt([14.6, -1.9], `M̃ ≈ ${n(mtil(SM_X0, i.c))} here`, 'given', 15), txt([14.6, -2.6], 'from rest, slot', 'given', 14));
  },
  widget: () => skW(SM_P),
  truth: (i) => skT(SM_P, (t) => smS(i)(t)[0]! - SM_X0),
  reveal: (i) => {
    const tip = smTip(i), up = addP(tip, [0, i.fy * SM_K]), mid = addP(tip, [0, i.fy * SM_K * 0.5]);
    return [...curveP(SM_P, (t) => smS(i)(t)[0]! - SM_X0, 0, SM_T, 'truth', 3), truthArrow(tip, addP(tip, [i.fx * SM_K, 0]), 'F_s'),
      ...(i.fy !== 0 ? [seg(tip, up, 'truth', 2, true), seg(addP(mid, [-0.2, -0.2]), addP(mid, [0.2, 0.2]), 'truth', 2.5), seg(addP(mid, [-0.2, 0.2]), addP(mid, [0.2, -0.2]), 'truth', 2.5),
        txt(addP(up, [-1.1, 0]), 'slot takes it', 'truth', 13)] : [])];
  },
  hints: (i) => {
    const m0 = mtil(SM_X0, i.c);
    return [
      [ring(smTip(i), 0.4)],
      [nudge(SM_P.P(0.2, 0), SM_P.P(0.7, 0.35 * Math.sign(i.fx)), 'F along slot')],
      [...curveP(SM_P, (t) => (0.5 * i.fx * t * t) / m0, 0, 1, 'hint', 2.5, true), note([5, -3.0], 's ≈ ½(F_s/M̃)t²', 14)],
      [mark(SM_P.P(1, smS(i)(1)[0]! - SM_X0), 't = 1')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.sign(skV(SM_P, p, 30)) !== Math.sign(i.fx) && Math.abs(skV(SM_P, p, 30)) > 0.1, hint: () => [note([5, 3.0], 'follow F’s slot component')] },
    { test: (p) => Math.abs(skV(SM_P, p, 30)) < 0.1, hint: () => [note([5, 3.0], 'the slot part moves it')] },
  ],
});

/** Two identical arms in the same slot pose: along-slot forces fs, wall pushes lam (always different). Kinds: 0 same, 1 left faster, 2 right faster. */
interface LiI { fs: [number, number]; lam: [number, number]; order: number[]; answer: number }
const LI_B: [V2, V2] = [[-6.6, -1.8], [0.6, -1.8]], LI_S = 1.4, LI_X = 0.3, LI_C = 0.8;
const LI_LBL = ['both the same', 'left faster', 'right faster'];
const liKind = ({ fs }: LiI) => (fs[0] === fs[1] ? 0 : fs[0] > fs[1] ? 1 : 2);
const LI_P = mkPlot(0, 2, 0, 1.8, 3.2, 5);
const liCard = (k: number): Scene2 => {
  const a = k === 0 ? [0.3, 0.3] : k === 1 ? [0.42, 0.2] : [0.2, 0.42];
  return plotCard(LI_P, 't', 's', [{ f: (t) => a[0]! * t * t, role: 'accent' }, { f: (t) => a[1]! * t * t, role: 'given', dash: true }],
    [txt(LI_P.P(2.15, a[0]! * 4), k === 0 ? 'L = R' : 'L', 'accent', 14), ...(k === 0 ? [] : [txt(LI_P.P(2.15, a[1]! * 4), 'R', 'given', 14)]), txt([2.5, LI_P.Y(1.8) + 0.5], LI_LBL[k]!, 'accent', 15)]);
};
const liTip = (j: 0 | 1) => addP(LI_B[j], mulP([LI_X, LI_C], LI_S));
const lostInfo = defineProbe<LiI, number>({
  id: 'control.constrained-dynamics/lost-information', concept: 'control.constrained-dynamics', pattern: 'pick-picture', prompt: 'Which s(t) pair do the two arms give?', difficulty: 3,
  generate: (r) => {
    const lam: [number, number] = r() < 0.5 ? [1, 4] : [4, 1], order = r.shuffle([0, 1, 2]);
    let fs: [number, number];
    if (r() < 0.5) { const f = r.pick([0.2, 0.3, 0.4]); fs = [f, f]; } else {
      const [lo, hi] = r.pick([[0.2, 0.4], [0.2, 0.3], [0.3, 0.4]] as const);
      fs = r() < 0.7 ? (lam[0] > lam[1] ? [lo, hi] : [hi, lo]) : (lam[0] > lam[1] ? [hi, lo] : [lo, hi]);
    }
    const i = { fs, lam, order, answer: 0 };
    return { ...i, answer: order.indexOf(liKind(i)) };
  },
  scene: (i) => {
    const q = slotQ(LI_X, LI_C).map((x) => x / D);
    return scene2([-7.8, -3.0, 7.6, 3.8], txt([0, 3.3], 'projected: M̃s̈ + C̃ṡ + Ñ = F_s', 'given', 17), txt([0, 2.6], 'identical arms', 'given', 14),
      ...([0, 1] as const).flatMap((j): El2[] => {
        const b = LI_B[j], tip = liTip(j), ys = LI_C * LI_S;
        return [seg(addP(b, [-0.8, ys - 0.12]), addP(b, [3.8, ys - 0.12]), 'fixed', 2), seg(addP(b, [-0.8, ys + 0.12]), addP(b, [3.8, ys + 0.12]), 'fixed', 2),
          armE(fk([LI_S, LI_S], q, b).pts), arr(tip, addP(tip, [i.fs[j] * 6, 0]), 'accent'), txt(addP(tip, [i.fs[j] * 6 + 0.9, 0.45]), `F_s = ${n(i.fs[j])}`, 'accent', 14),
          arr(tip, addP(tip, [0, 0.2 + 0.2 * i.lam[j]]), 'given', `λ = ${i.lam[j]}`), txt(addP(b, [1.2, -0.6]), j === 0 ? 'left arm' : 'right arm', 'given', 15)];
      }));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => liCard(k)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText([-1.5, -2.6], liKind(i) === 0 ? 'same F_s: same s(t)' : 'bigger F_s: faster', 17)],
  hints: (i) => [
    [ring(liTip(0), 0.4), ring(liTip(1), 0.4)],
    [note([0, 1.9], 'λ: into the wall', 14)],
    [box([0, 3.3], 6.4, 0.65), note([0, 1.3], 'no λ in it', 14)],
    [note([-1.5, -1.5], i.fs[0] === i.fs[1] ? `both F_s = ${n(i.fs[0])}` : 'compare F_s only', 14)],
  ],
  misconceptions: [
    { test: (p, i) => { const k = i.order[p]!; return k !== 0 && k !== liKind(i) && i.lam[k - 1]! > i.lam[2 - k]!; }, hint: () => [note([-1.5, -2.05], 'λ never moves it')] },
    { test: (p, i) => i.order[p] === 0 && liKind(i) !== 0, hint: () => [note([-1.5, -2.05], 'the F_s differ here')] },
  ],
});
/** Effective slot mass M̃ = JᵀMJ from the displayed M and J = ∂θ/∂s (a 2 × 1 column). */
interface SmmI { a: number; b: number; c: number; j: [number, number]; cy: number }
const smmT = ({ a, b, c, j }: SmmI) => a * j[0] * j[0] + 2 * c * j[0] * j[1] + b * j[1] * j[1];
const SMM_B: V2 = [-4.9, -2.2], SMM_S = 1.6, SMM_X = 0.3, SMM_Y0 = -2.6, SMM_K = 0.4;
const slotMass = defineProbe<SmmI, number>({
  id: 'control.constrained-dynamics/slot-mass', concept: 'control.constrained-dynamics', pattern: 'set-value', prompt: 'Set the effective mass M̃ along the slot.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: SmmI = { a: r.pick([2, 3, 4]), b: r.pick([1, 2]), c: r.pick([0.5, 1]), j: [r.pick([-2, -1, 1]), r.pick([-2, -1, 1, 2])], cy: r.pick([0.6, 0.9]) }, t = smmT(i);
      if (t >= 1 && t <= 11.5 && Math.abs(i.j[0]) + Math.abs(i.j[1]) <= 3 && Math.abs(t - i.a * i.j[0] ** 2) >= 1) return i;
    }
  },
  scene: (i) => {
    const b = SMM_B, ys = i.cy * SMM_S, tip = addP(b, mulP([SMM_X, i.cy], SMM_S));
    return scene2([-6.0, -3.6, 7.4, 4.4],
      seg(addP(b, [-0.8, ys]), addP(b, [3.6, ys]), 'fixed', 5), arr(addP(b, [2.2, ys + 0.4]), addP(b, [3.3, ys + 0.4]), 'fixed', '+s'),
      armE(fk([SMM_S, SMM_S], slotQ(SMM_X, i.cy).map((q) => q / D), b).pts), arr(tip, addP(tip, [0.9, 0]), 'accent', 'ṡ = 1'),
      txt([0.9, 3.6], 'M =', 'given', 18), mat([1.5, 4.0], [[i.a, i.c], [i.c, i.b]], 'given', 30),
      txt([0.4, 1.4], 'J = ∂θ/∂s =', 'accent', 17), mat([1.5, 1.8], [[i.j[0]], [i.j[1]]], 'accent', 30),
      seg([4.3, SMM_Y0], [7.0, SMM_Y0], 'fixed', 1.5), txt([5.6, -3.1], 'energy, ṡ = 1', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, display: 'slider' }),
  truth: (i) => smmT(i),
  live: (_i, p) => [{ k: 'bar', x: 5.0, h: 0.5 * p * SMM_K, y0: SMM_Y0, w: 0.8, role: 'pred', label: '½M̃ṡ²' }],
  reveal: (i) => [{ k: 'bar', x: 6.3, h: 0.5 * smmT(i) * SMM_K, y0: SMM_Y0, w: 0.8, role: 'truth', label: '½θ̇ᵀMθ̇' }, truthText([0.9, -1.0], `M̃ = ${n(smmT(i))}`, 18)],
  hints: (i) => [
    [box([1.9, 1.4], 1.0, 1.2), ring(addP(SMM_B, mulP([SMM_X, i.cy], SMM_S)), 0.35)],
    [note([1.0, 0.2], 'θ̇ = J ṡ', 15)],
    [note([1.0, -0.4], '½M̃ṡ² = ½θ̇ᵀMθ̇', 14)],
    [note([1.0, -1.6], `MJ = (${n(i.a * i.j[0] + i.c * i.j[1])}, ${n(i.c * i.j[0] + i.b * i.j[1])})`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.a * i.j[0] ** 2) < 0.25, hint: () => [note([1.0, -2.2], 'both joints move')] },
    { test: (p, i) => Math.abs(p - i.a * i.j[0] ** 2 - i.b * i.j[1] ** 2) < 0.25, hint: () => [note([1.0, -2.2], 'keep the cross terms')] },
    { test: (p, i) => Math.abs(p - 0.5 * smmT(i)) < 0.25, hint: () => [note([1.0, -2.2], 'mass, not energy')] },
  ],
});
push(slotMotion, lostInfo, slotMass);

// ═════════════ control.hybrid-position-force ═════════════
interface HyI { y0: number; y1: number; w: number; l1: number; l2: number }
const HY_TOP = mkPlot(0, 5, 0, 6, 2.2, 10, 5.4), HY_P = mkPlot(0, 5, -1.2, 1.2, 4);
const hyY = ({ y0, y1, w }: HyI) => (t: number) => y1 + (y0 - y1) * (1 + w * t) * Math.exp(-w * t);
const hyF = ({ l1, l2 }: HyI) => (t: number) => (t < 2 ? l1 : l2);
const hybridSketch = defineProbe<HyI, number[]>({
  id: 'control.hybrid-position-force/position-along-wall', concept: 'control.hybrid-position-force', pattern: 'sketch-curve', prompt: 'Sketch the tip position y along the wall.', difficulty: 3,
  generate: (r) => { const y0 = r.sign() * 0.8; return { y0, y1: r.pick([0, -y0]), w: r.pick([1.5, 2, 3]), l1: r.pick([1, 2]), l2: r.pick([4, 5]) }; },
  scene: (i) => scene2([-1.7, -3.4, 11.2, 9.0], ...axesP(HY_TOP, 't', 'λ', [2, 4], []), ...curveP(HY_TOP, hyF(i), 0, 1.999, 'accent', 3), ...curveP(HY_TOP, hyF(i), 2.001, 5, 'accent', 3), seg(HY_TOP.P(2, i.l1), HY_TOP.P(2, i.l2), 'accent', 3),
    txt(HY_TOP.P(3.6, i.l2 + 0.9), 'press force', 'accent', 14),
    ...axesP(HY_P, 't', 'y', [-1, -0.5, 0.5, 1], intTicks(0, 5)), pt(HY_P.P(0, i.y0), 'given', 'y(0)', 7), seg(HY_P.P(0, i.y1), HY_P.P(5, i.y1), 'given', 1.5, true), txt(HY_P.P(4.6, i.y1 + 0.2), 'y_d', 'given', 15),
    txt([7.5, 8.6], `slide: ë + ${n(2 * i.w)}ė + ${n(i.w * i.w)}e = 0`, 'given', 15)),
  widget: () => skW(HY_P),
  truth: (i) => skT(HY_P, hyY(i)),
  reveal: (i) => [...curveP(HY_P, hyY(i), 0, 5, 'truth', 3), truthText(HY_P.P(3.5, -1.0), 'no kink', 14)],
  hints: (i) => [
    [ring(HY_P.P(0, i.y0), 0.4), ring(HY_P.P(5, i.y1), 0.4)],
    [nudge(HY_P.P(0.2, i.y0), HY_P.P(1, (i.y0 + i.y1) / 2), 'heads to y_d')],
    [seg(HY_TOP.P(2, 0), HY_P.P(2, -1.2), 'hint', 1.5, true), note(HY_P.P(2.9, 1.05), 'τ_N does no work', 14)],
    [mark(HY_P.P(1 / i.w, hyY(i)(1 / i.w)), 't = 1/ω')],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(HY_P, p, 30) - i.y1) > 0.3, hint: () => [note([5, -2.9], 'position loop reaches y_d')] },
    { test: (p) => Math.abs(p[13]! - p[11]!) > 0.6, hint: () => [note([5, -2.9], 'pressing doesn’t move it')] },
  ],
});

const RW_V: Box = [0.6, -1.6, 3.6, 2.0];
const rwPath = (k: string): V2[] => Array.from({ length: 31 }, (_, j) => {
  const y = -1.2 + (2.8 * j) / 30, past = Math.max(0, y - 0.2);
  return clP([k === 'in' ? 2 + 1.1 * past * past : k === 'out' ? 2 - 1.1 * past * past : 2, k === 'stop' ? Math.min(y, 0.2) : y]);
});
/** lam = 1: τ = τ_φ + τ_N (still pressing); lam = 0: τ = τ_φ only (slides without pressing). */
interface RwI { order: number[]; answer: number; lam: 0 | 1 }
const RW_KINDS = ['in', 'straight', 'out', 'stop'];
const removeWall = defineProbe<RwI, number>({
  id: 'control.hybrid-position-force/remove-wall', concept: 'control.hybrid-position-force', pattern: 'pick-picture', prompt: 'The wall ends: where does the tip go?', difficulty: 3,
  generate: (r) => { const lam = r() < 0.5 ? 0 : 1, order = r.shuffle([0, 1, 2, 3]); return { order, answer: order.indexOf(lam ? 0 : 1), lam }; },
  scene: ({ lam }) => { const tip: V2 = [2, -1.2], e = elbows(1.5, 1.5, tip)![1]!; return scene2([-1.4, -2.2, 6.4, 2.6], ...wall([2, -2], [2, 0.2], [1, 0]), seg([2, 0.2], [2, 2.2], 'fixed', 1.5, true),
    armE([[0, 0], e, tip]), arr(tip, addP(tip, [0, 0.9]), 'accent', 'slides'), lam === 1 && arr(addP(tip, [-0.8, -0.2]), addP(tip, [-0.05, -0.2]), 'accent', 'presses'),
    txt([3.6, 0.2], 'wall ends', 'given', 15), txt([4.6, 2.0], lam ? 'τ = τ_φ + τ_N' : 'τ = τ_φ only', 'given', 17), lam === 0 && txt([4.6, 1.4], 'λ = 0', 'given', 15)); },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => scene2(RW_V, ...wall([2, -1.5], [2, 0.2], [1, 0]), seg([2, 0.2], [2, 1.9], 'fixed', 1.5, true), poly(rwPath(RW_KINDS[k]!), 'accent', 3), pt([2, -1.2], 'given'))) }),
  truth: ({ answer }) => answer,
  reveal: ({ lam }) => [poly(rwPath(lam ? 'in' : 'straight'), 'truth', 3)],
  hints: ({ lam }) => lam ? [
    [ring([2, 0.2], 0.35)],
    [note([4.6, 1.3], 'τ_N still pushes', 14)],
    [arr([2.1, 0.6], [2.9, 0.6], 'hint', 'unopposed')],
    [note([4.6, -1.2], 'nothing measures force', 14)],
  ] : [
    [ring([2, 0.2], 0.35)],
    [note([4.6, 0.8], 'no τ_N term', 14)],
    [note([4.6, -0.4], 'τ_φ never presses', 14)],
    [seg([2, 0.2], [2, 1.9], 'hint', 2.5, true), note([4.6, -1.2], 'path unchanged', 14)],
  ],
  misconceptions: [
    { test: (p, { order, lam }) => lam === 1 && order[p] === 1, hint: () => [note([4.6, -1.8], 'τ_N is still on')] },
    { test: (p, { order, lam }) => lam === 1 && order[p] === 2, hint: () => [note([4.6, -1.8], 'it pushed into the wall')] },
    { test: (p, { order, lam }) => lam === 0 && order[p] === 0, hint: () => [note([4.6, -1.8], 'τ_φ never presses')] },
    { test: (p, { order, lam }) => lam === 0 && order[p] === 3, hint: () => [note([4.6, -1.8], 'τ_φ keeps it sliding')] },
  ],
});

const PW_LBL = ['leaves, error grows', 'stays, pulls wall', 'stays, presses harder', 'leaves, error shrinks'];
/** The wall's side: the local picture (wall at x = 2, pressed in +x) is turned by φ degrees. */
interface PwI { phi: number; pull: boolean; order: number[]; answer: number }
const pwRot = (phi: number) => (p: V2): V2 => clP([p[0] * Math.cos(phi * D) - p[1] * Math.sin(phi * D), p[0] * Math.sin(phi * D) + p[1] * Math.cos(phi * D)]);
const pwBox = (phi: number, b: Box): Box => { const R = pwRot(phi), c = [R([b[0], b[1]]), R([b[2], b[1]]), R([b[2], b[3]]), R([b[0], b[3]])]; return [Math.min(...c.map((q) => q[0])), Math.min(...c.map((q) => q[1])), Math.max(...c.map((q) => q[0])), Math.max(...c.map((q) => q[1]))]; };
const pwCard = (phi: number, k: number): Scene2 => {
  const R = pwRot(phi), off = k === 0 || k === 3, tip: V2 = off ? [1.3, 0] : [2, 0], b = pwBox(phi, [-0.6, -1.6, 2.8, 1.6]);
  const dir: V2 | null = k === 0 ? [-0.9, 0] : k === 3 ? [0.55, 0] : k === 1 ? [-0.6, 0] : [0.6, 0];
  return scene2([b[0] - 0.2, b[1] - 0.2, b[2] + 0.2, b[3] + 0.9], ...wall(R([2, -1.3]), R([2, 1.3]), R([1, 0])), seg(R([0, -1]), R(tip), 'given', 6), pt(R(tip), 'given', undefined, 7),
    dir && arr(R(k === 2 ? addP(tip, [-0.7, 0]) : tip), R(k === 2 ? addP(tip, [-0.7 + dir[0], 0]) : addP(tip, dir)), 'accent', undefined, k === 1 ? 2 : 3),
    txt([(b[0] + b[2]) / 2, b[3] + 0.5], PW_LBL[k]!, 'accent', 16));
};
const pullWall = defineProbe<PwI, number>({
  id: 'control.hybrid-position-force/pull-on-wall', concept: 'control.hybrid-position-force', pattern: 'pick-picture', prompt: 'Commanded λ turns into a pull: then?', difficulty: 3,
  promptFor: (i) => (i.pull ? 'Commanded λ turns into a pull: then?' : 'Commanded λ doubles: then?'),
  generate: (r) => { const pull = r() < 0.6, order = r.shuffle([0, 1, 2, 3]); return { phi: r.pick([0, 90, 180, 270]), pull, order, answer: order.indexOf(pull ? 0 : 2) }; },
  scene: (i) => {
    const R = pwRot(i.phi), b = pwBox(i.phi, [-2.4, -2.2, 3.2, 2.2]), tx = b[2] + 2.6;
    return scene2([b[0] - 0.3, b[1] - 0.6, tx + 2.6, b[3] + 0.4], ...wall(R([2, -2]), R([2, 2]), R([1, 0])), seg(R([-2, -1.5]), R([2, 0]), 'given', 7), pt(R([2, 0]), 'given', undefined, 8),
      arr(R([2, 0.6]), R([2.9, 0.6]), 'accent', i.pull ? 'λ > 0' : 'λ'), i.pull ? arr(R([2, -0.6]), R([1.1, -0.6]), 'accent', 'λ < 0') : arr(R([2, -0.6]), R([3.4, -0.6]), 'accent', '2λ'),
      txt([tx, b[3] - 0.3], 'wall only pushes', 'given', 15), txt([tx, b[3] - 1.0], 'position loop on', 'given', 14), txt([tx, b[3] - 1.7], 'no force sensor', 'given', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => pwCard(i.phi, k)) }),
  truth: (i) => i.answer,
  reveal: (i) => { const b = pwBox(i.phi, [-2.4, -2.2, 3.2, 2.2]); return [truthText([b[2] + 2.6, b[1] + 0.3], i.pull ? 'loses contact' : 'presses harder', 17)]; },
  hints: (i) => { const R = pwRot(i.phi), b = pwBox(i.phi, [-2.4, -2.2, 3.2, 2.2]), tx = b[2] + 2.6; return [
    [ring(R([2, 0]), 0.4)],
    [note([tx, b[1] + 1.9], 'τ_N does no work', 14)],
    [note([tx, b[1] + 1.3], i.pull ? 'no glue' : 'wall pushes back', 14)],
    [note([tx, b[1] + 0.7], i.pull ? 'τ_N pulls it off' : 'stays, no error', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.pull && (i.order[p] === 1 || i.order[p] === 2), hint: () => [note([0, -2.6], 'a wall can’t pull back')] },
    { test: (p, i) => i.order[p] === 3, hint: () => [note([0, -2.6], 'nothing corrects that push')] },
    { test: (p, i) => !i.pull && i.order[p] !== 2, hint: () => [note([0, -2.6], 'pushing harder: wall holds')] },
  ],
});
/** The tool carries a load of real weight wr; the controller's gravity model assumes wm. Statics: contact = λ + wr − wm. */
interface HpI { lam: number; wr: number; wm: number }
const HP_T: V2 = [6, 2.6], HP_B: V2 = [1.2, 5.4], HP_K = 0.25;
const hpF = ({ lam, wr, wm }: HpI) => lam + wr - wm;
const heavyPayload = defineProbe<HpI, number>({
  id: 'control.hybrid-position-force/heavy-payload', concept: 'control.hybrid-position-force', pattern: 'set-value', prompt: 'How hard does the tool really press?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const lam = r.pick([2, 3, 4]), wm = r() < 0.6 ? 0 : r.pick([1, 2, 3]), wr = r.pick([0, 1, 2, 3]), i = { lam, wr, wm };
      if (wr !== wm && hpF(i) >= 1) return i;
    }
  },
  scene: ({ lam, wr, wm }) => {
    const wrist = addP(HP_T, [0, 0.8]), es = elbows(2.8, 2.8, subP(wrist, HP_B))!, e = addP(HP_B, es[0]![1]! > es[1]![1]! ? es[0]! : es[1]!);
    return scene2([-1.0, -1.6, 9.6, 7.0], { k: 'numberline', from: 0, to: 8, step: 1, role: 'fixed' }, txt([4, -1.15], 'contact force', 'fixed', 14),
      ...wall([3.4, HP_T[1]], [8.8, HP_T[1]], [0, -1]), ...wall([0.5, HP_B[1] + 0.2], [1.9, HP_B[1] + 0.2], [0, 1]),
      armE([HP_B, e, wrist]), poly([addP(HP_T, [-0.4, 0]), addP(HP_T, [0.4, 0]), addP(HP_T, [0.4, 0.8]), addP(HP_T, [-0.4, 0.8])], 'accent', 2.5, false, true, true),
      txt([7.9, 4.0], `real load ${wr}`, 'accent', 15), txt([7.9, 3.45], `model load ${wm}`, 'given', 15),
      txt([7.6, 6.5], `commanded λ = ${lam}`, 'given', 16), txt([7.6, 5.9], 'no force sensor', 'given', 14), arr([9.1, 5.4], [9.1, 4.6], 'fixed', 'g'));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 0, display: 'numberline' }),
  truth: (i) => hpF(i),
  live: (_i, p) => (p > 0 ? [arr(HP_T, addP(HP_T, [0, -HP_K * p]), 'pred')] : []),
  reveal: (i) => [truthArrow(HP_T, addP(HP_T, [0, -HP_K * hpF(i)])), truthPoint([hpF(i), 0], n(hpF(i)))],
  hints: ({ lam, wr, wm }) => {
    const d = wr - wm;
    return [
      [ring(addP(HP_T, [0, 0.4]), 0.75)],
      [note([1.4, 3.6], 'τ cancels model weight', 14)],
      [arr([5.2, 3.4], [5.2, 3.4 - HP_K * 4 * Math.sign(d)], 'hint'), note([1.4, 2.9], d > 0 ? `${d} not cancelled` : `lifts by ${-d}`, 14)],
      [note([1.4, 2.2], `${lam} + ${wr} − ${wm}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { lam }) => Math.abs(p - lam) < 0.25, hint: () => [note([1.4, 1.3], 'λ trusts the model')] },
    { test: (p, { lam, wr, wm }) => wm > 0 && Math.abs(p - lam - wr) < 0.25, hint: () => [note([1.4, 1.3], 'model load is cancelled')] },
    { test: (p, { lam, wr, wm }) => Math.abs(p - (lam - wr + wm)) < 0.25, hint: () => [note([1.4, 1.3], 'gravity pulls down')] },
  ],
});
push(hybridSketch, removeWall, pullWall, heavyPayload);

// ═════════════ control.slot-constraint ═════════════
interface SnI { a: number; l: number }
const SN_V: Box = [-1.2, -3, 4.8, 3];
const snN = ({ a }: SnI): V2 => clP([-Math.sin(a * D), Math.cos(a * D)]);
const slotLine = (q: V2, a: number, L = 2.8, role: Role = 'fixed'): El2[] => { const t = u(a), nn = perpP(t); return [-0.13, 0.13].map((o) => seg(addP(addP(q, mulP(t, -L)), mulP(nn, o)), addP(addP(q, mulP(t, L)), mulP(nn, o)), role, 2)); };
const slotNormal = defineProbe<SnI, V2>({
  id: 'control.slot-constraint/slot-normal', concept: 'control.slot-constraint', pattern: 'place-vector', prompt: 'Draw the slot’s unit normal n.', difficulty: 2,
  generate: (r) => ({ a: r.pick([0, 30, 60, 90, 120, 150, -30, -60]), l: r.pick([1.5, 2, 2.5]) }),
  scene: (i) => { const q: V2 = [i.l, 0]; return scene2(SN_V, grid(0.5), ...slotLine(q, i.a), pt(q, 'accent', 'q', 7), arcE(q, 0.7, Math.min(0, i.a), Math.max(0, i.a), 'accent', `α = ${i.a}°`), seg(q, addP(q, [0.9, 0]), 'fixed', 1.5, true),
    txt([0.6, 2.7], 'h = (p − q)·n', 'given', 16)); },
  widget: (i) => ({ k: 'vector', from: [i.l, 0], start: addP([i.l, 0], u(i.a)), snap: 0.05 }),
  truth: (i) => addP([i.l, 0], snN(i)),
  judge: (p, i) => { const q: V2 = [i.l, 0], e = Math.min(dst(p, addP(q, snN(i))), dst(p, subP(q, snN(i)))); return { ok: e <= 0.2, err: e }; },
  reveal: (i) => [truthArrow([i.l, 0], addP([i.l, 0], snN(i)), 'n'), arr([i.l, 0], subP([i.l, 0], snN(i)), 'truth', '−n also')],
  hints: (i) => { const q: V2 = [i.l, 0]; return [
    [ring(q, 0.3)],
    [note([0.6, 2.2], '⟂ to the slot', 14)],
    [arr(q, addP(q, u(i.a)), 'hint', 'along: t')],
    [arcE(q, 0.4, i.a, i.a + 90, 'hint', '90°')],
  ]; },
  misconceptions: [
    { test: (p, i) => { const v = subP(p, [i.l, 0]); return lineDiff(angOf(v), i.a) < 15; }, hint: () => [note([0.6, -2.6], 'that runs along the slot')] },
    { test: (p, i) => Math.abs(lenP(subP(p, [i.l, 0])) - 1) > 0.3 && angBetween(subP(p, [i.l, 0]), snN(i)) < 12, hint: () => [note([0.6, -2.6], 'n has length 1')] },
  ],
});

interface NmI { e: [number, number]; d: [number, number]; a: 0 | 90; order: number[]; answer: number }
const nmOpts = (i: NmI): V2[] => {
  const tip = addP(i.e, i.d), c1 = perpP(tip), c2 = perpP(i.d), nn: V2 = i.a === 0 ? [0, 1] : [-1, 0], t: V2 = i.a === 0 ? [1, 0] : [0, 1];
  const jt = (v: V2): V2 => [dotP(c1, v), dotP(c2, v)];
  return [jt(nn), jt(t), nn, perpP(jt(nn))];
};
const noMotion = defineProbe<NmI, number>({
  id: 'control.slot-constraint/no-motion-torque', concept: 'control.slot-constraint', pattern: 'pick-picture', prompt: 'Which joint torque causes no motion?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { e: r.pick(NT_E), d: r.pick(NT_D), a: r.pick([0, 90] as const), order: r.shuffle([0, 1, 2, 3]), answer: 0 }, tip = addP(i.e, i.d), o = nmOpts(i);
      if (tip[0] < 1 || tip[0] > 4 || Math.abs(tip[1]) > 2.4 || o.some((v) => lenP(v) < 0.5)) continue;
      if (o.some((v, a) => o.some((w, b) => a < b && angBetween(v, w) < 25)) || o.slice(1).some((v) => angBetween(v, mulP(o[0]!, -1)) < 25)) continue;
      return { ...i, answer: i.order.indexOf(0) };
    }
  },
  scene: (i) => { const tip = addP(i.e, i.d), nn: V2 = i.a === 0 ? [0, 1] : [-1, 0]; return scene2([-1.5, -3.2, 7, 4], grid(1, 1), ...slotLine(tip, i.a, 1.8), armE([[0, 0], i.e, tip]), arr(tip, addP(tip, nn), 'accent', 'n'),
    txt([5.4, 3.5], 'tip in a slot', 'given', 15), txt([5.4, 2.8], 'cards: (τ₁, τ₂)', 'given', 14)); },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => { const v = mulP(unitP(nmOpts(i)[k]!), 1.6); return scene2([-2.4, -2.4, 2.4, 2.4], ...tauPlane([0, 0], 2), arr([0, 0], v, 'accent', undefined, 3.5)); }) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([5.4, -2.6], `∝ Jᵀn = (${n(nmOpts(i)[0]![0])}, ${n(nmOpts(i)[0]![1])})`, 15)],
  hints: (i) => { const tip = addP(i.e, i.d); return [
    [ring(tip, 0.35)],
    [note([5.4, 2.1], 'push walls only', 14)],
    [note([5.4, 1.4], 'τ = Jᵀ n λ', 16)],
    [note([5.4, 0.7], `columns ⟂ (p − joint)`, 13)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.order[p] === 1, hint: () => [note([5.4, -1.6], 'that slides along the slot')] },
    { test: (p, i) => i.order[p] === 2, hint: () => [note([5.4, -1.6], 'n is a force, map it')] },
  ],
});

interface ShI { q: [number, number]; a: number; dq: number }
const SH_L = [1.2, 1];
const SH_P = mkPlot(0, 3, -1.2, 1.2, 6);
const shH = (i: ShI) => (t: number) => { const p0 = fk(SH_L, i.q).tip, p = fk(SH_L, [i.q[0], i.q[1] + (i.dq * t) / 3]).tip; return dotP(subP(p, p0), [-Math.sin(i.a * D), Math.cos(i.a * D)]); };
const sketchH = defineProbe<ShI, number[]>({
  id: 'control.slot-constraint/sketch-h', concept: 'control.slot-constraint', pattern: 'sketch-curve', prompt: 'Elbow turns: sketch h(t).', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { q: [r.pick([20, 40, 60]), r.pick([60, 80, 100])] as [number, number], a: r.pick([0, 30, -30, 60, 90]), dq: r.sign() * r.pick([60, 90]) }, hs = [1, 2, 3].map(shH(i));
      if (Math.max(...hs.map(Math.abs)) >= 0.35 && hs.every((h) => Math.abs(h) <= 1.15)) return i;
    }
  },
  scene: (i) => {
    const b: V2 = [11.6, -1.6], s = 1.5, tip0 = addP(b, mulP(fk(SH_L, i.q).tip, s)), nn = mulP([-Math.sin(i.a * D), Math.cos(i.a * D)], 0.9);
    const arcPts = Array.from({ length: 25 }, (_, k) => addP(b, mulP(fk(SH_L, [i.q[0], i.q[1] + (i.dq * k) / 24]).tip, s)));
    return scene2([-1.7, -3.6, 17.5, 4.2], ...axesP(SH_P, 't', 'h', [-1, -0.5, 0.5, 1], [1, 2, 3]),
      ...slotLine(tip0, i.a, 2.2), armE(fk(SH_L.map((l) => l * s), i.q, b).pts), arr(tip0, addP(tip0, nn), 'accent', 'n'),
      poly(arcPts, 'given', 2, true), ...[1, 2, 3].map((k): El2 => pt(arcPts[k * 8]!, 'given', `t=${k}`, 5)), txt([14.4, 3.6], `θ₂ turns ${i.dq > 0 ? '+' : '−'}${Math.abs(i.dq)}° in 3 s`, 'given', 14));
  },
  widget: () => skW(SH_P, 0, 3, 25),
  truth: (i) => skT(SH_P, shH(i), 0, 3, 25),
  reveal: (i) => [...curveP(SH_P, shH(i), 0, 3, 'truth', 3)],
  hints: (i) => {
    const b: V2 = [11.6, -1.6], s = 1.5, p3 = addP(b, mulP(fk(SH_L, [i.q[0], i.q[1] + i.dq / 3]).tip, s)), t0 = addP(b, mulP(fk(SH_L, i.q).tip, s));
    const nn: V2 = [-Math.sin(i.a * D), Math.cos(i.a * D)], foot = subP(p3, mulP(nn, shH(i)(1) * s));
    return [
      [ring(SH_P.P(0, 0), 0.4), note(SH_P.P(0.6, 0.35), 'h(0) = 0', 14)],
      [note([5, 3.6], 'h = distance along n', 14)],
      [seg(p3, foot, 'hint', 3), note(addP(p3, [0.9, -0.5]), '⟂ drop', 13)],
      [mark(SH_P.P(1, shH(i)(1)), 'h(1)')],
    ];
    void t0;
  },
  misconceptions: [
    { test: (p, i) => Math.sign(skV(SH_P, p, 8)) !== Math.sign(shH(i)(1)) && Math.abs(skV(SH_P, p, 8)) > 0.15, hint: () => [note([5, -3.0], 'check which side n points')] },
  ],
});
push(slotNormal, noMotion, sketchH);

// ═════════════ control.slot-controller ═════════════
interface PeL { qx: number; a: number; s: number }
const PE_L1 = 2, PE_L2 = 1.5;
const peTip = ({ qx, a, s }: PeL): V2 => clP(addP([qx, 0], mulP(u(a), s)));
const peEl = (i: PeL) => { const es = elbows(PE_L1, PE_L2, peTip(i)); if (!es) return null; return es[0][1] <= es[1][1] ? { down: es[0], up: es[1] } : { down: es[1], up: es[0] }; };
const placeElbow = defineProbe<PeL, V2>({
  id: 'control.slot-controller/place-elbow', concept: 'control.slot-controller', pattern: 'place-point', prompt: 'Place the elbow (elbow-down) for this s.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { qx: r.pick([2, 2.5]), a: r.pick([60, 75, 90, 105, 120]), s: r.pick([-1, -0.5, 0.5, 1, 1.5]) }, e = peEl(i);
      if (e && Math.abs(e.down[1] - e.up[1]) >= 0.5 && dst(e.down, [-1, 2.5]) > 1) return i;
    }
  },
  scene: (i) => { const q: V2 = [i.qx, 0], tip = peTip(i); return scene2([-2, -3, 5, 3.4], grid(1, 1), ...slotLine(q, i.a, 3), pt(q, 'fixed', 'q', 5), pt(tip, 'accent', `s = ${n(i.s)}`, 8),
    pt([0, 0], 'given', undefined, 7), txt([-1.3, 2.95], `l₁ = ${PE_L1}, l₂ = ${PE_L2}`, 'given', 16), txt([3.8, 3.0], 'elbow down', 'accent', 16)); },
  widget: () => ({ k: 'point', start: [-1, 2.5], snap: 0.1 }),
  truth: (i) => peEl(i)!.down,
  tolerance: 0.2,
  reveal: (i) => [armE([[0, 0], peEl(i)!.down, peTip(i)], 'truth', { opacity: 0.7 }), truthPoint(peEl(i)!.down, 'elbow')],
  hints: (i) => [
    [ring(peTip(i), 0.35), ring([0, 0], 0.35)],
    [note([-1.3, 2.4], `elbow ${PE_L1} from base`, 14)],
    [circ([0, 0], PE_L1, 'hint', true), circ(peTip(i), PE_L2, 'hint', true)],
    [mark(peEl(i)!.up, 'up: not this')],
  ],
  misconceptions: [
    { test: (p, i) => dst(p, peEl(i)!.up) < 0.25, hint: () => [note([3.8, 2.4], 'that’s elbow-up')] },
    { test: (p) => Math.abs(lenP(p) - PE_L1) > 0.3, hint: () => [note([3.8, 2.4], `the elbow is ${PE_L1} out`)] },
  ],
});

interface T1I { qx: number; a: number }
const t1Of = (i: T1I) => (s: number) => { const e = peEl({ ...i, s }); return e ? angOf(e.down) : NaN; };
/** A plot whose bottom edge sits at world y = 0. */
const mkPlot0 = (x0: number, x1: number, lo: number, hi: number, H = 6) => mkPlot(x0, x1, lo, hi, H, 10, (H / (hi - lo)) * ((lo <= 0 && hi >= 0 ? 0 : lo) - lo));
const t1Plot = memo((i: T1I) => { const ys = Array.from({ length: 31 }, (_, k) => t1Of(i)(-1.2 + (2.4 * k) / 30)); const lo = Math.floor((Math.min(...ys) - 10) / 15) * 15, hi = Math.ceil((Math.max(...ys) + 10) / 15) * 15; return mkPlot0(-1.2, 1.2, lo, hi, 6); });
const sketchT1 = defineProbe<T1I, number[]>({
  id: 'control.slot-controller/sketch-theta1', concept: 'control.slot-controller', pattern: 'sketch-curve', prompt: 'Sketch θ₁(s) as the tip slides.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { qx: r.pick([2, 2.3, 2.6]), a: r.pick([60, 90, 120]) }, ys = Array.from({ length: 31 }, (_, k) => t1Of(i)(-1.2 + (2.4 * k) / 30));
      if (ys.every(Number.isFinite) && Math.max(...ys) - Math.min(...ys) >= 20) return i;
    }
  },
  scene: (i) => {
    const p = t1Plot(i), b: V2 = [12.6, 3.0], s = 1.0, q: V2 = addP(b, [i.qx * s, 0]), e0 = peEl({ ...i, s: 0 })!.down;
    return scene2([-1.7, -1.6, 17.6, 7.4], ...axesP(p, 's', 'θ₁', intTicks(p.lo, p.hi, 30).filter((v) => v > p.lo), [-1, -0.5, 0.5, 1], (v) => `${n(v)}°`),
      ...slotLine(q, i.a, 1.4), armE([b, addP(b, mulP(e0, s)), q]), pt(q, 'accent', 's = 0', 6), arr(q, addP(q, mulP(u(i.a), 0.9)), 'accent', '+s'),
      txt([14.4, 6.2], 'elbow down', 'given', 15), pt(p.P(0, angOf(e0)), 'accent', undefined, 7));
  },
  widget: (i) => skW(t1Plot(i), -1.2, 1.2, 25),
  truth: (i) => skT(t1Plot(i), t1Of(i), -1.2, 1.2, 25),
  reveal: (i) => curveP(t1Plot(i), t1Of(i), -1.2, 1.2, 'truth', 3),
  hints: (i) => { const p = t1Plot(i); return [
    [ring(p.P(0, t1Of(i)(0)), 0.4), note(p.P(0.4, t1Of(i)(0) + (p.hi - p.lo) * 0.08), 'θ₁ at s = 0', 13)],
    [note([5, 6.6], i.a < 90 ? '+s: tip climbs' : i.a > 90 ? '+s: up and in' : '+s: straight up', 14)],
    [mark(p.P(-1, t1Of(i)(-1)), 's = −1')],
    [mark(p.P(1, t1Of(i)(1)), 's = 1')],
  ]; },
  misconceptions: [
    { test: (p, i) => Math.sign(p[24]! - p[0]!) !== Math.sign(t1Of(i)(1.2) - t1Of(i)(-1.2)), hint: () => [note([5, 6.0], 'up the slot: θ₁ grows?')] },
  ],
});
push(placeElbow, sketchT1);

// ═════════════ control.slot-in-workspace ═════════════
interface SwI { qx: number; a: number; order: number[]; answer: number }
const SW_V: Box = [-0.8, -2.4, 4.2, 2.4];
const swCurveTheta = (i: { qx: number; a: number }) => Array.from({ length: 31 }, (_, k) => { const e = peEl({ ...i, s: -1.2 + (2.4 * k) / 30 }); return e ? [angOf(e.down), wrapD(angOf(subP(peTip({ ...i, s: -1.2 + (2.4 * k) / 30 }), e.down)) - angOf(e.down))] as V2 : null; }).filter((x): x is V2 => !!x);
const swShape = (i: SwI, k: number): El2[] => {
  const q: V2 = [i.qx, 0];
  if (k === 0) return [seg(addP(q, mulP(u(i.a), -1.8)), addP(q, mulP(u(i.a), 1.8)), 'accent', 3)];
  if (k === 1) return [seg(addP(q, mulP(u(i.a + 90), -1.8)), addP(q, mulP(u(i.a + 90), 1.8)), 'accent', 3)];
  if (k === 2) return [poly(Array.from({ length: 25 }, (_, j) => clP(mulP(u(-50 + (100 * j) / 24), i.qx))), 'accent', 3)];
  const c = swCurveTheta(i), xs = c.map((p) => p[0]), ys = c.map((p) => p[1]), sx = Math.max(...xs) - Math.min(...xs) || 1, sy = Math.max(...ys) - Math.min(...ys) || 1;
  return [poly(c.map((p) => clP([q[0] - 1 + ((p[0] - Math.min(...xs)) / sx) * 2, -1.8 + ((p[1] - Math.min(...ys)) / sy) * 3.6])), 'accent', 3)];
};
const swPick = defineProbe<SwI, number>({
  id: 'control.slot-in-workspace/slot-shape', concept: 'control.slot-in-workspace', pattern: 'pick-picture', prompt: 'Which (x, y) picture is this slot?', difficulty: 2,
  generate: (r) => { const order = r.shuffle([0, 1, 2, 3]); return { qx: r.pick([2, 2.3]), a: r.pick([60, 90, 120]), order, answer: order.indexOf(0) }; },
  scene: (i) => {
    const c = swCurveTheta(i), xs = c.map((p) => p[0]), ys = c.map((p) => p[1]);
    const p = mkPlot0(Math.floor(Math.min(...xs) / 15) * 15 - 15, Math.ceil(Math.max(...xs) / 15) * 15 + 15, Math.floor(Math.min(...ys) / 15) * 15 - 15, Math.ceil(Math.max(...ys) / 15) * 15 + 15, 6);
    return scene2([-1.7, -1.4, 16.5, 7.4], ...axesP(p, 'θ₁', 'θ₂', [], [], (v) => `${n(v)}°`), poly(c.map((v) => clP(p.P(v[0], v[1]))), 'accent', 3),
      txt([5, 6.9], 'joint-space slot', 'given', 15), txt([13.6, 4.6], `q = (${n(i.qx)}, 0)`, 'given', 17), txt([13.6, 3.8], `α = ${i.a}°`, 'given', 17), txt([13.6, 2.6], 'l₁ = 2, l₂ = 1.5', 'given', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(SW_V, grid(1), pt([0, 0], 'given', undefined, 6), txt([3.9, -0.3], 'x', 'fixed', 13), txt([0.3, 2.2], 'y', 'fixed', 13), ...swShape(i, k))) }),
  truth: (i) => i.answer,
  reveal: () => [truthText([13.6, 1.2], 'a straight line', 17)],
  hints: (i) => [
    [box([13.6, 4.2], 3.4, 1.6)],
    [note([13.6, 1.8], 'x = tool position', 14)],
    [note([13.6, 1.1], `line through q`, 14)],
    [note([13.6, 0.4], `at α = ${i.a}°`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 3, hint: () => [note([5, -0.9], 'curved only in θ')] },
    { test: (p, i) => i.order[p] === 1, hint: () => [note([5, -0.9], 'check the slot angle')] },
  ],
});

const WL_LBL = ['(x, y)', '(θ₁, θ₂)', '(r, φ)'];
const wlCard = (k: number): Scene2 => {
  const els: El2[] = k === 2 ? [...[0.8, 1.6].map((r) => circ([0, 0], r, 'fixed')), ...[0, 45, 90, 135].map((a) => seg(mulP(u(a), -2), mulP(u(a), 2), 'fixed', 1))] : [grid(0.5)];
  return scene2([-2.4, -2.2, 2.4, 2.2], ...els, txt([0, 1.85], WL_LBL[k]!, 'accent', 24));
};
const whichLinear = defineProbe<{ qx: number; a: number; order: number[]; answer: number }, number>({
  id: 'control.slot-in-workspace/which-coordinates', concept: 'control.slot-in-workspace', pattern: 'pick-picture', prompt: 'In which coordinates is the slot a line?', difficulty: 2,
  generate: (r) => { const order = r.shuffle([0, 1, 2]); return { qx: r.pick([2, 2.3]), a: r.pick([60, 75, 105, 120]), order, answer: order.indexOf(0) }; },
  scene: (i) => { const q: V2 = [i.qx, 0], e = peEl({ ...i, s: 0.6 })!.down; return scene2([-1.5, -2.8, 6, 3.2], grid(1), ...slotLine(q, i.a, 2.4), armE([[0, 0], e, peTip({ ...i, s: 0.6 })]),
    txt([4.6, 2.6], 'h = (p − q)·n', 'given', 16), txt([4.6, -2.3], 'not through base', 'given', 14)); },
  widget: ({ order }) => ({ k: 'choice', options: order.map(wlCard) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([4.6, 1.2], 'tool (x, y)', 18)],
  hints: (i) => [
    [ring(peTip({ ...i, s: 0.6 }), 0.35)],
    [note([4.6, 1.9], 'p: tool point', 14)],
    [note([4.6, 1.2], 'h linear in p', 14)],
    [note([4.6, 0.5], 'θ via sin, cos', 13)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([4.6, -1.6], 'in θ the slot curves')] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([4.6, -1.6], 'misses the origin: curves')] },
  ],
});
push(swPick, whichLinear);
