// Control, part 1: tracking, open loop vs feedback, computed torque, gains, PD and integral
// action, augmented PD, model errors, workspace (tool-coordinate) control and constrained
// motion (walls and slots). Almost every probe is a picture of a closed loop: you sketch the
// error curve, place an eigenvalue or an elbow, or pick the plot that the law produces.
// Every truth is simulated (RK4) or computed with @crucible/math.
import {
  defineProbe, scene2, ring, nudge, note, box, mark,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, PI, DEG,
  type El2, type V2, type Role, type Scene2, type ProbeDef,
} from '../kit.ts';
import { rk4, clamp, angleDiff, twoLinkM, twoLinkAccel, twoLinkDefault, inv, mul, transpose, symEig, planarJacobian, type Mat } from '@crucible/math';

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
/** The value (in plot units) of sketch sample k. */
const skV = (p: Plot, ys: readonly number[], k: number) => (ys[k]! - p.Y(p.lo)) / (p.Y(p.hi) - p.Y(p.lo)) * (p.hi - p.lo) + p.lo;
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
const olSketch = defineProbe<OlI, number[]>({
  id: 'control.open-loop-torque/sketch-offset', concept: 'control.open-loop-torque', pattern: 'sketch-curve', prompt: 'Replay the model torque: sketch θ(t).', difficulty: 2,
  generate: (r) => olGen(r),
  scene: (i) => scene2(TR_P.view, ...axesP(TR_P, 't', 'θ', [-2, -1, 1, 2], intTicks(0, 6)),
    ...curveP(TR_P, thD(i), 0, 6, 'given', 2.5, true), txt(TR_P.P(5.4, thD(i)(5.4) + 0.45), 'θ_d(t)', 'given', 16),
    pt(TR_P.P(0, thD(i)(0) + i.d), 'accent', 'θ(0)', 8),
    txt([5, 3.1], 'τ = M θ̈_d', 'accent', 22), txt([5, 2.45], 'no gravity', 'given', 14)),
  widget: () => skW(TR_P),
  truth: (i) => skT(TR_P, (t) => thD(i)(t) + i.d),
  reveal: (i) => [...curveP(TR_P, (t) => thD(i)(t) + i.d, 0, 6, 'truth', 3), truthText([5, -3.0], 'same gap forever', 15)],
  hints: (i) => {
    const s = TR_P.P(0, thD(i)(0) + i.d), d0 = TR_P.P(0, thD(i)(0));
    return [
      [ring(s, 0.45), seg(s, d0, 'hint', 3), note(addP(s, [1.2, 0.4]), 'gap at start', 14)],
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
      txt([5, 3.1], 'τ = M θ̈_d + C θ̇_d + N', 'given', 18), txt([5, 2.45], 'exact model', 'given', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => plotCard(OL_P, 't', 'e', [{ f: olFate(k, i.d, i.v), role: 'accent' }])) }),
  truth: (i) => i.answer,
  reveal: (i) => curveP(OL_P, olFate(i.kinds[i.answer]!, i.d, i.v), 0, 6, 'truth', 3),
  hints: (i) => [
    [ring(OL_P.P(0, i.d), 0.45), note([5, -3.0], 'start error', 15)],
    [note([5, -3.0], 'model torque: ë = 0', 15)],
    [note([5, -3.0], 'ë = 0: e is a line', 15)],
    [note([5, -3.0], 'slope stays ė(0)', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'decay' || i.kinds[p] === 'wobble', hint: () => [note([5, -2.3], 'no feedback, no correction')] },
  ],
});
push(olSketch, olPick);

// ═════════════ control.feedback-idea ═════════════
interface GuI { g: number; h: number }
const GU_P = mkPlot(0, 6, -2.2, 2.2);
const guF = ({ g, h }: GuI) => (t: number) => (t < 1 - 1e-9 ? 0 : g * 0.5 ** ((t - 1) / h));
const gustSketch = defineProbe<GuI, number[]>({
  id: 'control.feedback-idea/sketch-gust', concept: 'control.feedback-idea', pattern: 'sketch-curve', prompt: 'Sketch the error with feedback on.', difficulty: 2,
  generate: (r) => ({ g: r.sign() * r.pick([1.2, 1.5, 1.8]), h: r.pick([0.5, 1]) }),
  scene: (i) => scene2(GU_P.view, ...axesP(GU_P, 't', 'e', [-2, -1, 1, 2], intTicks(0, 6)),
    seg(GU_P.P(0, 0), GU_P.P(1, 0), 'accent', 3), arr(GU_P.P(1, 0), GU_P.P(1, i.g), 'accent', 'gust'),
    ...curveP(GU_P, () => i.g, 1, 6, 'given', 2, true), txt(GU_P.P(5, i.g + (i.g > 0 ? 0.35 : -0.35)), 'no feedback', 'given', 14),
    txt([5, 3.1], `feedback halves e every ${n(i.h)} s`, 'given', 16)),
  widget: () => skW(GU_P),
  truth: (i) => skT(GU_P, guF(i)),
  reveal: (i) => curveP(GU_P, guF(i), 1, 6, 'truth', 3),
  hints: (i) => [
    [ring(GU_P.P(1, i.g), 0.45), note(GU_P.P(2.2, i.g * 1.15), 'gust hits', 14)],
    [nudge(GU_P.P(1.2, i.g), GU_P.P(1.6, i.g * 0.55), 'shrinks')],
    [mark(GU_P.P(1 + i.h, i.g / 2), 'half')],
    [mark(GU_P.P(1 + 2 * i.h, i.g / 4), 'quarter')],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(skV(GU_P, p, 30) - i.g) < 0.5, hint: () => [note([5, -3.0], 'feedback fights the error')] },
    { test: (p) => Math.abs(skV(GU_P, p, 2)) > 0.5, hint: () => [note([5, -3.0], 'no error before the gust')] },
  ],
});

const LOOP_TILES = ['measure θ', 'compare with θ_d', 'compute torque', 'apply torque'];
const LOOP_SLOTS: V2[] = [[0, 2.2], [2.6, 0], [0, -2.2], [-2.6, 0]];
const loopOrder = defineProbe<{ shown: number[]; q: number }, number[]>({
  id: 'control.feedback-idea/order-loop', concept: 'control.feedback-idea', pattern: 'order-steps', prompt: 'Order the loop, starting with measuring.', difficulty: 1,
  generate: (r) => ({ shown: scramble(r, 4), q: r.pick([30, 45, 60, 120, 135]) }),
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
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  reveal: () => LOOP_TILES.map((t, k): El2 => truthText(addP(LOOP_SLOTS[k]!, [0, -0.75]), t, 13)),
  hints: () => [
    [ring([-7, -1.5], 0.5), note([-7, 2.6], 'read sensor first', 14)],
    [note(addP(LOOP_SLOTS[1]!, [0, 0.8]), 'then the gap', 14)],
    [note(addP(LOOP_SLOTS[3]!, [0, 0.8]), 'motor acts last', 14)],
    [note(addP(LOOP_SLOTS[0]!, [0, -0.75]), 'measure θ', 13)],
  ],
  misconceptions: [
    { test: (p, { shown }) => shown[p[0]!] !== 0, hint: () => [note([-3.5, 3.0], 'you can’t compare unmeasured')] },
  ],
});
push(gustSketch, loopOrder);

// ═════════════ control.computed-torque ═════════════
interface CtI { e0: number; kp: number; kv: number }
const CT_GAINS: [number, number][] = [[4, 4], [4, 2], [9, 3], [9, 6], [4, 1.6], [1, 2]];
const CT_P = mkPlot(0, 5, -1.3, 1.3);
const ctE = memo(({ e0, kp, kv }: CtI) => so2(kv, kp, e0, 0, 6));
const ctSketch = defineProbe<CtI, number[]>({
  id: 'control.computed-torque/sketch-error', concept: 'control.computed-torque', pattern: 'sketch-curve', prompt: 'Sketch the error e(t).', difficulty: 2,
  generate: (r) => { const [kp, kv] = r.pick(CT_GAINS); return { e0: r.sign() * r.pick([0.5, 0.8, 1]), kp, kv }; },
  scene: (i) => scene2(CT_P.view, ...axesP(CT_P, 't', 'e', [-1, -0.5, 0.5, 1], intTicks(0, 5)),
    pt(CT_P.P(0, i.e0), 'accent', 'e(0)', 8), txt(addP(CT_P.P(0, i.e0), [1.6, -0.45 * Math.sign(i.e0)]), 'ė(0) = 0', 'accent', 14),
    txt([5.6, 3.35], `ë + ${n(i.kv)} ė + ${n(i.kp)} e = 0`, 'given', 22)),
  widget: () => skW(CT_P),
  truth: (i) => skT(CT_P, (t) => ctE(i)(t)[0]!),
  reveal: (i) => curveP(CT_P, (t) => ctE(i)(t)[0]!, 0, 5, 'truth', 3),
  hints: (i) => {
    const z = i.kv / (2 * Math.sqrt(i.kp)), s = CT_P.P(0, i.e0);
    return [
      [ring(s, 0.4), box([5.6, 3.35], 6.4, 0.8)],
      [nudge(addP(s, [0.3, 0]), CT_P.P(0.9, i.e0 * 0.35), 'pulled to 0')],
      [note([5.6, -3.4], z >= 1 ? 'ζ ≥ 1: no overshoot' : `ζ = ${n(z)}: overshoots`, 15)],
      [mark(CT_P.P(1, ctE(i)(1)[0]!), 't = 1')],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(skV(CT_P, p, 30)) > 0.3, hint: () => [note([5.6, -2.8], 'the error dies out')] },
    { test: (p, i) => i.kv / (2 * Math.sqrt(i.kp)) < 0.9 && p.every((y) => y * Math.sign(i.e0) >= -0.05), hint: () => [note([5.6, -2.8], 'light damping: it overshoots')] },
  ],
});

interface NoMI { kp: number; kv: number; t2f: number; kinds: string[]; answer: number }
const NM_P = mkPlot(0, 6, -0.9, 1.15, 5);
const m11 = (t2: number) => M2([0, t2 * D])[0]![0]!;
const nmCurve = memo(({ kp, kv, m }: { kp: number; kv: number; m: number }) => so2(kv / m, kp / m, 1, 0, 6.5));
const nmPair = (i: NoMI, k: string): [number, number] => {
  const mf = m11(i.t2f), ms = m11(0);
  return k === 'right' ? [mf, ms] : k === 'same' ? [1, 1] : [ms, mf];
};
const nmF = (i: NoMI, m: number) => (t: number) => nmCurve({ kp: i.kp, kv: i.kv, m })(t)[0]!;
const noMPick = defineProbe<NoMI, number>({
  id: 'control.computed-torque/pick-no-m', concept: 'control.computed-torque', pattern: 'pick-picture', prompt: 'Drop M(θ): which plot shows the error?', difficulty: 3,
  generate: (r) => { const [kp, kv] = r.pick([[4, 4], [4, 3], [6.25, 5]] as [number, number][]); const s = shuffled(r, 'right', ['same', 'swap']); return { kp, kv, t2f: r.pick([140, 150, 160]), kinds: s.options, answer: s.answer }; },
  scene: (i) => {
    const fold = fk([2, 2], [20, i.t2f], [-4.5, -1.6]).pts, str = fk([2, 2], [20, 0], [0.6, -1.6]).pts;
    return scene2([-7, -2.8, 7, 3.4],
      txt([0, 2.8], `τ = (θ̈_d − ${n(i.kv)}ė − ${n(i.kp)}e) + Cθ̇ + N`, 'given', 20), txt([0, 2.05], 'M(θ) factor removed', 'accent', 15),
      armE(fold), txt([-5, -2.4], `folded: M = ${n(m11(i.t2f), 1)}`, 'given', 15),
      armE(str), txt([2.2, -2.4], `stretched: M = ${n(m11(0), 1)}`, 'given', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => { const [a, b] = nmPair(i, k); return plotCard(NM_P, 't', 'e', [{ f: nmF(i, a), role: 'given' }, { f: nmF(i, b), role: 'accent' }], [txt([7.5, 4.6], 'folded', 'given', 13), txt([7.5, 3.9], 'stretched', 'accent', 13)]); }) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([0, 1.2], 'heavy: slow, bouncy', 16)],
  hints: (i) => [
    [box([0, 2.8], 11, 0.8)],
    [note([0, 1.3], `M ë + ${n(i.kv)}ė + ${n(i.kp)}e = 0`, 16)],
    [note([0, 0.6], 'bigger M: slower', 15)],
    [note([0, -0.1], `stretched: ω = √(${n(i.kp)}/${n(m11(0), 1)})`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'same', hint: () => [note([0, 0.6], 'without M, posture matters')] },
    { test: (p, i) => i.kinds[p] === 'swap', hint: () => [note([0, 0.6], 'heavier pose responds slower')] },
  ],
});

const KP_W = [1, 1.5, 2, 2.5, 3];
const KP_P = mkPlot(0, 6, -1.3, 1.3);
const kpSet = defineProbe<{ w: number }, number>({
  id: 'control.computed-torque/set-kp', concept: 'control.computed-torque', pattern: 'set-value', prompt: 'Set K_p for this error frequency.', difficulty: 2,
  generate: (r) => ({ w: r.pick(KP_W) }),
  scene: ({ w }) => scene2(KP_P.view, ...axesP(KP_P, 't', 'e', [-1, 1], intTicks(0, 6)),
    ...curveP(KP_P, (t) => Math.cos(w * t), 0, 6, 'given', 2.5, true),
    txt([5, 3.35], 'ë + K_p e = 0', 'given', 22), txt([5, -3.35], `want ω = ${n(w)} rad/s`, 'accent', 18)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, display: 'slider' }),
  truth: ({ w }) => w * w,
  reveal: ({ w }) => [truthText([5, 2.4], `K_p = ${n(w * w)}`, 22)],
  hints: ({ w }) => [
    [box([5, -3.35], 5.2, 0.8)],
    [note([5, 2.4], 'e = cos(√K_p t)', 16)],
    [note([5, 1.8], `K_p between ${n(Math.floor(w * w))} and ${n(Math.ceil(w * w + 0.01))}`, 15)],
    [note([5, 1.2], `√K_p = ${n(w)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { w }) => Math.abs(p - w) < 0.13 && w !== 1, hint: () => [note([5, 0.6], 'K_p is ω squared')] },
    { test: (p, { w }) => Math.abs(p - 2 * w) < 0.13 && w !== 2, hint: () => [note([5, 0.6], 'ω = √K_p, not K_p/2')] },
  ],
});
push(ctSketch, noMPick, kpSet);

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
const TF_P = mkPlot(0, 4, -5, 5);
const tfb = ({ w, e0 }: TfI) => (t: number) => e0 * w * w * Math.exp(-w * t) * (w * t - 1);
const tfbSketch = defineProbe<TfI, number[]>({
  id: 'control.feedforward-feedback/sketch-feedback', concept: 'control.feedforward-feedback', pattern: 'sketch-curve', prompt: 'Sketch the feedback torque τ_fb(t).', difficulty: 3,
  generate: (r) => ({ w: r.pick([2, 3]), e0: r.sign() * r.pick([0.4, 0.5]), A: r.pick([2, 3]) }),
  scene: (i) => scene2(TF_P.view, ...axesP(TF_P, 't', 'τ', [-4, -2, 2, 4], intTicks(0, 4)),
    ...curveP(TF_P, (t) => -i.A * Math.sin(2 * t), 0, 4, 'given', 2, true), txt(TF_P.P(3.6, -i.A * Math.sin(7.2) - 0.8), 'τ_ff', 'given', 15),
    txt([5, 3.5], `K_p = ${n(i.w * i.w)}, K_v = ${n(2 * i.w)}, M = 1`, 'given', 17), txt([5, -3.5], `e(0) = ${n(i.e0)}, ė(0) = 0`, 'accent', 17)),
  widget: () => skW(TF_P),
  truth: (i) => skT(TF_P, tfb(i)),
  reveal: (i) => curveP(TF_P, tfb(i), 0, 4, 'truth', 3),
  hints: (i) => [
    [ring(TF_P.P(0, 0), 0.4), note([2, 2.4 * -Math.sign(i.e0)], 'τ_fb = −K_v ė − K_p e', 14)],
    [nudge([0.3, TF_P.Y(-i.e0 * i.w * i.w * 0.4)], [0.3, TF_P.Y(-i.e0 * i.w * i.w * 0.95)], 'starts at −K_p e(0)')],
    [note([7.5, -2.6 * Math.sign(-i.e0)], 'fades as e → 0', 15)],
    [mark(TF_P.P(0, -i.e0 * i.w * i.w), `${n(-i.e0 * i.w * i.w)}`)],
  ],
  misconceptions: [
    { test: (p, i) => Math.sign(skV(TF_P, p, 0)) === Math.sign(i.e0) && Math.abs(skV(TF_P, p, 0)) > 0.5, hint: () => [note([5, 2.6], 'it pushes against e(0)')] },
    { test: (p, i) => rmsA(p, skT(TF_P, (t) => -i.A * Math.sin(2 * t))) < 1, hint: () => [note([5, 2.6], 'that is τ_ff, not τ_fb')] },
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

interface GsI { g: [number, number, number, number][] }
const GS_V: Box = [-2.6, -2.4, 2.6, 3.2];
const gsOk = (g: readonly number[]) => g.every((x) => x > 0);
const gainCard = (g: readonly number[]): Scene2 => scene2(GS_V, seg([-2.4, 0], [2.4, 0], 'fixed', 1.5),
  ...g.map((h, k): El2 => ({ k: 'bar', x: -1.8 + k * 1.2, h: h * 0.7, w: 0.7, role: k < 2 ? 'given' : 'accent' })),
  ...g.map((h, k): El2 => txt([-1.8 + k * 1.2, h >= 0 ? -0.4 : 0.4], n(h), 'given', 14)),
  txt([-1.2, 2.9], 'K_p', 'given', 16), txt([1.2, 2.9], 'K_v', 'accent', 16));
const gainPick = defineProbe<GsI, number[]>({
  id: 'control.computed-torque-stability/pick-stable-gains', concept: 'control.computed-torque-stability', pattern: 'pick-picture', prompt: 'Pick every gain set that converges.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const g = Array.from({ length: 4 }, () => Array.from({ length: 4 }, () => (r() < 0.75 ? r.pick([1, 2, 3]) : r.pick([-2, -1, 0]))) as [number, number, number, number]);
      const k = g.filter(gsOk).length; if (k >= 1 && k <= 3) return { g };
    }
  },
  scene: () => scene2([-5, -3, 5, 3], txt([0, 2.2], 'ë + K_v ė + K_p e = 0', 'given', 22), txt([0, 1.3], 'K_p, K_v diagonal', 'given', 16),
    txt([0, 0.2], 'bars: diagonal entries', 'given', 15), ...eigPlane().slice(2, 2), seg([-3, -1.8], [3, -1.8], 'fixed', 1.5), txt([3.3, -1.8], 'Re', 'fixed', 13)),
  widget: ({ g }) => ({ k: 'pick', options: g.map(gainCard) }),
  truth: ({ g }) => g.map((x, k) => (gsOk(x) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ g }) => [truthText([0, -1.0], `${g.filter(gsOk).length} converge`, 18)],
  hints: () => [
    [box([0, 2.2], 6.2, 0.8)],
    [nudge([0, -1.8], [-2.5, -1.8], 'roots go left')],
    [note([0, -0.6], 'zero: no pull', 15)],
    [note([0, -2.5], 'every bar above 0', 15)],
  ],
  misconceptions: [
    { test: (p, { g }) => p.some((k) => g[k]!.some((x) => x === 0)), hint: () => [note([0, -1.2], 'zero gain never converges')] },
    { test: (p, { g }) => p.some((k) => g[k]!.some((x) => x < 0)), hint: () => [note([0, -1.2], 'negative gain pushes away')] },
  ],
});

interface HfI { a: number; b: number; c: number; beta: number; v: [number, number] }
const hfAB = ({ a, b, c, beta, v }: HfI) => ({ al: cl(a * v[0] ** 2 + b * v[1] ** 2 + 2 * c * v[0] * v[1]), be: beta });
const hfRoot = (i: HfI): V2 => { const { al, be } = hfAB(i); return [cl(-be / 2), cl(Math.sqrt(Math.max(0, al - (be * be) / 4)))]; };
const hfPlace = defineProbe<HfI, V2>({
  id: 'control.computed-torque-stability/eigvec-root', concept: 'control.computed-torque-stability', pattern: 'place-point', prompt: 'Place the upper root λ.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i: HfI = { a: r.int(2, 5), b: r.int(2, 5), c: r.pick([-1, 0, 1]), beta: r.pick([1, 2]), v: r.pick([[1, 0], [0, 1], [0.6, 0.8], [0.8, 0.6]] as [number, number][]) };
      const { al } = hfAB(i); if (al - i.beta * i.beta / 4 >= 0.8 && Math.sqrt(al - i.beta ** 2 / 4) <= 2.8) return i;
    }
  },
  scene: (i) => scene2([-6.5, -3.2, 2.5, 3.2], ...eigPlane(),
    txt([-5.2, 2.6], 'K_p =', 'given', 16), mat([-4.6, 3.05], [[i.a, i.c], [i.c, i.b]], 'given', 26),
    txt([-5.2, 1.0], 'K_v =', 'given', 16), mat([-4.6, 1.45], [[i.beta, 0], [0, i.beta]], 'given', 26),
    txt([-5.2, -0.6], 'v₁ =', 'accent', 16), mat([-4.6, -0.15], [[i.v[0]], [i.v[1]]], 'accent', 26),
    txt([-4.4, -2.0], 'α = v₁ᵀK_p v₁', 'given', 15), txt([-4.4, -2.6], 'β = v₁ᵀK_v v₁', 'given', 15)),
  widget: () => ({ k: 'point', start: [1, 1], snap: 0.1 }),
  truth: (i) => hfRoot(i),
  tolerance: 0.25,
  reveal: (i) => { const [x, y] = hfRoot(i); return [truthPoint([x, y], 'λ'), truthPoint([x, -y]), truthText([-1.5, -2.8], 'left half-plane', 15)]; },
  hints: (i) => {
    const { al, be } = hfAB(i);
    return [
      [box([-4.4, -2.3], 3.8, 1.3)],
      [nudge([0.8, -1.4], [-1.0, -1.4], 'Re = −β/2 < 0')],
      [seg([-be / 2, -3.1], [-be / 2, 3.1], 'hint', 2, true)],
      [note([-1.6, 2.6], `α = ${n(al)}, β = ${n(be)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p[0] > 0.1, hint: () => [note([0.9, 2.0], 'β > 0: real part negative')] },
    { test: (p, i) => Math.hypot(p[0] - hfRoot(i)[0], p[1] + hfRoot(i)[1]) < 0.25, hint: () => [note([0.9, 2.0], 'the upper one, Im > 0')] },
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

interface HkI { kp: number }
const hkT = (kp: number) => 10 / Math.sqrt(kp);
const hkPlot = memo(({ kp }: HkI) => mkPlot(0, hkT(kp), -0.5, 1.2));
const hkE = memo(({ kp }: HkI) => so2(Math.sqrt(kp), kp, 1, 0, hkT(kp) + 0.5));
const halveKv = defineProbe<HkI, number[]>({
  id: 'control.gain-choice/halve-kv', concept: 'control.gain-choice', pattern: 'sketch-curve', prompt: 'Halve K_v: sketch the new error.', difficulty: 2,
  generate: (r) => ({ kp: r.pick([1, 2.25, 4]) }),
  scene: (i) => { const p = hkPlot(i), w = Math.sqrt(i.kp); return scene2(p.view, ...axesP(p, 't', 'e', [-0.5, 0.5, 1], intTicks(0, hkT(i.kp), hkT(i.kp) > 6 ? 2 : 1)),
    ...curveP(p, (t) => (1 + w * t) * Math.exp(-w * t), 0, p.x1, 'given', 2.5, true), txt(p.P(p.x1 * 0.3, 0.85), `K_v = ${n(2 * w)}`, 'given', 15),
    pt(p.P(0, 1), 'accent', 'e(0)', 7), txt([5, 3.6], `K_p = ${n(i.kp)}: K_v ${n(2 * w)} → ${n(w)}`, 'given', 20)); },
  widget: (i) => skW(hkPlot(i)),
  truth: (i) => skT(hkPlot(i), (t) => hkE(i)(t)[0]!),
  reveal: (i) => curveP(hkPlot(i), (t) => hkE(i)(t)[0]!, 0, hkPlot(i).x1, 'truth', 3),
  hints: (i) => { const p = hkPlot(i), w = Math.sqrt(i.kp), tz = (2 * PI) / (w * Math.sqrt(0.75)) / 4 + 0.35 / w; return [
    [ring(p.P(0, 1), 0.4), note([5, 2.8], 'ζ: 1 → ½', 16)],
    [nudge(p.P(tz * 0.8, 0.35), p.P(tz * 1.3, -0.2), 'dips below 0')],
    [seg(p.P(0, -0.16), p.P(p.x1, -0.16), 'hint', 1.5, true), note(p.P(p.x1 * 0.75, -0.32), 'dip ≈ 16%', 14)],
    [mark(p.P(tz, 0), 'crosses 0')],
  ]; },
  misconceptions: [
    { test: (p, i) => Math.min(...p.map((_, k) => skV(hkPlot(i), p, k))) > -0.04, hint: () => [note([5, -3.0], 'ζ < 1 means overshoot')] },
  ],
});

const GP: { kp: number; kv: number }[] = [{ kp: 4, kv: 4 }, { kp: 4, kv: 1 }, { kp: 1, kv: 0.5 }, { kp: 4, kv: 10 }, { kp: 9, kv: 6 }, { kp: 1, kv: 2 }, { kp: 9, kv: 1.5 }];
const GM_P = mkPlot(0, 6, -1, 1.2, 5);
const gmE = memo(({ kp, kv }: { kp: number; kv: number }) => so2(kv, kp, 1, 0, 6.5));
const matchPair = defineProbe<{ ids: number[]; answer: number }, number>({
  id: 'control.gain-choice/match-response', concept: 'control.gain-choice', pattern: 'pick-picture', prompt: 'Which step response has these gains?', difficulty: 3,
  generate: (r) => { const ids = r.shuffle(GP.map((_, k) => k)).slice(0, 4); return { ids, answer: r.int(0, 3) }; },
  scene: ({ ids, answer }) => { const g = GP[ids[answer]!]!; return scene2([-5, -3, 5, 3], txt([0, 1.4], `K_p = ${n(g.kp)}`, 'accent', 30), txt([0, -0.2], `K_v = ${n(g.kv)}`, 'accent', 30), txt([0, -1.9], 'ë + K_v ė + K_p e = 0', 'given', 18)); },
  widget: ({ ids }) => ({ k: 'choice', options: ids.map((k) => plotCard(GM_P, 't', 'e', [{ f: (t) => gmE(GP[k]!)(t)[0]!, role: 'accent' }])) }),
  truth: ({ answer }) => answer,
  reveal: ({ ids, answer }) => { const g = GP[ids[answer]!]!, z = g.kv / (2 * Math.sqrt(g.kp)); return [truthText([0, -2.7], z < 1 ? 'bounces' : 'no bounce', 18)]; },
  hints: ({ ids, answer }) => { const g = GP[ids[answer]!]!, w = Math.sqrt(g.kp), z = g.kv / (2 * w); return [
    [box([0, 0.6], 4.4, 3.2)],
    [note([0, 2.6], 'ω = √K_p sets speed', 15)],
    [note([3.4, 2.6], 'ζ = K_v/(2√K_p)', 15)],
    [note([0, -2.6], `ω = ${n(w)}, ζ = ${n(z)}`, 16)],
  ]; },
  misconceptions: [
    { test: (p, { ids, answer }) => { const a = GP[ids[answer]!]!, b = GP[ids[p]!]!; return (a.kv / (2 * Math.sqrt(a.kp)) < 1) !== (b.kv / (2 * Math.sqrt(b.kp)) < 1); }, hint: () => [note([3, -2.2], 'check ζ: bounce or not')] },
    { test: () => true, hint: () => [note([-3, -2.2], 'check ω: fast or slow')] },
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
  reveal: (i) => [...curveP(PE_P, (t) => i.th1 * (1 - peE(i)(t)[0]!), 0, 5, 'truth', 3), truthText(PE_P.P(3.5, 20), 'gravity cancelled', 15)],
  hints: (i) => [
    [box([13.6, 4.9], 4.4, 0.6), note([13.6, 3.5], 'sin θ cancels', 14)],
    [note(PE_P.P(2.5, -10), 'θ̈ = v: linear', 15)],
    [note(PE_P.P(2.5, 150), `ë + ${n(i.kv)}ė + ${n(i.kp)}e = 0`, 15)],
    [mark(PE_P.P(1, i.th1 * (1 - peE(i)(1)[0]!)), 't = 1')],
  ],
  misconceptions: [
    { test: (p, i) => skV(PE_P, p, 30) < i.th1 - 15, hint: () => [note(PE_P.P(2.5, 110), 'no sag: gravity is cancelled')] },
  ],
});

interface PsI { kinds: string[]; answer: number }
const PS_P = mkPlot(0, 5, -0.3, 1.7, 5);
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
push(pendStep, pendSame);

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
    ...curveP(IA_P, () => -i.d / 4, 0, 2, 'given', 3), arr(IA_P.P(2, 0.25), IA_P.P(2, 0.05), 'accent', '+ K_i ∫e'),
    txt([6, 2.4], `PD sags: load ${n(i.d)}`, 'given', 15), txt([6, 1.8], `K_p = 4, K_v = 4, K_i = ${n(i.ki)}`, 'given', 15)),
  widget: () => skW(IA_P, 2, 10, 25),
  truth: (i) => skT(IA_P, iaF(i), 2, 10, 25),
  reveal: (i) => [...curveP(IA_P, iaF(i), 2, 10, 'truth', 3), truthText([7, -3.0], 'offset gone', 15)],
  hints: (i) => [
    [ring(IA_P.P(2, -i.d / 4), 0.4), note(IA_P.P(3.4, -i.d / 4 - 0.12), 'steady sag', 14)],
    [nudge(IA_P.P(2.3, -i.d / 4), IA_P.P(3.6, -i.d / 8), '∫e keeps pushing')],
    [seg(IA_P.P(2, 0), IA_P.P(10, 0), 'hint', 3, true), note(IA_P.P(8, 0.12), 'ends at 0', 14)],
    [mark(IA_P.P(4, iaF(i)(4)), 't = 4')],
  ],
  misconceptions: [
    { test: (p) => Math.abs(skV(IA_P, p, 24)) > 0.07, hint: () => [note([6, -3.0], 'any offset keeps ∫e growing')] },
  ],
});

interface WuI { A: number }
const WU_P = mkPlot(0, 9, -1.6, 3.0);
const wuS = memo(({ A }: WuI) => sim((_t, [th, om, z]) => { const e = A - th!; const tau = clamp(3 * e - 3 * om! + 1.5 * z!, -1, 1); return [om!, tau, e]; }, [0, 0, 0], 9.5));
const windup = defineProbe<WuI, number[]>({
  id: 'control.integral-action/sketch-windup', concept: 'control.integral-action', pattern: 'sketch-curve', prompt: 'Sketch the integrator state z = ∫e.', difficulty: 3,
  generate: (r) => ({ A: r.pick([1.6, 2, 2.4]) }),
  scene: (i) => scene2(WU_P.view, ...axesP(WU_P, 't', '', [-1, 1, 2], intTicks(0, 9)),
    ...curveP(WU_P, (t) => i.A - wuS(i)(t)[0]!, 0, 9, 'accent', 2.5), txt(WU_P.P(0.9, i.A + 0.25), 'error e', 'accent', 15),
    txt([7, 4.6], `step of ${n(i.A)}, |τ| ≤ 1`, 'given', 16), txt([7, 4.0], 'z = ∫e from 0', 'given', 16)),
  widget: () => skW(WU_P),
  truth: (i) => skT(WU_P, (t) => wuS(i)(t)[2]!),
  reveal: (i) => [...curveP(WU_P, (t) => wuS(i)(t)[2]!, 0, 9, 'truth', 3), truthText(WU_P.P(5.5, 2.4), 'wound up', 15)],
  hints: (i) => {
    const tz = [...Array(90).keys()].map((k) => k / 10).find((t) => i.A - wuS(i)(t)[0]! < 0) ?? 2;
    return [
      [ring(WU_P.P(0, 0), 0.4), note(WU_P.P(1.4, -0.5), 'starts at 0', 14)],
      [nudge(WU_P.P(0.3, 0.2), WU_P.P(1.2, 1.2), 'e > 0: z rises')],
      [seg(WU_P.P(tz, -1.5), WU_P.P(tz, 2.9), 'hint', 2, true), note(WU_P.P(tz + 1.3, 2.75), 'peak: e = 0', 14)],
      [mark(WU_P.P(1, wuS(i)(1)[2]!), 'area so far')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rmsA(p, skT(WU_P, (t) => i.A - wuS(i)(t)[0]!)) < 0.8, hint: () => [note([7, 3.4], 'z adds up e')] },
  ],
});
push(sagFix, windup);

// ═════════════ control.pd-setpoint ═════════════
interface VsI { kp: number; kv: number }
const VS_TOP = mkPlot(0, 6, -1.1, 1.1, 2.4, 10, 5.2), VS_P = mkPlot(0, 6, 0, 2.4, 4.4);
const vsS = memo(({ kp, kv }: VsI) => sim((_t, [e, v]) => [v!, -kv * v! - kp * e!], [Math.sqrt(4 / kp), 0], 6.5));
const vsV = (i: VsI) => (t: number) => { const [e, v] = vsS(i)(t); return 0.5 * v! * v! + 0.5 * i.kp * e! * e!; };
const vSketch = defineProbe<VsI, number[]>({
  id: 'control.pd-setpoint/sketch-energy', concept: 'control.pd-setpoint', pattern: 'sketch-curve', prompt: 'Sketch V(t) along the motion.', difficulty: 3,
  generate: (r) => ({ kp: r.pick([4, 9]), kv: r.pick([0.8, 1.2]) }),
  scene: (i) => scene2([-1.7, -0.9, 11, 8.6], ...axesP(VS_TOP, 't', 'e', [], intTicks(0, 6)), ...curveP(VS_TOP, (t) => vsS(i)(t)[0]!, 0, 6, 'accent', 2.5),
    ...axesP(VS_P, 't', 'V', [1, 2], intTicks(0, 6)), pt(VS_P.P(0, 2), 'given', 'V(0)', 7),
    txt([7.2, 8.2], 'V = ½θ̇² + ½K_p e²', 'given', 16), txt([7.2, 4.4], `V̇ = −${n(i.kv)}θ̇²`, 'given', 16)),
  widget: () => skW(VS_P),
  truth: (i) => skT(VS_P, vsV(i)),
  reveal: (i) => [...curveP(VS_P, vsV(i), 0, 6, 'truth', 3)],
  hints: (i) => {
    const stops = [1, 2, 3, 4].map((k) => (k * PI) / Math.sqrt(i.kp - (i.kv * i.kv) / 4)).filter((t) => t < 6);
    return [
      [ring(VS_P.P(0, 2), 0.4), box([7.2, 4.4], 3.4, 0.6)],
      [nudge(VS_P.P(0.3, 2), VS_P.P(1.2, 1.4), 'never rises')],
      [...stops.map((t) => seg(VS_TOP.P(t, -1.05), VS_P.P(t, 0), 'hint', 1.5, true)), note(VS_P.P(5, 2.2), 'flat where θ̇ = 0', 14)],
      [mark(VS_P.P(stops[0]!, vsV(i)(stops[0]!)), 'first stop')],
    ];
  },
  misconceptions: [
    { test: (p) => p.some((y, k) => k > 0 && y > p[k - 1]! + 0.25), hint: () => [note([7.2, 3.0], 'V̇ ≤ 0: never up')] },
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
