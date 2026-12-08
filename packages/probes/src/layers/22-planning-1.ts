// Nonholonomic motion planning, part 1: the planning problem, why free-space paths fail, planning
// as optimal control, input trees, canonical paths, nilpotent iteration, first-order systems,
// Brockett's system (area rule, optimal sinusoids, loop frequency, cost), m-input Brockett,
// steering algorithms, second-order models, frequency mixing, chained and Goursat forms, adᵏ.
// Pictures: cars and coins from above, (q₁, q₂) loops on a grid with a q₃ number line, input plots,
// skew matrices, frequency cards. Given rates / inputs are violet (accent).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, note3, nudge3,
  truthPoint, truthText, shuffled, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Pose2, type Rng,
} from '../kit.ts';
import { angleDiff, clamp } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box4 = readonly [number, number, number, number];
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const rotP = (p: V2, t: number): V2 => [p[0] * Math.cos(t) - p[1] * Math.sin(t), p[0] * Math.sin(t) + p[1] * Math.cos(t)];
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
const lineErr = (a: number, b: number) => Math.min(angleDiff(a, b), angleDiff(a, b + PI));
const sgn = (x: number) => (x > 0 ? '+' : x < 0 ? '−' : '');
const pis = (k: number) => (k === 0 ? '0' : k === 1 ? 'π' : `${n(k)}π`);
const rngList = (a: number, b: number) => Array.from({ length: b - a + 1 }, (_, k) => a + k);
const sortN = (xs: number[]) => [...xs].sort((a, b) => a - b);

const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const arrMid = (from: V2, to: V2, role: Role, label: string, width = 2.5, off = 0.4): El2[] => {
  const d = subP(to, from), L = Math.hypot(d[0], d[1]) || 1, nrm: V2 = [-d[1] / L, d[0] / L], m = mulP(addP(from, to), 0.5);
  return [arr(from, to, role, undefined, width), txt(addP(m, mulP(nrm[1] < 0 ? mulP(nrm, -1) : nrm, off)), label, 13, role)];
};
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: { closed?: boolean; fill?: boolean; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: { fill?: boolean; width?: number; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', ex: { fill?: boolean; dash?: boolean; opacity?: number; width?: number } = {}): El2 =>
  ({ k: 'polyline', pts: rectPts(x0, y0, x1, y1), closed: true, role, width: ex.width ?? 2, ...(ex.fill ? { fill: true } : {}), ...(ex.dash ? { dash: true } : {}), ...(ex.opacity !== undefined ? { opacity: ex.opacity } : {}) });
const circlePts = (c: V2, r: number, N = 48, a0 = 0, a1 = 2 * PI): V2[] => Array.from({ length: N + 1 }, (_, k) => clP(addP(c, mulP(u2(a0 + ((a1 - a0) * k) / N), r))));
/** A path with an arrowhead at its end (and optionally one in the middle). */
function pathArrow(pts: readonly V2[], role: Role = 'accent', width = 2.5, mid = false): El2[] {
  const k = pts.length;
  const out: El2[] = [poly(pts, role, width), arr(pts[k - 2]!, pts[k - 1]!, role, undefined, width)];
  if (mid && k > 4) { const j = Math.floor(k / 2); out.push(arr(pts[j - 1]!, pts[j]!, role, undefined, width)); }
  return out;
}
/** Arrowheads along a closed loop of corner points (one per edge, at its middle). */
const edgeArrows = (cs: readonly V2[], role: Role = 'accent'): El2[] => cs.map((a, k) => {
  const b = cs[(k + 1) % cs.length]!, m = mulP(addP(a, b), 0.5), d = subP(b, a), L = Math.hypot(d[0], d[1]) || 1;
  return arr(subP(m, mulP(d, 0.18 / L)), addP(m, mulP(d, 0.18 / L)), role, undefined, 2.5);
});
/** A view box around points, padded, widened or heightened to a card's aspect (w / h). */
function fitView(pts: readonly V2[], pad = 0.5, aspect = 1.85): Box4 {
  let x0 = Math.min(...pts.map((p) => p[0])) - pad, x1 = Math.max(...pts.map((p) => p[0])) + pad, y0 = Math.min(...pts.map((p) => p[1])) - pad, y1 = Math.max(...pts.map((p) => p[1])) + pad;
  const w = x1 - x0, h = y1 - y0;
  if (w / h < aspect) { const e = (h * aspect - w) / 2; x0 -= e; x1 += e; } else { const e = (w / aspect - h) / 2; y0 -= e; y1 += e; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
}
const shoelace = (cs: readonly V2[]) => cs.reduce((s, a, k) => { const b = cs[(k + 1) % cs.length]!; return s + a[0] * b[1] - b[0] * a[1]; }, 0) / 2;

// ── cars and coins (top view) ──
const carShape = (L = 1): V2[] => [[-0.5 * L, -0.25 * L], [0.32 * L, -0.25 * L], [0.5 * L, -0.12 * L], [0.5 * L, 0.12 * L], [0.32 * L, 0.25 * L], [-0.5 * L, 0.25 * L]];
const car = (pose: Pose2, role: Role = 'given', L = 1, ex: { dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'body', pose, shape: carShape(L), role, ...ex });
/** Drive a unicycle arc length s with curvature κ from a pose. */
function drive(p: Pose2, s: number, kap: number): Pose2 {
  const dth = kap * s;
  const dx = Math.abs(kap) < 1e-12 ? s : Math.sin(dth) / kap, dy = Math.abs(kap) < 1e-12 ? 0 : (1 - Math.cos(dth)) / kap;
  const c = Math.cos(p.t), sn = Math.sin(p.t);
  return { t: p.t + dth, x: p.x + c * dx - sn * dy, y: p.y + sn * dx + c * dy };
}
const drivePath = (p: Pose2, s: number, kap: number, N = 12): V2[] => Array.from({ length: N + 1 }, (_, k) => { const q = drive(p, (s * k) / N, kap); return clP([q.x, q.y]); });

// ── time plots: t ∈ [t0, t1] → X ∈ [ox, ox + W]; v ∈ [lo, hi] → Y ∈ [oy, oy + H] ──
interface Plot { t0: number; t1: number; lo: number; hi: number; ox: number; oy: number; W: number; H: number; X: (t: number) => number; Y: (v: number) => number; P: (t: number, v: number) => V2 }
function mkPlot(t0: number, t1: number, lo: number, hi: number, ox: number, oy: number, W: number, H: number): Plot {
  const X = (t: number) => ox + ((t - t0) / (t1 - t0)) * W, Y = (v: number) => oy + ((v - lo) / (hi - lo)) * H;
  return { t0, t1, lo, hi, ox, oy, W, H, X, Y, P: (t, v) => clP([X(t), Y(v)]) };
}
function axes(p: Plot, xl: string, yl: string, yt: readonly number[] = [], xt: readonly number[] = [], fy: (v: number) => string = n, fx: (v: number) => string = n): El2[] {
  const y0 = p.Y(p.lo <= 0 && p.hi >= 0 ? 0 : p.lo), x0 = p.X(p.t0);
  return [
    arr([x0, y0], [x0 + p.W + 0.45, y0], 'fixed', undefined, 1.6), arr([x0, p.oy - 0.1], [x0, p.oy + p.H + 0.35], 'fixed', undefined, 1.6),
    txt([x0 + p.W + 0.55, y0 - 0.38], xl, 14, 'fixed'), txt([x0 - 0.05, p.oy + p.H + 0.65], yl, 15, 'fixed'),
    ...yt.flatMap((v): El2[] => [seg([x0 - 0.1, p.Y(v)], [x0 + 0.1, p.Y(v)], 'fixed', 1.5), txt([x0 - 0.5, p.Y(v)], fy(v), 12, 'fixed')]),
    ...xt.flatMap((t): El2[] => [seg([p.X(t), y0 - 0.1], [p.X(t), y0 + 0.1], 'fixed', 1.5), txt([p.X(t), y0 - 0.38], fx(t), 12, 'fixed')]),
  ];
}
const plotF = (p: Plot, f: (t: number) => number, role: Role = 'accent', width = 2.5, N = 48, ex: { dash?: boolean; opacity?: number } = {}, t0 = p.t0, t1 = p.t1): El2 =>
  poly(Array.from({ length: N + 1 }, (_, k) => { const t = t0 + ((t1 - t0) * k) / N; return p.P(t, clamp(f(t), p.lo, p.hi)); }), role, width, ex);
const skW = (p: Plot, N = 31) => ({ k: 'sketch' as const, from: p.X(p.t0), to: p.X(p.t1), samples: N, yMin: p.Y(p.lo), yMax: p.Y(p.hi) });
const skT = (p: Plot, f: (t: number) => number, N = 31) => Array.from({ length: N }, (_, k) => cl(p.Y(clamp(f(p.t0 + ((p.t1 - p.t0) * k) / (N - 1)), p.lo, p.hi))));
const skV = (p: Plot, y: number) => p.lo + ((y - p.oy) / p.H) * (p.hi - p.lo);
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
/** A (q₁, q₂) grid panel: q ∈ [−R, R]² drawn at centre c with scale s. */
function qPanel(c: V2, R: number, s: number, xl = 'q_1', yl = 'q_2'): El2[] {
  const out: El2[] = [];
  for (let k = -R; k <= R; k++) {
    out.push(seg([c[0] + k * s, c[1] - R * s], [c[0] + k * s, c[1] + R * s], 'fixed', k === 0 ? 1.6 : 0.8));
    out.push(seg([c[0] - R * s, c[1] + k * s], [c[0] + R * s, c[1] + k * s], 'fixed', k === 0 ? 1.6 : 0.8));
  }
  out.push(txt([c[0] + R * s + 0.45, c[1]], xl, 14, 'fixed'), txt([c[0], c[1] + R * s + 0.4], yl, 14, 'fixed'));
  return out;
}
const qW = (c: V2, s: number) => (q: V2): V2 => clP([c[0] + q[0] * s, c[1] + q[1] * s]);

// ── the two-input second-order model: q̇₁ = u₁, q̇₂ = u₂, q̇₁₂ = q₁u₂, q̇₁₂₁ = q₁₂u₁, q̇₁₂₂ = q₁₂u₂ ──
type U = (t: number) => number;
function sim5(u1: U, u2f: U, q0: readonly number[] = [0, 0, 0, 0, 0], N = 400, keep = 0): { end: number[]; traj: number[][] } {
  let q = [...q0]; const h = 1 / N, traj: number[][] = [q];
  const f = (t: number, x: number[]) => { const a = u1(t), b = u2f(t); return [a, b, x[0]! * b, x[2]! * a, x[2]! * b]; };
  for (let k = 0; k < N; k++) {
    const t = k * h, k1 = f(t, q), k2 = f(t + h / 2, q.map((x, i) => x + (h / 2) * k1[i]!)), k3 = f(t + h / 2, q.map((x, i) => x + (h / 2) * k2[i]!)), k4 = f(t + h, q.map((x, i) => x + h * k3[i]!));
    q = q.map((x, i) => x + (h / 6) * (k1[i]! + 2 * k2[i]! + 2 * k3[i]! + k4[i]!));
    if (keep && (k + 1) % Math.round(N / keep) === 0) traj.push(q);
  }
  return { end: q, traj };
}

// ═════════════════════════ nonholonomic.motion-planning-problem ═════════════════════════
// A coin standing on its edge, seen from above: which motions does rolling allow?
type CoinK = 'roll' | 'arc' | 'spin' | 'side' | 'diag' | 'drift';
const COIN_OK: Record<CoinK, boolean> = { roll: true, arc: true, spin: true, side: false, diag: false, drift: false };
const coinShape = (k = 1): V2[] => rectPts(-0.42 * k, -0.07 * k, 0.42 * k, 0.07 * k);
const coinB = (pose: Pose2, role: Role = 'given', k = 1, opacity?: number): El2 => ({ k: 'body', pose, shape: coinShape(k), role, ...(opacity !== undefined ? { opacity } : {}) });
function coinMove(kind: CoinK, h: number): { poses: Pose2[]; path: V2[] } {
  const R = (p: V2): V2 => clP(rotP(p, h));
  const along = (s0: Pose2, kap: number, fixHead: boolean) => {
    const ps = [0, 1, 2].map((k) => drive(s0, 1.1 * k, kap));
    return { poses: ps.map((q) => ({ t: fixHead ? s0.t : q.t, x: q.x, y: q.y })), path: drivePath(s0, 2.2, kap, 16) };
  };
  const rot = (r: { poses: Pose2[]; path: V2[] }) => ({ poses: r.poses.map((q) => { const p = R([q.x, q.y]); return { t: q.t + h, x: p[0], y: p[1] }; }), path: r.path.map(R) });
  switch (kind) {
    case 'roll': return rot(along({ t: 0, x: -1.1, y: -0.2 }, 0, false));
    case 'arc': return rot(along({ t: -0.45, x: -1.1, y: -0.2 }, 0.75, false));
    case 'drift': return rot(along({ t: -0.45, x: -1.1, y: -0.2 }, 0.75, true));
    case 'side': return rot({ poses: [-0.9, 0, 0.9].map((y) => ({ t: 0, x: 0, y })), path: [[0, -0.9], [0, 1.0]] });
    case 'diag': return rot({ poses: [-1, 0, 1].map((s) => ({ t: 0, x: 0.75 * s, y: 0.65 * s })), path: [[-0.75, -0.65], [0.8, 0.7]] });
    case 'spin': return rot({ poses: [0, 0.7, 1.4].map((t) => ({ t, x: 0, y: 0 })), path: circlePts([0, 0], 0.62, 14, 0.25, 1.75) });
  }
}
function coinCard(kind: CoinK, h: number): Scene2 {
  const { poses, path } = coinMove(kind, h);
  return scene2([-2.5, -1.35, 2.5, 1.35],
    ...poses.map((q, k) => coinB(q, 'given', 1, k === 2 ? 1 : 0.4)),
    ...pathArrow(path, 'accent', 2.2));
}
P.push(defineProbe<{ kinds: CoinK[]; h: number }, number[]>({
  id: 'nonholonomic.motion-planning-problem/coin-moves', concept: 'nonholonomic.motion-planning-problem', pattern: 'pick-picture',
  prompt: 'Pick every motion the rolling coin allows.', difficulty: 2,
  generate: (r) => {
    const ok = r.shuffle(['roll', 'arc', 'spin'] as CoinK[]), bad = r.shuffle(['side', 'diag', 'drift'] as CoinK[]);
    const k = r.int(1, 3);
    return { kinds: r.shuffle([...ok.slice(0, k), ...bad.slice(0, 4 - k)]), h: r.pick([0, 25, -25]) * DEG };
  },
  scene: () => scene2([-4.2, -2.6, 4.2, 2.6],
    coinB({ t: 0, x: 0, y: 0 }, 'given', 3),
    arr([1.45, 0], [2.9, 0], 'accent', 'rolls'), arr([-1.45, 0], [-2.9, 0], 'accent'),
    arr([0, 0.35], [0, 1.6], 'fixed', 'sideways?', 2),
    txt([0, -1.4], 'coin on edge', 16), txt([0, -1.95], 'seen from above', 14, 'fixed'),
    circ([-3.2, 1.45], 0.55, 'given', { fill: true, opacity: 0.35 }), seg([-4.0, 0.9], [-2.4, 0.9], 'fixed', 2), txt([-3.2, 2.3], 'side view', 13, 'fixed')),
  widget: ({ kinds, h }) => ({ k: 'pick', options: kinds.map((k) => coinCard(k, h)) }),
  truth: ({ kinds }) => kinds.map((k, j) => (COIN_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: () => [arr([1.45, -0.5], [2.9, -0.5], 'truth', 'along it ✓'), txt([1.2, 1.4], 'sideways ✗', 16, 'truth'), txt([-2.6, 1.4], 'spin ✓', 16, 'truth')],
  hints: ({ kinds }) => [
    [ring([0, 0], 1.6)],
    [nudge([-1.2, 0.55], [1.2, 0.55], 'moves along it')],
    [txt([0.95, 1.05], '✗', 26, 'hint'), note([2.1, 1.65], 'no sliding', 15)],
    [note([0, 2.3], `${kinds.filter((k) => COIN_OK[k]).length} of 4 fit`)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => !COIN_OK[kinds[j]!]), hint: () => [note([0, 2.3], 'one picked card slides sideways', 15)] },
    { test: (p, { kinds }) => kinds.includes('spin') && !p.includes(kinds.indexOf('spin')), hint: () => [note([0, 2.3], 'spinning in place is allowed', 15)] },
  ],
}));

// A car must reach a goal pose past a wall: sketch a path it can drive.
interface CwI { gy: number; wy: number; top: boolean }
const smooth = (s: number) => 3 * s * s - 2 * s * s * s;
const cwF = ({ gy, wy, top }: CwI) => { const h = (top ? wy - 1 : wy + 1) - gy / 2; return (x: number) => gy * smooth(x / 10) + h * Math.sin((PI * x) / 10) ** 2; };
const CW_N = 31;
const cwTruth = (i: CwI) => Array.from({ length: CW_N }, (_, k) => cl(cwF(i)((10 * k) / (CW_N - 1))));
function cwJudge(p: readonly number[], i: CwI) {
  const N = p.length, dx = 10 / (N - 1);
  const e0 = Math.abs(p[0]!), e1 = Math.abs(p[N - 1]! - i.gy);
  const s0 = Math.abs(p[2]! - p[0]!), s1 = Math.abs(p[N - 1]! - p[N - 3]!);
  const near = p.filter((_, k) => Math.abs(k * dx - 5) <= 0.5);
  const clear = Math.min(...near.map((y) => (i.top ? i.wy - y : y - i.wy)));
  const jump = Math.max(...p.slice(1).map((y, k) => Math.abs(y - p[k]!)));
  return { e0, e1, s0, s1, clear, jump };
}
P.push(defineProbe<CwI, number[]>({
  id: 'nonholonomic.motion-planning-problem/car-past-wall', concept: 'nonholonomic.motion-planning-problem', pattern: 'sketch-curve',
  prompt: 'Sketch a path the car can drive.', difficulty: 3,
  generate: (r) => {
    const top = r() < 0.5;
    return { top, gy: r.pick([-2, -1, 1, 2]), wy: top ? r.pick([-0.5, -1, -1.5, -2]) : r.pick([0.5, 1, 1.5, 2]) };
  },
  scene: ({ gy, wy, top }) => scene2([-1.4, -4.6, 11.4, 5.1],
    rect(-0.8, -4.2, 10.8, 4.7, 'fixed', { width: 1.5 }),
    top ? rect(4.8, wy, 5.2, 4.7, 'given', { fill: true }) : rect(4.8, -4.2, 5.2, wy, 'given', { fill: true }),
    txt([5.9, top ? 4.3 : -3.8], 'wall', 15),
    car({ t: 0, x: 0, y: 0 }, 'given', 1.1), txt([0, -0.7], 'start', 14),
    car({ t: 0, x: 10, y: gy }, 'given', 1.1, { dash: true }), txt([10, gy - 0.7], 'goal', 14),
    txt([2.6, top ? -3.8 : 4.3], 'no sideways slip', 15, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: 10, samples: CW_N, yMin: -4.2, yMax: 4.7 }),
  truth: cwTruth,
  judge: (p, i) => {
    const e = cwJudge(p, i);
    const ok = e.e0 <= 0.5 && e.e1 <= 0.5 && e.s0 <= 0.5 && e.s1 <= 0.5 && e.clear >= 0.2 && e.jump <= 1.2;
    return { ok, err: e.e0 + e.e1 + e.s0 + e.s1 + Math.max(0, 0.2 - e.clear) + Math.max(0, e.jump - 1.2) };
  },
  reveal: (i) => {
    const f = cwF(i), ys = cwTruth(i);
    return [poly(ys.map((y, k): V2 => [(10 * k) / (CW_N - 1), y]), 'truth', 3),
      ...[2.5, 5, 7.5].map((x) => car({ t: Math.atan((f(x + 0.01) - f(x - 0.01)) / 0.02), x, y: f(x) }, 'truth', 1.1, { opacity: 0.6 })),
      truthText([5, i.top ? -3.2 : 3.6], 'one of many', 15)];
  },
  hints: (i) => [
    [ring([0.55, 0], 0.45), ring([10.55, i.gy], 0.45)],
    [nudge([0, 0.75], [1.8, 0.75], 'leave flat'), nudge([8.2, i.gy + 0.75], [10, i.gy + 0.75], 'arrive flat')],
    [seg([5, i.top ? i.wy - 0.35 : i.wy + 0.35], [5, i.top ? -4.2 : 4.7], 'hint', 5), note([6.2, i.top ? i.wy - 1.2 : i.wy + 1.2], 'pass here', 15)],
    [poly(cwTruth(i).slice(0, 10).map((y, k): V2 => [(10 * k) / (CW_N - 1), y]), 'hint', 3, { dash: true })],
  ],
  misconceptions: [
    { test: (p, i) => { const e = cwJudge(p, i); return e.e0 <= 0.5 && e.e1 <= 0.5 && (e.s0 > 0.5 || e.s1 > 0.5); }, hint: () => [note([5, -4.45], 'start and end flat', 14)] },
    { test: (p, i) => cwJudge(p, i).clear < 0.2, hint: (i) => [note([5, i.top ? 4.3 : -3.8], 'the path crosses the wall', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.holonomic-planner-fails ═════════════════════════
// A planner slides the car along a straight segment, turning it evenly. How many poses slip?
interface CsI { p0: Pose2; goal: Pose2 }
const CS_K = [0, 0.25, 0.5, 0.75, 1];
const csGhosts = ({ p0, goal }: CsI): Pose2[] => CS_K.map((s) => ({ t: p0.t + s * (goal.t - p0.t), x: p0.x + s * (goal.x - p0.x), y: p0.y + s * (goal.y - p0.y) }));
const csDir = ({ p0, goal }: CsI) => Math.atan2(goal.y - p0.y, goal.x - p0.x);
const csBad = (i: CsI) => csGhosts(i).map((g) => lineErr(g.t, csDir(i)) > 5 * DEG);
P.push(defineProbe<CsI, number>({
  id: 'nonholonomic.holonomic-planner-fails/count-slips', concept: 'nonholonomic.holonomic-planner-fails', pattern: 'count',
  prompt: 'How many poses would slide sideways?', difficulty: 2,
  generate: (r) => {
    const t0 = r.pick([0, 15, -15]) * DEG, kind = r.int(0, 4), sd = r.sign();
    const dir = (a: number, d: number): V2 => mulP(u2(t0 + a), d);
    const [off, dt]: [V2, number] = kind === 0 ? [dir(sd * PI / 2, 3.6), 0]
      : kind === 1 ? [dir(0, 4.6), sd * PI / 2]
      : kind === 2 ? [dir(sd * PI / 4, 4.4), sd * PI / 2]
      : kind === 3 ? [dir(0, 4.6), PI]
      : [dir(sd * PI / 2, 3.6), sd * PI / 2];
    const p0: Pose2 = { t: t0, x: cl(-off[0] / 2), y: cl(-off[1] / 2) };
    return { p0, goal: { t: t0 + dt, x: cl(p0.x + off[0]), y: cl(p0.y + off[1]) } };
  },
  scene: (i) => {
    const gs = csGhosts(i), d = u2(csDir(i));
    return scene2([-4.4, -3, 4.4, 3],
      seg([i.p0.x, i.p0.y], [i.goal.x, i.goal.y], 'fixed', 2, true),
      ...gs.map((g, k) => car(g, 'given', 0.75, { opacity: k === 0 || k === 4 ? 1 : 0.45 })),
      ...gs.map((g) => arr([g.x, g.y], [g.x + d[0] * 0.75, g.y + d[1] * 0.75], 'accent', undefined, 2)),
      txt([i.p0.x - d[0] * 0.85, i.p0.y - d[1] * 0.85], 'start', 13), txt([i.goal.x + d[0] * 1.15, i.goal.y + d[1] * 1.15], 'goal', 13),
      txt([-2.9, 2.6], 'planner: straight slide', 14, 'fixed'), txt([2.9, 2.6], 'violet = motion', 14, 'accent'));
  },
  widget: () => ({ k: 'count', max: 5, start: 0 }),
  truth: (i) => csBad(i).filter(Boolean).length,
  reveal: (i) => csGhosts(i).flatMap((g, k) => [txt([g.x + 0.45, g.y + 0.45], csBad(i)[k] ? '✗' : '✓', 18, 'truth')]),
  hints: (i) => {
    const gs = csGhosts(i), b = csBad(i);
    return [
      [ring([gs[2]!.x, gs[2]!.y], 0.65)],
      [note([0, -2.6], 'nose vs arrow', 15)],
      [note([0, -2.6], 'nose vs arrow', 15), note([-2.9, 2.1], 'backwards is fine', 13)],
      [0, 1].map((k) => note([gs[k]!.x + 0.45, gs[k]!.y + 0.45], b[k] ? '✗' : '✓', 18)) as El2[],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === 5 && csBad(i).some((b) => !b), hint: () => [note([0, -2.6], 'some noses line up', 15)] },
    { test: (p, i) => p < csBad(i).filter(Boolean).length, hint: () => [note([0, -2.6], 'check all five poses', 15)] },
  ],
}));

// Which drawn paths could the car follow exactly?
type FpK = 'smooth1' | 'smooth2' | 'straight' | 'corner' | 'wrongEnd';
const FP_OK: Record<FpK, boolean> = { smooth1: true, smooth2: true, straight: false, corner: false, wrongEnd: false };
function hermite(p0: V2, t0: V2, p1: V2, t1: V2, N = 20): V2[] {
  return Array.from({ length: N + 1 }, (_, k) => {
    const s = k / N, h00 = 2 * s ** 3 - 3 * s ** 2 + 1, h10 = s ** 3 - 2 * s ** 2 + s, h01 = -2 * s ** 3 + 3 * s ** 2, h11 = s ** 3 - s ** 2;
    return clP([h00 * p0[0] + h10 * t0[0] + h01 * p1[0] + h11 * t1[0], h00 * p0[1] + h10 * t0[1] + h01 * p1[1] + h11 * t1[1]]);
  });
}
function fpPath(kind: FpK, g: Pose2): V2[] {
  const d = Math.hypot(g.x, g.y), G: V2 = [g.x, g.y];
  switch (kind) {
    case 'smooth1': return hermite([0, 0], [d * 0.9, 0], G, mulP(u2(g.t), d * 0.9));
    case 'smooth2': return hermite([0, 0], [d * 1.9, 0], G, mulP(u2(g.t), d * 1.9));
    case 'straight': return [[0, 0], G];
    case 'corner': return Math.abs(g.t) < 0.1 ? [[0, 0], [g.x / 2, 0], [g.x / 2, g.y], G] : [[0, 0], [g.x, 0], G];
    case 'wrongEnd': return hermite([0, 0], [d * 1.2, 0], G, mulP(u2(g.t + PI / 2 * Math.sign(g.y)), d * 1.2));
  }
}
P.push(defineProbe<{ g: Pose2; kinds: FpK[] }, number[]>({
  id: 'nonholonomic.holonomic-planner-fails/feasible-paths', concept: 'nonholonomic.holonomic-planner-fails', pattern: 'pick-picture',
  prompt: 'Pick every path the car can follow.', difficulty: 2,
  generate: (r) => {
    const s = r.sign(), g: Pose2 = r() < 0.5 ? { t: 0, x: 3.2, y: 1.5 * s } : { t: s * PI / 2, x: 2.6, y: 1.8 * s };
    const k = r.int(1, 2), ok = r.shuffle(['smooth1', 'smooth2'] as FpK[]).slice(0, k), bad = r.shuffle(['straight', 'corner', 'wrongEnd'] as FpK[]).slice(0, 4 - k);
    return { g, kinds: r.shuffle([...ok, ...bad]) };
  },
  scene: ({ g }) => scene2([-1.4, -2.9, 4.8, 2.9],
    car({ t: 0, x: 0, y: 0 }, 'given', 0.9), car(g, 'given', 0.9, { dash: true }),
    txt([0, -0.6], 'start', 14), txt([g.x + 0.75, g.y], 'goal', 14),
    txt([1.6, g.y > 0 ? -2.3 : 2.3], 'no sideways slip', 15, 'accent')),
  widget: ({ g, kinds }) => { const V = fitView([[-0.5, 0], [g.x, g.y], ...kinds.flatMap((k) => fpPath(k, g))], 0.55); return { k: 'pick', options: kinds.map((k) => scene2(V, car({ t: 0, x: 0, y: 0 }, 'given', 0.8), car(g, 'given', 0.8, { dash: true }), ...pathArrow(fpPath(k, g), 'accent', 2.4))) }; },
  truth: ({ kinds }) => kinds.map((k, j) => (FP_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ g }) => [poly(fpPath('smooth1', g), 'truth', 3), truthText([1.6, g.y > 0 ? -1.6 : 1.6], 'smooth, tangent ends', 15)],
  hints: ({ g, kinds }) => {
    const gd = u2(g.t);
    return [
      [ring([0.3, 0], 0.55), ring([g.x + gd[0] * 0.3, g.y + gd[1] * 0.3], 0.55)],
      [nudge([0.5, 0], [1.6, 0], 'leave along nose')],
      [nudge([g.x - gd[0] * 1.3, g.y - gd[1] * 1.3], [g.x - gd[0] * 0.5, g.y - gd[1] * 0.5], 'arrive along nose')],
      [note([1.6, g.y > 0 ? -1.75 : 1.75], 'no sharp corners', 14), note([3.4, g.y > 0 ? 2.3 : -2.3], `${kinds.filter((k) => FP_OK[k]).length} fit`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'straight' || kinds[j] === 'corner'), hint: ({ g }) => [note([1.6, g.y > 0 ? -2.7 : 2.7], 'a corner needs sideways slip', 14)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'wrongEnd'), hint: ({ g }) => [note([1.6, g.y > 0 ? -2.7 : 2.7], 'one arrives sideways', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.optimal-control-planning ═════════════════════════
// Four inputs drive the same distance (same area under u); which costs the least (or most) ∫u²?
type OcK = 'const' | 'sine' | 'tri' | 'half' | 'late';
const OC_U: Record<OcK, U> = {
  const: () => 1, sine: (t) => (PI / 2) * Math.sin(PI * t), tri: (t) => (t <= 0.5 ? 4 * t : 4 * (1 - t)),
  half: (t) => (t < 0.5 ? 2 : 0), late: (t) => (t < 0.5 ? 0 : 2),
};
const OC_COST: Record<OcK, number> = { const: 1, sine: PI * PI / 8, tri: 4 / 3, half: 2, late: 2 };
const ocPts = (k: OcK, p: Plot): V2[] => (k === 'half' ? [p.P(0, 2), p.P(0.5, 2), p.P(0.5, 0)] : k === 'late' ? [p.P(0, 0), p.P(0.5, 0), p.P(0.5, 2), p.P(1, 2)]
  : Array.from({ length: 25 }, (_, j) => p.P(j / 24, OC_U[k](j / 24))));
function ocCard(k: OcK): Scene2 {
  const p = mkPlot(0, 1, 0, 2.2, 0, 0, 3, 2.2), pts = ocPts(k, p);
  return scene2([-0.7, -0.6, 3.6, 3.1], ...axes(p, 't', 'u', [1, 2]), poly([p.P(0, 0), ...pts, p.P(1, 0)], 'accent', 1, { closed: true, fill: true, opacity: 0.25 }), poly(pts, 'accent', 2.5));
}
P.push(defineProbe<{ ks: OcK[]; most: boolean }, number>({
  id: 'nonholonomic.optimal-control-planning/cheapest-input', concept: 'nonholonomic.optimal-control-planning', pattern: 'pick-picture',
  prompt: 'Which input has the lowest cost?', difficulty: 2,
  promptFor: ({ most }) => (most ? 'Which input has the highest cost?' : 'Which input has the lowest cost?'),
  generate: (r) => ({ ks: r.shuffle(['const', 'sine', 'tri', r.pick(['half', 'late'] as OcK[])]), most: r() < 0.4 }),
  scene: () => scene2([-4.2, -2.2, 4.2, 2.2],
    car({ t: 0, x: -2.6, y: 0.4 }, 'given', 1), car({ t: 0, x: 2.6, y: 0.4 }, 'given', 1, { dash: true }), arr([-1.8, 0.4], [1.8, 0.4], 'fixed', undefined, 2), txt([0, 0.0], 'same goal', 14, 'fixed'),
    txt([0, -0.8], 'every input: area = 1', 16), txt([0, -1.6], 'cost = ∫u² dt', 22, 'accent')),
  widget: ({ ks }) => ({ k: 'choice', options: ks.map(ocCard) }),
  truth: ({ ks, most }) => { const c = ks.map((k) => OC_COST[k]); return c.indexOf(most ? Math.max(...c) : Math.min(...c)); },
  reveal: ({ ks, most }) => { const c = ks.map((k) => OC_COST[k]); const k = ks[c.indexOf(most ? Math.max(...c) : Math.min(...c))]!; return [truthText([0, 1.6], `${k === 'const' ? 'flat' : 'tall block'}: cost ${n(OC_COST[k])}`, 18)]; },
  hints: () => [
    [box([0, -1.6], 3.6, 0.7)],
    [note([0, 1.65], 'squares punish peaks', 15)],
    [note([0, 1.65], 'squares punish peaks', 15), note([2.8, -1.0], '2² = 4 > 1²', 14)],
    [note([-2.8, -1.0], 'flat: 1²·1 = 1', 14)],
  ],
  misconceptions: [{ test: (p, i) => p !== -1, hint: () => [note([0, 2.0], 'square first, then add up', 14)] }],
}));

// Fastest lane change with |ω| ≤ 1: sketch the steering input.
interface BbI { h: number }
const bbT = (h: number) => 2 * Math.acos(1 - Math.abs(h) / 2);
const bbPlot = (h: number) => mkPlot(0, bbT(h), -1.6, 1.6, 0, -2.4, 10, 4.8);
const bbU = (h: number) => (t: number) => { const T = bbT(h), s = Math.sign(h); return t < T / 2 - 1e-9 ? s : t > T / 2 + 1e-9 ? -s : 0; };
const bbLane = (h: number) => { const y0 = h > 0 ? 3.7 : 6.3, T = bbT(h), dx = 2.2 * 2 * Math.sin(T / 2); return { y0, a: { t: 0, x: 3, y: y0 } as Pose2, b: { t: 0, x: cl(3 + dx), y: cl(y0 + 2.2 * h) } as Pose2 }; };
P.push(defineProbe<BbI, number[]>({
  id: 'nonholonomic.optimal-control-planning/bang-bang-steer', concept: 'nonholonomic.optimal-control-planning', pattern: 'sketch-curve',
  prompt: 'Fastest lane change: sketch the steering.', difficulty: 3,
  generate: (r) => ({ h: r.sign() * r.pick([0.5, 0.8, 1.2]) }),
  scene: ({ h }) => {
    const p = bbPlot(h), L = bbLane(h);
    return scene2([-1.6, -3.3, 11.6, 7.7],
      ...axes(p, 't', 'ω', [-1, 1], [p.t1], n, () => 'T'),
      seg(p.P(0, 1), p.P(p.t1, 1), 'fixed', 1.2, true), seg(p.P(0, -1), p.P(p.t1, -1), 'fixed', 1.2, true), txt([10.7, p.Y(1)], '|ω| ≤ 1', 13, 'accent'),
      seg([1, 3], [9, 3], 'fixed', 1.5), seg([1, 7], [9, 7], 'fixed', 1.5), seg([1, 5], [9, 5], 'fixed', 1, true),
      car(L.a, 'given', 1), car(L.b, 'given', 1, { dash: true }), txt([L.a.x - 1.2, L.a.y], 'now', 13), txt([L.b.x + 1.2, L.b.y], 'at T', 13),
      txt([5, 7.4], 'speed 1, fastest', 14, 'accent'));
  },
  widget: ({ h }) => skW(bbPlot(h)),
  truth: ({ h }) => skT(bbPlot(h), bbU(h)),
  judge: (p, { h }) => {
    const pl = bbPlot(h), v = p.map((y) => skV(pl, y)), t = skT(pl, bbU(h)).map((y) => skV(pl, y)), s = Math.sign(h);
    const first = v.slice(1, 11).reduce((a, b) => a + b, 0) / 10, end = v.slice(20, 30).reduce((a, b) => a + b, 0) / 10, e = rms(v, t);
    return { ok: e <= 0.6 && first * s >= 0.75 && end * s <= -0.75, err: e };
  },
  reveal: ({ h }) => {
    const pl = bbPlot(h), s = Math.sign(h), L = bbLane(h), T = pl.t1, R = 2.2;
    const half = drivePath({ t: 0, x: 0, y: 0 }, T / 2, s, 10), mid = drive({ t: 0, x: 0, y: 0 }, T / 2, s), rest = drivePath(mid, T / 2, -s, 10);
    return [poly([pl.P(0, s), pl.P(T / 2, s), pl.P(T / 2, -s), pl.P(T, -s)], 'truth', 3),
      poly([...half, ...rest].map((q): V2 => clP([L.a.x + q[0] * R, L.a.y + q[1] * R])), 'truth', 2.5), truthText([5, pl.Y(s * 1.35)], 'full, then back', 14)];
  },
  hints: ({ h }) => {
    const pl = bbPlot(h), s = Math.sign(h);
    return [
      [ring([10.7, pl.Y(1)], 0.6)],
      [nudge(pl.P(0.05 * pl.t1, 0), pl.P(0.05 * pl.t1, s * 0.9), s > 0 ? 'turn left first' : 'turn right first')],
      [note([5, pl.Y(-s * 1.35)], 'stay at limit', 14)],
      [seg(pl.P(pl.t1 / 2, -1.5), pl.P(pl.t1 / 2, 1.5), 'hint', 2.5, true), note(pl.P(pl.t1 / 2, s * 1.45), 'switch here', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { h }) => { const pl = bbPlot(h); return p.slice(1, 11).reduce((a, y) => a + skV(pl, y), 0) * Math.sign(h) < 0; }, hint: () => [note([5, -3.0], 'turn toward the goal first', 14)] },
    { test: (p, { h }) => { const pl = bbPlot(h); const v = p.map((y) => Math.abs(skV(pl, y))); return v.slice(1, 30).reduce((a, b) => a + b, 0) / 29 < 0.8; }, hint: () => [note([5, -3.0], 'use the full limit', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.input-sequence-tree ═════════════════════════
// m constant inputs per step: how many leaves after d steps?
interface LcI { m: number; d: number; opts: number[]; ans: number }
P.push(defineProbe<LcI, number>({
  id: 'nonholonomic.input-sequence-tree/leaf-count', concept: 'nonholonomic.input-sequence-tree', pattern: 'pick-picture',
  prompt: 'How many leaves after all the steps?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 30; k++) {
      const m = r.int(2, 4), d = r.int(3, 6);
      if (m ** d > 5000) continue;
      const vals = [m ** d, d ** m, m * d, m ** (d - 1)];
      if (new Set(vals).size < 4) continue;
      const s = shuffled(r, vals[0]!, vals.slice(1));
      return { m, d, opts: s.options, ans: s.answer };
    }
    return { m: 3, d: 4, opts: [81, 64, 12, 27], ans: 0 };
  },
  scene: ({ m, d }) => {
    const L1 = Array.from({ length: m }, (_, a): V2 => [(a - (m - 1) / 2) * 2.6, -1.5]);
    const L2 = L1.flatMap((p, a) => Array.from({ length: m }, (_, b): V2 => [p[0] + (b - (m - 1) / 2) * (2.6 / m) * 0.85, -3.1]));
    return scene2([-6.2, -4.3, 6.2, 1.6],
      ...L1.map((p) => seg([0, 0], p, 'fixed', 1.8)), ...L2.map((q, k) => seg(L1[Math.floor(k / m)]!, q, 'fixed', 1.2)),
      pt([0, 0], 'given', 8, 'start'), ...L1.map((p) => pt(p, 'given', 6)), { k: 'dots', pts: L2, role: 'accent', size: 4 },
      txt([-4.6, 0.9], `${m} choices per step`, 15, 'accent'), txt([4.4, 0.9], `${d} steps in all`, 15, 'accent'),
      txt([5.3, -1.5], 'step 1', 13, 'fixed'), txt([5.3, -3.1], 'step 2', 13, 'fixed'), txt([0, -3.9], '⋮', 18, 'fixed'));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((v) => scene2([-2, -1, 2, 1], txt([0, 0], String(v), 30))) }),
  truth: ({ ans }) => ans,
  reveal: ({ m, d }) => [truthText([0, 1.2], `${m}^${d} = ${m ** d}`, 24)],
  hints: ({ m }) => [
    [ring([0, -3.1], 1.0)],
    [note([0, 1.25], `×${m} every step`)],
    [note([-4.6, -3.7], `step 2: ${m}·${m} = ${m * m}`, 14)],
    [note([4.4, -3.7], `step 3: ${m ** 3}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.opts[p] === i.m * i.d, hint: () => [note([0, 1.25], 'each step multiplies, not adds', 14)] },
    { test: (p, i) => i.opts[p] === i.d ** i.m, hint: () => [note([0, 1.25], 'choices to the power steps', 14)] },
  ],
}));

// Depth-3 tree of a car with three turning choices: how close does the best leaf get to the goal?
interface NlI { goal: V2 }
const NL_K = [0.85, 0, -0.85], NL_S = 1.2;
function nlTree(): { arcs: V2[][]; leaves: V2[] } {
  const arcs: V2[][] = [], leaves: V2[] = [];
  const grow = (p: Pose2, d: number) => {
    if (d === 3) { leaves.push(clP([p.x, p.y])); return; }
    for (const k of NL_K) { arcs.push(drivePath(p, NL_S, k, 6)); grow(drive(p, NL_S, k), d + 1); }
  };
  grow({ t: 0, x: 0, y: 0 }, 0);
  return { arcs, leaves };
}
const NL_TREE = nlTree();
const nlNear = (g: V2) => NL_TREE.leaves.reduce((b, q) => (dst(q, g) < dst(b, g) ? q : b));
P.push(defineProbe<NlI, number>({
  id: 'nonholonomic.input-sequence-tree/nearest-leaf', concept: 'nonholonomic.input-sequence-tree', pattern: 'set-value',
  prompt: 'How near does the best leaf get?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const g: V2 = [cl(r.uniform(1.5, 3.6)), cl(r.uniform(-2.2, 2.2))], dd = dst(nlNear(g), g);
      if (dd >= 0.3 && dd <= 0.9) return { goal: g };
    }
    return { goal: [2.0, 1.75] };
  },
  scene: ({ goal }) => scene2([-0.9, -3.0, 4.6, 3.0],
    { k: 'grid', step: 0.5, role: 'fixed' },
    ...NL_TREE.arcs.map((a) => poly(a, 'fixed', 1.4)),
    car({ t: 0, x: 0, y: 0 }, 'given', 0.7),
    { k: 'dots', pts: NL_TREE.leaves, role: 'given', size: 4 },
    pt(goal, 'accent', 9, 'goal'), txt([1.8, 2.75], 'grid = 0.5', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ goal }) => cl(Math.round(dst(nlNear(goal), goal) * 20) / 20),
  tolerance: 0.08,
  live: ({ goal }, p) => [circ(goal, Math.max(p, 0.01), 'pred', { dash: true, width: 2 })],
  reveal: ({ goal }) => { const q = nlNear(goal); return [seg(goal, q, 'truth', 3), truthText(addP(mulP(addP(goal, q), 0.5), [0.3, 0.3]), n(dst(q, goal), 2), 15)]; },
  hints: ({ goal }) => {
    const d = dst(nlNear(goal), goal);
    return [
      [ring(goal, 0.3)],
      [note([1.8, -2.75], 'nearest dot', 15)],
      [circ(goal, Math.max(0.05, d - 0.2), 'hint', { dash: true }), circ(goal, d + 0.2, 'hint', { dash: true })],
      [mark(nlNear(goal))],
    ];
  },
  misconceptions: [{ test: (p) => p < 0.05, hint: () => [note([1.8, -2.75], 'no leaf sits on it', 15)] }],
}));

// ═════════════════════════ nonholonomic.canonical-paths ═════════════════════════
// Rotate – drive – rotate: aim the first turn.
interface AfI { th0: number; g: V2; th1: number }
P.push(defineProbe<AfI, number>({
  id: 'nonholonomic.canonical-paths/aim-first-turn', concept: 'nonholonomic.canonical-paths', pattern: 'set-angle',
  prompt: 'Turn first: where must the car point?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) {
      const th0 = r.pick([0, 90, 180, -90, 45, -135]) * DEG, g: V2 = [r.int(-4, 4), r.int(-4, 4)], th1 = r.pick([0, 45, 90, 135, 180, -45, -90, -135]) * DEG;
      const phi = Math.atan2(g[1], g[0]);
      if (Math.hypot(g[0], g[1]) >= 2.5 && angleDiff(phi, th0) >= 30 * DEG && angleDiff(phi, th1) >= 25 * DEG && angleDiff(phi, th0 + PI) >= 20 * DEG) return { th0, g, th1 };
    }
    return { th0: 0, g: [2, 3], th1: PI };
  },
  scene: ({ th0, g, th1 }) => scene2([-5, -5, 5, 5],
    { k: 'grid', step: 1, role: 'fixed' },
    car({ t: th0, x: 0, y: 0 }, 'given', 1.1), car({ t: th1, x: g[0], y: g[1] }, 'given', 1.1, { dash: true }), txt([g[0], g[1] - 0.8], 'goal', 14),
    { k: 'matrix', at: [-4.8, 4.85], rows: [['1 turn', '2 drive', '3 turn']], cell: 34, role: 'accent' }),
  widget: ({ th0 }) => ({ k: 'angle', center: [0, 0], start: th0, radius: 1.6 }),
  truth: ({ g }) => Math.atan2(g[1], g[0]),
  live: (_i, p) => [car({ t: p, x: 0, y: 0 }, 'pred', 1.1, { opacity: 0.6 }), seg([0, 0], clP(mulP(u2(p), 6.5)), 'pred', 1.5, true)],
  reveal: ({ th0, g, th1 }) => {
    const phi = Math.atan2(g[1], g[0]);
    return [car({ t: phi, x: 0, y: 0 }, 'truth', 1.1, { opacity: 0.7 }), seg([0, 0], g, 'truth', 3),
      { k: 'arc', c: [0, 0], r: 1.0, a0: Math.min(th0, phi), a1: Math.max(th0, phi), role: 'truth' }, car({ t: th1, x: g[0], y: g[1] }, 'truth', 1.1, { opacity: 0.6 })];
  },
  hints: ({ g }) => {
    const phi = Math.atan2(g[1], g[0]), q = Math.floor(phi / (PI / 2)) * (PI / 2);
    return [
      [ring(g, 0.5)],
      [note([0, -4.4], 'drive goes straight', 15)],
      [{ k: 'arc', c: [0, 0], r: 2.4, a0: q, a1: q + PI / 2, wedge: true, role: 'hint', opacity: 0.25 }],
      [seg([0, 0], [g[0], 0], 'hint', 2.5, true), seg([g[0], 0], g, 'hint', 2.5, true), ...(g[0] ? [note([g[0] / 2, g[1] > 0 ? -0.4 : 0.4], `${n(g[0])}`, 13)] : []), ...(g[1] ? [note([g[0] + (g[0] > 0 ? 0.4 : -0.4), g[1] / 2], `${n(g[1])}`, 13)] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { th1 }) => angleDiff(p, th1) < 10 * DEG, hint: () => [note([0, -4.4], 'the goal heading comes last', 14)] },
    { test: (p, { g }) => angleDiff(p, Math.atan2(g[1], g[0]) + PI) < 10 * DEG, hint: () => [note([0, -4.4], 'drive forward, not backwards', 14)] },
  ],
}));

// Turn α, drive d, turn β: where does the car end up?
interface TdI { p0: Pose2; a: number; d: number; b: number }
const tdEnd = ({ p0, a, d, b }: TdI): Pose2 => ({ t: p0.t + a + b, x: cl(p0.x + d * Math.cos(p0.t + a)), y: cl(p0.y + d * Math.sin(p0.t + a)) });
const deg = (x: number) => `${x > 0 ? '+' : '−'}${Math.round(Math.abs(x) / DEG)}°`;
P.push(defineProbe<TdI, Pose2>({
  id: 'nonholonomic.canonical-paths/turn-drive-turn', concept: 'nonholonomic.canonical-paths', pattern: 'place-frame',
  prompt: 'Where is the car after all three moves?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const p0: Pose2 = { t: r.pick([0, 90, 180, -90]) * DEG, x: r.int(-3, 1), y: r.int(-3, 1) };
      const a = r.sign() * r.pick([45, 90, 60, 30]) * DEG, d = r.int(2, 4), b = r() < 0.6 ? -a : r.sign() * 90 * DEG;
      const e = tdEnd({ p0, a, d, b });
      if (Math.abs(e.x) <= 4.2 && Math.abs(e.y) <= 4.2) return { p0, a, d, b };
    }
    return { p0: { t: 0, x: -2, y: -2 }, a: PI / 4, d: 3, b: -PI / 4 };
  },
  scene: ({ p0, a, d, b }) => scene2([-5, -5, 5, 5],
    { k: 'grid', step: 1, role: 'fixed' },
    car(p0, 'given', 1), txt([p0.x - 1.1, p0.y + 0.2], 'start', 13),
    { k: 'matrix', at: [-4.9, 4.9], rows: [[`1 turn ${deg(a)}`], [`2 drive ${d}`], [`3 turn ${deg(b)}`]], cell: 30, role: 'accent' },
    txt([3.6, 4.6], '+ = ccw', 13, 'fixed')),
  widget: ({ p0 }) => ({ k: 'frame', start: p0, snap: { pos: 0.1, ang: 15 * DEG } }),
  truth: tdEnd,
  live: (_i, p) => [car(p, 'pred', 1, { opacity: 0.55 })],
  reveal: (i) => { const e = tdEnd(i); return [car({ ...i.p0, t: i.p0.t + i.a }, 'truth', 1, { opacity: 0.4 }), seg([i.p0.x, i.p0.y], [e.x, e.y], 'truth', 3), car(e, 'truth', 1), { k: 'frame', pose: e, role: 'truth', len: 0.8 }]; },
  hints: ({ p0, a, d }) => [
    [ring([p0.x, p0.y], 0.7)],
    [car({ ...p0, t: p0.t + a }, 'hint', 1, { opacity: 0.6 }), note([p0.x, p0.y + 0.9], 'after step 1', 13)],
    [circ([p0.x, p0.y], d, 'hint', { dash: true })],
    [nudge([p0.x, p0.y], clP([p0.x + 1.4 * Math.cos(p0.t + a), p0.y + 1.4 * Math.sin(p0.t + a)]), 'drive this way')],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(p.x - i.p0.x - i.d * Math.cos(i.p0.t), p.y - i.p0.y - i.d * Math.sin(i.p0.t)) < 0.3, hint: () => [note([0, -4.5], 'turn first, then drive', 14)] },
    { test: (p, i) => { const e = tdEnd(i); return Math.hypot(p.x - e.x, p.y - e.y) < 0.3 && angleDiff(p.t, e.t) > 12 * DEG; }, hint: () => [note([0, -4.5], 'the last turn sets heading', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.nilpotent-approximation ═════════════════════════
// Each pass divides the error by f: how many passes until it drops below the goal line?
interface PbI { e0: number; f: number; tau: number }
const pbK = ({ e0, f, tau }: PbI) => { let k = 0, e = e0; while (e >= tau && k < 30) { e /= f; k++; } return k; };
const pbX = (k: number) => k * 0.95, pbY = (e: number) => cl(Math.log10(e) * 2);
const pbDot = (i: PbI, k: number, role: Role, lbl = true): El2[] => {
  const e = i.e0 / i.f ** k, y = Math.max(pbY(e), -6.9);
  return [pt([pbX(k), y], role, 6), ...(lbl ? [txt([pbX(k) + 0.1, y + 0.4], n(e, 3), 11, role)] : [])];
};
P.push(defineProbe<PbI, number>({
  id: 'nonholonomic.nilpotent-approximation/passes-below', concept: 'nonholonomic.nilpotent-approximation', pattern: 'count',
  prompt: 'How many passes until it is below?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) {
      const i = { e0: r.pick([1, 2]), f: r.pick([2, 3, 4]), tau: r.pick([0.1, 0.05, 0.01]) };
      const t = pbK(i);
      if (t >= 3 && t <= 10) return i;
    }
    return { e0: 1, f: 2, tau: 0.01 };
  },
  scene: (i) => scene2([-1.9, -7.6, 11.2, 2.0],
    ...[1, 0.1, 0.01, 0.001].flatMap((v): El2[] => [seg([-0.15, pbY(v)], [10.6, pbY(v)], 'fixed', 0.8), txt([-1.05, pbY(v)], String(v), 12, 'fixed')]),
    ...rngList(0, 11).map((k) => txt([pbX(k), -7.25], String(k), 12, 'fixed')), txt([10.6, -6.75], 'pass', 13, 'fixed'),
    seg([-0.2, pbY(i.tau)], [10.6, pbY(i.tau)], 'accent', 2.5, true), txt([9.6, pbY(i.tau) + 0.4], `goal ${i.tau}`, 14, 'accent'),
    ...pbDot(i, 0, 'given'), ...pbDot(i, 1, 'given'), txt([5, 1.45], `error ÷ ${i.f} each pass`, 16, 'accent')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: pbK,
  live: (i, p) => rngList(2, Math.min(p, 11)).flatMap((k) => pbDot(i, k, 'pred', k === Math.min(p, 11))),
  reveal: (i) => [...rngList(2, pbK(i)).flatMap((k) => pbDot(i, k, 'truth', k === pbK(i))), truthText([pbX(pbK(i)), pbY(i.e0 / i.f ** pbK(i)) - 0.6], `pass ${pbK(i)}`, 14)],
  hints: (i) => {
    const t = pbK(i);
    return [
      [ring([-0.2, pbY(i.tau)], 0.45)],
      [nudge([pbX(1) + 0.3, pbY(i.e0 / i.f) - 0.1], [pbX(2.5), pbY(i.e0 / i.f ** 2.5)]), note([8.6, 0.75], 'down each pass', 14)],
      [bracket(pbX(Math.max(0, t - 2)), pbX(t + 1), -6.85)],
      [...pbDot(i, 2, 'hint'), ...pbDot(i, 3, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === pbK(i) - 1, hint: () => [note([5, 0.75], 'that pass is still above', 14)] },
    { test: (p, i) => p === pbK(i) + 1, hint: () => [note([5, 0.75], 'one pass earlier is enough', 14)] },
  ],
}));

// One steering pass after another: which error plot fits this system?
type EtSys = 'brockett' | 'chain' | 'unicycle' | 'trig';
const ET: Record<EtSys, { eq: string[]; nil: boolean; fact: string }> = {
  brockett: { eq: ['q̇_1 = u_1', 'q̇_2 = u_2', 'q̇_3 = q_{1}u_2 − q_{2}u_1'], nil: true, fact: '[g_1,[g_1,g_2]] = 0' },
  chain: { eq: ['q̇_1 = u_1', 'q̇_2 = u_2', 'q̇_3 = q_{2}u_1'], nil: true, fact: '[g_1,[g_1,g_2]] = 0' },
  unicycle: { eq: ['ẋ = u_1 cos θ', 'ẏ = u_1 sin θ', 'θ̇ = u_2'], nil: false, fact: 'ad²_{g₂}g_1 = −g_1' },
  trig: { eq: ['q̇_1 = u_1', 'q̇_2 = u_2', 'q̇_3 = u_2 sin q_1'], nil: false, fact: 'ad³_{g₁}g_2 ≠ 0' },
};
type EtK = 'exact' | 'halves' | 'flat' | 'grows';
const ET_E: Record<EtK, (k: number) => number> = { exact: (k) => (k === 0 ? 1 : 0), halves: (k) => 0.5 ** k, flat: () => 0.85, grows: (k) => Math.min(1.5, 0.6 * 1.25 ** k) };
function etCard(kd: EtK): Scene2 {
  const p = mkPlot(0, 5, 0, 1.6, 0, 0, 3, 2), pts = rngList(0, 5).map((k) => p.P(k, ET_E[kd](k)));
  return scene2([-0.7, -0.65, 3.7, 2.85], ...axes(p, 'pass', 'err', [1]), poly(pts, 'accent', 2), { k: 'dots', pts, role: 'accent', size: 4 });
}
P.push(defineProbe<{ sys: EtSys; order: EtK[] }, number>({
  id: 'nonholonomic.nilpotent-approximation/error-trend', concept: 'nonholonomic.nilpotent-approximation', pattern: 'pick-picture',
  prompt: 'Repeat the steering pass: which error plot?', difficulty: 3,
  generate: (r) => ({ sys: r.pick(['brockett', 'chain', 'unicycle', 'trig'] as EtSys[]), order: r.shuffle(['exact', 'halves', 'flat', 'grows'] as EtK[]) }),
  scene: ({ sys }) => scene2([-4, -2.3, 4, 2.3],
    ...ET[sys].eq.map((e, k) => txt([0, 1.3 - k * 0.85], e, 22)),
    txt([0, -1.85], 'start near goal', 14, 'fixed')),
  widget: ({ order }) => ({ k: 'choice', options: order.map(etCard) }),
  truth: ({ sys, order }) => order.indexOf(ET[sys].nil ? 'exact' : 'halves'),
  reveal: ({ sys }) => [truthText([0, 2.0], ET[sys].nil ? 'nilpotent: exact' : 'not nilpotent: halves', 16)],
  hints: ({ sys }) => [
    [box([0, 0.45], 6.4, 2.7)],
    [note([0, 2.0], 'brackets vanish?', 15)],
    [note([-2.9, -1.85], 'stalls, grows: no', 13)],
    [note([2.6, -1.85], ET[sys].fact, 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'flat' || order[p] === 'grows', hint: () => [note([0, 2.0], 'each pass at least halves', 14)] },
    { test: (p, { sys, order }) => ET[sys].nil && order[p] === 'halves', hint: () => [note([0, 2.0], 'nilpotent: one pass is exact', 14)] },
    { test: (p, { sys, order }) => !ET[sys].nil && order[p] === 'exact', hint: () => [note([0, 2.0], 'only nilpotent is exact', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.first-order-controllable ═════════════════════════
// m inputs, all first brackets independent: how many states?
const fcDots = (m: number) => rngList(0, m - 1).map((k): V2 => clP(mulP(u2(PI / 2 + (2 * PI * k) / m), 2)));
P.push(defineProbe<{ m: number }, number>({
  id: 'nonholonomic.first-order-controllable/state-count', concept: 'nonholonomic.first-order-controllable', pattern: 'count',
  prompt: 'How many states can these inputs steer?', difficulty: 2,
  generate: (r) => ({ m: r.int(2, 5) }),
  scene: ({ m }) => scene2([-4.4, -3.2, 4.4, 3.4],
    ...fcDots(m).flatMap((p, k): El2[] => [pt(p, 'accent', 9), txt(addP(p, mulP(u2(PI / 2 + (2 * PI * k) / m), 0.55)), `g_${k + 1}`, 16, 'accent')]),
    txt([0, -2.85], 'first-order controllable', 15), txt([3.4, -2.2], `m = ${m}`, 22)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m }) => (m * (m + 1)) / 2,
  reveal: ({ m }) => {
    const d = fcDots(m);
    return [...d.flatMap((a, i) => d.slice(i + 1).map((b) => seg(a, b, 'truth', 2))), truthText([0, -0.6], `${m} + ${(m * (m - 1)) / 2} = ${(m * (m + 1)) / 2}`, 18)];
  },
  hints: ({ m }) => {
    const d = fcDots(m);
    return [
      [ring([0, 0], 2.6)],
      [note([-3.3, 2.9], 'inputs + pairs', 15)],
      [...d.slice(1).map((b) => seg(d[0]!, b, 'hint', 2.5)), note([3.3, 2.9], 'one per pair', 14)],
      d.flatMap((a, i) => d.slice(i + 1).map((b) => seg(a, b, 'hint', 1.5, true))),
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === m * m, hint: () => [note([0, 3.15], 'pairs are unordered', 14)] },
    { test: (p, { m }) => p === (m * (m - 1)) / 2, hint: () => [note([0, 3.15], 'count the inputs too', 14)] },
    { test: (p, { m }) => p === 2 * m && m !== 3, hint: () => [note([0, 3.15], 'one bracket per pair', 14)] },
  ],
}));

// Growth vectors: which describe first-order controllable systems?
const GV_OK = [[2, 3], [3, 6], [4, 10]], GV_BAD = [[2, 3, 4], [2, 3, 5], [3, 5], [3, 5, 6], [3, 6, 7], [4, 8], [4, 10, 12]];
const gvOk = (g: readonly number[]) => g.length === 2 && g[1] === (g[0]! * (g[0]! + 1)) / 2;
function gvCard(g: readonly number[]): Scene2 {
  return scene2([-0.4, -1.0, 3.6, 2.9],
    ...g.flatMap((r, k): El2[] => [rect(0.3 + k, 0, 1.0 + k, r * 0.2, 'accent', { fill: true, opacity: 0.5 }), txt([0.65 + k, r * 0.2 + 0.3], String(r), 14, 'accent')]),
    seg([0, 0], [3.3, 0], 'fixed', 1.5), txt([1.6, -0.6], `(${g.join(', ')})`, 18));
}
P.push(defineProbe<{ gs: number[][] }, number[]>({
  id: 'nonholonomic.first-order-controllable/growth-pick', concept: 'nonholonomic.first-order-controllable', pattern: 'pick-picture',
  prompt: 'Pick every first-order controllable growth vector.', difficulty: 3,
  generate: (r) => { const k = r.int(1, 2); return { gs: r.shuffle([...r.shuffle([...GV_OK]).slice(0, k), ...r.shuffle([...GV_BAD]).slice(0, 4 - k)]) }; },
  scene: () => scene2([-4, -2.2, 4, 2.2],
    txt([0, 1.5], 'level 1: m fields', 18), txt([0, 0.6], 'level 2: + all pairs', 18), txt([0, -0.3], 'then everything spanned', 18),
    txt([0, -1.5], 'bars = rank per level', 14, 'fixed')),
  widget: ({ gs }) => ({ k: 'pick', options: gs.map(gvCard) }),
  truth: ({ gs }) => gs.map((g, j) => (gvOk(g) ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([0, -1.0], 'two levels, n = m(m+1)/2', 15)],
  hints: () => [
    [box([0, 0.6], 6.2, 0.7)],
    [note([0, 2.0], 'only two levels', 15)],
    [note([0, -1.95], 'level 2 = m(m+1)/2', 14)],
    [note([2.9, -1.0], 'm = 5 → 15', 14)],
  ],
  misconceptions: [
    { test: (p, { gs }) => p.some((j) => gs[j]!.length > 2), hint: () => [note([0, 2.0], 'first-order stops at level 2', 14)] },
    { test: (p, { gs }) => p.some((j) => gs[j]!.length === 2 && !gvOk(gs[j]!)), hint: () => [note([0, 2.0], 'level 2 must reach m(m+1)/2', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.brockett-system ═════════════════════════
// Two straight legs in the (q₁, q₂) plane: what is the change in q₃?
interface LlI { s: V2; legs: V2[] }
const llC = ({ s, legs }: LlI) => { let q = s; return legs.map((d) => { const c = q[0] * d[1] - q[1] * d[0]; q = addP(q, d); return c; }); };
const llT = (i: LlI) => llC(i).reduce((a, b) => a + b, 0);
const LL_C: V2 = [0, 5.2], LL_S = 1.15, llW = qW(LL_C, LL_S);
const llPts = ({ s, legs }: LlI) => legs.reduce<V2[]>((acc, d) => [...acc, addP(last(acc), d)], [s]);
P.push(defineProbe<LlI, number>({
  id: 'nonholonomic.brockett-system/legs-lift', concept: 'nonholonomic.brockett-system', pattern: 'place-point',
  prompt: 'After both legs, where is q₃?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      let i: LlI;
      if (r() < 0.25) { const s: V2 = [r.int(-1, 1), r.int(-1, 1)], d: V2 = r.pick([[2, 0], [0, 2], [-2, 0], [0, -2], [2, 2], [-2, 2]] as V2[]); i = { s, legs: [d, mulP(d, -1)] }; }
      else {
        const s: V2 = [r.int(-2, 2), r.int(-2, 2)], h = r() < 0.5;
        const a = r.sign() * r.int(1, 3), b = r.sign() * r.int(1, 3);
        i = { s, legs: h ? [[a, 0], [0, b]] : [[0, a], [b, 0]] };
      }
      const pts = llPts(i), t = llT(i);
      if (pts.every((p) => Math.abs(p[0]) <= 3 && Math.abs(p[1]) <= 3) && Math.abs(t) <= 7 && dst(pts[0]!, last(pts)) > 0.5) return i;
    }
    return { s: [1, 1], legs: [[2, 0], [0, 1]] };
  },
  scene: (i) => {
    const pts = llPts(i).map(llW);
    return scene2([-9, -2.2, 9, 9.4],
      { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' }, txt([-6.6, 0.9], 'Δq_3 = ?', 18, 'accent'),
      ...qPanel(LL_C, 3, LL_S),
      arr(pts[0]!, pts[1]!, 'accent', '1'), arr(pts[1]!, pts[2]!, 'accent', '2'), pt(pts[0]!, 'given', 7, 'start'),
      txt([6.4, 7.6], 'q̇_1 = u_1', 15), txt([6.4, 6.9], 'q̇_2 = u_2', 15), txt([6.4, 6.2], 'q̇_3 = q_{1}u_2 − q_{2}u_1', 15));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 8, display: 'numberline' }),
  truth: llT,
  reveal: (i) => { const c = llC(i); return [truthPoint([llT(i), 0], n(llT(i))), truthText([llT(i), 1.4], `${n(c[0]!)} + ${n(c[1]!)}`.replace('+ −', '− '), 15)]; },
  hints: (i) => {
    const pts = llPts(i).map(llW), t = llT(i), c = llC(i);
    return [
      [ring(mulP(addP(pts[0]!, pts[1]!), 0.5), 0.6)],
      [box([6.4, 6.2], 3.9, 0.6)],
      [t > 0 ? bracket(0, 8) : t < 0 ? bracket(-8, 0) : bracket(-1, 1)],
      [note(addP(mulP(addP(pts[0]!, pts[1]!), 0.5), i.legs[0]![0] === 0 ? [-1.5, 0] : [0, -0.6]), `leg 1: ${n(c[0]!)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => llT(i) !== 0 && p === -llT(i), hint: () => [note([0, -1.5], 'sign: q_{1}u_2 comes first', 14)] },
    { test: (p, i) => { const c = llC(i); return c[0] !== 0 && c[1] !== 0 && (p === c[0] || p === c[1]); }, hint: () => [note([0, -1.5], 'add up both legs', 14)] },
  ],
}));

// The bracket [g₁, g₂] of Brockett's fields at a point: where does its arrow end?
interface BaI { q: V3 }
const baG1 = (q: V3): V3 => [1, 0, -q[1]], baG2 = (q: V3): V3 => [0, 1, q[0]];
const add3 = (a: V3, b: V3): V3 => [cl(a[0] + b[0]), cl(a[1] + b[1]), cl(a[2] + b[2])];
P.push(defineProbe<BaI, V3>({
  id: 'nonholonomic.brockett-system/bracket-arrow', concept: 'nonholonomic.brockett-system', pattern: 'place-point',
  prompt: 'Where does the bracket arrow end?', difficulty: 3,
  generate: (r) => { const a = r.pick([-1, 0, 1]), b = r.pick(a === 0 ? [-1, 1] : [-1, 0, 1]); return { q: [a, b, r.pick([-1, -0.5, 0])] }; },
  scene: ({ q }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 5, role: 'x', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 5, role: 'y', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 5, role: 'z', solid: true },
    { k: 'text3', at: [2.6, 0, 0], text: 'q_1', size: 15 }, { k: 'text3', at: [0, 2.6, 0], text: 'q_2', size: 15 }, { k: 'text3', at: [0, 0, 2.6], text: 'q_3', size: 15 },
    { k: 'point3', at: q, role: 'given', size: 0.08 },
    { k: 'arrow3', from: q, to: add3(q, baG1(q)), role: 'accent', label: 'g_1' }, { k: 'arrow3', from: q, to: add3(q, baG2(q)), role: 'accent', label: 'g_2' },
    { k: 'text3', at: [-1.6, -1.8, 2.3], text: 'g_1 = (1, 0, −q_2)', size: 15 }, { k: 'text3', at: [-1.6, -1.8, 1.9], text: 'g_2 = (0, 1, q_1)', size: 15 },
  ], { distance: 8, target: [q[0], q[1], 0.6], yaw: 0.7, pitch: 0.35 }),
  widget: ({ q }) => ({ k: 'point3', start: add3(q, [0.8, -0.8, 0.5]) }),
  truth: ({ q }) => add3(q, [0, 0, 2]),
  tolerance: 0.3,
  live: ({ q }, p) => [{ k: 'arrow3', from: q, to: p, role: 'pred' }],
  reveal: ({ q }) => [{ k: 'arrow3', from: q, to: add3(q, [0, 0, 2]), role: 'truth', label: '[g_1, g_2]' }, { k: 'text3', at: add3(q, [0.5, 0, 2.2]), text: '(0, 0, 2)', role: 'truth', size: 15 }],
  hints: ({ q }) => [
    [ring3(q, 0.3)],
    [note3(add3(q, [0.4, 0.4, -0.5]), 'q_1, q_2 parts cancel')],
    [{ k: 'axis3', point: q, dir: [0, 0, 1], length: 5, role: 'hint' }],
    [note3(add3(q, [0.6, 0, 1.0]), '(0,0,1) − (0,0,−1)')],
  ],
  misconceptions: [{ test: (p, { q }) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2] + 2) < 0.35, hint: ({ q }) => [note3(add3(q, [0, 0, 2.6]), 'it points up: +2')] }],
}));

// ═════════════════════════ nonholonomic.brockett-area-rule ═════════════════════════
const AR_C: V2 = [0, 5.2], AR_S = 1.15, arW = qW(AR_C, AR_S);
interface ArI { cs: V2[] }
P.push(defineProbe<ArI, number>({
  id: 'nonholonomic.brockett-area-rule/loop-lift', concept: 'nonholonomic.brockett-area-rule', pattern: 'place-point',
  prompt: 'After this loop, where is q₃?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      let cs: V2[];
      if (r() < 0.55) {
        const w = r.int(1, 3), h = r.int(1, 3); if (w * h > 6) continue;
        const x = r.int(-3, 3 - w), y = r.int(-3, 3 - h); cs = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
      } else {
        const a = r.int(2, 4), b = r.int(1, 3), sx = r.sign(), sy = r.sign(), x = r.int(-3, 3), y = r.int(-3, 3);
        cs = [[x, y], [x + sx * a, y], [x, y + sy * b]];
        if (cs.some((p) => Math.abs(p[0]) > 3 || Math.abs(p[1]) > 3)) continue;
      }
      if (r() < 0.5) cs.reverse();
      const t = 2 * shoelace(cs);
      if (Math.abs(t) >= 2 && Math.abs(t) <= 12) return { cs };
    }
    return { cs: [[0, 0], [2, 0], [2, 1], [0, 1]] };
  },
  scene: ({ cs }) => scene2([-13, -2.2, 13, 9.4],
    { k: 'numberline', from: -12, to: 12, step: 1, role: 'fixed' }, txt([-9, 0.9], 'Δq_3 = ?', 18, 'accent'),
    ...qPanel(AR_C, 3, AR_S),
    poly(cs.map(arW), 'accent', 2.5, { closed: true }), ...edgeArrows(cs.map(arW)), pt(arW(cs[0]!), 'given', 7, 'start'),
    txt([8.6, 7.3], 'q̇_3 = q_{1}q̇_2 − q_{2}q̇_1', 15)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'numberline' }),
  truth: ({ cs }) => 2 * shoelace(cs),
  reveal: ({ cs }) => [poly(cs.map(arW), 'truth', 1, { closed: true, fill: true, opacity: 0.3 }), truthPoint([2 * shoelace(cs), 0], n(2 * shoelace(cs)))],
  hints: ({ cs }) => {
    const W = cs.map(arW), xs = W.map((p) => p[0]), ys = W.map((p) => p[1]), t = 2 * shoelace(cs);
    return [
      [rect(Math.min(...xs) - 0.25, Math.min(...ys) - 0.25, Math.max(...xs) + 0.25, Math.max(...ys) + 0.25, 'hint', { width: 2.5 })],
      [note([8.6, 6.4], 'ccw → q_3 up', 15)],
      [t > 0 ? bracket(0, 12) : bracket(-12, 0)],
      [note([8.6, 5.5], `area = ${n(Math.abs(shoelace(cs)))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { cs }) => p === shoelace(cs), hint: () => [note([0, -1.5], 'Δq_3 is twice the area', 14)] },
    { test: (p, { cs }) => p === -2 * shoelace(cs), hint: () => [note([0, -1.5], 'clockwise lowers q_3', 14)] },
  ],
}));

// A figure eight: two lobes, opposite senses. Net change in q₃?
interface F8I { o: V2; w1: number; h1: number; w2: number; h2: number; dir: 1 | -1 }
const f8Lobes = ({ o, w1, h1, w2, h2, dir }: F8I): [V2[], V2[]] => {
  const A: V2[] = [o, [o[0] + w1, o[1]], [o[0] + w1, o[1] + h1], [o[0], o[1] + h1]];
  const B: V2[] = [o, [o[0], o[1] - h2], [o[0] - w2, o[1] - h2], [o[0] - w2, o[1]]];
  return dir === 1 ? [A, B] : [[...A].reverse(), [...B].reverse()];
};
const f8T = (i: F8I) => 2 * (i.w1 * i.h1 - i.w2 * i.h2) * i.dir;
P.push(defineProbe<F8I, number>({
  id: 'nonholonomic.brockett-area-rule/figure-eight', concept: 'nonholonomic.brockett-area-rule', pattern: 'place-point',
  prompt: 'Figure eight: where does q₃ end up?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const w1 = r.int(1, 3), h1 = r.int(1, 3), w2 = r.int(1, 3), h2 = r.int(1, 3);
      if (Math.abs(w1 * h1 - w2 * h2) > 5) continue;
      if (-3 + w2 > 3 - w1 || -3 + h2 > 3 - h1) continue;
      return { o: [r.int(-3 + w2, 3 - w1), r.int(-3 + h2, 3 - h1)], w1, h1, w2, h2, dir: r() < 0.5 ? 1 : -1 };
    }
    return { o: [0, 0], w1: 2, h1: 2, w2: 1, h2: 2, dir: 1 };
  },
  scene: (i) => {
    const [A, B] = f8Lobes(i);
    return scene2([-13, -2.2, 13, 9.4],
      { k: 'numberline', from: -12, to: 12, step: 1, role: 'fixed' }, txt([-9, 0.9], 'Δq_3 = ?', 18, 'accent'),
      ...qPanel(AR_C, 3, AR_S),
      poly(A.map(arW), 'accent', 2.5, { closed: true }), poly(B.map(arW), 'accent', 2.5, { closed: true }),
      ...edgeArrows(A.map(arW)), ...edgeArrows(B.map(arW)), pt(arW(i.o), 'given', 7, 'cross'),
      txt([8.6, 7.3], 'Δq_3 = 2 × area', 15), txt([8.6, 6.6], 'ccw +, cw −', 15));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 12, display: 'numberline' }),
  truth: f8T,
  reveal: (i) => {
    const [A, B] = f8Lobes(i);
    return [poly(A.map(arW), 'truth', 1, { closed: true, fill: true, opacity: 0.3 }), poly(B.map(arW), 'truth', 1, { closed: true, fill: true, opacity: 0.15 }), truthPoint([f8T(i), 0], n(f8T(i)))];
  },
  hints: (i) => {
    const [A, B] = f8Lobes(i), cA = arW(addP(i.o, [i.w1 / 2, i.h1 / 2])), cB = arW(addP(i.o, [-i.w2 / 2, -i.h2 / 2])), t = f8T(i);
    return [
      [ring(arW(i.o), 0.5)],
      [note([8.6, 5.6], 'lobes turn oppositely', 14)],
      [t > 0 ? bracket(0, 12) : t < 0 ? bracket(-12, 0) : bracket(-1, 1)],
      [note(cA, `${shoelace(A) > 0 ? '+' : '−'}2·${i.w1 * i.h1}`, 14), note(cB, `${shoelace(B) > 0 ? '+' : '−'}2·${i.w2 * i.h2}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p) === 2 * (i.w1 * i.h1 + i.w2 * i.h2), hint: () => [note([0, -1.5], 'one lobe subtracts', 14)] },
    { test: (p, i) => f8T(i) !== 0 && p === -f8T(i), hint: () => [note([0, -1.5], 'check each lobe direction', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.least-squares-steering ═════════════════════════
// Piecewise-constant inputs: what is ∫‖u‖² dt?
interface CpI { a: number; b: number; tau: number }
const cpT = ({ a, b, tau }: CpI) => a * a * tau + b * b * (1 - tau);
const CP1 = mkPlot(0, 1, -3.3, 3.3, 0, 5.2, 8, 3.6), CP2 = mkPlot(0, 1, -3.3, 3.3, 0, 0.4, 8, 3.6);
P.push(defineProbe<CpI, number>({
  id: 'nonholonomic.least-squares-steering/cost-from-plots', concept: 'nonholonomic.least-squares-steering', pattern: 'set-value',
  prompt: 'What does this steering cost?', difficulty: 2,
  generate: (r) => ({ a: r.sign() * r.int(1, 3), b: r.sign() * r.int(1, 3), tau: r.pick([0.25, 0.5, 0.75]) }),
  scene: ({ a, b, tau }) => scene2([-1.8, -0.6, 10.6, 10.4],
    ...axes(CP1, 't', 'u_1', [-3, 3], [1]), ...axes(CP2, 't', 'u_2', [-3, 3], [1]),
    poly([CP1.P(0, a), CP1.P(tau, a), CP1.P(tau, 0), CP1.P(1, 0)], 'accent', 3), poly([CP2.P(0, 0), CP2.P(tau, 0), CP2.P(tau, b), CP2.P(1, b)], 'accent', 3),
    seg(CP1.P(tau, -3.3), CP1.P(tau, 3.3), 'fixed', 1, true), seg(CP2.P(tau, -3.3), CP2.P(tau, 3.3), 'fixed', 1, true),
    txt([CP2.X(tau), CP2.oy - 0.3], `t = ${tau}`, 12, 'fixed'),
    txt([5.4, 9.9], 'cost = ∫(u_1² + u_2²)dt', 18)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 0, display: 'slider' }),
  truth: cpT,
  reveal: ({ a, b, tau }) => [
    rect(CP1.X(0), CP1.Y(0), CP1.X(tau), CP1.Y(a), 'truth', { fill: true, opacity: 0.25 }), rect(CP2.X(tau), CP2.Y(0), CP2.X(1), CP2.Y(b), 'truth', { fill: true, opacity: 0.25 }),
    truthText([9.4, 4.6], `= ${n(cpT({ a, b, tau }))}`, 20)],
  hints: ({ a, b, tau }) => {
    const t = cpT({ a, b, tau }), lo = Math.max(0, Math.floor(t - 1.5)), hi = Math.ceil(t + 1.5);
    return [
      [box([5.4, 9.9], 5.6, 0.7)],
      [note([9.2, 7.0], 'square each piece', 14)],
      [note([9.2, 2.2], `between ${lo} and ${hi}`, 14)],
      [note([CP1.X(tau / 2), CP1.Y(a) + (a > 0 ? 0.4 : -0.4)], `${n(a)}²·${tau} = ${n(a * a * tau)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - (Math.abs(i.a) * i.tau + Math.abs(i.b) * (1 - i.tau))) < 0.13 && Math.abs(p - cpT(i)) > 0.13, hint: () => [note([5.4, 4.6], 'square the inputs first', 14)] },
    { test: (p, i) => Math.abs(p - (i.a * i.a + i.b * i.b)) < 0.13 && Math.abs(p - cpT(i)) > 0.13, hint: () => [note([5.4, 4.6], 'weight each by its time', 14)] },
  ],
}));

// Scale an input by k: by what factor does its cost grow?
type ScShape = 'sin' | 'tri' | 'bump';
const SC_F: Record<ScShape, U> = { sin: (t) => Math.sin(2 * PI * t), tri: (t) => (t < 0.5 ? 2 * t : 2 - 2 * t), bump: (t) => Math.sin(PI * t) ** 2 };
const SCP = mkPlot(0, 1, -3.3, 3.3, 0.6, 1.4, 8.8, 5.4);
P.push(defineProbe<{ k: number; sh: ScShape }, number>({
  id: 'nonholonomic.least-squares-steering/scale-factor', concept: 'nonholonomic.least-squares-steering', pattern: 'place-point',
  prompt: 'Scale the input: how much does cost grow?', difficulty: 2,
  generate: (r) => ({ k: r.pick([2, 3, 0.5, 1.5]), sh: r.pick(['sin', 'tri', 'bump'] as ScShape[]) }),
  scene: ({ k, sh }) => scene2([-0.9, -2.2, 10.9, 7.6],
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' }, txt([5, -1.5], 'cost factor', 15, 'fixed'),
    ...axes(SCP, 't', 'u', [-3, 3]),
    plotF(SCP, SC_F[sh], 'given', 2.5), plotF(SCP, (t) => k * SC_F[sh](t), 'accent', 3, 48, { dash: true }),
    txt([2.2, 7.25], 'u', 16), txt([4.6, 7.25], `${n(k)}·u`, 16, 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 1, display: 'numberline' }),
  truth: ({ k }) => k * k,
  reveal: ({ k }) => [truthPoint([k * k, 0], `${n(k)}² = ${n(k * k)}`)],
  hints: ({ k, sh }) => {
    const tp = sh === 'sin' ? 0.25 : 0.5;
    return [
      [ring(SCP.P(tp, SC_F[sh](tp)), 0.35), ring(SCP.P(tp, k * SC_F[sh](tp)), 0.35)],
      [note([7.6, 5.4], 'cost squares u', 15)],
      [bracket(Math.max(0, Math.min(k, k * k) - 0.25), Math.max(k, k * k) + 0.25)],
      [note([7.6, 4.6], '(k·u)² = k²·u²', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([5, 1.0], 'cost grows with the square', 14)] },
    { test: (p, { k }) => p === 2 * k && k !== 2, hint: () => [note([5, 1.0], 'square it, do not double', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.brockett-euler-lagrange ═════════════════════════
type MlK = 'flat' | 'rise' | 'fall' | 'osc';
const mlF = (k: MlK, l0: number): U => (k === 'flat' ? () => l0 : k === 'rise' ? (t) => l0 - 1 + 2 * t : k === 'fall' ? (t) => l0 + 1 - 2 * t : (t) => l0 + Math.sin(2 * PI * t));
function mlCard(k: MlK, l0: number): Scene2 {
  const p = mkPlot(0, 1, -3, 3, 0, 0, 3, 2.6);
  return scene2([-0.8, -0.3, 3.7, 3.3], ...axes(p, 't', 'λ', [-2, 2]), plotF(p, mlF(k, l0), 'accent', 2.5, 32));
}
P.push(defineProbe<{ order: MlK[]; l0: number }, number>({
  id: 'nonholonomic.brockett-euler-lagrange/multiplier-plot', concept: 'nonholonomic.brockett-euler-lagrange', pattern: 'pick-picture',
  prompt: 'How does the multiplier λ change over time?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle(['flat', 'rise', 'fall', 'osc'] as MlK[]), l0: r.pick([1, 1.5, -1, 2, -1.5]) }),
  scene: () => scene2([-5, -2.3, 5, 2.3],
    txt([0, 1.6], 'q̇_1 = u_1,  q̇_2 = u_2', 18), txt([0, 0.6], 'L = ½‖u‖² + λ(q̇_3 − q_{1}u_2 + q_{2}u_1)', 20),
    txt([0, -0.5], 'Euler–Lagrange in q_1, q_2, q_3', 15, 'fixed'), txt([0, -1.6], 'cheapest steering', 15, 'accent')),
  widget: ({ order, l0 }) => ({ k: 'choice', options: order.map((k) => mlCard(k, l0)) }),
  truth: ({ order }) => order.indexOf('flat'),
  reveal: () => [truthText([0, -1.0], 'λ̇ = 0: constant', 18)],
  hints: () => [
    [box([2.4, 0.6], 4.6, 0.7)],
    [note([0, -2.1], 'E–L for q_3', 15)],
    [note([-2.8, -1.1], 'd/dt(∂L/∂q̇_3) = ∂L/∂q_3', 14)],
    [note([2.9, -1.1], '∂L/∂q_3 = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'rise' || order[p] === 'fall', hint: () => [note([0, 2.1], 'nothing pushes λ: λ̇ = 0', 14)] },
    { test: (p, { order }) => order[p] === 'osc', hint: () => [note([0, 2.1], 'u turns; λ stays put', 14)] },
  ],
}));

// u̇ = Λu with rate λ: where does the input arrow point after one second?
interface TiI { th0: number; lam: number }
P.push(defineProbe<TiI, number>({
  id: 'nonholonomic.brockett-euler-lagrange/turning-input', concept: 'nonholonomic.brockett-euler-lagrange', pattern: 'set-angle',
  prompt: 'Where does the input point at t = 1?', difficulty: 2,
  generate: (r) => ({ th0: r.int(0, 11) * 30 * DEG, lam: r.pick([1, 1.5, 2, 2.5, -1, -1.5, -2]) }),
  scene: ({ th0, lam }) => scene2([-3.4, -3.2, 3.4, 3.2],
    circ([0, 0], 2, 'fixed', { dash: true, width: 1 }), arr([0, 0], clP(mulP(u2(th0), 2)), 'accent', 'u(0)', 3),
    txt([-2.4, 2.8], 'u̇ = Λu', 18), { k: 'matrix', at: [1.3, 3.05], rows: [['0', `${n(-lam)}`], [`${n(lam)}`, '0']], cell: 26 }, txt([0.9, 2.8], 'Λ =', 16),
    txt([-2.4, -2.8], 'rad per second', 13, 'fixed')),
  widget: ({ th0 }) => ({ k: 'angle', center: [0, 0], start: th0, radius: 2 }),
  truth: ({ th0, lam }) => th0 + lam,
  live: (_i, p) => [arr([0, 0], clP(mulP(u2(p), 2)), 'pred', 'u(1)', 3)],
  reveal: ({ th0, lam }) => [{ k: 'arc', c: [0, 0], r: 1.3, a0: Math.min(th0, th0 + lam), a1: Math.max(th0, th0 + lam), role: 'truth' }, arr([0, 0], clP(mulP(u2(th0 + lam), 2)), 'truth', `${n(lam)} rad`, 3)],
  hints: ({ th0, lam }) => {
    const s = Math.sign(lam), a1 = th0 + s * 0.6;
    return [
      [ring(clP(mulP(u2(th0), 2)), 0.35)],
      [{ k: 'arc', c: [0, 0], r: 2.45, a0: Math.min(th0, a1), a1: Math.max(th0, a1), role: 'hint' }, nudge(clP(mulP(u2(th0 + s * 0.45), 2.45)), clP(mulP(u2(a1), 2.45)), s > 0 ? 'ccw' : 'cw')],
      [{ k: 'arc', c: [0, 0], r: 1.6, a0: Math.min(th0 + lam - 0.5, th0 + lam + 0.5), a1: Math.max(th0 + lam - 0.5, th0 + lam + 0.5), wedge: true, role: 'hint', opacity: 0.25 }],
      [note([2.3, -2.8], '1 rad ≈ 57°', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { th0, lam }) => angleDiff(p, th0 - lam) < 10 * DEG, hint: () => [note([0, -2.75], 'λ > 0 turns ccw', 14)] },
    { test: (p, { th0, lam }) => angleDiff(p, th0 + lam * DEG) < 6 * DEG, hint: () => [note([0, -2.75], 'λ is in radians', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.optimal-inputs-sinusoids ═════════════════════════
interface SuI { phi: number; lk: number; c: 1 | 2 }
const SUP = mkPlot(0, 1, -1.4, 1.4, 0, -2.8, 10, 5.6);
const suF = ({ phi, lk, c }: SuI): U => (t) => (c === 1 ? Math.cos(2 * PI * lk * t + phi) : Math.sin(2 * PI * lk * t + phi));
P.push(defineProbe<SuI, number[]>({
  id: 'nonholonomic.optimal-inputs-sinusoids/sketch-component', concept: 'nonholonomic.optimal-inputs-sinusoids', pattern: 'sketch-curve',
  prompt: 'Sketch one input component over one second.', difficulty: 3,
  promptFor: ({ c }) => `Sketch u_${c}(t) over one second.`,
  generate: (r) => ({ phi: r.pick([0, 90, 180, -90]) * DEG, lk: r.pick([1, 2]), c: r.pick([1, 2] as const) }),
  scene: ({ phi, lk, c }) => {
    const C: V2 = [-4.2, 0.2], tip = addP(C, mulP(u2(phi), 1.5));
    return scene2([-6.5, -3.6, 11.4, 3.8],
      ...axes(SUP, 't', `u_${c}`, [-1, 1], [0.5, 1]),
      seg([C[0] - 1.9, C[1]], [C[0] + 1.9, C[1]], 'fixed', 1.2), seg([C[0], C[1] - 1.9], [C[0], C[1] + 1.9], 'fixed', 1.2),
      txt([C[0] + 2.1, C[1] - 0.3], 'u_1', 13, 'fixed'), txt([C[0] + 0.3, C[1] + 2.1], 'u_2', 13, 'fixed'),
      circ(C, 1.5, 'fixed', { dash: true, width: 1 }), arr(C, tip, 'accent', 'u(0)', 3),
      { k: 'arc', c: C, r: 0.7, a0: phi, a1: phi + 1.6, role: 'accent' }, arr(clP(addP(C, mulP(u2(phi + 1.3), 0.7))), clP(addP(C, mulP(u2(phi + 1.6), 0.7))), 'accent', undefined, 2),
      txt([C[0], -2.9], `λ = ${pis(2 * lk)}, ccw`, 15, 'accent'));
  },
  widget: () => skW(SUP),
  truth: (i) => skT(SUP, suF(i)),
  reveal: (i) => [plotF(SUP, suF(i), 'truth', 3, 60)],
  hints: (i) => {
    const f = suF(i), d = f(0.06) - f(0);
    return [
      [ring(SUP.P(0, f(0)), 0.4)],
      [nudge(SUP.P(0, f(0)), SUP.P(0.08, f(0) + (d > 0 ? 0.6 : -0.6)), d > 0 ? 'heads up' : 'heads down')],
      [note([7.6, 3.2], i.lk === 1 ? '1 full wave' : `${i.lk} full waves`, 15)],
      [plotF(SUP, f, 'hint', 3, 12, { dash: true }, 0, 1 / (4 * i.lk))],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, skT(SUP, suF({ ...i, c: i.c === 1 ? 2 : 1 }))) < 0.67, hint: (i) => [note([5, 3.3], `start at u_${i.c}(0)`, 14)] },
    { test: (p, i) => rms(p, skT(SUP, suF({ ...i, lk: 3 - i.lk }))) < 0.67, hint: () => [note([5, 3.3], 'λ = 2π is one wave', 14)] },
  ],
}));

// The optimal input turns but keeps its length.
interface CnI { r0: number; t: number; th0: number }
const CN_S = 0.7;
P.push(defineProbe<CnI, number>({
  id: 'nonholonomic.optimal-inputs-sinusoids/constant-norm', concept: 'nonholonomic.optimal-inputs-sinusoids', pattern: 'set-value',
  prompt: 'How long is the input arrow then?', difficulty: 2,
  generate: (r) => ({ r0: r.pick([1.5, 2, 2.5, 3, 3.5, 4]), t: r.pick([0.37, 0.15, 0.6, 0.83]), th0: r.int(0, 7) * 45 * DEG }),
  scene: ({ r0, t, th0 }) => scene2([-3.6, -3.6, 3.6, 3.6],
    seg([-3.3, 0], [3.3, 0], 'fixed', 1), seg([0, -3.3], [0, 3.3], 'fixed', 1),
    arr([0, 0], clP(mulP(u2(th0), r0 * CN_S)), 'accent', 'u(0)', 3),
    seg([0, 0], clP(mulP(u2(th0 + 2 * PI * t), 3.2)), 'given', 1.5, true), txt(clP(mulP(u2(th0 + 2 * PI * t), 3.0)), `u(${t})?`, 14),
    txt([-2.3, 3.2], 'u̇ = Λu, λ = 2π', 15), txt([2.3, -3.25], `‖u(0)‖ = ${r0}`, 15, 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ r0 }) => r0,
  tolerance: 0.12,
  live: ({ th0, t }, p) => [arr([0, 0], clP(mulP(u2(th0 + 2 * PI * t), Math.max(p, 0.02) * CN_S)), 'pred', undefined, 3)],
  reveal: ({ r0, th0, t }) => [circ([0, 0], r0 * CN_S, 'truth', { dash: true }), arr([0, 0], clP(mulP(u2(th0 + 2 * PI * t), r0 * CN_S)), 'truth', `‖u‖ = ${r0}`, 3)],
  hints: ({ r0, th0 }) => [
    [ring(clP(mulP(u2(th0), r0 * CN_S)), 0.35)],
    [note([-2.3, -3.25], 'u̇ ⊥ u always', 15)],
    [note([-2.3, 2.6], 'e^(Λt): a rotation', 15)],
    [circ([0, 0], r0 * CN_S, 'hint', { dash: true })],
  ],
  misconceptions: [
    { test: (p, { r0, t }) => Math.abs(p - Math.abs(r0 * Math.cos(2 * PI * t))) < 0.12 && Math.abs(p - r0) > 0.15, hint: () => [note([0, -2.6], 'rotation keeps the length', 14)] },
    { test: (p, { r0 }) => p < r0 - 0.5, hint: () => [note([0, -2.6], 'it turns, never shrinks', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.brockett-loop-frequency ═════════════════════════
const LF_R = 1.4;
const lfPath = (lamPi: number, N = 64): V2[] => Array.from({ length: N + 1 }, (_, k) => { const a = (lamPi * PI * k) / N; return clP([LF_R * Math.sin(a), LF_R * (1 - Math.cos(a))]); });
const lfTruth = (lb: number) => 2 * (Math.floor(lb / 2) + 1);
P.push(defineProbe<{ lb: number }, number>({
  id: 'nonholonomic.brockett-loop-frequency/close-loop', concept: 'nonholonomic.brockett-loop-frequency', pattern: 'set-value',
  prompt: 'Which λ brings (q₁, q₂) back home?', difficulty: 3,
  promptFor: ({ lb }) => `Smallest λ above ${pis(lb)} that closes it?`,
  generate: (r) => ({ lb: r.pick([1, 2, 2.5, 3, 4, 4.5]) }),
  scene: ({ lb }) => scene2([-2.8, -1.1, 2.8, 3.7],
    pt([0, 0], 'given', 8, 'home'), arr([0, 0], [0.9, 0], 'accent', 'u(0)', 2.5),
    txt([0, -0.75], 'slider = λ/π', 14, 'fixed'), txt([-1.8, 3.4], 'path of (q_1, q_2)', 13, 'fixed'), txt([1.9, 3.4], `λ > ${pis(lb)}`, 15, 'accent')),
  widget: () => ({ k: 'value', min: 0.5, max: 7, step: 0.5, start: 0.5, display: 'slider' }),
  truth: ({ lb }) => lfTruth(lb),
  tolerance: 0.25,
  live: (_i, p) => { const ps = lfPath(p); return [poly(ps, 'pred', 2.5), pt(last(ps), 'pred', 6)]; },
  reveal: ({ lb }) => [poly(lfPath(lfTruth(lb)), 'truth', 3), truthText([0, 3.0], `λ = ${pis(lfTruth(lb))}`, 18)],
  hints: () => [
    [ring([0, 0], 0.35)],
    [note([0, 1.4], 'end back home', 15)],
    [note([0, 1.4], 'end back home', 15), note([-1.9, 2.6], 'whole turns only', 13)],
    [note([1.9, 2.6], 'one turn: λ = 2π', 13)],
  ],
  misconceptions: [
    { test: (p) => Number.isInteger(p) && p % 2 === 1, hint: () => [note([0, 1.4], 'λ = π is half a turn', 14)] },
    { test: (p, { lb }) => Number.isInteger(p) && p % 2 === 0 && p <= lb, hint: () => [note([0, 1.4], 'go above the bound', 14)] },
  ],
}));

// λ = 2nπ: how many times does (q₁, q₂) circle?
P.push(defineProbe<{ k: number }, number>({
  id: 'nonholonomic.brockett-loop-frequency/circle-count', concept: 'nonholonomic.brockett-loop-frequency', pattern: 'count',
  prompt: 'How many laps before t = 1?', difficulty: 2,
  generate: (r) => ({ k: r.int(1, 5) }),
  scene: ({ k }) => scene2([-3.6, -1.6, 3.6, 3.9],
    poly(circlePts([0, LF_R], LF_R, 48), 'fixed', 1.5, { dash: true }), pt([0, 0], 'given', 8, 'home'), arr([0, 0], [0.9, 0], 'accent', 'u(0)', 2.5),
    txt([0, -0.8], 'u(t) = e^(Λt)u(0)', 16), txt([-2.4, 3.4], `λ = ${pis(2 * k)}`, 24, 'accent'), txt([2.4, 3.4], 't: 0 → 1', 15, 'fixed')),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ k }) => k,
  reveal: ({ k }) => [poly(circlePts([0, LF_R], LF_R, 48), 'truth', 3), truthText([0, LF_R], `${k} ×`, 22)],
  hints: ({ k }) => [
    [box([-2.4, 3.4], 2.0, 0.7)],
    [note([2.4, -1.25], 'one lap = 2π', 15)],
    [note([2.4, 2.6], `between ${k - 1} and ${k + 1}`, 14)],
    [...pathArrow(circlePts([0, LF_R], LF_R + 0.25, 40, -PI / 2, 1.4 * PI), 'hint', 2.5), note([-2.0, 1.4], 'lap 1', 14)],
  ],
  misconceptions: [{ test: (p, { k }) => p === 2 * k, hint: () => [note([0, -1.3], 'a lap is 2π, not π', 14)] }],
}));

// ═════════════════════════ nonholonomic.brockett-optimal-cost ═════════════════════════
const AM_S = 3, AM_C: V2 = [-3.8, -0.2], AM_Q: V2 = [3.8, -0.2];
const amT = (a: number) => cl(Math.round(Math.sqrt(2 * PI * a) * 20) / 20);
P.push(defineProbe<{ a: number }, number>({
  id: 'nonholonomic.brockett-optimal-cost/amplitude', concept: 'nonholonomic.brockett-optimal-cost', pattern: 'set-value',
  prompt: 'What input size ‖u(0)‖ gives this lift?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.5, 1, 2, 3, 4]) }),
  scene: ({ a }) => {
    const h = (Math.sqrt(a / 2) * AM_S) / 2;
    return scene2([-7.4, -3.8, 7.4, 3.9],
      rect(AM_Q[0] - h, AM_Q[1] - h, AM_Q[0] + h, AM_Q[1] + h, 'accent', { fill: true, opacity: 0.3 }), txt([AM_Q[0], AM_Q[1] - h - 0.4], `area ${n(a / 2)}`, 14, 'accent'),
      txt([AM_Q[0], 3.4], `goal lift a = ${n(a)}`, 16, 'accent'), txt([AM_C[0], 3.4], 'one loop, 1 second', 15),
      txt([0, -3.4], 'lift = 2 × area,  radius = ‖u‖/2π', 15, 'fixed'), pt(AM_C, 'fixed', 4));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ a }) => amT(a),
  tolerance: 0.12,
  live: (_i, p) => [circ(AM_C, Math.max(0.02, (p / (2 * PI)) * AM_S), 'pred', { fill: true, opacity: 0.3 })],
  reveal: ({ a }) => [circ(AM_C, Math.sqrt(a / (2 * PI)) * AM_S, 'truth', { width: 3 }), truthText([AM_C[0], 2.6], `‖u‖ = √(2π·${n(a)}) ≈ ${n(amT(a))}`, 15)],
  hints: ({ a }) => [
    [ring(AM_Q, 0.6)],
    [note([0, 2.6], 'match the areas', 15)],
    [note([0, 1.9], `πr² = ${n(a / 2)}`, 15)],
    [note([0, 1.2], `r ≈ ${n(Math.sqrt(a / (2 * PI)), 2)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { a }) => Math.abs(p - 2 * PI * a) < 0.15, hint: () => [note([0, 0.5], 'lift grows like ‖u‖²', 14)] },
    { test: (p, { a }) => Math.abs(p - Math.sqrt(a)) < 0.12, hint: () => [note([0, 0.5], 'radius is ‖u‖/2π', 14)] },
  ],
}));

// k loops instead of one, same lift: cost ratio?
P.push(defineProbe<{ k: number }, number>({
  id: 'nonholonomic.brockett-optimal-cost/loop-cost-ratio', concept: 'nonholonomic.brockett-optimal-cost', pattern: 'place-point',
  prompt: 'Same lift, more laps: what cost ratio?', difficulty: 3,
  generate: (r) => ({ k: r.int(2, 5) }),
  scene: ({ k }) => scene2([-0.8, -2.2, 8.8, 6.6],
    { k: 'numberline', from: 0, to: 8, step: 1, role: 'fixed' }, txt([4, -1.5], 'cost ratio', 15, 'fixed'),
    poly(circlePts([2, 3.4], 1.4), 'accent', 2.5), pt([2, 2.0], 'given', 6), txt([2, 5.4], 'λ = 2π, 1 lap', 15),
    poly(circlePts([6, 2.0 + 1.4 / Math.sqrt(k)], 1.4 / Math.sqrt(k)), 'accent', 2.5), pt([6, 2.0], 'given', 6), txt([6, 5.4], `λ = ${pis(2 * k)}, ${k} laps`, 15),
    txt([4, 6.15], 'same lift a', 15, 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 1, display: 'numberline' }),
  truth: ({ k }) => k,
  reveal: ({ k }) => [truthPoint([k, 0], `${k}×`), truthText([4, 0.9], `${2 * k}πa ÷ 2πa`, 15)],
  hints: ({ k }) => [
    [ring([2, 5.4], 0.6), ring([6, 5.4], 0.6)],
    [note([4, 4.6], 'cost = |λ|·a', 15)],
    [bracket(k - 1, k + 1)],
    [note([2, 1.2], 'one loop: 2πa', 14)],
  ],
  misconceptions: [
    { test: (p) => p === 1, hint: () => [note([4, 1.4], 'faster spin costs more', 14)] },
    { test: (p, { k }) => p === k * k, hint: () => [note([4, 1.4], 'cost is linear in λ', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.brockett-m-input ═════════════════════════
// q ∈ Rᵐ plus a skew matrix Y: how many states in all?
const MI_C = 0.8;
const miCell = (r: number, c: number): [number, number, number, number] => [-1.6 + c * MI_C, -0.4 - (r + 1) * MI_C, -1.6 + (c + 1) * MI_C, -0.4 - r * MI_C];
P.push(defineProbe<{ m: number }, number>({
  id: 'nonholonomic.brockett-m-input/state-count', concept: 'nonholonomic.brockett-m-input', pattern: 'count',
  prompt: 'How many states does this system have?', difficulty: 2,
  generate: (r) => ({ m: r.int(2, 5) }),
  scene: ({ m }) => scene2([-4.6, -4.9, 3.6, 1.3],
    ...rngList(0, m - 1).map((r) => rect(-3.4, -0.4 - (r + 1) * MI_C, -3.4 + MI_C, -0.4 - r * MI_C, 'accent', { width: 1.5 })), txt([-3.0, 0.0], 'q', 18, 'accent'),
    ...rngList(0, m - 1).flatMap((r) => rngList(0, m - 1).map((c) => { const b = miCell(r, c); return rect(b[0], b[1], b[2], b[3], 'given', { width: 1.2 }); })),
    txt([-1.6 + (m * MI_C) / 2, 0.0], 'Y = −Yᵀ', 18), txt([-0.2, 0.85], `m = ${m}`, 18, 'accent')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m }) => m + (m * (m - 1)) / 2,
  reveal: ({ m }) => [
    ...rngList(0, m - 1).flatMap((r) => rngList(r + 1, m - 1).map((c) => { const b = miCell(r, c); return rect(b[0] + 0.08, b[1] + 0.08, b[2] - 0.08, b[3] - 0.08, 'truth', { fill: true, opacity: 0.4 }); })),
    truthText([2.4, -2.2], `${m} + ${(m * (m - 1)) / 2}`, 20)],
  hints: ({ m }) => [
    [box([-1.6 + (m * MI_C) / 2, -0.4 - (m * MI_C) / 2], m * MI_C + 0.25, m * MI_C + 0.25)],
    rngList(0, m - 1).map((r) => { const b = miCell(r, r); return note([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2], '0', 14); }),
    [...rngList(1, m - 1).flatMap((r) => rngList(0, r - 1).map((c) => { const b = miCell(r, c); return rect(b[0] + 0.08, b[1] + 0.08, b[2] - 0.08, b[3] - 0.08, 'hint', { fill: true, opacity: 0.3 }); })), note([2.3, -3.6], 'lower = −upper', 14)],
    [note([2.3, -1.2], `row 1: ${m - 1} new`, 14)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === m + m * m, hint: () => [note([0.2, -4.6], 'diagonal is zero, lower mirrors', 14)] },
    { test: (p, { m }) => p === m + m * (m - 1), hint: () => [note([0.2, -4.6], 'Y_ji = −Y_ij: count once', 14)] },
    { test: (p, { m }) => p === (m * (m - 1)) / 2, hint: () => [note([0.2, -4.6], 'count the q_i too', 14)] },
  ],
}));

// Loop q_i and q_j with the rest fixed: which Y entry changes?
interface WeI { m: number; i: number; j: number }
P.push(defineProbe<WeI, V2>({
  id: 'nonholonomic.brockett-m-input/which-entry', concept: 'nonholonomic.brockett-m-input', pattern: 'place-point',
  prompt: 'Which entry of Y changes?', difficulty: 2,
  generate: (r) => { const m = r.pick([3, 4]), [i, j] = sortN(r.shuffle(rngList(1, m)).slice(0, 2)); return { m, i: i!, j: j! }; },
  scene: ({ m, i, j }) => {
    const L: V2 = [-3.3, -(m + 1) / 2];
    return scene2([-5.6, -m - 1.3, m + 1.0, 1.3],
      ...rngList(1, m).flatMap((r) => rngList(1, m).map((c) => rect(c - 0.5, -r - 0.5, c + 0.5, -r + 0.5, 'given', { width: 1.2 }))),
      ...rngList(1, m).flatMap((k): El2[] => [txt([k, 0.0], String(k), 13, 'fixed'), txt([0.05, -k], String(k), 13, 'fixed')]),
      txt([(m + 1) / 2, 0.75], 'Y', 20),
      seg([L[0] - 1.6, L[1]], [L[0] + 1.6, L[1]], 'fixed', 1.2), seg([L[0], L[1] - 1.6], [L[0], L[1] + 1.6], 'fixed', 1.2),
      txt([L[0] + 1.85, L[1] - 0.3], `q_${i}`, 14, 'fixed'), txt([L[0] + 0.35, L[1] + 1.8], `q_${j}`, 14, 'fixed'),
      ...pathArrow(circlePts([L[0] + 0.6, L[1] + 0.6], 0.55, 24, -PI / 2, 1.4 * PI), 'accent', 2.5),
      txt([L[0], L[1] - 2.0], 'other q fixed', 13));
  },
  widget: () => ({ k: 'point', start: [1, -1], snap: 1 }),
  truth: ({ i, j }) => [j, -i],
  judge: (p, { i, j }) => { const c = Math.round(p[0]), r = Math.round(-p[1]); const ok = (r === i && c === j) || (r === j && c === i); return { ok, err: ok ? 0 : 1 }; },
  live: ({ m }, p) => { const c = Math.round(p[0]), r = Math.round(-p[1]); return c >= 1 && c <= m && r >= 1 && r <= m ? [rect(c - 0.45, -r - 0.45, c + 0.45, -r + 0.45, 'pred', { fill: true, opacity: 0.3 })] : []; },
  reveal: ({ i, j }) => [rect(j - 0.45, -i - 0.45, j + 0.45, -i + 0.45, 'truth', { fill: true, opacity: 0.4 }), rect(i - 0.45, -j - 0.45, i + 0.45, -j + 0.45, 'truth', { fill: true, opacity: 0.2 }),
    truthText([j, -i], `Y_${i}${j}`, 13), truthText([i, -j], `Y_${j}${i}`, 13)],
  hints: ({ m, i, j }) => [
    [ring([-3.3 + 0.6, -(m + 1) / 2 + 0.6], 0.9)],
    [note([-3.3, 0.7], `indices ${i} and ${j}`, 15)],
    [rect(0.5, -i - 0.5, m + 0.5, -i + 0.5, 'hint', { width: 2.5 })],
    [note([-3.3, 0.1], `Ẏ_${i}${j} = q_{${i}}u_${j} − q_{${j}}u_${i}`, 13)],
  ],
  misconceptions: [
    { test: (p) => Math.round(p[0]) === Math.round(-p[1]), hint: () => [note([-3.3, -0.6], 'diagonal entries stay 0', 14)] },
    { test: (p, { i, j }) => { const c = Math.round(p[0]), r = Math.round(-p[1]); return (c === i || c === j || r === i || r === j) && !((r === i && c === j) || (r === j && c === i)) && r !== c; }, hint: () => [note([-3.3, -0.6], 'both indices must match', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.brockett-m-input-optimal ═════════════════════════
function waveCard(k: number, label: string): Scene2 {
  const p = mkPlot(0, 1, -1.2, 1.2, 0, -1, 3, 2);
  return scene2([-0.3, -1.4, 3.3, 1.9], seg([0, 0], [3, 0], 'fixed', 1), plotF(p, (t) => Math.cos(2 * PI * k * t), 'accent', 2.2, Math.max(12, 16 * k)), txt([1.5, 1.45], label, 18));
}
P.push(defineProbe<{ m: number }, number[]>({
  id: 'nonholonomic.brockett-m-input-optimal/frequencies', concept: 'nonholonomic.brockett-m-input-optimal', pattern: 'pick-picture',
  prompt: 'Pick every frequency the optimal input uses.', difficulty: 3,
  generate: (r) => ({ m: r.int(2, 8) }),
  scene: ({ m }) => {
    const c = 0.42;
    return scene2([-3.8, -2.6, 3.8, 2.6],
      ...rngList(0, m - 1).flatMap((r) => rngList(0, m - 1).map((k) => rect(-3.4 + k * c, 1.9 - (r + 1) * c, -3.4 + (k + 1) * c, 1.9 - r * c, 'given', { width: 1 }))),
      txt([-3.4 + (m * c) / 2, 2.3], 'Y(1)', 15),
      txt([1.9, 1.2], `m = ${m}`, 24, 'accent'), txt([1.9, 0.2], `rank Y(1) = ${2 * Math.floor(m / 2)}`, 16), txt([1.9, -0.7], 'start at rest', 14, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: [1, 2, 3, 4].map((k) => waveCard(k, pis(2 * k))) }),
  truth: ({ m }) => rngList(0, Math.floor(m / 2) - 1),
  reveal: ({ m }) => [truthText([1.9, -1.6], rngList(1, Math.floor(m / 2)).map((k) => pis(2 * k)).join(', '), 18)],
  hints: ({ m }) => {
    const c = 0.42;
    return [
      [box([1.9, 0.2], 3.4, 0.6)],
      [note([1.9, -1.6], 'one per 2×2 block', 15)],
      rngList(0, Math.floor(m / 2) - 1).map((k) => rect(-3.4 + 2 * k * c, 1.9 - (2 * k + 2) * c, -3.4 + (2 * k + 2) * c, 1.9 - 2 * k * c, 'hint', { width: 2.5 })),
      [note([1.9, -2.2], 'slowest: 2π', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p.some((j) => j >= Math.floor(m / 2)), hint: () => [note([0, -2.3], 'only m/2 blocks, rounded down', 14)] },
    { test: (p) => !p.includes(0), hint: () => [note([0, -2.3], 'start at the slowest, 2π', 14)] },
  ],
}));

// m inputs, non-singular target: how many distinct frequencies?
P.push(defineProbe<{ m: number }, number>({
  id: 'nonholonomic.brockett-m-input-optimal/frequency-count', concept: 'nonholonomic.brockett-m-input-optimal', pattern: 'count',
  prompt: 'How many different frequencies are needed?', difficulty: 2,
  generate: (r) => ({ m: r.int(2, 9) }),
  scene: ({ m }) => {
    const xs = rngList(0, m - 1).map((k) => k - (m - 1) / 2);
    return scene2([-5, -2.2, 5, 2.4],
      ...xs.flatMap((x, k): El2[] => [pt([x, 0], 'accent', 9), txt([x, -0.55], `u_${k + 1}`, 14, 'accent')]),
      txt([0, 1.9], `m = ${m} inputs`, 20), txt([0, -1.6], 'Y(1) of highest rank', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ m }) => Math.floor(m / 2),
  reveal: ({ m }) => { const xs = rngList(0, m - 1).map((k) => k - (m - 1) / 2); return [...rngList(0, Math.floor(m / 2) - 1).map((k): El2 => ({ k: 'param', f: (s: number) => [xs[2 * k]! + s, 0.15 + 0.6 * Math.sin(PI * s)], from: 0, to: 1, role: 'truth', width: 2.5 })), truthText([0, 1.2], `${Math.floor(m / 2)} pairs`, 16)]; },
  hints: ({ m }) => {
    const xs = rngList(0, m - 1).map((k) => k - (m - 1) / 2);
    const arcs = (K: number) => rngList(0, K - 1).map((k): El2 => ({ k: 'param', f: (s: number) => [xs[2 * k]! + s, 0.15 + 0.6 * Math.sin(PI * s)], from: 0, to: 1, role: 'hint', width: 2.5 }));
    return [
      [box([0, -0.2], m + 0.2, 1.3)],
      [note([0, 1.2], 'one per pair', 15)],
      [...arcs(1), note([xs[0]! + 0.5, 1.0], '2π', 14)],
      [...arcs(Math.floor(m / 2)), ...(m % 2 ? [mark([last(xs), 0], 'left over')] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => m % 2 === 1 && p === Math.ceil(m / 2), hint: () => [note([0, 1.2], 'one input is left out', 14)] },
    { test: (p, { m }) => p === m, hint: () => [note([0, 1.2], 'two inputs per frequency', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.algorithm-first-order ═════════════════════════
// Step 1 put (q₁, q₂) at the goal; q₁₂ is still off. Which step-2 path fixes it?
type S2K = 'ccw' | 'cw' | 'open' | 'back';
const S2_G: V2 = [0, -0.65];
function s2Path(k: S2K, up: boolean): V2[] {
  const c = addP(S2_G, [0, 0.75]);
  const ccw = circlePts(c, 0.75, 32, -PI / 2, 1.5 * PI);
  if (k === 'ccw' || k === 'cw') return (k === 'ccw') === up ? ccw : [...ccw].reverse();
  if (k === 'open') { const a = circlePts(c, 0.75, 24, -PI / 2, PI); return up ? a : circlePts(c, 0.75, 24, -PI / 2, -2 * PI).map((p) => p); }
  return [S2_G, addP(S2_G, [1.0, 1.0])];
}
function s2Card(k: S2K, up: boolean): Scene2 {
  const els: El2[] = k === 'back'
    ? [arr(addP(S2_G, [0.08, -0.08]), addP(S2_G, [1.08, 0.92]), 'accent', undefined, 2.2), arr(addP(S2_G, [0.92, 1.08]), addP(S2_G, [-0.08, 0.08]), 'accent', undefined, 2.2)]
    : pathArrow(s2Path(k, up), 'accent', 2.4, true);
  return scene2([-1.6, -1.25, 1.6, 1.35], seg([-1.4, S2_G[1]], [1.4, S2_G[1]], 'fixed', 0.8), ...els, pt(S2_G, 'given', 7, 'goal'));
}
P.push(defineProbe<{ s: V2; g: V2; d: number; order: S2K[] }, number>({
  id: 'nonholonomic.algorithm-first-order/step2-loop', concept: 'nonholonomic.algorithm-first-order', pattern: 'pick-picture',
  prompt: 'Which step-2 path fixes q₁₂ and keeps q₁, q₂?', difficulty: 3,
  generate: (r) => {
    const s: V2 = [r.int(-3, -1), r.int(-2, 2)], g: V2 = [r.int(1, 3), r.int(-2, 2)];
    return { s, g, d: r.sign() * r.pick([0.5, 1, 1.5]), order: r.shuffle(['ccw', 'cw', 'open', 'back'] as S2K[]) };
  },
  scene: ({ s, g, d }) => scene2([-4.2, -3.6, 6.8, 3.9],
    ...qPanel([0, 0], 3, 1),
    ...arrMid(s, g, 'fixed', 'step 1', 2), pt(s, 'given', 6, 'start'), pt(g, 'accent', 9, 'goal'),
    txt([5.2, 2.6], 'q̇_12 = q_{1}u_2 − q_{2}u_1', 14), txt([5.2, 1.6], `q_12 needs ${d > 0 ? '+' : '−'}${Math.abs(d)}`, 17, 'accent'), txt([5.2, 0.8], 'q_1, q_2 done', 14)),
  widget: ({ d, order }) => ({ k: 'choice', options: order.map((k) => s2Card(k, d > 0)) }),
  truth: ({ order }) => order.indexOf('ccw'),
  reveal: ({ g, d }) => [...pathArrow(circlePts(addP(g, [0, 0.6]), 0.6, 32, -PI / 2, d > 0 ? 1.5 * PI : -2.5 * PI), 'truth', 3, true), truthText([5.2, -0.4], d > 0 ? 'closed, ccw' : 'closed, cw', 16)],
  hints: ({ g, d }) => [
    [ring(g, 0.45)],
    [note([5.2, -0.4], 'end at goal', 14)],
    [note([5.2, -1.2], d > 0 ? 'ccw raises q_12' : 'cw lowers q_12', 14)],
    [note([5.2, -2.0], `area = ${n(Math.abs(d) / 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'cw', hint: ({ d }) => [note([5.2, -2.8], d > 0 ? 'that loop lowers q_12' : 'that loop raises q_12', 14)] },
    { test: (p, { order }) => order[p] === 'open', hint: () => [note([5.2, -2.8], 'q_1, q_2 must come back', 14)] },
    { test: (p, { order }) => order[p] === 'back', hint: () => [note([5.2, -2.8], 'no area, no change', 14)] },
  ],
}));

// Swap the steps: loops first, straight drive last. How far off does q₁₂ end?
interface SwI { a: V2; b: V2 }
const swT = ({ a, b }: SwI) => a[0] * b[1] - a[1] * b[0];
P.push(defineProbe<SwI, number>({
  id: 'nonholonomic.algorithm-first-order/swapped-order', concept: 'nonholonomic.algorithm-first-order', pattern: 'place-point',
  prompt: 'Swapped order: how far off is q₁₂?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const a: V2 = [r.int(-3, 3), r.int(-3, 3)], b: V2 = [r.int(-3, 3), r.int(-3, 3)];
      if (dst(a, b) < 1.5 || Math.abs(swT({ a, b })) > 8) continue;
      if (swT({ a, b }) === 0 && r() < 0.7) continue;
      return { a, b };
    }
    return { a: [1, -1], b: [2, 2] };
  },
  scene: ({ a, b }) => scene2([-10, -2.2, 10, 9.4],
    { k: 'numberline', from: -9, to: 9, step: 1, role: 'fixed' }, txt([-7.2, 0.9], 'error in q_12', 15, 'accent'),
    ...qPanel(LL_C, 3, LL_S),
    ...arrMid(llW(a), llW(b), 'accent', 'step 1 last'), pt(llW(a), 'given', 7, 'now'), pt(llW(b), 'given', 7, 'goal'),
    txt([7.3, 7.6], 'q_12 already right', 14), txt([7.3, 6.9], 'then drive straight', 14)),
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, start: 9, display: 'numberline' }),
  truth: swT,
  reveal: (i) => [poly([LL_C, llW(i.a), llW(i.b)], 'truth', 1, { closed: true, fill: true, opacity: 0.3 }), truthPoint([swT(i), 0], n(swT(i)))],
  hints: (i) => [
    [ring(mulP(addP(llW(i.a), llW(i.b)), 0.5), 0.6)],
    [note([7.3, 5.9], 'q̇_12 = q_{1}u_2 − q_{2}u_1', 13)],
    [poly([LL_C, llW(i.a), llW(i.b)], 'hint', 1.5, { closed: true, fill: true, opacity: 0.3 })],
    [note([7.3, 5.1], `triangle area ${n(Math.abs(swT(i)) / 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => swT(i) !== 0 && p === -swT(i), hint: () => [note([0, -1.5], 'mind the sign: q_{1}u_2 first', 14)] },
    { test: (p, i) => swT(i) !== 0 && Math.abs(p) * 2 === Math.abs(swT(i)), hint: () => [note([0, -1.5], 'twice the triangle area', 14)] },
    { test: (p, i) => swT(i) !== 0 && p === 0, hint: () => [note([0, -1.5], 'a straight drive moves q_12', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.second-order-model ═════════════════════════
// All eight nested brackets [g_a, [g_b, g_c]] with two inputs: how many distinct directions?
const SB = [[1, 1, 2], [1, 2, 1], [2, 1, 2], [2, 2, 1], [1, 1, 1], [1, 2, 2], [2, 1, 1], [2, 2, 2]] as const;
const sbStr = ([a, b, c]: readonly number[]) => `[g_${a},[g_${b},g_${c}]]`;
const sbPos = (k: number): V2 => [-3.3 + (k % 4) * 2.2, 1.0 - Math.floor(k / 4) * 1.4];
P.push(defineProbe<{ order: number[] }, number>({
  id: 'nonholonomic.second-order-model/distinct-brackets', concept: 'nonholonomic.second-order-model', pattern: 'count',
  prompt: 'How many new directions do these give?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle(rngList(0, 7)) }),
  scene: ({ order }) => scene2([-4.6, -2.3, 4.6, 2.3],
    ...order.map((s, k) => txt(sbPos(k), sbStr(SB[s]!), 17)),
    txt([0, -1.9], 'ignore signs, zeros', 14, 'fixed'), txt([0, 1.95], 'two inputs, level 3', 14, 'fixed')),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: () => 2,
  reveal: ({ order }) => order.flatMap((s, k) => (s < 4 ? [truthText(addP(sbPos(k), [0, -0.5]), s % 2 === 0 ? (s === 0 ? 'A' : 'B') : (s === 1 ? '−A' : '−B'), 14)] : [truthText(addP(sbPos(k), [0, -0.5]), '0', 14)])),
  hints: ({ order }) => [
    [box([0, 0.3], 8.9, 2.6)],
    [note([0, -1.45], '[g, g] = 0', 15)],
    order.flatMap((s, k) => (s >= 4 ? [note(addP(sbPos(k), [0, -0.5]), '✗', 16)] : [])),
    order.flatMap((s, k) => (s === 1 || s === 3 ? [note(addP(sbPos(k), [0, -0.5]), '= −', 14)] : [])),
  ],
  misconceptions: [
    { test: (p) => p === 4, hint: () => [note([0, 2.25], 'swapping only flips the sign', 14)] },
    { test: (p) => p >= 6, hint: () => [note([0, 2.25], '[g_i, g_i] = 0', 14)] },
  ],
}));

// Loop (q₁, q₂) at equal frequencies: does q₁₂₁ end up raised, lowered, or back?
const DR_F: { n1: string; n2: string; u1: U; u2: U }[] = [
  { n1: 'sin 2πt', n2: 'cos 2πt', u1: (t) => Math.sin(2 * PI * t), u2: (t) => Math.cos(2 * PI * t) },
  { n1: 'sin 2πt', n2: '−cos 2πt', u1: (t) => Math.sin(2 * PI * t), u2: (t) => -Math.cos(2 * PI * t) },
  { n1: 'cos 2πt', n2: '−sin 2πt', u1: (t) => Math.cos(2 * PI * t), u2: (t) => -Math.sin(2 * PI * t) },
  { n1: 'cos 2πt', n2: 'sin 2πt', u1: (t) => Math.cos(2 * PI * t), u2: (t) => Math.sin(2 * PI * t) },
  { n1: '−sin 2πt', n2: 'cos 2πt', u1: (t) => -Math.sin(2 * PI * t), u2: (t) => Math.cos(2 * PI * t) },
  { n1: '−sin 2πt', n2: '−cos 2πt', u1: (t) => -Math.sin(2 * PI * t), u2: (t) => -Math.cos(2 * PI * t) },
];
const DR_SIM = DR_F.map((f) => sim5(f.u1, f.u2, [0, 0, 0, 0, 0], 400, 40));
type DrK = 'up' | 'down' | 'back';
const drCls = (f: number): DrK => { const d = DR_SIM[f]!.end[3]!; return d > 1e-3 ? 'up' : d < -1e-3 ? 'down' : 'back'; };
const DRA = mkPlot(0, 1, -1.3, 1.3, 0, 2.3, 8, 2.4), DRB = mkPlot(0, 1, -1.3, 1.3, 0, -1.4, 8, 2.4);
const drQ12 = (f: number) => { const tr = DR_SIM[f]!.traj, M = Math.max(...tr.map((q) => Math.abs(q[2]!))) || 1; return tr.map((q, k): V2 => DRB.P(k / (tr.length - 1), q[2]! / M)); };
function drCard(k: DrK): Scene2 {
  const p = mkPlot(0, 1, -1.2, 1.2, 0, -1.1, 3, 2.2);
  const f: U = k === 'up' ? (t) => t - 0.2 * Math.sin(2 * PI * t) : k === 'down' ? (t) => -t + 0.2 * Math.sin(2 * PI * t) : (t) => 0.7 * Math.sin(2 * PI * t);
  return scene2([-0.6, -1.5, 3.6, 1.7], ...axes(p, 't', 'q_121'), plotF(p, f, 'accent', 2.4, 24));
}
P.push(defineProbe<{ f: number; order: DrK[] }, number>({
  id: 'nonholonomic.second-order-model/q121-drift', concept: 'nonholonomic.second-order-model', pattern: 'pick-picture',
  prompt: 'Over this loop, what does q₁₂₁ do?', difficulty: 4,
  generate: (r) => ({ f: r.int(0, DR_F.length - 1), order: r.shuffle(['up', 'down', 'back'] as DrK[]) }),
  scene: ({ f }) => scene2([-1.6, -2.4, 12.8, 5.5],
    ...axes(DRA, 't', 'u_1', [-1, 1], [1]), plotF(DRA, DR_F[f]!.u1, 'accent', 2.5),
    ...axes(DRB, 't', 'q_12', [], [1]), poly(drQ12(f), 'given', 2.5), txt([7.4, DRB.Y(1.2)], 'scaled', 12, 'fixed'),
    txt([10.8, 4.2], `u_1 = ${DR_F[f]!.n1}`, 14), txt([10.8, 3.5], `u_2 = ${DR_F[f]!.n2}`, 14),
    txt([10.8, 1.6], 'q̇_12 = q_{1}u_2', 14), txt([10.8, 0.9], 'q̇_121 = q_{12}u_1', 16, 'accent')),
  widget: ({ order }) => ({ k: 'choice', options: order.map(drCard) }),
  truth: ({ f, order }) => order.indexOf(drCls(f)),
  reveal: ({ f }) => [truthText([10.8, -0.4], drCls(f) === 'up' ? 'net rise' : drCls(f) === 'down' ? 'net drop' : 'back to 0', 16)],
  hints: ({ f }) => {
    const tr = DR_SIM[f]!.traj, M = Math.max(...tr.map((q) => Math.abs(q[2]!))) || 1;
    return [
      [box([10.8, 0.9], 3.4, 0.6)],
      [note([10.8, -0.4], 'sign of q_12·u_1', 14)],
      [note([10.8, -1.1], 'area under product', 14)],
      [poly(tr.map((q, k): V2 => DRB.P(k / (tr.length - 1), (q[2]! / M) * DR_F[f]!.u1(k / (tr.length - 1)))), 'hint', 2.5, { dash: true })],
    ];
  },
  misconceptions: [
    { test: (p, { f, order }) => drCls(f) !== 'back' && order[p] === 'back', hint: () => [note([5, 5.2], 'the product has a net area', 14)] },
    { test: (p, { f, order }) => drCls(f) === 'back' && order[p] !== 'back', hint: () => [note([5, 5.2], 'positive and negative parts cancel', 14)] },
    { test: (p, { f, order }) => (drCls(f) === 'up' && order[p] === 'down') || (drCls(f) === 'down' && order[p] === 'up'), hint: () => [note([5, 5.2], 'check the sign of q_12·u_1', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.jacobi-dependent-states ═════════════════════════
// Every q_ijk (i < j, any k) laid out; Jacobi ties some. How many can be steered independently?
const pairsOf = (m: number) => rngList(1, m).flatMap((i) => rngList(i + 1, m).map((j) => [i, j] as const));
const C3 = (m: number) => (m * (m - 1) * (m - 2)) / 6;
P.push(defineProbe<{ m: number }, number>({
  id: 'nonholonomic.jacobi-dependent-states/max-count', concept: 'nonholonomic.jacobi-dependent-states', pattern: 'count',
  prompt: 'At most how many of these are independent?', difficulty: 3,
  generate: (r) => ({ m: r.pick([2, 3, 3, 4]) }),
  scene: ({ m }) => {
    const ps = pairsOf(m);
    return scene2([-2.4, -5.0, 4.6, 1.3],
      ...ps.flatMap(([i, j], r) => rngList(1, m).map((k) => txt([0.95 * k - 0.4, -0.75 * r - 0.3], `q_${i}${j}${k}`, 14))),
      ...rngList(1, m).map((k) => txt([0.95 * k - 0.4, 0.45], `k = ${k}`, 12, 'fixed')),
      txt([3.4, -4.3], `m = ${m}`, 20, 'accent'), txt([-0.9, -4.3], 'q̇_{ijk} = q_{ij}u_k', 14));
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m }) => ((m + 1) * m * (m - 1)) / 3,
  reveal: ({ m }) => [truthText([1.6, -3.7], `${(m * m * (m - 1)) / 2} − ${C3(m)} = ${((m + 1) * m * (m - 1)) / 3}`, 18)],
  hints: ({ m }) => {
    const rows = pairsOf(m).length;
    return [
      [rect(-0.1, -0.75 * rows + 0.1, 0.95 * m + 0.1, 0.1, 'hint', { width: 2.5 })],
      [note([3.4, -2.9], 'Jacobi ties some', 14)],
      [note([3.4, -3.5], `at most ${(m * m * (m - 1)) / 2}`, 14)],
      [note([3.4, -1.75], `triples: ${C3(m)}`, 14), note([3.4, -2.3], 'one tie each', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => m > 2 && p === (m * m * (m - 1)) / 2, hint: () => [note([1.2, 1.0], 'Jacobi removes one per triple', 14)] },
    { test: (p, { m }) => p === m * m * m, hint: () => [note([1.2, 1.0], 'only pairs with i < j', 14)] },
  ],
}));

// The Jacobi relation q₂₃₁ − q₁₃₂ = q₁q₂₃ − q₂q₁₃: predict q₂₃₁.
interface JvI { q1: number; q2: number; q13: number; q23: number; q132: number }
const jvT = (i: JvI) => i.q132 + i.q1 * i.q23 - i.q2 * i.q13;
P.push(defineProbe<JvI, number>({
  id: 'nonholonomic.jacobi-dependent-states/jacobi-value', concept: 'nonholonomic.jacobi-dependent-states', pattern: 'place-point',
  prompt: 'Where is q₂₃₁ forced to be?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const i = { q1: r.int(-3, 3), q2: r.int(-3, 3), q13: r.int(-2, 3), q23: r.int(-3, 2), q132: r.int(-4, 4) };
      const t = jvT(i);
      if (t !== 0 && Math.abs(t) <= 10 && i.q1 * i.q23 !== 0 && i.q2 * i.q13 !== 0) return i;
    }
    return { q1: 2, q2: 1, q13: 1, q23: 2, q132: -1 };
  },
  scene: (i) => scene2([-11, -2.2, 11, 4.4],
    { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
    txt([0, 3.6], 'q_231 − q_132 = q_{1}q_23 − q_{2}q_13', 22, 'accent'),
    ...([['q_1', i.q1], ['q_2', i.q2], ['q_13', i.q13], ['q_23', i.q23], ['q_132', i.q132]] as const).map(([s, v], k) => txt([-8 + k * 4, 2.0], `${s} = ${n(v)}`, 17)),
    txt([0, 1.0], 'q_231 = ?', 16, 'fixed')),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: jvT,
  reveal: (i) => [truthPoint([jvT(i), 0], n(jvT(i))), truthText([jvT(i), -1.5], `${n(i.q132)} + ${n(i.q1 * i.q23)} − ${n(i.q2 * i.q13)}`.replace(/\+ −/g, '− ').replace(/− −/g, '+ '), 14)],
  hints: (i) => {
    const t = jvT(i);
    return [
      [box([0, 3.6], 11, 0.9)],
      [note([0, -1.3], 'q_231 = q_132 + (…)', 15)],
      [t > 0 ? bracket(0, 10) : bracket(-10, 0)],
      [note([-6, 1.0], `q_{1}q_23 = ${n(i.q1 * i.q23)}`, 14), note([6, 1.0], `q_{2}q_13 = ${n(i.q2 * i.q13)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === i.q132 - (i.q1 * i.q23 - i.q2 * i.q13) && p !== jvT(i), hint: () => [note([0, -1.95], 'move q_132 across: it adds', 14)] },
    { test: (p, i) => p === i.q1 * i.q23 - i.q2 * i.q13 && p !== jvT(i), hint: () => [note([0, -1.95], 'add q_132 back in', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.frequency-mixing ═════════════════════════
const FMA = mkPlot(0, 1, -1.3, 1.3, 0, 2.2, 7, 2.2), FMB = mkPlot(0, 1, -1.3, 1.3, 0, -1.3, 7, 2.2);
const fmScene = (k1: number, k2: number, extra: El2[] = []) => scene2([-1.6, -2.1, 11.8, 5.1],
  ...axes(FMA, 't', 'q_1', [-1, 1], [1]), plotF(FMA, (t) => Math.cos(2 * PI * k1 * t), 'accent', 2.4, 16 * k1),
  ...axes(FMB, 't', 'u_2', [-1, 1], [1]), plotF(FMB, (t) => Math.cos(2 * PI * k2 * t), 'accent', 2.4, 16 * k2),
  txt([9.9, 3.3], `q_1 = cos ${pis(2 * k1)}t`, 15), txt([9.9, -0.2], `u_2 = cos ${pis(2 * k2)}t`, 15), txt([9.9, 1.55], 'q̇_12 = q_{1}u_2', 17), ...extra);
// Which frequencies appear in the product q₁u₂?
P.push(defineProbe<{ k1: number; k2: number; vals: number[] }, number[]>({
  id: 'nonholonomic.frequency-mixing/product-frequencies', concept: 'nonholonomic.frequency-mixing', pattern: 'pick-picture',
  prompt: 'Pick every frequency inside q̇₁₂.', difficulty: 3,
  generate: (r) => {
    const k1 = r.int(1, 3), k2 = r.int(1, 3), tr = [Math.abs(k1 - k2), k1 + k2];
    const pool = r.shuffle(rngList(0, 6).filter((v) => !tr.includes(v))), pref = [k1, k2].filter((v) => !tr.includes(v));
    const extra = [...new Set([...pref, ...pool])].slice(0, 2);
    return { k1, k2, vals: sortN([...tr, ...extra]) };
  },
  scene: ({ k1, k2 }) => fmScene(k1, k2),
  widget: ({ vals }) => ({ k: 'pick', options: vals.map((v) => waveCard(v, v === 0 ? '0 (drift)' : pis(2 * v))) }),
  truth: ({ k1, k2, vals }) => vals.map((v, j) => (v === Math.abs(k1 - k2) || v === k1 + k2 ? j : -1)).filter((j) => j >= 0),
  reveal: ({ k1, k2 }) => [truthText([9.9, 0.7], `${pis(2 * Math.abs(k1 - k2))} and ${pis(2 * (k1 + k2))}`, 16)],
  hints: () => [
    [box([9.9, 1.55], 3.2, 0.65)],
    [note([9.9, 4.4], 'sum and difference', 14)],
    [note([9.9, 0.7], 'two frequencies', 14)],
    [note([5, -1.85], 'cos a·cos b = ½cos(a−b) + ½cos(a+b)', 14)],
  ],
  misconceptions: [
    { test: (p, { k1, k2, vals }) => p.some((j) => (vals[j] === k1 || vals[j] === k2) && vals[j] !== Math.abs(k1 - k2) && vals[j] !== k1 + k2), hint: () => [note([5, 4.75], 'the product makes new frequencies', 14)] },
    { test: (p) => p.length === 1, hint: () => [note([5, 4.75], 'both sum and difference appear', 14)] },
  ],
}));

// Does q₁₂ drift or come back?
type FdK = 'up' | 'down' | 'back';
const fdQ = (a: number, b: number): U => (t) => (a === b ? t / 2 + Math.sin(2 * a * t) / (4 * a) : Math.sin((a - b) * t) / (2 * (a - b)) + Math.sin((a + b) * t) / (2 * (a + b)));
function fdCard(kind: FdK, k1: number, k2: number): Scene2 {
  const p = mkPlot(0, 1, -0.6, 0.6, 0, -1.1, 3, 2.2), a = 2 * PI * k1, b = 2 * PI * (k1 === k2 ? k1 + 1 : k2);
  const f: U = kind === 'up' ? fdQ(a, a) : kind === 'down' ? (t) => -fdQ(a, a)(t) : (t) => 3 * fdQ(a, b)(t);
  return scene2([-0.6, -1.5, 3.6, 1.7], ...axes(p, 't', 'q_12'), plotF(p, f, 'accent', 2.4, 40));
}
P.push(defineProbe<{ k1: number; k2: number; order: FdK[] }, number>({
  id: 'nonholonomic.frequency-mixing/drift-plot', concept: 'nonholonomic.frequency-mixing', pattern: 'pick-picture',
  prompt: 'Which plot shows q₁₂ over one second?', difficulty: 3,
  generate: (r) => { const k1 = r.int(1, 3), k2 = r() < 0.5 ? k1 : r.pick(rngList(1, 3).filter((v) => v !== k1)); return { k1, k2, order: r.shuffle(['up', 'down', 'back'] as FdK[]) }; },
  scene: ({ k1, k2 }) => fmScene(k1, k2),
  widget: ({ k1, k2, order }) => ({ k: 'choice', options: order.map((o) => fdCard(o, k1, k2)) }),
  truth: ({ k1, k2, order }) => order.indexOf(k1 === k2 ? 'up' : 'back'),
  reveal: ({ k1, k2 }) => [truthText([9.9, 0.7], k1 === k2 ? 'drifts up' : 'returns to 0', 16)],
  hints: ({ k1, k2 }) => [
    [box([9.9, 1.55], 3.2, 0.65)],
    [note([9.9, 4.4], 'product average?', 14)],
    [note([9.9, 0.7], 'drift needs freq 0', 14)],
    [plotF(FMB, (t) => Math.cos(2 * PI * k1 * t) * Math.cos(2 * PI * k2 * t), 'hint', 2.5, 48, { dash: true })],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'down', hint: () => [note([5, 4.75], 'cos² is never negative', 14)] },
    { test: (p, { k1, k2, order }) => k1 !== k2 && order[p] === 'up', hint: () => [note([5, 4.75], 'no zero frequency, no drift', 14)] },
    { test: (p, { k1, k2, order }) => k1 === k2 && order[p] === 'back', hint: () => [note([5, 4.75], 'equal frequencies leave a drift', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.algorithm-second-order ═════════════════════════
// u₁ = sin ω₁t, u₂ = cos ω₂t (ω in multiples of π): which pair moves only q₁₂₁?
const AS_OK = [[2, 4], [4, 8]], AS_BAD = [[2, 2], [4, 4], [4, 2], [2, 6], [6, 2], [2, 8], [4, 6]];
function pairCard([a, b]: readonly number[]): Scene2 {
  const p1 = mkPlot(0, 1, -1.2, 1.2, 0, 0.35, 3, 1.1), p2 = mkPlot(0, 1, -1.2, 1.2, 0, -1.25, 3, 1.1);
  return scene2([-0.2, -1.55, 3.3, 2.0],
    txt([1.5, 1.7], `sin ${pis(a!)}t`, 14), plotF(p1, (t) => Math.sin(PI * a! * t), 'accent', 2, 12 * a!),
    txt([1.5, 0.1], `cos ${pis(b!)}t`, 14), plotF(p2, (t) => Math.cos(PI * b! * t), 'accent', 2, 12 * b!));
}
P.push(defineProbe<{ pairs: number[][] }, number>({
  id: 'nonholonomic.algorithm-second-order/pick-pair', concept: 'nonholonomic.algorithm-second-order', pattern: 'pick-picture',
  prompt: 'Which inputs move q₁₂₁ but leave q₁₂?', difficulty: 4,
  generate: (r) => ({ pairs: r.shuffle([r.pick(AS_OK), ...r.shuffle([...AS_BAD]).slice(0, 3)]) }),
  scene: () => scene2([-4.2, -2.3, 4.2, 2.3],
    txt([0, 1.8], 'u_1 = sin ω_{1}t,  u_2 = cos ω_{2}t', 17),
    txt([-2.2, 0.7], 'q̇_12 = q_{1}u_2', 15), txt([-2.2, -0.1], 'q̇_121 = q_{12}u_1', 15, 'accent'), txt([-2.2, -0.9], 'q̇_122 = q_{12}u_2', 15),
    txt([2.2, 0.3], 'stage 3 goal:', 15), txt([2.2, -0.4], 'only q_121 drifts', 15, 'accent')),
  widget: ({ pairs }) => ({ k: 'choice', options: pairs.map(pairCard) }),
  truth: ({ pairs }) => pairs.findIndex((p) => AS_OK.some((o) => o[0] === p[0] && o[1] === p[1])),
  reveal: () => [truthText([2.2, -1.4], 'ω_2 = 2ω_1', 18)],
  hints: () => [
    [box([-2.2, -0.1], 3.2, 0.6)],
    [note([2.2, -1.2], 'q_12: no net drift', 14)],
    [note([2.2, -1.85], 'so ω_1 ≠ ω_2', 14)],
    [note([-2.2, -1.85], 'ω_2 − ω_1 − ω_1 = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { pairs }) => pairs[p]![0] === pairs[p]![1], hint: () => [note([0, -2.05], 'equal ω makes q_12 drift', 14)] },
    { test: (p, { pairs }) => pairs[p]![0] !== pairs[p]![1] && !AS_OK.some((o) => o[0] === pairs[p]![0] && o[1] === pairs[p]![1]), hint: () => [note([0, -2.05], 'no combination there hits zero', 14)] },
  ],
}));

// Stage 1 drives (q₁, q₂) straight to its goal: which states does it disturb?
const S1N = ['q_1', 'q_2', 'q_12', 'q_121', 'q_122'];
interface S1I { a: V2; d: V2; c: number }
const s1Delta = ({ a, d, c }: S1I) => { const e = sim5(() => d[0], () => d[1], [a[0], a[1], c, 0, 0], 200).end; return [d[0], d[1], e[2]! - c, e[3]!, e[4]!]; };
const s1Keys = ({ d }: S1I) => [d[0] === 0 ? 0 : d[1] === 0 ? 1 : 0, 2, 3, 4];
P.push(defineProbe<S1I, number[]>({
  id: 'nonholonomic.algorithm-second-order/stage1-disturbed', concept: 'nonholonomic.algorithm-second-order', pattern: 'pick-picture',
  prompt: 'Pick every state that stage 1 changes.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const a: V2 = [r.int(-2, 2), r.int(-2, 2)], d: V2 = r.pick([[2, 0], [-2, 0], [0, 2], [0, -2], [1, 1], [-1, 1], [2, -1], [1, -2]] as V2[]), c = r.pick([0, 0, 1, -1]);
      const b = addP(a, d), i = { a, d, c };
      if (Math.abs(b[0]) > 3 || Math.abs(b[1]) > 3) continue;
      const D = s1Delta(i);
      if (s1Keys(i).some((key) => Math.abs(D[key]!) > 1e-6)) return i;
    }
    return { a: [1, 0], d: [0, 2], c: 0 };
  },
  scene: ({ a, d, c }) => scene2([-3.9, -3.6, 8.6, 3.9],
    ...qPanel([0, 0], 3, 1),
    arr(a, addP(a, d), 'accent', 'stage 1'), pt(a, 'given', 7, 'start'),
    txt([6.0, 2.9], 'q̇_12 = q_{1}u_2', 15), txt([6.0, 2.1], 'q̇_121 = q_{12}u_1', 15), txt([6.0, 1.3], 'q̇_122 = q_{12}u_2', 15),
    txt([6.0, 0.1], `q_12 = ${n(c)} at start`, 15, 'accent'), txt([6.0, -0.7], 'constant u, 1 second', 13, 'fixed')),
  widget: (i) => ({ k: 'pick', options: s1Keys(i).map((key) => scene2([-1.2, -0.7, 1.2, 0.7], txt([0, 0], S1N[key]!, 28))) }),
  truth: (i) => { const D = s1Delta(i); return s1Keys(i).map((key, j) => (Math.abs(D[key]!) > 1e-6 ? j : -1)).filter((j) => j >= 0); },
  reveal: (i) => { const D = s1Delta(i); return [truthText([6.0, -1.6], S1N.filter((_, k) => Math.abs(D[k]!) > 1e-6).join(', '), 15)]; },
  hints: ({ a, d }) => [
    [box([6.0, 2.1], 3.4, 2.3)],
    [note([6.0, -1.6], `u_1 = ${n(d[0])}, u_2 = ${n(d[1])}`, 14)],
    [note([6.0, -2.3], 'u = 0: no push', 14)],
    [note([6.0, -3.0], `q_1: ${n(a[0])} → ${n(a[0] + d[0])}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => { const D = s1Delta(i), K = s1Keys(i); return p.some((j) => Math.abs(D[K[j]!]!) <= 1e-6); }, hint: () => [note([2.3, 3.6], 'a picked state gets no push', 14)] },
    { test: (p, i) => { const D = s1Delta(i), K = s1Keys(i); return K.some((key, j) => Math.abs(D[key]!) > 1e-6 && !p.includes(j)); }, hint: () => [note([2.3, 3.6], 'a missed state also changes', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.second-order-example ═════════════════════════
// u₁ = a sin 2πt, u₂ = b cos 4πt: the change in q₁₂₁ in units of 1/16π².
const cf = (c: number) => (c === 1 ? '' : c === -1 ? '−' : `${n(c)} `);
interface SeI { a: number; b: number }
const SEA = mkPlot(0, 1, -3.3, 3.3, -11.5, 1.4, 9, 3.8), SEB = mkPlot(0, 1, -3.3, 3.3, 1.5, 1.4, 9, 3.8);
P.push(defineProbe<SeI, number>({
  id: 'nonholonomic.second-order-example/delta-q121', concept: 'nonholonomic.second-order-example', pattern: 'place-point',
  prompt: 'After one period, where is q₁₂₁?', difficulty: 3,
  generate: (r) => { const a = r.pick([1, 1, 2, 3]); return { a, b: r.sign() * (a === 3 ? 1 : r.int(1, 3)) }; },
  scene: ({ a, b }) => scene2([-13, -2.2, 13, 6.6],
    { k: 'numberline', from: -12, to: 12, step: 1, role: 'fixed' }, txt([0, -1.5], 'unit = 1/16π²', 15, 'fixed'),
    ...axes(SEA, 't', 'u_1', [-3, 3]), plotF(SEA, (t) => a * Math.sin(2 * PI * t), 'accent', 2.5),
    ...axes(SEB, 't', 'u_2', [-3, 3]), plotF(SEB, (t) => b * Math.cos(4 * PI * t), 'accent', 2.5),
    txt([-7, 6.1], `u_1 = ${cf(a)}sin 2πt`, 15), txt([6, 6.1], `u_2 = ${cf(b)}cos 4πt`, 15)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a, b }) => -a * a * b,
  reveal: ({ a, b }) => [truthPoint([-a * a * b, 0], n(-a * a * b)), truthText([-a * a * b, 1.0], `−${n(a)}²·${b < 0 ? `(${n(b)})` : n(b)}`, 14)],
  hints: ({ a, b }) => [
    [ring([-7, 6.1], 1.3), ring([6, 6.1], 1.3)],
    [box([0, 0.75], 5.0, 0.7), note([0, 0.75], 'Δq_121 = −a²b/16π²', 15)],
    [-a * a * b > 0 ? bracket(0, 12) : bracket(-12, 0)],
    [note([-7, 0.75], `a² = ${a * a}`, 14)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === a * a * b, hint: () => [note([0, 5.0], 'mind the minus sign', 14)] },
    { test: (p, { a, b }) => Math.abs(p) === Math.abs(a * b) && a !== 1, hint: () => [note([0, 5.0], 'a enters squared', 14)] },
  ],
}));

// Scale a or b: by what factor does Δq₁₂₁ grow?
interface SfI { which: 'a' | 'b'; k: number }
const sfT = ({ which, k }: SfI) => (which === 'a' ? k * k : k);
P.push(defineProbe<SfI, number>({
  id: 'nonholonomic.second-order-example/scale-factor', concept: 'nonholonomic.second-order-example', pattern: 'place-point',
  prompt: 'Scale an amplitude: Δq₁₂₁ grows by what?', difficulty: 2,
  generate: (r) => ({ which: r.pick(['a', 'b'] as const), k: r.pick([2, 3, 0.5]) }),
  scene: ({ which, k }) => scene2([-0.8, -2.2, 10.8, 5.4],
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' }, txt([5, -1.5], 'growth factor', 15, 'fixed'),
    txt([5, 4.6], 'u_1 = a sin 2πt,  u_2 = b cos 4πt', 18),
    txt([5, 3.4], `${which} → ${n(k)}${which}`, 26, 'accent'), txt([5, 2.2], `other amplitude kept`, 14, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 1, display: 'numberline' }),
  truth: sfT,
  reveal: (i) => [truthPoint([sfT(i), 0], `${n(sfT(i))}×`)],
  hints: (i) => [
    [ring([5, 3.4], 1.0)],
    [note([5, 1.2], 'Δq_121 ∝ a²b', 16)],
    [bracket(Math.max(0, Math.min(i.k, i.k * i.k) - 0.25), Math.max(i.k, i.k * i.k) + 0.25)],
    [note([8.6, 3.4], i.which === 'a' ? 'a appears twice' : 'b appears once', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.which === 'a' && p === i.k, hint: () => [note([5, 0.6], 'a enters squared', 14)] },
    { test: (p, i) => i.which === 'b' && p === i.k * i.k, hint: () => [note([5, 0.6], 'b enters only once', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.simultaneous-sinusoid-steering ═════════════════════════
// Inputs are sums of harmonics: what degree is the net change in the amplitudes?
type DgS = 'q_12' | 'q_121' | 'q_122';
const DG_T: Record<DgS, number> = { q_12: 2, q_121: 3, q_122: 3 };
const DG_H4: Record<DgS, string> = { q_12: 'q_1 ~ a, u_2 ~ b', q_121: 'q_12 ~ a·b', q_122: 'q_12 ~ a·b' };
P.push(defineProbe<{ s: DgS }, number>({
  id: 'nonholonomic.simultaneous-sinusoid-steering/degree', concept: 'nonholonomic.simultaneous-sinusoid-steering', pattern: 'count',
  prompt: 'What degree is the change in the amplitudes?', difficulty: 3,
  promptFor: ({ s }) => `What degree is Δ${s} in the amplitudes?`,
  generate: (r) => ({ s: r.pick(['q_12', 'q_121', 'q_122', 'q_121'] as DgS[]) }),
  scene: ({ s }) => scene2([-5, -2.4, 5, 2.4],
    txt([0, 1.9], 'u_1 = a_1 sin 2πt + a_2 cos 2πt', 17), txt([0, 1.15], 'u_2 = b_1 sin 4πt + b_2 cos 4πt', 17),
    txt([-2.6, 0.0], 'q̇_12 = q_{1}u_2', 15), txt([0, -0.7], 'q̇_121 = q_{12}u_1', 15), txt([2.6, 0.0], 'q̇_122 = q_{12}u_2', 15),
    txt([0, -1.8], `Δ${s} = polynomial`, 18, 'accent')),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ s }) => DG_T[s],
  reveal: ({ s }) => [truthText([0, -1.25], `degree ${DG_T[s]}`, 16)],
  hints: ({ s }) => [
    [box(s === 'q_12' ? [-2.6, 0] : s === 'q_121' ? [0, -0.7] : [2.6, 0], 2.6, 0.55)],
    [note([3.6, -1.25], 'each u adds one', 14)],
    [note([-3.6, -1.25], 'q_1 ~ a: degree 1', 14)],
    [note([-3.6, -2.1], DG_H4[s], 14)],
  ],
  misconceptions: [
    { test: (p, { s }) => p === DG_T[s] - 1, hint: () => [note([0, 2.35], 'count every factor of u', 14)] },
    { test: (p) => p === 4, hint: () => [note([0, 2.35], 'one u per index', 14)] },
  ],
}));

// Find amplitudes (a, b) with −a²b = K: many answers lie on a curve.
interface ScvI { K: number }
const scvT = ({ K }: ScvI): V2 => (Math.abs(K) <= 2 ? [1, -K] : [2, -K / 4]);
P.push(defineProbe<ScvI, V2>({
  id: 'nonholonomic.simultaneous-sinusoid-steering/solution-curve', concept: 'nonholonomic.simultaneous-sinusoid-steering', pattern: 'place-point',
  prompt: 'Place amplitudes that reach the goal.', difficulty: 3,
  generate: (r) => ({ K: r.sign() * r.pick([1, 2, 4]) }),
  scene: ({ K }) => scene2([-3.5, -3.5, 5.9, 3.5],
    { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    txt([3.3, 0.3], 'a', 16, 'fixed'), txt([0.3, 3.3], 'b', 16, 'fixed'),
    txt([4.7, 2.2], 'u_1 = a sin 2πt', 14), txt([4.7, 1.5], 'u_2 = b cos 4πt', 14),
    txt([4.7, 0.4], '16π²·Δq_121 = −a²b', 14), txt([4.7, -0.6], `goal: −a²b = ${n(K)}`, 16, 'accent'), txt([4.7, -1.5], 'Δq_122 = 0 ✓', 14, 'fixed')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: scvT,
  judge: (p, { K }) => { const e = Math.abs(-p[0] * p[0] * p[1] - K); return { ok: e <= 0.25 + 0.08 * Math.abs(K), err: e }; },
  reveal: ({ K }) => [
    { k: 'param', f: (s: number) => [s, clamp(-K / (s * s), -3.4, 3.4)], from: Math.sqrt(Math.abs(K) / 3.4), to: 3.4, role: 'truth', width: 3 },
    { k: 'param', f: (s: number) => [-s, clamp(-K / (s * s), -3.4, 3.4)], from: Math.sqrt(Math.abs(K) / 3.4), to: 3.4, role: 'truth', width: 3 },
    truthText([4.7, -2.5], 'a whole curve works', 14)],
  hints: ({ K }) => [
    [box([4.7, -0.6], 2.9, 0.6)],
    [note([4.7, -2.4], K > 0 ? 'b must be negative' : 'b must be positive', 14)],
    [rect(-3.4, K > 0 ? -3.4 : 0, 3.4, K > 0 ? 0 : 3.4, 'hint', { fill: true, opacity: 0.12 })],
    [seg([1, -3.4], [1, 3.4], 'hint', 2, true), note([1.6, K > 0 ? 0.4 : -0.4], 'try a = 1', 13)],
  ],
  misconceptions: [
    { test: (p, { K }) => Math.abs(p[0] * p[0] * p[1] - K) <= 0.25 + 0.08 * Math.abs(K), hint: () => [note([1, 3.3], 'the minus sign flips b', 14)] },
    { test: (p, { K }) => Math.abs(-p[0] * p[1] - K) <= 0.25 && Math.abs(p[0]) !== 1, hint: () => [note([1, 3.3], 'a enters squared', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.chained-form ═════════════════════════
// u₁ = 1 for one second, u₂ = 0, q₂ = c: where do (q₃, q₄) end?
interface CdI { c: number; s3: number; s4: number }
const cdT = ({ c, s3, s4 }: CdI): V2 => [s3 + c, s4 + s3 + c / 2];
const chainBoxes = (vals: (string | null)[], x: number, top: number, gap = 1.25): El2[] => vals.flatMap((v, k): El2[] => {
  const y = top - k * gap;
  return [rect(x - 0.9, y - 0.4, x + 0.9, y + 0.4, k === 1 ? 'accent' : 'given', { width: 1.6 }), txt([x, y], v ?? `q_${k + 1}`, 15, k === 1 ? 'accent' : 'given'),
    ...(k >= 2 ? [arr([x - 1.1, y + gap - 0.3], [x - 1.1, y + 0.3], 'fixed', '×u_1', 1.6)] : [])];
});
P.push(defineProbe<CdI, V2>({
  id: 'nonholonomic.chained-form/drive-u1', concept: 'nonholonomic.chained-form', pattern: 'place-point',
  prompt: 'Where do (q₃, q₄) end up?', difficulty: 3,
  generate: (r) => ({ c: r.sign() * r.int(1, 2), s3: r.int(-1, 1), s4: r.int(-2, 1) }),
  scene: ({ c, s3, s4 }) => scene2([-10.6, -4.7, 4.9, 4.7],
    ...qPanel([0, 0], 4, 1, 'q_3', 'q_4'),
    ...chainBoxes([null, `q_2 = ${n(c)}`, null, null], -7.2, 2.6),
    txt([-7.6, -3.0], 'u_1 = 1, u_2 = 0', 15, 'accent'), txt([-7.6, -3.7], 'for 1 second', 14, 'fixed'),
    pt([s3, s4], 'given', 8, 'start')),
  widget: ({ s3, s4 }) => ({ k: 'point', start: [s3, s4], snap: 0.5 }),
  truth: cdT,
  live: ({ s3, s4 }, p) => [seg([s3, s4], p, 'pred', 1.5, true)],
  reveal: ({ c, s3, s4 }) => [poly(Array.from({ length: 21 }, (_, k): V2 => { const t = k / 20; return clP([s3 + c * t, s4 + s3 * t + (c * t * t) / 2]); }), 'truth', 3), truthPoint(cdT({ c, s3, s4 }))],
  hints: ({ c, s3, s4 }) => [
    [ring([-7.2, 1.35], 1.0)],
    [nudge([s3, s4], [s3 + Math.sign(c) * 1.2, s4], 'q_3 moves')],
    [seg([s3 + c, -4], [s3 + c, 4], 'hint', 2, true)],
    [note([-7.6, -4.35], `q̇_4 = q_3: ${n(s3)} → ${n(s3 + c)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[1] - i.s4) < 0.3 && Math.abs(p[0] - i.s3 - i.c) < 0.3, hint: () => [note([0, 4.4], 'q_4 follows q_3 too', 14)] },
    { test: (p, i) => Math.abs(p[1] - (i.s4 + i.s3 + i.c)) < 0.3 && i.c !== 0, hint: () => [note([0, 4.4], 'q_3 grows during the second', 14)] },
  ],
}));

// Which states end changed?
interface WmI { mode: 'u1' | 'u2'; q2: number; q3: number }
const wmT = ({ mode, q2, q3 }: WmI) => (mode === 'u2' ? [1] : [0, ...(q2 !== 0 ? [2] : []), ...(q3 + q2 / 2 !== 0 ? [3] : [])]);
P.push(defineProbe<WmI, number[]>({
  id: 'nonholonomic.chained-form/which-move', concept: 'nonholonomic.chained-form', pattern: 'pick-picture',
  prompt: 'Pick every state that ends changed.', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) {
      const i: WmI = { mode: r() < 0.35 ? 'u2' : 'u1', q2: r.int(-2, 2), q3: r.int(-2, 2) };
      if (i.mode === 'u1' && i.q2 !== 0 && i.q3 + i.q2 / 2 === 0) continue;
      return i;
    }
    return { mode: 'u1', q2: 1, q3: 0 };
  },
  scene: ({ mode, q2, q3 }) => scene2([-6.2, -2.6, 6.2, 2.6],
    ...[`q_1 = 0`, `q_2 = ${n(q2)}`, `q_3 = ${n(q3)}`, 'q_4 = 0'].flatMap((s, k): El2[] => [rect(-5.6 + k * 3, 0.2, -3.4 + k * 3, 1.2, 'given', { width: 1.6 }), txt([-4.5 + k * 3, 0.7], s, 15)]),
    arr([-0.4, 0.7], [0.4, 0.7], 'fixed', undefined, 1.8), arr([2.6, 0.7], [3.4, 0.7], 'fixed', undefined, 1.8), txt([0, 1.5], '×u_1', 13, 'fixed'), txt([3, 1.5], '×u_1', 13, 'fixed'),
    txt([-3, -0.8], mode === 'u1' ? 'u_1 = 1' : 'u_1 = 0', 18, 'accent'), txt([3, -0.8], mode === 'u1' ? 'u_2 = 0' : 'u_2 = sin 2πt', 18, 'accent'),
    txt([0, -1.8], 'q̇_3 = q_{2}u_1,  q̇_4 = q_{3}u_1', 15), txt([0, 2.25], 'for 1 second', 13, 'fixed')),
  widget: () => ({ k: 'pick', options: [1, 2, 3, 4].map((k) => scene2([-1.2, -0.7, 1.2, 0.7], txt([0, 0], `q_${k}`, 28))) }),
  truth: wmT,
  reveal: (i) => [truthText([0, -2.35], wmT(i).map((k) => `q_${k + 1}`).join(', '), 15)],
  hints: (i) => [
    [box([1.5, 1.5], 4.6, 0.6)],
    [note([-4.5, -1.6], 'u_1 gates the chain', 13)],
    [note([4.5, -1.6], `${wmT(i).length} change`, 14)],
    [note([0, -2.35], i.mode === 'u1' ? `q̇_3 = ${n(i.q2)}·1` : 'q̇_3 = q_2·0', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mode === 'u2' && p.some((j) => j >= 2), hint: () => [note([0, 2.25], 'u_1 = 0 freezes the chain', 14)] },
    { test: (p, i) => i.mode === 'u1' && p.includes(1), hint: () => [note([0, 2.25], 'u_2 = 0: q_2 stays', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.goursat-duality ═════════════════════════
P.push(defineProbe<{ nn: number }, number>({
  id: 'nonholonomic.goursat-duality/constraint-count', concept: 'nonholonomic.goursat-duality', pattern: 'count',
  prompt: 'How many constraint rows define this chain?', difficulty: 2,
  generate: (r) => ({ nn: r.int(3, 8) }),
  scene: ({ nn }) => {
    const gap = Math.min(1.45, 10.4 / nn);
    return scene2([-6, -2.2, 6, 2.4],
      ...rngList(1, nn).flatMap((k): El2[] => { const x = (k - (nn + 1) / 2) * gap; return [rect(x - 0.5, -0.35, x + 0.5, 0.35, 'given', { width: 1.5 }), txt([x, 0], `q_${k}`, 15)]; }),
      txt([0, 1.8], 'dq_k − q_{k−1}dq_1 = 0', 20, 'accent'), txt([0, -1.5], `n = ${nn} states`, 16));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ nn }) => nn - 2,
  reveal: ({ nn }) => [truthText([0, -1.0], `k = 3 … ${nn}: ${nn - 2} rows`, 16)],
  hints: ({ nn }) => {
    const gap = Math.min(1.45, 10.4 / nn), X = (k: number) => (k - (nn + 1) / 2) * gap;
    return [
      [box([0, 1.8], 5.6, 0.7)],
      [note([0, 1.05], 'one row per k', 14)],
      [note([X(1), 0.75], 'free', 13), note([X(2), 0.75], 'free', 13)],
      [note([X(3), -0.75], 'k = 3', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { nn }) => p === nn, hint: () => [note([0, -2.0], 'q_1, q_2 have no row', 14)] },
    { test: (p, { nn }) => p === nn - 1, hint: () => [note([0, -2.0], 'k starts at 3', 14)] },
  ],
}));

// Which fields does a Goursat row annihilate?
const GQ = [0.37, 1.21, -0.83, 0.59];
const GF: { rows: string[]; f: (q: number[]) => number[] }[] = [
  { rows: ['1', '0', 'q_2', 'q_3'], f: (q) => [1, 0, q[1]!, q[2]!] },
  { rows: ['0', '1', '0', '0'], f: () => [0, 1, 0, 0] },
  { rows: ['1', '0', 'q_3', 'q_2'], f: (q) => [1, 0, q[2]!, q[1]!] },
  { rows: ['0', '0', '1', '0'], f: () => [0, 0, 1, 0] },
  { rows: ['1', '0', 'q_2', '0'], f: (q) => [1, 0, q[1]!, 0] },
  { rows: ['0', '0', '0', '1'], f: () => [0, 0, 0, 1] },
  { rows: ['q_2', '0', '1', '0'], f: (q) => [q[1]!, 0, 1, 0] },
];
const gRow = (k: number) => { const w = [0, 0, 0, 0]; w[k - 1] = 1; w[0] = -GQ[k - 2]!; return w; };
const gKills = (k: number, fi: number) => Math.abs(GF[fi]!.f(GQ).reduce((s, x, j) => s + x * gRow(k)[j]!, 0)) < 1e-9;
P.push(defineProbe<{ k: number; fs: number[] }, number[]>({
  id: 'nonholonomic.goursat-duality/annihilated-fields', concept: 'nonholonomic.goursat-duality', pattern: 'pick-picture',
  prompt: 'Pick every field this row annihilates.', difficulty: 3,
  generate: (r) => {
    const k = r.pick([3, 4]);
    for (let t = 0; t < 40; t++) {
      const fs = r.shuffle(rngList(0, GF.length - 1)).slice(0, 4), c = fs.filter((f) => gKills(k, f)).length;
      if (c >= 1 && c <= 3) return { k, fs };
    }
    return { k, fs: [0, 2, 3, 6] };
  },
  scene: ({ k }) => scene2([-4, -2.2, 4, 2.2],
    txt([0, 1.5], `dq_${k} − q_{${k - 1}}dq_1`, 28, 'accent'), txt([0, 0.4], 'row · field = 0 ?', 17),
    txt([0, -0.6], 'field = (q̇_1, q̇_2, q̇_3, q̇_4)', 14, 'fixed')),
  widget: ({ fs }) => ({ k: 'pick', options: fs.map((f) => scene2([-1, -1.5, 1, 1.5], { k: 'matrix', at: [-0.45, 1.3], rows: GF[f]!.rows.map((s) => [s]), cell: 24 })) }),
  truth: ({ k, fs }) => fs.map((f, j) => (gKills(k, f) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ k }) => [truthText([0, -1.6], `row = (−q_${k - 1}, 0, ${k === 3 ? '1, 0' : '0, 1'})`, 16)],
  hints: ({ k }) => [
    [box([0, 1.5], 4.6, 0.85)],
    [note([0, -1.3], 'multiply, then add', 14)],
    [{ k: 'matrix', at: [-2.0, -1.55], rows: [[`−q_${k - 1}`, '0', k === 3 ? '1' : '0', k === 4 ? '1' : '0']], cell: 26, role: 'hint' }],
    [note([0, 2.05], `needs q̇_${k} = q_{${k - 1}}q̇_1`, 14)],
  ],
  misconceptions: [
    { test: (p, { k, fs }) => p.some((j) => !gKills(k, fs[j]!)), hint: () => [note([0, -2.0], 'one pick leaves a non-zero sum', 14)] },
    { test: (p, { k, fs }) => fs.some((f, j) => gKills(k, f) && !p.includes(j)), hint: () => [note([0, -2.0], 'a missed field also gives 0', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.iterated-bracket-ad ═════════════════════════
const nest = (a: number, b: number, k: number) => `${'[g_' + a + ','}`.repeat(k) + `g_${b}` + ']'.repeat(k);
P.push(defineProbe<{ a: number; b: number; kk: number; opts: string[]; ans: number }, number>({
  id: 'nonholonomic.iterated-bracket-ad/nesting', concept: 'nonholonomic.iterated-bracket-ad', pattern: 'pick-picture',
  prompt: 'Which nesting does this adᵏ mean?', difficulty: 2,
  generate: (r) => {
    const a = r.pick([1, 2]), b = 3 - a, kk = r.int(2, 4);
    const right = nest(a, b, kk), wrong = [nest(b, a, kk), nest(a, b, kk === 2 ? 3 : kk - 1), `[g_${b},` + nest(a, b, kk - 1) + ']'];
    const s = shuffled(r, right, wrong);
    return { a, b, kk, opts: s.options, ans: s.answer };
  },
  scene: ({ a, b, kk }) => scene2([-4.5, -2.2, 4.5, 2.2],
    txt([0, 1.6], 'ad_{g₁}g_2 = [g_1, g_2]', 17), txt([0, 0.8], 'adᵏ_{g₁}g_2 = [g_1, adᵏ⁻¹_{g₁}g_2]', 17),
    txt([0, -0.8], `ad^${kk}_{g${'₀₁₂₃'[a]}}g_${b} = ?`, 30, 'accent')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((s) => scene2([-2.6, -0.7, 2.6, 0.7], txt([0, 0], s, 19))) }),
  truth: ({ ans }) => ans,
  reveal: ({ a, b, kk }) => [truthText([0, -1.8], nest(a, b, kk), 20)],
  hints: ({ a, b, kk }) => [
    [box([0, -0.8], 4.0, 0.9)],
    [note([-3.0, -1.8], `${kk} brackets deep`, 14)],
    [note([3.0, -1.8], `g_${a} always outside`, 14)],
    [note([0, 2.05], kk >= 3 ? `ad² = ${nest(a, b, 2)}` : `ad¹ = [g_${a}, g_${b}]`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.opts[p] === nest(i.b, i.a, i.kk), hint: () => [note([0, -1.3], 'the subscript field goes outside', 14)] },
    { test: (p, i) => i.opts[p] === nest(i.a, i.b, i.kk === 2 ? 3 : i.kk - 1), hint: (i) => [note([0, -1.3], `count: ${i.kk} brackets`, 14)] },
  ],
}));

// g₁ = ∂/∂x, g₂ = f(x)∂/∂y: sketch the height of adᵏ_{g₁}g₂ along x.
interface SaI { p: number; c: number; k: number }
const fact = (m: number): number => (m <= 1 ? 1 : m * fact(m - 1));
const saD = ({ p, c }: SaI, k: number): U => (x) => (k > p ? 0 : (c * fact(p)) / fact(p - k) * x ** (p - k));
const SAP = mkPlot(-2, 2, -3.5, 3.5, -4.4, -3.5, 8.8, 7);
const saStr = ({ p, c }: SaI) => `${n(c)}x${['', '', '²', '³'][p]}`.replace(/^1x/, 'x').replace(/^−1x/, '−x');
P.push(defineProbe<SaI, number[]>({
  id: 'nonholonomic.iterated-bracket-ad/sketch-ad', concept: 'nonholonomic.iterated-bracket-ad', pattern: 'sketch-curve',
  prompt: 'Sketch the height of the iterated bracket.', difficulty: 3,
  promptFor: ({ k }) => `Sketch the height of ad^${k}_{g₁}g_2.`,
  generate: (r) => {
    const p = r.pick([1, 2, 3]), k = r.pick([1, 2]), s = r.sign();
    return { p, k, c: s * (p === 1 ? 1 : p === 2 ? 0.5 : 0.25) };
  },
  scene: (i) => scene2([-5.8, -3.9, 5.6, 8.3],
    ...axes(SAP, 'x', 'height', [-3, 3], [-2, -1, 1, 2]),
    seg([-4.4, 5.9], [4.4, 5.9], 'fixed', 1.2),
    ...rngList(-4, 4).map((k) => { const x = k / 2, h = saD(i, 0)(x) * 0.55; return Math.abs(h) > 0.04 ? arr(clP([SAP.X(x), 5.9]), clP([SAP.X(x), 5.9 + h]), 'accent', undefined, 2) : pt(clP([SAP.X(x), 5.9]), 'accent', 3); }),
    txt([-3.2, 7.75], `g_2 = (0, ${saStr(i)})`, 15, 'accent'), txt([3.0, 7.75], 'g_1 = (1, 0)', 15), txt([3.0, 7.1], 'ad_{g₁}g_2 = [g_1, g_2]', 13, 'fixed')),
  widget: () => skW(SAP),
  truth: (i) => skT(SAP, saD(i, i.k)),
  tolerance: 0.6,
  reveal: (i) => [plotF(SAP, saD(i, i.k), 'truth', 3, 40)],
  hints: (i) => [
    [box([3.0, 7.1], 3.6, 0.55)],
    [note([3.0, 4.6], 'g_1 = ∂_x: differentiate', 13)],
    [note([-3.0, 4.6], i.k === 1 ? 'once' : 'twice', 14)],
    [plotF(SAP, saD(i, 0), 'hint', 2, 40, { dash: true }), ...(i.k === 2 ? [plotF(SAP, saD(i, 1), 'hint', 2, 40, { dash: true })] : []), note([-3.0, 3.9], i.k === 1 ? 'dashed: f' : "dashed: f, f′", 13)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, skT(SAP, saD(i, 0))) < 0.6 && rms(skT(SAP, saD(i, 0)), skT(SAP, saD(i, i.k))) > 0.6, hint: () => [note([0, 3.3], 'bracket with g_1 differentiates', 14)] },
    { test: (p, i) => i.k === 2 && rms(p, skT(SAP, saD(i, 1))) < 0.6 && rms(skT(SAP, saD(i, 1)), skT(SAP, saD(i, 2))) > 0.6, hint: () => [note([0, 3.3], 'differentiate twice', 14)] },
  ],
}));
