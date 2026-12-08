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
  return scene2([-1.8, -1.35, 1.8, 1.35],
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
    txt([0, -1.4], 'coin on edge', 16), txt([0, -1.95], 'seen from above', 14, 'fixed')),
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
    const [off, dt]: [V2, number] = kind === 0 ? [dir(sd * PI / 2, 3.2), 0]
      : kind === 1 ? [dir(0, 4), sd * PI / 2]
      : kind === 2 ? [dir(sd * PI / 4, 3.8), sd * PI / 2]
      : kind === 3 ? [dir(0, 4), PI]
      : [dir(sd * PI / 2, 3.2), sd * PI / 2];
    const p0: Pose2 = { t: t0, x: cl(-off[0] / 2), y: cl(-off[1] / 2) };
    return { p0, goal: { t: t0 + dt, x: cl(p0.x + off[0]), y: cl(p0.y + off[1]) } };
  },
  scene: (i) => {
    const gs = csGhosts(i), d = u2(csDir(i));
    return scene2([-4.4, -3, 4.4, 3],
      seg([i.p0.x, i.p0.y], [i.goal.x, i.goal.y], 'fixed', 2, true),
      ...gs.map((g, k) => car(g, 'given', 0.8, { opacity: k === 0 || k === 4 ? 1 : 0.45 })),
      ...gs.map((g, k) => arr([g.x, g.y], [g.x + d[0] * 0.75, g.y + d[1] * 0.75], 'accent', k === 2 ? 'motion' : undefined, 2)),
      txt([i.p0.x - 0.2, i.p0.y - 0.62], 'start', 13), txt([i.goal.x + 0.2, i.goal.y - 0.62], 'goal', 13),
      txt([0, 2.6], 'planner: straight slide', 15, 'fixed'));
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
const FP_V: Box4 = [-0.9, -2.4, 4.2, 2.4];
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
  widget: ({ g, kinds }) => ({ k: 'pick', options: kinds.map((k) => scene2(FP_V, car({ t: 0, x: 0, y: 0 }, 'given', 0.8), car(g, 'given', 0.8, { dash: true }), ...pathArrow(fpPath(k, g), 'accent', 2.4))) }),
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
  return scene2([-0.7, -0.6, 3.6, 2.75], ...axes(p, 't', 'u', [1, 2]), poly([p.P(0, 0), ...pts, p.P(1, 0)], 'accent', 1, { closed: true, fill: true, opacity: 0.25 }), poly(pts, 'accent', 2.5));
}
P.push(defineProbe<{ ks: OcK[]; most: boolean }, number>({
  id: 'nonholonomic.optimal-control-planning/cheapest-input', concept: 'nonholonomic.optimal-control-planning', pattern: 'pick-picture',
  prompt: 'Which input has the lowest cost?', difficulty: 2,
  promptFor: ({ most }) => (most ? 'Which input has the highest cost?' : 'Which input has the lowest cost?'),
  generate: (r) => ({ ks: r.shuffle(['const', 'sine', 'tri', r.pick(['half', 'late'] as OcK[])]), most: r() < 0.4 }),
  scene: () => scene2([-4.2, -2.2, 4.2, 2.2],
    car({ t: 0, x: -2.6, y: 0.4 }, 'given', 1), car({ t: 0, x: 2.6, y: 0.4 }, 'given', 1, { dash: true }), arr([-1.8, 0.4], [1.8, 0.4], 'fixed', 'same goal', 2),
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
    { k: 'matrix', at: [-4.8, 4.8], rows: [['1 turn', '2 drive', '3 turn']], cell: 26, role: 'accent' }),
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
      [seg([0, 0], [g[0], 0], 'hint', 2.5, true), seg([g[0], 0], g, 'hint', 2.5, true), note([g[0] / 2, g[1] > 0 ? -0.4 : 0.4], `${n(g[0])}`, 13), note([g[0] + (g[0] > 0 ? 0.4 : -0.4), g[1] / 2], `${n(g[1])}`, 13)],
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
    car(p0, 'given', 1), txt([p0.x, p0.y - 0.7], 'start', 13),
    { k: 'matrix', at: [-4.9, 4.9], rows: [[`1 turn ${deg(a)}`], [`2 drive ${d}`], [`3 turn ${deg(b)}`]], cell: 24, role: 'accent' },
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
