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
  // the sharpest heading change between neighbouring chords: a car cannot take a corner without slipping
  const th = p.slice(1).map((y, k) => Math.atan((y - p[k]!) / dx));
  let turn = 0, at = 1;
  for (let k = 1; k < th.length; k++) { const d = Math.abs(th[k]! - th[k - 1]!); if (d > turn) { turn = d; at = k; } }
  return { e0, e1, s0, s1, clear, jump, turn, at: [cl(at * dx), cl(p[at]!)] as V2 };
}
const CW_TURN = 40 * DEG, CW_FLAT = 0.3;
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
    const ok = e.e0 <= 0.5 && e.e1 <= 0.5 && e.s0 <= CW_FLAT && e.s1 <= CW_FLAT && e.clear >= 0.2 && e.jump <= 1.2 && e.turn <= CW_TURN;
    return { ok, err: e.e0 + e.e1 + e.s0 + e.s1 + Math.max(0, 0.2 - e.clear) + Math.max(0, e.jump - 1.2) + Math.max(0, e.turn - CW_TURN) };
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
    { test: (p, i) => { const e = cwJudge(p, i); return e.e0 <= 0.5 && e.e1 <= 0.5 && (e.s0 > CW_FLAT || e.s1 > CW_FLAT); }, hint: () => [note([5, -4.45], 'start and end flat', 14)] },
    { test: (p, i) => cwJudge(p, i).clear < 0.2, hint: (i) => [note([5, i.top ? 4.3 : -3.8], 'the path crosses the wall', 14)] },
    { test: (p, i) => cwJudge(p, i).turn > CW_TURN, hint: (i, p) => { if (!p) return [note([5, -4.45], 'a corner needs sideways slip', 14)]; const e = cwJudge(p, i); return [ring(e.at, 0.55), note([clamp(e.at[0], 1.6, 8.4), e.at[1] + (e.at[1] > 3 ? -0.9 : 0.9)], 'a corner needs sideways slip', 14)]; } },
  ],
}));

// ═════════════════════════ nonholonomic.holonomic-planner-fails ═════════════════════════
// A planner slides the car along a straight segment, turning it evenly. How many poses slip?
interface CsI { p0: Pose2; goal: Pose2; N: number }
const csK = (N: number) => rngList(0, N - 1).map((k) => k / (N - 1));
const csGhosts = ({ p0, goal, N }: CsI): Pose2[] => csK(N).map((s) => ({ t: p0.t + s * (goal.t - p0.t), x: p0.x + s * (goal.x - p0.x), y: p0.y + s * (goal.y - p0.y) }));
const csDir = ({ p0, goal }: CsI) => Math.atan2(goal.y - p0.y, goal.x - p0.x);
const csBad = (i: CsI) => csGhosts(i).map((g) => lineErr(g.t, csDir(i)) > 5 * DEG);
const csLbl = (p: V2): V2 => [clamp(p[0], -4.1, 4.1), clamp(p[1], -2.6, 2.6)];
P.push(defineProbe<CsI, number>({
  id: 'nonholonomic.holonomic-planner-fails/count-slips', concept: 'nonholonomic.holonomic-planner-fails', pattern: 'count',
  prompt: 'How many poses would slide sideways?', difficulty: 2,
  generate: (r) => {
    // kinds: 0 sideways · 1 ahead, turn 90° · 2 diagonal, turn 90° (odd N only) · 3 ahead, turn 180° · 4 sideways, turn 90° · 5 straight ahead · 6 straight back.
    // Every heading error is either 0 or at least 15°, so each ghost is clearly fine or clearly slipping.
    const N = r.int(4, 7), t0 = r.pick([0, 15, -15]) * DEG, sd = r.sign();
    let kind = r() < 0.25 ? r.pick([5, 6]) : r.int(0, 4);
    if (kind === 2 && N % 2 === 0) kind = 1;
    const dir = (a: number, d: number): V2 => mulP(u2(t0 + a), d);
    const [off, dt]: [V2, number] = kind === 0 ? [dir(sd * PI / 2, 3.6), 0]
      : kind === 1 ? [dir(0, 4.6), sd * PI / 2]
      : kind === 2 ? [dir(sd * PI / 4, 4.4), sd * PI / 2]
      : kind === 3 ? [dir(0, 4.6), PI]
      : kind === 4 ? [dir(sd * PI / 2, 3.6), sd * PI / 2]
      : kind === 5 ? [dir(0, 4.6), 0]
      : [dir(PI, 4.6), 0];
    const p0: Pose2 = { t: t0, x: cl(-off[0] / 2), y: cl(-off[1] / 2) };
    return { p0, goal: { t: t0 + dt, x: cl(p0.x + off[0]), y: cl(p0.y + off[1]) }, N };
  },
  scene: (i) => {
    const gs = csGhosts(i), d = u2(csDir(i)), L = i.N > 5 ? 0.62 : 0.75;
    return scene2([-4.6, -3.4, 4.6, 3.4],
      seg([i.p0.x, i.p0.y], [i.goal.x, i.goal.y], 'fixed', 2, true),
      ...gs.map((g, k) => car(g, 'given', L, { opacity: k === 0 || k === i.N - 1 ? 1 : 0.45 })),
      ...gs.map((g) => arr([g.x, g.y], [g.x + d[0] * 0.7, g.y + d[1] * 0.7], 'accent', undefined, 2)),
      txt(csLbl([i.p0.x - d[0] * 0.85, i.p0.y - d[1] * 0.85]), 'start', 13), txt(csLbl([i.goal.x + d[0] * 1.15, i.goal.y + d[1] * 1.15]), 'goal', 13),
      txt([-2.9, 3.05], 'planner: straight slide', 14, 'fixed'), txt([2.9, 3.05], 'violet = motion', 14, 'accent'));
  },
  widget: () => ({ k: 'count', max: 7, start: 1 }),
  truth: (i) => csBad(i).filter(Boolean).length,
  reveal: (i) => csGhosts(i).flatMap((g, k) => [txt([g.x + 0.4, g.y + 0.42], csBad(i)[k] ? '✗' : '✓', 18, 'truth')]),
  hints: (i) => {
    const gs = csGhosts(i), b = csBad(i), m = gs[Math.floor((i.N - 1) / 2)]!;
    return [
      [ring([m.x, m.y], 0.6)],
      [note([0, -2.95], 'nose vs arrow', 15)],
      [...gs.map((g) => seg(clP([g.x - 0.75 * Math.cos(g.t), g.y - 0.75 * Math.sin(g.t)]), clP([g.x + 0.75 * Math.cos(g.t), g.y + 0.75 * Math.sin(g.t)]), 'hint', 1.3, true)), note([-2.9, 2.55], 'backwards is fine', 13)],
      [0, 1].map((k) => note([gs[k]!.x + 0.4, gs[k]!.y + 0.42], b[k] ? '✗' : '✓', 18)) as El2[],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === i.N && csBad(i).some((b) => !b), hint: () => [note([0, -2.95], 'some noses line up', 15)] },
    { test: (p, i) => p < csBad(i).filter(Boolean).length, hint: (i) => [note([0, -2.95], `check all ${i.N} poses`, 15)] },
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
      [nudge([g.x - gd[0] * 1.3, g.y - gd[1] * 1.3], [g.x - gd[0] * 0.5, g.y - gd[1] * 0.5]),
        note(g.t === 0 ? [g.x - 0.9, g.y + 0.75 * Math.sign(g.y)] : [g.x - 1.45, g.y - gd[1] * 0.9], 'arrive along nose', 14)],
      [note([1.6, g.y > 0 ? -1.75 : 1.75], 'no sharp corners', 14), note([0.1, g.y > 0 ? 2.3 : -2.3], `${kinds.filter((k) => FP_OK[k]).length} fit`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'straight' || kinds[j] === 'corner'), hint: ({ g }) => [note([1.6, g.y > 0 ? -2.7 : 2.7], 'a corner needs sideways slip', 14)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'wrongEnd'), hint: ({ g }) => [note([1.6, g.y > 0 ? -2.7 : 2.7], 'one arrives sideways', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.optimal-control-planning ═════════════════════════
// Four inputs drive the same distance (same area under u); which costs the least (or most) ∫u²?
// Most cards are step inputs held for quarters of the time (cost = ¼·Σh²); a sine or triangle bump may
// join as a distractor but is never the extreme card, and the flat input appears in about 40% of instances.
type OcCard = { k: 'step'; h: number[] } | { k: 'sine' } | { k: 'tri' };
const ocU = (c: OcCard): U => (c.k === 'sine' ? (t) => (PI / 2) * Math.sin(PI * t) : c.k === 'tri' ? (t) => (t <= 0.5 ? 4 * t : 4 * (1 - t)) : (t) => c.h[Math.min(3, Math.floor(t * 4))]!);
const ocCost = (c: OcCard) => (c.k === 'sine' ? (PI * PI) / 8 : c.k === 'tri' ? 4 / 3 : c.h.reduce((s, h) => s + h * h, 0) / 4);
const ocPeak = (c: OcCard) => (c.k === 'sine' ? PI / 2 : c.k === 'tri' ? 2 : Math.max(...(c.h)));
const ocSum = (h: readonly number[]) => `¼(${h.map((x) => n(x * x)).join('+')})`;
function ocCard(c: OcCard): Scene2 {
  const p = mkPlot(0, 1, 0, 3.2, 0, 0, 3, 2.3);
  const pts: V2[] = c.k === 'step' ? c.h.flatMap((h, j): V2[] => [p.P(j / 4, h), p.P((j + 1) / 4, h)]) : Array.from({ length: 25 }, (_, j) => p.P(j / 24, ocU(c)(j / 24)));
  return scene2([-0.7, -0.6, 3.6, 3.25], ...axes(p, 't', 'u', [1, 2, 3]),
    ...[0.25, 0.5, 0.75].map((t) => seg(p.P(t, 0), p.P(t, 3.2), 'fixed', 0.6, true)),
    poly([p.P(0, 0), ...pts, p.P(1, 0)], 'accent', 1, { closed: true, fill: true, opacity: 0.25 }), poly(pts, 'accent', 2.5),
    ...(c.k === 'step' ? c.h.map((h, j) => txt([p.X(j / 4 + 0.125), p.Y(h) + 0.22], n(h), 11, 'given')) : []));
}
interface OcI { cards: OcCard[]; most: boolean }
const ocAns = ({ cards, most }: OcI) => { const c = cards.map(ocCost); return c.indexOf(most ? Math.max(...c) : Math.min(...c)); };
/** Quarter heights in half units (0 … 3), summing to 4 so the area is 1. */
function ocStep(r: Rng): number[] {
  for (;;) {
    const a = [0, 0, 0].map(() => r.int(0, 6)), last4 = 8 - a.reduce((s, x) => s + x, 0);
    if (last4 >= 0 && last4 <= 6) return r.shuffle([...a, last4]).map((x) => x / 2);
  }
}
P.push(defineProbe<OcI, number>({
  id: 'nonholonomic.optimal-control-planning/cheapest-input', concept: 'nonholonomic.optimal-control-planning', pattern: 'pick-picture',
  prompt: 'Which input has the lowest cost?', difficulty: 2,
  promptFor: ({ most }) => (most ? 'Which input has the highest cost?' : 'Which input has the lowest cost?'),
  generate: (r) => {
    for (let tries = 0; tries < 400; tries++) {
      const most = r() < 0.45, cards: OcCard[] = [];
      if (r() < 0.4) cards.push({ k: 'step', h: [1, 1, 1, 1] });
      if (r() < 0.5) cards.push({ k: r() < 0.5 ? 'sine' : 'tri' });
      while (cards.length < 4) cards.push({ k: 'step', h: ocStep(r) });
      const i = { cards: r.shuffle(cards), most }, c = i.cards.map(ocCost), t = ocAns(i), ct = c[t]!;
      if (i.cards[t]!.k !== 'step') continue;
      if (c.some((x, j) => j !== t && Math.abs(x - ct) < 0.15)) continue;
      const keys = i.cards.map((x) => (x.k === 'step' ? x.h.join(',') : x.k));
      if (new Set(keys).size < 4) continue;
      return i;
    }
    return { cards: [{ k: 'step', h: [1, 1, 1, 1] }, { k: 'sine' }, { k: 'step', h: [2, 2, 0, 0] }, { k: 'step', h: [0.5, 1.5, 1.5, 0.5] }], most: false };
  },
  scene: () => scene2([-4.2, -2.7, 4.2, 3.0],
    car({ t: 0, x: -2.6, y: 0.4 }, 'given', 1), car({ t: 0, x: 2.6, y: 0.4 }, 'given', 1, { dash: true }), arr([-1.8, 0.4], [1.8, 0.4], 'fixed', undefined, 2), txt([0, 0.0], 'same goal', 14, 'fixed'),
    txt([0, -0.8], 'every input: area = 1', 16), txt([0, -1.6], 'cost = ∫u² dt', 22, 'accent')),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map(ocCard) }),
  truth: ocAns,
  reveal: (i) => {
    const t = ocAns(i), c = i.cards[t]!;
    return [truthText([0, 2.6], `card ${t + 1}: ${c.k === 'step' ? ocSum(c.h) : ''} = ${n(ocCost(c))}`, 17),
      truthText([0, 2.05], `costs ${i.cards.map((x) => n(ocCost(x))).join(' · ')}`, 14)];
  },
  hints: (i) => {
    const t = ocAns(i), j = i.cards.findIndex((c, k) => k !== t && c.k === 'step'), c = i.cards[j]! as { k: 'step'; h: number[] };
    return [
      [box([0, -1.6], 3.6, 0.7)],
      [note([0, 2.6], 'squares punish peaks', 15)],
      [note([0, 2.05], 'cost = ¼·Σh²', 15)],
      [note([0, 1.5], `card ${j + 1}: ${ocSum(c.h)} = ${n(ocCost(c))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const pk = i.cards.map(ocPeak), want = i.most ? Math.max(...pk) : Math.min(...pk); return pk[p] === want && p !== ocAns(i); }, hint: () => [note([0, -2.35], 'square every piece, not peaks', 14)] },
    { test: (p, i) => p !== ocAns(i), hint: () => [note([0, -2.35], 'square first, then add up', 14)] },
  ],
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
// The step length S and the turn curvature κ change per instance, so the tree (and its leaves) does too.
interface NlI { goal: V2; S: number; kap: number }
function nlTree({ S, kap }: { S: number; kap: number }): { arcs: V2[][]; leaves: V2[] } {
  const arcs: V2[][] = [], leaves: V2[] = [];
  const grow = (p: Pose2, d: number) => {
    if (d === 3) { leaves.push(clP([p.x, p.y])); return; }
    for (const k of [kap, 0, -kap]) { arcs.push(drivePath(p, S, k, 6)); grow(drive(p, S, k), d + 1); }
  };
  grow({ t: 0, x: 0, y: 0 }, 0);
  return { arcs, leaves };
}
const nlNear = (i: NlI) => nlTree(i).leaves.reduce((b, q) => (dst(q, i.goal) < dst(b, i.goal) ? q : b));
const nlD = (i: NlI) => dst(nlNear(i), i.goal);
P.push(defineProbe<NlI, number>({
  id: 'nonholonomic.input-sequence-tree/nearest-leaf', concept: 'nonholonomic.input-sequence-tree', pattern: 'set-value',
  prompt: 'How near does the best leaf get?', difficulty: 2,
  generate: (r) => {
    const S = r.pick([1.0, 1.2, 1.4]), kap = r.pick([0.7, 0.85, 1.0]);
    for (let k = 0; k < 80; k++) {
      const i = { S, kap, goal: [cl(r.uniform(1.2, 3 * S)), cl(r.uniform(-2.2, 2.2))] as V2 }, dd = nlD(i);
      if (dd >= 0.3 && dd <= 0.9) return i;
    }
    return { S: 1.2, kap: 0.85, goal: [2.0, 1.75] };
  },
  scene: (i) => scene2([-0.9, -3.0, 4.6, 3.0],
    { k: 'grid', step: 0.5, role: 'fixed' },
    ...nlTree(i).arcs.map((a) => poly(a, 'fixed', 1.4)),
    car({ t: 0, x: 0, y: 0 }, 'given', 0.7),
    { k: 'dots', pts: nlTree(i).leaves, role: 'given', size: 4 },
    pt(i.goal, 'accent', 9, 'goal'), txt([1.8, 2.75], 'grid = 0.5', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(Math.round(nlD(i) * 20) / 20),
  tolerance: 0.08,
  reveal: (i) => { const q = nlNear(i), d = nlD(i); return [circ(i.goal, d, 'truth', { dash: true, width: 1.5 }), seg(i.goal, q, 'truth', 3), truthText(addP(mulP(addP(i.goal, q), 0.5), [0.3, 0.3]), n(d, 2), 15)]; },
  hints: (i) => {
    const d = nlD(i);
    return [
      [ring(i.goal, 0.3)],
      [note([1.8, -2.75], 'nearest dot', 15)],
      [circ(i.goal, Math.max(0.05, d - 0.2), 'hint', { dash: true }), circ(i.goal, d + 0.2, 'hint', { dash: true })],
      [mark(nlNear(i))],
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
    { k: 'matrix', at: [-4.8, 4.85], rows: [['1 net turn', '2 drive', '3 net turn']], cell: 34, role: 'accent' }),
  widget: ({ th0 }) => ({ k: 'angle', center: [0, 0], start: th0, radius: 1.6 }),
  truth: ({ g }) => Math.atan2(g[1], g[0]),
  live: (_i, p) => [car({ t: p, x: 0, y: 0 }, 'pred', 1.1, { opacity: 0.6 }), seg([0, 0], clP(mulP(u2(p), 6.5)), 'pred', 1.5, true)],
  reveal: ({ th0, g, th1 }) => {
    const phi = Math.atan2(g[1], g[0]);
    return [car({ t: phi, x: 0, y: 0 }, 'truth', 1.1, { opacity: 0.7 }), seg([0, 0], g, 'truth', 3),
      { k: 'arc', c: [0, 0], r: 1.0, a0: th0, a1: th0 + Math.atan2(Math.sin(phi - th0), Math.cos(phi - th0)), role: 'truth' }, car({ t: th1, x: g[0], y: g[1] }, 'truth', 1.1, { opacity: 0.6 })];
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
    { k: 'matrix', at: [-4.9, 4.9], rows: [[`net turn ${deg(a)}`], [`then drive ${d}`], [`net turn ${deg(b)}`]], cell: 30, role: 'accent' },
    txt([3.6, 4.6], '+ = ccw', 13, 'fixed')),
  widget: ({ p0 }) => ({ k: 'frame', start: { t: p0.t, x: p0.x + (p0.x < 0 ? 1.5 : -1.5), y: p0.y }, snap: { pos: 0.1, ang: 15 * DEG } }),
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

// A car cannot spin in place, but a short back-and-forth manoeuvre gives a net turn: predict the heading.
interface KtI { th0: number; a: number; sd: 1 | -1; cyc: 1 | 2 }
const KT_R = 1.8, KT_L = 0.7;
const ktArcs = ({ th0, a, sd, cyc }: KtI) => {
  const out: { from: Pose2; path: V2[]; to: Pose2 }[] = [];
  let p: Pose2 = { t: th0, x: 0, y: 0 };
  for (let k = 0; k < 2 * cyc; k++) {
    const fwd = k % 2 === 0, s = (fwd ? 1 : -1) * a * KT_R, kap = (fwd ? sd : -sd) / KT_R;
    const q = drive(p, s, kap);
    out.push({ from: p, path: drivePath(p, s, kap, 10), to: q });
    p = q;
  }
  return out;
};
const ktT = (i: KtI) => i.th0 + 2 * i.cyc * i.sd * i.a;
const ktRows = ({ sd, cyc }: KtI) => rngList(1, 2 * cyc).map((k) => [k % 2 === 1 ? `fwd, ${sd > 0 ? 'left' : 'right'}` : `back, ${sd > 0 ? 'right' : 'left'}`]);
P.push(defineProbe<KtI, number>({
  id: 'nonholonomic.canonical-paths/k-turn-net', concept: 'nonholonomic.canonical-paths', pattern: 'set-angle',
  prompt: 'After the whole manoeuvre, where does it point?', difficulty: 3,
  generate: (r) => ({ th0: r.pick([0, 90, 45, -45, 180]) * DEG, a: r.pick([20, 30, 40]) * DEG, sd: r.sign() as 1 | -1, cyc: r.pick([1, 2] as const) }),
  scene: (i) => {
    const A = ktArcs(i), f = A[0]!;
    return scene2([-3.0, -2.2, 3.0, 2.2],
      { k: 'grid', step: 0.5, role: 'fixed' },
      car({ t: i.th0, x: 0, y: 0 }, 'given', KT_L),
      ...pathArrow(f.path, 'accent', 2.5), car(f.to, 'given', KT_L, { opacity: 0.45 }),
      txt(clP(addP([f.to.x, f.to.y], [0, f.to.y >= 0 ? 0.5 : -0.5])), `arc 1: ${deg(i.sd * i.a)}`, 13, 'accent'),
      { k: 'matrix', at: [-2.95, 2.15], rows: ktRows(i), cell: 24, role: 'accent' },
      txt([2.2, -1.95], 'same arc length', 13, 'fixed'), txt([2.4, 1.95], '+ = ccw', 13, 'fixed'));
  },
  widget: ({ th0 }) => ({ k: 'angle', center: [0, 0], start: th0, radius: 1.3 }),
  truth: ktT,
  live: (_i, p) => [car({ t: p, x: 0, y: 0 }, 'pred', KT_L, { opacity: 0.6 })],
  reveal: (i) => {
    const A = ktArcs(i), e = last(A).to;
    return [...A.flatMap((s) => [poly(s.path, 'truth', 2.5), car(s.to, 'truth', KT_L, { opacity: 0.3 })]), car(e, 'truth', KT_L),
      { k: 'arc', c: [0, 0], r: 1.45, a0: i.th0, a1: ktT(i), role: 'truth' }, seg([0, 0], [e.x, e.y], 'truth', 1.5, true),
      truthText([0, -1.95], `net turn ${deg(ktT(i) - i.th0)}`, 16)];
  },
  hints: (i) => {
    const A = ktArcs(i), f = A[0]!, T = ktT(i), b = A[1]!;
    return [
      [ring(clP(addP([f.to.x, f.to.y], [0, f.to.y >= 0 ? 0.5 : -0.5])), 0.6)],
      [{ k: 'arc', c: [0, 0], r: 1.75, a0: i.th0, a1: i.th0 + i.sd * 0.5, role: 'hint', width: 2.5 }, note([-2.2, -1.55], 'all arcs agree', 14)],
      [{ k: 'arc', c: [0, 0], r: 1.6, a0: T - 0.35, a1: T + 0.35, wedge: true, role: 'hint', opacity: 0.25 }],
      [poly(b.path, 'hint', 2.5, { dash: true }), car(b.to, 'hint', KT_L, { opacity: 0.6 }), note([-2.2, -1.95], 'after arc 2', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, i.th0) < 10 * DEG, hint: () => [note([0.6, 1.95], 'reverse arcs add, not undo', 14)] },
    { test: (p, i) => angleDiff(p, i.th0 + i.cyc * i.sd * i.a) < 8 * DEG, hint: () => [note([0.6, 1.95], 'count the reverse arcs', 14)] },
    { test: (p, i) => angleDiff(p, i.th0 - 2 * i.cyc * i.sd * i.a) < 10 * DEG, hint: () => [note([0.6, 1.95], 'it turns the arc-1 way', 14)] },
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
    ...pbDot(i, 0, 'given'), ...pbDot(i, 1, 'given'), txt([4.2, 1.45], `error ÷ ${i.f} each pass`, 16, 'accent'), txt([8.9, 1.45], 'not nilpotent', 13, 'fixed')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: pbK,
  live: (_, p) => (p >= 1 && p <= 11 ? [seg([pbX(p), -6.95], [pbX(p), -6.45], 'pred', 3)] : []),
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
/** Out and back along the same segment (the two legs cancel). */
const llOB = ({ legs }: LlI) => legs[0]![0] === -legs[1]![0] && legs[0]![1] === -legs[1]![1];
/** Leg 2 drawn a little to the side when it retraces leg 1. */
const llLeg2 = (i: LlI): [V2, V2] => {
  const pts = llPts(i).map(llW);
  if (!llOB(i)) return [pts[1]!, pts[2]!];
  const d = i.legs[0]!, L = Math.hypot(d[0], d[1]), o: V2 = [(-d[1] / L) * 0.18, (d[0] / L) * 0.18];
  return [addP(pts[1]!, o), addP(pts[2]!, o)];
};
P.push(defineProbe<LlI, number>({
  id: 'nonholonomic.brockett-system/legs-lift', concept: 'nonholonomic.brockett-system', pattern: 'place-point',
  prompt: 'After both legs, where is q₃?', difficulty: 3,
  generate: (r) => {
    const ob = r() < 0.15;   // out and back along one segment: the two legs cancel
    for (let k = 0; k < 60; k++) {
      let i: LlI;
      if (ob) { const s: V2 = [r.int(-1, 1), r.int(-1, 1)], d: V2 = r.pick([[2, 0], [0, 2], [-2, 0], [0, -2], [2, 2], [-2, 2]] as V2[]); i = { s, legs: [d, mulP(d, -1)] }; }
      else {
        const s: V2 = [r.int(-2, 2), r.int(-2, 2)], h = r() < 0.5;
        const a = r.sign() * r.int(1, 3), b = r.sign() * r.int(1, 3);
        i = { s, legs: h ? [[a, 0], [0, b]] : [[0, a], [b, 0]] };
      }
      const pts = llPts(i), t = llT(i);
      if (!llOB(i) && t === 0 && r() < 0.8) continue;
      if (pts.every((p) => Math.abs(p[0]) <= 3 && Math.abs(p[1]) <= 3) && Math.abs(t) <= 7 && (llOB(i) || dst(pts[0]!, last(pts)) > 0.5)) return i;
    }
    return { s: [1, 1], legs: [[2, 0], [0, 1]] };
  },
  scene: (i) => {
    const pts = llPts(i).map(llW);
    return scene2([-9, -2.2, 9, 9.4],
      { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' }, txt([-6.6, 0.9], 'Δq_3 = ?', 18, 'accent'),
      ...qPanel(LL_C, 3, LL_S),
      arr(pts[0]!, pts[1]!, 'accent', '1'), arr(...llLeg2(i), 'accent', '2'), pt(pts[0]!, 'given', 7, 'start'),
      txt([6.4, 7.6], 'q̇_1 = u_1', 15), txt([6.4, 6.9], 'q̇_2 = u_2', 15), txt([6.4, 6.2], 'q̇_3 = q_{1}u_2 − q_{2}u_1', 15));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 8, display: 'numberline' }),
  truth: llT,
  reveal: (i) => {
    const c = llC(i), q = llPts(i), O = llW([0, 0]);
    return [
      ...[0, 1].flatMap((k): El2[] => {
        const A = llW(q[k]!), B = llW(q[k + 1]!), m = mulP(addP(addP(O, A), B), 1 / 3);
        return c[k] === 0 ? [] : [poly([O, A, B], 'truth', 1.5, { closed: true, fill: true, opacity: 0.3 }), truthText(addP(m, [0, k === 0 ? 0.25 : -0.25]), `${k + 1}: ${n(c[k]!)}`, 13)];
      }),
      truthText([-6.6, 5.2], 'leg: q × d', 14), truthText([-6.6, 4.5], '= 2 × triangle', 14),
      truthPoint([llT(i), 0], n(llT(i))), truthText([llT(i), 1.4], `${n(c[0]!)} + ${n(c[1]!)}`.replace('+ −', '− '), 15)];
  },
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
  reveal: ({ cs }) => {
    const A = shoelace(cs), m = arW(mulP(cs.reduce((a, b) => addP(a, b), [0, 0] as V2), 1 / cs.length));
    return [poly(cs.map(arW), 'truth', 2.5, { closed: true, fill: true, opacity: 0.45 }), truthText(m, `${A > 0 ? '+' : '−'}2 × ${n(Math.abs(A))}`, 15),
      truthText([8.6, 4.6], A > 0 ? 'ccw: up' : 'cw: down', 15), truthPoint([2 * A, 0], n(2 * A))];
  },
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
const CP1 = mkPlot(0, 1, -3.3, 3.3, 0, 5.2, 8, 3.6), CP2 = mkPlot(0, 1, -3.3, 3.3, 0, 0.4, 8, 3.6), CPS = mkPlot(0, 1, 0, 9.5, 11.2, 0.4, 3.6, 8.4);
const CP_YT = [-3, -2, -1, 1, 2, 3];
P.push(defineProbe<CpI, number>({
  id: 'nonholonomic.least-squares-steering/cost-from-plots', concept: 'nonholonomic.least-squares-steering', pattern: 'set-value',
  prompt: 'What does this steering cost?', difficulty: 2,
  generate: (r) => ({ a: r.sign() * r.int(1, 3), b: r.sign() * r.int(1, 3), tau: r.pick([0.25, 0.5, 0.75]) }),
  scene: ({ a, b, tau }) => scene2([-1.8, -0.6, 15.8, 10.4],
    ...axes(CP1, 't', 'u_1', CP_YT, [1]), ...axes(CP2, 't', 'u_2', CP_YT, [1]), ...axes(CPS, 't', 'u_1² + u_2²', [1, 4, 9], [1]),
    poly([CP1.P(0, a), CP1.P(tau, a), CP1.P(tau, 0), CP1.P(1, 0)], 'accent', 3), poly([CP2.P(0, 0), CP2.P(tau, 0), CP2.P(tau, b), CP2.P(1, b)], 'accent', 3),
    seg(CP1.P(tau, -3.3), CP1.P(tau, 3.3), 'fixed', 1, true), seg(CP2.P(tau, -3.3), CP2.P(tau, 3.3), 'fixed', 1, true),
    txt([CP2.X(tau), CP2.oy - 0.3], `t = ${tau}`, 12, 'fixed'),
    txt([5.4, 9.9], 'cost = ∫(u_1² + u_2²)dt', 18)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 0, display: 'slider' }),
  truth: cpT,
  reveal: ({ a, b, tau }) => [
    rect(CPS.X(0), CPS.Y(0), CPS.X(tau), CPS.Y(a * a), 'truth', { fill: true, opacity: 0.45 }), rect(CPS.X(tau), CPS.Y(0), CPS.X(1), CPS.Y(b * b), 'truth', { fill: true, opacity: 0.45 }),
    poly([CPS.P(0, a * a), CPS.P(tau, a * a), CPS.P(tau, b * b), CPS.P(1, b * b)], 'truth', 3),
    truthText([CPS.X(tau / 2), CPS.Y(a * a) + 0.35], `${n(a * a)}·${n(tau)}`, 12), truthText([CPS.X((1 + tau) / 2), CPS.Y(b * b) + 0.35], `${n(b * b)}·${n(1 - tau)}`, 12),
    truthText([13.4, 9.95], `cost = ${n(cpT({ a, b, tau }))}`, 18)],
  hints: ({ a, b, tau }) => {
    const t = cpT({ a, b, tau }), lo = Math.max(0, Math.floor(t - 1.5)), hi = Math.ceil(t + 1.5);
    return [
      [box([5.4, 9.9], 5.6, 0.7)],
      [note([13.0, 7.2], 'square each piece', 14)],
      [note([13.0, 6.4], `between ${lo} and ${hi}`, 14)],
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
    txt([0, 1.6], 'q̇_1 = u_1,  q̇_2 = u_2', 18), txt([0, 0.6], 'L = ‖u‖² + λ(q̇_3 − q_{1}u_2 + q_{2}u_1)', 20),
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

// Euler–Lagrange in q₁, q₂: the acceleration is the velocity turned by 90° and scaled by λ.
interface AaI { th: number; L: number; lam: number }
const aaV = ({ th, L }: AaI): V2 => clP(mulP(u2(th), L));
const aaT = (i: AaI): V2 => { const v = aaV(i); return clP([-i.lam * v[1], i.lam * v[0]]); };
P.push(defineProbe<AaI, V2>({
  id: 'nonholonomic.brockett-euler-lagrange/accel-arrow', concept: 'nonholonomic.brockett-euler-lagrange', pattern: 'place-vector',
  prompt: 'Draw the acceleration of the cheapest path.', difficulty: 3,
  generate: (r) => {
    const L = r.pick([1, 1.5, 2]), lam = r.sign() * (L === 2 ? 1 : L === 1.5 ? r.pick([1, 1.5]) : r.pick([1, 1.5, 2]));
    return { th: r.int(0, 11) * 30 * DEG, L, lam };
  },
  scene: (i) => scene2([-5.6, -3.6, 5.6, 3.9],
    { k: 'grid', step: 1, role: 'fixed' },
    rect(-5.4, 2.75, 5.4, 3.75, 'fixed', { fill: true, opacity: 0.9, width: 1 }),
    txt([0, 3.25], 'L = q̇_1² + q̇_2² + λ(q̇_3 − q_{1}q̇_2 + q_{2}q̇_1)', 16),
    pt([0, 0], 'given', 7), arr([0, 0], aaV(i), 'accent', 'q̇', 3),
    rect(-5.4, -3.5, -3.0, -2.6, 'fixed', { fill: true, opacity: 0.9, width: 1 }), txt([-4.2, -3.05], `λ = ${n(i.lam)}`, 18, 'accent')),
  widget: (i) => ({ k: 'vector', from: [0, 0], start: clP(mulP(aaV(i), -0.5)), snap: 0.1 }),
  truth: aaT,
  judge: (p, i) => { const e = dst(p, aaT(i)); return { ok: e <= 0.25, err: e }; },
  reveal: (i) => {
    const t = aaT(i), a = mulP(u2(i.th), 0.3), c = mulP(t, 0.3 / Math.hypot(t[0], t[1])), b = addP(a, c);
    return [arr([0, 0], t, 'truth', 'q̈', 3), poly([clP(a), clP(b), clP(c)], 'truth', 1.5),
      truthText([3.6, -3.05], `‖q̈‖ = ${n(Math.abs(i.lam))}·${n(i.L)}`, 15)];
  },
  hints: (i) => {
    const v = aaV(i), t = aaT(i), d = mulP(t, 1 / Math.hypot(t[0], t[1]));
    return [
      [box([1.5, 3.25], 5.6, 0.75)],
      [note([3.4, -1.9], '∂L/∂q_1 = −λq̇_2', 14)],
      [seg(clP(mulP(d, -3.3)), clP(mulP(d, 3.3)), 'hint', 2, true), note(clP(addP(mulP(v, -0.6), [0, -0.45])), '⊥ q̇', 14)],
      [note([3.4, -2.6], `q̈_1 = ${n(t[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const v = aaV(i); return Math.hypot(p[0], p[1]) > 0.3 && Math.abs(p[0] * v[1] - p[1] * v[0]) < 0.35 * Math.hypot(p[0], p[1]) * i.L; }, hint: () => [note([0, -2.4], 'λ bends, never speeds up', 14)] },
    { test: (p, i) => dst(p, mulP(aaT(i), -1)) < 0.5, hint: (i) => [note([0, -2.4], i.lam > 0 ? 'λ > 0 turns q̇ left' : 'λ < 0 turns q̇ right', 14)] },
    { test: (p, i) => { const t = aaT(i), L = Math.hypot(p[0], p[1]); return L > 0.3 && Math.abs(p[0] * t[1] - p[1] * t[0]) < 0.15 * L * Math.hypot(t[0], t[1]) && p[0] * t[0] + p[1] * t[1] > 0 && dst(p, t) > 0.25; }, hint: () => [note([0, -2.4], 'length = |λ|·‖q̇‖', 14)] },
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
// With ‖u(0)‖ fixed the circle of (q₁, q₂) has radius ‖u(0)‖/λ: 1.4 at λ = 2π, half that at 4π.
const LF_R = 1.4, lfR = (lamPi: number) => (2 * LF_R) / lamPi;
const lfPath = (lamPi: number, N = 64): V2[] => Array.from({ length: N + 1 }, (_, k) => { const a = (lamPi * PI * k) / N, R = lfR(lamPi); return clP([R * Math.sin(a), R * (1 - Math.cos(a))]); });
/** The input direction u(t) on a small dial: a spiral arc through λ radians (one ring per whole turn). */
const LF_D: V2 = [3.0, 1.45];
const lfDial = (lamPi: number, role: Role): El2[] => {
  const N = Math.max(16, Math.round(lamPi * 24)), ps = Array.from({ length: N + 1 }, (_, k): V2 => { const a = (lamPi * PI * k) / N; return clP(addP(LF_D, mulP(u2(a), 0.3 + (0.22 * a) / (2 * PI)))); });
  return pathArrow(ps, role, 2.2);
};
const lfTruth = (lb: number) => 2 * (Math.floor(lb / 2) + 1);
P.push(defineProbe<{ lb: number }, number>({
  id: 'nonholonomic.brockett-loop-frequency/close-loop', concept: 'nonholonomic.brockett-loop-frequency', pattern: 'set-value',
  prompt: 'Which λ brings (q₁, q₂) back home?', difficulty: 3,
  promptFor: ({ lb }) => `Smallest λ above ${pis(lb)} that closes it?`,
  generate: (r) => ({ lb: r.pick([1, 2, 2.5, 3, 4, 4.5]) }),
  scene: ({ lb }) => scene2([-2.8, -1.1, 4.4, 3.7],
    pt([0, 0], 'given', 8, 'home'), arr([0, 0], [0.9, 0], 'accent', 'u(0)', 2.5),
    seg([LF_D[0] - 0.95, LF_D[1]], [LF_D[0] + 0.95, LF_D[1]], 'fixed', 1), seg([LF_D[0], LF_D[1] - 0.95], [LF_D[0], LF_D[1] + 0.95], 'fixed', 1),
    txt([LF_D[0], LF_D[1] - 1.3], 'input u(t)', 13, 'fixed'),
    txt([0, -0.75], 'slider = λ/π', 14, 'fixed'), txt([1.9, 3.4], `λ > ${pis(lb)}`, 15, 'accent')),
  widget: () => ({ k: 'value', min: 0.5, max: 7, step: 0.5, start: 0.5, display: 'slider' }),
  truth: ({ lb }) => lfTruth(lb),
  tolerance: 0.25,
  live: (_i, p) => lfDial(p, 'pred'),
  reveal: ({ lb }) => [...lfDial(lfTruth(lb), 'truth'), ...pathArrow(lfPath(lfTruth(lb)), 'truth', 3), truthText([-1.6, 3.3], `λ = ${pis(lfTruth(lb))}`, 18), truthText([3.0, -0.6], 'u: whole turns', 13)],
  hints: () => [
    [ring([0, 0], 0.35)],
    [note([0, 1.4], 'end back home', 15)],
    [note([0, 1.4], 'end back home', 15), note([-1.9, 2.6], 'whole turns only', 13)],
    [note([-1.9, 2.05], 'one turn: λ = 2π', 13)],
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
    poly(circlePts([0, LF_R / k], LF_R / k, 48), 'fixed', 1.5, { dash: true }), pt([0, 0], 'given', 8, 'home'), arr([0, 0], [0.9, 0], 'accent', 'u(0)', 2.5),
    txt([0, -0.8], 'u(t) = e^(Λt)u(0)', 16), txt([-2.4, 3.4], `λ = ${pis(2 * k)}`, 24, 'accent'), txt([2.4, 3.4], 't: 0 → 1', 15, 'fixed')),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ k }) => k,
  reveal: ({ k }) => [poly(circlePts([0, LF_R / k], LF_R / k, 48), 'truth', 3), truthText([1.4, 1.6], `${k} laps`, 20), truthText([1.4, 1.0], `${k} × 2π`, 15)],
  hints: ({ k }) => [
    [box([-2.4, 3.4], 2.0, 0.7)],
    [note([2.4, -1.25], 'one lap = 2π', 15)],
    [note([2.4, 2.6], `between ${k - 1} and ${k + 1}`, 14)],
    [...pathArrow(circlePts([0, LF_R / k], LF_R / k + 0.25, 40, -PI / 2, 1.4 * PI), 'hint', 2.5), note([-2.0, 1.4], 'lap 1', 14)],
  ],
  misconceptions: [{ test: (p, { k }) => p === 2 * k, hint: () => [note([0, -1.3], 'a lap is 2π, not π', 14)] }],
}));

// The rotating input u(t) = e^(Λt)u(0) drags (q₁, q₂) round a circle through home: where is its centre?
interface CcI { th: number; r: number; lk: 1 | 2; sg: 1 | -1 }
const ccLam = (i: CcI) => i.sg * 2 * i.lk * PI;
const ccT = (i: CcI): V2 => clP(mulP(u2(i.th + i.sg * PI / 2), i.r));
const ccU = (i: CcI) => i.r * 2 * i.lk;            // ‖u(0)‖ in units of π
P.push(defineProbe<CcI, V2>({
  id: 'nonholonomic.brockett-loop-frequency/circle-centre', concept: 'nonholonomic.brockett-loop-frequency', pattern: 'place-point',
  prompt: 'Where is the centre of the loop?', difficulty: 3,
  generate: (r) => ({ th: r.int(0, 7) * 45 * DEG, r: r.pick([1, 1.5, 2]), lk: r.pick([1, 2] as const), sg: r.sign() as 1 | -1 }),
  scene: (i) => scene2([-4.4, -4.4, 7.2, 4.4],
    { k: 'grid', step: 1, role: 'fixed' }, ...[-4, -3, -2, -1, 1, 2, 3, 4].flatMap((k): El2[] => [txt([k, -0.3], String(k), 11, 'fixed'), txt([-0.3, k], String(k), 11, 'fixed')]),
    pt([0, 0], 'given', 8), txt(clP(mulP(u2(i.th + PI), 0.55)), 'home', 13),
    arr([0, 0], clP(mulP(u2(i.th), 1.3)), 'accent', 'u(0)', 3),
    rect(4.55, -4.3, 7.1, 4.3, 'fixed', { fill: true, opacity: 0.92, width: 1 }),
    txt([5.85, 3.3], `λ = ${pis(ccLam(i) / PI)}`, 18, 'accent'), txt([5.85, 2.5], `‖u(0)‖ = ${pis(ccU(i))}`, 15, 'accent'),
    txt([5.85, 1.6], 'u̇ = Λu', 15), txt([5.85, 0.9], 'q̇ = u', 15), txt([5.85, -3.8], 'one circle', 13, 'fixed')),
  widget: (i) => ({ k: 'point', start: clP(mulP(u2(i.th + PI), 1.5)), snap: 0.1 }),
  truth: ccT,
  tolerance: 0.25,
  live: (i, p) => { const R = Math.hypot(p[0], p[1]); return R < 0.05 ? [] : [circ(p, R, 'pred', { dash: true, width: 2 })]; },
  reveal: (i) => {
    const c = ccT(i), a0 = Math.atan2(-c[1], -c[0]), ps = circlePts(c, i.r, 40, a0, a0 + i.sg * 1.85 * PI);
    return [...pathArrow(ps, 'truth', 3, true), truthPoint(c, 'centre'), seg([0, 0], c, 'truth', 1.5, true),
      truthText([5.85, -2.8], `r = ${pis(ccU(i))}/${pis(Math.abs(ccLam(i)) / PI)}`, 15)];
  },
  hints: (i) => {
    const d = u2(i.th + PI / 2);
    return [
      [ring(clP(mulP(u2(i.th), 1.3)), 0.4)],
      [note([5.85, -0.2], 'starts along u(0)', 13), note([5.85, -0.9], i.sg > 0 ? 'λ > 0: bends left' : 'λ < 0: bends right', 13)],
      [seg(clP(mulP(d, -3.4)), clP(mulP(d, 3.4)), 'hint', 2, true)],
      [note([5.85, -1.8], 'r = ‖u‖/|λ|', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, mulP(ccT(i), -1)) < 0.35, hint: (i) => [note([0, -4.0], i.sg > 0 ? 'λ > 0 turns left' : 'λ < 0 turns right', 14)] },
    { test: (p, i) => { const L = Math.hypot(p[0], p[1]); return L > 0.3 && Math.abs(p[0] * Math.sin(i.th) - p[1] * Math.cos(i.th)) < 0.3 * L; }, hint: () => [note([0, -4.0], 'u(0) is tangent at home', 14)] },
    { test: (p, i) => { const c = ccT(i), L = Math.hypot(p[0], p[1]); return L > 0.3 && Math.abs(p[0] * c[1] - p[1] * c[0]) < 0.2 * L * i.r && p[0] * c[0] + p[1] * c[1] > 0 && dst(p, c) > 0.25; }, hint: () => [note([0, -4.0], 'radius = ‖u(0)‖/|λ|', 14)] },
  ],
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

// Same cheapest single loop, but the manoeuvre may take T seconds: which turning rate λ?
const HZ_T = [0.5, 1, 2, 4, 0.25];
P.push(defineProbe<{ T: number }, number>({
  id: 'nonholonomic.brockett-optimal-cost/horizon-rate', concept: 'nonholonomic.brockett-optimal-cost', pattern: 'set-value',
  prompt: 'One loop in T seconds: which λ?', difficulty: 3,
  generate: (r) => ({ T: r.pick(HZ_T) }),
  scene: ({ T }) => scene2([-0.8, -2.2, 8.8, 5.6],
    { k: 'numberline', from: 0, to: 8, step: 1, role: 'fixed' }, txt([4, -1.5], 'λ in units of π', 14, 'fixed'),
    seg([0.5, 3.0], [0.5 + 1.4 * T, 3.0], 'accent', 5), seg([0.5, 2.75], [0.5, 3.25], 'accent', 2), seg([0.5 + 1.4 * T, 2.75], [0.5 + 1.4 * T, 3.25], 'accent', 2),
    txt([0.5 + 0.7 * T, 3.55], `T = ${n(T)} s`, 15, 'accent'), seg([0.5, 2.2], [1.9, 2.2], 'fixed', 2), txt([1.2, 1.75], '1 s', 12, 'fixed'),
    poly(circlePts([7.7, 3.2], 0.75, 40), 'given', 2.5), arr(clP([7.7 - 0.75, 3.25]), clP([7.7 - 0.75, 3.15]), 'given', undefined, 2.5), pt([7.7, 2.45], 'given', 6, 'home'),
    txt([7.7, 4.3], 'one loop, home', 14), txt([4, 5.2], 'cheapest lift', 15, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, start: 0, display: 'numberline' }),
  truth: ({ T }) => 2 / T,
  reveal: ({ T }) => [truthPoint([2 / T, 0], `${n(2 / T)}π`), truthText([4, 0.9], `λT = 2π`, 15)],
  hints: ({ T }) => [
    [ring([0.5 + 0.7 * T, 3.55], 0.6)],
    [note([4, 4.4], 'u: one full turn', 14)],
    [T < 1 ? bracket(2, 8) : T > 1 ? bracket(0, 2) : bracket(1, 3)],
    [note([4, 0.9], 'turn 2π in T', 14)],
  ],
  misconceptions: [
    { test: (p, { T }) => T !== 1 && Math.abs(p - 2) < 0.13, hint: () => [note([4, 1.5], 'λ = 2π is for T = 1', 14)] },
    { test: (p, { T }) => T !== 1 && Math.abs(p - 2 * T) < 0.13, hint: () => [note([4, 1.5], 'longer time, slower turn', 14)] },
  ],
}));

// Only ‖u(0)‖ is fixed by the lift: any direction of u(0) is cheapest, one lap, turning the right way.
type DfK = 'ok' | 'long' | 'twice' | 'wrong';
interface DfI { a: number; cards: { k: DfK; th: number }[] }
const DF_S = 2.2;   // q-units → card units
function dfCard(a: number, { k, th }: { k: DfK; th: number }): Scene2 {
  const sg = Math.sign(a) * (k === 'wrong' ? -1 : 1), laps = k === 'twice' ? 2 : 1;
  const U = Math.sqrt(2 * PI * laps * Math.abs(a)) * (k === 'long' ? 1.4 : 1), lam = 2 * PI * laps, r = (U / lam) * DF_S;
  const c = mulP(u2(th + sg * PI / 2), r), a0 = th - sg * PI / 2, ps = circlePts(c, r, 40, a0, a0 + sg * 1.9 * PI);
  return scene2([-3.4, -2.7, 3.4, 2.7], pt([0, 0], 'given', 6), ...pathArrow(ps, 'given', 2, true),
    arr([0, 0], clP(mulP(u2(th), U * 0.42)), 'accent', 'u(0)', 3), ...(laps === 2 ? [txt([2.4, -2.3], '2 laps', 15)] : []));
}
P.push(defineProbe<DfI, number[]>({
  id: 'nonholonomic.brockett-optimal-cost/cheapest-inputs', concept: 'nonholonomic.brockett-optimal-cost', pattern: 'pick-picture',
  prompt: 'Pick every cheapest input for this lift.', difficulty: 3,
  generate: (r) => {
    const a = r.sign() * r.pick([0.5, 1]), nOk = r.int(1, 2), ths = r.shuffle(rngList(0, 7).map((k) => k * 45 * DEG));
    const bad = r.shuffle(['long', 'twice', 'wrong'] as DfK[]).slice(0, 4 - nOk);
    return { a, cards: r.shuffle([...rngList(1, nOk).map(() => 'ok' as DfK), ...bad].map((k, j) => ({ k, th: ths[j]! }))) };
  },
  scene: ({ a }) => scene2([-4.4, -2.4, 4.4, 2.4],
    txt([0, 1.7], `goal: lift q_3 by ${n(a)}`, 20, 'accent'), txt([0, 0.7], 'in 1 second', 15, 'fixed'),
    txt([-2.2, -0.4], 'cost = ‖u(0)‖²', 16), txt([2.2, -0.4], 'lift = ‖u(0)‖²/λ', 16), txt([0, -1.4], 'cards: same scale', 13, 'fixed')),
  widget: ({ a, cards }) => ({ k: 'pick', options: cards.map((c) => dfCard(a, c)) }),
  truth: ({ cards }) => cards.map((c, j) => (c.k === 'ok' ? j : -1)).filter((j) => j >= 0),
  reveal: ({ a }) => [truthText([0, -2.0], `‖u(0)‖² = 2π·${n(Math.abs(a))}, any way`, 15)],
  hints: ({ a }) => [
    [box([0, 1.7], 5.6, 0.7)],
    [note([-3.0, 0.7], a > 0 ? 'ccw raises q_3' : 'cw lowers q_3', 14)],
    [note([3.0, 0.7], 'one lap cheapest', 14)],
    [note([0, -2.0], 'direction is free', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => cards[j]!.k === 'wrong'), hint: ({ a }) => [note([0, 2.25], a > 0 ? 'that loop lowers q_3' : 'that loop raises q_3', 14)] },
    { test: (p, { cards }) => p.some((j) => cards[j]!.k === 'long'), hint: () => [note([0, 2.25], 'bigger loop lifts too much', 14)] },
    { test: (p, { cards }) => p.some((j) => cards[j]!.k === 'twice'), hint: () => [note([0, 2.25], 'two laps cost double', 14)] },
    { test: (p, { cards }) => cards.some((c, j) => c.k === 'ok' && !p.includes(j)), hint: () => [note([0, 2.25], 'u(0) may point anywhere', 14)] },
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
    truthText([j + 0.22, -i + 0.3], `Y_${i}${j}`, 11), truthText([i + 0.22, -j + 0.3], `Y_${j}${i}`, 11)],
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
  reveal: ({ m }) => {
    const c = 0.42;
    return [...rngList(0, Math.floor(m / 2) - 1).flatMap((k): El2[] => [rect(-3.4 + 2 * k * c + 0.04, 1.9 - (2 * k + 2) * c + 0.04, -3.4 + (2 * k + 2) * c - 0.04, 1.9 - 2 * k * c - 0.04, 'truth', { fill: true, opacity: 0.35, width: 2 }),
      truthText([-3.4 + (2 * k + 1) * c, 1.9 - (2 * k + 1) * c], pis(2 * (k + 1)), 11)]),
      truthText([1.9, -1.6], rngList(1, Math.floor(m / 2)).map((k) => pis(2 * k)).join(', '), 18)];
  },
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

// m = 3: one loop of q in R³ steers the skew matrix Y to ŷ. Which loop? (Y_ij = 2 × signed area in the (i, j) plane, so the
// loop's area vector is −y/2: the plane is ⟂ y and the loop runs clockwise seen from the tip of y.)
type LpK = 'right' | 'flip' | 'tilt' | 'tiltFlip';
const LP_Y: V3[] = [[0, 0, 1], [0, 0, -1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [1, 1, 0], [0, 1, 1], [1, 0, 1], [-1, 1, 0]];
const n3 = (a: V3): V3 => { const L = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / L, a[1] / L, a[2] / L]; };
const cross3 = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
/** Unit area vector (right-hand normal) of each card's loop. */
function lpNormal(y: V3, k: LpK): V3 {
  const u = n3(y), w = n3(Math.abs(u[2]) < 0.9 ? cross3(u, [0, 0, 1]) : cross3(u, [1, 0, 0]));
  return k === 'right' ? [-u[0], -u[1], -u[2]] : k === 'flip' ? u : k === 'tilt' ? w : [-w[0], -w[1], -w[2]];
}
/** A circle through the origin (q starts home) with the given right-hand normal, radius 0.9. */
function lpLoop(nm: V3, N = 48): V3[] {
  const a = n3(Math.abs(nm[2]) < 0.9 ? cross3(nm, [0, 0, 1]) : cross3(nm, [0, 1, 0])), b = cross3(nm, a), R = 0.9;
  // start at the origin: centre = R·a, point(θ) = centre − R(cos θ a + sin θ b)… running counter-clockwise about nm
  return Array.from({ length: N + 1 }, (_, k) => { const t = (2 * PI * k) / N, c = Math.cos(t), sn = Math.sin(t); return [cl(R * a[0] - R * (c * a[0] + sn * b[0])), cl(R * a[1] - R * (c * a[1] + sn * b[1])), cl(R * a[2] - R * (c * a[2] + sn * b[2]))] as V3; });
}
const lpArea = (pts: V3[]): V3 => pts.slice(0, -1).reduce<V3>((s, p, k) => { const c = cross3(p, pts[k + 1]!); return [s[0] + c[0] / 2, s[1] + c[1] / 2, s[2] + c[2] / 2]; }, [0, 0, 0]);
const lpAxes = (): El3[] => [
  { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 3.2, role: 'x', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 3.2, role: 'y', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3.2, role: 'z', solid: true },
  { k: 'text3', at: [1.8, 0, 0], text: 'q_1', size: 13 }, { k: 'text3', at: [0, 1.8, 0], text: 'q_2', size: 13 }, { k: 'text3', at: [0, 0, 1.8], text: 'q_3', size: 13 }];
const lpY = (y: V3, role: Role = 'accent'): El3 => { const u = n3(y); return { k: 'arrow3', from: [0, 0, 0], to: [cl(1.5 * u[0]), cl(1.5 * u[1]), cl(1.5 * u[2])], role, label: 'y', width: 3 }; };
const LP_VIEW = { distance: 7, target: [0.2, 0.2, 0.3] as V3, yaw: 0.65, pitch: 0.45 };
function lpPath(nm: V3, role: Role, width = 3): El3[] {
  const pts = lpLoop(nm);
  return [{ k: 'path3', pts, role, width }, ...[12, 30].map((j): El3 => ({ k: 'arrow3', from: pts[j - 3]!, to: pts[j]!, role, width: 3 }))];
}
P.push(defineProbe<{ y: V3; order: LpK[] }, number>({
  id: 'nonholonomic.brockett-m-input-optimal/loop-plane', concept: 'nonholonomic.brockett-m-input-optimal', pattern: 'pick-picture',
  prompt: 'Which loop of q reaches this target?', difficulty: 4,
  generate: (r) => ({ y: r.pick(LP_Y), order: r.shuffle(['right', 'flip', 'tilt', 'tiltFlip'] as LpK[]) }),
  scene: ({ y }) => scene3([...lpAxes(), lpY(y),
    { k: 'text3', at: [-1.2, -1.6, 2.4], text: 'goal: Y(1) = ŷ', size: 16 },
    { k: 'text3', at: [-1.2, -1.6, 2.0], text: 'y: violet arrow', size: 14, role: 'accent' },
    { k: 'text3', at: [-1.2, -1.6, 1.6], text: 'Y_ij = ∮q_{i}dq_j − q_{j}dq_i', size: 13, role: 'fixed' }], LP_VIEW),
  widget: ({ y, order }) => ({ k: 'choice', options: order.map((k) => scene3([...lpAxes(), lpY(y), ...lpPath(lpNormal(y, k), 'given')], LP_VIEW)) }),
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ y }) => {
    const pts = lpLoop(lpNormal(y, 'right')), A = lpArea(pts), u = n3(A);
    return [...lpPath(lpNormal(y, 'right'), 'truth', 4), { k: 'arrow3', from: [0, 0, 0], to: [cl(1.4 * u[0]), cl(1.4 * u[1]), cl(1.4 * u[2])], role: 'truth', label: 'area = −y', width: 3 },
      { k: 'text3', at: [-1.2, -1.6, 1.2], text: 'plane ⟂ y', size: 15, role: 'truth' }];
  },
  hints: ({ y }) => {
    const u = n3(y);
    return [
      [ring3([cl(1.5 * u[0]), cl(1.5 * u[1]), cl(1.5 * u[2])], 0.3)],
      [note3([-1.2, -1.6, 1.2], 'Y_ij = 2 × area')],
      [{ k: 'plane3', point: [0, 0, 0], normal: u, size: 2.4, role: 'hint', opacity: 0.25 }, note3([-1.2, -1.6, 0.8], 'loop ⟂ y')],
      [note3([-1.2, -1.6, 0.4], 'ŷ_12 = −y_3: cw')],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'flip', hint: () => [note3([0, 0, -1.2], 'ŷ_12 = −y_3: sign flips')] },
    { test: (p, { order }) => order[p] === 'tilt' || order[p] === 'tiltFlip', hint: () => [note3([0, 0, -1.2], 'that plane contains y')] },
  ],
}));

// m = 3: u(t) = e^(Λt)u(0) is a rotation of input space; Λ = ω̂ turns u about ω by |ω| per second.
interface IrI { ax: 0 | 1 | 2; s: 1 | -1; ang: number; u0: V3 }
const irOm = (i: IrI): V3 => { const v = i.s * i.ang; return [i.ax === 0 ? v : 0, i.ax === 1 ? v : 0, i.ax === 2 ? v : 0]; };
const irRot = (i: IrI, t = 1): V3 => {
  const w = irOm(i), th = Math.hypot(w[0], w[1], w[2]) * t, k = n3(w), u = i.u0, c = Math.cos(th), sn = Math.sin(th), kd = k[0] * u[0] + k[1] * u[1] + k[2] * u[2], kx = cross3(k, u);
  return [cl(u[0] * c + kx[0] * sn + k[0] * kd * (1 - c)), cl(u[1] * c + kx[1] * sn + k[1] * kd * (1 - c)), cl(u[2] * c + kx[2] * sn + k[2] * kd * (1 - c))];
};
const irLam = (i: IrI) => { const [a, b, c] = irOm(i).map((v) => (Math.abs(v) < 1e-9 ? '0' : `${v < 0 ? '−' : ''}${Math.abs(v) === PI / 2 ? 'π/2' : 'π'}`)); const ng = (x: string) => (x === '0' ? '0' : x.startsWith('−') ? x.slice(1) : `−${x}`); return [['0', ng(c!), b!], [c!, '0', ng(a!)], [ng(b!), a!, '0']]; };
P.push(defineProbe<IrI, V3>({
  id: 'nonholonomic.brockett-m-input-optimal/input-rotates', concept: 'nonholonomic.brockett-m-input-optimal', pattern: 'place-point',
  prompt: 'Where does the input arrow point at t = 1?', difficulty: 4,
  generate: (r) => {
    for (let k = 0; k < 40; k++) {
      const i: IrI = { ax: r.int(0, 2) as 0 | 1 | 2, s: r.sign() as 1 | -1, ang: r.pick([PI / 2, PI / 2, PI]), u0: r.pick([[1, 1, 0], [1, 0, 1], [0, 1, 1], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1], [-1, 1, 0]] as V3[]) };
      const t = irRot(i);
      if (Math.hypot(t[0] - i.u0[0], t[1] - i.u0[1], t[2] - i.u0[2]) > 0.8) return i;
    }
    return { ax: 2, s: 1, ang: PI / 2, u0: [1, 0, 1] };
  },
  scene: (i) => {
    const w = irOm(i), wn = n3(w);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 4, role: 'x', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 4, role: 'y', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 4, role: 'z', solid: true },
      { k: 'text3', at: [2.2, 0, 0], text: 'u_1', size: 14 }, { k: 'text3', at: [0, 2.2, 0], text: 'u_2', size: 14 }, { k: 'text3', at: [0, 0, 2.2], text: 'u_3', size: 14 },
      { k: 'arrow3', from: [0, 0, 0], to: i.u0, role: 'accent', label: 'u(0)', width: 3 },
      { k: 'axis3', point: [0, 0, 0], dir: wn, length: 4.4, role: 'fixed', arrow: true, label: 'ω' },
      { k: 'text3', at: [1.0, -3.0, 2.6], text: 'u̇ = Λu, Λ = ω̂', size: 15 },
      ...irLam(i).map((row, k): El3 => ({ k: 'text3', at: [1.0, -3.0, 2.15 - 0.4 * k], text: row.map((x) => x.padStart(5)).join(' '), size: 14, role: 'accent' })),
    ], { distance: 8.5, target: [0.3, 0.3, 0.6], yaw: 0.7, pitch: 0.4 });
  },
  widget: (i) => ({ k: 'point3', start: [cl(-0.5 * i.u0[0] + 0.3), cl(-0.5 * i.u0[1] - 0.3), cl(0.4)], snap: 0.05 }),
  truth: irRot,
  tolerance: 0.3,
  live: (_i, p) => [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred', width: 3 }],
  reveal: (i) => {
    const arc = rngList(0, 24).map((k) => irRot(i, k / 24));
    return [{ k: 'path3', pts: arc, role: 'truth', width: 3 }, { k: 'arrow3', from: [0, 0, 0], to: irRot(i), role: 'truth', label: 'u(1)', width: 3 },
      { k: 'text3', at: [1.0, -3.0, 0.8], text: 'same length', size: 14, role: 'truth' }];
  },
  hints: (i) => {
    const w = irOm(i), wn = n3(w), u = i.u0, d = wn[0] * u[0] + wn[1] * u[1] + wn[2] * u[2], c: V3 = [cl(wn[0] * d), cl(wn[1] * d), cl(wn[2] * d)], R = Math.hypot(u[0] - c[0], u[1] - c[1], u[2] - c[2]);
    const a = n3([u[0] - c[0], u[1] - c[1], u[2] - c[2]]), b = cross3(wn, a);
    const circle = rngList(0, 40).map((k): V3 => { const t = (2 * PI * k) / 40; return [cl(c[0] + R * (Math.cos(t) * a[0] + Math.sin(t) * b[0])), cl(c[1] + R * (Math.cos(t) * a[1] + Math.sin(t) * b[1])), cl(c[2] + R * (Math.cos(t) * a[2] + Math.sin(t) * b[2]))]; });
    return [
      [ring3(i.u0, 0.3)],
      [note3([1.0, -3.0, 0.8], 'turns about ω')],
      [{ k: 'path3', pts: circle, role: 'hint', width: 2 }],
      [note3([1.0, -3.0, 0.4], `${i.ang === PI ? 'half' : 'quarter'} turn, right-hand`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const q = irRot({ ...i, s: (-i.s) as 1 | -1 }); return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < 0.3 && i.ang !== PI; }, hint: () => [note3([0, 0, -1], 'right hand: thumb along ω')] },
    { test: (p, i) => Math.abs(Math.hypot(p[0], p[1], p[2]) - Math.hypot(i.u0[0], i.u0[1], i.u0[2])) > 0.4, hint: () => [note3([0, 0, -1], 'a rotation keeps length')] },
  ],
}));

// m inputs, non-singular target: how many distinct frequencies?
// The optimal input turns in m/2 separate planes of input space (one frequency each); an odd m leaves one still axis.
const fqX = (m: number, k: number) => (k - (Math.ceil(m / 2) - 1) / 2) * 1.9;
function fqDials(m: number, K: number, role: Role, lbl: boolean): El2[] {
  const out: El2[] = [];
  for (let k = 0; k < K; k++) {
    const c: V2 = [fqX(m, k), -1.45];
    out.push(circ(c, 0.42, role, { width: 1, dash: true }), ...pathArrow(circlePts(c, 0.42, 20, PI / 2, PI / 2 + 1.6 * PI), role, 2.2));
    if (lbl) out.push({ k: 'text', at: [c[0], -2.25], text: `plane ${k + 1}: ${pis(2 * (k + 1))}`, role, size: 12 });
  }
  if (K === Math.floor(m / 2) && m % 2) { const x = fqX(m, K); out.push(seg([x, -1.95], [x, -0.95], role, 2.5), { k: 'text', at: [x, -2.25], text: 'still axis', role, size: 12 }); }
  return out;
}
P.push(defineProbe<{ m: number }, number>({
  id: 'nonholonomic.brockett-m-input-optimal/frequency-count', concept: 'nonholonomic.brockett-m-input-optimal', pattern: 'count',
  prompt: 'How many different frequencies are needed?', difficulty: 2,
  generate: (r) => ({ m: r.int(2, 9) }),
  scene: ({ m }) => {
    const xs = rngList(0, m - 1).map((k) => k - (m - 1) / 2);
    return scene2([-5, -2.7, 5, 2.4],
      ...xs.flatMap((x, k): El2[] => [pt([x, 0.3], 'accent', 9), txt([x, -0.25], `u_${k + 1}`, 14, 'accent')]),
      txt([0, 1.9], `m = ${m} inputs`, 20), txt([-3.3, 1.2], 'Y(1): top rank', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ m }) => Math.floor(m / 2),
  reveal: ({ m }) => [...fqDials(m, Math.floor(m / 2), 'truth', true), truthText([3.3, 1.2], `${Math.floor(m / 2)} planes`, 16)],
  hints: ({ m }) => [
    [box([0, 0.05], m + 0.2, 1.0)],
    [note([3.3, 1.2], 'one per plane', 15)],
    [...fqDials(m, 1, 'hint', false), note([fqX(m, 0), -2.25], '2 inputs: 2π', 12)],
    [...fqDials(m, Math.floor(m / 2), 'hint', false)],
  ],
  misconceptions: [
    { test: (p, { m }) => m % 2 === 1 && p === Math.ceil(m / 2), hint: () => [note([0, 1.2], 'one direction stays still', 14)] },
    { test: (p, { m }) => p === m, hint: () => [note([0, 1.2], 'each plane spans two inputs', 14)] },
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
  reveal: ({ g, d }) => {
    const r = Math.sqrt(Math.abs(d) / (2 * PI));
    return [...pathArrow(circlePts(addP(g, [0, r]), r, 32, -PI / 2, d > 0 ? 1.5 * PI : -2.5 * PI), 'truth', 3, true), truthText([5.2, -0.4], d > 0 ? 'closed, ccw' : 'closed, cw', 16),
      truthText(addP(g, [0, 2 * r + 0.35]), `area ${n(Math.abs(d) / 2)}`, 13)];
  },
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

// Several inputs at once: which q_ij end changed after one second? (Same frequency and a sin/cos pair drift; the rest return.)
interface WeM { m: number; f: number[]; cs: boolean[]; sg: number[] }
const wmU = (i: WeM, k: number): U => (t) => i.sg[k]! * (i.cs[k] ? Math.cos : Math.sin)(2 * PI * i.f[k]! * t);
const wmPairs = (m: number) => pairsOf(m).map(([a, b]) => [a - 1, b - 1] as const);
function wmSim(i: WeM, N = 400): { end: number[]; traj: number[][] } {
  const P2 = wmPairs(i.m), us = rngList(0, i.m - 1).map((k) => wmU(i, k));
  const f = (t: number, x: number[]) => { const u = us.map((g) => g(t)); return [...u, ...P2.map(([a, b]) => x[a]! * u[b]! - x[b]! * u[a]!)]; };
  let q = new Array(i.m + P2.length).fill(0) as number[]; const h = 1 / N, traj = [q];
  for (let k = 0; k < N; k++) {
    const t = k * h, k1 = f(t, q), k2 = f(t + h / 2, q.map((x, j) => x + (h / 2) * k1[j]!)), k3 = f(t + h / 2, q.map((x, j) => x + (h / 2) * k2[j]!)), k4 = f(t + h, q.map((x, j) => x + h * k3[j]!));
    q = q.map((x, j) => x + (h / 6) * (k1[j]! + 2 * k2[j]! + 2 * k3[j]! + k4[j]!));
    if ((k + 1) % 10 === 0) traj.push(q);
  }
  return { end: q, traj };
}
const wmMoves = (i: WeM) => { const e = wmSim(i).end; return wmPairs(i.m).map((_, j) => Math.abs(e[i.m + j]!) > 1e-3); };
const wmLbl = (i: WeM, k: number) => `u_${k + 1} = ${i.sg[k]! < 0 ? '−' : ''}${i.cs[k] ? 'cos' : 'sin'} ${pis(2 * i.f[k]!)}t`;
const WMR = (m: number) => (m === 3 ? 1.75 : 1.4);
const wmPlot = (i: WeM, k: number) => mkPlot(0, 1, -1.3, 1.3, 0, -(k + 1) * WMR(i.m) + 0.35, 4.6, WMR(i.m) - 0.6);
P.push(defineProbe<WeM, number[]>({
  id: 'nonholonomic.algorithm-first-order/which-entries-move', concept: 'nonholonomic.algorithm-first-order', pattern: 'pick-picture',
  prompt: 'Pick every entry that ends changed.', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const m = r.pick([3, 3, 4]), i: WeM = { m, f: rngList(1, m).map(() => r.pick([1, 2])), cs: rngList(1, m).map(() => r() < 0.5), sg: rngList(1, m).map(() => r.sign()) };
      const c = wmMoves(i).filter(Boolean).length;
      if (c >= 1 && c < wmPairs(m).length) return i;
    }
    return { m: 3, f: [1, 1, 2], cs: [false, true, true], sg: [1, 1, 1] };
  },
  scene: (i) => scene2([-1.5, -i.m * WMR(i.m) - 0.3, 13.4, 1.7],
    ...rngList(0, i.m - 1).flatMap((k): El2[] => { const pl = wmPlot(i, k); return [seg([pl.X(0), pl.Y(0)], [pl.X(1), pl.Y(0)], 'fixed', 1), seg([pl.X(0), pl.Y(-1.2)], [pl.X(0), pl.Y(1.2)], 'fixed', 1), plotF(pl, wmU(i, k), 'accent', 2.2, 48), txt([7.6, pl.Y(0)], wmLbl(i, k), 14)]; }),
    txt([2.3, 1.2], '0 → 1 second', 13, 'fixed'), txt([7.6, 1.2], 'q̇_ij = q_{i}u_j − q_{j}u_i', 14)),
  widget: (i) => ({ k: 'pick', options: wmPairs(i.m).map(([a, b]) => scene2([-1.2, -0.7, 1.2, 0.7], txt([0, 0], `q_${a + 1}${b + 1}`, 28))) }),
  truth: (i) => wmMoves(i).map((v, j) => (v ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => {
    const tr = wmSim(i).traj, mv = wmMoves(i);
    return wmPairs(i.m).flatMap(([a, b], j): El2[] => {
      const col = i.m === 3 ? 0 : Math.floor(j / 3), row = i.m === 3 ? j : j % 3;
      const c: V2 = [i.m === 3 ? 11.4 : 10.6 + col * 2.0, -0.2 - row * ((i.m * WMR(i.m)) / 3)], S = 2.2;
      return [poly(tr.map((q): V2 => clP([c[0] - 0.35 + q[a]! * S, c[1] + q[b]! * S])), 'truth', 2), truthText([c[0], c[1] + 0.55], `q_${a + 1}${b + 1}${mv[j] ? ' ✓' : ''}`, 12)];
    });
  },
  hints: (i) => [
    [box([7.6, 1.2], 4.0, 0.6)],
    [note([2.3, 0.6], 'same frequency only', 13)],
    [note([7.6, 0.6], 'needs sin with cos', 13)],
    [note([7.6, 0.05], 'net = loop area', 13), ...rngList(0, i.m - 1).map((k) => note([5.2, wmPlot(i, k).Y(0)], pis(2 * i.f[k]!), 13))],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => { const [a, b] = wmPairs(i.m)[j]!; return i.f[a] !== i.f[b]; }), hint: () => [note([5, 1.5], 'different frequencies average out', 14)] },
    { test: (p, i) => p.some((j) => { const [a, b] = wmPairs(i.m)[j]!; return i.f[a] === i.f[b] && i.cs[a] === i.cs[b]; }), hint: () => [note([5, 1.5], 'same phase: no loop area', 14)] },
    { test: (p, i) => wmMoves(i).some((v, j) => v && !p.includes(j)), hint: () => [note([5, 1.5], 'a missed pair also moves', 14)] },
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
// Five of the eight nested brackets [g_a, [g_b, g_c]] with two inputs: how many distinct directions?
// SB 0..3 are ±A, ±B (A = [g₁,[g₁,g₂]], B = [g₂,[g₁,g₂]]); 4..7 vanish because they contain [g_i, g_i].
const SB = [[1, 1, 2], [1, 2, 1], [2, 1, 2], [2, 2, 1], [1, 1, 1], [1, 2, 2], [2, 1, 1], [2, 2, 2]] as const;
const sbStr = ([a, b, c]: readonly number[]) => `[g_${a},[g_${b},g_${c}]]`;
const sbPos = (k: number): V2 => (k < 3 ? [-2.4 + k * 2.4, 1.0] : [-1.2 + (k - 3) * 2.4, -0.4]);
const sbLbl = (s: number) => (s >= 4 ? '0' : ['A', '−A', 'B', '−B'][s]!);
const sbDirs = (order: readonly number[]) => new Set(order.filter((s) => s < 4).map((s) => s >> 1)).size;
P.push(defineProbe<{ order: number[] }, number>({
  id: 'nonholonomic.second-order-model/distinct-brackets', concept: 'nonholonomic.second-order-model', pattern: 'count',
  prompt: 'How many new directions do these give?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const order = r.shuffle(rngList(0, 7)).slice(0, 5);
      const z = order.filter((s) => s >= 4).length;
      // at least one zero bracket and one non-zero; keep 1 and 2 directions about equally likely
      if (z === 0 || z === 5) continue;
      if (sbDirs(order) === 2 && r() < 0.45) continue;
      return { order };
    }
  },
  scene: ({ order }) => scene2([-4.6, -2.4, 4.6, 2.8],
    ...order.map((s, k) => txt(sbPos(k), sbStr(SB[s]!), 17)),
    txt([0, -1.9], 'ignore signs, zeros', 14, 'fixed'), txt([0, 1.95], 'two inputs, level 3', 14, 'fixed')),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ order }) => sbDirs(order),
  reveal: ({ order }) => order.map((s, k) => truthText(addP(sbPos(k), [0, -0.5]), sbLbl(s), 14)),
  hints: ({ order }) => [
    [box([0, 0.3], 8.0, 2.6)],
    [note([-2.4, -1.4], '[g, g] = 0', 15)],
    order.flatMap((s, k) => (s >= 4 ? [note(addP(sbPos(k), [0, -0.5]), '✗', 16)] : [])),
    [note([2.4, -1.4], '[a,b] = −[b,a]', 15), ...order.flatMap((s, k) => (s === 1 || s === 3 ? [note(addP(sbPos(k), [0, -0.5]), '= −', 14)] : []))],
  ],
  misconceptions: [
    { test: (p, { order }) => { const nz = order.filter((s) => s < 4).length; return nz !== sbDirs(order) && p === nz; }, hint: () => [note([0, 2.5], 'swapping only flips the sign', 14)] },
    { test: (p, { order }) => p === order.length || p === sbDirs(order) + order.filter((s) => s >= 4).length, hint: () => [note([0, 2.5], '[g_i, g_i] = 0', 14)] },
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
/** The area under q₁₂·u₁ (scaled like the q₁₂ plot), split into its positive part and its negative part. */
function drProdFill(f: number): El2[] {
  const N = 160, M = Math.max(...DR_SIM[f]!.traj.map((q) => Math.abs(q[2]!))) || 1;
  const sim = sim5(DR_F[f]!.u1, DR_F[f]!.u2, [0, 0, 0, 0, 0], 400, N);
  const v = sim.traj.map((q, k) => (q[2]! / M) * DR_F[f]!.u1(k / N));
  const part = (sgnP: number, op: number): El2 => poly([DRB.P(0, 0), ...v.map((y, k) => DRB.P(k / N, sgnP > 0 ? Math.max(0, y) : Math.min(0, y))), DRB.P(1, 0)], 'hint', 1, { closed: true, fill: true, opacity: op });
  return [part(1, 0.35), part(-1, 0.15)];
}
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
      [...drProdFill(f), poly(tr.map((q, k): V2 => DRB.P(k / (tr.length - 1), (q[2]! / M) * DR_F[f]!.u1(k / (tr.length - 1)))), 'hint', 2.5, { dash: true }),
        note([10.8, -1.8], drCls(f) === 'back' ? 'net area 0' : drCls(f) === 'up' ? 'net area > 0' : 'net area < 0', 14)],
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
const FMA = mkPlot(0, 1, -1.3, 1.3, 0, 2.2, 7, 2.2), FMB = mkPlot(0, 1, -1.3, 1.3, 0, -1.3, 7, 2.2), FMC = mkPlot(0, 1, -1.3, 1.3, 0, -5.0, 7, 2.2);
/** A wave ±cos or ±sin of 2πk·t. */
interface Wv { k: number; s: number; c: boolean }
const wvF = ({ k, s, c }: Wv): U => (t) => s * (c ? Math.cos : Math.sin)(2 * PI * k * t);
const wvS = ({ k, s, c }: Wv) => `${s < 0 ? '−' : ''}${c ? 'cos' : 'sin'} ${pis(2 * k)}t`;
const fmScene = (A: Wv, B: Wv, extra: El2[] = []) => scene2([-1.6, -5.6, 11.8, 5.6],
  ...axes(FMA, 't', 'q_1', [-1, 1], [1]), plotF(FMA, wvF(A), 'accent', 2.4, 16 * A.k),
  ...axes(FMB, 't', 'u_2', [-1, 1], [1]), plotF(FMB, wvF(B), 'accent', 2.4, 16 * B.k),
  ...axes(FMC, 't', 'q_{1}u_2', [-1, 1], [1]),
  txt([9.9, 3.3], `q_1 = ${wvS(A)}`, 15), txt([9.9, -0.2], `u_2 = ${wvS(B)}`, 15), txt([9.9, 1.55], 'q̇_12 = q_{1}u_2', 17), ...extra);
const fmProd = (A: Wv, B: Wv): U => (t) => wvF(A)(t) * wvF(B)(t);
const COS = (k: number): Wv => ({ k, s: 1, c: true });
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
  scene: ({ k1, k2 }) => fmScene(COS(k1), COS(k2)),
  widget: ({ vals }) => ({ k: 'pick', options: vals.map((v) => waveCard(v, v === 0 ? '0 (drift)' : pis(2 * v))) }),
  truth: ({ k1, k2, vals }) => vals.map((v, j) => (v === Math.abs(k1 - k2) || v === k1 + k2 ? j : -1)).filter((j) => j >= 0),
  reveal: ({ k1, k2 }) => {
    const d = Math.abs(k1 - k2), S = k1 + k2;
    return [plotF(FMC, fmProd(COS(k1), COS(k2)), 'truth', 3, 96),
      plotF(FMC, (t) => 0.5 * Math.cos(2 * PI * d * t), 'truth', 1.6, 48, { dash: true }), plotF(FMC, (t) => 0.5 * Math.cos(2 * PI * S * t), 'truth', 1.6, 96, { dash: true }),
      truthText([9.9, -3.4], `½cos ${pis(2 * d)}t`, 14), truthText([9.9, -4.2], `+ ½cos ${pis(2 * S)}t`, 14),
      truthText([9.9, 0.7], `${pis(2 * d)} and ${pis(2 * S)}`, 16)];
  },
  hints: ({ k1, k2 }) => [
    [box([9.9, 1.55], 3.2, 0.65)],
    [note([9.9, 4.4], 'sum and difference', 14)],
    [note([9.9, 0.7], 'two frequencies', 14), plotF(FMC, fmProd(COS(k1), COS(k2)), 'hint', 2.2, 96, { dash: true })],
    [note([5, -1.85], 'cos a·cos b = ½cos(a−b) + ½cos(a+b)', 14)],
  ],
  misconceptions: [
    { test: (p, { k1, k2, vals }) => p.some((j) => (vals[j] === k1 || vals[j] === k2) && vals[j] !== Math.abs(k1 - k2) && vals[j] !== k1 + k2), hint: () => [note([5, 4.75], 'the product makes new frequencies', 14)] },
    { test: (p) => p.length === 1, hint: () => [note([5, 4.75], 'both sum and difference appear', 14)] },
  ],
}));

// Does q₁₂ drift up, drift down, or come back? (Signs and sin/cos vary; only the average of q₁u₂ decides.)
type FdK = 'up' | 'down' | 'back';
interface FdI { A: Wv; B: Wv; order: FdK[] }
const fdInt = (f: U, N = 400): U => { const ys = [0]; for (let k = 0; k < N; k++) { const t = k / N; ys.push(ys[k]! + (f(t) + 4 * f(t + 0.5 / N) + f(t + 1 / N)) / (6 * N)); } return (t) => ys[Math.round(clamp(t, 0, 1) * N)]!; };
const fdMean = ({ A, B }: FdI) => fdInt(fmProd(A, B))(1);
const fdCls = (i: FdI): FdK => { const m = fdMean(i); return m > 1e-6 ? 'up' : m < -1e-6 ? 'down' : 'back'; };
function fdCard(kind: FdK, i: FdI): Scene2 {
  const p = mkPlot(0, 1, -0.6, 0.6, 0, -1.1, 3, 2.2), F = fdInt(fmProd(i.A, i.B)), tr = fdCls(i);
  const drift: U = (t) => t / 2 + Math.sin(4 * PI * i.A.k * t) / (8 * PI * i.A.k);
  const osc = fdInt(fmProd(COS(i.A.k), COS(i.A.k === i.B.k ? i.A.k + 1 : i.B.k)));
  const M = Math.max(...rngList(0, 40).map((k) => Math.abs(F(k / 40)))) || 1;
  const f: U = kind === tr ? (tr === 'back' ? (t) => (0.45 * F(t)) / M : F)
    : kind === 'back' ? (t) => 3 * osc(t)
    : tr === 'back' ? (kind === 'up' ? drift : (t) => -drift(t))
    : (t) => -F(t);
  return scene2([-0.6, -1.5, 3.6, 1.7], ...axes(p, 't', 'q_12'), plotF(p, f, 'accent', 2.4, 40));
}
P.push(defineProbe<FdI, number>({
  id: 'nonholonomic.frequency-mixing/drift-plot', concept: 'nonholonomic.frequency-mixing', pattern: 'pick-picture',
  prompt: 'Which plot shows q₁₂ over one second?', difficulty: 3,
  generate: (r) => {
    const k1 = r.int(1, 3), k2 = r() < 0.8 ? k1 : r.pick(rngList(1, 3).filter((v) => v !== k1)), c1 = r() < 0.5;
    return { A: { k: k1, s: r.sign(), c: c1 }, B: { k: k2, s: r.sign(), c: r() < 0.6 ? c1 : !c1 }, order: r.shuffle(['up', 'down', 'back'] as FdK[]) };
  },
  scene: ({ A, B }) => fmScene(A, B),
  widget: (i) => ({ k: 'choice', options: i.order.map((o) => fdCard(o, i)) }),
  truth: (i) => i.order.indexOf(fdCls(i)),
  reveal: (i) => {
    const c = fdCls(i), m = fdMean(i);
    return [plotF(FMC, fmProd(i.A, i.B), 'truth', 2.5, 96), seg([FMC.X(0), FMC.Y(m)], [FMC.X(1), FMC.Y(m)], 'truth', 2, true),
      truthText([9.9, -3.9], `average ${n(m, 2)}`, 15), truthText([9.9, 0.7], c === 'up' ? 'drifts up' : c === 'down' ? 'drifts down' : 'returns to 0', 16)];
  },
  hints: (i) => [
    [box([9.9, 1.55], 3.2, 0.65)],
    [note([9.9, 4.4], 'product average?', 14)],
    [note([9.9, 0.7], 'drift needs freq 0', 14)],
    [plotF(FMC, fmProd(i.A, i.B), 'hint', 2.5, 96, { dash: true }), note([9.9, -3.9], 'above or below?', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.A.k === i.B.k && i.A.c === i.B.c && fdCls(i) !== 'back' && i.order[p] !== fdCls(i) && i.order[p] !== 'back', hint: (i) => [note([5, 4.75], i.A.s * i.B.s > 0 ? 'cos² is never negative' : 'a minus flips the drift', 14)] },
    { test: (p, i) => i.A.c !== i.B.c && fdCls(i) !== 'back' && i.order[p] !== fdCls(i) && i.order[p] !== 'back', hint: () => [note([5, 4.75], 'check the product sign', 14)] },
    { test: (p, i) => i.A.k !== i.B.k && i.order[p] !== 'back', hint: () => [note([5, 4.75], 'no zero frequency, no drift', 14)] },
    { test: (p, i) => i.A.k === i.B.k && fdCls(i) === 'back' && i.order[p] !== 'back', hint: () => [note([5, 4.75], 'sin times cos averages zero', 14)] },
    { test: (p, i) => fdCls(i) !== 'back' && i.order[p] === 'back', hint: () => [note([5, 4.75], 'equal frequencies leave a drift', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.algorithm-second-order ═════════════════════════
// Two sinusoids (ω in multiples of π): which pair moves only q₁₂₁ (or only q₁₂₂)? Each card is checked by simulation.
type AsC = readonly [number, number, boolean, boolean];   // [ω₁/π, ω₂/π, u₁ is cos, u₂ is cos]
const asU = (w: number, c: boolean): U => (t) => (c ? Math.cos : Math.sin)(PI * w * t);
const asSim = (p: AsC) => sim5(asU(p[0], p[2]), asU(p[1], p[3]), [0, 0, 0, 0, 0], 400, 40);
const asOk = (p: AsC, tg: 3 | 4) => { const e = asSim(p).end; return Math.abs(e[2]!) < 1e-5 && Math.abs(e[7 - tg]!) < 1e-5 && Math.abs(e[tg]!) > 1e-4; };
const AS_W = [[2, 2], [4, 4], [2, 4], [4, 2], [4, 8], [8, 4], [2, 6], [6, 2], [2, 8], [4, 6]];
const asLbl = (w: number, c: boolean) => `${c ? 'cos' : 'sin'} ${pis(w)}t`;
function pairCard(p: AsC): Scene2 {
  const p1 = mkPlot(0, 1, -1.2, 1.2, 0, 0.35, 3, 1.1), p2 = mkPlot(0, 1, -1.2, 1.2, 0, -1.25, 3, 1.1);
  return scene2([-0.2, -1.55, 3.3, 2.0],
    txt([1.5, 1.7], `u_1 = ${asLbl(p[0], p[2])}`, 13), plotF(p1, asU(p[0], p[2]), 'accent', 2, 12 * p[0]),
    txt([1.5, 0.1], `u_2 = ${asLbl(p[1], p[3])}`, 13), plotF(p2, asU(p[1], p[3]), 'accent', 2, 12 * p[1]));
}
interface PpI { tg: 3 | 4; cards: AsC[] }
const ASP = (k: number) => mkPlot(0, 1, -1.2, 1.2, k === 0 ? -3.6 : 0.6, -4.5, 3, 1.3);
P.push(defineProbe<PpI, number>({
  id: 'nonholonomic.algorithm-second-order/pick-pair', concept: 'nonholonomic.algorithm-second-order', pattern: 'pick-picture',
  prompt: 'Which inputs move only the goal state?', difficulty: 4,
  generate: (r) => {
    const tg = r() < 0.5 ? 3 : 4, a = r.pick([2, 4]);
    // q₁₂₁: u₁ = sin, u₂ = cos with ω₂ = 2ω₁ · q₁₂₂: u₁ = cos, u₂ = sin with ω₁ = 2ω₂.
    const right: AsC = tg === 3 ? [a, 2 * a, false, true] : [2 * a, a, true, false];
    const phase: AsC = [right[0], right[1], !right[2], !right[3]];
    const pool = r.shuffle(AS_W.flatMap(([x, y]) => [[x!, y!, false, true], [x!, y!, true, false]] as AsC[])).filter((c) => !asOk(c, tg) && !(c[0] === phase[0] && c[1] === phase[1] && c[2] === phase[2]));
    return { tg, cards: r.shuffle([right, phase, ...pool.slice(0, 2)]) };
  },
  scene: ({ tg }) => scene2([-4.2, -4.8, 4.2, 2.3],
    txt([0, 1.8], 'cards: u_1 over u_2', 15, 'fixed'),
    txt([-2.2, 0.7], 'q̇_12 = q_{1}u_2', 15), txt([-2.2, -0.1], 'q̇_121 = q_{12}u_1', 15, tg === 3 ? 'accent' : 'given'), txt([-2.2, -0.9], 'q̇_122 = q_{12}u_2', 15, tg === 4 ? 'accent' : 'given'),
    txt([2.2, 0.3], 'stage 3 goal:', 15), txt([2.2, -0.4], `only q_12${tg === 3 ? 1 : 2} drifts`, 15, 'accent')),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map(pairCard) }),
  truth: ({ tg, cards }) => cards.findIndex((c) => asOk(c, tg)),
  reveal: ({ tg, cards }) => {
    const c = cards.find((x) => asOk(x, tg))!, tr = asSim(c).traj;
    const M2 = Math.max(...tr.map((q) => Math.abs(q[2]!))) || 1, MT = Math.max(...tr.map((q) => Math.abs(q[tg]!))) || 1;
    const pl = (k: number, f: (q: number[]) => number, M: number, lab: string): El2[] => {
      const P0 = ASP(k);
      return [seg([P0.X(0), P0.Y(0)], [P0.X(1), P0.Y(0)], 'fixed', 1), poly(tr.map((q, j): V2 => P0.P(j / (tr.length - 1), f(q) / M)), 'truth', 2.5), truthText([P0.X(0.5), -2.95], lab, 13)];
    };
    return [...pl(0, (q) => q[2]!, M2, 'q_12 returns'), ...pl(1, (q) => q[tg]!, MT, `q_12${tg === 3 ? 1 : 2} drifts`),
      truthText([2.2, -1.4], tg === 3 ? 'ω_2 = 2ω_1' : 'ω_1 = 2ω_2', 18)];
  },
  hints: ({ tg }) => [
    [box([-2.2, tg === 3 ? -0.1 : -0.9], 3.2, 0.6)],
    [note([2.2, -1.2], 'q_12: no net drift', 14)],
    [note([2.2, -1.85], 'so ω_1 ≠ ω_2', 14)],
    [note([-2.2, -1.85], tg === 3 ? 'ω_2 − ω_1 − ω_1 = 0' : 'ω_1 − ω_2 − ω_2 = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { tg, cards }) => asOk(cards[p]!, tg === 3 ? 4 : 3), hint: ({ tg }) => [note([0, -2.3], `that one drives q_12${tg === 3 ? 2 : 1}`, 14)] },
    { test: (p, { cards }) => cards[p]![0] === cards[p]![1], hint: () => [note([0, -2.3], 'equal ω makes q_12 drift', 14)] },
    { test: (p, { tg, cards }) => { const c = cards[p]!, w = cards.find((x) => asOk(x, tg))!; return c[0] === w[0] && c[1] === w[1] && !asOk(c, tg); }, hint: () => [note([0, -2.3], 'right ω, wrong sin/cos', 14)] },
    { test: (p, { tg, cards }) => { const c = cards[p]!, w = cards.find((x) => asOk(x, tg))!; return c[0] !== c[1] && !(c[0] === w[0] && c[1] === w[1]) && !asOk(c, tg === 3 ? 4 : 3); }, hint: () => [note([0, -2.3], 'no combination there hits zero', 14)] },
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
  scene: ({ a, d, c }) => scene2([-3.9, -6.2, 8.6, 3.9],
    ...qPanel([0, 0], 3, 1),
    arr(a, addP(a, d), 'accent', 'stage 1'), pt(a, 'given', 7, 'start'),
    txt([6.0, 2.9], 'q̇_12 = q_{1}u_2', 15), txt([6.0, 2.1], 'q̇_121 = q_{12}u_1', 15), txt([6.0, 1.3], 'q̇_122 = q_{12}u_2', 15),
    txt([6.0, 0.1], `q_12 = ${n(c)} at start`, 15, 'accent'), txt([6.0, -0.7], 'constant u, 1 second', 13, 'fixed')),
  widget: (i) => ({ k: 'pick', options: s1Keys(i).map((key) => scene2([-1.2, -0.7, 1.2, 0.7], txt([0, 0], S1N[key]!, 28))) }),
  truth: (i) => { const D = s1Delta(i); return s1Keys(i).map((key, j) => (Math.abs(D[key]!) > 1e-6 ? j : -1)).filter((j) => j >= 0); },
  reveal: (i) => {
    const D = s1Delta(i), K = s1Keys(i), M = Math.max(...D.map(Math.abs)) || 1;
    return [seg([-2.2, -4.9], [7.8, -4.9], 'fixed', 1), truthText([-3.0, -4.2], 'Δ', 18),
      ...D.flatMap((v, k): El2[] => {
        const x = -1.2 + k * 2.0, moved = Math.abs(v) > 1e-6;
        return [moved ? { k: 'bar', x, h: cl((1.1 * v) / M), w: 0.7, y0: -4.9, role: 'truth' } : pt([x, -4.9], 'truth', 5),
          txt([x, -5.75], S1N[k]!, 14, K.includes(k) ? 'given' : 'fixed'), ...(moved ? [truthText([x + 0.75, -4.9 + (v > 0 ? 0.35 : -0.35)], n(v, 2), 11)] : [])];
      })];
  },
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
/** q₃(t) rises evenly from s₃ to s₃ + c; the area under it is how far q₄ moves. */
const CDP = mkPlot(0, 1, -3.5, 3.5, -9.6, -7.3, 3.4, 2.0);
const cdRamp = ({ c, s3 }: CdI, area: boolean): El2[] => [
  ...axes(CDP, 't', 'q_3', [-3, 3], [1]).map((e) => ({ ...e, role: 'hint' as Role })),
  ...(area ? [poly([CDP.P(0, 0), CDP.P(0, s3), CDP.P(1, s3 + c), CDP.P(1, 0)], 'hint', 1, { closed: true, fill: true, opacity: 0.3 }), note([-4.3, -6.3], `area ${n(s3 + c / 2)}`, 14)] : []),
  poly([CDP.P(0, s3), CDP.P(1, s3 + c)], 'hint', 3),
];
const chainBoxes = (vals: (string | null)[], x: number, top: number, gap = 1.25): El2[] => vals.flatMap((v, k): El2[] => {
  const y = top - k * gap;
  return [rect(x - 0.9, y - 0.4, x + 0.9, y + 0.4, k === 1 ? 'accent' : 'given', { width: 1.6 }), txt([x, y], v ?? `q_${k + 1}`, 15, k === 1 ? 'accent' : 'given'),
    ...(k >= 2 ? [arr([x - 1.1, y + gap - 0.3], [x - 1.1, y + 0.3], 'fixed', undefined, 1.6), txt([x - 1.75, y + gap / 2], '×u_1', 12, 'fixed')] : [])];
});
P.push(defineProbe<CdI, V2>({
  id: 'nonholonomic.chained-form/drive-u1', concept: 'nonholonomic.chained-form', pattern: 'place-point',
  prompt: 'Where do (q₃, q₄) end up?', difficulty: 3,
  generate: (r) => ({ c: r.sign() * r.int(1, 2), s3: r.int(-1, 1), s4: r.int(-2, 1) }),
  scene: ({ c, s3, s4 }) => scene2([-10.6, -7.6, 4.9, 4.7],
    ...qPanel([0, 0], 4, 1, 'q_3', 'q_4'), ...[-4, -2, 2, 4].flatMap((k): El2[] => [txt([k, -0.35], n(k), 11, 'fixed'), txt([-0.35, k], n(k), 11, 'fixed')]),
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
    [seg([s3 + c, -4], [s3 + c, 4], 'hint', 2, true), ...cdRamp({ c, s3, s4 }, false)],
    [note([-7.6, -4.35], `q̇_4 = q_3: ${n(s3)} → ${n(s3 + c)}`, 14), ...cdRamp({ c, s3, s4 }, true)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[1] - i.s4) < 0.3 && Math.abs(p[0] - i.s3 - i.c) < 0.3, hint: () => [note([0, 4.4], 'q_4 follows q_3 too', 14)] },
    { test: (p, i) => Math.abs(p[1] - (i.s4 + i.s3 + i.c)) < 0.3 && i.c !== 0, hint: () => [note([0, 4.4], 'q_3 grows during the second', 14)] },
  ],
}));

// Which states end changed? (u₁ drives the chain; u₂ alone only moves q₂, and a full sine wave of u₂ brings it back.)
interface WmI { mode: 'u1' | 'u2' | 'wig'; q2: number; q3: number; b: number }
const WM_NONE = 4;
const wmT = ({ mode, q2, q3 }: WmI) => (mode === 'u2' ? [1] : mode === 'wig' ? [WM_NONE] : [0, ...(q2 !== 0 ? [2] : []), ...(q3 + q2 / 2 !== 0 ? [3] : [])]);
const WMP = mkPlot(0, 1, -0.4, 0.4, -1.6, -4.1, 3.2, 1.3);
const wmQ2 = ({ mode, b }: WmI): U => (t) => (mode === 'u2' ? b * t : (b * (1 - Math.cos(2 * PI * t))) / (2 * PI));
P.push(defineProbe<WmI, number[]>({
  id: 'nonholonomic.chained-form/which-move', concept: 'nonholonomic.chained-form', pattern: 'pick-picture',
  prompt: 'Pick every state that ends changed.', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 40; k++) {
      const x = r(), i: WmI = { mode: x < 0.6 ? 'u1' : x < 0.8 ? 'u2' : 'wig', q2: r.int(-2, 2), q3: r.int(-2, 2), b: r.sign() };
      if (i.mode === 'u1' && i.q2 !== 0 && i.q3 + i.q2 / 2 === 0) continue;
      return i;
    }
    return { mode: 'u1', q2: 1, q3: 0, b: 1 };
  },
  scene: ({ mode, q2, q3, b }) => scene2([-6.2, -4.4, 6.2, 2.6],
    ...[`q_1 = 0`, `q_2 = ${n(q2)}`, `q_3 = ${n(q3)}`, 'q_4 = 0'].flatMap((s, k): El2[] => [rect(-5.6 + k * 3, 0.2, -3.4 + k * 3, 1.2, 'given', { width: 1.6 }), txt([-4.5 + k * 3, 0.7], s, 15)]),
    arr([-0.4, 0.7], [0.4, 0.7], 'fixed', undefined, 1.8), arr([2.6, 0.7], [3.4, 0.7], 'fixed', undefined, 1.8), txt([0, 1.5], '×u_1', 13, 'fixed'), txt([3, 1.5], '×u_1', 13, 'fixed'),
    txt([-3, -0.8], mode === 'u1' ? 'u_1 = 1' : 'u_1 = 0', 18, 'accent'), txt([3, -0.8], mode === 'u1' ? 'u_2 = 0' : mode === 'u2' ? `u_2 = ${b < 0 ? '−' : ''}1` : `u_2 = ${b < 0 ? '−' : ''}sin 2πt`, 18, 'accent'),
    txt([0, -1.8], 'q̇_3 = q_{2}u_1,  q̇_4 = q_{3}u_1', 15), txt([0, 2.25], 'for 1 second', 13, 'fixed')),
  widget: () => ({ k: 'pick', options: [...[1, 2, 3, 4].map((k) => scene2([-1.2, -0.7, 1.2, 0.7], txt([0, 0], `q_${k}`, 28))), scene2([-1.2, -0.7, 1.2, 0.7], txt([0, 0], 'none', 24))] }),
  truth: wmT,
  reveal: (i) => [truthText([0, -2.5], wmT(i)[0] === WM_NONE ? 'none: q_2 returns' : wmT(i).map((k) => `q_${k + 1}`).join(', '), 15),
    ...(i.mode === 'u1' ? [] : [seg([WMP.X(0), WMP.Y(0)], [WMP.X(1), WMP.Y(0)], 'fixed', 1), txt([WMP.X(0) - 0.7, WMP.Y(0)], 'Δq_2', 13, 'truth'), plotF(WMP, wmQ2(i), 'truth', 2.5, 40), truthText([WMP.X(1) + 0.9, WMP.Y(wmQ2(i)(1))], n(wmQ2(i)(1)), 13)])],
  hints: (i) => [
    [box([1.5, 1.5], 4.6, 0.6)],
    [note([-4.5, -1.6], 'u_1 gates the chain', 13)],
    [note([4.5, -1.6], i.mode === 'wig' ? 'check q_2 at end' : `${wmT(i).length} change`, 14)],
    [note([0, -2.5], i.mode === 'u1' ? `q̇_3 = ${n(i.q2)}·1` : i.mode === 'u2' ? `q̇_2 = ${n(i.b)}, q̇_3 = 0` : 'full wave: area 0', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mode !== 'u1' && p.some((j) => j >= 2 && j !== WM_NONE), hint: () => [note([0, 2.25], 'u_1 = 0 freezes the chain', 14)] },
    { test: (p, i) => i.mode === 'wig' && p.includes(1), hint: () => [note([0, 2.25], 'a full sine wave returns', 14)] },
    { test: (p, i) => i.mode === 'u1' && p.includes(1), hint: () => [note([0, 2.25], 'u_2 = 0: q_2 stays', 14)] },
    { test: (p, i) => i.mode !== 'wig' && p.includes(WM_NONE), hint: () => [note([0, 2.25], 'something does change', 14)] },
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

// Which fields does a Goursat row (or both rows together) annihilate?
const GQ = [0.37, 1.21, -0.83, 0.59];
const GF: { rows: string[]; f: (q: number[]) => number[] }[] = [
  { rows: ['1', '0', 'q_2', 'q_3'], f: (q) => [1, 0, q[1]!, q[2]!] },
  { rows: ['0', '1', '0', '0'], f: () => [0, 1, 0, 0] },
  { rows: ['1', '0', 'q_3', 'q_2'], f: (q) => [1, 0, q[2]!, q[1]!] },
  { rows: ['0', '0', '1', '0'], f: () => [0, 0, 1, 0] },
  { rows: ['1', '0', 'q_2', '0'], f: (q) => [1, 0, q[1]!, 0] },
  { rows: ['0', '0', '0', '1'], f: () => [0, 0, 0, 1] },
  { rows: ['q_2', '0', '1', '0'], f: (q) => [q[1]!, 0, 1, 0] },
  { rows: ['1', '2', 'q_2', 'q_3'], f: (q) => [1, 2, q[1]!, q[2]!] },
];
const gRow = (k: number) => { const w = [0, 0, 0, 0]; w[k - 1] = 1; w[0] = -GQ[k - 2]!; return w; };
const gKills1 = (k: number, fi: number) => Math.abs(GF[fi]!.f(GQ).reduce((s, x, j) => s + x * gRow(k)[j]!, 0)) < 1e-9;
/** k = 3 or 4: that one row; k = 0: both rows at once. */
const gKills = (k: number, fi: number) => (k === 0 ? gKills1(3, fi) && gKills1(4, fi) : gKills1(k, fi));
/** The product row · field written out, e.g. "−q_2 + q_2 = 0". */
const gProd = (k: number, fi: number) => {
  const f = GF[fi]!.rows, a = f[0]!, b = f[k - 1]!, q = `q_${k - 1}`;
  const t1 = a === '0' ? '' : a === '1' ? `−${q}` : `−${a}${q}`, t2 = b === '0' ? '' : b;
  const e = [t1, t2].filter(Boolean).join(' + ').replace('+ −', '− ') || '0';
  return `${e}${e === '0' ? '' : gKills1(k, fi) ? ' = 0' : ' ≠ 0'}`;
};
const GL = ['A', 'B', 'C', 'D'];
P.push(defineProbe<{ k: number; fs: number[] }, number[]>({
  id: 'nonholonomic.goursat-duality/annihilated-fields', concept: 'nonholonomic.goursat-duality', pattern: 'pick-picture',
  prompt: 'Pick every field this row annihilates.', difficulty: 3,
  promptFor: ({ k }) => (k === 0 ? 'Pick every field both rows annihilate.' : 'Pick every field this row annihilates.'),
  generate: (r) => {
    const k = r() < 0.4 ? 0 : r.pick([3, 4]);
    for (let t = 0; t < 60; t++) {
      const fs = r.shuffle(rngList(0, GF.length - 1)).slice(0, 4), c = fs.filter((f) => gKills(k, f)).length;
      const half = fs.some((f) => !gKills(0, f) && (gKills1(3, f) || gKills1(4, f)));
      if (c >= 1 && c <= 3 && (k !== 0 || half)) return { k, fs };
    }
    return { k, fs: [0, 2, 3, 6] };
  },
  scene: ({ k }) => scene2([-4, -4.4, 4, 2.4],
    ...(k === 0 ? [txt([0, 1.85], 'dq_3 − q_{2}dq_1', 22, 'accent'), txt([0, 1.15], 'dq_4 − q_{3}dq_1', 22, 'accent')] : [txt([0, 1.5], `dq_${k} − q_{${k - 1}}dq_1`, 28, 'accent')]),
    txt([0, 0.4], k === 0 ? 'both give 0 ?' : 'row · field = 0 ?', 17),
    txt([0, -0.6], 'field = (q̇_1, q̇_2, q̇_3, q̇_4)', 14, 'fixed')),
  widget: ({ fs }) => ({ k: 'pick', options: fs.map((f) => scene2([-1, -1.5, 1, 1.5], { k: 'matrix', at: [-0.45, 1.3], rows: GF[f]!.rows.map((s) => [s]), cell: 24 })) }),
  truth: ({ k, fs }) => fs.map((f, j) => (gKills(k, f) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ k, fs }) => fs.map((f, j) => truthText([0, -1.6 - 0.65 * j], k === 0 ? `${GL[j]}: ${gProd(3, f)};  ${gProd(4, f)}` : `${GL[j]}: ${gProd(k, f)}`, 14)),
  hints: ({ k }) => [
    [box([0, k === 0 ? 1.5 : 1.5], 4.6, k === 0 ? 1.45 : 0.85)],
    [note([0, -1.3], 'multiply, then add', 14)],
    k === 0 ? [{ k: 'matrix', at: [-2.0, -1.55], rows: [['−q_2', '0', '1', '0'], ['−q_3', '0', '0', '1']], cell: 26, role: 'hint' }]
      : [{ k: 'matrix', at: [-2.0, -1.55], rows: [[`−q_${k - 1}`, '0', k === 3 ? '1' : '0', k === 4 ? '1' : '0']], cell: 26, role: 'hint' }],
    [note([0, 2.25], k === 0 ? 'q̇_3 = q_{2}q̇_1, q̇_4 = q_{3}q̇_1' : `needs q̇_${k} = q_{${k - 1}}q̇_1`, 13)],
  ],
  misconceptions: [
    { test: (p, { k, fs }) => k === 0 && p.some((j) => !gKills(0, fs[j]!) && (gKills1(3, fs[j]!) || gKills1(4, fs[j]!))), hint: () => [note([0, -4.1], 'one row is not enough', 14)] },
    { test: (p, { k, fs }) => p.some((j) => !gKills(k, fs[j]!)), hint: () => [note([0, -4.1], 'one pick leaves a non-zero sum', 14)] },
    { test: (p, { k, fs }) => fs.some((f, j) => gKills(k, f) && !p.includes(j)), hint: () => [note([0, -4.1], 'a missed field also gives 0', 14)] },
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
