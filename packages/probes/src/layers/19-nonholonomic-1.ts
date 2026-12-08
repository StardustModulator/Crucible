// Nonholonomic systems, part 1: where nonholonomy comes from, reachable sets, holonomic traps,
// integrating factors, control systems q̇ = Σ gⱼuⱼ, vector fields and their flows, and the Lie
// bracket as the net motion of a small input loop.
// Pictures: cars and unicycles (body + heading), floating astronauts, field arrows, flowed grids,
// four-leg loops. Given rates / fields to watch are violet (accent).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, scramble, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng, type Pose2,
} from '../kit.ts';
import { rk4, angleDiff, wrap } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box = readonly [number, number, number, number];
type F2 = (p: V2) => V2;
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const fv = (v: readonly number[]) => `(${v.map((x) => n(cl(x))).join(', ')})`;
const LET = (k: number) => String.fromCharCode(65 + k);

const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: { closed?: boolean; fill?: boolean; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: { fill?: boolean; width?: number; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const grid = (labels?: number): El2 => ({ k: 'grid', step: 1, role: 'fixed', ...(labels ? { labels } : {}) });
const field = (f: F2, role: Role = 'fixed', ex: { step?: number; scale?: number; region?: Box; opacity?: number; ticks?: boolean } = {}): El2 => ({ k: 'field', f, role, step: 1, ...ex });
const inBox = (p: V2, b: Box, m = 0) => p[0] >= b[0] + m && p[0] <= b[2] - m && p[1] >= b[1] + m && p[1] <= b[3] - m;
/** Arrows of a field at chosen points; length ∝ magnitude, capped at L. */
function quiver(F: F2, pts: readonly V2[], role: Role, L = 0.42, maxMag = 1, width = 1.8): El2[] {
  return pts.flatMap((p): El2[] => {
    const d = F(p), m = lenP(d);
    if (!(m > 1e-9) || !Number.isFinite(m)) return [pt(p, role, 2.5)];
    const s = (L * Math.min(1, m / maxMag)) / m;
    return [arr(p, [p[0] + d[0] * s, p[1] + d[1] * s], role, undefined, width)];
  });
}
const gridPts = (x0: number, x1: number, y0: number, y1: number, step = 1, off = 0): V2[] => {
  const out: V2[] = [];
  for (let x = x0 + off; x <= x1 + 1e-9; x += step) for (let y = y0 + off; y <= y1 + 1e-9; y += step) out.push([x, y]);
  return out;
};
/** Follow ṗ = F(p) for (signed) time T with RK4; returns the path. */
function flow(F: F2, p0: V2, T: number, N = 48): V2[] {
  const h = T / N, out: V2[] = [p0]; let x = [p0[0], p0[1]];
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => { const d = F([y[0]!, y[1]!]); return [d[0], d[1]]; }, 0, x, h); out.push([x[0]!, x[1]!]); }
  return out;
}
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
const flowEnd = (F: F2, p0: V2, T: number) => clP(last(flow(F, p0, T, 80)));
/** Jacobian of a planar field by central differences. */
function jac(F: F2, p: V2): [[number, number], [number, number]] {
  const h = 1e-5, fx1 = F([p[0] + h, p[1]]), fx0 = F([p[0] - h, p[1]]), fy1 = F([p[0], p[1] + h]), fy0 = F([p[0], p[1] - h]);
  return [[(fx1[0] - fx0[0]) / (2 * h), (fy1[0] - fy0[0]) / (2 * h)], [(fx1[1] - fx0[1]) / (2 * h), (fy1[1] - fy0[1]) / (2 * h)]];
}
const mv = (A: [[number, number], [number, number]], v: V2): V2 => [A[0][0] * v[0] + A[0][1] * v[1], A[1][0] * v[0] + A[1][1] * v[1]];
/** Lie bracket [f, g](p) = (∂g/∂q) f − (∂f/∂q) g. */
const br = (f: F2, g: F2, p: V2): V2 => clP(subP(mv(jac(g, p), f(p)), mv(jac(f, p), g(p))));
/** The four-leg loop: ε along g1, g2, −g1, −g2. */
function loop4(g1: F2, g2: F2, q0: V2, eps: number): { legs: V2[][]; end: V2 } {
  const legs: V2[][] = []; let q = q0;
  for (const [g, s] of [[g1, 1], [g2, 1], [g1, -1], [g2, -1]] as [F2, number][]) { const path = flow(g, q, s * eps, 40); legs.push(path); q = last(path); }
  return { legs, end: clP(q) };
}
const circlePts = (c: V2, r: number, N = 64, a0 = 0, a1 = 2 * PI): V2[] => Array.from({ length: N + 1 }, (_, k) => addP(c, mulP(u2(a0 + ((a1 - a0) * k) / N), r)));
/** A point-up arc arrow (turning marker) around c. */
const spinArc = (c: V2, r: number, ccw: boolean, role: Role = 'accent'): El2[] => {
  const a0 = ccw ? -0.6 : 2.4, a1 = ccw ? 2.4 : -0.6, pts = circlePts(c, r, 16, a0, a1);
  return [poly(pts.slice(0, -1), role, 2.2), arr(pts[pts.length - 2]!, last(pts), role, undefined, 2.2)];
};
/** A curved arrow along a circle from angle a0 to a1. */
const arcArrow = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', width = 2.2): El2[] => {
  const pts = circlePts(c, r, 16, a0, a1);
  return [poly(pts.slice(0, -1), role, width), arr(pts[pts.length - 2]!, last(pts), role, undefined, width)];
};
const lineErr = (a: number, b: number) => Math.min(angleDiff(a, b), angleDiff(a, b + PI));

// ── cars ──
const carShape = (L = 1): V2[] => [[-0.5 * L, -0.25 * L], [0.32 * L, -0.25 * L], [0.5 * L, -0.12 * L], [0.5 * L, 0.12 * L], [0.32 * L, 0.25 * L], [-0.5 * L, 0.25 * L]];
const car = (pose: Pose2, role: Role = 'given', L = 1, ex: { dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'body', pose, shape: carShape(L), role, ...ex });
/** Drive a car (unicycle) arc length s with curvature κ from a pose. */
function drive(p: Pose2, s: number, kap: number): Pose2 {
  const dth = kap * s;
  const dx = Math.abs(kap) < 1e-12 ? s : Math.sin(dth) / kap, dy = Math.abs(kap) < 1e-12 ? 0 : (1 - Math.cos(dth)) / kap;
  const c = Math.cos(p.t), sn = Math.sin(p.t);
  return { t: p.t + dth, x: p.x + c * dx - sn * dy, y: p.y + sn * dx + c * dy };
}
const drivePath = (p: Pose2, s: number, kap: number, N = 24): V2[] => Array.from({ length: N + 1 }, (_, k) => { const q = drive(p, (s * k) / N, kap); return [q.x, q.y] as V2; });
const poseCl = (p: Pose2): Pose2 => ({ t: cl(p.t), x: cl(p.x), y: cl(p.y) });
const poseErr = (a: Pose2, b: Pose2) => Math.hypot(a.x - b.x, a.y - b.y) + angleDiff(a.t, b.t);

// ── floating astronaut (front view, zero angular momentum) ──
// Torso at the centre, two arms hanging from the shoulders; arm j is raised by φⱼ (outward).
const AS = { M0: 3, I0: 0.4, m: 1, L: 1.1, sh: [[-0.45, 0.6], [0.45, 0.6]] as V2[] };
const armAng = (j: number, phi: number) => (-90 + (j === 0 ? -(phi + 14) : phi + 14)) * DEG;
const handsOf = (ph: readonly number[]): V2[] => AS.sh.map((s, j) => addP(s, mulP(u2(armAng(j, ph[j]!)), AS.L)));
/** Body turn rate dθ per shape step dφ (degrees), from total angular momentum = 0. */
function bodyRate(ph: readonly number[], dph: readonly number[]): number {
  const H = handsOf(ph), tot = AS.M0 + 2 * AS.m, c: V2 = [(H[0]![0] + H[1]![0]) * AS.m / tot, (H[0]![1] + H[1]![1]) * AS.m / tot];
  let A = AS.I0 + AS.M0 * (c[0] ** 2 + c[1] ** 2), B = 0;
  H.forEach((h, j) => {
    A += AS.m * ((h[0] - c[0]) ** 2 + (h[1] - c[1]) ** 2);
    const a = armAng(j, ph[j]!), sgn = j === 0 ? -1 : 1, dh: V2 = [-AS.L * Math.sin(a) * sgn * DEG, AS.L * Math.cos(a) * sgn * DEG];
    B += AS.m * ((h[0] - c[0]) * dh[1] - (h[1] - c[1]) * dh[0]) * dph[j]!;
  });
  return (-B / A) / DEG;
}
/** Body angle (degrees) along a piecewise-linear loop of arm angles; samples per leg. */
function bodyAlong(corners: readonly (readonly [number, number])[], per = 60): { s: number; th: number }[] {
  let th = 0; const out = [{ s: 0, th: 0 }];
  for (let k = 0; k < corners.length - 1; k++) {
    const a = corners[k]!, b = corners[k + 1]!;
    for (let j = 0; j < per; j++) {
      const m = [a[0] + ((b[0] - a[0]) * (j + 0.5)) / per, a[1] + ((b[1] - a[1]) * (j + 0.5)) / per];
      th += bodyRate(m, [(b[0] - a[0]) / per, (b[1] - a[1]) / per]);
      out.push({ s: k + (j + 1) / per, th });
    }
  }
  return out;
}
const thAt = (tab: { s: number; th: number }[], s: number) => {
  if (s <= 0) return 0;
  if (s >= last(tab).s) return last(tab).th;
  const i = tab.findIndex((e) => e.s >= s), a = tab[i - 1]!, b = tab[i]!;
  return a.th + ((b.th - a.th) * (s - a.s)) / (b.s - a.s);
};
/** Draw the astronaut at centre c, body angle th (rad), arm raise angles (deg), scale k. */
function astro(c: V2, th: number, ph: readonly number[], k = 1, role: Role = 'given', opacity?: number): El2[] {
  const R = (p: V2): V2 => { const q = mulP(p, k); return addP(c, [q[0] * Math.cos(th) - q[1] * Math.sin(th), q[0] * Math.sin(th) + q[1] * Math.cos(th)]); };
  const ex = opacity !== undefined ? { opacity } : {};
  const torso: V2[] = [[-0.4, -0.7], [0.4, -0.7], [0.45, 0.65], [-0.45, 0.65]];
  const H = handsOf(ph);
  return [
    poly(torso.map(R), role, 2.5, { closed: true, ...ex }),
    circ(R([0, 1.0]), 0.32 * k, role, { width: 2.5, ...ex }),
    ...AS.sh.map((s, j) => ({ ...seg(R(s), R(H[j]!), role, 4), ...ex } as El2)),
    ...H.map((h) => ({ ...pt(R(h), role, 5), ...ex } as El2)),
    { ...seg(R([-0.25, -0.7]), R([-0.3, -1.6]), role, 4), ...ex } as El2,
    { ...seg(R([0.25, -0.7]), R([0.3, -1.6]), role, 4), ...ex } as El2,
  ];
}
/** A small shape-space panel: left-arm angle across, right-arm angle up, with the loop drawn. */
function loopPanel(o: V2, size: number, order: 'RL' | 'LR', role: Role = 'accent'): El2[] {
  const sq: V2[] = order === 'RL' ? [[0, 0], [0, 1], [1, 1], [1, 0], [0, 0]] : [[0, 0], [1, 0], [1, 1], [0, 1], [0, 0]];
  const W = (p: V2): V2 => [o[0] + p[0] * size, o[1] + p[1] * size];
  const mid = (a: V2, b: V2): V2 => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
  return [
    arr(W([0, 0]), W([1.3, 0]), 'fixed', undefined, 1.5), arr(W([0, 0]), W([0, 1.3]), 'fixed', undefined, 1.5),
    txt(W([0.65, -0.3]), 'left arm', 13, 'fixed'), txt(W([-0.25, 1.45]), 'right arm', 13, 'fixed'),
    poly(sq.map(W), role, 2.5),
    ...[0, 1, 2, 3].map((k) => arr(W(sq[k]!), W(mid(sq[k]!, sq[k + 1]!)), role, undefined, 2.5)),
    ...[0, 1, 2, 3].map((k) => txt(addP(W(mid(sq[k]!, sq[k + 1]!)), mulP(subP(mid([0.5, 0.5], [0.5, 0.5]), mid(sq[k]!, sq[k + 1]!)), size * 0.35)), String(k + 1), 12, role)),
  ];
}
/** Corner list of arm angles (deg) for a loop: 'RL' raises right first, 'LR' left first. */
const loopCorners = (order: 'RL' | 'LR', amp: number): [number, number][] =>
  order === 'RL' ? [[0, 0], [0, amp], [amp, amp], [amp, 0], [0, 0]] : [[0, 0], [amp, 0], [amp, amp], [0, amp], [0, 0]];

// ═════════════════════════ nonholonomic.nonholonomic-sources ═════════════════════════
type SrcKind = 'rolling' | 'momentum' | 'neither';
const SRC: { name: string; kind: SrcKind; draw: () => El2[] }[] = [
  { name: 'wheelchair', kind: 'rolling', draw: () => [
    seg([-1.5, -1.0], [1.5, -1.0], 'fixed', 2), circ([-0.2, -0.15], 0.85, 'given', { width: 2.5 }),
    ...[0, 1, 2].map((k) => seg(addP([-0.2, -0.15], mulP(u2((k * PI) / 3), 0.85)), addP([-0.2, -0.15], mulP(u2((k * PI) / 3 + PI), 0.85)), 'given', 1.2)),
    circ([0.95, -0.85], 0.15, 'given', { width: 2 }), seg([-0.6, 0.35], [0.85, 0.35], 'given', 3), seg([-0.6, 0.35], [-0.75, 1.2], 'given', 3), seg([0.85, 0.35], [0.95, -0.7], 'given', 2),
    pt([-0.2, -1.0], 'accent', 5)] },
  { name: 'ball in fingers', kind: 'rolling', draw: () => [
    circ([0, 0], 0.65, 'given', { width: 2.5 }), seg([-1.5, 0.9], [-0.58, 0.32], 'given', 9), seg([1.5, 0.9], [0.58, 0.32], 'given', 9), seg([0, -1.5], [0, -0.68], 'given', 9),
    pt([-0.56, 0.33], 'accent', 4), pt([0.56, 0.33], 'accent', 4), pt([0, -0.65], 'accent', 4)] },
  { name: 'rolling coin', kind: 'rolling', draw: () => [
    seg([-1.5, -0.9], [1.5, -0.9], 'fixed', 2), poly(circlePts([0, 0], 1, 40).map((p): V2 => [p[0] * 0.28, p[1] * 0.88 - 0.02]), 'given', 2.5, { closed: true }),
    arr([0.45, -0.5], [1.3, -0.5], 'accent', undefined, 2), pt([0, -0.9], 'accent', 4)] },
  { name: 'floating astronaut', kind: 'momentum', draw: () => [
    ...astro([0, 0.15], 0.3, [70, 120], 0.62), pt([-1.3, 1.2], 'fixed', 2), pt([1.2, -1.0], 'fixed', 2), pt([1.3, 1.1], 'fixed', 2), pt([-1.2, -1.1], 'fixed', 2)] },
  { name: 'diver mid-air', kind: 'momentum', draw: () => [
    poly([[-1.5, -1.0], [-1, -0.9], [-0.5, -1.0], [0, -0.9], [0.5, -1.0], [1, -0.9], [1.5, -1.0]], 'fixed', 2),
    circ([0, 0.2], 0.55, 'given', { width: 3 }), circ([0.5, 0.75], 0.22, 'given', { width: 2.5 }), ...spinArc([0, 0.2], 0.95, false, 'accent')] },
  { name: 'satellite arm', kind: 'momentum', draw: () => [
    poly([[-0.4, -0.4], [0.4, -0.4], [0.4, 0.4], [-0.4, 0.4]], 'given', 2.5, { closed: true }),
    poly([[-1.5, -0.15], [-0.45, -0.15], [-0.45, 0.15], [-1.5, 0.15]], 'given', 1.5, { closed: true }),
    seg([0.4, 0.2], [0.9, 0.8], 'given', 4), seg([0.9, 0.8], [1.4, 0.3], 'given', 4), pt([0.9, 0.8], 'given', 4), pt([1.3, -1.1], 'fixed', 2), pt([-1.2, 1.1], 'fixed', 2)] },
  { name: 'sliding block', kind: 'neither', draw: () => [
    seg([-1.5, -0.6], [1.5, -0.6], 'fixed', 2), poly([[-0.7, -0.6], [0.5, -0.6], [0.5, 0.3], [-0.7, 0.3]], 'given', 2.5, { closed: true }),
    arr([0.6, -0.15], [1.4, -0.15], 'accent', undefined, 2), seg([-1.3, -0.75], [-0.8, -0.75], 'fixed', 1), seg([-0.2, -0.75], [0.3, -0.75], 'fixed', 1)] },
  { name: 'swinging pendulum', kind: 'neither', draw: () => [
    seg([-0.6, 1.2], [0.6, 1.2], 'fixed', 3), seg([0, 1.2], [0.7, -0.5], 'given', 2.5), circ([0.7, -0.5], 0.25, 'given', { fill: true }), pt([0, 1.2], 'given', 4)] },
];
const srcCard = (k: number): Scene2 => scene2([-1.7, -1.9, 1.7, 1.6], ...SRC[k]!.draw(), txt([0, -1.65], SRC[k]!.name, 15));
type SrcAsk = 'rolling' | 'momentum' | 'any';
const srcFits = (ask: SrcAsk, k: number) => (ask === 'any' ? SRC[k]!.kind !== 'neither' : SRC[k]!.kind === ask);
P.push(defineProbe<{ ask: SrcAsk; ids: number[] }, number[]>({
  id: 'nonholonomic.nonholonomic-sources/sort-sources', concept: 'nonholonomic.nonholonomic-sources', pattern: 'pick-picture',
  prompt: 'Pick every case of this kind.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'rolling' ? 'Pick every rolling-without-slipping case.' : ask === 'momentum' ? 'Pick every case held by zero spin.' : 'Pick every source of nonholonomy.'),
  generate: (r) => {
    const ask = r.pick(['rolling', 'momentum', 'any'] as const);
    const by = (kd: SrcKind) => SRC.map((s, k) => (s.kind === kd ? k : -1)).filter((k) => k >= 0);
    const ids = [r.pick(by('rolling')), r.pick(by('momentum')), r.pick(by('neither'))];
    const rest = SRC.map((_, k) => k).filter((k) => !ids.includes(k));
    ids.push(r.pick(rest));
    return { ask, ids: r.shuffle(ids) };
  },
  scene: () => scene2([-6, -3, 6, 3],
    circ([-3.2, 0.2], 1.1, 'given', { width: 2.5 }), seg([-5, -0.9], [-1.4, -0.9], 'fixed', 2), pt([-3.2, -0.9], 'accent', 7),
    txt([-3.2, -1.6], 'contact: v = 0', 16), txt([-3.2, 2.1], 'rolling', 20),
    ...astro([3.2, 0.3], 0, [60, 60], 0.8), txt([3.2, -1.6], 'total L = 0', 16), txt([3.2, 2.1], 'floating', 20)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map(srcCard) }),
  truth: ({ ask, ids }) => ids.map((k, i) => (srcFits(ask, k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ask, ids }) => [txt([0, -2.55], ids.map((k, i) => (srcFits(ask, k) ? LET(i) : '')).filter(Boolean).join(' · '), 26, 'truth')],
  hints: ({ ask, ids }) => {
    const nFit = ids.filter((k) => srcFits(ask, k)).length, other = ids.findIndex((k) => SRC[k]!.kind === 'neither');
    return [
      [ask === 'momentum' ? box([3.2, 0.3], 3.4, 4.2) : ask === 'rolling' ? box([-3.2, 0.3], 3.4, 4.2) : box([0, 0.3], 11, 4.2)],
      [note([0, 1.2], ask === 'momentum' ? 'nothing to push' : ask === 'rolling' ? 'touching, no slip' : 'roll or float', 15)],
      [note([0, -2.55], `${nFit} of 4 fit`, 18)],
      [note([0, 0.4], `${LET(other)}: free sliding`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => SRC[ids[i]!]!.kind === 'neither'), hint: () => [note([0, -0.4], 'slipping or swinging: holonomic', 14)] },
  ],
}));

// Astronaut with zero spin waves her arms through a loop: what does her body angle do?
type GraphK = 'net' | 'back' | 'flat' | 'spin';
const AG_MINI: Box = [-0.6, -3.2, 5.6, 3.2];
function bodyGraph(kind: GraphK, tab: { s: number; th: number }[], sc: number): El2[] {
  const net = last(tab).th, f = (t: number) => {
    if (kind === 'flat') return 0;
    if (kind === 'net') return thAt(tab, t);
    if (kind === 'back') return thAt(tab, t) - (net * Math.min(t, 4)) / 4;
    return t <= 4 ? thAt(tab, t) : net + ((net / 4) * (t - 4)) * 2;
  };
  const pts = Array.from({ length: 51 }, (_, k): V2 => { const t = (5 * k) / 50; return [t, Math.max(-3, Math.min(3, f(t) * sc))]; });
  return [arr([0, 0], [5.3, 0], 'fixed', undefined, 1.5), arr([0, -3], [0, 3], 'fixed', undefined, 1.5), txt([5.2, -0.4], 't', 13, 'fixed'), txt([-0.35, 2.8], 'θ', 13, 'fixed'),
    seg([4, -3], [4, 3], 'fixed', 1, true), txt([4.6, 2.7], 'arms rest', 11, 'fixed'), poly(pts, 'given', 2.5)];
}
P.push(defineProbe<{ order: 'RL' | 'LR'; amp: number; opts: GraphK[] }, number>({
  id: 'nonholonomic.nonholonomic-sources/astronaut-turn', concept: 'nonholonomic.nonholonomic-sources', pattern: 'pick-picture',
  prompt: 'Which graph shows her body angle?', difficulty: 3,
  generate: (r) => ({ order: r.pick(['RL', 'LR'] as const), amp: r.pick([90, 120]), opts: r.shuffle(['net', 'back', 'flat', 'spin'] as GraphK[]) }),
  scene: ({ order, amp }) => scene2([-6.5, -3.2, 6.5, 3.4],
    ...astro([-3.2, 0.2], 0, [0, 0], 1.05), ...arcArrow([-3.2 - 0.45 * 1.05, 0.6 * 1.05 + 0.2], 1.25, -105 * DEG, -190 * DEG),
    ...arcArrow([-3.2 + 0.45 * 1.05, 0.6 * 1.05 + 0.2], 1.25, -75 * DEG, 10 * DEG), txt([-3.2, 2.7], 'no spin, L = 0', 16),
    ...loopPanel([1.6, -1.6], 2.6, order), txt([3, 2.7], 'arm loop', 18)),
  widget: ({ order, amp, opts }) => {
    const tab = bodyAlong(loopCorners(order, amp)), sc = 2.4 / Math.max(...tab.map((e) => Math.abs(e.th)));
    return { k: 'choice', options: opts.map((o) => scene2(AG_MINI, ...bodyGraph(o, tab, sc))) };
  },
  truth: ({ opts }) => opts.indexOf('net'),
  reveal: ({ order, amp }) => {
    const net = Math.round(last(bodyAlong(loopCorners(order, amp))).th);
    return [...astro([-3.2, 0.2], net * DEG, [0, 0], 1.05, 'truth', 0.8), txt([-3.2, -2.6], `net ${n(net)}°`, 20, 'truth')];
  },
  hints: ({ order }) => [
    [ring([-3.2, 0.3], 1.5), note([-3.2, -2.3], 'L stays 0', 15)],
    [...spinArc([-3.2, 0.2], 1.9, order === 'LR', 'hint'), note([-0.4, 2.1], 'body turns opposite', 13)],
    [note([3, -2.6], 'loop ≠ back-and-forth', 14)],
    [note([-3.2, -2.85], 'then holds still', 14)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'flat', hint: () => [note([0, -2.9], 'arms push the body', 14)] },
    { test: (p, { opts }) => opts[p] === 'back', hint: () => [note([0, -2.9], 'a loop leaves a net turn', 14)] },
    { test: (p, { opts }) => opts[p] === 'spin', hint: () => [note([0, -2.9], 'L = 0: no spin after', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.reachable-set ═════════════════════════
type Fam = 'line' | 'circle' | 'ray' | 'parab' | 'hyp';
const FAMF: Record<Fam, { f: (q0: V2) => F2; t: string }> = {
  line: { f: () => (): V2 => [1, 0.5], t: 'f = (1, 0.5)' },
  circle: { f: () => ([x, y]) => [-y, x], t: 'f = (−y, x)' },
  ray: { f: () => ([x, y]) => [x, y], t: 'f = (x, y)' },
  parab: { f: () => ([x]) => [1, x], t: 'f = (1, x)' },
  hyp: { f: () => ([x, y]) => [x, -y], t: 'f = (x, −y)' },
};
const RS_V: Box = [-4.5, -4.5, 4.5, 4.5];
/** The integral curve of family `fam` through q0 (clipped to the box). */
function famCurve(fam: Fam | 'tangent' | 'plane', q0: V2, b: Box = RS_V): V2[] {
  const N = 80, keep = (ps: V2[]) => ps.filter((p) => inBox(p, b));
  switch (fam) {
    case 'line': { const d = unitP([1, 0.5]); return keep(Array.from({ length: N + 1 }, (_, k) => addP(q0, mulP(d, -9 + (18 * k) / N)))); }
    case 'circle': return circlePts([0, 0], lenP(q0), N);
    case 'ray': { const d = unitP(q0); return keep(Array.from({ length: N + 1 }, (_, k) => mulP(d, 0.05 + (8 * k) / N))); }
    case 'parab': return keep(Array.from({ length: N + 1 }, (_, k) => { const x = -4.5 + (9 * k) / N; return [x, q0[1] + (x * x - q0[0] * q0[0]) / 2] as V2; }));
    case 'hyp': { const c = q0[0] * q0[1], sx = Math.sign(q0[0]) || 1; return keep(Array.from({ length: N + 1 }, (_, k) => { const x = sx * (0.2 + (4.3 * k) / N); return [x, c / x] as V2; })); }
    case 'tangent': return [];
    case 'plane': return [];
  }
}
function rsCard(kind: Fam | 'tangent' | 'plane', q0: V2, F: F2): Scene2 {
  const els: El2[] = [{ k: 'grid', step: 1, role: 'fixed', opacity: 0.4 }];
  if (kind === 'plane') els.push(poly([[-4.4, -4.4], [4.4, -4.4], [4.4, 4.4], [-4.4, 4.4]], 'given', 1, { closed: true, fill: true, opacity: 0.35 }));
  else if (kind === 'tangent') { const d = unitP(F(q0)); els.push(seg(addP(q0, mulP(d, -12)), addP(q0, mulP(d, 12)), 'given', 5)); }
  else els.push(poly(famCurve(kind, q0), 'given', 5, kind === 'circle' ? { closed: true } : {}));
  els.push(pt(q0, 'accent', 8));
  return { dim: 2, view: RS_V, els: kind === 'tangent' ? els.map((e) => (e.k === 'segment' ? { ...e, a: clipTo(e.a, q0), b: clipTo(e.b, q0) } : e)) : els };
}
/** Pull a far endpoint of a line through q0 back inside the view. */
function clipTo(p: V2, q0: V2): V2 {
  let t = 1; const d = subP(p, q0);
  for (const [lo, hi, i] of [[RS_V[0], RS_V[2], 0], [RS_V[1], RS_V[3], 1]] as const) {
    if (q0[i] + d[i] * t > hi) t = (hi - q0[i]) / d[i]; if (q0[i] + d[i] * t < lo) t = (lo - q0[i]) / d[i];
  }
  return addP(q0, mulP(d, t));
}
interface RsI { fam: Fam; q0: V2; opts: (Fam | 'tangent' | 'plane')[] }
P.push(defineProbe<RsI, number>({
  id: 'nonholonomic.reachable-set/shade-reach', concept: 'nonholonomic.reachable-set', pattern: 'pick-picture',
  prompt: 'Which set can the dot reach?', difficulty: 2,
  generate: (r) => {
    const fam = r.pick(['line', 'circle', 'ray', 'parab', 'hyp'] as Fam[]);
    const q0: V2 = fam === 'parab' ? [r.pick([-1, 1]), r.pick([-1, 0, 1])] : fam === 'line' ? [r.int(-1, 1), r.int(-1, 1)] : [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])];
    const others = r.shuffle((['circle', 'ray', 'parab', 'line', 'hyp'] as Fam[]).filter((f) => f !== fam)).slice(0, 1);
    const opts = r.shuffle([fam, 'tangent', 'plane', ...others] as (Fam | 'tangent' | 'plane')[]);
    return { fam, q0, opts };
  },
  scene: ({ fam, q0 }) => scene2([-6.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.6 },
    field(FAMF[fam].f(q0), 'given', { scale: 0.35, region: [-4.5, -4.5, 4.5, 4.5] }), pt(q0, 'accent', 9, 'q₀'),
    txt([-5.5, 3.6], FAMF[fam].t, 18), txt([-5.5, 2.8], 'u = ±any', 15), txt([-5.5, 2.1], 'q̇ = f u', 15)),
  widget: ({ fam, q0, opts }) => ({ k: 'choice', options: opts.map((o) => rsCard(o, q0, FAMF[fam].f(q0))) }),
  truth: ({ fam, opts }) => opts.indexOf(fam),
  reveal: ({ fam, q0 }) => [poly(famCurve(fam, q0), 'truth', 5, fam === 'circle' ? { closed: true } : {})],
  hints: ({ fam, q0 }) => {
    const F = FAMF[fam].f(q0), d = mulP(unitP(F(q0)), 1.1);
    const fw = flow(F, q0, 0.5).filter((p) => inBox(p, RS_V)), bw = flow(F, q0, -0.5).filter((p) => inBox(p, RS_V));
    return [
      [ring(q0, 0.5)],
      [nudge(q0, addP(q0, d)), nudge(q0, subP(q0, d)), note([-5.5, 1.2], 'either way', 14)],
      [note([-5.5, 0.4], 'only along arrows', 14)],
      [poly(fw, 'hint', 4), poly(bw, 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'tangent', hint: () => [note([-5.5, -1.0], 'arrows turn as it moves', 14)] },
    { test: (p, { opts }) => opts[p] === 'plane', hint: () => [note([-5.5, -1.0], 'one field: one curve', 14)] },
  ],
}));

// Two fields, four targets: how many targets can the start reach?
type Sys2 = 'xy' | 'rot2' | 'horiz' | 'shear' | 'rotrad';
const SYS2: Record<Sys2, { g1: F2; g2: F2; t1: string; t2: string; on: (q0: V2, q: V2) => boolean }> = {
  xy: { g1: () => [1, 0], g2: () => [0, 1], t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, 1)', on: () => true },
  rot2: { g1: ([x, y]) => [-y, x], g2: ([x, y]) => [y / 2, -x / 2], t1: 'g₁ = (−y, x)', t2: 'g₂ = (y, −x)/2', on: (q0, q) => Math.abs(lenP(q) - lenP(q0)) < 1e-6 },
  horiz: { g1: () => [1, 0], g2: ([, y]) => [-(1 + y * y) / 4, 0], t1: 'g₁ = (1, 0)', t2: 'g₂ = (−1−y², 0)/4', on: (q0, q) => Math.abs(q[1] - q0[1]) < 1e-6 },
  shear: { g1: () => [1, 0], g2: ([x]) => [0, x], t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, x)', on: () => true },
  rotrad: { g1: ([x, y]) => [-y, x], g2: ([x, y]) => [x, y], t1: 'g₁ = (−y, x)', t2: 'g₂ = (x, y)', on: () => true },
};
interface Rs2I { sys: Sys2; q0: V2; tg: V2[] }
const RS2_V: Box = [-7.5, -4.5, 4.5, 4.5];
P.push(defineProbe<Rs2I, number>({
  id: 'nonholonomic.reachable-set/count-targets', concept: 'nonholonomic.reachable-set', pattern: 'count',
  prompt: 'How many targets can q₀ reach?', difficulty: 3,
  generate: (r) => {
    const sys = r.pick(['xy', 'rot2', 'horiz', 'shear', 'rotrad', 'rot2', 'horiz'] as Sys2[]);
    const q0: V2 = sys === 'rot2' ? r.pick([[2, 0], [0, 2], [-2, 0], [0, -2]] as V2[]) : sys === 'rotrad' ? [r.pick([-2, 2]), r.pick([-1, 1])] : [r.int(-2, 1), r.int(-2, 2)];
    const tg: V2[] = [];
    const nOn = r.int(1, 2);
    for (let tries = 0; tries < 400 && tg.length < 4; tries++) {
      let q: V2;
      if (tg.length < nOn) {
        if (sys === 'rot2') { const a = r.pick([45, 90, 135, 180, 225, 270, 315]) * DEG; q = clP(mulP(u2(Math.atan2(q0[1], q0[0]) + a), 2)); }
        else if (sys === 'horiz') q = [q0[0] + r.pick([-3, -2, 2, 3]), q0[1]];
        else q = [r.int(-4, 3), r.int(-3, 3)];
      } else q = [r.int(-4, 3), r.int(-3, 3)];
      if (!inBox(q, [-4.2, -3.6, 3.8, 3.8]) || dst(q, q0) < 1.2 || lenP(q) < 0.5 || tg.some((t) => dst(t, q) < 1.2)) continue;
      if (tg.length >= nOn && (sys === 'rot2' || sys === 'horiz') && SYS2[sys].on(q0, q)) continue;
      tg.push(q);
    }
    return { sys, q0, tg: r.shuffle(tg) };
  },
  scene: ({ sys, q0, tg }) => scene2(RS2_V, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
    field(SYS2[sys].g1, 'given', { scale: 0.35, region: [-4.5, -4.5, 4.5, 4.5], opacity: 0.75 }),
    ...quiver(SYS2[sys].g2, gridPts(-4, 4, -4, 4, 1, 0.5), 'accent', 0.38, 1.2),
    pt(q0, 'given', 9, 'q₀'), ...tg.map((q, k) => pt(q, 'fixed', 8, LET(k))),
    txt([-6, 3.6], SYS2[sys].t1, 16), txt([-6, 2.8], SYS2[sys].t2, 16, 'accent'), txt([-6, 2.0], 'u₁, u₂ any', 15)),
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ sys, q0, tg }) => tg.filter((q) => SYS2[sys].on(q0, q)).length,
  reveal: ({ sys, q0, tg }) => [
    ...(sys === 'rot2' ? [circ([0, 0], lenP(q0), 'truth', { width: 3 })] : sys === 'horiz' ? [seg([-4.5, q0[1]], [4.5, q0[1]], 'truth', 3)] : [poly([[-4.4, -4.4], [4.4, -4.4], [4.4, 4.4], [-4.4, 4.4]], 'truth', 1, { closed: true, fill: true, opacity: 0.15 })]),
    ...tg.filter((q) => SYS2[sys].on(q0, q)).map((q) => truthPoint(q)),
  ],
  hints: ({ sys, q0 }) => {
    const a = SYS2[sys].g1(q0), b = SYS2[sys].g2(q0), indep = Math.abs(a[0] * b[1] - a[1] * b[0]) > 1e-6;
    return [
      [ring(q0, 0.5)],
      [nudge(q0, addP(q0, mulP(unitP(a), 1))), nudge(q0, addP(q0, mulP(unitP(b), 1)))],
      [note([-6, 1.0], indep || sys === 'shear' ? 'two directions here' : 'both point alike', 14)],
      [note([-6, 0.2], sys === 'shear' ? 'move off x = 0 first' : indep ? 'combine both moves' : 'stuck on curve', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { tg }) => p === tg.length, hint: () => [note([-6, -1.0], 'check both arrows agree?', 14)] },
    { test: (p, { sys, q0, tg }) => p < tg.filter((q) => SYS2[sys].on(q0, q)).length, hint: () => [note([-6, -1.0], 'mix the two fields', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.holonomic-confines ═════════════════════════
type HF = 'circ' | 'ell' | 'par' | 'lin';
const HFAM: Record<HF, { h: (p: V2) => number; t: string; levels: number[]; curve: (c: number) => V2[]; inside: (c: number) => V2[] }> = {
  circ: { h: ([x, y]) => x * x + y * y, t: 'h = x² + y²', levels: [1, 2.25, 4, 6.25, 9],
    curve: (c) => circlePts([0, 0], Math.sqrt(c), 64), inside: (c) => circlePts([0, 0], Math.sqrt(c), 64) },
  ell: { h: ([x, y]) => (x * x) / 4 + y * y, t: 'h = x²/4 + y²', levels: [1, 2.25, 4],
    curve: (c) => circlePts([0, 0], 1, 64).map(([x, y]): V2 => [2 * Math.sqrt(c) * x, Math.sqrt(c) * y]), inside: (c) => circlePts([0, 0], 1, 64).map(([x, y]): V2 => [2 * Math.sqrt(c) * x, Math.sqrt(c) * y]) },
  par: { h: ([x, y]) => y - (x * x) / 4, t: 'h = y − x²/4', levels: [-2, -1, 0, 1, 2],
    curve: (c) => Array.from({ length: 41 }, (_, k): V2 => { const x = -4.4 + (8.8 * k) / 40; return [x, c + (x * x) / 4]; }).filter((p) => p[1] <= 4.4),
    inside: (c) => { const top = Array.from({ length: 41 }, (_, k): V2 => { const x = -4.4 + (8.8 * k) / 40; return [x, Math.min(4.4, c + (x * x) / 4)]; }); return [[-4.4, -4.4], ...top, [4.4, -4.4]]; } },
  lin: { h: ([x, y]) => x - y, t: 'h = x − y', levels: [-2, -1, 0, 1, 2],
    curve: (c) => [[Math.max(-4.4, -4.4 + c), Math.max(-4.4, -4.4 + c) - c], [Math.min(4.4, 4.4 + c), Math.min(4.4, 4.4 + c) - c]],
    inside: (c) => [[-4.4 + c, -4.4], [4.4, -4.4], [4.4, 4.4 - c]].map((p): V2 => [Math.max(-4.4, Math.min(4.4, p[0]!)), Math.max(-4.4, Math.min(4.4, p[1]!))]) },
};
const contourEls = (f: HF, role: Role = 'fixed', labels = true): El2[] => HFAM[f].levels.flatMap((c): El2[] => {
  const pts = HFAM[f].curve(c), lab = pts[Math.floor(pts.length * (f === 'circ' || f === 'ell' ? 0.12 : 0.88))]!;
  return [poly(pts, role, 1.5, f === 'circ' || f === 'ell' ? { closed: true } : {}), ...(labels ? [txt(addP(lab, [0.25, 0.25]), n(c), 12, 'fixed')] : [])];
});
/** A start point on level c of family f. */
function startOn(r: Rng, f: HF, c: number): V2 {
  if (f === 'circ') { const a = r.pick([30, 60, 120, 150, 210, 240, 300, 330]) * DEG; return clP(mulP(u2(a), Math.sqrt(c))); }
  if (f === 'ell') { const a = r.pick([40, 140, 220, 320]) * DEG; return clP([2 * Math.sqrt(c) * Math.cos(a), Math.sqrt(c) * Math.sin(a)]); }
  if (f === 'par') { const x = r.pick([-2, 2, -3, 3].filter((x) => c + (x * x) / 4 <= 4)); return [x, c + (x * x) / 4]; }
  const x = r.pick([-1, 1, 2, -2].filter((x) => Math.abs(x - c) <= 3.5)); return [x, x - c];
}
type HCard = 'own' | 'inside' | 'plane' | 'next';
interface HcI { f: HF; c: number; q0: V2; next: number; opts: HCard[] }
const HC_V: Box = [-4.5, -4.5, 4.5, 4.5];
function hcCard(o: HCard, { f, c, q0, next }: HcI): Scene2 {
  const closed = f === 'circ' || f === 'ell';
  const shape: El2 = o === 'plane' ? poly([[-4.4, -4.4], [4.4, -4.4], [4.4, 4.4], [-4.4, 4.4]], 'given', 1, { closed: true, fill: true, opacity: 0.35 })
    : o === 'inside' ? poly(HFAM[f].inside(c), 'given', 1, { closed: true, fill: true, opacity: 0.35 })
    : poly(HFAM[f].curve(o === 'own' ? c : next), 'given', 5, closed ? { closed: true } : {});
  return scene2(HC_V, ...contourEls(f, 'fixed', false).map((e) => ({ ...e, opacity: 0.35 })), shape, pt(q0, 'accent', 8));
}
P.push(defineProbe<HcI, number>({
  id: 'nonholonomic.holonomic-confines/shade-level', concept: 'nonholonomic.holonomic-confines', pattern: 'pick-picture',
  prompt: 'Where can an h-keeping motion go?', difficulty: 2,
  generate: (r) => {
    const f = r.pick(['circ', 'ell', 'par', 'lin'] as HF[]), L = HFAM[f].levels;
    const ci = r.int(f === 'circ' ? 1 : 0, L.length - 2), c = L[ci]!, q0 = startOn(r, f, c);
    return { f, c, q0, next: L[ci + 1]!, opts: r.shuffle(['own', 'inside', 'plane', 'next'] as HCard[]) };
  },
  scene: ({ f, q0 }) => scene2([-8, -4.5, 4.5, 4.5], ...contourEls(f), pt(q0, 'accent', 9, 'q₀'),
    txt([-6.2, 3.3], HFAM[f].t, 20), txt([-6.2, 2.3], '∇h · q̇ = 0', 18), txt([-6.2, 1.5], 'every instant', 14)),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => hcCard(o, i)) }),
  truth: ({ opts }) => opts.indexOf('own'),
  reveal: ({ f, c }) => [poly(HFAM[f].curve(c), 'truth', 5, f === 'circ' || f === 'ell' ? { closed: true } : {}), truthText([-6.2, -3], `h = ${n(c)} only`, 18)],
  hints: ({ f, c, q0 }) => {
    const g = jac(([x, y]) => [HFAM[f].h([x, y]), 0], q0), grad: V2 = [g[0][0], g[0][1]], tan = mulP(unitP(perpP(grad)), 1.2);
    return [
      [ring(q0, 0.5), note([-6.2, 0.5], `h(q₀) = ${n(c)}`, 15)],
      [nudge(q0, addP(q0, tan)), nudge(q0, subP(q0, tan)), note([-6.2, -0.3], 'along the contour', 14)],
      [note([-6.2, -1.1], 'h never changes', 14)],
      [poly(flow((p) => { const G = jac(([x, y]) => [HFAM[f].h([x, y]), 0], p); return unitP(perpP([G[0][0], G[0][1]])); }, q0, 1.2).filter((p) => inBox(p, HC_V)), 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'inside', hint: () => [note([-6.2, -2], 'h = q₀’s value, not less', 14)] },
    { test: (p, { opts }) => opts[p] === 'plane', hint: () => [note([-6.2, -2], 'changing h is forbidden', 14)] },
    { test: (p, { opts }) => opts[p] === 'next', hint: () => [note([-6.2, -2], 'the contour through q₀', 14)] },
  ],
}));

// Move the start to another contour: where can the motion now cross the dashed axis?
interface HmI { f: HF; c0: number; c1: number; q0: V2; q1: V2 }
const hmCross = ({ f, c1 }: { f: HF; c1: number }): V2 =>
  f === 'circ' ? [cl(Math.sqrt(c1)), 0] : f === 'ell' ? [0, cl(Math.sqrt(c1))] : f === 'par' ? [0, c1] : [c1, 0];
const hmAxis = (f: HF): [V2, V2] => (f === 'circ' ? [[0, 0], [4.4, 0]] : f === 'ell' ? [[0, 0], [0, 4.4]] : f === 'par' ? [[0, -4.4], [0, 4.4]] : [[-4.4, 0], [4.4, 0]]);
P.push(defineProbe<HmI, V2>({
  id: 'nonholonomic.holonomic-confines/move-start', concept: 'nonholonomic.holonomic-confines', pattern: 'place-point',
  prompt: 'From the new start, where does it cross?', difficulty: 3,
  generate: (r) => {
    const f = r.pick(['circ', 'ell', 'par', 'lin'] as HF[]);
    const L = f === 'ell' ? [1, 2.25] : f === 'circ' ? [1, 2.25, 4, 6.25] : HFAM[f].levels;
    const [c0, c1] = r.shuffle([...L]).slice(0, 2) as [number, number];
    let q1 = startOn(r, f, c1);
    for (let k = 0; k < 10 && dst(q1, hmCross({ f, c1 })) < 1; k++) q1 = startOn(r, f, c1);
    return { f, c0, c1, q0: startOn(r, f, c0), q1 };
  },
  scene: ({ f, q0, q1 }) => { const [a, b] = hmAxis(f); return scene2([-8, -4.5, 4.5, 4.5], ...contourEls(f), seg(a, b, 'accent', 3, true),
    pt(q0, 'fixed', 7, 'old start'), seg(q0, q1, 'fixed', 1.5, true), pt(q1, 'given', 9, 'new q₁'),
    txt([-6.2, 3.3], HFAM[f].t, 20), txt([-6.2, 2.3], 'h kept fixed', 16), txt([-6.2, 1.5], 'cross dashed line', 14, 'accent')); },
  widget: () => ({ k: 'point', start: [-3.6, -3.6], snap: 0.1 }),
  tolerance: 0.25,
  truth: hmCross,
  reveal: ({ f, c1 }) => [poly(HFAM[f].curve(c1), 'truth', 3.5, f === 'circ' || f === 'ell' ? { closed: true } : {}), truthPoint(hmCross({ f, c1 }), `h = ${n(c1)}`)],
  hints: ({ f, c1, q1 }) => {
    const hx = (p: V2): V2 => { const G = jac(([x, y]) => [HFAM[f].h([x, y]), 0], p); return unitP(perpP([G[0][0], G[0][1]])); };
    const t = hmCross({ f, c1 }), toward = dotP(hx(q1), subP(t, q1)) > 0 ? 1 : -1;
    return [
      [ring(q1, 0.5)],
      [note([-6.2, 0.5], `h(q₁) = ${n(c1)}`, 15)],
      [nudge(q1, addP(q1, mulP(hx(q1), 1.2 * toward))), note([-6.2, -0.3], 'follow its contour', 14)],
      [poly(flow((p) => mulP(hx(p), toward), q1, 0.5 * dst(q1, t) + 0.6).filter((p) => inBox(p, HC_V)), 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, { f, c0 }) => dst(p, hmCross({ f, c1: c0 })) < 0.25, hint: () => [note([-6.2, -2], 'new start, new level', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.parking-car-intro ═════════════════════════
const PK = { R: 2, a: Math.acos(0.75), L: 2 };
type Mv = 'FL' | 'FR' | 'BS';
const MV_T: Record<Mv, string> = { FL: 'fwd, steer left', FR: 'fwd, steer right', BS: 'back straight' };
const mvDo = (p: Pose2, m: Mv) => (m === 'BS' ? drive(p, -2 * PK.R * Math.sin(PK.a), 0) : drive(p, PK.R * PK.a, (m === 'FL' ? 1 : -1) / PK.R));
const mvPath = (p: Pose2, m: Mv) => (m === 'BS' ? drivePath(p, -2 * PK.R * Math.sin(PK.a), 0, 4) : drivePath(p, PK.R * PK.a, (m === 'FL' ? 1 : -1) / PK.R));
interface PkI { side: 1 | -1; shown: Mv[] }
const pkStart = (side: number): Pose2 => ({ t: 0, x: 0, y: -side });
const pkRun = (i: PkI, order: number[]) => { let p = pkStart(i.side); const paths: V2[][] = []; for (const k of order) { paths.push(mvPath(p, i.shown[k]!)); p = mvDo(p, i.shown[k]!); } return { end: p, paths }; };
const pkOk = (i: PkI, order: number[]) => { const e = pkRun(i, order).end; return Math.hypot(e.x, e.y) < 0.15 && angleDiff(e.t, 0) < 5 * DEG; };
P.push(defineProbe<PkI, number[]>({
  id: 'nonholonomic.parking-car-intro/order-moves', concept: 'nonholonomic.parking-car-intro', pattern: 'order-steps',
  prompt: 'Order the moves to reach the dashed spot.', difficulty: 3,
  generate: (r) => {
    const side = r.sign();
    let shown = r.shuffle(['FL', 'FR', 'BS'] as Mv[]);
    for (let k = 0; k < 12 && pkOk({ side, shown }, [0, 1, 2]); k++) shown = r.shuffle([...shown]);
    if (pkOk({ side, shown }, [0, 1, 2])) shown = ['BS', 'FR', 'FL'].map((m) => (side > 0 ? m : m === 'FL' ? 'FR' : m === 'FR' ? 'FL' : m)) as Mv[];
    return { side, shown };
  },
  scene: ({ side }) => scene2([-3.6, -2.9, 5, 2.9],
    seg([-3.6, side * 0.85], [5, side * 0.85], 'fixed', 4), txt([-2.6, side * 1.2], 'curb', 14, 'fixed'),
    car({ t: 0, x: 0, y: 0 }, 'given', PK.L, { dash: true }), txt([-1.5, 0], 'goal', 13, 'fixed'),
    car(pkStart(side), 'accent', PK.L), arr([1.1, -side], [1.8, -side], 'accent', undefined, 2),
    seg([-1.15, 0], [-1.15, -side], 'fixed', 1.5), txt([-2.2, -side * 0.5], '1 width', 13, 'fixed'),
    txt([0, -side * 2.4], 'no sliding sideways', 15)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((m) => MV_T[m]) }),
  truth: (i) => { const want: Mv[] = i.side > 0 ? ['FL', 'FR', 'BS'] : ['FR', 'FL', 'BS']; return want.map((m) => i.shown.indexOf(m)); },
  judge: (p, i) => { const e = pkRun(i, p).end, err = Math.hypot(e.x, e.y) + angleDiff(e.t, 0); return { ok: pkOk(i, p), err }; },
  reveal: (i) => { const want: Mv[] = i.side > 0 ? ['FL', 'FR', 'BS'] : ['FR', 'FL', 'BS']; const { paths } = pkRun(i, want.map((m) => i.shown.indexOf(m)));
    let p = pkStart(i.side); const ghosts = want.map((m) => { p = mvDo(p, m); return car(p, 'truth', PK.L, { opacity: 0.35 }); });
    return [...paths.map((ps) => poly(ps, 'truth', 3)), ...ghosts.slice(0, 2), car({ t: 0, x: 0, y: 0 }, 'truth', PK.L)]; },
  hints: ({ side }) => {
    const s = pkStart(side), m1: Mv = side > 0 ? 'FL' : 'FR';
    return [
      [ring([0, 0], 1.2), note([2.8, side * 0.2], 'same heading', 14)],
      [nudge([2.2, -side], [2.2, 0], 'need sideways'), note([2.8, -side * 2.2], 'arcs, not slides', 14)],
      [note([-3.2, -side * 2.4], 'two opposite arcs', 14)],
      [poly(mvPath(s, m1), 'hint', 4), note([1.6, -side * 1.7], side > 0 ? 'first: toward curb' : 'first: toward curb', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const e = pkRun(i, p).end; return Math.abs(e.y + 2 * i.side) < 0.2 && angleDiff(e.t, 0) < 0.1; }, hint: () => [note([0, 2.8], 'that shifts the wrong way', 14)] },
    { test: (p, i) => angleDiff(pkRun(i, p).end.t, 0) < 0.1 && !pkOk(i, p), hint: () => [note([0, 2.8], 'straight leg at heading zero', 14)] },
  ],
}));

// Ghost poses a vehicle reached: how many of (x, y, θ) can never change?
type Veh = 'car' | 'straight' | 'spin' | 'locked';
const VEH: Record<Veh, { t: string; keep: number }> = {
  car: { t: 'drive + steer', keep: 0 }, straight: { t: 'drive, no steering', keep: 2 }, spin: { t: 'spin in place', keep: 2 }, locked: { t: 'steering wheel locked', keep: 2 },
};
const VEH_V: Box = [-6.5, -4, 6.5, 4];
interface VhI { veh: Veh; p0: Pose2; ghosts: Pose2[] }
P.push(defineProbe<VhI, number>({
  id: 'nonholonomic.parking-car-intro/count-invariants', concept: 'nonholonomic.parking-car-intro', pattern: 'count',
  prompt: 'How many of x, y, θ stay fixed?', difficulty: 3,
  generate: (r) => {
    const veh = r.pick(['car', 'car', 'car', 'straight', 'spin', 'locked'] as Veh[]);
    const p0: Pose2 = { t: r.pick([0, 30, 60, 90, 135]) * DEG, x: r.pick([-1, 0, 1]), y: r.pick([-1, 0]) };
    const ghosts: Pose2[] = [];
    for (let tries = 0; tries < 300 && ghosts.length < 7; tries++) {
      let p = p0;
      if (veh === 'car') for (let k = 0; k < 3; k++) p = drive(p, r.uniform(-2.5, 2.5), r.uniform(-0.9, 0.9));
      else if (veh === 'straight') p = drive(p, r.uniform(-4, 4), 0);
      else if (veh === 'spin') p = { ...p, t: p.t + r.uniform(-PI, PI) };
      else p = drive(p, r.uniform(-7, 7), 0.5);
      p = poseCl(p);
      if (!inBox([p.x, p.y], [-5.2, -3.3, 5.2, 3.3]) || ghosts.some((g) => (veh === 'spin' ? angleDiff(g.t, p.t) < 0.4 : Math.hypot(g.x - p.x, g.y - p.y) < (veh === 'straight' ? 1.3 : 0.8)))) continue;
      ghosts.push(p);
    }
    return { veh, p0, ghosts };
  },
  scene: ({ veh, p0, ghosts }) => scene2(VEH_V, { k: 'grid', step: 1, role: 'fixed', opacity: 0.4 },
    ...ghosts.map((g) => car(g, 'given', 1.2, { opacity: 0.35 })), car(p0, 'accent', 1.2),
    txt([0, 3.6], VEH[veh].t, 20), txt([-4.8, -3.6], 'q = (x, y, θ)', 15)),
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ veh }) => VEH[veh].keep,
  reveal: ({ veh, p0 }) => [
    truthText([0, -3.5], veh === 'car' ? 'none: any pose' : veh === 'straight' ? 'θ and side offset' : veh === 'spin' ? 'x and y' : 'circle centre (x, y)', 18),
    ...(veh === 'locked' ? [circ(addP([p0.x, p0.y], mulP(perpP(u2(p0.t)), 2)), 2, 'truth', { width: 2.5 })] : veh === 'straight' ? [seg(addP([p0.x, p0.y], mulP(u2(p0.t), -8)), addP([p0.x, p0.y], mulP(u2(p0.t), 8)), 'truth', 2.5)] : []),
  ],
  hints: ({ veh, p0, ghosts }) => [
    [ring([p0.x, p0.y], 0.9)],
    [note([4.6, -3.6], 'compare the ghosts', 14)],
    [note([-4.8, 2.6], veh === 'car' ? 'headings all differ?' : veh === 'spin' ? 'positions all differ?' : 'headings all differ?', 14)],
    [seg([p0.x, p0.y], [ghosts[0]!.x, ghosts[0]!.y], 'hint', 2, true), note([ghosts[0]!.x, ghosts[0]!.y + 0.8], `Δθ = ${n(Math.round(wrap(ghosts[0]!.t - p0.t) / DEG))}°`, 13)],
  ],
  misconceptions: [
    { test: (p, { veh }) => veh === 'car' && p > 0, hint: () => [note([0, -2.9], 'no slide ≠ stuck', 14)] },
    { test: (p, { veh }) => veh !== 'car' && p === 0, hint: () => [note([0, -2.9], 'some coordinate never changes', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.integrating-factor ═════════════════════════
type LFam = 'rays' | 'circles' | 'hypXY' | 'hypD' | 'lin12' | 'lin21';
const LF_V: Box = [-4.2, -4.2, 4.2, 4.2];
function lfam(f: LFam): El2[] {
  const keep = (ps: V2[]) => ps.filter((p) => inBox(p, LF_V));
  const W = (ps: V2[]): El2 => poly(keep(ps), 'given', 2);
  switch (f) {
    case 'rays': return Array.from({ length: 8 }, (_, k) => seg(mulP(u2((k * PI) / 4), 0.15), mulP(u2((k * PI) / 4), (k % 2 ? 5.9 : 4.2)), 'given', 2)).map((e) => (e.k === 'segment' ? { ...e, b: clipLF(e.b) } : e));
    case 'circles': return [1, 2, 3, 4].map((r) => poly(circlePts([0, 0], r, 48), 'given', 2, { closed: true }));
    case 'hypXY': return [1, 3, -1, -3].flatMap((c) => [1, -1].map((s) => W(Array.from({ length: 31 }, (_, k): V2 => { const x = s * (Math.abs(c) / 4.2 + ((4.2 - Math.abs(c) / 4.2) * k) / 30); return [x, c / x]; }))));
    case 'hypD': return [1, 4, -1, -4].flatMap((c) => [1, -1].map((s) => W(Array.from({ length: 31 }, (_, k): V2 => { const t = -2.4 + (4.8 * k) / 30, a = Math.sqrt(Math.abs(c)); return c > 0 ? [s * a * Math.cosh(t), a * Math.sinh(t)] : [a * Math.sinh(t), s * a * Math.cosh(t)]; }))));
    case 'lin12': return [-6, -3, 0, 3, 6].map((c) => W(Array.from({ length: 21 }, (_, k): V2 => { const s = -8 + (16 * k) / 20; return [c / 5 + 2 * s / Math.sqrt(5), (2 * c) / 5 - s / Math.sqrt(5)]; })));
    case 'lin21': return [-6, -3, 0, 3, 6].map((c) => W(Array.from({ length: 21 }, (_, k): V2 => { const s = -8 + (16 * k) / 20; return [(2 * c) / 5 + s / Math.sqrt(5), -c / 5 + 2 * s / Math.sqrt(5)]; })));
  }
}
function clipLF(p: V2): V2 { const m = Math.max(Math.abs(p[0]), Math.abs(p[1])) / 4.1; return m > 1 ? mulP(p, 1 / m) : p; }
const ROWS_IF: { t: string; w: F2; lev: LFam; perp: LFam }[] = [
  { t: 'ω = (y, −x)', w: ([x, y]) => [y, -x], lev: 'rays', perp: 'circles' },
  { t: 'ω = (x, y)', w: ([x, y]) => [x, y], lev: 'circles', perp: 'rays' },
  { t: 'ω = (y, x)', w: ([x, y]) => [y, x], lev: 'hypXY', perp: 'hypD' },
  { t: 'ω = (x, −y)', w: ([x, y]) => [x, -y], lev: 'hypD', perp: 'hypXY' },
  { t: 'ω = (1, 2)', w: () => [1, 2], lev: 'lin12', perp: 'lin21' },
];
interface IfI { row: number; opts: LFam[]; p: V2 }
P.push(defineProbe<IfI, number>({
  id: 'nonholonomic.integrating-factor/level-curves', concept: 'nonholonomic.integrating-factor', pattern: 'pick-picture',
  prompt: 'Which curves are the level sets of h?', difficulty: 3,
  generate: (r) => {
    const row = r.int(0, ROWS_IF.length - 1), R = ROWS_IF[row]!;
    const others = r.shuffle((['rays', 'circles', 'hypXY', 'hypD', 'lin12', 'lin21'] as LFam[]).filter((f) => f !== R.lev && f !== R.perp)).slice(0, 2);
    return { row, opts: r.shuffle([R.lev, R.perp, ...others]), p: r.pick([[2, 1], [1, 2], [-2, 1], [2, -1]] as V2[]) };
  },
  scene: ({ row }) => scene2([-9, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.4 },
    field(ROWS_IF[row]!.w, 'accent', { scale: 0.3, region: [-4.2, -4.2, 4.2, 4.2] }),
    txt([-6.7, 3.2], ROWS_IF[row]!.t, 22, 'accent'), txt([-6.7, 2.1], 'ω · q̇ = 0', 18), txt([-6.7, 1.1], 'αω = ∇h', 22)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2(LF_V, ...lfam(o))) }),
  truth: ({ row, opts }) => opts.indexOf(ROWS_IF[row]!.lev),
  reveal: ({ row }) => [...lfam(ROWS_IF[row]!.lev).map((e) => ({ ...e, role: 'truth' as Role })), truthText([-6.7, -1], 'h along q̇', 18)],
  hints: ({ row, p }) => {
    const w = ROWS_IF[row]!.w, d = mulP(unitP(perpP(w(p))), 1.1), al: F2 = (q) => perpP(w(q));
    return [
      [ring(p, 0.5), arr(p, addP(p, mulP(unitP(w(p)), 1)), 'hint', 'ω')],
      [nudge(p, addP(p, d)), nudge(p, subP(p, d)), note([-6.7, 0], 'allowed: ⟂ ω', 15)],
      [field(al, 'hint', { ticks: true, region: [-4, -4, 4, 4], opacity: 0.8 }), note([-6.7, -1], 'h fixed this way', 14)],
      [poly([...flow((q) => unitP(al(q)), p, 1.6).reverse(), ...flow((q) => unitP(al(q)), p, -1.6)].filter((q) => inBox(q, LF_V)), 'hint', 4)],
    ];
  },
  misconceptions: [{ test: (p, { row, opts }) => opts[p] === ROWS_IF[row]!.perp, hint: () => [note([-6.7, -2.2], 'those follow ω; h runs ⟂', 14)] }],
}));

// Scale the row by a factor: does the allowed direction change?
const ROWS_SC: { t: string; w: F2 }[] = [
  { t: '(y, −x)', w: ([x, y]) => [y, -x] }, { t: '(1, x)', w: ([x]) => [1, x] }, { t: '(x, y)', w: ([x, y]) => [x, y] },
  { t: '(2, 1)', w: () => [2, 1] }, { t: '(y, 1)', w: ([, y]) => [y, 1] }, { t: '(1, −y)', w: ([, y]) => [1, -y] },
];
const SCALES: { t: string; a: (p: V2) => number }[] = [
  { t: '3ω', a: () => 3 }, { t: '−2ω', a: () => -2 }, { t: 'ω/2', a: () => 0.5 }, { t: '(1 + x²)ω', a: ([x]) => 1 + x * x },
];
interface ScI { row: number; sc: number; a: V2 }
const scPerp = ({ row, a }: ScI): V2 => unitP(perpP(ROWS_SC[row]!.w(a)));
P.push(defineProbe<ScI, V2>({
  id: 'nonholonomic.integrating-factor/scaled-row', concept: 'nonholonomic.integrating-factor', pattern: 'place-point',
  prompt: 'Aim the allowed direction for the scaled row.', difficulty: 2,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const i = { row: r.int(0, ROWS_SC.length - 1), sc: r.int(0, SCALES.length - 1), a: [r.int(-2, 2), r.int(-2, 2)] as V2 };
      const w = ROWS_SC[i.row]!.w(i.a), m = lenP(w), u = scPerp(i);
      if (k < 200 && (m < 1 || m > 3 || lineErr(Math.atan2(u[1], u[0]), -PI / 4) < 25 * DEG)) continue;
      return i;
    }
  },
  scene: ({ row, sc, a }) => {
    const w = ROWS_SC[row]!.w(a), s = SCALES[sc]!.a(a), ws = mulP(w, s), L = Math.min(2.6, lenP(ws));
    return scene2([-5, -4.5, 5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
      field(ROWS_SC[row]!.w, 'fixed', { scale: 0.3, opacity: 0.3 }),
      arr(a, addP(a, w), 'given', 'ω', 3), arr(a, addP(a, mulP(unitP(ws), L)), 'accent', SCALES[sc]!.t, 3), pt(a, 'given', 7),
      txt([-3.4, 4.0], `ω = ${ROWS_SC[row]!.t}`, 18), txt([2.6, 4.0], `new row ${SCALES[sc]!.t}`, 18, 'accent'));
  },
  widget: (i) => { const w = unitP(ROWS_SC[i.row]!.w(i.a)), c = Math.cos(40 * DEG), s = Math.sin(40 * DEG); return { k: 'point', start: addP(i.a, mulP([w[0] * c - w[1] * s, w[0] * s + w[1] * c], 2)), snap: 0.1, through: i.a }; },
  truth: (i) => clP(addP(i.a, mulP(scPerp(i), 2))),
  judge: (p, i) => { const d = subP(p, i.a), u = scPerp(i); if (lenP(d) < 0.3) return { ok: false, err: 1 }; const e = lineErr(Math.atan2(d[1], d[0]), Math.atan2(u[1], u[0])); return { ok: e <= 8 * DEG, err: e }; },
  reveal: (i) => { const u = scPerp(i); return [seg(addP(i.a, mulP(u, -3)), addP(i.a, mulP(u, 3)), 'truth', 3), truthText(addP(i.a, mulP(u, 3.2)), 'unchanged', 15)]; },
  hints: (i) => {
    const w = ROWS_SC[i.row]!.w(i.a), ang = Math.atan2(w[1], w[0]);
    return [
      [ring(i.a, 0.45)],
      [note([0, -3.4], 'αω · q̇ = α(ω · q̇)', 16)],
      [note([0, -4.0], 'zero when ω · q̇ = 0', 14)],
      arcArrow(i.a, 0.9, ang, ang + PI / 2, 'hint'),
    ];
  },
  misconceptions: [
    { test: (p, i) => { const d = subP(p, i.a), w = ROWS_SC[i.row]!.w(i.a); return lenP(d) > 0.3 && lineErr(Math.atan2(d[1], d[0]), Math.atan2(w[1], w[0])) < 10 * DEG; }, hint: () => [note([0, 3.3], 'allowed means ω · q̇ = 0', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.integrating-factor-test ═════════════════════════
interface Alpha { t: string; a: (p: V2) => number }
const IFT_ROWS: { t: string; w: F2; al: Alpha[] }[] = [
  { t: 'ω = (y, −x)', w: ([x, y]) => [y, -x], al: [
    { t: 'α = 1/(x² + y²)', a: ([x, y]) => 1 / (x * x + y * y) }, { t: 'α = 1/x²', a: ([x]) => 1 / (x * x) }, { t: 'α = 1/y²', a: ([, y]) => 1 / (y * y) },
    { t: 'α = 1', a: () => 1 }, { t: 'α = x', a: ([x]) => x }, { t: 'α = y', a: ([, y]) => y }, { t: 'α = x² + y²', a: ([x, y]) => x * x + y * y }] },
  { t: 'ω = (1, x)', w: ([x]) => [1, x], al: [
    { t: 'α = 1/x', a: ([x]) => 1 / x }, { t: 'α = e^y', a: ([, y]) => Math.exp(y) },
    { t: 'α = 1', a: () => 1 }, { t: 'α = x', a: ([x]) => x }, { t: 'α = y', a: ([, y]) => y }, { t: 'α = 1/x²', a: ([x]) => 1 / (x * x) }] },
  { t: 'ω = (y, x)', w: ([x, y]) => [y, x], al: [
    { t: 'α = 1', a: () => 1 }, { t: 'α = x y', a: ([x, y]) => x * y }, { t: 'α = 2', a: () => 2 },
    { t: 'α = x', a: ([x]) => x }, { t: 'α = y', a: ([, y]) => y }, { t: 'α = x²', a: ([x]) => x * x }] },
  { t: 'ω = (2y, x)', w: ([x, y]) => [2 * y, x], al: [
    { t: 'α = x', a: ([x]) => x }, { t: 'α = 2x', a: ([x]) => 2 * x },
    { t: 'α = 1', a: () => 1 }, { t: 'α = y', a: ([, y]) => y }, { t: 'α = x²', a: ([x]) => x * x }, { t: 'α = 1/x', a: ([x]) => 1 / x }] },
];
/** ∂(αω₂)/∂x − ∂(αω₁)/∂y at p. */
const curlGap = (w: F2, a: (p: V2) => number, p: V2) => { const J = jac((q) => mulP(w(q), a(q)), p); return J[1][0] - J[0][1]; };
const passes = (w: F2, a: (p: V2) => number) => ([[0.7, 1.3], [-1.1, 0.6], [1.6, -0.9], [-0.8, -1.7]] as V2[]).every((p) => Math.abs(curlGap(w, a, p)) < 1e-4);
interface IftI { row: number; ids: number[] }
P.push(defineProbe<IftI, number[]>({
  id: 'nonholonomic.integrating-factor-test/pick-factors', concept: 'nonholonomic.integrating-factor-test', pattern: 'pick-picture',
  prompt: 'Pick every α that passes the test.', difficulty: 3,
  generate: (r) => {
    const row = r.int(0, IFT_ROWS.length - 1), R = IFT_ROWS[row]!;
    const good = R.al.map((_, k) => k).filter((k) => passes(R.w, R.al[k]!.a)), bad = R.al.map((_, k) => k).filter((k) => !passes(R.w, R.al[k]!.a));
    const ng = r.int(1, Math.min(2, good.length));
    return { row, ids: r.shuffle([...r.shuffle([...good]).slice(0, ng), ...r.shuffle([...bad]).slice(0, 4 - ng)]) };
  },
  scene: ({ row }) => scene2([-9, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.4 },
    field(IFT_ROWS[row]!.w, 'accent', { scale: 0.3, region: [-4.2, -4.2, 4.2, 4.2] }),
    txt([-6.7, 3.2], IFT_ROWS[row]!.t, 22, 'accent'), txt([-6.7, 1.9], '∂_y(αω_1) = ∂_x(αω_2) ?', 18)),
  widget: ({ row, ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-2.5, -1.2, 2.5, 1.2], txt([0, 0], IFT_ROWS[row]!.al[k]!.t, 26))) }),
  truth: ({ row, ids }) => ids.map((k, i) => (passes(IFT_ROWS[row]!.w, IFT_ROWS[row]!.al[k]!.a) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ row, ids }) => [truthText([-6.7, -2.5], ids.map((k, i) => (passes(IFT_ROWS[row]!.w, IFT_ROWS[row]!.al[k]!.a) ? LET(i) : '')).filter(Boolean).join(' · '), 26)],
  hints: ({ row, ids }) => {
    const R = IFT_ROWS[row]!, nOk = ids.filter((k) => passes(R.w, R.al[k]!.a)).length, bad = ids.findIndex((k) => !passes(R.w, R.al[k]!.a));
    const g1 = curlGap(R.w, R.al[ids[bad]!]!.a, [1, 1]);
    return [
      [box([-6.7, 1.9], 4.6, 0.9)],
      [note([-6.7, 0.9], 'multiply, then differentiate', 13)],
      [note([-6.7, 0.1], `${nOk} of 4 pass`, 16)],
      [note([-6.7, -0.8], `${LET(bad)} at (1, 1): gap ${n(cl(g1))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { row, ids }) => p.some((i) => IFT_ROWS[row]!.al[ids[i]!]!.t === 'α = 1' && !passes(IFT_ROWS[row]!.w, () => 1)), hint: () => [note([-6.7, -1.8], 'α = 1: the row itself fails', 14)] },
  ],
}));

// Set the cross-partial mismatch at a marked point.
const GAP_COMBOS: { row: string; al: string; aw: string; w: F2; a: (p: V2) => number; noZeroX?: boolean }[] = [
  { row: '(y, −x)', al: '1', aw: '(y, −x)', w: ([x, y]) => [y, -x], a: () => 1 },
  { row: '(y, −x)', al: 'x', aw: '(xy, −x²)', w: ([x, y]) => [y, -x], a: ([x]) => x },
  { row: '(y, −x)', al: 'y', aw: '(y², −xy)', w: ([x, y]) => [y, -x], a: ([, y]) => y },
  { row: '(y, −x)', al: '1/x²', aw: '(y/x², −1/x)', w: ([x, y]) => [y, -x], a: ([x]) => 1 / (x * x), noZeroX: true },
  { row: '(1, x)', al: '1', aw: '(1, x)', w: ([x]) => [1, x], a: () => 1 },
  { row: '(1, x)', al: 'x', aw: '(x, x²)', w: ([x]) => [1, x], a: ([x]) => x },
  { row: '(1, x)', al: 'y', aw: '(y, xy)', w: ([x]) => [1, x], a: ([, y]) => y },
  { row: '(1, x)', al: '1/x', aw: '(1/x, 1)', w: ([x]) => [1, x], a: ([x]) => 1 / x, noZeroX: true },
  { row: '(2y, x)', al: '1', aw: '(2y, x)', w: ([x, y]) => [2 * y, x], a: () => 1 },
  { row: '(2y, x)', al: 'y', aw: '(2y², xy)', w: ([x, y]) => [2 * y, x], a: ([, y]) => y },
  { row: '(2y, x)', al: 'x', aw: '(2xy, x²)', w: ([x, y]) => [2 * y, x], a: ([x]) => x },
  { row: '(y, x)', al: 'x', aw: '(xy, x²)', w: ([x, y]) => [y, x], a: ([x]) => x },
  { row: '(y, x)', al: 'y', aw: '(y², xy)', w: ([x, y]) => [y, x], a: ([, y]) => y },
];
interface GapI { c: number; p: V2 }
const gapOf = ({ c, p }: GapI) => cl(curlGap(GAP_COMBOS[c]!.w, GAP_COMBOS[c]!.a, p));
const partials = ({ c, p }: GapI) => { const C = GAP_COMBOS[c]!, J = jac((q) => mulP(C.w(q), C.a(q)), p); return { dy1: cl(J[0][1]), dx2: cl(J[1][0]) }; };
P.push(defineProbe<GapI, number>({
  id: 'nonholonomic.integrating-factor-test/set-gap', concept: 'nonholonomic.integrating-factor-test', pattern: 'set-value',
  prompt: 'Set ∂_x(αω_2) − ∂_y(αω_1) at the dot.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const c = r.int(0, GAP_COMBOS.length - 1), p: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (GAP_COMBOS[c]!.noZeroX && p[0] === 0) continue;
      const g = gapOf({ c, p });
      if (k < 300 && (Math.abs(g) > 6 || Math.abs(g - Math.round(g * 2) / 2) > 1e-4)) continue;
      return { c, p };
    }
  },
  scene: ({ c, p }) => scene2([-9.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.4, labels: 2 },
    field((q) => { const C = GAP_COMBOS[c]!, v = mulP(C.w(q), C.a(q)); return Number.isFinite(v[0]) && Number.isFinite(v[1]) ? v : [0, 0]; }, 'accent', { scale: 0.2, region: [-4.2, -4.2, 4.2, 4.2], opacity: 0.6 }),
    pt(p, 'given', 9, `(${n(p[0])}, ${n(p[1])})`),
    txt([-7, 3.4], `ω = ${GAP_COMBOS[c]!.row}`, 20), txt([-7, 2.5], `α = ${GAP_COMBOS[c]!.al}`, 20, 'accent'),
    txt([-7, 1.2], '∂_x(αω_2) − ∂_y(αω_1)', 18)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: -6, display: 'slider' }),
  truth: gapOf,
  reveal: (i) => { const { dy1, dx2 } = partials(i); return [truthText([-7, -2.2], `${n(dx2)} − ${n(dy1)} = ${n(gapOf(i))}`, 20), truthText([-7, -3.1], gapOf(i) === 0 ? 'test passes' : 'test fails', 16)]; },
  hints: (i) => {
    const { dy1, dx2 } = partials(i);
    return [
      [ring(i.p, 0.45), box([-7, 2.5], 3.2, 0.8)],
      [note([-7, 0.3], `αω = ${GAP_COMBOS[i.c]!.aw}`, 18)],
      [note([-7, -0.6], gapOf(i) === 0 ? 'both partials agree?' : gapOf(i) > 0 ? 'answer > 0' : 'answer < 0', 15)],
      [note([-7, -1.4], `∂_x(αω_2) = ${n(dx2)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, i) => gapOf(i) !== 0 && Math.abs(v + gapOf(i)) < 0.01, hint: () => [note([-7, -3.8], 'order: ∂_x(αω_2) first', 14)] },
    { test: (v, i) => { const C = GAP_COMBOS[i.c]!, g0 = cl(curlGap(C.w, () => 1, i.p)); return g0 !== gapOf(i) && Math.abs(v - g0) < 0.01; }, hint: () => [note([-7, -3.8], 'multiply by α first', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.partially-holonomic ═════════════════════════
const W2S: { v: string; idx: 0 | 1 | 2; base: [number, number, number] }[] = [
  { v: 'y', idx: 0, base: [0, 0, 1] }, { v: 'x', idx: 2, base: [0, 1, 0] }, { v: 'z', idx: 0, base: [0, 1, 0] },
];
interface PhI { w2: number; h: [number, number, number]; c: number }
const coefTerm = (k: number, v: string) => (k === 1 ? v : k === -1 ? `−${v}` : `${n(k)}${v}`);
function entry(cnst: number, k: number, v: string): string {
  if (k === 0) return n(cnst);
  if (cnst === 0) return coefTerm(k, v);
  return `${n(cnst)} ${k < 0 ? '−' : '+'} ${coefTerm(Math.abs(k), v)}`;
}
const w2Row = (i: PhI): string[] => { const S = W2S[i.w2]!; return [0, 1, 2].map((j) => (j === S.idx ? S.v : n(S.base[j]!))); };
const w1Row = (i: PhI): string[] => { const S = W2S[i.w2]!; return [0, 1, 2].map((j) => (j === S.idx ? entry(i.h[j]! - i.c * S.base[j]!, -i.c, S.v) : n(i.h[j]! - i.c * S.base[j]!))); };
P.push(defineProbe<PhI, number>({
  id: 'nonholonomic.partially-holonomic/mix-rows', concept: 'nonholonomic.partially-holonomic', pattern: 'place-point',
  prompt: 'Which c makes ω₁ + cω₂ a gradient?', difficulty: 3,
  generate: (r) => {
    const w2 = r.int(0, 2), c = r.sign() * r.int(1, 3);
    let h: [number, number, number] = [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)];
    if (h.every((x) => x === 0)) h = [1, 1, 0];
    return { w2, h, c };
  },
  scene: (i) => scene2([-4.8, -2.2, 4.8, 5.4],
    { k: 'numberline', from: -4, to: 4, step: 1, role: 'fixed' }, txt([0, 0.9], 'c', 18),
    txt([-3.3, 4.8], 'ω₁ =', 20), { k: 'matrix', at: [-2.5, 5.0], rows: [w1Row(i)], cell: 34 },
    txt([-3.3, 3.5], 'ω₂ =', 20, 'accent'), { k: 'matrix', at: [-2.5, 3.7], rows: [w2Row(i)], cell: 34, role: 'accent' },
    txt([-1.5, 1.9], 'q = (x, y, z)', 15, 'fixed'), txt([2.6, 1.9], 'ω₁ + c ω₂ = ∇h', 18)),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 1, start: 0, display: 'numberline' }),
  truth: ({ c }) => c,
  reveal: (i) => [truthPoint([i.c, 0], `c = ${n(i.c)}`), truthText([0, -1.6], `∇h = (${i.h.map(n).join(', ')})`, 18)],
  hints: (i) => {
    const S = W2S[i.w2]!;
    return [
      [note([3.9, 4.8], `${S.v}-terms`, 15), box([0, 4.8], 6.8, 0.9)],
      [note([3.9, 3.5], `cancel the ${S.v}`, 15)],
      [bracket(i.c > 0 ? 1 : -4, i.c > 0 ? 4 : -1)],
      [note([0, -1.6], `c = 1: ${w1Row({ ...i, c: i.c - 1 })[S.idx]}`, 16)],
    ];
  },
  misconceptions: [{ test: (v, i) => v === -i.c, hint: () => [note([0, -1.6], 'check the sign of c', 14)] }],
}));

// k constraints, p hidden integrals: what is the dimension the motion lives on?
interface DimI { n: number; k: number; p: number }
P.push(defineProbe<DimI, number>({
  id: 'nonholonomic.partially-holonomic/surface-dimension', concept: 'nonholonomic.partially-holonomic', pattern: 'count',
  prompt: 'What dimension is the set it lives on?', difficulty: 3,
  generate: (r) => { const nn = r.int(3, 6), k = r.int(2, Math.min(3, nn - 1)), p = r.int(1, k - 1); return { n: nn, k, p }; },
  scene: ({ n: nn, k, p }) => scene2([-6, -3.4, 6, 3.4],
    ...Array.from({ length: nn }, (_, j): El2[] => { const x = -((nn - 1) * 1.3) / 2 + j * 1.3; return [poly([[x - 0.5, 1.6], [x + 0.5, 1.6], [x + 0.5, 2.6], [x - 0.5, 2.6]], 'given', 2, { closed: true }), txt([x, 2.1], `q_${j + 1}`, 18)]; }).flat(),
    txt([0, 3.1], `q ∈ R^${nn}`, 18),
    ...Array.from({ length: k }, (_, j): El2 => txt([-2.6, 0.7 - j * 0.75], `ω_${j + 1}(q) q̇ = 0`, 18, j < p ? 'given' : 'given')),
    txt([2.8, 0.7], `${k} constraints`, 17), txt([2.8, -0.2], `${p} hidden h`, 17, 'accent'),
    ...Array.from({ length: p }, (_, j): El2 => txt([2.8, -1.0 - j * 0.7], `h_${j + 1}(q) = const`, 16, 'accent'))),
  widget: ({ n: nn }) => ({ k: 'count', max: nn + 1, start: 0 }),
  truth: ({ n: nn, p }) => nn - p,
  reveal: ({ n: nn, p }) => [truthText([0, -2.9], `${nn} − ${p} = ${nn - p}`, 24)],
  hints: ({ n: nn, k, p }) => [
    [box([2.8, -0.2], 3.2, 0.7)],
    [note([0, -2.0], 'each h fixes one', 15)],
    [note([0, -2.6], `between ${nn - k} and ${nn}`, 15)],
    [note([0, -3.15], `${nn} coordinates − ?`, 15)],
  ],
  misconceptions: [
    { test: (v, { n: nn, k }) => v === nn - k, hint: () => [note([0, 1.25], 'only hidden h trap', 14)] },
    { test: (v, { n: nn }) => v === nn, hint: () => [note([0, 1.25], 'h = const removes a dimension', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.completely-nonholonomic ═════════════════════════
type Reg = 'curve' | 'surface' | 'fill';
type HKind = 'holo' | 'partly' | 'complete';
const HK_T: Record<HKind, [string, string]> = { holo: ['holonomic', 'p = k'], partly: ['partly holonomic', '0 < p < k'], complete: ['completely nonholonomic', 'p = 0'] };
interface CnI { reg: Reg; k: number; paths: V3[][]; order: HKind[] }
const cnKind = ({ reg, k }: { reg: Reg; k: number }): HKind => (reg === 'fill' ? 'complete' : reg === 'curve' ? 'holo' : k === 1 ? 'holo' : 'partly');
const SPH_C: V3 = [0, 0, 1.4], SPH_R = 1.3;
const CN_START: Record<Reg, V3> = { curve: [1.2, 0, 0.3], surface: [0, -SPH_R, 1.4], fill: [0, 0, 1.2] };
function cnPaths(r: Rng, reg: Reg): V3[][] {
  const out: V3[][] = [];
  for (let j = 0; j < (reg === 'curve' ? 2 : 5); j++) {
    const pts: V3[] = [];
    if (reg === 'curve') { const dir = j === 0 ? 1 : -1; for (let s = 0; s <= 30; s++) { const t = (dir * s * 2.6) / 30; pts.push([1.2 * Math.cos(t), 1.2 * Math.sin(t), cl(0.3 + 0.32 * (t + 2.6))]); } }
    else if (reg === 'surface') {
      let az = -PI / 2, el = 0;
      const daz = r.uniform(-0.12, 0.12), del = r.uniform(-0.09, 0.09);
      for (let s = 0; s <= 30; s++) { pts.push([cl(SPH_C[0] + SPH_R * Math.cos(el) * Math.cos(az)), cl(SPH_C[1] + SPH_R * Math.cos(el) * Math.sin(az)), cl(SPH_C[2] + SPH_R * Math.sin(el))]); az += daz + r.uniform(-0.05, 0.05); el = Math.max(-1.2, Math.min(1.2, el + del + r.uniform(-0.04, 0.04))); }
    } else {
      let x = 0, y = 0, th = 0; const v = r.uniform(-0.12, 0.12), w = r.uniform(-0.09, 0.09);
      for (let s = 0; s <= 30; s++) { pts.push([cl(x), cl(y), cl(1.2 + th * 0.5)]); const vv = v + r.uniform(-0.05, 0.05), ww = w + r.uniform(-0.08, 0.08); x += vv * Math.cos(th); y += vv * Math.sin(th); th += ww; th = Math.max(-2, Math.min(2, th)); }
    }
    out.push(pts);
  }
  return out;
}
const I4 = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
const regEls = (reg: Reg, role: Role, op: number): El3[] => reg === 'curve'
  ? [{ k: 'path3', pts: Array.from({ length: 61 }, (_, s): V3 => { const t = -2.6 + (5.2 * s) / 60; return [1.2 * Math.cos(t), 1.2 * Math.sin(t), cl(0.3 + 0.32 * (t + 2.6))]; }), role, width: 2, opacity: op }]
  : reg === 'surface' ? [{ k: 'sphere3', c: SPH_C, r: SPH_R, role, opacity: op * 0.5 }]
  : [{ k: 'box3', g: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 1.3], [0, 0, 0, 1]], half: [1.6, 1.6, 1.2], role, opacity: op * 0.3 }];
P.push(defineProbe<CnI, number>({
  id: 'nonholonomic.completely-nonholonomic/classify-region', concept: 'nonholonomic.completely-nonholonomic', pattern: 'pick-picture',
  prompt: 'Which kind of constraints made this region?', difficulty: 3,
  generate: (r) => {
    const [reg, k] = r.pick([['curve', 2], ['surface', 2], ['surface', 1], ['fill', 2], ['fill', 1]] as [Reg, number][]);
    return { reg, k, paths: cnPaths(r, reg), order: r.shuffle(['holo', 'partly', 'complete'] as HKind[]) };
  },
  scene: ({ reg, k, paths }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    ...regEls(reg, 'fixed', 0.5),
    ...paths.map((ps): El3 => ({ k: 'path3', pts: ps, role: 'given', width: 2.5 })),
    { k: 'point3', at: CN_START[reg], role: 'accent', size: 0.09, label: 'q₀' },
    { k: 'text3', at: [0, 0, 3.1], text: `n = 3, k = ${k}`, size: 18 },
  ], { distance: 7.5, target: [0, 0, 1.2], yaw: 0.6, pitch: 0.35 }),
  widget: ({ order }) => ({ k: 'choice', options: order.map((h) => scene2([-3, -1.3, 3, 1.3], txt([0, 0.35], HK_T[h][0], 20), txt([0, -0.6], HK_T[h][1], 16, 'fixed'))) }),
  truth: (i) => i.order.indexOf(cnKind(i)),
  reveal: (i) => [...regEls(i.reg, 'truth', 1), { k: 'text3', at: [0, 0, -0.5], text: `p = ${i.reg === 'fill' ? 0 : i.reg === 'surface' ? 1 : 2}`, role: 'truth', size: 20 }],
  hints: ({ reg }) => [
    [ring3(CN_START[reg], 0.3)],
    [note3([0, 0, 2.8], 'region’s dimension?')],
    [{ k: 'text3', at: [0, 0, 2.55], text: 'dim = 3 − p', role: 'hint', size: 16 }],
    [{ k: 'text3', at: [0, 0, 2.3], text: reg === 'fill' ? 'fills space: dim 3' : reg === 'surface' ? 'a surface: dim 2' : 'a curve: dim 1', role: 'hint', size: 15 }],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'complete' && i.reg !== 'fill', hint: () => [note3([0, 0, -0.4], 'stuck on a set: hidden h')] },
    { test: (p, i) => i.order[p] !== 'complete' && i.reg === 'fill', hint: () => [note3([0, 0, -0.4], 'everything reachable: p = 0')] },
  ],
}));

// A coin rolling on a table: how many quantities of (x, y, θ, φ) stay fixed?
type Coin = 'free' | 'straight' | 'pivot';
const COIN: Record<Coin, { t: string; keep: number; rev: string }> = {
  free: { t: 'rolls and turns', keep: 0, rev: 'none: all reachable' }, straight: { t: 'rolls, cannot turn', keep: 3, rev: 'θ, side, x − Rφ' }, pivot: { t: 'turns, cannot roll', keep: 3, rev: 'x, y, φ' },
};
P.push(defineProbe<{ coin: Coin; th: number }, number>({
  id: 'nonholonomic.completely-nonholonomic/coin-invariants', concept: 'nonholonomic.completely-nonholonomic', pattern: 'count',
  prompt: 'How many quantities stay fixed forever?', difficulty: 3,
  generate: (r) => ({ coin: r.pick(['free', 'free', 'straight', 'pivot'] as Coin[]), th: r.pick([20, 50, 110, 150]) * DEG }),
  scene: ({ coin, th }) => {
    const R = 0.8, h: V3 = [Math.cos(th), Math.sin(th), 0];
    const rim = Array.from({ length: 41 }, (_, k): V3 => { const a = (2 * PI * k) / 40; return [cl(h[0] * R * Math.sin(a)), cl(h[1] * R * Math.sin(a)), cl(R - R * Math.cos(a))]; });
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'path3', pts: rim, role: 'given', width: 3, closed: true },
      { k: 'segment3', a: [0, 0, R], b: [cl(h[0] * R * 0.7), cl(h[1] * R * 0.7), cl(R + 0.4)], role: 'given', width: 2 },
      { k: 'point3', at: [0, 0, 0], role: 'accent', size: 0.06 },
      ...(coin !== 'pivot' ? [{ k: 'arrow3', from: [cl(h[0] * 1.0), cl(h[1] * 1.0), 0.02], to: [cl(h[0] * 2.0), cl(h[1] * 2.0), 0.02], role: 'accent', label: 'roll' } as El3] : []),
      ...(coin !== 'straight' ? [{ k: 'path3', pts: Array.from({ length: 21 }, (_, k): V3 => { const a = th + PI / 2 + (1.6 * PI * k) / 20; return [cl(0.5 * Math.cos(a)), cl(0.5 * Math.sin(a)), 0.03]; }), role: 'accent', width: 3 } as El3,
        { k: 'text3', at: [0, -0.7, 0.1], text: 'turn', role: 'accent', size: 14 } as El3] : []),
      { k: 'text3', at: [0, 0, 2.4], text: COIN[coin].t, size: 20 },
      { k: 'text3', at: [0, 0, 2.0], text: 'q = (x, y, θ, φ)', size: 16 },
    ], { distance: 6, target: [0, 0, 0.8], yaw: 0.5, pitch: 0.45 });
  },
  widget: () => ({ k: 'count', max: 4, start: 1 }),
  truth: ({ coin }) => COIN[coin].keep,
  reveal: ({ coin }) => [{ k: 'text3', at: [0, 0, -0.6], text: COIN[coin].rev, role: 'truth', size: 18 }],
  hints: ({ coin }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([0, 0, 2.9], coin === 'free' ? 'roll + turn + roll…' : 'which never move?')],
    [{ k: 'text3', at: [0, 0, 3.2], text: coin === 'free' ? 'loops reach anywhere' : 'one input only', role: 'hint', size: 14 }],
    [{ k: 'text3', at: [0, 0, 3.5], text: coin === 'free' ? 'park it anywhere?' : coin === 'pivot' ? 'x stays, y stays…' : 'θ stays…', role: 'hint', size: 14 }],
  ],
  misconceptions: [
    { test: (v, { coin }) => coin === 'free' && v === 2, hint: () => [note3([0, 0, -0.3], 'two constraints, zero traps')] },
    { test: (v, { coin }) => coin !== 'free' && v === 0, hint: () => [note3([0, 0, -0.3], 'one input: little freedom')] },
  ],
}));

// ═════════════════════════ nonholonomic.dual-control-system ═════════════════════════
type Vel = { v: V2; w: number };
const VELS: { k: string; vel: Vel; ok: boolean }[] = [
  { k: 'fwd', vel: { v: [1, 0], w: 0 }, ok: true }, { k: 'backspin', vel: { v: [-1, 0], w: 1 }, ok: true },
  { k: 'spin', vel: { v: [0, 0], w: -1 }, ok: true }, { k: 'fwdspin', vel: { v: [1, 0], w: -1 }, ok: true },
  { k: 'side', vel: { v: [0, 1], w: 0 }, ok: false }, { k: 'diag', vel: { v: [0.7, 0.7], w: 0 }, ok: false },
  { k: 'sidespin', vel: { v: [0, -1], w: 1 }, ok: false }, { k: 'backdiag', vel: { v: [-0.7, -0.7], w: 0 }, ok: false },
];
const rotV = (v: V2, t: number): V2 => [v[0] * Math.cos(t) - v[1] * Math.sin(t), v[0] * Math.sin(t) + v[1] * Math.cos(t)];
function velEls(th: number, vel: Vel, c: V2 = [0, 0], s = 1): El2[] {
  const v = rotV(vel.v, th);
  return [car({ t: th, x: c[0], y: c[1] }, 'given', 1.6 * s, { opacity: 0.85 }),
    ...(lenP(v) > 0 ? [arr(c, addP(c, mulP(v, 1.35 * s)), 'accent', undefined, 3)] : []),
    ...(vel.w !== 0 ? spinArc(c, 1.05 * s, vel.w > 0, 'accent') : [])];
}
P.push(defineProbe<{ th: number; ids: number[] }, number[]>({
  id: 'nonholonomic.dual-control-system/allowed-velocity', concept: 'nonholonomic.dual-control-system', pattern: 'pick-picture',
  prompt: 'Pick every velocity the row allows.', difficulty: 2,
  generate: (r) => {
    const th = r.pick([0, 30, 60, 120, 150, -30, -60]) * DEG;
    const good = r.shuffle([0, 1, 2, 3]), bad = r.shuffle([4, 5, 6, 7]), ng = r.int(1, 3);
    return { th, ids: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) };
  },
  scene: ({ th }) => scene2([-6.5, -3.2, 6.5, 3.2],
    car({ t: th, x: -2.2, y: 0 }, 'given', 2.6), arr([-2.2, 0], addP([-2.2, 0], mulP(u2(th), 1.7)), 'fixed', 'heading', 2),
    txt([3.2, 1.6], '(sin θ, −cos θ, 0) q̇ = 0', 18), txt([3.2, 0.6], 'q = (x, y, θ)', 16), txt([3.2, -0.4], `θ = ${n(Math.round(th / DEG))}°`, 18, 'accent')),
  widget: ({ th, ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-1.9, -1.9, 1.9, 1.9], ...velEls(th, VELS[k]!.vel))) }),
  truth: ({ ids }) => ids.map((k, i) => (VELS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([0, -2.6], ids.map((k, i) => (VELS[k]!.ok ? LET(i) : '')).filter(Boolean).join(' · '), 26)],
  hints: ({ th }) => {
    const c: V2 = [-2.2, 0], f = u2(th), sd = perpP(f);
    return [
      [ring(c, 1.5)],
      [nudge(c, addP(c, mulP(f, 2.4)), 'rolls'), nudge(c, subP(c, mulP(f, 2.4)))],
      [note([3.2, -1.4], 'θ̇ is free', 16)],
      [seg(subP(c, mulP(sd, 2.2)), addP(c, mulP(sd, 2.2)), 'hint', 2, true), note(addP(c, mulP(sd, 2.6)), '✗ sideways', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => !p.some((i) => ids[i] === 1 || ids[i] === 2) && ids.some((k) => k === 1 || k === 2), hint: () => [note([3.2, -2.2], 'backward and spinning are fine', 14)] },
    { test: (p, { ids }) => p.some((i) => !VELS[ids[i]!]!.ok), hint: () => [note([3.2, -2.2], 'no velocity across the wheels', 14)] },
  ],
}));

// n variables, k independent constraints: how many inputs?
P.push(defineProbe<{ n: number; k: number }, number>({
  id: 'nonholonomic.dual-control-system/count-inputs', concept: 'nonholonomic.dual-control-system', pattern: 'count',
  prompt: 'How many inputs u does it need?', difficulty: 2,
  generate: (r) => { const nn = r.int(3, 6); return { n: nn, k: r.int(1, nn - 1) }; },
  scene: ({ n: nn, k }) => scene2([-6, -3.6, 6, 3.6],
    txt([-3.4, 3.0], `q ∈ R^${nn}`, 20), txt([2.4, 3.0], `${k} constraints`, 20, 'accent'),
    { k: 'matrix', at: [-2.4, 2.2], rows: Array.from({ length: k }, () => Array.from({ length: nn }, () => '•')), cell: 30, role: 'accent' },
    txt([-3.4, 2.0 - k * 0.2], 'ω(q) =', 18, 'accent'),
    txt([0, -1.6], 'ω(q) q̇ = 0', 20), txt([0, -2.5], 'q̇ = g₁u₁ + … + g_m u_m', 18)),
  widget: ({ n: nn }) => ({ k: 'count', max: nn + 2, start: 0 }),
  truth: ({ n: nn, k }) => nn - k,
  live: (_i, p) => Array.from({ length: Math.max(0, Math.min(8, p)) }, (_, j): El2 => txt([-3.5 + j * 1.0, -3.3], `u_${j + 1}`, 15, 'pred')),
  reveal: ({ n: nn, k }) => [truthText([0, -3.25], `m = ${nn} − ${k} = ${nn - k}`, 22)],
  hints: ({ n: nn, k }) => [
    [box([2.4, 3.0], 3.6, 0.8)],
    [note([4.2, 0.8], 'each row bans 1', 14)],
    [note([4.2, 0.1], `free: ${nn} − ?`, 15)],
    [note([4.2, -0.6], `null space dim ${nn} − ${k}`, 14)],
  ],
  misconceptions: [
    { test: (v, { k }) => v === k, hint: () => [note([-4, 0.4], 'constraints ban, inputs free', 14)] },
    { test: (v, { n: nn }) => v === nn, hint: () => [note([-4, 0.4], 'some directions are banned', 14)] },
  ],
}));

// Constant inputs u₁ (drive) and u₂ (turn) for 1 s: where is the car?
interface UcI { p0: Pose2; u1: number; u2: number }
const ucEnd = ({ p0, u1, u2: w }: UcI) => poseCl(drive(p0, u1, w / u1));
P.push(defineProbe<UcI, Pose2>({
  id: 'nonholonomic.dual-control-system/inputs-pose', concept: 'nonholonomic.dual-control-system', pattern: 'place-frame',
  prompt: 'Where is the car after 1 s?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const i = { p0: { t: r.pick([0, 45, 90, 180, -90]) * DEG, x: r.int(-1, 1), y: r.int(-1, 1) }, u1: r.pick([-2, -1.5, 1.5, 2, 2.5]), u2: r.pick([-90, -45, 45, 90]) * DEG };
      const e = ucEnd(i);
      if (k < 100 && !inBox([e.x, e.y], [-4, -3, 4, 3])) continue;
      return i;
    }
  },
  scene: ({ p0, u1, u2: w }) => scene2([-6.5, -4, 5, 4], { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
    car(p0, 'given', 1.0, { opacity: 0.7 }), arr([p0.x, p0.y], addP([p0.x, p0.y], mulP(u2(p0.t), 1.4)), 'accent', 'g₁', 2.5), ...spinArc([p0.x, p0.y], 0.75, true, 'accent'),
    txt([-5.2, 3.2], `u₁ = ${n(u1)}`, 20, 'accent'), txt([-5.2, 2.3], `u₂ = ${n(Math.round(w / DEG))}°/s`, 20, 'accent'), txt([-5.2, 1.4], 'for 1 s', 16),
    txt([-5.2, -2.6], 'g₁: drive', 14, 'fixed'), txt([-5.2, -3.2], 'g₂: turn', 14, 'fixed')),
  widget: ({ p0 }) => ({ k: 'frame', start: p0, snap: { pos: 0.1, ang: 5 * DEG } }),
  truth: ucEnd,
  reveal: (i) => [poly(drivePath(i.p0, i.u1, i.u2 / i.u1), 'truth', 3), car(ucEnd(i), 'truth', 1.3, { opacity: 0.5 }), truthFrame(ucEnd(i))],
  hints: (i) => {
    const c: V2 = [i.p0.x, i.p0.y];
    return [
      [ring(c, 0.9)],
      [nudge(c, addP(c, mulP(u2(i.p0.t), Math.sign(i.u1) * 1.6)), i.u1 > 0 ? 'forward' : 'backward')],
      [note([-5.2, 0.4], `turns ${n(Math.round(i.u2 / DEG))}° total`, 15)],
      [poly(drivePath(i.p0, i.u1 / 2, i.u2 / i.u1, 12), 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, i) => poseErr(p, poseCl(drive(i.p0, i.u1, 0))) < 0.4, hint: () => [note([-5.2, -1.4], 'u₂ turns it meanwhile', 14)] },
    { test: (p, i) => { const q = drive({ ...i.p0, t: i.p0.t + i.u2 }, i.u1, 0); return poseErr(p, poseCl(q)) < 0.4; }, hint: () => [note([-5.2, -1.4], 'turning and driving together', 14)] },
    { test: (p, i) => poseErr(p, poseCl(drive(i.p0, i.u1, -i.u2 / i.u1))) < 0.4, hint: () => [note([-5.2, -1.4], 'u₂ > 0 turns left', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.reachability-as-controllability ═════════════════════════
type Sys3 = 'car' | 'sphere' | 'plane';
const SYS3: Record<Sys3, { t1: string; t2: string; on: (q0: V3, q: V3) => boolean; g1: (q: V3) => V3; g2: (q: V3) => V3; lev: string }> = {
  car: { t1: 'g₁ = (cos θ, sin θ, 0)', t2: 'g₂ = (0, 0, 1)', on: () => true, g1: (q) => [Math.cos(q[2]), Math.sin(q[2]), 0], g2: () => [0, 0, 1], lev: 'no hidden h' },
  sphere: { t1: 'g₁ = (0, −z, y)', t2: 'g₂ = (z, 0, −x)', on: (q0, q) => Math.abs(Math.hypot(...q) - Math.hypot(...q0)) < 1e-6, g1: (q) => [0, -q[2], q[1]], g2: (q) => [q[2], 0, -q[0]], lev: '|q| fixed' },
  plane: { t1: 'g₁ = (1, 0, 0)', t2: 'g₂ = (0, 1, 1)', on: (q0, q) => Math.abs(q[2] - q[1] - (q0[2] - q0[1])) < 1e-6, g1: () => [1, 0, 0], g2: () => [0, 1, 1], lev: 'z − y fixed' },
};
interface RcI { sys: Sys3; q0: V3; tg: V3[] }
const RC_Q0: Record<Sys3, V3> = { car: [0, 0, 0], sphere: [0.866025, -0.866025, 0.866025], plane: [0, -1, -1] };
P.push(defineProbe<RcI, number>({
  id: 'nonholonomic.reachability-as-controllability/steer-targets', concept: 'nonholonomic.reachability-as-controllability', pattern: 'count',
  prompt: 'How many targets can the inputs reach?', difficulty: 3,
  generate: (r) => {
    const sys = r.pick(['car', 'sphere', 'plane', 'sphere', 'plane'] as Sys3[]), q0 = RC_Q0[sys];
    const nOn = sys === 'car' ? 4 : r.int(1, 2), tg: V3[] = [];
    for (let k = 0; k < 400 && tg.length < 4; k++) {
      let q: V3;
      const want = tg.length < nOn;
      if (sys === 'sphere') { const a = r.uniform(0, 2 * PI), e = r.uniform(-0.9, 0.9), R = want ? 1.5 : r.pick([0.8, 2.2]); q = [cl(R * Math.cos(e) * Math.cos(a)), cl(R * Math.cos(e) * Math.sin(a)), cl(R * Math.sin(e))]; }
      else if (sys === 'plane') { const x = r.int(-2, 2), y = r.int(-2, 2); q = [x, y, want ? y : y + r.pick([-1.5, 1.5])]; }
      else q = [r.int(-2, 2), r.int(-2, 2), cl(r.int(-2, 2) * 0.8)];
      if (Math.hypot(q[0] - q0[0], q[1] - q0[1], q[2] - q0[2]) < 1 || tg.some((t) => Math.hypot(t[0] - q[0], t[1] - q[1], t[2] - q[2]) < 1)) continue;
      tg.push(q);
    }
    return { sys, q0, tg: r.shuffle(tg) };
  },
  scene: ({ sys, q0, tg }) => {
    const S = SYS3[sys], a1 = S.g1(q0), a2 = S.g2(q0), nr = (v: V3): V3 => { const m = Math.hypot(...v) || 1; return [v[0] / m * 0.9, v[1] / m * 0.9, v[2] / m * 0.9]; };
    return scene3([
      { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 5, role: 'fixed', label: 'x' }, { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 5, role: 'fixed', label: 'y' },
      { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 5, role: 'fixed', label: sys === 'car' ? 'θ' : 'z' },
      { k: 'point3', at: q0, role: 'given', size: 0.09, label: 'q₀' },
      { k: 'arrow3', from: q0, to: [q0[0] + nr(a1)[0], q0[1] + nr(a1)[1], q0[2] + nr(a1)[2]], role: 'accent', label: 'g₁' },
      { k: 'arrow3', from: q0, to: [q0[0] + nr(a2)[0], q0[1] + nr(a2)[1], q0[2] + nr(a2)[2]], role: 'accent', label: 'g₂' },
      ...tg.map((q, k): El3 => ({ k: 'point3', at: q, role: 'fixed', size: 0.08, label: LET(k) })),
      sys === 'sphere' ? { k: 'sphere3', c: [0, 0, 0], r: 1.5, role: 'fixed', opacity: 0.12 } : sys === 'plane' ? { k: 'plane3', point: q0, normal: [0, -1, 1], size: 4.5, role: 'fixed', opacity: 0.12 } : { k: 'plane3', point: [0, 0, 0], normal: [0, 0, 1], size: 4.5, role: 'fixed', opacity: 0.12 },
      { k: 'text3', at: [-2.2, 2.2, 2.0], text: 'level set of q₀?', size: 14, role: 'fixed' },
      { k: 'text3', at: [0, 0, 2.5], text: S.t1, size: 16, role: 'accent' }, { k: 'text3', at: [0, 0, 2.15], text: S.t2, size: 16, role: 'accent' },
    ], { distance: 9, target: [0, 0, 0.2], yaw: 0.7, pitch: 0.35 });
  },
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ sys, q0, tg }) => tg.filter((q) => SYS3[sys].on(q0, q)).length,
  reveal: ({ sys, q0, tg }) => [
    ...(sys === 'sphere' ? [{ k: 'sphere3', c: [0, 0, 0], r: 1.5, role: 'truth', opacity: 0.15 } as El3] : sys === 'plane' ? [{ k: 'plane3', point: q0, normal: [0, -1, 1], size: 4.5, role: 'truth', opacity: 0.2 } as El3] : []),
    ...tg.filter((q) => SYS3[sys].on(q0, q)).map((q): El3 => ({ k: 'point3', at: q, role: 'truth', size: 0.12 })),
    { k: 'text3', at: [0, 0, -2.2], text: SYS3[sys].lev, role: 'truth', size: 18 },
  ],
  hints: ({ sys, q0 }) => [
    [ring3(q0, 0.35)],
    [note3([0, 0, 2.2], 'is some h stuck?')],
    [{ k: 'text3', at: [0, 0, 1.85], text: sys === 'car' ? 'turn, drive, unturn…' : 'arrows share surface?', role: 'hint', size: 14 }],
    [{ k: 'text3', at: [0, 0, 1.5], text: sys === 'car' ? 'park anywhere' : sys === 'sphere' ? 'rotations keep |q|' : 'z − y unchanged', role: 'hint', size: 14 }],
  ],
  misconceptions: [
    { test: (v, { sys, q0, tg }) => sys !== 'car' && v === tg.length && v !== tg.filter((q) => SYS3[sys].on(q0, q)).length, hint: () => [note3([0, 0, -1.6], 'a hidden h traps it')] },
    { test: (v, { sys }) => sys === 'car' && v < 4, hint: () => [note3([0, 0, -1.6], 'loops steer it anywhere')] },
  ],
}));

// One picture of reachable points answers both questions: pick the statements that fit.
const RQ_CARDS = [
  { t: 'hidden h exists', surf: true }, { t: 'trapped on surface', surf: true },
  { t: 'steers anywhere', surf: false }, { t: 'rows not integrable', surf: false },
];
interface RqI { reg: Reg; paths: V3[][]; order: number[] }
P.push(defineProbe<RqI, number[]>({
  id: 'nonholonomic.reachability-as-controllability/two-questions', concept: 'nonholonomic.reachability-as-controllability', pattern: 'pick-picture',
  prompt: 'Pick every statement this picture shows.', difficulty: 3,
  generate: (r) => { const reg = r.pick(['surface', 'fill'] as Reg[]); return { reg, paths: cnPaths(r, reg), order: r.shuffle([0, 1, 2, 3]) }; },
  scene: ({ reg, paths }) => scene3([
    { k: 'floor', size: 4, step: 0.5 }, ...regEls(reg, 'fixed', 0.5),
    ...paths.map((ps): El3 => ({ k: 'path3', pts: ps, role: 'given', width: 2.5 })),
    { k: 'point3', at: CN_START[reg], role: 'accent', size: 0.09, label: 'q₀' },
    { k: 'text3', at: [0, 0, 3.1], text: 'reachable from q₀', size: 18 },
  ], { distance: 7.5, target: [0, 0, 1.2], yaw: 0.6, pitch: 0.35 }),
  widget: ({ order }) => ({ k: 'pick', options: order.map((c) => scene2([-3, -1, 3, 1], txt([0, 0], RQ_CARDS[c]!.t, 20))) }),
  truth: ({ reg, order }) => order.map((c, i) => (RQ_CARDS[c]!.surf === (reg === 'surface') ? i : -1)).filter((i) => i >= 0),
  reveal: ({ reg }) => [...regEls(reg, 'truth', 1), { k: 'text3', at: [0, 0, -0.5], text: reg === 'surface' ? 'trapped: holonomic' : 'free: controllable', role: 'truth', size: 20 }],
  hints: ({ reg }) => [
    [ring3(CN_START[reg], 0.3)],
    [note3([0, 0, 2.75], 'surface or everything?')],
    [{ k: 'text3', at: [0, 0, 2.45], text: 'two answers fit', role: 'hint', size: 15 }],
    [{ k: 'text3', at: [0, 0, 2.15], text: 'one fact, twice', role: 'hint', size: 15 }],
  ],
  misconceptions: [{ test: (p, { order }) => p.length === 2 && RQ_CARDS[order[p[0]!]!]!.surf !== RQ_CARDS[order[p[1]!]!]!.surf, hint: () => [note3([0, 0, -0.4], 'trapped ⇔ hidden h')] }],
}));

// ═════════════════════════ nonholonomic.geometric-phase ═════════════════════════
const GP = { S: 3, Y: 20 };   // world X = 3·leg, world Y = degrees / 20
const GP_V: Box = [-8.8, -4.9, 13.6, 4.9];
const gpLegs = (o: 'RL' | 'LR') => (o === 'RL' ? ['R up', 'L up', 'R down', 'L down'] : ['L up', 'R up', 'L down', 'R down']);
const gpTruth = ({ order, amp }: { order: 'RL' | 'LR'; amp: number }) => { const tab = bodyAlong(loopCorners(order, amp)); return Array.from({ length: 25 }, (_, k) => cl(thAt(tab, (4 * k) / 24) / GP.Y)); };
P.push(defineProbe<{ order: 'RL' | 'LR'; amp: number }, number[]>({
  id: 'nonholonomic.geometric-phase/sketch-body-angle', concept: 'nonholonomic.geometric-phase', pattern: 'sketch-curve',
  prompt: 'Sketch her body angle over the loop.', difficulty: 4,
  generate: (r) => ({ order: r.pick(['RL', 'LR'] as const), amp: r.pick([90, 100, 120]) }),
  scene: ({ order, amp }) => scene2(GP_V,
    arr([0, 0], [12.7, 0], 'fixed', undefined, 1.8), arr([0, -4.6], [0, 4.6], 'fixed', undefined, 1.8), txt([12.9, -0.45], 'loop', 13, 'fixed'), txt([-0.6, 4.5], 'θ', 16, 'fixed'),
    ...[-60, -30, 30, 60].flatMap((d): El2[] => [seg([-0.12, d / GP.Y], [0.12, d / GP.Y], 'fixed', 1.5), txt([-0.75, d / GP.Y], `${n(d)}°`, 12, 'fixed')]),
    ...gpLegs(order).flatMap((t, k): El2[] => [seg([3 * (k + 1), -0.12], [3 * (k + 1), 0.12], 'fixed', 1.5), txt([3 * k + 1.5, -4.4], t, 13, 'accent')]),
    ...astro([-5.2, 1.0], 0, [0, 0], 0.9), txt([-5.2, 3.6], 'L = 0 always', 15),
    ...loopPanel([-6.6, -4.0], 1.7, order), txt([-4.6, -1.6], `arms ±${amp}°`, 13, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -4.5, yMax: 4.5 }),
  truth: gpTruth,
  judge: (p, i) => {
    const t = gpTruth(i), rms = Math.sqrt(p.reduce((s, x, k) => s + (x - t[k]!) ** 2, 0) / p.length), e = last(t), pe = last(p);
    return { ok: rms <= 0.9 && Math.abs(pe - e) <= Math.max(0.35, 0.45 * Math.abs(e)), err: rms + Math.abs(pe - e) };
  },
  reveal: (i) => { const t = gpTruth(i); return [poly(t.map((y, k): V2 => [k / 2, y]), 'truth', 3), truthText([11, last(t) + (last(t) > 0 ? 0.6 : -0.6)], `net ${n(Math.round(last(t) * GP.Y))}°`, 16)]; },
  hints: (i) => {
    const t = gpTruth(i), first = t[6]!;
    return [
      [ring([-5.2, 1.0], 1.7)],
      [nudge([1.5, 0], [1.5, first > 0 ? 1.4 : -1.4], first > 0 ? 'body ccw' : 'body cw'), note([1.5, first > 0 ? -0.6 : 0.6], 'opposite the arm', 13)],
      [note([10.5, 3.6], 'ends ≠ 0', 16)],
      [poly(t.slice(0, 7).map((y, k): V2 => [k / 2, y]), 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(last(p)) < 0.25 && Math.abs(last(gpTruth(i))) > 0.6, hint: () => [note([6, 3.6], 'a loop leaves a net turn', 14)] },
    { test: (p, i) => Math.sign(last(p)) === -Math.sign(last(gpTruth(i))) && Math.abs(last(p)) > 0.3, hint: () => [note([6, 3.6], 'net turn: other sign', 14)] },
  ],
}));

// Run the same arm loop backwards: what is the net body turn?
interface GrI { order: 'RL' | 'LR'; amp: number }
const gpNet = (i: GrI) => Math.round(last(bodyAlong(loopCorners(i.order, i.amp))).th);
const GR_K = 2.6;   // world units per astronaut unit (the line is in degrees)
P.push(defineProbe<GrI, number>({
  id: 'nonholonomic.geometric-phase/reverse-loop', concept: 'nonholonomic.geometric-phase', pattern: 'place-point',
  prompt: 'Loop reversed: what is the net turn?', difficulty: 3,
  generate: (r) => ({ order: r.pick(['RL', 'LR'] as const), amp: r.pick([90, 100, 120]) }),
  scene: (i) => {
    const net = gpNet(i), rev = i.order === 'RL' ? 'LR' : 'RL';
    return scene2([-44, -14, 44, 32],
      { k: 'numberline', from: -40, to: 40, step: 10, role: 'fixed' }, txt([0, 5], 'net body turn (°)', 16, 'fixed'),
      ...astro([-24, 15], net * DEG, [0, 0], GR_K * 2.2), ...astro([-24, 15], 0, [0, 0], GR_K * 2.2, 'fixed', 0.35),
      ...loopPanel([-41, 22], 6, i.order), txt([-24, 30], `this loop: ${net > 0 ? '+' : '−'}${Math.abs(net)}°`, 18, 'accent'),
      ...loopPanel([14, 22], 6, rev, 'given'), txt([26, 30], 'reversed: ?', 18),
      ...astro([26, 15], 0, [0, 0], GR_K * 2.2, 'fixed', 0.35));
  },
  widget: () => ({ k: 'value', min: -40, max: 40, step: 1, start: 0, display: 'numberline' }),
  tolerance: 2,
  truth: (i) => -gpNet(i),
  live: (_i, p) => astro([26, 15], p * DEG, [0, 0], GR_K * 2.2, 'pred', 0.8),
  reveal: (i) => [truthPoint([-gpNet(i), 0], `${n(-gpNet(i))}°`), ...astro([26, 15], -gpNet(i) * DEG, [0, 0], GR_K * 2.2, 'truth', 0.6)],
  hints: (i) => {
    const net = gpNet(i);
    return [
      [ring([14 + 3, 25], 7)],
      [note([26, -6], 'same path, backwards', 15)],
      [bracket(net > 0 ? -40 : 0, net > 0 ? 0 : 40)],
      [note([26, -10], 'every step undone', 15)],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v - gpNet(i)) <= 2, hint: () => [note([0, -11], 'reversing flips each step', 14)] },
    { test: (v) => Math.abs(v) <= 2, hint: () => [note([0, -11], 'reverse loop ≠ no loop', 14)] },
  ],
}));
