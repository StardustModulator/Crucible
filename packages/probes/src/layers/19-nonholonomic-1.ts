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
/** Field drawn in a panel centred at c: arrows at c + p show F(p) (p local, origin at c). */
function quiverAt(F: F2, c: V2, h: number, role: Role, L = 0.4, maxMag = 2, width = 1.8): El2[] {
  const out: El2[] = [seg([c[0] - h - 0.3, c[1]], [c[0] + h + 0.3, c[1]], 'fixed', 1), seg([c[0], c[1] - h - 0.3], [c[0], c[1] + h + 0.3], 'fixed', 1)];
  for (let x = -h; x <= h + 1e-9; x += 1) for (let y = -h; y <= h + 1e-9; y += 1) {
    const d = F([x, y]), m = lenP(d), p: V2 = [c[0] + x, c[1] + y];
    if (!(m > 1e-9) || !Number.isFinite(m)) { out.push(pt(p, role, 2.5)); continue; }
    const k = (L * Math.min(1, m / maxMag)) / m;
    out.push(arr(p, [p[0] + d[0] * k, p[1] + d[1] * k], role, undefined, width));
  }
  return out;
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
function loopPanel(o: V2, size: number, order: 'RL' | 'LR', role: Role = 'accent', start = 0, dot = false): El2[] {
  const sq0: V2[] = order === 'RL' ? [[0, 0], [0, 1], [1, 1], [1, 0]] : [[0, 0], [1, 0], [1, 1], [0, 1]];
  const rot = [...sq0.slice(start), ...sq0.slice(0, start)], sq: V2[] = [...rot, rot[0]!];
  const W = (p: V2): V2 => [o[0] + p[0] * size, o[1] + p[1] * size];
  const mid = (a: V2, b: V2): V2 => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
  return [
    arr(W([0, 0]), W([1.3, 0]), 'fixed', undefined, 1.5), arr(W([0, 0]), W([0, 1.3]), 'fixed', undefined, 1.5),
    txt(W([0.65, -0.3]), 'left arm', 13, 'fixed'), txt(W([-0.25, 1.45]), 'right arm', 13, 'fixed'),
    poly(sq.map(W), role, 2.5),
    ...[0, 1, 2, 3].map((k) => arr(W(sq[k]!), W(mid(sq[k]!, sq[k + 1]!)), role, undefined, 2.5)),
    ...[0, 1, 2, 3].map((k) => txt(addP(W(mid(sq[k]!, sq[k + 1]!)), mulP(subP(mid([0.5, 0.5], [0.5, 0.5]), mid(sq[k]!, sq[k + 1]!)), size * 0.35)), String(k + 1), 12, role)),
    ...(dot ? [pt(W(sq[0]!), role, 8)] : []),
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
/** Why each card is (or is not) a source of nonholonomy. */
const SRC_WHY: Record<string, string> = {
  wheelchair: 'no-slip wheel', 'ball in fingers': 'no-slip fingers', 'rolling coin': 'no-slip roll', 'floating astronaut': 'spin kept',
  'diver mid-air': 'spin kept', 'satellite arm': 'spin kept', 'sliding block': 'slides: no constraint', 'swinging pendulum': 'pin joint: holonomic',
};
const srcCard = (k: number): Scene2 => scene2([-1.7, -1.9, 1.7, 1.6], ...SRC[k]!.draw(), txt([0, -1.65], SRC[k]!.name, 15));
type SrcAsk = 'rolling' | 'momentum' | 'any';
const srcFits = (ask: SrcAsk, k: number) => (ask === 'any' ? SRC[k]!.kind !== 'neither' : SRC[k]!.kind === ask);
P.push(defineProbe<{ ask: SrcAsk; ids: number[] }, number[]>({
  id: 'nonholonomic.nonholonomic-sources/sort-sources', concept: 'nonholonomic.nonholonomic-sources', pattern: 'pick-picture',
  prompt: 'Pick every case of this kind.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'rolling' ? 'Pick every rolling-without-slipping case.' : ask === 'momentum' ? 'Pick every case held by conserved spin.' : 'Pick every source of nonholonomy.'),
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
    ...astro([3.2, 0.3], 0, [60, 60], 0.8), txt([3.2, -1.6], 'L stays fixed', 16), txt([3.2, 2.1], 'floating', 20)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map(srcCard) }),
  truth: ({ ask, ids }) => ids.map((k, i) => (srcFits(ask, k) ? i : -1)).filter((i) => i >= 0),
  // reveal: every card named with its source (fitting ones in blue), plus the no-slip contact and the kept spin in blue
  reveal: ({ ask, ids }) => [
    ...ids.map((k, i) => txt([i % 2 ? 3 : -3, i < 2 ? -2.2 : -2.75], `${LET(i)}: ${SRC_WHY[SRC[k]!.name]}`, 15, srcFits(ask, k) ? 'truth' : 'fixed')),
    ...(ask !== 'momentum' ? [pt([-3.2, -0.9], 'truth', 9)] : []),
    ...(ask !== 'rolling' ? [circ([3.2, 0.25], 1.6, 'truth', { width: 2.5 })] : []),
  ],
  hints: ({ ask, ids }) => {
    const nFit = ids.filter((k) => srcFits(ask, k)).length, other = ids.findIndex((k) => SRC[k]!.kind === 'neither');
    return [
      [ask === 'momentum' ? box([3.2, 0.3], 3.4, 4.2) : ask === 'rolling' ? box([-3.2, 0.3], 3.4, 4.2) : box([0, 0.3], 11, 4.2)],
      [note([0, 1.2], ask === 'momentum' ? 'L can’t change' : ask === 'rolling' ? 'touching, no slip' : 'roll or float', 15)],
      [note([0, -1.6], `${nFit} of 4 fit`, 18)],
      [note([0, 0.4], `${LET(other)}: ${SRC_WHY[SRC[ids[other]!]!.name]}`, 15)],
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
  id: 'nonholonomic.geometric-phase/astronaut-turn', concept: 'nonholonomic.geometric-phase', pattern: 'pick-picture',
  prompt: 'Which graph shows her body angle?', difficulty: 2,
  generate: (r) => ({ order: r.pick(['RL', 'LR'] as const), amp: r.pick([90, 120]), opts: r.shuffle(['net', 'back', 'flat', 'spin'] as GraphK[]) }),
  scene: ({ order, amp }) => scene2([-6.5, -3.2, 6.5, 3.4],
    // the arcs are numbered in the loop's order: one arm moves at a time
    ...astro([-3.2, 0.2], 0, [0, 0], 1.05), ...arcArrow([-3.2 - 0.45 * 1.05, 0.6 * 1.05 + 0.2], 1.25, -105 * DEG, -190 * DEG),
    ...arcArrow([-3.2 + 0.45 * 1.05, 0.6 * 1.05 + 0.2], 1.25, -75 * DEG, 10 * DEG), txt([-3.2, 2.7], 'no spin, L = 0', 16),
    txt([-3.2 - 0.47 - 1.75 * 0.87, 0.83 - 1.75 * 0.5], order === 'LR' ? '1' : '2', 18, 'accent'), txt([-3.2 + 0.47 + 1.75 * 0.87, 0.83 - 1.75 * 0.5], order === 'RL' ? '1' : '2', 18, 'accent'),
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

// One arm swings once and stops, with zero total spin: where is the body when it stops?
type OaK = 'opp' | 'same' | 'none' | 'spin';
interface OaI { j: number; up: boolean; amp: number; opts: OaK[] }
const OA_V: Box = [-1.9, -2.1, 1.9, 2.0];
/** Arm angles (deg) before and after the swing. */
const oaPh = ({ j, up, amp }: OaI, end: boolean): number[] => { const a = up === end ? amp : 0; return j === 0 ? [a, 0] : [0, a]; };
const oaNet = (i: OaI) => last(bodyAlong([oaPh(i, false), oaPh(i, true)] as [number, number][])).th;
/** The swing arc of the moving arm, around its shoulder (astronaut at c, scale k). */
const oaArc = (i: OaI, c: V2, k: number, role: Role): El2[] => {
  const sh = addP(c, mulP(AS.sh[i.j]!, k)), a0 = armAng(i.j, oaPh(i, false)[i.j]!), a1 = armAng(i.j, oaPh(i, true)[i.j]!);
  return arcArrow(sh, 1.45 * k, a0, a1, role, 2.5);
};
function oaCard(o: OaK, i: OaI): Scene2 {
  const net = oaNet(i), th = (o === 'opp' || o === 'spin' ? net : o === 'same' ? -net : 0) * DEG, c: V2 = [0, 0.05];
  return scene2(OA_V, ...astro(c, 0, oaPh(i, false), 0.72, 'fixed', 0.3), ...astro(c, th, oaPh(i, true), 0.72),
    ...(o === 'spin' ? [...spinArc(c, 1.6, net > 0, 'given'), txt([0, -1.85], 'still turning', 13)] : [txt([0, -1.85], 'at rest', 13)]));
}
P.push(defineProbe<OaI, number>({
  id: 'nonholonomic.nonholonomic-sources/one-arm-swing', concept: 'nonholonomic.nonholonomic-sources', pattern: 'pick-picture',
  prompt: 'Where is her body when the arm stops?', difficulty: 2,
  generate: (r) => ({ j: r.int(0, 1), up: r() < 0.5, amp: r.pick([90, 120, 150]), opts: r.shuffle(['opp', 'same', 'none', 'spin'] as OaK[]) }),
  scene: (i) => scene2([-4.5, -3.2, 4.5, 3.4],
    ...astro([0, 0.1], 0, oaPh(i, false), 1.1), ...oaArc(i, [0, 0.1], 1.1, 'accent'),
    txt([0, 3.0], 'no spin, L = 0', 17), txt([-3.2, 2.2], 'floating', 15, 'fixed'), txt([i.j === 0 ? -3 : 3, -2.6], 'one swing, stop', 14, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => oaCard(o, i)) }),
  truth: ({ opts }) => opts.indexOf('opp'),
  reveal: (i) => {
    const net = oaNet(i);
    return [...astro([0, 0.1], net * DEG, oaPh(i, true), 1.1, 'truth', 0.85), ...spinArc([0, 0.1], 2.1, net > 0, 'truth'), truthText([0, -2.95], `body ${net > 0 ? '+' : '−'}${n(Math.abs(Math.round(net)))}°, then rests`, 16)];
  },
  hints: (i) => {
    const half = last(bodyAlong([oaPh(i, false), oaPh(i, false).map((x, k) => (x + oaPh(i, true)[k]!) / 2)] as [number, number][])).th;
    return [
      [ring([0, 0.3], 2.2), note([-3.2, 1.5], 'L stays 0', 15)],
      [note([3.2, 1.5], 'arm + body:', 14), note([3.2, 0.95], 'total spin 0', 14)],
      [note([-3.2, -1.0], 'arm stops:', 14), note([-3.2, -1.5], 'body stops', 14)],
      [...astro([0, 0.1], half * DEG, oaPh(i, false).map((x, k) => (x + oaPh(i, true)[k]!) / 2), 1.1, 'hint', 0.7), note([3.2, -1.0], 'half way', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'none', hint: () => [note([0, -2.95], 'the arm pushes the body', 14)] },
    { test: (p, { opts }) => opts[p] === 'same', hint: () => [note([0, -2.95], 'body turns the other way', 14)] },
    { test: (p, { opts }) => opts[p] === 'spin', hint: () => [note([0, -2.95], 'arm stops, body stops', 14)] },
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
type RsCard = Fam | 'tangent' | 'plane' | 'half';
function famCurve(fam: RsCard, q0: V2, b: Box = RS_V): V2[] {
  const N = 80, keep = (ps: V2[]) => ps.filter((p) => inBox(p, b));
  switch (fam) {
    case 'line': { const d = unitP([1, 0.5]); return keep(Array.from({ length: N + 1 }, (_, k) => addP(q0, mulP(d, -9 + (18 * k) / N)))); }
    case 'circle': return circlePts([0, 0], lenP(q0), N);
    case 'ray': { const d = unitP(q0); return keep(Array.from({ length: N + 1 }, (_, k) => mulP(d, 0.05 + (8 * k) / N))); }
    case 'parab': return keep(Array.from({ length: N + 1 }, (_, k) => { const x = -4.5 + (9 * k) / N; return [x, q0[1] + (x * x - q0[0] * q0[0]) / 2] as V2; }));
    case 'hyp': { const c = q0[0] * q0[1], sx = Math.sign(q0[0]) || 1; return keep(Array.from({ length: N + 1 }, (_, k) => { const x = sx * (0.2 + (4.3 * k) / N); return [x, c / x] as V2; })); }
    case 'tangent': case 'plane': case 'half': return [];
  }
}
function rsCard(kind: RsCard, q0: V2, F: F2): Scene2 {
  const els: El2[] = [{ k: 'grid', step: 1, role: 'fixed', opacity: 0.4 }];
  if (kind === 'plane') els.push(poly([[-4.4, -4.4], [4.4, -4.4], [4.4, 4.4], [-4.4, 4.4]], 'given', 1, { closed: true, fill: true, opacity: 0.35 }));
  else if (kind === 'tangent') { const d = unitP(F(q0)); els.push(seg(addP(q0, mulP(d, -12)), addP(q0, mulP(d, 12)), 'given', 5)); }
  else if (kind === 'half') { const d = unitP(F(q0)); els.push(seg(q0, clipTo(addP(q0, mulP(d, 12)), q0), 'given', 5)); }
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
interface RsI { fam: Fam; q0: V2; opts: RsCard[] }
P.push(defineProbe<RsI, number>({
  id: 'nonholonomic.reachable-set/shade-reach', concept: 'nonholonomic.reachable-set', pattern: 'pick-picture',
  prompt: 'Which set can the dot reach?', difficulty: 2,
  generate: (r) => {
    const fam = r.pick(['line', 'circle', 'ray', 'parab', 'hyp'] as Fam[]);
    const q0: V2 = fam === 'parab' ? [r.pick([-1, 1]), r.pick([-1, 0, 1])] : fam === 'line' ? [r.pick([-1, 1]), r.pick([-1, 1])] : [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])];
    const others = r.shuffle((['circle', 'ray', 'parab', 'line', 'hyp'] as Fam[]).filter((f) => f !== fam)).slice(0, 1);
    // for a constant field the tangent line IS the curve, so its decoy is the half-line (u ≥ 0 only)
    const opts = r.shuffle([fam, fam === 'line' ? 'half' : 'tangent', 'plane', ...others] as RsCard[]);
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
    { test: (p, { opts }) => opts[p] === 'tangent', hint: ({ fam }) => [note([-5.5, -1.0], fam === 'ray' ? 'speed is 0 at origin' : 'arrows turn as it moves', 14)] },
    { test: (p, { opts }) => opts[p] === 'half', hint: () => [note([-5.5, -1.0], 'u may be negative', 14)] },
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
/** For the systems that reach everything: a two-leg path (first g₁, then g₂) from q₀ to one target off q₀'s g₁ curve. */
function rs2Path(sys: Sys2, q0: V2, tg: V2[]): El2[] {
  if (sys === 'rot2' || sys === 'horiz') return [];
  const t = tg.find((q) => (sys === 'rotrad' ? Math.abs(lenP(q) - lenP(q0)) > 0.3 : Math.abs(q[1] - q0[1]) > 0.3 && (sys === 'xy' || Math.abs(q[0]) > 0.3)));
  if (!t) return [];
  let leg1: V2[], leg2: V2[];
  if (sys === 'rotrad') {
    const a0 = Math.atan2(q0[1], q0[0]), a1 = a0 + wrap(Math.atan2(t[1], t[0]) - a0), c = mulP(unitP(t), lenP(q0));
    leg1 = circlePts([0, 0], lenP(q0), 32, a0, a1); leg2 = [c, t];
  } else { const c: V2 = [t[0], q0[1]]; leg1 = [q0, c]; leg2 = [c, t]; }
  const mid = last(leg1);
  return [poly(leg1, 'truth', 3.5), poly(leg2, 'truth', 3.5), arr(leg2[0]!, addP(leg2[0]!, mulP(unitP(subP(t, leg2[0]!)), Math.min(0.8, dst(t, leg2[0]!)))), 'truth', undefined, 3),
    txt(addP(mid, [0.35, 0.35]), 'g₁ then g₂', 13, 'truth')];
}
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
  // arrows are left out next to the targets and q₀ so the dots and letters stay readable
  scene: ({ sys, q0, tg }) => scene2(RS2_V, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
    ...quiver(SYS2[sys].g1, gridPts(-4, 4, -4, 4, 1).filter((p) => [q0, ...tg].every((t) => dst(p, t) > 0.55)), 'given', 0.4, 1.5, 1.6),
    ...quiver(SYS2[sys].g2, gridPts(-4, 4, -4, 4, 1, 0.5).filter((p) => [q0, ...tg].every((t) => dst(p, t) > 0.55)), 'accent', 0.38, 1.2),
    pt(q0, 'given', 9, 'q₀'), ...tg.map((q, k) => pt(q, 'fixed', 8, LET(k))),
    txt([-6, 3.6], SYS2[sys].t1, 16), txt([-6, 2.8], SYS2[sys].t2, 16, 'accent'), txt([-6, 2.0], 'u₁, u₂ any', 15)),
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ sys, q0, tg }) => tg.filter((q) => SYS2[sys].on(q0, q)).length,
  reveal: ({ sys, q0, tg }) => [
    ...(sys === 'rot2' ? [circ([0, 0], lenP(q0), 'truth', { width: 3 })] : sys === 'horiz' ? [seg([-4.5, q0[1]], [4.5, q0[1]], 'truth', 3)] : [poly([[-4.4, -4.4], [4.4, -4.4], [4.4, 4.4], [-4.4, 4.4]], 'truth', 1, { closed: true, fill: true, opacity: 0.2 })]),
    ...tg.filter((q) => SYS2[sys].on(q0, q)).map((q) => truthPoint(q)),
    ...rs2Path(sys, q0, tg),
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
  prompt: 'How many independent quantities can never change?', difficulty: 3,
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
  // reveal: what stays fixed, drawn — the circle centre (locked), the line's offset and the heading (straight), the spot (spin)
  reveal: ({ veh, p0, ghosts }) => {
    const c0: V2 = [p0.x, p0.y], cc = addP(c0, mulP(perpP(u2(p0.t)), 2)), d = u2(p0.t);
    const foot = mulP(perpP(d), dotP(c0, perpP(d)));   // closest point of the drive line to the origin
    return [
      truthText([0, -3.5], veh === 'car' ? 'none: any pose' : veh === 'straight' ? 'θ and offset' : veh === 'spin' ? 'x and y' : 'centre (x, y)', 18),
      ...(veh === 'locked' ? [circ(cc, 2, 'truth', { width: 2.5 }), truthPoint(cc, 'centre fixed'), ...ghosts.slice(0, 2).map((g) => seg([g.x, g.y], cc, 'truth', 1.5, true))]
        : veh === 'straight' ? [seg(addP(c0, mulP(d, -9)), addP(c0, mulP(d, 9)), 'truth', 2.5), seg([0, 0], foot, 'truth', 2, true), truthPoint([0, 0]), lenP(foot) > 0.05 ? txt(addP(mulP(foot, 0.5), mulP(d, 0.6)), 'offset fixed', 13, 'truth') : txt(mulP(perpP(d), 1.1), 'offset 0 fixed', 13, 'truth'),
          truthArrow(addP(c0, mulP(perpP(d), -0.8)), addP(addP(c0, mulP(perpP(d), -0.8)), mulP(d, 1.3)), 'θ fixed')]
        : veh === 'spin' ? [truthPoint(c0, 'x, y fixed')] : []),
    ];
  },
  hints: ({ veh, p0, ghosts }) => [
    [ring([p0.x, p0.y], 0.9)],
    [note([4.6, -3.6], 'compare the ghosts', 14)],
    [note([-4.8, 2.6], veh === 'car' ? 'headings all differ?' : veh === 'spin' ? 'positions all differ?' : 'headings all differ?', 14)],
    veh === 'locked' ? [...[p0, ...ghosts].map((g) => seg([g.x, g.y], addP([p0.x, p0.y], mulP(perpP(u2(p0.t)), 2)), 'hint', 1.5, true)), note([-4.8, 1.9], 'same distance?', 14)]
      : [seg([p0.x, p0.y], [ghosts[0]!.x, ghosts[0]!.y], 'hint', 2, true), note([ghosts[0]!.x, ghosts[0]!.y + 0.8], `Δθ = ${n(Math.round(wrap(ghosts[0]!.t - p0.t) / DEG))}°`, 13)],
  ],
  misconceptions: [
    { test: (p, { veh }) => veh === 'car' && p > 0, hint: () => [note([0, -2.9], 'no slide ≠ stuck', 14)] },
    { test: (p, { veh }) => veh !== 'car' && p === 0, hint: () => [note([0, -2.9], 'some combination stays fixed', 14)] },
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
// al: the integrating factor α with αω = ∇h (α = 1 when ω is already a gradient).
const ROWS_IF: { t: string; w: F2; lev: LFam; perp: LFam; al: (p: V2) => number; at: string }[] = [
  { t: 'ω = (y, −x)', w: ([x, y]) => [y, -x], lev: 'rays', perp: 'circles', al: ([x, y]) => 1 / (x * x + y * y), at: 'α = 1/(x² + y²)' },
  { t: 'ω = (x, y)', w: ([x, y]) => [x, y], lev: 'circles', perp: 'rays', al: () => 1, at: 'α = 1' },
  { t: 'ω = (y, x)', w: ([x, y]) => [y, x], lev: 'hypXY', perp: 'hypD', al: () => 1, at: 'α = 1' },
  { t: 'ω = (x, −y)', w: ([x, y]) => [x, -y], lev: 'hypD', perp: 'hypXY', al: () => 1, at: 'α = 1' },
  { t: 'ω = (1, 2)', w: () => [1, 2], lev: 'lin12', perp: 'lin21', al: () => 1, at: 'α = 1' },
];
const IF_PTS: V2[] = [[2, 1], [-1, 2], [-2, -2]];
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
  reveal: ({ row }) => {
    const R = ROWS_IF[row]!;
    return [...lfam(R.lev).map((e) => ({ ...e, role: 'truth' as Role })),
      // ω and ∇h = αω at three points: same line, lengths differ by α
      ...IF_PTS.flatMap((q, j): El2[] => [arr(q, addP(q, mulP(R.w(q), 0.55)), 'accent', j === 0 ? 'ω' : undefined, 4.5), arr(q, addP(q, mulP(R.w(q), 0.55 * R.al(q))), 'truth', j === 0 ? '∇h' : undefined, 2.5)]),
      truthText([-6.7, -3.0], R.at, 18), truthText([-6.7, -3.8], '∇h = αω', 16)];
  },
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
// The picture: one gauge per coordinate, with the states reached from q₀ drawn across them (one line per state).
// The p hidden h's are coordinates here, so their gauges never move; the motion fills the other n − p.
// n − k ≥ 2 inputs, so 0 < p < k is possible (with one input, k = n − 1, the motion is a curve and p = k).
interface DimI { n: number; k: number; p: number; lock: number[]; st: number[][] }
const dimX = (nn: number, j: number) => -((nn - 1) * 1.35) / 2 + j * 1.35;
const dimY = (v: number) => -0.2 + 1.35 * v;
P.push(defineProbe<DimI, number>({
  id: 'nonholonomic.partially-holonomic/surface-dimension', concept: 'nonholonomic.partially-holonomic', pattern: 'count',
  prompt: 'What dimension is the set it lives on?', difficulty: 3,
  generate: (r) => {
    const nn = r.int(4, 6), k = r.int(2, Math.min(3, nn - 2)), p = r.int(1, k - 1);
    const lock = r.shuffle(Array.from({ length: nn }, (_, j) => j)).slice(0, p).sort((a, b) => a - b);
    const fixedV = Array.from({ length: nn }, () => cl(r.uniform(-0.6, 0.6)));
    const st = Array.from({ length: 6 }, () => Array.from({ length: nn }, (_, j) => (lock.includes(j) ? fixedV[j]! : cl(r.uniform(-1, 1)))));
    return { n: nn, k, p, lock, st };
  },
  scene: ({ n: nn, k, st }) => scene2([-6, -3.4, 6, 3.4],
    ...Array.from({ length: nn }, (_, j): El2[] => [seg([dimX(nn, j), dimY(-1.1)], [dimX(nn, j), dimY(1.1)], 'fixed', 3), txt([dimX(nn, j), -2.15], `q_${j + 1}`, 18)]).flat(),
    ...st.flatMap((v, s): El2[] => { const pts = v.map((y, j): V2 => [dimX(nn, j), dimY(y)]), role: Role = s === 0 ? 'accent' : 'given';
      return [poly(pts, role, s === 0 ? 2.5 : 1.2, s === 0 ? {} : { opacity: 0.45 }), ...pts.map((q) => pt(q, role, s === 0 ? 6 : 4))]; }),
    txt([-3.6, 2.9], `q ∈ R^${nn}`, 18), txt([2.4, 2.9], `${k} constraints ω q̇ = 0`, 17),
    txt([dimX(nn, 0) - 0.6, dimY(st[0]![0]!)], 'q₀', 15, 'accent'), txt([0, -2.85], 'states reached from q₀', 14, 'fixed')),
  widget: ({ n: nn }) => ({ k: 'count', max: nn + 1, start: 0 }),
  truth: ({ n: nn, p }) => nn - p,
  reveal: ({ n: nn, p, lock, st }) => [
    ...lock.flatMap((j, m): El2[] => [circ([dimX(nn, j), dimY(st[0]![j]!)], 0.45, 'truth', { width: 2.5 }), txt([dimX(nn, j), dimY(1.1) + 0.35], `h_${m + 1} fixed`, 13, 'truth')]),
    ...Array.from({ length: nn }, (_, j) => j).filter((j) => !lock.includes(j)).map((j) => seg([dimX(nn, j), dimY(-1.1)], [dimX(nn, j), dimY(1.1)], 'truth', 4)),
    truthText([4.95, 0.4], `${nn} − ${p} = ${nn - p}`, 22),
  ],
  hints: ({ n: nn, k, p, lock, st }) => [
    [box([0, dimY(0)], nn * 1.35 + 0.4, 3.4)],
    [note([-4.4, 1.9], 'any gauge stuck?', 14)],
    [note([4.4, 1.9], `between ${nn - k} and ${nn}`, 15)],
    [...lock.map((j) => ring([dimX(nn, j), dimY(st[0]![j]!)], 0.45)), note([4.4, 1.3], `${nn} − ${p === 1 ? 'one' : 'two'} stuck`, 15)],
  ],
  misconceptions: [
    { test: (v, { n: nn, k }) => v === nn - k, hint: () => [note([0, -3.3], 'count gauges that move', 14)] },
    { test: (v, { n: nn }) => v === nn, hint: () => [note([0, -3.3], 'some gauges never move', 14)] },
    { test: (v, { p }) => v === p, hint: () => [note([0, -3.3], 'count the free ones', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.completely-nonholonomic ═════════════════════════
type Reg = 'curve' | 'surface' | 'fill';
type HKind = 'holo' | 'partly' | 'complete';
const HK_T: Record<HKind, [string, string]> = { holo: ['holonomic', 'p = k'], partly: ['partly holonomic', '0 < p < k'], complete: ['completely nonholonomic', 'p = 0'] };
interface CnI { reg: Reg; k: number; paths: V3[][]; order: HKind[] }
const cnP = (reg: Reg) => (reg === 'fill' ? 0 : reg === 'surface' ? 1 : 2);   // hidden h's: p = 3 − dim
const cnKind = ({ reg, k }: { reg: Reg; k: number }): HKind => { const p = cnP(reg); return p === 0 ? 'complete' : p === k ? 'holo' : 'partly'; };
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
    // Only cases possible in n = 3: k = 2 leaves one input field (its reachable set is a curve, p = 2 = k);
    // k = 1 leaves two inputs (a surface when they are integrable, p = 1 = k; all of space when not, p = 0).
    // Partly holonomic (0 < p < k) needs n ≥ 4, so here it is only ever a distractor.
    const [reg, k] = r.pick([['curve', 2], ['surface', 1], ['fill', 1]] as [Reg, number][]);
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
  reveal: (i) => [...regEls(i.reg, 'truth', 1), { k: 'text3', at: [0, 0, -0.5], text: cnP(i.reg) === 0 ? 'p = 0' : `p = ${cnP(i.reg)} = k`, role: 'truth', size: 20 }],
  hints: ({ reg }) => [
    [ring3(CN_START[reg], 0.3)],
    [note3([0, 0, 2.8], 'region’s dimension?')],
    [{ k: 'text3', at: [0, 0, 2.55], text: 'dim = 3 − p', role: 'hint', size: 16 }],
    [{ k: 'text3', at: [0, 0, 2.3], text: reg === 'fill' ? 'fills space: dim 3' : reg === 'surface' ? 'a surface: dim 2' : 'a curve: dim 1', role: 'hint', size: 15 }],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'complete' && i.reg !== 'fill', hint: () => [note3([0, 0, -0.4], 'stuck on a set: hidden h')] },
    { test: (p, i) => i.order[p] !== 'complete' && i.reg === 'fill', hint: () => [note3([0, 0, -0.4], 'everything reachable: p = 0')] },
    { test: (p, i) => i.order[p] === 'partly' && i.reg !== 'fill', hint: (i) => [note3([0, 0, -0.4], `here p = ${cnP(i.reg)} = k`)] },
  ],
}));

// A coin rolling on a table: how many quantities of (x, y, θ, φ) stay fixed?
type Coin = 'free' | 'straight' | 'pivot';
const COIN: Record<Coin, { t: string; keep: number; rev: string }> = {
  // straight at heading θ: θ, the side offset −x sinθ + y cosθ and s − Rφ (s = x cosθ + y sinθ) stay fixed
  free: { t: 'rolls and turns', keep: 0, rev: 'none: all reachable' }, straight: { t: 'rolls, cannot turn', keep: 3, rev: 'θ, side, s − Rφ' }, pivot: { t: 'turns, cannot roll', keep: 3, rev: 'x, y, φ' },
};
/** Contact-point pictures: the line a straight roller can reach, and a roll–turn–roll–turn path back beside the start. */
const coinLine = (th: number): V3[] => [[cl(-2 * Math.cos(th)), cl(-2 * Math.sin(th)), 0.02], [cl(2 * Math.cos(th)), cl(2 * Math.sin(th)), 0.02]];
const coinFree = (th: number): V3[] => {
  const out: V3[] = [[0, 0, 0.02]]; let p: V2 = [0, 0];
  [[1.3, 0], [1.3, 2.1], [1.1, 4.2]].forEach(([L, a]) => { p = addP(p, mulP(u2(th + a!), L!)); out.push([cl(p[0]), cl(p[1]), 0.02]); });
  return out;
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
  reveal: ({ coin, th }) => [{ k: 'text3', at: [0, 0, -0.6], text: COIN[coin].rev, role: 'truth', size: 18 },
    coin === 'straight' ? { k: 'path3', pts: coinLine(th), role: 'truth', width: 4 }
      : coin === 'pivot' ? { k: 'sphere3', c: [0, 0, 0], r: 0.18, role: 'truth', opacity: 0.6 }
      : { k: 'path3', pts: coinFree(th), role: 'truth', width: 4 }],
  hints: ({ coin, th }) => [
    [ring3([0, 0, 0], 0.3)],
    [{ k: 'text3', at: [0, 0, -0.95], text: coin === 'free' ? 'roll + turn + roll…' : 'which never move?', role: 'hint', size: 14 }],
    [{ k: 'text3', at: [0, 0, -1.25], text: coin === 'free' ? 'loops reach anywhere' : 'one input only', role: 'hint', size: 14 }],
    [{ k: 'text3', at: [0, 0, -1.55], text: coin === 'free' ? 'park it anywhere?' : coin === 'pivot' ? 'x stays, y stays…' : 'θ stays…', role: 'hint', size: 14 },
      coin === 'straight' ? { k: 'path3', pts: coinLine(th), role: 'hint', width: 3 }
        : coin === 'pivot' ? ring3([0, 0, 0], 0.15)
        : { k: 'path3', pts: coinFree(th).slice(0, 3), role: 'hint', width: 3 }],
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
    txt([-3.4, 3.0], `q ∈ R^${nn}`, 20), txt([2.4, 3.0], `${k} constraint${k > 1 ? 's' : ''}`, 20, 'accent'),
    { k: 'matrix', at: [-2.4, 2.2], rows: Array.from({ length: k }, () => Array.from({ length: nn }, () => '•')), cell: 30, role: 'accent' },
    txt([-3.4, 2.0 - k * 0.2], 'ω(q) =', 18, 'accent'),
    txt([0, -1.6], 'ω(q) q̇ = 0', 20), txt([0, -2.5], 'q̇ = g₁u₁ + … + g_m u_m', 18)),
  widget: ({ n: nn }) => ({ k: 'count', max: nn + 2, start: 0 }),
  truth: ({ n: nn, k }) => nn - k,
  live: (_i, p) => Array.from({ length: Math.max(0, Math.min(8, p)) }, (_, j): El2 => txt([-3.5 + j * 1.0, -3.3], `u_${j + 1}`, 15, 'pred')),
  reveal: ({ n: nn, k }) => [truthText([0, -3.25], `m = ${nn} − ${k} = ${nn - k}`, 22)],
  hints: ({ n: nn, k }) => [
    [box([2.4, 3.0], 3.6, 0.8)],
    // one box per direction of q̇; each constraint row greys out one of them
    [note([4.2, 0.8], 'each row bans 1', 14),
      ...Array.from({ length: nn }, (_, j): El2 => poly([[-3.9 + j * 0.75, -0.95], [-3.35 + j * 0.75, -0.95], [-3.35 + j * 0.75, -0.4], [-3.9 + j * 0.75, -0.4]], j < k ? 'fixed' : 'hint', 2, { closed: true, ...(j < k ? { fill: true, opacity: 0.6 } : {}) })),
      txt([-4.6, -0.68], 'q̇:', 15, 'hint')],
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
      (() => { const R = i.u1 / i.u2, o = addP(c, mulP(u2(i.p0.t + PI / 2), R));
        return [circ(o, Math.abs(R), 'hint', { dash: true, width: 2 }), pt(o, 'hint', 5), seg(o, c, 'hint', 1.5, true), note([-5.2, 0.4], 'radius = u₁ ÷ u₂', 15)]; })(),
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
// Two candidate surfaces through q₀ are drawn: the sphere |q| = 1.5 and the plane z − y = √3. Which one (if any) the
// inputs are trapped on depends on the fields, so the learner has to read the arrows, not just count dots on a surface.
type Sys3 = 'car' | 'heis' | 'sphere' | 'plane';
type Inv = 'S' | 'P' | 'none';
const RC_S = Math.sqrt(0.75), RC_R = 1.5, RC_C = 2 * Math.sqrt(0.75);   // q₀ = (s, −s, s): |q₀| = 1.5, z − y = 2s
const RC_Q0: V3 = [RC_S, -RC_S, RC_S];
const SYS3: Record<Sys3, { t1: string; t2: string; g1: (q: V3) => V3; g2: (q: V3) => V3; inv: Inv; lev: string }> = {
  car: { t1: 'g₁ = (cos θ, sin θ, 0)', t2: 'g₂ = (0, 0, 1)', g1: (q) => [Math.cos(q[2]), Math.sin(q[2]), 0], g2: () => [0, 0, 1], inv: 'none', lev: 'no hidden h' },
  heis: { t1: 'g₁ = (1, 0, −y)', t2: 'g₂ = (0, 1, x)', g1: (q) => [1, 0, -q[1]], g2: (q) => [0, 1, q[0]], inv: 'none', lev: 'no hidden h' },
  sphere: { t1: 'g₁ = (0, −z, y)', t2: 'g₂ = (z, 0, −x)', g1: (q) => [0, -q[2], q[1]], g2: (q) => [q[2], 0, -q[0]], inv: 'S', lev: '|q| fixed' },
  plane: { t1: 'g₁ = (1, 0, 0)', t2: 'g₂ = (0, 1, 1)', g1: () => [1, 0, 0], g2: () => [0, 1, 1], inv: 'P', lev: 'z − y fixed' },
};
const rcOnS = (q: V3) => Math.abs(Math.hypot(...q) - RC_R) < 1e-3;
const rcOnP = (q: V3) => Math.abs(q[2] - q[1] - RC_C) < 1e-3;
const rcOn = (sys: Sys3, q: V3) => (SYS3[sys].inv === 'S' ? rcOnS(q) : SYS3[sys].inv === 'P' ? rcOnP(q) : true);
/** The nearest point of the trapping surface (for the hint segments). */
const rcProj = (inv: Inv, q: V3): V3 => {
  if (inv === 'S') { const m = Math.hypot(...q); return [q[0] * RC_R / m, q[1] * RC_R / m, q[2] * RC_R / m]; }
  const d = (RC_C - (q[2] - q[1])) / 2; return [q[0], q[1] - d, q[2] + d];
};
interface RcI { sys: Sys3; q0: V3; tg: V3[] }
P.push(defineProbe<RcI, number>({
  id: 'nonholonomic.reachability-as-controllability/steer-targets', concept: 'nonholonomic.reachability-as-controllability', pattern: 'count',
  prompt: 'How many targets can the inputs reach?', difficulty: 3,
  generate: (r) => {
    const sys = r.pick(['car', 'heis', 'sphere', 'plane', 'sphere', 'plane'] as Sys3[]), q0 = RC_Q0, inv = SYS3[sys].inv;
    // kinds of target: on the sphere only, on the plane only, on neither
    // the two surfaces always hold different numbers of targets, so picking the wrong surface gives the wrong count
    const nOn = r.int(1, 2), nOther = 3 - nOn;
    const kinds: ('S' | 'P' | 'O')[] = inv === 'S' ? [...Array(nOn).fill('S'), ...Array(nOther).fill('P')] : inv === 'P' ? [...Array(nOn).fill('P'), ...Array(nOther).fill('S')] : r.shuffle(['S', 'P', r.pick(['S', 'P'] as const)]);
    while (kinds.length < 4) kinds.push('O');
    const tg: V3[] = [];
    for (const kd of kinds) {
      for (let tries = 0; tries < 400; tries++) {
        let q: V3;
        if (kd === 'P') { const y = r.pick([-2, -1.5, -1, -0.5, 0, 0.5]); q = [r.int(-2, 2), y, cl(y + RC_C)]; }
        else { const a = r.uniform(0, 2 * PI), e = r.uniform(-0.9, 0.9), R = kd === 'S' ? RC_R : r.pick([0.6, 2.6]); q = [cl(R * Math.cos(e) * Math.cos(a)), cl(R * Math.cos(e) * Math.sin(a)), cl(R * Math.sin(e))]; }
        const offS = Math.abs(Math.hypot(...q) - RC_R) > 0.6, offP = Math.abs(q[2] - q[1] - RC_C) > 0.8;
        if ((kd === 'S' && !offP) || (kd === 'P' && !offS) || (kd === 'O' && !(offS && offP)) || Math.abs(q[2]) > 2.6) continue;
        if (Math.hypot(q[0] - q0[0], q[1] - q0[1], q[2] - q0[2]) < 1 || tg.some((t) => Math.hypot(t[0] - q[0], t[1] - q[1], t[2] - q[2]) < 1)) continue;
        tg.push(q); break;
      }
    }
    return { sys, q0, tg: r.shuffle(tg) };
  },
  scene: ({ sys, q0, tg }) => {
    const S = SYS3[sys], a1 = S.g1(q0), a2 = S.g2(q0), nr = (v: V3): V3 => { const m = Math.hypot(...v) || 1; return [v[0] / m * 1.3, v[1] / m * 1.3, v[2] / m * 1.3]; };
    const zl = sys === 'car' ? 'θ' : 'z';
    const drop = (q: V3, role: Role): El3[] => [{ k: 'segment3', a: q, b: [q[0], q[1], 0], role, width: 1.2, dash: true }, { k: 'point3', at: [q[0], q[1], 0], role, size: 0.035 }];
    return scene3([
      { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 5, role: 'fixed', label: 'x' }, { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 5, role: 'fixed', label: 'y' },
      { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 5, role: 'fixed', label: zl },
      { k: 'sphere3', c: [0, 0, 0], r: RC_R, role: 'fixed', opacity: 0.12 },
      { k: 'plane3', point: q0, normal: [0, -1, 1], size: 4, role: 'given', opacity: 0.07 },
      { k: 'text3', at: [0, 0, -1.75], text: '|q| = 1.5', size: 14, role: 'fixed' },
      { k: 'text3', at: [-2.2, 1.0, 1.0 + RC_C], text: `${zl} − y = 1.73`, size: 14, role: 'given' },
      { k: 'point3', at: q0, role: 'given', size: 0.09, label: 'q₀' }, ...drop(q0, 'given'),
      { k: 'arrow3', from: q0, to: [q0[0] + nr(a1)[0], q0[1] + nr(a1)[1], q0[2] + nr(a1)[2]], role: 'accent', label: 'g₁' },
      { k: 'arrow3', from: q0, to: [q0[0] + nr(a2)[0], q0[1] + nr(a2)[1], q0[2] + nr(a2)[2]], role: 'accent', label: 'g₂' },
      ...tg.flatMap((q, k): El3[] => [{ k: 'point3', at: q, role: 'fixed', size: 0.08, label: LET(k) }, ...drop(q, 'fixed')]),
      { k: 'text3', at: [0, 0, 2.95], text: S.t1, size: 16, role: 'accent' }, { k: 'text3', at: [0, 0, 2.6], text: S.t2, size: 16, role: 'accent' },
    ], { distance: 9, target: [0, 0, 0.2], yaw: 0.7, pitch: 0.35 });
  },
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ sys, tg }) => tg.filter((q) => rcOn(sys, q)).length,
  reveal: ({ sys, q0, tg }) => [
    ...(SYS3[sys].inv === 'S' ? [{ k: 'sphere3', c: [0, 0, 0], r: RC_R, role: 'truth', opacity: 0.18 } as El3] : SYS3[sys].inv === 'P' ? [{ k: 'plane3', point: q0, normal: [0, -1, 1], size: 4.5, role: 'truth', opacity: 0.2 } as El3] : []),
    ...tg.filter((q) => rcOn(sys, q)).map((q): El3 => ({ k: 'point3', at: q, role: 'truth', size: 0.12 })),
    { k: 'text3', at: [0, 0, -2.2], text: SYS3[sys].lev, role: 'truth', size: 18 },
  ],
  hints: ({ sys, q0, tg }) => {
    const inv = SYS3[sys].inv, a2 = SYS3[sys].g2(q0), m = Math.hypot(...a2);
    return [
      [ring3(q0, 0.35), { k: 'text3', at: [0, 0, 2.2], text: 'sphere or plane?', role: 'hint', size: 14 }],
      [{ k: 'text3', at: [0, 0, 1.85], text: 'arrows stay on?', role: 'hint', size: 14 }],
      [{ k: 'text3', at: [0, 0, 1.5], text: inv === 'S' ? '|q| never changes' : inv === 'P' ? 'z − y never changes' : 'g₂ leaves both', role: 'hint', size: 14 }],
      inv === 'none'
        ? [{ k: 'arrow3', from: q0, to: [q0[0] + (1.6 * a2[0]) / m, q0[1] + (1.6 * a2[1]) / m, q0[2] + (1.6 * a2[2]) / m], role: 'hint' }, { k: 'text3', at: [0, 0, 1.15], text: 'nothing traps it', role: 'hint', size: 14 }]
        : [...tg.map((q): El3 => ({ k: 'segment3', a: q, b: rcProj(inv, q), role: 'hint', width: 3 })), { k: 'text3', at: [0, 0, 1.15], text: 'gap to surface', role: 'hint', size: 14 }],
    ];
  },
  misconceptions: [
    { test: (v, { sys, tg }) => SYS3[sys].inv !== 'none' && v !== tg.filter((q) => rcOn(sys, q)).length && v === tg.filter((q) => (SYS3[sys].inv === 'S' ? rcOnP(q) : rcOnS(q))).length, hint: () => [note3([0, 0, -1.4], 'wrong surface: follow arrows')] },
    { test: (v, { sys, tg }) => SYS3[sys].inv !== 'none' && v === tg.length, hint: () => [note3([0, 0, -1.4], 'a hidden h traps it')] },
    { test: (v, { sys }) => SYS3[sys].inv === 'none' && v < 4, hint: () => [note3([0, 0, -1.4], 'loops steer it anywhere')] },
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
    const t = gpTruth(i), first = t[6]!, C = loopCorners(i.order, i.amp);
    // Legs 1 and 2 side by side: the same arm swing turns the body more when the other arm hangs down
    // (smaller inertia) than when it is raised.
    const legDeg = [t[6]! - t[0]!, t[12]! - t[6]!].map((d) => d * GP.Y);
    const mini = (k: number): El2[] => {
      const c: V2 = [3 * k + 1.5, 3.3], ph = [(C[k]![0] + C[k + 1]![0]) / 2, (C[k]![1] + C[k + 1]![1]) / 2], d = legDeg[k]!;
      const more = Math.abs(d) >= Math.abs(legDeg[1 - k]!);
      return [...astro(c, 0, ph, 0.5, 'hint'), ...arcArrow(c, 1.0, PI / 2, PI / 2 + 2 * d * DEG, 'hint', 2.5),
        txt([c[0] + 1.25, 3.75], `${d > 0 ? '+' : '−'}${n(Math.abs(Math.round(d)))}°`, 13, 'hint'),
        txt([c[0], 2.2], k === 0 ? 'other arm down' : 'other arm up', 12, 'hint'), txt([c[0] + 1.25, 3.1], more ? 'turns more' : 'turns less', 12, 'hint')];
    };
    return [
      [ring([-5.2, 1.0], 1.7)],
      [nudge([1.5, 0], [1.5, first > 0 ? 1.4 : -1.4], first > 0 ? 'body ccw' : 'body cw'), note([1.5, first > 0 ? -0.6 : 0.6], 'opposite the arm', 13)],
      [note([10.5, 3.6], 'ends ≠ 0', 16), ...mini(0), ...mini(1)],
      [poly(t.slice(0, 13).map((y, k): V2 => [k / 2, y]), 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(last(p)) < 0.25 && Math.abs(last(gpTruth(i))) > 0.6, hint: () => [note([6, 3.6], 'a loop leaves a net turn', 14)] },
    { test: (p, i) => Math.sign(last(p)) === -Math.sign(last(gpTruth(i))) && Math.abs(last(p)) > 0.3, hint: () => [note([6, 3.6], 'net turn: other sign', 14)] },
  ],
}));

// The same arm loop run backwards, run twice, or started from another corner: what is the net body turn?
type GrAsk = 'reversed' | 'twice' | 'corner';
interface GrI { order: 'RL' | 'LR'; amp: number; ask: GrAsk; c: number }
const gpNet = (i: { order: 'RL' | 'LR'; amp: number }) => Math.round(last(bodyAlong(loopCorners(i.order, i.amp))).th);
/** Arm-angle corners of the loop that is asked about. */
const grCorners = ({ order, amp, ask, c }: GrI): [number, number][] => {
  const L = loopCorners(order, amp);
  if (ask === 'reversed') return loopCorners(order === 'RL' ? 'LR' : 'RL', amp);
  if (ask === 'twice') return [...L, ...L.slice(1)];
  const b = L.slice(0, 4), r = [...b.slice(c), ...b.slice(0, c)];
  return [...r, r[0]!];
};
const grTruth = (i: GrI) => Math.round(last(bodyAlong(grCorners(i))).th);
const GR_K = 2.6 * 1.5;   // world units per astronaut unit (the line is in degrees)
const GR_ASK: Record<GrAsk, string> = { reversed: 'reversed: ?', twice: 'twice: ?', corner: 'new start: ?' };
P.push(defineProbe<GrI, number>({
  id: 'nonholonomic.geometric-phase/reverse-loop', concept: 'nonholonomic.geometric-phase', pattern: 'place-point',
  prompt: 'Loop reversed: what is the net turn?', difficulty: 3,
  promptFor: ({ ask }) => (ask === 'reversed' ? 'Loop reversed: what is the net turn?' : ask === 'twice' ? 'Loop run twice: what is the net turn?' : 'New start corner: what is the net turn?'),
  generate: (r) => ({ order: r.pick(['RL', 'LR'] as const), amp: r.pick([90, 100, 120]), ask: r.pick(['reversed', 'twice', 'corner'] as GrAsk[]), c: r.int(1, 3) }),
  scene: (i) => {
    const net = gpNet(i), rev = i.order === 'RL' ? 'LR' : 'RL';
    return scene2([-66, -21, 66, 51],
      { k: 'numberline', from: -60, to: 60, step: 10, role: 'fixed' }, txt([0, 7.5], 'net body turn (°)', 16, 'fixed'),
      ...astro([-36, 22.5], net * DEG, [0, 0], GR_K * 2.2), ...astro([-36, 22.5], 0, [0, 0], GR_K * 2.2, 'fixed', 0.35),
      ...loopPanel([-61.5, 33], 9, i.order, 'accent', 0, true), txt([-36, 45], `this loop: ${net > 0 ? '+' : '−'}${Math.abs(net)}°`, 18, 'accent'),
      ...(i.ask === 'reversed' ? loopPanel([21, 33], 9, rev, 'given', 0, true) : loopPanel([21, 33], 9, i.order, 'given', i.ask === 'corner' ? i.c : 0, true)),
      ...(i.ask === 'twice' ? [txt([33.5, 37.5], '× 2', 22)] : []), txt([39, 45], GR_ASK[i.ask], 18),
      ...astro([39, 22.5], 0, [0, 0], GR_K * 2.2, 'fixed', 0.35));
  },
  widget: () => ({ k: 'value', min: -60, max: 60, step: 1, start: 0, display: 'numberline' }),
  tolerance: 2,
  truth: grTruth,
  live: (_i, p) => astro([39, 22.5], p * DEG, [0, 0], GR_K * 2.2, 'pred', 0.8),
  reveal: (i) => [truthPoint([grTruth(i), 0], `${n(grTruth(i))}°`), ...astro([39, 22.5], grTruth(i) * DEG, [0, 0], GR_K * 2.2, 'truth', 0.6)],
  hints: (i) => {
    const net = gpNet(i), sg = i.ask === 'reversed' ? -Math.sign(net) : Math.sign(net);
    return [
      [ring([25.5, 37.5], 10.5)],
      [note([39, -9], i.ask === 'reversed' ? 'same path, backwards' : i.ask === 'twice' ? 'loop after loop' : 'same loop again', 15)],
      [i.ask === 'twice' ? bracket(Math.min(net, 60 * sg), Math.max(net, 60 * sg)) : bracket(sg > 0 ? 0 : -60, sg > 0 ? 60 : 0)],
      i.ask === 'reversed' ? [note([39, -14], 'every step undone', 15)]
        : i.ask === 'twice' ? [mark([net, 0], 'one loop'), note([39, -14], 'each loop adds', 15)]
        : [note([39, -14], 'start is irrelevant', 15)],
    ];
  },
  misconceptions: [
    { test: (v, i) => i.ask === 'reversed' && Math.abs(v - gpNet(i)) <= 2, hint: () => [note([0, -16.5], 'reversing flips each step', 14)] },
    { test: (v, i) => i.ask === 'twice' && Math.abs(v - gpNet(i)) <= 2, hint: () => [note([0, -16.5], 'the second loop adds again', 14)] },
    { test: (v, i) => i.ask === 'corner' && Math.abs(v + gpNet(i)) <= 2, hint: () => [note([0, -16.5], 'same direction, same turn', 14)] },
    { test: (v) => Math.abs(v) <= 2, hint: () => [note([0, -16.5], 'a loop leaves a turn', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.drift-free-system ═════════════════════════
type DfK = 'free' | 'rot' | 'right' | 'down';
// ft: the drift written with its numbers, so the 5-second motion can be worked out (arrows are drawn as the 1-second step)
const DF: Record<DfK, { t: string; ft: string; f: F2 | null; go: (q: V2) => V2 }> = {
  free: { t: 'q̇ = g₁u₁ + g₂u₂', ft: '', f: null, go: (q) => q },
  rot: { t: 'q̇ = f(q) + g u', ft: 'f: ¼ turn per 5 s', f: ([x, y]) => [(-PI / 10) * y, (PI / 10) * x], go: ([x, y]) => [-y, x] },
  right: { t: 'q̇ = f + g u', ft: 'f = (0.4, 0)', f: () => [0.4, 0], go: ([x, y]) => [x + 2, y] },
  down: { t: 'q̇ = f + g u', ft: 'f = (0, −0.3)', f: () => [0, -0.3], go: ([x, y]) => [x, y - 1.5] },
};
interface DfI { kind: DfK; q: V2; from: V2 }
P.push(defineProbe<DfI, V2>({
  id: 'nonholonomic.drift-free-system/inputs-off', concept: 'nonholonomic.drift-free-system', pattern: 'place-point',
  prompt: 'Inputs off for 5 s. Where is it?', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['free', 'free', 'free', 'rot', 'right', 'down'] as DfK[]);
    const q: V2 = kind === 'right' ? [r.int(-2, 1), r.int(-2, 2)] : kind === 'down' ? [r.int(-2, 2), r.int(-1, 2)] : [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])];
    return { kind, q, from: [q[0] - r.pick([-2, 2]), q[1] - r.pick([-1.5, 1.5])] };
  },
  scene: ({ kind, q, from }) => scene2([-7.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.5, labels: 2 },
    ...quiver(() => [1, 0], gridPts(-4, 4, -4, 4, 2, 0.5), 'given', 0.35), ...quiver(([x]) => [0, x / 2], gridPts(-4, 4, -4, 4, 2, 1.5), 'given', 0.35),
    ...(DF[kind].f ? [field(DF[kind].f!, 'accent', { scale: 1, region: [-4.5, -4.5, 4.5, 4.5] })] : []),
    { k: 'param', f: (s) => [from[0] + (q[0] - from[0]) * s, from[1] + (q[1] - from[1]) * s + Math.sin(PI * s) * 0.6], from: 0, to: 1, role: 'fixed', width: 2, dash: true },
    pt(q, 'given', 9, 'now'), txt([-6, 3.5], DF[kind].t, 18), txt([-6, 2.6], 'u = 0 for 5 s', 16),
    ...(DF[kind].f ? [txt([-6, 1.8], DF[kind].ft, 15, 'accent')] : []), txt([-6, 1.0], 'g arrows', 14, 'given')),
  widget: () => ({ k: 'point', start: [3.5, -3.5], snap: 0.5 }),
  tolerance: 0.3,
  truth: ({ kind, q }) => clP(DF[kind].go(q)),
  reveal: ({ kind, q }) => [...(DF[kind].f ? [poly(flow(DF[kind].f!, q, 5), 'truth', 3)] : []), truthPoint(clP(DF[kind].go(q)), kind === 'free' ? 'stays' : 'drifted')],
  hints: ({ kind, q }) => [
    [ring(q, 0.5)],
    [note([-6, 0.1], 'g u = 0 now', 15)],
    [note([-6, -0.7], kind === 'free' ? 'any term left?' : 'f has no u', 15)],
    [kind === 'free' ? note([-6, -1.5], 'q̇ = ?', 16) : poly(flow(DF[kind].f!, q, 2), 'hint', 4)],
  ],
  misconceptions: [
    { test: (p, { kind, q }) => kind !== 'free' && dst(p, q) < 0.3, hint: () => [note([-6, -2.4], 'the drift keeps acting', 14)] },
    { test: (p, { kind, q }) => kind === 'free' && dst(p, q) > 0.6, hint: () => [note([-6, -2.4], 'no input, no motion', 14)] },
  ],
}));

const DF_CARDS: { t: string; ok: boolean }[] = [
  { t: 'q̇ = g(q) u', ok: true }, { t: 'q̇ = g₁u₁ + g₂u₂', ok: true }, { t: 'q̇ = A q u', ok: true }, { t: 'q̇ = b u', ok: true }, { t: 'q̇ = (u₁, x u₂)', ok: true },
  { t: 'q̇ = A q + b u', ok: false }, { t: 'q̇ = f(q) + g u', ok: false }, { t: 'q̇ = −q + u', ok: false }, { t: 'q̇ = (1, u)', ok: false },
];
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'nonholonomic.drift-free-system/pick-drift-free', concept: 'nonholonomic.drift-free-system', pattern: 'pick-picture',
  prompt: 'Pick every drift-free system.', difficulty: 2,
  generate: (r) => {
    const good = r.shuffle([0, 1, 2, 3, 4]), bad = r.shuffle([5, 6, 7, 8]), ng = r.int(1, 3);
    return { ids: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) };
  },
  scene: () => scene2([-6, -3, 6, 3],
    txt([0, 2.2], 'set every u = 0', 22), txt([-3, 0.6], 'q̇ = 0 ?', 26),
    pt([2.4, 0.6], 'given', 10), circ([2.4, 0.6], 0.7, 'fixed', { dash: true }), txt([2.4, -0.5], 'stays put?', 15)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-3, -1, 3, 1], txt([0, 0], DF_CARDS[k]!.t, 22))) }),
  truth: ({ ids }) => ids.map((k, i) => (DF_CARDS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([0, -2.2], ids.map((k, i) => (DF_CARDS[k]!.ok ? LET(i) : '')).filter(Boolean).join(' · '), 26)],
  hints: ({ ids }) => {
    const bad = ids.findIndex((k) => !DF_CARDS[k]!.ok);
    return [
      [box([-3, 0.6], 3.4, 1.0)],
      [note([0, -1.2], 'term without u?', 16)],
      [note([0, -1.9], `${ids.filter((k) => DF_CARDS[k]!.ok).length} of 4 fit`, 16)],
      [note([0, -2.6], `${LET(bad)}: u = 0 leaves a term`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => !p.some((i) => DF_CARDS[ids[i]!]!.t === 'q̇ = A q u') && ids.some((k) => DF_CARDS[k]!.t === 'q̇ = A q u'), hint: () => [note([0, -1.2], 'A q u vanishes too', 14)] },
    { test: (p, { ids }) => p.some((i) => !DF_CARDS[ids[i]!]!.ok), hint: () => [note([0, -1.2], 'a term survives u = 0', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.vector-field-rn ═════════════════════════
const VF: { t: string; f: F2 }[] = [
  { t: 'f = (−y, x)', f: ([x, y]) => [-y, x] }, { t: 'f = (y, x)', f: ([x, y]) => [y, x] }, { t: 'f = (x, −y)', f: ([x, y]) => [x, -y] },
  { t: 'f = (1, x)', f: ([x]) => [1, x] }, { t: 'f = (y, 1)', f: ([, y]) => [y, 1] }, { t: 'f = (x + y, y)', f: ([x, y]) => [x + y, y] },
];
interface VfI { f: number; pts: V2[] }
const VF_V: Box = [-8, -4.5, 5, 4.5];
P.push(defineProbe<VfI, V2>({
  id: 'nonholonomic.vector-field-rn/draw-arrow', concept: 'nonholonomic.vector-field-rn', pattern: 'place-vector',
  prompt: 'Draw f’s arrow at the empty dot.', difficulty: 2,
  generate: (r) => {
    const f = r.int(0, VF.length - 1), F = VF[f]!.f, pts: V2[] = [];
    for (let k = 0; k < 300 && pts.length < 4; k++) {
      const p: V2 = [r.int(-3, 2), r.int(-3, 3)], v = F(p);
      if (lenP(v) < 1 || Math.abs(v[0]) > 2.5 || Math.abs(v[1]) > 2.5 || !inBox(addP(p, v), [-4.2, -4.2, 4.2, 4.2]) || pts.some((q) => dst(q, p) < 2)) continue;
      pts.push(p);
    }
    return { f, pts };
  },
  scene: ({ f, pts }) => scene2(VF_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    ...pts.slice(1).flatMap((p): El2[] => [pt(p, 'given', 6), arr(p, addP(p, VF[f]!.f(p)), 'given', undefined, 2.5)]),
    pt(pts[0]!, 'accent', 9, `(${n(pts[0]![0])}, ${n(pts[0]![1])})`), txt([-6.3, 3.4], VF[f]!.t, 22), txt([-6.3, 2.4], 'arrow at q: f(q)', 15)),
  widget: ({ pts }) => ({ k: 'vector', from: pts[0]!, start: addP(pts[0]!, [0.5, 1.5]), snap: 0.5 }),
  truth: ({ f, pts }) => clP(addP(pts[0]!, VF[f]!.f(pts[0]!))),
  reveal: ({ f, pts }) => [truthArrow(pts[0]!, addP(pts[0]!, VF[f]!.f(pts[0]!)), fv(VF[f]!.f(pts[0]!)))],
  hints: ({ f, pts }) => {
    const p = pts[0]!, v = VF[f]!.f(p);
    return [
      [ring(p, 0.45)],
      [note([-6.3, 1.2], `x = ${n(p[0])}, y = ${n(p[1])}`, 15)],
      [note([-6.3, 0.3], v[0] >= 0 ? 'points right' : 'points left', 15)],
      [arr(p, addP(p, [v[0], 0]), 'hint', `${n(v[0])} across`, 2.5)],
    ];
  },
  misconceptions: [
    { test: (q, { f, pts }) => { const v = VF[f]!.f(pts[0]!); return v[0] !== v[1] && dst(q, addP(pts[0]!, [v[1], v[0]])) < 0.2; }, hint: () => [note([-6.3, -1], 'first entry goes across', 14)] },
    { test: (q, { f, pts }) => dst(q, subP(pts[0]!, VF[f]!.f(pts[0]!))) < 0.2, hint: () => [note([-6.3, -1], 'check the signs', 14)] },
  ],
}));

const VFI: { t: string; f: F2; inv: (v: V2) => V2 }[] = [
  { t: 'f = (−y, x)', f: ([x, y]) => [-y, x], inv: ([a, b]) => [b, -a] }, { t: 'f = (y, x)', f: ([x, y]) => [y, x], inv: ([a, b]) => [b, a] },
  { t: 'f = (x, −y)', f: ([x, y]) => [x, -y], inv: ([a, b]) => [a, -b] }, { t: 'f = (x + y, y)', f: ([x, y]) => [x + y, y], inv: ([a, b]) => [a - b, b] },
  { t: 'f = (y, −x)', f: ([x, y]) => [y, -x], inv: ([a, b]) => [-b, a] },
];
P.push(defineProbe<{ f: number; q: V2 }, V2>({
  id: 'nonholonomic.vector-field-rn/find-point', concept: 'nonholonomic.vector-field-rn', pattern: 'place-point',
  prompt: 'Where does f give this arrow?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const f = r.int(0, VFI.length - 1), q: V2 = [r.int(-3, 3), r.int(-3, 3)], v = VFI[f]!.f(q);
      if (k < 200 && (lenP(v) < 1 || Math.abs(v[0]) > 2 || Math.abs(v[1]) > 2 || dst(q, v) < 0.5)) continue;
      return { f, q };
    }
  },
  scene: ({ f, q }) => { const v = VFI[f]!.f(q); return scene2(VF_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    txt([-6.3, 3.4], VFI[f]!.t, 22), poly([[-7.6, -2.6], [-5, -2.6], [-5, 1.6], [-7.6, 1.6]], 'fixed', 1.5, { closed: true }),
    arr(subP([-6.3, -0.5], mulP(v, 0.5)), addP([-6.3, -0.5], mulP(v, 0.5)), 'accent', undefined, 3), txt([-6.3, 1.1], `want ${fv(v)}`, 15, 'accent')); },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ q }) => q,
  reveal: ({ f, q }) => [truthPoint(q, `(${n(q[0])}, ${n(q[1])})`), arr(q, addP(q, VFI[f]!.f(q)), 'truth', undefined, 3)],
  hints: ({ f, q }) => {
    const v = VFI[f]!.f(q);
    return [
      [box([-6.3, 3.4], 3.4, 0.9)],
      [note([-6.3, -3.2], 'solve f(q) = arrow', 14)],
      [note([-6.3, -3.9], `${VFI[f]!.t.slice(4)} = ${fv(v)}`, 14)],
      ([[1, 0], [0, 1], [-1, 0], [0, -1]] as V2[]).map((p): El2 => arr(p, addP(p, mulP(VFI[f]!.f(p), 0.6)), 'hint', undefined, 2)),
    ];
  },
  misconceptions: [
    { test: (p, { f, q }) => dst(p, VFI[f]!.f(q)) < 0.2, hint: () => [note([1, 4], 'arrow ≠ point', 14)] },
    { test: (p, { q }) => dst(p, mulP(q, -1)) < 0.2 && lenP(q) > 0, hint: () => [note([1, 4], 'check the signs', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.lie-derivative ═════════════════════════
const LD_F: { t: string; f: F2 }[] = [
  { t: 'f = (1, 0)', f: () => [1, 0] }, { t: 'f = (0, −1)', f: () => [0, -1] }, { t: 'f = (1, −1)', f: () => [1, -1] },
  { t: 'f = (y, 0)', f: ([, y]) => [y, 0] }, { t: 'f = (1, 1)', f: () => [1, 1] },
];
type LdAsk = 'rise' | 'fall' | 'steady';
const ldSign = (f: F2, p: V2): LdAsk => { const L = 2 * (p[0] * f(p)[0] + p[1] * f(p)[1]); return Math.abs(L) < 1e-9 ? 'steady' : L > 0 ? 'rise' : 'fall'; };
interface LdI { f: number; pts: V2[]; ask: LdAsk }
const LD_ASK_T: Record<LdAsk, string> = { rise: 'Pick every point where V is rising.', fall: 'Pick every point where V is falling.', steady: 'Pick every point where V is steady.' };
P.push(defineProbe<LdI, number[]>({
  id: 'nonholonomic.lie-derivative/rise-fall', concept: 'nonholonomic.lie-derivative', pattern: 'pick-picture',
  prompt: 'Pick every point where V rises.', difficulty: 2,
  promptFor: ({ ask }) => LD_ASK_T[ask],
  generate: (r) => {
    for (let k = 0; ; k++) {
      const f = r.int(0, LD_F.length - 1), F = LD_F[f]!.f, pool = r.shuffle(gridPts(-3, 3, -3, 3).filter((p) => lenP(p) >= 1 && lenP(p) <= 3.2 && lenP(F(p)) > 0.5));
      const pts: V2[] = [];
      for (const p of pool) if (pts.length < 4 && pts.every((q) => dst(p, q) >= 1.9)) pts.push(p);
      const asks = (['rise', 'fall', 'steady'] as LdAsk[]).filter((a) => { const c = pts.filter((p) => ldSign(F, p) === a).length; return c >= 1 && c <= 3; });
      if ((pts.length < 4 || asks.length === 0) && k < 100) continue;
      return { f, pts, ask: asks.length ? r.pick(asks) : 'rise' };
    }
  },
  scene: ({ f, pts }) => scene2([-8.5, -4.3, 4.3, 4.3],
    ...[1, 2, 3, 4].flatMap((rr): El2[] => [poly(circlePts([0, 0], rr, 64), 'fixed', 1.5, { closed: true }), txt([rr * 0.72 + 0.25, rr * 0.72 + 0.1], `V = ${rr * rr}`, 12, 'fixed')]),
    ...pts.flatMap((p, k): El2[] => [pt(p, 'given', 7), arr(p, addP(p, mulP(unitP(LD_F[f]!.f(p)), 0.9)), 'accent', undefined, 2.5), txt(addP(p, [-0.35, 0.35]), LET(k), 15)]),
    txt([-6.6, 3.4], 'V = x² + y²', 20), txt([-6.6, 2.5], LD_F[f]!.t, 20, 'accent'), txt([-6.6, 1.6], 'q̇ = f(q)', 16)),
  widget: ({ f, pts }) => ({ k: 'pick', options: pts.map((p, k) => {
    const v = unitP(LD_F[f]!.f(p)), r0 = lenP(p), a = Math.atan2(p[1], p[0]);
    return scene2([p[0] - 1.3, p[1] - 1.3, p[0] + 1.3, p[1] + 1.3],
      poly(circlePts([0, 0], r0, 24, a - 0.9 / r0 * 1.6, a + 0.9 / r0 * 1.6), 'fixed', 2), poly(circlePts([0, 0], r0 + 0.6, 24, a - 1.4 / r0, a + 1.4 / r0), 'fixed', 1, { dash: true }),
      pt(p, 'given', 7), arr(p, addP(p, mulP(v, 1.0)), 'accent', undefined, 3), txt([p[0] - 1.0, p[1] + 1.0], LET(k), 16));
  }) }),
  truth: ({ f, pts, ask }) => pts.map((p, i) => (ldSign(LD_F[f]!.f, p) === ask ? i : -1)).filter((i) => i >= 0),
  reveal: ({ f, pts }) => pts.map((p, k) => truthText(addP(p, [0.5, -0.45]), ldSign(LD_F[f]!.f, p) === 'rise' ? '↑' : ldSign(LD_F[f]!.f, p) === 'fall' ? '↓' : '=', 20)).concat([truthText([-6.6, -2.8], 'L_f V = ∇V · f', 18)]),
  hints: ({ f, pts }) => {
    const p = pts[0]!, L = 2 * (p[0] * LD_F[f]!.f(p)[0] + p[1] * LD_F[f]!.f(p)[1]);
    return [
      pts.map((q) => ring(q, 0.5)),
      [nudge(p, addP(p, mulP(unitP(p), 1.0)), '∇V'), note([-6.6, 0.5], 'V grows outward', 14)],
      [note([-6.6, -0.3], 'outward: rising', 14), note([-6.6, -1.0], 'along circle: steady', 14)],
      [note([-6.6, -1.8], `A: 2(x f₁ + y f₂) = ${n(cl(L))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ask !== 'steady' && p.some((k) => ldSign(LD_F[i.f]!.f, i.pts[k]!) === 'steady'), hint: () => [note([-6.6, -3.6], 'along a contour: no change', 14)] },
  ],
}));

const LD_V: { t: string; g: (p: V2) => V2 }[] = [
  { t: 'V = x² + y²', g: ([x, y]) => [2 * x, 2 * y] }, { t: 'V = x² − y²', g: ([x, y]) => [2 * x, -2 * y] }, { t: 'V = x y', g: ([x, y]) => [y, x] },
  { t: 'V = x + 2y', g: () => [1, 2] }, { t: 'V = x²', g: ([x]) => [2 * x, 0] },
];
const LD_F2: { t: string; f: F2 }[] = [
  { t: 'f = (−y, x)', f: ([x, y]) => [-y, x] }, { t: 'f = (1, 0)', f: () => [1, 0] }, { t: 'f = (x, y)', f: ([x, y]) => [x, y] },
  { t: 'f = (y, x)', f: ([x, y]) => [y, x] }, { t: 'f = (1, 1)', f: () => [1, 1] }, { t: 'f = (0, −1)', f: () => [0, -1] },
];
interface LvI { v: number; f: number; p: V2 }
const lvVal = ({ v, f, p }: LvI) => cl(dotP(LD_V[v]!.g(p), LD_F2[f]!.f(p)));
P.push(defineProbe<LvI, number>({
  id: 'nonholonomic.lie-derivative/rate-at-point', concept: 'nonholonomic.lie-derivative', pattern: 'set-value',
  prompt: 'How fast does V change here?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const i = { v: r.int(0, LD_V.length - 1), f: r.int(0, LD_F2.length - 1), p: [r.int(-2, 2), r.int(-2, 2)] as V2 };
      const L = lvVal(i);
      if (k < 300 && (Math.abs(L) > 9 || lenP(LD_F2[i.f]!.f(i.p)) < 0.5 || (L === 0 && r() < 0.6))) continue;
      return i;
    }
  },
  scene: ({ v, f, p }) => scene2([-9, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(LD_F2[f]!.f, 'fixed', { scale: 0.3, opacity: 0.4, region: [-4.5, -4.5, 4.5, 4.5] }),
    pt(p, 'given', 9, `(${n(p[0])}, ${n(p[1])})`), arr(p, addP(p, LD_F2[f]!.f(p)), 'accent', 'f', 3),
    txt([-6.8, 3.4], LD_V[v]!.t, 22), txt([-6.8, 2.4], LD_F2[f]!.t, 20, 'accent'), txt([-6.8, 1.3], 'L_f V = ?', 20)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: -10, display: 'slider' }),
  truth: lvVal,
  reveal: (i) => { const g = LD_V[i.v]!.g(i.p), F = LD_F2[i.f]!.f(i.p); return [arr(i.p, addP(i.p, mulP(g, 0.5)), 'truth', '∇V/2', 2.5), truthText([-6.8, -2.5], `${fv(g)} · ${fv(F)} = ${n(lvVal(i))}`, 16)]; },
  hints: (i) => {
    const g = LD_V[i.v]!.g(i.p), F = LD_F2[i.f]!.f(i.p);
    return [
      [ring(i.p, 0.45)],
      [note([-6.8, 0.3], 'L_f V = ∇V · f', 16)],
      [arr(i.p, addP(i.p, mulP(g, lenP(g) > 3 ? 3 / lenP(g) : 1)), 'hint', '∇V', 2.5), note([-6.8, -0.6], `∇V = ${fv(g)}`, 15)],
      [note([-6.8, -1.5], `${n(g[0])}·${n(F[0])} + …`, 15)],
    ];
  },
  misconceptions: [
    { test: (x, i) => lvVal(i) !== 0 && x === -lvVal(i), hint: () => [note([-6.8, -3.4], 'check the sign', 14)] },
    { test: (x, i) => { const g = LD_V[i.v]!.g(i.p), F = LD_F2[i.f]!.f(i.p); return x !== lvVal(i) && (x === cl(g[0] * F[0]) || x === cl(g[1] * F[1])); }, hint: () => [note([-6.8, -3.4], 'add both products', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.flow-map ═════════════════════════
type FmK = 'rot' | 'shear' | 'stretch';
const FM: Record<FmK, { t: string; f: F2; ts: { v: number; t: string }[]; go: (p: V2, t: number) => V2 }> = {
  rot: { t: 'f = (−y, x)', f: ([x, y]) => [-y, x], ts: [{ v: PI / 2, t: 't = π/2' }, { v: PI, t: 't = π' }, { v: -PI / 2, t: 't = −π/2' }], go: (p, t) => [p[0] * Math.cos(t) - p[1] * Math.sin(t), p[0] * Math.sin(t) + p[1] * Math.cos(t)] },
  shear: { t: 'f = (y, 0)', f: ([, y]) => [y, 0], ts: [{ v: 1, t: 't = 1' }, { v: -1, t: 't = −1' }, { v: 2, t: 't = 2' }], go: (p, t) => [p[0] + t * p[1], p[1]] },
  stretch: { t: 'f = (x, −y)', f: ([x, y]) => [x, -y], ts: [{ v: Math.log(2), t: 't = ln 2' }, { v: -Math.log(2), t: 't = −ln 2' }], go: (p, t) => [p[0] * Math.exp(t), p[1] * Math.exp(-t)] },
};
interface FmI { kind: FmK; ti: number; pts: V2[] }
const fmGo = (i: FmI, p: V2) => clP(FM[i.kind].go(p, FM[i.kind].ts[i.ti]!.v));
P.push(defineProbe<FmI, V2>({
  id: 'nonholonomic.flow-map/third-point', concept: 'nonholonomic.flow-map', pattern: 'place-point',
  prompt: 'Where does C land after time t?', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['rot', 'shear', 'stretch'] as FmK[]), ti = r.int(0, FM[kind].ts.length - 1), pts: V2[] = [];
    for (let k = 0; k < 400 && pts.length < 3; k++) {
      const p: V2 = [r.int(-2, 2), r.int(-2, 2)], i = { kind, ti, pts };
      const q = fmGo(i, p);
      if (lenP(p) < 1 || dst(p, q) < 1 || !inBox(q, [-4.3, -4.3, 4.3, 4.3]) || pts.some((s) => dst(s, p) < 1.5 || dst(fmGo(i, s), q) < 1.2)) continue;
      pts.push(p);
    }
    return { kind, ti, pts };
  },
  scene: (i) => scene2([-8.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(FM[i.kind].f, 'fixed', { scale: 0.25, opacity: 0.5, region: [-4.5, -4.5, 4.5, 4.5] }),
    ...i.pts.slice(0, 2).flatMap((p, k): El2[] => [poly(flow(FM[i.kind].f, p, FM[i.kind].ts[i.ti]!.v, 30), 'accent', 2.5), pt(p, 'given', 7, LET(k)), pt(fmGo(i, p), 'accent', 8, `φ(${LET(k)})`)]),
    pt(i.pts[2]!, 'given', 9, 'C'), txt([-6.6, 3.4], FM[i.kind].t, 22), txt([-6.6, 2.4], FM[i.kind].ts[i.ti]!.t, 22, 'accent'), txt([-6.6, 1.4], 'q̇ = f(q)', 16)),
  widget: () => ({ k: 'point', start: [-3.5, -4], snap: 0.1 }),
  tolerance: 0.3,
  truth: (i) => fmGo(i, i.pts[2]!),
  reveal: (i) => [poly(flow(FM[i.kind].f, i.pts[2]!, FM[i.kind].ts[i.ti]!.v, 30), 'truth', 3), truthPoint(fmGo(i, i.pts[2]!), 'φ(C)')],
  hints: (i) => {
    const c = i.pts[2]!, T = FM[i.kind].ts[i.ti]!.v, d = FM[i.kind].f(c);
    return [
      [ring(c, 0.5)],
      [nudge(c, addP(c, mulP(unitP(d), Math.sign(T) * 1.1)), T > 0 ? 'with arrows' : 'against arrows')],
      [note([-6.6, 0.3], i.kind === 'rot' ? 'whole plane turns' : i.kind === 'shear' ? 'x shifts by t·y' : 'x doubles, y halves', 14)],
      [poly(flow(FM[i.kind].f, c, T / 2, 15), 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, clP(FM[i.kind].go(i.pts[2]!, -FM[i.kind].ts[i.ti]!.v))) < 0.3, hint: () => [note([-6.6, -1.5], 'check the sign of t', 14)] },
    { test: (p, i) => dst(p, i.pts[2]!) < 0.3, hint: () => [note([-6.6, -1.5], 'every point moves', 14)] },
  ],
}));

// The image of a small square under a shear flow.
type SqK = 'right' | 'flip' | 'shift' | 'lean';
interface SqI { vert: boolean; c: number; a: number; b: number; opts: SqK[] }
const sqCorners = ({ a, b }: SqI): V2[] => [[a, b], [a + 1, b], [a + 1, b + 1], [a, b + 1]];
function sqImage(i: SqI, k: SqK): V2[] {
  const sh = (p: V2, c: number, off: number): V2 => (i.vert ? [p[0], p[1] + c * (p[0] - off)] : [p[0] + c * (p[1] - off), p[1]]);
  const mid = i.vert ? i.a + 0.5 : i.b + 0.5;
  return sqCorners(i).map((p): V2 => k === 'right' ? sh(p, i.c, 0) : k === 'flip' ? sh(p, -i.c, 0) : k === 'lean' ? sh(p, i.c, i.vert ? i.a : i.b)
    : (i.vert ? [p[0], p[1] + i.c * mid] : [p[0] + i.c * mid, p[1]]));
}
const SQ_V: Box = [-4.5, -4, 4.5, 4];
/** One shared, tight view for all cards: every option, the square and the origin. */
const sqBox = (i: SqI): Box => {
  const ps = [...sqCorners(i), ...i.opts.flatMap((o) => sqImage(i, o)), [0, 0] as V2];
  const xs = ps.map((p) => p[0]), ys = ps.map((p) => p[1]);
  return [Math.min(...xs) - 0.8, Math.min(...ys) - 0.8, Math.max(...xs) + 0.8, Math.max(...ys) + 0.8];
};
P.push(defineProbe<SqI, number>({
  id: 'nonholonomic.flow-map/square-image', concept: 'nonholonomic.flow-map', pattern: 'pick-picture',
  prompt: 'Which shape is the square at t = 1?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const i: SqI = { vert: r() < 0.5, c: r.sign(), a: r.int(-2, 1), b: r.int(-2, 1), opts: r.shuffle(['right', 'flip', 'shift', 'lean'] as SqK[]) };
      const off = i.vert ? i.a : i.b;
      if (k < 100 && (Math.abs(off + 0.5) < 1 || !i.opts.every((o) => sqImage(i, o).every((p) => inBox(p, SQ_V, 0.2))))) continue;
      return i;
    }
  },
  scene: (i) => scene2([-8.5, -4, 4.5, 4], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(i.vert ? ([x]) => [0, i.c * x] : ([, y]) => [i.c * y, 0], 'accent', { scale: 0.3, opacity: 0.6, region: [-4.5, -4, 4.5, 4] }),
    poly(sqCorners(i), 'given', 2.5, { closed: true, fill: true }),
    txt([-6.6, 3.0], i.vert ? `f = (0, ${i.c > 0 ? '' : '−'}x)` : `f = (${i.c > 0 ? '' : '−'}y, 0)`, 22, 'accent'), txt([-6.6, 2.0], 'flow for t = 1', 16)),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => scene2(sqBox(i), { k: 'grid', step: 1, role: 'fixed', opacity: 0.4 }, poly(sqCorners(i), 'fixed', 1.5, { closed: true, dash: true }), poly(sqImage(i, o), 'given', 2.5, { closed: true, fill: true }))) }),
  truth: (i) => i.opts.indexOf('right'),
  reveal: (i) => [poly(sqImage(i, 'right'), 'truth', 3, { closed: true }), ...sqCorners(i).map((p, k) => arr(p, sqImage(i, 'right')[k]!, 'truth', undefined, 1.5))],
  hints: (i) => {
    const cs = sqCorners(i), near = i.vert ? cs.reduce((a, p) => (Math.abs(p[0]) < Math.abs(a[0]) ? p : a)) : cs.reduce((a, p) => (Math.abs(p[1]) < Math.abs(a[1]) ? p : a));
    const far = i.vert ? cs.reduce((a, p) => (Math.abs(p[0]) > Math.abs(a[0]) ? p : a)) : cs.reduce((a, p) => (Math.abs(p[1]) > Math.abs(a[1]) ? p : a));
    const F: F2 = i.vert ? ([x]) => [0, i.c * x] : ([, y]) => [i.c * y, 0];
    return [
      [ring(far, 0.4), ring(near, 0.4)],
      [note([-6.6, 0.8], i.vert ? 'speed grows with |x|' : 'speed grows with |y|', 14)],
      [note([-6.6, 0], 'corners move differently', 14)],
      [arr(far, addP(far, F(far)), 'hint', undefined, 2.5), arr(near, addP(near, F(near)), 'hint', undefined, 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.opts[p] === 'shift', hint: () => [note([-6.6, -1.5], 'not every corner moves equally', 14)] },
    { test: (p, i) => i.opts[p] === 'flip', hint: () => [note([-6.6, -1.5], 'follow the arrows', 14)] },
    { test: (p, i) => i.opts[p] === 'lean', hint: () => [note([-6.6, -1.5], 'the bottom moves too', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.complete-field ═════════════════════════
const CF: { t: string; f: (q: number) => number; ok: boolean }[] = [
  { t: 'q̇ = −q', f: (q) => -q, ok: true }, { t: 'q̇ = sin q', f: Math.sin, ok: true }, { t: 'q̇ = q', f: (q) => q, ok: true },
  { t: 'q̇ = cos q', f: Math.cos, ok: true }, { t: 'q̇ = 2', f: () => 2, ok: true },
  { t: 'q̇ = q²', f: (q) => q * q, ok: false }, { t: 'q̇ = 1 + q²', f: (q) => 1 + q * q, ok: false }, { t: 'q̇ = q³', f: (q) => q ** 3, ok: false }, { t: 'q̇ = −q³', f: (q) => -(q ** 3), ok: false },
];
const cfCard = (k: number): Scene2 => {
  const pts = Array.from({ length: 41 }, (_, j): V2 => { const q = -2.4 + (4.8 * j) / 40; return [q, CF[k]!.f(q)]; }).filter((p) => Math.abs(p[1]) <= 2.6);
  return scene2([-2.8, -2.8, 2.8, 3.6], seg([-2.6, 0], [2.6, 0], 'fixed', 1.2), seg([0, -2.6], [0, 2.6], 'fixed', 1.2), txt([2.5, -0.35], 'q', 12, 'fixed'),
    txt([-0.35, 2.55], 'q̇', 12, 'fixed'), poly(pts, 'accent', 2.5), txt([0, 3.15], CF[k]!.t, 20));
};
/** The solution q(t) from q(0) = 1 for t in [−2, 2], and where (if anywhere) it escapes to infinity. */
function cfSol(k: number): { pts: V2[][]; esc: number[] } {
  const f = CF[k]!.f, h = 0.002, pts: V2[][] = [], esc: number[] = [];
  for (const dir of [-1, 1]) {
    const side: V2[] = [[0, 1]]; let q = 1, t = 0;
    while (Math.abs(t) < 2 - 1e-9) {
      q = rk4((_t, y) => [f(y[0]!)], 0, [q], dir * h)[0]!; t += dir * h;
      if (!Number.isFinite(q) || Math.abs(q) > 1e4) { esc.push(cl(t)); break; }
      if (Math.abs(q) <= 3) side.push([t, q]);
    }
    pts.push(dir < 0 ? side.reverse() : side);
  }
  return { pts, esc };
}
/** A small q(t) panel at c (2.4 × 1.8): the solution and a dashed line where it escapes. */
function cfPanel(k: number, c: V2, role: Role, letter?: string): El2[] {
  const { pts, esc } = cfSol(k), W = ([t, q]: V2): V2 => [c[0] + t * 0.68, c[1] + q * 0.34];
  return [seg(W([-2, 0]), W([2, 0]), 'fixed', 1), seg(W([0, -3]), W([0, 3]), 'fixed', 1),
    ...pts.map((ps) => poly(ps.map(W), role, 2.5)),
    ...esc.map((t) => seg(W([t, -3]), W([t, 3]), role, 1.5, true)),
    txt([c[0] + 1.45, c[1] - 0.25], 't', 11, 'fixed'),
    ...(letter ? [txt([c[0] - 1.1, c[1] + 0.85], letter, 16, role)] : [])];
}
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'nonholonomic.complete-field/pick-complete', concept: 'nonholonomic.complete-field', pattern: 'pick-picture',
  prompt: 'Pick every field whose flow lasts forever.', difficulty: 3,
  generate: (r) => { const good = r.shuffle([0, 1, 2, 3, 4]), bad = r.shuffle([5, 6, 7, 8]), ng = r.int(1, 3); return { ids: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) }; },
  scene: () => scene2([-6.5, -5.4, 6.5, 3.2],
    txt([0, 2.6], 'exists for all t, ±', 20),
    arr([-6, -2], [-0.6, -2], 'fixed', undefined, 1.5), arr([-6, -2], [-6, 2], 'fixed', undefined, 1.5), txt([-0.7, -2.4], 't', 13, 'fixed'), txt([-6.3, 1.8], 'q', 13, 'fixed'),
    { k: 'curve', f: (t) => -2 + 0.35 * Math.exp((t + 6) * 0.48), from: -6, to: -1.5, role: 'given', width: 2.5 }, txt([-3.2, 0.9], 'grows: fine', 14),
    arr([0.6, -2], [6, -2], 'fixed', undefined, 1.5), arr([0.6, -2], [0.6, 2], 'fixed', undefined, 1.5), txt([5.9, -2.4], 't', 13, 'fixed'),
    { k: 'curve', f: (t) => Math.min(2, -2 + 0.6 / (4.6 - t)), from: 0.6, to: 4.35, role: 'given', width: 2.5 }, seg([4.6, -2], [4.6, 2], 'fixed', 1.5, true), txt([3.3, 0.9], 'escapes: not', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map(cfCard) }),
  truth: ({ ids }) => ids.map((k, i) => (CF[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([-5, -2.85], ids.map((k, i) => (CF[k]!.ok ? LET(i) : '')).filter(Boolean).join(' · '), 22),
    ...ids.flatMap((k, i) => cfPanel(k, [-4.5 + 3 * i, -4.3], 'truth', LET(i)))],
  hints: ({ ids }) => {
    const b = ids.findIndex((k) => !CF[k]!.ok);
    return [
      [box([0, 2.6], 6.4, 0.8)],
      [note([0, 1.7], 'superlinear growth escapes', 14)],
      [note([0, 1.1], 'backward time too', 14)],
      [note([0, 0.5], `${ids.filter((k) => CF[k]!.ok).length} of 4 last`, 15), ...cfPanel(ids[b]!, [-4.5 + 3 * b, -4.3], 'hint', LET(b))],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => CF[ids[i]!]!.t === 'q̇ = −q³'), hint: () => [note([0, -0.3], 'run −q³ backwards', 14)] },
    { test: (p, { ids }) => ids.some((k, i) => CF[k]!.t === 'q̇ = q' && !p.includes(i)), hint: () => [note([0, -0.3], 'eᵗ grows but never escapes', 14)] },
  ],
}));

// q̇ = k q², q(0) = a: when does q blow up? With a < 0 it blows up in the past (T < 0): the flow is not complete
// either way, because it cannot run for all times.
const BU: [number, number][] = [[1, 1], [1, 0.5], [1, 2], [2, 1], [0.5, 1], [1, 0.25], [0.5, 0.5], [2, 0.25], [0.5, 2], [2, 0.5]];
interface BuI { k: number; a: number }
const buT = ({ k, a }: BuI) => cl(1 / (k * a));
const buQ = ({ k, a }: BuI) => (t: number) => Math.max(-6.2, Math.min(6.2, a / (1 - k * a * t)));
P.push(defineProbe<BuI, number>({
  id: 'nonholonomic.complete-field/blow-up-time', concept: 'nonholonomic.complete-field', pattern: 'place-point',
  prompt: 'When does q run off to infinity?', difficulty: 3,
  generate: (r) => { const [k, a] = r.pick(BU); return { k, a: a * r.sign() }; },
  scene: ({ k, a }) => scene2([-6.2, -6.6, 6.2, 6.6],
    { k: 'numberline', from: -5, to: 5, step: 1, role: 'fixed' }, txt([5.6, -0.5], 't', 15, 'fixed'),
    arr([0, -6.3], [0, 6.3], 'fixed', undefined, 1.5), txt([-0.35, 6.2], 'q', 15, 'fixed'),
    ...[-5, -3, -1, 1, 3, 5].map((y): El2 => txt([-0.4, y], n(y), 12, 'fixed')),
    pt([0, a], 'accent', 9), txt([-1.6, a + (a > 0 ? 0.45 : -0.55)], `q(0) = ${n(a)}`, 14, 'accent'), seg([0, a], [0.5, a + 0.5 * k * a * a], 'accent', 2.5),
    txt([3.6, 5.6], `q̇ = ${k === 1 ? '' : n(k)}q²`, 24)),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.25, start: 0, display: 'numberline' }),
  truth: buT,
  live: (_i, p) => [seg([p, -6.3], [p, 6.3], 'pred', 1.5, true)],
  reveal: (i) => {
    const T = buT(i), e = 0.015 * Math.abs(T);
    return [{ k: 'curve', f: buQ(i), from: i.a > 0 ? -5 : T + e, to: i.a > 0 ? T - e : 5, role: 'truth', width: 3 },
      seg([T, -6.3], [T, 6.3], 'truth', 2, true), truthPoint([T, 0], `T = ${n(T)}`),
      { k: 'interval', a: T > 0 ? T : -5, b: T > 0 ? 5 : T, y: 0.45, role: 'truth' }, truthText([T > 0 ? T + 1.3 : T - 1.3, 1.1], 'flow ends here', 13)];
  },
  hints: (i) => {
    const T = buT(i);
    return [
      [ring([0, i.a], 0.35)],
      [note([3.6, 4.6], i.a > 0 ? 'q grows forward' : 'q grows backward', 14)],
      [bracket(Math.max(-5, T - 0.5), Math.min(5, T + 0.5))],
      [note([3.6, 3.8], `q = ${n(i.a)}/(1 − ${n(cl(i.k * i.a))}t)`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v + buT(i)) < 0.1, hint: (i) => [note([3.6, 3.0], buT(i) < 0 ? 'escapes backward here' : 'escapes forward here', 14)] },
    { test: (v, i) => (buT(i) > 0 ? v >= 4.9 : v <= -4.9), hint: () => [note([3.6, 3.0], 'q² outruns any line', 14)] },
    { test: (v, i) => i.a > 0 && Math.abs(v - i.a) < 0.1 && i.a !== buT(i), hint: () => [note([3.6, 3.0], 'bigger start, sooner escape', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.flow-diffeomorphism ═════════════════════════
type GdK = 'rot' | 'shear';
const gdMap = (kind: GdK, T: number) => (p: V2): V2 => kind === 'rot' ? FM.rot.go(p, (T * PI) / 6) : [p[0] + 0.25 * T * p[1], p[1]];
const gridLines = (m: (p: V2) => V2, role: Role = 'given', width = 1.8, ex: { dash?: boolean; opacity?: number } = {}, marker = true): El2[] => {
  const out: El2[] = [];
  for (let c = -2; c <= 2; c++) {
    out.push(poly(Array.from({ length: 9 }, (_, k) => m([c, -2 + (4 * k) / 8])), role, c === 0 ? width + 1 : width, ex));
    out.push(poly(Array.from({ length: 9 }, (_, k) => m([-2 + (4 * k) / 8, c])), role, c === 0 ? width + 1 : width, ex));
  }
  // orientation marker (the square grid alone looks the same after a quarter turn): the image of the
  // half-axis (0,0)→(2,0) as a thick arrow and a dot at the image of (0, 2)
  const mr: Role = role === 'given' ? 'accent' : role;
  if (marker) out.push({ ...arr(m([0, 0]), m([2, 0]), mr, undefined, width + 2.5), ...ex },
    { k: 'circle', c: m([0, 2]), r: 0.3, role: mr, fill: !ex.dash, width: 2.5, ...ex });
  return out;
};
interface GdI { kind: GdK; a: number; b: number; opts: number[] }
const GD_V: Box = [-5.5, -3.4, 5.5, 3.4];
P.push(defineProbe<GdI, number>({
  id: 'nonholonomic.flow-diffeomorphism/forward-back', concept: 'nonholonomic.flow-diffeomorphism', pattern: 'pick-picture',
  prompt: 'Forward a, then back b: which grid?', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3), b = r.int(1, a); return { kind: r.pick(['rot', 'shear'] as GdK[]), a, b, opts: r.shuffle([a - b, a + b, a, -a]) }; },
  scene: ({ kind, a, b }) => scene2([-9.5, -3.4, 5.5, 3.4],
    field(kind === 'rot' ? ([x, y]) => [-y, x] : ([, y]) => [y, 0], 'fixed', { scale: 0.2, opacity: 0.4, region: [-5.5, -3.4, 5.5, 3.4] }),
    ...gridLines((p) => p, 'given', 1.5), ...gridLines(gdMap(kind, a), 'accent', 1.5, { dash: true }),
    txt([-7.6, 2.4], kind === 'rot' ? 'turns 30°/s' : 'shear 0.25 y/s', 16), txt([-7.6, 1.2], `+${a} s`, 22, 'accent'), txt([-7.6, 0.2], `then −${b} s`, 22),
    txt([-7.6, -1.2], 'dashed: after +' + a + ' s', 13, 'accent')),
  widget: ({ kind, opts }) => ({ k: 'choice', options: opts.map((T) => scene2(GD_V, ...gridLines((p) => p, 'fixed', 1, { opacity: 0.3 }, false), ...gridLines(gdMap(kind, T), 'given', 1.8))) }),
  truth: ({ a, b, opts }) => opts.indexOf(a - b),
  reveal: ({ kind, a, b }) => [...gridLines(gdMap(kind, a - b), 'truth', 2), truthText([-7.6, -2.4], `net ${a - b} s`, 20)],
  hints: ({ kind, a, b }) => {
    const c: V2 = [2, 2], back = flow(kind === 'rot' ? ([x, y]) => [(-y * PI) / 6, (x * PI) / 6] : ([, y]) => [0.25 * y, 0], gdMap(kind, a)(c), -b, 12);
    return [
      [box([-7.6, 0.7], 3.4, 2.2)],
      [note([-7.6, -2.0], 'back = undo', 15)],
      [note([-7.6, -2.6], 'times add', 15)],
      [poly(back, 'hint', 4), mark(last(back))],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, opts }) => opts[p] === a + b, hint: () => [note([-7.6, -3.1], 'backward subtracts time', 14)] },
    { test: (p, { a, opts }) => opts[p] === a, hint: () => [note([-7.6, -3.1], 'the back flow counts', 14)] },
  ],
}));

// Two families: a shear f = (c y, 0) (constant speed along the path) and f = (±x, 0) with s = t = ln 2, where the
// speed changes on the way, so stretching the drawn s-arrow (adding distances) is wrong but adding times is right.
interface FcI { exp: boolean; c: number; P0: V2; s: number; t: number }
const fcF = ({ exp, c }: FcI): F2 => (exp ? ([x]) => [c * x, 0] : ([, y]) => [c * y, 0]);
const fcGo = ({ exp, c, P0 }: FcI, T: number): V2 => (exp ? [cl(P0[0] * Math.exp(c * T)), P0[1]] : [cl(P0[0] + c * T * P0[1]), P0[1]]);
const fcDist = (i: FcI): V2 => clP(addP(i.P0, mulP(subP(fcGo(i, i.s), i.P0), (i.s + i.t) / i.s)));   // distances added
P.push(defineProbe<FcI, V2>({
  id: 'nonholonomic.flow-diffeomorphism/add-times', concept: 'nonholonomic.flow-diffeomorphism', pattern: 'place-point',
  prompt: 'Flow s, then t more: where?', difficulty: 2,
  generate: (r) => {
    if (r() < 0.5) {
      const c = r.sign(), x0 = (c > 0 ? 1 : 4) * r.sign();   // x doubles 1 → 2 → 4, or halves 4 → 2 → 1
      return { exp: true, c, P0: [x0, r.pick([-3, -2, -1, 1, 2, 3])], s: Math.LN2, t: Math.LN2 };
    }
    for (let k = 0; ; k++) {
      const i: FcI = { exp: false, c: r.pick([1, 0.5, -0.5]), P0: [r.int(-3, 1), r.pick([-2, -1, 1, 2])], s: r.pick([1, 1.5]), t: r.pick([0.5, 1, 1.5, 2]) };
      const e = fcGo(i, i.s + i.t);
      if (k < 200 && (!inBox(e, [-4.2, -4, 4.2, 4]) || !inBox(fcGo(i, i.s), [-4.2, -4, 4.2, 4]) || Math.abs(e[0] - fcGo(i, i.s)[0]) < 0.9)) continue;
      return i;
    }
  },
  scene: (i) => scene2([-8.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(fcF(i), 'fixed', { scale: 0.4, opacity: 0.5, region: [-4.5, -4.5, 4.5, 4.5] }),
    pt(i.P0, 'given', 8, 'P'), arr(i.P0, fcGo(i, i.s), 'accent', undefined, 2.5), pt(fcGo(i, i.s), 'accent', 8, 'φ_s(P)'),
    txt([-6.6, 3.4], i.exp ? `f = (${i.c > 0 ? '' : '−'}x, 0)` : `f = (${i.c === 1 ? '' : n(i.c)}y, 0)`, 22),
    txt([-6.6, 2.4], i.exp ? 's = t = ln 2' : `s = ${n(i.s)}, t = ${n(i.t)}`, 18, 'accent'), txt([-6.6, 1.4], 'φ_t ∘ φ_s = ?', 18)),
  widget: () => ({ k: 'point', start: [-3.5, 3.5], snap: 0.25 }),
  tolerance: 0.2,
  truth: (i) => fcGo(i, i.s + i.t),
  reveal: (i) => [arr(fcGo(i, i.s), fcGo(i, i.s + i.t), 'truth', undefined, 3), truthPoint(fcGo(i, i.s + i.t), i.exp ? 'φ_{2s}(P)' : `φ_{${n(i.s + i.t)}}(P)`),
    ...(i.exp ? [truthText([-6.6, -2.7], i.c > 0 ? 'x × 2 × 2' : 'x × ½ × ½', 18)] : [])],
  hints: (i) => {
    const F = fcF(i), m = fcGo(i, i.s), dir = Math.sign(F(i.P0)[0]);
    return [
      [ring(m, 0.5)],
      [nudge(m, addP(m, [dir * 1.2, 0]), 'keeps going')],
      [note([-6.6, 0.3], i.exp ? 'same as φ_{2s}' : `same as φ_{${n(i.s + i.t)}}`, 15)],
      i.exp ? [arr(addP(i.P0, [0, 0.5]), addP(addP(i.P0, [0, 0.5]), mulP(F(i.P0), 0.5)), 'hint', undefined, 3), arr(addP(m, [0, 0.5]), addP(addP(m, [0, 0.5]), mulP(F(m), 0.5)), 'hint', undefined, 3), note([-6.6, -0.6], `x × ${i.c > 0 ? 2 : '½'} per s`, 14)]
        : [note([-6.6, -0.6], `x moves ${n(cl(i.c * i.P0[1]))} per s`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, fcGo(i, i.t)) < 0.2, hint: () => [note([-6.6, -1.6], 'start from φ_s(P)', 14)] },
    { test: (p, i) => i.exp && dst(p, fcDist(i)) < 0.2, hint: () => [note([-6.6, -1.6], 'speed changes on the way', 14)] },
    { test: (p, i) => !i.exp && dst(p, fcGo(i, 2 * i.s + i.t)) < 0.2, hint: () => [note([-6.6, -1.6], 's counted twice', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.flows-dont-commute ═════════════════════════
interface CmI { p0: Pose2; d: number; al: number }
const driveThenTurn = ({ p0, d, al }: CmI): Pose2 => poseCl({ t: p0.t + al, x: p0.x + d * Math.cos(p0.t), y: p0.y + d * Math.sin(p0.t) });
const turnThenDrive = ({ p0, d, al }: CmI): Pose2 => poseCl({ t: p0.t + al, x: p0.x + d * Math.cos(p0.t + al), y: p0.y + d * Math.sin(p0.t + al) });
P.push(defineProbe<CmI, Pose2>({
  id: 'nonholonomic.flows-dont-commute/turn-then-drive', concept: 'nonholonomic.flows-dont-commute', pattern: 'place-frame',
  prompt: 'Turn first, then drive: where?', difficulty: 2,
  generate: (r) => ({ p0: { t: r.pick([0, 90, 180]) * DEG, x: r.int(-1, 0), y: r.int(-1, 0) }, d: r.pick([1.5, 2, 2.5]), al: r.pick([90, -90, 45, -45]) * DEG }),
  scene: (i) => { const A = driveThenTurn(i); return scene2([-7.5, -4, 4.5, 4], { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
    car(i.p0, 'given', 1.1), seg([i.p0.x, i.p0.y], [A.x, A.y], 'fixed', 2, true), car(A, 'fixed', 1.1, { dash: true }), txt([A.x + 0.2, A.y - 0.8], 'drive, turn', 13, 'fixed'),
    txt([-5.8, 3.2], `drive ${n(i.d)}`, 20, 'accent'), txt([-5.8, 2.3], `turn ${i.al > 0 ? '+' : '−'}${n(Math.round(Math.abs(i.al) / DEG))}°`, 20, 'accent'), txt([-5.8, 1.2], 'now: turn, drive', 16)); },
  widget: ({ p0 }) => ({ k: 'frame', start: p0, snap: { pos: 0.1, ang: 5 * DEG } }),
  truth: turnThenDrive,
  reveal: (i) => { const B = turnThenDrive(i); return [seg([i.p0.x, i.p0.y], [B.x, B.y], 'truth', 3), car(B, 'truth', 1.1, { opacity: 0.5 }), truthFrame(B)]; },
  hints: (i) => {
    const c: V2 = [i.p0.x, i.p0.y];
    return [
      [ring(c, 0.8)],
      arcArrow(c, 1.0, i.p0.t, i.p0.t + i.al, 'hint'),
      [note([-5.8, 0.2], 'drive new heading', 14)],
      [seg(c, addP(c, mulP(u2(i.p0.t + i.al), i.d * 0.5)), 'hint', 3, true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => poseErr(p, driveThenTurn(i)) < 0.4, hint: () => [note([-5.8, -1.2], 'order changes the end', 14)] },
    { test: (p, i) => poseErr(p, turnThenDrive({ ...i, al: -i.al })) < 0.4, hint: () => [note([-5.8, -1.2], 'turn the other way', 14)] },
  ],
}));

type OrdK = 'g1' | 'g2' | 'same';
const OSYS: { t1: string; t2: string; g1: F2; g2: F2 }[] = [
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, x)', g1: () => [1, 0], g2: ([x]) => [0, x] },
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, −x)', g1: () => [1, 0], g2: ([x]) => [0, -x] },
  { t1: 'g₁ = (y, 0)', t2: 'g₂ = (0, 1)', g1: ([, y]) => [y, 0], g2: () => [0, 1] },
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, 1)', g1: () => [1, 0], g2: () => [0, 1] },
  { t1: 'g₁ = (−1, 0)', t2: 'g₂ = (0, x)', g1: () => [-1, 0], g2: ([x]) => [0, x] },
];
interface OdI { sys: number; q0: V2; s: number; t: number; opts: OrdK[] }
const odEnds = ({ sys, q0, s, t }: OdI) => {
  const S = OSYS[sys]!, a = flowEnd(S.g2, flowEnd(S.g1, q0, s), t), b = flowEnd(S.g1, flowEnd(S.g2, q0, t), s);
  return { a, b };
};
const odTruth = (i: OdI): OrdK => { const { a, b } = odEnds(i); return Math.abs(a[1] - b[1]) < 1e-4 ? 'same' : a[1] > b[1] ? 'g1' : 'g2'; };
const OD_T: Record<OrdK, string> = { g1: 'g₁ first', g2: 'g₂ first', same: 'same height' };
P.push(defineProbe<OdI, number>({
  id: 'nonholonomic.flows-dont-commute/which-higher', concept: 'nonholonomic.flows-dont-commute', pattern: 'pick-picture',
  prompt: 'Which order ends higher on the page?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      // negative times run a field backwards, so the order that ends higher depends on the instance, not just the system
      const i: OdI = { sys: r.int(0, OSYS.length - 1), q0: [r.int(-2, 1), r.int(-2, 1)], s: r.pick([-2, -1.5, -1, 1, 1.5, 2]), t: r.pick([-1.5, -1, 1, 1.5]), opts: r.shuffle(['g1', 'g2', 'same'] as OrdK[]) };
      const { a, b } = odEnds(i);
      if (k < 200 && (!inBox(a, [-4.4, -4.4, 4.4, 4.4]) || !inBox(b, [-4.4, -4.4, 4.4, 4.4]) || (odTruth(i) !== 'same' && Math.abs(a[1] - b[1]) < 0.5))) continue;
      return i;
    }
  },
  scene: (i) => scene2([-8.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(OSYS[i.sys]!.g1, 'given', { scale: 0.35, opacity: 0.7, region: [-4.5, -4.5, 4.5, 4.5] }),
    ...quiver(OSYS[i.sys]!.g2, gridPts(-4, 4, -4, 4, 1, 0.5), 'accent', 0.38, 1.5),
    pt(i.q0, 'given', 9, 'q₀'), txt([-6.6, 3.4], OSYS[i.sys]!.t1, 18), txt([-6.6, 2.6], OSYS[i.sys]!.t2, 18, 'accent'),
    txt([-6.6, 1.6], `g₁ for ${n(i.s)} s`, 16), txt([-6.6, 0.9], `g₂ for ${n(i.t)} s`, 16, 'accent')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-3, -1.2, 3, 1.2], txt([0, 0], OD_T[o], 24))) }),
  truth: (i) => i.opts.indexOf(odTruth(i)),
  reveal: (i) => {
    const S = OSYS[i.sys]!, m1 = flowEnd(S.g1, i.q0, i.s), m2 = flowEnd(S.g2, i.q0, i.t), { a, b } = odEnds(i);
    return [poly([i.q0, m1, a], 'truth', 3), poly([i.q0, m2, b], 'truth', 2, { dash: true }), truthPoint(a, 'g₁ first'), truthPoint(b, 'g₂ first')];
  },
  hints: (i) => {
    const S = OSYS[i.sys]!, m1 = flowEnd(S.g1, i.q0, i.s);
    return [
      [ring(i.q0, 0.5)],
      [note([-6.6, -0.7], 'does g₂ depend on x?', 14)],
      [note([-6.6, -1.4], 'height comes from g₂', 14)],
      [poly([i.q0, m1], 'hint', 4), mark(m1, 'after g₁')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.opts[p] === 'same' && odTruth(i) !== 'same', hint: () => [note([-6.6, -2.4], 'g₂ is not the same everywhere', 14)] },
    { test: (p, i) => i.opts[p] !== 'same' && odTruth(i) === 'same', hint: () => [note([-6.6, -2.4], 'g₂ is the same everywhere', 14)] },
    { test: (p, i) => i.opts[p] !== 'same' && odTruth(i) !== 'same' && i.opts[p] !== odTruth(i) && (i.s < 0 || i.t < 0), hint: () => [note([-6.6, -2.4], 'backward flips it', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.flow-second-order ═════════════════════════
type BendK = 'left' | 'right' | 'ahead' | 'behind' | 'none';
type Mat2 = [[number, number], [number, number]];
// Affine fields f(q) = M q + b with start points; each instance also turns the whole picture by a multiple of 90°,
// so the formula on screen changes. For (y, x) and (x, −y) the bend depends on where q₀ is.
const SO: { M: Mat2; b: V2; q0s: V2[] }[] = [
  { M: [[0, -1], [1, 0]], b: [0, 0], q0s: [[2, 0], [1, 1], [1.5, 0], [1, -1]] },
  { M: [[0, 1], [-1, 0]], b: [0, 0], q0s: [[2, 0], [1, 1], [1.5, 0], [1, -1]] },
  { M: [[1, 0], [0, 0]], b: [0, 0], q0s: [[1, 0.5], [1.5, -0.5], [-1, 1], [-1.5, 0]] },
  { M: [[-1, 0], [0, 0]], b: [0, 0], q0s: [[2, 0.5], [1.5, -1], [-1, 0.5], [-2, 0]] },
  { M: [[0, 0], [1, 0]], b: [1, 0], q0s: [[0, 0], [0, 1], [0, -1], [0, 1.5]] },
  { M: [[0, 0], [-1, 0]], b: [1, 0], q0s: [[0, 0], [0, 1], [0, -1], [0, 1.5]] },
  { M: [[0, 0], [0, 0]], b: [1, 1], q0s: [[0, 0], [-1, 0], [0, -1]] },
  { M: [[0, 1], [0, 0]], b: [0, 0], q0s: [[0, 1], [1, 1.5], [-1, -1], [0, -1.5]] },
  { M: [[0, 1], [1, 0]], b: [0, 0], q0s: [[1, 0], [0, 1], [1, 1], [1, -1], [-1, 0]] },
  { M: [[1, 0], [0, -1]], b: [0, 0], q0s: [[1, 0], [0, 1], [1, 1], [-1, 1], [0, -1.5]] },
];
interface SoI { M: Mat2; b: V2; q0: V2; opts: BendK[] }
const soF = ({ M, b }: { M: Mat2; b: V2 }): F2 => (q) => addP(mv(M, q), b);
/** "(−y, x)": the affine field written out from its coefficients. */
const linStr = (M: Mat2, b: V2) => `(${[0, 1].map((r) => {
  const parts: string[] = [];
  ([[M[r]![0], 'x'], [M[r]![1], 'y'], [b[r]!, '']] as [number, string][]).forEach(([c, v]) => {
    if (Math.abs(c) < 1e-9) return;
    const a = Math.abs(c), body = v ? (a === 1 ? v : `${n(a)}${v}`) : n(a);
    parts.push(parts.length === 0 ? (c < 0 ? `−${body}` : body) : `${c < 0 ? '−' : '+'} ${body}`);
  });
  return parts.length ? parts.join(' ') : '0';
}).join(', ')})`;
const soCorr = (i: { M: Mat2; b: V2; q0: V2 }, eps: number): V2 => mulP(mv(i.M, soF(i)(i.q0)), 0.5 * eps * eps);
const soSplit = (i: { M: Mat2; b: V2; q0: V2 }) => { const c = soCorr(i, 1), d = unitP(soF(i)(i.q0)); return { c, al: dotP(c, d), pe: dotP(c, perpP(d)) }; };
const soKind = (i: { M: Mat2; b: V2; q0: V2 }): BendK => {
  const { c, al, pe } = soSplit(i);
  if (lenP(c) < 1e-6) return 'none';
  return Math.abs(pe) > Math.abs(al) ? (pe > 0 ? 'left' : 'right') : al > 0 ? 'ahead' : 'behind';
};
const SO_EPS = 0.8;
const soTip = (i: SoI) => addP(i.q0, mulP(soF(i)(i.q0), SO_EPS));
function soCard(i: SoI, kind: BendK): Scene2 {
  const f = soF(i)(i.q0), tip = soTip(i), d = unitP(f), L = lenP(f) * SO_EPS, m = 0.3 * L;
  const off: V2 = kind === 'left' ? mulP(perpP(d), m) : kind === 'right' ? mulP(perpP(d), -m) : kind === 'ahead' ? mulP(d, m) : kind === 'behind' ? mulP(d, -m) : [0, 0];
  const end = addP(tip, off), ctrl = addP(i.q0, mulP(f, SO_EPS / 2));
  const curve = Array.from({ length: 17 }, (_, j): V2 => { const s = j / 16; return addP(addP(mulP(i.q0, (1 - s) ** 2), mulP(ctrl, 2 * s * (1 - s))), mulP(end, s * s)); });
  const cx = (i.q0[0] + tip[0]) / 2, cy = (i.q0[1] + tip[1]) / 2, R = Math.max(0.5, L * 0.72);
  return scene2([cx - 1.9 * R, cy - R, cx + 1.9 * R, cy + R], arr(i.q0, tip, 'fixed', undefined, 2), poly(curve, 'given', 2.5, { dash: true }), pt(end, 'given', 8), pt(i.q0, 'accent', 6));
}
/** The scene is zoomed on the step: centre between q₀ and the tip, text column on the left. */
const soView = (i: SoI): { c: V2; view: Box; tx: number } => {
  const t = soTip(i), c: V2 = [(i.q0[0] + t[0]) / 2, (i.q0[1] + t[1]) / 2];
  return { c, view: [c[0] - 4.8, c[1] - 2.3, c[0] + 2.8, c[1] + 2.3], tx: c[0] - 3.6 };
};
P.push(defineProbe<SoI, number>({
  id: 'nonholonomic.flow-second-order/bend-direction', concept: 'nonholonomic.flow-second-order', pattern: 'pick-picture',
  prompt: 'Where does the true flow land?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const S = SO[r.int(0, SO.length - 1)]!, q = r.pick(S.q0s), a = r.int(0, 3);
      const R: Mat2 = [[Math.round(Math.cos(a * PI / 2)), -Math.round(Math.sin(a * PI / 2))], [Math.round(Math.sin(a * PI / 2)), Math.round(Math.cos(a * PI / 2))]];
      const mul = (A: Mat2, B: Mat2): Mat2 => [0, 1].map((r0) => [0, 1].map((c0) => A[r0]![0] * B[0][c0]! + A[r0]![1] * B[1][c0]! + 0)) as Mat2;
      const M = mul(mul(R, S.M), [[R[0][0], R[1][0]], [R[0][1], R[1][1]]]);   // R M Rᵀ
      const i = { M, b: clP(mv(R, S.b)), q0: clP(mv(R, q)) };
      const { c, al, pe } = soSplit(i);
      // keep only clear cases: one component at least twice the other
      if (k < 200 && lenP(c) > 1e-6 && Math.abs(pe) < 2 * Math.abs(al) && Math.abs(al) < 2 * Math.abs(pe)) continue;
      const tk = soKind(i);
      const others = r.shuffle((['left', 'right', 'ahead', 'behind', 'none'] as BendK[]).filter((x) => x !== tk)).slice(0, 3);
      return { ...i, opts: r.shuffle([tk, ...others]) };
    }
  },
  scene: (i) => { const { view, tx } = soView(i), tip = soTip(i), [x0, y0, x1, y1] = view; return scene2(view, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
    field(soF(i), 'fixed', { scale: 0.3, opacity: 0.55, region: [x0 + 2.4, y0, x1, y1] }),
    arr(i.q0, tip, 'given', 'εf(q₀)', 3), pt(i.q0, 'accent', 9, 'q₀'),
    txt([tx, y1 - 0.5], `f = ${linStr(i.M, i.b)}`, 18), txt([tx, y1 - 1.05], `ε = ${n(SO_EPS)}`, 16), txt([tx, y1 - 1.55], 'straight step drawn', 12, 'fixed')); },
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => soCard(i, o)) }),
  truth: (i) => i.opts.indexOf(soKind(i)),
  reveal: (i) => [poly(flow(soF(i), i.q0, SO_EPS, 24), 'truth', 3), truthPoint(flowEnd(soF(i), i.q0, SO_EPS))],
  hints: (i) => {
    const F = soF(i), tip = soTip(i), { tx, view } = soView(i), y1 = view[3], c = soCorr(i, 1);
    return [
      [ring(tip, 0.35)],
      [arr(tip, addP(tip, mulP(F(tip), 0.5)), 'hint', 'f there', 2.5), arr(i.q0, addP(i.q0, mulP(F(i.q0), 0.5)), 'hint', undefined, 2)],
      [note([tx, y1 - 2.2], 'how f changes', 13), note([tx, y1 - 2.6], 'along itself', 13)],
      [note([tx, y1 - 3.15], '½ε²(∂f/∂q) f', 15), ...(lenP(c) > 1e-6 ? [arr(tip, addP(tip, mulP(unitP(c), 0.45)), 'hint', undefined, 3)] : [])],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.opts[p] === 'none' && soKind(i) !== 'none', hint: (i) => [note([soView(i).tx, soView(i).view[3] - 3.7], 'f changes along the way', 13)] },
    { test: (p, i) => soKind(i) === 'none' && i.opts[p] !== 'none', hint: (i) => [note([soView(i).tx, soView(i).view[3] - 3.7], 'f is the same all along', 13)] },
  ],
}));

const SO_A: { A: [[number, number], [number, number]]; t: string }[] = [
  { A: [[0, -1], [1, 0]], t: 'rotate' }, { A: [[1, 0], [0, -1]], t: 'saddle' }, { A: [[0, 1], [0, 0]], t: 'shear' },
  { A: [[0, 0], [1, 0]], t: 'shear' }, { A: [[1, 1], [0, 1]], t: 'mixed' }, { A: [[-1, 0], [0, -1]], t: 'shrink' }, { A: [[2, 0], [0, 1]], t: 'stretch' },
];
interface CoI { a: number; b: V2; q0: V2 }
const coF = ({ a, b }: CoI): F2 => (q) => addP(mv(SO_A[a]!.A, q), b);
const coCorr = (i: CoI): V2 => clP(mulP(mv(SO_A[i.a]!.A, coF(i)(i.q0)), 0.5));
P.push(defineProbe<CoI, V2>({
  id: 'nonholonomic.flow-second-order/correction-arrow', concept: 'nonholonomic.flow-second-order', pattern: 'place-vector',
  prompt: 'Draw the ε² correction at the tip.', difficulty: 4,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const i: CoI = { a: r.int(0, SO_A.length - 1), b: [r.int(-1, 1), r.int(-1, 1)], q0: [r.int(-2, 1), r.int(-2, 1)] };
      const f = coF(i)(i.q0), tip = addP(i.q0, f), c = coCorr(i);
      // keep instances where the true flow at ε = 1 still ends near the second-order point (the ε³ rest is small)
      const far = dst(flowEnd(coF(i), i.q0, 1), addP(tip, c)) > 0.35 * lenP(c);
      if (k < 300 && (lenP(f) < 1 || lenP(f) > 2.3 || lenP(c) < 0.5 || lenP(c) > 2.2 || far || !inBox(tip, [-4, -4, 4, 4]) || !inBox(addP(tip, c), [-4.3, -4.3, 4.3, 4.3]))) continue;
      return i;
    }
  },
  scene: (i) => { const f = coF(i)(i.q0), tip = addP(i.q0, f); return scene2([-9.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(coF(i), 'fixed', { scale: 0.25, opacity: 0.45, region: [-4.5, -4.5, 4.5, 4.5] }),
    arr(i.q0, tip, 'given', 'εf(q₀)', 3), pt(i.q0, 'accent', 8, 'q₀'),
    txt([-7.4, 3.6], 'f = A q + b', 20), { k: 'matrix', at: [-8.6, 3.0], rows: SO_A[i.a]!.A, cell: 30 }, txt([-5.3, 2.4], `b = ${fv(i.b)}`, 16),
    txt([-7.4, 0.8], 'ε = 1', 18)); },
  widget: (i) => { const tip = addP(i.q0, coF(i)(i.q0)); return { k: 'vector', from: tip, start: addP(tip, [-0.75, 0.75]), snap: 0.25 }; },
  tolerance: 0.2,
  truth: (i) => clP(addP(addP(i.q0, coF(i)(i.q0)), coCorr(i))),
  reveal: (i) => {
    const f = coF(i)(i.q0), Af = mv(SO_A[i.a]!.A, f), tip = addP(i.q0, f), fl = flow(coF(i), i.q0, 1, 30);
    // the second-order path q₀ + t f + ½t² A f ends exactly at the arrow tip; the true flow is close (ε³ rest)
    const par = Array.from({ length: 21 }, (_, k): V2 => { const t = k / 20; return addP(addP(i.q0, mulP(f, t)), mulP(Af, 0.5 * t * t)); });
    return [truthArrow(tip, addP(tip, coCorr(i)), '½ A f'), poly(par, 'truth', 3), poly(fl, 'fixed', 1.5, { dash: true }), txt(addP(last(fl), [0, -0.45]), 'true flow', 12, 'fixed'),
      { ...seg(addP(tip, coCorr(i)), last(fl), 'fixed', 2.5), label: 'O(ε³)' }];
  },
  hints: (i) => {
    const f = coF(i)(i.q0), tip = addP(i.q0, f), Af = mv(SO_A[i.a]!.A, f);
    return [
      [ring(tip, 0.45)],
      (() => { const q1 = addP(i.q0, mulP(f, 0.25)), f1 = coF(i)(q1), c0 = addP(q1, f);
        return [pt(q1, 'hint', 5), seg(q1, c0, 'hint', 1.5, true), arr(q1, addP(q1, f1), 'hint', 'f there', 2.5), arr(c0, addP(c0, mulP(subP(f1, f), 4)), 'hint', '× 4', 2),
          note([-7.4, -0.2], 'f changes along f', 15)]; })(),
      [box([-7.95, 2.65], 2.0, 1.4), note([-7.4, -1.1], '∂f/∂q = A', 16)],
      [arr(tip, addP(tip, Af), 'hint', 'A f', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const tip = addP(i.q0, coF(i)(i.q0)); return dst(p, addP(tip, mulP(coCorr(i), 2))) < 0.2; }, hint: () => [note([-7.4, -2.4], 'take half of it', 14)] },
    { test: (p, i) => { const tip = addP(i.q0, coF(i)(i.q0)); return dst(p, subP(tip, coCorr(i))) < 0.2; }, hint: () => [note([-7.4, -2.4], 'check the sign', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.bracket-loop-net-motion ═════════════════════════
// br: |[g₁, g₂]| (constant for the shear pairs).
const LP: { t1: string; t2: string; g1: F2; g2: F2; br: number }[] = [
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, x)', g1: () => [1, 0], g2: ([x]) => [0, x], br: 1 },
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, −x)', g1: () => [1, 0], g2: ([x]) => [0, -x], br: 1 },
  { t1: 'g₁ = (0, 1)', t2: 'g₂ = (y, 0)', g1: () => [0, 1], g2: ([, y]) => [y, 0], br: 1 },
  { t1: 'g₁ = (0, 1)', t2: 'g₂ = (−y, 0)', g1: () => [0, 1], g2: ([, y]) => [-y, 0], br: 1 },
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, 2x)', g1: () => [1, 0], g2: ([x]) => [0, 2 * x], br: 2 },
  { t1: 'g₁ = (0, 1)', t2: 'g₂ = (−y/2, 0)', g1: () => [0, 1], g2: ([, y]) => [-y / 2, 0], br: 0.5 },
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (−y, x)', g1: () => [1, 0], g2: ([x, y]) => [-y, x], br: 1 },
];
const LP_SHEAR = LP.length - 2;
interface BlI { pr: number; eps: number; q0: V2 }
const blLoop = (i: BlI, rev = false) => (rev ? loop4(LP[i.pr]!.g2, LP[i.pr]!.g1, i.q0, i.eps) : loop4(LP[i.pr]!.g1, LP[i.pr]!.g2, i.q0, i.eps));
const BL_V: Box = [-9, -4.5, 4.5, 4.5];
// shearOnly: only the shear pairs LP[0..5], whose loop gap is exactly ε²|[g₁, g₂]|. The rotation pair (last) is far from
// ε²[g₁, g₂] at these ε, so it is used only where the answer is the reversed loop (exactly minus the forward gap).
function blGen(r: Rng, shearOnly = false): BlI {
  for (let k = 0; ; k++) {
    const i: BlI = { pr: r.int(0, shearOnly ? LP_SHEAR : LP.length - 1), eps: r.pick([1, 1.5]), q0: [r.int(-2, 1), r.int(-2, 1)] };
    const a = blLoop(i), b = blLoop(i, true), ok = [...a.legs, ...b.legs].flat().every((p) => inBox(p, [-4.3, -4.3, 4.3, 4.3]));
    if (k < 300 && (!ok || dst(a.end, i.q0) < 0.8)) continue;
    return i;
  }
}
const blBase = (i: BlI): El2[] => [{ k: 'grid', step: 1, role: 'fixed', labels: 2 },
  field(LP[i.pr]!.g1, 'given', { scale: 0.3, opacity: 0.6, region: [-4.5, -4.5, 4.5, 4.5] }),
  ...quiver(LP[i.pr]!.g2, gridPts(-4, 4, -4, 4, 1, 0.5), 'accent', 0.35, 1.5),
  txt([-6.8, 3.5], LP[i.pr]!.t1, 18), txt([-6.8, 2.7], LP[i.pr]!.t2, 18, 'accent'), txt([-6.8, 1.8], `ε = ${n(i.eps)}`, 18)];
P.push(defineProbe<BlI, V2>({
  id: 'nonholonomic.bracket-loop-net-motion/loop-end', concept: 'nonholonomic.bracket-loop-net-motion', pattern: 'place-point',
  prompt: 'Where does the four-leg loop end?', difficulty: 3,
  generate: (r) => blGen(r, true),
  scene: (i) => scene2(BL_V, ...blBase(i), pt(i.q0, 'given', 9, 'q₀'), txt([-6.8, 0.8], '+g₁, +g₂, −g₁, −g₂', 15), txt([-6.8, 0.1], 'each for ε', 14)),
  widget: (i) => ({ k: 'point', start: addP(i.q0, [-0.8, -0.8]), snap: 0.1 }),
  tolerance: 0.25,
  truth: (i) => blLoop(i).end,
  reveal: (i) => { const L = blLoop(i); return [...L.legs.map((ps) => poly(ps, 'truth', 3)), arr(i.q0, L.end, 'truth', 'gap', 2), truthPoint(L.end)]; },
  hints: (i) => {
    const L = blLoop(i), g = dst(L.end, i.q0);
    return [
      [ring(i.q0, 0.5)],
      [note([-6.8, -0.8], 'loop doesn’t close', 14)],
      [circ(i.q0, i.eps * i.eps * LP[i.pr]!.br, 'hint', { dash: true, width: 2 }), note([-6.8, -1.5], `gap ≈ ε²·|[g₁, g₂]| = ${n(i.eps * i.eps * LP[i.pr]!.br)}`, 14)],
      L.legs.slice(0, 2).map((ps) => poly(ps, 'hint', 4)),
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, i.q0) < 0.25, hint: () => [note([-6.8, -2.5], 'the fields don’t commute', 14)] },
    { test: (p, i) => dst(p, addP(i.q0, subP(i.q0, blLoop(i).end))) < 0.3, hint: () => [note([-6.8, -2.5], 'gap points the other way', 14)] },
  ],
}));

// Same loop with smaller ε: how long is the gap now?
interface BhI { k: number; eps: number; e2: number }
const bhGap = (k: number, e: number) => k * e * e;
const bhQ0 = ({ k, eps }: BhI): V2 => [-eps / 2, -bhGap(k, eps) / 2];
/** The loop of size e started from the big loop's q₀ (its gap is k e² wherever it starts). */
const bhLoop = (i: BhI, e: number) => loop4(() => [1, 0], ([x]) => [0, i.k * x], bhQ0(i), e);
// every (k, ε, new ε) whose loops fit the view and whose new gap sits on the slider's 1/8 steps
const BH: BhI[] = [0.25, 0.5, 1].flatMap((k) => [1.5, 2, 3, 4].flatMap((eps) => [0.5, 1, 1.5, 2, 3]
  .filter((e2) => e2 < eps && bhGap(k, eps) <= 4.5 && bhGap(k, e2) >= 0.25 && Math.abs(bhGap(k, e2) * 8 - Math.round(bhGap(k, e2) * 8)) < 1e-9)
  .map((e2) => ({ k, eps, e2 }))));
/** "1/4" for simple ratios, else a decimal. */
const frac = (x: number) => { for (const d of [2, 3, 4, 6, 8, 9, 16, 36, 64]) { const m = Math.round(x * d); if (Math.abs(m / d - x) < 1e-9) return m === d ? '1' : `${m}/${d}`; } return n(x); };
P.push(defineProbe<BhI, number>({
  id: 'nonholonomic.bracket-loop-net-motion/shrink-eps', concept: 'nonholonomic.bracket-loop-net-motion', pattern: 'set-value',
  prompt: 'Smaller ε: how long is the gap?', difficulty: 3,
  generate: (r) => r.pick(BH),
  scene: (i) => { const L = bhLoop(i, i.eps), d = bhGap(i.k, i.eps), q0 = bhQ0(i);
    return scene2([-8.5, -3.6, 4.5, 3.6], { k: 'grid', step: 1, role: 'fixed', opacity: 0.4 },
      ...L.legs.map((ps) => poly(ps, 'given', 2.5)), pt(q0, 'given', 7, 'q₀'), pt(L.end, 'given', 7, 'end'), arr(subP(q0, [0.4, 0]), subP(L.end, [0.4, 0]), 'accent', undefined, 3), txt([q0[0] - 1.3, 0], `gap ${n(d)}`, 15, 'accent'),
      txt([-6.6, 3.0], 'g₁ = (1, 0)', 16), txt([-6.6, 2.3], `g₂ = (0, ${i.k === 1 ? '' : n(i.k)}x)`, 16), txt([-6.6, 1.2], `ε = ${n(i.eps)}`, 20), txt([-6.6, 0.3], `new ε = ${n(i.e2)}`, 20, 'accent')); },
  widget: (i) => ({ k: 'value', min: 0, max: bhGap(i.k, i.eps), step: 0.125, start: bhGap(i.k, i.eps), display: 'slider' }),
  truth: (i) => bhGap(i.k, i.e2),
  live: (i, p) => [seg([3.6, -bhGap(i.k, i.eps) / 2], [3.6, -bhGap(i.k, i.eps) / 2 + p], 'pred', 4), txt([3.6, -bhGap(i.k, i.eps) / 2 - 0.4], 'yours', 13, 'pred')],
  reveal: (i) => { const L = bhLoop(i, i.e2), q0 = bhQ0(i); return [...L.legs.map((ps) => poly(ps, 'truth', 2.5)), seg(q0, L.end, 'truth', 4), truthText([-6.6, -2.6], `${n(bhGap(i.k, i.eps))} × (${frac(i.e2 / i.eps)})²`, 18)]; },
  hints: (i) => {
    const r0 = i.e2 / i.eps, L = bhLoop(i, i.e2);
    return [
      [box([-6.6, 0.75], 3.6, 1.9)],
      // the smaller loop from the same q₀: sides along g₁ × r, sides along g₂ × r² (shorter and at smaller x)
      [note([-6.6, -0.6], 'gap ∝ ε²', 18), ...L.legs.map((ps) => poly(ps, 'hint', 2.5, { dash: true }))],
      [note([-6.6, -1.4], `ε × ${frac(r0)} ⇒ gap × ?`, 15)],
      [note([-6.6, -2.1], `(${frac(r0)})² = ${frac(r0 * r0)}`, 15), mark(L.end, 'new end')],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v - (bhGap(i.k, i.eps) * i.e2) / i.eps) < 0.07, hint: () => [note([-6.6, -3.2], 'gap shrinks like ε², not ε', 14)] },
    { test: (v, i) => Math.abs(v - bhGap(i.k, i.eps)) < 0.07, hint: () => [note([-6.6, -3.2], 'smaller loop, smaller gap', 14)] },
  ],
}));

// Reverse the loop's order: which way does the gap point?
P.push(defineProbe<BlI, number>({
  id: 'nonholonomic.bracket-loop-net-motion/reverse-gap', concept: 'nonholonomic.bracket-loop-net-motion', pattern: 'set-angle',
  prompt: 'g₂ first: which way does the gap point?', difficulty: 3,
  generate: blGen,
  scene: (i) => { const L = blLoop(i); return scene2(BL_V, ...blBase(i), ...L.legs.map((ps) => poly(ps, 'given', 2.5)), arr(i.q0, L.end, 'accent', 'g₁ first', 3), pt(i.q0, 'given', 9, 'q₀'),
    txt([-6.8, 0.8], 'now +g₂, +g₁, −g₂, −g₁', 14)); },
  widget: (i) => { const g = subP(blLoop(i).end, i.q0); return { k: 'angle', center: i.q0, start: Math.atan2(g[1], g[0]) + PI / 2, radius: 1.6 }; },
  truth: (i) => { const g = subP(blLoop(i, true).end, i.q0); return cl(Math.atan2(g[1], g[0])); },
  reveal: (i) => { const L = blLoop(i, true); return [...L.legs.map((ps) => poly(ps, 'truth', 2.5)), truthArrow(i.q0, L.end, 'g₂ first')]; },
  hints: (i) => {
    const L = blLoop(i, true);
    return [
      [ring(i.q0, 0.5)],
      [note([-6.8, -0.75], 'swap g₁ and g₂', 15)],
      [note([-6.8, -1.5], '[g₂, g₁] = −[g₁, g₂]', 15)],
      [poly(L.legs[0]!, 'hint', 4), poly(L.legs[1]!, 'hint', 4), mark(last(L.legs[1]!))],
    ];
  },
  misconceptions: [{ test: (p, i) => { const g = subP(blLoop(i).end, i.q0); return angleDiff(p, Math.atan2(g[1], g[0])) < 10 * DEG; }, hint: () => [note([-6.8, -2.3], 'swapping flips the gap', 14)] }],
}));

// ═════════════════════════ nonholonomic.lie-bracket ═════════════════════════
const LB: { t: string; f: F2 }[] = [
  { t: '(1, 0)', f: () => [1, 0] }, { t: '(0, 1)', f: () => [0, 1] }, { t: '(0, x)', f: ([x]) => [0, x] }, { t: '(y, 0)', f: ([, y]) => [y, 0] },
  { t: '(x, 0)', f: ([x]) => [x, 0] }, { t: '(0, y)', f: ([, y]) => [0, y] }, { t: '(−y, x)', f: ([x, y]) => [-y, x] }, { t: '(x, y)', f: ([x, y]) => [x, y] },
  { t: '(0, x²)', f: ([x]) => [0, x * x] }, { t: '(1, y)', f: ([, y]) => [1, y] },
];
interface LbI { a: number; b: number; p: V2 }
const lbVal = ({ a, b, p }: LbI) => br(LB[a]!.f, LB[b]!.f, p);
/** The two bracket terms head to tail: (∂g/∂q) f from the point, then −(∂f/∂q) g from its tip. */
const lbTerms = ({ a, b, p }: LbI, role: Role): El2[] => {
  const t1 = clP(mv(jac(LB[b]!.f, p), LB[a]!.f(p))), t2 = clP(mulP(mv(jac(LB[a]!.f, p), LB[b]!.f(p)), -1)), m = addP(p, t1);
  return [...(lenP(t1) > 1e-6 ? [arr(p, m, role, '(∂g/∂q)f', 2.5)] : []), ...(lenP(t2) > 1e-6 ? [arr(m, addP(m, t2), role, '−(∂f/∂q)g', 2.5)] : [])];
};
P.push(defineProbe<LbI, V2>({
  id: 'nonholonomic.lie-bracket/bracket-at-point', concept: 'nonholonomic.lie-bracket', pattern: 'place-vector',
  prompt: 'Draw [f, g] at the dot.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const i: LbI = { a: r.int(0, LB.length - 1), b: r.int(0, LB.length - 1), p: [r.int(-2, 2), r.int(-2, 2)] };
      const v = lbVal(i);
      if (k < 400 && (i.a === i.b || lenP(v) < 0.9 || Math.abs(v[0]) > 3 || Math.abs(v[1]) > 3 || !inBox(addP(i.p, v), [-4.3, -4.3, 4.3, 4.3]) || Math.abs(v[0] - Math.round(v[0])) > 1e-6 || Math.abs(v[1] - Math.round(v[1])) > 1e-6)) continue;
      return i;
    }
  },
  scene: (i) => scene2([-9.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    pt(i.p, 'given', 9, `(${n(i.p[0])}, ${n(i.p[1])})`),
    ...(lenP(LB[i.a]!.f(i.p)) > 0 ? [arr(i.p, addP(i.p, mulP(unitP(LB[i.a]!.f(i.p)), Math.min(2.5, lenP(LB[i.a]!.f(i.p))))), 'fixed', 'f', 2)] : []),
    ...(lenP(LB[i.b]!.f(i.p)) > 0 ? [arr(i.p, addP(i.p, mulP(unitP(LB[i.b]!.f(i.p)), Math.min(2.5, lenP(LB[i.b]!.f(i.p))))), 'accent', 'g', 2)] : []),
    txt([-7.2, 3.5], `f = ${LB[i.a]!.t}`, 20), txt([-7.2, 2.6], `g = ${LB[i.b]!.t}`, 20, 'accent'),
    txt([-7.2, 1.4], '[f, g] = (∂g/∂q) f − (∂f/∂q) g', 13)),
  widget: (i) => ({ k: 'vector', from: i.p, start: addP(i.p, [0.5, 1.5]), snap: 0.5 }),
  truth: (i) => clP(addP(i.p, lbVal(i))),
  reveal: (i) => {
    const terms = lbTerms(i, 'truth');   // only worth drawing when both terms are there (one term alone is the answer)
    return [...(terms.length === 2 ? terms : []), truthArrow(i.p, addP(i.p, lbVal(i))), truthText([-7.2, -3.8], `[f, g] = ${fv(lbVal(i))}`, 16)];
  },
  hints: (i) => {
    const Jg = jac(LB[i.b]!.f, i.p), Jf = jac(LB[i.a]!.f, i.p), t1 = clP(mv(Jg, LB[i.a]!.f(i.p)));
    return [
      [ring(i.p, 0.45), box([-7.2, 1.4], 4.6, 0.7)],
      [txt([-8.4, 0.4], '∂g/∂q =', 14, 'hint'), { k: 'matrix', at: [-7.3, 0.8], rows: Jg.map((r) => r.map((x) => cl(x))), cell: 26, role: 'hint' }],
      [txt([-8.4, -0.9], '∂f/∂q =', 14, 'hint'), { k: 'matrix', at: [-7.3, -0.5], rows: Jf.map((r) => r.map((x) => cl(x))), cell: 26, role: 'hint' }],
      [note([-7.2, -2.0], `(∂g/∂q) f = ${fv(t1)}`, 15), ...lbTerms(i, 'hint')],
    ];
  },
  misconceptions: [
    { test: (q, i) => dst(q, subP(i.p, lbVal(i))) < 0.2, hint: () => [note([-7.2, -3.0], 'order: (∂g/∂q) f first', 14)] },
    { test: (q, i) => { const t1 = mv(jac(LB[i.b]!.f, i.p), LB[i.a]!.f(i.p)); return lenP(subP(t1, lbVal(i))) > 0.4 && dst(q, addP(i.p, t1)) < 0.2; }, hint: () => [note([-7.2, -3.0], 'subtract (∂f/∂q) g too', 14)] },
  ],
}));

// Arrows only: which way does [f, g] point at the marked point?
const DIRS: V2[] = [[1, 0], [0, 1], [-1, 0], [0, -1]];
interface LdirI { a: number; b: number; p: V2; opts: number[] }
P.push(defineProbe<LdirI, number>({
  id: 'nonholonomic.lie-bracket/bracket-direction', concept: 'nonholonomic.lie-bracket', pattern: 'pick-picture',
  prompt: 'Which way does [f, g] point at P?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const a = r.int(0, 7), b = r.int(0, 7), p: V2 = [r.int(-2, 2), r.int(-2, 2)], v = br(LB[a]!.f, LB[b]!.f, p);
      const ok = a !== b && lenP(v) > 0.5 && (Math.abs(v[0]) < 1e-6 || Math.abs(v[1]) < 1e-6) && lenP(LB[a]!.f(p)) > 0.5 && lenP(LB[b]!.f(p)) > 0.5;
      if (!ok && k < 500) continue;
      return { a, b, p, opts: r.shuffle([0, 1, 2, 3]) };
    }
  },
  scene: (i) => scene2([-7.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', opacity: 0.4 },
    field(LB[i.a]!.f, 'given', { scale: 0.3, opacity: 0.75, region: [-4.5, -4.5, 4.5, 4.5] }),
    ...quiver(LB[i.b]!.f, gridPts(-4, 4, -4, 4, 1, 0.5), 'accent', 0.38, 1.5),
    pt(i.p, 'given', 10, 'P'), txt([-6, 3.4], 'f arrows', 18), txt([-6, 2.5], 'g arrows', 18, 'accent'), txt([-6, 1.3], '[f, g]: loop gap', 14)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((d) => scene2([-1.4, -1.4, 1.4, 1.4], pt([0, 0], 'given', 6), arr([0, 0], mulP(DIRS[d]!, 1.1), 'given', undefined, 4))) }),
  truth: (i) => { const v = unitP(br(LB[i.a]!.f, LB[i.b]!.f, i.p)); return i.opts.findIndex((d) => dst(DIRS[d]!, v) < 1e-3); },
  reveal: (i) => [truthArrow(i.p, addP(i.p, mulP(unitP(br(LB[i.a]!.f, LB[i.b]!.f, i.p)), 1.5)), '[f, g]')],
  hints: (i) => {
    const F = LB[i.a]!.f, G = LB[i.b]!.f, f = F(i.p), g = G(i.p), q1 = addP(i.p, mulP(unitP(f), 1));
    // the fields are affine, so g(P + f) − g(P) = (∂g/∂q) f and f(P + g) − f(P) = (∂f/∂q) g exactly
    const dg = mulP(subP(G(addP(i.p, f)), g), 0.9), df = mulP(subP(F(addP(i.p, g)), f), -0.9), sum = addP(dg, df);
    return [
      [ring(i.p, 0.5)],
      [note([-6, 0.2], 'g changes along f?', 14)],
      [arr(i.p, addP(i.p, mulP(g, 0.5)), 'hint', undefined, 2.5), arr(q1, addP(q1, mulP(G(q1), 0.5)), 'hint', undefined, 2.5), mark(q1)],
      [note([-6, -0.6], 'minus f along g', 14),
        ...(lenP(dg) > 1e-6 ? [arr(i.p, addP(i.p, dg), 'hint', 'Δg', 2.5)] : []), ...(lenP(df) > 1e-6 ? [arr(i.p, addP(i.p, df), 'hint', '−Δf', 2.5)] : []),
        { ...arr(i.p, addP(i.p, sum), 'hint', undefined, 3.5), dash: true }],
    ];
  },
  misconceptions: [{ test: (p, i) => { const v = unitP(br(LB[i.a]!.f, LB[i.b]!.f, i.p)); return dst(DIRS[i.opts[p]!]!, mulP(v, -1)) < 1e-3; }, hint: () => [note([-6, -1.8], '[f, g] = −[g, f]', 14)] }],
}));

// The car: which way does [drive, steer] point? The fields may be the reversed ones (drive backwards, steer clockwise),
// so the side has to be worked out from the picture: [δ·drive, σ·steer] = δσ (sin θ, −cos θ, 0), to the right when δσ = 1.
type CarDir = 'fwd' | 'back' | 'left' | 'right';
const CAR_D: Record<CarDir, V2> = { fwd: [1, 0], back: [-1, 0], left: [0, 1], right: [0, -1] };
interface CbI { th: number; swap: boolean; dv: number; sv: number; opts: CarDir[] }
const cbSide = ({ swap, dv, sv }: CbI): CarDir => ((dv * sv > 0) !== swap ? 'right' : 'left');
P.push(defineProbe<CbI, number>({
  id: 'nonholonomic.lie-bracket/car-bracket', concept: 'nonholonomic.lie-bracket', pattern: 'pick-picture',
  prompt: 'Which way does the bracket move the car?', difficulty: 4,
  generate: (r) => {
    const v = r.pick([[1, 1], [1, -1], [-1, 1], [-1, -1], [1, 1], [1, -1], [-1, 1]] as [number, number][]);
    return { th: r.pick([0, 30, 60, 90, 135, -45]) * DEG, swap: r() < 0.5, dv: v[0], sv: v[1], opts: r.shuffle(['fwd', 'back', 'left', 'right'] as CarDir[]) };
  },
  scene: ({ th, swap, dv, sv }) => scene2([-6.5, -3.4, 6.5, 3.4],
    car({ t: th, x: -2.4, y: 0 }, 'given', 2.4), arr([-2.4, 0], addP([-2.4, 0], mulP(u2(th), 1.9 * dv)), 'accent', 'drive', 2.5), ...spinArc([-2.4, 0], 1.5, sv > 0, 'accent'),
    txt([-2.4, 2.4], sv > 0 ? 'steer: left turn' : 'steer: right turn', 14, 'accent'),
    txt([3, 2.4], dv > 0 ? 'drive = (cos θ, sin θ, 0)' : 'drive = (−cos θ, −sin θ, 0)', 15), txt([3, 1.6], sv > 0 ? 'steer = (0, 0, 1)' : 'steer = (0, 0, −1)', 15),
    txt([3, 0.2], swap ? '[steer, drive]' : '[drive, steer]', 26, 'accent'), txt([3, -1.0], 'q = (x, y, θ)', 14, 'fixed')),
  widget: ({ th, opts }) => ({ k: 'choice', options: opts.map((d) => scene2([-1.8, -1.8, 1.8, 1.8], car({ t: th, x: 0, y: 0 }, 'fixed', 1.6, { opacity: 0.6 }), arr([0, 0], mulP(rotV(CAR_D[d], th), 1.5), 'given', undefined, 4))) }),
  truth: (i) => i.opts.indexOf(cbSide(i)),
  reveal: (i) => {
    const c: V2 = [-2.4, 0], e = 1.4, s1 = i.swap ? i.th + 0.6 * i.sv : i.th, s2 = i.swap ? i.th : i.th + 0.6 * i.sv;
    const m = addP(c, mulP(u2(s1), e * i.dv)), end = subP(m, mulP(u2(s2), e * i.dv));
    return [truthArrow(c, addP(c, mulP(rotV(CAR_D[cbSide(i)], i.th), 2)), 'sideways'), arr(c, m, 'truth', undefined, 2), arr(m, end, 'truth', undefined, 2),
      truthText([3, -2.3], `= ${cbSide(i) === 'right' ? '(sin θ, −cos θ, 0)' : '(−sin θ, cos θ, 0)'}`, 15)];
  },
  hints: (i) => {
    const { th, swap, dv, sv } = i, c: V2 = [-2.4, 0], e = 1.4, t1 = swap ? th + 0.6 * sv : th, t2 = swap ? th : th + 0.6 * sv;
    const m = addP(c, mulP(u2(t1), e * dv)), end = subP(m, mulP(u2(t2), e * dv));
    return [
      [box([3, 0.2], 4.2, 0.9)],
      [note([3, -1.8], dv > 0 ? '∂drive/∂θ = (−sin θ, cos θ, 0)' : '∂drive/∂θ = (sin θ, −cos θ, 0)', 13)],
      [note([3, -2.5], sv > 0 ? 'θ turns drive left' : 'θ turns drive right', 14)],
      [arr(c, m, 'hint', undefined, 2.5), arr(m, end, 'hint', undefined, 2.5), mark(end), note([3, -3.0], swap ? 'steer, drive, unsteer…' : 'drive, steer, back…', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'fwd' || opts[p] === 'back', hint: () => [note([-2.4, -3.0], 'forward parts cancel in loops', 14)] },
    { test: (p, i) => i.opts[p] === (cbSide(i) === 'right' ? 'left' : 'right') && i.dv * i.sv < 0, hint: () => [note([-2.4, -3.0], 'a reversed field flips it', 14)] },
    { test: (p, i) => i.opts[p] === (cbSide(i) === 'right' ? 'left' : 'right'), hint: () => [note([-2.4, -3.0], 'check the bracket order', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.commuting-fields ═════════════════════════
const CP: { t: string; f: F2; g: F2 }[] = [
  { t: '(1, 0) & (0, 1)', f: () => [1, 0], g: () => [0, 1] }, { t: '(1, 0) & (0, x)', f: () => [1, 0], g: ([x]) => [0, x] },
  { t: '(x, 0) & (0, y)', f: ([x]) => [x, 0], g: ([, y]) => [0, y] }, { t: '(1, 0) & (0, y)', f: () => [1, 0], g: ([, y]) => [0, y] },
  { t: '(y, 0) & (0, 1)', f: ([, y]) => [y, 0], g: () => [0, 1] }, { t: '(x, 0) & (y, 0)', f: ([x]) => [x, 0], g: ([, y]) => [y, 0] },
  { t: '(x, y) & (−y, x)', f: ([x, y]) => [x, y], g: ([x, y]) => [-y, x] }, { t: '(1, 1) & (1, −1)', f: () => [1, 1], g: () => [1, -1] },
  { t: '(1, 0) & (−y, x)', f: () => [1, 0], g: ([x, y]) => [-y, x] },
];
const commutes = (k: number) => ([[0.7, 1.2], [-1.3, 0.4], [1.1, -0.8]] as V2[]).every((p) => lenP(br(CP[k]!.f, CP[k]!.g, p)) < 1e-4);
/** A small f, g, −f, −g loop (ε = 0.6 from (1, 1)) scaled into a 1.1 box centred at c, with its gap arrow if it misses. */
function cpMini(k: number, c: V2, role: Role, letter: string): El2[] {
  const L = loop4(CP[k]!.f, CP[k]!.g, [1, 1], 0.6), all = L.legs.flat();
  const xs = all.map((p) => p[0]), ys = all.map((p) => p[1]), mx = (Math.min(...xs) + Math.max(...xs)) / 2, my = (Math.min(...ys) + Math.max(...ys)) / 2;
  const sc = 1.1 / Math.max(0.3, Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)), W = (p: V2): V2 => [c[0] + (p[0] - mx) * sc, c[1] + (p[1] - my) * sc];
  const gap = dst(L.end, [1, 1]) > 1e-3;
  return [...L.legs.map((ps) => poly(ps.map(W), role, 2.5)), pt(W([1, 1]), role, 6),
    ...(gap ? [arr(W([1, 1]), W(L.end), 'accent', undefined, 2.5)] : []), txt([c[0] - 0.95, c[1] + 0.45], letter, 16, role),
    txt([c[0], c[1] - 0.8], gap ? 'gap' : 'closes', 13, role)];
}
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'nonholonomic.commuting-fields/pick-commuting', concept: 'nonholonomic.commuting-fields', pattern: 'pick-picture',
  prompt: 'Pick every pair whose flows commute.', difficulty: 3,
  generate: (r) => {
    const good = r.shuffle(CP.map((_, k) => k).filter(commutes)), bad = r.shuffle(CP.map((_, k) => k).filter((k) => !commutes(k))), ng = r.int(1, 3);
    return { ids: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) };
  },
  scene: () => scene2([-6.5, -4.4, 6.5, 3.2],
    txt([0, 2.6], 'commute ⇔ [f, g] = 0', 22),
    poly([[-4.5, -1.6], [-2.5, -1.6], [-2.5, 0.4], [-4.5, 0.4], [-4.5, -1.6]], 'given', 2.5), pt([-4.5, -1.6], 'accent', 8), txt([-3.5, -2.4], 'loop closes', 14),
    poly([[2.5, -1.6], [4.5, -1.6], [4.6, 0.5], [2.6, 0.4], [2.6, -1.2]], 'given', 2.5), pt([2.5, -1.6], 'accent', 8), pt([2.6, -1.2], 'given', 6), txt([3.5, -2.4], 'gap left', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-2.6, -2.6, 2.6, 2.0], ...quiver(CP[k]!.f, gridPts(-2, 2, -1.5, 1.5, 1), 'fixed', 0.4, 1.5), ...quiver(CP[k]!.g, gridPts(-1.5, 1.5, -1.5, 1.5, 1), 'accent', 0.4, 1.5), txt([0, -2.35], CP[k]!.t, 18))) }),
  truth: ({ ids }) => ids.map((k, i) => (commutes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => ids.flatMap((k, i) => cpMini(k, [-4.5 + 3 * i, -3.25], 'truth', LET(i))),
  hints: ({ ids }) => {
    const b = ids.findIndex((k) => !commutes(k)), v = br(CP[ids[b]!]!.f, CP[ids[b]!]!.g, [1, 1]);
    return [
      [box([0, 2.6], 7.4, 0.8)],
      [note([0, 1.7], 'constants always commute', 14)],
      [note([0, 1.1], `${ids.filter(commutes).length} of 4 commute`, 15)],
      [note([0, 0.5], `${LET(b)} at (1, 1): ${fv(v)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => ids.some((k, i) => CP[k]!.t === '(x, y) & (−y, x)' && !p.includes(i)), hint: () => [note([0, -0.4], 'stretch and turn commute', 14)] },
    { test: (p, { ids }) => p.some((i) => !commutes(ids[i]!)), hint: () => [note([0, -0.4], 'g varies along f', 14)] },
  ],
}));

// Commuting pairs close the loop exactly; the nilpotent non-commuting pairs CP[1] and CP[4] leave the exact gap
// ε²[f, g] (both fields are at most linear, so there is no higher-order rest).
const CPC = [0, 2, 3, 6, 7], CPN = [1, 4];
interface CcI { pr: number; eps: number; q0: V2 }
const ccLoop = ({ pr, eps, q0 }: CcI) => loop4(CP[pr]!.f, CP[pr]!.g, q0, eps);
const ccStart = (i: CcI): V2 => {
  const L = ccLoop(i), m = last(L.legs[1]!);
  for (const d of [[0.7, 0.7], [-0.7, 0.7], [0.7, -0.7], [-0.7, -0.7]] as V2[]) { const s0 = clP(addP(m, d)); if (inBox(s0, [-4.3, -4.3, 4.3, 4.3]) && dst(s0, L.end) > 0.8 && dst(s0, i.q0) > 0.5) return s0; }
  return clP(addP(m, [0.7, 0.7]));
};
P.push(defineProbe<CcI, V2>({
  id: 'nonholonomic.commuting-fields/loop-closes', concept: 'nonholonomic.commuting-fields', pattern: 'place-point',
  prompt: 'After −f and −g, where does it end?', difficulty: 2,
  generate: (r) => {
    const non = r() < 0.4;
    for (let k = 0; ; k++) {
      const i: CcI = { pr: r.pick(non ? CPN : CPC.filter(commutes)), eps: non ? r.pick([0.8, 1]) : r.pick([0.6, 0.8, 1]), q0: [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])] };
      const L = ccLoop(i);
      if (k < 200 && (!L.legs.flat().every((p) => inBox(p, [-4.3, -4.3, 4.3, 4.3])) || dst(last(L.legs[1]!), i.q0) < 1.2)) continue;
      return i;
    }
  },
  scene: (i) => { const L = ccLoop(i), m = last(L.legs[1]!); return scene2([-9, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    field(CP[i.pr]!.f, 'fixed', { scale: 0.3, opacity: 0.45, region: [-4.5, -4.5, 4.5, 4.5] }),
    ...quiver(CP[i.pr]!.g, gridPts(-4, 4, -4, 4, 1, 0.5), 'accent', 0.32, 1.5, 1.4),
    poly(L.legs[0]!, 'given', 3), poly(L.legs[1]!, 'accent', 3), pt(i.q0, 'given', 9, 'q₀'), pt(m, 'accent', 7, 'after +f, +g'),
    txt([-6.8, 3.4], CP[i.pr]!.t, 18), txt([-6.8, 2.5], `ε = ${n(i.eps)}`, 18), txt([-6.8, 1.6], 'next: −f, then −g', 15),
    txt([-6.8, 0.9], 'f: grey, g: violet', 13, 'fixed')); },
  widget: (i) => ({ k: 'point', start: ccStart(i), snap: 0.1 }),
  tolerance: 0.2,
  truth: (i) => ccLoop(i).end,
  reveal: (i) => {
    const L = ccLoop(i), c = commutes(i.pr);
    return [poly(L.legs[2]!, 'truth', 3), poly(L.legs[3]!, 'truth', 3), truthPoint(L.end, c ? 'closes' : 'gap ε²[f, g]'), ...(c ? [] : [arr(i.q0, L.end, 'truth', undefined, 2.5)])];
  },
  hints: (i) => {
    const L = ccLoop(i), m = last(L.legs[1]!), v = br(CP[i.pr]!.f, CP[i.pr]!.g, i.q0);
    return [
      [ring(m, 0.5)],
      [note([-6.8, 0.1], 'is [f, g] zero?', 15)],
      [note([-6.8, -0.6], commutes(i.pr) ? '[f, g] = 0' : `[f, g] = ${fv(v)}`, 15)],
      [poly(L.legs[2]!, 'hint', 4), mark(last(L.legs[2]!))],
    ];
  },
  misconceptions: [
    { test: (p, i) => commutes(i.pr) && dst(p, i.q0) > 0.2 && dst(p, i.q0) < 1.2, hint: () => [note([-6.8, -1.6], '[f, g] = 0: closes', 14)] },
    { test: (p, i) => !commutes(i.pr) && dst(p, i.q0) < 0.2, hint: () => [note([-6.8, -1.6], '[f, g] ≠ 0 here', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.lie-product ═════════════════════════
// A Lie product as a tree: each leaf (f or g) is one leg of size ε, so the net motion is ε^(number of leaves).
type LTree = 'f' | 'g' | [LTree, LTree];
const ltLeaves = (t: LTree): number => (typeof t === 'string' ? 1 : ltLeaves(t[0]) + ltLeaves(t[1]));
const ltDepth = (t: LTree): number => (typeof t === 'string' ? 0 : 1 + Math.max(ltDepth(t[0]), ltDepth(t[1])));
const ltStr = (t: LTree): string => (typeof t === 'string' ? t : `[${ltStr(t[0])}, ${ltStr(t[1])}]`);
const FG: LTree = ['f', 'g'];
const LPX: LTree[] = [FG, ['f', FG], ['g', FG], ['f', ['f', FG]], ['g', ['f', FG]], ['f', ['g', FG]], [FG, ['f', FG]], [FG, ['g', FG]]];
/** Leaf positions of a tree drawn with leaves on y0, spaced dx, centred on cx. */
function ltLayout(t: LTree, cx: number, y0: number, dx: number, dy: number) {
  const nL = ltLeaves(t), x0 = cx - ((nL - 1) * dx) / 2, leaves: V2[] = [], els: El2[] = []; let k = 0;
  const go = (s: LTree): { p: V2; h: number } => {
    if (typeof s === 'string') { const p: V2 = [x0 + k++ * dx, y0]; leaves.push(p); els.push(pt(p, 'accent', 7), txt([p[0], y0 - 0.42], s, 18, 'accent')); return { p, h: 0 }; }
    const a = go(s[0]), b = go(s[1]), h = Math.max(a.h, b.h) + 1, p: V2 = [(a.p[0] + b.p[0]) / 2, y0 + h * dy];
    els.push(seg(p, a.p, 'given', 2), seg(p, b.p, 'given', 2), pt(p, 'given', 5));
    return { p, h };
  };
  go(t);
  return { leaves, els };
}
/** A four-leg loop (right, up, left, down) of side w at c that misses its start by a small gap; legs drawn as arrows. */
const miniLoop = (c: V2, w: number, role: Role, gapRole: Role = role): El2[] => {
  const h = w / 2, g = w * 0.22, pts: V2[] = [[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h + g, c[1] + h], [c[0] - h + g, c[1] - h + g * 0.6]];
  if (w < 0.8) return [poly(pts, role, 2)];   // small icon: no arrowheads
  return [...[0, 1, 2, 3].map((k) => arr(pts[k]!, pts[k + 1]!, role, undefined, 2.2)), pt(pts[0]!, role, 6), arr(pts[0]!, pts[4]!, gapRole, undefined, 2.5)];
};
P.push(defineProbe<{ e: number }, number>({
  id: 'nonholonomic.lie-product/epsilon-power', concept: 'nonholonomic.lie-product', pattern: 'count',
  prompt: 'Its net motion is ε to what power?', difficulty: 3,
  generate: (r) => ({ e: r.int(0, LPX.length - 1) }),
  scene: ({ e }) => {
    const t = LPX[e]!, anchor = e === 0 ? ['[f, [f, g]] ~ ε³', 'known:'] : ['[f, g] ~ ε²', 'known:'];
    return scene2([-6, -3.4, 6, 3.4],
      txt([0, 2.75], ltStr(t), 30, 'accent'), ...ltLayout(t, 0, -0.9, 1.15, 0.6).els,
      ...miniLoop([-4.4, 0.5], 1.3, 'given', 'accent'), txt([-5.5, 0.05], 'gap', 13, 'accent'), txt([-4.4, -0.6], anchor[1]!, 13, 'fixed'), txt([-4.4, -1.2], anchor[0]!, 18),
      txt([-4.4, 1.6], 'legs of size ε', 13, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 8, start: 1 }),
  truth: ({ e }) => ltLeaves(LPX[e]!),
  live: (_i, p) => [txt([4.4, 0.6], `ε^${p}`, 28, 'pred')],
  reveal: ({ e }) => { const t = LPX[e]!, L = ltLayout(t, 0, -0.9, 1.15, 0.6);
    return [...L.leaves.map((q) => circ(q, 0.32, 'truth', { width: 2.5 })), truthText([4.4, -0.5], `${ltLeaves(t)} leaves: ε^${ltLeaves(t)}`, 18)]; },
  hints: ({ e }) => {
    const t = LPX[e]!, L = ltLayout(t, 0, -0.9, 1.15, 0.6), T = ltLeaves(t), inner = T === 3 ? 3 : 2, c: V2 = [4.4, -1.6], h = 0.6;
    return [
      [box([0, 2.75], Math.max(3, ltStr(t).length * 0.3), 0.9)],
      [...L.leaves.map((q) => ring(q, 0.32)), note([0, -2.0], 'each leaf = a leg', 14)],
      [note([-4.4, -2.0], e === 0 ? '3 leaves: ε³' : '2 leaves: ε²', 15)],
      // a loop whose side legs are themselves small loops: an outer leg ε times an inner loop ε^inner
      [poly([[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h], [c[0] - h, c[1] - h]], 'hint', 2.5),
        ...miniLoop([c[0] + h, c[1]], 0.45, 'hint'), ...miniLoop([c[0] - h, c[1]], 0.45, 'hint'),
        note([c[0], c[1] - h - 0.3], 'ε', 14), note([c[0] + h + 0.6, c[1]], `ε^${inner}`, 14),
        note([c[0], -3.05], `ε · ε^${inner} = ε^${inner + 1}`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, { e }) => (v === ltDepth(LPX[e]!) || v === ltDepth(LPX[e]!) + 1) && v !== ltLeaves(LPX[e]!), hint: () => [note([0, -2.6], 'count leaves, not brackets', 14)] },
  ],
}));

const LPP: { t: string; ok: boolean }[] = [
  { t: '[f, [f, g]]', ok: true }, { t: '[g, [f, g]]', ok: true }, { t: '[[f, g], g]', ok: true }, { t: '[f, g]', ok: true }, { t: '[g, [g, [f, g]]]', ok: true },
  { t: 'f + g', ok: false }, { t: 'f · g', ok: false }, { t: '(∂f/∂q) g', ok: false }, { t: '2f − g', ok: false },
];
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'nonholonomic.lie-product/pick-products', concept: 'nonholonomic.lie-product', pattern: 'pick-picture',
  prompt: 'Pick every Lie product of f and g.', difficulty: 2,
  generate: (r) => { const good = r.shuffle([0, 1, 2, 3, 4]), bad = r.shuffle([5, 6, 7, 8]), ng = r.int(1, 3); return { ids: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) }; },
  scene: () => scene2([-6, -3, 6, 3],
    txt([0, 2.2], 'only brackets, nested', 20), txt([-3, 0.4], '[ · , · ]', 30, 'accent'), txt([3, 0.4], 'f, g inside', 18), txt([0, -1.6], '[f, g] = (∂g/∂q) f − (∂f/∂q) g', 15, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-3, -1, 3, 1], txt([0, 0], LPP[k]!.t, 24))) }),
  truth: ({ ids }) => ids.map((k, i) => (LPP[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([0, -2.5], ids.map((k, i) => (LPP[k]!.ok ? LET(i) : '')).filter(Boolean).join(' · '), 24)],
  hints: ({ ids }) => [
    [box([-3, 0.4], 3, 1.1)],
    [note([3, -0.4], 'brackets of brackets', 14)],
    [note([0, -0.9], `${ids.filter((k) => LPP[k]!.ok).length} of 4 fit`, 15)],
    [note([0, -2.3], 'half a bracket ≠ bracket', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => LPP[ids[i]!]!.t === '(∂f/∂q) g'), hint: () => [note([0, -2.9], 'that is only one half', 14)] },
    { test: (p, { ids }) => p.some((i) => ['f + g', '2f − g'].includes(LPP[ids[i]!]!.t)), hint: () => [note([0, -2.9], 'sums are not products', 14)] },
  ],
}));

// A second-level product reaches a direction the first level misses at the point: f = e (constant), g = c(e·q)²/2 · n.
// Then [f, g] = c(e·q) n vanishes on the line e·q = 0 (as g does), but [f, [f, g]] = c n is not zero there.
interface L2I { e: V2; nn: V2; c: number; p: V2 }
const l2F = ({ e }: L2I): F2 => () => e;
const l2G = ({ e, nn, c }: L2I): F2 => (q) => mulP(nn, (c * dotP(e, q) ** 2) / 2);
const l2B = (i: L2I): F2 => (q) => subP(mv(jac(l2G(i), q), l2F(i)(q)), mv(jac(l2F(i), q), l2G(i)(q)));   // [f, g], unrounded so it can be differentiated again
const l2Truth = (i: L2I): V2 => { const v = br(l2F(i), l2B(i), i.p); return [Math.round(v[0] * 1000) / 1000 + 0, Math.round(v[1] * 1000) / 1000 + 0]; };
/** Text for a component: coef·var² / 2 or coef·var. */
const l2Str = (i: L2I, sq: boolean): string => {
  const v = i.e[0] !== 0 ? 'x' : 'y', s = i.e[0] + i.e[1];   // e·q = ±x or ±y
  const comp = (k: number) => {
    const coef = sq ? (i.c * i.nn[k]!) / 2 : i.c * i.nn[k]! * s;
    if (coef === 0) return '0';
    const a = Math.abs(coef), body = sq ? (a === 0.5 ? `${v}²/2` : a === 1 ? `${v}²` : `${n(a)}${v}²`) : (a === 1 ? v : `${n(a)}${v}`);
    return coef < 0 ? `−${body}` : body;
  };
  return `(${comp(0)}, ${comp(1)})`;
};
P.push(defineProbe<L2I, V2>({
  id: 'nonholonomic.lie-product/second-level-direction', concept: 'nonholonomic.lie-product', pattern: 'place-vector',
  prompt: 'Draw [f, [f, g]] at the dot.', difficulty: 4,
  generate: (r) => {
    const e = r.pick([[1, 0], [0, 1], [-1, 0], [0, -1]] as V2[]), nn = mulP(perpP(e), r.sign()), c = r.pick([1, 2]);
    return { e, nn: clP(nn), c, p: clP(mulP(nn, r.pick([-2, -1, 0, 1, 2]))) };
  },
  scene: (i) => scene2([-9.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2, opacity: 0.6 },
    ...quiver(l2B(i), gridPts(-4, 4, -4, 4, 1, 0.5), 'fixed', 0.4, 2, 2.2),
    ...quiver(l2G(i), gridPts(-4, 4, -4, 4, 1, 0), 'accent', 0.4, 2),
    arr([-8.6, -3.2], addP([-8.6, -3.2], mulP(i.e, 0.9)), 'given', 'f', 3),
    pt(i.p, 'given', 9),
    txt([-7.2, 3.5], `f = ${fv(i.e)}`, 18), txt([-7.2, 2.7], `g = ${l2Str(i, true)}`, 18, 'accent'),
    txt([-7.2, 1.7], `[f, g] = ${l2Str(i, false)}`, 16, 'fixed'), txt([-7.2, 1.0], 'grey arrows', 12, 'fixed')),
  widget: (i) => ({ k: 'vector', from: i.p, start: clP(addP(i.p, addP(mulP(i.e, 1), mulP(i.nn, 1)))), snap: 0.5 }),
  tolerance: 0.2,
  truth: (i) => clP(addP(i.p, l2Truth(i))),
  reveal: (i) => { const p1 = addP(i.p, i.e), b1 = l2B(i)(p1); return [truthArrow(i.p, addP(i.p, l2Truth(i)), '[f, [f, g]]'),
    arr(p1, addP(p1, b1), 'truth', undefined, 2), truthText([-7.2, -2.4], `= ${fv(l2Truth(i))}`, 18)]; },
  hints: (i) => {
    const p1 = addP(i.p, i.e), p0 = subP(i.p, i.e);
    return [
      [ring(i.p, 0.45), note([-7.2, 0.1], 'g = 0, [f, g] = 0', 14)],
      [nudge(i.p, addP(i.p, mulP(i.e, 1.4)), 'along f')],
      [note([-7.2, -0.7], 'change of [f, g]', 14), note([-7.2, -1.3], 'along f', 14)],
      [arr(p1, addP(p1, l2B(i)(p1)), 'hint', '[f, g]', 3), arr(p0, addP(p0, l2B(i)(p0)), 'hint', undefined, 3), mark(p1), mark(p0)],
    ];
  },
  misconceptions: [
    { test: (q, i) => dst(q, i.p) < 0.3, hint: () => [note([-7.2, -3.3], 'zero here, not nearby', 14)] },
    { test: (q, i) => dst(q, subP(i.p, l2Truth(i))) < 0.3, hint: () => [note([-7.2, -3.3], 'which way does it grow?', 14)] },
  ],
}));

// ═════════════════════════ nonholonomic.linear-field-bracket ═════════════════════════
type M2 = [[number, number], [number, number]];
const mm = (A: M2, B: M2): M2 => [[A[0][0] * B[0][0] + A[0][1] * B[1][0], A[0][0] * B[0][1] + A[0][1] * B[1][1]], [A[1][0] * B[0][0] + A[1][1] * B[1][0], A[1][0] * B[0][1] + A[1][1] * B[1][1]]];
const msub = (A: M2, B: M2): M2 => [[A[0][0] - B[0][0], A[0][1] - B[0][1]], [A[1][0] - B[1][0], A[1][1] - B[1][1]]];
const meq = (A: M2, B: M2) => A.every((r, i) => r.every((x, j) => Math.abs(x - B[i]![j]!) < 1e-9));
const mz = (A: M2): M2 => A.map((r) => r.map((x) => x + 0)) as M2;
const LMS: M2[] = [[[0, -1], [1, 0]], [[1, 0], [0, -1]], [[0, 1], [0, 0]], [[0, 0], [1, 0]], [[1, 0], [0, 0]], [[0, 1], [1, 0]], [[1, 1], [0, 1]]];
type LfK = 'BA-AB' | 'AB-BA' | 'AB' | 'BA';
const lfMat = (A: M2, B: M2, k: LfK): M2 => mz(k === 'BA-AB' ? msub(mm(B, A), mm(A, B)) : k === 'AB-BA' ? msub(mm(A, B), mm(B, A)) : k === 'AB' ? mm(A, B) : mm(B, A));
const linCard = (M: M2): Scene2 => scene2([-5.2, -2.4, 4.6, 2.4], ...quiverAt((p) => mv(M, p), [2, 0], 1.5, 'fixed', 0.42, 2, 1.5), { k: 'matrix', at: [-4.4, 0.8], rows: M, cell: 30, role: 'given' });
interface LfI { a: number; b: number; opts: LfK[] }
P.push(defineProbe<LfI, number>({
  id: 'nonholonomic.linear-field-bracket/bracket-matrix', concept: 'nonholonomic.linear-field-bracket', pattern: 'pick-picture',
  prompt: 'Which matrix C gives [Aq, Bq] = Cq?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const a = r.int(0, LMS.length - 1), b = r.int(0, LMS.length - 1), A = LMS[a]!, B = LMS[b]!;
      const ms = (['BA-AB', 'AB-BA', 'AB', 'BA'] as LfK[]).map((x) => lfMat(A, B, x));
      const distinct = ms.every((M, i) => ms.every((N, j) => i === j || !meq(M, N)));
      if (k < 300 && (a === b || !distinct)) continue;
      return { a, b, opts: r.shuffle(['BA-AB', 'AB-BA', 'AB', 'BA'] as LfK[]) };
    }
  },
  scene: ({ a, b }) => scene2([-7, -3.6, 7, 3.6],
    txt([-4.6, 2.9], 'f = A q', 20), { k: 'matrix', at: [-5.6, 2.2], rows: LMS[a]!, cell: 34 },
    ...quiverAt((p) => mv(LMS[a]!, p), [-4.6, -1.4], 1.5, 'given', 0.4, 2),
    txt([0.6, 2.9], 'g = B q', 20, 'accent'), { k: 'matrix', at: [-0.4, 2.2], rows: LMS[b]!, cell: 34, role: 'accent' },
    ...quiverAt((p) => mv(LMS[b]!, p), [0.6, -1.4], 1.5, 'accent', 0.4, 2),
    txt([5, 1.2], '[f, g] = C q', 18), txt([5, 0.3], 'C = ?', 22)),
  widget: ({ a, b, opts }) => ({ k: 'choice', options: opts.map((o) => linCard(lfMat(LMS[a]!, LMS[b]!, o))) }),
  truth: ({ opts }) => opts.indexOf('BA-AB'),
  reveal: ({ a, b }) => [truthText([5, -1.2], 'C = BA − AB', 18), { k: 'matrix', at: [4.0, -1.8], rows: lfMat(LMS[a]!, LMS[b]!, 'BA-AB'), cell: 34, role: 'truth' }],
  hints: ({ a, b }) => [
    [box([5, 0.75], 3.6, 1.8)],
    [note([5, -0.6], '∂(Bq)/∂q = B', 15)],
    [note([5, -1.3], '[f, g] = B(Aq) − A(Bq)', 14)],
    [txt([4.3, -2.2], 'BA =', 15, 'hint'), { k: 'matrix', at: [4.9, -1.75], rows: mz(mm(LMS[b]!, LMS[a]!)), cell: 26, role: 'hint' }],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'AB-BA', hint: () => [note([0, -3.2], 'flipped: BA comes first', 14)] },
    { test: (p, { opts }) => opts[p] === 'AB' || opts[p] === 'BA', hint: () => [note([0, -3.2], 'a bracket is a difference', 14)] },
  ],
}));

const LCA: { A: M2; t: string; pool: M2[] }[] = [
  { A: [[0, -1], [1, 0]], t: 'turn', pool: [[[1, 0], [0, 1]], [[0, -1], [1, 0]], [[2, 0], [0, 2]], [[1, -1], [1, 1]], [[1, 0], [0, -1]], [[0, 1], [1, 0]], [[1, 0], [0, 0]], [[0, 1], [0, 0]]] },
  { A: [[1, 0], [0, 2]], t: 'stretch', pool: [[[2, 0], [0, 1]], [[1, 0], [0, 0]], [[3, 0], [0, -1]], [[1, 0], [0, 1]], [[0, 1], [0, 0]], [[0, -1], [1, 0]], [[1, 1], [0, 1]], [[0, 1], [1, 0]]] },
  { A: [[0, 1], [0, 0]], t: 'shear', pool: [[[1, 0], [0, 1]], [[0, 2], [0, 0]], [[1, 1], [0, 1]], [[1, 0], [0, -1]], [[0, 0], [1, 0]], [[0, -1], [1, 0]], [[1, 0], [0, 0]]] },
];
const comm = (A: M2, B: M2) => meq(mm(A, B), mm(B, A));
interface LcI { a: number; ids: number[] }
P.push(defineProbe<LcI, number[]>({
  id: 'nonholonomic.linear-field-bracket/pick-commuting', concept: 'nonholonomic.linear-field-bracket', pattern: 'pick-picture',
  prompt: 'Pick every B whose field commutes with Aq.', difficulty: 3,
  generate: (r) => {
    const a = r.int(0, LCA.length - 1), L = LCA[a]!;
    const good = r.shuffle(L.pool.map((_, k) => k).filter((k) => comm(L.A, L.pool[k]!))), bad = r.shuffle(L.pool.map((_, k) => k).filter((k) => !comm(L.A, L.pool[k]!))), ng = r.int(1, 2);
    return { a, ids: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) };
  },
  scene: ({ a }) => scene2([-7, -3.4, 7, 3.4],
    txt([-4, 2.8], 'f = A q', 20), { k: 'matrix', at: [-5, 2.1], rows: LCA[a]!.A, cell: 34 },
    ...quiverAt((p) => mv(LCA[a]!.A, p), [-0.6, 0.2], 1.5, 'given', 0.45, 2),
    txt([3.6, 2.8], '[f, g] = (BA − AB)q', 15), txt([3.6, -2.6], 'commute ⇔ AB = BA', 16, 'accent')),
  widget: ({ a, ids }) => ({ k: 'pick', options: ids.map((k) => linCard(LCA[a]!.pool[k]!)) }),
  truth: ({ a, ids }) => ids.map((k, i) => (comm(LCA[a]!.A, LCA[a]!.pool[k]!) ? i : -1)).filter((i) => i >= 0),
  // reveal: the bracket field (BA − AB)q of the first non-commuting card, and a dot for the first commuting one
  reveal: ({ a, ids }) => {
    const L = LCA[a]!, nb = ids.findIndex((k) => !comm(L.A, L.pool[k]!)), cb = ids.findIndex((k) => comm(L.A, L.pool[k]!));
    const C = nb >= 0 ? mz(msub(mm(L.pool[ids[nb]!]!, L.A), mm(L.A, L.pool[ids[nb]!]!))) : null;
    return [
      truthText([-4, -2.6], ids.map((k, i) => (comm(L.A, L.pool[k]!) ? LET(i) : '')).filter(Boolean).join(' · '), 24),
      ...(C ? [...quiverAt((p) => mv(C, p), [3.6, 0.2], 1.5, 'truth', 0.42, 2, 1.8), truthText([3.6, -2.05], `${LET(nb)}: [f, g] ≠ 0`, 15)] : []),
      ...(cb >= 0 ? [truthPoint([-2.0, -2.05]), truthText([-0.4, -2.05], `${LET(cb)}: [f, g] = 0`, 15)] : []),
    ];
  },
  hints: ({ a, ids }) => {
    const L = LCA[a]!, b = ids.findIndex((k) => !comm(L.A, L.pool[k]!)), B = L.pool[ids[b]!]!;
    return [
      [box([3.6, -2.6], 4.6, 0.8)],
      [note([-4, -0.2], 'multiples of I always', 14)],
      [note([-4, -0.9], `${ids.filter((k) => comm(L.A, L.pool[k]!)).length} of 4 commute`, 14)],
      [txt([-5.6, -1.9], `${LET(b)}: AB − BA =`, 13, 'hint'), { k: 'matrix', at: [-3.9, -1.5], rows: mz(msub(mm(L.A, B), mm(B, L.A))), cell: 24, role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, { a, ids }) => ids.some((k, i) => comm(LCA[a]!.A, LCA[a]!.pool[k]!) && meq(LCA[a]!.pool[k]!, [[1, 0], [0, 1]]) && !p.includes(i)), hint: () => [note([0, 0.6], 'I commutes with everything', 14)] },
  ],
}));
