// Manipulator kinematics, part 2: inverse kinematics by subproblems, decoupling, redundancy and
// closed chains (parallel mechanisms, linkages, Stewart platforms). Every probe is a picture of an
// arm or a mechanism: where the tool lands, which joint angles reach a target, which way a loop moves.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthText, truthFrame, shuffled, scramble, snapTo, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Pose2, type Scene2, type Scene3, type Rng, type ProbeDef,
} from '../kit.ts';
import {
  rotX, rotY, rotZ, homog, mul, mulV, cross, dot as dot3, add, sub, scale, norm, normalize, angleDiff, wrap,
  rotationAngle, transpose, rotOf, transOf, type Mat,
} from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type R2 = El2['role'];
type R3 = El3['role'];
type View = readonly [number, number, number, number];
const ad = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const df = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const sc = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const len = (a: V2) => Math.hypot(a[0], a[1]);
const d2 = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const pol = (r: number, t: number): V2 => [r * Math.cos(t), r * Math.sin(t)];
const ang = (a: V2) => Math.atan2(a[1], a[0]);
const rot = (t: number, v: V2): V2 => [Math.cos(t) * v[0] - Math.sin(t) * v[1], Math.sin(t) * v[0] + Math.cos(t) * v[1]];
const mid = (a: V2, b: V2): V2 => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
const lerp2 = (a: V2, b: V2, t: number): V2 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
const cl = (x: number) => Number(x.toFixed(6));
const c2 = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const ad3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
const df3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
const d3 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);
const cl3 = (p: readonly number[]): V3 => [cl(p[0]!), cl(p[1]!), cl(p[2]!)];
/** Degrees with a true minus sign. */
const dg = (d: number) => `${d < 0 ? '−' : ''}${Math.abs(Math.round(d))}°`;
const wrapDeg = (d: number) => { let x = ((d + 180) % 360 + 360) % 360 - 180; if (x === -180) x = 180; return x; };

const txt = (at: V2, text: string, size = 16, role: R2 = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: R2 = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const dot = (at: V2, role: R2 = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: R2 = 'fixed', dash = false, fill = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const armEl = (pts: readonly V2[], role: R2 = 'given', width?: number, opacity?: number): El2 =>
  ({ k: 'arm', pts, role, ...(width ? { width } : {}), ...(opacity !== undefined ? { opacity } : {}) });
const arcEl = (c: V2, r: number, a0: number, a1: number, role: R2 = 'hint', label?: string): El2 => ({ k: 'arc', c, r, a0, a1, role, ...(label ? { label } : {}) });
const arrow = (from: V2, to: V2, role: R2 = 'given', label?: string, width?: number): El2 => ({ k: 'arrow', from, to, role, ...(label ? { label } : {}), ...(width ? { width } : {}) });
const poly = (pts: readonly V2[], role: R2 = 'given', closed = true, fill = false, width = 2): El2 => ({ k: 'polyline', pts, role, closed, fill, width });
const grid = (step = 1, labels?: number): El2 => ({ k: 'grid', step, role: 'fixed', ...(labels ? { labels } : {}) });
/** Arrowed arc about c from angle a0 to a1. */
const turnArrow = (c: V2, r: number, a0: number, a1: number, role: R2 = 'hint', label?: string, size = 15): El2[] => {
  const e = a0 + (a1 - a0) * 0.9, tip = ad(c, pol(r, a1)), pre = ad(c, pol(r, e));
  return [arcEl(c, r, a0, e, role), arrow(pre, tip, role, undefined, 2.5),
    ...(label ? [txt(ad(c, pol(r + 0.45, (a0 + a1) / 2)), label, size, role)] : [])];
};
/** A length bar: a segment with end ticks and a label above it. */
const lenBar = (from: V2, L: number, label: string, role: R2 = 'given', size = 16): El2[] => {
  const to: V2 = [from[0] + L, from[1]];
  return [seg(from, to, role, 3), seg([from[0], from[1] - 0.15], [from[0], from[1] + 0.15], role, 2), seg([to[0], to[1] - 0.15], [to[0], to[1] + 0.15], role, 2),
    txt([from[0] + L / 2, from[1] + 0.4], label, size, role)];
};
/** Forward kinematics of a planar chain: relative joint angles q, link lengths L. Returns base … tip. */
const chain = (base: V2, L: readonly number[], q: readonly number[]): V2[] => {
  const out: V2[] = [base]; let p = base, a = 0;
  L.forEach((l, i) => { a += q[i]!; p = ad(p, pol(l, a)); out.push(p); });
  return out;
};
/** Where two circles cross (0, 1 or 2 points). First point: left of c1 → c2. */
function circX(c1: V2, r1: number, cc: V2, r2: number): V2[] {
  const d = d2(c1, cc);
  if (d < 1e-9 || d > r1 + r2 + 1e-9 || d < Math.abs(r1 - r2) - 1e-9) return [];
  const a = (r1 * r1 - r2 * r2 + d * d) / (2 * d), h = Math.sqrt(Math.max(0, r1 * r1 - a * a));
  const u = sc(df(cc, c1), 1 / d), m = ad(c1, sc(u, a)), nn: V2 = [-u[1], u[0]];
  return h < 1e-9 ? [m] : [ad(m, sc(nn, h)), ad(m, sc(nn, -h))];
}
/** Two-link elbow: the elbow point reaching w from base o (links a, b), on the given side (+1 left of o→w). */
const elbowOf = (o: V2, a: number, b: number, w: V2, side: 1 | -1): V2 | null => { const s = circX(o, a, w, b); return s.length ? s[side === 1 ? 0 : s.length - 1]! : null; };
/** Pick by rejection so that `ok` holds (deterministic in the seed). */
function until<T>(r: Rng, make: (r: Rng) => T, ok: (t: T) => boolean, tries = 400): T {
  let t = make(r);
  for (let k = 0; k < tries && !ok(t); k++) t = make(r);
  return t;
}
const inView = (p: V2, v: View, m = 0.3) => p[0] > v[0] + m && p[0] < v[2] - m && p[1] > v[1] + m && p[1] < v[3] - m;
/** A small card with centred text. */
const textCard = (s: string, size = 28, extra: El2[] = []): Scene2 => scene2([-2, -1.5, 2, 1.5], txt([0, 0], s, size), ...extra);
/** Judge a point against several acceptable answers. */
const nearestOk = (p: V2, sols: readonly V2[], tol: number) => { const e = Math.min(...sols.map((s) => d2(p, s))); return { ok: e <= tol, err: e }; };
const angOk = (p: number, sols: readonly number[], tol = 8 * DEG) => { const e = Math.min(...sols.map((s) => angleDiff(p, s))); return { ok: e <= tol, err: e }; };

// ───── planar mechanism pictures (ground pivots, bars, hinges, sliders, telescoping legs) ─────
const groundPivot = (at: V2, s = 1, role: R2 = 'fixed'): El2[] => [
  poly([[at[0] - 0.24 * s, at[1] - 0.34 * s], [at[0] + 0.24 * s, at[1] - 0.34 * s], at], role, true, true, 1.5),
  seg([at[0] - 0.36 * s, at[1] - 0.36 * s], [at[0] + 0.36 * s, at[1] - 0.36 * s], role, 2.5)];
const barEl = (a: V2, b: V2, role: R2 = 'given', w = 6): El2 => seg(a, b, role, w);
const hingeEl = (at: V2, role: R2 = 'given', size = 5): El2 => dot(at, role, size);
const motorEl = (at: V2, s = 1): El2[] => [poly([[at[0] - 0.2 * s, at[1] - 0.2 * s], [at[0] + 0.2 * s, at[1] - 0.2 * s], [at[0] + 0.2 * s, at[1] + 0.2 * s], [at[0] - 0.2 * s, at[1] + 0.2 * s]], 'accent', true, true, 2.5)];
/** A telescoping (sliding) leg from a to b: a wide sleeve then a thin rod. */
const legEl = (a: V2, b: V2, role: R2 = 'given', wide = 9, thin = 4, split = 0.5): El2[] => { const m = lerp2(a, b, split); return [seg(a, m, role, wide), seg(m, b, role, thin)]; };
const sliderBlock = (at: V2, role: R2 = 'given', w = 0.42, h = 0.26): El2 => poly([[at[0] - w, at[1] - h], [at[0] + w, at[1] - h], [at[0] + w, at[1] + h], [at[0] - w, at[1] + h]], role, true, true, 2.5);

type MechKind = 'open2' | 'open3' | 'fourbar' | 'fivebar' | 'triangle' | 'slidercrank' | 'six' | 'rpr3' | 'rpr2' | 'rr2';
interface MechInfo { N: number; g: number; sumf: number; closed: boolean; legs: number }
const MECH: Record<MechKind, MechInfo> = {
  open2: { N: 3, g: 2, sumf: 2, closed: false, legs: 1 },
  open3: { N: 4, g: 3, sumf: 3, closed: false, legs: 1 },
  fourbar: { N: 4, g: 4, sumf: 4, closed: true, legs: 2 },
  fivebar: { N: 5, g: 5, sumf: 5, closed: true, legs: 2 },
  triangle: { N: 3, g: 3, sumf: 3, closed: true, legs: 2 },
  slidercrank: { N: 4, g: 4, sumf: 4, closed: true, legs: 2 },
  six: { N: 6, g: 7, sumf: 7, closed: true, legs: 3 },
  rpr3: { N: 8, g: 9, sumf: 9, closed: true, legs: 3 },
  rpr2: { N: 6, g: 6, sumf: 6, closed: true, legs: 2 },
  rr2: { N: 4, g: 4, sumf: 4, closed: true, legs: 2 },
};
const planarF = (m: MechInfo) => 3 * (m.N - 1 - m.g) + m.sumf;
const spatialF = (m: MechInfo) => 6 * (m.N - 1 - m.g) + m.sumf;
/** Joint positions of each mechanism (in a box about [−0.5, 3.5] × [−0.5, 3]). */
const MP = {
  open2: [[0, 0], [1.1, 1.6], [2.8, 1.2]] as V2[],
  open3: [[0, 0], [0.8, 1.5], [2.2, 1.9], [3.1, 0.8]] as V2[],
  fourbar: [[0, 0], [0.5, 1.5], [2.4, 1.9], [2.8, 0]] as V2[],
  fivebar: [[0, 0], [-0.3, 1.4], [1.3, 2.4], [2.9, 1.4], [2.6, 0]] as V2[],
  triangle: [[0, 0], [1.4, 2.1], [2.8, 0]] as V2[],
  slidercrank: [[0, 0.5], [0.7, 1.6], [2.9, 0.5]] as V2[],
  six: [[0, 0], [0.3, 1.3], [1.9, 1.6], [2.6, 0], [1.0, 2.5], [2.5, 2.9], [3.4, 1.7]] as V2[],
  rpr3: [[-0.2, 0], [3.2, 0], [1.5, -0.2], [0.8, 2.0], [2.2, 2.0], [1.5, 2.9]] as V2[],
  rpr2: [[-0.2, 0], [3.2, 0], [0.7, 2.2], [2.3, 2.2]] as V2[],
  rr2: [[-0.2, 0], [3.2, 0], [0.7, 2.2], [2.3, 2.2]] as V2[],
};
/** Draw a mechanism. `jr` recolours joints by index (e.g. motors / highlights). */
function mechEls(kind: MechKind, o: V2 = [0, 0], s = 1, role: R2 = 'given', hl: number[] = [], motors: number[] = []): El2[] {
  const p = MP[kind].map((q) => ad(o, sc(q, s)));
  const out: El2[] = [];
  const hinge = (i: number) => out.push(hl.includes(i) ? dot(p[i]!, 'accent', 9) : hingeEl(p[i]!, role, 5));
  const w = 6 * Math.min(1, s + 0.2);
  switch (kind) {
    case 'open2': out.push(...groundPivot(p[0]!, s), barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w)); [0, 1].forEach(hinge); out.push(dot(p[2]!, 'accent', 4)); break;
    case 'open3': out.push(...groundPivot(p[0]!, s), barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w), barEl(p[2]!, p[3]!, role, w)); [0, 1, 2].forEach(hinge); out.push(dot(p[3]!, 'accent', 4)); break;
    case 'fourbar': out.push(...groundPivot(p[0]!, s), ...groundPivot(p[3]!, s), barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w), barEl(p[2]!, p[3]!, role, w)); [0, 1, 2, 3].forEach(hinge); break;
    case 'fivebar': out.push(...groundPivot(p[0]!, s), ...groundPivot(p[4]!, s), barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w), barEl(p[2]!, p[3]!, role, w), barEl(p[3]!, p[4]!, role, w)); [0, 1, 2, 3, 4].forEach(hinge); break;
    case 'triangle': out.push(...groundPivot(p[0]!, s), ...groundPivot(p[2]!, s), barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w)); [0, 1, 2].forEach(hinge); break;
    case 'slidercrank': out.push(...groundPivot(p[0]!, s), seg([p[0]![0] + 0.9 * s, p[2]![1] - 0.27 * s], [p[2]![0] + 0.8 * s, p[2]![1] - 0.27 * s], 'fixed', 3),
      barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w), sliderBlock(p[2]!, role, 0.4 * s, 0.25 * s)); [0, 1, 2].forEach(hinge); break;
    case 'six': out.push(...groundPivot(p[0]!, s), ...groundPivot(p[3]!, s), ...groundPivot(p[6]!, s), barEl(p[0]!, p[1]!, role, w),
      poly([p[1]!, p[2]!, p[4]!], role, true, true, 2.5), barEl(p[2]!, p[3]!, role, w), barEl(p[4]!, p[5]!, role, w), barEl(p[5]!, p[6]!, role, w)); [0, 1, 2, 3, 4, 5, 6].forEach(hinge); break;
    case 'rpr3': out.push(...[0, 1, 2].flatMap((i) => groundPivot(p[i]!, s)), poly([p[3]!, p[4]!, p[5]!], role, true, true, 2.5),
      ...[0, 1, 2].flatMap((i) => legEl(p[i]!, p[i + 3]!, role, 9 * Math.min(1, s + 0.2), 4))); [0, 1, 2, 3, 4, 5].forEach(hinge); break;
    case 'rpr2': case 'rr2': out.push(...groundPivot(p[0]!, s), ...groundPivot(p[1]!, s), barEl(p[2]!, p[3]!, role, w + 3),
      ...(kind === 'rpr2' ? [...legEl(p[0]!, p[2]!, role, 9 * Math.min(1, s + 0.2), 4), ...legEl(p[1]!, p[3]!, role, 9 * Math.min(1, s + 0.2), 4)] : [barEl(p[0]!, p[2]!, role, w), barEl(p[1]!, p[3]!, role, w)])); [0, 1, 2, 3].forEach(hinge); break;
  }
  for (const m of motors) out.push(...motorEl(p[m]!, s));
  return out;
}
const MCARD: View = [-0.9, -0.8, 3.9, 3.3];
const mechCard = (kind: MechKind, extra: El2[] = [], hl: number[] = [], motors: number[] = []): Scene2 => scene2(MCARD, ...mechEls(kind, [0, 0], 1, 'given', hl, motors), ...extra);

// ═════════════ kinematics.subproblem-3: rotate to a distance ═════════════
const SP3V: View = [-8.5, -4.4, 8.5, 4.4];
interface Sp3 { rho: number; a0: number; q: V2; delta: number; sols: V2[] }
const genSp3 = (r: Rng): Sp3 => until(r, (r) => {
  const rho = r.pick([2, 2.5, 3]), a0 = r.int(0, 11) * 30 * DEG, D = r.pick([1.5, 2, 2.5, 3, 3.5]), b = (r.int(0, 11) * 30 + 15) * DEG;
  const q = c2(pol(D, b)), lo = Math.abs(rho - D) + 0.7, hi = Math.min(rho + D - 0.7, 4.5);
  const delta = snapTo(r.uniform(lo, Math.max(lo, hi)), 0.5);
  return { rho, a0, q, delta, sols: circX([0, 0], rho, q, delta).map(c2) };
}, (s) => s.sols.length === 2 && Math.abs(len(s.q) - s.rho) > 0.8 && d2(s.sols[0]!, s.sols[1]!) > 1.4 && Math.abs(d2(pol(s.rho, s.a0), s.q) - s.delta) > 0.7
  && d2(ad(s.sols[0]!, [1.5, -1.5]), s.sols[1]!) > 0.6 && s.sols.every((p) => inView(p, SP3V, 0.6)) && inView(s.q, SP3V, 0.8));
const sp3Base = (s: Sp3, armAt = s.a0): El2[] => [
  circ([0, 0], s.rho, 'fixed', true), armEl([[0, 0], pol(s.rho, armAt)], 'given', 11),
  txt([0.45, -0.55], 'axis', 13, 'fixed'), dot(s.q, 'accent', 8, 'q'),
  ...lenBar([-8, 3.6], s.delta, `δ = ${n(s.delta)}`),
];
P.push(defineProbe<Sp3, V2>({
  id: 'kinematics.subproblem-3/place-stop', concept: 'kinematics.subproblem-3', pattern: 'place-point', prompt: 'Turn p until it is δ from q.', difficulty: 2,
  generate: genSp3,
  scene: (s) => scene2(SP3V, grid(), ...sp3Base(s), txt(ad(pol(s.rho, s.a0), pol(0.55, s.a0)), 'p', 18)),
  widget: (s) => ({ k: 'point', start: c2(pol(s.rho, s.a0)), snap: 0.05 }),
  truth: (s) => s.sols[0]!,
  judge: (p, s) => nearestOk(p, s.sols, 0.25),
  reveal: (s) => [circ(s.q, s.delta, 'truth', true), ...s.sols.map((p, k) => truthPoint(p, `stop ${k + 1}`))],
  hints: (s) => [
    [ring(s.q, 0.45), note(ad(s.q, [1.1, 0.5]), 'δ from q', 14)],
    [...turnArrow([0, 0], s.rho, s.a0 + 0.15, s.a0 + 1.4), ...turnArrow([0, 0], s.rho, s.a0 - 0.15, s.a0 - 1.4), note(ad(pol(s.rho + 0.9, s.a0), [0, -0.5]), 'p stays on circle', 14)],
    s.sols.map((p) => arcEl([0, 0], s.rho, ang(p) - 0.4, ang(p) + 0.4)),
    [circ(s.q, s.delta, 'hint', true), note(ad(s.q, [0, -s.delta - 0.35]), 'all points δ away', 13)],
  ],
  misconceptions: [
    { test: (p, s) => Math.abs(len(p) - s.rho) > 0.35, hint: (s) => [circ([0, 0], s.rho, 'hint'), note([0, -s.rho - 0.5], 'stay on p’s circle', 14)] },
    { test: (p, s) => Math.abs(len(p) - s.rho) <= 0.35 && Math.abs(d2(p, s.q) - s.delta) > 0.4, hint: (s) => [seg([-8, 3.3], [-8 + s.delta, 3.3], 'hint', 3), note([5.5, -3.8], 'measure from q', 14)] },
  ],
}));

const TRI: readonly (readonly [number, number, number])[] = [[5, 3, 4], [5, 4, 3], [2.5, 1.5, 2], [2.5, 2, 1.5], [6.5, 2.5, 6]];
P.push(defineProbe<{ t: readonly [number, number, number]; up: boolean }, number>({
  id: 'kinematics.subproblem-3/projected-distance', concept: 'kinematics.subproblem-3', pattern: 'set-value', prompt: 'How long is the flat distance δ′?', difficulty: 2,
  generate: (r) => ({ t: r.pick(TRI), up: r() < 0.5 }),
  scene: ({ t: [dl, h], up }) => {
    const hq = up ? 0.6 : 0.6 + h, hp = up ? 0.6 + h : 0.6, q: V2 = [1, hq];
    return scene2([-5, -0.9, 12, 8],
      seg([0, -0.6], [0, 7.6], 'accent', 2, true), txt([0.6, 7.5], 'axis', 14, 'accent'),
      seg([-4, hp], [11, hp], 'fixed', 2, true), txt([10, hp + (up ? 0.35 : -0.35)], 'p’s plane', 15, 'fixed'),
      dot([-2.5, hp], 'given', 7, 'p'),
      dot(q, 'accent', 8, 'q'),
      seg([0.55, hq], [0.55, hp], 'given', 2), seg([0.4, hq], [0.7, hq], 'given', 2), seg([0.4, hp], [0.7, hp], 'given', 2),
      txt([-1.3, (hq + hp) / 2], `Δh = ${n(h)}`, 17),
      ...lenBar([11 - dl, 7.1], dl, `δ = ${n(dl)}`, 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 7, step: 0.5, display: 'slider' }),
  truth: ({ t }) => t[2],
  reveal: ({ t: [, h, dp], up }) => { const hp = up ? 0.6 + h : 0.6; return [seg([1, hp], [1 + dp, hp], 'truth', 4), truthText([1 + dp / 2, hp + (up ? -0.45 : 0.45)], `δ′ = ${n(dp)}`, 18)]; },
  hints: ({ t: [dl, h], up }) => {
    const hq = up ? 0.6 : 0.6 + h, hp = up ? 0.6 + h : 0.6;
    return [
      [ring([1, hq], 0.4), box([11 - dl / 2, 7.5], 2.2, 0.6)],
      [nudge([1, hp + (up ? -0.25 : 0.25)], [3.5, hp + (up ? -0.25 : 0.25)], 'flat part')],
      [note([5, 5.2 - (up ? 0 : 0) ], `between ${n(dl - h)} and ${n(dl)}`, 15)],
      [seg([1, hq], [1, hp], 'hint', 3), note([2.6, (hq + hp) / 2], 'δ² = Δh² + δ′²', 15)],
    ];
  },
  misconceptions: [
    { test: (v, { t }) => v === t[0], hint: () => [note([5, 4.2], 'δ is slanted', 15)] },
    { test: (v, { t }) => v === t[0] - t[1], hint: () => [note([5, 4.2], 'square, then subtract', 15)] },
  ],
}));

P.push(defineProbe<Sp3 & { cards: number[]; ok: boolean[] }, number[]>({
  id: 'kinematics.subproblem-3/pick-stops', concept: 'kinematics.subproblem-3', pattern: 'pick-picture', prompt: 'Pick every pose with tip δ from q.', difficulty: 2,
  generate: (r) => {
    const s = genSp3(r), sols = s.sols.map(ang);
    const wrong = Array.from({ length: 12 }, (_, k) => k * 30 * DEG + 5 * DEG).filter((a) => Math.abs(d2(pol(s.rho, a), s.q) - s.delta) > 0.9 && sols.every((b) => angleDiff(a, b) > 35 * DEG));
    const nt = r.pick([1, 2, 2]);
    const all = [...sols.slice(0, nt).map((a) => ({ a, ok: true })), ...r.shuffle(wrong).slice(0, 4 - nt).map((a) => ({ a, ok: false }))];
    const sh = r.shuffle(all);
    return { ...s, cards: sh.map((c) => cl(c.a)), ok: sh.map((c) => c.ok) };
  },
  scene: (s) => scene2(SP3V, grid(), ...sp3Base(s), txt(ad(pol(s.rho, s.a0), pol(0.55, s.a0)), 'p', 18)),
  widget: (s) => ({ k: 'pick', options: s.cards.map((a) => scene2([-8.4, -4.6, 8.4, 4.6],
    circ([0, 0], s.rho, 'fixed', true), armEl([[0, 0], pol(s.rho, a)], 'given', 9), dot(s.q, 'accent', 7, 'q'),
    seg(pol(s.rho, a), s.q, 'accent', 2.5, true), ...lenBar([-8, 3.6], s.delta, 'δ', 'given', 14))) }),
  truth: (s) => s.ok.map((o, i) => (o ? i : -1)).filter((i) => i >= 0),
  reveal: (s) => [circ(s.q, s.delta, 'truth', true), ...s.cards.filter((_, i) => s.ok[i]).map((a) => armEl([[0, 0], pol(s.rho, a)], 'truth', 9))],
  hints: (s) => [
    [ring(s.q, 0.45), note(ad(s.q, [1.1, 0.5]), 'δ from q', 14)],
    [...turnArrow([0, 0], s.rho + 0.5, s.a0, s.a0 + 1.2, 'hint', 'turn p')],
    s.sols.map((p) => arcEl([0, 0], s.rho, ang(p) - 0.45, ang(p) + 0.45)),
    [circ(s.q, s.delta, 'hint', true)],
  ],
  misconceptions: [{ test: (p, s) => p.some((i) => !s.ok[i]), hint: () => [note([5.5, -3.8], 'compare with δ bar', 14)] }],
}));

// ═════════════ kinematics.ik-axis-point-trick ═════════════
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): View3 => ({ distance, target, yaw, pitch });
const t3 = (at: V3, text: string, role: R3 = 'given'): El3 => ({ k: 'text3', at, text, role });
const pt3 = (at: V3, role: R3 = 'given', size = 0.07, label?: string): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
const up3 = (p: V3, dz: number): V3 => [p[0], p[1], p[2] + dz];
/** Turn point p about the line through c along unit w by angle a. */
const turn3 = (c: V3, w: V3, a: number, p: V3): V3 => {
  const v = df3(p, c), k = w, cs = Math.cos(a), sn = Math.sin(a), kv = dot3(k, v), kx = cross(k, v);
  return ad3(c, [v[0] * cs + kx[0]! * sn + k[0] * kv * (1 - cs), v[1] * cs + kx[1]! * sn + k[1] * kv * (1 - cs), v[2] * cs + kx[2]! * sn + k[2] * kv * (1 - cs)]);
};
const circle3 = (c: V3, w: V3, p: V3, k = 28): V3[] => Array.from({ length: k + 1 }, (_, i) => turn3(c, w, (2 * PI * i) / k, p));
// a side-on elbow arm in 3D: base, shoulder, elbow E, wrist W, tool tip T (tool bent down)
const AE = { b: [0, 0, 0] as V3, s: [0, 0, 1.0] as V3, e: [0.9, 0, 1.9] as V3, w: [2.7, 0, 1.5] as V3, t: [3.1, 0, 0.8] as V3 };
const Y3: V3 = [0, 1, 0];
const FORE: V3 = v3(normalize(df3(AE.w, AE.e)));
const APV = cam(4.9, [1.5, 0.2, 1.2], -1.3, 0.62);
const LET = ['A', 'B', 'C', 'D'];
type ApKind = 'pinL' | 'pinC' | 'pinR' | 'fmid' | 'w' | 't';
const AP_PT: Record<ApKind, V3> = { pinL: ad3(AE.e, [0, -0.75, 0]), pinC: AE.e, pinR: ad3(AE.e, [0, 0.75, 0]), fmid: v3(scale(add(AE.e, AE.w), 0.5)), w: AE.w, t: AE.t };
const onAx3 = (k: ApKind) => k === 'pinL' || k === 'pinC' || k === 'pinR';
const elbowArm3 = (extra: El3[] = [], ghost = 0): El3[] => [
  { k: 'floor', size: 4, step: 0.5 },
  { k: 'arm3', joints: [AE.b, AE.s, AE.e, AE.w, AE.t], role: 'fixed', width: 0.045 },
  ...(ghost ? [{ k: 'path3', pts: Array.from({ length: 15 }, (_, i) => turn3(AE.e, Y3, ghost * i / 14, ad3(AE.e, [0.3, 0, 0.35]))), role: 'accent' } as El3,
    { k: 'arrow3', from: turn3(AE.e, Y3, ghost * 0.93, ad3(AE.e, [0.3, 0, 0.35])), to: turn3(AE.e, Y3, ghost, ad3(AE.e, [0.3, 0, 0.35])), role: 'accent' } as El3] : []),
  { k: 'segment3', a: ad3(AE.e, [0, -0.8, 0]), b: ad3(AE.e, [0, 0.8, 0]), role: 'accent', width: 6 },
  { k: 'axis3', point: AE.e, dir: Y3, length: 3, role: 'accent', dash: true },
  t3(ad3(AE.e, [0, 1.55, -0.35]), 'axis 3', 'accent'),
  ...extra,
];
P.push(defineProbe<{ kinds: ApKind[] }, number[]>({
  id: 'kinematics.ik-axis-point-trick/still-points', concept: 'kinematics.ik-axis-point-trick', pattern: 'pick-picture', prompt: 'Joint 3 turns. Pick every point that stays.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ kinds: r.shuffle(['pinL', 'pinC', 'pinR', 'fmid', 'w', 't'] as ApKind[]).slice(0, 4) }), ({ kinds }) => kinds.some(onAx3) && kinds.some((k) => !onAx3(k))),
  scene: ({ kinds }) => scene3(elbowArm3(kinds.flatMap((k, i) => [pt3(AP_PT[k], 'accent', 0.085), t3(ad3(AP_PT[k], k === 'pinL' ? [0, -0.25, 0.2] : k === 'pinR' ? [0, 0.25, 0.2] : [0, 0, 0.27]), LET[i]!)]), 4.2), APV),
  widget: () => ({ k: 'pick', options: LET.map((l) => textCard(l, 40)) }),
  truth: ({ kinds }) => kinds.map((k, i) => (onAx3(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [{ k: 'axis3', point: AE.e, dir: Y3, length: 2.6, role: 'truth' }, ...kinds.filter(onAx3).map((k) => pt3(AP_PT[k], 'truth', 0.11))],
  hints: () => [
    [ring3(AE.e, 0.3), note3(ad3(AE.e, [0, 0, 0.55]), 'joint 3 turns here')],
    [{ k: 'path3', pts: circle3(AE.e, Y3, AE.w), role: 'hint' }, note3(ad3(AE.w, [0.2, 0, 0.4]), 'this one swings')],
    [note3([3.3, 0, 2.9], 'axis points stay')],
    [{ k: 'axis3', point: AE.e, dir: Y3, length: 2.6, role: 'hint' }, { k: 'path3', pts: circle3(AE.e, Y3, AE.t), role: 'hint' }],
  ],
  misconceptions: [{ test: (p, { kinds }) => p.some((i) => !onAx3(kinds[i]!)), hint: () => [note3([3.3, 0, 2.6], 'off-axis points move')] }],
}));

type Ap2 = 'both' | 'ax3' | 'ax4' | 'none';
const AP2_PT: Record<Ap2, V3> = { both: AE.e, ax3: ad3(AE.e, [0, 0.75, 0]), ax4: ad3(AE.e, sc3(FORE, 0.95)), none: AE.t };
P.push(defineProbe<{ kinds: Ap2[] }, number>({
  id: 'kinematics.ik-axis-point-trick/drop-two', concept: 'kinematics.ik-axis-point-trick', pattern: 'pick-picture', prompt: 'Which point removes both θ3 and θ4?', difficulty: 3,
  generate: (r) => ({ kinds: r.shuffle(['both', 'ax3', 'ax4', 'none'] as Ap2[]) }),
  scene: ({ kinds }) => scene3([
    ...elbowArm3(),
    { k: 'axis3', point: AE.e, dir: FORE, length: 4.2, role: 'accent', dash: true },
    t3(ad3(AE.w, sc3(FORE, 0.9)), 'axis 4', 'accent'),
    ...kinds.flatMap((k, i) => [pt3(AP2_PT[k], 'accent', 0.085), t3(ad3(AP2_PT[k], k === 'ax3' ? [0, 0.3, 0.2] : k === 'both' ? [0, -0.2, 0.3] : k === 'ax4' ? [0, 0, 0.3] : [0.05, 0, -0.3]), LET[i]!)]),
  ], APV),
  widget: () => ({ k: 'choice', options: LET.map((l) => textCard(l, 40)) }),
  truth: ({ kinds }) => kinds.indexOf('both'),
  reveal: () => [pt3(AE.e, 'truth', 0.13, 'on both axes')],
  hints: () => [
    [note3([3.3, 0, 3.0], 'θ3: axis 3 · θ4: axis 4'), ring3(ad3(AE.e, [0, 1.0, 0]), 0.2), ring3(ad3(AE.w, sc3(FORE, 0.6)), 0.2)],
    [note3([3.3, 0, 2.7], 'on both axes')],
    [note3([3.3, 0, 2.4], 'where axes cross')],
    [{ k: 'path3', pts: circle3(AE.e, Y3, AP2_PT.ax4), role: 'hint' }, { k: 'path3', pts: circle3(AE.e, FORE, AP2_PT.ax3), role: 'hint' }],
  ],
  misconceptions: [
    { test: (p, { kinds }) => kinds[p] === 'ax3', hint: () => [{ k: 'path3', pts: circle3(AE.e, FORE, AP2_PT.ax3), role: 'hint' }, note3([3.3, 0, 2.1], 'θ4 still moves it')] },
    { test: (p, { kinds }) => kinds[p] === 'ax4', hint: () => [{ k: 'path3', pts: circle3(AE.e, Y3, AP2_PT.ax4), role: 'hint' }, note3([3.3, 0, 2.1], 'θ3 still moves it')] },
  ],
}));

/** Pad a view to the stage's ~2:1 shape around a set of points. */
const fitView = (pts: readonly V2[], m = 1, aspect = 1.9): View => {
  let x0 = Math.min(...pts.map((p) => p[0])) - m, x1 = Math.max(...pts.map((p) => p[0])) + m, y0 = Math.min(...pts.map((p) => p[1])) - m, y1 = Math.max(...pts.map((p) => p[1])) + m;
  const w = x1 - x0, h = y1 - y0;
  if (w / h < aspect) { const e = (h * aspect - w) / 2; x0 -= e; x1 += e; } else { const e = (w / aspect - h) / 2; y0 -= e; y1 += e; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
};
type ApC = 'last' | 'tip' | 'mid';
const SUB = '₀₁₂₃₄₅₆₇₈₉';
/** Where to print a label beside joint i of a polyline: away from both links. */
const jointLabel = (pts: readonly V2[], i: number, d = 0.55): V2 => {
  const p = pts[i]!, a = i > 0 ? df(pts[i - 1]!, p) : [0, -1] as V2, b = i < pts.length - 1 ? df(pts[i + 1]!, p) : sc(a, -1);
  let u = ad(sc(a, 1 / (len(a) || 1)), sc(b, 1 / (len(b) || 1)));
  if (len(u) < 0.2) u = [-b[1], b[0]];
  return ad(p, sc(u, -d / len(u)));
};
const sub_ = (k: number) => String(k).split('').map((c) => SUB[Number(c)]).join('');
P.push(defineProbe<{ nj: number; q: number[]; kind: ApC }, number>({
  id: 'kinematics.ik-axis-point-trick/count-left', concept: 'kinematics.ik-axis-point-trick', pattern: 'count', prompt: 'Use point p. How many unknown angles remain?', difficulty: 2,
  generate: (r) => {
    const nj = r.int(3, 6);
    const q = Array.from({ length: nj }, (_, i) => (i === 0 ? r.pick([50, 60, 70]) : r.sign() * r.pick([25, 35, 45])) * DEG).map(cl);
    return { nj, q, kind: r.pick(['last', 'last', 'tip', 'mid'] as ApC[]) };
  },
  scene: ({ nj, q, kind }) => {
    const L = Array.from({ length: nj }, () => 7 / nj), pts = chain([0, 0], L, q), pp = kind === 'last' ? pts[nj - 1]! : kind === 'tip' ? pts[nj]! : mid(pts[nj - 1]!, pts[nj]!);
    return scene2(fitView([...pts, [0, -0.5]], 1.0),
      armEl(pts, 'given', 12),
      ...pts.slice(0, nj).map((_, i) => txt(jointLabel(pts, i, 0.6), `θ${sub_(i + 1)}`, 17)),
      dot(pp, 'accent', 9), txt(ad(pp, [0.45, -0.45]), 'p', 20, 'accent'),
      txt(ad(pts[nj]!, [0, 1.0]), 'all hinges ⊥ page', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ nj, kind }) => (kind === 'last' ? nj - 1 : nj),
  reveal: ({ nj, q, kind }) => {
    const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q);
    return [...pts.slice(0, kind === 'last' ? nj - 1 : nj).map((p) => ring(p, 0.3)).map((e) => ({ ...e, role: 'truth' as const })),
      truthText(ad(pts[nj]!, [0, -1.0]), `${kind === 'last' ? nj - 1 : nj} unknowns`, 18)];
  },
  hints: ({ nj, q, kind }) => {
    const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q), pp = kind === 'last' ? pts[nj - 1]! : kind === 'tip' ? pts[nj]! : mid(pts[nj - 1]!, pts[nj]!);
    return [
      [ring(pp, 0.45)],
      [...turnArrow(pts[nj - 1]!, 0.75, 0.3, 2.2, 'hint', `θ${sub_(nj)}`), note(ad(pts[nj - 1]!, [0, -1.0]), 'does p move?', 14)],
      [note(ad(pts[nj]!, [0, -1.0]), `${nj - 1} or ${nj}`, 16)],
      [ring(pts[nj - 1]!, 0.32), note(ad(pts[nj - 1]!, [1.4, 0.8]), `axis ${nj} here`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, { nj, kind }) => kind === 'last' && v === nj, hint: ({ nj, q }) => { const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q); return [note(ad(pts[nj - 1]!, [0, 1.2]), 'p sits on axis', 14)]; } },
    { test: (v, { nj, kind }) => kind !== 'last' && v === nj - 1, hint: ({ nj, q }) => { const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q); return [note(ad(pts[nj]!, [0, 1.6]), 'p on no axis', 14)]; } },
  ],
}));

// ═════════════ kinematics.ik-distance-trick ═════════════
const DOFF: readonly V2[] = [[3, 4], [4, 3], [-3, 4], [4, -3], [-4, -3], [3, -4], [1.5, 2], [-2, 1.5]];
const DTV: View = [-10.5, -5.7, 10.5, 5.7];
P.push(defineProbe<{ q: V2; o: V2; phi: number }, number>({
  id: 'kinematics.ik-distance-trick/kept-distance', concept: 'kinematics.ik-distance-trick', pattern: 'set-value', prompt: 'How far is the moved point from q?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ q: [r.int(-3, 3), 0] as V2, o: r.pick(DOFF), phi: cl(r.sign() * r.pick([60, 80, 100, 120]) * DEG) }),
    ({ q, o, phi }) => inView(ad(q, o), DTV, 0.5) && inView(ad(q, rot(phi, o)), DTV, 0.5) && Math.abs(len(ad(q, rot(phi, o))) - len(o)) > 0.8),
  scene: ({ q, o, phi }) => {
    const p = ad(q, o), pm = ad(q, rot(phi, o));
    return scene2(DTV, grid(1, 2), dot(q, 'accent', 9, 'q'), dot(p, 'given', 7, 'p'), dot(pm, 'given', 9, 'g p'),
      ...turnArrow(q, len(o), ang(o), ang(o) + phi * 0.92, 'given'), seg(q, pm, 'accent', 2.5, true), txt(ad(mid(q, pm), [0.4, 0.4]), '?', 22, 'accent'),
      txt([7.5, 4.9], 'θ₁, θ₂ turn about q', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, display: 'slider' }),
  truth: ({ o }) => len(o),
  reveal: ({ q, o }) => [circ(q, len(o), 'truth', true), truthText(ad(q, [0, len(o) + 0.5]), `${n(len(o))}`, 20)],
  hints: ({ q, o }) => [
    [ring(q, 0.45)],
    [note([7.5, 4.2], 'turning keeps distance', 15)],
    [circ(q, len(o), 'hint', true)],
    [seg(q, [q[0] + o[0], q[1]], 'hint', 3), seg([q[0] + o[0], q[1]], ad(q, o), 'hint', 3), note([q[0] + o[0] / 2, q[1] - 0.45 * Math.sign(o[1])], n(Math.abs(o[0])), 15), note([q[0] + o[0] + 0.5 * Math.sign(o[0]), q[1] + o[1] / 2], n(Math.abs(o[1])), 15)],
  ],
  misconceptions: [{ test: (v, { q, o, phi }) => Math.abs(v - len(ad(q, rot(phi, o)))) < 0.3, hint: () => [note([7.5, 3.5], 'measure from q, not 0', 15)] }],
}));

type QK = 'S' | 'B'; type PK = 'W' | 'T';
// side view of an elbow arm: base, shoulder S on axis 1, elbow, wrist centre W, tool tip T
const EA = { b: [0, 0] as V2, s: [0, 2.2] as V2, e: [2.4, 3.6] as V2, w: [4.8, 2.6] as V2, t: [5.9, 1.6] as V2, bq: [0, 1.1] as V2 };
const elbowSide = (role: R2 = 'given'): El2[] => [
  seg([0, -0.3], [0, 4.8], 'accent', 2, true), txt([0.7, 4.7], 'axis 1', 14, 'accent'),
  armEl([EA.b, EA.s, EA.e, EA.w, EA.t], role, 14),
  txt(ad(EA.s, [-0.7, 0.2]), 'θ₂', 15), txt(ad(EA.e, [0, 0.55]), 'θ₃', 15), txt(ad(EA.w, [0.25, 0.75]), 'θ₄ θ₅ θ₆', 15),
  seg(ad(EA.w, [-0.55, 0]), ad(EA.w, [0.55, 0]), 'fixed', 1.5), seg(ad(EA.w, [0, -0.55]), ad(EA.w, [0, 0.55]), 'fixed', 1.5),
];
P.push(defineProbe<{ qk: QK; pk: PK }, number[]>({
  id: 'kinematics.ik-distance-trick/which-angles', concept: 'kinematics.ik-distance-trick', pattern: 'pick-picture', prompt: 'Pick angles that change ‖gp − q‖.', difficulty: 3,
  generate: (r) => ({ qk: r.pick(['S', 'S', 'B'] as QK[]), pk: r.pick(['W', 'W', 'T'] as PK[]) }),
  scene: ({ qk, pk }) => {
    const q = qk === 'S' ? EA.s : EA.bq, p = pk === 'W' ? EA.w : EA.t;
    return scene2([-4.5, -0.9, 9.5, 6.2], ...elbowSide(), dot(q, 'accent', 9), txt(ad(q, [-0.6, -0.4]), 'q', 20, 'accent'), dot(p, 'accent', 9), txt(ad(p, [0.6, -0.45]), 'p', 20, 'accent'),
      txt([-2.4, 5.3], 'distance q to p', 16));
  },
  widget: () => ({ k: 'pick', options: ['θ₁', 'θ₂', 'θ₃', 'θ₄–θ₆'].map((s) => textCard(s, 34)) }),
  truth: ({ qk, pk }) => [...(qk === 'B' ? [1] : []), 2, ...(pk === 'T' ? [3] : [])],
  reveal: ({ qk, pk }) => [truthText([-2.4, 4.4], [qk === 'B' ? 'θ₂' : '', 'θ₃', pk === 'T' ? 'θ₄–θ₆' : ''].filter(Boolean).join(', '), 20)],
  hints: ({ qk, pk }) => {
    const q = qk === 'S' ? EA.s : EA.bq, p = pk === 'W' ? EA.w : EA.t;
    return [
      [ring(q, 0.45), ring(p, 0.45)],
      [note([-2.4, 4.4], 'q-axes keep distance', 14)],
      [note([-2.4, 3.6], 'drop axes through q', 14), note([-2.4, 3.0], 'drop axes through p', 14)],
      [seg([-0.9, q[1]], [0.9, q[1]], 'hint', 3), ring(EA.s, 0.3), ring(EA.w, 0.3), note(ad(EA.w, [0.9, 0.9]), 'wrist axes meet', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p.includes(0), hint: () => [note([-2.4, 2.4], 'axis 1 passes q', 14)] },
    { test: (p, { pk }) => pk === 'W' && p.includes(3), hint: () => [note([-2.4, 2.4], 'wrist turns about p', 14)] },
  ],
}));

const DTA = { l1: 3, l2: 2.5 };
P.push(defineProbe<{ al: number; d: number; a0: number; sols: number[] }, number>({
  id: 'kinematics.ik-distance-trick/elbow-to-distance', concept: 'kinematics.ik-distance-trick', pattern: 'set-angle', prompt: 'Swing the forearm: wrist δ from shoulder.', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const al = r.pick([25, 35, 45, 55]) * DEG, d = r.pick([1.5, 2, 2.5, 3, 3.5, 4, 4.5]), e = pol(DTA.l1, al);
    const sols = circX(e, DTA.l2, [0, 0], d).map((w) => cl(ang(df(w, e))));
    return { al: cl(al), d, a0: cl(al + r.sign() * r.pick([30, 60]) * DEG), sols };
  }, ({ al, d, a0, sols }) => sols.length === 2 && angleDiff(sols[0]!, sols[1]!) > 40 * DEG && angleDiff(sols[0]! + PI / 3, sols[1]!) > 14 * DEG
    && Math.abs(len(ad(pol(DTA.l1, al), pol(DTA.l2, a0))) - d) > 0.7),
  scene: ({ al, d, a0 }) => {
    const e = pol(DTA.l1, al), w = ad(e, pol(DTA.l2, a0));
    return scene2([-7.5, -3.6, 8.5, 5.6], grid(), armEl([[0, 0], e, w], 'given', 13), txt([-0.7, 0.3], 'S', 18), seg([0, 0], w, 'fixed', 2, true),
      ...lenBar([-7, 4.8], d, `δ = ${n(d)}`, 'given', 18), txt(ad(e, [0.1, 0.6]), 'elbow', 14));
  },
  widget: ({ al, a0 }) => ({ k: 'angle', center: c2(pol(DTA.l1, al)), radius: DTA.l2, start: a0 }),
  truth: ({ sols }) => sols[0]!,
  judge: (p, { sols }) => angOk(p, sols),
  reveal: ({ al, sols, d }) => { const e = pol(DTA.l1, al); return [circ([0, 0], d, 'truth', true), ...sols.map((s) => armEl([e, ad(e, pol(DTA.l2, s))], 'truth', 9))]; },
  hints: ({ al, d, sols }) => {
    const e = pol(DTA.l1, al);
    return [
      [ring([0, 0], 0.45), note([0, -0.8], 'measure from S', 14)],
      [circ(e, DTA.l2, 'hint', true), note(ad(e, [0, DTA.l2 + 0.4]), 'wrist stays here', 14)],
      sols.map((s) => arcEl(e, DTA.l2, s - 0.4, s + 0.4)),
      [circ([0, 0], d, 'hint', true)],
    ];
  },
  misconceptions: [{ test: (p, { al, d }) => Math.abs(len(ad(pol(DTA.l1, al), pol(DTA.l2, p))) - d) > 0.5, hint: () => [note([4, -2.8], 'compare with δ bar', 14)] }],
}));

// @@END
