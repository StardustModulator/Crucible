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
const legEl = (a: V2, b: V2, role: R2 = 'given', wide = 9, thin = 4, split = 0.5): El2[] => {
  const m = lerp2(a, b, split), L = d2(a, b) || 1, u = sc(df(b, a), 1 / L), v: V2 = [-u[1], u[0]], hl = 0.012 * wide + 0.08, hw = 0.016 * wide + 0.05;
  // the sliding (P) joint: a collar where the rod leaves the sleeve
  const collar = [ad(ad(m, sc(u, -hl)), sc(v, -hw)), ad(ad(m, sc(u, hl)), sc(v, -hw)), ad(ad(m, sc(u, hl)), sc(v, hw)), ad(ad(m, sc(u, -hl)), sc(v, hw))];
  return [seg(a, m, role, wide), seg(m, b, role, thin), poly(collar, role, true, true, 1.5)];
};
const sliderBlock = (at: V2, role: R2 = 'given', w = 0.42, h = 0.26): El2 => poly([[at[0] - w, at[1] - h], [at[0] + w, at[1] - h], [at[0] + w, at[1] + h], [at[0] - w, at[1] + h]], role, true, true, 2.5);

type MechKind = 'open2' | 'open3' | 'fourbar' | 'fivebar' | 'triangle' | 'slidercrank' | 'six' | 'rpr3' | 'rpr2' | 'rr2' | 'rr3' | 'pin3';
/** N: moving links (the ground is not counted), g: joints (a pin shared by k bodies counts k − 1), sumf: Σfᵢ;
 *  shared: pins where three bodies meet (each such pin is 2 joints). */
interface MechInfo { N: number; g: number; sumf: number; closed: boolean; legs: number; shared?: number[] }
const MECH: Record<MechKind, MechInfo> = {
  open2: { N: 2, g: 2, sumf: 2, closed: false, legs: 1 },
  open3: { N: 3, g: 3, sumf: 3, closed: false, legs: 1 },
  fourbar: { N: 3, g: 4, sumf: 4, closed: true, legs: 2 },
  fivebar: { N: 4, g: 5, sumf: 5, closed: true, legs: 2 },
  triangle: { N: 2, g: 3, sumf: 3, closed: true, legs: 2 },
  slidercrank: { N: 3, g: 4, sumf: 4, closed: true, legs: 2 },
  six: { N: 5, g: 7, sumf: 7, closed: true, legs: 3 },
  rpr3: { N: 7, g: 9, sumf: 9, closed: true, legs: 3 },
  rpr2: { N: 5, g: 6, sumf: 6, closed: true, legs: 2 },
  rr2: { N: 3, g: 4, sumf: 4, closed: true, legs: 2 },
  rr3: { N: 4, g: 6, sumf: 6, closed: true, legs: 3 },
  pin3: { N: 5, g: 7, sumf: 7, closed: true, legs: 3, shared: [1] },
};
/** Gruebler with N moving links: F = 3(N − g) + Σf in the plane, 6(N − g) + Σf in space. */
const planarF = (m: MechInfo) => 3 * (m.N - m.g) + m.sumf;
const spatialF = (m: MechInfo) => 6 * (m.N - m.g) + m.sumf;
/** The planar count a learner gets by counting each drawn pin once (a shared pin as 1 joint). */
const pinOnceF = (m: MechInfo) => { const s = m.shared?.length ?? 0; return 3 * (m.N - (m.g - s)) + m.sumf - s; };
/** Two rings: a pin shared by three bodies. */
const sharedPin = (at: V2, role: R2 = 'given', r = 0.2): El2[] => [circ(at, r, role), circ(at, r + 0.12, role)];
/** Joint positions of each mechanism (in a box about [−0.5, 3.5] × [−0.5, 3]). */
const MP = {
  open2: [[0, 0], [1.1, 1.6], [2.8, 1.2]] as V2[],
  open3: [[0, 0], [0.8, 1.5], [2.2, 1.9], [3.1, 0.8]] as V2[],
  fourbar: [[0, 0], [0.5, 1.5], [2.4, 1.9], [2.8, 0]] as V2[],
  fivebar: [[0, 0], [-0.3, 1.4], [1.3, 2.4], [2.9, 1.4], [2.6, 0]] as V2[],
  triangle: [[0, 0], [1.4, 2.1], [2.8, 0]] as V2[],
  slidercrank: [[0, 0.5], [0.7, 1.6], [2.9, 0.5]] as V2[],
  six: [[0, 0], [0.3, 1.3], [1.9, 1.6], [2.6, 0], [1.0, 2.5], [2.5, 2.9], [3.4, 1.7]] as V2[],
  rpr3: [[-0.2, 0], [3.2, 0], [1.5, -0.2], [0.7, 2.5], [2.3, 2.5], [1.5, 1.7]] as V2[],
  rpr2: [[-0.2, 0], [3.2, 0], [0.7, 2.2], [2.3, 2.2]] as V2[],
  rr2: [[-0.2, 0], [3.2, 0], [0.7, 2.2], [2.3, 2.2]] as V2[],
  rr3: [[-0.2, 0], [3.2, 0], [1.5, -0.2], [0.7, 2.5], [2.3, 2.5], [1.5, 1.7]] as V2[],
  // A, P (three bars meet), Q, C, R, D: bars A–P, P–Q, Q–C, P–R, R–D; A, C, D on the ground
  pin3: [[0, 0], [0.7, 1.8], [2.4, 2.5], [3.2, 0], [2.0, 1.0], [1.7, 0]] as V2[],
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
    case 'rr3': out.push(...[0, 1, 2].flatMap((i) => groundPivot(p[i]!, s)), poly([p[3]!, p[4]!, p[5]!], role, true, true, 2.5),
      ...[0, 1, 2].map((i) => barEl(p[i]!, p[i + 3]!, role, w))); [0, 1, 2, 3, 4, 5].forEach(hinge); break;
    case 'pin3': out.push(...[0, 3, 5].flatMap((i) => groundPivot(p[i]!, s)), barEl(p[0]!, p[1]!, role, w), barEl(p[1]!, p[2]!, role, w), barEl(p[2]!, p[3]!, role, w),
      barEl(p[1]!, p[4]!, role, w), barEl(p[4]!, p[5]!, role, w), ...sharedPin(p[1]!, role, 0.17 * s)); [0, 2, 3, 4, 5].forEach(hinge); break;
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
    [ring3(AE.e, 0.3), note3([3.3, 0, 3.2], 'joint 3: ringed')],
    [{ k: 'path3', pts: circle3(AE.e, Y3, AE.w), role: 'hint' }, note3(ad3(AE.w, [0.2, 0, 0.4]), 'this one swings')],
    [note3([3.3, 0, 2.9], 'axis points stay')],
    [{ k: 'axis3', point: AE.e, dir: Y3, length: 2.6, role: 'hint' }, { k: 'path3', pts: circle3(AE.e, Y3, AE.t), role: 'hint' }],
  ],
  misconceptions: [{ test: (p, { kinds }) => p.some((i) => !onAx3(kinds[i]!)), hint: () => [note3([3.3, 0, 2.6], 'off-axis points move')] }],
}));

type Ap2 = 'both' | 'ax3' | 'ax4' | 'none';
const AP2_PT: Record<Ap2, V3> = { both: AE.e, ax3: ad3(AE.e, [0, -1.1, 0]), ax4: ad3(AE.e, sc3(FORE, 0.95)), none: AE.t };
/** Where each letter sits: clear of the other points and of the axis labels. */
const AP2_LAB: Record<Ap2, V3> = { both: [-0.05, 0, 0.32], ax3: [0, -0.15, -0.32], ax4: [0.1, 0, 0.3], none: [0.05, 0, -0.3] };
P.push(defineProbe<{ kinds: Ap2[] }, number>({
  id: 'kinematics.ik-axis-point-trick/drop-two', concept: 'kinematics.ik-axis-point-trick', pattern: 'pick-picture', prompt: 'Which point removes both θ3 and θ4?', difficulty: 3,
  generate: (r) => ({ kinds: r.shuffle(['both', 'ax3', 'ax4', 'none'] as Ap2[]) }),
  scene: ({ kinds }) => scene3([
    ...elbowArm3(),
    { k: 'axis3', point: AE.e, dir: FORE, length: 4.2, role: 'accent', dash: true },
    t3(ad3(AE.w, sc3(FORE, 0.9)), 'axis 4', 'accent'),
    ...kinds.flatMap((k, i) => [pt3(AP2_PT[k], 'accent', 0.085), t3(ad3(AP2_PT[k], AP2_LAB[k]), LET[i]!)]),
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
/** The four corners of the count-left view, farthest from the arm first (for notes that must not cover it). */
const clCorners = (nj: number, q: readonly number[]): V2[] => {
  const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q), v = fitView([...pts, [0, -0.5]], 1.0);
  const far = (c: V2) => Math.min(...pts.flatMap((p, i) => (i ? [d2(p, c), d2(mid(p, pts[i - 1]!), c)] : [d2(p, c)])));
  return ([[0.17, 0.07], [0.83, 0.07], [0.17, 0.93], [0.83, 0.93]] as V2[]).map(([fx, fy]) => at(v, fx, fy)).sort((a, b) => far(b) - far(a));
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
    const v = fitView([...pts, [0, -0.5]], 1.0), corner = clCorners(nj, q)[0]!;
    return scene2(v,
      armEl(pts, 'given', 12),
      ...pts.slice(0, nj).map((_, i) => txt(jointLabel(pts, i, 0.6), `θ${sub_(i + 1)}`, 17)),
      dot(pp, 'accent', 9), txt(ad(pp, [0.45, -0.45]), 'p', 20, 'accent'),
      txt(corner, 'all hinges ⊥ page', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ nj, kind }) => (kind === 'last' ? nj - 1 : nj),
  reveal: ({ nj, q, kind }) => {
    const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q);
    return [...pts.slice(0, kind === 'last' ? nj - 1 : nj).map((p) => ring(p, 0.3)).map((e) => ({ ...e, role: 'truth' as const })),
      truthText(clCorners(nj, q)[1]!, `${kind === 'last' ? nj - 1 : nj} unknowns`, 18)];
  },
  hints: ({ nj, q, kind }) => {
    const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q), pp = kind === 'last' ? pts[nj - 1]! : kind === 'tip' ? pts[nj]! : mid(pts[nj - 1]!, pts[nj]!);
    return [
      [ring(pp, 0.45)],
      [...turnArrow(pts[nj - 1]!, 0.75, 0.3, 2.2, 'hint', `θ${sub_(nj)}`), note(ad(pts[nj - 1]!, [0, -1.0]), 'does p move?', 14)],
      [note(clCorners(nj, q)[2]!, `${nj - 1} or ${nj}`, 16)],
      [ring(pts[nj - 1]!, 0.32), note(ad(pts[nj - 1]!, [1.4, 0.8]), `axis ${nj} here`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, { nj, kind }) => kind === 'last' && v === nj, hint: ({ nj, q }) => { const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q); return [note(ad(pts[nj - 1]!, [0, 1.2]), 'p sits on axis', 14)]; } },
    { test: (v, { nj, kind }) => kind !== 'last' && v === nj - 1, hint: ({ nj, q }) => { const pts = chain([0, 0], Array.from({ length: nj }, () => 7 / nj), q); return [note(ad(pts[nj]!, [0, 1.6]), 'p on no axis', 14)]; } },
  ],
}));

// ═════════════ kinematics.ik-distance-trick ═════════════
const DOFF: readonly V2[] = [[0, 3], [-2, 0], [0, -4], [3, 4], [1.5, 2], [0, 3.5], [-4.5, 0], [6, 0], [2, -1.5], [-3, -4], [0, 2.5], [5, 0], [-1.5, 2]];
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
    o[0] && o[1]
      ? [seg(q, [q[0] + o[0], q[1]], 'hint', 3), seg([q[0] + o[0], q[1]], ad(q, o), 'hint', 3), note([q[0] + o[0] / 2, q[1] - 0.45 * Math.sign(o[1])], n(Math.abs(o[0])), 15), note([q[0] + o[0] + 0.5 * Math.sign(o[0]), q[1] + o[1] / 2], n(Math.abs(o[1])), 15)]
      : [seg(q, ad(q, o), 'hint', 3), note([-7.5, 4.9], 'count grid squares', 15)],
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
      [circ(EA.s, 0.3, 'hint'), dot(EA.s, 'hint', 4), note(ad(EA.s, [1.2, -0.6]), 'axis 2 ⊙', 13), ring(EA.w, 0.3), note([7.3, 2.6], 'wrist axes meet', 13)],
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
  scene: ({ al, d }) => {
    const e = pol(DTA.l1, al);
    return scene2([-7.5, -3.6, 8.5, 5.6], grid(), armEl([[0, 0], e], 'given', 13), txt([-0.7, 0.3], 'S', 18),
      ...lenBar([-7, 4.8], d, `δ = ${n(d)}`, 'given', 18), txt(ad(e, [0.75, -0.25]), 'elbow', 14));
  },
  widget: ({ al, a0 }) => ({ k: 'angle', center: c2(pol(DTA.l1, al)), radius: DTA.l2, start: a0 }),
  // the forearm follows the dial; the dashed line shows how far the wrist now is from S
  live: ({ al }, p) => {
    const e = pol(DTA.l1, al), w = ad(e, pol(DTA.l2, p));
    const m = mid([0, 0], w), nv = sc(rot(PI / 2, w), 0.7 / (len(w) || 1)), off = dot3([...nv, 0], [...df(e, m), 0]) > 0 ? sc(nv, -1) : nv;
    return [{ k: 'arm', pts: [e, w], role: 'given', width: 11, base: false } as El2, seg([0, 0], w, 'fixed', 2, true), txt(ad(m, off), n(len(w), 1), 15, 'fixed')];
  },
  truth: ({ sols }) => sols[0]!,
  judge: (p, { sols }) => angOk(p, sols, 6 * DEG),
  reveal: ({ al, sols, d }) => {
    const e = pol(DTA.l1, al);
    return [circ([0, 0], d, 'truth', true), seg(e, ad(e, pol(1.4, al)), 'truth', 1.5, true),
      ...sols.flatMap((s, j) => { const bend = wrapDeg((s - al) / DEG); return [armEl([e, ad(e, pol(DTA.l2, s))], 'truth', 9),
        arcEl(e, 0.9 + 0.35 * j, al, al + bend * DEG, 'truth'), txt(ad(e, pol(1.55 + 0.4 * j, al + (bend * DEG) / 2)), dg(bend), 14, 'truth')]; })];
  },
  hints: ({ al, d, sols }) => {
    const e = pol(DTA.l1, al);
    return [
      [ring([0, 0], 0.45), note([0, -0.8], 'measure from S', 14)],
      [circ(e, DTA.l2, 'hint', true), note(ad(e, [0, DTA.l2 + 0.4]), 'wrist stays here', 14)],
      [circ([0, 0], d, 'hint', true), note([-4.6, 3.6], 'δ from S', 14)],
      [...sols.map((s) => mark(ad(e, pol(DTA.l2, s)))), note([-4.6, 3.0], 'circles cross', 14)],
    ];
  },
  misconceptions: [{ test: (p, { al, d }) => Math.abs(len(ad(pol(DTA.l1, al), pol(DTA.l2, p))) - d) > 0.5, hint: () => [note([4, -2.8], 'compare with δ bar', 14)] }],
}));

// ═════════════ kinematics.ik-by-subproblems ═════════════
// Two arms, each with its own picture and its own order of steps.
type IksArm = 'elbow' | 'scara';
const IKS_TILES: Record<IksArm, string[]> = {
  elbow: ['move g₀ over', '‖W − S‖ → θ₃', 'W → θ₁ θ₂', 'tool point → θ₄θ₅', 'any point → θ₆'],
  scara: ['move g₀ over', 'height → θ₄', '‖p − q‖ → θ₂', 'point → θ₁', 'any point → θ₃'],
};
const IKS_REVEAL: Record<IksArm, string> = { elbow: 'θ₃ · θ₁θ₂ · θ₄θ₅ · θ₆', scara: 'θ₄ · θ₂ · θ₁ · θ₃' };
const IKSV: View = [-5, -0.9, 10, 6.6];
// side view of a SCARA: three vertical hinge axes, then a vertical slide at the tool
const SC = { x: [1, 4.4, 7.6] as number[], top: 3.6, tip: [7.6, 1.6] as V2 };
const scaraSide = (): El2[] => [
  poly([[0.6, 0], [1.4, 0], [1.4, SC.top], [0.6, SC.top]], 'fixed', true, true, 2),
  armEl([[SC.x[0]!, SC.top], [SC.x[1]!, SC.top], [SC.x[2]!, SC.top]], 'given', 12),
  seg([SC.x[2]!, SC.top + 0.6], SC.tip, 'given', 7),
  ...SC.x.flatMap((x, i) => [seg([x, SC.top - 1.0], [x, SC.top + 1.3], 'accent', 2, true), txt([x + 0.45, SC.top + 1.0], `θ${'₁₂₃'[i]}`, 15)]),
  arrow([SC.x[2]! + 0.6, 2.9], [SC.x[2]! + 0.6, 1.9], 'accent'), txt([SC.x[2]! + 1.25, 2.4], 'θ₄', 15, 'accent'),
];
P.push(defineProbe<{ arm: IksArm; shown: number[] }, number[]>({
  id: 'kinematics.ik-by-subproblems/order-steps', concept: 'kinematics.ik-by-subproblems', pattern: 'order-steps', prompt: 'Order the steps of the inverse.', difficulty: 3,
  generate: (r) => { const shown = scramble(r, 5); return { arm: r.pick(['elbow', 'scara'] as IksArm[]), shown }; },
  scene: ({ arm }) => (arm === 'elbow'
    ? scene2(IKSV, ...elbowSide(), txt([-2.4, 5.6], 'e₁ ⋯ e₆ g₀ = g_d', 22), txt([-2.4, 4.7], '6 unknown angles', 15, 'fixed'),
      dot(EA.s, 'accent', 7), txt(ad(EA.s, [-0.6, -0.45]), 'S', 15, 'accent'), dot(EA.w, 'accent', 7), txt(ad(EA.w, [-0.3, -0.6]), 'W', 15, 'accent'),
      dot(EA.t, 'accent', 8), txt(ad(EA.t, [0.6, -0.4]), 'g_d', 16, 'accent'))
    : scene2(IKSV, ...scaraSide(), txt([-2.6, 5.6], 'e₁ ⋯ e₄ g₀ = g_d', 22), txt([-2.6, 4.7], '4 unknowns', 15, 'fixed'),
      dot(SC.tip, 'accent', 8), txt(ad(SC.tip, [0.7, -0.3]), 'g_d', 16, 'accent'))),
  widget: ({ arm, shown }) => ({ k: 'order', tiles: shown.map((k) => IKS_TILES[arm][k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3, 4].map((k) => shown.indexOf(k)),
  reveal: ({ arm }) => [truthText([6.5, 6.1], `tidy · ${IKS_REVEAL[arm]}`, 16)],
  hints: ({ arm }) => (arm === 'elbow' ? [
    [box([-2.4, 5.6], 4.6, 0.9)],
    [note([-2.4, 3.9], 'tidy equation first', 14)],
    [note([-2.4, 3.3], 'one unknown each', 14), seg(EA.s, EA.w, 'hint', 2.5, true), note(ad(mid(EA.s, EA.w), [0.3, -0.55]), 'only θ₃', 14)],
    [ring(EA.w, 0.5), note([-2.4, 2.7], 'wrist last', 14)],
  ] : [
    [box([-2.6, 5.6], 4.6, 0.9)],
    [note([-2.6, 3.9], 'tidy equation first', 14)],
    [note([-2.6, 3.3], 'one unknown each', 14), ring(SC.tip, 0.45), note(ad(SC.tip, [-1.4, -0.6]), 'height: only θ₄', 14)],
    [seg([SC.x[0]!, SC.top - 0.6], [SC.x[2]!, SC.top - 0.6], 'hint', 2.5, true), note([SC.x[1]!, SC.top - 1.1], 'reach: only θ₂', 14)],
  ]),
  misconceptions: [
    { test: (p, { shown }) => shown[p[0]!] !== 0, hint: () => [note([6.5, 5.4], 'first: move g₀ over', 15)] },
    { test: (p, { arm, shown }) => arm === 'elbow' && p.findIndex((t) => shown[t] === 3) < p.findIndex((t) => shown[t] === 1), hint: () => [note([6.5, 5.4], 'wrist after position', 15)] },
    { test: (p, { arm, shown }) => arm === 'scara' && p.findIndex((t) => shown[t] === 3) < p.findIndex((t) => shown[t] === 2), hint: () => [note([6.5, 5.4], 'distance first: θ₂', 15)] },
  ],
}));

type SpK = 1 | 2 | 3 | 5;
const spIcon = (k: SpK): Scene2 => {
  const els: El2[] = [];
  if (k === 5) {
    els.push(seg([-2.6, -1.2], [2.0, 1.3], 'accent', 2, true), dot([-1.5, -0.6], 'given', 6, 'p'), arrow([-1.2, -0.44], [0.2, 0.32], 'given', undefined, 2.5),
      dot([1.6, -0.9], 'accent', 6, 'q'), ...lenBar([-3.1, 1.2], 1.4, 'δ', 'given', 13));
  } else if (k === 2) {
    els.push(seg([0, -1.5], [0, 1.5], 'accent', 2, true), seg([-1.6, -0.9], [1.6, 0.9], 'accent', 2, true), dot([1.3, -0.5], 'given', 6, 'p'), dot([-0.6, 1.2], 'accent', 6, 'q'),
      arcEl([0, 0], 1.39, -0.37, 0.6, 'given'), arcEl([0, 0], 1.34, 0.6, 2.03, 'given'));
  } else {
    els.push(circ([0, 0], 1.15, 'fixed', true), dot([0, 0], 'accent', 5), dot(pol(1.15, -0.5), 'given', 6, 'p'));
    if (k === 1) els.push(dot(pol(1.15, 1.5), 'accent', 6, 'q'), ...turnArrow([0, 0], 1.15, -0.4, 1.35, 'given'));
    else els.push(dot([2.3, 0.7], 'accent', 6, 'q'), ...lenBar([-3.1, 1.0], 1.4, 'δ', 'given', 13));
  }
  return scene2([-3.6, -1.9, 3.6, 1.9], ...els, txt([2.7, -1.4], `SP${k}`, 18, 'fixed'));
};
P.push(defineProbe<{ k: SpK; order: SpK[] }, number>({
  id: 'kinematics.ik-by-subproblems/name-step', concept: 'kinematics.ik-by-subproblems', pattern: 'pick-picture', prompt: 'Which subproblem solves this step?', difficulty: 2,
  generate: (r) => ({ k: r.pick([1, 2, 3, 5] as SpK[]), order: r.shuffle([1, 2, 3, 5] as SpK[]) }),
  scene: ({ k }) => {
    if (k === 5) {
      // a radial slide: the arm's angles are known, only the slide length is left
      const S: V2 = [0.5, 1.5], u = pol(1, 18 * DEG), W = ad(S, sc(u, 4.2)), q: V2 = [6.6, 0.6];
      return scene2(IKSV, seg([0.5, -0.3], S, 'given', 10), ...groundPivot([0.5, -0.3]), seg(ad(S, sc(u, -0.6)), ad(S, sc(u, 7.6)), 'accent', 2, true), txt(ad(ad(S, sc(u, 7.0)), [0.3, -0.5]), 'slide axis', 14, 'accent'),
        ...legEl(S, W, 'given', 11, 5), dot(W, 'given', 7, 'W'), dot(q, 'accent', 9), txt(ad(q, [0.45, -0.35]), 'q', 17, 'accent'), ...lenBar([2.4, -0.4], 2.5, 'δ', 'accent', 15),
        txt([-2.4, 5.6], 'find slide d', 26), txt([-2.4, 4.6], 'angles known', 15, 'fixed'));
    }
    if (k === 1) {
      const c: V2 = [3, 2.6], R = 1.9, a = 0.4 + 0, b = 2.2;
      return scene2(IKSV, circ(c, R, 'fixed', true), dot(c, 'accent', 6), txt(ad(c, [0.9, -0.3]), 'axis 4', 14, 'accent'),
        armEl([c, ad(c, pol(R, a))], 'given', 10), dot(ad(c, pol(R, a)), 'given', 7, 'p'), dot(ad(c, pol(R, b)), 'accent', 8, 'q'),
        txt([-2.4, 5.6], 'find θ₄', 26), txt([-2.4, 4.6], 'down axis 4', 15, 'fixed'));
    }
    if (k === 2) {
      const q: V2 = [3.4, 4.9];
      return scene2(IKSV, ...elbowSide(), circ(EA.s, 0.3, 'accent'), txt(ad(EA.s, [-0.9, -0.5]), 'axis 2', 13, 'accent'),
        dot(EA.w, 'given', 8, 'W'), dot(q, 'accent', 9), txt(ad(q, [0.5, 0.3]), 'target', 15, 'accent'), seg(EA.w, q, 'accent', 2, true),
        txt([-2.4, 5.6], 'find θ₁, θ₂', 26), txt([-2.4, 4.6], 'θ₃ already known', 15, 'fixed'));
    }
    return scene2(IKSV, ...elbowSide(), seg(EA.s, EA.w, 'accent', 3, true), txt(ad(mid(EA.s, EA.w), [0.2, -0.5]), '‖W − S‖ known', 15, 'accent'),
      ring(EA.e, 0.35), txt([-2.4, 5.6], 'find θ₃', 26));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(spIcon) }),
  truth: ({ k, order }) => order.indexOf(k),
  reveal: ({ k }) => [truthText([6.8, 5.9], `Subproblem ${k}`, 22)],
  hints: ({ k }) => [
    [box([-2.4, 5.6], 3.6, 0.9)],
    [note([6.8, 5.9], k === 2 ? 'two angles together' : k === 5 ? 'one slide' : 'one angle', 16)],
    [note([6.8, 5.2], k === 3 || k === 5 ? 'a distance is given' : k === 2 ? 'two crossing axes' : 'p onto q', 16)],
    [note([6.8, 4.5], k === 3 ? 'turn to a distance' : k === 5 ? 'slide to a distance' : k === 2 ? 'turn, turn: p → q' : 'same circle', 16)],
  ],
  misconceptions: [
    { test: (p, { k, order }) => k === 5 && order[p] === 3, hint: () => [note([6.8, 3.8], 'it slides, not turns', 15)] },
    { test: (p, { k, order }) => k === 3 && order[p] === 5, hint: () => [note([6.8, 3.8], 'it turns, not slides', 15)] },
    { test: (p, { k, order }) => k === 3 && order[p] === 1, hint: () => [note([6.8, 3.8], 'no target q', 15)] },
    { test: (p, { k, order }) => k === 1 && order[p] === 3, hint: () => [note([6.8, 3.8], 'no distance given', 15)] },
  ],
}));

const forkEl = (at: V2, b: number): El2[] => (b === 1
  ? [arrow(at, ad(at, [1.2, 0]), 'given', undefined, 2.5), txt(ad(at, [0.6, -0.5]), '1 way', 13)]
  : [arrow(at, ad(at, [1.1, 0.6]), 'given', undefined, 2.5), arrow(at, ad(at, [1.1, -0.6]), 'given', undefined, 2.5), txt(ad(at, [0.6, -1.0]), '2 ways', 13)]);
P.push(defineProbe<{ b: number[] }, number>({
  id: 'kinematics.ik-by-subproblems/count-branches', concept: 'kinematics.ik-by-subproblems', pattern: 'count', prompt: 'How many full solutions in all?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ b: Array.from({ length: r.int(2, 4) }, () => r.pick([1, 2, 2])) }), ({ b }) => b.reduce((x, y) => x * y, 1) >= 2),
  scene: ({ b }) => scene2([-0.8, -2.4, 3.2 * b.length + 0.6, 2.6],
    ...b.flatMap((k, i): El2[] => [
      poly([[3.2 * i, -0.55], [3.2 * i + 1.6, -0.55], [3.2 * i + 1.6, 0.55], [3.2 * i, 0.55]], 'given', true, true, 2),
      txt([3.2 * i + 0.8, 0], `step ${i + 1}`, 15), ...forkEl([3.2 * i + 1.7, 0], k)]),
    txt([1.6 * b.length, 2.0], 'each branch continues', 16, 'fixed')),
  widget: () => ({ k: 'count', max: 16, start: 0 }),
  truth: ({ b }) => b.reduce((x, y) => x * y, 1),
  reveal: ({ b }) => [truthText([1.6 * b.length, -1.9], `${b.join(' × ')} = ${b.reduce((x, y) => x * y, 1)}`, 22)],
  hints: ({ b }) => [
    [ring([0.8, 0], 0.9)],
    [note([1.6 * b.length, 1.4], 'each way splits', 15)],
    [note([1.6 * b.length, -1.9], 'multiply, don’t add', 16)],
    [...(b[0] === 2 ? [arrow([1.7, 0.6], [2.8, 1.1], 'hint'), arrow([1.7, -0.6], [2.8, -1.1], 'hint')] : [arrow([1.7, 0], [2.8, 0.5], 'hint')]), note([3.6, 1.6], `after 2: ${b[0]! * b[1]!}`, 15)],
  ],
  misconceptions: [{ test: (v, { b }) => v === b.reduce((x, y) => x + y, 0) && v !== b.reduce((x, y) => x * y, 1), hint: ({ b }) => [note([1.6 * b.length, -1.3], 'branches multiply', 15)] }],
}));

// ═════════════ kinematics.wrist-decoupling ═════════════
const WDV: View = [-7, -3.6, 8, 4.4];
const gripper = (T: V2, phi: number, role: R2 = 'given'): El2[] => {
  const u = pol(1, phi), v = pol(1, phi + PI / 2), base = ad(T, sc(u, -0.6));
  return [seg(ad(base, sc(v, -0.45)), ad(base, sc(v, 0.45)), role, 4), seg(ad(base, sc(v, 0.45)), ad(T, sc(v, 0.45)), role, 4), seg(ad(base, sc(v, -0.45)), ad(T, sc(v, -0.45)), role, 4)];
};
P.push(defineProbe<{ T: V2; phi: number; d: number }, V2>({
  id: 'kinematics.wrist-decoupling/wrist-centre', concept: 'kinematics.wrist-decoupling', pattern: 'place-point', prompt: 'Where must the wrist centre go?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ T: [r.int(1, 5), r.int(-1, 3)] as V2, phi: r.pick([0, 45, 90, 135, 180, -45, -90, -135]) * DEG, d: r.pick([1.5, 2, 2.5]) }),
    ({ T, phi, d }) => inView(ad(T, pol(-d, phi)), WDV, 0.6) && inView(ad(T, pol(d, phi)), WDV, 0.2) && d2(ad(T, pol(-d, phi)), [0, 0]) > 1.2),
  scene: ({ T, phi, d }) => scene2(WDV, grid(1, 1),
    ...gripper(T, phi), { k: 'frame', pose: { t: phi, x: T[0], y: T[1] }, role: 'given', len: 1.1 }, txt(ad(T, pol(0.7, phi + 2.4)), 'tool', 14),
    ...lenBar([-6.5, 3.6], d, `wrist → tool ${n(d)}`, 'given', 15)),
  widget: ({ T }) => ({ k: 'point', start: [T[0], T[1] - 1.5 < -3 ? T[1] + 1.5 : T[1] - 1.5] as V2, snap: 0.05 }),
  truth: ({ T, phi, d }) => c2(ad(T, pol(-d, phi))),
  tolerance: 0.25,
  reveal: ({ T, phi, d }) => [seg(T, ad(T, pol(-d, phi)), 'truth', 3), truthPoint(c2(ad(T, pol(-d, phi))), 'wrist')],
  hints: ({ T, phi, d }) => [
    [ring(T, 0.5)],
    [nudge(ad(T, pol(-0.5, phi)), ad(T, pol(-1.6, phi)), 'back along x')],
    [circ(T, d, 'hint', true)],
    [seg(T, ad(T, pol(-d / 2, phi)), 'hint', 3), note(ad(ad(T, pol(-d / 2, phi)), [0, 0.5]), 'half way', 14)],
  ],
  misconceptions: [{ test: (p, { T, phi, d }) => d2(p, ad(T, pol(d, phi))) < 0.3, hint: ({ T }) => [note(ad(T, [0, 1.4]), 'back, not forward', 15)] }],
}));

// a six-joint arm in side view: waist, shoulder, elbow, then three wrist joints spaced out
const SIX: V2[] = [[0, 0], [0, 2.2], [2.4, 3.6], [4.4, 2.8], [4.9, 2.6], [5.4, 2.4], [6.2, 1.8]];
const sixArm = (hl?: number, role: R2 = 'given'): El2[] => [
  armEl(SIX, role, 13),
  ...(hl ? [ring(hl === 1 ? [0, 1.0] : SIX[hl]!, 0.38)].map((e) => ({ ...e, role: 'accent' as const })) : []),
];
const sixLabel = (k: number): V2 => (k === 1 ? [-0.8, 1.0] : k === 2 ? [-0.6, 2.5] : k === 3 ? [2.4, 4.3] : ad(SIX[k]!, [0.15 * (k - 5) + 0.05, 0.6 + (k === 5 ? 0.25 : 0)]));
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'kinematics.wrist-decoupling/position-joints', concept: 'kinematics.wrist-decoupling', pattern: 'pick-picture', prompt: 'Pick the joints that set the wrist centre.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ ks: r.shuffle([1, 2, 3, 4, 5, 6]).slice(0, 4) }), ({ ks }) => ks.some((k) => k <= 3) && ks.some((k) => k > 3)),
  scene: () => scene2([-4.5, -0.9, 10, 5.4], ...sixArm(), ...[1, 2, 3, 4, 5, 6].map((k) => txt(sixLabel(k), `θ${sub_(k)}`, 15)),
    seg([0, -0.3], [0, 4.6], 'accent', 1.5, true), dot(SIX[4]!, 'accent', 8), txt(ad(SIX[4]!, [0.6, -0.75]), 'wrist centre', 14, 'accent')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => scene2([-1.2, -0.8, 7.4, 4.6], ...sixArm(k), txt([-0.2, 4.0], `θ${sub_(k)}`, 22, 'accent'))) }),
  truth: ({ ks }) => ks.map((k, i) => (k <= 3 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [1, 2, 3].map((k) => ring(k === 1 ? [0, 1.0] : SIX[k]!, 0.42)).map((e) => ({ ...e, role: 'truth' as const })),
  hints: () => [
    [ring(SIX[4]!, 0.5)],
    [note([7.5, 4.6], 'wrist only rotates', 15)],
    [note([7.5, 3.9], 'axes meet here', 15), nudge([7.0, 3.4], ad(SIX[4]!, [0.35, 0.25]))],
    [{ k: 'circle', c: SIX[4]!, r: 1.0, role: 'hint', dash: true }, note([7.5, 0.6], 'centre stays put', 14)],
  ],
  misconceptions: [{ test: (p, { ks }) => p.some((i) => ks[i]! > 3), hint: () => [note([7.5, 0], 'wrist leaves it', 14)] }],
}));

const WD3V = cam(6.2, [1.3, 0.3, 1.4], -0.9, 0.38);
const WDW: V3 = [2.4, 0, 1.9];
P.push(defineProbe<{ a: number; b: number; d: number }, Mat>({
  id: 'kinematics.wrist-decoupling/turn-wrist', concept: 'kinematics.wrist-decoupling', pattern: 'place-frame', prompt: 'Turn the wrist frame to match the target.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0, 90, -90, 180]), b: r.pick([90, -90, 180, 90]), d: 1.3 }),
  scene: ({ a, b, d }) => {
    const R = mul(rotZ(a * DEG), rotY(b * DEG)), T = ad3(WDW, sc3(mulV(R, [0, 0, 1]), d));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'arm3', joints: [[0, 0, 0], [0, 0, 1.2], [1.0, 0, 2.3], WDW], role: 'fixed', width: 0.06 },
      { k: 'sphere3', c: WDW, r: 0.16, role: 'given', opacity: 0.5 },
      { k: 'segment3', a: WDW, b: T, role: 'given', width: 2, dash: true },
      { k: 'frame3', g: homog(R, T), role: 'given', len: 0.7, label: 'target' },
      t3(up3(WDW, -0.45), 'wrist centre'),
    ], WD3V);
  },
  widget: () => ({ k: 'frame3', start: homog(rotZ(0), WDW) }),
  truth: ({ a, b }) => homog(mul(rotZ(a * DEG), rotY(b * DEG)), WDW),
  reveal: ({ a, b }) => [{ k: 'frame3', g: homog(mul(rotZ(a * DEG), rotY(b * DEG)), WDW), role: 'truth', len: 0.9, label: 'wrist' }],
  hints: ({ a, b, d }) => {
    const R = mul(rotZ(a * DEG), rotY(b * DEG)), T = ad3(WDW, sc3(mulV(R, [0, 0, 1]), d));
    return [
      [ring3(T, 0.22)],
      [note3([-0.6, 0, 3.4], 'copy target’s turn')],
      [nudge3(WDW, ad3(WDW, sc3(mulV(R, [0, 0, 1]), 0.9)), 'z → tool')],
      [{ k: 'frame3', g: homog(rotY(b * DEG), WDW), role: 'hint', len: 0.6 }, note3([-0.6, 0, 3.0], `first ${b}° about y`)],
    ];
  },
  misconceptions: [{ test: (p) => Math.hypot(p[0]![3]! - WDW[0], p[1]![3]! - WDW[1], p[2]![3]! - WDW[2]) > 0.25, hint: () => [note3([-0.6, 0, 2.6], 'stay at wrist')] }],
}));

// ═════════════ kinematics.elbow-ik ═════════════
const EIK = { l1: 3, l2: 2.5 };
/** The two-link arm bent by `bend` (degrees, 0 = straight) with its tip on the ray S → angle `beta`, elbow on the left. */
const eikArm = (bend: number, beta: number): V2[] => {
  const d = Math.hypot(EIK.l1 + EIK.l2 * Math.cos(bend * DEG), EIK.l2 * Math.sin(bend * DEG));
  const al = Math.acos(Math.max(-1, Math.min(1, (EIK.l1 ** 2 + d * d - EIK.l2 ** 2) / (2 * EIK.l1 * Math.max(d, 1e-6)))));
  return [[0, 0], pol(EIK.l1, beta + al), pol(d, beta)];
};
const eikReach = (bend: number) => Math.hypot(EIK.l1 + EIK.l2 * Math.cos(bend * DEG), EIK.l2 * Math.sin(bend * DEG));
P.push(defineProbe<{ th: number; beta: number }, number>({
  id: 'kinematics.elbow-ik/elbow-bend', concept: 'kinematics.elbow-ik', pattern: 'set-value', prompt: 'How far must the elbow bend?', difficulty: 3,
  generate: (r) => ({ th: r.pick([30, 45, 60, 75, 90, 105, 120, 135, 150]), beta: r.pick([10, 20, 30, 40]) * DEG }),
  scene: ({ th, beta }) => {
    const rr = eikReach(th), W = pol(rr, beta);
    return scene2([-6.5, -2.2, 8.5, 5.6], grid(1, 1), ...groundPivot([0, 0]), dot([0, 0], 'given', 7), txt([-0.5, 0.4], 'S', 18),
      dot(W, 'accent', 9), txt(ad(W, [0.55, 0.3]), 'W', 18, 'accent'), seg([0, 0], W, 'accent', 2, true), txt(ad(mid([0, 0], W), pol(0.6, beta - PI / 2)), `‖SW‖ = ${n(rr)}`, 16, 'accent'),
      ...lenBar([-6, 4.6], EIK.l1, `upper ${EIK.l1}`, 'given', 15), ...lenBar([-6, 3.5], EIK.l2, `fore ${EIK.l2}`, 'given', 15),
      txt([-4.3, 2.3], 'bend 0° = straight', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 180, step: 5, display: 'slider' }),
  truth: ({ th }) => th,
  tolerance: 5,
  // the arm bent by the slider value, tip kept on the line S → W: it reaches W only at the right bend
  live: ({ beta }, v) => { const A = eikArm(v, beta); return [armEl(A, 'pred', 7, 0.8), txt([6.3, -1.3], `your reach ${n(eikReach(v), 1)}`, 15, 'pred')]; },
  reveal: ({ th, beta }) => {
    const W = pol(eikReach(th), beta), E = elbowOf([0, 0], EIK.l1, EIK.l2, W, 1)!, aE = ang(E), aF = ang(df(W, E)), dA = wrap(aF - aE);
    return [armEl([[0, 0], E, W], 'truth', 11), seg(E, ad(E, pol(1.4, aE)), 'truth', 1.5, true), arcEl(E, 0.8, aE, aE + dA, 'truth'), truthText(ad(E, pol(1.3, aE + dA / 2 + (dA < 0 ? 0.2 : -0.2))), `bend ${th}°`, 16)];
  },
  hints: ({ th, beta }) => {
    // an off-centre bracket, so its middle is not the answer
    const a = [10, 15, 25, 30][(th / 5 + Math.round(beta / DEG / 10)) % 4]!;
    const W = pol(eikReach(th), beta), lo = Math.max(0, th - a), hi = Math.min(180, th + 40 - a);
    return [
      [box(ad(mid([0, 0], W), pol(0.6, beta - PI / 2)), 2.6, 0.6)],
      [note([4.5, 4.8], 'closer W: more bend', 15)],
      [armEl(eikArm(lo, beta), 'hint', 4, 0.7), txt(ad(eikArm(lo, beta)[1]!, [0, 0.45]), `${lo}°`, 14, 'hint'), armEl(eikArm(hi, beta), 'hint', 4, 0.7), txt(ad(eikArm(hi, beta)[1]!, [0, 0.45]), `${hi}°`, 14, 'hint')],
      [circ([0, 0], EIK.l1, 'hint', true), circ(W, EIK.l2, 'hint', true), note([4.5, 4.1], 'elbow on both', 15)],
    ];
  },
  misconceptions: [{ test: (v, { th }) => Math.abs(v - (180 - th)) <= 5 && th !== 90, hint: () => [note([4.5, 3.4], 'measure from straight', 15)] }],
}));

P.push(defineProbe<{ W: V2; side: 1 | -1 }, V2>({
  id: 'kinematics.elbow-ik/other-elbow', concept: 'kinematics.elbow-ik', pattern: 'place-point', prompt: 'Same wrist point: place the other elbow.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ W: [r.int(2, 5), r.int(-1, 3)] as V2, side: r.sign() }), ({ W, side }) => {
    const e = circX([0, 0], EIK.l1, W, EIK.l2); if (e.length < 2 || d2(e[0]!, e[1]!) < 1.6) return false;
    const t = e[side === 1 ? 1 : 0]!; return inView(t, [-6.5, -3.4, 8.5, 4.6], 0.5) && inView(e[side === 1 ? 0 : 1]!, [-6.5, -3.4, 8.5, 4.6], 0.5);
  }),
  scene: ({ W, side }) => {
    const E = circX([0, 0], EIK.l1, W, EIK.l2)[side === 1 ? 0 : 1]!;
    return scene2([-6.5, -3.4, 8.5, 4.6], grid(1, 1), armEl([[0, 0], E, W], 'given', 12), dot(W, 'accent', 9), txt(ad(W, [0.5, 0.35]), 'W', 18, 'accent'), txt([-0.55, 0.4], 'S', 18));
  },
  widget: ({ W }) => ({ k: 'point', start: [W[0] - 1, W[1] - 2 < -3 ? W[1] + 1.5 : W[1] - 2] as V2, snap: 0.05 }),
  truth: ({ W, side }) => c2(circX([0, 0], EIK.l1, W, EIK.l2)[side === 1 ? 1 : 0]!),
  tolerance: 0.25,
  reveal: ({ W, side }) => { const E = circX([0, 0], EIK.l1, W, EIK.l2)[side === 1 ? 1 : 0]!; return [armEl([[0, 0], E, W], 'truth', 10), truthPoint(c2(E), 'other elbow')]; },
  hints: ({ W }) => [
    [ring([0, 0], 0.4), ring(W, 0.4)],
    [note([5, -2.7], 'mirror the elbow', 15)],
    [seg(sc(W, -0.3), sc(W, 1.25), 'hint', 2, true), note(sc(W, 1.35), 'mirror line', 14)],
    [circ([0, 0], EIK.l1, 'hint', true), circ(W, EIK.l2, 'hint', true)],
  ],
  misconceptions: [{ test: (p, { W, side }) => d2(p, circX([0, 0], EIK.l1, W, EIK.l2)[side === 1 ? 0 : 1]!) < 0.3, hint: () => [note([5, -2.0], 'already drawn', 15)] }],
}));

// The elbow arm in its own vertical plane: base axis at x = 0, shoulder S on it, spherical wrist at W.
const CS = { S: [0, 1.8] as V2, l1: 2.6, l2: 2.2 };
interface CSol { pose: boolean; edge: boolean; psi: number; d: number; phi: number }
const csW = ({ psi, d }: CSol): V2 => ad(CS.S, pol(d, psi));
/** Elbow positions for wrist W: two when W is strictly inside the reach, one when the arm is stretched. */
const csElbows = (c: CSol): V2[] => (c.edge ? [ad(CS.S, pol(CS.l1, c.psi))] : circX(CS.S, CS.l1, csW(c), CS.l2));
/** Of eight compass directions, the one farthest (in angle) from every direction in `taken`. */
const freeDir = (taken: number[]): number => {
  let best = 0, bestGap = -1;
  for (let k = 0; k < 8; k++) { const a = k * PI / 4, gap = Math.min(...taken.map((t) => Math.abs(wrap(a - t)))); if (gap > bestGap) { bestGap = gap; best = a; } }
  return best;
};
const csTruth = (c: CSol) => csElbows(c).length * 2 * (c.pose ? 2 : 1);
P.push(defineProbe<CSol, number>({
  id: 'kinematics.elbow-ik/count-solutions', concept: 'kinematics.elbow-ik', pattern: 'count', prompt: 'How many joint solutions reach this?', difficulty: 3,
  promptFor: ({ pose }) => (pose ? 'How many joint solutions reach this?' : 'How many θ₁θ₂θ₃ solutions reach W?'),
  generate: (r) => {
    const edge = r() < 0.4;
    return { pose: r() < 0.5, edge, psi: r.pick([-15, -5, 5, 15]) * DEG, d: edge ? CS.l1 + CS.l2 : r.pick([3.2, 3.6, 4.0]), phi: r.pick([-50, -30, 30, 50]) * DEG };
  },
  scene: (c) => {
    const W = csW(c), E = csElbows(c)[0]!, T = ad(W, pol(0.9, c.psi + c.phi)), R = CS.l1 + CS.l2;
    const wristRole: R2 = c.pose ? 'given' : 'fixed';
    return scene2([-4.6, -1.6, 10, 6.6],
      seg([0, -0.3], [0, 6.2], 'fixed', 1.5, true), txt([-0.9, 5.8], 'θ₁ axis', 14, 'fixed'),
      arcEl(CS.S, R, -55 * DEG, 52 * DEG, 'fixed'), txt(ad(CS.S, pol(R + 0.5, 50 * DEG)), 'reach limit', 14, 'fixed'),
      ...groundPivot([0, 0]), armEl([[0, 0], CS.S, E, W], 'given', 12),
      circ(W, 0.24, wristRole), seg(W, T, wristRole, 5),
      ...(c.pose ? [{ k: 'frame', pose: { t: c.psi + c.phi, x: T[0], y: T[1] }, role: 'accent', len: 0.8 } as El2, txt(ad(T, pol(0.75, c.psi + c.phi - 1.6)), 'target', 14, 'accent')]
        : [dot(W, 'accent', 9), txt(ad(W, pol(0.65, freeDir([ang(df(E, W)), c.psi + c.phi]))), 'W', 18, 'accent'), txt(ad(T, pol(0.9, c.psi + c.phi)), 'wrist free', 13, 'fixed')]),
      txt([-2.6, 4.6], c.pose ? 'reach: full pose' : 'reach: wrist point', 17), txt([-2.6, 3.9], 'elbow arm, 6 joints', 13, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 16, start: 0 }),
  truth: (c) => csTruth(c),
  reveal: (c) => {
    const W = csW(c), es = csElbows(c), e = es.length;
    return [...es.map((E) => armEl([CS.S, E, W], 'truth', 6, 0.8)), truthText([8.0, 5.8], c.pose ? `${e} × 2 × 2 = ${csTruth(c)}` : `${e} × 2 = ${csTruth(c)}`, 20),
      truthText([8.0, 5.1], 'elbow × waist' + (c.pose ? ' × wrist' : ''), 14)];
  },
  hints: (c) => {
    const W = csW(c), es = csElbows(c), e = es.length;
    return [
      [circ(CS.S, CS.l1, 'hint', true), circ(W, CS.l2, 'hint', true), ...es.map((E) => ring(E, 0.35)), ...es.slice(1).map((E) => armEl([CS.S, E, W], 'hint', 5, 0.7)), note([8.0, 5.8], 'elbow spots', 15)],
      [...turnArrow([0, 5.0], 0.55, -PI * 0.9, PI * 0.6, 'hint'), note([8.0, 5.1], 'waist +180°: same W', 15)],
      c.pose ? [...turnArrow(W, 0.6, c.psi - 2.2, c.psi + 1.8, 'hint'), note([8.0, 4.4], 'wrist can flip', 15)]
        : [box(ad(W, pol(0.45, c.psi + c.phi)), 1.6, 1.1), note([8.0, 4.4], 'wrist not counted', 15)],
      [note([8.0, 3.7], c.pose ? `elbow ${e} × waist 2 × wrist ?` : `elbow ${e} × waist ?`, 15)],
    ];
  },
  misconceptions: [
    { test: (v) => v === 16, hint: () => [note([8.0, 3.0], 'wrist axes meet', 14)] },
    { test: (v, c) => c.edge && v === 2 * csTruth(c), hint: () => [note([8.0, 3.0], 'stretched: one elbow', 14)] },
    { test: (v, c) => !c.pose && v === 2 * csTruth(c), hint: () => [note([8.0, 3.0], 'wrist joints free', 14)] },
    { test: (v, c) => v * 2 === csTruth(c), hint: () => [note([8.0, 3.0], 'waist turns back too', 14)] },
  ],
}));

// Where the wrist centre sits decides the count for a full pose: inside 8, on the reach limit 4, on the base axis ∞, outside 0.
type Zone = 'in' | 'edge' | 'axis' | 'out';
const ZN: Record<Zone, string> = { in: '8', edge: '4', axis: '∞', out: '0' };
const ZR = CS.l1 + CS.l2;
interface ZoneC { N: Zone; cards: { z: Zone; W: V2 }[] }
const zoneW = (r: Rng, z: Zone): V2 => {
  const side = r.sign(), a = r.pick([-40, -25, -10, 10, 25, 40]) * DEG;
  if (z === 'axis') return [0, cl(r.sign() * r.pick([1.8, 2.6, 3.4]))];
  const d = z === 'in' ? r.pick([2.2, 2.8, 3.4, 4.0]) : z === 'edge' ? ZR : r.pick([5.7, 6.3]);
  return c2([side * d * Math.cos(a), d * Math.sin(a)]);
};
/** One elbow pose that reaches W, or the stretched arm aimed at W when W is too far. */
const zoneArm = (W: V2): V2[] => { const d = len(W); if (d >= ZR - 1e-6) return [[0, 0], pol(CS.l1, ang(W)), pol(ZR, ang(W))]; return [[0, 0], elbowOf([0, 0], CS.l1, CS.l2, W, W[0] < 0 ? -1 : 1)!, W]; };
const zoneBase = (): El2[] => [seg([0, -5.6], [0, 5.6], 'fixed', 1.5, true), circ([0, 0], ZR, 'fixed', true), dot([0, 0], 'given', 7)];
P.push(defineProbe<ZoneC, number[]>({
  id: 'kinematics.elbow-ik/zone-counts', concept: 'kinematics.elbow-ik', pattern: 'pick-picture', prompt: 'Pick wrist spots with this many solutions.', difficulty: 3,
  promptFor: ({ N }) => `Full pose: pick wrist spots with ${ZN[N]} solutions.`,
  generate: (r) => {
    const N = r.pick<Zone>(['in', 'edge', 'axis', 'out']), k = r() < 0.5 ? 1 : 2;
    const others = r.shuffle((['in', 'edge', 'axis', 'out'] as Zone[]).filter((z) => z !== N)).slice(0, 4 - k);
    return { N, cards: r.shuffle([...Array.from({ length: k }, () => N), ...others]).map((z) => ({ z, W: zoneW(r, z) })) };
  },
  scene: ({ N }) => scene2([-6.2, -5.6, 11, 5.6], ...zoneBase(), txt([-1.1, 5.0], 'θ₁ axis', 14, 'fixed'), txt(pol(ZR + 0.7, 58 * DEG), 'reach limit', 14, 'fixed'), txt([-0.6, -0.6], 'S', 16),
    txt([8.2, 4.6], `${ZN[N]} solutions`, 22, 'accent'), txt([8.2, 3.8], 'target: full pose', 14, 'fixed')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(({ W }) => scene2([-8.1, -5.6, 8.1, 5.6], ...zoneBase(), armEl(zoneArm(W), 'given', 9), dot(W, 'accent', 11))) }),
  truth: ({ N, cards }) => cards.map((c, i) => (c.z === N ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([8.2, 2.8], 'inside: 8', 17), truthText([8.2, 2.1], 'on limit: 4', 17), truthText([8.2, 1.4], 'on axis: ∞', 17), truthText([8.2, 0.7], 'outside: 0', 17)],
  hints: () => {
    const Wi: V2 = pol(3.3, -25 * DEG), We: V2 = pol(ZR, 30 * DEG), Wa: V2 = [0, 3.0];
    return [
      [ring([0, 4.6], 0.4), ring(pol(ZR, -50 * DEG), 0.4), note([8.2, 2.8], 'axis, reach limit', 15)],
      [armEl([[0, 0], elbowOf([0, 0], CS.l1, CS.l2, Wi, 1)!, Wi], 'hint', 4, 0.8), armEl([[0, 0], elbowOf([0, 0], CS.l1, CS.l2, Wi, -1)!, Wi], 'hint', 4, 0.8), mark(Wi), note([8.2, 2.1], 'inside: 2 elbows', 15)],
      [armEl([[0, 0], We], 'hint', 4, 0.8), mark(We), note([8.2, 1.4], 'limit: 1 elbow', 15), mark(Wa), ...turnArrow(Wa, 0.6, -PI * 0.9, PI * 0.6, 'hint'), note([8.2, 0.7], 'axis: waist spins', 15)],
      [note([8.2, 0.0], 'elbows × 2 × 2', 15), note([8.2, -0.7], 'outside: no reach', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { N, cards }) => N !== 'axis' && p.some((i) => cards[i]!.z === 'axis'), hint: () => [note([8.2, -1.6], 'on axis: waist spins', 14)] },
    { test: (p, { N, cards }) => N === 'in' && p.some((i) => cards[i]!.z === 'edge'), hint: () => [note([8.2, -1.6], 'limit: elbows merge', 14)] },
    { test: (p, { N, cards }) => N === 'edge' && p.some((i) => cards[i]!.z === 'in'), hint: () => [note([8.2, -1.6], 'inside: two elbows', 14)] },
    { test: (p, { N, cards }) => N !== 'out' && p.some((i) => cards[i]!.z === 'out'), hint: () => [note([8.2, -1.6], 'arm falls short', 14)] },
  ],
}));

// Steps 3–4 of the elbow arm: which point to push through the wrist. Axes 4 (forearm), 5 (sideways) and 6 (tool) meet at W.
type WpK = 'w' | 'a6' | 'a6b' | 'a4' | 'a5' | 'gen';
const A6: V3 = v3(normalize(df3(AE.t, AE.w)));
const WP_PT: Record<WpK, V3> = {
  w: AE.w, a6: ad3(AE.w, sc3(A6, 0.5)), a6b: ad3(AE.w, sc3(A6, -0.45)), a4: ad3(AE.w, sc3(FORE, 0.55)), a5: ad3(AE.w, sc3(Y3, 0.6)), gen: ad3(AE.w, [0.05, 0, 0.5]),
};
/** Label offsets: sideways from the axis each point sits on, so no letter lands on another point. */
const WP_LBL: Record<WpK, V3> = { w: [-0.05, 0, -0.24], a6: sc3([0.868, 0, 0.496], 0.17), a6b: sc3([-0.868, 0, -0.496], 0.17), a4: [0, 0, 0.17], a5: [0.15, 0, 0.04], gen: [0.12, 0, 0.05] };
const WP_AX: { n: number; dir: V3 }[] = [{ n: 4, dir: FORE }, { n: 5, dir: Y3 }, { n: 6, dir: A6 }];
const onA6 = (k: WpK) => k === 'w' || k === 'a6' || k === 'a6b';
const wpOk = (step: 3 | 4, k: WpK) => (step === 3 ? onA6(k) && k !== 'w' : !onA6(k));
const WPV = cam(3.0, [2.75, 0.05, 1.35], -1.38, 0.32);
P.push(defineProbe<{ step: 3 | 4; kinds: WpK[] }, number[]>({
  id: 'kinematics.elbow-ik/wrist-point', concept: 'kinematics.elbow-ik', pattern: 'pick-picture', prompt: 'Pick points leaving only θ₄, θ₅.', difficulty: 3,
  promptFor: ({ step }) => (step === 3 ? 'Pick points leaving only θ₄, θ₅.' : 'θ₄, θ₅ known: pick points giving θ₆.'),
  generate: (r) => {
    const step: 3 | 4 = r() < 0.5 ? 3 : 4;
    return until(r, (r) => ({ step, kinds: r.shuffle(['w', 'a6', 'a6b', 'a4', 'a5', 'gen'] as WpK[]).slice(0, 4) }),
      ({ kinds }) => kinds.some((k) => wpOk(step, k)) && kinds.some((k) => !wpOk(step, k)) && kinds.includes('w') === (step === 3 ? true : kinds.includes('w')));
  },
  scene: ({ kinds }) => scene3([
    { k: 'arm3', joints: [AE.s, AE.e, AE.w, AE.t], role: 'fixed', width: 0.045 },
    ...WP_AX.flatMap(({ n, dir }) => [{ k: 'axis3', point: AE.w, dir, length: 2.4, role: 'given', dash: true } as El3, t3(ad3(AE.w, sc3(dir, n === 6 ? 1.05 : 1.1)), `axis ${n}`)]),
    ...kinds.flatMap((k, i) => [pt3(WP_PT[k], 'accent', 0.06), t3(ad3(WP_PT[k], WP_LBL[k]), LET[i]!, 'accent')]),
  ], WPV),
  widget: () => ({ k: 'pick', options: LET.map((l) => textCard(l, 40)) }),
  truth: ({ step, kinds }) => kinds.map((k, i) => (wpOk(step, k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ step, kinds }) => [
    { k: 'axis3', point: AE.w, dir: A6, length: 2.4, role: 'truth' },
    ...kinds.filter((k) => wpOk(step, k)).map((k) => pt3(WP_PT[k], 'truth', 0.09)),
    ...kinds.filter((k) => !onA6(k)).map((k) => ({ k: 'path3', pts: circle3(AE.w, A6, WP_PT[k]), role: 'truth' }) as El3),
    t3([1.3, 0, 1.35], step === 3 ? 'on axis 6: θ₆ drops' : 'off axis 6: θ₆ moves', 'truth'),
  ],
  hints: ({ step, kinds }) => {
    const off = kinds.filter((k) => !onA6(k));
    return step === 3 ? [
      [ring3(AE.w, 0.14), note3([1.3, 0, 1.35], 'axes meet here')],
      [...off.slice(0, 1).map((k) => ({ k: 'path3', pts: circle3(AE.w, A6, WP_PT[k]), role: 'hint' }) as El3), note3([1.3, 0, 1.18], 'θ₆ swings this')],
      [{ k: 'axis3', point: AE.w, dir: A6, length: 2.4, role: 'hint' }, note3([1.3, 0, 1.01], 'on axis 6: θ₆ drops')],
      [{ k: 'path3', pts: circle3(AE.w, FORE, WP_PT.a6), role: 'hint' }, { k: 'path3', pts: circle3(AE.w, Y3, WP_PT.a6), role: 'hint' }, note3([1.3, 0, 0.84], 'W: all three drop')],
    ] : [
      [ring3(AE.w, 0.14), note3([1.3, 0, 1.35], 'only θ₆ unknown')],
      [{ k: 'axis3', point: AE.w, dir: A6, length: 2.4, role: 'hint' }, note3([1.3, 0, 1.18], 'θ₆ turns about this')],
      [note3([1.3, 0, 1.01], 'axis points stay')],
      [...off.map((k) => ({ k: 'path3', pts: circle3(AE.w, A6, WP_PT[k]), role: 'hint' }) as El3), note3([1.3, 0, 0.84], 'moving point shows θ₆')],
    ];
  },
  misconceptions: [
    { test: (p, { step, kinds }) => step === 3 && p.some((i) => kinds[i] === 'w'), hint: () => [note3([1.3, 0, 0.67], 'W: nothing left')] },
    { test: (p, { step, kinds }) => step === 3 && p.some((i) => !onA6(kinds[i]!)), hint: ({ kinds }) => [...kinds.filter((k) => !onA6(k)).map((k) => ({ k: 'path3', pts: circle3(AE.w, A6, WP_PT[k]), role: 'hint' }) as El3), note3([1.3, 0, 0.67], 'θ₆ still moves it')] },
    { test: (p, { step, kinds }) => step === 4 && p.some((i) => onA6(kinds[i]!)), hint: () => [note3([1.3, 0, 0.67], 'θ₆ cannot move it')] },
  ],
}));

// ═════════════ kinematics.scara-ik ═════════════
P.push(defineProbe<{ z: number; d0: number }, number>({
  id: 'kinematics.scara-ik/slide-height', concept: 'kinematics.scara-ik', pattern: 'set-value', prompt: 'How far must the quill slide down?', difficulty: 1,
  generate: (r) => { const z = r.pick([0.5, 1, 1.5, 2, 2.5, 3]); return { z, d0: r.pick([0.5, 1, 1.5].filter((x) => Math.abs(4.5 - x - z) > 0.6)) }; },
  scene: ({ z, d0 }) => scene2([-5.5, -0.8, 9.5, 6.4], grid(1, 1),
    poly([[-0.45, 0], [0.45, 0], [0.45, 4.5], [-0.45, 4.5]], 'fixed', true, true, 2),
    seg([0, 4.5], [2.6, 4.5], 'given', 12), seg([2.6, 4.5], [5, 4.5], 'given', 10), dot([0, 4.5], 'given', 6), dot([2.6, 4.5], 'given', 6),
    seg([5, 5.1], [5, 4.5 - d0], 'given', 7), dot([5, 4.5 - d0], 'accent', 6),
    poly([[4.2, 0], [5.8, 0], [5.8, z - 0.12], [4.2, z - 0.12]], 'fixed', true, true, 1.5), dot([5, z], 'accent', 8), txt([6.4, z + 0.1], 'target', 15, 'accent'),
    txt([-2.6, 4.5], 'links at 4.5', 15, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 4.5, step: 0.25, display: 'slider' }),
  truth: ({ z }) => 4.5 - z,
  reveal: ({ z }) => [seg([5.35, 4.5], [5.35, z], 'truth', 4), truthText([6.6, (4.5 + z) / 2], `d = ${n(4.5 - z)}`, 18)],
  hints: ({ z }) => [
    [ring([5, z], 0.4)],
    [nudge([6.6, 4.5], [6.6, 3.2], 'slide down')],
    [note([-2.6, 3.6], 'only slide changes z', 14)],
    [seg([5.5, 4.5], [5.5, z], 'hint', 2, true), note([7.6, z + 0.6], `from 4.5 to ${n(z)}`, 14)],
  ],
  misconceptions: [{ test: (v, { z }) => v === z, hint: () => [note([-2.6, 2.9], 'distance, not height', 14)] }],
}));

const SCV: View = [-6, -3.6, 8.5, 4.6];
const SCL = { l1: 3, l2: 2.5 };
P.push(defineProbe<{ T: V2 }, V2>({
  id: 'kinematics.scara-ik/elbow-top', concept: 'kinematics.scara-ik', pattern: 'place-point', prompt: 'Top view: place an elbow that works.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ T: [r.int(1, 5), r.int(-2, 3)] as V2 }), ({ T }) => {
    const e = circX([0, 0], SCL.l1, T, SCL.l2);
    return e.length === 2 && d2(e[0]!, e[1]!) > 1.5 && e.every((p) => inView(p, SCV, 0.4)) && d2(ad(e[0]!, [1.5, -1.5]), e[1]!) > 0.6 && len(T) > 1.5;
  }),
  scene: ({ T }) => scene2(SCV, grid(1, 1), circ([0, 0], 0.45, 'fixed', false, true), dot([0, 0], 'given', 6), txt([-0.8, -0.6], 'base', 14),
    dot(T, 'accent', 9), txt(ad(T, [0.6, 0.35]), 'target', 15, 'accent'),
    ...lenBar([-5.6, 3.8], SCL.l1, `link 1 = ${SCL.l1}`, 'given', 15), ...lenBar([-5.6, 2.7], SCL.l2, `link 2 = ${SCL.l2}`, 'given', 15)),
  widget: () => ({ k: 'point', start: [-1.5, -2], snap: 0.05 }),
  truth: ({ T }) => c2(circX([0, 0], SCL.l1, T, SCL.l2)[0]!),
  judge: (p, { T }) => nearestOk(p, circX([0, 0], SCL.l1, T, SCL.l2), 0.25),
  reveal: ({ T }) => circX([0, 0], SCL.l1, T, SCL.l2).map((e) => armEl([[0, 0], e, T], 'truth', 10)),
  hints: ({ T }) => [
    [ring([0, 0], 0.5), ring(T, 0.45)],
    [note([5.5, -2.6], `${SCL.l1} from base`, 14), note([5.5, -3.2], `${SCL.l2} from target`, 14)],
    [circ([0, 0], SCL.l1, 'hint', true)],
    [circ(T, SCL.l2, 'hint', true)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(len(p) - SCL.l1) > 0.3, hint: () => [circ([0, 0], SCL.l1, 'hint', true), note([5.5, -2.4], 'link 1 fixed', 14)] },
    { test: (p, { T }) => Math.abs(len(p) - SCL.l1) <= 0.3 && Math.abs(d2(p, T) - SCL.l2) > 0.3, hint: ({ T }) => [circ(T, SCL.l2, 'hint', true)] },
  ],
}));

const ttGeo = (t1: number, t2: number, phi: number) => {
  const pts = chain([0, 0], [SCL.l1, SCL.l2], [t1 * DEG, t2 * DEG]), T = pts[2]!, a12 = (t1 + t2) * DEG, rel = wrapDeg(phi - t1 - t2);
  const v = fitView([...pts, ad(T, pol(2.6, phi * DEG)), ad(T, pol(1.6, a12)), [0, -0.8]], 1.0);
  const at = (fx: number, fy: number): V2 => [v[0] + (v[2] - v[0]) * fx, v[1] + (v[3] - v[1]) * fy];
  return { pts, T, a12, rel, v, at };
};
/** Point at a fraction of a view (0..1 from bottom-left). */
const at = (v: View, fx: number, fy: number): V2 => [cl(v[0] + (v[2] - v[0]) * fx), cl(v[1] + (v[3] - v[1]) * fy)];
P.push(defineProbe<{ t1: number; t2: number; phi: number }, number>({
  id: 'kinematics.scara-ik/tool-turn', concept: 'kinematics.scara-ik', pattern: 'set-value', prompt: 'Set θ₃ so the tool heads along φ.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ t1: r.pick([15, 30, 45, 60, 75]), t2: r.sign() * r.pick([30, 45, 60, 75, 90]), phi: r.int(-11, 11) * 15 }),
    ({ t1, t2, phi }) => { const t3v = wrapDeg(phi - t1 - t2); return Math.abs(t3v) >= 30 && Math.abs(t3v) <= 165 && Math.abs(t3v) !== Math.abs(wrapDeg(phi)); }),
  scene: ({ t1, t2, phi }) => {
    const { pts, T, a12, v } = ttGeo(t1, t2, phi);
    return scene2(v, grid(1, 0), armEl(pts, 'given', 12),
      seg([0, 0], [1.4, 0], 'fixed', 1.5, true), ...turnArrow([0, 0], 1.0, 0, t1 * DEG, 'given', `θ₁ = ${dg(t1)}`, 14),
      seg(pts[1]!, ad(pts[1]!, pol(1.4, t1 * DEG)), 'fixed', 1.5, true), ...turnArrow(pts[1]!, 0.9, t1 * DEG, a12, 'given', `θ₂ = ${dg(t2)}`, 14),
      seg(T, ad(T, pol(1.5, a12)), 'fixed', 2, true), arrow(T, ad(T, pol(1.8, phi * DEG)), 'accent', undefined, 3), txt(ad(T, pol(2.3, phi * DEG)), `φ = ${dg(phi)}`, 16, 'accent'));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, display: 'slider' }),
  truth: ({ t1, t2, phi }) => wrapDeg(phi - t1 - t2),
  reveal: ({ t1, t2, phi }) => { const { T, a12, rel } = ttGeo(t1, t2, phi); return [...turnArrow(T, 1.0, a12, a12 + rel * DEG, 'truth', `θ₃ = ${dg(rel)}`, 16)]; },
  hints: ({ t1, t2, phi }) => {
    const { T, a12, rel, v } = ttGeo(t1, t2, phi);
    return [
      [ring(T, 0.5)],
      [note(at(v, 0.15, 0.2), 'relative to link 2', 14)],
      [note(at(v, 0.15, 0.13), `link 2 heads ${dg(t1 + t2)}`, 14)],
      [...turnArrow(T, 0.8, a12, a12 + rel * DEG, 'hint'), note(at(v, 0.15, 0.06), `φ − ${dg(t1 + t2)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { phi, t1, t2 }) => v === wrapDeg(phi) && wrapDeg(phi - t1 - t2) !== wrapDeg(phi), hint: (i) => [note(at(ttGeo(i.t1, i.t2, i.phi).v, 0.15, 0.27), 'subtract θ₁ + θ₂', 14)] },
    { test: (v, { phi, t1, t2 }) => v === -wrapDeg(phi - t1 - t2), hint: (i) => [note(at(ttGeo(i.t1, i.t2, i.phi).v, 0.15, 0.27), 'counter-clockwise is +', 14)] },
  ],
}));

// ═════════════ kinematics.dialytic-elimination ═════════════
const MONO = ['x₂x₃', 'x₂', 'x₃', 'x₂²', 'x₃²', '1'];
const COEF = ['', '2', '3', 'x₁', '2x₁', '(x₁−1)'];
interface Dia { eqs: { m: number; c: string; s: 1 | -1 }[][]; S: number[]; cards: number[] }
const eqText = (terms: Dia['eqs'][number], k: number) => {
  const body = terms.map((t, j) => {
    const mono = MONO[t.m]!, c = t.c === '' && mono === '1' ? '1' : `${t.c}${mono === '1' ? '' : mono}`;
    return `${j === 0 ? (t.s < 0 ? '−' : '') : t.s < 0 ? ' − ' : ' + '}${c}`;
  }).join('');
  return `f${sub_(k + 1)}: ${body} = 0`;
};
P.push(defineProbe<Dia, number[]>({
  id: 'kinematics.dialytic-elimination/list-monomials', concept: 'kinematics.dialytic-elimination', pattern: 'pick-picture', prompt: 'Pick every monomial in x₂, x₃ that appears.', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const S = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, r.int(3, 4)).sort((a, b) => a - b);
    const eqs = Array.from({ length: r.int(2, 3) }, () => r.shuffle([...S]).slice(0, r.int(2, Math.min(3, S.length))).sort((a, b) => a - b)
      .map((m) => ({ m, c: r.pick(m === 5 ? COEF.slice(1) : COEF), s: r.sign() })));
    const cards = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 4);
    return { eqs, S, cards };
  }, ({ eqs, S, cards }) => new Set(eqs.flat().map((t) => t.m)).size === S.length && cards.some((c) => S.includes(c)) && cards.some((c) => !S.includes(c))),
  scene: ({ eqs }) => scene2([-7, -3.2, 7, 3.2], ...eqs.map((e, k) => txt([0, 1.5 - k * 1.3], eqText(e, k), 26)), txt([0, -2.6], 'x₁ hidden in coefficients', 16, 'fixed')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(MONO[c]!, 36)) }),
  truth: ({ S, cards }) => cards.map((c, i) => (S.includes(c) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ S }) => [truthText([0, -1.9], `monomials: ${S.map((m) => MONO[m]).join(', ')}`, 20)],
  hints: ({ eqs, S }) => [
    [box([0, 1.5 - ((eqs.length - 1) * 1.3) / 2], 12.5, eqs.length * 1.3 + 0.2)],
    [note([0, -1.9], 'x₁ counts as a number', 15)],
    [note([5.6, 2.7], `${S.length} kinds appear`, 15)],
    [note([0, -1.3], `f₁ has: ${[...new Set(eqs[0]!.map((t) => MONO[t.m]))].join(', ')}`, 16)],
  ],
  misconceptions: [{ test: (p, { S, cards }) => p.some((i) => !S.includes(cards[i]!)), hint: () => [note([-5.2, 2.7], 'read each term', 15)] }],
}));

const detF = (r0: number, c: number, a: number, k: number) => (x: number) => k * (x - r0) * ((x - c) ** 2 + a);
/** A curve clipped to |y| ≤ ymax: one piece per stretch inside the band (the stage would draw the rest off the view). */
const clipCurve = (f: (x: number) => number, from: number, to: number, ymax: number, role: R2 = 'given', width = 3): El2[] => {
  const N = 400, out: El2[] = []; let s0: number | null = null;
  for (let i = 0; i <= N; i++) {
    const x = from + ((to - from) * i) / N, inside = Math.abs(f(x)) <= ymax;
    if (inside && s0 === null) s0 = x;
    if ((!inside || i === N) && s0 !== null) { const e = inside ? x : x - (to - from) / N; if (e > s0) out.push({ k: 'curve', f, from: cl(s0), to: cl(e), role, width }); s0 = null; }
  }
  return out;
};
interface DetR { r0: number; c: number; a: number; k: number }
P.push(defineProbe<DetR, number>({
  id: 'kinematics.dialytic-elimination/det-root', concept: 'kinematics.dialytic-elimination', pattern: 'place-point', prompt: 'Which x₁ makes det A zero?', difficulty: 2,
  // a cubic with one steep real crossing; its shoulder stays well away from 0, so only one x₁ reads as a root
  generate: (r) => until(r, (r) => {
    const r0 = r.int(-6, 6) * 0.5, dc = r.pick([-2.5, -2, -1.5, 1.5, 2, 2.5]), a = r.pick([0.6, 1, 1.5]), S = r.sign() * r.pick([1.5, 2, 2.5]);
    return { r0, c: cl(r0 + dc), a, k: cl(S / (dc * dc + a)) };
  }, ({ r0, c, a, k }) => { const f = detF(r0, c, a, k); return Array.from({ length: 161 }, (_, i) => -4 + i * 0.05).every((x) => Math.abs(x - r0) < 0.249 || Math.abs(f(x)) >= 0.25); }),
  scene: ({ r0, c, a, k }) => scene2([-4.8, -3, 4.8, 3.4], { k: 'numberline', from: -4, to: 4, step: 0.5, role: 'fixed' },
    ...clipCurve(detF(r0, c, a, k), -4.2, 4.2, 2.9), txt([-3.2, 2.9], 'det A(x₁)', 18), txt([3, 2.9], 'solutions need 0', 14, 'fixed')),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: -4, display: 'numberline' }),
  truth: ({ r0 }) => r0,
  reveal: ({ r0, c, a, k }) => [truthPoint([r0, 0], `x₁ = ${n(r0)}`), truthText([r0, detF(r0, c, a, k)(r0 + 0.6) > 0 ? -1.2 : 1.2], 'A singular here', 15)],
  hints: ({ r0, c, a, k }) => {
    const lo = r0 - 1.25 + (Math.round(r0 * 2) % 2 === 0 ? 0.5 : 0), hi = lo + 2, f = detF(r0, c, a, k);
    const A = Math.max(-4, lo), B = Math.min(4, hi);
    return [
      [box([-3.2, 2.9], 2.6, 0.6)],
      [note([0, -2.4], 'curve meets 0', 15)],
      [bracket(A, B)],
      [nudge([A, 0], [A, f(A) > 0 ? 1.1 : -1.1], f(A) > 0 ? '+' : '−'), nudge([B, 0], [B, f(B) > 0 ? 1.1 : -1.1], f(B) > 0 ? '+' : '−'), note([0, -1.8], 'sign flips between', 14)],
    ];
  },
  misconceptions: [{ test: (v, { r0 }) => v === 0 && r0 !== 0, hint: () => [note([0, -1.2], 'not the y-axis', 15)] }],
}));

// det A(x₁) = 0 ⇔ A's columns line up ⇔ a non-zero null vector exists. Column 1 moves linearly with x₁.
interface DetC { v: V2; u1: V2; lam: number; xs: number }
const DCO: V2 = [0, 0], DCV: View = [-6.6, -3.6, 7.0, 3.6], DCG: View = [-6.4, -3.4, 3.6, 3.4];
const dcU = (d: DetC, x: number): V2 => ad(sc(d.v, d.lam), sc(d.u1, x - d.xs));
const dcTicks = (d: DetC) => [-3, -2, -1, 0, 1, 2, 3].filter((x) => inView(ad(DCO, dcU(d, x)), DCG, 0));
// A small change in the coefficients lifts det A(x) a little. A steep crossing barely moves; a flat one slides far.
interface Rdr { rs: number; m: number; rf: number; a: number; eps: number; sg: number }
const rdF = (d: Rdr) => (x: number) => d.a * (x - d.rf) ** 3, rdS = (d: Rdr) => (x: number) => d.m * (x - d.rs);
const rdNew = (d: Rdr) => d.rf + Math.cbrt((-d.sg * d.eps) / d.a);
P.push(defineProbe<Rdr, number>({
  id: 'kinematics.dialytic-elimination/root-drift', concept: 'kinematics.dialytic-elimination', pattern: 'set-value', prompt: 'After the lift, where is the flat root?', difficulty: 4,
  generate: (r) => until(r, (r) => ({ rs: r.pick([-2.5, -2, 2, 2.5]), m: r.sign() * r.pick([2, 3]), rf: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), a: r.sign() * r.pick([0.15, 0.2, 0.3]), eps: r.pick([0.25, 0.35]), sg: r.sign() }),
    (d) => Math.abs(d.rs - d.rf) >= 2.5 && Math.abs(rdNew(d)) <= 3.2 && Math.abs(rdNew(d) - d.rs) >= 1),
  scene: (d) => scene2([-4.4, -2.4, 4.4, 2.6], grid(1, 1), ...clipCurve(rdS(d), -3.6, 3.6, 2.3, 'given', 3), ...clipCurve(rdF(d), -3.6, 3.6, 2.3, 'given', 3),
    txt([d.rs + 1.4 / d.m + 0.7, 1.4], 'steep', 15), txt([d.rf, d.a * d.sg > 0 ? -1.5 : 1.5], 'flat', 15),
    arrow([-4.7, d.sg > 0 ? 1.2 : 1.9], [-4.7, d.sg > 0 ? 1.2 + d.eps * 2 : 1.9 - d.eps * 2], 'accent', undefined, 3), txt([-4.7, 2.3], `both ${d.sg > 0 ? 'up' : 'down'} ${n(d.eps)}`, 14, 'accent')),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.05, display: 'slider' }),
  truth: (d) => cl(rdNew(d)),
  tolerance: 0.15,
  live: (_d, v) => [seg([v, -0.6], [v, 0.6], 'pred', 2.5), dot([v, 0], 'pred', 6)],
  reveal: (d) => {
    const x = rdNew(d), xs = d.rs - (d.sg * d.eps) / d.m, lf = (t: number) => rdF(d)(t) + d.sg * d.eps;
    return [...clipCurve(lf, -3.6, 3.6, 2.3, 'truth', 2), truthPoint(c2([x, 0])), truthText([x, d.a * d.sg > 0 ? 0.6 : -0.6], `moved ${n(Math.abs(x - d.rf))}`, 15),
      truthText([d.rs, d.m * d.sg > 0 ? -0.6 : 0.6], `moved ${n(Math.abs(xs - d.rs), 2)}`, 14)];
  },
  hints: (d) => {
    const xs = d.rs - (d.sg * d.eps) / d.m;
    return [
      [ring([d.rf, 0], 0.4), note([-4.7, 0.7], 'flat crossing', 13)],
      [...clipCurve((t) => rdS(d)(t) + d.sg * d.eps, -3.6, 3.6, 2.3, 'hint', 2), mark([xs, 0]), note([-4.7, 0.1], 'steep: barely moves', 13)],
      [seg([-3.6, -d.sg * d.eps], [3.6, -d.sg * d.eps], 'hint', 1.5, true), note([-4.7, -0.5], `new root: p = ${d.sg > 0 ? '−' : '+'}${n(d.eps)}`, 13)],
      [...clipCurve((t) => rdF(d)(t) + d.sg * d.eps, -3.6, 3.6, 2.3, 'hint', 2), note([-4.7, -1.1], 'flat: slides far', 13)],
    ];
  },
  misconceptions: [
    { test: (v, d) => Math.abs(v - d.rf) < 0.15, hint: () => [note([-4.7, -1.8], 'the root must move', 14)] },
    { test: (v, d) => Math.abs(v - d.rf) <= d.eps + 0.1 && Math.abs(v - rdNew(d)) > 0.3, hint: () => [note([-4.7, -1.8], 'flat: shift grows', 14)] },
    { test: (v, d) => Math.abs(v - (2 * d.rf - rdNew(d))) < 0.2, hint: () => [note([-4.7, -1.8], 'other way', 14)] },
  ],
}));

P.push(defineProbe<DetC, number>({
  id: 'kinematics.dialytic-elimination/det-collapse', concept: 'kinematics.dialytic-elimination', pattern: 'set-value', prompt: 'Which x₁ makes det A vanish?', difficulty: 3,
  generate: (r) => until(r, (r) => {
    const av = r.int(2, 10) * 15 * DEG, au = av + r.sign() * r.int(4, 7) * 15 * DEG;
    return { v: c2(pol(r.pick([2.4, 2.8]), av)), u1: c2(pol(r.pick([1.2, 1.4]), au)), lam: r.pick([-0.6, 0.5, 0.8, 1.1]), xs: r.int(-10, 10) * 0.25 };
  }, (d) => Math.abs(d.xs) >= 0.75 && Math.abs(d.xs) <= 2.5 && [-3, -2, -1, 0, 1, 2, 3].every((x) => Math.abs(x - d.xs) > 1.6 || inView(ad(DCO, dcU(d, x)), DCG, 0.3))
    && inView(ad(DCO, dcU(d, 0)), DCG, 0.4) && inView(ad(DCO, d.v), DCG, 0.4) && inView(ad(DCO, ad(d.v, dcU(d, 0))), DCG, 0) && inView(ad(DCO, sc(d.v, -1)), DCG, 0) && len(dcU(d, 0)) > 1.2),
  scene: (d) => {
    const u0 = dcU(d, 0), ticks = dcTicks(d), tl = (x: number) => ad(DCO, dcU(d, x)), nrm = sc([-d.u1[1], d.u1[0]], 0.2 / len(d.u1));
    const side = (p: V2, q: V2, k: number) => { const m = lerp2(p, q, 0.4), u = df(q, p), w: V2 = [-u[1], u[0]]; return ad(m, sc(w, k / len(w))); };
    return scene2(DCV, grid(1, 0),
      poly([DCO, ad(DCO, u0), ad(DCO, ad(u0, d.v)), ad(DCO, d.v)], 'fixed', true, true, 1),
      seg(tl(ticks[0]!), tl(ticks[ticks.length - 1]!), 'fixed', 1.5, true),
      ...ticks.flatMap((x) => [seg(ad(tl(x), nrm), df(tl(x), nrm), 'fixed', 2), txt(ad(tl(x), sc(nrm, 2.4)), `${x}`, 13, 'fixed')]),
      arrow(DCO, ad(DCO, d.v), 'given', undefined, 3), txt(side(DCO, d.v, -Math.sign((d.v[0] * u0[1] - d.v[1] * u0[0]) || 1) * 0.5), 'col 2', 15),
      arrow(DCO, ad(DCO, u0), 'accent', undefined, 3), txt(side(DCO, u0, Math.sign((d.v[0] * u0[1] - d.v[1] * u0[0]) || 1) * 0.5), 'col 1', 15, 'accent'),
      txt([5.3, 3.0], 'col 1 at x₁ = 0', 14, 'accent'), txt([5.3, 2.4], 'tip slides: ticks = x₁', 13, 'fixed'), txt([5.3, 1.8], 'det A = area', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, display: 'slider' }),
  truth: ({ xs }) => xs,
  tolerance: 0.25,
  reveal: (d) => { const u = dcU(d, d.xs); return [arrow(DCO, ad(DCO, u), 'truth', `x₁ = ${n(d.xs)}`, 4), seg(ad(DCO, sc(d.v, -2)), ad(DCO, sc(d.v, 2)), 'truth', 1.5, true), truthText([5.3, 0.6], 'area 0: det 0', 15), truthText([5.3, 0.0], `col 1 = ${n(d.lam)}·col 2`, 14)]; },
  hints: (d) => {
    const tl = (x: number) => ad(DCO, dcU(d, x)), lo = Math.floor(d.xs), hi = Math.ceil(d.xs === lo ? d.xs + 1 : d.xs);
    return [
      [ring(ad(DCO, d.v), 0.4), ring(ad(DCO, dcU(d, 0)), 0.4)],
      [note([5.3, 1.2], 'flat: cols aligned', 14)],
      [seg(ad(DCO, sc(d.v, -3)), ad(DCO, sc(d.v, 3)), 'hint', 2, true)],
      [ring(tl(lo), 0.3), ring(tl(hi), 0.3), note([5.3, -0.6], 'cross between these', 13)],
    ];
  },
  misconceptions: [{ test: (v) => v === 0, hint: () => [note([5.3, -1.2], 'x₁ = 0 still has area', 13)] }],
}));

// Step 2 of the method: multiply the equations by a monomial until #equations = #monomials (rows = columns).
type Mo = [number, number];
const MO_ALL: Mo[] = [[0, 0], [1, 0], [0, 1], [2, 0], [1, 1], [0, 2]];
const SUPS = ['', '', '²', '³', '⁴'];
const moName = ([i, j]: Mo) => (i === 0 && j === 0 ? '1' : `${i ? `x₂${SUPS[i]}` : ''}${j ? `x₃${SUPS[j]}` : ''}`);
const moKey = (m: Mo) => m[0] * 10 + m[1];
const moSort = (S: Mo[]) => [...S].sort((a, b) => b[0] + b[1] - (a[0] + a[1]) || b[0] - a[0]);
const moTimes = (S: Mo[], m: Mo): Mo[] => S.map((s) => [s[0] + m[0], s[1] + m[1]] as Mo);
const moUnion = (S: Mo[], m: Mo): Mo[] => { const all = [...S, ...moTimes(S, m)], seen = new Set<number>(); return moSort(all.filter((x) => (seen.has(moKey(x)) ? false : (seen.add(moKey(x)), true)))); };
interface Sq { S: Mo[]; rows: number[][]; m: Mo }
const genSqRows = (r: Rng, S: Mo[]): number[][] => until(r, (r) => Array.from({ length: 3 }, () => r.shuffle(S.map((_, j) => j)).slice(0, r.int(2, S.length)).sort((a, b) => a - b)),
  (rows) => new Set(rows.flat()).size === S.length);
const SQX0 = -3.4, SQW = 1.35, SQY = 2.7;
const sqCol = (j: number) => SQX0 + j * SQW;
const sqRowY = (i: number) => SQY - 0.95 - i * 0.78;
const sqGrid = (S: Mo[], rows: number[][], role: R2 = 'given'): El2[] => [
  ...S.map((s, j) => txt([sqCol(j), SQY], moName(s), 17, role)),
  ...rows.map((_, i) => txt([SQX0 - 1.25, sqRowY(i)], `f${sub_(i + 1)}`, 17, role)),
  seg([SQX0 - 0.7, SQY - 0.45], [sqCol(S.length - 1) + 0.7, SQY - 0.45], 'fixed', 1.5),
  ...rows.flatMap((cols, i) => S.map((_, j) => cols.includes(j)
    ? poly([[sqCol(j) - 0.24, sqRowY(i) - 0.24], [sqCol(j) + 0.24, sqRowY(i) - 0.24], [sqCol(j) + 0.24, sqRowY(i) + 0.24], [sqCol(j) - 0.24, sqRowY(i) + 0.24]], role, true, true, 1.5)
    : dot([sqCol(j), sqRowY(i)], 'fixed', 3))),
];
const SQM: Record<string, Mo> = { 'x₂': [1, 0], 'x₃': [0, 1] };
P.push(defineProbe<Sq, number>({
  id: 'kinematics.dialytic-elimination/square-up', concept: 'kinematics.dialytic-elimination', pattern: 'count', prompt: 'Multiply every row. How many columns now?', difficulty: 3,
  promptFor: ({ m }) => `Rows × ${moName(m)}: how many columns now?`,
  generate: (r) => {
    const S = moSort(r.shuffle([...MO_ALL]).slice(0, r.pick([4, 4, 5]))), m = r.pick([SQM['x₂']!, SQM['x₃']!]);
    return { S, rows: genSqRows(r, S), m };
  },
  scene: ({ S, rows, m }) => scene2([-7.4, -3.6, 7.4, 3.6], ...sqGrid(S, rows),
    txt([5.0, 2.7], `${rows.length} rows · ${S.length} columns`, 15, 'fixed'),
    txt([5.0, 1.6], `append ${moName(m)}·f₁ … ${moName(m)}·f₃`, 15, 'accent'), txt([5.0, 1.0], 'x₁ in coefficients', 13, 'fixed')),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ S, m }) => moUnion(S, m).length,
  reveal: ({ S, m }) => { const U = moUnion(S, m), had = new Set(S.map(moKey)); return [
    ...U.map((u, j) => txt([(j - (U.length - 1) / 2) * 1.45, -2.4], moName(u), 16, had.has(moKey(u)) ? 'given' : 'truth')),
    truthText([0, -3.1], U.length === 6 ? 'square: 6 × 6' : `${U.length} columns, 6 rows`, 16)]; },
  hints: ({ S, m }) => {
    const T = moTimes(S, m), had = new Set(S.map(moKey)), rep = T.filter((t) => had.has(moKey(t)));
    return [
      [box([sqCol((S.length - 1) / 2), SQY], S.length * SQW + 0.3, 0.7), note([5.0, -0.4], 'one column each', 14)],
      [note([5.0, -1.0], `${moName(S[0]!)} × ${moName(m)} = ${moName(T[0]!)}`, 15)],
      [...T.map((t, j) => note([sqCol(j), -0.6], moName(t), 16)), note([SQX0 - 1.25, -0.6], `× ${moName(m)}`, 16)],
      [...T.flatMap((t, j) => (had.has(moKey(t)) ? [ring([sqCol(j), -0.6], 0.42)] : [])), note([5.0, -1.6], `repeats: ${rep.length}`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, { S }) => v === 2 * S.length, hint: () => [note([5.0, -2.3], 'shared monomials count once', 14)] },
    { test: (v, { S }) => v === S.length, hint: () => [note([5.0, -2.3], 'new monomials appear', 14)] },
  ],
}));

const WMS: Mo[][] = [[[0, 0], [1, 0], [0, 1], [2, 0]], [[0, 0], [1, 0], [0, 1], [0, 2]], [[0, 0], [1, 0], [2, 0], [1, 1]], [[0, 0], [1, 0], [2, 0], [0, 2]],
  [[0, 0], [0, 1], [2, 0], [0, 2]], [[0, 0], [0, 1], [1, 1], [0, 2]], [[1, 0], [0, 1], [2, 0], [1, 1]], [[1, 0], [0, 1], [1, 1], [0, 2]]];
type WmCard = 'x₂' | 'x₃' | 'x₂²' | 'x₂x₃' | 'x₃²' | 'x₁';
const WM_M: Record<Exclude<WmCard, 'x₁'>, Mo> = { 'x₂': [1, 0], 'x₃': [0, 1], 'x₂²': [2, 0], 'x₂x₃': [1, 1], 'x₃²': [0, 2] };
const wmCols = (S: Mo[], c: WmCard) => (c === 'x₁' ? S.length : moUnion(S, WM_M[c]).length);
interface Wm { S: Mo[]; rows: number[][]; cards: WmCard[] }
P.push(defineProbe<Wm, number>({
  id: 'kinematics.dialytic-elimination/which-multiplier', concept: 'kinematics.dialytic-elimination', pattern: 'pick-picture', prompt: 'Which multiplier makes the system square?', difficulty: 3,
  generate: (r) => {
    const S = moSort(r.pick(WMS)), rows = genSqRows(r, S);
    return { S, rows, cards: r.shuffle(['x₂', 'x₃', r.pick(['x₂²', 'x₂x₃', 'x₃²'] as WmCard[]), 'x₁'] as WmCard[]) };
  },
  scene: ({ S, rows }) => scene2([-7.4, -3.6, 7.4, 3.6], ...sqGrid(S, rows), txt([5.0, 2.7], `${rows.length} rows · ${S.length} columns`, 15, 'fixed'),
    txt([5.0, 1.6], 'append f · multiplier', 14, 'accent'), txt([5.0, 1.0], 'x₁ in coefficients', 13, 'fixed')),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map((c) => textCard(`× ${c}`, 34)) }),
  truth: ({ S, cards }) => cards.findIndex((c) => c !== 'x₁' && wmCols(S, c) === 6),
  reveal: ({ S }) => { const m = WM_M[wmCols(S, 'x₂') === 6 ? 'x₂' : 'x₃'], T = moTimes(S, m), had = new Set(S.map(moKey)); return [
    ...T.map((t, j) => txt([sqCol(j), -0.6], moName(t), 16, had.has(moKey(t)) ? 'given' : 'truth')), truthText([0, -2.2], '6 rows, 6 columns', 17)]; },
  hints: ({ S, cards }) => {
    const wrong = cards.find((c) => c !== 'x₁' && wmCols(S, c) !== 6)! as Exclude<WmCard, 'x₁'>, T = moTimes(S, WM_M[wrong]), had = new Set(S.map(moKey));
    return [
      [box([sqCol((S.length - 1) / 2), SQY], S.length * SQW + 0.3, 0.7)],
      [note([5.0, -0.2], 'rows double: 6', 15)],
      [note([5.0, -0.8], 'need 2 new columns', 15)],
      [...T.map((t, j) => note([sqCol(j), -1.4], moName(t), 15)), ...T.flatMap((t, j) => (had.has(moKey(t)) ? [] : [ring([sqCol(j), -1.4], 0.42)])),
        note([5.0, -1.4], `× ${wrong}: ${T.filter((t) => !had.has(moKey(t))).length} new`, 14)],
    ];
  },
  misconceptions: [
    { test: (c, { cards }) => cards[c] === 'x₁', hint: () => [note([5.0, -2.4], 'x₁ lives in coefficients', 14)] },
    { test: (c, { S, cards }) => cards[c] !== 'x₁' && wmCols(S, cards[c]!) > 6, hint: () => [note([5.0, -2.4], 'too many new columns', 14)] },
  ],
}));

/** Rows of the null-vector panel: one world-y per monomial, so labels, entries and hint boxes line up. */
const NV_Y = [2.6, 1.6, 0.6, -0.4], NV_M = ['x₂x₃', 'x₂', 'x₃', '1'];
const nvBracket = (x: number, open: boolean): El2[] => {
  const t = open ? 0.18 : -0.18, y0 = NV_Y[0]! + 0.45, y1 = NV_Y[3]! - 0.45;
  return [seg([x, y0], [x, y1], 'given', 2), seg([x, y0], [x + t, y0], 'given', 2), seg([x, y1], [x + t, y1], 'given', 2)];
};
P.push(defineProbe<{ x2: number; x3: number; s: number }, V2>({
  id: 'kinematics.dialytic-elimination/read-null-vector', concept: 'kinematics.dialytic-elimination', pattern: 'place-point', prompt: 'Read x₂, x₃ off the null vector.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ x2: r.pick([-3, -2, -1, 1, 2, 3]), x3: r.pick([-3, -2, -1, 1, 2, 3]), s: r.pick([2, 3, -2, 4, -3]) }), ({ x2, x3 }) => x2 !== x3),
  scene: ({ x2, x3, s }) => scene2([-9.6, -4.4, 4.6, 4.4], grid(1, 0), poly([[-9.4, -3.4], [-4.4, -3.4], [-4.4, 3.8], [-9.4, 3.8]], 'fixed', true, true, 1),
    ...[-4, -3, -2, -1, 1, 2, 3, 4].flatMap((k) => [txt([k, -0.3], n(k), 12, 'fixed'), txt([-0.3, k], n(k), 12, 'fixed')]),
    txt([-6.9, 3.4], 'null vector', 16),
    ...NV_M.map((m, i) => txt([-8.5, NV_Y[i]!], m, 18, 'fixed')),
    ...nvBracket(-7.4, true), ...nvBracket(-5.8, false),
    ...[s * x2 * x3, s * x2, s * x3, s].map((v, i) => txt([-6.6, NV_Y[i]!], n(v), 20)),
    txt([4.35, 0.35], 'x₂', 18), txt([0.45, 4.1], 'x₃', 18)),
  widget: () => ({ k: 'point', start: [-1.5, -2.5], snap: 0.5 }),
  truth: ({ x2, x3 }) => [x2, x3],
  tolerance: 0.3,
  reveal: ({ x2, x3 }) => [truthPoint([x2, x3], `(${n(x2)}, ${n(x3)})`),
    ...[x2 * x3, x2, x3, 1].map((v, i) => truthText([-5.0, NV_Y[i]!], n(v), 18)), truthText([-6.9, -2.3], 'last entry = 1', 15)],
  hints: ({ x2, s }) => [
    [box([-7.3, NV_Y[3]!], 3.4, 0.7)],
    [note([-6.9, -1.6], 'make last = 1', 14)],
    NV_Y.map((y) => note([-5.0, y], `÷ ${n(s)}`, 15)),
    [note([-5.0, NV_Y[1]! + 0.45], `→ ${n(x2)}`, 14), mark([x2, 0], 'x₂')],
  ],
  misconceptions: [
    { test: (p, { x2, x3, s }) => d2(p, [s * x2, s * x3]) < 0.3, hint: () => [note([-6.9, -2.8], 'divide by last', 14)] },
    { test: (p, { x2, x3 }) => d2(p, [x3, x2]) < 0.3, hint: () => [note([2, -3.2], 'x₂ goes across', 14)] },
    { test: (p, { x2, x3 }) => d2(p, [x2 * x3, x2]) < 0.3 || d2(p, [x2 * x3, x3]) < 0.3, hint: () => [note([-6.9, -2.8], 'x₂x₃ is a product', 14)] },
  ],
}));

// ═════════════ kinematics.general-6r-ik ═════════════
const G6: V2[] = [[0, 0], [0, 1.6], [1.3, 2.7], [2.9, 2.4], [3.7, 3.3], [4.9, 3.0], [5.6, 2.0]];
const g6Arm = (o: V2 = [0, 0], s = 1, role: R2 = 'given'): El2[] => {
  const p = G6.map((q) => ad(o, sc(q, s)));
  const dirs = [90, 0, 60, 150, 20, 110].map((d) => d * DEG);
  return [armEl(p, role, 12 * Math.min(1, s + 0.2)), ...p.slice(0, 6).map((q, i) => seg(ad(q, pol(-0.4 * s, dirs[i]!)), ad(q, pol(0.4 * s, dirs[i]!)), 'accent', 2))];
};
// The whole recipe, from splitting the chain to the last joint; each instance shows five of these steps.
const G6_ALL = ['move 3 across', 'equate cols 3, 4', 'form 14 equations', 'solve 8 products', 'tan(θ/2) swap', 'multiply by x₄', 'take det',
  'roots → x₃', 'null vector → x₄x₅', 'linear solve θ₁θ₂', 'θ₆ by SP1'];
const G6V: View = [-5.5, -0.8, 14, 4.6];
P.push(defineProbe<{ steps: number[]; shown: number[] }, number[]>({
  id: 'kinematics.general-6r-ik/order-steps', concept: 'kinematics.general-6r-ik', pattern: 'order-steps', prompt: 'Order these steps of the 6R inverse.', difficulty: 4,
  generate: (r) => {
    const steps = r.shuffle(G6_ALL.map((_, i) => i)).slice(0, 5).sort((x, y) => x - y);
    return { steps, shown: scramble(r, 5) };
  },
  scene: () => scene2(G6V, ...g6Arm([4, 0], 1), txt([-1.4, 3.8], 'A₁A₂A₃A₄A₅A₆ = g', 22), txt([-1.4, 2.9], 'no axes meet', 15, 'fixed'), txt([-1.4, 0.6], 'goal: all six θ', 15, 'fixed')),
  widget: ({ steps, shown }) => ({ k: 'order', tiles: shown.map((k) => G6_ALL[steps[k]!]!) }),
  truth: ({ shown }) => [0, 1, 2, 3, 4].map((k) => shown.indexOf(k)),
  reveal: ({ steps }) => steps.map((st, j) => truthText([12.0, 3.9 - 0.65 * j], `${j + 1}. ${G6_ALL[st]}`, 14)),
  hints: ({ steps }) => {
    const g = G6.map((q) => ad([4, 0], q)), cut = (i: number): El2 => { const c = lerp2(g[i]!, g[i + 1]!, 0.78), u = rot(PI / 2, sc(df(g[i + 1]!, g[i]!), 0.55 / d2(g[i]!, g[i + 1]!))); return seg(df(c, u), ad(c, u), 'hint', 3); };
    return [
      [box([-1.4, 3.8], 5.4, 0.8)],
      [cut(1), cut(4), note([-1.4, 1.9], 'split, then eliminate', 14)],
      [note([-1.4, 1.3], 'det: one unknown left', 14), note([4.8, -0.4], 'then back up', 14)],
      [note([-1.4, -0.2], `first: ${G6_ALL[steps[0]!]}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { steps, shown }) => steps.includes(6) && steps.some((st) => st > 6) && steps[shown[p[p.length - 1]!]!] === 6, hint: () => [note([4.8, 4.3], 'roots come after det', 14)] },
    { test: (p, { steps, shown }) => steps[0] === 0 && steps[shown[p[0]!]!] !== 0, hint: () => [note([4.8, 4.3], 'first: split chain', 14)] },
  ],
}));

// Each DH link factor is degree 1 in its angle (cos, sin); moving factors across as inverses splits the degree.
const SDV: View = [-1.0, -2.4, 9.0, 2.6];
const sdDeg = (known: readonly number[], a: number, b: number) => {
  const unk = (i: number) => (known.includes(i) ? 0 : 1);
  let keep = 0, moved = 0;
  for (let i = 0; i < 6; i++) (i >= a && i < b ? (keep += unk(i)) : (moved += unk(i)));
  return { keep, moved };
};
const sdBest = (known: readonly number[]) => Math.ceil((6 - known.length) / 2);
/** A valid kept run, the middle one where possible (the book keeps A₃A₄A₅). */
const sdTruth = (known: readonly number[]): [number, number] => {
  const runs: [number, number][] = [];
  for (let a = 0; a < 6; a++) for (let b = a + 1; b <= 6; b++) runs.push([a, b]);
  runs.sort((x, y) => Math.abs(x[0] + x[1] - 7) - Math.abs(y[0] + y[1] - 7) || (x[1] - x[0]) - (y[1] - y[0]));
  return runs.find((r) => sdOk(r, known)) ?? [2, 5];
};
const sdOk = (p: readonly number[], known: readonly number[]) => {
  const a = Math.round(p[0]!), b = Math.round(p[1]!);
  if (Math.abs(p[0]! - a) > 0.01 || Math.abs(p[1]! - b) > 0.01 || b <= a || a < 0 || b > 6) return false;
  const { keep, moved } = sdDeg(known, a, b);
  return Math.max(keep, moved) === sdBest(known);
};
P.push(defineProbe<{ known: number[] }, [number, number]>({
  id: 'kinematics.general-6r-ik/split-degree', concept: 'kinematics.general-6r-ik', pattern: 'mark-interval', prompt: 'Mark kept links: lowest degree both sides.', difficulty: 3,
  generate: (r) => ({ known: r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, r.pick([0, 0, 1, 1, 2])).sort((x, y) => x - y) }),
  scene: ({ known }) => scene2(SDV,
    ...[0, 1, 2, 3, 4, 5].flatMap((i): El2[] => { const k = known.includes(i); return [
      { ...poly([[i + 0.06, 0.25], [i + 0.94, 0.25], [i + 0.94, 1.35], [i + 0.06, 1.35]], k ? 'fixed' : 'given', true, false, 2) },
      txt([i + 0.5, 1.0], `A${'₁₂₃₄₅₆'[i]}`, 17, k ? 'fixed' : 'given'), txt([i + 0.5, 0.55], k ? 'known' : 'deg 1', 12, k ? 'fixed' : 'accent')]; }),
    txt([6.5, 0.8], '=', 22), poly([[6.9, 0.25], [7.8, 0.25], [7.8, 1.35], [6.9, 1.35]], 'fixed', true, false, 2), txt([7.35, 1.0], 'g', 17, 'fixed'), txt([7.35, 0.55], 'deg 0', 12, 'fixed'),
    txt([3, 2.15], 'mark kept run', 14, 'fixed')),
  widget: () => ({ k: 'interval', min: 0, max: 6, step: 1 }),
  live: ({ known }, p) => {
    const a = Math.round(p[0]!), b = Math.round(p[1]!), { keep, moved } = sdDeg(known, a, b);
    return [txt([1.5, -1.6], `kept: deg ${keep}`, 15, 'given'), txt([5.2, -1.6], `moved: deg ${moved}`, 15, 'given')];
  },
  truth: ({ known }) => sdTruth(known),
  judge: (p, { known }) => { const ok = sdOk(p, known); return { ok, err: ok ? 0 : 1 }; },
  reveal: ({ known }) => { const [a, b] = sdTruth(known);
    return [{ k: 'interval', a, b, y: 0, role: 'truth' }, truthText([3, -1.0], `each side ≤ ${sdBest(known)}`, 16),
      ...[0, 1, 2, 3, 4, 5].filter((i) => i < a || i >= b).map((i) => truthText([i + 0.5, 1.65], 'moved ⁻¹', 12))]; },
  hints: ({ known }) => { const u = 6 - known.length; return [
    [...[0, 1, 2, 3, 4, 5].filter((i) => !known.includes(i)).map((i) => ring([i + 0.5, 0.55], 0.22)), note([3, 2.15], 'each θ: degree 1', 14)],
    [note([1.0, -2.1], 'peel off ends', 14), nudge([0.5, 1.7], [-0.4, 1.7]), nudge([5.5, 1.7], [6.4, 1.7])],
    [note([5.6, -2.1], `${u} unknowns: halve`, 14)],
    [note([3, -1.0], `each side ≤ ${sdBest(known)}`, 15)],
  ]; },
  misconceptions: [
    { test: (p, { known }) => { const { moved } = sdDeg(known, Math.round(p[0]!), Math.round(p[1]!)); return moved === 0; }, hint: () => [note([3, -2.1], 'move some across', 14)] },
    { test: (p, { known }) => { const { keep, moved } = sdDeg(known, Math.round(p[0]!), Math.round(p[1]!)); return moved > 0 && keep > 0 && Math.max(keep, moved) > sdBest(known); }, hint: () => [note([3, -2.1], 'one side too high', 14)] },
  ],
}));

// Each vector equation is three scalar equations; a dot product is one.
type G6Eq = 'l' | 'p' | 'pp' | 'pl' | 'pxl' | 'mix';
const G6EQ: Record<G6Eq, { s: string; n: number }> = {
  l: { s: 'ℓ', n: 3 }, p: { s: 'p', n: 3 }, pp: { s: 'p · p', n: 1 }, pl: { s: 'p · ℓ', n: 1 }, pxl: { s: 'p × ℓ', n: 3 }, mix: { s: '(p·p)ℓ − 2(p·ℓ)p', n: 3 },
};
const CEV: View = [-3.4, -2.6, 13.4, 4.0];
const ceX = (i: number, k: number) => 1.0 + (11.6 * (i + 0.5)) / k;
P.push(defineProbe<{ eqs: G6Eq[] }, number>({
  id: 'kinematics.general-6r-ik/count-equations', concept: 'kinematics.general-6r-ik', pattern: 'count', prompt: 'How many scalar equations do these cards give?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ eqs: r.shuffle(['l', 'p', 'pp', 'pl', 'pxl', 'mix'] as G6Eq[]).slice(0, r.int(3, 6)) }),
    ({ eqs }) => eqs.some((e) => G6EQ[e].n === 1) && eqs.some((e) => G6EQ[e].n === 3)),
  scene: ({ eqs }) => scene2(CEV,
    arrow([-2.8, -0.4], [-1.0, 1.0], 'given', 'p', 3), arrow([-2.8, -0.4], [-0.6, -1.2], 'given', 'ℓ', 3), dot([-2.8, -0.4], 'given', 5),
    ...eqs.flatMap((e, i): El2[] => { const x = ceX(i, eqs.length), w = Math.min(2.0, 11.6 / eqs.length - 0.2);
      return [poly([[x - w / 2, 1.2], [x + w / 2, 1.2], [x + w / 2, 2.4], [x - w / 2, 2.4]], 'given', true, false, 2), txt([x, 1.8], G6EQ[e].s, e === 'mix' ? 13 : 19)]; }),
    txt([5, 3.55], 'one equation each', 14, 'fixed')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ eqs }) => eqs.reduce((t, e) => t + G6EQ[e].n, 0),
  reveal: ({ eqs }) => [...eqs.map((e, i) => truthText([ceX(i, eqs.length), 0.6], `${G6EQ[e].n}`, 20)), truthText([5, -1.7], `${eqs.map((e) => G6EQ[e].n).join(' + ')} = ${eqs.reduce((t, e) => t + G6EQ[e].n, 0)}`, 18)],
  hints: ({ eqs }) => { const nv = eqs.filter((e) => G6EQ[e].n === 3).length, ns = eqs.length - nv; return [
    [box([ceX(0, eqs.length), 1.8], Math.min(2.0, 11.6 / eqs.length - 0.2) + 0.3, 1.5)],
    eqs.map((e, i) => (G6EQ[e].n === 3 ? arrow([ceX(i, eqs.length) - 0.4, 0.2], [ceX(i, eqs.length) + 0.4, 0.8], 'hint') : dot([ceX(i, eqs.length), 0.5], 'hint', 6))),
    [note([5, -0.8], `arrows ${nv}, dots ${ns}`, 15)],
    [note([5, -1.4], `arrow: x, y, z`, 15)],
  ]; },
  misconceptions: [
    { test: (v, { eqs }) => v === eqs.length, hint: () => [note([5, -2.2], 'vectors give three each', 14)] },
    { test: (v, { eqs }) => v === 3 * eqs.length, hint: () => [note([5, -2.2], 'a dot product: one', 14)] },
  ],
}));

// With rank r, r of the equations solve the r product unknowns; the rest are what is left.
const ELV: View = [-6.0, -1.0, 9.0, 7.2];
P.push(defineProbe<{ N: number; r: number }, number>({
  id: 'kinematics.general-6r-ik/equations-left', concept: 'kinematics.general-6r-ik', pattern: 'count', prompt: 'Equations left after solving for the products?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ N: r.int(10, 16), r: r.int(5, 9) }), ({ N, r: k }) => N - k >= 3),
  scene: ({ N, r }) => {
    const h = 6.0 / N, rows: El2[] = [];
    for (let i = 0; i < N; i++) {
      const y = 6.2 - (i + 0.5) * h;
      rows.push(seg([-1.5, y], [-1.5 + 0.42 * r, y], 'accent', Math.max(3, 70 / N)), seg([-1.3 + 0.42 * r, y], [-1.3 + 0.42 * r + 2.2, y], 'given', Math.max(3, 70 / N)));
    }
    return scene2(ELV, ...rows, txt([-1.5 + 0.21 * r, 6.7], `${r} products`, 14, 'accent'), txt([-0.2 + 0.42 * r + 1.1, 6.7], 'the rest', 14),
      txt([-3.9, 3.4], `${N} equations`, 17), txt([-3.9, 2.6], `rank ${r}`, 17, 'accent'), txt([6.6, 4.5], 'solve products,', 14, 'fixed'), txt([6.6, 3.9], 'substitute', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 16, start: 0 }),
  truth: ({ N, r }) => N - r,
  reveal: ({ N, r }) => { const h = 6.0 / N; return [{ k: 'polyline', closed: true, fill: true, role: 'truth', width: 2, opacity: 0.25, pts: [[-1.8, 6.2 - r * h], [-0.9 + 0.42 * r + 2.2, 6.2 - r * h], [-0.9 + 0.42 * r + 2.2, 0.2], [-1.8, 0.2]] } as El2,
    truthText([6.6, 2.6], `${N} − ${r} = ${N - r}`, 20)]; },
  hints: ({ N, r }) => { const h = 6.0 / N; return [
    [box([-3.9, 2.6], 2.0, 0.7)],
    [note([6.6, 3.2], `${r} unknowns`, 14)],
    [{ k: 'polyline', closed: true, fill: true, role: 'hint', width: 2, opacity: 0.25, pts: [[-1.8, 6.2], [-0.9 + 0.42 * r + 2.2, 6.2], [-0.9 + 0.42 * r + 2.2, 6.2 - r * h], [-1.8, 6.2 - r * h]] } as El2, note([6.6, 2.6], `${r} rows used`, 14)],
    [note([6.6, 2.0], 'count the unshaded', 14)],
  ]; },
  misconceptions: [
    { test: (v, { N, r }) => v === N && v !== N - r, hint: () => [note([6.6, 1.2], 'solving uses rows', 14)] },
    { test: (v, { N, r }) => v === r && v !== N - r, hint: () => [note([6.6, 1.2], 'count what is left', 14)] },
  ],
}));

const rootsF = (rs: readonly number[]) => (t: number) => { const p = rs.reduce((a, r0) => a * (t - r0), 1); return Math.sign(p) * Math.abs(p) ** (1 / rs.length) * 1.5; };
/** The root curve with dips: near each d the curve is squeezed toward the axis (to height ±0.3) but never crosses it. */
const dipF = (rs: readonly number[], dips: readonly number[]) => {
  const f = rootsF(rs), depth = dips.map((d) => Math.min(1, 0.3 / Math.abs(f(d))));
  return (t: number) => dips.reduce((y, d, j) => y * (1 - (1 - depth[j]!) * Math.exp(-(((t - d) / 0.2) ** 2))), f(t));
};
const CP_SLOTS = Array.from({ length: 11 }, (_, i) => -2.5 + 0.5 * i);
P.push(defineProbe<{ rs: number[]; dips: number[] }, number>({
  id: 'kinematics.general-6r-ik/count-poses', concept: 'kinematics.general-6r-ik', pattern: 'count', prompt: 'How many arm poses does this give?', difficulty: 3,
  generate: (r) => {
    const k = r.pick([2, 4, 6, 8]);
    return until(r, (r) => {
      const idx = r.shuffle(CP_SLOTS.map((_, i) => i)).slice(0, k).sort((a, b) => a - b);
      const rs = idx.map((i) => cl(CP_SLOTS[i]! + r.uniform(-0.1, 0.1)));
      // dips sit on free slots, at least one slot away from every root, where the curve is tall enough to squeeze
      const free = CP_SLOTS.filter((x, i) => idx.every((j) => Math.abs(i - j) >= 2) && Math.abs(rootsF(rs)(x)) > 0.6);
      return { rs, dips: r.shuffle(free).slice(0, Math.min(free.length, r.pick([1, 2]))).sort((a, b) => a - b) };
    }, ({ dips }) => dips.length >= 1);
  },
  scene: ({ rs, dips }) => scene2([-3.6, -2.6, 3.6, 3], { k: 'numberline', from: -3, to: 3, step: 0.5, role: 'fixed', labels: false },
    { k: 'curve', f: dipF(rs, dips), from: -3.2, to: 3.2, role: 'given', width: 3 }, txt([-2.3, 2.6], 'p(t), degree 16', 17), txt([2.0, 2.6], 't = tan(θ/2)', 15, 'fixed')),
  widget: () => ({ k: 'count', max: 16, start: 0 }),
  truth: ({ rs }) => rs.length,
  reveal: ({ rs, dips }) => [...rs.map((x) => truthPoint([x, 0])), ...dips.map((d) => truthText([d, dipF(rs, dips)(d) > 0 ? -0.45 : 0.45], 'no root', 14)), truthText([0, -2.1], `${rs.length} crossings: ${rs.length} poses`, 18)],
  hints: ({ rs, dips }) => [
    [ring([rs[0]!, 0], 0.3), note([0, -1.6], 'crossing = real root', 15)],
    [note([0, -2.2], 'each root: pose', 15)],
    [...dips.map((d) => ring([d, dipF(rs, dips)(d) / 2], 0.32)), ...dips.map((d) => note([d, dipF(rs, dips)(d) > 0 ? -0.5 : 0.5], 'no crossing', 13))],
    [...rs.filter((x) => x < 0).map((x) => mark([x, 0])), note([-1.6, 1.9], `left half: ${rs.filter((x) => x < 0).length}`, 15)],
  ],
  misconceptions: [
    { test: (v) => v === 16, hint: () => [note([1.2, 1.9], 'real roots only', 15)] },
    { test: (v, { rs, dips }) => v === rs.length + dips.length, hint: () => [note([1.2, 1.9], 'a dip is no root', 15)] },
    { test: (v, { rs }) => v === rs.length / 2, hint: () => [note([1.2, 1.9], 'count every crossing', 15)] },
  ],
}));

type Ax = 'x' | 'y' | 'z';
const AXV: Record<Ax, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
/** A camera that sees the turning axis nearly side-on, chosen from a few yaws and pitches. */
const fcCam = (w: V3, cols: readonly V3[]) => {
  const views = [0.4, 0.8, 1.1].flatMap((p) => [-0.8, -0.4, -1.2, 0, -1.6, 0.4, -2.0, 0.8, -2.4, 1.2, 1.6, 2.0].map((y) => [y, p] as const));
  const dotC = ([y, p]: readonly [number, number], a: V3) => Math.abs(a[0] * Math.cos(p) * Math.cos(y) + a[1] * Math.cos(p) * Math.sin(y) + a[2] * Math.sin(p));
  // the turning axis about 65° off the line of sight (long on screen, yet the other two arrows do not fold onto one line),
  // and no frame arrow pointing at the viewer
  const score = (v: readonly [number, number]) => Math.abs(dotC(v, w) - 0.42) + 2 * Math.max(0, Math.max(...cols.map((a) => dotC(v, a))) - 0.8);
  const best = views.reduce((b, v) => (score(v) < score(b) - 0.05 ? v : b), views[0]!);
  return cam(4.6, [0.4, 0.3, 1.0], best[0], best[1]);
};
const axR = (ax: Ax, a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
P.push(defineProbe<{ ax: Ax; yaw: number }, number[]>({
  id: 'kinematics.general-6r-ik/free-columns', concept: 'kinematics.general-6r-ik', pattern: 'pick-picture', prompt: 'θ₆ turns the frame. Pick what stays fixed.', difficulty: 3,
  generate: (r) => ({ ax: r.pick(['x', 'y', 'z'] as Ax[]), yaw: r.pick([20, 35, -25]) }),
  scene: ({ ax, yaw }) => {
    const R0 = mul(rotZ(yaw * DEG), rotX(-20 * DEG)), o: V3 = [0.4, 0.3, 1.0], g = homog(R0, o), w = v3(mulV(R0, AXV[ax]));
    const perp = v3(mulV(R0, ax === 'z' ? AXV.x : AXV.z));
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g, role: 'given', len: 1.0, label: 'tool' },
      { k: 'axis3', point: o, dir: w, length: 3.4, role: 'accent' },
      { k: 'path3', pts: Array.from({ length: 17 }, (_, i) => turn3(o, w, (1.5 * PI * i) / 16, ad3(o, ad3(sc3(w, 0.9), sc3(perp, 0.35))))), role: 'accent' },
      t3(ad3(o, sc3(w, 1.55)), 'θ₆ axis', 'accent'),
      ...(['x', 'y', 'z'] as Ax[]).map((a) => t3(ad3(o, sc3(mulV(R0, AXV[a]), 1.18)), a)),
    ], fcCam(w, (['x', 'y', 'z'] as Ax[]).map((a) => v3(mulV(R0, AXV[a])))));
  },
  widget: () => ({ k: 'pick', options: ['x column', 'y column', 'z column', 'position'].map((s) => textCard(s, 26)) }),
  truth: ({ ax }) => [ax === 'x' ? 0 : ax === 'y' ? 1 : 2, 3],
  reveal: ({ ax, yaw }) => { const R0 = mul(rotZ(yaw * DEG), rotX(-20 * DEG)), o: V3 = [0.4, 0.3, 1.0]; return [{ k: 'arrow3', from: o, to: ad3(o, sc3(mulV(R0, AXV[ax]), 1.0)), role: 'truth', width: 4 }, pt3(o, 'truth', 0.1, 'origin stays')]; },
  hints: ({ ax, yaw }) => {
    const R0 = mul(rotZ(yaw * DEG), rotX(-20 * DEG)), o: V3 = [0.4, 0.3, 1.0];
    return [
      [ring3(ad3(o, sc3(mulV(R0, AXV[ax]), 1.0)), 0.18)],
      [note3([0.4, 0.3, 2.6], `turns about own ${ax}`)],
      [note3([0.4, 0.3, 2.3], 'axis stays put')],
      [{ k: 'frame3', g: homog(mul(R0, axR(ax, 50 * DEG)), o), role: 'hint', len: 0.8 }],
    ];
  },
  misconceptions: [{ test: (p) => !p.includes(3), hint: () => [note3([0.4, 0.3, 2.0], 'origin moves?')] }],
}));

// ═════════════ kinematics.ik-sixteen-bound ═════════════
type ArmT = 'g6' | 'elbow' | 'scara' | 'two';
const ARM_MAX: Record<ArmT, number> = { g6: 16, elbow: 8, scara: 2, two: 2 };
const ARM_NAME: Record<ArmT, string> = { g6: 'general 6R', elbow: 'elbow arm', scara: 'SCARA', two: '2-link arm' };
const wristAxes = (W: V2, s: number, apart: boolean): El2[] => (apart
  ? [seg(ad(W, [-0.5 * s, 0.25 * s]), ad(W, [0.5 * s, 0.25 * s]), 'accent', 2), seg(ad(W, [0.3 * s, -0.55 * s]), ad(W, [0.3 * s, 0.45 * s]), 'accent', 2), seg(ad(W, [-0.5 * s, -0.6 * s]), ad(W, [0.2 * s, 0.1 * s]), 'accent', 2)]
  : [seg(ad(W, [-0.55 * s, 0]), ad(W, [0.55 * s, 0]), 'accent', 2), seg(ad(W, [0, -0.55 * s]), ad(W, [0, 0.55 * s]), 'accent', 2), seg(ad(W, [-0.4 * s, -0.4 * s]), ad(W, [0.4 * s, 0.4 * s]), 'accent', 2)]);
const armPic = (t: ArmT, o: V2, s: number): El2[] => {
  if (t === 'g6') return g6Arm(o, s * 0.85);
  if (t === 'elbow') return [armEl(SIX.map((p) => ad(o, sc(p, s * 0.85))), 'given', 12 * s), ...wristAxes(ad(o, sc(SIX[4]!, s * 0.85)), s * 0.85, false)];
  if (t === 'scara') { const a = ad(o, [0, 0]); return [poly([[a[0] - 0.4 * s, a[1]], [a[0] + 0.4 * s, a[1]], [a[0] + 0.4 * s, a[1] + 3 * s], [a[0] - 0.4 * s, a[1] + 3 * s]], 'fixed', true, true, 2), seg(ad(a, [0, 3 * s]), ad(a, [2.4 * s, 3 * s]), 'given', 11 * s), seg(ad(a, [2.4 * s, 3 * s]), ad(a, [4.6 * s, 3 * s]), 'given', 9 * s), dot(ad(a, [0, 3 * s]), 'given', 5), dot(ad(a, [2.4 * s, 3 * s]), 'given', 5), seg(ad(a, [4.6 * s, 3.5 * s]), ad(a, [4.6 * s, 1.6 * s]), 'given', 6 * s)]; }
  return [armEl([o, ad(o, sc([1.6, 2.4], s)), ad(o, sc([4.4, 2.0], s))], 'given', 13 * s)];
};
/** Why the bound: a branch tree (each step's two ways multiply) or, for a general arm, a degree-16 polynomial's roots. */
const whyMax = (t: ArmT): El2[] => {
  if (t === 'g6') {
    const f = (x: number) => 1.5 + 0.9 * Math.sin(2.2 * PI * (x - 6.2)) * Math.cos(0.9 * (x - 8.2));
    return [seg([6.0, 1.5], [10.3, 1.5], 'fixed', 1.5), { k: 'curve', f, from: 6.0, to: 10.3, role: 'truth', width: 2.5 }, txt([8.2, 3.0], 'p(t): ≤ 16 roots', 15, 'truth')];
  }
  const levels = t === 'elbow' ? ['θ₃', 'θ₁θ₂', 'θ₄θ₅'] : ['θ₂'];
  const out: El2[] = [], dx = 3.6 / levels.length, H = 2.8, top = 2.9;
  const node = (j: number, i: number): V2 => [6.4 + j * dx, top - ((i + 0.5) * H) / 2 ** j];
  levels.forEach((lab, j) => {
    for (let i = 0; i < 2 ** j; i++) for (const c of [2 * i, 2 * i + 1]) out.push(seg(node(j, i), node(j + 1, c), 'truth', 2));
    out.push(txt([6.4 + (j + 0.5) * dx, 3.35], lab, 13, 'truth'));
  });
  out.push(txt([8.4, -0.4], t === 'elbow' ? '2 × 2 × 2' : 'elbow up, down', 14, 'truth'));
  return out;
};
P.push(defineProbe<{ t: ArmT }, number>({
  id: 'kinematics.ik-sixteen-bound/max-solutions', concept: 'kinematics.ik-sixteen-bound', pattern: 'count', prompt: 'At most how many inverse solutions?', difficulty: 2,
  generate: (r) => ({ t: r.pick(['g6', 'g6', 'elbow', 'elbow', 'scara', 'two'] as ArmT[]) }),
  scene: ({ t }) => scene2([-4.2, -0.8, 10.5, 6.6], ...armPic(t, [0, 0], 1), txt([-1.8, 5.8], ARM_NAME[t], 24), txt([-1.8, 5.0], t === 'two' ? 'reach a point' : 'reach a pose', 15, 'fixed')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ t }) => ARM_MAX[t],
  reveal: ({ t }) => [truthText([7.5, 5.8], `${ARM_MAX[t]} at most`, 22), ...whyMax(t)],
  hints: ({ t }) => [
    [box([-1.8, 5.8], 4.6, 0.9)],
    [note([7.5, 5.8], t === 'g6' ? 'no axes meet' : t === 'elbow' ? 'wrist axes meet' : 'elbow flip only', 15)],
    [note([7.5, 5.1], '2, 8 or 16', 16)],
    [note([7.5, 4.4], t === 'g6' ? 'degree-16 polynomial' : t === 'elbow' ? '2 × 2 × 2' : 'up or down', 16)],
  ],
  misconceptions: [
    { test: (v, { t }) => t === 'elbow' && v === 16, hint: () => [note([7.5, 3.7], 'meeting axes: fewer', 14)] },
    { test: (v, { t }) => t === 'g6' && v === 8, hint: () => [note([7.5, 3.7], 'no spherical wrist', 14)] },
  ],
}));

P.push(defineProbe<{ opts: ArmT[] }, number>({
  id: 'kinematics.ik-sixteen-bound/most-solutions', concept: 'kinematics.ik-sixteen-bound', pattern: 'pick-picture', prompt: 'Which arm can have the most inverses?', difficulty: 2,
  generate: (r) => ({ opts: r() < 0.5 ? r.shuffle(['g6', 'elbow', 'scara', 'two'] as ArmT[]) : r.shuffle(['elbow', 'scara', 'two'] as ArmT[]) }),
  scene: () => scene2([-6, -2, 6, 2], txt([0, 0.5], 'same target pose', 26), txt([0, -0.6], 'most ways wins', 16, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((t) => scene2([-1.6, -0.8, 11.5, 6.6], ...armPic(t, [0, 0], 1), txt([8.6, 5.8], ARM_NAME[t], 22))) }),
  truth: ({ opts }) => opts.indexOf(opts.includes('g6') ? 'g6' : 'elbow'),
  reveal: ({ opts }) => [truthText([0, -1.5], `${ARM_NAME[opts.includes('g6') ? 'g6' : 'elbow']}: ${opts.includes('g6') ? 16 : 8}`, 20)],
  hints: ({ opts }) => [
    [box([0, 0.5], 7, 1.0)],
    [note([0, 1.5], 'freedom → more ways', 15)],
    [note([0, -1.3], opts.includes('g6') ? 'special axes: fewer' : 'six beat four', 15)],
    [note([0, -1.8], opts.includes('g6') ? '16 vs 8 vs 2' : '8 vs 2', 15)],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'elbow' && opts.includes('g6'), hint: () => [note([-4, 1.5], 'wrist axes meet', 14)] }],
}));

// When do subproblems work? Only if some axes meet or run parallel; a general arm needs elimination.
type WmA = ArmT | 'apart';
const wmElim = (t: WmA) => t === 'g6' || t === 'apart';
const wmPic = (t: WmA): El2[] => {
  if (t === 'apart' || t === 'elbow') return [armEl(SIX.map((p) => sc(p, 0.85)), 'given', 12), ...wristAxes(sc(SIX[4]!, 0.85), 1.5, t === 'apart')];
  // planar arms: every hinge axis is parallel (vertical for the SCARA, out of the page for the 2-link arm)
  if (t === 'scara') return [...armPic(t, [0, 0], 1), seg([0, 2.2], [0, 3.9], 'accent', 2), seg([2.4, 2.2], [2.4, 3.9], 'accent', 2)];
  if (t === 'two') return [...armPic(t, [0, 0], 1), ...([[0, 0], [1.6, 2.4]] as V2[]).flatMap((q) => [circ(q, 0.32, 'accent'), dot(q, 'accent', 3)])];
  return armPic(t, [0, 0], 1);
};
P.push(defineProbe<{ elim: boolean; opts: WmA[] }, number[]>({
  id: 'kinematics.general-6r-ik/which-method', concept: 'kinematics.general-6r-ik', pattern: 'pick-picture', prompt: 'Pick arms that need elimination.', difficulty: 3,
  promptFor: ({ elim }) => (elim ? 'Pick arms that need elimination.' : 'Pick arms that subproblems solve.'),
  generate: (r) => until(r, (r) => ({ elim: r() < 0.5, opts: r.shuffle(['g6', 'apart', 'elbow', 'scara', 'two'] as WmA[]).slice(0, 4) }), ({ opts }) => opts.some(wmElim) && opts.some((t) => !wmElim(t))),
  scene: () => scene2([-6.5, -2.6, 6.5, 2.6], ...wristAxes([-3, 0.2], 1.6, false), ...wristAxes([3, 0.2], 1.6, true),
    txt([-3, -1.7], 'axes meet', 16), txt([3, -1.7], 'axes apart', 16), txt([0, 2.2], 'orange = joint axes', 14, 'fixed')),
  widget: ({ opts }) => ({ k: 'pick', options: opts.map((t) => scene2([-1.0, -0.8, 6.8, 4.3], ...wmPic(t))) }),
  truth: ({ elim, opts }) => opts.map((t, i) => (wmElim(t) === elim ? i : -1)).filter((i) => i >= 0),
  reveal: ({ elim }) => [truthText([0, -2.3], elim ? 'none meet: eliminate' : 'meet or parallel', 17)],
  hints: () => [
    [ring([-3, 0.2], 0.7), ring([3, 0.2], 1.0), note([0, 1.4], 'look at axes', 14)],
    [note([-3, -2.3], 'meet: split off', 15)],
    [note([0, -1.0], 'parallel: planar', 15)],
    [note([3, -2.3], 'apart: no shortcut', 15)],
  ],
  misconceptions: [
    { test: (p, { elim, opts }) => elim && p.some((i) => opts[i] === 'elbow'), hint: () => [note([-3, 1.5], 'wrist axes meet', 14)] },
    { test: (p, { elim, opts }) => elim && p.some((i) => opts[i] === 'scara' || opts[i] === 'two'), hint: () => [note([-3, 1.5], 'parallel axes: planar', 14)] },
    { test: (p, { elim, opts }) => !elim && p.some((i) => wmElim(opts[i]!)), hint: () => [note([3, 1.5], 'no axes meet', 14)] },
  ],
}));

P.push(defineProbe<{ apart: boolean }, number>({
  id: 'kinematics.ik-sixteen-bound/wrist-apart', concept: 'kinematics.ik-sixteen-bound', pattern: 'count', prompt: 'What is the new upper bound?', difficulty: 3,
  generate: (r) => ({ apart: r() < 0.6 }),
  scene: ({ apart }) => scene2([-4.6, -0.8, 10, 6.4], armEl(SIX, 'given', 13), ...wristAxes(SIX[4]!, 1.3, apart),
    txt([-2.3, 5.6], apart ? 'wrist axes apart' : 'wrist axes meet', 18), txt([-2.3, 4.8], '6 joints, full pose', 14, 'fixed')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ apart }) => (apart ? 16 : 8),
  reveal: ({ apart }) => [truthText([7.4, 5.6], apart ? 'general: 16' : 'elbow: 8', 22)],
  hints: ({ apart }) => [
    [ring(SIX[4]!, 0.9)],
    [note([7.4, 5.6], 'axes meet?', 15)],
    [note([7.4, 4.9], apart ? 'no shortcut left' : 'position splits off', 15)],
    [note([7.4, 4.2], apart ? 'general bound' : '4 × 2', 15)],
  ],
  misconceptions: [{ test: (v, { apart }) => apart && v === 8, hint: () => [note([7.4, 3.5], 'no wrist split', 14)] }],
}));

// ═════════════ kinematics.redundant-manipulator ═════════════
const zig = (nj: number, o: V2, total: number): V2[] => chain(o, Array.from({ length: nj }, () => total / nj), Array.from({ length: nj }, (_, i) => (i === 0 ? 65 : i % 2 ? -55 : 45) * DEG));
P.push(defineProbe<{ ns: number[]; need: 2 | 3 }, number[]>({
  id: 'kinematics.redundant-manipulator/pick-redundant', concept: 'kinematics.redundant-manipulator', pattern: 'pick-picture', prompt: 'Pick every arm that is redundant here.', difficulty: 2,
  generate: (r) => ({ ns: r.shuffle([2, 3, 4, 5]), need: r.pick([2, 3] as const) }),
  scene: ({ need }) => scene2([-6, -2.5, 6, 2.5], grid(1),
    need === 2 ? dot([2, 0.5], 'accent', 10) : { k: 'frame', pose: { t: 0.5, x: 2, y: 0.5 }, role: 'accent', len: 1.2 },
    txt([-2.6, 1.6], need === 2 ? 'task: a point' : 'task: point + heading', 20), txt([-2.6, 0.7], 'in the plane', 15, 'fixed')),
  widget: ({ ns }) => ({ k: 'pick', options: ns.map((k) => scene2([-1.5, -0.8, 7.5, 4], ...[armEl(zig(k, [0, 0], 5.2), 'given', 11)], txt([5.8, 3.3], `${k} joints`, 20))) }),
  truth: ({ ns, need }) => ns.map((k, i) => (k > need ? i : -1)).filter((i) => i >= 0),
  reveal: ({ need }) => [truthText([-2.6, -1.4], `more than ${need} joints`, 20)],
  hints: ({ need }) => [
    [box([-2.6, 1.6], 6.4, 0.8)],
    [note([-2.6, -0.4], `task needs ${need} numbers`, 15)],
    [note([-2.6, -1.0], 'redundant: joints > task', 15)],
    [note([-2.6, -1.6], `${need} joints: no spare`, 15)],
  ],
  misconceptions: [{ test: (p, { ns, need }) => p.some((i) => ns[i] === need), hint: ({ need }) => [note([3, -1.9], `${need} exactly: none spare`, 14)] }],
}));

const RD = { l: [2.2, 2.2, 1.4] as const, ro: 0.65 };
const segDist = (p: V2, a: V2, b: V2) => { const ab = df(b, a), t = Math.max(0, Math.min(1, ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / (ab[0] ** 2 + ab[1] ** 2 || 1))); return d2(p, ad(a, sc(ab, t))); };
/** Does the arm with wrist w avoid the block (either elbow)? */
const dodges = (w: V2, T: V2, c: V2, sd: 1 | -1) => { const e = elbowOf([0, 0], RD.l[0], RD.l[1], w, sd); return !!e && [[[0, 0], e], [e, w], [w, T]].every(([a, b]) => segDist(c, a as V2, b as V2) > RD.ro + 0.12); };
interface Rd { T: V2; phi0: number; side: 1 | -1; c: V2; good: number }
P.push(defineProbe<Rd, V2>({
  id: 'kinematics.redundant-manipulator/dodge-block', concept: 'kinematics.redundant-manipulator', pattern: 'place-point', prompt: 'Keep the tip; move the wrist to dodge.', difficulty: 3,
  generate: (r) => until(r, (r) => {
    const T = c2(pol(r.pick([3, 3.5, 4]), r.pick([10, 25, 40, 55]) * DEG)), phi0 = r.int(0, 11) * 30 * DEG, side = r.sign();
    const w0 = ad(T, pol(-RD.l[2], phi0)), e0 = elbowOf([0, 0], RD.l[0], RD.l[1], w0, side) ?? [0, 0];
    const c = c2(e0), ok = Array.from({ length: 72 }, (_, k) => k * 5 * DEG).filter((a) => { const w = ad(T, pol(-RD.l[2], a)); const L = len(w); return L < 4.3 && L > 0.3 && dodges(w, T, c, side); });
    // the middle of the longest run of good headings
    let best: number[] = [], run: number[] = [];
    for (let k = 0; k < 144; k++) { const a = (k % 72) * 5 * DEG; if (ok.some((b) => Math.abs(b - a) < 1e-9)) { run.push(k * 5 * DEG); if (run.length > best.length) best = [...run]; } else run = []; }
    return { T, phi0: cl(phi0), side, c, good: cl(best.length ? best[Math.floor(best.length / 2)]! : 0) };
  }, ({ T, phi0, side, c, good }) => {
    const w0 = ad(T, pol(-RD.l[2], phi0)), e0 = elbowOf([0, 0], RD.l[0], RD.l[1], w0, side);
    const tr = ad(T, pol(-RD.l[2], good));
    return !!e0 && len(w0) < 4.2 && !dodges(w0, T, c, side) && dodges(tr, T, c, side) && Math.abs(d2(ad(tr, [1.5, -1.5]), T) - RD.l[2]) > 0.5 && len(c) > 1.2;
  }),
  scene: ({ T, phi0, side, c }) => {
    const w0 = ad(T, pol(-RD.l[2], phi0)), e0 = elbowOf([0, 0], RD.l[0], RD.l[1], w0, side)!;
    return scene2([-7, -3.6, 8.5, 4.8], grid(1), circ(c, RD.ro, 'accent', false, true), txt(ad(c, [0, RD.ro + 0.35]), 'block', 15, 'accent'),
      armEl([[0, 0], e0, w0, T], 'given', 12), ring(T, 0.35), txt(ad(T, [0.9, 0.3]), 'tip stays', 15), txt([-4.6, 4.1], '3 links, tip fixed', 16, 'fixed'));
  },
  widget: ({ T, phi0 }) => ({ k: 'point', start: c2(ad(T, pol(-RD.l[2], phi0))), snap: 0.05 }),
  truth: ({ T, good }) => c2(ad(T, pol(-RD.l[2], good))),
  judge: (p, { T, c, side }) => {
    const off = Math.abs(d2(p, T) - RD.l[2]), w = ad(T, pol(RD.l[2], ang(df(p, T)))), L = len(w);
    const ok = off <= 0.3 && L < 4.35 && L > 0.1 && dodges(w, T, c, side);
    return { ok, err: ok ? off : off + 1 };
  },
  reveal: ({ T, good, side }) => {
    const w = ad(T, pol(-RD.l[2], good)), e = elbowOf([0, 0], RD.l[0], RD.l[1], w, side) ?? w;
    return [armEl([[0, 0], e, w, T], 'truth', 10), truthPoint(c2(w), 'one way')];
  },
  hints: ({ T, c, good }) => [
    [ring(T, 0.5)],
    [circ(T, RD.l[2], 'hint', true), note(ad(T, [0, RD.l[2] + 0.4]), 'wrist circle', 14)],
    [arcEl(T, RD.l[2], good + PI - 0.5, good + PI + 0.5)],
    [nudge(c, ad(c, sc(df(c, T), 1.2 / (d2(c, T) || 1))), 'swing elbow away')],
  ],
  misconceptions: [{ test: (p, { T }) => Math.abs(d2(p, T) - RD.l[2]) > 0.3, hint: ({ T }) => [circ(T, RD.l[2], 'hint', true), note([4.5, -3.0], 'last link fixed', 14)] }],
}));

const SPARE: readonly { n: number; m: number; task: string; plane: boolean }[] = [
  { n: 3, m: 2, task: 'plane point', plane: true }, { n: 4, m: 2, task: 'plane point', plane: true }, { n: 4, m: 3, task: 'plane pose', plane: true },
  { n: 7, m: 6, task: 'space pose', plane: false }, { n: 7, m: 3, task: 'space point', plane: false }, { n: 6, m: 3, task: 'space point', plane: false },
  { n: 8, m: 6, task: 'space pose', plane: false },
];
P.push(defineProbe<{ k: number }, number>({
  id: 'kinematics.redundant-manipulator/spare-freedoms', concept: 'kinematics.redundant-manipulator', pattern: 'count', prompt: 'How many spare freedoms does it have?', difficulty: 2,
  generate: (r) => ({ k: r.int(0, SPARE.length - 1) }),
  scene: ({ k }) => { const s = SPARE[k]!; return scene2([-5, -0.8, 10, 6.6], armEl(zig(s.n, [3.5, 0], 6.5), 'given', 11), txt([-1.8, 5.8], `${s.n} joints`, 24), txt([-1.8, 4.9], `task: ${s.task}`, 16), txt([-1.8, 4.2], s.plane ? 'all hinges ∥' : 'joints in space', 14, 'fixed')); },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k }) => SPARE[k]!.n - SPARE[k]!.m,
  reveal: ({ k }) => [truthText([-1.8, 2.8], `${SPARE[k]!.n} − ${SPARE[k]!.m} = ${SPARE[k]!.n - SPARE[k]!.m}`, 22)],
  hints: ({ k }) => [
    [box([-1.8, 4.9], 5.6, 0.7)],
    [note([-1.8, 3.6], 'count task numbers', 15)],
    [note([-1.8, 3.0], `task needs ${SPARE[k]!.m}`, 15)],
    [note([-1.8, 2.4], `${SPARE[k]!.n} − ${SPARE[k]!.m}`, 18)],
  ],
  misconceptions: [{ test: (v, { k }) => v === SPARE[k]!.n, hint: () => [note([-1.8, 1.8], 'subtract task needs', 14)] }],
}));

// ═════════════ kinematics.self-motion-manifold ═════════════
const SM = { l1: 2, l2: 2, l3: 1 };
const smTheta2 = (T: V2, phi: number) => { const w = ad(T, pol(-SM.l3, phi)), c = (len(w) ** 2 - SM.l1 ** 2 - SM.l2 ** 2) / (2 * SM.l1 * SM.l2); return Math.acos(Math.max(-1, Math.min(1, c))); };
const SMB: V2 = [-6.5, 0.6];
P.push(defineProbe<{ T: V2; phi0: number }, number[]>({
  id: 'kinematics.self-motion-manifold/sketch-elbow', concept: 'kinematics.self-motion-manifold', pattern: 'sketch-curve', prompt: 'Tip fixed: sketch elbow bend against heading.', difficulty: 4,
  generate: (r) => ({ T: c2(pol(r.pick([1.6, 2, 2.4]), r.pick([0, 30, 60, 90, 120]) * DEG)), phi0: cl(r.pick([-60, 0, 60, 150]) * DEG) }),
  scene: ({ T, phi0 }) => {
    const Tw = ad(SMB, T), w = ad(Tw, pol(-SM.l3, phi0)), e = elbowOf(SMB, SM.l1, SM.l2, w, 1)!;
    return scene2([-10.2, -1.6, 12.8, 7.4],
      armEl([SMB, e, w, Tw], 'given', 11), ring(Tw, 0.3), txt([-6, 6.2], 'tip ring fixed', 16), arrow(Tw, ad(Tw, pol(0.9, phi0)), 'accent', 'φ'),
      seg([0, 0], [12, 0], 'fixed', 2), seg([0, 0], [0, 6], 'fixed', 2),
      ...[0, 6, 12].map((x, i) => txt([x, -0.45], ['−180°', '0°', '180°'][i]!, 13, 'fixed')), ...[3, 6].map((y, i) => txt([-0.7, y], ['90°', '180°'][i]!, 13, 'fixed')),
      txt([6, -1.1], 'tool heading φ', 15), txt([-1.4, 6.9], 'elbow bend θ₂', 15));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6 }),
  truth: ({ T }) => Array.from({ length: 25 }, (_, i) => cl(smTheta2(T, (-180 + i * 15) * DEG) / (30 * DEG))),
  reveal: ({ T }) => [{ k: 'param', f: (s) => [s, smTheta2(T, (-180 + s * 30) * DEG) / (30 * DEG)], from: 0, to: 12, role: 'truth', width: 3 }],
  hints: ({ T }) => {
    const tau = ang(T), xp = ((wrapDeg(tau / DEG) + 180) / 30);
    return [
      [ring(ad(SMB, T), 0.5)],
      [circ(ad(SMB, T), SM.l3, 'hint', true), note(ad(ad(SMB, T), [0, -1.4]), 'wrist circles tip', 14)],
      [seg([xp, 0], [xp, 6], 'hint', 2, true), note([xp, 6.5], 'most bend', 14)],
      [-180, 0, 180].map((d) => mark([(d + 180) / 30, smTheta2(T, d * DEG) / (30 * DEG)])),
    ];
  },
}));

P.push(defineProbe<{ T: V2; phi0: number; phi1: number }, V2>({
  id: 'kinematics.self-motion-manifold/new-elbow', concept: 'kinematics.self-motion-manifold', pattern: 'place-point', prompt: 'Tip stays, heading turns: place the elbow.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ T: c2([r.int(1, 3), r.int(0, 2)]), phi0: cl(r.int(0, 11) * 30 * DEG), phi1: cl(r.int(0, 11) * 30 * DEG) }), ({ T, phi0, phi1 }) => {
    if (angleDiff(phi0, phi1) < 50 * DEG || len(T) < 1.2) return false;
    const e = circX([0, 0], SM.l1, ad(T, pol(-SM.l3, phi1)), SM.l2), e0 = circX([0, 0], SM.l1, ad(T, pol(-SM.l3, phi0)), SM.l2);
    return e.length === 2 && e0.length === 2 && d2(e[0]!, e[1]!) > 1.2 && d2(ad(e[0]!, [1.5, -1.5]), e[1]!) > 0.6 && e.every((p) => inView(p, [-6, -3.4, 8, 4.4], 0.5));
  }),
  scene: ({ T, phi0, phi1 }) => {
    const w0 = ad(T, pol(-SM.l3, phi0)), e0 = circX([0, 0], SM.l1, w0, SM.l2)[0]!;
    return scene2([-6, -3.4, 8, 4.4], grid(1, 1), armEl([[0, 0], e0, w0, T], 'given', 11, 0.55), ring(T, 0.3),
      arrow(T, ad(T, pol(1.3, phi1)), 'accent', 'new φ', 3), txt([-3.6, 3.7], 'links 2, 2, 1', 15, 'fixed'));
  },
  widget: () => ({ k: 'point', start: [-4, -2.5], snap: 0.05 }),
  truth: ({ T, phi1 }) => c2(circX([0, 0], SM.l1, ad(T, pol(-SM.l3, phi1)), SM.l2)[0]!),
  judge: (p, { T, phi1 }) => nearestOk(p, circX([0, 0], SM.l1, ad(T, pol(-SM.l3, phi1)), SM.l2), 0.25),
  reveal: ({ T, phi1 }) => { const w = ad(T, pol(-SM.l3, phi1)); return circX([0, 0], SM.l1, w, SM.l2).map((e) => armEl([[0, 0], e, w, T], 'truth', 9)); },
  hints: ({ T, phi1 }) => {
    const w = ad(T, pol(-SM.l3, phi1));
    return [
      [ring(T, 0.5)],
      [nudge(T, ad(T, pol(-0.9, phi1)), 'wrist behind tip')],
      [mark(w, 'wrist')],
      [circ([0, 0], SM.l1, 'hint', true), circ(w, SM.l2, 'hint', true)],
    ];
  },
  misconceptions: [{ test: (p, { T, phi0 }) => circX([0, 0], SM.l1, ad(T, pol(-SM.l3, phi0)), SM.l2).some((e) => d2(p, e) < 0.3), hint: () => [note([4.5, -3.0], 'old pose', 14)] }],
}));

const SL = [2, 1.6, 1.2];
const SMC: View = [-3.4, -1.6, 6.2, 3.6];
P.push(defineProbe<{ T: V2; qs: number[][]; ok: boolean[] }, number[]>({
  id: 'kinematics.self-motion-manifold/same-set', concept: 'kinematics.self-motion-manifold', pattern: 'pick-picture', prompt: 'Pick every pose with the same tip.', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const T: V2 = r.pick([[2, 1], [3, 1], [2, 2], [1, 2], [3, 0]] as V2[]), nt = r.int(1, 3);
    const good: number[][] = [], bad: number[][] = [];
    for (let k = 0; k < 60 && good.length < nt; k++) {
      const phi = r.int(0, 23) * 15 * DEG, w = ad(T, pol(-SL[2]!, phi)), e = elbowOf([0, 0], SL[0]!, SL[1]!, w, r.sign());
      if (!e) continue; const q1 = ang(e), q2 = ang(df(w, e)) - q1, q3 = phi - q1 - q2, pts = chain([0, 0], SL, [q1, q2, q3]);
      if ([q2, q3].every((q) => Math.abs(wrap(q)) > 30 * DEG && Math.abs(wrap(q)) < 150 * DEG) && pts.every((p) => inView(p, SMC, 0.2)) && good.every((g) => Math.abs(wrap(g[2]! + g[1]! + g[0]! - phi)) > 0.5)) good.push([q1, q2, q3].map(cl));
    }
    for (let k = 0; k < 80 && bad.length < 4 - nt; k++) {
      const q = [r.int(0, 8) * 15 * DEG, r.sign() * r.int(2, 8) * 15 * DEG, r.sign() * r.int(1, 8) * 15 * DEG], pts = chain([0, 0], SL, q);
      if (pts.every((p) => inView(p, SMC, 0.2)) && d2(pts[3]!, T) > 0.9) bad.push(q.map(cl));
    }
    const all = r.shuffle([...good.map((q) => ({ q, ok: true })), ...bad.map((q) => ({ q, ok: false }))]);
    return { T, qs: all.map((a) => a.q), ok: all.map((a) => a.ok) };
  }, ({ qs, ok }) => qs.length === 4 && ok.some(Boolean) && ok.some((o) => !o)),
  scene: ({ T, qs, ok }) => { const q = qs[ok.indexOf(true)]!; return scene2(SMC, grid(1, 1), armEl(chain([0, 0], SL, q), 'given', 12), dot(T, 'accent', 8), txt(ad(T, [0.75, 0.35]), `(${T[0]}, ${T[1]})`, 16, 'accent')); },
  widget: ({ qs }) => ({ k: 'pick', options: qs.map((q) => scene2(SMC, grid(1, 1), armEl(chain([0, 0], SL, q), 'given', 10))) }),
  truth: ({ ok }) => ok.map((o, i) => (o ? i : -1)).filter((i) => i >= 0),
  reveal: ({ T }) => [truthPoint(T, 'same tip')],
  hints: ({ T }) => [
    [ring(T, 0.4)],
    [note([-1.8, 3.1], 'tip decides set', 14)],
    [note([-1.8, 2.5], 'shape may differ', 14)],
    [seg([T[0], -1.6], [T[0], 3.6], 'hint', 1.5, true), seg([-3.4, T[1]], [6.2, T[1]], 'hint', 1.5, true)],
  ],
  misconceptions: [{ test: (p, { ok }) => p.some((i) => !ok[i]), hint: () => [note([4.4, -1.1], 'check tip spot', 14)] }],
}));

// ═════════════ kinematics.parallel-manipulator ═════════════
const CLOSED_K: MechKind[] = ['fourbar', 'fivebar', 'triangle', 'slidercrank', 'six', 'rpr3', 'rpr2'];
const OPEN_K: MechKind[] = ['open2', 'open3'];
P.push(defineProbe<{ kinds: MechKind[] }, number[]>({
  id: 'kinematics.parallel-manipulator/closed-loops', concept: 'kinematics.parallel-manipulator', pattern: 'pick-picture', prompt: 'Pick every mechanism with a closed loop.', difficulty: 1,
  generate: (r) => until(r, (r) => ({ kinds: r.shuffle([...CLOSED_K, ...OPEN_K, 'open3' as MechKind]).slice(0, 4) }),
    ({ kinds }) => new Set(kinds).size === 4 && kinds.some((k) => MECH[k].closed) && kinds.some((k) => !MECH[k].closed)),
  scene: () => scene2([-6, -2.6, 6, 3.4],
    txt([0, 2.4], 'loop = second route', 26),
    ...groundPivot([-3.2, 0.2], 1.6), txt([-3.2, -1.3], 'ground pivot', 16, 'fixed'),
    seg([1.6, -0.4], [4.6, -0.4], 'fixed', 3), sliderBlock([3.1, 0], 'given', 0.6, 0.38), txt([3.1, -1.3], 'ground rail', 16, 'fixed')),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map((k) => mechCard(k)) }),
  truth: ({ kinds }) => kinds.map((k, i) => (MECH[k].closed ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, 1.4], 'ground → ground', 22)],
  hints: () => [
    [note([0, 1.5], 'start at ground', 16)],
    [note([0, 0.9], 'follow the bars', 16)],
    [note([-3.2, 1.3], 'back to ground?', 16)],
    [note([3.1, 1.0], 'rail is ground', 16)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => !MECH[kinds[i]!].closed), hint: () => [note([0, -2.1], 'free end: open', 15)] },
    { test: (p, { kinds }) => kinds.some((k, i) => MECH[k].closed && !p.includes(i)), hint: () => [note([0, -1.7], 'a loop was missed', 15)] },
  ],
}));

const FBV: View = [-4.6, -1.6, 9.2, 5.6];
const FB = { A: [0, 0] as V2, B: [4, 0] as V2, a: 1.8, b: 3 };
const fbTips = (t1: number, t2: number): [V2, V2] => [ad(FB.A, pol(FB.a, t1)), ad(FB.B, pol(FB.a, t2))];
P.push(defineProbe<{ t1: number; t2: number }, V2>({
  id: 'kinematics.parallel-manipulator/platform-ghost', concept: 'kinematics.parallel-manipulator', pattern: 'place-point', prompt: 'Both motors are set. Place the platform point.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ t1: cl(r.int(4, 10) * 15 * DEG), t2: cl(r.int(2, 8) * 15 * DEG) }), ({ t1, t2 }) => {
    const [k1, k2] = fbTips(t1, t2), s = circX(k1, FB.b, k2, FB.b);
    return s.length === 2 && d2(k1, k2) > 1.2 && inView(s[0]!, FBV, 0.6) && s[0]![1] > Math.max(k1[1], k2[1]) + 0.5 && d2(ad(s[0]!, [1.5, -1.5]), s[1]!) > 0.5;
  }),
  scene: ({ t1, t2 }) => {
    const [k1, k2] = fbTips(t1, t2);
    return scene2(FBV, grid(1, 1), ...groundPivot(FB.A), ...groundPivot(FB.B), barEl(FB.A, k1), barEl(FB.B, k2), hingeEl(k1), hingeEl(k2),
      ...motorEl(FB.A), ...motorEl(FB.B), ...lenBar([-4, 4.4], FB.b, 'upper links', 'given', 15), txt([-2.5, 3.3], 'motors: squares', 14, 'fixed'));
  },
  widget: () => ({ k: 'point', start: [7.6, 4.6], snap: 0.05 }),
  truth: ({ t1, t2 }) => { const [k1, k2] = fbTips(t1, t2); return c2(circX(k1, FB.b, k2, FB.b)[0]!); },
  judge: (p, { t1, t2 }) => { const [k1, k2] = fbTips(t1, t2); return nearestOk(p, circX(k1, FB.b, k2, FB.b), 0.25); },
  reveal: ({ t1, t2 }) => { const [k1, k2] = fbTips(t1, t2), q = circX(k1, FB.b, k2, FB.b)[0]!; return [seg(k1, q, 'truth', 5), seg(k2, q, 'truth', 5), truthPoint(q, 'platform')]; },
  hints: ({ t1, t2 }) => {
    const [k1, k2] = fbTips(t1, t2);
    return [
      [ring(k1, 0.35), ring(k2, 0.35)],
      [note(ad(mid(k1, k2), [0, -0.7]), 'P is b from both', 15)],
      [circ(k1, FB.b, 'hint', true)],
      [circ(k2, FB.b, 'hint', true)],
    ];
  },
  misconceptions: [{ test: (p, { t1, t2 }) => { const [k1, k2] = fbTips(t1, t2); return Math.abs(d2(p, k1) - FB.b) < 0.3 && Math.abs(d2(p, k2) - FB.b) > 0.4; }, hint: () => [note([6.5, -0.9], 'check other link', 14)] }],
}));

const MJ: { kind: MechKind; ground: number[] }[] = [
  { kind: 'fivebar', ground: [0, 4] }, { kind: 'rpr3', ground: [0, 1, 2] }, { kind: 'six', ground: [0, 3, 6] }, { kind: 'fourbar', ground: [0, 3] }, { kind: 'rr2', ground: [0, 1] },
];
const MJV: View = [-2.6, -1.3, 10.2, 5.4];
const MJO: V2 = [1.2, 0.2], MJS = 1.55;
P.push(defineProbe<{ m: number; js: number[] }, number[]>({
  id: 'kinematics.parallel-manipulator/motor-joints', concept: 'kinematics.parallel-manipulator', pattern: 'pick-picture', prompt: 'Pick the joints whose motor can sit still.', difficulty: 2,
  generate: (r) => until(r, (r) => { const m = r.int(0, MJ.length - 1); return { m, js: r.shuffle(MP[MJ[m]!.kind].map((_, i) => i)).slice(0, 4) }; },
    ({ m, js }) => js.length === 4 && js.some((j) => MJ[m]!.ground.includes(j)) && js.some((j) => !MJ[m]!.ground.includes(j))),
  scene: ({ m, js }) => {
    const pts = MP[MJ[m]!.kind].map((q) => ad(MJO, sc(q, MJS)));
    return scene2(MJV, ...mechEls(MJ[m]!.kind, MJO, MJS, 'given', js), ...js.map((j, i) => txt(ad(pts[j]!, [0.45, 0.42]), LET[i]!, 22, 'accent')),
      txt([8.4, 4.6], 'motors are heavy', 15, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: LET.map((l) => textCard(l, 40)) }),
  truth: ({ m, js }) => js.map((j, i) => (MJ[m]!.ground.includes(j) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ m }) => { const pts = MP[MJ[m]!.kind].map((q) => ad(MJO, sc(q, MJS))); return MJ[m]!.ground.map((j) => truthPoint(pts[j]!)); },
  hints: ({ m, js }) => {
    const pts = MP[MJ[m]!.kind].map((q) => ad(MJO, sc(q, MJS))), mv = js.find((j) => !MJ[m]!.ground.includes(j))!;
    return [
      [note([8.4, 3.9], 'which joints move?', 15)],
      [note([8.4, 3.3], 'still joints: base', 15)],
      [box([MJO[0] + 2.6, MJO[1] - 0.25], 7.4, 1.0), note([MJO[0] + 6.8, MJO[1] + 0.9], 'base band', 14)],
      [nudge(pts[mv]!, ad(pts[mv]!, [0.9, 0.7]), 'this rides')],
    ];
  },
  misconceptions: [{ test: (p, { m, js }) => p.some((i) => !MJ[m]!.ground.includes(js[i]!)), hint: () => [note([8.4, 0.9], 'moving joint rides', 14)] }],
}));

// ═════════════ kinematics.structure-equation ═════════════
const SEV: View = [-4.8, -1.6, 9.4, 5.8];
const SE = { A: [0, 0] as V2, B: [4.4, 0] as V2, l1: [2.2, 2.4], l2: [2.0, 2.6] };
const seP = (q1: number, q2: number) => chain(SE.A, SE.l1, [q1, q2]);
P.push(defineProbe<{ q1: number; q2: number }, V2>({
  id: 'kinematics.structure-equation/chain2-elbow', concept: 'kinematics.structure-equation', pattern: 'place-point', prompt: 'Chain 1 is set. Place chain 2\'s elbow.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ q1: cl(r.int(4, 8) * 15 * DEG), q2: cl(-r.int(2, 6) * 15 * DEG) }), ({ q1, q2 }) => {
    const pts = seP(q1, q2), Pp = pts[2]!, s = circX(SE.B, SE.l2[0]!, Pp, SE.l2[1]!);
    return inView(Pp, SEV, 0.6) && d2(Pp, SE.B) > 1.2 && s.length === 2 && d2(s[0]!, s[1]!) > 1.2 && s.every((e) => inView(e, SEV, 0.5)) && s.every((e) => d2(ad(s[0]!, [1.5, -1.5]), e) > 0.5);
  }),
  scene: ({ q1, q2 }) => {
    const pts = seP(q1, q2), Pp = pts[2]!;
    return scene2(SEV, grid(1, 1), armEl(pts, 'given', 11), poly([ad(Pp, [-0.45, -0.3]), ad(Pp, [0.45, -0.3]), ad(Pp, [0, 0.45])], 'accent', true, true), dot(Pp, 'accent', 6), txt(ad(Pp, [0, 0.85]), 'platform', 15, 'accent'),
      ...groundPivot(SE.B), txt(ad(SE.B, [1.2, -0.6]), 'chain 2', 15), txt(ad(SE.A, [-1.2, -0.6]), 'chain 1', 15),
      ...lenBar([-4.3, 4.6], SE.l2[0]!, 'lower 2', 'given', 14), ...lenBar([-4.3, 3.4], SE.l2[1]!, 'upper 2.6', 'given', 14));
  },
  widget: () => ({ k: 'point', start: [8.2, 4.8], snap: 0.05 }),
  truth: ({ q1, q2 }) => c2(circX(SE.B, SE.l2[0]!, seP(q1, q2)[2]!, SE.l2[1]!)[0]!),
  judge: (p, { q1, q2 }) => nearestOk(p, circX(SE.B, SE.l2[0]!, seP(q1, q2)[2]!, SE.l2[1]!), 0.25),
  reveal: ({ q1, q2 }) => { const Pp = seP(q1, q2)[2]!; return circX(SE.B, SE.l2[0]!, Pp, SE.l2[1]!).map((e) => armEl([SE.B, e, Pp], 'truth', 9)); },
  hints: ({ q1, q2 }) => {
    const Pp = seP(q1, q2)[2]!;
    return [
      [ring(Pp, 0.5)],
      [note(ad(Pp, [1.8, 0.4]), 'chain 2 ends here', 14)],
      [circ(SE.B, SE.l2[0]!, 'hint', true)],
      [circ(Pp, SE.l2[1]!, 'hint', true)],
    ];
  },
  misconceptions: [{ test: (p) => Math.abs(d2(p, SE.B) - SE.l2[1]!) < 0.25, hint: () => [note([7.2, -0.9], 'lower link first', 14)] }],
}));

const CRS = 30; // scene units per length unit (scene x is in degrees)
const CR: readonly { a: number; b: number; c: number }[] = [
  { a: 1.5, b: 2.5, c: 1.5 }, { a: 1.5, b: 2, c: 1.5 }, { a: 1.5, b: 2.5, c: 2 }, { a: 1.2, b: 2, c: 1.5 }, { a: 1.2, b: 2.6, c: 1.6 }, { a: 1.8, b: 2.5, c: 1.5 },
];
const CRG = 4, CRA: V2 = [-70, 52], CRD: V2 = [-70 + CRG * CRS, 52];
const crMax = (k: number) => { const { a, b, c } = CR[k]!; return Math.round(Math.acos((a * a + CRG * CRG - (b + c) ** 2) / (2 * a * CRG)) / DEG / 5) * 5; };
const crPose = (k: number, th: number) => { const { a, b, c } = CR[k]!, C = ad(CRA, pol(a * CRS, th)), E = circX(C, b * CRS, CRD, c * CRS)[0]; return { C, E }; };
P.push(defineProbe<{ k: number }, [number, number]>({
  id: 'kinematics.structure-equation/closable-range', concept: 'kinematics.structure-equation', pattern: 'mark-interval', prompt: 'Mark the crank angles where the loop closes.', difficulty: 3,
  generate: (r) => ({ k: r.int(0, CR.length - 1) }),
  scene: ({ k }) => {
    const { a, b, c } = CR[k]!, { C, E } = crPose(k, 35 * DEG);
    return scene2([-200, -52, 200, 150], { k: 'numberline', from: -180, to: 180, step: 30, role: 'fixed' },
      ...groundPivot(CRA, 30), ...groundPivot(CRD, 30), seg(CRA, CRD, 'fixed', 1.5, true),
      barEl(CRA, C), barEl(C, E!), barEl(E!, CRD), hingeEl(C), hingeEl(E!), arcEl(CRA, 22, 0, 35 * DEG, 'fixed', 'θ'),
      txt(ad(mid(CRA, C), [-22, 6]), `a = ${a}`, 15), txt(ad(mid(C, E!), [0, 16]), `b = ${b}`, 15), txt(ad(mid(E!, CRD), [30, 0]), `c = ${c}`, 15), txt(ad(mid(CRA, CRD), [0, -14]), `g = ${CRG}`, 15, 'fixed'),
      txt([0, -38], 'crank angle θ (°)', 15, 'fixed'));
  },
  widget: () => ({ k: 'interval', min: -180, max: 180, step: 5 }),
  truth: ({ k }) => [-crMax(k), crMax(k)],
  tolerance: 8,
  reveal: ({ k }) => { const m = crMax(k); return [{ k: 'interval', a: -m, b: m, y: 0, role: 'truth' }, ...[m, -m].flatMap((t) => { const { C } = crPose(k, t * DEG); return [seg(CRA, C, 'truth', 4), seg(C, CRD, 'truth', 3)]; })]; },
  hints: ({ k }) => {
    const { a, b, c } = CR[k]!, m = crMax(k) * DEG;
    return [
      [ring(CRD, 14)],
      [circ(CRA, a * CRS, 'hint', true), note(ad(CRA, [-62, 30]), 'tip path', 15)],
      [circ(CRD, (b + c) * CRS, 'hint', true), note(ad(CRD, [62, 70]), 'reach b + c', 15)],
      [mark(ad(CRA, pol(a * CRS, m))), mark(ad(CRA, pol(a * CRS, -m)))],
    ];
  },
  misconceptions: [{ test: (p, { k }) => Math.abs(p[0]) < 10 && Math.abs(p[1] - crMax(k)) < 12, hint: () => [note([130, -38], 'negative angles too', 14)] }],
}));

type HS = { kind: MechKind; motors: number[] };
const HS_ALL: HS[] = [
  { kind: 'fourbar', motors: [0] }, { kind: 'fivebar', motors: [0] }, { kind: 'fivebar', motors: [0, 4] }, { kind: 'open2', motors: [0] },
  { kind: 'open2', motors: [0, 1] }, { kind: 'open3', motors: [0, 1] }, { kind: 'six', motors: [0] }, { kind: 'slidercrank', motors: [0] },
];
const hsLocked = (h: HS) => h.motors.length >= planarF(MECH[h.kind]);
P.push(defineProbe<{ hs: number[] }, number[]>({
  id: 'kinematics.structure-equation/held-still', concept: 'kinematics.structure-equation', pattern: 'pick-picture', prompt: 'Pick every mechanism its motors lock completely.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ hs: r.shuffle(HS_ALL.map((_, i) => i)).slice(0, 4) }), ({ hs }) => hs.some((i) => hsLocked(HS_ALL[i]!)) && hs.some((i) => !hsLocked(HS_ALL[i]!))),
  scene: () => scene2([-6, -2.6, 6, 3.4], txt([0, 2.2], 'all joints fixed?', 28), ...motorEl([-2.2, 0.4], 2), txt([0.8, 0.4], 'motor holds joint', 18)),
  widget: ({ hs }) => ({ k: 'pick', options: hs.map((i) => mechCard(HS_ALL[i]!.kind, [], [], HS_ALL[i]!.motors)) }),
  truth: ({ hs }) => hs.map((h, i) => (hsLocked(HS_ALL[h]!) ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.2], 'motors ≥ freedoms', 22)],
  hints: () => [
    [note([0, -0.6], 'count loop freedoms', 15)],
    [note([0, -1.2], 'each motor: −1', 15)],
    [note([0, -1.8], 'locked: motors ≥ F', 15)],
    [note([0, -2.3], 'five-bar: F = 2', 15)],
  ],
  misconceptions: [{ test: (p, { hs }) => p.some((i) => !hsLocked(HS_ALL[hs[i]!]!)), hint: () => [note([3.6, 0.9], 'spare freedom left', 14)] }],
}));

// ═════════════ kinematics.gruebler ═════════════
// N counts the moving links only (the ground is not a link here); a pin where three bodies meet is 2 joints.
const GRF = 'F = 3(N − g) + Σf';
const GR_K: MechKind[] = ['fourbar', 'fivebar', 'triangle', 'six', 'slidercrank', 'open3', 'rpr3', 'rpr2', 'pin3'];
const GRV: View = [-1.4, -1.3, 12.6, 6.0];
const GRO: V2 = [0.2, 0.4];
const grGround = (kind: MechKind): number[] => ({ open2: [0], open3: [0], fourbar: [0, 3], fivebar: [0, 4], triangle: [0, 2], slidercrank: [0], six: [0, 3, 6], rpr3: [0, 1, 2], rpr2: [0, 1], rr2: [0, 1], rr3: [0, 1, 2], pin3: [0, 3, 5] } as Record<MechKind, number[]>)[kind];
P.push(defineProbe<{ kind: MechKind }, number>({
  id: 'kinematics.gruebler/planar-count', concept: 'kinematics.gruebler', pattern: 'count', prompt: 'How many freedoms does this planar linkage have?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(GR_K) }),
  scene: ({ kind }) => scene2(GRV, ...mechEls(kind, GRO, 1.5), txt([9.3, 4.6], GRF, 22), txt([9.3, 3.7], 'N: moving links', 14, 'fixed'), txt([9.3, 3.1], 'g: joints', 14, 'fixed'),
    txt([9.3, 2.5], 'f = 1 each', 14, 'fixed'), ...(MECH[kind].shared ? [...sharedPin([8.45, -0.4], 'fixed', 0.13), txt([9.5, -0.4], 'three bodies', 14, 'fixed')] : [])),
  widget: () => ({ k: 'count', max: 6, start: 5 }),
  truth: ({ kind }) => planarF(MECH[kind]),
  reveal: ({ kind }) => {
    // the same count as a tally: +3 for every moving link, −2 for every (one-freedom) joint
    const m = MECH[kind], k = 0.12, y0 = -1.0, up = 3 * m.N * k;
    return [truthText([9.3, 1.2], `3(${m.N} − ${m.g}) + ${m.sumf} = ${planarF(m)}`, 20),
      { k: 'bar', x: 6.0, y0, h: up, w: 0.45, role: 'truth', label: `+${3 * m.N}` }, { k: 'bar', x: 6.6, y0: y0 + up, h: -2 * m.g * k, w: 0.45, role: 'truth', label: `−${2 * m.g}` },
      { k: 'bar', x: 7.2, y0, h: Math.max(planarF(m) * k, 0.02), w: 0.45, role: 'truth', label: `${planarF(m)}` }, seg([5.6, y0], [7.6, y0], 'truth', 1.5)];
  },
  hints: ({ kind }) => { const m = MECH[kind], gp = grGround(kind).map((i) => ad(GRO, sc(MP[kind][i]!, 1.5))); return [
    [...gp.map((q) => ring(q, 0.55)), note([3, -0.9], 'ground: not counted', 14)],
    m.shared ? [ring(ad(GRO, sc(MP[kind][m.shared[0]!]!, 1.5)), 0.5), note([9.3, 1.9], 'pin of 3 = 2', 15)] : [note([9.3, 1.9], 'ground stays still', 15)],
    [note([9.3, 1.3], `N = ${m.N}, g = ${m.g}`, 18)],
    [note([9.3, 0.6], `3(${m.N} − ${m.g}) = ${n(3 * (m.N - m.g))}`, 18)],
  ]; },
  misconceptions: [
    { test: (v, { kind }) => v !== planarF(MECH[kind]) && v === spatialF(MECH[kind]), hint: () => [note([9.3, -0.2], 'plane: use 3', 14)] },
    { test: (v, { kind }) => { const m = MECH[kind]; return v !== planarF(m) && v === 3 * (m.N + 1 - m.g) + m.sumf; }, hint: () => [note([9.3, -0.7], 'ground does not move', 14)] },
    { test: (v, { kind }) => { const m = MECH[kind]; return !!m.shared && v !== planarF(m) && v === pinOnceF(m); }, hint: () => [note([9.3, -0.7], 'pin joins three links', 14)] },
  ],
}));

const BY_F: MechKind[][] = [['triangle', 'rr3'], ['fourbar', 'six', 'slidercrank', 'pin3'], ['fivebar', 'open2'], ['open3', 'rpr3', 'rpr2']];
P.push(defineProbe<{ F: number; opts: MechKind[] }, number>({
  id: 'kinematics.gruebler/pick-mobility', concept: 'kinematics.gruebler', pattern: 'pick-picture', prompt: 'Which linkage has exactly this mobility?', difficulty: 2,
  generate: (r) => ({ F: r.int(0, 3), opts: r.shuffle(BY_F.map((ks) => r.pick(ks))) }),
  scene: ({ F }) => scene2([-6, -2.6, 6, 3.4], txt([0, 1.6], `F = ${F}`, 44), txt([0, 0.3], GRF, 20, 'fixed'), txt([-3.6, -0.4], 'N: moving links', 13, 'fixed'),
    txt([3.6, -0.4], 'collar: slide joint', 13, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => mechCard(k)) }),
  truth: ({ F, opts }) => opts.findIndex((k) => planarF(MECH[k]) === F),
  reveal: ({ F, opts }) => { const m = MECH[opts.find((k) => planarF(MECH[k]) === F)!]; return [truthText([0, -1.1], `3(${m.N} − ${m.g}) + ${m.sumf} = ${F}`, 20)]; },
  hints: () => [
    [note([0, -0.95], 'count each card', 15)],
    [note([0, -1.45], 'ground: not counted', 15)],
    [note([0, -1.95], 'F = Σf − 3·loops', 15)],
    [note([0, -2.4], 'four-bar: 4 − 3', 15)],
  ],
  misconceptions: [
    { test: (c, { F, opts }) => !!MECH[opts[c]!].shared && pinOnceF(MECH[opts[c]!]) === F, hint: () => [note([4, 2.6], 'pin joins three links', 14)] },
    { test: (c, { F, opts }) => planarF(MECH[opts[c]!]) === F + 1, hint: () => [note([4, 2.6], 'one too free', 14)] },
    { test: (c, { F, opts }) => planarF(MECH[opts[c]!]) === F - 1, hint: () => [note([4, 2.6], 'one too stiff', 14)] },
  ],
}));

type JL = 'R' | 'P' | 'U' | 'S';
const JF: Record<JL, number> = { R: 1, P: 1, U: 2, S: 3 };
const jointTag = (at: V2, l: string, role: R2 = 'given'): El2[] => [circ(at, 0.34, 'fixed', false, true), circ(at, 0.34, role), txt(at, l, 19, role)];
const SCV2: View = [-1.4, -1.3, 12.6, 6.0];
const scPts = (closed: boolean) => (closed ? MP.fourbar : MP.open3).map((q) => ad([0.4, 0.4], sc(q, 1.55)));
/** Links with a ball joint at both ends: each can spin about its own line without moving anything else. */
const scIdle = (js: readonly JL[]) => js.slice(0, -1).map((j, i) => (j === 'S' && js[i + 1] === 'S' ? i : -1)).filter((i) => i >= 0);
P.push(defineProbe<{ closed: boolean; js: JL[] }, number>({
  id: 'kinematics.gruebler/spatial-count', concept: 'kinematics.gruebler', pattern: 'count', prompt: 'How many freedoms does this spatial linkage have?', difficulty: 3,
  generate: (r) => until(r, (r) => { const closed = r() < 0.7; return { closed, js: Array.from({ length: closed ? 4 : 3 }, (_, i) => r.pick((i === 0 || (closed && i === 3) ? ['R', 'U', 'S'] : ['R', 'P', 'U', 'S']) as JL[])) }; },
    ({ closed, js }) => { const s = js.reduce((t, j) => t + JF[j], 0), F = closed ? s - 6 : s; return F >= 1 && F <= 7; }),
  scene: ({ closed, js }) => {
    const p = scPts(closed);
    return scene2(SCV2, ...groundPivot(p[0]!, 1.4), ...(closed ? groundPivot(p[3]!, 1.4) : []),
      ...p.slice(1).map((q, i) => barEl(p[i]!, q, 'given', 7)), ...(closed ? [] : [dot(p[3]!, 'accent', 6)]),
      ...js.flatMap((j, i) => jointTag(p[i]!, j)), txt([9.3, 4.6], 'F = 6(N − g) + Σf', 22), txt([9.3, 3.7], 'letters: joint types', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ closed, js }) => js.reduce((t, j) => t + JF[j], 0) - (closed ? 6 : 0),
  reveal: ({ closed, js }) => {
    const p = scPts(closed), idle = scIdle(js);
    return [truthText([9.3, 1.0], `${closed ? '−6' : '0'} + ${js.reduce((t, j) => t + JF[j], 0)} = ${js.reduce((t, j) => t + JF[j], 0) - (closed ? 6 : 0)}`, 22),
      ...idle.flatMap((i) => { const m = mid(p[i]!, p[i + 1]!), a = ang(df(p[i + 1]!, p[i]!)) + PI / 2; return turnArrow(m, 0.45, a + 0.4, a + 2 * PI - 0.4, 'truth', undefined); }),
      ...(idle.length ? [truthText([9.3, 0.3], `incl. ${idle.length} idle spin${idle.length > 1 ? 's' : ''}`, 16)] : [])];
  },
  hints: ({ closed }) => [
    scPts(closed).slice(0, closed ? 4 : 3).map((q) => ring(q, 0.55)),
    [note([9.3, 3.0], 'R,P 1 · U 2 · S 3', 16)],
    [note([9.3, 2.4], closed ? 'N = 3, g = 4' : 'N = 3, g = 3', 16)],
    [note([9.3, 1.8], closed ? '6(3 − 4) = −6' : '6(3 − 3) = 0', 16)],
  ],
  misconceptions: [
    { test: (v, { closed, js }) => closed && v === js.reduce((t, j) => t + JF[j], 0) - 3, hint: () => [note([9.3, 0.2], 'space: use 6', 14)] },
    { test: (v, { closed, js }) => closed && v === js.reduce((t, j) => t + JF[j], 0), hint: () => [note([9.3, -0.4], 'loop takes six', 14)] },
  ],
}));

// ═════════════ kinematics.gruebler-dependence ═════════════
const GD_K: MechKind[] = ['fourbar', 'fivebar', 'six', 'triangle', 'slidercrank', 'rpr2', 'rpr3'];
const GDO: V2 = [-6.3, 0.9];
/** Every hinge pin of a planar linkage drawn as ⊙: its axis points out of the page, so all pins are parallel. */
const pinDots = (kind: MechKind, o: V2, s: number, role: R2): El2[] => MP[kind].flatMap((q) => { const c = ad(o, sc(q, s)); return [circ(c, 0.2, role), dot(c, role, 3)]; });
P.push(defineProbe<{ kind: MechKind }, number>({
  id: 'kinematics.gruebler-dependence/spatial-fourbar', concept: 'kinematics.gruebler-dependence', pattern: 'set-value', prompt: 'What does the spatial count give here?', difficulty: 3,
  generate: (r) => ({ kind: r.pick(GD_K) }),
  scene: ({ kind }) => scene2([-7.4, -1.6, 4.4, 4.6], { k: 'numberline', from: -6, to: 3, step: 1, role: 'fixed' },
    ...mechEls(kind, GDO, 0.85), txt([0.6, 3.9], 'F = 6(N − g) + Σf', 22), txt([0.6, 3.1], 'planar linkage, f = 1', 14, 'fixed')),
  widget: () => ({ k: 'value', min: -6, max: 3, step: 1, start: 2, display: 'numberline' }),
  truth: ({ kind }) => spatialF(MECH[kind]),
  reveal: ({ kind }) => [truthPoint([spatialF(MECH[kind]), 0]), truthText([0.6, 1.0], `count ${n(spatialF(MECH[kind]))}, really ${planarF(MECH[kind])}`, 18),
    ...pinDots(kind, GDO, 0.85, 'truth'), truthText([-4.9, 4.15], 'all pins ∥', 15), truthText([0.6, 2.2], 'same 3 repeated', 16)],
  hints: ({ kind }) => { const m = MECH[kind]; return [
    [box([0.6, 3.9], 6.2, 0.8)],
    [note([0.6, 2.5], '6 per moving link', 15)],
    [note([0.6, 1.9], `N = ${m.N}, g = ${m.g}`, 17)],
    [note([0.6, 1.3], `6(${m.N} − ${m.g}) = ${n(6 * (m.N - m.g))}`, 17)],
  ]; },
  misconceptions: [{ test: (v, { kind }) => v !== spatialF(MECH[kind]) && v === planarF(MECH[kind]), hint: () => [note([-4, 3.9], 'spatial uses 6', 14)] }],
}));

type CW = MechKind | 'rssr';
const cwCard = (k: CW): Scene2 => (k === 'rssr'
  ? scene2(MCARD, ...mechEls('fourbar'), ...(['R', 'S', 'S', 'R'] as JL[]).flatMap((j, i) => jointTag(MP.fourbar[i]!, j)), txt([-0.3, 3.05], 'spatial', 15, 'fixed'))
  : mechCard(k, [txt([-0.3, 3.05], 'planar', 15, 'fixed')]));
P.push(defineProbe<{ opts: CW[] }, number>({
  id: 'kinematics.gruebler-dependence/count-wrong', concept: 'kinematics.gruebler-dependence', pattern: 'pick-picture', prompt: 'Which linkage does the spatial count misjudge?', difficulty: 3,
  generate: (r) => ({ opts: r.shuffle(['open2', 'open3', 'rssr', r.pick(['fourbar', 'fivebar', 'six', 'slidercrank'] as MechKind[])] as CW[]) }),
  scene: () => scene2([-6, -2.6, 6, 3.4], txt([0, 2.0], 'F = 6(N − g) + Σf', 30), txt([0, 0.9], 'assumes independent joints', 18, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(cwCard) }),
  truth: ({ opts }) => opts.findIndex((k) => k !== 'rssr' && k !== 'open2' && k !== 'open3'),
  reveal: () => [truthText([0, -0.4], 'planar loop: dependent', 20)],
  hints: () => [
    [note([0, -0.4], 'find the loops', 15)],
    [note([0, -1.0], 'open chains: fine', 15)],
    [...mechEls('fourbar', [-5.6, -2.2], 0.5, 'hint'), ...pinDots('fourbar', [-5.6, -2.2], 0.5, 'hint'), note([-4.85, -0.45], 'all pins ∥', 14)],
    [box([-4.85, -1.7], 2.3, 1.7), note([2.9, -1.6], 'same 3 repeated', 15), note([2.9, -2.2], 'S joints: general', 15)],
  ],
  misconceptions: [
    { test: (c, { opts }) => opts[c] === 'rssr', hint: () => [note([4, 2.9], 'count 2 = 1 + spin', 14)] },
    { test: (c, { opts }) => opts[c] === 'open2' || opts[c] === 'open3', hint: () => [note([4, 2.9], 'no loop: count fine', 14)] },
  ],
}));

const TH = { A: [-1.4, 0, 0.35] as V3, B: [-0.9, 0, 1.75] as V3, C: [1.0, 0, 2.05] as V3, D: [1.4, 0, 0.35] as V3 };
const TH_P = [TH.A, TH.B, TH.C, TH.D];
const thAxes = (tilt: boolean, tw: number[]): V3[] => TH_P.map((_, i) => (tilt ? v3(normalize(mulV(mul(rotX(tw[2 * i]! * DEG), rotZ(tw[2 * i + 1]! * DEG)), [0, 1, 0]))) : [0, 1, 0]));
const TH_V = cam(5.6, [0, 0.2, 1.1], -0.55, 0.32);
P.push(defineProbe<{ tilt: boolean; tw: number[] }, number>({
  id: 'kinematics.gruebler-dependence/tilted-hinges', concept: 'kinematics.gruebler-dependence', pattern: 'pick-picture', prompt: 'Look at the hinges. Can this loop move?', difficulty: 3,
  generate: (r) => ({ tilt: r() < 0.5, tw: Array.from({ length: 8 }, () => r.sign() * r.int(20, 40)) }),
  scene: ({ tilt, tw }) => {
    const ax = thAxes(tilt, tw);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'segment3', a: ad3(TH.A, [-0.3, 0, -0.3]), b: ad3(TH.D, [0.3, 0, -0.3]), role: 'fixed', width: 8 },
      { k: 'segment3', a: TH.A, b: ad3(TH.A, [0, 0, -0.3]), role: 'fixed', width: 8 }, { k: 'segment3', a: TH.D, b: ad3(TH.D, [0, 0, -0.3]), role: 'fixed', width: 8 },
      { k: 'arm3', joints: TH_P, role: 'given', width: 0.05 },
      ...ax.map((w, i): El3 => ({ k: 'segment3', a: ad3(TH_P[i]!, sc3(w, -0.5)), b: ad3(TH_P[i]!, sc3(w, 0.5)), role: 'accent', width: 7 })),
      t3(ad3(TH.C, [0.2, 0, 0.55]), 'hinge axes', 'accent'),
    ], TH_V);
  },
  widget: () => ({ k: 'choice', options: ['moves, F = 1', 'locked', 'moves, F = 2'].map((s) => textCard(s, 26)) }),
  truth: ({ tilt }) => (tilt ? 1 : 0),
  reveal: ({ tilt }) => [t3([0, 0, 2.45], tilt ? 'locked: 6(−1) + 4 = −2' : 'moves: 3(−1) + 4 = 1', 'truth')],
  hints: ({ tilt, tw }) => {
    const ax = thAxes(tilt, tw);
    return [
      [note3([0, 0, 3.1], 'look at hinges')],
      ax.map((w, i): El3 => ({ k: 'axis3', point: TH_P[i]!, dir: w, length: 2.2, role: 'hint' })),
      [note3([-2.0, 0, 2.6], 'parallel → planar count')],
      [note3([-2.0, 0, 2.2], 'tilted → spatial count')],
    ];
  },
  misconceptions: [
    { test: (c, { tilt }) => tilt && c !== 1, hint: () => [note3([2.2, 0, 0.6], 'axes not parallel')] },
    { test: (c, { tilt }) => !tilt && c === 1, hint: () => [note3([2.2, 0, 0.6], 'planar count holds')] },
  ],
}));

// ═════════════ kinematics.parallel-ik ═════════════
const PIK = { A: [0, 0] as V2, B: [5, 0] as V2, l: 2.3, h: 0.8 };
const PIKV: View = [-4, -1.6, 9, 5.2];
const pikQ = (C: V2, phi: number): [V2, V2] => [df(C, pol(PIK.h, phi)), ad(C, pol(PIK.h, phi))];
const pikSols = (C: V2, phi: number, k: number) => { const base = k ? PIK.B : PIK.A; return circX(base, PIK.l, pikQ(C, phi)[k]!, PIK.l).map((e) => ang(df(e, base))); };
P.push(defineProbe<{ C: V2; phi: number; k: number }, number>({
  id: 'kinematics.parallel-ik/meet-target', concept: 'kinematics.parallel-ik', pattern: 'set-angle', prompt: 'Turn the marked shoulder to meet the target.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ C: [r.pick([2, 2.5, 3]), r.pick([2.6, 3, 3.4])] as V2, phi: cl(r.pick([-20, -10, 0, 10, 20]) * DEG), k: r.int(0, 1) }), ({ C, phi, k }) => {
    const s = pikSols(C, phi, k), o = pikSols(C, phi, 1 - k);
    return s.length === 2 && o.length === 2 && angleDiff(s[0]!, s[1]!) > 30 * DEG && angleDiff(s[0]! + PI / 3, s[1]!) > 10 * DEG && s.every((a) => angleDiff(a, -PI / 2) > 15 * DEG);
  }),
  scene: ({ C, phi, k }) => {
    const Q = pikQ(C, phi), ob = k ? PIK.A : PIK.B, oq = Q[1 - k]!, base = k ? PIK.B : PIK.A;
    const oe = elbowOf(ob, PIK.l, PIK.l, oq, k ? -1 : 1)!;
    return scene2(PIKV, grid(1, 1), ...groundPivot(PIK.A), ...groundPivot(PIK.B), barEl(Q[0]!, Q[1]!, 'accent', 9), txt(ad(C, [0, 0.7]), 'target pose', 15, 'accent'),
      armEl([ob, oe, oq], 'given', 10, 0.55), ring(base, 0.45), txt(ad(base, [0, -0.9]), 'set this', 15), txt([-3.2, 4.6], 'links 2.3 each', 14, 'fixed'));
  },
  widget: ({ k }) => ({ k: 'angle', center: k ? PIK.B : PIK.A, start: -PI / 2, radius: PIK.l, snap: 5 * DEG }),
  truth: ({ C, phi, k }) => cl(pikSols(C, phi, k)[0]!),
  judge: (p, { C, phi, k }) => angOk(p, pikSols(C, phi, k), 7 * DEG),
  reveal: ({ C, phi, k }) => { const base = k ? PIK.B : PIK.A, q = pikQ(C, phi)[k]!; return circX(base, PIK.l, q, PIK.l).map((e) => armEl([base, e, q], 'truth', 8)); },
  hints: ({ C, phi, k }) => {
    const q = pikQ(C, phi)[k]!, base = k ? PIK.B : PIK.A;
    return [
      [ring(q, 0.4)],
      [note([7.2, 4.6], 'elbow l from both', 15)],
      [circ(q, PIK.l, 'hint', true)],
      [circ(base, PIK.l, 'hint', true)],
    ];
  },
  misconceptions: [{ test: (p, { C, phi, k }) => angleDiff(p, ang(df(pikQ(C, phi)[k]!, k ? PIK.B : PIK.A))) < 8 * DEG, hint: () => [note([7.5, -1.0], 'elbow must bend', 14)] }],
}));

const ED_K: MechKind[] = ['open3', 'open2', 'fivebar', 'rpr3', 'rr2', 'rpr2'];
const isParallel = (k: MechKind) => MECH[k].legs >= 2;
P.push(defineProbe<{ kind: MechKind }, number>({
  id: 'kinematics.parallel-ik/easy-direction', concept: 'kinematics.parallel-ik', pattern: 'pick-picture', prompt: 'Which problem is easy for this machine?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(ED_K) }),
  scene: ({ kind }) => scene2([-3.4, -1.4, 10.4, 5.6], ...mechEls(kind, [1.6, 0.3], 1.55)),
  widget: () => ({ k: 'choice', options: ['joints → pose', 'pose → joints', 'equally hard'].map((s) => textCard(s, 26)) }),
  truth: ({ kind }) => (isParallel(kind) ? 1 : 0),
  reveal: ({ kind }) => [truthText([8, 4.6], isParallel(kind) ? 'legs solve separately' : 'one product', 20)],
  hints: ({ kind }) => (isParallel(kind)
    ? [[ring(ad([1.6, 0.3], sc(MP[kind][kind === 'fivebar' ? 2 : 3]!, 1.55)), 0.7)], [note([8, 3.8], 'pose given: split', 15)], [note([8, 3.2], 'each leg alone', 15)], [note([8, 2.6], 'joints → pose: loop', 15)]]
    : [[ring(ad([1.6, 0.3], sc(MP[kind][0]!, 1.55)), 0.7)], [note([8, 3.8], 'joints given: multiply', 15)], [note([8, 3.2], 'one chain: product', 15)], [note([8, 2.6], 'pose → joints: roots', 15)]]),
  misconceptions: [{ test: (c) => c === 2, hint: () => [note([8, 1.8], 'one is easier', 14)] }],
}));

const ccLegs = (n: number, kinds: boolean[]) => {
  const bx = Array.from({ length: n }, (_, i) => 0.4 + (7.2 * i) / (n - 1)), px = Array.from({ length: n }, (_, i) => 2.5 + (3 * i) / (n - 1));
  return bx.map((x, i) => {
    const b: V2 = [x, 0], t: V2 = [px[i]!, 3.4], d = d2(b, t), l = d / 2 + 0.15;
    return { b, t, rr: kinds[i]!, e: kinds[i] ? elbowOf(b, l, l, t, t[0] >= b[0] ? 1 : -1)! : null };
  });
};
// The platform moves; a leg's inverse needs only its own platform pivot, so only legs whose pivot moved must change.
type WlMove = { kind: 'turn'; c: V2; a: number } | { kind: 'slide'; d: V2 };
const WLV: View = [-2.2, -1.0, 10.2, 5.8];
const wlMove = (m: WlMove, p: V2): V2 => (m.kind === 'turn' ? ad(m.c, rot(m.a, df(p, m.c))) : ad(p, m.d));
const wlMoved = (n: number, kinds: boolean[], m: WlMove) => ccLegs(n, kinds).map((g, i) => (d2(wlMove(m, g.t), g.t) > 1e-6 ? i : -1)).filter((i) => i >= 0);
const WL_ENDS: [V2, V2] = [[2.1, 3.4], [5.9, 3.4]];
P.push(defineProbe<{ n: number; kinds: boolean[]; m: WlMove }, number[]>({
  id: 'kinematics.parallel-ik/which-legs', concept: 'kinematics.parallel-ik', pattern: 'pick-picture', prompt: 'The platform moves. Which legs must change?', difficulty: 2,
  generate: (r) => {
    const n = r.int(2, 4), kinds = Array.from({ length: n }, () => r() < 0.5), legs = ccLegs(n, kinds), u = r();
    const a = cl(r.sign() * r.pick([15, 20, 25]) * DEG);
    const m: WlMove = u < 0.65 ? { kind: 'turn', c: legs[r.int(0, n - 1)]!.t, a }
      : u < 0.85 ? { kind: 'turn', c: n === 3 ? [3.2, 3.4] : [4, 3.4], a } : { kind: 'slide', d: r.pick([[0.8, 0.8], [-0.8, 0.8], [0, 0.9], [0.7, 1.0]] as V2[]) };
    return { n, kinds, m };
  },
  scene: ({ n, kinds, m }) => {
    const legs = ccLegs(n, kinds), e2 = WL_ENDS.map((p) => wlMove(m, p)) as [V2, V2];
    return scene2(WLV, seg([-0.6, -0.36], [8.6, -0.36], 'fixed', 3), barEl(WL_ENDS[0], WL_ENDS[1], 'given', 11), { ...seg(e2[0], e2[1], 'accent', 9), opacity: 0.45 } as El2,
      txt(ad(mid(e2[0], e2[1]), [0, 0.75]), 'new pose', 15, 'accent'),
      ...(m.kind === 'turn' ? [dot(m.c, 'accent', 7), ...turnArrow(m.c, 1.3, m.c[0] > 4 ? PI : 0, (m.c[0] > 4 ? PI : 0) + m.a * 2, 'accent')] : [arrow(ad(WL_ENDS[1], [0.3, 0]), ad(ad(WL_ENDS[1], [0.3, 0]), sc(m.d, 1.2)), 'accent')]),
      ...legs.flatMap((g, i) => [...groundPivot(g.b, 0.9), ...(g.e ? [barEl(g.b, g.e), barEl(g.e, g.t), hingeEl(g.e)] : legEl(g.b, g.t)), hingeEl(g.b), hingeEl(g.t),
        txt(ad(lerp2(g.b, g.t, 0.3), [i < n / 2 ? -0.55 : 0.55, 0]), `${i + 1}`, 17)]));
  },
  widget: ({ n }) => ({ k: 'pick', options: Array.from({ length: n }, (_, i) => textCard(`leg ${i + 1}`, 30)) }),
  truth: ({ n, kinds, m }) => wlMoved(n, kinds, m),
  reveal: ({ n, kinds, m }) => { const legs = ccLegs(n, kinds), mv = wlMoved(n, kinds, m); return legs.flatMap((g, i) => (mv.includes(i)
    ? [arrow(g.t, wlMove(m, g.t), 'truth', undefined, 3), seg(g.b, wlMove(m, g.t), 'truth', 2, true)]
    : [{ ...ring(g.t, 0.35), role: 'truth' as const }, truthText(ad(g.t, [0, 0.75]), 'stays put', 14)])); },
  hints: ({ n, kinds, m }) => { const legs = ccLegs(n, kinds); return [
    [...legs.map((g) => ring(g.t, 0.32)), note([8.6, 5.2], 'own pivot only', 14)],
    [...legs.map((g) => mark(wlMove(m, g.t))), note([8.6, 4.6], 'compare old, new', 14)],
    m.kind === 'turn' ? [ring(m.c, 0.45), note(ad(m.c, [0, -0.8]), 'centre stays', 14)] : [note([8.6, 4.0], 'slide moves all', 14)],
    legs.filter((g) => d2(wlMove(m, g.t), g.t) > 1e-6).map((g) => nudge(g.t, wlMove(m, g.t))),
  ]; },
  misconceptions: [
    { test: (p, { n, kinds, m }) => p.some((i) => !wlMoved(n, kinds, m).includes(i)), hint: () => [note([8.6, 0.8], 'its pivot stays put', 14)] },
    { test: (p, { n, kinds, m }) => wlMoved(n, kinds, m).some((i) => !p.includes(i)), hint: () => [note([8.6, 0.8], 'its pivot moved too', 14)] },
  ],
}));

// ═════════════ kinematics.four-bar ═════════════
const F4 = { A: [0, 0] as V2, D: [5, 0] as V2, a: 1.6, b: 4.4, c: 3 };
const F4V: View = [-3.4, -1.5, 8.4, 4.7];
const f4Pose = (th: number) => { const C = ad(F4.A, pol(F4.a, th)), E = circX(C, F4.b, F4.D, F4.c)[0]!; return { C, E, psi: ang(df(E, F4.D)) }; };
P.push(defineProbe<{ th0: number; dl: number }, number>({
  id: 'kinematics.four-bar/rocker-after-turn', concept: 'kinematics.four-bar', pattern: 'set-angle', prompt: 'The crank turned. Where does the rocker point?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ th0: cl(r.int(4, 12) * 15 * DEG), dl: cl(r.sign() * r.int(4, 8) * 5 * DEG) }), ({ th0, dl }) => angleDiff(f4Pose(th0).psi, f4Pose(th0 + dl).psi) > 10 * DEG),
  scene: ({ th0, dl }) => {
    const p0 = f4Pose(th0), C1 = f4Pose(th0 + dl).C;
    return scene2(F4V, ...groundPivot(F4.A), ...groundPivot(F4.D), seg(F4.A, F4.D, 'fixed', 1.5, true),
      seg(F4.A, p0.C, 'fixed', 3, true), seg(p0.C, p0.E, 'fixed', 3, true), seg(p0.E, F4.D, 'fixed', 3, true), txt(ad(mid(p0.C, p0.E), [0, 0.45]), 'before', 14, 'fixed'),
      barEl(F4.A, C1), hingeEl(C1), ...turnArrow(F4.A, 0.9, th0, th0 + dl, 'accent', `${Math.round(Math.abs(dl) / DEG)}°`));
  },
  widget: () => ({ k: 'angle', center: F4.D, start: -0.8, radius: F4.c, snap: 2 * DEG }),
  truth: ({ th0, dl }) => cl(f4Pose(th0 + dl).psi),
  tolerance: 6 * DEG,
  reveal: ({ th0, dl }) => { const p = f4Pose(th0 + dl); return [seg(p.C, p.E, 'truth', 5), seg(p.E, F4.D, 'truth', 5), truthPoint(p.E)]; },
  hints: ({ th0, dl }) => {
    const C1 = f4Pose(th0 + dl).C;
    return [
      [ring(C1, 0.4)],
      [note(ad(C1, [0.4, 0.8]), 'coupler keeps length', 14)],
      [circ(C1, F4.b, 'hint', true)],
      [circ(F4.D, F4.c, 'hint', true)],
    ];
  },
  misconceptions: [
    { test: (p, { th0, dl }) => angleDiff(p, f4Pose(th0).psi + dl) < 6 * DEG, hint: () => [note([6.6, -1.0], 'not same turn', 14)] },
    { test: (p, { th0 }) => angleDiff(p, f4Pose(th0).psi) < 5 * DEG, hint: () => [note([6.6, -1.0], 'rocker must move', 14)] },
  ],
}));

// The four bars by role: input (driven by the motor), coupler (joins the two moving hinges), output, and the ground as bar 4.
type NbName = 'input' | 'coupler' | 'output' | 'ground';
interface Nb { th: number; mir: boolean; name: NbName; tilt: number; dy: number }
const nbBars = ({ th, mir, tilt, dy }: Nb): Record<NbName, [V2, V2]> => {
  const p = f4Pose(th), m = (q: V2): V2 => ad(rot(tilt * DEG, df(mir ? [F4.D[0] - q[0], q[1]] : q, [2.5, 0])), [2.5, dy]);
  return { input: [m(F4.A), m(p.C)], coupler: [m(p.C), m(p.E)], output: [m(p.E), m(F4.D)], ground: [m(F4.A), m(F4.D)] };
};
const nbNearest = (q: V2, i: Nb): NbName => { const B = nbBars(i); return (Object.keys(B) as NbName[]).reduce((b, k) => (segDist(q, ...B[k]) < segDist(q, ...B[b]) ? k : b), 'input'); };
const nbJudge = (q: V2, i: Nb) => { const B = nbBars(i), e = segDist(q, ...B[i.name]); return { ok: e <= 0.3 && nbNearest(q, i) === i.name, err: e }; };
const NB_NOTE: Record<NbName, string> = { input: 'bar at motor', coupler: 'never touches ground', output: 'other grounded bar', ground: 'the dashed line' };
P.push(defineProbe<Nb, V2>({
  id: 'kinematics.four-bar/name-the-bars', concept: 'kinematics.four-bar', pattern: 'place-point', prompt: 'Tap the named bar.', difficulty: 1,
  promptFor: ({ name }) => `Tap the ${name} bar.`,
  generate: (r) => until(r, (r) => ({ th: cl(r.pick([60, 75, 90, 105, 120, 135]) * DEG), mir: r() < 0.5, name: r.pick<NbName>(['input', 'coupler', 'output', 'ground']), tilt: r.pick([-12, -6, 0, 6, 12]), dy: r.pick([-0.6, 0, 0.6]) }),
    (i) => { const [a, b] = nbBars(i)[i.name], t = mid(a, b); return !nbJudge(ad(t, [1.5, -1.5]), i).ok; }),
  scene: (i) => {
    const B = nbBars(i);
    return scene2([-3.4, -1.5, 8.4, 4.7], ...groundPivot(B.ground[0]), ...groundPivot(B.ground[1]), seg(B.ground[0], B.ground[1], 'fixed', 2, true),
      barEl(...B.input), barEl(...B.coupler), barEl(...B.output), ...[B.input[0], B.coupler[0], B.coupler[1], B.output[1]].map((q) => hingeEl(q)),
      ...motorEl(B.input[0]), txt(ad(B.input[0], [0, -0.75]), 'motor', 13, 'accent'), txt([6.8, 4.1], `find: ${i.name}`, 20, 'accent'));
  },
  widget: () => ({ k: 'point', start: [-2.6, 3.9] as V2, snap: 0.05 }),
  truth: (i) => { const [a, b] = nbBars(i)[i.name]; return c2(mid(a, b)); },
  judge: (q, i) => nbJudge(q, i),
  reveal: (i) => { const B = nbBars(i); return (Object.keys(B) as NbName[]).map((k) => truthText(ad(mid(...B[k]), k === 'ground' ? [0, -0.5] : [0, 0.45]), k, 15)); },
  hints: (i) => {
    const B = nbBars(i);
    return [
      [ring(B.input[0], 0.5), note([6.8, 3.4], 'motor drives input', 14)],
      [ring(B.ground[0], 0.4), ring(B.ground[1], 0.4), note([6.8, 2.8], 'touches ground?', 14)],
      [ring(B.coupler[0], 0.35), ring(B.coupler[1], 0.35), note([6.8, 2.2], 'coupler joins both', 14)],
      [note([6.8, 1.6], NB_NOTE[i.name], 14), note([6.8, 1.0], 'ground is bar 4', 14)],
    ];
  },
  misconceptions: [
    { test: (q, i) => i.name === 'ground' && nbNearest(q, i) !== 'ground', hint: () => [note([6.8, 0.2], 'ground is bar 4', 14)] },
    { test: (q, i) => i.name === 'input' && nbNearest(q, i) === 'output', hint: () => [note([6.8, 0.2], 'input carries the motor', 14)] },
    { test: (q, i) => i.name === 'output' && nbNearest(q, i) === 'input', hint: () => [note([6.8, 0.2], 'output is driven', 14)] },
    { test: (q, i) => i.name === 'coupler' && nbNearest(q, i) !== 'coupler', hint: () => [note([6.8, 0.2], 'coupler touches no ground', 14)] },
  ],
}));

// The book-style reference pose: both chains upright, ground hinges at (−r, 0) and (r, h), coupler hinges above them.
interface Rf { r: number; h: number; l1: number; l2: number }
const rfHinges = ({ r, h, l1, l2 }: Rf): V2[] => [[-r, 0], [-r, l1], [r, h], [r, h + l2]];
const rfEls = (f: Rf, role: R2 = 'given'): El2[] => { const H = rfHinges(f); return [...groundPivot(H[0]!), ...groundPivot(H[2]!), barEl(H[0]!, H[1]!, role), barEl(H[1]!, H[3]!, role), barEl(H[2]!, H[3]!, role), ...H.map((q) => hingeEl(q, role))]; };
P.push(defineProbe<Rf & { k: number }, V2>({
  id: 'kinematics.four-bar/hinge-twist', concept: 'kinematics.four-bar', pattern: 'place-point', prompt: 'Place v of the marked hinge’s twist.', difficulty: 3,
  generate: (r) => ({ r: r.pick([1, 1.5, 2]), h: r.pick([-1, -0.5, 0.5, 1]), l1: r.pick([2, 2.5, 3]), l2: r.pick([1.5, 2, 2.5]), k: r.int(0, 3) }),
  scene: (f) => {
    const q = rfHinges(f)[f.k]!;
    return scene2([-5.5, -3.2, 6, 4.6], grid(1, 1), ...rfEls(f), dot([0, 0], 'given', 6), txt([-0.35, -0.4], 'S', 15),
      circ(q, 0.3, 'accent'), txt(ad(q, [q[0] < 0 ? -0.6 : 0.6, 0.35]), 'q', 18, 'accent'), txt([3.9, 4.0], 'ξ = (v, 1)', 17), txt([3.9, 3.3], 'ω out of page', 13, 'fixed'));
  },
  widget: () => ({ k: 'point', start: [-4.5, -2.5] as V2, snap: 0.5 }),
  truth: (f) => { const q = rfHinges(f)[f.k]!; return c2([q[1], -q[0]]); },
  tolerance: 0.25,
  reveal: (f) => { const q = rfHinges(f)[f.k]!, v: V2 = [q[1], -q[0]]; return [arrow([0, 0], v, 'truth', undefined, 3), truthPoint(c2(v), `v = (${n(v[0])}, ${n(v[1])})`)]; },
  hints: (f) => {
    const q = rfHinges(f)[f.k]!, a = ang(q);
    return [
      [ring(q, 0.45), note([3.9, 2.6], `q = (${n(q[0])}, ${n(q[1])})`, 14)],
      [arrow([0, 0], q, 'hint', undefined, 2.5), note([3.9, 2.0], 'v = −ω × q', 14)],
      [...turnArrow([0, 0], 0.9, a, a - PI / 2, 'hint', '−90°'), note([3.9, 1.4], 'turn q clockwise', 14)],
      [note([3.9, 0.8], 'v = (q_y, −q_x)', 14)],
    ];
  },
  misconceptions: [
    { test: (p, f) => { const q = rfHinges(f)[f.k]!; return d2(p, [-q[1], q[0]]) < 0.3; }, hint: () => [note([3.9, 0.0], 'turn the other way', 14)] },
    { test: (p, f) => d2(p, rfHinges(f)[f.k]!) < 0.3, hint: () => [note([3.9, 0.0], 'v is not q', 14)] },
  ],
}));

// Both chains carry the same coupler, so its turn is the sum of the angles along either chain.
interface Cs4 extends Rf { th11: number }
const csPose = (f: Cs4) => {
  const H = rfHinges(f), b = d2(H[1]!, H[3]!), P1 = ad(H[0]!, rot(f.th11 * DEG, df(H[1]!, H[0]!)));
  const X = circX(P1, b, H[2]!, f.l2), P2 = X.length ? X.reduce((best, x) => (d2(x, H[3]!) < d2(best, H[3]!) ? x : best)) : null;
  if (!P2) return null;
  const phi = wrapDeg((ang(df(P2, P1)) - ang(df(H[3]!, H[1]!))) / DEG), t21 = wrapDeg((ang(df(P2, H[2]!)) - ang(df(H[3]!, H[2]!))) / DEG);
  const a11 = Math.round(f.th11), a12 = Math.round(phi - f.th11), a21 = Math.round(t21);
  return { H, P1, P2, phi, a11, a12, a21, a22: a11 + a12 - a21 };
};
P.push(defineProbe<Cs4, number>({
  id: 'kinematics.four-bar/coupler-angle-sum', concept: 'kinematics.four-bar', pattern: 'set-value', prompt: 'Set θ₂₂ so both chains agree.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ r: r.pick([1.5, 2]), h: r.pick([-0.5, 0, 0.5]), l1: r.pick([2.5, 3]), l2: r.pick([2, 2.5]), th11: r.sign() * r.pick([20, 30, 40]) }),
    (f) => { const c = csPose(f); return !!c && Math.abs(c.phi) >= 8 && Math.abs(c.a12) >= 8 && Math.abs(c.a21) >= 8 && Math.abs(c.a22) >= 8 && Math.abs(c.a22) <= 80 && c.a22 !== c.a12; }),
  scene: (f) => {
    const c = csPose(f)!, [G1, , G2] = c.H;
    return scene2([-5.5, -1.6, 6.5, 5.2], ...rfEls(f, 'fixed').map((e) => ({ ...e, role: 'fixed' as const })),
      barEl(G1!, c.P1), barEl(c.P1, c.P2), barEl(G2!, c.P2), hingeEl(c.P1), hingeEl(c.P2),
      txt(jointLabel([G1!, c.P1, c.P2], 0, 1.0), `θ₁₁ = ${dg(c.a11)}`, 14), txt(jointLabel([G1!, c.P1, c.P2], 1, 1.0), `θ₁₂ = ${dg(c.a12)}`, 14),
      txt(jointLabel([G2!, c.P2, c.P1], 0, 1.0), `θ₂₁ = ${dg(c.a21)}`, 14), txt(jointLabel([G2!, c.P2, c.P1], 1, 1.0), 'θ₂₂ = ?', 14, 'accent'), txt([4.6, 4.7], 'grey: reference pose', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -90, max: 90, step: 1, display: 'slider' }),
  truth: (f) => csPose(f)!.a22,
  tolerance: 2,
  // the coupler heading that chain 2 would give with this θ₂₂
  live: (f, v) => { const c = csPose(f)!, H = c.H, a = ang(df(H[3]!, H[1]!)) + (c.a21 + v) * DEG; return [arrow(c.P2, ad(c.P2, pol(1.4, a)), 'pred', undefined, 3)]; },
  reveal: (f) => { const c = csPose(f)!, a0 = ang(df(c.H[3]!, c.H[1]!)); return [seg(c.P1, ad(c.P1, pol(1.3, a0)), 'truth', 1.5, true), arcEl(c.P1, 1.0, a0, a0 + c.phi * DEG, 'truth'), truthText([4.6, 3.9], `φ = ${dg(c.a11 + c.a12)}`, 17), truthText([4.6, 3.2], `θ₂₂ = ${dg(c.a22)}`, 17)]; },
  hints: (f) => {
    const c = csPose(f)!, a0 = ang(df(c.H[3]!, c.H[1]!));
    return [
      [ring(c.P1, 0.4), ring(c.P2, 0.4), note([4.6, 3.9], 'one coupler turn', 14)],
      [seg(c.P1, ad(c.P1, pol(1.3, a0)), 'hint', 1.5, true), arcEl(c.P1, 1.0, a0, a0 + c.phi * DEG, 'hint', 'φ'), note([4.6, 3.2], 'φ from reference', 14)],
      [note([4.6, 2.5], 'φ = θ₁₁ + θ₁₂', 14)],
      [note([4.6, 1.8], 'θ₂₂ = φ − θ₂₁', 14)],
    ];
  },
  misconceptions: [
    { test: (v, f) => { const c = csPose(f)!; return Math.abs(v - (c.a11 + c.a12 + c.a21)) <= 2; }, hint: () => [note([4.6, 1.1], 'subtract θ₂₁', 14)] },
    { test: (v, f) => Math.abs(v - csPose(f)!.a12) <= 2, hint: () => [note([4.6, 1.1], 'chains turn differently', 14)] },
  ],
}));

// The reference pose (all θ = 0) must already close the loop: both chains end on the coupler's hinges.
interface Ch { r: number; h: number; l1: number; l2: number; offs: number[] }
const chPose = (f: Ch, k: number) => {
  const H = rfHinges(f), b = d2(H[1]!, H[3]!), o = f.offs[k]!;
  // chain 2 leans by o degrees; the coupler keeps its length and its home heading from hinge 1
  const top = ad(H[2]!, rot(o * DEG, df(H[3]!, H[2]!))), cEnd = ad(H[1]!, sc(df(H[3]!, H[1]!), 1));
  return { H, top, cEnd, b, gap: d2(top, cEnd) };
};
P.push(defineProbe<Ch, number>({
  id: 'kinematics.four-bar/closed-home', concept: 'kinematics.four-bar', pattern: 'pick-picture', prompt: 'Which pose can be the reference pose?', difficulty: 2,
  generate: (r) => {
    const f = { r: r.pick([1.5, 2]), h: r.pick([-0.5, 0.5, 1]), l1: r.pick([2.5, 3]), l2: r.pick([2, 2.5]) };
    return { ...f, offs: r.shuffle([0, r.pick([-25, -20]), r.pick([15, 20]), r.pick([30, 35, -35])]) };
  },
  scene: (f) => { const H = rfHinges(f); return scene2([-6, -2.4, 6, 2.4], ...lenBar([-4.6, 1.4], f.l1, `chain 1: ${n(f.l1)}`, 'given', 14), ...lenBar([-4.6, 0.2], f.l2, `chain 2: ${n(f.l2)}`, 'given', 14),
    ...lenBar([0.8, 1.4], d2(H[1]!, H[3]!), `coupler: ${n(d2(H[1]!, H[3]!))}`, 'given', 14), txt([2.5, -1.2], 'θ = 0 everywhere', 15, 'fixed')); },
  widget: (f) => ({ k: 'choice', options: f.offs.map((_, k) => { const c = chPose(f, k); return scene2([-3.4, -1.6, 3.4, 4.4], ...groundPivot(c.H[0]!), ...groundPivot(c.H[2]!),
    barEl(c.H[0]!, c.H[1]!), barEl(c.H[1]!, c.cEnd), barEl(c.H[2]!, c.top), hingeEl(c.H[0]!), hingeEl(c.H[1]!), hingeEl(c.H[2]!), hingeEl(c.top), hingeEl(c.cEnd)); }) }),
  truth: (f) => f.offs.indexOf(0),
  reveal: () => [truthText([2.5, -1.9], 'loop closes here', 16)],
  hints: () => [
    [note([2.5, -1.9], 'check coupler ends', 14)],
    [note([-3.0, -1.2], 'ends on hinges?', 14)],
    [note([-3.0, -1.9], 'gap: not a pose', 14)],
    [note([2.5, 2.2], 'θ = 0 must close', 14)],
  ],
  misconceptions: [{ test: (p, f) => f.offs[p] !== 0, hint: () => [note([-3.0, 2.2], 'coupler end floats', 14)] }],
}));

type FV = 'plain' | 'extra' | 'cut' | 'weld';
const FV_F: Record<FV, number> = { plain: 1, extra: 2, cut: 3, weld: 0 };
const FV_N: Record<FV, number> = { plain: 3, extra: 4, cut: 3, weld: 2 };
const FV_H: Record<FV, number> = { plain: 4, extra: 5, cut: 3, weld: 3 };
const FV_L: Record<FV, string> = { plain: 'four-bar', extra: 'one more bar', cut: 'hinge cut open', weld: 'hinge welded' };
const FVO: V2 = [0.3, 0.3], FVS = 1.6;
const fvPts = (v: FV) => MP[v === 'extra' ? 'fivebar' : 'fourbar'].map((q) => ad(FVO, sc(q, FVS)));
P.push(defineProbe<{ v: FV }, number>({
  id: 'kinematics.four-bar/mobility-variants', concept: 'kinematics.four-bar', pattern: 'count', prompt: 'How many freedoms does this linkage have?', difficulty: 2,
  generate: (r) => ({ v: r.pick(['plain', 'extra', 'cut', 'weld', 'plain'] as FV[]) }),
  scene: ({ v }) => {
    const p = fvPts(v);
    const base = v === 'extra' ? mechEls('fivebar', FVO, FVS)
      : v === 'cut' ? [...groundPivot(p[0]!, FVS), ...groundPivot(p[3]!, FVS), barEl(p[0]!, p[1]!), barEl(p[1]!, lerp2(p[1]!, p[2]!, 0.86)), barEl(p[2]!, p[3]!), ...[0, 1, 3].map((i) => hingeEl(p[i]!))]
      : v === 'weld' ? [...groundPivot(p[0]!, FVS), ...groundPivot(p[3]!, FVS), barEl(p[0]!, p[1]!), barEl(p[1]!, p[2]!), barEl(p[2]!, p[3]!), ...[0, 2, 3].map((i) => hingeEl(p[i]!)),
        poly([p[1]!, lerp2(p[1]!, p[0]!, 0.3), lerp2(p[1]!, p[2]!, 0.3)], 'accent', true, true, 2)]
      : mechEls('fourbar', FVO, FVS);
    return scene2([-1.4, -1.3, 12.6, 6.0], ...base, txt([9.4, 4.4], FV_L[v], 24), txt([9.4, 3.5], 'planar hinges', 14, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 6, start: 5 }),
  truth: ({ v }) => FV_F[v],
  reveal: ({ v }) => [truthText([9.4, 0.2], `3·${FV_N[v]} − 2·${FV_H[v]} = ${FV_F[v]}`, 22)],
  hints: ({ v }) => { const p = fvPts(v); return [
    [ring(v === 'cut' ? lerp2(p[1]!, p[2]!, 0.93) : v === 'weld' ? p[1]! : v === 'extra' ? p[2]! : mid(p[1]!, p[2]!), 0.6)],
    [note([9.4, 2.8], 'moving links × 3', 15)],
    [note([9.4, 2.2], 'each hinge −2', 15)],
    [note([9.4, 1.6], `moving links: ${FV_N[v]}`, 15), note([9.4, 1.0], `hinges: ${FV_H[v]}`, 15)],
  ]; },
  misconceptions: [{ test: (n, { v }) => v !== 'plain' && n === 1, hint: () => [note([9.4, -0.5], 'change shifts count', 14)] }],
}));

// Rocker angle against crank angle. Variety: link lengths, which pivot carries the crank, a tilted ground line.
// The plot shows a 120° window of ψ (20° per unit) placed around the swing, so neither a flat line nor one stock curve passes.
const FS = { L: [-9.6, 1.4] as V2 };
interface Fs { a: number; b: number; c: number; g: number; mir: boolean; tilt: number; p0: number }
const fsGeo = (f: Pick<Fs, 'a' | 'b' | 'c' | 'g' | 'mir' | 'tilt'>, th: number) => {
  const R = ad(FS.L, pol(f.g, f.tilt * DEG)), A = f.mir ? R : FS.L, D = f.mir ? FS.L : R, C = ad(A, pol(f.a, th));
  const X = circX(C, f.b, D, f.c), nr = pol(1, f.tilt * DEG + PI / 2), up = (P: V2) => (P[0] - D[0]) * nr[0] + (P[1] - D[1]) * nr[1];
  const E = X.length === 0 ? C : X.length > 1 && up(X[1]!) > up(X[0]!) ? X[1]! : X[0]!;
  let psi = ang(df(E, D)) / DEG; if (psi < -90) psi += 360;
  return { A, D, C, E, psi, ok: X.length > 0 };
};
const fsYs = (f: Fs, k = 25, step = 15) => Array.from({ length: k }, (_, i) => (fsGeo(f, i * step * DEG).psi - f.p0) / 20);
P.push(defineProbe<Fs, number[]>({
  id: 'kinematics.four-bar/output-sketch', concept: 'kinematics.four-bar', pattern: 'sketch-curve', prompt: 'Crank turns fully: sketch the rocker angle.', difficulty: 4,
  generate: (r) => until(r, (r) => {
    const f = { a: r.pick([0.9, 1.1, 1.3, 1.5]), b: r.pick([3.25, 3.5, 3.75, 4]), c: r.pick([2, 2.25, 2.5, 2.75]), g: r.pick([3.5, 4, 4.5]), mir: r() < 0.5, tilt: r.pick([-20, -10, 0, 10, 20]), p0: 0 };
    const ps = Array.from({ length: 49 }, (_, i) => fsGeo(f, i * 7.5 * DEG).psi), lo = Math.min(...ps), hi = Math.max(...ps);
    return { ...f, p0: Math.round(((lo + hi) / 2 - 60) / 30) * 30 };
  }, (f) => {
    const Ls = [f.a, f.b, f.c, f.g].sort((x, y) => x - y);
    if (Ls[0] !== f.a || Ls[0]! + Ls[3]! > Ls[1]! + Ls[2]! - 0.3) return false;
    if (!Array.from({ length: 49 }, (_, i) => fsGeo(f, i * 7.5 * DEG).ok).every(Boolean)) return false;
    const y = fsYs(f, 49, 7.5); return Math.min(...y) >= 0.3 && Math.max(...y) <= 5.7;
  }),
  scene: (f) => {
    const p = fsGeo(f, 60 * DEG);
    return scene2([-11.4, -1.6, 12.8, 7.4],
      ...groundPivot(p.A, 0.9), ...groundPivot(p.D, 0.9), seg(p.A, p.D, 'fixed', 1.5, true), barEl(p.A, p.C, 'accent', 6), barEl(p.C, p.E, 'given', 5), barEl(p.E, p.D, 'given', 6), hingeEl(p.C), hingeEl(p.E),
      seg(p.A, ad(p.A, [1, 0]), 'fixed', 1.5, true), arcEl(p.A, 0.55, 0, 60 * DEG, 'accent', 'θ'), arcEl(p.D, 0.7, 0, p.psi * DEG, 'given', 'ψ'), seg(p.D, ad(p.D, [1.1, 0]), 'fixed', 1.5, true),
      txt([-7.4, 6.4], 'crank turns round', 15, 'accent'),
      seg([0, 0], [12, 0], 'fixed', 2), seg([0, 0], [0, 6], 'fixed', 2),
      ...[0, 6, 12].map((x, i) => txt([x, -0.45], ['0°', '180°', '360°'][i]!, 13, 'fixed')), ...[0, 3, 6].map((y) => txt([-0.8, y], dg(f.p0 + y * 20), 13, 'fixed')),
      txt([6, -1.1], 'crank angle θ', 15), txt([-1.4, 6.9], 'rocker angle ψ', 15));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6 }),
  truth: (f) => fsYs(f).map(cl),
  tolerance: 0.5,
  reveal: (f) => {
    const ys = fsYs(f, 49, 7.5), kH = ys.indexOf(Math.max(...ys)), kL = ys.indexOf(Math.min(...ys)), H = fsGeo(f, kH * 7.5 * DEG), Lo = fsGeo(f, kL * 7.5 * DEG);
    return [{ k: 'param', f: (s) => [s, (fsGeo(f, s * 30 * DEG).psi - f.p0) / 20], from: 0, to: 12, role: 'truth', width: 3 },
      seg(H.D, H.E, 'truth', 3), seg(H.A, H.C, 'truth', 2), seg(H.C, H.E, 'truth', 2), seg(Lo.D, Lo.E, 'truth', 3), seg(Lo.A, Lo.C, 'truth', 2), seg(Lo.C, Lo.E, 'truth', 2),
      truthText(ad(H.E, sc(df(H.E, H.D), 0.25 / len(df(H.E, H.D)))), 'max', 13), truthText(ad(Lo.E, sc(df(Lo.E, Lo.D), 0.25 / len(df(Lo.E, Lo.D)))), 'min', 13),
      truthPoint([kH * 0.25, ys[kH]!], 'max'), truthPoint([kL * 0.25, ys[kL]!], 'min')];
  },
  hints: (f) => {
    const ys = fsYs(f, 49, 7.5), lo = Math.min(...ys), hi = Math.max(...ys), p = fsGeo(f, 60 * DEG);
    return [
      [ring(p.D, 0.5)],
      [note([-7.4, 5.7], 'rocks back, forth', 15)],
      [seg([0, lo], [12, lo], 'hint', 1.5, true), seg([0, hi], [12, hi], 'hint', 1.5, true), note([10.6, Math.min(6.6, hi + 0.4)], 'swing limits', 14)],
      [0, 12, 24, 36].map((k) => mark([k * 0.25, ys[k]!])),
    ];
  },
  misconceptions: [{ test: (p, f) => { const m = p.reduce((s, v) => s + v, 0) / p.length, t = fsYs(f); return Math.sqrt(p.reduce((s, v, i) => s + (v - t[i]!) ** 2, 0) / p.length) > 0.5 && Math.max(...p) - Math.min(...p) < 0.6 && Math.abs(m - t.reduce((s, v) => s + v, 0) / 25) < 1; },
    hint: () => [note([6, 6.5], 'the rocker swings', 14)] }],
}));

// ═════════════ kinematics.coupler-curve ═════════════
const CC = { A: [0, 0] as V2, D: [4, 0] as V2, a: 1.2, b: 3.4, c: 2.6 };
/** Four-bar pose with a coupler point M fixed to the coupler (lam along C→E, turned by beta). */
const ccPose = (th: number, lam: number, beta: number, o: V2 = [0, 0]) => {
  const C = ad(o, ad(CC.A, pol(CC.a, th))), D = ad(o, CC.D), E = circX(C, CC.b, D, CC.c)[0]!;
  return { C, D, E, M: ad(C, rot(beta, sc(df(E, C), lam))) };
};
const ccEls = (th: number, lam: number, beta: number, o: V2 = [0, 0], role: R2 = 'given', s = 1): El2[] => {
  const p = ccPose(th, lam, beta, o);
  return [...groundPivot(ad(o, CC.A), s), ...groundPivot(p.D, s), barEl(ad(o, CC.A), p.C, role, 6 * s), poly([p.C, p.E, p.M], role, true, true, 2.5), barEl(p.E, p.D, role, 6 * s), hingeEl(p.C), hingeEl(p.E)];
};
// Sketch one coordinate of M (height or across) while the crank turns a full turn from the pose shown, either way round.
// The start pose, the turning sense, the axis and the coupler point all move the curve, so no stock curve passes.
type CcAx = 'x' | 'y';
const CCMAP: Record<CcAx, { s: number; name: string }> = { x: { s: 1.3, name: 'across of M' }, y: { s: 1.5, name: 'height of M' } };
interface CcS { lam: number; beta: number; ax: CcAx; th0: number; dir: 1 | -1; c0: number }
const CCO: V2 = [-9.4, 1.0];
const ccCoord = (c: Omit<CcS, 'c0'>, t: number) => { const M = ccPose(c.th0 + c.dir * t, c.lam, c.beta).M; return c.ax === 'x' ? M[0] : M[1]; };
/** Plot value: the coordinate, centred on c0 (a half-unit) at plot height 3. */
const ccV = (c: CcS, t: number) => (ccCoord(c, t) - c.c0) * CCMAP[c.ax].s + 3;
const ccTurn = (c: Omit<CcS, 'c0'>, t: number) => ccPose(c.th0 + c.dir * t, c.lam, c.beta, CCO);
const ccTicks = (c: CcS) => [-2, -1, 0, 1, 2, 3, 4, 5].filter((h) => { const v = (h - c.c0) * CCMAP[c.ax].s + 3; return v >= 0.2 && v <= 5.8; });
P.push(defineProbe<CcS, number[]>({
  id: 'kinematics.coupler-curve/sketch-height', concept: 'kinematics.coupler-curve', pattern: 'sketch-curve', prompt: 'Crank turns fully: sketch the marked point\'s height.', difficulty: 4,
  promptFor: ({ ax }) => (ax === 'y' ? 'Crank turns once: sketch M\'s height.' : 'Crank turns once: sketch M\'s sideways position.'),
  generate: (r) => until(r, (r) => {
    const c = { lam: r.pick([0.3, 0.6, 0.9]), beta: cl(r.sign() * r.pick([25, 40]) * DEG), ax: r.pick(['x', 'y'] as CcAx[]), th0: cl(r.int(0, 7) * 45 * DEG), dir: r.sign() };
    const vs = Array.from({ length: 49 }, (_, i) => ccCoord(c, i * 7.5 * DEG));
    return { ...c, c0: Math.round((Math.min(...vs) + Math.max(...vs))) / 2 };
  }, (c) => { const v = Array.from({ length: 25 }, (_, i) => ccV(c, i * 15 * DEG)), m = v.reduce((a, b) => a + b, 0) / 25;
    return Math.min(...v) >= 0.3 && Math.max(...v) <= 5.7 && Math.sqrt(v.reduce((s, x) => s + (x - m) ** 2, 0) / 25) >= 0.8; }),
  scene: (c) => {
    const p = ccTurn(c, 0), m = CCMAP[c.ax], z = (0 - c.c0) * m.s + 3;
    return scene2([-11.2, -1.6, 12.8, 7.4], ...ccEls(c.th0, c.lam, c.beta, CCO), dot(p.M, 'accent', 8), txt(ad(p.M, [0, 0.55]), 'M', 16, 'accent'),
      seg(CCO, ad(CCO, [5.2, 0]), 'fixed', 1.5, true), c.ax === 'x' && seg(ad(CCO, [0, -1.4]), ad(CCO, [0, 4.6]), 'fixed', 1.5, true),
      ...turnArrow(CCO, 0.75, c.th0 + c.dir * 0.3, c.th0 + c.dir * 2.2, 'accent'),
      txt([-7.0, 6.6], c.dir > 0 ? 'crank turns ↺' : 'crank turns ↻', 15, 'accent'), txt([-7.0, 6.0], c.ax === 'y' ? 'height above ground' : 'across from pivot', 14, 'fixed'),
      seg([0, 0], [12, 0], 'fixed', 2), seg([0, 0], [0, 6], 'fixed', 2), z >= 0 && z <= 6 && seg([0, z], [12, z], 'fixed', 1, true),
      ...[0, 6, 12].map((x, i) => txt([x, -0.45], ['0°', '180°', '360°'][i]!, 13, 'fixed')), ...ccTicks(c).map((h) => txt([-0.6, (h - c.c0) * m.s + 3], n(h), 13, 'fixed')),
      txt([6, -1.1], 'crank turn', 15), txt([-1.4, 6.9], m.name, 15));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6 }),
  truth: (c) => Array.from({ length: 25 }, (_, i) => cl(ccV(c, i * 15 * DEG))),
  tolerance: 0.6,
  reveal: (c) => [{ k: 'param', f: (s) => [s, ccV(c, s * 30 * DEG)], from: 0, to: 12, role: 'truth', width: 3 },
    poly(Array.from({ length: 48 }, (_, i) => ccTurn(c, i * 7.5 * DEG).M), 'truth', true, false, 2),
    ...[0, 1, 2, 3].flatMap((k) => [truthPoint(ccTurn(c, k * 90 * DEG).M, `${k + 1}`), truthPoint([k * 3, ccV(c, k * 90 * DEG)], `${k + 1}`)])],
  hints: (c) => {
    const p = ccTurn(c, 0), q = ccTurn(c, 12 * DEG).M, u = df(q, p.M), ys = Array.from({ length: 49 }, (_, i) => ccV(c, i * 7.5 * DEG)), lo = Math.min(...ys), hi = Math.max(...ys);
    return [
      [ring(p.M, 0.45)],
      [nudge(p.M, ad(p.M, sc(u, 1.1 / (len(u) || 1))), 'M heads')],
      [seg([0, lo], [12, lo], 'hint', 1.5, true), seg([0, hi], [12, hi], 'hint', 1.5, true), note([10.6, Math.min(6.6, hi + 0.4)], 'range of M', 14)],
      [0, 1, 2, 3].flatMap((k) => [mark(ccTurn(c, k * 90 * DEG).M, `${k + 1}`), mark([k * 3, ys[k * 12]!], `${k + 1}`)]),
    ];
  },
  misconceptions: [{ test: (p, c) => { const t = Array.from({ length: 25 }, (_, i) => ccV(c, i * 15 * DEG)); const rev = t.map((_, i) => t[24 - i]!);
    return Math.sqrt(p.reduce((s, v, i) => s + (v - rev[i]!) ** 2, 0) / p.length) < 0.72; }, hint: (c) => [note([-7.0, 5.4], c.dir > 0 ? 'turns counter-clockwise' : 'turns clockwise', 14)] }],
}));

// Every card's path passes through M's current spot, so only the shape tells them apart: the true path, it flipped
// left–right about M, it turned half a turn about M, or the crank's circle / the rocker's arc moved onto M.
type CP = 'true' | 'flip' | 'turn' | 'crank' | 'rocker';
interface Cpp { lam: number; beta: number; opts: CP[] }
const CP_TH = 70 * DEG;
const cpPath = (c: Pick<Cpp, 'lam' | 'beta'>, k: CP): V2[] => {
  const M0 = ccPose(CP_TH, c.lam, c.beta).M;
  const pts = Array.from({ length: 48 }, (_, i) => { const q = ccPose(CP_TH + i * 7.5 * DEG, c.lam, c.beta); return k === 'crank' ? q.C : k === 'rocker' ? q.E : q.M; });
  if (k === 'flip') return pts.map((p) => [2 * M0[0] - p[0], p[1]] as V2);
  if (k === 'turn') return pts.map((p) => [2 * M0[0] - p[0], 2 * M0[1] - p[1]] as V2);
  if (k === 'crank' || k === 'rocker') { const d = df(M0, pts[0]!); return pts.map((p) => ad(p, d)); }
  return pts;
};
const cpCardView = (c: Cpp): View => fitView([CC.A, CC.D, ...c.opts.flatMap((k) => cpPath(c, k))], 0.5, 1.5);
P.push(defineProbe<Cpp, number>({
  id: 'kinematics.coupler-curve/which-path', concept: 'kinematics.coupler-curve', pattern: 'pick-picture', prompt: 'Which path does the marked point trace?', difficulty: 3,
  generate: (r) => {
    const lam = r.pick([0.4, 0.5, 0.6]), beta = cl(r.sign() * r.pick([25, 35, 45]) * DEG);
    return { lam, beta, opts: r.shuffle(['true', ...r.shuffle(['flip', 'turn', 'crank', 'rocker'] as CP[]).slice(0, 3)] as CP[]) };
  },
  scene: (c) => { const p = ccPose(CP_TH, c.lam, c.beta); return scene2([-3.6, -1.6, 7.8, 4.4], ...ccEls(CP_TH, c.lam, c.beta), dot(p.M, 'accent', 9), txt(ad(p.M, [0.1, 0.55]), 'M', 18, 'accent'), ...turnArrow(CC.A, 0.75, 20 * DEG, 160 * DEG, 'accent'), txt([-2.4, 3.6], 'crank turns round', 15, 'accent')); },
  widget: (c) => { const v = cpCardView(c), M0 = ccPose(CP_TH, c.lam, c.beta).M; return { k: 'choice', options: c.opts.map((k) => scene2(v, ...groundPivot(CC.A), ...groundPivot(CC.D), poly(cpPath(c, k), 'given', true, false, 2.5), dot(M0, 'accent', 6))) }; },
  truth: ({ opts }) => opts.indexOf('true'),
  reveal: (c) => [poly(cpPath(c, 'true'), 'truth', true, false, 3), ...[0, 1, 2, 3].map((k) => truthPoint(ccPose(CP_TH + k * 90 * DEG, c.lam, c.beta).M, `${k + 1}`))],
  hints: (c) => { const p = ccPose(CP_TH, c.lam, c.beta), gh = [1, 2, 3].map((k) => ccPose(CP_TH + k * 90 * DEG, c.lam, c.beta)), q = ccPose(CP_TH + 10 * DEG, c.lam, c.beta).M, u = df(q, p.M); return [
    [ring(p.M, 0.45), note([5.8, 3.8], 'all pass through M', 14)],
    [nudge(p.M, ad(p.M, sc(u, 1.0 / (len(u) || 1))), 'M heads')],
    [seg(CC.A, gh[0]!.C, 'hint', 2), poly([gh[0]!.C, gh[0]!.E, gh[0]!.M], 'hint', true, false, 1.5), seg(gh[0]!.E, CC.D, 'hint', 2), mark(gh[0]!.M, '+90°')],
    [mark(gh[1]!.M, '+180°'), mark(gh[2]!.M, '+270°'), { k: 'polyline', pts: [p.M, ...gh.map((g) => g.M)], closed: true, role: 'hint', width: 1.5, dash: true }],
  ]; },
  misconceptions: [
    { test: (k, { opts }) => opts[k] === 'flip' || opts[k] === 'turn', hint: () => [note([5.8, 3.2], 'flipped: follow the turn', 14)] },
    { test: (k, { opts }) => opts[k] === 'crank', hint: () => [note([5.8, 3.2], 'M is not on the crank', 14)] },
    { test: (k, { opts }) => opts[k] === 'rocker', hint: () => [note([5.8, 3.2], 'the rocker only swings', 14)] },
  ],
}));

const CPV2: View = [-4.4, -1.6, 8.6, 5.2];
P.push(defineProbe<{ lam: number; beta: number; th0: number; th1: number }, V2>({
  id: 'kinematics.coupler-curve/point-at-angle', concept: 'kinematics.coupler-curve', pattern: 'place-point', prompt: 'The crank turns. Where does M go?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ lam: r.pick([0.45, 0.55]), beta: cl(r.pick([30, 40]) * DEG), th0: cl(r.int(1, 5) * 30 * DEG), th1: cl(r.int(5, 11) * 30 * DEG) }),
    ({ lam, beta, th0, th1 }) => { const a = ccPose(th0, lam, beta).M, b = ccPose(th1, lam, beta).M; return d2(a, b) > 1.2 && inView(b, CPV2, 0.6); }),
  scene: ({ lam, beta, th0, th1 }) => {
    const p0 = ccPose(th0, lam, beta), C1 = ccPose(th1, lam, beta).C;
    return scene2(CPV2, grid(1, 1), ...groundPivot(CC.A), ...groundPivot(CC.D), seg(CC.A, p0.C, 'fixed', 3, true), poly([p0.C, p0.E, p0.M], 'fixed', true, false, 2), seg(p0.E, CC.D, 'fixed', 3, true),
      dot(p0.M, 'fixed', 6), txt(ad(p0.M, [0, 0.5]), 'M before', 14, 'fixed'), barEl(CC.A, C1, 'accent', 6), hingeEl(C1), txt(ad(C1, [-0.3, -0.5]), 'crank now', 14, 'accent'));
  },
  widget: () => ({ k: 'point', start: [-3.6, 4.4], snap: 0.05 }),
  truth: ({ lam, beta, th1 }) => c2(ccPose(th1, lam, beta).M),
  tolerance: 0.3,
  reveal: ({ lam, beta, th1 }) => { const p = ccPose(th1, lam, beta); return [poly([p.C, p.E, p.M], 'truth', true, false, 3), seg(p.E, CC.D, 'truth', 4), truthPoint(p.M, 'M')]; },
  hints: ({ lam, beta, th1 }) => { const p = ccPose(th1, lam, beta); return [
    [ring(p.C, 0.4)],
    [note([6.6, 4.6], 'triangle stays rigid', 15)],
    [circ(p.C, CC.b, 'hint', true), circ(CC.D, CC.c, 'hint', true)],
    [mark(p.E), note(ad(p.E, [0.5, 0.45]), 'new E', 14), seg(p.C, p.E, 'hint', 2, true), seg(p.C, ad(p.C, sc(rot(beta, df(p.E, p.C)), lam * 1.7)), 'hint', 1.5, true), arcEl(p.C, 0.7, ang(df(p.E, p.C)), ang(df(p.E, p.C)) + beta)],
  ]; },
  misconceptions: [{ test: (q, { lam, beta, th0, th1 }) => { const a = ccPose(th0, lam, beta), c = ccPose(th1, lam, beta).C; return d2(q, ad(a.M, df(c, a.C))) < 0.3; }, hint: () => [note([6.6, -1.0], 'coupler also turns', 14)] }],
}));

// Synthesis in miniature: choose where M sits on the coupler so that its path passes a wanted point at a later crank angle.
interface Aim { lam: number; beta: number; th0: number; th1: number }
const aimGeo = ({ lam, beta, th0, th1 }: Aim) => {
  const a = ccPose(th0, lam, beta), b = ccPose(th1, lam, beta);
  return { a, b, v: fitView([CC.A, CC.D, a.C, a.E, a.M, b.C, b.E, b.M, [CC.A[0], CC.A[1] - 0.6]], 1.1) };
};
/** A label beside segment p→q, on the side away from point `away`. */
const sideLabel = (p: V2, q: V2, away: V2, d = 0.45): V2 => { const m = mid(p, q), u = df(q, p), w: V2 = [-u[1] / len(u), u[0] / len(u)]; const s = (away[0] - m[0]) * w[0] + (away[1] - m[1]) * w[1] > 0 ? -1 : 1; return ad(m, sc(w, s * d)); };
P.push(defineProbe<Aim, V2>({
  id: 'kinematics.coupler-curve/aim-point', concept: 'kinematics.coupler-curve', pattern: 'place-point', prompt: 'Place M on the coupler to hit the dot.', difficulty: 4,
  generate: (r) => until(r, (r) => { const lam = r.pick([0.3, 0.5, 0.7]), beta = cl(r.sign() * r.pick([20, 35, 50]) * DEG), th0 = cl(r.int(0, 11) * 30 * DEG); return { lam, beta, th0, th1: cl(th0 + r.int(3, 9) * 30 * DEG) }; },
    (i) => { const { a, b } = aimGeo(i); return d2(a.M, b.M) > 1.3 && d2(b.M, a.C) > 0.8 && d2(b.M, a.E) > 0.8 && d2(a.M, b.C) > 0.6 && d2(a.C, b.C) > 0.8; }),
  scene: (i) => {
    const { a, b, v } = aimGeo(i);
    return scene2(v, grid(1, 0), ...groundPivot(CC.A), ...groundPivot(CC.D), barEl(CC.A, a.C), barEl(a.C, a.E, 'given', 8), barEl(a.E, CC.D), hingeEl(a.C), hingeEl(a.E),
      txt(sideLabel(a.C, a.E, b.C), 'coupler', 14), seg(CC.A, b.C, 'accent', 4, true), hingeEl(b.C, 'accent'),
      dot(b.M, 'accent', 9), txt(ad(b.M, sc(df(b.M, mid(a.C, CC.D)), 0.6 / (d2(b.M, mid(a.C, CC.D)) || 1))), 'target', 14, 'accent'), txt(at(v, 0.14, 0.92), 'dashed: crank later', 14, 'accent'));
  },
  widget: (i) => { const { a, v } = aimGeo(i); return { k: 'point', start: at(v, 0.1, 0.12), snap: 0.05 }; },
  truth: (i) => c2(aimGeo(i).a.M),
  tolerance: 0.3,
  live: (i, q) => { const { a } = aimGeo(i); return [poly([a.C, a.E, q], 'pred', true, false, 2)]; },
  reveal: (i) => { const { a, b } = aimGeo(i); return [poly([a.C, a.E, a.M], 'truth', true, false, 3), truthPoint(a.M, 'M'),
    poly([b.C, b.E, b.M], 'truth', true, false, 2), poly(Array.from({ length: 48 }, (_, k) => ccPose(k * 7.5 * DEG, i.lam, i.beta).M), 'truth', true, false, 1.5)]; },
  hints: (i) => { const { b, v } = aimGeo(i); return [
    [ring(b.M, 0.45), ring(b.C, 0.35)],
    [note(at(v, 0.86, 0.92), 'rigid triangle C E M', 14)],
    [seg(b.C, b.E, 'hint', 3, true), seg(b.E, CC.D, 'hint', 2, true), mark(b.E, 'E later')],
    [poly([b.C, b.E, b.M], 'hint', true, false, 2), note(at(v, 0.86, 0.84), 'copy onto now', 14)],
  ]; },
  misconceptions: [
    { test: (q, i) => d2(q, aimGeo(i).b.M) < 0.3, hint: (i) => [note(at(aimGeo(i).v, 0.86, 0.76), 'M moves with coupler', 14)] },
    { test: (q, i) => { const { a, b } = aimGeo(i); return d2(q, ad(b.M, df(a.C, b.C))) < 0.3; }, hint: (i) => [note(at(aimGeo(i).v, 0.86, 0.76), 'the coupler turns too', 14)] },
  ],
}));

// ═════════════ kinematics.passive-spherical-joint ═════════════
const PSV = cam(5.2, [0.3, 0.2, 1.1], -0.75, 0.42);
const PS_V: V3[] = [[1.2, 0, 0], [0, 1.2, 0], [0, 0, 1.2], [0.9, 0, 0.8]];
P.push(defineProbe<{ q: V3; v: number; ax: Ax; s: number }, V3>({
  id: 'kinematics.passive-spherical-joint/far-end', concept: 'kinematics.passive-spherical-joint', pattern: 'place-point', prompt: 'The ball turns the link. Place its end.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: r.pick([[0, 0, 1], [0.5, 0, 0.9], [0, 0.4, 1.1]] as V3[]), v: r.int(0, PS_V.length - 1), ax: r.pick(['x', 'y', 'z'] as Ax[]), s: r.sign() }),
    ({ q, v, ax, s }) => { const e = turn3(q, AXV[ax], s * PI / 2, ad3(q, PS_V[v]!)); return norm(cross(PS_V[v]!, AXV[ax])) > 0.5 && e[2] > 0.3 && Math.hypot(e[0] - q[0], e[1] - q[1]) > 0.3; }),
  scene: ({ q, v, ax, s }) => {
    const p0 = ad3(q, PS_V[v]!), w = AXV[ax], perp = v3(normalize(cross(w, Math.abs(w[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1]))), c = ad3(q, sc3(w, 0.75));
    const arc = Array.from({ length: 13 }, (_, i) => turn3(c, w, (s * PI * 0.45 * i) / 12, ad3(c, sc3(perp, 0.35))));
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'segment3', a: [q[0], q[1], 0], b: q, role: 'fixed', width: 6 },
      { k: 'sphere3', c: q, r: 0.13, role: 'given', opacity: 1 },
      { k: 'segment3', a: q, b: p0, role: 'given', width: 6 }, pt3(p0, 'given', 0.07), t3(ad3(p0, [0, 0, 0.25]), 'end now'),
      { k: 'axis3', point: q, dir: w, length: 2.4, role: 'accent' },
      { k: 'path3', pts: arc, role: 'accent' }, { k: 'arrow3', from: arc[11]!, to: turn3(c, w, s * PI * 0.5, ad3(c, sc3(perp, 0.35))), role: 'accent' },
      t3(ad3(q, sc3(w, 1.35)), `90° about ${ax}`, 'accent'),
    ], PSV);
  },
  widget: ({ q, v }) => ({ k: 'point3', start: ad3(ad3(q, PS_V[v]!), [0, 0, 0.45]), snap: 0.05 }),
  truth: ({ q, v, ax, s }) => cl3(turn3(q, AXV[ax], s * PI / 2, ad3(q, PS_V[v]!))),
  tolerance: 0.2,
  reveal: ({ q, v, ax, s }) => {
    const p0 = ad3(q, PS_V[v]!), p = turn3(q, AXV[ax], s * PI / 2, p0);
    const arc = Array.from({ length: 13 }, (_, i) => turn3(q, AXV[ax], (s * PI * i) / 24, p0));
    return [{ k: 'segment3', a: q, b: p, role: 'truth', width: 6 }, pt3(p, 'truth', 0.1), { k: 'path3', pts: arc, role: 'truth', width: 3 }];
  },
  hints: ({ q, v, ax, s }) => {
    const p0 = ad3(q, PS_V[v]!), w = AXV[ax], tan = v3(normalize(cross(sc3(w, s), PS_V[v]!)));
    return [
      [ring3(p0, 0.2)],
      [{ k: 'path3', pts: circle3(q, w, p0), role: 'hint' }, note3(ad3(q, [0, 0, -0.5]), 'end rides circle')],
      [note3(ad3(q, sc3(w, 1.6)), 'quarter turn')],
      [nudge3(p0, ad3(p0, sc3(tan, 0.6)), 'starts this way')],
    ];
  },
  misconceptions: [{ test: (p, { q, v, ax, s }) => d3(p, turn3(q, AXV[ax], -s * PI / 2, ad3(q, PS_V[v]!))) < 0.25, hint: () => [note3([0, 0, 2.6], 'other way round')] }],
}));

type Dev = 'ball' | 'ballFar' | 'hinge' | 'ujoint' | 'wristOk' | 'wristLocked';
const DEV_N: Record<Dev, number> = { ball: 3, ballFar: 3, hinge: 1, ujoint: 2, wristOk: 3, wristLocked: 2 };
const DEV_L: Record<Dev, string> = { ball: 'ball joint', ballFar: 'ball joint', hinge: 'hinge', ujoint: 'universal joint', wristOk: 'three-hinge wrist', wristLocked: 'three-hinge wrist' };
const DEV_C: V3 = [0, 0, 1.1];
/** The far ball: the same ball joint with its centre well away from the origin O. */
const DEV_F: V3 = [0.9, 0.8, 1.5];
const devC = (d: Dev) => (d === 'ballFar' ? DEV_F : DEV_C);
const isBall = (d: Dev) => d === 'ball' || d === 'ballFar';
const barrel = (at: V3, w: V3, i: number): El3[] => [
  { k: 'segment3', a: ad3(at, sc3(w, -0.3)), b: ad3(at, sc3(w, 0.3)), role: 'accent', width: 11 },
  { k: 'axis3', point: at, dir: w, length: 2.4, role: 'accent' }, t3(ad3(at, sc3(w, 0.55 + 0.1 * i)), `${i}`, 'accent')];
const devEls = (d: Dev): El3[] => {
  const Z: V3 = [0, 0, 1], X: V3 = [1, 0, 0], Y: V3 = [0, 1, 0];
  switch (d) {
    case 'ball': case 'ballFar': { const c = devC(d); return [{ k: 'sphere3', c, r: 0.28, role: 'accent', opacity: 0.9 }, { k: 'segment3', a: c, b: ad3(c, [0.4, 0.3, 0.8]), role: 'given', width: 7 }]; }
    case 'hinge': return [...barrel(DEV_C, X, 1), { k: 'segment3', a: DEV_C, b: ad3(DEV_C, [0, 0, 0.9]), role: 'given', width: 7 }];
    case 'ujoint': return [...barrel(DEV_C, X, 1), ...barrel(DEV_C, Y, 2), { k: 'segment3', a: DEV_C, b: ad3(DEV_C, [0, 0, 0.9]), role: 'given', width: 7 }];
    case 'wristOk': return [...barrel(ad3(DEV_C, [0, 0, -0.55]), Z, 1), ...barrel(DEV_C, X, 2), ...barrel(ad3(DEV_C, [0, 0.55, 0]), Y, 3)];
    case 'wristLocked': return [...barrel(ad3(DEV_C, [0, 0, -0.55]), Z, 1), ...barrel(DEV_C, X, 2), ...barrel(ad3(DEV_C, [0, 0, 0.55]), Z, 3)];
  }
};
P.push(defineProbe<{ d: Dev }, number>({
  id: 'kinematics.passive-spherical-joint/turn-ways', concept: 'kinematics.passive-spherical-joint', pattern: 'count', prompt: 'How many ways can it turn right now?', difficulty: 2,
  generate: (r) => ({ d: r.pick(['ball', 'ballFar', 'wristOk', 'wristLocked', 'wristLocked', 'ujoint'] as Dev[]) }),
  scene: ({ d }) => { const c = devC(d); return scene3([{ k: 'floor', size: 3, step: 0.5 },
    { k: 'segment3', a: [c[0], c[1], 0], b: ad3(c, [0, 0, isBall(d) ? -0.28 : d === 'wristOk' || d === 'wristLocked' ? -0.85 : 0]), role: 'fixed', width: 7 },
    { k: 'frame3', g: homog(rotZ(0), [-1.1, -0.6, 0]), role: 'fixed', len: 0.45, label: 'O' },
    ...devEls(d), t3([-1.3, 0, 2.0], DEV_L[d])], cam(4.4, [0.2, 0.2, 1.1], -0.7, 0.35)); },
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ d }) => DEV_N[d],
  reveal: ({ d }) => { const c = devC(d); return [t3([0, 0, -0.3], `${DEV_N[d]} directions`, 'truth'),
    ...(isBall(d) ? (['x', 'y', 'z'] as Ax[]).map((a, i): El3 => ({ k: 'axis3', point: c, dir: AXV[a], length: 1.3, role: 'truth', solid: true, label: `e${'₁₂₃'[i]}` })) : [])]; },
  hints: ({ d }) => [
    [ring3(devC(d), 0.4)],
    [note3([1.4, 0, 2.2], 'one per axis')],
    [note3([1.4, 0, 1.9], isBall(d) ? 'ball: any axis' : 'lined-up axes repeat')],
    [note3([1.4, 0, 1.6], 'count distinct axes')],
  ],
  misconceptions: [
    { test: (v, { d }) => d === 'wristLocked' && v === 3, hint: () => [note3([1.4, 0, 0.6], 'axes 1, 3 coincide')] },
    { test: (v, { d }) => isBall(d) && v < 3, hint: () => [note3([1.4, 0, 0.6], 'ball: never loses one')] },
  ],
}));

P.push(defineProbe<{ q: V2; al: number }, V2>({
  id: 'kinematics.passive-spherical-joint/translation-part', concept: 'kinematics.passive-spherical-joint', pattern: 'place-point', prompt: 'Place the translation (I − R)q of g.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 2), r.int(-2, 2)] as V2, al: r.pick([90, -90, 180]) }), ({ q, al }) => {
    const t = df(q, rot(al * DEG, q)); return len(q) > 0.9 && inView(t, [-6.4, -3.4, 6.4, 3.4], 0.4) && d2(t, q) > 0.9 && d2(t, rot(al * DEG, q)) > 0.9;
  }),
  scene: ({ q, al }) => scene2([-6.4, -3.4, 6.4, 3.4], grid(1, 1), dot(q, 'given', 8), txt(ad(q, [0.35, 0.4]), 'q', 20),
    ...turnArrow([0, 0], 0.8, 0, al * DEG, 'accent', `${al > 0 ? '' : '−'}${Math.abs(al)}°`), txt([-4.6, 2.8], 'R: turn about z', 16, 'accent')),
  widget: () => ({ k: 'point', start: [5.2, -2.6], snap: 0.5 }),
  truth: ({ q, al }) => c2(df(q, rot(al * DEG, q))),
  tolerance: 0.25,
  reveal: ({ q, al }) => {
    const Rq = rot(al * DEG, q), t = df(q, Rq);
    return [arrow([0, 0], t, 'truth', '(I − R)q', 3), truthPoint(t), dot(Rq, 'given', 7, 'Rq'), arrow(Rq, q, 'truth', undefined, 3), ring(q, 0.4), truthText(ad(q, [0, len(q) > 0 && q[1] >= 0 ? 0.95 : -0.95]), 'q stays put', 15)].map((e) => (e.k === 'circle' ? { ...e, role: 'truth' as const } : e));
  },
  hints: ({ q, al }) => {
    const Rq = rot(al * DEG, q);
    return [
      [ring(q, 0.45)],
      [nudge(q, ad(q, sc(df(Rq, q), 0.4)), 'turn q first')],
      [mark(Rq, 'Rq')],
      [arrow(Rq, q, 'hint', 'q − Rq', 2.5), { ...arrow([0, 0], sc(df(q, Rq), 0.5), 'hint', 'same arrow', 2), dash: true } as El2],
    ];
  },
  misconceptions: [
    { test: (p, { q, al }) => d2(p, df(rot(al * DEG, q), q)) < 0.3, hint: () => [note([4.4, 2.8], 'q minus Rq', 14)] },
    { test: (p, { q, al }) => d2(p, rot(al * DEG, q)) < 0.3, hint: () => [note([4.4, 2.8], 'subtract from q', 14)] },
  ],
}));

// ═════════════ kinematics.stewart-platform ═════════════
const ST_B = [-10, 10, 110, 130, 230, 250].map((a): V3 => [1.8 * Math.cos(a * DEG), 1.8 * Math.sin(a * DEG), 0.12]);
const ST_T = [-50, 50, 70, 170, 190, 290].map((a): V3 => [1.1 * Math.cos(a * DEG), 1.1 * Math.sin(a * DEG), 0]);
const ST_H = 1.7;
/** Moved platform pivots for a pose: rotation R then centre at (cx, cy, ST_H + dz). */
const stTop = (R: Mat, t: V3): V3[] => ST_T.map((p) => ad3(v3(mulV(R, p)), t));
const stewartEls = (tops: V3[], role: R3 = 'given', hl = -1, base = true): El3[] => [
  ...(base ? [{ k: 'path3', pts: ST_B, closed: true, role: 'fixed' } as El3] : []),
  ...tops.map((_, i): El3 => ({ k: 'segment3', a: tops[i]!, b: tops[(i + 1) % 6]!, role: role === 'given' ? 'accent' : role, width: 5 })),
  ...ST_B.flatMap((b, i): El3[] => {
    const tp = tops[i]!, m = ad3(b, sc3(df3(tp, b), 0.5)), r: R3 = i === hl ? 'accent' : role;
    return [{ k: 'segment3', a: b, b: m, role: r, width: 8 }, { k: 'segment3', a: m, b: tp, role: r, width: 3.5 }, pt3(b, r, 0.06), pt3(tp, r, 0.06)];
  }),
];
const STV = cam(6.2, [0, 0, 0.9], -0.6, 0.38);

P.push(defineProbe<{ side: number }, number>({
  id: 'kinematics.stewart-platform/tilt-direction', concept: 'kinematics.stewart-platform', pattern: 'pick-picture', prompt: 'One leg lengthens. How does the platform move?', difficulty: 1,
  generate: (r) => ({ side: r.sign() }),
  scene: ({ side }) => {
    const B: V2[] = [[-2.4, 0], [2.4, 0]], T: V2[] = [[-1.4, 2.6], [1.4, 2.6]], k = side > 0 ? 1 : 0;
    return scene2([-6, -1.2, 6, 4.8], seg([-4, -0.3], [4, -0.3], 'fixed', 3), barEl(T[0]!, T[1]!, 'accent', 10), txt([0, 3.2], 'platform', 15, 'accent'),
      ...B.flatMap((b, i) => [...legEl(b, T[i]!, i === k ? 'accent' : 'given'), dot(b, 'given', 7), dot(T[i]!, 'given', 7)]),
      arrow(ad(lerp2(B[k]!, T[k]!, 0.5), [side * 0.6, 0]), ad(lerp2(B[k]!, T[k]!, 0.75), [side * 0.6, 0]), 'accent', 'grows'), txt([-4.4, 4.1], 'side view', 14, 'fixed'));
  },
  widget: () => {
    const card = (dy0: number, dy1: number) => scene2([-3.2, -0.8, 3.2, 3.6], seg([-2.6, -0.3], [2.6, -0.3], 'fixed', 2.5), seg([-1.6, 0], [-1.2, 2.2 + dy0], 'given', 4), seg([1.6, 0], [1.2, 2.2 + dy1], 'given', 4), barEl([-1.2, 2.2 + dy0], [1.2, 2.2 + dy1], 'accent', 8));
    return { k: 'choice', options: [card(0.7, 0), card(0, 0.7), card(0.6, 0.6), card(-0.5, -0.5)] };
  },
  truth: ({ side }) => (side > 0 ? 1 : 0),
  reveal: ({ side }) => [truthText([side * 3.6, 3.6], 'this end rises', 18)],
  hints: ({ side }) => [
    [ring(side > 0 ? [1.4, 2.6] : [-1.4, 2.6], 0.5)],
    [note([side * 3.8, 2.0], 'its top pushes', 15)],
    [note([-side * 3.8, 2.0], 'other leg holds', 15)],
    [nudge(side > 0 ? [1.4, 2.6] : [-1.4, 2.6], side > 0 ? [1.4, 3.6] : [-1.4, 3.6], 'up here')],
  ],
  misconceptions: [{ test: (c) => c === 2, hint: () => [note([0, 4.3], 'one leg only', 14)] }],
}));

type LegPart = 'lowBall' | 'slide' | 'topBall';
const legCard = (part: LegPart): Scene2 => scene2([-2, -0.4, 2, 3.4], seg([-1.4, -0.1], [1.4, -0.1], 'fixed', 2.5),
  seg([0, 0.2], [0, 1.5], part === 'slide' ? 'accent' : 'given', 11), seg([0, 1.3], [0, 2.8], 'given', 4),
  circ([0, 0.2], 0.2, part === 'lowBall' ? 'accent' : 'given', false, true), circ([0, 2.9], 0.2, part === 'topBall' ? 'accent' : 'given', false, true),
  txt([1.2, part === 'lowBall' ? 0.3 : part === 'slide' ? 1.0 : 2.9], part === 'slide' ? 'slide' : 'ball', 15, 'accent'));
P.push(defineProbe<{ opts: LegPart[] }, number>({
  id: 'kinematics.stewart-platform/motor-part', concept: 'kinematics.stewart-platform', pattern: 'pick-picture', prompt: 'Which part of each leg carries the motor?', difficulty: 1,
  generate: (r) => ({ opts: r.shuffle(['lowBall', 'slide', 'topBall'] as LegPart[]) }),
  scene: () => scene3([{ k: 'floor', size: 4, step: 0.5 }, ...stewartEls(stTop(rotZ(0), [0, 0, ST_H]))], STV),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(legCard) }),
  truth: ({ opts }) => opts.indexOf('slide'),
  reveal: () => [t3([-2.4, 0, 1.4], 'slides are driven', 'truth')],
  hints: () => [
    [note3([-2.4, 0, 2.3], 'six lengths set')],
    [note3([-2.4, 0, 2.0], 'what sets length?')],
    [note3([-2.4, 0, 1.7], 'balls turn freely')],
    [ring3(ad3(ST_B[0]!, sc3(df3(stTop(rotZ(0), [0, 0, ST_H])[0]!, ST_B[0]!), 0.5)), 0.2)],
  ],
  misconceptions: [{ test: (c, { opts }) => opts[c] !== 'slide', hint: () => [note3([0, 0, -0.3], 'a ball is passive')] }],
}));

type StMove = { dz: number; tx: number; tilt: number };
const ST_MOVES: StMove[] = [{ dz: 0.5, tx: 0, tilt: 0 }, { dz: 0, tx: 0, tilt: 15 }, { dz: 0, tx: 0.5, tilt: 0 }, { dz: 0.3, tx: 0, tilt: -15 }, { dz: 0, tx: -0.5, tilt: 0 }, { dz: 0.4, tx: 0.4, tilt: 0 }];
const stMoved = (m: StMove) => stTop(rotY(m.tilt * DEG), [m.tx, 0, ST_H + m.dz]);
const stLonger = (m: StMove) => { const t0 = stTop(rotZ(0), [0, 0, ST_H]), t1 = stMoved(m); return ST_B.map((b, i) => d3(b, t1[i]!) > d3(b, t0[i]!) + 1e-6); };
P.push(defineProbe<{ m: number }, number>({
  id: 'kinematics.stewart-platform/legs-longer', concept: 'kinematics.stewart-platform', pattern: 'count', prompt: 'How many legs lengthen to reach the ghost?', difficulty: 3,
  generate: (r) => ({ m: r.int(0, ST_MOVES.length - 1) }),
  scene: ({ m }) => scene3([{ k: 'floor', size: 4, step: 0.5 }, ...stewartEls(stTop(rotZ(0), [0, 0, ST_H])),
    ...stMoved(ST_MOVES[m]!).map((p, i, a): El3 => ({ k: 'segment3', a: p, b: a[(i + 1) % 6]!, role: 'accent', width: 3, dash: true })), t3(ad3(stMoved(ST_MOVES[m]!)[2]!, [0, 0, 0.35]), 'ghost', 'accent')], STV),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ m }) => stLonger(ST_MOVES[m]!).filter(Boolean).length,
  reveal: ({ m }) => { const t1 = stMoved(ST_MOVES[m]!), lg = stLonger(ST_MOVES[m]!); return ST_B.flatMap((b, i): El3[] => (lg[i] ? [{ k: 'segment3', a: b, b: t1[i]!, role: 'truth', width: 5 }] : [])); },
  hints: ({ m }) => { const t0 = stTop(rotZ(0), [0, 0, ST_H]), t1 = stMoved(ST_MOVES[m]!); return [
    [note3([-2.4, 0, 2.3], 'compare each leg')],
    t0.map((p, i): El3 => nudge3(p, t1[i]!)),
    [note3([-2.4, 0, 2.0], 'pivot moves away?')],
    [{ k: 'segment3', a: ST_B[0]!, b: t1[0]!, role: 'hint', width: 3 }],
  ]; },
  misconceptions: [{ test: (v) => v === 6, hint: () => [note3([0, 0, -0.3], 'not every leg')] }],
}));

// ═════════════ kinematics.stewart-ik ═════════════
const SKV: View = [-5.4, -1.0, 5.4, 4.6];
const SK = { B: [[-3, 0], [3, 0]] as V2[] };
const skTop = (C: V2, ph: number): V2[] => { const h: V2 = ph === 0 ? [1.5, 0] : ph > 0 ? [1.2, 0.9] : [1.2, -0.9]; return [df(C, h), ad(C, h)]; };
P.push(defineProbe<{ C: V2; ph: number; k: number }, number>({
  id: 'kinematics.stewart-ik/leg-length', concept: 'kinematics.stewart-ik', pattern: 'set-value', prompt: 'The platform moved. Set the marked leg\'s length.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ C: [r.int(-1, 1), r.int(2, 3)] as V2, ph: r.pick([-1, 0, 1]), k: r.int(0, 1) }), ({ C, ph }) => !(C[0] === 0 && ph === 0)),
  scene: ({ C, ph, k }) => {
    const T = skTop(C, ph), T0 = skTop([0, 2], 0);
    return scene2(SKV, grid(1, 1), seg([-4.4, -0.3], [4.4, -0.3], 'fixed', 3), seg(T0[0]!, T0[1]!, 'fixed', 5, true), txt([0, 1.6], 'before', 13, 'fixed'),
      barEl(T[0]!, T[1]!, 'accent', 9), ...legEl(SK.B[1 - k]!, T[1 - k]!), ...SK.B.map((b) => dot(b, 'given', 7)), ...T.map((t) => dot(t, 'given', 7)),
      ring(SK.B[k]!, 0.35), txt(ad(SK.B[k]!, [0, -0.7]), 'this leg', 14), txt([-4.2, 4.1], 'side view', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.05, start: 0.5 }),
  truth: ({ C, ph, k }) => cl(d2(SK.B[k]!, skTop(C, ph)[k]!)),
  tolerance: 0.12,
  reveal: ({ C, ph, k }) => { const t = skTop(C, ph)[k]!; return [...legEl(SK.B[k]!, t, 'truth'), truthText(ad(lerp2(SK.B[k]!, t, 0.5), [k ? 0.9 : -0.9, 0]), n(d2(SK.B[k]!, t), 2), 18)]; },
  hints: ({ C, ph, k }) => { const t = skTop(C, ph)[k]!, b = SK.B[k]!; return [
    [ring(t, 0.4)],
    [seg(b, t, 'hint', 2, true), note([k ? 3.8 : -3.8, 3.4], 'pivot to pivot', 14)],
    [seg(b, [t[0], b[1]], 'hint', 2), seg([t[0], b[1]], t, 'hint', 2)],
    [note([k ? 3.8 : -3.8, 2.8], `${n(Math.abs(t[0] - b[0]), 2)} across, ${n(t[1] - b[1], 2)} up`, 14)],
  ]; },
  misconceptions: [{ test: (v, { k }) => Math.abs(v - d2(SK.B[k]!, skTop([0, 2], 0)[k]!)) < 0.1, hint: () => [note([0, 4.3], 'platform has moved', 14)] }],
}));

P.push(defineProbe<{ i: number; a: number; dz: number }, V3>({
  id: 'kinematics.stewart-ik/moved-pivot', concept: 'kinematics.stewart-ik', pattern: 'place-point', prompt: 'The platform turns and rises. Place the pivot.', difficulty: 3,
  generate: (r) => ({ i: r.int(0, 5), a: r.pick([45, 60, 90, -45, -60, -90]), dz: r.pick([0.5, 0.8]) }),
  scene: ({ i, a, dz }) => {
    const t0 = stTop(rotZ(0), [0, 0, ST_H]), c: V3 = [0, 0, ST_H + 0.15];
    const arc = Array.from({ length: 13 }, (_, k) => turn3(c, [0, 0, 1], (a * DEG * 0.9 * k) / 12, [1.45, 0, ST_H + 0.15]));
    return scene3([{ k: 'floor', size: 4, step: 0.5 }, ...stewartEls(t0, 'given', i), pt3(t0[i]!, 'accent', 0.1), t3(ad3(t0[i]!, [0, 0, 0.3]), 'this pivot', 'accent'),
      { k: 'axis3', point: [0, 0, ST_H], dir: [0, 0, 1], length: 2, role: 'accent' }, { k: 'path3', pts: arc, role: 'accent' },
      { k: 'arrow3', from: arc[11]!, to: turn3(c, [0, 0, 1], a * DEG, [1.45, 0, ST_H + 0.15]), role: 'accent' },
      t3([0, 0, ST_H + 0.85], `turn ${n(a)}°, up ${dz}`, 'accent')], STV);
  },
  widget: ({ i }) => ({ k: 'point3', start: stTop(rotZ(0), [0, 0, ST_H])[i]!, snap: 0.05 }),
  truth: ({ i, a, dz }) => cl3(stTop(rotZ(a * DEG), [0, 0, ST_H + dz])[i]!),
  tolerance: 0.2,
  reveal: ({ i, a, dz }) => { const t = stTop(rotZ(a * DEG), [0, 0, ST_H + dz]); return [...t.map((p, k): El3 => ({ k: 'segment3', a: p, b: t[(k + 1) % 6]!, role: 'truth', width: 3 })), pt3(t[i]!, 'truth', 0.11)]; },
  hints: ({ i, a, dz }) => { const p0 = stTop(rotZ(0), [0, 0, ST_H])[i]!, p1 = stTop(rotZ(a * DEG), [0, 0, ST_H])[i]!; return [
    [ring3(p0, 0.2)],
    [{ k: 'path3', pts: circle3([0, 0, ST_H], [0, 0, 1], p0), role: 'hint' }, note3([0, 0, ST_H + 1.5], 'circle about axis')],
    [pt3(p1, 'hint', 0.08, 'turned')],
    [nudge3(p1, up3(p1, dz), 'then rise')],
  ]; },
  misconceptions: [{ test: (p, { i, a }) => d3(p, stTop(rotZ(a * DEG), [0, 0, ST_H])[i]!) < 0.2, hint: () => [note3([0, 0, -0.3], 'rise too')] }],
}));

type EqPose = { x: number; y: number; ph: number };
const eqLens = (p: EqPose) => { const T = skTop([p.x, p.y], p.ph); return [d2(SK.B[0]!, T[0]!), d2(SK.B[1]!, T[1]!)]; };
const eqOk = (p: EqPose) => { const [a, b] = eqLens(p); return Math.abs(a! - b!) < 0.05; };
P.push(defineProbe<{ ps: EqPose[] }, number[]>({
  id: 'kinematics.stewart-ik/equal-legs', concept: 'kinematics.stewart-ik', pattern: 'pick-picture', prompt: 'Pick every pose where both legs match.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ ps: Array.from({ length: 4 }, () => ({ x: r.pick([-1, 0, 0, 1]), y: r.pick([2, 2.5, 3]), ph: r.pick([-1, 0, 0, 1]) })) }),
    ({ ps }) => ps.some(eqOk) && ps.some((p) => !eqOk(p)) && ps.every((p) => eqOk(p) || Math.abs(eqLens(p)[0]! - eqLens(p)[1]!) > 0.4) && new Set(ps.map((p) => JSON.stringify(p))).size === 4),
  scene: () => scene2([-6, -1.0, 6, 4.8], seg([-4.4, -0.3], [4.4, -0.3], 'fixed', 3), ...SK.B.flatMap((b, i) => [...legEl(b, skTop([0, 2.5], 0)[i]!), dot(b, 'given', 7)]),
    barEl(skTop([0, 2.5], 0)[0]!, skTop([0, 2.5], 0)[1]!, 'accent', 9), txt([0, 3.4], 'base pivots fixed', 16), txt([-4.4, 4.2], 'side view', 14, 'fixed')),
  widget: ({ ps }) => ({ k: 'pick', options: ps.map((p) => { const T = skTop([p.x, p.y], p.ph); return scene2([-4.4, -0.8, 4.4, 3.8], seg([-3.6, -0.3], [3.6, -0.3], 'fixed', 2.5), ...SK.B.flatMap((b, i) => legEl(b, T[i]!, 'given', 7, 3)), barEl(T[0]!, T[1]!, 'accent', 7)); }) }),
  truth: ({ ps }) => ps.map((p, i) => (eqOk(p) ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, 4.2], 'centred and level', 18)],
  hints: () => [
    [ring([0, 2.5], 0.6)],
    [note([3.6, 3.6], 'compare the legs', 15)],
    [note([3.6, 3.0], 'mirror image?', 15)],
    [seg([0, -0.3], [0, 4.0], 'hint', 1.5, true)],
  ],
  misconceptions: [{ test: (p, { ps }) => p.some((i) => !eqOk(ps[i]!)), hint: () => [note([-3.6, 3.4], 'one leg longer', 14)] }],
}));

// ═════════════ kinematics.universal-joint ═════════════
const UJ_C: V3 = [0, 0, 0.9];
const ujTip = (al: number, be: number): V3 => ad3(UJ_C, v3(mulV(mul(rotX(al * DEG), rotY(be * DEG)), [0, 0, 1.4])));
const ujEls = (al: number): El3[] => {
  const y2 = v3(mulV(rotX(al * DEG), [0, 1, 0]));
  return [{ k: 'segment3', a: [0, 0, 0], b: ad3(UJ_C, [0, 0, -0.35]), role: 'fixed', width: 8 },
    { k: 'segment3', a: ad3(UJ_C, [-0.35, 0, 0]), b: ad3(UJ_C, [0.35, 0, 0]), role: 'accent', width: 11 }, t3(ad3(UJ_C, [0.6, 0, 0]), 'α about x', 'accent'),
    { k: 'segment3', a: ad3(UJ_C, sc3(y2, -0.3)), b: ad3(UJ_C, sc3(y2, 0.3)), role: 'accent', width: 11 }, t3(ad3(UJ_C, sc3(y2, 0.55)), 'β', 'accent')];
};
P.push(defineProbe<{ al: number; be: number }, V3>({
  id: 'kinematics.universal-joint/shaft-tip', concept: 'kinematics.universal-joint', pattern: 'place-point', prompt: 'Both angles turn. Place the shaft tip.', difficulty: 4,
  generate: (r) => until(r, (r) => ({ al: r.sign() * r.pick([30, 45, 60]), be: r.sign() * r.pick([30, 45, 60]) }), () => true),
  scene: ({ al, be }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, ...ujEls(0), { k: 'segment3', a: UJ_C, b: ujTip(0, 0), role: 'given', width: 6 }, pt3(ujTip(0, 0), 'given', 0.07), t3(up3(ujTip(0, 0), 0.25), 'tip now'),
    t3([-1.6, 0, 2.6], `α = ${n(al)}°`, 'accent'), t3([-1.6, 0, 2.3], `β = ${n(be)}°`, 'accent'), t3([-1.6, 0, 2.0], 'R = Rx(α)·Ry(β)')], cam(4.6, [0, 0, 1.2], -0.8, 0.35)),
  widget: () => ({ k: 'point3', start: ujTip(0, 0), snap: 0.05 }),
  truth: ({ al, be }) => cl3(ujTip(al, be)),
  tolerance: 0.25,
  reveal: ({ al, be }) => [...ujEls(al).filter((e) => e.k === 'segment3').map((e) => ({ ...e, role: 'truth' }) as El3),
    { k: 'segment3', a: UJ_C, b: ujTip(0, be), role: 'truth', width: 2, dash: true } as El3,
    { k: 'path3', pts: Array.from({ length: 13 }, (_, j) => ujTip((al * j) / 12, be)), role: 'truth', width: 2.5 } as El3,
    { k: 'segment3', a: UJ_C, b: ujTip(al, be), role: 'truth', width: 6 }, pt3(ujTip(al, be), 'truth', 0.1)],
  hints: ({ al, be }) => [
    [ring3(ujTip(0, 0), 0.2)],
    [note3([1.4, 0, 2.6], 'β tilts first')],
    [{ k: 'segment3', a: UJ_C, b: ujTip(0, be), role: 'hint', width: 4 }, t3(up3(ujTip(0, be), 0.25), 'after β', 'hint')],
    [{ k: 'path3', pts: circle3(UJ_C, [1, 0, 0], ujTip(0, be)), role: 'hint' }],
  ],
  misconceptions: [{ test: (p, { al, be }) => d3(p, ad3(UJ_C, v3(mulV(mul(rotY(be * DEG), rotX(al * DEG)), [0, 0, 1.4])))) < 0.25, hint: () => [note3([1.4, 0, 0.3], 'order matters here')] }],
}));

type JT = 'hinge' | 'ujoint' | 'ball' | 'cyl';
const JT_N: Record<JT, number> = { hinge: 1, ujoint: 2, ball: 3, cyl: 2 };
const JT_L: Record<JT, string> = { hinge: 'hinge', ujoint: 'universal joint', ball: 'ball joint', cyl: 'cylindrical joint' };
P.push(defineProbe<{ j: JT }, number>({
  id: 'kinematics.universal-joint/count-freedoms', concept: 'kinematics.universal-joint', pattern: 'count', prompt: 'How many freedoms does this joint allow?', difficulty: 1,
  generate: (r) => ({ j: r.pick(['hinge', 'ujoint', 'ujoint', 'ball', 'cyl'] as JT[]) }),
  scene: ({ j }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, { k: 'segment3', a: [0, 0, 0], b: ad3(DEV_C, [0, 0, j === 'cyl' ? -0.6 : j === 'ball' ? -0.28 : 0]), role: 'fixed', width: 8 },
    ...(j === 'cyl' ? [{ k: 'segment3', a: ad3(DEV_C, [0, 0, -0.6]), b: ad3(DEV_C, [0, 0, 1.2]), role: 'given', width: 4 } as El3, { k: 'segment3', a: ad3(DEV_C, [0, 0, 0.0]), b: ad3(DEV_C, [0, 0, 0.5]), role: 'accent', width: 14 } as El3,
      { k: 'axis3', point: DEV_C, dir: [0, 0, 1], length: 3, role: 'accent' } as El3] : devEls(j as Dev)), t3([-1.3, 0, 2.0], JT_L[j])], cam(4.4, [0, 0, 1.1], -0.7, 0.35)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ j }) => JT_N[j],
  reveal: ({ j }) => [t3([0, 0, -0.3], `${JT_N[j]} freedoms`, 'truth')],
  hints: ({ j }) => [
    [ring3(DEV_C, 0.4)],
    [note3([1.4, 0, 2.3], 'count turning axes')],
    [note3([1.4, 0, 2.0], 'sliding counts too')],
    [note3([1.4, 0, 1.7], j === 'ujoint' ? 'two crossed pins' : j === 'cyl' ? 'turn and slide' : j === 'ball' ? 'any axis works' : 'one pin')],
  ],
  misconceptions: [{ test: (v, { j }) => j === 'ujoint' && v === 3, hint: () => [note3([1.4, 0, 0.6], 'no spin allowed')] }],
}));

type UM = 'tiltX' | 'tiltY' | 'spin' | 'tiltD';
const umCard = (m: UM): Scene2 => {
  const shaft = [seg([0, -1.1], [0, 1.2], 'given', 6), dot([0, -0.2], 'accent', 7)];
  const arr = m === 'spin' ? [poly(Array.from({ length: 13 }, (_, i): V2 => [0.55 * Math.cos(-0.3 + (i * 5) / 12), 0.6 + 0.18 * Math.sin(-0.3 + (i * 5) / 12)]), 'accent', false, false, 2.5), arrow([0.47, 0.73], [0.6, 0.62], 'accent')]
    : m === 'tiltX' ? turnArrow([0, -0.2], 1.1, 70 * DEG, 110 * DEG, 'accent') : m === 'tiltY' ? turnArrow([0, -0.2], 1.1, 110 * DEG, 70 * DEG, 'accent')
    : [arrow([0, 1.2], [0.7, 1.5], 'accent', undefined, 2.5)];
  const lab = m === 'spin' ? 'spin on shaft' : m === 'tiltX' ? 'tilt left' : m === 'tiltY' ? 'tilt right' : 'tilt forward';
  return scene2([-2, -1.5, 2, 1.8], ...shaft, ...arr, txt([0, -1.35], lab, 14, 'fixed'));
};
P.push(defineProbe<{ opts: UM[] }, number>({
  id: 'kinematics.universal-joint/no-spin', concept: 'kinematics.universal-joint', pattern: 'pick-picture', prompt: 'Which motion can a universal joint not make?', difficulty: 2,
  generate: (r) => ({ opts: r.shuffle(['tiltX', 'tiltY', 'spin', 'tiltD'] as UM[]) }),
  scene: () => scene3([{ k: 'floor', size: 3, step: 0.5 }, ...devEls('ujoint'), { k: 'segment3', a: [0, 0, 0], b: DEV_C, role: 'fixed', width: 8 }, t3([-1.3, 0, 2.0], 'universal joint')], cam(4.2, [0, 0, 1.1], -0.7, 0.35)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(umCard) }),
  truth: ({ opts }) => opts.indexOf('spin'),
  reveal: () => [{ k: 'path3', pts: circle3(ad3(DEV_C, [0, 0, 0.7]), [0, 0, 1], ad3(DEV_C, [0.35, 0, 0.7])), role: 'truth' }, t3(ad3(DEV_C, [0, 0, 1.05]), 'no spin', 'truth')],
  hints: () => [
    [ring3(DEV_C, 0.35)],
    [note3([1.4, 0, 2.2], 'two pins only')],
    [note3([1.4, 0, 1.9], 'pins ⟂ the shaft')],
    [{ k: 'axis3', point: DEV_C, dir: [0, 0, 1], length: 2.4, role: 'hint' }, note3(ad3(DEV_C, [0, 0, 1.3]), 'about this axis?')],
  ],
  misconceptions: [{ test: (c, { opts }) => opts[c] !== 'spin', hint: () => [note3([1.4, 0, 0.4], 'both tilts work')] }],
}));

// ═════════════ kinematics.stewart-mobility-count ═════════════
const legsN = (nL: number) => ({ b: Array.from({ length: nL }, (_, i): V3 => [1.8 * Math.cos((i * 360 / nL) * DEG), 1.8 * Math.sin((i * 360 / nL) * DEG), 0.12]),
  t: Array.from({ length: nL }, (_, i): V3 => [1.0 * Math.cos((i * 360 / nL + 180 / nL) * DEG), 1.0 * Math.sin((i * 360 / nL + 180 / nL) * DEG), ST_H]) });
const nLegEls = (nL: number, uK: number): El3[] => {
  const { b, t } = nL === 6 ? { b: ST_B, t: stTop(rotZ(0), [0, 0, ST_H]) } : legsN(nL);
  return [{ k: 'floor', size: 4, step: 0.5 },
    ...t.map((p, i): El3 => ({ k: 'segment3', a: p, b: t[(i + 1) % t.length]!, role: 'accent', width: 5 })),
    ...b.flatMap((q, i): El3[] => { const m = ad3(q, sc3(df3(t[i]!, q), 0.5)); return [{ k: 'segment3', a: q, b: m, role: 'given', width: 8 }, { k: 'segment3', a: m, b: t[i]!, role: 'given', width: 3.5 },
      ...(i < uK ? [{ k: 'segment3', a: ad3(q, [-0.12, 0, 0]), b: ad3(q, [0.12, 0, 0]), role: 'fixed', width: 9 } as El3, { k: 'segment3', a: ad3(q, [0, -0.12, 0]), b: ad3(q, [0, 0.12, 0]), role: 'fixed', width: 9 } as El3]
        : [{ k: 'sphere3', c: q, r: 0.09, role: 'given', opacity: 1 } as El3]), { k: 'sphere3', c: t[i]!, r: 0.09, role: 'given', opacity: 1 }]; })];
};
const SMV = cam(6.4, [0, 0, 0.9], -0.6, 0.4);
P.push(defineProbe<{ nL: number }, number>({
  id: 'kinematics.stewart-mobility-count/count-sps', concept: 'kinematics.stewart-mobility-count', pattern: 'count', prompt: 'Ball–slide–ball legs: what does Gruebler give?', difficulty: 3,
  generate: (r) => ({ nL: r.pick([3, 4, 6]) }),
  scene: ({ nL }) => scene3([...nLegEls(nL, 0), t3([-2.4, 0, 2.35], 'F = 6(N − g) + Σf'), t3([-2.4, 0, 2.05], `${nL} legs: S P S`)], SMV),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ nL }) => 6 + nL,
  reveal: ({ nL }) => [t3([0, 0, -0.4], `6(${2 * nL + 1} − ${3 * nL}) + ${7 * nL} = ${6 + nL}`, 'truth')],
  hints: ({ nL }) => [
    [note3([2.4, 0, 2.4], 'leg = two parts')],
    [note3([2.4, 0, 2.1], `N = ${2 * nL + 1}`)],
    [note3([2.4, 0, 1.8], `g = ${3 * nL}`)],
    [note3([2.4, 0, 1.5], `Σf = ${7 * nL}`)],
  ],
  misconceptions: [{ test: (v) => v === 6, hint: () => [note3([0, 0, -0.4], 'count, not reality')] }],
}));

P.push(defineProbe<{ nL: number; uK: number }, number>({
  id: 'kinematics.stewart-mobility-count/count-swap', concept: 'kinematics.stewart-mobility-count', pattern: 'count', prompt: 'Some base balls became universal joints. New count?', difficulty: 3,
  generate: (r) => { const nL = r.pick([3, 4, 6]); return { nL, uK: r.int(1, nL) }; },
  scene: ({ nL, uK }) => scene3([...nLegEls(nL, uK), t3([-2.4, 0, 2.35], 'F = 6(N − g) + Σf'), t3([-2.4, 0, 2.05], `crosses: U joints (${uK})`), t3([-2.4, 0, 1.75], `${nL} legs`)], SMV),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ nL, uK }) => 6 + nL - uK,
  reveal: ({ nL, uK }) => [t3([0, 0, -0.4], `${6 + nL} − ${uK} = ${6 + nL - uK}`, 'truth')],
  hints: ({ nL }) => [
    [note3([2.4, 0, 2.4], 'start from SPS')],
    [note3([2.4, 0, 2.1], `SPS gives ${6 + nL}`)],
    [note3([2.4, 0, 1.8], 'U: 2, S: 3')],
    [note3([2.4, 0, 1.5], 'each swap: −1')],
  ],
  misconceptions: [{ test: (v, { nL }) => v === 6 + nL, hint: () => [note3([0, 0, -0.4], 'swaps remove freedoms')] }],
}));

type XM = 'spin' | 'bend' | 'turnPlat' | 'slide';
const xmCard = (m: XM): Scene2 => {
  const leg = m === 'bend' ? [seg([0, -1.1], [0.3, 0.1], 'given', 8), seg([0.3, 0.1], [0, 1.2], 'given', 4)] : [seg([0, -1.1], [0, 0.1], 'given', 8), seg([0, 0.1], [0, 1.2], 'given', 4)];
  const arr = m === 'spin' ? [poly(Array.from({ length: 13 }, (_, i): V2 => [0.5 * Math.cos(-0.3 + (i * 5) / 12), 0.2 * Math.sin(-0.3 + (i * 5) / 12)]), 'accent', false, false, 2.5), arrow([0.42, 0.13], [0.55, 0.03], 'accent')]
    : m === 'bend' ? [arrow([0.4, 0.1], [0.9, 0.1], 'accent')] : m === 'slide' ? [arrow([0.4, 0.5], [0.4, 1.3], 'accent')]
    : [seg([-1.2, 1.25], [1.2, 1.25], 'accent', 6), arrow([0.9, 1.5], [1.4, 1.5], 'accent')];
  const lab = m === 'spin' ? 'leg spins' : m === 'bend' ? 'leg bends' : m === 'slide' ? 'leg slides' : 'platform turns';
  return scene2([-2, -1.6, 2, 1.8], ...leg, ...arr, txt([0, -1.4], lab, 14, 'fixed'));
};
P.push(defineProbe<{ opts: XM[] }, number>({
  id: 'kinematics.stewart-mobility-count/extra-motion', concept: 'kinematics.stewart-mobility-count', pattern: 'pick-picture', prompt: 'Count says 12, platform has 6. Extra motion?', difficulty: 3,
  generate: (r) => ({ opts: r.shuffle(['spin', 'bend', 'turnPlat', 'slide'] as XM[]) }),
  scene: () => scene3([...nLegEls(6, 0), t3([-2.4, 0, 2.35], 'count: 12'), t3([-2.4, 0, 2.05], 'platform: 6')], SMV),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(xmCard) }),
  truth: ({ opts }) => opts.indexOf('spin'),
  reveal: () => [{ k: 'path3', pts: circle3(ad3(ST_B[0]!, sc3(df3(stTop(rotZ(0), [0, 0, ST_H])[0]!, ST_B[0]!), 0.5)), v3(normalize(df3(stTop(rotZ(0), [0, 0, ST_H])[0]!, ST_B[0]!))), ad3(ad3(ST_B[0]!, sc3(df3(stTop(rotZ(0), [0, 0, ST_H])[0]!, ST_B[0]!), 0.5)), [0, 0.25, 0])), role: 'truth' }],
  hints: () => [
    [note3([2.4, 0, 2.4], 'one per leg')],
    [note3([2.4, 0, 2.1], 'balls both ends')],
    [note3([2.4, 0, 1.8], 'spin about itself')],
    [ring3(ST_B[0]!, 0.2), ring3(stTop(rotZ(0), [0, 0, ST_H])[0]!, 0.2)],
  ],
  misconceptions: [{ test: (c, { opts }) => opts[c] === 'turnPlat' || opts[c] === 'slide', hint: () => [note3([0, 0, -0.4], 'that one\'s real')] }],
}));

// ═════════════ kinematics.planar-truss ═════════════
const PT = { B: [[-4, 0], [4, 0], [-5, 4]] as V2[], C0: [0, 3] as V2, o: [[-1, -1], [1, -1], [0, 1]] as V2[] };
const PTV: View = [-7, -1.2, 7, 6.2];
const ptVert = (dx: number, dy: number, ph: number, k: number): V2 => ad(ad(PT.C0, [dx, dy]), rot(ph * DEG, PT.o[k]!));
const ptWall = (): El2[] => [seg([-5.4, 3.0], [-5.4, 5.0], 'fixed', 3), seg([-5.4, 4], PT.B[2]!, 'fixed', 2)];
P.push(defineProbe<{ dx: number; dy: number; ph: number; k: number }, number>({
  id: 'kinematics.planar-truss/set-leg', concept: 'kinematics.planar-truss', pattern: 'set-value', prompt: 'The platform makes this move. Set the leg.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ dx: r.int(-1, 1), dy: r.int(-1, 1), ph: r.pick([0, 90, -90, 180]), k: r.int(0, 2) }), ({ dx, dy, ph, k }) => (dx !== 0 || dy !== 0 || ph !== 0) && d2(PT.B[k]!, ptVert(dx, dy, ph, k)) > 1.2),
  scene: ({ dx, dy, ph, k }) => {
    const V = PT.o.map((o) => ad(PT.C0, o));
    return scene2(PTV, grid(1, 1), seg([-6.4, -0.36], [6.4, -0.36], 'fixed', 3), ...ptWall(), poly(V, 'accent', true, true, 2.5), dot(PT.C0, 'accent', 5),
      ...PT.B.flatMap((b, i) => (i === k ? [dot(b, 'given', 8), ring(b, 0.35)] : [...legEl(b, V[i]!, 'given', 8, 3.5), dot(b, 'given', 7)])),
      dot(V[k]!, 'accent', 9), txt(ad(V[k]!, [0.45, 0.4]), 'this corner', 14, 'accent'),
      txt([4.4, 5.6], `move (${n(dx)}, ${n(dy)})`, 18), txt([4.4, 4.9], `turn ${n(ph)}° about ●`, 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 9, step: 0.05, start: 0.5 }),
  truth: ({ dx, dy, ph, k }) => cl(d2(PT.B[k]!, ptVert(dx, dy, ph, k))),
  tolerance: 0.12,
  reveal: ({ dx, dy, ph, k }) => { const V = [0, 1, 2].map((i) => ptVert(dx, dy, ph, i)); return [poly(V, 'truth', true, false, 3), ...legEl(PT.B[k]!, V[k]!, 'truth'), truthText(ad(lerp2(PT.B[k]!, V[k]!, 0.5), [0.8, 0.3]), n(d2(PT.B[k]!, V[k]!), 2), 18)]; },
  hints: ({ dx, dy, ph, k }) => {
    const v1 = ptVert(dx, dy, ph, k), b = PT.B[k]!, c0 = ad(PT.C0, PT.o[k]!);
    const turned = PT.o.map((o) => ad(PT.C0, rot(ph * DEG, o))), tk = turned[k]!, ex = Math.abs(v1[0] - b[0]), ey = Math.abs(v1[1] - b[1]);
    return [
      [ring(c0, 0.45)],
      [{ ...poly(turned, 'hint', true, false, 2), dash: true } as El2, ...(ph ? turnArrow(PT.C0, 0.8, PI / 2, PI / 2 + ph * DEG, 'hint') : []), mark(tk), note(ad(PT.C0, [-2.7, -0.2]), ph ? `turned ${n(ph)}°` : 'no turn', 14)],
      [{ ...poly(turned.map((q) => ad(q, [dx, dy])), 'hint', true, false, 2.5), dash: true } as El2, ...(dx || dy ? [nudge(tk, ad(tk, [dx * 0.85, dy * 0.85]))] : []), mark(v1, 'moved corner')],
      [seg(b, [v1[0], b[1]], 'hint', 2), seg([v1[0], b[1]], v1, 'hint', 2),
        ...(ex > 0.01 ? [note([(b[0] + v1[0]) / 2, b[1] - 0.6 * Math.sign(v1[1] - b[1] || 1)], n(ex), 15)] : []),
        ...(ey > 0.01 ? [note([v1[0] + 0.5 * Math.sign(v1[0] - b[0] || 1), (b[1] + v1[1]) / 2], n(ey), 15)] : [])],
    ];
  },
  misconceptions: [{ test: (v, { k }) => Math.abs(v - d2(PT.B[k]!, ad(PT.C0, PT.o[k]!))) < 0.1, hint: () => [note([4.4, 3.9], 'use moved corner', 14)] }],
}));

const PG = { B1: [-3, 0] as V2, B2: [3, 0] as V2 };
const PGV: View = [-6.6, -1.2, 6.6, 5.8];
P.push(defineProbe<{ P0: V2; dl: number }, V2>({
  id: 'kinematics.planar-truss/leg-grows', concept: 'kinematics.planar-truss', pattern: 'place-point', prompt: 'Leg 1 lengthens. Where does the tip go?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ P0: [r.int(-2, 2), r.int(2, 4)] as V2, dl: r.pick([0.5, 1, 1.5]) }), ({ P0, dl }) => {
    const s = circX(PG.B1, d2(PG.B1, P0) + dl, PG.B2, d2(PG.B2, P0)); return s.length === 2 && inView(s[0]!, PGV, 0.4) && d2(s[0]!, P0) > 0.4;
  }),
  scene: ({ P0, dl }) => scene2(PGV, grid(1, 1), seg([-5.4, -0.36], [5.4, -0.36], 'fixed', 3), ...legEl(PG.B1, P0, 'accent'), ...legEl(PG.B2, P0), dot(PG.B1, 'given', 7), dot(PG.B2, 'given', 7), dot(P0, 'given', 8),
    txt(ad(lerp2(PG.B1, P0, 0.5), [-0.8, 0.2]), 'leg 1', 15, 'accent'), txt(ad(lerp2(PG.B2, P0, 0.5), [0.8, 0.2]), 'leg 2', 15), txt([-4.8, 5.1], `leg 1: +${dl}`, 18, 'accent'), txt([-4.8, 4.4], 'leg 2 unchanged', 14, 'fixed')),
  widget: () => ({ k: 'point', start: [5.2, 5.0], snap: 0.05 }),
  truth: ({ P0, dl }) => c2(circX(PG.B1, d2(PG.B1, P0) + dl, PG.B2, d2(PG.B2, P0))[0]!),
  tolerance: 0.25,
  reveal: ({ P0, dl }) => { const q = circX(PG.B1, d2(PG.B1, P0) + dl, PG.B2, d2(PG.B2, P0))[0]!; return [...legEl(PG.B1, q, 'truth'), ...legEl(PG.B2, q, 'truth'), truthPoint(q)]; },
  hints: ({ P0, dl }) => [
    [ring(P0, 0.4)],
    [nudge(P0, ad(P0, sc(df(P0, PG.B1), 0.6 / d2(P0, PG.B1))), 'pushes out')],
    [circ(PG.B2, d2(PG.B2, P0), 'hint', true)],
    [circ(PG.B1, d2(PG.B1, P0) + dl, 'hint', true)],
  ],
  misconceptions: [{ test: (p, { P0, dl }) => d2(p, ad(P0, sc(df(P0, PG.B1), dl / d2(P0, PG.B1)))) < 0.2, hint: () => [note([4.4, -0.8], 'leg 2 swings too', 14)] }],
}));

type TV = 'rpr3' | 'rr2' | 'mixed' | 'bars3' | 'vgt';
const TV_F: Record<TV, number> = { rpr3: 3, rr2: 1, mixed: 2, bars3: 0, vgt: 3 };
/** [N moving links, g joints] (a pin shared by three bodies counts 2). */
const TV_NG: Record<TV, [number, number]> = { rpr3: [7, 9], rr2: [3, 4], mixed: [4, 5], bars3: [4, 6], vgt: [7, 9] };
// the variable-geometry truss: B1, B2 on the ground; platform bar T1–T2; legs B1→T1, B2→T2 and B2→T1 (B2 and T1 are shared pins)
const VGT = { B1: [-0.2, 0] as V2, B2: [3.2, 0] as V2, T1: [0.9, 2.5] as V2, T2: [2.7, 2.7] as V2 };
const tvShared = (v: TV, o: V2, s: number): V2[] => (v === 'vgt' ? [VGT.B2, VGT.T1].map((q) => ad(o, sc(q, s))) : []);
const tvEls = (v: TV, o: V2, s: number): El2[] => {
  if (v === 'rpr3' || v === 'rr2') return mechEls(v, o, s);
  if (v === 'vgt') {
    const [B1, B2, T1, T2] = [VGT.B1, VGT.B2, VGT.T1, VGT.T2].map((q) => ad(o, sc(q, s))) as [V2, V2, V2, V2];
    return [...groundPivot(B1, s), ...groundPivot(B2, s), barEl(T1, T2, 'given', 9), ...legEl(B1, T1, 'given', 9, 4), ...legEl(B2, T2, 'given', 9, 4), ...legEl(B2, T1, 'given', 9, 4, 0.45),
      hingeEl(B1), hingeEl(T2), ...sharedPin(B2, 'given', 0.2), ...sharedPin(T1, 'given', 0.2)];
  }
  const p = MP.rpr3.map((q) => ad(o, sc(q, s)));
  if (v === 'bars3') return [...[0, 1, 2].flatMap((i) => groundPivot(p[i]!, s)), poly([p[3]!, p[4]!, p[5]!], 'given', true, true, 2.5), ...[0, 1, 2].map((i) => barEl(p[i]!, p[i + 3]!)), ...p.map((q) => hingeEl(q))];
  const r = MP.rpr2.map((q) => ad(o, sc(q, s)));
  return [...groundPivot(r[0]!, s), ...groundPivot(r[1]!, s), barEl(r[2]!, r[3]!, 'given', 9), ...legEl(r[0]!, r[2]!, 'given', 9, 4), barEl(r[1]!, r[3]!), ...r.map((q) => hingeEl(q))];
};
const TVO: V2 = [0.4, 0.5];
P.push(defineProbe<{ v: TV }, number>({
  id: 'kinematics.planar-truss/mobility', concept: 'kinematics.planar-truss', pattern: 'count', prompt: 'How many freedoms does this platform have?', difficulty: 2,
  generate: (r) => ({ v: r.pick(['rpr3', 'rpr3', 'rr2', 'mixed', 'bars3', 'vgt', 'vgt'] as TV[]) }),
  scene: ({ v }) => scene2([-1.4, -1.3, 12.6, 6.0], ...tvEls(v, TVO, 1.5), txt([9.3, 4.6], GRF, 22), txt([9.3, 3.8], 'N: moving links', 14, 'fixed'),
    txt([9.3, 3.2], 'collar: sliding leg', 14, 'fixed'), ...(v === 'vgt' ? [...sharedPin([8.55, 2.6], 'fixed', 0.13), txt([9.5, 2.6], 'shared pin', 14, 'fixed')] : [])),
  widget: () => ({ k: 'count', max: 9, start: 5 }),
  truth: ({ v }) => TV_F[v],
  reveal: ({ v }) => { const [N, g] = TV_NG[v]; return [truthText([9.3, 0.4], `3(${N} − ${g}) + ${g} = ${TV_F[v]}`, 20)]; },
  hints: ({ v }) => { const [N, g] = TV_NG[v], sh = tvShared(v, TVO, 1.5); return [
    sh.length ? [...sh.map((q) => ring(q, 0.5)), note([9.3, 1.9], 'pin joins 3 bodies', 15)] : [note([9.3, 1.9], 'sliding leg: 2 links', 15)],
    [note([9.3, 1.4], sh.length ? 'counts as 2 joints' : 'f = 1 everywhere', 15)],
    [note([9.3, 0.9], `N = ${N}, g = ${g}`, 17)],
    [note([9.3, 0.4], `3(${N} − ${g}) = ${n(3 * (N - g))}`, 17)],
  ]; },
  misconceptions: [
    { test: (x, { v }) => v === 'vgt' && x === 7, hint: () => [note([9.3, -0.4], 'pin joins three links', 14)] },
    { test: (x, { v }) => v !== 'rpr3' && v !== 'vgt' && x === 3, hint: () => [note([9.3, -0.4], 'legs differ here', 14)] },
  ],
}));

// ═════════════ kinematics.slider-crank ═════════════
const scX = (r: number, l: number, th: number) => r * Math.cos(th) + Math.sqrt(l * l - (r * Math.sin(th)) ** 2);
P.push(defineProbe<{ r: number; l: number; th: number }, number>({
  id: 'kinematics.slider-crank/slider-x', concept: 'kinematics.slider-crank', pattern: 'set-value', prompt: 'Crank at this angle: place the slider.', difficulty: 2,
  generate: (r) => ({ r: r.pick([1, 1.5, 2]), l: r.pick([3, 3.5, 4]), th: cl(r.pick([30, 60, 90, 120, 150, 210, 240, 300]) * DEG) }),
  scene: ({ r, l, th }) => {
    const C = pol(r, th);
    return scene2([-3.2, -2.6, 7.4, 2.9], { k: 'numberline', from: -2, to: 7, step: 1, role: 'fixed' }, ...groundPivot([0, 0], 0.8),
      barEl([0, 0], C, 'accent', 6), hingeEl(C), arcEl([0, 0], 0.5, 0, th, 'accent', 'θ'), ...lenBar([-2.8, 2.2], l, `rod ${l}`, 'given', 14), txt([-1.4, -1.6], `crank ${r}`, 14, 'accent'));
  },
  widget: () => ({ k: 'value', min: -2, max: 7, step: 0.05, start: -1.5, display: 'numberline' }),
  truth: ({ r, l, th }) => cl(scX(r, l, th)),
  tolerance: 0.15,
  reveal: ({ r, l, th }) => { const x = scX(r, l, th), C = pol(r, th); return [seg(C, [x, 0], 'truth', 5), sliderBlock([x, 0], 'truth', 0.4, 0.25), truthText([x, 0.8], n(x, 2), 16)]; },
  hints: ({ r, l, th }) => { const C = pol(r, th); return [
    [ring(C, 0.35)],
    [note([4.6, 2.3], 'rod reaches slider', 14)],
    [circ(C, l, 'hint', true)],
    [seg(C, [C[0], 0], 'hint', 2, true), note([4.6, 1.7], 'rod is hypotenuse', 14)],
  ]; },
  misconceptions: [{ test: (v, { r, l, th }) => Math.abs(v - (r * Math.cos(th) + l)) < 0.12, hint: () => [note([4.6, -1.9], 'rod is tilted', 14)] }],
}));

P.push(defineProbe<{ r: number; l: number }, number[]>({
  id: 'kinematics.slider-crank/sketch-x', concept: 'kinematics.slider-crank', pattern: 'sketch-curve', prompt: 'Crank turns once: sketch the slider position.', difficulty: 3,
  generate: (r) => ({ r: r.pick([1.5, 2]), l: r.pick([3, 3.5]) }),
  scene: ({ r, l }) => {
    const o: V2 = [-9.4, 1.6], C = ad(o, pol(r * 0.8, 60 * DEG)), xs = scX(r * 0.8, l * 0.8, 60 * DEG);
    return scene2([-10.4, -1.6, 12.8, 7.4], ...groundPivot(o, 0.8), seg(ad(o, [1, -0.3]), ad(o, [6.2, -0.3]), 'fixed', 3), barEl(o, C, 'accent', 6), barEl(C, ad(o, [xs, 0]), 'given', 5),
      sliderBlock(ad(o, [xs, 0]), 'given', 0.38, 0.24), hingeEl(C), arcEl(o, 0.5, 0, 60 * DEG, 'accent', 'θ'), arrow(ad(o, [0, -0.9]), ad(o, [xs, -0.9]), 'given', 'x'), txt([-7.0, 5.6], `crank ${r}, rod ${l}`, 15, 'fixed'),
      seg([0, 0], [12, 0], 'fixed', 2), seg([0, 0], [0, 6], 'fixed', 2),
      ...[0, 6, 12].map((x, i) => txt([x, -0.45], ['0°', '180°', '360°'][i]!, 13, 'fixed')), ...[2, 4, 6].map((y) => txt([-0.5, y], `${y}`, 13, 'fixed')),
      txt([6, -1.1], 'crank angle θ', 15), txt([-1.4, 6.9], 'slider x', 15));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6 }),
  truth: ({ r, l }) => Array.from({ length: 25 }, (_, i) => cl(scX(r, l, i * 15 * DEG))),
  reveal: ({ r, l }) => [{ k: 'param', f: (s) => [s, scX(r, l, s * 30 * DEG)], from: 0, to: 12, role: 'truth', width: 3 }],
  hints: ({ r, l }) => [
    [ring([-9.4, 1.6], 0.5)],
    [note([-7.0, 4.9], 'far, near, far', 15)],
    [seg([0, l + r], [12, l + r], 'hint', 1.5, true), seg([0, l - r], [12, l - r], 'hint', 1.5, true), note([10.6, l + r + 0.4], 'rod ± crank', 14)],
    [mark([0, l + r]), mark([6, l - r])],
  ],
}));

P.push(defineProbe<{ r: number; l: number; x: number }, V2>({
  id: 'kinematics.slider-crank/crank-pin', concept: 'kinematics.slider-crank', pattern: 'place-point', prompt: 'The slider sits here. Place the crank pin.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ r: r.pick([1.5, 2]), l: r.pick([3, 3.5]), x: r.pick([2, 2.5, 3, 3.5, 4]) }), ({ r, l, x }) => { const s = circX([0, 0], r, [x, 0], l); return s.length === 2 && Math.abs(s[0]![1]) > 0.5; }),
  scene: ({ r, l, x }) => scene2([-4.2, -2.9, 6.8, 2.9], grid(1, 1), ...groundPivot([0, 0], 0.8), seg([0.8, -0.3], [6, -0.3], 'fixed', 3), sliderBlock([x, 0], 'given', 0.4, 0.25), hingeEl([x, 0]),
    ...lenBar([-3.8, 2.2], l, 'rod', 'given', 14), ...lenBar([-3.8, 1.2], r, 'crank', 'accent', 14)),
  widget: () => ({ k: 'point', start: [-3.4, -2.2], snap: 0.05 }),
  truth: ({ r, l, x }) => c2(circX([0, 0], r, [x, 0], l)[0]!),
  judge: (p, { r, l, x }) => nearestOk(p, circX([0, 0], r, [x, 0], l), 0.2),
  reveal: ({ r, l, x }) => circX([0, 0], r, [x, 0], l).flatMap((c) => [seg([0, 0], c, 'truth', 5), seg(c, [x, 0], 'truth', 4)]),
  hints: ({ r, l, x }) => [
    [ring([x, 0], 0.45), ring([0, 0], 0.45)],
    [note([4.6, 2.4], 'pin: two distances', 14)],
    [circ([0, 0], r, 'hint', true)],
    [circ([x, 0], l, 'hint', true)],
  ],
  misconceptions: [{ test: (p, { r }) => Math.abs(len(p) - r) > 0.3, hint: () => [note([4.6, -2.4], 'crank length fixed', 14)] }],
}));

// ═════════════ kinematics.subproblem-2-skew ═════════════
// axis 1: the z axis. axis 2: the line along x through (0, y0, z0). q circles axis 1, p circles axis 2.
const SK2V = cam(5.6, [0.3, 0.3, 1.0], -0.75, 0.42);
const sk2Common = (cx: number, h: number, rho1: number, y0: number, z0: number, rho2: number): V3[] => {
  const s1 = rho1 * rho1 - cx * cx, s2 = rho2 * rho2 - (h - z0) ** 2;
  if (s1 < -1e-9 || s2 < -1e-9) return [];
  const ys1 = [Math.sqrt(Math.max(0, s1)), -Math.sqrt(Math.max(0, s1))], ys2 = [y0 + Math.sqrt(Math.max(0, s2)), y0 - Math.sqrt(Math.max(0, s2))];
  const out: V3[] = [];
  for (const a of ys1) if (ys2.some((b) => Math.abs(a - b) < 1e-6) && !out.some((o) => Math.abs(o[1] - a) < 1e-6)) out.push([cx, a, h]);
  return out;
};
type Sk2 = { c: V3; y0: number; z0: number; a: number; b: number };
const sk2Geo = ({ c, y0, z0, a, b }: Sk2) => {
  const p = turn3([0, y0, z0], [1, 0, 0], a * DEG, c), q = turn3([0, 0, 0], [0, 0, 1], b * DEG, c);
  return { p, q, rho1: Math.hypot(c[0], c[1]), rho2: Math.hypot(c[1] - y0, c[2] - z0) };
};
const sk2Els = (s: Sk2): El3[] => {
  const g = sk2Geo(s);
  return [{ k: 'floor', size: 4, step: 0.5 },
    { k: 'axis3', point: [0, 0, 1], dir: [0, 0, 1], length: 3.2, role: 'accent' }, t3([0, 0, 2.75], 'axis 1', 'accent'),
    { k: 'axis3', point: [0, s.y0, s.z0], dir: [1, 0, 0], length: 4, role: 'accent' }, t3([-1.9, s.y0, s.z0 + 0.2], 'axis 2', 'accent'),
    { k: 'path3', pts: circle3([0, 0, 0], [0, 0, 1], g.q, 40), role: 'given' }, { k: 'path3', pts: circle3([0, s.y0, s.z0], [1, 0, 0], g.p, 40), role: 'given' },
    pt3(g.p, 'given', 0.08, 'p'), pt3(g.q, 'given', 0.08, 'q')];
};
P.push(defineProbe<Sk2, V3>({
  id: 'kinematics.subproblem-2-skew/circle-meet', concept: 'kinematics.subproblem-2-skew', pattern: 'place-point', prompt: 'Place where the two circles meet.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ c: [r.pick([0.6, 0.9, 1.2]), r.pick([-0.8, 0.7, 1.0]), r.pick([0.9, 1.3])] as V3, y0: r.pick([-0.6, 0.5]), z0: r.pick([1.6, 0.6]), a: r.sign() * r.int(3, 6) * 15, b: r.sign() * r.int(3, 6) * 15 }),
    (s) => { const g = sk2Geo(s); return g.rho2 > 0.5 && d3(g.p, s.c) > 0.6 && d3(g.q, s.c) > 0.6 && g.p[2] > 0.15; }),
  scene: (s) => scene3(sk2Els(s), SK2V),
  widget: () => ({ k: 'point3', start: [1.6, -1.4, 0.2], snap: 0.05 }),
  truth: (s) => cl3(s.c),
  judge: (p, s) => { const g = sk2Geo(s), sols = sk2Common(s.c[0], s.c[2], g.rho1, s.y0, s.z0, g.rho2); const e = Math.min(...sols.map((c) => d3(p, c))); return { ok: e <= 0.2, err: e }; },
  reveal: (s) => [pt3(s.c, 'truth', 0.12, 'meet')],
  hints: (s) => { const g = sk2Geo(s); return [
    [note3([1.8, 0, 2.6], 'on both circles')],
    [{ k: 'plane3', point: [s.c[0], 0, 1], normal: [1, 0, 0], size: 2.4, role: 'hint' }],
    [{ k: 'plane3', point: [0, 0, s.c[2]], normal: [0, 0, 1], size: 3, role: 'hint' }],
    [{ k: 'axis3', point: [s.c[0], 0, s.c[2]], dir: [0, 1, 0], length: 3, role: 'hint' }, note3([s.c[0], -1.6, s.c[2]], 'planes meet here')],
  ]; },
  misconceptions: [{ test: (p, s) => { const g = sk2Geo(s); return d3(p, g.p) < 0.25 || d3(p, g.q) < 0.25; }, hint: () => [note3([1.8, 0, 2.3], 'not p or q')] }],
}));

type Sk2c = { cx: number; h: number; rho1: number; y0: number; z0: number; rho2: number };
const SK2C: readonly Sk2c[] = [
  { cx: 0.6, h: 1.2, rho1: 1.0, y0: 0, z0: 1.8, rho2: 1.0 }, // 2: ys ±0.8 both
  { cx: 0.6, h: 1.2, rho1: 1.0, y0: 0.8, z0: 1.8, rho2: 0.6 }, // 1: y=0.8 only
  { cx: 0.6, h: 1.2, rho1: 1.0, y0: 1.6, z0: 1.8, rho2: 1.0 }, // 1: y=0.8 only
  { cx: 0.6, h: 1.2, rho1: 1.0, y0: 1.6, z0: 1.8, rho2: 0.6 }, // 0
  { cx: 0.6, h: 1.2, rho1: 0.8, y0: 0.0, z0: 2.2, rho2: 0.7 }, // 0: too high
  { cx: 0.8, h: 1.0, rho1: 1.0, y0: 0, z0: 1.4, rho2: 0.72111 }, // 2: ys ±0.6
];
const sk2cN = (s: Sk2c) => sk2Common(s.cx, s.h, s.rho1, s.y0, s.z0, s.rho2).length;
P.push(defineProbe<{ k: number }, number>({
  id: 'kinematics.subproblem-2-skew/count-meets', concept: 'kinematics.subproblem-2-skew', pattern: 'count', prompt: 'How many points lie on both circles?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, SK2C.length - 1) }),
  scene: ({ k }) => { const s = SK2C[k]!; return scene3([{ k: 'floor', size: 4, step: 0.5 },
    { k: 'axis3', point: [0, 0, 1], dir: [0, 0, 1], length: 3.2, role: 'accent' }, { k: 'axis3', point: [0, s.y0, s.z0], dir: [1, 0, 0], length: 4, role: 'accent' },
    { k: 'path3', pts: circle3([0, 0, s.h], [0, 0, 1], [s.rho1, 0, s.h], 48), role: 'given' }, { k: 'path3', pts: circle3([s.cx, s.y0, s.z0], [1, 0, 0], [s.cx, s.y0, s.z0 + s.rho2], 48), role: 'given' },
    t3([0, 0, 2.75], 'axis 1', 'accent'), t3([-1.9, s.y0, s.z0 + 0.2], 'axis 2', 'accent')], cam(4.6, [0.4, 0.2, 1.2], -0.35, 0.3)); },
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: ({ k }) => sk2cN(SK2C[k]!),
  reveal: ({ k }) => { const s = SK2C[k]!; return [...sk2Common(s.cx, s.h, s.rho1, s.y0, s.z0, s.rho2).map((c) => pt3(c, 'truth', 0.1)), t3([1.6, 0, 2.3], `${sk2cN(s)} common`, 'truth')]; },
  hints: ({ k }) => { const s = SK2C[k]!, s1 = Math.sqrt(Math.max(0, s.rho1 ** 2 - s.cx ** 2)), d = s.rho2 ** 2 - (s.h - s.z0) ** 2; return [
    [note3([1.6, 0, 2.6], 'planes share a line')],
    [{ k: 'axis3', point: [s.cx, 0, s.h], dir: [0, 1, 0], length: 3.4, role: 'hint' }],
    [pt3([s.cx, s1, s.h], 'hint', 0.07), pt3([s.cx, -s1, s.h], 'hint', 0.07), note3([s.cx, -1.8, s.h], 'circle 1 crosses')],
    d >= 0 ? [pt3([s.cx, s.y0 + Math.sqrt(d), s.h], 'hint', 0.07), pt3([s.cx, s.y0 - Math.sqrt(d), s.h], 'hint', 0.07), note3([s.cx, 1.9, s.h], 'circle 2 crosses')] : [note3([s.cx, 1.9, s.h], 'circle 2 misses')],
  ]; },
}));

const WO = { d: 1 };
const woSols = (W: V2) => { const phi = ang(W), a = Math.asin(WO.d / len(W)); return [phi - a, phi - PI + a]; };
P.push(defineProbe<{ W: V2; t0: number }, number>({
  id: 'kinematics.subproblem-2-skew/waist-offset', concept: 'kinematics.subproblem-2-skew', pattern: 'set-angle', prompt: 'Top view: turn the offset arm through W.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ W: [r.int(-3, 3), r.int(1, 3)] as V2, t0: cl(r.pick([-30, 0, 30]) * DEG) }), ({ W, t0 }) => len(W) > 2 && woSols(W).every((s) => angleDiff(s, t0) > 15 * DEG && angleDiff(s, -PI / 2) > 15 * DEG) && angleDiff(woSols(W)[0]! + PI / 3, woSols(W)[1]!) > 12 * DEG),
  scene: ({ W, t0 }) => {
    const u = pol(1, t0), nn: V2 = [-u[1], u[0]], a0 = sc(nn, WO.d);
    return scene2([-6.4, -3.2, 6.4, 3.8], grid(1, 1), circ([0, 0], 0.3, 'given', false, true), seg([0, 0], a0, 'fixed', 5), seg(ad(a0, sc(u, -0.5)), ad(a0, sc(u, 3.6)), 'fixed', 7),
      txt(ad(a0, sc(u, 3.9)), 'arm now', 13, 'fixed'), dot(W, 'accent', 9), txt(ad(W, [0.35, 0.4]), 'W', 20, 'accent'), txt([-4.8, 3.2], `offset ${WO.d}`, 15, 'fixed'), txt([-4.8, 2.6], 'arm stays offset', 14, 'fixed'));
  },
  widget: () => ({ k: 'angle', center: [0, 0], start: -PI / 2, radius: 2.4, snap: 2 * DEG }),
  truth: ({ W }) => cl(woSols(W)[0]!),
  judge: (p, { W }) => angOk(p, woSols(W), 6 * DEG),
  reveal: ({ W }) => woSols(W).flatMap((t) => { const u = pol(1, t), a = sc([-u[1], u[0]], WO.d); return [seg([0, 0], a, 'truth', 3), seg(ad(a, sc(u, -0.5)), ad(a, sc(u, 4)), 'truth', 4)]; }),
  hints: ({ W }) => [
    [ring(W, 0.4)],
    [circ([0, 0], WO.d, 'hint', true), note([0, -1.5], 'arm grazes this', 14)],
    [arrow([0, 0], W, 'hint', 'not straight', 2)],
    [seg(W, ad(W, sc(pol(1, woSols(W)[0]!), -3)), 'hint', 2, true)],
  ],
  misconceptions: [{ test: (p, { W }) => angleDiff(p, ang(W)) < 5 * DEG, hint: () => [note([4.4, -2.6], 'mind the offset', 14)] }],
}));

// ═════════════ kinematics.subproblem-4 ═════════════
const S4V: View = [-7, -3.8, 7, 3.8];
P.push(defineProbe<{ X: V2; q1: V2; q2: V2 }, V2>({
  id: 'kinematics.subproblem-4/three-circles', concept: 'kinematics.subproblem-4', pattern: 'place-point', prompt: 'Place the point on all three circles.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ X: [r.int(-3, 3), r.int(-2, 2)] as V2, q1: [r.int(-5, -1), r.int(-2, 2)] as V2, q2: [r.int(1, 5), r.int(-2, 2)] as V2 }), ({ X, q1, q2 }) => {
    const r0 = len(X), r1 = d2(X, q1), r2 = d2(X, q2);
    if (r0 < 1.2 || r1 < 1.2 || r2 < 1.2 || r0 > 3.6 || r1 > 3.6 || r2 > 3.6) return false;
    const pairs = [...circX([0, 0], r0, q1, r1), ...circX([0, 0], r0, q2, r2), ...circX(q1, r1, q2, r2)].filter((p) => d2(p, X) > 0.4);
    return pairs.every((p) => [d2(p, [0, 0]) - r0, d2(p, q1) - r1, d2(p, q2) - r2].filter((e) => Math.abs(e) < 0.4).length < 3) && d2(ad(X, [1.5, -1.5]), X) > 0;
  }),
  scene: ({ X, q1, q2 }) => scene2(S4V, grid(1, 1), circ([0, 0], len(X)), circ(q1, d2(X, q1)), circ(q2, d2(X, q2)), dot([0, 0], 'accent', 6, 'axes cross'), dot(q1, 'given', 6, 'q₁'), dot(q2, 'given', 6, 'q₂')),
  widget: () => ({ k: 'point', start: [6.2, 3.2], snap: 0.05 }),
  truth: ({ X }) => X,
  tolerance: 0.2,
  reveal: ({ X }) => [truthPoint(X, 'all three')],
  hints: ({ X, q1, q2 }) => [
    [note([-5.4, 3.3], 'one shared point', 14)],
    [ring(q1, 0.35), ring(q2, 0.35)],
    [...circX(q1, d2(X, q1), q2, d2(X, q2)).map((p) => mark(p))],
    [circ([0, 0], len(X), 'hint', false)],
  ],
  misconceptions: [{ test: (p, { X, q1, q2 }) => circX(q1, d2(X, q1), q2, d2(X, q2)).some((c) => d2(p, c) < 0.25 && d2(c, X) > 0.3), hint: () => [note([5.0, -3.3], 'check third circle', 14)] }],
}));

type S4c = { cs: V2[]; rs: number[]; N: number };
const s4Count = (cs: V2[], rs: number[]) => {
  const cand = circX(cs[0]!, rs[0]!, cs[1]!, rs[1]!);
  return cand.filter((p) => Math.abs(d2(p, cs[2]!) - rs[2]!) < 1e-6).length;
};
P.push(defineProbe<S4c, number>({
  id: 'kinematics.subproblem-4/count-pairs', concept: 'kinematics.subproblem-4', pattern: 'count', prompt: 'How many points lie on all three circles?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const N = r.int(0, 2), X1: V2 = [r.int(-2, 2), r.int(-1, 1)], X2: V2 = [X1[0] + r.pick([-2, 2]), X1[1] + r.pick([-2, 2])];
    const cs: V2[] = [[r.int(-5, -3), r.int(-2, 2)], [r.int(3, 5), r.int(-2, 2)], [r.int(-1, 1), r.pick([-3, 3])]];
    if (N === 2) { const m = mid(X1, X2), dd = df(X2, X1), nn: V2 = [-dd[1], dd[0]]; [-1.2, 1.0, 0.4].forEach((t, i) => { cs[i] = ad(m, sc(nn, t)); }); }
    const rs = cs.map((c) => d2(c, X1));
    if (N === 0) rs[2] = rs[2]! + 0.7;
    return { cs: cs.map(c2), rs: rs.map(cl), N };
  }, ({ cs, rs, N }) => s4Count(cs, rs) === N && rs.every((x) => x > 1 && x < 4.2) && cs.every((c) => inView(c, S4V, 1))),
  scene: ({ cs, rs }) => scene2(S4V, grid(1, 1), ...cs.map((c, i) => circ(c, rs[i]!, 'given')), ...cs.map((c) => dot(c, 'fixed', 5))),
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: ({ N }) => N,
  reveal: ({ cs, rs }) => circX(cs[0]!, rs[0]!, cs[1]!, rs[1]!).filter((p) => Math.abs(d2(p, cs[2]!) - rs[2]!) < 1e-6).map((p) => truthPoint(p)),
  hints: ({ cs, rs }) => [
    [note([-5.4, 3.3], 'on all three', 14)],
    [...circX(cs[0]!, rs[0]!, cs[1]!, rs[1]!).map((p) => ring(p, 0.3))],
    [note([5.0, 3.3], 'two circles: ≤ 2', 14)],
    [circ(cs[2]!, rs[2]!, 'hint')],
  ],
  misconceptions: [{ test: (v, { N }) => v > N, hint: () => [note([5.0, -3.3], 'pairs don\'t count', 14)] }],
}));

const S4R: readonly { R1: number; a: number; rho: number; b: number; R2: number }[] = [
  { R1: 5, a: 3, rho: 4, b: 3, R2: 5 }, { R1: 5, a: 4, rho: 3, b: 4, R2: 5 }, { R1: 2.5, a: 1.5, rho: 2, b: 1.5, R2: 2.5 },
  { R1: 5, a: 3, rho: 4, b: 3, R2: 5 }, { R1: 2.5, a: 2, rho: 1.5, b: 2, R2: 2.5 }, { R1: 5, a: 4, rho: 3, b: 1.5, R2: 3.354102 },
];
P.push(defineProbe<{ k: number }, number>({
  id: 'kinematics.subproblem-4/circle-radius', concept: 'kinematics.subproblem-4', pattern: 'set-value', prompt: 'Two spheres meet in a circle. Its radius?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, S4R.length - 1) }),
  scene: ({ k }) => { const s = S4R[k]!, d = s.a + s.b, sc0 = 4.2 / Math.max(s.R1, s.R2 * 1.0); const q1: V2 = [-d * sc0 / 2, 0], q2: V2 = [d * sc0 / 2, 0];
    return scene2([-9, -4.9, 9, 4.9], circ(q1, s.R1 * sc0, 'given'), circ(q2, s.R2 * sc0, 'given'), seg(q1, q2, 'fixed', 1.5, true), dot(q1, 'given', 6), dot(q2, 'given', 6),
      txt([-7.4, 4.2], `R₁ = ${s.R1}`, 18), txt([-7.4, 3.4], `R₂ = ${n(s.R2, 2)}`, 18), txt([-7.4, 2.6], `d = ${d}`, 18), txt(ad(mid(q1, q2), [0, -0.4]), 'd', 15, 'fixed'), txt([6.6, 4.2], 'cut through centres', 14, 'fixed')); },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.1, start: 5.5 }),
  truth: ({ k }) => S4R[k]!.rho,
  tolerance: 0.12,
  reveal: ({ k }) => { const s = S4R[k]!, d = s.a + s.b, sc0 = 4.2 / Math.max(s.R1, s.R2), x = -d * sc0 / 2 + s.a * sc0; return [seg([x, -s.rho * sc0], [x, s.rho * sc0], 'truth', 4), truthText([x + 1.1, 0.4], `ρ = ${s.rho}`, 18)]; },
  hints: ({ k }) => { const s = S4R[k]!, d = s.a + s.b, sc0 = 4.2 / Math.max(s.R1, s.R2), q1: V2 = [-d * sc0 / 2, 0], x = q1[0] + s.a * sc0; return [
    [note([6.6, 3.4], 'circle seen edge-on', 14)],
    [seg([x, -4.6], [x, 4.6], 'hint', 1.5, true)],
    [seg(q1, [x, 0], 'hint', 3), note([(q1[0] + x) / 2, -0.6], `a = ${s.a}`, 14)],
    [seg(q1, [x, s.rho * sc0], 'hint', 2), note([6.6, 2.6], `R₁² = a² + ρ²`, 15)],
  ]; },
  misconceptions: [{ test: (v, { k }) => Math.abs(v - S4R[k]!.R1) < 0.15, hint: () => [note([6.6, -4.2], 'smaller than R₁', 14)] }],
}));

// ═════════════ kinematics.subproblem-5 ═════════════
type S5 = { p: V2; q: V2; del: number; dir: 1 | -1 };
const s5Roots = ({ p, q, del }: S5) => { const h = q[1] - p[1], w = Math.sqrt(del * del - h * h); return [q[0] - w - p[0], q[0] + w - p[0]]; };
const S5V: View = [-7.5, -3.6, 7.5, 4.2];
const S5T: readonly [number, number][] = [[5, 3], [5, 4], [2.5, 1.5], [2.5, 2], [5, 0], [3, 0]];
const genS5 = (r: Rng): S5 => until(r, (r) => { const [del, h] = r.pick(S5T as [number, number][]); const p: V2 = [r.int(-6, -2), r.pick([-2, -1, 0])]; return { p, q: [r.int(-1, 2), p[1] + r.sign() * h] as V2, del, dir: 1 as const }; },
  (s) => inView(s.q, S5V, 0.5) && s5Roots(s).every((t) => inView(ad(s.p, [t, 0]), S5V, 0.4)) && Math.abs(s5Roots(s)[0]! - s5Roots(s)[1]!) > 0.5);
const s5Base = (s: S5): El2[] => [grid(1, 1), seg([S5V[0], s.p[1]], [S5V[2], s.p[1]], 'fixed', 2, true), dot(s.p, 'given', 8, 'p'), arrow(s.p, ad(s.p, [1.2, 0]), 'accent', 'slide', 3),
  dot(s.q, 'given', 8, 'q'), circ(s.q, s.del, 'fixed', true), txt([-6, 3.6], `δ = ${s.del}`, 18)];
P.push(defineProbe<S5, V2>({
  id: 'kinematics.subproblem-5/place-stop', concept: 'kinematics.subproblem-5', pattern: 'place-point', prompt: 'p slides along the line. Place a stop.', difficulty: 2,
  generate: genS5,
  scene: (s) => scene2(S5V, ...s5Base(s)),
  widget: () => ({ k: 'point', start: [6.6, 3.6], snap: 0.05 }),
  truth: (s) => c2(ad(s.p, [s5Roots(s)[0]!, 0])),
  judge: (pt, s) => nearestOk(pt, s5Roots(s).map((t) => ad(s.p, [t, 0])), 0.2),
  reveal: (s) => s5Roots(s).map((t) => truthPoint(ad(s.p, [t, 0]), 'stop')),
  hints: (s) => [
    [ring(s.q, 0.4)],
    [note([5, 3.6], 'stays on line', 14)],
    [seg(s.q, [s.q[0], s.p[1]], 'hint', 2), note(ad([s.q[0], s.p[1]], [0.6, s.q[1] > s.p[1] ? -0.4 : 0.4]), 'foot', 14)],
    [note([5, 3.0], `δ² = ${n(Math.abs(s.q[1] - s.p[1]))}² + w²`, 15)],
  ],
  misconceptions: [{ test: (pt, s) => Math.abs(pt[1] - s.p[1]) > 0.3, hint: () => [note([5, -3.2], 'stay on line', 14)] }],
}));

P.push(defineProbe<S5, number>({
  id: 'kinematics.subproblem-5/slide-amount', concept: 'kinematics.subproblem-5', pattern: 'set-value', prompt: 'Set a slide amount θ that works.', difficulty: 3,
  generate: genS5,
  scene: (s) => scene2([-7.5, -3.6, 7.5, 4.2], ...s5Base(s)),
  widget: () => ({ k: 'value', min: -6, max: 14, step: 0.1, start: -5.8, display: 'slider' }),
  truth: (s) => cl(s5Roots(s)[1]!),
  judge: (v, s) => { const e = Math.min(...s5Roots(s).map((t) => Math.abs(v - t))); return { ok: e <= 0.15, err: e }; },
  reveal: (s) => s5Roots(s).map((t) => truthText(ad(s.p, [t, 0.6]), `θ = ${n(t, 2)}`, 16)),
  hints: (s) => [
    [ring(s.p, 0.4)],
    [note([5, 3.6], 'θ counts from p', 14)],
    [seg(s.q, [s.q[0], s.p[1]], 'hint', 2), mark([s.q[0], s.p[1]], 'foot')],
    [note([5, 3.0], `foot at θ = ${n(s.q[0] - s.p[0])}`, 15)],
  ],
  misconceptions: [{ test: (v, s) => s5Roots(s).some((t) => Math.abs(v - (t + s.p[0])) < 0.15) && !s5Roots(s).some((t) => Math.abs(v - t) < 0.15), hint: () => [note([5, -2.0], 'measure from p', 14)] }],
}));

const s5Card = (k: 0 | 1 | 2, tilt: number): Scene2 => {
  const c: V2 = [0, 0], R = 1.2, d = k === 0 ? 1.6 : k === 1 ? 1.2 : 0.5, u = pol(1, tilt), nn: V2 = [-u[1], u[0]], m = sc(nn, d);
  return scene2([-2.6, -1.8, 2.6, 1.8], circ(c, R, 'given', true), dot(c, 'given', 5), seg(ad(m, sc(u, -2.3)), ad(m, sc(u, 2.3)), 'accent', 2.5), arrow(ad(m, sc(u, -2.0)), ad(m, sc(u, -1.2)), 'accent'));
};
const S5N = ['no', 'exactly one', 'two'];
P.push(defineProbe<{ want: 0 | 1 | 2; ks: (0 | 1 | 2)[]; tilts: number[] }, number>({
  id: 'kinematics.subproblem-5/one-solution', concept: 'kinematics.subproblem-5', pattern: 'pick-picture', prompt: 'Which layout gives this many slide solutions?', difficulty: 2,
  generate: (r) => { const want = r.pick([0, 1, 1, 2] as (0 | 1 | 2)[]); const others = ([0, 1, 2] as (0 | 1 | 2)[]).filter((k) => k !== want); return { want, ks: r.shuffle([want, ...others, r.pick(others)]), tilts: Array.from({ length: 4 }, () => cl(r.pick([-20, 0, 15, 30]) * DEG)) }; },
  scene: ({ want }) => scene2([-6, -2.6, 6, 3.4], txt([0, 1.6], `${S5N[want]} solution${want === 2 ? 's' : ''}`, 36), txt([0, 0], 'line meets sphere', 18, 'fixed')),
  widget: ({ ks, tilts }) => ({ k: 'choice', options: ks.map((k, i) => s5Card(k, tilts[i]!)) }),
  truth: ({ want, ks }) => ks.indexOf(want),
  reveal: ({ want }) => [truthText([0, -1.4], want === 1 ? 'line just touches' : want === 2 ? 'line cuts through' : 'line misses', 20)],
  hints: () => [
    [note([0, -0.8], 'count the crossings', 15)],
    [note([0, -1.3], 'quadratic: 0, 1, 2', 15)],
    [note([0, -1.8], 'touching: one root', 15)],
    [note([0, -2.3], 'distance vs radius', 15)],
  ],
  misconceptions: [{ test: (c, { ks, want }) => ks[c] !== want, hint: () => [note([4, 2.8], 'count crossings again', 14)] }],
}));

// ═════════════ kinematics.reversed-chain ═════════════
const RC_TILES = ['gₛₜ(0)⁻¹', 'exp(−ξ̂₃θ₃)', 'exp(−ξ̂₂θ₂)', 'exp(−ξ̂₁θ₁)'];
P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'kinematics.reversed-chain/order-factors', concept: 'kinematics.reversed-chain', pattern: 'order-steps', prompt: 'Order the factors of the inverse map.', difficulty: 3,
  generate: (r) => ({ shown: scramble(r, 4) }),
  scene: () => scene2([-6, -2.6, 6, 3.4], txt([0, 2.2], 'gₛₜ = e₁ e₂ e₃ gₛₜ(0)', 28), txt([0, 1.0], 'eᵢ = exp(ξ̂ᵢθᵢ)', 18, 'fixed'), txt([0, -0.4], 'gₜₛ = gₛₜ⁻¹ = ?', 28)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => RC_TILES[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  reveal: () => [truthText([0, -1.6], 'gₛₜ(0)⁻¹ e₃⁻¹ e₂⁻¹ e₁⁻¹', 22)],
  hints: () => [
    [box([0, -0.4], 6.4, 1.0)],
    [note([0, -1.4], '(AB)⁻¹ = B⁻¹A⁻¹', 16)],
    [note([0, -1.9], 'last factor first', 15)],
    [note([0, -2.4], 'eᵢ⁻¹: negate θᵢ', 15)],
  ],
  misconceptions: [{ test: (p, { shown }) => shown[p[0]!] !== 0, hint: () => [note([4.4, 3.0], 'reverse the order', 14)] }],
}));

const RCA = { o: [-10, -2.5] as V2, L: [3, 2.4] };
P.push(defineProbe<{ t1: number; t2: number }, V2>({
  id: 'kinematics.reversed-chain/reversed-angles', concept: 'kinematics.reversed-chain', pattern: 'place-point', prompt: 'Seen from the tool: place its joint angles.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ t1: r.pick([30, 45, 60, 90]), t2: r.sign() * r.pick([30, 45, 60, 90]) }), ({ t1, t2 }) => Math.abs(t1 + t2) > 0.1 && t1 !== -t2 && !(t1 === t2)),
  scene: ({ t1, t2 }) => {
    const pts = chain(RCA.o, RCA.L, [t1 * DEG, t2 * DEG]);
    return scene2([-13.4, -6.6, 13.4, 6.6], armEl(pts, 'given', 12), ...turnArrow(RCA.o, 1, 0, t1 * DEG, 'accent', `${t1}°`), ...turnArrow(pts[1]!, 0.9, t1 * DEG, (t1 + t2) * DEG, 'accent', `${n(t2)}°`),
      seg(RCA.o, ad(RCA.o, [1.6, 0]), 'fixed', 1.5, true), seg(pts[1]!, ad(pts[1]!, pol(1.4, t1 * DEG)), 'fixed', 1.5, true),
      seg([0.5, 0], [12.5, 0], 'fixed', 2), seg([6.5, -6], [6.5, 6], 'fixed', 2),
      ...[-180, -90, 90, 180].map((d) => txt([6.5 + d / 30, -0.5], dg(d), 12, 'fixed')), ...[-180, -90, 90, 180].map((d) => txt([5.6, d / 30], dg(d), 12, 'fixed')),
      txt([11.6, 0.6], '1st angle', 14), txt([8.3, 6.1], '2nd angle', 14), txt([-10, 5.6], 'tool → base', 16, 'fixed'));
  },
  widget: () => ({ k: 'point', start: [11.5, -5.5], snap: 0.25 }),
  truth: ({ t1, t2 }) => [cl(6.5 - t2 / 30), cl(-t1 / 30)],
  tolerance: 0.3,
  reveal: ({ t1, t2 }) => [truthPoint([6.5 - t2 / 30, -t1 / 30], `(${dg(-t2)}, ${dg(-t1)})`)],
  hints: ({ t1, t2 }) => { const pts = chain(RCA.o, RCA.L, [t1 * DEG, t2 * DEG]); return [
    [ring(pts[2]!, 0.5)],
    [note([-4.4, 5.6], 'tip joint first', 14)],
    [note([-4.4, 5.0], 'turning back: negate', 14)],
    [seg([6.5 - t2 / 30, -6], [6.5 - t2 / 30, 6], 'hint', 1.5, true)],
  ]; },
  misconceptions: [
    { test: (p, { t1, t2 }) => d2(p, [6.5 + t2 / 30, t1 / 30]) < 0.3, hint: () => [note([10, -5.2], 'negate the angles', 14)] },
    { test: (p, { t1, t2 }) => d2(p, [6.5 - t1 / 30, -t2 / 30]) < 0.3, hint: () => [note([10, -5.2], 'swap the order', 14)] },
  ],
}));

const invElbow = (): El2[] => {
  const pts: V2[] = [[0, 0], [0, 1.0], [2.6, 2.6], [5.0, 1.8], [5.8, 1.0]];
  return [armEl(pts, 'given', 12), ...wristAxes([0, 1.0], 1, false), txt([0.2, -0.7], 'wrist at base', 14, 'accent'), dot([5.8, 1.0], 'accent', 8), txt([6.4, 0.4], 'tool', 14)];
};
P.push(defineProbe<{ opts: ArmT[] }, number>({
  id: 'kinematics.reversed-chain/inverse-elbow', concept: 'kinematics.reversed-chain', pattern: 'pick-picture', prompt: 'Reverse this arm. Which arm do you get?', difficulty: 3,
  generate: (r) => ({ opts: r.shuffle(['g6', 'elbow', 'scara', 'two'] as ArmT[]) }),
  scene: () => scene2([-4.4, -1.6, 10.4, 6.2], ...invElbow(), txt([7.6, 5.2], 'read tool → base', 16, 'fixed')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((t) => scene2([-1.6, -0.8, 11.5, 6.6], ...armPic(t, [0, 0], 1), txt([8.6, 5.8], ARM_NAME[t], 22))) }),
  truth: ({ opts }) => opts.indexOf('elbow'),
  reveal: () => [truthText([7.6, 4.2], 'elbow arm, aim g_d⁻¹', 18)],
  hints: () => [
    [ring([0, 1.0], 0.8)],
    [note([7.6, 3.6], 'swap base, tool', 15)],
    [note([7.6, 3.0], 'wrist goes last', 15)],
    [note([7.6, 2.4], 'six joints still', 15)],
  ],
  misconceptions: [{ test: (c, { opts }) => opts[c] === 'g6', hint: () => [note([7.6, 1.4], 'axes still meet', 14)] }],
}));

// @@END
