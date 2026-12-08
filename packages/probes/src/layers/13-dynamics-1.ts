// Dynamics, part 1: Lagrange's machinery (constraints, generalized coordinates and forces,
// L = T − V, momenta, ignorable coordinates), classic examples (spherical, sliding-pivot and
// double pendulums) and inertia (mass centre, inertia tensor, principal axes, boxes and solids,
// parallel axis, 6×6 inertia, two-link arm). Every probe is a picture: forces in violet,
// curves to sketch over time, energies as bars, inertia patterns as shaded matrices.
// Numbers use g = 10 m/s² so the pictures stay clean.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, box, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Rng, type ProbeDef,
} from '../kit.ts';
import {
  simulate, symEig, mulV, twoLinkM, twoLinkC, twoLinkAccel, twoLinkDefault, angleDiff, normalize, cross2, homog, rotZ,
  type TwoLink,
} from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type Box4 = readonly [number, number, number, number];
interface Ex { dash?: boolean; opacity?: number }
const G = 10;
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string, ex: Ex = {}): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}), ...ex });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: Ex & { fill?: boolean } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2, ex: Ex = {}): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, { closed: true, fill, ...ex });
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: number | ((i: I) => number)) => (p: number[], i: I) => {
  const e = rms(p, truth(i)); return { ok: e <= (typeof tol === 'number' ? tol : tol(i)), err: e };
};
const near = (a: number, b: number, tol = 1e-6) => Math.abs(a - b) <= tol;
const lerp2 = (a: V2, b: V2, s: number): V2 => [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s];
const polar = (c: V2, r: number, a: number): V2 => [c[0] + r * Math.cos(a), c[1] + r * Math.sin(a)];
const sgnStr = (x: number) => (x > 0 ? `+${n(x)}` : n(x));
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
const mean = (xs: readonly number[]) => xs.reduce((s, x) => s + x, 0) / xs.length;
const std = (xs: readonly number[]) => { const m = mean(xs); return Math.sqrt(mean(xs.map((x) => (x - m) ** 2))); };
/** Sampled y = f(x) as a polyline. */
const curve = (f: (x: number) => number, x0: number, x1: number, role: Role = 'given', width = 2.5, ex: Ex = {}, N = 80): El2 =>
  poly(xsOf(x0, x1, N + 1).map((x): V2 => [x, f(x)]), role, width, ex);
/** Plot axes: horizontal axis along y = y0 from x = 0 to X, vertical axis at x = 0 from ylo to yhi. */
function axes(X: number, y0: number, ylo: number, yhi: number, xl: string, yl: string, xt: { at: number; label: string }[] = [], yt: { at: number; label: string }[] = []): El2[] {
  return [
    arr([0, y0], [X + 0.5, y0], 'fixed', 1.6), arr([0, ylo], [0, yhi], 'fixed', 1.6),
    txt([X + 0.7, y0 - 0.45], xl, 15, 'fixed'), txt([0.15, yhi + 0.35], yl, 15, 'fixed'),
    ...xt.flatMap((k): El2[] => [seg([k.at, y0 - 0.12], [k.at, y0 + 0.12], 'fixed', 1.5), txt([k.at, y0 - 0.45], k.label, 13, 'fixed')]),
    ...yt.flatMap((k): El2[] => [seg([-0.12, k.at], [0.12, k.at], 'fixed', 1.5), txt([-0.6, k.at], k.label, 13, 'fixed')]),
  ];
}
/** A curved arrow around c from angle a0 to a1 (radians) — a spin or a torque. */
function spin(c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string, width = 2.5): El2[] {
  const N = 18, ps = xsOf(a0, a1, N + 1).map((a) => polar(c, r, a));
  return [poly(ps.slice(0, -1), role, width), arr(ps[N - 1]!, ps[N]!, role, width, label)];
}
/** Hatched mount (a fixed pivot) at p. */
const mount = (p: V2, w = 0.7): El2[] => [seg([p[0] - w / 2, p[1]], [p[0] + w / 2, p[1]], 'fixed', 3),
  ...[0, 1, 2, 3].map((k) => seg([p[0] - w / 2 + 0.1 + k * (w - 0.2) / 3, p[1]], [p[0] - w / 2 + 0.1 + k * (w - 0.2) / 3 + 0.14, p[1] + 0.16], 'fixed', 1.2))];
/** Shift (and scale about the origin) an element for thumbnails. */
function tr(e: El2, dx: number, dy: number, s = 1): El2 {
  const m = (p: V2): V2 => [p[0] * s + dx, p[1] * s + dy];
  switch (e.k) {
    case 'segment': return { ...e, a: m(e.a), b: m(e.b) };
    case 'arrow': return { ...e, from: m(e.from), to: m(e.to) };
    case 'text': case 'point': return { ...e, at: m(e.at) };
    case 'polyline': return { ...e, pts: e.pts.map(m) };
    case 'circle': return { ...e, c: m(e.c), r: e.r * s };
    case 'arm': return { ...e, pts: e.pts.map(m) };
    default: return e;
  }
}
/** One targeted misconception per wrong card of a choice probe. */
function optMis<I extends { answer: number }>(count: number, kindOf: (i: I, k: number) => string, hints: Record<string, (i: I) => El2[]>) {
  return Array.from({ length: count }, (_, k) => ({
    test: (p: number, i: I) => p === k && k !== i.answer && !!hints[kindOf(i, k)],
    hint: (i: I) => (hints[kindOf(i, k)] ?? (() => [note([0, 0], 'look again')]))(i),
  }));
}
/** Oblique projection of a 3D point (x right, y into the page, z up). */
const ob = (p: readonly number[]): V2 => [p[0]! + 0.42 * p[1]!, p[2]! + 0.3 * p[1]!];
/** A box (centre c, half sizes h) drawn in oblique view: front, top and right faces. */
function obBox(c: V3, h: V3, role: Role = 'given', ex: Ex = {}): El2[] {
  const P = (sx: number, sy: number, sz: number) => ob([c[0] + sx * h[0], c[1] + sy * h[1], c[2] + sz * h[2]]);
  return [
    poly([P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1), P(-1, -1, 1)], role, 2, { closed: true, fill: true, ...ex }),
    poly([P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1)], role, 2, { closed: true, fill: true, ...ex }),
    poly([P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1)], role, 2, { closed: true, fill: true, ...ex }),
  ];
}
/** Planar two-link arm points (angles: θ₁ from +x, θ₂ relative). */
const arm2 = (base: V2, l1: number, l2: number, q1: number, q2: number): V2[] => {
  const e = polar(base, l1, q1); return [base, e, polar(e, l2, q1 + q2)];
};
const armEl = (pts: readonly V2[], role: Role = 'given', width = 12): El2 => ({ k: 'arm', pts, role, width });
/** A 2×2-style shaded cell grid (for inertia patterns): `on(i, j)` cells are filled. */
function cellGrid(nr: number, at: V2, cell: number, on: (i: number, j: number) => boolean, role: Role = 'given', blocks = 0): El2[] {
  const out: El2[] = [];
  for (let i = 0; i < nr; i++) for (let j = 0; j < nr; j++) {
    const x0 = at[0] + j * cell, y1 = at[1] - i * cell;
    out.push(rect(x0 + 0.04 * cell, y1 - cell + 0.04 * cell, x0 + cell - 0.04 * cell, y1 - 0.04 * cell, on(i, j) ? role : 'fixed', on(i, j), on(i, j) ? 1.6 : 0.8, on(i, j) ? {} : { opacity: 0.5 }));
  }
  if (blocks) {
    const s = blocks * cell;
    out.push(seg([at[0] + s, at[1] + 0.1], [at[0] + s, at[1] - nr * cell - 0.1], 'given', 2), seg([at[0] - 0.1, at[1] - s], [at[0] + nr * cell + 0.1, at[1] - s], 'given', 2));
  }
  return out;
}
const LET = ['A', 'B', 'C', 'D'];

export const probes: ProbeDef[] = [];

// ═════════════════════════ dynamics.cyclic-coordinate ═════════════════════════
// L = ½Aθ̇² + Bθ̇ψ̇ + ½ψ̇² − ψ² has no bare θ: p_θ = Aθ̇ + Bψ̇ stays put while the arm ψ is wiggled,
// unless a torque τ_θ drives θ (then ṗ_θ = τ_θ). M = [[A, B], [B, 1]] is positive definite (A > B²).
const CYC_AB: readonly (readonly [1 | 2, 0.5 | 1])[] = [[1, 0.5], [2, 0.5], [2, 1]];
const half = (x: number) => (x === 0.5 ? '½' : x === 1 ? '' : n(x));
interface CycI { A: 1 | 2; B: 0.5 | 1; td0: number; pd0: number; tau: number; w: number }
const CYC_V: Box4 = [-1.8, -4.4, 14.2, 8.6];
const cycP0 = ({ A, B, td0, pd0 }: CycI) => A * td0 + B * pd0;
const cycP = (i: CycI, X: number) => cycP0(i) + i.tau * (X / 3);
const cycTruth = (i: CycI) => xsOf(0, 12, 25).map((X) => cycP(i, X));
const cycL = ({ A, B }: { A: number; B: number }) => `L = ${A === 1 ? '½' : ''}θ̇² + ${half(B)}θ̇ψ̇ + ½ψ̇² − ψ²`;
const cycPsi = (i: CycI, X: number) => 5.3 + 1.8 * (i.pd0 / i.w) * Math.sin(i.w * X / 3);
const cycSketch = defineProbe<CycI, number[]>({
  id: 'dynamics.cyclic-coordinate/sketch-momentum', concept: 'dynamics.cyclic-coordinate', pattern: 'sketch-curve', prompt: 'Sketch p_θ = ∂L/∂θ̇ over time.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [A, B] = r.pick(CYC_AB), i: CycI = { A, B, td0: r.pick([-1, -0.5, 0.5, 1]), pd0: r.pick([-2, -1, 1, 2]), tau: r.pick([0, 0, 0, 0.5, -0.5]), w: r.pick([PI, 1.5 * PI]) };
      const p0 = cycP0(i), p4 = p0 + 4 * i.tau;
      if (near(p0, 0) && r() < 0.65) continue;
      if (Math.abs(p0) <= 2.5 && Math.abs(p4) <= 2.8 && !near(p0, i.td0) && !near(p0, A * i.td0)) return i;
    }
  },
  scene: (i) => scene2(CYC_V,
    txt([6.2, 8.0], cycL(i), 24),
    txt([1.4, 7.05], `θ̇(0) = ${n(i.td0)}`, 16), txt([4.9, 7.05], `ψ̇(0) = ${n(i.pd0)}`, 16, 'accent'),
    ...(i.tau ? [...spin([11.3, 7.05], 0.45, i.tau > 0 ? -2.4 : 1.6, i.tau > 0 ? 1.6 : -2.4, 'accent', undefined, 2.2), txt([12.9, 7.05], `τ_θ = ${n(i.tau)}`, 16, 'accent')] : [txt([12.4, 7.05], 'τ_θ = 0', 16, 'accent')]),
    arr([0, 5.3], [12.5, 5.3], 'fixed', 1.4), txt([-0.9, 5.3], 'ψ', 18, 'accent'),
    curve((X) => cycPsi(i, X), 0, 12, 'accent', 2.5, {}, 120),
    txt([13.2, 6.1], 'arm wiggled', 14, 'accent'),
    ...axes(12, 0, -3.4, 3.4, 't (s)', 'p_θ', [1, 2, 3, 4].map((t) => ({ at: 3 * t, label: String(t) })), [-3, -2, -1, 1, 2, 3].map((y) => ({ at: y, label: n(y) })))),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: cycTruth,
  judge: sketchJudge(cycTruth, 0.45),
  reveal: (i) => {
    const pk = [0.5, 1.5].map((k) => (3 * k * PI) / i.w);
    return [
      poly(cycTruth(i).map((y, k): V2 => [k / 2, y]), 'truth', 12, { opacity: 0.35 }),
      truthText([6.2, 6.3], i.tau ? `ṗ_θ = τ_θ = ${n(i.tau)}` : 'ṗ_θ = ∂L/∂θ = 0', 16),
      ...pk.flatMap((X): El2[] => (i.tau ? [] : [seg([X, cycPsi(i, X) - 0.15], [X, cycP(i, X)], 'truth', 1.5, { dash: true })])),
      truthText([9.4, cycP(i, 9.4) + (cycP(i, 9.4) > 0 ? -0.6 : 0.6)], i.tau ? 'τ ramps p_θ' : 'p_θ stays put', 15),
    ];
  },
  hints: (i) => [
    [box([6.2, 8.0], 7.8, 0.95), note([11.6, 8.0], 'any bare θ?', 15)],
    [note([9.4, -3.9], 'ṗ_θ = ∂L/∂θ + τ_θ', 16)],
    [note([3.4, -3.9], `p_θ = ${i.A === 1 ? '' : i.A}θ̇ + ${half(i.B)}ψ̇`, 16)],
    [seg([0, cycP(i, 0)], [3, cycP(i, 3)], 'hint', 3, { dash: true }), note([1.6, cycP0(i) + (cycP0(i) > 0 ? -0.55 : 0.55)], `p_θ(0) = ${n(cycP0(i))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.tau !== 0 && Math.abs(last(p) - p[0]! - 4 * i.tau) > 1.2, hint: (i) => [note([6, -3.9], `τ_θ drives it: ṗ_θ = ${n(i.tau)}`)] },
    { test: (p, i) => i.tau === 0 && std(p) > 0.5, hint: () => [note([6, -3.9], 'ψ wiggles, p_θ does not')] },
    { test: (p, i) => Math.abs(p[0]! - i.A * i.td0) < 0.3, hint: () => [note([6, -3.9], 'ψ̇ counts in p_θ too')] },
    { test: (p, i) => Math.abs(p[0]! - i.td0) < 0.3, hint: () => [note([6, -3.9], 'p_θ = ∂L/∂θ̇, not θ̇')] },
    { test: (p, i) => Math.abs(p[0]! - cycP0(i)) > 0.6, hint: () => [note([6, -3.9], 'start at p_θ(0) = ∂L/∂θ̇')] },
  ],
});

// The same L, seen through the body's rate: p_θ = Aθ̇ + Bψ̇ is fixed, so θ̇ = (p_θ − Bψ̇)/A moves against the arm.
interface RateI { A: 1 | 2; p0: number; amp: number; w: number; ph: number }
const rateB = ({ A }: RateI) => A / 2;
const ratePd = (i: RateI, X: number) => i.amp * Math.cos(i.w * X / 3 + i.ph);
const rateTd = (i: RateI, X: number) => (i.p0 - rateB(i) * ratePd(i, X)) / i.A;
const rateTruth = (i: RateI) => xsOf(0, 12, 25).map((X) => rateTd(i, X));
const cycRate = defineProbe<RateI, number[]>({
  id: 'dynamics.cyclic-coordinate/sketch-rate', concept: 'dynamics.cyclic-coordinate', pattern: 'sketch-curve', prompt: 'Sketch the body’s rate θ̇ over time.', difficulty: 3,
  generate: (r) => {
    const A = r.pick([1, 2] as const);
    return { A, p0: A * r.pick([-1, -0.5, 0, 0.5, 1]), amp: r.pick([2, 2.5, 3]), w: r.pick([PI / 2, PI]), ph: r.pick([0, PI / 2, PI, 1.5 * PI]) };
  },
  scene: (i) => scene2([-1.8, -4.4, 14.2, 6.0],
    txt([6.2, 5.3], cycL({ A: i.A, B: rateB(i) }), 24),
    txt([3.2, 4.3], `p_θ(0) = ${n(i.p0)}`, 16), txt([9.6, 4.3], 'τ_θ = 0', 16, 'accent'),
    ...axes(12, 0, -3.4, 3.4, 't (s)', 'rad/s', [1, 2, 3, 4].map((t) => ({ at: 3 * t, label: String(t) })), [-3, -2, -1, 1, 2, 3].map((y) => ({ at: y, label: n(y) }))),
    curve((X) => ratePd(i, X), 0, 12, 'accent', 2.2, { dash: true }, 120), txt([12.6, 3.3], 'ψ̇ - - -', 16, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: rateTruth,
  judge: sketchJudge(rateTruth, 0.4),
  reveal: (i) => [curve((X) => rateTd(i, X), 0, 12, 'truth', 9, { opacity: 0.4 }), truthText([12.6, 2.6], 'θ̇ ——', 16), truthText([6.2, -3.9], 'turns against arm', 16)],
  hints: (i) => [
    [box([6.2, 5.3], 7.8, 0.95)],
    [note([9.6, 3.5], 'p_θ stays put', 15)],
    [note([3.2, 3.5], i.A === 1 ? `θ̇ = ${n(i.p0)} − ½ψ̇` : `θ̇ = (${n(i.p0)} − ψ̇)/2`, 15)],
    [curve((X) => rateTd(i, X), 0, 3, 'hint', 3, { dash: true }), note([1.5, rateTd(i, 1.5) + (rateTd(i, 1.5) > ratePd(i, 1.5) ? 0.55 : -0.55)], 'first second', 14)],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.35, hint: () => [note([6.2, -3.9], 'p_θ is flat, θ̇ is not')] },
    { test: (p, i) => rms(p, xsOf(0, 12, 25).map((X) => (i.p0 + rateB(i) * ratePd(i, X)) / i.A)) < 0.45, hint: () => [note([6.2, -3.9], 'body turns against the arm')] },
    { test: (p, i) => Math.abs(mean(p) - i.p0 / i.A) > 0.5, hint: (i) => [note([6.2, -3.9], `average θ̇ = p_θ/${i.A}`)] },
  ],
});

// Which coordinates of a free-floating robot are ignorable (absent from L)? θ is the heading, ψ the arm joint.
type Pot = 'none' | 'grav' | 'tether';
interface IgnI { pot: Pot; jPsi: boolean; spring: boolean }
const IGN_Q = ['x', 'y', 'θ', 'ψ'];
const IGN_DOT = ['ẋ', 'ẏ', 'θ̇', 'ψ̇'];
/** Does the bare coordinate k appear in L? */
const ignIn = ({ pot, jPsi, spring }: IgnI) => [pot === 'tether', pot === 'grav', false, jPsi || spring];
const ignTruth = (i: IgnI) => ignIn(i).flatMap((b, k) => (b ? [] : [k]));
const ignV = ({ pot, spring }: IgnI) => {
  const t = [pot === 'grav' ? 'm g y' : pot === 'tether' ? '½κ x²' : '', spring ? '½c ψ²' : ''].filter(Boolean);
  return `V = ${t.length ? t.join(' + ') : '0'}`;
};
const IGN_LY = [2.5, 1.4, 0.3, -1.0];
const IGN_C: V2 = [-4.0, -0.4];
function miniRobot(c: V2, s: number, hi: number): El2[] {
  const phi = 20 * DEG, base: El2 = { k: 'body', pose: { t: phi, x: c[0], y: c[1] }, shape: [[-0.5 * s, -0.5 * s], [0.5 * s, -0.5 * s], [0.5 * s, 0.5 * s], [-0.5 * s, 0.5 * s]], role: 'given' };
  const j = polar(c, 0.55 * s, phi + 0.5), tip = polar(j, 1.2 * s, phi + 0.5 + 0.7);
  const out: El2[] = [base, seg(j, tip, 'given', 5), circ(j, 0.09 * s, 'given', { fill: true }), pt(c, 'given', 4)];
  if (hi === 0) out.push(arr([c[0] - 0.2 * s, c[1] - 1.0 * s], [c[0] + 0.9 * s, c[1] - 1.0 * s], 'accent', 3));
  if (hi === 1) out.push(arr([c[0] - 1.0 * s, c[1] - 0.3 * s], [c[0] - 1.0 * s, c[1] + 0.8 * s], 'accent', 3));
  if (hi === 2) out.push(...spin(c, 0.95 * s, -2.4, -0.6, 'accent'));
  if (hi === 3) out.push(...spin(j, 0.75 * s, phi - 0.2, phi + 1.0, 'accent', undefined, 3));
  return out;
}
/** A zig-zag spring from a to b. */
function zig(a: V2, b: V2, k = 7, amp = 0.18, role: Role = 'fixed'): El2 {
  const d: V2 = [b[0] - a[0], b[1] - a[1]], L = Math.hypot(d[0], d[1]), u: V2 = [d[0] / L, d[1] / L], v: V2 = [-u[1], u[0]];
  const pts: V2[] = [a, lerp2(a, b, 0.12)];
  for (let j = 1; j < 2 * k; j++) { const q = lerp2(a, b, 0.12 + (0.76 * j) / (2 * k)), s = j % 2 ? amp : -amp; pts.push([q[0] + v[0] * s, q[1] + v[1] * s]); }
  pts.push(lerp2(a, b, 0.88), b);
  return poly(pts, role, 1.8);
}
const ignPick = defineProbe<IgnI, number[]>({
  id: 'dynamics.cyclic-coordinate/pick-ignorable', concept: 'dynamics.cyclic-coordinate', pattern: 'pick-picture', prompt: 'Pick every coordinate missing from L.', difficulty: 3,
  generate: (r) => ({ pot: r.pick(['none', 'grav', 'tether'] as const), jPsi: r() < 0.55, spring: r() < 0.35 }),
  scene: (i) => {
    const c = IGN_C;
    return scene2([-7.2, -4.2, 7.2, 4],
      ...miniRobot(c, 1.6, -1),
      txt([-4.0, 3.2], i.pot === 'none' ? 'free-floating' : i.pot === 'grav' ? 'falls under gravity' : 'spring along x', 16, 'fixed'),
      ...(i.pot === 'grav' ? [arr([-1.6, 1.8], [-1.6, 0.6], 'fixed', 2.2, 'g')] : []),
      ...(i.pot === 'tether' ? [seg([-6.9, -2.2], [-6.9, 1.4], 'fixed', 3), circ([-6.75, c[1]], 0.13, 'fixed'), zig([-6.62, c[1]], [c[0] - 0.85, c[1]])] : []),
      txt([-5.5, -2.5], 'x, y: centre', 13, 'fixed'), txt([-2.8, -2.5], 'θ: heading', 13, 'fixed'),
      txt(polar(polar(c, 0.88, 20 * DEG + 0.5), 0.75, 20 * DEG + 0.45), 'ψ', 18),
      txt([3.2, IGN_LY[0]!], 'T = ½m(ẋ² + ẏ²)', 19),
      txt([3.2, IGN_LY[1]!], i.jPsi ? '+ ½J(ψ) θ̇² + K(ψ) θ̇ψ̇' : '+ ½J θ̇² + K θ̇ψ̇', 19),
      txt([3.2, IGN_LY[2]!], '+ ½k ψ̇²', 19),
      txt([3.2, IGN_LY[3]!], ignV(i), 19, 'accent'),
      txt([3.2, -2.3], 'L = T − V', 17, 'fixed'));
  },
  widget: () => ({ k: 'pick', options: IGN_Q.map((q, k) => scene2([-1.9, -1.9, 1.9, 1.9], ...miniRobot([-0.2, -0.1], 0.9, k), txt([1.2, 1.3], q, 26, 'accent'))) }),
  truth: ignTruth,
  reveal: (i) => {
    const inV = [i.pot === 'tether' ? 'x' : '', i.pot === 'grav' ? 'y' : '', i.spring ? 'ψ' : ''].filter(Boolean);
    const wV = ignV(i).length * 0.19 + 0.5;
    const cons: Record<string, string> = { x: 'p_x const', y: 'p_y const', θ: 'p_θ: spin const', ψ: 'p_ψ const' };
    return [
      ...(i.jPsi ? [poly([[0.0, 1.0], [6.4, 1.0], [6.4, 1.8], [0.0, 1.8]], 'truth', 2, { closed: true }), truthText([6.85, IGN_LY[1]!], '✗ ψ', 15)] : []),
      ...(inV.length ? [poly([[3.2 - wV / 2, -1.4], [3.2 + wV / 2, -1.4], [3.2 + wV / 2, -0.6], [3.2 - wV / 2, -0.6]], 'truth', 2, { closed: true }), truthText([3.2 + wV / 2 + 0.6, IGN_LY[3]!], `✗ ${inV.join(', ')}`, 15)] : []),
      ...ignTruth(i).map((k, j) => truthText([(j % 2 ? -2.6 : -5.4), -3.2 - 0.6 * Math.floor(j / 2)], cons[IGN_Q[k]!]!, 15)),
    ];
  },
  hints: (i) => {
    const ok = (k: number) => (ignIn(i)[k] ? '✗' : '✓');
    return [
      [box([3.2, 0.75], 6.8, 4.4)],
      [note([3.2, 3.4], 'bare q, not q̇', 16)],
      [...(i.jPsi ? [box([3.2, IGN_LY[1]!], 6.4, 0.75)] : []), box([3.2, IGN_LY[3]!], 4.6, 0.75), note([3.2, -1.75], 'positions here', 13)],
      [note([-4.0, -3.4], `x ${ok(0)}  y ${ok(1)}  ψ ${ok(3)}`, 16), note([-4.0, -3.95], '✓ = absent', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.includes(3) && i.jPsi, hint: () => [note([3.2, -3.3], 'J(ψ) contains ψ')] },
    { test: (p, i) => p.includes(3) && !i.jPsi && i.spring, hint: () => [note([3.2, -3.3], '½cψ² contains ψ')] },
    { test: (p, i) => p.includes(1) && i.pot === 'grav', hint: () => [note([3.2, -3.3], 'm g y contains y')] },
    { test: (p, i) => p.includes(0) && i.pot === 'tether', hint: () => [note([3.2, -3.3], '½κx² contains x')] },
    {
      test: (p, i) => ignTruth(i).some((k) => !p.includes(k)),
      hint: (i, p) => { const k = ignTruth(i).find((q) => !(p as number[] | undefined)?.includes(q)) ?? 2; return [note([3.2, -3.3], `only ${IGN_DOT[k]} appears, never ${IGN_Q[k]}`)]; },
    },
  ],
});
probes.push(cycSketch, cycRate, ignPick);

// ═════════════════════════ dynamics.torque-to-motion ═════════════════════════
// A torque pulse spins a one-joint arm (horizontal, no friction): parabola while pushed, then a straight coast.
interface PulseI { I: 1 | 2; tau: number; d: number }
const PULSE_V: Box4 = [-1.8, -5, 14.4, 8.6];
const PULSE_TB = 6.7, PULSE_TS = 0.35;
const pulseTh = ({ I, tau, d }: PulseI, t: number) => (t <= d ? 0.5 * (tau / I) * t * t : 0.5 * (tau / I) * d * d + (tau / I) * d * (t - d));
const pulseTruth = (i: PulseI) => xsOf(0, 12, 25).map((X) => pulseTh(i, X / 6));
const pulseSketch = defineProbe<PulseI, number[]>({
  id: 'dynamics.torque-to-motion/sketch-pulse', concept: 'dynamics.torque-to-motion', pattern: 'sketch-curve', prompt: 'Sketch the arm angle θ over 2 s.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const I = r.pick([1, 2] as const), tau = r.sign() * r.int(1, 4), d = r.pick([0.5, 1]);
      const i = { I, tau, d }, end = Math.abs(pulseTh(i, 2));
      if (end <= 4 && end >= 1) return i;
    }
  },
  scene: (i) => scene2(PULSE_V,
    arr([0, PULSE_TB], [12.5, PULSE_TB], 'fixed', 1.4), txt([-0.9, PULSE_TB], 'τ', 18, 'accent'),
    poly([[0, PULSE_TB], [0, PULSE_TB + i.tau * PULSE_TS], [6 * i.d, PULSE_TB + i.tau * PULSE_TS], [6 * i.d, PULSE_TB], [12, PULSE_TB]], 'accent', 3),
    txt([3 * i.d, PULSE_TB + i.tau * PULSE_TS + (i.tau > 0 ? 0.4 : -0.4)], `τ = ${n(i.tau)} N·m`, 14, 'accent'),
    txt([9.6, 8.1], `I = ${i.I} kg·m²`, 16), txt([9.6, 7.45], 'no friction', 14, 'fixed'),
    ...axes(12, 0, -4.4, 4.4, 't (s)', 'θ (rad)', [0.5, 1, 1.5, 2].map((t) => ({ at: 6 * t, label: n(t) })), [-4, -2, 2, 4].map((y) => ({ at: y, label: n(y) })))),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -4.2, yMax: 4.2 }),
  truth: pulseTruth,
  judge: sketchJudge(pulseTruth, 0.5),
  reveal: (i) => [curve((X) => pulseTh(i, X / 6), 0, 12, 'truth', 3.5), truthText([9, pulseTh(i, 1.5) + (i.tau > 0 ? -0.7 : 0.7)], 'coasts at ω', 16)],
  hints: (i) => {
    const s = Math.sign(i.tau), w = (i.tau / i.I) * i.d;
    return [
      [ring([6 * i.d, PULSE_TB], 0.5), note([6 * i.d + 2.2, PULSE_TB + 0.5 * s], 'then τ = 0', 15)],
      [nudge([0.3, 0], [2.2, 1.6 * s], s > 0 ? 'θ grows' : 'θ falls')],
      [note([8.5, -4.5 * s + (s > 0 ? 0 : 0)], `then ω = τΔt/I = ${n(w)}`, 15)],
      [curve((X) => pulseTh(i, X / 6), 0, 6 * i.d, 'hint', 3, { dash: true }), note([6 * i.d + 0.8, pulseTh(i, i.d) - 0.6 * s], 'pushed', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(last(p) - pulseTh(i, i.d)) < 0.5 || Math.abs(last(p)) < 0.4, hint: () => [note([8, -4.6 * 0 - 2.8], 'no friction: it keeps turning')] },
    { test: (p, i) => mean(p) * i.tau < 0, hint: () => [note([8, -2.8], 'τ’s sign sets the way')] },
  ],
});

// Which torque profile brings the arm to rest at the marked angle?
type Prof = 'rest' | 'push' | 'over' | 'short' | 'half';
const PROF: Record<Prof, [number, number, number][]> = {
  rest: [[0, 1, 1], [1, 2, -1]], push: [[0, 1, 1], [1, 2, 0]], over: [[0, 0.5, 1], [0.5, 2, -1]],
  short: [[0, 0.5, 1], [0.5, 1, -1], [1, 2, 0]], half: [[0, 1, 0.5], [1, 2, -0.5]],
};
interface RestI { I: 1 | 2; tau: 1 | 2; kinds: Prof[]; answer: number }
const restTarget = ({ I, tau }: RestI) => tau / I;
const restSim = (k: Prof, I: number, tau: number) => {
  const f = (t: number, x: number[]) => { const s = PROF[k].find(([a, b]) => t >= a - 1e-9 && t < b - 1e-9); return [x[1]!, ((s?.[2] ?? 0) * tau) / I]; };
  return last(simulate(f, [0, 0], 2, 0.005)).x;
};
const profCard = (k: Prof): Scene2 => {
  const ps: V2[] = [];
  for (const [a, b, v] of PROF[k]) { ps.push([2 * a, 1.3 * v], [2 * b, 1.3 * v]); }
  return scene2([-0.7, -2.2, 4.7, 2.1],
    arr([0, 0], [4.4, 0], 'fixed', 1.3), seg([0, -1.6], [0, 1.6], 'fixed', 1.3), txt([-0.35, 1.5], 'τ', 15, 'accent'), txt([4.4, -0.35], 't', 13, 'fixed'),
    seg([2, -1.7], [2, 1.7], 'fixed', 1, { dash: true, opacity: 0.5 }), txt([2, -1.9], '1 s', 11, 'fixed'), txt([4, -1.9], '2 s', 11, 'fixed'),
    poly([[0, 0], ...ps, [4, 0]], 'accent', 2.8));
};
const restChoice = defineProbe<RestI, number>({
  id: 'dynamics.torque-to-motion/choose-torque', concept: 'dynamics.torque-to-motion', pattern: 'pick-picture', prompt: 'Which torque parks the arm there?', difficulty: 3,
  generate: (r) => {
    const { options, answer } = shuffled<Prof>(r, 'rest', ['push', 'over', r.pick(['short', 'half'] as const)]);
    return { I: r.pick([1, 2] as const), tau: r.pick([1, 2] as const), kinds: options, answer };
  },
  scene: (i) => {
    const th = restTarget(i);
    return scene2([-4.6, -3.4, 4.6, 3.6],
      ...mount([0, 0], 0.01).slice(0, 0), circ([0, 0], 0.22, 'fixed', { fill: true }),
      armEl([[0, 0], [3, 0]], 'given', 12),
      seg([0, 0], polar([0, 0], 3.4, th), 'accent', 2.5, { dash: true }), txt(polar([0, 0], 3.75, th), 'stop here', 15, 'accent'),
      ...spin([0, 0], 1.0, 0.15, Math.min(th, 1.2) - 0.05, 'fixed', undefined, 1.8), txt(polar([0, 0], 2.0, Math.max(th / 2, 0.35)), `θ* = ${n(th)}`, 15),
      txt([-2.6, -1.7], `I = ${i.I} kg·m²`, 16), txt([-2.6, -2.4], `τ = ±${i.tau} N·m`, 16, 'accent'), txt([2.2, -2.4], 'starts at rest', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map(profCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [armEl([[0, 0], polar([0, 0], 3, restSim('rest', i.I, i.tau)[0]!)], 'truth', 12), truthText([2.2, -1.6], `rest at θ = ${n(restSim('rest', i.I, i.tau)[0]!)}`, 16)],
  hints: (i) => {
    const th = restTarget(i);
    return [
      [ring(polar([0, 0], 3, th), 0.5), note([2.2, -1.6], 'ends at rest', 14)],
      [note([-2.6, 2.6], 'speed-up = slow-down', 15)],
      [note([2.6, 2.6], 'push-only: never stops', 14)],
      [note([0, -3.1], `at 1 s: θ = ½(τ/I)·1² = ${n(th / 2)}`, 14)],
    ];
  },
  misconceptions: optMis<RestI>(4, (i, k) => i.kinds[k]!, {
    push: () => [note([0, -3.1], 'nothing ever slows it')],
    over: () => [note([0, -3.1], 'too much brake: it reverses')],
    short: () => [note([0, -3.1], 'stops, but too soon')],
    half: () => [note([0, -3.1], 'half push: half as far')],
  }),
});
// Same shoulder torque from rest, elbow locked; 1 kg at the elbow and at the tip of 1 m links (top view).
// The arm turns as one body: θ̈ = τ / I with I = Σ m d², and folding brings the tip nearer the shoulder.
type StK = 'A' | 'B' | 'same';
interface StI { q2: [number, number]; q1: [number, number]; kinds: StK[]; answer: number }
const stI = (q2: number) => 1 + 2 + 2 * Math.cos(q2 * DEG);
const stKind = ({ q2 }: { q2: [number, number] }): StK => (Math.abs(stI(q2[0]) - stI(q2[1])) < 1e-9 ? 'same' : stI(q2[0]) < stI(q2[1]) ? 'A' : 'B');
const ST_B: V2[] = [[-3.6, -0.2], [3.6, -0.2]], ST_S = 1.5, ST_TAU = 3;
const ST_TXT: Record<StK, string> = { A: 'A starts faster', B: 'B starts faster', same: 'both the same' };
const stPts = (k: number, q1: number, q2: number) => arm2(ST_B[k]!, ST_S, ST_S, q1 * DEG, q2 * DEG);
const stArm = (k: number, q1: number, q2: number, role: Role, op = 1): El2[] => {
  const pts = stPts(k, q1, q2);
  return [{ k: 'arm', pts, role, width: role === 'truth' ? 6 : 10, opacity: op }, circ(pts[1]!, 0.22, role, { fill: true, opacity: op }), circ(pts[2]!, 0.22, role, { fill: true, opacity: op })];
};
const stProbe = defineProbe<StI, number>({
  id: 'dynamics.torque-to-motion/same-torque-two-poses', concept: 'dynamics.torque-to-motion', pattern: 'pick-picture', prompt: 'Same torque on both arms. Which starts faster?', difficulty: 2,
  generate: (r) => {
    const same = r() < 0.3;
    for (;;) {
      const a = r.pick([0, 30, 60, 90, 120, 150]) * r.sign(), b = same ? r.pick([a, -a]) : r.pick([0, 30, 60, 90, 120, 150]) * r.sign();
      const q1: [number, number] = [r.pick([-60, -20, 20, 60, 100]), r.pick([-60, -20, 20, 60, 100])];
      if (!same && Math.abs(stI(a) - stI(b)) < 0.4) continue;
      if (same && q1[0] === q1[1] && a === b) continue;
      const k = stKind({ q2: [a, b] }), { options, answer } = shuffled<StK>(r, k, (['A', 'B', 'same'] as StK[]).filter((x) => x !== k));
      return { q2: [a, b], q1, kinds: options, answer };
    }
  },
  scene: (i) => scene2([-7.2, -3.7, 7.2, 3.8],
    ...[0, 1].flatMap((k) => [...stArm(k, i.q1[k]!, i.q2[k]!, 'given'), ...spin(ST_B[k]!, 0.55, -0.6, 2.4, 'accent', 'τ', 2.5)]),
    txt([-6.6, 3.3], 'A', 22), txt([6.6, 3.3], 'B', 22),
    txt([0, 3.35], 'same τ, from rest', 14, 'accent'), txt([0, 2.75], 'elbow locked', 13, 'fixed'), txt([0, 2.15], 'top view', 13, 'fixed'),
    txt([0, -3.35], '1 kg masses', 13, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2([-2, -1, 2, 1], txt([0, 0], ST_TXT[k], 20))) }),
  truth: (i) => i.answer,
  reveal: (i) => [...[0, 1].flatMap((k) => [...stArm(k, i.q1[k]! + (0.5 * ST_TAU / stI(i.q2[k]!)) / DEG, i.q2[k]!, 'truth', 0.75),
    truthText([ST_B[k]![0], -3.35], `I = ${n(stI(i.q2[k]!))}, θ̈ = ${n(ST_TAU / stI(i.q2[k]!))}`, 14)]), truthText([0, -2.75], 'blue: after 1 s', 13)],
  hints: (i) => [
    [0, 1].flatMap((k) => { const p = stPts(k, i.q1[k]!, i.q2[k]!); return [ring(p[1]!, 0.4), ring(p[2]!, 0.4)]; }),
    [...[0, 1].flatMap((k) => { const p = stPts(k, i.q1[k]!, i.q2[k]!); return [seg(p[0]!, p[2]!, 'hint', 2, { dash: true })]; }), note([0, 1.4], 'I = Σ m d²', 15)],
    [note([0, 0.8], 'tip nearer: easier', 14)],
    [0, 1].map((k) => note([ST_B[k]![0], -2.75], `I = 1 + ${n(2 + 2 * Math.cos(i.q2[k]! * DEG))}`, 14)),
  ],
  misconceptions: optMis<StI>(3, (i, k) => {
    const t = i.kinds[i.answer]!, c = i.kinds[k]!;
    return t === 'same' ? 'diff' : c === 'same' ? 'eq' : 'slow';
  }, {
    slow: () => [note([0, -2.2], 'folded: mass nearer the shoulder')],
    eq: () => [note([0, -2.2], 'the tip distances differ')],
    diff: () => [note([0, -2.2], 'same bend, same I')],
  }),
});
probes.push(pulseSketch, restChoice, stProbe);

// ═════════════════════════ dynamics.holonomic-constraint ═════════════════════════
// A rod of length 5 pins B to A: B can only sit at distance exactly 5.
const ON5: V2[] = [[5, 0], [-5, 0], [0, 5], [0, -5], [3, 4], [-3, 4], [3, -4], [-3, -4], [4, 3], [-4, 3], [4, -3], [-4, -3]];
const OFF5: V2[] = [[4, 4], [2, 4], [5, 1], [3, 3], [1, 5], [4, 2], [5, 2], [-4, 4], [-2, 4], [-3, 3], [2, -4], [-5, 2], [-1, -5], [4, -4], [-2, -3], [3, -2]];
interface RodI { B: V2; cands: V2[] }
/** A card's coordinate label: level with the point, on its far side from A (cards are wider than tall). */
const rodLabelAt = (c: V2): V2 => [c[0] + (c[0] < 0 ? -2.6 : 2.6), c[1]];
const rodTruth = ({ cands }: RodI) => cands.flatMap((c, k) => (near(Math.hypot(c[0], c[1]), 5) ? [k] : []));
const rodPick = defineProbe<RodI, number[]>({
  id: 'dynamics.holonomic-constraint/where-can-b-be', concept: 'dynamics.holonomic-constraint', pattern: 'pick-picture', prompt: 'Pick every spot B can reach.', difficulty: 2,
  generate: (r) => {
    const on = r.shuffle([...ON5]), off = r.shuffle([...OFF5]), k = r.int(1, 3);
    return { B: on[0]!, cands: r.shuffle([...on.slice(1, 1 + k), ...off.slice(0, 4 - k)]) };
  },
  scene: ({ B }) => scene2([-6.5, -6.5, 6.5, 6.5], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    seg([0, 0], B, 'given', 5), circ([0, 0], 0.25, 'accent', { fill: true }), txt([-1.6, 0.6], 'A fixed', 15, 'accent'),
    pt(B, 'given', 9, 'B'), txt([B[0] / 2 + (B[1] >= 0 ? -0.6 : 0.6), B[1] / 2 + 0.5], 'rod 5', 15)),
  widget: ({ cands }) => ({ k: 'pick', options: cands.map((c) => scene2([-6, -6, 6, 6], { k: 'grid', step: 1, role: 'fixed' },
    circ([0, 0], 0.3, 'accent', { fill: true }), seg([0, 0], c, 'given', 2, { dash: true }), pt(c, 'given', 7), txt(rodLabelAt(c), `(${n(c[0])}, ${n(c[1])})`, 15))) }),
  truth: rodTruth,
  reveal: ({ cands }) => [circ([0, 0], 5, 'truth'), truthText([0, 5.9], '|AB| = 5', 18),
    ...cands.map((c, k): El2 => {
      const on = near(Math.hypot(c[0], c[1]), 5);
      return pt(c, on ? 'truth' : 'fixed', on ? 9 : 7, `${LET[k]}: ${n(Math.hypot(c[0], c[1]), 1)}`);
    })],
  hints: ({ B }) => [
    [ring([0, 0], 0.5), ring(B, 0.5)],
    [note([3.2, -5.6], 'length stays 5', 16)],
    [{ k: 'arc', c: [0, 0], r: 5, a0: Math.atan2(B[1], B[0]) - 0.5, a1: Math.atan2(B[1], B[0]) + 0.5, role: 'hint' }],
    [seg([0, 0], [B[0], 0], 'hint', 3), seg([B[0], 0], B, 'hint', 3),
      ...(B[0] ? [note([B[0] / 2, B[1] >= 0 ? -0.5 : 0.5], n(Math.abs(B[0])), 15)] : []),
      ...(B[1] ? [note([B[0] + (B[0] >= 0 ? 0.5 : -0.5), B[1] / 2], n(Math.abs(B[1])), 15)] : []),
      note([0, B[1] >= 0 ? -1.6 : 1.6], `${n(Math.abs(B[0]))}² + ${n(Math.abs(B[1]))}² = 5²`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !rodTruth(i).includes(k)), hint: () => [note([0, -6.0], 'distance must be exactly 5')] },
    { test: (p, i) => rodTruth(i).some((k) => !p.includes(k)), hint: () => [note([0, -6.0], 'every spot at distance 5')] },
  ],
});

// Which rule can never be rewritten with positions only? Every card is a formula; some holonomic ones carry dots
// (a wheel rolling on a line: ẋ = r θ̇ undoes to x − rθ = c), so "has a dot" is not the cue: a changing heading φ is.
type Rule = 'rod' | 'table' | 'wire' | 'sphere' | 'wheel' | 'vrail' | 'skate' | 'coin';
const HOLO: Rule[] = ['rod', 'table', 'wire', 'sphere'];
const HOLO_DOT: Rule[] = ['wheel', 'vrail'];
const RULE_TXT: Record<Rule, string> = {
  rod: '|p_1 − p_2| = L', table: 'z = 0', wire: 'y = f(x)', sphere: '|p| = R', wheel: 'ẋ = r θ̇', vrail: 'ẋ = 0',
  skate: 'ẋ sin φ = ẏ cos φ', coin: 'ẋ = r θ̇ cos φ',
};
function ruleCard(k: Rule): Scene2 {
  const els: El2[] = [];
  if (k === 'rod') els.push(seg([-1.2, -0.5], [1.1, 0.6], 'given', 4), pt([-1.2, -0.5], 'given', 7), pt([1.1, 0.6], 'given', 7));
  if (k === 'table') els.push(seg([-1.8, -0.6], [1.8, -0.6], 'fixed', 3), rect(-0.6, -0.6, 0.6, 0.2, 'given'));
  if (k === 'wire') els.push(curve((x) => 0.5 * Math.sin(1.6 * x) - 0.1, -1.8, 1.8, 'fixed', 3), circ([0.4, 0.5 * Math.sin(0.64) - 0.1], 0.2, 'given', { fill: true }));
  if (k === 'sphere') els.push(circ([0, -0.2], 1.0, 'fixed'), pt(polar([0, -0.2], 1.0, 0.8), 'given', 8));
  if (k === 'wheel') els.push(seg([-1.8, -1.0], [1.8, -1.0], 'fixed', 2), circ([0, -0.3], 0.7, 'given'), seg([0, -0.3], polar([0, -0.3], 0.7, 1.2), 'given', 2),
    ...spin([0, -0.3], 0.95, 2.4, 1.2, 'fixed', 'θ', 1.8), arr([-1.5, -1.3], [-0.4, -1.3], 'fixed', 1.8, undefined));
  if (k === 'vrail') els.push(seg([0, -1.4], [0, 1.0], 'fixed', 3), circ([0, -0.1], 0.22, 'given', { fill: true }), arr([0.4, -0.5], [0.4, 0.4], 'fixed', 1.8));
  if (k === 'skate') els.push({ k: 'body', pose: { t: 0.5, x: 0, y: -0.1 }, shape: [[-1, -0.08], [1, -0.08], [1, 0.08], [-1, 0.08]], role: 'given' },
    arr([0, -0.1], polar([0, -0.1], 1.2, 0.5), 'fixed', 2), { k: 'arc', c: [0, -0.1], r: 0.55, a0: 0, a1: 0.5, role: 'fixed' }, txt([0.85, -0.35], 'φ', 14, 'fixed'));
  if (k === 'coin') els.push(seg([-1.8, -0.9], [1.8, -0.9], 'fixed', 2), { k: 'polyline', pts: xsOf(0, 2 * PI, 25).map((a): V2 => [0.25 * Math.cos(a), -0.15 + 0.7 * Math.sin(a)]), closed: true, fill: true, role: 'given', width: 2 },
    arr([0.4, -0.15], [1.4, 0.2], 'fixed', 2), ...spin([0, -0.15], 0.95, 1.9, 3.4, 'fixed', undefined, 1.8));
  return scene2([-2, -1.8, 2, 1.8], ...els, txt([0, 1.45], RULE_TXT[k], 15, 'accent'));
}
interface RuleI { kinds: Rule[]; answer: number }
const RULE_NOTE: V2 = [0, -2.8];
const ruleChoice = defineProbe<RuleI, number>({
  id: 'dynamics.holonomic-constraint/not-position-only', concept: 'dynamics.holonomic-constraint', pattern: 'pick-picture', prompt: 'Which rule cannot be written with positions only?', difficulty: 2,
  generate: (r) => {
    const dots = r.shuffle([...HOLO_DOT]).slice(0, r.int(1, 2)), hol = [...dots, ...r.shuffle([...HOLO]).slice(0, 3 - dots.length)];
    const { options, answer } = shuffled<Rule>(r, r.pick(['skate', 'coin'] as const), hol);
    return { kinds: options, answer };
  },
  scene: () => scene2([-6, -3.2, 6, 3.2],
    txt([0, 1.7], 'g(q) = 0 ?', 34), txt([0, 0.6], 'positions only', 18, 'fixed'),
    curve((x) => -1.6 + 0.35 * Math.sin(1.2 * x), -4.5, 4.5, 'fixed', 3), pt([1.2, -1.6 + 0.35 * Math.sin(1.44)], 'given', 9), txt([-3.6, -2.4], 'allowed set', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map(ruleCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([0, -2.8], `${LET[i.answer]}: φ keeps changing`, 18)],
  hints: (i) => {
    const dot = i.kinds.find((k) => HOLO_DOT.includes(k))!;
    return [
      [box([0, 1.7], 4.2, 1.1)],
      [note([0, -0.3], 'undo the dots?', 16)],
      [note([-3.4, 2.7], dot === 'wheel' ? 'ẋ = r θ̇ → x − rθ = c' : 'ẋ = 0 → x = c', 14)],
      [note([3.4, 2.7], 'heading φ: no undo', 14)],
    ];
  },
  misconceptions: optMis<RuleI>(4, (i, k) => i.kinds[k]!, {
    rod: () => [note(RULE_NOTE, 'a distance: positions only')],
    table: () => [note(RULE_NOTE, 'a height: positions only')],
    wire: () => [note(RULE_NOTE, 'a curve: positions only')],
    sphere: () => [note(RULE_NOTE, 'a radius: positions only')],
    wheel: () => [note(RULE_NOTE, 'x − r θ stays fixed')],
    vrail: () => [note(RULE_NOTE, 'x simply stays constant')],
  }),
});
probes.push(rodPick, ruleChoice);

// ═════════════════════════ dynamics.constraint-forces ═════════════════════════
// A frictionless wire can only push across itself: along the normal (the gradient of g).
interface WireI { kind: 0 | 1 | 2; x0: number }
const WIRES: { f: (x: number) => number; d: (x: number) => number }[] = [
  { f: (x) => 0.22 * x * x - 2.4, d: (x) => 0.44 * x },
  { f: (x) => 1.5 * Math.sin(0.8 * x) + 0.4, d: (x) => 1.2 * Math.cos(0.8 * x) },
  { f: (x) => 0.05 * x ** 3 - 0.9 * x + 0.3, d: (x) => 0.15 * x * x - 0.9 },
];
const wireP = ({ kind, x0 }: WireI): V2 => [x0, WIRES[kind]!.f(x0)];
const wireN = ({ kind, x0 }: WireI) => Math.atan2(1, -WIRES[kind]!.d(x0));
const lineErr = (p: number, a: number) => Math.min(angleDiff(p, a), angleDiff(p, a + PI));
const wireForce = defineProbe<WireI, number>({
  id: 'dynamics.constraint-forces/wire-push', concept: 'dynamics.constraint-forces', pattern: 'set-angle', prompt: 'Turn the line along the wire’s force.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const kind = r.int(0, 2) as 0 | 1 | 2, x0 = r.pick([-3.5, -3, -2.5, -2, -1.5, -1, 1, 1.5, 2, 2.5, 3, 3.5]);
      const s = Math.abs(WIRES[kind]!.d(x0)), y = WIRES[kind]!.f(x0);
      if (s >= 0.45 && s <= 2.2 && y > -2.6 && y < 3.2) return { kind, x0 };
    }
  },
  scene: (i) => {
    const P = wireP(i);
    return scene2([-6, -4, 6, 4.6], { k: 'grid', step: 1, role: 'fixed' },
      curve(WIRES[i.kind]!.f, -5.8, 5.8, 'given', 4, {}, 120), circ(P, 0.28, 'given', { fill: true }),
      arr([4.6, 3.9], [4.6, 2.9], 'fixed', 2, 'g'), txt([-4.3, 4.1], 'frictionless wire', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'angle', center: wireP(i), start: PI / 2, radius: 1.7 }),
  live: (i, p) => [seg(polar(wireP(i), 2.6, p + PI), polar(wireP(i), 2.6, p), 'pred', 1.5, { dash: true })],
  truth: wireN,
  judge: (p, i) => { const e = lineErr(p, wireN(i)); return { ok: e <= 8 * DEG, err: e }; },
  reveal: (i) => { const P = wireP(i), a = wireN(i); return [seg(polar(P, 2.4, a + PI), polar(P, 2.4, a), 'truth', 3), truthArrow(P, polar(P, 2.4, a)), truthText(polar(P, 2.8, a), '∇g', 18)]; },
  hints: (i) => {
    const P = wireP(i), a = wireN(i), t = a - PI / 2, u = polar([0, 0], 0.8, t), v = polar([0, 0], 0.8, a);
    return [
      [ring(P, 0.55)],
      [note([P[0], P[1] - 1.0 * Math.sign(Math.sin(a)) - 0.2], '⊥ to the wire', 15)],
      [seg(polar(P, 2.2, t + PI), polar(P, 2.2, t), 'hint', 3, { dash: true }), note(polar(P, 2.6, t), 'tangent', 14)],
      [poly([[P[0] + u[0]!, P[1] + u[1]!], [P[0] + u[0]! + v[0]!, P[1] + u[1]! + v[1]!], [P[0] + v[0]!, P[1] + v[1]!]], 'hint', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, wireN(i) + PI / 2) < 12 * DEG, hint: () => [note([0, -3.6], 'force ⊥ the motion')] },
    { test: (p) => lineErr(p, PI / 2) < 8 * DEG, hint: () => [note([0, -3.6], 'not gravity: ⊥ the wire')] },
  ],
});

// A mass on a circle is pushed along it so v = a t: the rod (the constraint) pulls inward with m v²/R, a parabola in t.
interface CircI { m: 1 | 2; R: 1 | 2; a: 1 | 2; T: 2 | 3 }
const CIRC_K = 6 / 40;   // plot units per newton (axis 0 … 40 N)
const circF = ({ m, R, a }: CircI, t: number) => (m * a * a * t * t) / R;
const circTruth = (i: CircI) => xsOf(0, 3 * i.T, 25).map((X) => CIRC_K * circF(i, X / 3));
const CIRC_C: V2 = [-5, 3.3];
const circSketch = defineProbe<CircI, number[]>({
  id: 'dynamics.constraint-forces/sketch-rod-pull', concept: 'dynamics.constraint-forces', pattern: 'sketch-curve', prompt: 'Sketch the rod’s pull over time.', difficulty: 3,
  promptFor: (i) => `Sketch the rod’s pull over ${i.T} s.`,
  generate: (r) => {
    for (;;) {
      const i: CircI = { m: r.pick([1, 2] as const), R: r.pick([1, 2] as const), a: r.pick([1, 2] as const), T: r.pick([2, 3] as const) };
      const F = circF(i, i.T);
      if (F >= 8 && F <= 40) return i;
    }
  },
  scene: (i) => {
    const P = polar(CIRC_C, 2, 0.5), back = 0.5 - PI / 2;
    return scene2([-8.6, -1.4, 12.4, 8.3],
      circ(CIRC_C, 2, 'fixed', { dash: true }), seg(CIRC_C, P, 'given', 3), circ(CIRC_C, 0.12, 'given', { fill: true }), circ(P, 0.28, 'given', { fill: true }),
      arr(P, polar(P, 1.5, 0.5 + PI / 2), 'given', 2.2, i.a === 1 ? 'v = t' : `v = ${i.a}t`),
      arr(polar(P, 1.55, back), polar(P, 0.35, back), 'accent', 3), txt(polar(P, 1.6, back - 0.45), 'push', 14, 'accent'),
      txt([-5, 6.4], 'top view', 14, 'fixed'), txt([-5, 0.4], `m = ${i.m} kg, R = ${i.R} m`, 15),
      ...axes(3 * i.T, 0, 0, 6.8, 't (s)', 'pull (N)', Array.from({ length: i.T }, (_, k) => ({ at: 3 * (k + 1), label: String(k + 1) })), [10, 20, 30, 40].map((F) => ({ at: CIRC_K * F, label: String(F) }))));
  },
  widget: (i) => ({ k: 'sketch', from: 0, to: 3 * i.T, samples: 25, yMin: -0.2, yMax: 6.6 }),
  truth: circTruth,
  judge: (p, i) => {
    const t = circTruth(i), e = rms(p, t);
    return { ok: e <= Math.max(0.25, 0.12 * last(t)) && p[12]! <= 0.4 * p[24]! + 0.05, err: e };
  },
  reveal: (i) => {
    const P = polar(CIRC_C, 2, 0.5), t = circTruth(i);
    return [poly(t.map((y, k): V2 => [(3 * i.T * k) / 24, y]), 'truth', 3.5), truthArrow(P, lerp2(P, CIRC_C, 0.62)), truthText(lerp2(P, CIRC_C, 0.3), 'rod', 14),
      truthText([1.5 * i.T, Math.min(6.3, t[12]! + 1.6)], 'm v²/R', 18)];
  },
  hints: (i) => {
    const P = polar(CIRC_C, 2, 0.5);
    return [
      [ring(P, 0.55), nudge(P, lerp2(P, CIRC_C, 0.55)), note([-5, -0.4], 'rod pulls inward', 14)],
      [note([-5, 7.3], 'pull = m v²/R', 16)],
      [mark([0, 0], '0 at start')],
      [mark([1.5 * i.T, circTruth(i)[12]!], `t = ${n(i.T / 2)}: ${n(circF(i, i.T / 2))} N`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, 1, 25).map((s) => s * last(circTruth(i)))) < Math.max(0.3, 0.12 * last(circTruth(i))), hint: () => [note([1.5 * 3, 7.6], 'v² grows faster than v')] },
    { test: (p) => std(p) < 0.3, hint: () => [note([4.5, 7.6], 'faster needs more pull')] },
    { test: (p, i) => i.a === 2 && rms(p, circTruth(i).map((y) => y / 2)) < 0.4, hint: () => [note([4.5, 7.6], 'v = a t: square both')] },
  ],
});

// Two pucks joined by a rigid rod on ice; F pushes puck 1. The rod carries part of F on to puck 2.
interface RtI { m1: 1 | 2 | 3; m2: 1 | 2 | 3; a: 1 | 2; dir: 1 | -1 }
const rtF = ({ m1, m2, a }: RtI) => (m1 + m2) * a;
const rtTruth = ({ m2, a }: RtI) => m2 * a;
const RT_X = 2.2, RT_S = 0.35;
const rtR = (m: number) => 0.3 + 0.12 * m;
const rtProbe = defineProbe<RtI, number>({
  id: 'dynamics.constraint-forces/rod-transmits', concept: 'dynamics.constraint-forces', pattern: 'set-value', prompt: 'How hard does the rod push puck 2?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: RtI = { m1: r.pick([1, 2, 3] as const), m2: r.pick([1, 2, 3] as const), a: r.pick([1, 2] as const), dir: r.sign() };
      if (rtF(i) <= 10 && (i.m1 !== i.m2 || r() < 0.3)) return i;
    }
  },
  scene: (i) => {
    const p1: V2 = [-RT_X * i.dir, 0], p2: V2 = [RT_X * i.dir, 0], r1 = rtR(i.m1), r2 = rtR(i.m2), F = rtF(i);
    const tail: V2 = [p1[0] - i.dir * (r1 + 0.2 + RT_S * F), 0];
    return scene2([-6.4, -3.0, 6.4, 3.0],
      seg([p1[0] + i.dir * r1, 0], [p2[0] - i.dir * r2, 0], 'given', 5),
      circ(p1, r1, 'given', { fill: true }), circ(p2, r2, 'given', { fill: true }),
      txt([p1[0], -r1 - 0.45], `puck 1: ${i.m1} kg`, 14), txt([p2[0], -r2 - 0.45], `puck 2: ${i.m2} kg`, 14),
      arr(tail, [p1[0] - i.dir * (r1 + 0.1), 0], 'accent', 3.5), txt([tail[0] + i.dir * 0.6, 0.45], `F = ${F} N`, 15, 'accent'),
      txt([0, 0.45], 'rigid rod', 13, 'fixed'), txt([0, 2.5], 'top view, ice', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0.5, display: 'slider' }),
  live: (i, p) => {
    const p2: V2 = [RT_X * i.dir, 0], r2 = rtR(i.m2);
    return p > 0 ? [arr([p2[0] + i.dir * (r2 + 0.1), 0], [p2[0] + i.dir * (r2 + 0.1 + RT_S * p), 0], 'pred', 3), txt([p2[0] + i.dir * (r2 + 0.4 + 0.5 * RT_S * p), 0.45], `${n(p)} N`, 13, 'pred')] : [];
  },
  truth: rtTruth,
  reveal: (i) => {
    const p1: V2 = [-RT_X * i.dir, 0], p2: V2 = [RT_X * i.dir, 0], f = rtTruth(i);
    return [
      truthArrow([p2[0], 1.0], [p2[0] + i.dir * RT_S * 2 * i.a, 1.0]), truthArrow([p1[0], 1.0], [p1[0] + i.dir * RT_S * 2 * i.a, 1.0]),
      truthText([p1[0], 1.45], `a = ${i.a}`, 14), truthText([p2[0], 1.45], `a = ${i.a}`, 14),
      truthText([0, -2.2], `rod: m₂a = ${n(f)} N`, 16),
    ];
  },
  hints: (i) => [
    [ring([RT_X * i.dir, 0], rtR(i.m2) + 0.25)],
    [note([0, 1.6], 'same a for both', 15)],
    [note([0, -1.7], 'a = F/(m₁ + m₂)', 15)],
    [note([0, -2.3], `a = ${n(rtF(i))}/${i.m1 + i.m2} = ${i.a}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, rtF(i), 0.01), hint: () => [note([0, -2.7], 'puck 1 needs some of it')] },
    { test: (p) => near(p, 0, 0.01), hint: () => [note([0, -2.7], 'only the rod moves puck 2')] },
    { test: (p, i) => i.m1 !== i.m2 && near(p, i.m1 * i.a, 0.01), hint: () => [note([0, -2.7], 'puck 2’s mass sets it')] },
    { test: (p, i) => i.m1 !== i.m2 && near(p, rtF(i) / 2, 0.01), hint: () => [note([0, -2.7], 'split by mass, not half')] },
  ],
});
// Two constraints at once: a pin held where two straight slots cross (g₁ = 0 and g₂ = 0), pulled by a string with F.
// Each slot pushes only across itself, along ∇gⱼ; the two multipliers are found together from λ₁∇g₁ + λ₂∇g₂ = −F.
interface TsI { a1: number; a2: number; fa: number; F: number }
const tsN = (a: number): V2 => [-Math.sin(a * DEG), Math.cos(a * DEG)];   // unit normal of a slot at angle a
const tsU = (a: number): V2 => [Math.cos(a * DEG), Math.sin(a * DEG)];
const tsMinusF = ({ fa, F }: TsI): V2 => [-F * Math.cos(fa * DEG), -F * Math.sin(fa * DEG)];
const tsSplit = (i: TsI): [V2, V2] => {
  const n1 = tsN(i.a1), n2 = tsN(i.a2), f = tsMinusF(i), det = n1[0] * n2[1] - n1[1] * n2[0];
  const l1 = (f[0] * n2[1] - f[1] * n2[0]) / det, l2 = (n1[0] * f[1] - n1[1] * f[0]) / det;
  return [[l1 * n1[0], l1 * n1[1]], [l2 * n2[0], l2 * n2[1]]];
};
const tsProj = (i: TsI): V2 => { const n1 = tsN(i.a1), f = tsMinusF(i), d = f[0] * n1[0] + f[1] * n1[1]; return [d * n1[0], d * n1[1]]; };
const tsSlot = (a: number, label: string): El2[] => {
  const u = tsU(a), w = tsN(a), o = 0.16;
  return [seg([-3.2 * u[0] + o * w[0], -3.2 * u[1] + o * w[1]], [3.2 * u[0] + o * w[0], 3.2 * u[1] + o * w[1]], 'given', 2),
    seg([-3.2 * u[0] - o * w[0], -3.2 * u[1] - o * w[1]], [3.2 * u[0] - o * w[0], 3.2 * u[1] - o * w[1]], 'given', 2), txt([3.6 * u[0], 3.6 * u[1]], label, 13)];
};
const TS_NOTE: V2 = [0, -3.65];
const tsProbe = defineProbe<TsI, V2>({
  id: 'dynamics.constraint-forces/two-slots', concept: 'dynamics.constraint-forces', pattern: 'place-vector', prompt: 'Draw slot 1’s push on the pin.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a1 = r.pick([-20, 0, 20, 30]), a2 = a1 + r.pick([50, 60, 70, 110, 120, 130]), i: TsI = { a1, a2, fa: r.int(0, 23) * 15, F: 2.5 };
      const [p1, p2] = tsSplit(i), m1 = Math.hypot(...p1), m2 = Math.hypot(...p2), q = tsProj(i), f = tsMinusF(i);
      if (m1 < 1.2 || m1 > 3.2 || m2 < 0.8 || m2 > 3.4) continue;
      if (Math.hypot(p1[0] - q[0], p1[1] - q[1]) < 0.7 || Math.hypot(p1[0] - f[0], p1[1] - f[1]) < 0.7) continue;
      if (Math.hypot(p1[0] + 2.6, p1[1] + 2.6) < 1.2) continue;
      if ([a1, a2].some((a) => { const d = (((i.fa - a) % 180) + 180) % 180; return Math.min(d, 180 - d) < 20; })) continue;
      return i;
    }
  },
  scene: (i) => scene2([-5.6, -4.0, 5.6, 4.0], ...tsSlot(i.a1, 'slot 1'), ...tsSlot(i.a2, 'slot 2'),
    circ([0, 0], 0.18, 'given', { fill: true }), arr([0, 0], polar([0, 0], i.F, i.fa * DEG), 'accent', 3.5), txt(polar([0, 0], i.F + 0.75, i.fa * DEG), `F = ${i.F} N`, 15, 'accent'),
    txt([-4.2, 3.6], 'frictionless slots', 13, 'fixed'), txt([-4.2, 3.0], 'pin stays put', 13, 'fixed')),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-2.6, -2.6], snap: 0.1 }),
  truth: (i) => tsSplit(i)[0],
  tolerance: 0.3,
  reveal: (i) => {
    const [p1, p2] = tsSplit(i), f = tsMinusF(i);
    return [truthArrow([0, 0], p1, 'λ₁∇g₁'), truthArrow([0, 0], p2, 'λ₂∇g₂'), arr([0, 0], f, 'truth', 2, '−F', { dash: true }),
      seg(p1, f, 'truth', 1.5, { dash: true }), seg(p2, f, 'truth', 1.5, { dash: true }),
      truthText([3.8, -3.0], 'λ₁∇g₁ + λ₂∇g₂ = −F', 15), truthText([3.8, -3.6], 'g₁ → 2g₁: λ₁ halves', 13)];
  },
  hints: (i) => {
    const n1 = tsN(i.a1), n2 = tsN(i.a2), f = tsMinusF(i), [p1] = tsSplit(i);
    return [
      [ring([0, 0], 0.4)],
      [seg([-3 * n1[0], -3 * n1[1]], [3 * n1[0], 3 * n1[1]], 'hint', 2, { dash: true }), note([3.3 * n1[0], 3.3 * n1[1]], '∇g₁', 15),
        seg([-3 * n2[0], -3 * n2[1]], [3 * n2[0], 3 * n2[1]], 'hint', 2, { dash: true }), note([3.3 * n2[0], 3.3 * n2[1]], '∇g₂', 15)],
      [arr([0, 0], f, 'hint', 2.5, '−F'), note([-4.2, 2.3], 'pushes sum to −F', 14)],
      [seg([f[0] - 3 * n2[0], f[1] - 3 * n2[1]], [f[0] + 3 * n2[0], f[1] + 3 * n2[1]], 'hint', 1.5, { dash: true }), mark(p1)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const u = tsU(i.a1), m = Math.hypot(p[0], p[1]); return m > 0.4 && Math.abs(p[0] * u[0] + p[1] * u[1]) > 0.8 * m; }, hint: () => [note(TS_NOTE, 'slots push across, not along')] },
    { test: (p, i) => { const f = tsMinusF(i); return Math.hypot(p[0] - f[0], p[1] - f[1]) < 0.4; }, hint: () => [note(TS_NOTE, 'slot 2 shares the load')] },
    { test: (p, i) => { const q = tsProj(i); return Math.hypot(p[0] - q[0], p[1] - q[1]) < 0.4; }, hint: () => [note(TS_NOTE, 'split along both normals')] },
    { test: (p, i) => { const t = tsSplit(i)[0]; return Math.hypot(p[0] + t[0], p[1] + t[1]) < 0.4; }, hint: () => [note(TS_NOTE, 'it holds against F')] },
  ],
});
probes.push(wireForce, circSketch, rtProbe, tsProbe);

// ═════════════════════════ dynamics.generalized-coordinates ═════════════════════════
// How many numbers fix every point? 2 per planar mass, minus one per rod / rail / hoop.
type Sys = 'pend' | 'double' | 'triple' | 'hoop' | 'dumbbell' | 'cart' | 'triangle' | 'twofree';
const SYS: Record<Sys, { n: number; k: number; name: string }> = {
  pend: { n: 1, k: 1, name: 'pendulum' }, double: { n: 2, k: 2, name: 'double pendulum' }, triple: { n: 3, k: 3, name: 'triple pendulum' },
  hoop: { n: 1, k: 1, name: 'bead on hoop' }, dumbbell: { n: 2, k: 1, name: 'free dumbbell' }, cart: { n: 2, k: 2, name: 'cart + pendulum' },
  triangle: { n: 3, k: 3, name: 'rigid triangle' }, twofree: { n: 2, k: 0, name: 'two free balls' },
};
/** Draw a planar system; returns elements, the mass positions and each constraint (hint-coloured copy + a tag spot). */
function sysDraw(s: Sys): { els: El2[]; masses: V2[]; cons: { el: El2; at: V2 }[] } {
  const P: V2 = [0, 2.6], els: El2[] = [], masses: V2[] = [], cons: { el: El2; at: V2 }[] = [];
  const rod = (a: V2, b: V2) => { els.push(seg(a, b, 'given', 3)); const m = lerp2(a, b, 0.5), d = normalize([b[1] - a[1], a[0] - b[0]]); cons.push({ el: seg(a, b, 'hint', 5), at: [m[0] + 0.55 * d[0]!, m[1] + 0.55 * d[1]!] }); };
  const chain = (angles: number[], L: number) => { let a = P; els.push(...mount(P, 1.0)); for (const t of angles) { const b = polar(a, L, -PI / 2 + t); rod(a, b); masses.push(b); a = b; } };
  if (s === 'pend') chain([0.5], 3);
  if (s === 'double') chain([0.4, 0.9], 2.2);
  if (s === 'triple') chain([0.3, 0.8, -0.2], 1.6);
  if (s === 'hoop') { els.push(circ([0, 0], 2.3, 'fixed'), ...mount([0, 2.3], 0.8)); masses.push(polar([0, 0], 2.3, -0.6)); cons.push({ el: circ([0, 0], 2.3, 'hint', { width: 4 } as Ex), at: [-2.9, -1.2] }); }
  if (s === 'dumbbell') { const a: V2 = [-1.6, -0.6], b: V2 = [1.4, 1.0]; rod(a, b); masses.push(a, b); }
  if (s === 'cart') {
    els.push(seg([-4, 1.4], [4, 1.4], 'fixed', 2), rect(-1.4, 1.4, 0.6, 2.4, 'given')); cons.push({ el: seg([-4, 1.4], [4, 1.4], 'hint', 5), at: [-3.3, 1.0] });
    const c: V2 = [-0.4, 1.9], b = polar(c, 2.6, -PI / 2 + 0.6); rod(c, b); masses.push(c, b);
  }
  if (s === 'triangle') { const a: V2 = [-1.8, -1], b: V2 = [1.8, -0.6], c: V2 = [0, 1.8]; rod(a, b); rod(b, c); rod(c, a); masses.push(a, b, c); }
  if (s === 'twofree') { masses.push([-1.6, 0.4], [1.5, -0.8]); }
  for (const m of masses) els.push(circ(m, s === 'cart' && m === masses[0] ? 0.12 : 0.3, 'given', { fill: true }));
  return { els, masses, cons };
}
interface DofI { s: Sys }
const dofCount = defineProbe<DofI, number>({
  id: 'dynamics.generalized-coordinates/count-numbers', concept: 'dynamics.generalized-coordinates', pattern: 'count', prompt: 'How many numbers fix every point?', difficulty: 2,
  generate: (r) => ({ s: r.pick(Object.keys(SYS) as Sys[]) }),
  scene: ({ s }) => scene2([-6, -3.8, 6, 3.6], ...sysDraw(s).els, txt([-4.2, 3.1], SYS[s].name, 16), txt([4.4, 3.1], 'all in a plane', 14, 'fixed')),
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ s }) => 2 * SYS[s].n - SYS[s].k,
  reveal: ({ s }) => [truthText([0, -3.3], `2·${SYS[s].n} − ${SYS[s].k} = ${2 * SYS[s].n - SYS[s].k}`, 22)],
  hints: ({ s }) => {
    const { masses, cons } = sysDraw(s);
    return [
      masses.map((m) => ring(m, 0.55)),
      [note([4.4, 2.3], '2 numbers per mass', 14)],
      cons.length ? cons.flatMap((c) => [c.el, note(c.at, '−1', 15)]) : [note([4.4, 1.6], 'no rods: −0', 14)],
      [note([0, -3.3], `2·${SYS[s].n} − ${SYS[s].k} = ?`, 18)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === 2 * SYS[s].n && SYS[s].k > 0, hint: () => [note([0, -3.3], 'each rod removes one number')] },
    { test: (p, { s }) => p === SYS[s].n && SYS[s].n !== 2 * SYS[s].n - SYS[s].k, hint: () => [note([0, -3.3], 'a free mass needs two')] },
  ],
});

// The same count in space: 3 numbers per mass, minus one per rod, surface or wire condition (3n − k).
type Sys3 = 'sph' | 'dumb3' | 'tri3' | 'ring' | 'table3' | 'free3' | 'double3';
const SYS3: Record<Sys3, { n: number; k: number; name: string }> = {
  sph: { n: 1, k: 1, name: 'spherical pendulum' }, dumb3: { n: 2, k: 1, name: 'free dumbbell' }, tri3: { n: 3, k: 3, name: 'rigid triangle' },
  ring: { n: 1, k: 2, name: 'bead on wire' }, table3: { n: 1, k: 1, name: 'ball on table' }, free3: { n: 1, k: 0, name: 'free ball' },
  double3: { n: 2, k: 2, name: 'double pendulum' },
};
const SP_PIV: V3 = [0, 0, 2.6];
/** A 3D system: its elements, masses and constraints (hint copy + tag spot). */
function sys3Draw(s: Sys3): { els: El3[]; masses: V3[]; cons: { els: El3[]; at: V3 }[] } {
  const els: El3[] = [{ k: 'floor', size: 5, step: 0.5 }], masses: V3[] = [], cons: { els: El3[]; at: V3 }[] = [];
  const rod = (a: V3, b: V3) => { els.push({ k: 'segment3', a, b, role: 'given', width: 4 }); cons.push({ els: [{ k: 'segment3', a, b, role: 'hint', width: 7 }], at: [(a[0] + b[0]) / 2 + 0.25, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2 + 0.25] }); };
  const pivot = () => els.push({ k: 'box3', g: homog(rotZ(0), [SP_PIV[0], SP_PIV[1], SP_PIV[2] + 0.08]), half: [0.35, 0.35, 0.06], role: 'fixed' });
  if (s === 'sph') { pivot(); const b: V3 = [1.0, 0.8, 1.0]; rod(SP_PIV, b); masses.push(b); }
  if (s === 'double3') { pivot(); const b: V3 = [0.8, 0.5, 1.4], c: V3 = [1.6, -0.5, 0.6]; rod(SP_PIV, b); rod(b, c); masses.push(b, c); }
  if (s === 'dumb3') { const a: V3 = [-1.0, -0.6, 0.8], b: V3 = [1.0, 0.8, 2.0]; rod(a, b); masses.push(a, b); }
  if (s === 'tri3') { const a: V3 = [-1.2, -0.5, 0.7], b: V3 = [1.2, -0.3, 1.0], c: V3 = [0.1, 1.0, 2.2]; rod(a, b); rod(b, c); rod(c, a); masses.push(a, b, c); }
  if (s === 'table3') {
    const c: V3 = [0.4, 0.2, 1.0 + 0.25];
    els.push({ k: 'plane3', point: [0, 0, 1.0], normal: [0, 0, 1], size: 3.6, role: 'fixed' }); masses.push(c);
    cons.push({ els: [{ k: 'plane3', point: [0, 0, 1.0], normal: [0, 0, 1], size: 3.6, role: 'hint' }], at: [-1.4, -1.4, 1.2] });
  }
  if (s === 'ring') {
    const R = 1.4, z0 = 1.2, ringPts = xsOf(0, 2 * PI, 49).map((a): V3 => [R * Math.cos(a), R * Math.sin(a), z0]);
    els.push({ k: 'sphere3', c: [0, 0, z0], r: R, role: 'fixed', opacity: 0.15 }, { k: 'plane3', point: [0, 0, z0], normal: [0, 0, 1], size: 3.8, role: 'fixed' },
      { k: 'path3', pts: ringPts, role: 'given', width: 3 });
    masses.push([R * Math.cos(-0.6), R * Math.sin(-0.6), z0]);
    cons.push({ els: [{ k: 'sphere3', c: [0, 0, z0], r: R, role: 'hint', opacity: 0.25 }], at: [0, 0, z0 + R + 0.3] },
      { els: [{ k: 'plane3', point: [0, 0, z0], normal: [0, 0, 1], size: 3.8, role: 'hint' }], at: [-1.7, -1.7, z0 + 0.2] });
  }
  if (s === 'free3') { masses.push([0.3, 0.2, 1.4]); els.push({ k: 'segment3', a: [0.3, 0.2, 0], b: [0.3, 0.2, 1.4], role: 'fixed', dash: true }); }
  for (const m of masses) els.push({ k: 'sphere3', c: m, r: 0.2, role: 'given', opacity: 1 });
  return { els, masses, cons };
}
interface Dof3I { s: Sys3 }
const DOF3_VIEW = { distance: 8, target: [0, 0, 1.3] as V3 };
const dof3Count = defineProbe<Dof3I, number>({
  id: 'dynamics.generalized-coordinates/count-in-space', concept: 'dynamics.generalized-coordinates', pattern: 'count', prompt: 'In space: how many numbers fix every point?', difficulty: 2,
  generate: (r) => ({ s: r.pick(Object.keys(SYS3) as Sys3[]) }),
  scene: ({ s }) => scene3([...sys3Draw(s).els, { k: 'text3', at: [-1.8, 1.8, 3.4], text: SYS3[s].name, size: 15 }], DOF3_VIEW),
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ s }) => 3 * SYS3[s].n - SYS3[s].k,
  reveal: ({ s }) => [{ k: 'text3', at: [3.4, -1, 2.6], text: `3·${SYS3[s].n} − ${SYS3[s].k} = ${3 * SYS3[s].n - SYS3[s].k}`, role: 'truth', size: 20 }],
  hints: ({ s }) => {
    const { masses, cons } = sys3Draw(s);
    return [
      masses.map((m) => ring3(m, 0.35)),
      [note3([3.4, -1, 3.4], '3 numbers per mass')],
      cons.length ? cons.flatMap((c) => [...c.els, note3(c.at, '−1')]) : [note3([3.4, -1, 3.0], 'nothing holds it')],
      [note3([3.4, -1, 2.6], `3·${SYS3[s].n} − ${SYS3[s].k} = ?`)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === 2 * SYS3[s].n - SYS3[s].k, hint: () => [note3([3.4, -1, 2.2], 'space: 3 per mass')] },
    { test: (p, { s }) => p === 3 * SYS3[s].n && SYS3[s].k > 0, hint: () => [note3([3.4, -1, 2.2], 'each condition removes one')] },
  ],
});

// Bead on a hoop: the one number q (angle from the bottom) fixes where it is.
interface HoopI { R: number; q: number }
const hoopAt = ({ R, q }: HoopI): V2 => [R * Math.sin(q * DEG), -R * Math.cos(q * DEG)];
const hoopPlace = defineProbe<HoopI, V2>({
  id: 'dynamics.generalized-coordinates/bead-on-hoop', concept: 'dynamics.generalized-coordinates', pattern: 'place-point', prompt: 'Place the bead for this q.', difficulty: 1,
  generate: (r) => ({ R: r.pick([2, 2.5, 3]), q: r.sign() * r.pick([30, 45, 60, 90, 120, 135, 150]) }),
  scene: ({ R, q }) => scene2([-4.6, -4, 4.6, 4], { k: 'grid', step: 1, role: 'fixed' },
    circ([0, 0], R, 'given'), pt([0, 0], 'fixed', 4), seg([0, -R - 0.25], [0, -R + 0.25], 'given', 3), txt([0, -R - 0.55], 'q = 0', 14),
    ...spin([0, 0], R + 0.45, -PI / 2 + 0.15, -PI / 2 + 0.75, 'fixed', undefined, 2), txt(polar([0, 0], R + 0.85, -PI / 2 + 0.9), '+q', 15, 'fixed'),
    txt([3.3, 3.4], `q = ${q}°`, 26, 'accent')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: (i) => hoopAt(i),
  tolerance: 0.28,
  reveal: (i) => [seg([0, 0], hoopAt(i), 'truth', 2), truthPoint(hoopAt(i), `q = ${i.q}°`)],
  hints: (i) => {
    const a = -PI / 2 + i.q * DEG, lo = Math.floor(i.q / 90) * 90;
    return [
      [ring([0, -i.R], 0.45)],
      [...spin([0, 0], i.R, -PI / 2, -PI / 2 + 0.5 * Math.sign(i.q), 'hint', i.q > 0 ? '+q' : '−q')],
      [{ k: 'arc', c: [0, 0], r: i.R, a0: -PI / 2 + lo * DEG, a1: -PI / 2 + (lo + 90) * DEG, role: 'hint' }],
      [seg([0, 0], polar([0, 0], 0.6 * i.R, a), 'hint', 3, { dash: true })],
    ];
  },
  misconceptions: [
    { test: (p, { R, q }) => Math.hypot(p[0] - R * Math.cos(q * DEG), p[1] - R * Math.sin(q * DEG)) < 0.3, hint: () => [note([-3, 3.4], 'q starts at the bottom')] },
    { test: (p, { R, q }) => Math.hypot(p[0] + R * Math.sin(q * DEG), p[1] + R * Math.cos(q * DEG)) < 0.3, hint: () => [note([-3, 3.4], '+q turns counter-clockwise')] },
    { test: (p, { R }) => Math.abs(Math.hypot(p[0], p[1]) - R) > 0.35, hint: () => [note([-3, 3.4], 'the bead stays on-hoop')] },
  ],
});

// Which coordinates fail to pin down a single pose? Angles and lengths appear on both sides, so the symbol family is no cue.
type CoordK = 'armAng' | 'pendAng' | 'hoopAng' | 'cartXT' | 'slider' | 'hoopArc' | 'cartX' | 'armTip' | 'armPolar' | 'pendX' | 'pendCos' | 'hoopH';
const UNIQUE: CoordK[] = ['armAng', 'pendAng', 'hoopAng', 'cartXT', 'slider', 'hoopArc', 'cartX'];
const TWO_POSE: CoordK[] = ['armTip', 'armPolar', 'pendX', 'pendCos', 'hoopH'];
const COORD_TXT: Record<CoordK, string> = {
  armAng: 'θ_1, θ_2', pendAng: 'angle θ', hoopAng: 'angle q', cartXT: 'x, θ', slider: 'slider x', hoopArc: 'arc s', cartX: 'cart x',
  armTip: 'tip x, y', armPolar: 'tip r, α', pendX: 'bob x', pendCos: 'cos θ', hoopH: 'height h',
};
const CARD_PEND = 0.7;
function coordCard(k: CoordK): Scene2 {
  const els: El2[] = [];
  if (k === 'armAng' || k === 'armTip' || k === 'armPolar') {
    const p = arm2([-1.6, -1.4], 1.7, 1.5, 0.5, 1.2);
    els.push(armEl(p, 'given', 8));
    if (k === 'armAng') els.push(...spin(p[0]!, 0.6, 0, 0.5, 'accent', undefined, 2), ...spin(p[1]!, 0.5, 0.5, 1.7, 'accent', undefined, 2));
    else if (k === 'armTip') els.push(seg(p[2]!, [p[2]![0], -1.4], 'accent', 1.5, { dash: true }), seg(p[2]!, [-1.6, p[2]![1]], 'accent', 1.5, { dash: true }));
    else { const a = Math.atan2(p[2]![1] + 1.4, p[2]![0] + 1.6); els.push(seg(p[0]!, p[2]!, 'accent', 1.5, { dash: true }), ...spin(p[0]!, 0.9, 0, a, 'accent', undefined, 2)); }
  }
  if (k === 'pendAng' || k === 'pendX' || k === 'pendCos') {
    const P: V2 = [0, 1.2], b = polar(P, 2.1, -PI / 2 + CARD_PEND);
    els.push(...mount(P), seg(P, b, 'given', 3), circ(b, 0.22, 'given', { fill: true }), seg(P, [0, -1.0], 'fixed', 1, { dash: true }));
    if (k === 'pendAng') els.push(...spin(P, 0.9, -PI / 2, -PI / 2 + CARD_PEND, 'accent', undefined, 2));
    else if (k === 'pendX') els.push(arr([0, b[1] - 0.45], [b[0], b[1] - 0.45], 'accent', 2));
    else els.push(arr([-0.35, P[1]], [-0.35, b[1]], 'accent', 2), seg([-0.5, b[1]], [b[0], b[1]], 'accent', 1.2, { dash: true }));
  }
  if (k === 'hoopAng' || k === 'hoopH' || k === 'hoopArc') {
    const b = polar([0, 0], 1.4, -PI / 2 + 1.0);
    els.push(circ([0, 0], 1.4, 'fixed'), circ(b, 0.2, 'given', { fill: true }), seg([-1.8, -1.4], [1.8, -1.4], 'fixed', 1));
    if (k === 'hoopAng') els.push(seg([0, 0], b, 'given', 1.2), ...spin([0, 0], 0.6, -PI / 2, -PI / 2 + 1.0, 'accent', undefined, 2));
    else if (k === 'hoopH') els.push(arr([b[0] + 0.45, -1.4], [b[0] + 0.45, b[1]], 'accent', 2));
    else els.push(...spin([0, 0], 1.4, -PI / 2, -PI / 2 + 0.95, 'accent', undefined, 3.5), seg([0, -1.6], [0, -1.2], 'given', 2));
  }
  if (k === 'cartXT' || k === 'cartX') {
    els.push(seg([-1.9, 0.3], [1.9, 0.3], 'fixed', 2), rect(-0.9, 0.3, 0.3, 0.9, 'given'), seg([-1.9, 0.3], [-1.9, 1.2], 'fixed', 2));
    if (k === 'cartXT') {
      const c: V2 = [-0.3, 0.6], b = polar(c, 1.6, -PI / 2 + 0.5);
      els.push(seg(c, b, 'given', 2.5), circ(b, 0.2, 'given', { fill: true }), ...spin(c, 0.6, -PI / 2, -PI / 2 + 0.5, 'accent', undefined, 2));
    }
    els.push(arr([-1.9, 1.15], [-0.3, 1.15], 'accent', 2));
  }
  if (k === 'slider') {
    els.push(seg([-1.9, -1.2], [1.6, 1.0], 'fixed', 2), seg([-1.9, -1.4], [-1.9, -0.6], 'fixed', 2));
    const c = lerp2([-1.9, -1.2], [1.6, 1.0], 0.6), d = normalize([3.5, 2.2]);
    els.push({ k: 'body', pose: { t: Math.atan2(2.2, 3.5), x: c[0], y: c[1] }, shape: [[-0.35, 0], [0.35, 0], [0.35, 0.4], [-0.35, 0.4]], role: 'given' },
      arr([-1.9 - 0.3 * d[1]!, -1.2 + 0.3 * d[0]! + 0.25], [c[0] - 0.4 * d[0]!, c[1] - 0.4 * d[1]! + 0.25], 'accent', 2));
  }
  return scene2([-2.1, -1.9, 2.1, 1.9], ...els, txt([1.3, 1.55], COORD_TXT[k], 15, 'accent'));
}
interface CoordI { kinds: CoordK[]; answer: number }
const CO_REV: V2 = [-3.9, -1.0];
/** The answer's system drawn twice (one dashed): two poses with the same numbers. */
function coordTwo(k: CoordK): El2[] {
  const O = CO_REV, dash = { dash: true };
  if (k === 'armTip' || k === 'armPolar') {
    const b: V2 = [O[0] - 1.4, O[1] - 1.2], l1 = 1.7, l2 = 1.4, q1 = 0.15, q2 = 1.3, [, e1, t] = arm2(b, l1, l2, q1, q2);
    const a = Math.atan2(t![1] - b[1], t![0] - b[0]), q1b = a + (a - q1), e2 = polar(b, l1, q1b);
    return [seg([b[0] - 0.35, b[1] - 0.1], [b[0] + 0.35, b[1] - 0.1], 'fixed', 3), pt(b, 'given', 5), seg(b, e1!, 'truth', 4), seg(e1!, t!, 'truth', 4), seg(b, e2, 'truth', 3, dash), seg(e2, t!, 'truth', 3, dash), truthPoint(t!), truthText([O[0], O[1] + 2.1], 'same tip', 15)];
  }
  if (k === 'hoopH') {
    const c: V2 = [O[0], O[1] + 0.2], R = 1.3, y = c[1] - 0.5;
    const s = Math.sqrt(R * R - 0.25);
    return [circ(c, R, 'fixed'), seg([c[0] - R - 0.3, y], [c[0] + R + 0.3, y], 'truth', 1.5, dash), truthPoint([c[0] - s, y]), truthPoint([c[0] + s, y]), truthText([c[0], c[1] + R + 0.5], 'same h', 15)];
  }
  const P: V2 = [O[0], O[1] + 1.4], L = 1.8, a = 0.8;
  const b1 = polar(P, L, -PI / 2 + a), b2 = k === 'pendX' ? polar(P, L, PI / 2 - a) : polar(P, L, -PI / 2 - a);
  return [...mount(P, 0.7), seg(P, b1, 'truth', 3), circ(b1, 0.2, 'truth', { fill: true }), seg(P, b2, 'truth', 3, dash), circ(b2, 0.2, 'truth', { fill: true }),
    k === 'pendX' ? seg([b1[0], b1[1] - 0.4], [b1[0], b2[1] + 0.4], 'truth', 1.5, dash) : seg([b2[0] - 0.4, b1[1]], [b1[0] + 0.4, b1[1]], 'truth', 1.5, dash),
    truthText([O[0], O[1] - 1.4], k === 'pendX' ? 'same x' : 'same cos θ', 15)];
}
const CO_HINT: V2 = [-4.4, 1.7];
const coordChoice = defineProbe<CoordI, number>({
  id: 'dynamics.generalized-coordinates/not-unique', concept: 'dynamics.generalized-coordinates', pattern: 'pick-picture', prompt: 'Whose numbers allow two different poses?', difficulty: 3,
  generate: (r) => {
    const { options, answer } = shuffled<CoordK>(r, r.pick(TWO_POSE), r.shuffle([...UNIQUE]).slice(0, 3));
    return { kinds: options, answer };
  },
  scene: () => {
    const p = arm2([1.0, -2.2], 2.0, 1.7, 0.6, 1.0);
    return scene2([-6.6, -3.2, 6.6, 3.4], armEl(p, 'given', 12), ...spin(p[0]!, 0.8, 0, 0.6, 'accent'), ...spin(p[1]!, 0.7, 0.6, 1.6, 'accent'),
      txt([3.9, 2.8], 'θ_1, θ_2 → one pose ✓', 17), txt([3.9, 2.1], 'good coordinates', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map(coordCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [...coordTwo(i.kinds[i.answer]!), truthText([0.8, -2.9], `${LET[i.answer]}: two poses fit`, 17)],
  hints: () => [
    [box([3.9, 2.8], 5.0, 0.8)],
    [note([3.9, 1.4], 'same numbers, 2 poses?', 15)],
    [circ(CO_HINT, 0.9, 'hint'), seg([CO_HINT[0] + 0.5, CO_HINT[1] - 1.2], [CO_HINT[0] + 0.5, CO_HINT[1] + 1.2], 'hint', 2), note([CO_HINT[0], CO_HINT[1] + 1.45], 'only its x', 13)],
    [mark([CO_HINT[0] + 0.5, CO_HINT[1] + Math.sqrt(0.81 - 0.25)]), mark([CO_HINT[0] + 0.5, CO_HINT[1] - Math.sqrt(0.81 - 0.25)]), note([CO_HINT[0] - 1.6, CO_HINT[1]], 'two spots', 13)],
  ],
  misconceptions: optMis<CoordI>(4, (i, k) => i.kinds[k]!, {
    armAng: () => [note([0.8, -2.9], 'angles fix every point')],
    pendAng: () => [note([0.8, -2.9], 'one angle, one place')],
    hoopAng: () => [note([0.8, -2.9], 'one angle, one place')],
    cartXT: () => [note([0.8, -2.9], 'x and θ fix both')],
    slider: () => [note([0.8, -2.9], 'x fixes the block')],
    hoopArc: () => [note([0.8, -2.9], 'one arc, one spot')],
    cartX: () => [note([0.8, -2.9], 'one cart, one x')],
  }),
});
probes.push(dofCount, dof3Count, hoopPlace, coordChoice);

// ═════════════════════════ dynamics.generalized-forces ═════════════════════════
// The generalized force on θ is the torque about the pivot: l·F·sin(angle between rod and force).
interface PushI { l: number; th: number; F: number; rel: number }
const PUSH_P: V2 = [0, 2.8], PUSH_L = 3;
const pushBob = ({ th }: PushI) => polar(PUSH_P, PUSH_L, -PI / 2 + th * DEG);
const pushDir = ({ th, rel }: PushI) => -PI / 2 + th * DEG + rel * DEG;
const pushTau = ({ l, F, rel }: PushI) => l * F * Math.sin(rel * DEG);
const pushValue = defineProbe<PushI, number>({
  id: 'dynamics.generalized-forces/pendulum-push', concept: 'dynamics.generalized-forces', pattern: 'set-value', prompt: 'Set the generalized force Υ on θ.', difficulty: 2,
  generate: (r) => ({ l: r.pick([1, 1.5, 2]), th: r.sign() * r.pick([10, 20, 30]), F: r.int(1, 4), rel: r.sign() * r.pick([30, 90, 150]) }),
  scene: (i) => {
    const B = pushBob(i), a = pushDir(i), rodA = -PI / 2 + i.th * DEG;
    return scene2([-5, -3.4, 5, 4.1], ...mount(PUSH_P, 1.0), seg(PUSH_P, [0, PUSH_P[1] - 3.6], 'fixed', 1, { dash: true }),
      seg(PUSH_P, B, 'given', 3), circ(B, 0.25, 'given', { fill: true }),
      seg(B, polar(B, 1.2, rodA), 'fixed', 1.2, { dash: true }),
      arr(B, polar(B, 0.55 * i.F, a), 'accent', 3, `F = ${i.F} N`),
      { k: 'arc', c: B, r: 0.7, a0: Math.min(rodA, a), a1: Math.max(rodA, a), role: 'accent' }, txt(polar(B, 1.05, (rodA + a) / 2), `${Math.abs(i.rel)}°`, 14, 'accent'),
      txt([-PUSH_L * 0.5 * Math.sign(i.th) * 0 - 2.4, 1.2], `l = ${n(i.l)} m`, 16),
      ...spin(PUSH_P, 0.8, -PI / 2 - 0.5, -PI / 2 + 0.5, 'fixed', undefined, 1.8), txt([PUSH_P[0] + 1.2, PUSH_P[1] - 0.4], '+θ', 15, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.25, start: 0, display: 'slider' }),
  truth: pushTau,
  live: (_i, p) => (Math.abs(p) < 0.1 ? [] : [...spin(PUSH_P, 1.9, -PI / 2 - Math.sign(p) * 0.2, -PI / 2 + Math.sign(p) * (0.2 + 0.28 * Math.abs(p)), 'pred', `Υ = ${n(p)}`, 3)]),
  reveal: (i) => {
    const B = pushBob(i), rodA = -PI / 2 + i.th * DEG, Fp = i.F * Math.sin(i.rel * DEG);
    return [arr(B, polar(B, 0.55 * Fp, rodA + PI / 2), 'truth', 3), truthText([2.8, -2.6], `Υ = ${n(i.l)}·${i.F}·sin ${i.rel}° = ${n(pushTau(i))}`, 17)];
  },
  hints: (i) => {
    const B = pushBob(i), rodA = -PI / 2 + i.th * DEG, Fp = i.F * Math.sin(i.rel * DEG);
    return [
      [ring(PUSH_P, 0.5), ring(B, 0.5)],
      [note([3.2, 3.4], 'Υ = torque, + is ↺', 15)],
      [seg(polar(B, -1.2, rodA), polar(B, 1.6, rodA), 'hint', 2.5, { dash: true }), note([3.2, 2.6], 'only ⊥ part turns', 14)],
      [arr(B, polar(B, 0.55 * Fp, rodA + PI / 2), 'hint', 3, 'F sin α')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(Math.abs(p), i.l * i.F, 0.13) && Math.abs(Math.sin(i.rel * DEG)) < 0.9, hint: () => [note([2.8, -2.6], 'only the ⊥ part counts')] },
    { test: (p, i) => near(p, -pushTau(i), 0.13), hint: () => [note([2.8, -2.6], '+Υ turns counter-clockwise')] },
    { test: (p, i) => near(p, i.F * Math.sin(i.rel * DEG), 0.13) && i.l !== 1, hint: () => [note([2.8, -2.6], 'times the lever l')] },
  ],
});

// Turn the tip force so it does no work on the chosen joint: aim it through that joint.
interface ZeroI { q1: number; q2: number; j: 1 | 2 }
const Z_L1 = 2.4, Z_L2 = 2;
const zPts = ({ q1, q2 }: ZeroI) => arm2([0, 0], Z_L1, Z_L2, q1 * DEG, q2 * DEG);
const zDir = (i: ZeroI, j = i.j) => { const p = zPts(i), a = p[j - 1]!, t = p[2]!; return Math.atan2(t[1] - a[1], t[0] - a[0]); };
const zLabel = (i: ZeroI): V2 => {
  const p = zPts(i), J = p[i.j - 1]!, c: V2 = [(p[0]![0] + p[1]![0] + p[2]![0]) / 3, (p[0]![1] + p[1]![1] + p[2]![1]) / 3];
  const d = normalize([J[0] - c[0], J[1] - c[1]]); return [J[0] + 1.1 * d[0]!, J[1] + 1.1 * d[1]! - (i.j === 1 ? 0.2 : 0)];
};
const zeroForce = defineProbe<ZeroI, number>({
  id: 'dynamics.generalized-forces/zero-on-joint', concept: 'dynamics.generalized-forces', pattern: 'set-angle', prompt: 'Aim the tip force: zero Υ here.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: ZeroI = { q1: r.int(2, 7) * 10, q2: r.sign() * r.int(4, 11) * 10, j: r.pick([1, 2] as const) };
      const t = zPts(i)[2]!;
      if (t[0] < -3 || t[0] > 4.3 || t[1] < -0.3 || t[1] > 3.6) continue;
      if (lineErr(PI / 2, zDir(i)) < 15 * DEG || lineErr(zDir(i, 1), zDir(i, 2)) < 20 * DEG) continue;
      return i;
    }
  },
  scene: (i) => {
    const p = zPts(i);
    return scene2([-4.8, -1.6, 6.2, 5.6], seg([-1, 0], [1, 0], 'fixed', 2), armEl(p, 'given', 12),
      circ(p[i.j - 1]!, 0.45, 'accent'), txt(zLabel(i), `Υ_${i.j} = 0`, 17, 'accent'),
      txt([-3.4, 5.0], 'force at tip', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'angle', center: zPts(i)[2]!, start: PI / 2, radius: 1.6 }),
  live: (i, p) => [seg(polar(zPts(i)[2]!, 7, p + PI), polar(zPts(i)[2]!, 1.6, p), 'pred', 1.5, { dash: true })],
  truth: (i) => zDir(i),
  judge: (p, i) => { const e = lineErr(p, zDir(i)); return { ok: e <= 8 * DEG, err: e }; },
  reveal: (i) => { const p = zPts(i), a = zDir(i); return [seg(p[i.j - 1]!, polar(p[2]!, 1.6, a), 'truth', 2.5, { dash: true }), truthArrow(p[2]!, polar(p[2]!, 1.5, a), 'F')]; },
  hints: (i) => {
    const p = zPts(i), J = p[i.j - 1]!;
    return [
      [ring(J, 0.6)],
      [note([-3.0, 4.3], `Υ_${i.j} = torque about it`, 14)],
      [note([-3.0, 3.6], 'lever arm = 0', 14)],
      [(() => { const u = normalize([p[2]![0] - J[0], p[2]![1] - J[1]]), d = 2; return seg([J[0] - d * u[0]!, J[1] - d * u[1]!], [p[2]![0] + d * u[0]!, p[2]![1] + d * u[1]!], 'hint', 3, { dash: true }); })(), note([-3.0, 2.9], 'line through it', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, zDir(i, i.j === 1 ? 2 : 1)) < 8 * DEG, hint: (i) => [note([1.5, -1.1], `that zeroes joint ${i.j === 1 ? 2 : 1}`)] },
    { test: (p, i) => lineErr(p, zDir(i) + PI / 2) < 10 * DEG, hint: () => [note([1.5, -1.1], '⊥ gives the most torque')] },
  ],
});
probes.push(pushValue, zeroForce);

// ═════════════════════════ dynamics.lagrangian ═════════════════════════
// L = T − V for a pendulum at a given angle and rate (V = 0 at the bottom).
interface LagI { m: 1 | 2; th: number; w: number; side: 1 | -1 }
const LAG_P: V2 = [0, 2.8], LAG_R = 3;
const lagT = ({ m, w }: LagI) => 0.5 * m * w * w;
const lagV = ({ m, th }: LagI) => m * G * (1 - Math.cos(th * DEG));
const lagValue = defineProbe<LagI, number>({
  id: 'dynamics.lagrangian/pendulum-dial', concept: 'dynamics.lagrangian', pattern: 'set-value', prompt: 'Set L = T − V right now.', difficulty: 2,
  generate: (r) => { for (;;) { const i: LagI = { m: r.pick([1, 2] as const), th: r.pick([0, 60, 90, 120]), w: r.int(0, 3), side: r.sign() }; if (i.th || i.w) return i; } },
  scene: (i) => {
    const a = -PI / 2 + i.side * i.th * DEG, B = polar(LAG_P, LAG_R, a);
    return scene2([-5.4, -3.6, 5.4, 4.8], ...mount(LAG_P, 1.0), seg(LAG_P, B, 'given', 3), circ(B, 0.3, 'given', { fill: true }),
      { k: 'arc', c: LAG_P, r: LAG_R, a0: -PI / 2 - 2.2, a1: -PI / 2 + 2.2, role: 'fixed', dash: true },
      seg([-2, LAG_P[1] - LAG_R], [2, LAG_P[1] - LAG_R], 'fixed', 1.5), txt([2.9, LAG_P[1] - LAG_R], 'V = 0', 14, 'fixed'),
      ...(i.th ? [{ k: 'arc', c: LAG_P, r: 0.8, a0: Math.min(-PI / 2, a), a1: Math.max(-PI / 2, a), role: 'given' } as El2, txt(polar(LAG_P, 1.25, -PI / 2 + i.side * i.th * DEG / 2), `${i.th}°`, 14)] : []),
      ...(i.w ? [arr(B, polar(B, 0.5 * i.w, a + PI / 2 * i.side), 'accent', 3)] : []),
      txt([-3.8, 3.4], `m = ${i.m} kg`, 16), txt([-3.8, 2.7], 'l = 1 m', 16), txt([-3.8, 2.0], 'g = 10', 14, 'fixed'),
      txt([3.8, 3.4], `θ̇ = ${i.w} rad/s`, 16, 'accent'));
  },
  widget: () => ({ k: 'value', min: -30, max: 10, step: 0.5, start: 10, display: 'slider' }),
  live: (_i, p) => [seg([4.2, -0.5], [5.4, -0.5], 'fixed', 1.5), rect(4.5, Math.min(-0.5, -0.5 + 0.1 * p), 5.1, Math.max(-0.5, -0.5 + 0.1 * p), 'pred', true, 2), txt([4.8, -0.5 + 0.1 * p + (p >= 0 ? 0.35 : -0.35)], `L = ${n(p)}`, 14, 'pred')],
  truth: (i) => lagT(i) - lagV(i),
  reveal: (i) => [truthText([0, -3.1], `L = ${n(lagT(i))} − ${n(lagV(i))} = ${n(lagT(i) - lagV(i))}`, 20)],
  hints: (i) => {
    const B = polar(LAG_P, LAG_R, -PI / 2 + i.side * i.th * DEG), h = 1 - Math.cos(i.th * DEG);
    return [
      [ring(B, 0.55)],
      [note([3.8, 2.6], 'L = T − V', 18)],
      [note([3.8, 1.8], 'T = ½ m l² θ̇²', 14), note([3.8, 1.2], 'V = m g h', 14)],
      i.th ? [seg([B[0] + 0.6 * i.side, LAG_P[1] - LAG_R], [B[0] + 0.6 * i.side, B[1]], 'hint', 3), note([B[0] + 1.6 * i.side, (B[1] + LAG_P[1] - LAG_R) / 2], `h = ${n(h)} m`, 14)]
        : [note([2.9, -1.0], 'h = 0', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, lagT(i) + lagV(i), 0.3) && lagV(i) > 0, hint: () => [note([0, -3.1], 'minus V, not plus')] },
    { test: (p, i) => near(p, lagV(i) - lagT(i), 0.3) && lagT(i) - lagV(i) !== 0, hint: () => [note([0, -3.1], 'T first: L = T − V')] },
    { test: (p, i) => near(p, 2 * lagT(i) - lagV(i), 0.3) && lagT(i) > 0, hint: () => [note([0, -3.1], 'T has a ½')] },
  ],
});

// L(t) for a swinging pendulum: −E at the ends, +E at the bottom — twice per period.
interface LswI { A: number }
function pendRun(A: number) {
  const f = (_t: number, [th, w]: number[]) => [w!, -G * Math.sin(th!)];
  const s0 = simulate(f, [A * DEG, 0], 2.5, 0.002);
  const k = s0.findIndex((p, j) => j > 5 && p.x[1]! >= 0);
  const Tp = 2 * s0[k]!.t, h = Tp / 240;
  const s = simulate(f, [A * DEG, 0], Tp, h), E = G * (1 - Math.cos(A * DEG));
  return { Tp, Lnorm: xsOf(0, 240, 25).map((j) => { const x = s[Math.round(j)]!.x; return (0.5 * x[1]! ** 2 - G * (1 - Math.cos(x[0]!))) / E; }) };
}
const lswTruth = ({ A }: LswI) => pendRun(A).Lnorm.map((v) => 3 * v);
const LSW_P: V2 = [-4.4, 3.8];
const lswSketch = defineProbe<LswI, number[]>({
  id: 'dynamics.lagrangian/sketch-swing', concept: 'dynamics.lagrangian', pattern: 'sketch-curve', prompt: 'Sketch L over one period.', difficulty: 3,
  generate: (r) => ({ A: r.pick([25, 30, 40, 45]) }),
  scene: ({ A }) => {
    const B = polar(LSW_P, 3, -PI / 2 + A * DEG);
    return scene2([-8, -4.2, 13.8, 4.8], ...mount(LSW_P, 0.9), seg(LSW_P, B, 'given', 3), circ(B, 0.28, 'given', { fill: true }),
      { k: 'arc', c: LSW_P, r: 3, a0: -PI / 2 - A * DEG, a1: -PI / 2 + A * DEG, role: 'fixed', dash: true },
      txt([B[0] + 0.4, B[1] - 0.7], 'released', 14), txt([-4.4, -1.1], `${A}°, no friction`, 14, 'fixed'),
      ...axes(12, 0, -3.6, 3.6, 't', 'L', [{ at: 3, label: 'T/4' }, { at: 6, label: 'T/2' }, { at: 9, label: '3T/4' }, { at: 12, label: 'T' }], [{ at: 3, label: 'E' }, { at: -3, label: '−E' }]),
      seg([0, 3], [12, 3], 'fixed', 1, { dash: true, opacity: 0.5 }), seg([0, -3], [12, -3], 'fixed', 1, { dash: true, opacity: 0.5 }),
      txt([7, 4.3], 'E = total energy', 14, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -3.4, yMax: 3.4 }),
  truth: lswTruth,
  judge: sketchJudge(lswTruth, 0.6),
  reveal: (i) => [poly(lswTruth(i).map((y, k): V2 => [k / 2, y]), 'truth', 3.5), truthText([6, 1.0], 'twice per swing', 15)],
  hints: ({ A }) => [
    [ring(polar(LSW_P, 3, -PI / 2 + A * DEG), 0.5), note([-4.4, -1.8], 'at rest: T = 0', 14)],
    [note([2.2, -3.9], 'start: L = −V', 15)],
    [mark([0, -3]), mark([6, -3], 'other end')],
    [mark([3, 3], 'bottom: L = +T')],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.7, hint: () => [note([6, -3.9], 'constant is T + V')] },
    { test: (p) => rms(p, xsOf(0, 12, 25).map((X) => -3 * Math.cos((2 * PI * X) / 12))) < 0.9, hint: () => [note([6, -3.9], 'two bottoms per period')] },
  ],
});
probes.push(lagValue, lswSketch);

// ═════════════════════════ dynamics.lagrange-equations ═════════════════════════
/** Zig-zag spring from a to b (horizontal). */
function springPts(a: V2, b: V2, coils = 7, amp = 0.25): V2[] {
  const L = b[0] - a[0], pts: V2[] = [a, [a[0] + 0.12 * L, a[1]]];
  for (let k = 0; k < 2 * coils; k++) pts.push([a[0] + L * (0.12 + (0.76 * (k + 0.5)) / (2 * coils)), a[1] + (k % 2 ? -amp : amp)]);
  pts.push([a[0] + 0.88 * L, a[1]], b);
  return pts;
}
type Eom = 'ok' | 'sign' | 'half' | 'first';
interface EomI { m: number; k: number; kinds: Eom[]; answer: number }
const coef = (c: number) => (c === 1 ? '' : c === 0.5 ? '½' : n(c));
const eomTxt = (e: Eom, m: number, k: number) => ({
  ok: `${coef(m)}ẍ = −${coef(k)}x`, sign: `${coef(m)}ẍ = ${coef(k)}x`, half: `${coef(m)}ẍ = −${coef(k / 2)}x`, first: `${coef(m)}ẋ = −${coef(k)}x`,
}[e]);
const eomChoice = defineProbe<EomI, number>({
  id: 'dynamics.lagrange-equations/cart-spring', concept: 'dynamics.lagrange-equations', pattern: 'pick-picture', prompt: 'Which equation of motion comes from L?', difficulty: 2,
  generate: (r) => {
    const m = r.int(1, 4), k = r.pick([2, 4, 6, 8, 10, 12]);
    const { options, answer } = shuffled<Eom>(r, 'ok', ['sign', 'half', 'first']);
    return { m, k, kinds: options, answer };
  },
  scene: (i) => scene2([-6.5, -3, 6.5, 3.4],
    seg([-5.5, -1.2], [5.5, -1.2], 'fixed', 2), seg([-5.5, -1.2], [-5.5, 1.0], 'fixed', 3),
    poly(springPts([-5.5, -0.3], [-0.6, -0.3]), 'given', 2), rect(-0.6, -1.2, 1.6, 0.6, 'given'), txt([0.5, -0.3], `${i.m} kg`, 15),
    seg([-1.6, -1.5], [-1.6, -1.9], 'fixed', 1.5), arr([-1.6, -1.7], [-0.6, -1.7], 'accent', 2, 'x'), txt([-1.6, -2.3], 'x = 0', 13, 'fixed'),
    txt([0, 2.4], `L = ${coef(i.m / 2)}ẋ² − ${coef(i.k / 2)}x²`, 30)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((e) => scene2([-2, -1, 2, 1], txt([0, 0], eomTxt(e, i.m, i.k), 26))) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([3.8, 0.9], eomTxt('ok', i.m, i.k), 24)],
  hints: (i) => [
    [box([0, 2.4], 6.4, 1.1)],
    [note([3.9, 1.5], 'd/dt(∂L/∂ẋ) = ∂L/∂x', 16)],
    [note([3.9, 0.8], `∂L/∂ẋ = ${coef(i.m)}ẋ`, 16)],
    [note([3.9, 0.1], `∂L/∂x = −${i.k}x`, 16)],
  ],
  misconceptions: optMis<EomI>(4, (i, k) => i.kinds[k]!, {
    sign: () => [note([0, -2.6], 'the spring pulls back: minus')],
    half: () => [note([0, -2.6], 'd(x²)/dx = 2x')],
    first: () => [note([0, -2.6], 'd/dt of ẋ is ẍ')],
  }),
});

// A pendulum's L has θ inside a cosine: ∂L/∂θ = −mgl sin θ, so ml²θ̈ = −mgl sin θ (numbers from the seed, g = 10).
type PEom = 'ok' | 'sign' | 'cos' | 'half';
interface PEomI { m: 1 | 2 | 3; l: 1 | 2; kinds: PEom[]; answer: number }
const peA = ({ m, l }: PEomI) => m * l * l, peB = ({ m, l }: PEomI) => m * G * l;   // L = ½A θ̇² + B cos θ
const peTxt = (e: PEom, i: PEomI) => ({
  ok: `${coef(peA(i))}θ̈ = −${peB(i)} sin θ`, sign: `${coef(peA(i))}θ̈ = ${peB(i)} sin θ`, cos: `${coef(peA(i))}θ̈ = −${peB(i)} cos θ`, half: `${coef(peA(i) / 2)}θ̈ = −${peB(i)} sin θ`,
}[e]);
const PE_P: V2 = [-3.6, 2.6];
const pendEom = defineProbe<PEomI, number>({
  id: 'dynamics.lagrange-equations/pendulum-eom', concept: 'dynamics.lagrange-equations', pattern: 'pick-picture', prompt: 'Which equation of motion comes from L?', difficulty: 3,
  generate: (r) => {
    const m = r.pick([1, 2, 3] as const), l = r.pick([1, 2] as const);
    const { options, answer } = shuffled<PEom>(r, 'ok', ['sign', 'cos', 'half']);
    return { m, l, kinds: options, answer };
  },
  scene: (i) => {
    const B = polar(PE_P, 2.6, -PI / 2 + 0.55);
    return scene2([-6.5, -3, 6.5, 3.4], ...mount(PE_P, 0.9), seg(PE_P, [PE_P[0], PE_P[1] - 3.0], 'fixed', 1, { dash: true }),
      seg(PE_P, B, 'given', 3), circ(B, 0.25, 'given', { fill: true }), ...spin(PE_P, 0.9, -PI / 2, -PI / 2 + 0.55, 'accent', 'θ'),
      txt([-5.3, -1.2], `m = ${i.m} kg`, 14), txt([-5.3, -1.8], `l = ${i.l} m`, 14), txt([-5.3, -2.4], 'g = 10', 13, 'fixed'),
      txt([2.2, 2.4], `L = ${coef(peA(i) / 2)}θ̇² + ${peB(i)} cos θ`, 26));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((e) => scene2([-2, -1, 2, 1], txt([0, 0], peTxt(e, i), 22))) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([2.2, -0.2], peTxt('ok', i), 24), truthText([2.2, -1.0], 'pulled back toward 0', 14)],
  hints: (i) => [
    [box([2.2, 2.4], 7.0, 1.1)],
    [note([2.2, 1.5], 'd/dt(∂L/∂θ̇) = ∂L/∂θ', 16)],
    [note([2.2, 0.8], `∂L/∂θ̇ = ${coef(peA(i))}θ̇`, 16)],
    [note([2.2, 0.1], `∂L/∂θ = ${peB(i)}·(cos θ)′`, 16)],
  ],
  misconceptions: optMis<PEomI>(4, (i, k) => i.kinds[k]!, {
    sign: () => [note([2.2, -2.5], '(cos θ)′ = −sin θ')],
    cos: () => [note([2.2, -2.5], 'differentiate the cos θ')],
    half: () => [note([2.2, -2.5], '(θ̇²)′ = 2θ̇')],
  }),
});

// Bead on a spinning hoop: from L, the bead swings about the balance angle cos θ* = g/(RΩ²) (or 0 if slow).
interface HoopSpinI { Om: 3 | 6 | 7; th0: number }
const HS_GR = 25; // g/R with R = 0.4 m
const HS_RUNS = new Map<string, number[]>(), HS_PER = new Map<string, number>();   // only 6 instances: simulate each once
const hsRun = ({ Om, th0 }: HoopSpinI) => {
  const key = `${Om}/${th0}`, hit = HS_RUNS.get(key); if (hit) return [...hit];
  const s = simulate((_t, [th, w]) => [w!, Math.sin(th!) * (Om * Om * Math.cos(th!) - HS_GR)], [th0 * DEG, 0], 2, 1 / 150);
  const out = xsOf(0, 300, 31).map((j) => s[Math.round(j)]!.x[0]! / DEG / 30); HS_RUNS.set(key, out); return [...out];
};
const hsStar = ({ Om }: HoopSpinI) => (Om * Om > HS_GR ? Math.acos(HS_GR / (Om * Om)) / DEG : 0);
/** One full swing: the time of the bead's first return to its release angle (the second turn-around). */
const hsPeriod = ({ Om, th0 }: HoopSpinI) => {
  const key = `${Om}/${th0}`, hit = HS_PER.get(key); if (hit) return hit;
  const s = simulate((_t, [th, w]) => [w!, Math.sin(th!) * (Om * Om * Math.cos(th!) - HS_GR)], [th0 * DEG, 0], 4, 1 / 600);
  let flips = 0, P = 4;
  for (let j = 10; j < s.length; j++) if (Math.sign(s[j]!.x[1]!) !== Math.sign(s[j - 1]!.x[1]!) && ++flips === 2) { P = s[j]!.t; break; }
  HS_PER.set(key, P); return P;
};
/** Turn-arounds of a sampled curve (extrema that move away by more than h). */
const turns = (ys: readonly number[], h = 0.15) => {
  let c = 0, dir = 0, ext = ys[0]!;
  for (const y of ys) {
    if (dir === 0) { if (Math.abs(y - ext) > h) { dir = Math.sign(y - ext); ext = y; } }
    else if ((y - ext) * dir > 0) ext = y;
    else if ((ext - y) * dir > h) { c++; dir = -dir; ext = y; }
  }
  return c;
};
/** Judge by shape features: starts at θ₀, right top and bottom, about the right number of turn-arounds; the exact period is free. */
const hsJudge = (p: number[], i: HoopSpinI) => {
  const T = hsRun(i), e = rms(p, T);
  const ok = Math.abs(p[0]! - i.th0 / 30) <= 0.2 && Math.abs(Math.max(...p) - Math.max(...T)) <= 0.4 && Math.abs(Math.min(...p) - Math.min(...T)) <= 0.4
    && Math.abs(turns(p) - turns(T)) <= 1 && turns(p) >= 1 && e <= 0.9;
  return { ok, err: e };
};
const HS_C: V2 = [-4.6, 1.8];
const hsSketch = defineProbe<HoopSpinI, number[]>({
  id: 'dynamics.lagrange-equations/spinning-hoop', concept: 'dynamics.lagrange-equations', pattern: 'sketch-curve', prompt: 'Sketch the bead’s angle θ for 2 s.', difficulty: 4,
  generate: (r) => ({ Om: r.pick([3, 6, 7] as const), th0: r.pick([15, 25]) }),
  scene: (i) => {
    const b = polar(HS_C, 2.1, -PI / 2 + i.th0 * DEG);
    return scene2([-8.4, -2.1, 13.8, 6.9],
      txt([3.2, 6.3], 'L = ½mR²(θ̇² + Ω² sin²θ) + mgR cos θ', 17),
      seg([HS_C[0], HS_C[1] - 2.9], [HS_C[0], HS_C[1] + 2.9], 'fixed', 1.2, { dash: true }), circ(HS_C, 2.1, 'given'),
      ...spin([HS_C[0], HS_C[1] + 2.6], 0.6, -2.6, -0.4, 'accent'), txt([HS_C[0] + 1.6, HS_C[1] + 3.1], `Ω = ${i.Om} rad/s`, 15, 'accent'),
      seg(HS_C, b, 'fixed', 1), circ(b, 0.2, 'given', { fill: true }), txt([HS_C[0], HS_C[1] - 2.6], 'R = 0.4 m, g/R = 25', 13, 'fixed'),
      ...axes(12, 0, -1.3, 3.6, 't (s)', 'θ', [0.5, 1, 1.5, 2].map((t) => ({ at: 6 * t, label: n(t) })), [-1, 1, 2, 3].map((y) => ({ at: y, label: `${30 * y}°` }))));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 31, yMin: -1.2, yMax: 3.4 }),
  truth: hsRun,
  judge: hsJudge,
  reveal: (i) => {
    const st = hsStar(i);
    return [poly(hsRun(i).map((y, k): V2 => [k * 0.4, y]), 'truth', 3.5), seg([0, st / 30], [12, st / 30], 'truth', 2, { dash: true }),
      truthText([10.5, st / 30 + (st ? 0.45 : 0.4)], st ? `θ* = ${Math.round(st)}°` : 'θ* = 0', 14),
      seg(HS_C, polar(HS_C, 2.1, -PI / 2 + st * DEG), 'truth', 1.5, { dash: true }), truthPoint(polar(HS_C, 2.1, -PI / 2 + st * DEG), 'θ*')];
  },
  hints: (i) => [
    [ring(polar(HS_C, 2.1, -PI / 2 + i.th0 * DEG), 0.45), note([HS_C[0], HS_C[1] - 3.3], 'released at rest', 14)],
    [note([6, 4.6], i.Om * i.Om > HS_GR ? 'Ω² > g/R: flung outward' : 'Ω² < g/R: falls back', 15)],
    (() => {
      const st = hsStar(i) / 30, P = hsPeriod(i);
      return [seg([0, st], [12, st], 'hint', 2.5, { dash: true }), note([12.9, st], 'balance', 13),
        seg([6 * P, -0.25], [6 * P, 0.25], 'hint', 2.5), note([6 * P, -0.75], `back at ${n(P, 1)} s`, 13)];
    })(),
    [poly(hsRun(i).slice(0, 5).map((y, k): V2 => [k * 0.4, y]), 'hint', 3, { dash: true }),
      curve((x) => hsStar(i) / 30 + (i.th0 - hsStar(i)) / 30 * Math.cos(x / hsPeriod(i) / 6 * 2 * PI), 0, Math.min(12, 6 * hsPeriod(i)), 'hint', 1.5, { dash: true, opacity: 0.6 })],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.2, hint: () => [note([6, -1.8], 'θ₀ is not a balance point')] },
    { test: (p, i) => i.Om * i.Om > HS_GR && Math.max(...p) < i.th0 / 30 + 0.4, hint: () => [note([6, -1.8], 'fast spin flings it outward')] },
    { test: (p, i) => i.Om * i.Om < HS_GR && Math.max(...p) > i.th0 / 30 + 0.7, hint: () => [note([6, -1.8], 'slow spin: gravity wins')] },
  ],
});

// The recipe, in order.
const LAG_TILES = ['choose q', 'write T, V', 'L = T − V', 'take ∂L/∂q̇, ∂L/∂q', 'd/dt(∂L/∂q̇) − ∂L/∂q = Υ'];
/** The steps as written into their boxes (long ones on two lines). */
const LAG_BOX = [['choose q'], ['write T, V'], ['L = T − V'], ['∂L/∂q̇,', '∂L/∂q'], ['d/dt(∂L/∂q̇)', '− ∂L/∂q = Υ']];
/** Each step worked for the pictured system: the pendulum (q = θ) or the cart on a spring (q = x). */
const LAG_EX: readonly (readonly (readonly string[])[])[] = [
  [['q = θ'], ['T = ½ml²θ̇²', 'V = −mgl cos θ'], ['L = T − V'], ['∂L/∂θ̇ = ml²θ̇', '∂L/∂θ = −mgl sin θ'], ['ml²θ̈ + mgl sin θ = Υ']],
  [['q = x'], ['T = ½mẋ²', 'V = ½kx²'], ['L = T − V'], ['∂L/∂ẋ = mẋ', '∂L/∂x = −kx'], ['mẍ + kx = F']],
];
interface StepsI { shown: number[]; sys: 0 | 1 }
const stepsOrder = defineProbe<StepsI, number[]>({
  id: 'dynamics.lagrange-equations/recipe-order', concept: 'dynamics.lagrange-equations', pattern: 'order-steps', prompt: 'Order the steps to the equations.', difficulty: 1,
  generate: (r) => ({ shown: scramble(r, 5), sys: r.pick([0, 1] as const) }),
  scene: ({ sys }) => scene2([-7, -4.0, 7, 3.6],
    ...(sys === 0
      ? [...mount([0, 3.2], 0.9), seg([0, 3.2], polar([0, 3.2], 2.2, -PI / 2 + 0.5), 'given', 3), circ(polar([0, 3.2], 2.2, -PI / 2 + 0.5), 0.25, 'given', { fill: true }),
        ...spin([0, 3.2], 0.8, -PI / 2, -PI / 2 + 0.5, 'accent'), txt([0.4, 1.9], 'q = θ', 15, 'accent')]
      : [seg([-3, 0.6], [3, 0.6], 'fixed', 2), seg([-3, 0.6], [-3, 2.4], 'fixed', 3), poly(springPts([-3, 1.2], [-0.4, 1.2]), 'given', 2), rect(-0.4, 0.6, 1.0, 1.8, 'given'), arr([-0.4, 2.2], [0.6, 2.2], 'accent', 2, 'q = x')]),
    ...[0, 1, 2, 3, 4].flatMap((k): El2[] => [rect(-6.4 + k * 2.7, -2.6, -4.4 + k * 2.7, -1.2, 'fixed', false, 1.5), txt([-5.4 + k * 2.7, -0.85], String(k + 1), 16, 'fixed'),
      ...(k < 4 ? [arr([-4.3 + k * 2.7, -1.9], [-3.8 + k * 2.7, -1.9], 'fixed', 1.5)] : [])])),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => LAG_TILES[k]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: ({ sys }) => LAG_BOX.flatMap((ls, k) => [...ls.map((t, j) => truthText([-5.4 + k * 2.7, -1.9 + 0.25 * (ls.length - 1) - 0.5 * j], t, 11)),
    ...LAG_EX[sys]![k]!.map((e, j) => truthText([-5.4 + k * 2.7, -3.0 - 0.5 * j], e, 12))]),
  hints: () => [
    [ring([0, 1.8], 1.6), note([3.6, 3.0], 'start: the picture', 14)],
    [note([-2.7, -0.1], 'energies before L', 14)],
    [note([4.0, -0.1], 'derivatives last', 14)],
    [note([-5.4, -1.9], 'choose q', 12), note([-2.7, -1.9], 'T, V', 12)],
  ],
  misconceptions: [
    { test: (p, { shown }) => shown[p[0]!] !== 0, hint: () => [note([-3.6, 3.0], 'first pick the coordinates')] },
    { test: (p, { shown }) => p.findIndex((j) => shown[j] === 2) < p.findIndex((j) => shown[j] === 1), hint: () => [note([-3.6, 3.0], 'L needs T and V')] },
  ],
});
probes.push(eomChoice, pendEom, hsSketch, stepsOrder);

// ═════════════════════════ dynamics.generalized-momentum ═════════════════════════
// L = ½mẋ² has no x, so ṗ = F: the momentum adds up the force, whatever m is.
interface MomI { m: 1 | 2; p0: number; F: number[] }
const momP = ({ p0, F }: MomI, t: number) => { let p = p0; for (let k = 0; k < 3; k++) p += F[k]! * Math.min(Math.max(t - k, 0), 1); return p; };
const momTruth = (i: MomI) => xsOf(0, 12, 25).map((X) => momP(i, X / 4));
const MOM_FB = 5.9;
const momSketch = defineProbe<MomI, number[]>({
  id: 'dynamics.generalized-momentum/sketch-push', concept: 'dynamics.generalized-momentum', pattern: 'sketch-curve', prompt: 'Sketch the momentum p = ∂L/∂ẋ.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: MomI = { m: r.pick([1, 2] as const), p0: r.int(-2, 2), F: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] };
      const ps = [0, 1, 2, 3].map((t) => momP(i, t));
      if (ps.every((p) => Math.abs(p) <= 3.5) && new Set(i.F).size >= 2 && i.F.filter((f) => f !== 0).length >= 2) return i;
    }
  },
  scene: (i) => scene2([-1.8, -4.6, 14.4, 9.6],
    txt([6, 9.0], `L = ${i.m === 1 ? '½' : ''}ẋ²   (m = ${i.m} kg)`, 20), txt([12.6, 9.0], 'free track', 14, 'fixed'),
    arr([0, MOM_FB], [12.5, MOM_FB], 'fixed', 1.4), txt([-0.9, MOM_FB], 'F', 18, 'accent'),
    ...i.F.map((f, k) => rect(4 * k + 0.1, MOM_FB, 4 * k + 3.9, MOM_FB + 0.5 * f, 'accent', true, 1.5)),
    ...i.F.map((f, k) => txt([4 * k + 2, MOM_FB + 0.5 * f + (f >= 0 ? 0.35 : -0.35)], `${sgnStr(f)} N`, 13, 'accent')),
    ...axes(12, 0, -4, 4, 't (s)', 'p', [1, 2, 3].map((t) => ({ at: 4 * t, label: String(t) })), [-3, -2, -1, 1, 2, 3].map((y) => ({ at: y, label: n(y) }))),
    pt([0, i.p0], 'accent', 8, 'p(0)')),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -3.8, yMax: 3.8 }),
  truth: momTruth,
  judge: sketchJudge(momTruth, 0.45),
  reveal: (i) => [poly([0, 1, 2, 3].map((t): V2 => [4 * t, momP(i, t)]), 'truth', 3.5), truthText([10, -3.6], 'slope = F', 16)],
  hints: (i) => [
    [box([6, 9.0], 6.0, 0.9), note([1.6, 8.0], 'no x in L', 14)],
    [note([9.5, 4.4], 'ṗ = ∂L/∂x + F = F', 15)],
    [ring([0, i.p0], 0.45)],
    [seg([0, i.p0], [4, i.p0 + i.F[0]!], 'hint', 3, { dash: true }), note([2, i.p0 + i.F[0]! / 2 + 0.6], `slope ${sgnStr(i.F[0]!)}`, 13)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, 12, 25).map((X) => i.F[Math.min(2, Math.floor(X / 4))]!)) < 0.6, hint: () => [note([6, -4.2], 'p adds up F over time')] },
    { test: (p, i) => i.m === 2 && rms(p, xsOf(0, 12, 25).map((X) => i.p0 + (momP(i, X / 4) - i.p0) / 2)) < 0.4, hint: () => [note([6, -4.2], 'p = m v already has m')] },
  ],
});

// Free particle, L = ½m v²: Lagrange gives m a = F, so a = F/m along F.
interface AccI { m: number; F: V2 }
const accA = ({ m, F }: AccI): V2 => [F[0] / m, F[1] / m];
const accArrow = defineProbe<AccI, V2>({
  id: 'dynamics.generalized-momentum/acceleration-arrow', concept: 'dynamics.generalized-momentum', pattern: 'place-vector', prompt: 'Draw the acceleration a.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m = r.pick([0.5, 2, 4]), opts = m === 0.5 ? [-1, 0, 1] : m === 2 ? [-4, -3, -2, -1, 0, 1, 2, 3, 4] : [-4, -2, 0, 2, 4];
      const F: V2 = [r.pick(opts), r.pick(opts)], a = accA({ m, F });
      if (Math.hypot(a[0], a[1]) >= 1 && Math.hypot(F[0], F[1]) >= 1 && Math.max(Math.abs(a[0]), Math.abs(a[1])) <= 3.5 && Math.max(Math.abs(F[0]), Math.abs(F[1])) <= 4) return { m, F };
    }
  },
  scene: ({ m, F }) => scene2([-5.5, -4.6, 5.5, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    circ([0, 0], 0.32, 'given', { fill: true }), arr([0, 0], F, 'accent', 3, 'F'),
    txt([-3.6, 4.1], 'L = ½m v²', 18), txt([3.6, 4.1], `m = ${n(m)} kg`, 18), txt([3.4, -4.15], '1 square: 1 N, 1 m/s²', 13, 'fixed')),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-3.5, 3], snap: 0.5 }),
  truth: accA,
  tolerance: 0.2,
  reveal: (i) => [truthArrow([0, 0], accA(i), 'a = F/m')],
  hints: (i) => {
    const a = accA(i);
    return [
      [ring(i.F, 0.45)],
      [note([-3.6, 3.3], '∂L/∂v = m v = p', 15)],
      [seg([0, 0], [i.F[0] * 1.6, i.F[1] * 1.6], 'hint', 2, { dash: true }), note([-3.6, 2.6], 'ṗ = F → m a = F', 15)],
      [arr([0, 0], [a[0], 0], 'hint', 3, 'a_x')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] - i.F[0], p[1] - i.F[1]) < 0.3, hint: () => [note([0, -3.6], 'divide the force by m')] },
    { test: (p, i) => Math.hypot(p[0] - i.F[0] * i.m, p[1] - i.F[1] * i.m) < 0.3, hint: () => [note([0, -3.6], 'a = F ÷ m, not ×')] },
    { test: (p, i) => p[0] * i.F[0] + p[1] * i.F[1] < 0, hint: () => [note([0, -3.6], 'a points along F')] },
  ],
});
// A block on a spring: L = ½mẋ² − ½kx² does depend on x, so ṗ = ∂L/∂x = −kx. Released at rest, p = mẋ
// starts at 0, falls fastest where |x| is largest and is flat (at its extreme) where x crosses 0.
interface SprI { m: 1 | 2; w: 1 | 2; x0: number }
const SPR_XY = 7.8, SPR_XS = 0.9;   // x(t) strip: baseline and scale
const sprK = ({ m, w }: SprI) => m * w * w;
const sprX = ({ w, x0 }: SprI, t: number) => x0 * Math.cos(w * t);
const sprP = ({ m, w, x0 }: SprI, t: number) => -m * x0 * w * Math.sin(w * t);
const sprTruth = (i: SprI) => xsOf(0, 12, 25).map((X) => sprP(i, X / 3));
const sprSketch = defineProbe<SprI, number[]>({
  id: 'dynamics.generalized-momentum/spring-momentum', concept: 'dynamics.generalized-momentum', pattern: 'sketch-curve', prompt: 'Sketch the momentum p = ∂L/∂ẋ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: SprI = { m: r.pick([1, 2] as const), w: r.pick([1, 2] as const), x0: r.sign() * r.pick([1, 1.5, 2]) };
      const A = i.m * Math.abs(i.x0) * i.w;
      if (A >= 1.5 && A <= 4) return i;
    }
  },
  scene: (i) => scene2([-1.8, -5.0, 14.6, 11.0],
    txt([4.2, 10.4], `L = ${i.m === 1 ? '½' : ''}ẋ² − ${coef(sprK(i) / 2)}x²`, 20), txt([11.6, 10.4], `m = ${i.m} kg`, 15), txt([11.6, 9.8], 'released at rest', 13, 'fixed'),
    ...axes(12, SPR_XY, SPR_XY - 2.1, SPR_XY + 2.1, 't (s)', 'x', [1, 2, 3, 4].map((t) => ({ at: 3 * t, label: String(t) })), [-2, 2].map((y) => ({ at: SPR_XY + SPR_XS * y, label: n(y) }))),
    curve((X) => SPR_XY + SPR_XS * sprX(i, X / 3), 0, 12, 'accent', 2.5), pt([0, SPR_XY + SPR_XS * i.x0], 'accent', 7),
    ...axes(12, 0, -4.4, 4.4, 't (s)', 'p', [1, 2, 3, 4].map((t) => ({ at: 3 * t, label: String(t) })), [-4, -2, 2, 4].map((y) => ({ at: y, label: n(y) })))),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -4.4, yMax: 4.4 }),
  truth: sprTruth,
  judge: (p, i) => {
    const T = sprTruth(i), e = rms(p, T), d = p[2]! - p[0]!, dT = T[2]! - T[0]!;
    return { ok: e <= 0.75 && Math.sign(d) === Math.sign(dT) && Math.abs(p[0]!) <= 0.6, err: e };
  },
  reveal: (i) => [poly(sprTruth(i).map((y, k): V2 => [k / 2, y]), 'truth', 3.5), truthText([9.6, -4.4], 'slope of p = −kx', 15)],
  hints: (i) => {
    const t0 = PI / 2 / i.w, tm = PI / i.w;   // first x = 0 crossing, first far turn-around
    return [
      [ring([0, SPR_XY + SPR_XS * i.x0], 0.45), ring([0, 0], 0.45), note([2.4, 1.2], 'at rest: p = 0', 14)],
      [note([9.6, 4.6], 'ṗ = ∂L/∂x = −kx', 15)],
      [seg([3 * t0, SPR_XY + 0.4], [3 * t0, -0.4], 'hint', 1.5, { dash: true }), note([3 * t0, -0.9], 'x = 0: p flat', 13),
        ...(3 * tm <= 12 ? [seg([3 * tm, SPR_XY + SPR_XS * sprX(i, tm)], [3 * tm, 0.4], 'hint', 1.5, { dash: true }), note([3 * tm, i.x0 > 0 ? -0.9 : 0.9], '|x| big: steep', 13)] : [])],
      [mark([3 * t0, sprP(i, t0)], `p = m ẋ = ${n(sprP(i, t0))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, 12, 25).map((X) => sprX(i, X / 3) * i.m)) < 0.8, hint: () => [note([6, -4.8], 'p follows ẋ, not x')] },
    { test: (p, i) => rms(p, sprTruth(i).map((y) => -y)) < 0.8, hint: () => [note([6, -4.8], 'the spring pulls back')] },
    { test: (p) => std(p) < 0.4, hint: () => [note([6, -4.8], 'x is in L: ∂L/∂x ≠ 0')] },
  ],
});
probes.push(momSketch, accArrow, sprSketch);

// ═════════════════════════ dynamics.spherical-pendulum ═════════════════════════
// Top view of a spherical pendulum (l = 1 m). φ is ignorable, so p_φ = m l² sin²θ φ̇ is conserved.
const sphRun = (th0: number, w0: number, T = 4, h = 0.005): V2[] => {
  const s = simulate((_t, [th, , td, pd]) => [td!, pd!, Math.sin(th!) * Math.cos(th!) * pd! * pd! - G * Math.sin(th!), (-2 * Math.cos(th!) / Math.sin(th!)) * td! * pd!], [th0 * DEG, 0, 0, w0], T, h);
  return s.filter((_, k) => k % 4 === 0).map((p): V2 => [Math.sin(p.x[0]!) * Math.cos(p.x[1]!), Math.sin(p.x[0]!) * Math.sin(p.x[1]!)]);
};
type Path = 'rosette' | 'line' | 'circle' | 'spiral';
interface SphI { th0: number; frac: number; dir: 1 | -1; kinds: Path[]; answer: number }
const sphW = ({ th0, frac, dir }: SphI) => dir * frac * Math.sqrt(G / Math.cos(th0 * DEG));
function sphPath(k: Path, i: SphI): V2[] {
  const r0 = Math.sin(i.th0 * DEG);
  if (k === 'rosette') return sphRun(i.th0, i.frac ? sphW(i) : i.dir * 0.5 * Math.sqrt(G / Math.cos(i.th0 * DEG)));
  if (k === 'line') return [[r0, 0], [-r0, 0]];
  if (k === 'circle') return xsOf(0, 2 * PI, 49).map((a): V2 => [r0 * Math.cos(a), i.dir * r0 * Math.sin(a)]);
  return xsOf(0, 1, 80).map((s): V2 => [r0 * (1 - 0.95 * s) * Math.cos(4 * PI * s), i.dir * r0 * (1 - 0.95 * s) * Math.sin(4 * PI * s)]);
}
const sphChoice = defineProbe<SphI, number>({
  id: 'dynamics.spherical-pendulum/top-view-path', concept: 'dynamics.spherical-pendulum', pattern: 'pick-picture', prompt: 'Which top-view path does the bob trace?', difficulty: 3,
  generate: (r) => {
    const frac = r.pick([0, 0.35, 0.55, 0.7]), right: Path = frac ? 'rosette' : 'line';
    const { options, answer } = shuffled<Path>(r, right, (['rosette', 'line', 'circle', 'spiral'] as Path[]).filter((k) => k !== right));
    return { th0: r.pick([30, 40]), frac, dir: r.sign(), kinds: options, answer };
  },
  scene: (i) => {
    const r0 = Math.sin(i.th0 * DEG), B: V2 = [2.2 * r0, 0];
    return scene2([-3.6, -2.45, 3.6, 2.45], circ([0, 0], 2.2, 'fixed', { dash: true }), txt([-2.6, 2.2], 'top view', 14, 'fixed'),
      seg([-0.15, -0.15], [0.15, 0.15], 'given', 2), seg([-0.15, 0.15], [0.15, -0.15], 'given', 2), txt([0, -0.6], 'pivot above', 12, 'fixed'),
      seg([0, 0], B, 'given', 2), circ(B, 0.13, 'given', { fill: true }), txt([B[0] / 2, 0.3], `tilt ${i.th0}°`, 13),
      ...(i.frac ? [arr(B, [B[0], i.dir * (0.4 + 1.0 * i.frac)], 'accent', 3, 'push')] : [txt([B[0] + 0.1, 0.45], 'no push', 14, 'accent')]),
      txt([2.6, -2.25], 'reach l = 1 m', 12, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => { const ps = sphPath(k, i); return scene2([-0.85, -0.85, 0.85, 0.85], circ([0, 0], 0.03, 'fixed', { fill: true }), poly(ps, 'given', 2), pt(ps[0]!, 'accent', 5)); }) }),
  truth: (i) => i.answer,
  reveal: (i) => [poly(sphPath(i.frac ? 'rosette' : 'line', i).map((p): V2 => [2.2 * p[0], 2.2 * p[1]]), 'truth', 2.5)],
  hints: (i) => [
    [ring([0, 0], 0.3)],
    [note([-2.2, 1.2], 'p_φ is conserved', 14)],
    [note([-2.2, 0.6], i.frac ? 'p_φ ≠ 0: misses centre' : 'p_φ = 0: one plane', 14)],
    [poly(sphRun(i.th0, i.frac ? sphW(i) : 0.0001, 0.35).map((p): V2 => [2.2 * p[0], 2.2 * p[1]]), 'hint', 3)],
  ],
  misconceptions: optMis<SphI>(4, (i, k) => i.kinds[k]!, {
    line: () => [note([0, -1.6], 'the push swings it sideways')],
    circle: () => [note([0, -1.6], 'too weak to circle steadily')],
    spiral: () => [note([0, -1.6], 'no friction: no spiral')],
    rosette: () => [note([0, -1.6], 'no push: one plane')],
  }),
});

// Steady circling: θ̈ = 0 needs cos θ = g/(l φ̇²).
const CONES: [number, number][] = [];
for (const l of [1, 1.25, 2.5]) for (const w of [2.5, 4, 5]) { const c = G / (l * w * w); if (c >= 0.2 && c <= 0.8) CONES.push([l, w]); }
interface ConeI { l: number; w: number }
const coneTh = ({ l, w }: ConeI) => Math.acos(G / (l * w * w));
const CONE_P: V2 = [0, 3.0];
/** Rod and bob at the learner's dialled angle, with the circle the bob would sweep (seen edge-on). */
const rodLive = (p: number): El2[] => {
  const B = polar(CONE_P, 2.6, p), r = Math.abs(B[0] - CONE_P[0]);
  return [seg(CONE_P, B, 'pred', 3), circ(B, 0.2, 'pred', { fill: true }), seg([CONE_P[0], B[1]], B, 'pred', 1.5, { dash: true }),
    poly(xsOf(0, 2 * PI, 41).map((a): V2 => [CONE_P[0] + r * Math.cos(a), B[1] + 0.12 * r * Math.sin(a)]), 'pred', 1.2, { closed: true, dash: true })];
};
const coneJudge = (target: (i: ConeI) => number) => (p: number, i: ConeI) => { const e = Math.abs(angleDiff(p, -PI / 2) - target(i)); return { ok: e <= 7 * DEG, err: e }; };
const coneAngle = defineProbe<ConeI, number>({
  id: 'dynamics.spherical-pendulum/cone-angle', concept: 'dynamics.spherical-pendulum', pattern: 'set-angle', prompt: 'Tilt the rod for steady circling.', difficulty: 3,
  generate: (r) => { const [l, w] = r.pick(CONES); return { l, w }; },
  scene: (i) => scene2([-5.5, -3.4, 5.5, 4.1], ...mount(CONE_P, 1.0), seg(CONE_P, [0, -3.2], 'fixed', 1.2, { dash: true }),
    { k: 'polyline', pts: xsOf(0.25, 2 * PI - 0.25, 30).map((a): V2 => [0.8 * Math.sin(a), 2.15 - 0.22 * Math.cos(a)]), role: 'accent', width: 2.5 },
    arr([0.8 * Math.sin(2 * PI - 0.3), 2.15 - 0.22 * Math.cos(2 * PI - 0.3)], [0.8 * Math.sin(2 * PI - 0.2), 2.15 - 0.22 * Math.cos(2 * PI - 0.2)], 'accent', 2.5),
    txt([-2.4, 1.5], `φ̇ = ${i.w} rad/s`, 17, 'accent'), txt([-3.4, 3.4], `l = ${n(i.l)} m`, 16), txt([-3.4, 2.7], 'g = 10', 14, 'fixed'), txt([-3.4, -2.8], 'side view', 14, 'fixed')),
  widget: () => ({ k: 'angle', center: CONE_P, start: -PI / 2, radius: 2.6 }),
  live: (_i, p) => rodLive(p),
  truth: (i) => -PI / 2 + coneTh(i),
  judge: coneJudge(coneTh),
  reveal: (i) => { const B = polar(CONE_P, 2.6, -PI / 2 + coneTh(i)); return [seg(CONE_P, B, 'truth', 3), circ(B, 0.2, 'truth', { fill: true }), truthText([B[0] + 1.3, B[1]], `θ = ${Math.round(coneTh(i) / DEG)}°`, 17)]; },
  hints: (i) => [
    [ring([-2.4, 1.5], 1.0)],
    [note([3.0, 0.8], 'faster → wider cone', 15)],
    [{ k: 'arc', c: CONE_P, r: 2.6, a0: -PI / 2 + coneTh(i) - 14 * DEG, a1: -PI / 2 + coneTh(i) + 14 * DEG, wedge: true, role: 'hint' }],
    [note([3.0, -1.5], `cos θ = g/(l φ̇²) = ${n(G / (i.l * i.w * i.w))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(angleDiff(p, -PI / 2) - (PI / 2 - coneTh(i))) < 7 * DEG, hint: () => [note([0, -3.0], 'θ is measured from vertical')] },
    { test: (p) => angleDiff(p, -PI / 2) > PI / 2, hint: () => [note([0, -3.0], 'the bob hangs below')] },
  ],
});

// The φ-inertia m l² sin²θ: tilt until it reaches the marked share of m l².
interface TurnI { f: 0.25 | 0.5 | 0.75 | 1 }
const FRAC_TXT = { 0.25: '¼', 0.5: '½', 0.75: '¾', 1: '1' } as const;
const turnTh = ({ f }: TurnI) => Math.asin(Math.sqrt(f));
const turnAngle = defineProbe<TurnI, number>({
  id: 'dynamics.spherical-pendulum/turning-inertia', concept: 'dynamics.spherical-pendulum', pattern: 'set-angle', prompt: 'Tilt so the φ-inertia hits the bar.', difficulty: 3,
  generate: (r) => ({ f: r.pick([0.25, 0.5, 0.75, 1] as const) }),
  scene: (i) => scene2([-5.5, -3.4, 5.5, 4.1], ...mount(CONE_P, 1.0), seg(CONE_P, [0, -3.2], 'fixed', 1.2, { dash: true }),
    txt([-3.2, 3.5], 'I_φ = m l² sin²θ', 18),
    rect(3.6, -2.6, 4.6, 2.4, 'fixed', false, 1.5), txt([4.1, 2.75], 'm l²', 14, 'fixed'),
    rect(3.6, -2.6, 4.6, -2.6 + 5 * i.f, 'accent', true, 2), txt([2.7, -2.6 + 5 * i.f], `${FRAC_TXT[i.f]} m l²`, 15, 'accent'),
    txt([-3.4, -2.8], 'side view', 14, 'fixed')),
  widget: () => ({ k: 'angle', center: CONE_P, start: -PI / 2, radius: 2.6 }),
  live: (_i, p) => rodLive(p),
  truth: (i) => -PI / 2 + turnTh(i),
  judge: (p, i) => { const e = Math.abs(angleDiff(p, -PI / 2) - turnTh(i)); return { ok: e <= 7 * DEG, err: e }; },
  reveal: (i) => { const B = polar(CONE_P, 2.6, -PI / 2 + turnTh(i)); return [seg(CONE_P, B, 'truth', 3), seg([0, B[1]], B, 'truth', 2, { dash: true }), truthText([B[0] - 1.2, B[1] - 0.5], `θ = ${Math.round(turnTh(i) / DEG)}°`, 17)]; },
  hints: (i) => [
    [ring([4.1, -2.6 + 5 * i.f], 0.6)],
    [note([-3.2, 2.6], 'radius r = l sin θ', 14)],
    [{ k: 'arc', c: CONE_P, r: 2.6, a0: -PI / 2 + turnTh(i) - 14 * DEG, a1: -PI / 2 + turnTh(i) + 14 * DEG, wedge: true, role: 'hint' }],
    [note([-3.2, 1.9], `sin θ = √${FRAC_TXT[i.f]} = ${n(Math.sqrt(i.f))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.f !== 1 && Math.abs(angleDiff(p, -PI / 2) - Math.asin(i.f)) < 5 * DEG, hint: () => [note([0, -3.0], 'sin² θ, not sin θ')] },
    { test: (p, i) => i.f !== 0.5 && Math.abs(angleDiff(p, -PI / 2) - (PI / 2 - turnTh(i))) < 7 * DEG, hint: () => [note([0, -3.0], 'tilt is from the vertical')] },
  ],
});
// Where is the bob? r = l(sinθ cosφ, sinθ sinφ, −cosθ) from the pivot, θ from the downward vertical, φ from x.
interface PbI { th: number; ph: number }
const PB_L = 2, PB_P: V3 = [0, 0, 2.6];
const pbBob = ({ th, ph }: PbI): V3 => [PB_P[0] + PB_L * Math.sin(th * DEG) * Math.cos(ph * DEG), PB_P[1] + PB_L * Math.sin(th * DEG) * Math.sin(ph * DEG), PB_P[2] - PB_L * Math.cos(th * DEG)];
const pbRing = (z: number, rad: number, role: Role, a1 = 2 * PI, dash = true): El3 =>
  ({ k: 'path3', pts: xsOf(0, a1, 49).map((a): V3 => [PB_P[0] + rad * Math.cos(a), PB_P[1] + rad * Math.sin(a), z]), role, width: 2, dash });
const d3 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);
const PB_T: V3 = [-2.2, -2.2, 4.4];
const pbAt = (k: number): V3 => [PB_T[0], PB_T[1], PB_T[2] - 0.42 * k];
const placeBob = defineProbe<PbI, V3>({
  id: 'dynamics.spherical-pendulum/place-bob', concept: 'dynamics.spherical-pendulum', pattern: 'place-point', prompt: 'Place the bob for these two angles.', difficulty: 2,
  generate: (r) => ({ th: r.pick([30, 45, 60, 120]), ph: r.pick([0, 60, 135, 210]) }),
  scene: (i) => scene3([
    { k: 'floor', size: 6, step: 0.5 },
    { k: 'segment3', a: [PB_P[0], PB_P[1], PB_P[2] + 0.5], b: PB_P, role: 'fixed', width: 5 },
    { k: 'point3', at: PB_P, role: 'given', size: 0.08, label: 'pivot' },
    { k: 'arrow3', from: PB_P, to: [PB_P[0] + 1.3, PB_P[1], PB_P[2]], role: 'fixed', label: 'x' },
    { k: 'arrow3', from: PB_P, to: [PB_P[0], PB_P[1] + 1.3, PB_P[2]], role: 'fixed', label: 'y' },
    { k: 'segment3', a: PB_P, b: [PB_P[0], PB_P[1], PB_P[2] - PB_L], role: 'fixed', dash: true },
    { k: 'text3', at: [PB_P[0] + 0.25, PB_P[1], PB_P[2] - PB_L - 0.25], text: 'θ = 0', size: 13 },
    { k: 'text3', at: pbAt(0), text: `θ = ${i.th}°, φ = ${i.ph}°`, size: 16, role: 'accent' },
    { k: 'text3', at: pbAt(1), text: `rod l = ${PB_L} m`, size: 14 },
  ], { distance: 10, target: [0, 0, 2.0] }),
  widget: () => ({ k: 'point3', start: [-1.6, -1.6, 0.4], snap: 0.05 }),
  truth: pbBob,
  tolerance: 0.3,
  live: (_i, p) => [{ k: 'segment3', a: PB_P, b: p, role: 'pred', width: 3 }, { k: 'segment3', a: p, b: [p[0], p[1], 0], role: 'pred', dash: true },
    pbRing(p[2], Math.hypot(p[0] - PB_P[0], p[1] - PB_P[1]), 'pred')],
  reveal: (i) => {
    const b = pbBob(i), rad = PB_L * Math.sin(i.th * DEG);
    return [{ k: 'segment3', a: PB_P, b, role: 'truth', width: 4 }, { k: 'point3', at: b, role: 'truth', size: 0.12, label: 'bob' }, pbRing(b[2], rad, 'truth'),
      { k: 'text3', at: pbAt(2), text: `r = l(sinθ cosφ, sinθ sinφ, −cosθ)`, role: 'truth', size: 14 }];
  },
  hints: (i) => {
    const b = pbBob(i), rad = PB_L * Math.sin(i.th * DEG), z = b[2];
    return [
      [ring3([PB_P[0], PB_P[1], PB_P[2] - PB_L], 0.25), note3(pbAt(2), 'θ: from straight down')],
      [pbRing(z, rad, 'hint'), note3(pbAt(3), `radius l sinθ = ${n(rad)}`)],
      [{ k: 'arrow3', from: [PB_P[0], PB_P[1], z], to: [PB_P[0] + rad, PB_P[1], z], role: 'hint', label: 'x' }, pbRing(z, rad * 0.5, 'hint', i.ph * DEG || 0.01, false), note3(pbAt(4), 'φ: from x')],
      [{ k: 'point3', at: [b[0], b[1], 0], role: 'hint', size: 0.09 }, { k: 'axis3', point: [b[0], b[1], 2], dir: [0, 0, 1], length: 6, role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.th !== 45 && d3(p, pbBob({ th: 90 - i.th, ph: i.ph })) < 0.35, hint: () => [note3(pbAt(-1), 'θ is from straight down')] },
    { test: (p, i) => d3(p, pbBob({ th: i.th, ph: 90 - i.ph })) < 0.35, hint: () => [note3(pbAt(-1), 'φ starts at x')] },
    { test: (p, i) => { const b = pbBob(i); return d3(p, [PB_P[0] + PB_L * Math.cos(i.ph * DEG), PB_P[1] + PB_L * Math.sin(i.ph * DEG), b[2]]) < 0.35; }, hint: () => [note3(pbAt(-1), 'circle radius is l sinθ')] },
    { test: (p) => Math.abs(d3(p, PB_P) - PB_L) > 0.4, hint: () => [note3(pbAt(-1), 'rod length stays l')] },
  ],
});

// Speed of the bob: a swing part lθ̇ along the meridian and a circling part l sinθ φ̇ at right angles,
// so T = ½ m l² (θ̇² + sin²θ φ̇²).
interface BsI { m: 1 | 2; l: 1 | 2; th: number; td: number; pd: number }
const bsS2 = (th: number) => Math.sin(th * DEG) ** 2;
const bsT = ({ m, l, th, td, pd }: BsI) => 0.5 * m * l * l * (td * td + bsS2(th) * pd * pd);
const bsAlts = (i: BsI) => {
  const k = 0.5 * i.m * i.l * i.l;
  return { radius: k * (i.td ** 2 + i.pd ** 2), sq: k * (i.td ** 2 + Math.sin(i.th * DEG) * i.pd ** 2),
    swing: i.td ? k * bsS2(i.th) * i.pd ** 2 : NaN, circ: i.td ? k * i.td ** 2 : NaN };
};
const BS_P: V2 = [-3.2, 0.2], BS_R = 2.6, BS_C: V2 = [3.2, 0.2], BS_NOTE: V2 = [0, -3.2];
const bsBob = (th: number): V2 => polar(BS_P, BS_R, -PI / 2 + th * DEG);
const bsTop = (th: number): V2 => [BS_C[0] + 2.4 * Math.sin(th * DEG), BS_C[1]];
const bobSpeed = defineProbe<BsI, number>({
  id: 'dynamics.spherical-pendulum/bob-speed', concept: 'dynamics.spherical-pendulum', pattern: 'set-value', prompt: 'Set the bob’s kinetic energy right now.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: BsI = { m: r.pick([1, 2] as const), l: r.pick([1, 2] as const), th: r.pick([30, 60, 120, 150]), td: r.pick([0, 1, -1, 2]), pd: r.pick([2, -2, 4]) };
      const T = bsT(i), a = bsAlts(i);
      if (T >= 1 && T <= 20 && Math.abs(a.radius - T) > 0.6 && Math.abs(a.sq - T) > 0.6) return i;
    }
  },
  scene: (i) => {
    const b = bsBob(i.th), tb = bsTop(i.th), rad = 2.4 * Math.sin(i.th * DEG), tg: V2 = [Math.cos(i.th * DEG), Math.sin(i.th * DEG)];
    return scene2([-6.6, -3.6, 6.6, 3.6],
      ...mount(BS_P, 0.8), seg(BS_P, [BS_P[0], BS_P[1] - BS_R], 'fixed', 1.5, { dash: true }), seg(BS_P, b, 'given', 3), circ(b, 0.24, 'given', { fill: true }),
      { k: 'arc', c: BS_P, r: 0.8, a0: -PI / 2, a1: -PI / 2 + i.th * DEG, role: 'accent' }, txt(polar(BS_P, 1.25, -PI / 2 + i.th * DEG / 2), `θ = ${i.th}°`, 14, 'accent'),
      ...(i.td ? [arr(b, [b[0] + 0.7 * Math.sign(i.td) * tg[0], b[1] + 0.7 * Math.sign(i.td) * tg[1]], 'accent', 3, `θ̇ = ${i.td}`)] : [txt([b[0] + 0.9, b[1]], 'θ̇ = 0', 13, 'accent')]),
      txt([BS_P[0], 3.2], 'side view', 13, 'fixed'),
      { k: 'circle', c: BS_C, r: rad, role: 'fixed', dash: true }, pt(BS_C, 'given', 5), circ(tb, 0.24, 'given', { fill: true }),
      arr(tb, [tb[0], tb[1] + 0.8 * Math.sign(i.pd)], 'accent', 3, `φ̇ = ${i.pd}`), txt([BS_C[0], 3.2], 'top view', 13, 'fixed'),
      txt([0, 2.5], `m = ${i.m} kg`, 14), txt([0, 1.9], `l = ${i.l} m`, 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'slider' }),
  truth: bsT,
  reveal: (i) => {
    const b = bsBob(i.th), tb = bsTop(i.th), tg: V2 = [Math.cos(i.th * DEG), Math.sin(i.th * DEG)], sw = i.l * i.td, ci = i.l * Math.sin(i.th * DEG) * i.pd;
    return [...(sw ? [arr(b, [b[0] + 0.45 * sw * tg[0], b[1] + 0.45 * sw * tg[1]], 'truth', 4)] : []), arr(tb, [tb[0], tb[1] + 0.45 * ci], 'truth', 4),
      truthText([BS_P[0] - 1.2, -3.2], `swing: ${n(Math.abs(sw))} m/s`, 14), truthText([BS_C[0] + 1.2, -3.2], `circling: ${n(Math.abs(ci))} m/s`, 14),
      truthText(BS_NOTE, `T = ½·${i.m}·(${n(Math.abs(sw))}² + ${n(Math.abs(ci))}²) = ${n(bsT(i))}`, 16)];
  },
  hints: (i) => [
    [ring(bsBob(i.th), 0.45), ring(bsTop(i.th), 0.45)],
    [note([0, 1.1], 'speeds at 90°', 14)],
    [note([BS_P[0], 2.6], 'swing: l θ̇', 14), note([BS_C[0], 2.6], 'circle: l sinθ φ̇', 14)],
    [note([0, -2.5], `v² = ${n((i.l * i.td) ** 2)} + ${n(i.l * i.l * bsS2(i.th) * i.pd ** 2)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, bsAlts(i).radius, 0.26), hint: () => [note(BS_NOTE, 'circle radius is l sinθ')] },
    { test: (p, i) => near(p, 2 * bsT(i), 0.26), hint: () => [note(BS_NOTE, 'keep the ½')] },
    { test: (p, i) => near(p, bsAlts(i).sq, 0.26), hint: () => [note(BS_NOTE, 'square the whole speed')] },
    { test: (p, i) => near(p, bsAlts(i).swing, 0.26), hint: () => [note(BS_NOTE, 'add the swing part')] },
    { test: (p, i) => near(p, bsAlts(i).circ, 0.26), hint: () => [note(BS_NOTE, 'add the circling part')] },
  ],
});
probes.push(sphChoice, coneAngle, turnAngle, placeBob, bobSpeed);

// ═════════════════════════ dynamics.sliding-pivot-pendulum ═════════════════════════
// Slider (mass M) on a frictionless wire, bob m = 1 kg on a 1 m rod. Horizontal momentum stays 0.
const spAcc = (M: number, th: number, td: number): [number, number] => {
  const m = 1, l = 1, c = Math.cos(th), s = Math.sin(th);
  const a11 = M + m, a12 = m * l * c, a22 = m * l * l, b1 = m * l * td * td * s, b2 = -m * G * l * s, det = a11 * a22 - a12 * a12;
  return [(b1 * a22 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det];
};
function spRun(M: number, th0: number) {
  const f = (_t: number, [, th, xd, td]: number[]) => { const [xa, ta] = spAcc(M, th!, td!); return [xd!, td!, xa, ta]; };
  const s0 = simulate(f, [0, th0 * DEG, 0, 0], 3, 0.002), k = s0.findIndex((p, j) => j > 5 && p.x[3]! >= 0);
  const Tp = 2 * s0[k]!.t, s = simulate(f, [0, th0 * DEG, 0, 0], Tp, Tp / 240);
  return { Tp, x: xsOf(0, 240, 25).map((j) => s[Math.round(j)]!.x[0]!) };
}
interface SlideI { M: 1 | 2 | 4; th0: 30 | 45 }
const spMax = ({ M, th0 }: SlideI) => (2 * Math.sin(th0 * DEG)) / (M + 1);
const spTruth = (i: SlideI) => spRun(i.M, i.th0).x.map((x) => (x * 3) / spMax(i));
const SP_S: V2 = [-4.2, 5.6];
const spSketch = defineProbe<SlideI, number[]>({
  id: 'dynamics.sliding-pivot-pendulum/sketch-slider', concept: 'dynamics.sliding-pivot-pendulum', pattern: 'sketch-curve', prompt: 'Sketch the slider’s x over one swing.', difficulty: 3,
  generate: (r) => ({ M: r.pick([1, 2, 4] as const), th0: r.pick([30, 45] as const) }),
  scene: (i) => {
    const B = polar(SP_S, 2.8, -PI / 2 + i.th0 * DEG);
    return scene2([-8, -1.6, 13.8, 7.2], seg([-7.6, SP_S[1]], [-0.8, SP_S[1]], 'fixed', 2.5),
      rect(SP_S[0] - 0.55, SP_S[1] - 0.3, SP_S[0] + 0.55, SP_S[1] + 0.3, 'given'), seg(SP_S, [SP_S[0], SP_S[1] - 3.2], 'fixed', 1, { dash: true }),
      seg(SP_S, B, 'given', 3), circ(B, 0.28, 'given', { fill: true }), txt([B[0] + 0.5, B[1] - 0.6], 'released', 13),
      txt([SP_S[0], SP_S[1] + 0.85], `M = ${i.M} kg`, 15), txt([-4.2, 1.0], 'm = 1 kg, l = 1 m', 14, 'fixed'), txt([-4.2, 0.3], `${i.th0}°, no friction`, 14, 'fixed'),
      ...axes(12, 0, -0.9, 3.7, 't', 'slider x (m)', [{ at: 6, label: 'T/2' }, { at: 12, label: 'T' }], [{ at: 1.5, label: n(spMax(i) / 2) }, { at: 3, label: n(spMax(i)) }]),
      txt([6, -1.2], '+x = right', 13, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -0.8, yMax: 3.5 }),
  truth: spTruth,
  judge: sketchJudge(spTruth, 0.45),
  reveal: (i) => [poly(spTruth(i).map((y, k): V2 => [k / 2, y]), 'truth', 3.5), truthText([6, 3.45], 'bob far left', 14)],
  hints: (i) => [
    [ring(SP_S, 0.7), note([-4.2, 6.9], 'total p_x = 0', 14)],
    [nudge([SP_S[0] + 0.7, SP_S[1] + 0.2], [SP_S[0] + 2.0, SP_S[1] + 0.2], 'bob ←, slider →')],
    [mark([12, 0], 'back at T')],
    [mark([6, 3], 'farthest at T/2')],
  ],
  misconceptions: [
    { test: (p) => mean(p) < -0.2, hint: () => [note([6, 4.4], 'it moves opposite the bob')] },
    { test: (p) => std(p) < 0.3 && Math.abs(mean(p)) < 0.4, hint: () => [note([6, 4.4], 'the swinging bob shoves it')] },
  ],
});

// Heavier (or lighter) slider: small-swing ω² = g(M + m)/(M l).
type Per = 'right' | 'same' | 'flip' | 'damped';
interface PerI { M0: 1 | 2; up: boolean; kinds: Per[]; answer: number }
const perT = (M: number) => 2 * PI * Math.sqrt(M / (G * (M + 1)));
const perM1 = ({ M0, up }: PerI) => (up ? 10 * M0 : M0 / 4);
function perCard(k: Per, i: PerI): Scene2 {
  const T0 = perT(i.M0), T1 = perT(perM1(i)), Tn = k === 'right' || k === 'damped' ? (k === 'damped' ? T0 : T1) : k === 'same' ? T0 : (T0 * T0) / T1;
  const tOf = (X: number) => (X / 8) * 2 * T0;
  return scene2([-0.4, -1.5, 8.4, 1.5], arr([0, 0], [8.2, 0], 'fixed', 1.2), seg([0, -1.3], [0, 1.3], 'fixed', 1.2), txt([8.1, -0.35], 't', 12, 'fixed'),
    curve((X) => Math.cos((2 * PI * tOf(X)) / T0), 0, 8, 'fixed', 1.6, { dash: true }, 80),
    curve((X) => (k === 'damped' ? Math.exp(-tOf(X) / T0) : 1) * Math.cos((2 * PI * tOf(X)) / Tn), 0, 8, 'given', 2.5, {}, 80),
    txt([1.4, 1.3], 'old - - -', 11, 'fixed'));
}
const perChoice = defineProbe<PerI, number>({
  id: 'dynamics.sliding-pivot-pendulum/period-change', concept: 'dynamics.sliding-pivot-pendulum', pattern: 'pick-picture', prompt: 'How does the swing θ(t) change?', difficulty: 3,
  generate: (r) => {
    const { options, answer } = shuffled<Per>(r, 'right', ['same', 'flip', 'damped']);
    return { M0: r.pick([1, 2] as const), up: r() < 0.6, kinds: options, answer };
  },
  scene: (i) => {
    const S: V2 = [-1.5, 2.2], B = polar(S, 3, -PI / 2 + 0.35), M1 = perM1(i), w1 = i.up ? 0.95 : 0.35;
    return scene2([-6, -1.6, 6, 3.4], seg([-5.5, S[1]], [3, S[1]], 'fixed', 2.5),
      rect(S[0] - 0.5, S[1] - 0.25, S[0] + 0.5, S[1] + 0.25, 'fixed', true, 1.5, { dash: true }), rect(S[0] - w1, S[1] - 0.3, S[0] + w1, S[1] + 0.3, 'given'),
      seg(S, B, 'given', 3), circ(B, 0.25, 'given', { fill: true }),
      txt([3.6, 2.6], `M: ${i.M0} → ${n(M1)} kg`, 20, 'accent'), txt([3.6, 1.7], 'bob 1 kg, rod 1 m', 14, 'fixed'), txt([3.6, 1.0], 'small swings', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => perCard(k, i)) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([3.6, -0.6], `period ${n(perT(i.M0))} → ${n(perT(perM1(i)))} s`, 17)],
  hints: (i) => [
    [ring([-1.5, 2.2], 1.0)],
    [note([3.6, 0.3], i.up ? 'heavy ≈ fixed pivot' : 'light: pivot moves', 14)],
    [note([-3.6, -0.6], 'ω² = g(M + m)/(M l)', 15)],
    [note([-3.6, -1.25], `ω²: ${n(G * (i.M0 + 1) / i.M0)} → ${n(G * (perM1(i) + 1) / perM1(i))}`, 15)],
  ],
  misconceptions: optMis<PerI>(4, (i, k) => i.kinds[k]!, {
    same: () => [note([3.6, -0.6], 'the pivot’s motion matters')],
    flip: (i) => [note([3.6, -0.6], i.up ? 'fixed pivot is the slowest' : 'a freer pivot swings faster')],
    damped: () => [note([3.6, -0.6], 'no friction: no decay')],
  }),
});
probes.push(spSketch, perChoice);

// ═════════════════════════ dynamics.double-pendulum ═════════════════════════
// Equal bobs (1 kg) and links (1 m); θ₁, θ₂ are angles from the vertical, + = counterclockwise (bob to the right).
const dpF = (_t: number, [p1, p2, w1, w2]: number[]) => {
  const d = p1! - p2!, den = 3 - Math.cos(2 * d);
  const a1 = (-G * 3 * Math.sin(p1!) - G * Math.sin(p1! - 2 * p2!) - 2 * Math.sin(d) * (w2! * w2! + w1! * w1! * Math.cos(d))) / den;
  const a2 = (2 * Math.sin(d) * (w1! * w1! * 2 + G * 2 * Math.cos(p1!) + w2! * w2! * Math.cos(d))) / den;
  return [w1!, w2!, a1, a2];
};
/** Small-swing mode rates: in step (slow) and opposed (fast). */
const DP_WS = Math.sqrt((2 - Math.SQRT2) * G), DP_WF = Math.sqrt((2 + Math.SQRT2) * G);
const dpRun = (phi2: number) => { const s = simulate(dpF, [0, phi2 * DEG, 0, 0], 3, 0.005); return xsOf(0, 600, 61).map((j) => s[Math.round(j)]!.x[0]!); };
type Dpc = 'true' | 'flat' | 'mirror' | 'single';
interface DpI { phi2: number; kinds: Dpc[]; answer: number }
/** θ₁(t) samples (61 over 3 s) for a card, scaled so the true curve peaks at ±1. */
function dpYs(k: Dpc, i: DpI): number[] {
  const th = dpRun(i.phi2), A = Math.max(...th.map(Math.abs)), sg = Math.sign(i.phi2);
  return th.map((v, j) => (k === 'true' ? v / A : k === 'mirror' ? -v / A : k === 'flat' ? 0 : (sg * (1 - Math.cos(DP_WF * j * 0.05))) / 2));
}
/** Linear mode parts of θ₁ (slow, fast) on the same scale as dpYs. */
function dpParts(i: DpI): [number[], number[]] {
  const th = dpRun(i.phi2), A = Math.max(...th.map(Math.abs)), c = (i.phi2 * DEG) / (2 * Math.SQRT2) / A;
  return [xsOf(0, 3, 61).map((t) => c * Math.cos(DP_WS * t)), xsOf(0, 3, 61).map((t) => -c * Math.cos(DP_WF * t))];
}
function dpCard(k: Dpc, i: DpI): Scene2 {
  return scene2([-0.4, -1.5, 6.4, 1.5], arr([0, 0], [6.2, 0], 'fixed', 1.2), seg([0, -1.3], [0, 1.3], 'fixed', 1.2), txt([6.1, -0.35], 't', 12, 'fixed'), txt([0.35, 1.3], 'θ₁', 12, 'fixed'),
    txt([1.5, 1.3], '+ = right', 11, 'fixed'), poly(dpYs(k, i).map((y, j): V2 => [j * 0.1, 1.15 * y]), 'given', 2.5));
}
const DP_P: V2 = [-3.6, 3.2], DP_U: V2 = [-3.6, 1.0], DP_O: V2 = [0.6, 0.9], DP_SX = 5.2 / 3, DP_SY = 1.2;
/** A θ₁(t) curve (61 samples over 3 s) on the scene's plot. */
const dpPlot = (ys: readonly number[], role: Role, width: number, ex: Ex = {}): El2 => poly(ys.map((y, j): V2 => [DP_O[0] + j * 0.05 * DP_SX, DP_O[1] + DP_SY * y]), role, width, ex);
const dpChoice = defineProbe<DpI, number>({
  id: 'dynamics.double-pendulum/upper-angle', concept: 'dynamics.double-pendulum', pattern: 'pick-picture', prompt: 'Which curve is the upper angle θ₁(t)?', difficulty: 3,
  generate: (r) => {
    const { options, answer } = shuffled<Dpc>(r, 'true', ['flat', 'mirror', 'single']);
    return { phi2: r.sign() * r.pick([15, 25, 35, 45]), kinds: options, answer };
  },
  scene: (i) => {
    const B = polar(DP_U, 2.2, -PI / 2 + i.phi2 * DEG), sg = Math.sign(i.phi2), a = i.phi2 * DEG;
    return scene2([-6.2, -2.1, 6.4, 3.9], ...mount(DP_P, 1.0), seg(DP_P, DP_U, 'given', 3), seg(DP_U, B, 'given', 3), circ(DP_U, 0.25, 'given', { fill: true }), circ(B, 0.25, 'given', { fill: true }),
      ...spin(DP_P, 0.75, -PI / 2 - 0.1, -PI / 2 + 0.75, 'fixed', undefined, 1.8), txt([DP_P[0] + 0.95, DP_P[1] - 0.95], '+θ', 14, 'fixed'),
      seg(DP_U, [DP_U[0], -1.5], 'fixed', 1, { dash: true }),
      { k: 'arc', c: DP_U, r: 0.85, a0: Math.min(-PI / 2, -PI / 2 + a), a1: Math.max(-PI / 2, -PI / 2 + a), role: 'accent', width: 2.2 },
      txt([DP_U[0] + 1.35 * sg, DP_U[1] - 0.75], `θ₂ = ${n(i.phi2)}°`, 15, 'accent'), txt([DP_U[0] - 1.0 * sg, DP_U[1] + 0.2], 'θ₁ = 0', 14),
      arr(DP_O, [6.0, DP_O[1]], 'fixed', 1.4), seg([DP_O[0], DP_O[1] - 1.45], [DP_O[0], DP_O[1] + 1.45], 'fixed', 1.4),
      txt([DP_O[0] + 0.35, DP_O[1] + 1.65], 'θ₁', 14, 'fixed'), txt([DP_O[0] + 1.5, DP_O[1] + 1.65], '+ = right', 12, 'fixed'), txt([6.0, DP_O[1] + 0.35], 't (s)', 12, 'fixed'),
      ...[1, 2, 3].flatMap((t): El2[] => [seg([DP_O[0] + t * DP_SX, DP_O[1] - 0.1], [DP_O[0] + t * DP_SX, DP_O[1] + 0.1], 'fixed', 1.2), txt([DP_O[0] + t * DP_SX, DP_O[1] - 0.4], String(t), 12, 'fixed')]),
      txt([3.6, 3.5], 'θ₁ over 3 s?', 18), txt([3.6, -1.3], 'released at rest', 14), txt([3.6, -1.8], 'equal bobs, links', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => dpCard(k, i)) }),
  truth: (i) => i.answer,
  reveal: (i) => {
    const [sl, fa] = dpParts(i);
    return [dpPlot(sl, 'truth', 1.6, { dash: true, opacity: 0.5 }), dpPlot(fa, 'truth', 1.6, { dash: true, opacity: 0.5 }), dpPlot(dpYs('true', i), 'truth', 3.2),
      truthText([3.6, 2.9], `${LET[i.answer]}: slow + fast`, 15)];
  },
  hints: (i) => {
    const sg = Math.sign(i.phi2), [sl, fa] = dpParts(i);
    return [
      [ring(DP_U, 0.5), note([DP_U[0] - 1.3 * sg, DP_U[1] - 0.55], 'at rest, at 0', 13)],
      [nudge([DP_U[0] + 0.35 * sg, DP_U[1] + 0.45], [DP_U[0] + 1.5 * sg, DP_U[1] + 0.45], 'tugged this way')],
      [mark(DP_O), note([DP_O[0] + 1.4, DP_O[1] - 0.95 * sg], 'starts flat at 0', 13)],
      [dpPlot(sl, 'hint', 2, { dash: true }), dpPlot(fa, 'hint', 1.6, { dash: true }), note([3.6, 2.9], 'θ₁ = slow + fast', 14)],
    ];
  },
  misconceptions: optMis<DpI>(4, (i, k) => i.kinds[k]!, {
    flat: () => [note([3.6, -0.8], 'the lower bob tugs it')],
    mirror: () => [note([3.6, -0.8], 'pulled toward the lower bob')],
    single: () => [note([3.6, -0.8], 'two rhythms mix: it reverses')],
  }),
});

// Normal modes vs simple pendulums: in step acts like length l/(2 − √2) ≈ 1.7 l, opposed like l/(2 + √2) ≈ 0.3 l.
type Mode = 'inStep' | 'opposed' | 's02' | 's05' | 's1' | 's25';
const MODE_W2: Record<Mode, number> = { inStep: 2 - Math.SQRT2, opposed: 2 + Math.SQRT2, s02: 5, s05: 2, s1: 1, s25: 0.4 };
const MODE_TXT: Record<Mode, string> = { inStep: 'in step', opposed: 'opposed', s02: 'single, 0.2 l', s05: 'single, l/2', s1: 'single, l', s25: 'single, 2.5 l' };
const MODE_X = [-4.6, -1.55, 1.55, 4.6], MODE_LU = 1.1, MODE_Y = 3.2, MODE_A = 14 * DEG;
function modeEls(k: Mode, x: number, role: Role = 'given'): El2[] {
  const P: V2 = [x, MODE_Y], els: El2[] = [...mount(P, 0.6), seg(P, [x, MODE_Y - 3.0], 'fixed', 1, { dash: true, opacity: 0.6 })];
  if (k === 'inStep' || k === 'opposed') {
    const U = polar(P, MODE_LU, -PI / 2 + MODE_A), B = polar(U, MODE_LU, -PI / 2 + (k === 'inStep' ? 1 : -1) * Math.SQRT2 * MODE_A);
    els.push(seg(P, U, role, 2.5), seg(U, B, role, 2.5), circ(U, 0.12, role, { fill: true }), circ(B, 0.12, role, { fill: true }));
  } else { const B = polar(P, MODE_LU / MODE_W2[k], -PI / 2 + MODE_A); els.push(seg(P, B, role, 2.5), circ(B, 0.12, role, { fill: true })); }
  return els;
}
/** The equivalent simple pendulum (length l/ω²) drawn dashed beside a release. */
const modeEq = (k: Mode, x: number, role: Role): El2[] => {
  const P: V2 = [x + 0.75, MODE_Y], B = polar(P, MODE_LU / MODE_W2[k], -PI / 2 + MODE_A);
  return [seg(P, B, role, 2, { dash: true }), circ(B, 0.1, role, { fill: true })];
};
interface ModeI { fast: boolean; kinds: Mode[] }
const modeTruth = (i: ModeI) => i.kinds.map((_, k) => k).sort((a, b) => (i.fast ? -1 : 1) * (MODE_W2[i.kinds[a]!] - MODE_W2[i.kinds[b]!]));
/** Does the learner's order claim release a is slower than release b? */
const modeSlower = (p: number[], i: ModeI, a: number, b: number) => (i.fast ? p.indexOf(a) > p.indexOf(b) : p.indexOf(a) < p.indexOf(b));
const modeChoice = defineProbe<ModeI, number[]>({
  id: 'dynamics.double-pendulum/mode-speed', concept: 'dynamics.double-pendulum', pattern: 'order-steps', prompt: 'Order the releases by swing speed.', difficulty: 3,
  promptFor: (i) => (i.fast ? 'Order the releases: fastest swing first.' : 'Order the releases: slowest swing first.'),
  generate: (r) => {
    for (;;) {
      const singles = r.shuffle(['s02', 's05', 's1', 's25'] as Mode[]).slice(0, 2);
      const i = { fast: r() < 0.5, kinds: r.shuffle(['inStep', 'opposed', ...singles] as Mode[]) };
      if (modeTruth(i).some((x, k) => x !== k)) return i;
    }
  },
  scene: (i) => scene2([-6.2, -1.5, 6.2, 3.8], ...i.kinds.flatMap((k, j) => [...modeEls(k, MODE_X[j]!), txt([MODE_X[j]!, -0.25], MODE_TXT[k], 14, 'accent')]),
    txt([0, 3.6], 'equal links, bobs', 13, 'fixed')),
  widget: (i) => ({ k: 'order', tiles: i.kinds.map((k) => MODE_TXT[k]) }),
  truth: modeTruth,
  reveal: (i) => i.kinds.flatMap((k, j) => [...modeEq(k, MODE_X[j]!, 'truth'), truthText([MODE_X[j]!, -0.75], `ω² = ${n(MODE_W2[k])} g/l`, 13)]),
  hints: (i) => {
    const js = i.kinds.indexOf('inStep'), jo = i.kinds.indexOf('opposed');
    return [
      [ring(polar([MODE_X[js]!, MODE_Y], MODE_LU, -PI / 2 + MODE_A), 0.3), ring(polar([MODE_X[jo]!, MODE_Y], MODE_LU, -PI / 2 + MODE_A), 0.3)],
      [note([0, -1.0], 'shorter swings faster', 14)],
      [...modeEq('inStep', MODE_X[js]!, 'hint'), note([MODE_X[js]! + 1.0, MODE_Y - 2.3], '≈ 1.7 l', 13)],
      [...modeEq('opposed', MODE_X[jo]!, 'hint'), note([MODE_X[jo]! + 1.05, MODE_Y - 0.9], '≈ 0.3 l', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds.some((k, b) => MODE_W2[k] > MODE_W2.inStep && k !== 'opposed' && modeSlower(p, i, b, i.kinds.indexOf('inStep'))), hint: () => [note([0, -1.0], 'in step acts long: slow')] },
    { test: (p, i) => i.kinds.some((k, b) => MODE_W2[k] < MODE_W2.opposed && k !== 'inStep' && modeSlower(p, i, i.kinds.indexOf('opposed'), b)), hint: () => [note([0, -1.0], 'opposed acts short: fast')] },
    { test: (p, i) => i.kinds.some((a, ja) => i.kinds.some((b, jb) => a[0] === 's' && b[0] === 's' && MODE_W2[a] < MODE_W2[b] && modeSlower(p, i, jb, ja))), hint: () => [note([0, -1.0], 'shorter pendulum swings faster')] },
  ],
});
probes.push(dpChoice, modeChoice);

// ═════════════════════════ dynamics.mass-and-centroid ═════════════════════════
interface LpI { W: number; H: number; w: number; h: number; flip: 1 | -1 }
const lpShift = ({ W, H }: LpI): V2 => [-Math.floor(W / 2), -Math.floor(H / 2)];
const lpRects = (i: LpI): readonly [[number, number, number, number], [number, number, number, number]] => {
  const [sx, sy] = lpShift(i), f = (x: number) => i.flip * (x + sx);
  const r1: [number, number, number, number] = [f(0), sy, f(i.w), sy + i.H], r2: [number, number, number, number] = [f(i.w), sy, f(i.W), sy + i.h];
  const fx = (q: [number, number, number, number]): [number, number, number, number] => [Math.min(q[0], q[2]), q[1], Math.max(q[0], q[2]), q[3]];
  return [fx(r1), fx(r2)] as const;
};
const rc = (r: readonly number[]): V2 => [(r[0]! + r[2]!) / 2, (r[1]! + r[3]!) / 2];
const ra = (r: readonly number[]) => (r[2]! - r[0]!) * (r[3]! - r[1]!);
const lpCom = (i: LpI): V2 => { const [a, b] = lpRects(i), A = ra(a) + ra(b); return [(ra(a) * rc(a)[0] + ra(b) * rc(b)[0]) / A, (ra(a) * rc(a)[1] + ra(b) * rc(b)[1]) / A]; };
const lpOutline = (i: LpI): V2[] => {
  const [sx, sy] = lpShift(i), f = (x: number) => i.flip * (x + sx);
  return [[f(0), sy], [f(i.W), sy], [f(i.W), sy + i.h], [f(i.w), sy + i.h], [f(i.w), sy + i.H], [f(0), sy + i.H]];
};
const lPlate = defineProbe<LpI, V2>({
  id: 'dynamics.mass-and-centroid/l-plate', concept: 'dynamics.mass-and-centroid', pattern: 'place-point', prompt: 'Place the plate’s center of mass.', difficulty: 2,
  generate: (r) => ({ W: r.int(4, 6), H: r.int(4, 6), w: r.int(1, 2), h: r.int(1, 2), flip: r.sign() }),
  scene: (i) => scene2([-4.6, -4, 4.6, 4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    poly(lpOutline(i), 'given', 2.5, { closed: true, fill: true }), txt([3.4, 3.5], 'uniform plate', 15, 'fixed')),
  widget: () => ({ k: 'point', start: [-4, 3.4], snap: 0.1 }),
  truth: lpCom,
  tolerance: 0.25,
  reveal: (i) => [truthPoint(lpCom(i), 'COM')],
  hints: (i) => {
    const [a, b] = lpRects(i), [sx] = lpShift(i), xs = i.flip * (i.w + sx);
    return [
      [seg([xs, a[1]], [xs, a[1] + i.h], 'hint', 3, { dash: true })],
      [mark(rc(a)), mark(rc(b))],
      [seg(rc(a), rc(b), 'hint', 2.5), note([3.4, -3.5], 'COM on line', 14)],
      [note([rc(a)[0], rc(a)[1] + 0.45], `area ${ra(a)}`, 13), note([rc(b)[0], rc(b)[1] + 0.45], `area ${ra(b)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const o = lpOutline(i), xs = o.map((q) => q[0]), ys = o.map((q) => q[1]); return Math.hypot(p[0] - (Math.min(...xs) + Math.max(...xs)) / 2, p[1] - (Math.min(...ys) + Math.max(...ys)) / 2) < 0.3; }, hint: () => [note([0, -3.6], 'not the bounding box middle')] },
    { test: (p, i) => { const [a, b] = lpRects(i), m = lerp2(rc(a), rc(b), 0.5); return Math.hypot(p[0] - m[0], p[1] - m[1]) < 0.25; }, hint: () => [note([0, -3.6], 'weigh each piece by area')] },
  ],
});

// A rod 6 m long whose density grows toward one end (linearly, or in two halves).
interface RodDI { kind: 'lin' | 'two'; a: number; r1: number; r2: number; flip: boolean }
const rodRho = (i: RodDI, x: number) => { const u = i.flip ? 6 - x : x; return i.kind === 'lin' ? i.a + u : u < 3 ? i.r1 : i.r2; };
const rodCom = (i: RodDI) => { const c = i.kind === 'lin' ? (18 * i.a + 72) / (6 * i.a + 18) : (1.5 * i.r1 + 4.5 * i.r2) / (i.r1 + i.r2); return i.flip ? 6 - c : c; };
const rodDense = defineProbe<RodDI, number>({
  id: 'dynamics.mass-and-centroid/dense-rod', concept: 'dynamics.mass-and-centroid', pattern: 'place-point', prompt: 'Slide to the rod’s center of mass.', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['lin', 'two'] as const), [r1, r2] = r.shuffle([1, 2, 3]).slice(0, 2) as [number, number];
    return { kind, a: r.int(0, 3), r1, r2, flip: r() < 0.5 };
  },
  scene: (i) => {
    const rmax = Math.max(...xsOf(0, 6, 13).map((x) => rodRho(i, x))), dots: V2[] = [];
    for (let x = 0.15; x < 6; x += 0.3) { const rows = Math.max(1, Math.round((rodRho(i, x) / rmax) * 4)); for (let k = 0; k < rows; k++) dots.push([x + 0.08 * (k % 2), 0.32 + 0.12 * k]); }
    return scene2([-0.8, -2.0, 6.8, 2.9], { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' },
      rect(0, 0.22, 6, 0.78, 'given', false, 2), { k: 'dots', pts: dots, role: 'given', size: 3.2 },
      seg([0, 1.2], [6, 1.2], 'fixed', 1), curve((x) => 1.2 + (rodRho(i, x) / rmax) * 1.1, 0, 6, 'accent', 2.5, {}, 120), txt([-0.45, 1.9], 'ρ', 18, 'accent'),
      txt([3, 2.6], i.kind === 'lin' ? 'density grows steadily' : 'two halves', 15, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.05, start: 0, display: 'numberline' }),
  truth: rodCom,
  tolerance: 0.12,
  reveal: (i) => [truthPoint([rodCom(i), 0], `x = ${n(rodCom(i))}`)],
  hints: (i) => {
    const heavy = rodRho(i, 5.9) > rodRho(i, 0.1) ? 6 : 0, s = heavy ? 1 : -1;
    const sub = i.kind === 'two'
      ? [mark([1.5, 0.5], `×${i.flip ? i.r2 : i.r1}`), mark([4.5, 0.5], `×${i.flip ? i.r1 : i.r2}`)]
      : [mark([3, 0.5], `uniform ${6 * i.a}`), mark([i.flip ? 2 : 4, 0.5], 'ramp 18')];
    return [
      [ring([heavy, 0.5], 0.45)],
      [nudge([3, -1.2], [3 + 1.4 * s, -1.2], 'toward heavy')],
      [bracket(3, 3 + 1.5 * s, -0.6)],
      sub,
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(p - 3) < 0.1, hint: () => [note([3, -1.7], 'the denser side pulls it')] },
    { test: (p) => p < 0.5 || p > 5.5, hint: () => [note([3, -1.7], 'the light side counts too')] },
  ],
});
probes.push(lPlate, rodDense);

// ═════════════════════════ dynamics.rigid-body-kinetic-energy ═════════════════════════
type Roll = 'hoop' | 'disk' | 'ball' | 'shell';
const ROLL_K: Record<Roll, number> = { hoop: 1, disk: 0.5, ball: 0.4, shell: 2 / 3 };
const ROLL_TXT: Record<Roll, string> = { hoop: 'I = m r²', disk: 'I = ½ m r²', ball: 'I = ⅖ m r²', shell: 'I = ⅔ m r²' };
const ROLL_NAME: Record<Roll, string> = { hoop: 'thin hoop', disk: 'solid disk', ball: 'solid ball', shell: 'hollow ball' };
interface RollI { s: Roll }
const rollFrac = ({ s }: RollI) => ROLL_K[s] / (1 + ROLL_K[s]);
const rollSpin = defineProbe<RollI, number>({
  id: 'dynamics.rigid-body-kinetic-energy/rolling-share', concept: 'dynamics.rigid-body-kinetic-energy', pattern: 'set-value', prompt: 'What share of its kinetic energy is spin?', difficulty: 2,
  generate: (r) => ({ s: r.pick(['hoop', 'disk', 'ball', 'shell'] as const) }),
  scene: ({ s }) => {
    const C: V2 = [-1.5, 0];
    return scene2([-6, -2.4, 6, 3.4], seg([-5.5, -1.6], [5.5, -1.6], 'fixed', 2),
      circ(C, 1.6, 'given', { fill: s !== 'hoop' }), ...(s === 'hoop' ? [circ(C, 1.45, 'given')] : []), ...(s === 'shell' ? [circ(C, 1.35, 'given')] : []),
      pt(C, 'given', 4), arr(C, [C[0] + 2.4, 0], 'accent', 3, 'v'), ...spin(C, 0.9, 2.2, 0.6, 'accent', 'ω'), ...[0, 1, 2].map((k) => seg([C[0] - 3.2 - 0.4 * k, -0.5 + 0.4 * k], [C[0] - 2.2 - 0.4 * k, -0.5 + 0.4 * k], 'fixed', 1.2, { dash: true })),
      txt([3.6, 2.7], ROLL_NAME[s], 17), txt([3.6, 2.0], ROLL_TXT[s], 18), txt([3.6, 1.3], 'rolls, no slip', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, start: 0, display: 'slider' }),
  live: (_i, p) => [rect(-5.2, -2.25, -1.2, -1.95, 'fixed', false, 1.5), rect(-5.2, -2.25, -5.2 + 4 * p, -1.95, 'pred', true, 1.5), txt([-0.4, -2.1], 'spin', 13, 'pred')],
  truth: rollFrac,
  tolerance: 0.025,
  reveal: (i) => [rect(1.2, -1.0, 1.2 + 3, -0.6, 'truth', true, 1.5), rect(1.2 + 3, -1.0, 1.2 + 3 + 3 * ROLL_K[i.s], -0.6, 'truth', false, 2), truthText([3.2, -0.2], `spin = ${n(rollFrac(i))} of T`, 16)],
  hints: ({ s }) => [
    [ring([-1.5, -1.6], 0.4), note([-1.5, -2.1], 'v = r ω', 14)],
    [note([3.6, 0.4], 'T = ½mv² + ½Iω²', 15)],
    [rect(1.2, -1.0, 4.2, -0.6, 'hint', true, 1.5), note([2.7, -1.35], '½mv²', 13)],
    [rect(4.2, -1.0, 4.2 + 3 * ROLL_K[s], -0.6, 'hint', false, 2.5), note([4.2 + 1.5 * ROLL_K[s], -1.35], '½Iω²', 13)],
  ],
  misconceptions: [
    { test: (p, { s }) => ROLL_K[s] !== 1 && Math.abs(p - ROLL_K[s]) < 0.03, hint: () => [note([0, 3.0], 'a share of the total')] },
    { test: (p, { s }) => s !== 'hoop' && Math.abs(p - 0.5) < 0.03, hint: () => [note([0, 3.0], 'it depends on I')] },
  ],
});

// A bar slides at v and spins at ω: T(ω) = ½mv² + ½Iω² — a parabola that starts above 0.
interface BarKI { m: 2 | 4; v: 1 | 2; I: number }
const bkK = ({ m, v, I }: BarKI, w: number) => 0.5 * m * v * v + 0.5 * I * w * w;
const bkTop = (i: BarKI) => 4 * Math.ceil(bkK(i, 4) / 4);
const bkTruth = (i: BarKI) => xsOf(0, 12, 25).map((X) => (bkK(i, X / 3) * 6) / bkTop(i));
const barKE = defineProbe<BarKI, number[]>({
  id: 'dynamics.rigid-body-kinetic-energy/spin-dial', concept: 'dynamics.rigid-body-kinetic-energy', pattern: 'sketch-curve', prompt: 'Sketch total kinetic energy as ω grows.', difficulty: 2,
  generate: (r) => ({ m: r.pick([2, 4] as const), v: r.pick([1, 2] as const), I: r.pick([0.25, 0.5, 1]) }),
  scene: (i) => {
    const C: V2 = [-5, 3.6], T = bkTop(i);
    return scene2([-8.6, -1.4, 13.6, 7.6], { k: 'body', pose: { t: 0.4, x: C[0], y: C[1] }, shape: [[-1.6, -0.2], [1.6, -0.2], [1.6, 0.2], [-1.6, 0.2]], role: 'given' },
      arr(C, [C[0] + 2.2, C[1] - 1.4], 'accent', 3, `v = ${i.v} m/s`), ...spin(C, 1.0, 1.0, 2.6, 'accent', 'ω'),
      txt([-5, 1.2], `m = ${i.m} kg`, 15), txt([-5, 0.5], `I = ${n(i.I)} kg·m²`, 15),
      ...axes(12, 0, 0, 6.6, 'ω (rad/s)', 'T (J)', [1, 2, 3, 4].map((w) => ({ at: 3 * w, label: String(w) })), [1, 2, 3, 4].map((k) => ({ at: 1.5 * k, label: n((T * k) / 4) }))));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6.4 }),
  truth: bkTruth,
  live: (_i, p) => [rect(-7.9, 0, -7.1, Math.max(0, last(p)), 'pred', true, 2), txt([-7.5, Math.max(0, last(p)) + 0.4], 'T(4)', 13, 'pred')],
  judge: sketchJudge(bkTruth, 0.45),
  reveal: (i) => [poly(bkTruth(i).map((y, k): V2 => [k / 2, y]), 'truth', 3.5), truthText([4, bkTruth(i)[12]! + 1.0], 'slide + spin', 15)],
  hints: (i) => [
    [ring([0, bkTruth(i)[0]!], 0.45), note([2.4, bkTruth(i)[0]! + 0.6], 'ω = 0: still slides', 13)],
    [note([8, 7.1], 'spin adds ½Iω²', 15)],
    [mark([0, bkTruth(i)[0]!], `½mv² = ${n(bkK(i, 0))}`)],
    [mark([6, bkTruth(i)[12]!], `ω = 2: ${n(bkK(i, 2))}`)],
  ],
  misconceptions: [
    { test: (p, i) => p[0]! < 0.5 * bkTruth(i)[0]!, hint: () => [note([6, -0.9], 'it slides even without spin')] },
    { test: (p, i) => rms(p, xsOf(0, 12, 25).map((X) => bkTruth(i)[0]! + ((last(bkTruth(i)) - bkTruth(i)[0]!) * X) / 12)) < 0.3, hint: () => [note([6, -0.9], 'spin energy grows like ω²')] },
  ],
});
// Two masses (1 and 3 kg) on a light 2 m rod; the frame origin O sits at the mass centre or at the rod's middle.
// T = Σ ½mᵢ‖v_O + ω × rᵢ‖². The split ½m v_O² + ½I_O ω² misses the cross term m v_O·(ω × r_c) unless O is the mass centre.
interface DbI { m: [number, number]; com: boolean; v: V2; w: number }
const DB_S = 1.6, DB_MID: V2 = [-1.0, -0.2], DB_B = -3.0, DB_K = 0.22, DB_V = 0.5;
const dbC = (i: DbI) => (i.m[1] - i.m[0]) / (i.m[0] + i.m[1]);           // mass centre, from the middle along the rod (m)
const dbO = (i: DbI) => (i.com ? dbC(i) : 0);
const dbR = (i: DbI, k: number) => (k ? 1 : -1) - dbO(i);                 // mass k, from O along the rod (m)
const dbVel = (i: DbI, k: number): V2 => [i.v[0], i.v[1] + i.w * dbR(i, k)];
const dbV2 = (i: DbI, k: number) => dbVel(i, k)[0] ** 2 + dbVel(i, k)[1] ** 2;
const dbT = (i: DbI) => 0.5 * (i.m[0] * dbV2(i, 0) + i.m[1] * dbV2(i, 1));
const dbMove = (i: DbI) => 0.5 * (i.m[0] + i.m[1]) * (i.v[0] ** 2 + i.v[1] ** 2);
const dbSpin = (i: DbI) => 0.5 * i.w ** 2 * (i.m[0] * dbR(i, 0) ** 2 + i.m[1] * dbR(i, 1) ** 2);
const dbP = (x: number): V2 => [DB_MID[0] + DB_S * x, DB_MID[1]];          // drawing point x m along the rod from its middle
const dbEnd = (i: DbI, k: number) => dbP(k ? 1 : -1);
const dbBar = (x: number, lo: number, hi: number, role: Role, fill = true): El2 => rect(x - 0.35, DB_B + DB_K * lo, x + 0.35, DB_B + DB_K * hi, role, fill, fill ? 1.5 : 2.5);
const dbProbe = defineProbe<DbI, number>({
  id: 'dynamics.rigid-body-kinetic-energy/dumbbell-cross-term', concept: 'dynamics.rigid-body-kinetic-energy', pattern: 'set-value', prompt: 'Set the dumbbell’s total kinetic energy.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: DbI = { m: r.pick([[1, 3], [3, 1]] as [number, number][]), com: r() < 0.45, v: [r.pick([0, 1, -1]), r.pick([1, -1, 2, -2])], w: r.pick([1, -1, 2, -2]) };
      const T = dbT(i);
      if (T > 20 || Math.abs(T - dbMove(i)) < 0.6 || Math.abs(T - dbSpin(i)) < 0.6 || (!i.com && Math.abs(T - dbMove(i) - dbSpin(i)) < 0.6)) continue;
      return i;
    }
  },
  scene: (i) => {
    const O = dbP(dbO(i)), C = dbP(dbC(i)), mv = dbMove(i), sp = dbSpin(i);
    return scene2([-4.8, -3.6, 8.0, 3.4],
      seg(dbP(-1), dbP(1), 'given', 4),
      ...[0, 1].flatMap((k): El2[] => [circ(dbEnd(i, k), i.m[k] === 3 ? 0.34 : 0.22, 'given', { fill: true }), txt([dbEnd(i, k)[0], DB_MID[1] - 0.7], `${i.m[k]} kg`, 13)]),
      ...(i.com ? [] : [pt(C, 'fixed', 4), txt([C[0], DB_MID[1] - 0.45], 'c', 13, 'fixed')]),
      pt(O, 'accent', 6), txt([O[0] - 0.42 * i.v[0] / Math.hypot(...i.v), O[1] - 0.42 * i.v[1] / Math.hypot(...i.v)], 'O', 15, 'accent'),
      arr(O, [O[0] + DB_V * i.v[0], O[1] + DB_V * i.v[1]], 'accent', 3.5, 'v_O'),
      ...spin(O, 0.6, i.w > 0 ? -0.6 : 3.7, i.w > 0 ? 2.5 : 0.6, 'accent', undefined, 2.5),
      txt([-3.0, 2.95], `v_O = (${i.v[0]}, ${i.v[1]}) m/s`, 14, 'accent'), txt([-3.0, 2.35], `ω = ${i.w} rad/s`, 14, 'accent'),
      txt([0.9, 2.95], 'light 2 m rod', 13, 'fixed'), txt([0.9, 2.35], i.com ? 'O at mass center' : 'O at rod middle', 13, 'fixed'),
      seg([4.3, DB_B], [7.3, DB_B], 'fixed', 2),
      ...[5, 10, 15, 20].flatMap((k): El2[] => [seg([4.2, DB_B + DB_K * k], [4.4, DB_B + DB_K * k], 'fixed', 1), txt([3.9, DB_B + DB_K * k], String(k), 11, 'fixed')]),
      dbBar(6.3, 0, mv, 'accent'), dbBar(6.3, mv, mv + sp, 'given'),
      txt([7.45, DB_B + DB_K * mv / 2], 'move', 11, 'accent'), txt([7.45, DB_B + DB_K * (mv + sp / 2)], 'spin', 11),
      txt([5.0, DB_B - 0.32], 'your T', 12, 'fixed'), txt([6.3, DB_B - 0.32], 'move + spin', 12, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'slider' }),
  truth: dbT,
  live: (_i, p) => (p > 0 ? [dbBar(5.0, 0, p, 'pred')] : []),
  reveal: (i) => {
    const T = dbT(i), rest = T - dbMove(i) - dbSpin(i);
    return [dbBar(5.0, 0, T, 'truth', false), truthText([5.0, DB_B + DB_K * T + 0.35], `T = ${n(T)}`, 14),
      truthText([6.6, DB_B + DB_K * (dbMove(i) + dbSpin(i)) + 0.35], Math.abs(rest) < 1e-9 ? 'cross term 0' : `cross ${n(rest)}`, 13),
      ...[0, 1].map((k) => arr(dbEnd(i, k), [dbEnd(i, k)[0] + DB_V * dbVel(i, k)[0], dbEnd(i, k)[1] + DB_V * dbVel(i, k)[1]], 'truth', 3)),
      truthText([-1.0, -2.95], `T = ½·${i.m[0]}·${n(dbV2(i, 0))} + ½·${i.m[1]}·${n(dbV2(i, 1))} = ${n(T)}`, 15)];
  },
  hints: (i) => [
    [ring(dbP(dbO(i)), 0.45)],
    [note([-1.0, -2.35], 'v_k = v_O + ω × r_k', 15)],
    [0, 1].map((k) => arr(dbEnd(i, k), [dbEnd(i, k)[0], dbEnd(i, k)[1] + DB_V * i.w * dbR(i, k)], 'hint', 3, 'ω × r')),
    [0, 1].map((k) => arr(dbEnd(i, k), [dbEnd(i, k)[0] + DB_V * dbVel(i, k)[0], dbEnd(i, k)[1] + DB_V * dbVel(i, k)[1]], 'hint', 3, `|v|² = ${n(dbV2(i, k))}`)),
  ],
  misconceptions: [
    { test: (p, i) => !i.com && near(p, dbMove(i) + dbSpin(i), 0.26), hint: () => [note([-1.0, -2.95], 'origin off the mass center')] },
    { test: (p, i) => near(p, dbMove(i), 0.26), hint: () => [note([-1.0, -2.95], 'the ends also spin')] },
    { test: (p, i) => near(p, dbSpin(i), 0.26), hint: () => [note([-1.0, -2.95], 'O moves too')] },
    { test: (p, i) => near(p, 2 * dbT(i), 0.26), hint: () => [note([-1.0, -2.95], 'keep the ½')] },
  ],
});
probes.push(rollSpin, barKE, dbProbe);

// ═════════════════════════ dynamics.inertia-tensor ═════════════════════════
// I_zz of point masses on a plate: Σ m (x² + y²).
interface DotsI { dots: { p: V2; m: 1 | 2 }[] }
const izz = ({ dots }: DotsI) => dots.reduce((s, d) => s + d.m * (d.p[0] ** 2 + d.p[1] ** 2), 0);
const izzDots = defineProbe<DotsI, number>({
  id: 'dynamics.inertia-tensor/izz-dots', concept: 'dynamics.inertia-tensor', pattern: 'set-value', prompt: 'Set I_zz for these point masses.', difficulty: 2,
  generate: (r) => {
    const cells = r.shuffle([-2, -1, 0, 1, 2].flatMap((x) => [-2, -1, 0, 1, 2].map((y): V2 => [x, y])).filter(([x, y]) => x || y));
    return { dots: cells.slice(0, 3).map((p) => ({ p, m: r.pick([1, 2] as const) })) };
  },
  scene: ({ dots }) => scene2([-3.6, -3, 3.6, 3], { k: 'grid', step: 1, role: 'fixed' },
    rect(-2.6, -2.6, 2.6, 2.6, 'fixed', true, 1, { opacity: 0.4 }),
    circ([0, 0], 0.16, 'accent'), pt([0, 0], 'accent', 3), txt([-0.8, 0.35], 'z ⊙', 14, 'accent'),
    ...dots.flatMap((d): El2[] => [circ(d.p, d.m === 2 ? 0.24 : 0.16, 'given', { fill: true }), txt([d.p[0] + 0.5, d.p[1] + 0.3], `${d.m} kg`, 12),
      txt([d.p[0] - 0.55, d.p[1] + 0.3], `(${n(d.p[0])}, ${n(d.p[1])})`, 11, 'fixed')]),
    txt([2.6, 2.85], 'light plate', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 50, step: 1, start: 0, display: 'slider' }),
  truth: izz,
  reveal: (i) => [truthText([0, -2.85], `I_zz = ${i.dots.map((d) => `${d.m}·${d.p[0] ** 2 + d.p[1] ** 2}`).join(' + ')} = ${izz(i)}`, 17)],
  hints: ({ dots }) => [
    [ring([0, 0], 0.4)],
    [note([-2.4, 2.85], 'I_zz = Σ m r²', 15)],
    [seg([0, 0], dots[0]!.p, 'hint', 2.5), note(lerp2([0, 0], dots[0]!.p, 0.5), 'r', 15)],
    dots.map((d) => note([d.p[0], d.p[1] - 0.38], `r² = ${d.p[0] ** 2 + d.p[1] ** 2}`, 12)),
  ],
  misconceptions: [
    { test: (p, { dots }) => Math.abs(p - dots.reduce((s, d) => s + d.m * Math.hypot(d.p[0], d.p[1]), 0)) < 1, hint: () => [note([0, -2.85], 'square the distance')] },
    { test: (p, { dots }) => p === dots.reduce((s, d) => s + d.m * d.p[0] ** 2, 0) || p === dots.reduce((s, d) => s + d.m * d.p[1] ** 2, 0), hint: () => [note([0, -2.85], 'r² = x² + y²')] },
    { test: (p, i) => p === i.dots.reduce((s, d) => s + d.p[0] ** 2 + d.p[1] ** 2, 0) && p !== izz(i), hint: () => [note([0, -2.85], 'times each mass')] },
  ],
});

// Move one mass along an axis: which entries of I change?
const ENT = ['xx', 'yy', 'zz', 'xy', 'xz', 'yz'] as const;
type Ent = (typeof ENT)[number];
const AXN = ['x', 'y', 'z'];
interface MoveI { p: V3; ax: 0 | 1 | 2; ents: Ent[] }
const entChanges = (e: Ent, { p, ax }: MoveI) => {
  const a = AXN.indexOf(e[0]!), b = AXN.indexOf(e[1]!);
  if (a === b) return a !== ax;
  if (a !== ax && b !== ax) return false;
  return p[a === ax ? b : a] !== 0;
};
const moveTruth = (i: MoveI) => i.ents.flatMap((e, k) => (entChanges(e, i) ? [k] : []));
const entCard = (e: Ent): Scene2 => {
  const a = AXN.indexOf(e[0]!), b = AXN.indexOf(e[1]!);
  return scene2([-0.6, -3.4, 3.6, 0.9], ...cellGrid(3, [0, 0], 1, (r, c) => (r === a && c === b) || (r === b && c === a), 'accent'), txt([1.5, 0.5], `I_${e}`, 18, 'accent'));
};
const moveEntries = defineProbe<MoveI, number[]>({
  id: 'dynamics.inertia-tensor/which-entries-change', concept: 'dynamics.inertia-tensor', pattern: 'pick-picture', prompt: 'Pick every entry of I that changes.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p: V3 = [r.pick([0, 1]), r.pick([0, 1]), r.pick([0, 1])], ax = r.int(0, 2) as 0 | 1 | 2;
      const ents = r.shuffle([...ENT]).slice(0, 4), i = { p, ax, ents };
      const t = moveTruth(i);
      if (t.length >= 1 && t.length <= 3) return i;
    }
  },
  scene: ({ p, ax }) => {
    const q: V3 = [p[0] + (ax === 0 ? 1 : 0), p[1] + (ax === 1 ? 1 : 0), p[2] + (ax === 2 ? 1 : 0)];
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: homog(rotZ(0), [0, 0, 0]), len: 1.6, role: 'fixed', label: 'O' },
      { k: 'text3', at: [1.8, 0, 0], text: 'x', size: 15 }, { k: 'text3', at: [0, 1.8, 0], text: 'y', size: 15 }, { k: 'text3', at: [0, 0, 1.8], text: 'z', size: 15 },
      { k: 'sphere3', c: p, r: 0.12, role: 'given' }, { k: 'sphere3', c: q, r: 0.12, role: 'accent', opacity: 0.5 },
      { k: 'arrow3', from: p, to: q, role: 'accent', label: `moved +1 in ${AXN[ax]}` },
      { k: 'text3', at: [p[0], p[1], p[2] - 0.35], text: `m at (${p.join(', ')})` },
      { k: 'segment3', a: [p[0], p[1], 0], b: p, role: 'fixed', dash: true },
    ], { distance: 7, target: [0.6, 0.6, 0.6] });
  },
  widget: (i) => ({ k: 'pick', options: i.ents.map(entCard) }),
  truth: moveTruth,
  reveal: (i) => [{ k: 'text3', at: [1.2, 1.2, 2.2], text: `changed: ${moveTruth(i).map((k) => `I_${i.ents[k]}`).join(', ')}`, role: 'truth' }],
  hints: ({ p, ax }) => [
    [ring3(p, 0.3)],
    [note3([-0.6, -0.6, 2.2], 'I_xx = m(y² + z²)')],
    [note3([-0.6, -0.6, 1.8], 'I_xy = −m x y')],
    [note3([-0.6, -0.6, 1.4], `I_${AXN[ax]}${AXN[ax]}: no ${AXN[ax]}, same`)],
  ],
  misconceptions: [
    { test: (pk, i) => pk.some((k) => i.ents[k] === `${AXN[i.ax]}${AXN[i.ax]}`), hint: (i) => [note3([-0.6, -0.6, 2.6], `I_${AXN[i.ax]}${AXN[i.ax]} has no ${AXN[i.ax]}`)] },
    { test: (pk, i) => pk.some((k) => i.ents[k]![0] !== i.ents[k]![1] && !entChanges(i.ents[k]!, i)), hint: () => [note3([-0.6, -0.6, 2.6], 'a zero factor stays')] },
  ],
});

// Angular momentum L = I ω is generally not parallel to ω.
interface LwI { a: number; b: number; d: number; w: V2 }
const lwL = ({ a, b, d, w }: LwI): V2 => [a * w[0] + b * w[1], b * w[0] + d * w[1]];
const pw = (v: number) => (v < 0 ? `(${v})` : `${v}`);
const lwArrow = defineProbe<LwI, V2>({
  id: 'dynamics.inertia-tensor/angular-momentum', concept: 'dynamics.inertia-tensor', pattern: 'place-vector', prompt: 'Draw the angular momentum L = Iω.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: LwI = { a: r.int(1, 3), b: r.sign(), d: r.int(1, 3), w: [r.int(-2, 2), r.int(-2, 2)] };
      const L = lwL(i), wn = Math.hypot(i.w[0], i.w[1]);
      if (i.a * i.d < 2 || wn < 1 || wn > 2.3 || Math.max(Math.abs(L[0]), Math.abs(L[1])) > 4.5 || Math.abs(cross2(L, i.w)) / (Math.hypot(L[0], L[1]) * wn) < 0.25) continue;
      if (Math.hypot(L[0] + 3, L[1] + 3) < 0.6) continue;
      return i;
    }
  },
  scene: (i) => scene2([-5.6, -4.8, 7.4, 4.8], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    arr([0, 0], i.w, 'accent', 3, 'ω'), txt([5.05, 3.0], 'I =', 20),
    { k: 'matrix', at: [5.9, 3.5], rows: [[i.a, i.b], [i.b, i.d]], cell: 34 }, txt([6.4, 1.9], 'in-plane block', 13, 'fixed')),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-3, -3], snap: 0.5 }),
  truth: lwL,
  tolerance: 0.2,
  reveal: (i) => {
    const c1: V2 = [i.a * i.w[0], i.b * i.w[0]], L = lwL(i), k = 4.6 / Math.hypot(i.w[0], i.w[1]);
    return [seg([-k * i.w[0], -k * i.w[1]], [k * i.w[0], k * i.w[1]], 'fixed', 1.2, { dash: true, opacity: 0.6 }),
      ...(i.w[0] ? [arr([0, 0], c1, 'truth', 2, undefined, { dash: true })] : []), ...(i.w[1] ? [arr(c1, L, 'truth', 2, undefined, { dash: true })] : []),
      truthArrow([0, 0], L, 'L = Iω')];
  },
  hints: (i) => {
    const c1: V2 = [i.a * i.w[0], i.b * i.w[0]], L = lwL(i);
    return [
      [box([6.4, 3.0], 1.9, 1.5)],
      [note([6.4, 1.2], 'L = I ω', 16)],
      [...(i.w[0] ? [arr([0, 0], c1, 'hint', 3, 'ω_x·col 1')] : []), ...(i.w[1] ? [arr(c1, L, 'hint', 3, 'ω_y·col 2')] : [])],
      [note([6.4, 0.5], `L_x = ${pw(i.a)}·${pw(i.w[0])} + ${pw(i.b)}·${pw(i.w[1])}`, 13), note([6.4, -0.1], `L_y = ${pw(i.b)}·${pw(i.w[0])} + ${pw(i.d)}·${pw(i.w[1])}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(cross2(p, i.w)) < 0.3 && Math.hypot(p[0], p[1]) > 0.3, hint: () => [note([0, -4.3], 'off-diagonals tilt L away')] },
    { test: (p, i) => Math.hypot(p[0] - i.a * i.w[0], p[1] - i.d * i.w[1]) < 0.3, hint: () => [note([0, -4.3], 'include the off-diagonal entries')] },
  ],
});
// Spin a plate of point masses about an in-plane axis ω: T = ½ωᵀIω = ½Σ m‖ω × r‖², so I_xy counts.
interface SenI { dots: { p: V2; m: 1 | 2 }[]; w: V2 }
const senIt = ({ dots }: SenI) => ({
  xx: dots.reduce((s, d) => s + d.m * d.p[1] ** 2, 0), yy: dots.reduce((s, d) => s + d.m * d.p[0] ** 2, 0),
  zz: dots.reduce((s, d) => s + d.m * (d.p[0] ** 2 + d.p[1] ** 2), 0), xy: -dots.reduce((s, d) => s + d.m * d.p[0] * d.p[1], 0),
});
const senV = (w: V2, p: V2) => Math.abs(w[0] * p[1] - w[1] * p[0]);   // |ω × r|, straight out of the plate
const senT = (i: SenI) => 0.5 * i.dots.reduce((s, d) => s + d.m * senV(i.w, d.p) ** 2, 0);
/** ½ωᵀIω with the I_xy pair weighted by k (k = 2 is right; 0 drops it, 1 counts it once, −2 flips its sign). */
const senQ = (i: SenI, k: number) => { const I = senIt(i), [a, b] = i.w; return 0.5 * (I.xx * a * a + k * I.xy * a * b + I.yy * b * b); };
const senRows = (i: SenI) => { const I = senIt(i); return [[I.xx, I.xy, 0], [I.xy, I.yy, 0], [0, 0, I.zz]]; };
const SEN_M: V2 = [4.5, 2.6], SEN_NOTE: V2 = [2.0, -3.1];
const senAxis = (w: V2, role: Role): El2 => { const L = 2.9 / Math.hypot(w[0], w[1]); return seg([-L * w[0], -L * w[1]], [L * w[0], L * w[1]], role, 2, { dash: true }); };
const spinEnergy = defineProbe<SenI, number>({
  id: 'dynamics.inertia-tensor/spin-energy', concept: 'dynamics.inertia-tensor', pattern: 'set-value', prompt: 'Set the plate’s spin energy.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const cells = r.shuffle([-2, -1, 1, 2].flatMap((x) => [-2, -1, 0, 1, 2].map((y): V2 => [x, y])));
      const i: SenI = { dots: cells.slice(0, r.pick([2, 3])).map((p) => ({ p, m: r.pick([1, 2] as const) })), w: r.pick([[1, 1], [1, -1], [2, 1], [1, 2]] as V2[]) };
      const T = senT(i);
      if (senIt(i).xy !== 0 && T >= 1 && T <= 20 && [senQ(i, 0), 2 * T, senQ(i, 1), senQ(i, -2)].every((v) => Math.abs(v - T) > 0.6)) return i;
    }
  },
  scene: (i) => scene2([-3.6, -3.5, 7.8, 3.3], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    rect(-2.6, -2.6, 2.6, 2.6, 'fixed', true, 1, { opacity: 0.4 }),
    ...i.dots.flatMap((d): El2[] => [circ(d.p, d.m === 2 ? 0.24 : 0.16, 'given', { fill: true }), txt([d.p[0] + 0.4, d.p[1] + 0.32], `${d.m} kg`, 13)]),
    arr([0, 0], i.w, 'accent', 3.5, 'ω'),
    txt([SEN_M[0] - 0.5, SEN_M[1] - 0.45], 'I =', 18), { k: 'matrix', at: SEN_M, rows: senRows(i), cell: 30 },
    txt([5.6, 0.7], `ω = (${i.w[0]}, ${i.w[1]}, 0)`, 15, 'accent'), txt([5.6, 0.1], 'light plate', 13, 'fixed'), txt([5.6, -0.4], 'top view', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'slider' }),
  truth: senT,
  reveal: (i) => [senAxis(i.w, 'truth'), ...i.dots.map((d) => truthText([d.p[0] + 0.4, d.p[1] - 0.34], `v = ${senV(i.w, d.p)}`, 12)),
    truthText(SEN_NOTE, `T = ½(${i.dots.map((d) => `${d.m}·${senV(i.w, d.p) ** 2}`).join(' + ')}) = ${n(senT(i))}`, 15)],
  hints: (i) => [
    [box([SEN_M[0] + 0.7, SEN_M[1] - 0.45], 1.7, 1.15)],
    [note([5.6, -1.1], 'T = ½ωᵀIω', 15)],
    [senAxis(i.w, 'hint'), note([5.6, -1.8], 'v = |ω × r|', 14)],
    i.dots.map((d) => note([d.p[0] + 0.4, d.p[1] - 0.34], `v = ${senV(i.w, d.p)}`, 12)),
  ],
  misconceptions: [
    { test: (p, i) => near(p, senQ(i, 0), 0.26), hint: () => [note(SEN_NOTE, 'products of inertia count')] },
    { test: (p, i) => near(p, 2 * senT(i), 0.26), hint: () => [note(SEN_NOTE, 'keep the ½')] },
    { test: (p, i) => near(p, senQ(i, 1), 0.26), hint: () => [note(SEN_NOTE, 'I_xy appears twice')] },
    { test: (p, i) => near(p, senQ(i, -2), 0.26), hint: () => [note(SEN_NOTE, 'I_xy = −Σ m x y')] },
  ],
});

// One mass m at r: I = −m r̂², so the diagonal holds m(y² + z²), … and the off-diagonals −m x y, ….
type HatK = 'ok' | 'neg' | 'outer' | 'diag';
interface HatI { r: V3; m: 1 | 2; kinds: HatK[]; answer: number }
const hatRows = (k: HatK, { r, m }: { r: V3; m: number }): number[][] => {
  const [x, y, z] = r;
  if (k === 'outer') return r.map((a) => r.map((b) => m * a * b));
  const I = [[y * y + z * z, -x * y, -x * z], [-x * y, x * x + z * z, -y * z], [-x * z, -y * z, x * x + y * y]];
  return I.map((row, a) => row.map((v, b) => (k === 'neg' ? -m * v : k === 'diag' && a !== b ? 0 : m * v)));
};
const hatCard = (rows: number[][]): Scene2 => scene2([-2.4, -1.7, 2.4, 1.7], { k: 'matrix', at: [-1.3, 0.95], rows, cell: 30 });
const HAT_T: V3 = [-0.8, -0.8, 2.8];
const hatAt = (k: number): V3 => [HAT_T[0], HAT_T[1], HAT_T[2] - 0.4 * k];
const HAT_NOTE: Record<Exclude<HatK, 'ok'>, string> = { neg: 'diagonal entries are positive', outer: 'I_xx uses y and z', diag: 'off-diagonals: −m x y' };
const hatSquared = defineProbe<HatI, number>({
  id: 'dynamics.inertia-tensor/hat-squared', concept: 'dynamics.inertia-tensor', pattern: 'pick-picture', prompt: 'Which matrix is I for this mass?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const v: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 2)];
      if (v.filter((x) => x !== 0).length < 2) continue;
      const { options, answer } = shuffled<HatK>(r, 'ok', ['neg', 'outer', 'diag']);
      return { r: v, m: r.pick([1, 2] as const), kinds: options, answer };
    }
  },
  scene: (i) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'frame3', g: homog(rotZ(0), [0, 0, 0]), len: 1.4, role: 'fixed', label: 'O' },
    { k: 'text3', at: [1.6, 0, 0], text: 'x', size: 15 }, { k: 'text3', at: [0, 1.6, 0], text: 'y', size: 15 }, { k: 'text3', at: [0, 0, 1.6], text: 'z', size: 15 },
    { k: 'sphere3', c: i.r, r: 0.14, role: 'given' },
    ...(i.r[2] ? [{ k: 'segment3', a: [i.r[0], i.r[1], 0], b: i.r, role: 'fixed', dash: true } as El3] : []),
    { k: 'path3', pts: [[i.r[0], 0, 0], [i.r[0], i.r[1], 0], [0, i.r[1], 0]], role: 'fixed', width: 1.5 },
    { k: 'arrow3', from: [0, 0, 0], to: i.r, role: 'accent', label: 'r' },
    { k: 'text3', at: [i.r[0], i.r[1], i.r[2] + 0.45], text: `${i.m} kg at (${i.r.map(n).join(', ')})`, size: 14 },
  ], { distance: 7, target: [0, 0, 0.6] }),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => hatCard(hatRows(k, i))) }),
  truth: (i) => i.answer,
  reveal: (i) => [{ k: 'text3', at: hatAt(0), text: 'I = −m r̂²', role: 'truth', size: 16 },
    { k: 'text3', at: hatAt(1), text: `I_xx = m(y² + z²) = ${hatRows('ok', i)[0]![0]}`, role: 'truth', size: 15 },
    { k: 'text3', at: hatAt(2), text: `I_xy = −m x y = ${n(hatRows('ok', i)[0]![1]!)}`, role: 'truth', size: 15 }],
  hints: (i) => {
    const [x, y, z] = i.r.map(n);
    const neg = (v: number) => n(-v);
    return [
      [ring3(i.r, 0.3)],
      [note3(hatAt(0), 'I = −m r̂²')],
      [note3(hatAt(1), `r̂ = [0 ${neg(i.r[2])} ${y}; ${z} 0 ${neg(i.r[0])}; ${neg(i.r[1])} ${x} 0]`)],
      [note3(hatAt(2), `I_xx = m(y² + z²) = ${hatRows('ok', i)[0]![0]}`)],
    ];
  },
  misconceptions: (['neg', 'outer', 'diag'] as const).map((k) => ({
    test: (p: number, i: HatI) => i.kinds[p] === k, hint: () => [note3([HAT_T[0], HAT_T[1], HAT_T[2] + 0.45], HAT_NOTE[k])],
  })),
});
probes.push(izzDots, moveEntries, lwArrow, spinEnergy, hatSquared);

// ═════════════════════════ dynamics.principal-axes ═════════════════════════
// A symmetric plate (rectangle, T or ellipse) is tilted; principal axes run along its symmetry lines through the COM.
type PShape = 'rect' | 'tee' | 'ellipse';
const PSHAPE: Record<PShape, { pts: V2[]; com: V2 }> = {
  rect: { pts: [[-2, -0.9], [2, -0.9], [2, 0.9], [-2, 0.9]], com: [0, 0] },
  tee: { pts: [[-0.4, -1.8], [0.4, -1.8], [0.4, 0.6], [1.8, 0.6], [1.8, 1.4], [-1.8, 1.4], [-1.8, 0.6], [-0.4, 0.6]], com: [0, (0.8 * 2.4 * -0.6 + 3.6 * 0.8 * 1.0) / (0.8 * 2.4 + 3.6 * 0.8)] },
  ellipse: { pts: xsOf(0, 2 * PI, 41).slice(0, 40).map((a): V2 => [2.1 * Math.cos(a), 1.0 * Math.sin(a)]), com: [0, 0] },
};
interface PaI { s: PShape; al: number; c: V2 }
const paCom = ({ s, al, c }: PaI): V2 => { const q = PSHAPE[s].com, ca = Math.cos(al * DEG), sa = Math.sin(al * DEG); return [c[0] + ca * q[0] - sa * q[1], c[1] + sa * q[0] + ca * q[1]]; };
const quarterErr = (p: number, a: number) => { const d = (((p - a) % (PI / 2)) + PI / 2) % (PI / 2); return Math.min(d, PI / 2 - d); };
const paFrame = defineProbe<PaI, { t: number; x: number; y: number }>({
  id: 'dynamics.principal-axes/diagonal-frame', concept: 'dynamics.principal-axes', pattern: 'place-frame', prompt: 'Place a frame that makes I diagonal.', difficulty: 3,
  generate: (r) => ({ s: r.pick(['rect', 'tee', 'ellipse'] as const), al: r.pick([25, 35, 55, 65, 115, 125, 145, 155]), c: [r.pick([-0.5, 0, 0.5, 1]), r.pick([-0.5, 0, 0.5])] }),
  scene: (i) => scene2([-5.5, -3.6, 5.5, 3.6], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'body', pose: { t: i.al * DEG, x: i.c[0], y: i.c[1] }, shape: PSHAPE[i.s].pts, role: 'given' }, txt([-4, 3.2], 'uniform plate', 14, 'fixed')),
  widget: () => ({ k: 'frame', start: { t: 0, x: -4, y: -2.6 }, snap: { pos: 0.1, ang: 5 * DEG } }),
  truth: (i) => ({ t: i.al * DEG, ...{ x: paCom(i)[0], y: paCom(i)[1] } }),
  judge: (p, i) => { const c = paCom(i), ep = Math.hypot(p.x - c[0], p.y - c[1]), ea = quarterErr(p.t, i.al * DEG); return { ok: ep <= 0.3 && ea <= 8 * DEG, err: ep / 0.3 + ea / (8 * DEG) }; },
  reveal: (i) => [{ k: 'frame', pose: { t: i.al * DEG, x: paCom(i)[0], y: paCom(i)[1] }, role: 'truth', len: 1.6, label: 'principal' }],
  hints: (i) => {
    const c = paCom(i), a = i.al * DEG + PI / 2;
    return [
      [ring(i.c, 2.3)],
      [note([3.8, 3.2], 'axes along symmetry', 14)],
      [seg(polar(c, 2.8, a + PI), polar(c, 2.8, a), 'hint', 2.5, { dash: true })],
      [mark(c, 'COM')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.s === 'tee' && quarterErr(p.t, i.al * DEG) <= 8 * DEG && Math.hypot(p.x - i.c[0], p.y - i.c[1]) < 0.3 && Math.hypot(p.x - paCom(i)[0], p.y - paCom(i)[1]) > 0.3, hint: () => [note([0, -3.2], 'origin at the COM')] },
    { test: (p) => quarterErr(p.t, 0) < 5 * DEG, hint: () => [note([0, -3.2], 'turn with the body')] },
  ],
});

// Spin an L-plate about an in-plane axis through its COM: L ∥ ω only on principal axes.
interface LbI { W: number; H: number; flip: 1 | -1; cands: number[] }
function lbGeom({ W, H, flip }: { W: number; H: number; flip: 1 | -1 }) {
  const rs = [[0, 0, 1, H], [1, 0, W, 1]].map(([a, b, c, d]) => [Math.min(flip * a!, flip * c!), b!, Math.max(flip * a!, flip * c!), d!]);
  const A = rs.reduce((s, q) => s + ra(q), 0), cx = rs.reduce((s, q) => s + ra(q) * rc(q)[0], 0) / A, cy = rs.reduce((s, q) => s + ra(q) * rc(q)[1], 0) / A;
  let Sxx = 0, Syy = 0, Sxy = 0;
  for (const q of rs) {
    const w = q[2]! - q[0]!, h = q[3]! - q[1]!, a = w * h, [mx, my] = rc(q);
    Sxx += a * (w * w / 12 + (mx - cx) ** 2); Syy += a * (h * h / 12 + (my - cy) ** 2); Sxy += a * (mx - cx) * (my - cy);
  }
  const J = [[Syy, -Sxy], [-Sxy, Sxx]], e = symEig(J), angs = [0, 1].map((k) => Math.atan2(e.vectors[1]![k]!, e.vectors[0]![k]!));
  const outline: V2[] = [[0, 0], [W, 0], [W, 1], [1, 1], [1, H], [0, H]].map(([x, y]): V2 => [flip * x! - cx, y! - cy]);
  return { outline, angs };
}
const lineD = (a: number, b: number) => { const d = (((a - b) % PI) + PI) % PI; return Math.min(d, PI - d); };
const lbTruth = (i: LbI) => { const { angs } = lbGeom(i); return i.cands.flatMap((c, k) => (angs.some((a) => lineD(a, c * DEG) < 3 * DEG) ? [k] : [])); };
const lbCard = (i: LbI, c: number): Scene2 => {
  const { outline } = lbGeom(i), u = polar([0, 0], 1, c * DEG);
  return scene2([-3.4, -3.2, 3.4, 3.2], poly(outline, 'given', 2, { closed: true, fill: true }), pt([0, 0], 'given', 4),
    seg([-3.2 * u[0], -3.2 * u[1]], [3.2 * u[0], 3.2 * u[1]], 'accent', 2.5));
};
const lbPick = defineProbe<LbI, number[]>({
  id: 'dynamics.principal-axes/l-plate-axes', concept: 'dynamics.principal-axes', pattern: 'pick-picture', prompt: 'Pick every spin axis with L ∥ ω.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const W = r.pick([3, 4]), H = r.pick([3, 4, 5]), flip = r.sign(), { angs } = lbGeom({ W, H, flip });
      const eig = angs.map((a) => Math.round((((a / DEG) % 180) + 180) % 180));
      const dis = [0, 90, 45, 135, 20, 160].filter((c) => eig.every((e) => lineD(e * DEG, c * DEG) > 12 * DEG));
      const nE = r.pick([1, 2]), cands = r.shuffle([...r.shuffle([...eig]).slice(0, nE), ...r.shuffle(dis).slice(0, 4 - nE)]);
      if (cands.length === 4) return { W, H, flip, cands };
    }
  },
  scene: (i) => {
    const { outline } = lbGeom(i);
    return scene2([-5.6, -3.4, 5.6, 3.4], poly(outline.map((p): V2 => [p[0] * 1.0, p[1] * 1.0]), 'given', 2.5, { closed: true, fill: true }), pt([0, 0], 'given', 6, 'COM'),
      txt([3.9, 2.9], 'uniform L-plate', 15, 'fixed'), txt([3.9, 2.2], 'planar spin', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'pick', options: i.cands.map((c) => lbCard(i, c)) }),
  truth: lbTruth,
  reveal: (i) => lbGeom(i).angs.map((a) => seg(polar([0, 0], 3.2, a + PI), polar([0, 0], 3.2, a), 'truth', 2.5)),
  hints: () => [
    [ring([0, 0], 0.45)],
    [note([3.9, 1.3], 'need I u = λ u', 15)],
    [note([3.9, 0.5], 'I_xy ≠ 0: edges fail', 14)],
    [note([3.9, -0.3], 'tan 2α = 2∫xy / ∫(x² − y²)', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => i.cands[k] === 0 || i.cands[k] === 90), hint: () => [note([0, -3.1], 'edges are not principal here')] },
    { test: (p, i) => lbTruth(i).length === 2 && p.filter((k) => lbTruth(i).includes(k)).length === 1, hint: () => [note([0, -3.1], 'both principal axes work')] },
  ],
});
probes.push(paFrame, lbPick);

// ═════════════════════════ dynamics.box-inertia ═════════════════════════
// Spin a box about the axis through its centre along x, y or z: the axis along the longest edge is easiest.
interface BoxAxI { d: V3; kinds: number[]; answer: number }
const BOXAX_C: V3 = [0, 0, 0];
const boxI = (d: V3, ax: number) => d.reduce((s, x, k) => (k === ax ? s : s + x * x), 0) / 12;
function boxAxisEls(d: V3, ax: number | null, role: Role = 'accent', s = 1): El2[] {
  const h: V3 = [d[0] / 2 * s, d[1] / 2 * s, d[2] / 2 * s], out = obBox(BOXAX_C, h, 'given');
  if (ax !== null) {
    const e = [0, 0, 0]; e[ax] = h[ax]! + (ax === 1 ? 2.2 : 0.9) * s;
    const a = ob(e.map((x) => -x)), b = ob(e);
    out.push(seg(a, b, role, 3), pt(ob([0, 0, 0]), role, 5));
  }
  return out;
}
const boxAxis = defineProbe<BoxAxI, number>({
  id: 'dynamics.box-inertia/smallest-axis', concept: 'dynamics.box-inertia', pattern: 'pick-picture', prompt: 'Spin axis with the smallest I?', difficulty: 2,
  generate: (r) => {
    const d = r.shuffle([0.8, 1.6, 2.6]) as unknown as V3, order = [0, 1, 2].sort((a, b) => boxI(d, a) - boxI(d, b));
    const { options, answer } = shuffled<number>(r, order[0]!, [order[1]!, order[2]!]);
    return { d, kinds: options, answer };
  },
  scene: ({ d }) => {
    const h: V3 = [d[0] / 2, d[1] / 2, d[2] / 2], lab = (p: V3, s: string) => txt(ob(p), s, 15);
    return scene2([-4.6, -2.6, 4.6, 2.9], ...boxAxisEls(d, null),
      lab([0, -h[1], -h[2] - 0.35], `${d[0]} m`), lab([h[0] + 0.3, 0, -h[2] - 0.15], `${d[1]} m`), lab([-h[0] - 0.55, -h[1], 0], `${d[2]} m`),
      txt([3.2, 2.4], 'solid box', 14, 'fixed'), txt([3.2, 1.8], 'centre axes', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((ax) => scene2([-2.4, -2.1, 2.4, 2.1], ...boxAxisEls(i.d, ax, 'accent', 0.95))) }),
  truth: (i) => i.answer,
  reveal: (i) => [...boxAxisEls(i.d, i.kinds[i.answer]!, 'truth').slice(-2), truthText([0, -2.25], `I = m(${i.d.filter((_, k) => k !== i.kinds[i.answer]).map((x) => `${x}²`).join(' + ')})/12`, 17),
    ...i.kinds.map((ax, k) => (k === i.answer ? truthText : (at: V2, s: string, size: number) => txt(at, s, size, 'given'))([3.4, 1.0 - 0.6 * k], `${LET[k]}: I = ${n(boxI(i.d, ax))}·m`, 15))],
  hints: (i) => {
    const big = i.kinds[i.answer]!;
    return [
      [ring(ob([0, 0, 0]), 0.5)],
      [note([0, -2.25], 'distance from axis', 15)],
      [note([3.2, 1.0], 'I_x ∝ y² + z²', 14)],
      [note([3.2, 0.3], `long edge: ${i.d[big]} m`, 14)],
    ];
  },
  misconceptions: optMis<BoxAxI>(3, (i, k) => (boxI(i.d, i.kinds[k]!) === Math.max(...[0, 1, 2].map((a) => boxI(i.d, a))) ? 'max' : 'mid'), {
    max: () => [note([0, -2.25], 'that axis is the hardest')],
    mid: () => [note([0, -2.25], 'longer edge leaves more out')],
  }),
});

// Double the width, keep the mass: the factor on I_zz.
interface DwI { w: number; h: number }
const dwRatio = ({ w, h }: DwI) => (4 * w * w + h * h) / (w * w + h * h);
const dwPlate = (x0: number, w: number, h: number, role: Role, ex: Ex = {}): El2[] =>
  [rect(x0 - w / 2, -h / 2, x0 + w / 2, h / 2, role, true, 2, ex), circ([x0, 0], 0.13, 'accent'), pt([x0, 0], 'accent', 3)];
const dwProbe = defineProbe<DwI, number>({
  id: 'dynamics.box-inertia/double-width', concept: 'dynamics.box-inertia', pattern: 'set-value', prompt: 'Same mass, twice as wide: I_zz grows ×?', difficulty: 3,
  generate: (r) => r.pick([[1, 1], [1, 2], [2, 1], [1, 3], [3, 1], [2, 3], [3, 2]] as const).reduce((o, v, k) => ({ ...o, [k ? 'h' : 'w']: v * 0.5 }), {} as DwI),
  scene: ({ w, h }) => {
    const L = -2.6, R = 3.2;
    return scene2([-5.8, -2.6, 7.6, 2.6], ...dwPlate(L, w, h, 'given'), ...dwPlate(R, 2 * w, h, 'given', { opacity: 0.55 }),
      txt([L, -h / 2 - 0.35], `w = ${n(w)}`, 14), txt([L - w / 2 - 0.65, 0], `h = ${n(h)}`, 14), txt([R, -h / 2 - 0.35], `2w = ${n(2 * w)}`, 14),
      arr([L + w / 2 + 0.3, 0.9], [R - w - 0.3, 0.9], 'fixed', 1.8), txt([(L + R) / 2 + 0.3, 1.3], 'same mass', 14, 'fixed'),
      txt([L, 0.45], 'z', 13, 'accent'));
  },
  widget: () => ({ k: 'value', min: 1, max: 4, step: 0.05, start: 1, display: 'slider' }),
  truth: dwRatio,
  tolerance: 0.06,
  reveal: (i) => [truthText([0.4, -2.2], `×(4w² + h²)/(w² + h²) = ${n(dwRatio(i))}`, 17)],
  hints: ({ w, h }) => [
    [ring([-2.6, 0], 0.4)],
    [note([0.4, -2.2], 'I_zz = m(w² + h²)/12', 15)],
    [note([0.4, 2.2], 'only w² grows ×4', 15)],
    [note([5.6, 2.2], `${n(4 * w * w + h * h)} vs ${n(w * w + h * h)}`, 14)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p - 4) < 0.1, hint: () => [note([0.4, -2.2], 'h² does not grow')] },
    { test: (p) => Math.abs(p - 2) < 0.1, hint: () => [note([0.4, -2.2], 'width enters squared')] },
  ],
});

// Sketch I_zz as the plate gets longer: fixed mass (≈ l²) or fixed density (≈ l³).
interface SzI { w: 1 | 2; dense: boolean }
const SZ_Y = 6 / 28;
const szI = ({ w, dense }: SzI, l: number) => (dense ? (l * (l * l + w * w)) / 3 : l * l + w * w);
const szTruth = (i: SzI) => xsOf(3, 12, 19).map((x) => SZ_Y * szI(i, x / 3));
const szProbe = defineProbe<SzI, number[]>({
  id: 'dynamics.box-inertia/sketch-izz', concept: 'dynamics.box-inertia', pattern: 'sketch-curve', prompt: 'Sketch I_zz as the length l grows.', difficulty: 3,
  generate: (r) => ({ w: r.pick([1, 2] as const), dense: r() < 0.5 }),
  scene: (i) => {
    const ox = 15.6, oy = 2.6;
    return scene2([-1.6, -1.3, 20.2, 7.6],
      ...axes(12, 0, 0, 6.6, 'l (m)', 'I_zz', [1, 2, 3, 4].map((l) => ({ at: 3 * l, label: String(l) })), [7, 14, 21, 28].map((v) => ({ at: v * SZ_Y, label: String(v) }))),
      rect(ox - 2.4, oy - i.w * 0.45, ox + 2.4, oy + i.w * 0.45, 'given'), circ([ox, oy], 0.12, 'accent'), pt([ox, oy], 'accent', 3),
      arr([ox - 2.4, oy + i.w * 0.45 + 0.45], [ox + 2.6, oy + i.w * 0.45 + 0.45], 'accent', 2, 'l'), txt([ox + 3.1, oy], `w = ${i.w}`, 14),
      txt([ox, oy - i.w * 0.45 - 0.6], i.dense ? 'm = 4l kg' : 'm = 12 kg', 16), txt([ox, 6.7], 'top view', 13, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: 3, to: 12, samples: 19, yMin: 0, yMax: 6.4 }),
  truth: szTruth,
  judge: sketchJudge(szTruth, 0.4),
  reveal: (i) => [curve((x) => SZ_Y * szI(i, x / 3), 3, 12, 'truth', 3.5), truthText([6, 6.4], i.dense ? 'I = l(l² + w²)/3' : 'I = l² + w²', 16)],
  hints: (i) => [
    [ring([15.6, 2.6], 0.5)],
    [note([15.6, 5.6], 'I = m(l² + w²)/12', 14)],
    [note([15.6, 4.9], i.dense ? 'mass grows with l' : 'mass stays fixed', 14)],
    [mark([3, SZ_Y * szI(i, 1)], `l = 1: ${n(szI(i, 1))}`), mark([12, SZ_Y * szI(i, 4)], `${n(szI(i, 4))}`)],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.3, hint: () => [note([6, 6.8], 'longer: mass moves out')] },
    { test: (p, i) => rms(p, szTruth({ ...i, dense: !i.dense })) < 0.35, hint: (i) => [note([6, 6.8], i.dense ? 'more length, more mass' : 'mass is held at 12')] },
  ],
});
probes.push(boxAxis, dwProbe, szProbe);

// ═════════════════════════ dynamics.solid-inertia ═════════════════════════
// Same mass, same width w, spin about the vertical symmetry axis: compare two solids.
type Solid = 'tube' | 'box' | 'cyl' | 'disk' | 'ball' | 'cone';
const SOLID_K: Record<Solid, number> = { tube: 1 / 4, box: 1 / 6, cyl: 1 / 8, disk: 1 / 8, ball: 1 / 10, cone: 3 / 40 };
function solidEls(s: Solid, c: V2, w: number, role: Role = 'given'): El2[] {
  const r = w / 2, H = s === 'disk' ? 0.35 * w : 1.3 * w, ell = (y: number, half = false) => poly(xsOf(half ? PI : 0, 2 * PI, 25).map((a): V2 => [c[0] + r * Math.cos(a), c[1] + y + 0.18 * w * Math.sin(a)]), role, 2, { closed: !half });
  const axis = seg([c[0], c[1] - 0.85 * w], [c[0], c[1] + 0.95 * w], 'accent', 2, { dash: true });
  if (s === 'ball') return [circ(c, r, role, { fill: true }), poly(xsOf(PI, 2 * PI, 25).map((a): V2 => [c[0] + r * Math.cos(a), c[1] + 0.25 * r * Math.sin(a)]), role, 1.2), axis];
  if (s === 'box') return [...obBox([c[0] - 0.2 * w, 0.25 * w, c[1] - 0.05 * w], [r * 0.82, r * 0.82, H / 2]).map((e) => tr(e, 0, 0, 1)), axis];
  if (s === 'cone') return [poly([[c[0] - r, c[1] - H / 2], [c[0], c[1] + H / 2], [c[0] + r, c[1] - H / 2]], role, 2, { fill: true }), ell(-H / 2, true), axis];
  return [rect(c[0] - r, c[1] - H / 2, c[0] + r, c[1] + H / 2, role, s !== 'tube', 2), ell(H / 2), ell(-H / 2, true), ...(s === 'tube' ? [txt([c[0], c[1]], 'thin wall', 12, 'fixed')] : []), axis];
}
const SOLID_N: Record<Solid, string> = { tube: 'thin tube', box: 'square box', cyl: 'cylinder', disk: 'disk', ball: 'ball', cone: 'cone' };
interface CmpI { a: Solid; b: Solid; kinds: ('gt' | 'lt' | 'eq')[]; answer: number }
const cmpRel = ({ a, b }: { a: Solid; b: Solid }) => (Math.abs(SOLID_K[a] - SOLID_K[b]) < 1e-9 ? 'eq' : SOLID_K[a] > SOLID_K[b] ? 'gt' : 'lt');
const CMP_TXT = { gt: 'I_A > I_B', lt: 'I_A < I_B', eq: 'I_A = I_B' } as const;
const cmpProbe = defineProbe<CmpI, number>({
  id: 'dynamics.solid-inertia/compare', concept: 'dynamics.solid-inertia', pattern: 'pick-picture', prompt: 'Same mass and width: which spins harder?', difficulty: 3,
  generate: (r) => {
    const all = Object.keys(SOLID_K) as Solid[];
    const [a, b] = r() < 0.3 ? r.shuffle(['cyl', 'disk'] as Solid[]) : r.shuffle(r.shuffle(all.filter((s) => s !== 'disk')).slice(0, 2));
    const rel = cmpRel({ a: a!, b: b! }), { options, answer } = shuffled(r, rel, (['gt', 'lt', 'eq'] as const).filter((k) => k !== rel));
    return { a: a!, b: b!, kinds: options, answer };
  },
  scene: ({ a, b }) => scene2([-5.2, -3.0, 5.2, 3.0], ...solidEls(a, [-2.4, 0], 2), ...solidEls(b, [2.4, 0], 2),
    txt([-2.4, -2.6], `A: ${SOLID_N[a]}`, 15), txt([2.4, -2.6], `B: ${SOLID_N[b]}`, 15), txt([0, 2.6], 'same m, w', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2([-2, -1, 2, 1], txt([0, 0], CMP_TXT[k], 24))) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([-2.4, 2.15], `${n(SOLID_K[i.a] * 40)}/40 m w²`, 15), truthText([2.4, 2.15], `${n(SOLID_K[i.b] * 40)}/40 m w²`, 15),
    ...([[i.a, -2.4], [i.b, 2.4]] as [Solid, number][]).flatMap(([s, x]) => {
      const k = 2 * Math.sqrt(SOLID_K[s]);
      return [poly(xsOf(0, 2 * PI, 41).map((a): V2 => [x + k * Math.cos(a), 0.36 * k * Math.sin(a)]), 'truth', 2, { dash: true }), arr([x, 0], [x + k, 0], 'truth', 3, `k = ${n(k)}`)];
    }),
    truthText([0, -1.7], 'k: ring with same I', 13)],
  hints: (i) => [
    [ring([-2.4, 0], 1.3), ring([2.4, 0], 1.3)],
    [note([0, 2.6], 'distance from axis', 14)],
    [note([0, -1.7], 'height: along axis', 14)],
    [note([-2.4, 2.15], `I_A = ${n(SOLID_K[i.a] * 40)}/40 m w²`, 13)],
  ],
  misconceptions: optMis<CmpI>(3, (i, k) => (i.kinds[k] === 'eq' ? 'eq' : cmpRel(i) === 'eq' ? 'tall' : 'order'), {
    eq: () => [note([0, -1.7], 'mass spreads differently')],
    tall: () => [note([0, -1.7], 'height does not count')],
    order: () => [note([0, -1.7], 'where does the mass sit?')],
  }),
});

// Cylinder, m = 12, radius r, height h: I about the symmetry axis (flat) or across the middle (3r² + h²).
interface ChI { r: 0.5 | 1 | 1.5; cross: boolean }
const CH_Y = 6 / 24;
const chI = ({ r, cross }: ChI, h: number) => (cross ? 3 * r * r + h * h : 6 * r * r);
const chTruth = (i: ChI) => xsOf(0, 12, 25).map((x) => CH_Y * chI(i, x / 3));
const chProbe = defineProbe<ChI, number[]>({
  id: 'dynamics.solid-inertia/sketch-cyl-height', concept: 'dynamics.solid-inertia', pattern: 'sketch-curve', prompt: 'Sketch I as the cylinder grows taller.', difficulty: 3,
  generate: (r) => ({ r: r.pick([0.5, 1, 1.5] as const), cross: r() < 0.6 }),
  scene: (i) => {
    const c: V2 = [16, 3], rr = i.r * 0.9, H = 3;
    return scene2([-1.6, -1.3, 20.4, 7.6],
      ...axes(12, 0, 0, 6.6, 'h (m)', 'I', [1, 2, 3, 4].map((h) => ({ at: 3 * h, label: String(h) })), [6, 12, 18, 24].map((v) => ({ at: v * CH_Y, label: String(v) }))),
      rect(c[0] - rr, c[1] - H / 2, c[0] + rr, c[1] + H / 2, 'given'), poly(xsOf(0, 2 * PI, 25).map((a): V2 => [c[0] + rr * Math.cos(a), c[1] + H / 2 + 0.25 * Math.sin(a)]), 'given', 2, { closed: true }),
      arr([c[0] + rr + 0.5, c[1] - H / 2], [c[0] + rr + 0.5, c[1] + H / 2 + 0.5], 'accent', 2, 'h'),
      i.cross ? seg([c[0] - rr - 1.1, c[1]], [c[0] + rr + 1.1, c[1]], 'accent', 2.5, { dash: true }) : seg([c[0], c[1] - H / 2 - 0.9], [c[0], c[1] + H / 2 + 1.0], 'accent', 2.5, { dash: true }),
      txt([c[0], c[1] - H / 2 - 1.1], `m = 12, r = ${n(i.r)}`, 14), txt([c[0], 6.9], i.cross ? 'axis across' : 'axis along', 14, 'accent'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6.4 }),
  truth: chTruth,
  judge: sketchJudge(chTruth, 0.35),
  reveal: (i) => [curve((x) => CH_Y * chI(i, x / 3), 0, 12, 'truth', 3.5), truthText([6, 6.5], i.cross ? 'I = 3r² + h²' : 'I = 6r²', 16)],
  hints: (i) => [
    [ring([16, 3], 0.6)],
    [note([16, 7.4], i.cross ? 'ends swing wide' : 'height along axis', 13)],
    [note([6, 7.2], i.cross ? 'I = m(3r² + h²)/12' : 'I = m r²/2', 14)],
    [mark([0, CH_Y * chI(i, 0)], `h = 0: ${n(chI(i, 0))}`)],
  ],
  misconceptions: [
    { test: (p, i) => !i.cross && std(p) > 0.4, hint: () => [note([6, 7.0], 'height runs along axis')] },
    { test: (p, i) => i.cross && std(p) < 0.3, hint: () => [note([6, 7.0], 'taller: ends swing wide')] },
  ],
});
probes.push(cmpProbe, chProbe);

// ═════════════════════════ dynamics.generalized-inertia-matrix ═════════════════════════
// KE = ½ Vᵀ M V with M = diag(m·1, I) in a principal frame at the COM and V = (v, ω): a moving part ½m‖v‖² plus a spin part ½ωᵀIω.
interface GkI { I: V3; m: 4 | 5; V: number[] }
const gkG = ({ I, m }: GkI) => [m, m, m, I[0], I[1], I[2]];
const gkPart = (i: GkI, ks: number[]) => 0.5 * ks.reduce((s, k) => s + gkG(i)[k]! * i.V[k]! ** 2, 0);
const gkKE = (i: GkI) => gkPart(i, [0, 1, 2, 3, 4, 5]);
const gkRows = (i: GkI) => gkG(i).map((g, r) => [0, 1, 2, 3, 4, 5].map((c) => (c === r ? g : 0)));
const GK_BODY: V3 = [4.3, 0, 1.4], GK_BAR_X = 5.8, GK_BAR_Y = -2.9, GK_BAR_S = 0.22;
/** A stacked energy bar: the move part below, the spin part on top. */
const gkBar = (mv: number, sp: number, role: Role): El2[] => [
  rect(GK_BAR_X - 0.3, GK_BAR_Y, GK_BAR_X + 0.3, GK_BAR_Y + GK_BAR_S * mv, role, true, 1.5),
  rect(GK_BAR_X - 0.3, GK_BAR_Y + GK_BAR_S * mv, GK_BAR_X + 0.3, GK_BAR_Y + GK_BAR_S * (mv + sp), role, true, 1.5, { opacity: 0.55 }),
];
const gkProbe = defineProbe<GkI, number>({
  id: 'dynamics.generalized-inertia-matrix/kinetic-energy', concept: 'dynamics.generalized-inertia-matrix', pattern: 'set-value', prompt: 'Set the kinetic energy ½VᵀMV.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const I: V3 = [r.int(1, 3), r.int(1, 3), r.int(1, 3)], m = r.pick([4, 5] as const), V = [0, 0, 0, 0, 0, 0];
      const ks = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, r.pick([2, 3]));
      if (!ks.some((k) => k < 3) || !ks.some((k) => k >= 3)) continue;
      for (const k of ks) V[k] = k < 3 ? r.pick([-1, 1]) : r.pick([-2, -1, 1, 2]);
      const i = { I, m, V }, ke = gkKE(i);
      if (ke >= 3 && ke <= 14) return i;
    }
  },
  scene: (i) => {
    const c = ob(GK_BODY), unit = (p: V2): V2 => { const L = Math.hypot(p[0], p[1]); return L > 0.01 ? [p[0] / L, p[1] / L] : [0, 0]; };
    const v = unit(ob(i.V.slice(0, 3))), w = unit(ob(i.V.slice(3, 6)));
    return scene2([-6.4, -3.4, 6.6, 3.4],
      txt([-5.0, 0], 'M =', 22), { k: 'matrix', at: [-4.4, 1.0], rows: gkRows(i), cell: 30 },
      txt([0.2, 0], 'V =', 22), { k: 'matrix', at: [0.8, 1.0], rows: i.V.map((x) => [x]), cell: 30 },
      txt([2.1, 0.5], 'v part', 13, 'accent'), txt([2.1, -0.5], 'ω part', 13, 'accent'), seg([1.6, 0], [2.6, 0], 'fixed', 1, { dash: true }),
      ...obBox(GK_BODY, [0.6, 0.45, 0.4], 'given'), pt(c, 'given', 4),
      ...(Math.hypot(v[0], v[1]) > 0.01 ? [arr(c, [c[0] + 1.4 * v[0], c[1] + 1.4 * v[1]], 'accent', 3, 'v')] : []),
      ...(Math.hypot(w[0], w[1]) > 0.01 ? [arr(c, [c[0] + 1.1 * w[0], c[1] + 1.1 * w[1]], 'given', 2, 'ω', { dash: true }),
        ...spin([c[0] + 1.1 * w[0], c[1] + 1.1 * w[1]], 0.3, 0.3, 5.2, 'given', undefined, 1.8)] : []),
      txt([3.6, 2.9], 'COM frame', 13, 'fixed'), seg([GK_BAR_X - 0.5, GK_BAR_Y], [GK_BAR_X + 0.5, GK_BAR_Y], 'fixed', 1.5), txt([GK_BAR_X, GK_BAR_Y - 0.35], 'KE', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'slider' }),
  live: (_i, p) => [rect(GK_BAR_X - 0.3, GK_BAR_Y, GK_BAR_X + 0.3, GK_BAR_Y + GK_BAR_S * p, 'pred', false, 2), txt([GK_BAR_X - 0.9, GK_BAR_Y + GK_BAR_S * p], n(p), 13, 'pred')],
  truth: gkKE,
  reveal: (i) => {
    const mv = gkPart(i, [0, 1, 2]), sp = gkPart(i, [3, 4, 5]);
    return [...gkBar(mv, sp, 'truth'), truthText([GK_BAR_X + 0.4, GK_BAR_Y + GK_BAR_S * mv / 2 - 0.25], `move ${n(mv)}`, 12),
      truthText([GK_BAR_X + 0.4, GK_BAR_Y + GK_BAR_S * (mv + sp / 2) + 0.25], `spin ${n(sp)}`, 12),
      truthText([-1.2, -2.95], `½(${gkG(i).flatMap((g, k) => (i.V[k] ? [`${g}·${i.V[k]! ** 2}`] : [])).join(' + ')}) = ${n(gkKE(i))}`, 17)];
  },
  hints: (i) => [
    [box([-3.05, 0.1], 3.0, 2.1)],
    [note([-1.2, 2.9], 'M diagonal here', 14)],
    [note([-1.2, -2.3], 'KE = ½Σ M_kk V_k²', 14)],
    [note([-1.2, -2.95], `move: ½·${2 * gkPart(i, [0, 1, 2])}, spin: ½·${2 * gkPart(i, [3, 4, 5])}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, 2 * gkKE(i), 0.01), hint: () => [note([-1.2, -2.95], 'keep the ½')] },
    { test: (p, i) => near(p, 0.5 * gkG(i).reduce((s, g, k) => s + g * Math.abs(i.V[k]!), 0), 0.01) && !near(p, gkKE(i), 0.01), hint: () => [note([-1.2, -2.95], 'square each speed')] },
    { test: (p, i) => near(p, 0.5 * i.V.reduce((s, v) => s + v * v, 0), 0.01) && !near(p, gkKE(i), 0.01), hint: () => [note([-1.2, -2.95], 'weight by M entries')] },
    { test: (p, i) => near(p, gkPart(i, [0, 1, 2]), 0.01) || near(p, gkPart(i, [3, 4, 5]), 0.01), hint: () => [note([-1.2, -2.95], 'add move and spin')] },
  ],
});

// Which M does this frame give? The m·1 block, no coupling at the COM, and an I block that is diagonal when the axes lie
// along the plate's mirror lines and gains the I_xy pair when {b} is turned in the plane (I_xz, I_yz stay 0: a flat plate).
type GPat = 'diag' | 'xy' | 'coupled' | 'asym' | 'massfull';
const gpatOn = (k: GPat, base: 'diag' | 'xy') => (i: number, j: number) => {
  if (i < 3 && j < 3) return k === 'massfull' ? true : i === j;
  if (i >= 3 && j >= 3) {
    const bk = k === 'diag' || k === 'xy' ? k : base, d = i === j || (bk === 'xy' && i + j === 7);
    return k === 'asym' ? d || (i === 3 && j === 5) : d;
  }
  return k === 'coupled' && (i + j) % 2 === 1;
};
const gpatCard = (k: GPat, base: 'diag' | 'xy'): Scene2 => scene2([-1.0, -3.4, 3.5, 0.6], ...cellGrid(6, [0, 0], 0.5, gpatOn(k, base), 'accent', 3),
  txt([-0.45, -0.75], 'v', 13, 'fixed'), txt([-0.45, -2.25], 'ω', 13, 'fixed'));
interface GpI { turn: number; kinds: GPat[]; answer: number }
const gpBase = (i: GpI) => (i.turn ? 'xy' : 'diag') as 'diag' | 'xy';
const GP_C: V2 = [-2.4, -0.2], GP_SHAPE: V2[] = [[-2.0, -1.1], [2.0, -1.1], [2.0, 1.1], [-2.0, 1.1]];
const gpProbe = defineProbe<GpI, number>({
  id: 'dynamics.generalized-inertia-matrix/pattern', concept: 'dynamics.generalized-inertia-matrix', pattern: 'pick-picture', prompt: 'Pick M for this frame.', difficulty: 3,
  generate: (r) => {
    const turn = r.pick([0, 0, 0, 0, 25, 30, 35, 40]) * r.sign(), truth: GPat = turn ? 'xy' : 'diag';
    const wrong: GPat[] = [turn ? 'diag' : 'xy', ...r.shuffle(['coupled', 'asym', 'massfull'] as GPat[]).slice(0, 2)];
    const { options, answer } = shuffled<GPat>(r, truth, wrong);
    return { turn, kinds: options, answer };
  },
  scene: (i) => scene2([-6.2, -3.4, 6.2, 3.2],
    { k: 'body', pose: { t: 0, x: GP_C[0], y: GP_C[1] }, shape: GP_SHAPE, role: 'given' },
    { k: 'frame', pose: { t: i.turn * DEG, x: GP_C[0], y: GP_C[1] }, len: 1.5, role: 'accent', label: '{b}' },
    txt([GP_C[0], 2.6], 'uniform flat plate', 14, 'fixed'), txt([GP_C[0], -2.9], 'top view, z ⊙', 13, 'fixed'),
    txt([3.6, 2.2], '{b} at the COM', 15), txt([3.6, 1.4], i.turn ? `turned ${Math.abs(i.turn)}°` : 'along the edges', 15, 'accent'),
    txt([3.6, 0.2], 'V = (v, ω)', 15), txt([3.6, -0.6], 'shaded: nonzero', 13, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => gpatCard(k, gpBase(i))) }),
  truth: (i) => i.answer,
  reveal: (i) => [
    seg([GP_C[0] - 2.5, GP_C[1]], [GP_C[0] + 2.5, GP_C[1]], 'truth', 1.5, { dash: true }), seg([GP_C[0], GP_C[1] - 1.5], [GP_C[0], GP_C[1] + 1.5], 'truth', 1.5, { dash: true }),
    truthText([3.6, -1.6], `${LET[i.answer]}: ${i.turn ? 'I_xy ≠ 0' : 'I diagonal'}`, 17),
    truthText([3.6, -2.4], i.turn ? 'axes off mirrors' : 'axes on mirrors', 14)],
  hints: (i) => [
    [ring(GP_C, 0.6)],
    [note([3.6, -1.6], 'M = Mᵀ, no coupling', 14)],
    [seg([GP_C[0] - 2.5, GP_C[1]], [GP_C[0] + 2.5, GP_C[1]], 'hint', 2, { dash: true }), seg([GP_C[0], GP_C[1] - 1.5], [GP_C[0], GP_C[1] + 1.5], 'hint', 2, { dash: true }),
      note([3.6, -2.4], 'I_xy = −Σ m x y', 14)],
    [note([3.6, -3.1], i.turn ? 'turned: x y adds up' : 'mirror: x y cancels', 14)],
  ],
  misconceptions: optMis<GpI>(4, (i, k) => i.kinds[k]!, {
    coupled: () => [note([3.6, -3.1], 'coupling: origin off COM')],
    asym: () => [note([3.6, -3.1], 'M must be symmetric')],
    massfull: () => [note([3.6, -3.1], 'mass block is m·1')],
    diag: () => [note([3.6, -3.1], 'turned axes: I_xy appears')],
    xy: () => [note([3.6, -3.1], 'mirror axes: I_xy = 0')],
  }),
});
probes.push(gkProbe, gpProbe);

// ═════════════════════════ dynamics.parallel-axis ═════════════════════════
// Move the spin axis off the centre: I = I_c + m d². Set the factor I_pin / I_c.
type PaxK = 'rod' | 'disk' | 'hoop';
interface PxI { k: PaxK; f: number }   // f = d / L (rod) or d / r (disk, hoop)
const pxRatio = ({ k, f }: PxI) => (k === 'rod' ? 1 + 12 * f * f : k === 'disk' ? 1 + 2 * f * f : 1 + f * f);
const pxProbe = defineProbe<PxI, number>({
  id: 'dynamics.parallel-axis/pin-factor', concept: 'dynamics.parallel-axis', pattern: 'set-value', prompt: 'I about the pin is ×? I_c.', difficulty: 2,
  generate: (r) => {
    const k = r.pick(['rod', 'rod', 'disk', 'hoop'] as const);
    return { k, f: k === 'rod' ? r.pick([0.25, 0.375, 0.5]) : r.pick([0.5, 1]) };
  },
  scene: (i) => {
    const R = 2.2, L = 6, c: V2 = [0, 0], pin: V2 = i.k === 'rod' ? [i.f * L, 0] : [i.f * R, 0];
    const body: El2[] = i.k === 'rod' ? [rect(-L / 2, -0.22, L / 2, 0.22, 'given'), txt([-L / 2, -0.7], `L = ${L}`, 14)]
      : [circ(c, R, 'given', { fill: i.k === 'disk' }), ...(i.k === 'hoop' ? [circ(c, R - 0.12, 'given')] : []), txt([-R - 0.3, R], i.k === 'disk' ? `disk, r = ${n(R)}` : `hoop, r = ${n(R)}`, 14)];
    return scene2([-5.2, -3.9, 5.2, 3.3], ...body, pt(c, 'given', 5), txt([0, -0.6], 'centre', 13, 'fixed'),
      circ(pin, 0.17, 'accent'), pt(pin, 'accent', 4), txt([pin[0], 0.6], 'pin', 14, 'accent'),
      seg([0, i.k === 'rod' ? -1.2 : -R - 0.5], [0, i.k === 'rod' ? -1.5 : -R - 0.8], 'fixed', 1.5),
      seg([pin[0], i.k === 'rod' ? -1.2 : -R - 0.5], [pin[0], i.k === 'rod' ? -1.5 : -R - 0.8], 'fixed', 1.5),
      arr([0, i.k === 'rod' ? -1.35 : -R - 0.65], [pin[0], i.k === 'rod' ? -1.35 : -R - 0.65], 'fixed', 1.5),
      txt([pin[0] / 2, i.k === 'rod' ? -1.75 : -R - 1.0], `d = ${n(pin[0])}`, 14));
  },
  widget: () => ({ k: 'value', min: 1, max: 6, step: 0.05, start: 1, display: 'slider' }),
  truth: pxRatio,
  tolerance: 0.08,
  reveal: (i) => [truthText([0, 2.75], `1 + m d²/I_c = ${n(pxRatio(i))}`, 18)],
  hints: (i) => [
    [ring(i.k === 'rod' ? [i.f * 6, 0] : [i.f * 2.2, 0], 0.4)],
    [note([0, 2.75], 'I = I_c + m d²', 15)],
    [note([3.6, 2.2], i.k === 'rod' ? 'I_c = mL²/12' : i.k === 'disk' ? 'I_c = ½mr²' : 'I_c = mr²', 14)],
    [note([3.6, 1.5], i.k === 'rod' ? `d/L = ${n(i.f, 3)}` : `d/r = ${n(i.f)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, 1 + (i.k === 'rod' ? 12 * i.f : i.k === 'disk' ? 2 * i.f : i.f), 0.08) && !near(p, pxRatio(i), 0.08), hint: () => [note([3.6, -2.9], 'square the offset d')] },
    { test: (p, i) => near(p, pxRatio(i) - 1, 0.08), hint: () => [note([3.6, -2.9], 'I_c is still there')] },
  ],
});

// Sketch I as the axis slides across: a parabola with its floor I_c at the centre.
interface PsI { m: 1 | 2 | 3; Ic: 0.5 | 1 | 2 }
const PS_Y = 6 / 16;
const psI = ({ m, Ic }: PsI, d: number) => Ic + m * d * d;
const psTruth = (i: PsI) => xsOf(-6, 6, 25).map((x) => PS_Y * psI(i, x / 3));
const psProbe = defineProbe<PsI, number[]>({
  id: 'dynamics.parallel-axis/sketch-offset', concept: 'dynamics.parallel-axis', pattern: 'sketch-curve', prompt: 'Sketch I as the axis slides across.', difficulty: 3,
  generate: (r) => ({ m: r.pick([1, 2, 3] as const), Ic: r.pick([0.5, 1, 2] as const) }),
  scene: (i) => {
    const c: V2 = [11.6, 3.2];
    return scene2([-7.2, -1.4, 15.4, 7.6],
      arr([-6.4, 0], [6.6, 0], 'fixed', 1.6), arr([0, 0], [0, 6.6], 'fixed', 1.6), txt([7.1, -0.45], 'd (m)', 15, 'fixed'), txt([0.3, 6.95], 'I', 15, 'fixed'),
      ...[-2, -1, 1, 2].flatMap((d): El2[] => [seg([3 * d, -0.12], [3 * d, 0.12], 'fixed', 1.5), txt([3 * d, -0.45], n(d), 13, 'fixed')]),
      ...[4, 8, 12, 16].flatMap((v): El2[] => [seg([-0.12, v * PS_Y], [0.12, v * PS_Y], 'fixed', 1.5), txt([-0.55, v * PS_Y], String(v), 13, 'fixed')]),
      circ(c, 1.5, 'given', { fill: true }), pt(c, 'given', 5), seg([c[0] - 2.4, c[1]], [c[0] + 2.4, c[1]], 'accent', 2, { dash: true }),
      circ([c[0] + 0.9, c[1]], 0.15, 'accent'), arr([c[0] + 1.1, c[1] + 0.5], [c[0] + 2.0, c[1] + 0.5], 'accent', 2, 'd'),
      txt([c[0], c[1] - 2.1], `m = ${i.m}`, 15), txt([c[0], c[1] - 2.75], `I_c = ${n(i.Ic)}`, 15));
  },
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 25, yMin: 0, yMax: 6.4 }),
  truth: psTruth,
  judge: sketchJudge(psTruth, 0.35),
  reveal: (i) => [curve((x) => PS_Y * psI(i, x / 3), -6, 6, 'truth', 3.5), truthText([3.6, 6.6], `I = ${n(i.Ic)} + ${i.m}d²`, 16)],
  hints: (i) => [
    [ring([11.6, 3.2], 0.5)],
    [note([11.6, 6.4], 'I = I_c + m d²', 15)],
    [mark([0, PS_Y * i.Ic], 'floor: I_c')],
    [mark([6, PS_Y * psI(i, 2)], `d = 2: ${n(psI(i, 2))}`)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[12]! - PS_Y * i.Ic) > 0.5 && p[12]! < Math.min(p[0]!, p[24]!), hint: () => [note([-3.6, 6.6], 'centre value is I_c')] },
    { test: (p) => p[12]! >= Math.min(p[0]!, p[24]!) - 0.2, hint: () => [note([-3.6, 6.6], 'smallest at the centre')] },
  ],
});
// Move the reference point from the mass centre c to O = c + p: I_O = I_c + m(‖p‖²1 − ppᵀ). Which entries move?
interface PsxI { p: V3; ents: Ent[] }
const PSX_C: V3 = [0, 0, 1.2];
const psxO = (p: V3): V3 => [PSX_C[0] + 1.3 * p[0], PSX_C[1] + 1.3 * p[1], PSX_C[2] + 1.3 * p[2]];
/** The shift of entry e in units of m: ‖p‖² − p_k² on the diagonal, −p_i p_j off it. */
const psxShift = (e: Ent, p: V3) => { const a = AXN.indexOf(e[0]!), b = AXN.indexOf(e[1]!); return a === b ? p.reduce((s, x, k) => (k === a ? s : s + x * x), 0) : -p[a]! * p[b]!; };
const psxTruth = (i: PsxI) => i.ents.flatMap((e, k) => (psxShift(e, i.p) !== 0 ? [k] : []));
const psxFmt = (v: number) => (v === 0 ? '0' : `${v > 0 ? '+' : '−'}${Math.abs(v) === 1 ? '' : Math.abs(v)}m`);
const PSX_T: V3 = [-1.7, -1.7, 3.3];
const psxAt = (k: number): V3 => [PSX_T[0], PSX_T[1], PSX_T[2] - 0.4 * k];
const psxProbe = defineProbe<PsxI, number[]>({
  id: 'dynamics.parallel-axis/which-entries-shift', concept: 'dynamics.parallel-axis', pattern: 'pick-picture', prompt: 'Pick every entry where I_O differs from I_c.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p = r.pick([[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0], [1, 0, 1], [0, 1, 1], [1, -1, 0], [-1, 0, 1]] as V3[]);
      const i = { p, ents: r.shuffle([...ENT]).slice(0, 4) }, t = psxTruth(i).length;
      if (t >= 1 && t <= 3) return i;
    }
  },
  scene: ({ p }) => {
    const O = psxO(p), C = PSX_C;
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'box3', g: homog(rotZ(0), C), half: [0.9, 0.6, 0.45], role: 'given', opacity: 0.3 },
      { k: 'frame3', g: homog(rotZ(0), C), len: 1.0, role: 'fixed', label: 'c' },
      { k: 'text3', at: [C[0] + 1.2, C[1], C[2]], text: 'x', size: 14 }, { k: 'text3', at: [C[0], C[1] + 1.2, C[2]], text: 'y', size: 14 }, { k: 'text3', at: [C[0], C[1], C[2] + 1.2], text: 'z', size: 14 },
      { k: 'frame3', g: homog(rotZ(0), O), len: 0.7, role: 'accent', label: 'O' },
      { k: 'arrow3', from: C, to: O, role: 'accent', label: `p = (${p.map(n).join(', ')})` },
      { k: 'text3', at: psxAt(-1), text: 'same axes at O', size: 14 },
    ], { distance: 8.5, target: [0.3, 0.2, 1.5] });
  },
  widget: (i) => ({ k: 'pick', options: i.ents.map(entCard) }),
  truth: psxTruth,
  reveal: (i) => [{ k: 'text3', at: psxAt(0), text: `${psxTruth(i).map((k) => `I_${i.ents[k]} ${psxFmt(psxShift(i.ents[k]!, i.p))}`).join(', ')}`, role: 'truth', size: 15 },
    { k: 'text3', at: psxAt(1), text: 'shift m(‖p‖²1 − ppᵀ)', role: 'truth', size: 15 }],
  hints: (i) => [
    [ring3(psxO(i.p), 0.3)],
    [note3(psxAt(0), 'diag: m(‖p‖² − p_k²)')],
    [note3(psxAt(1), 'off: −m p_i p_j')],
    [note3(psxAt(2), i.ents.map((e) => `I_${e}: ${psxFmt(psxShift(e, i.p))}`).join('  '))],
  ],
  misconceptions: [
    { test: (pk, i) => pk.some((k) => i.ents[k]![0] === i.ents[k]![1] && psxShift(i.ents[k]!, i.p) === 0), hint: () => [note3(psxAt(-2), 'axis along p: same')] },
    { test: (pk, i) => pk.some((k) => i.ents[k]![0] !== i.ents[k]![1] && psxShift(i.ents[k]!, i.p) === 0), hint: () => [note3(psxAt(-2), 'a zero factor stays')] },
    { test: (pk, i) => psxTruth(i).some((k) => !pk.includes(k) && i.ents[k]![0] !== i.ents[k]![1]), hint: () => [note3(psxAt(-2), 'products of inertia appear')] },
    { test: (pk, i) => psxTruth(i).some((k) => !pk.includes(k) && i.ents[k]![0] === i.ents[k]![1]), hint: () => [note3(psxAt(-2), 'that axis moved away')] },
  ],
});
probes.push(pxProbe, psProbe, psxProbe);

// ═════════════════════════ dynamics.inertia-frame-change ═════════════════════════
// M_a = [Ad_T_ba]ᵀ M_b [Ad_T_ba] with M = diag(m·1, I): which 3×3 blocks change when {a} is shifted or turned?
type FcK = 'shift' | 'turn' | 'both';
interface FcI { k: FcK; p: V2; th: number }
const fcTruth = ({ k }: FcI) => (k === 'turn' ? [3] : [1, 2, 3]);
const FC_BODY: V2[] = [[-1.8, -1.0], [1.8, -1.0], [1.8, 1.0], [-1.8, 1.0]];
const fcCard = (b: number): Scene2 => scene2([-0.5, -3.4, 3.5, 0.4], ...cellGrid(6, [0, 0], 0.5, (i, j) => (i < 3 ? 0 : 1) * 2 + (j < 3 ? 0 : 1) === b, 'accent', 3),
  txt([0.75, -0.75], 'm·1', 13, 'fixed'), txt([2.25, -2.25], 'I', 14, 'fixed'));
const fcProbe = defineProbe<FcI, number[]>({
  id: 'dynamics.inertia-frame-change/which-blocks', concept: 'dynamics.inertia-frame-change', pattern: 'pick-picture', prompt: 'Pick every block of M that changes.', difficulty: 3,
  generate: (r) => {
    const k = r.pick(['shift', 'turn', 'both'] as const);
    return { k, p: k === 'turn' ? [0, 0] : [r.pick([-2.6, 2.6]), r.pick([-1.6, 1.6])], th: k === 'shift' ? 0 : r.pick([-40, -30, 30, 40]) * DEG };
  },
  scene: (i) => scene2([-5.2, -3.2, 5.2, 3.2], { k: 'body', pose: { t: 0, x: 0, y: 0 }, shape: FC_BODY, role: 'given' },
    { k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 1.2, role: 'fixed' }, txt([-0.6, -0.5], '{b}', 14, 'fixed'),
    { k: 'frame', pose: { t: i.th, x: i.p[0], y: i.p[1] }, len: 1.4, role: 'accent', label: '{a}' },
    txt([-3.6, 2.7], '{b} at COM', 14, 'fixed'), txt([3.6, 2.7], 'M_b → M_a', 15)),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3].map(fcCard) }),
  truth: fcTruth,
  reveal: (i) => [truthText([0, -2.8], i.k === 'turn' ? 'only R I Rᵀ' : 'all but m·1', 17)],
  hints: (i) => [
    [ring(i.p, 0.5)],
    [note([0, -2.8], 'm·1 never changes', 14)],
    [note([3.6, 1.9], i.k === 'turn' ? 'origin at COM' : 'origin left COM', 14)],
    [note([3.6, 1.2], i.k === 'turn' ? 'turn: R I Rᵀ' : 'shift: coupling appears', 14)],
  ],
  misconceptions: [
    { test: (p) => p.includes(0), hint: () => [note([0, -2.8], 'm·1 looks the same')] },
    { test: (p, i) => i.k === 'turn' && (p.includes(1) || p.includes(2)), hint: () => [note([0, -2.8], 'origin still at COM')] },
    { test: (p, i) => i.k !== 'turn' && !(p.includes(1) && p.includes(2)), hint: () => [note([0, -2.8], 'off-COM origin couples them')] },
    { test: (p, i) => i.k !== 'turn' && !p.includes(3), hint: () => [note([0, -2.8], 'I gains m·d² terms')] },
  ],
});

// Spin a body about the origin of a frame {a} that is off its COM: the COM still moves on a circle, so the body carries
// linear momentum p = m ω × r (r from {a} to the COM). That is the off-diagonal (coupling) block of M_a at work.
interface MoI { m: 2 | 3; w: number; r: V2 }
const MO_COM: V2 = [0, 0];
const moA = ({ r }: MoI): V2 => [MO_COM[0] - r[0], MO_COM[1] - r[1]];
const moV = ({ w, r }: MoI): V2 => [-w * r[1], w * r[0]];
const moP = (i: MoI): V2 => { const v = moV(i); return [i.m * v[0], i.m * v[1]]; };
const MO_NOTE: V2 = [0, -4.2];
const moProbe = defineProbe<MoI, V2>({
  id: 'dynamics.inertia-frame-change/momentum-off-com', concept: 'dynamics.inertia-frame-change', pattern: 'place-vector', prompt: 'Spin about {a}: draw the body’s momentum.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: MoI = { m: r.pick([2, 3] as const), w: r.sign() * r.pick([0.5, 1]), r: [r.pick([-2, -1.5, -1, 0, 1, 1.5, 2]), r.pick([-1.5, -1, -0.5, 0, 0.5, 1, 1.5])] };
      const d = Math.hypot(i.r[0], i.r[1]), p = moP(i);
      if (d < 1 || Math.max(Math.abs(p[0]), Math.abs(p[1])) > 4 || Math.hypot(p[0], p[1]) < 1) continue;
      if (Math.hypot(p[0] + 3.5, p[1] - 3) < 1) continue;
      return i;
    }
  },
  scene: (i) => {
    const a = moA(i);
    return scene2([-5.5, -4.6, 5.5, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      poly([[-3.0, -2.2], [3.0, -2.2], [3.0, 2.2], [-3.0, 2.2]], 'given', 2, { closed: true, fill: true, opacity: 0.45 }),
      pt(MO_COM, 'given', 7, 'COM'), { k: 'frame', pose: { t: 0, x: a[0], y: a[1] }, len: 0.9, role: 'accent' }, txt([a[0] - 0.5, a[1] - 0.5], '{a}', 14, 'accent'),
      ...spin(a, 0.55, i.w > 0 ? -0.4 : 3.5, i.w > 0 ? 3.5 : -0.4, 'accent'), txt([a[0] + 0.2, a[1] + 0.95], `ω = ${n(Math.abs(i.w))} ${i.w > 0 ? '↺' : '↻'}`, 14, 'accent'),
      txt([-3.6, 4.1], `m = ${i.m} kg`, 16), txt([3.0, 4.1], '{a} origin held still', 13, 'fixed'), txt([3.4, -4.15], '1 square: 1 kg·m/s', 12, 'fixed'));
  },
  widget: () => ({ k: 'vector', from: MO_COM, start: [-3.5, 3], snap: 0.5 }),
  truth: moP,
  tolerance: 0.3,
  reveal: (i) => [{ k: 'circle', c: moA(i), r: Math.hypot(i.r[0], i.r[1]), role: 'truth', dash: true } as El2, truthArrow(MO_COM, moP(i), 'p = m ω × r'),
    truthText(MO_NOTE, 'spin alone: momentum', 15)],
  hints: (i) => {
    const a = moA(i), v = moV(i);
    return [
      [ring(MO_COM, 0.45)],
      [circ(a, Math.hypot(i.r[0], i.r[1]), 'hint', { dash: true }), seg(a, MO_COM, 'hint', 2), note([-3.6, 3.4], 'COM circles {a}', 14)],
      [seg([-1.5 * v[0], -1.5 * v[1]], [1.5 * v[0], 1.5 * v[1]], 'hint', 2, { dash: true }), note([-3.6, 2.7], 'v ⊥ r', 14)],
      [arr(MO_COM, v, 'hint', 3, 'v_COM'), note([-3.6, 2.0], 'p = m v_COM', 14)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.hypot(p[0], p[1]) < 0.3, hint: () => [note(MO_NOTE, 'the COM is moving')] },
    { test: (p, i) => Math.abs(cross2(p, i.r)) < 0.3 && Math.hypot(p[0], p[1]) > 0.3, hint: () => [note(MO_NOTE, 'v is ⊥ to r')] },
    { test: (p, i) => { const q = moP(i); return Math.hypot(p[0] + q[0], p[1] + q[1]) < 0.4; }, hint: (i) => [note(MO_NOTE, i.w > 0 ? 'ω > 0 turns ↺' : 'ω < 0 turns ↻')] },
    { test: (p, i) => { const v = moV(i); return Math.hypot(p[0] - v[0], p[1] - v[1]) < 0.3; }, hint: () => [note(MO_NOTE, 'times the mass m')] },
  ],
});
probes.push(fcProbe, moProbe);

// ═════════════════════════ dynamics.two-link-kinetic-energy ═════════════════════════
// Point masses m1, m2 at the link ends, l1 = l2 = 1: M11(θ2) = m1 + 2m2 + 2m2 cos θ2.
const tlP = (m1: number, m2: number): TwoLink => ({ ...twoLinkDefault, m1, m2, l1: 1, l2: 1, r1: 1, r2: 1, I1: 0, I2: 0, g: 0 });
const m11 = (m1: number, m2: number, q2: number) => twoLinkM(tlP(m1, m2), [0, q2])[0]![0]!;
function armPic(base: V2, s: number, q1: number, q2: number, m1: number, m2: number, role: Role = 'given', width = 10): El2[] {
  const [b, e, t] = arm2(base, s, s, q1, q2);
  return [armEl([b!, e!, t!], role, width), circ(e!, 0.1 * s + 0.05 * s * m1, role, { fill: true }), circ(t!, 0.1 * s + 0.05 * s * m2, role, { fill: true })];
}
interface MsI { m1: 1 | 2; m2: 1 | 2 }
const MS_Y = 0.6;
const msTruth = ({ m1, m2 }: MsI) => xsOf(-6, 6, 25).map((x) => MS_Y * m11(m1, m2, x * 30 * DEG));
const msProbe = defineProbe<MsI, number[]>({
  id: 'dynamics.two-link-kinetic-energy/sketch-m11', concept: 'dynamics.two-link-kinetic-energy', pattern: 'sketch-curve', prompt: 'Sketch M₁₁ against the elbow angle θ₂.', difficulty: 3,
  generate: (r) => ({ m1: r.pick([1, 2] as const), m2: r.pick([1, 2] as const) }),
  scene: (i) => {
    const b: V2 = [9.4, 1.6];
    return scene2([-7.2, -1.4, 16, 7.6],
      arr([-6.4, 0], [6.6, 0], 'fixed', 1.6), arr([0, 0], [0, 6.6], 'fixed', 1.6), txt([7.2, -0.45], 'θ₂', 15, 'fixed'), txt([0.45, 6.95], 'M₁₁', 15, 'fixed'),
      ...[-180, -90, 90, 180].flatMap((d): El2[] => [seg([d / 30, -0.12], [d / 30, 0.12], 'fixed', 1.5), txt([d / 30, -0.45], `${d}°`, 13, 'fixed')]),
      ...[2, 4, 6, 8, 10].flatMap((v): El2[] => [seg([-0.12, v * MS_Y], [0.12, v * MS_Y], 'fixed', 1.5), txt([-0.55, v * MS_Y], String(v), 13, 'fixed')]),
      ...mount(b, 0.8), ...armPic(b, 2.4, 35 * DEG, 70 * DEG, i.m1, i.m2), ...spin(polar(b, 2.4, 35 * DEG), 0.7, 35 * DEG, 105 * DEG, 'accent', 'θ₂', 2),
      txt([12.4, 0.6], `m₁ = ${i.m1}, m₂ = ${i.m2}`, 14), txt([12.4, 0], 'links 1 m', 13, 'fixed'), txt([12.4, 6.6], 'point masses', 13, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 25, yMin: 0, yMax: 6.4 }),
  truth: msTruth,
  judge: sketchJudge(msTruth, 0.4),
  reveal: (i) => [curve((x) => MS_Y * m11(i.m1, i.m2, x * 30 * DEG), -6, 6, 'truth', 3.5), truthText([3.6, 6.7], `${i.m1 + 2 * i.m2} + ${2 * i.m2} cos θ₂`, 16)],
  hints: (i) => [
    [ring(arm2([9.4, 1.6], 2.4, 2.4, 35 * DEG, 70 * DEG)[2]!, 0.55)],
    [note([12.4, 5.9], 'far tip: big M₁₁', 14)],
    [note([12.4, 5.2], 'M₁₁ = α + 2β cos θ₂', 13)],
    [mark([0, MS_Y * m11(i.m1, i.m2, 0)], `straight: ${m11(i.m1, i.m2, 0)}`), mark([6, MS_Y * m11(i.m1, i.m2, PI)], `folded: ${n(m11(i.m1, i.m2, PI))}`)],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.3, hint: () => [note([-3.6, 6.7], 'folding pulls m₂ in')] },
    { test: (p) => p[12]! < Math.max(p[0]!, p[24]!) - 0.3, hint: () => [note([-3.6, 6.7], 'straight arm is hardest')] },
  ],
});

// Shoulder only (θ̇₂ = 0): KE = ½ M11 θ̇₁².
interface KsI { m1: 1 | 2; m2: 1 | 2; q2: number; w: 1 | 2; q1: number }
const ksKE = (i: KsI) => 0.5 * m11(i.m1, i.m2, i.q2) * i.w * i.w;
const ksProbe = defineProbe<KsI, number>({
  id: 'dynamics.two-link-kinetic-energy/shoulder-ke', concept: 'dynamics.two-link-kinetic-energy', pattern: 'set-value', prompt: 'Only the shoulder turns. Set the KE.', difficulty: 3,
  generate: (r) => ({ m1: r.pick([1, 2] as const), m2: r.pick([1, 2] as const), q2: r.pick([0, 60, 90, 120, 180]) * DEG, w: r.pick([1, 2] as const), q1: r.pick([10, 20, 30]) * DEG }),
  scene: (i) => {
    const b: V2 = [-2.4, -1.4], e = polar(b, 2.4, i.q1);
    return scene2([-6.2, -3.4, 6.2, 3.6], ...mount(b, 0.8), ...armPic(b, 2.4, i.q1, i.q2, i.m1, i.m2),
      ...spin(b, 1.0, -0.4, 1.1, 'accent', `θ̇₁ = ${i.w}`, 2.5), txt(polar(e, 1.1, i.q1 - 0.6), `θ₂ = ${Math.round(i.q2 / DEG)}°`, 14),
      txt([3.8, 2.9], `m₁ = ${i.m1}, m₂ = ${i.m2}`, 15), txt([3.8, 2.2], 'links 1 m', 13, 'fixed'), txt([3.8, 1.6], 'θ̇₂ = 0', 14, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'slider' }),
  truth: ksKE,
  live: (_i, p) => [seg([5.0, -3.0], [6.0, -3.0], 'fixed', 1.5), rect(5.2, -3.0, 5.8, -3.0 + 0.2 * p, 'pred', true, 2), txt([5.5, -3.0 + 0.2 * p + 0.35], 'KE', 13, 'pred')],
  reveal: (i) => [truthText([2.6, -2.9], `½·${n(m11(i.m1, i.m2, i.q2))}·${i.w}² = ${n(ksKE(i))}`, 18)],
  hints: (i) => [
    [ring([-2.4, -1.4], 0.6)],
    [note([3.8, 0.8], 'KE = ½ M₁₁ θ̇₁²', 15)],
    [note([3.8, 0.1], `M₁₁ = ${i.m1 + 2 * i.m2} + ${2 * i.m2} cos θ₂`, 14)],
    [note([3.8, -0.6], `cos θ₂ = ${n(Math.cos(i.q2))}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, 2 * ksKE(i), 0.01), hint: () => [note([2.6, -2.9], 'keep the ½')] },
    { test: (p, i) => near(p, 0.5 * m11(i.m1, i.m2, 0) * i.w * i.w, 0.01) && i.q2 !== 0, hint: () => [note([2.6, -2.9], 'the elbow bend matters')] },
    { test: (p, i) => i.w === 2 && near(p, 0.5 * m11(i.m1, i.m2, i.q2) * 2, 0.01), hint: () => [note([2.6, -2.9], 'square the rate')] },
  ],
});

// Which pose is hardest to swing at the shoulder? Largest M11: the straightest elbow.
interface HpI { poses: { q1: number; q2: number }[]; answer: number; m2: 1 | 2 }
const hpProbe = defineProbe<HpI, number>({
  id: 'dynamics.two-link-kinetic-energy/hardest-pose', concept: 'dynamics.two-link-kinetic-energy', pattern: 'pick-picture', prompt: 'Which pose is hardest to swing?', difficulty: 2,
  generate: (r) => {
    let poses: { q1: number; q2: number }[];
    do {
      const q2s = r.shuffle([0, 30, 60, 100, 140, 170]).slice(0, 3).map((d) => d * DEG * r.sign()), q1s = r.shuffle([0, 20, 45, 70, 90]).slice(0, 3);
      poses = q2s.map((q2, k) => ({ q1: q1s[k]! * DEG, q2 }));
    } while (poses.some((p) => Math.min(...arm2([0, 0], 1.3, 1.3, p.q1, p.q2).map((q) => q[1])) < -1.2));
    const answer = poses.reduce((b, p, k) => (Math.cos(p.q2) > Math.cos(poses[b]!.q2) ? k : b), 0);
    return { poses, answer, m2: r.pick([1, 2] as const) };
  },
  scene: (i) => scene2([-4.6, -2.4, 4.6, 3.2], ...mount([-1.5, -1.0], 0.8), ...armPic([-1.5, -1.0], 2.2, 30 * DEG, 50 * DEG, 1, i.m2),
    ...spin([-1.5, -1.0], 0.9, -0.3, 1.2, 'accent', 'swing', 2.5), txt([3.0, 2.7], 'masses at joints', 13, 'fixed'), txt([3.0, 2.1], 'same arm', 13, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.poses.map((p) => scene2([-2.8, -1.5, 2.8, 2.8], ...mount([0, 0], 0.6), ...armPic([0, 0], 1.3, p.q1, p.q2, 1, i.m2, 'given', 9))) }),
  truth: (i) => i.answer,
  reveal: (i) => i.poses.map((p, k) => truthText([-3.0 + 3 * k, -2.0], `${LET[k]}: ${n(m11(1, i.m2, p.q2), 1)}`, 15)),
  hints: (i) => [
    [ring([-1.5, -1.0], 0.6)],
    [note([3.0, 1.3], 'tip far: hard', 14)],
    [note([3.0, 0.6], 'M₁₁ ∝ ... + cos θ₂', 13)],
    [note([3.0, -0.1], 'shoulder angle: irrelevant', 13), mark(polar([-1.5, -1.0], 2.2, 30 * DEG), 'elbow')],
  ],
  misconceptions: [
    { test: (p, i) => p !== i.answer, hint: () => [note([0, -2.0], 'compare the elbow bends')] },
  ],
});
probes.push(msProbe, ksProbe, hpProbe);

// ═════════════════════════ dynamics.two-link-equations ═════════════════════════
// The shoulder is driven at a steady rate Ω; the elbow is free (τ₂ = 0, no gravity).
// Elbow row: M21·0 + M22 θ̈₂ + c₂ = 0, so the centrifugal term straightens the arm.
interface SeI { W: 3 | 4 | 5; q20: number }
const seRun = ({ W, q20 }: SeI) => {
  const p = tlP(1, 1);
  const f = (_t: number, x: number[]) => {
    const q: number[] = [0, x[0]!], qd = [W, x[1]!], C = twoLinkC(p, q, qd), M = twoLinkM(p, q);
    return [x[1]!, -(C[1]![0]! * qd[0]! + C[1]![1]! * qd[1]!) / M[1]![1]!];
  };
  return simulate(f, [q20, 0], 1, 0.005);
};
const SE_X = 12, SE_Y = 1 / 30;
const seTruth = (i: SeI) => { const run = seRun(i); return xsOf(0, 1, 25).map((t) => SE_Y * run[Math.round(t / 0.005)]!.x[0]! / DEG); };
const seProbe = defineProbe<SeI, number[]>({
  id: 'dynamics.two-link-equations/sketch-elbow', concept: 'dynamics.two-link-equations', pattern: 'sketch-curve', prompt: 'Shoulder spins steadily. Sketch θ₂(t).', difficulty: 4,
  generate: (r) => ({ W: r.pick([3, 4, 5] as const), q20: r.pick([30, 60, 90]) * r.sign() * DEG }),
  scene: (i) => {
    const b: V2 = [16.2, 0];
    return scene2([-1.6, -4.1, 20.6, 4.1],
      ...axes(12, 0, -3.6, 3.6, 't (s)', 'θ₂', [0.5, 1].map((t) => ({ at: SE_X * t, label: n(t) })), [-90, -60, -30, 30, 60, 90].map((d) => ({ at: d * SE_Y, label: `${d}°` }))),
      pt([0, i.q20 / DEG * SE_Y], 'accent', 8, 'start'),
      circ(b, 0.22, 'fixed', { fill: true }), ...armPic(b, 1.7, 20 * DEG, i.q20, 1, 1), ...spin(b, 0.8, -0.6, 2.4, 'accent', undefined, 2.5), txt([b[0] - 0.4, 1.35], `Ω = ${i.W}`, 15, 'accent'),
      txt([b[0], -2.6], 'τ₂ = 0, no g', 14), txt([b[0], -3.3], 'θ̇₂(0) = 0', 14), txt([b[0], 3.6], 'top view', 13, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: SE_X, samples: 25, yMin: -3.4, yMax: 3.4 }),
  truth: seTruth,
  judge: sketchJudge(seTruth, 0.45),
  reveal: (i) => {
    const run = seRun(i), b: V2 = [16.2, 0];
    return [poly(seTruth(i).map((y, k): V2 => [(SE_X * k) / 24, y]), 'truth', 3.5), truthText([6, 3.7], 'swings through 0', 16),
      ...[0.5, 1].flatMap((t, k): El2[] => {
        const pts = arm2(b, 1.7, 1.7, 20 * DEG + i.W * t, run[Math.round(t / 0.005)]!.x[0]!), tip = pts[2]!, d = Math.hypot(tip[0] - b[0], tip[1] - b[1]);
        return [{ k: 'arm', pts, role: 'truth', width: 6, base: false, opacity: k ? 0.85 : 0.5 }, pt([SE_X * t, seTruth(i)[12 * (k + 1)]!], 'truth', 6),
          txt(polar(b, d + 0.45, Math.atan2(tip[1] - b[1], tip[0] - b[0])), `${t} s`, 13, 'truth')];
      })];
  },
  hints: (i) => [
    [ring([16.2 + 1.7 * Math.cos(20 * DEG), 1.7 * Math.sin(20 * DEG)], 0.5)],
    [note([6, 3.7], 'fling straightens it', 14)],
    [note([6, -3.8], `θ̈₂ = −Ω² sin θ₂`, 15)],
    [nudge([0, i.q20 / DEG * SE_Y], [2.4, i.q20 / DEG * SE_Y * 0.4], 'toward 0')],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.25, hint: () => [note([6, -3.8], 'τ₂ = 0 is not rest')] },
    { test: (p, i) => Math.sign(p[6]! - p[0]!) === Math.sign(i.q20) && Math.abs(p[6]! - p[0]!) > 0.3, hint: () => [note([6, -3.8], 'it straightens, not folds')] },
  ],
});

// Arm at rest, no gravity, shoulder motor off: the elbow motor pushes. Which way does the shoulder go?
type ShK = 'ccw' | 'cw' | 'still';
interface ShI { q2: number; s: 1 | -1; q1: number; kinds: ShK[]; answer: number }
const shAcc = ({ q2, s, q1 }: { q2: number; s: number; q1: number }) => twoLinkAccel(tlP(1, 1), [q1, q2], [0, 0], [0, 2 * s])[0]!;
const shKind = (i: { q2: number; s: number; q1: number }): ShK => (Math.abs(shAcc(i)) < 1e-6 ? 'still' : shAcc(i) > 0 ? 'ccw' : 'cw');
const shCard = (k: ShK): Scene2 => scene2([-2.2, -1.8, 2.2, 1.8], circ([0, 0], 0.22, 'fixed', { fill: true }),
  ...(k === 'still' ? [txt([0, -0.9], 'stays still', 18)] : spin([0, 0], 1.1, k === 'ccw' ? -0.6 : 3.7, k === 'ccw' ? 2.5 : 0.6, 'accent', undefined, 3)));
const shProbe = defineProbe<ShI, number>({
  id: 'dynamics.two-link-equations/shoulder-reaction', concept: 'dynamics.two-link-equations', pattern: 'pick-picture', prompt: 'Elbow motor pushes. Which way turns the shoulder?', difficulty: 4,
  generate: (r) => {
    const q2 = r.pick([30, 60, 90, 120, 180, 180]) * DEG * r.sign(), s = r.sign(), q1 = r.pick([0, 20, 40]) * DEG;
    const kind = shKind({ q2, s, q1 }), { options, answer } = shuffled<ShK>(r, kind, (['ccw', 'cw', 'still'] as const).filter((k) => k !== kind));
    return { q2, s, q1, kinds: options, answer };
  },
  scene: (i) => {
    const b: V2 = [-1.8, -0.8], e = polar(b, 2.4, i.q1), t = polar(e, Math.abs(Math.cos(i.q2) + 1) < 1e-6 ? 1.4 : 2.4, i.q1 + i.q2);
    return scene2([-5.2, -3.4, 5.2, 3.4], circ(b, 0.25, 'fixed', { fill: true }), txt([b[0], b[1] - 0.6], 'free', 13, 'fixed'),
      armEl([b, e, t], 'given', 10), circ(e, 0.33, 'given', { fill: true }), circ(t, 0.33, 'given', { fill: true }),
      ...spin(e!, 0.75, i.s > 0 ? -0.5 : 3.6, i.s > 0 ? 2.6 : 0.5, 'accent', 'τ₂', 3),
      txt([3.6, 2.9], 'starts at rest', 14, 'fixed'), txt([3.6, 2.3], 'no gravity', 13, 'fixed'), txt([3.6, 1.7], 'τ₁ = 0', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map(shCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([2.4, -2.8], `θ̈₁ = ${n(shAcc(i))}`, 17), ...(shKind(i) === 'still' ? [] : spin([-1.8, -0.8], 1.0, shAcc(i) > 0 ? -0.4 : 1.4, shAcc(i) > 0 ? 1.4 : -0.4, 'truth', undefined, 3))],
  hints: (i) => [
    [ring([-1.8, -0.8], 0.5)],
    [note([3.6, 1.0], 'θ̈ = M⁻¹ τ', 15)],
    [note([3.6, 0.3], 'θ̈₁ ∝ −M₁₂ τ₂', 14)],
    [note([3.6, -0.4], `M₁₂ = 1 + cos θ₂ = ${n(1 + Math.cos(i.q2))}`, 13)],
  ],
  misconceptions: optMis<ShI>(3, (i, k) => (i.kinds[k] === 'still' ? 'still' : shKind(i) === 'still' ? 'moves' : 'same'), {
    still: () => [note([2.4, -2.8], 'the joints are coupled')],
    moves: () => [note([2.4, -2.8], 'folded: M₁₂ = 0')],
    same: () => [note([2.4, -2.8], 'reaction turns it back')],
  }),
});

// Velocity-product terms all carry sin θ₂: they vanish when the arm is straight or folded.
interface VaI { poses: { q1: number; q2: number }[] }
const vaTruth = (i: VaI) => i.poses.flatMap((p, k) => (Math.abs(Math.sin(p.q2)) < 1e-6 ? [k] : []));
const vaProbe = defineProbe<VaI, number[]>({
  id: 'dynamics.two-link-equations/vanish-poses', concept: 'dynamics.two-link-equations', pattern: 'pick-picture', prompt: 'Pick poses where C(θ, θ̇) θ̇ vanishes.', difficulty: 3,
  generate: (r) => {
    const good = r.shuffle([0, 180]).slice(0, r.pick([1, 2])), bad = r.shuffle([30, 60, 90, 120, 150, -45, -100]).slice(0, 4 - good.length);
    return { poses: r.shuffle([...good, ...bad]).map((d) => ({ q1: r.pick([-30, 0, 30, 60, 90]) * DEG, q2: d * DEG })) };
  },
  scene: () => scene2([-5.2, -2.8, 5.2, 2.8], txt([0, 1.8], 'c = −β sin θ₂ [2θ̇₁ θ̇₂ + θ̇₂², −θ̇₁²]', 20), txt([0, 0.6], 'any θ̇₁, θ̇₂', 16, 'accent'),
    txt([0, -0.6], 'two-link arm', 14, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.poses.map((p) => scene2([-2.6, -2.6, 2.6, 2.6], ...mount([0, 0], 0.6), armEl(arm2([0, 0], 1.6, Math.abs(Math.cos(p.q2) + 1) < 1e-6 ? 1.2 : 1.6, p.q1, p.q2), 'given', 8))) }),
  truth: vaTruth,
  reveal: (i) => i.poses.map((p, k) => truthText([-3.6 + 2.4 * k, -2.2], `${LET[k]}: ${Math.round(p.q2 / DEG)}°`, 14)),
  hints: () => [
    [box([0, 1.8], 9.4, 0.9)],
    [note([0, -1.5], 'look at θ₂ only', 14)],
    [note([3.6, 0.6], 'sin θ₂ = 0', 15)],
    [note([3.6, -0.1], 'straight or folded', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => Math.abs(Math.cos(i.poses[k]!.q2)) < 1e-6), hint: () => [note([0, -2.2], 'cos θ₂ = 0 is not it')] },
    { test: (p, i) => p.some((k) => Math.abs(Math.sin(i.poses[k]!.q2)) > 1e-6), hint: () => [note([0, -2.2], 'needs sin θ₂ = 0')] },
    { test: (p, i) => vaTruth(i).some((k) => !p.includes(k)), hint: () => [note([0, -2.2], 'folded counts too')] },
  ],
});
probes.push(seProbe, shProbe, vaProbe);

// ═════════════════════════ dynamics.newton-center-of-mass ═════════════════════════
// A tumbling wrench is tossed up: its end bobs about, but the COM height is a clean parabola.
interface WtI { v0: 4 | 5 | 6; w: number; r: number; ph: number }
const WT_X = 10, WT_Y = 1.5, WT_T = 1.2;
const wtCom = ({ v0 }: WtI, t: number) => 1 + v0 * t - (G / 2) * t * t;
const wtEnd = (i: WtI, t: number) => wtCom(i, t) + i.r * Math.sin(i.w * t + i.ph);
const wtTruth = (i: WtI) => xsOf(0, WT_T * WT_X, 25).map((x) => WT_Y * wtCom(i, x / WT_X));
const wtProbe = defineProbe<WtI, number[]>({
  id: 'dynamics.newton-center-of-mass/sketch-com-height', concept: 'dynamics.newton-center-of-mass', pattern: 'sketch-curve', prompt: 'The end bobs. Sketch the COM height.', difficulty: 3,
  generate: (r) => ({ v0: r.pick([4, 5, 6] as const), w: r.pick([12, 15, 18]), r: r.pick([0.4, 0.5]), ph: r.pick([0.5, 1.5, 2.5]) }),
  scene: (i) => {
    const X = WT_T * WT_X;
    return scene2([-1.6, -1.2, 18.2, 7.6],
      ...axes(X, 0, 0, 6.6, 't (s)', 'height', [0.4, 0.8, 1.2].map((t) => ({ at: t * WT_X, label: n(t) })), [1, 2, 3, 4].map((h) => ({ at: h * WT_Y, label: `${h} m` }))),
      curve((x) => WT_Y * wtEnd(i, x / WT_X), 0, X, 'given', 2.2, { dash: true }, 160), txt([X + 0.4, WT_Y * wtEnd(i, WT_T) + 0.35], 'end', 14),
      pt([0, WT_Y * wtCom(i, 0)], 'accent', 8, 'COM'),
      ...[0, 1, 2].flatMap((k): El2[] => { const c: V2 = [15.4, 1.2 + 2.1 * k], a = 0.9 * k + 0.3; return [seg(polar(c, 0.9, a + PI), polar(c, 0.9, a), 'given', 5), circ(polar(c, 0.9, a), 0.25, 'given'), pt(c, 'accent', 5)]; }),
      txt([15.4, 7.2], 'spinning wrench', 13, 'fixed'), txt([15.4, -0.5], `v₀ = ${i.v0} m/s ↑`, 14, 'accent'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: WT_T * WT_X, samples: 25, yMin: 0, yMax: 6.4 }),
  truth: wtTruth,
  judge: sketchJudge(wtTruth, 0.35),
  reveal: (i) => [curve((x) => WT_Y * wtCom(i, x / WT_X), 0, WT_T * WT_X, 'truth', 3.5), truthText([6, 6.9], `${1} + ${i.v0}t − 5t²`, 16)],
  hints: (i) => [
    [ring([0, WT_Y], 0.5)],
    [note([6, 6.9], 'only gravity acts', 14)],
    [note([6, 6.2], 'm a_c = m g', 15)],
    [mark([(i.v0 / G) * WT_X, WT_Y * wtCom(i, i.v0 / G)], `top: ${n(wtCom(i, i.v0 / G))} m`)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, WT_T * WT_X, 25).map((x) => WT_Y * wtEnd(i, x / WT_X))) < 0.35, hint: () => [note([6, 7.3], 'spin does not move COM')] },
    { test: (p) => std(p) < 0.3, hint: () => [note([6, 7.3], 'it rises, then falls')] },
  ],
});

// Same push vector anywhere on a free puck gives the same COM acceleration.
interface PpI { ref: { at: V2; f: V2 }; cards: { at: V2; f: V2 }[] }
const ppSame = (a: V2, b: V2) => near(a[0], b[0], 1e-6) && near(a[1], b[1], 1e-6);
const ppTruth = (i: PpI) => i.cards.flatMap((c, k) => (ppSame(c.f, i.ref.f) ? [k] : []));
// A push into the puck is drawn ending at its point, a pull starting there, so every arrow sits outside the puck.
const PP_R = 1.1;
const ppArrow = (at: V2, f: V2, role: Role): El2 => (at[0] * f[0] + at[1] * f[1] < -1e-9
  ? arr([at[0] - f[0], at[1] - f[1]], at, role, 3.5) : arr(at, [at[0] + f[0], at[1] + f[1]], role, 3.5));
const ppEls = (p: { at: V2; f: V2 }, role: Role = 'accent'): El2[] => [circ([0, 0], PP_R, 'given', { fill: true }), pt([0, 0], 'given', 4), pt(p.at, role, 5), ppArrow(p.at, p.f, role)];
const RIM: V2[] = [0, 45, 90, 135, 180, 225, 270, 315].map((d) => polar([0, 0], PP_R, d * DEG));
const ppProbe = defineProbe<PpI, number[]>({
  id: 'dynamics.newton-center-of-mass/same-acceleration', concept: 'dynamics.newton-center-of-mass', pattern: 'pick-picture', prompt: 'Pick pushes giving the same COM acceleration.', difficulty: 2,
  generate: (r) => {
    const f: V2 = r.pick([[2, 0], [0, 2], [1.4, 1.4], [-1.4, 1.4]] as V2[]), rot = (v: V2): V2 => [-v[1], v[0]];
    const pts = r.shuffle([...RIM, [0, 0] as V2, [0.5, -0.4] as V2]);
    const nGood = r.pick([1, 2, 3]), bad: V2[] = [];
    for (const g of r.shuffle([[-f[0], -f[1]], rot(f), [f[0] * 0.5, f[1] * 0.5], [f[1], f[0]], rot([-f[0], -f[1]])] as V2[])) if (!ppSame(g, f) && !bad.some((b) => ppSame(b, g))) bad.push(g);
    const cards = r.shuffle([...Array.from({ length: nGood }, (_, k) => ({ at: pts[k + 1]!, f })), ...bad.slice(0, 4 - nGood).map((g, k) => ({ at: pts[k + 5]!, f: g }))]);
    return { ref: { at: pts[0]!, f }, cards };
  },
  scene: (i) => scene2([-6.4, -3.4, 6.4, 3.4], ...ppEls(i.ref), txt([-4.6, -2.9], 'reference push', 14, 'fixed'), txt([4.6, 2.9], 'free puck', 14, 'fixed'), txt([4.6, 2.3], 'no friction', 13, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.cards.map((c) => scene2([-3.4, -3.4, 3.4, 3.4], ...ppEls(c))) }),
  truth: ppTruth,
  reveal: (i) => [truthText([4.6, -2.9], `same f: ${ppTruth(i).map((k) => LET[k]).join(', ')}`, 16), arr([0, 0], [i.ref.f[0] * 0.8, i.ref.f[1] * 0.8], 'truth', 4, 'a_c = f/m')],
  hints: (i) => [
    [ring(i.ref.at, 0.4)],
    [note([-4.6, 2.9], 'f = m a_c', 15)],
    [note([-4.6, 2.2], 'point: only spin', 14)],
    [note([-4.6, 1.5], 'match the arrow', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !ppSame(i.cards[k]!.f, i.ref.f)), hint: () => [note([-4.6, -2.2], 'length and direction count', 13)] },
    { test: (p, i) => ppTruth(i).some((k) => !p.includes(k)), hint: () => [note([-4.6, -2.2], 'point does not matter', 13)] },
  ],
});
probes.push(wtProbe, ppProbe);

// ═════════════════════════ dynamics.world-inertia ═════════════════════════
// Body inertia diag(a, b, c); turn the body 90° about one axis: I_s = R I_b Rᵀ swaps two entries.
interface WpI { I: V3; ax: 0 | 1 | 2; kinds: number[][]; answer: number }
const wpSwap = (I: V3, ax: number): number[] => { const o = [0, 1, 2].filter((k) => k !== ax), J = [...I]; J[o[0]!] = I[o[1]!]!; J[o[1]!] = I[o[0]!]!; return J; };
const wpProbe = defineProbe<WpI, number>({
  id: 'dynamics.world-inertia/turned-diagonal', concept: 'dynamics.world-inertia', pattern: 'pick-picture', prompt: 'Turned 90°: which is I_s?', difficulty: 3,
  generate: (r) => {
    const I = r.shuffle([2, 5, 7]) as unknown as V3, ax = r.int(0, 2) as 0 | 1 | 2;
    const wrong = [[...I], wpSwap(I, (ax + 1) % 3)];
    const { options, answer } = shuffled<number[]>(r, wpSwap(I, ax), wrong);
    return { I, ax, kinds: options, answer };
  },
  scene: (i) => {
    const ax = ['x', 'y', 'z'][i.ax]!, d: V3 = [1.4, 0.9, 0.6];
    return scene2([-5.4, -2.8, 5.4, 2.8], txt([-4.4, 0.3], 'I_b =', 20), { k: 'matrix', at: [-3.7, 0.85], rows: [0, 1, 2].map((r) => [0, 1, 2].map((c) => (r === c ? i.I[r]! : 0))), cell: 30 },
      ...obBox([1.6, 0, 0], d, 'given'), ...[0, 1, 2].flatMap((k): El2[] => { const e = [0, 0, 0]; e[k] = d[k]! + 1.0; const tip = ob([1.6 + e[0]!, e[1]!, e[2]!]); return [arr(ob([1.6, 0, 0]), tip, k === i.ax ? 'accent' : 'fixed', k === i.ax ? 3 : 1.8), txt([tip[0] + 0.25, tip[1] + 0.2], ['x', 'y', 'z'][k]!, 14, k === i.ax ? 'accent' : 'fixed')]; }),
      txt([1.6, -2.35], `turn 90° about ${ax}`, 15, 'accent'), txt([-3.2, -1.6], 'body = space first', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((J) => scene2([-2, -1.4, 2, 1.4], { k: 'matrix', at: [-0.75, 0.75], rows: [0, 1, 2].map((r) => [0, 1, 2].map((c) => (r === c ? J[r]! : 0))), cell: 30 })) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([-3.2, -2.3], `diag(${wpSwap(i.I, i.ax).join(', ')})`, 17)],
  hints: (i) => [
    [ring(ob([1.6, 0, 0]), 0.5)],
    [note([-3.2, 2.3], 'I_s = R I_b Rᵀ', 15)],
    [note([4.2, 2.3], `${['x', 'y', 'z'][i.ax]} stays put`, 14)],
    [note([4.2, 1.6], 'other two trade', 14)],
  ],
  misconceptions: optMis<WpI>(3, (i, k) => (i.kinds[k]!.every((v, j) => v === i.I[j]) ? 'same' : 'wrong'), {
    same: () => [note([-3.2, -2.3], 'turning changes I_s')],
    wrong: () => [note([-3.2, -2.3], 'turn axis keeps its entry')],
  }),
});

// A plate spins about z; sketch the world I_xx over a full turn: a cos² φ + b sin² φ.
interface WsI { a: number; b: number }
const WS_X = 1 / 30;
const wsIxx = ({ a, b }: WsI, phi: number) => a * Math.cos(phi) ** 2 + b * Math.sin(phi) ** 2;
const wsTruth = (i: WsI) => xsOf(0, 12, 25).map((x) => wsIxx(i, (x / WS_X) * DEG));
const wsProbe = defineProbe<WsI, number[]>({
  id: 'dynamics.world-inertia/sketch-ixx', concept: 'dynamics.world-inertia', pattern: 'sketch-curve', prompt: 'It turns about z. Sketch world I_xx.', difficulty: 3,
  generate: (r) => { const [a, b] = r.shuffle([1, 2, 4, 5]).slice(0, 2); return { a: a!, b: b! }; },
  scene: (i) => {
    const c: V2 = [16, 3], L = Math.sqrt(i.b) * 0.9, W = Math.sqrt(i.a) * 0.9;
    return scene2([-1.6, -1.3, 20.4, 7.6],
      ...axes(12, 0, 0, 6.6, 'φ', 'I_xx', [90, 180, 270, 360].map((d) => ({ at: d * WS_X, label: `${d}°` })), [1, 2, 3, 4, 5, 6].map((v) => ({ at: v, label: String(v) }))),
      { k: 'body', pose: { t: 25 * DEG, x: c[0], y: c[1] }, shape: [[-L, -W / 2], [L, -W / 2], [L, W / 2], [-L, W / 2]].map(([x, y]): V2 => [x! * 0.9, y! * 0.9]), role: 'given' },
      { k: 'frame', pose: { t: 25 * DEG, x: c[0], y: c[1] }, len: 1.1, role: 'accent' }, arr([c[0], c[1]], [c[0] + 2.6, c[1]], 'fixed', 1.6, 'x'),
      ...spin(c, 2.2, 0.2, 1.2, 'accent', 'φ', 2),
      txt([c[0], 0.2], `I_b = diag(${i.a}, ${i.b}, ·)`, 14), txt([c[0], 6.9], 'top view', 13, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: 0, yMax: 6.4 }),
  truth: wsTruth,
  judge: sketchJudge(wsTruth, 0.4),
  reveal: (i) => [curve((x) => wsIxx(i, (x / WS_X) * DEG), 0, 12, 'truth', 3.5), truthText([6, 6.9], `${i.a}cos²φ + ${i.b}sin²φ`, 16)],
  hints: (i) => [
    [ring([16, 3], 0.6)],
    [note([6, 6.9], 'I_s = R I_b Rᵀ', 15)],
    [note([6, 6.2], 'period: half a turn', 14)],
    [mark([0, i.a], `φ = 0: ${i.a}`), mark([3, i.b], `90°: ${i.b}`)],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.25, hint: () => [note([6, 7.3], 'the plate turns: I_xx changes')] },
    { test: (p, i) => rms(p, xsOf(0, 12, 25).map((x) => wsIxx(i, (x / WS_X / 2) * DEG))) < 0.4, hint: () => [note([6, 7.3], 'two cycles per turn')] },
  ],
});
probes.push(wpProbe, wsProbe);
