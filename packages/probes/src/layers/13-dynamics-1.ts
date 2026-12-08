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
// L has no θ (only θ̇): its momentum p_θ = ∂L/∂θ̇ stays flat while ψ is wiggled.
interface CycI { a: 1 | 2; b: 1 | 2; p0: number; w: number; A: number }
const CYC_V: Box4 = [-1.8, -4.1, 14.2, 8.4];
const cycTruth = ({ p0 }: CycI) => xsOf(0, 12, 25).map(() => p0);
const cycL = ({ a, b }: CycI) => `L = ${a === 1 ? '½' : ''}θ̇² + ${b === 2 ? '2' : ''}θ̇ ψ̇ + ½ψ̇² − ψ²`;
const cycSketch = defineProbe<CycI, number[]>({
  id: 'dynamics.cyclic-coordinate/sketch-momentum', concept: 'dynamics.cyclic-coordinate', pattern: 'sketch-curve', prompt: 'Sketch p_θ = ∂L/∂θ̇ over time.', difficulty: 3,
  generate: (r) => ({ a: r.pick([1, 2] as const), b: r.pick([1, 2] as const), p0: r.pick([-2, -1.5, -1, 1, 1.5, 2, 2.5]), w: r.pick([PI, 1.5 * PI]), A: r.pick([0.6, 1]) }),
  scene: (i) => scene2(CYC_V,
    txt([6.2, 7.7], cycL(i), 24),
    arr([0, 5.2], [12.5, 5.2], 'fixed', 1.4), txt([-0.9, 5.2], 'ψ', 18, 'accent'),
    curve((X) => 5.2 + 1.2 * i.A * Math.sin(i.w * X / 3), 0, 12, 'accent', 2.5, {}, 120),
    txt([13.2, 6.2], 'ψ wiggled', 14, 'accent'),
    ...axes(12, 0, -3.4, 3.4, 't (s)', 'p_θ', [1, 2, 3, 4].map((t) => ({ at: 3 * t, label: String(t) })), [-3, -2, -1, 1, 2, 3].map((y) => ({ at: y, label: n(y) }))),
    pt([0, i.p0], 'accent', 8, 'p_θ(0)')),
  widget: () => ({ k: 'sketch', from: 0, to: 12, samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: cycTruth,
  judge: sketchJudge(cycTruth, 0.45),
  reveal: (i) => [seg([0, i.p0], [12, i.p0], 'truth', 3.5), truthText([8, i.p0 + (i.p0 > 0 ? -0.6 : 0.6)], 'p_θ never changes', 16)],
  hints: (i) => [
    [box([6.2, 7.7], 7.6, 0.95), note([12.4, 7.7], 'any θ?', 15)],
    [note([6.2, 6.85], '∂L/∂θ = 0', 16)],
    [note([9, -3.6], 'ṗ_θ = ∂L/∂θ', 16)],
    [seg([0, i.p0], [3, i.p0], 'hint', 3, { dash: true }), note([1.6, i.p0 + (i.p0 > 0 ? 0.55 : -0.55)], 'first second', 14)],
  ],
  misconceptions: [
    { test: (p) => std(p) > 0.5, hint: () => [note([6, -3.6], 'ψ wiggles, p_θ does not')] },
    { test: (p, i) => std(p) <= 0.5 && Math.abs(mean(p) - i.p0) > 0.8, hint: () => [note([6, -3.6], 'it keeps its start value')] },
  ],
});

// Which coordinates of a free-floating robot are ignorable (absent from L)?
type Pot = 'none' | 'grav' | 'tether';
interface IgnI { pot: Pot; jTheta: boolean; spring: boolean }
const IGN_Q = ['x', 'y', 'φ', 'θ'];
const ignTruth = ({ pot, jTheta, spring }: IgnI) => [pot !== 'tether', pot === 'none', true, !jTheta && !spring].flatMap((b, k) => (b ? [k] : []));
const ignV = ({ pot, spring }: IgnI) => {
  const t = [pot === 'grav' ? 'm g y' : pot === 'tether' ? '½κ x²' : '', spring ? '½c θ²' : ''].filter(Boolean);
  return `V = ${t.length ? t.join(' + ') : '0'}`;
};
const IGN_LY = [2.5, 1.4, 0.3, -1.0];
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
const ignPick = defineProbe<IgnI, number[]>({
  id: 'dynamics.cyclic-coordinate/pick-ignorable', concept: 'dynamics.cyclic-coordinate', pattern: 'pick-picture', prompt: 'Pick every coordinate missing from L.', difficulty: 3,
  generate: (r) => ({ pot: r.pick(['none', 'grav', 'tether'] as const), jTheta: r() < 0.6, spring: r() < 0.35 }),
  scene: (i) => scene2([-7.2, -4, 7.2, 4],
    ...miniRobot([-4.2, -0.6], 1.6, -1),
    txt([-4.2, 2.6], 'free-floating', 16, 'fixed'),
    txt([-5.6, -2.4], 'x, y: centre', 13, 'fixed'), txt(polar(polar([-4.2, -0.6], 0.88, 20 * DEG + 0.5), 0.75, 20 * DEG + 0.45), 'θ', 18), txt([-3.2, -2.4], 'φ: heading', 13, 'fixed'),
    txt([3.0, IGN_LY[0]!], 'T = ½m(ẋ² + ẏ²)', 19),
    txt([3.0, IGN_LY[1]!], i.jTheta ? '+ ½J(θ) φ̇² + K(θ) φ̇θ̇' : '+ ½J φ̇² + K φ̇θ̇', 19),
    txt([3.0, IGN_LY[2]!], '+ ½k θ̇²', 19),
    txt([3.0, IGN_LY[3]!], ignV(i), 19, 'accent'),
    txt([3.0, -2.4], 'L = T − V', 17, 'fixed')),
  widget: () => ({ k: 'pick', options: IGN_Q.map((q, k) => scene2([-1.9, -1.9, 1.9, 1.9], ...miniRobot([-0.2, -0.1], 0.9, k), txt([1.2, 1.3], q, 26, 'accent'))) }),
  truth: ignTruth,
  reveal: (i) => [truthText([3.0, -3.3], `ignorable: ${ignTruth(i).map((k) => IGN_Q[k]).join(', ')}`, 18)],
  hints: (i) => [
    [box([3.0, 0.75], 6.6, 4.4)],
    [note([3.0, 3.4], 'bare q, not q̇', 16)],
    [...(i.jTheta ? [box([3.0, IGN_LY[1]!], 6.4, 0.75)] : []), box([3.0, IGN_LY[3]!], 4.6, 0.75), note([6.4, -1.75], 'positions here', 13)],
    [note([-4.2, -3.4], `x: ${i.pot === 'tether' ? 'in V ✗' : 'absent ✓'}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => p.includes(3) && i.jTheta, hint: () => [note([3.0, -3.3], 'J(θ) contains θ')] },
    { test: (p, i) => p.includes(3) && !i.jTheta && i.spring, hint: () => [note([3.0, -3.3], '½cθ² contains θ')] },
    { test: (p) => !p.includes(2), hint: () => [note([3.0, -3.3], 'only φ̇ appears, never φ')] },
    { test: (p, i) => p.includes(1) && i.pot === 'grav', hint: () => [note([3.0, -3.3], 'm g y contains y')] },
    { test: (p, i) => p.includes(0) && i.pot === 'tether', hint: () => [note([3.0, -3.3], '½κx² contains x')] },
  ],
});
probes.push(cycSketch, ignPick);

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
probes.push(pulseSketch, restChoice);

// ═════════════════════════ dynamics.holonomic-constraint ═════════════════════════
// A rod of length 5 pins B to A: B can only sit at distance exactly 5.
const ON5: V2[] = [[5, 0], [-5, 0], [0, 5], [0, -5], [3, 4], [-3, 4], [3, -4], [-3, -4], [4, 3], [-4, 3], [4, -3], [-4, -3]];
const OFF5: V2[] = [[4, 4], [2, 4], [5, 1], [3, 3], [1, 5], [4, 2], [5, 2], [-4, 4], [-2, 4], [-3, 3], [2, -4], [-5, 2], [-1, -5], [4, -4], [-2, -3], [3, -2]];
interface RodI { B: V2; cands: V2[] }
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
    circ([0, 0], 0.3, 'accent', { fill: true }), seg([0, 0], c, 'given', 2, { dash: true }), pt(c, 'given', 7), txt([c[0], c[1] + (c[1] > 4 ? -1.3 : 1.3)], `(${n(c[0])}, ${n(c[1])})`, 15))) }),
  truth: rodTruth,
  reveal: () => [circ([0, 0], 5, 'truth'), truthText([0, 5.9], '|AB| = 5', 18)],
  hints: ({ B }) => [
    [ring([0, 0], 0.5), ring(B, 0.5)],
    [note([3.2, -5.6], 'length stays 5', 16)],
    [{ k: 'arc', c: [0, 0], r: 5, a0: Math.atan2(B[1], B[0]) - 0.5, a1: Math.atan2(B[1], B[0]) + 0.5, role: 'hint' }],
    [seg([0, 0], [3, 0], 'hint', 3), seg([3, 0], [3, 4], 'hint', 3), seg([0, 0], [3, 4], 'hint', 2, { dash: true }), note([1.5, -0.5], '3', 15), note([3.5, 2], '4', 15), note([1.0, 2.4], '5', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !rodTruth(i).includes(k)), hint: () => [note([0, -6.0], 'distance must be exactly 5')] },
    { test: (p, i) => rodTruth(i).some((k) => !p.includes(k)), hint: () => [note([0, -6.0], 'every spot at distance 5')] },
  ],
});

// Which rule involves velocities, not only positions?
type Rule = 'rod' | 'table' | 'wire' | 'sphere' | 'skate' | 'coin';
const HOLO: Rule[] = ['rod', 'table', 'wire', 'sphere'];
const RULE_TXT: Record<Rule, string> = { rod: '|p_1 − p_2| = L', table: 'z = 0', wire: 'y = f(x)', sphere: '|p| = R', skate: 'no sideways slip', coin: 'rolls and turns' };
function ruleCard(k: Rule): Scene2 {
  const els: El2[] = [];
  if (k === 'rod') els.push(seg([-1.2, -0.5], [1.1, 0.6], 'given', 4), pt([-1.2, -0.5], 'given', 7), pt([1.1, 0.6], 'given', 7));
  if (k === 'table') els.push(seg([-1.8, -0.6], [1.8, -0.6], 'fixed', 3), rect(-0.6, -0.6, 0.6, 0.2, 'given'));
  if (k === 'wire') els.push(curve((x) => 0.5 * Math.sin(1.6 * x) - 0.1, -1.8, 1.8, 'fixed', 3), circ([0.4, 0.5 * Math.sin(0.64) - 0.1], 0.2, 'given', { fill: true }));
  if (k === 'sphere') els.push(circ([0, -0.2], 1.0, 'fixed'), pt(polar([0, -0.2], 1.0, 0.8), 'given', 8));
  if (k === 'skate') els.push({ k: 'body', pose: { t: 0.5, x: 0, y: -0.1 }, shape: [[-1, -0.08], [1, -0.08], [1, 0.08], [-1, 0.08]], role: 'given' },
    arr([0, -0.1], polar([0, -0.1], 1.2, 0.5), 'accent', 2.5), arr([0, -0.1], polar([0, -0.1], 0.8, 0.5 + PI / 2), 'fixed', 2, undefined, { dash: true }), txt(polar([0, -0.1], 1.05, 0.5 + PI / 2), '✗', 16, 'given'));
  if (k === 'coin') els.push(seg([-1.8, -0.9], [1.8, -0.9], 'fixed', 2), { k: 'polyline', pts: xsOf(0, 2 * PI, 25).map((a): V2 => [0.25 * Math.cos(a), -0.15 + 0.7 * Math.sin(a)]), closed: true, fill: true, role: 'given', width: 2 },
    arr([0.4, -0.15], [1.4, 0.2], 'accent', 2.5), ...spin([0, -0.15], 0.95, 1.9, 3.4, 'fixed', undefined, 1.8));
  return scene2([-2, -1.8, 2, 1.8], ...els, txt([0, 1.45], RULE_TXT[k], 15, 'accent'));
}
interface RuleI { kinds: Rule[]; answer: number }
const ruleChoice = defineProbe<RuleI, number>({
  id: 'dynamics.holonomic-constraint/not-position-only', concept: 'dynamics.holonomic-constraint', pattern: 'pick-picture', prompt: 'Which rule is not about positions only?', difficulty: 2,
  generate: (r) => {
    const hol = r.shuffle([...HOLO]).slice(0, 3);
    const { options, answer } = shuffled<Rule>(r, r.pick(['skate', 'coin'] as const), hol);
    return { kinds: options, answer };
  },
  scene: () => scene2([-6, -3.2, 6, 3.2],
    txt([0, 1.7], 'g(q) = 0 ?', 34), txt([0, 0.6], 'positions only', 18, 'fixed'),
    curve((x) => -1.6 + 0.35 * Math.sin(1.2 * x), -4.5, 4.5, 'fixed', 3), pt([1.2, -1.6 + 0.35 * Math.sin(1.44)], 'given', 9), txt([-3.6, -2.4], 'allowed set', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map(ruleCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([0, -2.8], `${LET[i.answer]}: limits velocity`, 18)],
  hints: (i) => {
    const hol = i.kinds.filter((k) => HOLO.includes(k));
    return [
      [box([0, 1.7], 4.2, 1.1)],
      [note([0, -0.3], 'look for velocity', 16)],
      [note([-3.6, 2.6], `${RULE_TXT[hol[0]!]}: positions`, 14)],
      [note([3.6, 2.6], `${RULE_TXT[hol[1]!]}: positions`, 14)],
    ];
  },
  misconceptions: optMis<RuleI>(4, (i, k) => i.kinds[k]!, {
    rod: () => [note([0, -2.8], 'a distance: positions only')],
    table: () => [note([0, -2.8], 'a height: positions only')],
    wire: () => [note([0, -2.8], 'a curve: positions only')],
    sphere: () => [note([0, -2.8], 'a radius: positions only')],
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
  reveal: (i) => { const P = wireP(i), a = wireN(i); return [seg(polar(P, 1.8, a + PI), polar(P, 1.8, a), 'truth', 3), truthArrow(P, polar(P, 1.5, a), '∇g')]; },
  hints: (i) => {
    const P = wireP(i), a = wireN(i), t = a - PI / 2, u = polar([0, 0], 0.4, t), v = polar([0, 0], 0.4, a);
    return [
      [ring(P, 0.55)],
      [note([P[0], P[1] - 1.0 * Math.sign(Math.sin(a)) - 0.2], '⊥ to the wire', 15)],
      [seg(polar(P, 2.2, t + PI), polar(P, 2.2, t), 'hint', 3, { dash: true }), note(polar(P, 2.6, t), 'tangent', 14)],
      [poly([[P[0] + u[0]!, P[1] + u[1]!], [P[0] + u[0]! + v[0]!, P[1] + u[1]! + v[1]!], [P[0] + v[0]!, P[1] + v[1]!]], 'hint', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lineErr(p, wireN(i) + PI / 2) < 12 * DEG, hint: () => [note([0, -3.6], 'force ⊥ the motion')] },
    { test: (p) => lineErr(p, PI / 2) < 8 * DEG, hint: () => [note([0, -3.6], 'not gravity: ⊥ the wire')] },
  ],
});

// A mass on a circle speeds up steadily: the rod's (constraint) pull is m v²/R, a parabola in t.
interface CircI { m: 1 | 2; R: 1 | 2; a: 1 | 2 }
const circFmax = ({ m, R, a }: CircI) => (m * a * a * 9) / R;
const circTruth = (i: CircI) => xsOf(0, 9, 25).map((X) => ((i.m * i.a * i.a * (X / 3) ** 2) / i.R) * (6 / circFmax(i)));
const circSketch = defineProbe<CircI, number[]>({
  id: 'dynamics.constraint-forces/sketch-rod-pull', concept: 'dynamics.constraint-forces', pattern: 'sketch-curve', prompt: 'Sketch the rod’s pull over 3 s.', difficulty: 3,
  generate: (r) => {
    for (;;) { const i = { m: r.pick([1, 2] as const), R: r.pick([1, 2] as const), a: r.pick([1, 2] as const) }; if (circFmax(i) <= 36) return i; }
  },
  scene: (i) => {
    const C: V2 = [-5, 3.3], P = polar(C, 2, 0.5), F = circFmax(i);
    return scene2([-8.6, -1.4, 12.4, 8.3],
      circ(C, 2, 'fixed', { dash: true }), seg(C, P, 'given', 3), circ(C, 0.12, 'given', { fill: true }), circ(P, 0.28, 'given', { fill: true }),
      arr(P, polar(P, 1.5, 0.5 + PI / 2), 'accent', 2.5, i.a === 1 ? 'v = t' : `v = ${i.a}t`), txt([-5, 6.4], 'top view', 14, 'fixed'),
      txt([-5, 0.4], `m = ${i.m} kg, R = ${i.R} m`, 15),
      ...axes(9, 0, 0, 6.8, 't (s)', 'pull (N)', [1, 2, 3].map((t) => ({ at: 3 * t, label: String(t) })), [{ at: 3, label: n(F / 2) }, { at: 6, label: n(F) }]),
      seg([0, 6], [9, 6], 'fixed', 1, { dash: true, opacity: 0.5 }));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 9, samples: 25, yMin: -0.2, yMax: 6.6 }),
  truth: circTruth,
  judge: sketchJudge(circTruth, 0.6),
  reveal: (i) => [poly(xsOf(0, 9, 25).map((X, k): V2 => [X, circTruth(i)[k]!]), 'truth', 3.5), truthText([4.2, 4.6], 'm v²/R', 18)],
  hints: (i) => [
    [ring(lerp2([-5, 3.3], polar([-5, 3.3], 2, 0.5), 0.5), 0.6), note([-5, -0.4], 'rod pulls inward', 14)],
    [note([-5, 7.3], 'pull = m v²/R', 16)],
    [mark([0, 0], '0 at start')],
    [mark([4.5, circTruth(i)[12]!], `t = 1.5: ${n(circFmax(i) / 4)} N`)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(0, 9, 25).map((X) => (X / 9) * 6)) < 0.6, hint: () => [note([4.5, 7.6], 'v² grows faster than v')] },
    { test: (p) => std(p) < 0.6, hint: () => [note([4.5, 7.6], 'faster needs more pull')] },
  ],
});
probes.push(wireForce, circSketch);

// ═════════════════════════ dynamics.generalized-coordinates ═════════════════════════
// How many numbers fix every point? 2 per planar mass, minus one per rod / rail / hoop.
type Sys = 'pend' | 'double' | 'triple' | 'hoop' | 'dumbbell' | 'cart' | 'triangle' | 'twofree';
const SYS: Record<Sys, { n: number; k: number; name: string }> = {
  pend: { n: 1, k: 1, name: 'pendulum' }, double: { n: 2, k: 2, name: 'double pendulum' }, triple: { n: 3, k: 3, name: 'triple pendulum' },
  hoop: { n: 1, k: 1, name: 'bead on hoop' }, dumbbell: { n: 2, k: 1, name: 'free dumbbell' }, cart: { n: 2, k: 2, name: 'cart + pendulum' },
  triangle: { n: 3, k: 3, name: 'rigid triangle' }, twofree: { n: 2, k: 0, name: 'two free balls' },
};
/** Draw a planar system; returns elements and the mass positions. */
function sysDraw(s: Sys): { els: El2[]; masses: V2[] } {
  const P: V2 = [0, 2.6], els: El2[] = [], masses: V2[] = [];
  const chain = (angles: number[], L: number) => { let a = P; els.push(...mount(P, 1.0)); for (const t of angles) { const b = polar(a, L, -PI / 2 + t); els.push(seg(a, b, 'given', 3)); masses.push(b); a = b; } };
  if (s === 'pend') chain([0.5], 3);
  if (s === 'double') chain([0.4, 0.9], 2.2);
  if (s === 'triple') chain([0.3, 0.8, -0.2], 1.6);
  if (s === 'hoop') { els.push(circ([0, 0], 2.3, 'fixed'), ...mount([0, 2.3], 0.8)); masses.push(polar([0, 0], 2.3, -0.6)); }
  if (s === 'dumbbell') { const a: V2 = [-1.6, -0.6], b: V2 = [1.4, 1.0]; els.push(seg(a, b, 'given', 3)); masses.push(a, b); }
  if (s === 'cart') { els.push(seg([-4, 1.4], [4, 1.4], 'fixed', 2), rect(-1.4, 1.4, 0.6, 2.4, 'given')); const c: V2 = [-0.4, 1.9], b = polar(c, 2.6, -PI / 2 + 0.6); els.push(seg(c, b, 'given', 3)); masses.push(c, b); }
  if (s === 'triangle') { const a: V2 = [-1.8, -1], b: V2 = [1.8, -0.6], c: V2 = [0, 1.8]; els.push(seg(a, b, 'given', 3), seg(b, c, 'given', 3), seg(c, a, 'given', 3)); masses.push(a, b, c); }
  if (s === 'twofree') { masses.push([-1.6, 0.4], [1.5, -0.8]); }
  for (const m of masses) els.push(circ(m, s === 'cart' && m === masses[0] ? 0.12 : 0.3, 'given', { fill: true }));
  return { els, masses };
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
    const { masses } = sysDraw(s);
    return [
      masses.map((m) => ring(m, 0.55)),
      [note([4.4, 2.3], '2 numbers per mass', 14)],
      [note([4.4, 1.6], 'each rod, rail: −1', 14)],
      [note([0, -3.3], `2·${SYS[s].n} − ? = ?`, 18)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === 2 * SYS[s].n && SYS[s].k > 0, hint: () => [note([0, -3.3], 'each rod removes one number')] },
    { test: (p, { s }) => p === SYS[s].n && SYS[s].n !== 2 * SYS[s].n - SYS[s].k, hint: () => [note([0, -3.3], 'a free mass needs two')] },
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

// Which coordinates fail to pin down a single pose?
type CoordK = 'armAng' | 'armTip' | 'pendAng' | 'pendX' | 'hoopAng' | 'hoopH' | 'cartXT';
const UNIQUE: CoordK[] = ['armAng', 'pendAng', 'hoopAng', 'cartXT'];
const COORD_TXT: Record<CoordK, string> = { armAng: 'θ_1, θ_2', armTip: 'tip x, y', pendAng: 'angle θ', pendX: 'bob x', hoopAng: 'angle q', hoopH: 'height h', cartXT: 'x, θ' };
function coordCard(k: CoordK): Scene2 {
  const els: El2[] = [];
  if (k === 'armAng' || k === 'armTip') {
    const p = arm2([-1.6, -1.4], 1.7, 1.5, 0.5, 1.2);
    els.push(armEl(p, 'given', 8));
    if (k === 'armAng') els.push(...spin(p[0]!, 0.6, 0, 0.5, 'accent', undefined, 2), ...spin(p[1]!, 0.5, 0.5, 1.7, 'accent', undefined, 2));
    else els.push(seg(p[2]!, [p[2]![0], -1.4], 'accent', 1.5, { dash: true }), seg(p[2]!, [-1.6, p[2]![1]], 'accent', 1.5, { dash: true }));
  }
  if (k === 'pendAng' || k === 'pendX') {
    const P: V2 = [0, 1.2], b = polar(P, 2.1, -PI / 2 + 0.7);
    els.push(...mount(P), seg(P, b, 'given', 3), circ(b, 0.22, 'given', { fill: true }), seg(P, [0, -1.0], 'fixed', 1, { dash: true }));
    if (k === 'pendAng') els.push(...spin(P, 0.9, -PI / 2, -PI / 2 + 0.7, 'accent', undefined, 2));
    else els.push(arr([0, b[1] - 0.45], [b[0], b[1] - 0.45], 'accent', 2));
  }
  if (k === 'hoopAng' || k === 'hoopH') {
    const b = polar([0, 0], 1.4, -PI / 2 + 1.0);
    els.push(circ([0, 0], 1.4, 'fixed'), circ(b, 0.2, 'given', { fill: true }), seg([-1.8, -1.4], [1.8, -1.4], 'fixed', 1));
    if (k === 'hoopAng') els.push(seg([0, 0], b, 'given', 1.2), ...spin([0, 0], 0.6, -PI / 2, -PI / 2 + 1.0, 'accent', undefined, 2));
    else els.push(arr([b[0] + 0.45, -1.4], [b[0] + 0.45, b[1]], 'accent', 2));
  }
  if (k === 'cartXT') {
    els.push(seg([-1.9, 0.3], [1.9, 0.3], 'fixed', 2), rect(-0.9, 0.3, 0.3, 0.9, 'given'));
    const c: V2 = [-0.3, 0.6], b = polar(c, 1.6, -PI / 2 + 0.5);
    els.push(seg(c, b, 'given', 2.5), circ(b, 0.2, 'given', { fill: true }), arr([-1.9, 1.15], [-0.3, 1.15], 'accent', 2), ...spin(c, 0.6, -PI / 2, -PI / 2 + 0.5, 'accent', undefined, 2));
  }
  return scene2([-2.1, -1.9, 2.1, 1.9], ...els, txt([1.3, 1.55], COORD_TXT[k], 15, 'accent'));
}
interface CoordI { kinds: CoordK[]; answer: number }
const coordChoice = defineProbe<CoordI, number>({
  id: 'dynamics.generalized-coordinates/not-unique', concept: 'dynamics.generalized-coordinates', pattern: 'pick-picture', prompt: 'Whose numbers allow two different poses?', difficulty: 3,
  generate: (r) => {
    const { options, answer } = shuffled<CoordK>(r, r.pick(['armTip', 'hoopH', 'pendX'] as const), r.shuffle([...UNIQUE]).slice(0, 3));
    return { kinds: options, answer };
  },
  scene: () => {
    const p = arm2([-1.5, -1.6], 2.2, 1.9, 0.6, 1.0);
    return scene2([-6, -3, 6, 3.2], armEl(p, 'given', 12), ...spin(p[0]!, 0.8, 0, 0.6, 'accent'), ...spin(p[1]!, 0.7, 0.6, 1.6, 'accent'),
      txt([3.4, 1.4], 'θ_1, θ_2 → one pose ✓', 18), txt([3.4, 0.5], 'good coordinates', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map(coordCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([3.4, -1.6], `${LET[i.answer]}: two poses fit`, 18)],
  hints: () => [
    [box([3.4, 1.4], 5.4, 0.8)],
    [note([3.4, -0.4], 'same numbers, 2 poses?', 15)],
    [circ([-4.3, 1.3], 0.9, 'hint'), seg([-5.5, 1.8], [-3.1, 1.8], 'hint', 2), note([-4.3, 2.7], 'one height', 13)],
    [mark(polar([-4.3, 1.3], 0.9, Math.asin(0.5 / 0.9))), mark(polar([-4.3, 1.3], 0.9, PI - Math.asin(0.5 / 0.9))), note([-4.3, -0.1], 'two spots', 13)],
  ],
  misconceptions: optMis<CoordI>(4, (i, k) => i.kinds[k]!, {
    armAng: () => [note([0, -2.6], 'angles fix every point')],
    pendAng: () => [note([0, -2.6], 'one angle, one place')],
    hoopAng: () => [note([0, -2.6], 'one angle, one place')],
    cartXT: () => [note([0, -2.6], 'x and θ fix both')],
  }),
});
probes.push(dofCount, hoopPlace, coordChoice);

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
  live: (_i, p) => (Math.abs(p) < 0.1 ? [] : [...spin(PUSH_P, 1.3, -PI / 2 - Math.sign(p) * 0.2, -PI / 2 + Math.sign(p) * (0.2 + 0.28 * Math.abs(p)), 'pred', `Υ = ${n(p)}`, 3)]),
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
      [seg(J, lerp2(J, p[2]!, 0.5), 'hint', 3, { dash: true })],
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
    return scene2([-5.4, -3.6, 5.4, 4.2], ...mount(LAG_P, 1.0), seg(LAG_P, B, 'given', 3), circ(B, 0.3, 'given', { fill: true }),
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
      [seg([B[0] + 0.6 * i.side, LAG_P[1] - LAG_R], [B[0] + 0.6 * i.side, B[1]], 'hint', 3), note([B[0] + 1.6 * i.side, (B[1] + LAG_P[1] - LAG_R) / 2], `h = ${n(h)} m`, 14)],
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

// Bead on a spinning hoop: from L, the bead swings about the balance angle cos θ* = g/(RΩ²) (or 0 if slow).
interface HoopSpinI { Om: 3 | 6 | 7; th0: number }
const HS_GR = 25; // g/R with R = 0.4 m
const hsRun = ({ Om, th0 }: HoopSpinI) => {
  const s = simulate((_t, [th, w]) => [w!, Math.sin(th!) * (Om * Om * Math.cos(th!) - HS_GR)], [th0 * DEG, 0], 2, 1 / 150);
  return xsOf(0, 300, 31).map((j) => s[Math.round(j)]!.x[0]! / DEG / 30);
};
const hsStar = ({ Om }: HoopSpinI) => (Om * Om > HS_GR ? Math.acos(HS_GR / (Om * Om)) / DEG : 0);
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
  judge: sketchJudge(hsRun, 0.5),
  reveal: (i) => [poly(hsRun(i).map((y, k): V2 => [k * 0.4, y]), 'truth', 3.5), ...(hsStar(i) ? [truthText([10.5, hsStar(i) / 30 + 0.45], 'swings about θ*', 14)] : [truthText([10.5, 1.4], 'swings about 0', 14)])],
  hints: (i) => [
    [ring(polar(HS_C, 2.1, -PI / 2 + i.th0 * DEG), 0.45), note([HS_C[0], HS_C[1] - 3.3], 'released at rest', 14)],
    [note([6, 4.6], i.Om * i.Om > HS_GR ? 'Ω² > g/R: flung outward' : 'Ω² < g/R: falls back', 15)],
    [seg([0, hsStar(i) / 30], [12, hsStar(i) / 30], 'hint', 2.5, { dash: true }), note([12.9, hsStar(i) / 30], 'balance', 13)],
    [poly(hsRun(i).slice(0, 5).map((y, k): V2 => [k * 0.4, y]), 'hint', 3, { dash: true })],
  ],
  misconceptions: [
    { test: (p) => std(p) < 0.2, hint: () => [note([6, -1.8], 'θ₀ is not a balance point')] },
    { test: (p, i) => i.Om * i.Om > HS_GR && Math.max(...p) < i.th0 / 30 + 0.4, hint: () => [note([6, -1.8], 'fast spin flings it outward')] },
    { test: (p, i) => i.Om * i.Om < HS_GR && Math.max(...p) > i.th0 / 30 + 0.7, hint: () => [note([6, -1.8], 'slow spin: gravity wins')] },
  ],
});

// The recipe, in order.
const LAG_TILES = ['choose q', 'write T, V', 'L = T − V', 'take ∂L/∂q̇, ∂L/∂q', 'd/dt(∂L/∂q̇) − ∂L/∂q = Υ'];
interface StepsI { shown: number[]; sys: 0 | 1 }
const stepsOrder = defineProbe<StepsI, number[]>({
  id: 'dynamics.lagrange-equations/recipe-order', concept: 'dynamics.lagrange-equations', pattern: 'order-steps', prompt: 'Order the steps to the equations.', difficulty: 1,
  generate: (r) => ({ shown: scramble(r, 5), sys: r.pick([0, 1] as const) }),
  scene: ({ sys }) => scene2([-7, -3.4, 7, 3.6],
    ...(sys === 0
      ? [...mount([0, 3.2], 0.9), seg([0, 3.2], polar([0, 3.2], 2.2, -PI / 2 + 0.5), 'given', 3), circ(polar([0, 3.2], 2.2, -PI / 2 + 0.5), 0.25, 'given', { fill: true }),
        ...spin([0, 3.2], 0.8, -PI / 2, -PI / 2 + 0.5, 'accent'), txt([0.4, 1.9], 'q = θ', 15, 'accent')]
      : [seg([-3, 0.6], [3, 0.6], 'fixed', 2), seg([-3, 0.6], [-3, 2.4], 'fixed', 3), poly(springPts([-3, 1.2], [-0.4, 1.2]), 'given', 2), rect(-0.4, 0.6, 1.0, 1.8, 'given'), arr([-0.4, 2.2], [0.6, 2.2], 'accent', 2, 'q = x')]),
    ...[0, 1, 2, 3, 4].flatMap((k): El2[] => [rect(-6.4 + k * 2.7, -2.6, -4.4 + k * 2.7, -1.2, 'fixed', false, 1.5), txt([-5.4 + k * 2.7, -1.9], String(k + 1), 18, 'fixed'),
      ...(k < 4 ? [arr([-4.3 + k * 2.7, -1.9], [-3.8 + k * 2.7, -1.9], 'fixed', 1.5)] : [])])),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => LAG_TILES[k]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: () => LAG_TILES.map((_, k) => truthText([-5.4 + k * 2.7, -3.0], String(k + 1) + ' ✓', 14)),
  hints: () => [
    [ring([0, 1.8], 1.6), note([3.6, 3.0], 'start: the picture', 14)],
    [note([-2.7, -0.6], 'energies before L', 14)],
    [note([4.0, -0.6], 'derivatives last', 14)],
    [note([-5.4, -1.5], 'choose q', 12), note([-2.7, -1.5], 'T, V', 12)],
  ],
  misconceptions: [
    { test: (p, { shown }) => shown[p[0]!] !== 0, hint: () => [note([0, 3.2], 'first pick the coordinates')] },
    { test: (p, { shown }) => p.findIndex((j) => shown[j] === 2) < p.findIndex((j) => shown[j] === 1), hint: () => [note([0, 3.2], 'L needs T and V')] },
  ],
});
probes.push(eomChoice, hsSketch, stepsOrder);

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
      [seg([0, 0], [i.F[0] * 1.6, i.F[1] * 1.6], 'hint', 2, { dash: true }), note([-3.6, 3.3], 'same way as F', 14)],
      [note([-3.6, 2.6], 'm a = F', 16)],
      [arr([0, 0], [a[0], 0], 'hint', 3, 'a_x')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] - i.F[0], p[1] - i.F[1]) < 0.3, hint: () => [note([0, -3.6], 'divide the force by m')] },
    { test: (p, i) => Math.hypot(p[0] - i.F[0] * i.m, p[1] - i.F[1] * i.m) < 0.3, hint: () => [note([0, -3.6], 'a = F ÷ m, not ×')] },
    { test: (p, i) => p[0] * i.F[0] + p[1] * i.F[1] < 0, hint: () => [note([0, -3.6], 'a points along F')] },
  ],
});
probes.push(momSketch, accArrow);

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
probes.push(sphChoice, coneAngle, turnAngle);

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
// Equal bobs (1 kg) and links (1 m); φ₁, φ₂ are angles from the vertical.
const dpF = (_t: number, [p1, p2, w1, w2]: number[]) => {
  const d = p1! - p2!, den = 3 - Math.cos(2 * d);
  const a1 = (-G * 3 * Math.sin(p1!) - G * Math.sin(p1! - 2 * p2!) - 2 * Math.sin(d) * (w2! * w2! + w1! * w1! * Math.cos(d))) / den;
  const a2 = (2 * Math.sin(d) * (w1! * w1! * 2 + G * 2 * Math.cos(p1!) + w2! * w2! * Math.cos(d))) / den;
  return [w1!, w2!, a1, a2];
};
const dpRun = (phi2: number) => { const s = simulate(dpF, [0, phi2 * DEG, 0, 0], 3, 0.005); return xsOf(0, 600, 61).map((j) => s[Math.round(j)]!.x[0]!); };
type Dpc = 'true' | 'flat' | 'mirror' | 'cos';
interface DpI { phi2: number; kinds: Dpc[]; answer: number }
function dpCard(k: Dpc, i: DpI): Scene2 {
  const th = dpRun(i.phi2), A = Math.max(...th.map(Math.abs)), sg = Math.sign(i.phi2);
  const ys = th.map((v, j) => (k === 'true' ? v : k === 'mirror' ? -v : k === 'flat' ? 0 : sg * A * Math.cos(Math.sqrt(G) * j * 0.05)) / A);
  return scene2([-0.4, -1.5, 6.4, 1.5], arr([0, 0], [6.2, 0], 'fixed', 1.2), seg([0, -1.3], [0, 1.3], 'fixed', 1.2), txt([6.1, -0.35], 't', 12, 'fixed'), txt([0.35, 1.3], 'θ₁', 12, 'fixed'),
    poly(ys.map((y, j): V2 => [j * 0.1, 1.15 * y]), 'given', 2.5));
}
const DP_P: V2 = [0, 3.2];
const dpChoice = defineProbe<DpI, number>({
  id: 'dynamics.double-pendulum/upper-angle', concept: 'dynamics.double-pendulum', pattern: 'pick-picture', prompt: 'Which curve is the upper angle θ₁(t)?', difficulty: 3,
  generate: (r) => {
    const { options, answer } = shuffled<Dpc>(r, 'true', ['flat', 'mirror', 'cos']);
    return { phi2: r.sign() * r.pick([20, 30]), kinds: options, answer };
  },
  scene: (i) => {
    const U: V2 = [0, 1.0], B = polar(U, 2.2, -PI / 2 + i.phi2 * DEG);
    return scene2([-6, -1.9, 6, 3.6], ...mount(DP_P, 1.0), seg(DP_P, U, 'given', 3), seg(U, B, 'given', 3), circ(U, 0.25, 'given', { fill: true }), circ(B, 0.25, 'given', { fill: true }),
      seg(U, [0, -1.4], 'fixed', 1, { dash: true }), txt([-0.9, 2.1], 'θ₁ = 0', 15), txt([B[0] + 1.0 * Math.sign(i.phi2), B[1] + 0.3], `θ₂ = ${Math.abs(i.phi2)}°`, 15, 'accent'),
      txt([-4, 2.8], 'released at rest', 15), txt([-4, 2.1], 'equal bobs, links', 13, 'fixed'), txt([4, 2.8], 'θ₁ over 3 s?', 18));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => dpCard(k, i)) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([4, 1.6], `${LET[i.answer]}: tugged, then wobbles`, 15)],
  hints: (i) => [
    [ring([0, 1.0], 0.5), note([-4, 1.3], 'at rest, at 0', 14)],
    [nudge([0.3 * Math.sign(i.phi2), 1.0], [1.4 * Math.sign(i.phi2), 1.0], 'tugged this way')],
    [note([4, 0.6], 'starts flat at 0', 14)],
    [note([4, -0.1], 'two rhythms mix', 14)],
  ],
  misconceptions: optMis<DpI>(4, (i, k) => i.kinds[k]!, {
    flat: () => [note([0, -1.6], 'the lower bob tugs it')],
    mirror: () => [note([0, -1.6], 'pulled toward the lower bob')],
    cos: () => [note([0, -1.6], 'θ₁ starts at 0, at rest')],
  }),
});

// Normal modes: in step (slow, ω² ≈ 0.59 g/l) vs opposed (fast, ω² ≈ 3.41 g/l).
type Mode = 'inStep' | 'opposed' | 'single' | 'half';
const MODE_W2: Record<Mode, number> = { inStep: 2 - Math.SQRT2, opposed: 2 + Math.SQRT2, single: 1, half: 2 };
const MODE_TXT: Record<Mode, string> = { inStep: 'in step', opposed: 'opposed', single: 'single, l', half: 'single, l/2' };
function modeCard(k: Mode): Scene2 {
  const P: V2 = [0, 0.3], a = 14 * DEG, els: El2[] = [...mount(P, 0.6)];
  if (k === 'inStep' || k === 'opposed') {
    const U = polar(P, 1, -PI / 2 + a), B = polar(U, 1, -PI / 2 + (k === 'inStep' ? 1 : -1) * Math.SQRT2 * a);
    els.push(seg(P, U, 'given', 2.5), seg(U, B, 'given', 2.5), circ(U, 0.11, 'given', { fill: true }), circ(B, 0.11, 'given', { fill: true }));
  } else { const B = polar(P, k === 'single' ? 1 : 0.5, -PI / 2 + a); els.push(seg(P, B, 'given', 2.5), circ(B, 0.11, 'given', { fill: true })); }
  return scene2([-1.6, -2.2, 1.6, 0.7], ...els, seg(P, [0, -2.0], 'fixed', 1, { dash: true }), txt([1.0, -1.9], MODE_TXT[k], 13, 'accent'));
}
interface ModeI { fast: boolean; kinds: Mode[]; answer: number }
const modeChoice = defineProbe<ModeI, number>({
  id: 'dynamics.double-pendulum/mode-speed', concept: 'dynamics.double-pendulum', pattern: 'pick-picture', prompt: 'Which release swings as the label says?', difficulty: 3,
  generate: (r) => {
    const fast = r() < 0.5, right: Mode = fast ? 'opposed' : 'inStep';
    const { options, answer } = shuffled<Mode>(r, right, (['inStep', 'opposed', 'single', 'half'] as Mode[]).filter((k) => k !== right));
    return { fast, kinds: options, answer };
  },
  scene: (i) => scene2([-6, -3, 6, 3], txt([0, 1.6], i.fast ? 'fastest swing?' : 'slowest swing?', 34, 'accent'),
    txt([0, 0.3], 'equal links, bobs', 16, 'fixed'), txt([0, -0.6], 'small release', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map(modeCard) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([0, -1.9], `ω² = ${n(MODE_W2[i.kinds[i.answer]!])} g/l`, 20)],
  hints: (i) => [
    [box([0, 1.6], 6.6, 1.2)],
    [note([-3.6, -1.6], 'shorter pendulum: faster', 14)],
    [note([3.6, -1.6], 'in step: long', 14)],
    [note([0, -2.5], 'opposed: links fight', 14)],
  ],
  misconceptions: optMis<ModeI>(4, (i, k) => i.kinds[k]!, {
    inStep: () => [note([0, -2.0], 'in step acts long: slow')],
    opposed: () => [note([0, -2.0], 'opposed links snap back fast')],
    single: (i) => [note([0, -2.0], i.fast ? 'opposed beats a single' : 'in step outlasts it')],
    half: (i) => [note([0, -2.0], i.fast ? 'opposed beats it' : 'short means fast')],
  }),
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
probes.push(rollSpin, barKE);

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
  scene: ({ dots }) => scene2([-3.6, -3, 3.6, 3], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    rect(-2.6, -2.6, 2.6, 2.6, 'fixed', true, 1, { opacity: 0.4 }),
    circ([0, 0], 0.16, 'accent'), pt([0, 0], 'accent', 3), txt([-0.8, 0.35], 'z ⊙', 14, 'accent'),
    ...dots.flatMap((d): El2[] => [circ(d.p, d.m === 2 ? 0.24 : 0.16, 'given', { fill: true }), txt([d.p[0] + 0.35, d.p[1] + 0.32], `${d.m} kg`, 13)]),
    txt([2.6, 2.85], 'light plate', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 50, step: 1, start: 0, display: 'slider' }),
  truth: izz,
  reveal: (i) => [truthText([0, -2.85], `I_zz = ${i.dots.map((d) => `${d.m}·${d.p[0] ** 2 + d.p[1] ** 2}`).join(' + ')} = ${izz(i)}`, 17)],
  hints: ({ dots }) => [
    [ring([0, 0], 0.4)],
    [note([-2.4, 2.85], 'I_zz = Σ m r²', 15)],
    [seg([0, 0], dots[0]!.p, 'hint', 2.5), note(lerp2([0, 0], dots[0]!.p, 0.5), 'r', 15)],
    dots.map((d) => note([d.p[0] + 0.35, d.p[1] - 0.35], `r² = ${d.p[0] ** 2 + d.p[1] ** 2}`, 12)),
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
  reveal: (i) => [truthArrow([0, 0], lwL(i), 'L = Iω')],
  hints: (i) => [
    [box([6.4, 3.0], 1.9, 1.5)],
    [note([6.4, 1.2], 'L = I ω', 16)],
    [arr([0, 0], [i.a * i.w[0], i.b * i.w[0]], 'hint', 3, `ω_x·col 1`)],
    [note([6.4, 0.5], `L_x = ${i.a}·${pw(i.w[0])} + ${i.b}·${pw(i.w[1])}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(cross2(p, i.w)) < 0.3 && Math.hypot(p[0], p[1]) > 0.3, hint: () => [note([0, -4.3], 'off-diagonals tilt L away')] },
    { test: (p, i) => Math.hypot(p[0] - i.a * i.w[0], p[1] - i.d * i.w[1]) < 0.3, hint: () => [note([0, -4.3], 'include the off-diagonal entries')] },
  ],
});
probes.push(izzDots, moveEntries, lwArrow);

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
  reveal: (i) => [...boxAxisEls(i.d, i.kinds[i.answer]!, 'truth').slice(-2), truthText([0, -2.25], `I = m(${i.d.filter((_, k) => k !== i.kinds[i.answer]).map((x) => `${x}²`).join(' + ')})/12`, 17)],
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
  reveal: (i) => [truthText([-2.4, 2.15], `${n(SOLID_K[i.a] * 40)}/40 m w²`, 15), truthText([2.4, 2.15], `${n(SOLID_K[i.b] * 40)}/40 m w²`, 15)],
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
// KE = ½ Vᵀ G V with G = diag(I, m·1) in a principal frame at the COM and V = (ω, v).
interface GkI { I: V3; m: 1 | 2; V: number[] }
const gkG = ({ I, m }: GkI) => [I[0], I[1], I[2], m, m, m];
const gkKE = (i: GkI) => 0.5 * gkG(i).reduce((s, g, k) => s + g * i.V[k]! ** 2, 0);
const gkRows = (i: GkI) => gkG(i).map((g, r) => [0, 1, 2, 3, 4, 5].map((c) => (c === r ? g : 0)));
const gkProbe = defineProbe<GkI, number>({
  id: 'dynamics.generalized-inertia-matrix/kinetic-energy', concept: 'dynamics.generalized-inertia-matrix', pattern: 'set-value', prompt: 'Set the kinetic energy ½VᵀGV.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const I: V3 = [r.int(1, 3), r.int(1, 3), r.int(1, 3)], m = r.pick([1, 2] as const), V = [0, 0, 0, 0, 0, 0];
      const ks = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, r.pick([2, 3]));
      if (!ks.some((k) => k < 3) || !ks.some((k) => k >= 3)) continue;
      for (const k of ks) V[k] = r.pick([-2, -1, 1, 2]);
      const i = { I, m, V }, ke = gkKE(i);
      if (ke >= 2 && ke <= 14) return i;
    }
  },
  scene: (i) => scene2([-6.4, -3.4, 6.4, 3.4],
    txt([-5.0, 0], 'G =', 22), { k: 'matrix', at: [-4.4, 1.0], rows: gkRows(i), cell: 30 },
    txt([0.2, 0], 'V =', 22), { k: 'matrix', at: [0.8, 1.0], rows: i.V.map((v) => [v]), cell: 30 },
    txt([2.1, 0.5], 'ω part', 13, 'accent'), txt([2.1, -0.5], 'v part', 13, 'accent'), seg([1.6, 0], [2.6, 0], 'fixed', 1, { dash: true }),
    txt([4.8, 2.6], 'COM frame', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'slider' }),
  truth: gkKE,
  reveal: (i) => [truthText([0, -2.95], `½(${gkG(i).flatMap((g, k) => (i.V[k] ? [`${g}·${i.V[k]! ** 2}`] : [])).join(' + ')}) = ${n(gkKE(i))}`, 18)],
  hints: (i) => [
    [box([-3.35, 0], 2.5, 2.4)],
    [note([4.8, 1.6], 'G diagonal here', 14)],
    [note([4.8, 0.8], 'KE = ½Σ G_kk V_k²', 14)],
    [note([4.8, 0], `rot: ½·${i.I.reduce((s, g, k) => s + g * i.V[k]! ** 2, 0)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, 2 * gkKE(i), 0.01), hint: () => [note([0, -2.95], 'keep the ½')] },
    { test: (p, i) => near(p, 0.5 * gkG(i).reduce((s, g, k) => s + g * Math.abs(i.V[k]!), 0), 0.01) && !near(p, gkKE(i), 0.01), hint: () => [note([0, -2.95], 'square each speed')] },
    { test: (p, i) => near(p, 0.5 * i.V.reduce((s, v) => s + v * v, 0), 0.01) && !near(p, gkKE(i), 0.01), hint: () => [note([0, -2.95], 'weight by G entries')] },
  ],
});

// Which 6×6 patterns can a G_b at the COM have? Symmetric I block, zero coupling, m·1 block.
type GPat = 'full' | 'diag' | 'coupled' | 'asym' | 'massfull';
const GPAT_OK: Record<GPat, boolean> = { full: true, diag: true, coupled: false, asym: false, massfull: false };
const gpatOn = (k: GPat) => (i: number, j: number) => {
  if (i < 3 && j < 3) return k === 'diag' ? i === j : k === 'asym' ? i === j || j > i : true;
  if (i >= 3 && j >= 3) return k === 'massfull' ? true : i === j;
  return k === 'coupled' && i !== j - 3 && j !== i - 3;
};
const gpatCard = (k: GPat): Scene2 => scene2([-0.5, -3.4, 3.5, 0.4], ...cellGrid(6, [0, 0], 0.5, gpatOn(k), 'accent', 3));
interface GpI { kinds: GPat[] }
const gpTruth = (i: GpI) => i.kinds.flatMap((k, j) => (GPAT_OK[k] ? [j] : []));
const gpProbe = defineProbe<GpI, number[]>({
  id: 'dynamics.generalized-inertia-matrix/pattern', concept: 'dynamics.generalized-inertia-matrix', pattern: 'pick-picture', prompt: 'Pick every possible G_b at the COM.', difficulty: 3,
  generate: (r) => ({ kinds: r.shuffle(r.shuffle(['full', 'diag', 'coupled', 'asym', 'massfull'] as GPat[]).slice(0, 4)) }),
  scene: () => scene2([-5.2, -3.6, 5.2, 3.0],
    ...cellGrid(6, [-1.8, 2.3], 0.6, (i, j) => (i < 3 && j < 3) || (i >= 3 && j >= 3 && i === j), 'given', 3),
    txt([-3.4, 1.4], 'ω rows', 13, 'fixed'), txt([-3.4, -0.4], 'v rows', 13, 'fixed'),
    txt([3.6, 2.0], 'shaded: nonzero', 14, 'fixed'), txt([3.6, 1.3], 'frame at COM', 14, 'fixed'),
    { k: 'body', pose: { t: 0.3, x: 3.6, y: -1.2 }, shape: [[-0.9, -0.6], [0.9, -0.6], [0.9, 0.6], [-0.9, 0.6]], role: 'given' },
    { k: 'frame', pose: { t: 0.3, x: 3.6, y: -1.2 }, len: 0.8, role: 'accent', label: '{b}' }),
  widget: (i) => ({ k: 'pick', options: i.kinds.map(gpatCard) }),
  truth: gpTruth,
  reveal: (i) => [truthText([0, -3.2], `${gpTruth(i).map((j) => LET[j]).join(' and ')}: valid`, 17)],
  hints: () => [
    [box([-0.9, 1.4], 1.9, 1.9)],
    [note([3.6, 0.2], 'G = Gᵀ', 15)],
    [note([0, -3.2], 'COM: no coupling', 14)],
    [note([3.6, -2.6], 'm block: m·1', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => i.kinds[j] === 'coupled'), hint: () => [note([0, -3.2], 'coupling: origin off COM')] },
    { test: (p, i) => p.some((j) => i.kinds[j] === 'asym'), hint: () => [note([0, -3.2], 'G must be symmetric')] },
    { test: (p, i) => p.some((j) => i.kinds[j] === 'massfull'), hint: () => [note([0, -3.2], 'mass block is m·1')] },
    { test: (p, i) => !p.some((j) => !GPAT_OK[i.kinds[j]!]) && p.length < gpTruth(i).length, hint: () => [note([0, -3.2], 'I block may be full')] },
  ],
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
probes.push(pxProbe, psProbe);

// ═════════════════════════ dynamics.inertia-frame-change ═════════════════════════
// G_a = [Ad_T_ba]ᵀ G_b [Ad_T_ba]: which 3×3 blocks change when {a} is shifted or turned?
type FcK = 'shift' | 'turn' | 'both';
interface FcI { k: FcK; p: V2; th: number }
const fcTruth = ({ k }: FcI) => (k === 'turn' ? [0] : [0, 1, 2]);
const FC_BODY: V2[] = [[-1.8, -1.0], [1.8, -1.0], [1.8, 1.0], [-1.8, 1.0]];
const fcCard = (b: number): Scene2 => scene2([-0.5, -3.4, 3.5, 0.4], ...cellGrid(6, [0, 0], 0.5, (i, j) => (i < 3 ? 0 : 1) * 2 + (j < 3 ? 0 : 1) === b, 'accent', 3));
const fcProbe = defineProbe<FcI, number[]>({
  id: 'dynamics.inertia-frame-change/which-blocks', concept: 'dynamics.inertia-frame-change', pattern: 'pick-picture', prompt: 'Pick every block of G that changes.', difficulty: 3,
  generate: (r) => {
    const k = r.pick(['shift', 'turn', 'both'] as const);
    return { k, p: k === 'turn' ? [0, 0] : [r.pick([-2.6, 2.6]), r.pick([-1.6, 1.6])], th: k === 'shift' ? 0 : r.pick([-40, -30, 30, 40]) * DEG };
  },
  scene: (i) => scene2([-5.2, -3.2, 5.2, 3.2], { k: 'body', pose: { t: 0, x: 0, y: 0 }, shape: FC_BODY, role: 'given' },
    { k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 1.2, role: 'fixed', label: '{b}' },
    { k: 'frame', pose: { t: i.th, x: i.p[0], y: i.p[1] }, len: 1.4, role: 'accent', label: '{a}' },
    txt([-3.6, 2.7], '{b} at COM', 14, 'fixed'), txt([3.6, 2.7], 'G_b → G_a', 15)),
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
    { test: (p) => p.includes(3), hint: () => [note([0, -2.8], 'm·1 looks the same')] },
    { test: (p, i) => i.k === 'turn' && (p.includes(1) || p.includes(2)), hint: () => [note([0, -2.8], 'origin still at COM')] },
    { test: (p, i) => i.k !== 'turn' && !(p.includes(1) && p.includes(2)), hint: () => [note([0, -2.8], 'off-COM origin couples them')] },
  ],
});

// A wrench given in {a}: moved to the COM it may carry a moment. Slide, spin, or both?
type PushK = 'slide' | 'spin' | 'both';
interface PuI { kinds: PushK[]; answer: number; a: V2; th: number; pure: boolean }
const puMoment = ({ a, th, pure }: PuI) => (pure ? 1 : cross2(a, [Math.cos(th), Math.sin(th)]));
const puKind = (i: PuI): PushK => (i.pure ? 'spin' : Math.abs(puMoment(i)) < 1e-6 ? 'slide' : 'both');
const PU_TXT: Record<PushK, string> = { slide: 'slides only', spin: 'spins only', both: 'slides and spins' };
const puProbe = defineProbe<PuI, number>({
  id: 'dynamics.inertia-frame-change/wrench-push', concept: 'dynamics.inertia-frame-change', pattern: 'pick-picture', prompt: 'This wrench acts at {a}. Then?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['slide', 'spin', 'both'] as const), th = r.pick([0, 30, 60, 120, 150, 180]) * DEG;
    const u: V2 = [Math.cos(th), Math.sin(th)], s = r.pick([-1.4, 1.4]);
    const a: V2 = kind === 'slide' ? [-u[0] * s, -u[1] * s] : kind === 'both' ? [-u[0] * s - u[1] * 1.1, -u[1] * s + u[0] * 1.1] : [r.pick([-1, 1]), r.pick([-1, 1])];
    const { options, answer } = shuffled<PushK>(r, kind, (['slide', 'spin', 'both'] as const).filter((k) => k !== kind));
    return { kinds: options, answer, a, th, pure: kind === 'spin' };
  },
  scene: (i) => scene2([-4.6, -3.0, 4.6, 3.0], circ([0, 0], 2.0, 'given', { fill: true }), pt([0, 0], 'given', 5, 'COM'),
    { k: 'frame', pose: { t: i.th, x: i.a[0], y: i.a[1] }, len: 0.9, role: 'fixed', label: '{a}' },
    ...(i.pure ? spin(i.a, 0.6, -0.6, 3.6, 'accent', 'm_a') : [arr(i.a, polar(i.a, 1.6, i.th), 'accent', 3.5, 'f_a')]),
    txt([3.4, 2.6], 'puck on ice', 14, 'fixed'), txt([3.4, 2.0], i.pure ? 'f_a = 0' : 'm_a = 0', 14, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2([-2, -1, 2, 1], txt([0, 0], PU_TXT[k], 22))) }),
  truth: (i) => i.answer,
  reveal: (i) => [i.pure ? truthText([0, -2.6], 'moment only: spins', 16) : seg(polar(i.a, 4, i.th + PI), polar(i.a, 4, i.th), 'truth', 2, { dash: true }), truthText([0, -2.6], `m_COM = ${n(puMoment(i))}·|f|`, 16)],
  hints: (i) => [
    [ring(i.a, 0.5)],
    [note([-3.4, 2.6], 'shift to COM', 14)],
    [note([-3.4, 2.0], 'm_c = m_a + r × f', 14)],
    i.pure ? [note([0, -2.6], 'zero force', 14)] : [seg(polar(i.a, 3.5, i.th + PI), polar(i.a, 3.5, i.th), 'hint', 2, { dash: true })],
  ],
  misconceptions: optMis<PuI>(3, (i, k) => i.kinds[k]!, {
    slide: (i) => [note([0, -2.6], i.pure ? 'no force: COM stays' : 'line misses the COM')],
    spin: () => [note([0, -2.6], 'a force moves COM')],
    both: (i) => [note([0, -2.6], i.pure ? 'no force: COM stays' : 'line hits the COM')],
  }),
});
probes.push(fcProbe, puProbe);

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
  reveal: (i) => [poly(seTruth(i).map((y, k): V2 => [(SE_X * k) / 24, y]), 'truth', 3.5), truthText([6, 3.7], 'swings through 0', 16)],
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
const ppEls = (p: { at: V2; f: V2 }, role: Role = 'accent'): El2[] => [circ([0, 0], 1.6, 'given', { fill: true }), pt([0, 0], 'given', 4), arr(p.at, [p.at[0] + p.f[0], p.at[1] + p.f[1]], role, 3.5)];
const RIM: V2[] = [0, 45, 90, 135, 180, 225, 270, 315].map((d) => polar([0, 0], 1.6, d * DEG));
const ppProbe = defineProbe<PpI, number[]>({
  id: 'dynamics.newton-center-of-mass/same-acceleration', concept: 'dynamics.newton-center-of-mass', pattern: 'pick-picture', prompt: 'Pick pushes giving the same COM acceleration.', difficulty: 2,
  generate: (r) => {
    const f: V2 = r.pick([[1.4, 0], [0, 1.4], [1, 1], [-1, 1]] as V2[]), rot = (v: V2): V2 => [-v[1], v[0]];
    const pts = r.shuffle([...RIM, [0, 0] as V2, [0.6, -0.5] as V2]);
    const nGood = r.pick([1, 2, 3]), bad: V2[] = r.shuffle(([[-f[0], -f[1]], rot(f), [f[0] * 0.5, f[1] * 0.5], [f[1], f[0]]] as V2[]).filter((v) => !ppSame(v, f)));
    const cards = r.shuffle([...Array.from({ length: nGood }, (_, k) => ({ at: pts[k + 1]!, f })), ...bad.slice(0, 4 - nGood).map((g, k) => ({ at: pts[k + 5]!, f: g }))]);
    return { ref: { at: pts[0]!, f }, cards };
  },
  scene: (i) => scene2([-4.6, -2.8, 4.6, 2.8], ...ppEls(i.ref), txt([0, -2.25], 'reference push', 14, 'fixed'), txt([3.4, 2.3], 'free puck', 14, 'fixed'), txt([3.4, 1.7], 'no friction', 13, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.cards.map((c) => scene2([-3.4, -2.4, 3.4, 2.4], ...ppEls(c))) }),
  truth: ppTruth,
  reveal: (i) => [truthText([0, 2.3], `same f: ${ppTruth(i).map((k) => LET[k]).join(', ')}`, 16)],
  hints: (i) => [
    [ring(i.ref.at, 0.5)],
    [note([-3.4, 2.3], 'f = m a_c', 15)],
    [note([-3.4, 1.6], 'point: only spin', 14)],
    [note([-3.4, 0.9], 'match the arrow', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !ppSame(i.cards[k]!.f, i.ref.f)), hint: () => [note([0, -2.25], 'direction and length count')] },
    { test: (p, i) => ppTruth(i).some((k) => !p.includes(k)), hint: () => [note([0, -2.25], 'where it acts: irrelevant')] },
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
