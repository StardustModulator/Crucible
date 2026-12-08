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
