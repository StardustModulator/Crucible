// Stability, part 1: rest points, Lyapunov's definitions, energy bowls and level sets, the direct
// and indirect methods, damped oscillators, ω-limit and invariant sets, LaSalle.
// Every probe is a picture: phase portraits, level sets, decaying or growing curves to sketch.
import {
  defineProbe, scene2, ring, nudge, bracket, note, mark, box,
  truthPoint, truthArrow, truthText, truthFrame, scramble, n, PI, DEG,
  type El2, type V2, type Role, type Scene2, type Rng,
} from '../kit.ts';
import { rk4, clamp, angleDiff, eig2, solve, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type Box4 = readonly [number, number, number, number];
type F2 = (p: V2) => V2;
interface Ex { dash?: boolean; opacity?: number }
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const area = (pts: readonly V2[], role: Role = 'accent', opacity = 0.3): El2 => ({ k: 'polyline', pts, role, width: 1.5, closed: true, fill: true, opacity });
const circ = (c: V2, r: number, role: Role = 'given', ex: Ex & { fill?: boolean; label?: string } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const fld = (f: F2, step = 1, ex: Ex & { scale?: number; region?: Box4; role?: Role } = {}): El2 => ({ k: 'field', f, step, role: 'fixed', ...ex });
const inBox = (p: V2, b: Box4) => p[0] >= b[0] - 1e-9 && p[0] <= b[2] + 1e-9 && p[1] >= b[1] - 1e-9 && p[1] <= b[3] + 1e-9;
/** Split a polyline into the pieces that stay inside the box. */
function clipPts(pts: readonly V2[], b: Box4, role: Role = 'given', width = 2.5, ex: Ex = {}): El2[] {
  const out: El2[] = [];
  let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, ex)); cur = []; };
  for (const p of pts) { if (Number.isFinite(p[0]) && Number.isFinite(p[1]) && inBox(p, b)) cur.push(p); else flush(); }
  flush();
  return out;
}
/** y = f(x) on [x0, x1], clipped to the box. */
const plot = (f: (x: number) => number, x0: number, x1: number, b: Box4, role: Role = 'given', width = 2.5, ex: Ex = {}, N = 80) =>
  clipPts(Array.from({ length: N + 1 }, (_, k): V2 => { const x = x0 + ((x1 - x0) * k) / N; return [x, f(x)]; }), b, role, width, ex);
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: number) => (p: number[], i: I) => { const e = rms(p, truth(i)); return { ok: e <= tol, err: e }; };
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
const lineErr = (p: number, ang: number) => Math.min(angleDiff(p, ang), angleDiff(p, ang + PI));
/** Follow a planar field from p0 for time T (RK4) and return the path. */
function flowPath(F: F2, p0: V2, T: number, N = 160): V2[] {
  const h = T / N, out: V2[] = [p0]; let x = [p0[0], p0[1]];
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => { const d = F([y[0]!, y[1]!]); return [d[0], d[1]]; }, 0, x, h); out.push([x[0]!, x[1]!]); }
  return out;
}
/** Integrate ẋ = f(x) and return every state. */
function simStates(f: (x: number[]) => number[], x0: number[], T: number, N: number): number[][] {
  const h = T / N, out = [x0]; let x = x0;
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => f(y), 0, x, h); out.push(x); }
  return out;
}
/** `count` evenly spaced picks from a list. */
const every = <T,>(xs: readonly T[], count: number): T[] => Array.from({ length: count }, (_, k) => xs[Math.round((k * (xs.length - 1)) / (count - 1))]!);
/** A trajectory drawn until it leaves the box, with an arrowhead a third of the way along. */
function trajEls(F: F2, p0: V2, T: number, b: Box4, role: Role = 'given', width = 2, N = 90, at = 0.35): El2[] {
  const fw = flowPath(F, p0, T, N), cut = fw.findIndex((p) => !inBox(p, b)), pts = cut < 0 ? fw : fw.slice(0, cut);
  if (pts.length < 3) return [];
  const j = Math.max(1, Math.floor(pts.length * at)), a = pts[j - 1]!, c = pts[j]!;
  return [poly(pts, role, width), arr(a, [a[0] + (c[0] - a[0]) * 0.05, a[1] + (c[1] - a[1]) * 0.05], role, width)];
}
/** Time-plot axes: t along y = 0 from 0 (world X = S·t), value axis at X = 0. */
function tAxes(Xmax: number, y0: number, y1: number, tl = 't', yl = 'x', ticks: { at: number; label: string }[] = []): El2[] {
  return [
    arr([0, 0], [Xmax + 0.6, 0], 'fixed', 1.8), arr([0, y0], [0, y1], 'fixed', 1.8),
    txt([Xmax + 0.6, -0.45], tl, 15, 'fixed'), txt([-0.5, y1 - 0.1], yl, 15, 'fixed'),
    ...ticks.flatMap((k): El2[] => [seg([k.at, -0.1], [k.at, 0.1], 'fixed', 1.5), txt([k.at, -0.45], k.label, 13, 'fixed')]),
  ];
}
const intTicks = (T: number, S: number, step = 1) => Array.from({ length: Math.floor(T / step + 1e-9) }, (_, k) => ({ at: (k + 1) * step * S, label: n((k + 1) * step) }));
/** Value ticks on the y-axis at world heights `ys` with labels. */
const yTicks = (ys: readonly [number, string][], x = 0): El2[] => ys.flatMap(([y, l]): El2[] => [seg([x - 0.1, y], [x + 0.1, y], 'fixed', 1.5), txt([x - 0.5, y], l, 12, 'fixed')]);
/** Phase-plane axes through the origin of a box. */
const axes2 = (b: Box4, xl = 'x₁', yl = 'x₂', c: V2 = [0, 0]): El2[] => [
  arr([b[0] + 0.1, c[1]], [b[2] - 0.1, c[1]], 'fixed', 1.4), arr([c[0], b[1] + 0.1], [c[0], b[3] - 0.1], 'fixed', 1.4),
  txt([b[2] - 0.35, c[1] - 0.4], xl, 14, 'fixed'), txt([c[0] + 0.45, b[3] - 0.3], yl, 14, 'fixed'),
];
/** Points of the level set V = c, found along rays from `o` (V must grow along each ray). Open pieces where a ray never reaches c. */
function levelPieces(V: (p: V2) => number, c: number, rMax: number, N = 72, o: V2 = [0, 0]): V2[][] {
  const at = (th: number): V2 | null => {
    const u: V2 = [Math.cos(th), Math.sin(th)], P = (r: number): V2 => [o[0] + r * u[0], o[1] + r * u[1]];
    if (V(P(rMax)) < c) return null;
    let lo = 0, hi = rMax;
    for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (V(P(m)) < c) lo = m; else hi = m; }
    return P((lo + hi) / 2);
  };
  const ps = Array.from({ length: N }, (_, k) => at((2 * PI * k) / N));
  if (ps.every(Boolean)) return [[...(ps as V2[]), ps[0]!]];
  const start = ps.findIndex((p) => !p), out: V2[][] = [];
  let cur: V2[] = [];
  for (let k = 1; k <= N; k++) { const p = ps[(start + k) % N]; if (p) cur.push(p); else { if (cur.length > 1) out.push(cur); cur = []; } }
  if (cur.length > 1) out.push(cur);
  return out;
}
const levelEls = (V: (p: V2) => number, c: number, rMax: number, role: Role = 'fixed', width = 1.5, ex: Ex = {}, b?: Box4): El2[] =>
  levelPieces(V, c, rMax).flatMap((pc) => (b ? clipPts(pc, b, role, width, ex) : [poly(pc, role, width, ex)]));
const ellipsePts = (c: V2, a: number, b: number, rot = 0, N = 64): V2[] => Array.from({ length: N + 1 }, (_, k) => {
  const s = (2 * PI * k) / N, x = a * Math.cos(s), y = b * Math.sin(s);
  return [c[0] + x * Math.cos(rot) - y * Math.sin(rot), c[1] + x * Math.sin(rot) + y * Math.cos(rot)];
});
const circlePts = (c: V2, r: number, N = 64) => ellipsePts(c, r, r, 0, N);
const linF = (A: Mat): F2 => ([x, y]) => [A[0]![0]! * x + A[0]![1]! * y, A[1]![0]! * x + A[1]![1]! * y];
const sum = (xs: readonly number[]) => xs.reduce((s, x) => s + x, 0);
/** Shuffle 0..k-1 and keep `count`. */
const pickSome = <T,>(r: Rng, xs: readonly T[], count: number): T[] => r.shuffle([...xs]).slice(0, count);
/** Choose `count` cards from a pool of {ok} entries with at least one right and one wrong. */
function pickCards(r: Rng, okFlags: readonly boolean[], count = 4): number[] {
  for (;;) {
    const ids = pickSome(r, okFlags.map((_, k) => k), count);
    const k = ids.filter((j) => okFlags[j]).length;
    if (k >= 1 && k < count) return ids;
  }
}

// Linear phase-portrait thumbnails.
type Kind = 'sink' | 'spiralIn' | 'center' | 'saddle' | 'source' | 'spiralOut';
const KA: Record<Kind, Mat[]> = {
  sink: [[[-1.2, 0], [0, -0.6]], [[-1, 0.6], [0, -1.4]]],
  spiralIn: [[[-0.35, 1.4], [-1.4, -0.35]], [[-0.3, 2], [-1, -0.3]]],
  center: [[[0, 1.3], [-1.3, 0]], [[0, 1.8], [-0.9, 0]]],
  saddle: [[[1, 0], [0, -1]], [[0, 1], [1, 0]]],
  source: [[[1.2, 0], [0, 0.6]], [[1, 0.6], [0, 1.4]]],
  spiralOut: [[[0.3, 1.4], [-1.4, 0.3]], [[0.25, 2], [-1, 0.25]]],
};
const MINI: Box4 = [-3, -3, 3, 3];
function kindEls(k: Kind, v = 0, b: Box4 = MINI, role: Role = 'given'): El2[] {
  const A = KA[k][v]!, F = linF(A), R = b[2] * 0.92;
  const ringOf = (rad: number, m: number, off = 0.3) => Array.from({ length: m }, (_, j): V2 => [rad * Math.cos(off + (2 * PI * j) / m), rad * Math.sin(off + (2 * PI * j) / m)]);
  let starts: V2[] = [], T = 5;
  if (k === 'sink') { starts = ringOf(R, 8); T = 5; }
  if (k === 'spiralIn') { starts = [[R, 0], [-R, 0]]; T = 11; }
  if (k === 'center') { starts = [[0.8, 0], [1.6, 0], [2.5, 0]]; T = 5.2; }
  if (k === 'saddle') { starts = ringOf(R, 12, 0.13); T = 4; }
  if (k === 'source') { starts = ringOf(0.25, 8); T = 5; }
  if (k === 'spiralOut') { starts = [[0.25, 0], [-0.25, 0]]; T = 11; }
  return [
    seg([b[0], 0], [b[2], 0], 'fixed', 1), seg([0, b[1]], [0, b[3]], 'fixed', 1),
    ...starts.flatMap((s) => trajEls(F, s, T, b, role, 2, k === 'spiralIn' || k === 'spiralOut' ? 150 : 80)),
    pt([0, 0], role, 4),
  ];
}
const kindCard = (k: Kind, v = 0, extra: El2[] = []): Scene2 => scene2(MINI, ...kindEls(k, v), ...extra);

// ═════════════════════════ stability.equilibrium-at-origin ═════════════════════════
// Three rest points on the x-axis; put the new origin at the named one.
interface ShI { a: number; b: number; c: number; s: 1 | -1; k: 0 | 1 | 2 }
const SH_VIEW: Box4 = [-6, -3.6, 6, 3.6];
const shF = ({ a, b, c, s }: ShI): F2 => ([x, y]) => [(s * (x - a) * (x - b) * (x - c)) / 10, -0.5 * y];
const shRests = (i: ShI) => [i.a, i.b, i.c];
const shKind = (i: ShI, k: number) => ((i.s === -1) === (k !== 1) ? 'sink' : 'saddle');
const shName = (i: ShI) => { const kd = shKind(i, i.k); return i.k === 1 ? `the ${kd}` : `${i.k === 0 ? 'left' : 'right'} ${kd}`; };
const shiftOrigin = defineProbe<ShI, V2>({
  id: 'stability.equilibrium-at-origin/place-origin', concept: 'stability.equilibrium-at-origin', pattern: 'place-point', prompt: 'Place the new origin at the named rest.', difficulty: 2,
  generate: (r) => ({ a: r.pick([-4.5, -4, -3.5]), b: r.pick([-1.5, -1, 1, 1.5]), c: r.pick([3, 3.5, 4]), s: r.sign() as 1 | -1, k: r.pick([0, 1, 2] as const) }),
  scene: (i) => scene2(SH_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 }, fld(shF(i), 0.75, { role: 'given', opacity: 0.85, scale: 0.45 }),
    txt([0, 3.15], `study: ${shName(i)}`, 20, 'accent')),
  widget: () => ({ k: 'point', start: [0, 2.5], snap: 0.5 }),
  truth: (i) => [shRests(i)[i.k]!, 0],
  tolerance: 0.3,
  reveal: (i) => [truthFrame({ t: 0, x: shRests(i)[i.k]!, y: 0 }, 'new 0'), truthText([shRests(i)[i.k]!, -1.6], `x − (${n(shRests(i)[i.k]!)}, 0)`, 16)],
  hints: (i) => {
    const xs = shRests(i), x = xs[i.k]!, kd = shKind(i, i.k);
    return [
      xs.map((u) => ring([u, 0], 0.4)),
      [note([0, -2.6], kd === 'sink' ? 'sink: arrows in' : 'saddle: in, out', 15)],
      [seg([x - 1, 0], [x + 1, 0], 'hint', 6, { opacity: 0.6 })],
      // the phase line along the x-axis: which way does x move between the rests?
      [-5.5, (xs[0]! + xs[1]!) / 2, (xs[1]! + xs[2]!) / 2, 5.5].map((u): El2 => {
        const d = Math.sign(shF(i)([u, 0])[0]);
        return nudge([u - 0.35 * d, -0.6], [u + 0.35 * d, -0.6]);
      }),
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p[1]) < 0.3 && shRests(i).some((u, k) => k !== i.k && Math.abs(p[0] - u) < 0.3), hint: () => [note([0, -3.2], 'arrows in or out?', 14)] },
    { test: (p, i) => shRests(i).every((u) => Math.hypot(p[0] - u, p[1]) > 0.6), hint: () => [note([0, -3.2], 'rests: arrows vanish', 14)] },
  ],
});

// Which marked points are rest points? Each card zooms in on one mark.
interface PrI { a: number; b: number; c: number; marks: V2[] }
const prF = ({ a, b, c }: PrI): F2 => ([x, y]) => [y, -((x - a) * (x - b) * (x - c)) / 4 - 0.6 * y];
const PR_VIEW: Box4 = [-5.5, -3, 5.5, 3];
const prIsRest = (i: PrI, p: V2) => { const d = prF(i)(p); return Math.hypot(d[0], d[1]) < 1e-9; };
const pickRests = defineProbe<PrI, number[]>({
  id: 'stability.equilibrium-at-origin/pick-rests', concept: 'stability.equilibrium-at-origin', pattern: 'pick-picture', prompt: 'Pick every marked point where the flow rests.', difficulty: 2,
  generate: (r) => {
    const a = r.pick([-3.5, -3]), b = r.pick([-0.5, 0.5]), c = r.pick([2.5, 3]);
    const rests: V2[] = [[a, 0], [b, 0], [c, 0]];
    const others: V2[] = [[a, 1.5], [(b + c) / 2, 0], [b, -1.5], [(a + b) / 2, 0], [c, 1.25]];
    const kR = r.int(1, 3);
    return { a, b, c, marks: r.shuffle([...pickSome(r, rests, kR), ...pickSome(r, others, 4 - kR)]) };
  },
  scene: (i) => scene2(PR_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 }, fld(prF(i), 0.5, { role: 'given', opacity: 0.75 }),
    ...i.marks.map((m, k) => pt(m, 'accent', 7, 'ABCD'[k]))),
  widget: (i) => ({ k: 'pick', options: i.marks.map((m) => scene2([m[0] - 1.6, m[1] - 0.85, m[0] + 1.6, m[1] + 0.85],
    fld(prF(i), 0.25, { role: 'given', scale: 0.1, region: [m[0] - 1.55, m[1] - 0.8, m[0] + 1.55, m[1] + 0.8] }), circ(m, 0.2, 'accent'), pt(m, 'accent', 4))) }),
  truth: (i) => i.marks.map((m, k) => (prIsRest(i, m) ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => i.marks.filter((m) => prIsRest(i, m)).map((m) => truthPoint(m, 'rest')),
  hints: (i) => [
    i.marks.map((m) => ring(m, 0.45)),
    [note([0, 2.6], 'rest: ẋ = 0 and ẏ = 0', 15)],
    [seg([-5.5, 0], [5.5, 0], 'hint', 2.5, { dash: true }), note([4.3, 0.35], 'ẋ = 0', 14)],
    plot((x) => -((x - i.a) * (x - i.b) * (x - i.c)) / 2.4, -5.5, 5.5, PR_VIEW, 'hint', 2.5, { dash: true }).concat([note([-4.6, -2.6], 'ẏ = 0 curve', 14)]),
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => { const m = i.marks[k]!; return m[1] === 0 && !prIsRest(i, m); }), hint: () => [note([0, -2.6], 'ẏ must vanish too', 15)] },
    { test: (p, i) => p.some((k) => i.marks[k]![1] !== 0), hint: () => [note([0, -2.6], 'off the axis: ẋ = y ≠ 0', 15)] },
  ],
});

// ═════════════════════════ stability.pendulum-equilibria ═════════════════════════
const pendIcon = (piv: V2, th: number, L = 1.3, role: Role = 'given'): El2[] => {
  const bob: V2 = [piv[0] + L * Math.sin(th), piv[1] - L * Math.cos(th)];
  return [seg([piv[0] - 0.45, piv[1]], [piv[0] + 0.45, piv[1]], 'fixed', 3), seg(piv, bob, role, 2.5), circ(bob, 0.17, role, { fill: true })];
};
const G = 9.81;
// Nudged from upright: θ(t) over 3 s.
interface UpI { s: 1 | -1; phi: number }
const UP_S = 4, UP_T = 3, UP_VIEW: Box4 = [-5, -4.4, 13.6, 4.6];
const upStates = ({ s, phi }: UpI) => simStates(([th, om]) => [om!, -G * Math.sin(th!)], [s * (PI - phi), 0], UP_T, 600);
const upTruth = (i: UpI) => every(upStates(i), 31).map((x) => clamp(x[0]!, -3.6, 3.6));
const upCross = (i: UpI) => { const xs = upTruth(i); const k = xs.findIndex((y) => Math.sign(y) !== i.s); return ((k < 0 ? 30 : k) / 30) * UP_T * UP_S; };
const uprightNudge = defineProbe<UpI, number[]>({
  id: 'stability.pendulum-equilibria/upright-nudge', concept: 'stability.pendulum-equilibria', pattern: 'sketch-curve', prompt: 'Nudged from upright: sketch θ(t).', difficulty: 3,
  generate: (r) => ({ s: r.sign() as 1 | -1, phi: r.pick([0.05, 0.1, 0.15]) }),
  scene: (i) => scene2(UP_VIEW,
    ...tAxes(UP_T * UP_S, -4, 4, 't', 'θ', intTicks(UP_T, UP_S)),
    ...yTicks([[PI, 'π'], [-PI, '−π']]),
    seg([0, PI], [12.4, PI], 'fixed', 1.2, { dash: true }), seg([0, -PI], [12.4, -PI], 'fixed', 1.2, { dash: true }),
    txt([11.4, PI + 0.4], 'upright', 13, 'fixed'), txt([11.4, -PI - 0.4], 'upright', 13, 'fixed'),
    ...pendIcon([-3, -0.8], i.s * (PI - 0.2)), txt([-3, -1.5], 'nudged', 14, 'accent'), txt([-3, 2.6], 'no friction', 13),
    pt([0, i.s * (PI - i.phi)], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: 0, to: UP_T * UP_S, samples: 31, yMin: -3.6, yMax: 3.6 }),
  truth: upTruth,
  judge: sketchJudge(upTruth, 0.75),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, upTruth(i)[k]!]), 'truth', 3), truthText([upCross(i) + 1.6, 0.5], 'falls through', 15)],
  hints: (i) => {
    const y0 = i.s * (PI - i.phi), X = upCross(i);
    return [
      [ring([0, y0], 0.5), note([2.2, y0 - i.s * 0.6], 'starts upright', 14)],
      [nudge([0.6, y0], [2.6, y0 - i.s * 1.4], 'falls away')],
      [seg([X - 1.2, 0], [X + 1.2, 0], 'hint', 6, { opacity: 0.6 }), note([X, i.s * -0.6], 'bottom near here', 13)],
      [seg([X + 1, -y0], [12.4, -y0], 'hint', 2.5, { dash: true }), note([X + 3.4, -y0 + i.s * 0.45], 'other side', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.max(...p.map((y) => Math.abs(y - i.s * (PI - i.phi)))) < 1, hint: () => [note([6, 0.7], 'upright is unstable', 15)] },
    { test: (p) => Math.abs(last(p)) < 0.6, hint: () => [note([6, 0.7], 'no friction: swings over', 15)] },
  ],
});

// Hanging, damped, nudged: θ(t) over 4 s.
interface DhI { th0: number; b: number }
const DH_S = 3, DH_T = 4, DH_Y = 3, DH_VIEW: Box4 = [-5, -3.2, 13.6, 3.6];
const dhTruth = ({ th0, b }: DhI) => every(simStates(([th, om]) => [om!, -G * Math.sin(th!) - b * om!], [th0, 0], DH_T, 800), 31).map((x) => DH_Y * x[0]!);
const dampedHanging = defineProbe<DhI, number[]>({
  id: 'stability.pendulum-equilibria/damped-hanging', concept: 'stability.pendulum-equilibria', pattern: 'sketch-curve', prompt: 'Damped, hanging, nudged: sketch θ(t).', difficulty: 2,
  generate: (r) => ({ th0: r.sign() * r.pick([0.5, 0.7, 0.8]), b: r.pick([1, 1.5]) }),
  scene: (i) => scene2(DH_VIEW,
    ...tAxes(DH_T * DH_S, -2.8, 2.8, 't', 'θ', intTicks(DH_T, DH_S)),
    ...yTicks([[1.5, '0.5'], [-1.5, '−0.5']]),
    ...pendIcon([-3, 1.6], i.th0), txt([-3, -0.4], 'released', 14, 'accent'), txt([-3, -1.1], `b = ${n(i.b)}`, 14),
    pt([0, DH_Y * i.th0], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: 0, to: DH_T * DH_S, samples: 31, yMin: -2.7, yMax: 2.7 }),
  truth: dhTruth,
  judge: sketchJudge(dhTruth, 0.45),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, dhTruth(i)[k]!]), 'truth', 3), truthText([9, 2.2], 'swings die out', 15)],
  hints: (i) => {
    const w = Math.sqrt(G), y0 = DH_Y * i.th0, env = (X: number) => Math.abs(y0) * Math.exp((-i.b * X) / DH_S / 2);
    return [
      [ring([0, y0], 0.45)],
      [nudge([0.3, y0], [1.4, -y0 * 0.6], 'swings back')],
      [...plot(env, 0, 12, DH_VIEW, 'hint', 2, { dash: true }), ...plot((X) => -env(X), 0, 12, DH_VIEW, 'hint', 2, { dash: true })],
      [mark([(PI / w) * DH_S, -y0 * Math.exp((-i.b * PI) / w / 2)], 'half swing')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.max(...p.slice(20).map(Math.abs)) > 0.8 * Math.abs(DH_Y * i.th0), hint: () => [note([6, -2.5], 'damping drains energy', 15)] },
    { test: (p) => p.every((y) => y >= -0.1) || p.every((y) => y <= 0.1), hint: () => [note([6, -2.5], 'it overshoots 0', 15)] },
  ],
});

// Which portrait fits this rest of the pendulum?
type PCase = 'free' | 'damped' | 'up';
const PE_KIND: Record<PCase, Kind> = { free: 'center', damped: 'spiralIn', up: 'saddle' };
interface PpI { c: PCase; order: Kind[] }
const pendPortrait = defineProbe<PpI, number>({
  id: 'stability.pendulum-equilibria/pick-portrait', concept: 'stability.pendulum-equilibria', pattern: 'pick-picture', prompt: 'Which phase portrait fits this rest?', difficulty: 2,
  generate: (r) => ({ c: r.pick(['free', 'damped', 'up'] as const), order: r.shuffle(['center', 'spiralIn', 'saddle', 'spiralOut'] as Kind[]) }),
  scene: ({ c }) => scene2([-4, -3, 4, 3],
    ...pendIcon([0, c === 'up' ? -1.2 : 1.6], c === 'up' ? PI : 0, 1.9), txt([0, -2.4], c === 'damped' ? 'damped: b > 0' : 'no friction: b = 0', 18),
    txt([2.6, 2.4], c === 'up' ? 'upright rest' : 'hanging rest', 16, 'accent')),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => kindCard(k)) }),
  truth: ({ c, order }) => order.indexOf(PE_KIND[c]),
  reveal: ({ c }) => [truthText([0, 2.7], c === 'free' ? 'closed loops' : c === 'damped' ? 'spirals in' : 'saddle', 20)],
  hints: ({ c }) => [
    [ring(c === 'up' ? [0, 0.7] : [0, -0.3], 0.5)],
    [note([2.6, 0.6], c === 'up' ? 'it falls away' : 'pulled back', 15)],
    [note([2.6, -0.2], c === 'damped' ? 'loops shrink' : c === 'free' ? 'energy kept' : 'away from here', 15)],
    [note([2.6, -1.0], c === 'up' ? 'one line in' : c === 'free' ? 'same loop forever' : 'ends at rest', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.c === 'free' && i.order[p] === 'spiralIn', hint: () => [note([-2.6, 0.6], 'no friction: no loss', 14)] },
    { test: (p, i) => i.c === 'damped' && i.order[p] === 'center', hint: () => [note([-2.6, 0.6], 'damping shrinks loops', 14)] },
    { test: (p, i) => i.c === 'up' && i.order[p] !== 'saddle', hint: () => [note([-2.6, 0.6], 'upright: it falls', 14)] },
  ],
});

// ═════════════════════════ stability.lyapunov-stability ═════════════════════════
// Orbits are tall ellipses; how big may the δ-disk be so nothing leaves the ε-circle?
interface LdI { eps: number; k: number }
const LD_VIEW: Box4 = [-5, -4.5, 5, 4.5];
const ldF = ({ k }: LdI): F2 => ([x, y]) => [-y / k, k * x];
const largestDelta = defineProbe<LdI, number>({
  id: 'stability.lyapunov-stability/largest-delta', concept: 'stability.lyapunov-stability', pattern: 'set-value', prompt: 'Drag the largest δ keeping orbits in ε.', difficulty: 3,
  generate: (r) => r.pick([{ eps: 3, k: 1.5 }, { eps: 3, k: 2 }, { eps: 3, k: 2.5 }, { eps: 3, k: 3 }, { eps: 4, k: 2 }, { eps: 4, k: 2.5 }]),
  scene: (i) => scene2(LD_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.45 }, fld(ldF(i), 1, { opacity: 0.5 }),
    ...[0.6, 1.2, 1.8].flatMap((r0) => clipPts(ellipsePts([0, 0], r0, r0 * i.k), LD_VIEW, 'given', 1.5, { opacity: 0.6 })),
    circ([0, 0], i.eps, 'accent'), txt([i.eps * 0.72 + 0.5, i.eps * 0.72 + 0.3], 'ε', 20, 'accent'),
    txt([-3.6, 4.1], 'orbits', 14, 'given')),
  widget: (i) => ({ k: 'value', min: 0, max: i.eps, step: 0.1, start: i.eps, display: 'numberline' }),
  truth: (i) => Number((i.eps / i.k).toFixed(1)),
  tolerance: 0.1,
  reveal: (i) => [circ([0, 0], i.eps / i.k, 'truth'), poly(ellipsePts([0, 0], i.eps / i.k, i.eps), 'truth', 2.5), truthPoint([0, i.eps], 'touches ε'), truthText([i.eps / i.k / 2, -0.5], `δ = ${n(i.eps / i.k)}`, 16)],
  hints: (i) => [
    [ring([0, i.eps], 0.5), note([2.2, i.eps - 0.2], 'tallest point', 14)],
    [note([0, -i.eps - 0.6 < -4.3 ? -4.1 : -i.eps - 0.6], `height = ${n(i.k)} × width`, 14)],
    [bracket(Math.max(0, i.eps / i.k - 0.5), Math.min(i.eps, i.eps / i.k + 0.5))],
    [poly(ellipsePts([0, 0], 0.5, 0.5 * i.k), 'hint', 2.5), mark([0.5, 0], '0.5'), mark([0, 0.5 * i.k], n(0.5 * i.k))],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.eps) < 0.15, hint: () => [note([0, -3.6], 'start inside ε is not enough', 14)] },
    { test: (p, i) => Math.abs(p - i.eps / (2 * i.k)) < 0.15, hint: () => [note([0, -3.6], 'largest one that works', 14)] },
  ],
});

// Which portrait is stable but never settles?
interface SnI { order: Kind[]; v: number }
const stableNotConv = defineProbe<SnI, number>({
  id: 'stability.lyapunov-stability/stable-not-convergent', concept: 'stability.lyapunov-stability', pattern: 'pick-picture', prompt: 'Which is stable but not convergent?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle(['center', 'spiralIn', 'saddle', r.pick(['spiralOut', 'source'] as Kind[])]), v: r.int(0, 1) }),
  scene: () => scene2([-4, -2.6, 4, 2.6],
    circ([0, 0], 2, 'accent', { dash: true }), circ([0, 0], 0.7, 'given', { dash: true }), pt([0, 0], 'given', 5),
    txt([1.95, 1.95], 'ε', 18, 'accent'), txt([0.75, 0.75], 'δ', 16), txt([0, -2.35], 'stays inside ε', 15)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => kindCard(k, k === 'center' ? i.v : 0)) }),
  truth: (i) => i.order.indexOf('center'),
  reveal: () => [truthText([0, 2.35], 'loops never arrive', 16)],
  hints: () => [
    [ring([0, 0], 2.2)],
    [note([-2.7, 1.2], 'stays near ✓', 14)],
    [note([-2.7, 0.5], 'never reaches 0', 14)],
    [note([-2.7, -0.2], 'closed loops', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'spiralIn', hint: () => [note([2.7, -1.2], 'that one converges', 14)] },
    { test: (p, i) => i.order[p] === 'saddle' || i.order[p] === 'spiralOut' || i.order[p] === 'source', hint: () => [note([2.7, -1.2], 'that one leaves ε', 14)] },
  ],
});

// ═════════════════════════ stability.asymptotic ═════════════════════════
// Sketch ‖x(t)‖ for a start near an asymptotically stable rest point (a lopsided spiral).
interface AnI { a: number; sk: 0 | 1; ang: number }
const AN_C: V2 = [-5, 2.5], AN_S = 2, AN_T = 6, AN_Y = 1.5, AN_VIEW: Box4 = [-8.2, -1, 13.6, 5.8];
const anA = ({ a, sk }: AnI): Mat => (sk ? [[-a, 2], [-0.5, -a]] : [[-a, 0.5], [-2, -a]]);
const anX0 = ({ ang }: AnI): V2 => [2.2 * Math.cos(ang), 2.2 * Math.sin(ang)];
const anStates = (i: AnI) => flowPath(linF(anA(i)), anX0(i), AN_T, 300);
const anTruth = (i: AnI) => every(anStates(i), 31).map((p) => AN_Y * Math.hypot(p[0], p[1]));
const panelEls = (c: V2, R: number, F: F2): El2[] => [
  poly([[c[0] - R, c[1] - R], [c[0] + R, c[1] - R], [c[0] + R, c[1] + R], [c[0] - R, c[1] + R]], 'fixed', 1, { closed: true }),
  seg([c[0] - R, c[1]], [c[0] + R, c[1]], 'fixed', 1), seg([c[0], c[1] - R], [c[0], c[1] + R], 'fixed', 1),
  fld((p) => F([p[0] - c[0], p[1] - c[1]]), 0.5, { opacity: 0.55, region: [c[0] - R + 0.2, c[1] - R + 0.2, c[0] + R - 0.2, c[1] + R - 0.2] }),
];
const asymNorm = defineProbe<AnI, number[]>({
  id: 'stability.asymptotic/sketch-norm', concept: 'stability.asymptotic', pattern: 'sketch-curve', prompt: 'Sketch the distance ‖x(t)‖ from 0.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.3, 0.45]), sk: r.pick([0, 1] as const), ang: r.pick([0, 90, 180, 270, 45, 225]) * DEG }),
  scene: (i) => { const x0 = anX0(i); return scene2(AN_VIEW, ...panelEls(AN_C, 2.8, linF(anA(i))),
    pt([AN_C[0] + x0[0], AN_C[1] + x0[1]], 'accent', 7, 'x₀'), txt([AN_C[0], -0.6], 'phase plane', 13, 'fixed'),
    ...tAxes(AN_T * AN_S, -0.2, 5.4, 't', '‖x‖', intTicks(AN_T, AN_S)), ...yTicks([[1.5, '1'], [3, '2']]),
    pt([0, AN_Y * 2.2], 'accent', 6)); },
  widget: () => ({ k: 'sketch', from: 0, to: AN_T * AN_S, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: anTruth,
  judge: sketchJudge(anTruth, 0.5),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, anTruth(i)[k]!]), 'truth', 3),
    poly(anStates(i).map((p): V2 => [AN_C[0] + p[0], AN_C[1] + p[1]]), 'truth', 2), truthText([8, 4.4], 'wobbles down to 0', 15)],
  hints: (i) => {
    const x0 = anX0(i), tr = anTruth(i);
    return [
      [ring([AN_C[0] + x0[0], AN_C[1] + x0[1]], 0.45), ring([0, AN_Y * 2.2], 0.45)],
      [note([AN_C[0], 5.55], 'arrows spiral in', 14)],
      [seg([12, 0], [12, 1.2], 'hint', 6, { opacity: 0.6 }), note([10.6, 1.6], 'ends near 0', 13)],
      [mark([4, tr[10]!]), mark([8, tr[20]!])],
    ];
  },
  misconceptions: [
    { test: (p) => last(p) > 0.8 * p[0]!, hint: () => [note([6, 4.9], 'it is attracted to 0', 14)] },
    { test: (p) => Math.min(...p) < 0.05 && p.findIndex((y) => y < 0.05) < 15, hint: () => [note([6, 4.9], 'never exactly 0', 14)] },
  ],
});

// Pick every portrait that is asymptotically stable.
const AS_POOL: Kind[] = ['sink', 'spiralIn', 'center', 'saddle', 'source', 'spiralOut'];
const asOk = (k: Kind) => k === 'sink' || k === 'spiralIn';
interface PbI { kinds: Kind[]; vs: number[] }
const pickBoth = defineProbe<PbI, number[]>({
  id: 'stability.asymptotic/pick-both', concept: 'stability.asymptotic', pattern: 'pick-picture', prompt: 'Pick every portrait that is asymptotically stable.', difficulty: 2,
  generate: (r) => { const ids = pickCards(r, AS_POOL.map(asOk)); return { kinds: ids.map((j) => AS_POOL[j]!), vs: ids.map(() => r.int(0, 1)) }; },
  scene: () => scene2([-4, -2.4, 4, 2.4], txt([0, 1.4], 'stable  +  attractive', 24), txt([-1.7, 0.4], 'stays near', 14), txt([1.8, 0.4], 'converges', 14),
    circ([0, -1.2], 0.6, 'accent', { dash: true }), pt([0, -1.2], 'given', 5)),
  widget: (i) => ({ k: 'pick', options: i.kinds.map((k, j) => kindCard(k, i.vs[j])) }),
  truth: (i) => i.kinds.map((k, j) => (asOk(k) ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([0, -2.1], 'paths all reach 0', 16)],
  hints: () => [
    [box([0, 1.4], 5.6, 0.8)],
    [note([0, -0.4], 'need both', 15)],
    [note([2.8, -1.2], 'loops: not attractive', 13)],
    [note([-2.8, -1.2], 'leaving: not stable', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => i.kinds[j] === 'center'), hint: () => [note([0, 2.2], 'loops never arrive', 14)] },
    { test: (p, i) => p.some((j) => i.kinds[j] === 'saddle'), hint: () => [note([0, 2.2], 'a saddle sends most away', 14)] },
  ],
});

// ═════════════════════════ stability.unstable ═════════════════════════
// Aim the start: which direction escapes the ε-circle fastest?
interface LfI { phi: number; lu: number; ls: number }
const lfA = ({ phi, lu, ls }: LfI): Mat => {
  const c = Math.cos(phi), s = Math.sin(phi);
  return [[lu * c * c - ls * s * s, (lu + ls) * c * s], [(lu + ls) * c * s, lu * s * s - ls * c * c]];
};
const LF_VIEW: Box4 = [-4.2, -3.6, 4.2, 3.6];
const leaveFastest = defineProbe<LfI, number>({
  id: 'stability.unstable/leave-fastest', concept: 'stability.unstable', pattern: 'set-angle', prompt: 'Aim the start to escape fastest.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([20, 35, 50, 70, 110, 130, 145, 160]) * DEG, lu: r.pick([0.8, 1]), ls: r.pick([0.8, 1.2]) }),
  scene: (i) => scene2(LF_VIEW, fld(linF(lfA(i)), 0.6, { opacity: 0.7, role: 'given' }),
    circ([0, 0], 3.2, 'accent', { dash: true }), txt([2.5, 2.5], 'ε', 20, 'accent'), circ([0, 0], 0.4, 'given'), pt([0, 0], 'given', 5), txt([0.75, -0.55], 'δ', 15)),
  widget: () => ({ k: 'angle', center: [0, 0], start: 0, radius: 2.2 }),
  truth: (i) => i.phi,
  judge: (p, i) => { const e = lineErr(p, i.phi); return { ok: e <= 10 * DEG, err: e }; },
  reveal: (i) => [seg([-3.2 * Math.cos(i.phi), -3.2 * Math.sin(i.phi)], [3.2 * Math.cos(i.phi), 3.2 * Math.sin(i.phi)], 'truth', 3), truthText([0, -3.35], 'outgoing line', 15)],
  hints: (i) => {
    const u: V2 = [Math.cos(i.phi), Math.sin(i.phi)], w: V2 = [-u[1], u[0]];
    return [
      [ring([0, 0], 1.2)],
      [note([-2.6, 3.2], 'follow arrows outward', 14)],
      [seg([-3 * w[0], -3 * w[1]], [3 * w[0], 3 * w[1]], 'hint', 2.5, { dash: true }), note([2.6 * w[0], 2.6 * w[1] + 0.4], 'not this: in', 13)],
      [nudge([1.6 * u[0] + 0.5 * w[0], 1.6 * u[1] + 0.5 * w[1]], [2.6 * u[0] + 0.25 * w[0], 2.6 * u[1] + 0.25 * w[1]])],
    ];
  },
  misconceptions: [{ test: (p, i) => lineErr(p, i.phi + PI / 2) < 15 * DEG, hint: () => [note([0, 3.3], 'arrows come in there', 14)] }],
});

// Distance from a saddle for a tiny off-axis start: comes in, then leaves.
interface SdI { x0: number; y0: number }
const SD_S = 2.4, SD_T = 5, SD_Y = 1.4, SD_VIEW: Box4 = [-7.3, -1, 13.6, 5.6];
const sdNorm = ({ x0, y0 }: SdI) => (t: number) => Math.hypot(x0 * Math.exp(t), y0 * Math.exp(-t));
const sdTruth = (i: SdI) => xsOf(0, SD_T, 31).map((t) => Math.min(SD_Y * sdNorm(i)(t), 5.2));
const SD_C: V2 = [-4.4, 2.6];
const saddleDistance = defineProbe<SdI, number[]>({
  id: 'stability.unstable/sketch-distance', concept: 'stability.unstable', pattern: 'sketch-curve', prompt: 'Sketch the distance from the saddle.', difficulty: 3,
  generate: (r) => ({ x0: r.pick([0.015, 0.02, 0.03]), y0: r.pick([1.6, 2, 2.4]) }),
  scene: (i) => scene2(SD_VIEW, ...panelEls(SD_C, 2.6, ([x, y]) => [x, -y]),
    pt([SD_C[0] + i.x0 * 20, SD_C[1] + i.y0], 'accent', 7, 'start'), txt([SD_C[0], -0.5], 'ẋ = x, ẏ = −y', 14),
    ...tAxes(SD_T * SD_S, -0.2, 5.4, 't', '‖x‖', intTicks(SD_T, SD_S)), ...yTicks([[SD_Y, '1'], [2 * SD_Y, '2'], [3 * SD_Y, '3']]),
    pt([0, SD_Y * sdNorm(i)(0)], 'accent', 6)),
  widget: () => ({ k: 'sketch', from: 0, to: SD_T * SD_S, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: sdTruth,
  judge: sketchJudge(sdTruth, 0.55),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, sdTruth(i)[k]!]), 'truth', 3), truthText([6, 4.6], 'in, then out', 16)],
  hints: (i) => {
    const tm = 0.5 * Math.log(i.y0 / i.x0), X = tm * SD_S;
    return [
      [ring([SD_C[0] + i.x0 * 20, SD_C[1] + i.y0], 0.45)],
      [nudge([SD_C[0] + 0.5, SD_C[1] + 2], [SD_C[0] + 0.5, SD_C[1] + 0.8], 'first in'), nudge([SD_C[0] + 0.6, SD_C[1] + 0.3], [SD_C[0] + 2, SD_C[1] + 0.3], 'then out')],
      [seg([X - 1.2, 0], [X + 1.2, 0], 'hint', 6, { opacity: 0.6 }), note([X, -0.75], 'closest here', 13)],
      [mark([X, SD_Y * sdNorm(i)(tm)], 'low point')],
    ];
  },
  misconceptions: [
    { test: (p) => p.every((y, k) => k === 0 || y <= p[k - 1]! + 0.05), hint: () => [note([6, 5.2], 'x grows like eᵗ', 14)] },
    { test: (p) => p.every((y, k) => k === 0 || y >= p[k - 1]! - 0.05), hint: () => [note([6, 5.2], 'y shrinks first', 14)] },
  ],
});

// ═════════════════════════ stability.uniform ═════════════════════════
// Pick every δ(t₀) curve that allows one δ for all start times.
const DT_POOL: { f: (t: number) => number; ok: boolean }[] = [
  { f: () => 1, ok: true },
  { f: (t) => 1.6 / (1 + t), ok: false },
  { f: (t) => 0.5 + 1.1 * Math.exp(-t / 2), ok: true },
  { f: (t) => 1.6 * Math.exp(-t / 3), ok: false },
  { f: (t) => 0.9 + 0.4 * Math.sin(t), ok: true },
  { f: (t) => 1.7 / Math.sqrt(1 + t), ok: false },
  { f: (t) => 0.4 + 0.12 * t, ok: true },
];
const DT_MINI: Box4 = [-0.8, -0.5, 9, 2.2];
const dtCard = (f: (t: number) => number): Scene2 => scene2(DT_MINI, ...tAxes(8, 0, 2, 't₀', 'δ'), ...plot(f, 0, 8, DT_MINI, 'given', 3, {}, 40));
interface DtI { ids: number[] }
const pickDelta = defineProbe<DtI, number[]>({
  id: 'stability.uniform/pick-delta', concept: 'stability.uniform', pattern: 'pick-picture', prompt: 'Pick every δ(t₀) that gives uniform stability.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, DT_POOL.map((d) => d.ok)) }),
  scene: () => scene2([-1, -0.8, 9.5, 2.6], ...tAxes(8, 0, 2.2, 't₀', 'δ'), seg([0, 0.6], [8, 0.6], 'accent', 2.5, { dash: true }),
    txt([4, 0.95], 'one δ for every t₀', 16, 'accent'), txt([4, 2.1], 'start time t₀ →', 14)),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => dtCard(DT_POOL[j]!.f)) }),
  truth: (i) => i.ids.map((j, k) => (DT_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([4, 1.6], 'stays above floor', 15)],
  hints: () => [
    [ring([7.6, 0.6], 0.6)],
    [note([4, -0.55], 'late t₀ matters most', 14)],
    [seg([0, 0.3], [8, 0.3], 'hint', 2.5, { dash: true }), note([8.6, 0.3], 'floor', 13)],
    [note([4, 1.6], 'shrinks to 0 ⇒ no', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !DT_POOL[i.ids[k]!]!.ok), hint: () => [note([4, -0.55], 'that δ heads to 0', 14)] },
    { test: (p, i) => i.ids.some((j, k) => DT_POOL[j]!.ok && j !== 0 && !p.includes(k)), hint: () => [note([4, -0.55], 'shrinking to a floor is fine', 14)] },
  ],
});

// Which system can need a start-time-dependent δ? Its arrows change along t.
const WV_POOL: { t: string; g: (t: number, x: number) => number; tv: boolean }[] = [
  { t: 'ẋ = −x', g: (_t, x) => -x, tv: false },
  { t: 'ẋ = −x³', g: (_t, x) => -(x ** 3), tv: false },
  { t: 'ẋ = −sin x', g: (_t, x) => -Math.sin(x), tv: false },
  { t: 'ẋ = x − x³', g: (_t, x) => x - x ** 3, tv: false },
  { t: 'ẋ = −x/(1+t)', g: (t, x) => -x / (1 + t), tv: true },
  { t: 'ẋ = −t x', g: (t, x) => -0.4 * t * x, tv: true },
];
const WV_MINI: Box4 = [-0.4, -1.9, 6.4, 2.4];
const wvCard = (j: number): Scene2 => { const w = WV_POOL[j]!; return scene2(WV_MINI, seg([0, 0], [6, 0], 'fixed', 1), seg([0, -1.6], [0, 1.6], 'fixed', 1),
  fld(([t, x]) => { const d = w.g(t, x); const m = Math.hypot(1, d); return [1 / m, d / m]; }, 0.6, { role: 'given', region: [0.3, -1.5, 6, 1.5] }),
  txt([3, 2.0], w.t, 18), txt([6.1, -0.35], 't', 12, 'fixed')); };
interface WvI { ids: number[] }
const whichVaries = defineProbe<WvI, number>({
  id: 'stability.uniform/which-system', concept: 'stability.uniform', pattern: 'pick-picture', prompt: 'Which system can need a t₀-dependent δ?', difficulty: 2,
  generate: (r) => ({ ids: r.shuffle([...pickSome(r, [0, 1, 2, 3], 3), r.pick([4, 5])]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 0.9], 'same δ for every t₀?', 20), txt([0, -0.4], 'arrows over (t, x)', 15)),
  widget: (i) => ({ k: 'choice', options: i.ids.map(wvCard) }),
  truth: (i) => i.ids.findIndex((j) => WV_POOL[j]!.tv),
  reveal: () => [truthText([0, -1.4], 't appears: time-varying', 16)],
  hints: () => [
    [note([0, -1.4], 'compare left, right', 15)],
    [note([0, 1.7], 'shift t: same arrows?', 15)],
    [note([0, -1.9], 'look for t in f', 14)],
    [note([-2, 1.4], 'ẋ = f(x) ⇒ free', 14)],
  ],
  misconceptions: [{ test: (p, i) => !WV_POOL[i.ids[p]!]!.tv, hint: () => [note([0, 1.9], 'no t: uniform for free', 14)] }],
});

// Basins at start times 0, 5, 10, 15, 20: which keep a common disc?
const BS_POOL: { rs: number[]; ok: boolean }[] = [
  { rs: [1.6, 1.6, 1.6, 1.6, 1.6], ok: true },
  { rs: [1.8, 0.9, 0.45, 0.22, 0.11], ok: false },
  { rs: [1.9, 1.3, 1.05, 0.95, 0.9], ok: true },
  { rs: [0.8, 1.1, 1.4, 1.7, 1.9], ok: true },
  { rs: [1.8, 1.35, 0.9, 0.45, 0.08], ok: false },
  { rs: [1.9, 1.0, 0.6, 0.35, 0.2], ok: false },
];
const BS_MINI: Box4 = [-1.2, -2.4, 19.2, 2.6];
const bsCard = (rs: number[]): Scene2 => scene2(BS_MINI, ...rs.flatMap((rad, k): El2[] => [circ([4 * k, 0], rad, 'accent', { fill: true }), pt([4 * k, 0], 'given', 3), txt([4 * k, -2.15], String(5 * k), 13, 'fixed')]));
interface BsI { ids: number[] }
const basinsUniform = defineProbe<BsI, number[]>({
  id: 'stability.uniform/basins', concept: 'stability.uniform', pattern: 'pick-picture', prompt: 'Pick every basin row with uniform attraction.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, BS_POOL.map((b) => b.ok)) }),
  scene: () => scene2([-2, -2.6, 20, 3.2], ...[1.8, 0.9, 0.45].flatMap((rad, k): El2[] => [circ([4 * k, 0], rad, 'accent', { fill: true }), pt([4 * k, 0], 'given', 3), txt([4 * k, -2.2], `t₀ = ${5 * k}`, 13)]),
    txt([14, 0.6], 'basin per t₀', 16), txt([14, -0.4], 'shrinking …', 15)),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => bsCard(BS_POOL[j]!.rs)) }),
  truth: (i) => i.ids.map((j, k) => (BS_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([14, 2.4], 'one disc fits', 16)],
  hints: () => [
    [ring([8, 0], 0.8)],
    [note([14, 2.4], 'one common disc', 14)],
    [circ([0, 0], 0.3, 'hint'), circ([4, 0], 0.3, 'hint'), circ([8, 0], 0.3, 'hint'), note([14, 1.6], 'floor > 0?', 14)],
    [note([14, -1.4], 'halving forever ⇒ 0', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !BS_POOL[i.ids[k]!]!.ok), hint: () => [note([14, -2.1], 'that row shrinks to 0', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 2 && !p.includes(k)), hint: () => [note([14, -2.1], 'levelling off is fine', 14)] },
  ],
});

// ═════════════════════════ stability.global ═════════════════════════
// ẋ = x(x − a)(x + b)/D: which starts reach 0?
interface GbI { a: number; b: number }
const gbF = ({ a, b }: GbI) => (x: number) => (x * (x - a) * (x + b)) / 6;
const GB_VIEW: Box4 = [-6.4, -3.2, 6.4, 3.6];
const twoWell = defineProbe<GbI, [number, number]>({
  id: 'stability.global/basin-interval', concept: 'stability.global', pattern: 'mark-interval', prompt: 'Mark every start that reaches 0.', difficulty: 2,
  generate: (r) => { const [a, b] = pickSome(r, [1.5, 2, 2.5, 3, 3.5, 4], 2) as [number, number]; return { a, b }; },
  scene: (i) => scene2(GB_VIEW, { k: 'numberline', from: -6, to: 6, step: 1, role: 'fixed' },
    ...plot(gbF(i), -6, 6, GB_VIEW, 'given', 2.5), txt([-4.2, 3.1], 'ẋ = f(x)', 20), txt([5.6, 0.45], 'x', 14, 'fixed'), pt([0, 0], 'accent', 6)),
  widget: () => ({ k: 'interval', min: -6, max: 6, step: 0.5 }),
  truth: (i) => [-i.b, i.a],
  tolerance: 0.3,
  reveal: (i) => [{ k: 'interval', a: -i.b, b: i.a, y: 0, role: 'truth', openA: true, openB: true }, truthText([(i.a - i.b) / 2, -1.2], 'basin of 0', 16)],
  hints: (i) => [
    [ring([-i.b, 0], 0.4), ring([0, 0], 0.4), ring([i.a, 0], 0.4)],
    [note([2.8, -2.4], 'f < 0 ⇒ move left', 14)],
    [bracket(-i.b - 0.5, i.a + 0.5, -0.6)],
    [nudge([-0.25 * i.b - 0.4, -1.4], [-0.25 * i.b + 0.4, -1.4]), nudge([0.25 * i.a + 0.4, -1.4], [0.25 * i.a - 0.4, -1.4]),
      nudge([i.a + 0.6, -1.4], [i.a + 1.4, -1.4]), nudge([-i.b - 0.6, -1.4], [-i.b - 1.4, -1.4])],
  ],
  misconceptions: [
    { test: ([lo, hi]) => lo <= -5.5 && hi >= 5.5, hint: () => [note([0, 3.2], 'not every start: local', 14)] },
    { test: ([lo, hi], i) => Math.abs(lo + i.a) < 0.3 && Math.abs(hi - i.b) < 0.3 && i.a !== i.b, hint: () => [note([0, 3.2], 'read each side', 14)] },
  ],
});

// Which portrait is globally asymptotically stable?
type GK = 'global' | 'twoSinks' | 'cycle' | 'center';
const gkF: Record<GK, F2> = {
  global: ([x, y]) => [-0.4 * x + 1.2 * y, -1.2 * x - 0.4 * y],
  twoSinks: ([x, y]) => [x - (x ** 3) / 2.25, -y],
  cycle: ([x, y]) => { const r2 = x * x + y * y, g = -0.5 * (1 - r2 / 4); return [g * x + y, g * y - x]; },
  center: ([x, y]) => [y, -x],
};
const gkEls = (k: GK): El2[] => {
  const F = gkF[k], b = MINI;
  const starts: V2[] = k === 'twoSinks' ? [[-2.8, 2.6], [-0.2, 2.6], [0.2, -2.6], [2.8, -2.6], [-0.05, 0.3], [0.05, -0.3], [2.8, 2.6], [-2.8, -2.6]]
    : k === 'cycle' ? [[0, 1.6], [0, -1.2], [0, 2.1], [0, -2.15]] : k === 'center' ? [[0.8, 0], [1.6, 0], [2.4, 0]] : [[2.8, 0], [-2.8, 0]];
  const T = k === 'twoSinks' ? 5 : k === 'center' ? 6.4 : 12;
  return [seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1), ...starts.flatMap((s) => trajEls(F, s, T, b, 'given', 2, 150)), pt([0, 0], 'given', 4),
    ...(k === 'cycle' ? [poly(circlePts([0, 0], 2), 'given', 1.2, { dash: true })] : []), ...(k === 'twoSinks' ? [pt([1.5, 0], 'given', 4), pt([-1.5, 0], 'given', 4)] : [])];
};
interface GgI { order: GK[] }
const pickGlobal = defineProbe<GgI, number>({
  id: 'stability.global/pick-global', concept: 'stability.global', pattern: 'pick-picture', prompt: 'Which portrait is globally asymptotically stable?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle(['global', 'twoSinks', 'cycle', 'center'] as GK[]) }),
  scene: () => scene2([-4, -2.4, 4, 2.4], txt([0, 1], 'every start → 0', 24), txt([0, -0.4], 'not only nearby', 16)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(MINI, ...gkEls(k))) }),
  truth: (i) => i.order.indexOf('global'),
  reveal: () => [truthText([0, -1.6], 'one sink only', 16)],
  hints: () => [
    [box([0, 1], 5.6, 0.9)],
    [note([0, -1.3], 'check far starts', 15)],
    [note([0, -1.9], 'second rest blocks', 14)],
    [note([0, 2.0], 'a ring blocks it', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'cycle', hint: () => [note([0, -2.2], 'outside the ring: escapes', 14)] },
    { test: (p, i) => i.order[p] === 'twoSinks', hint: () => [note([0, -2.2], 'some end elsewhere', 14)] },
  ],
});

// ═════════════════════════ stability.exponential ═════════════════════════
// Given m and α, sketch the envelope m e^(−αt)‖x₀‖.
interface EnI { m: number; x0: number; al: number }
const EN_S = 2.4, EN_T = 5, EN_VIEW: Box4 = [-1.6, -1, 13.6, 6.4];
const enEnv = ({ m, x0, al }: EnI) => (X: number) => m * x0 * Math.exp((-al * X) / EN_S);
const enTraj = ({ m, x0, al }: EnI) => (X: number) => { const t = X / EN_S; return x0 * Math.exp(-al * t) * (1 + 0.9 * (m - 1) * Math.sin(1.6 * t) ** 2); };
const enTruth = (i: EnI) => xsOf(0, EN_S * EN_T, 31).map(enEnv(i));
const envelope = defineProbe<EnI, number[]>({
  id: 'stability.exponential/envelope', concept: 'stability.exponential', pattern: 'sketch-curve', prompt: 'Sketch the bound m e^(−αt)‖x₀‖.', difficulty: 2,
  generate: (r) => ({ m: r.pick([1.5, 2, 3]), x0: r.pick([1, 1.5]), al: r.pick([0.4, 0.6, 1]) }),
  scene: (i) => scene2(EN_VIEW, ...tAxes(EN_S * EN_T, -0.2, 5.6, 't', '‖x‖', intTicks(EN_T, EN_S)), ...yTicks([[1, '1'], [2, '2'], [3, '3'], [4, '4']]),
    ...plot(enTraj(i), 0, 12, EN_VIEW, 'given', 2), pt([0, i.x0], 'given', 6, '‖x₀‖'),
    txt([9, 5.4], `m = ${n(i.m)},  α = ${n(i.al)}`, 20, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: EN_S * EN_T, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: enTruth,
  judge: sketchJudge(enTruth, 0.3),
  reveal: (i) => [...plot(enEnv(i), 0, 12, EN_VIEW, 'truth', 3), truthText([7, enEnv(i)(7) + 0.6], 'envelope', 15)],
  hints: (i) => [
    [ring([0, i.m * i.x0], 0.4), ring([0, i.x0], 0.3)],
    [note([4, 4.6], `starts at m·‖x₀‖`, 15)],
    [seg([0, i.m * i.x0], [0.6, i.m * i.x0], 'hint', 4), note([1.6, i.m * i.x0 + 0.4], n(i.m * i.x0), 14)],
    [mark([(Math.log(2) / i.al) * EN_S, (i.m * i.x0) / 2], 'half')],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[0]! - i.x0) < 0.25 && i.m > 1, hint: (i) => [note([6, 3.6], `× m = ${n(i.m)} at t = 0`, 14)] },
    { test: (p, i) => rms(p, xsOf(0, 12, 31).map((X) => i.m * i.x0 * Math.exp((-i.al * X) / EN_S / 3))) < 0.3, hint: () => [note([6, 3.6], 'decays faster: α', 14)] },
  ],
});

// Which decay is exponential? Equal halving times.
const DC_POOL: { f: (t: number) => number; exp: boolean }[] = [
  { f: (t) => Math.exp(-0.35 * t), exp: true }, { f: (t) => Math.exp(-0.5 * t), exp: true }, { f: (t) => Math.exp(-0.7 * t), exp: true },
  { f: (t) => 1 / (1 + t), exp: false }, { f: (t) => 1 / (1 + t) ** 2, exp: false }, { f: (t) => 1 / Math.sqrt(1 + t), exp: false }, { f: (t) => 2 / (2 + t), exp: false },
];
const DC_MINI: Box4 = [-0.8, -0.35, 10.6, 1.3];
const halfTimes = (f: (t: number) => number) => [0.5, 0.25, 0.125].map((lv) => { let lo = 0, hi = 10; if (f(hi) > lv) return -1; for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (f(m) > lv) lo = m; else hi = m; } return lo; }).filter((t) => t > 0);
const dcCard = (f: (t: number) => number): Scene2 => scene2(DC_MINI, arr([0, 0], [10.2, 0], 'fixed', 1.4), arr([0, 0], [0, 1.2], 'fixed', 1.4),
  ...plot(f, 0, 10, DC_MINI, 'given', 2.5, {}, 50), ...halfTimes(f).flatMap((t): El2[] => [pt([t, f(t)], 'accent', 4), seg([t, 0], [t, f(t)], 'accent', 1, { dash: true })]));
interface DcI { ids: number[] }
const pickExp = defineProbe<DcI, number>({
  id: 'stability.exponential/pick-exponential', concept: 'stability.exponential', pattern: 'pick-picture', prompt: 'Which decay is exponential?', difficulty: 2,
  generate: (r) => ({ ids: r.shuffle([r.int(0, 2), ...pickSome(r, [3, 4, 5, 6], 3)]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 0.8], '‖x‖ ≤ m e^(−αt)', 26), txt([0, -0.6], 'dots: halving times', 15, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.ids.map((j) => dcCard(DC_POOL[j]!.f)) }),
  truth: (i) => i.ids.findIndex((j) => DC_POOL[j]!.exp),
  reveal: () => [truthText([0, -1.5], 'equal halving gaps', 18)],
  hints: () => [
    [note([0, -1.5], 'compare dot gaps', 15)],
    [note([0, 1.7], 'halves on a clock', 14)],
    [note([0, -1.95], 'growing gaps: slower', 14)],
    [note([-2, 1.4], 'equal gaps ✓', 14)],
  ],
  misconceptions: [{ test: (p, i) => !DC_POOL[i.ids[p]!]!.exp, hint: () => [note([0, -1.95], 'its gaps keep growing', 14)] }],
});

// Read the rate α from a decaying curve.
interface FrI { al: number }
const FR_S = 2, FR_T = 6, FR_X0 = 4, FR_VIEW: Box4 = [-1.6, -1, 13.6, 5];
const fitRate = defineProbe<FrI, number>({
  id: 'stability.exponential/fit-rate', concept: 'stability.exponential', pattern: 'set-value', prompt: 'Set the rate α of this decay.', difficulty: 3,
  generate: (r) => ({ al: r.pick([0.25, 0.5, 0.75, 1, 1.5]) }),
  scene: (i) => scene2(FR_VIEW, ...tAxes(FR_S * FR_T, -0.2, 4.6, 't', '‖x‖', intTicks(FR_T, FR_S)), ...yTicks([[1, '1'], [2, '2'], [3, '3'], [4, '4']]),
    ...[1, 2, 3, 4].map((y) => seg([0, y], [12, y], 'fixed', 0.8, { opacity: 0.4 })),
    ...plot((X) => FR_X0 * Math.exp((-i.al * X) / FR_S), 0, 12, FR_VIEW, 'given', 3), txt([8.5, 4.2], '‖x‖ = 4 e^(−αt)', 18)),
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => i.al,
  tolerance: 0.06,
  reveal: (i) => [{ k: 'point', at: [FR_S / i.al, FR_X0 / Math.E], role: 'truth', size: 7 }, truthText([FR_S / i.al + 1.4, FR_X0 / Math.E + 0.5], `α = ${n(i.al)}`, 16)],
  hints: (i) => [
    [ring([0, FR_X0], 0.4)],
    [note([8.5, 3.4], 'after 1/α: ÷ e', 15)],
    [seg([0, FR_X0 / Math.E], [12, FR_X0 / Math.E], 'hint', 2, { dash: true }), note([11, FR_X0 / Math.E + 0.3], '4/e ≈ 1.47', 13)],
    [mark([FR_S / i.al, FR_X0 / Math.E], 't = 1/α')],
  ],
  misconceptions: [{ test: (p, i) => Math.abs(p - 1 / i.al) < 0.06 && i.al !== 1, hint: () => [note([8.5, 2.6], 'α is 1 over that time', 14)] }],
});

export const probes = [
  shiftOrigin, pickRests, uprightNudge, dampedHanging, pendPortrait, largestDelta, stableNotConv, asymNorm, pickBoth,
  leaveFastest, saddleDistance, pickDelta, whichVaries, basinsUniform, twoWell, pickGlobal, envelope, pickExp, fitRate,
];
void solve; void eig2; void sum; void scramble; void truthArrow;
