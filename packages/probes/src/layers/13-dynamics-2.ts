// Dynamics, part 2: rigid-body Newton–Euler, then the robot equation Mθ̈ + Cθ̇ + N = τ.
// Every probe is a picture: spinning bodies with ω / L / torque arrows, arms with joint-rate
// curls, energies as bars, inertia entries plotted against posture, and matrix-cell maps.
// Conventions: planar arms are drawn 2 world units per metre, angles in degrees counter-clockwise,
// g = 10 m/s² so the numbers stay clean. Two-link physics comes from @crucible/math (twoLink*).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Rng, type ProbeDef,
} from '../kit.ts';
import {
  simulate, twoLinkDefault, twoLinkM, twoLinkC, twoLinkN, twoLinkAccel, twoLinkEnergy, type TwoLink,
  cross, mulV, mul, transpose, det, hat, type Mat,
} from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type View = readonly [number, number, number, number];
interface Ex { dash?: boolean; opacity?: number }
const u = (deg: number): V2 => [Math.cos(deg * DEG), Math.sin(deg * DEG)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const perpP = (a: V2): V2 => [-a[1], a[0]];
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const rotP = (p: V2, deg: number, c: V2 = [0, 0]): V2 => {
  const t = deg * DEG, x = p[0] - c[0], y = p[1] - c[1];
  return [c[0] + x * Math.cos(t) - y * Math.sin(t), c[1] + x * Math.sin(t) + y * Math.cos(t)];
};
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const sgn = (x: number) => (x > 0 ? `+${n(x)}` : n(x));
const LET = ['A', 'B', 'C', 'D'];

const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5, ex: Ex = {}): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}), ...ex });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2, ex: Ex = {}): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, { closed: true, fill, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: Ex & { fill?: boolean } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const armE = (pts: readonly V2[], role: Role = 'given', ex: { opacity?: number; dash?: boolean; width?: number } = {}): El2 => ({ k: 'arm', pts, role, ...ex });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 30): El2 => ({ k: 'matrix', at, rows, role, cell });
const GRID: El2 = { k: 'grid', step: 1, role: 'fixed' };
const gridL = (labels = 1): El2 => ({ k: 'grid', step: 1, role: 'fixed', labels });
/** ⊙ an axis out of the page. */
const dotAx = (at: V2, role: Role = 'accent', size = 26): El2 => txt(at, '⊙', role, size);

/** A curved arrow about c from angle a0 to a1 (degrees), head at a1. */
function curl(c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string, width = 2.5): El2[] {
  const N = 16, pts: V2[] = [];
  for (let k = 0; k <= N; k++) pts.push(addP(c, mulP(u(a0 + ((a1 - a0) * k) / N), r)));
  return [poly(pts.slice(0, -1), role, width), arr(pts[N - 1]!, pts[N]!, role, label, width)];
}
/** A joint-rate curl: counter-clockwise for w > 0, wider for bigger |w|. */
function rateCurl(c: V2, w: number, role: Role = 'accent', label?: string, r = 0.55): El2[] {
  if (Math.abs(w) < 1e-9) return label ? [txt(addP(c, [0, r + 0.4]), label, role, 14)] : [];
  const span = 70 + 35 * Math.min(Math.abs(w), 3), a0 = 90 - span / 2, a1 = 90 + span / 2;
  return [...curl(c, r, w > 0 ? a0 : a1, w > 0 ? a1 : a0, role), ...(label ? [txt(addP(c, [0, r + 0.45]), label, role, 14)] : [])];
}
/** Planar chain (relative joint angles in degrees). */
function fk(L: readonly number[], q: readonly number[], base: V2 = [0, 0]) {
  const pts: V2[] = [base]; let a = 0, p = base;
  L.forEach((l, i) => { a += q[i]!; p = addP(p, mulP(u(a), l)); pts.push(clP(p)); });
  return { pts, tip: pts[pts.length - 1]! };
}
/** Time/angle plot axes: horizontal axis along y = y0 from x0 to x1, vertical axis at x0. */
function axes(x0: number, x1: number, y0: number, ylo: number, yhi: number, xl: string, yl: string): El2[] {
  return [arr([x0, y0], [x1 + 0.4, y0], 'fixed', undefined, 1.6), arr([x0, ylo], [x0, yhi], 'fixed', undefined, 1.6),
    txt([x1 + 0.5, y0 - 0.45], xl, 'fixed', 14), txt([x0 + 0.15, yhi + 0.3], yl, 'fixed', 14)];
}
const xTick = (x: number, y0: number, label: string): El2[] => [seg([x, y0 - 0.1], [x, y0 + 0.1], 'fixed', 1.5), txt([x, y0 - 0.4], label, 'fixed', 12)];
const yTick = (x0: number, y: number, label: string): El2[] => [seg([x0 - 0.1, y], [x0 + 0.1, y], 'fixed', 1.5), txt([x0 - 0.5, y], label, 'fixed', 12)];
/** y = f(x) as a light polyline. */
const plot = (f: (x: number) => number, x0: number, x1: number, role: Role = 'given', width = 2.5, ex: Ex = {}, N = 48): El2 =>
  poly(Array.from({ length: N + 1 }, (_, k): V2 => { const x = x0 + ((x1 - x0) * k) / N; return [x, f(x)]; }), role, width, ex);
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: (i: I) => number) => (p: number[], i: I) => { const e = rms(p, truth(i)); return { ok: e <= tol(i), err: e }; };
/** One targeted hint per wrong card of a choice probe. */
function optMis<I extends { answer: number }>(count: number, hint: (i: I, k: number) => (El2 | El3)[]) {
  return Array.from({ length: count }, (_, k) => ({ test: (p: number, i: I) => p === k && k !== i.answer, hint: (i: I) => hint(i, k) }));
}
/** A small n×n grid of cells; `on` cells are filled. Cell (i, j) is row i, column j (1-based). */
function cellGrid(nn: number, at: V2, s: number, on: readonly (readonly [number, number])[], role: Role = 'accent'): El2[] {
  const out: El2[] = [];
  for (let i = 1; i <= nn; i++) for (let j = 1; j <= nn; j++) {
    const x = at[0] + (j - 1) * s, y = at[1] - (i - 1) * s, isOn = on.some(([a, b]) => a === i && b === j);
    out.push(rect(x, y - s, x + s, y, isOn ? role : 'fixed', isOn, isOn ? 2.5 : 1.2));
  }
  return out;
}
/** A card showing one highlighted cell of an n×n matrix. */
function cellCard(nn: number, cell: readonly [number, number], name: string): Scene2 {
  const s = 3 / nn;
  return scene2([-2.2, -2.6, 2.2, 2.0], ...cellGrid(nn, [-1.5, 1.6], s, [cell]), txt([0, -2.1], `${name}${sub(cell[0])}${sub(cell[1])}`, 'given', 18));
}
const SUBS = '₀₁₂₃₄₅₆₇₈₉';
const sub = (k: number) => String(k).split('').map((c) => SUBS[Number(c)]).join('');

// Two-link arm physics (from @crucible/math), drawn 2 units per metre.
const TL: TwoLink = { ...twoLinkDefault, g: 10 };
const S = 2;
/** Joint positions of the two-link arm (angles in degrees: q1 from +x, q2 relative). */
const arm2 = (q1: number, q2: number, base: V2 = [0, 0], s = S): V2[] => fk([TL.l1 * s, TL.l2 * s], [q1, q2], base).pts;
const qr = (q1: number, q2: number): [number, number] => [q1 * DEG, q2 * DEG];

// 3D helpers
const ad3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (v: readonly number[], s: number): V3 => [v[0]! * s, v[1]! * s, v[2]! * s];
const d3 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);
const t3 = (at: V3, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at, text, role });
const I4: Mat = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];

void mark; void scramble; void mul; void transpose; void det; void hat; void twoLinkC; void twoLinkAccel; void simulate; void twoLinkEnergy; void twoLinkN; void twoLinkM;
void rotP; void perpP; void unitP; void subP; void d3; void sc3; void ad3; void t3; void I4; void cross; void mulV; void circ; void GRID; void LET; void sgn; void cellCard; void optMis; void sketchJudge; void xsOf; void plot; void axes; void xTick; void yTick; void rateCurl; void dotAx; void gridL; void mat; void armE; void rect; void pt; void txt; void arr; void seg; void dst; void lenP; void qr; void arm2;
void scene3; void ring3; void nudge3; void note3; void truthPoint; void truthArrow; void truthText; void shuffled; void box; void nudge; void note; void ring;
export type { Rng, View };

// ═════════════ dynamics.euler-equation ═════════════
// Top view of a lopsided body spinning steadily about the vertical (⊙). Its angular momentum L
// has a sideways part that turns with the body; the torque needed is the velocity of L's tip.
interface HoldI { phi: number; L: number; w: number }
const holdL = (i: HoldI) => mulP(u(i.phi), i.L);
const holdTau = (i: HoldI): V2 => clP(mulP(perpP(holdL(i)), i.w));
P.push(defineProbe<HoldI, V2>({
  id: 'dynamics.euler-equation/hold-torque', concept: 'dynamics.euler-equation', pattern: 'place-vector', prompt: 'Draw the torque that keeps it spinning.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { phi: r.int(0, 7) * 45, L: r.pick([1, 1.5, 2]), w: r.pick([1, -1, 2, -2]) };
      if (Math.abs(i.w) * i.L <= 3) return i;
    }
  },
  scene: (i) => {
    const Lv = holdL(i), top = mulP(u(i.phi + 180), 2.6), bot = mulP(u(i.phi), 2.6);
    return scene2([-7, -3.6, 7, 3.6], gridL(1),
      seg(top, bot, 'fixed', 3, { opacity: 0.45 }), pt(top, 'fixed', 11), pt(bot, 'fixed', 9), txt(addP(top, mulP(u(i.phi + 180), 0.6)), 'upper', 'fixed', 13),
      circ([0, 0], i.L, 'fixed', { dash: true }),
      arr([0, 0], Lv, 'given', 'L', 3.5),
      dotAx([0, 0], 'accent', 18),
      ...curl([-5.2, 2.2], 0.5, i.w > 0 ? 200 : 520, i.w > 0 ? 520 : 200, 'accent'), txt([-5.2, 3.15], `ω = ${n(Math.abs(i.w))} ⊙`, 'accent', 18),
      txt([5.2, 3.15], 'top view', 'fixed', 14), txt([5.2, 2.6], '1 grid = 1 unit', 'fixed', 12));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.4, -0.4], snap: 0.1 }),
  truth: holdTau,
  tolerance: 0.3,
  reveal: (i) => {
    const Lv = holdL(i), t = holdTau(i);
    return [truthArrow([0, 0], t, 'τ = ω × L'), arr(Lv, addP(Lv, mulP(t, 0.5)), 'truth', undefined, 1.5, { dash: true })];
  },
  hints: (i) => {
    const Lv = holdL(i), s = Math.sign(i.w);
    return [
      [ring(Lv, 0.35), note([-5, -2.2], 'L turns too', 15)],
      [...curl([0, 0], i.L + 0.35, i.phi + s * 8, i.phi + s * 70, 'hint')],
      [seg(mulP(unitP(perpP(Lv)), -3.4), mulP(unitP(perpP(Lv)), 3.4), 'hint', 1.5, { dash: true }), note([-5, -2.8], 'τ = dL/dt ⟂ L', 15)],
      [note([5, -2.8], `|τ| = ${n(Math.abs(i.w))} × ${n(i.L)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => lenP(p) < 0.35, hint: () => [note([5, -2.2], 'steady spin still needs τ', 15)] },
    { test: (p, i) => dst(p, mulP(holdTau(i), -1)) < 0.35, hint: () => [note([5, -2.2], 'τ follows the spin sense', 15)] },
    { test: (p, i) => lenP(p) > 0.35 && Math.abs(p[0] * holdL(i)[1] - p[1] * holdL(i)[0]) < 0.3 * lenP(p), hint: () => [note([5, -2.2], 'τ turns L: ⟂ to L', 15)] },
  ],
}));

// Spin in the plane of two principal axes: the torque is the parallelogram area of ω and Iω.
interface AreaI { a: number; b: number; Ia: number; Ib: number }
const areaT = ({ a, b, Ia, Ib }: AreaI) => Math.abs(a * b * (Ib - Ia));
P.push(defineProbe<AreaI, number>({
  id: 'dynamics.euler-equation/steady-torque', concept: 'dynamics.euler-equation', pattern: 'set-value', prompt: 'Torque to keep this spin steady?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const princ = r() < 0.35;
      const i = { a: r.pick([0, 1, 2]), b: r.pick([0, 1, 2]), Ia: r.pick([1, 2, 3]), Ib: r.pick([1, 2, 3]) };
      if (i.a + i.b === 0 || i.a * i.Ia > 6 || i.b * i.Ib > 6) continue;
      if (princ === (areaT(i) === 0)) return i;
    }
  },
  scene: (i) => {
    const w: V2 = [i.a, i.b], Iw: V2 = [i.Ia * i.a, i.Ib * i.b];
    return scene2([-1.2, -1.4, 9.2, 7.4], gridL(1),
      arr([0, 0], w, 'accent', 'ω', 3.5), arr([0, 0], Iw, 'given', 'Iω', 2.5),
      txt([7.6, 6.4], 'I =', 'given', 18), mat([8.0, 6.9], [[i.Ia, 0], [0, i.Ib]], 'given', 26),
      txt([7.9, 4.6], 'axes: principal', 'fixed', 13), txt([7.9, 4.0], 'τ ⟂ page', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, start: 10, display: 'slider' }),
  truth: areaT,
  reveal: (i) => {
    const w: V2 = [i.a, i.b], Iw: V2 = [i.Ia * i.a, i.Ib * i.b];
    return [poly([[0, 0], w, addP(w, Iw), Iw], 'truth', 2, { closed: true, fill: true }), truthText([7.9, 2.6], `|τ| = ${areaT(i)}`, 22)];
  },
  hints: (i) => {
    const w: V2 = [i.a, i.b], Iw: V2 = [i.Ia * i.a, i.Ib * i.b];
    return [
      [ring(w, 0.35), ring(Iw, 0.35)],
      [note([7.9, 3.3], '|τ| = |ω × Iω|', 15)],
      [poly([[0, 0], w, addP(w, Iw), Iw], 'hint', 2, { closed: true }), note([7.9, 2.6], 'the area', 15)],
      [note([7.9, 1.9], `${i.a}·${Iw[1]} − ${i.b}·${Iw[0]}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => areaT(i) === 0 && p > 0, hint: () => [note([7.9, 1.2], 'Iω ∥ ω: nothing turns', 14)] },
    { test: (p, i) => p === i.a * i.a * i.Ia + i.b * i.b * i.Ib && p !== areaT(i), hint: () => [note([7.9, 1.2], 'cross product, not dot', 14)] },
  ],
}));

// ═════════════ dynamics.euler-body ═════════════
// Torque-free box spun almost about its middle axis: ω₂ flips over and back again and again.
interface FlipI { I: number[]; eps: number; s: number }
const eulerF = (I: readonly number[]) => (_t: number, w: number[]) => [
  ((I[1]! - I[2]!) * w[1]! * w[2]!) / I[0]!, ((I[2]! - I[0]!) * w[2]! * w[0]!) / I[1]!, ((I[0]! - I[1]!) * w[0]! * w[1]!) / I[2]!];
const flipCache = new Map<string, { t: number; x: number[] }[]>();
function flipSim(i: FlipI) {
  const key = JSON.stringify(i);
  let s = flipCache.get(key);
  if (!s) { s = simulate(eulerF(i.I), [i.eps, 1.5 * i.s, i.eps], 45, 0.05); flipCache.set(key, s); }
  return s;
}
const simAt = (s: { t: number; x: number[] }[], t: number, k: number) => {
  const h = s[1]!.t - s[0]!.t, j = Math.min(s.length - 2, Math.max(0, Math.floor(t / h))), f = (t - s[j]!.t) / h;
  return s[j]!.x[k]! * (1 - f) + s[j + 1]!.x[k]! * f;
};
function flipTimes(i: FlipI) {
  const s = flipSim(i), z: number[] = [];
  for (let k = 1; k < s.length; k++) if (Math.sign(s[k]!.x[1]!) !== Math.sign(s[k - 1]!.x[1]!)) z.push(s[k]!.t);
  const t1 = z[0]!, Pd = z[1]! - z[0]!;
  return { t1, Pd, Tg: t1 + Pd / 2, total: t1 + 1.5 * Pd };
}
const FY = 1.6;
const flipX = (i: FlipI) => 12 / flipTimes(i).total;
const flipXs = (i: FlipI) => xsOf(flipTimes(i).Tg * flipX(i), 12, 31);
const flipTruth = (i: FlipI) => flipXs(i).map((x) => cl(FY * simAt(flipSim(i), x / flipX(i), 1)));
P.push(defineProbe<FlipI, number[]>({
  id: 'dynamics.euler-body/middle-axis-flip', concept: 'dynamics.euler-body', pattern: 'sketch-curve', prompt: 'No torque. Sketch ω₂ from here on.', difficulty: 4,
  generate: (r) => ({ I: r.pick([[1, 2, 3], [1, 2, 4], [2, 3, 4]]), eps: r.pick([0.15, 0.2, 0.3]), s: r.sign() }),
  scene: (i) => {
    const X = flipX(i), { Tg } = flipTimes(i), sim = flipSim(i);
    return scene2([-1.6, -3.9, 13.6, 4.4],
      ...axes(0, 12, 0, -3.3, 3.3, 't', 'ω₂'),
      ...yTick(0, 1.5 * FY, '1.5'), ...yTick(0, -1.5 * FY, '−1.5'),
      seg([0, 1.5 * FY], [12, 1.5 * FY], 'fixed', 0.8, { dash: true, opacity: 0.5 }), seg([0, -1.5 * FY], [12, -1.5 * FY], 'fixed', 0.8, { dash: true, opacity: 0.5 }),
      plot((x) => FY * simAt(sim, x / X, 1), 0, Tg * X, 'given', 3),
      seg([Tg * X, -3.3], [Tg * X, 3.3], 'accent', 1.5, { dash: true }), txt([Tg * X, 3.75], 'now', 'accent', 14),
      txt([9.8, 3.8], `I = ${i.I.join(', ')}`, 'given', 15), txt([3.0, 3.8], 'spin ≈ middle axis', 'given', 14));
  },
  widget: (i) => ({ k: 'sketch', from: flipTimes(i).Tg * flipX(i), to: 12, samples: 31, yMin: -3.2, yMax: 3.2 }),
  truth: flipTruth,
  judge: sketchJudge(flipTruth, () => 1.3),
  reveal: (i) => [plot((x) => FY * simAt(flipSim(i), x / flipX(i), 1), flipTimes(i).Tg * flipX(i), 12, 'truth', 3), truthText([9, -3.6], 'flips back', 15)],
  hints: (i) => {
    const X = flipX(i), { t1, Pd, Tg } = flipTimes(i);
    return [
      [ring([t1 * X, 0], 0.6)],
      [note([(Tg * X + 12) / 2, 1.5 * FY * i.s], 'it flips back', 15)],
      [{ k: 'interval', a: (t1 + Pd * 0.75) * X, b: (t1 + Pd * 1.25) * X, y: 0, role: 'hint' }, note([(t1 + Pd) * X, -0.55], 'flip in here', 13)],
      [plot((x) => FY * simAt(flipSim(i), x / X, 1), Tg * X, (t1 + Pd * 0.75) * X, 'hint', 2.5, { dash: true }), note([Tg * X + 0.3, 0.5], 'dwell first', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, flipXs(i).map(() => -1.5 * FY * i.s)) < 1.5, hint: () => [note([6, -3.6], 'it keeps flipping back', 14)] },
  ],
}));

// Spin nearly about one principal axis of a box (I = 1, 2, 3); pick the matching plot of ω₁, ω₂, ω₃.
type SpinKind = 'steady' | 'flips' | 'fades' | 'switches';
interface StabI { axis: number; kinds: SpinKind[]; answer: number }
const STAB_T = 14;
const stabCache = new Map<string, number[][]>();
/** Three component curves (30 samples over STAB_T) for a behaviour, main component = axis. */
function stabCurves(axis: number, kind: SpinKind): number[][] {
  const key = `${axis}${kind}`, hit = stabCache.get(key); if (hit) return hit;
  const ts = xsOf(0, STAB_T, 30), others = [0, 1, 2].filter((k) => k !== axis);
  let out: number[][] = [[], [], []];
  if (kind === 'steady' || kind === 'flips' || kind === 'fades') {
    // simulate about the largest axis (steady) or the middle axis (flips), then relabel components
    const src = kind === 'flips' ? 1 : 2, w0 = [0.2, 0.2, 0.2]; w0[src] = 1.5;
    const s = simulate(eulerF([1, 2, 3]), w0, STAB_T, 0.05), so = [0, 1, 2].filter((k) => k !== src);
    const map = [0, 0, 0]; map[axis] = src; map[others[0]!] = so[0]!; map[others[1]!] = so[1]!;
    out = [0, 1, 2].map((c) => ts.map((t) => simAt(s, t, map[c]!) * (kind === 'fades' ? Math.exp(-t / 4) : 1)));
  } else {
    const sig = (t: number) => 1 / (1 + Math.exp(-(t - STAB_T / 2) * 1.2));
    out[axis] = ts.map((t) => 1.5 * (1 - sig(t))); out[others[0]!] = ts.map((t) => 1.5 * sig(t)); out[others[1]!] = ts.map(() => 0.15);
  }
  stabCache.set(key, out);
  return out;
}
const AXR: Role[] = ['x', 'y', 'z'];
function stabCard(axis: number, kind: SpinKind): Scene2 {
  const c = stabCurves(axis, kind), ts = xsOf(0, 10, 30);
  return scene2([-0.6, -2.4, 10.6, 2.4], seg([0, 0], [10, 0], 'fixed', 1.2), seg([0, -2.1], [0, 2.1], 'fixed', 1.2),
    ...[0, 1, 2].map((k) => poly(ts.map((x, j): V2 => [x, cl(c[k]![j]!)]), AXR[k]!, k === axis ? 3 : 2)));
}
/** Oblique sketch of a box: x right, y into the page (up-right), z up. */
const obq = (p: readonly number[]): V2 => [cl(p[0]! + 0.5 * p[1]!), cl(p[2]! + 0.35 * p[1]!)];
function boxObl(h: V3, role: Role = 'given', at: V2 = [0, 0]): El2[] {
  const c = (sx: number, sy: number, sz: number) => addP(obq([sx * h[0], sy * h[1], sz * h[2]]), at);
  return [
    poly([c(-1, -1, -1), c(1, -1, -1), c(1, -1, 1), c(-1, -1, 1)], role, 1.8, { closed: true, fill: true }),
    poly([c(-1, -1, 1), c(1, -1, 1), c(1, 1, 1), c(-1, 1, 1)], role, 1.8, { closed: true, fill: true, opacity: 0.7 }),
    poly([c(1, -1, -1), c(1, 1, -1), c(1, 1, 1), c(1, -1, 1)], role, 1.8, { closed: true, fill: true, opacity: 0.85 }),
  ];
}
const BOXH: V3 = [1.6, 1.0, 0.4];
const AXD: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const AXLEN = [2.6, 2.0, 1.6];
P.push(defineProbe<StabI, number>({
  id: 'dynamics.euler-body/stable-axis', concept: 'dynamics.euler-body', pattern: 'pick-picture', prompt: 'No torque. Which plot matches this spin?', difficulty: 3,
  generate: (r) => {
    const axis = r.pick([0, 1, 2, 1]), correct: SpinKind = axis === 1 ? 'flips' : 'steady';
    const { options, answer } = shuffled(r, correct, (['steady', 'flips', 'fades', 'switches'] as SpinKind[]).filter((k) => k !== correct));
    return { axis, kinds: options, answer };
  },
  scene: ({ axis }) => scene2([-4.5, -2.6, 5.5, 3.2],
    ...boxObl(BOXH),
    ...[0, 1, 2].flatMap((k): El2[] => [arr(obq([0, 0, 0]), obq(sc3(AXD[k]!, AXLEN[k]!)), AXR[k]!, undefined, 2),
      txt(addP(obq(sc3(AXD[k]!, AXLEN[k]! + 0.35)), [0.2, 0.1]), `I${sub(k + 1)} = ${k + 1}`, AXR[k]!, 15)]),
    arr(obq([0, 0, 0]), obq(ad3(sc3(AXD[axis]!, AXLEN[axis]! * 0.85), [0.12, 0.12, 0.12].map((x, k) => (k === axis ? 0 : x)))), 'accent', 'ω', 3.5),
    txt([-3.2, 2.7], 'plots: ω₁ ω₂ ω₃', 'fixed', 14), txt([-3.2, 2.2], 'colours = axes', 'fixed', 13)),
  widget: ({ axis, kinds }) => ({ k: 'choice', options: kinds.map((k) => stabCard(axis, k)) }),
  truth: ({ answer }) => answer,
  reveal: ({ axis }) => [truthText([2.6, -2.2], axis === 1 ? 'middle: flips' : `${axis === 0 ? 'smallest' : 'largest'}: steady`, 18)],
  hints: ({ axis }) => [
    [ring(obq(sc3(AXD[axis]!, AXLEN[axis]! + 0.35)), 0.6)],
    [note([2.6, 2.7], axis === 1 ? 'middle I' : axis === 0 ? 'smallest I' : 'largest I', 15)],
    [note([2.6, -1.6], 'torque-free: no fading', 14)],
    [note([2.6, -2.2], axis === 1 ? 'small parts grow' : 'small parts circle', 15)],
  ],
  misconceptions: optMis<StabI>(4, (i, k) => [note([2.6, -1.0], i.kinds[k] === 'fades' ? 'no torque, no energy loss' : i.kinds[k] === 'switches' ? 'spin cannot settle elsewhere' : i.kinds[k] === 'steady' ? 'the middle axis is unstable' : 'this axis is stable', 14)]),
}));

// Gyroscopic term ωᵇ × Iωᵇ: place its tip in the body frame.
interface GyroI { ij: [number, number]; I: number[]; a: number; b: number }
const gyroW = ({ ij, a, b }: GyroI): V3 => { const w = [0, 0, 0]; w[ij[0]] = a; w[ij[1]] = b; return [w[0]!, w[1]!, w[2]!]; };
const gyroIw = (g: GyroI): V3 => { const w = gyroW(g); return [g.I[0]! * w[0], g.I[1]! * w[1], g.I[2]! * w[2]]; };
const gyroT = (g: GyroI): V3 => { const c = cross(gyroW(g), gyroIw(g)); return [cl(c[0]), cl(c[1]), cl(c[2])]; };
P.push(defineProbe<GyroI, V3>({
  id: 'dynamics.euler-body/gyroscopic-term', concept: 'dynamics.euler-body', pattern: 'place-point', prompt: 'Place the tip of ω × Iω.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const g: GyroI = { ij: r.pick([[0, 1], [0, 2], [1, 2]] as [number, number][]), I: r.shuffle([1, 2, 3]), a: r.pick([1, -1, 2]), b: r.pick([1, -1, 2, -2]) };
      const Iw = gyroIw(g), t = gyroT(g), m = Math.hypot(...t);
      if (Math.max(...Iw.map(Math.abs)) <= 3 && m >= 0.9 && m <= 2.6) return g;
    }
  },
  scene: (g) => scene3([
    { k: 'box3', g: I4, half: [0.55, 0.4, 0.3], role: 'fixed', opacity: 0.12 },
    { k: 'frame3', g: I4, len: 1.4, role: 'fixed' },
    ...[0, 1, 2].map((k) => t3(sc3(AXD[k]!, 1.65), `e${sub(k + 1)}: I = ${g.I[k]}`, 'fixed')),
    { k: 'arrow3', from: [0, 0, 0], to: gyroW(g), role: 'accent', label: 'ω', width: 4 },
    { k: 'arrow3', from: [0, 0, 0], to: gyroIw(g), role: 'given', label: 'Iω' },
  ], { distance: 9, target: [0, 0, 0.2], yaw: -0.8, pitch: 0.42 }),
  widget: () => ({ k: 'point3', start: [-0.9, -0.9, 1.0] }),
  truth: gyroT,
  tolerance: 0.3,
  reveal: (g) => [{ k: 'arrow3', from: [0, 0, 0], to: gyroT(g), role: 'truth', label: 'ω × Iω', width: 4 }],
  hints: (g) => {
    const t = gyroT(g), k = [0, 1, 2].find((j) => !g.ij.includes(j))!, s = Math.sign(t[k]!);
    return [
      [ring3(gyroW(g), 0.2), ring3(gyroIw(g), 0.2)],
      [{ k: 'axis3', point: [0, 0, 0], dir: AXD[k]!, length: 5, role: 'hint' }, note3(sc3(AXD[k]!, -1.9), '⟂ to both')],
      [nudge3([0, 0, 0], sc3(AXD[k]!, s * 0.8), 'this way')],
      [note3(ad3(sc3(AXD[k]!, s * 2.2), [0, 0, 0.3]), `|${n(g.a)}·${n(g.b)}·(${g.I[g.ij[1]]} − ${g.I[g.ij[0]]})|`)],
    ];
  },
  misconceptions: [
    { test: (p, g) => d3(p, sc3(gyroT(g), -1)) < 0.3, hint: () => [note3([0, 0, 2.4], 'right hand: ω, then Iω')] },
    { test: (p) => Math.hypot(...p) < 0.3, hint: () => [note3([0, 0, 2.4], 'Iω not ∥ ω: not zero')] },
  ],
}));

// Torque-free spin Ω about one principal axis plus a small wobble ε on the other two: the
// gyroscopic term sets ε̇ = I⁻¹(Iω × ω). Around the middle axis the ε-field is a saddle (some
// wobbles grow, so the spin flips); around the extreme axes it circulates (the wobble just circles).
interface DriftI { k: number; W: number; e: V2 }
const DR_I = [1, 2, 3], DR_O: V2 = [3.7, -0.1], DR_C: V2 = [-4.4, -0.9], DR_START: V2 = [0.5, 0.5];
const drOth = (k: number) => [0, 1, 2].filter((x) => x !== k) as [number, number];
const drW = ({ k, W }: DriftI, e: V2) => { const w = [0, 0, 0], [a, b] = drOth(k); w[k] = W; w[a] = e[0]; w[b] = e[1]; return w; };
/** ε̇ (the two small components' rates) at wobble e. */
const drRate = (i: DriftI, e: V2): V2 => { const f = eulerF(DR_I)(0, drW(i, e)), [a, b] = drOth(i.k); return [cl(f[a]!), cl(f[b]!)]; };
const drTruth = (i: DriftI): V2 => clP(addP(addP(DR_O, i.e), drRate(i, i.e)));
/** Component c of ω̇ written out: (I_{c+1} − I_{c+2})·ω_{c+1}·ω_{c+2} / I_c with this instance's numbers. */
const drTerm = (i: DriftI, c: number) => {
  const w = drW(i, i.e), c1 = (c + 1) % 3, c2 = (c + 2) % 3, p = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
  return `ε̇${sub(c + 1)} = (${DR_I[c1]} − ${DR_I[c2]})·${p(w[c1]!)}·${p(w[c2]!)} / ${DR_I[c]}`;
};
P.push(defineProbe<DriftI, V2>({
  id: 'dynamics.euler-body/spin-drift', concept: 'dynamics.euler-body', pattern: 'place-vector', prompt: 'No torque. Draw how the small spin changes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i: DriftI = { k: r.pick([0, 1, 2, 1]), W: r.pick([1, 2, -1]), e: [r.pick([-2, -1, 0, 1, 2]), r.pick([-2, -1, 0, 1, 2])] };
      const d = drRate(i, i.e), t = subP(drTruth(i), DR_O);
      if (lenP(i.e) < 0.9 || lenP(d) < 0.6 || dst(d, DR_START) < 0.7 || Math.abs(t[0]) > 3.2 || Math.abs(t[1]) > 3.2) continue;
      return i;
    }
  },
  scene: (i) => {
    const [a, b] = drOth(i.k), O = DR_O, tip = addP(O, i.e);
    const ax = (k: number, s = 1): V2 => addP(obq(sc3(AXD[k]!, AXLEN[k]! * s)), DR_C);
    return scene2([-7.5, -3.7, 7.5, 3.7],
      ...boxObl(BOXH, 'given', DR_C),
      ...[0, 1, 2].flatMap((k): El2[] => [arr(DR_C, ax(k), AXR[k]!, undefined, 2), txt(addP(ax(k, 1.14), [0.25, 0.1]), `I${sub(k + 1)} = ${DR_I[k]}`, AXR[k]!, 14)]),
      arr(DR_C, addP(DR_C, mulP(subP(ax(i.k), DR_C), 0.85 * Math.sign(i.W))), 'accent', undefined, 4.5),
      txt(addP(addP(DR_C, mulP(subP(ax(i.k), DR_C), 0.5 * Math.sign(i.W))), mulP(unitP(perpP(subP(ax(i.k), DR_C))), 0.6)), `Ω = ${Math.abs(i.W)}`, 'accent', 15),
      txt([-4.4, 3.2], 'no torque', 'given', 15),
      ...[-3, -2, -1, 1, 2, 3].flatMap((g): El2[] => [seg(addP(O, [g, -3.2]), addP(O, [g, 3.2]), 'fixed', 0.8, { opacity: 0.35 }), seg(addP(O, [-3.2, g]), addP(O, [3.2, g]), 'fixed', 0.8, { opacity: 0.35 })]),
      arr(addP(O, [-3.3, 0]), addP(O, [3.4, 0]), AXR[a]!, undefined, 1.6), txt(addP(O, [3.4, -0.4]), `ε${sub(a + 1)}`, AXR[a]!, 15),
      arr(addP(O, [0, -3.3]), addP(O, [0, 3.4]), AXR[b]!, undefined, 1.6), txt(addP(O, [0.45, 3.35]), `ε${sub(b + 1)}`, AXR[b]!, 15),
      arr(O, tip, 'given', 'ε', 3), pt(tip, 'given', 6),
      txt([0.9, -3.3], 'ε̇ from tip', 'fixed', 13));
  },
  widget: (i) => ({ k: 'vector', from: addP(DR_O, i.e), start: addP(addP(DR_O, i.e), DR_START), snap: 0.1 }),
  truth: drTruth,
  tolerance: 0.3,
  reveal: (i) => {
    const O = DR_O;
    return [
      { k: 'field', f: (p: V2) => drRate(i, subP(p, O)), step: 1, scale: 0.3, region: [O[0] - 3, O[1] - 3, O[0] + 3, O[1] + 3], role: 'truth', opacity: 0.55 } as El2,
      truthArrow(addP(O, i.e), drTruth(i), 'ε̇'),
      truthText([-4.4, -3.1], i.k === 1 ? 'wobble grows: flips' : 'wobble circles: steady', 15),
    ];
  },
  hints: (i) => {
    const [a, b] = drOth(i.k);
    return [
      [ring(addP(DR_O, i.e), 0.35), ring(addP(DR_C, mulP(subP(addP(obq(sc3(AXD[i.k]!, AXLEN[i.k]!)), DR_C), DR_C), 0.85 * Math.sign(i.W))), 0.4)],
      [note([-4.4, 2.5], 'ω̇ = I⁻¹(Iω × ω)', 15)],
      [note([-4.4, -2.0], `ε̇${sub(a + 1)} from ε${sub(b + 1)}, ε̇${sub(b + 1)} from ε${sub(a + 1)}`, 14)],
      [note([-4.4, -2.55], drTerm(i, a), 13), note([-4.4, -3.05], drTerm(i, b), 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, addP(DR_O, i.e)) < 0.3, hint: () => [note([-4.4, 1.9], 'no torque, yet ω turns', 14)] },
    { test: (p, i) => dst(p, subP(addP(DR_O, i.e), drRate(i, i.e))) < 0.3, hint: () => [note([-4.4, 1.9], 'ω̇ = −I⁻¹(ω × Iω)', 14)] },
    {
      test: (p, i) => { const [a, b] = drOth(i.k), d = drRate(i, i.e), raw: V2 = [d[0] * DR_I[a]!, d[1] * DR_I[b]!]; return dst(raw, d) > 0.4 && dst(p, addP(addP(DR_O, i.e), raw)) < 0.3; },
      hint: () => [note([-4.4, 1.9], 'divide by each I', 14)],
    },
  ],
}));

// ═════════════ dynamics.newton-body ═════════════
// A spinning puck glides straight with no force: its own-frame x-velocity still swings.
interface PuckI { v: number; th0: number; s: number }
const PK_X = 2.5, PK_T = 4;
const puckXs = xsOf(0, PK_T * PK_X, 25);
const puckTruth = ({ v, th0, s }: PuckI) => puckXs.map((x) => cl(2 * v * Math.cos((th0 + s * 90 * (x / PK_X)) * DEG)));
P.push(defineProbe<PuckI, number[]>({
  id: 'dynamics.newton-body/spinning-puck', concept: 'dynamics.newton-body', pattern: 'sketch-curve', prompt: 'Sketch the body-frame x-velocity over one turn.', difficulty: 3,
  generate: (r) => ({ v: r.pick([1, 1.5]), th0: r.pick([0, 90, 180, 270]), s: r.sign() }),
  scene: ({ v, th0, s }) => scene2([-1.6, -3.8, 12.2, 6.2],
    seg([-0.8, 4.6], [11, 4.6], 'fixed', 1, { dash: true }),
    ...[0, 1, 2, 3, 4].flatMap((k): El2[] => {
      const c: V2 = [k * PK_X, 4.6], a = th0 + s * 90 * k;
      return [circ(c, 0.48, 'given', { fill: true, opacity: k === 0 ? 1 : 0.55 }), arr(c, addP(c, mulP(u(a), 0.75)), 'x', k === 0 ? 'xᵇ' : undefined, 2.5), txt([c[0], 3.75], `${k} s`, 'fixed', 12)];
    }),
    arr([-0.2, 5.6], [-0.2 + v, 5.6], 'accent', 'v', 3), txt([6.2, 5.75], `no force · ${s > 0 ? '↺' : '↻'} ¼ turn/s`, 'given', 14),
    ...axes(0, PK_T * PK_X, 0, -3.3, 3.0, 't', 'vᵇₓ'),
    ...[1, 2, 3, 4].flatMap((t) => xTick(t * PK_X, 0, `${t}`)),
    ...yTick(0, 2 * v, n(v)), ...yTick(0, -2 * v, n(-v))),
  widget: () => ({ k: 'sketch', from: 0, to: PK_T * PK_X, samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: puckTruth,
  reveal: (i) => [poly(puckXs.map((x, k): V2 => [x, puckTruth(i)[k]!]), 'truth', 3), truthText([5, -3.55], 'vᵇₓ = v cos θ', 15)],
  hints: (i) => [
    [ring([0, 4.6], 0.95)],
    [note([5, -3.55], 'v measured along xᵇ', 14)],
    [seg([0, 2 * i.v], [10, 2 * i.v], 'hint', 1.5, { dash: true }), seg([0, -2 * i.v], [10, -2 * i.v], 'hint', 1.5, { dash: true }), note([11.2, 2 * i.v], '±v', 14)],
    [mark([0, puckTruth(i)[0]!]), mark([PK_X, cl(2 * i.v * Math.cos((i.th0 + i.s * 90) * DEG))])],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, puckXs.map(() => puckTruth(i)[0]!)) < 0.77, hint: () => [note([5, -3.55], 'xᵇ turns, so vᵇₓ changes', 14)] },
    { test: (p, i) => rms(p, puckTruth(i).map((y) => -y)) < 0.77, hint: () => [note([5, -3.55], 'check xᵇ against v at 0 s', 14)] },
  ],
}));

// A car turning at constant speed: draw the term ωᵇ × m vᵇ (it points into the turn).
interface CarI { h: number; m: number; v: number; w: number }
const carT = ({ h, m, v, w }: CarI): V2 => clP(mulP(perpP(u(h)), m * v * w));
const CAR: V2[] = [[-0.9, -0.5], [0.85, -0.5], [1.05, 0], [0.85, 0.5], [-0.9, 0.5]];
P.push(defineProbe<CarI, V2>({
  id: 'dynamics.newton-body/turning-car', concept: 'dynamics.newton-body', pattern: 'place-vector', prompt: 'Draw ωᵇ × m vᵇ for this car.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { h: r.int(0, 7) * 45, m: r.pick([1, 2]), v: r.pick([1, 2]), w: r.pick([0.5, -0.5, 1, -1]) };
      const f = i.m * i.v * Math.abs(i.w);
      if (f >= 1 && f <= 2.5 && i.v / Math.abs(i.w) <= 3) return i;
    }
  },
  scene: (i) => {
    const R = i.v / Math.abs(i.w), c0 = mulP(perpP(u(i.h)), R * Math.sign(i.w)), a0 = Math.atan2(-c0[1], -c0[0]) / DEG;
    return scene2([-7, -3.6, 7, 3.6], GRID,
      ...curl(c0, R, a0, a0 + Math.sign(i.w) * 100, 'fixed', undefined, 1.5).map((e) => ({ ...e, dash: true })),
      { k: 'body', pose: { t: i.h * DEG, x: 0, y: 0 }, shape: CAR, role: 'given' },
      { k: 'frame', pose: { t: i.h * DEG, x: 0, y: 0 }, len: 0.8, role: 'given' },
      arr(mulP(u(i.h), 1.1), mulP(u(i.h), 1.1 + i.v), 'accent', 'v', 3),
      txt([-5, 3.1], `m = ${i.m}, v = ${i.v}`, 'given', 17), txt([-5, 2.5], `ω = ${n(Math.abs(i.w))}`, 'accent', 17), txt([-5, 1.9], i.w > 0 ? 'turning left' : 'turning right', 'accent', 15));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, -0.5], snap: 0.1 }),
  truth: carT,
  tolerance: 0.3,
  reveal: (i) => {
    const c0 = mulP(perpP(u(i.h)), (i.v / Math.abs(i.w)) * Math.sign(i.w));
    return [truthArrow([0, 0], carT(i), 'ω × mv'), seg([0, 0], c0, 'truth', 1.2, { dash: true }), pt(c0, 'truth', 6),
      truthText(addP(c0, [0, c0[1] > 0 ? 0.45 : -0.45]), 'turn centre', 14), truthText([-5, 1.2], 'force to turn', 15)];
  },
  hints: (i) => {
    const R = i.v / Math.abs(i.w), c0 = mulP(perpP(u(i.h)), R * Math.sign(i.w));
    return [
      [ring(mulP(u(i.h), 1.1 + i.v), 0.4), ring(c0, 0.4)],
      [nudge(mulP(u(i.h), -0.9), addP(mulP(u(i.h), -0.9), mulP(unitP(c0), 1.2)), 'turn side')],
      [seg([0, 0], c0, 'hint', 1.5, { dash: true }), note([5, -2.4], '⟂ to v', 15)],
      [note([5, -3.0], `${i.m} · ${i.v} · ${n(Math.abs(i.w))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, mulP(carT(i), -1)) < 0.35, hint: () => [note([5, -1.8], 'ω × v points into turn', 14)] },
    { test: (p, i) => lenP(p) > 0.3 && Math.abs(p[0] * u(i.h)[1] - p[1] * u(i.h)[0]) < 0.3 * lenP(p), hint: () => [note([5, -1.8], 'speed is steady: ⟂ v', 14)] },
  ],
}));

// ═════════════ dynamics.newton-euler ═════════════
// A resting 2 × 2 block (m = 2, I = 4/3) gets a push; the marked corner's first acceleration is
// a = f/m + α × r — the whole body wrench sets the twist's rate at once.
interface PushI { app: V2; f: V2; Pc: V2 }
const PU_M = 2, PU_I = 4 / 3;
const puAlpha = ({ app, f }: PushI) => (app[0] * f[1] - app[1] * f[0]) / PU_I;
const puAc = ({ f }: PushI): V2 => mulP(f, 1 / PU_M);
const puAP = (i: PushI): V2 => clP(addP(puAc(i), mulP(perpP(i.Pc), puAlpha(i))));
const puTruth = (i: PushI): V2 => clP(addP(i.Pc, puAP(i)));
function pushArrow(app: V2, f: V2, role: Role = 'accent', label?: string): El2 {
  const push = app[0] * f[0] + app[1] * f[1] < -1e-9;
  return push ? arr(subP(app, f), app, role, label, 3.5) : arr(app, addP(app, f), role, label, 3.5);
}
P.push(defineProbe<PushI, V2>({
  id: 'dynamics.newton-euler/corner-acceleration', concept: 'dynamics.newton-euler', pattern: 'place-vector', prompt: 'Draw the marked corner’s first acceleration.', difficulty: 4,
  generate: (r) => {
    const apps: V2[] = [[1, 1], [1, -1], [-1, 1], [-1, -1], [1, 0], [-1, 0], [0, 1], [0, -1]];
    const corners: V2[] = [[1, 1], [1, -1], [-1, 1], [-1, -1]];
    for (;;) {
      const i: PushI = { app: r.pick(apps), f: mulP(u(r.int(0, 3) * 90), 2), Pc: r.pick(corners) };
      const t = puTruth(i);
      if (dst(i.app, i.Pc) < 0.1 || Math.abs(t[1]) > 3.2 || Math.abs(t[0]) > 6.5) continue;
      if (Math.abs(puAlpha(i)) < 1e-9 && r() < 0.7) continue;
      if (lenP(puAP(i)) < 0.5) continue;
      return i;
    }
  },
  scene: (i) => scene2([-7, -3.6, 7, 3.6], GRID,
    rect(-1, -1, 1, 1, 'given', true, 2), pt([0, 0], 'given', 4),
    pushArrow(i.app, i.f, 'accent', 'f'), pt(i.app, 'accent', 5),
    pt(i.Pc, 'given', 8, 'P'),
    txt([-5, 3.1], 'at rest', 'given', 16), txt([-5, 2.5], 'm = 2, I = 4/3', 'given', 15), txt([-5, 1.9], '|f| = 2', 'accent', 15),
    txt([5, 3.1], '1 grid = 1 m/s²', 'fixed', 12)),
  widget: (i) => ({ k: 'vector', from: i.Pc, start: addP(i.Pc, [0.4, 0.4]), snap: 0.1 }),
  truth: puTruth,
  tolerance: 0.3,
  reveal: (i) => {
    const a1 = addP(i.Pc, puAc(i));
    if (Math.abs(puAlpha(i)) < 1e-9) return [truthArrow(i.Pc, puTruth(i), 'a_P = f/m'), truthText([5, 1.0], 'τ = 0: no spin', 15)];
    return [arr(i.Pc, a1, 'truth', 'f/m', 1.5), arr(a1, puTruth(i), 'truth', 'α × r', 1.5), truthArrow(i.Pc, puTruth(i), 'a_P')];
  },
  hints: (i) => [
    [ring(i.app, 0.4), ring(i.Pc, 0.4)],
    // With no spin the f/m arrow IS the answer, so then hint 2 gives only its direction.
    Math.abs(puAlpha(i)) < 1e-9 ? [nudge(addP(i.Pc, [0, 0.5]), addP(addP(i.Pc, [0, 0.5]), mulP(unitP(i.f), 0.6)), 'along f')] : [arr(i.Pc, addP(i.Pc, puAc(i)), 'hint', 'f/m', 2)],
    [note([5, 2.3], `α = τ/I = ${n(puAlpha(i))}`, 15)],
    Math.abs(puAlpha(i)) < 1e-9 ? [note([5, 1.6], 'τ = 0: no spin term', 14), note([5, 1.0], '|f|/m = 2/2', 14)] : [seg([0, 0], i.Pc, 'hint', 1.5, { dash: true }), note([5, 1.6], 'spin adds α ⟂ r', 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(puAlpha(i)) > 1e-9 && dst(p, addP(i.Pc, puAc(i))) < 0.3, hint: () => [note([5, 0.9], 'the spin adds α × r', 14)] },
    { test: (p, i) => Math.abs(puAlpha(i)) > 1e-9 && dst(p, clP(addP(i.Pc, subP(puAc(i), mulP(perpP(i.Pc), puAlpha(i)))))) < 0.3, hint: () => [note([5, 0.9], 'check the sign of τ', 14)] },
  ],
}));

// A pure push: slide, spin, or both?
type Motion = 'slide' | 'spin' | 'slideCCW' | 'slideCW';
interface MoveI { dir: number; off: number; kinds: Motion[]; answer: number }
const moveTruth = ({ dir, off }: { dir: number; off: number }): Motion => {
  if (off === 0) return 'slide';
  const app = mulP(perpP(u(dir)), off), t = app[0] * u(dir)[1] - app[1] * u(dir)[0];
  return t > 0 ? 'slideCCW' : 'slideCW';
};
function moveCard(dir: number, kind: Motion): Scene2 {
  const sq: V2[] = [[-0.6, -0.6], [0.6, -0.6], [0.6, 0.6], [-0.6, 0.6]];
  const step = kind === 'spin' ? 0 : 1.9, turn = kind === 'slideCCW' || kind === 'spin' ? 35 : kind === 'slideCW' ? -35 : 0;
  const start = mulP(u(dir), -1.9);
  const els: El2[] = [0, 1, 2].map((k) => ({ k: 'body', pose: { t: turn * k * DEG, x: start[0] + u(dir)[0] * step * k, y: start[1] + u(dir)[1] * step * k }, shape: sq, role: k === 0 ? 'given' : 'fixed', opacity: k === 0 ? 1 : 0.6 - 0.15 * k } as El2));
  if (turn !== 0) els.push(...curl(addP(start, mulP(u(dir), step * 2)), 1.0, 60, 60 + Math.sign(turn) * 110, 'accent'));
  return scene2([-3.6, -2.6, 3.6, 2.6], ...els);
}
P.push(defineProbe<MoveI, number>({
  id: 'dynamics.newton-euler/push-motion', concept: 'dynamics.newton-euler', pattern: 'pick-picture', prompt: 'Which motion does this push start?', difficulty: 2,
  generate: (r) => {
    const dir = r.int(0, 3) * 90, off = r.pick([0, 0, 0.7, -0.7]), correct = moveTruth({ dir, off });
    const { options, answer } = shuffled(r, correct, (['slide', 'spin', 'slideCCW', 'slideCW'] as Motion[]).filter((k) => k !== correct));
    return { dir, off, kinds: options, answer };
  },
  scene: ({ dir, off }) => {
    const app = mulP(perpP(u(dir)), off), tail = subP(app, mulP(u(dir), 3.2));
    return scene2([-7, -3.6, 7, 3.6],
      rect(-1.2, -1.2, 1.2, 1.2, 'given', true, 2), pt([0, 0], 'given', 5, 'c'),
      seg(addP(app, mulP(u(dir), -6)), addP(app, mulP(u(dir), 6)), 'fixed', 1, { dash: true }),
      arr(tail, subP(app, mulP(u(dir), 1.25)), 'accent', 'f', 4),
      txt([-5.2, 3.1], 'at rest · no g', 'given', 14));
  },
  widget: ({ dir, kinds }) => ({ k: 'choice', options: kinds.map((k) => moveCard(dir, k)) }),
  truth: ({ answer }) => answer,
  reveal: ({ dir, off }) => [truthText([5, -3.0], off === 0 ? 'slides, no spin' : moveTruth({ dir, off }) === 'slideCCW' ? 'slides + spins ↺' : 'slides + spins ↻', 17)],
  hints: ({ dir, off }) => {
    const app = mulP(perpP(u(dir)), off);
    return [
      [ring([0, 0], 0.4), ring(subP(app, mulP(u(dir), 1.6)), 0.5)],
      [note([5, 3.1], 'a = f/m always', 15)],
      [off === 0 ? note([5, 2.4], 'line hits c', 15) : seg([0, 0], app, 'hint', 3), ...(off === 0 ? [] : [note([5, 2.4], 'lever arm ≠ 0', 15)])],
      [note([5, 1.7], off === 0 ? 'τ = 0' : `τ = r × f ${moveTruth({ dir, off }) === 'slideCCW' ? '↺' : '↻'}`, 15)],
    ];
  },
  misconceptions: optMis<MoveI>(4, (i, k) => {
    const kind = i.kinds[k]!, app = mulP(perpP(u(i.dir)), i.off), ccw = moveTruth(i) === 'slideCCW';
    if (kind === 'spin') return [note([5, 1.0], 'net force: centre must move', 14)];
    if (kind === 'slide') return [note([5, 1.0], 'line misses c: it spins', 14)];
    if (i.off === 0) return [note([5, 1.0], 'line through c: no spin', 14)];
    // Picked the opposite spin: show the lever arm and the true turning sense at c.
    return [seg([0, 0], app, 'hint', 3), ...curl([0, 0], 0.8, ccw ? 200 : 340, ccw ? 340 : 200, 'hint'), note([5, 1.0], 'τ = r × f: check sense', 14)];
  }),
}));

// ═════════════ dynamics.newton-euler-spatial ═════════════
// Which frames keep the inertia matrix constant? B always (it rides along). S only when the body
// looks the same after any turn it makes AND its centre stays put (else p or R changes M_s).
type KeepK = 'ballFixed' | 'plateFixed' | 'rodFixed' | 'blockDrift' | 'ballDrift' | 'blockSlide';
interface KeepI { kind: KeepK }
const KEEP_BOTH: KeepK[] = ['ballFixed', 'plateFixed'];
const keepBoth = (k: KeepK) => KEEP_BOTH.includes(k);
const KEEP_S: V2 = [-6.2, -3.0];
function keepCard(k: 'body' | 'space'): Scene2 {
  const els: El2[] = [];
  if (k === 'body') els.push({ k: 'body', pose: { t: 30 * DEG, x: 0.3, y: 0.1 }, shape: [[-0.9, -0.5], [0.9, -0.5], [0.9, 0.5], [-0.9, 0.5]], role: 'fixed' },
    { k: 'frame', pose: { t: 30 * DEG, x: 0.3, y: 0.1 }, len: 0.8, role: 'given', label: 'B' });
  else els.push({ k: 'frame', pose: { t: 0, x: -0.5, y: -0.6 }, len: 1.0, role: 'given', label: 'S' });
  els.push(txt([0, -1.9], k === 'body' ? 'body frame' : 'space frame', 'given', 15));
  return scene2([-2.6, -2.4, 2.6, 1.8], ...els);
}
/** Where the body is drawn: [centre, angle] for the ghost copies (k = 0, 1) and now (k = 2). */
const keepPose = (kind: KeepK, k: number): [V2, number] => {
  const drift = kind === 'blockDrift' || kind === 'ballDrift' || kind === 'blockSlide';
  const c: V2 = drift ? [-3.4 + 3.4 * k, -0.4 + 0.8 * k] : [0.6, 0.2];
  return [c, kind === 'blockSlide' ? 20 : 20 + 50 * k];
};
const keepShape = (kind: KeepK): V2[] => {
  if (kind === 'plateFixed') return [[-1.2, -1.2], [1.2, -1.2], [1.2, 1.2], [-1.2, 1.2]];
  if (kind === 'rodFixed') return [[-1.9, -0.22], [1.9, -0.22], [1.9, 0.22], [-1.9, 0.22]];
  return [[-1.1, -0.5], [1.1, -0.5], [1.1, 0.5], [-1.1, 0.5]];
};
const KEEP_CAP: Record<KeepK, string> = { ballFixed: 'ball, centre fixed', plateFixed: 'square, centre fixed', rodFixed: 'rod, centre fixed', blockDrift: 'drifts and spins', ballDrift: 'ball drifts, spins', blockSlide: 'slides, no spin' };
P.push(defineProbe<KeepI, number[]>({
  id: 'dynamics.newton-euler-spatial/constant-inertia', concept: 'dynamics.newton-euler-spatial', pattern: 'pick-picture', prompt: 'Pick every frame where inertia stays constant.', difficulty: 2,
  generate: (r) => ({ kind: r() < 0.4 ? r.pick(KEEP_BOTH) : r.pick<KeepK>(['rodFixed', 'blockDrift', 'ballDrift', 'blockSlide']) }),
  scene: ({ kind }) => {
    const els: El2[] = [{ k: 'frame', pose: { t: 0, x: KEEP_S[0], y: KEEP_S[1] }, len: 1, role: 'fixed', label: 'S' }];
    const ball = kind === 'ballFixed' || kind === 'ballDrift';
    [0, 1, 2].forEach((k) => {
      const [c, t] = keepPose(kind, k), now = k === 2, op = now ? 1 : 0.45;
      if (ball) els.push(circ(c, 1.1, now ? 'given' : 'fixed', { fill: true, opacity: op }), seg(c, addP(c, mulP(u(t), 1.1)), now ? 'given' : 'fixed', 2.5, { opacity: op }));
      else els.push({ k: 'body', pose: { t: t * DEG, x: c[0], y: c[1] }, shape: keepShape(kind), role: now ? 'given' : 'fixed', opacity: op } as El2);
      if (now) els.push({ k: 'frame', pose: { t: t * DEG, x: c[0], y: c[1] }, len: 0.7, role: 'given', label: 'B' } as El2);
    });
    if (kind !== 'blockSlide') els.push(...curl(keepPose(kind, 2)[0], kind === 'rodFixed' ? 2.3 : 1.7, 30, 120, 'accent', 'spins'));
    els.push(txt([0.4, -3.0], KEEP_CAP[kind], 'given', 15));
    return scene2([-7.4, -3.6, 7.4, 3.6], ...els);
  },
  widget: () => ({ k: 'pick', options: (['body', 'space'] as const).map(keepCard) }),
  truth: ({ kind }) => (keepBoth(kind) ? [0, 1] : [0]),
  reveal: ({ kind }) => [truthText([4.8, -2.3], keepBoth(kind) ? 'both constant' : 'only body frame', 17),
    truthText([4.8, -2.9], keepBoth(kind) ? 'S sees no change' : kind === 'rodFixed' ? 'S sees it turn' : 'S sees p change', 14)],
  hints: ({ kind }) => {
    const [c] = keepPose(kind, 2), drift = kind === 'blockDrift' || kind === 'ballDrift' || kind === 'blockSlide';
    return [
      [ring(c, kind === 'rodFixed' ? 2.1 : 1.5)],
      [note([-4.6, 3.1], 'B rides along', 15)],
      [note([-4.6, 2.5], drift ? 'centre moves in S' : kind === 'rodFixed' ? 'turned: looks different' : 'turned: looks same', 15)],
      [drift ? seg(KEEP_S, c, 'hint', 1.5, { dash: true }) : ring(c, 0.3), note([-4.6, 1.9], drift ? 'p from S changes' : kind === 'rodFixed' ? 'S sees new axes' : 'nothing S sees changes', 14)],
    ];
  },
  misconceptions: [
    { test: (p) => !p.includes(0), hint: () => [note([-4.6, 1.3], 'B rides with the body', 14)] },
    { test: (p, i) => keepBoth(i.kind) && !p.includes(1), hint: () => [note([-4.6, 1.3], 'symmetric, centre fixed: S too', 14)] },
    { test: (p, i) => !keepBoth(i.kind) && p.includes(1), hint: (i) => [note([-4.6, 1.3], i.kind === 'rodFixed' ? 'S sees the rod turn' : 'S sees the centre move', 14)] },
  ],
}));

// Spatial Iₓₓ of a turning plate: Ia cos²θ + Ib sin²θ — two bumps per turn.
interface SpI { Ia: number; Ib: number; th0: number; s: number }
const SP_X0 = -1.5, SP_X1 = 6.5, SP_B = -3, SP_K = 1.6, SP_T = 4;
const spXs = xsOf(SP_X0, SP_X1, 25);
const spAng = (i: SpI, x: number) => i.th0 + (i.s * 360 * (x - SP_X0)) / (SP_X1 - SP_X0);
const spI = (i: SpI, x: number) => { const t = spAng(i, x) * DEG; return i.Ia * Math.cos(t) ** 2 + i.Ib * Math.sin(t) ** 2; };
const spTruth = (i: SpI) => spXs.map((x) => cl(SP_B + SP_K * spI(i, x)));
P.push(defineProbe<SpI, number[]>({
  id: 'dynamics.newton-euler-spatial/turning-inertia', concept: 'dynamics.newton-euler-spatial', pattern: 'sketch-curve', prompt: 'Sketch the space-frame Iₓₓ over one turn.', difficulty: 3,
  generate: (r) => { const [Ia, Ib] = distinctPair(r); return { Ia: Ia!, Ib: Ib!, th0: r.pick([0, 45, 90]), s: r.sign() }; },
  scene: (i) => {
    const c: V2 = [-4.8, -0.4], hx = 0.45 + 0.35 * i.Ib, hy = 0.45 + 0.35 * i.Ia;
    return scene2([-7.2, -3.7, 7.4, 3.3],
      arr([c[0] - 2, c[1]], [c[0] + 2.1, c[1]], 'fixed', 'x', 1.5),
      { k: 'body', pose: { t: i.th0 * DEG, x: c[0], y: c[1] }, shape: [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], role: 'given' },
      arr(c, addP(c, mulP(u(i.th0), 1.5)), 'x', `I = ${i.Ia}`, 2.5), arr(c, addP(c, mulP(u(i.th0 + 90), 1.5)), 'y', `I = ${i.Ib}`, 2.5),
      ...curl(c, 2.1, 100, 100 + i.s * 70, 'accent'), txt([c[0], 2.8], `1 turn in ${SP_T} s`, 'accent', 14),
      ...axes(SP_X0, SP_X1, SP_B, SP_B, 2.4, 't', 'Iₓₓ'),
      ...[1, 2, 3, 4].flatMap((t) => xTick(SP_X0 + 2 * t, SP_B, `${t}`)),
      ...[1, 2, 3].flatMap((v) => yTick(SP_X0, SP_B + SP_K * v, `${v}`)));
  },
  widget: () => ({ k: 'sketch', from: SP_X0, to: SP_X1, samples: 25, yMin: -3.2, yMax: 2.2 }),
  truth: spTruth,
  // The default 12%-of-span tolerance would pass a flat line when |Ia − Ib| = 1: scale it to the swing
  // and require the sketch to swing at least 60% as far as the truth.
  judge: (p, i) => {
    const t = spTruth(i), e = rms(p, t), amp = Math.max(...t) - Math.min(...t);
    return { ok: e <= Math.min(0.35, 0.22 * amp) && Math.max(...p) - Math.min(...p) >= 0.6 * amp, err: e };
  },
  reveal: (i) => [plot((x) => SP_B + SP_K * spI(i, x), SP_X0, SP_X1, 'truth', 3), truthText([2.5, 2.9], 'Ia cos²θ + Ib sin²θ', 15)],
  hints: (i) => [
    [ring([-4.8, -0.4], 1.6)],
    [note([2.5, 2.9], '2 bumps per turn', 15),
      ...[1, 2].map((k): El2 => { const hx = 0.45 + 0.35 * i.Ib, hy = 0.45 + 0.35 * i.Ia;
        return { k: 'body', pose: { t: (i.th0 + i.s * 45 * k) * DEG, x: -4.8, y: -0.4 }, shape: [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], role: 'hint', opacity: 0.35 } as El2; })],
    [seg([SP_X0, SP_B + SP_K * i.Ia], [SP_X1, SP_B + SP_K * i.Ia], 'hint', 1.5, { dash: true }), seg([SP_X0, SP_B + SP_K * i.Ib], [SP_X1, SP_B + SP_K * i.Ib], 'hint', 1.5, { dash: true })],
    [mark([SP_X0, cl(SP_B + SP_K * spI(i, SP_X0))]), mark([SP_X0 + 1, cl(SP_B + SP_K * spI(i, SP_X0 + 1))])],
  ],
  misconceptions: [
    { test: (p, i) => Math.max(...p) - Math.min(...p) < 0.4 * SP_K * Math.abs(i.Ia - i.Ib), hint: () => [note([2.5, 2.3], 'in space the plate turns', 14)] },
  ],
}));
function distinctPair(r: Rng): number[] { const a = r.shuffle([1, 2, 3]); return [a[0]!, a[1]!]; }

// A push through the centre starts no spin, yet about the fixed origin S it carries a moment p × f:
// the spatial wrench mixes force into torque.
interface SmoI { p: V2; f: V2 }
const crs = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const smoT = ({ p, f }: SmoI) => crs(p, f);
P.push(defineProbe<SmoI, number>({
  id: 'dynamics.newton-euler-spatial/spatial-moment', concept: 'dynamics.newton-euler-spatial', pattern: 'set-value', prompt: 'Push through the centre. Moment about S?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: SmoI = { p: [r.int(-4, 4), r.int(-2, 2)], f: [r.int(-3, 3), r.int(-2, 2)] };
      const e = addP(i.p, i.f);
      if (lenP(i.p) < 1.5 || lenP(i.f) < 1.5 || smoT(i) === 0 || Math.abs(smoT(i)) > 12) continue;
      const clear = (q: V2) => !(q[0] < -2.5 && q[1] > 1.6) && !(q[0] > 2.8 && q[1] > 0.6);
      if (Math.abs(e[0]) > 5.5 || Math.abs(e[1]) > 2.8 || !clear(i.p) || !clear(e)) continue;
      return i;
    }
  },
  scene: (i) => scene2([-7, -3.6, 7, 3.6], gridL(1),
    { k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 0.9, role: 'fixed', label: 'S' },
    circ(i.p, 0.45, 'given', { fill: true }), pt(i.p, 'given', 4), arr(i.p, addP(i.p, i.f), 'accent', 'f', 3.5),
    txt([-5.2, 3.1], 'through the centre', 'given', 14), txt([-5.2, 2.5], 'no spin starts', 'fixed', 13), txt([5.0, 3.1], '↺ counts +', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: smoT,
  reveal: (i) => [poly([[0, 0], i.p, addP(i.p, i.f), i.f], 'truth', 2, { closed: true, fill: true, opacity: 0.25 }), seg([0, 0], i.p, 'truth', 2.5),
    truthText([5.0, -2.4], `τˢ = p × f = ${n(smoT(i))}`, 16)],
  hints: (i) => {
    const d = unitP(i.f), foot = subP(i.p, mulP(d, i.p[0] * d[0] + i.p[1] * d[1])), pn = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
    return [
      [ring([0, 0], 0.5), ring(i.p, 0.6)],
      [seg(addP(i.p, mulP(i.f, -3)), addP(i.p, mulP(i.f, 3)), 'hint', 1.2, { dash: true }), ...curl([0, 0], 1.1, smoT(i) > 0 ? 200 : 340, smoT(i) > 0 ? 340 : 200, 'hint')],
      [seg([0, 0], foot, 'hint', 2.5), note([5.0, 2.4], 'lever arm × |f|', 14)],
      [note([5.0, 1.8], `${pn(i.p[0])}·${pn(i.f[1])} − ${pn(i.p[1])}·${pn(i.f[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([5.0, 1.2], 'no spin, but S is elsewhere', 14)] },
    { test: (p, i) => p === -smoT(i), hint: () => [note([5.0, 1.2], 'which way about S?', 14)] },
  ],
}));

// A free body (no wrench): its spatial angular momentum about S, Iω + p × m v, never changes,
// though the body moves and p turns.
interface SmmI { m: number; I: number; w: number; p: V2; v: V2 }
const smmL = ({ m, I, w, p, v }: SmmI) => I * w + m * crs(p, v);
P.push(defineProbe<SmmI, number>({
  id: 'dynamics.newton-euler-spatial/spatial-momentum', concept: 'dynamics.newton-euler-spatial', pattern: 'set-value', prompt: 'No push. Angular momentum about S at 2 s?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: SmmI = { m: r.pick([1, 2]), I: r.pick([1, 2]), w: r.pick([-2, -1, 1, 2]), p: [r.int(-5, 1), r.int(-2, 2)], v: [r.int(-1, 2), r.int(-1, 1)] };
      const e = addP(i.p, mulP(i.v, 2)), L = smmL(i);
      if (crs(i.p, i.v) === 0 || L === 0 || Math.abs(L) > 12 || lenP(i.p) < 1.5 || e[0] > 2.4 || e[0] < -5.5 || Math.abs(e[1]) > 2.6 || dst(e, i.p) < 2) continue;
      if (L === i.m * crs(i.p, i.v) - i.I * i.w) continue;
      return i;
    }
  },
  scene: (i) => {
    const e = addP(i.p, mulP(i.v, 2));
    return scene2([-7, -3.6, 7, 3.6], gridL(1),
      { k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 0.9, role: 'fixed', label: 'S' },
      circ(e, 0.5, 'fixed', { dash: true }), txt(addP(e, [0, -0.85]), 't = 2 s', 'fixed', 13),
      circ(i.p, 0.5, 'given', { fill: true }), arr(i.p, addP(i.p, i.v), 'accent', 'v', 3), ...rateCurl(i.p, i.w, 'accent', undefined, 0.75),
      txt([4.6, 3.1], `m = ${i.m}, I = ${i.I}`, 'given', 15), txt([4.6, 2.5], `ω = ${n(i.w)}`, 'accent', 15), txt([4.6, 1.9], 'now: t = 0', 'given', 13), txt([4.6, 1.4], '↺ counts +', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: smmL,
  reveal: (i) => {
    const e = addP(i.p, mulP(i.v, 2));
    return [seg([0, 0], i.p, 'truth', 2), seg([0, 0], e, 'truth', 2, { dash: true }), truthText([4.6, -1.8], `${n(i.I * i.w)} + ${n(i.m * crs(i.p, i.v))} = ${n(smmL(i))}`, 17), truthText([4.6, -2.5], 'same at any t', 14)];
  },
  hints: (i) => [
    [ring([0, 0], 0.5), ring(i.p, 0.8)],
    [note([4.6, 0.7], 'no wrench: conserved', 14)],
    [note([4.6, 0.1], 'Iω + p × m v', 15), seg([0, 0], i.p, 'hint', 1.5, { dash: true })],
    [note([4.6, -0.5], `Iω = ${n(i.I * i.w)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.I * i.w, hint: () => [note([4.6, -3.2], 'add p × m v too', 14)] },
    { test: (p, i) => p === i.m * crs(i.p, i.v), hint: () => [note([4.6, -3.2], 'the spin Iω counts too', 14)] },
    { test: (p, i) => p === i.I * i.w - i.m * crs(i.p, i.v), hint: () => [note([4.6, -3.2], 'check the sign of p × v', 14)] },
  ],
}));

// ═════════════ dynamics.newton-euler-mc ═════════════
// Spin part of the rigid body in M, C form: M = I constant, so Ṁ − 2C skew means C itself is skew.
interface McI { I: number[]; w: number[]; mats: number[][][]; answer: number }
const isSkew = (C: readonly (readonly number[])[]) => C.every((r, a) => r.every((x, b) => Math.abs(x + C[b]![a]!) < 1e-9));
P.push(defineProbe<McI, number>({
  id: 'dynamics.newton-euler-mc/skew-c', concept: 'dynamics.newton-euler-mc', pattern: 'pick-picture', prompt: 'Which C makes Ṁ − 2C skew?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const I = r.shuffle([1, 2, 3]), w = [r.pick([-1, 1, 2]), r.pick([-1, 0, 1, 2]), r.pick([-1, 0, 1])];
      const Iw = w.map((x, k) => x * I[k]!), W = hat(w), Ii = [[I[0]!, 0, 0], [0, I[1]!, 0], [0, 0, I[2]!]];
      const C1 = mul(W, Ii), C2 = hat(Iw).map((row) => row.map((x) => -x)), C3 = C1.map((row, a) => row.map((x, b) => (x + C2[a]![b]!) / 2));
      if (isSkew(C1) || isSkew(C3) || w.filter((x) => x !== 0).length < 2) continue;
      const cl3m = (M: number[][]) => M.map((row) => row.map((x) => cl(x)));
      const { options, answer } = shuffled(r, cl3m(C2), [cl3m(C1), cl3m(C3)]);
      return { I, w, mats: options, answer };
    }
  },
  scene: ({ I, w }) => scene2([-7, -3.6, 7, 3.6],
    txt([-5.2, 2.4], 'Ṁ = 0', 'given', 26),
    txt([-1.9, 2.4], 'I =', 'given', 20), mat([-1.4, 3.3], [[I[0]!, 0, 0], [0, I[1]!, 0], [0, 0, I[2]!]], 'given', 26),
    txt([3.4, 2.4], 'ω =', 'accent', 20), mat([3.9, 3.3], w.map((x) => [x]), 'accent', 26),
    txt([0, -0.9], 'all: Cω = ω × Iω', 'given', 16),
    txt([0, -1.8], 'I ω̇ + C ω = τ', 'given', 22)),
  widget: ({ mats }) => ({ k: 'choice', options: mats.map((M) => scene2([-2.4, -1.9, 2.4, 1.9], mat([-1.9, 1.3], M, 'given', 28))) }),
  truth: ({ answer }) => answer,
  reveal: ({ mats, answer }) => [truthText([0, -3.0], `${LET[answer]}: Cᵀ = −C`, 20)],
  hints: () => [
    [box([-5.2, 2.4], 2.4, 1)],
    [note([-5.2, 1.3], 'so: C skew', 15)],
    [note([0, -3.0], 'skew: Cᵀ = −C', 16)],
    [note([4.8, -3.0], 'compare C₁₂ with C₂₁', 14)],
  ],
  misconceptions: [{ test: (p, i) => p !== i.answer, hint: () => [note([0, -2.5], 'mirror cells must be opposite', 14)] }],
}));

// The power the wrench delivers: Vᵀ(M V̇ + C V). The C part never works (C is skew, Vᵀ C V = 0),
// so only Vᵀ M V̇ is left: the learner must see which term drops before adding up.
interface PowI { m: number; I: number[]; v: number[]; w: number[]; vd: number[]; wd: number[] }
const powC = ({ m, I, w }: PowI): number[][] => {
  const W = hat(w), Iw = w.map((x, k) => x * I[k]!), H = hat(Iw), C = Array.from({ length: 6 }, () => new Array(6).fill(0) as number[]);
  for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) { C[a]![b] = cl(m * W[a]![b]!); C[a + 3]![b + 3] = cl(-H[a]![b]!); }
  return C;
};
const powV = (i: PowI) => [...i.v, ...i.w];
const powVd = (i: PowI) => [...i.vd, ...i.wd];
const powMd = (i: PowI) => [i.m, i.m, i.m, ...i.I];
const dot6 = (a: readonly number[], b: readonly number[]) => a.reduce((s, x, k) => s + x * b[k]!, 0);
const powCV = (i: PowI) => { const C = powC(i), V = powV(i); return C.map((row) => cl(dot6(row, V))); };
const powMVd = (i: PowI) => powVd(i).map((x, k) => x * powMd(i)[k]!);
const powTruth = (i: PowI) => cl(dot6(powV(i), powMVd(i).map((x, k) => x + powCV(i)[k]!)));
const powMterm = (i: PowI) => cl(dot6(powV(i), powMVd(i)));
P.push(defineProbe<PowI, number>({
  id: 'dynamics.newton-euler-mc/c-power', concept: 'dynamics.newton-euler-mc', pattern: 'set-value', prompt: 'Power going in: Vᵀ(M V̇ + C V)?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: PowI = { m: r.pick([1, 2]), I: r.shuffle([1, 2, 3]), v: [r.int(-1, 2), r.int(-1, 2), r.int(0, 1)], w: [r.pick([1, -1]), r.int(-1, 1), r.pick([1, 2])],
        vd: [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)], wd: [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)] };
      const t = powTruth(i), VMV = dot6(powV(i), powV(i).map((x, k) => x * powMd(i)[k]!));
      if (t !== 0 && Math.abs(t) <= 10 && t !== VMV && powCV(i).some((x) => x !== 0)) return i;
    }
  },
  scene: (i) => scene2([-7.5, -3.8, 7.5, 3.8],
    txt([-4.6, 3.35], 'C (6 × 6)', 'given', 18), mat([-6.3, 2.85], powC(i), 'given', 28),
    txt([1.3, 3.35], 'V', 'accent', 18), mat([1.0, 2.85], powV(i).map((x) => [x]), 'accent', 28),
    txt([3.0, 3.35], 'V̇', 'accent', 18), mat([2.7, 2.85], powVd(i).map((x) => [x]), 'accent', 28),
    txt([5.6, 2.4], `m = ${i.m}`, 'given', 16), txt([5.6, 1.7], `I = diag(${i.I.join(', ')})`, 'given', 14),
    txt([5.6, 1.0], 'M = diag(m, m, m, I)', 'fixed', 12),
    txt([-2.0, -3.3], 'power = Vᵀ(M V̇ + C V)', 'given', 16)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: powTruth,
  reveal: (i) => [truthText([4.8, -1.4], 'Vᵀ C V = 0', 18), truthText([4.8, -2.2], `Vᵀ M V̇ = ${n(powMterm(i))}`, 18)],
  hints: (i) => {
    const V = powV(i), Vd = powVd(i), Md = powMd(i);
    const lin = cl(V.slice(0, 3).reduce((s, x, k) => s + Md[k]! * x * Vd[k]!, 0));
    return [
      [box([-4.35, 1.95], 3.2, 2.2)],
      [note([4.8, 0.3], 'C skew: no work', 15)],
      [note([4.8, -0.4], 'only Vᵀ M V̇', 15)],
      [note([-2.0, -2.6], `linear part: ${n(lin)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([4.8, -3.1], 'M V̇ still does work', 14)] },
    { test: (p, i) => p === dot6(powV(i), powV(i).map((x, k) => x * powMd(i)[k]!)), hint: () => [note([4.8, -3.1], 'use V̇ in the M term', 14)] },
  ],
}));

// ═════════════ dynamics.link-jacobian ═════════════
// Joint j moves only the links beyond it: link i's Jacobian has zero columns after column i.
const L3 = [2.2, 1.8, 1.4];
interface LinkI { q: number[]; j: number }
function linkCard(q: readonly number[], k: number): Scene2 {
  const { pts } = fk(L3, q);
  return scene2([-1.2, -1.8, 5.4, 4.2], armE(pts, 'fixed', { opacity: 0.6, width: 10 }), seg(pts[k]!, pts[k + 1]!, 'accent', 9), txt(addP(mulP(addP(pts[k]!, pts[k + 1]!), 0.5), [0.25, 0.45]), `link ${k + 1}`, 'accent', 16));
}
P.push(defineProbe<LinkI, number[]>({
  id: 'dynamics.link-jacobian/moved-links', concept: 'dynamics.link-jacobian', pattern: 'pick-picture', prompt: 'Pick every link this joint moves.', difficulty: 1,
  generate: (r) => ({ q: [r.pick([10, 20, 30]), r.pick([30, 45, -30]), r.pick([40, -40, 60])], j: r.int(1, 3) }),
  scene: ({ q, j }) => {
    const { pts } = fk(L3, q);
    return scene2([-3.5, -1.6, 8.5, 4.6], armE(pts), ...rateCurl(pts[j - 1]!, 1.5, 'accent'),
      ...[0, 1, 2].map((k) => txt(addP(mulP(addP(pts[k]!, pts[k + 1]!), 0.5), [0.2, -0.45]), `${k + 1}`, 'fixed', 15)),
      txt([-1.8, 4.0], `only joint ${j} turns`, 'accent', 16));
  },
  widget: ({ q }) => ({ k: 'pick', options: [0, 1, 2].map((k) => linkCard(q, k)) }),
  truth: ({ j }) => [0, 1, 2].filter((k) => k >= j - 1),
  reveal: ({ q, j }) => {
    const { pts } = fk(L3, q), moved = fk(L3, q.map((x, k) => (k === j - 1 ? x + 25 : x))).pts;
    return [armE(moved, 'truth', { dash: true, opacity: 0.55 }), ...[0, 1, 2].filter((k) => k >= j - 1).map((k) => seg(pts[k]!, pts[k + 1]!, 'truth', 6)), truthText([5.5, 4.0], 'joint turned 25°', 14)];
  },
  hints: ({ q, j }) => {
    const { pts } = fk(L3, q);
    return [
      [ring(pts[j - 1]!, 0.5)],
      [nudge(pts[j - 1]!, addP(pts[j - 1]!, mulP(subP(pts[3]!, pts[j - 1]!), 0.45)), 'outward')],
      [note([-1.8, 3.3], 'base side stays', 15)],
      [...(j > 1 ? [seg(pts[0]!, pts[j - 1]!, 'hint', 4)] : []), note([-1.8, 2.7], j > 1 ? 'these stay still' : 'all ride along', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { j }) => p.length === 1 && p[0] === j - 1 && j < 3, hint: () => [note([-1.8, 2.1], 'links beyond ride along', 14)] },
    { test: (p, { j }) => p.some((k) => k < j - 1), hint: () => [note([-1.8, 2.1], 'earlier links cannot move', 14)] },
  ],
}));

// Spin joint 1 only: link 2's mass centre moves ⟂ to the line from the base.
interface C2I { q: number[]; w: number }
const C2L = [2.4, 2];
const c2Of = ({ q }: C2I): V2 => { const { pts } = fk(C2L, q); return clP(mulP(addP(pts[1]!, pts[2]!), 0.5)); };
const c2Truth = (i: C2I): V2 => clP(addP(c2Of(i), mulP(perpP(c2Of(i)), 0.5 * i.w)));
P.push(defineProbe<C2I, V2>({
  id: 'dynamics.link-jacobian/joint1-velocity', concept: 'dynamics.link-jacobian', pattern: 'place-vector', prompt: 'Draw the velocity of link 2’s centre.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { q: [r.pick([-20, 0, 15, 30]), r.pick([60, 90, -60, -90, 120])], w: r.pick([1, -1, 1.5, -1.5]) };
      const { pts } = fk(C2L, i.q), t = c2Truth(i);
      if ([...pts, t].every((p) => Math.abs(p[1]) < 3.2 && p[0] > -6.5 && p[0] < 6.5)) return i;
    }
  },
  scene: (i) => {
    const { pts } = fk(C2L, i.q), c = c2Of(i);
    return scene2([-7, -3.6, 7, 3.6], GRID, armE(pts), pt(c, 'accent', 7, 'c₂'),
      ...rateCurl(pts[0]!, i.w, 'accent', `θ̇₁ = ${n(i.w)}`), txt(addP(pts[1]!, [0.1, -0.7]), 'θ̇₂ = 0', 'given', 14),
      txt([-5.2, 3.1], 'arrow = ½ × speed', 'fixed', 13));
  },
  widget: (i) => ({ k: 'vector', from: c2Of(i), start: addP(c2Of(i), [0.4, 0.4]), snap: 0.1 }),
  truth: c2Truth,
  tolerance: 0.3,
  reveal: (i) => [truthArrow(c2Of(i), c2Truth(i), 'v'), seg([0, 0], c2Of(i), 'truth', 1.2, { dash: true })],
  hints: (i) => {
    const c = c2Of(i);
    return [
      [ring([0, 0], 0.45), ring(c, 0.35)],
      [seg([0, 0], c, 'hint', 1.5, { dash: true }), note([5.2, 3.1], 'circle about base', 14)],
      [nudge(c, addP(c, mulP(unitP(perpP(c)), Math.sign(i.w) * 0.8)), i.w > 0 ? '↺' : '↻')],
      [note([5.2, 2.5], `|v| = ${n(Math.abs(i.w))} × ${n(lenP(c))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, clP(addP(c2Of(i), mulP(perpP(c2Of(i)), -0.5 * i.w)))) < 0.3, hint: () => [note([5.2, 1.9], 'check the spin sense', 14)] },
    { test: (p, i) => { const { pts } = fk(C2L, i.q), r2 = subP(c2Of(i), pts[1]!); return dst(p, clP(addP(c2Of(i), mulP(perpP(r2), 0.5 * i.w)))) < 0.3; }, hint: () => [note([5.2, 1.9], 'joint 1 swings it about base', 14)] },
  ],
}));

// Which columns of Jᵢ are zero for a four-joint arm?
interface ColI { i: number; q: number[]; pats: number[][]; answer: number }
function colCard(pat: readonly number[]): Scene2 {
  return scene2([-0.6, -1.6, 4.6, 2.0], ...pat.flatMap((on, k): El2[] => [
    rect(k + 0.1, -0.6, k + 0.9, 1.6, on ? 'accent' : 'fixed', !!on, on ? 2.5 : 1.2, on ? {} : { dash: true }),
    txt([k + 0.5, on ? 0.5 : 0.5], on ? '' : '0', 'fixed', 18), txt([k + 0.5, -1.1], `${k + 1}`, 'fixed', 13)]).filter((e) => !(e.k === 'text' && e.text === '')));
}
P.push(defineProbe<ColI, number>({
  id: 'dynamics.link-jacobian/zero-columns', concept: 'dynamics.link-jacobian', pattern: 'pick-picture', prompt: 'Which columns of this link’s Jacobian are nonzero?', difficulty: 2,
  generate: (r) => {
    const i = r.int(1, 3), q = [r.pick([10, 20]), r.pick([30, -30, 45]), r.pick([-40, 40]), r.pick([30, -30])];
    const pat = (f: (k: number) => boolean) => [0, 1, 2, 3].map((k) => (f(k) ? 1 : 0));
    const correct = pat((k) => k < i), pool = [pat((k) => k >= i - 1), pat((k) => k === i - 1), pat(() => true), pat((k) => k < i - 1 || k === i), pat((k) => k <= i)];
    const key = (x: number[]) => x.join('');
    const wrong: number[][] = [];
    for (const c of r.shuffle(pool)) if (key(c) !== key(correct) && c.some((x) => x) && !wrong.some((w) => key(w) === key(c))) wrong.push(c);
    const { options, answer } = shuffled(r, correct, wrong.slice(0, 3));
    return { i, q, pats: options, answer };
  },
  scene: ({ i, q }) => {
    const { pts } = fk([1.9, 1.6, 1.4, 1.1], q);
    return scene2([-3.5, -1.6, 9, 4.6], armE(pts, 'given', { opacity: 0.5 }), seg(pts[i - 1]!, pts[i]!, 'accent', 10),
      ...[0, 1, 2, 3].map((k) => txt(addP(pts[k]!, [0, -0.6]), `${k + 1}`, 'fixed', 14)),
      txt(addP(mulP(addP(pts[i - 1]!, pts[i]!), 0.5), [0, 0.7]), `link ${i}`, 'accent', 16),
      txt([-1.8, 4.0], `J${sub(i)}: column per joint`, 'given', 15));
  },
  widget: ({ pats }) => ({ k: 'choice', options: pats.map(colCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ i }) => [truthText([6.5, 3.6], `columns 1–${i}`, 18)],
  hints: ({ i, q }) => {
    const { pts } = fk([1.9, 1.6, 1.4, 1.1], q);
    return [
      [ring(pts[i]!, 0.45)],
      [note([6.5, 3.6], 'earlier joints count', 14)],
      [note([6.5, 3.0], 'later joints: zero', 14)],
      [...pts.slice(i, 4).map((p) => mark(p)), note([6.5, 2.4], `joint ${i + 1}: no effect`, 13)],
    ];
  },
  misconceptions: optMis<ColI>(4, (i, k) => [note([6.5, 1.8], i.pats[k]![0] ? 'later joints can’t move it' : 'joint 1 moves every link', 13)]),
}));

// ═════════════ dynamics.manipulator-inertia ═════════════
// M₁₁ (the inertia the shoulder feels) against elbow angle: largest straight, least folded.
// Small arms above the plot show the forearm's centre drawing nearer the shoulder as the elbow folds.
interface M11I { m2: number }
const M11X = (deg: number) => deg / 30, M11B = -3.2, M11K = 0.8;
/** Link 2 is a uniform 1 m bar: its own inertia scales with its mass. */
const m11p = (m2: number): TwoLink => ({ ...TL, m2, I2: m2 / 12 });
const m11At = (m2: number, deg: number) => twoLinkM(m11p(m2), [0, deg * DEG])[0]![0]!;
const m11Xs = xsOf(-6, 6, 31);
const m11Truth = ({ m2 }: M11I) => m11Xs.map((x) => cl(M11B + M11K * m11At(m2, x * 30)));
const M11_INS = [0, 90, 180], M11_S = 0.9;
/** Inset arm for elbow angle d: base, elbow, tip and the forearm centre. */
const m11Inset = (d: number) => { const base: V2 = [M11X(d) - 0.9, 2.0], pts = arm2(0, d, base, M11_S); return { base, pts, c: mulP(addP(pts[1]!, pts[2]!), 0.5) }; };
P.push(defineProbe<M11I, number[]>({
  id: 'dynamics.manipulator-inertia/m11-vs-elbow', concept: 'dynamics.manipulator-inertia', pattern: 'sketch-curve', prompt: 'Sketch M₁₁ as the elbow folds.', difficulty: 3,
  generate: (r) => ({ m2: r.pick([1, 1.5, 2]) }),
  scene: ({ m2 }) => {
    const top = Math.ceil(m11At(m2, 0));
    return scene2([-7.6, -3.8, 7.6, 3.7],
      ...axes(-6, 6, M11B, M11B, 1.2, 'θ₂', 'M₁₁'), seg([0, M11B], [0, 1.0], 'fixed', 0.8, { dash: true, opacity: 0.6 }),
      ...[-180, -90, 90, 180].flatMap((d) => xTick(M11X(d), M11B, `${d}°`)), ...xTick(0, M11B, '0°'),
      ...Array.from({ length: top }, (_, k) => k + 1).flatMap((v) => yTick(-6, M11B + M11K * v, `${v}`)),
      ...M11_INS.flatMap((d) => { const { pts, c } = m11Inset(d); return [armE(pts, 'given', { width: 4 }), pt(c, 'accent', 6), txt(addP(pts[0]!, [0.9, -0.75]), `${d}°`, 'fixed', 12)]; }),
      ...rateCurl(m11Inset(0).base, 1, 'accent', undefined, 0.45),
      pt([0, cl(M11B + M11K * m11At(m2, 0))], 'accent', 7, 'straight'),
      txt([-4.2, 3.2], `m₂ = ${n(m2)} kg`, 'given', 15), txt([-4.2, 2.6], 'forearm centre ●', 'accent', 12));
  },
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 31, yMin: -3.2, yMax: 1.2 }),
  truth: m11Truth,
  reveal: ({ m2 }) => [plot((x) => M11B + M11K * m11At(m2, x * 30), -6, 6, 'truth', 3), truthText([-4.2, 0.7], 'a + 2b cos θ₂', 16)],
  hints: ({ m2 }) => [
    [ring([0, cl(M11B + M11K * m11At(m2, 0))], 0.45)],
    [...M11_INS.flatMap((d) => { const { base, c } = m11Inset(d); return [seg(base, c, 'hint', 2), { k: 'circle', c: base, r: dst(base, c), role: 'hint', dash: true } as El2]; }),
      note([-4.2, 2.0], 'folded: mass nearer', 14)],
    [mark([6, cl(M11B + M11K * m11At(m2, 180))], 'folded'), mark([-6, cl(M11B + M11K * m11At(m2, 180))])],
    [mark([M11X(-90), cl(M11B + M11K * m11At(m2, -90))]), mark([M11X(90), cl(M11B + M11K * m11At(m2, 90))]), note([-4.2, 1.4], 'symmetric in θ₂', 14)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, m11Xs.map(() => m11Truth(i)[15]!)) < 0.6, hint: () => [note([3.5, 1.0], 'posture changes inertia', 14)] },
  ],
}));

// Pick the posture where the shoulder feels the least inertia (most folded elbow).
interface LeastI { q: number[][]; answer: number }
function armCard(q1: number, q2: number, extra: El2[] = [], s = 1.25): Scene2 {
  const pts = arm2(q1, q2, [0, 0], s);
  return scene2([-2.9, -2.7, 2.9, 2.7], { k: 'circle', c: [0, 0], r: 2 * s, role: 'fixed', dash: true, opacity: 0.4 }, armE(pts, 'given', { width: 9 }), ...extra);
}
P.push(defineProbe<LeastI, number>({
  id: 'dynamics.manipulator-inertia/least-inertia', concept: 'dynamics.manipulator-inertia', pattern: 'pick-picture', prompt: 'Where does the shoulder feel least inertia?', difficulty: 2,
  generate: (r) => {
    const q2s = r.shuffle([0, 45, 90, 135, 160]).slice(0, 4).map((x) => x * r.sign());
    const q = q2s.map((q2) => [r.pick([-60, -30, 0, 30, 60, 90]), q2]);
    const M = q.map(([, q2]) => twoLinkM(TL, [0, q2! * DEG])[0]![0]!), best = M.indexOf(Math.min(...M));
    return { q, answer: best };
  },
  scene: () => scene2([-7, -3.6, 7, 3.6],
    armE(arm2(20, 0, [-4.5, -1], 1.6)), ...rateCurl([-4.5, -1], 1, 'accent', 'turn shoulder', 0.6),
    txt([2.5, 1.0], 'same links,', 'given', 18), txt([2.5, 0.2], 'four postures', 'given', 18)),
  widget: ({ q }) => ({ k: 'choice', options: q.map(([a, b]) => armCard(a!, b!)) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [truthText([2.5, -1.5], `${LET[answer]}: most folded`, 18)],
  hints: () => [
    [ring([-4.5, -1], 0.6)],
    [note([2.5, -0.8], 'M₁₁ = Σ m r²', 16)],
    [note([2.5, -1.5], 'mass near shoulder', 15)],
    [note([2.5, -2.2], 'θ₁: no effect', 14)],
  ],
  misconceptions: optMis<LeastI>(4, (i, k) => [note([2.5, -2.9], Math.abs(i.q[k]![1]!) < Math.abs(i.q[i.answer]![1]!) ? 'fold the elbow more' : 'only the elbow matters', 14)]),
}));

// M = Σ JᵢᵀMᵢJᵢ for point masses: mass l moving with joint rates gives Jacobian columns
// cₗⱼ = ẑ × (pₗ − qⱼ) (zero when joint j is past link l), and Mⱼₖ = Σ mₗ cₗⱼ · cₗₖ.
// Seeds ask M₁₁ (each mass adds m d²), M₂₂ (only mass 2, measured from the elbow) or M₁₂ (dot of two columns).
interface SlI { E: V2; T: V2; m1: number; m2: number; e: 0 | 1 | 2 }
const SL_NAME = ['M₁₁', 'M₁₂', 'M₂₂'];
const slD2 = (p: V2) => p[0] * p[0] + p[1] * p[1];
const slC1 = (i: SlI): V2 => mulP(i.E, 0.5);
const slTruth = (i: SlI) => {
  const c1 = slC1(i), d = subP(i.T, i.E);
  if (i.e === 0) return i.m1 * slD2(c1) + i.m2 * slD2(i.T);
  if (i.e === 1) return i.m2 * (i.T[0] * d[0] + i.T[1] * d[1]);
  return i.m2 * slD2(d);
};
/** Velocity of point p per unit rate of a joint at q (ẑ × (p − q)), drawn at half scale. */
const slCol = (p: V2, q: V2): V2 => mulP(perpP(subP(p, q)), 0.5);
P.push(defineProbe<SlI, number>({
  id: 'dynamics.manipulator-inertia/sum-links', concept: 'dynamics.manipulator-inertia', pattern: 'set-value', prompt: 'Inertia felt at joint 1 here?', difficulty: 2,
  promptFor: (i) => (i.e === 0 ? 'Inertia felt at joint 1 here?' : i.e === 2 ? 'Inertia felt at joint 2 here?' : 'Coupling between the two joints here?'),
  generate: (r) => {
    for (;;) {
      const E = r.pick<V2>([[2, 0], [0, 2], [2, 2], [-2, 2], [2, -2], [-2, 0]]), T: V2 = [E[0] + r.int(-3, 3), E[1] + r.int(-2, 2)];
      const i: SlI = { E, T, m1: r.pick([1, 2]), m2: r.pick([1, 2]), e: r.pick([0, 0, 1, 1, 2]) as 0 | 1 | 2 };
      const l2 = dst(E, T), t = slTruth(i);
      if (l2 >= 1.4 && l2 <= 3.2 && Math.abs(T[0]) <= 5 && Math.abs(T[1]) <= 3 && lenP(T) >= 1 && t !== 0 && Math.abs(t) <= 30) return i;
    }
  },
  scene: (i) => {
    const c1 = slC1(i);
    return scene2([-7, -3.6, 7, 3.6], gridL(1), armE([[0, 0], i.E, i.T], 'given', { width: 3 }),
      circ(c1, 0.22, 'accent', { fill: true }), txt(addP(c1, [0.35, 0.45]), `m₁ = ${i.m1}`, 'accent', 14),
      circ(i.T, 0.22, 'accent', { fill: true }), txt(addP(i.T, [0.35, 0.45]), `m₂ = ${i.m2}`, 'accent', 14),
      ...(i.e !== 2 ? rateCurl([0, 0], 1, 'accent', undefined, 0.6) : []), ...(i.e !== 0 ? rateCurl(i.E, 1, 'accent', undefined, 0.5) : []),
      txt([-5.4, 3.1], `${SL_NAME[i.e]} = ?`, 'accent', 20), txt([-5.4, 2.4], 'point masses', 'fixed', 13), txt([-5.4, 1.9], 'light links', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -30, max: 30, step: 1, start: 0, display: 'slider' }),
  truth: slTruth,
  reveal: (i) => {
    const c1 = slC1(i), d = subP(i.T, i.E);
    if (i.e === 0) return [seg([0, 0], c1, 'truth', 2), seg([0, 0], i.T, 'truth', 2), truthText([4.6, 3.1], `${i.m1}·${slD2(c1)} + ${i.m2}·${slD2(i.T)} = ${slTruth(i)}`, 18)];
    if (i.e === 2) return [seg(i.E, i.T, 'truth', 2), truthText([4.6, 3.1], `${i.m2}·${slD2(d)} = ${slTruth(i)}`, 18), truthText([4.6, 2.4], 'mass 1: not moved', 14)];
    return [arr(i.T, addP(i.T, slCol(i.T, [0, 0])), 'truth', 'c₁', 2.5), arr(i.T, addP(i.T, slCol(i.T, i.E)), 'truth', 'c₂', 2.5),
      truthText([4.6, 3.1], `${i.m2}·(${n(i.T[0] * d[0])} + ${n(i.T[1] * d[1])}) = ${slTruth(i)}`, 17), truthText([4.6, 2.4], 'mass 1: c₂ = 0', 14)];
  },
  hints: (i) => {
    const c1 = slC1(i), d = subP(i.T, i.E);
    if (i.e === 0) return [
      [ring([0, 0], 0.5), ring(c1, 0.35), ring(i.T, 0.35)],
      [note([4.6, 2.5], 'each mass: m d²', 15)],
      [seg([0, 0], c1, 'hint', 1.5, { dash: true }), seg([0, 0], i.T, 'hint', 1.5, { dash: true }), note(addP(mulP(c1, 0.5), [-0.4, 0.3]), 'd₁', 14), note(addP(mulP(i.T, 0.5), [0.3, -0.35]), 'd₂', 14)],
      [note([4.6, 1.9], `d₁² = ${n(c1[0] * c1[0])} + ${n(c1[1] * c1[1])}`, 14), note([4.6, 1.3], `d₂² = ${i.T[0] * i.T[0]} + ${i.T[1] * i.T[1]}`, 14)],
    ];
    if (i.e === 2) return [
      [ring(i.E, 0.5), ring(i.T, 0.35)],
      [note([4.6, 2.5], 'joint 2 moves mass 2', 15)],
      [seg(i.E, i.T, 'hint', 1.5, { dash: true }), note(addP(mulP(addP(i.E, i.T), 0.5), [0.3, -0.35]), 'd', 14)],
      [note([4.6, 1.9], `d² = ${n(d[0] * d[0])} + ${n(d[1] * d[1])}`, 14)],
    ];
    return [
      [ring([0, 0], 0.5), ring(i.E, 0.5), ring(i.T, 0.35)],
      [note([4.6, 2.5], 'mass 2: both joints', 15)],
      [arr(i.T, addP(i.T, slCol(i.T, [0, 0])), 'hint', 'c₁', 2), arr(i.T, addP(i.T, slCol(i.T, i.E)), 'hint', 'c₂', 2), seg([0, 0], i.T, 'hint', 1.2, { dash: true }), seg(i.E, i.T, 'hint', 1.2, { dash: true }), note([4.6, 1.9], 'm₂ c₁ · c₂', 15)],
      [note([4.6, 1.3], `c₁ · c₂ = r₁ · r₂`, 14), note([4.6, 0.7], `r₁ = (${n(i.T[0])}, ${n(i.T[1])})`, 14), note([4.6, 0.1], `r₂ = (${n(d[0])}, ${n(d[1])})`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.e === 0 && p !== slTruth(i) && Math.abs(p - (i.m1 * lenP(slC1(i)) + i.m2 * lenP(i.T))) < 0.75, hint: () => [note([4.6, -0.6], 'distance enters squared', 14)] },
    { test: (p, i) => i.e === 0 && p !== slTruth(i) && p === i.m1 * slD2(slC1(i)) + i.m2 * slD2(subP(i.T, i.E)), hint: () => [note([4.6, -0.6], 'measure from joint 1', 14)] },
    { test: (p, i) => i.e === 0 && p !== slTruth(i) && p === i.m2 * slD2(i.T), hint: () => [note([4.6, -0.6], 'every mass counts', 14)] },
    { test: (p, i) => i.e === 2 && p !== slTruth(i) && p === i.m2 * slD2(i.T), hint: () => [note([4.6, -0.6], 'measure from joint 2', 14)] },
    { test: (p, i) => i.e === 2 && p !== slTruth(i) && p === i.m1 * slD2(subP(slC1(i), i.E)) + slTruth(i), hint: () => [note([4.6, -0.6], 'joint 2 can’t move m₁', 14)] },
    { test: (p, i) => i.e === 1 && p !== slTruth(i) && p === slTruth(i) + i.m1 * slD2(slC1(i)), hint: () => [note([4.6, -0.6], 'joint 2 can’t move m₁', 14)] },
    { test: (p, i) => i.e === 1 && p !== slTruth(i) && p === i.m2 * slD2(i.T), hint: () => [note([4.6, -0.6], 'dot two different columns', 14)] },
  ],
}));

// Which plot is M₁₁, M₁₂ or M₂₂ against θ₂? M₁₁ = a + 2b cos θ₂, M₁₂ = d + b cos θ₂, M₂₂ = d (the forearm
// only circles the elbow, so the elbow's own inertia never changes).
interface EsI { m2: number; ent: number; order: number[]; answer: number }
const ES_CELL: [number, number][] = [[0, 0], [0, 1], [1, 1]];
const ES_NAME = ['M₁₁', 'M₁₂', 'M₂₂'];
const esAt = (m2: number, e: number, deg: number) => { const M = twoLinkM(m11p(m2), [0, deg * DEG]); return M[ES_CELL[e]![0]]![ES_CELL[e]![1]]!; };
function esCard(m2: number, e: number): Scene2 {
  const Y = (v: number) => -1.2 + 0.6 * v;
  return scene2([-3.4, -1.8, 3.4, 2.2], seg([-3, Y(0)], [3, Y(0)], 'fixed', 1.2), seg([0, -1.6], [0, 2.0], 'fixed', 0.8, { dash: true, opacity: 0.6 }),
    txt([3.0, Y(0) - 0.3], 'θ₂', 'fixed', 12), txt([0, -1.6], '0°', 'fixed', 11),
    plot((x) => Y(esAt(m2, e, x * 60)), -3, 3, 'given', 3));
}
P.push(defineProbe<EsI, number>({
  id: 'dynamics.manipulator-inertia/entry-shape', concept: 'dynamics.manipulator-inertia', pattern: 'pick-picture', prompt: 'Which plot shows this entry versus elbow angle?', difficulty: 3,
  generate: (r) => { const ent = r.int(0, 2), order = r.shuffle([0, 1, 2]); return { m2: r.pick([1, 1.5, 2]), ent, order, answer: order.indexOf(ent) }; },
  scene: (i) => {
    const pts = arm2(20, 70, [-5.0, -1.4], 1.6);
    return scene2([-7.5, -3.6, 7.5, 3.6], armE(pts), ...rateCurl(pts[1]!, 1, 'accent', 'θ₂', 0.5),
      txt([3.4, 1.6], `${ES_NAME[i.ent]}(θ₂) = ?`, 'accent', 26), txt([3.4, 0.6], `m₂ = ${n(i.m2)}`, 'given', 15), txt([3.4, 0.0], 'same y scale', 'fixed', 13));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((e) => esCard(i.m2, e)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => {
    const pts = arm2(20, 70, [-5.0, -1.4], 1.6), c = mulP(addP(pts[1]!, pts[2]!), 0.5);
    return [...(i.ent === 2 ? [circ(pts[1]!, dst(pts[1]!, c), 'truth', { dash: true })] : [seg(pts[0]!, c, 'truth', 2, { dash: true })]), pt(c, 'truth', 6),
      truthText([3.4, -2.6], i.ent === 0 ? 'a + 2b cos θ₂' : i.ent === 1 ? 'd + b cos θ₂' : 'd: constant', 18)];
  },
  hints: (i) => [
    [box([3.4, 1.6], 4.4, 0.9)],
    [note([3.4, -0.8], i.ent === 0 ? 'whole arm turns' : i.ent === 1 ? 'shoulder–elbow coupling' : 'forearm about elbow', 15)],
    [note([3.4, -1.4], i.ent === 0 ? 'folded: mass nearer' : i.ent === 1 ? 'half the swing' : 'elbow distance fixed', 15)],
    [note([3.4, -2.0], i.ent === 0 ? 'biggest, 2b swing' : i.ent === 1 ? 'swings b, lower' : 'flat line', 15)],
  ],
  misconceptions: optMis<EsI>(3, (i, k) => [note([3.4, -3.2], i.order[k] === 2 ? 'that one never changes' : i.ent === 2 ? 'elbow-forearm distance is fixed' : i.ent === 1 ? 'M₁₂ swings half as much' : 'M₁₁ is the biggest', 14)]),
}));

// ═════════════ dynamics.robot-potential ═════════════
// V(θ₁) for a vertical two-link arm with the elbow locked: it follows the mass centre's height.
interface VpI { q2: number }
const VP_X0 = -1.5, VP_K = 0.13, VP_C: V2 = [-4.6, 0];
const vpX = (deg: number) => VP_X0 + (deg + 180) / 45;
const vpV = (q2: number, deg: number) => twoLinkEnergy(TL, qr(deg, q2), [0, 0]).V;
const vpXs = xsOf(VP_X0, VP_X0 + 8, 33);
const vpTruth = ({ q2 }: VpI) => vpXs.map((x) => cl(VP_K * vpV(q2, (x - VP_X0) * 45 - 180)));
P.push(defineProbe<VpI, number[]>({
  id: 'dynamics.robot-potential/v-vs-shoulder', concept: 'dynamics.robot-potential', pattern: 'sketch-curve', prompt: 'Sketch V as the shoulder turns.', difficulty: 3,
  generate: (r) => ({ q2: r.pick([0, 0, 90, -90, 45]) }),
  scene: ({ q2 }) => scene2([-7.5, -3.7, 7.5, 3.7],
    seg([VP_C[0] - 2.6, 0], [VP_C[0] + 2.6, 0], 'fixed', 1, { dash: true }),
    armE(arm2(0, q2, VP_C, 1.2)), ...rateCurl(VP_C, 1, 'accent', 'θ₁', 0.5),
    arr([-6.8, 2.8], [-6.8, 1.6], 'accent', 'g', 2.5), txt([VP_C[0], -3.2], `elbow locked ${q2}°`, 'given', 14),
    ...axes(VP_X0, VP_X0 + 8, 0, -3.0, 3.0, 'θ₁', 'V'),
    ...[-180, -90, 90, 180].flatMap((d) => xTick(vpX(d), 0, `${d}°`)),
    ...yTick(VP_X0, VP_K * 20, '20 J'), ...yTick(VP_X0, -VP_K * 20, '−20'),
    pt([vpX(0), cl(VP_K * vpV(q2, 0))], 'accent', 7, 'now')),
  widget: () => ({ k: 'sketch', from: VP_X0, to: VP_X0 + 8, samples: 33, yMin: -3, yMax: 3 }),
  truth: vpTruth,
  reveal: ({ q2 }) => [plot((x) => VP_K * vpV(q2, (x - VP_X0) * 45 - 180), VP_X0, VP_X0 + 8, 'truth', 3), truthText([2.5, 3.4], 'V = Σ mᵢ g hᵢ', 16)],
  hints: ({ q2 }) => {
    const top = Array.from({ length: 361 }, (_, k) => k - 180).reduce((b, d) => (vpV(q2, d) > vpV(q2, b) + 1e-9 ? d : b), 0);
    return [
      [ring(VP_C, 0.5)],
      [note([2.5, 3.4], 'V follows height', 15)],
      [seg([VP_X0, VP_K * vpV(q2, top)], [VP_X0 + 8, VP_K * vpV(q2, top)], 'hint', 1.5, { dash: true }), seg([VP_X0, -VP_K * vpV(q2, top)], [VP_X0 + 8, -VP_K * vpV(q2, top)], 'hint', 1.5, { dash: true })],
      [armE(arm2(top, q2, VP_C, 1.2), 'hint', { opacity: 0.6 }), mark([vpX(top), cl(VP_K * vpV(q2, top))], 'highest')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, vpTruth(i).map((y) => -y)) < 0.72, hint: () => [note([2.5, -3.3], 'arm up = more energy', 14)] },
  ],
}));

// Pick the posture storing the most gravitational energy. In over half the seeds the highest tip is a
// trap: V follows the link centres (upper arm counts most), not the tip.
interface MostI { q: number[][]; answer: number }
const meTipY = (q1: number, q2: number) => Math.sin(q1 * DEG) + Math.sin((q1 + q2) * DEG);
const meTipBest = (q: number[][]) => { const t = q.map(([a, b]) => meTipY(a!, b!)); return t.indexOf(Math.max(...t)); };
const ME_ARM = (): V2[] => arm2(40, -60, [-5.4, -0.6], 1.7);
P.push(defineProbe<MostI, number>({
  id: 'dynamics.robot-potential/most-energy', concept: 'dynamics.robot-potential', pattern: 'pick-picture', prompt: 'Which posture stores the most gravity energy?', difficulty: 2,
  generate: (r) => {
    const trap = r() < 0.6;
    for (;;) {
      const q = [0, 1, 2, 3].map(() => [r.pick([-60, -30, 0, 30, 60, 90, 120]), r.pick([-150, -120, -90, -45, 0, 45, 90, 120, 150])]);
      const V = q.map(([a, b]) => vpV(b!, a!)), s2 = [...V].sort((x, y) => y - x), ans = V.indexOf(s2[0]!), tb = meTipBest(q);
      if (s2[0]! - s2[1]! < 3) continue;
      const tips = q.map(([a, b]) => meTipY(a!, b!));
      if (trap ? tb === ans || tips[tb]! - tips[ans]! < 0.3 : tb !== ans) continue;
      return { q, answer: ans };
    }
  },
  scene: () => scene2([-7, -3.6, 7, 3.6],
    seg([-6.8, -0.6], [-0.8, -0.6], 'fixed', 1, { dash: true }), armE(ME_ARM()), arr([-6.6, 2.8], [-6.6, 1.6], 'accent', 'g', 2.5),
    txt([2.5, 1.2], 'equal masses', 'given', 17), txt([2.5, 0.4], 'centres mid-link', 'given', 17)),
  widget: ({ q }) => ({ k: 'choice', options: q.map(([a, b]) => {
    const pts = arm2(a!, b!, [0, 0], 1.2), cs = [mulP(addP(pts[0]!, pts[1]!), 0.5), mulP(addP(pts[1]!, pts[2]!), 0.5)];
    return armCard(a!, b!, [seg([-2.8, 0], [2.8, 0], 'fixed', 1, { dash: true }), arr([-2.5, 2.5], [-2.5, 1.7], 'accent', undefined, 2), ...cs.map((c) => pt(c, 'accent', 5))], 1.2);
  }) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [truthText([2.5, -1.4], `${LET[answer]}: centres highest`, 17)],
  hints: () => {
    const pts = ME_ARM(), cs = [mulP(addP(pts[0]!, pts[1]!), 0.5), mulP(addP(pts[1]!, pts[2]!), 0.5)];
    const B0 = -0.6, h = cs.map((c) => c[1] - B0);
    return [
      [ring([-5.4, -0.6], 0.5)],
      [note([2.5, -0.6], 'V = Σ m g h', 16), ...cs.flatMap((c) => [mark(c), seg([c[0], B0], c, 'hint', 1.5, { dash: true })])],
      [note([2.5, -1.3], 'use link centres', 15)],
      [note([2.5, -2.0], 'not the tip', 15), seg([-0.6, B0], [-0.6, B0 + h[0]!], 'hint', 6), seg([-0.6, B0 + h[0]!], [-0.6, B0 + h[0]! + h[1]!], 'hint', 6, { opacity: 0.6 }), note([-0.6, B0 + h[0]! + h[1]! + 0.4], 'h₁ + h₂', 13)],
    ];
  },
  misconceptions: optMis<MostI>(4, (i, k) => [note([2.5, -2.7], k === meTipBest(i.q) ? 'tip high, centres lower' : 'add both centre heights', 14)]),
}));

// ═════════════ dynamics.robot-lagrangian ═════════════
interface LagI { a: number; b: number; d: number; t1: number; t2: number; V: number }
const lagT = ({ a, b, d, t1, t2 }: LagI) => 0.5 * (a * t1 * t1 + 2 * b * t1 * t2 + d * t2 * t2);
P.push(defineProbe<LagI, number>({
  id: 'dynamics.robot-lagrangian/set-l', concept: 'dynamics.robot-lagrangian', pattern: 'set-value', prompt: 'Set the Lagrangian L for this state.', difficulty: 2,
  generate: (r) => ({ a: r.pick([2, 3, 4]), b: r.pick([0, 1]), d: r.pick([1, 2]), t1: r.pick([-1, 1, 2]), t2: r.pick([-1, 1, 2]), V: r.int(1, 6) }),
  scene: (i) => {
    const pts = arm2(25, -55, [-5.5, -1.0], 1.5);
    return scene2([-7.5, -3.8, 7.5, 3.8], armE(pts), ...rateCurl(pts[0]!, i.t1, 'accent', `θ̇₁ = ${i.t1}`, 0.5), ...rateCurl(pts[1]!, i.t2, 'accent', `θ̇₂ = ${i.t2}`, 0.5),
      txt([0, 3.35], 'M =', 'given', 20), mat([-0.6, 2.9], [[i.a, i.b], [i.b, i.d]], 'given', 34),
      { k: 'bar', x: 5.2, h: i.V * 0.45, w: 0.9, y0: -2.6, role: 'given', label: `V = ${i.V}` }, seg([4.4, -2.6], [6.0, -2.6], 'fixed', 1.5));
  },
  widget: () => ({ k: 'value', min: -8, max: 16, step: 0.5, start: -8, display: 'slider' }),
  truth: (i) => lagT(i) - i.V,
  reveal: (i) => [{ k: 'bar', x: 3.8, h: lagT(i) * 0.45, w: 0.9, y0: -2.6, role: 'truth', label: `T = ${n(lagT(i))}` }, truthText([1.0, -3.3], `L = ${n(lagT(i))} − ${i.V} = ${n(lagT(i) - i.V)}`, 18)],
  hints: (i) => [
    [box([0.4, 2.3], 3.4, 1.9)],
    [note([1.0, -1.0], 'L = T − V', 18)],
    [note([1.0, -1.7], 'T = ½ θ̇ᵀMθ̇', 16)],
    [note([1.0, -2.4], `½(${i.a}·${i.t1 * i.t1} + 2·${i.b}·${i.t1 * i.t2} + ${i.d}·${i.t2 * i.t2})`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (2 * lagT(i) - i.V)) < 0.25 && lagT(i) > 0, hint: () => [note([1.0, -3.3], 'T has a ½ in front', 14)] },
    { test: (p, i) => Math.abs(p - (lagT(i) + i.V)) < 0.25, hint: () => [note([1.0, -3.3], 'L subtracts V', 14)] },
  ],
}));

interface KfI { k: number; t1: number; t2: number }
const KF_LAB: Record<string, string> = { '0.5': '½', '1.5': '1.5', '2': '2', '3': '3' };
P.push(defineProbe<KfI, number>({
  id: 'dynamics.robot-lagrangian/scale-rates', concept: 'dynamics.robot-lagrangian', pattern: 'set-value', prompt: 'All joint rates scale. Kinetic energy factor?', difficulty: 2,
  generate: (r) => ({ k: r.pick([2, 3, 0.5, 1.5]), t1: r.pick([1, -1]), t2: r.pick([1, 2, -1]) }),
  scene: (i) => {
    const A = arm2(25, -55, [-6.0, -0.8], 1.3), B = arm2(25, -55, [0.4, -0.8], 1.3);
    return scene2([-7.5, -3.6, 7.5, 3.6],
      armE(A), ...rateCurl(A[0]!, i.t1, 'accent', 'θ̇₁', 0.5), ...rateCurl(A[1]!, i.t2, 'accent', 'θ̇₂', 0.5),
      armE(B), ...rateCurl(B[0]!, i.t1 * i.k, 'accent', `${KF_LAB[String(i.k)]} θ̇₁`, 0.5), ...rateCurl(B[1]!, i.t2 * i.k, 'accent', `${KF_LAB[String(i.k)]} θ̇₂`, 0.5),
      txt([-1.2, 0.6], '→', 'given', 34), { k: 'bar', x: 6.4, h: 1.6, w: 0.8, y0: -2.8, role: 'given', label: 'T before' }, txt([0, 3.2], 'same posture', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 1, display: 'slider' }),
  truth: (i) => i.k * i.k,
  reveal: (i) => [{ k: 'bar', x: 5.2, h: Math.min(1.6 * i.k * i.k, 5.6), w: 0.8, y0: -2.8, role: 'truth', label: `× ${n(i.k * i.k)}` }],
  hints: (i) => [
    [ring(addP(arm2(25, -55, [0.4, -0.8], 1.3)[0]!, [0, 0.5]), 0.6)],
    [note([0, -3.2], 'T: θ̇ appears twice', 15)],
    [note([4.5, 3.2], i.k > 1 ? `more than × ${n(i.k)}` : `less than × ${n(i.k)}`, 15)],
    [note([0, 2.5], '½ (kθ̇)ᵀ M (kθ̇)', 16)],
  ],
  misconceptions: [{ test: (p, i) => Math.abs(p - i.k) < 0.13, hint: (i) => [note([0, 1.8], `squared: ${n(i.k)} × ${n(i.k)}`, 15)] }],
}));

/** A table of text cells in world units: cell (i, j) is centred at at + (j·w, −i·h); brackets drawn. */
function tableW(at: V2, rows: readonly (readonly (string | number)[])[], w = 1.1, h = 0.7, role: Role = 'given', size = 17): El2[] {
  const nr = rows.length, nc = rows[0]!.length, x0 = at[0] - w * 0.6, x1 = at[0] + (nc - 1) * w + w * 0.6, y0 = at[1] + h * 0.5, y1 = at[1] - (nr - 0.5) * h;
  const br = (x: number, d: number): El2[] => [seg([x, y0], [x, y1], role, 1.8), seg([x, y0], [x + d, y0], role, 1.8), seg([x, y1], [x + d, y1], role, 1.8)];
  return [...br(x0, 0.18), ...br(x1, -0.18), ...rows.flatMap((r, i) => r.map((v, j) => txt(cellAt(at, i, j, w, h), typeof v === 'number' ? n(v) : v, role, size)))];
}
const cellAt = (at: V2, i: number, j: number, w = 1.1, h = 0.7): V2 => [at[0] + j * w, at[1] - i * h];

// ═════════════ dynamics.christoffel ═════════════
// Γᵢⱼₖ = ½(∂ₖMᵢⱼ + ∂ⱼMᵢₖ − ∂ᵢMⱼₖ): a symbol can be nonzero only if some entry of M varies.
interface MForm { show: string[][]; f: (t: readonly number[]) => number[][] }
const MFORMS: MForm[] = [
  { show: [['3 + 2cos θ₂', '1 + cos θ₂'], ['1 + cos θ₂', '1']], f: (t) => [[3 + 2 * Math.cos(t[1]!), 1 + Math.cos(t[1]!)], [1 + Math.cos(t[1]!), 1]] },
  { show: [['θ₂² + 1', '0'], ['0', '1']], f: (t) => [[t[1]! ** 2 + 1, 0], [0, 1]] },
  { show: [['3', '0'], ['0', '2 + cos θ₁']], f: (t) => [[3, 0], [0, 2 + Math.cos(t[0]!)]] },
  { show: [['3', '1 + cos θ₂'], ['1 + cos θ₂', '1']], f: (t) => [[3, 1 + Math.cos(t[1]!)], [1 + Math.cos(t[1]!), 1]] },
  { show: [['4 + 2cos θ₁', '0'], ['0', '1']], f: (t) => [[4 + 2 * Math.cos(t[0]!), 0], [0, 1]] },
];
const T0 = [0.7, 1.1];
function dM(F: MForm, k: number): number[][] {
  const e = 1e-5, a = [...T0], b = [...T0]; a[k]! += e; b[k]! -= e;
  const A = F.f(a), B = F.f(b);
  return A.map((r, i) => r.map((x, j) => (x - B[i]![j]!) / (2 * e)));
}
const gammaOf = (F: MForm, i: number, j: number, k: number) => 0.5 * (dM(F, k)[i]![j]! + dM(F, j)[i]![k]! - dM(F, i)[j]![k]!);
const GIJK: [number, number, number][] = [[0, 0, 0], [0, 0, 1], [0, 1, 0], [0, 1, 1], [1, 0, 0], [1, 0, 1], [1, 1, 0], [1, 1, 1]];
/** Index pairs of GIJK that differ only by swapping the last two indices (Γᵢⱼₖ = Γᵢₖⱼ). */
const G_SWAP: [number, number][] = [[1, 2], [5, 6]];
interface GamI { form: number; ids: number[] }
const gNon = (F: MForm, g: readonly number[]) => Math.abs(gammaOf(F, g[0]!, g[1]!, g[2]!)) > 1e-4;
const gName = (g: readonly number[]) => `Γ${sub(g[0]! + 1)}${sub(g[1]! + 1)}${sub(g[2]! + 1)}`;
/** Γᵢⱼₖ written out term by term: a term that cannot vary shows as 0. */
const gLine = (F: MForm, g: readonly number[]) => {
  const [i, j, k] = [g[0]!, g[1]!, g[2]!];
  const t = (d: number, a: number, b: number) => (Math.abs(dM(F, d)[a]![b]!) > 1e-6 ? `∂${sub(d + 1)}M${sub(a + 1)}${sub(b + 1)}` : '0');
  return `${gName(g)} = ½(${t(k, i, j)} + ${t(j, i, k)} − ${t(i, j, k)}) ${gNon(F, g) ? '≠' : '='} 0`;
};
P.push(defineProbe<GamI, number[]>({
  id: 'dynamics.christoffel/nonzero-symbols', concept: 'dynamics.christoffel', pattern: 'pick-picture', prompt: 'Pick every Γ that can be nonzero.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const form = r.int(0, MFORMS.length - 1), all = [0, 1, 2, 3, 4, 5, 6, 7];
      let ids: number[];
      if (r() < 0.5) { const pair = r.pick(G_SWAP); ids = r.shuffle([...pair, ...r.shuffle(all.filter((k) => !pair.includes(k))).slice(0, 2)]); } else ids = r.shuffle(all).slice(0, 4);
      const nz = ids.filter((k) => gNon(MFORMS[form]!, GIJK[k]!)).length;
      if (nz >= 1 && nz <= 3) return { form, ids };
    }
  },
  scene: ({ form }) => scene2([-7.5, -3.6, 7.5, 3.6],
    txt([-3.2, 3.0], 'M(θ) =', 'given', 20), ...tableW([-4.2, 2.0], MFORMS[form]!.show, 2.4, 0.9, 'given', 18),
    txt([0, 0.0], 'Γ_ijk = ½(∂_k M_ij + ∂_j M_ik − ∂_i M_jk)', 'given', 19),
    txt([-4.6, -0.65], '∂_k means d/dθ_k', 'fixed', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-2, -1.3, 2, 1.3], txt([0, 0], gName(GIJK[k]!), 'given', 30))) }),
  truth: ({ form, ids }) => ids.map((k, c) => [k, c] as const).filter(([k]) => gNon(MFORMS[form]!, GIJK[k]!)).map(([, c]) => c),
  reveal: ({ form, ids }) => ids.map((k, c) => txt([0, -1.35 - 0.6 * c], gLine(MFORMS[form]!, GIJK[k]!), gNon(MFORMS[form]!, GIJK[k]!) ? 'truth' : 'fixed', 16)),
  hints: ({ form, ids }) => {
    const F = MFORMS[form]!, parts: string[] = [];
    for (const k of [0, 1]) for (const [i, j] of [[0, 0], [0, 1], [1, 1]] as const) if (Math.abs(dM(F, k)[i]![j]!) > 1e-6) parts.push(`∂${sub(k + 1)}M${sub(i + 1)}${sub(j + 1)}`);
    const varies = [0, 1].filter((k) => dM(F, k).some((r) => r.some((x) => Math.abs(x) > 1e-6)));
    return [
      [box([-3.0, 1.65], 5.6, 2.0)],
      [note([4.6, 2.9], `only θ${sub(varies[0]! + 1)} appears`, 15)],
      [note([4.6, 2.3], `${parts.join(', ')} ≠ 0`, 15)],
      [note([4.6, 1.7], 'other ∂ give 0', 15), note([4.6, 1.1], gLine(F, GIJK[ids[0]!]!), 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p.length === 4, hint: () => [note([4.6, -0.65], 'most derivatives here vanish', 14)] },
    {
      test: (p, i) => G_SWAP.some(([a, b]) => { const ca = i.ids.indexOf(a), cb = i.ids.indexOf(b); return ca >= 0 && cb >= 0 && p.includes(ca) !== p.includes(cb); }),
      hint: () => [note([4.6, -0.65], 'Γᵢⱼₖ = Γᵢₖⱼ: swap j, k', 14)],
    },
  ],
}));

// Velocity-product term Σ Γ θ̇θ̇ at one joint: zero for a gantry (constant M), nonzero for a turn-and-slide arm.
interface PolarI { m: number; r: number; td: number; rd: number; phi: number }
const PB: V2 = [-4.6, -2.2];
/** Turn-and-slide arm: joint 1 turns at θ̇₁, the block slides along it at ṙ (drawn 1.6 units per metre). */
function polarArm(i: PolarI): El2[] {
  const d = u(i.phi), blk = addP(PB, mulP(d, i.r * 1.6)), A0 = addP(blk, mulP(perpP(d), 0.6));
  return [seg(PB, addP(PB, mulP(d, 4.2)), 'given', 5), circ(PB, 0.28, 'given', { fill: true }),
    { k: 'body', pose: { t: i.phi * DEG, x: blk[0], y: blk[1] }, shape: [[-0.35, -0.3], [0.35, -0.3], [0.35, 0.3], [-0.35, 0.3]], role: 'given' },
    ...rateCurl(PB, i.td, 'accent', undefined, 0.7), txt(addP(PB, [-1.1, -0.95]), `θ̇₁ = ${n(i.td)}`, 'accent', 15),
    arr(A0, addP(A0, mulP(d, 0.8 * i.rd)), 'accent', undefined, 2.5), txt(addP(addP(A0, mulP(d, 0.4 * i.rd)), mulP(perpP(d), 0.55)), `ṙ = ${n(i.rd)}`, 'accent', 15),
    txt(addP(PB, [1.3, -0.75]), `r = ${n(i.r)}`, 'given', 15)];
}
const polarBlk = (i: PolarI) => addP(PB, mulP(u(i.phi), i.r * 1.6));
const pneg = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
const m11Show = (m: number) => `${m === 1 ? '' : m}r² + 1`;
interface VpfI extends PolarI { polar: boolean; j: number }
const vpfTruth = (i: VpfI) => (!i.polar ? 0 : i.j === 1 ? 2 * i.m * i.r * i.rd * i.td : -i.m * i.r * i.td * i.td);
P.push(defineProbe<VpfI, number>({
  id: 'dynamics.christoffel/velocity-force', concept: 'dynamics.christoffel', pattern: 'set-value', prompt: 'Value of the boxed term at this joint?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { polar: r() > 0.33, m: r.pick([1, 2]), r: r.pick([1, 1.5, 2]), td: r.pick([1, -1, 2, -2]), rd: r.pick([1, -1]), j: r.int(1, 2), phi: r.pick([20, 35, 50]) };
      if (Math.abs(vpfTruth(i)) <= 9) return i;
    }
  },
  scene: (i) => {
    const els: El2[] = [];
    if (i.polar) {
      els.push(...polarArm(i));
      els.push(txt([3.2, 3.0], 'M =', 'given', 20), ...tableW([2.6, 2.0], [[m11Show(i.m), '0'], ['0', `${i.m}`]], 1.9, 0.85, 'given', 18),
        txt([3.2, 0.3], 'joint 1 turns, 2 slides', 'fixed', 13));
    } else {
      els.push(seg([-6.5, -2.4], [-1.0, -2.4], 'given', 5), rect(-4.3, -2.7, -3.3, -2.1, 'given'), seg([-3.8, -2.1], [-3.8, 2.4], 'given', 4),
        rect(-4.2, 0.2, -3.4, 0.9, 'given'), arr([-3.8, -3.3], [-3.8 + 0.9 * i.rd, -3.3], 'accent', `θ̇₁ = ${n(i.rd)}`, 2.5), arr([-2.9, 0.55], [-2.9, 0.55 + 0.9 * Math.sign(i.td)], 'accent', `θ̇₂ = ${n(i.td)}`, 2.5));
      els.push(txt([3.2, 3.0], 'M =', 'given', 20), ...tableW([2.6, 2.0], [[`${i.m + 1}`, '0'], ['0', `${i.m}`]], 1.9, 0.85, 'given', 18),
        txt([3.2, 0.3], 'two slides', 'fixed', 13));
    }
    els.push(txt([1.1, -0.8], 'M θ̈ +', 'given', 19), rect(2.25, -1.25, 4.75, -0.35, 'accent', false, 2), txt([3.5, -0.8], 'Σ Γ θ̇θ̇', 'accent', 19), txt([5.6, -0.8], '= τ', 'given', 19),
      txt([3.5, -1.65], `at joint ${i.j}`, 'accent', 16));
    return scene2([-7.5, -3.7, 7.5, 3.6], ...els);
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 0.5, start: 10, display: 'slider' }),
  truth: vpfTruth,
  reveal: (i) => {
    const t = vpfTruth(i), out: El2[] = [truthText([3.5, -3.2], `= ${n(t)}`, 22)];
    if (i.polar && i.j === 2) { const d = u(i.phi), a = addP(polarBlk(i), mulP(perpP(d), -0.6)); out.push(truthArrow(addP(a, mulP(d, 0.5)), addP(a, mulP(d, -0.7)), 'pull in')); }
    if (i.polar && i.j === 1) out.push(...rateCurl(PB, Math.sign(t) * 1.5, 'truth', undefined, 1.15));
    return out;
  },
  hints: (i) => {
    const d = u(i.phi), a = addP(polarBlk(i), mulP(perpP(d), -0.6)), t = vpfTruth(i);
    return [
      [box([3.6, 1.6], 4.6, 2.0)],
      [note([3.2, -2.45], i.polar ? 'only M₁₁ varies (r)' : 'M never changes', 15)],
      !i.polar ? [note([-3.6, 2.4], 'every Γ = 0', 15)]
        : i.j === 2 ? [nudge(addP(a, mulP(d, 0.5)), addP(a, mulP(d, -0.7)), 'slide must pull')]
          : [...rateCurl(PB, Math.sign(t) * 1.5, 'hint', undefined, 1.15), note(addP(PB, [0, 1.75]), 'torque to keep', 13)],
      [note([-3.6, 3.0], !i.polar ? 'Γ·θ̇θ̇ = 0' : i.j === 1 ? `Γ₁₁₂ = Γ₁₂₁ = ${n(i.m * i.r)}` : `Γ₂₁₁ = −${n(i.m * i.r)}`, 16),
        ...(i.polar && i.j === 1 ? [note([-3.6, 2.4], 'Γ₁₁₂θ̇₁θ̇₂ + Γ₁₂₁θ̇₂θ̇₁', 15)] : [])],
    ];
  },
  misconceptions: [
    { test: (p, i) => !i.polar && p !== 0, hint: () => [note([-3.6, 1.8], 'constant M: no Γ at all', 14)] },
    { test: (p, i) => i.polar && i.j === 2 && p === -vpfTruth(i), hint: () => [note([-3.6, 1.8], 'slide must pull inward', 14)] },
    { test: (p, i) => i.polar && i.j === 1 && p === -vpfTruth(i), hint: () => [note([-3.6, 1.8], 'check the sign of ṙθ̇₁', 14)] },
    { test: (p, i) => i.polar && i.j === 1 && p === vpfTruth(i) / 2, hint: () => [note([-3.6, 1.8], 'Γ₁₁₂ and Γ₁₂₁ both count', 14)] },
  ],
}));

// Where the velocity terms come from (1): joint 1's momentum M₁₁θ̇₁ changes even at a steady rate,
// because M₁₁ = m r² + 1 changes as the block slides: d/dt(M₁₁θ̇₁) = 2 m r ṙ θ̇₁.
const MO_X = (r: number) => 1.0 + 2.2 * r, MO_Y = (M: number) => -3.0 + 0.36 * M;
const moM = (m: number, r: number) => m * r * r + 1;
const moTruth = (i: PolarI) => 2 * i.m * i.r * i.rd * i.td;
P.push(defineProbe<PolarI, number>({
  id: 'dynamics.christoffel/momentum-change', concept: 'dynamics.christoffel', pattern: 'set-value', prompt: 'Steady rates. How fast does joint-1 momentum grow?', difficulty: 3,
  generate: (r) => ({ m: r.pick([1, 2]), r: r.pick([1, 1.5, 2]), td: r.pick([1, -1, 2, -2]), rd: r.pick([1, -1]), phi: r.pick([20, 35, 50]) }),
  scene: (i) => scene2([-7.5, -3.7, 7.5, 3.6], ...polarArm(i),
    txt([3.8, 2.95], `M₁₁ = ${m11Show(i.m)}`, 'given', 19), txt([5.6, 1.95], 'θ̈₁ = 0, r̈ = 0', 'fixed', 14),
    txt([-3.8, 3.2], 'd/dt (M₁₁θ̇₁) = ?', 'accent', 19),
    ...axes(1.0, 6.6, -3.0, -3.0, 2.2, 'r', 'M₁₁'), ...[1, 2].flatMap((v) => xTick(MO_X(v), -3.0, `${v}`)), ...[5, 10].flatMap((v) => yTick(1.0, MO_Y(v), `${v}`)),
    plot((x) => MO_Y(moM(i.m, (x - 1.0) / 2.2)), 1.0, MO_X(2.5), 'fixed', 2), pt([MO_X(i.r), MO_Y(moM(i.m, i.r))], 'accent', 7, 'now')),
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, start: 0, display: 'slider' }),
  truth: moTruth,
  reveal: (i) => [truthText([-3.8, 2.4], `${n(2 * i.m * i.r)} · ${pneg(i.rd)} · ${pneg(i.td)} = ${n(moTruth(i))}`, 18), truthText([-3.8, 1.7], '= Γ₁₁₂θ̇₁ṙ + Γ₁₂₁ṙθ̇₁', 15),
    seg([MO_X(i.r - 0.6), MO_Y(moM(i.m, i.r) - 0.6 * 2 * i.m * i.r)], [MO_X(i.r + 0.6), MO_Y(moM(i.m, i.r) + 0.6 * 2 * i.m * i.r)], 'truth', 2)],
  hints: (i) => {
    const P0: V2 = [MO_X(i.r), MO_Y(moM(i.m, i.r))], s = 2 * i.m * i.r;
    return [
      [ring(P0, 0.4), box([3.8, 2.95], 3.6, 0.7)],
      [note([3.6, 1.35], 'θ̇₁ steady, M₁₁ changes', 14)],
      [seg([MO_X(i.r - 0.6), MO_Y(moM(i.m, i.r) - 0.6 * s)], [MO_X(i.r + 0.6), MO_Y(moM(i.m, i.r) + 0.6 * s)], 'hint', 2), note(addP(P0, [-1.6, 0.4]), `slope ${n(s)}`, 14)],
      [note([3.6, 0.75], `Ṁ₁₁ = ${n(s)} · ṙ`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === moTruth(i) / 2, hint: () => [note([-3.8, 1.0], 'd(r²)/dt = 2rṙ', 14)] },
    { test: (p, i) => p === -moTruth(i), hint: () => [note([-3.8, 1.0], 'check signs of ṙ, θ̇₁', 14)] },
    { test: (p) => p === 0, hint: () => [note([-3.8, 1.0], 'M₁₁ changes, so momentum does', 14)] },
  ],
}));

// Where the velocity terms come from (2): with the rates held, kinetic energy still changes with r,
// ∂T/∂r = m r θ̇₁²; it enters Lagrange's equation with a minus sign, as Γ₂₁₁θ̇₁² = −m r θ̇₁².
const EN_X = (r: number) => 1.0 + 2.2 * r;
const enT = (i: PolarI, r: number) => 0.5 * (i.m * r * r + 1) * i.td * i.td + 0.5 * i.m * i.rd * i.rd;
const enK = (i: PolarI) => 4.6 / enT(i, 2.5);
const enY = (i: PolarI, T: number) => -3.0 + enK(i) * T;
const enTruth = (i: PolarI) => i.m * i.r * i.td * i.td;
P.push(defineProbe<PolarI, number>({
  id: 'dynamics.christoffel/energy-slope', concept: 'dynamics.christoffel', pattern: 'set-value', prompt: 'Rates fixed. How fast does energy rise with r?', difficulty: 3,
  generate: (r) => ({ m: r.pick([1, 2]), r: r.pick([1, 1.5, 2]), td: r.pick([1, -1, 2, -2]), rd: r.pick([1, -1]), phi: r.pick([20, 35, 50]) }),
  scene: (i) => {
    const T0v = enT(i, i.r);
    return scene2([-7.5, -3.7, 7.5, 3.6], ...polarArm(i),
      txt([3.6, 2.95], `T = ½(${m11Show(i.m)})θ̇₁² + ½·${i.m}ṙ²`, 'given', 17),
      txt([-3.8, 3.2], '∂T/∂r = ?', 'accent', 20),
      ...axes(1.0, 6.6, -3.0, -3.0, 2.2, 'r', 'T'), ...[1, 2].flatMap((v) => xTick(EN_X(v), -3.0, `${v}`)), ...yTick(1.0, enY(i, T0v), n(T0v)),
      seg([1.0, enY(i, T0v)], [EN_X(i.r), enY(i, T0v)], 'fixed', 0.8, { dash: true }),
      plot((x) => enY(i, enT(i, (x - 1.0) / 2.2)), 1.0, EN_X(2.5), 'fixed', 2), pt([EN_X(i.r), enY(i, T0v)], 'accent', 7, 'now'));
  },
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'slider' }),
  truth: enTruth,
  reveal: (i) => {
    const P0: V2 = [EN_X(i.r), enY(i, enT(i, i.r))], s = enTruth(i);
    return [truthText([-3.8, 2.4], `${i.m}·${n(i.r)}·${i.td < 0 ? `(${n(i.td)})` : n(i.td)}² = ${n(s)}`, 18), truthText([-3.8, 1.7], `Γ₂₁₁θ̇₁² = −${n(s)}`, 15),
      seg(addP(P0, [-1.3, -1.3 * enK(i) * s / 2.2]), addP(P0, [1.3, 1.3 * enK(i) * s / 2.2]), 'truth', 2)];
  },
  hints: (i) => {
    const P0: V2 = [EN_X(i.r), enY(i, enT(i, i.r))], s = enTruth(i);
    return [
      [ring(P0, 0.4), box([3.6, 2.95], 6.2, 0.7)],
      [note([3.8, 2.25], 'only M₁₁ holds r', 14)],
      [seg(addP(P0, [-1.3, -1.3 * enK(i) * s / 2.2]), addP(P0, [1.3, 1.3 * enK(i) * s / 2.2]), 'hint', 2), note([3.8, 1.65], 'steeper further out', 14)],
      [note([3.8, 1.05], `½ · ${n(2 * i.m * i.r)} · ${n(i.td * i.td)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === 2 * enTruth(i), hint: () => [note([-3.8, 1.0], 'keep the ½', 14)] },
    { test: (p, i) => p === enTruth(i) / 2, hint: () => [note([-3.8, 1.0], 'd(r²)/dr = 2r', 14)] },
  ],
}));

// ═════════════ dynamics.coriolis-centrifugal ═════════════
type TermK = 'centrifugal' | 'Coriolis' | 'inertial' | 'gravity';
const TERMS: Record<TermK, string[]> = {
  centrifugal: ['h₁ · θ̇₂²', 'h₂ · θ̇₁²'], Coriolis: ['h₃ · θ̇₁θ̇₂'], inertial: ['M₁₂ · θ̈₂', 'M₁₁ · θ̈₁'], gravity: ['g₁ · cos θ₁', 'g₂ · cos(θ₁ + θ₂)'],
};
const TKS: TermK[] = ['centrifugal', 'Coriolis', 'inertial', 'gravity'];
interface NameI { rows: TermK[]; shown: number[]; pick: number[] }
P.push(defineProbe<NameI, number[]>({
  id: 'dynamics.coriolis-centrifugal/name-terms', concept: 'dynamics.coriolis-centrifugal', pattern: 'order-steps', prompt: 'Order the names to match the terms.', difficulty: 2,
  generate: (r) => ({ rows: r.shuffle([...TKS]), shown: scramble(r, 4), pick: [r.int(0, 1), 0, r.int(0, 1), r.int(0, 1)] }),
  scene: ({ rows, pick }) => scene2([-7.5, -3.6, 7.5, 3.6],
    ...rows.flatMap((k, rI): El2[] => [txt([-5.6, 2.4 - rI * 1.5], `${rI + 1}.`, 'fixed', 18), txt([-3.2, 2.4 - rI * 1.5], TERMS[k][pick[TKS.indexOf(k)]! % TERMS[k].length]!, 'given', 22), txt([0.6, 2.4 - rI * 1.5], '→ ?', 'fixed', 18)]),
    armE(arm2(30, 70, [3.4, -2.4], 1.4)), ...rateCurl([3.4, -2.4], 1, 'accent', 'θ̇₁', 0.5)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => TKS[k]!) }),
  truth: ({ rows, shown }) => rows.map((k) => shown.indexOf(TKS.indexOf(k))),
  reveal: ({ rows }) => rows.map((k, rI) => truthText([1.9, 2.4 - rI * 1.5], k, 17)),
  hints: ({ rows }) => [
    rows.map((_, rI) => box([-2.4, 2.4 - rI * 1.5], 2.0, 0.8)),
    [note([4.8, 3.1], 'read the θ̇ factors', 14)],
    [note([4.8, 2.5], 'θ̇ᵢ²: centrifugal', 14)],
    [note([4.8, 1.9], 'θ̇₁θ̇₂: Coriolis', 14)],
  ],
  misconceptions: [{ test: (p, i) => { const a = i.rows.indexOf('centrifugal'), b = i.rows.indexOf('Coriolis'); return p[a] === i.shown.indexOf(1) && p[b] === i.shown.indexOf(0); }, hint: () => [note([4.8, 1.3], 'squared rate flings outward', 14)] }],
}));

// Shoulder driven at a steady rate in a horizontal plane, elbow free: which way does the forearm swing?
type Swing = 'ccw' | 'cw' | 'stays';
interface FlingI { q1: number; q2: number; w: number; kinds: Swing[]; answer: number }
const flingAcc = ({ q1, q2, w }: { q1: number; q2: number; w: number }) => {
  const p = { ...TL, g: 0 }, C = twoLinkC(p, qr(q1, q2), [w, 0]), M = twoLinkM(p, qr(q1, q2));
  return -(C[1]![0]! * w) / M[1]![1]!;
};
const flingTruth = (i: { q1: number; q2: number; w: number }): Swing => { const a = flingAcc(i); return Math.abs(a) < 1e-9 ? 'stays' : a > 0 ? 'ccw' : 'cw'; };
function flingCard(q1: number, q2: number, k: Swing): Scene2 {
  const pts = arm2(q1, q2, [-1.4, -0.6], 1.2), mid = mulP(addP(pts[1]!, pts[2]!), 0.5);
  const ang = (q1 + q2), els: El2[] = [armE(pts, 'given', { width: 9 })];
  if (k === 'stays') els.push(txt([1.4, 1.9], 'stays put', 'accent', 16));
  else els.push(...curl(pts[1]!, 0.85, ang + (k === 'ccw' ? -25 : 25), ang + (k === 'ccw' ? 45 : -45), 'accent'), txt([1.4, 1.9], k === 'ccw' ? 'elbow ↺' : 'elbow ↻', 'accent', 16));
  void mid;
  return scene2([-3.2, -2.6, 3.4, 2.4], ...els);
}
P.push(defineProbe<FlingI, number>({
  id: 'dynamics.coriolis-centrifugal/elbow-flung', concept: 'dynamics.coriolis-centrifugal', pattern: 'pick-picture', prompt: 'Shoulder spins steadily. Which way does forearm swing?', difficulty: 3,
  generate: (r) => {
    const q1 = r.pick([0, 20, 40]), q2 = r.pick([45, 90, 135, -45, -90, -135, 0]), w = r.pick([2, -2]);
    const correct = flingTruth({ q1, q2, w });
    const { options, answer } = shuffled(r, correct, (['ccw', 'cw', 'stays'] as Swing[]).filter((k) => k !== correct));
    return { q1, q2, w, kinds: options, answer };
  },
  scene: (i) => {
    const pts = arm2(i.q1, i.q2, [-3.6, -1.0], 1.6);
    return scene2([-7.5, -3.6, 7.5, 3.6], armE(pts), circ(pts[1]!, 0.32, 'accent'),
      ...rateCurl(pts[0]!, i.w, 'accent', 'steady θ̇₁', 0.75), txt(addP(pts[1]!, [0.2, -0.75]), 'free', 'accent', 14),
      txt([4.4, 2.6], 'flat table, no g', 'given', 15), txt([4.4, 1.9], 'elbow torque = 0', 'given', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => flingCard(i.q1, i.q2, k)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText([4.4, -2.6], flingTruth(i) === 'stays' ? 'already straight out' : 'swings straight out', 17)],
  hints: (i) => {
    const pts = arm2(i.q1, i.q2, [-3.6, -1.0], 1.6), mid = mulP(addP(pts[1]!, pts[2]!), 0.5), out = unitP(mid);
    const rel = subP(mid, pts[0]!), outD = unitP(rel);
    void out;
    return [
      [ring(mid, 0.4)],
      [note([4.4, 0.9], 'flung outward', 15)],
      [seg(pts[0]!, addP(pts[0]!, mulP(unitP(subP(pts[1]!, pts[0]!)), 6.5)), 'hint', 1.5, { dash: true }), note([4.4, 0.3], 'straight-out line', 14)],
      [nudge(mid, addP(mid, mulP(outD, 1.0)), 'away')],
    ];
  },
  misconceptions: optMis<FlingI>(3, (i, k) => [note([4.4, -0.6], i.kinds[k] === 'stays' ? 'spinning flings the forearm' : flingTruth(i) === 'stays' ? 'straight out: balanced' : 'centrifugal pushes outward', 14)]),
}));

// Scale every joint speed by k: velocity-product torques scale by k² (and reversing all speeds changes nothing).
// Cθ̇ is a list of joint torques, drawn as one bar per joint.
interface QfI { k: number }
const QF_LAB: Record<string, string> = { '2': '2', '3': '3', '-1': '−1', '-2': '−2', '0.5': '½', '0': '0' };
const QF_Q: [number, number] = [15, 60], QF_RATE = [1, 1.5], QF_Y = 0.3;
const qfCt = () => { const C = twoLinkC(TL, qr(QF_Q[0], QF_Q[1]), QF_RATE); return C.map((r) => r[0]! * QF_RATE[0]! + r[1]! * QF_RATE[1]!); };
/** World units per unit of torque, so the taller of the before/after pairs is 2.5 high. */
const qfS = (k: number) => 2.5 / (Math.max(k * k, 1) * Math.max(...qfCt().map(Math.abs)));
function qfBars(x0: number, f: number, s: number, role: Role, head: string): El2[] {
  return [txt([x0 + 0.4, 2.9], head, role, 14), ...qfCt().flatMap((c, j): El2[] => {
    const x = x0 + 0.8 * j;
    return [{ k: 'bar', x, h: cl(c * f * s), w: 0.6, y0: QF_Y, role } as El2, txt([x, QF_Y - Math.sign(c || 1) * 0.35], `${j + 1}`, role === 'truth' ? 'truth' : 'fixed', 13)];
  })];
}
P.push(defineProbe<QfI, number>({
  id: 'dynamics.coriolis-centrifugal/speed-factor', concept: 'dynamics.coriolis-centrifugal', pattern: 'set-value', prompt: 'All joint speeds × k. Torque factor?', difficulty: 2,
  generate: (r) => ({ k: r.pick([2, 3, -1, -2, 0.5, 0]) }),
  scene: ({ k }) => {
    const pts = arm2(QF_Q[0], QF_Q[1], [-6.2, -1.4], 1.5);
    return scene2([-7.5, -3.6, 7.5, 3.6], armE(pts), ...rateCurl(pts[0]!, QF_RATE[0]!, 'accent', 'θ̇₁', 0.55), ...rateCurl(pts[1]!, QF_RATE[1]!, 'accent', 'θ̇₂', 0.55),
      seg([-2.6, QF_Y], [1.8, QF_Y], 'fixed', 1.2), ...qfBars(-2.0, 1, qfS(k), 'given', 'now: Cθ̇'), txt([-0.4, -3.1], 'bar = joint torque', 'fixed', 12),
      txt([4.6, 2.9], `every θ̇ × ${QF_LAB[String(k)]}`, 'accent', 21), txt([4.6, 2.2], 'same posture', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 5, display: 'slider' }),
  truth: ({ k }) => k * k,
  reveal: ({ k }) => [...qfBars(0.0, k * k, qfS(k), 'truth', 'after'), truthText([4.6, -1.6], `(${QF_LAB[String(k)]})² = ${n(k * k)}`, 22),
    truthText([4.6, -2.4], k === 0 ? 'still arm: none' : 'each bar × k²', 15)],
  hints: ({ k }) => [
    [box([4.6, 2.9], 4.6, 0.9)],
    [note([4.6, 1.4], 'terms: θ̇ᵢθ̇ⱼ', 16)],
    [note([4.6, 0.8], k === 0 ? 'all θ̇ = 0' : k < 0 ? 'signs pair up' : k > 1 ? `more than × ${n(k)}` : `less than × ${n(k)}`, 15)],
    [note([4.6, 0.2], `(${QF_LAB[String(k)]}θ̇ᵢ)(${QF_LAB[String(k)]}θ̇ⱼ)`, 16)],
  ],
  misconceptions: [
    { test: (p, { k }) => k !== 0 && Math.abs(p - Math.abs(k)) < 0.13 && Math.abs(k) !== 1, hint: () => [note([4.6, -0.6], 'two speeds multiply', 14)] },
    { test: (p, { k }) => k < 0 && p !== k * k && Math.abs(p) < 0.13, hint: () => [note([4.6, -0.6], 'minus times minus is plus', 14)] },
    { test: (p, { k }) => k === 0 && p > 0.1, hint: () => [note([4.6, -0.6], 'still arm: no Cθ̇', 14)] },
  ],
}));

// Shoulder spinning freely (no shoulder torque, flat table) while the elbow motor folds, opens or
// holds the forearm at a steady rate: the cross-rate (Coriolis) term speeds or slows the shoulder.
type FoldK = 'faster' | 'slower' | 'same';
type FoldM = 'fold' | 'open' | 'hold';
interface FoldI { q1: number; q2: number; w1: number; w2: number; mode: FoldM; kinds: FoldK[]; answer: number }
const foldAcc = ({ q1, q2, w1, w2 }: { q1: number; q2: number; w1: number; w2: number }) => {
  const p = { ...TL, g: 0 }, q = qr(q1, q2), C = twoLinkC(p, q, [w1, w2]), M = twoLinkM(p, q);
  return -(C[0]![0]! * w1 + C[0]![1]! * w2) / M[0]![0]!; // θ̈₂ held at 0 by the elbow motor, τ₁ = 0
};
const foldTruth = (i: { q1: number; q2: number; w1: number; w2: number }): FoldK => { const a = foldAcc(i); return Math.abs(a) < 1e-9 ? 'same' : a * i.w1 > 0 ? 'faster' : 'slower'; };
const FO_B: V2 = [-4.4, -0.9], FO_S = 1.7;
/** Distance (world units) from the shoulder to the forearm's centre. */
const foldR = (q2: number, s = FO_S) => { const p = arm2(0, q2, [0, 0], s); return lenP(mulP(addP(p[1]!, p[2]!), 0.5)); };
function foldCard(q1: number, q2: number, sgn1: number, k: FoldK): Scene2 {
  const pts = arm2(q1, q2, [-0.6, -0.5], 0.9), w = Math.sign(sgn1) * (k === 'faster' ? 3 : k === 'slower' ? 0.2 : 1.2);
  return scene2([-2.6, -2.2, 2.6, 2.0], armE(pts, 'given', { width: 8 }), ...rateCurl(pts[0]!, w, 'accent', undefined, 0.55),
    txt([0, -1.8], k === 'faster' ? 'spins faster' : k === 'slower' ? 'spins slower' : 'same speed', 'accent', 16));
}
P.push(defineProbe<FoldI, number>({
  id: 'dynamics.coriolis-centrifugal/fold-while-spinning', concept: 'dynamics.coriolis-centrifugal', pattern: 'pick-picture', prompt: 'Shoulder spins freely. What does the elbow do?', difficulty: 3,
  generate: (r) => {
    const q1 = r.pick([0, 20, 40]), q2 = r.pick([45, 90, 120]) * r.sign(), w1 = r.pick([2, -2]), mode = r.pick<FoldM>(['fold', 'open', 'hold']);
    const w2 = mode === 'hold' ? 0 : (mode === 'fold' ? 1 : -1) * Math.sign(q2) * r.pick([0.5, 1]);
    const correct = foldTruth({ q1, q2, w1, w2 });
    const { options, answer } = shuffled(r, correct, (['faster', 'slower', 'same'] as FoldK[]).filter((k) => k !== correct));
    return { q1, q2, w1, w2, mode, kinds: options, answer };
  },
  scene: (i) => {
    const pts = arm2(i.q1, i.q2, FO_B, FO_S);
    return scene2([-7.5, -3.6, 7.5, 3.6], armE(pts),
      ...rateCurl(pts[0]!, i.w1, 'accent', undefined, 0.75), txt(addP(FO_B, [-0.3, -1.0]), 'free, spinning', 'accent', 14),
      ...(i.mode === 'hold' ? [txt(addP(pts[1]!, [0.3, -0.75]), 'elbow locked', 'accent', 14)]
        : [...rateCurl(pts[1]!, i.w2, 'accent', undefined, 0.5), txt(addP(pts[1]!, [0.3, -0.85]), i.mode === 'fold' ? 'elbow folds' : 'elbow opens', 'accent', 14)]),
      txt([4.6, 2.6], 'flat table, no g', 'given', 15), txt([4.6, 1.9], 'shoulder torque = 0', 'given', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => foldCard(i.q1, i.q2, i.w1, k)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => {
    const t = foldTruth(i), q2b = i.q2 + (i.w2 * 0.6) / DEG;
    return [circ(FO_B, foldR(q2b), 'truth', { dash: true }), armE(arm2(i.q1 + (i.w1 * 0.3) / DEG, q2b, FO_B, FO_S), 'truth', { dash: true, opacity: 0.5 }),
      truthText([4.6, -2.6], t === 'faster' ? 'mass in: faster' : t === 'slower' ? 'mass out: slower' : 'radius fixed: same', 17)];
  },
  hints: (i) => {
    const pts = arm2(i.q1, i.q2, FO_B, FO_S), mid = mulP(addP(pts[1]!, pts[2]!), 0.5);
    return [
      [ring(mid, 0.4)],
      [{ k: 'circle', c: FO_B, r: foldR(i.q2), role: 'hint', dash: true }, note([4.6, 1.0], i.mode === 'fold' ? 'mass moves in' : i.mode === 'open' ? 'mass moves out' : 'radius stays', 15)],
      [note([4.6, 0.3], 'spin momentum kept', 15)],
      [note([4.6, -0.4], 'skater: arms in', 15)],
    ];
  },
  misconceptions: optMis<FoldI>(3, (i, k) => [note([4.6, -1.5], i.mode === 'hold' ? 'nothing moves in or out' : i.kinds[k] === 'same' ? 'moving mass changes the spin' : i.mode === 'fold' ? 'pulled in: spins faster' : 'pushed out: spins slower', 14)]),
}));

// ═════════════ dynamics.coriolis-matrix ═════════════
interface CijI { g: number[]; t: number[]; j: number }
const cijG = ({ g }: CijI) => [[g[0]!, g[1]!], [g[1]!, g[2]!]];
const cijTruth = (i: CijI) => { const G = cijG(i); return G[i.j - 1]![0]! * i.t[0]! + G[i.j - 1]![1]! * i.t[1]!; };
P.push(defineProbe<CijI, number>({
  id: 'dynamics.coriolis-matrix/entry', concept: 'dynamics.coriolis-matrix', pattern: 'set-value', prompt: 'Set the Coriolis matrix entry C₁ⱼ.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { g: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)], t: [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])], j: r.int(1, 2) };
      if (cijTruth(i) !== 0 && Math.abs(cijTruth(i)) <= 8) return i;
    }
  },
  scene: (i) => scene2([-7.5, -3.6, 7.5, 3.6],
    txt([-4.6, 3.0], 'Γ₁ⱼₖ', 'given', 20), txt([-6.6, 1.8], 'j = 1', 'fixed', 14), txt([-6.6, 1.0], 'j = 2', 'fixed', 14), txt([-5.1, 2.5], 'k = 1', 'fixed', 13), txt([-3.7, 2.5], 'k = 2', 'fixed', 13),
    ...tableW([-5.1, 1.8], cijG(i), 1.4, 0.8, 'given', 20),
    txt([-0.4, 3.0], 'θ̇ =', 'accent', 20), ...tableW([0.6, 1.8], [[i.t[0]!], [i.t[1]!]], 1, 0.8, 'accent', 20),
    txt([4.6, 2.2], 'C_ij = Σ_k Γ_ijk θ̇_k', 'given', 18),
    txt([4.6, 0.8], `C₁${sub(i.j)} = ?`, 'accent', 26)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 0, display: 'slider' }),
  truth: cijTruth,
  reveal: (i) => { const G = cijG(i); return [truthText([0, -2.4], `${n(G[i.j - 1]![0]!)}·${n(i.t[0]!)} + ${n(G[i.j - 1]![1]!)}·${n(i.t[1]!)} = ${cijTruth(i)}`, 22)]; },
  hints: (i) => {
    const G = cijG(i);
    return [
      [box([-4.4, 1.8 - (i.j - 1) * 0.8], 3.0, 0.75)],
      [note([0, -1.0], `row j = ${i.j} · θ̇`, 16)],
      [note([0, -1.7], cijTruth(i) > 0 ? 'positive' : 'negative', 16)],
      [note([0, -2.4], `${n(G[i.j - 1]![0]!)}·${n(i.t[0]!)} + …`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const G = cijG(i), o = 2 - i.j; return p === G[o]![0]! * i.t[0]! + G[o]![1]! * i.t[1]! && p !== cijTruth(i); }, hint: (i) => [note([0, -3.1], `use row j = ${i.j}`, 14)] },
    { test: (p, i) => { const G = cijG(i); return p === G[i.j - 1]![0]! * i.t[1]! + G[i.j - 1]![1]! * i.t[0]! && p !== cijTruth(i); }, hint: () => [note([0, -3.1], 'match k with θ̇_k', 14)] },
  ],
}));

// Several C give the same Cθ̇; the Christoffel one is Cᵢⱼ = Σₖ Γᵢⱼₖ θ̇ₖ.
interface PickCI { g1: number[]; g2: number[]; t: number[]; mats: number[][][]; answer: number }
P.push(defineProbe<PickCI, number>({
  id: 'dynamics.coriolis-matrix/pick-christoffel', concept: 'dynamics.coriolis-matrix', pattern: 'pick-picture', prompt: 'Same Cθ̇ for all. Which is Christoffel’s C?', difficulty: 3,
  generate: (r) => {
    const g1 = [r.int(-1, 2), r.int(-2, 2), r.int(-1, 1)], g2 = [r.int(-2, 1), r.int(-1, 2), r.int(-1, 1)], t = [r.pick([1, -1, 2]), r.pick([1, 2, -1])];
    const G = [[[g1[0]!, g1[1]!], [g1[1]!, g1[2]!]], [[g2[0]!, g2[1]!], [g2[1]!, g2[2]!]]];
    const C = [0, 1].map((a) => [0, 1].map((b) => G[a]![b]![0]! * t[0]! + G[a]![b]![1]! * t[1]!));
    const w = [t[1]!, -t[0]!], us = r.shuffle([[1, 0], [0, 1], [1, 1], [1, -1]]).slice(0, 2);
    const wrong = us.map((uu) => C.map((row, a) => row.map((x, b) => x + uu[a]! * w[b]!)));
    const { options, answer } = shuffled(r, C, wrong);
    return { g1, g2, t, mats: options, answer };
  },
  scene: (i) => {
    const C = i.mats[i.answer]!, Ct = C.map((row) => row[0]! * i.t[0]! + row[1]! * i.t[1]!);
    return scene2([-7.5, -3.6, 7.5, 3.6],
      txt([-5.6, 3.1], 'Γ₁ⱼₖ', 'given', 18), ...tableW([-6.2, 2.1], [[i.g1[0]!, i.g1[1]!], [i.g1[1]!, i.g1[2]!]], 1.2, 0.8, 'given', 18),
      txt([-1.9, 3.1], 'Γ₂ⱼₖ', 'given', 18), ...tableW([-2.5, 2.1], [[i.g2[0]!, i.g2[1]!], [i.g2[1]!, i.g2[2]!]], 1.2, 0.8, 'given', 18),
      txt([1.6, 3.1], 'θ̇', 'accent', 18), ...tableW([1.6, 2.1], [[i.t[0]!], [i.t[1]!]], 1, 0.8, 'accent', 18),
      txt([4.9, 3.1], 'Cθ̇ (all)', 'given', 16), ...tableW([4.9, 2.1], [[Ct[0]!], [Ct[1]!]], 1, 0.8, 'given', 18),
      txt([0, -0.6], 'rows i, columns j', 'fixed', 14));
  },
  widget: ({ mats }) => ({ k: 'choice', options: mats.map((M) => scene2([-2.2, -1.6, 2.2, 1.6], ...tableW([-0.6, 0.4], M, 1.2, 0.8, 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: (i) => {
    const G = [[[i.g1[0]!, i.g1[1]!], [i.g1[1]!, i.g1[2]!]], [[i.g2[0]!, i.g2[1]!], [i.g2[1]!, i.g2[2]!]]], pn = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
    const lines = [0, 1].flatMap((a) => [0, 1].map((b) => `C${sub(a + 1)}${sub(b + 1)} = ${n(G[a]![b]![0]!)}·${pn(i.t[0]!)} + ${pn(G[a]![b]![1]!)}·${pn(i.t[1]!)} = ${n(G[a]![b]![0]! * i.t[0]! + G[a]![b]![1]! * i.t[1]!)}`));
    return [...lines.map((l, k) => truthText([3.9, -0.9 - 0.55 * k], l, 15)), truthText([3.9, -3.15], `${LET[i.answer]}: Cᵢⱼ = Σ Γᵢⱼₖ θ̇ₖ`, 16)];
  },
  hints: (i) => [
    [box([-5.6, 1.7], 2.6, 1.8), box([-1.9, 1.7], 2.6, 1.8)],
    [note([-3.9, -1.3], 'build C from Γ', 15)],
    [note([-3.9, -2.0], `C₁₁ = Γ₁₁₁θ̇₁ + Γ₁₁₂θ̇₂`, 15)],
    [note([-3.9, -2.7], `C₁₁ = ${n(i.g1[0]! * i.t[0]! + i.g1[1]! * i.t[1]!)}`, 16)],
  ],
  misconceptions: [{ test: (p, i) => p !== i.answer, hint: () => [note([-3.9, -3.3], 'check each entry against Γ', 14)] }],
}));

// ═════════════ dynamics.gravity-torque ═════════════
// Shoulder gravity torque ∂V/∂θ₁ as the arm sweeps from straight down to straight up.
interface GtI { q2: number }
const GT_X0 = -1.5, GT_K = 0.13, GT_C: V2 = [-4.6, 0];
const gtX = (deg: number) => GT_X0 + (deg + 90) / 22.5;
const gtN = (q2: number, deg: number) => twoLinkN(TL, qr(deg, q2))[0]!;
const gtXs = xsOf(GT_X0, GT_X0 + 8, 33);
const gtTruth = ({ q2 }: GtI) => gtXs.map((x) => cl(GT_K * gtN(q2, (x - GT_X0) * 22.5 - 90)));
P.push(defineProbe<GtI, number[]>({
  id: 'dynamics.gravity-torque/shoulder-sweep', concept: 'dynamics.gravity-torque', pattern: 'sketch-curve', prompt: 'Sketch the shoulder’s gravity torque over the sweep.', difficulty: 3,
  generate: (r) => ({ q2: r.pick([0, 0, 45, -45, 90]) }),
  scene: ({ q2 }) => scene2([-7.5, -3.7, 7.5, 3.7],
    armE(arm2(-90, q2, GT_C, 1.1), 'fixed', { opacity: 0.35 }), armE(arm2(90, q2, GT_C, 1.1), 'fixed', { opacity: 0.35 }),
    armE(arm2(0, q2, GT_C, 1.1)), ...curl(GT_C, 0.7, -80, 80, 'accent'),
    txt([GT_C[0] - 0.3, -3.3], `−90° → 90°, elbow ${q2}°`, 'given', 13), arr([-7.0, 2.8], [-7.0, 1.7], 'accent', 'g', 2.5),
    ...axes(GT_X0, GT_X0 + 8, 0, -3.0, 3.0, 'θ₁', 'τ_g'),
    ...[-90, -45, 45, 90].flatMap((d) => xTick(gtX(d), 0, `${d}°`)), seg([gtX(0), -0.1], [gtX(0), 0.1], 'fixed', 1.5),
    ...yTick(GT_X0, GT_K * 20, '20'), ...yTick(GT_X0, -GT_K * 20, '−20'),
    pt([gtX(0), cl(GT_K * gtN(q2, 0))], 'accent', 7, 'level')),
  widget: () => ({ k: 'sketch', from: GT_X0, to: GT_X0 + 8, samples: 33, yMin: -3, yMax: 3 }),
  truth: gtTruth,
  reveal: ({ q2 }) => [plot((x) => GT_K * gtN(q2, (x - GT_X0) * 22.5 - 90), GT_X0, GT_X0 + 8, 'truth', 3), truthText([2.5, 3.4], 'weight × lever', 16)],
  hints: ({ q2 }) => {
    const ds = Array.from({ length: 37 }, (_, k) => -90 + k * 5), top = ds.reduce((b, d) => (gtN(q2, d) > gtN(q2, b) ? d : b), 0);
    return [
      [ring(GT_C, 0.5)],
      [note([2.5, 3.4], 'weight × lever', 16)],
      [seg([GT_X0, GT_K * gtN(q2, top)], [GT_X0 + 8, GT_K * gtN(q2, top)], 'hint', 1.5, { dash: true }), mark([gtX(top), cl(GT_K * gtN(q2, top))], 'most level')],
      [mark([gtX(-90), cl(GT_K * gtN(q2, -90))]), mark([gtX(90), cl(GT_K * gtN(q2, 90))])],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, gtXs.map((x) => GT_K * gtN(i.q2, 0) * ((x - GT_X0) / 8))) < 0.72, hint: () => [note([2.5, -3.3], 'upright: the lever shrinks', 14)] },
  ],
}));

// Pick the posture with zero gravity torque at the elbow (forearm vertical).
interface EzI { q: number[][]; answer: number }
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
P.push(defineProbe<EzI, number>({
  id: 'dynamics.gravity-torque/elbow-zero', concept: 'dynamics.gravity-torque', pattern: 'pick-picture', prompt: 'Which posture needs no elbow torque against gravity?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q1 = r.pick([-45, -20, 0, 20, 45]), up = r.pick([90, -90]);
      const right = [q1, wrapD(up - q1)];
      const pool = [[90, r.pick([-60, -30, 30, 60])], [r.pick([-30, 30]), wrapD(-r.pick([-30, 30]))], [r.pick([-60, 0, 30]), r.pick([45, -45, 120])], [-90, r.pick([45, -45, 60])], [r.pick([10, 40]), r.pick([-120, -60])]];
      const wrong = r.shuffle(pool).filter((q) => Math.abs(Math.cos((q[0]! + q[1]!) * DEG)) > 0.25 && Math.abs(q[1]!) > 1).slice(0, 3);
      if (wrong.length < 3) continue;
      const { options, answer } = shuffled(r, right, wrong);
      return { q: options, answer };
    }
  },
  scene: () => scene2([-7, -3.6, 7, 3.6],
    armE(arm2(20, 60, [-4.2, -1.2], 1.4)), arr([-6.4, 2.8], [-6.4, 1.6], 'accent', 'g', 2.5), circ(arm2(20, 60, [-4.2, -1.2], 1.4)[1]!, 0.35, 'accent'),
    txt([3.0, 1.0], 'elbow holds forearm', 'given', 16), txt([3.0, 0.2], 'which needs τ₂ = 0?', 'accent', 16)),
  widget: ({ q }) => ({ k: 'choice', options: q.map(([a, b]) => armCard(a!, b!, [arr([-2.5, 2.5], [-2.5, 1.7], 'accent', undefined, 2)], 1.2)) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [truthText([3.0, -1.6], `${LET[answer]}: forearm vertical`, 18)],
  hints: () => [
    [ring(arm2(20, 60, [-4.2, -1.2], 1.4)[1]!, 0.6)],
    [note([3.0, -0.6], 'only forearm counts', 14)],
    [note([3.0, -1.3], 'its lever arm', 15)],
    [seg(addP(arm2(20, 60, [-4.2, -1.2], 1.4)[1]!, [0, -1.6]), addP(arm2(20, 60, [-4.2, -1.2], 1.4)[1]!, [0, 1.6]), 'hint', 1.5, { dash: true }), note([3.0, -2.0], 'lever 0: up/down', 14)],
  ],
  misconceptions: optMis<EzI>(4, (i, k) => [note([3.0, -2.8], Math.abs(Math.cos(i.q[k]![0]! * DEG)) < 0.01 ? 'upper arm doesn’t load elbow' : 'forearm vertical: zero lever', 14)]),
}));

// SCARA on the floor or on a wall: which joints feel gravity?
interface ScI { wall: boolean; q1: number; q2: number }
const scLocal = ({ q1, q2 }: ScI) => {
  const h = 1.2, p0: V3 = [0, 0, 0], p1: V3 = [0, 0, h], a = q1 * DEG, b = (q1 + q2) * DEG;
  const p2: V3 = [1.3 * Math.cos(a), 1.3 * Math.sin(a), h], p3: V3 = [p2[0] + 1.1 * Math.cos(b), p2[1] + 1.1 * Math.sin(b), h], p4: V3 = [p3[0], p3[1], h - 0.8];
  return [p0, p1, p2, p3, p4];
};
const scW = (wall: boolean, p: V3): V3 => (wall ? [p[0], p[2], -p[1] + 1.2] : p);
/** Quill midpoint: the slide (joint 4) runs from the wrist P5[3] down to the tool P5[4]. */
const scQuill = (P5: readonly V3[]): V3 => sc3(ad3(P5[3]!, P5[4]!), 0.5);
/** Joint labels in the book's order: 1, 2, 3 turn about parallel axes, 4 is the slide; the tool sits on axis 3. */
const scLabels = (P5: readonly V3[]): El3[] => [t3(ad3(P5[1]!, [0.15, 0.15, 0.25]), '1'), t3(ad3(P5[2]!, [0.15, 0.15, 0.25]), '2'), t3(ad3(P5[3]!, [0.2, 0.2, 0.25]), '3'),
  t3(ad3(scQuill(P5), [0.35, 0.35, 0]), '4 (slide)'), { k: 'sphere3', c: P5[4]!, r: 0.1, role: 'given', opacity: 1 }];
function scJointCard(k: number): Scene2 {
  const slide = k === 3;
  return scene2([-2, -1.4, 2, 1.4], ...(slide ? [arr([0, 0], [0, 0.9], 'accent', undefined, 2.5), arr([0, 0], [0, -0.9], 'accent', undefined, 2.5)] : curl([0, 0.1], 0.6, 200, 520, 'accent')), txt([0, -1.1], `joint ${k + 1}`, 'given', 16), txt([1.3, 0.9], slide ? 'slide' : 'turn', 'fixed', 13));
}
P.push(defineProbe<ScI, number[]>({
  id: 'dynamics.gravity-torque/scara-gravity', concept: 'dynamics.gravity-torque', pattern: 'pick-picture', prompt: 'Pick every joint that feels gravity.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { wall: r() < 0.45, q1: r.pick([-30, 0, 20, 40]), q2: r.pick([-60, -30, 30, 60]) };
      if (Math.abs(Math.cos(i.q1 * DEG)) > 0.4 && Math.abs(Math.cos((i.q1 + i.q2) * DEG)) > 0.3) return i;
    }
  },
  scene: (i) => {
    const P5 = scLocal(i).map((p) => scW(i.wall, p)), ax = scW(i.wall, [0, 0, 1]), axd: V3 = i.wall ? [0, 1, 0] : [0, 0, 1];
    void ax;
    return scene3([
      i.wall ? { k: 'plane3', point: [1, 0, 0.6], normal: [0, 1, 0], size: 4.5, role: 'fixed', opacity: 0.25 } : { k: 'floor', size: 5, step: 0.5 },
      { k: 'arm3', joints: P5, width: 0.07 },
      ...[P5[0]!, P5[2]!, P5[3]!].map((p): El3 => ({ k: 'axis3', point: p, dir: axd, length: 2.2, role: 'accent' })),
      ...scLabels(P5),
      { k: 'arrow3', from: [-1.2, -1.2, 2.4], to: [-1.2, -1.2, 1.6], role: 'accent', label: 'g' },
      t3([-1.2, -1.2, 2.7], i.wall ? 'wall mount' : 'floor mount', 'given'),
    ], { distance: 8.5, target: [0.8, 0.4, 0.8], yaw: -1.0, pitch: 0.35 });
  },
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3].map(scJointCard) }),
  truth: ({ wall }) => (wall ? [0, 1] : [3]),
  reveal: (i) => {
    const P5 = scLocal(i).map((p) => scW(i.wall, p));
    return [...(i.wall ? [P5[1]!, P5[2]!] : [scQuill(P5)]).map((p): El3 => ({ k: 'sphere3', c: p, r: 0.25, role: 'truth', opacity: 0.5 })),
      t3([-1.2, -1.2, 3.4], i.wall ? 'joints 1, 2 lift' : 'only slide lifts', 'truth')];
  },
  hints: (i) => {
    const P5 = scLocal(i).map((p) => scW(i.wall, p));
    return [
      [ring3([-1.2, -1.2, 2.0], 0.3)],
      [note3([-1.2, -1.2, 3.1], 'lifts the mass?')],
      [nudge3(ad3(P5[3]!, i.wall ? [0, 0.5, 0] : [0, 0, 0.5]), ad3(P5[3]!, i.wall ? [0, 1.4, 0] : [0, 0, 1.4]), 'slide axis')],
      [note3(ad3(P5[2]!, [0, 0, 0.7]), i.wall ? 'level axis: lifts' : 'upright: no lift')],
    ];
  },
  misconceptions: [
    { test: (p, i) => !i.wall && p.includes(0), hint: () => [note3([-1.2, -1.2, 3.4], 'upright axis: turning lifts nothing')] },
    { test: (p, i) => i.wall && p.includes(3), hint: () => [note3([-1.2, -1.2, 3.4], 'the slide is level now')] },
    { test: (p, i) => i.wall && p.includes(2), hint: () => [note3([-1.2, -1.2, 3.4], 'tool sits on axis 3')] },
    { test: (p, i) => !i.wall && !p.includes(3), hint: () => [note3([-1.2, -1.2, 3.4], 'the slide lifts the tool')] },
  ],
}));

// ═════════════ dynamics.joint-friction-and-loads ═════════════
// A joint coasts with viscous friction: I θ̈ = −β θ̇, so θ̇ decays exponentially (time constant I/β).
interface CoastI { I: number; b: number; w0: number }
const CO_X0 = -1, CO_B = -2.8, CO_K = 1.5;
const coX = (t: number) => CO_X0 + 2 * t;
const coXs = xsOf(CO_X0, CO_X0 + 8, 25);
const coW = (i: CoastI, t: number) => i.w0 * Math.exp((-i.b * t) / i.I);
const coTruth = (i: CoastI) => coXs.map((x) => cl(CO_B + CO_K * coW(i, (x - CO_X0) / 2)));
P.push(defineProbe<CoastI, number[]>({
  id: 'dynamics.joint-friction-and-loads/coast-down', concept: 'dynamics.joint-friction-and-loads', pattern: 'sketch-curve', prompt: 'Motor off. Sketch the joint speed.', difficulty: 2,
  generate: (r) => {
    for (;;) { const i = { I: r.pick([1, 2]), b: r.pick([0.5, 1, 2]), w0: r.pick([2, 3]) }; if (i.I / i.b <= 2) return i; }
  },
  scene: (i) => scene2([-7.5, -3.6, 7.5, 3.6],
    circ([-4.8, 0.2], 1.3, 'given', { fill: true }), seg([-4.8, 0.2], [-3.6, 0.7], 'given', 2.5), circ([-4.8, 0.2], 0.25, 'fixed', { fill: true }),
    ...rateCurl([-4.8, 0.2], 1.5, 'accent', `θ̇₀ = ${i.w0}`, 1.7),
    txt([-4.8, -1.8], `I = ${i.I}, β = ${n(i.b)}`, 'given', 16), txt([-4.8, -2.5], 'friction −βθ̇', 'given', 14),
    ...axes(CO_X0, CO_X0 + 8, CO_B, CO_B, 2.6, 't', 'θ̇'),
    ...[1, 2, 3, 4].flatMap((t) => xTick(coX(t), CO_B, `${t} s`)),
    ...[1, 2, 3].flatMap((v) => yTick(CO_X0, CO_B + CO_K * v, `${v}`)),
    pt([CO_X0, CO_B + CO_K * i.w0], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: CO_X0, to: CO_X0 + 8, samples: 25, yMin: -2.8, yMax: 2.2 }),
  truth: coTruth,
  // RMS alone lets a straight chord through when I/β = 2; also require the bend: at t = 1 s (sample 6) the curve must sit near the truth.
  judge: (p, i) => { const t = coTruth(i), e = rms(p, t); return { ok: e <= 0.45 && Math.abs(p[6]! - t[6]!) <= 0.4, err: e }; },
  reveal: (i) => [plot((x) => CO_B + CO_K * coW(i, (x - CO_X0) / 2), CO_X0, CO_X0 + 8, 'truth', 3), truthText([3, 3.1], 'θ̇₀ e^(−βt/I)', 17)],
  hints: (i) => {
    const tc = i.I / i.b;
    return [
      [ring([CO_X0, CO_B + CO_K * i.w0], 0.4)],
      [note([3, 3.1], 'ever gentler slowing', 14)],
      [seg([coX(tc), CO_B], [coX(tc), CO_B + CO_K * i.w0 * 0.37], 'hint', 1.5, { dash: true }), mark([coX(tc), cl(CO_B + CO_K * i.w0 * 0.37)], '37% at I/β')],
      [seg([CO_X0, CO_B + CO_K * i.w0], [coX(tc), CO_B], 'hint', 1.5, { dash: true }), note([coX(tc) + 1.2, CO_B + 0.4], 'start slope', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, coXs.map(() => CO_B + CO_K * i.w0)) < 0.45, hint: () => [note([3, 2.5], 'friction always drains speed', 14)] },
    { test: (p, i) => rms(p, coXs.map((x) => CO_B + CO_K * Math.max(0, i.w0 * (1 - ((x - CO_X0) / 2) * i.b / i.I)))) < 0.45 && rms(p, coTruth(i)) > 0.45, hint: () => [note([3, 2.5], 'slower spin, weaker friction', 14)] },
  ],
}));

// A weight hangs at the tip: each joint must supply W × (horizontal lever) to hold it.
interface TipI { E: V2; T: V2; W: number; j: number }
const tipTau = ({ E, T, W, j }: TipI) => W * (T[0] - (j === 1 ? 0 : E[0]));
P.push(defineProbe<TipI, number>({
  id: 'dynamics.joint-friction-and-loads/tip-weight', concept: 'dynamics.joint-friction-and-loads', pattern: 'set-value', prompt: 'Torque this joint must supply to hold?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const E: V2 = [r.int(-1, 3), r.int(1, 2)], T: V2 = [E[0] + r.int(-3, 3), E[1] + r.int(-2, 1)], W = r.pick([1, 2, 3]), j = r.int(1, 2);
      const l1 = lenP(E), l2 = dst(E, T), i = { E, T, W, j }, dx = T[0] - (j === 1 ? 0 : E[0]);
      if (l1 >= 1.4 && l1 <= 3.6 && l2 >= 1.4 && l2 <= 3.2 && Math.abs(dx) >= 1 && Math.abs(tipTau(i)) <= 12 && T[1] >= -1.6 && Math.abs(T[0]) <= 5 && Math.abs(T[0]) >= 1.5) return i;
    }
  },
  scene: (i) => {
    const J: V2 = i.j === 1 ? [0, 0] : i.E;
    return scene2([-7, -3.6, 7, 3.6], gridL(1), armE([[0, 0], i.E, i.T]), circ(J, 0.38, 'accent'),
      seg(i.T, [i.T[0], i.T[1] - 0.8], 'given', 1.5), rect(i.T[0] - 0.35, i.T[1] - 1.5, i.T[0] + 0.35, i.T[1] - 0.8, 'given'),
      arr([i.T[0] + 0.6, i.T[1] - 0.9], [i.T[0] + 0.6, i.T[1] - 0.9 - 0.4 * i.W], 'accent', `W = ${i.W}`, 3),
      txt([-5.4, 3.1], `joint ${i.j}: τ = ?`, 'accent', 18), txt([-5.4, 2.4], 'τ > 0 is ↺', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: tipTau,
  reveal: (i) => {
    const J: V2 = i.j === 1 ? [0, 0] : i.E;
    return [{ k: 'interval', a: Math.min(J[0], i.T[0]), b: Math.max(J[0], i.T[0]), y: J[1] - 0.5, role: 'truth' }, ...rateCurl(J, Math.sign(tipTau(i)) * 1.5, 'truth', undefined, 0.75),
      truthText([5.0, 3.1], `τ = ${n(tipTau(i))}`, 22), truthText([5.0, 0.4], `${i.W} × ${n(Math.abs(i.T[0] - J[0]))} ${tipTau(i) > 0 ? '↺' : '↻'}`, 16)];
  },
  hints: (i) => {
    const J: V2 = i.j === 1 ? [0, 0] : i.E, dx = i.T[0] - J[0];
    return [
      [ring(J, 0.5), ring(i.T, 0.4)],
      [seg([i.T[0], -3.5], [i.T[0], 3.5], 'hint', 1.5, { dash: true }), note([5.0, 2.4], 'weight’s line', 14)],
      [seg([J[0], J[1] - 0.5], [i.T[0], J[1] - 0.5], 'hint', 3), note([(J[0] + i.T[0]) / 2, J[1] - 0.95], 'lever', 13)],
      [note([5.0, 1.7], dx > 0 ? 'weight turns it ↻' : 'weight turns it ↺', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -tipTau(i), hint: () => [note([5.0, 1.0], 'push back against the weight', 14)] },
    { test: (p, i) => { const J: V2 = i.j === 1 ? [0, 0] : i.E; return p !== tipTau(i) && Math.abs(Math.abs(p) - Math.round(i.W * dst(J, i.T))) < 0.5; }, hint: () => [note([5.0, 1.0], 'use the horizontal lever only', 14)] },
  ],
}));

// ═════════════ dynamics.manipulator-equation ═════════════
// Released from rest, horizontal, τ = 0: sketch the shoulder angle for 1 s.
interface RelI { q2: number }
const relCache = new Map<number, { t: number; x: number[] }[]>();
const relSim = (q2: number) => {
  let s = relCache.get(q2);
  if (!s) { s = simulate((_t, x) => { const a = twoLinkAccel(TL, [x[0]!, x[1]!], [x[2]!, x[3]!], [0, 0]); return [x[2]!, x[3]!, a[0]!, a[1]!]; }, [0, q2 * DEG, 0, 0], 1, 0.01); relCache.set(q2, s); }
  return s;
};
const RL_X0 = -1.5, RL_K = 1 / 50;
const rlX = (t: number) => RL_X0 + 8 * t;
const rlTh = (q2: number, t: number) => simAt(relSim(q2), t, 0) / DEG;
const rlXs = xsOf(RL_X0, RL_X0 + 8, 25);
const rlTruth = ({ q2 }: RelI) => rlXs.map((x) => cl(RL_K * rlTh(q2, (x - RL_X0) / 8)));
P.push(defineProbe<RelI, number[]>({
  id: 'dynamics.manipulator-equation/release', concept: 'dynamics.manipulator-equation', pattern: 'sketch-curve', prompt: 'Released from rest. Sketch θ₁ for 1 s.', difficulty: 4,
  generate: (r) => ({ q2: r.pick([0, 30, -30, 60, -60]) }),
  scene: ({ q2 }) => {
    const C: V2 = [-5.2, 1.4];
    return scene2([-7.5, -3.9, 7.5, 3.3],
      armE(arm2(0, q2, C, 1.0)), seg([C[0] - 1, C[1]], [C[0] + 2.4, C[1]], 'fixed', 1, { dash: true }), arr([-7.0, 2.9], [-7.0, 1.9], 'accent', 'g', 2.5),
      txt([C[0] + 0.6, -0.4], 'τ = 0, at rest', 'given', 14), txt([C[0] + 0.6, -1.0], 'elbow free', 'given', 14),
      ...axes(RL_X0, RL_X0 + 8, 0, -3.8, 0.8, 't', 'θ₁'),
      ...[0.25, 0.5, 0.75, 1].flatMap((t) => xTick(rlX(t), 0, `${t}`)),
      ...yTick(RL_X0, -90 * RL_K, '−90°'), ...yTick(RL_X0, -180 * RL_K, '−180°'),
      seg([RL_X0, -90 * RL_K], [RL_X0 + 8, -90 * RL_K], 'fixed', 0.8, { dash: true, opacity: 0.5 }));
  },
  widget: () => ({ k: 'sketch', from: RL_X0, to: RL_X0 + 8, samples: 25, yMin: -3.8, yMax: 0.5 }),
  truth: rlTruth,
  judge: sketchJudge(rlTruth, () => 0.3),
  reveal: ({ q2 }) => [plot((x) => RL_K * rlTh(q2, (x - RL_X0) / 8), RL_X0, RL_X0 + 8, 'truth', 3), truthText([2.5, -3.5], 'θ̈ = M⁻¹(τ − Cθ̇ − N)', 15)],
  hints: ({ q2 }) => [
    [ring([RL_X0, 0], 0.4)],
    [note([2.5, 0.9], 'rest: flat start', 15)],
    [seg([RL_X0, 0], [rlX(1), RL_K * rlTh(q2, 1)], 'hint', 1.5, { dash: true }), mark([rlX(1), cl(RL_K * rlTh(q2, 1))], `${n(Math.round(rlTh(q2, 1)))}° at 1 s`),
      nudge([rlX(0.3), RL_K * rlTh(q2, 1) * 0.3], [rlX(0.3), RL_K * rlTh(q2, 0.3)]), note([rlX(0.3) + 0.4, 0.45], 'slow start: above', 13)],
    [mark([rlX(0.5), cl(RL_K * rlTh(q2, 0.5))], '0.5 s')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, rlXs.map((x) => (RL_K * rlTh(i.q2, 1) * (x - RL_X0)) / 8)) < 0.3 && rms(p, rlTruth(i)) > 0.3, hint: () => [note([2.5, -2.9], 'at rest first: speeds up', 14)] },
  ],
}));

// τ = N (gravity compensation only): the arm keeps whatever motion it had.
type GcK = 'stays' | 'falls' | 'rises' | 'coasts';
interface GcI { q1: number; q2: number; moving: boolean; qd: number[]; kinds: GcK[]; answer: number }
function gcGhosts(i: { q1: number; q2: number; qd: number[] }, k: GcK): V2[][] {
  if (k === 'stays') return [];
  const g = k === 'falls' ? 10 : k === 'rises' ? -10 : 0, p = { ...TL, g }, qd = k === 'coasts' ? i.qd : [0, 0];
  const s = simulate((_t, x) => { const a = twoLinkAccel(p, [x[0]!, x[1]!], [x[2]!, x[3]!], [0, 0]); return [x[2]!, x[3]!, a[0]!, a[1]!]; }, [i.q1 * DEG, i.q2 * DEG, qd[0]!, qd[1]!], 0.5, 0.02);
  return [0.25, 0.5].map((t) => arm2(simAt(s, t, 0) / DEG, simAt(s, t, 1) / DEG, [0, 0], 1.2));
}
P.push(defineProbe<GcI, number>({
  id: 'dynamics.manipulator-equation/gravity-cancelled', concept: 'dynamics.manipulator-equation', pattern: 'pick-picture', prompt: 'Motors supply exactly τ = N. What happens?', difficulty: 3,
  generate: (r) => {
    const moving = r() < 0.5, q1 = r.pick([-20, 0, 20, 40]), q2 = r.pick([45, 70, -45]), qd = moving ? [r.pick([1.5, -1.5]), r.pick([0, 1, -1])] : [0, 0];
    const correct: GcK = moving ? 'coasts' : 'stays', pool: GcK[] = moving ? ['stays', 'falls', 'rises'] : ['falls', 'rises'];
    const { options, answer } = shuffled(r, correct, pool);
    return { q1, q2, moving, qd, kinds: options, answer };
  },
  scene: (i) => {
    const pts = arm2(i.q1, i.q2, [-4.2, -0.8], 1.6);
    return scene2([-7.5, -3.6, 7.5, 3.6], armE(pts), arr([-6.8, 2.9], [-6.8, 1.8], 'accent', 'g', 2.5),
      ...(i.moving ? [...rateCurl(pts[0]!, i.qd[0]!, 'accent', 'moving', 0.6), ...rateCurl(pts[1]!, i.qd[1]!, 'accent', undefined, 0.5)] : [txt(addP(pts[0]!, [0, -0.9]), 'starts still', 'given', 15)]),
      txt([3.6, 2.4], 'τ = N(θ, θ̇)', 'accent', 22), txt([3.6, 1.5], 'no friction', 'fixed', 13));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => armCard(i.q1, i.q2, [
    ...gcGhosts(i, k).map((g, j) => armE(g, 'fixed', { opacity: 0.45 - 0.15 * j, width: 8 })),
    txt([0, -2.3], k === 'stays' ? 'stays put' : k === 'falls' ? 'droops down' : k === 'rises' ? 'lifts up' : 'keeps moving', 'accent', 15),
  ], 1.2)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText([3.6, -1.6], i.moving ? 'Mθ̈ + Cθ̇ = 0' : 'θ̈ = 0: stays', 18)],
  hints: (i) => [
    [box([3.6, 2.4], 4.2, 0.9)],
    [note([3.6, 0.6], 'N cancels gravity', 15)],
    [note([3.6, 0.0], 'left: Mθ̈ + Cθ̇ = 0', 15)],
    [note([3.6, -0.6], i.moving ? 'as if weightless' : 'still stays still', 14)],
  ],
  misconceptions: optMis<GcI>(4, (i, k) => [note([3.6, -2.4], i.kinds[k] === 'falls' ? 'gravity is fully cancelled' : i.kinds[k] === 'rises' ? 'nothing pushes it up' : i.kinds[k] === 'stays' ? 'no force stops it either' : 'from rest it stays', 14)]),
}));

// Put the four terms of the robot equation in order.
const EQ_TILES = ['M(θ)θ̈', 'C(θ,θ̇)θ̇', 'N(θ,θ̇)', 'τ'];
interface EqI { shown: number[]; q: number[] }
P.push(defineProbe<EqI, number[]>({
  id: 'dynamics.manipulator-equation/term-order', concept: 'dynamics.manipulator-equation', pattern: 'order-steps', prompt: 'Put the robot equation in order.', difficulty: 1,
  // Slots read "τ = _ + _ + _": the motor torque stands alone on one side, the three terms that add on the other.
  generate: (r) => { let shown = scramble(r, 4); while (shown[0] === 3) shown = scramble(r, 4); return { shown, q: [r.pick([10, 30]), r.pick([50, -50])] }; },
  scene: ({ q }) => {
    const pts = arm2(q[0]!, q[1]!, [3.0, -2.2], 1.6);
    return scene2([-7.5, -3.6, 7.5, 3.6],
      ...[0, 1, 2, 3].flatMap((k): El2[] => [rect(-6.8 + k * 2.4, 1.6, -5.2 + k * 2.4, 2.8, 'fixed', false, 1.5, { dash: true }), txt([-6.0 + k * 2.4, 2.2], `${k + 1}`, 'fixed', 16)]),
      txt([-4.8, 2.2], '=', 'given', 24), txt([-2.4, 2.2], '+', 'given', 24), txt([0.0, 2.2], '+', 'given', 24),
      armE(pts), ...rateCurl(pts[0]!, 1, 'accent', 'motor', 0.6), arr([6.6, 0.6], [6.6, -0.5], 'accent', 'g', 2.5));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => EQ_TILES[k]!) }),
  truth: ({ shown }) => [3, 0, 1, 2].map((k) => shown.indexOf(k)),
  // The three terms after "=" add, so any order of them is the same equation; only τ alone on its side matters.
  judge: (p, i) => { const ok = p[0] === i.shown.indexOf(3) && new Set(p.slice(1)).size === 3; return { ok, err: ok ? 0 : 1 }; },
  reveal: () => [3, 0, 1, 2].map((k, s) => truthText([-6.0 + s * 2.4, 0.9], EQ_TILES[k]!, 16)),
  hints: () => [
    [box([-5.4, 2.2], 3.0, 1.5)],
    [note([-3.5, -2.0], 'τ alone, one side', 14)],
    [note([-3.5, -2.6], 'sum: any order', 14)],
    [note([-6.0, 0.9], 'motor torque', 15)],
  ],
  misconceptions: [{ test: (p, i) => p[0] !== i.shown.indexOf(3), hint: () => [note([-3.5, -3.2], 'the motor torque stands alone', 14)] }],
}));

// Which terms of Mθ̈ + Cθ̇ + N = τ are nonzero? Each term needs its own cause: θ̈, θ̇, gravity, motors.
type WtS = 'held' | 'coast' | 'start' | 'fall';
interface WtI { st: WtS; q1: number; q2: number; s: number }
const WT_B: V2 = [-4.4, -1.0];
function wtTerms(i: WtI) {
  const g = i.st === 'held' || i.st === 'fall' ? 10 : 0, p = { ...TL, g }, q = qr(i.q1, i.q2);
  const qd = i.st === 'coast' ? [1.5 * i.s, 1] : i.st === 'fall' ? [i.s, -1] : [0, 0];
  const C = twoLinkC(p, q, qd), Cq = C.map((r) => r[0]! * qd[0]! + r[1]! * qd[1]!), N = twoLinkN(p, q);
  const tau = i.st === 'held' ? N : i.st === 'coast' ? Cq : i.st === 'start' ? [2 * i.s, 0] : [0, 0];
  const acc = twoLinkAccel(p, q, qd, tau), M = twoLinkM(p, q), Ma = M.map((r) => r[0]! * acc[0]! + r[1]! * acc[1]!);
  const nz = (v: readonly number[]) => Math.hypot(...v) > 1e-6;
  return { qd, g, on: [nz(Ma), nz(Cq), nz(N), nz(tau)] };
}
const WT_TXT: Record<WtS, [string, string]> = { held: ['held still', 'motors on'], coast: ['steady joint rates', 'motors on'], start: ['at rest, starting', 'shoulder motor on'], fall: ['moving, falling', 'motors off'] };
P.push(defineProbe<WtI, number[]>({
  id: 'dynamics.manipulator-equation/which-terms', concept: 'dynamics.manipulator-equation', pattern: 'pick-picture', prompt: 'Pick every term that is not zero.', difficulty: 2,
  generate: (r) => ({ st: r.pick<WtS>(['held', 'coast', 'start', 'fall']), q1: r.pick([-20, 0, 20]), q2: r.pick([45, 70, -45]), s: r.sign() }),
  scene: (i) => {
    const pts = arm2(i.q1, i.q2, WT_B, 1.6), { qd, g } = wtTerms(i);
    return scene2([-7.5, -3.6, 7.5, 3.6], armE(pts),
      g ? arr([-6.9, 2.9], [-6.9, 1.8], 'accent', 'g', 2.5) : txt([-4.4, -2.9], 'flat table, no g', 'given', 14),
      ...(qd[0] ? [...rateCurl(pts[0]!, qd[0]!, 'accent', undefined, 0.6), ...rateCurl(pts[1]!, qd[1]!, 'accent', undefined, 0.5)] : []),
      ...(i.st === 'start' ? [...curl(pts[0]!, 0.9, i.s > 0 ? 20 : 160, i.s > 0 ? 160 : 20, 'accent', undefined, 2), txt(addP(pts[0]!, [0, 1.35]), 'push', 'accent', 14)] : []),
      txt([-4.0, 3.1], WT_TXT[i.st][0], 'given', 16), txt([-4.0, 2.45], WT_TXT[i.st][1], 'given', 15),
      txt([3.6, 2.6], 'Mθ̈ + Cθ̇ + N = τ', 'given', 22));
  },
  widget: () => ({ k: 'pick', options: ['M(θ)θ̈', 'C(θ,θ̇)θ̇', 'N(θ)', 'τ'].map((t) => scene2([-2, -1.3, 2, 1.3], txt([0, 0], t, 'given', 26))) }),
  truth: (i) => wtTerms(i).on.flatMap((on, k) => (on ? [k] : [])),
  reveal: (i) => { const on = wtTerms(i).on, t = ['Mθ̈', 'Cθ̇', 'N']; return [truthText([3.6, -1.6], `${t.map((x, k) => (on[k] ? x : '0')).join(' + ')} = ${on[3] ? 'τ' : '0'}`, 22)]; },
  hints: (i) => {
    const { qd, g, on } = wtTerms(i);
    return [
      [box([-4.0, 2.8], 4.2, 1.5)],
      [note([3.6, 1.6], `θ̇ ${qd[0] ? '≠' : '='} 0, g ${g ? '≠' : '='} 0`, 15)],
      [note([3.6, 1.0], `θ̈ ${on[0] ? '≠' : '='} 0`, 15)],
      [note([3.6, 0.4], 'Cθ̇ needs θ̇', 14), note([3.6, -0.2], 'N needs g', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.includes(1) && !wtTerms(i).on[1], hint: () => [note([3.6, -2.6], 'still joints: Cθ̇ = 0', 14)] },
    { test: (p, i) => p.includes(2) && !wtTerms(i).on[2], hint: () => [note([3.6, -2.6], 'no gravity: N = 0', 14)] },
    { test: (p, i) => p.includes(0) && !wtTerms(i).on[0], hint: (i) => [note([3.6, -2.6], i.st === 'coast' ? 'steady rates: θ̈ = 0' : 'held still: θ̈ = 0', 14)] },
    { test: (p, i) => i.st === 'coast' && !p.includes(3), hint: () => [note([3.6, -2.6], 'steady turning still needs τ', 14)] },
    { test: (p, i) => i.st === 'fall' && p.includes(3), hint: () => [note([3.6, -2.6], 'motors off: τ = 0', 14)] },
    { test: (p, i) => i.st === 'fall' && !p.includes(0), hint: () => [note([3.6, -2.6], 'falling arm speeds up', 14)] },
  ],
}));

// Same shoulder push, different posture: θ̈ = M⁻¹τ. The elbow is free, so the push also swings the
// forearm (through M₁₂), and how hard the shoulder accelerates depends on the posture.
interface TpI { q2: number; s: number }
const TP_O: V2 = [3.6, 0], TP_K = 0.7, TP_B: V2 = [-5.4, -0.6];
const tpM = ({ q2 }: TpI) => twoLinkM(TL, [0, q2 * DEG]).map((r) => r.map((x) => Math.round(x * 100) / 100));
const tpAcc = (i: TpI): V2 => { const M = tpM(i), D = M[0]![0]! * M[1]![1]! - M[0]![1]! * M[1]![0]!; return [cl((M[1]![1]! * i.s) / D), cl((-M[1]![0]! * i.s) / D)]; };
const tpW = (a: readonly number[]): V2 => clP(addP(TP_O, [a[0]! * TP_K, a[1]! * TP_K]));
const TP_START: V2 = [-1.5, 1.5];
P.push(defineProbe<TpI, V2>({
  id: 'dynamics.manipulator-equation/same-push', concept: 'dynamics.manipulator-equation', pattern: 'place-vector', prompt: 'Push the shoulder only. Draw both joint accelerations.', difficulty: 3,
  generate: (r) => ({ q2: r.pick([0, 60, 90, 120]) * r.sign(), s: r.sign() }),
  scene: (i) => {
    const pts = arm2(0, i.q2, TP_B, 1.6), M = tpM(i);
    return scene2([-7.5, -3.7, 7.5, 3.7], armE(pts), circ(pts[1]!, 0.3, 'accent'), txt(addP(pts[1]!, [0.2, 0.6]), 'elbow free', 'accent', 13),
      ...rateCurl(pts[0]!, i.s * 1.5, 'accent', `τ₁ = ${i.s}`, 0.6),
      txt([-5.4, -3.2], 'flat, at rest', 'given', 14),
      txt([-6.6, 2.75], 'M =', 'given', 18), ...tableW([-5.3, 3.1], M, 1.3, 0.7, 'given', 17),
      ...[-2, -1, 1, 2].map((k) => seg(addP(TP_O, [k * TP_K, -3.4]), addP(TP_O, [k * TP_K, 3.4]), 'fixed', 0.8, { opacity: 0.35 })),
      ...[-4, -3, -2, -1, 1, 2, 3, 4].map((k) => seg(addP(TP_O, [-2.2, k * TP_K]), addP(TP_O, [2.2, k * TP_K]), 'fixed', 0.8, { opacity: 0.35 })),
      arr(addP(TP_O, [-2.3, 0]), addP(TP_O, [2.5, 0]), 'fixed', undefined, 1.5), txt(addP(TP_O, [2.6, -0.4]), 'θ̈₁', 'fixed', 15),
      arr(addP(TP_O, [0, -3.5]), addP(TP_O, [0, 3.5]), 'fixed', undefined, 1.5), txt(addP(TP_O, [0.5, 3.4]), 'θ̈₂', 'fixed', 15),
      ...[-4, -2, 2, 4].map((k) => txt(addP(TP_O, [-0.35, k * TP_K]), `${k}`, 'fixed', 11)), ...[-2, 2].map((k) => txt(addP(TP_O, [k * TP_K, -0.35]), `${k}`, 'fixed', 11)));
  },
  widget: () => ({ k: 'vector', from: TP_O, start: tpW(TP_START), snap: 0.1 }),
  truth: (i) => tpW(tpAcc(i)),
  judge: (p, i) => { const e = dst(p, tpW(tpAcc(i))) / TP_K; return { ok: e <= 0.35, err: e }; },
  reveal: (i) => {
    const a = tpAcc(i), pts = arm2(0, i.q2, TP_B, 1.6);
    return [truthArrow(TP_O, tpW(a), `(${n(a[0])}, ${n(a[1])})`), ...rateCurl(pts[0]!, a[0], 'truth', 'θ̈₁', 1.0), ...rateCurl(pts[1]!, a[1], 'truth', 'θ̈₂', 0.75)];
  },
  hints: (i) => {
    const M = tpM(i), D = M[0]![0]! * M[1]![1]! - M[0]![1]! ** 2;
    return [
      [box([-4.65, 2.75], 3.4, 1.6)],
      [note([-1.2, 2.9], 'θ̈ = M⁻¹τ', 16)],
      [note([-1.2, 2.3], `det = ${n(D, 3)}`, 15)],
      [note([-1.2, 1.7], `(${n(M[1]![1]!)}, −${n(M[1]![0]!)})·${i.s}/det`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, tpW([i.s / tpM(i)[0]![0]!, 0])) / TP_K < 0.35, hint: () => [note([-1.2, -3.2], 'free elbow moves too', 14)] },
    { test: (p, i) => dst(p, tpW([tpM(i)[0]![0]! * i.s, tpM(i)[1]![0]! * i.s])) / TP_K < 0.35, hint: () => [note([-1.2, -3.2], 'invert M: θ̈ = M⁻¹τ', 14)] },
    { test: (p, i) => { const a = tpAcc(i); return dst(p, tpW([a[0], -a[1]])) / TP_K < 0.35; }, hint: () => [note([-1.2, -3.2], 'the forearm swings back', 14)] },
  ],
}));

// ═════════════ dynamics.inertia-positive-definite ═════════════
// Spin the joints at unit speed in direction φ: T = ½θ̇ᵀMθ̇ wobbles with φ but never reaches zero.
interface KeI { q2: number }
const KE_X0 = -1, KE_W = 8, KE_B = -2.8, KE_K = 1.1;
const keM = (q2: number): number[][] => twoLinkM(TL, [0, q2 * DEG]).map((r) => r.map((x) => cl(Math.round(3 * x * 100) / 100)));
const keT = (M: number[][], phi: number) => { const c = Math.cos(phi * DEG), s = Math.sin(phi * DEG); return 0.5 * (M[0]![0]! * c * c + 2 * M[0]![1]! * c * s + M[1]![1]! * s * s); };
const keX = (phi: number) => KE_X0 + (KE_W * phi) / 360;
const keXs = xsOf(KE_X0, KE_X0 + KE_W, 25);
const keTruth = ({ q2 }: KeI) => { const M = keM(q2); return keXs.map((x) => cl(KE_B + KE_K * keT(M, ((x - KE_X0) / KE_W) * 360))); };
P.push(defineProbe<KeI, number[]>({
  id: 'dynamics.inertia-positive-definite/energy-by-direction', concept: 'dynamics.inertia-positive-definite', pattern: 'sketch-curve', prompt: 'Unit joint speed, direction φ. Sketch T.', difficulty: 3,
  generate: (r) => ({ q2: r.pick([0, 60, 90, 120]) }),
  scene: ({ q2 }) => {
    const M = keM(q2), base: V2 = [-6.4, -1.2];
    return scene2([-7.5, -3.7, 7.5, 3.7],
      txt([-7.0, 2.25], 'M =', 'given', 18), ...tableW([-5.6, 2.6], M, 1.25, 0.7, 'given', 17),
      armE(arm2(15, q2, base, 0.9)), txt([-4.6, -2.3], `θ₂ = ${q2}°`, 'given', 14),
      txt([-4.6, -3.1], 'θ̇ = (cos φ, sin φ)', 'fixed', 14),
      ...axes(KE_X0, KE_X0 + KE_W, KE_B, KE_B, 2.7, 'φ', 'T'),
      ...[90, 180, 270, 360].flatMap((a) => xTick(keX(a), KE_B, `${a}°`)),
      ...[1, 2, 3, 4].flatMap((v) => yTick(KE_X0, KE_B + KE_K * v, `${v}`)));
  },
  widget: () => ({ k: 'sketch', from: KE_X0, to: KE_X0 + KE_W, samples: 25, yMin: -3.3, yMax: 2.7 }),
  truth: keTruth,
  judge: sketchJudge(keTruth, () => 0.4),
  reveal: ({ q2 }) => { const M = keM(q2); return [plot((x) => KE_B + KE_K * keT(M, ((x - KE_X0) / KE_W) * 360), KE_X0, KE_X0 + KE_W, 'truth', 3, {}, 72), truthText([4.2, 3.2], 'T = ½θ̇ᵀMθ̇ > 0', 17)]; },
  hints: ({ q2 }) => {
    const M = keM(q2);
    return [
      [box([-5.0, 2.25], 2.9, 1.5)],
      [note([4.2, 3.2], 'never reaches zero', 14)],
      [mark([keX(0), KE_B + KE_K * keT(M, 0)], 'φ = 0'), mark([keX(90), KE_B + KE_K * keT(M, 90)], '90°')],
      [mark([keX(45), KE_B + KE_K * keT(M, 45)], '45°'), note([keX(180), KE_B + KE_K * keT(M, 0) + 0.5], 'repeats at 180°', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.min(...p) < KE_B + 0.08, hint: () => [note([4.2, 2.5], 'any motion: T > 0', 14)] },
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.3, hint: () => [note([4.2, 2.5], 'direction changes T', 14)] },
  ],
}));

// Only one of the four matrices can be an inertia matrix: symmetric with positive energy for every θ̇.
type PdK = 'spd' | 'asym' | 'indef' | 'negdiag';
interface PdI { mats: number[][][]; kinds: PdK[]; answer: number }
const pdQ = (M: number[][], x: number, y: number) => M[0]![0]! * x * x + (M[0]![1]! + M[1]![0]!) * x * y + M[1]![1]! * y * y;
void pdQ;
P.push(defineProbe<PdI, number>({
  id: 'dynamics.inertia-positive-definite/which-is-m', concept: 'dynamics.inertia-positive-definite', pattern: 'pick-picture', prompt: 'Which could be an arm’s M(θ)?', difficulty: 2,
  generate: (r) => {
    const a = r.pick([3, 4, 5, 6]), d = r.pick([1, 2]), b = r.pick([1, -1]) * (a * d > 4 ? r.pick([1, 2]) : 1);
    const make = (k: PdK): number[][] => {
      if (k === 'spd') return [[a, b], [b, d]];
      if (k === 'asym') return [[a, b], [b + (b > 0 ? 2 : -2), d]];
      if (k === 'indef') { const c = Math.ceil(Math.sqrt(a * d)) + 1; return [[a - 1, c * Math.sign(b)], [c * Math.sign(b), d]]; }
      return [[a, b], [b, -d]];
    };
    const { options, answer } = shuffled<PdK>(r, 'spd', ['asym', 'indef', 'negdiag']);
    return { mats: options.map(make), kinds: options, answer };
  },
  scene: () => {
    const pts = arm2(30, 60, [-5.8, 0.4], 1.2);
    return scene2([-7.5, -3.7, 7.5, 3.7], armE(pts), ...rateCurl(pts[0]!, 1, 'accent', 'θ̇₁', 0.55), ...rateCurl(pts[1]!, -1, 'accent', 'θ̇₂', 0.45),
      txt([3.2, 2.8], 'T = ½θ̇ᵀMθ̇', 'given', 24), txt([3.2, 2.1], 'for any θ̇', 'fixed', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.mats.map((M) => scene2([-2, -1.4, 2, 1.4], ...tableW([-0.6, 0.35], M, 1.2, 0.7, 'given', 20))) }),
  truth: ({ answer }) => answer,
  // Reveal: under each card's letter, the curve of joint speeds with T = const (from M's symmetric part):
  // a closed ellipse only for the real inertia matrix; elsewhere an arrow marks a θ̇ with T < 0.
  reveal: (i) => i.mats.flatMap((M, c): El2[] => {
    const C: V2 = [-5.4 + 3.6 * c, -2.5], S01 = (M[0]![1]! + M[1]![0]!) / 2, q = (f: number) => M[0]![0]! * Math.cos(f) ** 2 + 2 * S01 * Math.cos(f) * Math.sin(f) + M[1]![1]! * Math.sin(f) ** 2;
    const fs = Array.from({ length: 121 }, (_, k) => (k * 2 * PI) / 120), qs = fs.map(q), spd = i.kinds[c] === 'spd', role: Role = spd ? 'truth' : 'fixed';
    const c0 = spd ? 0.85 * Math.sqrt(Math.min(...qs)) : 0.45 * Math.sqrt(Math.max(...qs.map(Math.abs)));
    const runs: V2[][] = []; let cur: V2[] = [];
    fs.forEach((f, k) => { const rr = qs[k]! > 0 ? c0 / Math.sqrt(qs[k]!) : Infinity; if (rr <= 0.95) cur.push(addP(C, [rr * Math.cos(f), rr * Math.sin(f)])); else { if (cur.length > 1) runs.push(cur); cur = []; } });
    if (cur.length > 1) runs.push(cur);
    const fMin = fs[qs.indexOf(Math.min(...qs))]!, out: El2[] = [rect(C[0] - 1.2, C[1] - 1.05, C[0] + 1.2, C[1] + 1.05, 'fixed', false, 1, { opacity: 0.5 }), txt([C[0] - 1.0, C[1] + 1.3], LET[c]!, role, 14),
      ...runs.map((r) => poly(r, role, 2.5))];
    if (Math.min(...qs) < 0) out.push(arr(C, addP(C, mulP(u(fMin / DEG), 0.9)), 'given', 'T < 0', 2));
    if (i.kinds[c] === 'asym') out.push(txt([C[0], C[1] - 0.75], 'M ≠ Mᵀ', 'given', 14));
    return out;
  }),
  hints: () => [
    [box([3.2, 2.8], 4.2, 0.9)],
    [note([3.2, 1.4], 'T must stay positive', 14)],
    [note([3.2, 0.8], 'symmetric, diagonal > 0', 14)],
    [note([3.2, 0.2], 'then check det', 14)],
  ],
  misconceptions: optMis<PdI>(4, (i, k) => [note([3.2, -0.5], i.kinds[k] === 'asym' ? 'M is always symmetric' : i.kinds[k] === 'indef' ? 'det < 0: some θ̇ gives T < 0' : 'one joint alone: T < 0', 14)]),
}));

// ═════════════ dynamics.skew-property ═════════════
// Ṁ − 2C is skew: the diagonal is zero and mirrored entries are negatives.
interface SkI { S: number[][]; hide: [number, number] }
P.push(defineProbe<SkI, number>({
  id: 'dynamics.skew-property/missing-entry', concept: 'dynamics.skew-property', pattern: 'set-value', prompt: 'Fill the missing entry of Ṁ − 2C.', difficulty: 2,
  generate: (r) => {
    const v = () => r.int(1, 6) * r.sign(), a = v(), b = v(), c = v();
    const S = [[0, a, b], [-a, 0, c], [-b, -c, 0]].map((row) => row.map((x) => x + 0));
    const diag = r() < 0.25, i = r.int(0, 2);
    const hide: [number, number] = diag ? [i, i] : (() => { const off: [number, number][] = [[0, 1], [0, 2], [1, 2], [1, 0], [2, 0], [2, 1]]; return r.pick(off); })();
    return { S, hide };
  },
  scene: ({ S, hide }) => {
    const rows = S.map((row, i) => row.map((x, j) => (i === hide[0] && j === hide[1] ? '?' : x)));
    return scene2([-7, -3.6, 7, 3.6], txt([-4.6, 0.7], 'Ṁ − 2C =', 'given', 24), ...tableW([-2.0, 1.4], rows, 1.5, 0.9, 'given', 22),
      txt([4.4, 1.0], 'Christoffel C', 'fixed', 15), txt([4.4, 0.3], 'any posture', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 8, display: 'slider' }),
  truth: ({ S, hide }) => S[hide[0]]![hide[1]]!,
  reveal: ({ S, hide }) => [truthText(cellAt([-2.0, 1.4], hide[0], hide[1], 1.5, 0.9), n(S[hide[0]]![hide[1]]!), 24)],
  hints: ({ hide }) => {
    const at = cellAt([-2.0, 1.4], hide[0], hide[1], 1.5, 0.9), mir = cellAt([-2.0, 1.4], hide[1], hide[0], 1.5, 0.9);
    return [
      [ring(at, 0.45)],
      [note([0.9, -1.6], 'Sᵀ = −S', 16)],
      [ring(mir, 0.45), seg([-2.3, 1.7], [1.3, -0.4], 'hint', 1.2, { dash: true })],
      [note([0.9, -2.4], hide[0] === hide[1] ? 'diagonal: S = −S' : 'mirror, flip sign', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { S, hide }) => hide[0] !== hide[1] && p === S[hide[1]]![hide[0]]!, hint: () => [note([0.9, -3.1], 'skew flips the sign', 14)] },
    { test: (p, { hide }) => hide[0] === hide[1] && p !== 0, hint: () => [note([0.9, -3.1], 'skew diagonal is zero', 14)] },
  ],
}));

// A skew matrix turns θ̇ by a right angle, so θ̇ · (Ṁ − 2C)θ̇ = 0.
interface SvI { s: number; w: V2 }
const svT = ({ s, w }: SvI): V2 => [cl(s * w[1]), cl(-s * w[0])];
P.push(defineProbe<SvI, V2>({
  id: 'dynamics.skew-property/skew-times-rate', concept: 'dynamics.skew-property', pattern: 'place-vector', prompt: 'Draw (Ṁ − 2C)θ̇.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const s = r.pick([1, 1.5, 2]) * r.sign(), w: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const L = lenP(w) * Math.abs(s);
      if (lenP(w) >= 1 && L >= 1.4 && L <= 3.2 && w[0] !== 0) return { s, w };
    }
  },
  scene: ({ s, w }) => scene2([-7, -3.6, 7, 3.6], gridL(1), arr([0, 0], w, 'given', 'θ̇', 3),
    txt([-5.6, 3.0], 'Ṁ − 2C =', 'given', 18), ...tableW([-5.9, 2.2], [[0, s], [-s, 0]], 1.2, 0.7, 'given', 17)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, 0.5], snap: 0.25 }),
  truth: svT,
  tolerance: 0.3,
  reveal: (i) => [truthArrow([0, 0], svT(i), '(Ṁ − 2C)θ̇'), truthText([4.8, 3.0], 'θ̇ · Sθ̇ = 0', 18)],
  hints: (i) => [
    [ring(i.w, 0.4)],
    [note([4.8, 3.0], 'output ⟂ θ̇', 15)],
    [{ k: 'circle', c: [0, 0], r: lenP(svT(i)), role: 'hint', dash: true }],
    [mark([svT(i)[0], 0], `x = ${n(svT(i)[0])}`)],
  ],
  misconceptions: [
    { test: (p, i) => dst(p, mulP(svT(i), -1)) < 0.4, hint: () => [note([4.8, 2.3], 'recheck the sign of s', 14)] },
    { test: (p, i) => Math.abs(p[0] * i.w[1] - p[1] * i.w[0]) < 0.3 * lenP(i.w) && lenP(p) > 0.3, hint: () => [note([4.8, 2.3], 'skew: output ⟂ input', 14)] },
  ],
}));

// ═════════════ dynamics.passivity ═════════════
// A frictionless arm swings with τ = 0: T and V trade places but H = T + V stays flat.
interface FsI { q2: number; off: number }
const FS_X0 = -1.5, FS_SX = 5, FS_TE = 1.6, FS_K = 0.15;
const fsCache = new Map<number, { t: number; x: number[] }[]>();
const fsSim = (q2: number) => {
  let s = fsCache.get(q2);
  if (!s) { s = simulate((_t, x) => { const a = twoLinkAccel(TL, [x[0]!, x[1]!], [x[2]!, x[3]!], [0, 0]); return [x[2]!, x[3]!, a[0]!, a[1]!]; }, [0, q2 * DEG, 0, 0], FS_TE, 0.005); fsCache.set(q2, s); }
  return s;
};
const fsE = ({ q2, off }: FsI, t: number) => { const s = fsSim(q2), e = twoLinkEnergy(TL, [simAt(s, t, 0), simAt(s, t, 1)], [simAt(s, t, 2), simAt(s, t, 3)]); return { T: e.T, V: e.V + off }; };
const fsXs = xsOf(FS_X0, FS_X0 + FS_SX * FS_TE, 25);
const fsTruth = (i: FsI) => fsXs.map((x) => { const e = fsE(i, (x - FS_X0) / FS_SX); return cl(FS_K * (e.T + e.V)); });
P.push(defineProbe<FsI, number[]>({
  id: 'dynamics.passivity/free-swing', concept: 'dynamics.passivity', pattern: 'sketch-curve', prompt: 'No torque. Sketch the total energy.', difficulty: 2,
  generate: (r) => { const q2 = r.pick([0, 30, -30, 60]), V0 = twoLinkEnergy(TL, [0, q2 * DEG], [0, 0]).V; return { q2, off: cl(r.pick([1.2, 1.6, 2.0]) / FS_K - V0) }; },
  scene: (i) => {
    const C: V2 = [-5.6, 1.6], X1 = FS_X0 + FS_SX * FS_TE;
    return scene2([-7.5, -3.7, 7.5, 3.7],
      armE(arm2(0, i.q2, C, 0.8)), arr([-7.1, 3.2], [-7.1, 2.3], 'accent', 'g', 2.5), txt([-5.4, 0.2], 'released, τ = 0', 'given', 14), txt([-5.4, -0.5], 'no friction', 'fixed', 14),
      ...axes(FS_X0, X1, 0, -3.4, 3.0, 't', 'E'),
      ...[0.5, 1, 1.5].flatMap((t) => xTick(FS_X0 + FS_SX * t, 0, `${t} s`)),
      plot((x) => FS_K * fsE(i, (x - FS_X0) / FS_SX).T, FS_X0, X1, 'given', 2.5, {}, 64),
      plot((x) => FS_K * fsE(i, (x - FS_X0) / FS_SX).V, FS_X0, X1, 'fixed', 2.5, { dash: true }, 64),
      txt([X1 + 0.3, FS_K * fsE(i, FS_TE).T + 0.3], 'T', 'given', 16), txt([X1 + 0.3, FS_K * fsE(i, FS_TE).V - 0.3], 'V', 'fixed', 16));
  },
  widget: () => ({ k: 'sketch', from: FS_X0, to: FS_X0 + FS_SX * FS_TE, samples: 25, yMin: -3.4, yMax: 3.4 }),
  truth: fsTruth,
  judge: sketchJudge(fsTruth, () => 0.3),
  reveal: (i) => [plot((x) => fsTruth(i)[0]!, FS_X0, FS_X0 + FS_SX * FS_TE, 'truth', 3), truthText([3.5, 3.3], 'Ḣ = θ̇ · τ = 0', 17)],
  hints: (i) => {
    const e0 = fsE(i, 0), em = fsE(i, 0.8), xm = FS_X0 + FS_SX * 0.8;
    return [
      [ring([FS_X0, FS_K * e0.V], 0.4)],
      [note([3.5, 3.3], 'no τ, no friction', 14)],
      [mark([xm, FS_K * em.T], 'T'), mark([xm, FS_K * em.V], 'V'), note([xm + 1.4, -2.9], 'add them', 13)],
      [mark([FS_X0, FS_K * (e0.T + e0.V)], 'H at 0')],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, fsXs.map((x) => FS_K * fsE(i, (x - FS_X0) / FS_SX).V)) < 0.3 || rms(p, fsXs.map((x) => FS_K * fsE(i, (x - FS_X0) / FS_SX).T)) < 0.3, hint: () => [note([3.5, 2.6], 'H is T plus V', 14)] },
    { test: (p, i) => p[p.length - 1]! < fsTruth(i)[0]! - 0.6, hint: () => [note([3.5, 2.6], 'nothing drains the energy', 14)] },
  ],
}));

// Torque and joint speed are held in steps: H changes at rate θ̇τ, so it is piecewise linear.
interface PwI { tau: number[]; w: number[]; H0: number }
const PW_X0 = -5, PW_SX = 2.75, PW_HB = -3.0, PW_HK = 0.75;
// θ̇ cannot jump (that would need an infinite torque), so it ramps over PW_R s into each new level.
const PW_R = 0.15;
const pwW = (i: PwI, t: number) => { const k = Math.min(3, Math.max(0, Math.floor(t))), x = t - k; return k > 0 && x < PW_R ? i.w[k - 1]! + ((i.w[k]! - i.w[k - 1]!) * x) / PW_R : i.w[k]!; };
/** H(t) = H₀ + ∫ τ θ̇ dt, exactly for the ramped θ̇. */
const pwH = (i: PwI, t: number) => {
  let h = i.H0;
  for (let k = 0; k < 4; k++) {
    const x = Math.max(0, Math.min(1, t - k)), tau = i.tau[k]!, w = i.w[k]!;
    if (k === 0) { h += tau * w * x; continue; }
    const r = Math.min(x, PW_R), w0 = i.w[k - 1]!;
    h += tau * (w0 * r + ((w - w0) * r * r) / (2 * PW_R)) + tau * w * Math.max(0, x - PW_R);
  }
  return h;
};
const pwHslope = (i: PwI, t: number) => { let h = i.H0; for (let k = 0; k < 4; k++) h += i.tau[k]! * Math.max(0, Math.min(1, t - k)); return h; };
const pwXs = xsOf(PW_X0, PW_X0 + 4 * PW_SX, 25);
const pwTruth = (i: PwI) => pwXs.map((x) => cl(PW_HB + PW_HK * pwH(i, (x - PW_X0) / PW_SX)));
const stepPlot = (vals: number[], y0: number, k: number, role: Role): El2 => poly(vals.flatMap((v, j): V2[] => [[PW_X0 + j * PW_SX, y0 + k * v], [PW_X0 + (j + 1) * PW_SX, y0 + k * v]]), role, 2.5);
P.push(defineProbe<PwI, number[]>({
  id: 'dynamics.passivity/pumped-energy', concept: 'dynamics.passivity', pattern: 'sketch-curve', prompt: 'Sketch the arm’s energy H.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const tau = [0, 0, 0, 0].map(() => r.pick([-1, 1, 2])), w = [0, 0, 0, 0].map(() => r.pick([-1, 0, 1])), H0 = r.pick([1, 2]);
      const i = { tau, w, H0 }, hs = xsOf(0, 4, 81).map((t) => pwH(i, t));
      const pos = tau.filter((t, k) => t * w[k]! > 0).length, negs = tau.filter((t, k) => t * w[k]! < 0).length;
      if (Math.min(...hs) >= 0 && Math.max(...hs) <= 4 && pos >= 1 && negs + w.filter((x) => x === 0).length >= 1 && tau.some((t, k) => t !== t * w[k]!)) return i;
    }
  },
  scene: (i) => scene2([-7.5, -3.7, 7.5, 3.7],
    txt([-6.4, 2.5], 'τ', 'accent', 20), seg([PW_X0, 2.5], [PW_X0 + 4 * PW_SX, 2.5], 'fixed', 1, { dash: true, opacity: 0.5 }), stepPlot(i.tau, 2.5, 0.3, 'accent'),
    ...i.tau.map((v, j) => txt([PW_X0 + (j + 0.5) * PW_SX, 2.5 + 0.3 * v + 0.35], n(v), 'accent', 13)),
    txt([-6.4, 1.0], 'θ̇', 'given', 20), seg([PW_X0, 1.0], [PW_X0 + 4 * PW_SX, 1.0], 'fixed', 1, { dash: true, opacity: 0.5 }),
    poly(xsOf(0, 4, 161).map((t): V2 => [PW_X0 + t * PW_SX, 1.0 + 0.4 * pwW(i, Math.min(t, 3.999))]), 'given', 2.5),
    ...i.w.map((v, j) => txt([PW_X0 + (j + 0.55) * PW_SX, 1.0 + 0.4 * v - 0.35], n(v), 'given', 13)),
    ...axes(PW_X0, PW_X0 + 4 * PW_SX, PW_HB, PW_HB, 0.2, 't', 'H'),
    ...[1, 2, 3, 4].flatMap((t) => xTick(PW_X0 + t * PW_SX, PW_HB, `${t} s`)),
    ...[1, 2, 3, 4].flatMap((v) => yTick(PW_X0, PW_HB + PW_HK * v, `${v}`)),
    pt([PW_X0, PW_HB + PW_HK * i.H0], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: PW_X0, to: PW_X0 + 4 * PW_SX, samples: 25, yMin: -3.1, yMax: 0.1 }),
  truth: pwTruth,
  judge: sketchJudge(pwTruth, () => 0.25),
  reveal: (i) => [poly(xsOf(0, 4, 161).map((t): V2 => [PW_X0 + t * PW_SX, PW_HB + PW_HK * pwH(i, t)]), 'truth', 3), truthText([5.4, -0.4], 'Ḣ = θ̇τ', 18)],
  hints: (i) => [
    [box([PW_X0 + 0.5 * PW_SX, 1.75], PW_SX, 2.5)],
    [note([5.4, -0.4], 'slope = θ̇ × τ', 15)],
    [mark([PW_X0 + 2 * PW_SX, PW_HB + PW_HK * pwH(i, 2)], 'H at 2 s')],
    [seg([PW_X0, PW_HB + PW_HK * i.H0], [PW_X0 + PW_SX, PW_HB + PW_HK * pwH(i, 1)], 'hint', 2, { dash: true })],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, pwXs.map((x) => PW_HB + PW_HK * pwHslope(i, (x - PW_X0) / PW_SX))) < 0.25, hint: () => [note([5.4, -1.1], 'power is θ̇τ, not τ', 14)] },
  ],
}));

// Constant torques and speeds for 2 s: the energy change is 2 · (τ₁θ̇₁ + τ₂θ̇₂).
interface DhI { tau: number[]; w: number[] }
const dhT = ({ tau, w }: DhI) => 2 * (tau[0]! * w[0]! + tau[1]! * w[1]!);
const dhPts = () => arm2(25, 70, [-3.6, -2.2], 1.8);
P.push(defineProbe<DhI, number>({
  id: 'dynamics.passivity/energy-change', concept: 'dynamics.passivity', pattern: 'set-value', prompt: 'Change in H after 2 s?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const tau = [r.int(-3, 3), r.int(-3, 3)], w = [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])], i = { tau, w };
      if (tau[0] !== 0 && tau[1] !== 0 && dhT(i) !== 0 && Math.abs(dhT(i)) <= 12 && tau[0]! * w[0]! * tau[1]! * w[1]! < 0) return i;
    }
  },
  scene: ({ tau, w }) => {
    const pts = dhPts();
    return scene2([-7.5, -3.7, 7.5, 3.7], armE(pts),
      ...rateCurl(pts[0]!, w[0]!, 'given', undefined, 0.7), ...rateCurl(pts[1]!, w[1]!, 'given', undefined, 0.6),
      ...rateCurl(pts[0]!, tau[0]!, 'accent', undefined, 1.15), ...rateCurl(pts[1]!, tau[1]!, 'accent', undefined, 1.0),
      txt(addP(pts[0]!, [-2.4, 0.4]), `τ₁ = ${n(tau[0]!)}`, 'accent', 17), txt(addP(pts[0]!, [-2.4, -0.3]), `θ̇₁ = ${n(w[0]!)}`, 'given', 17),
      txt(addP(pts[1]!, [2.0, 0.4]), `τ₂ = ${n(tau[1]!)}`, 'accent', 17), txt(addP(pts[1]!, [2.0, -0.3]), `θ̇₂ = ${n(w[1]!)}`, 'given', 17),
      txt([4.4, 3.2], 'held for 2 s', 'given', 16), txt([4.4, 2.6], 'no friction', 'fixed', 14), txt([4.4, 2.0], 'outer curls: τ', 'fixed', 12));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: dhT,
  reveal: (i) => {
    const a = 2 * i.tau[0]! * i.w[0]!, b = 2 * i.tau[1]! * i.w[1]!, B = -2.0, K = 0.11;
    return [seg([3.0, B], [6.2, B], 'fixed', 1.2),
      rect(3.3, B, 3.9, B + K * a, 'given', true, 1.5), rect(4.2, B + K * a, 4.8, B + K * (a + b), 'given', true, 1.5), rect(5.1, B, 5.7, B + K * (a + b), 'truth', true, 2),
      txt([3.6, B + K * a + (a > 0 ? 0.3 : -0.3)], `${a > 0 ? '+' : ''}${n(a)}`, 'given', 13), txt([4.5, B + K * (a + b) + (b > 0 ? 0.3 : -0.3)], `${b > 0 ? '+' : ''}${n(b)}`, 'given', 13),
      truthText([5.4, -3.4], `ΔH = ${n(dhT(i))}`, 17)];
  },
  hints: ({ tau, w }) => {
    const pts = dhPts(), agree = tau[0]! * w[0]! > 0 ? 0 : 1, opp = 1 - agree;
    return [
      [ring(addP(pts[0]!, [-2.4, 0.05]), 0.75), ring(addP(pts[1]!, [2.0, 0.05]), 0.75)],
      [note([4.4, 1.2], 'power = θ̇ · τ', 15)],
      [ring(pts[agree]!, 0.4), note(addP(pts[agree]!, [0.5, -0.6]), '+', 22), note([4.4, 0.6], 'same way: adds', 14)],
      [ring(pts[opp]!, 0.4), note(addP(pts[opp]!, [0.5, -0.6]), '−', 22), note([4.4, 0.0], `joint 1: ${n(tau[0]! * w[0]!)} per s`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === dhT(i) / 2, hint: () => [note([4.4, -0.6], 'that is per second', 14)] },
    { test: (p, i) => Math.abs(p) === 2 * (Math.abs(i.tau[0]! * i.w[0]!) + Math.abs(i.tau[1]! * i.w[1]!)), hint: () => [note([4.4, -0.6], 'opposed τ and θ̇ subtract', 14)] },
  ],
}));

// ═════════════ dynamics.three-link-arm ═════════════
// Elbow arm: base turns about the vertical, shoulder and elbow lift in the arm's plane.
interface ElbI { q1: number; q2: number; q3: number }
const elbPts = ({ q1, q2, q3 }: ElbI): V3[] => {
  const a = q1 * DEG, e: V3 = [Math.cos(a), Math.sin(a), 0], h = 1.1, l = 1.2;
  const p1: V3 = [0, 0, h], p2 = ad3(p1, ad3(sc3(e, l * Math.cos(q2 * DEG)), [0, 0, l * Math.sin(q2 * DEG)]));
  const p3 = ad3(p2, ad3(sc3(e, l * Math.cos((q2 + q3) * DEG)), [0, 0, l * Math.sin((q2 + q3) * DEG)]));
  return [[0, 0, 0], p1, p2, p3];
};
const elbScene = (i: ElbI, extra: El3[] = []) => {
  const J = elbPts(i), side: V3 = [-Math.sin(i.q1 * DEG), Math.cos(i.q1 * DEG), 0];
  return scene3([
    { k: 'floor', size: 5, step: 0.5 }, { k: 'arm3', joints: J, width: 0.07 },
    { k: 'axis3', point: J[0]!, dir: [0, 0, 1], length: 3.2, role: 'accent' },
    { k: 'axis3', point: J[1]!, dir: side, length: 2.0, role: 'accent' }, { k: 'axis3', point: J[2]!, dir: side, length: 2.0, role: 'accent' },
    t3(ad3(J[0]!, [0.25, 0.25, 0.4]), '1'), t3(ad3(J[1]!, [0, 0, 0.3]), '2'), t3(ad3(J[2]!, [0, 0, 0.3]), '3'),
    ...extra,
  ], { distance: 6.8, target: [0.4, 0.3, 1.1], yaw: -0.9, pitch: 0.3 });
};
const ELB_Z: [number, number][] = [[1, 2], [1, 3], [2, 1], [3, 1]];
const ELB_NZ: [number, number][] = [[1, 1], [2, 2], [3, 3], [2, 3], [3, 2]];
interface ElzI extends ElbI { cells: [number, number][] }
const isElbZero = (c: readonly [number, number]) => ELB_Z.some(([a, b]) => a === c[0] && b === c[1]);
P.push(defineProbe<ElzI, number[]>({
  id: 'dynamics.three-link-arm/zero-entries', concept: 'dynamics.three-link-arm', pattern: 'pick-picture', prompt: 'Pick every entry of M that is zero.', difficulty: 3,
  generate: (r) => {
    const nz = r.int(1, 3);
    const cells = r.shuffle([...r.shuffle([...ELB_Z]).slice(0, nz), ...r.shuffle([...ELB_NZ]).slice(0, 4 - nz)]);
    return { q1: r.pick([20, 40, 60]), q2: r.pick([30, 50]), q3: r.pick([-60, -40, 40]), cells };
  },
  scene: (i) => elbScene(i),
  widget: (i) => ({ k: 'pick', options: i.cells.map((c) => cellCard(3, c, 'M')) }),
  truth: (i) => i.cells.flatMap((c, k) => (isElbZero(c) ? [k] : [])),
  reveal: (i) => [{ k: 'sphere3', c: elbPts(i)[0]!, r: 0.3, role: 'truth', opacity: 0.4 }, t3(ad3(elbPts(i)[0]!, [0, 0, -0.5]), 'M₁₂ = M₁₃ = 0', 'truth')],
  hints: (i) => {
    const J = elbPts(i);
    return [
      [ring3(ad3(J[0]!, [0, 0, 0.6]), 0.3)],
      [note3(ad3(J[0]!, [0, 0, 2.8]), 'base spins sideways')],
      [note3(ad3(J[2]!, [0, 0, 0.8]), 'others move in-plane')],
      [note3(ad3(J[0]!, [-0.8, -0.8, 0]), 'sideways ⟂ in-plane')],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.some((k) => i.cells[k]![0] === i.cells[k]![1]), hint: () => [note3([0, -1.5, 2.6], 'diagonal: energy of one joint')] },
    { test: (p, i) => p.some((k) => { const c = i.cells[k]!; return c[0] + c[1] === 5; }), hint: () => [note3([0, -1.5, 2.6], 'shoulder, elbow share a plane')] },
  ],
}));

// M₁₁ of the elbow arm as the shoulder lifts: mass comes closer to the base axis.
interface LfI { q3: number }
const LF_X0 = -1, LF_W = 7.5, LF_B = -3.0, LF_K = 1.8, LF_I0 = 0.1;
const lfM11 = (q3: number, q2: number) => { const c2 = Math.cos(q2 * DEG), c23 = Math.cos((q2 + q3) * DEG); return LF_I0 + (c2 * c2) / 3 + c2 * c2 + c2 * c23 + (c23 * c23) / 3; };
const lfX = (q2: number) => LF_X0 + (LF_W * q2) / 90;
const lfXs = xsOf(LF_X0, LF_X0 + LF_W, 25);
const lfTruth = ({ q3 }: LfI) => lfXs.map((x) => cl(LF_B + LF_K * lfM11(q3, ((x - LF_X0) / LF_W) * 90)));
P.push(defineProbe<LfI, number[]>({
  id: 'dynamics.three-link-arm/lift-and-m11', concept: 'dynamics.three-link-arm', pattern: 'sketch-curve', prompt: 'Shoulder lifts 0° → 90°. Sketch M₁₁.', difficulty: 3,
  generate: (r) => ({ q3: r.pick([0, -45, -90]) }),
  scene: ({ q3 }) => {
    const B: V2 = [-6.6, -3.0], S0: V2 = [-6.6, -1.2], sc = 1.15;
    const armAt = (q2: number): V2[] => { const e = addP(S0, mulP(u(q2), sc)); return [B, S0, e, addP(e, mulP(u(q2 + q3), sc))]; };
    return scene2([-7.5, -3.7, 7.5, 3.7],
      seg([-6.6, -3.5], [-6.6, 2.0], 'fixed', 1.2, { dash: true }), ...curl([-6.6, 1.6], 0.35, 200, 520, 'accent', '1'),
      armE(armAt(0), 'fixed', { opacity: 0.35 }), armE(armAt(45)), ...curl(S0, 0.5, 0, 40, 'accent'),
      txt([-4.2, -3.1], `elbow ${q3}°`, 'given', 14), txt([-3.9, 2.9], 'rods: m = 1, l = 1', 'fixed', 13),
      ...axes(LF_X0, LF_X0 + LF_W, LF_B, LF_B, 2.4, 'θ₂', 'M₁₁'),
      ...[30, 60, 90].flatMap((a) => xTick(lfX(a), LF_B, `${a}°`)),
      ...[1, 2].flatMap((v) => yTick(LF_X0, LF_B + LF_K * v, `${v}`)));
  },
  widget: () => ({ k: 'sketch', from: LF_X0, to: LF_X0 + LF_W, samples: 25, yMin: -3.2, yMax: 2.4 }),
  truth: lfTruth,
  judge: sketchJudge(lfTruth, () => 0.4),
  reveal: ({ q3 }) => [plot((x) => LF_B + LF_K * lfM11(q3, ((x - LF_X0) / LF_W) * 90), LF_X0, LF_X0 + LF_W, 'truth', 3), truthText([4.0, 3.1], 'M₁₁ = Σ m r²', 17)],
  hints: ({ q3 }) => [
    [ring([LF_X0, LF_B + LF_K * lfM11(q3, 0)], 0.4)],
    [note([4.0, 3.1], 'nearer the axis', 14)],
    [mark([lfX(0), LF_B + LF_K * lfM11(q3, 0)], '0°'), mark([lfX(90), LF_B + LF_K * lfM11(q3, 90)], '90°')],
    [mark([lfX(45), LF_B + LF_K * lfM11(q3, 45)], '45°')],
  ],
  misconceptions: [
    { test: (p) => p[p.length - 1]! > p[0]! + 0.3, hint: () => [note([4.0, 2.4], 'lifting pulls mass inward', 14)] },
  ],
}));

// Some link inertias never enter M: no joint can spin that link about that axis.
type IrK = 'l1h' | 'l1v' | 'l2s' | 'l3l';
interface IrI { kinds: IrK[]; answer: number }
function irCard(k: IrK): Scene2 {
  const B: V2 = [-1.3, -1.5], S0: V2 = [-1.3, 0], E: V2 = [0.2, 0.9], T: V2 = [1.5, 0.1];
  const hi = k === 'l1h' || k === 'l1v' ? [B, S0] : k === 'l2s' ? [S0, E] : [E, T];
  const mid = mulP(addP(hi[0]!, hi[1]!), 0.5);
  const ax: El2[] = k === 'l1v' ? [seg([-1.3, -1.9], [-1.3, 0.6], 'accent', 1.5, { dash: true }), ...curl([-1.3, -0.75], 0.3, 200, 520, 'accent')]
    : k === 'l3l' ? [seg(addP(E, mulP(subP(E, T), 0.4)), addP(T, mulP(subP(T, E), 0.3)), 'accent', 1.5, { dash: true }), ...curl(mid, 0.3, 200, 520, 'accent')]
    : [circ(mid, 0.14, 'accent', { fill: true }), ...curl(mid, 0.36, 0, 300, 'accent')];
  return scene2([-2.2, -2.2, 2.2, 1.6], armE([B, S0, E, T], 'fixed', { opacity: 0.5, width: 6 }), seg(hi[0]!, hi[1]!, 'given', 9), ...ax,
    txt([0.6, -1.7], `link ${k === 'l2s' ? 2 : k === 'l3l' ? 3 : 1}`, 'given', 15));
}
P.push(defineProbe<IrI, number>({
  id: 'dynamics.three-link-arm/unused-inertia', concept: 'dynamics.three-link-arm', pattern: 'pick-picture', prompt: 'Which link inertia never enters M?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled<IrK>(r, 'l1h', ['l1v', 'l2s', 'l3l']); return { kinds: options, answer }; },
  scene: () => elbScene({ q1: 35, q2: 40, q3: -50 }, [t3([1.6, -1.6, 0.3], 'dot: axis ⟂ page', 'fixed')]),
  widget: (i) => ({ k: 'choice', options: i.kinds.map(irCard) }),
  truth: ({ answer }) => answer,
  reveal: () => [t3([0.3, 0.3, -0.4], 'link 1: vertical spin', 'truth'), { k: 'sphere3', c: [0, 0, 0.55], r: 0.3, role: 'truth', opacity: 0.4 }],
  hints: () => [
    [ring3([0, 0, 0.55], 0.3)],
    [note3([0, 0, 3.3], 'link 1: one joint')],
    [note3([0.8, -1.2, 2.6], 'its spin axes?')],
    [note3([0.8, -1.2, 2.0], 'only about vertical')],
  ],
  misconceptions: optMis<IrI>(4, (i, k) => [note3([0.8, -1.2, 3.2], i.kinds[k] === 'l1v' ? 'base turn spins link 1' : i.kinds[k] === 'l2s' ? 'the shoulder spins link 2' : 'arm upright: base spins it')]),
}));

// ═════════════ dynamics.adjoint-chain ═════════════
// A₂₁ξ₁: joint 1's axis as link 2 sees it, with link 2 laid back on its home spot.
interface AcI { l1: number; q1: number; q2: number }
const AC_O: V2 = [0, 0];
const acT = ({ l1, q2 }: AcI): V2 => [cl(AC_O[0] + l1 - l1 * Math.cos(q2 * DEG)), cl(AC_O[1] + l1 * Math.sin(q2 * DEG))];
P.push(defineProbe<AcI, V2>({
  id: 'dynamics.adjoint-chain/joint1-from-link2', concept: 'dynamics.adjoint-chain', pattern: 'place-point', prompt: 'Where does link 2 see joint 1?', difficulty: 4,
  generate: (r) => ({ l1: r.pick([2, 2.5]), q1: r.pick([20, 40, 60]), q2: r.pick([45, 90, 135, -45, -90]) }),
  scene: (i) => {
    const s = 0.7, B: V2 = [-6.2, -1.6], E = addP(B, mulP(u(i.q1), i.l1 * s)), T = addP(E, mulP(u(i.q1 + i.q2), 2 * s));
    const J2: V2 = [AC_O[0] + i.l1, AC_O[1]];
    return scene2([-7.5, -3.7, 7.5, 3.7],
      txt([-5.0, 3.0], 'now', 'given', 18), armE([B, E, T]), seg(addP(B, [-0.5, 0]), addP(B, [1.8, 0]), 'fixed', 1, { dash: true }),
      txt(addP(E, [0.4, -0.4]), `θ₂ = ${i.q2}°`, 'accent', 14), txt(addP(B, [-0.1, -0.6]), 'joint 1', 'fixed', 13),
      txt([2.6, 3.0], 'link 2 at home', 'given', 18), { k: 'grid', step: 1, role: 'fixed', opacity: 0.35 } as El2,
      seg(AC_O, J2, 'fixed', 6, { opacity: 0.3 }), seg(J2, addP(J2, [2, 0]), 'given', 9), circ(J2, 0.13, 'given'), txt(addP(J2, [0, -0.5]), 'joint 2', 'fixed', 13), pt(AC_O, 'fixed', 5, 'home 1'));
  },
  widget: () => ({ k: 'point', start: [AC_O[0], AC_O[1] + 2.5], snap: 0.1 }),
  truth: acT,
  tolerance: 0.35,
  reveal: (i) => [truthPoint(acT(i), 'A₂₁ξ₁'), seg([AC_O[0] + i.l1, AC_O[1]], acT(i), 'truth', 2.5)],
  hints: (i) => {
    const J2: V2 = [AC_O[0] + i.l1, AC_O[1]];
    return [
      [ring(J2, 0.4)],
      [note([3.0, 2.3], 'undo θ₂ at joint 2', 14)],
      [{ k: 'circle', c: J2, r: i.l1, role: 'hint', dash: true }],
      [nudge(AC_O, addP(AC_O, mulP(u(i.q2 > 0 ? 90 : -90), 0.9)), 'starts here')],
    ];
  },
  misconceptions: [
    { test: (p) => dst(p, AC_O) < 0.4, hint: () => [note([3.0, -3.2], 'link 2 sees joint 2 turned', 14)] },
    { test: (p, i) => dst(p, [AC_O[0] + i.l1 - i.l1 * Math.cos(i.q2 * DEG), AC_O[1] - i.l1 * Math.sin(i.q2 * DEG)]) < 0.4, hint: () => [note([3.0, -3.2], 'undo: turn back by θ₂', 14)] },
  ],
}));

// Aᵢⱼ is built from joints j+1 … i, so it changes with θₖ only when j < k ≤ i.
interface AdI { k: number; ids: [number, number][] }
const AD_POOL: [number, number][] = [[2, 1], [3, 1], [3, 2], [2, 2], [3, 3], [1, 1]];
const adDep = (k: number, [i, j]: readonly [number, number]) => j < k && k <= i;
const AD_L = [2.4, 2.2, 1.8], AD_Q = [10, 40, -50], AD_B: V2 = [-5.5, -1.6];
/** A card: the arm in miniature with link i thick, joint j ringed and a curl on the moving joint k. */
function adCard(i: number, j: number, k: number): Scene2 {
  const { pts } = fk(AD_L.map((x) => x * 0.55), AD_Q, [-1.9, -1.2]);
  return scene2([-2.4, -1.8, 2.4, 1.8], armE(pts, 'fixed', { opacity: 0.45, width: 5 }), seg(pts[i - 1]!, pts[i]!, 'accent', 9), { k: 'circle', c: pts[j - 1]!, r: 0.24, role: 'given', width: 2.5 } as El2,
    ...rateCurl(pts[k - 1]!, 1, 'fixed', undefined, 0.38), txt([1.4, -1.35], `A${sub(i)}${sub(j)}`, 'given', 20));
}
P.push(defineProbe<AdI, number[]>({
  id: 'dynamics.adjoint-chain/which-change', concept: 'dynamics.adjoint-chain', pattern: 'pick-picture', prompt: 'Which Aᵢⱼ change when this joint moves?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.pick([2, 3]), ids = r.shuffle([...AD_POOL]).slice(0, 4);
      const c = ids.filter((x) => adDep(k, x)).length;
      if (c >= 1 && c <= 3) return { k, ids };
    }
  },
  scene: ({ k }) => {
    const { pts } = fk(AD_L, AD_Q, AD_B);
    return scene2([-7.5, -3.7, 7.5, 3.7], armE(pts),
      ...[0, 1, 2].map((j) => txt(addP(pts[j]!, [0.35, -0.5]), `${j + 1}`, j + 1 === k ? 'accent' : 'fixed', 15)),
      ...rateCurl(pts[k - 1]!, 1, 'accent', `θ${sub(k)} moves`, 0.6),
      txt([4.2, 2.4], 'A_ij: j → i', 'given', 22), txt([4.2, 1.5], 'link i’s view', 'fixed', 14), txt([4.2, 0.9], 'of joint j', 'fixed', 14));
  },
  widget: ({ k, ids }) => ({ k: 'pick', options: ids.map(([i, j]) => adCard(i, j, k)) }),
  truth: ({ k, ids }) => ids.flatMap((x, m) => (adDep(k, x) ? [m] : [])),
  reveal: ({ k }) => [truthText([4.2, -1.2], `j < ${k} ≤ i`, 22), truthText([4.2, -2.0], `joint ${k} between`, 15)],
  hints: ({ k }) => {
    const { pts } = fk(AD_L, AD_Q, AD_B), ghost = fk(AD_L, AD_Q.map((x, m) => (m === k - 1 ? x + 25 : x)), AD_B).pts;
    return [
      [ring(pts[k - 1]!, 0.6)],
      [note([4.2, 0.0], 'uses joints j+1…i', 14)],
      [poly(pts.slice(0, k), 'fixed', 10, { opacity: 0.6 }), poly(ghost.slice(k - 1), 'hint', 2.5, { dash: true }), note([4.2, -0.6], 'only these move', 14)],
      [note([4.2, -1.8], `check j < ${k} ≤ i`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.some((m) => i.ids[m]![0] === i.ids[m]![1]), hint: () => [note([4.2, -2.6], 'A_ii is the identity', 14)] },
    { test: (p, i) => p.some((m) => i.ids[m]![1] >= i.k && i.ids[m]![0] !== i.ids[m]![1]), hint: () => [note([4.2, -2.6], 'joint j itself doesn’t count', 14)] },
    { test: (p, i) => p.some((m) => i.ids[m]![0] < i.k && i.ids[m]![0] !== i.ids[m]![1]), hint: () => [note([4.2, -2.6], 'link i sits before joint k', 14)] },
  ],
}));

// ═════════════ dynamics.reflected-link-inertia ═════════════
// M′ = [[m I, −m p̂], [m p̂, I_c − m p̂²]]: an off-origin mass centre couples force and torque.
interface RbI { off: boolean; p: V2; ang: number }
const RB_CELLS: [number, number][] = [[1, 1], [1, 2], [2, 1], [2, 2]];
P.push(defineProbe<RbI, number[]>({
  id: 'dynamics.reflected-link-inertia/nonzero-blocks', concept: 'dynamics.reflected-link-inertia', pattern: 'pick-picture', prompt: 'Which blocks of M′ are nonzero?', difficulty: 3,
  generate: (r) => {
    const off = r() < 0.6;
    return { off, p: off ? [r.pick([2, 3, -2]), r.pick([1, -1, 1.5])] : [0, 0], ang: r.pick([0, 20, -30, 60]) };
  },
  scene: ({ p, ang }) => {
    const O: V2 = [-2.5, -0.8], c = addP(O, p), d = mulP(u(ang), 1.3);
    return scene2([-7.5, -3.7, 7.5, 3.7], { k: 'grid', step: 1, role: 'fixed', opacity: 0.3 } as El2,
      arr(O, addP(O, [1.4, 0]), 'fixed', 'x', 2), arr(O, addP(O, [0, 1.4]), 'fixed', 'y', 2), txt(addP(O, [-0.5, -0.4]), 'base', 'fixed', 13),
      seg(subP(c, d), addP(c, d), 'given', 14), circ(c, 0.16, 'accent', { fill: true }), txt(addP(c, [0.3, 0.45]), 'mass centre', 'accent', 13),
      txt([4.6, 2.6], 'home posture', 'given', 16), ...cellGrid(2, [3.6, 1.6], 1.0, [], 'accent'), txt([4.1, -0.9], 'M′ (6×6)', 'fixed', 14));
  },
  widget: () => ({ k: 'pick', options: RB_CELLS.map((c) => { const s = cellCard(2, c, 'M′'); return s; }) }),
  truth: ({ off }) => (off ? [0, 1, 2, 3] : [0, 3]),
  reveal: (i) => [...cellGrid(2, [3.6, 1.6], 1.0, i.off ? RB_CELLS : [[1, 1], [2, 2]], 'truth')],
  hints: (i) => [
    [ring(addP([-2.5, -0.8], i.p), 0.4)],
    [note([4.6, -1.6], 'p = base → centre', 14)],
    [note([4.6, -2.3], 'off blocks: m p̂', 14)],
    [i.off ? nudge([-2.5, -0.8], addP([-2.5, -0.8], i.p), 'p') : mark([-2.5, -0.8], 'p = 0')],
  ],
  misconceptions: [
    { test: (p, i) => i.off && !(p.includes(1) && p.includes(2)), hint: () => [note([4.6, -3.1], 'off-centre: push also twists', 14)] },
    { test: (p, i) => !i.off && (p.includes(1) || p.includes(2)), hint: () => [note([4.6, -3.1], 'centred: no coupling', 14)] },
    { test: (p) => !(p.includes(0) && p.includes(3)), hint: () => [note([4.6, -3.1], 'mass and inertia always count', 14)] },
  ],
}));

// The rotational entry about the base z-axis grows like I + m d² as the link sits farther out.
interface PaI { Ic: number; m: number }
const PA_X0 = -1, PA_SX = 2.5, PA_B = -3.0, PA_K = 0.55;
const paXs = xsOf(PA_X0, PA_X0 + 3 * PA_SX, 25);
const paV = ({ Ic, m }: PaI, d: number) => Ic + m * d * d;
const paTruth = (i: PaI) => paXs.map((x) => cl(PA_B + PA_K * paV(i, (x - PA_X0) / PA_SX)));
P.push(defineProbe<PaI, number[]>({
  id: 'dynamics.reflected-link-inertia/offset-growth', concept: 'dynamics.reflected-link-inertia', pattern: 'sketch-curve', prompt: 'Sketch M′’s z-spin entry versus home offset.', difficulty: 2,
  generate: (r) => ({ Ic: r.pick([0.5, 1, 1.5]), m: r.pick([0.5, 1]) }),
  scene: (i) => {
    const O: V2 = [-6.4, -1.0];
    return scene2([-7.5, -3.7, 7.5, 3.7],
      circ(O, 0.12, 'fixed', { fill: true }), ...curl(O, 0.45, 200, 520, 'accent', 'z'),
      rect(O[0] + 2.0, O[1] - 0.35, O[0] + 3.0, O[1] + 0.35, 'given'), circ(addP(O, [2.5, 0]), 0.1, 'accent', { fill: true }),
      arr(addP(O, [0, -0.8]), addP(O, [2.5, -0.8]), 'fixed', 'd', 1.8),
      txt([-5.0, 1.4], `I_c = ${n(i.Ic)}`, 'given', 16), txt([-5.0, 0.7], `m = ${n(i.m)}`, 'given', 16),
      ...axes(PA_X0, PA_X0 + 3 * PA_SX, PA_B, PA_B, 2.8, 'home d', 'I_z′'),
      ...[1, 2, 3].flatMap((d) => xTick(PA_X0 + d * PA_SX, PA_B, `${d}`)),
      ...[2, 4, 6, 8, 10].flatMap((v) => yTick(PA_X0, PA_B + PA_K * v, `${v}`)));
  },
  widget: () => ({ k: 'sketch', from: PA_X0, to: PA_X0 + 3 * PA_SX, samples: 25, yMin: -3.2, yMax: 2.8 }),
  truth: paTruth,
  judge: sketchJudge(paTruth, () => 0.35),
  reveal: (i) => [plot((x) => PA_B + PA_K * paV(i, (x - PA_X0) / PA_SX), PA_X0, PA_X0 + 3 * PA_SX, 'truth', 3), truthText([3.0, 3.2], 'I_c + m d²', 18)],
  hints: (i) => [
    [ring([PA_X0, PA_B + PA_K * i.Ic], 0.4)],
    [note([3.0, 3.2], 'grows faster outward', 14)],
    [mark([PA_X0 + PA_SX, PA_B + PA_K * paV(i, 1)], 'd = 1')],
    [mark([PA_X0 + 2 * PA_SX, PA_B + PA_K * paV(i, 2)], 'd = 2')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, paXs.map((x) => PA_B + PA_K * (i.Ic + (i.m * 9 * (x - PA_X0)) / PA_SX / 3))) < 0.35, hint: () => [note([3.0, 2.5], 'offset enters squared', 14)] },
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.4, hint: () => [note([3.0, 2.5], 'offset adds m d²', 14)] },
  ],
}));

// M′ is taken once, at the home posture, and never recomputed: as the elbow sweeps, link 2's inertia
// about the base axis changes (given curve), but its M′ entry stays at the home value.
// Home has the forearm bent by φ₀, so the home value is not simply the curve's top.
interface HnI { r2: number; m: number; Ic: number; phi: number }
const HN_X0 = -1.2, HN_W = 7.6, HN_B = -3.0, HN_K = 0.6, HN_L1 = 1;
const hnNow = ({ r2, m, Ic, phi }: HnI, q2: number) => Ic + m * (HN_L1 ** 2 + r2 ** 2 + 2 * HN_L1 * r2 * Math.cos((phi + q2) * DEG));
const hnX = (q2: number) => HN_X0 + (HN_W * (q2 + 180)) / 360;
const hnXs = xsOf(HN_X0, HN_X0 + HN_W, 25);
const hnTruth = (i: HnI) => hnXs.map(() => cl(HN_B + HN_K * hnNow(i, 0)));
const hnArm = (i: HnI, q2: number, base: V2) => fk([HN_L1 * 1.1, i.r2 * 1.1 * 1.25], [0, i.phi + q2], base).pts;
P.push(defineProbe<HnI, number[]>({
  id: 'dynamics.reflected-link-inertia/home-or-now', concept: 'dynamics.reflected-link-inertia', pattern: 'sketch-curve', prompt: 'Elbow sweeps. Sketch link 2’s M′ spin entry.', difficulty: 3,
  generate: (r) => ({ r2: r.pick([0.8, 1]), m: r.pick([1, 2]), Ic: r.pick([0.5, 1]), phi: r.pick([90, 120, -90, -120]) }),
  scene: (i) => {
    const hb: V2 = [-6.6, 1.6], nb: V2 = [-6.6, -2.0], home = hnArm(i, 0, hb), now = hnArm(i, 70, nb);
    return scene2([-7.5, -3.7, 7.5, 3.7],
      txt([-5.6, 3.3], 'home: θ₂ = 0', 'given', 14), armE(home), circ(mulP(addP(home[1]!, home[2]!), 0.5), 0.12, 'accent', { fill: true }),
      txt([-5.6, -0.2], 'now', 'given', 14), armE(now), ...rateCurl(now[1]!, 1, 'accent', 'θ₂', 0.4),
      txt([-4.6, 0.6], `m = ${i.m}, I_c = ${n(i.Ic)}`, 'fixed', 12),
      ...axes(HN_X0, HN_X0 + HN_W, HN_B, HN_B, 3.0, 'θ₂', 'I_z'),
      ...[-180, 0, 180].flatMap((a) => xTick(hnX(a), HN_B, `${a}°`)),
      ...[2, 4, 6, 8].flatMap((v) => yTick(HN_X0, HN_B + HN_K * v, `${v}`)),
      plot((x) => HN_B + HN_K * hnNow(i, ((x - HN_X0) / HN_W) * 360 - 180), HN_X0, HN_X0 + HN_W, 'fixed', 2, { dash: true }, 72),
      txt([hnX(180) - 0.6, HN_B + HN_K * hnNow(i, 180) + 0.4], 'now value', 'fixed', 12));
  },
  widget: () => ({ k: 'sketch', from: HN_X0, to: HN_X0 + HN_W, samples: 25, yMin: -3.0, yMax: 3.0 }),
  truth: hnTruth,
  judge: sketchJudge(hnTruth, () => 0.3),
  reveal: (i) => [seg([HN_X0, HN_B + HN_K * hnNow(i, 0)], [HN_X0 + HN_W, HN_B + HN_K * hnNow(i, 0)], 'truth', 3), truthText([3.0, 3.3], 'M′: fixed at home', 16)],
  hints: (i) => [
    [(() => { const h = hnArm(i, 0, [-6.6, 1.6]); return ring(mulP(addP(h[0]!, h[2]!), 0.5), 1.2); })()],
    [note([3.0, 3.3], 'M′ uses home pose', 14)],
    [mark([hnX(0), HN_B + HN_K * hnNow(i, 0)], 'θ₂ = 0')],
    [note([3.0, 2.7], 'posture lives in A', 14)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, hnXs.map((x) => HN_B + HN_K * hnNow(i, ((x - HN_X0) / HN_W) * 360 - 180))) < 0.3, hint: () => [note([3.0, 2.1], 'M′ is never recomputed', 14)] },
    { test: (p, i) => rms(p, hnXs.map(() => HN_B + HN_K * hnNow(i, -i.phi))) < 0.3, hint: () => [note([3.0, 2.1], 'home is the bent pose', 14)] },
  ],
}));

// ═════════════ dynamics.poe-inertia-formula ═════════════
// Mᵢⱼ sums over links l ≥ max(i, j): only links that both joints carry.
const PF_Q = [15, 35, -40, 50], PF_L = [2.4, 2.2, 1.9, 1.5], PF_B: V2 = [-6.0, -2.0];
const pfPts = () => fk(PF_L, PF_Q, PF_B).pts;
function pfLinkCard(l: number): Scene2 {
  const pts = fk(PF_L.map((x) => x * 0.45), PF_Q, [-1.9, -0.9]).pts;
  return scene2([-2.2, -1.5, 2.2, 1.7], armE(pts, 'fixed', { opacity: 0.45, width: 6 }), seg(pts[l - 1]!, pts[l]!, 'accent', 9), txt([0.8, -1.1], `link ${l}`, 'given', 16));
}
interface PfI { i: number; j: number }
P.push(defineProbe<PfI, number[]>({
  id: 'dynamics.poe-inertia-formula/which-links', concept: 'dynamics.poe-inertia-formula', pattern: 'pick-picture', prompt: 'Pick every link this entry sums over.', difficulty: 2,
  generate: (r) => { for (;;) { const i = r.int(1, 4), j = r.int(1, 4); if (Math.max(i, j) >= 2) return { i, j }; } },
  scene: ({ i, j }) => {
    const pts = pfPts();
    return scene2([-7.5, -3.7, 7.5, 3.7], armE(pts), ...[0, 1, 2, 3].map((k) => txt(addP(pts[k]!, [0.1, -0.6]), `${k + 1}`, k + 1 === i || k + 1 === j ? 'accent' : 'fixed', 15)),
      ...[i, j].filter((x, k, a) => a.indexOf(x) === k).map((x) => circ(pts[x - 1]!, 0.32, 'accent')),
      txt([4.6, 2.8], `M${sub(i)}${sub(j)} = Σ_l (…)`, 'given', 24), txt([4.6, 1.9], 'over links l', 'fixed', 14));
  },
  widget: () => ({ k: 'pick', options: [1, 2, 3, 4].map(pfLinkCard) }),
  truth: ({ i, j }) => [0, 1, 2, 3].filter((k) => k + 1 >= Math.max(i, j)),
  reveal: ({ i, j }) => { const pts = pfPts(); return [...[1, 2, 3, 4].filter((l) => l >= Math.max(i, j)).map((l) => seg(pts[l - 1]!, pts[l]!, 'truth', 5)), truthText([4.6, 0.6], `l ≥ ${Math.max(i, j)}`, 20)]; },
  hints: ({ i, j }) => [
    [ring(pfPts()[Math.max(i, j) - 1]!, 0.5)],
    [note([4.6, 1.2], 'moved by both', 14)],
    [note([4.6, 0.6], 'outboard of both', 14)],
    [note([4.6, 0.0], `start at joint ${Math.max(i, j)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => k + 1 < Math.max(i.i, i.j)), hint: () => [note([4.6, -1.0], 'a joint can’t move inner links', 14)] },
    { test: (p, i) => p.length > 0 && p.every((k) => k + 1 >= Math.max(i.i, i.j)) && p.length < 5 - Math.max(i.i, i.j), hint: () => [note([4.6, -1.0], 'every outer link counts', 14)] },
  ],
}));

// Only the Aₗᵢ, Aₗⱼ change with posture, and they use joints after i and after j: so Mᵢⱼ can change only
// when a joint past min(i, j) turns. Turning joint 1 (or joint min(i, j)) swings everything that
// matters rigidly, which leaves Mᵢⱼ alone.
interface PwaI { i: number; j: number }
const pwaMin = ({ i, j }: PwaI) => Math.min(i, j);
function pfJointCard(k: number): Scene2 {
  const pts = fk(PF_L.map((x) => x * 0.45), PF_Q, [-1.9, -0.9]).pts;
  return scene2([-2.2, -1.5, 2.2, 1.7], armE(pts, 'fixed', { opacity: 0.55, width: 6 }), ...rateCurl(pts[k - 1]!, 1, 'accent', undefined, 0.38), txt([0.8, -1.1], `joint ${k}`, 'given', 16));
}
P.push(defineProbe<PwaI, number[]>({
  id: 'dynamics.poe-inertia-formula/which-angles', concept: 'dynamics.poe-inertia-formula', pattern: 'pick-picture', prompt: 'Turning which joints can change this entry?', difficulty: 3,
  generate: (r) => { for (;;) { const i = r.int(1, 4), j = r.int(1, 4); if (Math.min(i, j) <= 3) return { i, j }; } },
  scene: ({ i, j }) => {
    const pts = pfPts();
    return scene2([-7.5, -3.7, 7.5, 3.7], armE(pts), ...[0, 1, 2, 3].map((k) => txt(addP(pts[k]!, [0.1, -0.6]), `${k + 1}`, k + 1 === i || k + 1 === j ? 'accent' : 'fixed', 15)),
      ...[i, j].filter((x, k, a) => a.indexOf(x) === k).map((x) => circ(pts[x - 1]!, 0.32, 'accent')),
      txt([4.6, 2.8], `M${sub(i)}${sub(j)}(θ)`, 'accent', 26), txt([4.6, 1.9], '4-joint arm', 'fixed', 14));
  },
  widget: () => ({ k: 'pick', options: [1, 2, 3, 4].map(pfJointCard) }),
  truth: (x) => [0, 1, 2, 3].filter((k) => k + 1 > pwaMin(x)),
  reveal: (x) => { const pts = pfPts(), m = pwaMin(x); return [...[1, 2, 3, 4].filter((k) => k > m).map((k) => circ(pts[k - 1]!, 0.45, 'truth')), truthText([4.6, -2.4], `joints after ${m}`, 18)]; },
  hints: (x) => {
    const pts = pfPts(), m = pwaMin(x), ghost1 = pts.map((p) => rotP(p, 15, pts[0]!)), ghostM = pts.map((p, k) => (k >= m ? rotP(p, 15, pts[m - 1]!) : p));
    return [
      [ring(pts[m - 1]!, 0.5)],
      [armE(ghost1, 'hint', { opacity: 0.45, dash: true }), note([4.6, 1.2], 'joint 1: rigid spin', 14)],
      [note([4.6, 0.6], 'A_li: joints i+1…l', 14)],
      [armE(ghostM, 'hint', { opacity: 0.6, dash: true }), note([4.6, 0.0], `joint ${m}: rigid too`, 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p.includes(0), hint: () => [note([4.6, -1.0], 'joint 1 spins all rigidly', 14)] },
    { test: (p, x) => p.some((k) => k > 0 && k + 1 <= pwaMin(x)), hint: (x) => [note([4.6, -1.0], `joint ${pwaMin(x)} swings outer part rigidly`, 14)] },
    { test: (p, x) => [0, 1, 2, 3].some((k) => k + 1 > pwaMin(x) && !p.includes(k)), hint: () => [note([4.6, -1.0], 'outer joints reshape the arm', 14)] },
  ],
}));

// Mᵢⱼ evaluated from Prop 4.3 for parallel turning joints and point masses: each link term
// ξᵢᵀAₗᵢᵀM′ₗAₗⱼξⱼ is mₗ (cₗ − qᵢ)·(cₗ − qⱼ), summed over links l ≥ max(i, j).
interface PevI { q: V2[]; c: V2[]; m: number[]; i: number; j: number }
const pevTerm = (x: PevI, l: number) => { const a = subP(x.c[l - 1]!, x.q[x.i - 1]!), b = subP(x.c[l - 1]!, x.q[x.j - 1]!); return x.m[l - 1]! * (a[0] * b[0] + a[1] * b[1]); };
const pevLinks = (x: PevI) => [1, 2, 3].filter((l) => l >= Math.max(x.i, x.j));
const pevTruth = (x: PevI) => pevLinks(x).reduce((s2, l) => s2 + pevTerm(x, l), 0);
P.push(defineProbe<PevI, number>({
  id: 'dynamics.poe-inertia-formula/entry-value', concept: 'dynamics.poe-inertia-formula', pattern: 'set-value', prompt: 'Add up the link terms for this entry.', difficulty: 3,
  generate: (r) => {
    const steps: V2[] = [[2, 0], [2, 1], [1, 2], [0, 2], [-1, 2], [2, -1], [1, -2], [-2, 1]];
    for (;;) {
      const q1: V2 = [-4, -1], q2 = addP(q1, r.pick(steps)), q3 = addP(q2, r.pick(steps)), tip = addP(q3, r.pick(steps));
      const c: V2[] = [q2, q3, tip], pts = [q1, q2, q3, tip];
      if (pts.some((p) => p[0] < -6 || p[0] > 2.5 || p[1] < -3 || p[1] > 3) || dst(q1, q3) < 1.5 || dst(q2, tip) < 1.5 || dst(q1, tip) < 1.5) continue;
      const [i, j] = r.pick<[number, number]>([[1, 2], [2, 2], [2, 3], [1, 3], [3, 3], [2, 1], [3, 1]]);
      const x: PevI = { q: [q1, q2, q3], c, m: [r.pick([1, 2]), r.pick([1, 2]), r.pick([1, 2])], i, j };
      const t = pevTruth(x);
      if (t === 0 || Math.abs(t) > 30 || pevLinks(x).length < 1) continue;
      const all = [1, 2, 3].reduce((s2, l) => s2 + pevTerm(x, l), 0);
      if (all === t && Math.max(i, j) > 1) continue;
      return x;
    }
  },
  scene: (x) => scene2([-7.5, -3.7, 7.5, 3.7], gridL(1), armE([...x.q, x.c[2]!], 'given', { width: 3 }),
    ...x.q.map((q, k) => txt(addP(q, [-0.35, -0.45]), `q${sub(k + 1)}`, 'fixed', 13)),
    ...x.c.map((c, k) => circ(c, 0.2, 'accent', { fill: true })), ...x.c.map((c, k) => txt(addP(c, [0.35, 0.4]), `m${sub(k + 1)} = ${x.m[k]}`, 'accent', 13)),
    txt([5.0, 3.0], `M${sub(x.i)}${sub(x.j)} = ?`, 'accent', 22), txt([5.0, 2.3], 'turning joints ⊙', 'fixed', 13),
    txt([5.0, 1.7], 'masses at ends', 'fixed', 13), txt([5.0, 1.1], 'term: m (c − qᵢ)·(c − qⱼ)', 'given', 12)),
  widget: () => ({ k: 'value', min: -30, max: 30, step: 1, start: 0, display: 'slider' }),
  truth: pevTruth,
  reveal: (x) => [...pevLinks(x).map((l) => circ(x.c[l - 1]!, 0.35, 'truth')),
    ...pevLinks(x).map((l, k) => truthText([5.0, -1.6 - 0.55 * k], `link ${l}: ${n(pevTerm(x, l))}`, 14)),
    truthText([5.0, -3.3], `M${sub(x.i)}${sub(x.j)} = ${n(pevTruth(x))}`, 17)],
  hints: (x) => {
    const L = pevLinks(x), f = L[0]!;
    return [
      [...L.map((l) => ring(x.c[l - 1]!, 0.4))],
      [note([5.0, 0.3], `links l ≥ ${Math.max(x.i, x.j)}`, 14)],
      [...L.flatMap((l) => [seg(x.q[x.i - 1]!, x.c[l - 1]!, 'hint', 1.5, { dash: true }), seg(x.q[x.j - 1]!, x.c[l - 1]!, 'hint', 1.5, { dash: true })]), note([5.0, -0.3], 'dot both levers', 14)],
      L.length > 1 ? [note([5.0, -0.9], `link ${f}: ${n(pevTerm(x, f))}`, 14)]
        : (() => { const a = subP(x.c[f - 1]!, x.q[x.i - 1]!), b = subP(x.c[f - 1]!, x.q[x.j - 1]!);
          return [note([5.0, -0.9], `(${n(a[0])}, ${n(a[1])}) · (${n(b[0])}, ${n(b[1])})`, 14), note([5.0, -1.5], `times m${sub(f)} = ${x.m[f - 1]}`, 14)]; })(),
    ];
  },
  misconceptions: [
    { test: (p, x) => p !== pevTruth(x) && p === [1, 2, 3].reduce((s2, l) => s2 + pevTerm(x, l), 0), hint: () => [note([5.0, -1.6], 'inner links don’t count', 14)] },
  ],
}));

// ═════════════ dynamics.poe-inertia-derivative ═════════════
// [ξ₁, ξ₂] = (ω₁×v₂ − ω₂×v₁, ω₁×ω₂): zero exactly when the two joint motions commute.
type BrK = 'coax' | 'rpSame' | 'pp' | 'rpOff' | 'rrPar' | 'rrCross' | 'rpPerp' | 'rrSkew';
interface Jt { rev: boolean; a: V3; q: V3 }
const twist = (j: Jt): { v: number[]; w: number[] } => (j.rev ? { v: cross(j.q, j.a).map((x) => x + 0), w: [...j.a] } : { v: [...j.a], w: [0, 0, 0] });
const bracketNorm = (a: Jt, b: Jt) => {
  const x = twist(a), y = twist(b), w12 = cross(x.w, y.w), v = cross(x.w, y.v).map((t, k) => t - cross(y.w, x.v)[k]!);
  return Math.hypot(...v, ...w12);
};
const brIsZero = (pr: readonly [Jt, Jt]) => bracketNorm(pr[0], pr[1]) < 1e-9;
const BR_ZERO: BrK[] = ['coax', 'rpSame', 'pp', 'rpOff'], BR_NZ: BrK[] = ['rrPar', 'rrCross', 'rpPerp', 'rrSkew'];
/** A joint pair of the given kind, turned by `rot` degrees in the card plane, offsets `d`. */
function brPair(k: BrK, rot: number, d: number, phi: number): [Jt, Jt] {
  const R = (p: V2): V3 => { const q = rotP(p, rot); return [cl(q[0]), cl(q[1]), 0]; };
  const ax = R([0, 1]), ex = R([1, 0]), slide = (deg: number): V3 => { const q = rotP(u(deg), rot); return [cl(q[0]), cl(q[1]), 0]; };
  const rv = (a: V3, q: V3): Jt => ({ rev: true, a, q }), pr = (a: V3, q: V3): Jt => ({ rev: false, a, q });
  switch (k) {
    case 'coax': return [rv(ax, R([0, -0.6])), rv(ax, R([0, 0.6]))];
    case 'rpSame': return [rv(ax, R([0, 0])), pr(ax, R([0, 0]))];
    case 'pp': return [pr(slide(phi), R([-d / 2, -0.4])), pr(slide(phi + 70), R([d / 2, 0.4]))];
    case 'rpOff': return [rv(ax, R([-d, 0])), pr(ax, R([d * 0.6, 0]))];
    case 'rrPar': return [rv(ax, R([-d, 0])), rv(ax, R([d * 0.7, 0]))];
    case 'rrCross': return [rv(ax, R([0, 0.55])), rv(ex, R([0.7, 0]))];
    case 'rpPerp': return [rv(ax, R([-0.4, 0])), pr(ex, R([0.5, -0.3]))];
    case 'rrSkew': return [rv(ax, R([-d, 0])), rv([0, 0, 1], R([d * 0.7, 0.3]))];
  }
}
/** Joint glyphs: a turn about an in-plane axis wraps a flattened curl around the dashed axis;
 *  a turn about an axis out of the page is a dot inside a flat curl; a slide is a double arrow. */
function jointGlyph(j: Jt): El2[] {
  const q: V2 = [j.q[0], j.q[1]];
  if (!j.rev) { const a: V2 = [j.a[0], j.a[1]]; return [arr(q, addP(q, mulP(a, 0.7)), 'given', undefined, 3), arr(q, subP(q, mulP(a, 0.7)), 'given', undefined, 3)]; }
  if (Math.abs(j.a[2]) > 0.5) return [pt(q, 'accent', 6), ...curl(q, 0.32, 200, 500, 'accent')];
  const a: V2 = [j.a[0], j.a[1]], nn = perpP(a), N = 18, pts: V2[] = [];
  for (let k = 0; k <= N; k++) { const t = (200 + (300 * k) / N) * DEG; pts.push(addP(q, addP(mulP(nn, 0.34 * Math.cos(t)), mulP(a, 0.11 * Math.sin(t))))); }
  return [seg(subP(q, mulP(a, 1.0)), addP(q, mulP(a, 1.0)), 'fixed', 1.5, { dash: true }), poly(pts.slice(0, -1), 'accent', 2.5), arr(pts[N - 1]!, pts[N]!, 'accent', undefined, 2.5)];
}
interface BrI { kinds: BrK[]; pairs: [Jt, Jt][] }
P.push(defineProbe<BrI, number[]>({
  id: 'dynamics.poe-inertia-derivative/zero-bracket', concept: 'dynamics.poe-inertia-derivative', pattern: 'pick-picture', prompt: 'Pick every joint pair with zero bracket.', difficulty: 4,
  generate: (r) => {
    const z = r.int(1, 3), kinds = r.shuffle([...r.shuffle([...BR_ZERO]).slice(0, z), ...r.shuffle([...BR_NZ]).slice(0, 4 - z)]);
    return { kinds, pairs: kinds.map((k) => brPair(k, r.pick([0, 30, 60, 90]), r.pick([0.5, 0.7, 0.9, 1.0]), r.pick([0, 20, 45, 110]))) };
  },
  scene: () => scene2([-7.5, -3.7, 7.5, 3.7],
    txt([0, 2.6], '[ξ₁, ξ₂] = (ω₁×v₂ − ω₂×v₁, ω₁×ω₂)', 'given', 22),
    ...jointGlyph({ rev: true, a: [0, 1, 0], q: [-4.6, -0.4, 0] }), txt([-4.6, -2.0], 'turn, axis ∥ page', 'fixed', 13),
    ...jointGlyph({ rev: true, a: [0, 0, 1], q: [0, -0.4, 0] }), txt([0, -2.0], 'turn, axis ⊙', 'fixed', 13),
    ...jointGlyph({ rev: false, a: [0, 1, 0], q: [4.6, -0.4, 0] }), txt([4.6, -2.0], 'slide', 'fixed', 13)),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([a, b]) => scene2([-1.9, -1.5, 1.9, 1.5], ...jointGlyph(a), ...jointGlyph(b))) }),
  truth: ({ pairs }) => pairs.flatMap((pr, m) => (brIsZero(pr) ? [m] : [])),
  reveal: () => [truthText([0, -3.2], 'zero ⇔ moves commute', 18)],
  hints: () => [
    [box([0, 2.6], 9.0, 0.9)],
    [note([0, 1.6], 'zero: order irrelevant', 14)],
    [note([0, 0.9], 'two slides: ω = 0', 14)],
    [note([0, 0.2], 'slide ∥ turn axis?', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((m) => i.kinds[m] === 'rrPar'), hint: () => [note([0, -2.6], 'offset turns don’t commute', 14)] },
    { test: (p, i) => i.kinds.some((k, m) => k === 'pp' && !p.includes(m)), hint: () => [note([0, -2.6], 'two slides always commute', 14)] },
    { test: (p, i) => i.kinds.some((k, m) => (k === 'rpOff' || k === 'rpSame') && !p.includes(m)), hint: () => [note([0, -2.6], 'slide along the turn axis', 14)] },
    { test: (p, i) => i.kinds.some((k, m) => k === 'coax' && !p.includes(m)), hint: () => [note([0, -2.6], 'same axis: turns commute', 14)] },
    { test: (p, i) => p.some((m) => i.kinds[m] === 'rpPerp' || i.kinds[m] === 'rrCross' || i.kinds[m] === 'rrSkew'), hint: () => [note([0, -2.6], 'turning changes that move', 14)] },
  ],
}));

// Turning joint 2 drags the point where link 2 sees joint 1 (A₂₁ξ₁): it circles joint 2 the other way,
// at the rate [A₂₁ξ₁, ξ₂] turned 90° — the bracket of two parallel hinges is a slide along q₂ − q₁′.
interface AxdI { l1: number; q1: number; q2: number }
const AXD_O: V2 = [-1.0, -0.8];
const axdP = ({ l1, q2 }: AxdI): V2 => [cl(AXD_O[0] + l1 - l1 * Math.cos(q2 * DEG)), cl(AXD_O[1] + l1 * Math.sin(q2 * DEG))];
const axdJ2 = ({ l1 }: AxdI): V2 => [AXD_O[0] + l1, AXD_O[1]];
/** Velocity of the seen axis point per unit θ̇₂, drawn at half scale: ẑ × (q₂ − q₁′). */
const axdV = (i: AxdI): V2 => clP(mulP(perpP(subP(axdJ2(i), axdP(i))), 0.5));
const axdTruth = (i: AxdI): V2 => clP(addP(axdP(i), axdV(i)));
P.push(defineProbe<AxdI, V2>({
  id: 'dynamics.poe-inertia-derivative/axis-drift', concept: 'dynamics.poe-inertia-derivative', pattern: 'place-vector', prompt: 'θ₂ grows. Draw how the seen axis moves.', difficulty: 4,
  generate: (r) => ({ l1: r.pick([2, 2.5]), q1: r.pick([20, 40, 60]), q2: r.pick([45, 90, 135, -45, -90, -135]) }),
  scene: (i) => {
    const s2 = 0.6, B: V2 = [-6.6, -2.4], E = addP(B, mulP(u(i.q1), i.l1 * s2)), T = addP(E, mulP(u(i.q1 + i.q2), 2 * s2)), J2 = axdJ2(i);
    return scene2([-7.5, -3.7, 7.5, 3.7],
      txt([-5.6, 3.1], 'now', 'given', 16), armE([B, E, T]), ...rateCurl(E, 1, 'accent', 'θ₂ grows', 0.4),
      txt([2.0, 3.1], 'link 2 at home', 'given', 16), { k: 'grid', step: 1, role: 'fixed', opacity: 0.35 } as El2,
      seg(AXD_O, J2, 'fixed', 6, { opacity: 0.3 }), pt(AXD_O, 'fixed', 4), seg(J2, addP(J2, [2, 0]), 'given', 9), circ(J2, 0.13, 'given'), txt(addP(J2, [0.3, -0.5]), 'joint 2', 'fixed', 13),
      pt(axdP(i), 'accent', 7, 'A₂₁ξ₁'), txt([5.6, -3.1], 'arrow: ½ per rad', 'fixed', 12));
  },
  widget: (i) => ({ k: 'vector', from: axdP(i), start: addP(axdP(i), [0.6, -0.4]), snap: 0.1 }),
  truth: axdTruth,
  tolerance: 0.3,
  reveal: (i) => {
    const pq = axdP(i), J2 = axdJ2(i), br = mulP(subP(J2, pq), 0.5);
    return [truthArrow(pq, axdTruth(i), 'drift'), arr(pq, addP(pq, br), 'truth', '[A₂₁ξ₁, ξ₂]', 1.5, { dash: true }), truthText([5.6, 2.4], 'bracket turned 90°', 14)];
  },
  hints: (i) => {
    const pq = axdP(i), J2 = axdJ2(i);
    return [
      [ring(J2, 0.4), ring(pq, 0.4)],
      [{ k: 'circle', c: J2, r: dst(J2, pq), role: 'hint', dash: true }, note([5.6, 1.8], 'view turns back', 14)],
      [seg(J2, pq, 'hint', 2), note([5.6, 1.2], '⟂ to the lever', 14)],
      [note([5.6, 0.6], `length ½ · ${n(dst(J2, pq))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, clP(subP(axdP(i), axdV(i)))) < 0.35, hint: () => [note([5.6, 0.0], 'link view turns back', 14)] },
    { test: (p, i) => dst(p, axdP(i)) < 0.2, hint: () => [note([5.6, 0.0], 'the seen axis does move', 14)] },
  ],
}));

// SCARA: which joints' motion changes Aₗⱼξⱼ? Only j < k ≤ l, and only if [Aₖⱼξⱼ, ξₖ] ≠ 0.
interface SdI { l: number; j: number }
const SD_Q = { wall: false, q1: 25, q2: 55 };
const sdJt = (k: number): Jt => { const P5 = scLocal(SD_Q); return k === 4 ? { rev: false, a: [0, 0, 1], q: P5[3]! } : { rev: true, a: [0, 0, 1], q: P5[k]! }; };
const sdMoves = ({ l, j }: SdI) => [1, 2, 3, 4].filter((k) => j < k && k <= l && bracketNorm(sdJt(j), sdJt(k)) > 1e-9);
P.push(defineProbe<SdI, number[]>({
  id: 'dynamics.poe-inertia-derivative/which-joints', concept: 'dynamics.poe-inertia-derivative', pattern: 'pick-picture', prompt: 'Moving which joints changes this twist?', difficulty: 4,
  generate: (r) => { const [l, j] = r.pick([[2, 1], [3, 1], [3, 2], [4, 1], [4, 2]] as const); return { l, j }; },
  scene: ({ l, j }) => {
    const P5 = scLocal(SD_Q);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, { k: 'arm3', joints: P5, width: 0.07 },
      ...[P5[1]!, P5[2]!, P5[3]!].map((p): El3 => ({ k: 'axis3', point: p, dir: [0, 0, 1], length: 2.2, role: 'accent' })),
      ...scLabels(P5),
      { k: 'text3', at: [-1.0, -1.4, 2.6], text: `A${sub(l)}${sub(j)}ξ${sub(j)}`, role: 'given', size: 20 },
    ], { distance: 8.5, target: [0.8, 0.6, 0.8], yaw: -1.0, pitch: 0.35 });
  },
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3].map(scJointCard) }),
  truth: (i) => sdMoves(i).map((k) => k - 1),
  reveal: (i) => sdMoves(i).map((k): El3 => ({ k: 'sphere3', c: k === 4 ? scQuill(scLocal(SD_Q)) : scLocal(SD_Q)[k]!, r: 0.25, role: 'truth', opacity: 0.5 })),
  hints: ({ l, j }) => [
    [ring3(scLocal(SD_Q)[j]!, 0.3)],
    [note3([-1.0, -1.4, 3.2], `only ${j} < k ≤ ${l}`)],
    [note3([-1.0, -1.4, 2.0], 'bracket with ξ_k')],
    [note3(ad3(scLocal(SD_Q)[3]!, [0, 0, 0.9]), 'slide ∥ all axes')],
  ],
  misconceptions: [
    { test: (p, i) => p.some((m) => m + 1 <= i.j || m + 1 > i.l), hint: () => [note3([-1.0, -1.4, 1.4], 'only joints j+1…l count')] },
    { test: (p) => p.includes(3), hint: () => [note3([-1.0, -1.4, 1.4], 'vertical slide commutes')] },
  ],
}));

// ═════════════ dynamics.scara-dynamics ═════════════
// Shoulder inertia M₁₁ = α + β + 2γ cos θ₂: largest stretched out, smallest folded.
interface SmI { al: number; be: number; ga: number }
const SM_X0 = -1, SM_W = 8, SM_B = -3.0, SM_K = 0.8;
const smV = ({ al, be, ga }: SmI, q2: number) => al + be + 2 * ga * Math.cos(q2 * DEG);
const smX = (q2: number) => SM_X0 + (SM_W * (q2 + 180)) / 360;
const smXs = xsOf(SM_X0, SM_X0 + SM_W, 25);
const smTruth = (i: SmI) => smXs.map((x) => cl(SM_B + SM_K * smV(i, ((x - SM_X0) / SM_W) * 360 - 180)));
P.push(defineProbe<SmI, number[]>({
  id: 'dynamics.scara-dynamics/shoulder-inertia', concept: 'dynamics.scara-dynamics', pattern: 'sketch-curve', prompt: 'Sketch M₁₁ as the elbow turns.', difficulty: 2,
  generate: (r) => ({ al: r.pick([2, 3]), be: r.pick([0.5, 1]), ga: r.pick([0.5, 0.75, 1]) }),
  scene: (i) => {
    const B: V2 = [-5.6, -1.2], pts = fk([1.3, 1.1], [20, 60], B).pts;
    return scene2([-7.5, -3.7, 7.5, 3.7], txt([-5.6, 3.0], 'top view', 'fixed', 14), armE(pts), ...rateCurl(pts[1]!, 1, 'accent', 'θ₂', 0.45),
      txt([-5.4, -2.4], `α = ${n(i.al)}, β = ${n(i.be)}`, 'given', 15), txt([-5.4, -3.1], `γ = ${n(i.ga)}`, 'given', 15),
      ...axes(SM_X0, SM_X0 + SM_W, SM_B, SM_B, 2.6, 'θ₂', 'M₁₁'),
      ...[-180, -90, 0, 90, 180].flatMap((a) => xTick(smX(a), SM_B, `${a}°`)),
      ...[1, 2, 3, 4, 5, 6].flatMap((v) => yTick(SM_X0, SM_B + SM_K * v, `${v}`)));
  },
  widget: () => ({ k: 'sketch', from: SM_X0, to: SM_X0 + SM_W, samples: 25, yMin: -3.2, yMax: 2.6 }),
  truth: smTruth,
  judge: sketchJudge(smTruth, () => 0.35),
  reveal: (i) => [plot((x) => SM_B + SM_K * smV(i, ((x - SM_X0) / SM_W) * 360 - 180), SM_X0, SM_X0 + SM_W, 'truth', 3, {}, 72), truthText([3.0, 3.2], 'α + β + 2γ cos θ₂', 17)],
  hints: (i) => [
    [ring([smX(0), SM_B + SM_K * smV(i, 0)], 0.4)],
    [note([3.0, 3.2], 'straight arm: most', 14)],
    [mark([smX(0), SM_B + SM_K * smV(i, 0)], '0°'), mark([smX(180), SM_B + SM_K * smV(i, 180)], '180°')],
    [mark([smX(90), SM_B + SM_K * smV(i, 90)], '90°')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, smXs.map((x) => SM_B + SM_K * smV(i, ((x - SM_X0) / SM_W) * 360))) < 0.35, hint: () => [note([3.0, 2.5], 'stretched out: mass farthest', 14)] },
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.4, hint: () => [note([3.0, 2.5], 'folding brings mass inward', 14)] },
  ],
}));

// The vertical slide carries only link 4: holding it takes m₄g, whatever links 1–2 weigh.
interface SfI { m: number[] }
P.push(defineProbe<SfI, number>({
  id: 'dynamics.scara-dynamics/slide-hold', concept: 'dynamics.scara-dynamics', pattern: 'set-value', prompt: 'Slide force needed to hold still?', difficulty: 2,
  generate: (r) => ({ m: [r.pick([3, 4]), r.pick([2, 3]), r.pick([0.5, 1, 1.5, 2])] }),
  scene: ({ m }) => {
    const base: V2 = [-4.0, -3.2], top: V2 = [-4.0, 0.6], el: V2 = [-0.8, 0.6], tip: V2 = [2.0, 0.6];
    return scene2([-7.5, -3.7, 7.5, 3.7], rect(-5.0, -3.6, -3.0, -3.2, 'fixed'),
      seg(base, top, 'given', 10), seg(top, el, 'given', 9), seg(el, tip, 'given', 8),
      seg([2.0, 1.6], [2.0, -1.4], 'accent', 6), rect(1.6, -1.9, 2.4, -1.4, 'accent'),
      txt([-2.4, 1.3], `m₁ = ${m[0]}`, 'given', 15), txt([0.6, 1.3], `m₂ = ${m[1]}`, 'given', 15), txt([3.4, -0.6], `m₄ = ${n(m[2]!)}`, 'accent', 15),
      txt([3.2, 1.6], 'slide (joint 4)', 'fixed', 13), arr([-6.6, 2.8], [-6.6, 1.8], 'accent', 'g = 10', 2.5));
  },
  widget: () => ({ k: 'value', min: 0, max: 100, step: 5, start: 50, display: 'slider' }),
  truth: ({ m }) => m[2]! * 10,
  reveal: ({ m }) => [truthArrow([2.9, -2.6], [2.9, -2.6 + 0.08 * m[2]! * 10], `${n(m[2]! * 10)} up`), truthText([5.2, 2.8], 'f₄ = m₄g', 20)],
  hints: ({ m }) => [
    [ring([2.0, -0.4], 0.6)],
    [note([5.2, 2.8], 'what rides it?', 14)],
    [note([5.2, 2.1], 'links 1, 2: base holds', 14)],
    [note([5.2, 1.4], `m₄ = ${n(m[2]!)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === (m[0]! + m[1]! + m[2]!) * 10, hint: () => [note([5.2, -2.6], 'links 1, 2 rest elsewhere', 14)] },
    { test: (p, { m }) => p === (m[1]! + m[2]!) * 10, hint: () => [note([5.2, -2.6], 'link 2 hangs on joint 2', 14)] },
  ],
}));

// SCARA Coriolis: only θ₂ appears in M, so C has entries only in the planar block (C₂₂ = 0).
const SC_NZ: [number, number][] = [[1, 1], [1, 2], [2, 1]];
const SC_Z: [number, number][] = [[2, 2], [3, 3], [1, 3], [3, 1], [4, 4], [2, 4], [4, 1], [3, 4], [1, 4]];
interface ScC { cells: [number, number][] }
const scIsNz = (c: readonly [number, number]) => SC_NZ.some(([a, b]) => a === c[0] && b === c[1]);
P.push(defineProbe<ScC, number[]>({
  id: 'dynamics.scara-dynamics/coriolis-cells', concept: 'dynamics.scara-dynamics', pattern: 'pick-picture', prompt: 'Which entries of C can be nonzero?', difficulty: 3,
  generate: (r) => { const k = r.int(1, 3); return { cells: r.shuffle([...r.shuffle([...SC_NZ]).slice(0, k), ...r.shuffle([...SC_Z]).slice(0, 4 - k)]) }; },
  scene: () => {
    const P5 = scLocal(SD_Q);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, { k: 'arm3', joints: P5, width: 0.07 },
      ...[P5[1]!, P5[2]!, P5[3]!].map((p): El3 => ({ k: 'axis3', point: p, dir: [0, 0, 1], length: 2.2, role: 'accent' })),
      ...scLabels(P5),
      { k: 'text3', at: [-1.0, -1.4, 2.6], text: 'M₁₁ = α + β + 2γ cos θ₂', role: 'given', size: 18 },
    ], { distance: 8.5, target: [0.8, 0.6, 0.8], yaw: -1.0, pitch: 0.35 });
  },
  widget: ({ cells }) => ({ k: 'pick', options: cells.map((c) => cellCard(4, c, 'C')) }),
  truth: ({ cells }) => cells.flatMap((c, m) => (scIsNz(c) ? [m] : [])),
  reveal: () => [t3([-1.0, -1.4, 2.0], 'C₁₁, C₁₂, C₂₁ ∝ γ sin θ₂', 'truth'), t3([-1.0, -1.4, 1.5], 'M varies: M₁₁, M₁₂, M₂₁', 'truth')],
  hints: () => {
    const P5 = scLocal(SD_Q);
    return [
      [ring3(P5[2]!, 0.3)],
      [note3([-1.0, -1.4, 3.2], 'only θ₂ varies M')],
      [note3(ad3(P5[3]!, [0, 0, 0.9]), 'wrist 3, slide 4: constant')],
      [note3([-1.0, -1.4, 1.6], 'M₂₂ = β: constant')],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.some((m) => i.cells[m]![0] > 2 || i.cells[m]![1] > 2), hint: () => [note3([-1.0, -1.4, 1.1], 'wrist, slide: M constant')] },
    { test: (p, i) => p.some((m) => i.cells[m]![0] === 2 && i.cells[m]![1] === 2), hint: () => [note3([-1.0, -1.4, 0.7], 'C needs M to vary')] },
  ],
}));

// SCARA inertia pattern (book numbering): only θ₂ moves mass apart, so only M₁₁, M₁₂, M₂₁ vary;
// the wrist couples to every turning joint through the constant δ, and the slide sees m₄ alone.
const SMP_V: [number, number][] = [[1, 1], [1, 2], [2, 1]];
const SMP_K: [number, number][] = [[2, 2], [1, 3], [2, 3], [3, 1], [3, 2], [3, 3], [4, 4]];
const SMP_Z: [number, number][] = [[1, 4], [2, 4], [3, 4], [4, 1], [4, 2], [4, 3]];
const smpIn = (set: readonly (readonly [number, number])[], c: readonly [number, number]) => set.some(([a, b]) => a === c[0] && b === c[1]);
interface SmpI { zero: boolean; cells: [number, number][] }
P.push(defineProbe<SmpI, number[]>({
  id: 'dynamics.scara-dynamics/m-pattern', concept: 'dynamics.scara-dynamics', pattern: 'pick-picture', prompt: 'Pick every entry of M that varies.', difficulty: 3,
  promptFor: (i) => (i.zero ? 'Pick every entry of M that is zero.' : 'Pick every entry of M that varies.'),
  generate: (r) => {
    const zero = r() < 0.45, k = r.int(1, 3), hit = zero ? SMP_Z : SMP_V, rest = zero ? [...SMP_V, ...SMP_K] : [...SMP_K, ...SMP_Z];
    return { zero, cells: r.shuffle([...r.shuffle([...hit]).slice(0, k), ...r.shuffle([...rest]).slice(0, 4 - k)]) };
  },
  scene: () => {
    const P5 = scLocal(SD_Q);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, { k: 'arm3', joints: P5, width: 0.07 },
      ...[P5[1]!, P5[2]!, P5[3]!].map((p): El3 => ({ k: 'axis3', point: p, dir: [0, 0, 1], length: 2.2, role: 'accent' })),
      ...scLabels(P5),
      { k: 'text3', at: [-1.0, -1.4, 2.6], text: 'M(θ), 4 × 4', role: 'given', size: 18 },
    ], { distance: 8.5, target: [0.8, 0.6, 0.8], yaw: -1.0, pitch: 0.35 });
  },
  widget: ({ cells }) => ({ k: 'pick', options: cells.map((c) => cellCard(4, c, 'M')) }),
  truth: ({ zero, cells }) => cells.flatMap((c, m) => (smpIn(zero ? SMP_Z : SMP_V, c) ? [m] : [])),
  reveal: ({ zero }) => [t3([-1.0, -1.4, 2.0], zero ? 'row, column 4: zero' : 'M₁₁, M₁₂, M₂₁: cos θ₂', 'truth'), t3([-1.0, -1.4, 1.5], 'wrist: δ, slide: m₄', 'truth')],
  hints: ({ zero }) => {
    const P5 = scLocal(SD_Q);
    return zero ? [
      [ring3(scQuill(P5), 0.35)],
      [note3(ad3(P5[3]!, [0, 0, 0.9]), 'slide: m₄ alone')],
      [note3([-1.0, -1.4, 2.0], 'wrist spin: δ always')],
      [note3([-1.0, -1.4, 1.5], 'turns all couple')],
    ] : [
      [ring3(P5[2]!, 0.3)],
      [note3([-1.0, -1.4, 2.0], 'only θ₂ moves mass')],
      [note3(ad3(P5[3]!, [0, 0, 0.9]), 'wrist spin: δ always')],
      [note3([-1.0, -1.4, 1.5], 'slide: m₄ alone')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.zero && p.some((m) => smpIn(SMP_K, i.cells[m]!) && (i.cells[m]![0] === 3 || i.cells[m]![1] === 3)), hint: () => [note3([-1.0, -1.4, 1.1], 'wrist couples through δ')] },
    { test: (p, i) => !i.zero && p.some((m) => smpIn(SMP_K, i.cells[m]!) && i.cells[m]![0] === 2 && i.cells[m]![1] === 2), hint: () => [note3([-1.0, -1.4, 1.1], 'M₂₂ = β never changes')] },
    { test: (p, i) => !i.zero && p.some((m) => !smpIn(SMP_V, i.cells[m]!) && (i.cells[m]![0] > 2 || i.cells[m]![1] > 2)), hint: () => [note3([-1.0, -1.4, 0.7], 'wrist, slide entries: constant')] },
    { test: (p, i) => p.some((m) => smpIn(SMP_V, i.cells[m]!)) && i.zero, hint: () => [note3([-1.0, -1.4, 0.7], 'planar joints always couple')] },
  ],
}));
