// Dynamics, part 2: rigid-body Newton–Euler, then the robot equation Mθ̈ + Cθ̇ + N = τ.
// Every probe is a picture: spinning bodies with ω / L / torque arrows, arms with joint-rate
// curls, energies as bars, inertia entries plotted against posture, and matrix-cell maps.
// Conventions: planar arms are drawn 2 world units per metre, angles in degrees counter-clockwise,
// g = 10 m/s² so the numbers stay clean. Two-link physics comes from @crucible/math (twoLink*).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG,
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
function optMis<I extends { answer: number }>(count: number, hint: (i: I, k: number) => El2[]) {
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
  judge: sketchJudge(flipTruth, () => 1.5),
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
function boxObl(h: V3, role: Role = 'given'): El2[] {
  const c = (sx: number, sy: number, sz: number) => obq([sx * h[0], sy * h[1], sz * h[2]]);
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
    [note([2.6, -2.2], 'extremes: stable', 15)],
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
  reveal: (i) => [truthArrow([0, 0], carT(i), 'ω × mv')],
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
    return [arr(i.Pc, a1, 'truth', 'f/m', 1.5), arr(a1, puTruth(i), 'truth', 'α × r', 1.5), truthArrow(i.Pc, puTruth(i), 'a_P')];
  },
  hints: (i) => [
    [ring(i.app, 0.4), ring(i.Pc, 0.4)],
    [arr(i.Pc, addP(i.Pc, puAc(i)), 'hint', 'f/m', 2)],
    [note([5, 2.3], `α = τ/I = ${n(puAlpha(i))}`, 15)],
    [seg([0, 0], i.Pc, 'hint', 1.5, { dash: true }), note([5, 1.6], 'spin adds α ⟂ r', 14)],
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
  misconceptions: optMis<MoveI>(4, (i, k) => [note([5, 1.0], i.kinds[k] === 'spin' ? 'net force: centre must move' : i.kinds[k] === 'slide' ? 'line misses c: it spins' : 'line through c: no spin', 14)]),
}));

// ═════════════ dynamics.newton-euler-spatial ═════════════
type FrameAns = 'body' | 'space' | 'both' | 'neither';
interface KeepI { ball: boolean; kinds: FrameAns[]; answer: number }
function keepCard(k: FrameAns): Scene2 {
  const blockAt = (c: V2, t: number): El2[] => [{ k: 'body', pose: { t: t * DEG, x: c[0], y: c[1] }, shape: [[-0.7, -0.45], [0.7, -0.45], [0.7, 0.45], [-0.7, 0.45]], role: 'fixed' }];
  const els: El2[] = [];
  if (k === 'body' || k === 'both') els.push(...blockAt([0.9, 0.3], 30), { k: 'frame', pose: { t: 30 * DEG, x: 0.9, y: 0.3 }, len: 0.8, role: 'given', label: 'B' });
  if (k === 'space' || k === 'both') els.push({ k: 'frame', pose: { t: 0, x: -1.6, y: -1.1 }, len: 0.8, role: 'given', label: 'S' });
  if (k === 'neither') els.push(txt([0, 0.2], 'neither', 'given', 22));
  els.push(txt([0, -1.9], k === 'body' ? 'body frame' : k === 'space' ? 'space frame' : k === 'both' ? 'both frames' : 'no frame', 'given', 15));
  return scene2([-2.6, -2.4, 2.6, 1.8], ...els);
}
P.push(defineProbe<KeepI, number>({
  id: 'dynamics.newton-euler-spatial/constant-inertia', concept: 'dynamics.newton-euler-spatial', pattern: 'pick-picture', prompt: 'In which frame is the inertia constant?', difficulty: 2,
  generate: (r) => {
    const ball = r() < 0.35, correct: FrameAns = ball ? 'both' : 'body';
    const { options, answer } = shuffled(r, correct, (['body', 'space', 'both', 'neither'] as FrameAns[]).filter((k) => k !== correct));
    return { ball, kinds: options, answer };
  },
  scene: ({ ball }) => {
    const els: El2[] = [{ k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 1, role: 'fixed', label: 'S' }];
    if (ball) {
      els.push(circ([0, 0], 1.6, 'given', { fill: true }), ...[0, 40, 80].map((a, k) => seg([0, 0], mulP(u(a), 1.6), k === 0 ? 'given' : 'fixed', k === 0 ? 2.5 : 1.2, { opacity: 1 - 0.3 * k })),
        ...curl([0, 0], 2.0, 20, 110, 'accent', 'spins'), txt([0, -2.4], 'ball, centre fixed', 'given', 14));
    } else {
      [0, 1, 2].forEach((k) => {
        const c: V2 = [-3.5 + 3.6 * k, -0.6 + 0.9 * k], t = 25 + 55 * k;
        els.push({ k: 'body', pose: { t: t * DEG, x: c[0], y: c[1] }, shape: [[-1.1, -0.5], [1.1, -0.5], [1.1, 0.5], [-1.1, 0.5]], role: k === 2 ? 'given' : 'fixed', opacity: k === 2 ? 1 : 0.5 },
          { k: 'frame', pose: { t: t * DEG, x: c[0], y: c[1] }, len: 0.7, role: 'given', opacity: k === 2 ? 1 : 0.5 } as El2);
      });
      els.push(txt([0, -2.9], 'drifts and spins', 'given', 15));
    }
    return scene2([-7, -3.6, 7, 3.6], ...els);
  },
  widget: ({ kinds }) => ({ k: 'choice', options: kinds.map(keepCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ ball }) => [truthText([4.8, 3.0], ball ? 'both stay constant' : 'only body frame', 17)],
  hints: ({ ball }) => [
    [ball ? ring([0, 0], 1.8) : ring([3.7, 1.2], 1.3)],
    [note([4.8, 3.0], 'inertia rides along', 15)],
    [note([4.8, 2.4], ball ? 'ball looks same' : 'in S it turns', 15)],
    [note([4.8, 1.8], ball ? 'centre never moves' : 'and it moves', 15)],
  ],
  misconceptions: optMis<KeepI>(4, (i, k) => [note([4.8, 1.2], i.kinds[k] === 'space' ? 'S sees it turn and move' : i.kinds[k] === 'neither' ? 'B rides with the body' : i.kinds[k] === 'both' ? 'S sees it turn' : 'a centred ball looks same', 14)]),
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
  reveal: (i) => [plot((x) => SP_B + SP_K * spI(i, x), SP_X0, SP_X1, 'truth', 3), truthText([2.5, 2.9], 'Ia cos²θ + Ib sin²θ', 15)],
  hints: (i) => [
    [ring([-4.8, -0.4], 1.6)],
    [note([2.5, 2.9], '2 bumps per turn', 15)],
    [seg([SP_X0, SP_B + SP_K * i.Ia], [SP_X1, SP_B + SP_K * i.Ia], 'hint', 1.5, { dash: true }), seg([SP_X0, SP_B + SP_K * i.Ib], [SP_X1, SP_B + SP_K * i.Ib], 'hint', 1.5, { dash: true })],
    [mark([SP_X0, cl(SP_B + SP_K * spI(i, SP_X0))]), mark([SP_X0 + 1, cl(SP_B + SP_K * spI(i, SP_X0 + 1))])],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, spXs.map(() => SP_B + SP_K * i.Ia)) < 0.65, hint: () => [note([2.5, 2.3], 'in space the plate turns', 14)] },
  ],
}));
function distinctPair(r: Rng): number[] { const a = r.shuffle([1, 2, 3]); return [a[0]!, a[1]!]; }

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

// The power of the velocity-product term: Vᵀ C V for the rigid body's C.
interface PowI { m: number; I: number[]; v: number[]; w: number[] }
const powC = ({ m, I, w }: PowI): number[][] => {
  const W = hat(w), Iw = w.map((x, k) => x * I[k]!), H = hat(Iw), C = Array.from({ length: 6 }, () => new Array(6).fill(0) as number[]);
  for (let a = 0; a < 3; a++) for (let b = 0; b < 3; b++) { C[a]![b] = cl(m * W[a]![b]!); C[a + 3]![b + 3] = cl(-H[a]![b]!); }
  return C;
};
const powV = (i: PowI) => [...i.v, ...i.w];
const powTruth = (i: PowI) => { const C = powC(i), V = powV(i); return cl(V.reduce((s, x, a) => s + x * C[a]!.reduce((t, y, b) => t + y * V[b]!, 0), 0)); };
P.push(defineProbe<PowI, number>({
  id: 'dynamics.newton-euler-mc/c-power', concept: 'dynamics.newton-euler-mc', pattern: 'set-value', prompt: 'Power of the C term: Vᵀ C V?', difficulty: 3,
  generate: (r) => ({ m: r.pick([1, 2]), I: r.shuffle([1, 2, 3]), v: [r.int(-1, 2), r.int(-1, 2), r.int(0, 1)], w: [r.pick([1, -1]), r.int(-1, 1), r.pick([1, 2])] }),
  scene: (i) => scene2([-7.5, -3.8, 7.5, 3.8],
    txt([-4.2, 3.35], 'C (6 × 6)', 'given', 18), mat([-6.2, 2.9], powC(i), 'given', 30),
    txt([4.2, 3.35], 'V = (v, ω)', 'accent', 18), mat([3.7, 2.9], powV(i).map((x) => [x]), 'accent', 30),
    txt([0, -3.3], 'power = V · (C V)', 'given', 16)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 6, display: 'slider' }),
  truth: powTruth,
  reveal: () => [truthText([5.4, -2.6], 'Vᵀ C V = 0', 20)],
  hints: (i) => {
    const C = powC(i), V = powV(i), CV = C.map((row) => cl(row.reduce((s, x, b) => s + x * V[b]!, 0)));
    return [
      [box([-1.6, 0.25], 8.6, 5.4)],
      [note([5.4, -2.0], 'C is skew', 15)],
      [note([5.4, -2.6], 'pairs cancel', 15)],
      [txt([-1.6, -2.6], `C V = (${CV.map((x) => n(x)).join(', ')})`, 'hint', 14)],
    ];
  },
  misconceptions: [{ test: (p) => p !== 0, hint: () => [note([5.4, -3.2], 'skew C: VᵀCV = 0', 14)] }],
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
  reveal: ({ q, j }) => { const { pts } = fk(L3, q); return [0, 1, 2].filter((k) => k >= j - 1).map((k) => seg(pts[k]!, pts[k + 1]!, 'truth', 6)); },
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
interface M11I { m2: number }
const M11X = (deg: number) => deg / 30, M11B = -3, M11K = 1.2;
const m11p = (m2: number): TwoLink => ({ ...TL, m2 });
const m11At = (m2: number, deg: number) => twoLinkM(m11p(m2), [0, deg * DEG])[0]![0]!;
const m11Xs = xsOf(-6, 6, 31);
const m11Truth = ({ m2 }: M11I) => m11Xs.map((x) => cl(M11B + M11K * m11At(m2, x * 30)));
P.push(defineProbe<M11I, number[]>({
  id: 'dynamics.manipulator-inertia/m11-vs-elbow', concept: 'dynamics.manipulator-inertia', pattern: 'sketch-curve', prompt: 'Sketch M₁₁ as the elbow folds.', difficulty: 3,
  generate: (r) => ({ m2: r.pick([1, 1.5, 2]) }),
  scene: ({ m2 }) => {
    const top = Math.ceil(m11At(m2, 0));
    return scene2([-7.6, -3.8, 7.6, 3.7],
      ...axes(-6, 6, M11B, M11B, 3.2, 'θ₂', 'M₁₁'), seg([0, M11B], [0, 3.0], 'fixed', 0.8, { dash: true, opacity: 0.6 }),
      ...[-180, -90, 90, 180].flatMap((d) => xTick(M11X(d), M11B, `${d}°`)), ...xTick(0, M11B, '0°'),
      ...Array.from({ length: top }, (_, k) => k + 1).flatMap((v) => yTick(-6, M11B + M11K * v, `${v}`)),
      pt([0, cl(M11B + M11K * m11At(m2, 0))], 'accent', 7, 'straight'), pt([M11X(90), cl(M11B + M11K * m11At(m2, 90))], 'accent', 7, 'bent 90°'),
      txt([-4.2, 3.3], `m₂ = ${n(m2)} kg`, 'given', 15));
  },
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 31, yMin: -3.2, yMax: 3.4 }),
  truth: m11Truth,
  reveal: ({ m2 }) => [plot((x) => M11B + M11K * m11At(m2, x * 30), -6, 6, 'truth', 3), truthText([4, 3.3], 'a + 2b cos θ₂', 16)],
  hints: ({ m2 }) => [
    [ring([0, cl(M11B + M11K * m11At(m2, 0))], 0.45)],
    [note([4, 3.3], 'folded: mass nearer', 14)],
    [mark([6, cl(M11B + M11K * m11At(m2, 180))], 'folded'), mark([-6, cl(M11B + M11K * m11At(m2, 180))])],
    [mark([M11X(-90), cl(M11B + M11K * m11At(m2, -90))]), note([4, 2.7], 'symmetric in θ₂', 14)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, m11Xs.map(() => m11Truth(i)[15]!)) < 0.8, hint: () => [note([4, 2.1], 'posture changes inertia', 14)] },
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
    const top = [-180, -135, -90, -45, 0, 45, 90, 135, 180].reduce((b, d) => (vpV(q2, d) > vpV(q2, b) ? d : b), 0);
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

// Pick the posture storing the most gravitational energy.
interface MostI { q: number[][]; answer: number }
P.push(defineProbe<MostI, number>({
  id: 'dynamics.robot-potential/most-energy', concept: 'dynamics.robot-potential', pattern: 'pick-picture', prompt: 'Which posture stores the most gravity energy?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q = [0, 1, 2, 3].map(() => [r.pick([-60, -30, 0, 30, 60, 90, 120]), r.pick([-120, -90, -45, 0, 45, 90, 120])]);
      const V = q.map(([a, b]) => vpV(b!, a!)), s = [...V].sort((x, y) => y - x);
      if (s[0]! - s[1]! >= 3) return { q, answer: V.indexOf(s[0]!) };
    }
  },
  scene: () => scene2([-7, -3.6, 7, 3.6],
    seg([-6.5, 0], [-2, 0], 'fixed', 1, { dash: true }), armE(arm2(40, -60, [-4.6, 0], 1.1)), arr([-6.3, 2.6], [-6.3, 1.4], 'accent', 'g', 2.5),
    txt([2.5, 1.2], 'equal masses', 'given', 17), txt([2.5, 0.4], 'centres mid-link', 'given', 17)),
  widget: ({ q }) => ({ k: 'choice', options: q.map(([a, b]) => armCard(a!, b!, [seg([-2.8, 0], [2.8, 0], 'fixed', 1, { dash: true }), arr([-2.5, 2.5], [-2.5, 1.7], 'accent', undefined, 2)], 1.2)) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [truthText([2.5, -1.4], `${LET[answer]}: centres highest`, 17)],
  hints: () => [
    [ring([-4.6, 0], 0.5)],
    [note([2.5, -0.6], 'V = Σ m g h', 16)],
    [note([2.5, -1.3], 'use link centres', 15)],
    [note([2.5, -2.0], 'not the tip', 15)],
  ],
  misconceptions: optMis<MostI>(4, () => [note([2.5, -2.7], 'add both centre heights', 14)]),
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
