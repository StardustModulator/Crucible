// Lie groups, part 2: one-forms and pull-backs; Lie groups and translations; Rⁿ, GL(n), SO(n), SE(3);
// left-invariant fields and Lie algebras (Rⁿ, gl(n), so(3), se(3)); one-parameter subgroups, exp and
// log (Rⁿ, matrices, SO(3), SE(3)); canonical coordinates.
// Pictures: planar poses SE(2) as frames, flows as dashed paths, brackets as commutator loops and
// arrows. Given rates / generators are violet (accent); the learner's guess is red.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Scene3, type ProbeDef, type Rng, type Pose2,
} from '../kit.ts';
import {
  cross, norm, mul, mulV, homog, rotX, rotY, rotZ, expSO3, expTwist, identity, frob, subM, addM, scaleM,
  angleDiff, wrap, rotOf, transOf, rotationAngle, type Mat, type Twist,
} from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box4 = readonly [number, number, number, number];
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const c2 = (a: V2): V2 => [cl(a[0]), cl(a[1])];
const add2 = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const sub2 = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mul2 = (a: V2, k: number): V2 => [a[0] * k, a[1] * k];
const len2 = (a: V2) => Math.hypot(a[0], a[1]);
const unit2 = (a: V2): V2 => mul2(a, 1 / (len2(a) || 1));
const cr2 = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const rot2v = (a: V2, t: number): V2 => [Math.cos(t) * a[0] - Math.sin(t) * a[1], Math.sin(t) * a[0] + Math.cos(t) * a[1]];
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const dist2 = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const xs = (a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => a + ((b - a) * i) / (k - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
/** Rejection sampling with a cap: the last attempt is returned if nothing passes. */
function tryGen<T>(r: Rng, make: () => T, ok: (x: T) => boolean, cap = 60): T {
  let x = make();
  for (let k = 0; k < cap && !ok(x); k++) x = make();
  return x;
}

const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, dash = false, closed = false, fill = false): El2 =>
  ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}), ...(closed ? { closed } : {}), ...(fill ? { fill } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', width = 2, dash = false, fill = false): El2 => ({ k: 'circle', c, r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcR = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', dash = false): El2 => ({ k: 'arc', c, r, a0, a1, role, ...(dash ? { dash } : {}) });
const rectP = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'accent', fill = true, width = 1.5): El2 => poly(rectP(x0, y0, x1, y1), role, width, false, true, fill);
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 30): El2 => ({ k: 'matrix', at, rows, role, cell });
const grid = (labels = 1): El2 => ({ k: 'grid', step: 1, role: 'fixed', labels });
const fr = (p: Pose2, role: Role = 'given', label?: string, len = 0.9, dash = false): El2 => ({ k: 'frame', pose: p, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const card = (view: Box4, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 22, role: Role = 'given'): Scene2 => card([-2.4, -1.1, 2.4, 1.1], txt([0, 0], s, size, role));
/** A curled arrow about c (counter-clockwise for s > 0). */
function spin(c: V2, s: number, role: Role = 'accent', r = 0.5, label?: string): El2[] {
  if (Math.abs(s) < 1e-9) return [];
  const a0 = 0.25 * PI, a1 = a0 + Math.sign(s) * 1.5 * PI, back = a1 - Math.sign(s) * 0.35;
  return [arcR(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(add2(c, mul2(u2(back), r)), add2(c, mul2(u2(a1), r)), role, undefined, 2.5),
    ...(label ? [txt([c[0], c[1] + r + 0.35], label, 15, role)] : [])];
}
/** A dashed path sampled from f on [a, b]. */
const pathE = (f: (s: number) => V2, a: number, b: number, role: Role = 'given', dash = true, N = 40, width = 2): El2 =>
  poly(xs(a, b, N).map((s) => c2(f(s))), role, width, dash);
/** Multiples of π as text: k·π/d. */
function piText(k: number, d = 1): string {
  if (k === 0) return '0';
  const g = (a: number, b: number): number => (b ? g(b, a % b) : Math.abs(a));
  const q = g(k, d), a = k / q, b = d / q, s = a < 0 ? '−' : '', A = Math.abs(a);
  return `${s}${A === 1 ? '' : A}π${b === 1 ? '' : `/${b}`}`;
}
const tup = (v: readonly (number | string)[]) => `(${v.map((x) => (typeof x === 'number' ? n(x) : x)).join(', ')})`;

// ── planar poses SE(2) ──
const pose = (tDeg: number, x: number, y: number): Pose2 => ({ t: tDeg * DEG, x, y });
const cmp = (a: Pose2, b: Pose2): Pose2 => { const q = rot2v([b.x, b.y], a.t); return { t: wrap(a.t + b.t), x: cl(a.x + q[0]), y: cl(a.y + q[1]) }; };
const inv2 = (a: Pose2): Pose2 => { const q = rot2v([-a.x, -a.y], -a.t); return { t: wrap(-a.t), x: cl(q[0]), y: cl(q[1]) }; };
const org = (a: Pose2): V2 => [a.x, a.y];
const act = (a: Pose2, q: V2): V2 => add2(org(a), rot2v(q, a.t));
const poseErr = (a: Pose2, b: Pose2) => dist2(org(a), org(b)) / 0.2 + angleDiff(a.t, b.t) / (10 * DEG);
const sameP = (a: Pose2, b: Pose2) => dist2(org(a), org(b)) < 0.25 && angleDiff(a.t, b.t) < 10 * DEG;
/** exp of a planar twist (v, ω) run for time s: the left-invariant flow from e. */
function expSE2(v: V2, w: number, s = 1): Pose2 {
  const th = w * s;
  if (Math.abs(w) < 1e-9) return { t: 0, x: cl(v[0] * s), y: cl(v[1] * s) };
  const S = Math.sin(th), C = 1 - Math.cos(th);
  return { t: wrap(th), x: cl((S * v[0] - C * v[1]) / w), y: cl((C * v[0] + S * v[1]) / w) };
}
/** log of a planar pose with |θ| < π: the twist (v, ω) with exp = g. */
function logSE2(g: Pose2): { v: V2; w: number } {
  const w = g.t;
  if (Math.abs(w) < 1e-9) return { v: [g.x, g.y], w: 0 };
  const S = Math.sin(w), C = 1 - Math.cos(w), D = (S * S + C * C) / (w * w);
  // V = (1/w)[[S, −C], [C, S]]; V⁻¹ = (1/(w D))[[S, C], [−C, S]] … divided by w²: solve directly
  const a = S / w, b = C / w;
  return { v: [cl((a * g.x + b * g.y) / D), cl((-b * g.x + a * g.y) / D)], w };
}

// ── 3D ──
const I4: Mat = homog(identity(3), [0, 0, 0]);
type Ax = 'x' | 'y' | 'z';
const AXV: Record<Ax, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const axisRot = (ax: Ax, a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
const v3 = (x: readonly number[]): V3 => [cl(x[0]!), cl(x[1]!), cl(x[2]!)];
const sc3 = (a: V3, k: number): V3 => [a[0] * k, a[1] * k, a[2] * k];
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const F3 = (g: Mat, role: Role = 'given', label?: string, len = 1, opacity?: number): El3 => ({ k: 'frame3', g, len, role, ...(label ? { label } : {}), ...(opacity !== undefined ? { opacity } : {}) });
const T3 = (at: V3, text: string, role: Role = 'given', size = 15): El3 => ({ k: 'text3', at, text, role, size });
const A3 = (from: V3, to: V3, role: Role = 'accent', label?: string, width?: number): El3 => ({ k: 'arrow3', from, to, role, ...(label ? { label } : {}), ...(width ? { width } : {}) });
const floor = (size = 4): El3 => ({ k: 'floor', size, step: 0.5 });
/** Thin x, y, z reference lines through 0 with labels (for arrows that may point below the floor). */
const axes3 = (L = 1.9): El3[] => (['x', 'y', 'z'] as Ax[]).flatMap((a): El3[] => [
  { k: 'axis3', point: [0, 0, 0], dir: AXV[a], length: 2 * L, role: a, width: 1.5 }, T3(sc3(AXV[a], L + 0.15), a, a, 15)]);
/** Points of a circular arc of the vector `p` turned about unit axis `w` from angle 0 to `th`. */
const turnPath = (w: V3, p: V3, th: number, N = 24): V3[] => xs(0, th, N).map((a) => v3(mulV(expSO3(w, a), p)));
const matErr = (A: Mat, B: Mat) => frob(subM(A, B));

/** Index-safe shuffle of option kinds; returns the order and where each kind went. */
function order<T>(r: Rng, kinds: readonly T[]): T[] { return r.shuffle([...kinds]); }

// ═════════════ lie.one-form ═════════════
// A covector at a point drawn as a short stack of level lines (closer lines = bigger covector).
function stack(c: V2, w: V2, role: Role = 'given', L = 0.75, width = 2): El2[] {
  const m = len2(w); if (m < 1e-9) return [pt(c, role, undefined, 3)];
  const k = unit2([-w[1], w[0]]), d = unit2(w), s = Math.max(0.1, Math.min(0.32, 0.3 / m));
  return [-1, 0, 1].map((j) => seg(c2(add2(add2(c, mul2(d, j * s)), mul2(k, -L / 2))), c2(add2(add2(c, mul2(d, j * s)), mul2(k, L / 2))), role, width));
}
interface Form1 { p: number; q: number; r: number; s: number }  // α = (p x + q y) dx + (r x + s y) dy
const formAt = (f: Form1, x: V2): V2 => [f.p * x[0] + f.q * x[1], f.r * x[0] + f.s * x[1]];
function lin(a: number, b: number): string {        // a x + b y
  const t: string[] = [];
  const term = (c: number, v: string) => { if (!c) return; const s = c < 0 ? '−' : '+', A = Math.abs(c); t.push(`${s}${A === 1 ? '' : A}${v}`); };
  term(a, 'x'); term(b, 'y');
  if (!t.length) return '0';
  let out = t.join(' ').replace(/^\+/, '').replace(/ ([+−])/g, ' $1 ');
  out = out.replace(/^−/, '−');
  return out;
}
const formText = (f: Form1) => {
  const A = lin(f.p, f.q), B = lin(f.r, f.s);
  const wrap1 = (s: string) => (s.includes(' ') ? `(${s})` : s);
  const a = A === '0' ? '' : `${wrap1(A)} dx`;
  if (B === '0') return a || '0';
  const b = wrap1(B);
  if (!a) return `${b} dy`;
  return b.startsWith('−') ? `${a} − ${b.slice(1)} dy` : `${a} + ${b} dy`;
};
const stackField = (f: (x: V2) => V2, box4: Box4, step = 1, role: Role = 'fixed', L = 0.55): El2[] => {
  const out: El2[] = [];
  for (let x = Math.ceil(box4[0] / step) * step; x <= box4[2] + 1e-9; x += step) for (let y = Math.ceil(box4[1] / step) * step; y <= box4[3] + 1e-9; y += step) out.push(...stack([x, y], f([x, y]), role, L, 1.5));
  return out;
};

interface OF { f: Form1; p: V2 }
P.push(defineProbe<OF, V2>({
  id: 'lie.one-form/zero-arrow', concept: 'lie.one-form', pattern: 'place-vector', prompt: 'Draw an arrow α reads as zero.', difficulty: 2,
  generate: (r) => tryGen(r, () => {
    const f: Form1 = r.pick([{ p: 0, q: 1, r: -1, s: 0 }, { p: 0, q: 1, r: 1, s: 0 }, { p: 1, q: 0, r: 0, s: 1 }, { p: 0, q: 1, r: 0, s: 0 }, { p: 1, q: 1, r: 0, s: 1 }, { p: 0, q: -1, r: 1, s: 1 }]);
    return { f, p: [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])] as V2 };
  }, ({ f, p }) => { const w = formAt(f, p); if (len2(w) < 0.9) return false; const k = unit2([-w[1], w[0]]); return Math.abs(cr2(k, unit2([1, -1]))) > 0.45; }),
  scene: ({ f, p }) => scene2([-4.2, -3.4, 4.2, 3.4],
    ...stackField((x) => formAt(f, x), [-4, -3, 4, 2], 1, 'fixed'),
    ...stack(p, formAt(f, p), 'accent', 1.1, 2.5),
    pt(p, 'accent', undefined, 5),
    txt([0, 2.95], `α = ${formText(f)}`, 20)),
  widget: ({ f, p }) => ({ k: 'vector', from: p, start: c2(add2(p, mul2(unit2(formAt(f, p)), 1))), snap: 0.25 }),
  truth: ({ f, p }) => { const w = formAt(f, p), k = unit2([-w[1], w[0]]), t = add2(p, mul2(k, 1.5)); return c2(Math.abs(t[0]) < 4 && Math.abs(t[1]) < 3.2 ? t : add2(p, mul2(k, -1.5))); },
  judge: (q, { f, p }) => {
    const d = sub2(q, p), w = formAt(f, p), k = unit2([-w[1], w[0]]);
    if (len2(d) < 0.45) return { ok: false, err: 1 };
    const e = Math.abs(cr2(unit2(d), k));
    return { ok: e <= Math.sin(10 * DEG), err: e };
  },
  live: ({ p }, q) => (dist2(q, p) < 0.2 ? [] : [txt(add2(q, [0, 0.4]), 'α(v) = ?', 13, 'pred')]),
  reveal: ({ f, p }) => { const w = formAt(f, p), k = unit2([-w[1], w[0]]); return [truthArrow(p, c2(add2(p, mul2(k, 1.5))), 'α = 0'), truthArrow(p, c2(add2(p, mul2(k, -1.5))))]; },
  hints: ({ f, p }) => { const w = formAt(f, p), k = unit2([-w[1], w[0]]); return [
    [ring(p, 0.75)],
    [note(add2(p, [0, 0.95]), 'crosses no line')],
    [seg(c2(add2(p, mul2(k, -2.2))), c2(add2(p, mul2(k, 2.2))), 'hint', 1.5, true)],
    [nudge(p, c2(add2(p, mul2(unit2(w), 0.9))), 'reads > 0')],
  ]; },
  misconceptions: [{ test: (q, { f, p }) => { const d = sub2(q, p); return len2(d) > 0.3 && Math.abs(cr2(unit2(d), unit2(formAt(f, p)))) < 0.3; }, hint: ({ p }) => [note(add2(p, [0, -0.9]), 'along the lines, not across')] }],
}));

// Which one-forms are df for some f: equal cross terms (q = r).
const FORM_POOL: Form1[] = [
  { p: 0, q: 1, r: 1, s: 0 }, { p: 0, q: 1, r: -1, s: 0 }, { p: 1, q: 0, r: 0, s: 1 }, { p: 0, q: -1, r: 1, s: 0 },
  { p: 2, q: 1, r: 1, s: 0 }, { p: 1, q: 2, r: 0, s: 1 }, { p: 0, q: 0, r: 1, s: 0 }, { p: 1, q: 0, r: 0, s: -1 },
  { p: 0, q: 2, r: 2, s: 0 }, { p: 1, q: -1, r: 1, s: 0 },
];
const exact = (f: Form1) => f.q === f.r;
const formCard = (f: Form1): Scene2 => card([-2.8, -1.7, 2.8, 2.5],
  ...stackField((x) => formAt(f, [x[0] / 1.2, x[1] / 1.2]), [-1.8, -1.2, 1.8, 1.2], 1.2, 'given', 0.6),
  txt([0, 2.1], formText(f), 15, 'accent'));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.one-form/exact-pick', concept: 'lie.one-form', pattern: 'pick-picture', prompt: 'Pick every form that is some df.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ids: r.shuffle(Array.from({ length: FORM_POOL.length }, (_, k) => k)).slice(0, 4) }),
    ({ ids }) => { const e = ids.filter((k) => exact(FORM_POOL[k]!)).length; return e >= 1 && e <= 3; }),
  scene: () => scene2([-5, -2.6, 5, 2.6],
    txt([0, 1.6], 'df = f_x dx + f_y dy', 24),
    txt([-0.6, 0.2], 'a dx + b dy', 22, 'accent'), txt([1.1, 0.2], '= df ?', 22),
    ...stackField((x) => [x[1], x[0]], [-4.4, -1.6, -2.4, 1.6], 1, 'fixed', 0.5), txt([-3.4, -2.2], 'd(xy)', 15, 'fixed'),
    txt([3.4, -1.3], '∂(f_x)/∂y = ∂(f_y)/∂x', 15, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => formCard(FORM_POOL[k]!)) }),
  truth: ({ ids }) => ids.map((k, j) => (exact(FORM_POOL[k]!) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ids }) => [truthText([0, -2.25], ids.map((k, j) => `${String.fromCharCode(65 + j)}${exact(FORM_POOL[k]!) ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => [
    [box([-0.6, 0.2], 2.8, 0.7)],
    [note([0.4, -0.7], 'a = f_x, b = f_y', 15)],
    [box([3.4, -1.3], 3.0, 0.6), note([3.4, -0.7], 'mixed partials', 14)],
    [note([0.4, -1.6], '∂a/∂y = ∂b/∂x ?', 16)],
  ],
  misconceptions: [{ test: (p, { ids }) => p.some((j) => { const f = FORM_POOL[ids[j]!]!; return f.q === -f.r && f.q !== 0; }), hint: () => [note([0.4, -2.3], 'y dx − x dy: no f', 15)] }],
}));

// ═════════════ lie.pullback-one-form ═════════════
interface PB { a: number; t0: number; u: number; w: number }
const pbAns = ({ a, t0, u, w }: PB) => u + 2 * a * t0 * w;
P.push(defineProbe<PB, number>({
  id: 'lie.pullback-one-form/curve-coefficient', concept: 'lie.pullback-one-form', pattern: 'set-value', prompt: 'Set the dt coefficient of F*β.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ a: r.pick([1, 0.5, -0.5]), t0: r.pick([-1, 0.5, 1, 1.5]), u: r.pick([0, 0, 1]), w: r.pick([1, 2, -1]) }), (i) => pbAns(i) !== 0 && Math.abs(pbAns(i)) <= 6),
  scene: (i) => {
    const { a, t0 } = i, F = (t: number): V2 => [t, a * t * t], q = F(t0), v: V2 = [1, 2 * a * t0];
    const beta = `β = ${i.u ? (i.w === 1 ? 'dx + dy' : i.w === -1 ? 'dx − dy' : `dx + ${i.w} dy`) : (i.w === 1 ? 'dy' : i.w === -1 ? '−dy' : `${i.w} dy`)}`;
    return scene2([-4.6, -3.6, 4.6, 3.6],
      grid(2),
      ...stackField(() => [i.u, i.w], [-4, -3, 4, 3], 2, 'fixed', 0.7),
      pathE(F, -2.4, 2.4, 'given', false, 50, 2.5), txt([2.4, -3.1], `F(t) = (t, ${a === 1 ? '' : n(a)}t^2)`, 16),
      pt(q, 'given', `t = ${n(t0)}`, 6),
      arr(q, c2(add2(q, v)), 'accent', 'F′(t)', 3),
      txt([-3.6, 3.1], beta, 20));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: pbAns,
  reveal: (i) => [truthText([2.4, 3.1], `F*β = ${n(pbAns(i))} dt`, 18)],
  hints: (i) => { const q: V2 = [i.t0, i.a * i.t0 * i.t0], v: V2 = [1, 2 * i.a * i.t0]; return [
    [ring(q, 0.55)],
    [note([2.4, 2.4], 'β reads F′(t)', 16)],
    [arr(q, c2(add2(q, [1, 0])), 'hint', 'dx: 1'), arr(c2(add2(q, [1, 0])), c2(add2(q, v)), 'hint', `dy: ${n(v[1])}`)],
    [note([2.4, 1.7], `F′ = (1, ${n(v[1])})`, 16)],
  ]; },
  misconceptions: [
    { test: (p, i) => p === i.u + i.w && i.u + i.w !== pbAns(i), hint: () => [note([2.4, 1.0], 'dy picks up dy/dt', 15)] },
    { test: (p, i) => p === i.u + i.a * i.t0 * i.t0 * i.w && p !== pbAns(i), hint: () => [note([2.4, 1.0], 'rate, not height', 15)] },
  ],
}));

// Fields push forward only along invertible maps; forms pull back along any map.
const PB_OPTS = ['fields forward', 'forms back', 'both', 'neither'] as const;
P.push(defineProbe<{ ord: string[]; dx: number }, number>({
  id: 'lie.pullback-one-form/forms-back', concept: 'lie.pullback-one-form', pattern: 'pick-picture', prompt: 'Which moves along this squashing map?', difficulty: 3,
  generate: (r) => ({ ord: order(r, PB_OPTS), dx: r.pick([0.6, 1, -0.8]) }),
  scene: ({ dx }) => {
    const p: V2 = [0.5, 2.4], q: V2 = [0.5, 0.8];
    return scene2([-4.5, -3, 4.5, 3.4],
      rect(-3.5, 0, 3.5, 3.2, 'fixed', true, 1), txt([-2.8, 2.8], 'M = plane', 14, 'fixed'),
      seg([-3.5, -1.8], [3.5, -1.8], 'given', 2.5), txt([-2.8, -2.4], 'N = line', 14, 'fixed'),
      arr([-3.9, 1.6], [-3.9, -1.4], 'fixed', 'F', 2), txt([3.0, -1.1], 'F(x, y) = x', 14, 'fixed'),
      pt(p, 'given', 'p'), pt(q, 'given', 'q'),
      arr(p, [p[0] + dx, p[1] + 0.5], 'accent', 'X(p)'), arr(q, [q[0] - dx, q[1] + 0.5], 'accent', 'X(q)'),
      seg(p, [p[0], -1.8], 'fixed', 1, true), pt([p[0], -1.8], 'given', 'F(p) = F(q)'),
      arr([p[0], -1.8], [p[0] + dx, -1.8], 'accent'), arr([p[0], -1.8], [p[0] - dx, -1.8], 'accent'));
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 20)) }),
  truth: ({ ord }) => ord.indexOf('forms back'),
  reveal: () => [truthText([0, -2.7], 'β ∘ F_*: always defined', 16), ...stackField(() => [1, 0], [-3, 0.4, 3, 2.8], 1.2, 'truth', 0.5)],
  hints: ({ dx }) => [
    [ring([0.5, -1.8], 0.6)],
    [note([2.6, -0.6], 'two arrows here', 15)],
    [note([-1.9, -0.7], 'pushing needs F⁻¹', 15)],
    [note([2.6, 1.6], 'a form only measures', 14), ...stack([-2.4, 1.6], [1, 0], 'hint', 0.6), arr([-2.4, 1.6], [-2.4 + dx, 2.1], 'hint')],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'fields forward' || ord[p] === 'both', hint: () => [note([2.6, -0.6], 'which arrow at F(p)?', 15)] }],
}));

// ═════════════ lie.lie-group ═════════════
type LGK = 'circle' | 'plane' | 'torus' | 'so3' | 'eight' | 'segment' | 'branch';
const LG_OK: Record<LGK, boolean> = { circle: true, plane: true, torus: true, so3: true, eight: false, segment: false, branch: false };
function lgCard(k: LGK): Scene2 {
  const V: Box4 = [-2.4, -1.6, 2.4, 1.6];
  switch (k) {
    case 'circle': return card(V, circ([0, -0.1], 1.1, 'given', 2.5), pt([1.1, -0.1], 'accent', 'e', 5), txt([0, 1.35], 'angles', 16));
    case 'plane': return card(V, rect(-1.6, -1.2, 1.6, 0.9, 'fixed', true, 1), arr([0, -0.15], [1, 0.4], 'accent'), arr([0, -0.15], [-0.9, -0.8], 'accent'), txt([0, 1.35], 'R² with +', 16));
    case 'torus': return card(V, { k: 'circle', c: [0, -0.15], r: 1.2, role: 'given', width: 2.5 }, poly(xs(0, 2 * PI, 40).map((t) => c2([0.55 * Math.cos(t), -0.15 + 0.32 * Math.sin(t)])), 'given', 2, false, true), txt([0, 1.35], 'circle × circle', 16));
    case 'so3': return card(V, circ([0, -0.15], 1.1, 'given', 2.5), poly(xs(0, 2 * PI, 40).map((t) => c2([1.1 * Math.cos(t), -0.15 + 0.35 * Math.sin(t)])), 'fixed', 1.5, true, true), arr([0, -0.15], [0.7, 0.3], 'accent'), txt([0, 1.35], 'SO(3)', 16));
    case 'eight': return card(V, poly(xs(0, 2 * PI, 60).map((t) => c2([1.5 * Math.sin(t), -0.15 + 0.8 * Math.sin(t) * Math.cos(t)])), 'given', 2.5, false, true), txt([0, 1.35], 'figure eight', 16));
    case 'segment': return card(V, seg([-1.4, -0.15], [1.4, -0.15], 'given', 3), pt([-1.4, -0.15], 'given', '0', 5), pt([1.4, -0.15], 'given', '1', 5), txt([0, 1.35], '[0, 1]', 16));
    case 'branch': return card(V, seg([0, -0.2], [0, -1.3], 'given', 3), seg([0, -0.2], [-1, 0.7], 'given', 3), seg([0, -0.2], [1, 0.7], 'given', 3), txt([0, 1.35], 'letter Y', 16));
  }
}
const LGK_ALL: LGK[] = ['circle', 'plane', 'torus', 'so3', 'eight', 'segment', 'branch'];
P.push(defineProbe<{ ks: LGK[] }, number[]>({
  id: 'lie.lie-group/which-groups', concept: 'lie.lie-group', pattern: 'pick-picture', prompt: 'Pick every Lie group.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle([...LGK_ALL]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => LG_OK[k]).length; return g >= 1 && g <= 3; }),
  scene: () => {
    const g = 0.9, h = 1.7;
    return scene2([-5, -3, 5, 3],
      circ([-1.5, 0], 2.2, 'given', 2.5), pt([0.7, 0], 'fixed', 'e', 5), pt(c2(add2([-1.5, 0], mul2(u2(g), 2.2))), 'accent', 'g'), pt(c2(add2([-1.5, 0], mul2(u2(h), 2.2))), 'given', 'h'),
      pt(c2(add2([-1.5, 0], mul2(u2(g + h), 2.2))), 'given', 'gh'),
      txt([3.2, 1.2], 'group', 18), txt([3.2, 0.3], '+ smooth', 18), txt([3.2, -0.6], 'gh, g⁻¹ smooth', 15, 'fixed'));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(lgCard) }),
  truth: ({ ks }) => ks.map((k, j) => (LG_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, -2.5], ks.map((k, j) => `${String.fromCharCode(65 + j)}${LG_OK[k] ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => [
    [box([3.2, 0.75], 2.6, 1.6)],
    [note([3.2, -1.4], 'smooth everywhere', 14)],
    [note([3.2, -2.0], 'no ends, crossings', 14)],
    [poly(xs(0, 2 * PI, 40).map((t) => c2([-1.5 + 0.7 * Math.sin(t), -2.3 + 0.35 * Math.sin(t) * Math.cos(t)])), 'hint', 2, false, true), ring([-1.5, -2.3], 0.25), note([0.4, -2.4], 'not smooth here', 13)],
  ],
}));

// Multiplication is smooth: nudge g, and gh slides by the same small turn.
interface LG2 { a: number; b: number; d: number }
P.push(defineProbe<LG2, number>({
  id: 'lie.lie-group/smooth-product', concept: 'lie.lie-group', pattern: 'set-angle', prompt: 'g turns a bit more: where is gh?', difficulty: 2,
  generate: (r) => ({ a: r.pick([20, 35, 50]), b: r.pick([70, 100, 130]), d: r.pick([25, 35, -25, -30]) }),
  scene: ({ a, b, d }) => {
    const R = 2.6, at = (deg: number): V2 => c2(mul2(u2(deg * DEG), R));
    return scene2([-4.6, -3.4, 4.6, 3.4],
      circ([0, 0], R, 'given', 2.5), pt([R, 0], 'fixed', 'e', 5),
      pt(at(a), 'accent', 'g'), pt(at(b), 'given', 'h'), pt(at(a + b), 'given', 'gh', 5),
      arcR([0, 0], R + 0.35, Math.min(a, a + d) * DEG, Math.max(a, a + d) * DEG, 'accent'),
      arr(c2(mul2(u2((a + d * 0.7) * DEG), R + 0.35)), c2(mul2(u2((a + d) * DEG), R + 0.35)), 'accent'),
      pt(at(a + d), 'accent', 'g′', 5),
      txt([-3.3, 2.9], 'SO(2)', 16, 'fixed'));
  },
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2.6, start: -PI / 2, snap: 5 * DEG }),
  truth: ({ a, b, d }) => wrap((a + b + d) * DEG),
  live: (_i, p) => [pt(c2(mul2(u2(p), 2.6)), 'pred', 'g′h', 6)],
  reveal: ({ a, b, d }) => [truthPoint(c2(mul2(u2((a + b + d) * DEG), 2.6)), 'g′h'), arcR([0, 0], 2.25, Math.min(a + b, a + b + d) * DEG, Math.max(a + b, a + b + d) * DEG, 'truth')],
  hints: ({ a, b, d }) => [
    [ring(c2(mul2(u2((a + d / 2) * DEG), 2.6)), 0.6)],
    [note([0, 0.4], 'gh moves too', 16)],
    [arcR([0, 0], 2.0, Math.min(a + b, a + b + 2 * d) * DEG, Math.max(a + b, a + b + 2 * d) * DEG, 'hint')],
    [note([0, -0.4], `turn gh by ${Math.abs(d)}°`, 15)],
  ],
  misconceptions: [{ test: (p, { a, b }) => angleDiff(p, (a + b) * DEG) < 6 * DEG, hint: () => [note([0, -1.1], 'g moved, so gh moves', 15)] }],
}));

// ═════════════ lie.translations ═════════════
const VIEW_SE2: Box4 = [-6.5, -4.6, 6.5, 4.6];
/** Where an untouched frame widget waits: an empty corner, so it hides no given frame. */
const PARK: Pose2 = { t: 0, x: -5.5, y: -3.5 };
const inView = (p: Pose2, m = 0.6) => Math.abs(p.x) <= VIEW_SE2[2] - m - 0.4 && Math.abs(p.y) <= VIEW_SE2[3] - m;
interface TR { g: Pose2; h: Pose2 }
const genTR = (r: Rng): TR => tryGen(r, () => ({
  g: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)),
  h: pose(r.pick([0, 90, -90]), r.int(-2, 2), r.int(-2, 2)),
}), ({ g, h }) => {
  const gh = cmp(g, h), hg = cmp(h, g);
  return inView(gh) && inView(hg) && len2(org(g)) >= 1.5 && len2(org(h)) >= 1 && dist2(org(gh), org(hg)) > 1.2
    && dist2(org(gh), org(h)) > 1 && dist2(org(hg), org(h)) > 1 && dist2(org(g), org(h)) > 1.2;
});
const trScene = ({ g, h }: TR, extra: El2[] = []) => scene2(VIEW_SE2, grid(2),
  fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8), fr(g, 'accent', 'g'), fr(h, 'given', 'h'), ...extra);
P.push(defineProbe<TR, Pose2>({
  id: 'lie.translations/left-se2', concept: 'lie.translations', pattern: 'place-frame', prompt: 'Where does L_g send the pose h?', difficulty: 3,
  generate: genTR,
  scene: (i) => trScene(i, [txt([-4.5, 4.05], 'L_g(h) = g·h', 22)]),
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ g, h }) => cmp(g, h),
  reveal: ({ g, h }) => [truthFrame(cmp(g, h), 'gh')],
  hints: ({ g, h }) => { const gh = cmp(g, h); return [
    [ring(org(h), 0.5), ring(org(g), 0.5)],
    [arr([0, 0], org(h), 'hint', 'h from e')],
    [circ(org(gh), 1.4, 'hint', 2, true)],
    [arr(org(g), org(gh), 'hint', 'h seen by g')],
  ]; },
  misconceptions: [
    { test: (p, { g, h }) => sameP(p, cmp(h, g)), hint: () => [note([3.2, 4.1], 'that is h·g', 15)] },
    { test: (p, { g, h }) => dist2(org(p), add2(org(g), org(h))) < 0.3, hint: () => [note([3.2, 4.1], 'turn h’s offset by g', 15)] },
  ],
}));
P.push(defineProbe<TR, Pose2>({
  id: 'lie.translations/right-se2', concept: 'lie.translations', pattern: 'place-frame', prompt: 'Where does R_g send the pose h?', difficulty: 3,
  generate: genTR,
  scene: (i) => trScene(i, [fr(cmp(i.g, i.h), 'given', 'L_g(h)', 0.8, true), txt([-4.5, 4.05], 'R_g(h) = h·g', 22)]),
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ g, h }) => cmp(h, g),
  reveal: ({ g, h }) => [truthFrame(cmp(h, g), 'hg')],
  hints: ({ g, h }) => { const hg = cmp(h, g); return [
    [ring(org(h), 0.5), ring(org(g), 0.5)],
    [arr([0, 0], org(g), 'hint', 'g from e')],
    [circ(org(hg), 1.4, 'hint', 2, true)],
    [arr(org(h), org(hg), 'hint', 'g seen by h')],
  ]; },
  misconceptions: [
    { test: (p, { g, h }) => sameP(p, cmp(g, h)), hint: () => [note([3.2, 4.1], 'that is g·h', 15)] },
    { test: (p, { g, h }) => dist2(org(p), add2(org(g), org(h))) < 0.3, hint: () => [note([3.2, 4.1], 'turn g’s offset by h', 15)] },
  ],
}));

// ═════════════ lie.translations-commute ═════════════
interface TC { g: Pose2; k: Pose2; h: Pose2 }
P.push(defineProbe<TC, Pose2>({
  id: 'lie.translations-commute/both-orders', concept: 'lie.translations-commute', pattern: 'place-frame', prompt: 'Right by h, then left by g: where?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-2, 2)),
    k: pose(r.pick([0, 90]), r.int(-4, -1), r.int(-3, 0)),
    h: pose(r.pick([0, 90, -90]), ...r.pick([[2, 0], [2, 1], [1, 2], [0, 2], [-1, 2]] as [number, number][])),
  }), ({ g, k, h }) => {
    const gk = cmp(g, k), kh = cmp(k, h), gkh = cmp(gk, h);
    return [gk, kh, gkh].every((p) => inView(p)) && dist2(org(gk), org(k)) > 1.5 && dist2(org(kh), org(k)) > 1.4 && dist2(org(gkh), org(kh)) > 1.5 && dist2(org(gkh), org(gk)) > 1.4 && len2(org(gkh)) > 1.2;
  }),
  scene: ({ g, k, h }) => {
    const gk = cmp(g, k), kh = cmp(k, h), gkh = cmp(gk, h);
    return scene2(VIEW_SE2, grid(2),
      fr(k, 'given', 'k'), fr(gk, 'fixed', 'gk', 0.8), fr(gkh, 'fixed', 'gkh', 0.8), fr(kh, 'given', 'kh'),
      arr(org(k), org(gk), 'fixed', 'L_g', 1.8), arr(org(gk), org(gkh), 'fixed', 'R_h', 1.8),
      arr(org(k), org(kh), 'accent', 'R_h', 2.5),
      txt([-4.3, 4.05], 'L_g ∘ R_h (k) = ?', 22));
  },
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ g, k, h }) => cmp(g, cmp(k, h)),
  reveal: ({ g, k, h }) => [truthFrame(cmp(g, cmp(k, h)), 'g(kh)'), truthText([3.6, 4.1], 'g(kh) = (gk)h', 17)],
  hints: ({ g, k, h }) => { const gkh = cmp(cmp(g, k), h); return [
    [box([-4.65, 4.12], 3.6, 0.85)],
    [note([3.6, 4.1], 'g on the left', 15)],
    [circ(org(gkh), 1.4, 'hint', 2, true)],
    [note([3.6, 3.4], 'g(kh) = (gk)h ?', 15)],
  ]; },
  misconceptions: [{ test: (p, { g, k, h }) => sameP(p, cmp(cmp(k, h), g)), hint: () => [note([3.6, 3.4], 'g multiplies on the left', 15)] }],
}));

type GK = 'so2' | 'so3' | 'se2' | 'gl2';
function groupCard(k: GK): Scene2 {
  const V: Box4 = [-2.4, -1.6, 2.4, 1.6];
  switch (k) {
    case 'so2': return card(V, circ([0, -0.2], 1, 'given', 2.5), arr([0, -0.2], [0.7, 0.5], 'accent'), ...spin([0, -0.2], 1, 'accent', 0.45), txt([0, 1.3], 'SO(2) turns', 15));
    case 'so3': return card(V, circ([0, -0.2], 1, 'given', 2.5), poly(xs(0, 2 * PI, 36).map((t) => c2([Math.cos(t), -0.2 + 0.3 * Math.sin(t)])), 'fixed', 1.5, true, true), arr([0, -0.2], [0.4, 0.6], 'accent'), txt([0, 1.3], 'SO(3)', 15));
    case 'se2': return card(V, rect(-1.8, -1.4, 1.8, 0.9, 'fixed', true, 1), fr({ t: 0, x: -1, y: -0.9 }, 'given', undefined, 0.6), fr({ t: 0.9, x: 0.7, y: -0.5 }, 'given', undefined, 0.6), txt([0, 1.3], 'SE(2) poses', 15));
    case 'gl2': return card(V, poly([[-1, -1.2], [0.4, -1.2], [1.2, 0.5], [-0.2, 0.5]], 'accent', 2, false, true, true), poly(rectP(-1, -1.2, 0.4, 0.2), 'fixed', 1.5, true, true), txt([0, 1.3], 'GL(2)', 15));
  }
}
P.push(defineProbe<{ ord: GK[] }, number>({
  id: 'lie.translations-commute/abelian-pick', concept: 'lie.translations-commute', pattern: 'pick-picture', prompt: 'In which group is L_g = R_g always?', difficulty: 2,
  generate: (r) => ({ ord: order(r, ['so2', 'so3', 'se2', 'gl2'] as GK[]) }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.8], 'L_g(x) = g·x', 24), txt([0, 0.6], 'R_g(x) = x·g', 24), txt([0, -0.8], 'same for all g, x?', 18, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(groupCard) }),
  truth: ({ ord }) => ord.indexOf('so2'),
  reveal: () => [truthText([0, -2.1], 'turns commute: SO(2)', 18)],
  hints: () => [
    [box([0, 1.2], 4.6, 2.2)],
    [note([0, -1.6], 'needs gx = xg', 16)],
    [note([-3, -2.4], 'commutative group', 15)],
    [fr({ t: PI / 2, x: 2.2, y: -2.2 }, 'hint', 'gh', 0.6), fr({ t: PI / 2, x: 3.6, y: -1.6 }, 'hint', 'hg', 0.6), note([3.4, -2.8], 'SE(2): differ', 13)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'se2' || ord[p] === 'gl2' || ord[p] === 'so3', hint: () => [note([0, -2.4], 'find g, x with gx ≠ xg', 15)] }],
}));

// ═════════════ lie.rn-group ═════════════
interface RT { x: V2; v: V2 }
P.push(defineProbe<RT, V2>({
  id: 'lie.rn-group/translate', concept: 'lie.rn-group', pattern: 'place-point', prompt: 'Where does translating by v send x?', difficulty: 1,
  generate: (r) => tryGen(r, () => ({ x: [r.int(-3, 2), r.int(-2, 1)] as V2, v: [r.int(-3, 3), r.int(-2, 2)] as V2 }),
    ({ x, v }) => len2(v) >= 2 && Math.abs(x[0] + v[0]) <= 4.5 && Math.abs(x[1] + v[1]) <= 3 && len2(add2(x, v)) > 0.5 && dist2(add2(x, v), v) > 1),
  scene: ({ x, v }) => scene2([-5.5, -4, 5.5, 4], grid(2),
    poly([x, add2(x, [1, 0]), add2(x, [0, 1])], 'given', 2, false, true, true), pt(x, 'given', 'x', 6),
    arr([0, 0], v, 'accent', 'v', 3)),
  widget: ({ x }) => ({ k: 'point', start: x, snap: 0.5 }),
  truth: ({ x, v }) => add2(x, v),
  live: ({ x }, p) => [poly([p, add2(p, [1, 0]), add2(p, [0, 1])], 'pred', 1.5, true, true)],
  reveal: ({ x, v }) => [truthPoint(add2(x, v), 'x + v'), arr(x, add2(x, v), 'truth', undefined, 2)],
  hints: ({ x, v }) => [
    [ring(x, 0.45), ring(v, 0.45)],
    [nudge(x, c2(add2(x, mul2(unit2(v), 1.2))), 'like v')],
    [circ(add2(x, v), 1.1, 'hint', 2, true)],
    [arr(x, add2(x, [v[0], 0]), 'hint', `${n(v[0])} across`), arr(add2(x, [v[0], 0]), add2(x, v), 'hint', `${n(v[1])} up`)],
  ],
  misconceptions: [
    { test: (p, { v }) => dist2(p, v) < 0.3, hint: ({ x }) => [note(add2(x, [0, -0.7]), 'start from x', 15)] },
    { test: (p, { x, v }) => dist2(p, sub2(x, v)) < 0.3, hint: ({ x }) => [note(add2(x, [0, -0.7]), 'add v, not subtract', 15)] },
  ],
}));
P.push(defineProbe<{ x: V2 }, V2>({
  id: 'lie.rn-group/inverse', concept: 'lie.rn-group', pattern: 'place-vector', prompt: 'Draw the inverse of x.', difficulty: 1,
  generate: (r) => tryGen(r, () => ({ x: [r.int(-4, 4), r.int(-3, 3)] as V2 }), ({ x }) => len2(x) >= 2 && dist2(mul2(x, -1), [0.5, 1.5]) > 1),
  scene: ({ x }) => scene2([-5.5, -4, 5.5, 4], grid(2), pt([0, 0], 'fixed', '0 = e', 5), arr([0, 0], x, 'accent', 'x', 3)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, 1.5], snap: 0.5 }),
  truth: ({ x }) => c2(mul2(x, -1)),
  reveal: ({ x }) => [truthArrow([0, 0], c2(mul2(x, -1)), '−x'), truthText([3.2, -3.4], 'x + (−x) = 0', 17)],
  hints: ({ x }) => [
    [ring([0, 0], 0.45)],
    [note([3.2, 3.4], 'x + ? = 0', 17)],
    [nudge(x, [0, 0], 'back')],
    [arr(x, [0, 0], 'hint'), arr([0, 0], c2(mul2(x, -0.5)), 'hint')],
  ],
  misconceptions: [{ test: (p, { x }) => Math.abs(p[0] * x[0] + p[1] * x[1]) < 0.3 && len2(p) > 0.5, hint: () => [note([3.2, -3.4], 'opposite, not sideways', 15)] }],
}));

// ═════════════ lie.gl-n ═════════════
type RG = 'noAxes' | 'noOrigin' | 'q1' | 'noA' | 'all';
function regionCard(k: RG, role: Role = 'accent'): Scene2 {
  const V: Box4 = [-2.6, -1.9, 2.6, 1.9], L = 1.6, g = 0.12;
  const els: El2[] = [];
  if (k === 'noAxes') els.push(rect(g, g, L, L, role), rect(-L, g, -g, L, role), rect(-L, -L, -g, -g, role), rect(g, -L, L, -g, role));
  if (k === 'noOrigin') els.push({ k: 'polyline', pts: rectP(-L, -L, L, L), closed: true, fill: true, role, width: 1.5, holes: [xs(0, 2 * PI, 16).map((t) => c2(mul2(u2(t), 0.2)))] });
  if (k === 'q1') els.push(rect(g, g, L, L, role));
  if (k === 'noA') els.push(rect(-L, g, L, L, role), rect(-L, -L, L, -g, role));
  if (k === 'all') els.push(rect(-L, -L, L, L, role));
  return card(V, ...els, seg([-1.9, 0], [1.9, 0], 'fixed', 1.2), seg([0, -1.8], [0, 1.8], 'fixed', 1.2), txt([2.15, 0], 'a', 14, 'fixed'), txt([0.25, 1.75], 'd', 14, 'fixed'));
}
P.push(defineProbe<{ ord: RG[] }, number>({
  id: 'lie.gl-n/diagonal-region', concept: 'lie.gl-n', pattern: 'pick-picture', prompt: 'Which diag(a, d) lie in GL(2)?', difficulty: 2,
  generate: (r) => ({ ord: r.shuffle(['noAxes', ...r.shuffle(['noOrigin', 'q1', 'noA', 'all'] as RG[]).slice(0, 3)] as RG[]) }),
  scene: () => scene2([-5.5, -3.5, 5.5, 3.5],
    seg([-4.5, 0], [0.8, 0], 'fixed', 1.5), seg([-1.8, -3], [-1.8, 3], 'fixed', 1.5), txt([1.1, 0], 'a', 16, 'fixed'), txt([-1.5, 3.1], 'd', 16, 'fixed'),
    pt([-0.3, 1.2], 'given', 'diag(1.5, 1.2)', 5), pt([-3.3, -1.8], 'given', 'diag(−1.5, −1.8)', 5),
    txt([3.4, 2.2], 'GL(2):', 18), txt([3.4, 1.3], 'det ≠ 0', 22, 'accent'),
    mat([2.4, -0.5], [['a', 0], [0, 'd']], 'given', 30)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => regionCard(k)) }),
  truth: ({ ord }) => ord.indexOf('noAxes'),
  reveal: () => [truthText([3.4, -2.9], 'ad ≠ 0', 22)],
  hints: () => [
    [box([3.4, 1.3], 2.4, 0.8)],
    [note([3.4, -2.3], 'det = a·d', 18)],
    [seg([-4.5, 0], [0.8, 0], 'hint', 4), note([-3.6, 0.4], 'd = 0 here', 14)],
    [seg([-1.8, -3], [-1.8, 3], 'hint', 4), note([-0.9, 2.6], 'a = 0 here', 14)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'noOrigin', hint: () => [note([3.4, -2.3], 'diag(2, 0): det = 0', 15)] }],
}));
const starM = (k: number, s = '∗') => Array.from({ length: k }, () => Array.from({ length: k }, () => s));
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.gl-n/dimension', concept: 'lie.gl-n', pattern: 'count', prompt: 'How many dimensions does GL(n) have?', difficulty: 1,
  promptFor: ({ k }) => `How many dimensions does GL(${k}) have?`,
  generate: (r) => ({ k: r.pick([2, 3, 4]) }),
  scene: ({ k }) => scene2([-5, -3.4, 5, 3.4],
    txt([-3, 2.6], `GL(${k})`, 26), txt([-3, 1.6], 'det ≠ 0', 18, 'accent'),
    mat([-0.6, 1.2 + 0.25 * k], starM(k), 'given', 34)),
  widget: () => ({ k: 'count', max: 20, start: 1 }),
  truth: ({ k }) => k * k,
  reveal: ({ k }) => [truthText([-3, -1.8], `${k} × ${k} = ${k * k}`, 24)],
  hints: ({ k }) => [
    [box([-0.6 + k * 0.4, 1.2 - 0.2 * k], 0.85 * k + 0.4, 0.75 * k + 0.4)],
    [note([-3, 0.6], 'each entry free', 15)],
    [note([-3, -0.1], 'det ≠ 0: no equation', 14)],
    [note([-3, -0.8], `${k} in each row`, 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k, hint: ({ k }) => [note([-3, -2.6], `${k} rows of ${k}`, 15)] },
    { test: (p, { k }) => p === k * k - 1, hint: () => [note([-3, -2.6], 'det ≠ 0 removes nothing', 15)] },
  ],
}));

// ═════════════ lie.so-n ═════════════
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.so-n/dimension', concept: 'lie.so-n', pattern: 'count', prompt: 'How many dimensions does SO(n) have?', difficulty: 2,
  promptFor: ({ k }) => `How many dimensions does SO(${k}) have?`,
  generate: (r) => ({ k: r.pick([2, 3, 4, 5]) }),
  scene: ({ k }) => scene2([-5.5, -3.6, 5.5, 3.6],
    txt([-3.4, 2.6], `SO(${k})`, 26), txt([-3.4, 1.6], 'RR^T = I', 18, 'accent'), txt([-3.4, 0.8], 'det R = 1', 16, 'accent'),
    mat([-0.9, 1.0 + 0.3 * k], starM(k, '·'), 'given', 30)),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ k }) => (k * (k - 1)) / 2,
  reveal: ({ k }) => [truthText([-3.4, -2.6], `${k}·${k - 1}/2 = ${(k * (k - 1)) / 2}`, 22)],
  hints: ({ k }) => [
    [box([-3.4, 1.2], 2.8, 1.5)],
    [note([-3.4, -0.2], 'n² minus rules', 15)],
    [note([-3.4, -0.9], `less than ${k * k}`, 15)],
    [note([-3.4, -1.6], 'count planes: x_i x_j', 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k * k, hint: () => [note([-3.4, -2.6], 'RRᵀ = I adds rules', 15)] },
    { test: (p, { k }) => p === (k * (k + 1)) / 2 && k > 1, hint: () => [note([-3.4, -2.6], 'that counts the rules', 15)] },
    { test: (p, { k }) => p === k && k !== 3, hint: () => [note([-3.4, -2.6], 'one per plane, not axis', 15)] },
  ],
}));
interface M2 { m: number[][]; ok: boolean; name: string }
const R45 = Math.SQRT1_2;
const SO2_POOL: M2[] = [
  { m: [[0, -1], [1, 0]], ok: true, name: 'r90' }, { m: [[0, 1], [-1, 0]], ok: true, name: 'rm90' }, { m: [[-1, 0], [0, -1]], ok: true, name: 'r180' },
  { m: [[R45, -R45], [R45, R45]], ok: true, name: 'r45' }, { m: [[1, 0], [0, -1]], ok: false, name: 'flip' }, { m: [[0, 1], [1, 0]], ok: false, name: 'swap' },
  { m: [[0, -2], [2, 0]], ok: false, name: 'scaled' }, { m: [[1, 1], [0, 1]], ok: false, name: 'shear' }, { m: [[2, 0], [0, 0.5]], ok: false, name: 'stretch' },
];
function m2Card(M: number[][]): Scene2 {
  const c: V2 = [1.3, -0.35], s = 0.75;
  return card([-2.6, -1.6, 2.6, 1.6], mat([-2.45, 0.6], M.map((r) => r.map((x) => cl(Math.round(x * 100) / 100))), 'given', 22),
    poly(rectP(c[0], c[1], c[0] + s, c[1] + s), 'fixed', 1, true, true),
    arr(c, c2(add2(c, [M[0]![0]! * s, M[1]![0]! * s])), 'x', undefined, 2.5), arr(c, c2(add2(c, [M[0]![1]! * s, M[1]![1]! * s])), 'y', undefined, 2.5));
}
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.so-n/which-in-so2', concept: 'lie.so-n', pattern: 'pick-picture', prompt: 'Pick every matrix in SO(2).', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ids: r.shuffle(Array.from({ length: SO2_POOL.length }, (_, k) => k)).slice(0, 4) }), ({ ids }) => { const g = ids.filter((k) => SO2_POOL[k]!.ok).length; return g >= 1 && g <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([-2.4, 1.8], 'RR^T = I', 24, 'accent'), txt([-2.4, 0.6], 'det R = +1', 22, 'accent'),
    fr({ t: 0, x: 2, y: -0.8 }, 'fixed', undefined, 1.2), txt([2.6, -1.8], 'columns = new axes', 14, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => m2Card(SO2_POOL[k]!.m)) }),
  truth: ({ ids }) => ids.map((k, j) => (SO2_POOL[k]!.ok ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ids }) => [truthText([0, -2.5], ids.map((k, j) => `${String.fromCharCode(65 + j)}${SO2_POOL[k]!.ok ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => [
    [box([-2.4, 1.2], 3.8, 2.2)],
    [note([2.4, 1.9], 'unit, ⟂ columns', 15)],
    [note([2.4, 1.2], 'no flip: det +1', 15)],
    [fr({ t: 0, x: -2.4, y: -2.2 }, 'hint', undefined, 0.6), arr([-2.4, -2.2], [-2.4, -2.8], 'hint'), note([-0.8, -2.4], 'flip ✗', 14)],
  ],
  misconceptions: [{ test: (p, { ids }) => p.some((j) => SO2_POOL[ids[j]!]!.name === 'stretch'), hint: () => [note([2.4, -2.5], 'det 1 but not unit', 15)] }],
}));

// ═════════════ lie.se3-lie-group ═════════════
interface SEC { a1: number; p1: V3; ax: Ax; a2: number; p2: V3 }
const gAB = (i: SEC) => homog(rotZ(i.a1 * DEG), i.p1);
const gBC = (i: SEC) => homog(axisRot(i.ax, i.a2 * DEG), i.p2);
P.push(defineProbe<SEC, Mat>({
  id: 'lie.se3-lie-group/compose', concept: 'lie.se3-lie-group', pattern: 'place-frame', prompt: 'Place frame C as seen from A.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    a1: r.pick([90, -90, 180]), p1: [r.pick([-1.5, -1, 1, 1.5]), r.pick([-1, 0, 1]), r.pick([0, 0.5])] as V3,
    ax: r.pick(['x', 'y', 'z'] as const), a2: r.pick([90, -90]), p2: r.pick([[1, 0, 0], [0, 1, 0], [1, 0, 0.5], [0, 1, 0.5], [1, 1, 0]] as V3[]),
  }), (i) => { const t = transOf(mul(gAB(i), gBC(i))); return Math.hypot(t[0], t[1]) <= 2.6 && norm(t) > 0.6; }),
  scene: (i) => scene3([
    floor(5), F3(I4, 'fixed', 'A', 0.9), F3(gAB(i), 'given', 'B', 0.9),
    F3(gBC(i), 'accent', 'C if B = A', 0.7, 0.45), A3([0, 0, 0], v3(i.p2), 'accent', undefined),
    T3([-1.6, 1.6, 1.8], 'g_ac = g_ab g_bc', 'given', 16),
  ], { distance: 6.2, target: [0, 0, 0.4], yaw: 0.6, pitch: 0.55 }),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: (i) => mul(gAB(i), gBC(i)),
  reveal: (i) => [F3(mul(gAB(i), gBC(i)), 'truth', 'C', 0.9)],
  hints: (i) => { const B = transOf(gAB(i)), C = transOf(mul(gAB(i), gBC(i))); return [
    [ring3(v3(B), 0.3)],
    [nudge3([0, 0, 0.05], v3(B), 'carry with B')],
    [ring3(v3(C), 0.55)],
    [A3(v3(B), v3(C), 'hint', 'R_ab p_bc')],
  ]; },
  misconceptions: [
    { test: (p, i) => matErr(p, mul(gBC(i), gAB(i))) < 0.4, hint: () => [note3([0, 0, 2.2], 'g_ab first, then g_bc')] },
    { test: (p, i) => norm(v3(transOf(p)).map((x, k) => x - i.p1[k]! - i.p2[k]!)) < 0.25 && matErr(p, mul(gAB(i), gBC(i))) > 0.4, hint: () => [note3([0, 0, 2.2], 'turn p_bc by R_ab')] },
  ],
}));
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.se3-lie-group/dimension', concept: 'lie.se3-lie-group', pattern: 'count', prompt: 'How many dimensions does SE(n) have?', difficulty: 2,
  promptFor: ({ k }) => `How many dimensions does SE(${k}) have?`,
  generate: (r) => ({ k: r.pick([2, 3]) }),
  scene: ({ k }) => {
    const rows: string[][] = [];
    for (let i = 0; i < k; i++) rows.push([...Array.from({ length: k }, () => 'r'), 'p']);
    rows.push([...Array.from({ length: k }, () => '0'), '1']);
    return scene2([-5, -3.4, 5, 3.4], txt([-3.2, 2.5], `SE(${k})`, 26), txt([-3.2, 1.5], 'x ↦ Rx + p', 18, 'accent'),
      mat([-0.4, 1.0 + 0.3 * k], rows, 'given', 34), txt([3.8, 0.3], `in GL(${k + 1})`, 15, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 12, start: 1 }),
  truth: ({ k }) => (k * (k - 1)) / 2 + k,
  reveal: ({ k }) => [truthText([-3.2, -2.4], `${(k * (k - 1)) / 2} + ${k} = ${(k * (k - 1)) / 2 + k}`, 24)],
  hints: ({ k }) => [
    [box([-0.4 + 0.6 * k, 1.0 + 0.3 * k - 0.6 * k], 1.2 * k + 0.4, 1.2 * k)],
    [note([-3.2, 0.5], 'R ∈ SO(n): turns', 15)],
    [note([-3.2, -0.2], `p: ${k} slides`, 15)],
    [note([-3.2, -0.9], `dim SO(${k}) = ${(k * (k - 1)) / 2}`, 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === (k + 1) * (k + 1), hint: () => [note([-3.2, -2.4], 'bottom row is fixed', 15)] },
    { test: (p, { k }) => p === k * k + k, hint: () => [note([-3.2, -2.4], 'RRᵀ = I cuts R down', 15)] },
  ],
}));

// ═════════════ lie.left-invariant-field ═════════════
// On SE(2) a left-invariant field moves every frame with the same body velocity: the arrow at g
// is the arrow at e turned with g (its spin is the same everywhere).
interface LI { v: V2; w: number; g: Pose2 }
const liTip = ({ v, g }: LI) => c2(add2(org(g), rot2v(v, g.t)));
P.push(defineProbe<LI, V2>({
  id: 'lie.left-invariant-field/arrow-at-g', concept: 'lie.left-invariant-field', pattern: 'place-vector', prompt: 'Draw the left-invariant arrow at g.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ v: [r.pick([1.5, 2, 1]), r.pick([0, 0.5, 1, -0.5])] as V2, w: r.pick([0, 0.5, -0.5]), g: pose(r.pick([90, -90, 180, 135, -45]), r.int(-4, 3), r.int(-2, 2)) }),
    (i) => { const t = liTip(i); return dist2(org(i.g), [0, 0]) > 2.5 && Math.abs(t[0]) < 5.6 && Math.abs(t[1]) < 3.8 && dist2(t, add2(org(i.g), i.v)) > 1; }),
  scene: ({ v, w, g }) => scene2(VIEW_SE2, grid(2),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.9), arr([0, 0], v, 'accent', 'ξ', 3), ...spin([0, 0], w, 'accent', 0.35),
    fr(g, 'given', 'g', 0.9), ...spin(org(g), w, 'fixed', 0.35)),
  widget: ({ g }) => ({ k: 'vector', from: org(g), start: c2(add2(org(g), [0.5, 0.5])), snap: 0.25 }),
  truth: liTip,
  tolerance: 0.3,
  reveal: (i) => [truthArrow(org(i.g), liTip(i), 'gξ')],
  hints: (i) => { const { v, g } = i; return [
    [ring(v, 0.45)],
    [note(add2(org(g), [0, 1.4]), 'turn with g', 15)],
    [arcR(org(g), len2(v), Math.min(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + g.t), Math.max(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + g.t), 'hint', true)],
    [arr(org(g), c2(add2(org(g), rot2v([v[0], 0], g.t))), 'hint', `${n(v[0])} along x_g`)],
  ]; },
  misconceptions: [{ test: (p, { v, g }) => dist2(p, add2(org(g), v)) < 0.3, hint: ({ g }) => [note(add2(org(g), [0, -1.3]), 'copy turns with g', 15)] }],
}));
type CF = 'const' | 'grow' | 'radial' | 'flip';
function circleFieldCard(k: CF): Scene2 {
  const R = 0.85, c: V2 = [0, -0.05], els: El2[] = [circ(c, R, 'given', 2)];
  for (let j = 0; j < 6; j++) {
    const t = (j * PI) / 3 + 0.3, p = add2(c, mul2(u2(t), R)), tg = u2(t + PI / 2);
    let d: V2 = mul2(tg, 0.6);
    if (k === 'grow') d = mul2(tg, 0.15 + 0.8 * (j / 5));
    if (k === 'radial') d = mul2(u2(t), 0.6);
    if (k === 'flip') d = mul2(tg, j < 3 ? 0.6 : -0.6);
    els.push(arr(c2(p), c2(add2(p, d)), 'accent', undefined, 2.5));
  }
  return card([-2.2, -1.7, 2.2, 1.6], ...els);
}
P.push(defineProbe<{ ord: CF[] }, number>({
  id: 'lie.left-invariant-field/circle-field', concept: 'lie.left-invariant-field', pattern: 'pick-picture', prompt: 'Which field is unchanged by every turn?', difficulty: 2,
  generate: (r) => ({ ord: order(r, ['const', 'grow', 'radial', 'flip'] as CF[]) }),
  scene: () => scene2([-5, -3.2, 5, 3.2],
    circ([0, 0], 2.2, 'given', 2.5), pt([2.2, 0], 'fixed', 'e', 5), arr([2.2, 0], [2.2, 1], 'accent', 'ξ', 3),
    ...spin([0, 0], 1, 'fixed', 0.7, 'L_g turns'), txt([-3.8, 2.6], 'circle group', 16, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(circleFieldCard) }),
  truth: ({ ord }) => ord.indexOf('const'),
  reveal: () => [...[1, 2, 3, 4, 5, 6, 7].map((j) => { const p = mul2(u2((j * PI) / 4), 2.2); return arr(c2(p), c2(add2(p, mul2(u2((j * PI) / 4 + PI / 2), 1))), 'truth', undefined, 2); })],
  hints: () => [
    [ring([2.2, 0.5], 0.7)],
    [arr(mul2(u2(0.15), 2.9), mul2(u2(1.1), 2.9), 'hint', 'turn by g')],
    [arr(c2(mul2(u2(PI / 2), 2.2)), c2(add2(mul2(u2(PI / 2), 2.2), [-1, 0])), 'hint')],
    [note([0, -2.8], 'same size, tangent', 14)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'radial', hint: () => [note([0, -2.8], 'arrows must stay tangent', 15)] }],
}));

// ═════════════ lie.field-from-identity ═════════════
interface FI { v: V2; gs: Pose2[]; ask: number }
P.push(defineProbe<FI, V2>({
  id: 'lie.field-from-identity/three-poses', concept: 'lie.field-from-identity', pattern: 'place-vector', prompt: 'Grow ξ: draw X_ξ at the marked pose.', difficulty: 2,
  generate: (r) => tryGen(r, () => {
    const ts = r.shuffle([90, -90, 180, 45, -135]).slice(0, 3);
    const spots: V2[] = r.shuffle([[-4, 2], [3.5, 2], [-3.5, -2.5], [3.5, -2.5], [0, -3]] as V2[]).slice(0, 3);
    return { v: [r.pick([1.5, 2]), r.pick([0, 0.5, -0.5, 1])] as V2, gs: ts.map((t, k) => pose(t, spots[k]![0], spots[k]![1])), ask: r.int(0, 2) };
  }, ({ v, gs, ask }) => { const g = gs[ask]!, t = add2(org(g), rot2v(v, g.t)); return Math.abs(t[0]) < 5.8 && Math.abs(t[1]) < 4 && dist2(t, add2(org(g), v)) > 1; }),
  scene: ({ v, gs, ask }) => scene2(VIEW_SE2, grid(2),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8), arr([0, 0], v, 'accent', 'ξ', 3),
    ...gs.flatMap((g, k) => k === ask ? [fr(g, 'given', 'g ?', 0.8)] : [fr(g, 'fixed', undefined, 0.8), arr(org(g), c2(add2(org(g), rot2v(v, g.t))), 'given', 'X_ξ', 2.5)])),
  widget: ({ gs, ask }) => ({ k: 'vector', from: org(gs[ask]!), start: c2(add2(org(gs[ask]!), [0.5, 0.5])), snap: 0.25 }),
  truth: ({ v, gs, ask }) => c2(add2(org(gs[ask]!), rot2v(v, gs[ask]!.t))),
  tolerance: 0.3,
  reveal: ({ v, gs, ask }) => [truthArrow(org(gs[ask]!), c2(add2(org(gs[ask]!), rot2v(v, gs[ask]!.t))), 'T_eL_g ξ')],
  hints: ({ v, gs, ask }) => { const g = gs[ask]!, o = gs[(ask + 1) % 3]!; return [
    [ring(org(o), 0.6), ring(v, 0.4)],
    [note(add2(org(g), [0, 1.3]), 'same in g’s axes', 14)],
    [circ(org(g), len2(v), 'hint', 1.5, true)],
    [arr(org(g), c2(add2(org(g), rot2v([v[0], 0], g.t))), 'hint', `${n(v[0])} on x_g`)],
  ]; },
  misconceptions: [{ test: (p, { v, gs, ask }) => dist2(p, add2(org(gs[ask]!), v)) < 0.3, hint: ({ gs, ask }) => [note(add2(org(gs[ask]!), [0, -1.2]), 'turn ξ with the frame', 15)] }],
}));
// The inverse direction: a left-invariant field shown at three poses; read off its arrow at e.
P.push(defineProbe<FI, V2>({
  id: 'lie.field-from-identity/arrow-at-e', concept: 'lie.field-from-identity', pattern: 'place-vector', prompt: 'Which arrow at e grows this field?', difficulty: 2,
  generate: (r) => tryGen(r, () => {
    const ts = r.shuffle([90, -90, 180, 45, -135, 135]).slice(0, 3);
    const spots: V2[] = r.shuffle([[-4, 2], [3.5, 2], [-3.5, -2.5], [3.5, -2.5], [0, -3]] as V2[]).slice(0, 3);
    return { v: [r.pick([1.5, 2, -1.5]), r.pick([0, 0.5, -0.5, 1, 1.5])] as V2, gs: ts.map((t, k) => pose(t, spots[k]![0], spots[k]![1])), ask: 0 };
  }, ({ v, gs }) => gs.every((g) => { const t = add2(org(g), rot2v(v, g.t)); return Math.abs(t[0]) < 5.8 && Math.abs(t[1]) < 4.2 && dist2(rot2v(v, g.t), v) > 1; })),
  scene: ({ v, gs }) => scene2(VIEW_SE2, grid(2),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8),
    ...gs.flatMap((g) => [fr(g, 'fixed', undefined, 0.8), arr(org(g), c2(add2(org(g), rot2v(v, g.t))), 'accent', 'X', 2.5)])),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-0.5, -1], snap: 0.25 }),
  truth: ({ v }) => c2(v),
  tolerance: 0.3,
  reveal: ({ v, gs }) => [truthArrow([0, 0], c2(v), 'ξ = X(e)'),
    arcR(org(gs[0]!), 0.75, Math.min(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + gs[0]!.t), Math.max(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + gs[0]!.t), 'truth', true)],
  hints: ({ v, gs }) => { const g = gs[0]!; return [
    [ring(org(g), 0.6), ring(c2(add2(org(g), rot2v(v, g.t))), 0.4)],
    [note([0, 4.1], 'read in g’s axes', 14)],
    [circ([0, 0], len2(v), 'hint', 1.5, true)],
    [arr(org(g), c2(add2(org(g), rot2v([v[0], 0], g.t))), 'hint', `${n(v[0])} on x_g`), note([0, 3.5], 'undo g’s turn', 14)],
  ]; },
  misconceptions: [{ test: (p, { v, gs }) => gs.some((g) => dist2(p, rot2v(v, g.t)) < 0.3), hint: () => [note([0, 2.9], 'turn back by g', 15)] }],
}));
// Dimension of the left-invariant fields: one field per independent direction at e.
const FI_G = [{ name: 'SO(3)', d: 3, wrong: 9 }, { name: 'SE(2)', d: 3, wrong: 9 }, { name: 'SE(3)', d: 6, wrong: 16 }, { name: 'SO(2)', d: 1, wrong: 4 }, { name: 'R^2', d: 2, wrong: 4 }];
const FI_C: V2 = [-2.6, -0.3];
/** Oblique view of a 3D direction on the page. */
const P3v = (v: readonly number[]): V2 => [-0.5 * v[0]! + v[1]!, -0.4 * v[0]! + v[2]!];
/** The basis directions of T_eG drawn at a pose (o, turned by t, scaled by s): slide arrows and spin curls. */
function fiBasis(name: string, o: V2, t: number, s: number, role: Role): El2[] {
  const R = (d: V2) => rot2v(d, t);
  if (name === 'SO(2)') { const p = add2(FI_C, mul2(u2(t), 1.5)); return [arr(c2(p), c2(add2(p, mul2(u2(t + PI / 2), s))), role, undefined, 2.5)]; }
  if (name === 'R^2') return [arr(o, c2(add2(o, mul2(R([1, 0]), s))), role, undefined, 2.5), arr(o, c2(add2(o, mul2(R([0, 1]), s))), role, undefined, 2.5)];
  if (name === 'SE(2)') return [arr(o, c2(add2(o, mul2(R([1, 0]), s))), role, undefined, 2.5), arr(o, c2(add2(o, mul2(R([0, 1]), s))), role, undefined, 2.5), ...spin(o, 1, role, 0.3 * s)];
  const dirs = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map((d) => c2(mul2(R(P3v(d)), s)));
  if (name === 'SO(3)') return dirs.flatMap((d) => [seg(o, c2(add2(o, d)), role, 1.5, true), ...spin(c2(add2(o, d)), 1, role, 0.18 * s)]);
  return dirs.flatMap((d) => [arr(o, c2(add2(o, d)), role, undefined, 2.5), ...spin(c2(add2(o, mul2(d, 1.15))), 1, role, 0.16 * s)]);
}
/** Two other poses of G where the hint grows the same basis into fields. */
const FI_OTHER: Record<string, [V2, number, number][]> = {
  'SO(2)': [[FI_C, 2 * PI / 3, 0.8], [FI_C, 4 * PI / 3, 0.8]],
  'R^2': [[[-4.1, 1.1], 0, 0.6], [[-1.2, -2.1], 0, 0.6]],
  'SE(2)': [[[-4.1, 1.3], PI / 3, 0.6], [[-1.1, -2.1], -PI / 4, 0.6]],
  'SO(3)': [[[-3.4, 0.4], PI / 6, 0.45], [[-1.9, -1.1], -PI / 5, 0.45]],
  'SE(3)': [[[-4.2, 1.4], PI / 6, 0.5], [[-1.1, -2.2], -PI / 5, 0.5]],
};
function fiGroup(name: string): El2[] {
  const o = FI_C;
  switch (name) {
    case 'SO(2)': { const e = add2(o, [1.5, 0]); return [circ(o, 1.5, 'given', 2.5), seg(c2(add2(e, [0, -1.5])), c2(add2(e, [0, 1.6])), 'fixed', 1.5, true), pt(e, 'fixed', 'e', 6), arr(e, c2(add2(e, [0, 0.8])), 'accent', 'ξ', 3)]; }
    case 'R^2': return [rect(-4.8, -2.6, -0.4, 1.8, 'fixed', true, 1), pt(o, 'fixed', 'e = 0', 6), arr(o, c2(add2(o, [1.1, 0.7])), 'accent', 'ξ', 3)];
    case 'SE(2)': return [fr({ t: 0, x: o[0], y: o[1] }, 'fixed', 'e', 0.8), arr(o, c2(add2(o, [1.1, 0.7])), 'accent', 'ξ', 3), ...spin(o, 1, 'accent', 0.35)];
    case 'SO(3)': return [circ(o, 1.6, 'given', 2.5), poly(xs(0, 2 * PI, 40).map((a) => c2(add2(o, [1.6 * Math.cos(a), 0.45 * Math.sin(a)]))), 'fixed', 1.2, true, true),
      pt(o, 'fixed', 'e', 6), arr(o, c2(add2(o, [0.9, 0.6])), 'accent', 'ξ', 3), ...spin(c2(add2(o, [0.95, 0.65])), 1, 'accent', 0.2)];
    default: return [...(['x', 'y', 'z'] as Ax[]).map((a) => seg(o, c2(add2(o, mul2(P3v(AXV[a]), 0.8))), a, 2)), pt(o, 'fixed', 'e', 5),
      arr(o, c2(add2(o, [1.0, 0.8])), 'accent', 'ξ', 3), ...spin(c2(add2(o, [1.05, 0.85])), 1, 'accent', 0.18)];
  }
}
const FI_TRAP: Record<string, [number, string][]> = {
  'SO(2)': [[2, 'a circle has one direction']], 'SE(2)': [[2, 'turning counts too']], 'SE(3)': [[3, 'spins count too']], 'SO(3)': [[1, 'three axes to spin about']], 'R^2': [[1, 'two directions in a plane']],
};
P.push(defineProbe<{ gi: number }, number>({
  id: 'lie.field-from-identity/dimension', concept: 'lie.field-from-identity', pattern: 'count', prompt: 'How many independent left-invariant fields?', difficulty: 2,
  promptFor: ({ gi }) => `Dimension of left-invariant fields on ${FI_G[gi]!.name}?`,
  generate: (r) => ({ gi: r.int(0, FI_G.length - 1) }),
  scene: ({ gi }) => scene2([-5, -3, 5, 3],
    txt([2.6, 2.3], `G = ${FI_G[gi]!.name}`, 24),
    ...fiGroup(FI_G[gi]!.name),
    txt([2.6, 0.9], 'X_ξ(g) = T_eL_g ξ', 18), txt([2.6, 0.1], 'one ξ ↦ one field', 15, 'fixed')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ gi }) => FI_G[gi]!.d,
  reveal: ({ gi }) => [...fiBasis(FI_G[gi]!.name, FI_C, 0, 1.1, 'truth'), truthText([2.6, -2.4], `dim T_eG = ${FI_G[gi]!.d}`, 22)],
  hints: ({ gi }) => { const g = FI_G[gi]!.name, e = g === 'SO(2)' ? add2(FI_C, [1.5, 0]) : FI_C; return [
    [ring(e, 0.4)],
    [note([2.6, -0.7], 'count ξ directions', 15)],
    [...fiBasis(g, FI_C, 0, 1.1, 'hint')],
    [...FI_OTHER[g]!.flatMap(([o, t, s]) => fiBasis(g, o, t, s, 'hint')), note([2.6, -1.4], 'one field each', 15)],
  ]; },
  misconceptions: [
    { test: (p, { gi }) => p === FI_G[gi]!.wrong, hint: () => [note([2.6, -2.0], 'count motions, not entries', 15)] },
    { test: (p, { gi }) => FI_TRAP[FI_G[gi]!.name]!.some(([w]) => w === p), hint: ({ gi }) => [note([2.6, -2.0], FI_TRAP[FI_G[gi]!.name]![0]![1], 15)] },
  ],
}));

// ═════════════ lie.lie-algebra-of-group ═════════════
type AL = 'line' | 'plane' | 'circle' | 'point';
function algCard(k: AL): Scene2 {
  const V: Box4 = [-2.2, -1.5, 2.2, 1.5];
  switch (k) {
    case 'line': return card(V, seg([-1.8, 0], [1.8, 0], 'given', 3), pt([0, 0], 'fixed', '0', 5));
    case 'plane': return card(V, rect(-1.6, -1.1, 1.6, 1.1, 'fixed', true, 1), pt([0, 0], 'given', '0', 5));
    case 'circle': return card(V, circ([0, 0], 1, 'given', 3), pt([1, 0], 'fixed', '0', 5));
    case 'point': return card(V, pt([0, 0], 'given', '0', 8));
  }
}
P.push(defineProbe<{ ord: AL[] }, number>({
  id: 'lie.lie-algebra-of-group/circle-algebra', concept: 'lie.lie-algebra-of-group', pattern: 'pick-picture', prompt: 'Which is the Lie algebra of the circle?', difficulty: 2,
  generate: (r) => ({ ord: order(r, ['line', 'plane', 'circle', 'point'] as AL[]) }),
  scene: () => scene2([-5, -3, 5, 3], circ([0, 0], 2.2, 'given', 2.5), pt([2.2, 0], 'accent', 'e', 6), txt([-3.6, 2.4], 'G = SO(2)', 18), txt([3.6, 2.4], '𝔤 = T_eG', 18, 'accent')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(algCard) }),
  truth: ({ ord }) => ord.indexOf('line'),
  reveal: () => [seg([2.2, -2.6], [2.2, 2.6], 'truth', 3), truthText([3.6, -2.4], 'a line ≅ R', 18)],
  hints: () => [
    [ring([2.2, 0], 0.5)],
    [note([3.6, 1.6], 'arrows at e', 16)],
    [note([3.6, 0.9], 'one direction', 16)],
    [arr([2.2, 0], [2.2, 1.2], 'hint'), arr([2.2, 0], [2.2, -0.8], 'hint')],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'circle', hint: () => [note([3.6, -1.6], 'arrows, not group points', 15)] }],
}));
const AB_OPTS = ['0', 'ξ + η', 'ξ − η', '2ξ'];
P.push(defineProbe<{ ord: string[]; a: number; b: number }, number>({
  id: 'lie.lie-algebra-of-group/abelian-bracket', concept: 'lie.lie-algebra-of-group', pattern: 'pick-picture', prompt: 'Abelian group: what is [ξ, η]?', difficulty: 2,
  generate: (r) => ({ ord: order(r, AB_OPTS), a: r.pick([40, 60]), b: r.pick([50, 70]) }),
  scene: ({ a, b }) => {
    const R = 2.2, at = (d: number): V2 => c2(mul2(u2(d * DEG), R));
    const leg = (r0: number, d0: number, d1: number, role: Role, label: string): El2[] => [arcR([0, 0], r0, d0 * DEG, (d1 - 5) * DEG, role, role === 'fixed'),
      arr(c2(mul2(u2((d1 - 6) * DEG), r0)), c2(mul2(u2(d1 * DEG), r0)), role, undefined, 2.5), txt(c2(mul2(u2(((d0 + d1) / 2) * DEG), r0 + 0.35)), label, 15, role)];
    return scene2([-5, -3.6, 5, 3.6], circ([0, 0], R, 'given', 2), pt(at(0), 'fixed', 'e', 6), pt(at(a + b), 'given', undefined, 6),
      ...leg(1.6, 0, a, 'accent', 'ξ'), ...leg(1.6, a, a + b, 'accent', 'η'),
      ...leg(2.7, 0, b, 'fixed', 'η'), ...leg(2.7, b, a + b, 'fixed', 'ξ'),
      txt([-3.8, 3.0], 'SO(2)', 18, 'fixed'), txt([3.4, -2.4], 'ξ then η', 15, 'accent'), txt([3.4, -3.0], 'η then ξ', 15, 'fixed'));
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 26)) }),
  truth: ({ ord }) => ord.indexOf('0'),
  reveal: () => [truthText([0, 0], '[ξ, η] = 0', 24)],
  hints: ({ a, b }) => [
    [ring(c2(mul2(u2(((a + b) * DEG)), 2.2)), 0.5)],
    [note([0, 0.5], 'ξη = ηξ here', 16)],
    [note([0, -0.3], 'loop closes', 16)],
    [note([0, -1.0], 'ξη − ηξ', 16)],
  ],
}));

// ═════════════ lie.subgroup-subalgebra ═════════════
type PV = 'thru' | 'thru2' | 'offset' | 'slide' | 'screw';
const PV_OK: Record<PV, boolean> = { thru: true, thru2: true, offset: false, slide: false, screw: false };
const axisDot = (q: V2, role: Role = 'accent'): El2[] => [circ(q, 0.16, role, 2), pt(q, role, undefined, 3)];
function pivotCard(k: PV): Scene2 {
  const q: V2 = [-0.6, -0.2], els: El2[] = [circ(q, 0.3, 'given', 2.5), txt([q[0] - 0.4, q[1] - 0.6], 'q', 14)];
  if (k === 'thru') els.push(...axisDot(q), ...spin(q, 1, 'accent', 0.6));
  if (k === 'thru2') els.push(...axisDot(q), ...spin(q, -1, 'accent', 0.8));
  if (k === 'offset') { const a: V2 = [0.9, 0.3]; els.push(...axisDot(a), ...spin(a, 1, 'accent', 0.55)); }
  if (k === 'slide') els.push(arr(q, [q[0] + 1.6, q[1] + 0.5], 'accent', undefined, 3));
  if (k === 'screw') els.push(...axisDot(q), ...spin(q, 1, 'accent', 0.6), txt([1.1, -0.2], '+ lift ⊙', 15, 'accent'));
  return card([-2.2, -1.5, 2.2, 1.5], ...els);
}
P.push(defineProbe<{ ks: PV[] }, number[]>({
  id: 'lie.subgroup-subalgebra/pivot-twists', concept: 'lie.subgroup-subalgebra', pattern: 'pick-picture', prompt: 'Pick every twist that keeps q still.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle(['thru', 'thru2', 'offset', 'slide', 'screw'] as PV[]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => PV_OK[k]).length; return g >= 1 && g <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    { k: 'body', pose: { t: 0.3, x: 0.8, y: 0.2 }, shape: rectP(-2.2, -0.7, 1.4, 0.7), role: 'given', opacity: 0.5 },
    circ([-1, -0.3], 0.35, 'accent', 3), pt([-1, -0.3], 'accent', undefined, 4), txt([-1, -1.2], 'pivot q', 16, 'accent'),
    txt([3.2, 2.4], 'top view', 14, 'fixed'), txt([-3.4, 2.4], 'ball joint at q', 15, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(pivotCard) }),
  truth: ({ ks }) => ks.map((k, j) => (PV_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, -2.5], ks.map((k, j) => `${String.fromCharCode(65 + j)}${PV_OK[k] ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => [
    [ring([-1, -0.3], 0.6)],
    [note([2.2, -1.2], 'q may not move', 15)],
    [note([2.2, -1.9], 'axis through q', 15)],
    [...axisDot([1.2, 1.2], 'hint'), arr([-1, -0.3], [-0.2, -1.2], 'hint', 'moves q')],
  ],
  misconceptions: [{ test: (p, { ks }) => p.some((j) => ks[j] === 'screw'), hint: () => [note([2.2, -2.6], 'a lift moves q too', 15)] }],
}));
interface TW { v: number[]; w: number[] }
const twOk = (t: TW) => t.v[2] === 0 && t.w[0] === 0 && t.w[1] === 0;
function genTwist(r: Rng, ok: boolean): TW {
  const v = [r.int(-2, 2), r.int(-2, 2), 0], w = [0, 0, r.pick([-1, 1, 2])];
  if (!ok) { const b = r.int(0, 2); if (b === 0) v[2] = r.pick([-1, 1]); else w[b - 1] = r.pick([-1, 1]); }
  return { v, w };
}
const twCard = (t: TW): Scene2 => card([-2.4, -1.3, 2.4, 1.3], txt([0, 0.45], `v = ${tup(t.v)}`, 18), txt([0, -0.45], `ω = ${tup(t.w)}`, 18, 'accent'));
P.push(defineProbe<{ ts: TW[] }, number[]>({
  id: 'lie.subgroup-subalgebra/planar-twists', concept: 'lie.subgroup-subalgebra', pattern: 'pick-picture', prompt: 'Pick twists that keep the plate flat.', difficulty: 3,
  generate: (r) => {
    const oks = tryGen(r, () => [0, 1, 2, 3].map(() => r() < 0.5), (o) => o.some((x) => x) && o.some((x) => !x));
    return { ts: oks.map((o) => genTwist(r, o)) };
  },
  scene: () => scene3([
    floor(4), { k: 'box3', g: homog(rotZ(0.4), [0.3, 0.2, 0.05]), half: [0.9, 0.6, 0.05], role: 'given' },
    F3(homog(rotZ(0.4), [0.3, 0.2, 0.1]), 'given', undefined, 0.8),
    T3([0, 0, 1.4], 'xy-plane motions', 'fixed', 15), F3(I4, 'fixed', undefined, 0.5),
  ], { distance: 6, target: [0, 0, 0.3], yaw: 0.7, pitch: 0.6 }),
  widget: ({ ts }) => ({ k: 'pick', options: ts.map(twCard) }),
  truth: ({ ts }) => ts.map((t, j) => (twOk(t) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ts }) => [T3([0, 0, -0.6], ts.map((t, j) => `${String.fromCharCode(65 + j)}${twOk(t) ? '✓' : '✗'}`).join('  '), 'truth', 18)],
  hints: () => [
    [ring3([0.3, 0.2, 0.05], 0.9)],
    [note3([0.3, 0.2, 0.9], 'stays on floor')],
    [A3([1.6, -1.2, 0.05], [1.6, -1.2, 0.8], 'hint', 'v_z = 0')],
    [A3([-1.4, 1.2, 0], [-1.4, 1.2, 0.9], 'hint', 'ω along z')],
  ],
  misconceptions: [{ test: (p, { ts }) => p.some((j) => ts[j]!.v[2] !== 0), hint: () => [note3([0, 0, 2], 'v_z ≠ 0 lifts it')] }],
}));

// ═════════════ lie.rn-algebra ═════════════
P.push(defineProbe<{ xi: V2; x: V2 }, V2>({
  id: 'lie.rn-algebra/constant-field', concept: 'lie.rn-algebra', pattern: 'place-vector', prompt: 'Draw the left-invariant field’s arrow at x.', difficulty: 1,
  generate: (r) => tryGen(r, () => ({ xi: [r.pick([-2, -1, 1, 2]), r.pick([-1, 1, 2])] as V2, x: [r.pick([-4, -3, 2, 3]), r.pick([-2, -1, 1, 2])] as V2 }),
    ({ xi, x }) => Math.abs(cr2(unit2(xi), unit2(x))) > 0.3 && Math.abs(x[0] + xi[0]) < 5.5 && Math.abs(x[1] + xi[1]) < 3.6),
  scene: ({ xi, x }) => scene2([-6, -4, 6, 4], grid(2), pt([0, 0], 'fixed', '0', 5), arr([0, 0], xi, 'accent', 'ξ', 3), pt(x, 'given', 'x', 6)),
  widget: ({ x }) => ({ k: 'vector', from: x, start: c2(add2(x, [0.5, -0.5])), snap: 0.5 }),
  truth: ({ xi, x }) => add2(x, xi),
  reveal: ({ xi, x }) => [truthArrow(x, add2(x, xi), 'X(x) = ξ')],
  hints: ({ xi, x }) => [
    [ring(xi, 0.45)],
    [note(add2(x, [0, 1.2]), 'L_x only shifts', 15)],
    [circ(add2(x, xi), 1.0, 'hint', 2, true)],
    [arr([-xi[0] / 2 - 2, 3], [xi[0] / 2 - 2, 3 + xi[1] / 2], 'hint'), arr([3.5, -3 - xi[1] / 4], [3.5 + xi[0] / 2, -3 + xi[1] / 4], 'hint')],
  ],
  misconceptions: [{ test: (p, { x }) => { const d = sub2(p, x); return len2(d) > 0.4 && Math.abs(cr2(unit2(d), unit2(x))) < 0.15; }, hint: ({ x }) => [note(add2(x, [0, -1.1]), 'not away from 0', 15)] }],
}));
interface LP { s: V2; X: V2; Y: V2 }
P.push(defineProbe<LP, V2>({
  id: 'lie.rn-algebra/loop-closes', concept: 'lie.rn-algebra', pattern: 'place-point', prompt: 'X, Y, −X, then −Y: where does it end?', difficulty: 1,
  generate: (r) => tryGen(r, () => ({ s: [r.int(-4, -2), r.int(-3, -1)] as V2, X: [r.pick([2, 3, 4]), r.pick([-1, 0, 1])] as V2, Y: [r.pick([-1, 0, 1]), r.pick([2, 3])] as V2 }),
    ({ s, X, Y }) => Math.abs(cr2(X, Y)) > 3 && Math.abs(s[0] + X[0] + Y[0]) < 5.5 && s[1] + X[1] + Y[1] < 3.6),
  scene: ({ s, X, Y }) => {
    const a = add2(s, X), b = add2(a, Y), c = add2(b, mul2(X, -1));
    return scene2([-6, -4, 6, 4], grid(2), arr([-5.6, 3.4], add2([-5.6, 3.4], mul2(X, 0.35)), 'fixed', 'X', 2), arr([-5.6, 3.4], add2([-5.6, 3.4], mul2(Y, 0.3)), 'fixed', 'Y', 2),
      pt(s, 'given', 'start', 6), arr(s, a, 'accent', 'X', 3), arr(a, b, 'accent', 'Y', 3), arr(b, c, 'accent', '−X', 3), txt([3.6, 3.5], 'constant fields', 15, 'fixed'));
  },
  widget: ({ s, X, Y }) => ({ k: 'point', start: add2(add2(s, X), add2(Y, mul2(X, -1))), snap: 0.5 }),
  truth: ({ s }) => s,
  live: ({ s, X, Y }, p) => [arr(add2(s, Y), p, 'pred', '−Y ?', 2)],
  reveal: ({ s, Y }) => [truthPoint(s, 'back to start'), arr(add2(s, Y), s, 'truth', '−Y'), truthText([3.6, -3.5], 'gap = [X, Y] = 0', 17)],
  hints: ({ s, X, Y }) => [
    [ring(add2(s, Y), 0.5)],
    [nudge(add2(add2(s, Y), [0.4, 0]), add2(add2(s, mul2(Y, 0.4)), [0.4, 0]), 'undo Y')],
    [circ(s, 1, 'hint', 2, true)],
    [note([3.6, -3.5], 'fields never change', 15)],
  ],
  misconceptions: [{ test: (p, { s }) => dist2(p, s) > 0.4 && dist2(p, s) < 1.6, hint: ({ s }) => [note(add2(s, [0, -0.9]), 'constant: no gap', 15)] }],
}));

// ═════════════ lie.gl-algebra ═════════════
const m2 = (a: number[][], b: number[][]) => mul(a, b) as number[][];
interface CM { A: number[][]; B: number[][]; i: number; j: number }
const comm = ({ A, B }: CM) => subM(m2(A, B), m2(B, A)) as number[][];
const randM = (r: Rng) => [[r.int(-2, 2), r.int(-2, 2)], [r.int(-2, 2), r.int(-2, 2)]];
P.push(defineProbe<CM, number>({
  id: 'lie.gl-algebra/commutator-entry', concept: 'lie.gl-algebra', pattern: 'set-value', prompt: 'Set the marked entry of [A, B].', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ A: randM(r), B: randM(r), i: r.int(0, 1), j: r.int(0, 1) }), (c) => { const C = comm(c); return C[c.i]![c.j] !== 0 && Math.abs(C[c.i]![c.j]!) <= 8 && m2(c.A, c.B)[c.i]![c.j] !== C[c.i]![c.j]; }),
  scene: (c) => scene2([-6, -3, 6, 3],
    txt([-4.9, 1.3], 'A =', 22), mat([-4.3, 1.6], c.A, 'accent', 34),
    txt([-1.5, 1.3], 'B =', 22), mat([-0.9, 1.6], c.B, 'accent', 34),
    txt([2.2, 1.3], '[A, B] =', 20), mat([3.3, 1.6], [0, 1].map((a) => [0, 1].map((b) => (a === c.i && b === c.j ? '?' : '·'))), 'given', 34),
    txt([0, -1.4], '[A, B] = AB − BA', 18, 'fixed')),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 0, display: 'slider' }),
  truth: (c) => comm(c)[c.i]![c.j]!,
  reveal: (c) => [txt([-4.3, 0.25], 'AB', 15, 'truth'), mat([-4.3, -0.1], m2(c.A, c.B), 'truth', 34), txt([-2.55, -0.45], '−', 26, 'truth'),
    txt([-1.9, 0.25], 'BA', 15, 'truth'), mat([-1.9, -0.1], m2(c.B, c.A), 'truth', 34), txt([-0.15, -0.45], '=', 26, 'truth'),
    txt([0.5, 0.25], '[A, B]', 15, 'truth'), mat([0.5, -0.1], comm(c), 'truth', 34)],
  hints: (c) => [
    [mat([3.3, 1.6], [0, 1].map((a) => [0, 1].map((b) => (a === c.i && b === c.j ? '?' : ''))), 'hint', 34), note([3.3, 2.5], `row ${c.i + 1}, column ${c.j + 1}`, 15)],
    [box([0, -1.4], 4.6, 0.6)],
    [note([0, -2.1], `AB: ${m2(c.A, c.B)[c.i]![c.j]}`, 16)],
    [note([0, -2.7], `BA: ${m2(c.B, c.A)[c.i]![c.j]}`, 16)],
  ],
  misconceptions: [
    { test: (p, c) => p === m2(c.A, c.B)[c.i]![c.j], hint: () => [note([-3.6, -2.4], 'subtract BA too', 15)] },
    { test: (p, c) => p === -comm(c)[c.i]![c.j]!, hint: () => [note([-3.6, -2.4], 'AB − BA, not BA − AB', 15)] },
  ],
}));
interface GA { A: number[][]; g: number[][] }
const O_I: V2 = [-4, -1], O_G: V2 = [1.5, -1];
const colOf = (M: number[][], j: number): V2 => [M[0]![j]!, M[1]![j]!];
P.push(defineProbe<GA, V2>({
  id: 'lie.gl-algebra/arrow-at-g', concept: 'lie.gl-algebra', pattern: 'place-vector', prompt: 'Draw the arrow gA at corner g·e₁.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ A: [[r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1)]], g: r.pick([[[1, 1], [0, 1]], [[0, -1], [1, 0]], [[2, 0], [0, 1]], [[1, 0], [1, 1]], [[0, 1], [1, 0]], [[1, -1], [1, 1]]]) }),
    ({ A, g }) => { const a = colOf(A, 0), ga = colOf(m2(g, A), 0), ag = colOf(m2(A, g), 0); return len2(a) > 0.5 && dist2(ga, a) > 0.7 && dist2(ga, ag) > 0.5 && len2(ga) <= 2.3; }),
  scene: ({ A, g }) => {
    const ge1 = add2(O_G, colOf(g, 0)), ge2 = add2(O_G, colOf(g, 1));
    return scene2([-7, -3.6, 6, 3.6], grid(),
      poly(rectP(O_I[0], O_I[1], O_I[0] + 1, O_I[1] + 1), 'given', 2.5, false, true, true), pt(add2(O_I, [1, 0]), 'given', 'e₁', 5),
      arr(add2(O_I, [1, 0]), add2(O_I, add2([1, 0], colOf(A, 0))), 'accent', 'A e₁', 3), txt([O_I[0] + 0.5, 2.6], 'at I', 16, 'fixed'),
      poly([O_G, ge1, add2(ge1, colOf(g, 1)), ge2], 'given', 2.5, false, true, true), pt(ge1, 'given', 'g e₁', 5),
      txt([O_G[0] + 1, 2.6], 'at g', 16, 'fixed'), mat([4.4, 3.3], g, 'given', 26), txt([3.9, 3.0], 'g =', 16), mat([-6.2, 3.3], A, 'accent', 26), txt([-6.7, 3.0], 'A =', 16, 'accent'));
  },
  widget: ({ g }) => { const ge1 = add2(O_G, colOf(g, 0)); return { k: 'vector', from: ge1, start: c2(add2(ge1, [0.5, 0.5])), snap: 0.5 }; },
  truth: ({ A, g }) => add2(add2(O_G, colOf(g, 0)), colOf(m2(g, A), 0)),
  tolerance: 0.25,
  reveal: ({ A, g }) => { const ge1 = add2(O_G, colOf(g, 0)), a = colOf(A, 0), mid = add2(ge1, mul2(colOf(g, 0), a[0])), tip = add2(ge1, colOf(m2(g, A), 0));
    return [...(a[0] !== 0 ? [{ ...arr(ge1, mid, 'truth', `${a[0]}·g e₁`, 2), dash: true } as El2] : []),
      ...(a[1] !== 0 ? [{ ...arr(mid, tip, 'truth', `${a[1]}·g e₂`, 2), dash: true } as El2] : []),
      truthArrow(ge1, tip), truthText(c2(add2(mul2(add2(ge1, tip), 0.5), mul2(unit2(rot2v(sub2(tip, ge1), -PI / 2)), 0.45))), 'gA e₁', 15)]; },
  hints: ({ A, g }) => { const ge1 = add2(O_G, colOf(g, 0)), a = colOf(A, 0); return [
    [ring(add2(O_I, add2([1, 0], a)), 0.5)],
    [note([O_G[0] + 1, -3.1], 'push A e₁ by g', 15)],
    [circ(add2(ge1, colOf(m2(g, A), 0)), 0.9, 'hint', 2, true)],
    [a[0] !== 0 ? arr(ge1, add2(ge1, mul2(colOf(g, 0), a[0])), 'hint', `${a[0]}·g e₁`) : arr(ge1, add2(ge1, mul2(colOf(g, 1), a[1])), 'hint', `${a[1]}·g e₂`)],
  ]; },
  misconceptions: [
    { test: (p, { A, g }) => dist2(p, add2(add2(O_G, colOf(g, 0)), colOf(A, 0))) < 0.3, hint: () => [note([O_G[0] + 1, -3.1], 'g acts on the arrow', 15)] },
    { test: (p, { A, g }) => dist2(p, add2(add2(O_G, colOf(g, 0)), colOf(m2(A, g), 0))) < 0.3, hint: () => [note([O_G[0] + 1, -3.1], 'gA, not Ag', 15)] },
  ],
}));

// T_I GL(2) is every 2×2 matrix: even a singular A is a velocity at I, since I + tA stays invertible for small t.
interface SI { a: number; d: number }
const siFac = ({ a, d }: SI, t: number) => [1 + t * a, 1 + t * d] as const;
const siRoots = ({ a, d }: SI) => [a, d].filter((x) => x !== 0).map((x) => -1 / x);
const siTruth = (i: SI): [number, number] => {
  const r = siRoots(i);
  return [Math.max(-2, ...r.filter((x) => x < 0)), Math.min(2, ...r.filter((x) => x > 0))];
};
/** The unit square under I + tA, drawn centred at c (scale k); flat when a factor is 0. */
function siSquare(i: SI, t: number, c: V2, role: Role, label?: string): El2[] {
  const [sx, sy] = siFac(i, t), k = 0.26, hx = (k * sx) / 2, hy = (k * sy) / 2;
  const flat = Math.abs(sx) < 1e-9 || Math.abs(sy) < 1e-9;
  const shape: El2 = flat ? seg(c2(add2(c, [-hx || 0, -hy || 0])), c2(add2(c, [hx || 0, hy || 0])), role, 3, true)
    : poly(([[c[0] - hx, c[1] - hy], [c[0] + hx, c[1] - hy], [c[0] + hx, c[1] + hy], [c[0] - hx, c[1] + hy]] as V2[]).map(c2), role, 2, false, true, true);
  return [shape, ...(flat ? [txt([c[0], c[1] + 0.35], 'flat!', 13, role)] : []), ...(label ? [txt([c[0], c[1] - 0.75], label, 13, role)] : [])];
}
const siDet = ({ a, d }: SI) => { const f = (x: number) => (x === 0 ? '1' : `(1 ${x < 0 ? '−' : '+'} ${Math.abs(x) === 1 ? '' : Math.abs(x)}t)`); return `det = ${f(a)}${f(d)}`; };
P.push(defineProbe<SI, [number, number]>({
  id: 'lie.gl-algebra/stays-invertible', concept: 'lie.gl-algebra', pattern: 'mark-interval', prompt: 'Mark the widest interval around 0 without collapse.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ a: r.pick([-2, -1, 0, 1, 2]), d: r.pick([-2, -1, 0, 1, 2]) }),
    (i) => (i.a !== 0 || i.d !== 0) && (i.a * i.d <= 0 || r() < 0.3)),
  scene: (i) => scene2([-2.7, -2.5, 2.7, 3.1],
    seg([-2.2, 0], [2.2, 0], 'fixed', 2), txt([2.45, 0.3], 't', 14, 'fixed'),
    ...[-2, -1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2].flatMap((t) => [seg([t, -0.1], [t, 0.1], 'fixed', 1.5), txt([t, -0.35], n(t), 12, 'fixed')]),
    txt([-2.2, 2.25], 'A =', 16, 'accent'), mat([-1.85, 2.55], [[i.a, 0], [0, i.d]], 'accent', 26),
    txt([0.15, 2.25], 'I + tA', 16), ...siSquare(i, 0, [1.6, 1.6], 'given'), txt([1.6, 2.6], 't = 0', 13)),
  widget: () => ({ k: 'interval', min: -2, max: 2, step: 0.25 }),
  truth: siTruth,
  live: (i, p) => [...siSquare(i, p[0], [-1.2, -1.45], 'pred', `t = ${n(p[0])}`), ...siSquare(i, p[1], [1.2, -1.45], 'pred', `t = ${n(p[1])}`)],
  reveal: (i) => { const [L, U] = siTruth(i); return [{ k: 'interval', a: L, b: U, y: 0.45, role: 'truth', openA: L > -2, openB: U < 2 },
    truthText([(L + U) / 2, 0.85], 'every A works', 14)]; },
  hints: (i) => { const r = siRoots(i).filter((x) => Math.abs(x) <= 2), near = r.length ? r.reduce((b, x) => (Math.abs(x) < Math.abs(b) ? x : b)) : 0; return [
    [ring([1.6, 1.6], 0.55)],
    [note([-1.3, 1.55], siDet(i), 14)],
    [...(r.length ? r.map((x) => mark([x, 0], 'det = 0')) : [note([0, -0.8], 'never 0 here', 13)])],
    [...(r.length ? siSquare(i, near, [near, 1.05], 'hint', `t = ${n(near)}`).slice(0, 2) : [note([0, 0.6], 'whole ruler', 13)])],
  ]; },
  misconceptions: [
    { test: (p, i) => siRoots(i).some((x) => x > p[0] + 0.1 && x < p[1] - 0.1), hint: () => [note([0, -2.2], 'it goes flat first', 15)] },
    { test: (p) => Math.abs(p[1] - p[0]) < 0.6, hint: () => [note([0, -2.2], 'widest: push both ends', 15)] },
  ],
}));

// ═════════════ lie.so3-lie-algebra ═════════════
const AXES6: V3[] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
interface SB { w1: V3; w2: V3 }
const crossV = (a: V3, b: V3): V3 => v3(cross(a, b));
P.push(defineProbe<SB, V3>({
  id: 'lie.so3-lie-algebra/bracket-axis', concept: 'lie.so3-lie-algebra', pattern: 'place-point', prompt: 'Place the tip of [ω₁, ω₂].', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ w1: sc3(r.pick(AXES6), r.pick([1, 1.5])), w2: sc3(r.pick(AXES6), 1) }), ({ w1, w2 }) => norm(cross(w1, w2)) > 0.5),
  scene: ({ w1, w2 }) => scene3([
    ...axes3(),
    A3([0, 0, 0], w1, 'accent', 'ω₁', 5), A3([0, 0, 0], w2, 'given', 'ω₂', 5),
    T3([-1.5, 1.5, 1.5], '[ω̂₁, ω̂₂] = (ω₁ × ω₂)^', 'given', 16),
  ], { distance: 6, target: [0, 0, 0], yaw: 0.65, pitch: 0.45 }),
  widget: () => ({ k: 'point3', start: [1, 1, 1.2] }),
  truth: ({ w1, w2 }) => crossV(w1, w2),
  tolerance: 0.3,
  live: (_i, p) => [A3([0, 0, 0], p, 'pred', undefined)],
  reveal: ({ w1, w2 }) => [A3([0, 0, 0], crossV(w1, w2), 'truth', 'ω₁ × ω₂', 4)],
  hints: ({ w1, w2 }) => { const c = crossV(w1, w2), u = sc3(c, 1 / norm(c)); return [
    [ring3(w1, 0.25), ring3(w2, 0.25)],
    [note3([0, 0, 1.7], '⟂ to both')],
    [{ k: 'axis3', point: [0, 0, 0], dir: u, length: 4, role: 'hint' }],
    [{ k: 'path3', role: 'hint', pts: xs(0, 1, 12).map((s) => v3(mulV(expSO3(u, s * PI / 2), sc3(w1, 0.6 / norm(w1))))) }, note3(sc3(w1, 0.7), 'curl ω₁ → ω₂')],
  ]; },
  misconceptions: [{ test: (p, { w1, w2 }) => norm(add3(p, crossV(w1, w2))) < 0.3, hint: () => [note3([0, 0, 2.6], 'ω₁ × ω₂, not ω₂ × ω₁')] }],
}));
const SELF_OPTS = ['zero', 'double', 'same', 'perp'] as const;
type SO = typeof SELF_OPTS[number];
function selfCard(k: SO): Scene2 {
  const V: Box4 = [-2.2, -1.5, 2.2, 1.5], o: V2 = [0, -0.9];
  switch (k) {
    case 'zero': return card(V, pt([0, 0], 'given', undefined, 7), txt([0, 0.7], '0', 26));
    case 'double': return card(V, arr(o, [0, 1.3], 'accent', '2ω', 3));
    case 'same': return card(V, arr(o, [0, 0.2], 'accent', 'ω', 3));
    case 'perp': return card(V, arr(o, [1.3, -0.9], 'accent', '⟂ ω', 3));
  }
}
P.push(defineProbe<{ ord: SO[]; w: V3 }, number>({
  id: 'lie.so3-lie-algebra/self-bracket', concept: 'lie.so3-lie-algebra', pattern: 'pick-picture', prompt: 'What is the bracket of ω with itself?', difficulty: 1,
  generate: (r) => ({ ord: order(r, SELF_OPTS), w: r.pick([[0, 0, 1.2], [1.2, 0, 0], [0, 1.2, 0], [0.8, 0.8, 0]] as V3[]) }),
  scene: ({ w }) => scene3([floor(4), F3(I4, 'fixed', undefined, 0.5), A3([0, 0, 0], w, 'accent', 'ω', 4), { k: 'axis3', point: [0, 0, 0], dir: w, length: 3.5, role: 'accent' },
    T3([0, 0, 2.0], '[ω̂, ω̂] = ?', 'given', 18)], { distance: 6, target: [0, 0, 0.4], yaw: 0.6, pitch: 0.45 }),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(selfCard) }),
  truth: ({ ord }) => ord.indexOf('zero'),
  reveal: () => [T3([0, 0, -0.5], 'ω × ω = 0', 'truth', 20)],
  hints: ({ w }) => [
    [ring3([0, 0, 2.0], 0.35)],
    [note3([0, 0, 1.6], 'ω × ω')],
    [note3(sc3(w, 0.5), 'parallel: no area')],
    [note3([0, 0, -0.4], 'ω̂ω̂ − ω̂ω̂')],
  ],
}));

// ═════════════ lie.se3-lie-algebra ═════════════
interface SL { v1: V3; w1: V3; v2: V3; w2: V3; c: number }
const slLin = ({ v1, w1, v2, w2 }: SL): V3 => v3(cross(w1, v2).map((x, k) => x - cross(w2, v1)[k]!));
const XYZ = ['x', 'y', 'z'];
P.push(defineProbe<SL, number>({
  id: 'lie.se3-lie-algebra/linear-part', concept: 'lie.se3-lie-algebra', pattern: 'set-value', prompt: 'Set one entry of the bracket’s v.', difficulty: 3,
  promptFor: ({ c }) => `Set the ${XYZ[c]}-entry of [ξ₁, ξ₂]’s v.`,
  generate: (r) => tryGen(r, () => ({ v1: r.pick(AXES6), w1: r.pick(AXES6), v2: r.pick(AXES6), w2: r.pick(AXES6), c: r.int(0, 2) }),
    (i) => { const L = slLin(i), a = v3(cross(i.w1, i.v2)); return L[i.c] !== 0 && a[i.c] !== L[i.c] && norm(cross(i.w1, i.w2)) > 0.5; }),
  scene: (i) => scene2([-6, -3, 6, 3],
    txt([-4.2, 2.3], 'ξ₁', 22, 'accent'), txt([-4.2, 1.2], `v₁ = ${tup(i.v1)}`, 17), txt([-4.2, 0.4], `ω₁ = ${tup(i.w1)}`, 17),
    txt([0, 2.3], 'ξ₂', 22, 'accent'), txt([0, 1.2], `v₂ = ${tup(i.v2)}`, 17), txt([0, 0.4], `ω₂ = ${tup(i.w2)}`, 17),
    txt([4.2, 2.3], '[ξ₁, ξ₂]', 22), txt([4.2, 1.2], `v = ${tup([0, 1, 2].map((k) => (k === i.c ? '?' : '·')))}`, 17),
    txt([0, -1.2], 'v = ω₁ × v₂ − ω₂ × v₁', 18, 'fixed')),
  widget: () => ({ k: 'value', min: -2, max: 2, step: 1, start: 0, display: 'slider' }),
  truth: (i) => slLin(i)[i.c]!,
  reveal: (i) => [truthText([4.2, 0.4], `v = ${tup(slLin(i))}`, 18)],
  hints: (i) => [
    [box([4.2, 1.2], 3.2, 0.6)],
    [box([0, -1.2], 5.2, 0.6)],
    [note([-3, -2.1], `ω₁ × v₂ = ${tup(v3(cross(i.w1, i.v2)))}`, 15)],
    [note([3, -2.1], `ω₂ × v₁ = ${tup(v3(cross(i.w2, i.v1)))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => p === -slLin(i)[i.c]! && p !== 0, hint: () => [note([0, -2.7], 'ω₁ × v₂ comes first', 15)] },
    { test: (p, i) => p === v3(cross(i.w1, i.v2))[i.c], hint: () => [note([0, -2.7], 'subtract ω₂ × v₁ too', 15)] },
  ],
}));
const SLIDE_OPTS = ['0', '(v₁ × v₂, 0)', '(0, v₁ × v₂)', '(v₁ + v₂, 0)'];
P.push(defineProbe<{ ord: string[]; v1: V3; v2: V3 }, number>({
  id: 'lie.se3-lie-algebra/two-slides', concept: 'lie.se3-lie-algebra', pattern: 'pick-picture', prompt: 'What is the bracket of two slides?', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ord: order(r, SLIDE_OPTS), v1: sc3(r.pick(AXES6), 1.2), v2: sc3(r.pick(AXES6), 1.2) }), ({ v1, v2 }) => norm(cross(v1, v2)) > 0.5),
  scene: ({ v1, v2 }) => scene3([
    floor(4), { k: 'box3', g: homog(identity(3), [0, 0, 0.3]), half: [0.3, 0.3, 0.3], role: 'given', opacity: 0.4 },
    A3([0, 0, 0.3], add3([0, 0, 0.3], v1), 'accent', 'v₁', 4), A3([0, 0, 0.3], add3([0, 0, 0.3], v2), 'accent', 'v₂', 4),
    T3([0, 0, 2.2], 'ξ_i = (v_i, 0)', 'given', 17),
  ], { distance: 6.5, target: [0, 0, 0.4], yaw: 0.6, pitch: 0.45 }),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 22)) }),
  truth: ({ ord }) => ord.indexOf('0'),
  reveal: ({ v1, v2 }) => [{ k: 'path3', pts: [[0, 0, 0.3], add3([0, 0, 0.3], v1), add3(add3([0, 0, 0.3], v1), v2), add3([0, 0, 0.3], v2), [0, 0, 0.3]], role: 'truth', width: 3 }, T3([0, 0, -0.6], 'slides commute: 0', 'truth', 18)],
  hints: ({ v1, v2 }) => [
    [ring3([0, 0, 2.2], 0.4)],
    [note3([0, 0, 1.7], 'ω₁ = ω₂ = 0')],
    [note3([0, 0, -0.4], 'every × has an ω')],
    [{ k: 'path3', pts: [[0, 0, 0.3], add3([0, 0, 0.3], v1), add3(add3([0, 0, 0.3], v1), v2)], role: 'hint', width: 2.5 }],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === '(v₁ × v₂, 0)' || ord[p] === '(0, v₁ × v₂)', hint: () => [note3([0, 0, 2.7], 'cross terms need an ω')] }],
}));
interface SS { s: 1 | -1; v: V2 }
P.push(defineProbe<SS, V2>({
  id: 'lie.se3-lie-algebra/spin-slide', concept: 'lie.se3-lie-algebra', pattern: 'place-vector', prompt: 'Draw the slide of [spin, slide].', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ s: r.sign(), v: [r.int(-2, 2), r.int(-2, 2)] as V2 }), ({ v }) => len2(v) >= 1.4 && dist2(v, [0.5, 0.5]) > 0.8),
  scene: ({ s, v }) => scene2([-5, -3.8, 5, 3.8], grid(2),
    ...axisDot([0, 0]), ...spin([0, 0], s, 'accent', 0.7, s > 0 ? 'ω = +ẑ' : 'ω = −ẑ'),
    arr([0, 0], v, 'given', 'v', 3), txt([-3.3, 3.3], 'top view', 15, 'fixed'), txt([3.1, 3.3], '[(0, ω), (v, 0)]', 17)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, 0.5], snap: 0.5 }),
  truth: ({ s, v }) => c2([-s * v[1], s * v[0]]),
  reveal: ({ s, v }) => [truthArrow([0, 0], c2([-s * v[1], s * v[0]]), 'ω × v')],
  hints: ({ s, v }) => [
    [ring(v, 0.45)],
    [note([3.1, 2.5], 'v = ω × v', 16)],
    [arcR([0, 0], len2(v), Math.min(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + s * PI / 2), Math.max(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + s * PI / 2), 'hint', true)],
    [note([3.1, -3.2], s > 0 ? 'turn v 90° ccw' : 'turn v 90° cw', 15)],
  ],
  misconceptions: [{ test: (p, { s, v }) => dist2(p, [s * v[1], -s * v[0]]) < 0.3, hint: () => [note([-3, -3.2], 'ω × v, not v × ω', 15)] }],
}));

// ═════════════ lie.one-parameter-subgroup ═════════════
interface OP { q: V2; th: number; s: 2 | -1 }
// φ(t) = spin about pivot q at θ per unit time: φ(t) = (tθ, q − R(tθ)q).
const opPose = ({ q, th }: OP, t: number): Pose2 => { const a = th * DEG * t, p = sub2(q, rot2v(q, a)); return { t: wrap(a), x: cl(p[0]), y: cl(p[1]) }; };
P.push(defineProbe<OP, Pose2>({
  id: 'lie.one-parameter-subgroup/phi-2-and-back', concept: 'lie.one-parameter-subgroup', pattern: 'place-frame', prompt: 'Given φ(1), place φ(2) or φ(−1).', difficulty: 3,
  promptFor: ({ s }) => (s === 2 ? 'Given φ(1), place φ(2).' : 'Given φ(1), place φ(−1).'),
  generate: (r) => tryGen(r, () => ({ q: [r.int(-2, 2), r.int(-2, 2)] as V2, th: r.pick([90, -90]), s: r.pick([2, -1] as const) }),
    (i) => len2(i.q) >= 1.4 && [1, i.s].every((t) => inView(opPose(i, t))) && dist2(org(opPose(i, i.s)), [0, 0]) > 1),
  scene: (i) => scene2(VIEW_SE2, grid(2),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'φ(0) = e', 0.9), fr(opPose(i, 1), 'accent', 'φ(1)', 0.9),
    pathE((t) => org(opPose(i, t)), 0, 1, 'accent', true, 30)),
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: (i) => opPose(i, i.s),
  reveal: (i) => [truthFrame(opPose(i, i.s), i.s === 2 ? 'φ(2)' : 'φ(−1)'), pathE((t) => org(opPose(i, t)), Math.min(0, i.s), Math.max(1, i.s), 'truth', true, 40)],
  hints: (i) => [
    [ring(org(opPose(i, 1)), 0.6)],
    [note([4, 4], i.s === 2 ? 'φ(2) = φ(1)φ(1)' : 'φ(−1) = φ(1)⁻¹', 16)],
    [circ(org(opPose(i, i.s)), 1.4, 'hint', 2, true)],
    [pathE((t) => org(opPose(i, t)), i.s === 2 ? 1 : 0, i.s === 2 ? 1.5 : -0.5, 'hint', true, 20, 2.5)],
  ],
  misconceptions: [
    { test: (p, i) => i.s === 2 && dist2(org(p), mul2(org(opPose(i, 1)), 2)) < 0.3, hint: () => [note([4, 3.3], 'compose, don’t add', 15)] },
    { test: (p, i) => i.s === -1 && dist2(org(p), mul2(org(opPose(i, 1)), -1)) < 0.3 && !sameP(p, opPose(i, -1)), hint: () => [note([4, 3.3], 'run the same curve backwards', 15)] },
  ],
}));
type SP = 'steady' | 'speed' | 'offset' | 'wobble';
function spinPlot(k: SP): Scene2 {
  const f = (t: number) => (k === 'steady' ? 0.9 * t : k === 'speed' ? 0.35 * t * t : k === 'offset' ? 0.8 + 0.55 * t : 1.2 * Math.sin(1.6 * t));
  return card([-0.6, -1.6, 3.6, 2.4], arr([0, 0], [3.3, 0], 'fixed', undefined, 1.5), arr([0, -1.4], [0, 2.3], 'fixed', undefined, 1.5),
    txt([3.3, -0.35], 't', 14, 'fixed'), txt([-0.3, 2.1], 'θ', 14, 'fixed'), pathE((t) => [t, f(t)], 0, 2.4, 'accent', false, 30, 3));
}
P.push(defineProbe<{ ord: SP[] }, number>({
  id: 'lie.one-parameter-subgroup/steady-spin', concept: 'lie.one-parameter-subgroup', pattern: 'pick-picture', prompt: 'Which turning angle θ(t) is a subgroup?', difficulty: 2,
  generate: (r) => ({ ord: order(r, ['steady', 'speed', 'offset', 'wobble'] as SP[]) }),
  scene: () => scene2([-5, -3, 5, 3],
    circ([-2.4, 0], 1.8, 'given', 2.5), pt([-0.6, 0], 'fixed', 'e', 5), ...[1, 2, 3].map((k) => pt(c2(add2([-2.4, 0], mul2(u2(k * 0.6), 1.8))), 'accent', `φ(${k})`, 5)),
    txt([2.6, 1], 'φ(s + t) = φ(s)φ(t)', 20), txt([2.6, -0.2], 'θ(s + t) = θ(s) + θ(t)', 17, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(spinPlot) }),
  truth: ({ ord }) => ord.indexOf('steady'),
  reveal: () => [truthText([2.6, -2.2], 'θ = ωt: steady', 18)],
  hints: () => [
    [box([2.6, 1], 4.4, 0.7)],
    [note([2.6, -1.0], 'θ(0) = 0', 16)],
    [note([2.6, -1.6], 'equal steps, turns', 14)],
    [...[1, 2, 3].map((k) => arcR([-2.4, 0], 1.4, (k - 1) * 0.6, k * 0.6 - 0.05, 'hint'))],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'offset', hint: () => [note([2.6, -2.6], 'φ(0) must be e', 15)] }],
}));

// ═════════════ lie.exp-map ═════════════
interface EM { ax: Ax; th: number; s: number }
const emR = ({ ax, th }: EM, s: number) => homog(axisRot(ax, th * s * DEG), [0, 0, 0]);
const perpAx = (ax: Ax): Ax => (ax === 'z' ? 'x' : ax === 'x' ? 'y' : 'z');
P.push(defineProbe<EM, Mat>({
  id: 'lie.exp-map/scale-generator', concept: 'lie.exp-map', pattern: 'place-frame', prompt: 'Given exp(ξ), place exp(sξ).', difficulty: 2,
  promptFor: ({ s }) => `Given exp(ξ), place exp(${s === -1 ? '−' : s}ξ).`,
  generate: (r) => tryGen(r, () => ({ ax: r.pick(['x', 'y', 'z'] as const), th: r.pick([30, 45, 60]), s: r.pick([2, 3, -1]) }), ({ th, s }) => Math.abs(th * s) <= 180 && th * s !== 180),
  scene: (i) => {
    const p = AXV[perpAx(i.ax)];
    return scene3([
      floor(4), F3(I4, 'fixed', 'e', 1.1), { k: 'axis3', point: [0, 0, 0], dir: AXV[i.ax], length: 3.4, role: 'accent' },
      A3([0, 0, 0], sc3(AXV[i.ax], 0.8), 'accent', 'ξ', 4),
      F3(emR(i, 1), 'accent', 'exp(ξ)', 1.1, 0.75),
      { k: 'path3', pts: turnPath(AXV[i.ax], sc3(p, 1.1), i.th * DEG), role: 'accent', width: 2.5 },
    ], { distance: 6, target: [0, 0, 0.3], yaw: 0.6, pitch: 0.5 });
  },
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: (i) => emR(i, i.s),
  reveal: (i) => { const p = sc3(AXV[perpAx(i.ax)], 1.1), w = AXV[i.ax];
    return [F3(emR(i, i.s), 'truth', `exp(${i.s === -1 ? '−' : i.s}ξ)`, 1.1), { k: 'path3', pts: turnPath(w, p, i.th * i.s * DEG), role: 'truth', width: 3 },
      ...Array.from({ length: Math.abs(i.s) + 1 }, (_, k): El3 => ({ k: 'point3', at: v3(mulV(expSO3(w, Math.sign(i.s) * k * i.th * DEG), p)), size: 0.035, role: 'truth' }))]; },
  hints: (i) => { const p = sc3(AXV[perpAx(i.ax)], 1.1); return [
    [ring3(v3(mulV(rotOf(emR(i, 1)), p)), 0.25)],
    [note3(sc3(AXV[i.ax], 1.9), i.s > 0 ? 'same axis, further' : 'same axis, back')],
    [{ k: 'path3', pts: turnPath(AXV[i.ax], p, i.th * i.s * DEG), role: 'hint', width: 2.5 }],
    [note3([0, 0, -0.5], `${i.th}° × ${i.s === -1 ? '−1' : i.s}`)],
  ]; },
  misconceptions: [{ test: (p, i) => matErr(p, emR(i, -i.s)) < 0.3, hint: () => [note3([0, 0, 2.2], 'wrong way round')] }],
}));
interface EH { q: V2; th: number }
const ehPose = ({ q, th }: EH, t: number): Pose2 => opPose({ q, th, s: 2 }, t);
P.push(defineProbe<EH, Pose2>({
  id: 'lie.exp-map/half-generator', concept: 'lie.exp-map', pattern: 'place-frame', prompt: 'Halve ξ: place exp(ξ/2).', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ q: [r.int(-2, 2), r.int(-2, 2)] as V2, th: r.pick([90, -90, 180, 120, -120]) }), (i) => len2(i.q) >= 1.4 && inView(ehPose(i, 1)) && inView(ehPose(i, 0.5))),
  scene: (i) => { const xi = mul2([i.q[1], -i.q[0]], i.th * DEG);
    return scene2(VIEW_SE2, grid(2),
      fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.9), arr([0, 0], c2(mul2(xi, 0.5)), 'accent', 'ξ/2', 3), ...spin([0, 0], i.th, 'accent', 0.4),
      fr(ehPose(i, 1), 'accent', 'exp(ξ)', 0.9), pathE((t) => org(ehPose(i, t)), 0, 1, 'accent', true, 30)); },
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.25, ang: 15 * DEG } }),
  truth: (i) => ehPose(i, 0.5),
  reveal: (i) => [truthFrame(ehPose(i, 0.5), 'exp(ξ/2)')],
  hints: (i) => [
    [ring(org(ehPose(i, 1)), 0.6)],
    [note([4, 4], 'half the time', 16)],
    [circ(org(ehPose(i, 0.5)), 1.1, 'hint', 2, true)],
    [pt(i.q, 'hint', 'turn centre', 5), seg(i.q, org(ehPose(i, 0.5)), 'hint', 1.5, true)],
  ],
  misconceptions: [{ test: (p, i) => dist2(org(p), mul2(org(ehPose(i, 1)), 0.5)) < 0.3, hint: () => [note([4, 3.3], 'stay on the curve', 15)] }],
}));

// ═════════════ lie.exp-local-diffeo ═════════════
// exp(tξ) on the circle for ξ = c: one-to-one on any half-open interval of width 2π/c; around 0, (−π/c, π/c).
interface LD { c: number; k1: number; k2: number }
const LD_C = [0.5, 1, 1.5, 2, 3];
const ldU = (c: number) => PI / c;
const ldLine = ({ c, k1, k2 }: LD): El2[] => {
  const u = ldU(c), out: El2[] = [seg([-k1 * u - 0.15 * u, 0], [k2 * u + 0.15 * u, 0], 'fixed', 2)];
  for (let k = -2 * k1; k <= 2 * k2; k++) { const x = (k * u) / 2; out.push(seg([x, -0.04 * u], [x, 0.04 * u], 'fixed', 1.5), ...(k % 2 === 0 || 2 * c <= 2 ? [txt([x, -0.14 * u], piText(k, Math.round(2 * c)), 12, 'fixed')] : [])); }
  return out;
};
const ldCirc = (c: number): { o: V2; R: number } => { const u = ldU(c), R = 0.42 * u; return { o: [0, R + 0.62 * u], R }; };
const ldOk = (p: readonly number[], c: number) => Math.abs(p[1]! - p[0]! - 2 * ldU(c)) <= ldU(c) / 8 + 1e-9 && p[0]! < -1e-9 && p[1]! > 1e-9;
P.push(defineProbe<LD, [number, number]>({
  id: 'lie.exp-local-diffeo/one-to-one-interval', concept: 'lie.exp-local-diffeo', pattern: 'mark-interval', prompt: 'Mark the widest one-to-one interval around 0.', difficulty: 3,
  generate: (r) => ({ c: r.pick(LD_C), k1: r.pick([2, 3]), k2: r.pick([2, 3]) }),
  scene: (i) => { const u = ldU(i.c), { o, R } = ldCirc(i.c);
    return scene2([-i.k1 * u - 0.3 * u, -0.5 * u, i.k2 * u + 0.3 * u, o[1] + R + 0.2 * u], ...ldLine(i), txt([i.k2 * u + 0.2 * u, 0.12 * u], 't', 14, 'fixed'),
      circ(o, R, 'given', 2.5), pt([o[0] + R, o[1]], 'fixed', 'e', 4), txt([-(i.k1 - 0.6) * u, o[1]], `exp(tξ), ξ = ${n(i.c)}`, 15, 'accent')); },
  widget: (i) => ({ k: 'interval', min: -i.k1 * ldU(i.c), max: i.k2 * ldU(i.c), step: ldU(i.c) / 4 }),
  truth: ({ c }) => [-ldU(c), ldU(c)],
  judge: (p, { c }) => { const e = Math.abs(p[1] - p[0] - 2 * ldU(c)) + (p[0] < 0 ? 0 : p[0] + 0.1) + (p[1] > 0 ? 0 : -p[1] + 0.1); return { ok: ldOk(p, c), err: e }; },
  live: ({ c }, p) => { const { o, R } = ldCirc(c), u = ldU(c), a = p[0] * c, b = p[1] * c; const els: El2[] = [arcR(o, R + 0.03 * u, a, b, 'pred')];
    if (b - a > 2 * PI + 1e-6) els.push(arcR(o, R + 0.1 * u, a + 2 * PI, b, 'pred'), txt([o[0], o[1]], 'twice!', 13, 'pred')); return els; },
  reveal: ({ c }) => { const { o, R } = ldCirc(c), u = ldU(c); return [
    { k: 'interval', a: -u, b: u, y: 0.2 * u, role: 'truth', openA: true, openB: true },
    arcR(o, R + 0.08 * u, -PI + 0.04, PI - 0.04, 'truth'), truthPoint([o[0] - R, o[1]], 'tξ = ±π'),
    truthText([o[0] + R + 0.9 * u, o[1] + 0.3 * u], `width ${piText(4, Math.round(2 * c))}`, 15)]; },
  hints: ({ c }) => { const { o, R } = ldCirc(c), u = ldU(c); return [
    [ring([o[0] + R, o[1]], 0.1 * u)],
    [note([0, 0.25 * u], 'wraps each turn', 14)],
    [{ k: 'interval', a: -2 * u, b: 2 * u, y: -0.32 * u, role: 'hint' }, note([1.2 * u, -0.42 * u], 'too wide', 13)],
    [pt([o[0] - R, o[1]], 'hint', 'tξ = ±π', 5)],
  ]; },
  misconceptions: [
    { test: (p, { c }) => p[1] - p[0] > 2 * ldU(c) + ldU(c) / 8, hint: ({ c }) => [note([0, 0.36 * ldU(c)], 'covers some points twice', 14)] },
    { test: (p, { c }) => Math.abs(p[1] - p[0] - 2 * ldU(c)) <= ldU(c) / 8 && !ldOk(p, c), hint: ({ c }) => [note([0, 0.36 * ldU(c)], 'keep 0 inside', 14)] },
    { test: (p, { c }) => p[1] - p[0] < 2 * ldU(c) - ldU(c) / 8, hint: ({ c }) => [note([0, 0.36 * ldU(c)], 'widest: stretch it', 14)] },
  ],
}));
interface FR { c: number }
P.push(defineProbe<FR, number>({
  id: 'lie.exp-local-diffeo/first-repeat', concept: 'lie.exp-local-diffeo', pattern: 'set-value', prompt: 'When does exp(tξ) first repeat e?', difficulty: 2,
  generate: (r) => ({ c: r.pick([1, 2, 4, 0.5]) }),
  scene: ({ c }) => scene2([-4.6, -3.2, 4.6, 3.2], circ([0, 0], 2.2, 'given', 2.5), pt([2.2, 0], 'fixed', 'e', 6),
    txt([-3.2, 2.7], `ξ = ${n(c)} rad/s`, 17, 'accent'), txt([3.2, 2.7], 'slider: t/π', 15, 'fixed'), ...spin([0, 0], 1, 'accent', 0.6)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ c }) => 2 / c,
  reveal: ({ c }) => [arcR([0, 0], 2.5, 0.03, 2 * PI - 0.03, 'truth'), truthText([0, -2.8], `t = ${c >= 1 ? piText(2, c) : piText(Math.round(2 / c), 1)}`, 20)],
  hints: ({ c }) => [
    [ring([2.2, 0], 0.5)],
    [note([0, 0.6], 'one full turn', 15)],
    [note([0, -0.2], 'angle = ξ·t = 2π', 15)],
    [arcR([0, 0], 2.55, 0, PI, 'hint'), pt([-2.2, 0], 'hint', 'half turn', 6), note([0, -1.0], `half: t = ${c >= 1 ? piText(1, c) : piText(Math.round(1 / c), 1)}`, 15)],
  ],
  misconceptions: [{ test: (p, { c }) => Math.abs(p - 1 / c) < 0.01, hint: () => [note([0, -2.0], 'half a turn is not e', 15)] }],
}));
// The tangent map of exp at 0 is the identity: a small interval of t maps to an arc of the same size (times ξ).
interface SBI { c: number; d: number }
const SB_O: V2 = [3.3, 0.9], SB_R = 1.1;
P.push(defineProbe<SBI, [number, number]>({
  id: 'lie.exp-local-diffeo/small-ball-image', concept: 'lie.exp-local-diffeo', pattern: 'mark-interval', prompt: 'Mark the angles the small interval reaches.', difficulty: 2,
  generate: (r) => ({ c: r.pick([0.5, 2, 3]), d: r.pick([0.2, 0.4, 0.6]) }),
  scene: ({ c, d }) => { const e = add2(SB_O, [SB_R, 0]); return scene2([-2.4, -0.9, 6.0, 2.8],
    seg([-2.1, 0], [2.1, 0], 'fixed', 2), ...[-2, -1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2].flatMap((t) => [seg([t, -0.07], [t, 0.07], 'fixed', 1.5), txt([t, -0.3], n(t), 12, 'fixed')]),
    txt([-1.8, 0.35], 'angle', 13, 'fixed'),
    seg([-2.1, 1.6], [2.1, 1.6], 'fixed', 2), ...[-1, 0, 1].flatMap((t) => [seg([t, 1.53], [t, 1.67], 'fixed', 1.5), txt([t, 1.35], n(t), 12, 'fixed')]),
    seg([-d, 1.6], [d, 1.6], 'accent', 6), txt([0, 2.1], `t ∈ [−${n(d)}, ${n(d)}]`, 13, 'accent'), txt([-1.8, 1.95], 't-line', 13, 'fixed'),
    circ(SB_O, SB_R, 'given', 2.5), seg(c2(add2(e, [0, -1.0])), c2(add2(e, [0, 1.3])), 'fixed', 1.5, true), pt(e, 'fixed', 'e', 5),
    arr(e, c2(add2(e, [0, 0.4 * c])), 'accent', `ξ = ${n(c)}`, 3), txt([SB_O[0], SB_O[1] - SB_R - 0.35], 'exp(tξ)', 14, 'accent')); },
  widget: () => ({ k: 'interval', min: -2, max: 2, step: 0.1 }),
  truth: ({ c, d }) => [cl(-c * d), cl(c * d)],
  live: (_i, p) => [arcR(SB_O, SB_R + 0.08, p[0], p[1], 'pred')],
  reveal: ({ c, d }) => { const e = add2(SB_O, [SB_R, 0]), L = c * d * SB_R; return [
    { k: 'interval', a: -c * d, b: c * d, y: 0.3, role: 'truth' }, arcR(SB_O, SB_R + 0.08, -c * d, c * d, 'truth'),
    { ...seg(c2(add2(e, [0.25, -L])), c2(add2(e, [0.25, L])), 'truth', 3), dash: true } as El2, truthText([SB_O[0], SB_O[1] + SB_R + 0.4], 'tangent ≈ arc', 14)]; },
  hints: ({ c, d }) => { const e = add2(SB_O, [SB_R, 0]); return [
    [ring(e, 0.3), ring([0, 1.6], 0.3)],
    [nudge(c2(add2(e, [-0.3, -0.2])), c2(add2(e, [-0.3, 0.3])), 'speed ξ')],
    [seg(c2(add2(e, [0.25, -c * d * SB_R])), c2(add2(e, [0.25, c * d * SB_R])), 'hint', 3), note(c2(add2(e, [0.85, -0.25])), 'arc ≈ this', 13)],
    [mark(c2(add2(SB_O, mul2(u2(c * d), SB_R))), 'angle ξ·δ')],
  ]; },
  misconceptions: [{ test: (p, { c, d }) => c !== 1 && Math.abs(p[0] + d) < 0.06 && Math.abs(p[1] - d) < 0.06, hint: () => [note([0, -0.7], 'speed ξ stretches it', 14)] }],
}));
// d/ds exp(sξ) at s = 0 is ξ itself: the first velocity of the moving frame is ξ's slide.
interface VZ { v: V2; w: number }
const vzA = (v: V2): V2 => [v[0] < 0 ? -2.8 : -6.1, v[1] > 0 ? 2.2 : 4.2];
P.push(defineProbe<VZ, V2>({
  id: 'lie.exp-local-diffeo/velocity-at-zero', concept: 'lie.exp-local-diffeo', pattern: 'place-vector', prompt: 'Draw the origin’s velocity as it leaves e.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ v: [r.pick([2.5, 3, 3.5, -2.5]), r.pick([-2, -1, 0, 1, 2])] as V2, w: r.pick([90, -90, 120, -120]) }),
    ({ v, w }) => [0.25, 0.5, 0.75, 1].every((s) => inView(expSE2(v, w * DEG, s), 0.9)) && dist2(org(expSE2(v, w * DEG)), v) > 1 && len2(v) >= 1.5),
  scene: ({ v, w }) => scene2(VIEW_SE2, grid(2),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8),
    ...[0.5].map((s) => fr(expSE2(v, w * DEG, s), 'fixed', undefined, 0.6, true)), fr(expSE2(v, w * DEG), 'accent', 'exp(ξ)', 0.8),
    pathE((s) => org(expSE2(v, w * DEG, s)), 0, 1, 'accent', true, 30),
    arr(vzA(v), c2(add2(vzA(v), v)), 'accent', 'v', 3), ...spin(add2(vzA(v), [v[0] + (v[0] > 0 ? 0.7 : -0.7), v[1]]), w, 'accent', 0.3, `ω = ${w}°`),
    txt([4.2, 4.0], 'ξ = (v, ω)', 16, 'accent')),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-0.5, -1], snap: 0.25 }),
  truth: ({ v }) => c2(v),
  tolerance: 0.3,
  reveal: ({ v, w }) => [truthArrow([0, 0], c2(v), 'velocity = v'), pathE((s) => org(expSE2(v, w * DEG, s)), 0, 0.3, 'truth', false, 12, 3)],
  hints: ({ v, w }) => { const q = org(expSE2(v, w * DEG, 0.05)); return [
    [ring([0, 0], 0.45), ring(c2(add2(vzA(v), mul2(v, 0.5))), 0.45)],
    [nudge([0, 0], c2(mul2(q, 0.9 / (len2(q) || 1))), 'leaves e')],
    [seg(c2(mul2(unit2(v), -1.5)), c2(mul2(unit2(v), 3.5)), 'hint', 1.5, true), note([4.2, -4.0], 'tangent at e', 14)],
    [{ ...arr([0, 0], c2(mul2(q, 20)), 'hint', 'first step ×20', 2), dash: true } as El2],
  ]; },
  misconceptions: [{ test: (p, { v, w }) => dist2(p, org(expSE2(v, w * DEG))) < 0.35, hint: () => [note([4.2, -3.4], 'slope at 0, not chord', 15)] }],
}));
// exp on diagonal matrices: diag(a, b) ↦ diag(e^a, e^b). A tiny square at 0 lands as a near-copy at I.
interface SQ { a: number; b: number }
const SQ_L: V2 = [-3, -0.3], SQ_R: V2 = [2.8, -0.3], SQ_Z = 4;
const sqW = ([x, y]: V2): V2 => c2(add2(SQ_R, mul2([x - 1, y - 1], SQ_Z)));
P.push(defineProbe<SQ, V2>({
  id: 'lie.exp-local-diffeo/small-square', concept: 'lie.exp-local-diffeo', pattern: 'place-point', prompt: 'Where does exp send the marked corner?', difficulty: 2,
  generate: (r) => ({ a: r.pick([0.2, 0.3, -0.2, -0.3]), b: r.pick([0.2, 0.3, -0.2, -0.3]) }),
  scene: ({ a, b }) => {
    const axes = (o: V2, lo: string, lab: [string, string]): El2[] => [seg([o[0] - 2.2, o[1]], [o[0] + 2.2, o[1]], 'fixed', 1.5), seg([o[0], o[1] - 2.2], [o[0], o[1] + 2.2], 'fixed', 1.5),
      ...[-2, -1, 1, 2].flatMap((k) => [seg([o[0] + 0.4 * k, o[1] - 0.07], [o[0] + 0.4 * k, o[1] + 0.07], 'fixed', 1.2), seg([o[0] - 0.07, o[1] + 0.4 * k], [o[0] + 0.07, o[1] + 0.4 * k], 'fixed', 1.2)]),
      txt([o[0] + 0.8, o[1] - 0.3], lo === '0' ? '0.2' : '1.2', 11, 'fixed'), txt([o[0] + 2.3, o[1] + 0.3], lab[0], 13, 'fixed'), txt([o[0] + 0.35, o[1] + 2.35], lab[1], 13, 'fixed')];
    const C = add2(SQ_L, mul2([a, b], SQ_Z));
    return scene2([-6, -3, 6, 3.3],
      ...axes(SQ_L, '0', ['a', 'b']), ...axes(SQ_R, 'I', ['d₁', 'd₂']),
      poly([SQ_L, [C[0], SQ_L[1]], C, [SQ_L[0], C[1]]].map((q) => c2(q as V2)), 'accent', 2, false, true, true), pt(SQ_L, 'fixed', '0', 5), pt(c2(C), 'accent', `(${n(a)}, ${n(b)})`, 6),
      pt(SQ_R, 'given', 'I', 6), txt([-3, 2.9], 'diag(a, b)', 15, 'fixed'), txt([2.8, 2.9], 'diag(d₁, d₂)', 15, 'fixed'), arr([-0.6, 2.2], [0.6, 2.2], 'given', 'exp', 2.5));
  },
  widget: () => ({ k: 'point', start: [5.2, -2.6], snap: 0.1 }),
  truth: ({ a, b }) => sqW([Math.exp(a), Math.exp(b)]),
  tolerance: 0.32,
  live: ({ a, b }, p) => [poly([SQ_R, [p[0], SQ_R[1]], p, [SQ_R[0], p[1]]].map((q) => c2(q as V2)), 'pred', 1.5, true, true)],
  reveal: ({ a, b }) => { const T = sqW([Math.exp(a), Math.exp(b)]); return [poly([SQ_R, [T[0], SQ_R[1]], T, [SQ_R[0], T[1]]].map((q) => c2(q as V2)), 'truth', 2, false, true, true),
    truthPoint(T, `(${n(Math.exp(a))}, ${n(Math.exp(b))})`), truthText([2.8, -2.75], 'I + ξ, nearly', 14)]; },
  hints: ({ a, b }) => [
    [ring(SQ_L, 0.4), ring(SQ_R, 0.4)],
    [note([0, -1.2], 'exp(0) = I', 15)],
    [circ(sqW([1 + a, 1 + b]), 0.6, 'hint', 2, true)],
    [poly([SQ_R, [sqW([1 + a, 1])[0], SQ_R[1]], sqW([1 + a, 1 + b]), [SQ_R[0], sqW([1, 1 + b])[1]]].map((q) => c2(q as V2)), 'hint', 1.5, true, true), note([0, -1.9], 'same small offset', 14)],
  ],
  misconceptions: [{ test: (p, { a, b }) => dist2(p, sqW([1 - a, 1 - b])) < 0.4, hint: () => [note([0, -2.6], 'same direction as ξ', 15)] }],
}));

// ═════════════ lie.exp-surjective ═════════════
// Seeded cards: which matrices / motions are some exp(ξ)? A real one-way stretch e^(tλ) > 0 never flips a direction;
// a flip of both directions at once is a half turn (diag(−a, −a) = a·R(π)); det < 0 is never reached.
type ES = 'rot' | 'screw' | 'negab' | 'negaa' | 'pos' | 'flip' | 'turn' | 'shear';
interface ESC { k: ES; a: number; b: number }
const esOk = (c: ESC) => c.k !== 'negab' && c.k !== 'flip';
const esM = ({ k, a, b }: ESC): number[][] | null => {
  switch (k) {
    case 'negab': return [[-a, 0], [0, -b]];
    case 'negaa': return [[-a, 0], [0, -a]];
    case 'pos': return [[a, 0], [0, b]];
    case 'flip': return [[a, 0], [0, -b]];
    case 'turn': { const c = Math.cos(b * DEG), s = Math.sin(b * DEG); return [[a * c, -a * s], [a * s, a * c]]; }
    case 'shear': return [[1, a], [0, 1]];
    default: return null;
  }
};
function esCard(c: ESC): Scene2 {
  const V: Box4 = [-2.6, -1.6, 2.6, 1.6], M = esM(c);
  if (c.k === 'rot') return card(V, txt([0, 1.2], 'turn in SO(3)', 15), circ([0, -0.3], 0.9, 'given', 2), ...spin([0, -0.3], 1, 'accent', 0.5));
  if (c.k === 'screw') return card(V, txt([0, 1.2], 'screw in SE(3)', 15), pathE((t) => [-1.7 + 0.5 * t + 0.45 * Math.cos(3 * t), -0.3 + 0.4 * Math.sin(3 * t)], 0, 6, 'accent', false, 80, 2.5));
  const m = M!, big = Math.max(1, ...m.flat().map(Math.abs)), s = 1.2 / big, o: V2 = [0.15, -0.35];
  const lab = c.k === 'turn' ? `${c.a === 1 ? '' : `${n(c.a)}·`}R(${c.b}°)` : c.k === 'shear' ? `[[1, ${n(c.a)}], [0, 1]]` : `diag(${n(m[0]![0]!)}, ${n(m[1]![1]!)})`;
  return card(V, txt([0, 1.2], lab, 16), poly(rectP(o[0], o[1], o[0] + s, o[1] + s), 'fixed', 1, true, true),
    poly([o, add2(o, mul2(colOf(m, 0), s)), add2(o, add2(mul2(colOf(m, 0), s), mul2(colOf(m, 1), s))), add2(o, mul2(colOf(m, 1), s))].map(c2), 'accent', 2, false, true, true),
    pt(o, 'fixed', undefined, 3));
}
function esGen(r: Rng, k: ES): ESC {
  switch (k) {
    case 'negab': { const [a, b] = r.shuffle([0.5, 1, 2, 3]).slice(0, 2) as [number, number]; return { k, a, b }; }
    case 'negaa': return { k, a: r.pick([0.5, 1, 2]), b: 0 };
    case 'pos': return { k, a: r.pick([0.5, 1, 2, 3]), b: r.pick([0.5, 1, 2, 3]) };
    case 'flip': return { k, a: r.pick([1, 2, 0.5]), b: r.pick([1, 2, 0.5]) };
    case 'turn': return { k, a: r.pick([0.5, 1, 2]), b: r.pick([60, 90, 120, 150]) };
    case 'shear': return { k, a: r.pick([1, 2, -1]), b: 0 };
    default: return { k, a: 0, b: 0 };
  }
}
P.push(defineProbe<{ cs: ESC[] }, number[]>({
  id: 'lie.exp-surjective/which-are-exps', concept: 'lie.exp-surjective', pattern: 'pick-picture', prompt: 'Pick every element that is some exp(ξ).', difficulty: 4,
  generate: (r) => tryGen(r, () => ({ cs: (r.shuffle(['rot', 'screw', 'negab', 'negaa', 'pos', 'flip', 'turn', 'shear'] as ES[]).slice(0, 4)).map((k) => esGen(r, k)) }),
    ({ cs }) => { const g = cs.filter(esOk).length; return g >= 1 && g <= 3 && cs.some((c) => c.k === 'negab' || c.k === 'flip'); }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 2.5], 'exp: 𝔤 → G', 24), txt([-2.5, 1.6], 'det e^A = e^(tr A) > 0', 16, 'fixed'),
    txt([2.6, 1.6], 'e^(tA) = path from I', 15, 'fixed'), circ([-2.6, -1.2], 0.9, 'given', 2), pt([-1.7, -1.2], 'fixed', 'I', 5), ...spin([-2.6, -1.2], 1, 'accent', 0.45)),
  widget: ({ cs }) => ({ k: 'pick', options: cs.map(esCard) }),
  truth: ({ cs }) => cs.map((c, j) => (esOk(c) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ cs }) => [truthText([0, -2.75], cs.map((c, j) => `${String.fromCharCode(65 + j)}${esOk(c) ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => {
    const O1: V2 = [0.6, -1.0], O2: V2 = [3.6, -1.2];
    return [
      [box([-2.5, 1.6], 4.6, 0.6)],
      [note([2.6, 0.9], 'det < 0: never', 15), note([2.6, 0.3], 'compact: always', 15)],
      [...[0, 0.5, 1].map((t, j) => arr([O1[0], O1[1] - 0.35 * j], [O1[0] + 1.5 * Math.exp(-t), O1[1] - 0.35 * j], 'hint', j === 0 ? 'e^(−t)e₁' : undefined, 2)),
        arcR(O2, 0.8, 0, PI, 'hint'), arcR(O2, 0.55, PI / 2, 3 * PI / 2, 'hint'), arr([O2[0] + 0.8, O2[1]], [O2[0] + 1.1, O2[1]], 'hint', 'e₁', 2), pt([O2[0] - 0.8, O2[1]], 'hint', '−e₁', 4),
        note([2.4, -2.2], 'flips need turns', 15)],
      [note([-2.6, 0.4], 'diag(−a, −a) = a·R(π)', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { cs }) => p.some((j) => cs[j]!.k === 'negab'), hint: () => [note([-2.6, -2.6], 'one-way stretch never flips', 15)] },
    { test: (p, { cs }) => p.some((j) => cs[j]!.k === 'flip'), hint: () => [note([-2.6, -2.6], 'det < 0: no log', 15)] },
    { test: (p, { cs }) => cs.some((c, j) => c.k === 'negaa' && !p.includes(j)), hint: () => [note([-2.6, -2.6], 'equal negatives: half turn', 15)] },
  ],
}));
type CP = 'so3' | 'so2' | 'torus' | 'se3' | 'r3' | 'gl2';
const CP_OK: Record<CP, boolean> = { so3: true, so2: true, torus: true, se3: false, r3: false, gl2: false };
function cpCard(k: CP): Scene2 {
  const V: Box4 = [-2.4, -1.6, 2.4, 1.6];
  switch (k) {
    case 'so3': return card(V, txt([0, 1.25], 'SO(3)', 16), circ([0, -0.3], 0.95, 'given', 2.5), poly(xs(0, 2 * PI, 30).map((t) => c2([0.95 * Math.cos(t), -0.3 + 0.3 * Math.sin(t)])), 'fixed', 1.2, true, true));
    case 'so2': return card(V, txt([0, 1.25], 'SO(2)', 16), circ([0, -0.3], 0.9, 'given', 2.5));
    case 'torus': return card(V, txt([0, 1.25], 'circle × circle', 15), circ([0, -0.3], 1, 'given', 2.5), poly(xs(0, 2 * PI, 30).map((t) => c2([0.45 * Math.cos(t), -0.3 + 0.25 * Math.sin(t)])), 'given', 2, false, true));
    case 'se3': return card(V, txt([0, 1.25], 'SE(3)', 16), circ([-1.2, -0.3], 0.4, 'given', 2), arr([-0.6, -0.3], [2, -0.3], 'accent', '∞', 2.5));
    case 'r3': return card(V, txt([0, 1.25], 'R³', 16), arr([0, -0.4], [1.8, -0.4], 'accent'), arr([0, -0.4], [-1.8, -0.4], 'accent'), arr([0, -0.4], [0.9, 0.6], 'accent'), arr([0, -0.4], [-0.9, -1.4], 'accent'));
    case 'gl2': return card(V, txt([0, 1.25], 'GL(2)', 16), poly([[-1.6, -1.2], [0.2, -1.2], [1.9, 0.6], [0.1, 0.6]], 'accent', 2, false, true, true), txt([1.6, -0.9], '×100?', 13, 'fixed'));
  }
}
P.push(defineProbe<{ ks: CP[] }, number[]>({
  id: 'lie.exp-surjective/compact-groups', concept: 'lie.exp-surjective', pattern: 'pick-picture', prompt: 'Pick every compact group.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle(['so3', 'so2', 'torus', 'se3', 'r3', 'gl2'] as CP[]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => CP_OK[k]).length; return g >= 1 && g <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([-2.4, 1.9], 'compact =', 20), txt([-2.4, 1.0], 'closed + bounded', 18, 'accent'),
    circ([2.4, 0.6], 1.2, 'given', 2.5), txt([2.4, -1.0], 'angles wrap', 15, 'fixed'), arr([-4, -1.8], [-0.6, -1.8], 'fixed', 'runs off', 2), txt([-2.4, -2.5], 'not bounded', 15, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(cpCard) }),
  truth: ({ ks }) => ks.map((k, j) => (CP_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([2.4, -2.5], ks.map((k, j) => `${String.fromCharCode(65 + j)}${CP_OK[k] ? '✓' : '✗'}`).join('  '), 18),
    arcR([2.4, 0.6], 1.45, 0.05, 2 * PI - 0.05, 'truth'), pt([3.85, 0.6], 'truth', 'I', 6), truthText([-2.4, -1.2], 'compact ⇒ exp onto', 16)],
  hints: () => [
    [box([-2.4, 1.0], 4, 0.7)],
    [note([2.4, 2.3], 'runs off?', 15)],
    [note([-2.4, 0.2], 'slides: unbounded', 15)],
    [note([-2.4, -0.5], 'turns: bounded', 15)],
  ],
  misconceptions: [{ test: (p, { ks }) => p.some((j) => ks[j] === 'se3'), hint: () => [note([2.4, -1.7], 'not compact, still onto', 15)] }],
}));

// ═════════════ lie.exp-rn ═════════════
interface ER { v: V2; s: number }
const sText = (s: number) => (s === -1 ? '−v' : s === 0.5 ? 'v/2' : `${n(s)}v`);
P.push(defineProbe<ER, V2>({
  id: 'lie.exp-rn/place-exp', concept: 'lie.exp-rn', pattern: 'place-point', prompt: 'Place exp of the scaled arrow.', difficulty: 1,
  promptFor: ({ s }) => `Place exp(${sText(s)}) in R².`,
  generate: (r) => tryGen(r, () => ({ v: [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])] as V2, s: r.pick([2, -1, 0.5, 1.5]) }), ({ v, s }) => Math.abs(v[0] * s) <= 4.5 && Math.abs(v[1] * s) <= 3.5 && dist2(mul2(v, s), [0.5, -0.5]) > 0.3),
  scene: ({ v }) => scene2([-6, -4, 6, 4], grid(2), pt([0, 0], 'fixed', '0 = e', 5), arr([0, 0], v, 'accent', 'v', 3)),
  widget: () => ({ k: 'point', start: [0.5, -0.5], snap: 0.5 }),
  truth: ({ v, s }) => c2(mul2(v, s)),
  reveal: ({ v, s }) => [truthPoint(c2(mul2(v, s)), `exp(${sText(s)})`)],
  hints: ({ v, s }) => [
    [ring([0, 0], 0.4), ring(v, 0.4)],
    [nudge([0, 0], c2(mul2(v, Math.sign(s) * 0.8)), s > 0 ? 'along v' : 'against v')],
    [seg(c2(mul2(v, -3)), c2(mul2(v, 3)), 'hint', 1.5, true)],
    [...[-1, 1, 2].map((k) => mark(c2(mul2(v, k)), k === 1 ? 'v' : k === -1 ? '−v' : '2v'))],
  ],
  misconceptions: [{ test: (p, { v, s }) => dist2(p, v) < 0.3 && s !== 1, hint: () => [note([3.6, -3.4], 'exp(sv) = sv', 15)] }],
}));
const ER_M = [0.5, 1, -1, -0.5, 2, -2];
P.push(defineProbe<{ m: number; a: number }, number[]>({
  id: 'lie.exp-rn/subgroup-line', concept: 'lie.exp-rn', pattern: 'sketch-curve', prompt: 'Sketch the subgroup {exp(tv)} through 0.', difficulty: 2,
  generate: (r) => ({ m: r.pick(ER_M), a: r.pick([1, -1, 1.5]) }),
  scene: ({ m, a }) => scene2([-4.5, -4.2, 4.5, 4.2], grid(2), pt([0, 0], 'fixed', '0', 5), arr([0, 0], c2([a, a * m]), 'accent', 'v', 3)),
  widget: () => ({ k: 'sketch', from: -4, to: 4, samples: 25, yMin: -4, yMax: 4 }),
  truth: ({ m }) => xs(-4, 4, 25).map((x) => cl(Math.max(-4, Math.min(4, m * x)))),
  judge: (p, { m }) => { const t = xs(-4, 4, 25).map((x) => Math.max(-4, Math.min(4, m * x))), e = rms(p, t); return { ok: e <= 0.7, err: e }; },
  reveal: ({ m }) => [pathE((x) => [x, Math.max(-4, Math.min(4, m * x))], -4, 4, 'truth', false, 30, 3)],
  hints: ({ m, a }) => [
    [ring([0, 0], 0.4)],
    [nudge([0, 0], c2([a * 0.8, a * m * 0.8]), 'tv')],
    [mark(c2([a, a * m]), 'v'), mark(c2([-a, -a * m]), '−v')],
    [mark(c2([2 * a, 2 * a * m].map((x) => Math.max(-4, Math.min(4, x))) as unknown as V2), '2v'), mark(c2([-2 * a, -2 * a * m].map((x) => Math.max(-4, Math.min(4, x))) as unknown as V2), '−2v')],
  ],
  misconceptions: [{ test: (p, { m }) => { const t = xs(-4, 4, 25).map((x) => (x < 0 ? 0 : Math.min(4, Math.max(-4, m * x)))); return rms(p, t) < 0.7; }, hint: () => [note([2.6, -3.5], 't < 0 too', 15)] }],
}));

// ═════════════ lie.exp-gl ═════════════
interface EG { c: number; k: number; d: number }
const egT = ({ k, d }: EG) => (k * PI) / d;
P.push(defineProbe<EG, number>({
  id: 'lie.exp-gl/rotation-generator', concept: 'lie.exp-gl', pattern: 'set-angle', prompt: 'Where does e^(tA) send the x-axis?', difficulty: 2,
  generate: (r) => tryGen(r, () => { const [k, d] = r.pick([[1, 2], [1, 1], [-1, 2], [1, 4], [3, 4], [1, 3], [2, 3]] as [number, number][]); return { c: r.pick([1, 1, -1, 2]), k, d }; },
    (i) => angleDiff(i.c * egT(i), 0) > 20 * DEG && (i.c !== 2 || i.d !== 3)),
  scene: (i) => scene2([-4.6, -3.2, 4.6, 3.2], grid(),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'I', 2, true),
    txt([-3.6, 2.6], 'A =', 20), mat([-3.1, 3.05], [[0, -i.c], [i.c, 0]], 'accent', 28), txt([3.4, 2.6], `t = ${piText(i.k, i.d)}`, 20)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2, start: 0, snap: 15 * DEG }),
  truth: (i) => wrap(i.c * egT(i)),
  live: (_i, p) => [fr({ t: p, x: 0, y: 0 }, 'pred', 'e^(tA)', 2)],
  reveal: (i) => [{ k: 'frame', pose: { t: wrap(i.c * egT(i)), x: 0, y: 0 }, len: 2, role: 'truth', label: `R(${piText(i.c * i.k, i.d)})` }],
  hints: (i) => { const a = i.c * egT(i); return [
    [box([-2.9, 2.6], 2.6, 1.1)],
    [...spin([0, 0], i.c, 'hint', 0.6), note([0, -0.9], i.c > 0 ? 'A turns ccw' : 'A turns cw', 15)],
    [note([3.2, -2.6], `rate ${Math.abs(i.c)}: angle ${Math.abs(i.c) === 1 ? '' : Math.abs(i.c)}t`, 15)],
    [arcR([0, 0], 1.3, Math.min(0, a / 2), Math.max(0, a / 2), 'hint'), note(c2(mul2(u2(a / 4), 1.7)), 'half way', 13)],
  ]; },
  misconceptions: [{ test: (p, i) => angleDiff(p, -i.c * egT(i)) < 8 * DEG, hint: (i) => [note([0, -2.6], i.c > 0 ? 'e₁ goes to +e₂ first' : 'e₁ goes to −e₂ first', 15)] }],
}));
interface ED { a: [number, number]; k: 0 | 1 }
const EDX = (t: number) => 4 * t;
/** Per-instance vertical scale so the marked entry fills the plot whether it grows or decays. */
const edS = ({ a, k }: ED) => 5 / Math.max(1, Math.exp(1.5 * a[k]));
const edY = (i: ED, v: number) => Math.min(5.5, edS(i) * v);
const edTicks = (i: ED) => { const s = edS(i), st = s >= 4 ? 0.25 : s >= 2 ? 0.5 : 1; return [1, 2, 3, 4].map((j) => j * st); };
const edTruth = (i: ED) => xs(0, 1.5, 25).map((t) => cl(edY(i, Math.exp(i.a[i.k] * t))));
const edJudge = (p: readonly number[], i: ED) => { const t = edTruth(i), e = rms(p, t); return { ok: e <= 0.4 && Math.abs(p[16]! - t[16]!) <= 0.45 && Math.abs(p[24]! - t[24]!) <= 0.45, err: e }; };
P.push(defineProbe<ED, number[]>({
  id: 'lie.exp-gl/diagonal-sketch', concept: 'lie.exp-gl', pattern: 'sketch-curve', prompt: 'Sketch the marked diagonal entry of e^(tA).', difficulty: 2,
  promptFor: ({ k }) => `Sketch entry (${k + 1},${k + 1}) of e^(tA).`,
  generate: (r) => tryGen(r, () => ({ a: [r.pick([1, -1, 0.5, -2]), r.pick([1, -1, 0.5, -2])] as [number, number], k: r.pick([0, 1] as const) }), ({ a }) => a[0] !== a[1]),
  scene: (i) => {
    const { a, k } = i, other = 1 - k;
    return scene2([-1.6, -1, 8.6, 6.3],
      arr([0, 0], [6.6, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 6], 'fixed', undefined, 1.5), txt([6.7, -0.4], 't', 15, 'fixed'),
      ...[0.5, 1, 1.5].flatMap((t) => [seg([EDX(t), -0.1], [EDX(t), 0.1], 'fixed', 1.5), txt([EDX(t), -0.45], n(t), 13, 'fixed')]),
      ...edTicks(i).flatMap((v) => [seg([-0.1, edY(i, v)], [0.1, edY(i, v)], 'fixed', 1.5), txt([-0.5, edY(i, v)], n(v), 13, 'fixed')]),
      pathE((t) => [EDX(t), edY(i, Math.exp(a[other]! * t))], 0, 1.5, 'fixed', true, 30, 2), txt([6.9, Math.min(5.0, edY(i, Math.exp(a[other]! * 1.5)))], `entry ${other + 1}`, 13, 'fixed'),
      txt([7.3, 5.6], 'A =', 18), mat([7.7, 6.1], [[a[0], 0], [0, a[1]]].map((r, ii) => r.map((x, j) => (ii === j && ii === k ? `${n(x)}` : x))), 'accent', 26));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 5.5 }),
  truth: edTruth,
  judge: edJudge,
  reveal: (i) => [pathE((t) => [EDX(t), edY(i, Math.exp(i.a[i.k] * t))], 0, 1.5, 'truth', false, 30, 3), truthText([3.4, 5.6], `e^(${n(i.a[i.k])}t)`, 20)],
  hints: (i) => { const ak = i.a[i.k]; return [
    [ring([0, edY(i, 1)], 0.35), note([0.9, edY(i, 1) + 0.35], 'starts at 1', 13)],
    [nudge([0.4, edY(i, 1)], [1.6, edY(i, ak > 0 ? 1.6 : 0.5)], ak > 0 ? 'grows' : 'decays')],
    [seg([EDX(1), edY(i, Math.exp(ak) * 0.8)], [EDX(1), edY(i, Math.exp(ak) * 1.25)], 'hint', 5), note([EDX(1) + 0.9, Math.min(5.2, edY(i, Math.exp(ak)) + 0.3)], 't = 1 here', 13)],
    [mark([EDX(0.5), edY(i, Math.exp(ak * 0.5))], `e^(${n(ak / 2)})`)],
  ]; },
  misconceptions: [{ test: (p, i) => { const lin = xs(0, 1.5, 25).map((t) => Math.max(0, edY(i, 1 + i.a[i.k] * t))); return rms(p, lin) < 0.45 && !edJudge(p, i).ok; }, hint: () => [note([3.4, 4.8], 'multiplies, not adds', 15)] }],
}));
// e^(tA) is the curve that starts at I and follows the left-invariant arrows gA: the corner g·p moves with velocity gAp.
type FF = 'true' | 'line' | 'back' | 'other';
interface FFI { j: number; ord: FF[] }
const FF_A: { A: number[][]; p: V2; T: number; O: number[][]; box: Box4 }[] = [
  { A: [[0, -1], [1, 0]], p: [1, 0], T: 2.4, O: [[0.4, -1], [1, 0.4]], box: [-1.9, -1.9, 1.9, 1.9] },
  { A: [[0, 1], [-1, 0]], p: [1, 0], T: 2.4, O: [[0.4, 1], [-1, 0.4]], box: [-1.9, -1.9, 1.9, 1.9] },
  { A: [[1, 0], [0, -1]], p: [1, 1], T: 0.9, O: [[1, 0], [0, 1]], box: [0.1, 0.1, 2.9, 2.9] },
  { A: [[-1, 0], [0, 1]], p: [1, 1], T: 0.9, O: [[1, 0], [0, 1]], box: [0.1, 0.1, 2.9, 2.9] },
  { A: [[1, 0], [0, 0.5]], p: [1, 1], T: 0.9, O: [[1, 0], [0, -0.5]], box: [0.1, 0.1, 2.9, 2.9] },
];
/** e^(tM)p for a 2×2 M by a short power series (|tM| ≤ 3). */
const expMv = (M: number[][], t: number, p: V2): V2 => { let term: V2 = [p[0], p[1]], sum: V2 = [p[0], p[1]];
  for (let k = 1; k < 40; k++) { term = mul2([M[0]![0]! * term[0] + M[0]![1]! * term[1], M[1]![0]! * term[0] + M[1]![1]! * term[1]], t / k); sum = add2(sum, term); } return sum; };
const mv = (M: number[][], q: V2): V2 => [M[0]![0]! * q[0] + M[0]![1]! * q[1], M[1]![0]! * q[0] + M[1]![1]! * q[1]];
const ffPath = (j: number, k: FF) => { const { A, p, O } = FF_A[j]!; return (t: number): V2 => (k === 'true' ? expMv(A, t, p) : k === 'back' ? expMv(A, -t, p) : k === 'other' ? expMv(O, t, p) : add2(p, mul2(mv(A, p), t))); };
function ffCard(j: number, k: FF): Scene2 {
  const { T, box: b, p } = FF_A[j]!;
  return card([b[0] - 0.3, b[1] - 0.3, b[2] + 0.3, b[3] + 0.3], seg([b[0], 0], [b[2], 0], 'fixed', 1), seg([0, b[1]], [0, b[3]], 'fixed', 1),
    pathE(ffPath(j, k), 0, T, 'accent', false, 40, 3), arr(c2(ffPath(j, k)(T * 0.93)), c2(ffPath(j, k)(T)), 'accent', undefined, 3), pt(p, 'given', undefined, 6));
}
P.push(defineProbe<FFI, number>({
  id: 'lie.exp-gl/follow-the-field', concept: 'lie.exp-gl', pattern: 'pick-picture', prompt: 'Which path does the corner follow?', difficulty: 3,
  generate: (r) => ({ j: r.int(0, FF_A.length - 1), ord: order(r, ['true', 'line', 'back', 'other'] as FF[]) }),
  scene: ({ j }) => { const { A, p, box: b } = FF_A[j]!; return scene2([b[0] - 0.4, b[1] - 0.4, b[2] + 3.6, b[3] + 0.5],
    seg([b[0], 0], [b[2], 0], 'fixed', 1.5), seg([0, b[1]], [0, b[3]], 'fixed', 1.5),
    { k: 'field', f: (q: V2) => mv(A, q), step: 0.5, scale: 0.22, region: b, role: 'fixed' },
    poly(rectP(0, 0, 1, 1), 'given', 2, false, true, true), pt(p, 'given', 'corner', 6),
    txt([b[2] + 1.8, b[3] - 0.3], 'A =', 16, 'accent'), mat([b[2] + 2.2, b[3] + 0.05], A, 'accent', 26),
    txt([b[2] + 1.8, b[3] - 1.0], 'arrow at g:', 14, 'fixed'), txt([b[2] + 1.8, b[3] - 1.4], 'g A p', 16, 'fixed'), txt([b[2] + 1.8, b[1] + 0.25], 'start: g = I', 14, 'fixed')); },
  widget: ({ j, ord }) => ({ k: 'choice', options: ord.map((k) => ffCard(j, k)) }),
  truth: ({ ord }) => ord.indexOf('true'),
  reveal: ({ j }) => { const { A, T, box: b } = FF_A[j]!, f = ffPath(j, 'true');
    return [pathE(f, 0, T, 'truth', false, 40, 3), ...[0.4, 0.8].map((s) => { const q = f(s * T); return truthArrow(c2(q), c2(add2(q, mul2(mv(A, q), 0.35)))); }),
      truthText(c2(add2(f(T), [0.45, 0.25])), 'e^(tA) p', 16)]; },
  hints: ({ j }) => { const { A, p, T, box: b } = FF_A[j]!, f = ffPath(j, 'true'); return [
    [ring(p, 0.3)],
    [arr(p, c2(add2(p, mul2(mv(A, p), 0.5))), 'hint', 'A p', 3)],
    [mark(c2(f(T / 2)), 'later g p')],
    [mark(c2(f(T))), arr(c2(f(T / 2)), c2(add2(f(T / 2), mul2(mv(A, f(T / 2)), 0.4))), 'hint', undefined, 2.5), note([b[2] + 1.8, b[3] - 1.85], 'keep following', 14)],
  ]; },
  misconceptions: [
    { test: (q, { ord }) => ord[q] === 'line', hint: ({ j }) => [note([FF_A[j]!.box[2] + 1.8, FF_A[j]!.box[3] - 2.3], 'the arrows turn: follow', 14)] },
    { test: (q, { ord }) => ord[q] === 'back', hint: ({ j }) => [note([FF_A[j]!.box[2] + 1.8, FF_A[j]!.box[3] - 2.3], 'go with the arrows', 14)] },
  ],
}));

// ═════════════ lie.exp-so3-se3 ═════════════
interface ET { th: number; q: V2; d: number }
const etXi = ({ th, q, d }: ET): Twist => [th * DEG * q[1], -th * DEG * q[0], d, 0, 0, th * DEG];
P.push(defineProbe<ET, Mat>({
  id: 'lie.exp-so3-se3/twist-frame', concept: 'lie.exp-so3-se3', pattern: 'place-frame', prompt: 'Place the frame exp(ξ̂).', difficulty: 4,
  generate: (r) => tryGen(r, () => ({ th: r.pick([90, -90, 180]), q: [r.int(-1, 1), r.int(-1, 1)] as V2, d: r.pick([0, 0.5, 1]) }), ({ q }) => len2(q) > 0.5),
  scene: (i) => {
    const xi = etXi(i), k = i.th / 90;
    return scene3([
      floor(5), F3(I4, 'fixed', 'e', 0.9),
      A3([0, 0, 0], [0, 0, 1.2 * Math.sign(i.th)], 'accent', 'ω', 4),
      A3([0, 0, 0], v3([xi[0] / Math.abs(i.th * DEG), xi[1] / Math.abs(i.th * DEG), i.d]), 'accent', 'v', 4),
      T3([0, 0, 2.35], `ω = (0, 0, ${piText(k, 2)})`, 'accent', 15),
      T3([0, 0, 2.0], `v = (${piText(k * i.q[1], 2)}, ${piText(-k * i.q[0], 2)}, ${n(i.d)})`, 'accent', 15),
    ], { distance: 6.5, target: [0, 0, 0.4], yaw: 0.55, pitch: 0.55 });
  },
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: (i) => expTwist(etXi(i), 1),
  reveal: (i) => [F3(expTwist(etXi(i), 1), 'truth', 'exp(ξ̂)', 0.9), { k: 'axis3', point: [i.q[0], i.q[1], 0], dir: [0, 0, 1], length: 4, role: 'truth', solid: true },
    { k: 'path3', pts: xs(0, 1, 24).map((s) => v3(transOf(expTwist(etXi(i), s)))), role: 'truth', width: 3 }],
  hints: (i) => {
    const pts = xs(0, 1, 24).map((s) => v3(transOf(expTwist(etXi(i), s))));
    return [
      [ring3([0, 0, 2.2], 0.45)],
      [{ k: 'axis3', point: [i.q[0], i.q[1], 0], dir: [0, 0, 1], length: 4, role: 'hint' }, note3([i.q[0], i.q[1], 2.1], 'axis: ω × v/|ω|²')],
      [note3([i.q[0], i.q[1], -0.4], `${i.th}° about it${i.d ? ', lift' : ''}`)],
      [{ k: 'path3', pts, role: 'hint', width: 2.5 }],
    ];
  },
  misconceptions: [{ test: (p, i) => matErr(p, homog(rotZ(i.th * DEG), [0, 0, i.d])) < 0.4, hint: () => [note3([0, 0, 1.6], 'the axis is not at 0')] }],
}));
/** The v arrow is drawn as a legend in the far quadrant, so the frame must be carried to (v₁, v₂, v₃) from e. */
const psA = (v: V3): V3 => [v[0] > 0 ? -3 : v[0] < 0 ? 3 : -2.6, v[1] > 0 ? -3 : v[1] < 0 ? 3 : -2.6, 0];
P.push(defineProbe<{ v: V3 }, Mat>({
  id: 'lie.exp-so3-se3/pure-slide', concept: 'lie.exp-so3-se3', pattern: 'place-frame', prompt: 'ω = 0: place the frame exp(ξ̂).', difficulty: 1,
  generate: (r) => tryGen(r, () => ({ v: [r.int(-2, 2), r.int(-2, 2), r.pick([0, 0, 1])] as V3 }), ({ v }) => Math.abs(v[0]) + Math.abs(v[1]) >= 2 && v[0] !== v[1]),
  scene: ({ v }) => scene3([
    floor(5), F3(I4, 'fixed', 'e', 0.9), A3(psA(v), add3(psA(v), v), 'accent', 'v', 4),
    T3([0, 0, 2.3], `ξ = (v, ω) = (${v.join(', ')}, 0, 0, 0)`, 'accent', 15),
  ], { distance: 6.5, target: [0, 0, 0.3], yaw: 0.55, pitch: 0.6 }),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ v }) => homog(identity(3), v),
  reveal: ({ v }) => [F3(homog(identity(3), v), 'truth', 'exp(ξ̂)', 0.9), A3([0, 0, 0], v, 'truth', undefined, 3)],
  hints: ({ v }) => [
    [ring3([0, 0, 2.3], 0.4)],
    [note3([0, 0, 1.8], 'ω = 0: no turn')],
    [ring3(v, 0.5)],
    [A3([0, 0, 0], [v[0], 0, 0], 'hint', `x: ${v[0]}`), A3([v[0], 0, 0], [v[0], v[1], 0], 'hint', `y: ${v[1]}`)],
  ],
  misconceptions: [
    { test: (p, { v }) => norm(v3(transOf(p)).map((x, k) => x - [v[1], v[0], v[2]][k]!)) < 0.25, hint: () => [note3([0, 0, 1.35], 'x and y swapped')] },
    { test: (p, { v }) => norm(v3(transOf(p)).map((x, k) => x - v[k]!)) < 0.25 && rotationAngle(rotOf(p)) > 0.2, hint: () => [note3([0, 0, 1.35], 'ω = 0: keep the axes')] },
  ],
}));

// ═════════════ lie.log-map ═════════════
interface LM { v: V2; w: number }
P.push(defineProbe<LM, V2>({
  id: 'lie.log-map/twist-arrow', concept: 'lie.log-map', pattern: 'place-vector', prompt: 'Draw the arrow v of log g.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ v: [r.pick([1.5, 2, 2.5, 3]), r.pick([-1, -0.5, 0, 0.5, 1])] as V2, w: r.pick([60, -60, 90, -90]) }), ({ v, w }) => { const g = expSE2(v, w * DEG); return inView(g) && dist2(org(g), v) > 0.7; }),
  scene: ({ v, w }) => { const g = expSE2(v, w * DEG); return scene2([-5, -3.6, 5, 3.6], grid(),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8), fr(g, 'accent', 'g', 0.8), txt([-3.6, 3.1], 'exp(v, ω) = g', 17), txt([3.4, 3.1], `ω = ${w}°`, 17, 'accent')); },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, 1], snap: 0.25 }),
  truth: ({ v }) => v,
  tolerance: 0.3,
  reveal: ({ v, w }) => [truthArrow([0, 0], v, 'v'), pathE((t) => org(expSE2(v, w * DEG, t)), 0, 1, 'truth', true, 30)],
  hints: ({ v, w }) => { const g = expSE2(v, w * DEG); return [
    [ring(org(g), 0.5)],
    [note([-3.6, 2.4], 'curve, not chord', 15)],
    [pathE((t) => org(expSE2(v, w * DEG, t)), 0, 1, 'hint', true, 30, 2.5)],
    [seg(c2(mul2(unit2(v), -1)), c2(mul2(unit2(v), 4)), 'hint', 1.5, true), note([3.4, -3.1], 'length = arc', 14)],
  ]; },
  misconceptions: [{ test: (p, { v, w }) => dist2(p, org(expSE2(v, w * DEG))) < 0.3, hint: () => [note([0, -3.1], 'that is the chord', 15)] }],
}));
interface LO { ts: number[]; ps: V2[] }
P.push(defineProbe<LO, number>({
  id: 'lie.log-map/outside-neighborhood', concept: 'lie.log-map', pattern: 'pick-picture', prompt: 'Which pose has no unique log?', difficulty: 3,
  generate: (r) => {
    const others = r.shuffle([30, -60, 90, -120, 135, 0]).slice(0, 3);
    return { ts: r.shuffle([180, ...others]), ps: [0, 1, 2, 3].map(() => [r.pick([0.6, 1, 1.4]), r.pick([-0.4, 0, 0.4])] as V2) };
  },
  scene: () => scene2([-5, -3, 5, 3],
    circ([-2.4, 0], 1.8, 'given', 2.5), pt([-0.6, 0], 'fixed', undefined, 5), txt([-1.25, 0], 'θ = 0', 13, 'fixed'), arcR([-2.4, 0], 2.1, -2.6, 2.6, 'accent'),
    txt([2.4, 1.5], 'g = exp(ξ)', 20), txt([2.4, 0.5], 'log g = ξ', 20, 'accent'), txt([2.4, -0.6], 'one ξ near 0', 15, 'fixed')),
  widget: ({ ts, ps }) => ({ k: 'choice', options: ts.map((t, k) => card([-2.4, -1.5, 2.4, 1.5], fr({ t: 0, x: -1.3, y: -0.5 }, 'fixed', 'e', 0.6), fr({ t: t * DEG, x: ps[k]![0], y: ps[k]![1] }, 'accent', 'g', 0.75))) }),
  truth: ({ ts }) => ts.indexOf(180),
  reveal: () => [pt([-4.2, 0], 'truth', 'θ = π', 8), truthText([2.4, -2.3], 'two logs: ±π', 18)],
  hints: () => [
    [ring([-4.2, 0], 0.5)],
    [note([2.4, -1.3], 'watch the turn', 15)],
    [arcR([-2.4, 0], 2.4, -PI + 0.15, PI - 0.15, 'hint'), note([-2.4, 2.7], '|θ| < π fine', 14)],
    [note([2.4, -2.0], 'turn +π or −π?', 15)],
  ],
  misconceptions: [{ test: (p, { ts }) => ts[p] === 0, hint: () => [note([2.4, -2.7], 'slides always have logs', 14)] }],
}));

// ═════════════ lie.log-gl ═════════════
const logErrs = (th: number) => {
  const X = subM([[Math.cos(th), -Math.sin(th)], [Math.sin(th), Math.cos(th)]], identity(2));
  const L = [[0, -th], [th, 0]];
  let S = [[0, 0], [0, 0]] as number[][], Xk = identity(2) as number[][];
  const out: number[] = [];
  for (let k = 1; k <= 6; k++) { Xk = mul(Xk, X) as number[][]; S = addM(S, scaleM(Xk, (k % 2 ? 1 : -1) / k)) as number[][]; out.push(frob(subM(S, L))); }
  return out;
};
type BP = 'truth' | 'other' | 'flat' | 'zig';
const barsCard = (hs: number[]): Scene2 => card([-0.6, -0.6, 4.2, 2.2],
  seg([-0.2, 0], [3.9, 0], 'fixed', 1.5), txt([1.85, -0.4], 'terms 1 … 6', 12, 'fixed'),
  ...hs.map((h, k): El2 => ({ k: 'bar', x: 0.3 + k * 0.6, h: Math.min(1.9, Math.max(0.04, h)), w: 0.4, role: 'accent' })));
P.push(defineProbe<{ th: number; ord: BP[] }, number>({
  id: 'lie.log-gl/series-error', concept: 'lie.log-gl', pattern: 'pick-picture', prompt: 'How does the log-series error change?', difficulty: 4,
  generate: (r) => ({ th: r.pick([20, 30, 45, 120, 150]), ord: order(r, ['truth', 'other', 'flat', 'zig'] as BP[]) }),
  scene: ({ th }) => {
    const R = 2, o: V2 = [-2.4, -0.4], a = add2(o, [R, 0]), b = add2(o, mul2(u2(th * DEG), R));
    return scene2([-5.4, -3, 5.4, 3], circ(o, R, 'fixed', 1.5), pt(o, 'fixed'), arr(o, a, 'given', 'e₁'), arr(o, b, 'given', 'Ae₁'),
      seg(a, b, 'accent', 3), txt(add2(mul2(add2(a, b), 0.5), [0.75, 0.1]), '|A − I|', 15, 'accent'), arcR(o, 0.6, 0, th * DEG, 'given'), txt(add2(o, mul2(u2(th * DEG / 2), 0.95)), `${th}°`, 14),
      txt([2.8, 2.1], 'A = rotation', 18), txt([2.8, 1.1], 'log A = Σ (−1)^(n+1) X^n/n', 15), txt([2.8, 0.3], 'X = A − I', 15, 'accent'));
  },
  widget: ({ th, ord }) => {
    const e = logErrs(th * DEG), e1 = e[0]!, sc = (xs2: number[]) => xs2.map((x) => (x / e1) * 1.0);
    const other = logErrs((th < 90 ? 150 : 30) * DEG), o1 = other[0]!;
    const H: Record<BP, number[]> = { truth: sc(e), other: other.map((x) => (x / o1) * 1.0), flat: [1, 1, 1, 1, 1, 1], zig: [1, 0.4, 1.3, 0.5, 1.5, 0.6] };
    return { k: 'choice', options: ord.map((k) => barsCard(H[k])) };
  },
  truth: ({ ord }) => ord.indexOf('truth'),
  reveal: ({ th }) => [truthText([2.8, -2.2], th < 90 ? '|X| < 1: shrinks' : '|X| > 1: blows up', 18)],
  hints: ({ th }) => { const o: V2 = [-2.4, -0.4], a = add2(o, [2, 0]), b = add2(o, mul2(u2(th * DEG), 2)); return [
    [ring(mul2(add2(a, b), 0.5), 0.6)],
    [note([2.8, -0.6], 'compare with radius 1', 14)],
    [seg(o, a, 'hint', 3), note([-2.4, -1.0], 'radius = 1', 13)],
    [note([2.8, -1.4], `|X| = ${n(2 * Math.sin((th * DEG) / 2))}`, 15)],
  ]; },
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'other', hint: () => [note([2.8, -2.8], 'is the chord over 1?', 15)] }],
}));
type LR = 'square' | 'shift' | 'quad' | 'strip';
function lrCard(k: LR): Scene2 {
  const els: El2[] = [];
  if (k === 'square') els.push(rect(0, 0, 2, 2, 'accent'));
  if (k === 'shift') els.push(rect(-1, -1, 1, 1, 'accent'));
  if (k === 'quad') els.push(rect(0, 0, 2.7, 2.7, 'accent'));
  if (k === 'strip') els.push(rect(0, -1.4, 2, 2.7, 'accent'));
  return card([-1.8, -1.6, 3.2, 3.1], ...els, seg([-1.5, 0], [2.9, 0], 'fixed', 1.2), seg([0, -1.5], [0, 2.9], 'fixed', 1.2), pt([1, 1], 'given', 'I', 4),
    txt([2, -0.35], '2', 12, 'fixed'), txt([-0.3, 2], '2', 12, 'fixed'), txt([3, 0.3], 'a', 13, 'fixed'), txt([0.3, 3], 'd', 13, 'fixed'));
}
P.push(defineProbe<{ ord: LR[] }, number>({
  id: 'lie.log-gl/converge-region', concept: 'lie.log-gl', pattern: 'pick-picture', prompt: 'Where does the log series of diag(a, d) converge?', difficulty: 3,
  generate: (r) => ({ ord: order(r, ['square', 'shift', 'quad', 'strip'] as LR[]) }),
  scene: () => scene2([-5.4, -3, 5.4, 3],
    txt([-2.6, 2.0], 'log(1 + x) =', 18), txt([-2.6, 1.2], 'x − x²/2 + x³/3 …', 17, 'accent'), txt([-2.6, 0.3], 'needs |x| < 1', 15, 'fixed'),
    txt([2.6, 2.0], 'A = diag(a, d)', 18), txt([2.6, 1.2], 'A − I = diag(a − 1, d − 1)', 15, 'accent'),
    seg([-4.6, -2], [0, -2], 'fixed', 1.5), ...[-1, 0, 1, 2, 3].flatMap((k) => [seg([-3.6 + k, -2.1], [-3.6 + k, -1.9], 'fixed', 1.5), txt([-3.6 + k * 1.0, -2.4], String(k), 12, 'fixed')]), txt([-0.2, -1.6], 'a', 14, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(lrCard) }),
  truth: ({ ord }) => ord.indexOf('square'),
  reveal: () => [truthText([2.6, -1.0], '0 < a, d < 2', 20)],
  hints: () => [
    [box([2.6, 1.2], 4.4, 0.6)],
    [note([2.6, 0.3], 'series per entry', 14)],
    [{ k: 'interval', a: -3.6, b: -1.6, y: -2, role: 'hint', openA: true, openB: true }, note([-2.6, -1.4], '|a − 1| < 1', 13)],
    [note([2.6, -0.4], 'same rule for d', 14)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'quad', hint: () => [note([2.6, -2.4], 'a = 3: |a − 1| = 2', 15)] }],
}));

// ═════════════ lie.log-so3-se3 ═════════════
interface LA { w: V3; th: number }
const laR = ({ w, th }: LA) => expSO3(w, th * DEG);
const fmtRow = (r: readonly number[]) => r.map((x) => n(Math.round(x * 100) / 100 + 0)).join('   ');
P.push(defineProbe<LA, number>({
  id: 'lie.log-so3-se3/angle-from-trace', concept: 'lie.log-so3-se3', pattern: 'set-value', prompt: 'Set the rotation angle θ of log R.', difficulty: 3,
  generate: (r) => r() < 0.25 ? { w: v3([1 / Math.sqrt(3), 1 / Math.sqrt(3), 1 / Math.sqrt(3)]), th: 120 } : { w: r.pick(AXES6.slice(0, 6)), th: r.pick([60, 90, 120, 150]) },
  scene: (i) => { const R = laR(i); return scene3([
    floor(3.5), F3(I4, 'fixed', 'I', 1.1, 0.5), F3(homog(R, [0, 0, 0]), 'given', 'R', 1.1),
    T3([-0.4, 1.6, 2.6], 'R =', 'given', 16), ...R.map((row, k) => T3([-0.4, 1.6, 2.25 - k * 0.35], `[ ${fmtRow(row)} ]`, 'given', 15)),
  ], { distance: 6, target: [0, 0.3, 0.8], yaw: 0.6, pitch: 0.4 }); },
  widget: () => ({ k: 'value', min: 0, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ th }) => th,
  reveal: (i) => [{ k: 'axis3', point: [0, 0, 0], dir: i.w, length: 3.5, role: 'truth', solid: true }, T3([0, 0, -0.6], `θ = ${i.th}°`, 'truth', 20)],
  hints: (i) => { const R = laR(i), tr = R[0]![0]! + R[1]![1]! + R[2]![2]!, c = (tr - 1) / 2; return [
    [ring3([-0.4, 1.6, 1.9], 0.6)],
    [note3([-0.4, 1.6, 1.1], `tr R = ${n(Math.round(tr * 100) / 100)}`)],
    [note3([-0.4, 1.6, 0.8], 'cos θ = (tr R − 1)/2')],
    [note3([-0.4, 1.6, 0.5], `cos θ = ${n(Math.round(c * 100) / 100)}`)],
  ]; },
  misconceptions: [{ test: (p, { th }) => p === 180 - th && th !== 90, hint: () => [note3([0, 0, 3.2], 'check the sign of cos θ')] }],
}));
interface IA { ax: string; th: string; ok: boolean }
const IA_POOL: IA[] = [
  { ax: 'x̂', th: '2π', ok: true }, { ax: 'ŷ', th: '2π', ok: true }, { ax: 'ẑ', th: '4π', ok: true }, { ax: 'any', th: '0', ok: true },
  { ax: 'x̂', th: 'π', ok: false }, { ax: 'ẑ', th: 'π/2', ok: false }, { ax: 'ŷ', th: 'π', ok: false }, { ax: 'ẑ', th: '3π', ok: false },
];
const AX_DIR: Record<string, V2> = { 'x̂': [1.2, -0.3], 'ŷ': [0.8, 0.6], 'ẑ': [0, 1.1], any: [0.9, 0.9] };
const iaCard = (k: IA): Scene2 => card([-2.4, -1.5, 2.4, 1.5],
  arr([-1.2, -0.8], add2([-1.2, -0.8], AX_DIR[k.ax]!), 'accent', undefined, 3), ...spin(add2([-1.2, -0.8], mul2(AX_DIR[k.ax]!, 0.6)), 1, 'given', 0.3),
  txt([1.1, 0.35], `ω = ${k.ax}`, 17), txt([1.1, -0.45], `θ = ${k.th}`, 17, 'accent'));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.log-so3-se3/identity-logs', concept: 'lie.log-so3-se3', pattern: 'pick-picture', prompt: 'R = I: pick every valid (ω, θ).', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ids: r.shuffle(Array.from({ length: IA_POOL.length }, (_, k) => k)).slice(0, 4) }), ({ ids }) => { const g = ids.filter((k) => IA_POOL[k]!.ok).length; return g >= 1 && g <= 3; }),
  scene: () => scene3([floor(3.5), F3(I4, 'fixed', 'I', 1.2), F3(I4, 'given', 'R', 1.0), T3([0, 0, 2.0], 'R = I = e^(ω̂θ) ?', 'given', 18)], { distance: 5.5, target: [0, 0, 0.5], yaw: 0.6, pitch: 0.45 }),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => iaCard(IA_POOL[k]!)) }),
  truth: ({ ids }) => ids.map((k, j) => (IA_POOL[k]!.ok ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ids }) => [T3([0, 0, -0.6], ids.map((k, j) => `${String.fromCharCode(65 + j)}${IA_POOL[k]!.ok ? '✓' : '✗'}`).join('  '), 'truth', 18)],
  hints: () => [
    [ring3([0, 0, 0], 0.4)],
    [note3([0, 0, 1.6], 'B never moved')],
    [note3([0, 0, 1.3], 'whole turns only')],
    [{ k: 'path3', pts: turnPath([0, 0, 1], [1, 0, 0.02], 2 * PI, 36), role: 'hint', width: 2.5 }, note3([1.2, 0, 0.3], '2π: back home')],
  ],
  misconceptions: [{ test: (p, { ids }) => p.some((j) => IA_POOL[ids[j]!]!.th === 'π'), hint: () => [note3([0, 0, 2.5], 'π is a half turn')] }],
}));
interface TA { q: V2; th: number }
const taPose = ({ q, th }: TA): Pose2 => { const p = sub2(q, rot2v(q, th * DEG)); return { t: wrap(th * DEG), x: cl(p[0]), y: cl(p[1]) }; };
P.push(defineProbe<TA, V2>({
  id: 'lie.log-so3-se3/twist-axis', concept: 'lie.log-so3-se3', pattern: 'place-point', prompt: 'Drag the twist axis of this pose.', difficulty: 4,
  generate: (r) => tryGen(r, () => ({ q: [r.int(-3, 3), r.int(-2, 2)] as V2, th: r.pick([90, -90, 180, 120, -120]) }), (i) => len2(i.q) >= 1.4 && inView(taPose(i), 0.8) && dist2(org(taPose(i)), [0, 0]) > 1.5),
  scene: (i) => scene2(VIEW_SE2, grid(2), fr({ t: 0, x: 0, y: 0 }, 'fixed', 'A', 1), fr(taPose(i), 'accent', 'B', 1), txt([-4.2, 4.0], 'top view', 15, 'fixed'), txt([3.8, 4.0], 'axis ⟂ page', 15, 'fixed')),
  widget: () => ({ k: 'point', start: [-5.5, -3.5], snap: 0.5 }),
  truth: ({ q }) => q,
  tolerance: 0.3,
  live: (_i, p) => [circ(p, 0.18, 'pred', 2)],
  reveal: (i) => [truthPoint(i.q, 'q'), arcR(i.q, len2(i.q), Math.min(Math.atan2(-i.q[1], -i.q[0]), Math.atan2(-i.q[1], -i.q[0]) + i.th * DEG), Math.max(Math.atan2(-i.q[1], -i.q[0]), Math.atan2(-i.q[1], -i.q[0]) + i.th * DEG), 'truth', true)],
  hints: (i) => {
    const B = taPose(i), a: V2 = [0, 0], b = org(B), xa: V2 = [1, 0], xb = act(B, [1, 0]);
    const bis = (p: V2, q2: V2): El2 => { const m = mul2(add2(p, q2), 0.5), d = unit2(rot2v(sub2(q2, p), PI / 2)); return seg(c2(add2(m, mul2(d, -7))), c2(add2(m, mul2(d, 7))), 'hint', 1.5, true); };
    return [
      [ring(a, 0.45), ring(b, 0.45)],
      [note([3.8, 3.3], 'equidistant from both', 14)],
      [seg(a, b, 'hint', 1.5), bis(a, b)],
      [seg(xa, xb, 'hint', 1.5), bis(xa, xb), mark(xa), mark(xb)],
    ];
  },
  misconceptions: [{ test: (p, i) => dist2(p, mul2(org(taPose(i)), 0.5)) < 0.3 && dist2(p, i.q) > 0.3, hint: () => [note([3.8, 3.3], 'midpoint is not enough', 14)] }],
}));

// ═════════════ lie.canonical-first-kind ═════════════
interface CK { s: V3; txt: string }
const CK_D = (2 * PI) / (3 * Math.sqrt(3));
const CK_POOL: CK[] = [
  { s: [PI / 2, 0, 0], txt: '(π/2, 0, 0)' }, { s: [0, PI / 2, 0], txt: '(0, π/2, 0)' }, { s: [0, 0, PI / 2], txt: '(0, 0, π/2)' },
  { s: [-PI / 2, 0, 0], txt: '(−π/2, 0, 0)' }, { s: [0, 0, -PI / 2], txt: '(0, 0, −π/2)' },
  // 120° turns about a cube diagonal: every σᵢ non-zero, |σ| = 2π/3 < π (inside the chart), reachable with 90° turns.
  ...([[1, 1, 1], [1, -1, 1], [-1, 1, 1], [1, 1, -1]] as V3[]).map((d): CK => ({ s: sc3(d, CK_D), txt: tup(d.map((x) => (x < 0 ? '−1.21' : '1.21'))) })),
];
P.push(defineProbe<{ k: number }, Mat>({
  id: 'lie.canonical-first-kind/place-frame', concept: 'lie.canonical-first-kind', pattern: 'place-frame', prompt: 'Place the frame exp(σ₁x̂ + σ₂ŷ + σ₃ẑ).', difficulty: 4,
  promptFor: ({ k }) => `Place the frame for σ = ${CK_POOL[k]!.txt}.`,
  generate: (r) => ({ k: r.int(0, CK_POOL.length - 1) }),
  scene: ({ k }) => { const s = CK_POOL[k]!.s, u = sc3(s, 1.3 / norm(s)); return scene3([
    floor(4), F3(I4, 'fixed', 'I', 1.1), A3([0, 0, 0], v3(u), 'accent', 'σ', 4), { k: 'axis3', point: [0, 0, 0], dir: v3(u), length: 3.6, role: 'accent' },
    T3([0, 0, 2.3], `σ = ${CK_POOL[k]!.txt}`, 'accent', 17),
  ], { distance: 6, target: [0, 0, 0.4], yaw: 0.6, pitch: 0.5 }); },
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ k }) => homog(expSO3(CK_POOL[k]!.s), [0, 0, 0]),
  reveal: ({ k }) => [F3(homog(expSO3(CK_POOL[k]!.s), [0, 0, 0]), 'truth', 'exp(σ·X)', 1.1)],
  hints: ({ k }) => { const s = CK_POOL[k]!.s, u = sc3(s, 1 / norm(s)), th = norm(s), R = expSO3(s); return [
    [ring3(v3(sc3(u, 1.3)), 0.3)],
    [note3(v3(sc3(u, 1.9)), `turn ${Math.round(th / DEG)}° about σ`)],
    [{ k: 'path3', pts: turnPath(u, [1.1, 0, 0], th), role: 'hint', width: 2.5 }, { k: 'path3', pts: turnPath(u, [0, 1.1, 0], th), role: 'hint', width: 2.5 }],
    [A3([0, 0, 0], v3(sc3(v3(mulV(R, [1, 0, 0])), 1.1)), 'hint', 'new x'), A3([0, 0, 0], v3(sc3(v3(mulV(R, [0, 0, 1])), 1.1)), 'hint', 'new z')],
  ]; },
  misconceptions: [
    { test: (p, { k }) => matErr(p, homog(expSO3(sc3(CK_POOL[k]!.s, -1)), [0, 0, 0])) < 0.3, hint: () => [note3([0, 0, -0.6], 'right hand: thumb along σ')] },
    { test: (p, { k }) => { const s = CK_POOL[k]!.s, steps = mul(mul(rotX(s[0]), rotY(s[1])), rotZ(s[2])) as Mat;
      return s.filter((x) => x !== 0).length > 1 && matErr(p, homog(steps, [0, 0, 0])) < 0.3 && matErr(steps, expSO3(s)) > 0.3; }, hint: () => [note3([0, 0, -0.6], 'one turn about σ, not steps')] },
  ],
}));
interface CR { ax: 0 | 1 | 2; deg: number; ord: number[] }
const crVec = (ax: number, x: number) => [0, 1, 2].map((k) => (k === ax ? x : 0));
P.push(defineProbe<CR, number>({
  id: 'lie.canonical-first-kind/read-coordinates', concept: 'lie.canonical-first-kind', pattern: 'pick-picture', prompt: 'Which σ gives this frame?', difficulty: 3,
  generate: (r) => ({ ax: r.pick([0, 1, 2] as const), deg: r.pick([30, 45, -30, 60]), ord: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ ax, deg }) => { const w = AXV[(['x', 'y', 'z'] as Ax[])[ax]!], R = expSO3(w, deg * DEG), p = AXV[perpAx((['x', 'y', 'z'] as Ax[])[ax]!)];
    return scene3([
      floor(4), F3(I4, 'fixed', 'I', 1.2, 0.45), F3(homog(R, [0, 0, 0]), 'given', 'g', 1.2),
      { k: 'path3', pts: turnPath(w, sc3(p, 1.2), deg * DEG), role: 'accent', width: 2.5 }, T3(v3(sc3(add3(p, v3(mulV(R, p))), 0.75)), `${Math.abs(deg)}°`, 'accent', 15),
    ], { distance: 5.5, target: [0, 0, 0.4], yaw: 0.6, pitch: 0.5 }); },
  widget: ({ ax, deg, ord }) => {
    const r = Math.round(deg * DEG * 100) / 100, o = (ax + 1) % 3;
    const opts = [crVec(ax, r), crVec(o, r), crVec(ax, -r), crVec(ax, deg)];
    return { k: 'choice', options: ord.map((k) => textCard(`σ = ${tup(opts[k]!)}`, 18)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ ax, deg }) => [T3([0, 0, -0.6], `σ = ${tup(crVec(ax, Math.round(deg * DEG * 100) / 100))}`, 'truth', 18)],
  hints: ({ ax, deg }) => { const w = AXV[(['x', 'y', 'z'] as Ax[])[ax]!]; return [
    [ring3(sc3(w, 1.2), 0.3)],
    [note3(ax === 2 ? [0.9, 0.9, 1.25] : sc3(w, 1.7), 'this axis stays')],
    [note3([0, 0, 1.9], 'σ = θ ω, θ in rad')],
    [note3([0, 0, 1.55], `${deg}° = ${n(deg * DEG)} rad`)],
  ]; },
  misconceptions: [{ test: (p, { ord }) => ord[p] === 3, hint: () => [note3([0, 0, 2.6], 'radians, not degrees')] }, { test: (p, { ord }) => ord[p] === 2, hint: () => [note3([0, 0, 2.6], 'right hand: check the sign')] }],
}));
// Canonical coordinates depend on the chosen basis: σ is read against X₁, X₂, X₃, not against x̂, ŷ, ẑ.
interface OB { perm: number[]; sc: number[]; ax: number; sg: 1 | -1; ord: number[]; alt: 0 | 1 }
const AXN = ['x̂', 'ŷ', 'ẑ'];
const obSlot = (i: OB) => i.perm.indexOf(i.ax);
const obCards = (i: OB): string[] => {
  const k = obSlot(i), vec = (slot: number, val: string) => `σ = ${tup([0, 1, 2].map((m) => (m === slot ? val : '0')))}`;
  return [vec(k, piText(i.sg, 2 * i.sc[k]!)), vec(i.ax, piText(i.sg, 2)), vec(k, piText(i.sg, 2)),
    i.alt ? vec(k, piText(-i.sg, 2 * i.sc[k]!)) : vec((k + 1) % 3 === i.ax ? (k + 2) % 3 : (k + 1) % 3, piText(i.sg, 2 * i.sc[k]!))];
};
const obG = (i: OB) => homog(axisRot((['x', 'y', 'z'] as Ax[])[i.ax]!, i.sg * 90 * DEG), [0, 0, 0]);
P.push(defineProbe<OB, number>({
  id: 'lie.canonical-first-kind/other-basis', concept: 'lie.canonical-first-kind', pattern: 'pick-picture', prompt: 'Which σ gives this frame in this basis?', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const perm = r.shuffle([0, 1, 2]), ax = r.int(0, 2), sc = [r.pick([1, 2]), r.pick([1, 2]), r.pick([1, 2])];
    sc[perm.indexOf(ax)] = 2;
    return { perm, sc, ax, sg: r.pick([1, -1] as const), ord: r.shuffle([0, 1, 2, 3]), alt: r.pick([0, 1] as const) };
  }, (i) => obSlot(i) !== i.ax && new Set(obCards(i)).size === 4),
  scene: (i) => { const w = AXV[(['x', 'y', 'z'] as Ax[])[i.ax]!], p = AXV[(['x', 'y', 'z'] as Ax[])[(i.ax + 1) % 3]!], R = rotOf(obG(i));
    return scene3([
      floor(4), F3(I4, 'fixed', undefined, 1.0, 0.35), F3(obG(i), 'given', 'g', 1.0),
      ...[0, 1, 2].map((m) => A3([0, 0, 0], sc3(AXV[(['x', 'y', 'z'] as Ax[])[i.perm[m]!]!], 0.8 * i.sc[m]!), 'accent', `X_${m + 1}`, 3)),
      { k: 'path3', pts: turnPath(w, sc3(p, 1.0), i.sg * 90 * DEG), role: 'given', width: 2.5 }, T3(v3(sc3(add3(p, v3(mulV(R, p))), 0.7)), '90°', 'given', 15),
      T3([0, 0, 2.05], [0, 1, 2].map((m) => `X_${m + 1} = ${i.sc[m] === 2 ? '2' : ''}${AXN[i.perm[m]!]}`).join('   '), 'accent', 15),
    ], { distance: 6, target: [0, 0, 0.4], yaw: 0.6, pitch: 0.5 }); },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(obCards(i)[k]!, 18)) }),
  truth: (i) => i.ord.indexOf(0),
  reveal: (i) => { const k = obSlot(i); return [T3([0, 0, -0.6], `${obCards(i)[0]}`, 'truth', 18),
    A3([0, 0, 0], sc3(AXV[(['x', 'y', 'z'] as Ax[])[i.ax]!], 1.6 * i.sg), 'truth', `σ_${k + 1}X_${k + 1}`, 4)]; },
  hints: (i) => { const k = obSlot(i), w = AXV[(['x', 'y', 'z'] as Ax[])[i.ax]!]; return [
    [ring3(sc3(w, 1.0), 0.3)],
    [ring3(sc3(w, 1.6), 0.3), note3(add3(sc3(w, 1.9), [0, 0, 0.25]), `that is X_${k + 1}`)],
    [note3([0, 0, -0.9], `90° = π/2, X_${k + 1} = 2${AXN[i.ax]}`)],
    [note3([0, 0, -1.25], `σ_${k + 1}·2${AXN[i.ax]} = ${i.sg < 0 ? '−' : ''}(π/2)${AXN[i.ax]}`)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.ord[p] === 1, hint: () => [note3([0, 0, -1.6], 'read it in the X basis')] },
    { test: (p, i) => i.ord[p] === 2, hint: (i) => [note3([0, 0, -1.6], `X_${obSlot(i) + 1} is twice as long`)] },
    { test: (p, i) => i.ord[p] === 3 && i.alt === 1, hint: () => [note3([0, 0, -1.6], 'right hand: check the sign')] },
  ],
}));
