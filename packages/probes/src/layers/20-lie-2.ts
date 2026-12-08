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
  return [...[-1, 0, 1].map((j) => seg(c2(add2(add2(c, mul2(d, j * s)), mul2(k, -L / 2))), c2(add2(add2(c, mul2(d, j * s)), mul2(k, L / 2))), role, width)),
    arr(c2(add2(c, mul2(d, s))), c2(add2(c, mul2(d, s + 0.22))), role, undefined, width)];   // the + side: where α reads positive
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
/** Reveal inset for one card: an exact form shows level curves of its f; a non-exact one a loop whose sum is not 0. */
function exactWhy(f: Form1, c: V2, letter: string): El2[] {
  const S = 0.3, out: El2[] = [truthText([c[0] - 0.85, c[1]], `${letter}${exact(f) ? '✓' : '✗'}`, 16)];
  if (!exact(f)) return [...out, circ(c, 0.36, 'fixed', 1.5), ...spin(c, f.r - f.q, 'truth', 0.36), txt([c[0] + 0.15, c[1] - 0.58], 'loop ≠ 0', 12, 'truth')];
  const Q = (t: number) => (f.p * Math.cos(t) ** 2) / 2 + f.q * Math.cos(t) * Math.sin(t) + (f.s * Math.sin(t) ** 2) / 2;
  for (const lv of [-1, -0.35, 0.35, 1]) {
    let run: V2[] = [];
    const flush = () => { if (run.length > 1) out.push(poly(run, 'truth', 1.5)); run = []; };
    for (const t of xs(0, 2 * PI, 121)) {
      const q = lv / Q(t), rho = q > 0 ? Math.sqrt(q) : Infinity;
      if (rho <= 1.5) run.push(c2(add2(c, mul2(u2(t), rho * S)))); else flush();
    }
    flush();
  }
  return [...out, txt([c[0] + 0.15, c[1] - 0.58], 'levels of f', 12, 'truth')];
}
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.one-form/exact-pick', concept: 'lie.one-form', pattern: 'pick-picture', prompt: 'Pick every form that is some df.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ids: r.shuffle(Array.from({ length: FORM_POOL.length }, (_, k) => k)).slice(0, 4) }),
    ({ ids }) => { const e = ids.filter((k) => exact(FORM_POOL[k]!)).length; return e >= 1 && e <= 3; }),
  scene: () => scene2([-5, -3.4, 5, 2.6],
    txt([0, 1.6], 'df = f_x dx + f_y dy', 24),
    txt([-0.6, 0.2], 'a dx + b dy', 22, 'accent'), txt([1.1, 0.2], '= df ?', 22),
    ...stackField((x) => [x[1], x[0]], [-4.4, -1.6, -2.4, 1.6], 1, 'fixed', 0.5), txt([-3.4, -1.75], 'd(xy)', 15, 'fixed'),
    txt([3.4, -1.3], '∂(f_x)/∂y = ∂(f_y)/∂x', 15, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => formCard(FORM_POOL[k]!)) }),
  truth: ({ ids }) => ids.map((k, j) => (exact(FORM_POOL[k]!) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ids }) => ids.flatMap((k, j) => exactWhy(FORM_POOL[k]!, [-3.6 + 2.5 * j, -2.5], String.fromCharCode(65 + j))),
  hints: () => [
    [box([-0.7, 0.2], 2.5, 0.7)],
    [note([0.4, -0.7], 'a = f_x, b = f_y', 15)],
    [box([3.4, -1.3], 3.0, 0.6), note([3.4, -0.7], 'mixed partials', 14)],
    [note([0.4, -1.6], '∂a/∂y = ∂b/∂x ?', 16)],
  ],
  misconceptions: [{ test: (p, { ids }) => p.some((j) => { const f = FORM_POOL[ids[j]!]!; return f.q === -f.r && f.q !== 0; }), hint: () => [note([0.4, -2.15], 'y dx − x dy: no f', 15)] }],
}));

// ═════════════ lie.pullback-one-form ═════════════
interface PB { a: number; t0: number; u: number; w: number }
const pbAns = ({ a, t0, u, w }: PB) => u + 2 * a * t0 * w;
P.push(defineProbe<PB, number>({
  id: 'lie.pullback-one-form/curve-coefficient', concept: 'lie.pullback-one-form', pattern: 'set-value', prompt: 'Set the dt coefficient of F*β.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ a: r.pick([1, 0.5, -0.5]), t0: r.pick([-1, 0.5, 1, 1.5]), u: r.pick([0, 0, 1]), w: r.pick([1, 2, -1]) }), (i) => pbAns(i) !== 0 && Math.abs(pbAns(i)) <= 6 && Math.abs(i.a * i.t0 * i.t0 + 2 * i.a * i.t0) <= 3.2 && Math.abs(i.a * i.t0 * i.t0) <= 2.6),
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
  reveal: (i) => [truthText([-3.4, 2.5], `F*β = ${n(pbAns(i))} dt`, 18)],
  hints: (i) => { const q: V2 = [i.t0, i.a * i.t0 * i.t0], v: V2 = [1, 2 * i.a * i.t0]; return [
    [ring(q, 0.55)],
    [note([-3.2, 1.0], 'β reads F′(t)', 16)],
    [arr(q, c2(add2(q, [1, 0])), 'hint', 'dx: 1'), arr(c2(add2(q, [1, 0])), c2(add2(q, v)), 'hint', `dy: ${n(v[1])}`)],
    [note([-3.2, 0.3], `F′ = (1, ${n(v[1])})`, 16)],
  ]; },
  misconceptions: [
    { test: (p, i) => p === i.u + i.w && i.u + i.w !== pbAns(i), hint: () => [note([-3.2, -0.5], 'dy picks up dy/dt', 15)] },
    { test: (p, i) => p === i.u + i.a * i.t0 * i.t0 * i.w && p !== pbAns(i), hint: () => [note([-3.2, -0.5], 'rate, not height', 15)] },
  ],
}));

// Fields push forward only along invertible maps; forms pull back along any map.
const PB_OPTS = ['fields forward', 'forms back', 'both', 'neither'] as const;
type PM = 'squash' | 'fold' | 'embed' | 'rotate' | 'shift';
const PM_INV: Record<PM, boolean> = { squash: false, fold: false, embed: false, rotate: true, shift: true };
interface FB { ord: string[]; dx: number; m: PM }
const fbAns = (m: PM) => (PM_INV[m] ? 'both' : 'forms back');
/** Embedding picture: M = a line on top, N = the plane below, F(t) = (t, t²) drawn scaled. */
const fbE = (t: number): V2 => [1.2 * t, -2.3 + 0.45 * t * t];
/** Invertible pictures: M on the left, N on the right; local point u of M lands at fbI(m, u) in N. */
const fbI = (m: PM, u: V2): V2 => (m === 'rotate' ? add2([2.4, 0], [-u[1], u[0]]) : add2([2.4, 0], [u[0] + 0.6, u[1]]));
const FB_U: V2[] = [[-0.9, 0.9], [0.6, -0.4], [-0.4, -1.3]];
const FB_W: V2 = [0.7, 0.35];
function fbScene(m: PM, dx: number): El2[] {
  if (m === 'squash') { const p: V2 = [0.5, 2.4], q: V2 = [0.5, 0.8]; return [
    rect(-3.5, 0, 3.5, 3.2, 'fixed', true, 1), txt([-2.8, 2.8], 'M = plane', 14, 'fixed'),
    seg([-3.5, -1.8], [3.5, -1.8], 'given', 2.5), txt([-2.8, -2.4], 'N = line', 14, 'fixed'),
    arr([-3.9, 1.6], [-3.9, -1.4], 'fixed', 'F', 2), txt([3.0, -1.1], 'F(x, y) = x', 14, 'fixed'),
    pt(p, 'given', 'p'), pt(q, 'given', 'q'),
    arr(p, [p[0] + dx, p[1] + 0.5], 'accent', 'X(p)'), arr(q, [q[0] - dx, q[1] + 0.5], 'accent', 'X(q)'),
    seg(p, [p[0], -1.8], 'fixed', 1, true), pt([p[0], -1.8], 'given', 'F(p) = F(q)'),
    arr([p[0], -1.8], [p[0] + dx, -1.8], 'accent'), arr([p[0], -1.8], [p[0] - dx, -1.8], 'accent')]; }
  if (m === 'fold') { const p: V2 = [1, 2], q: V2 = [-1, 2], f: V2 = [1, -1.8]; return [
    seg([-3.5, 2], [3.5, 2], 'given', 2.5), txt([-2.8, 2.6], 'M = line', 14, 'fixed'),
    seg([-1.5, -1.8], [4.0, -1.8], 'given', 2.5), pt([0, -1.8], 'fixed', '0', 4), txt([-2.8, -1.8], 'N = line', 14, 'fixed'),
    arr([-3.9, 1.4], [-3.9, -1.2], 'fixed', 'F', 2), txt([2.8, 0.2], 'F(x) = x²', 15, 'fixed'),
    pt(p, 'given', 'p = 1'), pt(q, 'given', 'q = −1'), arr(p, [p[0] + dx, 2], 'accent', 'X'), arr(q, [q[0] + dx, 2], 'accent', 'X'),
    seg(p, f, 'fixed', 1, true), seg(q, f, 'fixed', 1, true), pt(f, 'given', 'F(p) = F(q)'),
    arr(f, [f[0] + 2 * dx, -1.8], 'accent'), arr(f, [f[0] - 2 * dx, -1.8], 'accent')]; }
  if (m === 'embed') { const t0 = 1; return [
    seg([-3.5, 2.6], [3.5, 2.6], 'given', 2.5), txt([-2.9, 3.05], 'M = line', 14, 'fixed'),
    rect(-3.5, -2.8, 3.5, 1.4, 'fixed', true, 1), txt([-2.8, 1.0], 'N = plane', 14, 'fixed'),
    arr([-3.9, 2.4], [-3.9, 0.2], 'fixed', 'F', 2), txt([2.4, 1.0], 'F(t) = (t, t²)', 14, 'fixed'),
    pathE(fbE, -2.4, 2.4, 'given', false, 40, 2.5),
    ...[-1.5, t0, 2].flatMap((t) => [pt([1.2 * t, 2.6], 'given', t === t0 ? 'p' : undefined, 5), arr([1.2 * t, 2.6], [1.2 * t + 1.2 * dx, 2.6], 'accent'),
      arr(fbE(t), c2(add2(fbE(t), mul2([1.2, 0.9 * t], dx))), 'accent')]),
    pt([-1.6, 0.2], 'given', 'r', 6)]; }
  const ptsM = FB_U.map((u) => add2([-2.4, 0], u));
  return [rect(-4.2, -2.3, -0.6, 2.3, 'fixed', true, 1), rect(0.6, -2.3, 4.2, 2.3, 'fixed', true, 1),
    txt([-2.4, 2.75], 'M = plane', 14, 'fixed'), txt([2.4, 2.75], 'N = plane', 14, 'fixed'),
    arr([-0.5, 1.6], [0.5, 1.6], 'fixed', 'F', 2), txt([0, -2.75], m === 'rotate' ? 'F = quarter turn' : 'F(x, y) = (x + 1, y)', 14, 'fixed'),
    ...ptsM.flatMap((p, k) => [pt(p, 'given', k === 0 ? 'p' : undefined, 5), arr(p, c2(add2(p, FB_W)), 'accent')]),
    ...FB_U.map((u) => pt(c2(fbI(m, u)), 'given', undefined, 5))];
}
P.push(defineProbe<FB, number>({
  id: 'lie.pullback-one-form/forms-back', concept: 'lie.pullback-one-form', pattern: 'pick-picture', prompt: 'Which moves along this map?', difficulty: 3,
  generate: (r) => ({ ord: order(r, PB_OPTS), dx: r.pick([0.6, 0.8, -0.7]), m: r() < 0.5 ? r.pick(['rotate', 'shift'] as PM[]) : r.pick(['squash', 'fold', 'embed'] as PM[]) }),
  scene: ({ m, dx }) => scene2([-4.5, -3, 4.5, 3.4], ...fbScene(m, dx)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 20)) }),
  truth: ({ ord, m }) => ord.indexOf(fbAns(m)),
  reveal: ({ m }) => PM_INV[m]
    ? [...FB_U.map((u) => truthArrow(c2(fbI(m, u)), c2(add2(fbI(m, u), m === 'rotate' ? [-FB_W[1], FB_W[0]] : FB_W)))), truthText([0, 3.1], 'one arrow each', 16)]
    : [truthText([0, -2.7], 'β ∘ F_*: always defined', 16)],
  hints: ({ m, dx }) => {
    const spot: V2 = m === 'squash' ? [0.5, -1.8] : m === 'fold' ? [1, -1.8] : m === 'embed' ? [-1.6, 0.2] : c2(fbI(m, FB_U[0]!));
    const say = m === 'embed' ? 'no arrow here' : PM_INV[m] ? 'one arrow here' : 'two arrows here';
    return [
      [ring(spot, 0.6)],
      [note(add2(spot, [m === 'embed' ? 0 : 1.3, m === 'embed' ? -0.75 : 0.75]), say, 15)],
      [note([0, PM_INV[m] ? -2.0 : -0.4], PM_INV[m] ? 'F⁻¹ exists here' : 'pushing needs F⁻¹', 15)],
      (() => { const at: V2 = m === 'squash' ? [-2.4, 1.6] : m === 'embed' ? [2.8, -2.2] : PM_INV[m] ? [-1.4, -1.8] : [-2.2, 0.2];
        return [...stack(at, [1, 0], 'hint', 0.6), note(m === 'squash' ? [2.6, 1.6] : add2(at, [0, 0.7]), 'a form measures', 14)]; })(),
    ]; },
  misconceptions: [
    { test: (p, { ord, m }) => !PM_INV[m] && (ord[p] === 'fields forward' || ord[p] === 'both'), hint: ({ m }) => [note([0, 0.6], m === 'embed' ? 'arrows miss most points' : 'pushes need one-to-one', 15)] },
    { test: (p, { ord, m }) => PM_INV[m] && ord[p] === 'forms back', hint: () => [note([0, 0.6], 'F⁻¹ exists: fields too', 15)] },
    { test: (p, { ord }) => ord[p] === 'neither', hint: () => [note([0, 0.6], 'forms always pull back', 15)] },
  ],
}));

// ═════════════ lie.lie-group ═════════════
/** SO(3) as the solid ball of rotation vectors (radius π): opposite boundary points are the same turn (dashed chord). */
function so3Ball(c: V2, r: number): El2[] {
  const a = add2(c, mul2(u2(0.6), r)), b = add2(c, mul2(u2(0.6 + PI), r));
  return [circ(c, r, 'fixed', 1, false, true), circ(c, r, 'given', 2.5), seg(c2(a), c2(b), 'given', 1.5, true), pt(c2(a), 'accent', undefined, 4), pt(c2(b), 'accent', undefined, 4),
    fr({ t: 0.3, x: c[0] - 0.25 * r, y: c[1] - 0.35 * r }, 'given', undefined, 0.35 * r)];
}
// Lie group = a group (product and inverse stay inside, there is an identity) that is also smooth (no ends, corners,
// crossings). Every deck mixes the two halves: some smooth sets fail as groups.
type LGK = 'circle' | 'plane' | 'torus' | 'so3' | 'eight' | 'segment' | 'branch' | 'posMul' | 'posAdd' | 'realMul' | 'punctMul' | 'punctAdd' | 'half';
const LG_OK: Record<LGK, boolean> = { circle: true, plane: true, torus: true, so3: true, eight: false, segment: false, branch: false,
  posMul: true, posAdd: false, realMul: false, punctMul: true, punctAdd: false, half: false };
/** Smooth sets that fail only the group half. */
const LG_GROUPFAIL: LGK[] = ['posAdd', 'realMul', 'punctAdd', 'half'];
const LG_WHY: Partial<Record<LGK, string>> = { eight: 'crossing', segment: 'has ends', branch: 'corner', posAdd: 'no identity', realMul: '0: no inverse', punctAdd: 'x + (−x) ∉ set', half: 'gh leaves it' };
const openDot = (at: V2): El2 => circ(at, 0.12, 'given', 2);
function lgCard(k: LGK): Scene2 {
  const V: Box4 = [-2.4, -1.6, 2.4, 1.6], y = -0.3;
  const half = (s: number): El2 => seg([s * 0.12, y], [s * 1.9, y], 'given', 3);
  switch (k) {
    case 'circle': return card(V, circ([0, -0.1], 1.1, 'given', 2.5), pt([1.1, -0.1], 'accent', 'e', 5), txt([0, 1.35], 'angles', 16));
    case 'plane': return card(V, rect(-1.6, -1.2, 1.6, 0.9, 'fixed', true, 1), arr([0, -0.15], [1, 0.4], 'accent'), arr([0, -0.15], [-0.9, -0.8], 'accent'), txt([0, 1.35], 'R² with +', 16));
    case 'torus': return card(V, { k: 'circle', c: [0, -0.15], r: 1.2, role: 'given', width: 2.5 }, poly(xs(0, 2 * PI, 40).map((t) => c2([0.55 * Math.cos(t), -0.15 + 0.32 * Math.sin(t)])), 'given', 2, false, true), txt([0, 1.35], 'circle × circle', 16));
    case 'so3': return card(V, ...so3Ball([0, -0.2], 1.05), txt([0, 1.35], 'SO(3)', 16));
    case 'eight': return card(V, poly(xs(0, 2 * PI, 60).map((t) => c2([1.5 * Math.sin(t), -0.15 + 0.8 * Math.sin(t) * Math.cos(t)])), 'given', 2.5, false, true), txt([0, 1.35], 'figure eight', 16));
    case 'segment': return card(V, seg([-1.4, -0.15], [1.4, -0.15], 'given', 3), pt([-1.4, -0.15], 'given', '0', 5), pt([1.4, -0.15], 'given', '1', 5), txt([0, 1.35], '[0, 1]', 16));
    case 'branch': return card(V, seg([0, -0.2], [0, -1.3], 'given', 3), seg([0, -0.2], [-1, 0.7], 'given', 3), seg([0, -0.2], [1, 0.7], 'given', 3), txt([0, 1.35], 'letter Y', 16));
    case 'posMul': return card(V, half(1), openDot([0, y]), txt([0, -0.75], '0', 13, 'fixed'), pt([1, y], 'accent', '1', 5), txt([0, 1.35], '(0, ∞) with ×', 16));
    case 'posAdd': return card(V, half(1), openDot([0, y]), txt([0, -0.75], '0', 13, 'fixed'), pt([1, y], 'given', '1', 5), txt([0, 1.35], '(0, ∞) with +', 16));
    case 'realMul': return card(V, seg([-1.9, y], [1.9, y], 'given', 3), pt([0, y], 'given', '0', 5), pt([1, y], 'accent', '1', 5), txt([0, 1.35], 'R with ×', 16));
    case 'punctMul': return card(V, half(1), half(-1), openDot([0, y]), txt([0, -0.75], '0', 13, 'fixed'), pt([1, y], 'accent', '1', 5), txt([0, 1.35], 'R∖0 with ×', 16));
    case 'punctAdd': return card(V, half(1), half(-1), openDot([0, y]), txt([0, -0.75], '0', 13, 'fixed'), pt([1, y], 'given', '1', 5), txt([0, 1.35], 'R∖0 with +', 16));
    case 'half': { const c: V2 = [0, -0.9], R = 1.4; return card(V, arcR(c, R, 0.08, PI - 0.08, 'given'), arcR(c, R, PI + 0.08, 2 * PI - 0.08, 'fixed', true),
      pt(c2(add2(c, mul2(u2(2.2), R))), 'given', 'g', 5), pt(c2(add2(c, mul2(u2(1.6), R))), 'given', 'h', 5), pt(c2(add2(c, mul2(u2(3.8), R))), 'accent', 'gh', 5),
      txt([1.5, 1.35], 'upper half', 15), txt([1.5, 1.0], 'angles add', 13, 'fixed')); }
  }
}
const LGK_ALL: LGK[] = ['circle', 'plane', 'torus', 'so3', 'eight', 'segment', 'branch', 'posMul', 'posAdd', 'realMul', 'punctMul', 'punctAdd', 'half'];
P.push(defineProbe<{ ks: LGK[] }, number[]>({
  id: 'lie.lie-group/which-groups', concept: 'lie.lie-group', pattern: 'pick-picture', prompt: 'Pick every Lie group.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle([...LGK_ALL]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => LG_OK[k]).length; return g >= 1 && g <= 3 && ks.some((k) => LG_GROUPFAIL.includes(k)); }),
  scene: () => {
    const g = 0.9, h = 1.7, C: V2 = [-1.5, 0], on = (a: number) => c2(add2(C, mul2(u2(a), 2.2)));
    return scene2([-5, -3, 5, 3],
      circ(C, 2.2, 'given', 2.5), pt([0.7, 0], 'fixed', 'e', 5), pt(on(g), 'accent', 'g'), pt(on(h), 'given', 'h'), pt(on(g + h), 'given', 'gh'),
      txt([3.2, 1.2], 'group', 18), txt([3.2, 0.3], '+ smooth', 18), txt([3.2, -0.6], 'gh, g⁻¹ smooth', 15, 'fixed'));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(lgCard) }),
  truth: ({ ks }) => ks.map((k, j) => (LG_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => ks.map((k, j) => truthText([-3.75 + 2.5 * j, 2.65], `${String.fromCharCode(65 + j)}${LG_OK[k] ? '✓' : `✗ ${LG_WHY[k]}`}`, 15)),
  hints: () => { const C: V2 = [-1.5, 0]; return [
    [box([3.2, 0.75], 2.6, 1.6)],
    [note([3.2, -1.4], 'gh, g⁻¹, e inside?', 14)],
    [note([3.2, -2.0], 'no ends, crossings', 14)],
    [pt(c2(add2(C, mul2(u2(-0.9), 2.2))), 'hint', 'g⁻¹', 6), poly(xs(0, 2 * PI, 40).map((t) => c2([-4.2 + 0.6 * Math.sin(t), -2.4 + 0.3 * Math.sin(t) * Math.cos(t)])), 'hint', 2, false, true), ring([-4.2, -2.4], 0.22), note([-4.2, -1.85], 'not smooth', 13)],
  ]; },
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => LG_GROUPFAIL.includes(ks[j]!)), hint: () => [note([3.2, -2.6], 'smooth, but a group?', 14)] },
    { test: (p, { ks }) => p.some((j) => ['eight', 'segment', 'branch'].includes(ks[j]!)), hint: () => [note([3.2, -2.6], 'look for ends, crossings', 14)] },
  ],
}));

// Product and inverse are smooth: nudge g, and gh (or g⁻¹) slides by the same small turn (g⁻¹ the other way).
interface LG2 { a: number; b: number; d: number; q: 'gh' | 'inv' }
const lg2T = ({ a, b, d, q }: LG2) => (q === 'gh' ? a + b + d : -(a + d));
P.push(defineProbe<LG2, number>({
  id: 'lie.lie-group/smooth-product', concept: 'lie.lie-group', pattern: 'set-angle', prompt: 'g turns a bit more: where is g′h?', difficulty: 2,
  promptFor: ({ q }) => (q === 'gh' ? 'g turns a bit more: where is g′h?' : 'g turns a bit more: where is g′⁻¹?'),
  generate: (r) => ({ a: r.pick([20, 35, 50]), b: r.pick([70, 100, 130]), d: r.pick([25, 35, -25, -30]), q: r.pick(['gh', 'inv'] as const) }),
  scene: ({ a, b, d, q }) => {
    const R = 2.6, at = (deg: number): V2 => c2(mul2(u2(deg * DEG), R));
    return scene2([-4.6, -3.4, 4.6, 3.4],
      circ([0, 0], R, 'given', 2.5), pt([R, 0], 'fixed', 'e', 5),
      pt(at(a), 'accent', 'g'),
      ...(q === 'gh' ? [pt(at(b), 'given', 'h'), pt(at(a + b), 'given', 'gh', 5)] : [pt(at(-a), 'given', 'g⁻¹', 5)]),
      arcR([0, 0], R + 0.35, Math.min(a, a + d) * DEG, Math.max(a, a + d) * DEG, 'accent'),
      arr(c2(mul2(u2((a + d * 0.7) * DEG), R + 0.35)), c2(mul2(u2((a + d) * DEG), R + 0.35)), 'accent'),
      pt(at(a + d), 'accent', 'g′', 5),
      txt([-3.3, 2.9], 'SO(2)', 16, 'fixed'));
  },
  widget: ({ q }) => ({ k: 'angle', center: [0, 0], radius: 2.6, start: q === 'gh' ? -PI / 2 : 150 * DEG, snap: 5 * DEG }),
  truth: (i) => wrap(lg2T(i) * DEG),
  live: ({ q }, p) => [pt(c2(mul2(u2(p), 2.6)), 'pred', q === 'gh' ? 'g′h' : 'g′⁻¹', 6)],
  reveal: (i) => { const s0 = i.q === 'gh' ? i.a + i.b : -i.a, s1 = lg2T(i);
    return [truthPoint(c2(mul2(u2(s1 * DEG), 2.6)), i.q === 'gh' ? 'g′h' : 'g′⁻¹'), arcR([0, 0], 2.25, Math.min(s0, s1) * DEG, Math.max(s0, s1) * DEG, 'truth'),
      truthText([0, -0.4], i.q === 'gh' ? 'same small slide' : 'mirror small slide', 15)]; },
  hints: (i) => { const { a, b, d, q } = i, s0 = q === 'gh' ? a + b : -a, s1 = lg2T(i); return [
    [ring(c2(mul2(u2((a + d / 2) * DEG), 2.6)), 0.6)],
    [note([0, 0.4], q === 'gh' ? 'gh moves too' : 'g⁻¹ moves too', 16)],
    [arcR([0, 0], 2.0, Math.min(s0, s1) * DEG, Math.max(s0, s1) * DEG, 'hint')],
    [note([0, -1.1], q === 'gh' ? `turn gh by ${Math.abs(d)}°` : `turn g⁻¹ by ${-d}°`, 15)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.q === 'gh' && angleDiff(p, (i.a + i.b) * DEG) < 6 * DEG, hint: () => [note([0, -1.7], 'g moved, so gh moves', 15)] },
    { test: (p, i) => i.q === 'inv' && angleDiff(p, (-i.a + i.d) * DEG) < 6 * DEG, hint: () => [note([0, -1.7], 'inverse turns back', 15)] },
    { test: (p, i) => i.q === 'inv' && angleDiff(p, -i.a * DEG) < 6 * DEG, hint: () => [note([0, -1.7], 'g moved, so g⁻¹ moves', 15)] },
  ],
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
    { test: (p, { g, h }) => Math.abs(h.t) > 1e-9 && dist2(org(p), add2(org(g), org(h))) < 0.3, hint: () => [note([3.2, 4.1], 'turn g’s offset by h', 15)] },
  ],
}));

// Undo a left translation: L_g is invertible, with inverse L_(g⁻¹), so the pose it came from is g⁻¹k.
interface TU { g: Pose2; k: Pose2 }
const tuSrc = ({ g, k }: TU) => cmp(inv2(g), k);
P.push(defineProbe<TU, Pose2>({
  id: 'lie.translations/undo', concept: 'lie.translations', pattern: 'place-frame', prompt: 'Which pose did L_g send here?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)), k: pose(r.pick([0, 90, -90, 180]), r.int(-4, 4), r.int(-3, 3)) }), (i) => {
    const { g, k } = i, s = tuSrc(i), shown: V2[] = [[0, 0], org(g), org(k)];
    return inView(s) && inView(cmp(g, k)) && len2(org(g)) >= 1.5 && dist2(org(g), org(k)) > 1.4 && len2(org(k)) > 1.2
      && shown.every((a) => dist2(a, org(s)) > 1.4 && dist2(a, org(PARK)) > 1.4) && dist2(org(s), org(PARK)) > 1.5
      && !sameP(cmp(k, inv2(g)), s) && dist2(sub2(org(k), org(g)), org(s)) > 1 && dist2(org(cmp(g, k)), org(s)) > 1;
  }),
  scene: ({ g, k }) => scene2(VIEW_SE2, grid(2), fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8), fr(g, 'accent', 'g'), fr(k, 'given', 'k'),
    txt([-4.5, 4.05], 'L_g(?) = k', 22)),
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: tuSrc,
  reveal: (i) => { const s = tuSrc(i); return [truthFrame(s, 'g⁻¹k'), arr(org(s), org(i.k), 'truth', 'L_g', 2), arr([0, 0], org(s), 'truth', undefined, 1.4), arr(org(i.g), org(i.k), 'truth', undefined, 1.4), truthText([3.4, 4.1], 'L_{g⁻¹} undoes L_g', 16)]; },
  hints: (i) => { const s = tuSrc(i); return [
    [ring(org(i.g), 0.5), ring(org(i.k), 0.5)],
    [note([3.4, 4.1], 'undo with g⁻¹', 15)],
    [circ(org(s), 1.4, 'hint', 2, true)],
    [arr(org(i.g), org(i.k), 'hint', 'k seen by g', 2), note([3.4, -4.1], 'same view from e', 15)],
  ]; },
  misconceptions: [
    { test: (p, { g, k }) => sameP(p, cmp(k, inv2(g))), hint: () => [note([3.4, 3.4], 'undo on the left', 15)] },
    { test: (p, { g, k }) => dist2(org(p), sub2(org(k), org(g))) < 0.3, hint: () => [note([3.4, 3.4], 'L_g turned it too', 15)] },
    { test: (p, { g, k }) => sameP(p, cmp(g, k)), hint: () => [note([3.4, 3.4], 'that applies L_g again', 15)] },
  ],
}));

// Two left translations in a row are one left translation: L_g(L_k(h)) = (gk)h.
interface T2 { g: Pose2; k: Pose2; h: Pose2 }
const t2End = ({ g, k, h }: T2) => cmp(cmp(g, k), h);
P.push(defineProbe<T2, Pose2>({
  id: 'lie.translations/compose-two', concept: 'lie.translations', pattern: 'place-frame', prompt: 'L_k first, then L_g: where does h land?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)),
    k: pose(r.pick([90, -90]), r.int(-3, 3), r.int(-2, 2)),
    h: pose(r.pick([0, 90, -90]), ...r.pick([[2, 0], [1, 2], [0, 2], [-1, 2], [2, -1], [-2, 1]] as [number, number][])),
  }), (i) => {
    const { g, k, h } = i, end = t2End(i), kh = cmp(k, h), gk = cmp(g, k);
    const shown: V2[] = [[0, 0], org(g), org(k), org(h)];
    return [end, kh, gk].every((p) => inView(p)) && shown.every((a, x) => shown.every((b, y) => x >= y || dist2(a, b) > 1.3))
      && shown.every((a) => dist2(a, org(end)) > 1.4 && dist2(a, org(PARK)) > 1.4) && dist2(org(end), org(PARK)) > 1.5
      && dist2(org(kh), org(end)) > 1.3 && dist2(org(gk), org(end)) > 1.3 && dist2(org(gk), org(kh)) > 1.2
      && dist2(org(cmp(cmp(k, g), h)), org(end)) > 1 && dist2(org(cmp(g, h)), org(end)) > 1;
  }),
  scene: ({ g, k, h }) => scene2(VIEW_SE2, grid(2), fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8),
    fr(g, 'accent', 'g'), fr(k, 'accent', 'k'), fr(h, 'given', 'h'), txt([-4.2, 4.05], 'L_g(L_k(h)) = ?', 22)),
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: t2End,
  reveal: (i) => {
    const { g, k, h } = i, end = t2End(i), kh = cmp(k, h), gk = cmp(g, k);
    return [fr(kh, 'truth', 'kh', 0.7, true), arr(org(h), org(kh), 'truth', 'L_k', 1.6), arr(org(kh), org(end), 'truth', 'L_g', 1.6),
      fr(gk, 'truth', 'gk', 0.7, true), arr(org(h), org(end), 'truth', 'L_gk', 2.4),
      truthFrame(end, 'gkh'), truthText([3.3, 4.1], 'L_g L_k = L_gk', 17)];
  },
  hints: (i) => { const end = t2End(i), kh = cmp(i.k, i.h); return [
    [ring(org(i.h), 0.5), ring(org(i.k), 0.5)],
    [note([3.3, 4.1], 'L_k acts first', 15)],
    [circ(org(end), 1.4, 'hint', 2, true)],
    [fr(kh, 'hint', 'kh', 0.7), arr(org(i.h), org(kh), 'hint', undefined, 1.8)],
  ]; },
  misconceptions: [
    { test: (p, { g, k, h }) => sameP(p, cmp(cmp(k, g), h)), hint: () => [note([3.3, 3.4], 'L_k acts first', 15)] },
    { test: (p, { k, h }) => sameP(p, cmp(k, h)), hint: () => [note([3.3, 3.4], 'then apply L_g', 15)] },
    { test: (p, { g, h }) => sameP(p, cmp(g, h)), hint: () => [note([3.3, 3.4], 'apply L_k too', 15)] },
  ],
}));

// ═════════════ lie.translations-commute ═════════════
// One route is drawn up to its middle pose; the learner finishes it. The reveal draws both routes meeting.
type TCQ = 'lg' | 'rh';
interface TC { g: Pose2; k: Pose2; h: Pose2; q: TCQ }
/** Distance from point p to the segment a–b. */
const segDist = (p: V2, a: V2, b: V2) => { const d = sub2(b, a), L = d[0] ** 2 + d[1] ** 2, t = L ? Math.max(0, Math.min(1, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / L)) : 0; return dist2(p, add2(a, mul2(d, t))); };
const tcEnd = ({ g, k, h }: TC) => cmp(g, cmp(k, h));
/** The given middle pose: kh (then L_g) or gk (then R_h). */
const tcMid = ({ g, k, h, q }: TC) => (q === 'lg' ? cmp(k, h) : cmp(g, k));
/** Poses a learner lands on by the targeted mistakes: the other side, and adding offsets without the turn. */
const tcWrongSide = (i: TC) => (i.q === 'lg' ? cmp(tcMid(i), i.g) : cmp(i.h, tcMid(i)));
const tcNoTurn = (i: TC): V2 => (i.q === 'lg' ? add2(org(tcMid(i)), org(i.g)) : add2(org(tcMid(i)), org(i.h)));
P.push(defineProbe<TC, Pose2>({
  id: 'lie.translations-commute/both-orders', concept: 'lie.translations-commute', pattern: 'place-frame', prompt: 'Right by h, then left by g: where?', difficulty: 3,
  promptFor: ({ q }) => (q === 'lg' ? 'Right by h, then left by g: where?' : 'Left by g, then right by h: where?'),
  generate: (r) => tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)),
    k: pose(r.pick([0, 90, -90, 180]), r.int(-4, 4), r.int(-3, 3)),
    h: pose(r.pick([0, 90, -90]), ...r.pick([[2, 0], [2, 1], [1, 2], [0, 2], [-1, 2], [-2, 1]] as [number, number][])),
    q: r.pick(['lg', 'rh'] as TCQ[]),
  }), (i) => {
    const { g, k, h, q } = i, gk = cmp(g, k), kh = cmp(k, h), end = tcEnd(i), side = q === 'lg' ? g : h;
    const shown = [org(k), org(tcMid(i)), org(side), [0, 0] as V2];
    const far = (a: V2, b: V2, d = 1.3) => dist2(a, b) > d;
    return [gk, kh, end].every((p) => inView(p))
      && shown.every((a, x) => shown.every((b, y) => x >= y || far(a, b))) && shown.every((a) => far(a, org(end), 1.5)) && shown.every((a) => far(a, org(PARK), 1.4))
      && far(org(end), org(PARK), 1.5) && far(org(gk), org(kh), 1.3) && segDist(org(side), org(k), org(tcMid(i))) > 0.9 && segDist([0, 0], org(k), org(tcMid(i))) > 0.6
      && !sameP(tcWrongSide(i), end) && dist2(org(tcWrongSide(i)), org(end)) > 1 && dist2(tcNoTurn(i), org(end)) > 1;
  }),
  scene: (i) => {
    const { k, q } = i, mid = tcMid(i);
    return scene2(VIEW_SE2, grid(2), fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.8),
      fr(k, 'given', 'k'), fr(mid, 'given', q === 'lg' ? 'kh' : 'gk'),
      arr(org(k), org(mid), 'fixed', q === 'lg' ? 'R_h' : 'L_g', 1.8),
      q === 'lg' ? fr(i.g, 'accent', 'g') : fr(i.h, 'accent', 'h'),
      txt([-4.3, 4.05], q === 'lg' ? 'L_g ∘ R_h (k) = ?' : 'R_h ∘ L_g (k) = ?', 22));
  },
  widget: () => ({ k: 'frame', start: PARK, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: tcEnd,
  reveal: (i) => {
    const { g, k, h } = i, gk = cmp(g, k), kh = cmp(k, h), end = tcEnd(i);
    return [fr(gk, 'truth', i.q === 'lg' ? 'gk' : undefined, 0.7, true), fr(kh, 'truth', i.q === 'rh' ? 'kh' : undefined, 0.7, true),
      arr(org(k), org(gk), 'truth', undefined, 1.6), arr(org(gk), org(end), 'truth', undefined, 1.6),
      arr(org(k), org(kh), 'truth', undefined, 1.6), arr(org(kh), org(end), 'truth', undefined, 1.6),
      truthFrame(end, 'gkh'), truthText([3.3, 4.1], 'L_g R_h = R_h L_g', 17)];
  },
  hints: (i) => {
    const end = tcEnd(i), mid = tcMid(i), side = i.q === 'lg' ? i.g : i.h;
    return [
      [ring(org(mid), 0.55), ring(org(side), 0.55)],
      i.q === 'lg' ? [arr([0, 0], org(mid), 'hint', 'kh from e', 2)] : [arr([0, 0], org(side), 'hint', 'h from e', 2)],
      [circ(org(end), 1.4, 'hint', 2, true)],
      i.q === 'lg' ? [arr(org(side), org(end), 'hint', 'kh seen by g', 2)] : [arr(org(mid), org(end), 'hint', 'h seen by gk', 2)],
    ];
  },
  misconceptions: [
    { test: (p, i) => sameP(p, tcWrongSide(i)), hint: (i) => [note([3.3, 3.4], i.q === 'lg' ? 'g multiplies on the left' : 'h multiplies on the right', 15)] },
    { test: (p, i) => dist2(org(p), tcNoTurn(i)) < 0.3, hint: (i) => [note([3.3, 3.4], i.q === 'lg' ? 'g turns kh’s offset too' : 'gk turns h’s offset', 15)] },
    { test: (p, i) => dist2(org(p), org(i.q === 'lg' ? cmp(i.g, i.k) : cmp(i.k, i.h))) < 0.3, hint: () => [note([3.3, 3.4], 'start from the drawn pose', 15)] },
  ],
}));

// Groups where every pair commutes (left and right translation agree) and groups where some pair does not.
type GK = 'so2' | 'r2' | 'torus' | 'posmul' | 'shear' | 'so3' | 'se2' | 'gl2' | 'upper';
const GK_AB: GK[] = ['so2', 'r2', 'torus', 'posmul', 'shear'], GK_NON: GK[] = ['so3', 'se2', 'gl2', 'upper'];
const gkAbelian = (k: GK) => GK_AB.includes(k);
function groupCard(k: GK): Scene2 {
  const V: Box4 = [-2.4, -1.6, 2.4, 1.6];
  switch (k) {
    case 'so2': return card(V, circ([0, -0.2], 1, 'given', 2.5), arr([0, -0.2], [0.7, 0.5], 'accent'), ...spin([0, -0.2], 1, 'accent', 0.45), txt([0, 1.3], 'SO(2)', 15));
    case 'r2': return lgCard('plane');
    case 'torus': return lgCard('torus');
    case 'posmul': return lgCard('posMul');
    case 'shear': return card(V, mat([-0.8, 0.45], [[1, 'b'], [0, 1]], 'given', 34), txt([0, 1.3], 'shears, b real', 15));
    case 'upper': return card(V, mat([-0.8, 0.45], [['a', 'b'], [0, 'd']], 'given', 34), txt([0, 1.3], 'upper: ad ≠ 0', 15));
    case 'so3': return card(V, ...so3Ball([0, -0.2], 1), txt([0, 1.3], 'SO(3)', 15));
    case 'se2': return card(V, rect(-1.8, -1.4, 1.8, 0.9, 'fixed', true, 1), fr({ t: 0, x: -1, y: -0.9 }, 'given', undefined, 0.6), fr({ t: 0.9, x: 0.7, y: -0.5 }, 'given', undefined, 0.6), txt([0, 1.3], 'SE(2) poses', 15));
    case 'gl2': return card(V, poly([[-1, -1.2], [0.4, -1.2], [1.2, 0.5], [-0.2, 0.5]], 'accent', 2, false, true, true), poly(rectP(-1, -1.2, 0.4, 0.2), 'fixed', 1.5, true, true), txt([0, 1.3], 'GL(2)', 15));
  }
}
/** Why a card fails: one pair that does not commute, in words a learner can check. */
const GK_WHY: Partial<Record<GK, string>> = { so3: 'x, y turns differ', se2: 'turn, slide differ', gl2: 'shear, stretch differ', upper: 'corner entries differ' };
const abLetter = (j: number) => String.fromCharCode(65 + j);
P.push(defineProbe<{ ord: GK[] }, number[]>({
  id: 'lie.translations-commute/abelian-pick', concept: 'lie.translations-commute', pattern: 'pick-picture', prompt: 'Pick every group where L_g = R_g always.', difficulty: 2,
  generate: (r) => {
    const nA = r.pick([1, 2, 2]);
    return { ord: r.shuffle([...r.shuffle([...GK_AB]).slice(0, nA), ...r.shuffle([...GK_NON]).slice(0, 4 - nA)]) };
  },
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.8], 'L_g(x) = g·x', 24), txt([0, 0.6], 'R_g(x) = x·g', 24), txt([0, -0.6], 'same for all g, x?', 18, 'fixed')),
  widget: ({ ord }) => ({ k: 'pick', options: ord.map(groupCard) }),
  truth: ({ ord }) => ord.map((k, j) => (gkAbelian(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ord }) => {
    const bad = ord.findIndex((k) => !gkAbelian(k));
    return [truthText([0, -1.5], ord.map((k, j) => `${abLetter(j)}${gkAbelian(k) ? '✓' : '✗'}`).join('  '), 20),
      txt([0, -2.4], `${abLetter(bad)}: ${GK_WHY[ord[bad]!]}`, 15, 'truth'),
      // a turn g and a slide h in SE(2)-like groups: gh and hg land apart
      ...(ord.includes('se2') ? [fr({ t: 0, x: 3.0, y: -2.3 }, 'fixed', 'e', 0.5), fr({ t: PI / 2, x: 3.0, y: -0.9 }, 'truth', 'gh', 0.5), fr({ t: PI / 2, x: 4.4, y: -2.3 }, 'truth', 'hg', 0.5)] : [])];
  },
  hints: ({ ord }) => {
    const bad = ord.findIndex((k) => !gkAbelian(k));
    return [
      [box([0, 1.2], 4.6, 2.2)],
      [note([0, -1.4], 'needs gx = xg', 16)],
      [note([0, -2.0], 'all pairs commute', 15)],
      [note([0, -2.6], `${abLetter(bad)}: try two orders`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ord }) => p.some((j) => ord[j] === 'se2' || ord[j] === 'so3'), hint: () => [note([0, 2.65], 'turn orders matter here', 15)] },
    { test: (p, { ord }) => p.some((j) => ord[j] === 'gl2' || ord[j] === 'upper'), hint: () => [note([0, 2.65], 'matrices need not commute', 15)] },
    { test: (p, { ord }) => ord.some((k, j) => gkAbelian(k) && k !== 'so2' && !p.includes(j)), hint: () => [note([0, 2.65], 'you missed a commuting group', 15)] },
  ],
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
// A two-number slice of 2 × 2 matrices: which parameter pairs keep det ≠ 0 (the slice of GL(2) is open).
type RG = 'noAxes' | 'noOrigin' | 'noDiag' | 'noHyp' | 'q1' | 'noA' | 'all';
interface GS { name: string; rows: (number | string)[][]; ax: [string, string]; det: string; nz: string; truth: RG; zero: V2; P: V2 }
const GL_SLICES: GS[] = [
  { name: 'diag', rows: [['a', 0], [0, 'd']], ax: ['a', 'd'], det: 'det = ad', nz: 'ad ≠ 0', truth: 'noAxes', zero: [1.5, 0], P: [1.5, 1.2] },
  { name: 'upper', rows: [['a', 1], [0, 'd']], ax: ['a', 'd'], det: 'det = ad', nz: 'ad ≠ 0', truth: 'noAxes', zero: [0, 1.2], P: [-1.4, 1.2] },
  { name: 'sym', rows: [['a', 'b'], ['b', 'a']], ax: ['a', 'b'], det: 'det = a² − b²', nz: 'a² ≠ b²', truth: 'noDiag', zero: [1, 1], P: [1.6, 0.6] },
  { name: 'rot', rows: [['a', 'b'], ['−b', 'a']], ax: ['a', 'b'], det: 'det = a² + b²', nz: '(a, b) ≠ 0', truth: 'noOrigin', zero: [0, 0], P: [0.9, 1.2] },
  { name: 'hyp', rows: [[1, 'b'], ['c', 1]], ax: ['b', 'c'], det: 'det = 1 − bc', nz: 'bc ≠ 1', truth: 'noHyp', zero: [1, 1], P: [1.5, 1.2] },
];
/** A thin strip around a path (a cut-out). */
function strip(pts: V2[], w: number): V2[] {
  const nrm = (k: number): V2 => { const a = pts[Math.max(0, k - 1)]!, b = pts[Math.min(pts.length - 1, k + 1)]!; return unit2([a[1] - b[1], b[0] - a[0]]); };
  return [...pts.map((p, k) => c2(add2(p, mul2(nrm(k), w)))), ...pts.map((p, k) => c2(add2(p, mul2(nrm(k), -w)))).reverse()];
}
/** The set (parameter units × sc, centred at o, half-size L) drawn as filled pieces with gaps where it is cut. */
function regionEls(k: RG, o: V2, L: number, sc: number, role: Role, g = 0.12): El2[] {
  const R = (x0: number, y0: number, x1: number, y1: number) => rect(o[0] + x0, o[1] + y0, o[0] + x1, o[1] + y1, role);
  const P = (pts: V2[]): El2 => poly(pts.map((p) => c2(add2(o, p))), role, 1.5, false, true, true);
  const box4 = rectP(-L, -L, L, L).map((p) => c2(add2(o, p)));
  switch (k) {
    case 'noAxes': return [R(g, g, L, L), R(-L, g, -g, L), R(-L, -L, -g, -g), R(g, -L, L, -g)];
    case 'noOrigin': return [{ k: 'polyline', pts: box4, closed: true, fill: true, role, width: 1.5, holes: [xs(0, 2 * PI, 16).map((t) => c2(add2(o, mul2(u2(t), 0.2))))] }];
    case 'noDiag': { const h = 1.4 * g; return [P([[h, 0], [L, L - h], [L, -L + h]]), P([[0, h], [L - h, L], [-L + h, L]]), P([[-h, 0], [-L, L - h], [-L, -L + h]]), P([[0, -h], [L - h, -L], [-L + h, -L]])]; }
    case 'noHyp': {
      const lo = sc / L, br = (s: number) => xs(lo, L / sc, 30).map((b): V2 => c2(add2(o, [s * b * sc, s * sc / b])));
      return [{ k: 'polyline', pts: box4, closed: true, fill: true, role, width: 1.5, holes: [strip(br(1), g / 2), strip(br(-1), g / 2)] }];
    }
    case 'q1': return [R(g, g, L, L)];
    case 'noA': return [R(-L, g, L, L), R(-L, -L, L, -g)];
    case 'all': return [R(-L, -L, L, L)];
  }
}
function regionCard(k: RG, ax: [string, string]): Scene2 {
  return card([-2.6, -1.9, 2.6, 1.9], ...regionEls(k, [0, 0], 1.6, 0.8, 'accent'),
    seg([-1.9, 0], [1.9, 0], 'fixed', 1.2), seg([0, -1.8], [0, 1.8], 'fixed', 1.2), txt([2.15, 0], ax[0], 14, 'fixed'), txt([0.25, 1.75], ax[1], 14, 'fixed'));
}
const GL_O: V2 = [-1.8, 0];
const glAt = (p: V2): V2 => c2(add2(GL_O, p));
P.push(defineProbe<{ si: number; ord: RG[] }, number>({
  id: 'lie.gl-n/diagonal-region', concept: 'lie.gl-n', pattern: 'pick-picture', prompt: 'Which points keep the matrix invertible?', difficulty: 2,
  generate: (r) => { const si = r.int(0, GL_SLICES.length - 1), t = GL_SLICES[si]!.truth;
    const pool = (['noAxes', 'noOrigin', 'noDiag', 'noHyp', 'q1', 'noA', 'all'] as RG[]).filter((k) => k !== t);
    return { si, ord: r.shuffle([t, ...r.shuffle(pool).slice(0, 3)]) }; },
  scene: ({ si }) => { const S = GL_SLICES[si]!; return scene2([-5.5, -3.5, 5.5, 3.5],
    seg([-4.6, 0], [1.0, 0], 'fixed', 1.5), seg([-1.8, -3], [-1.8, 3], 'fixed', 1.5), txt([1.3, 0], S.ax[0], 16, 'fixed'), txt([-1.5, 3.1], S.ax[1], 16, 'fixed'),
    pt(glAt(S.P), 'given', 'P', 6),
    txt([3.4, 2.6], 'GL(2):', 18), txt([3.4, 1.8], 'det ≠ 0', 22, 'accent'),
    mat([2.5, 0.9], S.rows, 'given', 34)); },
  widget: ({ si, ord }) => ({ k: 'choice', options: ord.map((k) => regionCard(k, GL_SLICES[si]!.ax)) }),
  truth: ({ si, ord }) => ord.indexOf(GL_SLICES[si]!.truth),
  reveal: ({ si }) => { const S = GL_SLICES[si]!; return [...regionEls(S.truth, GL_O, 2.6, 1, 'truth', 0.1),
    circ(glAt(S.P), 0.35, 'truth', 2.5), txt(glAt(add2(S.P, [0, 0.6])), 'open', 14, 'truth'), truthText([3.4, -2.9], S.nz, 20)]; },
  hints: ({ si }) => { const S = GL_SLICES[si]!; return [
    [box([3.4, 1.8], 2.4, 0.8), ring(glAt(S.P), 0.4)],
    [note([3.4, -1.6], S.det, 18)],
    [mark(glAt(S.zero)), note(glAt(add2(S.zero, [0.2, -0.5])), 'det = 0', 14)],
    [...glZero(S.name), note([3.4, -2.3], 'remove det = 0', 14)],
  ]; },
  misconceptions: [
    { test: (p, { si, ord }) => ord[p] === 'noAxes' && GL_SLICES[si]!.truth !== 'noAxes', hint: ({ si }) => [note([3.4, -2.3], `${GL_SLICES[si]!.det}, not ad`, 15)] },
    { test: (p, { si, ord }) => ord[p] === 'all', hint: () => [note([3.4, -2.3], 'some points give det 0', 15)] },
    { test: (p, { si, ord }) => ord[p] === 'noOrigin' && GL_SLICES[si]!.truth !== 'noOrigin', hint: ({ si }) => [note(glAt(GL_SLICES[si]!.zero), 'det = 0 here too', 15)] },
  ],
}));
/** The det = 0 set of each slice, drawn as dashed hint lines on the main plane. */
function glZero(name: string): El2[] {
  const L = 2.6, D = (a: V2, b: V2) => seg(glAt(a), glAt(b), 'hint', 3, true);
  if (name === 'diag' || name === 'upper') return [D([-L, 0], [L, 0]), D([0, -2.9], [0, 2.9])];
  if (name === 'sym') return [D([-L, -L], [L, L]), D([-L, L], [L, -L])];
  if (name === 'rot') return [mark(glAt([0, 0]))];
  return [1, -1].map((sg) => poly(xs(1 / L, L, 40).map((b): V2 => glAt([sg * b, sg / b])), 'hint', 3, true));
}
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
    [mat([-0.6, 1.2 + 0.25 * k], starM(k), 'hint', 34)],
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
/** SO(n) cells: 'rules' marks the entries RRᵀ = I pins down (diagonal and below, symmetric), 'up' the free ones above. */
const soCells = (k: number, m: 'rules' | 'up') => Array.from({ length: k }, (_, i) => Array.from({ length: k }, (_, j) => (m === 'rules' ? (j <= i ? '=' : '·') : (j > i ? '∗' : ''))));
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.so-n/dimension', concept: 'lie.so-n', pattern: 'count', prompt: 'How many dimensions does SO(n) have?', difficulty: 2,
  promptFor: ({ k }) => `How many dimensions does SO(${k}) have?`,
  generate: (r) => ({ k: r.pick([2, 3, 4, 5]) }),
  scene: ({ k }) => scene2([-5.5, -3.6, 5.5, 3.6],
    txt([-3.4, 2.6], `SO(${k})`, 26), txt([-3.4, 1.6], 'RR^T = I', 18, 'accent'), txt([-3.4, 0.8], 'det R = 1', 16, 'accent'),
    mat([-0.9, 1.0 + 0.3 * k], starM(k, '·'), 'given', 30)),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ k }) => (k * (k - 1)) / 2,
  reveal: ({ k }) => [mat([3.4, 1.0 + 0.3 * k], soCells(k, 'up'), 'truth', 30), truthText([-3.4, -2.6], `${k}·${k - 1}/2 = ${(k * (k - 1)) / 2}`, 22)],
  hints: ({ k }) => { const top = 1.0 + 0.3 * k, below = top - 0.3 * k - 0.55, c: V2 = [3.0, -2.0], tip = (j: number) => c2(add2(c, mul2(u2(PI / 2 + (2 * PI * j) / k), 0.95))); return [
    [box([-3.4, 1.2], 2.8, 1.5)],
    [mat([1.5, top], soCells(k, 'rules'), 'hint', 30), note([1.5 + 0.12 * k, below], 'RRᵀ = I: rules', 14), note([-3.4, -0.2], 'n² minus rules', 15)],
    [mat([3.4, top], soCells(k, 'up'), 'hint', 30), note([3.4 + 0.12 * k, below - 0.5], 'free entries', 14)],
    [...Array.from({ length: k }, (_, j) => pt(tip(j), 'hint', `x${'₁₂₃₄₅'[j]}`, 6)),
      ...Array.from({ length: k }, (_, i) => Array.from({ length: k }, (_, j) => (i < j ? seg(tip(i), tip(j), 'hint', 2, true) : null))).flat().filter((e): e is El2 => !!e),
      note([0.6, -2.0], 'turn per pair', 14)],
  ]; },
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
    txt([-3, 2.3], 'RR^T = I', 24, 'accent'), txt([-3, 1.2], 'det R = +1', 22, 'accent'),
    fr({ t: 0, x: 2.6, y: 0.7 }, 'fixed', undefined, 1.0), txt([3.2, 2.4], 'columns = new axes', 14, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => m2Card(SO2_POOL[k]!.m)) }),
  truth: ({ ids }) => ids.map((k, j) => (SO2_POOL[k]!.ok ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ids }) => ids.flatMap((k, j): El2[] => {
    const M = SO2_POOL[k]!.m, ok = SO2_POOL[k]!.ok, c: V2 = [-3.75 + 2.5 * j, -1.35], r0 = 0.75;
    return [circ(c, r0, ok ? 'truth' : 'fixed', ok ? 2.5 : 1.5, !ok),
      arr(c, c2(add2(c, [M[0]![0]! * r0, M[1]![0]! * r0])), 'x', undefined, 2.5), arr(c, c2(add2(c, [M[0]![1]! * r0, M[1]![1]! * r0])), 'y', undefined, 2.5),
      truthText([c[0], -2.65], `${String.fromCharCode(65 + j)}${ok ? '✓' : '✗'}`, 18)];
  }),
  hints: () => [
    [box([-3, 1.75], 3.8, 2.1)],
    [note([0.2, 2.5], 'unit, ⟂ columns', 15)],
    [note([0.2, 1.8], 'no flip: det +1', 15)],
    [fr({ t: 0, x: -0.2, y: 0.6 }, 'hint', undefined, 0.6), arr([-0.2, 0.6], [-0.2, 0.0], 'hint'), note([0.8, 0.3], 'flip ✗', 14)],
  ],
  misconceptions: [{ test: (p, { ids }) => p.some((j) => SO2_POOL[ids[j]!]!.name === 'stretch'), hint: () => [note([-3, 0.3], 'det 1 but not unit', 15)] }],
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
    { test: (p, i) => matErr(p, mul(gBC(i), gAB(i))) < 0.4 && matErr(p, mul(gAB(i), gBC(i))) > 0.4, hint: () => [note3([0, 0, 2.2], 'g_ab first, then g_bc')] },
    { test: (p, i) => norm(v3(transOf(p)).map((x, k) => x - i.p1[k]! - i.p2[k]!)) < 0.25 && matErr(p, mul(gAB(i), gBC(i))) > 0.4, hint: () => [note3([0, 0, 2.2], 'turn p_bc by R_ab')] },
  ],
}));
const seRows = (k: number): string[][] => [...Array.from({ length: k }, () => [...Array.from({ length: k }, () => 'r'), 'p']), [...Array.from({ length: k }, () => '0'), '1']];
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.se3-lie-group/dimension', concept: 'lie.se3-lie-group', pattern: 'count', prompt: 'How many dimensions does SE(n) have?', difficulty: 2,
  promptFor: ({ k }) => `How many dimensions does SE(${k}) have?`,
  generate: (r) => ({ k: r.pick([1, 2, 3, 4]) }),
  scene: ({ k }) => {
    const rows = seRows(k);
    return scene2([-5, -3.4, 5, 3.4], txt([-3.2, 2.5], `SE(${k})`, 26), txt([-3.2, 1.5], 'x ↦ Rx + p', 18, 'accent'),
      mat([-0.4, 1.0 + 0.3 * k], rows, 'given', 34), txt([3.8, 0.3], `in GL(${k + 1})`, 15, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ k }) => (k * (k - 1)) / 2 + k,
  reveal: ({ k }) => [truthText([-3.2, -2.4], `${(k * (k - 1)) / 2} + ${k} = ${(k * (k - 1)) / 2 + k}`, 24)],
  hints: ({ k }) => [
    [mat([-0.4, 1.0 + 0.3 * k], seRows(k), 'hint', 34)],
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
// On SE(2) a left-invariant field obeys X(gh) = T_hL_g X(h): carrying the pose h to gh by L_g turns its arrow by g's
// angle (only g's: h's own turn is already in X(h)).
interface LI { g: Pose2; h: Pose2; X: V2 }
const liGH = ({ g, h }: LI) => cmp(g, h);
const liTip = (i: LI) => c2(add2(org(liGH(i)), rot2v(i.X, i.g.t)));
P.push(defineProbe<LI, V2>({
  id: 'lie.left-invariant-field/arrow-at-g', concept: 'lie.left-invariant-field', pattern: 'place-vector', prompt: 'Draw the field’s arrow at gh.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 180, 135, -45]), r.int(-3, 3), r.int(-2, 2)), h: pose(r.pick([90, -90, 45, 135]), r.int(-4, 4), r.int(-3, 3)),
    X: r.pick([[1.5, 0], [1, 1], [0, 1.5], [-1, 1], [1.5, -0.5]] as V2[]) }),
  (i) => { const gh = liGH(i), t = liTip(i), hT = add2(org(i.h), i.X);
    return inView(gh, 0.8) && inView(i.h, 0.8) && Math.abs(t[0]) < 5.8 && Math.abs(t[1]) < 4 && Math.abs(hT[0]) < 5.8 && Math.abs(hT[1]) < 4
      && dist2(org(gh), org(i.h)) > 2.5 && dist2(org(i.g), org(i.h)) > 1.8 && dist2(org(i.g), org(gh)) > 1.8 && len2(org(i.g)) > 1.5 && len2(org(i.h)) > 1.5 && len2(org(gh)) > 1.5
      && dist2(t, add2(org(gh), i.X)) > 1 && dist2(t, add2(org(gh), rot2v(i.X, i.g.t + i.h.t))) > 1; }),
  scene: (i) => { const gh = liGH(i); return scene2(VIEW_SE2, grid(2),
    fr({ t: 0, x: 0, y: 0 }, 'fixed', 'e', 0.7), fr(i.g, 'fixed', 'g', 0.8),
    fr(i.h, 'given', 'h', 0.8), arr(org(i.h), c2(add2(org(i.h), i.X)), 'accent', 'X(h)', 3),
    seg(org(i.h), org(gh), 'fixed', 1.2, true), fr(gh, 'given', 'gh', 0.8)); },
  widget: (i) => ({ k: 'vector', from: org(liGH(i)), start: c2(add2(org(liGH(i)), [0.5, 0.5])), snap: 0.25 }),
  truth: liTip,
  tolerance: 0.3,
  reveal: (i) => { const gh = liGH(i), a0 = Math.atan2(i.X[1], i.X[0]);
    return [truthArrow(org(gh), liTip(i), 'X(gh)'), { k: 'arrow', from: org(gh), to: c2(add2(org(gh), i.X)), role: 'truth', width: 1.2 },
      arcR(org(gh), len2(i.X), Math.min(a0, a0 + i.g.t), Math.max(a0, a0 + i.g.t), 'truth', true)]; },
  hints: (i) => { const gh = liGH(i), a0 = Math.atan2(i.X[1], i.X[0]); return [
    [ring(c2(add2(org(i.h), mul2(i.X, 0.5))), 0.5 + 0.3 * len2(i.X))],
    [note(add2(org(gh), [0, 1.3]), 'turn by g only', 14), ...spin(org(i.g), i.g.t, 'hint', 0.45)],
    [{ k: 'arrow', from: org(gh), to: c2(add2(org(gh), i.X)), role: 'hint', width: 1.5 }, note(c2(add2(org(gh), mul2(i.X, 1.25))), 'copy of X(h)', 13)],
    [arcR(org(gh), len2(i.X), Math.min(a0, a0 + i.g.t), Math.max(a0, a0 + i.g.t), 'hint', true)],
  ]; },
  misconceptions: [
    { test: (p, i) => dist2(p, add2(org(liGH(i)), i.X)) < 0.3, hint: (i) => [note(add2(org(liGH(i)), [0, -1.3]), 'turn it by g', 15)] },
    { test: (p, i) => dist2(p, add2(org(liGH(i)), rot2v(i.X, i.g.t + i.h.t))) < 0.3, hint: (i) => [note(add2(org(liGH(i)), [0, -1.3]), 'only g’s turn', 15)] },
  ],
}));
// The circle group: a left-invariant field is ξ carried round by every turn, so all arrows are tangent, the same size,
// and turn the same way as ξ. ξ's sense and size vary per seed, so the right card changes.
type CF = 'const' | 'len' | 'rev' | 'grow' | 'radial' | 'flip';
function circleFieldCard(k: CF, s: number, L: number): Scene2 {
  const R = 1.1, c: V2 = [0, 0], els: El2[] = [circ(c, R, 'given', 2)], len = (x: number) => 0.75 * x, other = L === 1 ? 0.6 : 1;
  for (let j = 0; j < 6; j++) {
    const t = (j * PI) / 3 + 0.3, p = add2(c, mul2(u2(t), R)), tg = mul2(u2(t + PI / 2), s);
    let d: V2 = mul2(tg, len(L));
    if (k === 'len') d = mul2(tg, len(other));
    if (k === 'rev') d = mul2(tg, -len(L));
    if (k === 'grow') d = mul2(tg, 0.15 + 0.7 * (j / 5));
    if (k === 'radial') d = mul2(u2(t), len(L));
    if (k === 'flip') d = mul2(tg, j < 3 ? len(L) : -len(L));
    els.push(arr(c2(p), c2(add2(p, d)), 'accent', undefined, 2.5));
  }
  return card([-1.9, -1.9, 1.9, 1.9], ...els);
}
interface CFI { ord: CF[]; s: number; L: number }
P.push(defineProbe<CFI, number>({
  id: 'lie.left-invariant-field/circle-field', concept: 'lie.left-invariant-field', pattern: 'pick-picture', prompt: 'Which field is unchanged by every turn?', difficulty: 2,
  generate: (r) => ({ s: r.sign(), L: r.pick([0.6, 1]), ord: r.shuffle(['const', ...r.shuffle(['len', 'rev', 'grow', 'radial', 'flip'] as CF[]).slice(0, 3)] as CF[]) }),
  scene: ({ s, L }) => scene2([-5, -3.2, 5, 3.2],
    circ([0, 0], 2.2, 'given', 2.5), pt([2.2, 0], 'fixed', 'e', 5), arr([2.2, 0], [2.2, s * 1.5 * L], 'accent', 'ξ', 3),
    ...spin([0, 0], 1, 'fixed', 0.7, 'L_g turns'), txt([-3.8, 2.6], 'circle group', 16, 'fixed')),
  widget: ({ ord, s, L }) => ({ k: 'choice', tall: true, options: ord.map((k) => circleFieldCard(k, s, L)) }),
  truth: ({ ord }) => ord.indexOf('const'),
  reveal: ({ s, L }) => [...[1, 2, 3, 4, 5, 6, 7].map((j) => { const p = mul2(u2((j * PI) / 4), 2.2); return arr(c2(p), c2(add2(p, mul2(u2((j * PI) / 4 + PI / 2), s * 1.5 * L))), 'truth', undefined, 2); }),
    truthText([3.6, -2.6], 'ξ carried round', 15)],
  hints: ({ s, L }) => [
    [ring([2.2, s * 0.75 * L], 0.3 + 0.45 * L)],
    [arcR([0, 0], 2.9, 0.35, 1.0, 'hint'), arr(c2(mul2(u2(0.95), 2.9)), c2(mul2(u2(1.1), 2.9)), 'hint', 'turn by g', 2.5)],
    [arr(c2(mul2(u2(PI / 2), 2.2)), c2(add2(mul2(u2(PI / 2), 2.2), [-s * 1.5 * L, 0])), 'hint')],
    [note([0, -2.8], 'same size, way', 14)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'radial', hint: () => [note([0, -2.8], 'arrows must stay tangent', 15)] },
    { test: (p, { ord }) => ord[p] === 'len', hint: () => [note([0, -2.8], 'same length as ξ', 15)] },
    { test: (p, { ord }) => ord[p] === 'rev', hint: () => [note([0, -2.8], 'which way does ξ point?', 15)] },
  ],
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
  reveal: ({ gi }) => [...fiBasis(FI_G[gi]!.name, FI_C, 0, 1.1, 'truth'), truthText([2.6, -2.4], `dim T_e G = ${FI_G[gi]!.d}`, 22)],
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
// 𝔤 = T_eG: one direction per independent motion at e (a line, a plane, a 3-space …).
type AL = 'point' | 'line' | 'plane' | 'space';
type AG = 'SO(2)' | 'R^2' | 'torus' | 'SE(2)' | 'SO(3)';
const AG_DIM: Record<AG, number> = { 'SO(2)': 1, 'R^2': 2, torus: 2, 'SE(2)': 3, 'SO(3)': 3 };
const AL_OF = (d: number): AL => (['point', 'line', 'plane', 'space'] as AL[])[d]!;
function algCard(k: AL): Scene2 {
  const V: Box4 = [-2.2, -1.5, 2.2, 1.5];
  switch (k) {
    case 'point': return card(V, pt([0, 0], 'given', '0', 8));
    case 'line': return card(V, seg([-1.8, 0], [1.8, 0], 'given', 3), pt([0, 0], 'fixed', '0', 5));
    case 'plane': return card(V, poly([[-1.7, -0.9], [0.9, -0.9], [1.7, 0.9], [-0.9, 0.9]], 'fixed', 1.5, false, true, true), pt([0, 0], 'given', '0', 5));
    case 'space': { const f: V2[] = rectP(-1.3, -1.2, 0.5, 0.6), o: V2 = [0.7, 0.5], bk = f.map((p) => add2(p, o));
      return card(V, poly(f, 'fixed', 1.5, false, true, true), poly(bk, 'fixed', 1.2, true, true), ...f.map((p, j) => seg(p, bk[j]!, 'fixed', 1.2)), pt([-0.4, -0.3], 'given', '0', 5)); }
  }
}
const AG_C: V2 = [-2.4, -0.2];
const agE = (g: AG): V2 => (g === 'SO(2)' ? add2(AG_C, [1.6, 0]) : g === 'torus' ? add2(AG_C, [1.35, 0]) : AG_C);
function agDraw(g: AG): El2[] {
  const o = AG_C, e = agE(g);
  switch (g) {
    case 'SO(2)': return [circ(o, 1.6, 'given', 2.5), pt(e, 'accent', 'e', 6)];
    case 'R^2': return [rect(-4.8, -2.6, 0, 2.2, 'fixed', true, 1), pt(e, 'accent', 'e = 0', 6)];
    case 'torus': return [circ(o, 1.9, 'given', 2.5), circ(o, 0.8, 'given', 2.5), circ(o, 1.35, 'fixed', 1, true), pt(e, 'accent', 'e', 6), txt([o[0], -2.6], 'top view', 13, 'fixed')];
    case 'SE(2)': return [fr({ t: 0, x: o[0], y: o[1] }, 'given', 'e', 0.8), fr({ t: 0.8, x: o[0] - 1.6, y: o[1] + 1.4 }, 'fixed', undefined, 0.6), fr({ t: -1.2, x: o[0] + 0.9, y: o[1] - 1.7 }, 'fixed', undefined, 0.6)];
    case 'SO(3)': return [...so3Ball(o, 1.9), pt(o, 'accent', 'e', 6)];
  }
}
/** One drawing per independent direction at e. */
function agBasis(g: AG, role: Role): El2[][] {
  const o = AG_C, e = agE(g);
  switch (g) {
    case 'SO(2)': return [[arr(e, add2(e, [0, 1.1]), role, undefined, 3)]];
    case 'R^2': return [[arr(o, add2(o, [1.2, 0]), role, undefined, 3)], [arr(o, add2(o, [0, 1.2]), role, undefined, 3)]];
    case 'torus': return [[arr(e, add2(e, [0, 1.0]), role, undefined, 3)], [arr(e, add2(e, [0.75, 0]), role, undefined, 3)]];
    case 'SE(2)': return [[arr(o, add2(o, [1.2, 0]), role, undefined, 3)], [arr(o, add2(o, [0, 1.2]), role, undefined, 3)], spin(o, 1, role, 0.45)];
    case 'SO(3)': return ([[1, 0, 0], [0, 1, 0], [0, 0, 1]] as V3[]).map((d) => { const t = c2(add2(o, mul2(P3v(d), 1.2))); return [arr(o, t, role, undefined, 3), ...spin(t, 1, role, 0.2)]; });
  }
}
const AG_NAME: Record<AG, string> = { 'SO(2)': 'SO(2)', 'R^2': 'R² with +', torus: 'circle × circle', 'SE(2)': 'SE(2)', 'SO(3)': 'SO(3)' };
P.push(defineProbe<{ g: AG; ord: AL[] }, number>({
  id: 'lie.lie-algebra-of-group/circle-algebra', concept: 'lie.lie-algebra-of-group', pattern: 'pick-picture', prompt: 'Which is the Lie algebra of this group?', difficulty: 2,
  generate: (r) => ({ g: r.pick(['SO(2)', 'R^2', 'torus', 'SE(2)', 'SO(3)'] as AG[]), ord: order(r, ['point', 'line', 'plane', 'space'] as AL[]) }),
  scene: ({ g }) => scene2([-5, -3, 5, 3], ...agDraw(g), txt([2.9, 2.3], `G = ${AG_NAME[g]}`, 18), txt([2.9, 1.5], '𝔤 = T_e G', 18, 'accent')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(algCard) }),
  truth: ({ g, ord }) => ord.indexOf(AL_OF(AG_DIM[g])),
  reveal: ({ g }) => [...agBasis(g, 'truth').flat(), truthText([2.9, -2.3], `dim 𝔤 = ${AG_DIM[g]}`, 18)],
  hints: ({ g }) => [
    [ring(agE(g), 0.5)],
    [note([2.9, 0.6], 'arrows at e', 16)],
    [note([2.9, -0.1], 'count directions', 16), ...agBasis(g, 'hint')[0]!],
    [...agBasis(g, 'hint').flat(), note([2.9, -0.8], 'one per motion', 15)],
  ],
  misconceptions: [
    { test: (p, { g, ord }) => ord[p] === 'point', hint: () => [note([2.9, -1.5], 'e can move', 15)] },
    { test: (p, { g, ord }) => (g === 'SE(2)' || g === 'SO(3)') && ord[p] === 'plane', hint: ({ g }) => [note([2.9, -1.5], g === 'SE(2)' ? 'turning counts too' : 'three axes to spin', 15)] },
  ],
}));

// The bracket read from a loop: ξ, η, −ξ, −η of the two flows. Turns of a circle commute (the loop closes, [ξ, η] = 0);
// on SE(2) a slide and a spin do not, and the gap points along [ξ, η] = −ω × v.
interface AB { g: 'SO(2)' | 'SE(2)'; a: number; b: number; v: V2; w: 1 | -1; ord: string[] }
const abGap = ({ v, w }: AB): V2 => [w * v[1], -w * v[0]];      // [ξ, η] for ξ = slide v, η = spin w: −(w ẑ × v)
/** The SE(2) loop from e drawn at o: slide L along v, turn φ, slide back along the turned axis, turn back. */
const AB_O: V2 = [-0.4, -0.2], AB_L = 2.6, AB_PHI = 50 * DEG;
function abLoop({ v, w }: AB): Pose2[] {
  const p0: Pose2 = { t: 0, x: AB_O[0], y: AB_O[1] }, sl = (k: number): Pose2 => ({ t: 0, x: k * AB_L * v[0], y: k * AB_L * v[1] }), tn = (k: number): Pose2 => ({ t: k * w * AB_PHI, x: 0, y: 0 });
  const p1 = cmp(p0, sl(1)), p2 = cmp(p1, tn(1)), p3 = cmp(p2, sl(-1)), p4 = cmp(p3, tn(-1));
  return [p0, p1, p2, p3, p4];
}
function abCard(k: string, d: V2): Scene2 {
  const V: Box4 = [-2.2, -1.5, 2.2, 1.5];
  if (k === '0') return card(V, pt([0, 0], 'given', undefined, 7), txt([0, 0.7], '0', 26));
  if (k === 'spin') return card(V, ...spin([0, 0], 1, 'accent', 0.8));
  const u = k === 'gap' ? d : mul2(d, -1);
  return card(V, arr(c2(mul2(u, -1.1)), c2(mul2(u, 1.1)), 'accent', undefined, 3));
}
P.push(defineProbe<AB, number>({
  id: 'lie.lie-algebra-of-group/abelian-bracket', concept: 'lie.lie-algebra-of-group', pattern: 'pick-picture', prompt: 'Read the bracket from the loop.', difficulty: 2,
  generate: (r) => ({ g: r.pick(['SO(2)', 'SE(2)'] as const), a: r.pick([40, 60]), b: r.pick([50, 70]), v: r.pick([[1, 0], [0, 1], [-1, 0]] as V2[]), w: r.pick([1, -1] as const), ord: order(r, ['0', 'gap', 'back', 'spin']) }),
  scene: (i) => {
    if (i.g === 'SE(2)') {
      const [p0, p1, p2, p3, p4] = abLoop(i) as [Pose2, Pose2, Pose2, Pose2, Pose2];
      return scene2([-5, -3.6, 5, 3.6], fr(p0, 'given', 'e', 0.7), arr(org(p0), org(p1), 'accent', 'ξ', 3), fr(p2, 'fixed', undefined, 0.6), ...spin(org(p1), i.w, 'accent', 0.4, 'η'),
        arr(org(p2), org(p3), 'fixed', '−ξ', 2.5), ...spin(org(p3), -i.w, 'fixed', 0.35), fr(p4, 'given', 'end', 0.7),
        txt([-3.9, 3.1], 'SE(2)', 18, 'fixed'), txt([-3.9, 2.4], 'ξ = slide', 15, 'accent'), txt([-3.9, 1.8], 'η = spin', 15, 'accent'));
    }
    const { a, b } = i, R = 2.2, at = (d: number): V2 => c2(mul2(u2(d * DEG), R));
    const leg = (r0: number, d0: number, d1: number, role: Role, label: string): El2[] => [arcR([0, 0], r0, d0 * DEG, (d1 - 5) * DEG, role, role === 'fixed'),
      arr(c2(mul2(u2((d1 - 6) * DEG), r0)), c2(mul2(u2(d1 * DEG), r0)), role, undefined, 2.5), txt(c2(mul2(u2(((d0 + d1) / 2) * DEG), r0 + 0.35)), label, 15, role)];
    return scene2([-5, -3.6, 5, 3.6], circ([0, 0], R, 'given', 2), pt(at(0), 'fixed', 'e', 6), pt(at(a + b), 'given', undefined, 6),
      ...leg(1.6, 0, a, 'accent', 'ξ'), ...leg(1.6, a, a + b, 'accent', 'η'),
      ...leg(2.7, 0, b, 'fixed', 'η'), ...leg(2.7, b, a + b, 'fixed', 'ξ'),
      txt([-3.8, 3.0], 'SO(2)', 18, 'fixed'), txt([3.4, -2.4], 'ξ then η', 15, 'accent'), txt([3.4, -3.0], 'η then ξ', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => abCard(k, i.g === 'SE(2)' ? abGap(i) : [0.6, 0.8])) }),
  truth: (i) => i.ord.indexOf(i.g === 'SE(2)' ? 'gap' : '0'),
  reveal: (i) => {
    if (i.g === 'SO(2)') return [truthText([0, 0], '[ξ, η] = 0', 24)];
    const L = abLoop(i);
    return [truthArrow(org(L[0]!), org(L[4]!), 'gap ≈ ε²[ξ, η]'), truthText([3.3, 3.1], '[ξ, η] ≠ 0', 20)];
  },
  hints: (i) => {
    if (i.g === 'SO(2)') return [
      [ring(c2(mul2(u2(((i.a + i.b) * DEG)), 2.2)), 0.5)],
      [note([0, 0.5], 'ξη = ηξ here', 16)],
      [note([0, -0.3], 'loop closes', 16)],
      [note([0, -1.0], 'ξη − ηξ', 16)],
    ];
    const L = abLoop(i);
    return [
      [ring(org(L[0]!), 0.5), ring(org(L[4]!), 0.5)],
      [note([3.3, -2.5], 'does it close?', 15)],
      [note([3.3, -3.1], 'gap: e → end', 15)],
      [seg(org(L[0]!), org(L[4]!), 'hint', 2.5, true), mark(org(L[4]!))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.g === 'SE(2)' && i.ord[p] === '0', hint: () => [note([3.3, 2.4], 'the loop misses e', 15)] },
    { test: (p, i) => i.g === 'SE(2)' && i.ord[p] === 'back', hint: () => [note([3.3, 2.4], 'from e to the end', 15)] },
    { test: (p, i) => i.g === 'SO(2)' && i.ord[p] !== '0', hint: () => [note([0, -1.7], 'turns commute here', 15)] },
  ],
}));

// Loop of the left-invariant flows started at e (or at a pose g): slide, turn, slide back along the TURNED axis,
// turn back. The end misses the start by about ε²[ξ, η]; from g the same loop's gap is the e-gap carried by g.
interface LE { L: number; ax: Ax; phi: number; at: 'e' | 'g'; g: Pose2 }
function leLoop({ L, ax, phi }: LE, from: Pose2): Pose2[] {
  const v: V2 = ax === 'x' ? [L, 0] : [0, L], p1 = cmp(from, { t: 0, x: v[0], y: v[1] }), p2 = cmp(p1, { t: phi * DEG, x: 0, y: 0 });
  const p3 = cmp(p2, { t: 0, x: -v[0], y: -v[1] }), p4 = cmp(p3, { t: -phi * DEG, x: 0, y: 0 });
  return [from, p1, p2, p3, p4];
}
const E0: Pose2 = { t: 0, x: 0, y: 0 };
const leEnd = (i: LE): V2 => org(leLoop(i, i.at === 'e' ? E0 : i.g)[4]!);
P.push(defineProbe<LE, V2>({
  id: 'lie.lie-algebra-of-group/loop-at-e', concept: 'lie.lie-algebra-of-group', pattern: 'place-point', prompt: 'Where does the loop end?', difficulty: 3,
  promptFor: ({ at }) => (at === 'e' ? 'Slide, turn, slide back, turn back: where?' : 'Same loop from g: where does it end?'),
  generate: (r) => tryGen(r, () => ({ L: r.pick([2, 2.5, 3]), ax: r.pick(['x', 'y'] as Ax[]), phi: r.pick([90, -90, 60, -60]), at: r.pick(['e', 'g'] as const),
    g: pose(r.pick([90, -90, 180]), r.pick([-4, -3, 3, 4]), r.int(-2, 2)) }),
  (i) => { const E = leLoop(i, E0), G = leLoop(i, i.g), gapE = org(E[4]!), end = leEnd(i);
    return E.every((p) => inView(p, 0.8)) && (i.at === 'e' || (G.every((p) => inView(p, 0.8)) && dist2(org(i.g), [0, 0]) > 3.5
      && dist2(end, add2(org(i.g), gapE)) > 1 && G.every((p) => E.every((q) => dist2(org(p), org(q)) > 0.8)))) && dist2(end, [-5.5, -3.5]) > 1.5; }),
  scene: (i) => {
    const E = leLoop(i, E0);
    if (i.at === 'e') { const [p0, p1, p2] = E as [Pose2, Pose2, Pose2];
      return scene2(VIEW_SE2, grid(2), fr(p0, 'given', 'e', 0.8), arr(org(p0), org(p1), 'accent', undefined, 3), txt(c2(add2(mul2(add2(org(p0), org(p1)), 0.5), i.ax === 'x' ? [0, -0.45] : [-0.7, 0])), 'slide ξ', 15, 'accent'),
        ...spin(org(p1), i.phi, 'accent', 0.6), txt(add2(org(p1), [0.9, 0.85]), `turn ${i.phi}°`, 15, 'accent'), fr(p2, 'given', undefined, 0.8),
        txt([3.6, 4.0], `then: slide back ${i.L}`, 15), txt([3.6, 3.4], `then: turn back`, 15)); }
    return scene2(VIEW_SE2, grid(2),
      ...E.slice(0, 4).map((p, k) => seg(org(p), org(E[k + 1]!), 'fixed', 1.2, true)), ...E.slice(1, 4).map((p) => pt(org(p), 'fixed', undefined, 4)),
      fr(E0, 'given', 'e', 0.7), arr([0, 0], org(E[4]!), 'accent', 'gap at e', 2.5),
      fr(i.g, 'given', 'g', 0.9), txt([3.6, 4.0], 'same loop from g', 15));
  },
  widget: () => ({ k: 'point', start: [-5.5, -3.5], snap: 0.1 }),
  truth: (i) => c2(leEnd(i)),
  tolerance: 0.35,
  live: (i, p) => [arr(i.at === 'e' ? [0, 0] : org(i.g), p, 'pred', undefined, 1.5)],
  reveal: (i) => {
    const P0 = i.at === 'e' ? E0 : i.g, Lp = leLoop(i, P0);
    return [...Lp.slice(1, 4).map((p, k) => seg(org(Lp[k]!), org(p), 'truth', 1.5, true)), fr(Lp[3]!, 'truth', undefined, 0.6), fr(Lp[4]!, 'truth', 'end', 0.8),
      truthArrow(org(P0), c2(org(Lp[4]!)), i.at === 'e' ? 'gap ≈ ε²[ξ, η]' : 'gap turned by g'), truthText([-4.0, -4.1], i.at === 'e' ? '[ξ, η] ≠ 0' : 'X_{[ξ, η]}: left-invariant', 16)];
  },
  hints: (i) => {
    if (i.at === 'e') { const E = leLoop(i, E0), p2 = E[2]!, d = rot2v(i.ax === 'x' ? [1, 0] : [0, 1], p2.t);
      return [
        [ring(org(p2), 0.7)],
        [seg(c2(add2(org(p2), mul2(d, -4))), c2(add2(org(p2), mul2(d, 4))), 'hint', 1.5, true), note(c2(add2(org(p2), mul2(d, 1.6))), 'turned axis', 13)],
        [circ(org(E[3]!), 0.9, 'hint', 2, true)],
        [arr(org(p2), org(E[3]!), 'hint', 'slide back', 2.5)],
      ]; }
    const gapE = org(leLoop(i, E0)[4]!), a0 = Math.atan2(gapE[1], gapE[0]);
    return [
      [ring(c2(mul2(gapE, 0.5)), 0.4 + 0.4 * len2(gapE))],
      [note(add2(org(i.g), [0, 1.3]), 'turn with g', 14)],
      [circ(leEnd(i), 1.0, 'hint', 2, true)],
      [arr(org(i.g), c2(add2(org(i.g), gapE)), 'hint', undefined, 1.5), arcR(org(i.g), len2(gapE), Math.min(a0, a0 + i.g.t), Math.max(a0, a0 + i.g.t), 'hint', true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.at === 'e' && dist2(p, [0, 0]) < 0.35, hint: () => [note([3.6, 2.7], 'slide 3 is turned', 15)] },
    { test: (p, i) => i.at === 'g' && dist2(p, add2(org(i.g), org(leLoop(i, E0)[4]!))) < 0.35, hint: () => [note([3.6, 2.7], 'turn the gap with g', 15)] },
  ],
}));

// ═════════════ lie.subgroup-subalgebra ═════════════
type PV = 'thru' | 'thru2' | 'tilt' | 'offset' | 'slide' | 'screw';
const PV_OK: Record<PV, boolean> = { thru: true, thru2: true, tilt: true, offset: false, slide: false, screw: false };
const axisDot = (q: V2, role: Role = 'accent'): El2[] => [circ(q, 0.16, role, 2), pt(q, role, undefined, 3)];
function pivotCard(k: PV): Scene2 {
  const q: V2 = [-0.6, -0.2], els: El2[] = [circ(q, 0.3, 'given', 2.5), txt([q[0] - 0.4, q[1] - 0.6], 'q', 14)];
  if (k === 'thru') els.push(...axisDot(q), ...spin(q, 1, 'accent', 0.6));
  if (k === 'thru2') els.push(...axisDot(q), ...spin(q, -1, 'accent', 0.8));
  if (k === 'tilt') els.push(seg([q[0] - 1.1, q[1] - 0.5], q, 'accent', 2, true), arr(q, [q[0] + 1.3, q[1] + 0.6], 'accent', undefined, 2.5), ...spin([q[0] + 1.0, q[1] + 0.45], 1, 'accent', 0.3), txt([0.9, -1.0], 'tilted axis', 14, 'accent'));
  if (k === 'offset') { const a: V2 = [0.9, 0.3]; els.push(...axisDot(a), ...spin(a, 1, 'accent', 0.55)); }
  if (k === 'slide') els.push(arr(q, [q[0] + 1.6, q[1] + 0.5], 'accent', undefined, 3));
  if (k === 'screw') els.push(...axisDot(q), ...spin(q, 1, 'accent', 0.6), txt([1.1, -0.2], '+ lift ⊙', 15, 'accent'));
  return card([-2.2, -1.5, 2.2, 1.5], ...els);
}
/** Reveal inset: where q goes under the twist of card k (it stays put only when the axis passes through q). */
function pivotWhy(k: PV, q: V2, letter: string): El2[] {
  const out: El2[] = [circ(q, 0.16, 'given', 2), truthText([q[0] + 0.75, q[1]], `${letter}${PV_OK[k] ? '✓' : '✗'}`, 17)];
  if (PV_OK[k]) out.push(pt(q, 'truth', undefined, 6), txt([q[0], q[1] - 0.5], 'q stays', 13, 'truth'));
  if (k === 'offset') { const a = add2(q, [0.5, 0.35]), a0 = Math.atan2(q[1] - a[1], q[0] - a[0]), R = dist2(q, a);
    out.push(pt(a, 'accent', undefined, 4), arcR(a, R, a0, a0 + 1.3, 'truth'), arr(c2(add2(a, mul2(u2(a0 + 1.1), R))), c2(add2(a, mul2(u2(a0 + 1.3), R))), 'truth', undefined, 2.5), txt([q[0], q[1] - 0.5], 'q swings', 13, 'truth')); }
  if (k === 'slide') out.push(arr(q, add2(q, [0.4, 0.45]), 'truth', undefined, 2.5), txt([q[0], q[1] - 0.5], 'q slides', 13, 'truth'));
  if (k === 'screw') out.push(txt([q[0], q[1] + 0.45], '⊙', 17, 'truth'), txt([q[0], q[1] - 0.5], 'q lifts', 13, 'truth'));
  return out;
}
P.push(defineProbe<{ ks: PV[] }, number[]>({
  id: 'lie.subgroup-subalgebra/pivot-twists', concept: 'lie.subgroup-subalgebra', pattern: 'pick-picture', prompt: 'Pick every twist that keeps q still.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle(['thru', 'thru2', 'tilt', 'offset', 'slide', 'screw'] as PV[]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => PV_OK[k]).length; return g >= 1 && g <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    { k: 'body', pose: { t: 0.3, x: 0.8, y: 0.2 }, shape: rectP(-2.2, -0.7, 1.4, 0.7), role: 'given', opacity: 0.5 },
    circ([-1, -0.3], 0.35, 'accent', 3), pt([-1, -0.3], 'accent', undefined, 4), txt([-1, -1.2], 'pivot q', 16, 'accent'),
    txt([3.2, 2.4], 'top view', 14, 'fixed'), txt([-3.4, 2.4], 'ball joint at q', 15, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(pivotCard) }),
  truth: ({ ks }) => ks.map((k, j) => (PV_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => ks.flatMap((k, j) => pivotWhy(k, [-3.6 + 2.4 * j, -2.0], String.fromCharCode(65 + j))),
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
const TW_VIEW = { distance: 7.4, target: [0, 0, 0.3] as V3, yaw: 0.75, pitch: 0.55 };
/** Screen-right and toward-the-camera directions on the floor for TW_VIEW. */
const TW_R: V3 = [-Math.sin(0.75), Math.cos(0.75), 0], TW_F: V3 = [Math.cos(0.75), Math.sin(0.75), 0];
const TW_HALF: V3 = [0.42, 0.3, 0.04];
/** An arrow from the plate's centre, with a dashed drop to the floor when it leaves the floor and is not straight up. */
function twArrow(d: V3, role: Role, label: string): El3[] {
  const tip: V3 = [d[0], d[1], 0.06 + d[2]], flat = Math.hypot(d[0], d[1]) > 1e-9;
  if (Math.hypot(...d) < 1e-9) return [];
  return [A3([0, 0, 0.06], tip, role, label, 4),
    ...(flat && Math.abs(d[2]) > 1e-9 ? [{ k: 'segment3', a: tip, b: [d[0], d[1], 0.06], role: 'fixed', width: 1.5, dash: true } as El3,
      { k: 'segment3', a: [0, 0, 0.06], b: [d[0], d[1], 0.06], role: 'fixed', width: 1.5, dash: true } as El3] : [])];
}
/** A card: the plate on the floor with the twist's ω (violet) and v (black) drawn from its centre. */
const TW_CARD = { distance: 3.6, target: [0.55 * Math.sin(0.75), -0.55 * Math.cos(0.75), 0.45] as V3, yaw: 0.75, pitch: 0.45 };
const twCard = (t: TW): Scene3 => scene3([floor(2), { k: 'box3', g: homog(identity(3), [0, 0, 0.04]), half: [0.6, 0.42, 0.04], role: 'fixed' },
  ...twArrow(v3(sc3(v3(t.w), 0.6)), 'accent', 'ω'), ...twArrow(v3(sc3(v3(t.v), 0.45)), 'given', 'v'),
  T3(scrAt(TW_CARD, -0.62, 0.32), `v = ${tup(t.v)}`, 'given', 14), T3(scrAt(TW_CARD, -0.62, 0.1), `ω = ${tup(t.w)}`, 'accent', 14)], TW_CARD);
/** Home of plate j (A–D) in a row on the floor. */
const twHome = (j: number): Mat => homog(rotZ(0.75 + PI / 2), [TW_R[0] * 1.75 * (j - 1.5), TW_R[1] * 1.75 * (j - 1.5), 0.04]);
/** Plate j after a short run of its twist, taken in the plate's own frame. */
const twMoved = (t: TW, j: number): Mat => mul(twHome(j), expTwist([t.v[0]!, t.v[1]!, t.v[2]!, t.w[0]!, t.w[1]!, t.w[2]!] as Twist, 0.35));
P.push(defineProbe<{ ts: TW[] }, number[]>({
  id: 'lie.subgroup-subalgebra/planar-twists', concept: 'lie.subgroup-subalgebra', pattern: 'pick-picture', prompt: 'Pick twists that keep the plate flat.', difficulty: 3,
  generate: (r) => {
    const oks = tryGen(r, () => [0, 1, 2, 3].map(() => r() < 0.5), (o) => o.some((x) => x) && o.some((x) => !x));
    return { ts: oks.map((o) => genTwist(r, o)) };
  },
  scene: () => scene3([
    floor(5), F3(I4, 'fixed', undefined, 0.5),
    ...[0, 1, 2, 3].flatMap((j): El3[] => [{ k: 'box3', g: twHome(j), half: TW_HALF, role: 'given' },
      T3(add3(v3(transOf(twHome(j))), sc3(TW_F, 0.75)), String.fromCharCode(65 + j), 'given', 16)]),
    T3(scrAt(TW_VIEW, -0.55, 0.85), 'flat on floor', 'fixed', 15),
  ], TW_VIEW),
  widget: ({ ts }) => ({ k: 'pick', options: ts.map(twCard) }),
  truth: ({ ts }) => ts.map((t, j) => (twOk(t) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ts }) => [
    ...ts.flatMap((t, j): El3[] => { const g = twMoved(t, j), c = v3(transOf(g));
      return [{ k: 'box3', g, half: TW_HALF, role: 'truth', opacity: 0.75 },
        T3(add3(c, [0, 0, 0.6]), `${String.fromCharCode(65 + j)}${twOk(t) ? '✓' : '✗'}`, 'truth', 17),
        ...(twOk(t) ? [] : [{ k: 'segment3', a: c, b: [c[0], c[1], 0], role: 'truth', width: 1.5, dash: true } as El3])]; }),
    T3(scrAt(TW_VIEW, -0.55, -0.82), 'flat stays flat', 'truth', 17),
  ],
  hints: () => [
    [{ k: 'path3', role: 'hint', width: 2.5, closed: true, pts: [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]): V3 => v3(add3(sc3(TW_R, 3.3 * a!), sc3(TW_F, 0.9 * b!)))) }],
    [note3(scrAt(TW_VIEW, 0.5, 0.85), 'must stay flat')],
    [A3(v3(sc3(TW_F, -1.6)), v3(add3(sc3(TW_F, -1.6), [0, 0, 0.9])), 'hint', 'v_z = 0')],
    [A3(v3(sc3(TW_R, 3.6)), v3(add3(sc3(TW_R, 3.6), [0, 0, 0.9])), 'hint', 'ω along z')],
  ],
  misconceptions: [
    { test: (p, { ts }) => p.some((j) => ts[j]!.v[2] !== 0), hint: () => [note3(scrAt(TW_VIEW, 0.5, 0.65), 'v_z ≠ 0 lifts it')] },
    { test: (p, { ts }) => p.some((j) => ts[j]!.w[0] !== 0 || ts[j]!.w[1] !== 0), hint: () => [note3(scrAt(TW_VIEW, 0.5, 0.65), 'tilted ω tips it')] },
    { test: (p, { ts }) => ts.some((t, j) => twOk(t) && !p.includes(j)), hint: () => [note3(scrAt(TW_VIEW, 0.5, 0.65), 'spin about z stays flat')] },
  ],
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
// The loop X, Y, −X, −Y of two fields. Left-invariant fields on Rⁿ are constant, so it closes; mixed in: a Y that grows
// with x₁ (not left-invariant), whose loop misses the start by the change in Y.
interface LP { s: V2; X: V2; Y: V2; nc: boolean }
/** The field Y at x: constant, or (0, Y₂ + ½(x₁ − s₁)) when not left-invariant. */
const lpY = ({ s, Y, nc }: LP, x: V2): V2 => (nc ? [0, Y[1] + 0.5 * (x[0] - s[0])] : Y);
const lpLegs = (i: LP) => { const a = add2(i.s, i.X), b = add2(a, lpY(i, a)), c = add2(b, mul2(i.X, -1)), e = sub2(c, lpY(i, c)); return { a, b, c, e }; };
P.push(defineProbe<LP, V2>({
  id: 'lie.rn-algebra/loop-closes', concept: 'lie.rn-algebra', pattern: 'place-point', prompt: 'X, Y, −X, then −Y: where does it end?', difficulty: 1,
  generate: (r) => tryGen(r, () => {
    const nc = r() < 0.34;
    return { nc, s: [r.int(-4, -2), r.int(-3, -1)] as V2, X: [r.pick([2, 3, 4]), nc ? 0 : r.pick([-1, 0, 1])] as V2, Y: [nc ? 0 : r.pick([-1, 0, 1]), r.pick([2, 3])] as V2 };
  }, (i) => { const { b, c } = lpLegs(i); return Math.abs(cr2(i.X, lpY(i, i.s))) > 3 && Math.abs(b[0]) < 5.5 && b[1] < 3.4 && Math.abs(c[0]) < 5.5; }),
  scene: (i) => {
    const { a, b, c } = lpLegs(i);
    return scene2([-6, -4, 6, 4], grid(2), { k: 'field', f: (x: V2) => lpY(i, x), step: 2, scale: 0.25, role: 'fixed', region: [-6, -4, 6, 4] },
      arr([-5.6, 2.2], add2([-5.6, 2.2], mul2(i.X, 0.35)), 'fixed', 'X', 2), txt([-4.4, 3.5], 'small arrows: Y', 13, 'fixed'),
      pt(i.s, 'given', 'start', 6), arr(i.s, a, 'accent', 'X', 3), arr(a, b, 'accent', 'Y', 3), arr(b, c, 'accent', '−X', 3));
  },
  widget: (i) => ({ k: 'point', start: lpLegs(i).c, snap: 0.5 }),
  truth: (i) => c2(lpLegs(i).e),
  live: (i, p) => [arr(lpLegs(i).c, p, 'pred', '−Y ?', 2)],
  reveal: (i) => { const { c, e } = lpLegs(i); return [truthPoint(e, i.nc ? 'misses start' : 'back to start'), arr(c, e, 'truth', '−Y'),
    truthText([3.6, -3.5], i.nc ? 'not constant: gap ≠ 0' : 'gap = [X, Y] = 0', 17)]; },
  hints: (i) => { const { a, c, e } = lpLegs(i); return [
    [ring(c, 0.5)],
    [nudge(add2(c, [0.4, 0]), add2(add2(c, mul2(lpY(i, c), -0.4)), [0.4, 0]), 'undo Y here')],
    [circ(e, 1, 'hint', 2, true)],
    [arr(add2(c, [-0.5, 0]), add2(add2(c, [-0.5, 0]), mul2(lpY(i, c), 0.5)), 'hint', '½Y(c)', 2.5), arr(add2(a, [0.5, 0]), add2(add2(a, [0.5, 0]), mul2(lpY(i, a), 0.5)), 'hint', '½Y(a)', 2.5)],
  ]; },
  misconceptions: [
    { test: (p, i) => !i.nc && dist2(p, i.s) > 0.4 && dist2(p, i.s) < 1.6, hint: (i) => [note(add2(i.s, [0, -0.9]), 'constant: no gap', 15)] },
    { test: (p, i) => i.nc && dist2(p, i.s) < 0.3, hint: (i) => [note(add2(i.s, [0, -0.9]), 'Y is shorter here', 15)] },
  ],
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
    [note3([-1.4, 1.4, -0.9], '⟂ to both')],
    [{ k: 'axis3', point: [0, 0, 0], dir: u, length: 4, role: 'hint', solid: true, width: 4 }, A3([0, 0, 0], sc3(u, 1.6), 'hint', undefined, 4), A3([0, 0, 0], sc3(u, -1.6), 'hint', undefined, 4)],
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
    case 'perp': return card(V, arr([-1, -0.9], [0.6, -0.9], 'accent', undefined, 3), txt([0.2, 0.3], '⟂ to both', 18), txt([0.2, -0.3], 'not 0', 15, 'fixed'));
  }
}
// The second axis is ω itself, a multiple of ω, or a different axis: only parallel axes bracket to 0.
type SBQ = 'self' | 'par' | 'perp';
interface SBX { ord: SO[]; w: V3; q: SBQ; c: number; u: V3 }
const SB_VIEW = { distance: 7.2, target: [0, 0, 0.6] as V3, yaw: 0.6, pitch: 0.4 };
const sbAt = (sx: number, sy: number) => scrAt(SB_VIEW, sx, sy);
const sbW2 = ({ w, q, c, u }: SBX): V3 => (q === 'self' ? w : q === 'par' ? sc3(w, c) : u);
const sbName = ({ q, c }: SBX) => (q === 'self' ? 'ω' : q === 'par' ? `${c === -1 ? '−' : n(c)}ω` : 'ω₂');
const sbTruth = (q: SBQ): SO => (q === 'perp' ? 'perp' : 'zero');
P.push(defineProbe<SBX, number>({
  id: 'lie.so3-lie-algebra/self-bracket', concept: 'lie.so3-lie-algebra', pattern: 'pick-picture', prompt: 'What is the bracket of ω with itself?', difficulty: 1,
  promptFor: ({ q }) => (q === 'self' ? 'What is the bracket of ω with itself?' : 'What is the bracket of these two?'),
  generate: (r) => {
    const ord = order(r, SELF_OPTS), c = r.pick([2, -1]), q = r.pick(['self', 'par', 'perp'] as SBQ[]);
    const w = r.pick([[0, 0, 1.2], [1.2, 0, 0], [0, 1.2, 0], [0.8, 0.8, 0]] as V3[]);
    const u = tryGen(r, () => r.pick(AXES6), (a) => norm(cross(w, a)) > 0.5);
    return { ord, w, q, c, u };
  },
  scene: (i) => {
    const { w, q } = i, w2 = sbW2(i);
    return scene3([floor(4), F3(I4, 'fixed', undefined, 0.5),
      q !== 'self' && A3([0, 0, 0], w2, 'given', q === 'par' ? `ω₂ = ${sbName(i)}` : 'ω₂', 3),
      A3([0, 0, 0], w, 'accent', 'ω', 4), { k: 'axis3', point: [0, 0, 0], dir: w, length: 3.5, role: 'accent' },
      T3(sbAt(-0.55, 0.82), q === 'self' ? '[ω̂, ω̂] = ?' : '[ω̂, ω̂₂] = ?', 'given', 18)], SB_VIEW);
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(selfCard) }),
  truth: ({ ord, q }) => ord.indexOf(sbTruth(q)),
  reveal: (i) => {
    const x = crossV(i.w, sbW2(i));
    return i.q === 'perp'
      ? [A3([0, 0, 0], x, 'truth', 'ω × ω₂', 4), T3(sbAt(-0.55, -0.8), 'ω × ω₂ ⟂ both', 'truth', 18)]
      : [T3(sbAt(-0.55, -0.8), `ω × ${sbName(i)} = 0`, 'truth', 20)];
  },
  hints: (i) => {
    const w2 = sbW2(i), nm = i.q === 'perp' ? 'ω₂' : sbName(i);
    const corners = [sbAt(-0.59, 0.93), sbAt(-0.33, 0.93), sbAt(-0.33, 0.8), sbAt(-0.59, 0.8)];
    return [
      [{ k: 'path3', role: 'hint', width: 2, closed: true, pts: corners }],
      [note3(sbAt(-0.55, 0.62), `ω × ${nm}`)],
      [{ k: 'path3', role: 'hint', width: 3, closed: true, pts: [[0, 0, 0], i.w, add3(i.w, w2), w2] }, note3(sbAt(0.45, -0.55), i.q === 'perp' ? 'arrows span area' : 'parallel: no area')],
      [note3(sbAt(0.45, -0.75), i.q === 'perp' ? '⟂ ω and ω₂' : i.q === 'self' ? 'ω̂ω̂ − ω̂ω̂' : 'same axis twice')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.q !== 'perp' && (i.ord[p] === 'double' || i.ord[p] === 'same'), hint: () => [note3(sbAt(0.45, 0.62), 'parallel: no area')] },
    { test: (p, i) => i.q !== 'perp' && i.ord[p] === 'perp', hint: () => [note3(sbAt(0.45, 0.62), 'parallel: cross is 0')] },
    { test: (p, i) => i.q === 'perp' && i.ord[p] === 'zero', hint: () => [note3(sbAt(0.45, 0.62), 'not parallel: not 0')] },
    { test: (p, i) => i.q === 'perp' && (i.ord[p] === 'double' || i.ord[p] === 'same'), hint: () => [note3(sbAt(0.45, 0.62), 'ω × ω₂ ⟂ ω')] },
  ],
}));

// ═════════════ lie.se3-lie-algebra ═════════════
interface SL { v1: V3; w1: V3; v2: V3; w2: V3; c: number }
const slLin = ({ v1, w1, v2, w2 }: SL): V3 => v3(cross(w1, v2).map((x, k) => x - cross(w2, v1)[k]!));
const XYZ = ['x', 'y', 'z'];
const SL_VIEW = { distance: 7.5, target: [0, 0, 0.2] as V3, yaw: 0.35, pitch: 0.45 };
const SL1: V3 = [0, -2.3, 0], SL2: V3 = [0, 2.3, 0];
const slT = (sx: number, sy: number, text: string, role: Role = 'given', size = 15) => T3(scrAt(SL_VIEW, sx, sy), text, role, size);
/** A twist drawn as a small tripod at o: ω violet, v black. */
const slTripod = (o: V3, w: V3, v: V3, k: string): El3[] => [
  ...(['x', 'y', 'z'] as Ax[]).map((a): El3 => ({ k: 'axis3', point: o, dir: AXV[a], length: 2.2, role: a, width: 1.2 })),
  A3(o, add3(o, sc3(w, 1.1)), 'accent', `ω${k}`, 4), A3(o, add3(o, sc3(v, 1.1)), 'given', `v${k}`, 4)];
P.push(defineProbe<SL, number>({
  id: 'lie.se3-lie-algebra/linear-part', concept: 'lie.se3-lie-algebra', pattern: 'set-value', prompt: 'Set one entry of the bracket’s v.', difficulty: 3,
  promptFor: ({ c }) => `Set the ${XYZ[c]}-entry of [ξ₁, ξ₂]’s v.`,
  generate: (r) => tryGen(r, () => ({ v1: r.pick(AXES6), w1: r.pick(AXES6), v2: r.pick(AXES6), w2: r.pick(AXES6), c: r.int(0, 2) }),
    (i) => { const L = slLin(i), a = v3(cross(i.w1, i.v2)); return L[i.c] !== 0 && a[i.c] !== L[i.c] && norm(cross(i.w1, i.w2)) > 0.5; }),
  scene: (i) => scene3([
    ...slTripod(SL1, i.w1, i.v1, '₁'), ...slTripod(SL2, i.w2, i.v2, '₂'),
    T3(add3(SL1, [0, 0, -0.9]), 'ξ₁', 'accent', 18), T3(add3(SL2, [0, 0, -0.9]), 'ξ₂', 'accent', 18),
    slT(-0.75, 0.8, `ω₁ = ${tup(i.w1)}`, 'accent'), slT(-0.75, 0.66, `v₁ = ${tup(i.v1)}`),
    slT(0.75, 0.8, `ω₂ = ${tup(i.w2)}`, 'accent'), slT(0.75, 0.66, `v₂ = ${tup(i.v2)}`),
    slT(0, 0.8, `v = ${tup([0, 1, 2].map((k) => (k === i.c ? '?' : '·')))}`, 'given', 17),
    slT(0, -0.82, 'v = ω₁ × v₂ − ω₂ × v₁', 'fixed', 16),
  ], SL_VIEW),
  widget: () => ({ k: 'value', min: -2, max: 2, step: 1, start: 0, display: 'slider' }),
  truth: (i) => slLin(i)[i.c]!,
  reveal: (i) => { const a = v3(cross(i.w1, i.v2)), b = sc3(v3(cross(i.w2, i.v1)), -1), L = slLin(i);
    return [A3([0, 0, 0], sc3(a, 1.2), 'truth', 'ω₁ × v₂', 2.5), A3([0, 0, 0], sc3(b, 1.2), 'truth', '−ω₂ × v₁', 2.5), A3([0, 0, 0], sc3(L, 1.2), 'truth', 'v', 5),
      slT(0, 0.66, `v = ${tup(L)}`, 'truth', 17)]; },
  hints: (i) => { const a = v3(cross(i.w1, i.v2)), na = norm(a);
    const curl: El3[] = na < 0.5 ? [T3([0, 0, 0.6], 'ω₁ ∥ v₂: 0', 'hint', 15)]
      : [{ k: 'axis3', point: [0, 0, 0], dir: a, length: 2.6, role: 'hint', width: 2 }, { k: 'path3', role: 'hint', width: 2.5, pts: xs(0, 1, 14).map((s2) => v3(mulV(expSO3(sc3(a, 1 / na), s2 * PI / 2), sc3(i.w1, 0.7)))) }];
    return [
      [{ k: 'path3', role: 'hint', width: 2, closed: true, pts: [scrAt(SL_VIEW, -0.32, 0.88), scrAt(SL_VIEW, 0.32, 0.88), scrAt(SL_VIEW, 0.32, 0.72), scrAt(SL_VIEW, -0.32, 0.72)] }],
      [A3([0, 0, 0], sc3(i.w1, 0.7), 'hint', 'ω₁', 2), A3([0, 0, 0], sc3(i.v2, 0.7), 'hint', 'v₂', 2), slT(0, -0.66, 'first: ω₁ × v₂', 'hint')],
      curl,
      [A3([0, 0, 0], sc3(a, 1.2), 'hint', 'ω₁ × v₂', 4), slT(0, -0.95, 'then: − ω₂ × v₁', 'hint')],
    ]; },
  misconceptions: [
    { test: (p, i) => p === -slLin(i)[i.c]! && p !== 0, hint: () => [slT(-0.6, -0.5, 'ω₁ × v₂ comes first', 'hint')] },
    { test: (p, i) => p === v3(cross(i.w1, i.v2))[i.c], hint: () => [slT(-0.6, -0.5, 'subtract ω₂ × v₁ too', 'hint')] },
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
    [note([3.1, 2.5], 'new v = ω × v', 16)],
    (() => { const a = Math.atan2(v[1], v[0]), b = a + s * 30 * DEG, r0 = len2(v);
      return [arcR([0, 0], r0, Math.min(a, b), Math.max(a, b), 'hint'), arr(c2(mul2(u2(b - s * 8 * DEG), r0)), c2(mul2(u2(b), r0)), 'hint', undefined, 2.5)]; })(),
    [arcR([0, 0], len2(v), Math.min(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + s * PI / 2), Math.max(Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + s * PI / 2), 'hint', true), note([3.1, -3.2], s > 0 ? 'turn v 90° ccw' : 'turn v 90° cw', 15)],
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
type SP = 'steady' | 'speed' | 'offset' | 'wobble' | 'kink';
function spinPlot(k: SP, m: number): Scene2 {
  const g = Math.sign(m);
  const f = (t: number) => (k === 'steady' ? m * t : k === 'speed' ? g * 0.3 * t * t : k === 'offset' ? g * (0.8 + 0.45 * t)
    : k === 'kink' ? g * (t < 1 ? 0.9 * t : 0.3 * t + 0.6) : 1.2 * Math.sin(1.6 * t));
  return card([-0.6, -2.0, 3.6, 2.4], arr([0, 0], [3.3, 0], 'fixed', undefined, 1.5), arr([0, -1.9], [0, 2.3], 'fixed', undefined, 1.5),
    txt([3.3, -0.35], 't', 14, 'fixed'), txt([-0.3, 2.1], 'θ', 14, 'fixed'), pathE((t) => [t, f(t)], 0, 2.4, 'accent', false, 30, 3));
}
P.push(defineProbe<{ ord: SP[]; m: number }, number>({
  id: 'lie.one-parameter-subgroup/steady-spin', concept: 'lie.one-parameter-subgroup', pattern: 'pick-picture', prompt: 'Which turning angle θ(t) is a subgroup?', difficulty: 2,
  generate: (r) => ({ m: r.pick([0.5, 0.9, -0.7]), ord: r.shuffle(['steady', ...r.shuffle(['speed', 'offset', 'wobble', 'kink'] as SP[]).slice(0, 3)] as SP[]) }),
  scene: ({ m }) => scene2([-5, -3, 5, 3],
    circ([-2.4, 0], 1.8, 'given', 2.5), pt([-0.6, 0], 'fixed', 'e', 5), ...[1, 2, 3].map((k) => pt(c2(add2([-2.4, 0], mul2(u2(k * m), 1.8))), 'accent', `φ(${k})`, 5)),
    txt([2.6, 1], 'φ(s + t) = φ(s)φ(t)', 20), txt([2.6, -0.2], 'θ(s + t) = θ(s) + θ(t)', 17, 'fixed')),
  widget: ({ ord, m }) => ({ k: 'choice', options: ord.map((k) => spinPlot(k, m)) }),
  truth: ({ ord }) => ord.indexOf('steady'),
  reveal: ({ m }) => [truthText([2.6, -2.2], `θ = ${n(m)}t: steady`, 18), ...[1, 2, 3].map((k) => arcR([-2.4, 0], 1.4, Math.min((k - 1) * m, k * m), Math.max((k - 1) * m, k * m), 'truth'))],
  hints: ({ m }) => [
    [box([2.6, 1], 4.4, 0.7)],
    [note([2.6, -1.0], 'θ(0) = 0', 16)],
    [note([2.6, -1.6], 'equal steps, turns', 14)],
    [...[1, 2, 3].map((k) => arcR([-2.4, 0], 1.4 - 0.15 * k, Math.min((k - 1) * m, k * m), Math.max((k - 1) * m, k * m), 'hint')), note([-2.4, 2.35], 'a straight line', 14)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'offset', hint: () => [note([-2.4, -2.5], 'φ(0) must be e', 15)] },
    { test: (p, { ord }) => ord[p] === 'kink', hint: () => [note([-2.4, -2.5], 'θ(2) = 2θ(1)?', 15)] },
  ],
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
    case 'so3': return card(V, txt([0, 1.25], 'SO(3)', 16), ...so3Ball([0, -0.3], 0.95));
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
  misconceptions: [{ test: (p, i) => angleDiff(p, -i.c * egT(i)) < 8 * DEG && angleDiff(p, i.c * egT(i)) > 8 * DEG, hint: (i) => [note([0, -2.6], i.c > 0 ? 'e₁ goes to +e₂ first' : 'e₁ goes to −e₂ first', 15)] }],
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
  generate: (r) => ({ th: r.pick([20, 30, 45, 50, 55, 90, 100, 120, 150]), ord: order(r, ['truth', 'other', 'flat', 'zig'] as BP[]) }),
  scene: ({ th }) => {
    const R = 2, o: V2 = [-2.4, -0.4], a = add2(o, [R, 0]), b = add2(o, mul2(u2(th * DEG), R));
    return scene2([-5.4, -3, 5.4, 3], circ(o, R, 'fixed', 1.5), pt(o, 'fixed'), arr(o, a, 'given', 'e₁'), arr(o, b, 'given', 'Ae₁'),
      seg(a, b, 'accent', 3), txt(add2(mul2(add2(a, b), 0.5), [0.75, 0.1]), '|A − I|', 15, 'accent'), arcR(o, 0.6, 0, th * DEG, 'given'), txt(add2(o, mul2(u2(th * DEG / 2), 0.95)), `${th}°`, 14),
      txt([2.8, 2.1], 'A = rotation', 18), txt([2.8, 1.1], 'log A = Σ (−1)^(n+1) X^n/n', 15), txt([2.8, 0.3], 'X = A − I', 15, 'accent'));
  },
  widget: ({ th, ord }) => {
    const e = logErrs(th * DEG), e1 = e[0]!, sc = (xs2: number[]) => xs2.map((x) => (x / e1) * 1.0);
    const other = logErrs((th < 60 ? 150 : 30) * DEG), o1 = other[0]!;
    const H: Record<BP, number[]> = { truth: sc(e), other: other.map((x) => (x / o1) * 1.0), flat: [1, 1, 1, 1, 1, 1], zig: [1, 0.4, 1.3, 0.5, 1.5, 0.6] };
    return { k: 'choice', options: ord.map((k) => barsCard(H[k])) };
  },
  truth: ({ ord }) => ord.indexOf('truth'),
  reveal: ({ th }) => [truthText([2.8, -2.2], th < 60 ? '|X| < 1: shrinks' : '|X| > 1: blows up', 18)],
  hints: ({ th }) => { const o: V2 = [-2.4, -0.4], a = add2(o, [2, 0]), b = add2(o, mul2(u2(th * DEG), 2)); return [
    [ring(mul2(add2(a, b), 0.5), 0.6)],
    [note([2.8, -0.6], 'compare with radius 1', 14)],
    [seg(o, a, 'hint', 3), note([-2.4, -1.0], 'radius = 1', 13)],
    [note([2.8, -1.4], `|X| = ${n(2 * Math.sin((th * DEG) / 2))}`, 15)],
  ]; },
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'other', hint: () => [note([2.8, -2.8], 'is the chord over 1?', 15)] }],
}));
// log A = Σ (−1)^(n+1)(A − I)^n/n converges for diag(a, d) exactly when |a − 1| < 1 and |d − 1| < 1.
const LR_V = [-0.5, 0.3, 0.6, 1, 1.4, 1.8, 2.3];
const lrIn = (x: number) => x > 0 && x < 2;
const lrOk = (p: V2) => lrIn(p[0]) && lrIn(p[1]);
function lrCard(p: V2): Scene2 {
  return card([-1.8, -1.6, 3.2, 3.1], seg([-1.5, 0], [2.9, 0], 'fixed', 1.2), seg([0, -1.5], [0, 2.9], 'fixed', 1.2),
    seg([2, -0.1], [2, 0.1], 'fixed', 1.5), seg([-0.1, 2], [0.1, 2], 'fixed', 1.5), pt([1, 1], 'fixed', 'I', 4),
    txt([2, -0.35], '2', 12, 'fixed'), txt([-0.3, 2], '2', 12, 'fixed'), txt([3, 0.3], 'a', 13, 'fixed'), txt([0.3, 3], 'd', 13, 'fixed'),
    pt(p, 'accent', undefined, 7), txt([0.9, -1.3], `diag(${n(p[0])}, ${n(p[1])})`, 14, 'accent'));
}
P.push(defineProbe<{ ps: V2[] }, number[]>({
  id: 'lie.log-gl/converge-region', concept: 'lie.log-gl', pattern: 'pick-picture', prompt: 'Pick every matrix whose log series converges.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const ps: V2[] = [];
    while (ps.length < 4) { const p: V2 = [r.pick(LR_V), r.pick(LR_V)]; if (!ps.some((q) => q[0] === p[0] && q[1] === p[1]) && !(p[0] === 1 && p[1] === 1)) ps.push(p); }
    return { ps };
  }, ({ ps }) => ps.some(lrOk) && ps.some((p) => !lrOk(p)) && ps.some((p) => lrIn(p[0]) !== lrIn(p[1])) && ps.filter(lrOk).length <= 3),
  scene: () => scene2([-5.4, -3, 5.4, 3],
    txt([-2.6, 2.0], 'log(1 + x) =', 18), txt([-2.6, 1.2], 'x − x²/2 + x³/3 …', 17, 'accent'), txt([-2.6, 0.3], 'needs |x| < 1', 15, 'fixed'),
    txt([2.6, 2.0], 'A = diag(a, d)', 18), txt([2.6, 1.2], 'A − I = diag(a − 1, d − 1)', 15, 'accent'),
    seg([-4.6, -2], [0, -2], 'fixed', 1.5), ...[-1, 0, 1, 2, 3].flatMap((k) => [seg([-3.6 + k, -2.1], [-3.6 + k, -1.9], 'fixed', 1.5), txt([-3.6 + k * 1.0, -2.4], String(k), 12, 'fixed')]), txt([-0.2, -1.6], 'a', 14, 'fixed')),
  widget: ({ ps }) => ({ k: 'pick', options: ps.map(lrCard) }),
  truth: ({ ps }) => ps.map((p, j) => (lrOk(p) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ps }) => [{ k: 'interval', a: -3.6, b: -1.6, y: -2, role: 'truth', openA: true, openB: true }, truthText([2.6, -1.0], '0 < a, d < 2', 20),
    truthText([2.6, -2.2], ps.map((p, j) => `${String.fromCharCode(65 + j)}${lrOk(p) ? '✓' : '✗'}`).join('  '), 17)],
  hints: () => [
    [box([2.6, 1.2], 4.4, 0.6)],
    [note([2.6, 0.3], 'series per entry', 14)],
    [{ k: 'interval', a: -3.6, b: -1.6, y: -2, role: 'hint', openA: true, openB: true }, note([-2.6, -1.4], '|a − 1| < 1', 13)],
    [note([2.6, -0.4], 'same rule for d', 14)],
  ],
  misconceptions: [
    { test: (p, { ps }) => p.some((j) => lrIn(ps[j]![0]) !== lrIn(ps[j]![1])), hint: () => [note([2.6, -2.7], 'both entries must pass', 15)] },
    { test: (p, { ps }) => p.some((j) => ps[j]!.some((x) => x === 2.3 || x === -0.5)), hint: () => [note([2.6, -2.7], 'need each |x − 1| < 1', 15)] },
  ],
}));

// ═════════════ lie.log-so3-se3 ═════════════
interface LA { w: V3; th: number }
const laR = ({ w, th }: LA) => expSO3(w, th * DEG);
const LA_VIEW = { distance: 6, target: [0, 0.3, 0.8] as V3, yaw: 0.6, pitch: 0.4 };
/** The world point that shows at screen offset (sx, sy) ∈ [−1, 1]² of LA_VIEW: text there stays aligned in rows and columns. */
const scrLA = (sx: number, sy: number): V3 => scrAt(LA_VIEW, sx, sy);
/** The world point that shows at screen offset (sx, sy) of a 3D view (main stage, about 2.2 : 1). */
function scrAt(v: { distance: number; target: V3; yaw: number; pitch: number }, sx: number, sy: number): V3 {
  const h = v.distance * Math.tan(20 * DEG), y = v.yaw, p = v.pitch;
  const right: V3 = [-Math.sin(y), Math.cos(y), 0], up: V3 = [-Math.sin(p) * Math.cos(y), -Math.sin(p) * Math.sin(y), Math.cos(p)];
  return add3(add3(v.target, sc3(right, sx * h * 2.1)), sc3(up, sy * h));
}
const fmtE = (x: number) => n(Math.round(x * 100) / 100 + 0);
/** R as a 3 × 3 grid of entries pinned to the screen (top right). */
const laMat = (R: Mat): El3[] => [T3(scrLA(0.3, 0.61), 'R =', 'given', 16),
  T3(scrLA(0.39, 0.61), '[', 'fixed', 46), T3(scrLA(0.91, 0.61), ']', 'fixed', 46),
  ...R.slice(0, 3).flatMap((row, k) => row.slice(0, 3).map((x, j) => T3(scrLA(0.46 + 0.17 * j, 0.78 - 0.17 * k), fmtE(x), 'given', 16)))];
P.push(defineProbe<LA, number>({
  id: 'lie.log-so3-se3/angle-from-trace', concept: 'lie.log-so3-se3', pattern: 'set-value', prompt: 'Set the rotation angle θ of log R.', difficulty: 3,
  generate: (r) => r() < 0.25 ? { w: v3([1 / Math.sqrt(3), 1 / Math.sqrt(3), 1 / Math.sqrt(3)]), th: 120 } : { w: r.pick(AXES6.slice(0, 6)), th: r.pick([60, 90, 120, 150]) },
  scene: (i) => { const R = laR(i); return scene3([
    floor(3.5), F3(I4, 'fixed', 'I', 1.1, 0.5), F3(homog(R, [0, 0, 0]), 'given', 'R', 1.1), ...laMat(R),
  ], LA_VIEW); },
  widget: () => ({ k: 'value', min: 0, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ th }) => th,
  reveal: (i) => [{ k: 'axis3', point: [0, 0, 0], dir: i.w, length: 3.5, role: 'truth', solid: true }, T3(scrLA(-0.55, -0.55), `θ = ${i.th}°`, 'truth', 20)],
  hints: (i) => { const R = laR(i), tr = R[0]![0]! + R[1]![1]! + R[2]![2]!, c = (tr - 1) / 2; return [
    [{ k: 'path3', role: 'hint', width: 2, closed: true, pts: [scrLA(0.36, 0.9), scrLA(0.94, 0.9), scrLA(0.94, 0.38), scrLA(0.36, 0.38)] },
      ...[0, 1, 2].map((k) => T3(scrLA(0.46 + 0.17 * k, 0.78 - 0.17 * k), fmtE(R[k]![k]!), 'hint', 16))],
    [T3(scrLA(0.62, 0.24), `tr R = ${n(Math.round(tr * 100) / 100)}`, 'hint', 15)],
    [T3(scrLA(0.62, 0.1), 'cos θ = (tr R − 1)/2', 'hint', 15)],
    [T3(scrLA(0.62, -0.04), `cos θ = ${n(Math.round(c * 100) / 100)}`, 'hint', 15)],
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
    [note3([0, 0, 1.6], 'R never moved')],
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
    const B = taPose(i), a: V2 = [0, 0], b = org(B), xa: V2 = Math.abs(i.q[1]) < 0.1 ? [0, 1] : [1, 0], xb = c2(act(B, xa));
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
