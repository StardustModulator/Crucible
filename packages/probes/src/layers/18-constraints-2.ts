// Chapter 6, part 2: constrained dynamics of hands and redundant systems. Holonomic substitution,
// rolling-disk ground forces, the hand + object Lagrangian and its effective object dynamics
// (M̃, C̃, Ñ, F = G J_h⁻ᵀ τ), internal forces and the friction-cone validity of the model, the general
// J θ̇ = Gᵀ ẋ form (coordinated lifting, workspace control, hybrid surface tasks), and redundancy:
// augmented Jacobians J̄ = [J; K], internal velocities vN, and allowed object velocities W.
// Planar pictures: counter-clockwise positive; forces / given rates violet (accent), cones silver.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { twoLinkM, twoLinkDefault, planarJacobian, planarFK, inv, mul, transpose, symEig, addM, identity, scaleM, pinv, mulV, rank, nullSpace, eulerZYX, homog, normalize, cross } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const perpP = (a: V2): V2 => [-a[1], a[0]];
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const cr2 = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const lerpP = (a: V2, b: V2, t: number): V2 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;
const rotP = (v: V2, deg: number): V2 => { const c = Math.cos(deg * D), s = Math.sin(deg * D); return [c * v[0] - s * v[1], s * v[0] + c * v[1]]; };
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
/** Angle between two directions in degrees (0..180). */
const angBetween = (a: V2, b: V2) => Math.abs(wrapD(angOf(b) - angOf(a)));
/** Angle between two lines (direction mod 180), 0..90. */
const lineAng = (a: V2, b: V2) => { const x = angBetween(a, b); return Math.min(x, 180 - x); };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const pn = (x: number, d = 2) => (x < 0 ? `(${n(x, d)})` : n(x, d));
const snapH = (x: number) => Math.round(x * 2) / 2;

const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', fill = false, dash = false): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = true, width = 2, closed = true): El2 => ({ k: 'polyline', pts, closed, fill, role, width });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 26): El2 => ({ k: 'matrix', at, rows, role, cell });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 22, role: Role = 'given'): Scene2 => card([-2, -1, 2, 1], txt([0, 0], s, role, size));
const armEl = (pts: readonly V2[], role: Role = 'given', width = 12): El2 => ({ k: 'arm', pts, role, width });
const rectPts = (w: number, h: number, c: V2 = [0, 0], t = 0): V2[] =>
  ([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]] as V2[]).map((p) => addP(c, rotP(p, t)));
/** A rectangle outline (not filled) in role `role`. */
const rectLine = (c: V2, w: number, h: number, role: Role = 'accent', width = 2.5): El2 => poly(rectPts(w, h, c), role, false, width);
/** A curved arrow from angle a0 to a1 (degrees) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), { k: 'arrow', from: addP(c, mulP(u(back), r)), to: addP(c, mulP(u(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};
/** A spin about c: counter-clockwise curl for w > 0, clockwise for w < 0. */
const spin = (c: V2, w: number, role: Role = 'accent', label?: string, r = 0.45, lab: V2 = [r + 0.45, r + 0.2]): El2[] =>
  Math.abs(w) < 1e-9 ? [] : [...(w > 0 ? curl(c, r, -60, 200, role) : curl(c, r, 240, -20, role)), ...(label ? [txt(addP(c, lab), label, role, 15)] : [])];
/** A friction cone (filled wedge) at `at` around the inward normal, half-angle `half` degrees. */
const coneA = (at: V2, nIn: V2, half: number, L = 1.3, role: Role = 'fixed'): El2 => {
  const a = angOf(nIn);
  return poly([at, addP(at, mulP(u(a + half), L)), addP(at, mulP(u(a - half), L))], role, true, 1.5);
};
/** A fingertip touching `at`, pressing along the inward normal nIn (the finger sits outside). */
const fingerTip = (at: V2, nIn: V2, role: Role = 'fixed', r = 0.17, len = 0.8): El2[] => {
  const c = subP(at, mulP(nIn, r));
  return [seg(c, subP(c, mulP(nIn, len)), role, 9), circ(c, r, role, true)];
};
/** Points of a gently bent chain of `links` links from base to tip (for drawing fingers). */
const chainPts = (base: V2, tip: V2, links: number, bend = 0.35): V2[] => {
  const d = subP(tip, base), pp = perpP(unitP(d));
  return Array.from({ length: links + 1 }, (_, k) => addP(lerpP(base, tip, k / links), mulP(pp, bend * lenP(d) * Math.sin((PI * k) / links) * 0.5)));
};
/** Retry a generator until `ok` (deterministic in the rng, capped). */
function until<T>(r: Rng, gen: (r: Rng) => T, ok: (x: T) => boolean, tries = 200): T {
  let x = gen(r);
  for (let k = 0; k < tries && !ok(x); k++) x = gen(r);
  return x;
}
/** "2r_2 − r_1" from [[2, 'r_2'], [-1, 'r_1']]. */
function linStr(terms: readonly (readonly [number, string])[]): string {
  let s = '';
  for (const [c, v] of terms) {
    if (c === 0) continue;
    const a = Math.abs(c), body = (a === 1 ? '' : n(a)) + v;
    s += s === '' ? (c < 0 ? `−${body}` : body) : (c < 0 ? ` − ${body}` : ` + ${body}`);
  }
  return s || '0';
}
/** Sketch axes. */
const axes2 = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string, ox = 0): El2[] => [
  { k: 'arrow', from: [x0, 0], to: [x1, 0], role: 'fixed', width: 1.5 },
  { k: 'arrow', from: [ox, y0], to: [ox, y1], role: 'fixed', width: 1.5 },
  { k: 'text', at: [x1 + 0.05 * (x1 - x0), -0.07 * (y1 - y0)], text: xl, size: 15, role: 'fixed' },
  { k: 'text', at: [ox + 0.1 * (x1 - x0), y1 + 0.01 * (y1 - y0)], text: yl, size: 15, role: 'fixed' },
];
const samples = (f: (x: number) => number, a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => cl(f(a + ((b - a) * i) / (k - 1))));
const V5: [number, number, number, number] = [-5, -3.2, 5, 3.2];

// ═════════════ 1. holonomic substitution ═════════════
/** A small (a₁, a₂) field picture centred at c with half-size h; local coordinates span ±2. */
const rowField = (c: V2, h: number, f: (x: V2) => V2, step: number, role: Role = 'accent'): El2[] => [
  poly(rectPts(2 * h, 2 * h, c), 'fixed', false, 1.5),
  { k: 'field', f: (q: V2) => f([((q[0] - c[0]) / h) * 2, ((q[1] - c[1]) / h) * 2]), step, region: [c[0] - h * 0.92, c[1] - h * 0.92, c[0] + h * 0.92, c[1] + h * 0.92], role },
];
/** A polynomial in r₁, r₂ as monomials [coefficient, power of r₁, power of r₂]. */
type Poly = readonly (readonly [number, number, number])[];
const SUPS = ['', '', '²', '³', '⁴'];
const monoStr = (c: number, e1: number, e2: number) => {
  const vars = (e1 ? `r_1${SUPS[e1]}` : '') + (e2 ? `r_2${SUPS[e2]}` : '');
  const a = Math.abs(c), body = vars === '' ? n(a) : (a === 1 ? '' : n(a)) + vars;
  return { neg: c < 0, body };
};
const polyStr = (pl: Poly) => {
  let s = '';
  for (const [c, e1, e2] of pl) {
    if (c === 0) continue;
    const { neg, body } = monoStr(c, e1, e2);
    s += s === '' ? (neg ? `−${body}` : body) : (neg ? ` − ${body}` : ` + ${body}`);
  }
  return s || '0';
};
const polyAt = (pl: Poly, r: V2) => pl.reduce((s, [c, e1, e2]) => s + c * r[0] ** e1 * r[1] ** e2, 0);
/** ∂/∂r₁ (k = 0) or ∂/∂r₂ (k = 1). */
const polyD = (pl: Poly, k: 0 | 1): Poly => pl.filter((m) => m[1 + k]! > 0).map(([c, e1, e2]): readonly [number, number, number] => (k === 0 ? [c * e1, e1 - 1, e2] : [c * e2, e1, e2 - 1]));
const polyNeg = (pl: Poly): Poly => pl.map(([c, e1, e2]) => [-c, e1, e2] as const);
/** Candidate h(r) for a holonomic constraint s = h(r). */
const H_POLYS: Poly[] = [
  [[1, 2, 1]],               // r₁²r₂
  [[3, 1, 1], [1, 0, 2]],    // 3r₁r₂ + r₂²
  [[1, 1, 2]],               // r₁r₂²
  [[1, 2, 0], [2, 1, 1]],    // r₁² + 2r₁r₂
  [[1, 3, 0], [-1, 1, 1]],   // r₁³ − r₁r₂
];
type PPt = { h: Poly | null; a1: Poly; a2: Poly; r: V2 };
/** (∂a₁/∂r₂, ∂a₂/∂r₁) at the marked r. */
const crossAt = ({ a1, a2, r }: PPt): V2 => [cl(polyAt(polyD(a1, 1), r)), cl(polyAt(polyD(a2, 0), r))];
const PG = 6; // the partials panel spans ±PG
const ppPanel = (): El2[] => [
  ...Array.from({ length: 2 * PG + 1 }, (_, k) => k - PG).flatMap((t): El2[] => [
    seg([t, -PG], [t, PG], 'fixed', t === 0 ? 1.6 : 0.6), seg([-PG, t], [PG, t], 'fixed', t === 0 ? 1.6 : 0.6)]),
  ...[-4, -2, 2, 4].flatMap((t): El2[] => [txt([t, -0.45], n(t), 'fixed', 12), txt([-0.45, t], n(t), 'fixed', 12)]),
  { k: 'segment', a: [-PG, -PG], b: [PG, PG], role: 'fixed', width: 1.5, dash: true, opacity: 0.6 },
  txt([PG - 0.4, -1], '∂a_1/∂r_2', 'fixed', 18), txt([1.5, PG - 0.4], '∂a_2/∂r_1', 'fixed', 18),
];
P.push(defineProbe<PPt, V2>({
  id: 'constraints.holonomic-substitution-ok/partials-point', concept: 'constraints.holonomic-substitution-ok', pattern: 'place-point',
  prompt: 'Place the two cross partials at r.', difficulty: 3,
  generate: (r) => {
    const rp: V2 = [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])];
    if (r() < 0.5) {
      const h = r.pick(H_POLYS);
      return { h, a1: polyNeg(polyD(h, 0)), a2: polyNeg(polyD(h, 1)), r: rp };
    }
    if (r() < 0.5) {
      // a₁ = p r₁r₂ + k r₁², a₂ = q r₁² + m r₂ with p ≠ 2q: not a gradient
      const q = r.pick([-1, 1]), p = until(r, (rr) => rr.pick([-2, -1, 1, 2]), (x) => x !== 2 * q);
      return { h: null, a1: [[p, 1, 1], [r.int(-1, 1), 2, 0]], a2: [[q, 2, 0], [r.pick([-2, -1, 1, 2]), 0, 1]], r: rp };
    }
    // a₁ = p r₂² + k r₁, a₂ = q r₁r₂ with q ≠ 2p
    const p = r.pick([-1, 1]), q = until(r, (rr) => rr.pick([-2, -1, 1, 2]), (x) => x !== 2 * p);
    return { h: null, a1: [[p, 0, 2], [r.pick([-2, -1, 1, 2]), 1, 0]], a2: [[q, 1, 1], [r.int(-1, 1), 0, 2]], r: rp };
  },
  scene: (i) => scene2([-7, -6.8, 21, 6.8],
    ...ppPanel(),
    txt([14, 5.6], 'ṡ = −(a_1 ṙ_1 + a_2 ṙ_2)', 'given', 22),
    ...(i.h ? [txt([14, 3.6], `s = ${polyStr(i.h)}`, 'given', 24), txt([14, 2.2], 'so a = −∇s', 'given', 18)]
      : [txt([14, 3.6], `a_1 = ${polyStr(i.a1)}`, 'given', 22), txt([14, 2.2], `a_2 = ${polyStr(i.a2)}`, 'given', 22)]),
    txt([14, 0.4], `at r = (${n(i.r[0])}, ${n(i.r[1])})`, 'accent', 22)),
  widget: () => ({ k: 'point', start: [-5, 5], snap: 1 }),
  truth: (i) => crossAt(i),
  tolerance: 0.3,
  reveal: (i) => {
    const t = crossAt(i), safe = t[0] === t[1];
    return [truthPoint(t, `(${n(t[0])}, ${n(t[1])})`), seg(t, [t[0], 0], 'truth', 1.5, true), seg(t, [0, t[1]], 'truth', 1.5, true),
      truthText([14, -2.2], `∂a_1/∂r_2 = ${polyStr(polyD(i.a1, 1))}`, 18), truthText([14, -3.4], `∂a_2/∂r_1 = ${polyStr(polyD(i.a2, 0))}`, 18),
      truthText([14, -5.2], safe ? 'partials agree: safe' : 'off diagonal: spurious', 20)];
  },
  hints: (i) => {
    const t = crossAt(i), c: V2 = [t[0] + 0.5, t[1] - 0.5];
    return [
      [box([14, i.h ? 2.9 : 2.9], 12, 2.6)],
      [note([14, -1.2], i.h ? 'a_1 = −∂s/∂r_1' : 'x: ∂a_1/∂r_2 first', 16)],
      [poly(rectPts(3, 3, c), 'hint', false, 2.5)],
      [note([14, -2.6], i.h ? `a_1 = ${polyStr(i.a1)}` : `∂a_1/∂r_2 = ${polyStr(polyD(i.a1, 1))}`, 16),
        note([14, -3.8], i.h ? `a_2 = ${polyStr(i.a2)}` : `∂a_2/∂r_1 = ${polyStr(polyD(i.a2, 0))}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const t = crossAt(i); return t[0] !== 0 && dst(p, [-t[0], -t[1]]) < 0.3; }, hint: () => [note([14, -5.6], 'a = −∇s: keep the minus', 15)] },
    { test: (p, i) => { const t = crossAt(i); return t[0] !== t[1] && dst(p, [t[1], t[0]]) < 0.3; }, hint: () => [note([14, -5.6], 'across: ∂a_1/∂r_2', 15)] },
    { test: (p, i) => { const t = crossAt(i); return t[0] !== t[1] && Math.abs(p[0] - p[1]) < 0.3; }, hint: () => [note([14, -5.6], 'not a gradient: may differ', 15)] },
  ],
}));

type Row = { A: number; B: number; C: number; Dd: number; safe: boolean };
P.push(defineProbe<{ rows: Row[] }, number[]>({
  id: 'constraints.holonomic-substitution-ok/pick-safe-rows', concept: 'constraints.holonomic-substitution-ok', pattern: 'pick-picture',
  prompt: 'Pick every row safe to substitute.', difficulty: 3,
  generate: (r) => {
    const flags = r.shuffle([true, false, r() < 0.5, r() < 0.5]);
    const rows = flags.map((safe): Row => {
      if (safe) { const B = r.pick([-2, -1, 1, 2]); return { A: r.int(-1, 1), B, C: B, Dd: r.int(-1, 1), safe }; }
      const [B, C] = until(r, (rr) => [rr.int(-2, 2), rr.int(-2, 2)] as const, ([b, c]) => b !== c);
      return { A: r.int(-1, 1), B, C, Dd: r.int(-1, 1), safe };
    });
    return { rows };
  },
  scene: () => scene2(V5,
    txt([0, 2.3], 'ṡ = −(a_1 ṙ_1 + a_2 ṙ_2)', 'given', 28),
    txt([0, 0.9], 'substitute ṡ into L', 'given', 18),
    txt([0, -0.3], 'safe ⇔ a = ∇h', 'accent', 22)),
  widget: ({ rows }) => ({ k: 'pick', options: rows.map(({ A, B, C, Dd }) => card([-4.2, -1.9, 4.2, 1.9],
    ...rowField([-2.1, 0], 1.75, ([x, y]) => [A * x + B * y, C * x + Dd * y], 0.5),
    txt([2, 0.55], `a_1 = ${linStr([[A, 'r_1'], [B, 'r_2']])}`, 'given', 15),
    txt([2, -0.55], `a_2 = ${linStr([[C, 'r_1'], [Dd, 'r_2']])}`, 'given', 15))) }),
  truth: ({ rows }) => rows.map((x, i) => (x.safe ? i : -1)).filter((i) => i >= 0),
  reveal: ({ rows }) => [
    ...rows.map((x, k) => truthText([-3.6 + 2.4 * k, -1.5], `${'ABCD'[k]}: ${n(x.B)} ${x.B === x.C ? '=' : '≠'} ${n(x.C)}`, 17)),
    truthText([0, -2.5], 'equal partials: holonomic', 16)],
  hints: () => [
    [box([0, -0.3], 4.2, 0.8)],
    [note([0, -1.3], 'compare cross partials', 16)],
    [note([0, -2.1], '∂a_1/∂r_2 vs ∂a_2/∂r_1', 16)],
    [note([-3.2, 1.6], 'a = (r_2, r_1):', 15), note([-3.2, 1.1], '1 = 1 ✓', 15)],
  ],
  misconceptions: [
    { test: (p, { rows }) => p.some((k) => !rows[k]!.safe), hint: () => [note([0, -2.8], 'unequal partials: spurious terms', 15)] },
    { test: (p, { rows }) => rows.some((x, k) => x.safe && !p.includes(k)), hint: () => [note([0, -2.8], 'equal cross terms are safe', 15)] },
  ],
}));

// ═════════════ 2. rolling disk ground forces ═════════════
type Roll = { h: number; s: 1 | -1; tw: 1 | -1 };
const rollDisk = (h: number, s: number, tw: number, c: V2 = [0, 0], sc = 1, lab = true): El2[] => [
  seg(addP(c, mulP(u(h), -0.9 * sc)), addP(c, mulP(u(h), 0.9 * sc)), 'given', 12),
  pt(c, 'given'),
  arr(c, addP(c, mulP(u(h), 1.8 * sc * s)), 'accent', lab ? 'v' : undefined, 3),
  ...spin(c, tw, 'accent', lab ? 'θ̇' : undefined, 0.6 * sc, [-0.95 * sc, 0.75 * sc]),
];
P.push(defineProbe<Roll, number>({
  id: 'constraints.rolling-disk-forces/side-force-direction', concept: 'constraints.rolling-disk-forces', pattern: 'set-angle',
  prompt: 'Which way does the ground push sideways?', difficulty: 2,
  generate: (r) => ({ h: r.int(0, 11) * 30, s: r.sign(), tw: r.sign() }),
  scene: ({ h, s, tw }) => scene2(V5, ...rollDisk(h, s, tw), txt([-3.6, 2.7], 'top view', 'fixed', 15), txt([3.4, 2.7], 'rolling, turning', 'given', 15)),
  widget: ({ h }) => ({ k: 'angle', center: [0, 0], radius: 2.2, start: (h + 45) * D }),
  truth: ({ h, s, tw }) => wrapD(h + 90 * s * tw) * D,
  tolerance: 15 * D,
  reveal: ({ h, s, tw }) => [truthArrow([0, 0], mulP(u(h + 90 * s * tw), 2.2), 'm ρ θ̇ φ̇')],
  hints: ({ h, s, tw }) => {
    const v: V2 = mulP(u(h), 1.8 * s), vl = rotP(v, tw * 35);
    const sg = s * tw, Cc = mulP(u(h + 90 * sg), 2.4);
    return [
      [ring([0, 0], 1.15)],
      [nudge([0, 0], vl, 'v later')],
      [{ k: 'param', f: (t: number) => addP(Cc, rotP(mulP(Cc, -1), (tw * t) / D)), from: -0.4, to: 1.1, role: 'hint', width: 2, dash: true }, pt(Cc, 'hint', 'centre', 6)],
      [nudge(v, vl), note(addP(lerpP(v, vl, 0.5), mulP(unitP(addP(v, vl)), 0.5)), 'Δv', 17)],
    ];
  },
  misconceptions: [
    { test: (p, { h, s, tw }) => Math.abs(wrapD(p / D - (h - 90 * s * tw))) < 25, hint: () => [note([0, -2.7], 'push toward the turn', 16)] },
    { test: (p, { h }) => lineAng(u(p / D), u(h)) < 25, hint: () => [note([0, -2.7], 'sideways, not along v', 16)] },
  ],
}));

type Dbl = { F0: number; kt: number; kp: number };
const KK: [number, number][] = [[2, 1], [1, 2], [2, 2], [3, 1], [1, 3], [0.5, 2], [2, 0.5], [0.5, 1], [1, 0.5], [4, 1]];
const TRS_Y = 3.2, TRS_R = 2.0, TRS_F = 0.3; // disks' height, turning radius before, force arrow per unit
const TRS_B: V2 = [2.6, TRS_Y], TRS_A: V2 = [10.4, TRS_Y];
/** A disk heading +x, turning left: speed arrow (× kp), curl (× kt) and its dashed turning path of radius R. */
const trsDisk = (c: V2, kp: number, kt: number, before: boolean): El2[] => {
  const R = (TRS_R * kp) / kt, Cc = addP(c, [0, R]), sweep = Math.min(2.6 / R, 4.5);
  return [
    { k: 'param', f: (t: number) => addP(Cc, [R * Math.sin(t), -R * Math.cos(t)]), from: -0.5 / R, to: sweep, role: 'fixed', width: 2, dash: true },
    seg(addP(c, [-0.8, 0]), addP(c, [0.8, 0]), 'given', 11), pt(c, 'given'),
    arr(addP(c, [0.9, 0]), addP(c, [0.9 + 1.2 * kp, 0]), 'accent', before ? 'ρφ̇' : kp === 1 ? 'ρφ̇ same' : `ρφ̇ × ${n(kp)}`, 3),
    ...spin(c, 1, 'accent', before ? 'θ̇' : kt === 1 ? 'θ̇ same' : `θ̇ × ${n(kt)}`, 0.4, [-1.3, -0.6]),
  ];
};
P.push(defineProbe<Dbl, number>({
  id: 'constraints.rolling-disk-forces/turn-rate-scaling', concept: 'constraints.rolling-disk-forces', pattern: 'set-value',
  prompt: 'How big is the new sideways force?', difficulty: 2,
  generate: (r) => until(r, (rr) => { const [kt, kp] = rr.pick(KK); return { F0: rr.pick([2, 3, 4]), kt, kp }; }, (x) => x.F0 * x.kt * x.kp <= 16),
  scene: ({ F0, kt, kp }) => scene2([-0.8, -2.4, 16.8, 8.8],
    { k: 'numberline', from: 0, to: 16, step: 1, role: 'fixed' },
    ...trsDisk(TRS_B, 1, 1, true), txt([TRS_B[0], TRS_Y - 1.6], 'before', 'given', 16),
    arr(addP(TRS_B, [0, 0.55]), addP(TRS_B, [0, 0.55 + TRS_F * F0]), 'accent', `F = ${F0}`, 3),
    ...trsDisk(TRS_A, kp, kt, false), txt([TRS_A[0], TRS_Y - 1.6], 'after', 'given', 16),
    { k: 'point', at: [F0, 0], role: 'accent', size: 7, label: `before ${F0}` }),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ F0, kt, kp }) => F0 * kt * kp,
  reveal: ({ F0, kt, kp }) => [truthPoint([F0 * kt * kp, 0], n(F0 * kt * kp)), arr(addP(TRS_A, [0, 0.55]), addP(TRS_A, [0, 0.55 + TRS_F * F0 * kt * kp]), 'truth', undefined, 3),
    truthText([6.5, 7.6], `${F0} × ${n(kt)} × ${n(kp)}`, 18)],
  hints: ({ F0, kt, kp }) => {
    const t = F0 * kt * kp;
    return [
      [ring(addP(TRS_A, [0.4, 0]), 1.5)],
      [note([6.5, 7.6], 'F = m ρ θ̇ φ̇', 18)],
      [bracket(Math.max(0, t - 2), Math.min(16, t + 2))],
      [note([6.5, 6.8], `${F0} × ${n(kt)} = ${n(F0 * kt)} first`, 16)],
    ];
  },
  misconceptions: [
    { test: (x, { F0, kt, kp }) => kp !== 1 && x === F0 * kt, hint: () => [note([8, -2], 'φ̇ changed too', 16)] },
    { test: (x, { F0, kt, kp }) => kt !== 1 && x === F0 * kp, hint: () => [note([8, -2], 'θ̇ changed too', 16)] },
    { test: (x, { F0, kt, kp }) => x === F0 * (kt + kp) - F0 && kt * kp !== kt + kp - 1, hint: () => [note([8, -2], 'factors multiply, not add', 16)] },
    { test: (x, { F0, kt, kp }) => kt !== 1 && x === (F0 * kp) / kt, hint: () => [note([8, -2], 'tighter turn, more push', 16)] },
  ],
}));

// The total ground force is m(ẍ, ÿ): a forward part m ρ φ̈ along the heading plus the sideways part m ρ θ̇ φ̇ toward the turn.
type TGF = { h: number; tw: 1 | -1; fa: number; fs: number };
const tgfParts = ({ h, tw, fa, fs }: TGF): [V2, V2] => [mulP(u(h), fa), mulP(u(h + 90 * tw), fs)];
const TGF_LEG: V2 = [3.5, 1.7];
const chevrons = (c: V2, a: number, role: Role = 'accent'): El2[] => [-0.22, 0.22].flatMap((o) => {
  const tip = addP(c, mulP(u(a), o + 0.2));
  return [seg(addP(tip, mulP(u(a + 140), 0.32)), tip, role, 3), seg(addP(tip, mulP(u(a - 140), 0.32)), tip, role, 3)];
});
P.push(defineProbe<TGF, V2>({
  id: 'constraints.rolling-disk-forces/total-ground-force', concept: 'constraints.rolling-disk-forces', pattern: 'place-vector',
  prompt: 'Draw the total ground push.', difficulty: 3,
  generate: (r) => ({ h: r.int(0, 11) * 30, tw: r.sign(), fa: r.pick([-1.5, -1, 1, 1.5]), fs: r.pick([1, 1.5, 2]) }),
  scene: (i) => scene2(V5, { k: 'grid', step: 0.5, role: 'fixed' }, ...rollDisk(i.h, 1, i.tw),
    txt([-3.6, 2.7], 'top view', 'fixed', 15),
    txt([-3.6, 2.0], `m ρ φ̈ = ${n(i.fa)}`, 'given', 17), txt([-3.6, 1.35], `|m ρ θ̇ φ̇| = ${n(i.fs)}`, 'given', 17),
    txt([TGF_LEG[0], 2.7], i.fa > 0 ? 'speeding up' : 'slowing down', 'accent', 15), ...chevrons(TGF_LEG, i.fa > 0 ? i.h : i.h + 180)),
  widget: ({ h }) => ({ k: 'vector', from: [0, 0], start: mulP(u(h + 180), 1), snap: 0.1 }),
  truth: (i) => addP(...tgfParts(i)),
  tolerance: 0.3,
  reveal: (i) => {
    const [fwd, side] = tgfParts(i), F = addP(fwd, side);
    return [truthArrow([0, 0], F, 'F'), seg([0, 0], fwd, 'truth', 2, true), seg(fwd, F, 'truth', 2, true), truthText([3.4, -2.6], 'forward + sideways', 17)];
  },
  hints: (i) => {
    const [fwd, side] = tgfParts(i);
    return [
      [ring(TGF_LEG, 0.65)],
      [seg(mulP(u(i.h), -2.8), mulP(u(i.h), 2.8), 'hint', 2, true), seg(mulP(u(i.h + 90), -2.8), mulP(u(i.h + 90), 2.8), 'hint', 2, true)],
      [arr([0, 0], fwd, 'hint', 'm ρ φ̈', 3)],
      [arr(fwd, addP(fwd, side), 'hint', undefined, 3), note([-3.4, -2.6], 'add tip-to-tail', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, tgfParts(i)[0]) < 0.4, hint: () => [note([0, -2.7], 'turning adds sideways push', 15)] },
    { test: (p, i) => dst(p, tgfParts(i)[1]) < 0.4, hint: () => [note([0, -2.7], 'speed change pushes forward', 15)] },
    { test: (p, i) => { const [f, s] = tgfParts(i); return dst(p, subP(f, s)) < 0.4; }, hint: () => [note([0, -2.7], 'sideways is toward turn', 15)] },
    { test: (p, i) => { const [f, s] = tgfParts(i); return dst(p, subP(s, f)) < 0.4; }, hint: () => [note([0, -2.7], 'forward part follows φ̈', 15)] },
  ],
}));

// ═════════════ 3. stacked finger dynamics ═════════════
const palmFingers = (ns: readonly number[], x0 = -4.2, w = 4.6, hi?: { f: number; link: number }): El2[] => {
  const k = ns.length, gap = w / k;
  const els: El2[] = [poly(rectPts(w + 0.4, 0.5, [x0 + w / 2, -2.55]), 'fixed', true, 1.5)];
  ns.forEach((m, i) => {
    const bx = x0 + gap * (i + 0.5), pts = chainPts([bx, -2.3], [bx + 0.3, 1.2], m, 0.5);
    els.push(armEl(pts, 'given', 10));
    if (hi && hi.f === i) els.push(seg(pts[hi.link]!, pts[hi.link + 1]!, 'accent', 14));
    els.push(txt([bx, 1.75], `${i + 1}`, 'fixed', 15));
  });
  return els;
};
P.push(defineProbe<{ ns: number[] }, number>({
  id: 'constraints.stacked-finger-dynamics/size-of-mf', concept: 'constraints.stacked-finger-dynamics', pattern: 'count',
  prompt: 'M_f is N×N. What is N?', difficulty: 1,
  generate: (r) => ({ ns: Array.from({ length: r.int(2, 3) }, () => r.int(2, 4)) }),
  scene: ({ ns }) => scene2(V5, ...palmFingers(ns), txt([2.4, 2.6], 'M_f θ̈ + C_f θ̇ + N_f = τ', 'given', 20), txt([-1.9, 2.6], 'all fingers', 'given', 16)),
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ ns }) => ns.reduce((a, b) => a + b, 0),
  reveal: ({ ns }) => {
    const N = ns.reduce((a, b) => a + b, 0), S = 3, x0 = 1.2, y0 = 1.6;
    let off = 0;
    const els: El2[] = [poly(rectPts(S, S, [x0 + S / 2, y0 - S / 2]), 'fixed', false, 1.5)];
    for (const m of ns) { const a = (off / N) * S, b = ((off + m) / N) * S; els.push(poly([[x0 + a, y0 - a], [x0 + b, y0 - a], [x0 + b, y0 - b], [x0 + a, y0 - b]], 'truth', true, 2)); off += m; }
    return [...els, truthText([x0 + S / 2, y0 - S - 0.45], `${N} × ${N}`, 20)];
  },
  hints: ({ ns }) => [
    [ring([-4.2 + 4.6 / ns.length / 2, -1.2], 0.9)],
    [note([2.4, 1.6], 'row per joint', 16)],
    [note([2.4, 0.9], `more than ${Math.max(...ns)}`, 16)],
    [note([-4.2 + 4.6 / ns.length / 2 - 0.2, 2.2], `n_1 = ${ns[0]}`, 15)],
  ],
  misconceptions: [
    { test: (p, { ns }) => p === ns.length, hint: () => [note([2.4, -2.6], 'count joints, not fingers', 15)] },
    { test: (p, { ns }) => p === Math.max(...ns) && ns.length > 1, hint: () => [note([2.4, -2.6], 'stack every finger', 15)] },
  ],
}));

type Blk = { ns: number[]; changed: number[]; link: number[]; opts: [number, number][] };
const blockCard = (k: number, [i, j]: [number, number]): Scene2 => {
  const S = 2.4, c = S / k, x0 = -S / 2, y0 = S / 2 + 0.2;
  const els: El2[] = [poly(rectPts(S, S, [0, 0.2]), 'fixed', false, 1.5)];
  for (let a = 1; a < k; a++) { els.push(seg([x0 + a * c, y0], [x0 + a * c, y0 - S], 'fixed', 1)); els.push(seg([x0, y0 - a * c], [x0 + S, y0 - a * c], 'fixed', 1)); }
  els.push(poly(rectPts(c, c, [x0 + (j + 0.5) * c, y0 - (i + 0.5) * c]), 'accent', true, 2));
  return card([-1.8, -1.8, 1.8, 1.8], ...els, txt([0, -1.45], `block (${i + 1}, ${j + 1})`, 'given', 15));
};
P.push(defineProbe<Blk, number[]>({
  id: 'constraints.stacked-finger-dynamics/mass-change-blocks', concept: 'constraints.stacked-finger-dynamics', pattern: 'pick-picture',
  prompt: 'Pick every block of M_f that changes.', difficulty: 2,
  generate: (r) => {
    const k = r.int(2, 3), ns = Array.from({ length: k }, () => r.int(2, 3));
    const changed = k === 3 && r() < 0.4 ? r.shuffle([0, 1, 2]).slice(0, 2).sort() : [r.int(0, k - 1)];
    const off: [number, number][] = [];
    for (let i = 0; i < k; i++) for (let j = 0; j < k; j++) if (i !== j) off.push([i, j]);
    const diag: [number, number][] = Array.from({ length: k }, (_, i) => [i, i]);
    const opts = r.shuffle([...diag, ...r.shuffle(off).slice(0, 4 - k)]);
    return { ns, changed, link: changed.map((f) => r.int(0, ns[f]! - 1)), opts };
  },
  scene: ({ ns, changed, link }) => scene2(V5,
    ...palmFingers(ns, -4.2, 4.6, { f: changed[0]!, link: link[0]! }),
    ...(changed[1] !== undefined ? palmFingers(ns, -4.2, 4.6, { f: changed[1], link: link[1]! }).slice(1) : []),
    txt([2.4, 2.6], 'M_f θ̈ + C_f θ̇ + N_f = τ', 'given', 20),
    txt([2.4, 1.2], 'violet link: heavier', 'accent', 16)),
  widget: ({ ns, opts }) => ({ k: 'pick', options: opts.map((o) => blockCard(ns.length, o)) }),
  truth: ({ changed, opts }) => opts.map(([i, j], k) => (i === j && changed.includes(i) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ changed }) => [truthText([2.4, -0.6], changed.length > 1 ? 'those fingers only' : 'own block only', 18), truthText([2.4, -1.5], 'off-diagonal: 0', 18)],
  hints: ({ ns, changed }) => {
    const k = ns.length, bx = -4.2 + (4.6 / k) * (changed[0]! + 0.5);
    const S = 2.0, c = S / k, x0 = 1.4, y0 = 0.4;
    const zeros: El2[] = [];
    for (let i = 0; i < k; i++) for (let j = 0; j < k; j++) if (i !== j) zeros.push(note([x0 + (j + 0.5) * c, y0 - (i + 0.5) * c], '0', 16));
    return [
      [ring([bx, -0.5], 1.1)],
      [note([2.4, 0.5], 'own joints only', 16)],
      [note([2.4, -0.3], 'off-diagonal blocks: 0', 16)],
      [poly(rectPts(S, S, [x0 + S / 2, y0 - S / 2]), 'hint', false, 2), ...zeros],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => p.some((k) => opts[k]![0] !== opts[k]![1]), hint: () => [note([2.4, -2.6], 'fingers never share joints', 15)] },
    { test: (p, { opts, changed }) => p.some((k) => opts[k]![0] === opts[k]![1] && !changed.includes(opts[k]![0])), hint: () => [note([2.4, -2.6], 'only the heavier finger', 15)] },
  ],
}));

// ═════════════ 4. object dynamics in local coordinates ═════════════
const GB: V2 = [-2.4, 0.2], CB: V2 = [2.4, 0];
const gInBody = (phi: number): V2 => clP([-1.6 * Math.sin(phi * D), -1.6 * Math.cos(phi * D)]);
P.push(defineProbe<{ phi: number }, V2>({
  id: 'constraints.object-dynamics-local/gravity-in-body', concept: 'constraints.object-dynamics-local', pattern: 'place-vector',
  prompt: 'Draw gravity in the box’s own axes.', difficulty: 2,
  generate: (r) => ({ phi: r.pick([30, -30, 45, -45, 60, -60, 90, -90, 120, -120, 135, -135, 180]) }),
  scene: ({ phi }) => scene2(V5,
    { k: 'body', pose: { t: phi * D, x: GB[0], y: GB[1] }, shape: rectPts(1.9, 1.1), role: 'given', opacity: 0.35 },
    { k: 'frame', pose: { t: phi * D, x: GB[0], y: GB[1] }, len: 1.0, label: 'b' },
    arr(GB, addP(GB, [0, -1.6]), 'accent', 'mg'),
    { k: 'frame', pose: { t: 0, x: -4.4, y: -2.6 }, len: 0.5, role: 'fixed', label: 's' },
    txt([-2.4, 2.6], 'tilted box', 'given', 16),
    seg([0, -3], [0, 3], 'fixed', 1, true),
    { k: 'body', pose: { t: 0, x: CB[0], y: CB[1] }, shape: rectPts(1.9, 1.1), role: 'fixed', opacity: 0.25 },
    { k: 'frame', pose: { t: 0, x: CB[0], y: CB[1] }, len: 1.2, label: 'b' },
    txt([2.4, 2.6], 'box’s own view', 'given', 16)),
  widget: () => ({ k: 'vector', from: CB, start: addP(CB, [1.2, 0.8]), snap: 0.1 }),
  truth: ({ phi }) => clP(addP(CB, gInBody(phi))),
  tolerance: 0.3,
  reveal: ({ phi }) => [truthArrow(CB, addP(CB, gInBody(phi)), 'Rᵀ g')],
  hints: ({ phi }) => {
    const xb = u(phi), comp = -1.6 * Math.sin(phi * D);
    return [
      [ring(addP(GB, [0, -1.2]), 0.55)],
      [note([2.4, -2.5], `undo the ${n(phi)}° tilt`, 15)],
      [{ k: 'arrow', from: CB, to: addP(CB, [0, -1.6]), role: 'hint', width: 2, dash: true, label: 'world down' }],
      [nudge(GB, addP(GB, mulP(xb, comp)), 'x_b part')],
    ];
  },
  misconceptions: [
    { test: (p, { phi }) => dst(p, addP(CB, [0, -1.6])) < 0.3 && dst(p, addP(CB, gInBody(phi))) > 0.3, hint: () => [note([2.4, -2.9], 'the box axes are tilted', 15)] },
    { test: (p, { phi }) => dst(p, addP(CB, gInBody(-phi))) < 0.3 && dst(p, addP(CB, gInBody(phi))) > 0.3, hint: () => [note([2.4, -2.9], 'turn the other way', 15)] },
  ],
}));

P.push(defineProbe<{ D0: number }, number[]>({
  id: 'constraints.object-dynamics-local/det-mo-sketch', concept: 'constraints.object-dynamics-local', pattern: 'sketch-curve',
  prompt: 'Sketch det M_o as pitch sweeps ±90°.', difficulty: 3,
  generate: (r) => ({ D0: r.pick([3, 3.5, 4, 4.5]) }),
  scene: ({ D0 }) => scene2([-4.2, -1.3, 4.6, 6.2],
    ...axes2(-3.4, 3.6, -0.3, 5.4, 'pitch', 'det M_o'),
    txt([-3, -0.45], '−90°', 'fixed', 14), txt([3, -0.45], '90°', 'fixed', 14),
    seg([-3, 0], [-3, 5.2], 'fixed', 1.5, true), seg([3, 0], [3, 5.2], 'fixed', 1.5, true),
    txt([-3, 5.6], 'J singular', 'given', 14), txt([3, 5.6], 'J singular', 'given', 14),
    { k: 'point', at: [0, D0], role: 'accent', size: 7, label: 'pitch 0' },
    txt([2.1, 4.3], 'M_o = JᵀMJ', 'given', 20)),
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 25, yMin: 0, yMax: 5 }),
  truth: ({ D0 }) => samples((x) => D0 * Math.cos(x * 30 * D) ** 2, -3, 3, 25),
  reveal: ({ D0 }) => [{ k: 'curve', f: (x: number) => D0 * Math.cos(x * 30 * D) ** 2, from: -3, to: 3, role: 'truth', width: 3 }, truthText([-2, 4.3], '(det J)² det M', 16)],
  hints: ({ D0 }) => [
    [box([2.1, 4.3], 2.6, 0.7)],
    [note([2.1, 3.4], 'det: (det J)² det M', 14)],
    [{ k: 'segment', a: [-3, 0], b: [3, 0], role: 'hint', width: 3 }, note([-1.6, -0.6], 'never below 0', 14), mark([3, 0]), mark([-3, 0])],
    [{ k: 'curve', f: (x: number) => Math.cos(x * 30 * D), from: -3, to: 3, role: 'hint', width: 2, dash: true }, note([1.4, 1.25], 'det J', 14), mark([0, D0])],
  ],
  // the default RMS tolerance (0.6) also passes D0·cos for D0 ≤ 3.5, so the sketch must also sit nearer cos² than cos
  judge: (p, { D0 }) => {
    const t = samples((x) => D0 * Math.cos(x * 30 * D) ** 2, -3, 3, 25), c = samples((x) => D0 * Math.cos(x * 30 * D), -3, 3, 25);
    const rms = (a: readonly number[]) => Math.sqrt(p.reduce((s, y, k) => s + (y - a[k]!) ** 2, 0) / p.length);
    const e = rms(t);
    return { ok: e <= 0.6 && e < rms(c), err: e };
  },
  misconceptions: [
    { test: (p, { D0 }) => { const c = samples((x) => D0 * Math.cos(x * 30 * D), -3, 3, 25); return Math.sqrt(p.reduce((s, y, k) => s + (y - c[k]!) ** 2, 0) / p.length) < 0.35; },
      hint: () => [note([0, 5.9], 'J appears twice: square it', 15)] },
    { test: (p, { D0 }) => (p[0]! + p[p.length - 1]!) / 2 > D0 * 0.45, hint: () => [note([0, 5.9], 'J singular: det M_o → 0', 15)] },
  ],
}));

// ── one Euler rate seen in the box's own axes: a column of J(x) ──
type Wig = { yaw: number; pitch: number; roll: number; rate: number };
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], k: number): V3 => [a[0]! * k, a[1]! * k, a[2]! * k];
const cl3 = (a: readonly number[]): V3 => [cl(a[0]!), cl(a[1]!), cl(a[2]!)];
const arr3 = (from: V3, to: V3, role: Role = 'accent', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const t3 = (at: V3, text: string, role: Role = 'given', size = 14): El3 => ({ k: 'text3', at, text, role, size });
/** A curled arrow about the axis d through c (counter-clockwise seen from the tip of d). */
const spin3 = (c: V3, d: V3, r = 0.4, role: Role = 'accent'): El3[] => {
  const uu = normalize(d), helper = Math.abs(uu[2]!) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const e1 = normalize(cross(helper, uu)), e2 = cross(uu, e1);
  const at = (a: number): V3 => add3(c, add3(sc3(e1, r * Math.cos(a)), sc3(e2, r * Math.sin(a))));
  const end = 1.5 * PI;
  return [{ k: 'path3', pts: Array.from({ length: 19 }, (_, k) => at(((end - 0.25) * k) / 18)), role }, arr3(at(end - 0.75), at(end), role, undefined, 4)];
};
/** ωᵇ for a pure yaw rate: the world z axis written in the box's axes, times the rate. */
const yawColumn = ({ yaw, pitch, roll, rate }: Wig): V3 => {
  const R = eulerZYX(yaw * D, pitch * D, roll * D);
  return cl3([R[2]![0]! * rate, R[2]![1]! * rate, R[2]![2]! * rate]);
};
const WB: V3 = [0, -3.4, 0]; // where the posed box sits; the box's own axes are drawn at the origin
P.push(defineProbe<Wig, V3>({
  id: 'constraints.object-dynamics-local/wiggle-one-angle', concept: 'constraints.object-dynamics-local', pattern: 'place-point',
  prompt: 'Only yaw changes: place ωᵇ in box axes.', difficulty: 4,
  generate: (r) => ({ yaw: r.pick([0, 30, 60]), pitch: r.pick([30, -30, 45, -45]), roll: r.pick([0, 30, -30]), rate: r.pick([1, 1.5]) }),
  scene: (i) => {
    const R = eulerZYX(i.yaw * D, i.pitch * D, i.roll * D), g = homog(R, WB);
    return scene3([
      { k: 'frame3', g: homog(eulerZYX(0, 0, 0), add3(WB, [0, 0, -1.3])), len: 0.6, role: 'fixed', label: 's' },
      { k: 'box3', g, half: [0.8, 0.5, 0.3], role: 'given', opacity: 0.35 },
      { k: 'frame3', g, len: 1.1, label: 'b' },
      ...(['x_b', 'y_b', 'z_b'] as const).map((lb, k) => t3(add3(WB, [R[0]![k]! * 1.35, R[1]![k]! * 1.35, R[2]![k]! * 1.35]), lb, (['x', 'y', 'z'] as const)[k], 14)),
      { k: 'axis3', point: WB, dir: [0, 0, 1], length: 3.4, role: 'fixed' },
      ...spin3(add3(WB, [0, 0, 1.5]), [0, 0, 1], 0.4),
      t3(add3(WB, [0, 0, 2.05]), `ψ̇ = ${n(i.rate)}`, 'accent', 16),
      t3(add3(WB, [0, 0, -2.0]), `θ = ${n(i.pitch)}°, φ = ${n(i.roll)}°`, 'given', 15),
      t3(add3(WB, [0, 0, -2.45]), `ψ = ${n(i.yaw)}°`, 'given', 15),
      { k: 'box3', g: homog(eulerZYX(0, 0, 0), [0, 0, 0]), half: [0.8, 0.5, 0.3], role: 'fixed', opacity: 0.12 },
      { k: 'frame3', g: homog(eulerZYX(0, 0, 0), [0, 0, 0]), len: 1.6 },
      t3([1.8, 0, 0], 'x_b', 'x'), t3([0, 1.8, 0], 'y_b', 'y'), t3([0, 0, 1.8], 'z_b', 'z'),
      ...([[1, 0, 0], [0, 1, 0], [0, 0, 1]] as V3[]).flatMap((e): El3[] => [{ k: 'point3', at: e, role: 'fixed', size: 0.04 }]),
      t3([0, 0, -1.3], 'box’s own axes', 'given', 15),
    ], { distance: 9, target: [0, -1.7, 0.2], yaw: -0.35, pitch: 0.3 });
  },
  widget: () => ({ k: 'point3', start: [1.2, -1.1, -0.6], snap: 0.05 }),
  truth: (i) => yawColumn(i),
  tolerance: 0.2,
  reveal: (i) => {
    const w = yawColumn(i);
    return [arr3([0, 0, 0], w, 'truth', 'ωᵇ = J col 1', 4),
      { k: 'path3', pts: [[0, 0, 0], [w[0], 0, 0], [w[0], w[1], 0], w], role: 'truth', width: 1.5 }];
  },
  hints: (i) => {
    const w = yawColumn(i);
    return [
      [{ k: 'sphere3', c: add3(WB, [0, 0, 1.5]), r: 0.45, role: 'hint', opacity: 0.2 }],
      [t3(add3(WB, [0, 0, 2.5]), 'world z, box axes', 'hint', 15)],
      [{ k: 'sphere3', c: [0, 0, 0], r: i.rate, role: 'hint', opacity: 0.1 }, t3([0, -1.2, 1.5], 'length = ψ̇', 'hint', 15)],
      [{ k: 'segment3', a: [0, 0, 0], b: [w[0], 0, 0], role: 'hint', width: 6 }, t3([w[0], 0, -0.3], 'x: −ψ̇ sin θ', 'hint', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0], p[1], p[2] - i.rate) < 0.2, hint: () => [t3([0, 1.2, -1.0], 'world z ≠ z_b here', 'hint', 15)] },
    { test: (p, i) => { const w = yawColumn(i); return Math.hypot(p[0] + w[0], p[1] - w[1], p[2] - w[2]) < 0.2; }, hint: () => [t3([0, 1.2, -1.0], 'pitch sign: x flips', 'hint', 15)] },
  ],
}));

// ── a bead on a curve in its chart coordinate x: the JᵀMJ̇ ẋ force ──
type Chart = { a: number; x: number; xd: number };
const chartQ = ({ a, x, xd }: Chart) => cl(4 * a * a * x * xd * xd);
const CHS = 1.6; // drawing scale
P.push(defineProbe<Chart, number>({
  id: 'constraints.object-dynamics-local/chart-coriolis', concept: 'constraints.object-dynamics-local', pattern: 'set-value',
  prompt: 'Which coordinate force keeps ẍ at zero?', difficulty: 4,
  generate: (r) => ({ a: r.pick([0.5, 1]), x: r.pick([-1, -0.5, 0.5, 1]), xd: r.pick([1, 1.5]) }),
  scene: ({ a, x, xd }) => {
    const B: V2 = [x * CHS, a * x * x * CHS], t = unitP([1, 2 * a * x]);
    return scene2([-7, -1.6, 7, 4.6],
      { k: 'param', f: (s: number) => [s * CHS, a * s * s * CHS], from: -1.6, to: 1.6, role: 'fixed', width: 3 },
      seg([-2.8, 0], [2.8, 0], 'fixed', 1), seg([x * CHS, 0], B, 'fixed', 1, true), txt([x * CHS, -0.4], 'x', 'given', 16),
      pt(B, 'given', undefined, 9), arr(B, addP(B, mulP(t, 1.3)), 'accent', `ẋ = ${n(xd)}`),
      txt([4.6, 4.0], `p = (x, ${a === 1 ? '' : n(a)}x²)`, 'given', 20), txt([4.6, 3.1], `m = 1, x = ${n(x)}`, 'given', 18),
      txt([4.6, 2.2], 'no gravity', 'given', 16), txt([4.6, 1.3], 'M̄ = JᵀMJ', 'given', 18),
      txt([-4.6, 4.0], 'Q: force on x', 'accent', 16));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => chartQ(i),
  tolerance: 0.25,
  live: ({ a, x }, q) => {
    const B: V2 = [x * CHS, a * x * x * CHS], J: V2 = [1, 2 * a * x], Lj = lenP(J);
    return Math.abs(q) < 1e-9 ? [] : [{ k: 'arrow', from: B, to: addP(B, mulP(unitP(J), (0.25 * q) / Lj)), role: 'pred', width: 3, label: 'tangent push' } as El2];
  },
  reveal: (i) => {
    const B: V2 = [i.x * CHS, i.a * i.x * i.x * CHS], Fy = 2 * i.a * i.xd * i.xd;
    return [truthArrow(B, addP(B, [0, 0.3 * Fy]), `F = (0, ${n(Fy)})`), truthText([-4.6, 2.6], `Q = JᵀF = ${n(chartQ(i))}`, 18), truthText([-4.6, 1.6], 'from JᵀMJ̇ ẋ', 18)];
  },
  hints: (i) => {
    const B: V2 = [i.x * CHS, i.a * i.x * i.x * CHS], Fy = 2 * i.a * i.xd * i.xd;
    return [
      [ring(B, 0.5)],
      [note([-4.6, 3.2], 'height speed changes', 15), nudge(addP(B, [0.6, 0]), addP(B, [0.6, 0.9]), 'ÿ')],
      [note([-4.6, 2.4], `ÿ = 2·${n(i.a)}·ẋ²`, 16), { k: 'arrow', from: B, to: addP(B, [0, 0.3 * Fy]), role: 'hint', width: 2, dash: true, label: `F_y = ${n(Fy)}` }],
      [note([-4.6, 1.6], `Q = JᵀF, J = (1, ${n(2 * i.a * i.x)})`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => Math.abs(q - 2 * i.a * i.xd * i.xd) < 0.2 && Math.abs(chartQ(i) - 2 * i.a * i.xd * i.xd) > 0.25, hint: () => [note([-4.6, 0.8], 'that is F: now JᵀF', 15)] },
    { test: (q, i) => Math.abs(q) < 0.2, hint: () => [note([-4.6, 0.8], 'the curve bends: push needed', 15)] },
    { test: (q, i) => Math.abs(q + chartQ(i)) < 0.2, hint: () => [note([-4.6, 0.8], 'check the sign of x', 15)] },
  ],
}));

// ═════════════ 5. standing assumptions on the grasp ═════════════
type Asm = 'spare' | 'slip' | 'closure';
const ASM_CARD: Record<Asm, string> = { closure: 'force closure', spare: 'J_h square', slip: 'inside cones' };
const BLK: V2 = [0, 0.3];
const LCP: V2 = [-1.3, 0.3], RCP: V2 = [1.3, 0.3];
/** side: which finger is special (0 left, 1 right); half: cone half-angle; tilts: each force's tilt off the normal (deg);
 *  nl: joints on the special finger (spare); low: the closure case pushes from below (nothing stops sliding). */
type AsmI = { s: Asm; order: Asm[]; side: 0 | 1; half: number; tilts: [number, number]; nl: number; low: boolean; hs: [number, number] };
const asmGen = (r: Rng): AsmI => {
  const s = r.pick(['spare', 'slip', 'closure'] as const), side = r.pick([0, 1] as const);
  const half = Math.round(Math.atan(r.pick([0.3, 0.4, 0.5, 0.6, 0.7])) / D);
  const inside = () => r.sign() * r.int(0, Math.max(0, half - 8));
  const tilts: [number, number] = [inside(), inside()];
  if (s === 'slip') tilts[side] = r.sign() * (half + r.int(10, 25));
  return { s, order: r.shuffle(['spare', 'slip', 'closure'] as Asm[]), side, half, tilts, nl: r.pick([3, 4]), low: r() < 0.5,
    hs: [r.pick([-0.5, -0.25, 0, 0.25, 0.5]), r.pick([-0.5, -0.25, 0, 0.25, 0.5])] };
};
/** The force direction (deg) at contact k for tilt t off the inward normal. */
const asmDir = (k: number, t: number) => (k === 0 ? t : 180 - t);
const asmScene = (i: AsmI): El2[] => {
  const els: El2[] = [poly(rectPts(2.6, 1.8, BLK), 'given', true, 2)];
  if (i.s === 'closure') {
    if (i.low) {
      const xs = [-0.8 + 0.2 * i.hs[0], 0.7 + 0.2 * i.hs[1]];
      for (const x of xs) els.push(seg([x, -2.9], [x, -0.65], 'fixed', 9), arr([x, -1.6], [x, -0.62], 'accent', undefined, 2.5));
      els.push(arr(BLK, [0, -1.1], 'accent', 'mg'), txt([0, 2.6], 'no friction', 'given', 16), txt([-1.6, -2.5], '1 joint', 'fixed', 14), txt([1.5, -2.5], '1 joint', 'fixed', 14));
      return els;
    }
    const [h1, h2] = i.hs.map((h) => BLK[1] + h) as [number, number];
    els.push(seg([-4.2, h1], [-1.3, h1], 'fixed', 9), seg([4.2, h2], [1.3, h2], 'fixed', 9),
      poly(rectPts(0.7, 0.6, [-3.6, h1]), 'fixed', true, 1.5), poly(rectPts(0.7, 0.6, [3.6, h2]), 'fixed', true, 1.5),
      arr([-2.3, h1], [-1.35, h1], 'accent', undefined, 2.5), arr([2.3, h2], [1.35, h2], 'accent', undefined, 2.5),
      arr(BLK, [0, -1.5], 'accent', 'mg'), txt([0, 2.6], 'no friction', 'given', 16), txt([-3.6, h1 - 0.8], '1 joint', 'fixed', 14), txt([3.6, h2 - 0.8], '1 joint', 'fixed', 14));
    return els;
  }
  const nls = [2, 2]; if (i.s === 'spare') nls[i.side] = i.nl;
  els.push(armEl(chainPts([-3.6, -2.6], subP(LCP, [0.15, 0]), nls[0]!, -0.5), 'given', 9), armEl(chainPts([3.6, -2.6], addP(RCP, [0.15, 0]), nls[1]!, 0.5), 'given', 9),
    coneA(LCP, [1, 0], i.half, 1.1), coneA(RCP, [-1, 0], i.half, 1.1),
    txt([-3.9, 1.4], `${nls[0]} joints`, 'fixed', 14), txt([3.9, 1.4], `${nls[1]} joints`, 'fixed', 14), txt([0, 2.6], 'point + friction', 'given', 16));
  [LCP, RCP].forEach((c, k) => {
    const d = u(asmDir(k, i.tilts[k]!));
    els.push(arr(c, addP(c, mulP(d, 1.25)), 'accent', undefined, 3), txt(addP(c, [k === 0 ? -0.4 : 0.4, 0.55]), `f_${k + 1}`, 'accent', 17));
  });
  return els;
};
P.push(defineProbe<AsmI, number>({
  id: 'constraints.hand-grasp-assumptions/which-fails', concept: 'constraints.hand-grasp-assumptions', pattern: 'pick-picture',
  prompt: 'Which standing assumption fails here?', difficulty: 2,
  generate: asmGen,
  scene: (i) => scene2(V5, ...asmScene(i)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((a) => textCard(ASM_CARD[a])) }),
  truth: ({ s, order }) => order.indexOf(s),
  reveal: (i) => {
    const c = i.side ? RCP : LCP, k = i.side;
    if (i.s === 'spare') return [truthText([0, -2.7], `${i.nl} joints > 2`, 20), { k: 'circle', c: [i.side ? 2.9 : -2.9, -1.2], r: 0.9, role: 'truth' }];
    if (i.s === 'slip') {
      const e = asmDir(k, Math.sign(i.tilts[k]!) * i.half);
      return [truthText([0, -2.7], `f_${k + 1} outside cone`, 20), seg(c, addP(c, mulP(u(e), 2)), 'truth', 2, true)];
    }
    return [truthText([0, -2.7], i.low ? 'nothing stops sliding' : 'nothing lifts it', 20), i.low ? truthArrow([1.6, -1.2], [2.8, -1.2], 'slides') : truthArrow([0.9, -0.75], [0.9, -2.0], 'falls')];
  },
  hints: (i) => {
    const c = i.side ? RCP : LCP, k = i.side;
    if (i.s === 'spare') return [[ring([i.side ? 2.9 : -2.9, -1.2], 0.9)], [note([0, -2.3], 'count joints', 16)], [note([0, -2.8], 'contact fixes 2', 16)], [note([i.side ? 3.9 : -3.9, 2.0], 'one too many?', 15)]];
    if (i.s === 'slip') {
      const e = asmDir(k, Math.sign(i.tilts[k]!) * i.half);
      return [[ring(c, 0.6)], [note([0, -2.3], 'compare f with cone', 16)], [seg(c, addP(c, mulP(u(e), 2)), 'hint', 2, true)], [note([i.side ? 2.4 : -2.4, 2.2], 'tip would slide', 15)]];
    }
    return i.low
      ? [[ring([0, -0.6], 1.1)], [note([-3.4, -1.4], 'push it sideways', 16)], [note([-3.4, -2.0], 'pushes are vertical', 16)], [nudge([1.6, -1.2], [2.8, -1.2], 'unresisted')]]
      : [[ring([0, -1.0], 0.6)], [note([0, -2.3], 'what lifts it?', 16)], [note([0, -2.8], 'pushes are horizontal', 16)], [nudge([0.9, -2.0], [0.9, -0.75], 'needed')]];
  },
  misconceptions: [
    { test: (p, { s, order }) => order[p] === 'spare' && s !== 'spare', hint: () => [note([0, -2.75], 'joints match the contacts', 15)] },
    { test: (p, { s, order }) => order[p] === 'slip' && s !== 'slip', hint: () => [note([0, -2.75], 'every force is inside', 15)] },
    { test: (p, { s, order }) => order[p] === 'closure' && s !== 'closure', hint: () => [note([0, -2.75], 'this grasp resists any push', 15)] },
  ],
}));

const MUS = [0.3, 0.4, 0.5, 0.7, 1];
/** A faint protractor about the contact: ticks every 5° from the normal, numbered every 10°. */
const vtProtractor = (A: V2): El2[] => [
  arcE(A, 30, 90 - 52, 90 + 52, 'fixed'),
  ...Array.from({ length: 21 }, (_, k) => (k - 10) * 5).flatMap((t): El2[] => {
    const d = u(90 - t), big = t % 10 === 0;
    return [seg(addP(A, mulP(d, 30)), addP(A, mulP(d, big ? 33.5 : 31.8)), 'fixed', big ? 1.5 : 1),
      ...(big && t !== 0 ? [txt(addP(A, mulP(d, 37)), `${Math.abs(t)}°`, 'fixed', 11)] : [])];
  }),
];
P.push(defineProbe<{ mu: number }, [number, number]>({
  id: 'constraints.hand-grasp-assumptions/valid-tilts', concept: 'constraints.hand-grasp-assumptions', pattern: 'mark-interval',
  prompt: 'Which force tilts keep the model valid?', difficulty: 2,
  generate: (r) => ({ mu: r.pick(MUS) }),
  scene: ({ mu }) => {
    const a = Math.atan(mu) / D, A: V2 = [0, 14];
    return scene2([-68, -22, 68, 64],
      { k: 'numberline', from: -60, to: 60, step: 10, role: 'fixed' },
      txt([64, -8], '° tilt', 'fixed', 14),
      poly([[-60, 14], [60, 14], [60, 58], [-60, 58]], 'given', true, 1.5),
      coneA(A, [0, 1], a, 44),
      ...fingerTip(A, [0, 1], 'fixed', 2.4, 10),
      ...vtProtractor(A),
      arr(A, addP(A, mulP(u(90 - a * 0.4), 24)), 'accent', 'f', 3),
      txt([-45, 50], `μ = ${n(mu)}`, 'given', 20),
      txt([42, 50], 'object', 'given', 16));
  },
  widget: () => ({ k: 'interval', min: -60, max: 60, step: 1 }),
  truth: ({ mu }) => { const a = Math.round(Math.atan(mu) / D); return [-a, a]; },
  tolerance: 3,
  reveal: ({ mu }) => {
    const a = Math.round(Math.atan(mu) / D), A: V2 = [0, 14];
    return [{ k: 'interval', a: -a, b: a, y: 0, role: 'truth', width: 6 } as El2,
      ...[-1, 1].flatMap((sg): El2[] => [seg(A, addP(A, mulP(u(90 - sg * a), 44)), 'truth', 3),
        seg(addP(A, mulP(u(90 - sg * a), 30)), [sg * a, 0], 'truth', 1.5, true)]),
      arcE(A, 15, 90 - a, 90, 'truth', '+α'), arcE(A, 15, 90, 90 + a, 'truth', '−α'),
      truthText([0, -12], `α = ${a}°: tan α = μ`, 18)];
  },
  hints: ({ mu }) => {
    const a = Math.atan(mu) / D, A: V2 = [0, 14];
    return [
      [ring(addP(A, mulP(u(90 - a), 30)), 5)],
      [note([0, -12], 'stay inside cone', 16)],
      [bracket(Math.max(-60, -a - 9), Math.min(60, a + 9))],
      [arcE(A, 18, 90 - a, 90, 'hint'), note([28, 30], 'tan α = μ', 16)],
    ];
  },
  misconceptions: [
    { test: ([lo, hi], { mu }) => Math.abs(lo) <= 3 && Math.abs(hi - Math.atan(mu) / D) <= 4, hint: () => [note([0, -17], 'it can tip either way', 15)] },
    { test: ([lo, hi], { mu }) => Math.abs(hi - 2 * Math.atan(mu) / D) <= 4 && Math.abs(lo + 2 * Math.atan(mu) / D) <= 4, hint: () => [note([0, -17], 'α is the half-angle', 15)] },
  ],
}));

// ═════════════ 6. hand + object Lagrangian ═════════════
type Wh = { r: number; dx: number; a0: number };
const WC: V2 = [0, -0.7];
P.push(defineProbe<Wh, number>({
  id: 'constraints.hand-lagrangian/wheel-follows', concept: 'constraints.hand-lagrangian', pattern: 'set-angle',
  prompt: 'Where does the wheel’s mark turn to?', difficulty: 2,
  generate: (r) => until(r, (rr) => ({ r: rr.pick([0.8, 1, 1.2, 1.5]), dx: rr.sign() * rr.pick([0.6, 0.8, 1, 1.2, 1.5, 1.8]), a0: rr.pick([200, 230, 250, 290, 310, 340]) }), (x) => Math.abs(x.dx / x.r) >= 0.55 && Math.abs(x.dx / x.r) <= 1.6),
  scene: ({ r, dx, a0 }) => {
    const top = WC[1] + r;
    return scene2(V5,
      poly([[-0.5, -2.9], [0.5, -2.9], [0, WC[1]]], 'fixed', true, 1.5),
      circ(WC, r, 'given', true), pt(WC, 'given'),
      seg(WC, addP(WC, mulP(u(a0), r)), 'given', 4), pt(addP(WC, mulP(u(a0), r)), 'given', 'mark', 7),
      poly(rectPts(3, 1, [0, top + 0.5]), 'fixed', false, 1.5),
      { ...poly(rectPts(3, 1, [dx, top + 0.5]), 'given', true, 2), dash: false },
      arr([0, top + 1.35], [dx, top + 1.35], 'accent', 'δx'),
      txt([Math.max(dx, 0) + 2.3, top + 0.5], 'object', 'given', 15), txt([-3.4, -2.6], 'finger wheel', 'given', 15), txt([3.4, -2.6], 'no slip', 'given', 15));
  },
  // start opposite the mark, so the handle never sits on the labelled point
  widget: ({ r, a0 }) => ({ k: 'angle', center: WC, radius: r, start: (a0 + 180) * D }),
  truth: ({ r, dx, a0 }) => a0 * D - dx / r,
  tolerance: 9 * D,
  reveal: ({ r, dx, a0 }) => {
    const top = WC[1] + r, end = 90 - dx / r / D;
    return [seg(WC, addP(WC, mulP(u(a0 - dx / r / D), r)), 'truth', 6), truthPoint(addP(WC, mulP(u(a0 - dx / r / D), r))),
      { k: 'arc', c: WC, r: r + 0.08, a0: Math.min(90, end) * D, a1: Math.max(90, end) * D, role: 'truth', width: 4 } as El2,
      txt(addP(WC, mulP(u((90 + end) / 2), r + 0.75)), '|δx|', 'truth', 15),
      seg([0, top + 0.03], [dx, top + 0.03], 'truth', 4), txt([dx / 2, top - 0.3], '|δx|', 'truth', 15),
      truthText([-3.2, 1.6], `δθ = ${n(-dx / r)} rad`, 18)];
  },
  hints: ({ r, dx }) => {
    const top: V2 = [0, WC[1] + r];
    return [
      [ring(top, 0.4)],
      [...spin(WC, -dx, 'hint', undefined, r * 0.55), note([-3.6, 0.9], 'rim follows object', 15)],
      [note([-3.2, 0.3], 'δθ = δx / r', 17)],
      [arcE(WC, r + 0.12, Math.min(90, 90 - dx / r / D), Math.max(90, 90 - dx / r / D), 'hint'), note([-3.2, -0.3], `${n(Math.abs(dx))} / ${n(r)} rad`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { r, dx, a0 }) => Math.abs(wrapD(p / D - (a0 + dx / r / D))) < 12, hint: () => [note([-3.2, 2.2], 'top moves with the object', 15)] },
    { test: (p, { r, dx, a0 }) => r !== 1 && Math.abs(wrapD(p / D - (a0 - (dx * r) / D))) < 9, hint: () => [note([-3.2, 2.2], 'divide by the radius', 15)] },
  ],
}));

type Term = 'Tf' | 'To' | 'Vf' | 'Vo' | 'C';
type Vars = 'th' | 'x' | 'both';
const TERM_VARS: Record<Term, Vars> = { Tf: 'th', To: 'x', Vf: 'th', Vo: 'x', C: 'both' };
const VARS_CARD: Record<Vars, string> = { th: 'turn finger only', x: 'slide object only', both: 'either change' };
const TERM_AT: Record<Term, [V2, number]> = { Tf: [[-2.5, 1.9], 2.1], To: [[0.1, 1.9], 2.3], Vf: [[2.2, 1.9], 1.0], Vo: [[3.6, 1.9], 1.0], C: [[0, 0.6], 2.0] };
const TERM_FULL: Record<Term, string> = { Tf: 'M_f(θ)', To: 'M_o(x)', Vf: 'V_f(θ)', Vo: 'V_o(x)', C: 'J_h⁻¹(θ, x) Gᵀ(x)' };
P.push(defineProbe<{ term: Term; order: Vars[] }, number>({
  id: 'constraints.hand-lagrangian/which-variables', concept: 'constraints.hand-lagrangian', pattern: 'pick-picture',
  prompt: 'Which change alters the boxed piece?', difficulty: 2,
  generate: (r) => ({ term: r() < 0.3 ? 'C' : r.pick(['Tf', 'To', 'Vf', 'Vo'] as const), order: r.shuffle(['th', 'x', 'both'] as Vars[]) }),
  scene: ({ term }) => scene2(V5,
    txt([-4.4, 1.9], 'L =', 'given', 20),
    txt([-2.5, 1.9], '½θ̇ᵀM_{f}θ̇', 'given', 20), txt([0.1, 1.9], '+ ½ẋᵀM_{o}ẋ', 'given', 20),
    txt([2.2, 1.9], '− V_f', 'given', 20), txt([3.6, 1.9], '− V_o', 'given', 20),
    txt([-1.3, 0.6], 'δθ =', 'given', 20), txt([0, 0.6], 'J_h⁻¹ Gᵀ', 'given', 20), txt([1.15, 0.6], 'δx', 'given', 20),
    rectLine(TERM_AT[term][0], TERM_AT[term][1], 0.8, 'accent'),
    armEl(chainPts([-2.6, -2.8], [-0.75, -1.2], 2, 0.6), 'given', 10), txt([-2.9, -1.6], 'finger θ', 'given', 15),
    poly(rectPts(1.5, 1.1, [0, -1.2]), 'given', true, 2), arr([0.9, -1.2], [2.0, -1.2], 'accent', 'x')),
  widget: ({ order }) => ({ k: 'choice', options: order.map((v) => textCard(VARS_CARD[v], 20)) }),
  truth: ({ term, order }) => order.indexOf(TERM_VARS[term]),
  reveal: ({ term }) => [truthText([3, -0.6], TERM_FULL[term], 20), truthText([3, -1.4], VARS_CARD[TERM_VARS[term]], 18)],
  hints: ({ term }) => {
    const [at, w] = TERM_AT[term];
    const h3: Record<Term, string> = { Tf: 'finger’s own mass', To: 'object’s own mass', Vf: 'finger weight', Vo: 'object weight', C: 'J_h: finger pose' };
    return [[box(at, w + 0.25, 1.0)], [note([3, -1.6], 'θ: finger, x: object', 15)], [note([3, -2.2], h3[term], 15)], [note([3, -2.75], TERM_FULL[term], 16)]];
  },
  misconceptions: [
    { test: (p, { term, order }) => term !== 'C' && order[p] === 'both', hint: () => [note([0, 2.8], 'L itself never mixes them', 15)] },
    { test: (p, { term, order }) => term === 'C' && order[p] !== 'both', hint: () => [note([0, 2.8], 'contact point moves both ways', 15)] },
    { test: (p, { term, order }) => (term === 'Tf' || term === 'Vf') && order[p] === 'x', hint: () => [note([0, 2.8], 'finger terms ignore the object', 15)] },
    { test: (p, { term, order }) => (term === 'To' || term === 'Vo') && order[p] === 'th', hint: () => [note([0, 2.8], 'object terms ignore the finger', 15)] },
  ],
}));

// ═════════════ 7. hand equations from Lagrange–d'Alembert ═════════════
// The finger's own weight goes through the same map as τ: tip push F = J_h⁻ᵀ(τ − N_f) with J_h = ℓ, N_f = w ℓ / 2.
type Fw = { tau: number; l: number; w: number };
const FWP: V2 = [1, 3.2], FWS = 2.2; // pivot and drawing scale
const fwPush = ({ tau, l, w }: Fw) => cl((tau - (w * l) / 2) / l);
P.push(defineProbe<Fw, number>({
  id: 'constraints.hand-dalembert/finger-weight-push', concept: 'constraints.hand-dalembert', pattern: 'set-value',
  prompt: 'How hard does the tip push up?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ tau: rr.int(4, 12), l: rr.int(1, 3), w: rr.pick([1, 2]) }),
    (i) => { const F = fwPush(i); return F >= 0.5 && Number.isInteger(F * 2) && F !== i.tau / i.l && F !== i.tau - (i.w * i.l) / 2; }),
  scene: ({ tau, l, w }) => {
    const tip: V2 = [FWP[0] + l * FWS, FWP[1]], mid: V2 = [FWP[0] + (l * FWS) / 2, FWP[1]];
    return scene2([-1.2, -2.6, 13.2, 6.2],
      { k: 'numberline', from: 0, to: 12, step: 1, role: 'fixed' },
      poly([FWP, [FWP[0] - 0.4, FWP[1] - 0.7], [FWP[0] + 0.4, FWP[1] - 0.7]], 'fixed', true, 1.5),
      armEl([FWP, tip], 'fixed', 9), pt(FWP, 'given'),
      ...spin(FWP, 1, 'accent', `τ = ${n(tau)}`, 0.5, [-0.2, 1.1]),
      arr(mid, [mid[0], FWP[1] - 0.45 * w - 0.4], 'accent', `w = ${n(w)}`),
      txt([(FWP[0] + tip[0]) / 2, FWP[1] + 0.55], `ℓ = ${n(l)}`, 'given', 15),
      poly(rectPts(1.4, 1, [tip[0], FWP[1] + 0.62]), 'given', true, 2), txt([tip[0], FWP[1] + 1.4], 'block', 'given', 15),
      txt([9.8, 5.6], 'finger has weight', 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: (i) => fwPush(i),
  reveal: (i) => {
    const F = fwPush(i), tip: V2 = [FWP[0] + i.l * FWS, FWP[1]];
    return [truthPoint([F, 0], n(F)), truthArrow([tip[0], FWP[1] + 0.12 - 0.25 * F - 0.4], [tip[0], FWP[1] + 0.12], 'F'),
      truthText([6, -1.5], `(${n(i.tau)} − ${n((i.w * i.l) / 2)}) / ${n(i.l)}`, 18), truthText([9.8, 4.8], '(τ − N_f) / ℓ', 18)];
  },
  hints: (i) => {
    const F = fwPush(i), mid: V2 = [FWP[0] + (i.l * FWS) / 2, FWP[1]], tip: V2 = [FWP[0] + i.l * FWS, FWP[1]];
    return [
      [ring([mid[0], FWP[1] - 0.6], 0.6)],
      [note([9.8, 4.8], 'weight takes w·ℓ/2', 16)],
      [bracket(Math.max(0, F - 1.5), Math.min(12, F + 1.5))],
      [{ k: 'arrow', from: [tip[0] + 0.3, FWP[1] - 0.9], to: [tip[0] + 0.3, FWP[1] + 0.1], role: 'hint', width: 2, dash: true }, note([9.8, 4.1], `τ left: ${n(i.tau - (i.w * i.l) / 2)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (x, i) => x === i.tau / i.l, hint: () => [note([6, -2.1], 'the finger’s weight eats torque', 15)] },
    { test: (x, i) => x === i.tau - (i.w * i.l) / 2, hint: () => [note([6, -2.1], 'then divide by ℓ', 15)] },
    { test: (x, i) => x === i.tau / i.l - i.w && i.tau / i.l - i.w !== fwPush(i), hint: () => [note([6, -2.1], 'weight acts at midpoint', 15)] },
  ],
}));

type Lev = { t1: number; l1: number; t2: number; l2: number };
/** Two one-joint lever fingers pressing a block from left and right (block centre x = cx). */
const leverScene = ({ t1, l1, t2, l2 }: Lev, cx: number, t2Label?: string): El2[] => {
  const els: El2[] = [poly(rectPts(4, 3.2, [cx, 3.6]), 'given', true, 2)];
  ([[-1, t1, l1, '1'], [1, t2, l2, '2']] as const).forEach(([s, t, l, k]) => {
    const x = cx + s * 2.18, piv: V2 = [x, 1.2], tip: V2 = [x, 1.2 + 1.2 * l];
    els.push(armEl([piv, tip], 'fixed', 9), ...spin(piv, s < 0 ? -1 : 1, 'accent', undefined, 0.42),
      txt([x + s * 1.25, 1.2], k === '2' && t2Label ? t2Label : `τ_${k} = ${n(t)}`, 'accent', 16),
      txt([x + s * 0.85, 1.2 + 0.6 * l], `ℓ_${k} = ${l}`, 'given', 15));
  });
  return els;
};
P.push(defineProbe<Lev, number>({
  id: 'constraints.hand-dalembert/net-push', concept: 'constraints.hand-dalembert', pattern: 'set-value',
  prompt: 'Net push on the block (right +)?', difficulty: 2,
  generate: (r) => until(r, (rr) => {
    const l1 = rr.int(1, 3), l2 = rr.int(1, 3), f1 = rr.int(2, 12) / 2, f2 = rr.int(2, 12) / 2;
    return { t1: f1 * l1, l1, t2: f2 * l2, l2 };
  }, ({ t1, l1, t2, l2 }) => t1 / l1 !== t2 / l2 && Math.abs(t1 / l1 - t2 / l2) <= 8 && t1 - t2 !== t1 / l1 - t2 / l2 && Number.isInteger(t1 * 2) && Number.isInteger(t2 * 2) && t1 <= 12 && t2 <= 12),
  scene: (i) => scene2([-9, -2.4, 9, 7.2], { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' }, ...leverScene(i, 0), txt([0, 6.4], 'frictionless tips', 'given', 16)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ t1, l1, t2, l2 }) => t1 / l1 - t2 / l2,
  reveal: ({ t1, l1, t2, l2 }) => {
    const f1 = t1 / l1, f2 = t2 / l2, F = f1 - f2, y1 = 1.2 + 1.2 * l1, y2 = 1.2 + 1.2 * l2;
    return [truthPoint([F, 0], n(F)), truthText([0, -1.6], `${n(f1)} − ${n(f2)}`, 18),
      truthArrow([-2.18 - 0.3 * f1, y1], [-2.18, y1]), truthText([-2.18 - 0.3 * f1 - 0.6, y1], 'f_1', 16),
      truthArrow([2.18 + 0.3 * f2, y2], [2.18, y2]), truthText([2.18 + 0.3 * f2 + 0.6, y2], 'f_2', 16),
      truthArrow([0, 5.75], [0.3 * F, 5.75], 'net')];
  },
  hints: ({ t1, l1, t2, l2 }) => {
    const F = t1 / l1 - t2 / l2;
    return [
      [ring([-2.18, 1.2 + 1.2 * l1], 0.5)],
      [note([5.5, 6.4], 'f = τ / ℓ', 18)],
      [bracket(Math.max(-8, F - 2), Math.min(8, F + 2))],
      [note([-5.6, 5.4], `f_1 = ${n(t1 / l1)}`, 17)],
    ];
  },
  misconceptions: [
    { test: (x, { t1, t2 }) => x === t1 - t2, hint: () => [note([0, -2], 'divide by lever length', 15)] },
    { test: (x, { t1, l1, t2, l2 }) => x === t1 / l1 + t2 / l2, hint: () => [note([0, -2], 'they push opposite ways', 15)] },
    { test: (x, { t1, l1, t2, l2 }) => x === t2 / l2 - t1 / l1, hint: () => [note([0, -2], 'right is positive', 15)] },
  ],
}));

// ═════════════ 8. effective object dynamics ═════════════
type Add = { mo: number; mf: number[]; off: number };
P.push(defineProbe<Add, number>({
  id: 'constraints.effective-object-dynamics/add-masses', concept: 'constraints.effective-object-dynamics', pattern: 'set-value',
  prompt: 'Effective mass M̃ of the held block?', difficulty: 1,
  generate: (r) => until(r, (rr) => ({ mo: rr.int(1, 6), mf: Array.from({ length: rr.int(1, 2) }, () => rr.int(1, 4)), off: rr() < 0.4 ? rr.int(1, 3) : 0 }), (x) => x.mo + x.mf.reduce((a, b) => a + b, 0) <= 15),
  scene: ({ mo, mf, off }) => {
    const els: El2[] = [poly(rectPts(3, 2, [7.5, 3.6]), 'given', true, 2), txt([7.5, 3.6], `m_o = ${mo}`, 'given', 18), txt([7.5, 6.6], 'J_h = G = 1', 'given', 18)];
    mf.forEach((m, k) => { const s = k === 0 ? -1 : 1, c: V2 = [7.5 + s * 2.8, 3.6]; els.push(poly(rectPts(2.6, 1, c), 'fixed', true, 2), txt(addP(c, [0, 0.9]), `m_f = ${m}`, 'given', 16)); });
    if (off) els.push(poly(rectPts(1.8, 1, [7.5, 1.3]), 'fixed', true, 1.5), txt([10.2, 1.3], `${off}: not touching`, 'fixed', 14));
    return scene2([-0.8, -2.4, 15.8, 7.4], { k: 'numberline', from: 0, to: 15, step: 1, role: 'fixed' }, ...els);
  },
  widget: () => ({ k: 'value', min: 0, max: 15, step: 1, start: 0, display: 'numberline' }),
  truth: ({ mo, mf }) => mo + mf.reduce((a, b) => a + b, 0),
  reveal: ({ mo, mf }) => [truthPoint([mo + mf.reduce((a, b) => a + b, 0), 0], n(mo + mf.reduce((a, b) => a + b, 0))), truthText([7.5, -1.6], `${mo} + ${mf.join(' + ')}`, 18)],
  hints: ({ mo, mf }) => {
    const t = mo + mf.reduce((a, b) => a + b, 0);
    return [
      [ring([4.7, 3.6], 1.0)],
      [note([2.6, 6.6], 'fingers move along', 15)],
      [bracket(Math.max(0, t - 2), Math.min(15, t + 2))],
      [mark([mo, 0], 'm_o')],
    ];
  },
  misconceptions: [
    { test: (x, { mo }) => x === mo, hint: () => [note([7.5, -2], 'the fingers move too', 15)] },
    { test: (x, { mo, mf, off }) => off > 0 && x === mo + mf.reduce((a, b) => a + b, 0) + off, hint: () => [note([7.5, -2], 'a loose finger adds nothing', 15)] },
  ],
}));

type Scen = 'still' | 'nograv' | 'both';
const CT = ['C_o ẋ', 'finger C_f term', 'd/dt(J_h⁻¹Gᵀ) ẋ', 'Ñ (gravity)'];
P.push(defineProbe<{ s: Scen; order: number[] }, number[]>({
  id: 'constraints.effective-object-dynamics/vanishing-terms', concept: 'constraints.effective-object-dynamics', pattern: 'pick-picture',
  prompt: 'Pick every term that drops out.', difficulty: 3,
  generate: (r) => ({ s: r.pick(['still', 'still', 'nograv', 'both'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ s }) => scene2(V5,
    txt([0, 2.6], 'M̃ẍ + C̃ẋ + Ñ = F', 'given', 26),
    armEl(chainPts([-3.2, -2.8], [-1.0, -0.6], 2, 0.6), 'given', 9), armEl(chainPts([3.2, -2.8], [1.0, -0.6], 2, -0.6), 'given', 9),
    poly(rectPts(2, 1.4, [0, -0.6]), 'given', true, 2),
    s === 'nograv' && arr([0, 0.3], [1.6, 0.3], 'accent', 'ẋ'),
    s !== 'nograv' && txt([0, 0.8], 'ẋ = 0 now', 'accent', 18),
    s !== 'nograv' && pt([0, -0.6], 'accent', 'at rest', 7),
    s !== 'still' && txt([3.4, 0.9], 'g = 0', 'accent', 20),
    s === 'still' && arr([0, -0.6], [0, -1.9], 'accent', 'mg')),
  widget: ({ order }) => ({ k: 'pick', options: order.map((k) => textCard(CT[k]!, 18)) }),
  truth: ({ s, order }) => order.map((k, i) => ((s !== 'nograv' && k < 3) || (s !== 'still' && k === 3) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ s }) => [truthText([0, 1.6], s === 'still' ? 'all of C̃ẋ' : s === 'nograv' ? 'only Ñ' : 'C̃ẋ and Ñ', 20)],
  hints: ({ s }) => [
    [s === 'nograv' ? ring([3.4, 0.9], 0.6) : ring([0, 0.8], 0.8)],
    [note([-3.4, 1.6], 'C̃ multiplies ẋ', 15)],
    [note([-3.4, 1.0], 'Ñ is gravity', 15)],
    s === 'nograv' ? [ring([0.8, 0.3], 0.95), note([3.4, 1.7], 'ẋ ≠ 0: C̃ẋ stays', 15)] : [note([3.4, 1.7], 'ẋ = 0 ⇒ θ̇ = 0', 15)],
  ],
  misconceptions: [
    { test: (p, { s, order }) => s === 'still' && p.some((i) => order[i] === 3), hint: () => [note([0, -2.6], 'gravity still pulls', 15)] },
    { test: (p, { s, order }) => s === 'nograv' && p.some((i) => order[i]! < 3), hint: () => [note([0, -2.6], 'it is still moving', 15)] },
    { test: (p, { s, order }) => s !== 'nograv' && order.some((k, i) => k < 3 && !p.includes(i)), hint: () => [note([0, -2.6], 'ẋ = 0: C̃ẋ drops too', 15)] },
    { test: (p, { s, order }) => s !== 'still' && !p.some((i) => order[i] === 3), hint: () => [note([0, -2.6], 'g = 0: Ñ drops too', 15)] },
  ],
}));

// ═════════════ 9. effective mass ═════════════
type Lv = { mo: number; I: number };
// Inset: the same block speed v needs a joint rate v/r, so a short lever (small r) spins its joint far more.
const LVR_X = 9.7;
const leverInset = (r: number, y: number): El2[] => {
  const P: V2 = [LVR_X, y], T: V2 = [LVR_X + 1.1 * r, y];
  return [armEl([P, T], 'fixed', 8), pt(P, 'fixed'), poly(rectPts(0.55, 0.45, [T[0], y + 0.3]), 'given', true, 2),
    arr([T[0], y + 0.6], [T[0], y + 1.3], 'accent', 'v'), ...curl(P, 0.38, -100, -100 + 120 / r, 'accent'),
    txt([T[0] + 0.95, y], `r = ${n(r)}`, 'given', 14)];
};
P.push(defineProbe<Lv, number[]>({
  id: 'constraints.effective-mass/lever-ratio-sketch', concept: 'constraints.effective-mass', pattern: 'sketch-curve',
  prompt: 'Sketch M̃ as the lever ratio r grows.', difficulty: 3,
  generate: (r) => ({ mo: r.pick([1, 1.5, 2]), I: r.pick([0.5, 0.75, 1]) }),
  scene: ({ mo, I }) => scene2([-0.9, -1.0, 14.0, 7.3],
    ...leverInset(2, 4.4), ...leverInset(0.5, 1.4), txt([11.3, 6.5], 'same block speed', 'given', 14),
    ...axes2(0, 8.2, -0.2, 6.8, 'r', 'M̃'),
    ...[0.5, 1, 1.5, 2, 2.5].map((rr) => txt([3 * rr, -0.45], n(rr), 'fixed', 13)),
    ...[2, 4, 6].map((y) => txt([-0.35, y], String(y), 'fixed', 13)),
    txt([6.6, 6.2], `block m_o = ${n(mo)}`, 'given', 16),
    txt([6.6, 5.5], `finger I = ${n(I)}`, 'given', 16),
    txt([6.6, 4.8], 'tip speed = r θ̇', 'accent', 16)),
  widget: () => ({ k: 'sketch', from: 1.5, to: 7.5, samples: 25, yMin: 0, yMax: 6.5 }),
  truth: ({ mo, I }) => samples((x) => mo + I / (x / 3) ** 2, 1.5, 7.5, 25),
  reveal: ({ mo, I }) => [{ k: 'curve', f: (x: number) => mo + I / (x / 3) ** 2, from: 1.5, to: 7.5, role: 'truth', width: 3 }, truthText([4.5, 3.6], 'M̃ = m_o + I / r²', 18)],
  hints: ({ mo, I }) => [
    [box([6.6, 4.8], 3.0, 0.6)],
    [ring([LVR_X, 1.4], 0.65), note([11.3, 0.4], 'small r: fast joint', 15)],
    [{ k: 'segment', a: [1.5, mo], b: [7.5, mo], role: 'hint', width: 2, dash: true }, note([7.8, mo + 0.35], 'block alone', 13)],
    [mark([3, mo + I], `r = 1: ${n(mo + I)}`)],
  ],
  misconceptions: [
    { test: (p) => p[p.length - 1]! > p[0]! + 0.3, hint: () => [note([4.4, 2.6], 'bigger r: slower finger', 15)] },
    { test: (p, { mo }) => Math.min(...p) < mo - 0.5, hint: () => [note([4.4, 2.6], 'never lighter than the block', 15)] },
  ],
}));

type Hv = { q1: number; q2: number; psi: number; dirs: number[]; ans: number };
const HB: V2 = [-3.6, -2.2], HS = 1.9;
const heavyArm = (q1: number, q2: number) => planarFK([HS, HS], [q1 * D, q2 * D], HB);
const dblArrow = (c: V2, a: number, L: number, role: Role = 'accent'): El2[] => [arr(c, addP(c, mulP(u(a), L)), role, undefined, 3), arr(c, addP(c, mulP(u(a), -L)), role, undefined, 3)];
P.push(defineProbe<Hv, number>({
  id: 'constraints.effective-mass/heaviest-direction', concept: 'constraints.effective-mass', pattern: 'pick-picture',
  prompt: 'Which way does the held block feel heaviest?', difficulty: 3,
  generate: (r) => {
    const q1 = r.pick([0, 15, 30, 45]), q2 = r.sign() * r.pick([15, 20, 25, 30]);
    const q = [q1 * D, q2 * D], J = planarJacobian([1, 1], q), Ji = inv(J)!;
    const Mt = addM(scaleM(identity(2), 0.5), mul(mul(transpose(Ji), twoLinkM(twoLinkDefault, q)), Ji));
    const e = symEig(Mt), k = e.values[0]! > e.values[1]! ? 0 : 1;
    const psi = Math.round(Math.atan2(e.vectors[1]![k]!, e.vectors[0]![k]!) / D);
    const offs = r.shuffle([0, 45, 90, 135]);
    return { q1, q2, psi, dirs: offs.map((o) => psi + o), ans: offs.indexOf(0) };
  },
  scene: ({ q1, q2 }) => {
    const { points, tip } = heavyArm(q1, q2);
    return scene2(V5, armEl(points, 'given', 12), { k: 'body', pose: { t: (q1 + q2) * D, x: tip[0], y: tip[1] }, shape: rectPts(0.9, 0.9), role: 'given' },
      txt([2.8, 2.6], 'finger holds block', 'given', 16), txt([2.8, 2.0], 'shake it', 'fixed', 15));
  },
  widget: ({ dirs, q1, q2 }) => ({ k: 'choice', options: dirs.map((a) => card([-2.2, -1.8, 2.2, 1.8], poly(rectPts(0.8, 0.8, [0, 0], q1 + q2), 'given', true, 2), ...dblArrow([0, 0], a, 1.5))) }),
  truth: ({ ans }) => ans,
  reveal: ({ q1, q2, psi }) => { const { tip } = heavyArm(q1, q2); return [arr(tip, addP(tip, mulP(u(psi), 1.4)), 'truth', 'heaviest', 3.5), arr(tip, addP(tip, mulP(u(psi), -1.4)), 'truth', undefined, 3.5)]; },
  hints: ({ q1, q2 }) => {
    const { points, tip } = heavyArm(q1, q2), rad = unitP(subP(tip, HB));
    return [
      [ring(points[1]!, 0.5)],
      [note([2.8, 1.2], 'nearly straight arm', 15)],
      [nudge(tip, addP(tip, mulP(perpP(rad), 1.2)), 'base turns: easy')],
      [nudge(points[1]!, addP(points[1]!, mulP(perpP(unitP(subP(points[1]!, HB))), -0.9)), 'elbow must race')],
    ];
  },
  misconceptions: [
    { test: (p, { dirs, q1, q2 }) => { const { tip } = heavyArm(q1, q2); return lineAng(u(dirs[p]!), perpP(subP(tip, HB))) < 30; }, hint: () => [note([2.8, -2.6], 'that way the base turns', 15)] },
  ],
}));

// ═════════════ 10. structural properties ═════════════
// xᵀSx = 0 needs both: S skew AND the same vector on both sides. Mixed seeds: skew with x twice (0), skew with x and y,
// a symmetric M̃̇, or a plain C̃ (both nonzero).
type SkK = 'skew' | 'xy' | 'sym' | 'gen';
type Sk = { kind: SkK; A: M2; x: V2; y: V2; start: number };
const SKC: V2 = [5.5, 3.6];
const SK_LABEL: Record<SkK, string> = { skew: 'M̃̇ − 2C̃ =', xy: 'M̃̇ − 2C̃ =', sym: 'M̃̇ =', gen: 'C̃ =' };
const SK_NAME: Record<SkK, string> = { skew: 'Sx', xy: 'Sy', sym: 'Ax', gen: 'Ax' };
const mv2 = (A: M2, v: V2): V2 => [A[0][0] * v[0] + A[0][1] * v[1], A[1][0] * v[0] + A[1][1] * v[1]];
const skRight = (i: Sk): V2 => (i.kind === 'xy' ? i.y : i.x);
const skVal = (i: Sk) => cl(dotP(i.x, mv2(i.A, skRight(i))));
const skArrow = (i: Sk): V2 => { const w = mv2(i.A, skRight(i)); return mulP(w, Math.min(0.9, 2.6 / (lenP(w) || 1))); };
P.push(defineProbe<Sk, number>({
  id: 'constraints.structural-properties/quadratic-zero', concept: 'constraints.structural-properties', pattern: 'set-value',
  prompt: 'What is xᵀ(M̃̇ − 2C̃)x?', difficulty: 2,
  promptFor: ({ kind }) => ({ skew: 'What is xᵀ(M̃̇ − 2C̃)x?', xy: 'What is xᵀ(M̃̇ − 2C̃)y?', sym: 'What is xᵀM̃̇x?', gen: 'What is xᵀC̃x?' })[kind],
  generate: (r) => until(r, (rr): Sk => {
    const u0 = rr();
    const kind: SkK = u0 < 0.3 ? 'skew' : u0 < 0.58 ? 'xy' : u0 < 0.82 ? 'sym' : 'gen';
    const a = rr.sign() * rr.int(1, 3), q = rr.int(-2, 2);
    const A: M2 = kind === 'sym' ? [[rr.int(-2, 3), q], [q, rr.int(-2, 3)]] : kind === 'gen' ? [[rr.int(-1, 2), rr.int(-2, 2)], [rr.int(-2, 2), rr.int(-1, 2)]] : [[0, a], [-a, 0]];
    const vec = (): V2 => [rr.pick([-2, -1, 1, 2]), rr.pick([-2, -1, 1, 2])];
    return { kind, A, x: vec(), y: vec(), start: rr.pick([-8, -6, 6, 8]) };
  }, (i) => {
    const t = skVal(i);
    return Math.abs(t) <= 10 && t !== i.start && (i.kind === 'skew' ? true : t !== 0) && (i.kind !== 'gen' || i.A[0][1] !== -i.A[1][0] || i.A[0][0] !== 0)
      && (i.kind !== 'gen' || i.A[0][1] !== i.A[1][0]);
  }),
  scene: (i) => scene2([-10.8, -2.4, 10.8, 7.6],
    { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
    txt([i.kind === 'skew' || i.kind === 'xy' ? -7.6 : -7.0, 4.6], SK_LABEL[i.kind], 'given', 20), mat([-5.6, 5.08], i.A, 'given', 30),
    txt([-7.6, 2.2], 'x =', 'given', 20), mat([-6.6, 2.68], [[i.x[0]], [i.x[1]]], 'given', 30),
    i.kind === 'xy' && txt([-3.6, 2.2], 'y =', 'given', 20), i.kind === 'xy' && mat([-2.6, 2.68], [[i.y[0]], [i.y[1]]], 'given', 30),
    seg([SKC[0] - 3, SKC[1]], [SKC[0] + 3, SKC[1]], 'fixed', 1), seg([SKC[0], SKC[1] - 3], [SKC[0], SKC[1] + 3.2], 'fixed', 1),
    arr(SKC, addP(SKC, mulP(i.x, 0.9)), 'given', 'x'), i.kind === 'xy' && arr(SKC, addP(SKC, mulP(i.y, 0.9)), 'fixed', 'y')),
  widget: ({ start }) => ({ k: 'value', min: -10, max: 10, step: 1, start, display: 'numberline' }),
  truth: skVal,
  reveal: (i) => [truthPoint([skVal(i), 0], n(skVal(i))), truthArrow(SKC, addP(SKC, skArrow(i)), SK_NAME[i.kind]),
    truthText([0, -1.6], i.kind === 'skew' ? 'Sx ⟂ x: 0' : `x · ${SK_NAME[i.kind]} = ${n(skVal(i))}`, 18)],
  hints: (i) => {
    const w = mv2(i.A, skRight(i));
    return [
      [box([-4.75, 4.6], 2.1, 1.3)],
      [note([-4.6, 6.8], i.kind === 'skew' ? 'skew: Sᵀ = −S' : i.kind === 'xy' ? 'skew, but y ≠ x' : i.kind === 'sym' ? 'symmetric, not skew' : 'not skew', 16)],
      [nudge(SKC, addP(SKC, skArrow(i)), SK_NAME[i.kind])],
      [i.kind === 'skew' ? note([SKC[0] + 2.2, 6.9], 'x · Sx = ?', 16) : note([SKC[0] + 2.2, 6.9], `${SK_NAME[i.kind]} = (${n(w[0])}, ${n(w[1])})`, 16), mark(SKC)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind === 'skew' && p !== 0 && Math.abs(p) === Math.abs(2 * i.A[0][1] * i.x[0] * i.x[1]), hint: () => [note([0, -2], 'the two products cancel', 15)] },
    { test: (p, i) => i.kind === 'skew' && p !== 0 && Math.abs(p) === Math.abs(i.A[0][1] * i.x[0] * i.x[1]), hint: () => [note([0, -2], 'two products: they cancel', 15)] },
    { test: (p, i) => i.kind !== 'skew' && p === 0, hint: (i) => [note([0, -2], i.kind === 'xy' ? 'cancels only for x, x' : 'only skew gives 0', 15)] },
    { test: (p, i) => i.kind !== 'skew' && p !== 0 && p === -skVal(i), hint: () => [note([0, -2], 'check each sign', 15)] },
  ],
}));

// M̃ = M_o + BᵀM_fB with B = J_h⁻¹Gᵀ: ẋᵀM̃ẋ is the object's energy plus the fingers' (both ≥ 0), so M̃ > 0.
type En = { mo: V2; mf: V2; B: M2; xd: V2 };
const enParts = ({ mo, mf, B, xd }: En): [number, number] => { const w = mv2(B, xd); return [mo[0] * xd[0] ** 2 + mo[1] * xd[1] ** 2, mf[0] * w[0] ** 2 + mf[1] * w[1] ** 2]; };
const EN_BOX: V2 = [15.5, 5.2];
P.push(defineProbe<En, number>({
  id: 'constraints.structural-properties/energy-never-less', concept: 'constraints.structural-properties', pattern: 'set-value',
  prompt: 'Set the grasped object’s ẋᵀM̃ẋ.', difficulty: 3,
  generate: (r) => until(r, (rr): En => ({
    mo: [rr.int(1, 3), rr.int(1, 3)], mf: [rr.int(1, 2), rr.int(1, 2)],
    B: [[rr.int(-1, 2), rr.int(-1, 1)], [rr.int(-1, 1), rr.int(-1, 2)]], xd: [rr.pick([-1, 1]), rr.int(-1, 1)],
  }), (i) => {
    const [o, f] = enParts(i), w = mv2(i.B, i.xd);
    return o + f <= 20 && f > 0 && (w[0] !== i.xd[0] || w[1] !== i.xd[1]) && i.B[0][0] * i.B[1][1] - i.B[0][1] * i.B[1][0] !== 0;
  }),
  scene: (i) => scene2([-0.8, -2.4, 20.8, 9.6],
    { k: 'numberline', from: 0, to: 20, step: 1, role: 'fixed' },
    txt([10, 8.8], 'M̃ = M_o + BᵀM_{f}B', 'given', 22), txt([10, 8.0], 'B = J_h⁻¹Gᵀ', 'fixed', 15),
    txt([1.0, 6.6], 'M_o =', 'given', 18), mat([2.0, 7.25], [[i.mo[0], 0], [0, i.mo[1]]], 'given', 28),
    txt([1.0, 3.9], 'M_f =', 'given', 18), mat([2.0, 4.55], [[i.mf[0], 0], [0, i.mf[1]]], 'given', 28),
    txt([7.6, 6.6], 'B =', 'given', 18), mat([8.4, 7.25], i.B, 'given', 28),
    txt([7.6, 3.9], 'ẋ =', 'accent', 18), mat([8.4, 4.55], [[i.xd[0]], [i.xd[1]]], 'accent', 28),
    poly(rectPts(1.6, 1.2, EN_BOX), 'given', true, 2), txt(addP(EN_BOX, [0, -1.0]), 'object', 'given', 15),
    armEl(chainPts([12.4, 2.0], addP(EN_BOX, [-0.8, 0]), 2, 0.5), 'given', 9),
    arr(EN_BOX, addP(EN_BOX, mulP(unitP(i.xd), 1.6)), 'accent', 'ẋ')),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'numberline' }),
  truth: (i) => enParts(i)[0] + enParts(i)[1],
  reveal: (i) => {
    const [o, f] = enParts(i);
    return [truthPoint([o + f, 0], n(o + f)), { k: 'segment', a: [0, 0.6], b: [o, 0.6], role: 'truth', width: 8, label: 'object' },
      { k: 'segment', a: [o, 1.2], b: [o + f, 1.2], role: 'truth', width: 8, label: 'fingers' }, truthText([16, 1.9], 'both ≥ 0', 17)];
  },
  hints: (i) => {
    const [o] = enParts(i), w = mv2(i.B, i.xd);
    return [
      [box([10, 8.8], 4.8, 0.9)],
      [note([16, 8.0], 'object + fingers', 15)],
      [note([4, 1.6], `ẋᵀM_{o}ẋ = ${o}`, 16)],
      [note([9, 1.6], `Bẋ = (${n(w[0])}, ${n(w[1])})`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === enParts(i)[0], hint: () => [note([10, -1.6], 'fingers move too', 15)] },
    { test: (p, i) => p === enParts(i)[1], hint: () => [note([10, -1.6], 'the object has mass', 15)] },
    { test: (p, i) => p !== enParts(i)[0] + enParts(i)[1] && p === i.mo[0] * i.xd[0] ** 2 + i.mo[1] * i.xd[1] ** 2 + i.mf[0] * i.xd[0] ** 2 + i.mf[1] * i.xd[1] ** 2, hint: () => [note([10, -1.6], 'finger speed is Bẋ', 15)] },
  ],
}));

// M̃̇ − 2C̃ = (object skew piece) + (mapped finger skew piece) + P − Pᵀ. Skew pieces add to skew; P − Pᵀ is always skew.
type M2 = [[number, number], [number, number]];
type SkP = { a: number; b: number; P: M2; ks: number[] };
const SKP_EXPR = ['A + B', 'A + P', 'A + B + P − Pᵀ', 'P + Pᵀ', 'P − Pᵀ', 'A − B', 'B + P', 'A + B + P'];
const skpMat = ({ a, b, P }: SkP, k: number): M2 => {
  const A: M2 = [[0, a], [-a, 0]], B: M2 = [[0, b], [-b, 0]], Pt: M2 = [[P[0][0], P[1][0]], [P[0][1], P[1][1]]];
  const terms: [M2, number][][] = [[[A, 1], [B, 1]], [[A, 1], [P, 1]], [[A, 1], [B, 1], [P, 1], [Pt, -1]], [[P, 1], [Pt, 1]], [[P, 1], [Pt, -1]], [[A, 1], [B, -1]], [[B, 1], [P, 1]], [[A, 1], [B, 1], [P, 1]]];
  const t = terms[k]!;
  return [0, 1].map((i) => [0, 1].map((j) => t.reduce((acc, [M, c]) => acc + c * M[i]![j]!, 0))) as M2;
};
const isSkew = (M: M2) => [0, 1].every((i) => [0, 1].every((j) => M[i]![j]! + M[j]![i]! === 0));
P.push(defineProbe<SkP, number[]>({
  id: 'constraints.structural-properties/skew-pieces', concept: 'constraints.structural-properties', pattern: 'pick-picture',
  prompt: 'Pick every sum that is skew.', difficulty: 3,
  generate: (r) => until(r, (rr): SkP => {
    const a = rr.sign() * rr.int(1, 3), b = rr.sign() * rr.int(1, 3);
    const P: M2 = [[rr.pick([-2, -1, 1, 2]), rr.int(-2, 2)], [rr.int(-2, 2), rr.pick([-2, -1, 1, 2])]];
    return { a, b, P, ks: rr.shuffle([0, 1, 2, 3, 4, 5, 6, 7]).slice(0, 4) };
  }, (x) => {
    const sk = x.ks.filter((k) => isSkew(skpMat(x, k))).length;
    return x.P[0][1] !== x.P[1][0] && x.a !== x.b && x.a !== -x.b && sk >= 1 && sk <= 3;
  }),
  scene: ({ a, b, P }) => scene2(V5,
    txt([-3.3, 2.75], 'A: object', 'given', 16), mat([-4.0, 2.35], [[0, a], [-a, 0]], 'given', 30),
    txt([-0.3, 2.75], 'B: fingers', 'given', 16), mat([-1.0, 2.35], [[0, b], [-b, 0]], 'given', 30),
    txt([2.9, 2.75], 'P', 'accent', 16), mat([2.2, 2.35], P, 'accent', 30),
    txt([0, 0.4], 'M̃̇ − 2C̃ = A + B + P − Pᵀ', 'given', 20)),
  widget: (i) => ({ k: 'pick', options: i.ks.map((k) => card([-2, -1.4, 2, 1.6], txt([0, 1.15], SKP_EXPR[k]!, 'given', 17), mat([-0.7, 0.55], skpMat(i, k), 'given', 24))) }),
  truth: (i) => i.ks.flatMap((k, j) => (isSkew(skpMat(i, k)) ? [j] : [])),
  reveal: (i) => [truthText([-2.4, -1.2], 'P − Pᵀ =', 18), mat([-1.1, -0.8], skpMat(i, 4), 'truth', 28), truthText([2.6, -1.2], 'skew + skew: skew', 18)],
  hints: (i) => [
    [box([0, 0.4], 6.2, 0.8)],
    [note([0, -0.6], 'skew: Sᵀ = −S', 16)],
    [note([0, -1.3], 'diagonal must be 0', 16)],
    [note([-2.4, -2.2], 'P − Pᵀ =', 16), mat([-1.1, -1.8], skpMat(i, 4), 'hint', 28)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => i.ks[j] === 3), hint: () => [note([0, -2.9], 'P + Pᵀ is symmetric', 15)] },
    { test: (p, i) => p.some((j) => !isSkew(skpMat(i, i.ks[j]!))), hint: () => [note([0, -2.9], 'a lone P spoils it', 15)] },
    { test: (p, i) => i.ks.some((k, j) => (k === 2 || k === 4) && !p.includes(j)), hint: () => [note([0, -2.9], 'P − Pᵀ is always skew', 15)] },
    { test: (p, i) => i.ks.some((k, j) => (k === 0 || k === 5) && !p.includes(j)), hint: () => [note([0, -2.9], 'skew plus skew stays skew', 15)] },
  ],
}));

const GOOD_C = ['PD + gravity', 'computed torque', 'augmented PD'], BAD_C = ['computed torque, M_o only', 'feedforward only', 'PD, no gravity'];
const BAD_NOTE: Record<string, string> = { 'computed torque, M_o only': 'finger inertia left out', 'feedforward only': 'no feedback, no proof', 'PD, no gravity': 'gravity is not cancelled' };
P.push(defineProbe<{ cards: { s: string; ok: boolean }[] }, number[]>({
  id: 'constraints.structural-properties/controllers-carry-over', concept: 'constraints.structural-properties', pattern: 'pick-picture',
  prompt: 'Pick every controller whose proof still works.', difficulty: 2,
  generate: (r) => {
    const ng = r.int(2, 3), good = r.shuffle([...GOOD_C]).slice(0, ng), bad = r.shuffle([...BAD_C]).slice(0, 4 - ng);
    return { cards: r.shuffle([...good.map((s) => ({ s, ok: true })), ...bad.map((s) => ({ s, ok: false }))]) };
  },
  scene: () => scene2(V5,
    txt([0, 2.3], 'M̃ẍ + C̃ẋ + Ñ = F', 'given', 28),
    txt([-2.2, 0.6], 'M̃ > 0 ✓', 'accent', 22), txt([2.2, 0.6], 'M̃̇ − 2C̃ skew ✓', 'accent', 22),
    txt([0, -1.0], 'hand holding object', 'fixed', 16)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => textCard(c.s, 20)) }),
  truth: ({ cards }) => cards.map((c, i) => (c.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -2.4], 'full M̃ + feedback', 18)],
  hints: () => [
    [box([0, 0.6], 8.4, 1.0)],
    [note([0, -1.7], 'same two facts', 16)],
    [note([-3, -2.4], 'needs the full M̃', 15)],
    [note([3, -2.4], 'needs feedback, Ñ cancelled', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => !cards[i]!.ok), hint: ({ cards }, p) => [note([0, 3.0], BAD_NOTE[cards.find((c, i) => !c.ok && (p ?? []).includes(i))?.s ?? ''] ?? 'that proof breaks', 15)] },
    { test: (p, { cards }) => cards.some((c, i) => c.ok && !p.includes(i)), hint: () => [note([0, 3.0], 'arm proofs carry over', 15)] },
  ],
}));

// ═════════════ 11. hand dynamics on SE(3) ═════════════
type Frm = 'local' | 'global' | 'both' | 'neither';
const FRM_CARD: Record<Frm, string> = { local: 'local (ẍ) form', global: 'global (Vᵇ) form', both: 'both forms', neither: 'neither' };
P.push(defineProbe<{ A: number; order: Frm[] }, number>({
  id: 'constraints.global-object-dynamics/which-form-holds', concept: 'constraints.global-object-dynamics', pattern: 'pick-picture',
  prompt: 'Which equations hold through the whole spin?', difficulty: 3,
  generate: (r) => ({ A: r() < 0.6 ? r.pick([3.6, 4]) : r.pick([1.5, 2, 2.4]), order: r.shuffle(['local', 'global', 'both', 'neither'] as Frm[]) }),
  scene: ({ A }) => scene2([-1, -1.4, 8, 4.8],
    ...axes2(0, 6.6, -0.4, 4.4, 'time', 'tilt'),
    seg([0, 3], [6.4, 3], 'fixed', 1.5, true), txt([7.2, 3], '90°', 'fixed', 15),
    { k: 'curve', f: (t: number) => A * Math.sin((PI * t) / 6), from: 0, to: 6, role: 'accent', width: 3 },
    txt([3, -0.9], 'object tumbling', 'given', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((f) => textCard(FRM_CARD[f], 20)) }),
  truth: ({ A, order }) => order.indexOf(A > 3 ? 'global' : 'both'),
  reveal: ({ A }) => [truthText([5.2, 4.3], A > 3 ? 'only Vᵇ form' : 'both fine here', 18)],
  hints: ({ A }) => {
    const tc = (6 / PI) * Math.asin(Math.min(1, 3 / A));
    return [
      [ring([3, Math.min(A, 4)], 0.5)],
      [note([1.6, 4.3], 'Euler fails at 90°', 15)],
      [note([5.2, 1.0], 'Vᵇ: no chart', 15)],
      [A > 3 ? mark([tc, 3], 'J(x) singular') : note([3, 0.5], 'never reaches 90°', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { A, order }) => A > 3 && (order[p] === 'local' || order[p] === 'both'), hint: () => [note([3, 4.4], 'J(x) is singular there', 15)] },
    { test: (p, { A, order }) => A <= 3 && order[p] === 'global', hint: () => [note([3, 4.4], 'the chart is fine here', 15)] },
    { test: (p, { order }) => order[p] === 'neither', hint: () => [note([3, 4.4], 'Vᵇ form always works', 15)] },
  ],
}));

const BL = ['ẋ', 'Vᵇ', 'F', 'Fᵇ'];
// Lay an equation out as separate tokens so a blank sits at a known x (width estimated per glyph).
const glyphW = (t: string, size: number) => [...t.normalize('NFD')].reduce((w, c) => w + (/[\u0300-\u036f]/.test(c) ? 0 : /[ᵃ-ᶿ⁰-⁹₀-₉]/.test(c) ? 0.6 : 1), 0) * size * 0.0082;
function eqTokens(toks: string[], y: number, size: number, role: Role = 'given'): { els: El2[]; xs: number[] } {
  const gap = size * 0.006, ws = toks.map((t) => glyphW(t, size));
  let x = -(ws.reduce((a, b) => a + b, 0) + gap * (toks.length - 1)) / 2;
  const xs = ws.map((w) => { const c = x + w / 2; x += w + gap; return c; });
  return { els: toks.map((t, i) => txt([xs[i]!, y], t, role, size)), xs };
}
const fbToks = (vel: boolean) => vel ? ['global:', 'M̃V̇ᵇ', '+', 'C̃', '▢', '+', 'Ñ', '=', 'Fᵇ'] : ['global:', 'M̃V̇ᵇ', '+', 'C̃Vᵇ', '+', 'Ñ', '=', '▢'];
const fbBlankX = (vel: boolean) => { const t = fbToks(vel); return eqTokens(t, 0.9, 26).xs[t.indexOf('▢')]!; };
P.push(defineProbe<{ vel: boolean; order: number[] }, number>({
  id: 'constraints.global-object-dynamics/fill-the-blank', concept: 'constraints.global-object-dynamics', pattern: 'pick-picture',
  prompt: 'What fills the blank in the global form?', difficulty: 2,
  generate: (r) => ({ vel: r() < 0.6, order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ vel }) => scene2(V5,
    txt([0, 2.4], 'local: M̃ẍ + C̃ẋ + Ñ = F', 'fixed', 20),
    ...eqTokens(fbToks(vel), 0.9, 26).els,
    { k: 'body', pose: { t: 0.5, x: 0, y: -1.6 }, shape: rectPts(1.6, 1), role: 'given' },
    { k: 'frame', pose: { t: 0.5, x: 0, y: -1.6 }, len: 0.9, label: 'b' },
    ...spin([0, -1.6], 1, 'accent', 'ω^b', 1.1, [1.4, 0.9])),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(BL[k]!, 30)) }),
  truth: ({ vel, order }) => order.indexOf(vel ? 1 : 3),
  reveal: ({ vel }) => [truthText([3.4, -1.6], vel ? 'Vᵇ: body twist' : 'Fᵇ: body wrench', 18)],
  hints: ({ vel }) => [
    [box([fbBlankX(vel), 0.9], 0.5, 0.75)],
    [note([-3.4, -0.6], vel ? 'V̇ᵇ already there' : 'Vᵇ on left', 15)],
    [note([-3.4, -1.2], 'body frame throughout', 15)],
    [note([-3.4, -1.8], 'no Euler rates', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 0, hint: () => [note([0, -2.9], 'ẋ fails at singular poses', 15)] },
    { test: (p, { vel, order }) => vel && order[p]! >= 2, hint: () => [note([0, -2.9], 'a velocity goes here', 15)] },
    { test: (p, { vel, order }) => !vel && order[p]! <= 1, hint: () => [note([0, -2.9], 'a wrench goes here', 15)] },
    { test: (p, { vel, order }) => !vel && order[p] === 2, hint: () => [note([0, -2.9], 'keep the body frame', 15)] },
  ],
}));

// ═════════════ 12. torques that only squeeze ═════════════
P.push(defineProbe<Lev, number>({
  id: 'constraints.torque-internal-force/balance-torque', concept: 'constraints.torque-internal-force', pattern: 'set-value',
  prompt: 'Set τ₂ so the block stays still.', difficulty: 2,
  generate: (r) => until(r, (rr) => { const l1 = rr.int(1, 3), l2 = rr.int(1, 3), t1 = rr.pick([2, 3, 4, 6]); return { t1, l1, l2, t2: (t1 * l2) / l1 }; },
    ({ t2, l1, l2 }) => l1 !== l2 && t2 <= 12 && Number.isInteger(t2 * 2)),
  scene: (i) => scene2([-0.8, -2.4, 12.8, 7.2], { k: 'numberline', from: 0, to: 12, step: 1, role: 'fixed' }, ...leverScene(i, 6, 'τ_2 = ?'), txt([6, 6.4], 'block stays still', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ t2 }) => t2,
  reveal: ({ t1, l1, t2 }) => [truthPoint([t2, 0], n(t2)), truthText([6, -1.6], `f = ${n(t1 / l1)} both sides`, 18)],
  hints: ({ t1, l1, t2 }) => [
    [ring([6 - 2.18, 1.2], 0.6)],
    [note([10.5, 6.4], 'equal tip forces', 15)],
    [bracket(Math.max(0, t2 - 2), Math.min(12, t2 + 2))],
    [note([1.6, 5.4], `f_1 = ${n(t1)}/${l1} = ${n(t1 / l1)}`, 15)],
  ],
  misconceptions: [
    { test: (x, { t1 }) => x === t1, hint: () => [note([6, -2], 'the levers differ in length', 15)] },
    { test: (x, { t1, l1, l2 }) => x === (t1 * l1) / l2 && l1 !== l2, hint: () => [note([6, -2], 'longer lever needs more τ', 15)] },
  ],
}));

type NF = { fs: { a: number; m: number }[]; internal: boolean };
const NFO: V2 = [3.3, 0];
const nfForces = (fs: NF['fs']) => fs.map(({ a, m }) => ({ at: mulP(u(a), 1.3), f: mulP(u(a + 180), m) }));
const nfSum = (fs: NF['fs']): V2 => clP(nfForces(fs).reduce<V2>((s, { f }) => addP(s, f), [0, 0]));
P.push(defineProbe<NF, V2>({
  id: 'constraints.torque-internal-force/net-force', concept: 'constraints.torque-internal-force', pattern: 'place-vector',
  prompt: 'Draw the net force on the disk.', difficulty: 2,
  generate: (r) => {
    const internal = r() < 0.4, three = r() < 0.4, a0 = r.int(0, 11) * 30, m = r.pick([1.2, 1.4]), d = r.pick([0.4, 0.6, 0.8]);
    if (three) {
      const ms = internal ? [m, m, m] : r.shuffle([m, m, cl(m - d)]);
      return { fs: [0, 120, 240].map((k, j) => ({ a: a0 + k, m: ms[j]! })), internal };
    }
    const m2 = internal ? m : cl(m - d);
    return { fs: [{ a: a0, m }, { a: a0 + 180, m: m2 }], internal };
  },
  scene: ({ fs }) => scene2(V5,
    circ([-1.4, 0], 1.3, 'given', true),
    ...nfForces(fs).flatMap(({ at, f }) => { const p = addP(at, [-1.4, 0]); return [...fingerTip(subP(p, mulP(f, 0.75)), unitP(f), 'fixed', 0.13, 0.55), arr(subP(p, mulP(f, 0.75)), p, 'accent', undefined, 3)]; }),
    pt(NFO, 'given'), txt([3.3, 2.5], 'net force here', 'given', 15), txt([-1.4, 2.6], 'finger pushes', 'given', 15)),
  widget: () => ({ k: 'vector', from: NFO, start: addP(NFO, [0.9, 1.0]), snap: 0.1 }),
  truth: ({ fs }) => clP(addP(NFO, mulP(nfSum(fs), 0.75))),
  tolerance: 0.2,
  reveal: ({ fs, internal }) => internal ? [truthPoint(NFO, 'F = 0'), truthText([3.3, -1.4], 'only squeeze', 18)] : [truthArrow(NFO, addP(NFO, mulP(nfSum(fs), 0.75)), 'F')],
  hints: ({ fs }) => {
    const F = nfForces(fs).map(({ f }) => mulP(f, 0.75));
    return [
      [ring([-1.4, 0], 1.6)],
      [note([3.3, -2.0], 'chain tip-to-tail', 15)],
      [note([3.3, -2.6], 'opposite ones cancel', 15)],
      [nudge(NFO, addP(NFO, F[0]!)), nudge(addP(NFO, F[0]!), addP(NFO, addP(F[0]!, F[1]!)))],
    ];
  },
  misconceptions: [
    { test: (p, { fs }) => nfForces(fs).some(({ f }) => dst(p, addP(NFO, mulP(f, 0.75))) < 0.2) && dst(p, addP(NFO, mulP(nfSum(fs), 0.75))) > 0.2, hint: () => [note([0, -2.8], 'add all the forces', 15)] },
  ],
}));

// ═════════════ 13. multipliers are contact forces ═════════════
type Rx = { cy: number; a: number; L: number };
P.push(defineProbe<Rx, V2>({
  id: 'constraints.multipliers-are-contact-forces/force-on-finger', concept: 'constraints.multipliers-are-contact-forces', pattern: 'place-vector',
  prompt: 'Draw the contact force on the fingertip.', difficulty: 2,
  generate: (r) => ({ cy: r.pick([-0.6, 0, 0.6]), a: r.pick([-30, -15, 0, 15, 30]), L: r.pick([1.2, 1.5]) }),
  scene: ({ cy, a, L }) => {
    const C: V2 = [0.3, cy];
    return scene2(V5,
      poly(rectPts(3, 3.4, [1.8, 0]), 'given', true, 2),
      armEl(chainPts([-4, -2.8], [0.05, cy], 2, 0.5), 'fixed', 10), circ([0.05, cy], 0.25, 'fixed', true),
      arr(C, addP(C, mulP(u(a), L)), 'accent', 'λ'), txt(addP(addP(C, mulP(u(a), L)), [0.2, 0.45]), 'push on object', 'accent', 14),
      txt([-2.6, 2.7], 'finger: τ ? J_{h}ᵀλ', 'given', 18), txt([2.6, 2.7], 'object: +Gλ', 'given', 18));
  },
  widget: ({ cy }) => ({ k: 'vector', from: [0.05, cy], start: [0.05, cy + 1.3], snap: 0.1 }),
  truth: ({ cy, a, L }) => clP(subP([0.05, cy], mulP(u(a), L))),
  tolerance: 0.25,
  reveal: ({ cy, a, L }) => [truthArrow([0.05, cy], subP([0.05, cy], mulP(u(a), L)), '−λ'),
    truthText([-2.6, 2.1], 'M_{f}θ̈ + … = τ − J_{h}ᵀλ', 16), truthText([2.6, 2.1], 'M_{o}ẍ + … = Gλ', 16)],
  hints: ({ cy, a }) => [
    [ring([0.3, cy], 0.5)],
    [note([-2.6, 1.6], 'equal and opposite', 15)],
    [seg(addP([0.3, cy], mulP(u(a), -2.2)), addP([0.3, cy], mulP(u(a), 2.2)), 'hint', 2, true)],
    [note([-2.6, 1.0], 'object pushes back', 15)],
  ],
  misconceptions: [
    { test: (p, { cy, a, L }) => dst(p, addP([0.05, cy], mulP(u(a), L))) < 0.3, hint: () => [note([0, -2.8], 'the finger is pushed back', 15)] },
  ],
}));

type PairK = 'sq' | 'chord' | 'tri' | 'shift' | 'twist' | 'unequal' | 'triOff';
const PAIR_OK: Record<PairK, boolean> = { sq: true, chord: true, tri: true, shift: false, twist: false, unequal: false, triOff: false };
/** One card: kind, turn φ (deg), push size m, chord / twist offset c, unequal ratio q. */
type PairC = { k: PairK; phi: number; m: number; c: number; q: number };
const PR = 0.9; // the disc's radius
const pairForces = ({ k, phi, m, c, q }: PairC): { at: V2; f: V2 }[] => {
  const d = u(phi), pp = perpP(d), on = (deg: number): V2 => mulP(u(deg), PR), inward = (deg: number, s = m) => ({ at: on(deg), f: mulP(u(deg), -s) });
  const h = Math.sqrt(PR * PR - c * c);
  switch (k) {
    case 'sq': return [inward(phi), inward(phi + 180)];
    case 'chord': return [{ at: addP(mulP(pp, c), mulP(d, -h)), f: mulP(d, m) }, { at: addP(mulP(pp, c), mulP(d, h)), f: mulP(d, -m) }];
    case 'tri': return [inward(phi), inward(phi + 120), inward(phi + 240)];
    case 'shift': return [inward(phi), inward(phi + 90)];
    case 'twist': return [{ at: addP(mulP(pp, c), mulP(d, -h)), f: mulP(d, m) }, { at: addP(mulP(pp, -c), mulP(d, h)), f: mulP(d, -m) }];
    case 'unequal': return [inward(phi), inward(phi + 180, m * q)];
    case 'triOff': return [inward(phi), inward(phi + 120), { at: on(phi + 240), f: mulP(u(phi + 240 + 35), -m) }];
  }
};
const pairEls = (pc: PairC, cc: V2 = [0, 0], s = 1, role: Role = 'accent'): El2[] => [
  circ(cc, PR * s, 'given', true),
  ...pairForces(pc).map(({ at, f }) => { const p = addP(cc, mulP(at, s)); return arr(subP(p, mulP(f, 1.3 * s)), p, role, undefined, 3); }),
];
P.push(defineProbe<{ ks: PairC[] }, number[]>({
  id: 'constraints.multipliers-are-contact-forces/internal-pairs', concept: 'constraints.multipliers-are-contact-forces', pattern: 'pick-picture',
  prompt: 'Which λ sets leave the disc unmoved?', difficulty: 2,
  generate: (r) => {
    const good = r.shuffle(['sq', 'chord', 'tri'] as PairK[]), bad = r.shuffle(['shift', 'twist', 'unequal', 'triOff'] as PairK[]);
    const ng = r.int(1, 3);
    const kinds = r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]);
    return { ks: kinds.map((k): PairC => ({ k, phi: r.int(0, 11) * 15, m: Math.round(r.uniform(0.6, 1.0) * 20) / 20, c: Math.round(r.uniform(0.25, 0.6) * 20) / 20, q: Math.round(r.uniform(0.4, 0.7) * 20) / 20 })) };
  },
  scene: () => scene2(V5, txt([0, 2.2], 'Gλ = net wrench', 'given', 26), txt([0, 0.9], 'λ: contact forces', 'accent', 18), txt([0, -0.2], 'unmoved ⇔ Gλ = 0', 'given', 20)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((pc) => card([-2, -1.8, 2, 1.8], ...pairEls(pc))) }),
  truth: ({ ks }) => ks.map((pc, i) => (PAIR_OK[pc.k] ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.4], 'λ in N(G)', 22), truthText([0, -2.3], 'F = 0 and M = 0', 18)],
  hints: () => [
    [box([0, 2.2], 5.2, 0.9)],
    [note([-3.2, -1.2], 'forces and moments', 15)],
    [note([-3.2, -1.8], 'F = 0, M = 0', 15)],
    [...pairEls({ k: 'sq', phi: 0, m: 0.8, c: 0, q: 1 }, [3.3, -1.5], 0.6, 'hint'), note([3.3, -2.7], 'net 0', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i]!.k === 'twist'), hint: () => [note([0, -2.9], 'offset lines make it spin', 15)] },
    { test: (p, { ks }) => p.some((i) => ks[i]!.k === 'triOff'), hint: () => [note([0, -2.9], 'one push misses the centre', 15)] },
    { test: (p, { ks }) => p.some((i) => ks[i]!.k === 'unequal'), hint: () => [note([0, -2.9], 'unequal pushes leave a force', 15)] },
    { test: (p, { ks }) => p.some((i) => ks[i]!.k === 'shift'), hint: () => [note([0, -2.9], 'those two add up', 15)] },
    { test: (p, { ks }) => ks.some((pc, i) => PAIR_OK[pc.k] && !p.includes(i)), hint: () => [note([0, -2.9], 'that set cancels too', 15)] },
  ],
}));

// ═════════════ 14. motion creates internal forces ═════════════
type Acc = { t1: number; mf: number; a: number };
P.push(defineProbe<Acc, number>({
  id: 'constraints.dynamic-internal-forces/contact-under-accel', concept: 'constraints.dynamic-internal-forces', pattern: 'set-value',
  prompt: 'Contact force at the left finger?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ t1: rr.int(6, 14), mf: rr.int(1, 2), a: rr.pick([-3, -2, -1, 1, 2, 3]) }), (x) => x.t1 - x.mf * x.a >= 1 && x.t1 - x.mf * x.a <= 20),
  scene: ({ t1, mf, a }) => scene2([-0.8, -2.4, 20.8, 8],
    { k: 'numberline', from: 0, to: 20, step: 1, role: 'fixed' },
    seg([2, 1.6], [18, 1.6], 'fixed', 2),
    poly(rectPts(2.2, 1.4, [6.4, 2.4]), 'fixed', true, 2), txt([6.4, 2.4], `m_f = ${mf}`, 'given', 15),
    poly(rectPts(3.4, 2.4, [9.2, 2.9]), 'given', true, 2), txt([9.2, 2.9], 'box', 'given', 16),
    poly(rectPts(2.2, 1.4, [12, 2.4]), 'fixed', true, 2),
    arr([2.6, 2.4], [5.2, 2.4], 'accent'), txt([3.6, 3.2], `τ_1 = ${t1}`, 'accent', 16),
    arr([9.2, 5.4], [9.2 + Math.sign(a) * 2.6, 5.4], 'accent'), txt([9.2 + Math.sign(a) * 3.6, 5.4], `a = ${a}`, 'accent', 16),
    txt([9.2, 6.6], 'all accelerate', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'numberline' }),
  truth: ({ t1, mf, a }) => t1 - mf * a,
  // On the line: τ₁, minus the finger's own share m_f a, leaves λ for the box (τ₁ = m_f a + λ)
  reveal: ({ t1, mf, a }) => [
    truthPoint([t1 - mf * a, 0], n(t1 - mf * a)), truthText([10, -1.6], `${t1} − ${mf}·${pn(a)}`, 18),
    truthArrow([0, 0.95], [t1, 0.95], 'τ_1'), truthArrow([t1, 0.45], [t1 - mf * a, 0.45], '−m_f a'),
    { k: 'segment', a: [t1, 0.45], b: [t1, 0.95], role: 'truth', width: 1.5, dash: true }, truthText([15.8, 4.4], 'τ_1 = m_f a + λ', 18)],
  hints: ({ t1, mf, a }) => {
    const t = t1 - mf * a;
    return [
      [ring([6.4, 2.4], 1.4)],
      [note([15.8, 6.6], 'finger accelerates too', 15)],
      [bracket(Math.max(0, t - 2), Math.min(20, t + 2))],
      [note([15.8, 5.6], `m_f a = ${n(mf * a)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (x, { t1 }) => x === t1, hint: () => [note([10, -2], 'the finger mass takes some', 15)] },
    { test: (x, { t1, mf, a }) => x === t1 + mf * a, hint: () => [note([10, -2], 'subtract the finger’s m_f a', 15)] },
  ],
}));

// 1-D grasp: τ₁ pushes the left finger, τ₂ = 0, everything moves together with a = τ₁/(m₁ + M + m₂). The static guess
// J_h⁻ᵀτ says λ₂ = 0, but the right finger must be accelerated by the box: λ₂ = m₂a. With G = [1, −1] the internal
// (squeeze) part of λ is (λ₁ + λ₂)/2 = τ₁/2 + (m₂ − m₁)a/2, so motion adds squeeze unless m₁ = m₂.
type Sq = { m1: number; M: number; m2: number; a: number };
const sqT1 = ({ m1, M, m2, a }: Sq) => a * (m1 + M + m2);
const SQX = { f1: 3.0, box: 5.6, f2: 8.2 };
P.push(defineProbe<Sq, number>({
  id: 'constraints.dynamic-internal-forces/squeeze-from-motion', concept: 'constraints.dynamic-internal-forces', pattern: 'set-value',
  prompt: 'Contact force at the right finger?', difficulty: 3,
  generate: (r) => until(r, (rr) => {
    const m1 = rr.int(1, 3), m2 = rr() < 0.2 ? m1 : until(rr, (q) => q.int(1, 3), (x) => x !== m1);
    return { m1, M: rr.int(1, 3), m2, a: rr.pick([1, 2, 3]) };
  }, (x) => sqT1(x) <= 18 && x.m2 * x.a <= 9),
  scene: (i) => {
    const t1 = sqT1(i);
    return scene2([-0.8, -2.4, 13.6, 7.6],
      { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
      seg([0.2, 1.6], [12.6, 1.6], 'fixed', 2),
      poly(rectPts(2.0, 1.4, [SQX.f1, 2.4]), 'fixed', true, 2), txt([SQX.f1, 2.4], `m_1 = ${i.m1}`, 'given', 15),
      poly(rectPts(3.2, 2.4, [SQX.box, 2.9]), 'given', true, 2), txt([SQX.box, 2.9], `M = ${i.M}`, 'given', 16),
      poly(rectPts(2.0, 1.4, [SQX.f2, 2.4]), 'fixed', true, 2), txt([SQX.f2, 2.4], `m_2 = ${i.m2}`, 'given', 15),
      arr([0.4, 2.4], [1.95, 2.4], 'accent'), txt([1.1, 3.3], `τ_1 = ${t1}`, 'accent', 16),
      txt([SQX.f2, 3.5], 'τ_2 = 0', 'accent', 16),
      txt([5.6, 6.7], 'all move together', 'given', 16), txt([5.6, 5.8], 'static guess: λ_2 = 0', 'fixed', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, start: 10, display: 'numberline' }),
  truth: (i) => i.m2 * i.a,
  reveal: (i) => {
    const t1 = sqT1(i), l1 = t1 - i.m1 * i.a, l2 = i.m2 * i.a, sc = 0.25, y = 4.55, sq = (l1 + l2) / 2;
    return [
      truthPoint([l2, 0], n(l2)), truthText([5.6, -1.6], `λ_2 = m_2 a = ${i.m2}·${i.a}`, 18),
      truthArrow([4.0 - sc * l1, y], [4.0, y], `λ_1 = ${n(l1)}`), truthArrow([7.2 + sc * l2, y], [7.2, y], `λ_2 = ${n(l2)}`),
      truthText([11.4, 4.4], `squeeze ${n(sq)}`, 17), txt([11.4, 3.7], `static ${n(t1 / 2)}`, 'fixed', 15),
      truthText([11.4, 3.0], `motion adds ${n(sq - t1 / 2)}`, 15),
    ];
  },
  hints: (i) => {
    const t1 = sqT1(i), tot = i.m1 + i.M + i.m2, l2 = i.m2 * i.a;
    return [
      [ring([SQX.f2, 2.4], 1.3)],
      [note([11.4, 6.7], 'it accelerates too', 15)],
      [note([11.4, 5.8], `a = ${t1}/${tot} = ${i.a}`, 15), bracket(Math.max(0, l2 - 2), Math.min(10, l2 + 2))],
      [note([11.4, 5.1], 'λ_2 = m_2 a', 16)],
    ];
  },
  misconceptions: [
    { test: (x) => x === 0, hint: () => [note([5.6, -2.05], 'it must accelerate too', 15)] },
    { test: (x, i) => x === sqT1(i), hint: () => [note([5.6, -2.05], 'not all passes through', 15)] },
    { test: (x, i) => i.M !== i.m2 && x === i.M * i.a, hint: () => [note([5.6, -2.05], 'that accelerates the box', 15)] },
    { test: (x, i) => x === (i.M + i.m2) * i.a, hint: () => [note([5.6, -2.05], 'that is the left contact', 15)] },
  ],
}));

const EXACT: { s: string; ok: boolean }[] = [
  { s: 'still, no gravity', ok: true }, { s: 'massless fingers', ok: true },
  { s: 'accelerating', ok: false }, { s: 'spinning fast', ok: false }, { s: 'still, under gravity', ok: false },
];
P.push(defineProbe<{ cards: number[] }, number[]>({
  id: 'constraints.dynamic-internal-forces/exact-when', concept: 'constraints.dynamic-internal-forces', pattern: 'pick-picture',
  prompt: 'When is λ = J_h⁻ᵀτ exact?', difficulty: 3,
  generate: (r) => ({ cards: until(r, (rr) => rr.shuffle([0, 1, 2, 3, 4]).slice(0, 4), (c) => c.some((k) => EXACT[k]!.ok) && c.some((k) => !EXACT[k]!.ok)) }),
  scene: () => scene2(V5,
    txt([0, 1.5], 'λ = J_h⁻ᵀ(τ − M_{f}θ̈ − C_{f}θ̇ − N_f)', 'given', 26),
    txt([0, -0.3], 'static guess: J_h⁻ᵀτ', 'fixed', 18)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((k) => textCard(EXACT[k]!.s, 18)) }),
  truth: ({ cards }) => cards.map((k, i) => (EXACT[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.6], 'extra terms all 0', 20)],
  hints: () => [
    [box([1.15, 1.5], 4.9, 0.9)],
    [note([0, 2.6], 'each must vanish', 16)],
    [note([-0.2, 0.75], 'θ̈', 16), note([1.3, 0.75], 'θ̇', 16), note([2.8, 0.75], 'gravity', 15)],
    [note([0, -1.4], 'M_f = 0 kills all', 16)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => cards[i] === 4), hint: () => [note([0, -2.6], 'N_f is gravity on fingers', 15)] },
    { test: (p, { cards }) => p.some((i) => cards[i] === 2 || cards[i] === 3), hint: () => [note([0, -2.6], 'motion adds extra terms', 15)] },
  ],
}));

// ═════════════ 15. model holds only inside the cones ═════════════
type Slip = { mu: number; N: number; m: number };
const SB: V2 = [8, 4.4];
P.push(defineProbe<Slip, number>({
  id: 'constraints.model-validity-cone/slip-acceleration', concept: 'constraints.model-validity-cone', pattern: 'set-value',
  prompt: 'At what lift acceleration does slip start?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ mu: rr.pick([0.5, 1]), N: rr.int(2, 8) * 5, m: rr.pick([1, 2]) }), ({ mu, N, m }) => { const a = (2 * mu * N) / m - 10; return a >= 1 && a <= 15 && Number.isInteger(a * 2); }),
  scene: ({ mu, N, m }) => {
    const L: V2 = [SB[0] - 1.7, SB[1]], R: V2 = [SB[0] + 1.7, SB[1]], half = Math.atan(mu) / D;
    return scene2([-0.8, -2.4, 16.8, 8.2],
      { k: 'numberline', from: 0, to: 16, step: 1, role: 'fixed' },
      poly(rectPts(3.4, 2.8, SB), 'given', true, 2), txt(addP(SB, [0, -0.9]), `m = ${m}`, 'given', 16),
      { ...coneA(L, [1, 0], half, 1.6), opacity: 0.45 }, { ...coneA(R, [-1, 0], half, 1.6), opacity: 0.45 },
      ...fingerTip(L, [1, 0], 'fixed', 0.2, 1.6), ...fingerTip(R, [-1, 0], 'fixed', 0.2, 1.6),
      arr([SB[0], SB[1] - 1.4], [SB[0], SB[1] - 2.7], 'accent', 'mg'), arr([SB[0] + 3.4, SB[1] - 0.6], [SB[0] + 3.4, SB[1] + 1.0], 'accent', 'a ↑'),
      txt([2.4, 7.4], `μ = ${n(mu)}`, 'given', 18), txt([2.4, 6.5], `N = ${N} each`, 'given', 18), txt([13.4, 7.4], 'g = 10', 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ mu, N, m }) => (2 * mu * N) / m - 10,
  // the two contact forces follow the learner's a: tangential m(g + a)/2 each, normal N; amber once outside the cone
  live: ({ mu, N, m }, a) => {
    const L: V2 = [SB[0] - 1.7, SB[1]], R: V2 = [SB[0] + 1.7, SB[1]], ft = (m * (10 + a)) / 2, d = unitP([N, ft]);
    const out = ft > mu * N + 1e-9, role: Role = out ? 'hint' : 'accent';
    return [arr(L, addP(L, mulP(d, 1.35)), role, 'f'), arr(R, addP(R, mulP([-d[0], d[1]], 1.35)), role),
      ...(out ? [txt([SB[0], SB[1] + 1.75], 'slips', 'hint', 16)] : [])];
  },
  reveal: ({ mu, N, m }) => {
    const L: V2 = [SB[0] - 1.7, SB[1]], R: V2 = [SB[0] + 1.7, SB[1]], half = Math.atan(mu) / D, t = (2 * mu * N) / m - 10;
    return [truthPoint([t, 0], n(t)), truthArrow(L, addP(L, mulP(u(half), 1.35)), 'f'), truthArrow(R, addP(R, mulP(u(180 - half), 1.35))),
      arcE(L, 0.8, 0, half, 'truth', 'atan μ'), truthText([8, -1.6], 'f on cone edge', 18)];
  },
  hints: ({ mu, N, m }) => {
    const L: V2 = [SB[0] - 1.7, SB[1]], half = Math.atan(mu) / D, t = (2 * mu * N) / m - 10;
    return [
      [ring(addP(L, mulP(u(half), 0.9)), 0.4)],
      [note([13.4, 6.5], 'f_t grows with a', 15)],
      [bracket(Math.max(0, t - 2), Math.min(16, t + 2))],
      [note([13.4, 5.6], 'f_t = m(g + a)/2', 15), note([13.4, 4.9], 'f_t ≤ μN', 15)],
    ];
  },
  misconceptions: [
    { test: (x, { mu, N, m }) => x === (2 * mu * N) / m, hint: () => [note([8, -2], 'gravity needs grip too', 15)] },
    { test: (x, { mu, N, m }) => x === (mu * N) / m - 10, hint: () => [note([8, -2], 'two fingers share the load', 15)] },
  ],
}));

type CC = { mu: number; tilt: number; pull: boolean; ok: boolean };
const contactCard = ({ mu, tilt, pull }: CC): Scene2 => {
  const half = Math.atan(mu) / D, A: V2 = [0, -0.4];
  return card([-1.7, -1.6, 1.7, 1.6],
    poly([[-1.5, -0.4], [1.5, -0.4], [1.5, 1.4], [-1.5, 1.4]], 'given', true, 1.5),
    coneA(A, [0, 1], half, 1.6), ...fingerTip(A, [0, 1], 'fixed', 0.16, 0.7),
    pull ? arr(A, addP(A, mulP(u(-90 + tilt), 1.0)), 'accent', undefined, 3) : arr(A, addP(A, mulP(u(90 - tilt), 1.5)), 'accent', undefined, 3),
    txt([1.0, -1.15], `μ = ${n(mu)}`, 'given', 14));
};
P.push(defineProbe<{ cs: CC[] }, number[]>({
  id: 'constraints.model-validity-cone/valid-contacts', concept: 'constraints.model-validity-cone', pattern: 'pick-picture',
  prompt: 'Pick contacts where the hand model holds.', difficulty: 2,
  generate: (r) => {
    const mk = (kind: 'in' | 'out' | 'pull'): CC => {
      const mu = r.pick(MUS), a = Math.atan(mu) / D, s = r.sign();
      if (kind === 'in') return { mu, tilt: s * Math.round(r.uniform(0, Math.max(0, a - 8))), pull: false, ok: true };
      if (kind === 'out') return { mu, tilt: s * Math.round(Math.min(70, a + r.uniform(10, 25))), pull: false, ok: false };
      return { mu, tilt: s * r.int(0, 10), pull: true, ok: false };
    };
    const kinds = r.shuffle(['in', 'out', r.pick(['in', 'out', 'in']), r.pick(['out', 'pull', 'in'])] as ('in' | 'out' | 'pull')[]);
    return { cs: kinds.map(mk) };
  },
  scene: () => scene2(V5,
    txt([0, 2.3], 'contacts hold', 'given', 24), txt([0, 1.3], '⇔ λ inside cones', 'accent', 20),
    txt([0, 0.2], 'else fingers slip', 'fixed', 16)),
  widget: ({ cs }) => ({ k: 'pick', options: cs.map(contactCard) }),
  truth: ({ cs }) => cs.map((c, i) => (c.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.4], 'inside and pushing', 20)],
  hints: () => [
    [box([0, 1.3], 4.6, 0.8)],
    [note([-3.3, -1.0], 'arrow inside wedge?', 15)],
    [note([-3.3, -1.6], 'fingers only push', 15)],
    [coneA([3.3, -2.6], [0, 1], 30, 1.4, 'hint'), arr([3.3, -2.6], addP([3.3, -2.6], mulP(u(80), 1.3)), 'hint', 'ok', 2.5)],
  ],
  misconceptions: [
    { test: (p, { cs }) => p.some((i) => cs[i]!.pull), hint: () => [note([0, -2.8], 'a finger cannot pull', 15)] },
    { test: (p, { cs }) => p.some((i) => !cs[i]!.ok && !cs[i]!.pull), hint: () => [note([0, -2.8], 'outside the cone: it slips', 15)] },
  ],
}));

// ═════════════ 16. any J θ̇ = Gᵀ ẋ system ═════════════
// Every card has a robot; the violet dot is its task variable x. Only the tied ones (moving the joints moves x,
// two-sided, every instant) fit Jθ̇ = Gᵀẋ. A free arm with x = its own tip is the G = I case.
type Sys = 'beam' | 'chalk' | 'hand' | 'tool' | 'free' | 'near' | 'thrown' | 'lifted';
const SYS_OK: Record<Sys, boolean> = { beam: true, chalk: true, hand: true, tool: true, free: true, near: false, thrown: false, lifted: false };
const SYS_LABEL: Record<Sys, string> = { beam: 'arms carry beam', chalk: 'chalk on board', hand: 'hand holds disk', tool: 'arm holds tool', free: 'x = arm tip', near: 'arm beside box', thrown: 'ball released', lifted: 'tip lifted off' };
const xDot = (at: V2): El2 => pt(at, 'accent', 'x', 6);
const sysEls = (k: Sys): El2[] => {
  switch (k) {
    case 'beam': return [armEl(chainPts([-1.3, -1.3], [-0.8, 0.5], 2, 0.5), 'given', 7), armEl(chainPts([1.3, -1.3], [0.8, 0.5], 2, -0.5), 'given', 7), poly(rectPts(2.4, 0.3, [0, 0.62]), 'given', true, 2), xDot([0, 0.62])];
    case 'chalk': return [seg([0.9, -1.2], [0.9, 1.3], 'given', 6), armEl(chainPts([-1.2, -1.3], [0.8, 0.4], 2, 0.6), 'given', 7), xDot([0.9, 0.4])];
    case 'hand': return [circ([0, 0.4], 0.6, 'given', true), armEl(chainPts([-1.3, -1.3], [-0.6, 0.4], 2, 0.5), 'given', 7), armEl(chainPts([1.3, -1.3], [0.6, 0.4], 2, -0.5), 'given', 7), xDot([0, 0.4])];
    case 'tool': return [armEl(chainPts([-1.0, -1.3], [0.4, 0.4], 2, 0.6), 'given', 7), poly(rectPts(0.9, 0.25, [0.8, 0.4], 0), 'given', true, 2), xDot([0.8, 0.4])];
    case 'free': return [armEl(chainPts([-1.0, -1.3], [0.6, 0.6], 2, 0.6), 'given', 7), xDot([0.6, 0.6])];
    case 'near': return [armEl(chainPts([-1.4, -1.3], [-0.25, 0.2], 2, 0.6), 'given', 7), poly(rectPts(0.8, 0.8, [0.95, 0.2]), 'given', true, 2), xDot([0.95, 0.2])];
    case 'thrown': {
      const g: V2 = [-0.4, 0.2];
      return [armEl(chainPts([-1.4, -1.3], g, 2, 0.6), 'given', 7), seg(g, addP(g, [0.35, 0.25]), 'given', 3), seg(g, addP(g, [0.38, -0.15]), 'given', 3),
        { k: 'param', f: (s: number) => [0 + 1.0 * s, 0.35 + 0.9 * s - 0.5 * s * s] as V2, from: 0, to: 1, role: 'fixed', width: 1.5, dash: true },
        circ([1.05, 0.75], 0.2, 'given', true), xDot([1.05, 0.75])];
    }
    case 'lifted': return [poly(rectPts(1.0, 0.7, [0.4, -0.75]), 'given', true, 2), armEl(chainPts([-1.4, -1.3], [0.4, 0.25], 2, -0.6), 'given', 7), xDot([0.4, -0.75])];
  }
};
const FITS_ARM = [0.9, 0.9];
/** A small before/after: the arm turns (dashed ghost); a tied box goes with the tip, an untied one stays. */
const fitsMini = (base: V2, tied: boolean, role: Role = 'hint'): El2[] => {
  const p0 = planarFK(FITS_ARM, [65 * D, -55 * D], base).points as V2[], p1 = planarFK(FITS_ARM, [85 * D, -55 * D], base).points as V2[];
  const t0 = p0[2]!, t1 = p1[2]!, b0: V2 = addP(t0, tied ? [0.3, 0] : [1.0, 0]), b1: V2 = tied ? addP(t1, [0.3, 0]) : b0;
  return [
    { k: 'arm', pts: p0, role, width: 6 }, { k: 'arm', pts: p1, role, width: 4, dash: true, base: false },
    poly(rectPts(0.5, 0.5, b0), role, false, 2), { ...poly(rectPts(0.5, 0.5, b1), role, false, 2), dash: true },
    { k: 'text', at: addP(base, [0.6, 2.05]), text: tied ? 'tied' : 'not tied', role, size: 15 },
  ];
};
P.push(defineProbe<{ ks: Sys[] }, number[]>({
  id: 'constraints.general-jg-system/fits-the-form', concept: 'constraints.general-jg-system', pattern: 'pick-picture',
  prompt: 'Pick systems of the form Jθ̇ = Gᵀẋ.', difficulty: 2,
  generate: (r) => {
    const good = r.shuffle(['beam', 'chalk', 'hand', 'tool', 'free'] as Sys[]), bad = r.shuffle(['near', 'thrown', 'lifted'] as Sys[]), nb = r.int(1, 2);
    return { ks: r.shuffle([...good.slice(0, 4 - nb), ...bad.slice(0, nb)]) };
  },
  scene: () => scene2(V5, txt([0, 2.4], 'J(q) θ̇ = Gᵀ(q) ẋ', 'given', 30), txt([-2.2, 1.3], 'θ: robot joints', 'given', 17), txt([2.2, 1.3], 'x: violet dot', 'accent', 17)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => card([-1.8, -2.3, 1.8, 1.6], ...sysEls(k), txt([0, -2.0], SYS_LABEL[k], 'given', 14))) }),
  truth: ({ ks }) => ks.map((k, i) => (SYS_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -0.2], 'joints move x', 20), ...fitsMini([-3.4, -3.0], true, 'truth')],
  hints: () => [
    [box([0, 2.4], 5.6, 1.0)],
    [note([-2.6, 0.55], 'θ̇ must fix ẋ', 16)],
    [...fitsMini([-3.4, -3.0], true), ...fitsMini([0.9, -3.0], false)],
    [note([2.6, 0.55], 'tied: moves together', 16)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => !SYS_OK[ks[i]!]), hint: () => [note([0, 0.0], 'joints must fix ẋ', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => k === 'free' && !p.includes(i)), hint: () => [note([0, 0.0], 'x may be the tip', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => SYS_OK[k] && !p.includes(i)), hint: () => [note([0, 0.0], 'any robot tied to x', 15)] },
  ],
}));

// Every instance keeps J square (no spare joints, J invertible), so M̃ is dim x × dim x: welded planar arms have
// 3 joints each (3 grip rows each), welded spatial arms 6 each, and the chalk arm's constraint h has one row per joint.
type Sz = { k: 'beam' | 'chalk' | 'space'; ns: number[]; spin: boolean };
const SZ_DIM = { beam: 3, chalk: 2, space: 6 };
const szDim = ({ k, spin }: Sz) => SZ_DIM[k] + (k === 'chalk' && spin ? 1 : 0);
const szNj = ({ ns }: Sz) => ns.reduce((a, b) => a + b, 0);
const SZ_TIP: V2 = [1.5, 0.3], SZ_U = unitP([2, 1.2]);
/** Arm bases and grip points for the size-of-M̃ scenes. */
const szArms = ({ k, ns }: Sz): { base: V2; tip: V2; bend: number }[] => {
  if (k === 'chalk') return [{ base: [-3, -2.6], tip: SZ_TIP, bend: 0.5 }];
  if (k === 'space') return [{ base: [-3, -2.6], tip: [-0.8, 0.4], bend: 0.5 }, { base: [3.2, -2.6], tip: [1.1, 0.4], bend: -0.5 }];
  return ns.length === 2
    ? [{ base: [-2.6, -2.6], tip: [-1.4, 0.55], bend: 0.5 }, { base: [2.6, -2.6], tip: [1.4, 0.55], bend: -0.5 }]
    : [{ base: [-3.1, -2.6], tip: [-1.6, 0.55], bend: 0.5 }, { base: [0.2, -2.6], tip: [0, 0.55], bend: -0.3 }, { base: [3.1, -2.6], tip: [1.6, 0.55], bend: -0.5 }];
};
P.push(defineProbe<Sz, number>({
  id: 'constraints.general-jg-system/size-of-m-tilde', concept: 'constraints.general-jg-system', pattern: 'count',
  prompt: 'M̃ is N×N. What is N?', difficulty: 2,
  generate: (r) => {
    const k = r.pick(['beam', 'chalk', 'space'] as const);
    if (k === 'beam') return { k, ns: Array.from({ length: r.int(2, 3) }, () => 3), spin: false };
    if (k === 'space') return { k, ns: [6, 6], spin: false };
    const spin = r() < 0.5;
    return { k, ns: [spin ? 6 : r.pick([5, 6])], spin };
  },
  scene: (i) => {
    const { k, ns, spin: sp } = i, els: El2[] = [];
    const arms = szArms(i);
    if (k === 'beam') els.push(poly(rectPts(ns.length === 2 ? 3.8 : 4.4, 0.4, [0, 0.75]), 'given', true, 2), txt([0, 2.75], 'planar beam', 'given', 18), txt([0, 2.2], 'welded grips', 'fixed', 14));
    if (k === 'chalk') {
      els.push(poly([[0.6, -2.4], [2.6, -1.2], [2.6, 2.4], [0.6, 1.2]], 'fixed', true, 2), txt([1.6, 2.75], 'chalk on board', 'given', 18),
        arr(SZ_TIP, addP(SZ_TIP, mulP(SZ_U, 0.85)), 'accent', 'u', 2.5), arr(SZ_TIP, addP(SZ_TIP, [0, 0.85]), 'accent', 'v', 2.5));
      if (sp) els.push(...spin(SZ_TIP, 1, 'accent', undefined, 0.32), txt([1.75, -0.55], 'spin free', 'accent', 14));
      else els.push(txt([1.75, -0.55], 'spin held', 'fixed', 14));
    }
    if (k === 'space') els.push(poly(rectPts(1.6, 1.6, [0, 0.6]), 'given', true, 2), poly([[-0.8, 1.4], [-0.3, 1.9], [1.3, 1.9], [0.8, 1.4]], 'given', true, 2), poly([[0.8, -0.2], [1.3, 0.3], [1.3, 1.9], [0.8, 1.4]], 'given', true, 2),
      txt([0, 2.75], 'object in space', 'given', 18), txt([0, 2.25], 'welded grips', 'fixed', 14));
    arms.forEach(({ base, tip, bend }, j) => {
      const side = base[0] < -0.5 ? -1 : 1;
      els.push(armEl(chainPts(base, tip, ns[j]!, bend), 'given', 8), txt([base[0] + side * 1.0, -2.45], `${ns[j]} joints`, 'fixed', 14));
    });
    return scene2(V5, ...els, txt([-3.55, 2.75], 'M̃ẍ + C̃ẋ + Ñ = F', 'given', 15));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: szDim,
  reveal: (i) => [truthText([3.75, -0.1], `${szDim(i)} × ${szDim(i)}`, 22),
    truthText([3.75, -0.7], i.k === 'beam' ? 'x, y, φ' : i.k === 'chalk' ? (i.spin ? 'u, v, spin' : 'u, v') : '3 slides + 3 turns', 16)],
  hints: (i) => [
    [ring(i.k === 'chalk' ? SZ_TIP : [0, 0.7], 0.8)],
    [note([3.75, 2.0], 'rows follow x', 15)],
    [note([3.75, 1.4], 'not the joints', 15)],
    [note([3.75, 0.8], i.k === 'beam' ? 'x, y, φ' : i.k === 'chalk' ? (i.spin ? 'spot + spin' : 'spot on board') : 'place + turn', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p === szNj(i), hint: () => [note([0, -2.95], 'M̃ lives in task space', 15)] },
    { test: (p, i) => i.k === 'space' && p === 3, hint: () => [note([0, -2.95], 'in space it turns too', 15)] },
    { test: (p, i) => i.k === 'beam' && p === 2, hint: () => [note([0, -2.95], 'the beam can turn', 15)] },
    { test: (p, i) => i.k === 'chalk' && i.spin && p === 2, hint: () => [note([0, -2.95], 'the spin is free', 15)] },
    { test: (p, i) => i.k === 'chalk' && !i.spin && p === 3, hint: () => [note([0, -2.95], 'the spin is held', 15)] },
  ],
}));

// ═════════════ 17. coordinated lifting ═════════════
type Lift = { k: number; c: number; ns: number[] };
P.push(defineProbe<Lift, number>({
  id: 'constraints.coordinated-lifting-dynamics/rows-of-j', concept: 'constraints.coordinated-lifting-dynamics', pattern: 'count',
  prompt: 'How many rows does J have?', difficulty: 2,
  generate: (r) => { const k = r.int(2, 3), c = r.pick([3, 6]); return { k, c, ns: Array.from({ length: k }, () => (c === 3 ? r.int(3, 4) : r.int(6, 7))) }; },
  scene: ({ k, c, ns }) => {
    const xs = k === 2 ? [-1.8, 1.8] : [-2.4, 0, 2.4];
    return scene2(V5,
      poly(rectPts(6, 0.5, [0, 1.2]), 'given', true, 2),
      ...xs.flatMap((x, i): El2[] => [armEl(chainPts([x * 1.25, -2.7], [x, 0.95], ns[i]!, i % 2 ? -0.4 : 0.4), 'given', 9), poly(rectPts(0.5, 0.5, [x, 1.2]), 'fixed', true, 2), txt([x * 1.25 + 0.6, -2.4], `${ns[i]} joints`, 'fixed', 14)]),
      txt([0, 2.4], c === 3 ? 'planar, welded grips' : 'spatial, welded grips', 'given', 18),
      txt([-3.4, 2.4], 'J θ̇ = Gᵀ ẋ', 'given', 16));
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k, c }) => k * c,
  reveal: ({ k, c }) => [truthText([3.3, 2.4], `${k} × ${c} = ${k * c}`, 20)],
  hints: ({ k, c }) => [
    [ring([k === 2 ? -1.8 : -2.4, 1.2], 0.5)],
    [note([3.3, 0.2], 'welded: all directions', 15)],
    [note([3.3, -0.4], 'stack every grip', 15)],
    [note([3.3, -1.0], `grip 1: ${c} rows`, 15)],
  ],
  misconceptions: [
    { test: (p, { ns }) => p === ns.reduce((a, b) => a + b, 0), hint: () => [note([0, -2.9], 'that counts columns', 15)] },
    { test: (p, { c }) => p === c, hint: () => [note([0, -2.9], 'every grip adds rows', 15)] },
  ],
}));

type Grip = 'weld' | 'pad' | 'tip' | 'ice';
const GRIP_CARD: Record<Grip, string> = { ice: '1 force', tip: 'cone', pad: 'cone + spin', weld: 'every wrench' };
const GRIP_N: Record<Grip, number> = { ice: 1, tip: 3, pad: 4, weld: 6 };
const gripCard = (g: Grip): Scene2 => {
  const A: V2 = [0, -0.4], els: El2[] = [seg([-1.5, -0.4], [1.5, -0.4], 'given', 2)];
  if (g === 'ice') els.push(arr(A, [0, 0.9], 'accent', undefined, 3));
  if (g === 'tip' || g === 'pad') els.push(coneA(A, [0, 1], 30, 1.4), arr(A, [0.3, 0.8], 'accent', undefined, 3));
  if (g === 'pad') els.push(...spin([0, 0.9], 1, 'accent', undefined, 0.35));
  if (g === 'weld') els.push(arr(A, [0, 0.9], 'accent', undefined, 3), arr(A, [1.2, -0.4], 'accent', undefined, 3), arr(A, [-1.2, -0.4], 'accent', undefined, 3), arr(A, [0, -1.4], 'accent', undefined, 3), ...spin([0, 0.9], 1, 'accent', undefined, 0.3), ...spin([1.0, 0.6], -1, 'accent', undefined, 0.3));
  return card([-1.8, -1.9, 1.8, 1.6], ...els, txt([0, -1.7], GRIP_CARD[g], 'given', 15));
};
const GRIP_SCENE: Record<Grip, string> = { weld: 'welded jaw', pad: 'rubber pad', tip: 'hard tip', ice: 'icy tip' };
P.push(defineProbe<{ g: Grip; order: Grip[] }, number>({
  id: 'constraints.coordinated-lifting-dynamics/grip-contact-model', concept: 'constraints.coordinated-lifting-dynamics', pattern: 'pick-picture',
  prompt: 'Which contact model fits this grip?', difficulty: 2,
  generate: (r) => ({ g: r() < 0.5 ? 'weld' : r.pick(['pad', 'tip', 'ice'] as const), order: r.shuffle(['weld', 'pad', 'tip', 'ice'] as Grip[]) }),
  scene: ({ g }) => {
    const els: El2[] = [poly(rectPts(4.4, 1, [0, 0.9]), 'given', true, 2)];
    if (g === 'weld') els.push(poly([[-1.2, -0.9], [1.2, -0.9], [1.2, 0.4], [0.7, 0.4], [0.7, -0.4], [-0.7, -0.4], [-0.7, 0.4], [-1.2, 0.4]], 'fixed', true, 2), poly([[-1.2, 1.4], [1.2, 1.4], [1.2, 1.9], [-1.2, 1.9]], 'fixed', true, 2), txt([0, -1.3], '+ bolts', 'fixed', 14));
    // Each contact drawn as what it is physically: a squashed soft patch, a small hard point on rough stone, a point on an ice film.
    else if (g === 'pad') els.push(armEl(chainPts([-1.6, -2.7], [0, -0.05], 2, 0.5), 'fixed', 10), circ([0, -0.05], 0.3, 'accent', true),
      poly([[-0.62, 0.4], [0.62, 0.4], [0.48, 0.22], [-0.48, 0.22]], 'accent', true, 2), txt([1.5, 0.0], 'squashed', 'accent', 14));
    else if (g === 'tip') els.push(armEl(chainPts([-1.6, -2.7], [0, 0.12], 2, 0.5), 'fixed', 10), circ([0, 0.27], 0.12, 'fixed', true),
      ...[-1.8, -1.4, -1.0, -0.6, 0.6, 1.0, 1.4, 1.8].map((x) => seg([x, 0.4], [x + 0.16, 0.56], 'fixed', 1.5)), txt([2.9, 0.1], 'rough', 'fixed', 14));
    else els.push(armEl(chainPts([-1.6, -2.7], [0, 0.12], 2, 0.5), 'fixed', 10), circ([0, 0.24], 0.14, 'fixed', true),
      poly([[-2.2, 0.4], [2.2, 0.4], [2.2, 0.52], [-2.2, 0.52]], 'accent', true, 1),
      ...[-1.6, -0.9, 0.9, 1.6].map((x) => seg([x, 0.62], [x + 0.3, 0.62], 'accent', 1.5)), txt([2.9, 0.1], 'ice film', 'accent', 14));
    return scene2(V5, ...els, txt([0, 2.6], GRIP_SCENE[g], 'given', 22));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(gripCard) }),
  truth: ({ g, order }) => order.indexOf(g),
  reveal: ({ g }) => {
    const C: V2 = [0, 0.4], els: El2[] = [truthText([3.2, -1.6], `passes ${GRIP_N[g]} of 6`, 18), truthArrow(C, [0, 1.5])];
    if (g !== 'ice') els.push(truthArrow(C, [-1.1, 0.4]), truthArrow(C, [1.1, 0.4]));
    if (g === 'pad' || g === 'weld') els.push(...spin([0, 1.5], 1, 'truth', undefined, 0.32));
    if (g === 'weld') els.push(truthArrow(C, [0, -0.5]), ...spin([1.6, 1.0], -1, 'truth', undefined, 0.3));
    return els;
  },
  hints: ({ g }) => [
    [ring([0, 0.3], 0.7)],
    [note([3.2, 1.6], 'what is resisted?', 15)],
    [note([3.2, 0.9], g === 'weld' ? 'resists slide, twist' : g === 'pad' ? 'pad grips spin' : g === 'tip' ? 'friction, no spin' : 'nothing sideways', 15)],
    [note([3.2, 0.2], `${GRIP_N[g]} wrench directions`, 15)],
  ],
  misconceptions: [
    { test: (p, { g, order }) => g === 'weld' && order[p] !== 'weld', hint: () => [note([0, -2.8], 'a weld resists everything', 15)] },
    { test: (p, { g, order }) => g !== 'weld' && order[p] === 'weld', hint: () => [note([0, -2.8], 'a fingertip can slip', 15)] },
  ],
}));

// ═════════════ 18. workspace dynamics as G = I ═════════════
type Torch = { A: number; m: number };
P.push(defineProbe<Torch, number>({
  id: 'constraints.workspace-as-constraint/torch-doubles', concept: 'constraints.workspace-as-constraint', pattern: 'set-value',
  prompt: 'Torch mass doubles: new M̃?', difficulty: 2,
  generate: (r) => ({ A: r.int(2, 6), m: r.int(1, 4) }),
  scene: ({ A, m }) => scene2([-0.8, -2.4, 16.8, 7.6],
    { k: 'numberline', from: 0, to: 16, step: 1, role: 'fixed' },
    armEl(chainPts([1.5, 1.4], [5.2, 4.6], 3, 0.6), 'given', 10),
    poly([[5.2, 4.4], [7.2, 4.0], [7.3, 4.4], [5.3, 4.9]], 'accent', true, 2), txt([6.6, 5.3], 'torch', 'accent', 15),
    txt([12, 6.8], 'M̃ = M_o + J⁻ᵀM_{f}J⁻¹', 'given', 22),
    txt([12, 5.6], `torch M_o = ${m}`, 'accent', 18), txt([12, 4.6], `arm part = ${A}`, 'given', 18),
    txt([12, 3.4], 'torch × 2', 'accent', 20),
    { k: 'point', at: [A + m, 0], role: 'fixed', size: 7, label: 'before' }),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 1, start: 0, display: 'numberline' }),
  truth: ({ A, m }) => A + 2 * m,
  reveal: ({ A, m }) => [truthPoint([A + 2 * m, 0], n(A + 2 * m)), truthText([8, -1.6], `${A} + 2·${m}`, 18)],
  hints: ({ A, m }) => [
    [ring([6.3, 4.4], 1.0)],
    [note([12, 2.4], 'only M_o changes', 15)],
    [bracket(Math.max(0, A + 2 * m - 2), Math.min(16, A + 2 * m + 2))],
    [mark([A, 0], 'arm part')],
  ],
  misconceptions: [
    { test: (x, { A, m }) => x === 2 * (A + m), hint: () => [note([8, -2], 'the arm part stays', 15)] },
    { test: (x, { A, m }) => x === A + m, hint: () => [note([8, -2], 'the torch is M_o', 15)] },
  ],
}));

type GI = { p: number; two: boolean };
const GI_L: V2 = [2.3, 0.5]; // the left grip on the scene's tool
/** Squeeze pattern k (0: along x, 1: along y, 2: opposite turns) on a mini tool centred at c; `one` = left grip only. */
const giPair = (k: number, role: Role, c: V2, label?: string, one = false): El2[] => {
  const at: V2[] = one ? [addP(c, [-0.7, 0])] : [addP(c, [-0.55, 0]), addP(c, [0.55, 0])];
  return [
    ...(one ? [] : [poly(rectPts(1.1, 0.45, c), 'fixed', false, 1.5)]), ...(label ? [txt(addP(c, [0, 0.6]), label, role, 15)] : []),
    ...at.flatMap((g, j) => {
      const sg = j === 0 ? 1 : -1;
      if (k === 0) return [arr(addP(g, [-0.5 * sg, 0]), g, role, undefined, 2.5)];
      if (k === 1) return [arr(addP(g, [0, -0.55 * sg]), addP(g, [0, -0.22 * sg]), role, undefined, 2.5)];
      return spin(g, sg, role, undefined, 0.2);
    }),
  ];
};
const GI_AT: V2[] = [[-3.9, -1.55], [-2.1, -1.55], [-0.3, -1.55]];
P.push(defineProbe<GI, number>({
  id: 'constraints.workspace-as-constraint/internal-directions', concept: 'constraints.workspace-as-constraint', pattern: 'count',
  prompt: 'How many internal-force directions does G allow?', difficulty: 2,
  generate: (r) => ({ p: r.pick([2, 3]), two: r() < 0.4 }),
  scene: ({ p, two }) => {
    const cols = two ? 2 * p : p, rows = Array.from({ length: p }, (_, i) => Array.from({ length: cols }, (_, j) => (j % p === i ? 1 : 0)));
    return scene2(V5,
      txt([-3.4, 0.5], 'G =', 'given', 22), mat([-2.8, 0.5 + p * 0.21], rows, 'given', 26),
      armEl(chainPts([1.4, -2.7], [2.3, 0.3], 3, 0.5), 'given', 9),
      two && armEl(chainPts([4.6, -2.7], [3.7, 0.3], 3, -0.5), 'given', 9),
      poly(rectPts(1.4, 0.6, [3.0, 0.5]), 'accent', true, 2),
      txt([3.0, 2.4], two ? 'two arms, tool' : 'one arm, tool', 'given', 16),
      txt([3.0, 1.8], p === 3 ? 'planar: x, y, φ' : 'planar: x, y', 'fixed', 15),
      txt([-2.0, 2.4], 'contact forces → wrench', 'fixed', 15));
  },
  widget: () => ({ k: 'count', max: 8, start: 5 }),
  truth: ({ p, two }) => (two ? p : 0),
  reveal: ({ p, two }) => two
    ? [...Array.from({ length: p }, (_, k) => giPair(k, 'truth', GI_AT[k]!, String(k + 1))).flat(), truthText([-2.0, -2.8], `${p} squeeze patterns`, 18)]
    : [...giPair(0, 'truth', addP(GI_L, [0.7, 0]), undefined, true), seg(addP(GI_L, [-0.6, -0.25]), addP(GI_L, [-0.2, 0.25]), 'truth', 3), seg(addP(GI_L, [-0.6, 0.25]), addP(GI_L, [-0.2, -0.25]), 'truth', 3),
      truthText([-2.0, -2.8], 'no partner push', 18)],
  hints: ({ p, two }) => [
    [box([-2.2, 0.5], 4.4, 0.6 * p + 0.6)],
    [note([-2.0, 1.85], 'size of N(G)', 15)],
    [note([-2.0, -0.35], 'columns − rank', 15)],
    two ? [...giPair(0, 'hint', GI_AT[0]!), note([-2.0, -2.3], 'one squeeze: net 0', 15)] : [...giPair(0, 'hint', addP(GI_L, [0.7, 0]), undefined, true), note([-2.0, -2.3], 'tool just moves', 15)],
  ],
  misconceptions: [
    { test: (x, { p, two }) => !two && x === p, hint: () => [note([0, -2.8], 'G = I hides nothing', 15)] },
    { test: (x, { p, two }) => two && x === 2 * p, hint: () => [note([0, -2.8], 'subtract the rank', 15)] },
  ],
}));

// ═════════════ 19. hybrid surface task ═════════════
type Surf = 'board' | 'groove' | 'ball' | 'corner' | 'dimple' | 'chalk';
const SURF_D: Record<Surf, number> = { board: 2, groove: 1, ball: 2, corner: 1, dimple: 0, chalk: 3 };
const BOARD: V2[] = [[-2.4, -1.2], [2.4, -1.2], [3.4, 1.6], [-1.4, 1.6]];
const SF_A: V2 = [1, 0], SF_B = unitP([1, 2.8]), SF_N: V2 = [0, 1];
/** The tip, its slide directions (drawn) and its push directions for each task surface. */
const surfGeo = (s: Surf): { tip: V2; slide: V2[]; push: V2[] } => {
  switch (s) {
    case 'board': case 'chalk': return { tip: [0.6, 0.4], slide: [SF_A, SF_B], push: [SF_N] };
    case 'groove': return { tip: [0.6, 0.4], slide: [SF_A], push: [SF_N, SF_B] };
    case 'ball': { const nn = unitP([0.9, 1.45]); return { tip: [0.9, 1.25], slide: [perpP(nn), unitP([0.6, -0.35])], push: [nn] }; }
    case 'corner': return { tip: [1.0, 1.6], slide: [SF_A], push: [SF_N, mulP(SF_B, -1)] };
    case 'dimple': return { tip: [0.6, -0.35], slide: [], push: [SF_N, SF_A, SF_B] };
  }
};
P.push(defineProbe<{ s: Surf }, number>({
  id: 'constraints.hybrid-surface-dynamics/dimension-of-x', concept: 'constraints.hybrid-surface-dynamics', pattern: 'count',
  prompt: 'How many numbers describe the tip’s x?', difficulty: 2,
  promptFor: ({ s }) => (s === 'chalk' ? 'How many numbers describe the chalk’s x?' : 'How many numbers describe the tip’s x?'),
  // the truth is uniform over 0..3, so no count is a safe guess
  generate: (r) => {
    const d = r.int(0, 3), opts = (Object.keys(SURF_D) as Surf[]).filter((k) => SURF_D[k] === d);
    return { s: r.pick(opts) };
  },
  scene: ({ s }) => {
    const { tip } = surfGeo(s);
    const els: El2[] = [];
    const label: Record<Surf, string> = { board: 'flat board', groove: 'straight groove', ball: 'ball surface', corner: 'corner of walls', dimple: 'cone dimple', chalk: 'chalk angle counts' };
    if (s !== 'ball') els.push(poly(BOARD, 'fixed', true, 2));
    if (s === 'groove') els.push(seg([-1.9, 0.4], [2.9, 0.4], 'given', 5));
    if (s === 'ball') els.push(circ([0, -0.2], 1.6, 'fixed', true), { k: 'param', f: (t: number) => [1.6 * Math.cos(t), -0.2 + 0.45 * Math.sin(t)] as V2, from: PI, to: 2 * PI, role: 'fixed', width: 1.2 });
    if (s === 'corner') els.push(poly([[-1.4, 1.6], [3.4, 1.6], [3.4, 3.0], [-1.4, 3.0]], 'fixed', true, 2), seg([-1.4, 1.6], [3.4, 1.6], 'given', 3));
    if (s === 'dimple') els.push({ k: 'param', f: (t: number) => [0.6 + 0.9 * Math.cos(t), 0.35 + 0.3 * Math.sin(t)] as V2, from: 0, to: 2 * PI, role: 'given', width: 2 },
      seg([-0.3, 0.35], [0.6, -0.35], 'given', 1.5, true), seg([1.5, 0.35], [0.6, -0.35], 'given', 1.5, true));
    if (s === 'chalk') els.push(...curl(addP(tip, [-0.9, 0.8]), 0.45, -100, 160, 'accent'));
    return scene2(V5, ...els, seg(tip, addP(tip, [-1.8, 1.6]), 'accent', 8), pt(tip, 'accent', s === 'chalk' ? 'chalk' : 'tip', 7),
      txt([-3.4, 2.6], 'tip stays touching', 'given', 16), txt([s === 'ball' ? 2.6 : 2.9, -1.8], label[s], 'given', 16));
  },
  widget: () => ({ k: 'count', max: 6, start: 5 }),
  truth: ({ s }) => SURF_D[s],
  reveal: ({ s }) => {
    const { tip, slide, push } = surfGeo(s), d = SURF_D[s];
    return [truthText([-3.2, -2.2], `x ∈ R^${d}`, 22),
      ...slide.map((t, k) => truthArrow(tip, addP(tip, mulP(t, 1.1)), `x_${k + 1}`)),
      ...(s === 'chalk' ? [truthText(addP(tip, [-0.2, 1.55]), 'x_3: angle', 15)] : []),
      ...push.map((nn) => ({ k: 'arrow', from: addP(tip, mulP(nn, 1.0)), to: tip, role: 'truth', width: 2, dash: true } as El2)),
      truthText([-3.2, -2.85], `${push.length} push direction${push.length === 1 ? '' : 's'}`, 15)];
  },
  hints: ({ s }) => {
    const { tip, slide } = surfGeo(s);
    return [
      [ring(tip, 0.5)],
      [note([-3.4, 1.8], s === 'chalk' ? 'spot plus angle' : 'free tip: 3', 15)],
      [note([-3.4, 1.2], 'count slide directions', 15)],
      slide.length ? slide.map((t) => nudge(tip, addP(tip, mulP(t, 1.1)))) : [note([-3.4, 0.6], 'it cannot slide', 15), ring(tip, 0.25)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === 3 && SURF_D[s] !== 3, hint: () => [note([0, -2.8], 'the surface removes some', 15)] },
    { test: (p, { s }) => p === surfGeo(s).push.length && p !== SURF_D[s], hint: () => [note([0, -2.8], 'that counts push directions', 15)] },
    { test: (p, { s }) => s === 'chalk' && p === 2, hint: () => [note([0, -2.8], 'the chalk’s angle counts too', 15)] },
  ],
}));

type Pr = { b: number; fs: { k: 'n' | 't' | 'o'; L: number; sgn: number }[] };
const pressCard = (b: number, { k, L, sgn }: Pr['fs'][number]): Scene2 => {
  const t = u(b), nOut = perpP(t), T: V2 = [0, 0];
  const dir = k === 'n' ? mulP(nOut, -1) : k === 't' ? mulP(t, sgn) : unitP(addP(mulP(nOut, -1), mulP(t, sgn * 1.2)));
  const back: V2 = addP(mulP(t, 1.7), mulP(nOut, -0.0));
  return card([-1.8, -1.8, 1.8, 1.8],
    poly([addP(back, [0, 0]), mulP(back, -1), addP(mulP(back, -1), mulP(nOut, -0.6)), addP(back, mulP(nOut, -0.6))], 'fixed', true, 1.5),
    seg(back, mulP(back, -1), 'given', 3),
    arr(subP(T, mulP(dir, -L * 0 + L)), T, 'accent', undefined, 3), pt(T, 'given'));
};
P.push(defineProbe<Pr, number[]>({
  id: 'constraints.hybrid-surface-dynamics/press-not-slide', concept: 'constraints.hybrid-surface-dynamics', pattern: 'pick-picture',
  prompt: 'Pick tip forces that press without sliding.', difficulty: 2,
  generate: (r) => {
    const kinds = until(r, (rr) => [0, 1, 2, 3].map(() => rr.pick(['n', 't', 'o', 'n'] as const)), (ks) => ks.includes('n') && ks.some((k) => k !== 'n'));
    return { b: r.pick([0, 20, -20, 35, -35]), fs: kinds.map((k) => ({ k, L: r.pick([0.9, 1.2, 1.4]), sgn: r.sign() })) };
  },
  scene: ({ b }) => {
    const t = u(b), nOut = perpP(t), back = mulP(t, 3.2);
    return scene2(V5,
      poly([back, mulP(back, -1), addP(mulP(back, -1), mulP(nOut, -1)), addP(back, mulP(nOut, -1))], 'fixed', true, 1.5),
      seg(back, mulP(back, -1), 'given', 3), seg([0, 0], mulP(nOut, 2.2), 'accent', 8), pt([0, 0], 'accent', 'chalk', 7),
      txt([-3.2, 2.6], 'GJ⁻ᵀτ = 0 ?', 'given', 20), txt([3.0, -2.6], 'board', 'given', 16));
  },
  widget: ({ b, fs }) => ({ k: 'pick', options: fs.map((f) => pressCard(b, f)) }),
  truth: ({ fs }) => fs.map((f, i) => (f.k === 'n' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ b }) => [truthArrow(mulP(perpP(u(b)), 1.5), [0, 0], 'straight in')],
  hints: ({ b }) => [
    [ring([0, 0], 0.5)],
    [nudge(mulP(u(b), -1.2), mulP(u(b), 1.2), 'x slides here')],
    [seg(mulP(perpP(u(b)), -0.8), mulP(perpP(u(b)), 2.6), 'hint', 2, true)],
    [note([-3.2, 1.9], 'along-board part 0', 15)],
  ],
  misconceptions: [
    { test: (p, { fs }) => p.some((i) => fs[i]!.k !== 'n'), hint: () => [note([0, 2.9], 'a sideways part slides it', 15)] },
  ],
}));

// ── split a task surface h(θ, x) = 0 into J = ∂h/∂θ and Gᵀ = −∂h/∂x (a scotch yoke) ──
type Yoke = { l: number; th: number; c: number };
const YO: V2 = [-5.2, 0.6], YS = 1.1; // crank pivot and drawing scale
const yokeSplit = ({ l, th, c }: Yoke): V2 => [cl(l * Math.cos(th * D)), cl(c)];
P.push(defineProbe<Yoke, V2>({
  id: 'constraints.hybrid-surface-dynamics/split-the-row', concept: 'constraints.hybrid-surface-dynamics', pattern: 'place-point',
  prompt: 'Place (J, Gᵀ) for this task constraint.', difficulty: 3,
  generate: (r) => ({ l: r.pick([1, 2]), th: r.pick([30, 45, 60]), c: r.pick([-1, 0.5, 1, 2]) }),
  scene: ({ l, th, c }) => {
    const pin = addP(YO, mulP(u(th), l * YS)), railX = -1.6;
    return scene2([-7.6, -1.9, 3.6, 3.7],
      // the partials panel: x = ∂h/∂θ, y = −∂h/∂x
      ...[0, 0.5, 1, 1.5, 2].map((x) => seg([x, -1.4], [x, 2.4], 'fixed', x === 0 ? 1.6 : 0.6)),
      ...[-1, -0.5, 0, 0.5, 1, 1.5, 2].map((y) => seg([0, y], [2.4, y], 'fixed', y === 0 ? 1.6 : 0.6)),
      ...[1, 2].map((x) => txt([x, -0.25], n(x), 'fixed', 12)), ...[-1, 1, 2].map((y) => txt([-0.25, y], n(y), 'fixed', 12)),
      txt([2.9, 0.25], '∂h/∂θ', 'fixed', 15), txt([0.7, 2.75], '−∂h/∂x', 'fixed', 15),
      // the yoke: crank, pin, slotted carriage on a vertical rail
      seg([railX, -1.6], [railX, 3.2], 'fixed', 5),
      poly(rectPts(4.6, 0.32, [(YO[0] - 1.0 + railX) / 2, pin[1]]), 'fixed', false, 2),
      poly(rectPts(0.5, 0.7, [railX, pin[1]]), 'given', true, 2),
      poly([YO, addP(YO, [-0.3, -0.5]), addP(YO, [0.3, -0.5])], 'fixed', true, 1.5),
      armEl([YO, pin], 'given', 8), pt(YO, 'given'), pt(pin, 'given', undefined, 7),
      arcE(YO, 0.55, 0, th, 'given'), txt(addP(YO, [0.95, -0.3]), `θ = ${th}°`, 'given', 14),
      arr([railX + 0.55, pin[1] - 0.5 * Math.sign(c)], [railX + 0.55, pin[1] + 0.5 * Math.sign(c)], 'accent', 'x'),
      txt([-4.2, 3.25], `h = ${n(l)} sin θ ${c > 0 ? '−' : '+'} ${Math.abs(c) === 1 ? '' : n(Math.abs(c))}x`, 'given', 18),
      txt([-4.2, 2.6], 'h(θ, x) = 0', 'given', 15));
  },
  widget: () => ({ k: 'point', start: [2.2, -1.2], snap: 0.05 }),
  truth: (i) => yokeSplit(i),
  tolerance: 0.1,
  reveal: (i) => {
    const t = yokeSplit(i), pin = addP(YO, mulP(u(i.th), i.l * YS));
    return [truthPoint(t, `(${n(t[0])}, ${n(t[1])})`), seg(t, [t[0], 0], 'truth', 1.5, true), seg(t, [0, t[1]], 'truth', 1.5, true),
      seg(YO, [pin[0], YO[1]], 'truth', 3), truthText([(YO[0] + pin[0]) / 2, YO[1] - 0.35], `ℓ cos θ = ${n(t[0])}`, 15),
      truthText([-4.2, -1.3], `J = ${n(t[0])}, Gᵀ = ${n(t[1])}`, 17)];
  },
  hints: (i) => {
    const t = yokeSplit(i), pin = addP(YO, mulP(u(i.th), i.l * YS));
    return [
      [box([-4.2, 3.25], 4.4, 0.6)],
      [note([-4.2, -0.9], 'freeze x, wiggle θ', 15)],
      [seg(YO, [pin[0], YO[1]], 'hint', 3), note([-4.2, -1.45], 'd(sin θ) = cos θ dθ', 14)],
      [note([0.9, 3.25], `Gᵀ = −(${n(-i.c)})`, 15), bracket(Math.max(0, t[0] - 0.3), Math.min(2.4, t[0] + 0.3))],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p[1] + i.c) < 0.1 && i.c !== 0, hint: () => [note([-4.2, -1.45], 'sign flips crossing over', 14)] },
    { test: (p, i) => Math.abs(p[0] - i.l * Math.sin(i.th * D)) < 0.1 && Math.abs(Math.sin(i.th * D) - Math.cos(i.th * D)) > 0.1, hint: () => [note([-4.2, -1.45], 'differentiate, don’t copy', 14)] },
    { test: (p, i) => { const t = yokeSplit(i); return dst(p, [t[1], t[0]]) < 0.1 && dst(t, [t[1], t[0]]) > 0.1; }, hint: () => [note([-4.2, -1.45], 'θ part goes across', 14)] },
  ],
}));

// ── effective inertia along the task surface: M̃ = tᵀ(J⁻ᵀMJ⁻¹)t for a tip sliding on a wall ──
type Ias = { q1: number; q2: number; b: number };
const IAB: V2 = [3.0, 0.5]; // arm base
const iasLam = ({ q1, q2 }: Ias) => { const q = [q1 * D, q2 * D], Ji = inv(planarJacobian([1, 1], q))!; return mul(mul(transpose(Ji), twoLinkM(twoLinkDefault, q)), Ji); };
const iasVals = (i: Ias) => {
  const L = iasLam(i), t = u(i.b), Lt: V2 = [L[0]![0]! * t[0] + L[0]![1]! * t[1], L[1]![0]! * t[0] + L[1]![1]! * t[1]];
  const Li = inv(L)!, free = 1 / (t[0] * (Li[0]![0]! * t[0] + Li[0]![1]! * t[1]) + t[1] * (Li[1]![0]! * t[0] + Li[1]![1]! * t[1]));
  return { t, Lt, along: cl(dotP(t, Lt)), free: cl(free) };
};
P.push(defineProbe<Ias, number>({
  id: 'constraints.hybrid-surface-dynamics/inertia-along-surface', concept: 'constraints.hybrid-surface-dynamics', pattern: 'set-value',
  prompt: 'How heavy is the tip along the wall?', difficulty: 4,
  generate: (r) => until(r, (rr) => ({ q1: rr.pick([0, 20, 40]), q2: rr.pick([50, 70, 90, 110]), b: rr.pick([0, 45, 90, 135]) }),
    (i) => {
      const v = iasVals(i), { tip } = planarFK([1, 1], [i.q1 * D, i.q2 * D], IAB), e = addP([tip[0]!, tip[1]!], v.Lt);
      return e[0] > -0.3 && e[0] < 6.2 && e[1] > -0.7 && e[1] < 3.2 && Math.abs(v.along - v.free) > 0.08;
    }),
  scene: (i) => {
    const { points, tip } = planarFK([1, 1], [i.q1 * D, i.q2 * D], IAB), { t, Lt } = iasVals(i), T: V2 = [tip[0]!, tip[1]!];
    return scene2([-0.6, -1.0, 6.4, 3.4],
      { k: 'numberline', from: 0, to: 2, step: 0.5, role: 'fixed' },
      seg(addP(T, mulP(t, -1.6)), addP(T, mulP(t, 1.6)), 'fixed', 6),
      armEl(points.map((p) => [p[0]!, p[1]!] as V2), 'given', 9),
      arr(T, addP(T, Lt), 'accent', 'push for ẍ = 1'),
      txt([1, 2.9], 'M̃ = G J⁻ᵀM J⁻¹ Gᵀ', 'given', 16), txt([1, 2.3], 'Gᵀ = t along wall', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 2, display: 'numberline' }),
  truth: (i) => iasVals(i).along,
  tolerance: 0.06,
  reveal: (i) => {
    const { tip } = planarFK([1, 1], [i.q1 * D, i.q2 * D], IAB), T: V2 = [tip[0]!, tip[1]!], { t, Lt, along } = iasVals(i), foot = addP(T, mulP(t, along));
    return [truthPoint([along, 0], n(along)), seg(addP(T, Lt), foot, 'truth', 1.5, true), { ...truthArrow(T, foot, 'M̃'), width: 4 } as El2,
      truthText([1, 1.5], 'wall takes rest', 15)];
  },
  hints: (i) => {
    const { tip } = planarFK([1, 1], [i.q1 * D, i.q2 * D], IAB), T: V2 = [tip[0]!, tip[1]!], { t, Lt, along } = iasVals(i), foot = addP(T, mulP(t, along));
    return [
      [ring(T, 0.3)],
      [note([1, 1.5], 'wall takes rest', 15)],
      [seg(addP(T, Lt), foot, 'hint', 2, true), seg(T, foot, 'hint', 4)],
      [bracket(Math.max(0, along - 0.2), Math.min(2, along + 0.2))],
    ];
  },
  misconceptions: [
    { test: (x, i) => Math.abs(x - iasVals(i).free) < 0.06, hint: () => [note([1, 0.9], 'the wall carries the rest', 15)] },
    { test: (x, i) => { const v = iasVals(i); return Math.abs(x - lenP(v.Lt)) < 0.06 && Math.abs(lenP(v.Lt) - v.along) > 0.1; }, hint: () => [note([1, 0.9], 'only the part along it', 15)] },
  ],
}));

// ═════════════ 20. too many or too few finger joints ═════════════
type Ct = 'free' | 'fric' | 'weld';
const CT_M: Record<Ct, number> = { free: 1, fric: 2, weld: 3 };
const CT_LABEL: Record<Ct, string> = { free: 'no friction', fric: 'with friction', weld: 'welded' };
// Internal motions = joint motions the contact lets through: the null space of the contact rows. Rows: the tip's
// normal speed (no friction), the tip's x, y speed (friction), and also the last link's turn rate (welded).
const IM_BASE: V2 = [-3.6, -2.6], IM_TIP: V2 = [1.0, 0.3];
type IM = { ct: Ct; nj: number };
const imChain = ({ nj }: IM) => {
  const pts = chainPts(IM_BASE, IM_TIP, nj, 0.6), L: number[] = [], q: number[] = [];
  let prev = 0;
  for (let k = 0; k < nj; k++) { const d = subP(pts[k + 1]!, pts[k]!), a = Math.atan2(d[1], d[0]); L.push(lenP(d)); q.push(a - prev); prev = a; }
  return { pts, L, q };
};
const imRows = (ct: Ct, L: readonly number[], q: readonly number[]): number[][] => {
  const J = planarJacobian(L, q);
  return ct === 'free' ? [J[0]!] : ct === 'fric' ? [J[0]!, J[1]!] : [J[0]!, J[1]!, q.map(() => 1)];
};
const imErr = (ct: Ct, L: readonly number[], q: readonly number[], q0: readonly number[]): number[] => {
  const t = planarFK(L, q, IM_BASE).tip, e = [t[0]! - IM_TIP[0], t[1]! - IM_TIP[1], q.reduce((a, b) => a + b, 0) - q0.reduce((a, b) => a + b, 0)];
  return ct === 'free' ? [e[0]!] : ct === 'fric' ? [e[0]!, e[1]!] : e;
};
/** Is a pose clear of the held box (no joint inside it) and inside the view? */
const imClear = (pts: readonly V2[]) => pts.every((p, k) => (k === pts.length - 1 || p[0] < IM_TIP[0] - 0.05 || p[1] < -0.9 || p[1] > 1.5) && Math.abs(p[0]) < 4.8 && p[1] > -3.1 && p[1] < 2.0);
/** One ghost pose per spare joint k (k = 0 … nj − m − 1): turn joint k, let the last m joints keep the contact
 *  (a basis of the null space of the contact rows), then pull the pose back exactly onto the constraint. */
const imGhosts = (i: IM): V2[][] => {
  const { L, q } = imChain(i), m = CT_M[i.ct], last = Array.from({ length: m }, (_, j) => i.nj - m + j);
  const sub = (A: number[][]) => A.map((row) => last.map((j) => row[j]!));
  return Array.from({ length: Math.max(0, i.nj - m) }, (_, k) => {
    const A = imRows(i.ct, L, q), x = mulV(inv(sub(A))!, A.map((row) => -row[k]!));
    const v = q.map((_, j) => (j === k ? 1 : last.includes(j) ? x[last.indexOf(j)]! : 0));
    // walk out in small steps, re-solving the last m joints each time, so the pose stays on the constraint
    const pose = (step: number): V2[] | null => {
      let qq = [...q];
      for (let w = 1; w <= 10; w++) {
        qq = qq.map((a, j) => a + (step / 10) * v[j]!);
        for (let it = 0; it < 20; it++) {
          const Si = inv(sub(imRows(i.ct, L, qq)));
          if (!Si) return null;
          const d = mulV(Si, imErr(i.ct, L, qq, q));
          qq = qq.map((a, j) => (last.includes(j) ? a - d[last.indexOf(j)]! : a));
        }
      }
      return Math.max(...imErr(i.ct, L, qq, q).map(Math.abs)) < 1e-6 ? planarFK(L, qq, IM_BASE).points as V2[] : null;
    };
    // grow the turn of joint k (either way) until some joint has moved ~0.8, staying feasible and clear of the box
    const o = planarFK(L, q, IM_BASE).points as V2[], moved = (g: V2[]) => Math.max(...g.map((p, j) => dst(p, o[j]!)));
    const grow = (sg: number) => {
      let best: V2[] | null = null;
      for (let st = 0.1; st <= 1.21; st += 0.1) { const g = pose(sg * st); if (!g || !imClear(g)) break; best = g; if (moved(g) >= 0.8) break; }
      return best;
    };
    const a = grow(1), b = grow(-1);
    return (a && b ? (moved(a) >= moved(b) ? a : b) : a ?? b) ?? o;
  });
};
const imCount = (i: IM) => { const { L, q } = imChain(i); return i.nj - rank(imRows(i.ct, L, q)); };
P.push(defineProbe<IM, number>({
  id: 'constraints.dof-mismatch/internal-motion-count', concept: 'constraints.dof-mismatch', pattern: 'count',
  prompt: 'How many internal finger motions?', difficulty: 2,
  generate: (r) => until(r, (rr) => ({ ct: rr.pick(['free', 'fric', 'weld'] as const), nj: rr.int(2, 5) }), ({ ct, nj }) => nj > CT_M[ct] && nj - CT_M[ct] <= 3),
  scene: ({ ct, nj }) => {
    const tip = IM_TIP;
    return scene2(V5,
      poly(rectPts(2, 2.4, [2.0, 0.3]), 'given', true, 2),
      armEl(chainPts(IM_BASE, tip, nj, 0.6), 'given', 10),
      ct === 'fric' && coneA(tip, [1, 0], 30, 1.2),
      ct === 'free' && arr(tip, [2.1, 0.3], 'accent', undefined, 3),
      ct === 'weld' && poly(rectPts(0.4, 0.8, [1.0, 0.3]), 'accent', true, 2),
      txt([2.0, 2.0], CT_LABEL[ct], 'given', 16), txt([-3.4, 2.4], 'planar finger', 'given', 16), txt([-3.4, 1.8], `${nj} joints`, 'fixed', 15));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: imCount,
  reveal: (i) => [
    ...imGhosts(i).flatMap((g, k): El2[] => {
      const o = imChain(i).pts, j = g.reduce((b, p, jj) => (dst(p, o[jj]!) > dst(g[b]!, o[b]!) ? jj : b), 0);
      return [{ k: 'arm', pts: g, role: 'truth', width: 5, dash: true, base: false }, truthText(addP(g[j]!, mulP(unitP(subP(g[j]!, o[j]!)), 0.35)), String(k + 1), 17)];
    }),
    truthText([-3.4, 1.1], `${i.nj} − ${CT_M[i.ct]} = ${imCount(i)}`, 22),
  ],
  hints: (i) => [
    [ring(IM_TIP, 0.5)],
    [note([3.4, -1.4], 'joints minus constraints', 15)],
    [note([3.4, -2.0], `contact fixes ${CT_M[i.ct]}`, 15), { k: 'arm', pts: imGhosts(i)[0]!, role: 'hint', width: 5, dash: true, base: false }],
    [note([3.4, -2.6], 'spare joint: 1 motion', 15)],
  ],
  misconceptions: [
    { test: (p, { nj }) => p === nj, hint: () => [note([0, -2.9], 'the contact pins some', 15)] },
    { test: (p, { ct }) => p === CT_M[ct], hint: () => [note([0, -2.9], 'count the spare joints', 15)] },
  ],
}));

// The box face is tilted 25–35° off the lever's normal, so tracing the face is not the answer: the line is set by
// the one-joint lever (tip velocity ⟂ lever), whatever the object's shape.
type Lever = { beta: number; piv: V2; tilt: number };
const LL = 2.4;
const leverTip = ({ beta, piv }: Lever): V2 => addP(piv, mulP(u(beta), LL));
P.push(defineProbe<Lever, V2>({
  id: 'constraints.dof-mismatch/only-tip-line', concept: 'constraints.dof-mismatch', pattern: 'place-point',
  prompt: 'Aim the only line the fingertip can move.', difficulty: 2,
  generate: (r) => { const beta = r.pick([25, 35, 60, 70, 110, 120, 145, 155]); return { beta, piv: [beta < 90 ? -2.2 : 2.2, -2.2], tilt: r.pick([-35, -25, 25, 35]) }; },
  scene: (i) => {
    const C = leverTip(i), nIn = u(i.beta + i.tilt);
    return scene2(V5,
      { k: 'body', pose: { t: (i.beta - 90 + i.tilt) * D, x: C[0] + nIn[0] * 0.8, y: C[1] + nIn[1] * 0.8 }, shape: rectPts(2.2, 1.6), role: 'given' },
      armEl([i.piv, C], 'given', 10), coneA(C, nIn, 30, 0.9),
      txt([-3.4, 2.6], '1 joint', 'given', 16), txt([3.2, 2.6], 'point + friction', 'given', 16));
  },
  widget: (i) => ({ k: 'point', start: addP(leverTip(i), mulP(u(i.beta + 45), 1.5)), snap: 0.1, through: leverTip(i) }),
  truth: (i) => clP(addP(leverTip(i), mulP(perpP(u(i.beta)), 1.5))),
  judge: (p, i) => {
    const d = subP(p, leverTip(i));
    if (lenP(d) < 0.3) return { ok: false, err: 90 };
    const e = lineAng(d, perpP(u(i.beta)));
    return { ok: e <= 10, err: e };
  },
  reveal: (i) => { const C = leverTip(i), t = perpP(u(i.beta)); return [seg(addP(C, mulP(t, -2)), addP(C, mulP(t, 2)), 'truth', 3), truthText(addP(C, mulP(t, 2.3)), '⟂ lever', 16)]; },
  hints: (i) => {
    const C = leverTip(i);
    return [
      [ring(i.piv, 0.5)],
      [note([0, -2.7], 'tip swings round', 15)],
      [arcE(i.piv, LL, i.beta - 25, i.beta + 25, 'hint')],
      [seg(i.piv, addP(i.piv, mulP(u(i.beta), LL + 1.4)), 'hint', 2, true), note(addP(C, mulP(u(i.beta), 1.7)), 'not along it', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lenP(subP(p, leverTip(i))) > 0.3 && lineAng(subP(p, leverTip(i)), u(i.beta)) < 20, hint: () => [note([0, 2.9], 'the lever cannot stretch', 15)] },
    { test: (p, i) => lenP(subP(p, leverTip(i))) > 0.3 && lineAng(subP(p, leverTip(i)), u(i.beta - 90 + i.tilt)) < 10, hint: () => [note([0, 2.9], 'the lever sets the line', 15)] },
  ],
}));

// Each finger's J_h block is (contact rows) × (its joints). Spare joints (nullity > 0) give internal motions;
// rank below the number of contact rows means the finger cannot follow every contact motion. Both can happen at once.
type CfC = 1 | 2 | 3;
type CF = { nj: [number, number]; c: [CfC, CfC] };
type CfCat = 'spare' | 'short' | 'both' | 'neither';
const CF_CARD: Record<CfCat, string> = { spare: 'spare motions', short: 'cannot follow', both: 'both', neither: 'neither' };
const CF_ORDER: CfCat[] = ['spare', 'short', 'both', 'neither'];
const CF_CONTACT: Record<CfC, string> = { 1: 'smooth', 2: 'friction', 3: 'welded' };
const CF_OC: V2 = [0, 0.6], CF_R = 0.9;
const cfFinger = (i: number, nj: number): V2[] => {
  const s = i === 0 ? -1 : 1;
  return chainPts([3.0 * s, -2.6], addP(CF_OC, [s * CF_R, 0]), nj, s * 0.5);
};
function cfBlock(i: number, nj: number, c: CfC): number[][] {
  const pts = cfFinger(i, nj), T = pts[nj]!, nrm = unitP(subP(CF_OC, T)), tan = perpP(nrm);
  const cols = pts.slice(0, nj).map((P) => { const d = subP(T, P); return [-d[1], d[0], 1]; });
  const B = [[nrm[0], nrm[1], 0], [tan[0], tan[1], 0], [0, 0, 1]].slice(0, c);
  return B.map((b) => cols.map((col) => b[0]! * col[0]! + b[1]! * col[1]! + b[2]! * col[2]!));
}
const cfInfo = ({ nj, c }: CF) => {
  const ranks = [0, 1].map((i) => rank(cfBlock(i, nj[i]!, c[i]!), 1e-6));
  const spare = ranks.some((r, i) => nj[i]! > r), short = ranks.some((r, i) => c[i]! > r);
  const cat: CfCat = spare && short ? 'both' : spare ? 'spare' : short ? 'short' : 'neither';
  return { ranks, cat };
};
P.push(defineProbe<CF, number>({
  id: 'constraints.dof-mismatch/classify-fingers', concept: 'constraints.dof-mismatch', pattern: 'pick-picture',
  prompt: 'What goes wrong with this hand?', difficulty: 3,
  generate: (r) => {
    const want = r() < 0.15 ? 'neither' : r.pick(['spare', 'short', 'both'] as CfCat[]);
    return until(r, (rr): CF => ({ nj: [rr.int(1, 4), rr.int(1, 4)], c: [rr.pick([1, 2, 3] as CfC[]), rr.pick([1, 2, 3] as CfC[])] }),
      (x) => { const { ranks, cat } = cfInfo(x); return cat === want && ranks.every((rk, i) => rk === Math.min(x.nj[i]!, x.c[i]!)); }, 400);
  },
  scene: ({ nj, c }) => {
    const els: El2[] = [circ(CF_OC, CF_R, 'given', true)];
    [0, 1].forEach((i) => {
      const pts = cfFinger(i, nj[i]!), T = pts[nj[i]!]!, s = i === 0 ? -1 : 1, nIn = unitP(subP(CF_OC, T));
      els.push(armEl(pts, 'fixed', 9));
      if (c[i] === 2) els.push(coneA(T, nIn, 25, 0.7));
      if (c[i] === 3) els.push(poly(rectPts(0.3, 0.3, T), 'accent', true, 2));
      if (c[i] === 1) els.push(pt(T, 'accent'));
      els.push(txt([s * 3.6, 2.2], `${nj[i]} ${nj[i] === 1 ? 'joint' : 'joints'}`, 'given', 17), txt([s * 3.6, 1.6], CF_CONTACT[c[i]!], 'accent', 16));
    });
    return scene2(V5, ...els);
  },
  widget: () => ({ k: 'choice', options: CF_ORDER.map((k) => textCard(CF_CARD[k], 20)) }),
  truth: (i) => CF_ORDER.indexOf(cfInfo(i).cat),
  reveal: (i) => {
    const { ranks } = cfInfo(i);
    return [0, 1].flatMap((k) => {
      const s = k === 0 ? -1 : 1, sp = i.nj[k]! - ranks[k]!, sh = i.c[k]! - ranks[k]!;
      return [truthText([s * 3.6, 0.9], sp > 0 ? `${sp} spare` : sh > 0 ? `${sh} short` : 'exact', 17)];
    });
  },
  hints: ({ nj, c }) => [
    [0, 1].flatMap((k): El2[] => {
      const x = (k === 0 ? -1 : 1) * 4.4;
      return [poly([[x - 0.45, -2.6], [x - 0.15, -2.6], [x - 0.15, -2.6 + 0.4 * nj[k]!], [x - 0.45, -2.6 + 0.4 * nj[k]!]], 'hint', true, 2),
        poly([[x + 0.15, -2.6], [x + 0.45, -2.6], [x + 0.45, -2.6 + 0.4 * c[k]!], [x + 0.15, -2.6 + 0.4 * c[k]!]], 'hint', false, 2.5),
        note([x, -0.9], 'joints | rows', 13)];
    }),
    [note([0, 2.7], 'joints > rows: spare', 15)],
    [note([0, 2.15], 'rows > joints: stuck', 15)],
    [0, 1].map((k) => note([(k === 0 ? -1 : 1) * 1.9, -0.6], nj[k]! > c[k]! ? 'spare' : nj[k]! < c[k]! ? 'short' : 'exact', 15)),
  ],
  misconceptions: [
    { test: (p, i) => { const t = cfInfo(i).cat; return t === 'both' && (CF_ORDER[p] === 'spare' || CF_ORDER[p] === 'short'); }, hint: () => [note([0, -2.3], 'check the other finger', 15)] },
    { test: (p, i) => { const t = cfInfo(i).cat; return (t === 'spare' && CF_ORDER[p] === 'short') || (t === 'short' && CF_ORDER[p] === 'spare'); }, hint: () => [note([0, -2.3], 'joints vs rows flipped', 15)] },
    { test: (p, i) => cfInfo(i).cat !== 'neither' && CF_ORDER[p] === 'neither', hint: () => [note([0, -2.3], 'compare joints and rows', 15)] },
    { test: (p, i) => cfInfo(i).cat === 'neither' && CF_ORDER[p] !== 'neither', hint: () => [note([0, -2.3], 'each finger matches', 15)] },
  ],
}));

// ═════════════ 21. kinematic vs actuator redundancy ═════════════
type SC = 'soft' | 'pcwf' | 'free';
const SC_M: Record<SC, number> = { soft: 4, pcwf: 3, free: 1 };
const SC_LABEL: Record<SC, string> = { soft: 'soft finger', pcwf: 'point + friction', free: 'no friction' };
type HR = { fs: { n: number; c: SC }[] };
P.push(defineProbe<HR, number>({
  id: 'constraints.kinematic-vs-actuator-redundancy/hand-redundancy', concept: 'constraints.kinematic-vs-actuator-redundancy', pattern: 'count',
  prompt: 'How many redundant finger motions?', difficulty: 2,
  generate: (r) => until(r, (rr) => ({ fs: Array.from({ length: rr.int(1, 2) }, () => ({ n: rr.int(3, 6), c: rr.pick(['soft', 'pcwf', 'soft', 'free'] as const) })) }),
    ({ fs }) => fs.every((f) => f.n >= SC_M[f.c]) && fs.reduce((s, f) => s + f.n - SC_M[f.c], 0) >= 1 && fs.reduce((s, f) => s + f.n - SC_M[f.c], 0) <= 8),
  scene: ({ fs }) => {
    const els: El2[] = [circ([0, 0.6], 1.1, 'given', true), txt([0, 2.6], 'spatial fingers', 'given', 16)];
    fs.forEach((f, i) => {
      const s = i === 0 ? -1 : 1, tip: V2 = [s * 1.1, 0.6];
      els.push(armEl(chainPts([s * 3.8, -2.7], tip, f.n, s * 0.5), 'given', 9), txt([s * 3.4, 1.9], SC_LABEL[f.c], 'accent', 15), txt([s * 3.4, 1.3], `${f.n} joints`, 'fixed', 15));
      if (f.c !== 'free') els.push(coneA(tip, [-s, 0], 30, 0.8));
      if (f.c === 'soft') els.push(...spin(addP(tip, [-s * 0.5, 0]), 1, 'accent', undefined, 0.25));
    });
    return scene2(V5, ...els);
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ fs }) => fs.reduce((s, f) => s + f.n - SC_M[f.c], 0),
  reveal: ({ fs }) => [truthText([0, -2.4], fs.map((f) => `${f.n} − ${SC_M[f.c]}`).join(' + '), 20)],
  hints: ({ fs }) => [
    [ring([-1.1, 0.6], 0.5)],
    [note([0, -0.9], 'joints minus constraints', 15)],
    [note([0, -1.5], 'soft 4 · friction 3 · none 1', 14)],
    [note([0, -2.0], `finger 1: ${fs[0]!.n} − ${SC_M[fs[0]!.c]}`, 15)],
  ],
  misconceptions: [
    { test: (p, { fs }) => p === fs.reduce((s, f) => s + f.n, 0), hint: () => [note([0, -2.9], 'contacts pin some motions', 15)] },
    { test: (p, { fs }) => p === fs.reduce((s, f) => s + SC_M[f.c], 0), hint: () => [note([0, -2.9], 'count the spare joints', 15)] },
  ],
}));

type RK = 'squeeze' | 'press' | 'pinch' | 'elbow' | 'reshape' | 'wrist' | 'push1' | 'both' | 'carry';
const RK_FORCE: Record<RK, boolean> = { squeeze: true, press: true, pinch: true, elbow: false, reshape: false, wrist: false, push1: false, both: false, carry: false };
/** Changes that move the object: not a redundancy of either kind. */
const RK_MOVES: Record<RK, boolean> = { squeeze: false, press: false, pinch: false, elbow: false, reshape: false, wrist: false, push1: true, both: true, carry: true };
const RK_LABEL: Record<RK, string> = { squeeze: 'squeeze harder', press: 'press opposite', pinch: 'pinch tighter', elbow: 'elbow circles', reshape: 'finger reshapes', wrist: 'wrist rolls',
  push1: 'push one side', both: 'both push right', carry: 'finger carries ball' };
/** A dashed ghost of the object where it ends up, with a small arrow from the old spot. */
const rkGhost = (from: V2, to: V2, sq: boolean, size: number): El2[] => [
  sq ? { ...poly(rectPts(size, size, to), 'fixed', false, 1.5), dash: true } : circ(to, size / 2, 'fixed', false, true),
  arr(from, lerpP(from, to, 0.8), 'given', undefined, 1.5),
];
const rkEls = (k: RK): El2[] => {
  const box0 = (): El2 => poly(rectPts(1.2, 1.2, [0, 0.3]), 'given', true, 2);
  switch (k) {
    case 'squeeze': return [box0(), arr([-1.6, 0.3], [-0.6, 0.3], 'accent', undefined, 4), arr([1.6, 0.3], [0.6, 0.3], 'accent', undefined, 4)];
    case 'press': return [box0(), arr([0, 1.6], [0, 0.9], 'accent', undefined, 4), arr([0, -1.0], [0, -0.3], 'accent', undefined, 4)];
    // both arrows lie on the line through the two contacts, so they cancel with no turning
    case 'pinch': return [circ([0, 0.3], 0.5, 'given', true), arr([-1.16, 1.03], [-0.4, 0.55], 'accent', undefined, 4), arr([1.16, -0.43], [0.4, 0.05], 'accent', undefined, 4)];
    case 'push1': return [box0(), arr([-1.6, 0.3], [-0.6, 0.3], 'accent', undefined, 4), ...rkGhost([0, 0.3], [0.9, 0.3], true, 1.2)];
    case 'both': return [box0(), arr([-1.6, 0.6], [-0.6, 0.6], 'accent', undefined, 4), arr([-1.6, 0.0], [-0.6, 0.0], 'accent', undefined, 4), ...rkGhost([0, 0.3], [1.0, 0.3], true, 1.2)];
    case 'elbow': {
      // a spatial two-link arm: with shoulder and tip held, the elbow can still circle the shoulder–tip line
      const S: V2 = [-1.3, -1.0], T: V2 = [1.0, 0.6], d = unitP(subP(T, S)), pp = perpP(d), c = lerpP(S, T, 0.5), R = 0.75;
      const up = addP(c, mulP(pp, R)), down = addP(c, mulP(pp, -R));
      return [{ k: 'param', f: (t: number) => addP(c, addP(mulP(pp, R * Math.cos(t)), mulP(d, 0.22 * Math.sin(t)))), from: 0, to: 2 * PI, role: 'fixed', width: 1.5, dash: true } as El2,
        seg(S, T, 'fixed', 1, true), armEl([S, down, T], 'fixed', 6), armEl([S, up, T], 'given', 6), poly(rectPts(0.5, 0.5, [1.25, 0.6]), 'given', true, 2),
        ...curl(c, R + 0.15, 70, 130, 'accent')];
    }
    case 'reshape': {
      const a = chainPts([-1.3, -1.0], [0.9, 0.7], 3, 0.6), b = chainPts([-1.3, -1.0], [0.9, 0.7], 3, -0.4);
      return [armEl(b, 'fixed', 6), armEl(a, 'given', 6), circ([1.2, 0.8], 0.3, 'given', true)];
    }
    case 'wrist': {
      const a = chainPts([-1.3, -1.0], [0.8, 0.6], 3, 0.4), b = chainPts([-1.3, -1.0], [0.8, 0.6], 3, -0.3);
      return [armEl(b, 'fixed', 6), armEl(a, 'given', 6), circ([1.1, 0.7], 0.3, 'given', true), ...spin(a[2]!, 1, 'accent', undefined, 0.3)];
    }
    case 'carry': {
      const a = chainPts([-1.3, -1.0], [0.8, 0.6], 3, 0.4), b = chainPts([-1.3, -1.0], [0.3, 1.1], 3, 0.5);
      return [armEl(b, 'fixed', 6), armEl(a, 'given', 6), circ([1.1, 0.7], 0.3, 'given', true), ...rkGhost([1.1, 0.7], [0.55, 1.35], false, 0.6)];
    }
  }
};
P.push(defineProbe<{ ks: RK[] }, number[]>({
  id: 'constraints.kinematic-vs-actuator-redundancy/force-or-motion', concept: 'constraints.kinematic-vs-actuator-redundancy', pattern: 'pick-picture',
  prompt: 'Pick every force (not motion) redundancy.', difficulty: 2,
  generate: (r) => {
    const nf = r.int(1, 2), others = r.shuffle(['elbow', 'reshape', 'wrist', 'push1', 'both', 'carry'] as RK[]);
    // always at least one card that moves the object, so "arrows" alone never decides
    const rest = [others.find((k) => RK_MOVES[k])!, ...others.filter((k) => k !== others.find((x) => RK_MOVES[x]))].slice(0, 4 - nf);
    return { ks: r.shuffle([...r.shuffle(['squeeze', 'press', 'pinch'] as RK[]).slice(0, nf), ...rest]) };
  },
  scene: () => scene2(V5,
    txt([-2.4, 2.0], 'N(J_h)', 'given', 26), txt([-2.4, 1.1], 'finger moves,', 'given', 16), txt([-2.4, 0.5], 'object still', 'given', 16),
    txt([2.4, 2.0], 'N(G)', 'given', 26), txt([2.4, 1.1], 'forces push,', 'given', 16), txt([2.4, 0.5], 'object still', 'given', 16),
    txt([0, -0.3], 'dashed: after change', 'fixed', 14)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => card([-1.8, -1.9, 1.8, 1.7], ...rkEls(k), txt([0, -1.6], RK_LABEL[k], 'given', 15))) }),
  truth: ({ ks }) => ks.map((k, i) => (RK_FORCE[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -2.5], 'actuator: N(G)', 20),
    ...ks.map((k, i) => truthText([-3.6 + 2.4 * i, -1.6], RK_FORCE[k] ? 'force, still' : RK_MOVES[k] ? 'object moves' : 'motion, still', 14))],
  hints: () => [
    [box([2.4, 1.3], 3.4, 2.4)],
    [note([0, -1.0], 'object stays still?', 15)],
    [note([0, -1.6], 'arrows that cancel', 15)],
    [note([0, -2.2], 'squeeze ∈ N(G)', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => RK_MOVES[ks[i]!]), hint: () => [note([0, -2.8], 'the object moves: not redundant', 15)] },
    { test: (p, { ks }) => p.some((i) => !RK_FORCE[ks[i]!]), hint: () => [note([0, -2.8], 'moving joints is kinematic', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => RK_FORCE[k] && !p.includes(i)), hint: () => [note([0, -2.8], 'a squeeze is force redundancy', 15)] },
  ],
}));

// ═════════════ 22. augmented Jacobian ═════════════
type AJ = { a: number; b: number; ks: V2[] };
// J̄ = [J; K] is invertible exactly when K is not parallel to J (det = a·K₂ − b·K₁ ≠ 0); K ⟂ J is only the tidy choice.
const ajDet = (a: number, b: number, K: V2) => a * K[1] - b * K[0];
const miniPlane = (K: V2, J: V2, s = 0.45): El2[] => [
  seg([-1.6, 0], [1.6, 0], 'fixed', 1), seg([0, -1.4], [0, 1.4], 'fixed', 1),
  arr([0, 0], mulP(J, s), 'fixed', undefined, 2), arr([0, 0], mulP(K, s), 'accent', undefined, 3),
];
const ajScale = ({ a, b, ks }: AJ) => 1.25 / Math.max(Math.hypot(a, b), ...ks.map((K) => Math.hypot(K[0], K[1])));
P.push(defineProbe<AJ, number[]>({
  id: 'constraints.augmented-jacobian/pick-k', concept: 'constraints.augmented-jacobian', pattern: 'pick-picture',
  prompt: 'Pick every K making J̄ invertible.', difficulty: 2,
  generate: (r) => {
    const [a, b] = until(r, (rr) => [rr.int(-2, 2), rr.int(-2, 2)] as const, ([x, y]) => x !== 0 && y !== 0);
    const perp: V2 = [-b, a];
    const tilted = ([[1, 0], [0, 1], [a - b, a + b], [a + b, b - a]] as V2[])
      .filter((K) => ajDet(a, b, K) !== 0 && K[0] * a + K[1] * b !== 0 && Math.hypot(K[0], K[1]) <= 4.5)
      .filter((K, i, all) => all.findIndex((L) => L[0] === K[0] && L[1] === K[1]) === i);
    const good = r.shuffle([perp, ...r.shuffle(tilted).slice(0, 2)]).slice(0, r.int(1, 3));
    const par = r.shuffle([[a, b], [-a, -b], [2 * a, 2 * b], [-2 * a, -2 * b]] as V2[]).slice(0, 4 - good.length);
    return { a, b, ks: r.shuffle([...good, ...par]) };
  },
  scene: ({ a, b }) => scene2(V5,
    { k: 'grid', step: 1, role: 'fixed' },
    arr([0, 0], [a, b], 'accent', 'J', 3.5),
    txt([-3.2, 2.6], `J = [${a}, ${b}]`, 'given', 22), txt([3.2, 2.6], 'θ̇ plane', 'fixed', 15)),
  widget: (i) => ({ k: 'pick', options: i.ks.map((K) => card([-1.8, -1.9, 1.8, 1.6], ...miniPlane(K, [i.a, i.b], ajScale(i)), txt([0, -1.65], `K = [${K[0]}, ${K[1]}]`, 'given', 15))) }),
  truth: ({ a, b, ks }) => ks.flatMap((K, i) => (ajDet(a, b, K) !== 0 ? [i] : [])),
  reveal: ({ a, b }) => [truthArrow([0, 0], [-b, a], 'tidy: K ⟂ J'), truthText([-3.2, -2.4], 'any K ∦ J', 20)],
  hints: ({ a, b }) => {
    const pts: V2[] = [[0, 0], [a, b], [a - b, b + a], [-b, a]];
    return [
      [ring([a / 2, b / 2], 0.6)],
      [note([-3.2, 1.9], 'K must add new', 15)],
      [seg(mulP([a, b], -1.4), mulP([a, b], 1.4), 'hint', 2, true), note(addP(mulP([a, b], 1.25), [0.6, -0.3]), 'det 0 here', 14)],
      [poly(pts, 'hint', true, 2), note([3.2, -2.4], 'area = det', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, ks }) => p.some((i) => ajDet(a, b, ks[i]!) === 0), hint: () => [note([0, -2.8], 'parallel rows: det is 0', 15)] },
    { test: (p, { a, b, ks }) => ks.some((K, i) => ajDet(a, b, K) !== 0 && K[0] * a + K[1] * b !== 0 && !p.includes(i)), hint: () => [note([0, -2.8], 'tilted works: area ≠ 0', 15)] },
    { test: (p, { a, b, ks }) => ks.some((K, i) => K[0] * a + K[1] * b === 0 && !p.includes(i)), hint: () => [note([0, -2.8], 'perpendicular adds a new row', 15)] },
  ],
}));

type DA = { a: number; b: number; K: V2; kind: 'row' | 'perp' | 'tilted'; start: number };
const DAC: V2 = [5.6, 3.6];
const daK = ({ K }: DA): V2 => K;
P.push(defineProbe<DA, number>({
  id: 'constraints.augmented-jacobian/det-of-j-bar', concept: 'constraints.augmented-jacobian', pattern: 'set-value',
  prompt: 'How big is det [J; K]?', difficulty: 2,
  generate: (r) => until(r, (rr): DA => {
    const a = rr.int(-2, 2), b = rr.int(-2, 2), c = rr.pick([-2, -1, 1, 2]), x = rr();
    const kind = x < 0.3 ? 'row' : x < 0.65 ? 'perp' : 'tilted';
    const K: V2 = kind === 'row' ? [c * a, c * b] : kind === 'perp' ? [-c * b, c * a] : [rr.int(-2, 2), rr.int(-2, 2)];
    return { a, b, K, kind, start: rr.pick([-10, 10]) };
  }, (x) => {
    const d = x.a * x.K[1] - x.b * x.K[0];
    return (x.a !== 0 || x.b !== 0) && Math.abs(d) <= 10 && d !== x.start
      && (x.kind !== 'tilted' || (d !== 0 && x.a * x.K[0] + x.b * x.K[1] !== 0));
  }),
  scene: (i) => {
    const K = daK(i);
    return scene2([-10.8, -2.4, 10.8, 7.6],
      { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
      txt([-6, 5.6], `J = [${i.a}, ${i.b}]`, 'given', 24), txt([-6, 4.2], `K = [${K[0]}, ${K[1]}]`, 'accent', 24),
      txt([-6, 2.6], 'J̄ = [J; K]', 'given', 20),
      seg([DAC[0] - 3.2, DAC[1]], [DAC[0] + 3.2, DAC[1]], 'fixed', 1), seg([DAC[0], DAC[1] - 2.4], [DAC[0], DAC[1] + 3.0], 'fixed', 1),
      arr(DAC, addP(DAC, mulP([i.a, i.b], 0.6)), 'given', 'J'), arr(DAC, addP(DAC, mulP(K, 0.6)), 'accent', 'K'));
  },
  widget: ({ start }) => ({ k: 'value', min: -10, max: 10, step: 1, start, display: 'numberline' }),
  truth: (i) => { const K = daK(i); return i.a * K[1] - i.b * K[0]; },
  reveal: (i) => { const K = daK(i), d = i.a * K[1] - i.b * K[0]; return [truthPoint([d, 0], n(d)), truthText([0, -1.6], d === 0 ? 'parallel: singular' : 'invertible', 18)]; },
  hints: (i) => {
    const K = daK(i), J: V2 = [i.a, i.b];
    return [
      [ring(addP(DAC, mulP(K, 0.3)), 0.5)],
      [note([-6, 1.4], '|det| = area', 16)],
      [poly([DAC, addP(DAC, mulP(J, 0.6)), addP(DAC, mulP(addP(J, K), 0.6)), addP(DAC, mulP(K, 0.6))], 'hint', true, 2)],
      [note([-6, 0.7], `${i.a}·${pn(K[1])} − ${pn(i.b)}·${pn(K[0])}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind === 'row' && p !== 0, hint: () => [note([0, -2], 'parallel rows: no area', 15)] },
    { test: (p, i) => { const K = daK(i), d = i.a * K[1] - i.b * K[0]; return p !== d && p === i.a * K[0] + i.b * K[1]; }, hint: () => [note([0, -2], 'det, not dot product', 15)] },
    { test: (p, i) => { const K = daK(i), d = i.a * K[1] - i.b * K[0]; return d !== 0 && p === -d; }, hint: () => [note([0, -2], 'J row first, then K', 15)] },
  ],
}));

// vN = K θ̇ reads off the internal part of a joint motion: with K a unit vector along N(J), it is the length of θ̇'s projection on K.
type VNM = { J: V2; th: V2 };
const VN_PC: V2 = [-3.8, 3.0], VN_S = 0.72;
const vnP = (q: V2): V2 => addP(VN_PC, mulP(q, VN_S));
const vnK = (J: V2): V2 => mulP([-J[1], J[0]], 1 / Math.hypot(J[0], J[1]));
const vnVal = ({ J, th }: VNM) => { const K = vnK(J); return K[0] * th[0] + K[1] * th[1]; };
P.push(defineProbe<VNM, number>({
  id: 'constraints.augmented-jacobian/vn-of-a-motion', concept: 'constraints.augmented-jacobian', pattern: 'set-value',
  prompt: 'Set vN for this joint motion.', difficulty: 3,
  generate: (r) => until(r, (rr): VNM => ({ J: rr.pick([[1, 0], [0, 1], [3, 4], [4, 3], [-3, 4], [4, -3], [1, 1], [1, -1]] as V2[]), th: [rr.int(-2, 2), rr.int(-2, 2)] }),
    (x) => { const v = vnVal(x), w = (x.J[0] * x.th[0] + x.J[1] * x.th[1]) / Math.hypot(x.J[0], x.J[1]); return Math.abs(v) >= 0.3 && Math.abs(Math.abs(v) - Math.abs(w)) > 0.3 && Math.abs(Math.abs(v) - Math.hypot(...x.th)) > 0.2; }),
  scene: ({ J, th }) => {
    const K = vnK(J), Jd = mulP(J, 2 / Math.hypot(J[0], J[1]));
    return scene2([-7.0, -2.2, 7.0, 5.9],
      { k: 'numberline', from: -3, to: 3, step: 1, role: 'fixed' },
      ...[-2, -1, 0, 1, 2].flatMap((k) => [seg(vnP([k, -2.3]), vnP([k, 2.3]), 'fixed', k === 0 ? 1.5 : 0.5), seg(vnP([-2.3, k]), vnP([2.3, k]), 'fixed', k === 0 ? 1.5 : 0.5)]),
      txt(vnP([2.8, -0.35]), 'θ̇_1', 'fixed', 14), txt(vnP([0.45, 2.75]), 'θ̇_2', 'fixed', 14),
      arr(VN_PC, vnP(Jd), 'fixed', 'J', 2.5), arr(VN_PC, vnP(K), 'accent', 'K', 3.5), arr(VN_PC, vnP(th), 'given', 'θ̇', 3),
      txt([3.6, 5.1], `J = [${J[0]}, ${J[1]}]`, 'given', 18), txt([3.6, 4.3], `K = [${n(K[0])}, ${n(K[1])}]`, 'accent', 18),
      txt([3.6, 3.5], `θ̇ = [${th[0]}, ${th[1]}]`, 'given', 18), txt([3.6, 2.7], 'vN = K θ̇', 'given', 18));
  },
  widget: (i) => ({ k: 'value', min: -3, max: 3, step: 0.1, start: vnVal(i) > 0 ? -3 : 3, display: 'numberline' }),
  truth: (i) => vnVal(i),
  tolerance: 0.15,
  reveal: (i) => {
    const K = vnK(i.J), v = vnVal(i), kp = mulP(K, v), jp = subP(i.th, kp);
    return [truthPoint([v, 0], n(v)), truthArrow(VN_PC, vnP(jp), 'J⁺ẋ'), truthArrow(vnP(jp), vnP(i.th), 'Kᵀ vN'), truthText([3.6, 1.6], 'θ̇ = J⁺ẋ + Kᵀ vN', 17)];
  },
  hints: (i) => {
    const K = vnK(i.J), v = vnVal(i), foot = mulP(K, v);
    return [
      [ring(vnP(mulP(K, 0.5)), 0.45)],
      [seg(vnP(mulP(K, -2.8)), vnP(mulP(K, 2.8)), 'hint', 2, true), note(vnP(mulP(K, 3.1)), 'K line', 14)],
      [seg(vnP(i.th), vnP(foot), 'hint', 2, true), arr(VN_PC, vnP(foot), 'hint', undefined, 3)],
      [note([3.6, 1.6], `${n(K[0])}·${pn(i.th[0])} + ${n(K[1])}·${pn(i.th[1])}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.J[0] * i.th[0] + i.J[1] * i.th[1]) / Math.hypot(i.J[0], i.J[1])) < 0.15, hint: () => [note([0, -1.6], 'project on K, not J', 15)] },
    { test: (p, i) => Math.abs(p + vnVal(i)) < 0.15, hint: () => [note([0, -1.6], 'mind the sign of K', 15)] },
    { test: (p, i) => Math.abs(Math.abs(p) - Math.hypot(...i.th)) < 0.15, hint: () => [note([0, -1.6], 'only the K part counts', 15)] },
  ],
}));

// ═════════════ 23. redundant arm dynamics ═════════════
P.push(defineProbe<{ nj: number; p: number }, number>({
  id: 'constraints.redundant-arm-dynamics/size-of-m-tilde', concept: 'constraints.redundant-arm-dynamics', pattern: 'count',
  prompt: 'Augmented M̃ is N×N. What is N?', difficulty: 2,
  generate: (r) => until(r, (rr) => ({ nj: rr.int(3, 5), p: rr.pick([2, 3]) }), (x) => x.p < x.nj),
  scene: ({ nj, p }) => scene2(V5,
    armEl(chainPts([-3.4, -2.6], [1.6, 0.6], nj, 0.5), 'given', 10),
    p === 3 ? { k: 'frame', pose: { t: 0.4, x: 1.6, y: 0.6 }, len: 0.7, label: 'tool' } : pt([1.6, 0.6], 'accent', 'tip', 7),
    txt([3.2, 2.6], p === 3 ? 'task: x, y, φ' : 'task: x, y', 'accent', 18),
    txt([-3.2, 2.6], `${nj} joints`, 'given', 18),
    txt([3.2, -1.6], 'J̄ = [J; K]', 'given', 20), txt([3.2, -2.4], '(ẋ, vN)', 'given', 18)),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ nj }) => nj,
  reveal: ({ nj, p }) => [truthText([0, 2.6], `${p} + ${nj - p} = ${nj}`, 22)],
  hints: ({ nj, p }) => [
    [box([3.2, -2.0], 2.6, 1.6)],
    [note([0, -0.6], 'ẋ plus vN', 15)],
    [note([0, -1.2], `more than ${p}`, 15)],
    [note([0, -1.8], `vN has ${nj - p}`, 15)],
  ],
  misconceptions: [
    { test: (x, { p }) => x === p, hint: () => [note([0, -2.8], 'vN adds rows too', 15)] },
    { test: (x, { nj, p }) => x === nj - p, hint: () => [note([0, -2.8], 'add the task rows', 15)] },
  ],
}));

type VZ = { q: number[]; dir: number; dqs: number[][]; order: number[] };
const VZL = [1.25, 1.25, 1.25], VZB: V2 = [-2.2, -1.4], VZ_SW = 3; // a joint curl sweeps VZ_SW × its turn
const vzPts = (q: readonly number[], base: V2 = VZB) => planarFK(VZL, q, base).points as V2[];
/** A view around pts (margin m) widened to the card's width : height. */
const fitView = (pts: readonly V2[], m: number, aspect: number): [number, number, number, number] => {
  let x0 = Math.min(...pts.map((p) => p[0])) - m, x1 = Math.max(...pts.map((p) => p[0])) + m, y0 = Math.min(...pts.map((p) => p[1])) - m, y1 = Math.max(...pts.map((p) => p[1])) + m;
  const w = x1 - x0, h = y1 - y0;
  if (w / h < aspect) { const e = (h * aspect - w) / 2; x0 -= e; x1 += e; } else { const e = (w / aspect - h) / 2; y0 -= e; y1 += e; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
};
/** Option k: the joint motion as the arm before (faint, dashed), after (solid), a curl per turning joint and the tip arrow. */
const vzOption = ({ q, dir, dqs }: VZ, k: number): El2[] => {
  const dq = dqs[k]!, pa = vzPts(q, [0, 0]), pb = vzPts(q.map((x, j) => x + dq[j]!), [0, 0]);
  const abs = (j: number) => q.slice(0, j + 1).reduce((s, x) => s + x, 0) / D;
  return [
    { k: 'arm', pts: pa, role: 'fixed', width: 6, opacity: 0.45, dash: true }, armEl(pb, 'given', 7),
    ...dq.flatMap((w, j) => (Math.abs(w) < 0.02 ? [] : curl(pa[j]!, 0.42, abs(j), abs(j) + (w / D) * VZ_SW, 'accent'))),
    ...(k < 2 ? [arr(pa[3]!, addP(pa[3]!, mulP(u(dir), 0.8)), 'accent', undefined, 2.5)] : [pt(pa[3]!, 'accent', undefined, 5)]),
  ];
};
const vzCardView = (i: VZ) => fitView(i.dqs.flatMap((_, k) => [...vzPts(i.q, [0, 0]), ...vzPts(i.q.map((x, j) => x + i.dqs[k]![j]!), [0, 0])]).concat([addP(vzPts(i.q, [0, 0])[3]!, mulP(u(i.dir), 0.8))]), 0.4, 1.75);
P.push(defineProbe<VZ, number>({
  id: 'constraints.redundant-arm-dynamics/zero-vn-motion', concept: 'constraints.redundant-arm-dynamics', pattern: 'pick-picture',
  prompt: 'Tip moves, vN = 0: which motion?', difficulty: 3,
  generate: (r) => until(r, (rr): VZ => {
    const q = [rr.pick([60, 75, 90]) * D, -rr.pick([40, 60, 80]) * D, -rr.pick([40, 60, 80]) * D], dir = rr.int(0, 7) * 45;
    const J = planarJacobian(VZL, q), xd = [Math.cos(dir * D), Math.sin(dir * D)];
    const a = mulV(pinv(J), xd);
    const J23 = [[J[0]![1]!, J[0]![2]!], [J[1]![1]!, J[1]![2]!]], s23 = mulV(inv(J23)!, xd), b = [0, s23[0]!, s23[1]!];
    const c0 = [J[0]![1]! * J[1]![2]! - J[0]![2]! * J[1]![1]!, J[0]![2]! * J[1]![0]! - J[0]![0]! * J[1]![2]!, J[0]![0]! * J[1]![1]! - J[0]![1]! * J[1]![0]!];
    const sc = 0.5 / Math.max(...a.map(Math.abs), ...b.map(Math.abs)), scc = 0.5 / Math.max(...c0.map(Math.abs));
    return { q, dir, dqs: [a.map((x) => cl(x * sc)), b.map((x) => cl(x * sc)), c0.map((x) => cl(x * scc))], order: rr.shuffle([0, 1, 2]) };
  }, ({ dqs: [a, b] }) => Math.abs(a![0]!) >= 0.15 && Math.max(...a!.map((x, j) => Math.abs(x - b![j]!))) >= 0.25),
  scene: ({ q, dir }) => {
    const pts = vzPts(q), tip = pts[3]!;
    return scene2(V5, armEl(pts, 'given', 11), arr(tip, addP(tip, mulP(u(dir), 1.0)), 'accent', 'ẋ'),
      txt([3.2, 2.6], 'vN = 0', 'accent', 22), txt([3.2, 1.8], 'K ⟂ rows of J', 'given', 15));
  },
  widget: (i) => ({ k: 'choice', tall: true, options: i.order.map((k) => card(vzCardView(i), ...vzOption(i, k))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: (i) => [truthText([3.2, 0.8], 'θ̇ = J⁺ẋ', 22), truthText([3.2, 0.0], 'all joints share', 16)],
  hints: ({ q }) => [
    [ring([3.2, 2.6], 0.7)],
    [note([3.2, -0.8], 'no internal part', 15)],
    [note([3.2, -1.4], 'smallest joint motion', 15)],
    [note([3.2, -2.0], 'base joint too?', 15), ring(vzPts(q)[0]!, 0.5)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, 2.9], 'the tip must move', 15)] },
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0, 2.9], 'freezing a joint adds vN', 15)] },
  ],
}));

// ── a toy redundant arm: two stacked slides, x = θ₁ + θ₂, K = [−1, 1]/√2. Torques split through J̄⁻ᵀ. ──
const R2 = Math.SQRT2;
type TS = { t1: number; t2: number };
const tsSplit = ({ t1, t2 }: TS): V2 => [cl((t1 + t2) / 2), cl((t2 - t1) / R2)];
const TSR = -7.4; // left end of the rail
/** The slides: carriage (joint 1) on a rail, tool (joint 2) on the carriage. */
const slidesEls = (t1?: number, t2?: number, m?: [number, number]): El2[] => [
  seg([TSR, -1.6], [TSR + 5.6, -1.6], 'fixed', 5),
  poly(rectPts(2.6, 0.7, [TSR + 2.4, -1.1]), 'given', true, 2), txt([TSR + 2.4, -1.1], m ? `m_1 = ${m[0]}` : 'joint 1', 'given', 14),
  poly(rectPts(1.4, 0.6, [TSR + 2.9, -0.45]), 'fixed', true, 2), txt([TSR + 2.9, -0.45], m ? `m_2 = ${m[1]}` : 'joint 2', 'given', 14),
  seg([TSR + 3.6, -0.45], [TSR + 4.6, -0.45], 'given', 6), pt([TSR + 4.6, -0.45], 'given', 'tool', 6),
  ...(t1 !== undefined && t1 !== 0 ? [arr([TSR + 2.4 - 0.4 * t1, -2.2], [TSR + 2.4 + 0.4 * t1, -2.2], 'accent', `τ_1 = ${n(t1)}`)] : t1 === 0 ? [txt([TSR + 2.4, -2.2], 'τ_1 = 0', 'accent', 15)] : []),
  ...(t2 !== undefined && t2 !== 0 ? [arr([TSR + 2.9 - 0.4 * t2, 0.25], [TSR + 2.9 + 0.4 * t2, 0.25], 'accent', `τ_2 = ${n(t2)}`)] : t2 === 0 ? [txt([TSR + 2.9, 0.25], 'τ_2 = 0', 'accent', 15)] : []),
];
P.push(defineProbe<TS, V2>({
  id: 'constraints.redundant-arm-dynamics/torque-split', concept: 'constraints.redundant-arm-dynamics', pattern: 'place-point',
  prompt: 'Place the tool push F and internal f_N.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ t1: rr.int(-2, 2), t2: rr.int(-2, 2) }), (i) => i.t1 !== 0 || i.t2 !== 0),
  scene: (i) => scene2([-8, -3.2, 3.6, 3.2],
    ...[-2, -1, 0, 1, 2].map((x) => seg([x, -3], [x, 3], 'fixed', x === 0 ? 1.6 : 0.6)),
    ...[-3, -2, -1, 0, 1, 2, 3].map((y) => seg([-2.4, y], [2.4, y], 'fixed', y === 0 ? 1.6 : 0.6)),
    ...[-2, -1, 1, 2].map((x) => txt([x, -0.25], n(x), 'fixed', 12)), ...[-2, -1, 1, 2].map((y) => txt([-0.3, y], n(y), 'fixed', 12)),
    txt([2.85, 0.3], 'F', 'fixed', 16), txt([0.45, 3.0], 'f_N', 'fixed', 16),
    ...slidesEls(i.t1, i.t2),
    txt([-4.6, 2.7], 'x = θ_1 + θ_2', 'given', 17), txt([-4.6, 2.0], 'K = [−1, 1]/√2', 'given', 17), txt([-4.6, 1.3], '(F, f_N) = J̄⁻ᵀτ', 'given', 17)),
  widget: () => ({ k: 'point', start: [-2.2, 2.8], snap: 0.05 }),
  truth: (i) => tsSplit(i),
  tolerance: 0.15,
  live: (_i, p) => Math.abs(p[0]) < 0.05 ? [] : [{ k: 'arrow', from: [TSR + 4.6, -0.45], to: [TSR + 4.6 + 0.4 * p[0], -0.45], role: 'pred', width: 3, label: 'F' } as El2],
  reveal: (i) => {
    const t = tsSplit(i), c1: V2 = [0.5 * i.t1, -i.t1 / R2];
    return [truthPoint(t, `(${n(t[0])}, ${n(t[1])})`), truthArrow([0, 0], c1, 'τ_1 part'), truthArrow(c1, t, 'τ_2 part'),
      truthText([-4.6, 0.6], `F = (${pn(i.t1)} + ${pn(i.t2)})/2`, 15)];
  },
  hints: (i) => [
    [ring([TSR + 2.4, -2.2], 0.6), ring([TSR + 2.9, 0.25], 0.6)],
    [note([-4.6, 0.6], 'equal τ: tool only', 15)],
    [note([-4.6, 0.0], 'opposite τ: internal only', 15)],
    [{ k: 'arrow', from: [0, 0], to: [0.5, -1 / R2], role: 'hint', width: 2, dash: true, label: 'τ_1 = 1' } as El2,
      { k: 'arrow', from: [0, 0], to: [0.5, 1 / R2], role: 'hint', width: 2, dash: true, label: 'τ_2 = 1' } as El2],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[0] - (i.t1 + i.t2)) < 0.15 && i.t1 + i.t2 !== 0, hint: () => [note([-4.6, -2.9], 'the two joints share it', 14)] },
    { test: (p, i) => { const t = tsSplit(i); return t[1] !== 0 && dst(p, [t[0], -t[1]]) < 0.15; }, hint: () => [note([-4.6, -2.9], 'f_N follows τ_2 − τ_1', 14)] },
  ],
}));

type CT = { m1: number; m2: number };
const ctOff = ({ m1, m2 }: CT) => cl((m2 - m1) / (2 * R2));
P.push(defineProbe<CT, number>({
  id: 'constraints.redundant-arm-dynamics/coupling-term', concept: 'constraints.redundant-arm-dynamics', pattern: 'set-value',
  prompt: 'What is the off-diagonal entry of M̃?', difficulty: 4,
  generate: (r) => until(r, (rr) => ({ m1: rr.int(1, 3), m2: rr.int(1, 3) }), (i) => i.m1 !== i.m2),
  scene: (i) => scene2([-8, -2.8, 2.6, 3.4],
    ...slidesEls(undefined, undefined, [i.m1, i.m2]),
    txt([-4.6, 2.9], 'θ̇_1 = ẋ/2 − v_N/√2', 'given', 16), txt([-4.6, 2.2], 'θ̇_2 = ẋ/2 + v_N/√2', 'given', 16),
    txt([-0.2, 2.9], 'M̃ = J̄⁻ᵀMJ̄⁻¹', 'given', 16), mat([-0.2, 1.7], [['M̃_{11}', '?'], ['?', 'M̃_{22}']], 'given', 34)),
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: (i) => ctOff(i),
  tolerance: 0.04,
  reveal: (i) => [truthText([-0.2, 0.2], `M̃_{12} = ${n(ctOff(i))}`, 20), truthText([-4.6, 0.8], `(${i.m2} − ${i.m1}) / (2√2)`, 16), truthText([-0.2, -1.4], 'coupled unless m_1 = m_2', 15)],
  hints: (i) => [
    [box([-4.6, 2.55], 4.2, 1.4)],
    [note([-4.6, 1.4], 'energy: ½m_1θ̇_1² + ½m_2θ̇_2²', 13)],
    [note([-4.6, 0.8], 'cross term ẋ v_N', 15)],
    [note([-4.6, 0.2], `${i.m1}·(−1/(2√2)) + ${i.m2}·(1/(2√2))`, 13)],
  ],
  misconceptions: [
    { test: (x) => Math.abs(x) < 0.03, hint: () => [note([-0.2, -2.2], 'unequal masses couple them', 14)] },
    { test: (x, i) => Math.abs(x + ctOff(i)) < 0.04, hint: () => [note([-0.2, -2.2], 'the tool’s mass counts +', 14)] },
    { test: (x, i) => Math.abs(x - (i.m2 - i.m1) / 2) < 0.04, hint: () => [note([-0.2, -2.2], 'K has length 1', 14)] },
  ],
}));

// ═════════════ 24. orthonormal completion ═════════════
type JP = { c: number; a: number };
const jpTruth = ({ c, a }: JP): V2 => clP(mulP(u(a), 1 / c));
P.push(defineProbe<JP, V2>({
  id: 'constraints.orthonormal-completion/draw-j-plus', concept: 'constraints.orthonormal-completion', pattern: 'place-vector',
  prompt: 'Draw J⁺, the first column of J̄⁻¹.', difficulty: 3,
  // |J| ≠ 1 always, so J⁺ = Jᵀ/|J|² never coincides with the drawn Jᵀ arrow
  generate: (r) => ({ c: r.pick([0.5, 2, 1.5]), a: r.int(0, 11) * 30 }),
  scene: ({ c, a }) => {
    const J = mulP(u(a), c);
    return scene2(V5, { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      arr([0, 0], J, 'accent', 'Jᵀ', 3.5), arr([0, 0], u(a + 90), 'fixed', 'Kᵀ', 2.5),
      txt([-3.4, 2.6], `J = [${n(J[0])}, ${n(J[1])}]`, 'given', 18), txt([3.2, 2.6], 'K ⟂ J, |K| = 1', 'given', 16));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0, -2.5], snap: 0.1 }),
  truth: jpTruth,
  tolerance: 0.2,
  reveal: (i) => [truthArrow([0, 0], jpTruth(i), 'J⁺')],
  hints: ({ c, a }) => [
    [ring(mulP(u(a), c / 2), 0.5)],
    [note([-3.4, 2.0], 'along Jᵀ', 15)],
    [note([-3.4, 1.4], 'J J⁺ = 1', 16)],
    [seg(mulP(u(a), -3), mulP(u(a), 3), 'hint', 2, true), note([-3.4, 0.8], '|J⁺| = 1/|J|', 15)],
  ],
  misconceptions: [
    { test: (p, { c, a }) => c !== 1 && dst(p, mulP(u(a), c)) < 0.2, hint: () => [note([0, -2.9], 'length 1/|J|, not |J|', 15)] },
    { test: (p, { a }) => lineAng(p, u(a + 90)) < 15 && lenP(p) > 0.3, hint: () => [note([0, -2.9], 'Kᵀ is the other column', 15)] },
  ],
}));

type TK = { a: number; beta: number; start: number };
const TKC: V2 = [-0.75, 0.62];
P.push(defineProbe<TK, number>({
  id: 'constraints.orthonormal-completion/tilted-k', concept: 'constraints.orthonormal-completion', pattern: 'set-value',
  prompt: 'What is the entry K J⁺?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0, 15, 30, 45]), beta: r.pick([0, 0, 30, -30, 60, -60]), start: r.pick([-1, 1]) }),
  scene: ({ a, beta }) => scene2([-1.3, -0.45, 1.3, 1.25],
    { k: 'numberline', from: -1, to: 1, step: 0.25, role: 'fixed' },
    arr(TKC, addP(TKC, mulP(u(a), 0.42)), 'given', 'J'), arr(TKC, addP(TKC, mulP(u(a + 90 - beta), 0.42)), 'accent', 'K'),
    txt([-0.75, 1.15], '|J| = |K| = 1', 'given', 15),
    txt([0.62, 1.1], 'J̄ [J⁺, Kᵀ] =', 'given', 17), mat([0.38, 1.0], [['1', 'J Kᵀ'], ['?', '1']], 'given', 28)),
  widget: ({ start }) => ({ k: 'value', min: -1, max: 1, step: 0.05, start, display: 'numberline' }),
  truth: ({ beta }) => Math.sin(beta * D),
  tolerance: 0.06,
  reveal: ({ beta }) => [truthPoint([Math.sin(beta * D), 0], n(Math.sin(beta * D))), truthText([0, -0.3], beta === 0 ? 'still the inverse' : 'not the inverse', 16)],
  hints: ({ a, beta }) => [
    [ring(TKC, 0.12)],
    [note([0.62, 0.35], 'K J⁺ = K · J', 15)],
    [arcE(TKC, 0.22, Math.min(a, a + 90 - beta), Math.max(a, a + 90 - beta), 'hint')],
    [note([0.62, 0.2], `angle ${90 - beta}°`, 15)],
  ],
  misconceptions: [
    { test: (p, { beta }) => beta !== 0 && Math.abs(p) < 0.03, hint: () => [note([0, -0.3], 'tilted K is not ⟂ J', 15)] },
    { test: (p, { beta }) => beta !== 0 && Math.abs(p - Math.cos(beta * D)) < 0.06, hint: () => [note([0, -0.3], 'cos of the angle between', 15)] },
  ],
}));

// ═════════════ 25. internal velocity need not be integrable ═════════════
type CM = { k1: number; k2: number; order: number[] };
const contourCard = (nrm: V2, inc: V2): Scene2 => {
  const nn = unitP(nrm), d = perpP(nn);
  return card([-1.8, -1.8, 1.8, 1.8],
    ...[-2, -1, 0, 1, 2].map((i) => seg(addP(mulP(nn, i * 0.55), mulP(d, -1.7)), addP(mulP(nn, i * 0.55), mulP(d, 1.7)), 'given', 1.5)),
    arr(mulP(unitP(inc), -0.6), mulP(unitP(inc), 0.9), 'accent', 'y ↑', 3));
};
P.push(defineProbe<CM, number>({
  id: 'constraints.internal-velocity-not-coordinate/contour-map', concept: 'constraints.internal-velocity-not-coordinate', pattern: 'pick-picture',
  prompt: 'Which map shows y with ẏ = vN?', difficulty: 3,
  generate: (r) => { const [k1, k2] = until(r, (rr) => [rr.int(-2, 2), rr.int(-2, 2)] as const, ([a, b]) => a !== 0 || b !== 0); return { k1, k2, order: r.shuffle([0, 1, 2, 3]) }; },
  scene: ({ k1, k2 }) => scene2(V5, { k: 'grid', step: 1, role: 'fixed' },
    arr([0, 0], [k1, k2], 'accent', 'K', 3.5),
    txt([-3.2, 2.6], `vN = K θ̇`, 'given', 20), txt([-3.2, 1.9], `K = [${k1}, ${k2}]`, 'given', 18), txt([3.4, 2.6], '(θ_1, θ_2) plane', 'fixed', 15)),
  widget: ({ k1, k2, order }) => {
    const K: V2 = [k1, k2], opts: [V2, V2][] = [[K, K], [K, mulP(K, -1)], [perpP(K), perpP(K)], [rotP(K, 45), rotP(K, 45)]];
    return { k: 'choice', options: order.map((k) => contourCard(...opts[k]!)) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ k1, k2 }) => [truthText([3.2, -2.4], `y = ${linStr([[k1, 'θ_1'], [k2, 'θ_2']])}`, 20)],
  hints: ({ k1, k2 }) => [
    [ring([k1 / 2, k2 / 2], 0.6)],
    [note([3.2, -0.8], 'y grows along K', 15)],
    [note([3.2, -1.4], 'level lines ⟂ K', 15)],
    [seg(mulP(perpP([k1, k2]), -1.2), mulP(perpP([k1, k2]), 1.2), 'hint', 2, true), note([3.2, -2.0], 'y const here', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0, -2.9], 'y increases along K', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, -2.9], 'level lines cross K squarely', 15)] },
  ],
}));

type LI = { A: number; B: number; C: number; Dd: number; s: number };
const LIO: V2 = [-1.6, 1.4], LIW = 3.6;
P.push(defineProbe<LI, number>({
  id: 'constraints.internal-velocity-not-coordinate/loop-integral', concept: 'constraints.internal-velocity-not-coordinate', pattern: 'set-value',
  prompt: 'Net ∫ vN dt around the loop?', difficulty: 3,
  generate: (r) => until(r, (rr) => {
    const B = rr.int(-2, 2), C = rr() < 0.35 ? B : rr.int(-2, 2);
    return { A: rr.int(-1, 1), B, C, Dd: rr.int(-1, 1), s: rr.pick([1, 2]) };
  }, (x) => Math.abs((x.C - x.B) * x.s * x.s) <= 8 && (x.B !== 0 || x.C !== 0)),
  scene: ({ A, B, C, Dd, s }) => {
    const toL = (q: V2): V2 => [((q[0] - LIO[0]) / LIW) * s, ((q[1] - LIO[1]) / LIW) * s];
    const sq: V2[] = [LIO, addP(LIO, [LIW, 0]), addP(LIO, [LIW, LIW]), addP(LIO, [0, LIW])];
    return scene2([-9, -2.4, 9, 7.4],
      { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' },
      { k: 'field', f: (q: V2) => { const [x, y] = toL(q); return [A * x + B * y, C * x + Dd * y]; }, step: 0.6, region: [LIO[0] - 0.6, LIO[1] - 0.5, LIO[0] + LIW + 0.6, LIO[1] + LIW + 0.6], role: 'fixed' },
      poly(sq, 'given', false, 2.5),
      arr(lerpP(sq[0]!, sq[1]!, 0.4), lerpP(sq[0]!, sq[1]!, 0.6), 'given', undefined, 3), arr(lerpP(sq[1]!, sq[2]!, 0.4), lerpP(sq[1]!, sq[2]!, 0.6), 'given', undefined, 3),
      arr(lerpP(sq[2]!, sq[3]!, 0.4), lerpP(sq[2]!, sq[3]!, 0.6), 'given', undefined, 3), arr(lerpP(sq[3]!, sq[0]!, 0.4), lerpP(sq[3]!, sq[0]!, 0.6), 'given', undefined, 3),
      txt([LIO[0] + LIW / 2, LIO[1] - 0.55], `side ${s}`, 'given', 15), txt([LIO[0] - 0.4, LIO[1] - 0.4], '0', 'given', 14),
      txt([-6, 6.2], `K_1 = ${linStr([[A, 'θ_1'], [B, 'θ_2']])}`, 'accent', 20), txt([-6, 5.2], `K_2 = ${linStr([[C, 'θ_1'], [Dd, 'θ_2']])}`, 'accent', 20),
      txt([-6, 3.8], 'vN = K θ̇', 'given', 18), txt([6.2, 6.2], 'loop from 0', 'given', 15));
  },
  widget: ({ B, C, s }) => ({ k: 'value', min: -8, max: 8, step: 1, start: (C - B) * s * s === 8 ? -8 : 8, display: 'numberline' }),
  truth: ({ B, C, s }) => (C - B) * s * s,
  reveal: ({ B, C, s }) => [truthPoint([(C - B) * s * s, 0], n((C - B) * s * s)), truthText([0, -1.6], B === C ? 'back to 0: gradient' : 'no coordinate y', 18)],
  // edge by edge (no Green's theorem needed): only the cross terms B and C survive the round trip
  hints: ({ A, B, C, Dd, s }) => {
    const sq: V2[] = [LIO, addP(LIO, [LIW, 0]), addP(LIO, [LIW, LIW]), addP(LIO, [0, LIW])], cx = LIO[0] + LIW / 2, cy = LIO[1] + LIW / 2, s2 = s * s;
    return [
      [ring([cx, cy], 2.2)],
      [seg(sq[0]!, sq[1]!, 'hint', 5), note([cx, LIO[1] + 0.45], `A s²/2 = ${n((A * s2) / 2)}`, 14), note([6.2, 5.2], 'bottom: θ_2 = 0', 15)],
      [seg(sq[1]!, sq[2]!, 'hint', 5), seg(sq[2]!, sq[3]!, 'hint', 5), seg(sq[3]!, sq[0]!, 'hint', 5),
        note([LIO[0] + LIW + 1.5, cy], `${n(C * s2 + (Dd * s2) / 2)}`, 15), note([cx, LIO[1] + LIW + 0.45], `${n(-(A * s2) / 2 - B * s2)}`, 15), note([LIO[0] - 0.9, cy], `${n(-(Dd * s2) / 2)}`, 15)],
      [note([6.2, 4.4], 'A, D parts cancel', 15), note([6.2, 3.6], '(C − B)·s²', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { B, C }) => B !== C && p === 0, hint: () => [note([0, -2], 'K is not a gradient', 15)] },
    { test: (p, { B, C, s }) => B !== C && p === -(C - B) * s * s, hint: () => [note([0, -2], 'loop runs counter-clockwise', 15)] },
    { test: (p, { B, C, s }) => s !== 1 && B !== C && p === C - B, hint: () => [note([0, -2], 'times the loop area', 15)] },
  ],
}));

// ═════════════ 26. three-link arm: two completions ═════════════
type TL = { t1: number; t3: number; t2s: number };
const TLB: V2 = [-3.2, -1.8], TLL = 1.7;
const tlJ2 = ({ t1 }: TL): V2 => addP(TLB, mulP(u(t1), TLL));
P.push(defineProbe<TL, number>({
  id: 'constraints.three-link-redundancy/align-links', concept: 'constraints.three-link-redundancy', pattern: 'set-angle',
  prompt: 'Turn link 2 so K = (0,0,1) fails.', difficulty: 3,
  generate: (r) => { const t1 = r.pick([0, 15, 30, 45, 60]); return { t1, t3: r.pick([-30, 0, 30, 60, 90]), t2s: t1 + r.pick([60, 75, 90, -60, -75, -90]) }; },
  scene: (i) => {
    const J2 = tlJ2(i), J3 = addP(J2, mulP(u(i.t2s), TLL));
    return scene2(V5,
      armEl([TLB, J2], 'given', 11),
      poly([J2, J3, addP(J3, mulP(u(i.t3), TLL))], 'fixed', false, 8, false), { k: 'dots', pts: [J2, J3], role: 'given', size: 5 },
      txt([3.0, 2.6], 'K = (0, 0, 1)', 'accent', 20), txt([3.0, 1.9], 'absolute angles', 'given', 15),
      txt(addP(TLB, [0.2, -0.6]), 'link 1', 'given', 14));
  },
  live: (i, p) => { const J2 = tlJ2(i), J3 = addP(J2, mulP(u(p / D), TLL)); return [poly([J2, J3, addP(J3, mulP(u(i.t3), TLL))], 'pred', false, 5, false)]; },
  widget: (i) => ({ k: 'angle', center: tlJ2(i), radius: TLL, start: i.t2s * D }),
  truth: ({ t1 }) => t1 * D,
  judge: (p, { t1 }) => { const e = lineAng(u(p / D), u(t1)); return { ok: e <= 8, err: e }; },
  reveal: (i) => { const J2 = tlJ2(i); return [seg(J2, addP(J2, mulP(u(i.t1), TLL)), 'truth', 4), truthText([3.0, 0.8], 'det J̄ = 0', 20)]; },
  hints: (i) => [
    [ring(lerpP(TLB, tlJ2(i), 0.5), 0.7)],
    [note([3.0, 0.4], 'θ_3 frozen: links 1, 2', 15)],
    [seg(TLB, addP(TLB, mulP(u(i.t1), TLL * 2.6)), 'hint', 2, true)],
    [note([3.0, -0.3], 'det = sin(θ_2 − θ_1)', 15)],
  ],
  misconceptions: [
    { test: (p, { t1, t3 }) => lineAng(u(p / D), u(t3)) < 8 && lineAng(u(t3), u(t1)) > 10, hint: () => [note([0, 2.9], 'link 3 is the frozen one', 15)] },
    { test: (p, { t1 }) => lineAng(u(p / D), u(t1 + 90)) < 10, hint: () => [note([0, 2.9], 'square is the best case', 15)] },
  ],
}));

type CP = { t: number[]; start: number };
const cpVal = ({ t }: CP) => Math.cos((t[1]! - t[2]!) * D) + Math.cos((t[0]! - t[2]!) * D);
P.push(defineProbe<CP, number>({
  id: 'constraints.three-link-redundancy/cross-partials', concept: 'constraints.three-link-redundancy', pattern: 'set-value',
  prompt: '∂K₁/∂θ₂ − ∂K₂/∂θ₁ at this pose?', difficulty: 4,
  generate: (r) => until(r, (rr) => ({ t: [rr.int(0, 3) * 30, rr.int(-1, 4) * 30, rr.int(-2, 4) * 30], start: rr.pick([-2, 2]) }), (x) => Math.abs(cpVal(x)) >= 0.4 && Math.abs(cpVal(x) - x.start) > 0.2),
  scene: ({ t }) => {
    const pts = planarFK([0.5, 0.5, 0.5], [t[0]! * D, (t[1]! - t[0]!) * D, (t[2]! - t[1]!) * D], [-2.2, 0.9]).points as V2[];
    return scene2([-2.6, -0.9, 2.6, 2.55],
      { k: 'numberline', from: -2, to: 2, step: 0.5, role: 'fixed' },
      armEl(pts, 'given', 8),
      ...t.map((a, k) => txt(addP(pts[k]!, addP(mulP(u(a + 90), 0.22), [0.12, 0])), `θ_${k + 1} = ${a}°`, 'fixed', 13)),
      txt([1.2, 2.25], 'K_1 = sin(θ_2 − θ_3)', 'accent', 17), txt([1.2, 1.85], 'K_2 = −sin(θ_1 − θ_3)', 'accent', 17));
  },
  widget: ({ start }) => ({ k: 'value', min: -2, max: 2, step: 0.05, start, display: 'numberline' }),
  truth: cpVal,
  tolerance: 0.07,
  reveal: (i) => [truthPoint([cpVal(i), 0], n(cpVal(i))), truthText([0, -0.6], 'not 0: no gradient', 16)],
  hints: (i) => [
    [box([1.2, 2.05], 2.6, 0.85)],
    [note([1.2, 1.35], '∂/∂θ: sin → cos', 15)],
    [bracket(Math.max(-2, cpVal(i) - 0.5), Math.min(2, cpVal(i) + 0.5))],
    [note([1.2, 0.95], `cos(θ_2 − θ_3) = ${n(Math.cos((i.t[1]! - i.t[2]!) * D))}`, 14)],
  ],
  misconceptions: [
    { test: (p, { t }) => Math.abs(p - (Math.cos((t[1]! - t[2]!) * D) - Math.cos((t[0]! - t[2]!) * D))) < 0.07, hint: () => [note([0, -0.6], 'mind the minus in K_2', 15)] },
    { test: (p) => Math.abs(p) < 0.07, hint: () => [note([0, -0.6], 'it is not a gradient', 15)] },
  ],
}));

// Two completions of the 2×3 arm Jacobian (absolute angles): K = (0, 0, 1) fails when links 1 and 2 line up; the second,
// K = (sin(θ₂ − θ₃), −sin(θ₁ − θ₃), sin(θ₁ − θ₂)) (the cross product of J's rows, det J̄ = |K|²), fails only when all three do.
type WkPose = 'a12' | 'all' | 'a23' | 'a13' | 'gen';
type WK = { second: boolean; poses: { k: WkPose; t: number[] }[] };
const wkK = (second: boolean, t: readonly number[]): number[] => second
  ? [Math.sin((t[1]! - t[2]!) * D), -Math.sin((t[0]! - t[2]!) * D), Math.sin((t[0]! - t[1]!) * D)] : [0, 0, 1];
const wkDet = (second: boolean, t: readonly number[]) => {
  const J = [t.map((a) => -Math.sin(a * D)), t.map((a) => Math.cos(a * D))], K = wkK(second, t);
  const c = [J[0]![1]! * J[1]![2]! - J[0]![2]! * J[1]![1]!, J[0]![2]! * J[1]![0]! - J[0]![0]! * J[1]![2]!, J[0]![0]! * J[1]![1]! - J[0]![1]! * J[1]![0]!];
  return cl(c[0]! * K[0]! + c[1]! * K[1]! + c[2]! * K[2]!);
};
const wkPts = (t: readonly number[]): V2[] => t.reduce<V2[]>((ps, a) => [...ps, addP(ps[ps.length - 1]!, u(a))], [[0, 0]]);
const wkCard = (t: readonly number[]): Scene2 => {
  const pts = wkPts(t);
  return card(fitView(pts, 0.45, 1.3), armEl(pts, 'given', 8));
};
const WK_LINE: V2 = [0, 1.6];
const WK_EX = wkPts([20, 75, -15]).map((q) => addP(mulP(q, 1.5), [-6.5, -2.9]));
P.push(defineProbe<WK, number[]>({
  id: 'constraints.three-link-redundancy/which-k-fails', concept: 'constraints.three-link-redundancy', pattern: 'pick-picture',
  prompt: 'Pick every pose where this K completes J.', difficulty: 3,
  generate: (r) => until(r, (rr): WK => {
    const second = rr() < 0.6, ks = rr.shuffle(['a12', 'all', 'a23', 'a13', 'gen'] as WkPose[]).slice(0, 4);
    return { second, poses: ks.map((k) => {
      const t1 = rr.pick([0, 15, 30, 45, 60]), d1 = rr.sign() * rr.pick([45, 60, 75, 90]), d2 = rr.sign() * rr.pick([45, 60, 75, 90]);
      const t = k === 'a12' ? [t1, t1, t1 + d1] : k === 'all' ? [t1, t1, t1] : k === 'a23' ? [t1, t1 + d1, t1 + d1] : k === 'a13' ? [t1, t1 + d1, t1] : [t1, t1 + d1, t1 + d1 + d2];
      return { k, t };
    }) };
  }, (x) => x.poses.every(({ k, t }) => k !== 'gen' || ([[0, 1], [1, 2], [0, 2]] as const).every(([a, b]) => Math.abs(Math.sin((t[a]! - t[b]!) * D)) > 0.5))),
  scene: ({ second }) => scene2(V5,
    txt([0, 2.4], 'J̄ = [J; K]', 'given', 22),
    second ? txt(WK_LINE, 'K = (sin(θ_2 − θ_3), −sin(θ_1 − θ_3), sin(θ_1 − θ_2))', 'accent', 22) : txt(WK_LINE, 'K = (0, 0, 1)', 'accent', 26),
    txt([0, 0.6], 'absolute link angles', 'fixed', 16),
    ...WK_EX.slice(0, 3).map((q) => seg(q, addP(q, [1.2, 0]), 'fixed', 1.5, true)),
    armEl(WK_EX, 'fixed', 8),
    ...[20, 75, -15].map((a, k) => arcE(WK_EX[k]!, 0.7, Math.min(0, a), Math.max(0, a), 'fixed')),
    ...([[1.25, 0.2], [0.85, 0.65], [1.25, 0.3]] as V2[]).map((o, k) => txt(addP(WK_EX[k]!, o), `θ_${k + 1}`, 'fixed', 15))),
  widget: ({ poses }) => ({ k: 'pick', tall: true, options: poses.map(({ t }) => wkCard(t)) }),
  truth: ({ second, poses }) => poses.flatMap(({ t }, j) => (Math.abs(wkDet(second, t)) > 1e-6 ? [j] : [])),
  reveal: ({ second }) => [truthText([0, -0.4], second ? 'fails: all aligned' : 'fails: 1 ∥ 2', 20), truthText([0, -1.0], second ? 'det J̄ = |K|²' : 'det J̄ = sin(θ_2 − θ_1)', 17)],
  hints: ({ second }) => [
    [box(WK_LINE, second ? 9.6 : 3.6, 0.9)],
    [note([0, 0.0], second ? 'fails only if K = 0' : 'θ_3 frozen: links 1, 2', 15)],
    [note([0, -0.6], second ? 'all three sines 0' : 'only θ_1, θ_2 matter', 15)],
    [note([0, -1.2], second ? 'every link parallel' : 'det = sin(θ_2 − θ_1)', 15)],
  ],
  misconceptions: [
    { test: (p, { second, poses }) => second && poses.some(({ k }, j) => (k === 'a12' || k === 'a23' || k === 'a13') && !p.includes(j)), hint: () => [note([0, -2.9], 'one aligned pair: K ≠ 0', 15)] },
    { test: (p, { second, poses }) => !second && poses.some(({ k }, j) => k === 'a12' && p.includes(j)), hint: () => [note([0, -2.9], 'links 1, 2 aligned: fails', 15)] },
    { test: (p, { second, poses }) => !second && poses.some(({ k }, j) => (k === 'a23' || k === 'a13') && !p.includes(j)), hint: () => [note([0, -2.9], 'link 3 is frozen out', 15)] },
    { test: (p, { poses }) => poses.some(({ k }, j) => k === 'all' && p.includes(j)), hint: () => [note([0, -2.9], 'all aligned: always fails', 15)] },
  ],
}));

// ═════════════ 27. augmented grasp constraint ═════════════
type GB2 = { p: number; k: number };
P.push(defineProbe<GB2, number>({
  id: 'constraints.redundant-grasp-dynamics/columns-of-g-bar', concept: 'constraints.redundant-grasp-dynamics', pattern: 'count',
  prompt: 'How many columns does Ḡᵀ have?', difficulty: 2,
  generate: (r) => ({ p: r.pick([3, 6]), k: r.int(1, 3) }),
  scene: ({ p, k }) => {
    const tips: V2[] = [[-1.0, 0.3], [1.0, 0.3], [0, 1.3]];
    return scene2(V5,
      circ([0, 0.3], 1.0, 'given', true),
      ...tips.slice(0, 2).map((tp, i) => armEl(chainPts([i ? 3.4 : -3.4, -2.7], tp, 3, i ? -0.5 : 0.5), 'given', 9)),
      ...Array.from({ length: k }, (_, j) => spin(chainPts([j % 2 ? 3.4 : -3.4, -2.7], tips[j % 2]!, 3, j % 2 ? -0.5 : 0.5)[1 + Math.floor(j / 2)]!, 1, 'accent', undefined, 0.35)).flat(),
      txt([-3.2, 2.6], p === 3 ? 'planar object' : 'object in space', 'given', 16),
      txt([3.2, 2.6], `${k} internal motion${k > 1 ? 's' : ''}`, 'accent', 16),
      txt([3.2, 1.7], 'Ḡᵀ = diag(Gᵀ, I)', 'given', 18));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ p, k }) => p + k,
  reveal: ({ p, k }) => [truthText([0, -2.6], `(ẋ, vN): ${p} + ${k}`, 20)],
  hints: ({ p, k }) => [
    [box([3.2, 1.7], 3.6, 0.8)],
    [note([3.2, 0.9], 'column per input', 15)],
    [note([3.2, 0.3], `x has ${p}`, 15)],
    [note([3.2, -0.3], `vN has ${k}`, 15)],
  ],
  misconceptions: [
    { test: (x, { p }) => x === p, hint: () => [note([0, -2.9], 'vN adds columns too', 15)] },
    { test: (x, { k }) => x === k, hint: () => [note([0, -2.9], 'the object needs columns', 15)] },
  ],
}));

type Cmd = 'x' | 'xv' | 'v' | 'th';
const CMD_CARD: Record<Cmd, string> = { x: 'x only', xv: 'x and vN', v: 'vN only', th: 'θ only' };
/** A planar finger of `nj` joints from its base to a tip on the disc. */
const wtcFinger = (left: boolean, nj: number, c: V2, r: number, sc = 1): V2[] =>
  chainPts(addP(c, [left ? -2.4 * sc : 2.4 * sc, -3.0 * sc]), addP(c, [left ? -r : r, 0]), nj, left ? 0.5 : -0.5);
const cmdCard = (k: Cmd): Scene2 => {
  const c: V2 = [0, 0.25], L = wtcFinger(true, 2, c, 0.6, 0.45), R = wtcFinger(false, 2, c, 0.6, 0.45);
  const moves = k === 'x' || k === 'xv', vn = k === 'v' || k === 'xv';
  return card([-2.4, -1.5, 2.4, 1.15],
    circ(c, 0.6, 'given', true), armEl(L, 'given', 6), armEl(R, 'given', 6),
    moves && circ(addP(c, [0.45, 0.2]), 0.6, 'fixed', false, true), moves && arr(c, addP(c, [0.9, 0.4]), 'accent', 'ẋ', 2.5),
    ...(vn ? spin(L[1]!, 1, 'accent', undefined, 0.25) : []),
    ...(k === 'th' ? [...L.slice(0, -1), ...R.slice(0, -1)].flatMap((q, j) => spin(q, j % 2 ? -1 : 1, 'accent', undefined, 0.22)) : []),
    txt([0, -1.25], CMD_CARD[k], 'given', 15));
};
P.push(defineProbe<{ k: number; order: Cmd[] }, number>({
  id: 'constraints.redundant-grasp-dynamics/what-to-command', concept: 'constraints.redundant-grasp-dynamics', pattern: 'pick-picture',
  prompt: 'What must this hand’s controller command?', difficulty: 2,
  generate: (r) => ({ k: r() < 0.65 ? r.int(1, 2) : 0, order: r.shuffle(['x', 'xv', 'v', 'th'] as Cmd[]) }),
  scene: ({ k }) => scene2(V5,
    circ([0, 0.3], 1.0, 'given', true),
    armEl(wtcFinger(true, k ? 3 : 2, [0, 0.3], 1.0), 'given', 9), armEl(wtcFinger(false, k === 2 ? 3 : 2, [0, 0.3], 1.0), 'given', 9),
    txt([-3.4, 2.6], 'planar hand', 'given', 16), txt([-3.4, 2.0], 'point + friction', 'accent', 16),
    txt([3.2, 2.6], 'J̄_h θ̇ = Ḡᵀ(ẋ, vN)', 'given', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(cmdCard) }),
  truth: ({ k, order }) => order.indexOf(k ? 'xv' : 'x'),
  reveal: ({ k }) => [truthText([0, -2.6], k ? `${k} internal + object` : 'nothing internal', 18)],
  hints: ({ k }) => [
    [...wtcFinger(true, k ? 3 : 2, [0, 0.3], 1.0).slice(0, -1), ...wtcFinger(false, k === 2 ? 3 : 2, [0, 0.3], 1.0).slice(0, -1)].map((q) => ring(q, 0.3)),
    [note([3.2, 1.8], 'each tip: 2 constraints', 15)],
    [note([3.2, 1.2], 'spare = joints − 2', 15)],
    [note([3.2, 0.6], k ? `vN has ${k}` : 'vN is empty', 15)],
  ],
  misconceptions: [
    { test: (p, { k, order }) => k > 0 && order[p] === 'x', hint: () => [note([0, -2.9], 'vN drifts unless commanded', 15)] },
    { test: (p, { k, order }) => k === 0 && order[p] === 'xv', hint: () => [note([0, -2.9], 'two joints: no vN', 15)] },
    { test: (p, { order }) => order[p] === 'th' || order[p] === 'v', hint: () => [note([0, -2.9], 'the object pose matters', 15)] },
  ],
}));

// ═════════════ 28. redundant grasp statics ═════════════
// A redundant planar finger (3 joints, 2 tip constraints) has one internal motion K_h. Torque K_hᵀf_N turns the joints
// along it (the tip stays on the box), so the finger reshapes the way the torques point; f_N = 0 leaves it still.
type JS = 'plus' | 'minus' | 'still' | 'pushed';
const RSB: V2[] = chainPts([-2.6, -2.4], [0.2, 0.4], 3, 0.6);
const RS_L = [0, 1, 2].map((k) => dst(RSB[k]!, RSB[k + 1]!));
const RS_Q0 = [0, 1, 2].map((k) => { const a = angOf(subP(RSB[k + 1]!, RSB[k]!)) * D; return k === 0 ? a : a - angOf(subP(RSB[k]!, RSB[k - 1]!)) * D; });
const rsPts = (q: readonly number[]) => planarFK(RS_L, q, RSB[0]!).points as V2[];
/** Unit internal motion K_h at joint angles q (the cross product of the tip Jacobian's rows), sign-matched to `ref`. */
const rsK = (q: readonly number[], ref?: readonly number[]): number[] => {
  const J = planarJacobian(RS_L, q), k = [J[0]![1]! * J[1]![2]! - J[0]![2]! * J[1]![1]!, J[0]![2]! * J[1]![0]! - J[0]![0]! * J[1]![2]!, J[0]![0]! * J[1]![1]! - J[0]![1]! * J[1]![0]!];
  const l = Math.hypot(...k), sg = ref && k.reduce((s2, x, j) => s2 + x * ref[j]!, 0) < 0 ? -1 : 1;
  return k.map((x) => (sg * x) / l);
};
const RS_K0 = rsK(RS_Q0);
/** The finger after an internal motion of size s (radians along K_h), integrated so the tip stays put. */
const rsMoved = (s: number): V2[] => {
  let q = [...RS_Q0], k = RS_K0;
  for (let j = 0; j < 20; j++) { k = rsK(q, k); q = q.map((x, i) => x + (s / 20) * k[i]!); }
  return rsPts(q);
};
/** Curls at the joints for torques K_hᵀf (sweep ∝ each joint's share). */
const rsTorques = (f: number, sc: (p: V2) => V2, r: number, role: Role = 'accent'): El2[] =>
  RS_K0.flatMap((kj, j) => (Math.abs(kj * f) < 0.05 ? [] : curl(sc(RSB[j]!), r, 100, 100 + 55 * kj * f, role)));
const JS_CARD: Record<JS, string> = { plus: 'reshapes', minus: 'reshapes', still: 'joints still', pushed: 'box pushed' };
const RS_S = 1, rsSh = (p: V2): V2 => p, RS_VIEW: [number, number, number, number] = [-4.3, -3.35, 4.7, 1.95];
const rsBox = (sh: (p: V2) => V2, s: number): El2 => poly(rectPts(2.2 * s, 2.4 * s, sh([1.3, 0.4])), 'given', true, 2);
const jsCard = (k: JS): Scene2 => {
  const els: El2[] = [rsBox(rsSh, RS_S), seg(rsSh([-3.4, -2.6]), rsSh([3.4, -2.6]), 'fixed', 2)];
  if (k === 'plus' || k === 'minus') els.push({ k: 'arm', pts: RSB, role: 'fixed', width: 6, opacity: 0.45, dash: true }, armEl(rsMoved(k === 'plus' ? 0.9 : -0.9), 'given', 8));
  else els.push(armEl(RSB, 'given', 8));
  if (k === 'pushed') els.push(arr([2.6, 0.4], [3.9, 0.4], 'accent', undefined, 3));
  return card(RS_VIEW, ...els, txt([0, -3.0], JS_CARD[k], 'given', 15));
};
P.push(defineProbe<{ fN: number; order: JS[] }, number>({
  id: 'constraints.redundant-statics-caveat/joints-stay-still', concept: 'constraints.redundant-statics-caveat', pattern: 'pick-picture',
  prompt: 'What does the finger do next?', difficulty: 3,
  generate: (r) => ({ fN: r() < 0.6 ? r.pick([-2, -1, 1, 2]) : 0, order: r.shuffle(['plus', 'minus', 'still', 'pushed'] as JS[]) }),
  scene: ({ fN }) => scene2(V5,
    poly(rectPts(2.2, 2.4, [1.3, 0.4]), 'given', true, 2), seg([-4, -2.6], [4, -2.6], 'fixed', 2),
    armEl(RSB, 'given', 10), txt([1.3, 0.4], 'box', 'given', 16),
    txt([-2.6, 2.6], 'τ = J_{h}ᵀf_{c} + K_{h}ᵀf_{N}', 'given', 18),
    ...rsTorques(fN, (p) => p, 0.5),
    fN ? txt([3.6, 2.6], 'K_hᵀf_N', 'accent', 20) : txt([3.6, 2.6], 'f_N = 0', 'accent', 22), txt([3.6, 1.75], 'held box', 'fixed', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(jsCard) }),
  truth: ({ fN, order }) => order.indexOf(fN > 0 ? 'plus' : fN < 0 ? 'minus' : 'still'),
  reveal: ({ fN }) => [
    ...(fN ? [{ k: 'arm', pts: rsMoved(fN > 0 ? 0.9 : -0.9), role: 'truth', width: 6, opacity: 0.6 } as El2] : []),
    truthText([-2.6, 1.9], fN ? 'joints follow torques' : 'pure statics', 18)],
  hints: ({ fN }) => [
    [fN ? ring(RSB[1]!, 1.3) : ring([3.6, 2.6], 0.55)],
    [note([-2.6, 1.3], 'f_N drives vN', 15)],
    [note([-2.6, 0.7], 'box sees no f_N', 15)],
    [note([-2.6, 0.1], fN ? 'follow the curls' : 'no torque: still', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'pushed', hint: () => [note([0, -2.9], 'f_N never reaches the box', 15)] },
    { test: (p, { fN, order }) => fN !== 0 && order[p] === 'still', hint: () => [note([0, -2.9], 'f_N drives internal motion', 15)] },
    { test: (p, { fN, order }) => fN !== 0 && (order[p] === 'plus' || order[p] === 'minus'), hint: () => [note([0, -2.9], 'joints turn with torques', 15)] },
    { test: (p, { fN, order }) => fN === 0 && (order[p] === 'plus' || order[p] === 'minus'), hint: () => [note([0, -2.9], 'nothing drives vN now', 15)] },
  ],
}));

// When is τ = J_hᵀf_c exact? Only with no internal torque and no motion: a still non-redundant finger (its tip fixes every
// joint) or a still redundant one with f_N = 0. Internal motion or acceleration adds inertial torques M θ̈.
type St = 'nonred' | 'fn0' | 'fn' | 'moving' | 'accel';
const STAT: Record<St, { s: string; ok: boolean }> = {
  nonred: { s: 'non-redundant, still', ok: true }, fn0: { s: 'f_N = 0, still', ok: true },
  fn: { s: 'f_N ≠ 0', ok: false }, moving: { s: 'internal motion', ok: false }, accel: { s: 'accelerating', ok: false },
};
const NRB: V2[] = chainPts([-2.6, -2.4], [0.2, 0.4], 2, 0.6);
const statCard = (k: St): Scene2 => {
  const els: El2[] = [rsBox(rsSh, RS_S), seg([-3.4, -2.6], [3.4, -2.6], 'fixed', 2)];
  if (k === 'moving') els.push({ k: 'arm', pts: RSB, role: 'fixed', width: 6, opacity: 0.45, dash: true }, armEl(rsMoved(0.9), 'given', 8));
  else if (k === 'accel') {
    const d: V2 = [0.6, 0.4];
    els.push({ k: 'arm', pts: [RSB[0]!, ...RSB.slice(1).map((p) => addP(p, d))], role: 'fixed', width: 6, opacity: 0.45, dash: true },
      { ...rsBox((p) => addP(p, d), 1), role: 'fixed', fill: false, dash: true } as El2, arr([2.5, -0.3], [3.9, 0.5], 'accent', 'a', 3), armEl(RSB, 'given', 8));
  } else els.push(armEl(k === 'nonred' ? NRB : RSB, 'given', 8));
  if (k === 'fn' || k === 'moving') els.push(...rsTorques(2.2, rsSh, 0.55));
  return card(RS_VIEW, ...els, txt([0, -3.0], STAT[k].s, 'given', 15));
};
const ESF_F: V2 = [0, 2.5];
P.push(defineProbe<{ cards: St[] }, number[]>({
  id: 'constraints.redundant-statics-caveat/exact-static-formula', concept: 'constraints.redundant-statics-caveat', pattern: 'pick-picture',
  prompt: 'When does τ = J_{h}ᵀf_{c} give f_{c} exactly?', difficulty: 3,
  generate: (r) => ({ cards: until(r, (rr) => rr.shuffle(['nonred', 'fn0', 'fn', 'moving', 'accel'] as St[]).slice(0, 4), (c) => c.some((k) => STAT[k].ok) && c.some((k) => !STAT[k].ok)) }),
  scene: () => scene2(V5,
    txt(ESF_F, 'τ = J_{h}ᵀf_{c} + K_{h}ᵀf_{N}', 'given', 28),
    poly(rectPts(1.6, 1.8, [0.9, -0.9]), 'given', true, 2), seg([-4, -2.6], [4, -2.6], 'fixed', 2),
    armEl(chainPts([-2.6, -2.6], [0.1, -0.6], 3, 0.6), 'given', 9), txt([-3.0, 0.2], 'redundant finger', 'fixed', 16)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(statCard) }),
  truth: ({ cards }) => cards.flatMap((k, i) => (STAT[k].ok ? [i] : [])),
  reveal: () => [truthText([3.4, 0.4], 'no f_N, no motion', 18), truthText([3.4, -0.3], 'else M θ̈ adds', 16)],
  hints: () => [
    [box([0.88, ESF_F[1]], 1.1, 0.85)],
    [note([3.4, 1.2], 'f_N adds motion', 15)],
    [note([3.4, 0.6], 'motion adds forces', 15)],
    [note([3.4, -0.6], 'non-redundant: K_h empty', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => cards[i] === 'fn'), hint: () => [note([0, -2.9], 'f_N spins the joints', 15)] },
    { test: (p, { cards }) => p.some((i) => cards[i] === 'moving' || cards[i] === 'accel'), hint: () => [note([0, -2.9], 'motion spoils the statics', 15)] },
    { test: (p, { cards }) => cards.some((k, i) => STAT[k].ok && !p.includes(i)), hint: () => [note([0, -2.9], 'still and no f_N works', 15)] },
  ],
}));

// ═════════════ 29. allowed object velocities W ═════════════
type SpinC = { a1: number; a2: number; g1: number; g2: number; X: V2 };
const SCC: V2 = [0, 0.2], SCR = 1.0;
const scP = (a: number): V2 => addP(SCC, mulP(u(a), SCR));
function lineX(p1: V2, d1: V2, p2: V2, d2: V2): V2 | null {
  const den = cr2(d1, d2);
  if (Math.abs(den) < 1e-6) return null;
  const t = cr2(subP(p2, p1), d2) / den;
  return addP(p1, mulP(d1, t));
}
P.push(defineProbe<SpinC, V2>({
  id: 'constraints.allowed-object-velocities/spin-centre', concept: 'constraints.allowed-object-velocities', pattern: 'place-point',
  prompt: 'Where is the only allowed spin centre?', difficulty: 3,
  generate: (r) => until(r, (rr) => {
    const a1 = 180 + rr.pick([-30, -15, 0, 15, 30]), a2 = rr.pick([-30, -15, 0, 15, 30]);
    const g1 = a1 + rr.pick([-50, -40, -30, 30, 40, 50]), g2 = a2 + rr.pick([-50, -40, -30, 30, 40, 50]);
    const X = lineX(scP(a1), u(g1), scP(a2), u(g2)) ?? ([99, 99] as V2);
    return { a1, a2, g1, g2, X: clP(X) };
  }, ({ X, a1, a2, g1, g2 }) => Math.abs(X[0]) <= 4.4 && X[1] >= -2.8 && X[1] <= 2.8 && lineAng(u(g1), u(g2)) >= 25 && dst(X, SCC) > 0.5 && dst(X, [-4.2, -2.6]) > 1
    && dst(X, addP(scP(a1), mulP(u(g1), 1.7))) > 0.6 && dst(X, addP(scP(a2), mulP(u(g2), 1.7))) > 0.6),
  scene: ({ a1, a2, g1, g2 }) => scene2(V5,
    circ(SCC, SCR, 'given', true),
    armEl([addP(scP(a1), mulP(u(g1), 1.7)), scP(a1)], 'fixed', 9), armEl([addP(scP(a2), mulP(u(g2), 1.7)), scP(a2)], 'fixed', 9),
    coneA(scP(a1), mulP(u(a1), -1), 25, 0.6), coneA(scP(a2), mulP(u(a2), -1), 25, 0.6),
    txt([-3.4, 2.7], 'one-joint levers', 'given', 15), txt([3.2, 2.7], 'tips cannot slip', 'given', 15)),
  widget: () => ({ k: 'point', start: [-4.2, -2.6], snap: 0.1 }),
  truth: ({ X }) => X,
  tolerance: 0.3,
  reveal: ({ a1, a2, X }) => [seg(scP(a1), X, 'truth', 1.5, true), seg(scP(a2), X, 'truth', 1.5, true), truthPoint(X, 'spin centre')],
  hints: ({ a1, g1, a2, g2 }) => {
    const p1 = scP(a1), pv1 = addP(p1, mulP(u(g1), 1.7)), p2 = scP(a2);
    return [
      [ring(pv1, 0.45)],
      [nudge(p1, addP(p1, mulP(perpP(u(g1)), 0.9))), note([-3.4, 2.0], 'tip moves ⟂', 15)],
      [seg(addP(p1, mulP(u(g1), -6)), addP(p1, mulP(u(g1), 6)), 'hint', 2, true)],
      [seg(p2, addP(p2, mulP(u(g2), dst(p2, SCC) > 0 ? 1.2 : 1)), 'hint', 2, true), seg(p2, addP(p2, mulP(u(g2), -1.2)), 'hint', 2, true), note([0, -2.7], 'on both levers', 15)],
    ];
  },
  misconceptions: [
    { test: (p) => dst(p, SCC) < 0.35, hint: () => [note([0, 2.2], 'that spin breaks the levers', 15)] },
  ],
}));

type HW = { kind: 'two' | 'dep' | 'three' | 'par'; vs: V3[] };
const HW_RANK = { two: 2, dep: 2, three: 3, par: 1 };
P.push(defineProbe<HW, number>({
  id: 'constraints.allowed-object-velocities/columns-of-h', concept: 'constraints.allowed-object-velocities', pattern: 'count',
  prompt: 'W is spanned by these. Columns of H?', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['two', 'dep', 'three', 'par', 'dep'] as const);
    const w1: V3 = [r.pick([1, 1.2]), r.pick([-0.4, 0, 0.4]), 0.2], w2: V3 = [r.pick([-0.3, 0, 0.3]), r.pick([1, 1.2]), r.pick([0.3, 0.6])];
    if (kind === 'two') return { kind, vs: [w1, w2] };
    if (kind === 'par') return { kind, vs: [w1, [-w1[0] * 0.7, -w1[1] * 0.7, -w1[2] * 0.7]] };
    if (kind === 'dep') return { kind, vs: [w1, w2, [w1[0] + w2[0], w1[1] + w2[1], w1[2] + w2[2]]] };
    return { kind, vs: [w1, w2, [0.2, -0.2, 1.3]] };
  },
  scene: ({ vs }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    ...vs.flatMap((v, i): El3[] => [{ k: 'arrow3', from: [0, 0, 0], to: v, role: 'accent', width: 4 }, { k: 'text3', at: [v[0] * 1.15, v[1] * 1.15, v[2] * 1.15 + 0.12], text: `w_${i + 1}`, role: 'accent', size: 16 }]),
    { k: 'text3', at: [0, 0, 2.0], text: 'ẋ = H w', role: 'given', size: 18 },
  ], { distance: 5.5, target: [0.4, 0.4, 0.5] }),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ kind }) => HW_RANK[kind],
  reveal: ({ kind }) => [{ k: 'text3', at: [0, 0, 1.6], text: `dim W = ${HW_RANK[kind]}`, role: 'truth', size: 18 }],
  hints: ({ kind, vs }) => {
    const c = [vs[0]![1] * vs[1]![2] - vs[0]![2] * vs[1]![1], vs[0]![2] * vs[1]![0] - vs[0]![0] * vs[1]![2], vs[0]![0] * vs[1]![1] - vs[0]![1] * vs[1]![0]] as V3;
    return [
      [{ k: 'path3', pts: Array.from({ length: 33 }, (_, i): V3 => [0.35 * Math.cos((i * PI) / 16), 0.35 * Math.sin((i * PI) / 16), 0]), role: 'hint', width: 3 }],
      [note3([0, 0, 2.4], 'count independent ones')],
      [kind === 'par' ? { k: 'axis3', point: [0, 0, 0], dir: vs[0]!, length: 4, role: 'hint' } : { k: 'plane3', point: [0, 0, 0], normal: c, size: 3, role: 'hint', opacity: 0.25 }],
      [note3([vs[vs.length - 1]![0], vs[vs.length - 1]![1], vs[vs.length - 1]![2] + 0.5], kind === 'par' ? 'same line?' : kind === 'three' ? 'leaves the plane?' : kind === 'dep' ? 'in the plane?' : 'two directions')],
    ];
  },
  misconceptions: [
    { test: (p, { kind, vs }) => (kind === 'dep' || kind === 'par') && p === vs.length, hint: () => [note3([0, 0, 2.8], 'a dependent one adds nothing')] },
    { test: (p) => p === 6, hint: () => [note3([0, 0, 2.8], 'H spans only W')] },
  ],
}));
