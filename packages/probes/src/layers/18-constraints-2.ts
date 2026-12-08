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
import { twoLinkM, twoLinkDefault, planarJacobian, planarFK, inv, mul, transpose, symEig, addM, identity, scaleM, pinv, mulV, rank, nullSpace } from '@crucible/math';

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
const polyD = (pl: Poly, k: 0 | 1): Poly => pl.filter((m) => m[1 + k]! > 0).map(([c, e1, e2]) => (k === 0 ? [c * e1, e1 - 1, e2] : [c * e2, e1, e2 - 1]) as const);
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
  txt([PG - 0.2, -0.9], '∂a_1/∂r_2', 'fixed', 15), txt([1.4, PG - 0.4], '∂a_2/∂r_1', 'fixed', 15),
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
  widget: ({ rows }) => ({ k: 'pick', options: rows.map(({ A, B, C, Dd }, k) => card([-2.2, -2.6, 2.2, 2.4],
    ...rowField([0, 0.7], 1.5, ([x, y]) => [A * x + B * y, C * x + Dd * y], 0.5),
    txt([-1.95, 2.15], 'ABCD'[k]!, 'fixed', 15),
    txt([0, -1.5], `a_1 = ${linStr([[A, 'r_1'], [B, 'r_2']])}`, 'given', 15),
    txt([0, -2.2], `a_2 = ${linStr([[C, 'r_1'], [Dd, 'r_2']])}`, 'given', 15))) }),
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
      [{ k: 'param', f: (t: number) => addP(Cc, rotP(mulP(Cc, -1), (sg * t) / D)), from: -0.4, to: 1.1, role: 'hint', width: 2, dash: true }],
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
P.push(defineProbe<Dbl, number>({
  id: 'constraints.rolling-disk-forces/turn-rate-scaling', concept: 'constraints.rolling-disk-forces', pattern: 'set-value',
  prompt: 'How big is the new sideways force?', difficulty: 2,
  generate: (r) => until(r, (rr) => { const [kt, kp] = rr.pick(KK); return { F0: rr.pick([2, 3, 4]), kt, kp }; }, (x) => x.F0 * x.kt * x.kp <= 16),
  scene: ({ F0, kt, kp }) => scene2([-0.8, -2.4, 16.8, 7.4],
    { k: 'numberline', from: 0, to: 16, step: 1, role: 'fixed' },
    txt([8, 6.6], 'F_side = m ρ θ̇ φ̇', 'given', 24),
    ...rollDisk(0, 1, 1, [3.2, 3.4], 0.9, false), txt([3.2, 1.6], 'before', 'given', 16),
    ...rollDisk(0, 1, 1, [11.6, 3.4], 0.9, false), txt([11.6, 1.6], 'after', 'given', 16),
    txt([14.6, 4.7], kt === 1 ? 'θ̇ same' : `θ̇ × ${n(kt)}`, 'accent', 17),
    txt([14.6, 3.9], kp === 1 ? 'φ̇ same' : `φ̇ × ${n(kp)}`, 'accent', 17),
    { k: 'point', at: [F0, 0], role: 'accent', size: 7, label: `before ${F0}` }),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ F0, kt, kp }) => F0 * kt * kp,
  reveal: ({ F0, kt, kp }) => [truthPoint([F0 * kt * kp, 0], n(F0 * kt * kp)), truthText([8, -1.6], `${F0} × ${n(kt)} × ${n(kp)}`, 18)],
  hints: ({ F0, kt, kp }) => {
    const t = F0 * kt * kp;
    return [
      [box([8, 6.6], 6.2, 0.9)],
      [note([8, 5.6], 'multiply both changes', 16)],
      [bracket(Math.max(0, t - 2), Math.min(16, t + 2))],
      [note([8, -1.6], `${F0} × ${n(kt)} = ${n(F0 * kt)} first`, 16)],
    ];
  },
  misconceptions: [
    { test: (x, { F0, kt, kp }) => kp !== 1 && x === F0 * kt, hint: () => [note([8, -2], 'φ̇ changed too', 16)] },
    { test: (x, { F0, kt, kp }) => kt !== 1 && x === F0 * kp, hint: () => [note([8, -2], 'θ̇ changed too', 16)] },
    { test: (x, { F0, kt, kp }) => x === F0 * (kt + kp) - F0 && kt * kp !== kt + kp - 1, hint: () => [note([8, -2], 'factors multiply, not add', 16)] },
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
  misconceptions: [
    { test: (p, { D0 }) => (p[0]! + p[p.length - 1]!) / 2 > D0 * 0.45, hint: () => [note([0, 5.9], 'J singular: det M_o → 0', 15)] },
  ],
}));

// ═════════════ 5. standing assumptions on the grasp ═════════════
type Asm = 'spare' | 'slip' | 'closure';
const ASM_CARD: Record<Asm, string> = { closure: 'force closure', spare: 'J_h square', slip: 'inside cones' };
const BLK: V2 = [0, 0.3];
const LCP: V2 = [-1.3, 0.3], RCP: V2 = [1.3, 0.3];
const asmScene = (s: Asm): El2[] => {
  const els: El2[] = [poly(rectPts(2.6, 1.8, BLK), 'given', true, 2)];
  if (s === 'closure') {
    els.push(seg([-4.2, 0.3], [-1.3, 0.3], 'fixed', 9), seg([4.2, 0.3], [1.3, 0.3], 'fixed', 9),
      poly(rectPts(0.7, 0.6, [-3.6, 0.3]), 'fixed', true, 1.5), poly(rectPts(0.7, 0.6, [3.6, 0.3]), 'fixed', true, 1.5),
      arr([-2.3, 0.3], [-1.35, 0.3], 'accent', undefined, 2.5), arr([2.3, 0.3], [1.35, 0.3], 'accent', undefined, 2.5),
      arr(BLK, [0, -1.5], 'accent', 'mg'), txt([0, 2.6], 'no friction', 'given', 16), txt([-3.6, -0.5], '1 joint', 'fixed', 14), txt([3.6, -0.5], '1 joint', 'fixed', 14));
    return els;
  }
  const nl = s === 'spare' ? 3 : 2;
  els.push(armEl(chainPts([-3.6, -2.6], subP(LCP, [0.15, 0]), nl, -0.5), 'given', 9), armEl(chainPts([3.6, -2.6], addP(RCP, [0.15, 0]), 2, 0.5), 'given', 9),
    coneA(LCP, [1, 0], 30, 1.1), coneA(RCP, [-1, 0], 30, 1.1),
    txt([-3.9, 1.4], `${nl} joints`, 'fixed', 14), txt([3.9, 1.4], '2 joints', 'fixed', 14), txt([0, 2.6], 'point + friction', 'given', 16));
  if (s === 'slip') els.push(arr(LCP, addP(LCP, mulP(u(58), 1.3)), 'accent', 'f_1'), arr(RCP, addP(RCP, mulP(u(170), 1.1)), 'accent', 'f_2'));
  else els.push(arr(LCP, addP(LCP, mulP(u(12), 1.1)), 'accent', 'f_1'), arr(RCP, addP(RCP, mulP(u(170), 1.1)), 'accent', 'f_2'));
  return els;
};
P.push(defineProbe<{ s: Asm; order: Asm[] }, number>({
  id: 'constraints.hand-grasp-assumptions/which-fails', concept: 'constraints.hand-grasp-assumptions', pattern: 'pick-picture',
  prompt: 'Which standing assumption fails here?', difficulty: 2,
  generate: (r) => ({ s: r.pick(['spare', 'slip', 'closure'] as const), order: r.shuffle(['spare', 'slip', 'closure'] as Asm[]) }),
  scene: ({ s }) => scene2(V5, ...asmScene(s)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((a) => textCard(ASM_CARD[a])) }),
  truth: ({ s, order }) => order.indexOf(s),
  reveal: ({ s }) => [truthText([0, -2.7], s === 'spare' ? '3 joints > 2' : s === 'slip' ? 'f_1 outside cone' : 'nothing lifts it', 20)],
  hints: ({ s }) => s === 'spare'
    ? [[ring([-2.9, -1.2], 0.9)], [note([0, -2.3], 'count joints', 16)], [note([0, -2.8], 'contact fixes 2', 16)], [note([-3.9, 2.0], 'one too many?', 15)]]
    : s === 'slip'
      ? [[ring(LCP, 0.6)], [note([0, -2.3], 'compare f with cone', 16)], [seg(LCP, addP(LCP, mulP(u(30), 2)), 'hint', 2, true)], [note([-2.4, 2.2], 'tip would slide', 15)]]
      : [[ring([0, -1.0], 0.6)], [note([0, -2.3], 'what lifts it?', 16)], [note([0, -2.8], 'pushes are horizontal', 16)], [nudge([2.6, -1.2], [2.6, 0.2], 'needed')]],
  misconceptions: [
    { test: (p, { s, order }) => order[p] === 'spare' && s !== 'spare', hint: () => [note([0, -2.75], 'joints match the contacts', 15)] },
    { test: (p, { s, order }) => order[p] === 'slip' && s !== 'slip', hint: () => [note([0, -2.75], 'every force is inside', 15)] },
    { test: (p, { s, order }) => order[p] === 'closure' && s !== 'closure', hint: () => [note([0, -2.75], 'this grasp resists gravity', 15)] },
  ],
}));

const MUS = [0.3, 0.4, 0.5, 0.7, 1];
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
      arr(A, addP(A, mulP(u(90 - a * 0.4), 30)), 'accent', 'f', 3),
      txt([-45, 50], `μ = ${n(mu)}`, 'given', 20),
      txt([42, 50], 'object', 'given', 16));
  },
  widget: () => ({ k: 'interval', min: -60, max: 60, step: 1 }),
  truth: ({ mu }) => { const a = Math.round(Math.atan(mu) / D); return [-a, a]; },
  tolerance: 3,
  reveal: ({ mu }) => { const a = Math.round(Math.atan(mu) / D); return [{ k: 'interval', a: -a, b: a, y: 0, role: 'truth' }, truthText([0, -12], `±${a}°: inside`, 18)]; },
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
  widget: ({ r, a0 }) => ({ k: 'angle', center: WC, radius: r, start: a0 * D }),
  truth: ({ r, dx, a0 }) => a0 * D - dx / r,
  tolerance: 9 * D,
  reveal: ({ r, dx, a0 }) => [seg(WC, addP(WC, mulP(u(a0 - dx / r / D), r)), 'truth', 4), truthPoint(addP(WC, mulP(u(a0 - dx / r / D), r))), truthText([-3.2, 1.6], `δθ = ${n(-dx / r)} rad`, 18)],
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
const VARS_CARD: Record<Vars, string> = { th: 'θ only', x: 'x only', both: 'θ and x' };
const TERM_AT: Record<Term, [V2, number]> = { Tf: [[-2.3, 1.9], 2.7], To: [[0.5, 1.9], 2.6], Vf: [[2.7, 1.9], 1.5], Vo: [[4.15, 1.9], 1.4], C: [[0, 0.6], 4.6] };
P.push(defineProbe<{ term: Term; order: Vars[] }, number>({
  id: 'constraints.hand-lagrangian/which-variables', concept: 'constraints.hand-lagrangian', pattern: 'pick-picture',
  prompt: 'Which variables does the boxed piece use?', difficulty: 2,
  generate: (r) => ({ term: r() < 0.3 ? 'C' : r.pick(['Tf', 'To', 'Vf', 'Vo'] as const), order: r.shuffle(['th', 'x', 'both'] as Vars[]) }),
  scene: ({ term }) => scene2(V5,
    txt([-4.3, 1.9], 'L =', 'given', 20),
    txt([-2.3, 1.9], '½θ̇ᵀM_f(θ)θ̇', 'given', 20), txt([0.5, 1.9], '+ ½ẋᵀM_o(x)ẋ', 'given', 20),
    txt([2.7, 1.9], '− V_f(θ)', 'given', 20), txt([4.15, 1.9], '− V_o(x)', 'given', 20),
    txt([0, 0.6], 'δθ = J_h⁻¹(θ, x) Gᵀ(x) δx', 'given', 20),
    rectLine(TERM_AT[term][0], TERM_AT[term][1], 0.8, 'accent'),
    armEl(chainPts([-2.6, -2.8], [-0.75, -1.2], 2, 0.6), 'given', 10), txt([-2.9, -1.6], 'finger θ', 'given', 15),
    poly(rectPts(1.5, 1.1, [0, -1.2]), 'given', true, 2), arr([0.9, -1.2], [2.0, -1.2], 'accent', 'x')),
  widget: ({ order }) => ({ k: 'choice', options: order.map((v) => textCard(VARS_CARD[v])) }),
  truth: ({ term, order }) => order.indexOf(TERM_VARS[term]),
  reveal: ({ term }) => [truthText([2.9, -0.6], VARS_CARD[TERM_VARS[term]], 22)],
  hints: ({ term }) => {
    const [at, w] = TERM_AT[term];
    const h3: Record<Term, string> = { Tf: 'M_f depends on θ', To: 'M_o depends on x', Vf: 'finger weight', Vo: 'object weight', C: 'J_h depends on θ' };
    const h4: Record<Term, string> = { Tf: 'no x inside', To: 'no θ inside', Vf: 'no x inside', Vo: 'no θ inside', C: 'G depends on x' };
    return [[box(at, w + 0.25, 1.0)], [note([2.9, -1.6], 'θ: finger, x: object', 15)], [note([2.9, -2.2], h3[term], 15)], [note([2.9, -2.75], h4[term], 15)]];
  },
  misconceptions: [
    { test: (p, { term, order }) => term !== 'C' && order[p] === 'both', hint: () => [note([0, 2.8], 'L itself never mixes them', 15)] },
    { test: (p, { term, order }) => term === 'C' && order[p] !== 'both', hint: () => [note([0, 2.8], 'the constraint ties both', 15)] },
  ],
}));

// ═════════════ 7. hand equations from Lagrange–d'Alembert ═════════════
const CHAIN = ['τ', 'J_h⁻ᵀ', 'f_c', 'G', 'F'];
P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'constraints.hand-dalembert/torque-chain', concept: 'constraints.hand-dalembert', pattern: 'order-steps',
  prompt: 'Order the chain from τ to F.', difficulty: 2,
  generate: (r) => ({ shown: scramble(r, 5) }),
  scene: () => {
    const pts = chainPts([-3.8, -2.4], [-0.95, 0.2], 2, -0.6), tip: V2 = [-0.95, 0.2];
    return scene2(V5,
      armEl(pts, 'given', 10), ...spin(pts[0]!, 1, 'accent', 'τ', 0.45), ...spin(pts[1]!, 1, 'accent', 'τ', 0.45),
      poly(rectPts(2.2, 1.8, [0.3, 0.4]), 'given', true, 2),
      arr(tip, [0.15, 0.2], 'accent', 'f_c'), arr([1.45, 0.4], [2.7, 0.4], 'accent', 'F'),
      txt([-3.6, 1.2], 'joints', 'fixed', 15), txt([-1.0, 1.7], 'contact', 'fixed', 15), txt([2.8, 1.5], 'object', 'fixed', 15));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => CHAIN[k]!) }),
  truth: ({ shown }) => CHAIN.map((_, j) => shown.indexOf(j)),
  reveal: () => [truthText([0, -2.6], 'F = G J_h⁻ᵀ τ', 26)],
  hints: () => {
    const pts = chainPts([-3.8, -2.4], [-0.95, 0.2], 2, -0.6);
    return [
      [ring(pts[0]!, 0.6)],
      [nudge(addP(pts[1]!, [0.3, -0.2]), [-1.1, -0.1], 'joint → tip')],
      [note([2.6, -1.3], 'contacts before object', 15)],
      [note([2.6, -1.9], 'f_c = J_h⁻ᵀ τ', 17)],
    ];
  },
  misconceptions: [
    { test: (p, { shown }) => { const at = (j: number) => p.indexOf(shown.indexOf(j)); return at(3) < at(1); }, hint: () => [note([0, 2.6], 'reach the contacts first', 15)] },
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
type Sk = { a: number; x: V2; start: number };
const SKC: V2 = [5.5, 3.6];
P.push(defineProbe<Sk, number>({
  id: 'constraints.structural-properties/quadratic-zero', concept: 'constraints.structural-properties', pattern: 'set-value',
  prompt: 'What is xᵀ(M̃̇ − 2C̃)x?', difficulty: 2,
  generate: (r) => ({ a: r.sign() * r.int(1, 3), x: until(r, (rr) => [rr.int(-2, 2), rr.int(-2, 2)] as V2, (v) => v[0] !== 0 && v[1] !== 0), start: r.pick([-8, -6, 6, 8]) }),
  scene: ({ a, x }) => scene2([-10.8, -2.4, 10.8, 7.6],
    { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
    txt([-7.6, 4.6], 'M̃̇ − 2C̃ =', 'given', 20), mat([-5.6, 5.08], [[0, a], [-a, 0]], 'given', 30),
    txt([-7.6, 2.2], 'x =', 'given', 20), mat([-6.6, 2.68], [[x[0]], [x[1]]], 'given', 30),
    seg([SKC[0] - 3, SKC[1]], [SKC[0] + 3, SKC[1]], 'fixed', 1), seg([SKC[0], SKC[1] - 3], [SKC[0], SKC[1] + 3.2], 'fixed', 1),
    arr(SKC, addP(SKC, mulP(x, 0.9)), 'given', 'x')),
  widget: ({ start }) => ({ k: 'value', min: -10, max: 10, step: 1, start, display: 'numberline' }),
  truth: () => 0,
  reveal: () => [truthPoint([0, 0], '0'), truthText([0, -1.6], 'always 0', 18)],
  hints: ({ a, x }) => {
    const Sx: V2 = [a * x[1], -a * x[0]];
    return [
      [box([-4.75, 4.6], 2.1, 1.3)],
      [note([-4.6, 6.8], 'skew: Sᵀ = −S', 16)],
      [nudge(SKC, addP(SKC, mulP(Sx, 0.45)), 'Sx')],
      [note([SKC[0] + 2.2, 6.9], 'x · Sx = ?', 16), mark(SKC)],
    ];
  },
  misconceptions: [
    { test: (p, { a, x }) => p !== 0 && Math.abs(p) === Math.abs(2 * a * x[0] * x[1]), hint: () => [note([0, -2], 'the two products cancel', 15)] },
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

const GOOD_C = ['PD + gravity', 'computed torque', 'augmented PD'], BAD_C = ['τ = 0', 'constant τ'];
P.push(defineProbe<{ cards: { s: string; ok: boolean }[] }, number[]>({
  id: 'constraints.structural-properties/controllers-carry-over', concept: 'constraints.structural-properties', pattern: 'pick-picture',
  prompt: 'Pick every controller that still tracks x.', difficulty: 2,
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
  reveal: () => [truthText([0, -2.4], 'feedback carries over', 18)],
  hints: () => [
    [box([0, 0.6], 8.4, 1.0)],
    [note([0, -1.7], 'like open arms', 16)],
    [note([-3, -2.4], 'needs feedback on x', 15)],
    [note([3, -2.4], 'τ = 0: no steering', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => !cards[i]!.ok), hint: () => [note([0, 3.0], 'no feedback, no tracking', 15)] },
    { test: (p, { cards }) => cards.some((c, i) => c.ok && !p.includes(i)), hint: () => [note([0, 3.0], 'arm controllers all carry over', 15)] },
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
    const internal = r() < 0.65, three = r() < 0.4, a0 = r.int(0, 11) * 30, m = r.pick([1, 1.2, 1.4]);
    if (three) {
      const ms = internal ? [m, m, m] : r.shuffle([m, m, m - 0.6]);
      return { fs: [0, 120, 240].map((k, j) => ({ a: a0 + k, m: ms[j]! })), internal };
    }
    const m2 = internal ? m : r.pick([0.4, 0.6]);
    return { fs: [{ a: a0, m }, { a: a0 + 180, m: m2 }], internal };
  },
  scene: ({ fs }) => scene2(V5,
    circ([-1.4, 0], 1.3, 'given', true),
    ...nfForces(fs).flatMap(({ at, f }) => { const p = addP(at, [-1.4, 0]); return [...fingerTip(subP(p, mulP(unitP(f), 0.75)), unitP(f), 'fixed', 0.13, 0.55), arr(subP(p, mulP(f, 0.75)), p, 'accent', undefined, 3)]; }),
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
      arr(C, addP(C, mulP(u(a), L)), 'accent', 'λ'),
      txt([-2.6, 2.7], 'finger: τ ? J_{h}ᵀλ', 'given', 18), txt([2.6, 2.7], 'object: +Gλ', 'given', 18));
  },
  widget: ({ cy }) => ({ k: 'vector', from: [0.05, cy], start: [0.05, cy + 1.3], snap: 0.1 }),
  truth: ({ cy, a, L }) => clP(subP([0.05, cy], mulP(u(a), L))),
  tolerance: 0.25,
  reveal: ({ cy, a, L }) => [truthArrow([0.05, cy], subP([0.05, cy], mulP(u(a), L)), '−λ'), truthText([-2.6, 2.1], 'τ − J_{h}ᵀλ', 18)],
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

type PairK = 'sqH' | 'sqV' | 'sqD' | 'shift' | 'twist' | 'unequal';
const PAIR_OK: Record<PairK, boolean> = { sqH: true, sqV: true, sqD: true, shift: false, twist: false, unequal: false };
const pairForces = (k: PairK): { at: V2; f: V2 }[] => {
  switch (k) {
    case 'sqH': return [{ at: [-0.9, 0], f: [0.8, 0] }, { at: [0.9, 0], f: [-0.8, 0] }];
    case 'sqV': return [{ at: [0, 0.9], f: [0, -0.8] }, { at: [0, -0.9], f: [0, 0.8] }];
    case 'sqD': { const d = unitP([1.8, 0.8]); return [{ at: [-0.9, -0.4], f: mulP(d, 0.8) }, { at: [0.9, 0.4], f: mulP(d, -0.8) }]; }
    case 'shift': return [{ at: [-0.9, 0], f: [0.8, 0] }, { at: [0, -0.9], f: [0, 0.8] }];
    case 'twist': return [{ at: [-0.9, 0.5], f: [0.8, 0] }, { at: [0.9, -0.5], f: [-0.8, 0] }];
    case 'unequal': return [{ at: [-0.9, 0], f: [1.0, 0] }, { at: [0.9, 0], f: [-0.45, 0] }];
  }
};
const pairEls = (k: PairK, c: V2 = [0, 0], s = 1, role: Role = 'accent'): El2[] => [
  poly(rectPts(1.8 * s, 1.8 * s, c), 'given', true, 2),
  ...pairForces(k).map(({ at, f }) => { const p = addP(c, mulP(at, s)); return arr(subP(p, mulP(f, s)), p, role, undefined, 3); }),
];
P.push(defineProbe<{ ks: PairK[] }, number[]>({
  id: 'constraints.multipliers-are-contact-forces/internal-pairs', concept: 'constraints.multipliers-are-contact-forces', pattern: 'pick-picture',
  prompt: 'Which λ pairs leave the block unmoved?', difficulty: 2,
  generate: (r) => {
    const good = r.shuffle(['sqH', 'sqV', 'sqD'] as PairK[]), bad = r.shuffle(['shift', 'twist', 'unequal'] as PairK[]);
    const ng = r.int(1, 3);
    return { ks: r.shuffle([...good.slice(0, ng), ...bad.slice(0, 4 - ng)]) };
  },
  scene: () => scene2(V5, txt([0, 2.2], 'Gλ = net wrench', 'given', 26), txt([0, 0.9], 'λ: contact forces', 'accent', 18), txt([0, -0.2], 'unmoved ⇔ Gλ = 0', 'given', 20)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => card([-2, -1.8, 2, 1.8], ...pairEls(k))) }),
  truth: ({ ks }) => ks.map((k, i) => (PAIR_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.4], 'λ in N(G)', 22), truthText([0, -2.3], 'pure squeeze', 18)],
  hints: () => [
    [box([0, 2.2], 5.2, 0.9)],
    [note([-3.2, -1.2], 'forces and moments', 15)],
    [note([-3.2, -1.8], 'same line, opposite', 15)],
    [...pairEls('sqH', [3.3, -1.5], 0.6, 'hint'), note([3.3, -2.7], 'net 0', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i] === 'twist'), hint: () => [note([0, -2.9], 'offset lines make it spin', 15)] },
    { test: (p, { ks }) => p.some((i) => ks[i] === 'unequal'), hint: () => [note([0, -2.9], 'unequal pushes leave a force', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => PAIR_OK[k] && !p.includes(i)), hint: () => [note([0, -2.9], 'a pure squeeze cancels', 15)] },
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
    const L: V2 = [SB[0] - 1.7, SB[1]], R: V2 = [SB[0] + 1.7, SB[1]], half = Math.atan(mu) / D, f0 = unitP([N, m * 5]);
    return scene2([-0.8, -2.4, 16.8, 8.2],
      { k: 'numberline', from: 0, to: 16, step: 1, role: 'fixed' },
      poly(rectPts(3.4, 2.8, SB), 'given', true, 2), txt(addP(SB, [0, -0.9]), `m = ${m}`, 'given', 16),
      coneA(L, [1, 0], half, 1.0), coneA(R, [-1, 0], half, 1.0),
      ...fingerTip(L, [1, 0], 'fixed', 0.2, 1.6), ...fingerTip(R, [-1, 0], 'fixed', 0.2, 1.6),
      arr(L, addP(L, mulP(f0, 1.1)), 'accent', 'f'), arr(R, addP(R, mulP([-f0[0], f0[1]], 1.1)), 'accent'),
      arr([SB[0], SB[1] - 1.4], [SB[0], SB[1] - 2.7], 'accent', 'mg'), arr([SB[0] + 3.2, SB[1] - 0.6], [SB[0] + 3.2, SB[1] + 1.0], 'accent', 'a ↑'),
      txt([2.4, 7.4], `μ = ${n(mu)}`, 'given', 18), txt([2.4, 6.5], `N = ${N} each`, 'given', 18), txt([13.4, 7.4], 'g = 10', 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ mu, N, m }) => (2 * mu * N) / m - 10,
  reveal: ({ mu, N, m }) => [truthPoint([(2 * mu * N) / m - 10, 0], n((2 * mu * N) / m - 10)), truthText([8, -1.6], 'f on cone edge', 18)],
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
P.push(defineProbe<GI, number>({
  id: 'constraints.workspace-as-constraint/internal-directions', concept: 'constraints.workspace-as-constraint', pattern: 'count',
  prompt: 'How many internal-force directions does G allow?', difficulty: 2,
  generate: (r) => ({ p: r.pick([2, 3]), two: r() < 0.4 }),
  scene: ({ p, two }) => {
    const cols = two ? 2 * p : p, rows = Array.from({ length: p }, (_, i) => Array.from({ length: cols }, (_, j) => (j % p === i ? 1 : 0)));
    return scene2(V5,
      txt([-3.4, 0.5], 'G =', 'given', 22), mat([-2.8, 0.5 + p * 0.21], rows, 'given', 26),
      armEl(chainPts([1.4, -2.7], [2.6, 0.3], 3, 0.5), 'given', 9),
      two && armEl(chainPts([4.4, -2.7], [3.4, 0.3], 3, -0.5), 'given', 9),
      poly(rectPts(1.4, 0.6, [3.0, 0.5]), 'accent', true, 2),
      txt([3.0, 1.9], two ? 'two arms, tool' : 'one arm, tool', 'given', 16),
      txt([-2.0, 2.4], 'contact forces → wrench', 'fixed', 15));
  },
  widget: () => ({ k: 'count', max: 8, start: 5 }),
  truth: ({ p, two }) => (two ? p : 0),
  reveal: ({ p, two }) => [truthText([-2.0, -2.2], two ? `${p} squeeze directions` : 'none: N(G) = 0', 18)],
  hints: ({ p, two }) => [
    [box([-2.2, 0.5], 4.4, 0.6 * p + 0.6)],
    [note([-2.0, -0.9], 'size of N(G)', 15)],
    [note([-2.0, -1.5], 'columns − rank', 15)],
    [note([-2.0, -2.2], `rank G = ${p}, ${two ? 2 * p : p} cols`, 15)],
  ],
  misconceptions: [
    { test: (x, { p, two }) => !two && x === p, hint: () => [note([0, -2.8], 'G = I hides nothing', 15)] },
    { test: (x, { p, two }) => two && x === 2 * p, hint: () => [note([0, -2.8], 'subtract the rank', 15)] },
  ],
}));

// ═════════════ 19. hybrid surface task ═════════════
type Surf = 'board' | 'groove' | 'ball';
const SURF_D: Record<Surf, number> = { board: 2, groove: 1, ball: 2 };
P.push(defineProbe<{ s: Surf }, number>({
  id: 'constraints.hybrid-surface-dynamics/dimension-of-x', concept: 'constraints.hybrid-surface-dynamics', pattern: 'count',
  prompt: 'How many numbers describe the tip’s x?', difficulty: 2,
  generate: (r) => ({ s: r.pick(['board', 'groove', 'ball', 'board'] as const) }),
  scene: ({ s }) => {
    const tip: V2 = s === 'ball' ? [0.9, 1.25] : [0.6, 0.4];
    const els: El2[] = [];
    if (s === 'board') els.push(poly([[-2.4, -1.2], [2.4, -1.2], [3.4, 1.6], [-1.4, 1.6]], 'fixed', true, 2), txt([2.8, 2.2], 'flat board', 'given', 16));
    if (s === 'groove') els.push(poly([[-2.4, -1.2], [2.4, -1.2], [3.4, 1.6], [-1.4, 1.6]], 'fixed', true, 2), seg([-1.9, 0.4 - 0.0], [2.9, 0.4], 'given', 5), txt([2.8, 2.2], 'straight groove', 'given', 16));
    if (s === 'ball') els.push(circ([0, -0.2], 1.6, 'fixed', true), { k: 'param', f: (t: number) => [1.6 * Math.cos(t), -0.2 + 0.45 * Math.sin(t)] as V2, from: PI, to: 2 * PI, role: 'fixed', width: 1.2 }, txt([2.6, 2.2], 'ball surface', 'given', 16));
    return scene2(V5, ...els, seg(tip, addP(tip, [-1.8, 1.6]), 'accent', 8), pt(tip, 'accent', 'tip', 7), txt([-3.4, 2.6], 'tip stays touching', 'given', 16));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ s }) => SURF_D[s],
  reveal: ({ s }) => [truthText([-3.2, -2.2], `x ∈ R^${SURF_D[s]}`, 22), truthText([2.8, -2.2], `${3 - SURF_D[s]} push directions`, 16)],
  hints: ({ s }) => [
    [ring(s === 'ball' ? [0.9, 1.25] : [0.6, 0.4], 0.5)],
    [note([-3.2, 1.8], 'free tip: 3', 15)],
    [note([-3.2, 1.2], s === 'groove' ? 'groove blocks two' : 'surface blocks one', 15)],
    [note([-3.2, 0.6], 'count slide directions', 15)],
  ],
  misconceptions: [
    { test: (p) => p === 3, hint: () => [note([0, -2.8], 'the surface removes some', 15)] },
    { test: (p, { s }) => p === 3 - SURF_D[s] && p !== SURF_D[s], hint: () => [note([0, -2.8], 'that counts push directions', 15)] },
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

type RK = 'squeeze' | 'press' | 'pinch' | 'elbow' | 'reshape' | 'wrist';
const RK_FORCE: Record<RK, boolean> = { squeeze: true, press: true, pinch: true, elbow: false, reshape: false, wrist: false };
const RK_LABEL: Record<RK, string> = { squeeze: 'squeeze harder', press: 'press opposite', pinch: 'pinch tighter', elbow: 'elbow swings', reshape: 'finger reshapes', wrist: 'wrist rolls' };
const rkEls = (k: RK): El2[] => {
  switch (k) {
    case 'squeeze': return [poly(rectPts(1.2, 1.2, [0, 0.3]), 'given', true, 2), arr([-1.6, 0.3], [-0.6, 0.3], 'accent', undefined, 4), arr([1.6, 0.3], [0.6, 0.3], 'accent', undefined, 4)];
    case 'press': return [poly(rectPts(1.2, 1.2, [0, 0.3]), 'given', true, 2), arr([0, 1.6], [0, 0.9], 'accent', undefined, 4), arr([0, -1.0], [0, -0.3], 'accent', undefined, 4)];
    case 'pinch': return [circ([0, 0.3], 0.5, 'given', true), arr([-1.3, 0.8], [-0.4, 0.55], 'accent', undefined, 4), arr([1.3, -0.2], [0.4, 0.05], 'accent', undefined, 4)];
    case 'elbow': {
      const a = chainPts([-1.3, -1.0], [1.0, 0.6], 2, 0.7), b = chainPts([-1.3, -1.0], [1.0, 0.6], 2, -0.7);
      return [armEl(b, 'fixed', 6), armEl(a, 'given', 6), poly(rectPts(0.5, 0.5, [1.25, 0.6]), 'given', true, 2), ...spin(a[1]!, 1, 'accent', undefined, 0.3)];
    }
    case 'reshape': {
      const a = chainPts([-1.3, -1.0], [0.9, 0.7], 3, 0.6), b = chainPts([-1.3, -1.0], [0.9, 0.7], 3, -0.4);
      return [armEl(b, 'fixed', 6), armEl(a, 'given', 6), circ([1.2, 0.8], 0.3, 'given', true)];
    }
    case 'wrist': return [armEl(chainPts([-1.3, -1.0], [0.8, 0.6], 3, 0.4), 'given', 6), circ([1.1, 0.7], 0.3, 'given', true), ...spin([-0.3, 0.0], 1, 'accent', undefined, 0.35)];
  }
};
P.push(defineProbe<{ ks: RK[] }, number[]>({
  id: 'constraints.kinematic-vs-actuator-redundancy/force-or-motion', concept: 'constraints.kinematic-vs-actuator-redundancy', pattern: 'pick-picture',
  prompt: 'Pick every force (not motion) redundancy.', difficulty: 2,
  generate: (r) => { const nf = r.int(1, 3); return { ks: r.shuffle([...r.shuffle(['squeeze', 'press', 'pinch'] as RK[]).slice(0, nf), ...r.shuffle(['elbow', 'reshape', 'wrist'] as RK[]).slice(0, 4 - nf)]) }; },
  scene: () => scene2(V5,
    txt([-2.4, 2.0], 'N(J_h)', 'given', 26), txt([-2.4, 1.1], 'finger moves,', 'given', 16), txt([-2.4, 0.5], 'object still', 'given', 16),
    txt([2.4, 2.0], 'N(G)', 'given', 26), txt([2.4, 1.1], 'forces push,', 'given', 16), txt([2.4, 0.5], 'object still', 'given', 16)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => card([-1.8, -1.9, 1.8, 1.7], ...rkEls(k), txt([0, -1.6], RK_LABEL[k], 'given', 15))) }),
  truth: ({ ks }) => ks.map((k, i) => (RK_FORCE[k] ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([2.4, -0.6], 'actuator: N(G)', 20)],
  hints: () => [
    [box([2.4, 1.3], 3.4, 2.4)],
    [note([0, -1.0], 'arrows = forces', 15)],
    [note([0, -1.6], 'ghost arm = motion', 15)],
    [note([0, -2.2], 'squeeze ∈ N(G)', 15)],
  ],
  misconceptions: [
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
const VZL = [1.25, 1.25, 1.25], VZB: V2 = [-2.2, -2.0];
const vzPts = (q: readonly number[], base: V2 = VZB) => planarFK(VZL, q, base).points as V2[];
P.push(defineProbe<VZ, number>({
  id: 'constraints.redundant-arm-dynamics/zero-vn-motion', concept: 'constraints.redundant-arm-dynamics', pattern: 'pick-picture',
  prompt: 'Tip moves, vN = 0: which motion?', difficulty: 3,
  generate: (r) => {
    const q = [r.pick([30, 45, 60]) * D, -r.pick([40, 60, 80]) * D, -r.pick([40, 60, 80]) * D], dir = r.int(0, 7) * 45;
    const J = planarJacobian(VZL, q), xd = [Math.cos(dir * D), Math.sin(dir * D)];
    const a = mulV(pinv(J), xd);
    const J23 = [[J[0]![1]!, J[0]![2]!], [J[1]![1]!, J[1]![2]!]], s23 = mulV(inv(J23)!, xd), b = [0, s23[0]!, s23[1]!];
    const c0 = [J[0]![1]! * J[1]![2]! - J[0]![2]! * J[1]![1]!, J[0]![2]! * J[1]![0]! - J[0]![0]! * J[1]![2]!, J[0]![0]! * J[1]![1]! - J[0]![1]! * J[1]![0]!];
    const sc = 0.32 / Math.max(...a.map(Math.abs), ...b.map(Math.abs)), scc = 0.32 / Math.max(...c0.map(Math.abs));
    return { q, dir, dqs: [a.map((x) => x * sc), b.map((x) => x * sc), c0.map((x) => x * scc)], order: r.shuffle([0, 1, 2]) };
  },
  scene: ({ q, dir }) => {
    const pts = vzPts(q), tip = pts[3]!;
    return scene2(V5, armEl(pts, 'given', 11), arr(tip, addP(tip, mulP(u(dir), 1.0)), 'accent', 'ẋ'),
      txt([3.2, 2.6], 'vN = 0', 'accent', 22), txt([3.2, 1.8], 'K ⟂ rows of J', 'given', 15));
  },
  widget: ({ q, dqs, order }) => ({ k: 'choice', options: order.map((k) => {
    const pa = vzPts(q, [-1.4, -1.6]), pb = vzPts(q.map((x, j) => x + dqs[k]![j]!), [-1.4, -1.6]);
    return card([-2.0, -2.0, 2.6, 2.4], armEl(pa, 'fixed', 5), armEl(pb, 'given', 7), pt(pa[3]!, 'fixed', undefined, 5));
  }) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: () => [truthText([3.2, 0.8], 'θ̇ = J⁺ẋ', 22), truthText([3.2, 0.0], 'all joints share', 16)],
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

// ═════════════ 24. orthonormal completion ═════════════
type JP = { c: number; a: number };
const jpTruth = ({ c, a }: JP): V2 => clP(mulP(u(a), 1 / c));
P.push(defineProbe<JP, V2>({
  id: 'constraints.orthonormal-completion/draw-j-plus', concept: 'constraints.orthonormal-completion', pattern: 'place-vector',
  prompt: 'Draw J⁺, the first column of J̄⁻¹.', difficulty: 3,
  generate: (r) => ({ c: r.pick([0.5, 1, 2]), a: r.int(0, 11) * 30 }),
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
      txt([LIO[0] + LIW / 2, LIO[1] - 0.55], `side ${s}`, 'given', 15),
      txt([-6, 6.2], `K_1 = ${linStr([[A, 'θ_1'], [B, 'θ_2']])}`, 'accent', 20), txt([-6, 5.2], `K_2 = ${linStr([[C, 'θ_1'], [Dd, 'θ_2']])}`, 'accent', 20),
      txt([-6, 3.8], 'vN = K θ̇', 'given', 18), txt([6.2, 6.2], 'loop from 0', 'given', 15));
  },
  widget: ({ B, C, s }) => ({ k: 'value', min: -8, max: 8, step: 1, start: (C - B) * s * s === 8 ? -8 : 8, display: 'numberline' }),
  truth: ({ B, C, s }) => (C - B) * s * s,
  reveal: ({ B, C, s }) => [truthPoint([(C - B) * s * s, 0], n((C - B) * s * s)), truthText([0, -1.6], B === C ? 'back to 0: gradient' : 'no coordinate y', 18)],
  hints: ({ B, C, s }) => [
    [ring([LIO[0] + LIW / 2, LIO[1] + LIW / 2], 2.2)],
    [note([6.2, 5.2], 'curl × area', 16)],
    [note([6.2, 4.4], '∂K_2/∂θ_1 − ∂K_1/∂θ_2', 15)],
    [note([6.2, 3.6], `${C} − ${pn(B)}, area ${s * s}`, 15)],
  ],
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
P.push(defineProbe<{ k: number; order: Cmd[] }, number>({
  id: 'constraints.redundant-grasp-dynamics/what-to-command', concept: 'constraints.redundant-grasp-dynamics', pattern: 'pick-picture',
  prompt: 'What must this hand’s controller command?', difficulty: 2,
  generate: (r) => ({ k: r() < 0.65 ? r.int(1, 2) : 0, order: r.shuffle(['x', 'xv', 'v', 'th'] as Cmd[]) }),
  scene: ({ k }) => scene2(V5,
    circ([0, 0.3], 1.0, 'given', true),
    armEl(chainPts([-3.4, -2.7], [-1.0, 0.3], k ? 4 : 3, 0.5), 'given', 9), armEl(chainPts([3.4, -2.7], [1.0, 0.3], k === 2 ? 4 : 3, -0.5), 'given', 9),
    txt([-3.4, 2.6], k ? `${k} spare joint${k > 1 ? 's' : ''}` : 'no spare joints', 'accent', 16),
    txt([3.2, 2.6], 'J̄_h θ̇ = Ḡᵀ(ẋ, vN)', 'given', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((c) => textCard(CMD_CARD[c], 22)) }),
  truth: ({ k, order }) => order.indexOf(k ? 'xv' : 'x'),
  reveal: ({ k }) => [truthText([0, -2.6], k ? 'object + internal' : 'nothing internal', 18)],
  hints: ({ k }) => [
    [ring([-3.4, 2.6], 0.8)],
    [note([3.2, 1.8], 'command every input', 15)],
    [note([3.2, 1.2], k ? 'spare joints: vN' : 'vN is empty', 15)],
    [note([3.2, 0.6], 'x always', 15)],
  ],
  misconceptions: [
    { test: (p, { k, order }) => k > 0 && order[p] === 'x', hint: () => [note([0, -2.9], 'vN drifts unless commanded', 15)] },
    { test: (p, { k, order }) => k === 0 && order[p] === 'xv', hint: () => [note([0, -2.9], 'no spare joints, no vN', 15)] },
    { test: (p, { order }) => order[p] === 'th' || order[p] === 'v', hint: () => [note([0, -2.9], 'the object pose matters', 15)] },
  ],
}));

// ═════════════ 28. redundant grasp statics ═════════════
type JS = 'still' | 'reshape' | 'pushed';
const JS_CARD: Record<JS, string> = { still: 'joints still', reshape: 'finger reshapes', pushed: 'box pushed' };
const RSB: V2[] = chainPts([-2.6, -2.4], [0.2, 0.4], 3, 0.6);
const jsCard = (k: JS): Scene2 => {
  const s = 0.55, sh = (p: V2): V2 => addP(mulP(p, s), [-0.1, 0]);
  const els: El2[] = [poly(rectPts(1.2, 1.4, [0.9, 0.2]), 'given', true, 2)];
  if (k === 'reshape') els.push(armEl(chainPts([-1.5, -1.3], sh([0.2, 0.4]), 3, -0.5).map((p) => p), 'fixed', 5));
  els.push(armEl(RSB.map(sh), 'given', 6));
  if (k === 'reshape') els.push(...spin(sh(RSB[1]!), 1, 'accent', undefined, 0.3));
  if (k === 'pushed') els.push(arr([1.6, 0.2], [2.3, 0.2], 'accent', undefined, 3));
  return card([-1.8, -1.9, 2.4, 1.6], ...els, txt([0.3, -1.6], JS_CARD[k], 'given', 15));
};
P.push(defineProbe<{ fN: number; order: JS[] }, number>({
  id: 'constraints.redundant-statics-caveat/joints-stay-still', concept: 'constraints.redundant-statics-caveat', pattern: 'pick-picture',
  prompt: 'What does the finger do next?', difficulty: 3,
  generate: (r) => ({ fN: r() < 0.6 ? r.pick([-2, -1, 1, 2]) : 0, order: r.shuffle(['still', 'reshape', 'pushed'] as JS[]) }),
  scene: ({ fN }) => scene2(V5,
    poly(rectPts(2.2, 2.4, [1.3, 0.4]), 'given', true, 2), seg([-4, -2.6], [4, -2.6], 'fixed', 2),
    armEl(RSB, 'given', 10), txt([1.3, 0.4], 'box', 'given', 16),
    txt([-3.0, 2.6], 'τ = J_{h}ᵀf_{c} + K_{h}ᵀf_{N}', 'given', 18), txt([3.2, 2.6], `f_N = ${fN}`, 'accent', 22), txt([3.2, 1.9], 'held box', 'fixed', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(jsCard) }),
  truth: ({ fN, order }) => order.indexOf(fN ? 'reshape' : 'still'),
  reveal: ({ fN }) => [truthText([-3.0, 1.8], fN ? 'internal motion' : 'pure statics', 18)],
  hints: ({ fN }) => [
    [ring([3.2, 2.6], 0.8)],
    [note([-3.0, 1.2], 'f_N drives vN', 15)],
    [note([-3.0, 0.6], 'box sees no f_N', 15)],
    [note([-3.0, 0.0], fN ? 'f_N ≠ 0 here' : 'f_N = 0 here', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'pushed', hint: () => [note([0, -2.9], 'f_N never reaches the box', 15)] },
    { test: (p, { fN, order }) => fN !== 0 && order[p] === 'still', hint: () => [note([0, -2.9], 'f_N drives internal motion', 15)] },
    { test: (p, { fN, order }) => fN === 0 && order[p] === 'reshape', hint: () => [note([0, -2.9], 'nothing drives vN now', 15)] },
  ],
}));

const STAT: { s: string; ok: boolean }[] = [
  { s: 'f_N = 0, still', ok: true }, { s: 'non-redundant, still', ok: true },
  { s: 'f_N ≠ 0', ok: false }, { s: 'internal motion running', ok: false }, { s: 'fingers accelerating', ok: false },
];
P.push(defineProbe<{ cards: number[] }, number[]>({
  id: 'constraints.redundant-statics-caveat/exact-static-formula', concept: 'constraints.redundant-statics-caveat', pattern: 'pick-picture',
  prompt: 'When does τ = J_{h}ᵀf_{c} give f_{c} exactly?', difficulty: 3,
  generate: (r) => ({ cards: until(r, (rr) => rr.shuffle([0, 1, 2, 3, 4]).slice(0, 4), (c) => c.some((k) => STAT[k]!.ok) && c.some((k) => !STAT[k]!.ok)) }),
  scene: () => scene2(V5,
    txt([0, 2.0], 'τ = J_{h}ᵀf_{c} + K_{h}ᵀf_{N}', 'given', 28),
    txt([0, 0.8], 'redundant finger', 'fixed', 16)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((k) => textCard(STAT[k]!.s, 18)) }),
  truth: ({ cards }) => cards.map((k, i) => (STAT[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.4], 'no f_N, no motion', 20)],
  hints: () => [
    [box([1.75, 2.0], 2.3, 0.9)],
    [note([0, -0.2], 'f_N adds motion', 15)],
    [note([0, -0.8], 'motion adds forces', 15)],
    [note([0, -2.2], 'non-redundant: K_h empty', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => !STAT[cards[i]!]!.ok), hint: () => [note([0, -2.8], 'motion spoils the statics', 15)] },
    { test: (p, { cards }) => cards.some((k, i) => STAT[k]!.ok && !p.includes(i)), hint: () => [note([0, -2.8], 'still and no f_N works', 15)] },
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
