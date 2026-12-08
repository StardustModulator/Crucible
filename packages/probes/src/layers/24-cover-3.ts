// Coverage, part 3: book items nothing trained yet (Ch 7–9).
//   nonholonomic.integrating-factor   — rescaling a row never untwists its planes (rescale-cant-untwist)
//   nonholonomic.dual-control-system  — a basis of the allowed velocities: independent and allowed (pick-basis)
//   nonholonomic.satellite-rotors     — Q̇ = ½Q∘(0, ω); the bracket field at Q = 1 is ½ b₁ × b₂ (quat-bracket)
//   nonholonomic.finger-two-chained   — z₄ = q₃ − q₁, z₅ = q₄ + q₂ (z-coordinates)
//   kinematics.port-constrained-tool  — 4 of 6 freedoms, axis through the hole, lever on shake (count-freedoms, place-handle, tip-shake, across-or-along)
//   kinematics.spherical-wrist        — mount the wrist so both locked directions miss the work cone (mount-tilt)
//   control.feedback-delay            — late corrections ring and grow (next-dot, largest-gain, rover-reply)
//   control.teleoperation             — a person closes the loop; scaled motion; force must come home (order-loop, scaled-tip, feel-push)
//   physics.scaling-laws              — L² against L³ or L⁴ as size shrinks (shrink-ratio, ratio-sketch, tie-size)
import {
  defineProbe, scene2, scene3, ring, note, nudge, mark, box, ring3, note3,
  truthPoint, truthArrow, truthText, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2,
} from '../kit.ts';
import { cross, dot, normalize } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type P2 = readonly number[];
const vv = (a: P2): V2 => [a[0]!, a[1]!];
const cl = (x: number) => Number(x.toFixed(9)) + 0;
const clV = (a: P2): V2 => [cl(a[0]!), cl(a[1]!)];
const txt = (at: P2, text: string, role: Role = 'given', size = 17): El2 => ({ k: 'text', at: clV(at), text, role, size });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El2 =>
  ({ k: 'segment', a: clV(a), b: clV(b), role, width, ...(dash ? { dash } : {}) });
const arr = (from: P2, to: P2, role: Role = 'given', width = 2.5, label?: string): El2 =>
  ({ k: 'arrow', from: clV(from), to: clV(to), role, width, ...(label ? { label } : {}) });
const pt = (at: P2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at: clV(at), role, size, ...(label ? { label } : {}) });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false, fill = false, width = 2): El2 =>
  ({ k: 'circle', c: clV(c), r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcEl = (c: P2, r: number, a0: number, a1: number, role: Role = 'given', width = 2): El2 =>
  ({ k: 'arc', c: clV(c), r, a0: Math.min(a0, a1), a1: Math.max(a0, a1), role, width });
const poly = (pts: readonly P2[], role: Role = 'given', width = 2, closed = false, fill = false, dash = false): El2 =>
  ({ k: 'polyline', pts: pts.map(clV), role, width, closed, fill, ...(dash ? { dash } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = false, width = 2): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, true, fill);
const curveEl = (f: (x: number) => number, from: number, to: number, role: Role = 'given', width = 2.5, dash = false): El2 =>
  ({ k: 'curve', f, from, to, role, width, ...(dash ? { dash } : {}) });
const P = (t: number, r = 1, c: P2 = [0, 0]): V2 => [c[0]! + r * Math.cos(t), c[1]! + r * Math.sin(t)];
const add = (a: P2, b: P2): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub = (a: P2, b: P2): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const scale = (a: P2, k: number): V2 => [a[0]! * k, a[1]! * k];
const norm2 = (a: P2) => Math.hypot(a[0]!, a[1]!);
const perp = (a: P2): V2 => [-a[1]!, a[0]!];
const near2 = (a: P2, b: P2, tol = 0.25) => norm2(sub(a, b)) <= tol;
const rot2 = (v: P2, t: number): V2 => [v[0]! * Math.cos(t) - v[1]! * Math.sin(t), v[0]! * Math.sin(t) + v[1]! * Math.cos(t)];
const LET = (i: number) => 'ABCDEFGH'[i]!;
const SUB = (k: number) => String(k).split('').map((d) => '₀₁₂₃₄₅₆₇₈₉'[Number(d)]).join('');
/** A curved spin arrow round c, counter-clockwise when w > 0. */
const spin2 = (c: P2, w: number, r: number, role: Role, a0 = 0.3 * PI): El2[] => {
  const s = Math.sign(w) || 1, a1 = a0 + s * 1.3 * PI;
  return [arcEl(c, r, a0, a1, role, 2), arr(P(a1 - s * 0.3, r, c), P(a1, r, c), role, 2.5)];
};
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], k: number): V3 => [a[0]! * k, a[1]! * k, a[2]! * k];
const cl3 = (a: readonly number[]): V3 => [cl(a[0]!), cl(a[1]!), cl(a[2]!)];
const len3 = (a: readonly number[]) => Math.hypot(a[0]!, a[1]!, a[2]!);

// ═════════════════════════ nonholonomic.integrating-factor ═════════════════════════
// One row ω(q) in R³, shown by its allowed planes (ker ω) at nine spots. A multiplier α rescales ω
// but never tilts a plane, so it can only help if the planes already stack into sheets.
type Fld = (q: readonly number[]) => V3;
interface Row { lab: string; g1: Fld; g2: Fld; sheet?: (a: number, b: number) => V3 }
const ROWS: Row[] = [
  { lab: 'ż = 2x ẋ', g1: (q) => [1, 0, 2 * q[0]!], g2: () => [0, 1, 0], sheet: (a, b) => [a, b, a * a - 0.5] },
  { lab: 'ẋ + ẏ = 0', g1: () => [1, -1, 0], g2: () => [0, 0, 1], sheet: (a, b) => [a, -a, b] },
  { lab: 'ż = y ẋ + x ẏ', g1: (q) => [1, 0, q[1]!], g2: (q) => [0, 1, q[0]!], sheet: (a, b) => [a, b, a * b] },
  { lab: 'ż = y ẏ', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[1]!], sheet: (a, b) => [a, b, (b * b) / 2 - 0.4] },
  { lab: 'ż = y ẋ', g1: (q) => [1, 0, q[1]!], g2: () => [0, 1, 0] },
  { lab: 'ż = x ẏ', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[0]!] },
  { lab: 'ż = x ẏ − y ẋ', g1: (q) => [1, 0, -q[1]!], g2: (q) => [0, 1, q[0]!] },
  { lab: 'ż = 2y ẋ', g1: (q) => [1, 0, 2 * q[1]!], g2: () => [0, 1, 0] },
];
const RF_CAM = { az: 55 * DEG, el: 20 * DEG };
const prj = (p: readonly number[], o: P2 = [0, 0], s = 1.1): V2 => {
  const a = RF_CAM.az, e = RF_CAM.el;
  const e1 = [-Math.sin(a), Math.cos(a), 0], e2 = [-Math.sin(e) * Math.cos(a), -Math.sin(e) * Math.sin(a), Math.cos(e)];
  return clV([o[0]! + s * dot(p, e1), o[1]! + s * dot(p, e2)]);
};
const RF_O: V2 = [-2.6, -0.2];
const RF_PTS: V3[] = [-1.2, 0, 1.2].flatMap((x) => [-1.2, 0, 1.2].map((y): V3 => [x, y, 0]));
function patch(q: V3, R: Row, role: Role, s = 0.38): El2 {
  const e1 = normalize(R.g1(q)), v = R.g2(q), w = v.map((x, i) => x - dot(v, e1) * e1[i]!), e2 = normalize(w);
  const Q = (a: number, b: number) => [q[0] + s * (a * e1[0]! + b * e2[0]!), q[1] + s * (a * e1[1]! + b * e2[1]!), q[2] + s * (a * e1[2]! + b * e2[2]!)];
  return { ...poly([Q(-1, -1), Q(1, -1), Q(1, 1), Q(-1, 1)].map((p) => prj(p, RF_O)), role, 1.5, true, true), opacity: 0.75 };
}
/** Flow t along a field from q (small Euler steps; the fields are gentle). */
function flow(f: Fld, q: readonly number[], t: number, k = 60): V3[] {
  const out: V3[] = [[q[0]!, q[1]!, q[2]!]];
  let p = [...q];
  for (let j = 0; j < k; j++) {
    const h = t / k, a = f(p), m = f(p.map((x, i) => x + (h / 2) * a[i]!));
    p = p.map((x, i) => x + h * m[i]!);
    out.push(cl3(p));
  }
  return out;
}
const RF_Q0: V3 = [-0.6, -0.6, 0];
/** The four legs of the ε-loop g₁, g₂, −g₁, −g₂ from q₀. */
function loopLegs(R: Row, eps = 1.2): V3[][] {
  const legs: V3[][] = [];
  let q: readonly number[] = RF_Q0;
  for (const [f, s] of [[R.g1, 1], [R.g2, 1], [R.g1, -1], [R.g2, -1]] as [Fld, number][]) {
    const leg = flow(f, q, s * eps); legs.push(leg); q = leg[leg.length - 1]!;
  }
  return legs;
}
const loopMiss = (R: Row) => { const L = loopLegs(R), e = L[3]![L[3]!.length - 1]!; return len3([e[0] - RF_Q0[0], e[1] - RF_Q0[1], e[2] - RF_Q0[2]]); };
const ROW_FLAT = ROWS.map((R) => loopMiss(R) < 1e-3);
const sheetEls = (R: Row, role: Role): El2[] => {
  const ts = [-1.4, -0.7, 0, 0.7, 1.4], f = R.sheet!;
  return [
    ...ts.map((b) => poly(Array.from({ length: 15 }, (_, j) => prj(f(-1.4 + (2.8 * j) / 14, b), RF_O)), role, 1.8)),
    ...ts.map((a) => poly(Array.from({ length: 15 }, (_, j) => prj(f(a, -1.4 + (2.8 * j) / 14), RF_O)), role, 1.8)),
  ];
};
const sheetsIcon = (role: Role): El2[] => [0, 1, 2].map((k) => poly([[-1.6, -0.9 + 0.8 * k], [0.6, -1.3 + 0.8 * k], [1.6, -0.7 + 0.8 * k], [-0.6, -0.3 + 0.8 * k]], role, 1.5, true, true));
const twistIcon = (role: Role): El2[] => [-1.2, 0, 1.2].map((x, k) => {
  const t = (k - 1) * 0.6;
  return poly([[x - 0.45, -0.5 * Math.cos(t) - 0.1], [x + 0.45, -0.5 * Math.cos(t) + 0.1], [x + 0.45, 0.5 * Math.cos(t) + 0.6 * Math.sin(t) + 0.1], [x - 0.45, 0.5 * Math.cos(t) + 0.6 * Math.sin(t) - 0.1]], role, 1.5, true, true);
});
const rescaleCantUntwist = defineProbe<{ row: number }, number>({
  id: 'nonholonomic.integrating-factor/rescale-cant-untwist', concept: 'nonholonomic.integrating-factor', pattern: 'pick-picture',
  prompt: 'Can some α make αω a gradient?', difficulty: 3,
  generate: (r) => {
    const flat = ROWS.map((_, i) => i).filter((i) => ROW_FLAT[i]), tw = ROWS.map((_, i) => i).filter((i) => !ROW_FLAT[i]);
    return { row: r.int(0, 2) === 0 ? r.pick(flat) : r.pick(tw) };
  },
  scene: ({ row }) => {
    const R = ROWS[row]!;
    return scene2([-7, -3.4, 7, 3.4], ...RF_PTS.map((q) => patch(q, R, 'accent')),
      ...(['x', 'y', 'z'] as const).map((ax, k): El2 => ({ k: 'arrow', from: prj([-1.9, -1.9, -0.8], RF_O), to: prj(add3([-1.9, -1.9, -0.8], [k === 0 ? 0.9 : 0, k === 1 ? 0.9 : 0, k === 2 ? 0.9 : 0]), RF_O), role: ax, width: 2, label: ax })),
      txt([3.9, 2.2], R.lab, 'given', 20), txt([3.9, 1.3], 'allowed planes', 'accent', 16), txt([3.9, 0.4], 'α(q) ω q̇ = 0', 'given', 17));
  },
  widget: () => ({ k: 'choice', options: [
    scene2([-2.4, -1.6, 2.4, 1.6], ...sheetsIcon('given'), txt([0, -1.3], 'yes: sheets', 'given', 16)),
    scene2([-2.4, -1.6, 2.4, 1.6], ...twistIcon('given'), txt([0, -1.3], 'no: twist', 'given', 16)),
  ] }),
  truth: ({ row }) => (ROW_FLAT[row] ? 0 : 1),
  reveal: ({ row }) => {
    const R = ROWS[row]!;
    if (R.sheet) return [...sheetEls(R, 'truth'), truthText([3.9, -1.6], 'sheets: h = c', 17)];
    const L = loopLegs(R), e = L[3]![L[3]!.length - 1]!;
    return [...L.map((leg) => poly(leg.map((p) => prj(p, RF_O)), 'truth', 3)), seg(prj(e, RF_O), prj(RF_Q0, RF_O), 'truth', 3, true), truthText([3.9, -1.6], `loop misses ${n(loopMiss(R), 1)}`, 17)];
  },
  hints: ({ row }) => {
    const R = ROWS[row]!, L = loopLegs(R), e = L[3]![L[3]!.length - 1]!;
    return [
      [ring(prj([0, 0, 0], RF_O), 0.7)],
      [note([3.9, -0.5], 'α rescales, never tilts', 15)],
      [poly(L[0]!.map((p) => prj(p, RF_O)), 'hint', 3), poly(L[1]!.map((p) => prj(p, RF_O)), 'hint', 3), note([3.9, -1.2], 'walk inside planes', 15)],
      [poly(L[2]!.map((p) => prj(p, RF_O)), 'hint', 3), poly(L[3]!.map((p) => prj(p, RF_O)), 'hint', 3), mark(prj(e, RF_O)), note([3.9, -1.9], 'back to start?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { row }) => p === 0 && !ROW_FLAT[row]!, hint: () => [note([3.9, -2.7], 'planes twist along the way', 14)] },
    { test: (p, { row }) => p === 1 && !!ROW_FLAT[row], hint: () => [note([3.9, -2.7], 'they stack: some h', 14)] },
  ],
});

// ═════════════════════════ nonholonomic.dual-control-system ═════════════════════════
// Car on (x, y, θ) with the row (sin θ, −cos θ, 0): which pairs (g₁, g₂) are a basis of the allowed velocities?
type BV = { v: V2; w: number };
const DRV: BV = { v: [1, 0], w: 0 };
const bv = (f: number, s: number, w: number): BV => ({ v: [f, s], w });
const PAIRS: { a: BV; b: BV; kind: 'ok' | 'dep' | 'side' }[] = [
  { a: DRV, b: bv(0, 0, 1), kind: 'ok' }, { a: bv(1, 0, 1), b: bv(0, 0, -1), kind: 'ok' },
  { a: DRV, b: bv(1, 0, 1), kind: 'ok' }, { a: bv(-1, 0, 0), b: bv(0, 0, 1), kind: 'ok' }, { a: bv(1, 0, 1), b: bv(1, 0, -1), kind: 'ok' },
  { a: DRV, b: bv(2, 0, 0), kind: 'dep' }, { a: bv(0, 0, 1), b: bv(0, 0, -2), kind: 'dep' }, { a: bv(1, 0, 1), b: bv(-1, 0, -1), kind: 'dep' },
  { a: DRV, b: bv(0, 1, 0), kind: 'side' }, { a: bv(0, 1, 1), b: bv(0, 0, 1), kind: 'side' }, { a: bv(1, 1, 0), b: bv(0, 0, 1), kind: 'side' },
];
const cart = (c: P2, th: number, s: number, role: Role = 'given'): El2[] => {
  const h: V2 = [Math.cos(th), Math.sin(th)], q = perp(h), C = (a: number, b: number) => add(c, add(scale(h, a * s), scale(q, b * s)));
  return [{ ...poly([C(-0.45, 0.3), C(0.55, 0.3), C(0.55, -0.3), C(-0.45, -0.3)], role, 1.6, true), opacity: 0.85 },
    seg(C(-0.35, 0.38), C(0.05, 0.38), role, 3.5), seg(C(-0.35, -0.38), C(0.05, -0.38), role, 3.5)];
};
const velDraw = (c: P2, th: number, g: BV, s: number, lab: string): El2[] => {
  const v = rot2(g.v, th);
  return [...cart(c, th, s * 0.9), ...(norm2(v) > 0 ? [arr(c, add(c, scale(v, 0.85 * s)), 'accent', 2.5)] : []),
    ...(g.w !== 0 ? spin2(c, g.w, (0.5 + 0.15 * Math.abs(g.w)) * s, 'accent') : []), txt([c[0]!, c[1]! - 1.25 * s], lab, 'given', 14)];
};
const pickBasis = defineProbe<{ th: number; ids: number[] }, number[]>({
  id: 'nonholonomic.dual-control-system/pick-basis', concept: 'nonholonomic.dual-control-system', pattern: 'pick-picture',
  prompt: 'Pick every pair that is a basis.', difficulty: 3,
  generate: (r) => {
    const th = r.pick([0, 30, 60, 120, 150, -30, -60]) * DEG, nv = r.int(1, 3);
    const ok = r.shuffle(PAIRS.map((_, i) => i).filter((i) => PAIRS[i]!.kind === 'ok'));
    const dep = r.shuffle(PAIRS.map((_, i) => i).filter((i) => PAIRS[i]!.kind === 'dep')), side = r.shuffle(PAIRS.map((_, i) => i).filter((i) => PAIRS[i]!.kind === 'side'));
    const bad = r.shuffle([dep[0]!, side[0]!, dep[1]!, side[1]!]).slice(0, 4 - nv);
    return { th, ids: r.shuffle([...ok.slice(0, nv), ...bad]) };
  },
  scene: ({ th }) => scene2([-6.5, -3.2, 6.5, 3.2],
    ...cart([-2.6, 0], th, 2.4), arr([-2.6, 0], add([-2.6, 0], scale([Math.cos(th), Math.sin(th)], 1.9)), 'fixed', 2, 'heading'),
    txt([3.2, 1.8], '(sin θ, −cos θ, 0) q̇ = 0', 'given', 17), txt([3.2, 0.9], 'q = (x, y, θ)', 'given', 16),
    txt([3.2, 0], 'basis g₁, g₂ ?', 'accent', 17)),
  widget: ({ th, ids }) => ({ k: 'pick', options: ids.map((k) => scene2([-3, -1.9, 3, 1.6],
    ...velDraw([-1.5, 0.15], th, PAIRS[k]!.a, 1, 'g₁'), ...velDraw([1.5, 0.15], th, PAIRS[k]!.b, 1, 'g₂'))) }),
  truth: ({ ids }) => ids.map((k, i) => (PAIRS[k]!.kind === 'ok' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => ids.map((k, i) => truthText([-4.8 + 3.2 * i, -2.6], `${LET(i)} ${PAIRS[k]!.kind === 'ok' ? '✓' : PAIRS[k]!.kind === 'dep' ? 'one way' : 'sideways'}`, 15)),
  hints: ({ th }) => {
    const c: V2 = [-2.6, 0], q = perp([Math.cos(th), Math.sin(th)]);
    return [
      [ring(c, 1.5)],
      [seg(sub(c, scale(q, 2.2)), add(c, scale(q, 2.2)), 'hint', 2, true), note(add(c, scale(q, 2.6)), '✗ sideways', 14)],
      [note([3.2, -0.9], 'each one allowed', 15)],
      [note([3.2, -1.6], 'two different ways', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => PAIRS[ids[i]!]!.kind === 'dep'), hint: () => [note([3.2, -2.3], 'both point one way', 14)] },
    { test: (p, { ids }) => p.some((i) => PAIRS[ids[i]!]!.kind === 'side'), hint: () => [note([3.2, -2.3], 'sideways breaks the row', 14)] },
  ],
});

// ═════════════════════════ nonholonomic.satellite-rotors ═════════════════════════
// Body-side quaternion fields X_b(Q) = ½ Q∘(0, b). At Q = 1 their bracket is ½ b₁ × b₂.
const QB_B: V3[] = [[2, 0, 0], [0, 2, 0], [0, 0, 2], [-2, 0, 0], [0, -2, 0], [0, 0, -2], [2, 2, 0], [0, 2, 2], [2, 0, 2]];
const qbT = ({ b1, b2 }: { b1: V3; b2: V3 }) => cl3(sc3(cross(b1, b2), 0.5));
const quatBracket = defineProbe<{ b1: V3; b2: V3 }, V3>({
  id: 'nonholonomic.satellite-rotors/quat-bracket', concept: 'nonholonomic.satellite-rotors', pattern: 'place-point',
  prompt: 'Place the bracket field at Q = 1.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const b1 = r.pick(QB_B), b2 = r.pick(QB_B), t = len3(qbT({ b1, b2 }));
      if (t >= 1.5 && t <= 3) return { b1, b2 };
    }
  },
  scene: ({ b1, b2 }) => scene3([
    { k: 'arrow3', from: [0, 0, 0], to: [1.2, 0, 0], role: 'x', width: 1.5, label: 'x' },
    { k: 'arrow3', from: [0, 0, 0], to: [0, 1.2, 0], role: 'y', width: 1.5, label: 'y' },
    { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 1.2], role: 'z', width: 1.5, label: 'z' },
    { k: 'arrow3', from: [0, 0, 0], to: sc3(b1, 0.5), role: 'accent', width: 3, label: '½b₁' },
    { k: 'arrow3', from: [0, 0, 0], to: sc3(b2, 0.5), role: 'accent', width: 3, label: '½b₂' },
    { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.07 },
    { k: 'text3', at: [0, 0, 3.2], text: 'Q̇ = ½Q∘(0, ω)', role: 'given', size: 17 },
    { k: 'text3', at: [0, 0, 2.7], text: 'at Q = 1', role: 'given', size: 15 },
  ], { distance: 9, target: [0, 0, 0.3], yaw: 0.7, pitch: 0.4 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: qbT,
  judge: (p, i) => {
    const t = qbT(i), lp = len3(p), lt = len3(t);
    if (lp < 1e-6) return { ok: false, err: lt };
    const ang = Math.acos(Math.max(-1, Math.min(1, dot(p, t) / (lp * lt))));
    return { ok: ang <= 15 * DEG && Math.abs(lp - lt) <= 0.25 * lt, err: ang + Math.abs(lp - lt) / lt };
  },
  live: (_i, p) => (len3(p) > 0.05 ? [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred', width: 3 }] : []),
  reveal: (i) => [{ k: 'arrow3', from: [0, 0, 0], to: qbT(i), role: 'truth', width: 4, label: '½ b₁×b₂' }],
  hints: ({ b1, b2 }) => {
    const nn = normalize(cross(b1, b2));
    return [
      [note3([0, 0, -0.9], 'body side: Q∘(0, b)')],
      [{ k: 'axis3', point: [0, 0, 0], dir: cl3(nn), length: 5, role: 'hint' }],
      [{ k: 'path3', pts: Array.from({ length: 13 }, (_, j) => { const s = j / 12; return cl3(sc3(normalize(add3(sc3(b1, 1 - s), sc3(b2, s))), 0.8)); }), role: 'hint', width: 3 }, note3([0, 0, -1.3], 'curl b₁ → b₂')],
      [note3([0, 0, -1.7], 'half of b₁×b₂')],
    ];
  },
  misconceptions: [
    { test: (p, i) => len3(add3(p, sc3(qbT(i), -2))) < 0.5, hint: () => [note3([0, 0, -2.1], 'half, as in Q̇')] },
    { test: (p, i) => len3(add3(p, qbT(i))) < 0.5, hint: () => [note3([0, 0, -2.1], 'order: b₁ then b₂')] },
  ],
});

// ═════════════════════════ nonholonomic.finger-two-chained ═════════════════════════
// New state: z₄ = q₃ − q₁, z₅ = q₄ + q₂. Shown on the plate grid: the object contact shifted by (−q₁, +q₂).
interface ZcI { q1: number; q2: number; q3: number; q4: number; q5: number }
const ZC_O: V2 = [2.6, 0];
const zcT = ({ q1, q2, q3, q4 }: ZcI): V2 => clV(add(ZC_O, [q3 - q1, q4 + q2]));
const ZC_B: V2 = [-4.6, 0.3];
const zCoordinates = defineProbe<ZcI, V2>({
  id: 'nonholonomic.finger-two-chained/z-coordinates', concept: 'nonholonomic.finger-two-chained', pattern: 'place-point',
  prompt: 'Place (z₄, z₅) on the plate grid.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { q1: r.pick([-1, -0.5, 0.5, 1]), q2: r.pick([-1, -0.5, 0.5, 1]), q3: r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), q4: r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), q5: r.pick([30, 60, 120, 150]) };
      const z = [i.q3 - i.q1, i.q4 + i.q2];
      if (Math.abs(z[0]!) <= 2.75 && Math.abs(z[1]!) <= 2.75 && Math.hypot(z[0]!, z[1]!) > 0.4) return i;
    }
  },
  scene: ({ q1, q2, q3, q4, q5 }) => scene2([-7.6, -3.6, 6.6, 3.6],
    // the finger contact on the ball's (u, v) chart
    rect(ZC_B[0] - 1.5, ZC_B[1] - 1.5, ZC_B[0] + 1.5, ZC_B[1] + 1.5, 'fixed', false, 1.5),
    ...[-1, -0.5, 0, 0.5, 1].flatMap((k) => [seg([ZC_B[0] + k * 1.2, ZC_B[1] - 1.5], [ZC_B[0] + k * 1.2, ZC_B[1] + 1.5], 'fixed', k === 0 ? 1.6 : 0.6), seg([ZC_B[0] - 1.5, ZC_B[1] + k * 1.2], [ZC_B[0] + 1.5, ZC_B[1] + k * 1.2], 'fixed', k === 0 ? 1.6 : 0.6)]),
    txt([ZC_B[0] + 1.2, ZC_B[1] - 0.25], '1', 'fixed', 11), txt([ZC_B[0] + 0.2, ZC_B[1] + 1.2], '1', 'fixed', 11),
    pt(add(ZC_B, [q1 * 1.2, q2 * 1.2]), 'accent', 7, '(q₁, q₂)'), txt([ZC_B[0], ZC_B[1] + 2.1], 'finger on ball', 'given', 15),
    txt([ZC_B[0] - 1.0, ZC_B[1] - 1.9], `q₁ = ${n(q1)}`, 'accent', 14), txt([ZC_B[0] + 1.0, ZC_B[1] - 1.9], `q₂ = ${n(q2)}`, 'accent', 14),
    // the object contact on the plate
    ...[-2.5, -2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2, 2.5].flatMap((k) => [seg([ZC_O[0] + k, -3], [ZC_O[0] + k, 3], 'fixed', 0.5), seg([ZC_O[0] - 3, k], [ZC_O[0] + 3, k], 'fixed', 0.5)]),
    rect(ZC_O[0] - 3, -3, ZC_O[0] + 3, 3, 'fixed', false, 1.5), seg([ZC_O[0] - 3, 0], [ZC_O[0] + 3, 0], 'fixed', 1.6), seg([ZC_O[0], -3], [ZC_O[0], 3], 'fixed', 1.6),
    ...[-2, -1, 1, 2].flatMap((k) => [txt([ZC_O[0] + k, -3.3], String(k), 'fixed', 11), txt([ZC_O[0] - 3.3, k], String(k), 'fixed', 11)]),
    pt(add(ZC_O, [q3, q4]), 'given', 7, '(q₃, q₄)'), txt([ZC_O[0], 3.35], 'plate', 'given', 15),
    // contact angle dial (z₃ = −q₅, not asked)
    circ([-6.9, -2.5], 0.45, 'fixed', false, false, 1.5), arr([-6.9, -2.5], P(q5 * DEG, 0.45, [-6.9, -2.5]), 'fixed', 2), txt([-6.9, -3.25], `q₅ = ${q5}°`, 'fixed', 12),
    txt([-3.9, -2.3], 'z₄ = q₃ − q₁', 'given', 15), txt([-3.9, -3.0], 'z₅ = q₄ + q₂', 'given', 15)),
  widget: () => ({ k: 'point', start: ZC_O, snap: 0.25 }),
  truth: zcT,
  tolerance: 0.2,
  live: (i, p) => (near2(p, add(ZC_O, [i.q3, i.q4]), 0.1) ? [] : [arr(add(ZC_O, [i.q3, i.q4]), p, 'pred', 2)]),
  reveal: (i) => {
    const o = add(ZC_O, [i.q3, i.q4]), m = add(o, [-i.q1, 0]);
    return [truthArrow(o, m, '−q₁'), truthArrow(m, zcT(i), '+q₂'), truthPoint(zcT(i), '(z₄, z₅)')];
  },
  hints: (i) => {
    const o = add(ZC_O, [i.q3, i.q4]);
    return [
      [ring(o, 0.4), ring(add(ZC_B, [i.q1 * 1.2, i.q2 * 1.2]), 0.4)],
      [box([-3.9, -2.65], 3.2, 1.3)],
      [nudge(o, add(o, [-i.q1, 0]), '−q₁')],
      [nudge(o, add(o, [0, i.q2]), '+q₂')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, add(ZC_O, [i.q3 + i.q1, i.q4 + i.q2]), 0.2), hint: () => [note([2.6, -3.45], 'z₄ subtracts q₁', 14)] },
    { test: (p, i) => near2(p, add(ZC_O, [i.q3 - i.q1, i.q4 - i.q2]), 0.2), hint: () => [note([2.6, -3.45], 'z₅ adds q₂', 14)] },
  ],
});

// ═════════════════════════ kinematics.port-constrained-tool ═════════════════════════
// Side view: a wall (skin) at y = 0 with a hole; a straight tool passes through it.
const wall = (cx = 0, role: Role = 'fixed'): El2[] => [rect(-6, -0.25, cx - 0.3, 0.25, role, true, 1), rect(cx + 0.3, -0.25, 6, 0.25, role, true, 1)];
type PortCase = 'hole' | 'sleeve' | 'keyed' | 'pinned';
const PC: Record<PortCase, { keep: number; label: string; why: string }> = {
  hole: { keep: 4, label: 'round hole', why: 'hole = ball + slide' },
  sleeve: { keep: 2, label: 'long sleeve', why: 'sleeve holds direction' },
  keyed: { keep: 3, label: 'keyed slot', why: 'key stops twist' },
  pinned: { keep: 1, label: 'tip in a cup', why: 'tip fixes direction' },
};
const toolDir = (phi: number): V2 => [Math.cos(phi), Math.sin(phi)];
const countFreedoms = defineProbe<{ c: PortCase; phi: number }, number>({
  id: 'kinematics.port-constrained-tool/count-freedoms', concept: 'kinematics.port-constrained-tool', pattern: 'count',
  prompt: 'How many freedoms does the tool keep?', difficulty: 2,
  generate: (r) => ({ c: r.pick(['hole', 'hole', 'sleeve', 'keyed', 'pinned'] as PortCase[]), phi: r.pick([60, 70, 80, 100, 110, 120]) * DEG }),
  scene: ({ c, phi }) => {
    const u = toolDir(phi), H = scale(u, 3), T = scale(u, -2.4), q = perp(u);
    return scene2([-6, -3.6, 6, 3.8], ...wall(),
      txt([-3.6, 0.7], 'wall', 'fixed', 14), txt([-3.6, -1.0], 'inside', 'fixed', 14),
      seg(T, H, 'given', 5), rect(-0.1, -0.1, 0.1, 0.1, 'fixed', false, 0.5),
      c === 'sleeve' ? poly([add(scale(u, -1.2), scale(q, 0.22)), add(scale(u, 1.2), scale(q, 0.22)), add(scale(u, 1.2), scale(q, -0.22)), add(scale(u, -1.2), scale(q, -0.22))], 'accent', 2, true) : circ([0, 0], 0.28, 'accent', false, false, 2.5),
      c === 'keyed' && poly([add(scale(u, -0.15), scale(q, 0.12)), add(scale(u, 0.15), scale(q, 0.12)), add(scale(u, 0.15), scale(q, 0.4)), add(scale(u, -0.15), scale(q, 0.4))], 'accent', 2, true, true),
      c === 'pinned' && arcEl(T, 0.35, phi + 0.5 * PI, phi + 1.5 * PI, 'accent', 3),
      txt([3.8, 2.6], PC[c].label, 'accent', 17), txt([3.8, 1.8], 'free body: 6', 'fixed', 15));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ c }) => PC[c].keep,
  reveal: ({ c, phi }) => {
    const u = toolDir(phi), H = scale(u, 3), q = perp(u), out: El2[] = [truthText([3.8, -2.6], `${PC[c].keep} of 6`, 22)];
    if (c === 'hole' || c === 'keyed') out.push(arcEl([0, 0], 2.6, phi - 0.35, phi + 0.35, 'truth', 3), truthText(add(H, scale(q, 0.9)), '2 pivots', 14));
    if (c !== 'pinned') out.push(truthArrow(add(H, scale(q, -0.5)), add(H, add(scale(q, -0.5), scale(u, 0.6))), 'slide'));
    if (c !== 'keyed') out.push(...spin2(scale(u, 1.6), 1, 0.35, 'truth'));
    return out;
  },
  hints: ({ c, phi }) => {
    const u = toolDir(phi);
    return [
      [ring([0, 0], 0.6)],
      [note([3.8, 1.0], PC[c].why, 14)],
      [note([3.8, 0.3], c === 'sleeve' || c === 'pinned' ? 'no pivots' : 'pivots: 2', 14)],
      [note([3.8, -0.4], c === 'keyed' ? 'slide, no twist' : c === 'pinned' ? 'twist, no slide' : 'twist + slide', 14), ...spin2(scale(u, 1.6), 1, 0.35, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p) => p === 6, hint: () => [note([3.8, -1.3], 'the hole holds it', 14)] },
    { test: (p, { c }) => c === 'hole' && p === 3, hint: () => [note([3.8, -1.3], 'it can twist too', 14)] },
    { test: (p, { c }) => c === 'hole' && p === 2, hint: () => [note([3.8, -1.3], 'it pivots two ways', 14)] },
  ],
});

// 2. The tip must reach T, the axis must pass the hole P: place the handle.
interface PhI { px: number; d: V2; dist: number; L: number }
const phU = ({ d }: PhI): V2 => scale(d, -1);
const phTip = (i: PhI): V2 => add([i.px, 0], scale(i.d, i.dist));
const phT = (i: PhI): V2 => clV(add([i.px, 0], scale(phU(i), i.L - i.dist)));
const placeHandle = defineProbe<PhI, V2>({
  id: 'kinematics.port-constrained-tool/place-handle', concept: 'kinematics.port-constrained-tool', pattern: 'place-point',
  prompt: 'Where must the handle be?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const d = r.pick([[0.6, -0.8], [-0.6, -0.8], [0.8, -0.6], [-0.8, -0.6], [0, -1]] as V2[]);
      const i = { px: r.pick([-1, 0, 1]), d, dist: r.pick([2, 2.5, 3]), L: r.pick([5, 5.5, 6]) };
      const h = phT(i);
      if (Math.abs(h[0]) <= 5 && h[1] <= 4.2 && phTip(i)[1] >= -3.4 && Math.abs(phTip(i)[0]) <= 5.2) return i;
    }
  },
  scene: (i) => scene2([-6, -3.8, 6, 5],
    { k: 'grid', step: 1, role: 'fixed', labels: 1 } as El2,
    ...wall(i.px), circ([i.px, 0], 0.22, 'accent', false, false, 2.5), txt([i.px + 0.7, 0.55], 'hole', 'accent', 14),
    pt(phTip(i), 'accent', 8, 'tip goal'), txt([-4.4, -1.2], 'inside', 'fixed', 14),
    seg([-5.6, 4.4], [-5.6 + i.L * 0.5, 4.4], 'given', 5), txt([-5.6 + i.L * 0.25, 3.9], `tool: ${n(i.L)}`, 'given', 15), txt([-5.6 + i.L * 0.25 + 3.2, 4.4], '(½ scale)', 'fixed', 12)),
  widget: (i) => ({ k: 'point', start: [-4.6, 2.4], snap: 0.1, through: [i.px, 0] }),
  truth: phT,
  tolerance: 0.3,
  reveal: (i) => [seg(phTip(i), phT(i), 'truth', 5), truthPoint(phT(i), 'handle'), truthText([3.4, 4.4], `outside ${n(i.L - i.dist)}`, 16)],
  hints: (i) => [
    [ring([i.px, 0], 0.45), ring(phTip(i), 0.45)],
    [note([3.4, 3.6], 'axis through hole', 15)],
    [seg(phTip(i), add([i.px, 0], scale(phU(i), 4.8)), 'hint', 2, true)],
    [note(add(scale(add([i.px, 0], phTip(i)), 0.5), [1.1, 0]), `inside ${n(i.dist)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near2(p, add([i.px, 0], scale(phU(i), i.L)), 0.3), hint: () => [note([3.4, 2.8], 'part of it is inside', 14)] },
    { test: (p, i) => { const v = sub(p, [i.px, 0]); return norm2(v) > 0.5 && Math.abs(v[0] * phU(i)[1] - v[1] * phU(i)[0]) > 0.4 * norm2(v); }, hint: () => [note([3.4, 2.8], 'the axis passes the hole', 14)] },
  ],
});

// 3. Hand shake h at the handle: the across part flips and scales by inside ÷ outside, the along part passes 1 : 1.
interface TsI { phi: number; Lin: number; a: number; b: number }
const TS_LOUT = 3;
const tsU = ({ phi }: TsI) => toolDir(phi);
const tsTip = (i: TsI) => scale(tsU(i), -i.Lin);
const tsH = (i: TsI) => scale(tsU(i), TS_LOUT);
const tsShake = (i: TsI): V2 => add(scale(tsU(i), i.a), scale(perp(tsU(i)), i.b));
const tsTruthV = (i: TsI): V2 => add(scale(tsU(i), i.a), scale(perp(tsU(i)), (-i.Lin / TS_LOUT) * i.b));
const tsT = (i: TsI): V2 => clV(add(tsTip(i), tsTruthV(i)));
const tipShake = defineProbe<TsI, V2>({
  id: 'kinematics.port-constrained-tool/tip-shake', concept: 'kinematics.port-constrained-tool', pattern: 'place-vector',
  prompt: 'The hand shakes: draw the tip shake.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { phi: r.pick([65, 75, 85, 95, 105, 115]) * DEG, Lin: r.pick([1, 1.5, 2]), a: r.pick([-0.75, -0.5, 0.5, 0.75]), b: r.pick([-1.5, -1.2, 1.2, 1.5]) };
      if (norm2(sub(add(tsTip(i), [1, 0.5]), tsT(i))) > 0.5) return i;
    }
  },
  scene: (i) => {
    const H = tsH(i), T = tsTip(i);
    return scene2([-5.4, -4.4, 5.4, 4.6], ...wall(), circ([0, 0], 0.22, 'accent', false, false, 2.5),
      seg(T, H, 'given', 5), pt(H, 'given', 6, 'hand'), pt(T, 'given', 6, 'tip'),
      arr(H, add(H, tsShake(i)), 'accent', 3, 'h'),
      txt([-3.8, 3.8], `outside ${TS_LOUT}`, 'given', 15), txt([-3.8, -3.0], `inside ${n(i.Lin)}`, 'given', 15), txt([3.6, 3.8], 'shake ×50', 'fixed', 14));
  },
  widget: (i) => ({ k: 'vector', from: tsTip(i), snap: 0.05 }),
  truth: tsT,
  tolerance: 0.22,
  reveal: (i) => {
    const T = tsTip(i), al = scale(tsU(i), i.a);
    return [truthArrow(T, add(T, al), 'along'), truthArrow(add(T, al), tsT(i), 'across'), truthArrow(T, tsT(i))];
  },
  hints: (i) => {
    const H = tsH(i), T = tsTip(i), al = scale(tsU(i), i.a), ac = scale(perp(tsU(i)), i.b);
    return [
      [ring(H, 0.5), ring([0, 0], 0.4)],
      [nudge(H, add(H, al), 'along'), nudge(add(H, al), add(H, add(al, ac)), 'across')],
      [nudge(T, add(T, scale(ac, -1))), note([3.6, -3.0], 'across flips here', 14)],
      [note([3.6, -3.7], `across × ${n(i.Lin)}/${TS_LOUT}`, 14), nudge(T, add(T, al), '1 : 1')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, add(tsTip(i), tsShake(i)), 0.25), hint: () => [note([3.6, 3.0], 'the hole is a pivot', 14)] },
    { test: (p, i) => near2(p, sub(tsTip(i), tsShake(i)), 0.25), hint: () => [note([3.6, 3.0], 'sliding is not flipped', 14)] },
    { test: (p, i) => near2(p, add(tsTip(i), add(scale(tsU(i), i.a), scale(perp(tsU(i)), -i.b))), 0.25), hint: () => [note([3.6, 3.0], 'scale by inside ÷ outside', 14)] },
    { test: (p, i) => near2(p, add(tsTip(i), scale(tsShake(i), -i.Lin / TS_LOUT)), 0.25), hint: () => [note([3.6, 3.0], 'along: no lever', 14)] },
  ],
});

// 4. Equal shakes across and along: which moves the tip more?
interface AaI { phi: number; Lin: number; Lout: number }
const acrossOrAlong = defineProbe<AaI, number>({
  id: 'kinematics.port-constrained-tool/across-or-along', concept: 'kinematics.port-constrained-tool', pattern: 'pick-picture',
  prompt: 'Which hand shake moves the tip more?', difficulty: 2,
  generate: (r) => r.pick([
    { Lin: 1, Lout: 3 }, { Lin: 1.5, Lout: 3 }, { Lin: 1, Lout: 2 }, { Lin: 3, Lout: 1 }, { Lin: 2.5, Lout: 1.25 }, { Lin: 2, Lout: 3 }, { Lin: 3, Lout: 1.5 },
  ].map((x) => ({ ...x, phi: r.pick([70, 80, 100, 110]) * DEG }))),
  scene: ({ phi, Lin, Lout }) => {
    const u = toolDir(phi), H = scale(u, Lout), T = scale(u, -Lin);
    return scene2([-5, -3.8, 5, 3.6], ...wall(), circ([0, 0], 0.22, 'accent', false, false, 2.5), seg(T, H, 'given', 5),
      pt(H, 'given', 6, 'hand'), pt(T, 'given', 6, 'tip'), txt([-3.4, 2.8], `outside ${n(Lout)}`, 'given', 15), txt([-3.4, -2.6], `inside ${n(Lin)}`, 'given', 15));
  },
  widget: ({ phi, Lin, Lout }) => {
    const u = toolDir(phi), H = scale(u, Lout), T = scale(u, -Lin), q = perp(u);
    const cardOf = (d: V2, lab: string) => scene2([-3.8, -3.8, 3.8, 4.8], rect(-3, -0.15, -0.25, 0.15, 'fixed', true, 1), rect(0.25, -0.15, 3, 0.15, 'fixed', true, 1),
      seg(T, H, 'given', 4), arr(H, add(H, scale(d, 1.5)), 'accent', 4), txt([0, -3.4], lab, 'given', 15));
    return { k: 'choice', options: [cardOf(q, 'across'), cardOf(u, 'along')] };
  },
  truth: ({ Lin, Lout }) => (Lin < Lout ? 1 : 0),
  reveal: ({ phi, Lin, Lout }) => {
    const u = toolDir(phi), T = scale(u, -Lin), q = perp(u), r = Lin / Lout;
    const k = 1.5 / Math.max(1, r);
    return [truthArrow(T, add(T, scale(q, -k * r)), `across ×${n(r)}`), truthArrow(T, add(T, scale(u, k)), 'along ×1'), truthText([3.2, -2.6], Lin < Lout ? 'along wins' : 'across wins', 17)];
  },
  hints: ({ Lin, Lout }) => [
    [ring([0, 0], 0.5)],
    [note([3.2, 2.8], 'hole is lever', 14)],
    [note([3.2, 2.1], 'across × inside ÷ outside', 14)],
    [note([3.2, 1.4], `${n(Lin)} ÷ ${n(Lout)} vs 1`, 14)],
  ],
  misconceptions: [
    { test: (p, { Lin, Lout }) => p === 0 && Lin < Lout, hint: () => [note([3.2, 0.6], 'along passes 1 : 1', 14)] },
    { test: (p, { Lin, Lout }) => p === 1 && Lin > Lout, hint: () => [note([3.2, 0.6], 'long inside: lever grows', 14)] },
  ],
});

// ═════════════════════════ kinematics.spherical-wrist ═════════════════════════
// The wrist locks when the tool lies along ± its mount axis. Mark the tilts that keep both out of the work cone.
const MW_C: V2 = [90, 78], MW_R = 48;
const mwRays = (tilt: number, role: Role): El2[] => {
  const u = P((90 - tilt) * DEG, MW_R, [0, 0]);
  return [arr(MW_C, add(MW_C, u), role, 3), arr(MW_C, sub(MW_C, u), role, 3)];
};
const mountTilt = defineProbe<{ a: number }, [number, number]>({
  id: 'kinematics.spherical-wrist/mount-tilt', concept: 'kinematics.spherical-wrist', pattern: 'mark-interval',
  prompt: 'Mark the mount tilts that never lock.', difficulty: 3,
  generate: (r) => ({ a: r.pick([20, 25, 30, 35, 40, 45, 50]) }),
  scene: ({ a }) => scene2([-12, -24, 192, 140],
    { k: 'numberline', from: 0, to: 180, step: 10, labels: true, role: 'fixed' } as El2, txt([194 - 14, -16], 'tilt (°)', 'fixed', 14),
    { k: 'polyline', pts: [MW_C, add(MW_C, P((90 + a) * DEG, MW_R)), ...Array.from({ length: 9 }, (_, j) => add(MW_C, P((90 + a - (2 * a * j) / 8) * DEG, MW_R))), add(MW_C, P((90 - a) * DEG, MW_R))].map(clV), role: 'accent', closed: true, fill: true, width: 1.5, opacity: 0.35 } as El2,
    txt(add(MW_C, [0, MW_R + 9]), 'needed tool dirs', 'accent', 14), txt(add(MW_C, [16, 22]), `${a}°`, 'accent', 14),
    arcEl(MW_C, 16, (90 - a) * DEG, 90 * DEG, 'accent', 1.5), seg(MW_C, add(MW_C, [0, MW_R]), 'fixed', 1, true),
    circ(MW_C, 4, 'given', false, true), txt([28, 120], 'lock: tool ∥ ±mount', 'given', 14)),
  widget: () => ({ k: 'interval', min: 0, max: 180, step: 5 }),
  truth: ({ a }) => [a, 180 - a],
  tolerance: 2.6,
  reveal: ({ a }) => [{ k: 'interval', a, b: 180 - a, y: 0, role: 'truth', openA: true, openB: true } as El2, ...mwRays(a, 'truth'), truthText([150, 120], `${a}° to ${180 - a}°`, 17)],
  hints: ({ a }) => [
    [ring(add(MW_C, [0, MW_R * 0.75]), 9)],
    [...mwRays(0, 'hint'), note([150, 60], 'both ends lock', 14)],
    [...mwRays(a, 'hint'), mark([a, 0])],
    [...mwRays(180 - a, 'hint'), mark([180 - a, 0])],
  ],
  misconceptions: [
    { test: ([lo, hi], { a }) => Math.abs(lo - a) <= 2.6 && hi >= 177, hint: () => [note([150, 100], 'the other end locks too', 14)] },
    { test: ([lo, hi], { a }) => lo <= 3 && Math.abs(hi - a) <= 2.6, hint: () => [note([150, 100], 'keep locks outside cone', 14)] },
  ],
});

// ═════════════════════════ control.feedback-delay ═════════════════════════
const delaySeq = (g: number, d: number, K: number): number[] => {
  const e: number[] = [1];
  for (let k = 0; k < K; k++) e.push(e[k]! - g * (k - d >= 0 ? e[k - d]! : 0));
  return e;
};
// 1. The error dots so far: place the next one.
interface NdI { g: number; d: number; k: number }
const ndE = ({ g, d, k }: NdI) => delaySeq(g, d, k + 1);
const ndT = (i: NdI): V2 => [i.k + 1, cl(ndE(i)[i.k + 1]!)];
const ND_X = (j: number) => j;
const nextDot = defineProbe<NdI, V2>({
  id: 'control.feedback-delay/next-dot', concept: 'control.feedback-delay', pattern: 'place-point',
  prompt: 'Place the next error dot.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [g, d] = r.pick([[0.5, 0], [0.5, 1], [0.8, 1], [0.5, 2], [1.2, 1], [0.8, 2]] as [number, number][]);
      const i = { g: g!, d: d!, k: r.int(2, 6) }, e = ndE(i), t = e[i.k + 1]!;
      if (Math.abs(t) <= 3.2 && Math.abs(t) >= 0.15 && Math.abs(t - e[i.k]!) >= 0.2 && Math.abs(t - 3.2) > 0.3 && e.every((x) => Math.abs(x) <= 3.3)
        && (i.d === 0 || Math.abs(t - e[i.k]! * (1 - i.g)) >= 0.2)) return i;
    }
  },
  scene: (i) => {
    const e = ndE(i).slice(0, i.k + 1);
    return scene2([-1.6, -3.8, 9.6, 4.6],
      arr([-0.5, 0], [8.6, 0], 'fixed', 1.5), arr([-0.5, -3.5], [-0.5, 3.6], 'fixed', 1.5), txt([8.9, -0.45], 'k', 'fixed', 14), txt([-0.5, 3.95], 'e', 'fixed', 14),
      ...[-3, -2, -1, 1, 2, 3].flatMap((y) => [seg([-0.6, y], [8.3, y], 'fixed', 0.5, true), txt([-1.0, y], String(y), 'fixed', 11)]),
      ...e.flatMap((y, j) => [pt([ND_X(j), y], 'given', 6), txt([ND_X(j), y + (y >= 0 ? 0.4 : -0.4)], n(y), 'given', 12)]),
      poly(e.map((y, j) => [ND_X(j), y]), 'given', 1.2),
      seg([i.k + 1, -3.4], [i.k + 1, 3.4], 'ghost', 1.5, true),
      txt([4.4, 4.2], `e(k+1) = e(k) − ${n(i.g)}·e(k−${i.d})`, 'given', 16));
  },
  widget: (i) => ({ k: 'point', start: [i.k + 1, 3.2], snap: 0.05 }),
  truth: ndT,
  judge: (p, i) => { const t = ndT(i), e = Math.abs(p[1] - t[1]); return { ok: Math.abs(p[0] - t[0]) <= 0.35 && e <= 0.12, err: e + Math.abs(p[0] - t[0]) }; },
  reveal: (i) => {
    const d0 = delaySeq(i.g, 0, i.k + 1);
    return [truthPoint(ndT(i), n(ndT(i)[1])), poly(d0.map((y, j) => [ND_X(j), y]), 'truth', 1.5, false, false, true), truthText([7.8, -3.3], 'dashed: no delay', 14)];
  },
  hints: (i) => {
    const e = ndE(i), ek = e[i.k]!, old = i.k - i.d >= 0 ? e[i.k - i.d]! : 0;
    return [
      [ring([i.k, ek], 0.4)],
      [ring([i.k - i.d, old], 0.4), note([i.k - i.d, old + (old >= 0 ? 0.95 : -0.95)], i.d === 0 ? 'this one' : `${i.d} back`, 14)],
      [seg([i.k, ek], [i.k + 1.4, ek], 'hint', 2, true), note([4.4, 3.5], 'late push', 14)],
      [nudge([i.k + 1, ek], [i.k + 1, cl(ek - i.g * old)], `−${n(i.g)}·${n(old)}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.d > 0 && Math.abs(p[1] - ndE(i)[i.k]! * (1 - i.g)) <= 0.12, hint: () => [note([4.4, -3.3], 'use the old error', 14)] },
    { test: (p, i) => { const e = ndE(i); return Math.abs(p[1] - (e[i.k]! + i.g * (i.k - i.d >= 0 ? e[i.k - i.d]! : 0))) <= 0.12; }, hint: () => [note([4.4, -3.3], 'push against the error', 14)] },
  ],
});

// 2. The largest gain that still settles, for delay d.
const LG_T = [2, 1, 0.618];
const LG_K = 24;
const lgTrace = (g: number, d: number, role: Role, x0 = 0.3, sx = 0.28, sy = 0.9, y0 = -0.4): El2 =>
  poly(delaySeq(g, d, LG_K).map((y, j) => [x0 + sx * j, y0 + sy * Math.max(-2.4, Math.min(2.4, y))]), role, 2);
const largestGain = defineProbe<{ d: number }, number>({
  id: 'control.feedback-delay/largest-gain', concept: 'control.feedback-delay', pattern: 'set-value',
  prompt: 'Set the gain where settling stops.', difficulty: 4,
  generate: (r) => ({ d: r.pick([0, 1, 1, 2, 2]) }),
  scene: ({ d }) => scene2([-0.6, -3.2, 7.6, 3.4],
    arr([0.2, -0.4], [7.3, -0.4], 'fixed', 1.5), arr([0.2, -2.8], [0.2, 2.3], 'fixed', 1.5), txt([7.4, -0.85], 'k', 'fixed', 13), txt([0.6, 2.6], 'e', 'fixed', 13),
    lgTrace(0.3, d, 'fixed'), txt([5.4, 1.0], 'g = 0.3: settles', 'fixed', 13),
    txt([3.8, 3.0], `e(k+1) = e(k) − g·e(k−${d})`, 'given', 16), txt([3.8, 2.2], `delay d = ${d}`, 'accent', 17)),
  widget: () => ({ k: 'value', min: 0, max: 2.5, step: 0.01, start: 0, display: 'slider' }),
  truth: ({ d }) => LG_T[d]!,
  tolerance: 0.05,
  // the error trace for the learner's gain: it rings down below the edge and grows above it
  live: ({ d }, p) => (p > 0.01 ? [lgTrace(Math.min(2.4, p), d, 'pred')] : []),
  reveal: ({ d }) => [lgTrace(LG_T[d]!, d, 'truth'), lgTrace(Math.min(2.4, LG_T[d]! * 1.15), d, 'truth'), truthText([5.4, -2.6], `g = ${n(LG_T[d]!, 3)}: edge`, 15)],
  hints: ({ d }) => [
    [box([3.8, 2.2], 2.6, 0.7)],
    [note([5.4, 0.3], 'more delay, smaller g', 13)],
    [note([5.4, -1.3], d === 0 ? 'e × (1 − g)' : d === 1 ? 'between 0.5 and 1.5' : 'between 0.3 and 1', 13)],
    [lgTrace(Math.min(2.4, LG_T[d]! * 1.3), d, 'hint'), note([5.4, -2.0], `g = ${n(Math.min(2.4, LG_T[d]! * 1.3), 2)}: grows`, 13)],
  ],
  misconceptions: [
    { test: (p, { d }) => d > 0 && Math.abs(p - 2) <= 0.05, hint: () => [note([3.8, -2.9], 'delay lowers the limit', 14)] },
    { test: (p, { d }) => d === 0 && Math.abs(p - 1) <= 0.05, hint: () => [note([3.8, -2.9], 'overshoot still shrinks', 14)] },
  ],
});

// 3. A rover sees a rock; the one-way signal takes D minutes. When does home's correction arrive?
interface RvI { t0: number; D: number; s: number; v: number }
const rvT = ({ t0, D }: RvI) => t0 + 2 * D;
const roverReply = defineProbe<RvI, number>({
  id: 'control.feedback-delay/rover-reply', concept: 'control.feedback-delay', pattern: 'place-point',
  prompt: 'When does the steering reply arrive?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { t0: r.pick([2, 4, 6, 8]), D: r.pick([5, 6, 8, 10, 12, 15, 20]), s: r.pick([20, 30, 40, 60]), v: r.pick([5, 10]) };
      if (rvT(i) <= 58 && i.s / i.v < 2 * i.D && rvT(i) !== 30) return i;
    }
  },
  scene: (i) => scene2([-3, -9, 63, 30],
    { k: 'numberline', from: 0, to: 60, step: 5, labels: true, role: 'fixed' } as El2, txt([60, -6.5], 'minutes', 'fixed', 13),
    pt([i.t0, 0], 'accent', 7, 'sees rock'),
    circ([6, 20], 4, 'given', false, true), txt([6, 13.5], 'home', 'given', 14),
    circ([52, 20], 3, 'accent', false, true), txt([52, 13.5], 'rover', 'accent', 14),
    seg([11, 21.5], [48, 21.5], 'fixed', 1.5, true), txt([29.5, 25.5], `signal: ${i.D} min`, 'given', 15),
    txt([29.5, 16.5], `rock ${i.s} m ahead`, 'given', 14), txt([29.5, 11.5], `speed ${i.v} m/min`, 'given', 14)),
  widget: () => ({ k: 'value', min: 0, max: 60, step: 1, start: 0, display: 'numberline' }),
  truth: rvT,
  reveal: (i) => [{ k: 'interval', a: i.t0, b: rvT(i), y: 2.5, role: 'truth' } as El2, truthPoint([rvT(i), 0], `${rvT(i)}`),
    { k: 'bar', x: i.t0 + i.s / i.v, h: 6, w: 0.8, role: 'truth' } as El2, truthText([i.t0 + i.s / i.v, 8], 'rock hit', 14)],
  hints: (i) => [
    [ring([i.t0, 0], 2)],
    [note([29.5, 6.5], 'report goes home', 14)],
    [nudge([i.t0, 3], [i.t0 + i.D, 3], `+${i.D}`)],
    [note([29.5, 3.5], 'reply comes back', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.t0 + i.D, hint: () => [note([45, -6.5], 'the reply travels too', 14)] },
    { test: (p, i) => p === 2 * i.D, hint: (i) => [note([45, -6.5], `start at ${i.t0}`, 14)] },
  ],
});

// ═════════════════════════ control.teleoperation ═════════════════════════
const TELE: { tiles: string[] }[] = [
  { tiles: ['sensors measure', 'link home', 'surgeon sees, feels', 'glove reads hand', 'small hands copy'] },
  { tiles: ['camera, force sensor', 'cable up', 'pilot sees, feels', 'hand moves stick', 'arm copies'] },
  { tiles: ['rover sensors', 'radio home', 'driver sees', 'driver steers', 'rover motors'] },
];
const orderLoop = defineProbe<{ sc: number; shown: number[] }, number[]>({
  id: 'control.teleoperation/order-loop', concept: 'control.teleoperation', pattern: 'order-steps',
  prompt: 'Order the loop, starting at the sensors.', difficulty: 2,
  generate: (r) => {
    for (;;) { const shown = r.shuffle([0, 1, 2, 3, 4]); if (shown.some((x, k) => x !== k) && shown[0] !== 0) return { sc: r.int(0, 2), shown }; }
  },
  scene: () => scene2([-6, -3, 6, 3],
    rect(-5.6, -1.4, -2.2, 1.4, 'given', false, 2), txt([-3.9, 1.9], 'home', 'given', 16), circ([-3.9, 0], 0.5, 'given', false, true),
    rect(2.2, -1.4, 5.6, 1.4, 'accent', false, 2), txt([3.9, 1.9], 'remote site', 'accent', 16), circ([3.9, 0], 0.5, 'accent', false, false, 2.5),
    arr([-2, 0.7], [2, 0.7], 'fixed', 2), arr([2, -0.7], [-2, -0.7], 'fixed', 2)),
  widget: ({ sc, shown }) => ({ k: 'order', tiles: shown.map((k) => TELE[sc]!.tiles[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3, 4].map((k) => shown.indexOf(k)),
  reveal: ({ sc }) => {
    const at: V2[] = [[3.9, -2.0], [0, -1.25], [-3.9, -2.0], [-3.9, 2.55], [0, 1.25]];
    return TELE[sc]!.tiles.map((t, k) => truthText(at[k]!, `${k + 1} ${t}`, 14));
  },
  hints: () => [
    [ring([3.9, 0], 0.9)],
    [note([0, -1.3], 'measure, then send', 14)],
    [note([0, 1.3], 'person closes loop', 14)],
    [nudge([-3.9, -1.5], [-3.9, -2.2], 'hand moves'), note([3.9, -2.3], 'then copied', 14)],
  ],
  misconceptions: [
    { test: (p, { shown }) => p.indexOf(shown.indexOf(2)) < p.indexOf(shown.indexOf(1)), hint: () => [note([0, 2.6], 'send before seeing', 14)] },
  ],
});

// 2. Motion scaling: the hand moves v at home, the remote tip moves s·v.
interface StI { s: number; w: V2 }
const ST_H: V2 = [-4.2, 0], ST_R: V2 = [4.2, 0];
const stV = ({ s, w }: StI): V2 => scale(w, 1 / s);
const stT = (i: StI): V2 => clV(add(ST_R, i.w));
const scaledTip = defineProbe<StI, V2>({
  id: 'control.teleoperation/scaled-tip', concept: 'control.teleoperation', pattern: 'place-point',
  prompt: 'Where does the remote tip go?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const s = r.pick([0.5, 0.25, 1 / 3]), step = s === 1 / 3 ? 1 / 3 : 0.25;
      const w: V2 = [cl(step * r.int(-4, 4)), cl(step * r.int(-4, 4))];
      const v = scale(w, 1 / s);
      if (norm2(w) >= 0.5 && Math.abs(v[0]) <= 3.4 && Math.abs(v[1]) <= 3.2 && Math.abs(w[0]) <= 1.8) return { s, w };
    }
  },
  scene: (i) => {
    const v = stV(i), h0 = sub(ST_H, scale(v, 0.5));
    return scene2([-8.2, -4.2, 8.2, 4.4],
      { k: 'grid', step: 0.5, role: 'fixed', opacity: 0.3 } as El2, seg([0, -4.2], [0, 4.2], 'fixed', 3),
      txt([-4.2, 3.95], 'home hand', 'given', 15), txt([4.2, 3.95], 'remote tool', 'accent', 15),
      pt(h0, 'given', 6), arr(h0, add(h0, v), 'given', 3, 'v'), pt(ST_R, 'accent', 7, 'tip'),
      txt([4.2, -3.6], `scale ${i.s === 1 / 3 ? '1/3' : n(i.s)}`, 'accent', 17));
  },
  widget: () => ({ k: 'point', start: ST_R, snap: 1 / 12 }),
  truth: stT,
  tolerance: 0.2,
  reveal: (i) => [truthArrow(ST_R, stT(i)), truthPoint(stT(i))],
  hints: (i) => {
    const v = stV(i), h0 = sub(ST_H, scale(v, 0.5));
    return [
      [ring(h0, 0.5), ring(add(h0, v), 0.5)],
      [nudge(ST_R, add(ST_R, scale(normalize(v) as unknown as V2, 0.8)), 'same way')],
      [note([4.2, -2.9], 'smaller copy', 14)],
      [nudge(ST_R, add(ST_R, [i.w[0], 0]), `${n(v[0])} × ${i.s === 1 / 3 ? '1/3' : n(i.s)}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, add(ST_R, stV(i)), 0.25), hint: () => [note([4.2, 3.3], 'scaled down first', 14)] },
    { test: (p, i) => near2(p, sub(ST_R, i.w), 0.25), hint: () => [note([4.2, 3.3], 'same direction as hand', 14)] },
  ],
});

// 3. Which loops let the operator feel how hard the gripper squeezes?
type Chan = 'video' | 'force' | 'sound' | 'force-out';
const LOOPS: Chan[][] = [['video'], ['video', 'force'], ['force'], ['video', 'sound'], ['video', 'force-out'], ['sound', 'force'], ['video', 'sound', 'force']];
const loopCard = (ch: Chan[]) => scene2([-3.2, -2.2, 3.2, 2.2],
  rect(-3, -1.7, -1.4, 1.1, 'given', false, 1.5), txt([-2.2, 1.55], 'home', 'given', 13),
  rect(1.4, -1.7, 3, 1.1, 'accent', false, 1.5), txt([2.2, 1.55], 'remote', 'accent', 13),
  arr([-1.3, 0.6], [1.3, 0.6], 'given', 2, 'motion'),
  ...ch.map((c, k): El2 => c === 'force-out' ? arr([-1.3, -0.15 - 0.55 * k], [1.3, -0.15 - 0.55 * k], 'accent', 2, 'force') : arr([1.3, -0.15 - 0.55 * k], [-1.3, -0.15 - 0.55 * k], 'accent', 2, c)));
const feelPush = defineProbe<{ ids: number[] }, number[]>({
  id: 'control.teleoperation/feel-push', concept: 'control.teleoperation', pattern: 'pick-picture',
  prompt: 'Which loops let the operator feel the squeeze?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const ids = r.shuffle(LOOPS.map((_, k) => k)).slice(0, 4), f = ids.filter((k) => LOOPS[k]!.includes('force')).length;
      if (f >= 1 && f <= 3) return { ids };
    }
  },
  scene: () => scene2([-6, -3, 6, 3],
    rect(-1.6, -0.6, 1.6, 0.6, 'fixed', false, 1.5), seg([-1.6, 0], [-0.75, 0], 'accent', 5), seg([1.6, 0], [0.75, 0], 'accent', 5),
    circ([0, 0], 0.55, 'given', false, false, 2), txt([0, 1.3], 'gripper on egg', 'given', 15), txt([0, -1.5], 'how hard?', 'accent', 16)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => loopCard(LOOPS[k]!)) }),
  truth: ({ ids }) => ids.map((k, i) => (LOOPS[k]!.includes('force') ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([0, -2.5], ids.map((k, i) => (LOOPS[k]!.includes('force') ? LET(i) : '')).filter(Boolean).join(' · '), 22)],
  hints: () => [
    [ring([0, 0], 1.0)],
    [note([-4, 2.3], 'feel = force', 14)],
    [note([-4, 1.6], 'pictures only show', 14)],
    [note([-4, 0.9], 'arrow points home', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => LOOPS[ids[i]!]!.includes('force-out')), hint: () => [note([4, 2.3], 'force must come home', 14)] },
    { test: (p, { ids }) => p.some((i) => !LOOPS[ids[i]!]!.includes('force') && !LOOPS[ids[i]!]!.includes('force-out')), hint: () => [note([4, 2.3], 'seeing is not feeling', 14)] },
  ],
});

// ═════════════════════════ physics.scaling-laws ═════════════════════════
// 1. A cube shrinks by k: grip (∝ area) over weight (∝ volume) grows by k.
interface SrI { R0: number; k: number }
const cube = (c: P2, s: number, role: Role, fill = false): El2[] => {
  const d: V2 = [0.35 * s, 0.25 * s];
  return [rect(c[0]!, c[1]!, c[0]! + s, c[1]! + s, role, fill, 2), poly([[c[0]!, c[1]! + s], add([c[0]!, c[1]! + s], d), add([c[0]! + s, c[1]! + s], d), [c[0]! + s, c[1]! + s]], role, 2),
    poly([[c[0]! + s, c[1]!], add([c[0]! + s, c[1]!], d), add([c[0]! + s, c[1]! + s], d)], role, 2)];
};
const shrinkRatio = defineProbe<SrI, number>({
  id: 'physics.scaling-laws/shrink-ratio', concept: 'physics.scaling-laws', pattern: 'set-value',
  prompt: 'Set the new grip-to-weight ratio.', difficulty: 3,
  generate: (r) => {
    for (;;) { const i = { R0: r.pick([0.5, 1, 2]), k: r.pick([2, 3, 4, 5, 10]) }; if (i.R0 * i.k <= 20 && i.R0 * i.k !== 1) return i; }
  },
  scene: ({ R0, k }) => scene2([-6, -3.2, 6, 3.4],
    ...cube([-5.2, -2.2], 3.2, 'given'), ...cube([1.4, -2.2], 3.2 / k, 'accent', true),
    txt([-3.6, 2.2], `grip ÷ weight = ${n(R0)}`, 'given', 15), txt([2.2, 2.2], `side ÷ ${k}`, 'accent', 16),
    arr([-1.2, -0.6], [0.8, -0.6], 'fixed', 2), txt([3.4, -2.8], 'grip ∝ area', 'fixed', 13), txt([3.4, 0.9], 'weight ∝ volume', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ R0, k }) => R0 * k,
  reveal: ({ R0, k }) => [truthText([2.2, 1.5], `${n(R0)} × ${k}³ ÷ ${k}² = ${n(R0 * k)}`, 16)],
  hints: ({ k }) => [
    [box([-3.6, 2.2], 4.4, 0.7)],
    [...Array.from({ length: k - 1 }, (_, j) => seg([-5.2 + (3.2 * (j + 1)) / k, -2.2], [-5.2 + (3.2 * (j + 1)) / k, 1.0], 'hint', 1)),
      ...Array.from({ length: k - 1 }, (_, j) => seg([-5.2, -2.2 + (3.2 * (j + 1)) / k], [-2.0, -2.2 + (3.2 * (j + 1)) / k], 'hint', 1)), note([-3.6, -2.75], `area ÷ ${k * k}`, 14)],
    [note([3.4, 0.3], `weight ÷ ${k ** 3}`, 14)],
    [note([3.4, -0.4], 'grip loses less', 14)],
  ],
  misconceptions: [
    { test: (p, { R0, k }) => Math.abs(p - R0 / k) < 0.25, hint: () => [note([0, -3.0], 'weight shrinks faster', 14)] },
    { test: (p, { R0, k }) => Math.abs(p - Math.min(20, R0 * k * k)) < 0.25 && R0 * k * k <= 20, hint: () => [note([0, -3.0], 'grip shrinks too: k²', 14)] },
    { test: (p, { R0 }) => Math.abs(p - R0) < 0.25, hint: () => [note([0, -3.0], 'they shrink differently', 14)] },
  ],
});

// 2. Sketch F₁ / F₂ against size L for F₁ ∝ L², F₂ ∝ L³ or L⁴.
interface RsI { c: number; p: 3 | 4 }
const RS_A = 0.6, RS_B = 4, RS_S = 30;
const rsF = ({ c, p }: RsI) => (L: number) => c / L ** (p - 2);
const rsXs = Array.from({ length: RS_S }, (_, j) => RS_A + ((RS_B - RS_A) * j) / (RS_S - 1));
const rsTruth = (i: RsI) => rsXs.map((L) => cl(rsF(i)(L)));
const rmsOf = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const ratioSketch = defineProbe<RsI, number[]>({
  id: 'physics.scaling-laws/ratio-sketch', concept: 'physics.scaling-laws', pattern: 'sketch-curve',
  prompt: 'Sketch F₁ ÷ F₂ against size L.', difficulty: 3,
  generate: (r) => r.pick([{ c: 1, p: 3 }, { c: 2, p: 3 }, { c: 1.5, p: 3 }, { c: 1, p: 4 }, { c: 1.2, p: 4 }] as RsI[]),
  scene: (i) => scene2([-0.6, -0.8, 4.6, 4.0],
    arr([0, 0], [4.4, 0], 'fixed', 1.5), arr([0, 0], [0, 3.8], 'fixed', 1.5), txt([4.4, -0.4], 'L', 'fixed', 14), txt([0.55, 3.8], 'F₁ ÷ F₂', 'fixed', 13),
    ...[1, 2, 3, 4].flatMap((x) => [seg([x, -0.06], [x, 0.06], 'fixed', 1.5), txt([x, -0.35], String(x), 'fixed', 12)]),
    ...[1, 2, 3].flatMap((y) => [seg([-0.06, y], [0.06, y], 'fixed', 1.5), txt([-0.3, y], String(y), 'fixed', 12)]),
    pt([1, i.c], 'accent', 7, `${n(i.c)} at L = 1`), txt([3.2, 3.5], 'F₁ ∝ L²', 'given', 15), txt([3.2, 3.0], `F₂ ∝ L${i.p === 3 ? '³' : '⁴'}`, 'given', 15)),
  widget: () => ({ k: 'sketch', from: RS_A, to: RS_B, samples: RS_S, yMin: 0, yMax: 3.5 }),
  truth: rsTruth,
  tolerance: 0.25,
  reveal: (i) => [curveEl(rsF(i), RS_A, RS_B, 'truth', 3), truthText([3.0, 2.2], i.p === 3 ? `${n(i.c)}/L` : `${n(i.c)}/L²`, 17)],
  hints: (i) => [
    [ring([1, i.c], 0.3)],
    [note([3.0, 2.4], 'smaller L: bigger', 14)],
    [mark([2, cl(rsF(i)(2))], `L = 2`)],
    [mark([0.7, cl(Math.min(3.5, rsF(i)(0.7)))]), mark([4, cl(rsF(i)(4))])],
  ],
  misconceptions: [
    { test: (p, i) => rmsOf(p, rsTruth(i)) > 0.25 && rmsOf(p, rsXs.map((L) => Math.min(3.5, i.c * L ** (i.p - 2)))) < 0.42, hint: () => [note([3.0, 1.5], 'small things: ratio grows', 14)] },
    { test: (p, i) => i.p === 4 && rmsOf(p, rsTruth(i)) > 0.25 && rmsOf(p, rsXs.map((L) => Math.min(3.5, i.c / L))) < 0.25, hint: () => [note([3.0, 1.5], 'L⁴ over L²: 1/L²', 14)] },
  ],
});

// 3. Two force laws c₁L² and c₂L⁴: the size where they tie.
const TIE = [[4, 1], [9, 1], [1, 4], [9, 4], [25, 4], [16, 4], [1, 1], [36, 4]] as const;
const tieL = ({ c1, c2 }: { c1: number; c2: number }) => cl(Math.sqrt(c1 / c2));
const tieSize = defineProbe<{ c1: number; c2: number }, number>({
  id: 'physics.scaling-laws/tie-size', concept: 'physics.scaling-laws', pattern: 'set-value',
  prompt: 'At what size do the forces tie?', difficulty: 3,
  generate: (r) => { const [c1, c2] = r.pick(TIE); return { c1, c2 }; },
  scene: ({ c1, c2 }) => scene2([-6, -3.2, 6, 3.2],
    txt([-3, 2.4], `F₁ = ${c1} L²`, 'given', 20), txt([3, 2.4], `F₂ = ${c2} L⁴`, 'accent', 20),
    { k: 'bar', x: -3, h: cl(Math.min(2.6, c1 / 10)), w: 0.8, y0: -2.4, role: 'given' } as El2, { k: 'bar', x: 3, h: cl(Math.min(2.6, c2 / 10)), w: 0.8, y0: -2.4, role: 'accent' } as El2,
    seg([-5, -2.4], [5, -2.4], 'fixed', 1.5), txt([0, -2.9], 'at L = 1', 'fixed', 14)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: tieL,
  reveal: (i) => {
    // L from 0 to 2L* across x ∈ [−5, 5]; the tie sits at x = 0, height −0.6
    const Ls = tieL(i), Fs = i.c1 * Ls * Ls, Lx = (x: number) => ((x + 5) / 10) * 2 * Ls, Y = (F: number) => cl(Math.min(1.6, -2.4 + (1.8 * F) / Fs));
    return [curveEl((x) => Y(i.c1 * Lx(x) ** 2), -5, 5, 'truth', 2.5), curveEl((x) => Y(i.c2 * Lx(x) ** 4), -5, 5, 'truth', 2.5),
      truthPoint([0, -0.6]), truthText([0, 1.9], `L = √(${i.c1}/${i.c2}) = ${n(Ls)}`, 18), truthText([-3.4, -1.1], 'smaller: F₁ wins', 14), truthText([3.4, 0.4], 'larger: F₂ wins', 14)];
  },
  hints: (i) => [
    [box([0, 2.4], 9, 0.8)],
    [note([0, 1.4], `${i.c1}L² = ${i.c2}L⁴`, 16)],
    [note([0, 0.6], 'divide both by L²', 15)],
    [note([0, -0.2], `L² = ${i.c1} ÷ ${i.c2}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.c1 !== i.c2 && Math.abs(p - i.c1 / i.c2) < 0.13, hint: () => [note([0, -1.0], 'that is L²', 14)] },
    { test: (p, i) => i.c1 !== i.c2 && Math.abs(p - Math.sqrt(i.c2 / i.c1)) < 0.13, hint: () => [note([0, -1.0], 'flip the ratio', 14)] },
  ],
});

export const probes = [
  rescaleCantUntwist, pickBasis, quatBracket, zCoordinates,
  countFreedoms, placeHandle, tipShake, acrossOrAlong, mountTilt,
  nextDot, largestGain, roverReply, orderLoop, scaledTip, feelPush,
  shrinkRatio, ratioSketch, tieSize,
];
