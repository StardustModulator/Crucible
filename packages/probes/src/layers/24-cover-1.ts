// Coverage, part 1: book ideas that a concept's gist states but no probe trained yet.
//   arith.decimals              — a fraction p/d as hundredths (from-fraction)
//   arith.absolute-value        — |a − b| is the gap between a and b, across 0 too (gap-across-zero)
//   algebra.quadratics          — the bottom of x² + bx + c sits halfway between x = 0 and x = −b (vertex-standard)
//   calculus.derivative-rules   — (c·xⁿ)′ = c·n·xⁿ⁻¹ at a point (power-slope)
//   calculus.matrix-product-rule — d/dt(Rp) = Ṙp + Rṗ: turn part plus own motion (carried-slider, stretch-corner)
//   ode.phase-portraits         — a whole motion is one curve, rest is one dot (motion-to-curve)
//   calculus.homeomorphism      — wrapping [0, 1) round a ring: continuous, one-to-one, onto, but the inverse tears
//   dynamics.solid-inertia      — ellipsoid: I = m(b² + c²)/5 about the a-axis (ellipsoid-axis)
//   lie.work-volume             — V_M = reach shell × vol SO(3); as a share of the bound, 1 − (h/L_M)³ (shell-share)
//   lie.volume-pullback         — a curved map's factor is det J at the point: r for polar coordinates (polar-factor)
//   rigid.twist-to-screw        — with ω ≠ 0 the magnitude is ‖ω‖, whatever v is (magnitude)
//   rigid.log-se3               — a transform that turns and lifts: v = −ω × c + (d/θ)ω (screw-v)
import {
  defineProbe, scene2, scene3, ring, note, nudge, mark, bracket, hops, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Scene3,
} from '../kit.ts';
import { homog, rotZ, expTwist, logSE3, screwTwist, transOf, cross, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type P2 = readonly number[];
const vv = (a: P2): V2 => [a[0]!, a[1]!];
const txt = (at: P2, text: string, role: Role = 'given', size = 17): El2 => ({ k: 'text', at: vv(at), text, role, size });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El2 =>
  ({ k: 'segment', a: vv(a), b: vv(b), role, width, ...(dash ? { dash } : {}) });
const arr = (from: P2, to: P2, role: Role = 'given', width = 2.5, label?: string): El2 =>
  ({ k: 'arrow', from: vv(from), to: vv(to), role, width, ...(label ? { label } : {}) });
const pt = (at: P2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at: vv(at), role, size, ...(label ? { label } : {}) });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false, fill = false, width = 2): El2 =>
  ({ k: 'circle', c: vv(c), r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcEl = (c: P2, r: number, a0: number, a1: number, role: Role = 'given', width = 2, label?: string): El2 =>
  ({ k: 'arc', c: vv(c), r, a0, a1, role, width, ...(label ? { label } : {}) });
const poly = (pts: readonly P2[], role: Role = 'given', width = 2, closed = false, fill = false, dash = false): El2 =>
  ({ k: 'polyline', pts: pts.map(vv), role, width, closed, fill, ...(dash ? { dash } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = false, width = 2, dash = false): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, true, fill, dash);
const prm = (f: (s: number) => V2, from: number, to: number, role: Role = 'given', width = 2.5): El2 => ({ k: 'param', f, from, to, role, width });
const P = (t: number, r = 1, c: P2 = [0, 0]): V2 => [c[0]! + r * Math.cos(t), c[1]! + r * Math.sin(t)];
const perp = (u: P2): V2 => [-u[1]!, u[0]!];
const add = (a: P2, b: P2): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub = (a: P2, b: P2): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const scale = (a: P2, k: number): V2 => [a[0]! * k, a[1]! * k];
const norm2 = (a: P2) => Math.hypot(a[0]!, a[1]!);
const near2 = (a: P2, b: P2, tol = 0.25) => norm2(sub(a, b)) <= tol;
const lin = (a: number, b: number, k: number) => Array.from({ length: k }, (_, j) => a + ((b - a) * j) / (k - 1));
const sgn = (x: number) => (x < 0 ? '−' : '+');
const circlePts = (c: P2, r: number, k = 72): V2[] => lin(0, 2 * PI, k + 1).slice(0, k).map((t) => P(t, r, c));

// ═════════════════════════ arith.decimals ═════════════════════════
// p of d equal parts of a strip from 0 to 1: which decimal is that?
interface FracI { p: number; d: number }
const DL = 10;
const fracBar = (d: number, p: number, role: Role, shade: Role): El2[] => [
  ...Array.from({ length: p }, (_, k) => rect((k * DL) / d, 0.4, ((k + 1) * DL) / d, 1.3, shade, true, 1)),
  ...Array.from({ length: d }, (_, k) => rect((k * DL) / d, 0.4, ((k + 1) * DL) / d, 1.3, role, false, 1.5)),
];
const fromFraction = defineProbe<FracI, number>({
  id: 'arith.decimals/from-fraction', concept: 'arith.decimals', pattern: 'set-value', prompt: 'Which decimal is the shaded part?', difficulty: 2,
  generate: (r) => { const d = r.pick([2, 4, 5, 20, 25, 4, 5, 20]); return { d, p: r.int(1, d - 1) }; },
  scene: ({ p, d }) => scene2([-0.8, -1.8, DL + 0.8, 2.8],
    seg([0, 0], [DL, 0], 'fixed', 2), txt([0, -0.45], '0', 'fixed', 16), txt([DL, -0.45], '1', 'fixed', 16),
    ...fracBar(d, p, 'given', 'accent'), txt([DL / 2, 2.2], `${p}/${d} of the strip`, 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: ({ p, d }) => Number((p / d).toFixed(10)),
  tolerance: 0.004,
  reveal: ({ p, d }) => [
    ...Array.from({ length: 11 }, (_, k) => seg([k, -0.15], [k, 0.15], 'truth', 1.5)),
    seg([0, 0.05], [(p * DL) / d, 0.05], 'truth', 4),
    truthText([DL / 2, -1.2], `${p}/${d} = ${(p * 100) / d}/100 = ${n(p / d)}`, 18),
  ],
  hints: ({ p, d }) => [
    [rect(0, 0.3, DL / d, 1.4, 'hint', false, 2.5)],
    [note([DL / 2, -1.2], `1 part = ${100 / d}/100`)],
    [...Array.from({ length: 11 }, (_, k) => seg([k, -0.2], [k, 0.2], 'hint', 1.5)), bracket(Math.floor((10 * p) / d), Math.floor((10 * p) / d) + 1, -0.7)],
    [note([DL / 2, -1.7], `${p} × ${100 / d} hundredths`)],
  ],
  misconceptions: [
    { test: (v, { p, d }) => Math.abs(v - p / 10) < 0.004 && d !== 10, hint: ({ d }) => [note([DL / 2, -1.2], `${d} parts, not tenths`)] },
    { test: (v, { p, d }) => Math.abs(v - Number(`0.${p}${d}`)) < 0.004, hint: () => [note([DL / 2, -1.2], 'divide p by d')] },
    { test: (v, { p, d }) => Math.abs(v - (d - p) / d) < 0.004 && 2 * p !== d, hint: () => [note([DL / 2, -1.2], 'only the shaded part')] },
  ],
});

// ═════════════════════════ arith.absolute-value ═════════════════════════
// The gap between two points, one of them negative: |a − b|.
interface GapI { a: number; b: number }
const gapAcrossZero = defineProbe<GapI, number>({
  id: 'arith.absolute-value/gap-across-zero', concept: 'arith.absolute-value', pattern: 'set-value', prompt: 'How far apart are a and b?', difficulty: 2,
  generate: (r) => {
    const a = r.int(-9, -1);
    let b = r() < 0.75 ? r.int(1, 9) : r.int(-9, -1);
    while (b === a) b = r.int(-9, -1);
    return { a, b };
  },
  scene: ({ a, b }) => scene2([-10.8, -2.2, 10.8, 2.8],
    { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed', labels: true },
    pt([a, 0], 'accent', 9, 'a'), pt([b, 0], 'accent', 9, 'b'),
    txt([-6.5, 2.3], `a = ${n(a)}, b = ${n(b)}`, 'given', 18), txt([6, 2.3], '|a − b| = ?', 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: ({ a, b }) => Math.abs(a - b),
  reveal: ({ a, b }) => [{ k: 'interval', a: Math.min(a, b), b: Math.max(a, b), y: 0.7, role: 'truth' },
    truthText([0, -1.6], `|${n(a)} − (${n(b)})| = ${Math.abs(a - b)}`, 18)],
  hints: ({ a, b }) => {
    const lo = Math.min(a, b), hi = Math.max(a, b);
    return [
      [ring([a, 0], 0.5), ring([b, 0], 0.5)],
      [note([0, 1.6], 'the gap between')],
      b > 0
        ? [{ k: 'interval', a, b: 0, y: 0.7, role: 'hint' }, { k: 'interval', a: 0, b, y: 1.0, role: 'hint' }, note([a / 2, 1.3], '|a|', 15), note([b / 2, 1.6], '|b|', 15)]
        : [bracket(lo, hi, 0.7)],
      [...hops(lo, 1, Math.min(hi - lo, 3), 'hint'), note([lo + 1.5, -1.6], 'count unit hops', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => p === Math.abs(Math.abs(a) - Math.abs(b)) && p !== Math.abs(a - b), hint: () => [note([0, -1.6], 'count across 0 too')] },
    { test: (p, { a, b }) => p === Math.abs(a + b) && p !== Math.abs(a - b), hint: () => [note([0, -1.6], 'a minus b, not plus')] },
  ],
});

// ═════════════════════════ algebra.quadratics ═════════════════════════
// y = x² + bx + c: y(0) = y(−b) = c, so the bottom sits halfway, at x = −b/2.
interface VsI { b: number; c: number }
const qf = ({ b, c }: VsI) => (x: number) => x * x + b * x + c;
const qVertex = ({ b, c }: VsI): V2 => [-b / 2, c - (b * b) / 4];
const vertexStandard = defineProbe<VsI, V2>({
  id: 'algebra.quadratics/vertex-standard', concept: 'algebra.quadratics', pattern: 'place-point', prompt: 'Mark the lowest point of this parabola.', difficulty: 3,
  generate: (r) => { for (;;) { const b = r.pick([-4, -2, 2, 4]), c = r.int(-3, 3); if (c - (b * b) / 4 >= -5) return { b, c }; } },
  scene: ({ b, c }) => scene2([-6.5, -5.5, 6.5, 7.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    txt([-3.3, 6.6], `y = x² ${sgn(b)} ${Math.abs(b)}x${c === 0 ? '' : ` ${sgn(c)} ${Math.abs(c)}`}`, 'given', 20)),
  widget: () => ({ k: 'point', start: [4.5, 5], snap: 0.5 }),
  truth: qVertex,
  reveal: (i) => {
    const v = qVertex(i);
    return [{ k: 'curve', f: qf(i), from: -6.4, to: 6.4, role: 'truth', width: 2.5 },
      seg([0, i.c], [-i.b, i.c], 'truth', 2, true), seg([v[0], i.c], v, 'truth', 2, true), truthPoint(v, `(${n(v[0])}, ${n(v[1])})`)];
  },
  hints: ({ b, c }) => [
    [ring([0, c], 0.45), note([3.6, c + 0.45], 'x = 0: y = c', 15)],
    [mark([-b, c], 'same height')],
    [seg([-b / 2, -5.3], [-b / 2, 7.2], 'hint', 2, true), note([-b / 2, -4.8], 'halfway', 15)],
    [nudge([-b / 2, c], [-b / 2, c - 1], `− ${(b / 2) ** 2}`)],
  ],
  misconceptions: [
    { test: (p, i) => near2(p, [i.b / 2, qVertex(i)[1]]), hint: () => [note([3, -4.8], 'check the sign of x')] },
    { test: (p, i) => near2(p, [-i.b / 2, i.c]), hint: () => [note([3, -4.8], 'it dips below c')] },
    { test: (p, i) => near2(p, [0, i.c]) || near2(p, [0, i.c - (i.b * i.b) / 4]), hint: () => [note([3, -4.8], 'bx moves the bottom sideways')] },
    { test: (p, i) => near2(p, [-i.b, i.c]), hint: () => [note([3, -4.8], 'halfway to −b')] },
  ],
});

// ═════════════════════════ calculus.derivative-rules ═════════════════════════
// The slope of y = c·xⁿ at x₀ is c·n·x₀ⁿ⁻¹.
interface PsI { c: number; k: number; x0: number }
const PS_POOL: PsI[] = [];
for (const k of [2, 3]) for (const c of [0.5, 1, 2]) for (const x0 of [-1, 1, -1.5, 1.5, 2]) {
  const t = c * k * x0 ** (k - 1), y = c * x0 ** k;
  if (Math.abs(t) <= 6 && Math.abs(y) <= 4.5 && Math.abs(t * 2 - Math.round(t * 2)) < 1e-9) PS_POOL.push({ c, k, x0 });
}
const psF = ({ c, k }: PsI) => (x: number) => c * x ** k;
const psT = ({ c, k, x0 }: PsI) => c * k * x0 ** (k - 1);
const psSup = (k: number) => (k === 2 ? '²' : '³');
const powerSlope = defineProbe<PsI, number>({
  id: 'calculus.derivative-rules/power-slope', concept: 'calculus.derivative-rules', pattern: 'set-value', prompt: 'Set the slope of the curve at P.', difficulty: 2,
  generate: (r) => r.pick(PS_POOL),
  scene: (i) => {
    const xm = Math.min(2.5, (5.3 / i.c) ** (1 / i.k)), y0 = psF(i)(i.x0);
    return scene2([-2.6, -5.4, 2.6, 5.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      { k: 'curve', f: psF(i), from: -xm, to: xm, role: 'given', width: 2.5 },
      pt([i.x0, y0], 'accent', 8, 'P'), txt([-1.2, 4.8], `y = ${i.c === 1 ? '' : n(i.c)}x${psSup(i.k)}`, 'given', 20),
      txt([1.4, 4.8], `P: x = ${n(i.x0)}`, 'accent', 16));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: psT,
  live: (i, p) => { const y0 = psF(i)(i.x0); return [seg([i.x0 - 0.8, y0 - 0.8 * p], [i.x0 + 0.8, y0 + 0.8 * p], 'pred', 2.5)]; },
  reveal: (i) => {
    const y0 = psF(i)(i.x0), t = psT(i), s = Math.abs(y0 + t) <= 5.2 ? 1 : 0.5, w = Math.min(1.6, 4 / Math.abs(t));
    return [seg([i.x0 - w, y0 - w * t], [i.x0 + w, y0 + w * t], 'truth', 3),
      seg([i.x0, y0], [i.x0 + s, y0], 'truth', 2, true), seg([i.x0 + s, y0], [i.x0 + s, y0 + s * t], 'truth', 2, true),
      truthText([i.x0 + s / 2, y0 - Math.sign(t) * 0.4], `run ${s}`, 15), truthText([i.x0 + s + 0.9, y0 + (s * t) / 2], `rise ${n(s * t)}`, 15), truthText([0, -4.8], `${i.c === 1 ? '' : `${n(i.c)}·`}${i.k}·${n(i.x0)}${i.k === 3 ? '²' : ''} = ${n(t)}`, 18)];
  },
  hints: (i) => {
    const y0 = psF(i)(i.x0), t = psT(i);
    return [
      [ring([i.x0, y0], 0.4)],
      [note([0, -3.6], t > 0 ? 'rising at P' : 'falling at P')],
      [note([0, -4.3], '(xⁿ)′ = n·xⁿ⁻¹, times c')],
      [note([0, -4.9], `${n(i.c)} × ${i.k}·(${n(i.x0)})${i.k === 3 ? '²' : ''}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.c * i.x0 ** (i.k - 1)) < 0.01 && Math.abs(p - psT(i)) > 0.01, hint: () => [note([0, 3.8], 'bring n down too')] },
    { test: (p, i) => (Math.abs(p - i.k * i.x0 ** i.k) < 0.01 || Math.abs(p - i.c * i.k * i.x0 ** i.k) < 0.01) && Math.abs(p - psT(i)) > 0.01, hint: () => [note([0, 3.8], 'lower the power by 1')] },
    { test: (p, i) => Math.abs(p - i.k * i.x0 ** (i.k - 1)) < 0.01 && Math.abs(p - psT(i)) > 0.01, hint: () => [note([0, 3.8], 'times c as well')] },
    { test: (p, i) => Math.abs(p + psT(i)) < 0.01, hint: () => [note([0, 3.8], 'check the sign')] },
  ],
});

// ═════════════════════════ calculus.matrix-product-rule ═════════════════════════
// q = R(φ)·p: the world velocity is Ṙp + Rṗ = ω·(turn of q) + R·ṗ.
const e = (t: number): V2 => [Math.cos(t), Math.sin(t)];
/** A curved spin arrow round c, counter-clockwise when w > 0. */
const spin2 = (c: P2, w: number, r: number, role: Role, label: string, labelAt: P2): El2[] => {
  const s = Math.sign(w) || 1, a0 = 0.3 * PI, a1 = a0 + s * 1.2 * PI;
  return [arcEl(c, r, Math.min(a0, a1), Math.max(a0, a1), role, 2), arr(P(a1 - s * 0.25, r, c), P(a1, r, c), role, 2.5), txt(labelAt, label, role, 16)];
};

// 1. A rod turns at ω while a bead slides out along it at speed u.
interface CsI { phi: number; s: number; w: number; u: number }
const csQ = ({ phi, s }: CsI) => scale(e(phi), s);
const csTip = (i: CsI) => add(add(csQ(i), scale(e(i.phi), i.u)), scale(e(i.phi + PI / 2), i.w * i.s));
const carriedSlider = defineProbe<CsI, V2>({
  id: 'calculus.matrix-product-rule/carried-slider', concept: 'calculus.matrix-product-rule', pattern: 'place-vector', prompt: 'Draw the bead’s velocity.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([20, 35, 50, 70, 110, 140, 160, 200, 230, 250, 290, 320]) * DEG, s: r.pick([1.5, 2]), w: r.pick([-1, -0.5, 0.5, 1]), u: r.pick([0.5, 1, 1.5]) }),
  scene: (i) => {
    const q = csQ(i);
    return scene2([-4.5, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed' },
      seg(scale(e(i.phi), -4.2), scale(e(i.phi), 4.2), 'given', 4), pt([0, 0], 'given', 7),
      ...spin2([0, 0], i.w, 0.7, 'accent', `ω = ${n(i.w)}`, [-3.4, 4.0]), pt(q, 'accent', 10, 'bead'),
      txt(add(scale(e(i.phi), 3.6), scale(e(i.phi + PI / 2), 0.55)), `slides out ${n(i.u)}/s`, 'accent', 15),
      txt([-3.2, -4.0], `p = (${n(i.s)}, 0)`, 'given', 16));
  },
  widget: (i) => ({ k: 'vector', from: csQ(i), snap: 0.1 }),
  truth: csTip,
  tolerance: 0.25,
  reveal: (i) => {
    const q = csQ(i), a = add(q, scale(e(i.phi), i.u));
    return [truthArrow(q, a, 'Rṗ'), truthArrow(a, csTip(i), 'Ṙp'), truthArrow(q, csTip(i))];
  },
  hints: (i) => {
    const q = csQ(i);
    return [
      [ring(q, 0.45)],
      [note([2.8, 4.0], 'two motions add')],
      [arr(q, add(q, scale(e(i.phi), i.u)), 'hint', 2.5, 'Rṗ: slide')],
      [arr(q, add(q, scale(e(i.phi + PI / 2), i.w * i.s)), 'hint', 2.5, 'Ṙp: turn')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, add(csQ(i), scale(e(i.phi), i.u))), hint: () => [note([2.6, -4.0], 'the rod turns too')] },
    { test: (p, i) => near2(p, add(csQ(i), scale(e(i.phi + PI / 2), i.w * i.s))), hint: () => [note([2.6, -4.0], 'the bead slides too')] },
    { test: (p, i) => near2(p, add(add(csQ(i), scale(e(i.phi), i.u)), scale(e(i.phi + PI / 2), -i.w * i.s))), hint: () => [note([2.6, -4.0], 'turn sense: follow ω')] },
    { test: (p, i) => !near2(csTip(i), add(add(csQ(i), [i.u, 0]), scale(e(i.phi + PI / 2), i.w * i.s)), 0.4) && near2(p, add(add(csQ(i), [i.u, 0]), scale(e(i.phi + PI / 2), i.w * i.s))), hint: () => [note([2.6, -4.0], 'slide along the rod: Rṗ')] },
  ],
});

// 2. A plate pinned at a corner turns at ω and stretches along its own long side.
interface ScI { phi: number; L: number; H: number; w: number; g: number }
const scQ = ({ phi, L, H }: ScI) => add(scale(e(phi), L), scale(e(phi + PI / 2), H));
const scTip = (i: ScI) => add(add(scQ(i), scale(e(i.phi), i.g)), scale(perp(scQ(i)), i.w));
const plate = (i: ScI, role: Role, fill: boolean): El2 => poly([[0, 0], scale(e(i.phi), i.L), scQ(i), scale(e(i.phi + PI / 2), i.H)], role, 2.5, true, fill);
const stretchCorner = defineProbe<ScI, V2>({
  id: 'calculus.matrix-product-rule/stretch-corner', concept: 'calculus.matrix-product-rule', pattern: 'place-vector', prompt: 'Draw the corner’s velocity.', difficulty: 4,
  generate: (r) => ({ phi: r.pick([-60, -40, -20, 20, 40, 60, 120, 140, 200, 220]) * DEG, L: r.pick([2, 2.5]), H: r.pick([1, 1.5]), w: r.pick([-0.5, 0.5]), g: r.pick([0.5, 1]) }),
  scene: (i) => {
    const q = scQ(i), mid = add(scale(e(i.phi), i.L / 2), scale(e(i.phi + PI / 2), i.H / 2));
    return scene2([-4.6, -4.6, 4.6, 4.6], { k: 'grid', step: 1, role: 'fixed' },
      plate(i, 'given', true), pt([0, 0], 'given', 7), ...spin2([0, 0], i.w, 0.5, 'accent', `ω = ${n(i.w)}`, [-3.2, 4.1]),
      arr(add(mid, scale(e(i.phi), -0.6)), add(mid, scale(e(i.phi), 0.6)), 'accent', 2.5), txt([-3.2, 3.5], `length grows ${n(i.g)}/s`, 'accent', 15),
      pt(q, 'accent', 9), txt(add(q, scale(q, 0.45 / norm2(q))), 'corner', 'accent', 14));
  },
  widget: (i) => ({ k: 'vector', from: scQ(i), snap: 0.1 }),
  truth: scTip,
  tolerance: 0.25,
  reveal: (i) => {
    const q = scQ(i), a = add(q, scale(e(i.phi), i.g));
    return [truthArrow(q, a, 'Rṗ'), truthArrow(a, scTip(i), 'Ṙp'), truthArrow(q, scTip(i))];
  },
  hints: (i) => {
    const q = scQ(i);
    return [
      [ring(q, 0.45)],
      [note([3, 4.1], 'turn + stretch')],
      [arr(q, add(q, scale(e(i.phi), i.g)), 'hint', 2.5, 'Rṗ: stretch'), seg(q, add(q, scale(e(i.phi), -i.L)), 'hint', 1.5, true)],
      [arr(q, add(q, scale(perp(q), i.w)), 'hint', 2.5, 'Ṙp: turn')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, add(scQ(i), scale(e(i.phi), i.g))), hint: () => [note([2.8, -4.1], 'the plate turns too')] },
    { test: (p, i) => near2(p, add(scQ(i), scale(perp(scQ(i)), i.w))), hint: () => [note([2.8, -4.1], 'the plate stretches too')] },
    // ḊR in place of RḊ: the stretch applied along the world x-axis
    { test: (p, i) => { const q = scQ(i), bad = add(add(q, [(i.g / i.L) * q[0], 0]), scale(perp(q), i.w)); return !near2(bad, scTip(i), 0.4) && near2(p, bad); }, hint: () => [note([2.8, -4.1], 'stretch along the plate')] },
    { test: (p, i) => near2(p, add(add(scQ(i), scale(e(i.phi), i.g)), scale(perp(scQ(i)), -i.w))), hint: () => [note([2.8, -4.1], 'turn sense: follow ω')] },
  ],
});

// ═════════════════════════ ode.phase-portraits ═════════════════════════
// A motion x(t) is drawn; pick its curve in the (x, ẋ) plane.
type MotK = 0 | 1 | 2 | 3;       // steady swing · shrinking swing · creep back · rest
interface McI { kind: MotK; A: number; xs: number; order: MotK[] }
const motX = (k: MotK, A: number, xs: number) => (t: number): number =>
  k === 0 ? A * Math.cos(t) : k === 1 ? A * Math.exp(-0.3 * t) * Math.cos(t) : k === 2 ? A * (1 + t) * Math.exp(-t) : xs;
const motV = (k: MotK, A: number) => (t: number): number =>
  k === 0 ? -A * Math.sin(t) : k === 1 ? A * Math.exp(-0.3 * t) * (-0.3 * Math.cos(t) - Math.sin(t)) : k === 2 ? -A * t * Math.exp(-t) : 0;
const MC_T = 12, MC_C: V2 = [15.4, 0];
const phaseAxes = (c: P2, h: number): El2[] => [
  arr([c[0]! - h, c[1]!], [c[0]! + h, c[1]!], 'fixed', 1.5), arr([c[0]!, c[1]! - h], [c[0]!, c[1]! + h], 'fixed', 1.5),
  txt([c[0]! + h - 0.15, c[1]! - 0.4], 'x', 'fixed', 15), txt([c[0]! + 0.35, c[1]! + h - 0.15], 'ẋ', 'fixed', 15),
];
/** The (x, ẋ) curve of a motion, drawn K = 2.1/A times as large so every amplitude fills the panel. */
const phaseCurve = (k: MotK, A: number, xs: number, c: P2, role: Role, to = k === 0 ? 2 * PI : k === 1 ? 20 : 10, width = 2.5): El2[] => {
  const K = 2.1 / A;
  if (k === 3) return [pt([c[0]! + K * xs, c[1]!], role, 10)];
  const f = (t: number): V2 => [c[0]! + K * motX(k, A, xs)(t), c[1]! + K * motV(k, A)(t)];
  const t1 = Math.min(to, k === 0 ? 2 * PI : to);
  return [prm(f, 0, t1, role, width), arr(f(0.35), f(0.55), role, 2.5)];
};
const motionToCurve = defineProbe<McI, number>({
  id: 'ode.phase-portraits/motion-to-curve', concept: 'ode.phase-portraits', pattern: 'pick-picture', prompt: 'Which curve in the (x, ẋ) plane is this motion?', difficulty: 3,
  generate: (r) => ({ kind: r.int(0, 3) as MotK, A: r.pick([1, 1.5, 2]), xs: r.pick([-1, 1]), order: r.shuffle([0, 1, 2, 3] as MotK[]) }),
  scene: ({ kind, A, xs }) => scene2([-0.8, -2.9, 18.3, 2.9],
    arr([0, 0], [MC_T + 0.3, 0], 'fixed', 1.5), arr([0, -2.5], [0, 2.6], 'fixed', 1.5),
    txt([MC_T + 0.2, -0.4], 't', 'fixed', 15), txt([0.4, 2.5], 'x', 'fixed', 15),
    { k: 'curve', f: motX(kind, A, xs), from: 0, to: MC_T, role: 'given', width: 2.5 },
    txt([9, 2.5], 'ẋ = slope', 'given', 15),
    ...phaseAxes(MC_C, 2.6), txt([MC_C[0] + 1.4, 1.9], '?', 'accent', 22)),
  widget: ({ A, xs, order }) => ({ k: 'choice', options: order.map((k) => scene2([-2.7, -2.7, 2.7, 2.7], ...phaseAxes([0, 0], 2.5), ...phaseCurve(k, A, xs, [0, 0], 'given'))) }),
  truth: ({ kind, order }) => order.indexOf(kind),
  reveal: ({ kind, A, xs }) => [...phaseCurve(kind, A, xs, MC_C, 'truth', undefined, 3),
    truthText([MC_C[0], -2.6], kind === 3 ? 'rest: one dot' : 'one whole curve', 15)],
  hints: ({ kind, A, xs }) => {
    const x = motX(kind, A, xs), v = motV(kind, A);
    const turns = kind === 0 ? [PI, 2 * PI, 3 * PI] : kind === 1 ? [PI - 0.2915, 2 * PI - 0.2915, 3 * PI - 0.2915] : [];
    return [
      [ring([0, x(0)], 0.35)],
      [seg([0, x(0)], [1.2, x(0) + 1.2 * v(0)], 'hint', 2.5), note([1.8, x(0) + 0.5], 'ẋ(0)', 15)],
      kind === 2 ? [note([6, -1.6], 'never turns back', 15), ring([0, x(0)], 0.5)]
        : kind === 3 ? [seg([0, xs], [MC_T, xs], 'hint', 3, true), note([6, -1.6], 'ẋ = 0 always', 15)]
          : [...turns.map((t) => ring([t, x(t)], 0.35)), note([6, -1.6], 'turns: ẋ = 0', 15)],
      kind === 3 ? [mark([MC_C[0] + (2.1 / A) * xs, 0.0])] : phaseCurve(kind, A, xs, MC_C, 'hint', PI / 2, 2.5).slice(0, 1),
    ];
  },
  misconceptions: [
    { test: (p, { kind, order }) => kind === 1 && order[p] === 0, hint: () => [note([6, -2.4], 'swings shrink: spiral in')] },
    { test: (p, { kind, order }) => kind === 0 && order[p] === 1, hint: () => [note([6, -2.4], 'same swing each time')] },
    { test: (p, { kind, order }) => kind === 3 && order[p] !== 3, hint: () => [note([6, -2.4], 'no motion: one point')] },
    { test: (p, { kind, order }) => kind === 2 && order[p] === 1, hint: () => [note([6, -2.4], 'it never swings past')] },
  ],
});

// ═════════════════════════ calculus.homeomorphism ═════════════════════════
// Wrap the half-open strip [0, 1) once round a ring: continuous, one-to-one, onto; the inverse tears.
interface TearI { phi0: number; f1: number; f2: number; s1: string }
const TC: V2 = [0, -0.7], TR = 1.8, SX = 3;
const sx = (f: number) => -SX + 2 * SX * f;
const onRing = (i: TearI, f: number) => P(i.phi0 + 2 * PI * f, TR, TC);
const inverseTears = defineProbe<TearI, number>({
  id: 'calculus.homeomorphism/inverse-tears', concept: 'calculus.homeomorphism', pattern: 'set-angle', prompt: 'Where does the inverse tear the ring?', difficulty: 3,
  generate: (r) => {
    const [f1, f2, s1] = r.pick([[0.25, 0.5, '¼'], [1 / 3, 2 / 3, '⅓'], [1 / 6, 0.5, '⅙'], [0.5, 0.75, '½'], [0.125, 0.5, '⅛'], [0.25, 0.625, '¼']] as const);
    return { phi0: r.int(0, 11) * 30 * DEG, f1, f2, s1 };
  },
  scene: (i) => scene2([-4.2, -3.2, 4.2, 4.2],
    seg([-SX, 3.2], [SX, 3.2], 'given', 4), pt([-SX, 3.2], 'given', 8), circ([SX, 3.2], 0.12, 'given', false, false, 2),
    txt([-SX, 3.75], '0', 'fixed', 15), txt([SX, 3.75], '1', 'fixed', 15),
    pt([sx(i.f1), 3.2], 'accent', 8, 'P'), pt([sx(i.f2), 3.2], 'accent', 8, 'Q'),
    circ(TC, TR, 'given', false, false, 4),
    pt(onRing(i, i.f1), 'accent', 8, 'P'), pt(onRing(i, i.f2), 'accent', 8, 'Q'),
    arcEl(TC, TR + 0.35, i.phi0 + 2 * PI * i.f1 + 0.12, i.phi0 + 2 * PI * i.f2 - 0.12, 'accent', 2),
    arr(P(i.phi0 + 2 * PI * i.f2 - 0.3, TR + 0.35, TC), P(i.phi0 + 2 * PI * i.f2 - 0.12, TR + 0.35, TC), 'accent', 2),
    txt([3.0, 1.8], 'wraps once', 'given', 15)),
  widget: () => ({ k: 'angle', center: TC, radius: TR, start: 1.25 * PI }),
  truth: ({ phi0 }) => phi0,
  tolerance: 12 * DEG,
  reveal: (i) => {
    const a = P(i.phi0 + 0.25, TR, TC), b = P(i.phi0 - 0.25, TR, TC);
    return [truthPoint(P(i.phi0, TR, TC), 'tear'), pt(a, 'truth', 6), pt(b, 'truth', 6),
      seg(a, [sx(0.25 / (2 * PI)), 3.1], 'truth', 1.5, true), seg(b, [sx(1 - 0.25 / (2 * PI)), 3.1], 'truth', 1.5, true),
      truthText([0, -3.0], 'neighbours fly apart', 15)];
  },
  hints: (i) => [
    [ring([-SX, 3.2], 0.35), ring([SX, 3.2], 0.35)],
    [note([0, 2.4], 'ends land together', 15)],
    [arcEl(TC, TR - 0.3, i.phi0 - 40 * DEG, i.phi0 + 40 * DEG, 'hint', 6)],
    [arcEl(TC, TR + 0.7, i.phi0, i.phi0 + 2 * PI * i.f1, 'hint', 2.5), note(P(i.phi0 + PI * i.f1, TR + 1.1, TC), `${i.s1} lap`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(Math.atan2(Math.sin(p - i.phi0 - PI), Math.cos(p - i.phi0 - PI))) < 15 * DEG, hint: () => [note([0, 2.4], 'where 0 and 1 land', 15)] },
    { test: (p, i) => Math.abs(Math.atan2(Math.sin(p - i.phi0 - 2 * PI * i.f1), Math.cos(p - i.phi0 - 2 * PI * i.f1))) < 10 * DEG, hint: () => [note([0, 2.4], 'P is inside the strip', 15)] },
  ],
});

// ═════════════════════════ dynamics.solid-inertia ═════════════════════════
// An ellipsoid (mass 5) with semi-axes a, b, c: I about one semi-axis = the sum of the other two squared.
interface EaI { s: [number, number, number]; ax: 0 | 1 | 2 }
// drawing directions of the three semi-axes: a → right, b → into the page (oblique), c → up
const ED: V2[] = [[1.15, 0], [-0.62, -0.42], [0, 1.15]];
const EC: V2 = [0, -0.2];
const ellOutline = (s: readonly number[]): V2[] => {
  // the shadow of {Σ uᵢ sᵢ dᵢ : |u| = 1} is the ellipse S^(1/2)(cos t, sin t), S = Σ sᵢ² dᵢ dᵢᵀ
  let a = 0, b = 0, c = 0;
  s.forEach((x, k) => { const d = ED[k]!; a += x * x * d[0] * d[0]; b += x * x * d[0] * d[1]; c += x * x * d[1] * d[1]; });
  const dt = Math.sqrt(a * c - b * b), tt = Math.sqrt(a + c + 2 * dt), m = [(a + dt) / tt, b / tt, (c + dt) / tt];
  return lin(0, 2 * PI, 73).slice(0, 72).map((t) => add(EC, [m[0]! * Math.cos(t) + m[1]! * Math.sin(t), m[1]! * Math.cos(t) + m[2]! * Math.sin(t)]));
};
const EN = ['a', 'b', 'c'];
const semiTip = (s: readonly number[], k: number) => add(EC, scale(ED[k]!, s[k]!));
const eaT = ({ s, ax }: EaI) => s.reduce((t, x, k) => (k === ax ? t : t + x * x), 0);
const ellipsoidAxis = defineProbe<EaI, number>({
  id: 'dynamics.solid-inertia/ellipsoid-axis', concept: 'dynamics.solid-inertia', pattern: 'set-value', prompt: 'Set I about the marked axis.', difficulty: 3,
  generate: (r) => { for (;;) { const s: [number, number, number] = [r.pick([1, 1.5, 2]), r.pick([0.5, 1, 1.5, 2]), r.pick([0.5, 1, 1.5, 2])]; if (new Set(s).size >= 2) return { s, ax: r.int(0, 2) as 0 | 1 | 2 }; } },
  scene: ({ s, ax }) => {
    const d = ED[ax]!, L = s[ax]! + 0.9, u = scale(d, 1 / norm2(d));
    const eq = (j: number, k: number) => lin(0, 2 * PI, 61).map((t) => add(EC, add(scale(ED[j]!, s[j]! * Math.cos(t)), scale(ED[k]!, s[k]! * Math.sin(t)))));
    return scene2([-4.2, -3.4, 4.2, 3.4],
      poly(ellOutline(s), 'given', 2.5, true, true), poly(eq(0, 1), 'fixed', 1.2, true, false, true),
      ...[0, 1, 2].flatMap((k) => [seg(EC, semiTip(s, k), 'given', 2), txt(add(semiTip(s, k), scale(ED[k]!, 0.32)), `${EN[k]} = ${n(s[k]!)}`, 'given', 15)]),
      seg(add(EC, scale(u, -L * norm2(d))), add(EC, scale(u, L * norm2(d))), 'accent', 2.5, true),
      arcEl(add(EC, scale(u, L * norm2(d))), 0.28, 0.2 * PI, 1.7 * PI, 'accent', 2),
      txt([-3.2, 3.0], 'm = 5', 'given', 17), txt([2.9, 3.0], 'spin axis', 'accent', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, start: 0, display: 'slider' }),
  truth: eaT,
  reveal: ({ s, ax }) => {
    const o = [0, 1, 2].filter((k) => k !== ax);
    return [...o.map((k) => seg(EC, semiTip(s, k), 'truth', 4)),
      truthText([0, -3.0], `5·(${n(s[o[0]!]!)}² + ${n(s[o[1]!]!)}²)/5 = ${n(eaT({ s, ax }))}`, 17)];
  },
  hints: ({ s, ax }) => {
    const o = [0, 1, 2].filter((k) => k !== ax);
    return [
      o.map((k) => ring(semiTip(s, k), 0.3)),
      [note([0, -2.3], 'own axis: skip')],
      [note([0, -2.75], 'm/5, not m/12')],
      [note([0, -3.2], `${EN[o[0]!]}² + ${EN[o[1]!]}² = ${n(s[o[0]!]!)}² + ${n(s[o[1]!]!)}²`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.s[0] ** 2 + i.s[1] ** 2 + i.s[2] ** 2)) < 0.13, hint: () => [note([-2.6, 2.3], 'along the axis: no count')] },
    { test: (p, i) => Math.abs(p - (5 * eaT(i)) / 12) < 0.13 && Math.abs((5 * eaT(i)) / 12 - eaT(i)) > 0.25, hint: () => [note([-2.6, 2.3], 'ellipsoid: m/5, not m/12')] },
    { test: (p, i) => [0, 1, 2].some((k) => k !== i.ax && Math.abs(p - i.s[i.ax] ** 2 - i.s[k]! ** 2) < 0.13 && Math.abs(i.s[i.ax] ** 2 + i.s[k]! ** 2 - eaT(i)) > 0.25), hint: () => [note([-2.6, 2.3], 'skip the spin axis')] },
  ],
});

// ═════════════════════════ lie.work-volume ═════════════════════════
// Elbow arm l₁ + l₂ = L_M = 3 with a full wrist: V_M = shell volume × vol SO(3); the bound is the full ball × vol SO(3).
interface WvI { l1: number }
const WL = 3;
const wvH = ({ l1 }: WvI) => Math.abs(2 * l1 - WL);
const wvT = (i: WvI) => 1 - (wvH(i) / WL) ** 3;
const shell = (r0: number, r1: number, role: Role): El2 => ({ k: 'polyline', pts: circlePts([0, 0], r1), closed: true, fill: true, role, width: 1.5, ...(r0 > 0.01 ? { holes: [circlePts([0, 0], r0)] } : {}) });
const shellShare = defineProbe<WvI, number>({
  id: 'lie.work-volume/shell-share', concept: 'lie.work-volume', pattern: 'set-value', prompt: 'Set V_M as a share of the bound.', difficulty: 3,
  generate: (r) => ({ l1: r.pick([0.3, 0.45, 0.6, 0.9, 1.2, 1.8, 2.1, 2.4, 2.55, 2.7]) }),
  scene: ({ l1 }) => {
    const l2 = WL - l1, a = 65 * DEG, el = P(a, l1), tip = add(el, P(a - 75 * DEG, l2));
    return scene2([-3.8, -3.6, 3.8, 3.9],
      circ([0, 0], WL, 'fixed', true, false, 2), txt([-2.6, 3.4], 'L_M = 3', 'fixed', 16),
      { k: 'arm', pts: [[0, 0], el, tip], role: 'given', width: 6 }, circ(tip, 0.22, 'accent', false, false, 2.5),
      txt(add(scale(el, 0.5), [-0.55, 0.15]), `l₁ = ${n(l1)}`, 'given', 15), txt(add(scale(add(el, tip), 0.5), [0.45, 0.3]), `l₂ = ${n(l2)}`, 'given', 15),
      txt(add(tip, [0.3, -0.45]), 'full wrist', 'accent', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: wvT,
  tolerance: 0.03,
  live: (_i, p) => { const q = Math.min(1, Math.max(0, p)); return q > 0.005 ? [shell(WL * Math.cbrt(1 - q), WL, 'pred')] : []; },
  reveal: (i) => [shell(wvH(i), WL, 'truth'), circ([0, 0], WL, 'truth', true, false, 2),
    truthText([0, -3.3], `1 − (${n(wvH(i))}/3)³ ≈ ${n(wvT(i), 2)}`, 17)],
  hints: (i) => [
    [ring(P(65 * DEG, i.l1), 0.35), note(add(P(65 * DEG, i.l1), [-1.0, 0.3]), 'fold it back', 15)],
    [note([2.6, 3.4], 'wrist: all SO(3)', 15)],
    [note([0, -2.6], `more than ${n(1 - wvH(i) / WL, 2)}`, 15)],
    [circ([0, 0], Math.max(0.05, wvH(i)), 'hint', true, false, 2.5), note([0, -3.15], 'hole: (h/3)³ of ball', 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (1 - wvH(i) / WL)) < 0.02 && Math.abs(wvH(i) / WL - (wvH(i) / WL) ** 3) > 0.04, hint: () => [note([0, 2.0], 'volume: cube the radius')] },
    { test: (p, i) => Math.abs(p - (1 - (wvH(i) / WL) ** 2)) < 0.02 && Math.abs((wvH(i) / WL) ** 2 - (wvH(i) / WL) ** 3) > 0.04, hint: () => [note([0, 2.0], 'a ball, not a disk')] },
    { test: (p, i) => Math.abs(p - (wvH(i) / WL) ** 3) < 0.02 && Math.abs(2 * (wvH(i) / WL) ** 3 - 1) > 0.06, hint: () => [note([0, 2.0], 'that is the hole')] },
  ],
});

// ═════════════════════════ lie.volume-pullback ═════════════════════════
// F(r, θ) = (r cos θ, r sin θ): a small (r, θ) cell lands as a curved cell r times as big.
interface PfI { r0: number; t0: number }
const PK = 1, DR = 0.5, DT = 0.4, O2: V2 = [4.2, 0];
const polarCell = ({ r0, t0 }: PfI, k = 10): V2[] => [
  ...lin(t0 - DT / 2, t0 + DT / 2, k).map((t) => P(t, r0 - DR / 2, O2)),
  ...lin(t0 + DT / 2, t0 - DT / 2, k).map((t) => P(t, r0 + DR / 2, O2)),
];
const leftCell = ({ r0, t0 }: PfI): V2[] => [[r0 - DR / 2, PK * (t0 - DT / 2)], [r0 + DR / 2, PK * (t0 - DT / 2)], [r0 + DR / 2, PK * (t0 + DT / 2)], [r0 - DR / 2, PK * (t0 + DT / 2)]];
const SQ0: V2 = [6.7, 2.35];
const polarFactor = defineProbe<PfI, number>({
  id: 'lie.volume-pullback/polar-factor', concept: 'lie.volume-pullback', pattern: 'set-value', prompt: 'Set F*Ω’s factor at this point.', difficulty: 3,
  generate: (r) => ({ r0: r.pick([0.5, 1, 1.5, 2, 2.5]), t0: r.pick([0.4, 0.6, 0.8, 1.0, 1.2]) }),
  scene: (i) => scene2([-0.6, -0.9, 7.8, 3.7],
    arr([0, 0], [3.2, 0], 'fixed', 1.5), arr([0, 0], [0, PK * 1.75], 'fixed', 1.5), txt([3.25, -0.4], 'r', 'fixed', 15), txt([-0.35, PK * 1.7], 'θ', 'fixed', 15),
    ...[1, 2, 3].map((x) => seg([x, 0], [x, PK * (PI / 2)], 'fixed', 1, true)),
    poly(leftCell(i), 'accent', 2, true, true),
    arr([O2[0], 0], [O2[0] + 3.3, 0], 'fixed', 1.5), arr([O2[0], 0], [O2[0], 3.4], 'fixed', 1.5), txt([O2[0] + 3.3, -0.4], 'x', 'fixed', 15), txt([O2[0] - 0.35, 3.3], 'y', 'fixed', 15),
    ...[1, 2, 3].map((x) => arcEl(O2, x, 0, PI / 2, 'fixed', 1)),
    poly(polarCell(i), 'accent', 2, true, true),
    arr([3.15, 2.6], [3.95, 2.6], 'given', 2, 'F'), txt([1.6, -0.6], `r = ${n(i.r0)}`, 'accent', 15)),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ r0 }) => r0,
  live: (_i, p) => { const s = Math.sqrt(Math.max(0, p) * DR * DT); return s > 0.01 ? [poly([SQ0, [SQ0[0] + s, SQ0[1]], [SQ0[0] + s, SQ0[1] + s], [SQ0[0], SQ0[1] + s]], 'pred', 2, true, false, true)] : []; },
  reveal: (i) => {
    const s = Math.sqrt(i.r0 * DR * DT);
    return [poly(polarCell(i), 'truth', 3, true, true), poly([SQ0, [SQ0[0] + s, SQ0[1]], [SQ0[0] + s, SQ0[1] + s], [SQ0[0], SQ0[1] + s]], 'truth', 2.5, true),
      truthText([5.6, 3.45], `det J = r = ${n(i.r0)}`, 16)];
  },
  hints: (i) => [
    [ring(P(i.t0, i.r0, O2), 0.5)],
    [note([1.6, 2.4], 'far out: wider', 15)],
    [note([1.6, 3.4], `between ${n(Math.max(0, i.r0 - 0.5))} and ${n(i.r0 + 0.5)}`, 15)],
    [arcEl(O2, i.r0, i.t0 - DT / 2, i.t0 + DT / 2, 'hint', 4), note(P(i.t0 + DT, i.r0 + 0.2, O2), 'arc = r·Δθ', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p === 1 && i.r0 !== 1, hint: () => [note([1.6, 2.9], 'curved map: not 1')] },
    { test: (p, i) => Math.abs(p - i.r0 * i.r0) < 0.13 && i.r0 !== 1, hint: () => [note([1.6, 2.9], 'one r, not r²')] },
    { test: (p, i) => Math.abs(p - 1 / i.r0) < 0.13 && i.r0 !== 1, hint: () => [note([1.6, 2.9], 'farther cells grow')] },
  ],
});

// ═════════════════════════ 3D helpers ═════════════════════════
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
const len3 = (a: readonly number[]) => Math.hypot(a[0]!, a[1]!, a[2]!);
const cl = (x: number) => Number(x.toFixed(10)) + 0;
const cl3 = (a: readonly number[]): V3 => [cl(a[0]!), cl(a[1]!), cl(a[2]!)];
const near3 = (a: readonly number[], b: readonly number[], tol = 0.25) => len3([a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!]) <= tol;
const arr3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const t3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
const fmt3 = (a: readonly number[]) => `(${a.map((x) => n(cl(x))).join(', ')})`;
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): Scene3['view'] => ({ distance, target, yaw, pitch });

// ═════════════════════════ rigid.twist-to-screw ═════════════════════════
// With ω ≠ 0 the magnitude of ξ = (v, ω) is ‖ω‖: v never changes how far it turns.
interface TmI { w: V3; v: V3 }
const TM_W: V3[] = [[1, 2, 2], [2, 1, 2], [2, -1, 2], [0, 0, 2], [2, 0, 0], [0, 1.5, 2], [1.5, 0, 2]];
const TM_V: V3[] = [[3, 0, 0], [0, 4, 0], [1, 0, 0], [0, 0, 1], [0, -3, 0], [4, 0, 3], [0, 3, 4], [1, 1, 0]];
const TMS = 0.6;
const twistMag = defineProbe<TmI, number>({
  id: 'rigid.twist-to-screw/magnitude', concept: 'rigid.twist-to-screw', pattern: 'set-value', prompt: 'Set the magnitude M of ξ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const w = r.pick(TM_W), v = r.pick(TM_V);
      if (len3(cross(w, v)) > 0.5 && Math.abs(len3(v) - len3(w)) >= 0.75 && Math.hypot(len3(v), len3(w)) - len3(w) >= 0.5) return { w, v };
    }
  },
  scene: ({ w, v }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.5, role: 'fixed' },
    arr3([0, 0, 0], sc3(w, TMS), 'accent', 'ω', 4),
    arr3([0, 0, 0], sc3(v, TMS), 'given', 'v', 4),
    t3([-1.8, 1.8, 2.5], `v = ${fmt3(v)}`), t3([-1.8, 1.8, 2.1], `ω = ${fmt3(w)}`, 'accent'), t3([-1.8, 1.8, 1.7], 'arrows × 0.6', 'fixed'),
  ], cam(7, [0, 0, 0.6])),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ w }) => len3(w),
  reveal: ({ w, v }) => {
    const m2 = len3(w) ** 2, q = sc3(cross(w, v), 1 / m2);
    return [{ k: 'axis3', point: cl3(q), dir: w, length: 5, role: 'truth', width: 3 }, t3([-1.8, 1.8, 1.3], `M = ‖ω‖ = ${n(len3(w))}`, 'truth')];
  },
  hints: ({ w }) => [
    [ring3(sc3(w, TMS), 0.25)],
    [note3([-1.8, 1.8, 1.3], 'turn per unit θ')],
    [{ k: 'path3', pts: [[0, 0, 0], sc3([w[0], 0, 0], TMS), sc3([w[0], w[1], 0], TMS), sc3(w, TMS)], role: 'hint', width: 2.5 }],
    [note3([-1.8, 1.8, 0.9], `√(${n(w[0])}² + ${n(w[1])}² + ${n(w[2])}²)`)],
  ],
  misconceptions: [
    { test: (p, { v }) => Math.abs(p - len3(v)) < 0.3, hint: () => [note3([-1.8, 1.8, 0.5], 'ω ≠ 0: v not used')] },
    { test: (p, { v, w }) => Math.abs(p - Math.hypot(len3(v), len3(w))) < 0.3, hint: () => [note3([-1.8, 1.8, 0.5], 'only ω sets M')] },
    { test: (p, { w }) => Math.abs(p - (Math.abs(w[0]) + Math.abs(w[1]) + Math.abs(w[2]))) < 0.01 && Math.abs(p - len3(w)) > 0.3, hint: () => [note3([-1.8, 1.8, 0.5], 'length, not a sum')] },
  ],
});

// ═════════════════════════ rigid.log-se3 ═════════════════════════
// B1 = e^(ξ̂θ)·B0 turns θ about a vertical axis through c and lifts d along it: v = −ω × c + (d/θ)ω.
interface LsI { c: V3; s: 1 | -1; deg: number; h: number }
const lsTh = ({ deg }: LsI) => deg * DEG;
// the lift is always upward (h·θ along +z), so the pitch along ω = s·z is s·h
const lsG = (i: LsI) => expTwist(screwTwist([0, 0, i.s], i.c, i.s * i.h), lsTh(i));
const lsV = (i: LsI): V3 => { const { xi } = logSE3(lsG(i)); return cl3([xi[0], xi[1], xi[2]]); };
const lsD = (i: LsI) => i.h * lsTh(i);
const logScrewV = defineProbe<LsI, V3>({
  id: 'rigid.log-se3/screw-v', concept: 'rigid.log-se3', pattern: 'place-point', prompt: 'Place the tip of v.', difficulty: 4,
  generate: (r) => ({ c: [r.sign(), r.sign(), 0], s: r.sign(), deg: r.pick([90, 120]), h: r.pick([0, 0.5, 0.5, 1]) }),
  scene: (i) => {
    const g = lsG(i), d = lsD(i), top = add3(i.c, [0, 0, 1.9]);
    const spin = Array.from({ length: 19 }, (_, k): V3 => { const a = (i.s * 1.4 * PI * k) / 18; return add3(add3(i.c, [0.4 * Math.cos(a), 0.4 * Math.sin(a), 0]), [0, 0, 1.5]); });
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.7, role: 'given', label: 'B0' },
      { k: 'frame3', g, len: 0.7, role: 'accent', label: 'B1' },
      { k: 'axis3', point: i.c, dir: [0, 0, 1], length: 4, role: 'given' },
      { k: 'path3', pts: spin, role: 'given', width: 2.5 }, arr3(spin[16]!, spin[18]!, 'given', undefined, 3),
      ...(d > 0 ? [arr3(add3(i.c, [0.15, 0.15, 0]), add3(i.c, [0.15, 0.15, d]), 'accent', `lift ${n(d, 2)}`, 3)] : []),
      t3(top, `turn ${i.deg}°`),
      { k: 'segment3', a: transOf(g) as V3, b: [transOf(g)[0]!, transOf(g)[1]!, 0], role: 'fixed', dash: true },
    ], cam(6.5, [0, 0, 0.5], -0.8, 0.5));
  },
  widget: () => ({ k: 'point3', start: [1.6, -1.6, 1.5], snap: 0.05 }),
  truth: lsV,
  tolerance: 0.2,
  reveal: (i) => [arr3([0, 0, 0], lsV(i), 'truth', 'v', 4), t3(add3(lsV(i), [0, 0, 0.4]), 'v = −ω×c + hω', 'truth')],
  hints: (i) => {
    const flat: V3 = [i.s * i.c[1], -i.s * i.c[0], 0];
    return [
      [ring3([0, 0, 0], 0.22), ring3(transOf(lsG(i)) as V3, 0.22)],
      [{ k: 'point3', at: i.c, role: 'hint', size: 0.08, label: `c = ${fmt3(i.c)}` }],
      [arr3([0, 0, 0], flat, 'hint', '−ω×c', 3)],
      [note3([-1.6, 1.6, 2.2], 'h = d/θ (radians)')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near3(p, i.c), hint: () => [note3([-1.6, 1.6, 1.8], 'v is not c')] },
    { test: (p, i) => i.h !== 0 && near3(p, [i.s * i.c[1], -i.s * i.c[0], 0]), hint: () => [note3([-1.6, 1.6, 1.8], 'it lifts too: add hω')] },
    { test: (p, i) => i.h !== 0 && near3(p, [i.s * i.c[1], -i.s * i.c[0], lsD(i)]) && !near3(lsV(i), [i.s * i.c[1], -i.s * i.c[0], lsD(i)]), hint: () => [note3([-1.6, 1.6, 1.8], 'divide d by θ')] },
    { test: (p, i) => near3(p, [-i.s * i.c[1], i.s * i.c[0], i.h]), hint: () => [note3([-1.6, 1.6, 1.8], 'sign: −ω × c')] },
  ],
});

export const probes = [
  fromFraction, gapAcrossZero, vertexStandard, powerSlope, carriedSlider, stretchCorner, motionToCurve,
  inverseTears, ellipsoidAxis, shellShare, polarFactor, twistMag, logScrewV,
];
