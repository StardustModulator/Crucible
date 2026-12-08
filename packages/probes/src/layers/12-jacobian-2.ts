// Chapter 3, part 2: how WELL an arm can move (manipulability, velocity ellipses, their
// measures), redundant arms (null-space motion, shortest rates, statics), closed chains
// (shared tip velocity, internal force, singular four-bars, slider–cranks, leg-driven
// platforms) and numerical inverse kinematics. Planar arms: angles in degrees, counter-
// clockwise; velocity arrows and ellipses are drawn at half scale (length = ½ × speed).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, note3,
  truthPoint, truthArrow, truthText, shuffled, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { svd, det, angleDiff, cross, norm } from '@crucible/math';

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
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
/** Angle between two lines (direction mod 180°), in degrees. */
const lineDiff = (a: number, b: number) => { const d = Math.abs(wrapD(a - b)); return Math.min(d, 180 - d); };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const inView = (p: V2, v: readonly number[], m = 0.3) => p[0] >= v[0]! + m && p[0] <= v[2]! - m && p[1] >= v[1]! + m && p[1] <= v[3]! - m;
const dg = (d: number) => `${n(d)}°`;
const VS = 0.5; // arrow length per unit speed
const sub = (k: number) => '₀₁₂₃₄₅₆₇₈₉'[k] ?? String(k);

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', dash = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
/** A curved arrow from angle a0 to a1 (degrees) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(14, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(addP(c, mulP(u(back), r)), addP(c, mulP(u(a1), r)), role, label)];
};
/** A joint-rate curl at c: counter-clockwise for w > 0, size grows with |w|. */
const rateCurl = (c: V2, w: number, role: Role = 'accent', label?: string, r = 0.5): El2[] => {
  if (Math.abs(w) < 1e-9) return label ? [txt(addP(c, [0.1, r + 0.35]), label, role, 14)] : [];
  const span = 50 + 40 * Math.min(Math.abs(w), 3), a0 = 100 - span / 2, a1 = 100 + span / 2;
  return [...curl(c, r, w > 0 ? a0 : a1, w > 0 ? a1 : a0, role), ...(label ? [txt(addP(c, [0.1, r + 0.4]), label, role, 14)] : [])];
};
const arm = (pts: readonly V2[], role: Role = 'given', extra: { opacity?: number; dash?: boolean; width?: number } = {}): El2 => ({ k: 'arm', pts, role, ...extra });
const grid = (step = 1, labels?: number): El2 => ({ k: 'grid', step, role: 'fixed', ...(labels ? { labels } : {}) });
const poly = (pts: readonly V2[], role: Role = 'accent', fill = true, width = 2, closed = true): El2 => ({ k: 'polyline', pts, closed, fill, role, width });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 22): El2 => ({ k: 'matrix', at, rows, role, cell });
/** A ground hatch under a pivot. */
const ground = (p: V2, role: Role = 'fixed'): El2 => poly([[p[0] - 0.3, p[1] - 0.3], [p[0] + 0.3, p[1] - 0.3], [p[0], p[1]]], role, true, 1.5);
const textCard = (s: string, size = 30): Scene2 => card([-2, -1, 2, 1], txt([0, 0], s, 'given', size));
const hdots = (pts: readonly V2[], role: Role = 'hint', size = 4): El2 => ({ k: 'dots', pts, role, size });

/** Planar serial chain: q are relative joint angles (deg). */
function fk(L: readonly number[], q: readonly number[], base: V2 = [0, 0]) {
  const pts: V2[] = [base]; let a = 0, p = base;
  L.forEach((l, i) => { a += q[i]!; p = addP(p, mulP(u(a), l)); pts.push(clP(p)); });
  return { pts, tip: pts[pts.length - 1]!, head: a };
}
/** Tip-velocity columns of a planar chain (one per joint): joint-to-tip arrow turned 90°. */
const cols = (pts: readonly V2[], tip: V2 = pts[pts.length - 1]!) => pts.slice(0, -1).map((p) => perpP(subP(tip, p)));
const combo = (cs: readonly V2[], w: readonly number[]): V2 => cs.reduce<V2>((s, c, i) => addP(s, mulP(c, w[i]!)), [0, 0]);
/** 2×2 tip Jacobian of a two-link arm. */
const jac2 = (L: readonly number[], q: readonly number[]): number[][] => { const c = cols(fk(L, q).pts); return [[c[0]![0], c[1]![0]], [c[0]![1], c[1]![1]]]; };
const applyJ = (J: readonly (readonly number[])[], w: V2): V2 => [J[0]![0]! * w[0] + J[0]![1]! * w[1], J[1]![0]! * w[0] + J[1]![1]! * w[1]];
/** Singular values and the long-axis direction (deg) of a 2×2 matrix's image ellipse. */
function sv2(J: readonly (readonly number[])[]) {
  const S = svd(J).S, smax = Math.max(...S), smin = Math.min(...S);
  const p = J[0]![0]! ** 2 + J[0]![1]! ** 2, s = J[1]![0]! ** 2 + J[1]![1]! ** 2, r = J[0]![0]! * J[1]![0]! + J[0]![1]! * J[1]![1]!;
  const aMax = (0.5 * Math.atan2(2 * r, p - s)) / D;
  return { smax, smin, aMax, aMin: aMax + 90, mu2: smax > 1e-12 ? smin / smax : 0, det: det(J) };
}
const armSv = (L: readonly number[], t2: number) => sv2(jac2(L, [0, t2]));
/** The image of the unit circle of joint rates: the velocity ellipse at c (scale k). */
const ellJ = (c: V2, J: readonly (readonly number[])[], k = VS, N = 48): V2[] =>
  Array.from({ length: N }, (_, i) => addP(c, mulP(applyJ(J, [Math.cos((2 * PI * i) / N), Math.sin((2 * PI * i) / N)]), k)));
/** An ellipse with semi-axes A, B, long axis at phi degrees. */
const ellAB = (c: V2, A: number, B: number, phi = 0, N = 48): V2[] =>
  Array.from({ length: N }, (_, i) => { const s = (2 * PI * i) / N, e = u(phi), f = perpP(e); return addP(c, addP(mulP(e, A * Math.cos(s)), mulP(f, B * Math.sin(s)))); });
const ellEl = (ps: readonly V2[], role: Role = 'accent', fill = false, width = 2.5, dash = false): El2 => ({ k: 'polyline', pts: ps, closed: true, fill, role, width, ...(dash ? { dash } : {}) });

/** Sketch truth helper: sample f over [a, b]. */
const samples = (f: (x: number) => number, a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => cl(f(a + ((b - a) * i) / (k - 1))));
const rmsTo = (ys: readonly number[], f: (x: number) => number, a: number, b: number) =>
  Math.sqrt(ys.reduce((s, y, i) => s + (y - f(a + ((b - a) * i) / (ys.length - 1))) ** 2, 0) / ys.length);
/** Plot axes for sketches. */
const axes2 = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string): El2[] => [
  { k: 'arrow', from: [x0, 0], to: [x1, 0], role: 'fixed', width: 1.5 },
  { k: 'arrow', from: [0, y0], to: [0, y1], role: 'fixed', width: 1.5 },
  { k: 'text', at: [x1 - 0.05, -0.32], text: xl, size: 15, role: 'fixed' },
  { k: 'text', at: [-0.32, y1 - 0.05], text: yl, size: 15, role: 'fixed' },
];
const ticks = (xs: readonly [number, string][], y = 0): El2[] => xs.flatMap(([x, s]) => [
  { k: 'segment', a: [x, y - 0.06], b: [x, y + 0.06], role: 'fixed', width: 1.5 } as El2,
  { k: 'text', at: [x, y - 0.28], text: s, size: 13, role: 'fixed' } as El2]);
const yticks = (ys: readonly [number, string][]): El2[] => ys.flatMap(([y, s]) => [
  { k: 'segment', a: [-0.06, y], b: [0.06, y], role: 'fixed', width: 1.5 } as El2,
  { k: 'text', at: [-0.3, y], text: s, size: 13, role: 'fixed' } as El2]);
/** Elbow sketches: the horizontal plot unit is 30° of elbow angle (x = 0 … 6 ↔ θ₂ = 0° … 180°). */
const XU = 30;
const thx = (x: number) => x * XU * D;
const ELBOW_TICKS: [number, string][] = [[1, '30°'], [2, '60°'], [3, '90°'], [4, '120°'], [5, '150°'], [6, '180°']];
/** A small elbow icon at plot position x: link 1 flat, link 2 turned by θ₂(x). */
const elbowIcon = (x: number, y: number, s = 0.32): El2 => ({ k: 'polyline', pts: [[x - s * 1.2, y], [x, y], addP([x, y], mulP(u(x * XU), s))], role: 'fixed', width: 2 });
/** Plot frame for an elbow sketch with y up to yTop. */
const elbowPlot = (yTop: number, yl: string, yt: readonly [number, string][]): El2[] => [
  ...axes2(0, 6.5, 0, yTop, 'θ₂', yl), ...ticks(ELBOW_TICKS), ...yticks(yt)];
const ELV = (yTop: number): [number, number, number, number] => [-0.8, -0.75, 7.2, yTop + 0.35];

// ═════════════ 1. manipulability ═════════════
const VA: [number, number, number, number] = [-4.5, -2.2, 6.5, 3.6];
/** Card view for one two-link arm pose (aspect ≈ 1.9). */
const VCARD: [number, number, number, number] = [-2.4, -1.3, 5.2, 2.7];
/** Main view above a row of cards (aspect ≈ 2.8). */
const VMAIN: [number, number, number, number] = [-5.5, -1.6, 8.5, 3.4];
const MAN_L = [[2, 1.5], [2, 1.2], [1.8, 1.5], [2.2, 1.2]];
const manPick = defineProbe<{ L: number[]; q1: number; t2s: number[]; answer: number }, number>({
  id: 'jacobian.manipulability/freest-pose', concept: 'jacobian.manipulability', pattern: 'pick-picture', prompt: 'Which pose moves easiest in every direction?', difficulty: 2,
  generate: (r) => {
    const L = r.pick(MAN_L), q1 = r.pick([10, 20, 30]), s = 1;
    const right = s * r.pick([80, 90, 100]);
    const wrong = r.shuffle([0, s * 15, s * 160, -s * 170, s * 25]).slice(0, 3);
    const sh = shuffled(r, right, wrong);
    return { L, q1, t2s: sh.options, answer: sh.answer };
  },
  scene: ({ L }) => scene2(VMAIN, grid(1), arm(fk(L, [20, 0]).pts, 'fixed', { opacity: 0.35 }), txt([-3, 2.6], 'four poses', 'given', 20),
    txt([-3, 1.9], `links ${n(L[0]!)} and ${n(L[1]!)}`, 'given', 15), txt([-3, 1.3], 'unit joint speeds', 'given', 15)),
  widget: ({ L, q1, t2s }) => ({ k: 'choice', options: t2s.map((t2) => card(VCARD, grid(1), arm(fk(L, [q1, t2]).pts), txt([-1.1, 2.2], `θ₂ = ${dg(t2)}`, 'accent', 20))) }),
  truth: ({ answer }) => answer,
  reveal: ({ L, q1, t2s, answer }) => { const { pts, tip } = fk(L, [q1, t2s[answer]!]); return [arm(pts, 'truth', { opacity: 0.6 }), ellEl(ellJ(tip, jac2(L, [q1, t2s[answer]!])), 'truth')]; },
  hints: ({ L }) => {
    const st = fk(L, [20, 0]), e = st.pts[1]!;
    return [
      [ring(e, 0.5), note([5.5, 2.8], 'elbow angle matters', 15)],
      [note([5.5, 2.2], 'straight: stuck', 15)],
      [arcE(e, 0.9, 20 + 60, 20 + 120, 'hint', 'near 90°')],
      [ellEl(ellJ(st.tip, jac2(L, [20, 0])), 'hint', false, 3), note(addP(st.tip, [0.6, -0.6]), 'flat: one way', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { t2s }) => Math.abs(t2s[p]!) < 1, hint: () => [note([5.5, 1.6], 'straight is singular', 15)] },
    { test: (p, { t2s }) => Math.abs(t2s[p]!) > 150, hint: () => [note([5.5, 1.6], 'folded is singular', 15)] },
  ],
});

const MP_L = [[2, 1], [2, 1.5], [1.5, 1.5], [1.6, 1], [2.5, 1]];
const manSketch = defineProbe<{ L: number[] }, number[]>({
  id: 'jacobian.manipulability/score-vs-elbow', concept: 'jacobian.manipulability', pattern: 'sketch-curve', prompt: 'Sketch the score as the elbow opens.', difficulty: 3,
  generate: (r) => ({ L: r.pick(MP_L) }),
  scene: ({ L }) => scene2(ELV(3.9), ...elbowPlot(3.9, 'µ', [[1, '1'], [2, '2'], [3, '3']]),
    txt([4.6, 3.7], 'µ = √det(JJᵀ)', 'given', 20), txt([4.6, 3.2], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15),
    elbowIcon(0.45, -0.62, 0.22), elbowIcon(3, -0.62, 0.22), elbowIcon(5.7, -0.62, 0.22)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 3.4 }),
  truth: ({ L }) => samples((x) => L[0]! * L[1]! * Math.abs(Math.sin(thx(x))), 0, 6, 25),
  reveal: ({ L }) => [{ k: 'curve', f: (x) => L[0]! * L[1]! * Math.abs(Math.sin(thx(x))), from: 0, to: 6, role: 'truth', width: 3 }],
  hints: ({ L }) => {
    const m = L[0]! * L[1]!;
    return [
      [ring([0, 0], 0.25), ring([6, 0], 0.25), note([0.75, 0.3], 'straight', 14), note([5.3, 0.3], 'folded', 14)],
      [note([3, m + 0.45], 'rises, then falls', 15)],
      [seg([0, m], [6, m], 'hint', 1.5, true), note([6.6, m], 'l₁l₂', 15)],
      [pt([1, m / 2], 'hint', '30°: half', 6), pt([3, m], 'hint', undefined, 6), pt([5, m / 2], 'hint', undefined, 6)],
    ];
  },
  misconceptions: [
    { test: (p) => p[p.length - 1]! > 0.8, hint: () => [note([5.2, 2.3], 'folded flat: zero', 15)] },
    { test: (p) => p[0]! > 0.8, hint: () => [note([0.9, 2.3], 'straight: zero', 15)] },
  ],
});

const manZero = defineProbe<{ L: number[]; q1: number; start: number }, number>({
  id: 'jacobian.manipulability/zero-elbow', concept: 'jacobian.manipulability', pattern: 'set-angle', prompt: 'Turn the forearm until the score is zero.', difficulty: 2,
  generate: (r) => {
    const L = r.pick([[2, 1.5], [1.8, 1.4], [2, 1.2]]), q1 = r.pick([0, 20, 35, 50]), start = q1 + r.sign() * r.pick([70, 90, 110]);
    return { L, q1, start };
  },
  scene: ({ L, q1 }) => {
    const e = mulP(u(q1), L[0]!);
    return scene2(VA, grid(1), arm([[0, 0], e]), circ(e, L[1]!, 'fixed', true), txt([-2.4, 3.0], 'µ = l₁ l₂ |sin θ₂|', 'given', 22), txt([-2.4, 2.3], 'forearm: drag', 'accent', 15));
  },
  widget: ({ L, q1, start }) => ({ k: 'angle', center: mulP(u(q1), L[0]!), radius: L[1]!, start: start * D }),
  truth: ({ q1 }) => q1 * D,
  judge: (p, { q1 }) => { const e = Math.min(angleDiff(p, q1 * D), angleDiff(p, (q1 + 180) * D)); return { ok: e <= 8 * D, err: e }; },
  reveal: ({ L, q1 }) => { const e = mulP(u(q1), L[0]!); return [seg(e, addP(e, mulP(u(q1), L[1]!)), 'truth', 5), seg(e, addP(e, mulP(u(q1 + 180), L[1]!)), 'truth', 3, true), truthText([-2.4, -1.2], 'straight or folded', 16)]; },
  hints: ({ L, q1 }) => {
    const e = mulP(u(q1), L[0]!);
    return [
      [ring(e, 0.5), note([-2.4, 1.6], 'only θ₂ matters', 15)],
      [note([-2.4, 1.0], 'sin θ₂ = 0', 16)],
      [seg([0, 0], addP(e, mulP(u(q1), 1.6)), 'hint', 1.5, true), note(addP(e, mulP(u(q1), 2.0)), 'link 1 line', 14)],
      [nudge(addP(e, mulP(u(q1 + 60), 1.2)), addP(e, mulP(u(q1 + 20), 1.3)), 'line up')],
    ];
  },
  misconceptions: [
    { test: (p, { q1 }) => angleDiff(p, (q1 + 90) * D) < 15 * D || angleDiff(p, (q1 - 90) * D) < 15 * D, hint: () => [note([-2.4, 0.4], '90° is the best', 15)] },
  ],
});
P.push(manPick, manSketch, manZero);

/** A view that holds every point with padding, widened to the given aspect (width / height). */
function fitView(pts: readonly V2[], aspect = 1.9, pad = 0.5): [number, number, number, number] {
  let x0 = Math.min(...pts.map((p) => p[0])) - pad, x1 = Math.max(...pts.map((p) => p[0])) + pad;
  let y0 = Math.min(...pts.map((p) => p[1])) - pad, y1 = Math.max(...pts.map((p) => p[1])) + pad;
  const w = x1 - x0, h = y1 - y0;
  if (w / h < aspect) { const e = (h * aspect - w) / 2; x0 -= e; x1 += e; } else { const e = (w / aspect - h) / 2; y0 -= e; y1 += e; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
}
const ARM_L = [[2, 1.5], [2, 1.2], [1.8, 1.5], [2.2, 1.4]];

// ═════════════ 2. velocity ellipse ═════════════
const VE: [number, number, number, number] = [-4.6, -2.6, 7.4, 3.6];
const veLong = defineProbe<{ L: number[]; q: number[] }, V2>({
  id: 'jacobian.velocity-ellipsoid/long-axis', concept: 'jacobian.velocity-ellipsoid', pattern: 'place-vector', prompt: 'Draw the ellipse’s long semi-axis.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const L = r.pick(ARM_L), q = [r.pick([-20, 0, 20]), r.sign() * r.pick([40, 50, 60, 120, 130])];
      const { pts, tip } = fk(L, q), s = sv2(jac2(L, q)), a = mulP(u(s.aMax), VS * s.smax);
      const ok = s.mu2 < 0.6 && inView(addP(tip, a), VE, 0.4) && inView(subP(tip, a), VE, 0.4) && pts.every((p) => inView(p, VE, 0.4))
        && cols(pts).every((c) => inView(addP(tip, mulP(c, VS)), VE, 0.3));
      if (ok || k > 80) return { L, q };
    }
  },
  scene: ({ L, q }) => {
    const { pts, tip } = fk(L, q), c = cols(pts);
    return scene2(VE, grid(1), arm(pts), ...c.map((ci, i) => arr(tip, addP(tip, mulP(ci, VS)), 'accent', `θ̇${sub(i + 1)} = 1`, 2)),
      txt([-2.6, 3.0], '‖θ̇‖ = 1', 'given', 22), txt([-2.6, 2.4], 'all unit rates', 'given', 15));
  },
  widget: ({ L, q }) => { const { tip } = fk(L, q), s = sv2(jac2(L, q)); return { k: 'vector', from: tip, start: clP(addP(tip, mulP(u(s.aMin), 0.45))), snap: 0.1 }; },
  truth: ({ L, q }) => {
    const { tip } = fk(L, q), s = sv2(jac2(L, q)); let a = mulP(u(s.aMax), VS * s.smax);
    if (a[0] - a[1] < 0) a = mulP(a, -1);
    return clP(addP(tip, a));
  },
  judge: (p, { L, q }) => {
    const { tip } = fk(L, q), s = sv2(jac2(L, q)), a = mulP(u(s.aMax), VS * s.smax);
    const e = Math.min(dst(p, addP(tip, a)), dst(p, subP(tip, a))); return { ok: e <= 0.3, err: e };
  },
  reveal: ({ L, q }) => {
    const { tip } = fk(L, q), J = jac2(L, q), s = sv2(J), a = mulP(u(s.aMax), VS * s.smax);
    return [ellEl(ellJ(tip, J), 'truth'), truthArrow(tip, addP(tip, a), `σ_max = ${n(s.smax, 1)}`), seg(tip, subP(tip, a), 'truth', 2, true)];
  },
  hints: ({ L, q }) => {
    const { pts, tip } = fk(L, q), c = cols(pts), J = jac2(L, q);
    const samp = Array.from({ length: 8 }, (_, i) => addP(tip, mulP(applyJ(J, u(i * 45)), VS)));
    return [
      [ring(addP(tip, mulP(c[0]!, VS)), 0.3), ring(addP(tip, mulP(c[1]!, VS)), 0.3)],
      [note([-2.6, 1.8], 'longest J θ̇', 16)],
      [hdots(samp, 'hint', 5), note([-2.6, 1.2], 'dots: 8 unit rates', 14)],
      [ellEl(ellJ(tip, J), 'hint', false, 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, { L, q }) => { const { pts, tip } = fk(L, q); return cols(pts).some((c) => dst(p, addP(tip, mulP(c, VS))) < 0.3 || dst(p, subP(tip, mulP(c, VS))) < 0.3); }, hint: () => [note([-2.6, 0.6], 'a column is not an axis', 14)] },
    { test: (p, { L, q }) => { const { tip } = fk(L, q), s = sv2(jac2(L, q)); return lineDiff(angOf(subP(p, tip)), s.aMin) < 15; }, hint: () => [note([-2.6, 0.6], 'that is the short one', 14)] },
  ],
});

const veStraight = defineProbe<{ L: number[]; q1: number; ta: number; tb: number; opts: number[]; answer: number }, number>({
  id: 'jacobian.velocity-ellipsoid/elbow-straightens', concept: 'jacobian.velocity-ellipsoid', pattern: 'pick-picture', prompt: 'The elbow straightens. Pick the new ellipse.', difficulty: 2,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const L = r.pick(ARM_L), s = r.sign(), ta = s * r.pick([85, 95, 105]), tb = s * r.pick([15, 20, 25]), q1 = r.pick([-10, 0, 10]);
      const sa = sv2(jac2(L, [q1, ta]));
      const sh = shuffled(r, 0, [1, 2, 3]);
      if (sa.mu2 < 0.75 || k > 40) return { L, q1, ta, tb, opts: sh.options, answer: sh.answer };
    }
  },
  scene: ({ L, q1, ta, tb }) => {
    const A = fk(L, [q1, ta]), B = fk(L, [q1, tb]);
    const v = fitView([...A.pts, ...B.pts, ...ellJ(A.tip, jac2(L, [q1, ta]))], 2.8, 0.6);
    return scene2(v, grid(1), arm(B.pts, 'fixed', { opacity: 0.45, dash: true }), arm(A.pts), ellEl(ellJ(A.tip, jac2(L, [q1, ta])), 'accent'),
      ...curl(A.pts[1]!, 0.6, q1 + ta, q1 + (ta + tb) / 2, 'hint'),
      txt(addP(B.tip, [0, -0.6]), 'after', 'fixed', 15), txt(addP(A.tip, [0, 0.5]), 'before', 'given', 15));
  },
  widget: ({ L, q1, ta, tb, opts }) => {
    const B = fk(L, [q1, tb]), Jb = jac2(L, [q1, tb]), Ja = jac2(L, [q1, ta]), sb = sv2(Jb);
    const shapes: V2[][] = [ellJ(B.tip, Jb), ellJ(B.tip, Ja), ellAB(B.tip, VS * sb.smax, VS * sb.smin, sb.aMax + 90), ellAB(B.tip, VS * sb.smax * 0.8, VS * sb.smax * 0.8)];
    const v = fitView([...B.pts, ...shapes.flat()], 1.9, 0.4);
    return { k: 'choice', options: opts.map((o) => card(v, grid(1), arm(B.pts, 'fixed', { opacity: 0.8 }), ellEl(shapes[o]!, 'accent', true, 3))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ L, q1, tb }) => { const B = fk(L, [q1, tb]); return [arm(B.pts, 'truth', { opacity: 0.4 }), ellEl(ellJ(B.tip, jac2(L, [q1, tb])), 'truth')]; },
  hints: ({ L, q1, ta, tb }) => {
    const A = fk(L, [q1, ta]), B = fk(L, [q1, tb]), Jb = jac2(L, [q1, tb]);
    const along = unitP(B.tip);
    return [
      [ring(B.pts[1]!, 0.45)],
      [note(addP(B.tip, [0, 1.0]), 'nearer straight', 15)],
      [arr(B.tip, addP(B.tip, mulP(along, 0.9)), 'hint', 'slow here'), arr(B.tip, addP(B.tip, mulP(along, -0.9)), 'hint')],
      [...[0, 1].map((i) => arr(B.tip, addP(B.tip, mulP(cols(B.pts)[i]!, VS)), 'hint')), note(addP(A.tip, [0, -0.6]), 'columns nearly ∥', 14), hdots([applyJ(Jb, [0.7, 0.7])].map((w) => addP(B.tip, mulP(w, VS))), 'hint', 5)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 1, hint: ({ L, q1, tb }) => [note(addP(fk(L, [q1, tb]).tip, [0, -1.2]), 'shape follows the pose', 14)] },
    { test: (p, { opts }) => opts[p] === 3, hint: ({ L, q1, tb }) => [note(addP(fk(L, [q1, tb]).tip, [0, -1.2]), 'straighter = flatter', 14)] },
  ],
});

const VSA: [number, number, number, number] = [-3.8, -3.3, 8.6, 3.3];
const veAxes = defineProbe<{ c1: V2; c2: V2; long: boolean }, number>({
  id: 'jacobian.velocity-ellipsoid/semi-axis', concept: 'jacobian.velocity-ellipsoid', pattern: 'set-value', prompt: 'Set the semi-axis marked ?', difficulty: 2,
  generate: (r) => {
    const tilt = r() < 0.5, long = r() < 0.5;
    if (tilt) {
      const [a, b] = r.shuffle([1, 2, 3]).slice(0, 2) as [number, number], s = r.sign();
      const c1 = clP(mulP([0.6, 0.8], a * s)), c2 = clP(mulP([-0.8, 0.6], b));
      return r() < 0.5 ? { c1, c2, long } : { c1: c2, c2: c1, long };
    }
    const [a, b] = r.shuffle([0.5, 1, 1.5, 2, 2.5, 3]).slice(0, 2) as [number, number];
    return r() < 0.5 ? { c1: [a, 0] as V2, c2: [0, b * r.sign()] as V2, long } : { c1: [0, a] as V2, c2: [-b, 0] as V2, long };
  },
  scene: ({ c1, c2, long }) => scene2(VSA, grid(1, 1), circ([0, 0], 1, 'fixed', true), arr([0, 0], c1, 'accent', 'col 1', 3), arr([0, 0], c2, 'accent', 'col 2', 3),
    txt([5.3, 2.6], 'J =', 'given', 22), mat([5.9, 3.0], [[c1[0], c2[0]], [c1[1], c2[1]]], 'given', 28),
    txt([6.0, 0.4], long ? 'long = ?' : 'short = ?', 'accent', 24), txt([6.0, -0.4], 'semi-axis', 'given', 15), txt([6.0, -1.4], 'dashed: ‖θ̇‖ = 1', 'fixed', 14)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ c1, c2, long }) => cl(long ? Math.max(lenP(c1), lenP(c2)) : Math.min(lenP(c1), lenP(c2))),
  reveal: ({ c1, c2, long }) => {
    const a = lenP(c1) >= lenP(c2) ? c1 : c2, b = lenP(c1) >= lenP(c2) ? c2 : c1, ax = long ? a : b;
    return [ellEl(ellJ([0, 0], [[c1[0], c2[0]], [c1[1], c2[1]]], 1), 'truth'), truthArrow([0, 0], ax, n(lenP(ax)))];
  },
  hints: ({ c1, c2, long }) => {
    const a = lenP(c1) >= lenP(c2) ? c1 : c2, b = lenP(c1) >= lenP(c2) ? c2 : c1, ax = long ? a : b;
    return [
      [box([6.5, 2.3], 2.8, 1.8)],
      [note([6.0, -2.2], 'columns ⟂: axes', 15)],
      [note([6.0, -2.8], long ? 'the longer column' : 'the shorter column', 15)],
      [seg([0, 0], ax, 'hint', 5), note(addP(mulP(ax, 0.5), [0.5, 0.4]), `√(${n(ax[0])}² + ${n(ax[1])}²)`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { c1, c2, long }) => Math.abs(p - (long ? Math.min(lenP(c1), lenP(c2)) : Math.max(lenP(c1), lenP(c2)))) < 0.01, hint: ({ long }) => [note([6.0, -2.2], long ? 'that is the short one' : 'that is the long one', 14)] },
    { test: (p, { c1, c2 }) => Math.abs(p - Math.max(lenP(c1), lenP(c2)) * 2) < 0.01 || Math.abs(p - Math.min(lenP(c1), lenP(c2)) * 2) < 0.01, hint: () => [note([6.0, -2.2], 'half, not whole', 14)] },
  ],
});
P.push(veLong, veStraight, veAxes);

// ═════════════ 3. smallest singular value µ1 ═════════════
const msSlow = defineProbe<{ L: number[]; q: number[] }, V2>({
  id: 'jacobian.min-singular-value/slowest-direction', concept: 'jacobian.min-singular-value', pattern: 'place-vector', prompt: 'Draw the way the tip moves slowest.', difficulty: 2,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const L = r.pick(ARM_L), q = [r.pick([-15, 0, 15, 30]), r.sign() * r.pick([15, 20, 25, 30, 150, 155])];
      const s = sv2(jac2(L, q)), { pts } = fk(L, q);
      if ((lineDiff(s.aMin, -45) > 30 && pts.every((p) => inView(p, VE, 0.5))) || k > 80) return { L, q };
    }
  },
  scene: ({ L, q }) => { const { pts } = fk(L, q); return scene2(VE, grid(1), arm(pts), txt([-2.6, 3.0], 'unit joint speeds', 'given', 16), txt([-2.6, 2.4], 'slowest way?', 'accent', 18)); },
  widget: ({ L, q }) => { const { tip } = fk(L, q), s = sv2(jac2(L, q)); return { k: 'vector', from: tip, start: clP(addP(tip, mulP(u(s.aMax), 1.1))), snap: 0.1 }; },
  truth: ({ L, q }) => { const { tip } = fk(L, q), s = sv2(jac2(L, q)); return clP(addP(tip, mulP(u(s.aMin), 1.2))); },
  judge: (p, { L, q }) => {
    const { tip } = fk(L, q), s = sv2(jac2(L, q)), d = subP(p, tip);
    if (lenP(d) < 0.4) return { ok: false, err: 99 };
    const e = lineDiff(angOf(d), s.aMin); return { ok: e <= 15, err: e };
  },
  reveal: ({ L, q }) => {
    const { tip } = fk(L, q), J = jac2(L, q), s = sv2(J);
    return [ellEl(ellJ(tip, J), 'truth'), truthArrow(tip, addP(tip, mulP(u(s.aMin), 1.2)), `µ₁ = ${n(s.smin, 1)}`), arr(tip, addP(tip, mulP(u(s.aMin), -1.2)), 'truth', undefined, 2)];
  },
  hints: ({ L, q }) => {
    const { pts, tip } = fk(L, q), c = cols(pts);
    return [
      [ring(tip, 0.45)],
      [note([-2.6, 1.8], 'along or across?', 15)],
      [...c.map((ci) => arr(tip, addP(tip, mulP(ci, VS)), 'hint')), note([-2.6, 1.2], 'both columns', 15)],
      [seg([0, 0], addP(tip, mulP(unitP(tip), 1.2)), 'hint', 1.5, true), note([-2.6, 0.6], 'no column here', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { L, q }) => { const { tip } = fk(L, q), s = sv2(jac2(L, q)); return lenP(subP(p, tip)) > 0.4 && lineDiff(angOf(subP(p, tip)), s.aMax) < 20; }, hint: () => [note([-2.6, 0.0], 'that way is fastest', 15)] },
  ],
});

const VMU: [number, number, number, number] = [-5.4, -3.3, 7.6, 3.3];
const msSet = defineProbe<{ A: number; B: number; phi: number }, number>({
  id: 'jacobian.min-singular-value/set-mu1', concept: 'jacobian.min-singular-value', pattern: 'set-value', prompt: 'Set µ₁ for this velocity ellipse.', difficulty: 1,
  generate: (r) => {
    const [A, B] = r.pick([[3, 1], [2.5, 1], [3, 1.5], [2, 0.5], [3, 2], [2.5, 0.5], [2, 1.5], [3, 0.5]] as const);
    return { A, B, phi: r.pick([0, 90]) };
  },
  scene: ({ A, B, phi }) => scene2(VMU, grid(1, 1), ellEl(ellAB([0, 0], A, B, phi), 'accent', true, 3), seg([0, 0], mulP(u(phi), A), 'given', 1.5, true), seg([0, 0], mulP(u(phi + 90), B), 'given', 1.5, true),
    txt([5.3, 2.4], 'µ₁ = σ_min', 'given', 22), txt([5.3, 1.6], 'unit joint speeds', 'given', 14)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 4, display: 'slider' }),
  truth: ({ B }) => B,
  tolerance: 0.125,
  reveal: ({ B, phi }) => [truthArrow([0, 0], mulP(u(phi + 90), B), `µ₁ = ${n(B)}`)],
  hints: ({ A, B, phi }) => [
    [ring(mulP(u(phi + 90), B), 0.4), ring(mulP(u(phi), A), 0.4)],
    [note([5.3, 0.6], 'the slow direction', 15)],
    [note([5.3, 0.0], 'shorter half-axis', 15)],
    [seg([0, 0], mulP(u(phi + 90), B), 'hint', 5), note([5.3, -0.6], 'count grid squares', 14)],
  ],
  misconceptions: [
    { test: (p, { A }) => Math.abs(p - A) < 0.1, hint: () => [note([5.3, -1.4], 'that is σ_max', 15)] },
    { test: (p, { B }) => Math.abs(p - 2 * B) < 0.1, hint: () => [note([5.3, -1.4], 'half-axis, not width', 15)] },
  ],
});

const SIG_L = [[2, 1], [2, 1.5], [1.5, 1.5], [1.6, 1], [2.4, 1.2]];
const msSketch = defineProbe<{ L: number[] }, number[]>({
  id: 'jacobian.min-singular-value/mu1-vs-elbow', concept: 'jacobian.min-singular-value', pattern: 'sketch-curve', prompt: 'Sketch µ₁ as the elbow opens.', difficulty: 3,
  generate: (r) => ({ L: r.pick(SIG_L) }),
  scene: ({ L }) => scene2(ELV(2.4), ...elbowPlot(2.4, 'µ₁', [[0.5, '0.5'], [1, '1'], [1.5, '1.5'], [2, '2']]),
    txt([4.6, 2.25], 'µ₁ = σ_min(J)', 'given', 20), txt([4.6, 1.9], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15),
    elbowIcon(0.45, -0.55, 0.2), elbowIcon(3, -0.55, 0.2), elbowIcon(5.7, -0.55, 0.2)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 2.2 }),
  truth: ({ L }) => samples((x) => armSv(L, x * XU).smin, 0, 6, 25),
  reveal: ({ L }) => [{ k: 'curve', f: (x) => armSv(L, x * XU).smin, from: 0, to: 6, role: 'truth', width: 3 }],
  hints: ({ L }) => {
    const m = Math.max(...samples((x) => armSv(L, x * XU).smin, 0, 6, 25)), x90 = armSv(L, 90).smin;
    return [
      [ring([0, 0], 0.25), ring([6, 0], 0.25)],
      [note([3, Math.min(m + 0.35, 2.2)], 'zero at ends', 15)],
      [seg([0, m], [6, m], 'hint', 1.5, true), note([6.6, m], 'peak', 14)],
      [pt([3, x90], 'hint', `90°: ${n(x90, 1)}`, 6)],
    ];
  },
  misconceptions: [
    { test: (p) => p[0]! > 0.4 || p[p.length - 1]! > 0.4, hint: () => [note([3, 0.3], 'singular ends: µ₁ = 0', 15)] },
  ],
});
P.push(msSlow, msSet, msSketch);

// ═════════════ 4. inverse condition number µ2 ═════════════
const icRatio = defineProbe<{ A: number; B: number; phi: number }, number>({
  id: 'jacobian.inverse-condition-number/axes-ratio', concept: 'jacobian.inverse-condition-number', pattern: 'set-value', prompt: 'Set µ₂ for this ellipse.', difficulty: 1,
  generate: (r) => {
    const [A, B] = r.pick([[4, 1], [2, 1], [4, 3], [5, 1], [5, 4], [5, 2], [5, 3], [4, 2]] as const);
    return { A, B, phi: r.pick([0, 20, -20, 30]) };
  },
  scene: ({ A, B, phi }) => {
    const k = 3 / A;
    return scene2([-5.6, -3.2, 7.4, 3.2], ellEl(ellAB([0, 0], A * k, B * k, phi), 'accent', true, 3),
      arr([0, 0], mulP(u(phi), A * k), 'given', `σ_max = ${A}`, 2), arr([0, 0], mulP(u(phi + 90), B * k), 'given', `σ_min = ${B}`, 2),
      txt([5.3, 2.4], 'µ₂ = σ_min / σ_max', 'given', 20), txt([5.3, 1.6], '1 = round', 'fixed', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.05, start: 1, display: 'slider' }),
  truth: ({ A, B }) => cl(B / A),
  tolerance: 0.025,
  reveal: ({ A, B }) => [truthText([5.3, -1.6], `${B} / ${A} = ${n(B / A)}`, 22)],
  hints: ({ A, B, phi }) => {
    const k = 3 / A;
    return [
      [box([5.3, 2.4], 4.0, 0.7)],
      [note([5.3, 0.8], 'small over big', 15)],
      [note([5.3, 0.2], B / A < 0.5 ? 'under ½' : 'over ½', 15)],
      [ellEl(ellAB([0, 0], B * k, B * k), 'hint', false, 2, true), note([5.3, -0.5], `how many ${B}s in ${A}?`, 14)],
    ];
    void phi;
  },
  misconceptions: [
    { test: (p, { A, B }) => Math.abs(p - (1 - B / A)) < 0.02 && Math.abs(B / A - 0.5) > 0.01, hint: () => [note([5.3, -2.4], 'ratio, not gap', 15)] },
    { test: (p) => Math.abs(p - 1) < 0.02, hint: () => [note([5.3, -2.4], '1 means a circle', 15)] },
  ],
});

const IC_T = [20, 45, 70, 90, 110, 135, 160];
const icPick = defineProbe<{ L: number[]; q1: number; t2s: number[]; answer: number }, number>({
  id: 'jacobian.inverse-condition-number/roundest-pose', concept: 'jacobian.inverse-condition-number', pattern: 'pick-picture', prompt: 'Pick the pose with µ₂ closest to 1.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const L = r.pick([[2, 1.5], [1.5, 1.5], [2, 1.2], [1.4, 1], [2.1, 1.5]]), s = r.sign();
      const t2s = r.shuffle([...IC_T]).slice(0, 4).map((t) => s * t);
      const m = t2s.map((t) => armSv(L, t).mu2), best = Math.max(...m), second = [...m].sort((a, b) => b - a)[1]!;
      if (best - second > 0.12 || k > 100) return { L, q1: r.pick([0, 10, 20]), t2s, answer: m.indexOf(best) };
    }
  },
  scene: ({ L }) => scene2(VMAIN, grid(1), arm(fk(L, [20, 0]).pts, 'fixed', { opacity: 0.35 }), txt([-3, 2.6], 'µ₂ = σ_min / σ_max', 'given', 20),
    txt([-3, 1.9], `links ${n(L[0]!)} and ${n(L[1]!)}`, 'given', 15)),
  widget: ({ L, q1, t2s }) => {
    const v = fitView(t2s.flatMap((t) => fk(L, [q1, t]).pts).concat([[0, 2.3], [0, -0.8]]), 1.9, 0.6);
    return { k: 'choice', options: t2s.map((t2) => card(v, grid(1), arm(fk(L, [q1, t2]).pts), txt([v[0] + 1.6, v[3] - 0.5], `θ₂ = ${dg(t2)}`, 'accent', 20))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ L, t2s, answer }) => { const B = fk(L, [20, t2s[answer]!]); return [arm(B.pts, 'truth', { opacity: 0.5 }), ellEl(ellJ(B.tip, jac2(L, [20, t2s[answer]!])), 'truth')]; },
  hints: ({ L }) => {
    const st = fk(L, [20, 0]);
    return [
      [ring(st.pts[1]!, 0.5), note([5.5, 2.8], 'elbow angle decides', 15)],
      [note([5.5, 2.2], 'roundest ellipse wins', 15)],
      [note([5.5, 1.6], 'far from 0° and 180°', 14)],
      [ellEl(ellJ(st.tip, jac2(L, [20, 0])), 'hint', false, 3), note(addP(st.tip, [0.6, -0.7]), 'straight: µ₂ = 0', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { t2s }) => Math.abs(t2s[p]!) <= 20 || Math.abs(t2s[p]!) >= 160, hint: () => [note([5.5, 1.0], 'near singular: flat', 15)] },
  ],
});

const icSketch = defineProbe<{ L: number[] }, number[]>({
  id: 'jacobian.inverse-condition-number/mu2-vs-elbow', concept: 'jacobian.inverse-condition-number', pattern: 'sketch-curve', prompt: 'Sketch µ₂ as the elbow opens.', difficulty: 3,
  generate: (r) => ({ L: r.pick(SIG_L) }),
  scene: ({ L }) => scene2(ELV(1.3), ...elbowPlot(1.3, 'µ₂', [[0.5, '0.5'], [1, '1']]),
    { k: 'segment', a: [0, 1], b: [6.3, 1], role: 'fixed', dash: true, width: 1 },
    txt([4.6, 1.22], 'µ₂ = σ_min / σ_max', 'given', 18), txt([1.6, 1.22], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15),
    elbowIcon(0.45, -0.4, 0.15), elbowIcon(3, -0.4, 0.15), elbowIcon(5.7, -0.4, 0.15)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 1.1 }),
  truth: ({ L }) => samples((x) => armSv(L, x * XU).mu2, 0, 6, 25),
  reveal: ({ L }) => [{ k: 'curve', f: (x) => armSv(L, x * XU).mu2, from: 0, to: 6, role: 'truth', width: 3 }],
  hints: ({ L }) => {
    const ys = samples((x) => armSv(L, x * XU).mu2, 0, 6, 25), m = Math.max(...ys), xm = (ys.indexOf(m) / 24) * 6;
    return [
      [ring([0, 0], 0.2), ring([6, 0], 0.2)],
      [note([3, 0.15], 'zero at ends', 15)],
      [seg([0, m], [6, m], 'hint', 1.5, true), note([6.6, m], 'peak', 14)],
      [pt([xm, m], 'hint', `${n(xm * XU)}°`, 6)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.max(...p) > 0.98 && !p.some((y) => y > 1.05), hint: ({ L }) => [note([3, 0.45], armSv(L, 135).mu2 > 0.97 ? 'only one top' : 'never quite 1 here', 14)] },
  ],
});
P.push(icRatio, icPick, icSketch);

// ═════════════ 5. determinant µ3 ═════════════
const dmProd = defineProbe<{ A: number; B: number; phi: number }, number>({
  id: 'jacobian.det-measure/axes-product', concept: 'jacobian.det-measure', pattern: 'set-value', prompt: 'Set det J for this ellipse.', difficulty: 1,
  generate: (r) => ({ A: r.pick([2, 3, 4, 5]), B: r.pick([0.5, 1, 1.5]), phi: r.pick([0, 15, -15, 30]) }),
  scene: ({ A, B, phi }) => {
    const k = 3 / A;
    return scene2([-5.6, -3.2, 7.4, 3.2], ellEl(ellAB([0, 0], A * k, Math.max(B * k, 0.25), phi), 'accent', true, 3),
      arr([0, 0], mulP(u(phi), A * k), 'given', `σ₁ = ${n(A)}`, 2), arr([0, 0], mulP(u(phi + 90), Math.max(B * k, 0.25)), 'given', `σ₂ = ${n(B)}`, 2),
      txt([5.3, 2.4], 'µ₃ = det J', 'given', 22), txt([5.3, 1.6], 'square J', 'fixed', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 10, display: 'slider' }),
  truth: ({ A, B }) => cl(A * B),
  reveal: ({ A, B }) => [truthText([5.3, -1.6], `${n(A)} × ${n(B)} = ${n(A * B)}`, 22)],
  hints: ({ A, B, phi }) => {
    const k = 3 / A;
    return [
      [ring(mulP(u(phi), A * k), 0.4), ring(mulP(u(phi + 90), Math.max(B * k, 0.25)), 0.4)],
      [note([5.3, 0.8], 'multiply the σ’s', 15)],
      [note([5.3, 0.2], B < 1 ? `less than ${n(A)}` : `at least ${n(A)}`, 15)],
      [note([5.3, -0.5], `${n(A)} × ${n(B)}`, 18)],
    ];
  },
  misconceptions: [
    { test: (p, { A, B }) => Math.abs(p - (A + B)) < 0.01 && A * B !== A + B, hint: () => [note([5.3, -2.4], 'product, not sum', 15)] },
    { test: (p, { A, B }) => Math.abs(p - A / B) < 0.01 && B !== 1, hint: () => [note([5.3, -2.4], 'product, not ratio', 15)] },
  ],
});

const DM_TPL: [number, number][] = [[1.6, 0.75], [1.1, 1.5], [1.2, 0.5], [0.8, 1.0]]; // [0]: bigger det but flatter
const dmPick = defineProbe<{ A0: number; B0: number; opts: number[]; answer: number }, number>({
  id: 'jacobian.det-measure/bigger-but-flatter', concept: 'jacobian.det-measure', pattern: 'pick-picture', prompt: 'Pick: bigger det J, but less round.', difficulty: 3,
  generate: (r) => {
    const [A0, B0] = r.pick([[2, 1], [2.5, 1], [2, 1.2], [2.5, 1.5]] as const), sh = shuffled(r, 0, [1, 2, 3]);
    return { A0, B0, opts: sh.options, answer: sh.answer };
  },
  scene: ({ A0, B0 }) => scene2([-7, -1.9, 7, 3.1], ellEl(ellAB([-3, 0.6], A0, B0), 'given', true, 3), txt([-3, 0.6], `${n(A0)} × ${n(B0)}`, 'given', 18),
    txt([3.6, 2.2], 'reference', 'given', 18), txt([3.6, 1.4], `det = ${n(A0 * B0)}`, 'given', 18), txt([3.6, 0.6], `µ₂ = ${n(B0 / A0)}`, 'given', 18)),
  widget: ({ A0, B0, opts }) => {
    const m = A0 * 1.6 + 0.3;
    return { k: 'choice', options: opts.map((o) => { const [a, b] = [cl(A0 * DM_TPL[o]![0]), cl(B0 * DM_TPL[o]![1])]; return card([-m * 1.1, -m * 0.58, m * 1.1, m * 0.58], ellEl(ellAB([0, 0], a, b), 'accent', true, 3), txt([0, 0], `${n(a)} × ${n(b)}`, 'given', 18)); }) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ A0, B0 }) => { const a = A0 * DM_TPL[0]![0], b = B0 * DM_TPL[0]![1]; return [truthText([3.6, -0.4], `det ${n(a * b)}, µ₂ ${n(b / a)}`, 18)]; },
  hints: ({ A0, B0 }) => [
    [box([3.6, 1.0], 3.2, 1.6)],
    [note([3.6, -0.3], 'det: multiply', 15)],
    [note([3.6, -0.9], 'roundness: small / big', 15)],
    [note([3.6, -1.5], `need > ${n(A0 * B0)}, < ${n(B0 / A0)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 1, hint: () => [note([-3, 2.6], 'that one is rounder', 15)] },
    { test: (p, { opts }) => opts[p] === 2, hint: () => [note([-3, 2.6], 'det got smaller', 15)] },
  ],
});

const dmSketch = defineProbe<{ L: number[] }, number[]>({
  id: 'jacobian.det-measure/det-vs-elbow', concept: 'jacobian.det-measure', pattern: 'sketch-curve', prompt: 'Sketch det J from −180° to 180°.', difficulty: 3,
  generate: (r) => ({ L: r.pick([[2, 1], [1.5, 1], [2, 1.5], [1.5, 1.5]]) }),
  scene: ({ L }) => {
    const m = L[0]! * L[1]!;
    return scene2([-7.2, -3.6, 7.6, 3.6], ...axes2(-6.4, 6.6, -3.3, 3.3, 'θ₂', 'det'), ...ticks([[-6, '−180°'], [-3, '−90°'], [3, '90°'], [6, '180°']]),
      ...yticks([[1, '1'], [2, '2'], [3, '3'], [-1, '−1'], [-2, '−2'], [-3, '−3']]),
      txt([-3.6, 3.0], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 16), txt([3.6, -3.0], 'signed, not |det|', 'fixed', 14));
    void m;
  },
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 33, yMin: -3.3, yMax: 3.3 }),
  truth: ({ L }) => samples((x) => L[0]! * L[1]! * Math.sin(thx(x)), -6, 6, 33),
  reveal: ({ L }) => [{ k: 'curve', f: (x) => L[0]! * L[1]! * Math.sin(thx(x)), from: -6, to: 6, role: 'truth', width: 3 }],
  hints: ({ L }) => {
    const m = L[0]! * L[1]!;
    return [
      [ring([0, 0], 0.3), ring([-6, 0], 0.3), ring([6, 0], 0.3)],
      [note([3, m + 0.35], 'elbow up: +', 15), note([-3, -m - 0.35], 'elbow down: −', 15)],
      [seg([-6, m], [6, m], 'hint', 1.5, true), seg([-6, -m], [6, -m], 'hint', 1.5, true)],
      [pt([3, m], 'hint', 'l₁l₂', 6), pt([-3, -m], 'hint', undefined, 6)],
    ];
  },
  misconceptions: [
    { test: (p, { L }) => rmsTo(p, (x) => L[0]! * L[1]! * Math.abs(Math.sin(thx(x))), -6, 6) < 0.5, hint: () => [note([-3, 2.4], 'det has a sign', 15)] },
    { test: (p, { L }) => rmsTo(p, (x) => -L[0]! * L[1]! * Math.sin(thx(x)), -6, 6) < 0.6, hint: () => [note([-3, 2.4], 'θ₂ > 0: det > 0', 15)] },
  ],
});
P.push(dmProd, dmPick, dmSketch);
