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

const vsView = (L: number[], q1: number, ta: number, tb: number) => {
  const A = fk(L, [q1, ta]), B = fk(L, [q1, tb]), v = fitView([...A.pts, ...B.pts, ...ellJ(A.tip, jac2(L, [q1, ta]))], 2.0, 0.6);
  return [v[0], v[1], v[2] + 3, v[3]] as [number, number, number, number];
};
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
    const A = fk(L, [q1, ta]), B = fk(L, [q1, tb]), v = vsView(L, q1, ta, tb);
    return scene2(v, grid(1), arm(B.pts, 'fixed', { opacity: 0.4 }), arm(A.pts), ellEl(ellJ(A.tip, jac2(L, [q1, ta])), 'accent'),
      txt(addP(B.tip, [0.9, 0]), 'after', 'fixed', 15), txt(addP(A.tip, [0.8, 0]), 'before', 'given', 15),
      txt([v[2] - 2.2, v[3] - 0.6], 'unit joint speeds', 'given', 15));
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
    const B = fk(L, [q1, tb]), v = vsView(L, q1, ta, tb), at = (k: number): V2 => [v[2] - 2.2, v[3] - 1.2 - 0.55 * k];
    const along = unitP(subP(B.tip, B.pts[0]!));
    return [
      [ring(B.pts[1]!, 0.45)],
      [note(at(0), 'nearer straight', 15)],
      [arr(B.tip, addP(B.tip, mulP(along, 0.8)), 'hint'), arr(B.tip, addP(B.tip, mulP(along, -0.8)), 'hint'), note(at(1), 'along arm: slow', 15)],
      [...[0, 1].map((i) => arr(B.tip, addP(B.tip, mulP(cols(B.pts)[i]!, VS)), 'hint')), note(at(2), 'columns nearly ∥', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 1, hint: ({ L, q1, ta, tb }) => { const v = vsView(L, q1, ta, tb); return [note([v[2] - 2.2, v[1] + 0.5], 'shape follows the pose', 14)]; } },
    { test: (p, { opts }) => opts[p] === 3, hint: ({ L, q1, ta, tb }) => { const v = vsView(L, q1, ta, tb); return [note([v[2] - 2.2, v[1] + 0.5], 'straighter = flatter', 14)]; } },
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
      [box([6.25, 2.7], 2.7, 0.95)],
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
    return scene2([-7.2, -3.9, 7.6, 3.9], ...axes2(-6.4, 6.6, -3.3, 3.3, 'θ₂', 'det'), ...ticks([[-6, '−180°'], [-3, '−90°'], [3, '90°'], [6, '180°']]),
      ...yticks([[1, '1'], [2, '2'], [3, '3'], [-1, '−1'], [-2, '−2'], [-3, '−3']]),
      txt([-4, 3.65], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 16), txt([4, -3.65], 'signed, not |det|', 'fixed', 14));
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

// ═════════════ 6. dextrous set: nonzero manipulability ═════════════
const NS_L = [[2, 1.2], [2.2, 1.2], [2, 1], [2.4, 1.4]];
type Spot = 'in1' | 'in2' | 'outer' | 'inner' | 'hole' | 'out';
const SPOT_OK: Record<Spot, boolean> = { in1: true, in2: true, outer: false, inner: false, hole: false, out: false };
const spotR = (s: Spot, L: number[]) => { const R = L[0]! + L[1]!, r0 = L[0]! - L[1]!; return { in1: r0 + (R - r0) * 0.35, in2: r0 + (R - r0) * 0.75, outer: R, inner: r0, hole: r0 * 0.4, out: R + 0.6 }[s]; };
const reachCircles = (L: number[], role: Role = 'fixed'): El2[] => [circ([0, 0], L[0]! + L[1]!, role, true), circ([0, 0], L[0]! - L[1]!, role, true)];
const nsSpots = defineProbe<{ L: number[]; spots: Spot[]; angs: number[] }, number[]>({
  id: 'jacobian.nonsingular-workspace/pick-spots', concept: 'jacobian.nonsingular-workspace', pattern: 'pick-picture', prompt: 'Pick spots where the tip moves every way.', difficulty: 2,
  generate: (r) => {
    const L = r.pick(NS_L);
    for (;;) {
      const spots = r.shuffle<Spot>(['in1', 'in2', 'outer', 'inner', 'hole', 'out']).slice(0, 4);
      if (spots.some((s) => SPOT_OK[s]) && spots.some((s) => !SPOT_OK[s])) return { L, spots, angs: spots.map(() => r.pick([20, 50, 70, 110, 140, 160])) };
    }
  },
  scene: ({ L }) => {
    const R = L[0]! + L[1]!;
    return scene2([-R * 2.9, -R - 0.3, R * 2.9, R + 0.3], ...reachCircles(L), arm(fk(L, [60, -70]).pts), txt([R * 1.9, R * 0.8], 'dashed: reach edges', 'fixed', 15),
      txt([R * 1.9, R * 0.45], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15), txt([-R * 1.9, R * 0.8], 'dextrous: µ ≠ 0', 'given', 18));
  },
  widget: ({ L, spots, angs }) => {
    const R = L[0]! + L[1]! + 0.7;
    return { k: 'pick', options: spots.map((s, i) => card([-R * 1.95, -R, R * 1.95, R], ...reachCircles(L), pt(mulP(u(angs[i]!), spotR(s, L)), 'accent', undefined, 8), ground([0, 0]))) };
  },
  truth: ({ spots }) => spots.map((s, i) => (SPOT_OK[s] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ L }) => [{ k: 'circle', c: [0, 0], r: L[0]! + L[1]! - 0.05, role: 'truth' }, { k: 'circle', c: [0, 0], r: L[0]! - L[1]! + 0.05, role: 'truth' }, truthText([0, L[0]! + L[1]! + 0.25], 'strictly between', 16)],
  hints: ({ L }) => {
    const R = L[0]! + L[1]!, st = fk(L, [30, 0]), fo = fk(L, [150, 180]);
    return [
      [ring([0, 0], L[0]! - L[1]! + 0.1), note([-R * 1.9, R * 0.45], 'hole: unreachable', 15)],
      [note([-R * 1.9, R * 0.1], 'edges: in line', 15)],
      [arm(st.pts, 'hint', { opacity: 0.6 }), arm(fo.pts, 'hint', { opacity: 0.6 })],
      [arr(st.tip, addP(st.tip, mulP(u(30), 0.8)), 'hint', 'stuck'), arr(fo.tip, addP(fo.tip, mulP(u(150), 0.6)), 'hint', 'stuck')],
    ];
  },
  misconceptions: [
    { test: (p, { spots }) => p.some((i) => spots[i] === 'outer' || spots[i] === 'inner'), hint: ({ L }) => [note([0, L[0]! + L[1]! + 0.25], 'edges are singular', 15)] },
    { test: (p, { spots }) => p.some((i) => spots[i] === 'hole' || spots[i] === 'out'), hint: ({ L }) => [note([0, L[0]! + L[1]! + 0.25], 'cannot even reach', 15)] },
  ],
});

type Ann = 'open' | 'closed' | 'outerIn' | 'innerIn';
const ANN: Ann[] = ['open', 'closed', 'outerIn', 'innerIn'];
const annCard = (L: number[], a: Ann): Scene2 => {
  const R = L[0]! + L[1]!, r0 = L[0]! - L[1]!, N = 40;
  const ring2: V2[] = [...Array.from({ length: N + 1 }, (_, i) => mulP(u((360 * i) / N), R)), ...Array.from({ length: N + 1 }, (_, i) => mulP(u(360 - (360 * i) / N), r0))];
  const solidO = a === 'closed' || a === 'outerIn', solidI = a === 'closed' || a === 'innerIn';
  return card([-R * 1.95, -R - 0.3, R * 1.95, R + 0.3], { k: 'polyline', pts: ring2, fill: true, role: 'accent', width: 0, opacity: 0.6 },
    { k: 'circle', c: [0, 0], r: R, role: solidO ? 'given' : 'fixed', ...(solidO ? {} : { dash: true }) },
    { k: 'circle', c: [0, 0], r: r0, role: solidI ? 'given' : 'fixed', ...(solidI ? {} : { dash: true }) });
};
const nsAnnulus = defineProbe<{ L: number[]; opts: number[]; answer: number }, number>({
  id: 'jacobian.nonsingular-workspace/edges-in-or-out', concept: 'jacobian.nonsingular-workspace', pattern: 'pick-picture', prompt: 'Pick the dextrous set (dashed = excluded).', difficulty: 2,
  generate: (r) => { const sh = shuffled(r, 0, [1, 2, 3]); return { L: r.pick(NS_L), opts: sh.options, answer: sh.answer }; },
  scene: ({ L }) => {
    const R = L[0]! + L[1]!;
    return scene2([-R * 2.8, -R - 0.3, R * 2.8, R + 0.3], ...reachCircles(L), arm(fk(L, [40, 0]).pts), arm(fk(L, [150, 180]).pts, 'given', { opacity: 0.6 }),
      txt([R * 1.8, R * 0.5], 'reachable: ring', 'given', 16), txt([R * 1.8, 0], 'µ ≠ 0 wanted', 'given', 16));
  },
  widget: ({ L, opts }) => ({ k: 'choice', options: opts.map((o) => annCard(L, ANN[o]!)) }),
  truth: ({ answer }) => answer,
  reveal: ({ L }) => [{ k: 'circle', c: [0, 0], r: L[0]! + L[1]!, role: 'truth', dash: true }, { k: 'circle', c: [0, 0], r: L[0]! - L[1]!, role: 'truth', dash: true }, truthText([L[0]! + L[1]! + 1.6, -L[1]!], 'both edges out', 16)],
  hints: ({ L }) => {
    const R = L[0]! + L[1]!, st = fk(L, [40, 0]);
    return [
      [ring(st.tip, 0.45), note([-R * 1.8, R * 0.5], 'outer edge here', 15)],
      [note([-R * 1.8, 0], 'arm is straight', 15)],
      [arr(st.tip, addP(st.tip, mulP(u(40), 0.9)), 'hint', 'no way out')],
      [note([-R * 1.8, -R * 0.5], 'inner edge: folded', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => ANN[opts[p]!] === 'closed', hint: ({ L }) => [note([0, -L[0]! - L[1]! + 0.1], 'edges: µ = 0', 15)] },
  ],
});

const nsMark = defineProbe<{ L: number[]; ang: number }, V2>({
  id: 'jacobian.nonsingular-workspace/mark-removed', concept: 'jacobian.nonsingular-workspace', pattern: 'place-point', prompt: 'Mark a reachable spot that is not dextrous.', difficulty: 2,
  generate: (r) => ({ L: r.pick(NS_L), ang: r.pick([10, 25, 40]) }),
  scene: ({ L }) => {
    const R = L[0]! + L[1]!;
    return scene2([-R - 3.5, -R - 0.4, R + 3.5, R + 0.4], grid(1), { k: 'circle', c: [0, 0], r: R, role: 'fixed' }, { k: 'circle', c: [0, 0], r: L[0]! - L[1]!, role: 'fixed' },
      arm(fk(L, [200, -60]).pts), txt([-R - 1.9, R - 0.3], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15), txt([-R - 1.9, R - 0.9], 'rings: reach', 'fixed', 15));
  },
  widget: () => ({ k: 'point', start: [0.2, -0.2], snap: 0.05 }),
  truth: ({ L, ang }) => clP(mulP(u(ang), L[0]! + L[1]!)),
  judge: (p, { L }) => { const d = lenP(p), e = Math.min(Math.abs(d - L[0]! - L[1]!), Math.abs(d - L[0]! + L[1]!)); return { ok: e <= 0.15, err: e }; },
  reveal: ({ L }) => [{ k: 'circle', c: [0, 0], r: L[0]! + L[1]!, role: 'truth' }, { k: 'circle', c: [0, 0], r: L[0]! - L[1]!, role: 'truth' }, truthText([L[0]! + L[1]! + 1.9, 0], 'either edge', 16)],
  hints: ({ L }) => {
    const R = L[0]! + L[1]!, st = fk(L, [40, 0]);
    return [
      [note([R + 1.9, R - 0.3], 'where µ = 0', 15)],
      [note([R + 1.9, R - 0.9], 'arm in a line', 15)],
      [arm(st.pts, 'hint', { opacity: 0.6 })],
      [ring(st.tip, 0.35)],
    ];
  },
  misconceptions: [
    { test: (p, { L }) => lenP(p) > L[0]! - L[1]! + 0.15 && lenP(p) < L[0]! + L[1]! - 0.15, hint: ({ L }) => [note([L[0]! + L[1]! + 1.9, -1], 'inside moves freely', 15)] },
    { test: (p, { L }) => lenP(p) < L[0]! - L[1]! - 0.15 || lenP(p) > L[0]! + L[1]! + 0.15, hint: ({ L }) => [note([L[0]! + L[1]! + 1.9, -1], 'not reachable there', 15)] },
  ],
});
P.push(nsSpots, nsAnnulus, nsMark);

// ═════════════ 7. task ellipse ═════════════
/** Largest s with s·(task ellipse diag(a, b)) inside the velocity ellipse of J. */
function taskFit(J: readonly (readonly number[])[], a: number, b: number) {
  const d = det(J); if (Math.abs(d) < 1e-9) return 0;
  const Ji = [[J[1]![1]! / d, -J[0]![1]! / d], [-J[1]![0]! / d, J[0]![0]! / d]];
  const M = [[Ji[0]![0]! * a, Ji[0]![1]! * b], [Ji[1]![0]! * a, Ji[1]![1]! * b]];
  return 1 / sv2(M).smax;
}
const TA = 1.5, TB = 0.5;
const tmPick = defineProbe<{ L: number[]; qs: number[][]; answer: number }, number>({
  id: 'jacobian.task-manipulability/fit-task', concept: 'jacobian.task-manipulability', pattern: 'pick-picture', prompt: 'Fast x, slow y: pick the best-fitting pose.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const L = r.pick(ARM_L);
      const qs = r.shuffle([[0, 115], [0, 60], [90, 60], [60, 110], [-30, 140], [45, 90], [0, 30]]).slice(0, 4).map((q) => [q[0]!, q[1]! * (r() < 0.5 ? 1 : -1)]);
      const f = qs.map((q) => taskFit(jac2(L, q), TA, TB)), best = Math.max(...f), second = [...f].sort((a, b) => b - a)[1]!;
      if (best > second * 1.2 || k > 100) return { L, qs, answer: f.indexOf(best) };
    }
  },
  scene: ({ L }) => scene2(VMAIN, grid(1), ellEl(ellAB([-2.5, 1], TA * VS * 2, TB * VS * 2), 'accent', true, 3), arr([-2.5, 1], [-2.5 + TA, 1], 'accent', 'fast x', 2), arr([-2.5, 1], [-2.5, 1 + TB], 'accent', undefined, 2),
    txt([-2.5, 2.4], 'task ellipse', 'accent', 18), txt([4.5, 2.4], 'cards: dashed = task', 'fixed', 15), txt([4.5, 1.8], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15)),
  widget: ({ L, qs }) => {
    const v = fitView(qs.flatMap((q) => [...fk(L, q).pts, ...ellJ(fk(L, q).tip, jac2(L, q))]), 1.9, 0.3);
    return { k: 'choice', options: qs.map((q) => { const { pts, tip } = fk(L, q), J = jac2(L, q), s = taskFit(J, TA, TB); return card(v, arm(pts, 'fixed', { opacity: 0.7 }), ellEl(ellJ(tip, J), 'accent', true, 2.5), ellEl(ellAB(tip, TA * VS * s, TB * VS * s), 'given', false, 2, true)); }) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ L, qs, answer }) => [txt([4.5, 0.6], `best: θ₂ = ${dg(qs[answer]![1]!)}`, 'truth', 18), ellEl(ellAB([-2.5, 1], TA * VS * 2, TB * VS * 2), 'truth', false, 3)],
  hints: ({ L }) => [
    [box([-2.5, 1], 3.6, 1.6)],
    [note([4.5, 1.1], 'long axis along x', 15)],
    [note([4.5, 0.5], 'dashed: biggest fit', 15)],
    [note([4.5, -0.1], 'biggest dashed wins', 15), ellEl(ellAB([-2.5, 1], TA * 0.4, TB * 0.4), 'hint', false, 2, true)],
  ].map((h) => (void L, h)) as [El2[], El2[], El2[], El2[]],
  misconceptions: [
    { test: (p, { L, qs }) => { const s = sv2(jac2(L, qs[p]!)); return lineDiff(s.aMax, 90) < 30; }, hint: () => [note([4.5, -0.8], 'long axis must be x', 15)] },
  ],
});

const tmScale = defineProbe<{ A: number; B: number; a: number; b: number }, number>({
  id: 'jacobian.task-manipulability/scale-to-touch', concept: 'jacobian.task-manipulability', pattern: 'set-value', prompt: 'Grow the task ellipse until it touches.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const A = r.pick([1, 1.5, 2, 2.5, 3]), B = r.pick([1, 1.5, 2, 2.5, 3]), a = r.pick([0.5, 1, 1.5, 2]), b = r.pick([0.5, 1, 1.5, 2]);
      const x = A / a, y = B / b, s = Math.min(x, y);
      if (Math.abs(x - y) >= 0.5 && Math.abs(s * 4 - Math.round(s * 4)) < 1e-9 && s <= 4 && s >= 0.5 && Math.max(x, y) <= 4 && !(A === B)) return { A, B, a, b };
    }
  },
  scene: ({ A, B, a, b }) => scene2([-6.8, -3.4, 6.8, 3.4], grid(1, 1), ellEl(ellAB([0, 0], A, B), 'given', true, 3), ellEl(ellAB([0, 0], a, b), 'accent', false, 2.5, true),
    txt([-5.2, 2.6], 'velocity', 'given', 16), txt([-5.2, 2.0], `${n(A)} × ${n(B)}`, 'given', 18), txt([5.2, 2.6], 'task (s = 1)', 'accent', 16), txt([5.2, 2.0], `${n(a)} × ${n(b)}`, 'accent', 18)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ A, B, a, b }) => cl(Math.min(A / a, B / b)),
  tolerance: 0.125,
  reveal: ({ A, B, a, b }) => { const s = Math.min(A / a, B / b); return [ellEl(ellAB([0, 0], a * s, b * s), 'truth', false, 3), truthText([5.2, -2.4], `s = ${n(s)}`, 22)]; },
  hints: ({ A, B, a, b }) => [
    [ring([A, 0], 0.3), ring([0, B], 0.3)],
    [note([5.2, 1.2], 'grow both axes', 15)],
    [note([5.2, 0.6], `x: ${n(A)} ÷ ${n(a)}`, 16), note([5.2, 0.0], `y: ${n(B)} ÷ ${n(b)}`, 16)],
    [note([5.2, -0.7], 'first touch wins', 15)],
  ],
  misconceptions: [
    { test: (p, { A, B, a, b }) => Math.abs(p - Math.max(A / a, B / b)) < 0.13, hint: () => [note([-5.2, -2.4], 'it pokes out first', 15)] },
  ],
});

const TM_TASK: [number, number][] = [[1.5, 0.5], [1.2, 0.6]];
const tmBest = (L: number[], a: number, b: number) => {
  let best = 0, bt = 0;
  for (let t = 1; t < 180; t++) { const f = taskFit(jac2(L, [0, t]), a, b); if (f > best) { best = f; bt = t; } }
  return { best, bt };
};
const tmDrag = defineProbe<{ L: number[]; k: number }, number>({
  id: 'jacobian.task-manipulability/drag-elbow', concept: 'jacobian.task-manipulability', pattern: 'set-angle', prompt: 'Turn the forearm for the best task fit.', difficulty: 4,
  generate: (r) => ({ L: r.pick(ARM_L), k: r.int(0, 1) }),
  scene: ({ L, k }) => {
    const [a, b] = TM_TASK[k]!;
    return scene2([-4.6, -3, 7.4, 3.6], grid(1), arm([[0, 0], [L[0]!, 0]]), circ([L[0]!, 0], L[1]!, 'fixed', true),
      ellEl(ellAB([-2.6, 1.6], a * VS * 2, b * VS * 2), 'accent', true, 3), txt([-2.6, 2.8], 'task: fast x', 'accent', 16), txt([5.4, 2.8], 'forearm: drag', 'accent', 15));
  },
  widget: ({ L }) => ({ k: 'angle', center: [L[0]!, 0], radius: L[1]!, start: 40 * D }),
  truth: ({ L, k }) => tmBest(L, ...TM_TASK[k]!).bt * D,
  judge: (p, { L, k }) => { const [a, b] = TM_TASK[k]!, { best } = tmBest(L, a, b), f = taskFit(jac2(L, [0, p / D]), a, b); return { ok: f >= 0.9 * best, err: best - f }; },
  reveal: ({ L, k }) => {
    const { bt } = tmBest(L, ...TM_TASK[k]!), { pts, tip } = fk(L, [0, bt]);
    return [arm(pts, 'truth', { opacity: 0.6 }), ellEl(ellJ(tip, jac2(L, [0, bt])), 'truth'), truthText([5.4, -2.4], `θ₂ ≈ ${dg(bt)}`, 18)];
  },
  hints: ({ L }) => {
    const e: V2 = [L[0]!, 0], p90 = fk(L, [0, 90]), p150 = fk(L, [0, 160]);
    return [
      [ring(e, 0.45), note([5.4, 2.2], 'long along x', 14)],
      [note([5.4, 1.6], 'high tip: x-speed', 14)],
      [ellEl(ellJ(p90.tip, jac2(L, [0, 90])), 'hint', false, 2, true), pt(p90.tip, 'hint', '90°'), ellEl(ellJ(p150.tip, jac2(L, [0, 160])), 'hint', false, 2, true), pt(p150.tip, 'hint', '160°')],
      [arcE(e, L[1]! * 0.6, 100, 135, 'hint', 'past 90°')],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(wrapD(p / D)) < 30, hint: () => [note([5.4, -1.2], 'straight: singular', 15)] },
    { test: (p) => Math.abs(wrapD(p / D)) > 160, hint: () => [note([5.4, -1.2], 'folded: singular', 15)] },
  ],
});
P.push(tmPick, tmScale, tmDrag);

// ═════════════ 8. isotropic pose ═════════════
const isoDrag = defineProbe<{ k: number; q1: number; start: number }, number>({
  id: 'jacobian.isotropic-point/round-ellipse', concept: 'jacobian.isotropic-point', pattern: 'set-angle', prompt: 'Turn the forearm until the ellipse is round.', difficulty: 3,
  generate: (r) => ({ k: r.pick([1.2, 1.4, 1.6]), q1: r.pick([-30, -15, 0, 15]), start: r.pick([40, 70, -60]) }),
  scene: ({ k, q1 }) => {
    const e = mulP(u(q1), k * Math.SQRT2);
    return scene2([-5, -3.4, 7, 3.6], grid(1), arm([[0, 0], e]), circ(e, k, 'fixed', true), txt([-3, 2.9], 'l₁ = √2 · l₂', 'given', 20), txt([-3, 2.2], 'forearm: drag', 'accent', 15));
  },
  widget: ({ k, q1, start }) => ({ k: 'angle', center: mulP(u(q1), k * Math.SQRT2), radius: k, start: (q1 + start) * D }),
  truth: ({ q1 }) => (q1 + 135) * D,
  judge: (p, { q1 }) => { const e = Math.min(angleDiff(p, (q1 + 135) * D), angleDiff(p, (q1 - 135) * D)); return { ok: e <= 8 * D, err: e }; },
  reveal: ({ k, q1 }) => {
    const L = [k * Math.SQRT2, k], { pts, tip } = fk(L, [q1, 135]);
    return [arm(pts, 'truth', { opacity: 0.6 }), ellEl(ellJ(tip, jac2(L, [q1, 135])), 'truth'), truthText([4.6, -2.6], 'θ₂ = ±135°', 20)];
  },
  hints: ({ k, q1 }) => {
    const L = [k * Math.SQRT2, k], e = mulP(u(q1), L[0]!), p90 = fk(L, [q1, 90]);
    return [
      [ring(e, 0.45)],
      [note([4.6, 2.9], 'columns: equal and ⟂', 15)],
      [arcE(e, k * 0.7, q1 + 95, q1 + 175, 'hint', 'past 90°'), arcE(e, k * 0.7, q1 - 175, q1 - 95, 'hint')],
      [ellEl(ellJ(p90.tip, jac2(L, [q1, 90])), 'hint', false, 2, true), pt(p90.tip, 'hint', '90°: still oval')],
    ];
  },
  misconceptions: [
    { test: (p, { q1 }) => angleDiff(p, (q1 + 90) * D) < 15 * D || angleDiff(p, (q1 - 90) * D) < 15 * D, hint: () => [note([4.6, 2.2], '90° is not round', 15)] },
  ],
});

const isoCircle = defineProbe<{ k: number }, V2>({
  id: 'jacobian.isotropic-point/isotropic-tips', concept: 'jacobian.isotropic-point', pattern: 'place-point', prompt: 'Mark a tip spot where it is isotropic.', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 1.2, 1.4]) }),
  scene: ({ k }) => {
    const L = [k * Math.SQRT2, k], R = L[0]! + L[1]!;
    return scene2([-R - 3.6, -R * 0.5 - 0.4, R + 3.6, R + 0.4], grid(1), circ([0, 0], R, 'fixed', true), circ([0, 0], L[0]! - L[1]!, 'fixed', true), arm(fk(L, [150, 60]).pts),
      txt([R + 1.8, R - 0.2], 'l₁ = √2 · l₂', 'given', 18), txt([R + 1.8, R - 0.8], `l₂ = ${n(k)}`, 'given', 16));
  },
  widget: ({ k }) => ({ k: 'point', start: [k * 3, -0.3], snap: 0.05 }),
  truth: ({ k }) => clP(mulP(u(45), k)),
  judge: (p, { k }) => { const e = Math.abs(lenP(p) - k); return { ok: e <= 0.15, err: e }; },
  reveal: ({ k }) => { const L = [k * Math.SQRT2, k], { pts } = fk(L, [180, 135]); return [{ k: 'circle', c: [0, 0], r: k, role: 'truth' }, arm(pts, 'truth', { opacity: 0.5 }), truthText([0, k + 0.4], `radius ${n(k)}`, 16)]; },
  hints: ({ k }) => {
    const L = [k * Math.SQRT2, k], R = L[0]! + L[1]!, e = mulP(u(-45), L[0]!), t = fk(L, [-45, 135]).tip;
    return [
      [ring([0, 0], 0.4), note([R + 1.8, 0.4], 'needs θ₂ = 135°', 15)],
      [note([R + 1.8, -0.2], 'a whole circle', 15)],
      [arm([[0, 0], e, t], 'hint', { opacity: 0.6 }), circ(e, 0.25, 'hint')],
      [seg([0, 0], t, 'hint', 2, true), note(addP(mulP(t, 0.5), [0.4, -0.3]), 'this length', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => Math.abs(lenP(p) - k * (1 + Math.SQRT2)) < 0.2, hint: ({ k }) => [note([k * 2.4 + 1.8, -0.8], 'straight is singular', 15)] },
  ],
});

type IsoF = 'round' | 'along' | 'across' | 'flat';
const ISOF: IsoF[] = ['round', 'along', 'across', 'flat'];
const isoForce = defineProbe<{ k: number; q1: number; opts: number[]; answer: number }, number>({
  id: 'jacobian.isotropic-point/push-ellipse', concept: 'jacobian.isotropic-point', pattern: 'pick-picture', prompt: 'Pick the push ellipse at this pose.', difficulty: 2,
  generate: (r) => { const sh = shuffled(r, 0, [1, 2, 3]); return { k: r.pick([1.2, 1.4]), q1: r.pick([-20, 0, 20]), opts: sh.options, answer: sh.answer }; },
  scene: ({ k, q1 }) => {
    const L = [k * Math.SQRT2, k], { pts, tip } = fk(L, [q1, 135]);
    return scene2(fitView([...pts, [tip[0] - 4, tip[1]], [tip[0] + 5, tip[1]]], 2.8, 0.8), grid(1), arm(pts), ellEl(ellJ(tip, jac2(L, [q1, 135])), 'accent', true, 3),
      txt(addP(tip, [2.5, 0.6]), 'velocity: circle', 'accent', 16), txt(addP(tip, [2.5, 0]), 'push = Jᵀ⁻¹', 'given', 15));
  },
  widget: ({ k, q1, opts }) => {
    const L = [k * Math.SQRT2, k], { pts, tip } = fk(L, [q1, 135]), al = angOf(tip);
    const shape = (f: IsoF): V2[] => f === 'round' ? ellAB(tip, 0.9, 0.9) : f === 'along' ? ellAB(tip, 1.3, 0.4, al) : f === 'across' ? ellAB(tip, 1.3, 0.4, al + 90) : ellAB(tip, 1.4, 0.04, al + 30);
    const v = fitView([...pts, ...ellAB(tip, 1.4, 1.4)], 1.9, 0.3);
    return { k: 'choice', options: opts.map((o) => card(v, arm(pts, 'fixed', { opacity: 0.6 }), ellEl(shape(ISOF[o]!), 'accent', true, 3))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ k, q1 }) => { const tip = fk([k * Math.SQRT2, k], [q1, 135]).tip; return [ellEl(ellAB(tip, 0.9, 0.9), 'truth'), truthText(addP(tip, [2.5, -0.7]), 'equal push', 16)]; },
  hints: ({ k, q1 }) => {
    const tip = fk([k * Math.SQRT2, k], [q1, 135]).tip;
    return [
      [ring(tip, 0.6)],
      [note(addP(tip, [2.5, -0.7]), 'σ’s are equal', 15)],
      [note(addP(tip, [2.5, -1.3]), 'push axes: 1/σ', 15)],
      [note(addP(tip, [2.5, -1.9]), 'equal 1/σ too', 15)],
    ];
  },
  misconceptions: [{ test: (p, { opts }) => ISOF[opts[p]!] !== 'round', hint: ({ k, q1 }) => [note(addP(fk([k * Math.SQRT2, k], [q1, 135]).tip, [-2.5, -0.8]), 'no favoured direction', 15)] }],
});
P.push(isoDrag, isoCircle, isoForce);

// ═════════════ 9. which measures ignore frames ═════════════
const FD_POOL: { t: string; ch: boolean }[] = [
  { t: 'det J', ch: false }, { t: 'σ_min', ch: true }, { t: 'σ_max', ch: true }, { t: 'µ₂', ch: true }, { t: 'rank J', ch: false }, { t: '|det J|', ch: false }, { t: 'µ₁', ch: true },
];
const FD_L = [1.8, 1.4, 0.8];
const fdArm = (q: number[]) => { const { pts, tip, head } = fk(FD_L, q); return { pts, tip, head }; };
/** Planar 3×3 Jacobian at tool point `tool`: column i = (1, ω × (tool − p_i)). */
const jac3 = (pts: readonly V2[], tool: V2) => { const c = cols(pts.slice(0, 3).concat([tool]), tool); return [[1, 1, 1], [c[0]![0], c[1]![0], c[2]![0]], [c[0]![1], c[1]![1], c[2]![1]]]; };
const svals = (J: number[][]) => { const S = svd(J).S; return { mn: Math.min(...S), mx: Math.max(...S), det: det(J) }; };
/** View for the frame-shift arm: arm on the right, room for bars and text on the left. */
const fdView = (q: number[]) => { const { pts, tip, head } = fdArm(q); return fitView([...pts, addP(tip, mulP(u(head), 1.6)), [-6, 0]], 2.8, 0.7); };
const fdScene = (q: number[], v: readonly number[]): El2[] => {
  const { pts, tip, head } = fdArm(q), t2 = addP(tip, u(head));
  return [grid(1), arm(pts), { k: 'frame', pose: { t: head * D, x: tip[0], y: tip[1] }, role: 'given', len: 0.7, label: 'T' },
    { k: 'frame', pose: { t: head * D, x: t2[0], y: t2[1] }, role: 'accent', len: 0.7, label: 'T′', dash: true }, arr(addP(tip, mulP(perpP(u(head)), 0.35)), addP(t2, mulP(perpP(u(head)), 0.35)), 'accent', 'shift 1', 1.5),
    txt([v[0]! + 2.2, v[3]! - 0.6], 'J: 3 × 3', 'given', 18)];
};
const fdPick = defineProbe<{ q: number[]; ids: number[] }, number[]>({
  id: 'jacobian.measure-frame-dependence/which-change', concept: 'jacobian.measure-frame-dependence', pattern: 'pick-picture', prompt: 'Tool frame shifts: pick every measure that changes.', difficulty: 3,
  generate: (r) => {
    const q = [r.pick([20, 35, 50]), r.pick([-50, -35, 40]), r.pick([-40, 30, 45])];
    for (;;) { const ids = r.shuffle([0, 1, 2, 3, 4, 5, 6]).slice(0, 4); if (ids.some((i) => FD_POOL[i]!.ch) && ids.some((i) => !FD_POOL[i]!.ch)) return { q, ids }; }
  },
  scene: ({ q }) => { const v = fdView(q); return scene2(v, ...fdScene(q, v)); },
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => textCard(FD_POOL[i]!.t, 34)) }),
  truth: ({ ids }) => ids.map((i, k) => (FD_POOL[i]!.ch ? k : -1)).filter((k) => k >= 0),
  reveal: ({ q }) => { const v = fdView(q); return [truthText([v[2] - 2.2, v[3] - 0.7], 'only det survives', 18), truthText([v[2] - 2.2, v[3] - 1.3], 'J′ = Ad · J', 18)]; },
  hints: ({ q }) => { const v = fdView(q), at = (k: number): V2 => [v[0] + 2.2, v[3] - 1.3 - 0.6 * k]; return [
    [note(at(0), 'J′ = Ad · J', 18)],
    [note(at(1), 'det Ad = 1', 16)],
    [note(at(2), 'det(AB) = det A det B', 14)],
    [note(at(3), 'σ’s: no such rule', 15)],
  ]; },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !FD_POOL[ids[k]!]!.ch), hint: ({ q }) => { const v = fdView(q); return [note([v[2] - 2.2, v[1] + 0.5], 'det J survives', 15)]; } },
    { test: (p, { ids }) => ids.some((i, k) => FD_POOL[i]!.ch && !p.includes(k)), hint: ({ q }) => { const v = fdView(q); return [note([v[2] - 2.2, v[1] + 0.5], 'singular values shift', 15)]; } },
  ],
});

const FD_A: number[][][] = [[[0, -1], [1, 0]], [[1, 1], [0, 1]], [[1, 0], [2, 1]], [[0, 1], [-1, 0]], [[1, -1], [0, 1]]];
const fdDet = defineProbe<{ J: number[][]; A: number[][] }, number>({
  id: 'jacobian.measure-frame-dependence/det-after', concept: 'jacobian.measure-frame-dependence', pattern: 'set-value', prompt: 'New base frame: set det(A J).', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const J = [[r.int(-2, 3), r.int(-2, 2)], [r.int(-2, 2), r.int(-1, 3)]], d = det(J);
      if (Math.abs(d) >= 2 && Math.abs(d) <= 7 && J.flat().filter((x) => x === 0).length <= 1) return { J, A: r.pick(FD_A) };
    }
  },
  scene: ({ J, A }) => scene2([-6, -3, 6, 3], txt([-4.2, 1.6], 'J =', 'given', 24), mat([-3.6, 2.2], J, 'given', 34), txt([1.4, 1.6], 'A =', 'accent', 24), mat([2.0, 2.2], A, 'accent', 34),
    txt([-3.6, -1.3], 'A: base change', 'accent', 15), txt([1.8, -1.3], 'det J′ = ?', 'given', 26)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 8, display: 'slider' }),
  truth: ({ J, A }) => cl(det(mulM2(A, J))),
  reveal: ({ J }) => [truthText([1.8, -2.3], `det J′ = det J = ${n(det(J))}`, 20)],
  hints: ({ J, A }) => [
    [box([-2.7, 1.6], 3.6, 1.8)],
    [note([-2.7, -0.2], 'det J′ = det A · det J', 14)],
    [note([2.8, -0.2], `det A = ${n(det(A))}`, 16)],
    [note([-2.7, -2.3], `${n(J[0]![0]!)}·${n(J[1]![1]!)} − ${n(J[0]![1]!)}·${n(J[1]![0]!)}`.replace(/−\s*−/g, '+ ').replace(/·−/g, '·(−').replace(/·\(−(\d+(\.\d+)?)/g, '·(−$1)'), 18)],
  ],
  misconceptions: [
    { test: (p, { J }) => Math.abs(p + det(J)) < 0.5, hint: () => [note([-2.7, -2.9], 'det A = +1: no flip', 15)] },
    { test: (p, { J }) => Math.abs(p - (J[0]![0]! * J[1]![1]! + J[0]![1]! * J[1]![0]!)) < 0.5 && J[0]![1]! * J[1]![0]! !== 0, hint: () => [note([-2.7, -2.9], 'ad minus bc', 15)] },
  ],
});
function mulM2(A: number[][], B: number[][]) { return [[A[0]![0]! * B[0]![0]! + A[0]![1]! * B[1]![0]!, A[0]![0]! * B[0]![1]! + A[0]![1]! * B[1]![1]!], [A[1]![0]! * B[0]![0]! + A[1]![1]! * B[1]![0]!, A[1]![0]! * B[0]![1]! + A[1]![1]! * B[1]![1]!]]; }

const fdMeasures = (q: number[]) => {
  const { pts, tip, head } = fdArm(q), t2 = addP(tip, u(head));
  return { before: svals(jac3(pts, tip)), after: svals(jac3(pts, t2)) };
};
const barsCard = (vals: number[], names: string[], role: Role, top: number): Scene2 => card([-0.6, -0.75, 3.6, 1.45],
  ...vals.flatMap((h, i): El2[] => [{ k: 'bar', x: i + 0.5, h: (h / top) * 1.0, w: 0.6, role }, txt([i + 0.5, -0.35], names[i]!, 'given', 15), txt([i + 0.5, (h / top) * 1.0 + 0.2], n(h, 1), role, 14)]));
const fdBars = defineProbe<{ q: number[]; opts: number[]; answer: number }, number>({
  id: 'jacobian.measure-frame-dependence/bars-after', concept: 'jacobian.measure-frame-dependence', pattern: 'pick-picture', prompt: 'Tool frame shifts 1: pick the after bars.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const q = [r.pick([20, 35, 50]), r.pick([-50, -35, 40, 60]), r.pick([-40, 30, 45, 70])];
      const { before: b, after: a } = fdMeasures(q);
      const okk = Math.abs(a.mn - b.mn) > 0.15 * b.mn && Math.abs(a.mx - b.mx) > 0.12 * b.mx && Math.abs(b.det) > 0.4;
      if (okk || k > 60) { const sh = shuffled(r, 0, [1, 2, 3]); return { q, opts: sh.options, answer: sh.answer }; }
    }
  },
  scene: ({ q }) => {
    const v = fdView(q), { before: b } = fdMeasures(q), top = 1.8, x0 = v[0] + 1.3, y0 = v[1] + 0.9;
    const bars = [Math.abs(b.det), b.mn, b.mx];
    return scene2(v, ...fdScene(q, v), txt([x0 + 0.9, y0 + top + 0.75], 'before', 'given', 16),
      ...bars.flatMap((h, i): El2[] => [{ k: 'bar', x: x0 + i * 0.9, h: (h / Math.max(...bars)) * top, w: 0.55, y0, role: 'given' }, txt([x0 + i * 0.9, y0 - 0.35], ['|det|', 'σ_min', 'σ_max'][i]!, 'given', 13), txt([x0 + i * 0.9, y0 + (h / Math.max(...bars)) * top + 0.25], n(h, 1), 'given', 13)]));
  },
  widget: ({ q, opts }) => {
    const { before: b, after: a } = fdMeasures(q);
    const sets = [[Math.abs(b.det), a.mn, a.mx], [Math.abs(b.det), b.mn, b.mx], [Math.abs(b.det) * 1.5, b.mn, b.mx], [Math.abs(b.det) * 0.6, a.mn, a.mx]];
    const top = Math.max(...sets.flat());
    return { k: 'choice', options: opts.map((o) => barsCard(sets[o]!, ['|det|', 'σ_min', 'σ_max'], 'accent', top)) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ q }) => { const { after: a } = fdMeasures(q), v = fdView(q); return [truthText([v[2] - 2.2, v[1] + 1.4], `σ: ${n(a.mn, 1)}, ${n(a.mx, 1)}`, 18), truthText([v[2] - 2.2, v[1] + 0.8], 'det: same', 18)]; },
  hints: ({ q }) => { const v = fdView(q), at = (k: number): V2 => [v[2] - 2.2, v[3] - 0.7 - 0.6 * k]; return [
    [note(at(0), 'J′ = Ad · J', 18)],
    [note(at(1), 'det Ad = 1', 16)],
    [note(at(2), 'so |det| stays', 15)],
    [note(at(3), 'σ’s do move', 15)],
  ]; },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 1, hint: ({ q }) => { const v = fdView(q); return [note([v[2] - 2.2, v[1] + 0.3], 'lever arms changed', 15)]; } },
    { test: (p, { opts }) => opts[p] === 2 || opts[p] === 3, hint: ({ q }) => { const v = fdView(q); return [note([v[2] - 2.2, v[1] + 0.3], 'det Ad = 1', 15)]; } },
  ],
});
P.push(fdPick, fdDet, fdBars);

// ═════════════ 10. internal motion ═════════════
/** A three-link arm with joints on grid points: integer columns and an integer null vector. */
function arm3I(r: Rng) {
  const P1: V2[] = [[2, 0], [2, 1], [1, 2], [1, 1], [2, -1], [0, 2]];
  const DD: V2[] = [[2, 0], [1, 1], [1, 2], [2, 1], [-1, 2], [0, 2], [2, -1], [1, -1], [1, 0], [0, 1]];
  for (let k = 0; ; k++) {
    const p1 = r.pick(P1), d2 = r.pick(DD), d3 = r.pick(DD);
    const p2 = addP(p1, d2), p3 = addP(p2, d3), pts: V2[] = [[0, 0], p1, p2, p3];
    const c = cols(pts), rx = [c[0]![0], c[1]![0], c[2]![0]], ry = [c[0]![1], c[1]![1], c[2]![1]];
    let nv = cross(rx, ry).map((x) => Math.round(x));
    const g = nv.reduce((a, b) => gcd(a, Math.abs(b)), 0) || 1; nv = nv.map((x) => x / g);
    if (nv[0]! < 0 || (nv[0] === 0 && nv[1]! < 0)) nv = nv.map((x) => -x + 0);
    const ok = Math.abs(cr2(p1, d2)) > 0 && Math.abs(cr2(d2, d3)) > 0 && Math.max(...nv.map(Math.abs)) <= 3 && nv.every((x) => x !== 0)
      && pts.every((p) => p[0] >= -1 && p[0] <= 5 && p[1] >= -2 && p[1] <= 4);
    if (ok || k > 400) return { pts, nv };
  }
}
function gcd(a: number, b: number): number { return b === 0 ? a : gcd(b, a % b); }
const rateLbl = (w: number) => (w > 0 ? `+${w}` : n(w));
const imChain = (pts: readonly V2[], w: readonly number[]) => { const c = cols(pts); let at = pts[3]!; return c.map((ci, i) => (at = addP(at, mulP(ci, VS * w[i]!)))); };
const imView = (pts: readonly V2[], extra: readonly V2[] = []) => fitView([...pts, ...cols(pts).map((c) => addP(pts[3]!, mulP(c, VS))), ...extra], 2.0, 0.7);
const imZero = defineProbe<{ pts: V2[]; nv: number[] }, V2>({
  id: 'jacobian.internal-motion/null-rates-tip', concept: 'jacobian.internal-motion', pattern: 'place-vector', prompt: 'Draw the tip velocity for these rates.', difficulty: 3,
  generate: (r) => arm3I(r),
  scene: ({ pts, nv }) => {
    const tip = pts[3]!, c = cols(pts), v = imView(pts, imChain(pts, nv));
    return scene2(v, grid(1), arm(pts), ...c.map((ci, i) => arr(tip, addP(tip, mulP(ci, VS)), 'given', `col ${i + 1}`, 1.5)),
      ...pts.slice(0, 3).flatMap((p, i) => rateCurl(p, nv[i]!, 'accent', `θ̇${sub(i + 1)} = ${rateLbl(nv[i]!)}`, 0.4)), txt([v[0] + 2, v[3] - 0.6], 'cols: rate 1', 'given', 15));
  },
  widget: ({ pts }) => ({ k: 'vector', from: pts[3]!, start: addP(pts[3]!, [0.9, 0.9]), snap: 0.1 }),
  truth: ({ pts }) => pts[3]!,
  tolerance: 0.25,
  reveal: ({ pts, nv }) => {
    const tip = pts[3]!, c = cols(pts); let at = tip; const out: El2[] = [];
    c.forEach((ci, i) => { const nx = addP(at, mulP(ci, VS * nv[i]!)); if (nv[i]) out.push(arr(at, nx, 'truth', undefined, 2)); at = nx; });
    return [...out, truthPoint(tip, 'v = 0')];
  },
  hints: ({ pts, nv }) => {
    const tip = pts[3]!, c = cols(pts), v = imView(pts, imChain(pts, nv)), a1 = addP(tip, mulP(c[0]!, VS * nv[0]!)), a2 = addP(a1, mulP(c[1]!, VS * nv[1]!));
    return [
      [...c.map((ci) => ring(addP(tip, mulP(ci, VS)), 0.3))],
      [note([v[0] + 2, v[3] - 1.2], 'scale, then add', 15)],
      [arr(tip, a1, 'hint', `${nv[0]} × col 1`)],
      [arr(a1, a2, 'hint', `${nv[1]} × col 2`), note([v[0] + 2, v[3] - 1.8], 'then col 3', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { pts }) => dst(p, addP(pts[3]!, mulP(combo(cols(pts), [1, 1, 1]), VS))) < 0.3, hint: ({ pts, nv }) => [note([imView(pts, imChain(pts, nv))[0] + 2, imView(pts, imChain(pts, nv))[1] + 0.6], 'use the rates', 15)] },
  ],
});

const imPick = defineProbe<{ pts: V2[]; nv: number[]; cand: number[][] }, number[]>({
  id: 'jacobian.internal-motion/pick-still-rates', concept: 'jacobian.internal-motion', pattern: 'pick-picture', prompt: 'Pick every rate set keeping the tip still.', difficulty: 4,
  generate: (r) => {
    const { pts, nv } = arm3I(r);
    const good = r.shuffle([1, -1, 2]).slice(0, r.int(1, 2)).map((k) => nv.map((x) => x * k + 0));
    const bad: number[][] = [];
    for (const f of r.shuffle([0, 1, 2, 3])) {
      const b = f < 3 ? nv.map((x, i) => (i === f ? (x === 0 ? 1 : -x) : x) + 0) : [nv[1]!, nv[0]!, nv[2]!];
      const prop = cross(b, nv).every((x) => Math.abs(x) < 1e-9);
      if (!prop && !bad.some((y) => y.join() === b.join())) bad.push(b);
    }
    return { pts, nv, cand: r.shuffle([...good, ...bad.slice(0, 4 - good.length)]) };
  },
  scene: ({ pts }) => {
    const tip = pts[3]!, c = cols(pts), v = imView(pts);
    return scene2(fitView([...pts, ...c.map((ci) => addP(tip, mulP(ci, VS)))], 2.8, 0.7), grid(1), arm(pts), ...c.map((ci, i) => arr(tip, addP(tip, mulP(ci, VS)), 'given', `col ${i + 1}`, 1.5)),
      circ(tip, 0.25, 'accent'), txt(addP(tip, [0.9, -0.5]), 'tip pinned', 'accent', 15));
    void v;
  },
  widget: ({ pts, cand }) => {
    const v = fitView(pts, 1.9, 0.9);
    return { k: 'pick', options: cand.map((w) => card(v, arm(pts, 'fixed', { opacity: 0.6 }), ...pts.slice(0, 3).flatMap((p, i) => rateCurl(p, w[i]!, 'accent', rateLbl(w[i]!), 0.45)))) };
  },
  truth: ({ nv, cand }) => cand.map((w, k) => (cross(w, nv).every((x) => Math.abs(x) < 1e-9) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ pts, nv }) => [truthText(addP(pts[3]!, [0.9, 0.6]), `∝ (${nv.join(', ')})`, 18)],
  hints: ({ pts, nv }) => {
    const tip = pts[3]!, c = cols(pts), a1 = addP(tip, mulP(c[0]!, VS * nv[0]!));
    return [
      [ring(tip, 0.4)],
      [note(addP(tip, [0.9, -1.1]), 'Σ θ̇ᵢ colᵢ = 0', 15)],
      [note(addP(tip, [0.9, -1.7]), 'any multiple works', 15)],
      [arr(tip, a1, 'hint', `${nv[0]} × col 1`)],
    ];
  },
  misconceptions: [
    { test: (p, { nv, cand }) => p.some((k) => !cross(cand[k]!, nv).every((x) => Math.abs(x) < 1e-9)), hint: ({ pts }) => [note(addP(pts[3]!, [0.9, -2.3]), 'add the scaled columns', 15)] },
  ],
});

const IM_O = (pts: readonly V2[]): V2 => [Math.max(...pts.map((p) => p[0]), ...cols(pts).map((c) => pts[3]![0] + c[0] * VS)) + 4.5, 0.5];
const imPlane = defineProbe<{ pts: V2[]; nv: number[] }, V2>({
  id: 'jacobian.internal-motion/rates-for-joint1', concept: 'jacobian.internal-motion', pattern: 'place-point', prompt: 'θ̇₁ = 1, tip still: place (θ̇₂, θ̇₃).', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const a = arm3I(r);
      if (a.nv[0] === 0) continue;
      const t2 = a.nv[1]! / a.nv[0]!, t3 = a.nv[2]! / a.nv[0]!;
      if (Math.abs(t2) <= 3 && Math.abs(t3) <= 3 && Number.isInteger(t2 * 2) && Number.isInteger(t3 * 2)) return a;
    }
  },
  scene: ({ pts }) => {
    const tip = pts[3]!, c = cols(pts), O = IM_O(pts);
    const v = fitView([...pts, ...c.map((ci) => addP(tip, mulP(ci, VS))), addP(O, [-3.4, -3.4]), addP(O, [3.4, 3.4])], 2.0, 0.4);
    return scene2(v, ...c.map((ci, i) => arr(tip, addP(tip, mulP(ci, VS)), 'given', `col ${i + 1}`, 1.5)), arm(pts), ...rateCurl(pts[0]!, 1, 'accent', 'θ̇₁ = 1', 0.45),
      circ(tip, 0.22, 'accent'),
      arr(addP(O, [-3.3, 0]), addP(O, [3.4, 0]), 'fixed', undefined, 1.5), arr(addP(O, [0, -3.3]), addP(O, [0, 3.4]), 'fixed', undefined, 1.5),
      txt(addP(O, [3.3, -0.35]), 'θ̇₂', 'fixed', 15), txt(addP(O, [-0.4, 3.3]), 'θ̇₃', 'fixed', 15),
      hdots([-3, -2, -1, 1, 2, 3].flatMap((k): V2[] => [addP(O, [k, 0]), addP(O, [0, k])]), 'fixed', 3),
      ...[-2, 2].flatMap((k) => [txt(addP(O, [k, -0.3]), String(k).replace('-', '−'), 'fixed', 12), txt(addP(O, [-0.3, k]), String(k).replace('-', '−'), 'fixed', 12)]));
  },
  widget: ({ pts }) => ({ k: 'point', start: IM_O(pts), snap: 0.5 }),
  truth: ({ pts, nv }) => addP(IM_O(pts), [nv[1]! / nv[0]!, nv[2]! / nv[0]!]),
  tolerance: 0.3,
  reveal: ({ pts, nv }) => {
    const tip = pts[3]!, c = cols(pts), w = [1, nv[1]! / nv[0]!, nv[2]! / nv[0]!], a1 = addP(tip, mulP(c[0]!, VS)), a2 = addP(a1, mulP(c[1]!, VS * w[1]!));
    return [truthPoint(addP(IM_O(pts), [w[1]!, w[2]!]), `(${n(w[1]!)}, ${n(w[2]!)})`), arr(tip, a1, 'truth', undefined, 2), arr(a1, a2, 'truth', undefined, 2), arr(a2, tip, 'truth', undefined, 2)];
  },
  hints: ({ pts, nv }) => {
    const tip = pts[3]!, c = cols(pts), a1 = addP(tip, mulP(c[0]!, VS)), w2 = nv[1]! / nv[0]!;
    return [
      [ring(addP(tip, mulP(c[0]!, VS)), 0.3)],
      [arr(tip, a1, 'hint', 'col 1'), note(addP(IM_O(pts), [0, -3.0]), 'cancel col 1', 15)],
      [seg(a1, addP(a1, mulP(c[1]!, VS * w2 * 1.6)), 'hint', 1.5, true), seg(tip, addP(tip, mulP(c[2]!, -VS * 3)), 'hint', 1.5, true), seg(tip, addP(tip, mulP(c[2]!, VS * 3)), 'hint', 1.5, true)],
      [arr(a1, addP(a1, mulP(c[1]!, VS * w2)), 'hint', `θ̇₂ × col 2`)],
    ];
  },
  misconceptions: [
    { test: (p, { pts, nv }) => dst(p, addP(IM_O(pts), [-nv[1]! / nv[0]!, -nv[2]! / nv[0]!])) < 0.3, hint: ({ pts }) => [note(addP(IM_O(pts), [0, 3.7]), 'signs flipped', 15)] },
  ],
});
P.push(imZero, imPick, imPlane);

// ═════════════ 11. least joint speed ═════════════
const MN_A: V2[] = [[1, 1], [1, 2], [2, 1], [1, -1], [2, -1], [-1, 2]];
const eqTxt = (a: V2, v: number) => `${a[0] === 1 ? '' : a[0] === -1 ? '−' : n(a[0])}θ̇₁ ${a[1] < 0 ? '−' : '+'} ${Math.abs(a[1]) === 1 ? '' : n(Math.abs(a[1]))}θ̇₂ = ${n(v)}`;
const rateAxes = (v: readonly number[]): El2[] => [grid(1, 1), txt([v[2]! - 0.4, -0.35], 'θ̇₁', 'fixed', 15), txt([-0.4, v[3]! - 0.3], 'θ̇₂', 'fixed', 15)];
const MNV: [number, number, number, number] = [-6.8, -3.5, 6.8, 3.5];
const lineEls = (a: V2, v: number, role: Role = 'accent', label?: string): El2 => { const f = mulP(a, v / dotP(a, a)), d = unitP(perpP(a)); return { k: 'segment', a: addP(f, mulP(d, -9)), b: addP(f, mulP(d, 9)), role, width: 2.5, ...(label ? { label } : {}) }; };
const mnFoot = defineProbe<{ a: V2; t: number }, V2>({
  id: 'jacobian.min-norm-rates/shortest-on-line', concept: 'jacobian.min-norm-rates', pattern: 'place-point', prompt: 'Slide to the shortest joint-rate vector.', difficulty: 2,
  generate: (r) => ({ a: r.pick(MN_A), t: r.pick([0.5, 1, -1, 1.5, -0.5]) }),
  scene: ({ a, t }) => { const v = t * dotP(a, a); return scene2(MNV, ...rateAxes(MNV), lineEls(a, v), txt([-4.2, 2.8], eqTxt(a, v), 'accent', 20), txt([-4.2, 2.2], 'all give V', 'given', 15)); },
  widget: ({ a, t }) => ({ k: 'point', start: clP(addP(mulP(a, t), mulP(unitP(perpP(a)), 2.2))), snap: 0.1 }),
  truth: ({ a, t }) => clP(mulP(a, t)),
  tolerance: 0.2,
  reveal: ({ a, t }) => [truthArrow([0, 0], mulP(a, t), 'J†V'), truthPoint(mulP(a, t))],
  hints: ({ a, t }) => [
    [ring([0, 0], 0.35), note([4.6, 2.8], 'length from 0', 15)],
    [note([4.6, 2.2], 'closest to 0', 15)],
    [{ k: 'segment', a: mulP(unitP(a), -4), b: mulP(unitP(a), 4), role: 'hint', width: 1.5, dash: true }, note([4.6, 1.6], 'meets at ⟂', 15)],
    [ring(mulP(a, t), 0.6)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p[0]) < 0.05 || Math.abs(p[1]) < 0.05, hint: () => [note([4.6, 1.0], 'not on an axis', 15)] },
  ],
});

const MN_B: { a: V2; vs: number[] }[] = [{ a: [3, 4], vs: [5, 10, -5, 15] }, { a: [4, -3], vs: [5, -10, 15] }, { a: [-3, 4], vs: [10, -5] }, { a: [6, 8], vs: [5, 10, 20, -15] }];
const mnSize = defineProbe<{ a: V2; v: number }, number>({
  id: 'jacobian.min-norm-rates/shortest-size', concept: 'jacobian.min-norm-rates', pattern: 'set-value', prompt: 'Set the length of the shortest rate vector.', difficulty: 2,
  generate: (r) => { const b = r.pick(MN_B); return { a: b.a, v: r.pick(b.vs) }; },
  scene: ({ a, v }) => scene2(MNV, ...rateAxes(MNV), lineEls(a, v), txt([-4.2, 2.8], eqTxt(a, v), 'accent', 20), txt([-4.2, 2.2], 'one tip speed', 'given', 15)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.1, start: 4, display: 'slider' }),
  truth: ({ a, v }) => cl(Math.abs(v) / lenP(a)),
  tolerance: 0.05,
  reveal: ({ a, v }) => [truthArrow([0, 0], mulP(a, v / dotP(a, a)), `${n(Math.abs(v) / lenP(a))}`)],
  hints: ({ a, v }) => [
    [ring([0, 0], 0.35)],
    [note([4.6, 2.8], 'distance 0 → line', 15)],
    [{ k: 'segment', a: [0, 0], b: mulP(a, (v / dotP(a, a)) * 1.6), role: 'hint', width: 1.5, dash: true }, note([4.6, 2.2], 'along ⟂', 15)],
    [note([4.6, 1.6], `|V| / √(${n(a[0] * a[0])} + ${n(a[1] * a[1])})`, 16)],
  ],
  misconceptions: [
    { test: (p, { v }) => Math.abs(p - Math.abs(v)) < 0.06, hint: () => [note([4.6, 1.0], 'divide by |row|', 15)] },
    { test: (p, { a, v }) => Math.abs(p - Math.abs(v) / dotP(a, a)) < 0.06, hint: () => [note([4.6, 1.0], 'divide by |row| once', 15)] },
  ],
});

const mnPick = defineProbe<{ a: V2; t: number; cand: V2[] }, number[]>({
  id: 'jacobian.min-norm-rates/same-tip-velocity', concept: 'jacobian.min-norm-rates', pattern: 'pick-picture', prompt: 'Pick every rate vector giving the same V.', difficulty: 2,
  generate: (r) => {
    const a = r.pick(MN_A), t = r.pick([1, -1]), s = mulP(a, t), nn = perpP(a);
    const on = r.shuffle([1, -1, 2, -2].map((k) => addP(s, mulP(nn, k)))).filter((p) => Math.abs(p[0]) <= 3.5 && Math.abs(p[1]) <= 3.5);
    const off = r.shuffle([addP(s, [1, 0]), addP(s, [0, 1]), addP(mulP(nn, 1), [0, 0]), mulP(s, 2), addP(s, [-1, 0])]).filter((p) => Math.abs(p[0]) <= 3.5 && Math.abs(p[1]) <= 3.5 && Math.abs(dotP(a, p) - dotP(a, s)) > 0.5);
    const k = r.int(1, 2);
    return { a, t, cand: r.shuffle([...on.slice(0, k), ...off.slice(0, 4 - k)]) };
  },
  scene: ({ a, t }) => { const s = mulP(a, t), v = dotP(a, s); return scene2([-9.5, -3.4, 9.5, 3.4], grid(1, 1), arr([0, 0], s, 'given', 'works', 2.5), txt([-6, 2.7], eqTxt(a, v), 'accent', 20), txt([-6, 2.1], 'J θ̇ = V', 'given', 15)); },
  widget: ({ cand }) => ({ k: 'pick', options: cand.map((p) => card([-7.4, -3.9, 7.4, 3.9], grid(1), arr([0, 0], p, 'accent', undefined, 3.5), txt([4.5, 2.6], `(${n(p[0])}, ${n(p[1])})`, 'accent', 26))) }),
  truth: ({ a, t, cand }) => cand.map((p, k) => (Math.abs(dotP(a, p) - t * dotP(a, a)) < 1e-9 ? k : -1)).filter((k) => k >= 0),
  reveal: ({ a, t }) => [lineEls(a, t * dotP(a, a), 'truth', 'solution line')],
  hints: ({ a, t }) => [
    [box([-6, 2.7], 5.2, 0.8)],
    [note([6, 2.7], 'plug each in', 15)],
    [arr(mulP(a, t), addP(mulP(a, t), perpP(a)), 'hint', 'null step'), note([6, 2.1], 'add null steps', 15)],
    [note([6, 1.5], `must equal ${n(t * dotP(a, a))}`, 15)],
  ],
  misconceptions: [
    { test: (p, { a, t, cand }) => p.some((k) => Math.abs(dotP(a, cand[k]!) - t * dotP(a, a)) > 1e-9), hint: () => [note([6, 0.9], 'check the equation', 15)] },
  ],
});
P.push(mnFoot, mnSize, mnPick);

// ═════════════ 12. statics of redundant arms ═════════════
const RS_F: V2[] = [[2, 0], [-2, 0], [0, 2], [0, -2], [1, 0], [0, -1]];
const rsTorque = defineProbe<{ pts: V2[]; F: V2; k: number }, number>({
  id: 'jacobian.redundant-statics/joint-torque', concept: 'jacobian.redundant-statics', pattern: 'set-value', prompt: 'Tip pushes F at rest: set τ here.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const { pts } = arm3I(r), F = r.pick(RS_F), k = r.int(1, 3), t = cr2(subP(pts[3]!, pts[k - 1]!), F);
      if (t !== 0 && Math.abs(t) <= 10) return { pts, F, k };
    }
  },
  scene: ({ pts, F, k }) => {
    const tip = pts[3]!, v = fitView([...pts, addP(tip, F), [pts[0]![0] - 3, 0]], 2.0, 1.0);
    return scene2(v, grid(1, 1), arm(pts), arr(tip, addP(tip, F), 'accent', `F = (${n(F[0])}, ${n(F[1])})`, 3.5),
      ...pts.slice(0, 3).map((p, i) => txt(addP(p, [0.05, -0.5]), `${i + 1}`, i + 1 === k ? 'accent' : 'given', i + 1 === k ? 20 : 14)), circ(pts[k - 1]!, 0.35, 'accent'),
      txt([v[0] + 2, v[3] - 0.6], 'τ = Jᵀ F', 'given', 20), txt([v[0] + 2, v[3] - 1.2], `joint ${k}: τ = ?`, 'accent', 18), txt([v[0] + 2, v[3] - 1.8], '+ = counter-clockwise', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: ({ pts, F, k }) => cl(cr2(subP(pts[3]!, pts[k - 1]!), F)),
  reveal: ({ pts, F, k }) => [truthText([fitView([...pts, addP(pts[3]!, F), [pts[0]![0] - 3, 0]], 2.0, 1.0)[0] + 2, -0.5], `τ${sub(k)} = ${n(cr2(subP(pts[3]!, pts[k - 1]!), F))}`, 22)],
  hints: ({ pts, F, k }) => {
    const tip = pts[3]!, p = pts[k - 1]!, d = unitP(F), foot = addP(tip, mulP(d, dotP(subP(p, tip), d))), r = subP(tip, p);
    return [
      [ring(p, 0.45), ring(tip, 0.45)],
      [note(addP(p, [0, 0.8]), cr2(r, F) > 0 ? 'spins it ⟲' : 'spins it ⟳', 15)],
      [seg(addP(tip, mulP(d, -8)), addP(tip, mulP(d, 8)), 'hint', 1.5, true)],
      [seg(p, foot, 'hint', 3), note(addP(mulP(addP(p, foot), 0.5), [0.5, 0.35]), `arm ${n(lenP(subP(foot, p)))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { pts, F, k }) => Math.abs(p + cr2(subP(pts[3]!, pts[k - 1]!), F)) < 0.5, hint: ({ pts }) => [note(addP(pts[3]!, [0, 1.2]), 'check the turn way', 15)] },
    { test: (p, { pts, F, k }) => Math.abs(Math.abs(p) - Math.round(lenP(subP(pts[3]!, pts[k - 1]!)) * lenP(F))) < 0.5 && Math.abs(Math.abs(cr2(subP(pts[3]!, pts[k - 1]!), F)) - Math.abs(p)) > 0.5, hint: ({ pts }) => [note(addP(pts[3]!, [0, 1.2]), 'use the ⟂ distance', 15)] },
  ],
});

type Wall = 'push' | 'none' | 'pull';
const WALLS: Wall[] = ['push', 'none', 'pull'];
const RSW_L = [1.6, 1.4, 1.0];
const rsWall = defineProbe<{ q: number[]; opts: number[]; answer: number }, number>({
  id: 'jacobian.redundant-statics/swinging-into-wall', concept: 'jacobian.redundant-statics', pattern: 'pick-picture', prompt: 'Zero torques, swinging into a wall: tip force?', difficulty: 3,
  generate: (r) => { const sh = shuffled(r, 0, [1, 2]); return { q: [r.pick([10, 20, 30]), r.pick([-40, -30]), r.pick([-30, -20])], opts: sh.options, answer: sh.answer }; },
  scene: ({ q }) => {
    const { pts, tip } = fk(RSW_L, q), wx = tip[0];
    return scene2([-5.5, -1.6, 8.5, 3.4], grid(1), { k: 'segment', a: [wx + 0.15, -1.5], b: [wx + 0.15, 3.3], role: 'fixed', width: 8 }, arm(pts),
      ...curl([0, 0], 1.0, 60, 15, 'accent', 'swinging'), arr(addP(tip, [-1.2, 0.5]), addP(tip, [-0.2, 0.08]), 'accent', 'tip velocity', 2),
      txt([-3.3, 2.6], 'τ₁ = τ₂ = τ₃ = 0', 'given', 20), txt([-3.3, 1.9], 'redundant arm', 'given', 15), txt([wx + 1.0, 2.8], 'wall', 'fixed', 16));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => {
    const w = WALLS[o]!;
    return card([-2.6, -1.4, 2.6, 1.4], { k: 'segment', a: [0.6, -1.3], b: [0.6, 1.3], role: 'fixed', width: 8 }, pt([0.45, 0], 'given', undefined, 7),
      w === 'push' ? arr([0.45, 0], [1.9, 0], 'accent', undefined, 4) : w === 'pull' ? arr([0.45, 0], [-1.0, 0], 'accent', undefined, 4) : txt([-1.2, 0], 'F = 0', 'accent', 24),
      txt([0, -1.05], w === 'push' ? 'pushes' : w === 'pull' ? 'pulls' : 'no force', 'given', 16));
  }) }),
  truth: ({ answer }) => answer,
  reveal: ({ q }) => { const tip = fk(RSW_L, q).tip; return [truthArrow(tip, addP(tip, [1.4, 0]), 'pushes'), truthText([4.8, -0.9], 'moving links', 16)]; },
  hints: ({ q }) => {
    const { pts, tip } = fk(RSW_L, q);
    return [
      [ring(tip, 0.4)],
      [note([4.8, 2.0], 'links still moving', 15)],
      [...pts.slice(1, 3).map((p) => arr(p, addP(p, [0.6, -0.15]), 'hint')), note([4.8, 1.4], 'they carry momentum', 15)],
      [note([4.8, 0.8], 'Jᵀ F: rest only', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => WALLS[opts[p]!] === 'none', hint: () => [note([4.8, 0.2], 'τ = Jᵀ F needs rest', 15)] },
  ],
});

const rsBars = defineProbe<{ pts: V2[]; F: V2; opts: number[][]; answer: number }, number>({
  id: 'jacobian.redundant-statics/balancing-torques', concept: 'jacobian.redundant-statics', pattern: 'pick-picture', prompt: 'Pick the torques that make tip push F.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const { pts } = arm3I(r), F = r.pick(RS_F), tau = pts.slice(0, 3).map((p) => cl(cr2(subP(pts[3]!, p), F)));
      const wrong = [tau.map((x) => -x + 0), [...tau].reverse(), [0, 0, tau[2]!]];
      const all = [tau, ...wrong];
      if (tau.every((x) => x !== 0) && all.every((a, i) => all.every((b, j) => i === j || a.join() !== b.join()))) {
        const sh = shuffled(r, tau, wrong); return { pts, F, opts: sh.options, answer: sh.answer };
      }
    }
  },
  scene: ({ pts, F }) => {
    const tip = pts[3]!;
    return scene2(fitView([...pts, addP(tip, F), [pts[0]![0] - 4, 0]], 2.8, 0.8), grid(1, 1), arm(pts), arr(tip, addP(tip, F), 'accent', `F = (${n(F[0])}, ${n(F[1])})`, 3.5),
      ...pts.slice(0, 3).map((p, i) => txt(addP(p, [0.05, -0.5]), `${i + 1}`, 'given', 15)), txt([pts[0]![0] - 2.4, 2.6], 'at rest', 'given', 16), txt([pts[0]![0] - 2.4, 2.0], 'τ = Jᵀ F', 'given', 18));
  },
  widget: ({ opts }) => {
    const top = Math.max(1, ...opts.flat().map(Math.abs));
    return { k: 'choice', options: opts.map((tau) => card([-0.6, -1.25, 3.6, 1.25], { k: 'segment', a: [-0.3, 0], b: [3.3, 0], role: 'fixed', width: 1 },
      ...tau.flatMap((h, i): El2[] => [{ k: 'bar', x: i + 0.5, h: (h / top) * 0.85, w: 0.55, role: 'accent' }, txt([i + 0.5, h >= 0 ? -0.25 : 0.25], `τ${sub(i + 1)}`, 'given', 13), txt([i + 0.5, (h / top) * 0.85 + (h >= 0 ? 0.2 : -0.2)], n(h), 'accent', 13)]))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ pts, F }) => [truthText([pts[0]![0] - 2.4, 1.2], `τ = (${pts.slice(0, 3).map((p) => n(cr2(subP(pts[3]!, p), F))).join(', ')})`, 16)],
  hints: ({ pts, F }) => {
    const tip = pts[3]!, d = unitP(F);
    return [
      [ring(tip, 0.4)],
      [note([pts[0]![0] - 2.4, 1.4], 'τᵢ = rᵢ × F', 15)],
      [seg(addP(tip, mulP(d, -8)), addP(tip, mulP(d, 8)), 'hint', 1.5, true), note([pts[0]![0] - 2.4, 0.8], 'line of F', 15)],
      [ring(pts[2]!, 0.4), note([pts[0]![0] - 2.4, 0.2], `τ₃ = ${n(cr2(subP(tip, pts[2]!), F))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts, answer }) => opts[p]!.every((x, i) => Math.abs(x + opts[answer]![i]!) < 1e-9), hint: ({ pts }) => [note([pts[0]![0] - 2.4, -0.4], 'sign: arm pushes F', 15)] },
    { test: (p, { opts }) => opts[p]![0] === 0 && opts[p]![1] === 0, hint: ({ pts }) => [note([pts[0]![0] - 2.4, -0.4], 'every joint feels F', 15)] },
  ],
});
P.push(rsTorque, rsWall, rsBars);

// ═════════════ closed-chain helpers ═════════════
/** Two planar 2R chains from A and B whose tips meet at P (a five-bar loop). */
interface Five { A: V2; B: V2; E1: V2; E2: V2; P: V2 }
function five(r: Rng): Five {
  for (;;) {
    const A: V2 = [0, 0], B: V2 = [3, 0], P: V2 = [r.pick([1, 1.5, 2]), r.pick([2, 2.5, 3])];
    const E1: V2 = r.pick([[-1, 1.5], [-0.5, 2], [-1, 1], [0, 2]] as V2[]), E2: V2 = r.pick([[4, 1.5], [3.5, 2], [4, 1], [4.5, 2]] as V2[]);
    if (Math.abs(cr2(subP(E1, A), subP(P, E1))) > 1 && Math.abs(cr2(subP(E2, B), subP(P, E2))) > 1) return { A, B, E1, E2, P };
  }
}
const fiveEls = (f: Five, role: Role = 'given', opacity = 1): El2[] => [arm([f.A, f.E1, f.P], role, { opacity }), arm([f.B, f.E2, f.P], role, { opacity })];
/** Four-bar: ground A = (0,0), D = (d, 0); crank AB (a), coupler BC (b), rocker DC (c); C on the upper branch. */
function fourBar(a: number, b: number, c: number, d: number, phi: number, up = true): { A: V2; B: V2; C: V2; D: V2 } | null {
  const A: V2 = [0, 0], D: V2 = [d, 0], B = mulP(u(phi), a), BD = subP(D, B), L = lenP(BD);
  if (L > b + c - 1e-9 || L < Math.abs(b - c) + 1e-9) return null;
  const x = (b * b - c * c + L * L) / (2 * L), h = Math.sqrt(Math.max(b * b - x * x, 0)), e = unitP(BD);
  const C = addP(addP(B, mulP(e, x)), mulP(perpP(e), up ? -h : h));
  return { A, B: clP(B), C: clP(C), D };
}
const fbEls = (m: { A: V2; B: V2; C: V2; D: V2 }, role: Role = 'given', opacity = 1): El2[] => [
  ground(m.A), ground(m.D), seg(m.A, m.D, 'fixed', 1.5, true), arm([m.A, m.B, m.C, m.D], role, { opacity, width: 10 })];
/** Rocker rate for unit crank rate (both absolute angle rates). */
const rockerRate = (m: { A: V2; B: V2; C: V2; D: V2 }) => cr2(subP(m.B, m.A), subP(m.C, m.B)) / cr2(subP(m.C, m.D), subP(m.C, m.B));

// ═════════════ 13. velocities of a closed chain ═════════════
const pvRate = defineProbe<{ f: Five; w: number[] }, number>({
  id: 'jacobian.parallel-velocity/chain2-base-rate', concept: 'jacobian.parallel-velocity', pattern: 'set-value', prompt: 'Match V: set chain 2’s base rate.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const f = five(r), w = [r.pick([1, -1, 0.5, -0.5, 1.5]), r.pick([1, -1, 0.5, 2, -1.5])];
      const V = combo(cols([f.B, f.E2, f.P]), w);
      if (lenP(V) > 1.2 && lenP(V) * VS < 2.6) return { f, w };
    }
  },
  scene: ({ f, w }) => {
    const c = cols([f.B, f.E2, f.P]), V = combo(c, w);
    return scene2([-4.5, -1.2, 7.5, 4.8], grid(1), ...fiveEls(f), txt(addP(f.A, [0, -0.6]), 'chain 1', 'given', 14), txt(addP(f.B, [0, -0.6]), 'chain 2', 'given', 14),
      arr(f.P, addP(f.P, mulP(V, VS)), 'accent', 'V', 3.5), ...c.map((ci, i) => arr(f.P, addP(f.P, mulP(ci, VS)), 'fixed', `col ${i + 1}`, 1.5)),
      txt([5.8, 4.2], 'chain 2 cols:', 'fixed', 14), txt([5.8, 3.7], 'rate 1 each', 'fixed', 14), txt([-2.8, 4.2], 'V = J₁θ̇₁ = J₂θ̇₂', 'given', 18), circ(f.B, 0.35, 'accent'));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ w }) => w[0]!,
  reveal: ({ f, w }) => { const c = cols([f.B, f.E2, f.P]), a = addP(f.P, mulP(c[0]!, VS * w[0]!)); return [arr(f.P, a, 'truth', `${n(w[0]!)} × col 1`, 2.5), arr(a, addP(a, mulP(c[1]!, VS * w[1]!)), 'truth', undefined, 2)]; },
  hints: ({ f, w }) => {
    const c = cols([f.B, f.E2, f.P]), V = addP(f.P, mulP(combo(c, w), VS));
    return [
      [ring(f.B, 0.5), ring(f.E2, 0.4)],
      [note([-2.8, 3.6], 'V = w₁ col 1 + w₂ col 2', 14)],
      [seg(addP(V, mulP(c[1]!, -3)), addP(V, mulP(c[1]!, 3)), 'hint', 1.5, true)],
      [seg(addP(f.P, mulP(c[0]!, -3)), addP(f.P, mulP(c[0]!, 3)), 'hint', 1.5, true), note([-2.8, 3.0], 'they cross at w₁', 14)],
    ];
  },
  misconceptions: [{ test: (p, { w }) => Math.abs(p + w[0]!) < 0.01 && w[0] !== 0, hint: () => [note([-2.8, 2.4], 'check the direction', 15)] }],
});

const pvPair = defineProbe<{ a: number; c: number; ang: number; d: number; cand: number[][] }, number[]>({
  id: 'jacobian.parallel-velocity/consistent-rates', concept: 'jacobian.parallel-velocity', pattern: 'pick-picture', prompt: 'Pick every consistent pair of crank rates.', difficulty: 3,
  generate: (r) => {
    const [a, c] = r.pick([[1, 2], [2, 1], [1.5, 1.5], [1, 1], [2, 2]] as const), ang = r.pick([60, 75, 90, 105, 120]), d = r.pick([3, 3.5]);
    const k = a / c, good = r.shuffle([1, -1, 2]).slice(0, r.int(1, 2)).map((s) => [s, s * k]);
    const bad = r.shuffle([[1, -k], [1, k + 1], [2, 2 * k - 1], [-1, k], [1, 0]]).slice(0, 4 - good.length);
    return { a, c, ang, d, cand: r.shuffle([...good, ...bad]).map((p) => p.map((x) => cl(x))) };
  },
  scene: ({ a, c, ang, d }) => {
    const B = mulP(u(ang), a), C = addP([d, 0], mulP(u(ang), c));
    return scene2([-4.6, -1.4, 8, 3.2], ...fbEls({ A: [0, 0], B, C, D: [d, 0] }), txt(addP(mulP(B, 0.5), [-0.5, 0]), `${n(a)}`, 'given', 15), txt(addP([d, 0], addP(mulP(u(ang), c * 0.5), [0.45, 0])), `${n(c)}`, 'given', 15),
      txt([-2.6, 2.6], 'crank ∥ rocker', 'given', 16), txt([-2.6, 2.0], 'ω_A, ω_D: rates', 'given', 14), txt([6.4, 2.6], 'one loop:', 'given', 15), txt([6.4, 2.0], 'B, C must agree', 'given', 14));
  },
  widget: ({ a, c, ang, d, cand }) => {
    const B = mulP(u(ang), a), C = addP([d, 0], mulP(u(ang), c));
    return { k: 'pick', options: cand.map((w) => card([-1.9, -1.0, d + 2.0, 2.6], ...fbEls({ A: [0, 0], B, C, D: [d, 0] }, 'fixed', 0.6), ...rateCurl([0, 0], w[0]!, 'accent', undefined, 0.45), ...rateCurl([d, 0], w[1]!, 'accent', undefined, 0.45),
      txt([d / 2, 2.25], `ω_A = ${n(w[0]!)}, ω_D = ${n(w[1]!)}`, 'accent', 15))) };
  },
  truth: ({ a, c, cand }) => cand.map((w, k) => (Math.abs(w[1]! - (w[0]! * a) / c) < 1e-6 ? k : -1)).filter((k) => k >= 0),
  reveal: ({ a, c }) => [truthText([6.4, 0.8], `ω_D = ${n(a / c)} ω_A`, 18)],
  hints: ({ a, c, ang, d }) => {
    const B = mulP(u(ang), a), C = addP([d, 0], mulP(u(ang), c)), vb = mulP(perpP(u(ang)), a * 0.6);
    return [
      [ring(B, 0.4), ring(C, 0.4)],
      [arr(B, addP(B, vb), 'hint', 'v_B'), note([6.4, 1.4], 'B, C move ∥', 14)],
      [note([6.4, 0.8], 'coupler can’t stretch', 14), arr(C, addP(C, vb), 'hint', 'v_C = v_B')],
      [note([6.4, 0.2], `ω_D · ${n(c)} = ω_A · ${n(a)}`, 15)],
    ];
  },
  misconceptions: [{ test: (p, { a, c, cand }) => p.some((k) => Math.abs(cand[k]![1]! + (cand[k]![0]! * a) / c) < 1e-6), hint: () => [note([6.4, -0.4], 'same turning sense', 15)] }],
});

const pvCount = defineProbe<{ m: number; seed: number }, number>({
  id: 'jacobian.parallel-velocity/free-rates', concept: 'jacobian.parallel-velocity', pattern: 'count', prompt: 'How many joint rates can you choose freely?', difficulty: 2,
  generate: (r) => ({ m: r.pick([4, 4, 5, 6]), seed: r.int(0, 2) }),
  scene: ({ m, seed }) => {
    const pts = Array.from({ length: m }, (_, i) => { const t = -90 - 180 / m + (360 * i) / m + (seed - 1) * 8; return addP([0, 1.4], mulP(u(t), 2 + 0.25 * Math.sin(i * 2.1 + seed))); });
    const g0 = pts[0]!, g1 = pts[1]!;
    return scene2([-5.6, -1.6, 5.6, 3.8], arm([...pts, pts[0]!], 'given', { width: 10 }), seg(g0, g1, 'fixed', 8), ground(g0), ground(g1),
      txt([-4.0, 3.2], `${m} hinges`, 'given', 18), txt([-4.0, 2.6], 'one closed loop', 'given', 15), txt([4.0, 3.2], 'planar loop:', 'given', 15), txt([4.0, 2.6], '3 constraints', 'given', 15));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ m }) => m - 3,
  reveal: ({ m }) => [truthText([4.0, 1.6], `${m} − 3 = ${m - 3}`, 22)],
  hints: ({ m }) => [
    [box([-4.0, 2.9], 3.0, 1.3)],
    [note([4.0, 2.0], 'V = J₁θ̇₁ = J₂θ̇₂', 14)],
    [note([4.0, 1.4], 'loop closing ties 3', 14)],
    [note([4.0, 0.8], `${m} rates, 3 ties`, 15)],
  ],
  misconceptions: [
    { test: (p, { m }) => p === m, hint: () => [note([-4.0, 1.8], 'loop removes some', 15)] },
    { test: (p, { m }) => p === m - 1, hint: () => [note([-4.0, 1.8], 'planar twist: 3 rows', 15)] },
  ],
});
P.push(pvRate, pvPair, pvCount);

// ═════════════ 14. internal force ═════════════
interface Hold { bA: V2; eA: V2; L: V2; bB: V2; eB: V2; R: V2 }
function hold(r: Rng): Hold {
  const h = r.pick([2, 3]), w = r.pick([1, 2]);
  return { bA: [-3, 0], eA: r.pick([[-3, h], [-4, h - 1], [-2, h + 1]] as V2[]), L: [-w, h], bB: [3, 0], eB: r.pick([[3, h], [4, h - 1], [2, h + 1]] as V2[]), R: [w, h] };
}
const holdEls = (g: Hold, role: Role = 'given'): El2[] => [arm([g.bA, g.eA, g.L], role), arm([g.bB, g.eB, g.R], role), seg(g.L, g.R, 'given', 10)];
const ifTorque = defineProbe<{ g: Hold; f: number; k: number }, number>({
  id: 'jacobian.internal-force/squeeze-torque', concept: 'jacobian.internal-force', pattern: 'set-value', prompt: 'Squeeze, no net push: set arm B’s τ.', difficulty: 3,
  generate: (r) => ({ g: hold(r), f: r.pick([1, 2, 3]), k: r.int(0, 1) }),
  scene: ({ g, f, k }) => {
    const j = k === 0 ? g.bB : g.eB;
    return scene2([-7, -1.2, 7, 5.2], grid(1, 1), ...holdEls(g), arr(addP(g.L, [-f * 0.5, 0]), g.L, 'accent', `F_A = ${f}`, 3.5),
      txt([-5.2, 4.6], 'arm A pushes', 'given', 15), txt([5.2, 4.6], 'arm B: τ = ?', 'accent', 16), circ(j, 0.35, 'accent'), txt([5.2, 4.0], k === 0 ? 'at its base' : 'at its elbow', 'given', 14), txt([5.2, 3.4], '+ = ⟲', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ g, f, k }) => cl(cr2(subP(g.R, k === 0 ? g.bB : g.eB), [-f, 0])),
  reveal: ({ g, f, k }) => [truthArrow(addP(g.R, [f * 0.5, 0]), g.R, `F_B = −${f}`), truthText([5.2, 2.6], `τ = ${n(cr2(subP(g.R, k === 0 ? g.bB : g.eB), [-f, 0]))}`, 22)],
  hints: ({ g, f, k }) => {
    const j = k === 0 ? g.bB : g.eB;
    return [
      [ring(g.R, 0.4)],
      [nudge(addP(g.R, [1.2, 0.9]), addP(g.R, [0.25, 0.2])), note(addP(g.R, [1.6, 1.3]), 'F_B = −F_A', 15)],
      [seg([g.R[0] - 6, g.R[1]], [g.R[0] + 6, g.R[1]], 'hint', 1.5, true), note([5.2, 2.0], 'τ = r × F_B', 15)],
      [seg(j, [j[0], g.R[1]], 'hint', 3), note([j[0] + 0.7, (j[1] + g.R[1]) / 2], `arm ${n(Math.abs(g.R[1] - j[1]))}`, 14)],
    ];
    void f;
  },
  misconceptions: [
    { test: (p, { g, f, k }) => Math.abs(p + cr2(subP(g.R, k === 0 ? g.bB : g.eB), [-f, 0])) < 0.5, hint: () => [note([5.2, 1.4], 'B pushes back: −F_A', 15)] },
  ],
});

type Pair = 'squeeze' | 'couple' | 'same' | 'unequal';
const PAIRS: Pair[] = ['squeeze', 'couple', 'same', 'unequal'];
const ifPick = defineProbe<{ tilt: number; opts: number[]; answer: number }, number>({
  id: 'jacobian.internal-force/zero-net-wrench', concept: 'jacobian.internal-force', pattern: 'pick-picture', prompt: 'Pick the forces with zero net wrench.', difficulty: 2,
  generate: (r) => { const sh = shuffled(r, 0, [1, 2, 3]); return { tilt: r.pick([0, 15, -15, 25]), opts: sh.options, answer: sh.answer }; },
  scene: ({ tilt }) => {
    const e = u(tilt), L = mulP(e, -2), R = mulP(e, 2);
    return scene2([-6.5, -2.2, 6.5, 2.4], arm([[-5, -1.8], addP(L, [-1.2, -1.2]), L], 'given'), arm([[5, -1.8], addP(R, [1.2, -1.2]), R], 'given'), seg(L, R, 'given', 10),
      txt([-4.6, 1.8], 'two arms, a bar', 'given', 15), txt([4.6, 1.8], 'bar stays still', 'given', 15));
  },
  widget: ({ tilt, opts }) => {
    const e = u(tilt), L = mulP(e, -2), R = mulP(e, 2), n2 = perpP(e);
    const pair = (p: Pair): El2[] => p === 'squeeze' ? [arr(L, addP(L, mulP(e, 1.2)), 'accent', undefined, 3.5), arr(R, addP(R, mulP(e, -1.2)), 'accent', undefined, 3.5)]
      : p === 'couple' ? [arr(L, addP(L, mulP(n2, 1.2)), 'accent', undefined, 3.5), arr(R, addP(R, mulP(n2, -1.2)), 'accent', undefined, 3.5)]
      : p === 'same' ? [arr(L, addP(L, mulP(e, 1.2)), 'accent', undefined, 3.5), arr(R, addP(R, mulP(e, 1.2)), 'accent', undefined, 3.5)]
      : [arr(L, addP(L, mulP(e, 1.6)), 'accent', undefined, 3.5), arr(R, addP(R, mulP(e, -0.6)), 'accent', undefined, 3.5)];
    return { k: 'choice', options: opts.map((o) => card([-4.3, -2.2, 4.3, 2.2], seg(L, R, 'given', 8), ...pair(PAIRS[o]!))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ tilt }) => { const e = u(tilt); return [truthText([0, -1.6], 'equal, opposite, aligned', 16), arr(mulP(e, -2), mulP(e, -0.8), 'truth', undefined, 3), arr(mulP(e, 2), mulP(e, 0.8), 'truth', undefined, 3)]; },
  hints: ({ tilt }) => {
    const e = u(tilt);
    return [
      [ring(mulP(e, -2), 0.45), ring(mulP(e, 2), 0.45)],
      [note([0, 1.9], 'net force: sum', 15)],
      [note([0, 1.35], 'net torque: lines', 15)],
      [seg(mulP(e, -4), mulP(e, 4), 'hint', 1.5, true), note([0, -1.6], 'one shared line?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => PAIRS[opts[p]!] === 'couple', hint: () => [note([0, -2.0], 'that pair spins it', 15)] },
    { test: (p, { opts }) => PAIRS[opts[p]!] === 'unequal', hint: () => [note([0, -2.0], 'sizes must match', 15)] },
  ],
});

const ifDraw = defineProbe<{ L: V2; R: V2; s: number }, V2>({
  id: 'jacobian.internal-force/draw-other-force', concept: 'jacobian.internal-force', pattern: 'place-vector', prompt: 'Draw arm B’s force for a pure squeeze.', difficulty: 2,
  generate: (r) => {
    const L: V2 = [r.pick([-3, -2]), r.pick([0, 1])], R: V2 = [r.pick([2, 3]), r.pick([1, 2, -1])];
    return { L, R, s: r.pick([1, 1.5, 2]) };
  },
  scene: ({ L, R, s }) => {
    const e = unitP(subP(R, L));
    return scene2([-6.6, -3.2, 6.6, 3.6], grid(1), arm([[-5.5, -3], addP(L, [-1.5, -1.5]), L], 'given', { opacity: 0.8 }), arm([[5.5, -3], addP(R, [1.5, -1.5]), R], 'given', { opacity: 0.8 }), seg(L, R, 'given', 10),
      arr(L, addP(L, mulP(e, s)), 'accent', 'F_A', 3.5), txt([-4.8, 3.0], 'bar stays still', 'given', 15), txt(addP(R, [0.6, 0.6]), 'B', 'given', 16), txt(addP(L, [-0.6, 0.6]), 'A', 'given', 16));
  },
  widget: ({ R }) => ({ k: 'vector', from: R, start: addP(R, [0, 1]), snap: 0.1 }),
  truth: ({ L, R, s }) => clP(addP(R, mulP(unitP(subP(R, L)), -s))),
  tolerance: 0.3,
  reveal: ({ L, R, s }) => [truthArrow(R, addP(R, mulP(unitP(subP(R, L)), -s)), 'F_B = −F_A')],
  hints: ({ L, R, s }) => {
    const e = unitP(subP(R, L));
    return [
      [ring(R, 0.45)],
      [note([-4.8, 2.4], 'cancel F_A', 15)],
      [seg(addP(L, mulP(e, -2)), addP(R, mulP(e, 2)), 'hint', 1.5, true), note([-4.8, 1.8], 'collinear: no spin', 15)],
      [arr(R, addP(R, mulP(e, -s * 0.5)), 'hint', `length ${n(s)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { L, R, s }) => dst(p, addP(R, mulP(unitP(subP(R, L)), s))) < 0.3, hint: () => [note([-4.8, 1.2], 'that pulls the bar', 15)] },
  ],
});
P.push(ifTorque, ifPick, ifDraw);

// ═════════════ 15. admissible velocities of a loop ═════════════
const NRM: V3[] = [[0, 0, 1], [1, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 1], [0, 1, 1], [1, -1, 0]];
const unit3 = (v: readonly number[]): V3 => { const l = Math.hypot(v[0]!, v[1]!, v[2]!) || 1; return [v[0]! / l, v[1]! / l, v[2]! / l]; };
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const CAM3: View3 = { distance: 7, target: [0, 0, 0], yaw: -0.85, pitch: 0.42 };
/** A world point that lands at screen position (sx, sy) ∈ [−1, 1]² for this camera: keeps 3D labels in view. */
function hud(v: View3, sx: number, sy: number): V3 {
  const f = [-Math.cos(v.pitch) * Math.cos(v.yaw), -Math.cos(v.pitch) * Math.sin(v.yaw), -Math.sin(v.pitch)];
  const rr = cross(f, [0, 0, 1]), rn = norm(rr), rgt = [rr[0] / rn, rr[1] / rn, rr[2] / rn], up = cross(rgt, f);
  const h = Math.tan(20 * D) * v.distance;
  return [0, 1, 2].map((i) => v.target[i]! + rgt[i]! * sx * h * 2.0 + up[i]! * sy * h * 0.9) as unknown as V3;
}
const hudT = (v: View3, sx: number, sy: number, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at: hud(v, sx, sy), text, role });
const psLine = defineProbe<{ n1: V3; n2: V3 }, V3>({
  id: 'jacobian.parallel-singularity/common-line', concept: 'jacobian.parallel-singularity', pattern: 'place-point', prompt: 'Place a point on both chains’ velocity planes.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [a, b] = r.shuffle([...NRM]).slice(0, 2) as [V3, V3], d = unit3(cross(a, b));
      if (norm(cross(a, b)) > 0.5 && lineDiff3(d, unit3([1, -1, 1])) > 0.3) return { n1: unit3(a), n2: unit3(b) };
    }
  },
  scene: ({ n1, n2 }) => scene3([
    { k: 'frame3', g: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], len: 0.8, role: 'fixed' },
    { k: 'plane3', point: [0, 0, 0], normal: n1, size: 3.2, role: 'accent', opacity: 0.35 },
    { k: 'plane3', point: [0, 0, 0], normal: n2, size: 3.2, role: 'given', opacity: 0.3 },
    hudT(CAM3, -0.75, 0.85, 'violet: chain 1', 'accent'),
    hudT(CAM3, -0.75, 0.72, 'grey: chain 2'),
  ], CAM3),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ n1, n2 }) => { let d = unit3(cross(n1, n2)); if (d[2] < 0 || (d[2] === 0 && d[0] < 0)) d = [-d[0] + 0, -d[1] + 0, -d[2] + 0]; return [cl(d[0] * 1.2), cl(d[1] * 1.2), cl(d[2] * 1.2)]; },
  judge: (p, { n1, n2 }) => {
    const d = unit3(cross(n1, n2)), t = p[0] * d[0] + p[1] * d[1] + p[2] * d[2], off = Math.hypot(p[0] - t * d[0], p[1] - t * d[1], p[2] - t * d[2]);
    return { ok: off <= 0.2 && Math.abs(t) >= 0.5, err: off + (Math.abs(t) < 0.5 ? 1 : 0) };
  },
  reveal: ({ n1, n2 }) => [{ k: 'axis3', point: [0, 0, 0], dir: unit3(cross(n1, n2)), length: 4, role: 'truth', label: 'admissible' }],
  hints: ({ n1, n2 }) => [
    [ring3([0, 0, 0], 0.3), hudT(CAM3, 0.65, 0.85, 'both through 0', 'hint')],
    [hudT(CAM3, 0.65, 0.72, 'in plane 1 and 2', 'hint')],
    [{ k: 'axis3', point: [0, 0, 0], dir: n1, length: 1.6, role: 'hint', label: 'n₁' }, { k: 'axis3', point: [0, 0, 0], dir: n2, length: 1.6, role: 'hint', label: 'n₂' }],
    [hudT(CAM3, 0.65, 0.59, '⟂ to n₁ and n₂', 'hint')],
  ],
  misconceptions: [{ test: (p) => Math.hypot(...p) < 0.5, hint: () => [hudT(CAM3, 0.65, 0.46, 'away from 0', 'hint')] }],
});
function lineDiff3(a: V3, b: V3) { return 1 - Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2]); }

type Rg = { kind: 'plane' | 'line' | 'all'; v: V3 };
const PS_CASES: { a: Rg; b: Rg; dim: number }[] = [
  { a: { kind: 'plane', v: [0, 0, 1] }, b: { kind: 'plane', v: [1, 0, 0] }, dim: 1 },
  { a: { kind: 'plane', v: [0, 0, 1] }, b: { kind: 'plane', v: [0, 0, 1] }, dim: 2 },
  { a: { kind: 'plane', v: [0, 0, 1] }, b: { kind: 'line', v: [1, 1, 0] }, dim: 1 },
  { a: { kind: 'plane', v: [0, 0, 1] }, b: { kind: 'line', v: [0, 1, 1] }, dim: 0 },
  { a: { kind: 'line', v: [1, 0, 0] }, b: { kind: 'line', v: [0, 1, 1] }, dim: 0 },
  { a: { kind: 'all', v: [0, 0, 0] }, b: { kind: 'plane', v: [1, 1, 0] }, dim: 2 },
  { a: { kind: 'plane', v: [1, 0, 0] }, b: { kind: 'plane', v: [0, 1, 0] }, dim: 1 },
];
const rgEl = (g: Rg, role: Role): El3 => g.kind === 'plane' ? { k: 'plane3', point: [0, 0, 0], normal: g.v, size: 3, role, opacity: role === 'accent' ? 0.35 : 0.3 }
  : g.kind === 'line' ? { k: 'axis3', point: [0, 0, 0], dir: unit3(g.v), length: 4, role } : { k: 'box3', g: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], half: [1.3, 1.3, 1.3], role, opacity: 0.12 };
const psDim = defineProbe<{ k: number }, number>({
  id: 'jacobian.parallel-singularity/admissible-dimension', concept: 'jacobian.parallel-singularity', pattern: 'count', prompt: 'How many dimensions do both ranges share?', difficulty: 2,
  generate: (r) => ({ k: r.int(0, PS_CASES.length - 1) }),
  scene: ({ k }) => {
    const c = PS_CASES[k]!, nm = (g: Rg) => (g.kind === 'all' ? 'everything' : g.kind);
    return scene3([
      { k: 'frame3', g: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], len: 0.7, role: 'fixed' },
      rgEl(c.a, 'accent'), rgEl(c.b, 'given'),
      hudT(CAM3, -0.75, 0.85, `chain 1: ${nm(c.a)}`, 'accent'),
      hudT(CAM3, -0.75, 0.72, `chain 2: ${nm(c.b)}`),
    ], CAM3);
  },
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ k }) => PS_CASES[k]!.dim,
  reveal: ({ k }) => { const c = PS_CASES[k]!; return [hudT(CAM3, 0, -0.85, `shared: ${c.dim}`, 'truth')]; },
  hints: ({ k }) => {
    const c = PS_CASES[k]!, sameP = c.a.kind === 'plane' && c.b.kind === 'plane' && c.a.v.join() === c.b.v.join();
    return [
      [ring3([0, 0, 0], 0.3), hudN(CAM3, 0.85, 'common part only')],
      [hudN(CAM3, 0.72, 'at most smaller')],
      [hudN(CAM3, 0.59, sameP ? 'same plane twice?' : c.a.kind === 'all' ? 'space holds all' : 'two planes: a line')],
      [hudN(CAM3, 0.46, c.b.kind === 'line' || c.a.kind === 'line' ? 'line inside plane?' : 'tilted vs flat')],
    ];
  },
  misconceptions: [{ test: (p, { k }) => p === Math.min(dimOf(PS_CASES[k]!.a), dimOf(PS_CASES[k]!.b)) + 0 && p !== PS_CASES[k]!.dim, hint: () => [hudN(CAM3, 0.33, 'smaller is only a cap')] }],
});
function hudN(v: View3, sy: number, text: string): El3 { return hudT(v, 0.65, sy, text, 'hint'); }
function dimOf(g: Rg) { return g.kind === 'all' ? 3 : g.kind === 'plane' ? 2 : 1; }

const psDrag = defineProbe<{ f: Five; ang: number }, V2>({
  id: 'jacobian.parallel-singularity/drag-to-drop', concept: 'jacobian.parallel-singularity', pattern: 'place-point', prompt: 'Move the tip where admissible motion drops.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const f = five(r), l1 = dst(f.A, f.E1) + dst(f.E1, f.P), b1 = dst(f.B, f.E2), b2 = dst(f.E2, f.P);
      const ang = r.pick([40, 50, 60, 70]), T = mulP(u(ang), l1), dB = dst(T, f.B);
      const W = addP(T, [1.5, -1.5]);
      const onAny = (p: V2) => [Math.abs(lenP(p) - l1), Math.abs(lenP(p) - Math.abs(dst(f.A, f.E1) - dst(f.E1, f.P))), Math.abs(dst(p, f.B) - b1 - b2), Math.abs(dst(p, f.B) - Math.abs(b1 - b2))].some((e) => e < 0.3);
      if (dB < b1 + b2 - 0.3 && dB > Math.abs(b1 - b2) + 0.3 && !onAny(W)) return { f, ang };
    }
  },
  scene: ({ f }) => scene2([-5, -1.2, 8, 5.4], grid(1), ...fiveEls(f), txt(addP(f.A, [0, -0.6]), 'chain 1', 'given', 14), txt(addP(f.B, [0, -0.6]), 'chain 2', 'given', 14),
    txt([-3, 4.8], 'all hinges free', 'given', 15), txt([-3, 4.2], 'drag the tip', 'accent', 15)),
  widget: ({ f }) => ({ k: 'point', start: f.P, snap: 0.05 }),
  truth: ({ f, ang }) => clP(mulP(u(ang), dst(f.A, f.E1) + dst(f.E1, f.P))),
  judge: (p, { f }) => {
    const a1 = dst(f.A, f.E1), a2 = dst(f.E1, f.P), b1 = dst(f.B, f.E2), b2 = dst(f.E2, f.P), dA = lenP(p), dB = dst(p, f.B);
    const reachA = dA <= a1 + a2 + 0.15 && dA >= Math.abs(a1 - a2) - 0.15, reachB = dB <= b1 + b2 + 0.15 && dB >= Math.abs(b1 - b2) - 0.15;
    const e = Math.min(Math.abs(dA - a1 - a2), Math.abs(dA - Math.abs(a1 - a2)), Math.abs(dB - b1 - b2), Math.abs(dB - Math.abs(b1 - b2)));
    return { ok: reachA && reachB && e <= 0.15, err: e + (reachA && reachB ? 0 : 1) };
  },
  reveal: ({ f }) => { const a = dst(f.A, f.E1) + dst(f.E1, f.P), b = dst(f.B, f.E2) + dst(f.E2, f.P); return [circ(f.A, a, 'truth', true), circ(f.B, b, 'truth', true), truthText([5.8, 4.8], 'a chain straight', 16)]; },
  hints: ({ f }) => {
    const a = dst(f.A, f.E1) + dst(f.E1, f.P);
    return [
      [ring(f.E1, 0.4), ring(f.E2, 0.4)],
      [note([5.8, 4.8], 'a chain loses one', 15)],
      [note([5.8, 4.2], 'chain straight: singular', 15)],
      [circ(f.A, a, 'hint', true), note(addP(mulP(u(80), a), [0.8, 0.3]), 'chain 1 straight', 14)],
    ];
  },
  misconceptions: [{ test: (p, { f }) => dst(p, f.P) < 0.3, hint: () => [note([5.8, 3.6], 'both chains bend here', 15)] }],
});
P.push(psLine, psDim, psDrag);

// ═════════════ four-bar singular poses ═════════════
type FB = { A: V2; B: V2; C: V2; D: V2 };
const FB_SETS: [number, number, number, number][] = [[2, 2, 1.5, 3], [1.5, 2.5, 2, 3.5], [2, 3, 2, 3.5]];
/** Pose with B, C, D in a line (crank-driven lock). */
function fbBCD(s: [number, number, number, number]): FB {
  const [a, b, c, d] = s, phi = Math.acos((a * a + d * d - (b + c) ** 2) / (2 * a * d)) / D, B = mulP(u(phi), a), D_: V2 = [d, 0];
  return { A: [0, 0], B: clP(B), C: clP(addP(B, mulP(unitP(subP(D_, B)), b))), D: D_ };
}
/** Pose with A, B, C in a line (rocker-driven lock). */
function fbABC(s: [number, number, number, number]): FB {
  const [a, b, c, d] = s, psi = Math.acos(((a + b) ** 2 - d * d - c * c) / (2 * d * c)) / D, C = addP([d, 0], mulP(u(psi), c));
  return { A: [0, 0], B: clP(mulP(unitP(C), a)), C: clP(C), D: [d, 0] };
}
/** A generic pose with C above the ground line. */
function fbAt(s: [number, number, number, number], phi: number): FB | null {
  const m1 = fourBar(s[0], s[1], s[2], s[3], phi, true), m2 = fourBar(s[0], s[1], s[2], s[3], phi, false);
  if (!m1 || !m2) return m1 ?? m2;
  return m1.C[1] >= m2.C[1] ? m1 : m2;
}
const FBV: [number, number, number, number] = [-3.6, -1.4, 7.4, 3.9];
const motor = (p: V2, role: Role = 'accent'): El2[] => [circ(p, 0.32, role), txt(addP(p, [0, -0.62]), 'M', role, 15)];
const jName = ['A', 'B', 'C', 'D'];
const fbLabels = (m: FB): El2[] => [m.A, m.B, m.C, m.D].map((p, i) => txt(addP(p, [i === 1 || i === 2 ? 0 : -0.4, i === 1 || i === 2 ? 0.45 : 0.35]), jName[i]!, 'given', 15));

// ═════════════ 16. passive rates from the driven one ═════════════
const VBS = 0.6;
function apGen(r: Rng) {
  for (;;) {
    const s = r.pick(FB_SETS), phi = r.pick([40, 55, 70, 100, 115]), m = fbAt(s, phi);
    if (!m) continue;
    const w = rockerRate(m), sb = Math.abs(cr2(unitP(subP(m.C, m.D)), unitP(subP(m.C, m.B))));
    if (Math.abs(w) > 0.3 && Math.abs(w) < 2.5 && sb > 0.35) return { s, phi };
  }
}
const apRate = defineProbe<{ s: [number, number, number, number]; phi: number }, number>({
  id: 'jacobian.active-passive-split/output-rate', concept: 'jacobian.active-passive-split', pattern: 'set-value', prompt: 'Crank turns at rate 1: set rocker’s rate.', difficulty: 3,
  generate: apGen,
  scene: ({ s, phi }) => {
    const m = fbAt(s, phi)!, vB = mulP(perpP(subP(m.B, m.A)), VBS);
    return scene2(FBV, grid(1), ...fbEls(m), ...fbLabels(m), ...motor(m.A), ...rateCurl(m.A, 1, 'accent', 'ω = 1', 0.6), arr(m.B, addP(m.B, vB), 'accent', 'v_B', 2.5),
      txt([5.4, 3.4], 'rocker DC: ω = ?', 'given', 16), txt([5.4, 2.8], '+ = ⟲', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ s, phi }) => cl(Math.round(rockerRate(fbAt(s, phi)!) * 100) / 100),
  tolerance: 0.1,
  reveal: ({ s, phi }) => { const m = fbAt(s, phi)!, w = rockerRate(m); return [arr(m.C, addP(m.C, mulP(perpP(subP(m.C, m.D)), w * VBS)), 'truth', 'v_C', 3), truthText([5.4, 1.2], `ω = ${n(w)}`, 22)]; },
  hints: ({ s, phi }) => {
    const m = fbAt(s, phi)!, e = unitP(subP(m.C, m.B)), vB = mulP(perpP(subP(m.B, m.A)), VBS), pr = mulP(e, dotP(vB, e));
    return [
      [ring(m.B, 0.4), ring(m.C, 0.4)],
      [seg(addP(m.C, mulP(unitP(perpP(subP(m.C, m.D))), -2)), addP(m.C, mulP(unitP(perpP(subP(m.C, m.D))), 2)), 'hint', 1.5, true), note([5.4, 2.2], 'C moves ⟂ DC', 15)],
      [arr(m.B, addP(m.B, pr), 'hint', 'along BC'), note([5.4, 1.6], 'same along BC', 15)],
      [arr(m.C, addP(m.C, pr), 'hint'), note([5.4, 1.0], `|DC| = ${n(dst(m.C, m.D), 1)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(p - 1) < 0.06, hint: () => [note([5.4, 0.4], 'rocker ≠ crank rate', 15)] },
    { test: (p, { s, phi }) => Math.abs(p + rockerRate(fbAt(s, phi)!)) < 0.1, hint: () => [note([5.4, 0.4], 'check the turning way', 15)] },
  ],
});

const apSafe = defineProbe<{ s: [number, number, number, number]; kind: 'BCD' | 'ABC' }, number[]>({
  id: 'jacobian.active-passive-split/safe-input', concept: 'jacobian.active-passive-split', pattern: 'pick-picture', prompt: 'Pick every joint safe to drive here.', difficulty: 3,
  generate: (r) => ({ s: r.pick(FB_SETS), kind: r.pick(['BCD', 'ABC'] as const) }),
  scene: ({ s, kind }) => {
    const m = kind === 'BCD' ? fbBCD(s) : fbABC(s);
    return scene2([-4.6, -1.4, 9.4, 3.6], ...fbEls(m), ...fbLabels(m), txt([7.6, 2.8], 'one motor,', 'given', 15), txt([7.6, 2.2], 'three passive', 'given', 15));
  },
  widget: ({ s, kind }) => {
    const m = kind === 'BCD' ? fbBCD(s) : fbABC(s), P4 = [m.A, m.B, m.C, m.D];
    return { k: 'pick', options: P4.map((p, i) => card([-2.0, -1.5, 6.0, 2.7], ...fbEls(m, 'fixed', 0.7), ...motor(p), txt([2.0, 2.3], `motor ${jName[i]}`, 'accent', 18))) };
  },
  truth: ({ kind }) => (kind === 'BCD' ? [1, 2, 3] : [0, 1, 2]),
  reveal: ({ s, kind }) => { const m = kind === 'BCD' ? fbBCD(s) : fbABC(s), L3 = kind === 'BCD' ? [m.B, m.D] : [m.A, m.C]; return [seg(L3[0]!, L3[1]!, 'truth', 3), truthText([7.6, 1.2], kind === 'BCD' ? 'not A' : 'not D', 20)]; },
  hints: ({ s, kind }) => {
    const m = kind === 'BCD' ? fbBCD(s) : fbABC(s), L3 = kind === 'BCD' ? [m.B, m.C, m.D] : [m.A, m.B, m.C];
    return [
      [...L3.map((p) => ring(p, 0.35))],
      [note([7.6, 1.6], 'passive three aligned?', 15)],
      [seg(addP(L3[0]!, mulP(unitP(subP(L3[2]!, L3[0]!)), -1)), addP(L3[2]!, mulP(unitP(subP(L3[2]!, L3[0]!)), 1)), 'hint', 1.5, true)],
      [note([7.6, 1.0], 'aligned = locked', 15)],
    ];
  },
  misconceptions: [{ test: (p, { kind }) => p.includes(kind === 'BCD' ? 0 : 3), hint: () => [note([7.6, 0.4], 'other three in line', 15)] }],
});

const apVC = defineProbe<{ s: [number, number, number, number]; phi: number }, V2>({
  id: 'jacobian.active-passive-split/draw-c-velocity', concept: 'jacobian.active-passive-split', pattern: 'place-vector', prompt: 'Draw joint C’s velocity.', difficulty: 3,
  generate: apGen,
  scene: ({ s, phi }) => {
    const m = fbAt(s, phi)!, vB = mulP(perpP(subP(m.B, m.A)), VBS);
    return scene2(FBV, grid(1), ...fbEls(m), ...fbLabels(m), ...motor(m.A), ...rateCurl(m.A, 1, 'accent', 'ω = 1', 0.6), arr(m.B, addP(m.B, vB), 'accent', 'v_B', 2.5),
      txt([5.4, 3.4], 'coupler BC rigid', 'given', 15));
  },
  widget: ({ s, phi }) => { const m = fbAt(s, phi)!; return { k: 'vector', from: m.C, start: clP(addP(m.C, mulP(unitP(subP(m.C, m.D)), 0.9))), snap: 0.1 }; },
  truth: ({ s, phi }) => { const m = fbAt(s, phi)!; return clP(addP(m.C, mulP(perpP(subP(m.C, m.D)), rockerRate(m) * VBS))); },
  tolerance: 0.3,
  reveal: ({ s, phi }) => { const m = fbAt(s, phi)!; return [truthArrow(m.C, addP(m.C, mulP(perpP(subP(m.C, m.D)), rockerRate(m) * VBS)), 'v_C')]; },
  hints: ({ s, phi }) => {
    const m = fbAt(s, phi)!, e = unitP(subP(m.C, m.B)), vB = mulP(perpP(subP(m.B, m.A)), VBS), pr = mulP(e, dotP(vB, e)), dc = unitP(perpP(subP(m.C, m.D)));
    return [
      [ring(m.D, 0.4), ring(m.C, 0.4)],
      [seg(addP(m.C, mulP(dc, -2.2)), addP(m.C, mulP(dc, 2.2)), 'hint', 1.5, true), note([5.4, 2.8], 'C circles D', 15)],
      [arr(m.B, addP(m.B, pr), 'hint'), arr(m.C, addP(m.C, pr), 'hint'), note([5.4, 2.2], 'equal along BC', 15)],
      [seg(addP(addP(m.C, pr), mulP(perpP(e), -2)), addP(addP(m.C, pr), mulP(perpP(e), 2)), 'hint', 1.5, true), note([5.4, 1.6], 'lines cross: tip', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { s, phi }) => { const m = fbAt(s, phi)!; return dst(p, addP(m.C, mulP(perpP(subP(m.B, m.A)), VBS))) < 0.3; }, hint: () => [note([5.4, 1.0], 'C is not B', 15)] },
  ],
});
P.push(apRate, apSafe, apVC);

// ═════════════ 17. four-bar: aligned passive joints ═════════════
const fsStart = (s: [number, number, number, number]) => { const ph = angOf(fbBCD(s).B); return [60, -60, 45, -45, 75, -75].map((o) => ph + o).find((p) => fbAt(s, p) !== null && Math.abs(Math.abs(p) - ph) > 30) ?? ph + 50; };
const fsDrag = defineProbe<{ s: [number, number, number, number] }, number>({
  id: 'jacobian.four-bar-singularity/crank-to-lock', concept: 'jacobian.four-bar-singularity', pattern: 'set-angle', prompt: 'Turn the crank until B, C, D align.', difficulty: 3,
  generate: (r) => ({ s: r.pick(FB_SETS) }),
  scene: ({ s }) => {
    const m = fbAt(s, fsStart(s))!;
    return scene2([-4.2, -2.4, 8.2, 4.0], ...fbEls(m, 'fixed', 0.45), circ(m.A, s[0], 'fixed', true), ...motor(m.A), txt(addP(m.D, [0.4, 0.4]), 'D', 'given', 15),
      txt([6.4, 3.4], `coupler ${n(s[1])}`, 'given', 15), txt([6.4, 2.8], `rocker ${n(s[2])}`, 'given', 15), txt([6.4, 2.2], `ground ${n(s[3])}`, 'given', 15));
  },
  widget: ({ s }) => ({ k: 'angle', center: [0, 0], radius: s[0], start: fsStart(s) * D }),
  truth: ({ s }) => angOf(fbBCD(s).B) * D,
  judge: (p, { s }) => { const t = angOf(fbBCD(s).B) * D, e = Math.min(angleDiff(p, t), angleDiff(p, -t)); return { ok: e <= 6 * D, err: e }; },
  reveal: ({ s }) => { const m = fbBCD(s); return [arm([m.A, m.B, m.C, m.D], 'truth', { opacity: 0.6, width: 10 }), seg(m.B, m.D, 'truth', 2, true), truthText([6.4, 1.2], 'locked', 18)]; },
  hints: ({ s }) => {
    const m = fbBCD(s);
    return [
      [ring(m.D, 0.4)],
      [note([6.4, 1.6], 'coupler, rocker straight', 14)],
      [circ(m.D, s[1] + s[2], 'hint', true), note(addP(m.D, [0, s[1] + s[2] + 0.3]), `B is ${n(s[1] + s[2])} from D`, 14)],
      [mark(m.B), mark([m.B[0], -m.B[1]])],
    ];
  },
  misconceptions: [{ test: (p) => angleDiff(p, 0) < 10 * D || angleDiff(p, PI) < 10 * D, hint: () => [note([6.4, 0.6], 'that lines up A, B', 15)] }],
});

const FS_OPT = ['still locks', 'moves freely', 'flips over'];
const fsSwap = defineProbe<{ s: [number, number, number, number]; kind: 'BCD' | 'ABC'; opts: number[]; answer: number }, number>({
  id: 'jacobian.four-bar-singularity/swap-input', concept: 'jacobian.four-bar-singularity', pattern: 'pick-picture', prompt: 'Locked for this motor. Swap motors: now?', difficulty: 2,
  generate: (r) => { const sh = shuffled(r, 1, [0, 2]); return { s: r.pick(FB_SETS), kind: r.pick(['BCD', 'ABC'] as const), opts: sh.options, answer: sh.answer }; },
  scene: ({ s, kind }) => {
    const m = kind === 'BCD' ? fbBCD(s) : fbABC(s), mo = kind === 'BCD' ? m.A : m.D, nw = kind === 'BCD' ? m.D : m.A;
    return scene2([-4.6, -1.6, 9.4, 3.6], ...fbEls(m), ...fbLabels(m), ...motor(mo, 'given'), circ(nw, 0.45, 'accent'), nudge(addP(mo, [0, -1.0]), addP(nw, [0, -1.0])),
      txt([7.6, 2.8], `motor ${kind === 'BCD' ? 'A' : 'D'}: locked`, 'given', 15), txt([7.6, 2.2], `new motor: ${kind === 'BCD' ? 'D' : 'A'}`, 'accent', 15));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => textCard(FS_OPT[o]!, 26)) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([7.6, 1.0], 'moves freely', 18)],
  hints: ({ s, kind }) => {
    const m = kind === 'BCD' ? fbBCD(s) : fbABC(s), pass = kind === 'BCD' ? [m.A, m.B, m.C] : [m.B, m.C, m.D];
    return [
      [...pass.map((p) => ring(p, 0.35))],
      [note([7.6, 1.6], 'new passive three', 15)],
      [seg(pass[0]!, pass[2]!, 'hint', 1.5, true), note([7.6, 1.0], 'now aligned?', 15)],
      [note([7.6, 0.4], 'lock needs a line', 15)],
    ];
  },
  misconceptions: [{ test: (p, { opts }) => opts[p] === 0, hint: () => [note([7.6, -0.2], 'depends on the input', 15)] }],
});

const fsPick = defineProbe<{ s: [number, number, number, number]; kinds: string[]; answer: number }, number>({
  id: 'jacobian.four-bar-singularity/locking-pose', concept: 'jacobian.four-bar-singularity', pattern: 'pick-picture', prompt: 'Motor at A: pick the pose that locks.', difficulty: 2,
  generate: (r) => {
    const s = r.pick(FB_SETS), sh = shuffled(r, 'BCD', ['ABC', 'g1', 'g2']);
    return { s, kinds: sh.options, answer: sh.answer };
  },
  scene: ({ s }) => { const m = fbAt(s, 70)!; return scene2([-6, -1.4, 9.5, 4.0], ...fbEls(m, 'fixed', 0.5), ...motor(m.A), ...fbLabels(m), txt([7.5, 3.2], 'motor: A', 'accent', 16), txt([7.5, 2.6], 'B, C, D passive', 'given', 15)); },
  widget: ({ s, kinds }) => {
    const bcd = fbBCD(s), ph = angOf(bcd.B);
    const pose = (k: string): FB => k === 'BCD' ? bcd : k === 'ABC' ? fbABC(s) : fbAt(s, k === 'g1' ? ph - 45 : ph + 40) ?? fbAt(s, 60)!;
    return { k: 'choice', options: kinds.map((k) => card([-2.0, -1.5, 6.0, 2.7], ...fbEls(pose(k)), ...motor([0, 0]))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ s }) => { const m = fbBCD(s); return [arm([m.A, m.B, m.C, m.D], 'truth', { opacity: 0.6, width: 10 }), seg(m.B, m.D, 'truth', 2, true)]; },
  hints: ({ s }) => {
    const m = fbAt(s, 70)!;
    return [
      [ring(m.B, 0.35), ring(m.C, 0.35), ring(m.D, 0.35)],
      [note([7.5, 1.8], 'passive: B, C, D', 15)],
      [note([7.5, 1.2], 'find them aligned', 14)],
      [note([7.5, 0.6], 'not A, B, C', 15)],
    ];
  },
  misconceptions: [{ test: (p, { kinds }) => kinds[p] === 'ABC', hint: () => [note([7.5, 0.0], 'that locks motor D', 15)] }],
});
P.push(fsDrag, fsSwap, fsPick);

// ═════════════ 18. uncertainty configuration ═════════════
type UM = 'bothUp' | 'opposite' | 'onlyB' | 'alongB' | 'alongC' | 'diag';
const UM_OK: Record<UM, boolean> = { bothUp: true, opposite: true, onlyB: true, alongB: false, alongC: false, diag: false };
const ucMech = (a: number, b: number, flip: boolean): FB => flip ? { A: [0, 0], B: [-a, 0], C: [b - a, 0], D: [b, 0] } : { A: [0, 0], B: [a, 0], C: [b + a, 0], D: [b, 0] };
const ucLine = (m: FB, dy = 0.55): El2[] => [ground(m.A), ground(m.D), arm([m.A, m.B, m.C, m.D], 'given', { width: 9 }), ...[m.A, m.B, m.C, m.D].map((p, i) => txt(addP(p, [i === 1 || i === 2 ? 0.3 : 0, dy]), jName[i]!, 'given', 15))];
const ucVel = (m: FB, k: UM): El2[] => {
  const up: V2 = [0, 1], al: V2 = [1, 0];
  const vb: V2 = k === 'alongB' ? al : k === 'diag' ? [0.7, 0.7] : up, vc: V2 = k === 'bothUp' ? up : k === 'opposite' ? [0, -1] : k === 'onlyB' ? [0, 0] : k === 'alongC' ? al : up;
  return [arr(m.B, addP(m.B, mulP(vb, 1.1)), 'accent', undefined, 3.5), ...(lenP(vc) > 0 ? [arr(m.C, addP(m.C, mulP(vc, 1.1)), 'accent', undefined, 3.5)] : [txt(addP(m.C, [0.9, 0.5]), 'v = 0', 'accent', 15)])];
};
const ucPick = defineProbe<{ a: number; b: number; flip: boolean; cand: UM[] }, number[]>({
  id: 'jacobian.uncertainty-configuration/allowed-motions', concept: 'jacobian.uncertainty-configuration', pattern: 'pick-picture', prompt: 'All hinges in line: pick every allowed motion.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const cand = r.shuffle<UM>(['bothUp', 'opposite', 'onlyB', 'alongB', 'alongC', 'diag']).slice(0, 4);
      if (cand.some((c) => UM_OK[c]) && cand.some((c) => !UM_OK[c])) return { a: r.pick([1, 1.5]), b: r.pick([3, 3.5]), flip: r() < 0.5, cand };
    }
  },
  scene: ({ a, b, flip }) => scene2([-5.5, -1.8, 8.5, 2.6], ...ucLine(ucMech(a, b, flip)), txt([-3.5, 2.0], `crank = rocker = ${n(a)}`, 'given', 14), txt([6.5, 2.0], `coupler = ground = ${n(b)}`, 'given', 14)),
  widget: ({ a, b, flip, cand }) => { const m = ucMech(a, b, flip); return { k: 'pick', options: cand.map((c) => card([Math.min(-a, 0) - 1.4, -1.6, b + a + 1.4, 1.8], ...ucLine(m, -0.7), ...ucVel(m, c))) }; },
  truth: ({ cand }) => cand.map((c, k) => (UM_OK[c] ? k : -1)).filter((k) => k >= 0),
  reveal: ({ a, b, flip }) => { const m = ucMech(a, b, flip); return [arr(m.B, addP(m.B, [0, 1]), 'truth', 'any ⟂', 3), arr(m.C, addP(m.C, [0, -0.7]), 'truth', 'any ⟂', 3)]; },
  hints: ({ a, b, flip }) => {
    const m = ucMech(a, b, flip);
    return [
      [ring(m.B, 0.4), ring(m.C, 0.4)],
      [nudge(addP(m.B, [0, -1.4]), addP(m.B, [0, -0.5]), 'B ⟂ AB'), nudge(addP(m.C, [0, -1.4]), addP(m.C, [0, -0.5]), 'C ⟂ DC')],
      [note([1.5, 2.0], 'coupler: no stretch', 15)],
      [note([1.5, -1.4], 'both ⟂: any size', 14)],
    ];
  },
  misconceptions: [{ test: (p, { cand }) => p.some((k) => !UM_OK[cand[k]!]), hint: () => [note([1.5, -1.4], 'along the line? no', 15)] }],
});

const ucCount = defineProbe<{ a: number; b: number; line: boolean; phi: number }, number>({
  id: 'jacobian.uncertainty-configuration/count-motions', concept: 'jacobian.uncertainty-configuration', pattern: 'count', prompt: 'How many independent motions at this instant?', difficulty: 2,
  generate: (r) => ({ a: r.pick([1, 1.5]), b: r.pick([3, 3.5]), line: r() < 0.55, phi: r.pick([50, 70, 110]) }),
  scene: ({ a, b, line, phi }) => {
    const m: FB = line ? ucMech(a, b, false) : { A: [0, 0], B: mulP(u(phi), a), C: addP([b, 0], mulP(u(phi), a)), D: [b, 0] };
    return scene2([-3.5, -1.6, 8.0, 2.8], ...(line ? ucLine(m) : [...fbEls(m), ...fbLabels(m)]), txt([6.4, 2.3], 'four-bar', 'given', 16), txt([6.4, 1.7], line ? 'all in line' : 'usual pose', 'given', 15));
  },
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ line }) => (line ? 2 : 1),
  reveal: ({ line }) => [truthText([6.4, 0.8], line ? '2: B, C free' : '1: crank sets all', 16)],
  hints: ({ a, b, line, phi }) => {
    const m: FB = line ? ucMech(a, b, false) : { A: [0, 0], B: mulP(u(phi), a), C: addP([b, 0], mulP(u(phi), a)), D: [b, 0] };
    return [
      [ring(m.B, 0.4), ring(m.C, 0.4)],
      [note([6.4, 1.1], 'pick v_B first', 15)],
      [note([6.4, 0.5], 'is v_C then fixed?', 15)],
      [line ? note([6.4, -0.1], 'BC ⟂ both arrows', 15) : note([6.4, -0.1], 'BC fixes v_C', 15), seg(m.B, m.C, 'hint', 3)],
    ];
  },
  misconceptions: [{ test: (p, { line }) => !line && p === 2, hint: () => [note([6.4, -0.7], 'loop ties C to B', 15)] }, { test: (p, { line }) => line && p === 1, hint: () => [note([6.4, -0.7], 'BC cannot tie them', 15)] }],
});

const ucOk = (L: number[]) => { const [a, b, c, d] = L as [number, number, number, number]; return [a, -a].some((B) => [d + c, d - c].some((C) => Math.abs(Math.abs(C - B) - b) < 1e-9)); };
const lenCard = (L: number[]): Scene2 => card([-0.6, -2.4, 6.4, 2.4], ...L.flatMap((l, i): El2[] => [seg([0.5, 1.6 - i * 1.05], [0.5 + l, 1.6 - i * 1.05], 'accent', 6), txt([0.05, 1.6 - i * 1.05], 'abcd'[i]!, 'given', 16), txt([0.9 + l, 1.6 - i * 1.05], n(l), 'given', 16)]));
const ucLen = defineProbe<{ sets: number[][] }, number[]>({
  id: 'jacobian.uncertainty-configuration/possible-lengths', concept: 'jacobian.uncertainty-configuration', pattern: 'pick-picture', prompt: 'Pick lengths letting all four hinges align.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const good: number[][] = [], bad: number[][] = [];
      for (let t = 0; t < 60; t++) {
        const L = [r.int(1, 4), r.int(1, 5), r.int(1, 4), r.int(2, 5)];
        if (L.every((x) => x === L[0])) continue;
        (ucOk(L) ? good : bad).push(L);
      }
      const k = r.int(1, 2);
      if (good.length >= k && bad.length >= 4 - k) return { sets: r.shuffle([...good.slice(0, k), ...bad.slice(0, 4 - k)]) };
    }
  },
  scene: () => scene2([-6.5, -1.6, 7.5, 3.0], ground([0, 0]), ground([3, 0]), arm([[0, 0], [1, 0], [4, 0], [3, 0]], 'given', { width: 9 }),
    txt([0, 0.55], 'A', 'given', 15), txt([1, 0.55], 'B', 'given', 15), txt([4, 0.55], 'C', 'given', 15), txt([3, 0.55], 'D', 'given', 15),
    txt([-4, 2.4], 'a: AB, b: BC', 'given', 15), txt([-4, 1.8], 'c: CD, d: AD', 'given', 15), txt([5.8, 2.4], 'one example', 'fixed', 14)),
  widget: ({ sets }) => ({ k: 'pick', options: sets.map(lenCard) }),
  truth: ({ sets }) => sets.map((L, k) => (ucOk(L) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([1.5, -1.2], 'b = |±a − d ∓ c|', 18)],
  hints: () => [
    [ring([0, 0], 0.4), ring([3, 0], 0.4)],
    [note([5.8, 1.8], 'B at ±a', 15), note([5.8, 1.2], 'C at d ± c', 15)],
    [note([5.8, 0.6], 'then |C − B| = b?', 15)],
    [note([1.5, -1.2], 'try every sign', 15)],
  ],
  misconceptions: [{ test: (p, { sets }) => p.some((k) => !ucOk(sets[k]!)), hint: () => [note([1.5, -1.2], 'check each sign mix', 15)] }],
});
P.push(ucPick, ucCount, ucLen);
