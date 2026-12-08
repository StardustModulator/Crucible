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
import { svd, det, angleDiff, cross, norm, twoLinkIK } from '@crucible/math';
import { judgeSketch, peakX } from '@crucible/engine';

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
/** Elbow angles for the freest-pose cards; the key is the card whose slowest tip speed (σ_min) is largest. */
const FP_T = [0, 15, 25, 60, 90, 120, 135, 160, -170];
const FP_C: [V2, V2] = [[1.8, 1.0], [6.4, 1.0]];
const FP_K = 0.35; // hint ellipses drawn smaller than VS so the long ones fit
const fpS = (L: readonly number[], q1: number, t2: number) => sv2(jac2(L, [q1, t2]));
/** The two best cards by σ_min: [best, runner-up]. */
const fpTop = ({ L, q1, t2s }: { L: number[]; q1: number; t2s: number[] }) =>
  t2s.map((t, k) => [fpS(L, q1, t).smin, k] as const).sort((a, b) => b[0] - a[0]).slice(0, 2).map(([, k]) => k);
const LETTER = 'ABCD';
/** Hint ellipse of card k at centre c, with its short semi-axis when `axis`. */
const fpEll = (L: number[], q1: number, t2: number, c: V2, label: string, axis: boolean): El2[] => {
  const s = fpS(L, q1, t2), J = jac2(L, [q1, t2]), d = mulP(u(s.aMin), s.smin * FP_K);
  return [ellEl(ellJ(c, J, FP_K), 'hint', false, 2.5, true), txt(addP(c, [-1.75, 0]), label, 'hint', 18),
    ...(axis ? [seg(c, addP(c, d), 'hint', 3.5), note([c[0], -1.15], `σ_min = ${n(s.smin, 1)}`, 15)] : [])];
};
const manPick = defineProbe<{ L: number[]; q1: number; t2s: number[]; answer: number }, number>({
  id: 'jacobian.manipulability/freest-pose', concept: 'jacobian.manipulability', pattern: 'pick-picture', prompt: 'Which pose moves easiest in every direction?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const L = r.pick(MAN_L), q1 = r.pick([10, 20, 30]), t2s = r.shuffle([...FP_T]).slice(0, 4);
      const sm = t2s.map((t) => fpS(L, q1, t).smin), best = Math.max(...sm), next = [...sm].sort((a, b) => b - a)[1]!;
      if (best >= 1.15 * next || k > 300) return { L, q1, t2s, answer: sm.indexOf(best) };
    }
  },
  scene: ({ L }) => scene2(VMAIN, grid(1), txt([-3, 2.6], 'four poses', 'given', 20),
    txt([-3, 1.9], `links ${n(L[0]!)} and ${n(L[1]!)}`, 'given', 15), txt([-3, 1.3], 'unit joint speeds', 'given', 15),
    txt([-3, 0.4], 'score: slowest way', 'accent', 16)),
  widget: ({ L, q1, t2s }) => ({ k: 'choice', options: t2s.map((t2) => card(VCARD, grid(1), arm(fk(L, [q1, t2]).pts), txt([-1.1, 2.2], `θ₂ = ${dg(t2)}`, 'accent', 20))) }),
  truth: ({ answer }) => answer,
  reveal: ({ L, q1, t2s, answer }) => {
    const t2 = t2s[answer]!, { pts, tip } = fk(L, [q1, t2]), s = fpS(L, q1, t2);
    return [arm(pts, 'truth', { opacity: 0.6 }), ellEl(ellJ(tip, jac2(L, [q1, t2])), 'truth'),
      truthArrow(tip, addP(tip, mulP(u(s.aMin), s.smin * VS)), 'σ_min'), truthText([-3, -0.6], `${LETTER[answer]}: θ₂ = ${dg(t2)}`, 18)];
  },
  hints: (i) => {
    const [b0, b1] = fpTop(i), ks = [b0!, b1!].sort((a, b) => a - b);
    return [
      [box([-3, 0.4], 3.4, 0.6), note([-3, -0.3], 'shortest reach counts', 14)],
      [note([4.1, 3.05], 'straight: stuck', 15), note([4.1, 2.6], 'folded flat: stuck', 15)],
      ks.flatMap((k, j) => fpEll(i.L, i.q1, i.t2s[k]!, FP_C[j]!, LETTER[k]!, false)),
      ks.flatMap((k, j) => fpEll(i.L, i.q1, i.t2s[k]!, FP_C[j]!, LETTER[k]!, true)),
    ];
  },
  misconceptions: [
    { test: (p, { t2s }) => Math.abs(t2s[p]!) < 1, hint: () => [note([-3, -1.0], 'straight is singular', 15)] },
    { test: (p, { t2s }) => Math.abs(t2s[p]!) >= 170, hint: () => [note([-3, -1.0], 'folded: singular', 15)] },
    { test: (p, { t2s }) => Math.abs(t2s[p]!) >= 140 && Math.abs(t2s[p]!) < 170, hint: () => [note([-3, -1.0], 'one way is slow', 15)] },
    { test: (p, { t2s, answer }) => p !== answer && Math.abs(t2s[p]!) >= 60 && Math.abs(t2s[p]!) <= 135, hint: () => [note([-3, -1.0], 'compare short axes', 15)] },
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
    return scene2(VA, grid(1), arm([[0, 0], e]), circ(e, L[1]!, 'fixed', true), txt([-2.4, 3.0], 'µ = √det(JJᵀ)', 'given', 22), txt([-2.4, 2.3], 'forearm: drag', 'accent', 15),
      txt([-2.4, -1.6], 'dashed: unit rates', 'given', 14));
  },
  widget: ({ L, q1, start }) => ({ k: 'angle', center: mulP(u(q1), L[0]!), radius: L[1]!, start: start * D }),
  live: ({ L, q1 }, p) => {
    const q = [q1, p / D - q1], tip = fk(L, q).tip;
    return [ellEl(ellJ(tip, jac2(L, q)), 'accent', false, 2, true)];
  },
  truth: ({ q1 }) => q1 * D,
  judge: (p, { q1 }) => { const e = Math.min(angleDiff(p, q1 * D), angleDiff(p, (q1 + 180) * D)); return { ok: e <= 8 * D, err: e }; },
  reveal: ({ L, q1 }) => { const e = mulP(u(q1), L[0]!); return [seg(e, addP(e, mulP(u(q1), L[1]!)), 'truth', 5), seg(e, addP(e, mulP(u(q1 + 180), L[1]!)), 'truth', 3, true), truthText([-2.4, -1.2], 'straight or folded', 16)]; },
  hints: ({ L, q1 }) => {
    const e = mulP(u(q1), L[0]!);
    return [
      [ring(e, 0.5), note([-2.4, 1.6], 'only θ₂ matters', 15)],
      [note([-2.4, 1.0], 'µ = l₁l₂|sin θ₂|', 16)],
      [note([-2.4, 0.4], 'ellipse → segment', 15), seg([0, 0], addP(e, mulP(u(q1), 1.6)), 'hint', 1.5, true), note(addP(e, mulP(u(q1), 2.0)), 'link 1 line', 14)],
      [nudge(addP(e, mulP(u(q1 + 60), 1.2)), addP(e, mulP(u(q1 + 20), 1.3)), 'line up')],
    ];
  },
  misconceptions: [
    { test: (p, { q1 }) => angleDiff(p, (q1 + 90) * D) < 15 * D || angleDiff(p, (q1 - 90) * D) < 15 * D, hint: () => [note([-2.4, -0.2], '90° is the best', 15)] },
  ],
});

/** Reach (global) vs local freedom: two arms, a star at the same distance R from each base. */
const RL_L = [[2, 1], [1.5, 1.5], [2, 1.5], [1.2, 1.2], [2.2, 0.8], [1.6, 1], [1.8, 1.4], [1, 0.8]];
const RL_T = [15, 25, 155, 165, 70, 90, 110, 60, 120];
const RL_BASE: [V2, V2] = [[-4.4, 0], [4.4, 0]];
const RL_DIR = [100, 80];
const RL_V: [number, number, number, number] = [-8.6, -1.6, 8.6, 4.8];
const rlMu = (L: readonly number[], t2: number) => L[0]! * L[1]! * Math.abs(Math.sin(t2 * D));
const rlReach = (L: readonly number[], R: number) => R >= Math.abs(L[0]! - L[1]!) && R <= L[0]! + L[1]!;
const RL_CARDS = ['arm 1 reaches ★', 'arm 2 reaches ★', 'arm 1 freer', 'arm 2 freer'];
const rlTruth = ({ Ls, t2s, R }: { Ls: number[][]; t2s: number[]; R: number }) => {
  const out: number[] = [];
  Ls.forEach((L, k) => { if (rlReach(L, R)) out.push(k); });
  out.push(rlMu(Ls[0]!, t2s[0]!) > rlMu(Ls[1]!, t2s[1]!) ? 2 : 3);
  return out;
};
const manReach = defineProbe<{ Ls: number[][]; t2s: number[]; q1s: number[]; R: number }, number[]>({
  id: 'jacobian.manipulability/reach-or-local', concept: 'jacobian.manipulability', pattern: 'pick-picture', prompt: 'Pick every true statement.', difficulty: 3,
  generate: (r) => {
    const differ = r.uniform(0, 1) < 0.65;
    for (let k = 0; ; k++) {
      const [i, j] = r.shuffle(RL_L.map((_, q) => q)).slice(0, 2) as [number, number];
      const Ls = [RL_L[i]!, RL_L[j]!], t2s = [r.sign() * r.pick(RL_T), r.sign() * r.pick(RL_T)], q1s = [r.pick([20, 35, 50]), r.pick([130, 145, 160])];
      const R = Number(r.uniform(0.6, 3.6).toFixed(1));
      const m = [rlMu(Ls[0]!, t2s[0]!), rlMu(Ls[1]!, t2s[1]!)], reach = Ls.map((L) => rlReach(L, R));
      const margin = Ls.every((L) => Math.abs(R - (L[0]! + L[1]!)) >= 0.3 && Math.abs(R - Math.abs(L[0]! - L[1]!)) >= 0.3);
      const ratio = Math.max(...m) / Math.max(Math.min(...m), 1e-9), freer = m[0]! > m[1]! ? 0 : 1;
      const split = reach[1 - freer]! && !reach[freer]!;
      const pts = Ls.flatMap((L, a) => fk(L, [q1s[a]!, t2s[a]!], RL_BASE[a]).pts);
      const ok = margin && ratio >= 1.5 && reach.some(Boolean) && (differ ? split : true) && pts.every((q) => inView(q, RL_V, 0.2));
      if (ok || k > 400) return { Ls, t2s, q1s, R };
    }
  },
  scene: ({ Ls, t2s, q1s, R }) => scene2(RL_V, grid(1),
    ...Ls.flatMap((L, a) => {
      const b = RL_BASE[a]!, { pts } = fk(L, [q1s[a]!, t2s[a]!], b), st = addP(b, mulP(u(RL_DIR[a]!), R));
      return [arm(pts), txt(addP(b, [0, -0.9]), `arm ${a + 1}`, 'given', 16),
        ...[0, 1].map((j) => txt(addP(lerpP(pts[j]!, pts[j + 1]!, 0.5), mulP(unitP(perpP(subP(pts[j + 1]!, pts[j]!))), j === 0 ? -0.4 : 0.4)), `${n(L[j]!)}`, 'given', 14)),
        seg(b, st, 'fixed', 1.2, true), pt(st, 'accent', '★', 7)];
    }),
    txt([0, 4.3], `★ at ${n(R)}`, 'given', 16), txt([0, 3.6], 'same distance', 'fixed', 13)),
  widget: () => ({ k: 'pick', options: RL_CARDS.map((c) => textCard(c, 26)) }),
  truth: (i) => rlTruth(i),
  reveal: ({ Ls, t2s, q1s, R }) => Ls.flatMap((L, a) => {
    const b = RL_BASE[a]!, { pts } = fk(L, [q1s[a]!, t2s[a]!], b), ok = rlReach(L, R);
    return [circ(b, L[0]! + L[1]!, 'truth', true), circ(b, Math.abs(L[0]! - L[1]!), 'truth', true),
      ellEl(ellJ(pts[2]!, jac2(L, [q1s[a]!, t2s[a]!])), 'truth', false, 2),
      truthText(addP(b, [0, -1.35]), `${ok ? 'reaches' : 'misses'}, µ ${n(rlMu(L, t2s[a]!), 1)}`, 14)];
  }),
  hints: ({ Ls, t2s, q1s, R }) => {
    const P2 = Ls.map((L, a) => fk(L, [q1s[a]!, t2s[a]!], RL_BASE[a]).pts);
    return [
      [...RL_BASE.map((b, a) => ring(addP(b, mulP(u(RL_DIR[a]!), R)), 0.35)), note([0, 2.9], 'two questions', 15)],
      [...Ls.flatMap((L, a) => [circ(RL_BASE[a]!, L[0]! + L[1]!, 'hint', true), circ(RL_BASE[a]!, Math.abs(L[0]! - L[1]!), 'hint', true)]), note([0, 2.3], 'reach: inside ring', 14)],
      [...P2.map((q) => ring(q[1]!, 0.4)), note([0, 1.7], 'freer: bigger µ', 14)],
      [...Ls.map((L, a) => note(addP(P2[a]![1]!, [0, 0.65]), `θ₂ = ${dg(t2s[a]!)}`, 13)), note([0, 1.1], 'µ = l₁l₂|sin θ₂|', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const f = rlTruth(i).includes(2) ? 0 : 1; return p.includes(f) && !rlReach(i.Ls[f]!, i.R); }, hint: () => [note([0, 0.5], 'free ≠ reaches far', 14)] },
    { test: (p, i) => { const f = rlTruth(i).includes(2) ? 0 : 1; return p.includes(3 - f) && rlReach(i.Ls[1 - f]!, i.R); }, hint: () => [note([0, 0.5], 'reach ≠ freedom here', 14)] },
  ],
});
P.push(manPick, manSketch, manZero, manReach);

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
    const { pts, tip } = fk(L, q), c = cols(pts), J = jac2(L, q), s = sv2(J);
    const samp = Array.from({ length: 8 }, (_, i) => addP(tip, mulP(applyJ(J, u(i * 45)), VS)));
    const d = mulP(u(s.aMin), Math.max(s.smin * VS, 1));
    return [
      [ring(tip, 0.35)],
      [...c.map((ci) => arr(tip, addP(tip, mulP(ci, VS)), 'hint')), ...c.map((ci) => ring(addP(tip, mulP(ci, VS)), 0.25)), note([-2.6, 1.8], 'which way short?', 15)],
      [hdots(samp, 'hint', 5), note([-2.6, 1.2], 'dots: unit rates', 15)],
      [ellEl(ellJ(tip, J), 'hint', false, 2, true), seg(subP(tip, d), addP(tip, d), 'hint', 3, true), note([-2.6, 0.6], 'shortest reach', 15)],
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
const MS_W = { k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 2.2 } as const;
const msTruth = (L: number[]) => samples((x) => armSv(L, x * XU).smin, 0, 6, 25);
const msSketch = defineProbe<{ L: number[] }, number[]>({
  id: 'jacobian.min-singular-value/mu1-vs-elbow', concept: 'jacobian.min-singular-value', pattern: 'sketch-curve', prompt: 'Sketch µ₁ as the elbow opens.', difficulty: 3,
  generate: (r) => ({ L: r.pick(SIG_L) }),
  scene: ({ L }) => scene2(ELV(2.4), ...elbowPlot(2.4, 'µ₁', [[0.5, '0.5'], [1, '1'], [1.5, '1.5'], [2, '2']]),
    txt([4.6, 2.25], 'µ₁ = σ_min(J)', 'given', 20), txt([4.6, 1.9], `links ${n(L[0]!)}, ${n(L[1]!)}`, 'given', 15),
    elbowIcon(0.45, -0.55, 0.2), elbowIcon(3, -0.55, 0.2), elbowIcon(5.7, -0.55, 0.2)),
  widget: () => MS_W,
  truth: ({ L }) => msTruth(L),
  judge: (p, { L }) => judgeSketch(MS_W, p, msTruth(L), { peak: 0.5 }),
  reveal: ({ L }) => [{ k: 'curve', f: (x) => armSv(L, x * XU).smin, from: 0, to: 6, role: 'truth', width: 3 }],
  hints: ({ L }) => {
    const t = msTruth(L), m = Math.max(...t), x90 = armSv(L, 90).smin, xPeak = peakX(MS_W, t);
    return [
      [ring([0, 0], 0.25), ring([6, 0], 0.25)],
      [note([3, Math.min(m + 0.35, 2.2)], 'zero at ends', 15)],
      [seg([0, m], [6, m], 'hint', 1.5, true), note([6.6, m], 'peak', 14), pt([3, x90], 'hint', `90°: ${n(x90, 1)}`, 6)],
      [pt([xPeak, m], 'hint', `${n(xPeak * XU)}°`, 6)],
    ];
  },
  misconceptions: [
    { test: (p) => p[0]! > 0.4 || p[p.length - 1]! > 0.4, hint: () => [note([3, 0.3], 'singular ends: µ₁ = 0', 15)] },
    { test: (p) => Math.abs(peakX(MS_W, p) - 3) <= 1 / 3, hint: () => [note([3, 0.3], 'peak is past 90°', 15)] },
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
      [note([5.3, 0.2], B / A < 0.49 ? 'under ½' : B / A > 0.51 ? 'over ½' : 'exactly ½', 15)],
      [ellEl(ellAB([0, 0], B * k, B * k), 'hint', false, 2, true), note([5.3, -0.5], `${B} out of ${A}`, 15),
        ...Array.from({ length: A }, (_, j) => poly([[-3 + j * k * 2, -2.95], [-3 + (j + 1) * k * 2, -2.95], [-3 + (j + 1) * k * 2, -2.45], [-3 + j * k * 2, -2.45]], 'hint', j < B, 1.5))],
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
  reveal: ({ L, q1, t2s, answer }) => { const B = fk(L, [q1, t2s[answer]!]); return [arm(B.pts, 'truth', { opacity: 0.5 }), ellEl(ellJ(B.tip, jac2(L, [q1, t2s[answer]!])), 'truth')]; },
  hints: ({ L, q1, t2s }) => {
    const st = fk(L, [20, 0]);
    const best = t2s.map((t, k) => [armSv(L, t).mu2, k] as const).sort((a, b) => b[0] - a[0]).slice(0, 2).map((x) => x[1]);
    return [
      [ring(st.pts[1]!, 0.5), note([5.5, 2.8], 'elbow angle decides', 15)],
      [note([5.5, 2.2], 'roundest ellipse wins', 15), ellEl(ellJ(st.tip, jac2(L, [20, 0])), 'hint', false, 3), note(addP(st.tip, [0.6, -0.7]), 'straight: µ₂ = 0', 14)],
      best.flatMap((k) => { const g = fk(L, [q1, t2s[k]!]); return [arm(g.pts, 'hint', { opacity: 0.3 }), ellEl(ellJ(g.tip, jac2(L, [q1, t2s[k]!])), 'hint', false, 2, true), note(addP(g.tip, [0.35, 0.35]), dg(t2s[k]!), 13)]; }),
      [note([5.5, 1.6], 'roundest near 135°', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { t2s }) => Math.abs(t2s[p]!) <= 20, hint: () => [note([5.5, 1.0], 'near straight: flat', 15)] },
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
  id: 'jacobian.det-measure/axes-product', concept: 'jacobian.det-measure', pattern: 'set-value', prompt: 'Set |det J| for this ellipse.', difficulty: 1,
  generate: (r) => ({ A: r.pick([2, 3, 4, 5]), B: r.pick([0.5, 1, 1.5]), phi: r.pick([0, 15, -15, 30]) }),
  scene: ({ A, B, phi }) => {
    const k = 3 / A;
    return scene2([-5.6, -3.2, 7.4, 3.2], ellEl(ellAB([0, 0], A * k, Math.max(B * k, 0.25), phi), 'accent', true, 3),
      arr([0, 0], mulP(u(phi), A * k), 'given', `σ₁ = ${n(A)}`, 2), arr([0, 0], mulP(u(phi + 90), Math.max(B * k, 0.25)), 'given', `σ₂ = ${n(B)}`, 2),
      txt([5.3, 2.4], 'µ₃ = det J', 'given', 22), txt([5.3, 1.6], 'square J', 'fixed', 15),
      circ([0, 0], k, 'fixed', true), txt([5.3, 1.0], 'dashed: area π', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 10, display: 'slider' }),
  truth: ({ A, B }) => cl(A * B),
  reveal: ({ A, B }) => [truthText([5.3, -1.6], `|det J| = σ₁σ₂ = ${n(A * B)}`, 20)],
  hints: ({ A, B, phi }) => {
    const k = 3 / A;
    return [
      [ring(mulP(u(phi), A * k), 0.4), ring(mulP(u(phi + 90), Math.max(B * k, 0.25)), 0.4)],
      [ellEl(ellAB([0, 0], A * k, k), 'hint', true, 2), note([5.3, 0.3], `area × ${n(A)}`, 15)],
      [ellEl(ellAB([0, 0], A * k, Math.max(B * k, 0.25)), 'hint', true, 2), note([5.3, -0.4], `then × ${n(B)}`, 15)],
      [ellEl(ellAB([0, 0], A * k, Math.max(B * k, 0.25)), 'hint', false, 2, true), ...(phi ? [{ k: 'arc', c: [0, 0], r: A * k + 0.3, a0: 0, a1: phi * DEG, role: 'hint', width: 2.5 } as El2] : []),
        note([5.3, -1.0], 'turning keeps area', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { A, B }) => Math.abs(p - (A + B)) < 0.01 && A * B !== A + B, hint: () => [note([5.3, -2.4], 'product, not sum', 15)] },
    { test: (p, { A, B }) => Math.abs(p - A / B) < 0.01 && B !== 1, hint: () => [note([5.3, -2.4], 'product, not ratio', 15)] },
  ],
});

const DM_RIGHT: [number, number][] = [[1.6, 0.75], [1.4, 0.8], [1.25, 0.9]]; // bigger det, flatter
const DM_WRONG: [number, number][] = [[1.1, 1.5], [1.2, 0.5], [0.8, 1.0], [1.9, 0.5], [1.3, 0.6]];
const dmMu = (a: number, b: number) => Math.min(a, b) / Math.max(a, b);
const dmPick = defineProbe<{ A0: number; B0: number; cards: [number, number][]; answer: number }, number>({
  id: 'jacobian.det-measure/bigger-but-flatter', concept: 'jacobian.det-measure', pattern: 'pick-picture', prompt: 'Pick: bigger det J, but less round.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const [A0, B0] = r.pick([[2, 1], [2.5, 1], [2, 1.2], [2.5, 1.5]] as const);
      const tr = r.pick(DM_RIGHT), tw = r.shuffle([...DM_WRONG]).slice(0, 3);
      const sh = shuffled(r, tr, tw);
      const cards = sh.options.map(([a, b]) => [cl(A0 * a), cl(B0 * b)] as [number, number]);
      const d0 = A0 * B0, m0 = dmMu(A0, B0);
      const good = cards.filter(([a, b]) => a * b > d0 && dmMu(a, b) < m0).length === 1
        && cards.every(([a, b]) => Math.abs((a * b) / d0 - 1) >= 0.05 && Math.abs(dmMu(a, b) / m0 - 1) >= 0.05);
      if (good || k > 100) return { A0, B0, cards, answer: sh.answer };
    }
  },
  scene: ({ A0, B0 }) => scene2([-7, -1.9, 7, 3.1], ellEl(ellAB([-3, 0.6], A0, B0), 'given', true, 3), txt([-3, 0.6], `${n(A0)} × ${n(B0)}`, 'given', 18),
    txt([3.6, 2.2], 'reference', 'given', 18), txt([3.6, 1.4], `det = ${n(A0 * B0)}`, 'given', 18), txt([3.6, 0.6], `µ₂ = ${n(B0 / A0)}`, 'given', 18)),
  widget: ({ A0, B0, cards }) => {
    const m = Math.max(A0 * 1.9, B0 * 1.5 * 1.7) + 0.3;
    return { k: 'choice', options: cards.map(([a, b]) => card([-m * 1.1, -m * 0.6, m * 1.1, m * 0.6], ellEl(ellAB([0, 0], a, b), 'accent', true, 3), txt([0, 0], `${n(a)} × ${n(b)}`, 'given', 18))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ cards, answer }) => { const [a, b] = cards[answer]!; return [truthText([3.6, -0.4], `det ${n(a * b)}, µ₂ ${n(dmMu(a, b))}`, 18)]; },
  hints: ({ A0, B0 }) => [
    [box([3.6, 1.0], 3.2, 1.6)],
    [note([3.6, -0.3], 'det: multiply', 15)],
    [note([3.6, -0.9], 'roundness: small / big', 15)],
    [note([3.6, -1.5], `need > ${n(A0 * B0)}, < ${n(B0 / A0)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { A0, B0, cards }) => dmMu(...cards[p]!) >= dmMu(A0, B0), hint: () => [note([-3, 2.6], 'that one is rounder', 15)] },
    { test: (p, { A0, B0, cards }) => cards[p]![0] * cards[p]![1] < A0 * B0, hint: () => [note([-3, 2.6], 'det got smaller', 15)] },
  ],
});

/** A small elbow icon: link 1 flat to the joint at (x, y), forearm turned by deg (counter-clockwise > 0). */
const elbowBent = (x: number, y: number, deg: number, s = 0.4): El2 => ({ k: 'polyline', pts: [[x - s * 1.2, y], [x, y], addP([x, y], mulP(u(deg), s))], role: 'hint', width: 2.5 });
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
      [elbowBent(2.0, m + 0.45, 60), note([3.1, m + 0.45], 'θ₂ > 0: +', 15), elbowBent(-4.0, -m - 0.45, -60), note([-3, -m - 0.45], 'θ₂ < 0: −', 15)],
      [seg([0.2, m], [6, m], 'hint', 1.5, true), seg([-6, -m], [-0.65, -m], 'hint', 1.5, true)],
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
    return scene2([-5, -3.4, 7, 3.6], grid(1), arm([[0, 0], e]), circ(e, k, 'fixed', true), txt([-3, 2.9], `l₁ = ${n(k * Math.SQRT2)}`, 'given', 18),
      txt([-3, 2.3], `l₂ = ${n(k)}`, 'given', 18), txt([-3, 1.6], 'forearm: drag', 'accent', 15), txt([-3, -2.9], 'dashed: unit rates', 'given', 14));
  },
  widget: ({ k, q1, start }) => ({ k: 'angle', center: mulP(u(q1), k * Math.SQRT2), radius: k, start: (q1 + start) * D }),
  live: ({ k, q1 }, p) => {
    const L = [k * Math.SQRT2, k], q = [q1, wrapD(p / D - q1)], tip = fk(L, q).tip;
    return [ellEl(ellJ(tip, jac2(L, q)), 'accent', false, 2, true)];
  },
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
/** Roundest ellipse a two-link arm can make: the elbow angle (deg) with the largest µ₂. */
function isoBest(L: readonly number[]) {
  let best = { t2: 90, mu2: -1 };
  for (let t = 1; t < 180; t++) { const m = armSv(L, t).mu2; if (m > best.mu2) best = { t2: t, mu2: m }; }
  return best;
}
const IR_V: [number, number, number, number] = [-4.6, -2.6, 6.4, 4.4];
const isoRatio = defineProbe<{ l2: number; q1: number; start: number }, number>({
  id: 'jacobian.isotropic-point/link-ratio', concept: 'jacobian.isotropic-point', pattern: 'set-value', prompt: 'Set l₁ so a round ellipse exists.', difficulty: 3,
  generate: (r) => {
    const l2 = r.pick([1, 1.2, 1.4]), q1 = r.pick([0, 15, 30]);
    return { l2, q1, start: Number((Math.round(l2 * r.pick([0.7, 1, 2.1, 2.5]) * 20) / 20).toFixed(2)) };
  },
  scene: ({ l2 }) => scene2(IR_V, grid(1), txt([-2.6, 3.8], `l₂ = ${n(l2)}`, 'given', 18), txt([-2.6, 3.2], 'l₁: slider', 'accent', 15),
    txt([-2.6, 2.6], 'best elbow shown', 'given', 14), txt([-2.6, -2.2], 'dashed: unit rates', 'given', 14)),
  widget: ({ start }) => ({ k: 'value', min: 0.5, max: 3.5, step: 0.05, start, display: 'slider' }),
  live: ({ l2, q1 }, p) => {
    const L = [p, l2], b = isoBest(L), { pts, tip } = fk(L, [q1, b.t2]);
    return [arm(pts, 'accent', { opacity: 0.7 }), ellEl(ellJ(tip, jac2(L, [q1, b.t2])), 'accent', false, 2, true)];
  },
  truth: ({ l2 }) => cl(l2 * Math.SQRT2),
  judge: (p, { l2 }) => { const e = Math.abs(p - l2 * Math.SQRT2); return { ok: e <= 0.05 * l2 + 1e-9, err: e }; },
  reveal: ({ l2, q1 }) => {
    const L = [l2 * Math.SQRT2, l2], { pts, tip } = fk(L, [q1, 135]);
    return [arm(pts, 'truth', { opacity: 0.6 }), ellEl(ellJ(tip, jac2(L, [q1, 135])), 'truth'), truthText([-2.6, 1.6], 'l₁ = √2 · l₂', 18), truthText([-2.6, 1.0], `= ${n(L[0]!)}`, 18)];
  },
  hints: ({ l2 }) => {
    const L = [l2 * Math.SQRT2, l2], { pts, tip } = fk(L, [0, 135], [1.4, 2.5]);
    return [
      [ring([0, 0], 0.35), note([-2.6, 1.9], 'columns: equal, ⟂', 15)],
      [note([-2.6, 1.3], '|col₂| = l₂', 15), note([-2.6, 0.7], '|col₁| = |tip|', 15)],
      [circ([0, 0], l2, 'hint', true), note([l2 * 0.75, -l2 * 0.75 - 0.35], '|tip| = l₂', 14), note([-2.6, 0.1], 'tip ⟂ forearm', 15)],
      [seg(pts[0]!, tip, 'hint', 2.5), seg(tip, pts[1]!, 'hint', 2.5), seg(pts[0]!, pts[1]!, 'hint', 2.5, true),
        note(addP(lerpP(pts[0]!, pts[1]!, 0.5), mulP(unitP(perpP(subP(pts[1]!, pts[0]!))), -0.35)), 'l₁ ?', 14),
        note(addP(lerpP(pts[0]!, tip, 0.5), [-0.3, 0.2]), 'l₂', 14), note(addP(lerpP(tip, pts[1]!, 0.5), [0.2, 0.25]), 'l₂', 14),
        note(addP(tip, [0, 0.35]), '90°', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { l2 }) => Math.abs(p - l2) <= 0.06, hint: () => [note([-2.6, -0.6], 'equal links: oval', 15)] },
    { test: (p, { l2 }) => Math.abs(p - 2 * l2) <= 0.1, hint: () => [note([-2.6, -0.6], 'too long: oval', 15)] },
  ],
});

/** A wristless elbow arm in 3D: base turn ψ about z, shoulder pitch α at height H, elbow β (deg). */
const EL_H = 1;
const elbowPts = (L: readonly number[], psi: number, al: number, be: number): V3[] => {
  const c = Math.cos(psi * D), s = Math.sin(psi * D), e = mulP(u(al), L[0]!), t = addP(e, mulP(u(al + be), L[1]!));
  const to3 = (p: V2): V3 => [cl(p[0] * c), cl(p[0] * s), cl(EL_H + p[1])];
  return [[0, 0, 0], [0, 0, EL_H], to3(e), to3(t)];
};
const CAM_EL: View3 = { distance: 8.5, target: [0, 0, 0.9], yaw: -0.7, pitch: 0.38 };
const isoElbow = defineProbe<{ l2: number; psi: number; al: number; be: number; start: V3 }, V3>({
  id: 'jacobian.isotropic-point/elbow-3d', concept: 'jacobian.isotropic-point', pattern: 'place-point', prompt: 'Place a tip where this arm is isotropic.', difficulty: 4,
  generate: (r) => {
    const l2 = r.pick([0.8, 1, 1.2]), psi = r.pick([20, 40, 60]), al = r.pick([30, 45, 60]), be = -r.pick([40, 60, 80]);
    const start: V3 = [cl(l2 * 2.2), cl(-l2 * 1.2), cl(EL_H + r.pick([1.2, 1.6]))];
    return { l2, psi, al, be, start };
  },
  scene: ({ l2, psi, al, be }) => scene3([
    { k: 'floor', size: 6, step: 1, role: 'fixed' },
    { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 4, role: 'fixed', label: 'base axis' },
    { k: 'arm3', joints: elbowPts([l2 * Math.SQRT2, l2], psi, al, be), role: 'given' },
    hudT(CAM_EL, -0.72, 0.85, `l₁ = ${n(l2 * Math.SQRT2)}`), hudT(CAM_EL, -0.72, 0.72, `l₂ = ${n(l2)}`),
    hudT(CAM_EL, -0.72, 0.59, `shoulder z = ${EL_H}`, 'accent'),
  ], CAM_EL),
  widget: ({ start }) => ({ k: 'point3', start }),
  truth: ({ l2, psi }) => [cl(l2 * Math.cos(psi * D)), cl(l2 * Math.sin(psi * D)), EL_H],
  judge: (p, { l2 }) => {
    const e = Math.max(Math.abs(p[2] - EL_H), Math.abs(Math.hypot(p[0], p[1]) - l2));
    return { ok: e <= 0.15, err: e };
  },
  reveal: ({ l2, psi }) => {
    const L = [l2 * Math.SQRT2, l2], ik = twoLinkIK(L[0]!, L[1]!, l2, 0, false)!;
    return [{ k: 'path3', pts: Array.from({ length: 49 }, (_, i): V3 => [cl(l2 * Math.cos(i * 7.5 * D)), cl(l2 * Math.sin(i * 7.5 * D)), EL_H]), closed: true, role: 'truth', width: 4 },
      { k: 'arm3', joints: elbowPts(L, psi, ik[0] / D, ik[1] / D), role: 'truth', opacity: 0.6 },
      hudT(CAM_EL, 0.55, -0.85, 'radius l₂, z = 1', 'truth')];
  },
  hints: ({ l2, psi }) => {
    const L = [l2 * Math.SQRT2, l2], ik = twoLinkIK(L[0]!, L[1]!, l2 * 0.6, l2 * 0.8, false)!, g = elbowPts(L, psi, ik[0] / D, ik[1] / D), tip = g[3]!;
    const rho = Math.hypot(tip[0], tip[1]), tg: V3 = [-Math.sin(psi * D), Math.cos(psi * D), 0];
    return [
      [ring3([0, 0, EL_H], 0.25), hudT(CAM_EL, 0.5, 0.85, 'in plane: 2 links', 'hint')],
      [{ k: 'arm3', joints: g, role: 'hint', opacity: 0.6 }, hudT(CAM_EL, 0.5, 0.72, 'elbow 135°', 'hint')],
      [{ k: 'arrow3', from: tip, to: [tip[0] + tg[0] * rho, tip[1] + tg[1] * rho, tip[2]], role: 'hint', label: 'base: ρ' }, hudT(CAM_EL, 0.5, 0.59, 'needs ρ = l₂', 'hint')],
      [{ k: 'sphere3', c: [0, 0, EL_H], r: l2, role: 'hint', opacity: 0.15 }, hudT(CAM_EL, 0.5, 0.46, 'tip l₂ from shoulder', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { l2 }) => Math.abs(Math.hypot(p[0], p[1], p[2] - EL_H) - l2) <= 0.15 && Math.abs(p[2] - EL_H) > 0.15, hint: () => [hudT(CAM_EL, 0.5, 0.33, 'base speed ρ too small', 'hint')] },
  ],
});
P.push(isoRatio, isoDrag, isoCircle, isoForce, isoElbow);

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
const imTip = (pts: readonly V2[], w: readonly number[]): V2 => clP(addP(pts[3]!, mulP(combo(cols(pts), w), VS)));
const imZero = defineProbe<{ pts: V2[]; nv: number[]; w: number[] }, V2>({
  id: 'jacobian.internal-motion/null-rates-tip', concept: 'jacobian.internal-motion', pattern: 'place-vector', prompt: 'Draw the tip velocity for these rates.', difficulty: 3,
  generate: (r) => {
    const a = arm3I(r);
    if (r.uniform(0, 1) < 0.5) return { ...a, w: [...a.nv] };
    for (let k = 0; ; k++) {
      const skip = r.int(0, 2), w = a.nv.map((x, i) => (i === skip ? x : x + r.sign()) + 0);
      const par = cross(w, a.nv).every((x) => Math.abs(x) < 1e-9), t = imTip(a.pts, w);
      if ((!par && dst(t, a.pts[3]!) >= 0.5 && w.some((x) => x !== 0)) || k > 60) return { ...a, w };
    }
  },
  scene: ({ pts, w }) => {
    const tip = pts[3]!, c = cols(pts), v = imView(pts, imChain(pts, w));
    return scene2(v, grid(1), arm(pts), ...c.map((ci, i) => arr(tip, addP(tip, mulP(ci, VS)), 'given', `col ${i + 1}`, 1.5)),
      ...pts.slice(0, 3).flatMap((p, i) => rateCurl(p, w[i]!, 'accent', `θ̇${sub(i + 1)} = ${rateLbl(w[i]!)}`, 0.4)), txt([v[0] + 2, v[3] - 0.6], 'cols: rate 1', 'given', 15));
  },
  widget: ({ pts }) => ({ k: 'vector', from: pts[3]!, start: addP(pts[3]!, [0.9, 0.9]), snap: 0.1 }),
  truth: ({ pts, w }) => imTip(pts, w),
  tolerance: 0.25,
  reveal: ({ pts, w }) => {
    const tip = pts[3]!, c = cols(pts), end = imTip(pts, w); let at = tip; const out: El2[] = [];
    c.forEach((ci, i) => { const nx = addP(at, mulP(ci, VS * w[i]!)); if (w[i]) out.push(arr(at, nx, 'truth', undefined, 2)); at = nx; });
    const zero = dst(end, tip) < 1e-6;
    return [...out, zero ? truthPoint(tip, 'v = 0') : truthArrow(tip, end, 'v'), ...(zero ? [] : [truthText(addP(end, [-1.0, 0.35]), 'not null', 15)])];
  },
  hints: ({ pts, w }) => {
    const tip = pts[3]!, c = cols(pts), v = imView(pts, imChain(pts, w)), a1 = addP(tip, mulP(c[0]!, VS * w[0]!)), a2 = addP(a1, mulP(c[1]!, VS * w[1]!));
    return [
      [...c.map((ci) => ring(addP(tip, mulP(ci, VS)), 0.3))],
      [note([v[0] + 2, v[3] - 1.2], 'scale, then add', 15)],
      [arr(tip, a1, 'hint', `${w[0]} × col 1`)],
      [arr(a1, a2, 'hint', `${w[1]} × col 2`), note([v[0] + 2, v[3] - 1.8], 'then col 3', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { pts }) => dst(p, addP(pts[3]!, mulP(combo(cols(pts), [1, 1, 1]), VS))) < 0.3, hint: ({ pts, w }) => [note([imView(pts, imChain(pts, w))[0] + 2, imView(pts, imChain(pts, w))[1] + 0.6], 'use the rates', 15)] },
    { test: (p, { pts, w }) => dst(p, pts[3]!) < 0.25 && dst(imTip(pts, w), pts[3]!) > 0.4, hint: ({ pts, w }) => [note([imView(pts, imChain(pts, w))[0] + 2, imView(pts, imChain(pts, w))[1] + 0.6], 'sum is not zero', 15)] },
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

// Self-motion curve in joint space: links 2, 2, 1, tip fixed at T; joint angles plotted at 30° per unit.
const SMC_L = [2, 2, 1];
const smJoint = (T: V2, phi: number) => {
  const w = subP(T, mulP(u(phi), SMC_L[2]!)), c = (lenP(w) ** 2 - SMC_L[0]! ** 2 - SMC_L[1]! ** 2) / (2 * SMC_L[0]! * SMC_L[1]!);
  const t2 = Math.acos(Math.max(-1, Math.min(1, c))) / D;
  const t1 = angOf(w) - Math.atan2(SMC_L[1]! * Math.sin(t2 * D), SMC_L[0]! + SMC_L[1]! * Math.cos(t2 * D)) / D;
  return [t1, t2, phi - t1 - t2];
};
const smPlot = (q: readonly number[]): V2 => [q[0]! / 30, q[1]! / 30];
/** Null rates of the 2-2-1 arm (relative angles in degrees). */
const smNull = (q: readonly number[]) => {
  const [l1, l2, l3] = SMC_L as [number, number, number], s2 = Math.sin(q[1]! * D), s3 = Math.sin(q[2]! * D), s23 = Math.sin((q[1]! + q[2]!) * D);
  return [l2 * l3 * s3, -l2 * l3 * s3 - l1 * l3 * s23, l1 * l2 * s2 + l1 * l3 * s23];
};
const SMA_K = 0.85;
const smArmAt = (O: V2, q: readonly number[]) => fk(SMC_L, q).pts.map((p) => addP(O, mulP(p, SMA_K)));
const smGeom = (T: V2, phi: number) => {
  const curve = Array.from({ length: 120 }, (_, i) => smPlot(smJoint(T, -180 + i * 3)));
  const xs = curve.map((p) => p[0]), ys = curve.map((p) => p[1]);
  const X0 = Math.floor(Math.min(...xs)) - 1, X1 = Math.ceil(Math.max(...xs)) + 1, Y0 = Math.floor(Math.min(...ys)) - 1, Y1 = Math.ceil(Math.max(...ys)) + 1;
  const O: V2 = [X1 + 1.6 + 4.2 * SMA_K, (Y0 + Y1) / 2 - 0.5];
  const q = smJoint(T, phi), P0 = smPlot(q), vn = smNull(q), dir = unitP([vn[0]!, vn[1]!]);
  const v = fitView([[X0 - 1.3, Y0 - 0.9], [X1 + 0.6, Y1 + 0.6], addP(O, [-4.4 * SMA_K, -4.4 * SMA_K]), addP(O, [4.4 * SMA_K, 4.4 * SMA_K])], 2.0, 0.3);
  return { curve, O, q, P0, vn, dir, v, X0, X1, Y0, Y1 };
};
const smGhost = (q: readonly number[], d12: V2, step = 8) => {
  const c = cols(fk(SMC_L, q).pts), m = addP(mulP(c[0]!, d12[0]), mulP(c[1]!, d12[1])), d3 = -dotP(c[2]!, m) / (dotP(c[2]!, c[2]!) || 1);
  const k = step / (Math.hypot(d12[0], d12[1]) || 1);
  return [q[0]! + d12[0] * k, q[1]! + d12[1] * k, q[2]! + d3 * k];
};
const imCurve = defineProbe<{ T: V2; phi: number; st: number }, V2>({
  id: 'jacobian.internal-motion/tangent-to-self-motion', concept: 'jacobian.internal-motion', pattern: 'place-vector', prompt: 'Draw joint rates that keep the tip still.', difficulty: 4,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const T = clP(mulP(u(r.pick([0, 30, 60, 90])), r.pick([1.6, 2, 2.4, 2.8]))), phi = r.int(-11, 12) * 15, st = r.sign() * r.pick([50, 70]);
      const g = smGeom(T, phi), n2 = Math.hypot(g.vn[0]!, g.vn[1]!), nn = Math.hypot(...g.vn);
      const xs = g.curve.map((p) => p[0]);
      const ok = n2 >= 0.4 * nn && lineDiff(angOf(g.dir), 135) >= 20 && Math.max(...xs) - Math.min(...xs) < 11.5 && inView(addP(g.P0, mulP(u(angOf(g.dir) + st), 1.5)), g.v, 0.3)
        && inView(addP(g.P0, mulP(g.dir, 1.6)), g.v, 0.3) && inView(subP(g.P0, mulP(g.dir, 1.6)), g.v, 0.3);
      if (ok || k > 200) return { T, phi, st };
    }
  },
  scene: ({ T, phi }) => {
    const g = smGeom(T, phi), { X0, X1, Y0, Y1 } = g;
    const xt = Array.from({ length: X1 - X0 + 1 }, (_, i) => X0 + i), yt = Array.from({ length: Y1 - Y0 + 1 }, (_, i) => Y0 + i);
    return scene2(g.v,
      { k: 'arrow', from: [X0 - 0.3, Y0 - 0.3], to: [X1 + 0.5, Y0 - 0.3], role: 'fixed', width: 1.5 }, { k: 'arrow', from: [X0 - 0.3, Y0 - 0.3], to: [X0 - 0.3, Y1 + 0.5], role: 'fixed', width: 1.5 },
      ...xt.flatMap((x) => [seg([x, Y0 - 0.38], [x, Y0 - 0.22], 'fixed', 1.5), txt([x, Y0 - 0.65], `${n(x * 30)}°`, 'fixed', 11)]),
      ...yt.flatMap((y) => [seg([X0 - 0.38, y], [X0 - 0.22, y], 'fixed', 1.5), txt([X0 - 0.85, y], `${n(y * 30)}°`, 'fixed', 11)]),
      txt([X1 + 0.5, Y0 + 0.05], 'θ₁', 'fixed', 15), txt([X0 + 0.05, Y1 + 0.45], 'θ₂', 'fixed', 15),
      poly(g.curve, 'accent', false, 2.5), pt(g.P0, 'given', undefined, 7), txt([(X0 + X1) / 2, Y1 + 0.45], 'tip-still poses', 'accent', 14),
      arm(smArmAt(g.O, g.q)), circ(addP(g.O, mulP(T, SMA_K)), 0.18, 'accent'), txt(addP(g.O, [0, -1.0]), 'this pose', 'given', 14));
  },
  widget: ({ T, phi, st }) => { const g = smGeom(T, phi); return { k: 'vector', from: g.P0, start: clP(addP(g.P0, mulP(u(angOf(g.dir) + st), 1.5))), snap: 0.1 }; },
  truth: ({ T, phi }) => { const g = smGeom(T, phi); return clP(addP(g.P0, mulP(g.dir, 1.5))); },
  judge: (p, { T, phi }) => {
    const g = smGeom(T, phi), d = subP(p, g.P0);
    if (lenP(d) < 0.3) return { ok: false, err: 90 };
    const e = lineDiff(angOf(d), angOf(g.dir)); return { ok: e <= 12, err: e };
  },
  live: ({ T, phi }, p) => {
    const g = smGeom(T, phi), d = subP(p, g.P0);
    if (lenP(d) < 0.2) return [];
    const gq = smGhost(g.q, d), pts = smArmAt(g.O, gq);
    return [arm(pts, 'pred', { opacity: 0.45 }), pt(pts[3]!, 'pred', undefined, 5)];
  },
  reveal: ({ T, phi }) => {
    const g = smGeom(T, phi), a = addP(g.P0, mulP(g.dir, 1.5)), b = subP(g.P0, mulP(g.dir, 1.5));
    return [truthArrow(g.P0, a, 'null rates'), seg(g.P0, b, 'truth', 2, true), arm(smArmAt(g.O, smJoint(T, phi + 20)), 'truth', { opacity: 0.45 }),
      truthText(addP(g.O, [0, 2.8]), 'tip stays', 15)];
  },
  hints: ({ T, phi }) => {
    const g = smGeom(T, phi), qa = smJoint(T, phi + 20), qb = smJoint(T, phi - 20), A = smPlot(qa), B = smPlot(qb);
    return [
      [ring(g.P0, 0.35), ring(addP(g.O, mulP(T, SMA_K)), 0.3)],
      [mark(A), note(addP(g.O, [0, 3.4]), 'stay on curve', 14)],
      [arm(smArmAt(g.O, qa), 'hint', { opacity: 0.5 }), note(addP(g.O, [0, -1.6]), 'same tip', 14)],
      [mark(B), seg(B, A, 'hint', 2, true), note(addP(A, [0.5, 0.4]), 'nearby poses', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { T, phi }) => { const g = smGeom(T, phi), d = subP(p, g.P0); return lenP(d) >= 0.3 && lineDiff(angOf(d), angOf(g.dir)) > 60; }, hint: ({ T, phi }) => { const g = smGeom(T, phi); return [note(addP(g.O, [0, -2.2]), 'that leaves the curve', 14)]; } },
  ],
});
P.push(imCurve);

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
const ifTau = (g: Hold, f: number, k: number) => cl(cr2(subP(g.R, k === 0 ? g.bB : g.eB), [-f, 0]));
const ifTorque = defineProbe<{ g: Hold; f: number; k: number; start: number }, number>({
  id: 'jacobian.internal-force/squeeze-torque', concept: 'jacobian.internal-force', pattern: 'set-value', prompt: 'Squeeze, no net push: set arm B’s τ.', difficulty: 3,
  generate: (r) => {
    const g = hold(r), f = r.pick([1, 2, 3]), k = r.int(0, 1), s0 = r.pick([-6, 6]);
    return { g, f, k, start: s0 === ifTau(g, f, k) ? -s0 : s0 };
  },
  scene: ({ g, f, k }) => {
    const j = k === 0 ? g.bB : g.eB;
    return scene2([-7, -1.2, 7, 5.2], grid(1, 1), ...holdEls(g), arr(addP(g.L, [-f * 0.5, 0]), g.L, 'accent', `F_A = ${f}`, 3.5),
      txt([-5.2, 4.6], 'arm A pushes', 'given', 15), txt([5.2, 4.6], 'arm B: τ = ?', 'accent', 16), circ(j, 0.35, 'accent'), txt([5.2, 4.0], k === 0 ? 'at its base' : 'at its elbow', 'given', 14), txt([5.2, 3.4], '+ = ⟲', 'fixed', 14));
  },
  widget: ({ start }) => ({ k: 'value', min: -10, max: 10, step: 1, start, display: 'slider' }),
  truth: ({ g, f, k }) => ifTau(g, f, k),
  reveal: ({ g, f, k }) => [truthArrow(addP(g.R, [f * 0.5, 0]), g.R, `F_B = −${f}`), truthText([5.2, 2.6], `τ = ${n(cr2(subP(g.R, k === 0 ? g.bB : g.eB), [-f, 0]))}`, 22)],
  hints: ({ g, f, k }) => {
    const j = k === 0 ? g.bB : g.eB;
    return [
      [ring(g.R, 0.4)],
      [nudge(addP(g.R, [1.2, 0.9]), addP(g.R, [0.25, 0.2])), note(addP(g.R, [1.6, 1.3]), 'F_B = −F_A', 15)],
      [seg([g.R[0] - 6, g.R[1]], [g.R[0] + 6, g.R[1]], 'hint', 1.5, true), note([5.2, 2.0], 'τ = r × F_B', 15)],
      Math.abs(g.R[1] - j[1]) < 1e-9 ? [ring(j, 0.55), note([j[0] + 0.9, j[1] - 0.6], 'arm 0', 14)]
        : [seg(j, [j[0], g.R[1]], 'hint', 3), note([j[0] + 0.7, (j[1] + g.R[1]) / 2], `arm ${n(Math.abs(g.R[1] - j[1]))}`, 14)],
    ];
    void f;
  },
  misconceptions: [
    { test: (p, { g, f, k }) => Math.abs(p + cr2(subP(g.R, k === 0 ? g.bB : g.eB), [-f, 0])) < 0.5, hint: () => [note([5.2, 1.4], 'B pushes back: −F_A', 15)] },
  ],
});

type Pair = 'squeeze' | 'pull' | 'couple' | 'offset' | 'same' | 'unequal';
const PAIRS: Pair[] = ['squeeze', 'pull', 'couple', 'offset', 'same', 'unequal'];
const pairOk = (p: Pair) => p === 'squeeze' || p === 'pull';
const ifPick = defineProbe<{ tilt: number; opts: Pair[] }, number[]>({
  id: 'jacobian.internal-force/zero-net-wrench', concept: 'jacobian.internal-force', pattern: 'pick-picture', prompt: 'Pick every pair with zero net wrench.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const opts = r.shuffle([...PAIRS]).slice(0, 4);
      if (opts.some(pairOk) && opts.some((p) => !pairOk(p))) return { tilt: r.pick([0, 15, -15, 25]), opts };
    }
  },
  scene: ({ tilt }) => {
    const e = u(tilt), L = mulP(e, -2), R = mulP(e, 2);
    return scene2([-6.5, -2.2, 6.5, 2.4], arm([[-5, -1.8], addP(L, [-1.2, -1.2]), L], 'given'), arm([[5, -1.8], addP(R, [1.2, -1.2]), R], 'given'), seg(L, R, 'given', 10),
      txt([-4.6, 1.8], 'two arms, a bar', 'given', 15), txt([4.6, 1.8], 'bar stays still', 'given', 15));
  },
  widget: ({ tilt, opts }) => {
    const e = u(tilt), L = mulP(e, -2), R = mulP(e, 2), n2 = perpP(e), o = mulP(n2, 0.45);
    const A = (from: V2, d: V2) => arr(from, addP(from, d), 'accent', undefined, 3.5);
    const pair = (p: Pair): El2[] => p === 'squeeze' ? [A(L, mulP(e, 1.2)), A(R, mulP(e, -1.2))]
      : p === 'pull' ? [A(L, mulP(e, -1.2)), A(R, mulP(e, 1.2))]
      : p === 'couple' ? [A(L, mulP(n2, 1.2)), A(R, mulP(n2, -1.2))]
      : p === 'offset' ? [A(addP(L, o), mulP(e, 1.2)), A(subP(R, o), mulP(e, -1.2))]
      : p === 'same' ? [A(L, mulP(e, 1.2)), A(R, mulP(e, 1.2))]
      : [A(L, mulP(e, 1.6)), A(R, mulP(e, -0.6))];
    return { k: 'pick', options: opts.map((p) => card([-4.3, -2.2, 4.3, 2.2], seg(L, R, 'given', 8), ...pair(p))) };
  },
  truth: ({ opts }) => opts.map((p, k) => (pairOk(p) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ tilt }) => { const e = u(tilt); return [seg(mulP(e, -4.6), mulP(e, 4.6), 'truth', 2, true), truthText([0, -1.6], 'equal, opposite, aligned', 16)]; },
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
    { test: (p, { opts }) => p.some((k) => opts[k] === 'couple' || opts[k] === 'offset'), hint: () => [note([0, -2.0], 'that pair spins it', 15)] },
    { test: (p, { opts }) => p.some((k) => opts[k] === 'unequal'), hint: () => [note([0, -2.0], 'sizes must match', 15)] },
    { test: (p, { opts }) => p.some((k) => opts[k] === 'same'), hint: () => [note([0, -2.0], 'those two add up', 15)] },
    { test: (p, { opts }) => opts.includes('pull') && !p.includes(opts.indexOf('pull')), hint: () => [note([0, -2.0], 'pulling apart counts too', 15)] },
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
      [seg(addP(R, mulP(e, -s)), addP(R, mulP(e, s)), 'hint', 2.5, true), mark(addP(R, mulP(e, -s))), mark(addP(R, mulP(e, s))), note(addP(R, [-1.6, -1.3]), `length ${n(s)}: which end?`, 14)],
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
      txt([5.4, 3.4], 'rocker DC: ω = ?', 'given', 16), txt([5.4, 2.8], '+ = ⟲', 'fixed', 14), txt([5.4, -0.9], 'arrow = 0.6 × speed', 'fixed', 13));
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
      [arr(m.C, addP(m.C, pr), 'hint'), arr(m.C, addP(m.C, mulP(perpP(subP(m.C, m.D)), rockerRate(m) * VBS)), 'hint', 'v_C', 3),
        note([5.4, 1.0], `|DC| = ${n(dst(m.C, m.D), 1)}`, 15), note([5.4, 0.4], `speed_C = ${n(Math.abs(rockerRate(m)) * dst(m.C, m.D), 1)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(p - 1) < 0.06, hint: () => [note([5.4, -0.25], 'rocker ≠ crank rate', 15)] },
    { test: (p, { s, phi }) => Math.abs(p + rockerRate(fbAt(s, phi)!)) < 0.1, hint: () => [note([5.4, -0.25], 'check the turning way', 15)] },
  ],
});

type APKind = 'BCD' | 'ABC' | 'ACD' | 'ABD';
/** Pose with C on the ground line (A, C, D aligned) or B on it (A, B, D aligned); null if the links can't make it. */
function fbOnGround(s: [number, number, number, number], kind: 'ACD' | 'ABD'): FB | null {
  const [a, b, c, d] = s, Dp: V2 = [d, 0];
  for (const sg of [-1, 1]) {
    if (kind === 'ACD') {
      const C: V2 = [d + sg * c, 0], L = Math.abs(C[0]);
      if (L < Math.abs(a - b) + 0.3 || L > a + b - 0.3) continue;
      const x = (a * a - b * b + L * L) / (2 * L), h = Math.sqrt(Math.max(a * a - x * x, 0));
      return { A: [0, 0], B: clP([Math.sign(C[0]) * x, h]), C: clP(C), D: Dp };
    }
    const B: V2 = [sg * a, 0], L = Math.abs(d - B[0]);
    if (L < Math.abs(b - c) + 0.3 || L > b + c - 0.3) continue;
    const x = (b * b - c * c + L * L) / (2 * L), h = Math.sqrt(Math.max(b * b - x * x, 0));
    return { A: [0, 0], B: clP(B), C: clP([B[0] + Math.sign(d - B[0]) * x, h]), D: Dp };
  }
  return null;
}
const apPose = (s: [number, number, number, number], kind: APKind): FB => kind === 'BCD' ? fbBCD(s) : kind === 'ABC' ? fbABC(s) : fbOnGround(s, kind) ?? fbBCD(s);
const inLine3 = (a: V2, b: V2, c: V2) => Math.abs(cr2(unitP(subP(b, a)), unitP(subP(c, a)))) < 1e-6;
/** Motors whose three passive joints are NOT in one line. */
const apSafeSet = (m: FB) => { const P4 = [m.A, m.B, m.C, m.D]; return [0, 1, 2, 3].filter((i) => { const o = P4.filter((_, k) => k !== i); return !inLine3(o[0]!, o[1]!, o[2]!); }); };
const apBad = (m: FB) => [0, 1, 2, 3].find((i) => !apSafeSet(m).includes(i)) ?? 0;
const apSafe = defineProbe<{ s: [number, number, number, number]; kind: APKind }, number[]>({
  id: 'jacobian.active-passive-split/safe-input', concept: 'jacobian.active-passive-split', pattern: 'pick-picture', prompt: 'Pick every joint safe to drive here.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const s = r.pick(FB_SETS), kind = r.pick(['BCD', 'ABC', 'ACD', 'ABD'] as const);
      if (kind === 'BCD' || kind === 'ABC' || fbOnGround(s, kind)) return { s, kind };
    }
  },
  scene: ({ s, kind }) => {
    const m = apPose(s, kind);
    return scene2([-4.6, -1.4, 9.4, 3.6], ...fbEls(m), ...fbLabels(m), txt([7.6, 2.8], 'one motor,', 'given', 15), txt([7.6, 2.2], 'three passive', 'given', 15));
  },
  widget: ({ s, kind }) => {
    const m = apPose(s, kind), P4 = [m.A, m.B, m.C, m.D];
    return { k: 'pick', options: P4.map((p, i) => card([-2.0, -1.5, 6.0, 2.7], ...fbEls(m, 'fixed', 0.7), ...motor(p), txt([2.0, 2.3], `motor ${jName[i]}`, 'accent', 18))) };
  },
  truth: ({ s, kind }) => apSafeSet(apPose(s, kind)),
  reveal: ({ s, kind }) => {
    const m = apPose(s, kind), P4 = [m.A, m.B, m.C, m.D], bad = apBad(m), o = P4.filter((_, k) => k !== bad);
    const xs = o.map((p) => p[0] + p[1] * 0.001), lo = o[xs.indexOf(Math.min(...xs))]!, hi = o[xs.indexOf(Math.max(...xs))]!;
    return [seg(lo, hi, 'truth', 3), truthText([7.6, 1.2], `not ${jName[bad]}`, 20)];
  },
  hints: ({ s, kind }) => {
    const m = apPose(s, kind), P4 = [m.A, m.B, m.C, m.D], L3 = P4.filter((_, k) => k !== apBad(m));
    const xs = L3.map((p) => p[0]), lo = L3[xs.indexOf(Math.min(...xs))]!, hi = L3[xs.indexOf(Math.max(...xs))]!, e = unitP(subP(hi, lo));
    return [
      [note([7.6, 1.6], 'passive three aligned?', 15)],
      [...P4.map((p) => ring(p, 0.35)), note([7.6, 1.0], 'test each motor', 15)],
      [seg(addP(lo, mulP(e, -1)), addP(hi, mulP(e, 1)), 'hint', 1.5, true)],
      [note([7.6, 0.4], 'off-line motor: locked', 15)],
    ];
  },
  misconceptions: [{ test: (p, { s, kind }) => p.includes(apBad(apPose(s, kind))), hint: () => [note([7.6, -0.2], 'other three in line', 15)] }],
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
    return scene2([-4.2, -2.4, 8.2, 4.0], ground(m.A), ground(m.D), seg(m.A, m.D, 'fixed', 1.5, true), circ(m.A, s[0], 'fixed', true), ...motor(m.A), txt(addP(m.D, [0.4, 0.4]), 'D', 'given', 15),
      txt([6.4, 3.4], `coupler ${n(s[1])}`, 'given', 15), txt([6.4, 2.8], `rocker ${n(s[2])}`, 'given', 15), txt([6.4, 2.2], `ground ${n(s[3])}`, 'given', 15));
  },
  widget: ({ s }) => ({ k: 'angle', center: [0, 0], radius: s[0], start: fsStart(s) * D }),
  live: ({ s }, p) => {
    const B0 = mulP(u(p / D), s[0]), D0: V2 = [s[3], 0], gap = dst(B0, D0) - (s[1] + s[2]);
    const m = fbAt(s, p / D) ?? (Math.abs(gap) < 0.03 ? { A: [0, 0] as V2, B: B0, C: addP(B0, mulP(unitP(subP(D0, B0)), s[1])), D: D0 } : null);
    if (!m) { const B = mulP(u(p / D), s[0]); return [seg([0, 0], B, 'pred', 4), txt(addP(B, mulP(unitP(B), 0.7)), 'can’t reach', 'pred', 14)]; }
    const near = lineDiff(angOf(subP(m.C, m.B)), angOf(subP(m.D, m.C))) < 5;
    return [arm([m.A, m.B, m.C, m.D], 'pred', { opacity: 0.55, width: 6 }), txt(addP(m.B, [0, 0.45]), 'B', 'given', 15), txt(addP(m.C, [0, 0.45]), 'C', 'given', 15),
      ...(near ? [seg(m.B, m.D, 'accent', 2, true)] : [])];
  },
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

const FS_OPT = ['locks', 'moves freely'];
/** Does driving joint k lock pose m? Its three passive joints lie in one line. */
const fsLocks = (m: FB, k: number) => { const o = [m.A, m.B, m.C, m.D].filter((_, i) => i !== k); return inLine3(o[0]!, o[1]!, o[2]!); };
const fsSwap = defineProbe<{ s: [number, number, number, number]; kind: APKind; old: number; nw: number }, number>({
  id: 'jacobian.four-bar-singularity/swap-input', concept: 'jacobian.four-bar-singularity', pattern: 'pick-picture', prompt: 'Swap to the new motor: locked or free?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const s = r.pick(FB_SETS), kind = r.pick(['BCD', 'ABC', 'ACD', 'ABD'] as const);
      if (!(kind === 'BCD' || kind === 'ABC' || fbOnGround(s, kind))) continue;
      const m = apPose(s, kind), bad = apBad(m), lock = r.uniform(0, 1) < 0.35;
      const nw = lock ? bad : r.pick([0, 1, 2, 3].filter((k) => k !== bad)), old = r.pick([0, 1, 2, 3].filter((k) => k !== nw));
      return { s, kind, old, nw };
    }
  },
  scene: ({ s, kind, old, nw }) => {
    const m = apPose(s, kind), P4 = [m.A, m.B, m.C, m.D], mo = P4[old]!, nv = P4[nw]!;
    return scene2([-4.6, -1.8, 9.4, 3.6], ...fbEls(m), ...fbLabels(m), ...motor(mo, 'given'), circ(nv, 0.45, 'accent'), arr(addP(mo, mulP(unitP(subP(nv, mo)), 0.5)), subP(nv, mulP(unitP(subP(nv, mo)), 0.55)), 'fixed', undefined, 2),
      txt([7.6, 2.8], `motor ${jName[old]}: ${fsLocks(m, old) ? 'locked' : 'free'}`, 'given', 15), txt([7.6, 2.2], `new motor: ${jName[nw]}`, 'accent', 15));
  },
  widget: () => ({ k: 'choice', options: FS_OPT.map((o) => textCard(o, 26)) }),
  truth: ({ s, kind, nw }) => (fsLocks(apPose(s, kind), nw) ? 0 : 1),
  reveal: ({ s, kind, nw }) => {
    const m = apPose(s, kind), pass = [m.A, m.B, m.C, m.D].filter((_, i) => i !== nw), lk = fsLocks(m, nw);
    const xs = pass.map((p) => p[0]), lo = pass[xs.indexOf(Math.min(...xs))]!, hi = pass[xs.indexOf(Math.max(...xs))]!;
    return [lk ? seg(lo, hi, 'truth', 3, true) : poly(pass, 'truth', false, 2.5), truthText([7.6, 1.0], lk ? 'in line: locks' : 'bent: moves', 18)];
  },
  hints: ({ s, kind, nw }) => {
    const m = apPose(s, kind), pass = [m.A, m.B, m.C, m.D].filter((_, i) => i !== nw);
    return [
      [...pass.map((p) => ring(p, 0.35))],
      [note([7.6, 1.6], 'new passive three', 15)],
      [poly(pass, 'hint', false, 1.5), note([7.6, 1.0], 'now aligned?', 15)],
      [note([7.6, 0.4], 'lock needs a line', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { s, kind, nw }) => p === 0 && !fsLocks(apPose(s, kind), nw), hint: () => [note([7.6, -0.2], 'depends on the input', 15)] },
    { test: (p, { s, kind, nw }) => p === 1 && fsLocks(apPose(s, kind), nw), hint: () => [note([7.6, -0.2], 'its passive three align', 15)] },
  ],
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
const NL_OFF = [3, 15, 40];
const NLV: [number, number, number, number] = [-2.8, -1.7, 6.0, 3.0];
const nlPose = (s: [number, number, number, number], off: number) => fbAt(s, angOf(fbBCD(s).B) - off)!;
const fsNear = defineProbe<{ s: [number, number, number, number]; offs: number[]; fast: boolean }, number>({
  id: 'jacobian.four-bar-singularity/near-lock', concept: 'jacobian.four-bar-singularity', pattern: 'pick-picture', prompt: 'Which pose needs the fastest rocker?', difficulty: 3,
  promptFor: ({ fast }) => (fast ? 'Which pose needs the fastest rocker?' : 'Which pose needs the slowest rocker?'),
  generate: (r) => ({ s: r.pick(FB_SETS), offs: r.shuffle([...NL_OFF]), fast: r.uniform(0, 1) < 0.6 }),
  scene: ({ s }) => {
    const m = fbAt(s, fsStart(s))!, L = fbBCD(s);
    return scene2([-4.2, -2.2, 8.4, 4.0], ...fbEls(m), ...fbLabels(m), ...motor(m.A), ...rateCurl(m.A, 1, 'accent', 'ω = 1', 0.6),
      arm([L.A, L.B, L.C, L.D], 'fixed', { opacity: 0.35, dash: true, width: 3 }), txt(addP(L.B, [-0.2, 0.5]), 'lock', 'fixed', 13),
      txt([6.6, 3.4], 'crank rate 1', 'given', 15), txt([6.6, 2.8], 'rocker DC', 'given', 15));
  },
  widget: ({ s, offs }) => ({ k: 'choice', options: offs.map((o) => { const m = nlPose(s, o); return card(NLV, ...fbEls(m), ...motor(m.A), arr(m.B, addP(m.B, mulP(perpP(subP(m.B, m.A)), VBS)), 'accent', 'v_B', 2.5)); }) }),
  truth: ({ s, offs, fast }) => { const w = offs.map((o) => Math.abs(rockerRate(nlPose(s, o)))); return w.indexOf(fast ? Math.max(...w) : Math.min(...w)); },
  reveal: ({ s }) => {
    const L = fbBCD(s), dc = unitP(perpP(subP(L.C, L.D))), e = unitP(subP(L.C, L.B));
    return [arm([L.A, L.B, L.C, L.D], 'truth', { opacity: 0.5, width: 6 }), seg(addP(L.C, mulP(dc, -2)), addP(L.C, mulP(dc, 2)), 'truth', 2, true), seg(addP(addP(L.C, mulP(e, 0.25)), mulP(perpP(e), -2)), addP(addP(L.C, mulP(e, 0.25)), mulP(perpP(e), 2)), 'truth', 2, true),
      truthText([6.6, 1.0], 'lines never meet', 15), truthText([6.6, 0.4], 'closer: faster', 15)];
  },
  hints: ({ s }) => {
    const m = fbAt(s, fsStart(s))!, dc = unitP(perpP(subP(m.C, m.D))), e = unitP(subP(m.C, m.B)), vB = mulP(perpP(subP(m.B, m.A)), VBS), pr = mulP(e, dotP(vB, e));
    return [
      [ring(m.C, 0.4)],
      [seg(addP(m.C, mulP(dc, -2)), addP(m.C, mulP(dc, 2)), 'hint', 1.5, true), note([6.6, 2.2], 'C moves ⟂ DC', 14)],
      [arr(m.C, addP(m.C, pr), 'hint'), seg(addP(addP(m.C, pr), mulP(perpP(e), -2)), addP(addP(m.C, pr), mulP(perpP(e), 2)), 'hint', 1.5, true), note([6.6, 1.6], 'equal along BC', 14)],
      [note([6.6, 1.0], 'near lock: parallel', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { offs, fast }) => fast && offs[p] === Math.max(...offs), hint: () => [note([6.6, -0.3], 'closer to lock: faster', 14)] },
    { test: (p, { offs, fast }) => !fast && offs[p] === Math.min(...offs), hint: () => [note([6.6, -0.3], 'near lock: it races', 14)] },
  ],
});
P.push(fsDrag, fsSwap, fsPick, fsNear);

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

// ═════════════ six-leg platform helpers ═════════════
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul3 = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
const seg3 = (a: V3, b: V3, role: Role = 'given', width = 3): El3 => ({ k: 'segment3', a, b, role, width });
const arr3 = (from: V3, to: V3, role: Role = 'accent', label?: string): El3 => ({ k: 'arrow3', from, to, role, width: 3, ...(label ? { label } : {}) });
const T3 = (x: number, y: number, z: number) => [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]];
type Lay = 'flat' | 'raised' | 'point' | 'parallel';
/** Six legs: base anchors in pairs near 0°, 120°, 240°; platform anchors per layout. */
function stew(kind: Lay, psi = 0) {
  const R = 2.2, r = 1.1, h = kind === 'flat' ? 0 : kind === 'point' ? 1.8 : 1.6, base: V3[] = [], plat: V3[] = [];
  for (let i = 0; i < 6; i++) {
    const k = Math.floor(i / 2), s = i % 2 ? 1 : -1, ab = (120 * k + 20 * s) * D, ap = (120 * k + 45 * s + psi) * D;
    base.push([cl(R * Math.cos(ab)), cl(R * Math.sin(ab)), 0]);
    plat.push(kind === 'point' ? [0, 0, h] : kind === 'parallel' ? [cl(R * Math.cos(ab)), cl(R * Math.sin(ab)), h] : [cl(r * Math.cos(ap)), cl(r * Math.sin(ap)), h]);
  }
  return { base, plat, h, kind };
}
type Stew = ReturnType<typeof stew>;
const CAM_S: View3 = { distance: 8, target: [0, 0, 0.5], yaw: -0.9, pitch: 0.6 };
const CAM_SC: View3 = { distance: 7.2, target: [0, 0, 0.3], yaw: -0.9, pitch: 0.62 };
const stewEls = (s: Stew, legRole: Role = 'given', withFrame = true): El3[] => [
  { k: 'path3', pts: s.base, closed: true, role: 'fixed', width: 2 },
  s.kind === 'point' ? { k: 'point3', at: s.plat[0]!, role: 'given', size: 0.13 } : { k: 'path3', pts: s.plat, closed: true, role: 'given', width: 4 },
  ...s.base.map((b, i) => seg3(b, s.plat[i]!, legRole, 3)),
  ...s.base.map((b): El3 => ({ k: 'point3', at: b, role: 'fixed', size: 0.07 })),
  ...(withFrame ? [{ k: 'frame3', g: T3(-2.6, -2.6, 0), len: 0.7, role: 'fixed' } as El3] : []),
];
const legMid = (s: Stew, i = 0): V3 => mul3(add3(s.base[i]!, s.plat[i]!), 0.5);
/** Rank of the leg-force wrench set: rows (d, p × d). */
function legRank(s: Stew) {
  const rows = s.base.map((b, i) => { const d = unit3([s.plat[i]![0] - b[0], s.plat[i]![1] - b[1], s.plat[i]![2] - b[2]]), m = cross(b, d); return [d[0], d[1], d[2], m[0], m[1], m[2]]; });
  const S = svd(rows).S, mx = Math.max(...S);
  return S.filter((x) => x > 1e-6 * mx).length;
}
type Ld = 'fx' | 'fy' | 'fz' | 'mx' | 'my' | 'mz';
const LDS: Ld[] = ['fx', 'fy', 'fz', 'mx', 'my', 'mz'];
const LD_NAME: Record<Ld, string> = { fx: 'push along x', fy: 'push along y', fz: 'push down', mx: 'tilt about x', my: 'tilt about y', mz: 'twist about z' };
const PLANAR_LD: Record<Ld, boolean> = { fx: true, fy: true, fz: false, mx: false, my: false, mz: true };
/** A right-handed curl about axis ax through c. */
function curl3(c: V3, ax: V3, r: number, role: Role): El3[] {
  const a = unit3(ax), t: V3 = Math.abs(a[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const e1 = unit3(cross(a, t)), e2 = unit3(cross(a, e1));
  const p = (deg: number): V3 => add3(c, add3(mul3(e1, r * Math.cos(deg * D)), mul3(e2, r * Math.sin(deg * D))));
  return [{ k: 'path3', pts: Array.from({ length: 25 }, (_, i) => p(i * 10)), role, width: 3 }, arr3(p(235), p(280), role), { k: 'axis3', point: c, dir: a, length: 2.4, role: role === 'accent' ? 'fixed' : role }];
}
const loadEls = (c: V3, ld: Ld, role: Role): El3[] => ld === 'fx' ? [arr3(c, add3(c, [1.5, 0, 0]), role)] : ld === 'fy' ? [arr3(c, add3(c, [0, 1.5, 0]), role)]
  : ld === 'fz' ? [arr3(add3(c, [0, 0, 1.6]), add3(c, [0, 0, 0.1]), role)] : curl3(c, ld === 'mx' ? [1, 0, 0] : ld === 'my' ? [0, 1, 0] : [0, 0, 1], 0.8, role);
const ldCard = (s: Stew, ld: Ld) => scene3([...stewEls(s, 'fixed', false), ...loadEls([0, 0, s.h], ld, 'accent'), hudT(CAM_SC, 0, -0.82, LD_NAME[ld], 'accent')], CAM_SC);

/** Each leg's push on the platform: an arrow along the leg at its platform anchor. */
const legForces = (s: Stew, role: Role, len = 1): El3[] => s.plat.map((p, i) => arr3(p, add3(p, mul3(unit3([p[0] - s.base[i]![0], p[1] - s.base[i]![1], p[2] - s.base[i]![2]]), len)), role));
// ═════════════ 19. actuator singularity ═════════════
const acPush = defineProbe<{ bad: Ld; opts: Ld[]; psi: number; answer: number }, number>({
  id: 'jacobian.actuator-singularity/flat-push', concept: 'jacobian.actuator-singularity', pattern: 'pick-picture', prompt: 'Flat platform: which load can’t the legs resist?', difficulty: 2,
  generate: (r) => { const bad = r.pick<Ld>(['fz', 'fz', 'mx', 'my']), sh = shuffled<Ld>(r, bad, ['fx', 'fy', 'mz']); return { bad, opts: sh.options, answer: sh.answer, psi: r.pick([0, 10, -10]) }; },
  scene: ({ psi }) => scene3([...stewEls(stew('flat', psi)), hudT(CAM_S, -0.75, 0.85, 'platform lowered flat'), hudT(CAM_S, -0.75, 0.72, 'six leg motors', 'accent')], CAM_S),
  widget: ({ opts, psi }) => ({ k: 'choice', options: opts.map((ld) => ldCard(stew('flat', psi), ld)) }),
  truth: ({ answer }) => answer,
  reveal: ({ bad, psi }) => [...loadEls([0, 0, 0], bad, 'truth'), ...legForces(stew('flat', psi), 'truth'), hudT(CAM_S, 0.6, -0.8, 'legs all horizontal', 'truth')],
  hints: ({ psi }) => {
    const s = stew('flat', psi), a = s.base[0]!, b = s.plat[0]!;
    return [
      [ring3(legMid(s), 0.3), hudN(CAM_S, 0.85, 'look at legs')],
      [hudN(CAM_S, 0.72, 'legs push lengthwise')],
      [{ k: 'arrow3', from: b, to: add3(b, mul3(unit3([b[0] - a[0], b[1] - a[1], b[2] - a[2]]), 1.2)), role: 'hint', width: 3 }, hudN(CAM_S, 0.59, 'every push horizontal')],
      [hudN(CAM_S, 0.46, 'what needs vertical?')],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'mz', hint: () => [hudN(CAM_S, 0.33, 'offset legs make twist')] },
    { test: (p, { opts }) => opts[p] === 'fx' || opts[p] === 'fy', hint: () => [hudN(CAM_S, 0.33, 'flat legs push sideways')] },
  ],
});

const acPaint = defineProbe<{ opts: Ld[]; psi: number }, number[]>({
  id: 'jacobian.actuator-singularity/makeable-loads', concept: 'jacobian.actuator-singularity', pattern: 'pick-picture', prompt: 'Pick every load the flat legs can make.', difficulty: 3,
  generate: (r) => {
    for (;;) { const opts = r.shuffle([...LDS]).slice(0, 4); if (opts.some((l) => PLANAR_LD[l]) && opts.some((l) => !PLANAR_LD[l])) return { opts, psi: r.pick([0, 10, -10]) }; }
  },
  scene: ({ psi }) => scene3([...stewEls(stew('flat', psi)), hudT(CAM_S, -0.75, 0.85, 'platform lowered flat'), hudT(CAM_S, -0.75, 0.72, 'any leg forces', 'accent')], CAM_S),
  widget: ({ opts, psi }) => ({ k: 'pick', options: opts.map((ld) => ldCard(stew('flat', psi), ld)) }),
  truth: ({ opts }) => opts.map((l, k) => (PLANAR_LD[l] ? k : -1)).filter((k) => k >= 0),
  reveal: () => [...loadEls([0, 0, 0], 'fx', 'truth'), ...loadEls([0, 0, 0], 'fy', 'truth'), ...loadEls([0, 0, 0], 'mz', 'truth'), hudT(CAM_S, 0.6, -0.8, 'in-plane loads only', 'truth')],
  hints: ({ psi }) => {
    const s = stew('flat', psi), dir = (i: number) => unit3([s.plat[i]![0] - s.base[i]![0], s.plat[i]![1] - s.base[i]![1], 0]);
    return [
      [ring3(legMid(s), 0.3), hudN(CAM_S, 0.85, 'each leg: a line')],
      [hudN(CAM_S, 0.72, 'all lines flat')],
      [hudN(CAM_S, 0.59, 'sums stay flat')],
      [arr3(s.plat[0]!, add3(s.plat[0]!, mul3(dir(0), 1.1)), 'hint'), arr3(s.plat[3]!, add3(s.plat[3]!, mul3(dir(3), 1.1)), 'hint'), hudN(CAM_S, 0.46, 'offset pair twists')],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => p.some((k) => !PLANAR_LD[opts[k]!]), hint: () => [hudN(CAM_S, 0.33, 'no leg points up')] },
    { test: (p, { opts }) => opts.includes('mz') && !p.includes(opts.indexOf('mz')), hint: () => [hudN(CAM_S, 0.33, 'offset forces make twist')] },
  ],
});

type AK = 'flatStew' | 'liftStew' | 'fiveStraight' | 'fiveAligned' | 'fiveGeneric';
const AK_ANS: Record<AK, number> = { flatStew: 1, liftStew: 2, fiveStraight: 0, fiveAligned: 1, fiveGeneric: 2 };
const AK_OPT = ['motion singular', 'actuator singular', 'not singular'];
const AK_CLUE: Record<AK, string> = { flatStew: 'legs all flat', liftStew: 'legs spread out', fiveStraight: 'one chain straight', fiveAligned: 'outer links aligned', fiveGeneric: 'nothing in line' };
function akFive(k: AK, px: number, py: number, ang: number): Five {
  const A: V2 = [0, 0], B: V2 = [4, 0], P: V2 = [px, py];
  if (k === 'fiveStraight') return { A, B, E1: clP(mulP(P, 0.55)), E2: [5, 1.6], P };
  if (k === 'fiveAligned') return { A, B, E1: clP(addP(P, mulP(u(ang), 1.6))), E2: clP(subP(P, mulP(u(ang), 1.6))), P };
  return { A, B, E1: [-0.8, 1.8], E2: [4.9, 1.6], P };
}
const akView = (f: Five) => fitView([f.A, f.B, f.E1, f.E2, f.P, [f.A[0], f.A[1] - 0.8]], 2.8, 1.0);
const akNote = (i: { k: AK; f: Five }, lvl: number, text: string): El => {
  if (!i.k.startsWith('five')) return hudN(CAM_S, 0.85 - 0.13 * lvl, text);
  const v = akView(i.f); return note([v[2] - 1.9, v[3] - 0.45 - 0.55 * lvl], text, 15);
};
type El = El2 | El3;
/** The picture behind each kind: the lost direction, the free slide, or the leg-force lines. */
function akPic(i: { k: AK; f: Five; psi: number }, role: Role): El[] {
  const { f } = i;
  if (i.k === 'flatStew' || i.k === 'liftStew') return legForces(stew(i.k === 'flatStew' ? 'flat' : 'raised', i.psi), role);
  if (i.k === 'fiveAligned') {
    const d = unitP(perpP(subP(f.E2, f.E1)));
    return [circ(f.E1, dst(f.P, f.E1), role, true), circ(f.E2, dst(f.P, f.E2), role, true), arr(f.P, addP(f.P, mulP(d, 1)), role, 'locked: P slides', 3), arr(f.P, addP(f.P, mulP(d, -1)), role, undefined, 3)];
  }
  if (i.k === 'fiveStraight') {
    const e = unitP(subP(f.P, f.A)), q = addP(f.P, mulP(e, 0.5));
    return [circ(f.A, dst(f.P, f.A), role, true), arr(f.P, addP(f.P, mulP(e, 1)), role, 'can’t go along', 3), seg(addP(q, [-0.18, -0.18]), addP(q, [0.18, 0.18]), role, 3), seg(addP(q, [-0.18, 0.18]), addP(q, [0.18, -0.18]), role, 3)];
  }
  const e1 = unitP(subP(f.P, f.E1)), e2 = unitP(subP(f.P, f.E2));
  return [seg(f.E1, addP(f.P, mulP(e1, 1.2)), role, 1.5, true), seg(f.E2, addP(f.P, mulP(e2, 1.2)), role, 1.5, true), ...(role === 'hint' ? [note(addP(f.P, [0, 0.6]), 'lines cross', 14)] : [truthText(addP(f.P, [0, 0.6]), 'lines cross', 14)])];
}
const acKind = defineProbe<{ k: AK; f: Five; psi: number }, number>({
  id: 'jacobian.actuator-singularity/which-kind', concept: 'jacobian.actuator-singularity', pattern: 'pick-picture', prompt: 'Which kind of singular pose is this?', difficulty: 3,
  generate: (r) => {
    const k = r.pick<AK>(['flatStew', 'liftStew', 'fiveStraight', 'fiveAligned', 'fiveGeneric']);
    return { k, f: akFive(k, r.pick([1.6, 2, 2.4]), r.pick([2.6, 3]), r.pick([165, 175, 190])), psi: r.pick([0, 10, -10]) };
  },
  scene: ({ k, f, psi }) => {
    if (k === 'flatStew' || k === 'liftStew') return scene3([...stewEls(stew(k === 'flatStew' ? 'flat' : 'raised', psi)), hudT(CAM_S, -0.75, 0.85, 'six leg motors', 'accent'), hudT(CAM_S, -0.75, 0.72, 'other joints free')], CAM_S);
    const v = akView(f);
    return scene2(v, ...fiveEls(f), ground(f.A), ground(f.B), ...motor(f.A), ...motor(f.B), pt(f.P, 'given', 'tool', 6),
      txt([v[0] + 1.8, v[3] - 0.45], 'motors at base', 'accent', 15), txt([v[0] + 1.8, v[3] - 1.0], 'other hinges free', 'given', 15));
  },
  widget: () => ({ k: 'choice', options: AK_OPT.map((s) => textCard(s, 26)) }),
  truth: ({ k }) => AK_ANS[k],
  reveal: (i) => [i.k.startsWith('five') ? truthText([akView(i.f)[2] - 1.9, akView(i.f)[1] + 0.5], AK_OPT[AK_ANS[i.k]]!, 18) : hudT(CAM_S, 0.6, -0.8, AK_OPT[AK_ANS[i.k]]!, 'truth'), ...akPic(i, 'truth')],
  hints: (i) => [
    [akNote(i, 0, 'tool fully free?')],
    [akNote(i, 1, 'motors resist everything?')],
    [akNote(i, 2, AK_CLUE[i.k]), ...akPic(i, 'hint')],
    [akNote(i, 3, 'lost motion: motion'), akNote(i, 4, 'lost load: actuator')],
  ],
  misconceptions: [
    { test: (p, { k }) => AK_ANS[k] === 2 && p !== 2, hint: (i) => [akNote(i, 5, 'nothing lines up here')] },
    { test: (p, { k }) => AK_ANS[k] !== 2 && p === 2, hint: (i) => [akNote(i, 5, 'something lines up here')] },
    { test: (p, { k }) => k === 'fiveStraight' && p === 1, hint: (i) => [akNote(i, 5, 'tip can’t move lengthwise')] },
    { test: (p, { k }) => AK_ANS[k] === 1 && p === 0, hint: (i) => [akNote(i, 5, 'every motion still possible')] },
  ],
});
P.push(acPush, acPaint, acKind);

// ═════════════ 20. legs follow any motion while long ═════════════
/** A planar pivot–slide–pivot leg from base pivot B along s (deg), length L. */
const legEls = (B: V2, s: number, L: number, role: Role = 'given'): El2[] => {
  const d = u(s), A = addP(B, mulP(d, L));
  return [ground(B), seg(addP(B, mulP(d, -0.25)), addP(B, mulP(d, 0.9)), 'fixed', 14), ...(L > 0 ? [seg(B, A, role, 5)] : []), circ(B, 0.13, 'given'), circ(A, 0.17, role)];
};
type LegCase = { L: number; rel: number };
const LEG_POOL: LegCase[] = [{ L: 2, rel: 90 }, { L: 2.2, rel: 40 }, { L: 1.6, rel: 0 }, { L: 2, rel: -60 }, { L: 0, rel: 0 }, { L: 0, rel: 90 }, { L: 0, rel: 50 }, { L: 0, rel: 180 }, { L: 0, rel: -90 }];
const legOk = (c: LegCase) => c.L > 0 || Math.abs(Math.sin(c.rel * D)) < 1e-9;
const LEG_CV: [number, number, number, number] = [-4.3, -1.3, 4.3, 3.4];
const legCard = (c: LegCase, s: number): Scene2 => { const A = mulP(u(s), c.L); return card(LEG_CV, ...legEls([0, 0], s, c.L), arr(A, addP(A, mulP(u(s + c.rel), 1.1)), 'accent', undefined, 3.5), txt([-3.0, 2.8], `L = ${n(c.L)}`, 'given', 16)); };
const SF_MAIN: [number, number, number, number] = [-6.2, -0.9, 6.2, 3.5];
const sfMainEls = (): El2[] => {
  const Bs: V2[] = [[-3, 0], [0.4, 0], [3, 0]], As: V2[] = [[-1.2, 2.0], [0.9, 2.6], [1.4, 1.9]];
  return [poly(As, 'fixed', true, 2), ...Bs.flatMap((B, i) => legEls(B, angOf(subP(As[i]!, B)), dst(As[i]!, B))), ...rateCurl([0.4, 2.2], 1, 'accent', 'tilts', 0.4)];
};
const sfFollow = defineProbe<{ cases: LegCase[]; ss: number[] }, number[]>({
  id: 'jacobian.stewart-never-singular/which-follow', concept: 'jacobian.stewart-never-singular', pattern: 'pick-picture', prompt: 'Pick every leg that can follow its arrow.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const cases = r.shuffle([...LEG_POOL]).slice(0, 4);
      if (cases.some(legOk) && cases.some((c) => !legOk(c))) return { cases, ss: cases.map(() => r.pick([70, 80, 90, 100, 110])) };
    }
  },
  scene: () => scene2(SF_MAIN, ...sfMainEls(), txt([-4.2, 2.7], 'pivot–slide–pivot', 'given', 15), txt([-4.2, 2.1], 'arrow: anchor velocity', 'accent', 15)),
  widget: ({ cases, ss }) => ({ k: 'pick', options: cases.map((c, i) => legCard(c, ss[i]!)) }),
  truth: ({ cases }) => cases.map((c, k) => (legOk(c) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([4.2, 2.7], 'L > 0: any arrow', 16), truthText([4.2, 2.1], 'L = 0: slide only', 16)],
  hints: () => [
    [ring([0.4, 0], 0.35), ring([0.9, 2.6], 0.35)],
    [note([4.2, 2.7], 'slide: lengthwise', 15), note([4.2, 2.1], 'swing: across', 15)],
    [note([4.2, 1.5], 'swing needs length', 15)],
    [note([4.2, 0.9], 'length zero: swing?', 15)],
  ],
  misconceptions: [
    { test: (p, { cases }) => p.some((k) => !legOk(cases[k]!)), hint: () => [note([4.2, 0.3], 'zero length: no swing', 15)] },
    { test: (p, { cases }) => cases.some((c, k) => c.L > 0 && !p.includes(k)), hint: () => [note([4.2, 0.3], 'long legs swing too', 15)] },
  ],
});

const sfCount = defineProbe<{ L: number; s: number }, number>({
  id: 'jacobian.stewart-never-singular/anchor-directions', concept: 'jacobian.stewart-never-singular', pattern: 'count', prompt: 'How many directions can the anchor move?', difficulty: 2,
  generate: (r) => ({ L: r.pick([0, 0, 1.6, 2.2]), s: r.pick([60, 75, 90, 105, 120]) }),
  scene: ({ L, s }) => scene2([-5.2, -0.9, 5.2, 3.3], ...legEls([0, 0], s, L), txt(addP(mulP(u(s), L), [0.9, 0.3]), 'anchor', 'accent', 15),
    txt([-3.6, 2.8], 'planar leg', 'given', 16), txt([-3.6, 2.2], `L = ${n(L)}`, 'given', 16), txt([-3.6, 1.6], 'pivots free', 'given', 15)),
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ L }) => (L > 0 ? 2 : 1),
  reveal: ({ L, s }) => { const A = mulP(u(s), L); return [truthArrow(A, addP(A, mulP(u(s), 1)), 'slide'), ...(L > 0 ? [truthArrow(A, addP(A, mulP(u(s + 90), 1)), 'swing')] : []), truthText([3.6, 2.8], L > 0 ? 'two directions' : 'one direction', 18)]; },
  hints: ({ L, s }) => {
    const A = mulP(u(s), L);
    return [
      [ring(A, 0.4)],
      [note([3.6, 2.8], 'slide: lengthwise', 15)],
      [note([3.6, 2.2], 'swing about pivot', 15), circ([0, 0], Math.max(L, 0.05), 'hint', true)],
      [note([3.6, 1.6], `swing radius ${n(L)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { L }) => L === 0 && p >= 2, hint: () => [note([3.6, 1.0], 'zero radius: no swing', 15)] },
    { test: (p, { L }) => L > 0 && p === 1, hint: () => [note([3.6, 1.0], 'it can also swing', 15)] },
    { test: (p) => p === 3, hint: () => [note([3.6, 1.0], 'planar: two at most', 15)] },
  ],
});

const sfLost = defineProbe<{ s: number }, V2>({
  id: 'jacobian.stewart-never-singular/lost-direction', concept: 'jacobian.stewart-never-singular', pattern: 'place-vector', prompt: 'Zero length: draw a direction now lost.', difficulty: 3,
  generate: (r) => ({ s: r.pick([20, 70, 90, 110, 160]) }),
  scene: ({ s }) => scene2([-5.2, -2.2, 5.2, 3.0], grid(1), ...legEls([0, 0], s, 2).map((e) => ({ ...e, opacity: 0.25 })), ...legEls([0, 0], s, 0),
    txt([-3.6, 2.5], 'leg shrunk to 0', 'given', 15), txt([-3.6, 1.9], 'anchor on pivot', 'given', 15)),
  widget: ({ s }) => ({ k: 'vector', from: [0, 0], start: clP(mulP(u(s), 1)), snap: 0.1 }),
  truth: ({ s }) => clP(mulP(u(s + 90), 1.2)),
  judge: (p, { s }) => { const e = lineDiff(angOf(p), s + 90); return { ok: lenP(p) >= 0.4 && e <= 15, err: e + (lenP(p) < 0.4 ? 90 : 0) }; },
  reveal: ({ s }) => [truthArrow([0, 0], mulP(u(s + 90), 1.2), 'lost'), seg([0, 0], mulP(u(s - 90), 1.2), 'truth', 2, true)],
  hints: ({ s }) => [
    [ring([0, 0], 0.4)],
    [nudge([0, 0], mulP(u(s), 1.1), 'slide works'), note([3.6, 2.5], 'slide still works', 15)],
    [note([3.6, 1.9], 'swing needs length', 15)],
    [note([3.6, 1.3], 'swing radius 0', 15)],
  ],
  misconceptions: [{ test: (p, { s }) => lenP(p) >= 0.4 && lineDiff(angOf(p), s) <= 15, hint: () => [note([3.6, 0.7], 'slide still works there', 15)] }],
});
P.push(sfFollow, sfCount, sfLost);

// ═════════════ 21. three leg lines through one point ═════════════
interface Tri { B: V2[]; A: V2[]; X: V2 }
function tri(r: Rng, b3x?: number): Tri {
  const X: V2 = [r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([2.6, 3, 3.4])], B: V2[] = [[-3.5, 0], [3.5, 0], [b3x ?? r.pick([-1.8, -1.2, 1.2, 1.8]), 0]];
  return { B, A: B.map((b) => clP(lerpP(b, X, 0.62))), X };
}
const triEls = (t: Tri, role: Role = 'given', legs: number[] = [0, 1, 2]): El2[] => [
  seg([Math.min(...t.A.map((a) => a[0])) - 0.3, t.A[0]![1]], [Math.max(...t.A.map((a) => a[0])) + 0.3, t.A[0]![1]], 'fixed', 9), ...legs.flatMap((i) => [ground(t.B[i]!), seg(t.B[i]!, t.A[i]!, role, 5), circ(t.B[i]!, 0.12, 'given'), circ(t.A[i]!, 0.14, 'given')])];
const triView = (t: Tri, aspect = 2.0) => fitView([...t.B, ...t.A, t.X, [t.X[0], t.X[1] + 0.4]], aspect, 0.9);
const clAim = defineProbe<{ t: Tri; off: number }, number>({
  id: 'jacobian.concurrent-leg-singularity/aim-third-leg', concept: 'jacobian.concurrent-leg-singularity', pattern: 'set-angle', prompt: 'Aim leg 3 so all three lines meet.', difficulty: 2,
  generate: (r) => ({ t: tri(r), off: r.sign() * r.pick([30, 40]) }),
  scene: ({ t }) => { const v = triView(t); return scene2(v, ...triEls(t, 'given', [0, 1]), ground(t.B[2]!), txt(addP(t.B[0]!, [0.2, -0.55]), 'leg 1', 'given', 14), txt(addP(t.B[1]!, [-0.2, -0.55]), 'leg 2', 'given', 14), txt(addP(t.B[2]!, [0, -0.55]), 'leg 3', 'accent', 14)); },
  widget: ({ t, off }) => ({ k: 'angle', center: t.B[2]!, radius: cl(0.6 * t.A[0]![1]), start: (angOf(subP(t.X, t.B[2]!)) + off) * D }),
  live: ({ t }, p) => {
    const h = t.A[0]![1], d = u(p / D);
    if (d[1] < 0.15) return [];
    const top = addP(t.B[2]!, mulP(d, h / d[1]));
    return [seg(t.B[2]!, top, 'pred', 4), circ(top, 0.14, 'pred'), seg(top, addP(top, mulP(d, 2.2)), 'pred', 1.2, true)];
  },
  truth: ({ t }) => angOf(subP(t.X, t.B[2]!)) * D,
  judge: (p, { t }) => { const a = angOf(subP(t.X, t.B[2]!)) * D, e = Math.min(angleDiff(p, a), angleDiff(p, a + PI)); return { ok: e <= 4 * D, err: e }; },
  reveal: ({ t }) => [seg(t.B[2]!, t.X, 'truth', 3), truthPoint(t.X, 'X')],
  hints: ({ t }) => [
    [ring(t.A[0]!, 0.35), ring(t.A[1]!, 0.35)],
    [nudge(t.A[0]!, lerpP(t.A[0]!, t.X, 0.6), 'extend'), nudge(t.A[1]!, lerpP(t.A[1]!, t.X, 0.6))],
    [seg(t.A[0]!, t.X, 'hint', 1.5, true), seg(t.A[1]!, t.X, 'hint', 1.5, true)],
    [mark(t.X, 'crossing')],
  ],
  misconceptions: [{ test: (p, { t }) => [t.A[0]!, t.A[1]!].some((a) => angleDiff(p, angOf(subP(a, t.B[2]!)) * D) <= 5 * D), hint: ({ t }) => [note(addP(t.X, [0, 0.45]), 'aim where lines cross', 15)] }],
});

type CW = 'thruA' | 'thruB' | 'off' | 'offB' | 'torque';
const CW_OK: Record<CW, boolean> = { thruA: false, thruB: false, off: true, offB: true, torque: true }; // true = cannot make
const cwEls = (t: Tri, w: CW, role: Role): El2[] => {
  const G = mulP(addP(addP(t.A[0]!, t.A[1]!), t.A[2]!), 1 / 3), toX = unitP(subP(t.X, G));
  if (w === 'thruA') return [arr(G, addP(G, mulP(toX, 1.2)), role, undefined, 3.5)];
  if (w === 'thruB') { const Q = addP(t.X, mulP(u(angOf(toX) + 70), -1.6)); return [arr(Q, addP(Q, mulP(u(angOf(toX) + 70), 1.1)), role, undefined, 3.5)]; }
  if (w === 'off') return [arr(G, addP(G, mulP(perpP(toX), 1.2)), role, undefined, 3.5)];
  if (w === 'offB') return [arr(G, addP(G, mulP(u(angOf(toX) - 45), 1.2)), role, undefined, 3.5)];
  return rateCurl(G, 1.5, role, undefined, 0.5);
};
/** The line of action of a load (null for a pure torque). */
const cwLine = (t: Tri, w: CW): { P0: V2; d: V2 } | null => {
  const G = mulP(addP(addP(t.A[0]!, t.A[1]!), t.A[2]!), 1 / 3), toX = unitP(subP(t.X, G));
  if (w === 'thruA') return { P0: G, d: toX };
  if (w === 'thruB') return { P0: addP(t.X, mulP(u(angOf(toX) + 70), -1.6)), d: u(angOf(toX) + 70) };
  if (w === 'off') return { P0: G, d: perpP(toX) };
  if (w === 'offB') return { P0: G, d: u(angOf(toX) - 45) };
  return null;
};
const clPick = defineProbe<{ t: Tri; ws: CW[] }, number[]>({
  id: 'jacobian.concurrent-leg-singularity/unmakeable-loads', concept: 'jacobian.concurrent-leg-singularity', pattern: 'pick-picture', prompt: 'Pick every load these legs can’t make.', difficulty: 3,
  generate: (r) => {
    const t = tri(r);
    for (;;) { const ws = r.shuffle<CW>(['thruA', 'thruB', 'off', 'offB', 'torque']).slice(0, 4); if (ws.some((w) => CW_OK[w]) && ws.some((w) => !CW_OK[w])) return { t, ws }; }
  },
  scene: ({ t }) => { const v = triView(t, 2.8); return scene2(v, ...triEls(t), ...[0, 1, 2].map((i) => seg(t.A[i]!, t.X, 'fixed', 1.2, true)), pt(t.X, 'given', 'X', 6), txt([v[0] + 1.6, v[3] - 0.5], 'legs push lengthwise', 'given', 15)); },
  widget: ({ t, ws }) => { const v = triView(t, 1.9); return { k: 'pick', options: ws.map((w) => card(v, ...triEls(t, 'fixed'), ...[0, 1, 2].map((i) => seg(t.A[i]!, t.X, 'fixed', 1, true)), pt(t.X, 'given', undefined, 5), ...cwEls(t, w, 'accent'))) }; },
  truth: ({ ws }) => ws.map((w, k) => (CW_OK[w] ? k : -1)).filter((k) => k >= 0),
  reveal: ({ t, ws }) => {
    const v = triView(t, 2.8);
    return [truthPoint(t.X, 'X'), truthText([v[0] + 1.6, v[3] - 1.1], 'no torque about X', 15),
      truthText([v[0] + 1.6, v[3] - 1.65], 'dashed: through X', 14), truthText([v[0] + 1.6, v[3] - 2.15], 'solid gap: torque', 14),
      ...ws.flatMap((w): El2[] => {
        const L = cwLine(t, w);
        if (!L) { const G = mulP(addP(addP(t.A[0]!, t.A[1]!), t.A[2]!), 1 / 3); return rateCurl(G, 1.5, 'truth', undefined, 0.5); }
        const off = cr2(L.d, subP(t.X, L.P0)), foot = addP(t.X, mulP(perpP(L.d), -off));
        return [seg(addP(L.P0, mulP(L.d, -2.4)), addP(L.P0, mulP(L.d, 2.4)), 'truth', 1.5, true), arr(L.P0, addP(L.P0, mulP(L.d, 0.9)), 'truth', undefined, 3),
          ...(Math.abs(off) < 1e-6 ? [] : [seg(t.X, foot, 'truth', 3)])];
      })];
  },
  hints: ({ t }) => {
    const v = triView(t, 2.8), x = v[2] - 1.8;
    return [
      [mark(t.X, 'crossing')],
      [note([x, v[3] - 0.5], 'torque about X?', 15)],
      [note([x, v[3] - 1.05], 'each leg: zero', 15)],
      [note([x, v[3] - 1.6], 'so sums: zero', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ws }) => p.some((k) => !CW_OK[ws[k]!]), hint: ({ t }) => [note([triView(t, 2.8)[2] - 1.8, triView(t, 2.8)[3] - 2.15], 'its line hits X', 15)] },
    { test: (p, { ws }) => ws.includes('torque') && !p.includes(ws.indexOf('torque')), hint: ({ t }) => [note([triView(t, 2.8)[2] - 1.8, triView(t, 2.8)[3] - 2.15], 'pure torque has moment', 15)] },
  ],
});

const clTorque = defineProbe<{ t: Tri; f: number[]; conc: boolean; d: number; start: number }, number>({
  id: 'jacobian.concurrent-leg-singularity/net-torque', concept: 'jacobian.concurrent-leg-singularity', pattern: 'set-value', prompt: 'Net torque about X from the leg forces?', difficulty: 3,
  generate: (r) => {
    const conc = r() < 0.5, X0 = r.pick([-0.5, 0, 0.5]), d = conc ? 0 : X0 > 0 ? -1 : X0 < 0 ? 1 : r.sign();
    const base = tri(r, X0 + d), X: V2 = [X0, base.X[1]], t: Tri = { B: base.B, A: base.B.map((b, i) => clP(i === 2 ? [b[0], 0.45 * X[1]] : lerpP(b, X, 0.45))), X };
    return { t, f: [r.pick([1, 2, 3]), r.pick([1, 2, 3]), r.pick([1, 1.5, 2, 3])], conc, d, start: r.pick([-5, 5]) };
  },
  scene: ({ t, f }) => {
    const v = triView(t);
    return scene2(v, grid(1), ...triEls(t), pt(t.X, 'given', 'X', 6), ...[0, 1, 2].flatMap((i) => {
      const dir = unitP(subP(t.A[i]!, t.B[i]!)), tip = addP(t.A[i]!, mulP(dir, 0.35 * f[i]! + 0.3)), side = i === 0 ? 1 : -1;
      const at = i === 2 ? addP(tip, [0, 0.35]) : addP(lerpP(t.A[i]!, tip, 0.6), mulP(unitP(perpP(dir)), 0.5 * side));
      return [arr(t.A[i]!, tip, 'accent', undefined, 3), txt(at, `f${sub(i + 1)} = ${n(f[i]!)}`, 'accent', 14)];
    }),
      txt([v[0] + 1.4, v[3] - 0.5], 'pushes on platform', 'given', 15), txt([v[0] + 1.4, v[3] - 1.05], '+ = ⟲', 'given', 15));
  },
  widget: ({ start }) => ({ k: 'value', min: -6, max: 6, step: 0.5, start, display: 'slider' }),
  truth: ({ f, d }) => cl(d * f[2]!),
  reveal: ({ t, f, d }) => [truthText(addP(t.X, [0, 0.6]), `τ = ${n(cl(d * f[2]!))}`, 18),
    ...(d !== 0 ? [seg(t.X, [t.X[0] + d, t.X[1]], 'truth', 3), truthText([t.X[0] + d / 2, t.X[1] - 0.35], `arm ${n(Math.abs(d))}`, 13)] : [truthPoint(t.X, 'X'), truthText([t.X[0], t.X[1] - 0.4], 'arm 0', 13)])],
  hints: ({ t, d }) => {
    const v = triView(t), x = v[2] - 1.6;
    return [
      [mark(t.X, 'X')],
      [note([x, v[3] - 0.5], 'τ = arm × force', 15)],
      [...[0, 1, 2].map((i) => seg(t.A[i]!, addP(t.A[i]!, mulP(unitP(subP(t.A[i]!, t.B[i]!)), 3.4)), 'hint', 1.5, true)), note([x, v[3] - 1.05], 'extend each line', 15)],
      [note([x, v[3] - 1.6], 'arm: distance to X', 15),
        ...(d !== 0 ? [seg(t.X, [t.X[0] + d, t.X[1]], 'hint', 3), note([t.X[0] + d / 2, t.X[1] - 0.35], `arm ${n(Math.abs(d))}`, 13)] : [ring(t.X, 0.3), note([t.X[0], t.X[1] + 0.45], 'arm 0', 13)])],
    ];
  },
  misconceptions: [
    { test: (p, { f, d }) => Math.abs(p - (f[0]! + f[1]! + f[2]!)) < 0.3 && d * f[2]! !== p, hint: ({ t }) => [note([triView(t)[2] - 1.6, triView(t)[3] - 2.15], 'forces aren’t torques', 15)] },
    { test: (p, { conc }) => conc && p !== 0, hint: ({ t }) => [note([triView(t)[2] - 1.6, triView(t)[3] - 2.15], 'every line hits X', 15)] },
    { test: (p, { f, d }) => d !== 0 && Math.abs(p + d * f[2]!) < 0.3, hint: ({ t }) => [note([triView(t)[2] - 1.6, triView(t)[3] - 2.15], 'counter-clockwise is positive', 15)] },
  ],
});
P.push(clAim, clPick, clTorque);

// ═════════════ 22. slider–crank dead points ═════════════
/** Crank O→B (radius rc, angle phi), rod B→C (length l), slider C on the rail y = e, right of B. */
function scPose(rc: number, l: number, e: number, phi: number) {
  const B = clP(mulP(u(phi), rc)), dy = e - B[1];
  if (Math.abs(dy) > l + 1e-9) return null;
  return { O: [0, 0] as V2, B, C: clP([B[0] + Math.sqrt(Math.max(l * l - dy * dy, 0)), e]) };
}
type SC = NonNullable<ReturnType<typeof scPose>>;
const block = (C: V2, role: Role = 'given'): El2 => poly([[C[0] - 0.4, C[1] - 0.24], [C[0] + 0.4, C[1] - 0.24], [C[0] + 0.4, C[1] + 0.24], [C[0] - 0.4, C[1] + 0.24]], role, false, 2.5);
const scEls = (m: SC, role: Role = 'given', opacity = 1, crank = true): El2[] => [
  ground(m.O), crank ? arm([m.O, m.B, m.C], role, { opacity }) : { ...seg(m.B, m.C, role, 9), opacity }, { ...block(m.C, role), opacity }];
const rail = (x0: number, x1: number, e: number): El2 => seg([x0, e - 0.26], [x1, e - 0.26], 'fixed', 2);
/** Dead points when the slider drives: O, B, C in line (stretched or folded). */
function scDead(rc: number, l: number, e: number) {
  const out = [Math.asin(e / (rc + l)) / D];
  if (l - rc > Math.abs(e)) out.push(angOf(mulP([Math.sqrt((l - rc) ** 2 - e * e), e], -1)));
  return out;
}
const scDrag = defineProbe<{ rc: number; l: number; e: number; phi0: number }, number>({
  id: 'jacobian.slider-crank-singularity/slider-drives', concept: 'jacobian.slider-crank-singularity', pattern: 'set-angle', prompt: 'Slider drives: turn the crank until it locks.', difficulty: 2,
  generate: (r) => ({ rc: r.pick([1, 1.2]), l: r.pick([2.5, 3]), e: r.pick([0, 0, 0.5]), phi0: r.pick([60, 80, 110, 130, -70, -110]) }),
  scene: ({ rc, l, e, phi0 }) => {
    const m = scPose(rc, l, e, phi0)!, v = fitView([[-rc - 0.6, -rc - 0.4], [rc + l + 0.9, rc + 0.6]], 2.0, 0.5);
    return scene2(v, rail(-rc - 0.4, rc + l + 0.9, e), ground(m.O), circ([0, 0], rc, 'fixed', true), txt([rc + l - 0.2, e + 0.75], 'motor: slider', 'accent', 14),
      txt([v[0] + 1.3, v[3] - 0.45], `crank ${n(rc)}, rod ${n(l)}`, 'given', 14));
  },
  widget: ({ rc, phi0 }) => ({ k: 'angle', center: [0, 0], radius: rc, start: phi0 * D }),
  live: ({ rc, l, e }, p) => {
    const m = scPose(rc, l, e, p / D);
    if (!m) return [];
    const near = lineDiff(angOf(m.B), angOf(subP(m.C, m.B))) < 5;
    return [arm([m.O, m.B, m.C], 'pred', { opacity: 0.55, width: 6 }), { ...block(m.C, 'pred'), opacity: 0.7 }, ...(near ? [seg(m.O, m.C, 'accent', 2, true)] : [])];
  },
  truth: ({ rc, l, e }) => scDead(rc, l, e)[0]! * D,
  judge: (p, { rc, l, e }) => { const err = Math.min(...scDead(rc, l, e).map((a) => angleDiff(p, a * D))); return { ok: err <= 5 * D, err }; },
  reveal: ({ rc, l, e }) => [...scEls(scPose(rc, l, e, scDead(rc, l, e)[0]!)!, 'truth'), truthText([rc + l - 0.5, rc + 0.3], 'O, B, C in line', 16)],
  hints: ({ rc, l, e }) => {
    const m = scPose(rc, l, e, scDead(rc, l, e)[0]!)!, x = rc + l - 0.5;
    return [
      [ring([0, 0], 0.35), ring(m.C, 0.45)],
      [note([x, rc + 0.3], 'rod pushes lengthwise', 14)],
      [note([x, rc - 0.25], 'push through O?', 14)],
      [circ([0, 0], rc + l, 'hint', true), seg([0, 0], m.C, 'hint', 1.5, true)],
    ];
  },
  misconceptions: [{ test: (p) => Math.min(angleDiff(p, PI / 2), angleDiff(p, -PI / 2)) <= 12 * D, hint: ({ rc, l }) => [note([rc + l - 0.5, -rc + 0.1], 'upright crank still turns', 14)] }],
});

const scPickPool = (rc: number, l: number) => { const a = Math.asin(l / rc) / D, g = Math.asin((0.5 * l) / rc) / D; return [{ phi: a, ok: true }, { phi: 180 - a, ok: true }, { phi: -a, ok: true }, { phi: 0, ok: false }, { phi: 180, ok: false }, { phi: g, ok: false }, { phi: 180 - g, ok: false }, { phi: -g, ok: false }]; };
const scCardV = (rc: number, l: number): [number, number, number, number] => fitView([[-rc - 0.5, -rc - 0.3], [rc + l + 0.6, rc + 0.3]], 1.9, 0.3);
const scPick = defineProbe<{ rc: number; l: number; phis: number[]; oks: boolean[] }, number[]>({
  id: 'jacobian.slider-crank-singularity/crank-drives', concept: 'jacobian.slider-crank-singularity', pattern: 'pick-picture', prompt: 'Crank drives: pick poses the crank can’t drive.', difficulty: 3,
  generate: (r) => {
    const rc = r.pick([2, 2.5]), l = r.pick([1, 1.2, 1.5]);
    for (;;) { const c = r.shuffle(scPickPool(rc, l)).slice(0, 4); if (c.some((x) => x.ok) && c.some((x) => !x.ok)) return { rc, l, phis: c.map((x) => cl(x.phi)), oks: c.map((x) => x.ok) }; }
  },
  scene: ({ rc, l }) => {
    const m = scPose(rc, l, 0, Math.asin((0.3 * l) / rc) / D + 0)!, v = fitView([[-rc - 0.5, -rc - 0.3], [rc + l + 0.6, rc + 0.3], [-rc - 4, 0], [rc + l + 4, 0]], 2.8, 0.3);
    return scene2(v, rail(-rc - 0.5, rc + l + 0.6, 0), circ([0, 0], rc, 'fixed', true), ...scEls(m), ...motor([0, 0]),
      txt([v[0] + 2, v[3] - 0.5], `crank ${n(rc)}`, 'given', 15), txt([v[0] + 2, v[3] - 1.1], `rod ${n(l)}`, 'given', 15), txt([v[0] + 2, v[3] - 1.7], 'crank is motor', 'accent', 15));
  },
  widget: ({ rc, l, phis }) => ({ k: 'pick', options: phis.map((ph) => card(scCardV(rc, l), rail(-rc - 0.5, rc + l + 0.6, 0), circ([0, 0], rc, 'fixed', true), ...scEls(scPose(rc, l, 0, ph)!), circ([0, 0], 0.25, 'accent'))) }),
  truth: ({ oks }) => oks.map((o, k) => (o ? k : -1)).filter((k) => k >= 0),
  reveal: ({ rc, l }) => [...scEls(scPose(rc, l, 0, Math.asin(l / rc) / D)!, 'truth'), truthText([rc + l + 2.4, rc - 0.2], 'rod ⟂ slide', 16)],
  hints: ({ rc, l }) => {
    const m = scPose(rc, l, 0, Math.asin((0.3 * l) / rc) / D)!, x = rc + l + 2.4;
    return [
      [ring(m.B, 0.4), ring(m.C, 0.45)],
      [note([x, rc - 0.2], 'C moves sideways', 15)],
      [note([x, rc - 0.8], 'rod relays lengthwise', 15)],
      [note([x, rc - 1.4], 'lengthwise ⟂ sideways?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { phis }) => p.some((k) => Math.abs(Math.sin(phis[k]! * D)) < 1e-6), hint: ({ rc, l }) => [note([rc + l + 2.4, rc - 2.0], 'that locks slider drive', 15)] },
    { test: (p, { oks }) => p.some((k) => !oks[k]), hint: ({ rc, l }) => [note([rc + l + 2.4, rc - 2.0], 'check the rod angle', 15)] },
  ],
});

const scAngle = defineProbe<{ rc: number; l: number; e: number }, number>({
  id: 'jacobian.slider-crank-singularity/dead-angle', concept: 'jacobian.slider-crank-singularity', pattern: 'set-value', prompt: 'Slider drives: set the crank’s dead angle.', difficulty: 3,
  generate: (r) => ({ rc: r.pick([1, 1.5]), l: r.pick([2, 2.5, 3]), e: r.pick([0.5, 0.8, 1]) }),
  scene: ({ rc, l, e }) => {
    const m = scPose(rc, l, e, 60)!, v = fitView([[-rc - 0.4, -rc - 0.3], [rc + l + 0.9, rc + 0.5]], 2.0, 0.6);
    return scene2(v, rail(0.6, rc + l + 0.9, e), seg([0, 0], [rc + l + 0.9, 0], 'fixed', 1, true), seg([rc + l + 0.7, 0], [rc + l + 0.7, e], 'fixed', 2), txt([rc + l + 0.95, e / 2], 'e', 'given', 15), ...scEls(m, 'given', 0.5), circ([0, 0], rc, 'fixed', true), ...curl([0, 0], 0.6, 0, 60, 'fixed', 'φ'),
      txt([v[0] + 1.4, v[3] - 0.45], `crank r = ${n(rc)}`, 'given', 14), txt([v[0] + 1.4, v[3] - 0.95], `rod l = ${n(l)}`, 'given', 14), txt([v[0] + 1.4, v[3] - 1.45], `offset e = ${n(e)}`, 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 90, step: 1, start: 60, display: 'slider' }),
  truth: ({ rc, l, e }) => cl(Math.asin(e / (rc + l)) / D),
  tolerance: 2.5,
  reveal: ({ rc, l, e }) => { const ph = Math.asin(e / (rc + l)) / D; return [...scEls(scPose(rc, l, e, ph)!, 'truth'), truthText([rc + l - 0.6, -0.6], `φ ≈ ${n(ph, 1)}°`, 18)]; },
  hints: ({ rc, l, e }) => {
    const m = scPose(rc, l, e, Math.asin(e / (rc + l)) / D)!, v = fitView([[-rc - 0.4, -rc - 0.3], [rc + l + 0.9, rc + 0.5]], 2.0, 0.6), x = v[2] - 1.5;
    return [
      [ring([0, 0], 0.35), ring([rc + l, e], 0.45)],
      [note([x, v[3] - 0.45], 'O, B, C aligned', 14)],
      [circ([0, 0], rc + l, 'hint', true), note([x, v[3] - 0.95], 'reach r + l', 14)],
      [seg([0, 0], m.C, 'hint', 2, true), note([x, v[3] - 1.45], 'rise e over r + l', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { l, e }) => Math.abs(p - Math.asin(e / l) / D) < 1.5, hint: () => [note([0, -0.7], 'use r + l', 14)] },
    { test: (p) => p < 1.5, hint: () => [note([0, -0.7], 'offset tilts the line', 14)] },
  ],
});
P.push(scDrag, scPick, scAngle);

// ═════════════ 23. planar arm tip Jacobian ═════════════
const paVel = defineProbe<{ L: number[]; q: number[] }, V2>({
  id: 'jacobian.planar-arm-jacobian/joint2-velocity', concept: 'jacobian.planar-arm-jacobian', pattern: 'place-vector', prompt: 'Only joint 2 turns: draw the tip velocity.', difficulty: 2,
  generate: (r) => ({ L: r.pick(ARM_L), q: [r.pick([0, 15, 30]), r.pick([50, 70, 90, 110, -60, -80])] }),
  scene: ({ L, q }) => {
    const { pts, tip } = fk(L, q), e = pts[1]!, v = paView(L, q);
    return scene2(v, grid(1), arm(pts), ...rateCurl(e, 1, 'accent', 'θ̇₂ = 1', 0.45), txt([v[0] + 1.6, v[3] - 0.5], 'joint 1 locked', 'given', 15), txt([v[0] + 1.6, v[3] - 1.05], 'arrow = ½ speed', 'given', 15), pt(tip, 'given', 'tip', 5));
  },
  widget: ({ L, q }) => { const { pts, tip } = fk(L, q); return { k: 'vector', from: tip, start: clP(addP(tip, mulP(unitP(subP(tip, pts[1]!)), 0.8))), snap: 0.05 }; },
  truth: ({ L, q }) => { const { pts, tip } = fk(L, q); return clP(addP(tip, mulP(perpP(subP(tip, pts[1]!)), VS))); },
  tolerance: 0.25,
  reveal: ({ L, q }) => { const { pts, tip } = fk(L, q); return [truthArrow(tip, addP(tip, mulP(perpP(subP(tip, pts[1]!)), VS)), 'v')]; },
  hints: ({ L, q }) => {
    const { pts, tip } = fk(L, q), e = pts[1]!, v = paView(L, q), x = v[2] - 1.6;
    return [
      [ring(e, 0.35), ring(tip, 0.35)],
      [circ(e, L[1]!, 'hint', true), note([x, v[3] - 0.5], 'tip circles elbow', 15)],
      [note([x, v[3] - 1.05], `speed = ${n(L[1]!)} × 1`, 15)],
      [seg(e, tip, 'hint', 2, true), note([x, v[3] - 1.6], 'turn it +90°', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { L, q }) => { const { tip } = fk(L, q); return dst(p, addP(tip, mulP(perpP(tip), VS))) < 0.3; }, hint: ({ L, q }) => [note([paView(L, q)[2] - 1.6, paView(L, q)[3] - 2.15], 'that is joint 1', 15)] },
    { test: (p, { L, q }) => { const { pts, tip } = fk(L, q); return dst(p, subP(tip, mulP(perpP(subP(tip, pts[1]!)), VS))) < 0.3; }, hint: ({ L, q }) => [note([paView(L, q)[2] - 1.6, paView(L, q)[3] - 2.15], 'positive turns counter-clockwise', 15)] },
    { test: (p, { L, q }) => { const { pts, tip } = fk(L, q); return lineDiff(angOf(subP(p, tip)), angOf(subP(tip, pts[1]!))) < 20; }, hint: ({ L, q }) => [note([paView(L, q)[2] - 1.6, paView(L, q)[3] - 2.15], 'turning can’t stretch it', 15)] },
  ],
});
function paView(L: number[], q: number[]) { const { pts, tip } = fk(L, q); return fitView([...pts, addP(tip, [1.4, 1.4]), addP(tip, [-1.4, -1.4]), [-1, -0.8]], 2.0, 0.6); }

const XU2 = 60;
const paDet = defineProbe<{ L: number[] }, number[]>({
  id: 'jacobian.planar-arm-jacobian/det-vs-elbow', concept: 'jacobian.planar-arm-jacobian', pattern: 'sketch-curve', prompt: 'Sketch det J as the elbow turns once.', difficulty: 3,
  generate: (r) => ({ L: r.pick([[2, 1], [2, 1], [1.5, 1], [2, 1.5]]) }),
  scene: ({ L }) => scene2([-1.4, -3.7, 12.2, 3.7], { k: 'arrow', from: [0, 0], to: [6.5, 0], role: 'fixed', width: 1.5 }, { k: 'arrow', from: [0, -3.4], to: [0, 3.5], role: 'fixed', width: 1.5 },
    txt([6.5, -0.35], 'θ₂', 'fixed', 15), txt([-0.45, 3.4], 'det J', 'fixed', 15),
    ...ticks([[1.5, '90°'], [3, '180°'], [4.5, '270°'], [6, '360°']]), ...yticks([[-3, '−3'], [-2, '−2'], [-1, '−1'], [1, '1'], [2, '2'], [3, '3']]),
    txt([9.4, 3.0], `l₁ = ${n(L[0]!)}, l₂ = ${n(L[1]!)}`, 'given', 18), txt([9.0, 1.4], 'det', 'given', 18), mat([9.6, 1.4], [['∂x/∂θ₁', '∂x/∂θ₂'], ['∂y/∂θ₁', '∂y/∂θ₂']], 'given', 30)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: -3.4, yMax: 3.4 }),
  truth: ({ L }) => samples((x) => L[0]! * L[1]! * Math.sin(x * XU2 * D), 0, 6, 25),
  tolerance: 0.45,
  reveal: ({ L }) => [{ k: 'curve', f: (x) => L[0]! * L[1]! * Math.sin(x * XU2 * D), from: 0, to: 6, role: 'truth', width: 3 }, truthText([9.4, -1.0], 'l₁ l₂ sin θ₂', 18)],
  hints: ({ L }) => {
    const m = L[0]! * L[1]!;
    return [
      [ring([0, 0], 0.25), ring([3, 0], 0.25), ring([6, 0], 0.25), note([9.4, -1.0], 'straight, folded, straight', 15)],
      [note([9.4, -1.6], 'zero at those', 15)],
      [seg([0, m], [6, m], 'hint', 1.5, true), seg([0, -m], [6, -m], 'hint', 1.5, true), note([9.4, -2.2], `peak ±${n(m)}`, 15)],
      [pt([1.5, m], 'hint', '90°', 6), note([9.4, -2.8], 'sign flips past 180°', 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p[18]! > 0.5, hint: () => [note([4.5, 2.6], 'past 180°: sign flips', 15)] },
    { test: (p) => Math.abs(p[0]!) > 0.8 || Math.abs(p[12]!) > 0.8, hint: () => [note([3, 2.6], 'straight or folded: zero', 15)] },
  ],
});

const PA_SING = [0, 180, 0];
const PA_FREE = [90, 45, 135, -60, 30, 120];
const paPick = defineProbe<{ L: number[]; q1s: number[]; t2s: number[] }, number[]>({
  id: 'jacobian.planar-arm-jacobian/stuck-poses', concept: 'jacobian.planar-arm-jacobian', pattern: 'pick-picture', prompt: 'Pick poses where the tip loses a direction.', difficulty: 2,
  generate: (r) => {
    const k = r.int(1, 2), t2s = r.shuffle([...r.shuffle([...PA_SING]).slice(0, k), ...r.shuffle([...PA_FREE]).slice(0, 4 - k)]);
    return { L: r.pick(ARM_L), q1s: t2s.map(() => r.pick([0, 10, 20, 30])), t2s };
  },
  scene: ({ L }) => scene2(VMAIN, grid(1), arm(fk(L, [20, 60]).pts, 'fixed', { opacity: 0.4 }), txt([-3, 2.6], `links ${n(L[0]!)} and ${n(L[1]!)}`, 'given', 16), txt([-3, 1.9], 'both joints free', 'given', 15)),
  widget: ({ L, q1s, t2s }) => ({ k: 'pick', options: t2s.map((t2, i) => card(VCARD, grid(1), arm(fk(L, [q1s[i]!, t2]).pts))) }),
  truth: ({ t2s }) => t2s.map((t, k) => (Math.abs(Math.sin(t * D)) < 1e-9 ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5.5, 2.6], 'θ₂ = 0° or 180°', 18)],
  hints: ({ L }) => {
    const e = fk(L, [20, 60]).pts[1]!;
    return [
      [ring(e, 0.45)],
      [note([5.5, 2.6], 'det = l₁l₂ sin θ₂', 15)],
      [note([5.5, 2.0], 'only θ₂ matters', 15)],
      [note([5.5, 1.4], 'sin θ₂ = 0 when?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { t2s }) => p.some((k) => Math.abs(Math.sin(t2s[k]! * D)) > 1e-9), hint: () => [note([5.5, 0.8], 'bent arms move freely', 15)] },
    { test: (p, { t2s }) => t2s.some((t, k) => t === 180 && !p.includes(k)), hint: () => [note([5.5, 0.8], 'folded back counts too', 15)] },
  ],
});
P.push(paVel, paDet, paPick);

// ═════════════ 24. legs push only along their lines ═════════════
const lfGeo = (s: number) => { const A = mulP(u(s), 2.4); return { A, v: fitView([[0, -0.4], A, addP(A, [2.4, 2.4]), addP(A, [-2.4, -2.2])], 2.0, 0.5) }; };
const lfBody = (A: V2, s: number): El2 => seg(addP(A, mulP(u(s + 115), 1.3)), addP(A, mulP(u(s + 115), -1.3)), 'fixed', 9);
const lfDraw = defineProbe<{ s: number; f: number; push: boolean }, V2>({
  id: 'jacobian.leg-force-line/draw-leg-force', concept: 'jacobian.leg-force-line', pattern: 'place-vector', prompt: 'Draw the leg’s force on the platform.', difficulty: 2,
  generate: (r) => ({ s: r.pick([50, 65, 80, 100, 115, 130]), f: r.pick([1, 1.5, 2]), push: r() < 0.5 }),
  scene: ({ s, f, push }) => {
    const { A, v } = lfGeo(s);
    return scene2(v, grid(1), lfBody(A, s), ...legEls([0, 0], s, 2.4), txt([v[0] + 1.5, v[3] - 0.5], `${push ? 'push' : 'pull'} ${n(f)}`, 'accent', 17), txt([v[0] + 1.5, v[3] - 1.1], 'pivots free', 'given', 15), txt([v[0] + 1.5, v[3] - 1.7], 'arrow = force', 'given', 15));
  },
  widget: ({ s }) => { const { A } = lfGeo(s); return { k: 'vector', from: A, start: clP(addP(A, mulP(u(s + 90), 1))), snap: 0.1 }; },
  truth: ({ s, f, push }) => { const { A } = lfGeo(s); return clP(addP(A, mulP(u(s), push ? f : -f))); },
  tolerance: 0.25,
  reveal: ({ s, f, push }) => { const { A } = lfGeo(s); return [truthArrow(A, addP(A, mulP(u(s), push ? f : -f)), 'F'), seg([0, 0], addP(A, mulP(u(s), 2.2)), 'truth', 1.5, true)]; },
  hints: ({ s }) => {
    const { A, v } = lfGeo(s), x = v[2] - 1.6;
    return [
      [ring([0, 0], 0.35), ring(A, 0.35)],
      [note([x, v[3] - 0.5], 'pivots: no torque', 15)],
      [note([x, v[3] - 1.1], 'line through pivots', 15)],
      [seg(A, addP(A, mulP(u(s), 2.2)), 'hint', 1.5, true), note([x, v[3] - 1.7], 'push: away', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => { const { A } = lfGeo(s); return lenP(subP(p, A)) > 0.3 && lineDiff(angOf(subP(p, A)), s + 90) < 25; }, hint: ({ s }) => [note([lfGeo(s).v[2] - 1.6, lfGeo(s).v[3] - 2.3], 'pivots pass no sideways', 15)] },
    { test: (p, { s, f, push }) => { const { A } = lfGeo(s); return dst(p, addP(A, mulP(u(s), push ? -f : f))) < 0.3; }, hint: ({ s, push }) => [note([lfGeo(s).v[2] - 1.6, lfGeo(s).v[3] - 2.3], push ? 'a push points away' : 'a pull points back', 15)] },
  ],
});

type LW = 'push' | 'pull' | 'across' | 'oblique' | 'torque' | 'both';
const LW_ALL: LW[] = ['push', 'pull', 'across', 'oblique', 'torque', 'both'];
const lwOk = (w: LW) => w === 'push' || w === 'pull';
/** The load drawn on a card: arrows at the top pivot A and/or a torque curl. */
const lwEls = (A: V2, s: number, w: LW): El2[] => [
  ...(w === 'push' || w === 'both' ? [arr(A, addP(A, mulP(u(s), 1.1)), 'accent', undefined, 3.5)] : []),
  ...(w === 'pull' ? [arr(A, addP(A, mulP(u(s), -1.1)), 'accent', undefined, 3.5)] : []),
  ...(w === 'across' ? [arr(A, addP(A, mulP(u(s - 90), 1.1)), 'accent', undefined, 3.5)] : []),
  ...(w === 'oblique' ? [arr(A, addP(A, mulP(u(s - 45), 1.1)), 'accent', undefined, 3.5)] : []),
  ...(w === 'torque' || w === 'both' ? rateCurl(A, 1.2, 'accent', undefined, 0.55) : []),
];
const lfChoice = defineProbe<{ s: number; opts: LW[] }, number[]>({
  id: 'jacobian.leg-force-line/which-wrench', concept: 'jacobian.leg-force-line', pattern: 'pick-picture', prompt: 'Pick every load one leg can apply.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const opts = r.shuffle([...LW_ALL]).slice(0, 4);
      if (opts.some(lwOk) && !opts.every(lwOk)) return { s: r.pick([60, 75, 105, 120]), opts };
    }
  },
  scene: ({ s }) => {
    const A = mulP(u(s), 2.4);
    return scene2([-6.2, -0.7, 6.2, 3.7], lfBody(A, s), ...legEls([0, 0], s, 2.4), txt(addP([0, 0], [0.9, -0.3]), 'pivot', 'given', 14), txt(addP(A, [0.9, 0.5]), 'pivot', 'given', 14), txt(addP(mulP(u(s), 0.5), [-0.9, 0]), 'slide', 'given', 14),
      txt([-4.4, 3.0], 'motor in slide', 'accent', 15), txt([-4.4, 2.4], 'one leg only', 'given', 15), txt([-4.4, 1.8], 'arrow, curl: load', 'given', 14));
  },
  widget: ({ s, opts }) => {
    const A = mulP(u(s), 2.4);
    return { k: 'pick', options: opts.map((w) => card([-4.0, -0.5, 4.0, 3.7], lfBody(A, s), ...legEls([0, 0], s, 2.4, 'fixed'), ...lwEls(A, s, w))) };
  },
  truth: ({ opts }) => opts.map((w, k) => (lwOk(w) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ s }) => {
    const A = mulP(u(s), 2.4);
    return [seg(mulP(u(s), -0.4), addP(A, mulP(u(s), 1.6)), 'truth', 1.5, true), truthArrow(A, addP(A, mulP(u(s), 1.1)), 'push'), truthArrow(A, addP(A, mulP(u(s), -1.1)), 'pull'), truthText([4.4, 3.0], 'only along leg', 16)];
  },
  hints: ({ s }) => {
    const A = mulP(u(s), 2.4);
    return [
      [ring([0, 0], 0.35), ring(A, 0.35)],
      [note([4.4, 3.0], 'pivots: no torque', 15)],
      [note([4.4, 2.4], 'slide works lengthwise', 15), seg(mulP(u(s), -0.4), addP(A, mulP(u(s), 1.6)), 'hint', 1.5, true)],
      [nudge(A, addP(A, mulP(u(s), 0.9))), nudge(A, addP(A, mulP(u(s), -0.9))), note([4.4, 1.8], 'either way?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => p.some((k) => opts[k] === 'torque' || opts[k] === 'both'), hint: () => [note([4.4, 1.2], 'free pivots pass no torque', 15)] },
    { test: (p, { opts }) => p.some((k) => opts[k] === 'across' || opts[k] === 'oblique'), hint: () => [note([4.4, 1.2], 'slide pushes lengthwise only', 15)] },
    { test: (p, { opts }) => opts.includes('pull') && !p.some((k) => opts[k] === 'pull'), hint: () => [note([4.4, 0.6], 'a leg can pull too', 15)] },
  ],
});

const LF_TXT: Record<Lay, string> = { flat: 'one shared plane', point: 'one shared point', parallel: 'all legs parallel', raised: 'legs spread out' };
const LF_H3: Record<Lay, string> = { flat: 'loads stay in-plane', point: 'zero torque there', parallel: 'forces all vertical', raised: 'nothing shared' };
const lfCount = defineProbe<{ kind: Lay; psi: number }, number>({
  id: 'jacobian.leg-force-line/wrench-dimension', concept: 'jacobian.leg-force-line', pattern: 'count', prompt: 'How many independent loads can the legs make?', difficulty: 3,
  generate: (r) => ({ kind: r.pick<Lay>(['flat', 'flat', 'point', 'parallel', 'raised']), psi: r.pick([0, 10, -10]) }),
  scene: ({ kind, psi }) => scene3([...stewEls(stew(kind, psi)), hudT(CAM_S, -0.75, 0.85, 'six legs'), hudT(CAM_S, -0.75, 0.72, LF_TXT[kind], 'accent')], CAM_S),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ kind, psi }) => legRank(stew(kind, psi)),
  reveal: ({ kind, psi }) => [hudT(CAM_S, 0.6, -0.8, `dimension ${legRank(stew(kind, psi))}`, 'truth')],
  hints: ({ kind, psi }) => [
    [ring3(legMid(stew(kind, psi)), 0.3), hudN(CAM_S, 0.85, 'each leg: a line')],
    [hudN(CAM_S, 0.72, 'at most six')],
    [hudN(CAM_S, 0.59, LF_H3[kind])],
    [hudN(CAM_S, 0.46, 'count what survives')],
  ],
  misconceptions: [
    { test: (p, { kind }) => kind !== 'raised' && p === 6, hint: () => [hudN(CAM_S, 0.33, 'special layout loses some')] },
    { test: (p, { kind }) => kind !== 'raised' && p < 3, hint: () => [hudN(CAM_S, 0.33, 'three directions survive here')] },
    { test: (p, { kind }) => kind === 'raised' && p < 6, hint: () => [hudN(CAM_S, 0.33, 'nothing lines up here')] },
  ],
});
P.push(lfDraw, lfChoice, lfCount);

// ═════════════ 25. numerical inverse kinematics ═════════════
const inv2 = (J: readonly (readonly number[])[]) => { const d = J[0]![0]! * J[1]![1]! - J[0]![1]! * J[1]![0]!; return [[J[1]![1]! / d, -J[0]![1]! / d], [-J[1]![0]! / d, J[0]![0]! / d]]; };
/** One plain Newton step on the two-link tip map (angles in degrees). */
const nDq = (L: number[], q: number[], x: V2): V2 => { const dq = applyJ(inv2(jac2(L, q)), subP(x, fk(L, q).tip)); return [dq[0] / D, dq[1] / D]; };
const nStep = (L: number[], q: number[], x: V2): number[] => { const d = nDq(L, q, x); return [cl(q[0]! + d[0]), cl(q[1]! + d[1])]; };
const gapOf = (L: number[], q: number[], x: V2) => dst(fk(L, q).tip, x);
const NIK_OPT = ['lands exactly', 'gets closer', 'moves away'];
const nikView = (L: number[], q: number[], x: V2) => fitView([...fk(L, q).pts, x, [x[0], x[1] + 0.5]], 2.8, 0.9);
const nikStep = defineProbe<{ L: number[]; q: number[]; x: V2; away: boolean }, number>({
  id: 'jacobian.numerical-ik/one-step', concept: 'jacobian.numerical-ik', pattern: 'pick-picture', prompt: 'One Jacobian step: what happens to the gap?', difficulty: 3,
  generate: (r) => {
    const want = r() < 0.35;
    for (;;) {
      const L = r.pick([[2, 1.5], [2, 1.2], [1.8, 1.5]]), q = [r.int(0, 6) * 10, r.sign() * r.int(2, 12) * 10], qs = [q[0]! + r.int(-4, 4) * 10, q[1]! + r.int(-5, 5) * 10];
      const x = clP(fk(L, qs).tip), g0 = gapOf(L, q, x), g1 = gapOf(L, nStep(L, q, x), x);
      if (g0 < 0.8 || g0 > 3 || g1 < 0.1) continue;
      if (want ? g1 > 1.2 * g0 : g1 < 0.7 * g0) return { L, q, x, away: want };
    }
  },
  scene: ({ L, q, x }) => {
    const { pts, tip } = fk(L, q), v = nikView(L, q, x);
    return scene2(v, grid(1), arm(pts), pt(x, 'accent', 'target', 7), seg(tip, x, 'fixed', 1.5, true), txt(lerpP(tip, x, 0.5), `gap ${n(gapOf(L, q, x), 1)}`, 'given', 14),
      txt([v[0] + 1.6, v[3] - 0.5], 'one plain step', 'given', 15), txt([v[0] + 1.6, v[3] - 1.05], 'Δθ = J⁻¹ e', 'given', 16));
  },
  widget: () => ({ k: 'choice', options: NIK_OPT.map((s) => textCard(s, 26)) }),
  truth: ({ away }) => (away ? 2 : 1),
  reveal: ({ L, q, x }) => { const q1 = nStep(L, q, x), v = nikView(L, q, x); return [arm(fk(L, q1).pts, 'truth', { opacity: 0.7 }), truthText([v[2] - 1.8, v[1] + 0.5], `new gap ${n(gapOf(L, q1, x), 2)}`, 16)]; },
  hints: ({ L, q, x }) => {
    const { tip } = fk(L, q), v = nikView(L, q, x), xx = v[2] - 1.8, d = nDq(L, q, x);
    return [
      [ring(tip, 0.35), ring(x, 0.35)],
      [note([xx, v[3] - 0.5], 'step is linear', 15)],
      [note([xx, v[3] - 1.05], 'joints swing arcs', 15)],
      [note([xx, v[3] - 1.6], `Δθ₁ = ${n(d[0], 0)}°`, 15), note([xx, v[3] - 2.1], `Δθ₂ = ${n(d[1], 0)}°`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 0, hint: ({ L, q, x }) => [note([nikView(L, q, x)[2] - 1.8, nikView(L, q, x)[3] - 2.65], 'arcs miss the line', 15)] },
    { test: (p, { away }) => away && p === 1, hint: ({ L, q, x }) => [note([nikView(L, q, x)[2] - 1.8, nikView(L, q, x)[3] - 2.65], 'huge step overshoots', 15)] },
    { test: (p, { away }) => !away && p === 2, hint: ({ L, q, x }) => [note([nikView(L, q, x)[2] - 1.8, nikView(L, q, x)[3] - 2.65], 'modest step: nearly linear', 15)] },
  ],
});

/** Gaps of repeated plain steps: g₀ … g₆. */
const nikGaps = (L: number[], q: number[], x: V2) => { const g: number[] = []; let qq = q; for (let k = 0; k <= 6; k++) { g.push(gapOf(L, qq, x)); qq = nStep(L, qq, x); } return g; };
const NY = 2; // plot units per unit of gap
const nikInterp = (g: number[], t: number) => { const k = Math.min(Math.floor(t), 5), f = t - k; return g[k]! * (1 - f) + g[k + 1]! * f; };
const nikSketch = defineProbe<{ L: number[]; q: number[]; x: V2 }, number[]>({
  id: 'jacobian.numerical-ik/gap-vs-steps', concept: 'jacobian.numerical-ik', pattern: 'sketch-curve', prompt: 'Sketch the gap over repeated Jacobian steps.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const L = r.pick([[2, 1.5], [2, 1.2], [1.8, 1.5]]), q = [r.int(0, 6) * 10, r.sign() * r.int(5, 11) * 10], qs = [q[0]! + r.sign() * r.int(1, 3) * 10, q[1]! + r.sign() * r.int(1, 3) * 10];
      const x = clP(fk(L, qs).tip), g = nikGaps(L, q, x);
      if (g[0]! >= 0.8 && g[0]! <= 1.6 && g[1]! < 0.35 * g[0]! && g[6]! < 0.01) return { L, q, x };
    }
  },
  scene: ({ L, q, x }) => scene2([-0.9, -0.75, 9.9, 4.75], ...axes2(0, 6.5, 0, 4.4, 'step', 'gap'), ...ticks([[1, '1'], [2, '2'], [3, '3'], [4, '4'], [5, '5'], [6, '6']]), ...yticks([[2, '1'], [4, '2']]),
    txt([8.2, 3.8], 'good first guess', 'given', 15), txt([8.2, 3.2], `start gap ${n(gapOf(L, q, x), 2)}`, 'given', 15), txt([8.2, 2.6], 'plain steps', 'given', 15)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 4.2 }),
  truth: ({ L, q, x }) => { const g = nikGaps(L, q, x); return samples((t) => NY * nikInterp(g, t), 0, 6, 25); },
  tolerance: 0.4,
  reveal: ({ L, q, x }) => { const g = nikGaps(L, q, x); return [poly(g.map((y, k): V2 => [k, cl(NY * y)]), 'truth', false, 3, false), { k: 'dots', pts: g.map((y, k): V2 => [k, cl(NY * y)]), role: 'truth', size: 5 }]; },
  hints: ({ L, q, x }) => {
    const g = nikGaps(L, q, x);
    return [
      [ring([0, NY * g[0]!], 0.25), note([1.0, NY * g[0]! + 0.35], 'start here', 14)],
      [note([8.2, 2.0], 'shrinks each step', 15)],
      [note([8.2, 1.4], 'new ≈ old²', 15)],
      [pt([1, cl(NY * g[1]!)], 'hint', 'after one', 6)],
    ];
  },
  misconceptions: [
    { test: (p) => p[24]! > 0.6, hint: () => [note([4.5, 3.6], 'it reaches the target', 15)] },
    { test: (p, { L, q, x }) => p[8]! > NY * 0.5 * nikGaps(L, q, x)[0]!, hint: () => [note([4.5, 3.6], 'falls faster than steady', 15)] },
  ],
});

const nikNear = defineProbe<{ L: number[]; q: number[]; x: V2; poses: number[][]; answer: number }, number>({
  id: 'jacobian.numerical-ik/near-straight', concept: 'jacobian.numerical-ik', pattern: 'pick-picture', prompt: 'Nearly straight: where does one plain step land?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const L = r.pick([[2, 1.5], [2, 1.2], [1.8, 1.5]]), s = r.sign(), q = [r.pick([0, 10, 20]), s * r.pick([6, 8, 10])], tip = fk(L, q).tip;
      const x = clP(mulP(tip, 1 - r.pick([0.04, 0.05, 0.06, 0.07]))), qn = nStep(L, q, x), ik = twoLinkIK(L[0]!, L[1]!, x[0], x[1], s > 0);
      if (!ik) continue;
      const qe = [cl(ik[0] / D), cl(ik[1] / D)], dn = Math.abs(qn[1]! - q[1]!);
      if (dn < 60 || dn > 140 || gapOf(L, qn, x) < 0.8) continue;
      const tiny = [q[0]!, q[1]! + s * 4], opp = [cl(2 * q[0]! - qn[0]!), cl(-qn[1]!)];
      const sh = shuffled(r, qn, [qe, tiny, opp]);
      return { L, q, x, poses: sh.options, answer: sh.answer };
    }
  },
  scene: ({ L, q, x }) => { const v = fitView([...fk(L, q).pts, x, [0, -1.2], [0, 1.6]], 2.8, 0.7); return scene2(v, grid(1), arm(fk(L, q).pts), pt(x, 'accent', 'target', 7), txt([v[0] + 1.7, v[3] - 0.5], 'arm nearly straight', 'given', 15), txt([v[0] + 1.7, v[3] - 1.05], 'one plain step', 'given', 15)); },
  widget: ({ L, x, poses }) => { const v = fitView([...poses.flatMap((p) => fk(L, p).pts), x], 1.9, 0.5); return { k: 'choice', options: poses.map((p) => card(v, grid(1), pt(x, 'fixed', undefined, 6), arm(fk(L, p).pts))) }; },
  truth: ({ answer }) => answer,
  reveal: ({ L, poses, answer }) => [arm(fk(L, poses[answer]!).pts, 'truth', { opacity: 0.7 }), truthText([-1.5, -0.8], 'overshoots wildly', 16)],
  hints: ({ L, q, x }) => {
    const e = fk(L, q).pts[1]!, v = fitView([...fk(L, q).pts, x, [0, -1.2], [0, 1.6]], 2.8, 0.7), xx = v[2] - 1.8;
    return [
      [ring(e, 0.4)],
      [note([xx, v[3] - 0.5], 'det J ≈ 0', 15)],
      [note([xx, v[3] - 1.05], 'J⁻¹ is huge', 15)],
      [note([xx, v[3] - 1.6], 'giant Δθ₂ needed', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { poses, x, L }) => gapOf(L, poses[p]!, x) < 0.05, hint: ({ L, q, x }) => [note([fitView([...fk(L, q).pts, x, [0, -1.2], [0, 1.6]], 2.8, 0.7)[2] - 1.8, 0], 'one step isn’t exact', 15)] },
    { test: (p, { poses, q }) => Math.abs(poses[p]![1]! - q[1]!) < 5, hint: ({ L, q, x }) => [note([fitView([...fk(L, q).pts, x, [0, -1.2], [0, 1.6]], 2.8, 0.7)[2] - 1.8, 0], 'near singular: steps explode', 15)] },
    { test: (p, { poses, q }) => Math.sign(poses[p]![1]!) !== Math.sign(q[1]!), hint: ({ L, q, x }) => [note([fitView([...fk(L, q).pts, x, [0, -1.2], [0, 1.6]], 2.8, 0.7)[2] - 1.8, 0], 'it bends the same way', 15)] },
  ],
});
P.push(nikStep, nikSketch, nikNear);
