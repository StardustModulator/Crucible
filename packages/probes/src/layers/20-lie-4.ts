// Lie groups, part 4: metrics and volumes on Lie groups (Appendix A.3).
// Pull-backs, left/right/bi-invariance, the forms β·(v·ω) + γ·(ω·ω) on SE(3), the reciprocal (hyperbolic)
// and Killing forms, frame-free screw attributes, constraint wrenches and subgroups, frame-dependence of
// σ_min versus det J, volume forms and their pull-backs, the bi-invariant volume of SE(3), and work volume.
// Pictures: planar poses as frames, twists as spin axes (a dot with a curl) and slide arrows, metrics as
// unit ellipses, volumes as shaded boxes. Given rates / forms are violet (accent); the guess is red.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3, scramble,
  truthPoint, truthArrow, truthText, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type ProbeDef, type Rng, type Pose2,
} from '../kit.ts';
import {
  cross, dot, norm, mul, mulV, homog, rotZ, rotX, rotY, identity, det, svd, hat, angleDiff, wrap, type Mat,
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
const dot2 = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const rot2v = (a: V2, t: number): V2 => [Math.cos(t) * a[0] - Math.sin(t) * a[1], Math.sin(t) * a[0] + Math.cos(t) * a[1]];
const perp = (a: V2): V2 => [-a[1], a[0]];
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const dist2 = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const xs = (a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => a + ((b - a) * i) / (k - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const near = (a: number, b: number, e = 1e-6) => Math.abs(a - b) < e;
/** Rejection sampling with a cap: the last attempt is returned if nothing passes. */
function tryGen<T>(r: Rng, make: () => T, ok: (x: T) => boolean, cap = 80): T {
  let x = make();
  for (let k = 0; k < cap && !ok(x); k++) x = make();
  return x;
}
const letter = (j: number) => String.fromCharCode(65 + j);
const pickMarks = (oks: readonly boolean[]) => oks.map((o, j) => `${letter(j)}${o ? '✓' : '✗'}`).join('  ');

const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, dash = false, closed = false, fill = false): El2 =>
  ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}), ...(closed ? { closed } : {}), ...(fill ? { fill } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', width = 2, dash = false, fill = false): El2 => ({ k: 'circle', c, r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcR = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', dash = false, label?: string): El2 => ({ k: 'arc', c, r, a0, a1, role, ...(dash ? { dash } : {}), ...(label ? { label } : {}) });
const rectP = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'accent', fill = true, width = 1.5): El2 => poly(rectP(x0, y0, x1, y1), role, width, false, true, fill);
const grid = (labels = 0): El2 => ({ k: 'grid', step: 1, role: 'fixed', ...(labels ? { labels } : {}) });
const fr = (p: Pose2, role: Role = 'given', label?: string, len = 0.9, dash = false): El2 => ({ k: 'frame', pose: p, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const card = (view: Box4, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 22, role: Role = 'given'): Scene2 => card([-2.4, -1.1, 2.4, 1.1], txt([0, 0], s, size, role));
const pose = (tDeg: number, x: number, y: number): Pose2 => ({ t: tDeg * DEG, x, y });
/** A closed ellipse with semi-axes a (along angle `rot`) and b. */
const ellPts = (c: V2, a: number, b: number, rot: number, N = 48): V2[] =>
  xs(0, 2 * PI, N + 1).slice(0, N).map((s) => c2(add2(c, rot2v([a * Math.cos(s), b * Math.sin(s)], rot))));
const ell = (c: V2, a: number, b: number, rot: number, role: Role = 'accent', width = 2.5, dash = false, fill = false): El2 =>
  poly(ellPts(c, a, b, rot), role, width, dash, true, fill);
/** A curled arrow about c (counter-clockwise for s > 0). */
function spin(c: V2, s: number, role: Role = 'accent', r = 0.5, label?: string): El2[] {
  if (Math.abs(s) < 1e-9) return [];
  const a0 = 0.25 * PI, a1 = a0 + Math.sign(s) * 1.5 * PI, back = a1 - Math.sign(s) * 0.35;
  return [arcR(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(c2(add2(c, mul2(u2(back), r))), c2(add2(c, mul2(u2(a1), r))), role, undefined, 2.5),
    ...(label ? [txt([c[0], c[1] + r + 0.3], label, 14, role)] : [])];
}
/** A spin axis seen end-on: a ringed dot (out of the page) with a curl. */
const axisDot = (c: V2, s: number, role: Role = 'accent', r = 0.45, label?: string): El2[] =>
  [circ(c, 0.13, role, 2), pt(c, role, undefined, 3), ...spin(c, s, role, r, label)];
/** A bracketed matrix drawn from text cells, centred on `at` (so hints can box single entries). */
function bmat(at: V2, rows: readonly (readonly string[])[], cw = 0.7, ch = 0.5, role: Role = 'given', size = 17): El2[] {
  const R = rows.length, C = rows[0]!.length, w = C * cw, h = R * ch, x0 = at[0] - w / 2, y1 = at[1] + h / 2, y0 = at[1] - h / 2, t = 0.12;
  const out: El2[] = [poly([[x0 + t, y1], [x0, y1], [x0, y0], [x0 + t, y0]], role, 1.6), poly([[x0 + w - t, y1], [x0 + w, y1], [x0 + w, y0], [x0 + w - t, y0]], role, 1.6)];
  rows.forEach((row, i) => row.forEach((s, j) => out.push(txt(bcell(at, R, C, i, j, cw, ch), s, size, role))));
  return out;
}
const bcell = (at: V2, R: number, C: number, i: number, j: number, cw = 0.7, ch = 0.5): V2 => [at[0] - (C * cw) / 2 + (j + 0.5) * cw, at[1] + (R * ch) / 2 - (i + 0.5) * ch];
const tup = (v: readonly number[]) => `(${v.map((x) => n(x)).join(', ')})`;
const sgnTxt = (x: number) => (x > 0 ? `+${n(x)}` : n(x));

// planar poses
const org = (a: Pose2): V2 => [a.x, a.y];
const cmp = (a: Pose2, b: Pose2): Pose2 => { const q = rot2v([b.x, b.y], a.t); return { t: wrap(a.t + b.t), x: cl(a.x + q[0]), y: cl(a.y + q[1]) }; };

// 3D
const v3c = (x: readonly number[]): V3 => [cl(x[0]!), cl(x[1]!), cl(x[2]!)];
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sc3 = (a: V3, k: number): V3 => [a[0] * k, a[1] * k, a[2] * k];
const T3 = (at: V3, text: string, role: Role = 'given', size = 15): El3 => ({ k: 'text3', at, text, role, size });
const A3 = (from: V3, to: V3, role: Role = 'accent', label?: string, width?: number): El3 => ({ k: 'arrow3', from, to, role, ...(label ? { label } : {}), ...(width ? { width } : {}) });
const S3 = (a: V3, b: V3, role: Role = 'given', width?: number): El3 => ({ k: 'segment3', a, b, role, ...(width ? { width } : {}) });
const floor3 = (size = 4): El3 => ({ k: 'floor', size, step: 0.5 });
/** A helix about the vertical axis through q: radius rad, rise h per radian, turning counter-clockwise. */
function helix(q: V3, rad: number, h: number, z0: number, S: number, N = 60): V3[] {
  return xs(0, S, N).map((s) => v3c([q[0] + rad * Math.cos(s), q[1] + rad * Math.sin(s), z0 + h * s]));
}

// ═════════════ lie.pullback-metric ═════════════
// F = diag(a, b) pulls the dot product back to |F v|²; its unit set is an ellipse with semi-axes 1/a, 1/b.
interface PM { a: number; b: number; phi: number }
const PM_L: V2 = [-2.6, -0.3], PM_R: V2 = [2.7, -0.3];
const pmU = (phi: number): V2 => u2(phi * DEG);
const pmFu = ({ a, b, phi }: PM) => Math.hypot(a * Math.cos(phi * DEG), b * Math.sin(phi * DEG));
const pmT = (i: PM) => 1 / pmFu(i);
const pmTruth = (i: PM): V2 => c2(add2(PM_L, mul2(pmU(i.phi), pmT(i))));
const coef = (a: number, v: string) => (a === 1 ? v : `${n(a)}${v}`);
P.push(defineProbe<PM, V2>({
  id: 'lie.pullback-metric/stretch-circle', concept: 'lie.pullback-metric', pattern: 'place-point', prompt: 'Where does F*Ψ = 1 along the ray?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ...r.pick([{ a: 2, b: 1 }, { a: 3, b: 1 }, { a: 1, b: 2 }, { a: 0.5, b: 1 }, { a: 1, b: 0.5 }, { a: 2, b: 0.5 }]), phi: r.pick([0, 90, 45, 135, 30, 60]) }),
    (i) => Math.abs(pmT(i) - 1) > 0.2 && pmT(i) <= 2.05),
  scene: (i) => {
    const u = pmU(i.phi), Fu: V2 = [i.a * u[0], i.b * u[1]];
    return scene2([-5.2, -3, 5.2, 3],
      seg([-4.9, PM_L[1]], [-0.3, PM_L[1]], 'fixed', 1), seg([PM_L[0], -2.3], [PM_L[0], 2.1], 'fixed', 1),
      seg([0.6, PM_R[1]], [4.9, PM_R[1]], 'fixed', 1), seg([PM_R[0], -2.3], [PM_R[0], 2.1], 'fixed', 1),
      circ(PM_L, 1, 'fixed', 1.2, true),
      seg(PM_L, c2(add2(PM_L, mul2(u, 2.4))), 'accent', 2.5), txt(c2(add2(PM_L, mul2(u, 2.65))), 'ray', 14, 'accent'),
      circ(PM_R, 1, 'given', 2.5),
      seg(PM_R, c2(add2(PM_R, mul2(unit2(Fu), 2))), 'accent', 1.5, true),
      arr([-0.4, 1.9], [0.7, 1.9], 'given', undefined, 2.5),
      txt([0.15, 2.55], `F(x, y) = (${coef(i.a, 'x')}, ${coef(i.b, 'y')})`, 18),
      txt([-2.6, -2.7], 'pick v here', 15, 'fixed'), txt([2.7, -2.7], 'unit circle of Ψ', 15, 'fixed'));
  },
  widget: () => ({ k: 'point', start: [-1.2, -2.0], snap: 0.05 }),
  truth: pmTruth,
  live: (i, q) => {
    const v = sub2(q, PM_L), Fv: V2 = [i.a * v[0], i.b * v[1]], img = c2(add2(PM_R, Fv));
    if (len2(Fv) > 4.2) return [];
    return [seg(PM_R, img, 'pred', 1.5, true), pt(img, 'pred', `|F_{*}v| = ${n(len2(Fv), 2)}`, 5)];
  },
  reveal: (i) => [ell(PM_L, 1 / i.a, 1 / i.b, 0, 'truth', 2.5), truthPoint(pmTruth(i), 'F*Ψ = 1')],
  hints: (i) => {
    const u = pmU(i.phi), Fu: V2 = [i.a * u[0], i.b * u[1]], t = pmT(i), shrink = pmFu(i) > 1;
    return [
      [ring(PM_R, 1.2), note([2.7, 1.55], 'need |F_{*}v| = 1', 15)],
      [nudge(c2(add2(PM_L, mul2(u, 1))), c2(add2(PM_L, mul2(u, shrink ? 0.55 : 1.5))), shrink ? 'shorter' : 'longer')],
      [{ k: 'segment', a: c2(add2(PM_L, mul2(u, 0.8 * t))), b: c2(add2(PM_L, mul2(u, 1.2 * t))), role: 'hint', width: 7 }],
      [mark(c2(add2(PM_R, Fu)), `F(unit) = ${n(pmFu(i), 2)}`), seg(PM_R, c2(add2(PM_R, Fu)), 'hint', 2)],
    ];
  },
  misconceptions: [
    { test: (q, i) => dist2(q, c2(add2(PM_L, mul2(pmU(i.phi), pmFu(i))))) < 0.15, hint: () => [note([-2.6, 2.4], 'F stretches; pull-back shrinks', 15)] },
    { test: (q, i) => dist2(q, c2(add2(PM_L, pmU(i.phi)))) < 0.15, hint: () => [note([-2.6, 2.4], 'measure F_{*}v, not v', 15)] },
  ],
}));

// Which linear maps keep the dot product: the rotations and reflections.
type LinK = 'rot30' | 'rot90' | 'rotm60' | 'refl' | 'stretch' | 'shear' | 'half' | 'squeeze';
const LIN: Record<LinK, { M: [[number, number], [number, number]]; keep: boolean; vol: boolean }> = {
  rot30: { M: [[Math.cos(PI / 6), -Math.sin(PI / 6)], [Math.sin(PI / 6), Math.cos(PI / 6)]], keep: true, vol: true },
  rot90: { M: [[0, -1], [1, 0]], keep: true, vol: true },
  rotm60: { M: [[0.5, Math.sin(PI / 3)], [-Math.sin(PI / 3), 0.5]], keep: true, vol: true },
  refl: { M: [[-1, 0], [0, 1]], keep: true, vol: false },
  stretch: { M: [[2, 0], [0, 1]], keep: false, vol: false },
  shear: { M: [[1, 1], [0, 1]], keep: false, vol: true },
  half: { M: [[0.5, 0], [0, 0.5]], keep: false, vol: false },
  squeeze: { M: [[1.6, 0], [0, 0.625]], keep: false, vol: true },
};
const linApply = (M: readonly (readonly number[])[], v: V2): V2 => c2([M[0]![0]! * v[0] + M[0]![1]! * v[1], M[1]![0]! * v[0] + M[1]![1]! * v[1]]);
const linCard = (k: LinK): Scene2 => {
  const M = LIN[k].M, e1 = linApply(M, [1, 0]), e2 = linApply(M, [0, 1]);
  return card([-2.2, -1.7, 2.2, 1.7],
    circ([0, 0], 1, 'fixed', 1.2, true),
    seg([0, 0], [1, 0], 'fixed', 1.2, true), seg([0, 0], [0, 1], 'fixed', 1.2, true),
    arr([0, 0], e1, 'accent', 'F e₁', 3), arr([0, 0], e2, 'given', 'F e₂', 3));
};
const KEEP_POOL: LinK[] = ['rot30', 'rot90', 'rotm60', 'refl', 'stretch', 'shear', 'half', 'squeeze'];
P.push(defineProbe<{ ks: LinK[] }, number[]>({
  id: 'lie.pullback-metric/keeps-dot', concept: 'lie.pullback-metric', pattern: 'pick-picture', prompt: 'Pick every map with F*Ψ = Ψ.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle([...KEEP_POOL]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => LIN[k].keep).length; return g >= 1 && g <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    arr([-3.2, -1.2], [-1.0, -1.2], 'accent', 'v', 3), arr([-3.2, -1.2], [-2.0, 0.6], 'given', 'w', 3),
    arcR([-3.2, -1.2], 0.6, 0, Math.atan2(1.8, 1.2), 'fixed'),
    txt([2.2, 1.4], 'Ψ(v, w) = v · w', 22),
    txt([2.2, 0.2], 'F*Ψ(v, w) = F_{*}v · F_{*}w', 18, 'fixed'),
    txt([2.2, -1.2], 'dashed: e₁, e₂', 14, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(linCard) }),
  truth: ({ ks }) => ks.map((k, j) => (LIN[k].keep ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, -2.5], pickMarks(ks.map((k) => LIN[k].keep)), 18)],
  hints: () => [
    [box([2.2, 0.2], 5.2, 0.7)],
    [note([2.2, -2.0], 'lengths must stay', 15)],
    [note([-2.4, 1.7], 'angles must stay', 15), arcR([-3.2, -1.2], 0.6, 0, Math.atan2(1.8, 1.2), 'hint')],
    [circ([0, 0], 1, 'hint', 2, true), note([0, 1.3], 'F e₁ on circle?', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 'shear' || ks[j] === 'squeeze'), hint: () => [note([2.2, -2.6], 'same area, new lengths', 15)] },
    { test: (p, { ks }) => ks.some((k, j) => k === 'refl' && !p.includes(j)), hint: () => [note([2.2, -2.6], 'a mirror keeps lengths', 15)] },
  ],
}));

// ═════════════ lie.invariant-metric-group ═════════════
// A unit ellipse of slide velocities at e, carried to g by left translation, turns with g.
interface IM { th: number; p: V2; longY: boolean }
const IM_E: V2 = [-2.6, -1.3];
const imDir = ({ th, longY }: IM) => (th + (longY ? 90 : 0)) * DEG;
const imWorld = ({ longY }: IM) => (longY ? 90 : 0) * DEG;
const lineErr = (d: V2, ang: number) => Math.abs(Math.sin(Math.atan2(d[1], d[0]) - ang));
P.push(defineProbe<IM, V2>({
  id: 'lie.invariant-metric-group/carry-ellipse', concept: 'lie.invariant-metric-group', pattern: 'place-point', prompt: 'Aim the long axis of the ellipse at g.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ th: r.pick([30, 60, 120, 150, -30, -60, 90]), p: r.pick([[1.8, 1.0], [2.2, 0.4], [1.5, 1.2], [2.4, 1.1]] as V2[]), longY: r() < 0.35 }),
    (i) => lineErr([1, -1], imDir(i)) > 0.35 && lineErr(u2(imWorld(i)), imDir(i)) > 0.35),
  scene: (i) => scene2([-5, -3.3, 5, 3.3], grid(),
    fr(pose(0, IM_E[0], IM_E[1]), 'given', 'e', 0.8),
    ell(IM_E, i.longY ? 0.5 : 1.15, i.longY ? 1.15 : 0.5, 0, 'accent', 2.5),
    txt([IM_E[0], IM_E[1] - 1.55], 'unit slide speeds', 14, 'accent'),
    fr(pose(i.th, i.p[0], i.p[1]), 'given', 'g', 0.8),
    arr([-1.0, -0.6], [0.7, 0.2], 'fixed', 'L_g', 2),
    txt([0, 2.8], 'left-invariant metric', 18)),
  widget: (i) => ({ k: 'point', start: c2(add2(i.p, mul2(u2(imWorld(i)), 1.15))), snap: 0.05, through: i.p }),
  truth: (i) => c2(add2(i.p, mul2(u2(imDir(i)), 1.15))),
  judge: (q, i) => {
    const d = sub2(q, i.p);
    if (len2(d) < 0.3) return { ok: false, err: 1 };
    const e = lineErr(d, imDir(i));
    return { ok: e <= Math.sin(10 * DEG), err: e };
  },
  live: (i, q) => { const d = sub2(q, i.p); return len2(d) < 0.3 ? [] : [ell(i.p, 1.15, 0.5, Math.atan2(d[1], d[0]), 'pred', 2, true)]; },
  reveal: (i) => [ell(i.p, i.longY ? 0.5 : 1.15, i.longY ? 1.15 : 0.5, i.th * DEG, 'truth', 3)],
  hints: (i) => [
    [ring(i.p, 0.55), note([i.p[0], i.p[1] + 1.45], 'measure g⁻¹ġ', 15)],
    [arcR(i.p, 0.6, Math.min(0, i.th * DEG), Math.max(0, i.th * DEG), 'hint', false, `${i.th}°`)],
    [seg(c2(add2(i.p, mul2(u2(i.th * DEG), -1.6))), c2(add2(i.p, mul2(u2(i.th * DEG), 1.6))), 'hint', 1.5, true),
      seg(c2(add2(i.p, mul2(u2(i.th * DEG + PI / 2), -1.6))), c2(add2(i.p, mul2(u2(i.th * DEG + PI / 2), 1.6))), 'hint', 1.5, true)],
    [ell(i.p, i.longY ? 0.5 : 1.15, i.longY ? 1.15 : 0.5, 0, 'hint', 1.5, true), note([i.p[0], i.p[1] - 1.5], 'turn it with g', 15)],
  ],
  misconceptions: [{ test: (q, i) => len2(sub2(q, i.p)) > 0.3 && lineErr(sub2(q, i.p), imWorld(i)) < 0.17, hint: (i) => [note([i.p[0], i.p[1] - 1.5], 'left carry turns with g', 15)] }],
}));

// Left carry versus right carry of the same ellipse: they disagree, so left need not be right.
type EK = 'rot' | 'world' | 'neg' | 'perp';
interface LR { th: number; side: 'left' | 'right'; ord: EK[] }
const ekAng = (k: EK, th: number) => (k === 'rot' ? th : k === 'world' ? 0 : k === 'neg' ? -th : th + 90) * DEG;
const lrCard = (k: EK, th: number): Scene2 => card([-1.9, -1.4, 1.9, 1.4],
  ell([0, 0], 1.15, 0.48, ekAng(k, th), 'accent', 2.5), fr(pose(th, 0, 0), 'given', 'g', 0.7));
P.push(defineProbe<LR, number>({
  id: 'lie.invariant-metric-group/left-vs-right', concept: 'lie.invariant-metric-group', pattern: 'pick-picture', prompt: 'Which ellipse does the carry give?', difficulty: 3,
  promptFor: (i) => (i.side === 'left' ? 'Which ellipse does left carry give?' : 'Which ellipse does right carry give?'),
  generate: (r) => ({ th: r.pick([30, 60, 120, 150, -30, -60, -120, -150]), side: r.pick(['left', 'right'] as const), ord: r.shuffle(['rot', 'world', 'neg', 'perp'] as EK[]) }),
  scene: (i) => scene2([-5, -3, 5, 3], grid(),
    fr(pose(0, -2.8, -0.8), 'given', 'e', 0.8), ell([-2.8, -0.8], 1.15, 0.48, 0, 'accent', 2.5),
    fr(pose(i.th, 2.4, 0.6), 'given', 'g', 0.8), circ([2.4, 0.6], 1.2, 'fixed', 1.2, true),
    arr([-1.4, 0.2], [0.9, 0.9], 'given', i.side === 'left' ? 'L_g' : 'R_g', 2.5),
    txt([0, 2.6], i.side === 'left' ? 'left translation' : 'right translation', 18),
    txt([-2.8, -2.3], 'unit slide speeds', 14, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => lrCard(k, i.th)) }),
  truth: (i) => i.ord.indexOf(i.side === 'left' ? 'rot' : 'world'),
  reveal: (i) => [ell([2.4, 0.6], 1.15, 0.48, ekAng(i.side === 'left' ? 'rot' : 'world', i.th), 'truth', 3), truthText([2.4, -1.6], 'left ≠ right', 17)],
  hints: (i) => [
    [ring([2.4, 0.6], 0.5)],
    [note([2.4, 2.0], i.side === 'left' ? 'measure g⁻¹ġ' : 'measure ġg⁻¹', 16)],
    i.side === 'left'
      ? [seg(c2(add2([2.4, 0.6], mul2(u2(i.th * DEG), -1.5))), c2(add2([2.4, 0.6], mul2(u2(i.th * DEG), 1.5))), 'hint', 1.5, true), note([2.4, -1.9], 'body axes rule', 14)]
      : [seg([0.9, 0.6], [3.9, 0.6], 'hint', 1.5, true), seg([2.4, -0.9], [2.4, 2.1], 'hint', 1.5, true), note([2.4, -1.9], 'world axes rule', 14)],
    [note([-2.8, 2.0], i.side === 'left' ? 'slides turn with g' : 'slides keep world', 15)],
  ],
  misconceptions: [{ test: (p, i) => i.ord[p] === (i.side === 'left' ? 'world' : 'rot'), hint: () => [note([-2.8, 1.4], 'that is the other carry', 15)] }],
}));

// ═════════════ lie.bi-invariant-conjugation ═════════════
// Ψ(Ad_h ξ, Ad_h ξ) for a planar twist ξ = (v, ω): Ad_h moves the spin axis c to h·c.
interface AV { v: V2; w: number; p: V2; rot: number; al: number; ga: number }
const avAd = ({ v, w, p, rot }: AV): V2 => { const Rv = rot2v(v, rot * DEG); return c2([Rv[0] + w * p[1], Rv[1] - w * p[0]]); };
const avPsi = (al: number, ga: number, v: V2, w: number) => cl(al * dot2(v, v) + ga * w * w);
const avC = ({ v, w }: AV): V2 => c2([-v[1] / w, v[0] / w]);
const avHC = (i: AV): V2 => c2(add2(rot2v(avC(i), i.rot * DEG), i.p));
const psiTxt = (al: number, ga: number) => (al && ga ? `Ψ = ${al === 1 ? '' : al}|v|² + ${ga === 1 ? '' : ga}ω²` : al ? `Ψ = ${al === 1 ? '' : al}|v|²` : `Ψ = ${ga === 1 ? '' : ga}ω²`);
const AV_X = 4.5;
P.push(defineProbe<AV, number>({
  id: 'lie.bi-invariant-conjugation/ad-value', concept: 'lie.bi-invariant-conjugation', pattern: 'set-value', prompt: 'Set Ψ of the conjugated twist.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const [al, ga] = r.pick([[1, 0], [1, 1], [0, 1], [0, 2], [1, 0], [1, 1]] as [number, number][]);
    return { v: [r.int(-1, 1), r.int(-1, 1)] as V2, w: r.sign(), p: [r.int(-2, 2), r.int(-2, 1)] as V2, rot: r.pick([0, 0, 90]), al, ga };
  }, (i) => {
    const t = avPsi(i.al, i.ga, avAd(i), i.w), hc = avHC(i);
    return len2(i.p) > 0 && t >= 1 && t <= 20 && (!i.al || !near(dot2(avAd(i), avAd(i)), dot2(i.v, i.v))) && Math.abs(hc[0]) <= 2.6 && Math.abs(hc[1]) <= 2.6 && i.p[0] <= 2.2;
  }),
  scene: (i) => {
    const c = avC(i);
    return scene2([-3.6, -3.2, 6.4, 3.2], grid(),
      rect(3.0, -3.1, 6.35, 3.1, 'fixed', true, 1),
      fr(pose(0, 0, 0), 'fixed', 'e', 0.8),
      fr(pose(i.rot, i.p[0], i.p[1]), 'given', 'h', 0.8),
      ...axisDot(c, i.w, 'accent', 0.45, 'ξ'),
      len2(i.v) > 0 && arr([0, 0], i.v, 'accent', 'v', 3),
      txt([AV_X, 2.5], `v = ${tup(i.v)}`, 17), txt([AV_X, 1.85], `ω = ${n(i.w)}`, 17),
      txt([AV_X, 0.9], psiTxt(i.al, i.ga), 18, 'accent'),
      txt([AV_X, 0.1], `Ψ(ξ, ξ) = ${avPsi(i.al, i.ga, i.v, i.w)}`, 17),
      txt([AV_X, -0.8], i.rot ? `h: turn 90°, ${tup(i.p)}` : `h: shift ${tup(i.p)}`, 15),
      txt([AV_X, -1.6], 'Ψ(Ad_h ξ, Ad_h ξ) = ?', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: (i) => avPsi(i.al, i.ga, avAd(i), i.w),
  reveal: (i) => [truthPoint(avHC(i), 'h·c'), ...(len2(avAd(i)) > 0 ? [truthArrow([0, 0], avAd(i), 'v′')] : []), truthText([AV_X, -2.5], `= ${avPsi(i.al, i.ga, avAd(i), i.w)}`, 20)],
  hints: (i) => {
    const c = avC(i), hc = avHC(i);
    return [
      [box([AV_X, 0.9], 3.0, 0.65)],
      i.al ? [nudge(c, hc, 'axis moves')] : [note([AV_X, -2.4], 'ω never changes', 15)],
      i.al ? [mark(hc, 'h·c')] : [note([AV_X, -2.9], 'Ad_h keeps ω', 15)],
      i.al ? [seg([0, 0], hc, 'hint', 2, true), note([AV_X, -2.4], `|v′| = |h·c| = ${n(len2(hc), 2)}`, 14)] : [note([0, 2.6], 'ω′ = ω', 18)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.al > 0 && p === avPsi(i.al, i.ga, i.v, i.w), hint: () => [note([0, 2.6], 'Ad_h moves the axis', 15)] },
    { test: (p, i) => i.al > 0 && p === avPsi(i.al, i.ga, rot2v(i.v, i.rot * DEG), i.w) && p !== avPsi(i.al, i.ga, avAd(i), i.w), hint: () => [note([0, 2.6], 'the shift changes v too', 15)] },
  ],
}));

// Order the argument: left-invariant → Ad-invariant at e → right-invariant → bi-invariant.
const BI_STEPS = ['left-invariant Ψ', 'Ad-invariant at e', 'right-invariant too', 'so bi-invariant'];
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.bi-invariant-conjugation/order-argument', concept: 'lie.bi-invariant-conjugation', pattern: 'order-steps', prompt: 'Order the steps to bi-invariance.', difficulty: 3,
  generate: (r) => ({ ids: scramble(r, 4) }),
  scene: () => scene2([-5, -3, 5, 3],
    pt([-3.6, -0.6], 'given', 'g', 7), pt([0, 0.6], 'given', 'hg', 7), pt([3.6, -0.6], 'given', 'hgh⁻¹', 7),
    arr([-3.4, -0.45], [-0.25, 0.5], 'accent', undefined, 2.5), txt([-2.0, 0.65], 'L_h', 17, 'accent'),
    arr([0.25, 0.5], [3.4, -0.45], 'accent', undefined, 2.5), txt([2.0, 0.65], 'R_(h⁻¹)', 17, 'accent'),
    { k: 'param', f: (s) => [-3.6 + 7.2 * s, -0.6 - 1.4 * Math.sin(PI * s)], from: 0.03, to: 0.97, role: 'given', width: 2, dash: true },
    txt([0, -1.6], 'I_h', 18),
    txt([0, 2.3], 'I_h = R_(h⁻¹) ∘ L_h', 24)),
  widget: ({ ids }) => ({ k: 'order', tiles: ids.map((k) => BI_STEPS[k]!) }),
  truth: ({ ids }) => [0, 1, 2, 3].map((j) => ids.indexOf(j)),
  reveal: () => [truthText([-3.6, -2.5], '1 left', 15), truthText([-1.2, -2.5], '2 Ad at e', 15), truthText([1.2, -2.5], '3 right', 15), truthText([3.6, -2.5], '4 bi', 15)],
  hints: () => [
    [box([0, 2.3], 5.4, 0.8)],
    [note([0, 1.5], 'start: left-invariant Ψ', 15)],
    [note([0, -2.4], 'bi- comes last', 15)],
    [note([-3.0, -2.4], 'check Ad at e', 14), note([3.0, -2.4], 'then right follows', 14)],
  ],
  misconceptions: [{ test: (p, { ids }) => ids[p[p.length - 1]!] !== 3, hint: () => [note([0, -2.4], 'bi- needs left and right', 15)] }],
}));

// ═════════════ lie.bi-invariant-forms-se3 ═════════════
// Ψ = [αI βI; βI γI] on a vertical screw axis (ω = ẑ, pitch h): Ψ(ξ, ξ) = α(d² + h²) + 2βh + γ, d = distance to the axis.
interface BF { c: V2; a: V2; b: V2; al: number; be: number; ga: number; h: number }
const bfPsi = (i: BF, o: V2) => i.al * (dot2(sub2(o, i.c), sub2(o, i.c)) + i.h * i.h) + 2 * i.be * i.h + i.ga;
const BF_X = 4.7, BF_M: V2 = [4.7, 1.6];
P.push(defineProbe<BF, number>({
  id: 'lie.bi-invariant-forms-se3/frame-shift-value', concept: 'lie.bi-invariant-forms-se3', pattern: 'set-value', prompt: 'Seen from frame B, set Ψ(ξ, ξ).', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    c: [r.int(-1, 1), r.int(-1, 1)] as V2, a: [r.int(-3, 2), r.int(-2, 2)] as V2, b: [r.int(-3, 2), r.int(-2, 2)] as V2,
    al: r.pick([0, 1, 1]), be: r.pick([0, 1]), ga: r.pick([1, 2]), h: r.pick([0, 1]),
  }), (i) => {
    const dA = dot2(sub2(i.a, i.c), sub2(i.a, i.c)), dB = dot2(sub2(i.b, i.c), sub2(i.b, i.c));
    return dA > 0 && dB > 0 && dA <= 8 && dB <= 8 && dist2(i.a, i.b) >= 2 && bfPsi(i, i.b) <= 16 && (!i.al || dA !== dB);
  }),
  scene: (i) => scene2([-4, -3.2, 6.6, 3.2], grid(),
    rect(3.0, -3.1, 6.55, 3.1, 'fixed', true, 1),
    ...axisDot(i.c, 1, 'accent', 0.45, i.h ? 'pitch 1' : 'pitch 0'),
    fr(pose(0, i.a[0], i.a[1]), 'given', 'A', 0.7), fr(pose(0, i.b[0], i.b[1]), 'given', 'B', 0.7),
    txt([BF_X - 0.75, 2.6], 'v', 15, 'fixed'), txt([BF_X + 0.35, 2.6], 'ω', 15, 'fixed'),
    txt([BF_X - 1.45, 1.85], 'v', 15, 'fixed'), txt([BF_X - 1.45, 1.35], 'ω', 15, 'fixed'),
    ...bmat(BF_M, [[`${i.al}`, `${i.be}`], [`${i.be}`, `${i.ga}`]], 1.1, 0.5, 'accent', 18),
    txt([BF_X, 0.6], 'blocks × I', 13, 'fixed'),
    txt([BF_X, -0.3], `Ψ_A(ξ, ξ) = ${bfPsi(i, i.a)}`, 17),
    txt([BF_X, -1.1], 'Ψ_B(ξ, ξ) = ?', 17),
    txt([BF_X, -2.2], 'axis ⟂ page', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 1, start: 0, display: 'slider' }),
  truth: (i) => bfPsi(i, i.b),
  reveal: (i) => [truthText([BF_X, -1.7], `= ${bfPsi(i, i.b)}`, 20), seg(i.b, i.c, 'truth', 2, true)],
  hints: (i) => {
    const dB = dot2(sub2(i.b, i.c), sub2(i.b, i.c));
    return [
      [box(bcell(BF_M, 2, 2, 0, 0, 1.1, 0.5), 0.8, 0.5)],
      [note([BF_X, -2.7], i.al ? 'α·|v|² feels distance' : 'α = 0: no position', 14)],
      [seg(i.a, i.c, 'hint', 2, true), seg(i.b, i.c, 'hint', 2, true), mark(i.a, 'd_A'), mark(i.b, 'd_B')],
      [note([0.3, 2.7], i.al ? `|v_B|² = d_B² + h² = ${dB + i.h * i.h}` : 'β, γ: frame-free', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.al > 0 && p === bfPsi(i, i.a), hint: () => [note([0.3, 2.7], 'the slide block sees shifts', 15)] },
    { test: (p, i) => i.al === 0 && p !== bfPsi(i, i.a), hint: () => [note([0.3, 2.7], 'β, γ ignore the frame', 15)] },
  ],
}));

// Which block of Ψ at e must vanish for bi-invariance: the slide–slide block.
type BK = 'vv' | 'vw' | 'ww' | 'none';
const blockCard = (k: BK): Scene2 => {
  const els: El2[] = [rect(-0.9, -0.9, 0.9, 0.9, 'fixed', false, 1.2), seg([0, -0.9], [0, 0.9], 'fixed', 1.2), seg([-0.9, 0], [0.9, 0], 'fixed', 1.2),
    txt([-0.45, 1.2], 'v', 15, 'fixed'), txt([0.45, 1.2], 'ω', 15, 'fixed'), txt([-1.2, 0.45], 'v', 15, 'fixed'), txt([-1.2, -0.45], 'ω', 15, 'fixed')];
  const fillB = (x0: number, y0: number) => { els.push(rect(x0, y0, x0 + 0.9, y0 + 0.9, 'accent', true, 1.5), txt([x0 + 0.45, y0 + 0.45], '0', 20, 'accent')); };
  if (k === 'vv') fillB(-0.9, 0);
  if (k === 'vw') { fillB(0, 0); fillB(-0.9, -0.9); }
  if (k === 'ww') fillB(0, -0.9);
  if (k === 'none') els.push(txt([0, -1.25], 'no zero block', 13, 'accent'));
  return card([-1.7, -1.5, 1.5, 1.5], ...els);
};
P.push(defineProbe<{ ord: BK[] }, number>({
  id: 'lie.bi-invariant-forms-se3/zero-block', concept: 'lie.bi-invariant-forms-se3', pattern: 'pick-picture', prompt: 'Which block must be zero for bi-invariance?', difficulty: 3,
  generate: (r) => ({ ord: r.shuffle(['vv', 'vw', 'ww', 'none'] as BK[]) }),
  scene: () => scene2([-5, -3, 5, 3],
    fr(pose(0, -3.6, -1.6), 'fixed', 'A', 0.8), fr(pose(0, -1.2, -1.0), 'given', 'B', 0.8),
    arr([-3.5, -1.55], [-1.3, -1.02], 'accent', 'p', 2),
    ...axisDot([-2.6, 0.9], 1, 'given', 0.45, 'ω'),
    txt([2.3, 1.6], 'v′ = v + p × ω', 22), txt([2.3, 0.7], 'ω′ = ω', 22),
    txt([2.3, -0.6], 'Ψ(ξ′, ξ′) = Ψ(ξ, ξ) ?', 18, 'fixed'),
    txt([2.3, -1.5], 'for every shift p', 14, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(blockCard) }),
  truth: ({ ord }) => ord.indexOf('vv'),
  reveal: () => [truthText([2.3, -2.4], 'v·v block = 0', 18)],
  hints: () => [
    [box([2.3, 1.6], 3.8, 0.75)],
    [note([2.3, 2.5], 'only v shifts', 15)],
    [note([-2.4, 2.4], '(p × ω)·ω = 0', 16)],
    [note([2.3, -2.4], 'v·v changes with p', 15)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'vw', hint: () => [note([-2.4, 1.8], 'v·ω survives shifts', 15)] },
    { test: (p, { ord }) => ord[p] === 'ww', hint: () => [note([-2.4, 1.8], 'ω never shifts', 15)] },
  ],
}));

// ═════════════ lie.hyperbolic-metric ═════════════
// ⟨ξ, ξ⟩_H = 2 v·ω = 2h‖ω‖²: positive for right-handed screws, negative for left-handed ones.
interface HS { w: number; h: number; q: V3 }
const hsV = ({ w, h, q }: HS): V3 => v3c([w * q[1], -w * q[0], h * w]);
const hsH = (i: HS) => cl(2 * i.h * i.w * i.w);
P.push(defineProbe<HS, number>({
  id: 'lie.hyperbolic-metric/handed-screw', concept: 'lie.hyperbolic-metric', pattern: 'set-value', prompt: 'Set the hyperbolic length ⟨ξ, ξ⟩_H.', difficulty: 3,
  generate: (r) => {
    const w = r.pick([1, 1, 2]);
    return { w, h: r.sign() * r.pick(w === 1 ? [0.1, 0.15, 0.2, 0.25] : [0.1, 0.15, 0.2]), q: [r.int(-1, 1), r.int(-1, 1), 0] as V3 };
  },
  scene: (i) => {
    const up = i.h > 0, S = Math.min(4 * PI, 2.2 / Math.abs(i.h)), z0 = up ? 0.2 : 0.2 + Math.abs(i.h) * S;
    const pts = helix(i.q, 0.55, i.h, z0, S, 70), v = hsV(i);
    return scene3([
      floor3(4),
      { k: 'axis3', point: i.q, dir: [0, 0, 1], length: 5, role: 'given' },
      { k: 'path3', pts: pts.slice(0, -2), role: 'given', width: 2.5 },
      A3(pts[pts.length - 3]!, pts[pts.length - 1]!, 'given'),
      A3([i.q[0], i.q[1], 0], [i.q[0], i.q[1], 0.45 * i.w + 0.3], 'accent', 'ω', 4),
      T3([2.2, -2.2, 2.7], `v = ${tup(v)}`, 'given', 16),
      T3([2.2, -2.2, 2.25], `ω = (0, 0, ${i.w})`, 'accent', 16),
      T3([2.2, -2.2, 1.8], '⟨ξ₁, ξ₂⟩_H = v₁·ω₂ + v₂·ω₁', 'fixed', 14),
    ], { distance: 7.5, target: [0, 0, 1.2] });
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.1, start: 0, display: 'slider' }),
  truth: hsH,
  reveal: (i) => [T3([i.q[0], i.q[1], 3.3], `⟨ξ, ξ⟩_H = ${n(hsH(i))}`, 'truth', 18)],
  hints: (i) => {
    const mid: V3 = [i.q[0] + 0.55, i.q[1], 1.2];
    return [
      [ring3(mid, 0.45)],
      [note3([i.q[0], i.q[1], 3.0], 'turn + advance')],
      [note3([i.q[0] - 1, i.q[1] - 1, 0.1], i.h > 0 ? 'right-handed: > 0' : 'left-handed: < 0')],
      [note3([2.2, -2.2, 1.35], `v·ω = ${n(i.h * i.w * i.w)}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, -hsH(i), 0.05), hint: () => [note3([0, 0, 3.4], 'check the screw’s hand')] },
    { test: (p, i) => near(p, hsH(i) / 2, 0.05), hint: () => [note3([0, 0, 3.4], 'both cross terms count')] },
  ],
}));

// Change the length unit: ⟨ξ, ξ⟩_H = 2 v·ω scales with v.
interface HU { k: number; old: number }
P.push(defineProbe<HU, number>({
  id: 'lie.hyperbolic-metric/unit-change', concept: 'lie.hyperbolic-metric', pattern: 'set-value', prompt: 'New length unit: set ⟨ξ, ξ⟩_H.', difficulty: 3,
  generate: (r) => {
    const k = r.pick([10, 0.1]);
    return { k, old: r.sign() * (k === 10 ? r.pick([1, 2, 3, 4]) : r.pick([10, 20, 30, 40])) };
  },
  scene: ({ k, old }) => {
    const [u0, u1] = k === 10 ? ['m', 'dm'] : ['dm', 'm'];
    return scene2([-5, -3, 5, 3],
      rect(-4.4, 1.9, 0.6, 2.2, 'fixed', true, 1), ...xs(-4.4, 0.6, 11).map((x, j) => seg([x, 1.9], [x, j % 10 === 0 ? 2.55 : 2.3], 'fixed', 1.2)),
      txt([-1.9, 2.75], '1 m = 10 dm', 16, 'fixed'),
      ...axisDot([-2.4, -0.6], 1, 'accent', 0.5, 'ω'),
      arr([-2.4, -0.6], [-0.5, -0.6], 'given', `v (${u0}/s)`, 3),
      txt([3.0, 1.6], '⟨ξ, ξ⟩_H = 2 v·ω', 19),
      txt([3.0, 0.6], `in ${u0}: ${n(old)}`, 22),
      arr([2.0, -0.2], [2.0, -0.9], 'fixed', undefined, 2),
      txt([3.0, -1.4], `in ${u1}: ?`, 22, 'accent'));
  },
  widget: () => ({ k: 'value', min: -40, max: 40, step: 1, start: 0, display: 'slider' }),
  truth: ({ k, old }) => cl(old * k),
  reveal: ({ k, old }) => [truthText([3.0, -2.3], `= ${n(cl(old * k))}`, 22)],
  hints: ({ k }) => [
    [ring([-1.4, -0.6], 0.6)],
    [note([-2.4, -1.7], 'ω: rad/s, no length', 15)],
    [note([3.0, -2.4], 'sign stays', 15)],
    [note([-2.4, 1.2], k === 10 ? 'v → 10 v' : 'v → v / 10', 17)],
  ],
  misconceptions: [
    { test: (p, { old }) => p === old, hint: () => [note([-2.4, 0.9], 'v changes with the unit', 15)] },
    { test: (p, { k, old }) => near(p, old / k, 1e-6) && !near(old / k, old * k), hint: () => [note([-2.4, 0.9], 'smaller unit, bigger numbers', 15)] },
  ],
}));

// Sketch ⟨ξ, ξ⟩_H against pitch for fixed ‖ω‖: a straight line through 0, negative for left-handed screws.
interface HK { w: number }
const HK_N = 25, HK_SX = 1.5;
const hkS = (w: number) => (w === 1 ? 2 : 4);
const hkTruth = ({ w }: HK) => xs(-3, 3, HK_N).map((x) => cl((2 * (x / HK_SX) * w * w) / hkS(w)));
P.push(defineProbe<HK, number[]>({
  id: 'lie.hyperbolic-metric/sketch-sign', concept: 'lie.hyperbolic-metric', pattern: 'sketch-curve', prompt: 'Sketch ⟨ξ, ξ⟩_H against the pitch.', difficulty: 3,
  generate: (r) => ({ w: r.pick([1, 1.5]) }),
  scene: ({ w }) => {
    const s = hkS(w);
    return scene2([-4.6, -3.1, 4.6, 3.1],
      seg([-3.3, 0], [3.3, 0], 'fixed', 1.5), seg([0, -2.9], [0, 2.9], 'fixed', 1.5),
      ...[-2, -1, 1, 2].flatMap((h) => [seg([h * HK_SX, -0.08], [h * HK_SX, 0.08], 'fixed', 1.5), txt([h * HK_SX, -0.35], `${h}`, 13, 'fixed')]),
      ...[-2, -1, 1, 2].flatMap((y) => [seg([-0.08, y], [0.08, y], 'fixed', 1.5), txt([-0.4, y], n(y * s), 13, 'fixed')]),
      txt([3.75, 0.35], 'pitch h', 14, 'fixed'), txt([1.3, 2.85], '⟨ξ, ξ⟩_H', 15, 'fixed'),
      txt([-3.2, 2.6], `‖ω‖ = ${n(w)}`, 18, 'accent'));
  },
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: HK_N, yMin: -2.8, yMax: 2.8 }),
  truth: hkTruth,
  reveal: (i) => {
    const t = hkTruth(i);
    return [poly(xs(-3, 3, HK_N).map((x, k) => [x, t[k]!] as V2), 'truth', 3), poly([[-3, 0], [0, 0], [-3, t[0]!]], 'truth', 1, false, true, true), truthText([-2.2, -0.6], 'negative', 15)];
  },
  hints: ({ w }) => {
    const s = hkS(w);
    return [
      [ring([0, 0], 0.35), note([0.9, -0.9], 'h = 0: zero', 14)],
      [note([-2.4, 1.4], 'sign = sign of h', 15)],
      [mark([HK_SX, cl((2 * w * w) / s)], `h = 1: ${n(2 * w * w)}`)],
      [note([2.6, -1.8], 'linear in h', 15), mark([-HK_SX, cl((-2 * w * w) / s)])],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, hkTruth(i).map((y) => -y)) < 0.6, hint: () => [note([-2.4, 2.1], 'right-handed is positive', 15)] },
    { test: (p, i) => rms(p, hkTruth(i).map((y) => Math.abs(y))) < 0.6, hint: () => [note([-2.4, 2.1], 'left-handed goes negative', 15)] },
  ],
}));

void [cross, dot, norm, mul, mulV, homog, rotZ, rotX, rotY, identity, det, svd, hat, angleDiff, nudge3, cmp, org, add3, sc3, S3, perp, cr2, unit2];
