// Lie groups, part 4: metrics and volumes on Lie groups (Appendix A.3).
// Pull-backs, left/right/bi-invariance, the forms β·(v·ω) + γ·(ω·ω) on SE(3), the reciprocal (hyperbolic)
// and Killing forms, frame-free screw attributes, constraint wrenches and subgroups, frame-dependence of
// σ_min versus det J, volume forms and their pull-backs, the bi-invariant volume of SE(3), and work volume.
// Pictures: planar poses as frames, twists as spin axes (a dot with a curl) and slide arrows, metrics as
// unit ellipses, volumes as shaded boxes. Given rates / forms are violet (accent); the guess is red.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3, scramble, distinct,
  truthPoint, truthArrow, truthText, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type ProbeDef, type Rng, type Pose2,
} from '../kit.ts';
import {
  cross, dot, norm, mul, mulV, homog, rotZ, rotX, rotY, identity, det, svd, hat, angleDiff, wrap, transpose, type Mat,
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
/** A point on the left of the default 3D view (yaw −0.9): k units off-centre, at height z. */
const LEFT3 = (k: number, z: number): V3 => [cl(-0.78 * k), cl(-0.62 * k), z];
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
    { test: (q, i) => dist2(q, c2(add2(PM_L, mul2(pmU(i.phi), pmFu(i))))) < 0.15, hint: (i) => [note([-2.6, 2.4], pmFu(i) > 1 ? 'F stretches; pull-back shrinks' : 'F shrinks; pull-back grows', 15)] },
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
    [ring(i.p, 0.55), note([i.p[0] - 1.6, i.p[1] + 1.45], 'measure g⁻¹ġ', 15)],
    [arcR(i.p, 0.6, Math.min(0, i.th * DEG), Math.max(0, i.th * DEG), 'hint', false, `${i.th}°`)],
    [seg(c2(add2(i.p, mul2(u2(i.th * DEG), -1.6))), c2(add2(i.p, mul2(u2(i.th * DEG), 1.6))), 'hint', 1.5, true),
      seg(c2(add2(i.p, mul2(u2(i.th * DEG + PI / 2), -1.6))), c2(add2(i.p, mul2(u2(i.th * DEG + PI / 2), 1.6))), 'hint', 1.5, true)],
    [ell(i.p, i.longY ? 0.5 : 1.15, i.longY ? 1.15 : 0.5, 0, 'hint', 1.5, true), note([i.p[0] + 1.6, i.p[1] - 1.5], 'turn it with g', 15)],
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
      ...axisDot(c, i.w, 'accent', 0.45), txt([c[0] + 0.75, c[1] - 0.45], 'ξ', 15, 'accent'),
      len2(i.v) > 0 && arr([0, 0], i.v, 'accent', 'v', 3),
      txt([AV_X, 2.5], `v = ${tup(i.v)}`, 17), txt([AV_X, 1.85], `ω = ${n(i.w)}`, 17),
      txt([AV_X, 0.9], psiTxt(i.al, i.ga), 18, 'accent'),
      txt([AV_X, 0.1], `Ψ(ξ, ξ) = ${avPsi(i.al, i.ga, i.v, i.w)}`, 17),
      txt([AV_X, -0.8], i.rot ? `h: turn 90°, ${tup(i.p)}` : `h: shift ${tup(i.p)}`, 15),
      txt([AV_X, -1.6], 'Ψ(Ad_h ξ, Ad_h ξ) = ?', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: (i) => avPsi(i.al, i.ga, avAd(i), i.w),
  reveal: (i) => {
    const same = avPsi(i.al, i.ga, avAd(i), i.w) === avPsi(i.al, i.ga, i.v, i.w);
    return [...axisDot(avHC(i), i.w, 'truth', 0.45), truthPoint(avHC(i), 'h·c'), ...(len2(avAd(i)) > 0 ? [truthArrow([0, 0], avAd(i), 'v′')] : []),
      truthText([AV_X, -2.35], `= ${avPsi(i.al, i.ga, avAd(i), i.w)}`, 20),
      truthText([AV_X, -2.95], same ? 'same: Ad-invariant' : 'changed: not bi-invariant', 14)];
  },
  hints: (i) => {
    const c = avC(i), hc = avHC(i);
    return [
      [box([AV_X, 0.9], 3.0, 0.65)],
      i.al ? [nudge(c, hc, 'axis moves')] : [note([0, -2.85], 'ω never changes', 15)],
      i.al ? [mark(hc, 'h·c')] : [note([0, 2.95], 'Ad_h keeps ω', 15)],
      i.al ? [seg([0, 0], hc, 'hint', 2, true), note([0, -2.85], `|v′| = |h·c| = ${n(len2(hc), 2)}`, 14)] : [note([0, 2.45], 'ω′ = ω', 18)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.al > 0 && p === avPsi(i.al, i.ga, i.v, i.w), hint: () => [note([0, 2.6], 'Ad_h moves the axis', 15)] },
    { test: (p, i) => i.al > 0 && p === avPsi(i.al, i.ga, rot2v(i.v, i.rot * DEG), i.w) && p !== avPsi(i.al, i.ga, avAd(i), i.w), hint: () => [note([0, 2.6], 'the shift changes v too', 15)] },
  ],
}));

// Which forms keep their value under the shown h: ω-only forms always; forms with |v|² only when |h·c| = |c|.
interface WF { v: V2; w: number; p: V2; rot: number; fs: [number, number][] }
const WF_POOL: [number, number][] = [[1, 0], [0, 1], [1, 1], [0, 3], [2, 0], [0, 2], [1, 2], [2, 1]];
const wfAv = (i: WF): AV => ({ v: i.v, w: i.w, p: i.p, rot: i.rot, al: 0, ga: 0 });
const wfVals = (i: WF, [al, ga]: [number, number]) => [avPsi(al, ga, i.v, i.w), avPsi(al, ga, avAd(wfAv(i)), i.w)] as const;
const wfKeeps = (i: WF, f: [number, number]) => { const [a, b] = wfVals(i, f); return a === b; };
P.push(defineProbe<WF, number[]>({
  id: 'lie.bi-invariant-conjugation/which-forms', concept: 'lie.bi-invariant-conjugation', pattern: 'pick-picture', prompt: 'Pick forms that keep their value.', difficulty: 3,
  generate: (r) => {
    const eq = r() < 0.3;
    return tryGen(r, () => {
      const fs = r.shuffle([...WF_POOL]).slice(0, 4);
      return { v: [r.int(-1, 1), r.int(-1, 1)] as V2, w: r.sign(), p: [r.int(-2, 2), r.int(-2, 1)] as V2, rot: r.pick([0, 90, 180]), fs };
    }, (i) => {
      const c = avC(wfAv(i)), hc = avHC(wfAv(i));
      return len2(i.v) > 0 && len2(i.p) > 0 && near(len2(hc), len2(c)) === eq && Math.abs(hc[0]) <= 2.6 && Math.abs(hc[1]) <= 2.6 && i.p[0] <= 2.2
        && i.fs.some((f) => f[0] === 0) && i.fs.some((f) => f[0] > 0);
    });
  },
  scene: (i) => {
    const c = avC(wfAv(i));
    return scene2([-3.6, -3.2, 6.4, 3.2], grid(),
      rect(3.0, -3.1, 6.35, 3.1, 'fixed', true, 1),
      fr(pose(0, 0, 0), 'fixed', 'e', 0.8),
      fr(pose(i.rot, i.p[0], i.p[1]), 'given', 'h', 0.8),
      ...axisDot(c, i.w, 'accent', 0.45), txt([c[0] + 0.75, c[1] - 0.45], 'ξ', 15, 'accent'),
      arr([0, 0], i.v, 'accent', 'v', 3),
      txt([AV_X, 2.5], `v = ${tup(i.v)}`, 17), txt([AV_X, 1.85], `ω = ${n(i.w)}`, 17),
      txt([AV_X, 1.0], i.rot ? `h: turn ${i.rot}°` : 'h: no turn', 15), txt([AV_X, 0.45], `shift ${tup(i.p)}`, 15),
      txt([AV_X, -0.4], 'Ψ(Ad_h ξ) = Ψ(ξ) ?', 15, 'accent'));
  },
  widget: (i) => ({ k: 'pick', options: i.fs.map(([al, ga]) => textCard(psiTxt(al, ga), 20)) }),
  truth: (i) => i.fs.map((f, j) => (wfKeeps(i, f) ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => [...axisDot(avHC(wfAv(i)), i.w, 'truth', 0.45), truthPoint(avHC(wfAv(i)), 'h·c'),
    ...i.fs.map((f, j) => { const [a, b] = wfVals(i, f); return truthText([AV_X, -1.15 - 0.5 * j], `${letter(j)}: ${a} → ${b}`, 14); })],
  hints: (i) => {
    const c = avC(wfAv(i)), hc = avHC(wfAv(i));
    return [
      [ring(c, 0.6)],
      [nudge(c, hc, 'axis moves')],
      [circ([0, 0], len2(c), 'hint', 1.5, true), note([0, -2.85], '|v| = |ω|·|c|', 15)],
      [mark(hc, 'h·c'), note([0, 2.95], 'ω never changes', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.some((j) => !wfKeeps(i, i.fs[j]!)), hint: () => [note([0, 2.45], 'h·c moved: |v| changed', 15)] },
    { test: (p, i) => i.fs.some((f, j) => f[0] === 0 && !p.includes(j)), hint: () => [note([0, 2.45], 'ω-only forms never change', 15)] },
    { test: (p, i) => i.fs.some((f, j) => f[0] > 0 && wfKeeps(i, f) && !p.includes(j)), hint: () => [note([0, 2.45], 'here |h·c| = |c|', 15)] },
  ],
}));

// Order the argument, either way round. Sufficiency: left-invariant → Ad-invariant at e → right-invariant → bi-invariant.
// Necessity: bi-invariant → invariant under I_h → its tangent map at e is Ad_h → Ad-invariant at e.
const BI_STEPS = { suff: ['left-invariant Ψ', 'Ad-invariant at e', 'right-invariant too', 'so bi-invariant'], nec: ['bi-invariant Ψ', 'I_h-invariant', 'tangent at e: Ad_h', 'Ad-invariant at e'] };
const BI_REV = { suff: ['1 left', '2 Ad at e', '3 right', '4 bi'], nec: ['1 bi', '2 I_h', '3 tangent: Ad_h', '4 Ad at e'] };
interface OA { dir: 'suff' | 'nec'; ids: number[] }
P.push(defineProbe<OA, number[]>({
  id: 'lie.bi-invariant-conjugation/order-argument', concept: 'lie.bi-invariant-conjugation', pattern: 'order-steps', prompt: 'Order the steps to bi-invariance.', difficulty: 3,
  promptFor: (i) => (i.dir === 'suff' ? 'Order the steps to bi-invariance.' : 'Bi-invariant forms: order the steps to Ad-invariance.'),
  generate: (r) => ({ dir: r() < 0.5 ? 'suff' : 'nec', ids: scramble(r, 4) }),
  scene: (i) => scene2([-5, -3, 5, 3],
    pt([-3.6, -0.6], 'given', 'g', 7), pt([0, 0.6], 'given', 'hg', 7), pt([3.6, -0.6], 'given', 'hgh⁻¹', 7),
    arr([-3.4, -0.45], [-0.25, 0.5], 'accent', undefined, 2.5), txt([-2.0, 0.65], 'L_h', 17, 'accent'),
    arr([0.25, 0.5], [3.4, -0.45], 'accent', undefined, 2.5), txt([2.0, 0.65], 'R_(h⁻¹)', 17, 'accent'),
    { k: 'param', f: (s) => [-3.6 + 7.2 * s, -0.6 - 1.4 * Math.sin(PI * s)], from: 0.03, to: 0.97, role: 'given', width: 2, dash: true },
    txt([0, -1.6], i.dir === 'suff' ? 'I_h' : 'I_h: e ↦ e', 18),
    txt([0, 2.3], 'I_h = R_(h⁻¹) ∘ L_h', 24)),
  widget: (i) => ({ k: 'order', tiles: i.ids.map((k) => BI_STEPS[i.dir][k]!) }),
  truth: ({ ids }) => [0, 1, 2, 3].map((j) => ids.indexOf(j)),
  reveal: (i) => BI_REV[i.dir].map((t, j) => truthText([-3.6 + 2.4 * j, -2.5], t, 15)),
  hints: (i) => i.dir === 'suff' ? [
    [box([0, 2.3], 5.4, 0.8)],
    [note([0, 1.5], 'start: left-invariant Ψ', 15)],
    [note([0, -2.4], 'bi- comes last', 15)],
    [note([-3.0, -2.4], 'check Ad at e', 14), note([3.0, -2.4], 'then right follows', 14)],
  ] : [
    [box([0, 2.3], 5.4, 0.8)],
    [note([0, 1.5], 'start: bi-invariant Ψ', 15)],
    [note([0, -2.4], 'end at e', 15)],
    [note([-3.0, -2.4], 'both sides: I_h', 14), note([3.0, -2.4], 'differentiate at e', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.dir === 'suff' && i.ids[p[p.length - 1]!] !== 3, hint: () => [note([0, -2.9], 'bi- needs left and right', 15)] },
    { test: (p, i) => i.dir === 'nec' && i.ids[p[0]!] !== 0, hint: () => [note([0, -2.9], 'start from what is given', 15)] },
  ],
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

// Which forms Ψ_e = [αI B; B C] are bi-invariant: shifts kill the slide–slide block (α = 0), turns force B and C to be
// multiples of I (a non-scalar block such as diag(1, 2, 3) changes when a turn moves ω to another axis).
interface ZF { al: number; b: string; c: string }
const ZB_SCALAR = (s: string) => s !== 'D';
const zfOk = (f: ZF) => f.al === 0 && ZB_SCALAR(f.b) && ZB_SCALAR(f.c);
const zfKey = (f: ZF) => `${f.al}|${f.b}|${f.c}`;
const zfCell = (s: string) => (s === 'D' ? 'D' : s === '0' ? '0' : s === '1' ? 'I' : `${s}I`);
const zfCard = (f: ZF): Scene2 => card([-1.9, -1.3, 1.9, 1.3],
  ...bmat([0, 0.15], [[zfCell(String(f.al)), zfCell(f.b)], [zfCell(f.b), zfCell(f.c)]], 1.1, 0.75, 'accent', 22),
  (f.b === 'D' || f.c === 'D') && txt([0, -1.0], 'D = diag(1, 2, 3)', 13, 'fixed'));
// the picture: a spin axis (ω out of the page) seen from A and from B = A shifted by p.
const ZB_C: V2 = [-2.5, 1.0], ZB_A: V2 = [-3.5, -1.0], ZB_B: V2 = [-0.5, -1.0];
const zbV = (o: V2): V2 => perp(sub2(o, ZB_C));
P.push(defineProbe<{ fs: ZF[] }, number[]>({
  id: 'lie.bi-invariant-forms-se3/zero-block', concept: 'lie.bi-invariant-forms-se3', pattern: 'pick-picture', prompt: 'Pick every bi-invariant form.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const fs: ZF[] = [];
    while (fs.length < 4) {
      const f: ZF = { al: r.pick([0, 0, 1]), b: r.pick(['0', '1', '2', 'D']), c: r.pick(['1', '2', 'D']) };
      if (!fs.some((g) => zfKey(g) === zfKey(f))) fs.push(f);
    }
    return { fs };
  }, ({ fs }) => { const k = fs.filter(zfOk).length; return k >= 1 && k <= 3 && fs.some((f) => f.al > 0) && fs.some((f) => f.al === 0 && !zfOk(f)); }),
  scene: () => scene2([-5, -3, 5, 3],
    fr(pose(0, ZB_A[0], ZB_A[1]), 'fixed', 'A', 0.7), fr(pose(0, ZB_B[0], ZB_B[1]), 'given', 'B', 0.7),
    arr([ZB_A[0] + 0.1, ZB_A[1] - 0.5], [ZB_B[0] - 0.1, ZB_B[1] - 0.5], 'accent', undefined, 2), txt([-2.0, -1.85], 'p', 16, 'accent'),
    ...axisDot(ZB_C, 1, 'given', 0.45), txt([ZB_C[0], ZB_C[1] - 0.75], 'ω', 15),
    txt([2.6, 2.4], 'Ψ_e = [αI B; Bᵀ C]', 17, 'fixed'),
    txt([2.6, 1.5], 'shift: v′ = v + ω × p', 17), txt([2.6, 0.9], 'ω′ = ω', 17),
    txt([2.6, 0.0], 'turn: v′ = Rv, ω′ = Rω', 17),
    txt([2.6, -1.0], 'Ψ(ξ′, ξ′) = Ψ(ξ, ξ) ?', 17, 'accent'),
    txt([2.6, -1.7], 'every shift, turn', 14, 'fixed')),
  widget: ({ fs }) => ({ k: 'pick', options: fs.map(zfCard) }),
  truth: ({ fs }) => fs.map((f, j) => (zfOk(f) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ fs }) => {
    const vA = zbV(ZB_A), vB = zbV(ZB_B);
    return [truthArrow(ZB_A, c2(add2(ZB_A, mul2(vA, 0.3))), 'v'), truthArrow(ZB_B, c2(add2(ZB_B, mul2(vB, 0.4))), 'v′'),
      truthText([-4.2, -0.3], `|v|² = ${n(dot2(vA, vA))}`, 14), truthText([0.7, 0.2], `|v′|² = ${n(dot2(vB, vB))}`, 14),
      truthText([-2.0, -2.5], 'v·ω, ω·ω stay', 14), truthText([2.6, -2.5], pickMarks(fs.map(zfOk)), 18)];
  },
  hints: () => [
    [box([2.6, 1.2], 4.6, 1.2)],
    [note([2.6, -2.5], 'only v shifts', 15)],
    [box([2.6, 0.0], 4.6, 0.6), note([-2.2, 2.4], 'turns move ω', 15)],
    [note([-2.2, 1.9], 'need α = 0', 15), note([2.6, -2.95], 'blocks ∝ I', 15)],
  ],
  misconceptions: [
    { test: (p, { fs }) => p.some((j) => fs[j]!.al > 0), hint: () => [note([-2.2, -2.5], 'slide block sees shifts', 15)] },
    { test: (p, { fs }) => p.some((j) => fs[j]!.b === 'D' || fs[j]!.c === 'D'), hint: () => [note([-2.2, -2.95], 'turns mix its axes', 15)] },
  ],
}));

// A pure turn h (p = 0) moves the spin axis ω to Rω; with C = diag(c₁, c₂, c₃), Ψ(ξ, ξ) = ω·Cω jumps to another entry.
interface TT { w: number; ax: number; sg: number; cs: number[] }
const ttR = (i: TT) => [rotX, rotY, rotZ][i.ax]!(i.sg * PI / 2).map((r) => r.map((x) => Math.round(x) + 0));
const ttE = (k: number): V3 => [k === 0 ? 1 : 0, k === 1 ? 1 : 0, k === 2 ? 1 : 0];
const ttW = (i: TT): V3 => ttE(i.w);
const ttW2 = (i: TT): V3 => v3c(mulV(ttR(i), [...ttW(i)]));
const ttT = (i: TT) => { const w = ttW2(i); return w.reduce((s, x, k) => s + i.cs[k]! * x * x, 0); };
const TT_AX = ['x', 'y', 'z'];
P.push(defineProbe<TT, number>({
  id: 'lie.bi-invariant-forms-se3/turn-test', concept: 'lie.bi-invariant-forms-se3', pattern: 'set-value', prompt: 'After the turn, set Ψ(ξ′, ξ′).', difficulty: 3,
  generate: (r) => {
    const w = r.int(0, 2), ax = r.pick([0, 1, 2].filter((k) => k !== w));
    return { w, ax, sg: r.sign(), cs: distinct(r, 3, 1, 6) };
  },
  scene: (i) => {
    const w = ttW(i), axv = ttE(i.ax);
    const arc: V3[] = xs(0, i.sg * PI / 2, 16).map((t) => v3c(add3(sc3(axv, 1.6), add3(sc3(w, 0.55 * Math.cos(t)), sc3(v3c(mulV(ttR({ ...i, sg: 1 }), [...w])), 0.55 * Math.sin(t))))));
    return scene3([
      A3([0, 0, 0], [1.7, 0, 0], 'x', 'x'), A3([0, 0, 0], [0, 1.7, 0], 'y', 'y'), A3([0, 0, 0], [0, 0, 1.7], 'z', 'z'),
      { k: 'axis3', point: [0, 0, 0], dir: w, length: 3.2, role: 'accent' },
      A3([0, 0, 0], sc3(w, 1.2), 'accent', 'ω', 5),
      { k: 'path3', pts: arc.slice(0, -1), role: 'given', width: 3 }, A3(arc[arc.length - 3]!, arc[arc.length - 1]!, 'given'),
      T3(add3(sc3(axv, 2.0), [0, 0, 0.25]), `turn ${i.sg > 0 ? '+' : '−'}90°`, 'given', 15),
      T3(LEFT3(2.6, 2.8), 'Ψ_e = [0 0; 0 C]', 'fixed', 15),
      T3(LEFT3(2.6, 2.35), `C = diag(${i.cs.join(', ')})`, 'accent', 16),
      T3(LEFT3(2.6, 1.9), `ξ: ω = e_${TT_AX[i.w]}, v = 0`, 'given', 15),
      T3(LEFT3(2.6, 1.45), `Ψ(ξ, ξ) = ${i.cs[i.w]}`, 'given', 15),
      T3(LEFT3(2.6, 1.0), 'h: pure turn', 'fixed', 14),
    ], { distance: 7, target: [0, 0, 0.6] });
  },
  widget: () => ({ k: 'value', min: 0, max: 7, step: 1, start: 0, display: 'slider' }),
  truth: ttT,
  reveal: (i) => [A3([0, 0, 0], sc3(ttW2(i), 1.2), 'truth', 'ω′', 5), T3(LEFT3(2.6, 0.5), `Ψ(ξ′, ξ′) = ${ttT(i)}`, 'truth', 17)],
  hints: (i) => {
    const w2 = ttW2(i);
    return [
      [ring3(sc3(ttW(i), 1.2), 0.2)],
      [nudge3([0, 0, 0], sc3(w2, 1.2), 'Rω')],
      [note3(LEFT3(2.6, 0.5), 'Ψ = ω′·Cω′')],
      [note3(add3(sc3(w2, 1.5), [0, 0, 0.3]), `ω′ = ${tup(w2)}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === i.cs[i.w] && p !== ttT(i), hint: () => [note3([0, 0, 2.3], 'turns move ω')] },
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
    return { w, h: r.sign() * r.pick(w === 1 ? [0.1, 0.15, 0.2, 0.25] : [0.1, 0.15, 0.2]), q: [r.int(0, 1), r.int(0, 1), 0] as V3 };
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
      T3(LEFT3(2.9, 2.7), `v = ${tup(v)}`, 'given', 16),
      T3(LEFT3(2.9, 2.25), `ω = (0, 0, ${i.w})`, 'accent', 16),
      T3(LEFT3(2.9, 1.8), '⟨ξ₁, ξ₂⟩_H = v₁·ω₂ + v₂·ω₁', 'fixed', 14),
    ], { distance: 7.5, target: [0, 0, 1.2] });
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.1, start: 0, display: 'slider' }),
  truth: hsH,
  reveal: (i) => [T3([i.q[0], i.q[1], 3.3], `⟨ξ, ξ⟩_H = ${n(hsH(i))}`, 'truth', 18),
    A3([i.q[0] + 0.35, i.q[1] - 0.35, 1.0], [i.q[0] + 0.35, i.q[1] - 0.35, cl(1.0 + Math.sign(i.h) * (0.4 + 2 * Math.abs(i.h) * i.w))], 'truth', 'v∥', 4)],
  hints: (i) => {
    const up = i.h > 0, S = Math.min(4 * PI, 2.2 / Math.abs(i.h)), z0 = up ? 0.2 : 0.2 + Math.abs(i.h) * S, end = helix(i.q, 0.55, i.h, z0, S, 70).at(-1)!;
    return [
      [ring3(end, 0.2)],
      [note3([i.q[0], i.q[1], 3.0], 'turn + advance'), nudge3([i.q[0], i.q[1], 1.3], [i.q[0], i.q[1], cl(1.3 + Math.sign(i.h) * 0.8)])],
      [note3([i.q[0] - 1, i.q[1] - 1, 0.1], i.h > 0 ? 'right-handed: > 0' : 'left-handed: < 0')],
      [note3(LEFT3(2.9, 1.35), `v·ω = ${n(i.h * i.w * i.w)}`)],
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
    { test: (p, { k, old }) => (k === 10 && p === 0) || (k === 0.1 && p === 40 * Math.sign(old)), hint: () => [note([-2.4, 0.9], 'smaller unit, bigger numbers', 15)] },
  ],
}));

// Sketch ⟨ξ, ξ⟩_H against pitch for fixed ‖ω‖: a straight line through 0, negative for left-handed screws.
interface HK { w: number }
const HK_N = 25, HK_SX = 1.5;
const hkS = (_w: number) => 4;   // one value scale for every seed: plot y = value / 4
const hkTruth = ({ w }: HK) => xs(-3, 3, HK_N).map((x) => cl((2 * (x / HK_SX) * w * w) / hkS(w)));
P.push(defineProbe<HK, number[]>({
  id: 'lie.hyperbolic-metric/sketch-sign', concept: 'lie.hyperbolic-metric', pattern: 'sketch-curve', prompt: 'Sketch ⟨ξ, ξ⟩_H against the pitch.', difficulty: 3,
  generate: (r) => ({ w: r.pick([1, 1.5]) }),
  scene: ({ w }) => {
    const s = hkS(w);
    return scene2([-4.6, -3.1, 4.6, 3.1],
      seg([-3.3, 0], [3.3, 0], 'fixed', 1.5), seg([0, -2.9], [0, 2.9], 'fixed', 1.5),
      ...[-2, -1, 1, 2].flatMap((h) => [seg([h * HK_SX, -0.08], [h * HK_SX, 0.08], 'fixed', 1.5), txt([h * HK_SX, -0.35], `${h}`, 13, 'fixed')]),
      ...[-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2].flatMap((y) => [seg([-0.08, y], [0.08, y], 'fixed', 1.5), txt([-0.4, y], n(y * s), 13, 'fixed')]),
      txt([3.75, 0.35], 'pitch h', 14, 'fixed'), txt([1.3, 2.85], '⟨ξ, ξ⟩_H', 15, 'fixed'),
      txt([-3.2, 2.6], `‖ω‖ = ${n(w)}`, 18, 'accent'));
  },
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: HK_N, yMin: -2.8, yMax: 2.8 }),
  truth: hkTruth,
  tolerance: 0.3,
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
    { test: (p, i) => i.w !== 1 && rms(p, hkTruth({ w: 1 })) < 0.3, hint: () => [note([-2.4, 2.1], 'slope is 2‖ω‖²', 15)] },
  ],
}));

// Twists along one fixed axis ê: v = a·ê, ω = b·ê, drawn as the point (a, b). H swaps the halves, H(a, b) = (b, a):
// it keeps the diagonal a = b (eigenvalue +1, length 2a² > 0) and flips a = −b (eigenvalue −1, length −2a² < 0).
interface EG { keep: boolean; s: V2 }
const EG_P: V2 = [4.4, 0];
const egHyp = (sa: number, sb: number, dash: boolean): El2 => ({ k: 'param', f: (t) => [sa * t, (sb * 0.5) / t], from: 0.19, to: 2.7, role: 'fixed', width: 1.5, ...(dash ? { dash } : {}) });
P.push(defineProbe<EG, V2>({
  id: 'lie.hyperbolic-metric/eigen-twists', concept: 'lie.hyperbolic-metric', pattern: 'place-vector', prompt: 'Aim at a twist H only stretches.', difficulty: 3,
  promptFor: (i) => (i.keep ? 'Aim at a twist that H keeps.' : 'Aim at a twist that H flips.'),
  generate: (r) => ({ keep: r() < 0.5, s: r.pick([[2, 0.6], [0.6, 2], [-2, 0.7], [2, -0.6], [-0.6, 2]] as V2[]) }),
  scene: () => scene2([-3.2, -3, 6.2, 3],
    seg([-2.9, 0], [2.9, 0], 'fixed', 1.5), seg([0, -2.8], [0, 2.8], 'fixed', 1.5),
    txt([2.6, -0.35], 'v∥', 15, 'fixed'), txt([0.4, 2.7], 'ω∥', 15, 'fixed'),
    egHyp(1, 1, false), egHyp(-1, -1, false), egHyp(-1, 1, true), egHyp(1, -1, true),
    txt([2.3, 0.6], '+1', 14, 'fixed'), txt([-2.3, 0.6], '−1', 14, 'fixed'),
    txt([EG_P[0], 2.2], 'v = a·ê, ω = b·ê', 15, 'fixed'),
    txt([EG_P[0], 1.4], 'H(a, b) = (b, a)', 18, 'accent'),
    txt([EG_P[0], 0.5], '⟨ξ, ξ⟩_H = 2ab', 17),
    txt([EG_P[0], -0.6], 'solid: = +1', 14, 'fixed'), txt([EG_P[0], -1.1], 'dashed: = −1', 14, 'fixed')),
  widget: (i) => ({ k: 'vector', from: [0, 0], start: i.s, snap: 0.1 }),
  truth: (i) => (i.keep ? [1.8, 1.8] : [-1.8, 1.8]),
  judge: (q, i) => {
    if (len2(q) < 0.5) return { ok: false, err: 1 };
    const e = lineErr(q, (i.keep ? 1 : -1) * PI / 4);
    return { ok: e <= Math.sin(8 * DEG), err: e };
  },
  live: (_i, q) => (len2(q) < 0.3 ? [] : [arr([0, 0], [q[1], q[0]], 'pred', 'Hξ', 1.5)]),
  reveal: (i) => {
    const t: V2 = i.keep ? [1.8, 1.8] : [-1.8, 1.8];
    return [seg(mul2(t, -1.3), mul2(t, 1.3), 'truth', 1.5, true), truthArrow([0, 0], t, i.keep ? 'Hξ = ξ' : 'Hξ = −ξ'),
      truthText([EG_P[0], -2.0], i.keep ? '2a² > 0' : '−2a² < 0', 17)];
  },
  hints: (i) => [
    [box([EG_P[0], 1.4], 3.2, 0.6)],
    [note([EG_P[0], -2.0], 'H mirrors (a, b)', 15)],
    [seg([-2.4, -2.4], [2.4, 2.4], 'hint', 2, true), note([-1.6, -2.6], 'mirror: a = b', 14)],
    [note([EG_P[0], -2.6], i.keep ? 'on the mirror' : 'across the mirror', 15)],
  ],
  misconceptions: [
    { test: (q) => len2(q) >= 0.5 && (lineErr(q, 0) < 0.17 || lineErr(q, PI / 2) < 0.17), hint: () => [note([-1.6, 2.5], 'H swaps a and b', 15)] },
    { test: (q, i) => len2(q) >= 0.5 && lineErr(q, (i.keep ? -1 : 1) * PI / 4) < 0.14, hint: (i) => [note([-1.6, 2.5], i.keep ? 'that one H flips' : 'that one H keeps', 15)] },
  ],
}));

// Which nonzero twist pairs to zero with every twist under Ψ = [0 βI; βI γI]? With β ≠ 0 none does (Ψ is nondegenerate,
// like ⟨·,·⟩_H); with β = 0 the form only reads ω, so every pure slide does.
type NP = TK | 'none';
interface NN { be: number; ga: number; ord: NP[] }
const nnCell = (x: number) => (x === 0 ? '0' : x === 1 ? 'I' : `${x}I`);
const NN_M: V2 = [-2.2, 0.6];
P.push(defineProbe<NN, number>({
  id: 'lie.hyperbolic-metric/no-null-partner', concept: 'lie.hyperbolic-metric', pattern: 'pick-picture', prompt: 'Which twist pairs to zero with every twist?', difficulty: 3,
  generate: (r) => {
    const [be, ga] = r.pick([[1, 0], [1, 0], [1, 1], [2, 1], [0, 1], [0, 2], [0, 1]] as [number, number][]);
    return { be, ga, ord: r.shuffle([r.pick(SLIDES), 'spin', r.pick(['screw', 'leftscrew'] as TK[]), 'none'] as NP[]) };
  },
  scene: (i) => scene2([-5, -3, 5, 3],
    txt([NN_M[0] - 1.9, NN_M[1]], 'Ψ =', 22),
    ...bmat(NN_M, [['0', nnCell(i.be)], [nnCell(i.be), nnCell(i.ga)]], 1.0, 0.65, 'accent', 20),
    txt([bcell(NN_M, 2, 2, 0, 0, 1.0, 0.65)[0], NN_M[1] + 0.95], 'v', 14, 'fixed'), txt([bcell(NN_M, 2, 2, 0, 1, 1.0, 0.65)[0], NN_M[1] + 0.95], 'ω', 14, 'fixed'),
    i.be === 1 && i.ga === 0 && txt([-2.2, -0.6], '= ⟨·, ·⟩_H', 17, 'fixed'),
    txt([2.4, 1.3], 'Ψ(ξ₁, ξ₂) =', 18), txt([2.4, 0.6], `${i.be ? `${i.be === 1 ? '' : i.be}(v₁·ω₂ + v₂·ω₁)` : ''}${i.be && i.ga ? ' + ' : ''}${i.ga ? `${i.ga === 1 ? '' : i.ga}ω₁·ω₂` : ''}`, 17),
    txt([0, -1.6], '= 0 for every ξ₂', 18, 'accent'),
    txt([0, -2.4], 'dashed: spin axis', 14, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => (k === 'none' ? textCard('none', 24) : twistCard(k))) }),
  truth: (i) => (i.be ? i.ord.indexOf('none') : i.ord.findIndex((k) => SLIDES.includes(k as TK))),
  reveal: (i) => [truthText([0, 2.5], i.be ? 'each has a partner' : 'ω = 0: unseen', 17)],
  hints: (i) => [
    [box(bcell(NN_M, 2, 2, 0, 1, 1.0, 0.65), 0.8, 0.55)],
    [note([2.4, -0.4], 'test a pure slide', 15)],
    [note([2.4, 2.2], i.be ? 'slide · spin: β v·ω' : 'Ψ reads only ω', 15)],
    [note([0, 2.5], i.be ? 'spin · slide too' : 'ω = 0 ⇒ Ψ = 0', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.be > 0 && SLIDES.includes(i.ord[p] as TK), hint: () => [note([0, 2.0], 'β pairs slides with spins', 15)] },
    { test: (p, i) => i.be === 0 && i.ord[p] === 'none', hint: () => [note([0, 2.0], 'β = 0: slides vanish', 15)] },
  ],
}));

// ═════════════ lie.little-ad ═════════════
// ad_ω on so(3) is the matrix ω̂: column j is ω × e_j.
interface LA { w: V3; i: number; j: number }
const LA_M: V2 = [1.6, -0.2];
const laVal = ({ w, i, j }: LA) => hat(w)[i]![j]!;
P.push(defineProbe<LA, number>({
  id: 'lie.little-ad/matrix-entry', concept: 'lie.little-ad', pattern: 'set-value', prompt: 'Set the marked entry of ad_ω.', difficulty: 2,
  generate: (r) => tryGen(r, () => {
    const i = r.int(0, 2); let j = r.int(0, 2); if (j === i) j = (i + 1 + r.int(0, 1)) % 3;
    return { w: [r.int(-3, 3), r.int(-3, 3), r.int(-3, 3)] as V3, i, j };
  }, (x) => laVal(x) !== 0 && x.w.filter((c) => c !== 0).length >= 2),
  scene: (x) => {
    const rows = [0, 1, 2].map((a) => [0, 1, 2].map((b) => (a === x.i && b === x.j ? '?' : a === b ? '0' : '·')));
    return scene2([-5, -3, 5, 3],
      txt([-2.9, 1.4], `ω = ${tup(x.w)}`, 24, 'accent'),
      txt([-2.9, 0.2], 'ad_ω(η) = [ω, η]', 18),
      txt([-2.9, -0.6], '= ω × η', 18),
      txt([LA_M[0] - 1.9, LA_M[1]], 'ad_ω =', 20),
      ...bmat(LA_M, rows, 0.9, 0.7, 'given', 22),
      ...[0, 1, 2].map((b) => txt([bcell(LA_M, 3, 3, 0, b, 0.9, 0.7)[0], LA_M[1] + 1.45], `e_${b + 1}`, 14, 'fixed')));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, start: 0, display: 'slider' }),
  truth: laVal,
  reveal: (x) => [truthText(bcell(LA_M, 3, 3, x.i, x.j, 0.9, 0.7), n(laVal(x)), 24)],
  hints: (x) => {
    const col = cross(x.w, [0, 1, 2].map((k) => (k === x.j ? 1 : 0)));
    return [
      [box(bcell(LA_M, 3, 3, x.i, x.j, 0.9, 0.7), 0.7, 0.6)],
      [note([LA_M[0], -2.0], `column ${x.j + 1} = ω × e_${x.j + 1}`, 16)],
      [note([-2.9, -1.6], `entry = ± ω_${3 - x.i - x.j + 1}`, 16)],
      [note([LA_M[0], -2.7], `ω × e_${x.j + 1} = (${col.map((c, k) => (k === x.i ? '?' : n(c))).join(', ')})`, 16)],
    ];
  },
  misconceptions: [{ test: (p, x) => p === -laVal(x), hint: () => [note([-2.9, 2.4], 'mind the sign pattern', 15)] }],
}));

// Draw ad_ω(η) = ω × η for ω out of (or into) the page: η turned 90° and scaled by |ω|.
interface LD { w: number; eta: V2 }
const ldT = ({ w, eta }: LD): V2 => c2(mul2(perp(eta), w));
P.push(defineProbe<LD, V2>({
  id: 'lie.little-ad/draw-ad', concept: 'lie.little-ad', pattern: 'place-vector', prompt: 'Draw ad_ω(η) = ω × η.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ w: r.pick([1, 2, -1, 0.5, -2]), eta: [r.int(-2, 2), r.int(-2, 2)] as V2 }),
    (i) => len2(i.eta) > 0.5 && len2(ldT(i)) <= 3.0 && len2(ldT(i)) >= 0.9),
  scene: ({ w, eta }) => scene2([-4.6, -3.3, 4.6, 3.3], grid(1),
    circ([0, 0], 0.22, 'accent', 2.5),
    w > 0 ? pt([0, 0], 'accent', undefined, 4) : seg([-0.15, -0.15], [0.15, 0.15], 'accent', 2.5),
    w < 0 && seg([-0.15, 0.15], [0.15, -0.15], 'accent', 2.5),
    txt([-3.2, 2.8], `|ω| = ${n(Math.abs(w))}, ${w > 0 ? 'out of page' : 'into page'}`, 16, 'accent'),
    arr([0, 0], eta, 'given', 'η', 3)),
  widget: ({ eta }) => ({ k: 'vector', from: [0, 0], start: eta, snap: 0.25 }),
  truth: ldT,
  tolerance: 0.25,
  reveal: (i) => [truthArrow([0, 0], ldT(i), 'ω × η')],
  hints: (i) => {
    const a = Math.atan2(i.eta[1], i.eta[0]), s = Math.sign(i.w), q = unit2(perp(i.eta));
    return [
      [ring([0, 0], 0.45)],
      [arcR([0, 0], 0.9, Math.min(a, a + s * PI / 2), Math.max(a, a + s * PI / 2), 'hint'), nudge(c2(mul2(u2(a + s * PI / 2.6), 0.9)), c2(mul2(u2(a + s * PI / 2), 0.9)), s > 0 ? 'turn 90° left' : 'turn 90° right')],
      [seg(c2(mul2(q, -3.2)), c2(mul2(q, 3.2)), 'hint', 1.5, true)],
      [circ([0, 0], len2(ldT(i)), 'hint', 1.5, true), note([2.6, -2.8], `length |ω||η| = ${n(len2(ldT(i)), 2)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, mul2(ldT(i), -1)) < 0.3, hint: () => [note([2.6, 2.8], 'right-hand rule: check turn', 15)] },
    { test: (p, i) => dist2(p, i.eta) < 0.3, hint: () => [note([2.6, 2.8], 'ω × η is ⟂ η', 15)] },
    { test: (p, i) => Math.abs(i.w) !== 1 && dist2(p, c2(mul2(perp(i.eta), Math.sign(i.w)))) < 0.3, hint: () => [note([2.6, 2.8], 'length scales by |ω|', 15)] },
  ],
}));

// ═════════════ lie.killing-form ═════════════
// tr(ω̂ ω̂): the diagonal of ω̂² holds −(ω_j² + ω_k²), so the trace is −2|ω|².
const KS_W: V3[] = [[0, 0, 1], [0, 0, 2], [0, 1, 1], [1, 0, 2], [0, 2, 1], [1, 1, 1], [2, 0, 0], [1, 2, 0], [0, 0, 3], [2, 1, 1], [1, 2, 2]];
const ksGen = (r: Rng): V3 => { const w = r.pick(KS_W); const p = r.shuffle([0, 1, 2]); return v3c(p.map((k) => w[k]! * (r() < 0.3 ? -1 : 1))); };
const ksDiag = (w: V3) => [0, 1, 2].map((k) => -(dot(w, w) - w[k]! * w[k]!));
const KS_M: V2 = [-2.6, -0.3];
const hatRows = (w: V3) => hat(w).map((row) => row.map((x) => n(x + 0)));
P.push(defineProbe<{ w: V3 }, number>({
  id: 'lie.killing-form/trace-so3', concept: 'lie.killing-form', pattern: 'set-value', prompt: 'Set the trace of the squared matrix.', difficulty: 3,
  generate: (r) => ({ w: ksGen(r) }),
  scene: ({ w }) => scene2([-5, -3, 5, 3],
    txt([-2.6, 2.4], `ω = ${tup(w)}`, 22, 'accent'),
    txt([KS_M[0] - 2.05, KS_M[1]], 'ω̂ =', 20),
    ...bmat(KS_M, hatRows(w), 0.9, 0.7, 'given', 20),
    txt([2.6, 1.2], 'tr(ω̂ ω̂) = ?', 22, 'accent'),
    txt([2.6, 0.3], 'tr: add the diagonal', 15, 'fixed')),
  widget: () => ({ k: 'value', min: -20, max: 2, step: 1, start: 0, display: 'slider' }),
  truth: ({ w }) => -2 * dot(w, w),
  reveal: ({ w }) => [truthText([2.6, -0.6], ksDiag(w).map((x) => `(${n(x)})`).join(' + '), 17), truthText([2.6, -1.4], `= ${n(-2 * dot(w, w))}`, 22)],
  hints: ({ w }) => {
    const d = ksDiag(w);
    return [
      [box(KS_M, 3.3, 2.6)],
      [note([2.6, -0.6], 'diagonal of ω̂ ω̂', 15)],
      [box(bcell(KS_M, 3, 3, 0, 1, 0.9, 0.7), 2.7, 0.55), box(bcell(KS_M, 3, 3, 1, 0, 0.9, 0.7), 0.7, 2.1), note([-2.6, -1.9], 'row 1 · column 1', 15)],
      [note([2.6, -1.4], `(ω̂ ω̂)_{11} = ${n(d[0]!)}`, 16), note([2.6, -2.1], 'each: −(two ω²)', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { w }) => p === -dot(w, w), hint: () => [note([2.6, 2.3], 'three entries, each two squares', 15)] },
    { test: (p, { w }) => p === 2 * dot(w, w) || p > 0, hint: () => [note([2.6, 2.3], 'row · column: negative here', 15)] },
    { test: (p) => p === 0, hint: () => [note([2.6, 2.3], 'multiply first, then add', 15)] },
  ],
}));

// ad_ξ on se(3) is block upper-triangular [ω̂ v̂; 0 ω̂]: v̂ never reaches the diagonal, so tr(ad_ξ ad_ξ) = 2 tr(ω̂ω̂) = −4|ω|².
interface KB { w: V3; v: V3 }
const KB_C: V2 = [-2.0, -0.4], KB_S = 1.1;
const kbVal = ({ w }: KB) => -4 * dot(w, w);
const kbBlock = (i: number, j: number): V2 => [KB_C[0] + (j - 0.5) * 2 * KB_S, KB_C[1] - (i - 0.5) * 2 * KB_S];
P.push(defineProbe<KB, number>({
  id: 'lie.killing-form/block-trace', concept: 'lie.killing-form', pattern: 'set-value', prompt: 'Set the trace of the squared block matrix.', difficulty: 3,
  generate: (r) => ({ w: ksGen(r), v: v3c([r.pick([1, 2, -3, 4]), r.pick([0, -2, 3]), r.pick([2, -1, 5])]) }),
  scene: (i) => scene2([-5, -3, 5, 3],
    txt([-2.0, 2.55], 'ad_ξ (6 × 6)', 17),
    rect(KB_C[0] - 2 * KB_S, KB_C[1], KB_C[0], KB_C[1] + 2 * KB_S, 'accent', true, 1.5), rect(KB_C[0], KB_C[1] - 2 * KB_S, KB_C[0] + 2 * KB_S, KB_C[1], 'accent', true, 1.5),
    rect(KB_C[0], KB_C[1], KB_C[0] + 2 * KB_S, KB_C[1] + 2 * KB_S, 'fixed', false, 1.5), rect(KB_C[0] - 2 * KB_S, KB_C[1] - 2 * KB_S, KB_C[0], KB_C[1], 'fixed', false, 1.5),
    txt(kbBlock(0, 0), 'ω̂', 24), txt(kbBlock(0, 1), 'v̂', 24), txt(kbBlock(1, 0), '0', 24, 'fixed'), txt(kbBlock(1, 1), 'ω̂', 24),
    txt([2.7, 2.1], `v = ${tup(i.v)}`, 18), txt([2.7, 1.4], `ω = ${tup(i.w)}`, 18, 'accent'),
    txt([2.7, 0.2], 'tr(ad_ξ ad_ξ) = ?', 20, 'accent'),
    txt([2.7, -0.6], 'ξ = (v, ω)', 15, 'fixed')),
  widget: () => ({ k: 'value', min: -40, max: 2, step: 1, start: 0, display: 'slider' }),
  truth: kbVal,
  reveal: (i) => [
    truthText(c2(add2(kbBlock(0, 0), [0, -0.5])), 'ω̂²', 18), truthText(c2(add2(kbBlock(1, 1), [0, -0.5])), 'ω̂²', 18),
    truthText([2.7, -1.5], `2 × (${n(-2 * dot(i.w, i.w))}) = ${n(kbVal(i))}`, 19)],
  hints: (i) => [
    [box(kbBlock(0, 0), 2 * KB_S, 2 * KB_S), box(kbBlock(1, 1), 2 * KB_S, 2 * KB_S)],
    [note([2.7, -1.5], 'v̂ stays off-diagonal', 15)],
    [note([2.7, -2.1], 'tr(ω̂ ω̂) = −2|ω|²', 16)],
    [note([2.7, -2.7], `two blocks, |ω|² = ${dot(i.w, i.w)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => p === -2 * dot(i.w, i.w), hint: () => [note([-2.0, -2.85], 'both ω̂ blocks count', 15)] },
    { test: (p, i) => p < kbVal(i), hint: () => [note([-2.0, -2.85], 'v̂ is off the diagonal', 15)] },
    { test: (p, i) => p === -kbVal(i), hint: () => [note([-2.0, -2.85], 'ω̂ ω̂ has negative diagonal', 15)] },
  ],
}));

// ⟨ξ, ξ⟩_K = −4 ω·ω on se(3): the slide part v never enters.
interface KF { wz: number; v2: V3 }
const kfW = ({ wz }: KF): V3 => [0, 0, wz];
const kfVal = (i: KF) => -4 * i.wz * i.wz;
const KF_C: V2 = [1.4, 0.9];
P.push(defineProbe<KF, number>({
  id: 'lie.killing-form/ignores-v', concept: 'lie.killing-form', pattern: 'set-value', prompt: 'Set the Killing length of ξ₂.', difficulty: 3,
  generate: (r) => {
    const one = r() < 0.34, wz = one ? r.sign() : r.pick([2, -2, 3]);
    const v2 = tryGen(r, () => [r.pick([2, 3, 4, 5, -1]), r.pick([-1, 0, 1]), r.pick([1, 5, -2, 0])] as V3, (v) => Math.hypot(v[0], v[1]) >= (one ? 3 : 2));
    return { wz, v2 };
  },
  scene: (i) => scene2([-5, -3, 5, 3],
    rect(-4.8, -1.4, -0.4, 2.4, 'fixed', false, 1), rect(0.4, -1.4, 4.8, 2.4, 'fixed', false, 1),
    ...axisDot([-2.6, 0.9], 1, 'accent', 0.5), txt([-2.6, 2.0], 'ξ₁: spin only', 15),
    txt([-2.6, -0.4], 'v₁ = (0, 0, 0)', 15), txt([-2.6, -0.95], 'ω₁ = (0, 0, 1)', 15, 'accent'),
    ...axisDot(KF_C, i.wz, 'accent', 0.35 + 0.15 * Math.abs(i.wz)),
    arr(KF_C, c2(add2(KF_C, [0.5 * i.v2[0], 0.5 * i.v2[1]])), 'given', 'v₂', 3), txt([3.6, 2.0], 'ξ₂', 15),
    txt([2.6, -0.4], `v₂ = ${tup(i.v2)}`, 15), txt([2.6, -0.95], `ω₂ = ${tup(kfW(i))}`, 15, 'accent'),
    txt([-2.6, -2.2], '⟨ξ₁, ξ₁⟩_K = −4', 20), txt([2.6, -2.2], '⟨ξ₂, ξ₂⟩_K = ?', 20, 'accent'),
    txt([0, 2.7], 'K = tr(ad_ξ ad_η)', 16, 'fixed')),
  widget: () => ({ k: 'value', min: -40, max: 4, step: 1, start: 0, display: 'slider' }),
  truth: kfVal,
  reveal: (i) => [truthText([2.6, -2.8], `= −4 × ${i.wz * i.wz} = ${n(kfVal(i))}`, 18)],
  hints: (i) => [
    [box([2.6, -0.95], 3.4, 0.5), seg([1.0, -0.4], [4.2, -0.4], 'hint', 2.5)],
    [note([0, -2.8], 'K reads only ω', 15)],
    [note([-2.6, -2.8], 'negative, like ξ₁', 15)],
    [note([0, 1.95], `ω₂·ω₂ = ${i.wz * i.wz}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => i.wz * i.wz !== 1 && p === -4, hint: () => [note([2.6, -2.75], 'K grows with ω', 15)] },
    { test: (p, i) => p === -kfVal(i) || p === 4, hint: () => [note([2.6, -2.75], 'K is negative here', 15)] },
    { test: (p, i) => p === -4 * Math.abs(i.wz) && Math.abs(i.wz) !== 1, hint: () => [note([2.6, -2.75], 'K is quadratic in ω', 15)] },
    { test: (p, i) => p < kfVal(i), hint: () => [note([2.6, -2.75], 'v never enters K', 15)] },
  ],
}));

// Twist pictures in side view (z up): a block with a slide arrow, spin axis or screw.
type TK = 'slide' | 'slideUp' | 'slideDiag' | 'spin' | 'screw' | 'offspin' | 'leftscrew';
const twistCard = (k: TK, role: Role = 'accent', label?: string): Scene2 => {
  const V: Box4 = [-2, -1.5, 2, 1.6];
  const card = (v: Box4, ...els: (El2 | false)[]) => scene2(v, ...els, !!label && txt([0, -1.25], label, 14, 'fixed'));
  const blk = rect(-0.55, -0.9, 0.55, -0.2, 'fixed', true, 1.2);
  const curl = (x: number, y: number, ccw = true): El2[] => {
    const f = (s: number): V2 => [x + 0.55 * Math.cos(s), y + 0.16 * Math.sin(s)];
    const a0 = ccw ? -0.3 * PI : 1.3 * PI, a1 = ccw ? 1.15 * PI : -0.15 * PI;
    return [{ k: 'param', f, from: Math.min(a0, a1), to: Math.max(a0, a1), role, width: 2.5 }, arr(c2(f(a1 + (ccw ? -0.25 : 0.25))), c2(f(a1)), role, undefined, 2.5)];
  };
  const axisV = (x: number): El2 => seg([x, -1.3], [x, 1.4], role, 1.5, true);
  switch (k) {
    case 'slide': return card(V, blk, arr([-0.9, 0.4], [1.0, 0.4], role, undefined, 3.5));
    case 'slideUp': return card(V, blk, arr([0, -0.1], [0, 1.3], role, undefined, 3.5));
    case 'slideDiag': return card(V, blk, arr([-0.9, -0.1], [0.9, 1.1], role, undefined, 3.5));
    case 'spin': return card(V, blk, axisV(0), ...curl(0, 0.6));
    case 'screw': return card(V, blk, axisV(0), ...curl(0, 0.4), arr([0.25, 0.7], [0.25, 1.4], role, undefined, 2.5));
    case 'leftscrew': return card(V, blk, axisV(0), ...curl(0, 0.4, false), arr([0.25, 0.7], [0.25, 1.4], role, undefined, 2.5));
    case 'offspin': return card(V, blk, axisV(1.3), ...curl(1.3, 0.6));
  }
};
const SLIDES: TK[] = ['slide', 'slideUp', 'slideDiag'];

// A nonzero twist that pairs to zero with everything under K: a pure slide (ω = 0). Under H none does (H is nondegenerate).
type NT = 'slide' | 'slideUp' | 'slideDiag' | 'spin' | 'screw' | 'leftscrew' | 'none';
interface NTI { h: boolean; ord: NT[] }
const noneCard = (): Scene2 => card([-2, -1.5, 2, 1.6], circ([0, 0.1], 0.7, 'fixed', 2.5), seg([-0.7, -0.6], [0.7, 0.8], 'fixed', 2.5), txt([0, -1.25], 'none', 15, 'fixed'));
P.push(defineProbe<NTI, number>({
  id: 'lie.killing-form/null-twist', concept: 'lie.killing-form', pattern: 'pick-picture', prompt: 'Which twist pairs to zero with every twist?', difficulty: 3,
  generate: (r) => ({ h: r() < 0.5, ord: r.shuffle([r.pick(SLIDES), 'spin', r.pick(['screw', 'leftscrew'] as TK[]), 'none'] as NT[]) }),
  scene: (i) => scene2([-5, -3, 5, 3],
    i.h ? txt([0, 1.8], '⟨ξ, η⟩_H = v_ξ·ω_η + v_η·ω_ξ', 22) : txt([0, 1.8], '⟨ξ, η⟩_K = tr(ad_ξ ad_η)', 24),
    txt([0, 0.4], '= 0 for every η', 22, 'accent'),
    txt([0, -1.0], 'ξ ≠ 0', 20, 'fixed'),
    txt([0, -2.2], 'dashed: spin axis', 14, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => (k === 'none' ? noneCard() : twistCard(k))) }),
  truth: ({ h, ord }) => (h ? ord.indexOf('none') : ord.findIndex((k) => SLIDES.includes(k as TK))),
  reveal: (i) => [truthText([0, -2.7], i.h ? 'H: slides meet spins' : 'ω = 0: K is blind', 17)],
  hints: (i) => i.h ? [
    [box([0, 1.8], 7.0, 0.8)],
    [note([3.5, -0.4], 'test a pure slide', 15)],
    [note([-3.4, -0.4], 'η = a spin', 15)],
    [note([0, -2.7], 'slide · spin ≠ 0', 15)],
  ] : [
    [box([0, 1.8], 6.4, 0.8)],
    [note([3.5, -0.4], 'K = −4 ω₁·ω₂', 16)],
    [note([-3.4, -0.4], 'need ω = 0', 16)],
    [note([0, -2.7], 'no turning: ω = 0', 15)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'spin', hint: () => [note([0, 2.65], 'a spin has ω ≠ 0', 15)] },
    { test: (p, i) => i.h && SLIDES.includes(i.ord[p] as TK), hint: () => [note([0, 2.65], 'H pairs slides with spins', 15)] },
    { test: (p, i) => !i.h && i.ord[p] === 'none', hint: () => [note([0, 2.65], 'K never sees v', 15)] },
  ],
}));

// ═════════════ lie.no-bi-invariant-metric ═════════════
const BI_M: V2 = [-2.2, 0.5];
const biCell = (x: string) => (x === '0' ? '0' : x === '1' ? 'I' : x === '−1' ? '−I' : `${x}I`);
const biForm = (b: string, g: string): El2[] => [
  txt([BI_M[0] - 1.8, BI_M[1]], 'Ψ =', 22),
  ...bmat(BI_M, [['0', biCell(b)], [biCell(b), biCell(g)]], 1.0, 0.65, 'accent', 20),
  txt([bcell(BI_M, 2, 2, 0, 0, 1.0, 0.65)[0], BI_M[1] + 0.95], 'v', 14, 'fixed'), txt([bcell(BI_M, 2, 2, 0, 1, 1.0, 0.65)[0], BI_M[1] + 0.95], 'ω', 14, 'fixed'),
];
// Screws with |ω| = 1 and pitch h: v = hω, so Ψ(ξ, ξ) = 2βh + γ.
const zlScrew = (h: number) => twistCard(h > 0 ? 'screw' : 'leftscrew', 'accent', `h = ${n(h)}`);
type ZK = TK | 'trap';
interface ZL { be: number; ga: number; ht: number; ks: ZK[] }
P.push(defineProbe<ZL, number[]>({
  id: 'lie.no-bi-invariant-metric/zero-length', concept: 'lie.no-bi-invariant-metric', pattern: 'pick-picture', prompt: 'Pick twists every bi-invariant form calls zero.', difficulty: 3,
  generate: (r) => {
    const [be, ht] = r.pick([[1, -0.5], [1, -1], [-1, 0.5], [-1, 1], [2, -0.5], [-2, 0.5], [2, -1], [-2, 1]] as [number, number][]);
    const ks = tryGen(r, () => r.shuffle(['trap', ...r.shuffle([...SLIDES, 'spin', 'offspin', r.pick(['screw', 'leftscrew'] as TK[])]).slice(0, 3)] as ZK[]),
      (k) => { const s = k.filter((x) => SLIDES.includes(x as TK)).length; return s >= 1 && s <= 2; });
    return { be, ga: -2 * be * ht, ht, ks };
  },
  scene: (i) => scene2([-5, -3, 5, 3],
    ...biForm('β', 'γ'),
    txt([2.4, 1.0], 'Ψ(ξ, ξ) =', 20), txt([2.4, 0.2], '2β v·ω + γ ω·ω', 20),
    txt([2.4, -0.7], `e.g. β = ${n(i.be)}, γ = ${n(i.ga)}`, 15, 'fixed'),
    txt([0, -1.6], 'for every β and γ', 16, 'fixed'),
    txt([0, -2.4], 'cards: |ω| = 1', 14, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.ks.map((k) => (k === 'trap' ? zlScrew(i.ht) : k === 'screw' ? zlScrew(2) : k === 'leftscrew' ? zlScrew(-2) : twistCard(k))) }),
  truth: ({ ks }) => ks.map((k, j) => (SLIDES.includes(k as TK) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, 2.5], pickMarks(ks.map((k) => SLIDES.includes(k as TK))), 18)],
  hints: (i) => [
    [box(bcell(BI_M, 2, 2, 0, 0, 1.0, 0.65), 0.8, 0.55)],
    [note([2.4, 1.8], 'both terms need ω', 15)],
    [note([-2.4, -0.7], 'ω = 0 ⇒ Ψ = 0', 16)],
    [note([0, 2.5], i.ks.includes('trap') ? 'other β, γ: test' : 'no turning: ω = 0', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 'trap'), hint: () => [note([2.4, -1.2], 'zero here, not always', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 'spin' || ks[j] === 'offspin'), hint: () => [note([2.4, -1.2], 'γ ω·ω > 0 for spins', 15)] },
  ],
}));

// No β, γ make Ψ positive on every nonzero twist: pure slides always get 0. Per seed, find which twists this form calls ≤ 0.
type NS = 'slide' | 'spin' | 'right' | 'left';
interface NSI { be: number; ga: number; h: number; ks: NS[] }
const nsVal = (i: NSI, k: NS) => (k === 'slide' ? 0 : k === 'spin' ? i.ga : 2 * i.be * (k === 'right' ? i.h : -i.h) + i.ga);
const nsCard = (i: NSI, k: NS): Scene2 => (k === 'slide' ? twistCard('slide', 'accent', 'pure slide') : k === 'spin' ? twistCard('spin', 'accent', 'h = 0')
  : twistCard(k === 'right' ? 'screw' : 'leftscrew', 'accent', `h = ${n(k === 'right' ? i.h : -i.h)}`));
P.push(defineProbe<NSI, number[]>({
  id: 'lie.no-bi-invariant-metric/no-setting', concept: 'lie.no-bi-invariant-metric', pattern: 'pick-picture', prompt: 'Pick twists whose length is not positive.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ be: r.pick([0, 1, -1, 2, -2]), ga: r.int(1, 5), h: r.pick([0.5, 1, 2]), ks: r.shuffle(['slide', 'spin', 'right', 'left'] as NS[]) }),
    (i) => i.ks.every((k) => nsVal(i, k) !== 0 || k === 'slide')),
  scene: (i) => scene2([-5, -3, 5, 3],
    ...biForm(n(i.be), n(i.ga)),
    txt([2.4, 1.0], 'Ψ(ξ, ξ) =', 20), txt([2.4, 0.2], '2β v·ω + γ ω·ω', 20),
    txt([2.4, -0.6], `β = ${n(i.be)}, γ = ${n(i.ga)}`, 17, 'accent'),
    txt([0, -1.6], 'cards: |ω| = 1, v = hω', 15, 'fixed'),
    txt([0, -2.4], 'dashed: spin axis', 14, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.ks.map((k) => nsCard(i, k)) }),
  truth: (i) => i.ks.map((k, j) => (nsVal(i, k) <= 0 ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => [...i.ks.map((k, j) => truthText([-3.9 + 2.6 * j, 2.5], `${letter(j)}: ${n(nsVal(i, k))}`, 17)), truthText([2.4, -1.1], 'slide: always 0', 16)],
  hints: (i) => [
    [box(bcell(BI_M, 2, 2, 0, 0, 1.0, 0.65), 0.8, 0.55)],
    [note([-2.2, -0.6], 'slide: ω = 0', 15)],
    [note([2.4, 1.75], 'screw: v·ω = h', 15)],
    [note([2.4, -1.1], `Ψ = ${n(2 * i.be)}h + ${n(i.ga)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => !p.some((j) => i.ks[j] === 'slide'), hint: () => [note([0, 2.5], 'a slide gives Ψ = 0', 15)] },
    { test: (p, i) => p.some((j) => i.ks[j] === 'spin'), hint: () => [note([0, 2.5], 'spin: Ψ = γ > 0', 15)] },
  ],
}));

// ═════════════ lie.left-invariant-metrics-se3 ═════════════
// Moving the reference origin changes a spin's length unless the axis is equally far from both origins.
type OK = 'slide' | 'bisect' | 'atO' | 'nearO' | 'nearOp';
interface OM { phi: number; ks: OK[] }
const OM_O: V2 = [-0.7, -0.75];
const omOp = (phi: number): V2 => c2(add2(OM_O, rot2v([1.4, 0], phi * DEG)));
const omAxis = (k: OK, phi: number): V2 => {
  const O = OM_O, Op = omOp(phi), d = unit2(sub2(Op, O)), q = perp(d), mid = mul2(add2(O, Op), 0.5);
  if (k === 'bisect') return c2(add2(mid, mul2(q, 1.35)));
  if (k === 'atO') return O;
  if (k === 'nearO') return c2(add2(add2(O, mul2(q, 1.2)), mul2(d, -0.3)));
  return c2(add2(add2(Op, mul2(q, 1.1)), mul2(d, 0.4)));
};
const omChanges = (k: OK) => k === 'atO' || k === 'nearO' || k === 'nearOp';
const omCard = (k: OK, phi: number): Scene2 => {
  const Op = omOp(phi);
  return card([-2.2, -1.6, 2.2, 1.6],
    arr(OM_O, Op, 'fixed', undefined, 1.5), pt(OM_O, 'fixed', 'O', 5), pt(Op, 'given', 'O′', 5),
    ...(k === 'slide' ? [arr([-1.2, 0.9], [0.9, 0.9], 'accent', undefined, 3)] : axisDot(omAxis(k, phi), 1, 'accent', 0.35)));
};
P.push(defineProbe<OM, number[]>({
  id: 'lie.left-invariant-metrics-se3/origin-move', concept: 'lie.left-invariant-metrics-se3', pattern: 'pick-picture', prompt: 'Move O to O′: pick twists whose length changes.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([0, 25, -25, 40]), ks: r.shuffle(['slide', 'bisect', 'atO', 'nearO', 'nearOp'] as OK[]).slice(0, 4) }),
  scene: ({ phi }) => {
    const Op = omOp(phi);
    return scene2([-5, -3, 5, 3],
      arr(mul2(OM_O, 2), mul2(Op, 2), 'fixed', undefined, 2), pt(mul2(OM_O, 2), 'fixed', 'O', 7), pt(mul2(Op, 2), 'given', 'O′', 7),
      ...axisDot([-3.2, 1.4], 1, 'accent', 0.45, 'spin'), arr([-4.4, -2.5], [-2.6, -2.5], 'accent', 'slide', 3),
      txt([2.6, 2.2], '‖ξ‖² = |v_O|² + ℓ²|ω|²', 20),
      txt([2.6, 1.3], 'v_O: velocity at O', 14, 'fixed'));
  },
  widget: ({ phi, ks }) => ({ k: 'pick', options: ks.map((k) => omCard(k, phi)), tall: true }),
  truth: ({ ks }) => ks.map((k, j) => (omChanges(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ phi, ks }) => {
    const O = mul2(OM_O, 2), Op = mul2(omOp(phi), 2);
    return [truthText([3.4, -1.9], pickMarks(ks.map(omChanges)), 18), truthText([3.4, -2.6], "same r: same length", 14),
      ...ks.flatMap((k, j): El2[] => {
        if (k === 'slide') return [];
        const a = mul2(omAxis(k, phi), 2);
        return [seg(a, O, 'truth', 1.5, true), seg(a, Op, 'truth', 1.5, true), pt(a, 'truth', letter(j), 5)];
      })];
  },
  hints: ({ phi }) => [
    [box([1.5, 2.2], 1.6, 0.6)],
    [note([2.6, 0.5], 'which point is O?', 15)],
    [note([2.6, -0.3], 'spin: |v_O| = |ω| r', 15)],
    [note([2.6, -1.1], 'same r: same length', 15), circ(mul2(OM_O, 2), 1.2, 'hint', 1.5, true), circ(mul2(omOp(phi), 2), 1.2, 'hint', 1.5, true)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 'slide'), hint: () => [note([2.6, -1.8], 'slides: every point alike', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 'bisect'), hint: () => [note([2.6, -1.8], 'equal distance, equal speed', 15)] },
  ],
}));

// The length scale ℓ that makes a θ-radian turn count like a d-metre slide: ℓθ = d.
interface LS { d: number; th: number; up: boolean }
const LS_T: V2 = [0.6, -2.7];
const lsMid = (th: number, p: number): V2 => c2(add2(LS_T, mul2(u2(th / 2), p + 0.45)));
P.push(defineProbe<LS, number>({
  id: 'lie.left-invariant-metrics-se3/length-scale', concept: 'lie.left-invariant-metrics-se3', pattern: 'set-value', prompt: 'Set ℓ so the turn counts like the slide.', difficulty: 3,
  generate: (r) => {
    const up = r() < 0.5;
    return { up, ...tryGen(r, () => ({ d: r.pick([0.5, 1, 1.5, 2, 2.5, 3]), th: r.pick([0.5, 1, 2]) }), (i) => i.d / i.th <= 3 && i.d / i.th >= 0.5 && !(i.th === 1 && r() < 0.6)) };
  },
  scene: ({ d, th, up }) => scene2([-5, -3.4, 5, 3.4],
    up ? arr([-4.5, -0.6], [-4.5, -0.6 + d], 'given', undefined, 4) : arr([-4.5, 2.6], [-4.5 + d, 2.6], 'given', undefined, 4),
    up ? txt([-3.5, -0.6 + d / 2], `slide ${n(d)} m`, 15) : txt([-4.5 + d / 2, 3.05], `slide ${n(d)} m`, 15),
    circ(LS_T, 0.13, 'accent', 2), pt(LS_T, 'accent', undefined, 3),
    arcR(LS_T, 0.75, 0, th, 'accent', false, `${n(th)} rad`), seg(LS_T, c2(add2(LS_T, [3.3, 0])), 'fixed', 1, true),
    txt([LS_T[0] - 1.4, LS_T[1] + 0.1], 'turn axis', 14, 'accent'),
    txt([3.0, 0.4], '‖ξ‖² = |v|² + ℓ²|ω|²', 17, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ d, th }) => cl(d / th),
  live: ({ th }, p) => p <= 0 ? [] : [
    seg(LS_T, c2(add2(LS_T, mul2(u2(th), p))), 'pred', 2), arcR(LS_T, p, 0, th, 'pred'),
    txt(lsMid(th, p), `ℓθ = ${n(p * th)}`, 14, 'pred'),
  ],
  reveal: ({ d, th }) => [arcR(LS_T, d / th, 0, th, 'truth'), truthText([3.0, -0.6], `ℓ = ${n(d / th)} m`, 20), truthText([3.0, -1.3], `${n(d / th)} × ${n(th)} = ${n(d)}`, 16)],
  hints: ({ d, th }) => [
    [ring(LS_T, 0.5), note([LS_T[0] + 1.8, LS_T[1] - 0.3], 'a point at ℓ', 14)],
    [note([3.0, 2.6], 'arc length = ℓ θ', 16)],
    [note([3.0, 1.9], `ℓ ${d / th >= 1.5 ? '>' : '<'} ${d / th >= 1.5 ? '1.25' : '1.75'} m`, 16)],
    [note([3.0, 1.2], `ℓ · ${n(th)} = ${n(d)}`, 18)],
  ],
  misconceptions: [
    { test: (p, { d, th }) => near(p, d * th) && !near(d * th, d / th), hint: () => [note([3.0, -2.0], 'divide by θ, not multiply', 15)] },
    { test: (p, { d, th }) => th !== 1 && near(p, d), hint: (i) => [note([3.0, -2.0], `the turn is ${n(i.th)} rad`, 15)] },
  ],
}));

// ═════════════ lie.screw-attributes-invariant ═════════════
// Pitch = v·ω / ω·ω: the same in every frame, though v looks different from B.
interface SP { w: number; h: number; c: V2; b: V2 }
const spV = ({ w, h, c, b }: SP): V3 => { const d = sub2(c, b); return v3c([w * d[1], -w * d[0], h * w]); };
P.push(defineProbe<SP, number>({
  id: 'lie.screw-attributes-invariant/frame-pitch', concept: 'lie.screw-attributes-invariant', pattern: 'set-value', prompt: 'Set the pitch of the twist seen from B.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ w: r.pick([1, 2]), h: r.sign() * r.pick([0.1, 0.2, 0.3, 0.5]), c: [r.int(-1, 1), r.int(-1, 0)] as V2, b: [r.int(-2, 2), r.int(-2, 2)] as V2 }),
    (i) => dist2(i.c, i.b) >= 1.5 && Math.abs(i.h * i.w) <= 2 && 0.78 * i.b[0] + 0.62 * i.b[1] >= -1.6),
  scene: (i) => {
    const q: V3 = [i.c[0], i.c[1], 0], S = Math.min(4 * PI, 2.4 / Math.abs(i.h)), z0 = i.h > 0 ? 0.15 : 0.15 + Math.abs(i.h) * S;
    const pts = helix(q, 0.5, i.h, z0, S, 60), v = spV(i);
    return scene3([
      floor3(5),
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 5, role: 'given' },
      { k: 'path3', pts: pts.slice(0, -2), role: 'given', width: 2.5 }, A3(pts[pts.length - 3]!, pts[pts.length - 1]!, 'given'),
      A3(q, [q[0], q[1], 0.5 * i.w + 0.3], 'accent', 'ω', 4),
      { k: 'frame3', g: homog(identity(3), q), len: 0.6, role: 'fixed', label: 'A' },
      { k: 'frame3', g: homog(identity(3), [i.b[0], i.b[1], 0]), len: 0.7, role: 'given', label: 'B' },
      T3(LEFT3(3.4, 2.9), 'seen from B:', 'given', 15),
      T3(LEFT3(3.4, 2.45), `v = ${tup(v)}`, 'given', 16),
      T3(LEFT3(3.4, 2.0), `ω = (0, 0, ${i.w})`, 'accent', 16),
    ], { distance: 8, target: [0, 0, 1.0] });
  },
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => i.h,
  reveal: (i) => {
    const S = Math.min(4 * PI, 2.4 / Math.abs(i.h)), z0 = i.h > 0 ? 0.15 : 0.15 + Math.abs(i.h) * S, x = i.c[0] + 0.75;
    return [T3([i.c[0], i.c[1], 3.2], `pitch = ${n(i.h)}`, 'truth', 18), T3([i.c[0], i.c[1], 2.75], 'same as A', 'truth', 15),
      S3([x, i.c[1], z0], [x, i.c[1], cl(z0 + 2 * PI * i.h)], 'truth', 3), T3([x + 0.5, i.c[1], cl(z0 + PI * i.h)], '2π|h| per turn', 'truth', 13)];
  },
  hints: (i) => [
    [ring3([i.c[0] + 0.5, i.c[1], 1.2], 0.45)],
    [note3(LEFT3(3.4, 1.5), 'only v along ω')],
    [note3([i.c[0] - 0.8, i.c[1] - 0.8, 0.1], i.h > 0 ? 'right-handed: > 0' : 'left-handed: < 0')],
    [note3(LEFT3(3.4, 1.05), `v·ω = ${n(i.h * i.w * i.w)}, ω·ω = ${i.w * i.w}`)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, Math.round((norm(spV(i)) / i.w) * 10) / 10, 0.05) && !near(p, i.h, 0.05), hint: () => [note3([0, 0, 3.6], 'only v along ω counts')] },
    { test: (p, i) => near(p, -i.h, 0.05), hint: () => [note3([0, 0, 3.6], 'check the screw’s hand')] },
  ],
}));

// Pitch and magnitude from the bi-invariant forms: H = 2h‖ω‖², K = −4‖ω‖² are the same in every frame, so B needs no numbers.
interface HKP { w: number; h: number; mode: 'pitch' | 'mag'; c: V2; b: V2 }
const hkH = (i: HKP) => cl(2 * i.h * i.w * i.w), hkK = (i: HKP) => -4 * i.w * i.w;
P.push(defineProbe<HKP, number>({
  id: 'lie.screw-attributes-invariant/hk-pitch', concept: 'lie.screw-attributes-invariant', pattern: 'set-value', prompt: 'Seen from B, set the pitch or rate.', difficulty: 3,
  promptFor: (i) => (i.mode === 'pitch' ? 'Seen from B, set the pitch.' : 'Seen from B, set the spin rate.'),
  generate: (r) => tryGen(r, () => ({ w: r.pick([1, 2, 3]), h: r.sign() * r.pick([0.1, 0.15, 0.2, 0.25, 0.3, 0.5]), mode: r.pick(['pitch', 'mag'] as const),
    c: [r.int(-1, 1), r.int(-1, 0)] as V2, b: [r.int(-2, 2), r.int(-2, 2)] as V2 }), (i) => dist2(i.c, i.b) >= 1.5 && 0.78 * i.b[0] + 0.62 * i.b[1] >= -1.6),
  scene: (i) => {
    const q: V3 = [i.c[0], i.c[1], 0], S = Math.min(4 * PI, 2.4 / Math.abs(i.h)), z0 = i.h > 0 ? 0.15 : 0.15 + Math.abs(i.h) * S;
    const pts = helix(q, 0.5, i.h, z0, S, 60);
    return scene3([
      floor3(5),
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 5, role: 'given' },
      { k: 'path3', pts: pts.slice(0, -2), role: 'given', width: 2.5 }, A3(pts[pts.length - 3]!, pts[pts.length - 1]!, 'given'),
      { k: 'frame3', g: homog(identity(3), q), len: 0.6, role: 'fixed', label: 'A' },
      { k: 'frame3', g: homog(rotZ(PI / 5), [i.b[0], i.b[1], 0]), len: 0.7, role: 'given', label: 'B' },
      T3(LEFT3(3.4, 2.9), 'seen from A:', 'given', 15),
      T3(LEFT3(3.4, 2.45), `⟨ξ, ξ⟩_H = ${n(hkH(i))}`, 'accent', 16),
      T3(LEFT3(3.4, 2.0), `⟨ξ, ξ⟩_K = ${n(hkK(i))}`, 'accent', 16),
      T3(LEFT3(3.4, 1.55), i.mode === 'pitch' ? 'pitch from B?' : '‖ω‖ from B?', 'given', 15),
    ], { distance: 8, target: [0, 0, 1.0] });
  },
  widget: (i) => (i.mode === 'pitch' ? { k: 'value', min: -1, max: 1, step: 0.05, start: 0, display: 'slider' } : { k: 'value', min: 0, max: 4, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => (i.mode === 'pitch' ? i.h : i.w),
  reveal: (i) => [T3([i.c[0], i.c[1], 3.2], i.mode === 'pitch' ? `h = −2H/K = ${n(i.h)}` : `‖ω‖ = √(−K/4) = ${i.w}`, 'truth', 17), T3([i.c[0], i.c[1], 2.75], 'same in A, B', 'truth', 15)],
  hints: (i) => [
    [ring3([i.b[0], i.b[1], 0.3], 0.5)],
    [note3(LEFT3(3.4, 1.1), 'H, K bi-invariant')],
    [note3([i.b[0], i.b[1], 1.3], 'same in B')],
    [note3(LEFT3(3.4, 0.65), i.mode === 'pitch' ? 'h = −2H/K' : '‖ω‖² = −K/4')],
  ],
  misconceptions: [
    { test: (p, i) => i.mode === 'pitch' && (near(p, hkH(i) / hkK(i), 0.03) || near(p, -hkH(i) / hkK(i), 0.03)), hint: () => [note3([0, 0, 3.7], 'pitch = −2H/K')] },
    { test: (p, i) => i.mode === 'pitch' && near(p, -i.h, 0.03), hint: () => [note3([0, 0, 3.7], 'H and K: mind signs')] },
    { test: (p, i) => i.mode === 'mag' && i.w !== 1 && near(p, i.w * i.w), hint: () => [note3([0, 0, 3.7], '−K/4 is ‖ω‖²')] },
  ],
}));

// The magnitude ‖ω‖ = √(−K/4) is frame-free: frame B is turned, so ω_B has new components but the same length.
const FM_W: V3[] = [[1, 2, 2], [2, 1, 2], [2, 2, 1], [0, 3, 4], [3, 0, 4], [4, 3, 0], [2, 3, 6], [3, 6, 2], [0, 0, 2], [2, 0, 0]];
interface FM { wB: V3; h: number; c: V2; b: V2 }
const fmM = (i: FM) => norm(i.wB);
/** The rotation (B's axes in A) that carries ω_B onto A's vertical: R ω_B = (0, 0, ‖ω‖). */
const fmR = (i: FM): Mat => {
  const u = sc3(i.wB, 1 / fmM(i)), k = cross(u, [0, 0, 1]), s = norm(k), c = u[2];
  if (s < 1e-9) return c > 0 ? identity(3) : rotX(PI);
  const K = hat(sc3(k as V3, 1 / s)), K2 = mul(K, K);
  return identity(3).map((row, a) => row.map((x, b) => x + s * K[a]![b]! + (1 - c) * K2[a]![b]!));
};
const fmVB = (i: FM): V3 => {
  const M = fmM(i), wA: V3 = [0, 0, M], q: V3 = [i.c[0], i.c[1], 0], p: V3 = [i.b[0], i.b[1], 0];
  const vA = add3(sc3(cross(wA, q) as V3, -1), sc3(wA, i.h));
  const vAtB = add3(vA, cross(wA, p) as V3);
  return v3c(mulV(transpose(fmR(i)), vAtB).map((x) => Math.round(x * 10) / 10));
};
P.push(defineProbe<FM, number>({
  id: 'lie.screw-attributes-invariant/frame-magnitude', concept: 'lie.screw-attributes-invariant', pattern: 'set-value', prompt: 'From turned frame B, set the spin rate.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const w = r.pick(FM_W), perm = r.shuffle([0, 1, 2]);
    return { wB: v3c(perm.map((k) => w[k]! * r.sign())), h: r.sign() * r.pick([0.1, 0.2, 0.3]), c: [r.int(-1, 1), r.int(-1, 0)] as V2, b: [r.int(-2, 2), r.int(-2, 2)] as V2 };
  }, (i) => dist2(i.c, i.b) >= 1.5 && 0.78 * i.b[0] + 0.62 * i.b[1] >= -1.6),
  scene: (i) => {
    const q: V3 = [i.c[0], i.c[1], 0], S = Math.min(4 * PI, 2.4 / Math.abs(i.h)), z0 = i.h > 0 ? 0.15 : 0.15 + Math.abs(i.h) * S;
    const pts = helix(q, 0.5, i.h, z0, S, 60);
    return scene3([
      floor3(5),
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 5, role: 'given' },
      { k: 'path3', pts: pts.slice(0, -2), role: 'given', width: 2.5 }, A3(pts[pts.length - 3]!, pts[pts.length - 1]!, 'given'),
      A3(q, [q[0], q[1], 1.6], 'accent', 'ω', 4),
      { k: 'frame3', g: homog(identity(3), q), len: 0.6, role: 'fixed', label: 'A' },
      { k: 'frame3', g: homog(fmR(i), [i.b[0], i.b[1], 0]), len: 0.8, role: 'given', label: 'B' },
      T3(LEFT3(3.4, 2.9), 'seen from B:', 'given', 15),
      T3(LEFT3(3.4, 2.45), `v_B = ${tup(fmVB(i))}`, 'given', 16),
      T3(LEFT3(3.4, 2.0), `ω_B = ${tup(i.wB)}`, 'accent', 16),
    ], { distance: 8, target: [0, 0, 1.0] });
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 0, display: 'slider' }),
  truth: fmM,
  reveal: (i) => [T3([i.c[0], i.c[1], 3.2], `‖ω‖ = ${n(fmM(i))}`, 'truth', 18), T3([i.c[0], i.c[1], 2.75], 'same as A', 'truth', 15)],
  hints: (i) => [
    [ring3(LEFT3(3.4, 2.0), 0.35)],
    [note3(LEFT3(3.4, 1.55), 'K reads only ω')],
    [note3(LEFT3(3.4, 1.1), '−K/4 = ω·ω')],
    [note3(LEFT3(3.4, 0.65), `ω_B·ω_B = ${dot(i.wB, i.wB)}`)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, Math.round(norm(fmVB(i)) * 2) / 2) && !near(p, fmM(i)), hint: () => [note3([0, 0, 3.7], 'v changes with frame')] },
    { test: (p, i) => near(p, i.wB.reduce((s, x) => s + Math.abs(x), 0)) && !near(p, fmM(i)), hint: () => [note3([0, 0, 3.7], 'length, not sum')] },
    { test: (p, i) => near(p, dot(i.wB, i.wB)), hint: () => [note3([0, 0, 3.7], 'take the square root')] },
  ],
}));

// Pitch is a length per radian: it scales with the length unit.
interface CP { unit: 'cm' | 'mm'; h: number }
const cpF = (u: 'cm' | 'mm') => (u === 'cm' ? 100 : 1000);
P.push(defineProbe<CP, number>({
  id: 'lie.screw-attributes-invariant/cm-pitch', concept: 'lie.screw-attributes-invariant', pattern: 'set-value', prompt: 'Switch units: set the new pitch.', difficulty: 2,
  generate: (r) => { const unit = r.pick(['cm', 'mm'] as const); return { unit, h: r.pick(unit === 'cm' ? [0.02, 0.03, 0.05, 0.08, 0.1] : [0.002, 0.005, 0.008, 0.01]) }; },
  scene: ({ unit, h }) => scene2([-5, -3, 5, 3],
    seg([-3, -2.7], [-3, 2.7], 'given', 1.5, true),
    { k: 'param', f: (s) => [-3 + 0.8 * Math.sin(s), -2.3 + 0.2 * s], from: 0, to: 4 * PI, role: 'accent', width: 2.5 },
    seg([-1.9, -2.3], [-1.9, -2.3 + 0.2 * 2 * PI], 'fixed', 2), txt([-1.0, -1.65], 'one turn', 14, 'fixed'),
    txt([2.3, 1.9], `pitch h = ${n(h, 3)} m/rad`, 20),
    txt([2.3, 0.9], unit === 'cm' ? '1 m = 100 cm' : '1 m = 1000 mm', 18, 'fixed'),
    txt([2.3, -0.3], `h in ${unit}/rad = ?`, 20, 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ unit, h }) => cl(h * cpF(unit)),
  reveal: ({ unit, h }) => [truthText([2.3, -1.3], `= ${n(cl(h * cpF(unit)))} ${unit}/rad`, 20)],
  hints: ({ unit }) => [
    [box([2.3, 1.9], 4.6, 0.7)],
    [note([2.3, -1.3], 'rise per radian', 15)],
    [note([2.3, -2.0], 'pitch is a length', 15)],
    [note([2.3, -2.6], `multiply by ${cpF(unit)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { unit, h }) => near(p, cl(h * 10)) && !near(h * 10, h * cpF(unit)), hint: (i) => [note([-1.0, 2.6], `1 m = ${cpF(i.unit)} ${i.unit}`, 15)] },
    { test: (p) => p === 0, hint: () => [note([-1.0, 2.6], 'pitch carries a length', 15)] },
  ],
}));

// ═════════════ lie.constraint-wrenches ═════════════
// Side view (x right, z up, y into the page) of a block resting flat on a table.
type BW = 'slideX' | 'lift' | 'spinZ' | 'tipY' | 'tipX' | 'Fz' | 'Fx' | 'Ty' | 'Tx' | 'Tz';
const BW_OK: Record<BW, boolean> = { slideX: true, spinZ: true, lift: false, tipY: false, tipX: false, Fz: true, Ty: true, Tx: true, Fx: false, Tz: false };
const BW_LBL: Record<BW, string> = { slideX: 'slide x', lift: 'lift z', spinZ: 'spin about z', tipY: 'tip about y', tipX: 'tip about x', Fz: 'force up', Fx: 'side push', Ty: 'torque about y', Tx: 'torque about x', Tz: 'torque about z' };
function bwEls(k: BW, role: Role, c: V2 = [0, -0.35], s = 1): El2[] {
  const P2 = (x: number, y: number): V2 => c2([c[0] + s * x, c[1] + s * y]);
  const flatCurl = (cx: number, cy: number, ax: number, ay: number): El2[] => {
    const f = (t: number): V2 => P2(cx + ax * Math.cos(t), cy + ay * Math.sin(t));
    return [{ k: 'param', f, from: -0.3 * PI, to: 1.15 * PI, role, width: 2.5 }, arr(f(0.9 * PI), f(1.15 * PI), role, undefined, 2.5)];
  };
  switch (k) {
    case 'slideX': return [arr(P2(-0.6, 0.6), P2(0.8, 0.6), role, undefined, 3.5)];
    case 'lift': return [arr(P2(0, 0.4), P2(0, 1.4), role, undefined, 3.5)];
    case 'spinZ': case 'Tz': return [seg(P2(0, -0.2), P2(0, 1.5), role, 1.5, true), ...flatCurl(0, 0.95, 0.6, 0.17)];
    case 'tipY': case 'Ty': return [{ k: 'param', f: (t) => P2(0.95 * Math.cos(t), 0.95 * Math.sin(t)), from: 0.2 * PI, to: 0.8 * PI, role, width: 2.5 }, arr(P2(0.95 * Math.cos(0.72 * PI), 0.95 * Math.sin(0.72 * PI)), P2(0.95 * Math.cos(0.8 * PI), 0.95 * Math.sin(0.8 * PI)), role, undefined, 2.5), pt(P2(0, 0), role, undefined, 3)];
    case 'tipX': case 'Tx': return [seg(P2(-1.4, 0), P2(1.4, 0), role, 1.5, true), ...flatCurl(1.1, 0, 0.14, 0.5)];
    case 'Fz': return [arr(P2(0.3, -1.1), P2(0.3, -0.38), role, undefined, 3.5)];
    case 'Fx': return [arr(P2(-1.5, 0), P2(-0.72, 0), role, undefined, 3.5)];
  }
}
const tableEls = (c: V2 = [0, -0.35], s = 1): El2[] => [
  seg([c[0] - 1.8 * s, c[1] - 0.35 * s], [c[0] + 1.8 * s, c[1] - 0.35 * s], 'fixed', 3),
  rect(c[0] - 0.7 * s, c[1] - 0.35 * s, c[0] + 0.7 * s, c[1] + 0.35 * s, 'fixed', true, 1.5),
];
const bwCard = (k: BW): Scene2 => card([-2.1, -1.7, 2.1, 1.7], ...tableEls(), ...bwEls(k, k.length === 2 ? 'accent' : 'given'), txt([0, -1.45], BW_LBL[k], 14, 'fixed'));
interface BT { motion: boolean; ks: BW[] }
P.push(defineProbe<BT, number[]>({
  id: 'lie.constraint-wrenches/block-table', concept: 'lie.constraint-wrenches', pattern: 'pick-picture', prompt: 'Pick what the table allows or supplies.', difficulty: 3,
  promptFor: (i) => (i.motion ? 'Pick every motion the table allows.' : 'Pick every wrench the table can supply.'),
  generate: (r) => { const motion = r() < 0.5; return { motion, ks: r.shuffle((motion ? ['slideX', 'lift', 'spinZ', 'tipY', 'tipX'] : ['Fz', 'Fx', 'Ty', 'Tx', 'Tz']) as BW[]).slice(0, 4) }; },
  scene: ({ motion }) => scene2([-5, -3, 5, 3],
    ...tableEls([0, -0.6], 1.9),
    arr([-4.2, -2.2], [-3.2, -2.2], 'x', 'x', 2.5), arr([-4.2, -2.2], [-4.2, -1.2], 'z', 'z', 2.5), txt([-4.2, -2.6], 'y into page', 13, 'fixed'),
    txt([0, 2.4], 'f(g) = 0: flat on table', 18), txt([3.3, 2.6], 'frictionless', 14, 'fixed'),
    txt([3.3, 2.0], motion ? 'free twists?' : 'constraint wrenches?', 16, motion ? 'given' : 'accent')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(bwCard), tall: true }),
  truth: ({ ks }) => ks.map((k, j) => (BW_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, 1.6], pickMarks(ks.map((k) => BW_OK[k])), 18)],
  hints: ({ motion }) => [
    [{ k: 'segment', a: [-1.33, -1.27], b: [1.33, -1.27], role: 'hint', width: 6 }],
    [note([3.3, 1.4], motion ? 'face stays flat' : 'pushes from below', 15)],
    [note([-3.3, 2.0], 'F·V = 0', 18)],
    motion ? [...bwEls('Fz', 'hint', [-3.0, 0.7], 0.6), ...bwEls('Ty', 'hint', [3.0, 0.1], 0.6), note([0, 1.4], 'blocked by these', 14)]
      : [...bwEls('slideX', 'hint', [-3.0, 0.2], 0.6), ...bwEls('spinZ', 'hint', [3.0, 0.0], 0.6), note([0, 1.4], 'these stay free', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 'lift' || ks[j] === 'tipY' || ks[j] === 'tipX'), hint: () => [note([0, 0.9], 'that breaks the flat contact', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 'Fx' || ks[j] === 'Tz'), hint: () => [note([0, 0.9], 'a frictionless table only pushes', 15)] },
    { test: (p, { ks, motion }) => !motion && ks.some((k, j) => (k === 'Tx' || k === 'Ty') && !p.includes(j)),
      hint: () => [note([0, 0.9], 'uneven push gives torque', 15), arr([-1.0, -2.6], [-1.0, -1.3], 'hint', undefined, 3), arr([1.0, -1.8], [1.0, -1.3], 'hint', undefined, 2)] },
  ],
}));

// A set of contact forces leaves 6 − rank free twist directions; the rank counts only the wrenches (f, p × f) that are new.
// Each force: [point on the box (relative to its centre), direction].
type FDF = [V3, V3];
const FD_UP: V3 = [0, 0, 1], FD_X: V3 = [1, 0, 0], FD_MX: V3 = [-1, 0, 0], FD_Y: V3 = [0, 1, 0];
const FD_SETS: FDF[][] = [
  [[[0.5, 0.3, -0.4], FD_UP]],
  [[[0.5, 0.3, -0.4], FD_UP], [[-0.6, -0.2, -0.4], FD_UP]],
  [[[0.5, 0.3, -0.4], FD_UP], [[-0.6, -0.2, -0.4], FD_UP], [[0.1, -0.4, -0.4], FD_UP]],
  [[[-0.6, 0, -0.4], FD_UP], [[0, 0, -0.4], FD_UP], [[0.6, 0, -0.4], FD_UP]],
  [[[-0.8, 0.2, 0.1], FD_X], [[0.8, 0.2, 0.1], FD_MX]],
  [[[-0.6, -0.35, -0.4], FD_UP], [[0.6, -0.35, -0.4], FD_UP], [[0.6, 0.35, -0.4], FD_UP], [[-0.6, 0.35, -0.4], FD_UP]],
  [[[-0.6, -0.35, -0.4], FD_UP], [[0.6, -0.35, -0.4], FD_UP], [[0.6, 0.35, -0.4], FD_UP], [[-0.8, 0.1, 0.1], FD_X]],
  [[[0.5, 0.3, -0.4], FD_UP], [[-0.6, -0.2, -0.4], FD_UP], [[0.1, -0.4, -0.4], FD_UP], [[-0.8, 0.1, 0.1], FD_X], [[0.2, -0.5, 0.1], FD_Y]],
  [[[0.5, 0.3, -0.4], FD_UP], [[-0.6, -0.2, -0.4], FD_UP], [[-0.8, 0.1, 0.1], FD_X]],
];
const fdW = ([p, f]: FDF) => [...f, ...cross([...p], [...f])];
/** Rank of a list of vectors (Gaussian elimination). */
function rankOf(rows: number[][]): number {
  const M = rows.map((r) => [...r]);
  let rk = 0;
  for (let c = 0; c < (M[0]?.length ?? 0) && rk < M.length; c++) {
    let piv = rk;
    for (let k = rk; k < M.length; k++) if (Math.abs(M[k]![c]!) > Math.abs(M[piv]![c]!)) piv = k;
    if (Math.abs(M[piv]![c]!) < 1e-9) continue;
    [M[rk], M[piv]] = [M[piv]!, M[rk]!];
    for (let k = 0; k < M.length; k++) if (k !== rk) { const t = M[k]![c]! / M[rk]![c]!; M[k] = M[k]!.map((x, j) => x - t * M[rk]![j]!); }
    rk++;
  }
  return rk;
}
const fdRank = (fs: FDF[]) => rankOf(fs.map(fdW));
/** The last force that adds nothing new (−1 if all are independent). */
const fdDep = (fs: FDF[]) => { for (let j = fs.length - 1; j >= 0; j--) if (fdRank(fs.filter((_, k) => k !== j)) === fdRank(fs)) return j; return -1; };
const FD_Z = 1.3;
const fdTip = ([p]: FDF): V3 => add3(p, [0, 0, FD_Z]);
P.push(defineProbe<{ s: number }, number>({
  id: 'lie.constraint-wrenches/free-dim', concept: 'lie.constraint-wrenches', pattern: 'count', prompt: 'How many independent free twists remain?', difficulty: 2,
  generate: (r) => ({ s: r.int(0, FD_SETS.length - 1) }),
  scene: ({ s }) => scene3([
    floor3(4),
    { k: 'box3', g: homog(identity(3), [0, 0, FD_Z]), half: [0.8, 0.5, 0.4], role: 'given', opacity: 0.2 },
    ...FD_SETS[s]!.map((F, j) => { const at = fdTip(F); return A3(add3(at, sc3(F[1], -0.9)), at, 'accent', `F${'₁₂₃₄₅'[j]}`, 4); }),
    T3([0, 0, 2.6], 'wrenches on box', 'accent', 16),
  ], { distance: 5.5, target: [0, 0, 1.1] }),
  widget: () => ({ k: 'count', max: 6, start: 6 }),
  truth: ({ s }) => 6 - fdRank(FD_SETS[s]!),
  reveal: ({ s }) => [T3([0, 0, 3.0], `${6 - fdRank(FD_SETS[s]!)} free`, 'truth', 18)],
  hints: ({ s }) => {
    const fs = FD_SETS[s]!, d = fdDep(fs);
    return [
      [ring3(fdTip(fs[0]!), 0.25)],
      [note3([1.6, -1.2, 1.9], 'a free body: 6')],
      d >= 0 ? [A3(add3(fdTip(fs[d]!), sc3(fs[d]![1], -0.9)), fdTip(fs[d]!), 'hint', undefined, 5), note3(add3(fdTip(fs[d]!), [0.3, -0.3, -0.6]), 'adds nothing new')]
        : [note3([1.6, -1.2, 1.4], 'each is new')],
      [note3([1.6, -1.2, 0.9], `${fdRank(fs)} blocked`)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === FD_SETS[s]!.length && p !== 6 - fdRank(FD_SETS[s]!), hint: () => [note3([0, 0, 2.9], 'count the free ones')] },
    { test: (p, { s }) => p === 6 - FD_SETS[s]!.length && fdRank(FD_SETS[s]!) < FD_SETS[s]!.length, hint: () => [note3([0, 0, 2.9], 'some forces repeat others')] },
  ],
}));

// Ex A.24 in the plane: a rod's tip must stay on the floor, f(g) = world height of the tip = 0. The blocked direction
// is the floor's normal; pulled back to the identity it becomes a body wrench (f_b, τ_b) with f_b = Rᵀ(0, 1), τ_b = p_b × f_b.
interface TW { th: number; L: number; d: number }
const TW_FL = -2.0, TW_O: V2 = [1.2, 0.0];
const twR = (i: TW) => i.th * DEG;
const twPb = (i: TW): V2 => [i.L, i.d];
const twF = (i: TW): V2 => c2([Math.sin(twR(i)), Math.cos(twR(i))]);
const twTau = (i: TW) => cl(Math.round(cr2(twPb(i), twF(i)) * 10) / 10);
/** World pose: the tip sits on the floor; the rod is centred near x = −2.6. */
const twWorld = (i: TW) => { const Rp = rot2v(twPb(i), twR(i)), tip: V2 = c2([-2.6 + Rp[0] / 2, TW_FL]); return { tip, o: c2(sub2(tip, Rp)) }; };
const twTipB = (i: TW): V2 => c2(add2(TW_O, twPb(i)));
function twScene(i: TW, force: boolean): Scene2 {
  const { tip, o } = twWorld(i), th = twR(i), tb = twTipB(i), fl = rot2v([1, 0], -th);
  const rod = (org0: V2, t: number, role: Role): El2[] => {
    const P2 = (q: V2): V2 => c2(add2(org0, rot2v(q, t)));
    return [seg(P2([0, 0]), P2([i.L, 0]), role, 7),
      ...(i.d ? [seg(P2([i.L, 0]), P2([i.L, i.d]), role, 3)] : []), pt(P2([i.L, i.d]), role, undefined, 5)];
  };
  return scene2([-5, -3, 5, 3],
    seg([-4.9, TW_FL], [-0.3, TW_FL], 'fixed', 3), ...xs(-4.7, -0.5, 9).map((x) => seg([x, TW_FL], [x - 0.25, TW_FL - 0.25], 'fixed', 1)),
    ...rod(o, th, 'given'), fr({ t: th, x: o[0], y: o[1] }, 'given', 'g', 0.6),
    arr([-4.7, 0.9], [-4.1, 0.9], 'x', undefined, 2), arr([-4.7, 0.9], [-4.7, 1.5], 'y', undefined, 2),
    txt([-3.7, 2.6], 'tip on floor', 16), txt([-3.7, 2.0], `θ = ${i.th}°`, 16, 'accent'),
    seg([0, -2.9], [0, 2.9], 'fixed', 1),
    txt([2.6, 2.6], 'body view', 15, 'fixed'),
    ...rod(TW_O, 0, 'given'), fr({ t: 0, x: TW_O[0], y: TW_O[1] }, 'given', 'e', 0.6),
    seg(c2(add2(tb, mul2(fl, -1.2))), c2(add2(tb, mul2(fl, 1.2))), 'fixed', 3),
    txt([2.6, -2.6], `p_b = ${tup(twPb(i))}`, 15),
    force && arr(tb, c2(add2(tb, mul2(twF(i), 1.3))), 'accent', 'f_b', 3),
    force && txt([2.6, -2.05], `f_b = ${tup(twF(i).map((x) => Number(x.toFixed(2))))}`, 15, 'accent'));
}
// the stylus (d) always points towards the floor, so the rod itself never dips below it
const pn = (x: number) => { const v = Number(x.toFixed(2)); return v < 0 ? `(${n(v)})` : n(v); };
const twGen = (r: Rng): TW => tryGen(r, () => ({ th: r.pick([-30, -45, -60, -120, -135, -150]), L: r.pick([1.5, 2, 2.5]), d: r.pick([0, 0.5, -0.5]) }),
  (i) => i.d * Math.cos(twR(i)) <= 0);
P.push(defineProbe<TW, V2>({
  id: 'lie.constraint-wrenches/tip-force', concept: 'lie.constraint-wrenches', pattern: 'place-vector', prompt: 'Draw the floor’s push in body axes.', difficulty: 3,
  generate: twGen,
  scene: (i) => twScene(i, false),
  widget: (i) => ({ k: 'vector', from: twTipB(i), start: c2(add2(twTipB(i), mul2(rot2v(twF(i), 2.2), 0.9))), snap: 0.05 }),
  truth: (i) => c2(add2(twTipB(i), mul2(twF(i), 1.3))),
  judge: (q, i) => {
    const d = sub2(q, twTipB(i));
    if (len2(d) < 0.4) return { ok: false, err: 1 };
    const e = Math.acos(Math.max(-1, Math.min(1, dot2(unit2(d), twF(i)))));
    return { ok: e <= 8 * DEG, err: e };
  },
  live: (i, q) => {
    const d = sub2(q, twTipB(i));
    return len2(d) < 0.3 ? [] : [txt([2.6, -2.05], `F·slide = ${n(dot2(unit2(d), rot2v([1, 0], -twR(i))), 2)}`, 14, 'pred')];
  },
  reveal: (i) => [truthArrow(twTipB(i), c2(add2(twTipB(i), mul2(twF(i), 1.3))), 'f_b'), truthText([2.6, 2.05], `f_b = ${tup(twF(i).map((x) => Number(x.toFixed(2))))}`, 15)],
  hints: (i) => {
    const { tip } = twWorld(i), tb = twTipB(i), nb = twF(i);
    return [
      [ring(tip, 0.35)],
      [nudge(c2(add2(tip, [0.45, 0])), c2(add2(tip, [0.45, 1.2])), 'world push'), note([-2.6, 1.4], 'push ⟂ floor', 14)],
      [note([-2.6, 0.9], `body view: turn ${-i.th}°`, 15), arcR(TW_O, 0.9, Math.min(0, -twR(i)), Math.max(0, -twR(i)), 'hint')],
      [seg(c2(add2(tb, mul2(nb, -1.2))), c2(add2(tb, mul2(nb, 1.2))), 'hint', 2, true), note([2.6, -1.6], '⟂ the body floor', 14)],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const d = sub2(q, twTipB(i)); return len2(d) >= 0.4 && Math.acos(Math.max(-1, Math.min(1, unit2(d)[1]))) < 8 * DEG; }, hint: () => [note([-1.3, 2.3], 'body axes, not world', 15)] },
    { test: (q, i) => { const d = sub2(q, twTipB(i)); return len2(d) >= 0.4 && dot2(unit2(d), twF(i)) < -Math.cos(8 * DEG); }, hint: () => [note([-1.3, 2.3], 'the floor pushes up', 15)] },
  ],
}));

P.push(defineProbe<TW, number>({
  id: 'lie.constraint-wrenches/tip-moment', concept: 'lie.constraint-wrenches', pattern: 'set-value', prompt: 'Set the moment τ_b of that push.', difficulty: 3,
  generate: twGen,
  scene: (i) => twScene(i, true),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.1, start: 0, display: 'slider' }),
  truth: twTau,
  tolerance: 0.11,
  live: (_i, p) => (Math.abs(p) < 0.05 ? [] : [arcR(TW_O, 0.7, p > 0 ? 0 : p * 1.2, p > 0 ? p * 1.2 : 0, 'pred')]),
  reveal: (i) => [seg(TW_O, twTipB(i), 'truth', 2, true), ...spin(TW_O, twTau(i), 'truth', 0.7), truthText([2.6, 2.05], `τ_b = ${n(twTau(i))}`, 17)],
  hints: (i) => {
    const tb = twTipB(i), f = twF(i), pb = twPb(i);
    return [
      [ring(tb, 0.35)],
      [seg(TW_O, tb, 'hint', 2.5, true), note([-2.6, 1.4], 'lever arm p_b', 15)],
      [note([-2.6, 0.9], 'τ = p_x f_y − p_y f_x', 15)],
      [note([2.6, -1.6], `${pn(pb[0])}·${pn(f[1])} − ${pn(pb[1])}·${pn(f[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - cl(Math.round(cr2(twPb(i), [0, 1]) * 10) / 10)) < 0.06 && Math.abs(p - twTau(i)) > 0.11, hint: () => [note([-1.3, 2.3], 'body axes, not world', 15)] },
    { test: (p, i) => Math.abs(p + twTau(i)) < 0.06 && Math.abs(twTau(i)) > 0.11, hint: () => [note([-1.3, 2.3], 'τ = p × f, not f × p', 15)] },
  ],
}));

// ═════════════ lie.constraints-not-twists ═════════════
// A pin in a slot: ξ = spin about the pin, F = the slot's push, η = the "constraint twist" (slide across).
interface DS { p: V2; kind: 'twist' | 'wrench' }
const DS_X = 4.4;
P.push(defineProbe<DS, number>({
  id: 'lie.constraints-not-twists/dot-shift', concept: 'lie.constraints-not-twists', pattern: 'set-value', prompt: 'Seen from frame B, set the pairing.', difficulty: 3,
  promptFor: (i) => (i.kind === 'twist' ? 'Seen from B, set ξ · η.' : 'Seen from B, set F · ξ.'),
  generate: (r) => ({ p: [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])] as V2, kind: r.pick(['twist', 'wrench'] as const) }),
  scene: ({ p }) => scene2([-4.4, -3.2, 6.4, 3.2], grid(),
    rect(2.75, -3.1, 6.35, 3.1, 'fixed', true, 1),
    rect(-4.3, -0.12, 2.6, 0.12, 'fixed', true, 1),
    { k: 'body', pose: pose(120, 0, 0), shape: [[0, -0.14], [1.5, -0.14], [1.5, 0.14], [0, 0.14]], role: 'given' },
    fr(pose(0, 0, 0), 'fixed', undefined, 0.7), pt([0, 0], 'given', undefined, 6), txt([-0.45, -0.4], 'A', 15, 'fixed'),
    ...spin([0, 0], 1, 'given', 0.55, 'ξ'),
    arr([0, -1.35], [0, -0.25], 'accent', 'F', 3),
    arr([0.55, 0.15], [0.55, 1.15], 'given', 'η', 2),
    fr(pose(0, p[0], p[1]), 'given', 'B', 0.7),
    txt([DS_X + 0.2, 2.6], 'in A: (x, y, ω)', 14, 'fixed'),
    txt([DS_X + 0.2, 1.9], 'ξ = (0, 0, 1)', 16), txt([DS_X + 0.2, 1.3], 'η = (0, 1, 0)', 16), txt([DS_X + 0.2, 0.7], 'F = (0, 1, 0)', 16, 'accent'),
    txt([DS_X + 0.2, -0.1], 'ξ·η = 0', 16), txt([DS_X + 0.2, -0.7], 'F·ξ = 0', 16, 'accent'),
    txt([DS_X + 0.2, -1.7], `B at ${tup(p)}`, 15)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, start: -3, display: 'slider' }),
  truth: ({ p, kind }) => (kind === 'twist' ? p[0] : 0),
  reveal: ({ p, kind }) => [truthText([DS_X + 0.2, -2.5], kind === 'twist' ? `ξ_B·η_B = ${n(p[0])}` : 'F_B·ξ_B = 0', 18)],
  hints: ({ p, kind }) => kind === 'twist' ? [
    [ring(p, 0.45)],
    [note([DS_X + 0.2, -2.3], 'v: velocity at B', 14)],
    [arr(p, c2(add2(p, mul2([-p[1], p[0]], 0.5))), 'hint', 'v_B', 2.5)],
    [note([-1.5, 2.7], `ξ_B = (${n(-p[1])}, ${n(p[0])}, 1)`, 16)],
  ] : [
    [ring(p, 0.45)],
    [note([DS_X + 0.2, -2.3], 'moment about B', 14)],
    [seg(p, [0, 0], 'hint', 2, true)],
    [note([-1.5, 2.7], `F_B = (0, 1, ${n(-p[0])})`, 16)],
  ],
  misconceptions: [
    { test: (q, { kind }) => kind === 'twist' && q === 0, hint: () => [note([-1.5, 2.2], 'twist dots change with frame', 15)] },
    { test: (q, { p, kind }) => kind === 'wrench' && q === p[0], hint: () => [note([-1.5, 2.2], 'F gains a moment too', 15)] },
  ],
}));

// After m → dm, v and τ grow ×10 while ω and f stay: the twist "pairing" ξ·η becomes 99(ac + bd) ≠ 0, the wrench pairing F·ξ stays 0.
interface UP { a: number; b: number; c: number; d: number; kind: 'twist' | 'wrench' }
const upE = ({ a, b, c, d }: UP) => -(a * c + b * d);
const upS = ({ a, b, c, d }: UP) => a * c + b * d;
const upT = (i: UP) => (i.kind === 'twist' ? 99 * upS(i) : 0);
P.push(defineProbe<UP, number>({
  id: 'lie.constraints-not-twists/unit-pick', concept: 'lie.constraints-not-twists', pattern: 'set-value', prompt: 'In dm, set the pairing.', difficulty: 3,
  promptFor: (i) => (i.kind === 'twist' ? 'In dm, set ξ · η.' : 'In dm, set F · ξ.'),
  generate: (r) => tryGen(r, () => ({ a: r.int(-2, 2), b: r.int(-2, 2), c: r.int(-2, 2), d: r.int(-2, 2), kind: r.pick(['twist', 'wrench'] as const) }),
    (i) => [1, 2].includes(Math.abs(upS(i)))),
  scene: (i) => {
    const e = upE(i), tw = i.kind === 'twist', xo = tw ? -2.6 : 2.6;
    return scene2([-5, -3, 5, 3],
      txt([-2.6, 2.6], 'twists (v_x, v_y, ω)', 14, 'fixed'), txt([2.6, 2.6], 'wrench (f_x, f_y, τ)', 14, 'fixed'),
      txt([-2.6, 1.95], `ξ = ${tup([i.a, i.b, 1])}`, 18), txt([-2.6, 1.35], `η = ${tup([i.c, i.d, e])}`, 18),
      txt([2.6, 1.95], `ξ = ${tup([i.a, i.b, 1])}`, 18), txt([2.6, 1.35], `F = ${tup([i.c, i.d, e])}`, 18, 'accent'),
      txt([-2.6, 0.6], 'in m: ξ·η = 0', 16), txt([2.6, 0.6], 'in m: F·ξ = 0', 16, 'accent'),
      // what a unit change does: slides and torques grow ×10, spins and forces stay
      txt([-4.4, -0.3], 'v:', 14, 'fixed'), arr([-4.0, -0.3], [-3.7, -0.3], 'given', undefined, 2.5), arr([-3.4, -0.3], [-0.6, -0.3], 'given', '×10', 2.5),
      txt([-4.4, -1.0], 'ω:', 14, 'fixed'), ...spin([-3.6, -1.0], 1, 'given', 0.22), ...spin([-1.6, -1.0], 1, 'given', 0.22),
      txt([0.8, -0.3], 'f:', 14, 'fixed'), arr([1.2, -0.3], [1.9, -0.3], 'accent', undefined, 2.5), arr([3.4, -0.3], [4.1, -0.3], 'accent', undefined, 2.5),
      txt([0.8, -1.0], 'τ:', 14, 'fixed'), arcR([1.55, -1.0], 0.12, 0, 1.5 * PI, 'accent'), arcR([3.75, -1.0], 0.36, 0, 1.5 * PI, 'accent', false, '×10'),
      rect(-3.0, -2.0, 3.0, -1.75, 'fixed', true, 1), ...xs(-3.0, 3.0, 11).map((x) => seg([x, -1.75], [x, -1.5], 'fixed', 1)),
      txt([0, -2.35], '1 m = 10 dm', 17, 'fixed'),
      txt([xo, -2.8], tw ? 'in dm: ξ·η = ?' : 'in dm: F·ξ = ?', 17, 'accent'));
  },
  widget: () => ({ k: 'value', min: -200, max: 200, step: 1, start: 150, display: 'slider' }),
  truth: upT,
  reveal: (i) => [truthText([i.kind === 'twist' ? 2.6 : -2.6, -2.8], i.kind === 'twist' ? `ξ′·η′ = ${n(upT(i))}` : 'F′·ξ′ = 10·0 = 0', 17)],
  hints: (i) => {
    const e = upE(i), tw = i.kind === 'twist';
    return [
      [box(tw ? [-2.6, 1.65] : [2.6, 1.65], 3.6, 1.3)],
      [note([tw ? -3.4 : 3.4, 0.05], tw ? 'v ×10, ω same' : 'τ ×10, f same', 15)],
      [note([0, 0.05], tw ? `η′ = ${tup([10 * i.c, 10 * i.d, e])}` : `F′ = ${tup([i.c, i.d, 10 * e])}`, 15)],
      [note([tw ? 2.6 : -2.6, -2.8], tw ? `100·(${n(upS(i))}) + (${n(e)})` : `10·(${n(upS(i))}) + 10·(${n(e)})`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kind === 'twist' && p === 0, hint: () => [note([0, 2.15], 'twists rescale unevenly', 15)] },
    { test: (p, i) => i.kind === 'twist' && p === 100 * upS(i), hint: () => [note([0, 2.15], 'keep the ω term', 15)] },
    { test: (p, i) => i.kind === 'wrench' && Math.abs(p) > 1, hint: () => [note([0, 2.15], 'F·ξ is power: unit-free', 15)] },
  ],
}));

// ═════════════ lie.left-invariant-constraint ═════════════
// An oblique sketch of a puck with its body axes; each card shows one body twist.
type PK = 'sx' | 'sy' | 'wz' | 'lz' | 'wx' | 'wy';
const PK_OK: Record<PK, boolean> = { sx: true, sy: true, wz: true, lz: false, wx: false, wy: false };
const PJ = (x: number, y: number, z: number): V2 => c2([x + 0.55 * y, -0.3 * x + 0.4 * y + z - 0.4]);
const puckEls = (): El2[] => [
  { k: 'param', f: (s) => PJ(0.7 * Math.cos(s), 0.7 * Math.sin(s), 0), from: -0.1 * PI, to: 1.1 * PI, role: 'fixed', width: 1.2 },
  poly(xs(0, 2 * PI, 40).map((s) => PJ(0.7 * Math.cos(s), 0.7 * Math.sin(s), 0.3)), 'fixed', 1.5, false, true, true),
  arr(PJ(0, 0, 0.3), PJ(1.25, 0, 0.3), 'x', undefined, 2), arr(PJ(0, 0, 0.3), PJ(0, 1.25, 0.3), 'y', undefined, 2), arr(PJ(0, 0, 0.3), PJ(0, 0, 1.15), 'z', undefined, 2),
];
function pkTwist(k: PK, role: Role = 'accent'): El2[] {
  const curl = (f: (s: number) => V2): El2[] => [{ k: 'param', f, from: -0.25 * PI, to: 1.2 * PI, role, width: 2.5 }, arr(f(1.0 * PI), f(1.2 * PI), role, undefined, 2.5)];
  switch (k) {
    case 'sx': return [arr(PJ(-0.2, -0.75, 0.3), PJ(1.1, -0.75, 0.3), role, undefined, 3.5)];
    case 'sy': return [arr(PJ(-0.85, -0.3, 0.3), PJ(-0.85, 1.0, 0.3), role, undefined, 3.5)];
    case 'lz': return [arr(PJ(-0.45, 0, 0.35), PJ(-0.45, 0, 1.45), role, undefined, 3.5)];
    case 'wz': return curl((s) => PJ(0.45 * Math.cos(s), 0.45 * Math.sin(s), 0.95));
    case 'wx': return curl((s) => PJ(1.05, 0.38 * Math.cos(s), 0.3 + 0.38 * Math.sin(s)));
    case 'wy': return curl((s) => PJ(0.38 * Math.cos(s), 1.05, 0.3 + 0.38 * Math.sin(s)));
  }
}
const pkCard = (k: PK): Scene2 => card([-1.7, -1.35, 2.1, 1.45], ...puckEls(), ...pkTwist(k));
interface PB { g: Pose2; ks: PK[] }
P.push(defineProbe<PB, number[]>({
  id: 'lie.left-invariant-constraint/body-axes', concept: 'lie.left-invariant-constraint', pattern: 'pick-picture', prompt: 'At pose g, pick free twists in body axes.', difficulty: 3,
  generate: (r) => ({ g: pose(r.pick([40, 75, 120, -50, 160]), r.pick([1.6, 2.2]), r.pick([0.6, 1.2])), ks: r.shuffle(['sx', 'sy', 'wz', 'lz', 'wx', 'wy'] as PK[]).slice(0, 4) }),
  scene: ({ g }) => scene2([-5, -3, 5, 3],
    rect(-4.6, -2.6, 4.0, 2.4, 'fixed', true, 1), txt([3.0, -2.2], 'table, top view', 14, 'fixed'),
    circ([-2.4, -0.8], 0.75, 'given', 2, false, true), fr(pose(0, -2.4, -0.8), 'given', 'e', 0.9),
    circ(org(g), 0.75, 'given', 2, false, true), fr(g, 'given', 'g', 0.9),
    arr([-1.4, -0.5], [g.x - 1.0, g.y - 0.3], 'fixed', undefined, 1.5),
    txt([-2.4, 0.35], 'free in body', 14, 'fixed'),
    txt([3.3, 2.7], 'x_b y_b z_b', 14, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(pkCard), tall: true }),
  truth: ({ ks }) => ks.map((k, j) => (PK_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, 2.75], pickMarks(ks.map((k) => PK_OK[k])), 18)],
  hints: ({ g }) => [
    [ring(org(g), 1.0)],
    [note([g.x, g.y + 1.35], 'same as at e', 15)],
    [note([-2.4, -2.0], 'flat: no lift', 15)],
    [note([0.2, -2.2], 'no tipping either', 15)],
  ],
  misconceptions: [{ test: (p, { ks }) => p.some((j) => !PK_OK[ks[j]!]), hint: () => [note([0.2, 1.8], 'that leaves the table', 15)] }],
}));

// Pinned to a straight rail and free to turn, the free slide (and the blocked push) turn in body axes as θ changes:
// not left-invariant. Sliding without turning keeps them fixed in body axes.
interface BD { pin: boolean; blocked: boolean; al: number; th: number; s: number }
const BD_W: V2 = [-3.7, -1.7], BD_IN: V2 = [3.0, -0.6], BD_ST: V2 = [-0.9, 1.1];
const bdD = (i: BD): V2 => u2(i.al * DEG);
const bdWorld = (i: BD): V2 => (i.blocked ? perp(bdD(i)) : bdD(i));
const bdBody = (i: BD): V2 => c2(rot2v(bdWorld(i), -i.th * DEG));
const bdG = (i: BD): Pose2 => { const o = add2(BD_W, mul2(bdD(i), i.s)); return { t: i.th * DEG, x: cl(o[0]), y: cl(o[1]) }; };
/** Line-direction error (± accepted); arrows shorter than 0.5 or longer than the inset (2.6) do not count. */
const bdDirErr = (q: V2, d: V2) => (len2(q) < 0.5 || len2(q) > 2.6 ? 9 : Math.abs(Math.sin(Math.atan2(cr2(d, q), dot2(d, q)))));
P.push(defineProbe<BD, V2>({
  id: 'lie.left-invariant-constraint/body-dir', concept: 'lie.left-invariant-constraint', pattern: 'place-vector', prompt: 'Draw the free direction in body axes.', difficulty: 3,
  promptFor: (i) => (i.blocked ? 'Draw the blocked direction in body axes.' : 'Draw the free slide in body axes.'),
  generate: (r) => tryGen(r, () => {
    const pin = r() < 0.65;
    return { pin, blocked: r() < 0.4, al: r.pick([0, 20, -15, 35]), th: pin ? r.pick([30, -30, 60, -60, 120, -120, 150]) : 0, s: r.pick([2.2, 2.7]) };
  }, (i) => bdDirErr(bdBody(i), BD_ST) > 0.3),
  scene: (i) => {
    const d = bdD(i), g = bdG(i);
    return scene2([-5, -3, 5, 3],
      seg(c2(add2(BD_W, mul2(d, -1.2))), c2(add2(BD_W, mul2(d, 4.3))), 'fixed', 4),
      fr(pose(0, BD_W[0], BD_W[1]), 'fixed', 'e', 0.7, true),
      { k: 'body', pose: g, shape: [[-0.3, -0.16], [1.1, -0.16], [1.1, 0.16], [-0.3, 0.16]], role: 'given' },
      fr(g, 'given', 'g', 0.8),
      i.pin ? circ(org(g), 0.14, 'accent', 3) : rect(g.x - 0.3, g.y - 0.3, g.x + 0.3, g.y - 0.16, 'accent', true, 1),
      ...(i.pin ? spin(org(g), 1, 'accent', 0.5) : []),
      txt([-2.6, 2.6], i.pin ? 'pinned, turns freely' : 'slides, never turns', 16, 'accent'),
      txt([-2.6, 2.0], `θ = ${n(i.th)}°`, 16),
      rect(BD_IN[0] - 1.8, BD_IN[1] - 1.8, BD_IN[0] + 1.8, BD_IN[1] + 1.8, 'fixed', false, 1),
      arr(BD_IN, c2(add2(BD_IN, [1.0, 0])), 'x', 'x_b', 2), arr(BD_IN, c2(add2(BD_IN, [0, 1.0])), 'y', 'y_b', 2),
      txt([BD_IN[0], BD_IN[1] + 2.15], 'body axes', 15, 'fixed'));
  },
  widget: () => ({ k: 'vector', from: BD_IN, start: c2(add2(BD_IN, BD_ST)), snap: 0.1 }),
  truth: (i) => c2(add2(BD_IN, mul2(bdBody(i), 1.4))),
  judge: (q, i) => { const e = bdDirErr(sub2(q, BD_IN), bdBody(i)); return { ok: e <= Math.sin(10 * DEG), err: e }; },
  reveal: (i) => [truthArrow(BD_IN, c2(add2(BD_IN, mul2(bdBody(i), 1.4))), 'at g'),
    seg(c2(add2(BD_IN, mul2(bdWorld(i), -1.7))), c2(add2(BD_IN, mul2(bdWorld(i), 1.7))), 'truth', 1.5, true), txt(c2(add2(BD_IN, mul2(bdWorld(i), -1.55))), 'at e', 13, 'truth'),
    truthText([-2.6, -2.7], i.pin ? 'turns: not invariant' : 'fixed: invariant', 17)],
  hints: (i) => {
    const g = bdG(i), w = bdWorld(i), a = Math.atan2(w[1], w[0]);
    return [
      [ring(org(g), 0.65)],
      [nudge(org(g), c2(add2(org(g), mul2(w, 1.3))), 'world')],
      [note([-2.6, 1.4], i.pin ? 'turn by −θ' : 'no turning: θ = 0', 15), ...(i.pin ? [arcR(org(g), 0.75, Math.min(0, g.t), Math.max(0, g.t), 'hint')] : [])],
      [seg(BD_IN, c2(add2(BD_IN, mul2(w, 1.6))), 'hint', 1.5, true), ...(i.pin ? [arcR(BD_IN, 1.2, Math.min(a, a - g.t), Math.max(a, a - g.t), 'hint')] : [])],
    ];
  },
  misconceptions: [
    { test: (q, i) => i.pin && bdDirErr(sub2(q, BD_IN), bdWorld(i)) < Math.sin(10 * DEG), hint: () => [note([-2.6, 1.4], 'body axes turned by θ', 15)] },
    { test: (q, i) => i.pin && bdDirErr(sub2(q, BD_IN), rot2v(bdWorld(i), i.th * DEG)) < Math.sin(10 * DEG), hint: () => [note([-2.6, 1.4], 'turn by −θ, not +θ', 15)] },
    { test: (q, i) => bdDirErr(sub2(q, BD_IN), perp(bdBody(i))) < Math.sin(10 * DEG), hint: (i) => [note([-2.6, 1.4], i.blocked ? 'blocked is ⟂ the rail' : 'free is along the rail', 15)] },
  ],
}));

// Which constraints are left-invariant: the free set, seen in body axes, is the same at every allowed pose.
type CK = 'table' | 'pinT' | 'rail' | 'bowl' | 'ring' | 'slope' | 'line';
const CK_OK: Record<CK, boolean> = { table: true, pinT: true, rail: true, bowl: false, ring: false, slope: false, line: false };
const ckCard = (k: CK): Scene2 => {
  const V: Box4 = [-2, -1.5, 2, 1.5];
  switch (k) {
    case 'table': return card(V, seg([-1.8, -0.8], [1.8, -0.8], 'fixed', 3), rect(-0.6, -0.8, 0.6, -0.1, 'given', true, 1.5), txt([0, 1.15], 'flat on table', 14, 'fixed'));
    case 'bowl': return card(V, { k: 'param', f: (s) => [1.5 * Math.cos(s), 0.6 + 1.5 * Math.sin(s)], from: 1.1 * PI, to: 1.9 * PI, role: 'fixed', width: 3 },
      seg([0.5, -0.81], [-0.4, 0.5], 'given', 5), pt([0.5, -0.81], 'accent', undefined, 4), txt([0, 1.15], 'tip in bowl', 14, 'fixed'));
    case 'ring': return card(V, circ([0, -0.2], 0.9, 'fixed', 3), seg([0.64, 0.44], [1.5, 1.1], 'given', 5), pt([0.64, 0.44], 'accent', undefined, 5), txt([-1.2, 1.15], 'pin on ring', 14, 'fixed'));
    case 'slope': return card(V, seg([-1.8, -1.2], [1.8, 0.2], 'fixed', 3), seg([0.2, -0.42], [0.5, 0.7], 'given', 5), pt([0.2, -0.42], 'accent', undefined, 4), txt([-0.6, 1.15], 'tip on slope', 14, 'fixed'));
    case 'pinT': return sgCard('pin');
    case 'rail': return sgCard('slideOnly');
    case 'line': return sgCard('lineTurn');
  }
};
const LI_M: V2 = [-3.6, -2.3];
P.push(defineProbe<{ ks: CK[] }, number[]>({
  id: 'lie.left-invariant-constraint/table-or-bowl', concept: 'lie.left-invariant-constraint', pattern: 'pick-picture', prompt: 'Pick every left-invariant constraint.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle(['table', 'pinT', 'rail', 'bowl', 'ring', 'slope', 'line'] as CK[]).slice(0, 4) }),
    ({ ks }) => { const g = ks.filter((k) => CK_OK[k]).length; return g >= 1 && g <= 2; }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 2.2], 'L*_g df(g) = df(e)', 26),
    txt([0, 1.3], 'for every pose g', 16, 'fixed'),
    txt([0, 0.5], 'free directions fixed', 18, 'accent'),
    txt([0, -0.2], 'in body axes', 18, 'accent')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(ckCard) }),
  truth: ({ ks }) => ks.map((k, j) => (CK_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([2.4, -1.4], pickMarks(ks.map((k) => CK_OK[k])), 18), truthText([2.4, -2.1], 'body set fixed', 15)],
  hints: () => {
    const g2 = pose(50, LI_M[0] + 2.3, LI_M[1]);
    return [
      [box([0, 2.2], 5.4, 0.9)],
      [note([2.4, -0.9], 'same body set?', 15)],
      [seg([LI_M[0] - 1.2, LI_M[1]], [LI_M[0] + 3.4, LI_M[1]], 'hint', 2), fr(pose(0, LI_M[0], LI_M[1]), 'hint', undefined, 0.6), fr(g2, 'hint', undefined, 0.6, true),
        arr([LI_M[0] - 0.4, LI_M[1] - 0.3], [LI_M[0] + 0.6, LI_M[1] - 0.3], 'hint', 'slide', 2), arr([g2.x - 0.4, g2.y - 0.3], [g2.x + 0.6, g2.y - 0.3], 'hint', 'slide', 2),
        note([LI_M[0] + 1.2, LI_M[1] + 1.1], 'point on line', 13)],
      [note([g2.x + 1.7, LI_M[1] + 0.45], 'slide ≠ body x', 13), note([2.4, -2.7], 'turn it, re-check', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 'slope'), hint: () => [note([2.4, -2.7], 'the tip turns: set turns', 15)] },
    { test: (p, { ks }) => ks.some((k, j) => k === 'pinT' && !p.includes(j)), hint: () => [note([2.4, -2.7], 'pin: spin only, always', 15)] },
    { test: (p, { ks }) => p.some((j) => !CK_OK[ks[j]!]), hint: () => [note([2.4, -2.7], 'its free set turns', 15)] },
  ],
}));

// ═════════════ lie.loncaric ═════════════
type SG = 'planar' | 'pin' | 'slideOnly' | 'sphere' | 'lineTurn' | 'circle';
const SG_OK: Record<SG, boolean> = { planar: true, pin: true, slideOnly: true, sphere: false, lineTurn: false, circle: false };
const sgCard = (k: SG): Scene2 => {
  const V: Box4 = [-2, -1.5, 2, 1.5];
  switch (k) {
    case 'planar': return card(V, rect(-1.7, -1.0, 1.7, 0.6, 'fixed', true, 1), circ([0, -0.2], 0.45, 'given', 2, false, true), arr([0, -0.2], [1.1, -0.2], 'accent', undefined, 2), ...spin([0, -0.2], 1, 'accent', 0.6), txt([0, 1.15], 'flat on table', 14, 'fixed'));
    case 'pin': return card(V, { k: 'body', pose: pose(30, 0, -0.3), shape: [[0, -0.12], [1.4, -0.12], [1.4, 0.12], [0, 0.12]], role: 'given' }, pt([0, -0.3], 'fixed', undefined, 6), ...spin([0, -0.3], 1, 'accent', 0.5), txt([0, 1.15], 'turn about pin', 14, 'fixed'));
    case 'slideOnly': return card(V, seg([-1.8, -0.9], [1.8, -0.9], 'fixed', 3), rect(-0.5, -0.9, 0.5, -0.3, 'given', true, 1.5), arr([0.6, -0.6], [1.6, -0.6], 'accent', undefined, 2), txt([0, 1.15], 'slide, no turn', 14, 'fixed'));
    case 'sphere': return card(V, circ([0, -0.2], 1.0, 'fixed', 2, true), pt([0, -0.2], 'fixed', 'O', 3), seg([0.71, 0.51], [1.4, 0.9], 'given', 5), pt([0.71, 0.51], 'accent', undefined, 5), txt([-1.0, 1.15], 'point on sphere', 14, 'fixed'));
    case 'lineTurn': return card(V, seg([-1.8, -0.6], [1.8, -0.6], 'fixed', 3), seg([0.2, -0.6], [0.9, 0.5], 'given', 5), pt([0.2, -0.6], 'accent', undefined, 5), ...spin([0.2, -0.6], 1, 'accent', 0.4), txt([0, 1.15], 'point on line', 14, 'fixed'));
    case 'circle': return card(V, circ([0, -0.3], 0.9, 'fixed', 3), pt([0, -0.3], 'fixed', 'O', 3), seg([-0.9, -0.3], [-1.6, 0.4], 'given', 5), pt([-0.9, -0.3], 'accent', undefined, 5), txt([0.6, 1.15], 'point on circle', 14, 'fixed'));
  }
};
const SG_X = -4.0, SG_Y = -2.4;
P.push(defineProbe<{ ks: SG[] }, number[]>({
  id: 'lie.loncaric/subgroup-pick', concept: 'lie.loncaric', pattern: 'pick-picture', prompt: 'Pick every constraint set that is a subgroup.', difficulty: 3,
  generate: (r) => ({ ks: r.shuffle(['planar', 'pin', 'slideOnly', 'sphere', 'lineTurn', 'circle'] as SG[]).slice(0, 4) }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.8], 'g, h ∈ S ⇒ gh ∈ S', 26),
    txt([0, 0.6], 'e ∈ S, g⁻¹ ∈ S', 20, 'fixed'),
    txt([0, -0.6], 'S = all allowed poses', 16, 'accent')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(sgCard) }),
  truth: ({ ks }) => ks.map((k, j) => (SG_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => ks.map((k, j) => truthText([-3.75 + 2.5 * j, 2.65], `${letter(j)}${SG_OK[k] ? '✓ closed' : '✗ leaves S'}`, 16)),
  hints: () => {
    const at = (g: Pose2): Pose2 => ({ t: g.t, x: SG_X + g.x, y: SG_Y + g.y });
    const r1 = pose(90, 1, 0), r2 = pose(0, 1.5, 0), g1 = at(r1), g2 = at(r2), g12 = at(cmp(r1, r2));
    return [
      [box([0, 1.8], 5.4, 0.85)],
      [note([2.6, -1.3], 'compose two moves', 15)],
      [seg([SG_X - 0.8, SG_Y], [SG_X + 3.0, SG_Y], 'hint', 2), pt([SG_X, SG_Y], 'hint', 'e', 4), fr(g1, 'hint', 'g₁', 0.6), fr(g2, 'hint', 'g₂', 0.6, true), note([2.6, -1.9], 'point on line', 14)],
      [fr(g12, 'hint', 'g₁g₂', 0.6), seg(org(g1), org(g12), 'hint', 1.5, true), note([2.6, -2.5], 'product leaves S', 15)],
    ];
  },
  misconceptions: [{ test: (p, { ks }) => p.some((j) => ks[j] === 'lineTurn'), hint: () => [note([0, 2.65], 'turn, slide: off line', 15)] }],
}));

// Compose two allowed motions and see whether the product is still allowed.
type CS = 'lineTurn' | 'rail' | 'pin';
interface CF { set: CS; g1: Pose2; g2: Pose2 }
P.push(defineProbe<CF, Pose2>({
  id: 'lie.loncaric/compose-allowed', concept: 'lie.loncaric', pattern: 'place-frame', prompt: 'Where does the product g₁g₂ land?', difficulty: 3,
  generate: (r) => {
    const set = r.pick(['lineTurn', 'lineTurn', 'rail', 'pin'] as CS[]);
    if (set === 'lineTurn') return tryGen(r, () => ({ set, g1: pose(r.pick([90, -90, 45, 0, 180]), r.pick([-2, -1, 0, 1]), 0), g2: pose(r.pick([0, 90, -90]), r.pick([1, 1.5, 2]), 0) }),
      (i) => (i.g1.x !== 0 || i.g1.t !== 0) && Math.abs(cmp(i.g1, i.g2).x) <= 3.8 && Math.abs(cmp(i.g1, i.g2).y) <= 2.6);
    if (set === 'rail') return tryGen(r, () => ({ set, g1: pose(0, r.pick([-2, -1, 1]), 0), g2: pose(0, r.pick([1, 2]), 0) }), (i) => i.g1.x + i.g2.x !== 0);
    return { set, g1: pose(r.pick([30, 60, 90]), 0, 0), g2: pose(r.pick([45, 90, -30, 60]), 0, 0) };
  },
  scene: ({ set, g1, g2 }) => scene2([-4.6, -3.2, 4.6, 3.2], grid(1),
    set === 'pin' ? circ([0, 0], 0.3, 'accent', 3) : seg([-4.5, 0], [4.5, 0], 'accent', 1.5, true),
    txt([-2.6, 2.75], set === 'lineTurn' ? 'S: origin on line' : set === 'rail' ? 'S: line, no turn' : 'S: origin pinned', 16, 'accent'),
    fr(pose(0, 0, 0), 'fixed', 'e', 0.6),
    fr(g1, 'given', 'g₁', 0.9), fr(g2, 'given', 'g₂', 0.9, true)),
  widget: () => ({ k: 'frame', start: pose(0, -3.3, -2.4) }),
  truth: ({ g1, g2 }) => cmp(g1, g2),
  reveal: ({ set, g1, g2 }) => {
    const t = cmp(g1, g2), inS = set === 'pin' ? len2(org(t)) < 0.1 : set === 'rail' ? Math.abs(t.y) < 0.1 && angleDiff(t.t, 0) < 0.1 : Math.abs(t.y) < 0.1;
    return [{ k: 'frame', pose: t, role: 'truth', len: 0.9, label: 'g₁g₂' }, truthText([2.4, 2.75], inS ? 'still in S' : 'left S', 18)];
  },
  hints: ({ g1, g2 }) => {
    const d = rot2v(org(g2), g1.t);
    return [
      [ring(org(g1), 0.5)],
      [note([2.4, -2.75], 'do g₂ in g₁’s axes', 15)],
      [seg(org(g1), c2(add2(org(g1), mul2(u2(g1.t), 3))), 'hint', 1.5, true)],
      [len2(d) > 0.1 ? nudge(org(g1), c2(add2(org(g1), d)), 'g₂’s slide') : arcR(org(g1), 0.8, g1.t, g1.t + g2.t, 'hint', false, 'g₂’s turn')],
    ];
  },
  misconceptions: [
    { test: (p, { g1, g2 }) => { const w = cmp(g2, g1); return Math.hypot(p.x - w.x, p.y - w.y) < 0.25 && angleDiff(p.t, w.t) < 0.2; }, hint: () => [note([2.4, -2.1], 'g₂ acts in g₁’s frame', 15)] },
    { test: (p, { g1, g2 }) => Math.hypot(p.x - g1.x - g2.x, p.y - g1.y - g2.y) < 0.25 && Math.hypot(rot2v(org(g2), g1.t)[0] - g2.x, rot2v(org(g2), g1.t)[1] - g2.y) > 0.3, hint: () => [note([2.4, -2.1], 'slide along g₁’s heading', 15)] },
  ],
}));

// Decide invariance by closure: draw two allowed poses and their product; a product outside S proves "not invariant".
type IV = 'lineTurn' | 'rail' | 'pin' | 'circle';
interface IVI { set: IV; g1: Pose2; g2: Pose2; ord: number[] }
const IV_OK: Record<IV, boolean> = { lineTurn: false, rail: true, pin: true, circle: false };
const IV_C: V2 = [0, 1.2];
const ivOnCircle = (phi: number): V2 => c2(add2(IV_C, mul2([Math.sin(phi * DEG), -Math.cos(phi * DEG)], IV_C[1])));
const ivIn = (set: IV, g: Pose2) => set === 'pin' ? len2(org(g)) < 0.1 : set === 'rail' ? Math.abs(g.y) < 0.1 && angleDiff(g.t, 0) < 0.1
  : set === 'lineTurn' ? Math.abs(g.y) < 0.1 : Math.abs(dist2(org(g), IV_C) - IV_C[1]) < 0.1;
const IV_OPTS = ['left-invariant', 'not invariant'];
P.push(defineProbe<IVI, number>({
  id: 'lie.loncaric/invariant-via-compose', concept: 'lie.loncaric', pattern: 'pick-picture', prompt: 'Is this constraint left-invariant?', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const set = r.pick(['lineTurn', 'rail', 'pin', 'circle'] as IV[]), ord = r.shuffle([0, 1]);
    if (set === 'lineTurn') return { set, ord, g1: pose(r.pick([90, -90, 45, 135]), r.pick([-2, -1, 1]), 0), g2: pose(r.pick([0, 90, -90]), r.pick([1, 1.5, 2]), 0) };
    if (set === 'rail') return { set, ord, g1: pose(0, r.pick([-2, -1, 1]), 0), g2: pose(0, r.pick([1, 2, -2]), 0) };
    if (set === 'pin') return { set, ord, g1: pose(r.pick([30, 60, 90, -45]), 0, 0), g2: pose(r.pick([45, 90, -30, 60]), 0, 0) };
    const p1 = ivOnCircle(r.pick([60, 90, -90, 120])), p2 = ivOnCircle(r.pick([90, -60, 150]));
    return { set, ord, g1: { t: r.pick([0, 45, -60, 90]) * DEG, x: p1[0], y: p1[1] }, g2: { t: r.pick([0, 30, -45]) * DEG, x: p2[0], y: p2[1] } };
  }, (i) => {
    const t = cmp(i.g1, i.g2);
    return ivIn(i.set, t) === IV_OK[i.set] && Math.abs(t.x) <= 3.8 && Math.abs(t.y) <= 2.6 && dist2(org(t), org(i.g1)) > 0.3 && dist2(org(t), org(i.g2)) > 0.3 && (i.set === 'pin' || len2(org(t)) > 0.3);
  }),
  scene: ({ set, g1, g2 }) => {
    const t = cmp(g1, g2);
    return scene2([-4.6, -3.2, 4.6, 3.2], grid(1),
      set === 'pin' ? circ([0, 0], 0.3, 'accent', 3) : set === 'circle' ? circ(IV_C, IV_C[1], 'accent', 1.5, true) : seg([-4.5, 0], [4.5, 0], 'accent', 1.5, true),
      txt([-2.6, 2.75], set === 'lineTurn' ? 'S: origin on line' : set === 'rail' ? 'S: line, no turn' : set === 'pin' ? 'S: origin pinned' : 'S: origin on circle', 16, 'accent'),
      fr(pose(0, 0, 0), 'fixed', 'e', 0.6),
      fr(g1, 'given', 'g₁', 0.8), fr(g2, 'given', 'g₂', 0.8, true), fr(t, 'accent', 'g₁g₂', 0.8));
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => textCard(IV_OPTS[k]!, 20)) }),
  truth: (i) => i.ord.indexOf(IV_OK[i.set] ? 0 : 1),
  reveal: (i) => [truthText([2.4, 2.75], IV_OK[i.set] ? 'closed: subgroup' : 'g₁g₂ left S', 18)],
  hints: (i) => {
    const t = cmp(i.g1, i.g2);
    return [
      [ring(org(t), 0.55)],
      [note([2.4, -2.75], 'is g₁g₂ in S?', 15)],
      [note([2.4, -2.2], 'invariant ⇔ subgroup', 15)],
      [note([2.4, 2.75], IV_OK[i.set] ? 'every product stays' : 'not closed', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => !IV_OK[i.set] && i.ord[p] === 0, hint: () => [note([-2.4, -2.75], 'g₁g₂ is outside S', 15)] },
    { test: (p, i) => IV_OK[i.set] && i.ord[p] === 1, hint: () => [note([-2.4, -2.75], 'products stay in S', 15)] },
  ],
}));

// ═════════════ lie.sigma-min-ill-posed ═════════════
// A planar 3R arm (link 1 along x, joint 2 swept). Rows of J are (v_x, v_y, ω) of the tool frame; tool A sits at the
// flange, tool B at an offset h. J_B = Ad_h J_A with det Ad_h = 1, so |det J| is the same, but σ_min peaks elsewhere.
const SW_L = [1.3, 1.1, 0.7];
const sw3R = (q: readonly number[], off: V2, L: readonly number[] = SW_L) => {
  const pts: V2[] = [[0, 0]]; let a = 0;
  for (let k = 0; k < 3; k++) { a += q[k]!; pts.push(c2(add2(pts[k]!, mul2(u2(a), L[k]!)))); }
  const tool = c2(add2(pts[3]!, rot2v(off, a)));
  const J = [0, 1, 2].map((k) => [-(tool[1] - pts[k]![1]), tool[0] - pts[k]![0], 1]);
  return { pts, a, tool, S: svd([[J[0]![0]!, J[1]![0]!, J[2]![0]!], [J[0]![1]!, J[1]![1]!, J[2]![1]!], [1, 1, 1]]).S };
};
const SM_B: V2 = [-2.4, -1.5], SM_E: V2 = [SM_B[0] + SW_L[0]!, SM_B[1]];
interface SM { q3: number; off: V2; tA: number; tB: number; mA: number; mB: number; sh: number }
const smS = (q3: number, off: V2, t: number) => sw3R([0, t, q3], off).S;
const smB = (i: SM, t: number) => smS(i.q3, i.off, t)[2]!;
const smA = (i: SM, t: number) => smS(i.q3, [0, 0], t)[2]!;
const smDet = (i: SM, t: number) => { const s = smS(i.q3, [0, 0], t); return s[0]! * s[1]! * s[2]!; };
/** argmax over the full turn (1° grid, then refined to 0.1°) */
const smPeak = (f: (t: number) => number): [number, number] => {
  let bt = 0, best = -1;
  for (let k = 0; k < 360; k++) { const s = f(k * DEG); if (s > best) { best = s; bt = k; } }
  for (let k = -10; k <= 10; k++) { const t = bt + k / 10, s = f(t * DEG); if (s > best) { best = s; bt = t; } }
  return [wrap(bt * DEG), best];
};
/** the 97% band of f around its peak, in degrees each side (and whether it is the only one) */
const smBand = (f: (t: number) => number, t: number, m: number) => {
  const T = Math.round(t / DEG); let lo = 0, hi = 0;
  while (lo < 180 && f((T - lo - 1) * DEG) >= 0.97 * m) lo++;
  while (hi < 180 && f((T + hi + 1) * DEG) >= 0.97 * m) hi++;
  let cnt = 0; for (let k = 0; k < 360; k++) if (f(k * DEG) >= 0.97 * m) cnt++;
  return { lo, hi, single: cnt <= lo + hi + 2 };
};
const smArm = (i: SM, t: number, off: V2) => { const s = sw3R([0, t, i.q3], off); return { pts: s.pts.map((p) => c2(add2(p, SM_B))), tool: c2(add2(s.tool, SM_B)), a: s.a }; };
const smGen = (r: Rng): SM => tryGen(r, () => {
  const q3 = r.sign() * r.int(4, 18) * 5 * DEG, off: V2 = [r.int(4, 14) / 10, r.int(-8, 8) / 10], sh = r.sign() * 6;
  const fB = (t: number) => smS(q3, off, t)[2]!, fA = (t: number) => smS(q3, [0, 0], t)[2]!;
  const [tB, mB] = smPeak(fB), [tA, mA] = smPeak(fA), b = smBand(fB, tB, mB);
  const ok = b.single && b.lo + b.hi <= 20 && angleDiff(tA, tB) / DEG > Math.max(b.lo, b.hi) + 5 && (tA > 0) === (tB > 0)
    && Math.abs(tB) >= 45 * DEG && Math.abs(tB) <= 150 * DEG && Math.abs(tA) >= 15 * DEG && Math.abs(tA) <= 165 * DEG;
  // keep the peak in the upper half: mirror the arm (elbow up ⇔ elbow down) if it is below
  const m = tB < 0 ? -1 : 1, i: SM = { q3: m * q3, off: [off[0], m * off[1] + 0], tA: m * tA, tB: m * tB, mA, mB, sh };
  // both drawn poses stay above the base and inside the picture
  const inView = [i.tA, i.tB].every((t) => { const C = smArm(i, t, i.off); return [C.pts[2]!, C.pts[3]!, C.tool].every((q) => q[1] >= SM_B[1] - 1.6 && q[0] >= -5.2 && q[0] <= 1.6 && q[1] <= 3.3); });
  return { i, ok: ok && inView };
}, (x) => x.ok, 120).i;
// bars: σ_min for tool A, σ_min for tool B, |det J| (same for both)
const SM_BX = [2.5, 3.5, 4.5], SM_BY = 0.2, SM_SS = 2.8, SM_SD = 1.5;
const smBars = (i: SM, t: number, role: Role): El2[] => {
  const v = [smA(i, t), smB(i, t), smDet(i, t)], h = [v[0]! * SM_SS, v[1]! * SM_SS, v[2]! * SM_SD];
  return [0, 1, 2].flatMap((k) => [
    { k: 'bar', x: SM_BX[k]!, y0: SM_BY, h: Math.max(0.03, h[k]!), w: 0.55, role: k === 1 ? role : 'fixed' } as El2,
    txt([SM_BX[k]!, SM_BY + Math.max(0.03, h[k]!) + 0.25], n(v[k]!, 2), 13, k === 1 ? role : 'fixed'),
  ]);
};
// reveal plot: θ from 0 to 180° across x ∈ [1.4, 5.0]; σ_min curves and the |det J| curve
const SM_PX = (t: number) => 1.4 + (3.6 * t) / PI, SM_PY = -3.3;
P.push(defineProbe<SM, number>({
  id: 'lie.sigma-min-ill-posed/peak-angle', concept: 'lie.sigma-min-ill-posed', pattern: 'set-angle', prompt: 'Tool moved to B: where does σ_min peak?', difficulty: 4,
  generate: smGen,
  scene: (i) => {
    const A = smArm(i, i.tA, [0, 0]), B = smArm(i, i.tA, i.off);
    return scene2([-5.4, -3.6, 5.4, 3.6],
      { k: 'arm', pts: [SM_B, SM_E], role: 'given', width: 12 },
      poly(A.pts.slice(1), 'fixed', 5, true),
      fr({ t: A.a, x: A.tool[0], y: A.tool[1] }, 'fixed', 'A', 0.45), seg(A.tool, B.tool, 'fixed', 1.5, true),
      fr({ t: A.a, x: B.tool[0], y: B.tool[1] }, 'accent', 'B', 0.45),
      txt([-3.6, 3.2], 'dashed: A’s best', 15, 'fixed'),
      ...[0, 1, 2].map((k) => txt([SM_BX[k]!, SM_BY - 0.3], ['σ_min A', 'σ_min B', '|det J|'][k]!, 13, k === 1 ? 'accent' : 'fixed')),
      seg([2.0, SM_BY], [5.0, SM_BY], 'fixed', 1.5));
  },
  widget: () => ({ k: 'angle', center: SM_E, start: 20 * DEG, radius: SW_L[1]!, snap: 1 * DEG }),
  truth: (i) => i.tB,
  judge: (p, i) => ({ ok: smB(i, p) >= 0.97 * i.mB, err: angleDiff(p, i.tB) }),
  live: (i, p) => {
    const C = smArm(i, p, i.off);
    return [{ k: 'arm', pts: C.pts.slice(1), role: 'pred', width: 7, base: false }, seg(C.pts[3]!, C.tool, 'pred', 1.5, true),
      fr({ t: C.a, x: C.tool[0], y: C.tool[1] }, 'pred', 'B', 0.45), ...smBars(i, p, 'pred')];
  },
  reveal: (i) => {
    const C = smArm(i, i.tB, i.off), curve = (f: (t: number) => number, s: number, role: Role, dash = false): El2 =>
      ({ k: 'param', f: (t) => [SM_PX(t), SM_PY + s * f(t)], from: 0.02, to: PI - 0.02, role, width: 2, ...(dash ? { dash } : {}) });
    return [
      { k: 'arm', pts: C.pts.slice(1), role: 'truth', width: 6, base: false }, fr({ t: C.a, x: C.tool[0], y: C.tool[1] }, 'truth', 'B', 0.45),
      ...smBars(i, i.tB, 'truth'),
      seg([1.4, SM_PY], [5.0, SM_PY], 'fixed', 1),
      curve((t) => smDet(i, t), 0.6, 'given', true), curve((t) => smA(i, t), 2.2, 'fixed'), curve((t) => smB(i, t), 2.2, 'truth'),
      pt([SM_PX(i.tA), SM_PY + 2.2 * i.mA], 'fixed', 'A', 5), pt([SM_PX(i.tB), SM_PY + 2.2 * i.mB], 'truth', 'B', 5),
      txt([1.4, SM_PY - 0.25], '0°', 12, 'fixed'), txt([5.0, SM_PY - 0.25], '180°', 12, 'fixed'), txt([3.2, SM_PY - 0.25], 'joint 2', 12, 'fixed'),
      txt([3.2, -0.85], 'dashed: |det J|', 12, 'given'),
      truthText([-3.6, 2.6], `θ ≈ ${Math.round(i.tB / DEG)}°`, 18),
    ];
  },
  hints: (i) => {
    const up = i.tB > i.tA, a0 = Math.min(i.tA, i.tB), a1 = Math.max(i.tA, i.tB), end = c2(add2(SM_E, mul2(u2(i.tB), 0.9)));
    return [
      [box([SM_BX[1]!, 1.0], 0.9, 2.4)],
      [{ k: 'arc', c: SM_E, r: 0.9, a0, a1, role: 'hint', width: 3 }, arr(c2(add2(SM_E, mul2(u2(i.tB + (up ? -0.12 : 0.12)), 0.9))), end, 'hint', undefined, 3),
        note([-3.6, 2.6], up ? 'counter-clockwise from A' : 'clockwise from A', 14)],
      [arcR(SM_E, 1.4, i.tB - 18 * DEG + i.sh * DEG, i.tB + 18 * DEG + i.sh * DEG, 'hint')],
      [note([-3.6, 2.0], `peak σ_min ≈ ${n(i.mB, 2)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => smB(i, p) < 0.97 * i.mB && smA(i, p) >= 0.97 * i.mA, hint: () => [note([-3.6, 1.4], 'tool moved, peak moved', 15)] },
    { test: (p, i) => { const [tD] = smPeak((t) => smDet(i, t)); return smB(i, p) < 0.97 * i.mB && angleDiff(p, tD) < 6 * DEG; }, hint: () => [note([-3.6, 1.4], 'that is |det J|’s peak', 15)] },
  ],
}));

// Two tool frames on a planar 3R arm: only |det J| = σ₁σ₂σ₃ (and what is built from it) agrees.
const SW_OK = ['σ₁σ₂σ₃', '|det J|', 'det JᵀJ'], SW_NO = ['σ_min', 'σ_max', 'σ_max / σ_min', 'σ₁ + σ₂ + σ₃'];
const swVal = (S: readonly number[], card: string) => {
  const [a, b, c] = S as [number, number, number];
  return card === 'σ_min' ? c : card === 'σ_max' ? a : card === 'σ_max / σ_min' ? a / c : card === 'σ₁ + σ₂ + σ₃' ? a + b + c : card === 'det JᵀJ' ? (a * b * c) ** 2 : a * b * c;
};
interface SW { q: number[]; off: V2; cards: string[] }
const swRel = (a: number, b: number) => Math.abs(a - b) / Math.max(Math.abs(a), Math.abs(b));
P.push(defineProbe<SW, number[]>({
  id: 'lie.sigma-min-ill-posed/which-survives', concept: 'lie.sigma-min-ill-posed', pattern: 'pick-picture', prompt: 'Pick every measure equal for A and B.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const k = r() < 0.5 ? 1 : 2;
    return { q: [r.int(2, 6) * 10 * DEG, r.int(5, 10) * 10 * DEG, r.pick([-60, -40, 40, 60, 70]) * DEG], off: [r.int(6, 13) / 10, r.sign() * r.int(4, 7) / 10] as V2,
      cards: r.shuffle([...r.shuffle([...SW_OK]).slice(0, k), ...r.shuffle([...SW_NO]).slice(0, 4 - k)]) };
  }, (i) => {
    const A = sw3R(i.q, [0, 0]).S, B = sw3R(i.q, i.off).S;
    return SW_NO.every((c) => swRel(swVal(A, c), swVal(B, c)) > 0.1) && A[2]! > 0.15;
  }),
  scene: (i) => {
    const A = sw3R(i.q, [0, 0]), B = sw3R(i.q, i.off), sh: V2 = [-3.6, -2.3];
    const P2 = (p: V2) => c2(add2(p, sh));
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts: A.pts.map(P2), role: 'given', width: 10 },
      seg(P2(A.pts[3]!), P2(B.tool), 'fixed', 2, true),
      fr({ t: A.a, x: P2(A.tool)[0], y: P2(A.tool)[1] }, 'given', 'A', 0.5), fr({ t: A.a, x: P2(B.tool)[0], y: P2(B.tool)[1] }, 'accent', 'B', 0.5),
      txt([2.6, 2.4], 'singular values σ₁, σ₂, σ₃', 14, 'fixed'),
      txt([2.6, 1.6], `A: ${A.S.map((s) => n(s)).join(', ')}`, 18),
      txt([2.6, 0.8], `B: ${B.S.map((s) => n(s)).join(', ')}`, 18, 'accent'),
      txt([2.6, -0.2], 'J_B = Ad_h J_A', 16, 'fixed'));
  },
  widget: (i) => ({ k: 'pick', options: i.cards.map((c) => textCard(c, 22)) }),
  truth: (i) => i.cards.map((c, j) => (SW_OK.includes(c) ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => {
    const A = sw3R(i.q, [0, 0]).S, B = sw3R(i.q, i.off).S;
    return [truthText([-1.6, 2.6], `σ₁σ₂σ₃: ${n(A[0]! * A[1]! * A[2]!)} = ${n(B[0]! * B[1]! * B[2]!)}`, 17), truthText([-1.6, 1.9], pickMarks(i.cards.map((c) => SW_OK.includes(c))), 18)];
  },
  hints: () => [
    [box([2.6, 1.2], 4.4, 1.5)],
    [note([2.6, -1.0], 'det Ad_h = 1', 16)],
    [note([2.6, -1.7], '|det J| = σ₁σ₂σ₃', 15)],
    [note([2.6, -2.4], 'det JᵀJ = (det J)²', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => SW_NO.includes(i.cards[j]!)), hint: () => [note([0.4, -2.7], 'compare the two rows', 15)] },
    { test: (p, i) => i.cards.some((c, j) => SW_OK.includes(c) && !p.includes(j)), hint: () => [note([0.4, -2.7], 'products of all σ agree', 15)] },
  ],
}));

// ═════════════ lie.volume-form ═════════════
interface VF { a: V2; b: V2 }
const vfDet = ({ a, b }: VF) => cr2(a, b);
const paraPts = (o: V2, a: V2, b: V2): V2[] => [o, c2(add2(o, a)), c2(add2(add2(o, a), b)), c2(add2(o, b))];
P.push(defineProbe<VF, number>({
  id: 'lie.volume-form/signed-area', concept: 'lie.volume-form', pattern: 'set-value', prompt: 'Set the signed area Ω(V₁, V₂).', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ a: [r.int(-3, 3), r.int(-3, 3)] as V2, b: [r.int(-3, 3), r.int(-3, 3)] as V2 }),
    (i) => len2(i.a) >= 1 && len2(i.b) >= 1 && Math.abs(vfDet(i)) >= 2 && Math.abs(vfDet(i)) <= 9 && Math.abs(i.a[0] + i.b[0]) <= 4 && Math.abs(i.a[1] + i.b[1]) <= 3),
  scene: (i) => scene2([-5, -3.4, 5, 3.4], grid(1),
    poly(paraPts([0, 0], i.a, i.b), 'fixed', 1.5, false, true, true),
    arr([0, 0], i.a, 'accent', `V₁ = ${tup(i.a)}`, 3), arr([0, 0], i.b, 'given', `V₂ = ${tup(i.b)}`, 3)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: vfDet,
  reveal: (i) => [poly(paraPts([0, 0], i.a, i.b), 'truth', 2.5, false, true), truthText(c2(mul2(add2(i.a, i.b), 0.5)), `Ω = ${n(vfDet(i))}`, 20)],
  hints: (i) => {
    const t1 = Math.atan2(i.a[1], i.a[0]), d = vfDet(i);
    let t2 = Math.atan2(i.b[1], i.b[0]); while (t2 - t1 > PI) t2 -= 2 * PI; while (t2 - t1 < -PI) t2 += 2 * PI;
    const lo = Math.max(1, Math.abs(d) - 2), hi = Math.abs(d) + 2;
    return [
      [poly(paraPts([0, 0], i.a, i.b), 'hint', 2.5, false, true)],
      [arcR([0, 0], 0.7, Math.min(t1, t2), Math.max(t1, t2), 'hint'), note([-3.4, 2.9], d > 0 ? 'V₁ → V₂ counter-clockwise: +' : 'V₁ → V₂ clockwise: −', 15)],
      [note([-3.4, 2.3], `|Ω| between ${lo} and ${hi}`, 15)],
      [note([-3.4, 1.7], `${pn(i.a[0])}·${pn(i.b[1])} − ${pn(i.a[1])}·${pn(i.b[0])}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -vfDet(i), hint: () => [note([3.2, -2.9], 'order matters: V₁ first', 15)] },
    { test: (p, i) => p === i.a[0] * i.b[1] + i.a[1] * i.b[0] && p !== vfDet(i), hint: () => [note([3.2, -2.9], 'subtract the cross term', 15)] },
  ],
}));

// What a swap, a flip, a doubling or a shear does to Ω.
type OpK = 'swap' | 'neg1' | 'dbl2' | 'shear';
interface SO { a: V2; b: V2; op: OpK }
const soNew = ({ a, b, op }: SO): [V2, V2] => (op === 'swap' ? [b, a] : op === 'neg1' ? [mul2(a, -1), b] : op === 'dbl2' ? [a, mul2(b, 2)] : [a, add2(b, a)]);
const soT = (i: SO) => { const [x, y] = soNew(i); return cr2(x, y); };
/** a turning arrow from the direction of a to the direction of b (the short way), radius r */
const soCurl = (a: V2, b: V2, r: number, role: Role = 'hint'): El2[] => {
  const t1 = Math.atan2(a[1], a[0]); let t2 = Math.atan2(b[1], b[0]);
  while (t2 - t1 > PI) t2 -= 2 * PI; while (t2 - t1 < -PI) t2 += 2 * PI;
  const sg = Math.sign(t2 - t1) || 1;
  return [{ k: 'arc', c: [0, 0], r, a0: Math.min(t1, t2), a1: Math.max(t1, t2), role, width: 2.5 }, arr(c2(mul2(u2(t2 - sg * 0.25), r)), c2(mul2(u2(t2), r)), role, undefined, 2.5)];
};
const SO_PROMPT: Record<OpK, string> = { swap: 'Swap the arrows: set the new Ω.', neg1: 'Flip V₁: set the new Ω.', dbl2: 'Double V₂: set the new Ω.', shear: 'Add V₁ to V₂: set Ω.' };
P.push(defineProbe<SO, number>({
  id: 'lie.volume-form/swap-sign', concept: 'lie.volume-form', pattern: 'set-value', prompt: 'Set Ω for the new pair.', difficulty: 2,
  promptFor: (i) => SO_PROMPT[i.op],
  generate: (r) => tryGen(r, () => ({ a: [r.int(-2, 2), r.int(-2, 2)] as V2, b: [r.int(-2, 2), r.int(-2, 2)] as V2, op: r.pick(['swap', 'neg1', 'dbl2', 'shear'] as OpK[]) }), (i) => {
    const d = cr2(i.a, i.b), [x, y] = soNew(i);
    return Math.abs(d) >= 2 && Math.abs(d) <= 6 && len2(i.a) >= 1 && len2(i.b) >= 1 && [x, y, add2(x, y)].every((v) => Math.abs(v[0]) <= 4 && Math.abs(v[1]) <= 3.2)
      && [x, y, add2(x, y), i.a, i.b, add2(i.a, i.b)].every((v) => !(v[0] < -1.2 && v[1] > 1.9));   // clear of the Ω label
  }),
  scene: (i) => {
    const [x, y] = soNew(i);
    return scene2([-5, -3.4, 5, 3.4], grid(1),
      poly(paraPts([0, 0], i.a, i.b), 'fixed', 1.2, false, true, true),
      seg([0, 0], i.a, 'fixed', 2, true), seg([0, 0], i.b, 'fixed', 2, true),
      poly(paraPts([0, 0], x, y), 'accent', 2, true, true),
      arr([0, 0], x, 'accent', 'V₁′', 3), arr([0, 0], y, 'given', 'V₂′', 3),
      rect(-4.9, 2.45, -1.7, 3.3, 'fixed', true, 1), txt([-3.3, 2.88], `Ω(V₁, V₂) = ${n(cr2(i.a, i.b))}`, 17));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: soT,
  reveal: (i) => [truthText([3.3, 2.88], `Ω′ = ${n(soT(i))}`, 20)],
  hints: (i) => {
    const [x, y] = soNew(i), a = i.a, b = i.b, au = unit2(a), foot = (q: V2) => c2(mul2(au, dot2(q, au)));
    const h2: El2[] = i.op === 'shear' ? [poly(paraPts([0, 0], a, b), 'hint', 2.5, false, true), note([3.3, -2.3], 'same base V₁', 15)]
      : i.op === 'dbl2' ? [arr([0, 0], b, 'hint', undefined, 3), arr(b, y, 'hint', undefined, 3), note([3.3, -2.3], 'V₂ twice over', 15)]
      : i.op === 'neg1' ? [arr([0, 0], a, 'hint', undefined, 3), note([3.3, -2.3], 'V₁ reversed', 15)]
      : [...soCurl(a, b, 0.8), note([3.3, -2.3], 'old turn V₁ → V₂', 15)];
    const ts = [0, len2(a), dot2(b, au), dot2(y, au)], baseLine = seg(c2(mul2(au, Math.min(...ts) - 0.4)), c2(mul2(au, Math.max(...ts) + 0.4)), 'hint', 1.2, true);
    const h3: El2[] = i.op === 'shear' ? [baseLine, seg(b, foot(b), 'hint', 2.5, true), seg(y, foot(y), 'hint', 2.5, true), note([3.3, -2.9], 'same height', 15)]
      : i.op === 'dbl2' ? [poly(paraPts(b, a, b), 'hint', 2.5, false, true), poly(paraPts([0, 0], a, b), 'hint', 2.5, false, true), note([3.3, -2.9], 'two old boxes', 15)]
      : [...(i.op === 'neg1' ? soCurl(a, b, 0.8) : []), ...soCurl(x, y, 1.2), note([3.3, -2.9], 'new turn V₁′ → V₂′', 15)];
    return [
    [box([-3.3, 2.88], 3.3, 0.8)],
    h2,
    h3,
    [note([3.3, 2.2], i.op === 'shear' ? 'Ω(V₁, V₁) = 0' : i.op === 'dbl2' ? 'one edge × 2' : i.op === 'neg1' ? 'one edge × (−1)' : 'Ω(V₂, V₁) = −Ω(V₁, V₂)', 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.op === 'shear' && p !== soT(i), hint: () => [note([3.3, 1.5], 'a shear keeps the area', 15)] },
    { test: (p, i) => i.op === 'swap' && p === cr2(i.a, i.b), hint: () => [note([3.3, 1.5], 'a swap flips the sign', 15)] },
    { test: (p, i) => i.op === 'dbl2' && p === 4 * cr2(i.a, i.b), hint: () => [note([3.3, 1.5], 'only one edge doubled', 15)] },
  ],
}));

// ═════════════ lie.volume-pullback ═════════════
interface AF { M: [[number, number], [number, number]] }
const afDet = ({ M }: AF) => M[0][0] * M[1][1] - M[0][1] * M[1][0];
const AF_M: V2 = [-3.3, 2.0];
P.push(defineProbe<AF, number>({
  id: 'lie.volume-pullback/area-factor', concept: 'lie.volume-pullback', pattern: 'set-value', prompt: 'By what factor does F*Ω scale Ω?', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ M: r() < 0.3 ? [[r.pick([2, 3, -2]), 0], [0, r.pick([1, 2, -1])]] as AF['M'] : [[r.int(-2, 3), r.int(-2, 2)], [r.int(-2, 2), r.int(-2, 3)]] as AF['M'] }), (i) => {
    const d = afDet(i), e1: V2 = [i.M[0][0], i.M[1][0]], e2: V2 = [i.M[0][1], i.M[1][1]], s = add2(e1, e2);
    return d !== 0 && Math.abs(d) <= 6 && [e1, e2, s].every((v) => v[0] >= -2.5 && v[0] <= 4 && Math.abs(v[1]) <= 3.2) && len2(e1) > 0.5 && len2(e2) > 0.5;
  }),
  scene: (i) => {
    const e1: V2 = [i.M[0][0], i.M[1][0]], e2: V2 = [i.M[0][1], i.M[1][1]];
    return scene2([-5, -3.4, 5, 3.4], grid(1),
      poly(paraPts([0, 0], [1, 0], [0, 1]), 'fixed', 2, false, true, true),
      poly(paraPts([0, 0], e1, e2), 'accent', 2, false, true, true),
      arr([0, 0], e1, 'accent', 'F e₁', 3), arr([0, 0], e2, 'given', 'F e₂', 3),
      rect(-4.95, 1.2, -1.75, 3.3, 'fixed', true, 1),
      txt([AF_M[0] - 1.1, AF_M[1]], 'F =', 18), ...bmat([AF_M[0] + 0.5, AF_M[1]], i.M.map((r) => r.map((x) => n(x))), 0.7, 0.5, 'given', 17),
      txt([-3.3, 2.95], 'F*Ω = ? · Ω', 16, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'slider' }),
  truth: afDet,
  reveal: (i) => [truthText([-3.3, 1.45], `det F = ${n(afDet(i))}`, 18)],
  hints: (i) => [
    [box([AF_M[0] + 0.5, AF_M[1]], 1.6, 1.1)],
    [note([3.3, 2.9], 'area of F(square)', 15)],
    [note([3.3, 2.3], afDet(i) < 0 ? 'F e₁ → F e₂ clockwise: −' : 'orientation kept: +', 15)],
    [note([3.3, 1.7], `${pn(i.M[0][0])}·${pn(i.M[1][1])} − ${pn(i.M[0][1])}·${pn(i.M[1][0])}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => afDet(i) < 0 && p === -afDet(i), hint: () => [note([3.3, -2.9], 'a flip makes it negative', 15)] },
    { test: (p, i) => p === i.M[0][0] * i.M[1][1] && p !== afDet(i), hint: () => [note([3.3, -2.9], 'the shear part counts too', 15)] },
  ],
}));

// Which maps keep every volume: det F = 1.
type VK = 'rot30' | 'rot90' | 'shear' | 'shearY' | 'squeeze' | 'stretch' | 'half' | 'double' | 'stretchY';
const VK_M: Record<VK, readonly (readonly number[])[]> = {
  rot30: LIN.rot30.M, rot90: LIN.rot90.M, shear: [[1, 1], [0, 1]], shearY: [[1, 0], [1, 1]], squeeze: [[2, 0], [0, 0.5]],
  stretch: [[2, 0], [0, 1]], half: [[0.5, 0], [0, 0.5]], double: [[2, 0], [0, 2]], stretchY: [[1, 0], [0, 1.5]],
};
const vkKeep = (k: VK) => Math.abs(det(VK_M[k]) - 1) < 1e-9;
const vkCard = (k: VK): Scene2 => {
  const M = VK_M[k], e1 = linApply(M, [1, 0]), e2 = linApply(M, [0, 1]);
  return card([-1.4, -0.9, 2.6, 2.3], { k: 'grid', step: 0.5, role: 'fixed' },
    poly(paraPts([0, 0], [1, 0], [0, 1]), 'fixed', 1.5, true, true),
    poly(paraPts([0, 0], e1, e2), 'accent', 2, false, true, true));
};
P.push(defineProbe<{ ks: VK[] }, number[]>({
  id: 'lie.volume-pullback/keeps-volume', concept: 'lie.volume-pullback', pattern: 'pick-picture', prompt: 'Pick every map with F*Ω = Ω.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle(['rot30', 'rot90', 'shear', 'shearY', 'squeeze', 'stretch', 'half', 'double', 'stretchY'] as VK[]).slice(0, 4) }),
    ({ ks }) => { const g = ks.filter(vkKeep).length; return g >= 1 && g <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    poly(paraPts([-3.6, -1.2], [1.6, 0], [0, 1.6]), 'fixed', 2, true, true, true), txt([-2.8, -1.8], 'unit square', 14, 'fixed'),
    txt([1.6, 1.2], 'F*Ω = Ω ?', 26), txt([1.6, 0.0], 'every area kept', 16, 'accent'),
    txt([1.6, -1.2], 'grid: ½ units', 14, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(vkCard), tall: true }),
  truth: ({ ks }) => ks.map((k, j) => (vkKeep(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, 2.5], pickMarks(ks.map(vkKeep)), 18)],
  hints: () => [
    [box([1.6, 1.2], 3.6, 0.9)],
    [note([1.6, -2.0], 'factor = det F', 15)],
    [note([-2.8, 1.6], 'need det F = 1', 15)],
    [note([-2.8, 0.9], 'count the ½-squares', 14)],
  ],
  misconceptions: [{ test: (p, { ks }) => ks.some((k, j) => (k === 'shear' || k === 'shearY' || k === 'squeeze') && !p.includes(j)), hint: () => [note([1.6, 2.4], 'shape changes, area stays', 15)] }],
}));

// ═════════════ lie.invariant-volume ═════════════
// Two groups. SE(2): a box of planar poses (a × b positions, Δθ of heading, drawn in 0.5 cells and 0.5 rad sectors)
// carried to g keeps its volume either way (each carry has det 1). The scale-and-shift group x ↦ s·x + t, poses drawn as
// points (t, s): L_g(s, t) = (σs, σt + τ) multiplies plain area by σ², R_g(s, t) = (sσ, sτ + t) by σ, so only
// ds dt / s² (left) or ds dt / s (right) is kept.
interface CB { fam: 'se2' | 'aff'; side: 'left' | 'right'; a: number; b: number; dt: number; g: Pose2; sg: number; ta: number }
const CB_O: V2 = [-3.0, -1.2];
const cbT = (i: CB) => cl(i.fam === 'se2' ? i.a * i.b * i.dt : i.a * i.b * (i.side === 'left' ? i.sg * i.sg : i.sg));
/** SE(2): the corners of the carried boxes in the picture (one per heading slice for a right carry). */
function cbSe2Boxes(i: CB): V2[][] {
  const corners = rectP(-i.a / 2, -i.b / 2, i.a / 2, i.b / 2), W = (p: V2): V2 => c2(add2(CB_O, p)), gp = org(i.g);
  if (i.side === 'left') return [corners.map((c) => W(add2(rot2v(c, i.g.t), gp)))];
  return [-i.dt / 2, 0, i.dt / 2].map((th) => corners.map((c) => W(add2(c, rot2v(gp, th)))));
}
/** Affine group: the carried box at e = {s ∈ 1 ± b/2, t ∈ ±a/2}, drawn at (t, s). */
const cbAffBox = (i: CB): V2[] => rectP(-i.a / 2, 1 - i.b / 2, i.a / 2, 1 + i.b / 2).map(([t, s]) =>
  c2(i.side === 'left' ? [i.sg * t + i.ta, i.sg * s] : [s * i.ta + t, s * i.sg]));
const hopArr = (a: V2, b: V2, h: number, label: string, role: Role = 'fixed'): El2[] => {
  const f = (s: number): V2 => c2([a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s + h * 4 * s * (1 - s)]);
  return [{ k: 'param', f, from: 0.12, to: 0.84, role, width: 2 }, arr(f(0.8), f(0.86), role, undefined, 2), txt(add2(f(0.5), [0, 0.35]), label, 15, role)];
};
P.push(defineProbe<CB, number>({
  id: 'lie.invariant-volume/carry-box', concept: 'lie.invariant-volume', pattern: 'set-value', prompt: 'Set the volume of the carried box.', difficulty: 3,
  promptFor: (i) => (i.fam === 'aff' ? (i.side === 'left' ? 'Left-carried box: set its plain area.' : 'Right-carried box: set its plain area.')
    : (i.side === 'left' ? 'Left-carried box at g: set its volume.' : 'Right-carried box at g: set its volume.')),
  generate: (r) => {
    const fam = r() < 0.5 ? 'se2' : 'aff', side = r.pick(['left', 'right'] as const);
    return tryGen(r, () => fam === 'se2'
      ? { fam, side, a: r.pick([1, 1.5, 2]), b: r.pick([1, 1.5]), dt: r.pick([0.5, 1, 1.5]), sg: 1, ta: 0,
        g: side === 'left' ? pose(r.pick([45, 90, -60, 120]), r.pick([4.2, 4.6]), r.pick([1.8, 2.2])) : pose(r.pick([45, 90, -60, 120]), r.pick([2.4, 2.8]), r.pick([0.8, 1.2])) }
      : { fam, side, a: r.pick([0.5, 1]), b: r.pick([0.5, 1]), dt: 0, g: pose(0, 0, 0), sg: r.pick([2, 3, 0.5]), ta: side === 'left' ? r.pick([4, 5]) : r.pick([2, 3, 4]) },
    (i) => {
      const t = cbT(i);
      if (Math.abs(t * 4 - Math.round(t * 4)) > 1e-9 || t > 6) return false;
      if (i.fam === 'se2') return cbSe2Boxes(i).flat().every((p) => p[0] > -4.8 && p[0] < 4.8 && p[1] > -3.2 && p[1] < 2.3);
      return cbAffBox(i).every((p) => p[0] < 8.2 && p[1] < 4.9) && Math.abs(i.a * i.b - t) > 0.2;
    });
  },
  scene: (i) => {
    if (i.fam === 'aff') {
      const gP: V2 = [i.ta, i.sg];
      return scene2([-1.5, -0.7, 8.5, 5.1],
        { k: 'grid', step: 0.5, role: 'fixed', axes: false },
        seg([-1.4, 0], [8.4, 0], 'fixed', 2), seg([0, 0], [0, 5.0], 'fixed', 1.5),
        txt([7.6, -0.4], 't: shift', 14, 'fixed'), txt([-0.85, 4.75], 's: scale', 14, 'fixed'),
        ...[1, 2, 3, 4].map((k) => txt([-1.2, k], `${k}`, 12, 'fixed')), ...[2, 4, 6, 8].map((k) => txt([k, -0.35], `${k}`, 12, 'fixed')),
        poly(rectP(-i.a / 2, 1 - i.b / 2, i.a / 2, 1 + i.b / 2), 'given', 2, false, true, true), pt([0, 1], 'given', 'e', 5),
        pt(gP, 'accent', 'g', 7),
        ...hopArr([0, 1], gP, 1.2, i.side === 'left' ? 'L_g' : 'R_g'),
        txt([4.5, 4.7], 'pose (s, t): x ↦ s x + t', 15, 'fixed'),
        txt([4.5, 4.15], `g: x ↦ ${n(i.sg)}x + ${n(i.ta)}`, 16, 'accent'));
    }
    const W = (p: V2): V2 => c2(add2(CB_O, p)), gp = org(i.g);
    const fan = (c: V2, t0: number, role: Role): El2[] => [arcR(c, 0.55, t0 - i.dt / 2, t0 + i.dt / 2, role),
      ...xs(-i.dt / 2, i.dt / 2, Math.round(i.dt / 0.5) + 1).map((u) => seg(c, c2(add2(c, mul2(u2(t0 + u), 0.55))), role, 1.5))];
    const cells: El2[] = [
      ...xs(-i.a / 2, i.a / 2, Math.round(i.a / 0.5) + 1).slice(1, -1).map((x) => seg(W([x, -i.b / 2]), W([x, i.b / 2]), 'fixed', 1)),
      ...xs(-i.b / 2, i.b / 2, Math.round(i.b / 0.5) + 1).slice(1, -1).map((y) => seg(W([-i.a / 2, y]), W([i.a / 2, y]), 'fixed', 1)),
    ];
    const boxes = cbSe2Boxes(i);
    return scene2([-5, -3.4, 5, 3.4],
      poly(rectP(-i.a / 2, -i.b / 2, i.a / 2, i.b / 2).map(W), 'given', 2, false, true, true), ...cells, ...fan(CB_O, 0, 'given'),
      fr(pose(0, CB_O[0], CB_O[1]), 'fixed', 'e', 0.5),
      txt([-3.0, 3.0], 'cells 0.5 × 0.5', 14, 'fixed'), txt([-3.0, 2.55], 'sectors 0.5 rad', 14, 'fixed'),
      fr(pose(i.g.t / DEG, W(gp)[0], W(gp)[1]), 'given', 'g', 0.5),
      ...hopArr(W([0, i.b / 2 + 0.2]), W(add2(gp, [0, 0.6])), 1.0, i.side === 'left' ? 'L_g' : 'R_g'),
      ...boxes.map((b, k) => poly(b, 'accent', boxes.length > 1 ? 1.5 : 2, boxes.length > 1 && k !== 1, true, boxes.length === 1 || k === 1)),
      ...fan(W(gp), i.g.t, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: cbT,
  live: (i, p) => {
    if (i.fam !== 'aff' || p <= 0) return [];
    const k = Math.sqrt(p / (i.a * i.b)), w = (i.a * k) / 2, h = (i.b * k) / 2;
    return [poly(rectP(i.ta - w, i.sg - h, i.ta + w, i.sg + h), 'pred', 1.5, true, true)];
  },
  reveal: (i) => i.fam === 'aff'
    ? [poly(cbAffBox(i), 'truth', 2.5, false, true, true), truthText([1.4, 4.35], `area = ${n(cbT(i))}`, 18), truthText([1.4, 3.8], i.side === 'left' ? 'ds dt / s² kept' : 'ds dt / s kept', 15)]
    : [truthText([2.8, -1.3], `vol = ${n(i.a)}·${n(i.b)}·${n(i.dt)} = ${n(cbT(i))}`, 18)],
  hints: (i) => i.fam === 'aff' ? [
    [ring([i.ta, i.sg], 0.35), box([4.5, 4.15], 3.4, 0.5)],
    [note([1.4, 4.35], i.side === 'left' ? 'L_g: g ∘ pose' : 'R_g: pose ∘ g', 15)],
    [note([1.4, 3.85], i.side === 'left' ? `(s, t) ↦ (${n(i.sg)}s, ${n(i.sg)}t + ${n(i.ta)})` : `(s, t) ↦ (${n(i.sg)}s, ${n(i.ta)}s + t)`, 15)],
    [note([1.4, 3.35], i.side === 'left' ? `both sides ×${n(i.sg)}` : `height ×${n(i.sg)}, sheared`, 15)],
  ] : [
    [box(CB_O, i.a + 0.35, i.b + 0.35)],
    [note([2.8, -2.3], i.side === 'left' ? 'a rigid turn + shift' : 'each heading shifts', 15)],
    [note([2.8, -2.85], 'det of the carry = 1', 15)],
    [note([2.8, -1.8], `${(i.a / 0.5) * (i.b / 0.5)} cells, ${i.dt / 0.5} sectors`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.fam === 'se2' && p === i.a * i.b && i.dt !== 1, hint: () => [note([0.4, 2.9], 'include the angle range', 15)] },
    { test: (p, i) => i.fam === 'aff' && p === cl(i.a * i.b), hint: () => [note([1.4, 4.85], 'plain area changes here', 15)] },
    { test: (p, i) => i.fam === 'aff' && i.side === 'left' && p === cl(i.a * i.b * i.sg), hint: () => [note([1.4, 4.85], 'left carry scales t too', 15)] },
    { test: (p, i) => i.fam === 'aff' && i.side === 'right' && p === cl(i.a * i.b * i.sg * i.sg), hint: () => [note([1.4, 4.85], 'right carry only shears t', 15)] },
  ],
}));

// Classify volumes from what the two carries do to a box of volume 2: left-invariant ⇔ L_g keeps it, right ⇔ R_g keeps it,
// bi-invariant ⇔ both keep it.
type BCK = 'L' | 'R' | 'B' | 'N';
interface BCC { k: BCK; vl: number; vr: number }
interface BC { mode: 'bi' | 'left' | 'right'; cs: BCC[] }
const bcFits = (mode: BC['mode'], k: BCK) => (mode === 'bi' ? k === 'B' : mode === 'left' ? k === 'L' || k === 'B' : k === 'R' || k === 'B');
const bcCard = (c: BCC): Scene2 => {
  const sq = (ctr: V2, v: number, role: Role): El2[] => { const h = 0.32 * Math.sqrt(v / 2); return [rect(ctr[0] - h, ctr[1] - h, ctr[0] + h, ctr[1] + h, role, true, 1.5), txt(ctr, n(v), 15, role)]; };
  return card([-2.1, -1.5, 2.1, 1.5],
    ...sq([-1.3, 0], 2, 'given'), txt([-1.3, -0.75], 'at e', 12, 'fixed'),
    arr([-0.6, 0.15], [0.35, 0.7], 'fixed', undefined, 1.5), txt([-0.35, 0.85], 'L_g', 13, 'fixed'),
    arr([-0.6, -0.15], [0.35, -0.7], 'fixed', undefined, 1.5), txt([-0.35, -0.85], 'R_g', 13, 'fixed'),
    ...sq([1.25, 0.8], c.vl, 'accent'), ...sq([1.25, -0.8], c.vr, 'accent'));
};
P.push(defineProbe<BC, number[]>({
  id: 'lie.invariant-volume/bi-condition', concept: 'lie.invariant-volume', pattern: 'pick-picture', prompt: 'Pick every bi-invariant volume.', difficulty: 2,
  promptFor: (i) => (i.mode === 'bi' ? 'Pick every bi-invariant volume.' : i.mode === 'left' ? 'Pick every left-invariant volume.' : 'Pick every right-invariant volume.'),
  generate: (r) => {
    const mode = r.pick(['bi', 'bi', 'left', 'right'] as const);
    return tryGen(r, () => ({
      mode, cs: [0, 1, 2, 3].map(() => {
        const k = r.pick(['L', 'R', 'B', 'N'] as BCK[]), ch = () => r.pick([1, 4, 8]);
        return { k, vl: k === 'L' || k === 'B' ? 2 : ch(), vr: k === 'R' || k === 'B' ? 2 : ch() };
      }),
    }), (i) => { const t = i.cs.filter((c) => bcFits(mode, c.k)).length; return t >= 1 && t <= 3 && i.cs.some((c) => c.k === 'L' || c.k === 'R'); });
  },
  scene: () => scene2([-5, -3, 5, 3],
    rect(-0.5, -0.4, 0.5, 0.4, 'given', true, 2), txt([0, -0.8], 'box at e', 15),
    arr([0.7, 0.3], [2.6, 1.4], 'accent', undefined, 2.5), txt([1.3, 1.3], 'L_g', 16, 'accent'), txt([3.4, 1.7], 'g·box', 15, 'accent'),
    arr([0.7, -0.3], [2.6, -1.4], 'accent', undefined, 2.5), txt([1.3, -1.3], 'R_g', 16, 'accent'), txt([3.4, -1.7], 'box·g', 15, 'accent'),
    txt([-3.0, 1.2], 'Ω(box) = 2', 18), txt([-3.0, 0.4], 'carried: still 2?', 15, 'fixed')),
  widget: ({ cs }) => ({ k: 'pick', options: cs.map(bcCard) }),
  truth: ({ mode, cs }) => cs.map((c, j) => (bcFits(mode, c.k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ mode, cs }) => [truthText([-3.0, -1.2], pickMarks(cs.map((c) => bcFits(mode, c.k))), 18), truthText([-3.0, -2.0], mode === 'bi' ? 'both stay 2' : mode === 'left' ? 'L_g keeps 2' : 'R_g keeps 2', 15)],
  hints: ({ mode }) => [
    [box([-3.0, 1.2], 2.8, 0.7)],
    [note([-3.0, -2.6], 'compare with 2', 15)],
    [ring(mode === 'right' ? [1.3, -1.3] : [1.3, 1.3], 0.4), ...(mode === 'bi' ? [ring([1.3, -1.3], 0.4)] : [])],
    [note([0, 2.6], mode === 'bi' ? 'one changed: no' : mode === 'left' ? 'R_g may change' : 'L_g may change', 15)],
  ],
  misconceptions: [
    { test: (p, { mode, cs }) => mode === 'bi' && p.some((j) => cs[j]!.k === 'L' || cs[j]!.k === 'R'), hint: () => [note([-3.0, 2.2], 'that is one side only', 15)] },
    { test: (p, { mode, cs }) => mode === 'left' && p.some((j) => cs[j]!.k === 'R'), hint: () => [note([-3.0, 2.2], 'that is the right carry', 15)] },
    { test: (p, { mode, cs }) => mode === 'right' && p.some((j) => cs[j]!.k === 'L'), hint: () => [note([-3.0, 2.2], 'that is the left carry', 15)] },
    { test: (p, { mode, cs }) => mode !== 'bi' && cs.some((c, j) => c.k === 'B' && !p.includes(j)), hint: () => [note([-3.0, 2.2], 'bi-invariant counts too', 15)] },
  ],
}));

// ═════════════ lie.bi-invariant-volume-se3 ═════════════
// Ad_h = [R p̂R; 0 R] is block triangular: det = det R · det R = 1.
// With a change of length unit ×λ on top, the top rows scale: [λR λp̂R; 0 R] has det λ³.
interface DA { rk: 'z90' | 'x90' | 'y180' | 'z180'; p: V3; lam: number }
const daR = (k: DA['rk']) => (k === 'z90' ? rotZ(PI / 2) : k === 'x90' ? rotX(PI / 2) : k === 'y180' ? rotY(PI) : rotZ(PI)).map((r) => r.map((x) => Math.round(x)));
const daTxt: Record<DA['rk'], string> = { z90: '90° about z', x90: '90° about x', y180: '180° about y', z180: '180° about z' };
const DA_M: V2 = [1.7, -0.1];
const daT = (i: DA) => cl(i.lam ** 3);
P.push(defineProbe<DA, number>({
  id: 'lie.bi-invariant-volume-se3/det-ad', concept: 'lie.bi-invariant-volume-se3', pattern: 'set-value', prompt: 'Set det Ad_h for this h.', difficulty: 3,
  promptFor: (i) => (i.lam === 1 ? 'Set det Ad_h for this h.' : 'Lengths rescaled too: set the det.'),
  generate: (r) => tryGen(r, () => ({ rk: r.pick(['z90', 'x90', 'y180', 'z180'] as DA['rk'][]), p: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] as V3, lam: r() < 0.5 ? 1 : r.pick([2, 3, 0.5]) }), (i) => norm(i.p) > 0),
  scene: (i) => {
    const R = daR(i.rk), pR = mul(hat(i.p), R).map((r) => r.map((x) => Math.round(x) + 0)), L = i.lam;
    const rows = [0, 1, 2].map((k) => [...R[k]!, ...pR[k]!].map((x) => cl(L * x))).concat([0, 1, 2].map((k) => [0, 0, 0, ...R[k]!]));
    const cw = 0.55, ch = 0.45, x0 = DA_M[0] - 3 * cw, y0 = DA_M[1] - 3 * ch;
    return scene2([-5, -3, 5, 3],
      txt([-3.3, 2.0], `R: ${daTxt[i.rk]}`, 17), txt([-3.3, 1.2], `p = ${tup(i.p)}`, 17),
      L !== 1 && txt([-3.3, 0.5], `then lengths ×${n(L)}`, 16, 'accent'),
      txt([-3.3, -0.2], L === 1 ? 'det Ad_h = ?' : 'det = ?', 22, 'accent'),
      txt([L === 1 ? DA_M[0] - 3.05 : DA_M[0] - 2.3, DA_M[1]], L === 1 ? 'Ad_h =' : 'M =', 18),
      ...bmat(DA_M, rows.map((r) => r.map((x) => n(x))), cw, ch, 'given', 14),
      seg([DA_M[0], y0], [DA_M[0], y0 + 6 * ch], 'fixed', 1, true), seg([x0, DA_M[1]], [x0 + 6 * cw, DA_M[1]], 'fixed', 1, true),
      txt([DA_M[0] - 1.5 * cw, DA_M[1] + 3 * ch + 0.3], L === 1 ? 'R' : `${n(L)}R`, 13, 'fixed'), txt([DA_M[0] + 1.5 * cw, DA_M[1] + 3 * ch + 0.3], L === 1 ? 'p̂R' : `${n(L)}p̂R`, 13, 'fixed'));
  },
  widget: (i) => (i.lam === 1 ? { k: 'value', min: -2, max: 3, step: 0.5, start: 0, display: 'slider' } : { k: 'value', min: 0, max: 30, step: 0.125, start: 0, display: 'slider' }),
  truth: daT,
  reveal: (i) => [truthText([-3.3, -1.0], i.lam === 1 ? 'det Ad_h = 1' : `det = ${n(i.lam)}³ = ${n(daT(i), 3)}`, 20)],
  hints: (i) => i.lam === 1 ? [
    [box([DA_M[0] - 1.5 * 0.55, DA_M[1] - 1.5 * 0.45], 1.7, 1.4)],
    [note([-3.3, -1.0], 'block triangular', 16)],
    [note([-3.3, -1.7], 'det R · det R', 16)],
    [note([-3.3, -2.4], 'det R = 1', 16)],
  ] : [
    [box([DA_M[0] - 1.5 * 0.55, DA_M[1] + 1.5 * 0.45], 1.7, 1.4)],
    [note([-3.3, -1.0], 'block triangular', 16)],
    [note([-3.3, -1.7], `det(${n(i.lam)}R) · det R`, 16)],
    [note([-3.3, -2.4], `det(${n(i.lam)}R) = ${n(i.lam)}³`, 16)],
  ],
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([1.7, -2.6], 'a zero block ≠ zero det', 15)] },
    { test: (p, i) => i.lam === 1 && p === 2, hint: () => [note([1.7, -2.6], 'multiply the blocks, don’t add', 15)] },
    { test: (p, i) => i.lam !== 1 && p === 1, hint: () => [note([1.7, -2.6], 'new units change the det', 15)] },
    { test: (p, i) => i.lam !== 1 && p === i.lam, hint: () => [note([1.7, -2.6], 'λ scales three rows', 15)] },
    { test: (p, i) => i.lam !== 1 && p === cl(i.lam ** 6), hint: () => [note([1.7, -2.6], 'the bottom rows stay', 15)] },
  ],
}));

// Frame change by h in the plane: a twist's length |v|² + ω² changes (|v| = |ω|·distance to the axis), while the volume
// det[ξ₁ ξ₂ ξ₃] does not, since det Ad_h = 1.
interface MV { kind: 'len' | 'vol'; c: V2; p: V2; th: number; V: number }
const mvLen = (c: V2, o: V2) => dot2(sub2(c, o), sub2(c, o)) + 1;
const MV_X = 4.6;
P.push(defineProbe<MV, number>({
  id: 'lie.bi-invariant-volume-se3/metric-or-volume', concept: 'lie.bi-invariant-volume-se3', pattern: 'set-value', prompt: 'Seen from B: set length or volume.', difficulty: 3,
  promptFor: (i) => (i.kind === 'vol' ? 'Seen from B, set the box volume.' : 'Seen from B, set the twist length.'),
  generate: (r) => {
    const kind = r() < 0.5 ? 'vol' : 'len';
    return tryGen(r, () => ({ kind, c: [r.int(-2, 2), r.int(-2, 2)] as V2, p: [r.int(-2, 2), r.int(-2, 1)] as V2, th: r.pick([0, 90, -90, 180]), V: r.int(2, 9) }), (i) => {
      const a = mvLen(i.c, [0, 0]), b = mvLen(i.c, i.p);
      return len2(i.p) >= 2 && a !== b && b <= 20 && i.V !== a && i.V !== b && dist2(i.c, i.p) > 1.4 && len2(i.c) > 1.4;
    });
  },
  scene: (i) => {
    const d = unit2(i.p), mid = mul2(i.p, 0.5);
    return scene2([-3.6, -3.2, 6.6, 3.2], grid(),
      rect(3.0, -3.1, 6.55, 3.1, 'fixed', true, 1),
      fr(pose(0, 0, 0), 'fixed', 'A', 0.7), fr(pose(i.th, i.p[0], i.p[1]), 'given', 'B', 0.7),
      arr(mul2(d, 0.3), c2(sub2(i.p, mul2(d, 0.35))), 'fixed', undefined, 1.5), txt(c2(add2(mid, mul2(perp(d), 0.35))), 'h', 15, 'fixed'),
      ...axisDot(i.c, 1, 'accent', 0.45), txt([i.c[0] + 0.75, i.c[1] - 0.45], 'ξ₁', 15, 'accent'),
      txt([MV_X, 2.6], '|ξ|² = |v|² + ω²', 15, 'fixed'),
      txt([MV_X, 1.9], 'ξ₁: spin, ω = 1', 15, 'accent'),
      txt([MV_X, 1.2], `|ξ₁|²_A = ${mvLen(i.c, [0, 0])}`, 17),
      txt([MV_X, 0.3], `det_A[ξ₁ ξ₂ ξ₃] = ${i.V}`, 15),
      txt([MV_X, -0.7], i.kind === 'len' ? '|ξ₁|²_B = ?' : 'det_B[ξ₁ ξ₂ ξ₃] = ?', 16, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: (i) => (i.kind === 'len' ? mvLen(i.c, i.p) : i.V),
  reveal: (i) => [seg(i.p, i.c, 'truth', 2, true),
    truthText([MV_X, -1.5], `|ξ₁|²_B = ${mvLen(i.c, i.p)}`, 16), truthText([MV_X, -2.1], `det_B = ${i.V}`, 16),
    truthText([MV_X, -2.75], 'only volume stays', 13)],
  hints: (i) => i.kind === 'len' ? [
    [ring(i.c, 0.6)],
    [seg(i.p, i.c, 'hint', 2, true), note([MV_X, -1.5], 'distance from B', 14)],
    [note([MV_X, -2.1], '|v_B| = |ω|·d_B', 15)],
    [note([MV_X, -2.75], `d_B² = ${dot2(sub2(i.c, i.p), sub2(i.c, i.p))}`, 15)],
  ] : [
    [box([MV_X, 0.3], 3.4, 0.55)],
    [note([MV_X, -1.5], 'det_B = det Ad_h · det_A', 13)],
    [note([MV_X, -2.1], 'Ad_h: block triangular', 14)],
    [note([MV_X, -2.75], 'det Ad_h = 1', 15)],
  ],
  misconceptions: [
    { test: (q, i) => i.kind === 'len' && q === mvLen(i.c, [0, 0]), hint: () => [note([0, 2.85], 'slides change with frame', 15)] },
    { test: (q, i) => i.kind === 'vol' && q !== i.V, hint: () => [note([0, 2.85], 'det Ad_h = 1', 15)] },
  ],
}));

// Not every group has this: on x ↦ a·x + b (poses drawn as points (b, a)), the left-invariant volume ds db / a² is not
// right-invariant. R_g has Jacobian det a₀, so a right carry divides the left volume by a₀ (det Ad_g = a₀ ≠ 1).
interface NA { a0: number; b0: number; w: number; lo: number; V0: number }
const naBox = (i: NA): V2[] => rectP(-i.w / 2, i.lo, i.w / 2, i.lo * 2);
const naR = (i: NA, [t, s]: V2): V2 => c2([s * i.b0 + t, s * i.a0]);
const naL = (i: NA, [t, s]: V2): V2 => c2([i.a0 * t + i.b0, i.a0 * s]);
const naT = (i: NA) => cl(i.V0 / i.a0);
P.push(defineProbe<NA, number>({
  id: 'lie.bi-invariant-volume-se3/not-always', concept: 'lie.bi-invariant-volume-se3', pattern: 'set-value', prompt: 'Right-carried box: set its left volume.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const w = r.pick([1, 2, 3]), lo = r.pick([0.5, 1]);
    return { a0: r.pick([2, 3, 0.5]), b0: r.pick([2, 3, 4, 5]), w, lo, V0: cl(w * (1 / lo - 1 / (2 * lo))) };
  }, (i) => {
    const t = naT(i), all = [...naBox(i).map((q) => naR(i, q)), ...naBox(i).map((q) => naL(i, q))];
    return Math.abs(t * 4 - Math.round(t * 4)) < 1e-9 && t <= 6 && t !== i.V0 && all.every((q) => q[0] > -1.2 && q[0] < 8.2 && q[1] < 4.9);
  }),
  scene: (i) => scene2([-1.5, -0.7, 8.5, 5.1],
    { k: 'grid', step: 0.5, role: 'fixed', axes: false },
    seg([-1.4, 0], [8.4, 0], 'fixed', 2), seg([0, 0], [0, 5.0], 'fixed', 1.5),
    txt([7.6, -0.4], 'b: shift', 14, 'fixed'), txt([-0.85, 4.75], 'a: scale', 14, 'fixed'),
    ...[1, 2, 3, 4].map((k) => txt([-1.2, k], `${k}`, 12, 'fixed')), ...[2, 4, 6, 8].map((k) => txt([k, -0.35], `${k}`, 12, 'fixed')),
    poly(naBox(i), 'given', 2, false, true, true), pt([0, 1], 'given', 'e', 5),
    poly(naBox(i).map((q) => naL(i, q)), 'fixed', 1.5, true, true), txt(c2(add2(naL(i, [i.w / 2, 2 * i.lo]), [0.5, 0.2])), `L_g: ${n(i.V0)}`, 13, 'fixed'),
    pt([i.b0, i.a0], 'accent', 'g', 7),
    txt([4.6, 4.7], 'Ω = da db / a²', 16, 'accent'),
    txt([4.6, 4.15], `g: x ↦ ${n(i.a0)}x + ${n(i.b0)}`, 15, 'accent'),
    txt([1.8, 2.6], `Ω(box) = ${n(i.V0)}`, 15)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: naT,
  reveal: (i) => [poly(naBox(i).map((q) => naR(i, q)), 'truth', 2.5, false, true, true),
    truthText([4.6, 3.55], `Ω = ${n(i.V0)} / ${n(i.a0)} = ${n(naT(i))}`, 16), truthText([4.6, 3.0], `det Ad_g = ${n(i.a0)}`, 15)],
  hints: (i) => [
    [ring([i.b0, i.a0], 0.35), box([1.8, 2.6], 2.4, 0.5)],
    [note([4.6, 2.3], 'R_g: (a, b) ↦ (a·a₀, a·b₀ + b)', 13)],
    [note([4.6, 1.8], `plain area ×${n(i.a0)}`, 15)],
    [note([4.6, 1.3], `heights ×${n(i.a0)}: 1/a² ÷ ${n(i.a0 * i.a0)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.V0, hint: () => [note([4.6, 0.7], 'left volume, right carry', 15)] },
    { test: (p, i) => p === cl(i.V0 * i.a0), hint: () => [note([4.6, 0.7], 'density 1/a² shrinks it', 15)] },
  ],
}));

// ═════════════ lie.so3-volume ═════════════
// −¼⟨ω₁, [ω₂, ω₃]⟩_K = ω₁ · (ω₂ × ω₃): the triple product, the signed volume of the box on the three axes.
interface TP { w: V3[] }
const tpDet = ({ w }: TP) => cl(det(w.map((v) => [...v])));
const TP_X = 3.3;
P.push(defineProbe<TP, number>({
  id: 'lie.so3-volume/triple', concept: 'lie.so3-volume', pattern: 'set-value', prompt: 'Set the volume Ω(ω₁, ω₂, ω₃).', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ w: [0, 1, 2].map(() => [r.int(-1, 2), r.int(-1, 2), r.int(0, 2)] as V3) }), (i) => {
    const d = Math.abs(tpDet(i)), s = add3(add3(i.w[0]!, i.w[1]!), i.w[2]!);
    return d >= 1 && d <= 8 && i.w.every((v) => norm(v) >= 1) && s.every((x) => Math.abs(x) <= 3) && s[2] <= 2.5;
  }),
  scene: (i) => {
    const [a, b, c] = i.w as [V3, V3, V3], ab = add3(a, b), ac = add3(a, c), bc = add3(b, c), abc = add3(ab, c);
    const edges: [V3, V3][] = [[a, ab], [a, ac], [b, ab], [b, bc], [c, ac], [c, bc], [ab, abc], [ac, abc], [bc, abc]];
    return scene3([
      ...edges.map(([p, q]) => S3(p, q, 'fixed', 1.2)),
      A3([0, 0, 0], a, 'accent', 'ω₁', 4), A3([0, 0, 0], b, 'given', 'ω₂', 4), A3([0, 0, 0], c, 'accent', 'ω₃', 4),
      T3(LEFT3(TP_X, 2.5), `ω₁ = ${tup(a)}`, 'accent', 16),
      T3(LEFT3(TP_X, 2.1), `ω₂ = ${tup(b)}`, 'given', 16),
      T3(LEFT3(TP_X, 1.7), `ω₃ = ${tup(c)}`, 'accent', 16),
      T3(LEFT3(TP_X, 1.2), 'Ω = −¼⟨ω₁, [ω₂, ω₃]⟩_K', 'fixed', 14),
    ], { distance: 6.5, target: [0, 0, 0.9] });
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 0, display: 'slider' }),
  truth: tpDet,
  reveal: (i) => [T3(LEFT3(TP_X, -0.85), `Ω = ${n(tpDet(i))}`, 'truth', 20)],
  hints: (i) => {
    const [a, b, c] = i.w as [V3, V3, V3];
    return [
      [ring3(sc3(add3(add3(a, b), c), 0.5), 0.5)],
      [note3(LEFT3(TP_X, 0.75), 'triple product')],
      [note3(LEFT3(TP_X, 0.35), 'ω₁ · (ω₂ × ω₃)')],
      [note3(LEFT3(TP_X, -0.05), `ω₂ × ω₃ = ${tup(cross(b, c))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -tpDet(i), hint: () => [note3(LEFT3(TP_X, -0.45), 'mind the order')] },
    { test: (p, i) => { const k = cross(i.w[1]!, i.w[2]!); return p === k[0]! + k[1]! + k[2]! && p !== tpDet(i); }, hint: () => [note3(LEFT3(TP_X, -0.45), 'dot with ω₁ too')] },
  ],
}));

// Swap, cycle, repeat or rescale the axes: alternating and linear.
type SC = 'swap12' | 'swap23' | 'cycle' | 'repeat' | 'double' | 'neg';
const SC_ARGS: Record<SC, string> = { swap12: 'Ω(ω₂, ω₁, ω₃)', swap23: 'Ω(ω₁, ω₃, ω₂)', cycle: 'Ω(ω₂, ω₃, ω₁)', repeat: 'Ω(ω₁, ω₁, ω₃)', double: 'Ω(2ω₁, ω₂, ω₃)', neg: 'Ω(−ω₁, ω₂, ω₃)' };
const SC_F: Record<SC, number> = { swap12: -1, swap23: -1, cycle: 1, repeat: 0, double: 2, neg: -1 };
const SC_FS = [1, -1, 0, 2];
interface SCI { w: V3[]; op: SC; ord: number[] }
const scV = (i: SCI) => tpDet({ w: i.w });
const scNew = (i: SCI): [V3, V3, V3] => {
  const [a, b, c] = i.w as [V3, V3, V3];
  return i.op === 'swap12' ? [b, a, c] : i.op === 'swap23' ? [a, c, b] : i.op === 'cycle' ? [b, c, a] : i.op === 'repeat' ? [a, a, c] : i.op === 'double' ? [sc3(a, 2), b, c] : [sc3(a, -1), b, c];
};
/** the 12 edges of the box on u, v, w */
const boxEdges = (u: V3, v: V3, w: V3, role: Role, width: number): El3[] => {
  const o: V3 = [0, 0, 0], uv = add3(u, v), uw = add3(u, w), vw = add3(v, w), uvw = add3(uv, w);
  return ([[o, u], [o, v], [o, w], [u, uv], [u, uw], [v, uv], [v, vw], [w, uw], [w, vw], [uv, uvw], [uw, uvw], [vw, uvw]] as [V3, V3][]).map(([p, q]) => S3(v3c(p), v3c(q), role, width));
};
/** a turning path through the directions of the slots, in slot order, ending in an arrowhead */
const curl3 = (vs: readonly V3[], r: number, role: Role = 'hint'): El3[] => {
  const pts: V3[] = [];
  for (let k = 0; k + 1 < vs.length; k++) for (let s2 = 0; s2 <= 8; s2++) {
    const t = s2 / 8, d = add3(sc3(vs[k]!, (1 - t) / norm(vs[k]!)), sc3(vs[k + 1]!, t / norm(vs[k + 1]!)));
    pts.push(v3c(sc3(d, r / (norm(d) || 1))));
  }
  return [{ k: 'path3', pts: pts.slice(0, -1), role, width: 3 }, A3(pts[pts.length - 3]!, pts[pts.length - 1]!, role, undefined, 3)];
};
const SC_X = 3.3;
P.push(defineProbe<SCI, number>({
  id: 'lie.so3-volume/swap-choice', concept: 'lie.so3-volume', pattern: 'pick-picture', prompt: 'Pick the value of the new Ω.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ w: [0, 1, 2].map(() => [r.int(-1, 2), r.int(-1, 2), r.int(0, 2)] as V3), op: r.pick(['swap12', 'swap23', 'cycle', 'repeat', 'double', 'neg'] as SC[]), ord: r.shuffle([0, 1, 2, 3]) }), (i) => {
    const d = scV(i), [u, v, w] = scNew(i), s = add3(add3(i.w[0]!, i.w[1]!), i.w[2]!), s2 = add3(add3(u, v), w);
    return d >= 2 && d <= 6 && i.w.every((x) => norm(x) >= 1) && [s, s2].every((q) => q.every((x) => Math.abs(x) <= 3) && q[2] <= 3);
  }),
  scene: (i) => {
    const [a, b, c] = i.w as [V3, V3, V3];
    return scene3([
      ...boxEdges(a, b, c, 'fixed', 1.2),
      A3([0, 0, 0], a, 'accent', 'ω₁', 4), A3([0, 0, 0], b, 'given', 'ω₂', 4), A3([0, 0, 0], c, 'accent', 'ω₃', 4),
      T3(LEFT3(SC_X, 2.5), `Ω(ω₁, ω₂, ω₃) = ${n(scV(i))}`, 'given', 17),
      T3(LEFT3(SC_X, 2.0), `${SC_ARGS[i.op]} = ?`, 'accent', 17),
    ], { distance: 7, target: [0, 0, 0.9] });
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(n(SC_FS[k]! * scV(i)), 28)) }),
  truth: (i) => i.ord.indexOf(SC_FS.indexOf(SC_F[i.op])),
  reveal: (i) => { const [u, v, w] = scNew(i); return [...boxEdges(u, v, w, 'truth', 2.5), T3(LEFT3(SC_X, -0.9), `= ${n(SC_F[i.op] * scV(i))}`, 'truth', 22)]; },
  hints: (i) => {
    const [a, b, c] = i.w as [V3, V3, V3], [u, v, w] = scNew(i), turn = i.op === 'swap12' || i.op === 'swap23' || i.op === 'cycle';
    const moved = i.op === 'swap12' ? [a, b] : i.op === 'swap23' ? [b, c] : i.op === 'cycle' ? [a, b, c] : i.op === 'repeat' ? [b] : [a];
    return [
      moved.map((x) => ring3(x, 0.3)),
      turn ? [...curl3([a, b, c], 0.7, 'hint'), note3(LEFT3(SC_X, 1.5), 'old turn ω₁→ω₂→ω₃')]
        : i.op === 'repeat' ? [A3([0, 0, 0], a, 'hint', 'slot 2', 3), note3(LEFT3(SC_X, 1.5), 'slot 2 gets ω₁')]
        : [A3([0, 0, 0], u, 'hint', i.op === 'double' ? '2ω₁' : '−ω₁', 3), note3(LEFT3(SC_X, 1.5), i.op === 'double' ? 'ω₁ doubled' : 'ω₁ reversed')],
      turn ? [...curl3([u, v, w], 1.1, 'hint'), note3(LEFT3(SC_X, 1.0), 'new turn order')]
        : [...boxEdges(u, v, w, 'hint', 2), note3(LEFT3(SC_X, 1.0), 'the new box')],
      [note3(LEFT3(SC_X, 0.5), i.op === 'cycle' ? 'two swaps: × (−1)²' : i.op === 'repeat' ? 'a flat box' : i.op === 'double' ? 'linear per slot' : i.op === 'neg' ? 'linear: × (−1)' : 'one swap: × (−1)')],
    ];
  },
  misconceptions: [
    { test: (p, i) => (i.op === 'swap12' || i.op === 'swap23') && i.ord[p] === 0, hint: () => [note3(LEFT3(SC_X, 0.0), 'a swap flips the sign')] },
    { test: (p, i) => i.op === 'cycle' && i.ord[p] === 1, hint: () => [note3(LEFT3(SC_X, 0.0), 'a cycle is two swaps')] },
    { test: (p, i) => i.op === 'repeat' && i.ord[p] !== 2, hint: () => [note3(LEFT3(SC_X, 0.0), 'equal edges: flat box')] },
    { test: (p, i) => i.op === 'neg' && i.ord[p] === 0, hint: () => [note3(LEFT3(SC_X, 0.0), 'one edge reversed')] },
  ],
}));

// The whole of SO(3) has finite volume. In Euler angles (turn α about z, β about y, γ about z) the bi-invariant
// volume has density sin β (the triple-product normalisation): a block α ≤ a, β ≤ b, γ ≤ c has volume a·c·(1 − cos b),
// and the whole group (a = c = 2π, b = π) has 2π · 2 · 2π = 8π².
interface EB { a: number; c: number; b: number }  // a, c in units of π; b in degrees
const EB_BS = [60, 90, 120, 180];
const ebW = (b: number) => 1 - Math.cos(b * DEG);             // ∫₀^b sin β dβ
const ebT = (i: EB) => cl(i.a * i.c * ebW(i.b));             // volume in units of π²
const ebPi = (x: number) => (x === 1 ? 'π' : x === 0.5 ? 'π/2' : `${n(x)}π`);
const ebDeg = (b: number) => (b === 180 ? 'π' : b === 90 ? 'π/2' : b === 60 ? 'π/3' : '2π/3');
const EB_O: V2 = [-4.4, -2.0], EB_SX = 1.2, EB_SY = 1.6;     // β plot: x = β (rad), y = sin β
const ebP = (beta: number, y: number): V2 => c2([EB_O[0] + EB_SX * beta, EB_O[1] + EB_SY * y]);
P.push(defineProbe<EB, number>({
  id: 'lie.so3-volume/euler-box', concept: 'lie.so3-volume', pattern: 'set-value', prompt: 'Set the volume of this block of rotations.', difficulty: 3,
  generate: (r) => tryGen(r, () => (r() < 0.12 ? { a: 2, c: 2, b: 180 } : { a: r.pick([1, 2]), c: r.pick([1, 2]), b: r.pick(EB_BS) }), (i) => ebT(i) <= 8),
  scene: (i) => {
    const B = i.b * DEG, sh: V2[] = [ebP(0, 0), ...xs(0, B, 25).map((t) => ebP(t, Math.sin(t))), ebP(B, 0)];
    return scene2([-5, -3, 5, 3],
      seg(ebP(0, 0), ebP(PI + 0.15, 0), 'fixed', 1.5), seg(ebP(0, 0), ebP(0, 1.25), 'fixed', 1.5),
      poly(sh, 'accent', 1.5, false, true, true),
      { k: 'param', f: (t) => ebP(t, Math.sin(t)), from: 0, to: PI, role: 'given', width: 2.5 },
      txt(ebP(PI / 2, 1.15), 'sin β', 15), txt(ebP(0, -0.2), '0', 13, 'fixed'), txt(ebP(PI, -0.2), 'π', 13, 'fixed'), txt(ebP(PI + 0.35, 0), 'β', 15, 'fixed'),
      txt([-2.5, 2.3], 'density: sin β', 16),
      txt([2.8, 2.3], `α: 0 → ${ebPi(i.a)}`, 18, 'accent'),
      txt([2.8, 1.6], `β: 0 → ${ebDeg(i.b)}`, 18, 'accent'),
      txt([2.8, 0.9], `γ: 0 → ${ebPi(i.c)}`, 18, 'accent'),
      txt([2.8, -0.1], 'V = ? · π²', 20, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 0, display: 'slider' }),
  truth: ebT,
  // live: a rectangle on [0, b] whose area is the β-weight the slider implies (it matches the shaded area at the answer)
  live: (i, p) => { const B = i.b * DEG, h = Math.min(1.4, p / (i.a * i.c) / B); return [rect(ebP(0, 0)[0], ebP(0, 0)[1], ebP(B, 0)[0], ebP(0, h)[1], 'pred', false, 2)]; },
  reveal: (i) => [
    truthText([2.8, -0.9], `V = ${n(ebT(i))}π²`, 22),
    truthText(ebP(i.b * DEG / 2, 0.3), `${n(ebW(i.b))}`, 16),
    ...(ebT(i) === 8 ? [txt([2.8, -1.6], 'all of SO(3)', 15, 'truth'), txt([2.8, -2.2], 'book misprints 8π³', 13, 'fixed')] : []),
  ],
  hints: (i) => [
    [box([-2.5, 2.3], 3.0, 0.6)],
    [note([2.8, -1.6], 'α, γ: plain lengths', 15)],
    [note([2.8, -2.2], `shaded = 1 − cos(${ebDeg(i.b)})`, 15)],
    [note([2.8, -2.8], `${ebPi(i.a)} · ${ebPi(i.c)} · ${n(ebW(i.b))}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => i.b < 180 && near(p, i.a * i.c * 2) && !near(p, ebT(i)), hint: (i) => [note([-2.5, 1.6], `β stops at ${ebDeg(i.b)}`, 15)] },
    { test: (p, i) => (near(p, i.a * ebW(i.b)) || near(p, i.c * ebW(i.b))) && !near(p, ebT(i)), hint: () => [note([-2.5, 1.6], 'α and γ both count', 15)] },
    { test: (p, i) => near(p, cl((i.a * i.c * i.b) / 180)) && !near(p, ebT(i)), hint: () => [note([-2.5, 1.6], 'weight each β by sin β', 15)] },
  ],
}));

// ═════════════ lie.se3-volume-scale ═════════════
// vol SE(3) = vol R³ × vol SO(3): only the R³ part carries a length unit, so a new unit scales by its cube.
type UC = readonly [string, string, number];
const UCS: UC[] = [['m', 'cm', 2], ['m', 'mm', 3], ['m', 'dm', 1], ['cm', 'm', -2], ['mm', 'm', -3], ['dm', 'cm', 1], ['cm', 'mm', 1]];
const cube2 = (c: V2, s: number, role: Role = 'accent'): El2[] => {
  const d: V2 = [0.45 * s, 0.35 * s], f = rectP(c[0] - s / 2, c[1] - s / 2, c[0] + s / 2, c[1] + s / 2) as V2[];
  const bk = f.map((p) => c2(add2(p, d)));
  return [poly(bk, role, 1.2, true, true), ...[0, 1, 2, 3].map((k) => seg(f[k]!, bk[k]!, role, 1.2)), poly(f, role, 2, false, true, true)];
};
interface UP3 { uc: number; v: number }
P.push(defineProbe<UP3, number>({
  id: 'lie.se3-volume-scale/power', concept: 'lie.se3-volume-scale', pattern: 'set-value', prompt: 'New length unit: set the power of 10.', difficulty: 2,
  generate: (r) => ({ uc: r.int(0, UCS.length - 1), v: r.pick([2, 3, 5, 8]) }),
  scene: ({ uc, v }) => {
    const [u0, u1, e] = UCS[uc]!;
    return scene2([-5, -3, 5, 3],
      ...cube2([-3.0, -0.4], 2.0),
      txt([-2.7, -2.1], 'workspace', 14, 'fixed'),
      txt([2.2, 2.1], `1 ${u0} = 10^{${n(e)}} ${u1}`, 17, 'fixed'),
      txt([2.2, 1.0], `V = ${v} ${u0}³ · vol SO(3)`, 20),
      arr([2.2, 0.5], [2.2, -0.2], 'fixed', undefined, 2),
      txt([2.2, -0.8], `in ${u1}: V × 10^{?}`, 22, 'accent'));
  },
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, start: 0, display: 'slider' }),
  truth: ({ uc }) => 3 * UCS[uc]![2],
  reveal: ({ uc }) => [truthText([2.2, -1.8], `× 10^{${n(3 * UCS[uc]![2])}}`, 22)],
  hints: ({ uc }) => [
    [box([2.2, 1.0], 4.6, 0.7)],
    [note([2.2, -1.8], 'only lengths rescale', 15)],
    [note([2.2, -2.4], 'SO(3) part: unitless', 15)],
    [note([-3.0, 2.2], `three lengths × 10^{${n(UCS[uc]![2])}}`, 16), ...xs(-4.0, -2.0, 11).map((x) => seg([x, -1.55], [x, -1.25], 'hint', 1.5)),
      note([-3.0, -2.6], `edge × 10^{${n(UCS[uc]![2])}}`, 14)],
  ],
  misconceptions: [
    { test: (p, { uc }) => p === UCS[uc]![2], hint: () => [note([-3.0, 1.5], 'volume: length cubed', 15)] },
    { test: (p, { uc }) => p === -3 * UCS[uc]![2], hint: ({ uc }) => [note([-3.0, 1.5], UCS[uc]![2] > 0 ? 'smaller unit, bigger number' : 'bigger unit, smaller number', 15)] },
    { test: (p, { uc }) => p === 2 * UCS[uc]![2], hint: () => [note([-3.0, 1.5], 'cube, not square', 15)] },
  ],
}));

// Two work volumes in different units: convert first, then compare.
const WL_OPTS = ['A larger', 'B larger', 'same'];
interface WL { a: number; f: number; u: 'cm' | 'dm'; ord: number[] }
const wlB = ({ a, f, u }: WL) => Math.round(a * f * (u === 'cm' ? 1e6 : 1e3));
const spaced = (x: number) => String(x).replace(/\B(?=(\d{3})+(?!\d))/g, ' ');
const wlT = ({ f }: WL) => (f > 1 ? 1 : f < 1 ? 0 : 2);
P.push(defineProbe<WL, number>({
  id: 'lie.se3-volume-scale/which-larger', concept: 'lie.se3-volume-scale', pattern: 'pick-picture', prompt: 'Which arm has the larger work volume?', difficulty: 2,
  generate: (r) => {
    const t = r.int(0, 2);
    return { a: r.pick([0.2, 0.5, 2, 3]), f: t === 0 ? r.pick([0.2, 0.5]) : t === 1 ? r.pick([2, 4]) : 1, u: r.pick(['cm', 'dm'] as const), ord: r.shuffle([0, 1, 2]) };
  },
  scene: (i) => scene2([-5, -3, 5, 3],
    ...cube2([-2.8, 0.5], 1.6, 'given'), txt([-2.6, -1.0], 'arm A', 16),
    txt([-2.6, -1.9], `V_A = ${n(i.a)} m³ · vol SO(3)`, 17),
    ...cube2([2.4, 0.5], 1.6, 'accent'), txt([2.6, -1.0], 'arm B', 16, 'accent'),
    txt([2.6, -1.9], `V_B = ${spaced(wlB(i))} ${i.u}³ · vol SO(3)`, 17, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(WL_OPTS[k]!, 22)) }),
  truth: (i) => i.ord.indexOf(wlT(i)),
  reveal: (i) => [truthText([0, 2.75], `V_B = ${n(i.a * i.f)} m³ · vol SO(3)`, 18), ...cube2([2.4, 0.5], cl(1.6 * Math.cbrt(i.f)), 'truth')],
  hints: (i) => [
    [box([2.6, -1.9], 4.6, 0.6)],
    [note([0, 2.5], 'same units first', 15)],
    [note([0, 1.9], 'vol SO(3) cancels', 15)],
    [note([0, -2.6], i.u === 'cm' ? '1 m³ = 10^{6} cm³' : '1 m³ = 10^{3} dm³', 16)],
  ],
  misconceptions: [
    { test: (p, i) => i.ord[p] === 1 && wlT(i) !== 1, hint: () => [note([0, 1.3], 'convert before comparing', 15)] },
    { test: (p, i) => i.ord[p] !== 2 && wlT(i) === 2, hint: () => [note([0, 1.3], 'check the cube factor', 15)] },
  ],
}));

// ═════════════ lie.det-j-well-posed ═════════════
// J_B = Ad_h J_A and det Ad_h = 1: |det J| = σ₁σ₂σ₃ is the same for every tool frame, σ_min is not.
interface NDJ { q: number[]; off: V2; L: number[] }
const ndS = (i: NDJ) => ({ A: sw3R(i.q, [0, 0], i.L), B: sw3R(i.q, i.off, i.L) });
/** The σ's of J_A exactly as shown (2 decimals); the truth is the product of these shown numbers. */
const ndShown = (i: NDJ) => ndS(i).A.S.map((s) => Number(s.toFixed(2)));
const ndT = (i: NDJ) => { const R = ndShown(i); return cl(Math.round(R[0]! * R[1]! * R[2]! * 10) / 10); };
const ND_SH: V2 = [-3.6, -2.3];
P.push(defineProbe<NDJ, number>({
  id: 'lie.det-j-well-posed/new-det', concept: 'lie.det-j-well-posed', pattern: 'set-value', prompt: 'Tool frame moved to B: set |det J_B|.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    q: [30 * DEG, r.pick([35, 45, 55, 65, 75, 85, 95, 105, 115, 125, 135, 145]) * DEG, r.sign() * r.pick([20, 40, 60, 80]) * DEG],
    off: [r.int(5, 14) / 10, r.int(-8, 8) / 10] as V2, L: [r.pick([1.0, 1.2, 1.4, 1.6]), r.pick([0.8, 1.0, 1.2]), 0.7],
  }), (i) => {
    const { A, B } = ndS(i), R = ndShown(i), pr = R[0]! * R[1]! * R[2]!, t = ndT(i);
    const pts = [...A.pts, B.tool].map((p) => add2(p, ND_SH));
    return R[2]! >= 0.2 && Math.abs(B.S[2]! - A.S[2]!) > 0.1 && Math.abs(B.S[2]! - t) >= 0.15 && Math.abs(A.S[2]! - t) >= 0.15 && pr >= 0.3 && pr <= 1.9
      && pts.every((p) => p[0] > -4.8 && p[0] < 0.4 && p[1] > -2.8 && p[1] < 2.8);
  }),
  scene: (i) => {
    const { A, B } = ndS(i), P2 = (p: V2) => c2(add2(p, ND_SH));
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts: A.pts.map(P2), role: 'given', width: 10 },
      seg(P2(A.pts[3]!), P2(B.tool), 'fixed', 2, true),
      fr({ t: A.a, x: P2(A.tool)[0], y: P2(A.tool)[1] }, 'given', 'A', 0.5), fr({ t: A.a, x: P2(B.tool)[0], y: P2(B.tool)[1] }, 'accent', 'B', 0.5),
      txt([2.6, 2.3], `σ(J_A): ${ndShown(i).map((s) => n(s, 2)).join(', ')}`, 18),
      txt([2.6, 1.4], `σ_min(J_B) = ${n(B.S[2]!, 2)}`, 18, 'fixed'),
      txt([2.6, 0.3], '|det J_B| = ?', 22, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.1, start: 0, display: 'slider' }),
  truth: ndT,
  tolerance: 0.11,
  reveal: (i) => [truthText([2.6, -0.6], `|det J_B| = ${n(ndT(i), 1)}`, 20)],
  hints: () => [
    [box([2.6, 2.3], 4.8, 0.7)],
    [note([2.6, -1.4], 'J_B = Ad_h J_A', 16)],
    [note([2.6, -2.0], 'det Ad_h = 1', 16)],
    [note([2.6, -2.6], '|det J| = σ₁σ₂σ₃', 16)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - ndS(i).B.S[2]!) < 0.06, hint: () => [note([2.6, 2.85], 'σ_min depends on the frame', 15)] },
    { test: (p, i) => Math.abs(p - ndS(i).A.S[2]!) < 0.06, hint: () => [note([2.6, 2.85], 'use all three σ’s', 15)] },
  ],
}));

// Which manipulability measures are frame-free.
const WP_POOL: [string, boolean][] = [['|det J|', true], ['σ₁σ₂σ₃', true], ['det JᵀJ', true], ['σ_min', false], ['σ_max / σ_min', false], ['σ_max', false], ['trace JᵀJ', false]];
const WP_Q = [35 * DEG, 70 * DEG, -40 * DEG], WP_OFF: V2 = [1.0, 0.6];
/** The value of pool measure k from singular values S (descending). */
const wpVal = (k: number, S: readonly number[]) => {
  const [s1, s2, s3] = [S[0]!, S[1]!, S[2]!];
  return [s1 * s2 * s3, s1 * s2 * s3, (s1 * s2 * s3) ** 2, s3, s1 / s3, s1, s1 * s1 + s2 * s2 + s3 * s3][k]!;
};
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'lie.det-j-well-posed/well-posed', concept: 'lie.det-j-well-posed', pattern: 'pick-picture', prompt: 'Pick every measure that ignores the tool frame.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle([0, 1, 2, 3, 4, 5, 6]).slice(0, 4) }), ({ ks }) => { const g = ks.filter((k) => WP_POOL[k]![1]).length; return g >= 1 && g <= 3; }),
  scene: () => {
    const A = sw3R(WP_Q, [0, 0]), B = sw3R(WP_Q, WP_OFF), sh: V2 = [-3.4, -2.2], P2 = (p: V2) => c2(add2(p, sh));
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts: A.pts.map(P2), role: 'given', width: 10 },
      seg(P2(A.pts[3]!), P2(B.tool), 'fixed', 2, true),
      fr({ t: A.a, x: P2(A.tool)[0], y: P2(A.tool)[1] }, 'given', 'A', 0.5), fr({ t: A.a, x: P2(B.tool)[0], y: P2(B.tool)[1] }, 'accent', 'B', 0.5),
      txt([2.6, 1.6], 'J_B = Ad_h J_A', 20),
      txt([2.6, 0.5], 'same for A and B?', 17, 'accent'));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => textCard(WP_POOL[k]![0], 22)) }),
  truth: ({ ks }) => ks.map((k, j) => (WP_POOL[k]![1] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => {
    const A = sw3R(WP_Q, [0, 0]).S, B = sw3R(WP_Q, WP_OFF).S;
    return [truthText([2.6, -0.6], pickMarks(ks.map((k) => WP_POOL[k]![1])), 18),
      ...ks.map((k, j) => {
        const a = wpVal(k, A), b = wpVal(k, B), same = Math.abs(a - b) < 0.005;
        return txt([0.2, 2.6 - 0.45 * j], `${letter(j)}: ${n(a)} ${same ? '=' : '→'} ${n(b)}`, 13, same ? 'truth' : 'fixed');
      })];
  },
  hints: () => [
    [box([2.6, 1.6], 3.6, 0.8)],
    [note([2.6, -1.2], 'det Ad_h = 1', 16)],
    [note([2.6, -1.8], 'det multiplies', 15)],
    [note([2.6, -2.4], 'single σ’s shift', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => [3, 4, 5].includes(ks[j]!)), hint: () => [note([0, 2.5], 'singular values shift', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 6), hint: () => [note([0, 2.5], 'a trace is no det', 15)] },
  ],
}));

// ═════════════ lie.manipulator-length ═════════════
// Top view: axes 1 and 3 point up (dots), axis 2 lies flat (a line). Links run level at axis 2's height,
// so L_M = min over X on axis 2 of |AX| + |XB| — the mirror trick.
interface ML { A: V2; B: V2; phi: number; c: V2 }
const mlU = (i: ML) => u2(i.phi * DEG);
const mlT = (i: ML, p: V2) => dot2(sub2(p, i.c), mlU(i));
const mlAt = (i: ML, t: number): V2 => c2(add2(i.c, mul2(mlU(i), t)));
const mlMir = (i: ML, p: V2): V2 => { const q = mlAt(i, mlT(i, p)); return c2(sub2(mul2(q, 2), p)); };
const mlBest = (i: ML) => {
  const Bm = mlMir(i, i.B), d = sub2(Bm, i.A), nrm = perp(mlU(i));
  const s = dot2(sub2(i.c, i.A), nrm) / dot2(d, nrm);
  return { X: c2(add2(i.A, mul2(d, s))), L: len2(sub2(Bm, i.A)), Bm };
};
const mlLen = (i: ML, X: V2) => dist2(i.A, X) + dist2(X, i.B);
const mlStart = (i: ML): V2 => { const t = mlT(i, mlBest(i).X); return mlAt(i, t > 0 ? -3.6 : 3.6); };
P.push(defineProbe<ML, V2>({
  id: 'lie.manipulator-length/set-LM', concept: 'lie.manipulator-length', pattern: 'place-point', prompt: 'Slide X along axis 2: shortest chain.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const phi = r.pick([0, 8, -8, 12]), c: V2 = [0, -1.2], up = perp(u2(phi * DEG));
    const A = c2(add2(add2(c, mul2(u2(phi * DEG), -r.pick([2.4, 3.0, 3.4]))), mul2(up, r.pick([1.4, 2.0, 2.6]))));
    const B = c2(add2(add2(c, mul2(u2(phi * DEG), r.pick([1.6, 2.4, 3.2]))), mul2(up, r.pick([0.6, 0.9, 1.2]))));
    return { A, B, phi, c };
  }, (i) => {
    const { X } = mlBest(i), tA = mlT(i, i.A), tB = mlT(i, i.B), tX = mlT(i, X);
    const Bm = mlBest(i).Bm;
    return [i.A, i.B].every((p) => Math.abs(p[0]) < 4.4 && p[1] < 2.0) && Math.abs(Bm[0]) < 4.6 && Bm[1] > -2.8 && Math.abs(tX - tA) > 0.6 && Math.abs(tX - tB) > 0.6 && Math.abs(tX) < 3;
  }),
  scene: (i) => scene2([-5, -3, 5, 3],
    seg(mlAt(i, -6), mlAt(i, 6), 'given', 3), txt(c2(add2(mlAt(i, -3.9), mul2(perp(mlU(i)), -0.4))), 'axis 2', 15),
    circ(i.A, 0.22, 'given', 2), pt(i.A, 'given', undefined, 5), txt(c2(add2(i.A, [0, 0.5])), 'axis 1 (up)', 15),
    circ(i.B, 0.22, 'given', 2), pt(i.B, 'given', undefined, 5), txt(c2(add2(i.B, [0, 0.5])), 'axis 3 (up)', 15),
    txt([3.6, 2.6], 'top view', 15, 'fixed'), txt([-3.2, 2.7], 'L = |AX| + |XB|', 16, 'fixed')),
  widget: (i) => ({ k: 'point', start: mlStart(i), snap: 0.05 }),
  truth: (i) => mlBest(i).X,
  judge: (p, i) => { const e = Math.abs(mlT(i, p) - mlT(i, mlBest(i).X)); return { ok: e <= 0.3, err: e }; },
  live: (i, p) => { const X = mlAt(i, mlT(i, p)); return [poly([i.A, X, i.B], 'pred', 2.5), pt(X, 'pred', 'X', 6), txt([-3.2, 2.1], `L = ${n(mlLen(i, X))}`, 17, 'pred')]; },
  reveal: (i) => { const { X, L, Bm } = mlBest(i); return [poly([i.A, X, i.B], 'truth', 3), seg(X, Bm, 'truth', 1.5, true), pt(Bm, 'truth', 'B′', 5), truthPoint(X, 'X'), truthText([0.6, 2.7], `L_M = |AB′| = ${n(L)}`, 18)]; },
  hints: (i) => {
    const { Bm } = mlBest(i);
    return [
      [seg(mlAt(i, -4.6), mlAt(i, 4.6), 'hint', 5)],
      [note([0.6, 2.1], 'path A → axis 2 → B', 15)],
      [note([0.6, 1.5], 'mirror B in axis 2', 15)],
      [mark(Bm, 'B′'), seg(i.B, Bm, 'hint', 1.5, true), seg(i.A, Bm, 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(mlT(i, p) - mlT(i, i.A)) < 0.3, hint: () => [note([3.4, -2.6], 'both links count', 15)] },
    { test: (p, i) => Math.abs(mlT(i, p) - mlT(i, i.B)) < 0.3, hint: () => [note([3.4, -2.6], 'both links count', 15)] },
  ],
}));

// A new home pose leaves L_M alone: the gaps between parallel joint axes do not move.
interface HP { l1: number; l2: number; l3: number; qB: number[]; ord: number[] }
const hpPts = (base: V2, q: readonly number[], L: readonly number[]) => {
  const pts: V2[] = [base]; let a = 0;
  q.forEach((t, k) => { a += t; pts.push(c2(add2(pts[k]!, mul2(u2(a), L[k]!)))); });
  return pts;
};
const HP_A: V2 = [-4.3, -1.6], HP_B: V2 = [0.9, -2.2];
const hpD = (i: HP) => Number(dist2(hpPts(HP_B, i.qB, [i.l1, i.l2, i.l3])[2]!, HP_B).toFixed(1));
const hpVals = (i: HP) => [i.l1 + i.l2, hpD(i), i.l1 + i.l2 + i.l3, Math.abs(i.l1 - i.l2)];
P.push(defineProbe<HP, number>({
  id: 'lie.manipulator-length/home-pose', concept: 'lie.manipulator-length', pattern: 'pick-picture', prompt: 'New home pose B: pick its L_M.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ l1: r.pick([1.5, 1.8, 2]), l2: r.pick([1.2, 1.5]), l3: r.pick([0.5, 0.6]), qB: [r.pick([60, 75, 90]) * DEG, r.pick([-110, -95, 100]) * DEG, r.pick([-30, 40]) * DEG], ord: r.shuffle([0, 1, 2, 3]) }), (i) => {
    const pts = hpPts(HP_B, i.qB, [i.l1, i.l2, i.l3]), v = hpVals(i);
    return pts.every((p) => p[0] > -0.6 && p[0] < 4.8 && p[1] > -2.8 && p[1] < 1.6) && v.every((x, k) => v.every((y, j) => j === k || Math.abs(x - y) > 0.25));
  }),
  scene: (i) => {
    const L = [i.l1, i.l2, i.l3], pa = hpPts(HP_A, [0, 0, 0], L), pb = hpPts(HP_B, i.qB, L);
    return scene2([-5, -3, 5, 3],
      seg([-0.3, -2.9], [-0.3, 2.9], 'fixed', 1, true),
      { k: 'arm', pts: pa, role: 'given', width: 9 },
      txt([-2.6, 0.2], 'home A', 16),
      txt(c2(add2(mul2(add2(pa[0]!, pa[1]!), 0.5), [0, -0.45])), `l₁ = ${n(i.l1)}`, 14, 'fixed'),
      txt(c2(add2(mul2(add2(pa[1]!, pa[2]!), 0.5), [0, -0.45])), `l₂ = ${n(i.l2)}`, 14, 'fixed'),
      txt(c2(add2(mul2(add2(pa[2]!, pa[3]!), 0.5), [0.2, -0.45])), `l₃ = ${n(i.l3)}`, 14, 'fixed'),
      ...pa.slice(0, 3).map((q, k) => txt(c2(add2(q, [0, 0.45])), `${k + 1}`, 13, 'fixed')),
      { k: 'arm', pts: pb, role: 'accent', width: 9 },
      seg(pb[0]!, pb[2]!, 'fixed', 1.5, true), txt(c2(add2(mul2(add2(pb[0]!, pb[2]!), 0.5), [0.55, -0.2])), `d = ${n(hpD(i))}`, 14, 'fixed'),
      txt([2.6, 2.4], 'home B', 16, 'accent'),
      txt([-2.6, 1.6], 'axes ⊥ page', 14, 'fixed'), txt([-2.6, 2.3], 'tool: no joint', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(`L_M = ${n(hpVals(i)[k]!)}`, 22)) }),
  truth: (i) => i.ord.indexOf(0),
  reveal: (i) => [truthText([2.6, 1.8], `L_M = ${n(i.l1)} + ${n(i.l2)}`, 18), truthText([2.6, 1.2], 'same for A, B', 15)],
  hints: (i) => {
    const pb = hpPts(HP_B, i.qB, [i.l1, i.l2, i.l3]);
    return [
      [ring(pb[1]!, 0.4)],
      [note([2.6, 1.8], 'L_M joins the axes', 15)],
      [note([2.6, 1.2], 'axis gaps fixed', 15)],
      [seg(pb[0]!, pb[1]!, 'hint', 4), seg(pb[1]!, pb[2]!, 'hint', 4), note([2.6, 0.6], 'gaps = l₁, l₂', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ord[p] === 1, hint: () => [note([-2.6, -2.6], 'reach is not L_M', 15)] },
    { test: (p, i) => i.ord[p] === 2, hint: () => [note([-2.6, -2.6], 'the tool adds no axis', 15)] },
    { test: (p, i) => i.ord[p] === 3, hint: () => [note([-2.6, -2.6], 'gaps add up', 15)] },
  ],
}));

// ═════════════ lie.work-volume ═════════════
// V_M ≤ (4/3)π L_M³ · vol SO(3): L_M enters cubed (the SO(3) factor has no length in it).
const SF_K = [2, 3, 4, 0.5, 1.5];
const sfPow = (k: number) => [k, k ** 2, k ** 3, k ** 6];
const sfTxt = (k: number, x: number) => (k === 0.5 ? `1/${Math.round(1 / x)}` : n(x, 3));
/** a ball drawn as a disc with a dashed equator */
const ball2 = (c: V2, r: number, role: Role, fill: boolean): El2[] => [circ(c, r, role, 2, !fill, fill), ell(c, r, 0.3 * r, 0, role, 1.2, true)];
/** a cube in oblique view, each visible face cut into m × m squares */
function cubeGrid(o: V2, side: number, m: number, role: Role): El2[] {
  const d: V2 = [0.45 * side, 0.35 * side], out: El2[] = [];
  const P0 = o, P1 = add2(o, [side, 0]), P3 = add2(o, [0, side]), P2 = add2(o, [side, side]);
  out.push(poly([P0, P1, P2, P3], role, 2, false, true), poly([P3, P2, add2(P2, d), add2(P3, d)], role, 2, false, true), poly([P1, add2(P1, d), add2(P2, d), P2], role, 2, false, true));
  for (let k = 1; k < m; k++) {
    const t = (k * side) / m, f = k / m;
    out.push(seg(add2(o, [t, 0]), add2(o, [t, side]), role, 1), seg(add2(o, [0, t]), add2(o, [side, t]), role, 1),
      seg(add2(P3, [t, 0]), add2(add2(P3, [t, 0]), d), role, 1), seg(add2(P3, mul2(d, f)), add2(P2, mul2(d, f)), role, 1),
      seg(add2(P1, [0, t]), add2(add2(P1, [0, t]), d), role, 1), seg(add2(P1, mul2(d, f)), add2(P2, mul2(d, f)), role, 1));
  }
  return out;
}
interface SF { k: number; ord: number[] }
P.push(defineProbe<SF, number>({
  id: 'lie.work-volume/scale-factor', concept: 'lie.work-volume', pattern: 'pick-picture', prompt: 'Scale L_M: pick the bound’s factor.', difficulty: 2,
  promptFor: ({ k }) => (k === 0.5 ? 'Halve L_M: pick the bound’s factor.' : `L_M times ${n(k)}: pick the bound’s factor.`),
  generate: (r) => ({ k: r.pick(SF_K), ord: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ k }) => {
    const R = 2.3 / Math.max(1, k), C: V2 = [-2.6, -0.2];
    return scene2([-5, -3, 5, 3],
      ...ball2(C, R, 'given', true), ...ball2(C, k * R, 'accent', false),
      seg(C, c2(add2(C, [R, 0])), 'given', 2), txt(c2(add2(C, [0.78 * R, 0.3])), 'L_M', 14),
      seg(C, c2(add2(C, mul2(u2(-60 * DEG), k * R))), 'accent', 2, true), txt(c2(add2(C, mul2(u2(-60 * DEG), k * R + 0.4))), `${n(k)} L_M`, 14, 'accent'),
      txt([2.7, 2.2], 'V_M ≤ (4/3)π L_{M}³ · vol SO(3)', 16),
      txt([2.7, 1.0], `L_M → ${n(k)} L_M`, 20, 'accent'),
      txt([2.7, 0.0], 'bound × ?', 22, 'accent'));
  },
  widget: ({ k, ord }) => ({ k: 'choice', options: ord.map((j) => textCard(`× ${sfTxt(k, sfPow(k)[j]!)}`, 26)) }),
  truth: ({ ord }) => ord.indexOf(2),
  reveal: ({ k }) => [truthText([3.5, -1.0], `(${n(k)})³ = ${sfTxt(k, k ** 3)}`, 22)],
  hints: ({ k }) => {
    const m = k === 0.5 ? 2 : k, sub = Number.isInteger(m) && m <= 4, side = 1.2, o: V2 = [3.1, -2.9];
    return [
      [box([2.7, 2.2], 4.8, 0.7)],
      [note([1.2, -1.7], 'only L_M changes', 15)],
      [note([1.2, -2.4], 'SO(3) part fixed', 15)],
      [note([1.2, -1.0], `${n(k)} · ${n(k)} · ${n(k)}`, 16), ...(sub ? [...cubeGrid(o, side, m, 'hint'), ...(k === 0.5 ? [rect(o[0], o[1], o[0] + side / 2, o[1] + side / 2, 'hint', true, 1)] : [])] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 0, hint: () => [note([-2.6, 2.6], 'volume: length cubed', 15)] },
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note([-2.6, 2.6], 'cube, not square', 15)] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note([-2.6, 2.6], 'vol SO(3) does not scale', 15)] },
  ],
}));

// What the bound can depend on: L_M and the unit, never the base/tool frames or the home pose.
const DO_POOL: [string, boolean][] = [['base frame', false], ['tool frame', false], ['home pose', false], ['length unit', true], ['L_M', true]];
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'lie.work-volume/depends-on', concept: 'lie.work-volume', pattern: 'pick-picture', prompt: 'Pick what the work-volume bound depends on.', difficulty: 3,
  generate: (r) => ({ ks: r.shuffle([0, 1, 2, 3, 4]).slice(0, 4) }),
  scene: () => {
    const pts = hpPts([-3.8, -2.2], [70 * DEG, -60 * DEG, -40 * DEG], [1.6, 1.4, 0.5]);
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts, role: 'given', width: 9 },
      fr(pose(0, -4.5, -2.6), 'fixed', 'base', 0.6),
      fr({ t: -30 * DEG, x: pts[3]![0], y: pts[3]![1] }, 'accent', 'tool', 0.5),
      txt([2.2, 1.6], 'V_M ≤ (4/3)π L_{M}³ · vol SO(3)', 17),
      txt([2.2, 0.4], 'what changes it?', 17, 'accent'));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => textCard(DO_POOL[k]![0], 22)) }),
  truth: ({ ks }) => ks.map((k, j) => (DO_POOL[k]![1] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([2.2, -0.6], pickMarks(ks.map((k) => DO_POOL[k]![1])), 18)],
  hints: () => [
    [box([2.2, 1.6], 5.0, 0.7)],
    [note([2.2, -1.2], 'which symbols vary?', 15)],
    [note([2.2, -1.8], 'L_M: axes only', 15)],
    [note([2.2, -2.4], 'a unit rescales L_M', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 0 || ks[j] === 1), hint: () => [note([2.2, 2.5], 'bi-invariant: frames drop out', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 2), hint: () => [note([2.2, 2.5], 'L_M ignores home pose', 15)] },
  ],
}));

// A planar arm with links l₁, l₂ and a free wrist: the wrist reaches the annulus |l₁ − l₂| ≤ r ≤ l₁ + l₂ with every
// heading, so its planar work volume is the annulus area times 2π: π((l₁+l₂)² − (l₁−l₂)²) · 2π = 8π² l₁l₂.
interface PA { l1: number; l2: number }
const paT = ({ l1, l2 }: PA) => 8 * l1 * l2;
const PA_C: V2 = [-2.3, -0.1];
const paS = ({ l1, l2 }: PA) => 2.7 / (l1 + l2);                 // drawing scale (world units per length unit)
const ringPts = (c: V2, r: number, N = 64): V2[] => xs(0, 2 * PI, N + 1).slice(0, N).map((t) => c2(add2(c, mul2(u2(t), r))));
P.push(defineProbe<PA, number>({
  id: 'lie.work-volume/planar-area', concept: 'lie.work-volume', pattern: 'set-value', prompt: 'Set the work volume of this planar arm.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ l1: r.int(1, 3), l2: r.int(1, 3) }), (i) => i.l1 !== i.l2 || r() < 0.25),
  scene: (i) => {
    const k = paS(i), e = c2(add2(PA_C, mul2(u2(50 * DEG), i.l1 * k))), w = c2(add2(e, mul2(u2(-25 * DEG), i.l2 * k)));
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts: [PA_C, e, w], role: 'given', width: 9 },
      fr({ t: 20 * DEG, x: w[0], y: w[1] }, 'accent', undefined, 0.45), arcR(w, 0.45, 0, 2 * PI - 0.4, 'accent'),
      txt(c2(add2(mul2(add2(PA_C, e), 0.5), [-0.35, 0.25])), `l₁ = ${i.l1}`, 15), txt(c2(add2(mul2(add2(e, w), 0.5), [-0.2, -0.45])), `l₂ = ${i.l2}`, 15),
      txt(c2(add2(w, [0.3, -0.75])), 'any heading', 14, 'accent'),
      txt([2.9, 2.2], 'V = area × headings', 16),
      txt([2.9, 1.3], 'V = ? · π²', 20, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 80, step: 1, start: 0, display: 'slider' }),
  truth: paT,
  reveal: (i) => {
    const k = paS(i), R = (i.l1 + i.l2) * k, r0 = Math.abs(i.l1 - i.l2) * k;
    return [{ k: 'polyline', pts: ringPts(PA_C, R), closed: true, fill: true, role: 'truth', width: 2, ...(r0 > 0 ? { holes: [ringPts(PA_C, r0)] } : {}) },
      truthText([2.9, 0.3], `V = ${paT(i)}π²`, 22)];
  },
  hints: (i) => {
    const k = paS(i), R = i.l1 + i.l2, r0 = Math.abs(i.l1 - i.l2);
    return [
      [circ(PA_C, R * k, 'hint', 2.5, true), note([2.9, -0.5], `reach: ${R}`, 15)],
      [r0 > 0 ? circ(PA_C, r0 * k, 'hint', 2.5, true) : mark(PA_C), note([2.9, -1.1], r0 > 0 ? `hole: ${r0}` : 'no hole', 15)],
      [note([2.9, -1.7], `area = π(${R}² − ${r0}²)`, 15)],
      [note([2.9, -2.4], `${R * R - r0 * r0}π × 2π`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.l1 !== i.l2 && p === 2 * (i.l1 + i.l2) ** 2, hint: () => [note([-2.3, 2.7], 'the hole is never reached', 15)] },
    { test: (p, i) => p === 4 * i.l1 * i.l2, hint: () => [note([-2.3, 2.7], 'times 2π of headings', 15)] },
  ],
}));

// Why the bound is a ball of radius L_M about c₁: joint 1 never moves c₁, and each joint keeps every later link's
// length, so the wrist point stays within l₁ + l₂ + l₃ = L_M of c₁ (equal when the chain is stretched straight).
interface RB { a: number; l2: number; l3: number; h: number; q: [number, number, number] }
const rbP = (i: RB, q: readonly number[]): V3[] => {
  const x: V3 = [Math.cos(q[0]!), Math.sin(q[0]!), 0], z: V3 = [0, 0, 1], c1: V3 = [0, 0, i.h];
  const c2p = add3(c1, sc3(x, i.a)), d2 = add3(sc3(x, Math.cos(q[1]!)), sc3(z, Math.sin(q[1]!))), c3 = add3(c2p, sc3(d2, i.l2));
  const d3 = add3(sc3(x, Math.cos(q[1]! + q[2]!)), sc3(z, Math.sin(q[1]! + q[2]!))), c4 = add3(c3, sc3(d3, i.l3));
  return [[0, 0, 0], c1, c2p, c3, c4].map((v) => v3c(v));
};
const rbL = (i: RB) => cl(i.a + i.l2 + i.l3);
const RB_N = 48;
/** sample wrist points: a low-discrepancy sweep of the three joints (k = 0 is the stretched chain) */
const rbSamples = (i: RB): V3[] => Array.from({ length: RB_N }, (_, k) => rbP(i, [2 * PI * ((k * 0.618034) % 1), 2 * PI * ((k * 0.754878) % 1), 2 * PI * ((k * 0.569840) % 1)])[4]!);
const rbD = (i: RB, v: V3) => Math.hypot(v[0], v[1], v[2] - i.h);
P.push(defineProbe<RB, number>({
  id: 'lie.work-volume/reach-ball', concept: 'lie.work-volume', pattern: 'set-value', prompt: 'Smallest sure ball about c₁: set radius.', difficulty: 3,
  generate: (r) => ({ a: r.int(3, 8) / 10, l2: r.int(6, 12) / 10, l3: r.int(4, 10) / 10, h: 0.8, q: [r.int(1, 5) * 15 * DEG, r.int(2, 4) * 15 * DEG, -r.int(4, 7) * 15 * DEG] }),
  scene: (i) => {
    const [b, c1, c2p, c3, c4] = rbP(i, i.q) as [V3, V3, V3, V3, V3], y: V3 = [-Math.sin(i.q[0]), Math.cos(i.q[0]), 0];
    return scene3([
      floor3(4),
      { k: 'axis3', point: b, dir: [0, 0, 1], length: 4, role: 'fixed', label: 'axis 1' },
      { k: 'axis3', point: c2p, dir: y, length: 1.6, role: 'fixed' }, { k: 'axis3', point: c3, dir: y, length: 1.6, role: 'fixed' },
      { k: 'arm3', joints: [b, c1, c2p, c3, c4], role: 'given', width: 6 },
      { k: 'point3', at: c1, role: 'accent', size: 0.09, label: 'c₁' }, { k: 'point3', at: c4, role: 'accent', size: 0.09, label: 'wrist' },
      T3(v3c(add3(sc3(add3(c1, c2p), 0.5), [0, 0, 0.25])), `l₁ = ${n(i.a)}`, 'given', 14),
      T3(v3c(add3(sc3(add3(c2p, c3), 0.5), [0, 0, 0.25])), `l₂ = ${n(i.l2)}`, 'given', 14),
      T3(v3c(add3(sc3(add3(c3, c4), 0.5), [0, 0, 0.25])), `l₃ = ${n(i.l3)}`, 'given', 14),
    ], { distance: 10, target: [0, 0, 0.9] });
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.1, start: 0, display: 'slider' }),
  truth: rbL,
  tolerance: 0.05,
  live: (i, p) => [
    { k: 'sphere3', c: [0, 0, i.h], r: Math.max(0.05, p), role: 'pred', opacity: 0.12 },
    ...rbSamples(i).map((v): El3 => ({ k: 'point3', at: v, role: rbD(i, v) > p + 1e-6 ? 'pred' : 'fixed', size: 0.05 })),
  ],
  reveal: (i) => [{ k: 'sphere3', c: [0, 0, i.h], r: rbL(i), role: 'truth', opacity: 0.15 }, { k: 'arm3', joints: rbP(i, [i.q[0], 0, 0]).slice(1), role: 'truth', width: 4 },
    T3([0, 0, i.h + rbL(i) + 0.4], `L_M = ${n(rbL(i))}`, 'truth', 20)],
  hints: (i) => [
    [ring3([0, 0, i.h], 0.25), note3([0, 0, -0.4], 'c₁ never moves')],
    [note3([0, 0, -0.8], 'links keep length')],
    [note3([0, 0, -1.2], 'stretch the chain')],
    [{ k: 'arm3', joints: rbP(i, [i.q[0], 0, 0]).slice(1), role: 'hint', width: 4 }, note3([0, 0, -1.6], `${n(i.a)} + ${n(i.l2)} + ${n(i.l3)}`)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - cl(rbD(i, rbP(i, i.q)[4]!))) < 0.06 && Math.abs(p - rbL(i)) > 0.05, hint: () => [note3([0, 0, 3.9], 'this pose only')] },
    { test: (p, i) => Math.abs(p - (i.l2 + i.l3)) < 0.05 && Math.abs(p - rbL(i)) > 0.05, hint: () => [note3([0, 0, 3.9], 'l₁ counts too')] },
  ],
}));

// ═════════════ lie.optimal-6r-design ═════════════
// Elbow arm with l₁ + l₂ = 3: the wrist reaches every distance from |l₁ − l₂| to 3 from the base.
interface RI { l1: number; q1: number; q2: number }
const RI_L = 3;
const riPts = ({ l1, q1, q2 }: RI): V2[] => { const e = c2(mul2(u2(q1 * DEG), l1)); return [[0, 0], e, c2(add2(e, mul2(u2((q1 + q2) * DEG), RI_L - l1)))]; };
const riArcs = (a: number, b: number, role: Role, dash = false): El2[] => [a, b].filter((r) => r > 0.05).map((r) => arcR([0, 0], r, 0, PI, role, dash));
P.push(defineProbe<RI, [number, number]>({
  id: 'lie.optimal-6r-design/reach-interval', concept: 'lie.optimal-6r-design', pattern: 'mark-interval', prompt: 'Mark the wrist’s distances from the base.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ l1: r.pick([0.75, 1, 1.25, 1.5, 1.75, 2, 2.25]), q1: r.pick([55, 70, 85, 110]), q2: r.pick([-70, -100, -130]) }),
    (i) => riPts(i).every((p) => p[1] > -0.01 && Math.abs(p[0]) < 3.3) && riPts(i)[2]![1] > 0.3),
  scene: (i) => {
    const pts = riPts(i);
    return scene2([-4.8, -0.9, 4.8, 3.6],
      { k: 'numberline', from: 0, to: RI_L, step: 0.5, role: 'fixed', labels: true },
      { k: 'arm', pts, role: 'given', width: 9 },
      txt(c2(add2(mul2(add2(pts[0]!, pts[1]!), 0.5), [-0.45, 0.1])), `l₁ = ${n(i.l1)}`, 14),
      txt(c2(add2(mul2(add2(pts[1]!, pts[2]!), 0.5), [0.4, 0.25])), `l₂ = ${n(RI_L - i.l1)}`, 14),
      txt(c2(add2(pts[2]!, [0.35, -0.3])), 'wrist', 13, 'fixed'),
      txt([-3.3, 3.0], 'distance from base', 15, 'fixed'),
      txt([-3.3, 2.4], 'wrist: any orientation', 14, 'fixed'));
  },
  widget: () => ({ k: 'interval', min: 0, max: RI_L, step: 0.25 }),
  truth: (i) => [Math.abs(2 * i.l1 - RI_L), RI_L],
  live: (_i, p) => riArcs(p[0], p[1], 'pred', true),
  reveal: (i) => [{ k: 'interval', a: Math.abs(2 * i.l1 - RI_L), b: RI_L, y: 0, role: 'truth' }, ...riArcs(Math.abs(2 * i.l1 - RI_L), RI_L, 'truth')],
  hints: (i) => {
    const e = c2(mul2(u2(150 * DEG), i.l1)), back = c2(add2(e, mul2(u2(-30 * DEG), RI_L - i.l1)));
    return [
      [ring([0, 0], 0.35)],
      [note([3.3, 3.0], 'stretched: farthest', 15)],
      [note([3.3, 2.4], 'folded: nearest', 15)],
      [poly([[0, 0], e], 'hint', 6), poly([e, back], 'hint', 3), mark(back, 'folded')],
    ];
  },
  misconceptions: [
    { test: (p, i) => p[0] < 0.2 && Math.abs(2 * i.l1 - RI_L) >= 0.5, hint: () => [note([-3.3, 1.8], 'folded arm leaves a hole', 15)] },
    { test: (p, i) => Math.abs(p[1] - Math.max(i.l1, RI_L - i.l1)) < 0.2, hint: () => [note([-3.3, 1.8], 'stretched: l₁ + l₂', 15)] },
  ],
}));

// Equal total length: a spherical wrist (every orientation) plus a midpoint elbow (no hole) gives the most volume;
// the inverse elbow (wrist at the base) does as well. Cards shade the reachable ring and leave the hole white.
type BAK = 'elbow' | 'inverse' | 'nowrist';
interface BAC { k: BAK; f: number }
const BA_F = [0.2, 0.3, 0.4, 0.7, 0.8, 0.9];
const baHole = ({ f }: BAC) => cl(Math.abs(6 * f - 3));
const baScore = (c: BAC) => (c.k === 'nowrist' ? -1 : 1 - (baHole(c) / 3) ** 3);
const baOk = (cs: readonly BAC[]) => { const m = Math.max(...cs.map(baScore)); return cs.map((c) => Math.abs(baScore(c) - m) < 1e-9); };
const baCard = (c: BAC): Scene2 => {
  const l1 = 3 * c.f, r0 = baHole(c), e = c2(mul2(u2(75 * DEG), l1)), w = c2(add2(e, mul2(u2(10 * DEG), 3 - l1)));
  const ring: V2[] = [...xs(0, PI / 2, 19).map((s) => c2(mul2(u2(s), 3))), ...(r0 > 0.05 ? xs(PI / 2, 0, 19).map((s) => c2(mul2(u2(s), r0))) : [[0, 0] as V2])];
  const wristAt = c.k === 'inverse' ? [0, 0] as V2 : w;
  return card([-1.0, -0.6, 3.4, 3.3], poly(ring, 'fixed', 1, false, true, true), arcR([0, 0], 3, 0, PI / 2, 'fixed', true),
    r0 > 0.05 && txt([Math.max(0.5, r0 * 0.6), 0.25], `hole ${n(r0, 1)}`, 12, 'fixed'),
    { k: 'arm', pts: [[0, 0], e, w], role: 'accent', width: 8 },
    c.k !== 'nowrist' && circ(wristAt, 0.2, 'given', 3),
    txt([2.2, 3.05], c.k === 'elbow' ? 'wrist at tip' : c.k === 'inverse' ? 'wrist at base' : 'no wrist', 13, 'given'),
    txt([1.9, -0.3], `l₁ = ${n(l1, 1)}, l₂ = ${n(3 - l1, 1)}`, 13, 'fixed'));
};
P.push(defineProbe<{ cs: BAC[] }, number[]>({
  id: 'lie.optimal-6r-design/best-arm', concept: 'lie.optimal-6r-design', pattern: 'pick-picture', prompt: 'Pick every arm with the largest work volume.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const mid = r() < 0.6, fs = r.shuffle([...BA_F]);
    const cs: BAC[] = [];
    if (mid) cs.push({ k: 'elbow', f: 0.5 });
    if (r() < 0.4) cs.push({ k: 'inverse', f: mid ? 0.5 : r.pick(fs.slice(0, 3)) });
    if (r() < 0.35) cs.push({ k: 'nowrist', f: 0.5 });
    for (const x of fs) if (cs.length < 4) cs.push({ k: 'elbow', f: x });
    return { cs: r.shuffle(cs) };
  }, ({ cs }) => { const ok = baOk(cs).filter(Boolean).length; return ok >= 1 && ok <= 2; }),
  scene: () => scene2([-5, -3, 5, 3],
    circ([-2.6, 0], 2.2, 'fixed', 2, true), pt([-2.6, 0], 'given', 'base', 6), seg([-2.6, 0], [-0.4, 0], 'given', 2), txt([-1.5, -0.35], 'L = 3', 15),
    txt([2.3, 1.6], 'same total length', 17),
    txt([2.3, 0.8], 'ring: wrist reach', 15, 'fixed'),
    txt([2.3, -0.4], 'largest volume?', 20, 'accent')),
  widget: ({ cs }) => ({ k: 'pick', options: cs.map(baCard), tall: true }),
  truth: ({ cs }) => baOk(cs).map((o, j) => (o ? j : -1)).filter((j) => j >= 0),
  reveal: ({ cs }) => [truthText([2.3, -1.4], pickMarks(baOk(cs)), 18),
    ...cs.flatMap((c, j): El2[] => {
      const o: V2 = [-3.9 + 2.6 * j, -2.45], k = 0.55 / 3, r0 = baHole(c) * k, at = (r: number) => (s: number): V2 => [o[0] + r * Math.cos(s), o[1] + r * Math.sin(s)];
      return [poly([...xs(0, PI, 19).map(at(0.55)), ...(r0 > 0.01 ? xs(PI, 0, 19).map(at(r0)) : [o])], 'truth', 1.5, false, true),
        ...(r0 > 0.01 ? [poly([...xs(0, PI, 19).map(at(r0)), o], 'truth', 1, false, true, true)] : []),
        truthText([o[0], -2.75], `${letter(j)}: ${c.k === 'nowrist' ? 'few poses' : r0 <= 0.01 ? 'no hole' : `hole π·${n(baHole(c) ** 2, 2)}`}`, 13)];
    })],
  hints: ({ cs }) => [
    [box([2.3, -0.4], 3.6, 0.8)],
    [note([2.3, -1.4], 'reach: |l₁ − l₂| to L', 15)],
    (() => {
      const j = cs.reduce((b, c, k) => (c.k !== 'nowrist' && baHole(c) > baHole(cs[b]!) ? k : b), 0), r0 = baHole(cs[j]!) * (2.2 / 3);
      return [circ([-2.6, 0], r0, 'hint', 2, true, true), note([-2.6, -r0 - 0.35], `${letter(j)}: hole`, 14), note([2.3, -2.0], 'a hole costs volume', 15)];
    })(),
    [note([2.3, -2.6], 'wrist: every orientation', 15)],
  ],
  misconceptions: [
    { test: (p, { cs }) => p.some((j) => cs[j]!.k === 'nowrist'), hint: () => [note([-2.6, 2.6], 'no wrist: not every orientation', 15)] },
    { test: (p, { cs }) => cs.some((c, j) => c.k === 'inverse' && baOk(cs)[j] && !p.includes(j)), hint: () => [note([-2.6, 2.6], 'wrist at base works too', 15)] },
    { test: (p, { cs }) => p.some((j) => !baOk(cs)[j]), hint: () => [note([-2.6, 2.6], 'a bigger hole near the base', 15)] },
  ],
}));

// Which 6R layouts reach the bound: three wrist axes meeting in one point at one end, two shoulder axes meeting at the
// other, and the elbow midway. A dot marks where axes meet; separate dots mean the axes miss each other.
type W6 = 'elbow' | 'inverse' | 'offcentre' | 'wristOffset' | 'split' | 'shoulderSkew';
const W6_OK: Record<W6, boolean> = { elbow: true, inverse: true, offcentre: false, wristOffset: false, split: false, shoulderSkew: false };
const W6_WHY: Record<W6, string> = { elbow: 'optimal', inverse: 'optimal', offcentre: 'hole', wristOffset: 'axes miss', split: 'split wrist', shoulderSkew: 'axes miss' };
const W6_BL: V2 = [-1.6, -0.6], W6_TL: V2 = [1.6, -0.6];
/** Axis lines through one point (one dot), or the same lines each through its own point (several dots). */
function w6Axes(c: V2, k: number, meet: boolean, role: Role = 'given'): El2[] {
  const out: El2[] = [];
  for (let j = 0; j < k; j++) {
    const a = (k === 2 ? j * 90 : j * 60) * DEG, o: V2 = meet ? c : c2(add2(c, mul2(u2(a + PI / 2), 0.45))), L = meet ? 0.42 : 0.3;
    out.push(seg(c2(add2(o, mul2(u2(a), -L))), c2(add2(o, mul2(u2(a), L))), role, 2), pt(o, role, undefined, 4));
  }
  return out;
}
const w6Card = (k: W6, alt: number): Scene2 => {
  const fr1 = k === 'offcentre' ? alt : 0.5, El: V2 = [W6_BL[0] + 3.2 * fr1, 0.75], l1 = 3 * fr1;
  const base = k === 'inverse' ? w6Axes(W6_BL, 3, true) : k === 'shoulderSkew' ? w6Axes(W6_BL, 2, false) : k === 'split' ? [...w6Axes(W6_BL, 2, true), ...w6Axes([W6_BL[0] + 0.7, W6_BL[1] - 0.35], 1, true)] : w6Axes(W6_BL, 2, true);
  const tip = k === 'inverse' ? w6Axes(W6_TL, 2, true) : k === 'wristOffset' ? w6Axes(W6_TL, 3, false) : k === 'split' ? w6Axes(W6_TL, 2, true) : w6Axes(W6_TL, 3, true);
  return card([-2.3, -1.5, 2.3, 1.5],
    { k: 'arm', pts: [W6_BL, El, W6_TL], role: 'accent', width: 7, base: false }, circ(El, 0.15, 'accent', 2.5),
    ...base, ...tip,
    txt(c2(add2(mul2(add2(W6_BL, El), 0.5), [-0.55, 0.15])), `l₁ = ${n(l1, 1)}`, 12, 'fixed'),
    txt(c2(add2(mul2(add2(El, W6_TL), 0.5), [0.55, 0.15])), `l₂ = ${n(3 - l1, 1)}`, 12, 'fixed'),
    txt([W6_BL[0], -1.25], 'base', 12, 'fixed'), txt([W6_TL[0], -1.25], 'tool', 12, 'fixed'));
};
interface W6I { ks: W6[]; alt: number }
P.push(defineProbe<W6I, number[]>({
  id: 'lie.optimal-6r-design/which-6r', concept: 'lie.optimal-6r-design', pattern: 'pick-picture', prompt: 'Pick every 6R design with the most volume.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle(['elbow', 'inverse', 'offcentre', 'wristOffset', 'split', 'shoulderSkew'] as W6[]).slice(0, 4), alt: r.pick([1 / 3, 2 / 3]) }),
    ({ ks }) => { const g = ks.filter((k) => W6_OK[k]).length; return g >= 1 && g <= 2; }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 2.2], 'all: L_M = 3', 20),
    ...w6Axes([-3.4, 0.6], 3, true), txt([-1.6, 0.6], 'one dot: meet', 15, 'fixed'),
    ...w6Axes([1.2, 0.6], 3, false), txt([3.2, 0.6], 'dots apart: miss', 15, 'fixed'),
    circ([-3.4, -0.9], 0.15, 'accent', 2.5), txt([-1.6, -0.9], 'elbow axis', 15, 'fixed'),
    txt([2.4, -0.9], 'most volume?', 18, 'accent')),
  widget: ({ ks, alt }) => ({ k: 'pick', options: ks.map((k) => w6Card(k, alt)) }),
  truth: ({ ks }) => ks.map((k, j) => (W6_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => ks.map((k, j) => truthText([-3.75 + 2.5 * j, -2.6], `${letter(j)}${W6_OK[k] ? '✓' : '✗'} ${W6_WHY[k]}`, 14)),
  hints: () => [
    [box([0, 0.6], 9.4, 1.2)],
    [note([0, -1.6], 'wrist: one point', 15)],
    [note([-2.8, -2.2], 'compare l₁, l₂', 15), note([2.8, -2.2], 'shoulder: one point', 15)],
    [note([0, -2.75], 'reversed: same volume', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, j) => k === 'inverse' && !p.includes(j)), hint: () => [note([0, 1.6], 'wrist at base works too', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 'offcentre'), hint: () => [note([0, 1.6], 'off-centre elbow leaves a hole', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 'wristOffset' || ks[j] === 'shoulderSkew' || ks[j] === 'split'), hint: () => [note([0, 1.6], 'those axes do not meet', 15)] },
  ],
}));

void [cross, dot, norm, mul, mulV, homog, rotZ, rotX, rotY, identity, det, svd, hat, angleDiff, nudge3, cmp, org, add3, sc3, S3, perp, cr2, unit2];
