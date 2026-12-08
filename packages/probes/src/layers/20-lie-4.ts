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
  reveal: (i) => [T3([i.q[0], i.q[1], 3.3], `⟨ξ, ξ⟩_H = ${n(hsH(i))}`, 'truth', 18)],
  hints: (i) => {
    const mid: V3 = [i.q[0] + 0.55, i.q[1], 1.2];
    return [
      [ring3(mid, 0.45)],
      [note3([i.q[0], i.q[1], 3.0], 'turn + advance')],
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
// ⟨ξ, ξ⟩_K = −4 ω·ω on se(3): the slide part v never enters.
interface KF { w2: V3; v2: V3 }
const kfVal = ({ w2 }: KF) => -4 * dot(w2, w2);
P.push(defineProbe<KF, number>({
  id: 'lie.killing-form/ignores-v', concept: 'lie.killing-form', pattern: 'set-value', prompt: 'Set the Killing length of ξ₂.', difficulty: 3,
  generate: (r) => ({ w2: r.pick([[0, 0, 1], [0, 1, 1], [0, 0, 2], [1, 2, 0], [1, 1, 1], [0, 0, -1], [2, 0, 0]] as V3[]), v2: [r.pick([3, -2, 4, 1]), r.pick([2, 0, -3]), r.pick([1, 5, -2])] as V3 }),
  scene: ({ w2, v2 }) => scene2([-5, -3, 5, 3],
    rect(-4.8, -1.4, -0.4, 2.2, 'fixed', false, 1), rect(0.4, -1.4, 4.8, 2.2, 'fixed', false, 1),
    ...axisDot([-2.6, 0.7], 1, 'accent', 0.5), txt([-2.6, 1.75], 'ξ₁: spin only', 15),
    txt([-2.6, -0.4], 'v₁ = (0, 0, 0)', 15), txt([-2.6, -0.95], 'ω₁ = (0, 0, 1)', 15, 'accent'),
    ...axisDot([1.6, 0.7], 1, 'accent', 0.5), arr([1.6, 0.7], [3.9, 1.2], 'given', 'v₂', 3), txt([2.6, 1.85], 'ξ₂', 15),
    txt([2.6, -0.4], `v₂ = ${tup(v2)}`, 15), txt([2.6, -0.95], `ω₂ = ${tup(w2)}`, 15, 'accent'),
    txt([-2.6, -2.2], '⟨ξ₁, ξ₁⟩_K = −4', 20), txt([2.6, -2.2], '⟨ξ₂, ξ₂⟩_K = ?', 20, 'accent'),
    txt([0, 2.65], 'K = tr(ad_ξ ad_η)', 16, 'fixed')),
  widget: () => ({ k: 'value', min: -24, max: 4, step: 1, start: 0, display: 'slider' }),
  truth: kfVal,
  reveal: (i) => [truthText([2.6, -2.8], `= ${kfVal(i)}`, 20)],
  hints: (i) => [
    [box([2.6, -0.4], 3.4, 0.5)],
    [note([0, -2.8], 'K reads only ω', 15)],
    [note([-2.6, -2.8], 'negative, like ξ₁', 15)],
    [note([0, 2.25], `ω₂·ω₂ = ${dot(i.w2, i.w2)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => dot(i.w2, i.w2) !== 1 && p === -4, hint: () => [note([0, 2.25], 'K grows with ω', 15)] },
    { test: (p, i) => p === -kfVal(i) || p === 4, hint: () => [note([0, 2.25], 'K is negative here', 15)] },
    { test: (p, i) => p === -4 * norm(i.w2) && dot(i.w2, i.w2) !== norm(i.w2), hint: () => [note([0, 2.25], 'K is quadratic in ω', 15)] },
  ],
}));

// Twist pictures in side view (z up): a block with a slide arrow, spin axis or screw.
type TK = 'slide' | 'slideUp' | 'slideDiag' | 'spin' | 'screw' | 'offspin' | 'leftscrew';
const twistCard = (k: TK, role: Role = 'accent'): Scene2 => {
  const V: Box4 = [-2, -1.5, 2, 1.6];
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

// A nonzero twist that pairs to zero with everything under K: a pure slide (ω = 0).
P.push(defineProbe<{ ord: TK[] }, number>({
  id: 'lie.killing-form/null-twist', concept: 'lie.killing-form', pattern: 'pick-picture', prompt: 'Which twist pairs to zero with every twist?', difficulty: 3,
  generate: (r) => ({ ord: r.shuffle([r.pick(SLIDES), 'spin', r.pick(['screw', 'leftscrew'] as TK[]), 'offspin']) }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.8], '⟨ξ, η⟩_K = tr(ad_ξ ad_η)', 24),
    txt([0, 0.4], '= 0 for every η', 22, 'accent'),
    txt([0, -1.0], 'ξ ≠ 0', 20, 'fixed'),
    txt([0, -2.2], 'dashed: spin axis', 14, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => twistCard(k)) }),
  truth: ({ ord }) => ord.findIndex((k) => SLIDES.includes(k)),
  reveal: () => [truthText([0, -2.7], 'ω = 0: K is blind', 17)],
  hints: () => [
    [box([0, 1.8], 6.4, 0.8)],
    [note([3.5, -0.4], 'K = −4 ω₁·ω₂', 16)],
    [note([-3.4, -0.4], 'need ω = 0', 16)],
    [note([0, -2.7], 'no turning: ω = 0', 15)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 'spin', hint: () => [note([0, 2.65], 'a spin has ω ≠ 0', 15)] }],
}));

// ═════════════ lie.no-bi-invariant-metric ═════════════
const BI_M: V2 = [-2.2, 0.5];
const biForm = (b: string, g: string): El2[] => [
  txt([BI_M[0] - 1.8, BI_M[1]], 'Ψ =', 22),
  ...bmat(BI_M, [['0', `${b}I`], [`${b}I`, `${g}I`]], 1.0, 0.65, 'accent', 20),
  txt([bcell(BI_M, 2, 2, 0, 0, 1.0, 0.65)[0], BI_M[1] + 0.95], 'v', 14, 'fixed'), txt([bcell(BI_M, 2, 2, 0, 1, 1.0, 0.65)[0], BI_M[1] + 0.95], 'ω', 14, 'fixed'),
];
P.push(defineProbe<{ ks: TK[] }, number[]>({
  id: 'lie.no-bi-invariant-metric/zero-length', concept: 'lie.no-bi-invariant-metric', pattern: 'pick-picture', prompt: 'Pick twists every bi-invariant form calls zero.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ks: r.shuffle([...SLIDES, 'spin', 'screw', 'offspin', 'leftscrew'] as TK[]).slice(0, 4) }), ({ ks }) => { const s = ks.filter((k) => SLIDES.includes(k)).length; return s >= 1 && s <= 3; }),
  scene: () => scene2([-5, -3, 5, 3],
    ...biForm('β', 'γ'),
    txt([2.4, 1.0], 'Ψ(ξ, ξ) =', 20), txt([2.4, 0.2], '2β v·ω + γ ω·ω', 20),
    txt([0, -1.6], 'for every β and γ', 16, 'fixed'),
    txt([0, -2.4], 'dashed: spin axis', 14, 'fixed')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => twistCard(k)) }),
  truth: ({ ks }) => ks.map((k, j) => (SLIDES.includes(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, 2.5], pickMarks(ks.map((k) => SLIDES.includes(k))), 18)],
  hints: () => [
    [box(bcell(BI_M, 2, 2, 0, 0, 1.0, 0.65), 0.8, 0.55)],
    [note([2.4, 1.8], 'both terms need ω', 15)],
    [note([2.4, -0.7], 'ω = 0 ⇒ Ψ = 0', 16)],
    [note([0, 2.5], 'no turning: ω = 0', 15)],
  ],
  misconceptions: [{ test: (p, { ks }) => p.some((j) => ks[j] === 'spin' || ks[j] === 'offspin'), hint: () => [note([2.4, -1.2], 'γ ω·ω > 0 for spins', 15)] }],
}));

// No β, γ make Ψ positive on every nonzero twist: pure slides always get 0.
const NS_OPTS = ['β = 1, γ = 1', 'β = 0, γ = 5', 'β = 3, γ = 10', 'no setting'];
P.push(defineProbe<{ ord: number[] }, number>({
  id: 'lie.no-bi-invariant-metric/no-setting', concept: 'lie.no-bi-invariant-metric', pattern: 'pick-picture', prompt: 'Which setting makes every twist positive?', difficulty: 3,
  generate: (r) => ({ ord: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-5, -3, 5, 3],
    ...biForm('β', 'γ'),
    seg([1.0, 1.2], [4.2, 1.2], 'fixed', 3), pt([2.2, 1.2], 'accent', 'β', 8),
    seg([1.0, 0.2], [4.2, 0.2], 'fixed', 3), pt([3.4, 0.2], 'accent', 'γ', 8),
    txt([0, -1.4], 'Ψ(ξ, ξ) > 0 for all ξ ≠ 0 ?', 20),
    txt([0, -2.3], 'slide the knobs', 14, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => textCard(NS_OPTS[k]!, 20)) }),
  truth: ({ ord }) => ord.indexOf(3),
  reveal: () => [truthText([0, 2.4], 'slides: Ψ = 0', 20)],
  hints: () => [
    [box(bcell(BI_M, 2, 2, 0, 0, 1.0, 0.65), 0.8, 0.55)],
    [note([2.6, 2.4], 'try a pure slide', 15)],
    [note([2.6, -0.6], 'ξ = (v, 0) ⇒ Ψ = ?', 15)],
    [note([-2.4, -0.6], 'top-left 0 stays', 14)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] !== 3, hint: () => [note([0, 2.4], 'test ξ = (v, 0)', 15)] }],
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
  reveal: ({ ks }) => [truthText([2.6, -2.5], pickMarks(ks.map(omChanges)), 18)],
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
interface LS { d: number; th: number }
const LS_T: V2 = [0.6, -2.7];
P.push(defineProbe<LS, number>({
  id: 'lie.left-invariant-metrics-se3/length-scale', concept: 'lie.left-invariant-metrics-se3', pattern: 'set-value', prompt: 'Set ℓ so the turn counts like the slide.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ d: r.pick([0.5, 1, 1.5, 2, 2.5, 3]), th: r.pick([0.5, 1, 2]) }), (i) => i.d / i.th <= 3 && i.d / i.th >= 0.5 && !(i.th === 1 && r() < 0.6)),
  scene: ({ d, th }) => scene2([-5, -3.4, 5, 3.4],
    arr([-4.5, 2.6], [-4.5 + d, 2.6], 'given', undefined, 4), txt([-4.5 + d / 2, 3.05], `slide ${n(d)} m`, 15),
    circ(LS_T, 0.13, 'accent', 2), pt(LS_T, 'accent', undefined, 3),
    arcR(LS_T, 0.75, 0, th, 'accent', false, `${n(th)} rad`), seg(LS_T, c2(add2(LS_T, [3.3, 0])), 'fixed', 1, true),
    txt([LS_T[0] - 1.4, LS_T[1] + 0.1], 'turn axis', 14, 'accent'),
    txt([3.0, 0.4], '‖ξ‖² = |v|² + ℓ²|ω|²', 17, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ d, th }) => cl(d / th),
  live: ({ th }, p) => p <= 0 ? [] : [
    seg(LS_T, c2(add2(LS_T, mul2(u2(th), p))), 'pred', 2), arcR(LS_T, p, 0, th, 'pred'),
    arr([-4.5, 1.8], [-4.5 + Math.min(p * th, 9), 1.8], 'pred', undefined, 4), txt([-4.5 + Math.min(p * th, 9) / 2, 1.35], 'ℓθ', 15, 'pred'),
  ],
  reveal: ({ d, th }) => [arcR(LS_T, d / th, 0, th, 'truth'), truthText([3.0, -0.6], `ℓ = ${n(d / th)} m`, 20)],
  hints: ({ d, th }) => [
    [ring(LS_T, 0.5), note([LS_T[0] + 1.8, LS_T[1] - 0.3], 'a point at ℓ', 14)],
    [note([3.0, 2.6], 'arc length = ℓ θ', 16)],
    [note([3.0, 1.9], `ℓ ${d / th >= 1.5 ? '>' : '<'} ${d / th >= 1.5 ? '1.25' : '1.75'} m`, 16)],
    [note([3.0, 1.2], `ℓ · ${n(th)} = ${n(d)}`, 18)],
  ],
  misconceptions: [
    { test: (p, { d, th }) => near(p, d * th) && !near(d * th, d / th), hint: () => [note([3.0, -1.4], 'divide by θ, not multiply', 15)] },
    { test: (p, { d, th }) => th !== 1 && near(p, d), hint: (i) => [note([3.0, -1.4], `the turn is ${n(i.th)} rad`, 15)] },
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
  reveal: (i) => [T3([i.c[0], i.c[1], 3.2], `pitch = ${n(i.h)}`, 'truth', 18)],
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
    txt([0, 2.4], 'f(g) = 0: flat on table', 18),
    txt([3.3, 2.0], motion ? 'free twists?' : 'constraint wrenches?', 16, motion ? 'given' : 'accent')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(bwCard), tall: true }),
  truth: ({ ks }) => ks.map((k, j) => (BW_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, 1.6], pickMarks(ks.map((k) => BW_OK[k])), 18)],
  hints: ({ motion }) => [
    [{ k: 'segment', a: [-1.33, -1.27], b: [1.33, -1.27], role: 'hint', width: 6 }],
    [note([3.3, 1.4], motion ? 'face stays flat' : 'table only pushes', 15)],
    [note([-3.3, 2.0], 'F·V = 0', 18)],
    motion ? [...bwEls('Fz', 'hint', [-3.0, 0.7], 0.6), ...bwEls('Ty', 'hint', [3.0, 0.1], 0.6), note([0, 1.4], 'blocked by these', 14)]
      : [...bwEls('slideX', 'hint', [-3.0, 0.2], 0.6), ...bwEls('spinZ', 'hint', [3.0, 0.0], 0.6), note([0, 1.4], 'these stay free', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => ks[j] === 'lift' || ks[j] === 'tipY' || ks[j] === 'tipX'), hint: () => [note([0, 0.9], 'that breaks the flat contact', 15)] },
    { test: (p, { ks }) => p.some((j) => ks[j] === 'Fx' || ks[j] === 'Tz'), hint: () => [note([0, 0.9], 'a frictionless table only pushes', 15)] },
  ],
}));

// k independent constraint wrenches leave 6 − k free twist directions.
const FD_LINES: [V3, V3][] = [[[0.5, 0.3, -0.4], [0, 0, 1]], [[-0.5, 0.3, -0.4], [0, 0, 1]], [[0, -0.3, -0.4], [0, 0, 1]], [[-0.8, 0, 0.1], [1, 0, 0]], [[0.2, -0.5, 0.1], [0, 1, 0]]];
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.constraint-wrenches/free-dim', concept: 'lie.constraint-wrenches', pattern: 'count', prompt: 'How many independent free twists remain?', difficulty: 2,
  generate: (r) => ({ k: r.pick([1, 2, 2, 3, 4, 5]) }),
  scene: ({ k }) => scene3([
    floor3(4),
    { k: 'box3', g: homog(identity(3), [0, 0, 1.3]), half: [0.8, 0.5, 0.4], role: 'given', opacity: 0.2 },
    ...FD_LINES.slice(0, k).flatMap(([p, f], j) => {
      const at = add3(p, [0, 0, 1.3]);
      return [A3(add3(at, sc3(f, -0.9)), at, 'accent', `F${'₁₂₃₄₅'[j]}`, 4)];
    }),
    T3([0, 0, 2.6], `${k} independent wrench${k > 1 ? 'es' : ''}`, 'accent', 16),
  ], { distance: 5.5, target: [0, 0, 1.1] }),
  widget: () => ({ k: 'count', max: 6, start: 6 }),
  truth: ({ k }) => 6 - k,
  reveal: ({ k }) => [T3([0, 0, 3.0], `${6 - k} free`, 'truth', 18)],
  hints: ({ k }) => [
    [ring3([0, 0, 1.3], 0.9)],
    [note3([1.6, -1.2, 1.9], 'a free body: 6')],
    [note3([1.6, -1.2, 1.4], 'one per wrench')],
    [note3([1.6, -1.2, 0.9], `${k} blocked`)],
  ],
  misconceptions: [{ test: (p, { k }) => p === k, hint: () => [note3([0, 0, 2.9], 'count the free ones')] }],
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
    fr(pose(0, 0, 0), 'fixed', undefined, 0.7), pt([0, 0], 'given', undefined, 6), txt([0.4, -0.45], 'A', 15, 'fixed'),
    ...spin([0, 0], 1, 'given', 0.55, 'ξ'),
    arr([-0.3, -1.35], [-0.3, -0.2], 'accent', 'F', 3),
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

// After m → cm, only the wrench pairing F·ξ stays zero.
interface UP { a: number; b: number; c: number; d: number; f: number }
const upE = ({ a, b, c, d }: UP) => -(a * c + b * d);
const UP_OPTS = ['ξ · η', 'F · ξ', 'both', 'neither'];
P.push(defineProbe<UP & { ord: number[] }, number>({
  id: 'lie.constraints-not-twists/unit-pick', concept: 'lie.constraints-not-twists', pattern: 'pick-picture', prompt: 'Which pairing stays zero in the new unit?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ a: r.int(-2, 2), b: r.int(-2, 2), c: r.int(-2, 2), d: r.int(-2, 2), f: r.pick([100, 10]), ord: r.shuffle([0, 1, 2, 3]) }),
    (i) => upE(i) !== 0 && Math.abs(upE(i)) <= 4),
  scene: (i) => {
    const e = upE(i), u = i.f === 100 ? 'cm' : 'dm';
    return scene2([-5, -3, 5, 3],
      txt([-2.6, 2.5], 'twists (v_x, v_y, ω)', 14, 'fixed'), txt([2.6, 2.5], 'wrench (f_x, f_y, τ)', 14, 'fixed'),
      txt([-2.6, 1.7], `ξ = ${tup([i.a, i.b, 1])}`, 19), txt([-2.6, 0.9], `η = ${tup([i.c, i.d, e])}`, 19),
      txt([2.6, 1.7], `ξ = ${tup([i.a, i.b, 1])}`, 19), txt([2.6, 0.9], `F = ${tup([i.c, i.d, e])}`, 19, 'accent'),
      txt([-2.6, 0.0], 'in m: ξ·η = 0', 16), txt([2.6, 0.0], 'in m: F·ξ = 0', 16, 'accent'),
      rect(-3.0, -1.7, 3.0, -1.45, 'fixed', true, 1), ...xs(-3.0, 3.0, 11).map((x) => seg([x, -1.45], [x, -1.2], 'fixed', 1)),
      txt([0, -2.2], `1 m = ${i.f} ${u}`, 18, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(UP_OPTS[k]!, 24)) }),
  truth: (i) => i.ord.indexOf(1),
  reveal: (i) => [truthText([0, -2.75], `ξ·η → ${n(i.f * i.f * (i.a * i.c + i.b * i.d) + upE(i))}`, 16)],
  hints: (i) => [
    [box([-2.6, 1.7], 3.0, 0.6)],
    [note([-2.6, -0.7], `v ×${i.f}, ω same`, 15)],
    [note([2.6, -0.7], `τ ×${i.f}, f same`, 15)],
    [note([0, 2.0], `${i.f * i.f}·(${n(i.a * i.c + i.b * i.d)}) + (${n(upE(i))}) ≠ 0`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.ord[p] === 2, hint: () => [note([0, 2.0], 'twists rescale unevenly', 15)] },
    { test: (p, i) => i.ord[p] === 0, hint: () => [note([0, 2.0], 'F·ξ is power: unit-free zero', 15)] },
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

// Which contact is left-invariant: the flat face on a table (a subgroup of motions).
type CK = 'table' | 'bowl' | 'ring' | 'slope';
const ckCard = (k: CK): Scene2 => {
  const V: Box4 = [-2, -1.5, 2, 1.5];
  switch (k) {
    case 'table': return card(V, seg([-1.8, -0.8], [1.8, -0.8], 'fixed', 3), rect(-0.6, -0.8, 0.6, -0.1, 'given', true, 1.5), txt([0, 1.15], 'flat on table', 14, 'fixed'));
    case 'bowl': return card(V, { k: 'param', f: (s) => [1.5 * Math.cos(s), 0.6 + 1.5 * Math.sin(s)], from: 1.1 * PI, to: 1.9 * PI, role: 'fixed', width: 3 },
      seg([0.5, -0.81], [-0.4, 0.5], 'given', 5), pt([0.5, -0.81], 'accent', undefined, 4), txt([0, 1.15], 'tip in bowl', 14, 'fixed'));
    case 'ring': return card(V, circ([0, -0.2], 0.9, 'fixed', 3), seg([0.64, 0.44], [1.5, 1.1], 'given', 5), pt([0.64, 0.44], 'accent', undefined, 5), txt([-1.2, 1.15], 'pin on ring', 14, 'fixed'));
    case 'slope': return card(V, seg([-1.8, -1.2], [1.8, 0.2], 'fixed', 3), seg([0.2, -0.58], [0.5, 0.6], 'given', 5), pt([0.2, -0.58], 'accent', undefined, 4), txt([-0.6, 1.15], 'tip on slope', 14, 'fixed'));
  }
};
P.push(defineProbe<{ ord: CK[] }, number>({
  id: 'lie.left-invariant-constraint/table-or-bowl', concept: 'lie.left-invariant-constraint', pattern: 'pick-picture', prompt: 'Which constraint is left-invariant?', difficulty: 3,
  generate: (r) => ({ ord: r.shuffle(['table', 'bowl', 'ring', 'slope'] as CK[]) }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.9], 'L*_g df(g) = df(e)', 26),
    txt([0, 0.7], 'for every pose g', 16, 'fixed'),
    txt([0, -0.6], 'free directions fixed', 18, 'accent'),
    txt([0, -1.4], 'in body axes', 18, 'accent')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(ckCard) }),
  truth: ({ ord }) => ord.indexOf('table'),
  reveal: () => [truthText([0, -2.5], 'flat: planar slides', 17)],
  hints: () => [
    [box([0, 1.9], 5.4, 0.9)],
    [note([0, 2.7], 'same body set?', 15)],
    [note([-3.2, -2.4], 'curved: contact moves', 14)],
    [note([3.2, -2.4], 'flat: slides + spin', 14)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] !== 'table', hint: () => [note([0, -2.4], 'its free set turns', 15)] }],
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
P.push(defineProbe<{ ks: SG[] }, number[]>({
  id: 'lie.loncaric/subgroup-pick', concept: 'lie.loncaric', pattern: 'pick-picture', prompt: 'Pick every constraint set that is a subgroup.', difficulty: 3,
  generate: (r) => ({ ks: r.shuffle(['planar', 'pin', 'slideOnly', 'sphere', 'lineTurn', 'circle'] as SG[]).slice(0, 4) }),
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.8], 'g, h ∈ S ⇒ gh ∈ S', 26),
    txt([0, 0.6], 'e ∈ S, g⁻¹ ∈ S', 20, 'fixed'),
    txt([0, -0.8], 'S = all allowed poses', 16, 'accent')),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(sgCard) }),
  truth: ({ ks }) => ks.map((k, j) => (SG_OK[k] ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, -2.3], pickMarks(ks.map((k) => SG_OK[k])), 18)],
  hints: () => [
    [box([0, 1.8], 5.4, 0.85)],
    [note([0, -1.6], 'compose two moves', 15)],
    [note([-3.0, -2.5], 'turn, then slide', 14)],
    [note([3.0, -2.5], 'curved sets fail', 14)],
  ],
  misconceptions: [{ test: (p, { ks }) => p.some((j) => ks[j] === 'lineTurn'), hint: () => [note([0, 2.65], 'turn, slide: off line', 15)] }],
}));

// Compose two allowed motions and see whether the product is still allowed.
type CS = 'lineTurn' | 'rail' | 'pin';
interface CF { set: CS; g1: Pose2; g2: Pose2 }
P.push(defineProbe<CF, Pose2>({
  id: 'lie.loncaric/compose-allowed', concept: 'lie.loncaric', pattern: 'place-frame', prompt: 'Where does the product g₁g₂ land?', difficulty: 3,
  generate: (r) => {
    const set = r.pick(['lineTurn', 'lineTurn', 'rail', 'pin'] as CS[]);
    if (set === 'lineTurn') return { set, g1: pose(r.pick([90, -90, 45, 135]), r.pick([-2, -1, 0, 1]), 0), g2: pose(r.pick([0, 90, -90]), r.pick([1, 1.5, 2]), 0) };
    if (set === 'rail') return { set, g1: pose(0, r.pick([-2, -1, 1]), 0), g2: pose(0, r.pick([1, 2]), 0) };
    return { set, g1: pose(r.pick([30, 60, 90]), 0, 0), g2: pose(r.pick([45, 90, -30, 60]), 0, 0) };
  },
  scene: ({ set, g1, g2 }) => scene2([-4.6, -3.2, 4.6, 3.2], grid(1),
    set === 'pin' ? circ([0, 0], 0.3, 'accent', 3) : seg([-4.5, 0], [4.5, 0], 'accent', 4),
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

// ═════════════ lie.sigma-min-ill-posed ═════════════
// A 2R arm (link 1 = 1.5 along x); the tool point sits d along link 2. σ_min of the point Jacobian peaks at θ*(d).
const SM_L1 = 1.5, SM_L2 = 1.3, SM_B: V2 = [-2.6, -1.4], SM_E: V2 = [SM_B[0] + SM_L1, SM_B[1]];
const smJ = (d: number, t: number): [[number, number], [number, number]] => [[-d * Math.sin(t), -d * Math.sin(t)], [SM_L1 + d * Math.cos(t), d * Math.cos(t)]];
const smMin = (d: number, t: number) => { const J = smJ(d, t); const a = J[0][0] ** 2 + J[1][0] ** 2, b = J[0][0] * J[0][1] + J[1][0] * J[1][1], c = J[0][1] ** 2 + J[1][1] ** 2; const tr = a + c, de = a * c - b * b; return Math.sqrt(Math.max(0, (tr - Math.sqrt(Math.max(0, tr * tr - 4 * de))) / 2)); };
const smPeak = (d: number) => { let best = -1, bt = 0; for (let k = 2; k < 360; k++) { const t = (k * PI) / 360; const s = smMin(d, t); if (s > best) { best = s; bt = t; } } return bt; };
const smEll = (d: number, t: number, role: Role, sc = 0.8, dash = false): El2 => {
  const J = smJ(d, t), tip = c2(add2(SM_E, mul2(u2(t), d)));
  return poly(xs(0, 2 * PI, 41).slice(0, 40).map((s) => c2(add2(tip, mul2([J[0][0] * Math.cos(s) + J[0][1] * Math.sin(s), J[1][0] * Math.cos(s) + J[1][1] * Math.sin(s)], sc)))), role, 2, dash, true);
};
interface SM { dA: number; dB: number }
P.push(defineProbe<SM, number>({
  id: 'lie.sigma-min-ill-posed/peak-angle', concept: 'lie.sigma-min-ill-posed', pattern: 'set-angle', prompt: 'Tool moved to B: where does σ_min peak?', difficulty: 4,
  generate: (r) => r.pick([{ dA: 1.0, dB: 0.4 }, { dA: 0.4, dB: 1.0 }, { dA: 1.1, dB: 0.3 }, { dA: 0.3, dB: 1.1 }, { dA: 1.0, dB: 0.3 }]),
  scene: ({ dA, dB }) => {
    const tA = smPeak(dA), tipA = c2(add2(SM_E, mul2(u2(tA), SM_L2)));
    return scene2([-4.4, -3.2, 3.8, 3.0],
      { k: 'arm', pts: [SM_B, SM_E], role: 'given', width: 12 },
      seg(SM_E, tipA, 'fixed', 6, true), pt(c2(add2(SM_E, mul2(u2(tA), dA))), 'fixed', 'tool A', 6),
      smEll(dA, tA, 'fixed', 0.8, true),
      txt([-2.4, 2.6], 'dashed: A’s best pose', 15, 'fixed'),
      txt([-2.4, 2.0], `tool B: ${n(dB)} along link 2`, 15, 'accent'),
      txt([1.9, -2.6], 'ellipse: J · circle', 13, 'fixed'));
  },
  widget: () => ({ k: 'angle', center: SM_E, start: 0.35, radius: SM_L2, snap: 1 * DEG }),
  truth: ({ dB }) => smPeak(dB),
  judge: (p, { dB }) => { const t = smPeak(dB), e = Math.min(angleDiff(p, t), angleDiff(p, -t)); return { ok: e <= 10 * DEG, err: e }; },
  live: ({ dB }, p) => [seg(SM_E, c2(add2(SM_E, mul2(u2(p), SM_L2))), 'pred', 7), pt(c2(add2(SM_E, mul2(u2(p), dB))), 'pred', 'B', 6), smEll(dB, p, 'pred', 0.8)],
  reveal: ({ dB }) => { const t = smPeak(dB); return [seg(SM_E, c2(add2(SM_E, mul2(u2(t), SM_L2))), 'truth', 6), smEll(dB, t, 'truth', 0.8), truthText([1.9, 2.6], `θ ≈ ${Math.round(t / DEG)}°`, 18)]; },
  hints: ({ dA, dB }) => {
    const tA = smPeak(dA), tB = smPeak(dB);
    return [
      [ring(c2(add2(SM_E, mul2(u2(tA), dB))), 0.4)],
      [note([1.9, 2.0], 'σ_min: short axis', 15)],
      [arcR(SM_E, 0.55, tB - 15 * DEG, tB + 15 * DEG, 'hint')],
      [smEll(dB, tA, 'hint', 0.8, true), note([1.9, 1.4], dB < dA ? 'peak sits lower' : 'peak sits higher', 15)],
    ];
  },
  misconceptions: [{ test: (p, { dA }) => Math.min(angleDiff(p, smPeak(dA)), angleDiff(p, -smPeak(dA))) < 6 * DEG, hint: () => [note([1.9, 0.8], 'tool moved, peak moved', 15)] }],
}));

// Two tool frames on a planar 3R arm: only the product of singular values (|det J|) agrees.
const SW_L = [1.3, 1.1, 0.7];
const sw3R = (q: readonly number[], off: V2) => {
  const pts: V2[] = [[0, 0]]; let a = 0;
  for (let k = 0; k < 3; k++) { a += q[k]!; pts.push(c2(add2(pts[k]!, mul2(u2(a), SW_L[k]!)))); }
  const tool = c2(add2(pts[3]!, rot2v(off, a)));
  const J = [0, 1, 2].map((k) => [-(tool[1] - pts[k]![1]), tool[0] - pts[k]![0], 1]);
  return { pts, a, tool, S: svd([[J[0]![0]!, J[1]![0]!, J[2]![0]!], [J[0]![1]!, J[1]![1]!, J[2]![1]!], [1, 1, 1]]).S };
};
const SW_OPTS = ['σ_min', 'σ_max / σ_min', 'σ₁σ₂σ₃', 'σ_max'];
interface SW { q: number[]; off: V2; ord: number[] }
const swRel = (a: number, b: number) => Math.abs(a - b) / Math.max(Math.abs(a), Math.abs(b));
P.push(defineProbe<SW, number>({
  id: 'lie.sigma-min-ill-posed/which-survives', concept: 'lie.sigma-min-ill-posed', pattern: 'pick-picture', prompt: 'Which measure is the same for A and B?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ q: [r.pick([20, 35, 50]) * DEG, r.pick([50, 70, 95]) * DEG, r.pick([-60, 40, 70]) * DEG], off: [r.pick([0.8, 1.2]), r.pick([-0.6, 0.6])] as V2, ord: r.shuffle([0, 1, 2, 3]) }), (i) => {
    const A = sw3R(i.q, [0, 0]).S, B = sw3R(i.q, i.off).S;
    return swRel(A[2]!, B[2]!) > 0.1 && swRel(A[0]!, B[0]!) > 0.1 && swRel(A[0]! / A[2]!, B[0]! / B[2]!) > 0.1 && A[2]! > 0.15;
  }),
  scene: (i) => {
    const A = sw3R(i.q, [0, 0]), B = sw3R(i.q, i.off), sh: V2 = [-3.6, -2.3];
    const P2 = (p: V2) => c2(add2(p, sh));
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts: A.pts.map(P2), role: 'given', width: 10 },
      seg(P2(A.pts[3]!), P2(B.tool), 'fixed', 2, true),
      fr({ t: A.a, x: P2(A.tool)[0], y: P2(A.tool)[1] }, 'given', 'A', 0.5), fr({ t: A.a, x: P2(B.tool)[0], y: P2(B.tool)[1] }, 'accent', 'B', 0.5),
      txt([2.6, 2.4], 'singular values of J', 14, 'fixed'),
      txt([2.6, 1.6], `A: ${A.S.map((s) => n(s)).join(', ')}`, 18),
      txt([2.6, 0.8], `B: ${B.S.map((s) => n(s)).join(', ')}`, 18, 'accent'),
      txt([2.6, -0.2], 'J_B = Ad_h J_A', 16, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(SW_OPTS[k]!, 22)) }),
  truth: (i) => i.ord.indexOf(2),
  reveal: (i) => { const A = sw3R(i.q, [0, 0]).S, B = sw3R(i.q, i.off).S; return [truthText([2.6, -1.2], `${n(A[0]! * A[1]! * A[2]!)} = ${n(B[0]! * B[1]! * B[2]!)}`, 18)]; },
  hints: () => [
    [box([2.6, 1.2], 4.4, 1.5)],
    [note([2.6, -1.0], 'det Ad_h = 1', 16)],
    [note([2.6, -1.7], '|det J| = σ₁σ₂σ₃', 15)],
    [note([2.6, -2.4], 'multiply each row', 15)],
  ],
  misconceptions: [{ test: (p, i) => i.ord[p] === 0 || i.ord[p] === 1, hint: () => [note([-1.0, 2.5], 'compare the two rows', 15)] }],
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
      [note([-3.4, 1.7], `${n(i.a[0])}·${n(i.b[1])} − ${n(i.a[1])}·${n(i.b[0])}`, 16)],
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
const SO_PROMPT: Record<OpK, string> = { swap: 'Swap the arrows: set the new Ω.', neg1: 'Flip V₁: set the new Ω.', dbl2: 'Double V₂: set the new Ω.', shear: 'Add V₁ to V₂: set Ω.' };
P.push(defineProbe<SO, number>({
  id: 'lie.volume-form/swap-sign', concept: 'lie.volume-form', pattern: 'set-value', prompt: 'Set Ω for the new pair.', difficulty: 2,
  promptFor: (i) => SO_PROMPT[i.op],
  generate: (r) => tryGen(r, () => ({ a: [r.int(-2, 2), r.int(-2, 2)] as V2, b: [r.int(-2, 2), r.int(-2, 2)] as V2, op: r.pick(['swap', 'neg1', 'dbl2', 'shear'] as OpK[]) }), (i) => {
    const d = cr2(i.a, i.b), [x, y] = soNew(i);
    return Math.abs(d) >= 2 && Math.abs(d) <= 6 && len2(i.a) >= 1 && len2(i.b) >= 1 && [x, y, add2(x, y)].every((v) => Math.abs(v[0]) <= 4 && Math.abs(v[1]) <= 3.2);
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
  hints: (i) => [
    [box([-3.3, 2.88], 3.3, 0.8)],
    [note([3.3, -2.3], 'linear in each', 15)],
    [note([3.3, -2.9], 'swap flips sign', 15)],
    [note([3.3, 2.2], i.op === 'shear' ? 'Ω(V₁, V₁) = 0' : i.op === 'dbl2' ? 'one edge × 2' : i.op === 'neg1' ? 'one edge × (−1)' : 'Ω(V₂, V₁) = −Ω(V₁, V₂)', 16)],
  ],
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
    [note([3.3, 1.7], `${n(i.M[0][0])}·${n(i.M[1][1])} − ${n(i.M[0][1])}·${n(i.M[1][0])}`, 16)],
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
// A box of planar poses (a × b positions, Δ radians of heading) carried to g.
interface CB { a: number; b: number; dt: number; g: Pose2; side: 'left' | 'right' }
const CB_O: V2 = [-3.0, -1.2];
P.push(defineProbe<CB, number>({
  id: 'lie.invariant-volume/carry-box', concept: 'lie.invariant-volume', pattern: 'set-value', prompt: 'Set the volume of the carried box.', difficulty: 3,
  promptFor: (i) => (i.side === 'left' ? 'Left-carried box at g: set its volume.' : 'Right-carried box at g: set its volume.'),
  generate: (r) => ({ a: r.pick([1, 2]), b: r.pick([1, 1.5, 2]), dt: r.pick([0.5, 1, 1.5]), g: pose(r.pick([45, 90, -60, 120]), r.pick([4.2, 4.6]), r.pick([1.8, 2.2])), side: r.pick(['left', 'right'] as const) }),
  scene: (i) => {
    const corners = rectP(-i.a / 2, -i.b / 2, i.a / 2, i.b / 2);
    const W = (p: V2): V2 => c2(add2(CB_O, p)), gp = org(i.g);
    const fan = (c: V2, t0: number, role: Role): El2[] => [arcR(c, 0.55, t0 - i.dt / 2, t0 + i.dt / 2, role), ...[-1, 1].map((s) => seg(c, c2(add2(c, mul2(u2(t0 + (s * i.dt) / 2), 0.55))), role, 1.5))];
    const els: El2[] = [];
    if (i.side === 'left') {
      els.push(poly(corners.map((c) => W(add2(rot2v(c, i.g.t), gp))), 'accent', 2, false, true, true), ...fan(W(gp), i.g.t, 'accent'));
    } else {
      for (const th of [-i.dt / 2, 0, i.dt / 2]) els.push(poly(corners.map((c) => W(add2(c, rot2v(gp, th)))), 'accent', 1.5, th !== 0, true, th === 0));
      els.push(...fan(W(gp), i.g.t, 'accent'));
    }
    return scene2([-5, -3.4, 5, 3.4],
      poly(corners.map(W), 'given', 2, false, true, true), ...fan(CB_O, 0, 'given'),
      fr(pose(0, CB_O[0], CB_O[1]), 'fixed', 'e', 0.5),
      txt([CB_O[0], CB_O[1] - i.b / 2 - 0.35], `a = ${n(i.a)}`, 14), txt([CB_O[0] - i.a / 2 - 0.55, CB_O[1]], `b = ${n(i.b)}`, 14),
      txt([CB_O[0], CB_O[1] + i.b / 2 + 0.75], `Δθ = ${n(i.dt)} rad`, 14),
      fr(pose(i.g.t / DEG, W(gp)[0], W(gp)[1]), 'given', 'g', 0.5),
      arr([-1.6, -0.6], [0.4, 0.2], 'fixed', i.side === 'left' ? 'L_g' : 'R_g', 2),
      ...els,
      txt([-2.6, 2.9], 'vol = a · b · Δθ at e', 15, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => cl(i.a * i.b * i.dt),
  reveal: (i) => [truthText([2.6, -2.8], `vol = ${n(i.a * i.b * i.dt)}`, 20)],
  hints: (i) => [
    [box([-2.6, 2.9], 4.2, 0.6)],
    [note([2.6, -1.6], i.side === 'left' ? 'a rigid turn + shift' : 'each heading shifts', 15)],
    [note([2.6, -2.2], 'det of the carry = 1', 15)],
    [note([-2.6, 2.3], `${n(i.a)} × ${n(i.b)} × ${n(i.dt)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.a * i.b && i.dt !== 1, hint: () => [note([0.4, 2.9], 'include the angle range', 15)] },
  ],
}));

// Bi-invariant volume: both left and right translation leave it unchanged, for every g.
const BC_OPTS = ['L_g*Ω = Ω', 'R_g*Ω = Ω', 'both, every g', 'at e only'];
P.push(defineProbe<{ ord: number[] }, number>({
  id: 'lie.invariant-volume/bi-condition', concept: 'lie.invariant-volume', pattern: 'pick-picture', prompt: 'Which condition defines a bi-invariant volume?', difficulty: 2,
  generate: (r) => ({ ord: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-5, -3, 5, 3],
    rect(-0.5, -0.4, 0.5, 0.4, 'given', true, 2), txt([0, -0.8], 'Ω at e', 15),
    arr([0.7, 0.3], [2.6, 1.4], 'accent', 'L_g', 2.5), poly(rectP(2.9, 1.2, 3.9, 2.0), 'accent', 2, false, true, true), txt([3.4, 2.4], 'g·box', 15, 'accent'),
    arr([0.7, -0.3], [2.6, -1.4], 'accent', 'R_g', 2.5), poly(rectP(2.9, -2.0, 3.9, -1.2), 'accent', 2, false, true, true), txt([3.4, -2.4], 'box·g', 15, 'accent'),
    txt([-3.0, 1.2], 'same volume?', 18)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => textCard(BC_OPTS[k]!, 20)) }),
  truth: ({ ord }) => ord.indexOf(2),
  reveal: () => [truthText([-3.0, -1.2], 'left and right', 18)],
  hints: () => [
    [box([-3.0, 1.2], 2.8, 0.7)],
    [note([-3.0, 0.4], 'bi = two sides', 15)],
    [note([-3.0, -0.4], 'both arrows count', 15)],
    [note([-3.0, -2.2], 'for every g', 15)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 0 || ord[p] === 1, hint: () => [note([-3.0, 2.2], 'that is one side only', 15)] }],
}));

// ═════════════ lie.bi-invariant-volume-se3 ═════════════
// Ad_h = [R p̂R; 0 R] is block triangular: det = det R · det R = 1.
interface DA { rk: 'z90' | 'x90' | 'y180' | 'z180'; p: V3 }
const daR = (k: DA['rk']) => (k === 'z90' ? rotZ(PI / 2) : k === 'x90' ? rotX(PI / 2) : k === 'y180' ? rotY(PI) : rotZ(PI)).map((r) => r.map((x) => Math.round(x)));
const daTxt: Record<DA['rk'], string> = { z90: '90° about z', x90: '90° about x', y180: '180° about y', z180: '180° about z' };
const DA_M: V2 = [1.7, -0.1];
P.push(defineProbe<DA, number>({
  id: 'lie.bi-invariant-volume-se3/det-ad', concept: 'lie.bi-invariant-volume-se3', pattern: 'set-value', prompt: 'Set det Ad_h for this h.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ rk: r.pick(['z90', 'x90', 'y180', 'z180'] as DA['rk'][]), p: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] as V3 }), (i) => norm(i.p) > 0),
  scene: (i) => {
    const R = daR(i.rk), pR = mul(hat(i.p), R).map((r) => r.map((x) => Math.round(x) + 0));
    const rows = [0, 1, 2].map((k) => [...R[k]!, ...pR[k]!]).concat([0, 1, 2].map((k) => [0, 0, 0, ...R[k]!]));
    const cw = 0.55, ch = 0.45, x0 = DA_M[0] - 3 * cw, y0 = DA_M[1] - 3 * ch;
    return scene2([-5, -3, 5, 3],
      txt([-3.3, 2.0], `R: ${daTxt[i.rk]}`, 17), txt([-3.3, 1.2], `p = ${tup(i.p)}`, 17),
      txt([-3.3, -0.2], 'det Ad_h = ?', 22, 'accent'),
      txt([DA_M[0] - 4.0 + 0.95, DA_M[1]], 'Ad_h =', 18),
      ...bmat(DA_M, rows.map((r) => r.map((x) => n(x))), cw, ch, 'given', 14),
      seg([DA_M[0], y0], [DA_M[0], y0 + 6 * ch], 'fixed', 1, true), seg([x0, DA_M[1]], [x0 + 6 * cw, DA_M[1]], 'fixed', 1, true),
      txt([DA_M[0] - 1.5 * cw, DA_M[1] + 3 * ch + 0.3], 'R', 13, 'fixed'), txt([DA_M[0] + 1.5 * cw, DA_M[1] + 3 * ch + 0.3], 'p̂R', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -2, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: () => 1,
  reveal: () => [truthText([-3.3, -1.0], 'det Ad_h = 1', 20)],
  hints: () => [
    [box([DA_M[0] - 1.5 * 0.55, DA_M[1] - 1.5 * 0.45], 1.7, 1.4)],
    [note([-3.3, -1.0], 'block triangular', 16)],
    [note([-3.3, -1.7], 'det R · det R', 16)],
    [note([-3.3, -2.4], 'det R = 1', 16)],
  ],
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([1.7, -2.6], 'a zero block ≠ zero det', 15)] },
    { test: (p) => p === 2, hint: () => [note([1.7, -2.6], 'multiply the blocks, don’t add', 15)] },
  ],
}));

// Which notion survives every change of frame on SE(3): a volume, not a metric.
const MV_OPTS = ['a metric', 'a volume', 'both', 'neither'];
P.push(defineProbe<{ ord: number[] }, number>({
  id: 'lie.bi-invariant-volume-se3/metric-or-volume', concept: 'lie.bi-invariant-volume-se3', pattern: 'pick-picture', prompt: 'Which survives every frame change on SE(3)?', difficulty: 3,
  generate: (r) => ({ ord: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-5, -3, 5, 3],
    fr(pose(0, -3.8, -2.0), 'fixed', 'A', 0.8), fr(pose(35, -1.8, -1.2), 'given', 'B', 0.8), arr([-3.6, -1.9], [-1.95, -1.25], 'fixed', 'h', 1.5),
    ...axisDot([-2.6, 1.0], 1, 'accent', 0.5), arr([-2.6, 1.0], [-1.0, 1.0], 'accent', undefined, 2.5), txt([-2.6, 2.1], 'twist length?', 16),
    poly(rectP(1.6, -0.4, 3.4, 1.0), 'accent', 2, false, true, true), txt([2.5, 1.6], 'box volume?', 16),
    txt([2.5, -1.4], 'any frame h', 15, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => textCard(MV_OPTS[k]!, 22)) }),
  truth: ({ ord }) => ord.indexOf(1),
  reveal: () => [truthText([2.5, -2.3], 'det Ad_h = 1', 18)],
  hints: () => [
    [ring([-2.6, 1.0], 0.8), box([2.5, 0.3], 2.2, 1.8)],
    [note([-2.6, -0.4], 'no bi-invariant metric', 14)],
    [note([2.5, -2.3], 'volume: det Ad_h', 15)],
    [note([0.4, 2.6], 'det Ad_h = 1 always', 15)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 0 || ord[p] === 2, hint: () => [note([0.4, 2.0], 'slides break every metric', 15)] }],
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
interface SCI { op: SC; V: number; ord: number[] }
const scO: V2 = [-3.0, -1.6];
P.push(defineProbe<SCI, number>({
  id: 'lie.so3-volume/swap-choice', concept: 'lie.so3-volume', pattern: 'pick-picture', prompt: 'Pick the value of the new Ω.', difficulty: 2,
  generate: (r) => ({ op: r.pick(['swap12', 'swap23', 'cycle', 'repeat', 'double', 'neg'] as SC[]), V: r.pick([2, 3, 4, 5, 6]), ord: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => scene2([-5, -3, 5, 3],
    poly([scO, [-1.2, -2.1], [-0.4, -0.3], [-2.2, 0.2]], 'fixed', 1, true, true, true),
    arr(scO, [-1.2, -2.1], 'accent', 'ω₁', 3), arr(scO, [-2.2, 0.2], 'given', 'ω₂', 3), arr(scO, [-3.6, 1.2], 'accent', 'ω₃', 3),
    txt([2.4, 1.6], `Ω(ω₁, ω₂, ω₃) = ${n(i.V)}`, 22),
    txt([2.4, 0.2], `${SC_ARGS[i.op]} = ?`, 22, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(n(SC_FS[k]! * i.V), 28)) }),
  truth: (i) => i.ord.indexOf(SC_FS.indexOf(SC_F[i.op])),
  reveal: (i) => [truthText([2.4, -1.2], `= ${n(SC_F[i.op] * i.V)}`, 22)],
  hints: (i) => [
    [box([2.4, 0.2], 4.2, 0.8)],
    [note([2.4, -0.8], 'compare the slots', 15)],
    [note([2.4, -1.5], i.op === 'cycle' ? 'two swaps' : i.op === 'repeat' ? 'two equal slots' : i.op === 'double' || i.op === 'neg' ? 'one slot scaled' : 'one swap', 16)],
    [note([2.4, -2.2], i.op === 'repeat' ? 'a flat box' : i.op === 'double' || i.op === 'neg' ? 'linear per slot' : 'each swap: × (−1)', 16)],
  ],
  misconceptions: [
    { test: (p, i) => (i.op === 'swap12' || i.op === 'swap23') && i.ord[p] === 0, hint: () => [note([2.4, 2.5], 'a swap flips the sign', 15)] },
    { test: (p, i) => i.op === 'cycle' && i.ord[p] === 1, hint: () => [note([2.4, 2.5], 'a cycle is two swaps', 15)] },
    { test: (p, i) => i.op === 'repeat' && i.ord[p] !== 2, hint: () => [note([2.4, 2.5], 'equal edges: flat box', 15)] },
    { test: (p, i) => i.op === 'neg' && i.ord[p] === 0, hint: () => [note([2.4, 2.5], 'one edge reversed', 15)] },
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
    [note([-3.0, 2.2], `three lengths × 10^{${n(UCS[uc]![2])}}`, 16)],
  ],
  misconceptions: [
    { test: (p, { uc }) => p === UCS[uc]![2], hint: () => [note([-3.0, 1.5], 'volume: length cubed', 15)] },
    { test: (p, { uc }) => p === -3 * UCS[uc]![2], hint: () => [note([-3.0, 1.5], 'smaller unit, bigger number', 15)] },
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
  reveal: (i) => [truthText([0, 2.5], `V_B = ${n(i.a * i.f)} m³ · vol SO(3)`, 18)],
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
interface NDJ { q: number[]; off: V2 }
const ndS = (i: NDJ) => ({ A: sw3R(i.q, [0, 0]), B: sw3R(i.q, i.off) });
const ndRound = (S: readonly number[]) => S.map((s) => Number(s.toFixed(1)));
const ndT = (i: NDJ) => { const S = ndS(i).A.S; return cl(Math.round(S[0]! * S[1]! * S[2]! * 10) / 10); };
P.push(defineProbe<NDJ, number>({
  id: 'lie.det-j-well-posed/new-det', concept: 'lie.det-j-well-posed', pattern: 'set-value', prompt: 'Tool frame moved to B: set |det J_B|.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ q: [r.pick([20, 35, 50]) * DEG, r.pick([35, 50, 70, 95, 120]) * DEG, r.pick([-60, -30, 40]) * DEG], off: [r.pick([0.8, 1.2]), r.pick([-0.6, 0.6])] as V2 }), (i) => {
    const { A, B } = ndS(i), R = ndRound(A.S), pr = R[0]! * R[1]! * R[2]!, tr = A.S[0]! * A.S[1]! * A.S[2]!;
    const pts = [...A.pts, B.tool].map((p) => add2(p, [-3.6, -2.3]));
    return Math.abs(pr - tr) < 0.04 && R[2]! >= 0.2 && Math.abs(B.S[2]! - A.S[2]!) > 0.1 && Math.abs(B.S[2]! - tr) > 0.2 && Math.abs(A.S[2]! - tr) > 0.2
      && pts.every((p) => p[0] > -4.8 && p[0] < 0.4 && p[1] > -2.8 && p[1] < 2.8);
  }),
  scene: (i) => {
    const { A, B } = ndS(i), sh: V2 = [-3.6, -2.3], P2 = (p: V2) => c2(add2(p, sh));
    return scene2([-5, -3, 5, 3],
      { k: 'arm', pts: A.pts.map(P2), role: 'given', width: 10 },
      seg(P2(A.pts[3]!), P2(B.tool), 'fixed', 2, true),
      fr({ t: A.a, x: P2(A.tool)[0], y: P2(A.tool)[1] }, 'given', 'A', 0.5), fr({ t: A.a, x: P2(B.tool)[0], y: P2(B.tool)[1] }, 'accent', 'B', 0.5),
      txt([2.6, 2.3], `σ(J_A): ${ndRound(A.S).map((s) => n(s, 1)).join(', ')}`, 18),
      txt([2.6, 1.4], `σ_min(J_B) = ${n(B.S[2]!, 1)}`, 18, 'fixed'),
      txt([2.6, 0.3], '|det J_B| = ?', 22, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.1, start: 0, display: 'slider' }),
  truth: ndT,
  tolerance: 0.11,
  reveal: (i) => [truthText([2.6, -0.6], `|det J_B| = ${n(ndT(i), 1)}`, 20)],
  hints: () => [
    [box([2.6, 2.3], 4.6, 0.7)],
    [note([2.6, -0.6], 'J_B = Ad_h J_A', 16)],
    [note([2.6, -1.3], 'det Ad_h = 1', 16)],
    [note([2.6, -2.0], '|det J| = σ₁σ₂σ₃', 16)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - ndS(i).B.S[2]!) < 0.06, hint: () => [note([2.6, -2.6], 'σ_min depends on the frame', 15)] },
    { test: (p, i) => Math.abs(p - ndS(i).A.S[2]!) < 0.06, hint: () => [note([2.6, -2.6], 'use all three σ’s', 15)] },
  ],
}));

// Which manipulability measures are frame-free.
const WP_POOL: [string, boolean][] = [['|det J|', true], ['σ₁σ₂σ₃', true], ['det JᵀJ', true], ['σ_min', false], ['σ_max / σ_min', false], ['σ_max', false], ['trace JᵀJ', false]];
const WP_Q = [35 * DEG, 70 * DEG, -40 * DEG], WP_OFF: V2 = [1.0, 0.6];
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
  reveal: ({ ks }) => [truthText([2.6, -0.6], pickMarks(ks.map((k) => WP_POOL[k]![1])), 18)],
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
  reveal: (i) => { const { X, L } = mlBest(i); return [poly([i.A, X, i.B], 'truth', 3), truthPoint(X, 'X'), truthText([0.6, 2.7], `L_M = ${n(L)}`, 18)]; },
  hints: (i) => {
    const { Bm } = mlBest(i);
    return [
      [seg(mlAt(i, -4.6), mlAt(i, 4.6), 'hint', 5)],
      [note([0.6, 2.1], 'path A → axis 2 → B', 15)],
      [note([0.6, 1.5], 'mirror B in axis 2', 15)],
      [mark(Bm, 'B′'), seg(i.B, Bm, 'hint', 1.5, true)],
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
const hpVals = (i: HP) => [i.l1 + i.l2, hpD(i), i.l1 + i.l2 + i.l3];
P.push(defineProbe<HP, number>({
  id: 'lie.manipulator-length/home-pose', concept: 'lie.manipulator-length', pattern: 'pick-picture', prompt: 'New home pose B: pick its L_M.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ l1: r.pick([1.5, 1.8, 2]), l2: r.pick([1.2, 1.5]), l3: r.pick([0.5, 0.6]), qB: [r.pick([60, 75, 90]) * DEG, r.pick([-110, -95, 100]) * DEG, r.pick([-30, 40]) * DEG], ord: r.shuffle([0, 1, 2]) }), (i) => {
    const pts = hpPts(HP_B, i.qB, [i.l1, i.l2, i.l3]), v = hpVals(i);
    return pts.every((p) => p[0] > -0.6 && p[0] < 4.8 && p[1] > -2.8 && p[1] < 1.6) && Math.abs(v[1]! - v[0]!) > 0.4;
  }),
  scene: (i) => {
    const L = [i.l1, i.l2, i.l3], pa = hpPts(HP_A, [0, 0, 0], L), pb = hpPts(HP_B, i.qB, L);
    return scene2([-5, -3, 5, 3],
      seg([-0.3, -2.9], [-0.3, 2.9], 'fixed', 1, true),
      { k: 'arm', pts: pa, role: 'given', width: 9 },
      txt([-2.6, 0.2], 'home A', 16), txt([-2.6, 2.4], `L_M = ${n(i.l1 + i.l2)}`, 18),
      txt(c2(add2(mul2(add2(pa[0]!, pa[1]!), 0.5), [0, -0.45])), `l₁ = ${n(i.l1)}`, 14, 'fixed'),
      txt(c2(add2(mul2(add2(pa[1]!, pa[2]!), 0.5), [0, -0.45])), `l₂ = ${n(i.l2)}`, 14, 'fixed'),
      { k: 'arm', pts: pb, role: 'accent', width: 9 },
      seg(pb[0]!, pb[2]!, 'fixed', 1.5, true), txt(c2(add2(mul2(add2(pb[0]!, pb[2]!), 0.5), [0.55, -0.2])), `d = ${n(hpD(i))}`, 14, 'fixed'),
      txt([2.6, 2.4], 'home B', 16, 'accent'),
      txt([-2.6, 1.6], 'axes ⊥ page', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(`L_M = ${n(hpVals(i)[k]!)}`, 22)) }),
  truth: (i) => i.ord.indexOf(0),
  reveal: (i) => [truthText([2.6, 1.8], `L_M = ${n(i.l1 + i.l2)}`, 18)],
  hints: (i) => {
    const pb = hpPts(HP_B, i.qB, [i.l1, i.l2, i.l3]);
    return [
      [ring(pb[1]!, 0.4)],
      [note([2.6, 1.8], 'L_M joins the axes', 15)],
      [note([2.6, 1.2], 'axis gaps fixed', 15)],
      [seg(pb[0]!, pb[1]!, 'hint', 4), seg(pb[1]!, pb[2]!, 'hint', 4)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ord[p] === 1, hint: () => [note([-2.6, -2.6], 'reach is not L_M', 15)] },
    { test: (p, i) => i.ord[p] === 2, hint: () => [note([-2.6, -2.6], 'the tool adds no axis', 15)] },
  ],
}));

// ═════════════ lie.work-volume ═════════════
// V_M ≤ (4/3)π L_M³ · vol SO(3): L_M enters cubed.
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.work-volume/scale-factor', concept: 'lie.work-volume', pattern: 'set-value', prompt: 'Scale L_M: set the bound’s factor.', difficulty: 2,
  promptFor: ({ k }) => (k === 2 ? 'Double L_M: set the bound’s factor.' : 'Triple L_M: set the bound’s factor.'),
  generate: (r) => ({ k: r.pick([2, 3]) }),
  scene: ({ k }) => {
    const R = k === 2 ? 1.2 : 0.85, C: V2 = [-2.2, -0.2];
    return scene2([-5, -3, 5, 3],
      circ(C, R, 'given', 2, false, true), circ(C, k * R, 'accent', 2, true),
      seg(C, c2(add2(C, [R, 0])), 'given', 2), txt(c2(add2(C, [R / 2, 0.3])), 'L_M', 14),
      seg(C, c2(add2(C, mul2(u2(-60 * DEG), k * R))), 'accent', 2, true), txt(c2(add2(C, mul2(u2(-60 * DEG), k * R + 0.35))), `${k} L_M`, 14, 'accent'),
      txt([2.7, 2.2], 'V_M ≤ (4/3)π L_{M}³ · vol SO(3)', 16),
      txt([2.7, 1.0], `L_M → ${k} L_M`, 20, 'accent'),
      txt([2.7, 0.0], 'bound × ?', 22, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, start: 1, display: 'slider' }),
  truth: ({ k }) => k ** 3,
  reveal: ({ k }) => [truthText([2.7, -1.0], `× ${k ** 3}`, 24)],
  hints: () => [
    [box([2.7, 2.2], 4.8, 0.7)],
    [note([2.7, -1.0], 'only L_M changes', 15)],
    [note([2.7, -1.7], 'SO(3) part fixed', 15)],
    [note([2.7, -2.4], 'L_M enters cubed', 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([-2.2, 2.6], 'volume: length cubed', 15)] },
    { test: (p, { k }) => p === k * k, hint: () => [note([-2.2, 2.6], 'cube, not square', 15)] },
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

// Equal total length, elbow at different places: the midpoint elbow leaves no hole, so the most volume.
const BA_F = [0.5, 0.2, 0.3, 0.7, 0.8, 0.9];
const baCard = (f: number): Scene2 => {
  const l1 = 3 * f, e = c2(mul2(u2(75 * DEG), l1)), w = c2(add2(e, mul2(u2(10 * DEG), 3 - l1)));
  return card([-1.0, -0.6, 3.4, 3.3], arcR([0, 0], 3, 0, PI / 2, 'fixed', true),
    { k: 'arm', pts: [[0, 0], e, w], role: 'accent', width: 8 },
    txt([1.9, -0.3], `l₁ = ${n(l1, 1)}, l₂ = ${n(3 - l1, 1)}`, 13, 'fixed'));
};
P.push(defineProbe<{ fs: number[] }, number>({
  id: 'lie.optimal-6r-design/best-arm', concept: 'lie.optimal-6r-design', pattern: 'pick-picture', prompt: 'Which arm has the largest work volume?', difficulty: 3,
  generate: (r) => ({ fs: r.shuffle([0.5, ...r.shuffle(BA_F.slice(1)).slice(0, 3)]) }),
  scene: () => scene2([-5, -3, 5, 3],
    circ([-2.6, 0], 2.2, 'fixed', 2, true), pt([-2.6, 0], 'given', 'base', 6), seg([-2.6, 0], [-0.4, 0], 'given', 2), txt([-1.5, -0.35], 'L = 3', 15),
    txt([2.3, 1.6], 'same total length', 17),
    txt([2.3, 0.8], 'wrist: any orientation', 15, 'fixed'),
    txt([2.3, -0.4], 'largest volume?', 20, 'accent')),
  widget: ({ fs }) => ({ k: 'choice', options: fs.map(baCard), tall: true }),
  truth: ({ fs }) => fs.indexOf(0.5),
  reveal: () => [truthText([2.3, -1.4], 'l₁ = l₂: no hole', 18)],
  hints: () => [
    [box([2.3, -0.4], 3.6, 0.8)],
    [note([2.3, -1.4], 'reach: |l₁ − l₂| to L', 15)],
    [note([2.3, -2.0], 'a hole costs volume', 15)],
    [note([2.3, -2.6], 'close the hole', 15)],
  ],
  misconceptions: [{ test: (p, { fs }) => fs[p] !== 0.5, hint: () => [note([-2.6, 2.6], 'a hole near the base', 15)] }],
}));

void [cross, dot, norm, mul, mulV, homog, rotZ, rotX, rotY, identity, det, svd, hat, angleDiff, nudge3, cmp, org, add3, sc3, S3, perp, cr2, unit2];
