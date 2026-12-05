// Rigid body motion, part 1: bodies, motions, points vs vectors, rigid maps, frames, rotation
// matrices, SO(3), the hat map, spinning points and e^(ω̂θ). Every probe is a picture you
// predict into: where a frame lands, where a point is carried, which way an axis turns.
import {
  defineProbe, scene2, scene3, ring, nudge, note, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Rng, type Role, type Scene2, type Scene3, type Pose2,
} from '../kit.ts';
import {
  add, sub, scale, dot, norm, normalize, cross, angleBetween, dist, homog, rotX, rotY, rotZ, mul, mulV,
  transpose, identity, det, hat, expSO3, logSO3, rotOf, transOf, wrap, angleDiff, rotationAngle, type Mat,
} from '@crucible/math';

// ═════════════ small helpers (local to this layer) ═════════════
type View = readonly [number, number, number, number];
type Ax = 'x' | 'y' | 'z';
const P2 = (x: readonly number[]): V2 => [x[0]!, x[1]!];
const P3 = (x: readonly number[]): V3 => [x[0]!, x[1]!, x[2]!];
const gridEl: El2 = { k: 'grid', step: 1, role: 'fixed' };
const G = (view: View, ...els: (El2 | false | null | undefined)[]) => scene2(view, gridEl, ...els);
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const seg = (a: V2, b: V2, role: Role = 'hint', dash = false, width = 2): El2 => ({ k: 'segment', a, b, role, dash, width });
const poly = (pts: readonly V2[], role: Role, fill = false, closed = true, width = 2): El2 => ({ k: 'polyline', pts, role, fill, closed, width });
const txt = (at: V2, text: string, role: Role = 'given', size = 18): El2 => ({ k: 'text', at, text, role, size });
const dot2 = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const rot2v = (deg: number, p: readonly number[]): V2 => { const c = Math.cos(deg * DEG), s = Math.sin(deg * DEG); return [c * p[0]! - s * p[1]!, s * p[0]! + c * p[1]!]; };
const dir2 = (deg: number): V2 => [Math.cos(deg * DEG), Math.sin(deg * DEG)];
const add2 = (a: readonly number[], b: readonly number[]): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub2 = (a: readonly number[], b: readonly number[]): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const sc2 = (a: readonly number[], s: number): V2 => [a[0]! * s, a[1]! * s];
const fmtV = (v: readonly number[]) => `(${v.map((x) => n(x)).join(', ')})`;
const sgnDeg = (d: number) => `${d > 0 ? '+' : d < 0 ? '−' : ''}${Math.abs(d)}°`;
const inView = (p: readonly number[], v: View, pad = 0.4) => p[0]! >= v[0] + pad && p[0]! <= v[2] - pad && p[1]! >= v[1] + pad && p[1]! <= v[3] - pad;
/** A pose maps a body-frame point into the plane. */
const at2 = (g: Pose2, p: readonly number[]): V2 => add2([g.x, g.y], rot2v(g.t / DEG, p));
const bodyEl = (pose: Pose2, shape: readonly V2[], role: Role = 'given', opacity?: number, dash?: boolean): El2 => ({ k: 'body', pose, shape, role, ...(opacity !== undefined ? { opacity } : {}), ...(dash ? { dash } : {}) });
const frame2 = (pose: Pose2, role: Role = 'given', label?: string, len = 1, opacity?: number): El2 => ({ k: 'frame', pose, role, len, ...(label ? { label } : {}), ...(opacity !== undefined ? { opacity } : {}) });
/** H3 bracket in the plane: a 2h × 2h amber box that holds the answer, never centred on it. */
const zone = (t: readonly number[], h = 1): El2 => {
  const ox = Math.round(t[0]! * 2) % 2 === 0 ? 0.4 : -0.4, oy = Math.round(t[1]! * 2) % 2 === 0 ? -0.4 : 0.4;
  const c: V2 = [t[0]! + ox * h, t[1]! + oy * h];
  return poly([[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h]], 'hint', true);
};
/** Points on a circular arc from angle a0 (deg) sweeping `span` degrees. */
const arcPts = (c: readonly number[], r: number, a0: number, span: number, k = 24): V2[] =>
  Array.from({ length: k + 1 }, (_, i) => add2(c, sc2(dir2(a0 + (span * i) / k), r)));
/** A curved turn arrow around c (for "turns by …" pictures). */
const turnArrow = (c: readonly number[], r: number, a0: number, span: number, role: Role = 'given', label?: string): El2[] => {
  const pts = arcPts(c, r, a0, span * 0.9);
  const end = add2(c, sc2(dir2(a0 + span), r));
  return [poly(pts, role, false, false, 2), arr(pts[pts.length - 1]!, end, role, label, 2)];
};
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];

// Picture panels for pick / choice probes: the main stage shows every panel, each card one panel.
type Pic = (o: V2, s: number) => El2[];
const T = (o: V2, s: number, p: readonly number[]): V2 => [o[0] + s * p[0]!, o[1] + s * p[1]!];
const panelO = (N: number): V2[] => Array.from({ length: N }, (_, k): V2 => [(k - (N - 1) / 2) * 7, 0]);
const panelScene = (pics: Pic[], tags: string[], s = 1, extra: El2[] = []): Scene2 => {
  const O = panelO(pics.length), H = pics.length * 3.5 + 0.1;
  return scene2([-H, -4.3, H, 4.3],
    ...pics.flatMap((pic, k) => [
      poly(rectPts(O[k]![0] - 3.15, -3.15, O[k]![0] + 3.15, 3.15), 'fixed', false, true, 1),
      txt([O[k]![0] - 2.6, 2.7], tags[k]!, 'given', tags[k]!.length > 1 ? 15 : 18),
      ...pic(O[k]!, s),
    ]), ...extra);
};
const miniScene = (pic: Pic): Scene2 => scene2([-3.2, -3.2, 3.2, 3.2], ...pic([0, 0], 1));
const panelGrid = (o: V2, s: number): El2[] => [-2, -1, 0, 1, 2].flatMap((k): El2[] => [
  { ...seg(T(o, s, [k, -2.9]), T(o, s, [k, 2.9]), 'fixed', false, 0.8), opacity: 0.35 }, { ...seg(T(o, s, [-2.9, k]), T(o, s, [2.9, k]), 'fixed', false, 0.8), opacity: 0.35 },
]);
const ABCD = ['A', 'B', 'C', 'D'];

// 3D helpers
const O3: V3 = [0, 0, 0];
const ar3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const pt3 = (at: V3, role: Role = 'given', label?: string, size = 0.08): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
const seg3 = (a: V3, b: V3, role: Role = 'hint', dash = false): El3 => ({ k: 'segment3', a, b, role, dash });
const path3 = (pts: readonly V3[], role: Role = 'hint', closed = false): El3 => ({ k: 'path3', pts, role, closed });
const t3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
const floor3 = (size = 5): El3 => ({ k: 'floor', size, step: 0.5 });
const add3 = (a: readonly number[], b: readonly number[]): V3 => P3(add(a, b));
const sc3 = (a: readonly number[], s: number): V3 => P3(scale(a, s));
const AXV: Record<Ax, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const axisRot = (ax: Ax, deg: number): Mat => (ax === 'x' ? rotX(deg * DEG) : ax === 'y' ? rotY(deg * DEG) : rotZ(deg * DEG));
/** Fixed-axis turns applied in order (the first one acts first): R = R_k ⋯ R_1. */
const turns = (ts: readonly (readonly [Ax, number])[]): Mat => ts.reduce<Mat>((R, [ax, d]) => mul(axisRot(ax, d), R), identity(3));
const clean = (M: Mat): Mat => M.map((r) => r.map((x) => (Math.abs(x - Math.round(x)) < 1e-9 ? Math.round(x) + 0 : x)));
const colsOf = (R: Mat): V3[] => [0, 1, 2].map((j) => P3([R[0]![j]!, R[1]![j]!, R[2]![j]!]));
const I3: Mat = identity(3);
const pose3 = (R: Mat, p: readonly number[] = O3): Mat => homog(R, p);
/** A 3D frame with its axis letters at the tips (letters in the frame's role colour). */
const frame3 = (R: Mat, o: V3 = O3, role: Role = 'given', name?: string, len = 1, letters = true, prime = ''): El3[] => [
  { k: 'frame3', g: pose3(R, o), len, role, ...(name ? { label: name } : {}) },
  ...(letters ? colsOf(R).map((c, j) => t3(add3(o, sc3(c, len * 1.12)), `${'xyz'[j]}${prime}`, role === 'given' ? (['x', 'y', 'z'] as const)[j]! : role)) : []),
];
/** Three coloured arrows (used where a frame may be left-handed or skewed). */
const triad = (cols: readonly (readonly number[])[], o: V3 = O3, len = 1, prime = '', role?: Role): El3[] =>
  cols.flatMap((c, j) => [ar3(o, add3(o, sc3(c, len)), role ?? (['x', 'y', 'z'] as const)[j]!, undefined, 3), t3(add3(o, sc3(c, len * 1.15)), `${'xyz'[j]}${prime}`, role ?? (['x', 'y', 'z'] as const)[j]!)]);
/** The arc that curls from direction a to direction b (radius r, about their common normal). */
function curl3(a: readonly number[], b: readonly number[], r = 0.9, steps = 14, o: V3 = O3): V3[] {
  const ua = normalize(a), nb = normalize(sub(b, scale(ua, dot(b, ua)))), th = angleBetween(a, b);
  return Array.from({ length: steps + 1 }, (_, i) => add3(o, add(scale(ua, r * Math.cos((th * i) / steps)), scale(nb, r * Math.sin((th * i) / steps)))));
}
/** A spin marker: a ¾ circle about the axis `w` through c, with an arrowhead showing the sense. */
function spin3(c: V3, w: readonly number[], r = 0.45, role: Role = 'accent', span = 270): El3[] {
  const u = normalize(w), a = normalize(Math.abs(u[2]!) < 0.9 ? cross(u, [0, 0, 1]) : cross(u, [1, 0, 0])), b = cross(u, a);
  const at = (deg: number) => add3(c, add(scale(a, r * Math.cos(deg * DEG)), scale(b, r * Math.sin(deg * DEG))));
  const pts = Array.from({ length: 19 }, (_, i) => at((span * i) / 18 - 8));
  return [path3(pts.slice(0, -1), role), ar3(pts[pts.length - 3]!, pts[pts.length - 1]!, role, undefined, 2)];
}
/** H3 bracket in space: a faint amber box that holds the answer, off-centre. */
const zone3 = (t: readonly number[], h = 0.6): El3 => ({ k: 'box3', g: homog(I3, [t[0]! + h * 0.35, t[1]! - h * 0.35, t[2]! + h * 0.3]), half: [h, h, h], role: 'hint', opacity: 0.12 });
const near3 = (a: readonly number[], b: readonly number[], tol = 0.25) => dist(a, b) <= tol;
/** Fixed frame axes, drawn thin, lettered. */
const axes3 = (L = 2.2, role: Role = 'fixed'): El3[] => [
  ar3(O3, [L, 0, 0], role, undefined, 1.5), t3([L + 0.15, 0, 0], 'x', 'x'),
  ar3(O3, [0, L, 0], role, undefined, 1.5), t3([0, L + 0.15, 0], 'y', 'y'),
  ar3(O3, [0, 0, L * 0.85], role, undefined, 1.5), t3([0, 0, L * 0.85 + 0.15], 'z', 'z'),
];
const VIEW3 = { distance: 7, target: [0, 0, 0.3] as V3 };

// ───────────── matrices drawn in world units (so hints can point at cells) ─────────────
const CW = 0.8, CH = 0.62;
const cellC = (at: V2, i: number, j: number, w = CW, h = CH): V2 => [at[0] + (j + 0.5) * w, at[1] - (i + 0.5) * h];
function mx(M: readonly (readonly (number | string)[])[], at: V2, o: { role?: Role; w?: number; h?: number; size?: number; cell?: (i: number, j: number) => Role | undefined } = {}): El2[] {
  const w = o.w ?? CW, h = o.h ?? CH, R = M.length, C = M[0]!.length, role = o.role ?? 'given';
  const [x0, y0] = at, x1 = x0 + C * w, y1 = y0 - R * h, t = 0.13;
  const els: El2[] = [
    { k: 'polyline', pts: [[x0 + t, y0], [x0, y0], [x0, y1], [x0 + t, y1]], role, width: 2 },
    { k: 'polyline', pts: [[x1 - t, y0], [x1, y0], [x1, y1], [x1 - t, y1]], role, width: 2 },
  ];
  M.forEach((row, i) => row.forEach((v, j) => els.push({ k: 'text', at: cellC(at, i, j, w, h), text: typeof v === 'number' ? n(Math.abs(v) < 1e-9 ? 0 : v) : v, role: o.cell?.(i, j) ?? role, size: o.size ?? 20 })));
  return els;
}
const cellBox = (at: V2, i0: number, j0: number, i1: number, j1: number, w = CW, h = CH): El2 =>
  poly(rectPts(at[0] + j0 * w + 0.05, at[1] - (i1 + 1) * h + 0.03, at[0] + (j1 + 1) * w - 0.05, at[1] - i0 * h - 0.03), 'hint');
/** Angle between two rotations; and the largest entry gap between two matrices. */
const rotDist = (A: Mat, B: Mat) => rotationAngle(mul(transpose(A), B));
const rotDist3 = (A: Mat, B: Mat) => Math.max(...A.flatMap((r, i) => r.map((x, j) => Math.abs(x - B[i]![j]!))));
/** Round a matrix to two decimals for display. */
const r2 = (M: Mat): number[][] => M.map((r) => r.map((x) => Math.round(x * 100) / 100 + 0));

// ═════════════ rigid.rigid-body ═════════════
// P1: two dots are d apart; after a move only A is shown — place B anywhere it could be.
type RbDotI = { d: number; A: V2; B: V2; A2: V2; phi: number };
const RB_VIEW: View = [-8, -4.5, 8, 4.5];
const rbDot = defineProbe<RbDotI, V2>({
  id: 'rigid.rigid-body/where-b', concept: 'rigid.rigid-body', pattern: 'place-point', prompt: 'After the move, where could B be?', difficulty: 1,
  generate: (r) => {
    const d = r.pick([2, 2.5, 3]), A: V2 = [-5.5, r.int(-1, 1)], B = add2(A, sc2(dir2(r.pick([20, 45, 70, -30])), d));
    const A2: V2 = [r.int(2, 4), r.int(-1, 1)];
    // the "actual" B′: pointing down-right so that a far-off guess is clearly off the circle
    return { d, A, B, A2, phi: r.pick([-20, -35, -50, -65]) };
  },
  scene: ({ d, A, B, A2 }) => G(RB_VIEW,
    txt([-5, 3.9], 'before', 'given', 16), txt([3, 3.9], 'after', 'given', 16),
    poly([add2(A, [-0.7, -0.6]), add2(B, [0.6, -0.5]), add2(B, [0.5, 0.7]), add2(A, [-0.6, 0.7])], 'fixed', true, true, 1.5),
    seg(A, B, 'given', true, 2), txt(add2(sc2(add2(A, B), 0.5), [-0.35, 0.4]), n(d), 'accent', 18),
    dot2(A, 'given', 'A', 7), dot2(B, 'given', 'B', 7),
    dot2(A2, 'given', 'A′', 7)),
  widget: ({ A2 }) => ({ k: 'point', start: add2(A2, [0.5, 0.6]), snap: 0.1 }),
  truth: ({ d, A2, phi }) => add2(A2, sc2(dir2(phi), d)),
  judge: (p, { d, A2 }) => { const e = Math.abs(dist(p, A2) - d); return { ok: e <= 0.2, err: e }; },
  reveal: ({ d, A2, phi }) => [{ k: 'circle', c: A2, r: d, role: 'truth' }, truthPoint(add2(A2, sc2(dir2(phi), d)), 'B′'), truthText(add2(A2, [0, d + 0.45]), 'every B′', 15)],
  hints: ({ d, A, A2 }) => [
    [ring(A2, 0.4), ring(A, 0.4)],
    [0, 90, 180, 270].map((a) => nudge(add2(A2, sc2(dir2(a + 45), 0.3)), add2(A2, sc2(dir2(a + 45), 1.1)))).concat([note(add2(A2, [0, 1.5]), `${n(d)} any way`, 15)]),
    [{ k: 'circle', c: A2, r: d - 0.5, role: 'hint', dash: true }, { k: 'circle', c: A2, r: d + 0.5, role: 'hint', dash: true }],
    [seg(A2, add2(A2, [0, -(d - 0.5)]), 'hint', false, 2.5), ...Array.from({ length: Math.floor(d - 0.5) }, (_, k) => mark(add2(A2, [0, -(k + 1)]))), note(add2(A2, [1.1, -d / 2]), 'keep going', 14)],
  ],
  misconceptions: [
    { test: (p, { B }) => dist(p, B) < 0.4, hint: ({ A2 }) => [note(add2(A2, [0, -3.9]), 'B moves too', 15)] },
    { test: (p, { d, A }) => Math.abs(dist(p, A) - d) < 0.25, hint: ({ A2 }) => [note(add2(A2, [0, -3.9]), 'measure from A′', 15)] },
  ],
});

// P2: which after-pictures of a triangle body could come from a rigid move?
const TRI: V2[] = ([[-1.4, -0.9], [1.4, -0.9], [-1.4, 0.9]] as V2[]).map((p) => sc2(add2(p, [0.47, 0.3]), 1.15));
type RbKind = 'turn' | 'turn2' | 'stretch' | 'shrink' | 'pull' | 'shear';
const rbShape = (k: RbKind, rot: number): V2[] => {
  const base = TRI.map((p): V2 => k === 'stretch' ? [p[0] * 1.45, p[1]] : k === 'shrink' ? sc2(p, 0.62) : k === 'shear' ? [p[0] + 0.8 * p[1], p[1]] : p);
  if (k === 'pull') base[2] = add2(base[2]!, [-0.9, 0.7]);
  return base.map((p) => rot2v(rot, p));
};
type RbPickI = { kinds: RbKind[]; rots: number[] };
const rbPic = (k: RbKind, rot: number): Pic => (o, s) => [...panelGrid(o, s), poly(rbShape(k, rot).map((p) => T(o, s, p)), 'accent', true, true, 2.5)];
const rbStartPic: Pic = (o, s) => [...panelGrid(o, s), poly(TRI.map((p) => T(o, s, p)), 'given', true, true, 2.5)];
const rbPick = defineProbe<RbPickI, number[]>({
  id: 'rigid.rigid-body/pick-after', concept: 'rigid.rigid-body', pattern: 'pick-picture', prompt: 'Pick every picture a rigid move allows.', difficulty: 2,
  generate: (r) => {
    const good = r.pick([1, 2]);
    const bad = r.shuffle<RbKind>(['stretch', 'shrink', 'pull', 'shear']).slice(0, 4 - good);
    const kinds = r.shuffle<RbKind>([...(['turn', 'turn2'] as RbKind[]).slice(0, good), ...bad]);
    return { kinds, rots: kinds.map(() => r.pick([35, 70, 110, 160, -50, -100])) };
  },
  scene: ({ kinds, rots }) => panelScene([rbStartPic, ...kinds.map((k, j) => rbPic(k, rots[j]!))], ['start', ...ABCD], 0.95),
  widget: ({ kinds, rots }) => ({ k: 'pick', options: kinds.map((k, j) => miniScene(rbPic(k, rots[j]!))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (k === 'turn' || k === 'turn2' ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j) => (k === 'turn' || k === 'turn2' ? [poly(rectPts(panelO(5)[j + 1]![0] - 3.15, -3.15, panelO(5)[j + 1]![0] + 3.15, 3.15), 'truth', false, true, 4)] : [])),
  hints: ({ kinds, rots }) => {
    const O = panelO(5), s = 0.95;
    return [
      [ring(T(O[0]!, s, sc2(add2(TRI[1]!, TRI[2]!), 0.5)), 0.5)],
      [note([0, 3.75], 'sides keep lengths', 15)],
      O.map((o) => seg(T(o, s, [-2.6, -2.75]), T(o, s, [-2.6 + dist(TRI[1]!, TRI[2]!), -2.75]), 'hint', false, 3)).concat([note([O[0]![0], -3.75], 'longest side', 14)]),
      kinds.map((k, j): El2 => { const p = rbShape(k, rots[j]!), tri = TRI.map((q) => add2(p[0]!, rot2v(rots[j]!, sub2(q, TRI[0]!)))); return { ...poly(tri.map((q) => T(O[j + 1]!, s, q)), 'hint', false, true, 2), dash: true }; }),
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'shrink'), hint: () => [note([0, -3.75], 'size must match', 15)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'shear' || kinds[j] === 'stretch'), hint: () => [note([0, -3.75], 'lengths changed there', 15)] },
  ],
});

// P3: dots before and after a rigid move; set the distance a rigid move keeps.
type RbKeepI = { A: V2; B: V2; C: V2; rot: number; shift: V2 };
const RBK_VIEW: View = [-9, -4.5, 9, 4.5];
const rbKeep = defineProbe<RbKeepI, number>({
  id: 'rigid.rigid-body/kept-distance', concept: 'rigid.rigid-body', pattern: 'set-value', prompt: 'How far apart are B′ and C′?', difficulty: 2,
  generate: (r) => {
    const legs = r.pick<V2>([[3, 4], [4, 3], [2, 3], [3, 2], [1, 4], [4, 1], [3, 3], [2, 4]]);
    const sx = r.sign(), B0: V2 = [sx < 0 ? legs[0] : 0, 0], C0 = add2(B0, [sx * legs[0], legs[1]]);
    const A1: V2 = sx > 0 ? [r.int(-1, 0), legs[1] + 1] : [legs[0] + r.int(0, 1), legs[1] + 1];
    const m = sc2(add2(add2(A1, B0), C0), 1 / 3), off: V2 = [Math.round(-4.5 - m[0]), Math.round(-m[1])];
    return { A: add2(A1, off), B: add2(B0, off), C: add2(C0, off), rot: r.pick([25, 40, 115, -35, -70, 150]), shift: [0, 0] };
  },
  scene: ({ A, B, C, rot, shift }) => {
    const m = sc2(add2(add2(A, B), C), 1 / 3), g = (p: V2) => add2(add2([4.5, 0], shift), rot2v(rot, sub2(p, m)));
    return G(RBK_VIEW,
      txt([-4.5, 4.0], 'before', 'given', 16), txt([4.5, 4.0], 'after', 'given', 16),
      poly([A, B, C], 'fixed', true, true, 1), poly([g(A), g(B), g(C)], 'fixed', true, true, 1),
      seg(g(B), g(C), 'accent', true, 2.5), txt(add2(sc2(add2(g(B), g(C)), 0.5), [0.4, 0.4]), '?', 'accent', 22),
      dot2(A, 'given', 'A', 7), dot2(B, 'given', 'B', 7), dot2(C, 'given', 'C', 7),
      dot2(g(A), 'given', 'A′', 7), dot2(g(B), 'given', 'B′', 7), dot2(g(C), 'given', 'C′', 7));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ B, C }) => dist(B, C),
  tolerance: 0.15,
  reveal: ({ B, C }) => [seg(B, C, 'truth', false, 3), truthText(add2(sc2(add2(B, C), 0.5), [-0.6, 0.3]), n(dist(B, C)), 18)],
  hints: ({ B, C }) => {
    const L = dist(B, C);
    return [
      [ring(B, 0.4), ring(C, 0.4)],
      [note([-4.5, -3.9], 'same as before', 15)],
      [note([-4.5, 3.3], `between ${Math.floor(L)} and ${Math.floor(L) + 1}`, 15)],
      [seg(B, [C[0], B[1]], 'hint', false, 3), seg([C[0], B[1]], C, 'hint', false, 3),
        note(add2(sc2(add2(B, [C[0], B[1]]), 0.5), [0, -0.45]), n(Math.abs(C[0] - B[0])), 15), note(add2(sc2(add2([C[0], B[1]], C), 0.5), [0.45, 0]), n(C[1] - B[1]), 15)],
    ];
  },
  misconceptions: [
    { test: (p, { B, C }) => Math.abs(p - (Math.abs(C[0] - B[0]) + Math.abs(C[1] - B[1]))) < 0.15, hint: () => [note([-4.5, -3.3], 'slant, not a + b', 15)] },
    { test: (p, { A, B }) => Math.abs(p - dist(A, B)) < 0.15, hint: () => [note([-4.5, -3.3], 'B to C, not A', 15)] },
  ],
});

// ═════════════ rigid.rigid-motion ═════════════
const BOAT: V2[] = [[-1, -0.55], [0.7, -0.55], [1.4, 0], [0.7, 0.55], [-1, 0.55]];
const NOSE: V2 = [1.4, 0];
type RmHalfI = { th0: number; dth: number; p0: V2; p1: V2 };
const RMH_VIEW: View = [-7, -4.5, 7, 4.5];
const poseAt = ({ th0, dth, p0, p1 }: RmHalfI, t: number): Pose2 => ({ t: (th0 + dth * t) * DEG, x: p0[0] + (p1[0] - p0[0]) * t, y: p0[1] + (p1[1] - p0[1]) * t });
const rmHalf = defineProbe<RmHalfI, V2>({
  id: 'rigid.rigid-motion/halfway', concept: 'rigid.rigid-motion', pattern: 'place-point', prompt: 'Where is the nose at t = 0.5?', difficulty: 2,
  generate: (r) => ({ th0: r.pick([0, 90, -90, 180]), dth: r.pick([90, -90, 180, 120, -120]), p0: [-4, r.int(-2, 2) * 0.5], p1: [r.int(3, 4), r.int(-2, 2) * 0.5] }),
  scene: (i) => {
    const g0 = poseAt(i, 0), g1 = poseAt(i, 1);
    return G(RMH_VIEW,
      seg(i.p0, i.p1, 'fixed', true, 1.5),
      bodyEl(g0, BOAT, 'given'), dot2(at2(g0, NOSE), 'accent', 't = 0', 7),
      bodyEl(g1, BOAT, 'given', 0.35), dot2(at2(g1, NOSE), 'accent', 't = 1', 7),
      ...turnArrow(i.p0, 2.0, i.th0 + 20 * Math.sign(i.dth), i.dth * 0.6, 'fixed', sgnDeg(i.dth)),
      txt([0, 4.0], 'steady slide + turn', 'given', 16));
  },
  widget: ({ p0, p1 }) => ({ k: 'point', start: add2(sc2(add2(p0, p1), 0.5), [0, -2.6]), snap: 0.1 }),
  truth: (i) => at2(poseAt(i, 0.5), NOSE),
  tolerance: 0.25,
  reveal: (i) => [bodyEl(poseAt(i, 0.5), BOAT, 'truth', 0.5), truthPoint(at2(poseAt(i, 0.5), NOSE), 't = 0.5')],
  hints: (i) => {
    const m = poseAt(i, 0.5);
    return [
      [ring([m.x, m.y], 0.4)],
      [note([0, -3.9], `half the turn: ${sgnDeg(i.dth / 2)}`, 15)],
      [mark([m.x, m.y], 'centre'), { k: 'circle', c: [m.x, m.y], r: 1.4, role: 'hint', dash: true }],
      [seg([m.x, m.y], add2([m.x, m.y], sc2(dir2(m.t / DEG), 2.2)), 'hint', true, 2)],
    ];
  },
  misconceptions: [{
    test: (p, i) => dist(p, sc2(add2(at2(poseAt(i, 0), NOSE), at2(poseAt(i, 1), NOSE)), 0.5)) < 0.3,
    hint: () => [note([0, -3.3], 'it turns too', 15)],
  }],
});

// P2: start and end poses are fixed — which in-between movies are rigid?
type RmKind = 'slide' | 'pivot' | 'stretch' | 'shrink' | 'shear';
type RmMovI = { kinds: RmKind[]; dth: number };
const RM_START: Pose2 = { t: 0, x: -1.6, y: -1.5 };
const rmEnd = (dth: number): Pose2 => ({ t: dth * DEG, x: 1.5, y: dth > 0 ? 1.3 : 1.6 });
function rmPoseAt(k: RmKind, dth: number, t: number): Pose2 {
  const a = RM_START, b = rmEnd(dth);
  if (k === 'pivot') {
    // the one turn about a fixed point that carries start to end
    const c0 = Math.cos(dth * DEG), s0 = Math.sin(dth * DEG);
    const M = [[1 - c0, s0], [-s0, 1 - c0]], q = sub2([b.x, b.y], rot2v(dth, [a.x, a.y]));
    const D = M[0]![0]! * M[1]![1]! - M[0]![1]! * M[1]![0]!;
    const c: V2 = [(q[0] * M[1]![1]! - M[0]![1]! * q[1]) / D, (M[0]![0]! * q[1] - M[1]![0]! * q[0]) / D];
    const p = add2(c, rot2v(dth * t, sub2([a.x, a.y], c)));
    return { t: dth * t * DEG, x: p[0], y: p[1] };
  }
  return { t: dth * t * DEG, x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t };
}
const SMALL_BOAT = BOAT.map((p) => sc2(p, 0.7));
const rmShape = (k: RmKind, t: number): V2[] => {
  const bump = Math.sin(PI * t);
  return SMALL_BOAT.map((p): V2 => k === 'stretch' ? [p[0] * (1 + 0.7 * bump), p[1]] : k === 'shrink' ? sc2(p, 1 - 0.45 * bump) : k === 'shear' ? [p[0] + 0.9 * bump * p[1], p[1]] : p);
};
const rmMoviePic = (k: RmKind, dth: number): Pic => (o, s) => [0, 0.25, 0.5, 0.75, 1].map((t): El2 => {
  const g = rmPoseAt(k, dth, t);
  return { ...poly(rmShape(k, t).map((p) => T(o, s, at2(g, p))), t === 0 || t === 1 ? 'given' : 'accent', true, true, t === 0 || t === 1 ? 2.2 : 1.6), opacity: t === 0 || t === 1 ? 1 : 0.85 };
});
const rmMovies = defineProbe<RmMovI, number[]>({
  id: 'rigid.rigid-motion/pick-movies', concept: 'rigid.rigid-motion', pattern: 'pick-picture', prompt: 'Pick every movie that is a rigid motion.', difficulty: 2,
  generate: (r) => {
    const good = r.shuffle<RmKind>(['slide', 'pivot']).slice(0, r.pick([1, 2]));
    const kinds = r.shuffle<RmKind>([...good, ...r.shuffle<RmKind>(['stretch', 'shrink', 'shear']).slice(0, 4 - good.length)]);
    return { kinds, dth: r.pick([90, -90]) };
  },
  scene: ({ kinds, dth }) => panelScene(kinds.map((k) => rmMoviePic(k, dth)), ABCD, 0.95, [txt([0, 3.85], 'five snapshots each', 'given', 15)]),
  widget: ({ kinds, dth }) => ({ k: 'pick', options: kinds.map((k) => miniScene(rmMoviePic(k, dth))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (k === 'slide' || k === 'pivot' ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j) => (k === 'slide' || k === 'pivot' ? [poly(rectPts(panelO(4)[j]![0] - 3.15, -3.15, panelO(4)[j]![0] + 3.15, 3.15), 'truth', false, true, 4)] : [])),
  hints: ({ kinds, dth }) => {
    const O = panelO(4), s = 0.95;
    return [
      O.map((o, j) => { const g = rmPoseAt(kinds[j]!, dth, 0.5); return ring(T(o, s, [g.x, g.y]), 0.8); }),
      [note([0, -3.75], 'shape never changes', 15)],
      [note([0, 3.4], 'check middle shots', 14)],
      O.map((o, j): El2 => { const g = rmPoseAt(kinds[j]!, dth, 0.5); return { ...poly(SMALL_BOAT.map((p) => T(o, s, at2(g, p))), 'hint', false, true, 2), dash: true }; }),
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => !p.some((j) => kinds[j] === 'pivot') && kinds.includes('pivot'), hint: () => [note([0, -3.75], 'curves are fine', 15)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] !== 'slide' && kinds[j] !== 'pivot'), hint: () => [note([0, -3.75], 'that one deforms', 15)] },
  ],
});

// P3: sketch the corner's height while the plate turns and slides sideways.
type RmSkI = { phi0: number; turnsN: number; sgn: 1 | -1 };
const SQ: V2[] = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
const SK_X0 = 1.5, SK_X1 = 9.5;
const rmCorner = ({ phi0, turnsN, sgn }: RmSkI, t: number) => Math.SQRT2 * Math.sin((phi0 + sgn * 360 * turnsN * t) * DEG);
const rmSketch = defineProbe<RmSkI, number[]>({
  id: 'rigid.rigid-motion/corner-height', concept: 'rigid.rigid-motion', pattern: 'sketch-curve', prompt: 'Sketch the corner’s height over time.', difficulty: 3,
  generate: (r) => ({ phi0: r.pick([45, 135, -45, -135]), turnsN: r.pick([0.5, 1]), sgn: r.sign() }),
  scene: (i) => {
    const g0: Pose2 = { t: (i.phi0 - 45) * DEG, x: -7, y: 0 }, g1: Pose2 = { t: (i.phi0 - 45 + i.sgn * 360 * i.turnsN) * DEG, x: -2.5, y: 0 };
    return scene2([-9.5, -3.4, 10.5, 3.4],
      seg([-8.6, 0], [-1, 0], 'fixed', true, 1.2), arr([-6.6, -2.4], [-3, -2.4], 'fixed', 'slides', 2),
      bodyEl(g1, SQ, 'given', 0.25), bodyEl(g0, SQ, 'given'), dot2(at2(g0, [1, 1]), 'accent', 'corner', 7),
      ...turnArrow([-7, 0], 0.55, 90, i.sgn * 300, 'given'), txt([-7, 2.4], `${i.turnsN === 1 ? '1 turn' : '½ turn'} ${i.sgn > 0 ? '↺' : '↻'}`, 'given', 16),
      seg([SK_X0, 0], [SK_X1 + 0.3, 0], 'fixed', false, 1.4), seg([SK_X0, -2.2], [SK_X0, 2.4], 'fixed', false, 1.4),
      txt([SK_X1 + 0.6, -0.4], 't', 'fixed', 14), txt([SK_X0, 2.75], 'height', 'fixed', 14),
      ...[0, 0.5, 1].flatMap((t): El2[] => [seg([SK_X0 + (SK_X1 - SK_X0) * t, -0.1], [SK_X0 + (SK_X1 - SK_X0) * t, 0.1], 'fixed', false, 1.2), txt([SK_X0 + (SK_X1 - SK_X0) * t, -0.45], n(t), 'fixed', 12)]),
      ...[-1, 1].flatMap((y): El2[] => [seg([SK_X0 - 0.1, y], [SK_X0 + 0.1, y], 'fixed', false, 1.2), txt([SK_X0 - 0.45, y], n(y), 'fixed', 12)]),
      seg([-1, 1], [SK_X0 - 0.75, 1], 'fixed', true, 0.8), seg([-1, -1], [SK_X0 - 0.75, -1], 'fixed', true, 0.8));
  },
  widget: () => ({ k: 'sketch', from: SK_X0, to: SK_X1, samples: 25, yMin: -2, yMax: 2 }),
  truth: (i) => Array.from({ length: 25 }, (_, k) => rmCorner(i, k / 24)),
  reveal: (i) => [{ k: 'param', f: (s) => [SK_X0 + (SK_X1 - SK_X0) * s, rmCorner(i, s)], from: 0, to: 1, role: 'truth', width: 3 }],
  hints: (i) => {
    const X = (t: number) => SK_X0 + (SK_X1 - SK_X0) * t, y0 = rmCorner(i, 0);
    return [
      [ring(at2({ t: (i.phi0 - 45) * DEG, x: -7, y: 0 }, [1, 1]), 0.4)],
      [note([-5, -3.0], 'sliding never lifts', 14)],
      [mark([X(0), y0], 'start'), mark([X(1), rmCorner(i, 1)], 'end')],
      [mark([X(0.25), rmCorner(i, 0.25)]), seg([X(0.25), 0], [X(0.25), rmCorner(i, 0.25)], 'hint', true, 1.5)],
    ];
  },
  misconceptions: [{
    test: (p, i) => Math.sqrt(p.reduce((s, y, k) => s + (y - rmCorner({ ...i, sgn: (-i.sgn) as 1 | -1 }, k / 24)) ** 2, 0) / p.length) < 0.4,
    hint: (i) => [note([-5, -3.0], i.sgn > 0 ? 'it turns ↺' : 'it turns ↻', 15)],
  }],
});

// ═════════════ rigid.points-vs-vectors ═════════════
const PV_VIEW: View = [-6, -4.5, 6, 4.5];
type PvSameI = { p: V2; q: V2; r: V2 };
const pvSame = defineProbe<PvSameI, V2>({
  id: 'rigid.points-vs-vectors/same-vector', concept: 'rigid.points-vs-vectors', pattern: 'place-point', prompt: 'Place s: arrow r→s equals p→q.', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-5, -1), r.int(-3, 3)], v: V2 = [r.int(-3, 3), r.int(-3, 3)], rr: V2 = [r.int(0, 4), r.int(-3, 3)];
      const q = add2(p, v), s = add2(rr, v);
      if (Math.abs(v[0]) + Math.abs(v[1]) < 2 || !inView(q, PV_VIEW, 0.6) || !inView(s, PV_VIEW, 0.6) || dist(rr, p) < 2.5) continue;
      return { p, q, r: rr };
    }
  },
  scene: ({ p, q, r }) => G(PV_VIEW, arr(p, q, 'given'), dot2(p, 'given', 'p', 7), dot2(q, 'given', 'q', 7), dot2(r, 'accent', 'r', 7)),
  widget: ({ r }) => ({ k: 'point', start: add2(r, [0.5, -0.5]), snap: 0.5 }),
  truth: ({ q, p, r }) => add2(r, sub2(q, p)),
  reveal: ({ p, q, r }) => [truthArrow(r, add2(r, sub2(q, p))), truthPoint(add2(r, sub2(q, p)), 's')],
  hints: ({ p, q, r }) => {
    const v = sub2(q, p);
    return [
      [ring(p, 0.4), ring(r, 0.4)],
      [arr(p, [q[0], p[1]], 'hint', `${v[0] >= 0 ? '+' : '−'}${Math.abs(v[0])} across`, 2), arr([q[0], p[1]], q, 'hint', `${v[1] >= 0 ? '+' : '−'}${Math.abs(v[1])} up`, 2)],
      [zone(add2(r, v))],
      [arr(r, [r[0] + v[0], r[1]], 'hint', undefined, 2.5)],
    ];
  },
  misconceptions: [
    { test: (s, { p, q, r }) => near3(s, sub2(r, sub2(q, p)), 0.3), hint: ({ r }) => [note(add2(r, [0, 1.2]), 'same way as p → q', 15)] },
    { test: (s, { q }) => near3(s, q, 0.3), hint: ({ r }) => [note(add2(r, [0, 1.2]), 'slide, don’t aim', 15)] },
  ],
});

// P2: which point pairs are joined by the same free vector?
type PvKind = 'same' | 'same2' | 'same3' | 'reverse' | 'turned' | 'double' | 'longer';
type PvPickI = { v: V2; kinds: PvKind[]; tails: V2[] };
const pvVec = (k: PvKind, v: V2): V2 => k === 'reverse' ? sc2(v, -1) : k === 'turned' ? [-v[1], v[0]] : k === 'double' ? sc2(v, 2) : k === 'longer' ? add2(v, sc2(normalize(v), 1)) : v;
const pvPairPic = (from: V2, w: V2, role: Role): Pic => (o, s) => [...panelGrid(o, s), arr(T(o, s, from), T(o, s, add2(from, w)), role, undefined, 2.5), dot2(T(o, s, from), role, undefined, 5), dot2(T(o, s, add2(from, w)), role, undefined, 5)];
const pvTail = (w: V2): V2 => [-Math.round(w[0] / 2), -Math.round(w[1] / 2)];
const pvPick = defineProbe<PvPickI, number[]>({
  id: 'rigid.points-vs-vectors/pick-pairs', concept: 'rigid.points-vs-vectors', pattern: 'pick-picture', prompt: 'Pick every pair joined by vector v.', difficulty: 2,
  generate: (r) => {
    const v = r.pick<V2>([[2, 1], [1, 2], [-2, 1], [2, -1], [1, -2], [-1, 2]]);
    const good = r.pick([1, 2, 2, 3]);
    const kinds = r.shuffle<PvKind>([...(['same', 'same2', 'same3'] as PvKind[]).slice(0, good), ...r.shuffle<PvKind>(['reverse', 'turned', 'double', 'longer']).slice(0, 4 - good)]);
    const tails = kinds.map((k): V2 => add2(pvTail(pvVec(k, v)), [r.int(-1, 1) * 0.0, r.pick([-1, 0, 1])]));
    return { v, kinds, tails };
  },
  scene: ({ v, kinds, tails }) => panelScene([pvPairPic(pvTail(v), v, 'given'), ...kinds.map((k, j) => pvPairPic(tails[j]!, pvVec(k, v), 'accent'))], ['v', ...ABCD], 0.95),
  widget: ({ v, kinds, tails }) => ({ k: 'pick', options: kinds.map((k, j) => miniScene(pvPairPic(tails[j]!, pvVec(k, v), 'accent'))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (k.startsWith('same') ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j) => (k.startsWith('same') ? [poly(rectPts(panelO(5)[j + 1]![0] - 3.15, -3.15, panelO(5)[j + 1]![0] + 3.15, 3.15), 'truth', false, true, 4)] : [])),
  hints: ({ v, kinds, tails }) => {
    const O = panelO(5), s = 0.95;
    return [
      [ring(T(O[0]!, s, add2(pvTail(v), sc2(v, 0.5))), 0.9)],
      [note([0, 3.75], 'same length + direction', 15)],
      [arr(T(O[0]!, s, pvTail(v)), T(O[0]!, s, [pvTail(v)[0] + v[0], pvTail(v)[1]]), 'hint', `${n(v[0])} across`, 2), arr(T(O[0]!, s, [pvTail(v)[0] + v[0], pvTail(v)[1]]), T(O[0]!, s, add2(pvTail(v), v)), 'hint', `${n(v[1])} up`, 2)],
      kinds.map((_, j) => arr(T(O[j + 1]!, s, tails[j]!), T(O[j + 1]!, s, add2(tails[j]!, v)), 'hint', undefined, 2)),
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'reverse'), hint: () => [note([0, -3.75], 'direction matters', 15)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'double' || kinds[j] === 'longer'), hint: () => [note([0, -3.75], 'length matters too', 15)] },
  ],
});

// P3: draw q − p as an arrow from the origin.
type PvDiffI = { p: V2; q: V2 };
const pvDiff = defineProbe<PvDiffI, V2>({
  id: 'rigid.points-vs-vectors/difference', concept: 'rigid.points-vs-vectors', pattern: 'place-vector', prompt: 'Draw q − p starting at the origin.', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-4, 4), r.int(-3, 3)], q: V2 = [r.int(-4, 4), r.int(-3, 3)], d = sub2(q, p);
      if (Math.abs(d[0]) + Math.abs(d[1]) < 3 || !inView(d, PV_VIEW, 0.5) || norm(p) < 1.5 || dist(d, p) < 1 || dist(d, q) < 1) continue;
      return { p, q };
    }
  },
  scene: ({ p, q }) => G(PV_VIEW, seg(p, q, 'fixed', true, 1.5), dot2(p, 'given', 'p', 7), dot2(q, 'given', 'q', 7), dot2([0, 0], 'fixed', 'O', 5)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [1, 0.5], snap: 0.5 }),
  truth: ({ p, q }) => sub2(q, p),
  reveal: ({ p, q }) => [truthArrow([0, 0], sub2(q, p), 'q − p'), arr(p, q, 'truth', undefined, 2)],
  hints: ({ p, q }) => {
    const d = sub2(q, p);
    return [
      [ring(p, 0.4), ring(q, 0.4)],
      [arr(p, q, 'hint', 'p → q', 2.5)],
      [zone(d)],
      [arr([0, 0], [d[0], 0], 'hint', `${n(d[0])} across`, 2.5)],
    ];
  },
  misconceptions: [
    { test: (v, { p, q }) => near3(v, sub2(p, q), 0.3), hint: () => [note([0, -4.0], 'from p to q', 15)] },
    { test: (v, { q }) => near3(v, q, 0.3), hint: () => [note([0, -4.0], 'that is just q', 15)] },
  ],
});

// ═════════════ rigid.induced-vector-map ═════════════
const PLATE: V2[] = [[-1.6, -1.1], [1.8, -1.1], [1.8, 0.3], [0.6, 1.3], [-1.6, 1.3]];
type IvMoveI = { p: V2; q: V2; rot: number; at: Pose2 };
const IV_VIEW: View = [-7, -4.5, 7, 4.5];
const ivMove = defineProbe<IvMoveI, V2>({
  id: 'rigid.induced-vector-map/moved-vector', concept: 'rigid.induced-vector-map', pattern: 'place-vector', prompt: 'Draw g(q) − g(p) at the origin.', difficulty: 2,
  generate: (r) => {
    const p: V2 = [-1, r.pick([-0.5, 0])], q = add2(p, r.pick<V2>([[2, 1], [2, 0], [1, 1], [2, -0.5]]));
    return { p, q, rot: r.pick([90, -90, 180]), at: { t: 0, x: -4.3, y: 2 } };
  },
  scene: ({ p, q, rot, at }) => {
    const g2: Pose2 = { t: rot * DEG, x: 4, y: 1.9 };
    return G(IV_VIEW,
      bodyEl(at, PLATE, 'fixed'), arr(at2(at, p), at2(at, q), 'given', undefined, 2.5), dot2(at2(at, p), 'given', 'p', 6), dot2(at2(at, q), 'given', 'q', 6),
      bodyEl(g2, PLATE, 'fixed'), dot2(at2(g2, p), 'accent', 'g(p)', 6), dot2(at2(g2, q), 'accent', 'g(q)', 6),
      arr([-1.6, 3.6], [1.6, 3.6], 'fixed', 'g', 2), dot2([0, 0], 'fixed', 'O', 5));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, -1.5], snap: 0.5 }),
  truth: ({ p, q, rot }) => rot2v(rot, sub2(q, p)),
  reveal: ({ p, q, rot }) => { const g2: Pose2 = { t: rot * DEG, x: 4, y: 1.9 }; return [truthArrow([0, 0], rot2v(rot, sub2(q, p)), 'g∗v'), arr(at2(g2, p), at2(g2, q), 'truth', undefined, 2.5)]; },
  hints: ({ p, q, rot }) => {
    const g2: Pose2 = { t: rot * DEG, x: 4, y: 1.9 }, w = rot2v(rot, sub2(q, p));
    return [
      [ring(at2(g2, p), 0.35), ring(at2(g2, q), 0.35)],
      [nudge(at2(g2, p), sc2(at2(g2, p), 0.25), 'slide tail to O')],
      [zone(w, 0.9)],
      [arr([0, 0], [w[0], 0], 'hint', undefined, 2.5)],
    ];
  },
  misconceptions: [
    { test: (v, { p, q }) => near3(v, sub2(q, p), 0.3), hint: () => [note([0, -4.0], 'use moved points', 15)] },
    { test: (v, { p, q, rot }) => near3(v, rot2v(rot, sub2(p, q)), 0.3), hint: () => [note([0, -4.0], 'from g(p) to g(q)', 15)] },
  ],
});

// P2: two equal arrows on a body; after a turn, do their images still agree?
type IvKind = 'both' | 'one' | 'none' | 'opposite';
type IvTwoI = { v: V2; rot: number; kinds: IvKind[] };
const IV_P1: V2 = [-1.2, -0.7], IV_P2: V2 = [-0.1, 0.1];
const ivImg = (k: IvKind, rot: number, v: V2, which: 1 | 2): V2 => k === 'both' ? rot2v(rot, v) : k === 'none' ? v : k === 'one' ? (which === 1 ? rot2v(rot, v) : v) : rot2v(which === 1 ? rot : -rot, v);
const ivTwoPic = (k: IvKind, rot: number, v: V2): Pic => (o, s) => {
  const g: Pose2 = { t: rot * DEG, x: 0, y: 0 };
  return [
    poly(PLATE.map((p) => T(o, s, at2(g, p))), 'fixed', true, true, 1.5),
    arr(T(o, s, at2(g, IV_P1)), T(o, s, add2(at2(g, IV_P1), ivImg(k, rot, v, 1))), 'accent', undefined, 2.5),
    arr(T(o, s, at2(g, IV_P2)), T(o, s, add2(at2(g, IV_P2), ivImg(k, rot, v, 2))), 'accent', undefined, 2.5),
  ];
};
const ivTwo = defineProbe<IvTwoI, number>({
  id: 'rigid.induced-vector-map/two-pairs', concept: 'rigid.induced-vector-map', pattern: 'pick-picture', prompt: 'Which picture shows the two moved arrows?', difficulty: 2,
  generate: (r) => ({ v: r.pick<V2>([[1.2, 0.4], [1, 0.6], [1.3, 0]]), rot: r.pick([90, -90, 60, -60, 120]), kinds: r.shuffle<IvKind>(['both', 'one', 'none', 'opposite']) }),
  scene: ({ v, rot }) => scene2([-7, -3.6, 7, 3.6],
    txt([-3.6, 3.1], 'before', 'given', 16), txt([3.6, 3.1], 'after', 'given', 16),
    bodyEl({ t: 0, x: -3.6, y: 0 }, PLATE, 'fixed'),
    arr(add2([-3.6, 0], IV_P1), add2(add2([-3.6, 0], IV_P1), v), 'given', 'v', 2.5), arr(add2([-3.6, 0], IV_P2), add2(add2([-3.6, 0], IV_P2), v), 'given', 'v', 2.5),
    bodyEl({ t: rot * DEG, x: 3.6, y: 0 }, PLATE, 'fixed'),
    dot2(at2({ t: rot * DEG, x: 3.6, y: 0 }, IV_P1), 'given', undefined, 5), dot2(at2({ t: rot * DEG, x: 3.6, y: 0 }, IV_P2), 'given', undefined, 5),
    ...turnArrow([3.6, 0], 2.4, 100, rot * 0.5, 'fixed', sgnDeg(rot))),
  widget: ({ v, rot, kinds }) => ({ k: 'choice', options: kinds.map((k) => scene2([-2.5, -2.5, 2.5, 2.5], ...ivTwoPic(k, rot, v)([0, 0], 1))) }),
  truth: ({ kinds }) => kinds.indexOf('both'),
  reveal: ({ v, rot }) => {
    const g: Pose2 = { t: rot * DEG, x: 3.6, y: 0 };
    return [arr(at2(g, IV_P1), add2(at2(g, IV_P1), rot2v(rot, v)), 'truth', undefined, 3), arr(at2(g, IV_P2), add2(at2(g, IV_P2), rot2v(rot, v)), 'truth', undefined, 3)];
  },
  hints: ({ v, rot }) => {
    const g: Pose2 = { t: rot * DEG, x: 3.6, y: 0 };
    return [
      [ring(add2([-3.6, 0], add2(IV_P1, sc2(v, 0.5))), 0.7), ring(add2([-3.6, 0], add2(IV_P2, sc2(v, 0.5))), 0.7)],
      [note([0, -3.2], 'equal stays equal', 15)],
      [note([3.6, -3.2], `each turns ${sgnDeg(rot)}`, 15)],
      [arr(at2(g, IV_P1), add2(at2(g, IV_P1), rot2v(rot, v)), 'hint', undefined, 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => kinds[p] === 'none', hint: () => [note([0, -2.6], 'arrows turn too', 15)] },
    { test: (p, { kinds }) => kinds[p] === 'one' || kinds[p] === 'opposite', hint: () => [note([0, -2.6], 'both turn alike', 15)] },
  ],
});

// P3: a body is only shifted; draw the moved free vector at the origin.
type IvShiftI = { v: V2; t: V2; p: V2 };
const ivShift = defineProbe<IvShiftI, V2>({
  id: 'rigid.induced-vector-map/shift-only', concept: 'rigid.induced-vector-map', pattern: 'place-vector', prompt: 'Shifted body: draw the moved v at O.', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const v: V2 = [r.int(-2, 2), r.int(-2, 2)], t: V2 = [r.int(2, 4), r.int(-2, 2) || 1];
      if (Math.abs(v[0]) + Math.abs(v[1]) < 2 || norm(add2(v, t)) > 4.2) continue;
      return { v, t, p: [-4.5, r.int(1, 2)] };
    }
  },
  scene: ({ v, t, p }) => G(IV_VIEW,
    { k: 'body', pose: { t: 0, x: p[0], y: p[1] }, shape: PLATE.map((q) => sc2(q, 0.8)), role: 'fixed' },
    arr(p, add2(p, v), 'given', 'v', 2.5),
    { k: 'body', pose: { t: 0, x: p[0] + t[0], y: p[1] + t[1] }, shape: PLATE.map((q) => sc2(q, 0.8)), role: 'fixed', dash: true },
    arr(add2(p, [0, -1.4]), add2(add2(p, [0, -1.4]), t), 'accent', `shift ${fmtV(t)}`, 2),
    dot2([0, 0], 'fixed', 'O', 5)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, 1.5], snap: 0.5 }),
  truth: ({ v }) => v,
  reveal: ({ v, t, p }) => [truthArrow([0, 0], v, 'g∗v'), arr(add2(p, t), add2(add2(p, t), v), 'truth', undefined, 2.5)],
  hints: ({ v, t, p }) => [
    [ring(add2(p, sc2(v, 0.5)), 0.7)],
    [arr(add2(p, t), add2(add2(p, t), v), 'hint', 'carried along', 2.5)],
    [zone(v, 0.8)],
    [note([0, -4.0], 'shift cancels out', 14)],
  ],
  misconceptions: [
    { test: (w, { v, t }) => near3(w, add2(v, t), 0.3), hint: () => [note([0, -3.4], 'vectors ignore shifts', 14)] },
  ],
});

// ═════════════ rigid.reflection-not-rigid ═════════════
const MIR: Mat = [[1, 0, 0], [0, 1, 0], [0, 0, -1]];
const mir = (p: readonly number[]): V3 => [p[0]!, p[1]!, -p[2]!];
const mirrorPlane: El3 = { k: 'plane3', point: [0, 0, 0], normal: [0, 0, 1], size: 5, role: 'fixed', opacity: 0.12 };
type RfZI = { o: V3; a: number; b: number };
const rfR = ({ a, b }: RfZI) => turns([['z', a], ['x', b]]);
const rfZ = defineProbe<RfZI, V3>({
  id: 'rigid.reflection-not-rigid/mirror-frame', concept: 'rigid.reflection-not-rigid', pattern: 'place-point', prompt: 'Mirror z ↦ −z: where is image z?', difficulty: 3,
  generate: (r) => ({ o: [r.pick([-0.5, 0, 0.5]), r.pick([-0.5, 0, 0.5]), r.pick([1, 1.2])], a: r.pick([30, 60, 120, -45, -120]), b: r.pick([30, -30]) }),
  scene: (i) => {
    const R = rfR(i), [x, y] = colsOf(R) as [V3, V3, V3], o2 = mir(i.o);
    return scene3([
      mirrorPlane, t3([2.2, -2.2, 0.05], 'mirror z = 0', 'fixed'),
      ...frame3(R, i.o, 'given', 'F', 1),
      ar3(o2, add3(o2, mir(x)), 'x', undefined, 3), t3(add3(o2, sc3(mir(x), 1.15)), 'x′', 'x'),
      ar3(o2, add3(o2, mir(y)), 'y', undefined, 3), t3(add3(o2, sc3(mir(y), 1.15)), 'y′', 'y'),
      pt3(o2, 'given', 'F′', 0.06), seg3(i.o, o2, 'fixed', true),
    ], { distance: 7, target: [i.o[0], i.o[1], 0], pitch: 0.16, yaw: -0.55 });
  },
  widget: (i) => ({ k: 'point3', start: add3(mir(i.o), [0.9, 0.9, 0]), snap: 0.05 }),
  truth: (i) => add3(mir(i.o), mir(colsOf(rfR(i))[2]!)),
  tolerance: 0.25,
  reveal: (i) => { const o2 = mir(i.o), z2 = mir(colsOf(rfR(i))[2]!); return [ar3(o2, add3(o2, z2), 'truth', 'z′', 4)]; },
  hints: (i) => {
    const z = colsOf(rfR(i))[2]!, tip = add3(i.o, z), o2 = mir(i.o);
    return [
      [ring3(add3(i.o, z), 0.22)],
      [nudge3(add3(tip, [0.5, 0, 0]), [tip[0] + 0.5, tip[1], tip[2] - 0.8], 'only height flips')],
      [zone3(add3(o2, mir(z)), 0.5)],
      [seg3(tip, [tip[0], tip[1], 0], 'hint', true), pt3([tip[0], tip[1], 0], 'hint', 'on mirror', 0.05)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const [x, y] = colsOf(rfR(i)); return near3(p, add3(mir(i.o), cross(mir(x!), mir(y!)))); }, hint: (i) => [note3(add3(mir(i.o), [0, 0, -1.4]), 'mirror, not right-hand')] },
    { test: (p, i) => near3(p, add3(mir(i.o), colsOf(rfR(i))[2]!)), hint: (i) => [note3(add3(mir(i.o), [0, 0, -1.4]), 'z flips too')] },
  ],
});

// P2: which maps keep both distances and handedness?
type MapK = 'rotZ' | 'rotX' | 'negTwo' | 'shift' | 'mirror' | 'swap' | 'negAll' | 'scale';
const MAPS: Record<MapK, { f: (p: V3) => V3; txt: string; ok: boolean }> = {
  rotZ: { f: ([x, y, z]) => [-y, x, z], txt: '↦ (−y, x, z)', ok: true },
  rotX: { f: ([x, y, z]) => [x, -y, -z], txt: '↦ (x, −y, −z)', ok: true },
  negTwo: { f: ([x, y, z]) => [-x, -y, z], txt: '↦ (−x, −y, z)', ok: true },
  shift: { f: ([x, y, z]) => [x + 0.5, y, z], txt: '↦ (x + ½, y, z)', ok: true },
  mirror: { f: ([x, y, z]) => [x, y, -z], txt: '↦ (x, y, −z)', ok: false },
  swap: { f: ([x, y, z]) => [y, x, z], txt: '↦ (y, x, z)', ok: false },
  negAll: { f: ([x, y, z]) => [-x, -y, -z], txt: '↦ (−x, −y, −z)', ok: false },
  scale: { f: ([x, y, z]) => [1.6 * x, 1.6 * y, 1.6 * z], txt: '↦ (1.6x, 1.6y, 1.6z)', ok: false },
};
// A row of small 3D pictures laid out along the screen's horizontal for the row camera.
const ROW_YAW = -0.9, ROW_PITCH = 0.4;
const ROW_RIGHT: V3 = [-Math.sin(ROW_YAW), Math.cos(ROW_YAW), 0];
const rowAt = (k: number, N = 4): V3 => sc3(ROW_RIGHT, (k - (N - 1) / 2) * 3);
const under = (p: V3, dz = -1.5): V3 => add3(p, [0, 0, dz]);
const ROW_VIEW = { distance: 9, target: [0, 0, 0.2] as V3, yaw: ROW_YAW, pitch: ROW_PITCH };
const CARD_VIEW = { distance: 3.6, target: [0, 0, 0.1] as V3, yaw: ROW_YAW, pitch: ROW_PITCH };
const mapTriad = (k: MapK, o: V3): El3[] => {
  const f = MAPS[k].f, o2 = f([0, 0, 0]);
  return triad([0, 1, 2].map((j) => sub(f(AXV['xyz'[j] as Ax]), o2)), add3(o, o2), 1, '′');
};
type RfPickI = { kinds: MapK[] };
const rfPick = defineProbe<RfPickI, number[]>({
  id: 'rigid.reflection-not-rigid/pick-maps', concept: 'rigid.reflection-not-rigid', pattern: 'pick-picture', prompt: 'Pick every map that keeps lengths and handedness.', difficulty: 3,
  generate: (r) => {
    const good = r.pick([1, 2, 2, 3]);
    return { kinds: r.shuffle<MapK>([...r.shuffle<MapK>(['rotZ', 'rotX', 'negTwo', 'shift']).slice(0, good), ...r.shuffle<MapK>(['mirror', 'swap', 'negAll', 'scale']).slice(0, 4 - good)]) };
  },
  scene: ({ kinds }) => scene3(kinds.flatMap((k, j) => [...mapTriad(k, rowAt(j)), t3(under(rowAt(j)), `${ABCD[j]} ${MAPS[k].txt}`)]).concat([t3([0, 0, 2.0], 'images of x, y, z')]), ROW_VIEW),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map((k) => scene3([...mapTriad(k, [0, 0, -0.1]), t3([0, 0, -1.0], MAPS[k].txt)], { ...CARD_VIEW, distance: 4 })) }),
  truth: ({ kinds }) => kinds.map((k, j) => (MAPS[k].ok ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j): El3[] => (MAPS[k].ok ? [{ k: 'sphere3', c: add3(rowAt(j), [0, 0, 0.3]), r: 1.25, role: 'truth', opacity: 0.12 }] : [])),
  hints: ({ kinds }) => [
    [t3([0, 0, 2.0], 'lengths 1? then curl', 'hint')],
    kinds.map((k, j) => { const f = MAPS[k].f, o2 = f([0, 0, 0]); return path3(curl3(sub(f([1, 0, 0]), o2), sub(f([0, 1, 0]), o2), 0.6, 14, add3(rowAt(j), o2))); }),
    [t3([0, 0, 1.6], 'thumb along z′?', 'hint')],
    kinds.map((k, j) => { const f = MAPS[k].f, o2 = f([0, 0, 0]), o = add3(rowAt(j), o2); return ar3(o, add3(o, sc3(normalize(cross(sub(f([1, 0, 0]), o2), sub(f([0, 1, 0]), o2))), 0.8)), 'hint', undefined, 4); }),
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'mirror' || kinds[j] === 'swap' || kinds[j] === 'negAll'), hint: () => [t3([0, 0, -2.4], 'a mirror flips handedness', 'hint')] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'scale'), hint: () => [t3([0, 0, -2.4], 'longer axes: not rigid', 'hint')] },
  ],
});

// P3: mirror v and w; where is the cross product of the images?
type RfXI = { a: number; b: number; k: number };
const rfVW = ({ a, b, k }: RfXI): [V3, V3] => { const R = axisRot('z', 90 * k); return [P3(mulV(R, [1.2, 0, a])), P3(mulV(R, [0, 1.1, b]))]; };
const rfX = defineProbe<RfXI, V3>({
  id: 'rigid.reflection-not-rigid/cross-of-images', concept: 'rigid.reflection-not-rigid', pattern: 'place-point', prompt: 'Place the tip of Mv × Mw.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.6, 0.9]), b: r.pick([0.5, 0.8]), k: r.int(0, 3) }),
  scene: (i) => {
    const [v, w] = rfVW(i), c = cross(v, w);
    return scene3([
      mirrorPlane, t3([-2.2, 2.2, 0.05], 'mirror z = 0', 'fixed'),
      ar3(O3, v, 'given', 'v'), ar3(O3, w, 'given', 'w'), ar3(O3, P3(c), 'fixed', 'v × w', 2),
      ar3(O3, mir(v), 'accent', 'Mv'), ar3(O3, mir(w), 'accent', 'Mw'),
    ], { distance: 7, target: [0, 0, 0], pitch: 0.22, yaw: -0.8 });
  },
  widget: () => ({ k: 'point3', start: [1.6, -1.6, -0.8], snap: 0.05 }),
  truth: (i) => { const [v, w] = rfVW(i); return cross(mir(v), mir(w)); },
  tolerance: 0.3,
  reveal: (i) => { const [v, w] = rfVW(i), c = cross(mir(v), mir(w)); return [ar3(O3, c, 'truth', 'Mv × Mw', 4), ar3(O3, mir(cross(v, w)), 'truth', 'M(v × w)', 2)]; },
  hints: (i) => {
    const [v, w] = rfVW(i), c = cross(mir(v), mir(w));
    return [
      [ring3(mir(v), 0.2), ring3(mir(w), 0.2)],
      [path3(curl3(mir(v), mir(w), 0.7)), t3(sc3(add(mir(v), mir(w)), 0.6), 'curl Mv → Mw', 'hint')],
      [zone3(c, 0.6)],
      [{ k: 'axis3', point: O3, dir: c, length: 4, role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const [v, w] = rfVW(i); return near3(p, mir(cross(v, w)), 0.3); }, hint: () => [t3([0, 0, -1.8], 'that is M(v × w)', 'hint')] },
    { test: (p, i) => { const [v, w] = rfVW(i); return near3(p, cross(v, w), 0.3) && !near3(p, cross(mir(v), mir(w)), 0.3); }, hint: () => [t3([0, 0, -1.8], 'use the images', 'hint')] },
  ],
});

// ═════════════ rigid.rigid-transformation ═════════════
const LSH: V2[] = ([[-1, -1.2], [1.3, -1.2], [1.3, -0.4], [-0.2, -0.4], [-0.2, 1.4], [-1, 1.4]] as V2[]).map((p) => sc2(add2(p, [0.1, -0.1]), 1.1));
type RtKind = 'turn' | 'turn2' | 'mirror' | 'scale' | 'shear';
const rtShape = (k: RtKind, rot: number): V2[] => LSH.map((p): V2 => {
  const q: V2 = k === 'mirror' ? [-p[0], p[1]] : k === 'scale' ? sc2(p, 0.65) : k === 'shear' ? [p[0] + 0.6 * p[1], p[1]] : p;
  return rot2v(rot, q);
});
const rtPic = (k: RtKind, rot: number): Pic => (o, s) => [...panelGrid(o, s), poly(rtShape(k, rot).map((p) => T(o, s, p)), 'accent', true, true, 2.5), dot2(T(o, s, rtShape(k, rot)[0]!), 'accent', undefined, 5)];
const rtStart: Pic = (o, s) => [...panelGrid(o, s), poly(LSH.map((p) => T(o, s, p)), 'given', true, true, 2.5), dot2(T(o, s, LSH[0]!), 'given', undefined, 5), txt(T(o, s, [0, -2.55]), 'stays on table', 'fixed', 13)];
type RtPickI = { kinds: RtKind[]; rots: number[] };
const rtPick = defineProbe<RtPickI, number[]>({
  id: 'rigid.rigid-transformation/pick-shapes', concept: 'rigid.rigid-transformation', pattern: 'pick-picture', prompt: 'Pick every rigid body transformation of the L.', difficulty: 2,
  generate: (r) => {
    const good = r.pick([1, 2]);
    const kinds = r.shuffle<RtKind>([...(['turn', 'turn2'] as RtKind[]).slice(0, good), 'mirror', ...r.shuffle<RtKind>(['scale', 'shear']).slice(0, 3 - good)]);
    return { kinds, rots: kinds.map(() => r.pick([40, 90, 150, -60, -120, 180])) };
  },
  scene: ({ kinds, rots }) => panelScene([rtStart, ...kinds.map((k, j) => rtPic(k, rots[j]!))], ['start', ...ABCD], 0.95),
  widget: ({ kinds, rots }) => ({ k: 'pick', options: kinds.map((k, j) => miniScene(rtPic(k, rots[j]!))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (k === 'turn' || k === 'turn2' ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j) => (k === 'turn' || k === 'turn2' ? [poly(rectPts(panelO(5)[j + 1]![0] - 3.15, -3.15, panelO(5)[j + 1]![0] + 3.15, 3.15), 'truth', false, true, 4)] : [])),
  hints: ({ kinds, rots }) => {
    const O = panelO(5), s = 0.95;
    const foot = (k: RtKind, rot: number, o: V2): El2[] => { const p = rtShape(k, rot); return [arr(T(o, s, p[0]!), T(o, s, add2(p[0]!, sc2(sub2(p[1]!, p[0]!), 0.8))), 'hint', undefined, 3), arr(T(o, s, p[0]!), T(o, s, add2(p[0]!, sc2(sub2(p[5]!, p[0]!), 0.5))), 'hint', undefined, 3)]; };
    return [
      [ring(T(O[0]!, s, LSH[0]!), 0.45)],
      [note([0, 3.75], 'same size, unflipped', 15)],
      foot('turn', 0, O[0]!).concat([note([O[0]![0], -3.75], 'foot, then stem: ↺', 14)]),
      kinds.flatMap((k, j) => foot(k, rots[j]!, O[j + 1]!)),
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'mirror'), hint: () => [note([0, -3.75], 'a mirror flips ↺ to ↻', 15)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'scale' || kinds[j] === 'shear'), hint: () => [note([0, -3.75], 'distances changed there', 15)] },
  ],
});

// P2: g turns v and w; place g∗(v × w) without crossing the images.
type RtXI = { v: V3; w: V3; ax: Ax; deg: number };
const rtR = (i: RtXI) => axisRot(i.ax, i.deg);
const RT_V: V3[] = [[1, 1, 0], [1, 0, 1], [1, -1, 0], [0.5, 1, 0.5]];
const RT_W: V3[] = [[0, 1, 1], [-1, 0, 1], [0, 0.5, 1.2], [-1, 1, 0.5]];
/** A small lettered compass frame in a corner, so turn axes can be named. */
const compass = (at: V3 = [-2.2, -2.2, 0], L = 0.6): El3[] => triad(colsOf(I3), at, L);
const rtX = defineProbe<RtXI, V3>({
  id: 'rigid.rigid-transformation/turned-cross', concept: 'rigid.rigid-transformation', pattern: 'place-point', prompt: 'Place the tip of g∗(v × w).', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const v = r.pick(RT_V), w = r.pick(RT_W), c = cross(v, w);
      if (norm(c) < 0.8 || norm(c) > 2) continue;
      const ax = r.pick<Ax>(['x', 'y', 'z']), deg = r.pick([90, -90]);
      if (norm(sub(mulV(axisRot(ax, deg), c), c)) < 0.5) continue;
      return { v, w, ax, deg };
    }
  },
  scene: (i) => {
    const R = rtR(i), c = P3(cross(i.v, i.w));
    return scene3([
      floor3(5), ...compass(),
      ar3(O3, i.v, 'given', 'v'), ar3(O3, i.w, 'given', 'w'), ar3(O3, c, 'fixed', 'v × w', 2),
      ar3(O3, P3(mulV(R, i.v)), 'accent', 'g∗v'), ar3(O3, P3(mulV(R, i.w)), 'accent', 'g∗w'),
      ...spin3(sc3(AXV[i.ax], 1.9), sc3(AXV[i.ax], Math.sign(i.deg)), 0.3), t3(sc3(AXV[i.ax], 2.5), `${sgnDeg(i.deg)} about ${i.ax}`, 'accent'),
    ], VIEW3);
  },
  widget: () => ({ k: 'point3', start: [1.8, -1.8, 1.6], snap: 0.05 }),
  truth: (i) => P3(mulV(rtR(i), cross(i.v, i.w))),
  tolerance: 0.3,
  reveal: (i) => [ar3(O3, P3(mulV(rtR(i), cross(i.v, i.w))), 'truth', 'g∗(v × w)', 4)],
  hints: (i) => {
    const R = rtR(i), c = cross(i.v, i.w), t = mulV(R, c);
    return [
      [ring3(P3(c), 0.2)],
      [path3(Array.from({ length: 13 }, (_, k) => P3(mulV(axisRot(i.ax, (i.deg * k) / 12), c)))), t3(P3(scale(c, 1.2)), 'turn it too', 'hint')],
      [zone3(t, 0.6)],
      [path3(curl3(mulV(R, i.v), mulV(R, i.w), 0.6)), t3(P3(scale(add(mulV(R, i.v), mulV(R, i.w)), 0.55)), 'curl g∗v → g∗w', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near3(p, cross(i.v, i.w), 0.3), hint: () => [t3([0, 0, -1.2], 'v × w moves too', 'hint')] },
    { test: (p, i) => near3(p, scale(mulV(rtR(i), cross(i.v, i.w)), -1), 0.3), hint: () => [t3([0, 0, -1.2], 'curl g∗v → g∗w', 'hint')] },
  ],
});

// P3: length-keeping maps of a body frame — pick the ones that are not rigid.
type RtNI = { Rs: Mat[]; bad: boolean[] };
const quarterR = (r: Rng): Mat => clean(turns([['z', r.int(0, 3) * 90], ['x', r.int(0, 3) * 90], ['z', r.int(0, 1) * 90]]));
const rtNot = defineProbe<RtNI, number[]>({
  id: 'rigid.rigid-transformation/not-rigid', concept: 'rigid.rigid-transformation', pattern: 'pick-picture', prompt: 'Pick every image that is not rigid.', difficulty: 3,
  generate: (r) => {
    const nb = r.pick([1, 2, 2, 3]), bad = r.shuffle([0, 1, 2, 3].map((k) => k < nb));
    const Rs = bad.map((b) => { const R = quarterR(r); if (!b) return R; const c = r.int(0, 2); return R.map((row) => row.map((x, j) => (j === c ? -x : x))); });
    return { Rs, bad };
  },
  scene: ({ Rs }) => scene3([
    ...triad(colsOf(I3), rowAt(0, 5), 0.8), t3(under(rowAt(0, 5)), 'start'),
    ...Rs.flatMap((R, k) => [...triad(colsOf(R), rowAt(k + 1, 5), 1, '′'), t3(under(rowAt(k + 1, 5)), ABCD[k]!)]),
  ], { ...ROW_VIEW, distance: 10.5 }),
  widget: ({ Rs }) => ({ k: 'pick', options: Rs.map((R) => scene3(triad(colsOf(R), O3, 1, '′'), CARD_VIEW)) }),
  truth: ({ bad }) => bad.map((b, j) => (b ? j : -1)).filter((j) => j >= 0),
  reveal: ({ bad }) => bad.flatMap((b, j): El3[] => (b ? [{ k: 'sphere3', c: rowAt(j + 1, 5), r: 1.25, role: 'truth', opacity: 0.12 }] : [])),
  hints: ({ Rs }) => [
    [path3(curl3([1, 0, 0], [0, 1, 0], 0.5, 14, rowAt(0, 5))), t3(add3(rowAt(0, 5), [0, 0, 1.4]), 'x → y curls to z', 'hint')],
    [t3([0, 0, 2.2], 'lengths kept: curl?', 'hint')],
    Rs.map((R, k) => path3(curl3(colsOf(R)[0]!, colsOf(R)[1]!, 0.6, 14, rowAt(k + 1, 5)))),
    Rs.map((R, k) => ar3(rowAt(k + 1, 5), add3(rowAt(k + 1, 5), sc3(cross(colsOf(R)[0]!, colsOf(R)[1]!), 0.7)), 'hint', undefined, 4)),
  ],
  misconceptions: [{ test: (p, { bad }) => p.length === 4 - bad.filter(Boolean).length && p.every((j) => !bad[j]), hint: () => [t3([0, 0, -2.4], 'pick the NOT rigid', 'hint')] }],
});

// ═════════════ rigid.preserves-dot ═════════════
type PdLenI = { a: number; b: number; th: number; phi: number };
const PD_PAIRS: [number, number][] = [[5, 3], [4, 2], [6, 4], [5, 1], [3, 5], [2, 4], [6, 2], [3, 1], [4, 6], [1, 3], [2, 6]];
const pdVecs = ({ a, b, th, phi }: PdLenI) => { const s = sc2(dir2(th), a), d = sc2(dir2(th + phi), b); return { v1: sc2(add2(s, d), 0.5), v2: sc2(sub2(s, d), 0.5), s }; };
const pdLen = defineProbe<PdLenI, number>({
  id: 'rigid.preserves-dot/from-lengths', concept: 'rigid.preserves-dot', pattern: 'set-value', prompt: 'Set v₁ · v₂ from the two diagonals.', difficulty: 3,
  generate: (r) => { const [a, b] = r.pick(PD_PAIRS); return { a, b, th: r.int(10, 30), phi: r.pick([70, 80, 100, 110]) }; },
  scene: (i) => {
    const { v1, v2, s } = pdVecs(i), O: V2 = sc2(s, -0.5);
    return scene2([-5.2, -3.6, 5.2, 3.6],
      poly([O, add2(O, v1), add2(O, s), add2(O, v2)], 'fixed', true, true, 1),
      arr(O, add2(O, v1), 'given', 'v₁'), arr(O, add2(O, v2), 'given', 'v₂'),
      seg(O, add2(O, s), 'accent', true, 2.5), seg(add2(O, v2), add2(O, v1), 'accent', true, 2.5),
      txt(add2(O, add2(s, sc2(dir2(i.th), 1.5))), `|v₁ + v₂| = ${i.a}`, 'accent', 16),
      txt(add2(O, add2(v1, sc2(normalize(sub2(v1, v2)), 0.7))), `|v₁ − v₂| = ${i.b}`, 'accent', 16));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ a, b }) => (a * a - b * b) / 4,
  reveal: ({ a, b }) => [truthText([0, -3.1], `(${a}² − ${b}²) ÷ 4 = ${n((a * a - b * b) / 4)}`, 20)],
  hints: (i) => {
    const { s } = pdVecs(i), O: V2 = sc2(s, -0.5);
    return [
      [ring(add2(O, sc2(s, 0.5)), 0.5)],
      [note([0, 3.2], i.a > i.b ? 'long sum: positive' : i.a < i.b ? 'long difference: negative' : 'equal: zero', 15)],
      [note([0, -3.1], '(sum² − diff²) ÷ 4', 16)],
      [note([0, -2.4], `${i.a}² = ${i.a * i.a}, ${i.b}² = ${i.b * i.b}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => p === a * b || p === a - b, hint: () => [note([0, 2.5], 'use squares', 15)] },
    { test: (p, { a, b }) => Math.abs(p - (a * a - b * b) / 2) < 0.5 && a !== b, hint: () => [note([0, 2.5], 'divide by 4', 15)] },
  ],
});

// P2: two perpendicular arrows move rigidly; draw the second image.
type PdPerpI = { v1: V2; side: 1 | -1; rot: number; p: V2; q: V2 };
const pdV2 = (i: PdPerpI): V2 => sc2([-i.v1[1], i.v1[0]], i.side);
const PD_VIEW: View = [-7, -4.5, 7, 4.5];
const pdPerp = defineProbe<PdPerpI, V2>({
  id: 'rigid.preserves-dot/perp-image', concept: 'rigid.preserves-dot', pattern: 'place-vector', prompt: 'Draw the image of v₂.', difficulty: 2,
  generate: (r) => ({ v1: r.pick<V2>([[2, 1], [1, 2], [2, -1], [-1, 2], [2, 0], [0, 2]]), side: r.sign(), rot: r.pick([90, -90, 180]), p: [-4, r.int(-1, 0)], q: [3.5, r.int(-1, 1)] }),
  scene: (i) => {
    const v2 = pdV2(i), u1 = normalize(i.v1), u2 = normalize(v2);
    return G(PD_VIEW,
      txt([-4, 4.0], 'before', 'given', 16), txt([3.5, 4.0], 'after', 'given', 16),
      arr(i.p, add2(i.p, i.v1), 'given', 'v₁'), arr(i.p, add2(i.p, v2), 'given', 'v₂'),
      poly([add2(i.p, sc2(u1, 0.35)), add2(add2(i.p, sc2(u1, 0.35)), sc2(u2, 0.35)), add2(i.p, sc2(u2, 0.35))], 'given', false, false, 1.5),
      dot2(i.q, 'accent', undefined, 6), arr(i.q, add2(i.q, rot2v(i.rot, i.v1)), 'accent', 'g∗v₁'),
      arr([-1.2, 3.3], [1.2, 3.3], 'fixed', `rigid g`, 2));
  },
  widget: (i) => ({ k: 'vector', from: i.q, start: add2(i.q, [-1, -1.5]), snap: 0.5 }),
  truth: (i) => add2(i.q, rot2v(i.rot, pdV2(i))),
  reveal: (i) => [truthArrow(i.q, add2(i.q, rot2v(i.rot, pdV2(i))), 'g∗v₂')],
  hints: (i) => {
    const w1 = rot2v(i.rot, i.v1), t = rot2v(i.rot, pdV2(i));
    return [
      [ring(add2(i.p, sc2(pdV2(i), 0.5)), 0.6)],
      [note([3.5, -3.3], 'still ⟂, same length', 14)],
      [{ k: 'circle', c: i.q, r: norm(t), role: 'hint', dash: true }, seg(add2(i.q, sc2([-w1[1], w1[0]], 1.4)), add2(i.q, sc2([w1[1], -w1[0]], 1.4)), 'hint', true, 1.5)],
      [note([-4, -3.3], i.side > 0 ? 'v₂ is a left turn' : 'v₂ is a right turn', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near3(sub2(p, i.q), rot2v(i.rot, sc2(pdV2(i), -1)), 0.3), hint: () => [note([3.5, -3.9], 'wrong side: a mirror', 15)] },
    { test: (p, i) => near3(sub2(p, i.q), pdV2(i), 0.3), hint: () => [note([3.5, -3.9], 'v₂ turns too', 15)] },
  ],
});

// P3: the angle between images of two arrows.
type PdAngI = { a1: number; al: number; beta: number };
const pdAng = defineProbe<PdAngI, number>({
  id: 'rigid.preserves-dot/kept-angle', concept: 'rigid.preserves-dot', pattern: 'set-value', prompt: 'Angle between g∗v₁ and g∗v₂?', difficulty: 1,
  generate: (r) => ({ a1: r.int(0, 3) * 10, al: r.pick([45, 60, 75, 120, 135]), beta: r.pick([50, 70, 100, 140, -60, -110]) }),
  scene: ({ a1, al, beta }) => {
    const p: V2 = [-3.6, -1], q: V2 = [3.2, -0.6];
    return scene2([-7, -3.6, 7, 3.6],
      txt([-3.6, 3.1], 'before', 'given', 16), txt([3.2, 3.1], 'after', 'given', 16),
      arr(p, add2(p, sc2(dir2(a1), 2.4)), 'given', 'v₁'), arr(p, add2(p, sc2(dir2(a1 + al), 2.4)), 'given', 'v₂'),
      { k: 'arc', c: p, r: 0.8, a0: a1 * DEG, a1: (a1 + al) * DEG, role: 'given', label: `${al}°` },
      arr(q, add2(q, sc2(dir2(a1 + beta), 2.4)), 'accent', 'g∗v₁'),
      ...turnArrow([0, 1.2], 0.7, 0, beta, 'fixed'), txt([0, 2.5], `g turns ${sgnDeg(beta)}`, 'fixed', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 180, step: 5, start: 0, display: 'slider' }),
  truth: ({ al }) => al,
  reveal: ({ a1, al, beta }) => { const q: V2 = [3.2, -0.6]; return [arr(q, add2(q, sc2(dir2(a1 + beta + al), 2.4)), 'truth', 'g∗v₂'), { k: 'arc', c: q, r: 0.8, a0: (a1 + beta) * DEG, a1: (a1 + beta + al) * DEG, role: 'truth', label: `${al}°` }]; },
  hints: ({ a1, al }) => [
    [ring([-3.6, -1], 0.9)],
    [note([0, -2.6], 'rigid: lengths kept', 15)],
    [note([0, -3.2], 'dot products kept', 15)],
    [{ k: 'arc', c: [-3.6, -1], r: 1.4, a0: a1 * DEG, a1: (a1 + al) * DEG, role: 'hint' }, note([-3.6, -2.9], 'angle moves along', 14)],
  ],
  misconceptions: [
    { test: (p, { al, beta }) => p === al + Math.abs(beta) || p === Math.abs(al - Math.abs(beta)), hint: () => [note([3.2, -2.6], 'both arrows turn alike', 15)] },
  ],
});

// ═════════════ rigid.frames-to-frames ═════════════
type FfZI = { o: V3; a: number; b: number; ax2: Ax };
const ffR = (i: FfZI) => turns([['z', i.a], [i.ax2, i.b]]);
const ffZ = defineProbe<FfZI, V3>({
  id: 'rigid.frames-to-frames/z-image', concept: 'rigid.frames-to-frames', pattern: 'place-point', prompt: 'Place the tip of the image z′.', difficulty: 2,
  generate: (r) => ({ o: [r.pick([1, 1.5]), r.pick([0.5, 1, 1.5]), r.pick([0.5, 1])], a: r.pick([30, 90, 135, -60]), b: r.pick([45, 90, -45, -90]), ax2: r.pick<Ax>(['x', 'y']) }),
  scene: (i) => {
    const [x, y] = colsOf(ffR(i)) as [V3, V3, V3];
    return scene3([
      floor3(6), ...frame3(I3, [-1.5, -1, 0], 'fixed', 'start', 0.9),
      ar3(i.o, add3(i.o, x), 'x', undefined, 3), t3(add3(i.o, sc3(x, 1.15)), 'x′', 'x'),
      ar3(i.o, add3(i.o, y), 'y', undefined, 3), t3(add3(i.o, sc3(y, 1.15)), 'y′', 'y'),
      pt3(i.o, 'given', 'g(o)', 0.06), seg3(i.o, [i.o[0], i.o[1], 0], 'fixed', true),
      { k: 'arrow3', from: [-1.2, -1.3, 0.2], to: [i.o[0] - 0.4, i.o[1] - 0.4, i.o[2]], role: 'fixed', width: 1.5, dash: true, label: 'g' },
    ], { distance: 6.8, target: [0, 0, 0.4] });
  },
  widget: (i) => ({ k: 'point3', start: add3(i.o, [0.6, -0.6, -0.5]), snap: 0.05 }),
  truth: (i) => add3(i.o, colsOf(ffR(i))[2]!),
  tolerance: 0.25,
  reveal: (i) => [ar3(i.o, add3(i.o, colsOf(ffR(i))[2]!), 'truth', 'z′', 4)],
  hints: (i) => {
    const [x, y, z] = colsOf(ffR(i)) as [V3, V3, V3];
    return [
      [ring3(i.o, 0.22)],
      [path3(curl3(x, y, 0.6, 14, i.o)), t3(add3(i.o, sc3(add(x, y), 0.55)), 'curl x′ → y′', 'hint')],
      [{ k: 'axis3', point: i.o, dir: z, length: 4, role: 'hint' }],
      [zone3(add3(i.o, z), 0.45)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near3(p, sub(i.o, colsOf(ffR(i))[2]!)), hint: (i) => [t3(add3(i.o, [0, 0, -1.3]), 'right-handed stays right', 'hint')] },
    { test: (p, i) => near3(p, add3(i.o, [0, 0, 1])), hint: (i) => [t3(add3(i.o, [0, 0, -1.3]), 'z turns with x, y', 'hint')] },
  ],
});

// P2: which image triples can a rigid map produce?
type FfK = 'good' | 'good2' | 'left' | 'skew' | 'long';
type FfPI = { kinds: FfK[]; Rs: Mat[] };
const ffCols = (k: FfK, R: Mat): V3[] => {
  const [x, y, z] = colsOf(R) as [V3, V3, V3];
  if (k === 'left') return [x, y, sc3(z, -1)];
  if (k === 'skew') return [x, P3(normalize(add(scale(y, Math.sin(55 * DEG)), scale(x, Math.cos(55 * DEG))))), z];
  if (k === 'long') return [sc3(x, 1.6), y, z];
  return [x, y, z];
};
const ffPick = defineProbe<FfPI, number[]>({
  id: 'rigid.frames-to-frames/pick-triples', concept: 'rigid.frames-to-frames', pattern: 'pick-picture', prompt: 'Pick every triple a rigid map could make.', difficulty: 3,
  generate: (r) => {
    const good = r.pick([1, 2]);
    const kinds = r.shuffle<FfK>([...(['good', 'good2'] as FfK[]).slice(0, good), ...r.shuffle<FfK>(['left', 'skew', 'long']).slice(0, 4 - good)]);
    return { kinds, Rs: kinds.map(() => quarterR(r)) };
  },
  scene: ({ kinds, Rs }) => scene3(kinds.flatMap((k, j) => [...triad(ffCols(k, Rs[j]!), rowAt(j), 1, '′'), t3(under(rowAt(j)), ABCD[j]!)]).concat([t3([0, 0, 2.0], 'start was right-handed')]), ROW_VIEW),
  widget: ({ kinds, Rs }) => ({ k: 'pick', options: kinds.map((k, j) => scene3(triad(ffCols(k, Rs[j]!), O3, 1, '′'), CARD_VIEW)) }),
  truth: ({ kinds }) => kinds.map((k, j) => (k.startsWith('good') ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j): El3[] => (k.startsWith('good') ? [{ k: 'sphere3', c: rowAt(j), r: 1.25, role: 'truth', opacity: 0.12 }] : [])),
  hints: ({ kinds, Rs }) => [
    [t3([0, 0, 1.9], 'lengths, angles, curl', 'hint')],
    kinds.map((k, j) => { const c = ffCols(k, Rs[j]!); return path3(curl3(c[0]!, c[1]!, 0.5, 14, rowAt(j))); }),
    [t3([0, 0, -2.2], 'all ⟂, all length 1', 'hint')],
    kinds.map((k, j) => { const c = ffCols(k, Rs[j]!); return ar3(rowAt(j), add3(rowAt(j), sc3(normalize(cross(c[0]!, c[1]!)), 0.7)), 'hint', undefined, 4); }),
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'left'), hint: () => [t3([0, 0, -2.6], 'one is left-handed', 'hint')] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'skew' || kinds[j] === 'long'), hint: () => [t3([0, 0, -2.6], 'check ⟂ and lengths', 'hint')] },
  ],
});

// P3: turn a body about the world z-axis; place its attached frame.
type FfCI = { p0: V3; a0: number; tilt: number; deg: number };
const ffG0 = (i: FfCI) => turns([['z', i.a0], ['x', i.tilt]]);
const ffCarry = defineProbe<FfCI, Mat>({
  id: 'rigid.frames-to-frames/carried-frame', concept: 'rigid.frames-to-frames', pattern: 'place-frame', prompt: 'Turn the body: where is its frame?', difficulty: 3,
  generate: (r) => ({ p0: [r.pick([1.5, 2]), r.pick([0, 0.5]), 0.4], a0: r.pick([0, 30, -30, 45]), tilt: r.pick([0, 0, 30]), deg: r.pick([90, -90, 180]) }),
  scene: (i) => {
    const R0 = ffG0(i);
    return scene3([
      floor3(6), ...frame3(I3, O3, 'fixed', 'S', 0.8, false),
      { k: 'axis3', point: O3, dir: [0, 0, 1], length: 3.4, role: 'accent' }, ...spin3([0, 0, 1.4], [0, 0, Math.sign(i.deg)], 0.35), t3([0, 0, 1.9], `${sgnDeg(i.deg)} about z`, 'accent'),
      { k: 'box3', g: pose3(R0, i.p0), half: [0.45, 0.3, 0.2], role: 'given', opacity: 0.2 },
      ...frame3(R0, i.p0, 'given', 'B', 0.8),
    ], { distance: 8.5, target: [0, 0, 0.3] });
  },
  widget: (i) => ({ k: 'frame3', start: pose3(ffG0(i), add3(i.p0, [0, 0, 1.4])) }),
  truth: (i) => { const Rz = axisRot('z', i.deg); return pose3(mul(Rz, ffG0(i)), P3(mulV(Rz, i.p0))); },
  reveal: (i) => { const Rz = axisRot('z', i.deg), R = mul(Rz, ffG0(i)), p = P3(mulV(Rz, i.p0)); return [{ k: 'frame3', g: pose3(R, p), len: 0.8, role: 'truth', label: 'B′' }, { k: 'box3', g: pose3(R, p), half: [0.45, 0.3, 0.2], role: 'truth', opacity: 0.2 }]; },
  hints: (i) => {
    const Rz = axisRot('z', i.deg), p = P3(mulV(Rz, i.p0));
    return [
      [ring3(i.p0, 0.3)],
      [path3(Array.from({ length: 13 }, (_, k) => P3(mulV(axisRot('z', (i.deg * k) / 12), i.p0)))), t3(add3(sc3(add(i.p0, p), 0.5), [0, 0, 0.5]), 'origin swings round', 'hint')],
      [zone3(p, 0.5)],
      [ar3(p, add3(p, colsOf(mul(Rz, ffG0(i)))[0]!), 'hint', 'new x', 4)],
    ];
  },
  misconceptions: [
    { test: (g, i) => near3(transOf(g), mulV(axisRot('z', i.deg), i.p0), 0.25) && rotDist(rotOf(g), ffG0(i)) < 0.2, hint: (i) => [t3(add3(P3(mulV(axisRot('z', i.deg), i.p0)), [0, 0, 1.4]), 'axes turn too', 'hint')] },
    { test: (g, i) => near3(transOf(g), i.p0, 0.3), hint: () => [t3([0, 0, -0.8], 'the origin moves', 'hint')] },
  ],
});

// ═════════════ rigid.body-frame ═════════════
type BfKind = 'fixed' | 'attached' | 'slid' | 'spun';
type BfStayI = { kinds: BfKind[]; rot: number; d: V2 };
const BF_SPOTS: V2[] = [[-1.4, -0.7], [1.2, -0.5], [0.3, 0.9], [-3.2, 1.4]];
const BF_G0: Pose2 = { t: 0, x: -2.2, y: -0.6 };
const bfAfter = (k: BfKind, spot: V2, i: BfStayI): Pose2 => {
  const g1: Pose2 = { t: i.rot * DEG, x: BF_G0.x + i.d[0], y: BF_G0.y + i.d[1] };
  if (k === 'fixed') return { t: 0, x: spot[0], y: spot[1] };
  if (k === 'attached') { const p = at2(g1, sub2(spot, [BF_G0.x, BF_G0.y])); return { t: i.rot * DEG, x: p[0], y: p[1] }; }
  if (k === 'slid') return { t: 0, x: spot[0] + i.d[0], y: spot[1] + i.d[1] };
  return { t: i.rot * DEG, x: spot[0], y: spot[1] };
};
const bfSpot = (k: BfKind, j: number): V2 => (k === 'fixed' ? BF_SPOTS[3]! : add2([BF_G0.x, BF_G0.y], BF_SPOTS[j]!));
const bfFramePic = (k: BfKind, j: number, i: BfStayI, tag?: string, len = 0.8): El2[] => {
  const s = bfSpot(k, j), a = bfAfter(k, s, i);
  return [frame2({ t: 0, x: s[0], y: s[1] }, 'fixed', undefined, len, 0.5), frame2(a, 'given', tag, len)];
};
const BF_VIEW: View = [-6, -3.6, 6, 3.6];
const bfStay = defineProbe<BfStayI, number>({
  id: 'rigid.body-frame/stays-put', concept: 'rigid.body-frame', pattern: 'pick-picture', prompt: 'Which frame stays put while the body moves?', difficulty: 1,
  generate: (r) => ({ kinds: r.shuffle<BfKind>(['fixed', 'attached', 'slid', 'spun']), rot: r.pick([60, 90, -60, -90]), d: [r.pick([3.5, 4]), r.pick([0.5, 1])] }),
  scene: (i) => G(BF_VIEW,
    bodyEl(BF_G0, PLATE, 'fixed', 0.5, true),
    bodyEl({ t: i.rot * DEG, x: BF_G0.x + i.d[0], y: BF_G0.y + i.d[1] }, PLATE, 'given', 0.6),
    txt([BF_G0.x, -3.0], 'before (dashed)', 'fixed', 14), txt([BF_G0.x + i.d[0], -3.0], 'after', 'given', 14),
    ...i.kinds.flatMap((k, j) => bfFramePic(k, j, i, ABCD[j]))),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k, j) => G(BF_VIEW, bodyEl({ t: i.rot * DEG, x: BF_G0.x + i.d[0], y: BF_G0.y + i.d[1] }, PLATE, 'fixed', 0.4), ...bfFramePic(k, j, i, undefined, 1.3))) }),
  truth: ({ kinds }) => kinds.indexOf('fixed'),
  reveal: () => [frame2({ t: 0, x: BF_SPOTS[3]![0], y: BF_SPOTS[3]![1] }, 'truth', 'fixed', 1.1)],
  hints: (i) => [
    i.kinds.map((k, j) => ring(bfSpot(k, j), 0.5)),
    [note([0, 3.2], 'faint = before', 14)],
    [note([0, -3.3], 'unslid and unturned', 15)],
    i.kinds.map((k, j) => { const s = bfSpot(k, j), a = bfAfter(k, s, i); return seg(s, [a.x, a.y], 'hint', true, 2); }),
  ],
  misconceptions: [
    { test: (p, { kinds }) => kinds[p] === 'attached', hint: () => [note([0, -2.7], 'that one rides along', 15)] },
    { test: (p, { kinds }) => kinds[p] === 'spun' || kinds[p] === 'slid', hint: () => [note([0, -2.7], 'that one still moved', 15)] },
  ],
});

// P3: the body frame turns and moves; place the body point that started at fixed coords q.
type BfTurnI = { q: V2; rot: number; p: V2 };
const BFT_VIEW: View = [-4, -4.5, 10, 4.5];
const BFT_PLATE = PLATE.map((s) => sc2(add2(s, [0.6, 0.4]), 1.1));
const bfTurn = defineProbe<BfTurnI, V2>({
  id: 'rigid.body-frame/turned-point', concept: 'rigid.body-frame', pattern: 'place-point', prompt: 'The body moved: where is point q now?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q = r.pick<V2>([[0, 2], [2, 0], [1, 2], [2, 1], [-1, 1], [1, -1]]), rot = r.pick([90, -90, 180]), p: V2 = [r.int(5, 7), r.int(-1, 1)];
      const t = add2(p, rot2v(rot, q));
      if (!inView(t, BFT_VIEW, 0.6)) continue;
      return { q, rot, p };
    }
  },
  scene: ({ q, rot, p }) => G(BFT_VIEW,
    bodyEl({ t: 0, x: 0, y: 0 }, BFT_PLATE, 'fixed', 0.45, true), frame2({ t: 0, x: 0, y: 0 }, 'fixed', 'S = B before', 1.2),
    dot2(q, 'accent', 'q', 7), txt([0.5, 3.9], `q = ${fmtV(q)} in S`, 'given', 15),
    bodyEl({ t: rot * DEG, x: p[0], y: p[1] }, BFT_PLATE, 'given', 0.6),
    frame2({ t: rot * DEG, x: p[0], y: p[1] }, 'given', 'B', 1.2),
    txt([p[0], 3.9], `B: moved, turned ${sgnDeg(rot)}`, 'given', 15)),
  widget: ({ p }) => ({ k: 'point', start: add2(p, [1.5, -2.5]), snap: 0.5 }),
  truth: ({ q, rot, p }) => add2(p, rot2v(rot, q)),
  reveal: ({ q, rot, p }) => [truthPoint(add2(p, rot2v(rot, q)), 'q now'), arr(p, add2(p, rot2v(rot, q)), 'truth', undefined, 2)],
  hints: ({ q, rot, p }) => {
    const leg = q[0] !== 0 ? rot2v(rot, [q[0], 0]) : rot2v(rot, [0, q[1]]);
    return [
      [ring([p[0], p[1]], 0.45), ring(q, 0.4)],
      [note([3, -3.9], 'same spot in B', 15)],
      [zone(add2(p, rot2v(rot, q)))],
      [arr(p, add2(p, leg), 'hint', q[0] !== 0 ? `${n(q[0])} along x_B` : `${n(q[1])} along y_B`, 2.5)],
    ];
  },
  misconceptions: [
    { test: (t, { q }) => near3(t, q, 0.3), hint: () => [note([3, -3.3], 'q moved with the body', 15)] },
    { test: (t, { q, p }) => near3(t, add2(p, q), 0.3), hint: () => [note([3, -3.3], 'the body turned too', 15)] },
  ],
});

// ═════════════ rigid.rotation-matrix ═════════════
type RmCI = { t1: [Ax, number]; t2: [Ax, number] };
const rmcR = (i: RmCI): Mat => clean(turns([i.t1, i.t2]));
const genTwoTurns = (r: Rng): RmCI => {
  const a1 = r.pick<Ax>(['x', 'y', 'z']), a2 = r.pick<Ax>((['x', 'y', 'z'] as Ax[]).filter((a) => a !== a1));
  return { t1: [a1, r.pick([90, -90])], t2: [a2, r.pick([90, -90, 180])] };
};
const colTxt = (c: readonly number[]) => `(${c.map((x) => n(Math.round(x) + 0)).join(', ')})`;
const rmCols = defineProbe<RmCI, Mat>({
  id: 'rigid.rotation-matrix/columns-to-frame', concept: 'rigid.rotation-matrix', pattern: 'place-frame', prompt: 'Turn the ghost to frame B.', difficulty: 3,
  generate: genTwoTurns,
  scene: (i) => {
    const R = rmcR(i), c = colsOf(R);
    return scene3([
      floor3(4), ...frame3(I3, O3, 'fixed', 'A', 1.3),
      t3([-1.6, 1.8, 1.75], 'columns of R_ab:'),
      t3([-1.6, 1.8, 1.45], `x_B = ${colTxt(c[0]!)}`, 'x'), t3([-1.6, 1.8, 1.15], `y_B = ${colTxt(c[1]!)}`, 'y'), t3([-1.6, 1.8, 0.85], `z_B = ${colTxt(c[2]!)}`, 'z'),
    ], { distance: 6, target: [0, 0, 0.5] });
  },
  widget: () => ({ k: 'frame3', start: pose3(I3) }),
  truth: (i) => pose3(rmcR(i)),
  reveal: (i) => frame3(rmcR(i), O3, 'truth', 'B', 1.1),
  hints: (i) => {
    const c = colsOf(rmcR(i));
    return [
      [t3([-1.6, 1.8, 2.05], 'column j = B’s axis j', 'hint')],
      [ar3(O3, sc3(c[0]!, 1.2), 'hint', 'x_B', 4)],
      [ar3(O3, sc3(c[1]!, 1.2), 'hint', 'y_B', 4)],
      [path3(curl3(c[0]!, c[1]!, 0.6)), t3(sc3(c[2]!, 1.3), 'z_B = x_B × y_B', 'hint')],
    ];
  },
  misconceptions: [{ test: (g, i) => rotDist(rotOf(g), transpose(rmcR(i))) < 0.2, hint: () => [t3([0, 0, -0.8], 'columns, not rows', 'hint')] }],
});

// P3: B's axes are shown; which matrix is R_ab?
type RmWI = { t1: [Ax, number]; t2: [Ax, number]; opts: number[] };
const rmVariants = (R: Mat): Mat[] => [R, transpose(R), R.map((row) => row.map((x, j) => (j === 0 ? -x : x))), R.map((row) => [row[1]!, row[0]!, row[2]!])];
const rmWhich = defineProbe<RmWI, number>({
  id: 'rigid.rotation-matrix/which-matrix', concept: 'rigid.rotation-matrix', pattern: 'pick-picture', prompt: 'Which matrix is R_ab?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const t = genTwoTurns(r), V = rmVariants(rmcR(t));
      if (V.some((M, a) => V.some((N, b) => a < b && rotDist3(M, N) < 1e-6))) continue;
      return { ...t, opts: r.shuffle([0, 1, 2, 3]) };
    }
  },
  scene: (i) => scene3([
    floor3(5), ...frame3(I3, [-1.3, 0, 0], 'fixed', 'A', 1), ...frame3(rmcR(i), [1.3, 0, 0], 'given', 'B', 1),
  ], { distance: 6.5, target: [0, 0, 0.3] }),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => scene2([-1.4, -1.2, 1.4, 1.2], ...mx(rmVariants(rmcR(i))[o]!, [-1.2, 0.93], { size: 18 }))) }),
  truth: (i) => i.opts.indexOf(0),
  reveal: (i) => frame3(rmcR(i), [1.3, 0, 0], 'truth', undefined, 1.2),
  hints: (i) => {
    const c = colsOf(rmcR(i)), o: V3 = [1.3, 0, 0];
    return [
      [ring3(add3(o, c[0]!), 0.2)],
      [t3([0, 0, 2.2], 'column 1 = B’s x in A', 'hint')],
      [ring3(add3(o, c[0]!), 0.25), t3(add3(o, sc3(c[0]!, 1.4)), `x_B = ${colTxt(c[0]!)}`, 'hint')],
      [t3(add3(o, sc3(c[1]!, 1.4)), `y_B = ${colTxt(c[1]!)}`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.opts[p] === 1, hint: () => [t3([0, 0, -0.9], 'columns, not rows', 'hint')] },
    { test: (p, i) => i.opts[p] === 3, hint: () => [t3([0, 0, -0.9], 'x column first', 'hint')] },
  ],
});

export const probes = [
  rbDot, rbPick, rbKeep,
  rmHalf, rmMovies, rmSketch,
  pvSame, pvPick, pvDiff,
  ivMove, ivTwo, ivShift,
  rfZ, rfPick, rfX,
  rtPick, rtX, rtNot,
  pdLen, pdPerp, pdAng,
  ffZ, ffPick, ffCarry,
  bfStay, bfTurn,
  rmCols, rmWhich,
];
void [ring3, nudge3, note3, shuffled, scramble, cross, mulV, transpose, det, hat, expSO3, logSO3, rotOf, transOf, wrap, angleDiff, frame3, triad, curl3, spin3, zone3, axes3, VIEW3, floor3, path3, seg3, pt3, mx, cellBox, r2, clean, turns, colsOf, I3, pose3, AXV, add3, sc3, sub2, scene3];
export type { El3, Scene3, Rng };
